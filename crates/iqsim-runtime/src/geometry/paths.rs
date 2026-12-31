//! Geometry-rate propagation queries (contracts §26.6–§26.7).
//!
//! A *full query* ([`Propagation::solve`]) samples the terrain: the direct ray's
//! clearance profile and diffraction loss, and one corridor search for the
//! reflection. A *held query* ([`Propagation::solve_held`]) reuses what a pair of
//! full queries found ([`Held`]): it interpolates the diffraction loss and
//! re-solves the selected reflector in closed form, with no terrain sampling. The
//! sampled profiles are transient. Keep only the solution and state needed by a fit.

use iqsim_antenna::link::{LinkAntennas, LinkGain};
use iqsim_core::{AcqInstant, ClockMap, SampleIndex};
use iqsim_geo::light_time::{self, LIGHT_TIME_MAX_ITERATIONS, LightTime, PathEnd, instant_offset};
use iqsim_geo::{
    EARTH_ROTATION_RATE_RAD_S, EarthOrientation, Ecef, GeoError, SPEED_OF_LIGHT_M_S as C, Vec3,
};
use iqsim_terrain::{
    Coverage, DiffractionLoss, GroundConstants, LosParams, Reflector, SpecularPath, Surface,
    Terrain, clearance, diffraction_loss, specular_path,
};

use super::{BoundarySide, ExactSample, FitError, PathGeometry, PathModel};
use crate::propagation::ResolvedPropagation;
use crate::reflection::reflected_gain;

/// Rounds of search, closed-form convergence and verification in a full
/// reflected query before it reports no reflection (contracts §26.7).
pub const FULL_QUERY_ROUNDS: u32 = 3;

/// Largest reflected excess delay τ_r − τ_d a full query accepts, picoseconds
/// (1 ms, contracts §26.8). A longer bounce is reported as no reflection, so an
/// emission's arrival window can cover every echo without querying terrain.
pub const MAX_REFLECTED_EXCESS_PS: i64 = 1_000_000_000;

/// How far a held reflection's excess delay may drift beyond
/// [`MAX_REFLECTED_EXCESS_PS`] between full queries before the held query fails,
/// picoseconds (10 µs, contracts §26.8).
pub const HELD_EXCESS_SLACK_PS: i64 = 10_000_000;

/// The excess delay τ_r − τ_d of a reflected ray over the direct ray of the same
/// query, seconds.
fn excess_s(reflected_m: f64, direct: &LightTime) -> f64 {
    reflected_m / C - direct.tau_s
}

/// Settings for geometry queries on a link with propagation configured.
#[derive(Clone, Copy, Debug)]
pub struct Propagation<'a> {
    /// The run's resolved settings and verified material.
    pub settings: &'a ResolvedPropagation,
    /// The run's loaded terrain, or the smooth ellipsoid when absent.
    pub terrain: Option<&'a Terrain>,
}

/// A direct ray (even when diffracted) and at most one visible reflection.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkPaths<T> {
    /// Always present.
    pub direct: T,
    /// Absent when disabled or no visible specular solution exists.
    pub reflected: Option<T>,
}

/// Surface interaction and the geometry behind a path's gain.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Interaction {
    /// Terrain on the direct link.
    Direct {
        /// Signed minimum over interior samples, metres. A held query reports the
        /// value of the full query that starts its stretch.
        min_clearance_m: Option<f64>,
        /// Smooth Earth or terrain gap counts (as `min_clearance_m` for held queries).
        coverage: Coverage,
        /// Raw and applied loss, including the obstruction flag. A held query
        /// reports the interpolated loss it applied ([`Held::diffraction_at`]).
        diffraction: DiffractionLoss,
    },
    /// Single visible specular bounce.
    Reflected {
        /// Instant the wave meets the surface.
        bounce: AcqInstant,
        /// Both rays and the reflecting surface in the bounce frame.
        path: SpecularPath,
    },
}

/// One solved path, independent of the render target and waveform.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathSolution {
    /// Phase centre at emission.
    pub tx: PathEnd,
    /// Phase centre at reception.
    pub rx: PathEnd,
    /// Total geometric distance travelled, metres.
    pub range_m: f64,
    /// Propagation delay, seconds.
    pub tau_s: f64,
    /// Delay derivative with respect to receive time, including in forward queries.
    pub tau_rate: f64,
    /// Installed voltage gain including shadows and the surface interaction once.
    /// Excludes spreading and propagation phase.
    pub gain: LinkGain,
    /// Direct clearance or specular branch information.
    pub interaction: Interaction,
}

impl PathSolution {
    /// The direct ray's diffraction, or `None` for a reflected ray.
    pub fn diffraction(&self) -> Option<DiffractionLoss> {
        match self.interaction {
            Interaction::Direct { diffraction, .. } => Some(diffraction),
            Interaction::Reflected { .. } => None,
        }
    }

    /// The reflected ray's specular geometry, or `None` for the direct ray.
    pub fn specular(&self) -> Option<SpecularPath> {
        match self.interaction {
            Interaction::Reflected { path, .. } => Some(path),
            Interaction::Direct { .. } => None,
        }
    }
}

impl LinkPaths<PathSolution> {
    /// Whether the direct ray is obstructed (§26.2).
    pub fn obstructed(&self) -> bool {
        self.direct.diffraction().is_some_and(|d| d.obstructed)
    }

    /// The reflection's specular geometry, if one is visible.
    pub fn reflection(&self) -> Option<SpecularPath> {
        self.reflected.and_then(|r| r.specular())
    }

    /// Whether two queries have the same path topology (contracts §26.7): the same
    /// direct obstruction flag, and either no reflection in both or the same
    /// specular solution ([`SpecularPath::same_solution`]).
    pub fn same_topology(&self, other: &Self) -> bool {
        self.obstructed() == other.obstructed()
            && match (self.reflection(), other.reflection()) {
                (None, None) => true,
                (Some(a), Some(b)) => a.same_solution(&b),
                _ => false,
            }
    }
}

/// One ray at a geometry check point, including the target's response for CW.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExactPath {
    /// Physical solution at the evaluation instant.
    pub solution: PathSolution,
    /// Delay, phase, voltage and antenna state. Both rays use the direct V_ref.
    pub sample: ExactSample,
    /// Retarded waveform coordinate, Q32.32 bits, when the model has a coordinate.
    pub coord: Option<i128>,
    /// Nominal offset plus this ray's Doppler shift, Hz.
    pub f_inst_hz: f64,
}

/// The terrain state held over a stretch of constant path topology between two
/// full queries (contracts §26.7).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Held {
    /// Receive geometry instant of the full query that starts the stretch.
    pub start: AcqInstant,
    /// Receive geometry instant of the full query that ends it.
    pub end: AcqInstant,
    /// Direct-ray diffraction at `start`.
    pub from: DiffractionLoss,
    /// Direct-ray diffraction at `end`. Its obstruction flag equals `from`'s.
    pub to: DiffractionLoss,
    /// Direct-ray clearance minimum and coverage at `start`.
    pub clearance: (Option<f64>, Coverage),
    /// The reflector held fixed, if the stretch has a reflection.
    pub surface: Option<Surface>,
}

impl Held {
    /// The state between two full queries of the same topology at `start` and
    /// `end`, using the start's reflector. `terrain` must be the queries' terrain.
    pub fn between(
        terrain: Option<&Terrain>,
        start: (AcqInstant, &LinkPaths<PathSolution>),
        end: (AcqInstant, &LinkPaths<PathSolution>),
    ) -> Result<Self, GeoError> {
        let direct = |s: &LinkPaths<PathSolution>| match s.direct.interaction {
            Interaction::Direct {
                min_clearance_m,
                coverage,
                diffraction,
            } => Ok(((min_clearance_m, coverage), diffraction)),
            Interaction::Reflected { .. } => {
                Err(GeoError::LightTime("direct ray without diffraction".into()))
            }
        };
        let (clearance, from) = direct(start.1)?;
        let (_, to) = direct(end.1)?;
        let surface = start
            .1
            .reflection()
            .map(|p| Surface::new(terrain, p.reflector))
            .transpose()?;
        Ok(Self {
            start: start.0,
            end: end.0,
            from,
            to,
            clearance,
            surface,
        })
    }

    /// The direct ray's diffraction at receive geometry instant `t`. A clear
    /// stretch keeps exactly `from` (unity gain). An obstructed one interpolates
    /// the raw and applied loss linearly in dB over time between the ends, clamped
    /// to them, and takes the voltage factor 10^(−L/20) of the interpolated loss.
    pub fn diffraction_at(&self, t: AcqInstant) -> DiffractionLoss {
        if !self.from.obstructed {
            return self.from;
        }
        let start = self.start.to_q64_64();
        let span = self.end.to_q64_64() - start;
        let w = if span > 0 {
            ((t.to_q64_64() - start) as f64 / span as f64).clamp(0.0, 1.0)
        } else {
            0.0
        };
        if w == 0.0 {
            return self.from;
        }
        if w == 1.0 {
            return self.to;
        }
        let lerp = |a: f64, b: f64| a + (b - a) * w;
        let loss_db = lerp(self.from.loss_db, self.to.loss_db);
        DiffractionLoss {
            raw_loss_db: lerp(self.from.raw_loss_db, self.to.raw_loss_db),
            obstructed: true,
            loss_db,
            voltage_factor: libm::pow(10.0, -loss_db / 20.0),
        }
    }
}

impl PathModel<'_> {
    /// Evaluate the configured paths at sample `n` of the actual acquisition clock
    /// with full terrain queries (the reference for [`Held`] evaluation).
    pub fn exact_paths(
        &self,
        propagation: &Propagation<'_>,
        clock: &dyn ClockMap,
        n: SampleIndex,
    ) -> Result<LinkPaths<ExactPath>, FitError> {
        let t = self.receive_instant(clock, n)?;
        let paths = propagation.solve(
            self.geometry,
            self.antennas,
            self.carrier_uhz,
            BoundarySide::Receive,
            t,
        )?;
        self.exact_rays(t, paths)
    }

    /// The exact model of both rays from their solutions at receive geometry
    /// instant `t`. The reflected ray reports the direct V_ref.
    pub(crate) fn exact_rays(
        &self,
        t: AcqInstant,
        paths: LinkPaths<PathSolution>,
    ) -> Result<LinkPaths<ExactPath>, FitError> {
        let evaluate = |solution: PathSolution| -> Result<ExactPath, FitError> {
            let e = self.eval_solution(t, &solution)?;
            Ok(ExactPath {
                solution,
                sample: self.sample(&e),
                coord: self.coord.map(|_| e.coord),
                f_inst_hz: e.f_inst,
            })
        };
        let direct = evaluate(paths.direct)?;
        let mut reflected = paths.reflected.map(evaluate).transpose()?;
        if let Some(ray) = &mut reflected {
            ray.sample.v_ref = direct.sample.v_ref;
        }
        Ok(LinkPaths { direct, reflected })
    }

    /// The exact model of one solved ray. Without antennas the coupling still
    /// carries the diffraction factor or the reflection coefficient, but no antenna
    /// directions (so no angular-step check applies to isotropic ends).
    pub(super) fn eval_solution(
        &self,
        t: AcqInstant,
        s: &PathSolution,
    ) -> Result<super::Eval, FitError> {
        crate::estimate::work::count_solve(s.specular().is_some());
        let mut e = self.eval_ray(
            t,
            s.tx.instant,
            s.tau_s,
            s.tau_rate,
            s.range_m,
            Some(s.gain),
            &self.solution_excess(s)?,
        )?;
        if self.antennas.is_none() {
            e.dirs = None;
        }
        Ok(e)
    }
}

impl Propagation<'_> {
    /// Counts what the [`solve`](Self::solve) that gave `paths` read of the ground.
    pub(crate) fn count_survey(&self, paths: &LinkPaths<PathSolution>) {
        // Along the ground, which for a satellite is far less than the range.
        let (a, b) = (
            paths.direct.tx.state.position.vec(),
            paths.direct.rx.state.position.vec(),
        );
        let angle = libm::atan2(a.cross(b).norm(), a.dot(b));
        let range_m = angle * iqsim_geo::WGS84_A_M;
        let found = paths.reflected.is_some();
        let step = self
            .terrain
            .map_or(iqsim_terrain::SMOOTH_EARTH_STEP_M, Terrain::resolution_m);
        let posts = (range_m / step) as u64 + 1;
        crate::estimate::work::count_posts(false, self.terrain.is_some(), posts, 0);
        if self.settings.reflection.is_some() {
            // Both legs of a bounce are checked when it is found and once it has converged.
            let sampled = if found { 2 * posts } else { 0 };
            let searched = if self.terrain.is_some() { posts } else { 0 };
            crate::estimate::work::count_posts(true, self.terrain.is_some(), sampled, searched);
        }
    }

    fn params(&self) -> LosParams {
        LosParams {
            k_factor: self.settings.k_factor,
            step_m: None,
        }
    }

    // The material at the emitted carrier when reflection is enabled. Queried
    // even when no bounce is visible, so an uncovered carrier always fails.
    fn ground(&self, carrier_uhz: i64) -> Result<Option<(GroundConstants, f64)>, GeoError> {
        self.settings
            .reflection
            .as_ref()
            .map(|r| {
                r.ground
                    .at(carrier_uhz)
                    .map(|g| (g, r.roughness_m))
                    .map_err(|e| GeoError::Terrain(e.to_string()))
            })
            .transpose()
    }

    /// Full query from a fixed reception (inverse) or emission (forward). Each
    /// trajectory must already be on its mounted phase centre, with TX look-back as
    /// in §14. `None` antennas means isotropic. The carrier is the emission's own,
    /// in µHz.
    pub fn solve(
        &self,
        geometry: &PathGeometry,
        antennas: Option<&LinkAntennas>,
        carrier_uhz: i64,
        side: BoundarySide,
        instant: AcqInstant,
    ) -> Result<LinkPaths<PathSolution>, GeoError> {
        let params = self.params();
        let lt = direct_light_time(geometry, side, instant)?;
        let iso = LinkAntennas::isotropic();
        let antennas = antennas.unwrap_or(&iso);
        let profile = clearance(
            self.terrain,
            lt.tx.state.position,
            lt.rx.state.position,
            &params,
        )?;
        let diffraction = diffraction_loss(&profile.profile, carrier_uhz as f64 * 1e-6)?;
        let direct = direct_solution(
            &lt,
            antennas,
            Interaction::Direct {
                min_clearance_m: profile.min_clearance_m,
                coverage: profile.coverage,
                diffraction,
            },
        );
        let reflected = match self.ground(carrier_uhz)? {
            None => None,
            // Beyond the excess limit there is no modelled reflection (§26.8). The
            // search prefers the shortest bounce, so no other one is shorter.
            Some((ground, roughness)) => full_bounce(geometry, self.terrain, &params, side, &lt)?
                .filter(|hit| {
                    excess_s(hit.path.length_m(), &lt) <= MAX_REFLECTED_EXCESS_PS as f64 * 1e-12
                })
                .map(|hit| hit.solution(antennas, ground, roughness))
                .transpose()?,
        };
        Ok(LinkPaths { direct, reflected })
    }

    /// Held query: as [`solve`](Self::solve) with the terrain state `held`
    /// instead of terrain sampling (contracts §26.7). The direct ray takes
    /// [`Held::diffraction_at`] at its receive instant. A held reflector is
    /// re-solved on its whole plane (or the ellipsoid) with no visibility test; it
    /// must keep a front-facing solution.
    pub fn solve_held(
        &self,
        geometry: &PathGeometry,
        antennas: Option<&LinkAntennas>,
        carrier_uhz: i64,
        side: BoundarySide,
        instant: AcqInstant,
        held: &Held,
    ) -> Result<LinkPaths<PathSolution>, GeoError> {
        let lt = direct_light_time(geometry, side, instant)?;
        let iso = LinkAntennas::isotropic();
        let antennas = antennas.unwrap_or(&iso);
        Ok(LinkPaths {
            direct: held_direct(&lt, antennas, held),
            reflected: self.held_reflected(geometry, antennas, carrier_uhz, side, &lt, held)?,
        })
    }

    /// The direct ray alone of [`solve_held`](Self::solve_held).
    pub(crate) fn held_direct(
        &self,
        geometry: &PathGeometry,
        antennas: Option<&LinkAntennas>,
        side: BoundarySide,
        instant: AcqInstant,
        held: &Held,
    ) -> Result<PathSolution, GeoError> {
        let lt = direct_light_time(geometry, side, instant)?;
        let iso = LinkAntennas::isotropic();
        Ok(held_direct(&lt, antennas.unwrap_or(&iso), held))
    }

    /// The reflected ray alone of [`solve_held`](Self::solve_held).
    pub(crate) fn held_reflection(
        &self,
        geometry: &PathGeometry,
        antennas: Option<&LinkAntennas>,
        carrier_uhz: i64,
        side: BoundarySide,
        instant: AcqInstant,
        held: &Held,
    ) -> Result<Option<PathSolution>, GeoError> {
        let lt = direct_light_time(geometry, side, instant)?;
        let iso = LinkAntennas::isotropic();
        self.held_reflected(
            geometry,
            antennas.unwrap_or(&iso),
            carrier_uhz,
            side,
            &lt,
            held,
        )
    }

    fn held_reflected(
        &self,
        geometry: &PathGeometry,
        antennas: &LinkAntennas,
        carrier_uhz: i64,
        side: BoundarySide,
        lt: &LightTime,
        held: &Held,
    ) -> Result<Option<PathSolution>, GeoError> {
        let Some((ground, roughness)) = self.ground(carrier_uhz)? else {
            return Ok(None);
        };
        let Some(surface) = &held.surface else {
            return Ok(None);
        };
        let hit = iterate(geometry, side, Start::direct(lt), |a, b| {
            Ok(surface.reflect(a, b, false)?)
        })?
        .ok_or_else(|| {
            GeoError::LightTime(format!(
                "held reflector {:?} lost its front-facing solution between terrain updates",
                surface.reflector()
            ))
        })?;
        let excess = excess_s(hit.path.length_m(), lt);
        if excess > (MAX_REFLECTED_EXCESS_PS + HELD_EXCESS_SLACK_PS) as f64 * 1e-12 {
            return Err(GeoError::LightTime(format!(
                "held reflector {:?} drifted to an excess delay of {excess} s between \
                 terrain updates, beyond the arrival windows",
                surface.reflector()
            )));
        }
        hit.solution(antennas, ground, roughness).map(Some)
    }
}

fn direct_light_time(
    geometry: &PathGeometry,
    side: BoundarySide,
    instant: AcqInstant,
) -> Result<LightTime, GeoError> {
    match side {
        BoundarySide::Receive => geometry.at(instant),
        BoundarySide::Emit => light_time::solve_emit(&*geometry.rx, &*geometry.tx, instant),
    }
}

fn direct_solution(
    lt: &LightTime,
    antennas: &LinkAntennas,
    interaction: Interaction,
) -> PathSolution {
    let mut gain = antennas.evaluate(lt);
    if let Interaction::Direct { diffraction, .. } = interaction {
        gain.gain = gain.gain * diffraction.voltage_factor;
    }
    PathSolution {
        tx: lt.tx,
        rx: lt.rx,
        range_m: lt.range_m,
        tau_s: lt.tau_s,
        tau_rate: lt.tau_rate,
        gain,
        interaction,
    }
}

fn held_direct(lt: &LightTime, antennas: &LinkAntennas, held: &Held) -> PathSolution {
    direct_solution(
        lt,
        antennas,
        Interaction::Direct {
            min_clearance_m: held.clearance.0,
            coverage: held.clearance.1,
            diffraction: held.diffraction_at(lt.rx.instant),
        },
    )
}

struct Bounce {
    tx: PathEnd,
    rx: PathEnd,
    bounce: AcqInstant,
    path: SpecularPath,
}

// Where a reflected iteration starts: both endpoints, the total delay and the
// held leg's delay.
#[derive(Clone, Copy)]
struct Start {
    tx: PathEnd,
    rx: PathEnd,
    tau: f64,
    leg: f64,
}

impl Start {
    fn direct(lt: &LightTime) -> Self {
        Self {
            tx: lt.tx,
            rx: lt.rx,
            tau: lt.tau_s,
            leg: 0.5 * lt.tau_s,
        }
    }
}

// Express each endpoint in the bounce frame by the relative rotation over its
// own leg. Using short positive Q64.64 intervals avoids subtracting two large
// absolute angles, especially for short links late in a run.
pub(super) fn rotations(
    tx: PathEnd,
    rx: PathEnd,
    bounce: AcqInstant,
) -> (EarthOrientation, EarthOrientation) {
    let rotation = |a: AcqInstant, b: AcqInstant| {
        EarthOrientation::at(AcqInstant::from_q64_64(b.to_q64_64() - a.to_q64_64()))
    };
    (rotation(tx.instant, bounce), rotation(bounce, rx.instant))
}

// Both endpoints in the Earth-fixed frame at bounce time.
pub(super) fn bounce_frame(tx: PathEnd, rx: PathEnd, bounce: AcqInstant) -> (Ecef, Ecef) {
    let (left, right) = rotations(tx, rx, bounce);
    (
        Ecef::from_vec(left.vector_to_ecef(tx.state.position.vec())),
        Ecef::from_vec(right.vector_to_eci(rx.state.position.vec())),
    )
}

// Fixed-point solve of the bounce instant and the moving endpoint (§26.6), with
// `mirror` solving the specular geometry in the bounce frame. `Ok(None)` when the
// mirror has no solution at some step.
fn iterate(
    geometry: &PathGeometry,
    side: BoundarySide,
    start: Start,
    mut mirror: impl FnMut(Ecef, Ecef) -> Result<Option<SpecularPath>, GeoError>,
) -> Result<Option<Bounce>, GeoError> {
    let Start {
        mut tx,
        mut rx,
        mut tau,
        mut leg,
    } = start;
    for _ in 0..LIGHT_TIME_MAX_ITERATIONS {
        let bounce = match side {
            BoundarySide::Emit => instant_offset(tx.instant, leg)?,
            BoundarySide::Receive => instant_offset(rx.instant, -leg)?,
        };
        let (a, b) = bounce_frame(tx, rx, bounce);
        let Some(path) = mirror(a, b)? else {
            return Ok(None);
        };
        let next_tau = path.length_m() / C;
        let next_leg = match side {
            BoundarySide::Emit => path.tx_leg_m / C,
            BoundarySide::Receive => path.rx_leg_m / C,
        };
        let tol = 1e-16_f64.max(4.0 * (f64::from_bits(next_tau.to_bits() + 1) - next_tau));
        if (next_tau - tau).abs() <= tol && (next_leg - leg).abs() <= tol {
            return Ok(Some(Bounce {
                tx,
                rx,
                bounce,
                path,
            }));
        }
        tau = next_tau;
        leg = next_leg;
        match side {
            BoundarySide::Emit => {
                rx = PathEnd::at(&*geometry.rx, instant_offset(tx.instant, tau)?)?
            }
            BoundarySide::Receive => {
                tx = PathEnd::at(&*geometry.tx, instant_offset(rx.instant, -tau)?)?
            }
        }
    }
    Err(GeoError::NoConvergence {
        what: "reflected light time",
        iterations: LIGHT_TIME_MAX_ITERATIONS,
    })
}

// A full reflected query (§26.7): search the corridor once at the first iterate,
// converge on that reflector's surface in closed form, then require the converged
// bounce inside its facet and both legs visible. Otherwise search again from the
// converged geometry, up to FULL_QUERY_ROUNDS times.
fn full_bounce(
    geometry: &PathGeometry,
    terrain: Option<&Terrain>,
    params: &LosParams,
    side: BoundarySide,
    direct: &LightTime,
) -> Result<Option<Bounce>, GeoError> {
    let mut start = Start::direct(direct);
    for _ in 0..FULL_QUERY_ROUNDS {
        let mut surface: Option<Surface> = None;
        let hit = iterate(geometry, side, start, |a, b| match &surface {
            Some(s) => Ok(s.reflect(a, b, false)?),
            None => {
                let found = specular_path(terrain, a, b, params)?;
                if let Some(p) = &found {
                    surface = Some(Surface::new(terrain, p.reflector)?);
                }
                Ok(found)
            }
        })?;
        let (Some(hit), Some(surface)) = (hit, surface) else {
            return Ok(None);
        };
        let (a, b) = bounce_frame(hit.tx, hit.rx, hit.bounce);
        let point = hit.path.point;
        if surface.reflect(a, b, true)?.is_some()
            && clearance(terrain, a, point, params)?.visible
            && clearance(terrain, point, b, params)?.visible
        {
            return Ok(Some(hit));
        }
        start = Start {
            tx: hit.tx,
            rx: hit.rx,
            tau: hit.path.length_m() / C,
            leg: match side {
                BoundarySide::Emit => hit.path.tx_leg_m / C,
                BoundarySide::Receive => hit.path.rx_leg_m / C,
            },
        };
    }
    Ok(None)
}

impl Bounce {
    fn solution(
        &self,
        antennas: &LinkAntennas,
        ground: GroundConstants,
        roughness_m: f64,
    ) -> Result<PathSolution, GeoError> {
        let gain = reflected_gain(
            antennas,
            &self.tx,
            &self.rx,
            self.bounce,
            &self.path,
            ground,
            roughness_m,
        )?;
        let range_m = self.path.length_m();
        Ok(PathSolution {
            tx: self.tx,
            rx: self.rx,
            range_m,
            tau_s: range_m / C,
            tau_rate: self.delay_rate()?,
            gain,
            interaction: Interaction::Reflected {
                bounce: self.bounce,
                path: self.path,
            },
        })
    }

    // Differentiate in the frame at bounce time. For receive time t let
    // τ = total delay and v = return delay. The endpoint derivatives are
    // A' = a − V_tx τ' + W_A v', B' = b + W_B v', W_X = ω × X, where a,b
    // are the rotated Earth-relative velocities and V_tx = a + W_A.
    // The specular point slides tangentially, so its terms cancel in
    // c τ' = r·B' − i·A'. On the axially symmetric ellipsoid the coefficient
    // of v' vanishes too. On a facet differentiate v/τ = h_B/(h_A+h_B)
    // (heights over its plane) for the second equation.
    fn delay_rate(&self) -> Result<f64, GeoError> {
        let (left, right) = rotations(self.tx, self.rx, self.bounce);
        let a = left.vector_to_ecef(self.tx.state.velocity);
        let b = right.vector_to_eci(self.rx.state.velocity);
        let w = Vec3::Z * EARTH_ROTATION_RATE_RAD_S;
        let wa = w.cross(left.vector_to_ecef(self.tx.state.position.vec()));
        let wb = w.cross(right.vector_to_eci(self.rx.state.position.vec()));
        let p = self.path;
        let (i, r, n) = (p.incident, p.reflected, p.normal);
        let mut rhs = r.dot(b) - i.dot(a);
        let mut denom = C - i.dot(a + wa);
        if matches!(p.reflector, Reflector::Facet { .. }) {
            let alpha = p.tx_leg_m / p.length_m();
            let beta = p.rx_leg_m / p.length_m();
            let s = C * 0.5 * n.dot(r - i);
            let factor = (r.dot(wb) - i.dot(wa)) / (s - n.dot(wb * alpha - wa * beta));
            rhs += factor * n.dot(b * alpha - a * beta);
            denom -= factor * beta * (s + n.dot(a + wa));
        }
        let rate = rhs / denom;
        if denom <= 0.0 || !rate.is_finite() {
            return Err(GeoError::LightTime(
                "invalid reflected delay derivative".into(),
            ));
        }
        Ok(rate)
    }
}
