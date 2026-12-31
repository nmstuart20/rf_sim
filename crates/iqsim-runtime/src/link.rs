//! The link model behind behavior's link queries (contracts §16.3).
//!
//! [`LinkModel`] answers [`LinkQuery`] with the renderer's own geometry: light time in
//! ECI solved forward from the emission instant ([`light_time::solve_emit`]), between
//! the two antennas' phase centres ([`Mounted`], with the transmitter in a
//! [`Lookback`] as in the scene builder), and the path's complex antenna gain
//! ([`LinkAntennas::evaluate`]: patterns, polarization, airframe blockage). The
//! received power is `P_t · (λ/(4π·R))² · |c|²`, the power form of the amplitude the
//! renderer fits (contracts §15.4). A path between two isotropic platform origins
//! without airframes has gain exactly 1, as in the scene builder.
//!
//! With propagation configured ([`LinkModel::set_propagation`], contracts §26.8) a
//! report still describes the direct ray only: timing is unchanged, and the power
//! takes the direct ray's diffraction loss as the renderer holds it, from full
//! queries on the same update grid ([`Surveys`], [`Track`]). Reflections never
//! change a listener's timing or sensitivity. Arrival windows
//! ([`LinkQuery::arrival_span`]) extend over a reflection's excess delay limit.

use std::collections::BTreeMap;
use std::fmt;
use std::sync::{Arc, Mutex};

use iqsim_antenna::link::{Installation, LinkAntennas};
use iqsim_behavior::{AntennaId, ArrivalSpan, LinkQuery, LinkReport, LinkRequest};
use iqsim_core::{
    AcqInstant, ChannelTimebase, ClockMap, IdealClockMap, OffsetFrequency, SampleRate,
    TruthDuration, TruthTime,
};
use iqsim_geo::atmosphere::delay::{AtmosphereModel, Excess};
use iqsim_geo::light_time::LightTime;
use iqsim_geo::trajectory::Lookback;
use iqsim_geo::{AltitudeModel, MAX_LOOKBACK, Mounted, SPEED_OF_LIGHT_M_S, Trajectory, light_time};
use iqsim_terrain::{DiffractionLoss, Terrain};

use crate::antenna::MountPlan;
use crate::geometry::{
    HELD_EXCESS_SLACK_PS, MAX_REFLECTED_EXCESS_PS, PathGeometry, PathModel, Propagation, Surveys,
    Track, direct_excess, excess_spread_ps,
};
use crate::propagation::ResolvedPropagation;

/// How far a reflection can extend an emission's arrival window beyond its direct
/// arrival, picoseconds (contracts §26.8): the excess limit, the held drift slack,
/// and the same slack again for the direct delay's change over the excess delay.
pub const REFLECTED_WINDOW_PS: i64 = MAX_REFLECTED_EXCESS_PS + 2 * HELD_EXCESS_SLACK_PS;

/// Transition resolution of behavior link queries: an ideal 1 GS/s grid on the
/// truth timeline (contracts §26.8).
const SURVEY_RATE_HZ: u64 = 1_000_000_000;

/// Update intervals of full queries kept per link behind the latest one asked for.
/// The caches are pure memos, so this bounds memory and changes no value.
const SURVEY_KEEP: i64 = 256;

/// One link's held terrain state for behavior queries.
struct LinkSurvey {
    geometry: PathGeometry,
    surveys: Surveys,
    track: Track,
    latest: i64,
}

/// Propagation settings and per-link caches of a link model.
struct LinkPropagation {
    /// The run's settings without reflection: listeners hear the direct ray only.
    direct: ResolvedPropagation,
    /// Whether the run models a reflection (arrival windows extend for it).
    reflection: bool,
    terrain: Option<Arc<Terrain>>,
    interval_ps: i64,
    rate: SampleRate,
    clock: IdealClockMap,
    /// By (transmit antenna, receive antenna, carrier µHz).
    links: Mutex<BTreeMap<(u32, u32, i64), LinkSurvey>>,
}

struct End {
    name: String,
    /// Platform origin.
    platform: Arc<dyn Trajectory>,
    /// Phase centre.
    mounted: Arc<dyn Trajectory>,
    /// Look-back wrappers for the transmit side.
    platform_tx: Arc<dyn Trajectory>,
    mounted_tx: Arc<dyn Trajectory>,
    mount: MountPlan,
}

/// Registered antennas and their installations.
#[derive(Default)]
pub struct LinkModel {
    ends: Vec<End>,
    /// Installations built so far, by (antenna, carrier µHz).
    installs: Mutex<BTreeMap<(u32, i64), Installation>>,
    /// The run's altitude model (Mode C), if set.
    altitude: Option<AltitudeModel>,
    /// Terrain diffraction and the reflection window (contracts §26.8), if set.
    propagation: Option<LinkPropagation>,
    /// Atmospheric delays (contracts §32.5), if set.
    atmosphere: Option<Arc<AtmosphereModel>>,
}

impl fmt::Debug for LinkModel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LinkModel")
            .field(
                "antennas",
                &self.ends.iter().map(|e| &e.name).collect::<Vec<_>>(),
            )
            .finish()
    }
}

impl LinkModel {
    /// An empty model.
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers the antenna `mount` on `platform` under a display `name`.
    pub fn add(
        &mut self,
        name: impl Into<String>,
        platform: Arc<dyn Trajectory>,
        mount: MountPlan,
    ) -> Result<AntennaId, iqsim_geo::GeoError> {
        let mounted: Arc<dyn Trajectory> =
            Arc::new(Mounted::new(Arc::clone(&platform), mount.lever_arm_body_m)?);
        let platform_tx: Arc<dyn Trajectory> =
            Arc::new(Lookback::new(Arc::clone(&platform), MAX_LOOKBACK)?);
        let mounted_tx: Arc<dyn Trajectory> =
            Arc::new(Lookback::new(Arc::clone(&mounted), MAX_LOOKBACK)?);
        self.ends.push(End {
            name: name.into(),
            platform,
            mounted,
            platform_tx,
            mounted_tx,
            mount,
        });
        Ok(AntennaId((self.ends.len() - 1) as u32))
    }

    /// Sets the altitude model behind [`LinkQuery::pressure_altitude_ft`].
    pub fn set_altitude(&mut self, model: AltitudeModel) {
        self.altitude = Some(model);
    }

    /// Applies the run's propagation (contracts §26.8): direct-ray diffraction in
    /// every report, from full queries every `interval_ps` of receive time (the
    /// renderer's [`crate::geometry::TERRAIN_UPDATE_PS`]), and, with reflection,
    /// arrival windows extended by [`REFLECTED_WINDOW_PS`]. `terrain` is the run's
    /// loaded terrain, or `None` for the smooth ellipsoid.
    pub fn set_propagation(
        &mut self,
        settings: &ResolvedPropagation,
        terrain: Option<Arc<Terrain>>,
        interval_ps: i64,
    ) -> Result<(), String> {
        Surveys::new(interval_ps).map_err(|e| e.to_string())?;
        let rate = SampleRate::from_hz(SURVEY_RATE_HZ).map_err(|e| e.to_string())?;
        self.propagation = Some(LinkPropagation {
            direct: ResolvedPropagation {
                k_factor: settings.k_factor,
                reflection: None,
            },
            reflection: settings.reflection.is_some(),
            terrain,
            interval_ps,
            rate,
            clock: IdealClockMap::new(ChannelTimebase::new(TruthTime::EPOCH, rate)),
            links: Mutex::new(BTreeMap::new()),
        });
        Ok(())
    }

    /// Delays every arrival by the run's atmosphere (contracts §32.5).
    pub fn set_atmosphere(&mut self, model: Arc<AtmosphereModel>) {
        self.atmosphere = Some(model);
    }

    /// The direct ray's atmospheric excess.
    fn excess(&self, r: &LinkRequest, lt: &LightTime) -> Result<Excess, String> {
        match &self.atmosphere {
            None => Ok(Excess::default()),
            Some(m) => direct_excess(m, &lt.tx, &lt.rx, r.carrier_uhz as f64 * 1e-6)
                .map_err(|e| e.to_string()),
        }
    }

    fn end(&self, id: AntennaId) -> Result<&End, String> {
        self.ends
            .get(id.0 as usize)
            .ok_or_else(|| format!("unknown antenna {}", id.0))
    }

    /// The direct light time of `r` and whether both ends are plain origin mounts.
    fn light_time(&self, r: &LinkRequest) -> Result<(LightTime, bool), String> {
        let (tx, rx) = (self.end(r.tx)?, self.end(r.rx)?);
        if r.carrier_uhz <= 0 || !(r.power_w.is_finite() && r.power_w >= 0.0) {
            return Err("the carrier must be positive and the power finite".to_owned());
        }
        let (rx_traj, tx_traj, plain) = Self::trajectories(tx, rx);
        let lt = light_time::solve_emit(
            &**rx_traj,
            &**tx_traj,
            AcqInstant::from_truth_time(r.emit_time),
        )
        .map_err(|e| format!("{} → {}: {e}", tx.name, rx.name))?;
        Ok((lt, plain))
    }

    // As in the scene builder: two origin mounts use the platform trajectories.
    fn trajectories<'e>(
        tx: &'e End,
        rx: &'e End,
    ) -> (&'e Arc<dyn Trajectory>, &'e Arc<dyn Trajectory>, bool) {
        let plain = tx.mount.is_origin() && rx.mount.is_origin();
        if plain {
            (&rx.platform, &tx.platform_tx, plain)
        } else {
            (&rx.mounted, &tx.mounted_tx, plain)
        }
    }

    /// The direct ray's diffraction at its receive instant, held between full
    /// queries exactly as the renderer holds it (contracts §26.7–§26.8).
    fn diffraction(
        &self,
        p: &LinkPropagation,
        r: &LinkRequest,
        lt: &LightTime,
    ) -> Result<DiffractionLoss, String> {
        let (tx, rx) = (self.end(r.tx)?, self.end(r.rx)?);
        let fail = |e: &dyn fmt::Display| format!("{} → {}: {e}", tx.name, rx.name);
        let mut links = p
            .links
            .lock()
            .map_err(|_| "link survey cache lock poisoned".to_owned())?;
        let link = match links.entry((r.tx.0, r.rx.0, r.carrier_uhz)) {
            std::collections::btree_map::Entry::Occupied(e) => e.into_mut(),
            std::collections::btree_map::Entry::Vacant(e) => {
                let (rx_traj, tx_traj, _) = Self::trajectories(tx, rx);
                e.insert(LinkSurvey {
                    geometry: PathGeometry {
                        rx: Arc::clone(rx_traj),
                        tx: Arc::clone(tx_traj),
                    },
                    surveys: Surveys::new(p.interval_ps).map_err(|e| fail(&e))?,
                    track: Track::new(),
                    latest: i64::MIN,
                })
            }
        };
        let LinkSurvey {
            geometry,
            surveys,
            track,
            latest,
        } = link;
        let propagation = Propagation {
            settings: &p.direct,
            terrain: p.terrain.as_deref(),
        };
        // Only the direct ray's terrain state is used; it is independent of the
        // antennas and of the waveform, so the model is isotropic and bare.
        let model = PathModel {
            satellite: None,
            geometry,
            carrier_uhz: r.carrier_uhz,
            offset: OffsetFrequency::from_hz(0).map_err(|e| fail(&e))?,
            offset_hz: 0.0,
            target_rate: p.rate,
            coord: None,
            offset_uhz: 0,
            fold: None,
            filtered: None,
            // Terrain topology is geometric.
            atmosphere: None,
            volts_m: 1.0,
            antennas: None,
            boundaries: &[],
        };
        let t = lt.rx.instant;
        if t < AcqInstant::from_truth_time(TruthTime::EPOCH) {
            return Err(fail(
                &"terrain queries need a reception at or after the epoch",
            ));
        }
        // The first grid sample at or after the reception holds its topology, as a
        // render target's first sample in a new state does.
        let n = p.clock.index_at_or_after(t).map_err(|e| fail(&e))?;
        let piece = track
            .piece_at(surveys, &model, &propagation, &p.clock, n)
            .map_err(|e| fail(&e))?;
        *latest = (*latest).max(surveys.interval_of(t));
        track.prune(surveys, latest.saturating_sub(SURVEY_KEEP));
        Ok(piece.held.diffraction_at(t))
    }

    /// The display name of `antenna`.
    pub fn name(&self, antenna: AntennaId) -> Option<&str> {
        self.ends.get(antenna.0 as usize).map(|e| e.name.as_str())
    }

    fn installation(&self, id: AntennaId, carrier_uhz: i64) -> Result<Installation, String> {
        let mut cache = self
            .installs
            .lock()
            .map_err(|_| "installation cache lock poisoned".to_owned())?;
        if let Some(i) = cache.get(&(id.0, carrier_uhz)) {
            return Ok(i.clone());
        }
        let end = &self.ends[id.0 as usize];
        let inst = end
            .mount
            .installation(carrier_uhz as f64 * 1e-6)
            .map_err(|e| format!("{}: {e}", end.name))?;
        cache.insert((id.0, carrier_uhz), inst.clone());
        Ok(inst)
    }
}

/// `emit_time + τ`, rounded up to the next picosecond.
fn arrival(emit_time: TruthTime, tau_s: f64) -> Result<TruthTime, String> {
    let tau_ps = libm::ceil(tau_s * 1e12);
    if !(0.0..9.0e18).contains(&tau_ps) {
        return Err(format!("light time {tau_s} s is out of range"));
    }
    emit_time
        .as_ps()
        .checked_add(tau_ps as i64)
        .map(TruthTime::from_ps)
        .ok_or_else(|| "arrival overflows truth time".to_owned())
}

impl LinkQuery for LinkModel {
    fn query(&self, r: &LinkRequest) -> Result<LinkReport, String> {
        let (lt, plain) = self.light_time(r)?;
        let carrier_hz = r.carrier_uhz as f64 * 1e-6;
        let lambda = SPEED_OF_LIGHT_M_S / carrier_hz;
        let friis = lambda / (4.0 * core::f64::consts::PI * lt.range_m);
        let free_space = friis * friis;
        let (tx_gain, rx_gain, polarization, shadow, tx_blocked, rx_blocked, path) = if plain {
            (1.0, 1.0, 1.0, 1.0, false, false, 1.0)
        } else {
            let antennas = LinkAntennas {
                tx: self.installation(r.tx, r.carrier_uhz)?,
                rx: self.installation(r.rx, r.carrier_uhz)?,
            };
            let g = antennas.evaluate(&lt);
            let factor = |blocked: bool, inst: &Installation| match (&inst.airframe, blocked) {
                (Some(a), true) => a.shadow_factor() * a.shadow_factor(),
                _ => 1.0,
            };
            let shadow =
                factor(g.state.tx_blocked, &antennas.tx) * factor(g.state.rx_blocked, &antennas.rx);
            (
                g.tx_gain,
                g.rx_gain,
                g.polarization,
                shadow,
                g.state.tx_blocked,
                g.state.rx_blocked,
                g.gain.norm_sqr(),
            )
        };
        // Without propagation the power is exactly the free-space product.
        let (obstructed, diffraction_loss_db, path) = match &self.propagation {
            None => (false, 0.0, path),
            Some(p) => {
                let d = self.diffraction(p, r, &lt)?;
                let v = d.voltage_factor;
                (d.obstructed, d.loss_db, path * (v * v))
            }
        };
        let delay_s = lt.tau_s + self.excess(r, &lt)?.group_s();
        Ok(LinkReport {
            emit_time: r.emit_time,
            delay_s,
            arrival: arrival(r.emit_time, delay_s)?,
            range_m: lt.range_m,
            free_space,
            tx_gain,
            rx_gain,
            polarization,
            shadow,
            tx_blocked,
            rx_blocked,
            obstructed,
            diffraction_loss_db,
            received_power_w: r.power_w * free_space * path,
        })
    }

    /// Delays alone at both instants (the same arrivals as [`Self::query`]),
    /// with the end extended by [`REFLECTED_WINDOW_PS`] when reflection is modelled.
    fn arrival_span(
        &self,
        request: &LinkRequest,
        last_emit: TruthTime,
    ) -> Result<ArrivalSpan, String> {
        let (first, _) = self.light_time(request)?;
        let request_last = LinkRequest {
            emit_time: last_emit,
            ..*request
        };
        let (last, _) = self.light_time(&request_last)?;
        let (excess, excess_last) = (
            self.excess(request, &first)?,
            self.excess(&request_last, &last)?,
        );
        let mut end = arrival(last_emit, last.tau_s + excess_last.group_s())?;
        // Another ray, a model boundary between the two instants, or the receiver's
        // motion during the excess delay can move an arrival slightly.
        let mut early = TruthDuration::ZERO;
        let reflection = self.propagation.as_ref().is_some_and(|p| p.reflection);
        let delayed = [excess, excess_last]
            .iter()
            .any(|e| *e != Excess::default());
        if let Some(model) = &self.atmosphere
            && (delayed || reflection)
        {
            let carrier_hz = request.carrier_uhz as f64 * 1e-6;
            let spread = |lt: &LightTime| {
                excess_spread_ps(model, &lt.tx, &lt.rx, carrier_hz).map_err(|e| e.to_string())
            };
            let spread = spread(&first)?.max(spread(&last)?);
            early = TruthDuration::from_ps(spread);
            end = end
                .checked_add(early)
                .map_err(|_| "the delayed arrival overflows truth time".to_owned())?;
        }
        if reflection {
            end = end
                .as_ps()
                .checked_add(REFLECTED_WINDOW_PS)
                .map(TruthTime::from_ps)
                .ok_or_else(|| "the reflected arrival overflows truth time".to_owned())?;
        }
        Ok(ArrivalSpan {
            first: arrival(request.emit_time, first.tau_s + excess.group_s())?,
            first_delay_s: first.tau_s + excess.group_s(),
            last: end,
            early,
        })
    }

    fn aircraft(
        &self,
        antenna: AntennaId,
        at: TruthTime,
    ) -> Result<iqsim_waveform::mode_s::Aircraft, String> {
        let end = self.ends.get(antenna.0 as usize).ok_or("unknown antenna")?;
        let state = end.platform.state_at(at).map_err(|e| e.to_string())?;
        let g = state.position.to_geodetic().map_err(|e| e.to_string())?;
        Ok(iqsim_waveform::mode_s::Aircraft {
            latitude: g.lat_deg(),
            longitude: g.lon_deg(),
            altitude_ft: self.pressure_altitude_ft(antenna, at)?,
            ned: iqsim_geo::LocalNed::new(g)
                .vector_to_ned(state.velocity)
                .to_array(),
        })
    }

    fn pressure_altitude_ft(&self, antenna: AntennaId, at: TruthTime) -> Result<f64, String> {
        let end = self
            .ends
            .get(antenna.0 as usize)
            .ok_or_else(|| format!("unknown antenna {}", antenna.0))?;
        let model = self
            .altitude
            .as_ref()
            .ok_or_else(|| "no altitude model is set".to_owned())?;
        let state = end
            .platform
            .state_at(at)
            .map_err(|e| format!("{}: {e}", end.name))?;
        let geodetic = state
            .position
            .to_geodetic()
            .map_err(|e| format!("{}: {e}", end.name))?;
        model
            .pressure_altitude_ft(geodetic)
            .map_err(|e| format!("{}: {e}", end.name))
    }
}
