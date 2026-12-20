//! Antenna installations and the complex gain of one propagation path (contracts
//! §15.4–§15.6).
//!
//! An [`Installation`] is an antenna on a platform: its pattern, its orientation
//! `q_body_ant`, its phase centre's lever arm and the platform's airframe. A
//! [`LinkAntennas`] pairs a transmit and a receive installation, and
//! [`LinkAntennas::evaluate`] turns a light-time solution into the path's complex
//! gain:
//!
//! - **Directions.** `k̂` is the unit vector from the transmitter's phase centre (at
//!   the emission instant) to the receiver's (at the receive instant), in ECI. The
//!   transmitter sees `k̂` rotated into its antenna frame **at the emission instant**
//!   (ECI → ECEF with the Earth angle at that instant, then `q_ecef_body*`, then
//!   `q_body_ant*`); the receiver sees `−k̂` **at the receive instant**. So a TX
//!   gain is the gain when the signal left, an RX gain the gain when it arrived (plan
//!   "When gains are evaluated"). Velocity aberration (≤ |v|/c ≈ 2.5·10⁻⁵ rad at LEO
//!   speeds) is not modelled.
//! - **Gain and polarization.** Both far fields are rotated into ECI and coupled with
//!   [`coupling`]: `c = E_tx · E_rx`, so `|c|² = G_tx·G_rx·p` with p the polarization
//!   efficiency, and arg c is the sum of both pattern phases and the polarization
//!   phase. An agnostic end (isotropic, or an array of isotropic elements) adapts to
//!   its partner's polarization and keeps its own complex amplitude `A` (its `e_θ`,
//!   e.g. an array factor): with one agnostic end, `c = A·|E_other|` (the partner's
//!   pattern phase and sign are dropped, so a smooth zero of the partner's pattern is
//!   a kink |a| that the fitter refines around); with both, `c = A_tx·A_rx`. For the
//!   isotropic antenna A = 1.
//! - **Blockage.** Each end's ray (from its lever arm along its direction, body frame)
//!   is tested against its own platform's airframe; a blocked end multiplies `c` by
//!   that airframe's shadow factor.
//! - **State.** The regions of both patterns and both blockage flags form a
//!   [`GainState`]: the gain is smooth while the state is constant, and may step or
//!   kink where it changes, so the fitter splits there.

use std::sync::Arc;

use iqsim_core::AcqInstant;
use iqsim_geo::light_time::{LightTime, PathEnd};
use iqsim_geo::{EarthOrientation, Quat, Vec3};

use crate::airframe::Airframe;
use crate::complex::C64;
use crate::jones::{CVec3, coupling, spherical};
use crate::parametric::Isotropic;
use crate::pattern::Pattern;

/// An antenna installed on a platform.
#[derive(Clone, Debug)]
pub struct Installation {
    /// The pattern (antenna frame).
    pub pattern: Arc<dyn Pattern>,
    /// Antenna frame → body frame.
    pub q_body_ant: Quat,
    /// Phase centre offset from the platform origin, body frame, metres. The
    /// light-time solver uses it through `iqsim_geo::Mounted`; here it is the origin
    /// of the blockage ray.
    pub lever_arm_body_m: Vec3,
    /// The platform's airframe, if it has one.
    pub airframe: Option<Arc<Airframe>>,
    /// A mechanical scan rotating the antenna frame (an SSR), if any.
    pub scan: Option<Scan>,
}

/// A mechanical azimuth scan (contracts §17.2): the antenna frame turns about the
/// platform's body z axis (down) through the phase centre, clockwise seen from above,
/// at one revolution per `period_ps`. At truth time t the rotation angle is
/// `azimuth0 + 2π·(t mod period)/period`, so `q_body_ant(t) = q_z(angle) ⊗ q_body_ant`.
/// The phase is taken from the integer picoseconds modulo the period (plus the
/// instant's fraction), so it stays exact over any run length. The phase centre does
/// not move.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Scan {
    /// Revolution period, ps (> 0).
    pub period_ps: i64,
    /// Rotation angle at truth time 0, rad.
    pub azimuth0_rad: f64,
}

impl Scan {
    /// The rotation angle at `t`, rad (not wrapped beyond `azimuth0 + 2π`).
    pub fn angle_rad(&self, t: AcqInstant) -> f64 {
        let p = self.period_ps.max(1);
        let m = t.ps().as_ps().rem_euclid(p) as f64;
        let frac = t.frac() as f64 * (1.0 / 18_446_744_073_709_551_616.0);
        let turn = (m + frac) / p as f64;
        self.azimuth0_rad + 2.0 * core::f64::consts::PI * turn
    }

    /// The scan rotation at `t` (body → body, about body z).
    pub fn rotation(&self, t: AcqInstant) -> Quat {
        Quat::from_axis_angle(Vec3::new(0.0, 0.0, 1.0), self.angle_rad(t))
    }
}

impl Installation {
    /// Antenna frame → body frame at `t` (the mount orientation, turned by the scan).
    pub fn q_body_ant_at(&self, t: AcqInstant) -> Quat {
        match &self.scan {
            None => self.q_body_ant,
            Some(s) => s.rotation(t) * self.q_body_ant,
        }
    }

    /// An isotropic antenna at the platform origin, without an airframe.
    pub fn isotropic() -> Self {
        Self {
            pattern: Arc::new(Isotropic),
            q_body_ant: Quat::IDENTITY,
            lever_arm_body_m: Vec3::ZERO,
            airframe: None,
            scan: None,
        }
    }

    /// Whether this installation cannot change a path's gain: an agnostic pattern of
    /// unit gain and no airframe.
    pub fn is_trivial(&self) -> bool {
        self.pattern.polarization_agnostic()
            && self.pattern.peak_gain() == 1.0
            && self.airframe.is_none()
    }
}

/// Where a path's gain may be discontinuous: it is smooth while this is constant.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct GainState {
    /// Transmit pattern region ([`Pattern::region`]).
    pub tx_region: u32,
    /// Receive pattern region.
    pub rx_region: u32,
    /// The transmit ray is blocked by the transmitter's airframe.
    pub tx_blocked: bool,
    /// The receive ray is blocked by the receiver's airframe.
    pub rx_blocked: bool,
}

/// The complex gain of one path at one sample.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkGain {
    /// Complex voltage factor including reflection (when present) and shadows.
    pub gain: C64,
    /// Transmit gain along the departure ray, linear.
    pub tx_gain: f64,
    /// Receive gain looking back along the arrival ray, linear.
    pub rx_gain: f64,
    /// Polarization efficiency |ρ|² (1 with an agnostic end on a direct ray).
    /// On a reflected ray this includes the surface's coherent power transfer.
    pub polarization: f64,
    /// Regions and blockage.
    pub state: GainState,
    /// Departure direction, transmit antenna frame.
    pub tx_dir_ant: Vec3,
    /// Look direction opposite arrival, receive antenna frame.
    pub rx_dir_ant: Vec3,
}

/// The two installations of a path.
#[derive(Clone, Debug)]
pub struct LinkAntennas {
    /// Transmit end.
    pub tx: Installation,
    /// Receive end.
    pub rx: Installation,
}

/// One specular interaction in ECI. Both rays are unit travel directions.
/// The field coefficients include any coherent roughness reduction.
#[derive(Clone, Copy, Debug)]
pub struct Reflection {
    /// Direction from transmitter to surface.
    pub incident: Vec3,
    /// Direction from surface to receiver.
    pub reflected: Vec3,
    /// Unit outward normal at the bounce.
    pub normal: Vec3,
    /// Voltage ratio perpendicular to the incidence plane (s).
    pub horizontal: C64,
    /// Voltage ratio in the incidence plane (p), with p = travel × s on each leg.
    pub vertical: C64,
}

/// `v` with each real part mapped by `f` (a rotation).
fn map(v: CVec3, f: impl Fn(Vec3) -> Vec3) -> CVec3 {
    let re = f(Vec3::new(v.x.re, v.y.re, v.z.re));
    let im = f(Vec3::new(v.x.im, v.y.im, v.z.im));
    CVec3 {
        x: C64::new(re.x, im.x),
        y: C64::new(re.y, im.y),
        z: C64::new(re.z, im.z),
    }
}

/// One end's view: antenna-frame direction, body-frame direction, field in ECI.
struct EndView {
    dir_ant: Vec3,
    dir_body: Vec3,
    field_eci: CVec3,
    /// The complex amplitude of an agnostic pattern (its θ̂ component).
    scalar: C64,
    gain: f64,
    region: u32,
    agnostic: bool,
}

fn view(inst: &Installation, at: AcqInstant, q_ecef_body: Quat, dir_eci: Vec3) -> EndView {
    let earth = EarthOrientation::at(at);
    let q_body_ant = inst.q_body_ant_at(at);
    let dir_body = q_ecef_body.conj().rotate(earth.vector_to_ecef(dir_eci));
    let dir_ant = q_body_ant.conj().rotate(dir_body).normalized();
    let f = inst.pattern.field(dir_ant);
    let s = spherical(dir_ant);
    let field_ant = f.to_vector(&s);
    let field_eci = map(field_ant, |v| {
        earth.vector_to_eci(q_ecef_body.rotate(q_body_ant.rotate(v)))
    });
    EndView {
        dir_ant,
        dir_body,
        field_eci,
        scalar: f.e_theta,
        gain: f.gain(),
        region: inst.pattern.region(dir_ant),
        agnostic: inst.pattern.polarization_agnostic(),
    }
}

impl LinkAntennas {
    /// Isotropic at both platform origins, no airframes. Direct gain is exactly 1.
    pub fn isotropic() -> Self {
        Self {
            tx: Installation::isotropic(),
            rx: Installation::isotropic(),
        }
    }

    /// Whether the direct gain is exactly 1 everywhere (both ends trivial).
    /// Reflected paths still require the surface interaction.
    pub fn is_trivial(&self) -> bool {
        self.tx.is_trivial() && self.rx.is_trivial()
    }

    /// `√(G_tx,peak · G_rx,peak)`: the amplitude factor of both antennas at peak gain
    /// with matched polarization and no blockage (contracts §2, V_ref).
    pub fn reference_gain(&self) -> f64 {
        libm::sqrt(self.tx.pattern.peak_gain() * self.rx.pattern.peak_gain())
    }

    /// The path's complex gain for the light-time solution `lt` (module docs). The
    /// trajectories in `lt` must be the antennas' phase centres.
    pub fn evaluate(&self, lt: &LightTime) -> LinkGain {
        let k = (lt.rx.position_eci.vec() - lt.tx.position_eci.vec()).normalized();
        let tx = view(&self.tx, lt.tx.instant, lt.tx.state.q_ecef_body, k);
        let rx = view(&self.rx, lt.rx.instant, lt.rx.state.q_ecef_body, -k);
        let (gain, polarization) = if tx.agnostic && rx.agnostic {
            (tx.scalar * rx.scalar, 1.0)
        } else if tx.agnostic {
            (tx.scalar.scale(libm::sqrt(rx.gain)), 1.0)
        } else if rx.agnostic {
            (rx.scalar.scale(libm::sqrt(tx.gain)), 1.0)
        } else {
            let c = coupling(tx.field_eci, rx.field_eci);
            let g = tx.gain * rx.gain;
            let p = if g > 0.0 { c.norm_sqr() / g } else { 0.0 };
            (c, p)
        };
        self.finish(tx, rx, gain, polarization)
    }

    /// Evaluate both installations on the rays of a solved bounce (§26.4).
    /// Supply endpoint states at emission and reception, respectively. This
    /// includes neither geometric spreading nor propagation phase.
    pub fn evaluate_reflected(&self, tx: &PathEnd, rx: &PathEnd, ray: Reflection) -> LinkGain {
        let tx = view(&self.tx, tx.instant, tx.state.q_ecef_body, ray.incident);
        let rx = view(&self.rx, rx.instant, rx.state.q_ecef_body, -ray.reflected);
        // Average both tangents for reciprocity. At normal incidence the
        // incidence plane is arbitrary and Γp = −Γs.
        let cross = ray.normal.cross(ray.incident + ray.reflected);
        let s = if cross.norm() < 1e-12 {
            spherical(ray.normal).theta_hat
        } else {
            cross.normalized()
        };
        let project = |end: &EndView, k: Vec3| {
            let p = k.cross(s).normalized();
            // Reconstruct s to keep an orthonormal frame even near the pole.
            (end.field_eci.project(p.cross(k)), end.field_eci.project(p))
        };
        let (th, tv) = project(&tx, ray.incident);
        let (rh, rv) = project(&rx, ray.reflected);
        let gain = match (tx.agnostic, rx.agnostic) {
            (false, false) => th * ray.horizontal * rh + tv * ray.vertical * rv,
            (true, true) => tx.scalar * rx.scalar * ray.horizontal,
            // Match the partner before reflection, preserving its relative
            // polarization weights. Transport between the two look directions
            // leaves s unchanged and reverses p in the travel bases.
            (true, false) => tx.scalar * ray.matched(rh, rv, rx.gain),
            (false, true) => rx.scalar * ray.matched(th, tv, tx.gain),
        };
        let g = tx.gain * rx.gain;
        let polarization = if g > 0.0 { gain.norm_sqr() / g } else { 0.0 };
        self.finish(tx, rx, gain, polarization)
    }

    fn finish(&self, tx: EndView, rx: EndView, mut gain: C64, polarization: f64) -> LinkGain {
        let blocked = |inst: &Installation, v: &EndView| {
            inst.airframe
                .as_ref()
                .is_some_and(|a| a.blocked(inst.lever_arm_body_m, v.dir_body))
        };
        let tx_blocked = blocked(&self.tx, &tx);
        let rx_blocked = blocked(&self.rx, &rx);
        if tx_blocked && let Some(a) = &self.tx.airframe {
            gain = gain.scale(a.shadow_factor());
        }
        if rx_blocked && let Some(a) = &self.rx.airframe {
            gain = gain.scale(a.shadow_factor());
        }
        LinkGain {
            gain,
            tx_gain: tx.gain,
            rx_gain: rx.gain,
            polarization,
            state: GainState {
                tx_region: tx.region,
                rx_region: rx.region,
                tx_blocked,
                rx_blocked,
            },
            tx_dir_ant: tx.dir_ant,
            rx_dir_ant: rx.dir_ant,
        }
    }
}

impl Reflection {
    fn matched(self, h: C64, v: C64, gain: f64) -> C64 {
        if gain == 0.0 {
            return C64::ZERO;
        }
        (self.horizontal * h.norm_sqr() - self.vertical * v.norm_sqr())
            .scale(1.0 / libm::sqrt(gain))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::airframe::Cylinder;
    use crate::parametric::Dipole;
    use iqsim_core::{AcqInstant, TruthTime};
    use iqsim_geo::light_time::solve_receive;
    use iqsim_geo::{Geodetic, Static};

    /// A ground antenna on a level platform (body x north, y east, z down) with
    /// antenna frame `q_body_ant`.
    fn dipole(q_body_ant: Quat) -> Installation {
        Installation {
            pattern: Arc::new(Dipole::short().unwrap()),
            q_body_ant,
            lever_arm_body_m: Vec3::ZERO,
            airframe: None,
            scan: None,
        }
    }

    /// Antenna z up (a vertical dipole).
    fn up() -> Quat {
        Quat::from_euler_zyx(0.0, 0.0, core::f64::consts::PI)
    }

    /// Antenna z east (a horizontal dipole across a north-south path).
    fn east() -> Quat {
        Quat::from_euler_zyx(0.0, 0.0, -core::f64::consts::FRAC_PI_2)
    }

    /// Transmitter 10 km north of the receiver, both 10 m up.
    fn path(link: &LinkAntennas) -> LinkGain {
        let tx = Static::new(Geodetic::from_degrees(0.09, 0.0, 10.0), Quat::IDENTITY);
        let rx = Static::new(Geodetic::from_degrees(0.0, 0.0, 10.0), Quat::IDENTITY);
        let t = AcqInstant::from_truth_time(TruthTime::EPOCH);
        link.evaluate(&solve_receive(&rx, &tx, t).unwrap())
    }

    #[test]
    fn a_scanning_ssr_points_where_its_scan_angle_says() {
        use crate::parametric::{SsrAntenna, SsrChannel, SsrParams};
        let ssr = SsrAntenna::new(SsrParams {
            az_beamwidth_deg: 2.4,
            el_peak_deg: 3.0,
            el_cutoff_deg: -5.0,
            control_fill_db: -15.0,
            channel: SsrChannel::Sum,
        })
        .unwrap();
        // Boresight north at azimuth 0 (pitch 90°), one turn in 4 s, starting west.
        let inst = |az0: f64| Installation {
            pattern: Arc::new(ssr),
            q_body_ant: Quat::from_euler_zyx(0.0, core::f64::consts::FRAC_PI_2, 0.0),
            scan: Some(Scan {
                period_ps: 4_000_000_000_000,
                azimuth0_rad: az0,
            }),
            ..Installation::isotropic()
        };
        let tx = Static::new(Geodetic::from_degrees(0.09, 0.0, 10.0), Quat::IDENTITY);
        let rx = Static::new(Geodetic::from_degrees(0.0, 0.0, 10.0), Quat::IDENTITY);
        let gain = |az0: f64, t_ps: i64| {
            let link = LinkAntennas {
                tx: Installation::isotropic(),
                rx: inst(az0),
            };
            let t = AcqInstant::from_truth_time(TruthTime::from_ps(t_ps));
            link.evaluate(&solve_receive(&rx, &tx, t).unwrap()).rx_gain
        };
        let west = -core::f64::consts::FRAC_PI_2;
        let on = gain(0.0, 0);
        // A quarter turn later the beam points east (clockwise from above), then
        // south; a beam that started west reaches north after a quarter turn.
        assert!(on > 100.0, "{on}");
        assert!(gain(0.0, 1_000_000_000_000) < on * 1e-2);
        assert!(gain(0.0, 2_000_000_000_000) < on * 1e-2);
        assert!((gain(west, 1_000_000_000_000) - on).abs() < on * 1e-6);
        // Whole turns repeat, over any run length (only the Earth angle's rounding
        // differs).
        assert!((gain(0.0, 4_000_000_000_000 * 1000) - on).abs() < on * 1e-9);
        // 1.2° off boresight (half the 2.4° beamwidth) is half power.
        let s = Scan {
            period_ps: 4_000_000_000_000,
            azimuth0_rad: 0.0,
        };
        let t_half = (1.2 / 360.0 * 4e12) as i64;
        let a = s.angle_rad(AcqInstant::from_truth_time(TruthTime::from_ps(t_half)));
        assert!((a.to_degrees() - 1.2).abs() < 1e-9);
        let r = gain(0.0, t_half) / on;
        assert!((r - 0.5).abs() < 0.01, "{r}");
        // Symmetric about boresight, up to the transmitter's Earth-rotation motion
        // during the light time (≈ 1.5 µrad here).
        assert!((gain(0.0, -t_half) / on - r).abs() < 1e-3);
    }

    #[test]
    fn isotropic_ends_have_unit_gain() {
        let g = path(&LinkAntennas::isotropic());
        assert_eq!(g.gain, C64::ONE);
        assert_eq!(g.polarization, 1.0);
        assert_eq!(g.state, GainState::default());
        assert!(LinkAntennas::isotropic().is_trivial());
    }

    #[test]
    fn co_and_cross_polarized_dipoles() {
        // Two vertical short dipoles broadside: 1.5 each, matched (the chord tilts
        // by 10 km / 2R ≈ 8·10⁻⁴ rad from horizontal).
        let co = LinkAntennas {
            tx: dipole(up()),
            rx: dipole(up()),
        };
        let g = path(&co);
        assert!((g.gain.abs() - 1.5).abs() < 1e-5, "{:?}", g.gain);
        assert!((g.tx_gain - 1.5).abs() < 1e-5 && (g.rx_gain - 1.5).abs() < 1e-5);
        assert!((g.polarization - 1.0).abs() < 1e-12);
        assert!((co.reference_gain() - 1.5).abs() < 1e-15);
        assert!(!co.is_trivial());
        // A horizontal receive dipole across the path: full gain, cross-polarized.
        let cross = LinkAntennas {
            tx: dipole(up()),
            rx: dipole(east()),
        };
        let g = path(&cross);
        assert!((g.rx_gain - 1.5).abs() < 1e-5);
        assert!(g.polarization < 1e-12, "{}", g.polarization);
        assert!(g.gain.abs() < 1e-5);
        // The same horizontal dipole facing an isotropic (agnostic) end is matched.
        let agnostic = LinkAntennas {
            tx: Installation::isotropic(),
            rx: dipole(east()),
        };
        let g = path(&agnostic);
        assert_eq!(g.polarization, 1.0);
        assert!((g.gain.re - libm::sqrt(1.5)).abs() < 1e-5 && g.gain.im == 0.0);
    }

    /// Review regression: an array of isotropic elements is agnostic but keeps its
    /// array factor's phase (it was dropped: c was √(G_tx·G_rx)).
    #[test]
    fn an_agnostic_array_keeps_its_phase() {
        use crate::parametric::Array;
        // Two isotropic elements 0.3 λ apart along north (body x = antenna x), weights
        // 1 and j: the factor toward north has a phase of neither 0 nor π.
        let array = Array::new(
            Arc::new(Isotropic),
            vec![Vec3::ZERO, Vec3::new(0.3, 0.0, 0.0)],
            vec![C64::ONE, C64::J],
        )
        .unwrap();
        let inst = Installation {
            pattern: Arc::new(array.clone()),
            ..Installation::isotropic()
        };
        let link = LinkAntennas {
            tx: Installation::isotropic(),
            rx: inst,
        };
        let g = path(&link);
        // The receiver sees the transmitter to the north, slightly below the
        // horizontal (Earth curvature): the array's own field there.
        let a = array.field(g.rx_dir_ant).e_theta;
        assert!((g.gain - a).abs() < 1e-15, "{:?} vs {a:?}", g.gain);
        assert!(g.gain.im.abs() > 0.1, "{:?}", g.gain);
        // Facing a dipole, the array's phase stays and the dipole adapts.
        let link = LinkAntennas {
            tx: dipole(up()),
            rx: link.rx,
        };
        let g = path(&link);
        let want = a.scale(libm::sqrt(g.tx_gain));
        assert!((g.gain - want).abs() < 1e-15, "{:?} vs {want:?}", g.gain);
    }

    #[test]
    fn a_blocked_end_applies_its_shadow_loss() {
        // A cylinder 5 m north of the receiver, across the path.
        let wall = Airframe::new(
            vec![Cylinder {
                start: Vec3::new(5.0, -3.0, 0.0),
                end: Vec3::new(5.0, 3.0, 0.0),
                radius_m: 1.0,
            }],
            Vec::new(),
            20.0,
        )
        .unwrap();
        let mut rx = dipole(up());
        rx.airframe = Some(Arc::new(wall));
        let open = path(&LinkAntennas {
            tx: dipole(up()),
            rx: dipole(up()),
        });
        let shadowed = path(&LinkAntennas {
            tx: dipole(up()),
            rx: rx.clone(),
        });
        assert!(shadowed.state.rx_blocked && !shadowed.state.tx_blocked);
        assert!((shadowed.gain.abs() / open.gain.abs() - 0.1).abs() < 1e-12);
        // The same wall behind the receiver (south) does not block.
        rx.lever_arm_body_m = Vec3::new(10.0, 0.0, 0.0);
        let behind = path(&LinkAntennas {
            tx: dipole(up()),
            rx,
        });
        assert!(!behind.state.rx_blocked);
    }
}
