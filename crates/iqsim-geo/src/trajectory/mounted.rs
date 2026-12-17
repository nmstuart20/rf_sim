//! An antenna phase centre carried by a platform (prompt 10, contracts §15.4).

use std::sync::Arc;

use iqsim_core::{AcqInstant, TruthTime};

use super::{Span, State, Trajectory};
use crate::{Ecef, GeoError, Vec3};

/// The trajectory of a point fixed in a platform's body frame: an antenna phase centre
/// at lever arm `l` (body coordinates, metres) from the platform origin.
///
/// With `R` the body → ECEF rotation (`q_ecef_body`) and ω the body angular rate
/// relative to ECEF (body axes), so that `dR/dt = R·[ω]×`:
///
/// - position `p + R·l`;
/// - velocity `v + R·(ω × l)`;
/// - acceleration `a + R·(ω × (ω × l))`. The angular-acceleration term `R·(α × l)`
///   is **left out**: trajectories do not carry α. Nothing on the render path uses
///   acceleration; [`super::Lookback`] does, for its 1 s extrapolation before a span
///   start, where α·|l|·dt²/2 over a light time is far below every budget.
///
/// Attitude and angular rate are the platform's. Span and knots are the platform's
/// (a lever arm moves no discontinuity). A zero lever arm returns the platform state
/// bit for bit.
#[derive(Clone, Debug)]
pub struct Mounted {
    inner: Arc<dyn Trajectory>,
    lever_arm_body_m: Vec3,
}

impl Mounted {
    /// The point at `lever_arm_body_m` on `inner`'s body.
    pub fn new(inner: Arc<dyn Trajectory>, lever_arm_body_m: Vec3) -> Result<Self, GeoError> {
        if !lever_arm_body_m.to_array().iter().all(|v| v.is_finite()) {
            return Err(GeoError::NonFinite("lever arm"));
        }
        Ok(Self {
            inner,
            lever_arm_body_m,
        })
    }

    /// The lever arm, body metres.
    pub const fn lever_arm_body_m(&self) -> Vec3 {
        self.lever_arm_body_m
    }

    /// The platform trajectory.
    pub fn inner(&self) -> &Arc<dyn Trajectory> {
        &self.inner
    }
}

impl Trajectory for Mounted {
    fn state(&self, t: AcqInstant) -> Result<State, GeoError> {
        let s = self.inner.state(t)?;
        let l = self.lever_arm_body_m;
        if l == Vec3::ZERO {
            return Ok(s);
        }
        let q = s.q_ecef_body;
        let w = s.angular_rate_body;
        let w_l = w.cross(l);
        Ok(State {
            position: Ecef::from_vec(s.position.vec() + q.rotate(l)),
            velocity: s.velocity + q.rotate(w_l),
            acceleration: s.acceleration + q.rotate(w.cross(w_l)),
            ..s
        })
    }

    fn span(&self) -> Span {
        self.inner.span()
    }

    fn knots(&self, from: TruthTime, to: TruthTime) -> Vec<TruthTime> {
        self.inner.knots(from, to)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::altitude::AltitudeModel;
    use crate::trajectory::{
        AttitudeMode, FlatGround, Flight, Heights, Limits, Primitive, Start, TurnDirection,
        TurnEnd, TurnRate,
    };
    use crate::{Geodetic, Quat, Static};
    use iqsim_core::TruthDuration;

    fn turning() -> Arc<dyn Trajectory> {
        let model = AltitudeModel::default();
        let start = Start {
            time: TruthTime::EPOCH,
            position: Geodetic::from_degrees(51.0, -1.0, 3000.0),
            speed_m_s: 120.0,
            track_rad: Some(0.3),
        };
        let f = Flight::maneuvers(
            start,
            Limits::default(),
            AttitudeMode::COORDINATED,
            &[Primitive::Turn {
                rate: TurnRate::Bank(30_f64.to_radians()),
                direction: Some(TurnDirection::Right),
                end: TurnEnd::Duration(TruthDuration::from_secs(60).unwrap()),
            }],
            Heights {
                model: &model,
                ground: &FlatGround::ELLIPSOID,
            },
        )
        .unwrap();
        Arc::new(f)
    }

    #[test]
    fn zero_lever_arm_is_the_platform() {
        let p = turning();
        let m = Mounted::new(Arc::clone(&p), Vec3::ZERO).unwrap();
        let t = TruthTime::from_ps(20_000_000_000_000);
        assert_eq!(m.state_at(t).unwrap(), p.state_at(t).unwrap());
        assert_eq!(m.span(), p.span());
    }

    #[test]
    fn static_lever_arm_is_rotated_into_ecef() {
        // Heading 090: body x (nose) points east. A 20 m forward arm moves the point
        // 20 m east.
        let g = Geodetic::from_degrees(0.0, 0.0, 0.0);
        let p: Arc<dyn Trajectory> = Arc::new(Static::new(
            g,
            Quat::from_euler_zyx(90_f64.to_radians(), 0.0, 0.0),
        ));
        let m = Mounted::new(Arc::clone(&p), Vec3::new(20.0, 0.0, 0.0)).unwrap();
        let s = m.state_at(TruthTime::EPOCH).unwrap();
        let d = s.position.vec() - p.state_at(TruthTime::EPOCH).unwrap().position.vec();
        // East at (0°, 0°) is ECEF +y.
        assert!((d - Vec3::new(0.0, 20.0, 0.0)).norm() < 1e-9, "{d:?}");
        assert_eq!(s.velocity, Vec3::ZERO);
    }

    #[test]
    fn velocity_and_acceleration_match_finite_differences() {
        // A banked turn rotates the body, so the arm adds ω × l and ω × (ω × l).
        let m = Mounted::new(turning(), Vec3::new(10.0, -8.0, 2.5)).unwrap();
        let t0 = 30_000_000_000_000_i64; // inside the steady turn
        let h = 1_000_000_000_i64; // 1 ms
        let at = |dt: i64| m.state_at(TruthTime::from_ps(t0 + dt)).unwrap();
        let (sm, s0, sp) = (at(-h), at(0), at(h));
        let hs = 1e-3;
        let v_fd = (sp.position.vec() - sm.position.vec()) * (1.0 / (2.0 * hs));
        assert!(
            (v_fd - s0.velocity).norm() < 1e-4,
            "{v_fd:?} {:?}",
            s0.velocity
        );
        let a_fd =
            (sp.position.vec() - s0.position.vec() * 2.0 + sm.position.vec()) * (1.0 / (hs * hs));
        // In a steady turn α ≈ 0, so the omitted α × l term is negligible here.
        assert!((a_fd - s0.acceleration).norm() < 2e-2, "{a_fd:?}");
    }
}
