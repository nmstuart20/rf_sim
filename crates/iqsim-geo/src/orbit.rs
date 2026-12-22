//! SGP4 TEME states, aligned once at the scenario epoch to the §12 Earth spin.
use iqsim_core::{AcqInstant, TruthTime};
use sgp4::{Constants, Elements, MinutesSinceEpoch};

use crate::{EarthOrientation, Eci, GeoError, Mat3, Quat, Span, State, Trajectory, Vec3};

/// Immutable WGS72/AFSPC propagator with geocentric nadir pointing.
#[derive(Debug)]
pub struct Orbit {
    constants: Constants,
    delta_ns: i128,
    gmst: f64,
}

fn invalid(e: impl std::fmt::Display) -> GeoError {
    GeoError::Trajectory(format!("SGP4: {e}"))
}

impl Orbit {
    /// Parse a single two-line or named three-line element set at the given UTC run epoch.
    pub fn tle(text: &str, seconds: i64, nanos: u32) -> Result<Self, GeoError> {
        let lines: Vec<_> = text.lines().collect();
        let (a, b) = match lines.as_slice() {
            [a, b] | [_, a, b] => (a, b),
            _ => return Err(invalid("expected one TLE")),
        };
        let e = Elements::from_tle(None, a.as_bytes(), b.as_bytes()).map_err(invalid)?;
        Self::new(e, seconds, nanos)
    }

    /// Parse a single Earth/TEME/UTC SGP4 OMM JSON object.
    pub fn omm(text: &str, seconds: i64, nanos: u32) -> Result<Self, GeoError> {
        let mut v: serde_json::Value = serde_json::from_str(text).map_err(invalid)?;
        for (key, expected) in [
            ("CENTER_NAME", "EARTH"),
            ("REF_FRAME", "TEME"),
            ("TIME_SYSTEM", "UTC"),
            ("MEAN_ELEMENT_THEORY", "SGP4"),
        ] {
            if v.get(key).is_some_and(|x| x != expected) {
                return Err(invalid(format!("expected {key} = {expected}")));
            }
        }
        if let Some(s) = v
            .get("EPOCH")
            .and_then(|s| s.as_str())
            .and_then(|s| s.strip_suffix('Z'))
        {
            v["EPOCH"] = s.to_owned().into();
        }
        Self::new(serde_json::from_value(v).map_err(invalid)?, seconds, nanos)
    }

    fn new(e: Elements, seconds: i64, nanos: u32) -> Result<Self, GeoError> {
        if nanos >= 1_000_000_000
            || e.ephemeris_type != 0
            || !(0.0..=180.0).contains(&e.inclination)
            || ![
                e.eccentricity,
                e.mean_motion,
                e.mean_anomaly,
                e.drag_term,
                e.argument_of_perigee,
                e.right_ascension,
                e.mean_motion_dot,
                e.mean_motion_ddot,
            ]
            .iter()
            .all(|x| x.is_finite())
        {
            return Err(invalid("invalid epoch, ephemeris type or elements"));
        }
        let utc = e.datetime.and_utc();
        let delta_ns = (i128::from(seconds) - i128::from(utc.timestamp())) * 1_000_000_000
            + i128::from(nanos)
            - i128::from(utc.timestamp_subsec_nanos());
        let years = ((seconds as f64 - 946_728_000.0) + f64::from(nanos) * 1e-9) / 31_557_600.0;
        Ok(Self {
            constants: Constants::from_elements_afspc_compatibility_mode(&e).map_err(invalid)?,
            delta_ns,
            gmst: sgp4::iau_epoch_to_sidereal_time(years),
        })
    }

    fn teme(&self, minutes: f64) -> Result<(Vec3, Vec3), GeoError> {
        let s = self
            .constants
            .propagate_afspc_compatibility_mode(MinutesSinceEpoch(minutes))
            .map_err(invalid)?;
        let metres = |[x, y, z]: [f64; 3]| Vec3::new(x, y, z) * 1000.0;
        let p = metres(s.position);
        let v = metres(s.velocity);
        if !p.norm().is_finite()
            || p.norm() < 6_356_752.0
            || !v.norm().is_finite()
            || p.cross(v).norm() <= 0.0
        {
            return Err(invalid("invalid or decayed orbit"));
        }
        Ok((p, v))
    }
}

impl Trajectory for Orbit {
    fn state(&self, t: AcqInstant) -> Result<State, GeoError> {
        let ps = self.delta_ns * 1000 + i128::from(t.ps().as_ps());
        let minutes = (ps as f64 + t.frac() as f64 / 18_446_744_073_709_551_616.0) / 6e13;
        let (r, v) = self.teme(minutes)?;
        // Differentiate the returned velocity and LVLH axes with a centered
        // 100 ms stencil, rotating both endpoints into their own Earth frames.
        let pose = |r: Vec3, v: Vec3, dt: f64| {
            let rot = EarthOrientation::from_angle(
                self.gmst + crate::earth_rotation_angle(t) + crate::EARTH_ROTATION_RATE_RAD_S * dt,
            );
            let (p, vel) = rot.state_to_ecef(Eci::from_vec(r), v);
            let z = -p.vec().normalized();
            let y = rot.vector_to_ecef((-r.cross(v)).normalized());
            (p, vel, [y.cross(z), y, z])
        };
        let (position, velocity, axes) = pose(r, v, 0.);
        let nearby = |dt: f64| -> Result<_, GeoError> {
            let (r, v) = self.teme(minutes + dt / 60.)?;
            Ok(pose(r, v, dt))
        };
        let (_, vm, m) = nearby(-0.1)?;
        let (_, vp, p) = nearby(0.1)?;
        let [x, y, z] = axes;
        let angular_rate_body =
            Vec3::new(z.dot(p[1] - m[1]), x.dot(p[2] - m[2]), y.dot(p[0] - m[0])) * 5.;
        Ok(State {
            position,
            velocity,
            acceleration: (vp - vm) * 5.,
            q_ecef_body: Quat::from_mat3(&Mat3::from_rows(x, y, z).transpose()),
            angular_rate_body,
        })
    }
    fn span(&self) -> Span {
        Span {
            start: None,
            end: None,
        }
    }
    fn knots(&self, _: TruthTime, _: TruthTime) -> Vec<TruthTime> {
        Vec::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const TLE: &str = include_str!("../../../examples/satellite/vanguard.tle");
    const OMM: &str = include_str!("../../../examples/satellite/vanguard.json");

    #[test]
    fn deep_space_backward_propagation_is_stateless() {
        let orbit=Orbit::tle("1 09998U 74033F   05148.79417928 -.00000112  00000-0  00000+0 0  4480\n2 09998   9.4958 313.1750 0270971 327.5225  30.8097  1.16186785 45878",0,0).unwrap();
        let (p, v) = orbit.teme(-1440.).unwrap();
        assert!(
            p.distance(Vec3::new(-11362.18265118, -35117.55867813, -5413.62537994) * 1000.) < 1e-3
        );
        assert!(v.distance(Vec3::new(3.137861261, -1.011678260, 0.267510059) * 1000.) < 1e-6);
        orbit.teme(720.).unwrap();
        assert_eq!((p, v), orbit.teme(-1440.).unwrap());
    }

    #[test]
    fn vallado_00005_and_nadir() {
        let a = Orbit::tle(TLE, 962131819, 733568000).unwrap();
        let b = Orbit::omm(OMM, 962131819, 733568000).unwrap();
        for (minute, r, v) in [
            (
                0,
                Vec3::new(7022.46529266, -1400.08296755, 0.03995155),
                Vec3::new(1.893841015, 6.405893759, 4.534807250),
            ),
            (
                360,
                Vec3::new(-7154.03120202, -3783.17682504, -3536.19412294),
                Vec3::new(4.741887409, -4.151817765, -2.093935425),
            ),
        ] {
            let time = TruthTime::from_ps(minute * 60_000_000_000_000);
            let s = a.state_at(time).unwrap();
            let (p, vel) =
                EarthOrientation::from_angle(a.gmst + EarthOrientation::at_time(time).angle())
                    .state_to_eci(s.position, s.velocity);
            assert!(p.vec().distance(r * 1000.) < 1e-3);
            assert!(vel.distance(v * 1000.) < 1e-6);
            assert!(
                s.position
                    .vec()
                    .distance(b.state_at(time).unwrap().position.vec())
                    < 1e-4
            );
            assert!(
                s.q_ecef_body
                    .rotate(Vec3::Z)
                    .distance(-s.position.vec().normalized())
                    < 1e-12
            );
        }
        assert!(Orbit::tle(&TLE.replace("4753", "4754"), 0, 0).is_err());
        assert!(Orbit::omm(&OMM.replace("TEME", "ITRF"), 0, 0).is_err());
    }
}
