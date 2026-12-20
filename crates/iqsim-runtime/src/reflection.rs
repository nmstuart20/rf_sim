//! Coherent specular field at a solved bounce (contracts §26.4).
//! Geometry comes from iqsim-terrain. Installed patterns and blockage stay
//! in iqsim-antenna. This calculation excludes spreading and light time.

use std::f64::consts::TAU;

use iqsim_antenna::C64;
use iqsim_antenna::link::{LinkAntennas, LinkGain, Reflection};
use iqsim_core::AcqInstant;
use iqsim_geo::{EarthOrientation, SPEED_OF_LIGHT_M_S, light_time::PathEnd};
use iqsim_terrain::{GroundConstants, SpecularPath, TerrainError};

/// Fresnel field coefficients for incidence from air, with exp(+jωt).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fresnel {
    /// Smooth horizontal (s, TE) coefficient.
    pub horizontal: C64,
    /// Smooth vertical (p, TM) coefficient in the two travel bases.
    pub vertical: C64,
    /// Coherent voltage multiplier common to both polarizations.
    pub roughness: f64,
}

// (a − b)/(a + b) for a and b in the fourth quadrant. Scale before
// forming products to avoid overflow for highly conducting materials.
fn ratio(a: C64, b: C64) -> C64 {
    let scale = a.re.max(-a.im).max(b.re).max(-b.im);
    let a = C64::new(a.re / scale, a.im / scale);
    let b = C64::new(b.re / scale, b.im / scale);
    let d = a + b;
    ((a - b) * d.conj()).scale(1.0 / d.norm_sqr())
}

/// ITU-R P.527-6 Annex 1 eqs. 91–92. The cosine is measured from the
/// surface normal (0 grazing, 1 normal). Gaussian height deviations of RMS
/// `rms_height_m` give phase standard deviation 4π h cos(θ)/λ, hence mean
/// phasor exp(−variance/2). Only this coherent component is modelled.
pub fn fresnel(
    ground: GroundConstants,
    cos_incidence: f64,
    rms_height_m: f64,
) -> Result<Fresnel, TerrainError> {
    if !(0.0..=1.0).contains(&cos_incidence) {
        return Err(TerrainError::Query(
            "expected incidence cosine in [0, 1]".into(),
        ));
    }
    if !rms_height_m.is_finite() || rms_height_m < 0.0 {
        return Err(TerrainError::Query(
            "expected finite nonnegative RMS height in metres".into(),
        ));
    }
    let c = cos_incidence;
    let wavelength = SPEED_OF_LIGHT_M_S / ground.frequency_hz();
    let std_phase = 2.0 * TAU * (rms_height_m * c / wavelength);
    let roughness = libm::exp(-0.5 * std_phase * std_phase);
    let eps = C64::new(ground.epsilon_r(), -ground.loss());
    // No interface, including the removable 0/0 at exact grazing.
    if eps == C64::ONE {
        return Ok(Fresnel {
            horizontal: C64::ZERO,
            vertical: C64::ZERO,
            roughness,
        });
    }
    // Passive root of ε − sin²θ. Form its imaginary part from 2uv = Im ε
    // to retain weak losses. Scaling also keeps hypot finite for large ε.
    let x = (eps.re - 1.0) + c * c;
    let scale = x.max(-eps.im);
    let u =
        libm::sqrt(scale) * libm::sqrt(0.5 * (libm::hypot(x / scale, eps.im / scale) + x / scale));
    let root = C64::new(u, eps.im / (2.0 * u));
    Ok(Fresnel {
        horizontal: ratio(C64::new(c, 0.0), root),
        vertical: ratio(eps * c, root),
        roughness,
    })
}

/// Couple the two installations using a §26.3 path expressed in ECEF at
/// `bounce`. The endpoints specify their own instants and attitudes. The
/// result already contains both patterns, surface reflection, roughness
/// and airframe shadows, including when both installations are isotropic.
pub fn reflected_gain(
    antennas: &LinkAntennas,
    tx: &PathEnd,
    rx: &PathEnd,
    bounce: AcqInstant,
    path: &SpecularPath,
    ground: GroundConstants,
    rms_height_m: f64,
) -> Result<LinkGain, TerrainError> {
    let i = path.incident;
    let r = path.reflected;
    let n = path.normal;
    let ci = -i.dot(n);
    let cr = r.dot(n);
    if !(ci > 0.0
        && cr > 0.0
        && (i + n * (2.0 * ci)).distance(r) <= 1e-8
        && [i, r, n].iter().all(|v| (v.norm() - 1.0).abs() <= 1e-12))
    {
        return Err(TerrainError::Query(
            "expected a front-facing specular path with unit rays and normal".into(),
        ));
    }
    let f = fresnel(ground, (0.5 * (ci + cr)).min(1.0), rms_height_m)?;
    let earth = EarthOrientation::at(bounce);
    let ray = Reflection {
        incident: earth.vector_to_eci(i),
        reflected: earth.vector_to_eci(r),
        normal: earth.vector_to_eci(n),
        horizontal: f.horizontal * f.roughness,
        vertical: f.vertical * f.roughness,
    };
    Ok(antennas.evaluate_reflected(tx, rx, ray))
}

#[cfg(test)]
mod tests {
    use super::*;
    use iqsim_antenna::link::{Installation, Scan};
    use iqsim_antenna::{Airframe, Array, Cylinder, Dipole, Isotropic, PatternGrid};
    use iqsim_core::TruthTime;
    use iqsim_geo::{Ecef, Quat, Static, Trajectory, Vec3, WGS84_A_M};
    use iqsim_terrain::{LosParams, specular_path};
    use std::sync::Arc;

    fn lossy() -> GroundConstants {
        GroundConstants::new(1.09e9, 12.0, 0.04).unwrap()
    }

    fn close(actual: C64, expected: C64) {
        assert!(
            (actual - expected).abs() < 2e-14,
            "{actual:?} vs {expected:?}"
        );
    }

    #[test]
    fn both_coefficients_against_complex_snell_law() {
        // Python cmath, n = sqrt(ε), t = cos(asin(sqrt(1−c²)/n)).
        // H = (c−nt)/(c+nt), V = (nc−t)/(nc+t).
        for (c, h, v) in [
            (0.0, -C64::ONE, -C64::ONE),
            (
                1e-7,
                C64::new(-0.9999999397788389, 1.8040202836501393e-9),
                C64::new(-0.9999992761563071, -1.8075839160008462e-8),
            ),
            (
                0.5,
                C64::new(-0.740801539074385, 0.006607835740925805),
                C64::new(0.28320164771586087, -0.011788367153135585),
            ),
            (
                0.9999999999,
                C64::new(-0.5523160473961194, 0.009541809199396576),
                C64::new(0.5523160473323854, -0.009541809200045602),
            ),
        ] {
            let f = fresnel(lossy(), c, 0.0).unwrap();
            close(f.horizontal, h);
            close(f.vertical, v);
            assert_eq!(f.roughness, 1.0);
        }
    }

    #[test]
    fn normal_brewster_and_matched_media() {
        let dielectric = GroundConstants::new(1e9, 4.0, 0.0).unwrap();
        let f = fresnel(dielectric, 1.0, 0.0).unwrap();
        close(f.horizontal, C64::ONE * (-1.0 / 3.0));
        close(f.vertical, C64::ONE * (1.0 / 3.0));
        // tan θ_B = 2.
        let c = 1.0 / libm::sqrt(5.0);
        let f = fresnel(dielectric, c, 0.0).unwrap();
        close(f.vertical, C64::ZERO);
        close(f.horizontal, C64::ONE * -0.6);
        assert!(fresnel(dielectric, c - 1e-6, 0.0).unwrap().vertical.re < 0.0);
        assert!(fresnel(dielectric, c + 1e-6, 0.0).unwrap().vertical.re > 0.0);
        for c in [0.0, 0.5, 1.0] {
            let air = fresnel(GroundConstants::new(1e9, 1.0, 0.0).unwrap(), c, 0.0).unwrap();
            assert_eq!(air.horizontal, C64::ZERO);
            assert_eq!(air.vertical, C64::ZERO);
        }
    }

    #[test]
    fn roughness_and_invalid_inputs() {
        let rough = |c, h| fresnel(lossy(), c, h).unwrap().roughness;
        assert_eq!(rough(0.0, 1.0), 1.0);
        assert!((rough(0.6, 0.01) - 0.9631217780411362).abs() < 1e-15);
        assert!(rough(0.6, 0.02) < rough(0.6, 0.01));
        for bad in [f64::NAN, f64::INFINITY, -0.01] {
            assert!(fresnel(lossy(), 0.5, bad).is_err());
            assert!(fresnel(lossy(), bad, 0.0).is_err());
        }
        assert!(fresnel(lossy(), 1.01, 0.0).is_err());
    }

    fn time(seconds: i64) -> AcqInstant {
        AcqInstant::from_truth_time(TruthTime::from_ps(seconds * 1_000_000_000_000))
    }

    // Actual 23d solution at the equator, outward normal X. For y=80 the
    // travel directions are (−0.6,0.8,0) and (0.6,0.8,0), s = Z.
    fn equator(y: f64) -> (PathEnd, PathEnd, SpecularPath) {
        let endpoint = |y| {
            let position = Ecef::new(WGS84_A_M + 60.0, y, 0.0);
            let state = Static::from_ecef(position, Quat::IDENTITY)
                .state(time(0))
                .unwrap();
            let (position_eci, velocity_eci) =
                EarthOrientation::at(time(0)).state_to_eci(position, Vec3::ZERO);
            PathEnd {
                state,
                instant: time(0),
                position_eci,
                velocity_eci,
            }
        };
        let tx = endpoint(-y);
        let rx = endpoint(y);
        let path = specular_path(
            None,
            tx.state.position,
            rx.state.position,
            &LosParams::default(),
        )
        .unwrap()
        .unwrap();
        (tx, rx, path)
    }

    fn dipole(angle: f64) -> Installation {
        Installation {
            pattern: Arc::new(Dipole::short().unwrap()),
            q_body_ant: Quat::from_axis_angle(Vec3::Y, angle),
            ..Installation::isotropic()
        }
    }

    #[test]
    fn installed_polarizations_and_shadows() {
        let (tx, rx, path) = equator(80.0);
        let gain = |a, b, h| {
            reflected_gain(
                &LinkAntennas { tx: a, rx: b },
                &tx,
                &rx,
                time(0),
                &path,
                lossy(),
                h,
            )
            .unwrap()
        };
        let h = dipole(0.0);
        let v = dipole(std::f64::consts::FRAC_PI_2);
        let hs = C64::new(-0.6980591089935312, 0.0074358197259677605);
        let vp = C64::new(0.36262957200298246, -0.01125390970813715);
        let co = gain(h.clone(), h.clone(), 0.0);
        close(co.gain, hs * 1.5);
        assert!(co.tx_dir_ant.distance(path.incident) < 1e-14);
        assert!(co.rx_dir_ant.distance(-path.reflected) < 1e-14);
        assert!((co.polarization - hs.norm_sqr()).abs() < 1e-14);
        close(gain(v.clone(), v.clone(), 0.0).gain, vp * (1.5 * 0.8 * 0.8));
        close(gain(h.clone(), v.clone(), 0.0).gain, C64::ZERO);
        close(
            gain(h.clone(), h.clone(), 0.01).gain,
            co.gain * 0.9631217780411362,
        );
        let shadow = |dir: Vec3| Installation {
            airframe: Some(Arc::new(
                Airframe::new(
                    vec![Cylinder {
                        start: dir * 5.0 - Vec3::Z,
                        end: dir * 5.0 + Vec3::Z,
                        radius_m: 0.5,
                    }],
                    vec![],
                    20.0,
                )
                .unwrap(),
            )),
            ..h.clone()
        };
        let both = gain(shadow(path.incident), shadow(-path.reflected), 0.0);
        assert!(both.state.tx_blocked && both.state.rx_blocked);
        close(both.gain, co.gain * 0.01);
        let iso = Installation::isotropic();
        close(gain(iso.clone(), iso.clone(), 0.0).gain, hs);
        close(
            gain(iso.clone(), v.clone(), 0.0).gain,
            -vp * libm::sqrt(1.5) * 0.8,
        );
        close(gain(v, iso, 0.0).gain, -vp * libm::sqrt(1.5) * 0.8);
        let array = Installation {
            pattern: Arc::new(
                Array::new(Arc::new(Isotropic), vec![Vec3::ZERO], vec![C64::J]).unwrap(),
            ),
            ..Installation::isotropic()
        };
        close(gain(array, h, 0.0).gain, C64::J * hs * libm::sqrt(1.5));
    }

    #[test]
    fn normal_incidence_is_independent_of_tangent_choice() {
        let (tx, rx, path) = equator(0.0);
        let ground = GroundConstants::new(1e9, 4.0, 0.0).unwrap();
        for axis in [Vec3::Z, Vec3::X] {
            let link = LinkAntennas {
                tx: dipole(0.0),
                rx: dipole(0.0),
            };
            let mut end = tx;
            end.state.q_ecef_body = Quat::from_axis_angle(axis, std::f64::consts::FRAC_PI_2);
            let g = reflected_gain(
                &link,
                &end,
                &PathEnd {
                    state: end.state,
                    ..rx
                },
                time(0),
                &path,
                ground,
                0.0,
            )
            .unwrap();
            close(g.gain, C64::ONE * -0.5);
        }
    }

    #[test]
    fn complex_jones_fields_couple_without_conjugation() {
        let (tx, rx, path) = equator(80.0);
        // Both θ axes are −Z. TX φ = −p_i and RX φ = p_r.
        let pattern = PatternGrid::new(
            vec![0.0, 180.0],
            vec![0.0],
            vec![C64::ONE; 2],
            vec![C64::J; 2],
        )
        .unwrap();
        let inst = Installation {
            pattern: Arc::new(pattern),
            ..Installation::isotropic()
        };
        let link = LinkAntennas {
            tx: inst.clone(),
            rx: inst,
        };
        let g = reflected_gain(&link, &tx, &rx, time(0), &path, lossy(), 0.0).unwrap();
        let f = fresnel(lossy(), 0.6, 0.0).unwrap();
        close(g.gain, f.horizontal + f.vertical);
    }

    #[test]
    fn rays_follow_bounce_rotation_and_each_end_uses_its_own_scan() {
        let (mut tx, mut rx, mut path) = equator(80.0);
        tx.instant = time(1);
        rx.instant = time(3);
        let scan = Scan {
            period_ps: 4_000_000_000_000,
            azimuth0_rad: 0.0,
        };
        let inst = Installation {
            scan: Some(scan),
            ..dipole(0.0)
        };
        let link = LinkAntennas {
            tx: inst.clone(),
            rx: inst,
        };
        let evaluate = |p: &SpecularPath| reflected_gain(&link, &tx, &rx, time(2), p, lossy(), 0.0);
        let g = evaluate(&path).unwrap();
        let delta = iqsim_geo::eci::EARTH_ROTATION_RATE_RAD_S - std::f64::consts::FRAC_PI_2;
        let q = Quat::from_axis_angle(Vec3::Z, delta);
        assert!(g.tx_dir_ant.distance(q.rotate(path.incident)) < 1e-14);
        assert!(g.rx_dir_ant.distance(q.conj().rotate(-path.reflected)) < 1e-14);
        path.reflected = -path.reflected;
        assert!(evaluate(&path).is_err());
    }
}
