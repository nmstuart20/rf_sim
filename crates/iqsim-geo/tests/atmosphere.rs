//! Atmospheric delay models against the independent Python references in
//! `tests/reference/atmosphere` (contracts §32).

use std::path::PathBuf;
use std::sync::Arc;

use iqsim_core::{AcqInstant, TruthTime};
use iqsim_geo::atmosphere::delay::{AtmosphereModel, elevation_rad};
use iqsim_geo::atmosphere::ionex::Ionex;
use iqsim_geo::atmosphere::ionosphere::{GPS_L1_HZ, Ionosphere, Klobuchar};
use iqsim_geo::atmosphere::troposphere::{
    Mapping, RayEnd, SurfaceWeather, Troposphere, niell, saastamoinen_zenith_m,
    saturation_vapour_hpa,
};
use iqsim_geo::{Ecef, Geodetic, Geoid, SPEED_OF_LIGHT_M_S, Vec3};
use serde_json::Value;

fn reference(name: &str) -> String {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../tests/reference/atmosphere")
        .join(name);
    std::fs::read_to_string(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

fn cases(name: &str, key: &str) -> Vec<Value> {
    let v: Value = serde_json::from_str(&reference(name)).unwrap();
    v[key].as_array().unwrap().clone()
}

fn f(v: &Value, group: &str, key: &str) -> f64 {
    v[group][key]
        .as_f64()
        .unwrap_or_else(|| panic!("{group}.{key} of {}", v["id"]))
}

fn floats<const N: usize>(v: &Value) -> [f64; N] {
    let a: Vec<f64> = v
        .as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect();
    a.try_into().unwrap()
}

fn end(v: &Value) -> RayEnd {
    let [x, y, z] = floats(v);
    RayEnd {
        position: Ecef::from_vec(Vec3::new(x, y, z)),
        velocity: Vec3::new(0.0, 0.0, 0.0),
    }
}

fn model(troposphere: Option<Troposphere>, ionosphere: Option<Ionosphere>) -> AtmosphereModel {
    AtmosphereModel {
        troposphere,
        ionosphere,
        geoid: Geoid::Zero,
        epoch_unix_s: 1_767_225_600, // 2026-01-01
        epoch_nanos: 0,
        gps_utc_s: 18,
    }
}

fn close(got: f64, want: f64, tolerance: f64, id: &Value) {
    assert!(
        (got - want).abs() <= tolerance,
        "{id}: {got} against {want}, error {:e}",
        got - want
    );
}

#[test]
fn klobuchar_matches_the_reference() {
    for c in cases("klobuchar.json", "cases") {
        let k = Klobuchar {
            alpha: floats(&c["inputs"]["alpha"]),
            beta: floats(&c["inputs"]["beta"]),
        };
        let g = |key| f(&c, "inputs", key);
        let (l1, branch) = k.l1_delay_s(
            (g("lat_rad"), g("lon_rad")),
            (g("az_rad"), g("el_rad")),
            g("gps_tod_s"),
            None,
        );
        // 1 mm at L1 is 3.3 ps.
        close(l1, f(&c, "expected", "delay_l1_s"), 1e-18, &c["id"]);
        let scale = GPS_L1_HZ / g("carrier_hz");
        close(
            l1 * (scale * scale),
            f(&c, "expected", "delay_s"),
            1e-15,
            &c["id"],
        );
        // The branch evaluates its own formula: the same bits here.
        let again = k.l1_delay_s(
            (g("lat_rad"), g("lon_rad")),
            (g("az_rad"), g("el_rad")),
            g("gps_tod_s"),
            Some(branch),
        );
        assert_eq!(again, (l1, branch));
    }
}

#[test]
fn closed_forms_match_the_reference() {
    for c in cases("saastamoinen.json", "cases") {
        let g = |key| f(&c, "inputs", key);
        let (dry, wet) = saastamoinen_zenith_m(
            g("pressure_hpa"),
            g("temperature_k"),
            g("vapour_hpa"),
            g("lat_rad"),
            g("height_m"),
        );
        let (mh, mw) = niell(g("lat_rad"), g("height_m"), g("day_of_year"), g("el_rad"));
        let want = |key| f(&c, "expected", key);
        close(dry, want("zhd_m"), 1e-12, &c["id"]);
        close(wet, want("zwd_m"), 1e-12, &c["id"]);
        close(mh, want("niell_hydrostatic"), 1e-10, &c["id"]);
        close(mw, want("niell_wet"), 1e-10, &c["id"]);
        close(dry * mh + wet * mw, want("slant_niell_m"), 1e-9, &c["id"]);
        close(
            (dry + wet) / libm::sin(g("el_rad")),
            want("slant_cosecant_m"),
            1e-9,
            &c["id"],
        );
    }
    for c in cases("saturation.json", "cases") {
        let e = saturation_vapour_hpa(f(&c, "inputs", "t_c"), f(&c, "inputs", "pressure_hpa"));
        let want = f(&c, "expected", "e_s_hpa");
        close(e, want, 1e-12 * want, &c["id"]);
    }
}

/// Weather whose vapour pressure is the case's `e0_hpa`.
fn profile(c: &Value) -> Troposphere {
    let g = |key| f(c, "inputs", key);
    if c["model"] == "reference" {
        Troposphere::reference((g("pressure_scale") - 1.0) * 101_325.0).unwrap()
    } else {
        let (p, t) = (g("p0_hpa"), g("t0_k"));
        Troposphere::surface(SurfaceWeather {
            pressure_pa: p * 100.0,
            temperature_k: t,
            relative_humidity: g("e0_hpa") / saturation_vapour_hpa(t - 273.15, p),
            height_m: g("h0_m"),
        })
        .unwrap()
    }
}

/// Whether the case is inside the supported ±200 hPa sea-level offset (contracts §12.6).
/// The reference also has a zero-pressure, vapour-only case.
fn supported(c: &Value) -> bool {
    c["inputs"]["pressure_scale"]
        .as_f64()
        .is_none_or(|s| s > 0.8)
}

#[test]
fn refractivity_and_its_integral_match_the_reference() {
    for c in cases("refractivity.json", "profile")
        .iter()
        .filter(|c| supported(c))
    {
        let want = f(c, "expected", "n_units");
        let got = profile(c).refractivity(f(c, "inputs", "height_m"));
        // The reference rounds the gas constant to 8 digits (7·10⁻⁹ relative), which only
        // moves the surface profile's scale height.
        let relative = if c["model"] == "surface" { 1e-7 } else { 1e-11 };
        close(got, want, relative * want.max(1e-3), &c["id"]);
    }
    let mut worst = 0.0_f64;
    for c in cases("refractivity.json", "path")
        .iter()
        .filter(|c| supported(c))
    {
        let (a, b) = (
            end(&c["inputs"]["start_ecef_m"]),
            end(&c["inputs"]["end_ecef_m"]),
        );
        let (got, _) = profile(c).integral(a, b, (0.0, 0.0));
        let want = f(c, "expected", "excess_m");
        worst = worst.max((got - want).abs());
        println!("{}: {want} m, error {:e} m", c["id"], got - want);
        // The stated bound (contracts §32.2) is 10 nm. The surface profile also differs
        // by the reference's rounded gas constant.
        let bound = if c["model"] == "surface" { 1e-6 } else { 1e-8 };
        close(got, want, bound, &c["id"]);
        let (back, _) = profile(c).integral(b, a, (0.0, 0.0));
        close(back, got, 1e-9, &c["id"]);
    }
    println!("worst integral error {worst:e} m");
}

#[test]
fn ionex_matches_the_reference() {
    let maps = Arc::new(Ionex::parse(&reference("synthetic.ionex")).unwrap());
    let shell_height_m = maps.shell_height_m();
    let m = model(
        None,
        Some(Ionosphere::Ionex {
            maps,
            shell_height_m,
        }),
    );
    for c in cases("ionex.json", "cases") {
        let (low, high) = (
            end(&c["inputs"]["lower_ecef_m"]),
            end(&c["inputs"]["upper_ecef_m"]),
        );
        let seconds = f(&c, "inputs", "unix_seconds_ut") - m.epoch_unix_s as f64;
        let t = AcqInstant::from_truth_time(TruthTime::from_ps((seconds * 1e12) as i64));
        let e = m
            .excess(low, high, f(&c, "inputs", "carrier_hz"), t)
            .unwrap();
        close(e.slant_tec, f(&c, "expected", "stec_tecu"), 1e-7, &c["id"]);
        // 1 mm at L1 is 3.3 ps.
        let want = f(&c, "expected", "delay_s");
        close(e.ionosphere_s, want, 1e-9 * want.abs().max(1e-9), &c["id"]);
        assert_eq!(e.group_s(), e.ionosphere_s);
        assert_eq!(e.phase_s(), -e.ionosphere_s);
    }
}

/// A ray from the surface at latitude 45° towards `elevation_deg`, `length_m` long.
fn slant(elevation_deg: f64, length_m: f64) -> (RayEnd, RayEnd) {
    let g = Geodetic::from_degrees(45.0, 10.0, 0.0);
    let (lat, lon) = (g.lat_rad, g.lon_rad);
    let up = Vec3::new(
        libm::cos(lat) * libm::cos(lon),
        libm::cos(lat) * libm::sin(lon),
        libm::sin(lat),
    );
    let east = Vec3::new(-libm::sin(lon), libm::cos(lon), 0.0);
    let e = elevation_deg.to_radians();
    let p = g.to_ecef().vec();
    let still = Vec3::new(0.0, 0.0, 0.0);
    let at = |q: Vec3| RayEnd {
        position: Ecef::from_vec(q),
        velocity: still,
    };
    let dir = east * libm::cos(e) + up * libm::sin(e);
    (at(p), at(p + dir * length_m))
}

/// Validation table, "Troposphere".
#[test]
fn integral_agrees_with_saastamoinen_and_niell() {
    let reference = Troposphere::reference(0.0).unwrap();
    let (a, b) = slant(90.0, 2.0e7);
    let (zenith, _) = reference.integral(a, b, (0.0, 0.0));
    assert!((2.3 - 0.01..2.4 + 0.01).contains(&zenith), "{zenith} m");
    // The reference atmosphere's own surface weather, in the closed form.
    let vapour = 7.5 * 288.15 / 216.7;
    let (dry, wet) = saastamoinen_zenith_m(1013.25, 288.15, vapour, 45_f64.to_radians(), 0.0);
    let weather = Troposphere::surface(SurfaceWeather {
        pressure_pa: 101_325.0,
        temperature_k: 288.15,
        relative_humidity: vapour / saturation_vapour_hpa(15.0, 1013.25),
        height_m: 0.0,
    })
    .unwrap();
    for elevation in [15.0, 20.0, 30.0, 45.0, 60.0, 75.0, 90.0] {
        let (a, b) = slant(elevation, 2.0e7);
        // Mid-season: the reference atmosphere is an annual mean.
        let (mh, mw) = niell(45_f64.to_radians(), 0.0, 119.3, elevation.to_radians());
        let closed = dry * mh + wet * mw;
        for (name, t) in [("reference", &reference), ("surface", &weather)] {
            let (got, _) = t.integral(a, b, (0.0, 0.0));
            let error = got / closed - 1.0;
            println!("{name} {elevation}°: {got:.4} m, {:.2}%", error * 100.0);
            assert!(
                error.abs() < 0.015,
                "{name} at {elevation}°: {got} {closed}"
            );
        }
    }
    for elevation in [5.0, 1.0, 0.1, 0.0, -0.1, -1.0, -20.0, -90.0] {
        let (a, b) = slant(elevation, 2.0e7);
        for t in [&reference, &weather] {
            let (got, rate) = t.integral(a, b, (0.0, 0.0));
            assert!(got.is_finite() && got > 0.0 && rate.is_finite());
        }
    }
}

/// The analytic and numerical rates against finite differences of the delays along
/// straight motion.
#[test]
fn rates_match_finite_differences() {
    let maps = Arc::new(Ionex::parse(&reference("synthetic.ionex")).unwrap());
    let shell_height_m = maps.shell_height_m();
    let klobuchar = Klobuchar {
        alpha: [1.1176e-8, -7.4506e-9, -5.9605e-8, 1.1921e-7],
        beta: [116_736.0, -229_376.0, -131_072.0, 1_048_576.0],
    };
    let models = [
        model(Some(Troposphere::reference(500.0).unwrap()), None),
        model(
            Some(
                Troposphere::reference(0.0)
                    .unwrap()
                    .with_closed_form(Mapping::Niell),
            ),
            Some(Ionosphere::Klobuchar(klobuchar)),
        ),
        model(
            None,
            Some(Ionosphere::Ionex {
                maps,
                shell_height_m,
            }),
        ),
    ];
    for m in &models {
        for elevation in [2.5, 12.0, 47.0, 88.0] {
            for (length, speed) in [(1.2e6, 7_500.0), (4.0e4, 250.0), (2.2e7, 3_900.0)] {
                let (mut a, mut b) = slant(elevation, length);
                a.velocity = Vec3::new(10.0, -20.0, 5.0);
                b.velocity = Vec3::new(-0.3, 0.8, 0.5).normalized() * speed;
                let at = |dt: f64| {
                    let moved = |e: RayEnd| RayEnd {
                        position: Ecef::from_vec(e.position.vec() + e.velocity * dt),
                        ..e
                    };
                    let t = AcqInstant::from_truth_time(TruthTime::from_ps(
                        5_000_000_000_000 + (dt * 1e12) as i64,
                    ));
                    m.excess(moved(a), moved(b), GPS_L1_HZ, t).unwrap()
                };
                let (minus, here, plus) = (at(-0.05), at(0.0), at(0.05));
                if minus.branch != plus.branch {
                    continue;
                }
                let slope = |f: &dyn Fn(&iqsim_geo::atmosphere::delay::Excess) -> f64| {
                    (f(&plus) - f(&minus)) / 0.1
                };
                let t = slope(&|e| e.troposphere_s) - here.troposphere_rate;
                let i = slope(&|e| e.ionosphere_s) - here.ionosphere_rate;
                // 10⁻¹³ is 0.2 mHz at L1.
                assert!(
                    t.abs() < 1e-13 && i.abs() < 1e-13,
                    "{elevation}°: {t:e} {i:e}"
                );
            }
        }
    }
}

/// Leaving the rates out changes nothing else, to the bit. The look angles that both
/// models share are those of the lower end, whichever end comes first.
#[test]
fn delays_do_not_depend_on_rates_or_sharing() {
    let maps = Arc::new(Ionex::parse(&reference("synthetic.ionex")).unwrap());
    let shell_height_m = maps.shell_height_m();
    let klobuchar = Ionosphere::Klobuchar(Klobuchar {
        alpha: [1.1176e-8, -7.4506e-9, -5.9605e-8, 1.1921e-7],
        beta: [116_736.0, -229_376.0, -131_072.0, 1_048_576.0],
    });
    let ionex = Ionosphere::Ionex {
        maps,
        shell_height_m,
    };
    let integral = Troposphere::reference(500.0).unwrap();
    let closed = Troposphere::reference(0.0)
        .unwrap()
        .with_closed_form(Mapping::Niell);
    let t = AcqInstant::from_truth_time(TruthTime::from_ps(5_000_000_000_000));
    for troposphere in [&integral, &closed] {
        for ionosphere in [&klobuchar, &ionex] {
            let both = model(Some(troposphere.clone()), Some(ionosphere.clone()));
            let air = model(Some(troposphere.clone()), None);
            let shell = model(None, Some(ionosphere.clone()));
            for elevation in [2.5, 47.0] {
                let (mut a, mut b) = slant(elevation, 2.2e7);
                a.velocity = Vec3::new(10.0, -20.0, 5.0);
                b.velocity = Vec3::new(-1_200.0, 3_000.0, 1_900.0);
                for (a, b) in [(a, b), (b, a)] {
                    let full = both.excess(a, b, GPS_L1_HZ, t).unwrap();
                    assert!(full.troposphere_rate != 0.0 && full.ionosphere_rate != 0.0);
                    // Each model alone shares nothing.
                    let alone = [&air, &shell].map(|m| m.excess(a, b, GPS_L1_HZ, t).unwrap());
                    assert_eq!(full.troposphere_s, alone[0].troposphere_s);
                    assert_eq!(full.troposphere_rate, alone[0].troposphere_rate);
                    assert_eq!(full.ionosphere_s, alone[1].ionosphere_s);
                    assert_eq!(full.ionosphere_rate, alone[1].ionosphere_rate);
                    let without = iqsim_geo::atmosphere::delay::Excess {
                        troposphere_rate: 0.0,
                        ionosphere_rate: 0.0,
                        ..full
                    };
                    assert_eq!(
                        both.excess_without_rates(a, b, GPS_L1_HZ, t).unwrap(),
                        without
                    );
                }
            }
        }
    }
}

/// The delay is smooth enough for the phase budget at the highest carriers: steps
/// from the panel layout stay far below a micrometre.
#[test]
fn integral_is_smooth_through_panel_changes() {
    let t = Troposphere::reference(0.0).unwrap();
    let start = Geodetic::from_degrees(40.0, 0.0, 9_000.0).to_ecef().vec();
    let climb = Geodetic::from_degrees(40.0, 0.0, 23_000.0).to_ecef().vec() - start;
    let ground = Geodetic::from_degrees(41.0, 1.0, 100.0).to_ecef();
    let value = |u: f64| {
        let still = Vec3::new(0.0, 0.0, 0.0);
        let a = RayEnd {
            position: Ecef::from_vec(start + climb * u),
            velocity: still,
        };
        let b = RayEnd {
            position: ground,
            velocity: still,
        };
        t.integral(a, b, (0.0, 0.0)).0
    };
    let h = 1.0 / 14_000.0; // 1 m steps
    for i in 2..13_998 {
        let u = i as f64 * h;
        // Third difference: kinks in N are second-order, steps are not.
        let d = value(u + 2.0 * h) - 3.0 * value(u + h) + 3.0 * value(u) - value(u - h);
        assert!(d.abs() < 1e-7, "step {d:e} m at {} m", 9_000 + i);
    }
}

/// Validation table, "Atmosphere isolation": without a shell crossing the ionosphere
/// adds nothing at all.
#[test]
fn ionosphere_needs_exactly_one_end_above_the_shell() {
    let klobuchar = Ionosphere::Klobuchar(Klobuchar {
        alpha: [2e-8, 0.0, 0.0, 0.0],
        beta: [9e4, 0.0, 0.0, 0.0],
    });
    let with = model(Some(Troposphere::reference(0.0).unwrap()), Some(klobuchar));
    let without = model(with.troposphere.clone(), None);
    let t = AcqInstant::from_truth_time(TruthTime::from_ps(0));
    let (ground, aircraft) = slant(3.0, 3.0e5);
    let below = with.excess(ground, aircraft, 1.09e9, t).unwrap();
    assert_eq!(below, without.excess(ground, aircraft, 1.09e9, t).unwrap());
    let (_, leo) = slant(60.0, 9.0e5);
    let (_, meo) = slant(55.0, 2.0e7);
    assert_eq!(with.excess(leo, meo, 1.09e9, t).unwrap().ionosphere_s, 0.0);
    let up = with.excess(ground, leo, 1.09e9, t).unwrap();
    let down = with.excess(leo, ground, 1.09e9, t).unwrap();
    assert!(up.ionosphere_s > 5e-9);
    assert_eq!(up.ionosphere_s, down.ionosphere_s);
    // 40.3·TEC/(c·f²) from the reported slant TEC.
    let i = 40.3e16 * up.slant_tec / (SPEED_OF_LIGHT_M_S * (1.09e9 * 1.09e9));
    assert!((up.ionosphere_s / i - 1.0).abs() < 1e-12);
    let e = elevation_rad(ground.position, leo.position).unwrap();
    assert!((e.to_degrees() - 60.0).abs() < 1e-6);
}

/// An end just under the shell can graze it. The delay and its rate stay finite and
/// inside the model's bound, and the limit has its own branch.
#[test]
fn a_ray_that_grazes_the_shell_stays_bounded() {
    let maps = Arc::new(Ionex::parse(&reference("synthetic.ionex")).unwrap());
    let (first, _) = maps.span_unix_s();
    let radius = maps.base_radius_m() + 450_000.0;
    let mut m = model(
        None,
        Some(Ionosphere::Ionex {
            maps,
            shell_height_m: 450_000.0,
        }),
    );
    m.epoch_unix_s = first + 3600;
    let t = AcqInstant::from_truth_time(TruthTime::from_ps(0));
    let ray = |depth: f64, up: f64| {
        let low = RayEnd {
            position: Ecef::new(radius - depth, 0.0, 0.0),
            velocity: Vec3::new(up, 0.0, 0.0),
        };
        let high = RayEnd {
            position: Ecef::new(radius + 100.0, 2.0e5, 0.0),
            velocity: Vec3::new(0.0, 0.0, 0.0),
        };
        m.excess(low, high, 1e8, t).unwrap()
    };
    let bound = m.max_ionosphere_s(1e8) / 2.0;
    for up in [2000.0, -2000.0, 0.0] {
        for depth in [0.0, 1e-4, 1.0, 100.0, 5e3] {
            let e = ray(depth, up);
            assert!(e.ionosphere_s > 0.0 && e.ionosphere_s <= bound, "{e:?}");
            assert!(e.ionosphere_rate.is_finite(), "{e:?}");
        }
    }
    // The limit: ten times the vertical delay, in its own branch.
    let (grazing, steep) = (ray(5e3, 0.0), ray(2.0e5, 0.0));
    assert_ne!(grazing.branch[0] >> 32 & 1, steep.branch[0] >> 32 & 1);
}

/// The closed form's heights are above sea level, like its weather station.
#[test]
fn closed_form_heights_are_above_sea_level() {
    // A geoid 65 m above the ellipsoid everywhere.
    let mut pgm = b"P5\n# Offset 65\n# Scale 1\n4 3\n65535\n".to_vec();
    pgm.extend([0; 24]);
    let weather = SurfaceWeather {
        pressure_pa: 101_325.0,
        temperature_k: 288.15,
        relative_humidity: 0.6,
        height_m: 0.0,
    };
    let mut m = model(
        Some(
            Troposphere::surface(weather)
                .unwrap()
                .with_closed_form(Mapping::Niell),
        ),
        None,
    );
    let t = AcqInstant::from_truth_time(TruthTime::from_ps(0));
    let zenith = |m: &AtmosphereModel, h: f64| {
        let end = |h: f64| RayEnd {
            position: Geodetic::from_degrees(64.0, -20.0, h).to_ecef(),
            velocity: Vec3::new(0.0, 0.0, 0.0),
        };
        let e = m.excess(end(h), end(2.0e7), 1e9, t).unwrap();
        e.troposphere_s * SPEED_OF_LIGHT_M_S
    };
    let (sea, up) = (zenith(&m, 0.0), zenith(&m, 65.0));
    m.geoid = Geoid::Grid(iqsim_geo::GeoidGrid::from_pgm_bytes(&pgm).unwrap());
    assert!((zenith(&m, 65.0) - sea).abs() < 1e-9);
    // 65 m of air: about 2 cm.
    assert!((0.01..0.03).contains(&(sea - up)), "{}", sea - up);
}

/// The bound that sizes arrival windows holds for every reference case.
#[test]
fn delays_stay_inside_the_models_bound() {
    for c in cases("klobuchar.json", "cases") {
        let k = Klobuchar {
            alpha: floats(&c["inputs"]["alpha"]),
            beta: floats(&c["inputs"]["beta"]),
        };
        let mut worst = 0.0_f64;
        for i in 0..2000_u32 {
            let part = |n: u32| f64::from(i * n % 1999) / 1999.0;
            let at = ((part(7) - 0.5) * 3.1, (part(13) - 0.5) * 6.2);
            let ray = (part(29) * 6.2, part(3) * 1.57);
            worst = worst.max(k.l1_delay_s(at, ray, part(101) * 86_400.0, None).0);
        }
        let bound = Ionosphere::Klobuchar(k).max_delay_s(GPS_L1_HZ);
        assert!(worst <= bound, "{}: {worst:e} against {bound:e}", c["id"]);
    }
}
