//! Full-chain checks using only the input dimensions and published RF equations
//! for the oracle. The samples come back through the consumer SigMF files.
#[path = "../common/propagation.rs"]
mod fixture;

use super::{cpu_devices, options};
use fixture::{Case, flight, site, transition};
use iqsim_io::sigmf::{decode_cf32, read_recording};
use iqsim_runtime::{RunOptions, partition::PartitionPolicy, replay, run_offline};
use serde_json::Value;
use std::{f64::consts::TAU, fs, path::Path};

const LAMBDA: f64 = 299_792_458.0 / 1.09e9;
const A: f64 = 6_378_137.0;
const E2: f64 = 0.0066943799901413165;
const RATE: f64 = 100_000.0;
const TAPS: [(&str, &str); 2] = [("rec", "rx.ch"), ("port_rec", "port")];

fn samples(out: &Path, (sink, stem): (&str, &str)) -> Vec<f32> {
    let r = read_recording(&out.join("consumer").join(sink), stem).unwrap();
    decode_cf32(&r.data).unwrap()
}
fn truth(out: &Path) -> Value {
    serde_json::from_slice(&fs::read(out.join("run/truth.json")).unwrap()).unwrap()
}

// 1 W into 50 ohms, normalized to -20 dBm full scale.
fn friis(d: f64) -> f64 {
    libm::sqrt(1e5) * LAMBDA / (2. * TAU * d)
}

#[test]
fn planar_two_ray_iq() {
    // Four symmetric posts have exactly the same WGS84 X. Place terminals
    // north/south on the prime meridian so first-order Sagnac is zero.
    let case = Case::new("plane", 2, 2, 0.002, 0.002, |_, _| 0.);
    let n = |p: f64| A / libm::sqrt(1. - E2 * libm::sin(p) * libm::sin(p));
    let corner = 0.001_f64.to_radians();
    let plane = n(corner) * libm::cos(corner) * libm::cos(corner);
    let p = corner / 2.;
    let mut worst = [0.0_f64; 3];
    let mut min = 2.0_f64;
    let mut max = 0.0_f64;
    for step in 4..=12 {
        // Choose heights at eighth-wave excesses, then recompute lengths
        // from the rounded scenario coordinates, including the facet offset.
        let excess = LAMBDA * step as f64 / 8.;
        let mut h = 0.;
        for _ in 0..6 {
            let d = 2. * (n(p) * (1. - E2) + h) * libm::sin(p);
            h = (plane + 0.5 * libm::sqrt(excess * (2. * d + excess))) / libm::cos(p) - n(p);
        }
        let h = libm::round(h * 1e6) / 1e6;
        let d = 2. * (n(p) * (1. - E2) + h) * libm::sin(p);
        let twice_height = 2. * ((n(p) + h) * libm::cos(p) - plane);
        let r = libm::hypot(d, twice_height);
        // Horizontal Fresnel coefficient from the two normal wave numbers.
        let kz = libm::sqrt(10000. * r * r - d * d);
        let gamma = (twice_height - kz) / (twice_height + kz);
        let field = |trig: fn(f64) -> f64| {
            friis(d) * trig(-TAU * d / LAMBDA) + gamma * friis(r) * trig(-TAU * r / LAMBDA)
        };
        let (i, q) = (field(libm::cos), field(libm::sin));
        let norm = libm::hypot(i, q);
        let file = case.scenario(
            &site(-0.0005, 0., h),
            &site(0.0005, 0., h),
            "1 ms",
            true,
            false,
        );
        let out = case.0.join(step.to_string());
        run_offline(&file, &out, RunOptions::with_threads(1)).unwrap();
        for tap in TAPS {
            let iq = samples(&out, tap);
            assert_eq!(iq.len(), 200);
            for pair in iq.as_chunks::<2>().0 {
                let (x, y) = (f64::from(pair[0]), f64::from(pair[1]));
                let a = libm::hypot(x, y);
                min = min.min(a / friis(d));
                max = max.max(a / friis(d));
                let err = libm::hypot(x - i, y - q) / friis(d);
                worst[0] = worst[0].max(err);
                assert!(
                    err < 1e-5,
                    "{step} {tap:?}: {x},{y} expected {i},{q}, error {err}"
                );
                if norm >= 0.01 * friis(d) {
                    let db = 20. * libm::log10(a / norm).abs();
                    let phase = libm::atan2(y * i - x * q, x * i + y * q).abs();
                    worst[1] = worst[1].max(db);
                    worst[2] = worst[2].max(phase);
                    assert!(db <= 0.01 && phase <= 0.01);
                }
            }
        }
    }
    eprintln!("two-ray range {min}..{max}, worst [Vref, dB, rad] {worst:?}");
    assert!(min < 0.01 && max > 1.98);
}

#[test]
fn ridge_masks_then_clears() {
    check_ridge(2., 1.73);
    check_ridge(11., 9.5);
}
fn check_ridge(peak: f64, h: f64) {
    // Both terminals fly north in parallel. With a 16.7 m baseline and
    // 11 m post spacing only the midpoint is sampled. Its height is a tent.
    let case = Case::new("ridge", 3, 3, 0.0001, 0.0001, |lat, lon| {
        if lat.abs() < 1e-6 && lon.abs() < 1e-6 {
            peak
        } else {
            0.
        }
    });
    let end = |lon| flight(site(-0.00002713, lon, h), 0);
    let file = case.scenario(&end(-0.000075), &end(0.000075), "60 ms", false, false);
    let out = case.0.join("out");
    run_offline(&file, &out, RunOptions::with_threads(1)).unwrap();
    // Local WGS84 radii at the equator. At 100 m/s the transmit-time
    // correction to the midpoint is under 3 micrometres.
    let d = A * 0.00015_f64.to_radians();
    let width = (A * (1. - E2) + h) * 0.0001_f64.to_radians();
    let excess =
        |t: f64| peak * (1. - (0.2713 - 100. * t / width).abs()) - h + d * d / (8. * A * (4. / 3.));
    let blocked = |s: usize| excess(s as f64 / RATE) > 0.;
    let cuts: Vec<_> = (1..6000)
        .filter(|&s| blocked(s) != blocked(s - 1))
        .collect();
    assert_eq!(cuts.len(), 2);
    let loss = |s: usize| {
        let z = excess(s as f64 / RATE);
        // P.526 (26), (31), equal half-paths, asinh form.
        let v = z * libm::sqrt(8. / (LAMBDA * d));
        if z > 0. {
            6.9 + 20. * libm::asinh(v - 0.1) / libm::log(10.)
        } else {
            0.
        }
    };
    let mut instantaneous = 0.0_f64;
    let mut worst = 0.0_f64;
    for tap in TAPS {
        let iq = samples(&out, tap);
        assert_eq!(iq.len(), 12000);
        for (s, pair) in iq.as_chunks::<2>().0.iter().enumerate() {
            // §26.7 interpolates dB between surveys 1000 samples apart,
            // clipped to the first and last obstructed samples.
            let expected = if blocked(s) {
                let left = (s / 1000 * 1000).max(cuts[0]);
                let right = (s / 1000 * 1000 + 1000).min(cuts[1] - 1);
                loss(left) + (loss(right) - loss(left)) * (s - left) as f64 / (right - left) as f64
            } else {
                0.
            };
            let measured = 20.
                * libm::log10(
                    friis(d * (1. + h / A)) / libm::hypot(pair[0].into(), pair[1].into()),
                );
            instantaneous = instantaneous.max((loss(s) - measured).abs());
            worst = worst.max((expected - measured).abs());
            assert!(
                (expected - measured).abs() < 0.01,
                "{tap:?} {s} expected {expected}, got {measured}"
            );
        }
    }
    eprintln!("ridge {cuts:?}, worst {worst} dB, instantaneous {instantaneous} dB");
    if peak == 2. {
        assert!(instantaneous < 0.1);
    }
    let log = truth(&out);
    let links = log["links"].as_array().unwrap();
    assert_eq!(links.len(), 2);
    for link in links {
        assert!(link["reflected_geometry_fit"].is_null());
        let splits: Vec<_> = link["geometry_fit"]["splits"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|x| x["reason"] == "los_crossing")
            .map(|x| {
                x["block"].as_u64().unwrap() as usize * 2000
                    + x["sample"].as_u64().unwrap() as usize
            })
            .collect();
        assert_eq!(splits, cuts);
        let mut first = 0;
        for o in link["path_observations"].as_array().unwrap() {
            assert_eq!(o["first"], first);
            let end = o["end"].as_u64().unwrap() as usize;
            for s in first..end {
                assert_eq!(o["obstructed"], blocked(s));
            }
            first = end;
        }
        assert_eq!(first, 6000);
    }
}

#[test]
fn transitions_replay_and_partitions() {
    for valley in [false, true] {
        let (case, file) = transition(valley);
        let out = case.0.join("plain");
        let plain = run_offline(&file, &out, RunOptions::with_threads(1)).unwrap();
        assert_eq!(plain.outputs.len(), 2);
        assert_ne!(plain.outputs[0].sha256, plain.outputs[1].sha256);
        let log = truth(&out);
        let links = log["links"].as_array().unwrap();
        assert_eq!(links.len(), 2);
        for link in links {
            let events: Vec<_> = link["reflected_geometry_fit"]["splits"]
                .as_array()
                .unwrap()
                .iter()
                .filter_map(|s| {
                    s["reason"]
                        .as_str()
                        .filter(|s| s.starts_with("reflection_"))
                })
                .collect();
            eprintln!("valley={valley} {events:?}");
            if valley {
                assert_eq!(events, ["reflection_switch"]);
            } else {
                assert_eq!(events, ["reflection_appears", "reflection_disappears"]);
            }
        }
        for (tag, opts) in [
            ("repeat", RunOptions::with_threads(3)),
            ("split", options(cpu_devices(2), PartitionPolicy::Split)),
            (
                "channels",
                options(cpu_devices(2), PartitionPolicy::Channels),
            ),
        ] {
            let m = run_offline(&file, &case.0.join(tag), opts).unwrap();
            assert_eq!(m.outputs.len(), 2);
            for (a, b) in m.outputs.iter().zip(&plain.outputs) {
                assert_eq!(a.sha256, b.sha256);
            }
            assert_eq!(m.truth.sha256, plain.truth.sha256);
            if tag == "split" {
                assert!(m.backend.assignments.iter().all(|a| a.parts.len() == 2));
            }
        }
        let manifest = out.join("run/manifest.json");
        replay(&manifest, RunOptions::default()).unwrap();
        for (name, asset) in [
            ("ground.json", "propagation.reflection.table"),
            ("terrain/map.tif", "terrain/map.tif"),
        ] {
            let path = case.0.join(name);
            let original = fs::read(&path).unwrap();
            let mut changed = original.clone();
            // Preserve length and format to force a content check.
            if name == "ground.json" {
                let i = changed.windows(5).position(|w| w == b"10000").unwrap();
                changed[i] = b'2';
            } else {
                *changed.last_mut().unwrap() ^= 1;
            }
            fs::write(&path, changed).unwrap();
            let err = replay(&manifest, RunOptions::default())
                .unwrap_err()
                .to_string();
            assert!(err.contains(asset) && err.contains("changed"), "{err}");
            fs::write(path, original).unwrap();
        }

        // Match the medium to air to suppress the echo without changing the
        // trajectory, search or fit boundaries. At 0, 30 and nearly 75 ms
        // the strip bounce lies south of, inside and north of the tile.
        // Both valley walls remain available throughout the flight.
        let table = case.0.join("ground.json");
        let matched = fs::read_to_string(&table).unwrap().replace("10000", "1");
        fs::write(table, matched).unwrap();
        let direct = case.0.join("matched");
        run_offline(&file, &direct, RunOptions::with_threads(1)).unwrap();
        for tap in TAPS {
            let both = samples(&out, tap);
            let one = samples(&direct, tap);
            for n in [0, 3000, 7499] {
                let delta = libm::hypot(
                    (both[2 * n] - one[2 * n]).into(),
                    (both[2 * n + 1] - one[2 * n + 1]).into(),
                );
                if valley || n == 3000 {
                    assert!(delta > 0.01, "missing echo at {tap:?} sample {n}");
                } else {
                    assert_eq!(delta, 0.0, "unexpected echo at {tap:?} sample {n}");
                }
            }
        }
    }
}
