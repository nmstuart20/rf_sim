//! Atmospheric propagation end to end (contracts §32): the envelope and the carrier
//! take different delays through one satellite pass, links under the ionosphere are
//! untouched by it, hashes do not depend on threads, and truth stays privileged.

#![forbid(unsafe_code)]

use std::f64::consts::TAU;
use std::fs;
use std::path::{Path, PathBuf};

use iqsim_behavior::RxId;
use iqsim_core::{BlockSpec, ClockMap, SampleIndex, TruthTime};
use iqsim_geo::SPEED_OF_LIGHT_M_S;
use iqsim_render::{Backend, CpuBackend};
use iqsim_runtime::geometry::{SplitReason, direct_excess, fit_path};
use iqsim_runtime::scene::{SceneBuilder, StaticWaveform};
use iqsim_runtime::{
    ATMOSPHERE_TRUTH_SCHEMA_VERSION, Pipeline, RunOptions, RunPlan, TRUTH_SCHEMA_VERSION, replay,
    resolve, run_offline,
};
use serde_json::Value;

const LEO: &str = include_str!("../../../examples/atmosphere_leo.toml");
const MOVING: &str = include_str!("../../../examples/moving.toml");

const KLOBUCHAR: &str = "[atmosphere.ionosphere]\n\
    klobuchar = { alpha = [1.21e-8, 1.49e-8, -5.96e-8, -1.19e-7], \
    beta = [1.17e5, 1.31e5, -6.55e4, -2.62e5] }\n";

fn examples() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples")
}

fn plan(text: &str) -> RunPlan {
    RunPlan::new(resolve(&iqsim_scenario::parse(text).unwrap(), &examples()).unwrap()).unwrap()
}

struct Dir(PathBuf);

impl Dir {
    fn new(tag: &str) -> Self {
        let d = std::env::temp_dir().join(format!("iqsim-atmos-{tag}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&d);
        fs::create_dir_all(d.join("satellite")).unwrap();
        fs::copy(
            examples().join("satellite/vanguard.tle"),
            d.join("satellite/vanguard.tle"),
        )
        .unwrap();
        Self(d)
    }

    /// Runs `text` with `threads`; the sample files in stream order, and truth.
    fn run(&self, text: &str, name: &str, threads: usize) -> (Vec<Vec<u8>>, Value) {
        let file = self.0.join(format!("{name}.toml"));
        fs::write(&file, text).unwrap();
        let out = self.0.join(name);
        let m = run_offline(&file, &out, RunOptions::with_threads(threads)).unwrap();
        let samples = m
            .outputs
            .iter()
            .map(|o| fs::read(out.join(&o.path)).unwrap())
            .collect();
        let truth = fs::read(out.join("run/truth.json")).unwrap();
        (samples, serde_json::from_slice(&truth).unwrap())
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

/// Validation table, "Code–carrier divergence". The delay polynomial gives the code,
/// the rendered IQ gives the carrier. Their difference, unwrapped over ten minutes of
/// the pass, must follow 2·I.
#[test]
fn code_minus_carrier_follows_twice_the_ionosphere() {
    let text = LEO
        .replace("duration = \"10 ms\"", "duration = \"600 s\"")
        .replace("sample_rate = \"1 MS/s\"", "sample_rate = \"20 MS/s\"")
        .replace("block = \"1 ms\"", "block = \"10 us\"");
    let p = plan(&text);
    let s = &p.streams[0];
    let len = s.resolved.block_len;
    let atmosphere = p.resolved.atmosphere.as_ref().unwrap().model.clone();
    let builder = SceneBuilder::new(
        s.scene.clone(),
        &s.target,
        &s.clock,
        BlockSpec::new(len).unwrap(),
    )
    .unwrap()
    .with_atmosphere(atmosphere.clone());
    let model = builder.path_model(0).unwrap();
    let geometry = builder.path_geometry(0).unwrap();
    let carrier_hz = 1575.42e6;
    let backend = CpuBackend::new(1);
    let step = 20_000; // 0.2 s
    let (mut offset, mut last, mut branch) = (None, 0.0_f64, None);
    let mut jumps = 0;
    let (mut worst, mut low, mut high) = (0.0_f64, f64::MAX, 0.0_f64);
    for k in 0..3000_u64 {
        let b = k * step;
        let n = SampleIndex::new(b * len);
        let work = builder.build_block(b).unwrap();
        let mut iq = vec![0_i64; 2 * len as usize];
        backend.render(&work, &mut iq).unwrap();
        let fit = fit_path(&model, &s.clock, n, len).unwrap();
        let delay = fit.segments[0].delay.eval(0).unwrap().to_samples_f64() / 20e6;
        // Both offsets are zero: baseband phase is −f_c times the carrier's delay.
        let phase = libm::atan2(iq[1] as f64, iq[0] as f64) / TAU;
        let cycles = carrier_hz * delay;
        let mut divergence = (cycles - libm::floor(cycles)) + phase;
        divergence += libm::round(last - divergence);
        last = divergence;
        let t = s.clock.instant(n).unwrap();
        let lt = geometry.at(t).unwrap();
        let e = direct_excess(&atmosphere, &lt.tx, &lt.rx, carrier_hz).unwrap();
        let i = e.ionosphere_s;
        if branch.is_some_and(|b| b != e.branch) {
            // Klobuchar's day and night formulas do not meet (contracts §32.3): a step
            // of whole cycles that unwrapping cannot see. Count cycles afresh.
            (offset, jumps) = (None, jumps + 1);
        }
        branch = Some(e.branch);
        (low, high) = (low.min(i), high.max(i));
        let error = divergence - 2.0 * i * carrier_hz;
        let constant = *offset.get_or_insert(libm::round(error));
        worst = worst.max((error - constant).abs());
    }
    assert_eq!(jumps, 1);
    let metres = SPEED_OF_LIGHT_M_S / carrier_hz;
    println!(
        "I from {:.3} to {:.3} m; worst divergence error {:.2} mm",
        low * SPEED_OF_LIGHT_M_S,
        high * SPEED_OF_LIGHT_M_S,
        worst * metres * 1e3
    );
    // The delay moves by many cycles, so unwrapping proves the sign and the factor.
    assert!((high - low) * carrier_hz > 10.0);
    // 10⁻³ samples of delay and 10⁻² rad of phase.
    let budget = 1e-3 / 20e6 * carrier_hz + 1e-2 / TAU;
    assert!(worst < budget, "{worst} cycles against {budget}");
}

/// The fitted polynomials stay inside the unchanged budgets through the pass, also at a
/// low carrier and across the Klobuchar model's formula changes.
#[test]
fn fits_meet_the_existing_budgets() {
    let mut atmosphere_splits = 0;
    for carrier in ["1575.42 MHz", "137.5 MHz"] {
        let text = LEO
            .replace("1575.42 MHz", carrier)
            .replace("duration = \"10 ms\"", "duration = \"1500 s\"");
        let p = plan(&text);
        let s = &p.streams[0];
        let len = s.resolved.block_len;
        let builder = SceneBuilder::new(
            s.scene.clone(),
            &s.target,
            &s.clock,
            BlockSpec::new(len).unwrap(),
        )
        .unwrap()
        .with_atmosphere(p.resolved.atmosphere.as_ref().unwrap().model.clone());
        let model = builder.path_model(0).unwrap();
        let blocks = s.resolved.sample_count / len;
        let mut check = |b: u64| {
            let n0 = b * len;
            let fit = fit_path(&model, &s.clock, SampleIndex::new(n0), len).unwrap();
            atmosphere_splits += fit
                .splits
                .iter()
                .filter(|s| s.reason == SplitReason::Atmosphere)
                .count();
            for seg in &fit.segments {
                for j in [0, seg.len / 3, seg.len - 1] {
                    let e = model
                        .exact(&s.clock, SampleIndex::new(n0 + seg.first + j))
                        .unwrap();
                    let d = seg.delay.eval(j).unwrap().to_samples_f64() - e.delay_samples;
                    let ph = seg.phase.eval(j).unwrap().wrapping_sub(e.phase).to_bits() as i64;
                    assert!(d.abs() < 1e-3, "{carrier} block {b}: {d} samples");
                    let ph = ph as f64 / 18_446_744_073_709_551_616.0 * TAU;
                    assert!(ph.abs() < 1e-2, "{carrier} block {b}: {ph} rad");
                }
            }
        };
        for b in (0..blocks).step_by(9973) {
            check(b);
        }
        // The block where the Klobuchar cosine starts, by bisection.
        let branch = |b: u64| {
            let t = s.clock.instant(SampleIndex::new(b * len)).unwrap();
            let lt = builder.path_geometry(0).unwrap().at(t).unwrap();
            let a = &p.resolved.atmosphere.as_ref().unwrap().model;
            direct_excess(a, &lt.tx, &lt.rx, 1e9).unwrap().branch
        };
        let (mut lo, mut hi) = (510_000, 520_000);
        let night = branch(lo);
        assert_ne!(night, branch(hi));
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if branch(mid) == night {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        for b in lo - 1..=hi {
            check(b);
        }
    }
    // Exactly the one crossing at each carrier.
    assert_eq!(atmosphere_splits, 2);
}

/// Validation table, "Atmosphere isolation": an aircraft link under the shell gives the
/// same bits with the ionosphere on or off, and with it alone the same as in vacuum.
#[test]
fn a_link_below_the_shell_ignores_the_ionosphere() {
    let dir = Dir::new("below");
    let troposphere = "[atmosphere.troposphere]\nmodel = \"refractivity\"\n";
    let (vacuum, t0) = dir.run(MOVING, "vacuum", 2);
    let (iono, t1) = dir.run(&format!("{MOVING}\n{KLOBUCHAR}"), "iono", 2);
    let (tropo, t2) = dir.run(&format!("{MOVING}\n{troposphere}"), "tropo", 2);
    let (both, t3) = dir.run(&format!("{MOVING}\n{troposphere}{KLOBUCHAR}"), "both", 2);
    assert!(!vacuum[0].is_empty());
    assert_eq!(vacuum, iono);
    assert_eq!(tropo, both);
    assert_ne!(vacuum, tropo);
    assert_eq!(t0["truth_schema_version"], TRUTH_SCHEMA_VERSION);
    assert!(t0.get("atmosphere").is_none());
    for t in [&t1, &t2, &t3] {
        assert_eq!(t["truth_schema_version"], ATMOSPHERE_TRUTH_SCHEMA_VERSION);
    }
    assert_eq!(t2["atmosphere"], t3["atmosphere"]);
    // About 20 km at 270 to 317 N-units.
    let d = &t2["links"][0]["atmosphere"];
    let metres = d["troposphere_delay_s"].as_f64().unwrap() * SPEED_OF_LIGHT_M_S;
    assert!((4.5..6.5).contains(&metres), "{metres} m");
}

/// Validation table, "Atmosphere replay" (threads), the truth log's content and its
/// absence from every consumer-visible file.
#[test]
fn the_example_is_deterministic_and_keeps_its_truth_private() {
    let dir = Dir::new("leo");
    let text = LEO.replace(
        "[atmosphere]",
        "[truth]\nstate_interval = \"4 ms\"\n\n[atmosphere]",
    );
    let (one, truth) = dir.run(&text, "one", 1);
    let (many, again) = dir.run(&text, "many", 7);
    assert_eq!(one, many);
    assert_eq!(truth, again);
    let rows = truth["atmosphere"]["paths"].as_array().unwrap();
    // 0, 4 and 8 ms of a 10 ms run.
    assert_eq!(rows.len(), 3);
    let link = &truth["links"][0];
    for r in rows {
        let g = |k: &str| r[k].as_f64().unwrap();
        assert_eq!(r["ray"], "direct");
        assert_eq!(r["emitter"], "downlink");
        assert!((0.0..1.6).contains(&g("elevation_rad")));
        assert!(g("troposphere_delay_s") * SPEED_OF_LIGHT_M_S > 2.3);
        let i = 40.3e16 * g("slant_tec_tecu") / (SPEED_OF_LIGHT_M_S * 1575.42e6 * 1575.42e6);
        assert!((g("ionosphere_group_delay_s") / i - 1.0).abs() < 1e-12);
    }
    let first = &rows[0];
    assert_eq!(first["time_ps"], 0);
    let sum: f64 = [
        "geometric_delay_s",
        "troposphere_delay_s",
        "ionosphere_group_delay_s",
    ]
    .iter()
    .map(|k| first[*k].as_f64().unwrap())
    .sum();
    assert!((sum - link["delay_s"].as_f64().unwrap()).abs() < 1e-15);
    assert!(dir.0.join("one/run/truth/path_delays.parquet").exists());
    // Consumer files: everything outside run/.
    let mut stack = vec![dir.0.join("one")];
    let mut seen = 0;
    while let Some(d) = stack.pop() {
        for e in fs::read_dir(d).unwrap() {
            let path = e.unwrap().path();
            if path.is_dir() {
                if path.file_name().unwrap() != "run" {
                    stack.push(path);
                }
            } else if path.extension().is_some_and(|x| x != "sigmf-data") {
                let text = String::from_utf8_lossy(&fs::read(&path).unwrap()).to_lowercase();
                for word in ["atmospher", "ionospher", "tropospher", "tec", "klobuchar"] {
                    assert!(!text.contains(word), "{word} in {}", path.display());
                }
                seen += 1;
            }
        }
    }
    assert!(seen > 0);
    for name in ["one", "many"] {
        replay(
            &dir.0.join(name).join("run/manifest.json"),
            RunOptions::with_threads(3),
        )
        .unwrap();
    }
    iqsim_testkit::assert_golden("runtime/atmosphere_leo", &one[0]);
}

/// Pulses over a satellite link with a ground reflection: each ray logs its own delays,
/// and the engine's arrival windows, which know only the direct ray, still hand every
/// block all the emissions it needs (contracts §32.5).
#[test]
fn reflected_pulses_stay_inside_the_arrival_windows() {
    let text = LEO
        .replace("1575.42 MHz", "150 MHz")
        .replace("alt = \"10 m MSL\"", "alt = \"9000 m MSL\"")
        .replace(
            "behavior = \"always_on\"\nwaveform = \"cw\"",
            "behavior = \"periodic\"\nwaveform = \"pulse\"\n\
             pulse = { width = \"2 us\", rise = \"100 ns\", fall = \"100 ns\" }\n\
             periodic = { interval = \"97 us\", start = \"0 us\" }",
        )
        + "\n[propagation.reflection]\n";
    let p = plan(&text);
    let s = &p.streams[0];
    let atmosphere = p.resolved.atmosphere.as_ref().unwrap().model.clone();
    let builder = SceneBuilder::new(
        s.scene.clone(),
        &s.target,
        &s.clock,
        BlockSpec::new(s.resolved.block_len).unwrap(),
    )
    .unwrap()
    .with_sample_limit(s.resolved.sample_count)
    .with_propagation(p.resolved.propagation.clone().unwrap(), None)
    .unwrap()
    .with_atmosphere(atmosphere);
    let mut pipe = Pipeline::new(&p).unwrap();
    let backend = CpuBackend::new(2);
    let mut sets = Vec::new();
    while pipe.step(&backend).unwrap().is_some() {
        let (first, last) = builder.block_span(sets.len() as u64).unwrap();
        let to = TruthTime::from_ps(last.ps().as_ps() + 1);
        let e = pipe.engine();
        sets.push(e.emissions_for(RxId(0), first.ps(), to).unwrap());
    }
    let run = pipe.finish();
    let all = &run.truth.emissions;
    let (mut heard, mut echoes) = (0, 0);
    for (b, set) in sets.iter().enumerate() {
        let (windowed, _) = builder.build_block_with(b as u64, set).unwrap();
        let (exhaustive, log) = builder.build_block_with(b as u64, all).unwrap();
        assert_eq!(windowed, exhaustive, "block {b}");
        heard += set.len();
        echoes += log.reflected_segments.iter().filter(|r| **r).count();
    }
    // The first pulse needs about 2.6 ms to arrive, then roughly 10 per block. The
    // windows' 1 ms for reflections offers each pulse to two blocks, never to all.
    assert!(heard > 60 && heard < 2 * all.len(), "{heard}");
    assert!(echoes > 0);

    let truth = iqsim_runtime::truth_record(&p, &run).unwrap();
    let rows = truth["atmosphere"]["paths"].as_array().unwrap();
    let find = |ray: &str| rows.iter().find(|r| r["ray"] == ray).unwrap();
    let get = |ray: &str, key: &str| find(ray)[key].as_f64().unwrap();
    // The bounce crosses the lowest 9 km twice more than the direct ray does.
    let extra = get("reflected", "troposphere_delay_s") - get("direct", "troposphere_delay_s");
    assert!((1e-9..1e-7).contains(&extra), "{extra}");
    assert!(get("reflected", "geometric_delay_s") > get("direct", "geometric_delay_s"));
    // Both rays cross the shell once, near each other.
    let ratio = get("reflected", "slant_tec_tecu") / get("direct", "slant_tec_tecu");
    assert!((0.9..1.1).contains(&ratio), "{ratio}");
}

/// A relay's uplink has its own atmosphere, at the uplink carrier.
#[test]
fn a_relay_uplink_takes_its_own_delay() {
    let text = include_str!("../../../examples/satellite.toml")
        .replace(", \"interferer\"", "")
        .replace("noise_figure = \"2 dB\"", "");
    let source = |text: &str| {
        let p = plan(text);
        let StaticWaveform::Continuous(c) = &p.emitters[0].waveform else {
            panic!("a relay is a continuous source")
        };
        let mut iq = vec![[0.0; 2]; 64];
        c.source.0.lock().unwrap().fill(4000, &mut iq).unwrap();
        (iq, p)
    };
    let (vacuum, _) = source(&text);
    let (air, p) = source(&format!(
        "{text}\n[atmosphere]\ngps_utc_offset = 13\n\
         [atmosphere.troposphere]\nmodel = \"refractivity\"\n{KLOBUCHAR}"
    ));
    // The turned phase must be −f·(T − I) of the ground-to-satellite leg.
    let up = p
        .resolved
        .emitters
        .iter()
        .position(|e| e.name == "uplink")
        .unwrap();
    let path = iqsim_runtime::geometry::PathGeometry {
        rx: p.emitters[0].trajectory.clone(),
        tx: p.emitters[up].trajectory.clone(),
    };
    let at = iqsim_core::AcqInstant::from_truth_time(TruthTime::from_ps(4_000_000_000));
    let lt = path.at(at).unwrap();
    let model = &p.resolved.atmosphere.as_ref().unwrap().model;
    let e = direct_excess(model, &lt.tx, &lt.rx, 1.5e9).unwrap();
    assert!(e.troposphere_s > 7e-9 && e.ionosphere_s > 4e-9);
    let want = -1.5e9 * e.phase_s();
    for (v, a) in vacuum.iter().zip(&air) {
        let turned = libm::atan2(a[1] * v[0] - a[0] * v[1], a[0] * v[0] + a[1] * v[1]) / TAU;
        let error = turned - want;
        let error = error - libm::round(error);
        assert!(error.abs() < 5e-3, "{turned} against {want} cycles");
    }
}
