//! Independent coherent demodulation of the generated example's consumer bytes.
#![forbid(unsafe_code)]

use iqsim_runtime::{
    RunOptions, RunPlan, replay, replay_bundle, resolve, run_offline, scene::StaticWaveform,
    write_bundle,
};
use std::{fs, path::Path};

const EXAMPLE: &str = include_str!("../../../examples/multitone.toml");

fn demod(bytes: &[u8], port: bool, hz: f64) -> (f64, f64) {
    let stride = if port { 8 } else { 4 };
    let mut re = 0.;
    let mut im = 0.;
    // The last 2 ms contain whole cycles, well beyond the onset and filter halo.
    for (k, sample) in bytes.chunks_exact(stride).enumerate().skip(10_000) {
        let component = |x: &[u8]| {
            if port {
                f64::from(f32::from_le_bytes(x.try_into().unwrap()))
            } else {
                f64::from(i16::from_le_bytes(x.try_into().unwrap())) / 32768.
            }
        };
        let (i, q) = sample.split_at(stride / 2);
        let (i, q) = (component(i), component(q));
        let (s, c) = libm::sincos(-std::f64::consts::TAU * hz * k as f64 / 10e6);
        re += i * c - q * s;
        im += i * s + q * c;
    }
    (libm::hypot(re, im) / 20000., libm::atan2(im, re))
}

#[test]
fn one_period_per_emitter_across_both_taps() {
    let parsed = iqsim_scenario::parse(EXAMPLE).unwrap();
    let plan = RunPlan::new(resolve(&parsed, Path::new(".")).unwrap()).unwrap();
    assert_eq!(plan.streams.len(), 2);
    for s in &plan.streams {
        let StaticWaveform::Continuous(src) = &s.scene.emitters[0].waveform else {
            panic!()
        };
        let StaticWaveform::Continuous(original) = &plan.emitters[0].waveform else {
            panic!()
        };
        assert_eq!(src.source, original.source);
        assert_eq!(src.timeline.len, 20);
        // Two compatible paths share the filtered window within this tap.
        let mut scene = s.scene.clone();
        let mut second = scene.emitters[0].clone();
        second.power_w *= 0.25;
        scene.emitters.push(second);
        let builder = iqsim_runtime::scene::SceneBuilder::new(
            scene,
            &s.target,
            &s.clock,
            iqsim_core::BlockSpec::new(10_000).unwrap(),
        )
        .unwrap();
        let work = builder.build_block(1).unwrap();
        assert_eq!(work.paths.len(), 2);
        assert_eq!(work.windows.headers.len(), 1);
    }
}

#[test]
fn demodulate_both_taps_check_clock_isolation_halos_and_replay() {
    struct Scratch(std::path::PathBuf);
    impl Drop for Scratch {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }
    let scratch = (0..)
        .find_map(|n| {
            let dir =
                std::env::temp_dir().join(format!("iqsim-multitone-{}-{n}", std::process::id()));
            match fs::create_dir(&dir) {
                Ok(()) => Some(Scratch(dir)),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => None,
                Err(e) => panic!("{e}"),
            }
        })
        .unwrap();
    let dir = &scratch.0;
    let run = |name: &str, text: &str| {
        let file = dir.join(format!("{name}.toml"));
        fs::write(&file, text).unwrap();
        run_offline(&file, &dir.join(name), RunOptions::with_threads(2)).unwrap()
    };
    let m = run("base", EXAMPLE);
    assert!(m.assets.is_empty());
    let base = dir.join("base");
    let truth: serde_json::Value =
        serde_json::from_slice(&fs::read(base.join("run/truth.json")).unwrap()).unwrap();
    let b = &truth["behavior"];
    assert!(
        b["commit_boundary_ps"].as_i64().unwrap() - b["processed_ps"].as_i64().unwrap()
            > 30_000_000
    );
    let manifest = base.join("run/manifest.json");
    assert_eq!(
        replay(&manifest, RunOptions::with_threads(1))
            .unwrap()
            .outputs_matched,
        2
    );
    let bundle = dir.join("bundle");
    write_bundle(&manifest, &bundle).unwrap();
    assert_eq!(
        replay_bundle(&bundle, RunOptions::default())
            .unwrap()
            .outputs_matched,
        2
    );
    run(
        "split",
        &EXAMPLE.replace("block = \"1 ms\"", "block = \"375.1 us\""),
    );
    let shifted = run(
        "shift",
        &EXAMPLE.replace(
            "name = \"rx\"",
            "name = \"rx\"\nclock = { offset = \"50 ns\" }",
        ),
    );
    let narrow = run(
        "narrow",
        &EXAMPLE.replacen(
            "bandwidth = \"8 MHz\"",
            "bandwidth = \"5 MHz\"\nresponse = { stopband = \"7 MHz\" }",
            1,
        ),
    );
    // Preserve the RF tones while changing the rate ratio from 5 to 100/21.
    run(
        "fractional",
        &EXAMPLE
            .replace("2 MS/s", "2.1 MS/s")
            .replace("period_samples = 20", "period_samples = 21"),
    );
    for (index, output) in m.outputs.iter().enumerate() {
        let port = output.stream_id == "port";
        let data = fs::read(base.join(&output.path)).unwrap();
        let (level, phase) = demod(&data, port, 3.8e6);
        let alias = demod(&data, port, -4.8e6).0 / level;
        let image = demod(&data, port, 1.8e6).0.max(demod(&data, port, 3.2e6).0) / level;
        let fractional = fs::read(dir.join("fractional").join(&output.path)).unwrap();
        let (other_level, other_phase) = demod(&fractional, port, 3.8e6);
        assert!((other_level / level - 1.).abs() < 1e-4);
        assert!(libm::cos(other_phase - phase) > 0.999999);
        eprintln!(
            "{} level {level} alias {alias} image {image}",
            output.stream_id
        );
        // Friis at 2982.56 m, 1 W, half-amplitude tone, then each tap’s scale.
        let path = 299_792_458. / (4. * std::f64::consts::PI * 1094.5e6 * 2982.56);
        let scale_w: f64 = if port { 1e-7 } else { 1e-6 / 1000. };
        let expected_level = 0.5 * path / scale_w.sqrt();
        assert!((level / expected_level - 1.).abs() < 0.01);
        assert!(alias.max(image) < if port { 1e-5 } else { 0.005 });
        // Changing the block size changes the geometry fit nodes (§14).
        // As in iq_file.rs, compare every sample within fit/ADC rounding.
        let other = fs::read(dir.join("split").join(&output.path)).unwrap();
        assert_eq!(other.len(), data.len());
        if port {
            let floats = |v: &[u8]| f32::from_le_bytes(v.try_into().unwrap());
            for (x, y) in data.as_chunks::<4>().0.iter().zip(other.as_chunks::<4>().0) {
                assert!(f64::from((floats(x) - floats(y)).abs()) <= 1e-6 * level);
            }
        } else {
            let code = |v: &[u8]| i16::from_le_bytes(v.try_into().unwrap());
            for (x, y) in data.as_chunks::<2>().0.iter().zip(other.as_chunks::<2>().0) {
                assert!(code(x).abs_diff(code(y)) <= 1);
            }
        }
        if port {
            assert_eq!(narrow.outputs[index].sha256, output.sha256);
            assert_eq!(shifted.outputs[index].sha256, output.sha256);
            assert!(data[..4000 * 8].iter().all(|&b| b == 0));
        } else {
            let attenuated = fs::read(dir.join("narrow").join(&output.path)).unwrap();
            assert!(demod(&attenuated, false, 3.8e6).0 < 0.005 * level);
            let changed = fs::read(dir.join("shift").join(&output.path)).unwrap();
            let delta = demod(&changed, false, 3.8e6).1 - phase;
            let expected = std::f64::consts::TAU * 3.8e6 * 50e-9;
            assert!(
                libm::cos(delta - expected) > 0.99999,
                "{delta} vs {expected}"
            );
        }
    }
}
