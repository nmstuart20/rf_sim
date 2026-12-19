//! Receiver clocks (prompt 15): the sampling oscillator moves IQ by the predicted
//! amount, the timestamp clock moves only metadata, coherent channels at different
//! rates share one error process, and the antenna port is untouched.
//!
//! Predictions come from the model's definition (contracts §3): oscillator time θ,
//! acquisition instant t(θ) = offset + θ − e(θ) with gained time e(θ) = y·θ for a
//! constant fractional frequency error y; an oscillator-coupled LO runs at f_c(1 + y),
//! so its phase is f_c·(t + e) cycles. A tone at f_e then reaches baseband with phase
//! (f_e − f_c)·t − f_c·e − f_e·τ.

mod common;

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use iqsim_core::oscillator::frequency_q64_from_ppm;
use iqsim_core::{
    BlockSpec, ChannelTimebase, ClockMap, Oscillator, OscillatorClockMap, OscillatorParams,
    ResponseSpec, SampleIndex, SampleRate, TapKind, TargetScale, TruthTime,
};
use iqsim_io::sigmf::{decode_cf32, read_recording};
use iqsim_receiver::{
    AdcConfig, ChainConfig, FrontEnd, OutputFormat, ReceiverChannelState, Samples,
};
use iqsim_render::{Backend, CpuBackend};
use iqsim_runtime::scene::{
    PulseSpec, StaticEmitter, StaticScene, StaticSceneBuilder, StaticTarget, StaticWaveform,
};
use iqsim_runtime::{RunOptions, run_offline};

const TAU: f64 = 2.0 * core::f64::consts::PI;

fn scratch(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("iqsim-clock-{}-{tag}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

/// A static scene: one CW emitter at `f_mhz` and the receivers given as TOML.
fn scenario(f_mhz: f64, receivers: &str) -> String {
    format!(
        r#"schema_version = 1
epoch = 2026-03-01T12:00:00Z
seed = 42
run_mode = "offline"

[metadata]
name = "clock"

[render]
duration = "1 ms"
block = "1 ms"

[[platforms]]
name = "site"
position = {{ lat = 0, lon = 0, alt = "0 m HAE" }}

[[platforms]]
name = "far"
position = {{ lat = 0, lon = 0.05, alt = "0 m HAE" }}

[[emitters]]
name = "cw"
platform = "far"
frequency = "{f_mhz} MHz"
power = "30 dBm"
behavior = "always_on"
waveform = "cw"

[[sinks]]
name = "rec"
kind = "sigmf"
format = "cf32_le"
{receivers}
"#
    )
}

/// A receiver with `extra` receiver-level lines and channels `(name, rate)`.
fn receiver(name: &str, extra: &str, channels: &[(&str, &str)]) -> String {
    receiver_at(name, extra, channels, "1090 MHz")
}

/// [`receiver`] with channels centred at `center`.
fn receiver_at(name: &str, extra: &str, channels: &[(&str, &str)], center: &str) -> String {
    let mut s = format!("\n[[receivers]]\nname = \"{name}\"\nplatform = \"site\"\n{extra}\n");
    for (ch, rate) in channels {
        s.push_str(&format!(
            "\n[[receivers.channels]]\nname = \"{ch}\"\ncenter_frequency = \"{center}\"\nsample_rate = \"{rate}\"\nbandwidth = \"6 MHz\"\nthermal_noise = false\nfront_end = {{ gain = \"20 dB\", noise_figure = \"5 dB\" }}\nadc = {{ full_scale = \"-40 dBm\" }}\nsinks = [\"rec\"]\n"
        ));
    }
    s
}

fn run(tag: &str, text: &str) -> (PathBuf, iqsim_contracts::RunManifest) {
    let dir = scratch(tag);
    let file = dir.join("scenario.toml");
    fs::write(&file, text).unwrap();
    let out = dir.join("out");
    let m = run_offline(&file, &out, RunOptions::with_threads(4)).unwrap_or_else(|e| panic!("{e}"));
    (out, m)
}

fn iq(out: &Path, stem: &str) -> Vec<(f64, f64)> {
    let r = read_recording(&out.join("consumer/rec"), stem).unwrap();
    decode_cf32(&r.data)
        .unwrap()
        .as_chunks::<2>()
        .0
        .iter()
        .map(|[i, q]| (f64::from(*i), f64::from(*q)))
        .collect()
}

/// Unwrapped phase of b·conj(a), cycles, from sample 0.
fn phase_difference(a: &[(f64, f64)], b: &[(f64, f64)]) -> Vec<f64> {
    let mut out = Vec::with_capacity(a.len());
    let mut prev = 0.0;
    let mut turns = 0.0;
    for (x, y) in a.iter().zip(b) {
        let re = y.0 * x.0 + y.1 * x.1;
        let im = y.1 * x.0 - y.0 * x.1;
        let p = libm::atan2(im, re) / TAU;
        if !out.is_empty() {
            if p - prev > 0.5 {
                turns -= 1.0;
            } else if p - prev < -0.5 {
                turns += 1.0;
            }
        }
        prev = p;
        out.push(p + turns);
    }
    out
}

fn wrap(c: f64) -> f64 {
    c - libm::round(c)
}

fn truth_stream(out: &Path, id: &str) -> serde_json::Value {
    let t: serde_json::Value =
        serde_json::from_slice(&fs::read(out.join("run/truth.json")).unwrap()).unwrap();
    t["streams"]
        .as_array()
        .unwrap()
        .iter()
        .find(|s| s["stream"] == id)
        .unwrap()
        .clone()
}

/// Two receivers on one mast see one CW tone 1 MHz above centre. Receiver b's
/// oscillator starts 100 ns late and runs 1 ppm fast; its IQ differs from a's by the
/// predicted phase Δf·(offset − y·θ) − f_c·y·θ at every sample. Receiver c differs from
/// a only in its timestamp clock (+1 µs): identical samples, a later SigMF datetime
/// and reported time.
#[test]
fn sampling_error_moves_iq_and_timestamp_offset_moves_only_metadata() {
    let text = scenario(
        1091.0,
        &(receiver("rx_a", "", &[("ch0", "16 MS/s")])
            + &receiver(
                "rx_b",
                "clock = { offset = \"100 ns\", frequency_error_ppm = 1.0 }",
                &[("ch0", "16 MS/s")],
            )
            + &receiver(
                "rx_c",
                "timestamp = { model = \"independent\", offset = \"1 us\" }",
                &[("ch0", "16 MS/s")],
            )),
    );
    let (out, m) = run("cw", &text);
    let (a, b) = (iq(&out, "rx_a.ch0"), iq(&out, "rx_b.ch0"));
    let (df, fc, offset, y, fs) = (1e6, 1090e6, 100e-9, 1e-6, 16e6);
    let measured = phase_difference(&a, &b);
    let mut worst: f64 = 0.0;
    for (n, p) in measured.iter().enumerate() {
        let theta = n as f64 / fs;
        let expected = df * (offset - y * theta) - fc * y * theta;
        worst = worst.max(wrap(p - expected).abs());
    }
    eprintln!(
        "CW phase residual: {worst:.2e} cycles over {} samples",
        measured.len()
    );
    // Total predicted drift is 1.09 cycles: the LO coupling and its sign are visible.
    assert!(worst < 2e-4, "{worst}");
    let ratios: Vec<f64> = a
        .iter()
        .zip(&b)
        .map(|(x, y)| (x.0 * x.0 + x.1 * x.1).sqrt() / (y.0 * y.0 + y.1 * y.1).sqrt())
        .collect();
    let (k, r) = ratios
        .iter()
        .enumerate()
        .max_by(|p, q| (p.1 - 1.0).abs().total_cmp(&(q.1 - 1.0).abs()))
        .unwrap();
    eprintln!("CW amplitude ratio: worst {r} at sample {k}");
    // The default 16-bit ADC: one LSB is 2.5·10⁻⁴ of this 0.124-full-scale tone.
    assert!((r - 1.0).abs() < 6e-4, "{r} at {k}");
    // c: same samples, later labels.
    let hash = |id: &str| {
        m.outputs
            .iter()
            .find(|o| o.stream_id == id)
            .unwrap()
            .sha256
            .clone()
    };
    assert_eq!(hash("rx_c.ch0"), hash("rx_a.ch0"));
    assert_ne!(hash("rx_b.ch0"), hash("rx_a.ch0"));
    let datetime = |stem: &str| {
        read_recording(&out.join("consumer/rec"), stem)
            .unwrap()
            .meta["captures"][0]["core:datetime"]
            .as_str()
            .unwrap()
            .to_owned()
    };
    assert_eq!(datetime("rx_a.ch0"), "2026-03-01T12:00:00.000000000000Z");
    assert_eq!(datetime("rx_c.ch0"), "2026-03-01T12:00:00.000001000000Z");
    // b's ideal timestamp clock labels the true (late) acquisition instant.
    assert_eq!(datetime("rx_b.ch0"), "2026-03-01T12:00:00.000000100000Z");
    // Truth keeps acquisition and reported time apart.
    let (ta, tb, tc) = (
        truth_stream(&out, "rx_a.ch0"),
        truth_stream(&out, "rx_b.ch0"),
        truth_stream(&out, "rx_c.ch0"),
    );
    assert_eq!(ta["first_sample_acquisition"][0], 0);
    assert_eq!(tb["first_sample_acquisition"][0], 100_000);
    assert_eq!(tc["first_sample_acquisition"][0], 0);
    assert_eq!(tc["first_sample_reported"][0], 1_000_000);
}

/// A sample-counter timestamp reports oscillator time: with the clock 100 ns late and
/// a 2 µs label offset, sample 0 (acquired at 100 ns) is labelled 2 µs.
#[test]
fn a_sample_counter_timestamp_follows_the_oscillator() {
    let text = scenario(
        1091.0,
        &receiver(
            "rx",
            "clock = { offset = \"100 ns\", frequency_error_ppm = 3.0 }\ntimestamp = { model = \"sample_counter\", offset = \"2 us\" }",
            &[("ch0", "16 MS/s")],
        ),
    );
    let (out, _) = run("counter", &text);
    let t = truth_stream(&out, "rx.ch0");
    assert_eq!(t["first_sample_acquisition"][0], 100_000);
    assert_eq!(t["first_sample_reported"][0], 2_000_000);
}

/// Coherent channels at 16 and 10 MS/s share one stochastic oscillator (random-walk
/// frequency, 10 µs knots). At their common nominal instants (every 500 ns) both see
/// the same phase error, which is far from a straight line, so the process is shared
/// and not merely the same constant offset.
#[test]
fn coherent_channels_at_different_rates_share_the_error_process() {
    let clock = "clock = { frequency_error_ppm = 0.5, random_walk_per_sqrt_s = 1e-4, update_interval = \"10 us\" }";
    let channels = [("ch0", "16 MS/s"), ("ch1", "10 MS/s")];
    let text = scenario(
        1091.0,
        &(receiver("ref", "", &channels) + &receiver("rx", clock, &channels)),
    );
    let (out, _) = run("coherent", &text);
    let p16 = phase_difference(&iq(&out, "ref.ch0"), &iq(&out, "rx.ch0"));
    let p10 = phase_difference(&iq(&out, "ref.ch1"), &iq(&out, "rx.ch1"));
    let common: Vec<(f64, f64)> = (0..2000).map(|k| (p16[8 * k], p10[5 * k])).collect();
    let worst = common
        .iter()
        .map(|(a, b)| (a - b).abs())
        .fold(0.0, f64::max);
    eprintln!("coherent channels: worst difference {worst:.2e} cycles");
    assert!(worst < 2e-4, "{worst}");
    // Not a straight line: the residual from the chord exceeds 0.01 cycles somewhere.
    let (first, last) = (common[0].0, common[common.len() - 1].0);
    let bend = common
        .iter()
        .enumerate()
        .map(|(k, (a, _))| (a - (first + (last - first) * k as f64 / 1999.0)).abs())
        .fold(0.0, f64::max);
    eprintln!("coherent channels: departure from a line {bend:.3} cycles");
    assert!(bend > 0.01, "{bend}");
}

/// A pulse through an oscillator clock map (scene level, both rates exact): its time of
/// arrival in samples is (T − offset)/(1 − y)·F_s, where T is the ideal arrival.
#[test]
fn pulse_arrival_index_follows_the_sampling_clock() {
    let fs = 16e6;
    let rate = SampleRate::from_hz(16_000_000).unwrap();
    let resp = ResponseSpec {
        passband_edge_uhz: 6_000_000_000_000,
        stopband_edge_uhz: 7_500_000_000_000,
        stopband_atten_mdb: 80_000,
        group_delay_ps: 1_000_000,
    };
    let rx = [6_378_137.0, 0.0, 0.0];
    let em = [6_378_137.0, 30_000.0, 0.0];
    let tau = common::eci_delay(rx, em);
    let target = StaticTarget {
        kind: TapKind::VirtualReceiver,
        center_uhz: 1_090_000_000_000_000,
        rate,
        response: resp,
        full_scale_volts: 1e-4,
        cull_threshold_lsb: iqsim_core::amplitude::LOSSLESS_CULL_LSB,
    };
    let emission_ps = 300_000_000;
    let scene = StaticScene {
        receiver: iqsim_geo::Ecef::new(rx[0], rx[1], rx[2]),
        emitters: vec![StaticEmitter {
            position: iqsim_geo::Ecef::new(em[0], em[1], em[2]),
            carrier_uhz: 1_090_000_000_000_000,
            power_w: 100.0,
            waveform: StaticWaveform::Pulses {
                emission: TruthTime::from_ps(emission_ps),
                pulses: vec![PulseSpec {
                    start_ps: 0,
                    rise_ps: 100_000,
                    fall_start_ps: 450_000,
                    fall_ps: 100_000,
                    amplitude: 1.0,
                }],
            },
        }],
    };
    let ideal_t = emission_ps as f64 * 1e-12 + tau + 1e-6 + 275e-9;
    for (offset_ps, ppm) in [(0_i64, 0.0), (37_000, 0.0), (0, 10.0), (37_000, -10.0)] {
        let osc = Oscillator::new(
            OscillatorParams {
                offset_ps,
                frequency_error_q64: frequency_q64_from_ppm(ppm).unwrap(),
                ..OscillatorParams::ideal(0)
            },
            2_000_000_000,
        )
        .unwrap();
        let clock = OscillatorClockMap::new(
            Arc::new(osc),
            ChannelTimebase::new(TruthTime::from_ps(0), rate),
        );
        let builder =
            StaticSceneBuilder::new(&scene, &target, &clock, BlockSpec::new(16_384).unwrap())
                .unwrap();
        let work = builder.build_block(0).unwrap();
        let mut acc = vec![0_i64; 2 * work.len as usize];
        CpuBackend::new(4).render(&work, &mut acc).unwrap();
        let chain = ChainConfig {
            rate,
            response: *builder.response(),
            input_scale: TargetScale::new(target.full_scale_volts).unwrap(),
            adc_full_scale_volts: 1e-3,
            output: OutputFormat::Cf32,
            front_end: Some(FrontEnd {
                gain_db: 20.0,
                noise_figure_db: 3.0,
            }),
            noise: None,
            lo: None,
            iq: None,
            decimation: None,
            agc: None,
            adc: Some(AdcConfig { bits: 16 }),
        };
        let mut state = ReceiverChannelState::new(chain).unwrap();
        let o = state.process(0, SampleIndex::new(0), &acc, &clock).unwrap();
        let Samples::Cf32(v) = o.samples else {
            panic!()
        };
        let (mut num, mut den) = (0.0, 0.0);
        for (k, c) in v.chunks(2).enumerate() {
            let e = f64::from(c[0]) * f64::from(c[0]) + f64::from(c[1]) * f64::from(c[1]);
            num += k as f64 * e;
            den += e;
        }
        let measured = num / den;
        let y = ppm * 1e-6;
        let expected = (ideal_t - offset_ps as f64 * 1e-12) / (1.0 - y) * fs;
        let err = measured - expected;
        eprintln!("pulse offset {offset_ps} ps, {ppm} ppm: error {err:.2e} samples");
        assert!(
            err.abs() < 2e-3,
            "offset {offset_ps} ps {ppm} ppm: {err} samples"
        );
        // The map itself: instant(n) = offset + θ_n − y·θ_n.
        let t = clock.instant(SampleIndex::new(16_000)).unwrap();
        let want = offset_ps as f64 + 1e9 * (1.0 - y);
        assert!((t.ps().as_ps() as f64 - want).abs() <= 1.0, "{t:?}");
    }
}

/// Review regression: an oscillator-coupled LO above 2³¹ Hz (2.4 GHz) builds and
/// moves the phase by −f_c·y·θ, as at 1090 MHz (it used to fail to build).
#[test]
fn a_coupled_lo_above_2_ghz_follows_the_oscillator() {
    let text = scenario(
        2401.0,
        &(receiver_at("rx_a", "", &[("ch0", "16 MS/s")], "2400 MHz")
            + &receiver_at(
                "rx_b",
                "clock = { offset = \"100 ns\", frequency_error_ppm = 1.0 }",
                &[("ch0", "16 MS/s")],
                "2400 MHz",
            )),
    );
    let (out, _) = run("cw24", &text);
    let (a, b) = (iq(&out, "rx_a.ch0"), iq(&out, "rx_b.ch0"));
    let (df, fc, offset, y, fs) = (1e6, 2400e6, 100e-9, 1e-6, 16e6);
    let mut worst: f64 = 0.0;
    for (n, p) in phase_difference(&a, &b).iter().enumerate() {
        let theta = n as f64 / fs;
        let expected = df * (offset - y * theta) - fc * y * theta;
        worst = worst.max(wrap(p - expected).abs());
    }
    eprintln!("2.4 GHz CW phase residual: {worst:.2e} cycles");
    // Total predicted drift 2.4 cycles.
    assert!(worst < 2e-4, "{worst}");
}

/// Review regression: behavior runs to the latest receiver horizon and records
/// arrivals at every receiver up to it, so each oscillator table covers the largest
/// offset of any receiver (it used to cover only its own).
#[test]
fn every_oscillator_covers_the_latest_receiver_horizon() {
    let text = scenario(
        1091.0,
        &(receiver(
            "rx_a",
            "clock = { frequency_error_ppm = -5.0, random_walk_per_sqrt_s = 1e-9 }",
            &[("ch0", "16 MS/s")],
        ) + &receiver(
            "rx_b",
            "clock = { offset = \"2 s\" }",
            &[("ch0", "16 MS/s")],
        )),
    );
    let dir = scratch("span");
    let file = dir.join("scenario.toml");
    fs::write(&file, text).unwrap();
    let resolved = iqsim_runtime::load_scenario(&file).unwrap().resolved;
    for rc in &resolved.receiver_clocks {
        assert!(
            rc.span_ps > 2_001_000_000_000,
            "{}: {}",
            rc.receiver,
            rc.span_ps
        );
        // rx_a's process is evaluated past rx_b's 2 s offset.
        let osc = rc.oscillator(resolved.seed).unwrap();
        osc.truth_at(2_002_000_000_000_i128 << 64).unwrap();
    }
}
