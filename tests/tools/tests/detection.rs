//! Pulse timing and noise statistics across sampling rates and phases.
mod common;
use common::Signal;
use iqsim_testtools::pulses::{DetectorConfig, detect, estimate_noise};

const RATES: [f64; 2] = [10e6, 8e6];
const A: f64 = 0.5;

fn train(rate: f64, width: f64, sigma: f64) -> (Signal, Vec<f64>) {
    let mut signal = Signal::new(rate, 240_000);
    let mut times = Vec::new();
    for i in 0..1000 {
        let t = (120.0 + 240.0 * i as f64 + i as f64 / 1000.0) / rate;
        signal.pulse(t, width, A);
        times.push(t);
    }
    if sigma > 0.0 {
        signal.noise(sigma);
    }
    (signal, times)
}

#[test]
fn timing_sweep() {
    for rate in RATES {
        for width in [0.45e-6, 0.8e-6] {
            for sigma in [0.0, A / 100.0, A / 10.0] {
                let (signal, times) = train(rate, width, sigma);
                let pulses = detect(&signal.iq, rate, &DetectorConfig::default());
                assert_eq!(pulses.len(), times.len());
                let mut lead = Vec::new();
                let mut within_high_snr_target = 0;
                let mut trail = 0.0_f64;
                let mut duration = 0.0_f64;
                for (&t, p) in times.iter().zip(&pulses) {
                    let l = (p.lead_s - t).abs() * 1e9;
                    let r = (p.trail_s - t - width).abs() * 1e9;
                    let w = (p.width_s() - width).abs() * 1e9;
                    lead.push(l);
                    trail = trail.max(r);
                    duration = duration.max(w);
                    if l <= 5.0 && r <= 5.0 && w <= 10.0 {
                        within_high_snr_target += 1;
                    }
                    assert_eq!(p.snr_db.is_infinite(), sigma == 0.0);
                }
                lead.sort_by(f64::total_cmp);
                let within = lead.partition_point(|&e| e <= 15.0);
                eprintln!(
                    "rate {rate}, width {width}, sigma {sigma}, n={} worst ns {:.2}/{trail:.2}/{duration:.2}, lead within 15ns {within}, p99 {:.2}",
                    pulses.len(),
                    lead[999],
                    lead[989]
                );
                // The cubic crossing interpolation leaves a small phase-dependent
                // bias at infinite SNR (mostly from the plateau amplitude estimate).
                // Bound the measured error over the entire phase sweep.
                if sigma == A / 10.0 {
                    assert!(lead[989] <= 36.0);
                    assert!(within >= 700);
                } else {
                    eprintln!(
                        "{within_high_snr_target}/1000 within 5 ns on both edges and 10 ns on width"
                    );
                    let fast = rate == 10e6;
                    let (edge_limit, width_limit) = match (sigma == 0.0, fast) {
                        (true, true) => (5.0, 9.0),
                        (true, false) => (7.5, 14.0),
                        (false, true) => (8.0, 13.0),
                        (false, false) => (11.0, 17.0),
                    };
                    assert!(lead[999] <= edge_limit && trail <= edge_limit);
                    assert!(duration <= width_limit);
                }
            }
        }
    }
}

#[test]
fn quantization() {
    for rate in RATES {
        for width in [0.45e-6, 0.8e-6] {
            let (mut signal, _) = train(rate, width, A / 1000.0_f64.sqrt());
            let float = detect(&signal.iq, rate, &DetectorConfig::default());
            for x in signal.iq.iter_mut().flatten() {
                *x = (*x * 32768.0).round() / 32768.0;
            }
            let quantized = detect(&signal.iq, rate, &DetectorConfig::default());
            assert_eq!(float.len(), 1000);
            assert_eq!(float.len(), quantized.len());
            let mut changes = Vec::new();
            for (a, b) in float.iter().zip(&quantized) {
                let diff = (a.lead_s - b.lead_s)
                    .abs()
                    .max((a.trail_s - b.trail_s).abs())
                    .max((a.width_s() - b.width_s()).abs());
                if diff > 1e-9 {
                    changes.push(diff * 1e9);
                }
            }
            eprintln!("quantized {rate} {width} > 1ns {changes:?}");
            // Rounding can move a plateau sample across 90% of peak.
            // Only that discontinuity should produce a shift over 1 ns.
            assert!(changes.len() <= 1 && changes.iter().all(|&d| d < 3.0));
        }
    }
}

#[test]
fn noise_only() {
    let mut signal = Signal::new(10e6, 1_000_000);
    signal.noise(A / 10.0);
    for rate in RATES {
        assert!(detect(&signal.iq, rate, &DetectorConfig::default()).is_empty());
    }
}

#[test]
fn median_noise() {
    let mut signal = Signal::new(10e6, 100_000);
    signal.noise(A / 10.0);
    let clean = estimate_noise(&signal.iq).sigma;
    for x in signal.iq.iter_mut().step_by(20) {
        x[0] += A;
    }
    let occupied = estimate_noise(&signal.iq).sigma;
    let sigma = A / 10.0;
    eprintln!(
        "clean {clean}, occupied {occupied}, relative error {}",
        occupied / sigma - 1.0
    );
    assert!((clean / sigma - 1.0).abs() < 0.03);
    // With 5% strong signals the mixed median is at quantile 0.5/0.95
    // of the noise distribution. This biases RMS upward by about 3.8%.
    let bias = (-libm::log(1.0 - 0.5 / 0.95) / std::f64::consts::LN_2).sqrt();
    assert!((occupied / sigma - bias).abs() < 0.01);
    assert!((occupied / sigma - 1.0).abs() < 0.04);
}

#[test]
fn separate_and_touching() {
    for rate in RATES {
        for (delay, ratio, overlap) in [
            (1.45e-6, 1.0, false),
            (0.45e-6, 1.0 / 10.0_f64.sqrt(), true),
        ] {
            let mut signal = Signal::new(rate, 1024);
            signal.pulse(4e-6, 0.45e-6, A);
            signal.pulse(4e-6 + delay, 0.45e-6, A * ratio);
            let pulses = detect(&signal.iq, rate, &DetectorConfig::default());
            assert_eq!(pulses.len(), 2);
            assert!((pulses[0].amplitude - A).abs() < 0.03);
            assert!((pulses[1].amplitude - A * ratio).abs() < 0.03);
            assert!((pulses[1].lead_s - pulses[0].lead_s - delay).abs() < 0.1e-6);
            assert!(pulses.iter().all(|p| p.overlapped == overlap));
        }
    }
}

#[test]
fn threshold_and_search_limits() {
    let mut cfg = DetectorConfig {
        min_amplitude: 0.8,
        ..Default::default()
    };
    let samples = [0., 0., 0., 0., 0., 0.6, 1., 1., 0.6, 0., 0., 0., 0., 0.].map(|x| [x, 0.0]);
    let detected = detect(&samples, 10e6, &cfg);
    assert_eq!(detected.len(), 1);
    // The crossings are interpolated by the cubic through the neighbouring samples:
    // inside the bracketing samples and symmetric for symmetric data.
    let (lead, trail) = (detected[0].lead_s * 10e6, detected[0].trail_s * 10e6);
    assert!(lead > 4.0 && lead < 5.0, "{lead}");
    assert!((lead + trail - 13.0).abs() < 1e-9, "{lead} {trail}");
    cfg.max_edge_search_s = 0.1e-6;
    assert!(detect(&samples, 10e6, &cfg).is_empty());
    for data in [
        [1., 1., 0., 0., 0., 0.],
        [0., 0., 0., 0., 1., 1.],
        [0., 0., 1., 0., 0., 0.],
    ] {
        assert!(detect(&data.map(|x| [x, 0.]), 10e6, &cfg).is_empty());
    }
    assert!(detect(&[], 10e6, &cfg).is_empty());
}

#[test]
fn ringing_is_dropped_and_separated_pulses_on_a_pedestal_are_not_overlapped() {
    // Without noise the threshold is the absolute floor. A shoulder 30 dB below a
    // pulse, touching it, is ringing: one pulse, not overlapped.
    let mut signal = Signal::new(10e6, 1024);
    signal.pulse(4e-6, 0.45e-6, A);
    signal.pulse(4.45e-6, 0.3e-6, A / 31.6);
    let pulses = detect(&signal.iq, 10e6, &DetectorConfig::default());
    assert_eq!(pulses.len(), 1, "{pulses:?}");
    assert!(!pulses[0].overlapped);
    // Two pulses 1.45 µs apart joined into one threshold run by a pedestal 50 dB down:
    // two pulses, neither overlapped (the magnitude between them falls far below half).
    let mut signal = Signal::new(10e6, 1024);
    signal.pulse(3e-6, 4e-6, A / 316.0);
    signal.pulse(4e-6, 0.45e-6, A);
    signal.pulse(5.45e-6, 0.45e-6, A);
    let pulses = detect(&signal.iq, 10e6, &DetectorConfig::default());
    assert_eq!(pulses.len(), 2, "{pulses:?}");
    assert!(pulses.iter().all(|p| !p.overlapped));
    assert!((pulses[1].lead_s - pulses[0].lead_s - 1.45e-6).abs() < 10e-9);
}

#[test]
fn overlap_of_one_pair_does_not_spread_to_the_next() {
    // A and B touch (B's leading crossing is hidden by A); C is 1.45 µs after B with a
    // deep valley. All three sit on one pedestal, so they form one threshold run.
    let mut signal = Signal::new(10e6, 1024);
    signal.pulse(3e-6, 6e-6, A / 316.0);
    signal.pulse(4e-6, 0.45e-6, A);
    signal.pulse(4.45e-6, 0.45e-6, A / 3.16);
    signal.pulse(6.35e-6, 0.45e-6, A / 3.16);
    let pulses = detect(&signal.iq, 10e6, &DetectorConfig::default());
    assert_eq!(pulses.len(), 3, "{pulses:?}");
    assert!(pulses[0].overlapped && pulses[1].overlapped, "{pulses:?}");
    assert!(!pulses[2].overlapped, "{pulses:?}");
}
