//! Independent receivers operating only on exported consumer IQ at 10 MS/s.
//! Replay also checks the canonical truth against a different worker count.
#![forbid(unsafe_code)]

use iqsim_runtime::{RunOptions, replay, run_offline};
use std::{collections::BTreeMap, fs, path::PathBuf};

type Iq = [f64; 2];
struct Scratch(PathBuf);
impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn render(text: &str) -> BTreeMap<String, Vec<Iq>> {
    let tmp = (0..)
        .find_map(|i| {
            let dir =
                std::env::temp_dir().join(format!("iqsim-waveforms-{}-{i}", std::process::id()));
            match fs::create_dir(&dir) {
                Ok(()) => Some(Scratch(dir)),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => None,
                Err(e) => panic!("{e}"),
            }
        })
        .unwrap();
    let file = tmp.0.join("test.toml");
    fs::write(&file, text).unwrap();
    let out = tmp.0.join("run");
    let m = run_offline(&file, &out, RunOptions::with_threads(2)).unwrap();
    let replayed = replay(&out.join("run/manifest.json"), RunOptions::with_threads(1)).unwrap();
    assert_eq!(replayed.outputs_matched as usize, m.outputs.len());
    m.outputs
        .iter()
        .map(|o| {
            let samples = fs::read(out.join(&o.path))
                .unwrap()
                .as_chunks::<8>()
                .0
                .iter()
                .map(|s| {
                    let f = |v: &[u8]| f64::from(f32::from_le_bytes(v.try_into().unwrap()));
                    [f(&s[..4]), f(&s[4..])]
                })
                .collect();
            (o.stream_id.clone(), samples)
        })
        .collect()
}

fn level([i, q]: Iq) -> f64 {
    libm::hypot(i, q)
}
fn envelope(iq: &[Iq]) -> Vec<f64> {
    let peak = iq.iter().copied().map(level).fold(0., f64::max);
    assert!(peak > 1e-6);
    iq.iter().copied().map(|s| level(s) / peak).collect()
}

fn mode_s(iq: &[Iq]) -> Vec<u128> {
    let a = envelope(iq);
    let mut frames = vec![];
    let mut k = 0;
    while k + 640 < a.len() {
        let high = |slot: usize| a[k + 2 + 5 * slot] > 0.45;
        if !(0..16).all(|s| high(s) == matches!(s, 0 | 2 | 7 | 9)) {
            k += 1;
            continue;
        }
        let bits = if high(16) { 112 } else { 56 };
        let mut word = 0u128;
        for i in 0..bits {
            assert_ne!(high(16 + 2 * i), high(17 + 2 * i));
            word = word * 2 + u128::from(high(16 + 2 * i));
        }
        // Independent polynomial long division on the received word.
        let mut residue = word;
        for i in (24..bits).rev() {
            if residue & (1 << i) != 0 {
                residue ^= 0x1fff409 << (i - 24);
            }
        }
        assert_eq!(residue, if bits == 112 { 0 } else { 0xabc123 });
        frames.push(word >> 24);
        k += 80 + bits * 10;
    }
    frames
}

#[test]
fn decode_downlinks_from_iq() {
    let text = include_str!("../../../examples/mode_s.toml");
    let f = mode_s(&render(text)["port"]);
    assert_eq!(f.len(), 5);
    let alt = |a: u128| {
        assert_ne!(a & 16, 0);
        assert_eq!(((a >> 5) * 16 + (a & 15)) * 25, 11000);
    };
    for (i, &w) in f[..4].iter().enumerate() {
        assert_eq!(w >> 56, 0x8dabc123);
        if i % 2 == 1 {
            assert_eq!((w >> 48) & 255, 0x99);
            assert_eq!((w >> 32) & 2047, 251); // 250 kt east
            assert_eq!((w >> 21) & 1023, 1);
            assert_eq!((w >> 10) & 511, 1);
        } else {
            assert_eq!((w >> 51) & 31, 11);
            alt((w >> 36) & 4095);
            assert_eq!((w >> 34) & 1, (i / 2) as u128);
        }
    }
    // Global CPR decode. Both latitudes are in the 37-zone band.
    let lat = |i: usize| ((f[i] >> 17) & 131071) as f64 / 131072.;
    let lon = |i: usize| (f[i] & 131071) as f64 / 131072.;
    let j = libm::round(59. * lat(0) - 60. * lat(2));
    let m = libm::round(36. * lon(0) - 37. * lon(2));
    assert!((6. * (j + lat(0)) - 51.1556).abs() < 0.00003);
    assert!((360. / 37. * (m + lon(0)) + 0.857).abs() < 0.00004);
    assert_eq!(f[4] >> 27, 4);
    assert_eq!(f[4] & 64, 0);
    alt((f[4] >> 7) << 6 & 0xfc0 | f[4] & 63);
    assert_eq!(
        mode_s(&render(&text.replace("-80 dBm", "-5 dBm"))["port"]),
        f[..4]
    );
}

fn measured_pulses(samples: &[Iq]) -> Vec<(usize, usize)> {
    let a = envelope(samples);
    let mut pulses = vec![];
    let mut start = 0;
    for (k, &v) in a.iter().enumerate() {
        if v >= 0.5 && (k == 0 || a[k - 1] < 0.5) {
            start = k;
        }
        if v < 0.5 && k > 0 && a[k - 1] >= 0.5 {
            pulses.push((start, k - start));
        }
    }
    pulses
}

#[test]
fn dme_pair_timing() {
    let x = include_str!("../../../examples/dme.toml");
    let y = x
        .replace("dme = \"X\"", "dme = \"Y\"")
        .replace("delay = \"50 us", "delay = \"56 us")
        .replace("962 MHz", "1088 MHz");
    let mut flight = vec![];
    for (text, up, down, delay) in [(x, 120, 120, 500), (&y, 360, 300, 560)] {
        let run = render(text);
        let tx = measured_pulses(&run["up"]);
        let rx = measured_pulses(&run["down"]);
        for (p, spacing) in [(&tx, up), (&rx, down)] {
            assert_eq!(p.len(), 2, "{p:?}");
            assert_eq!(p[1].0 - p[0].0, spacing);
            assert!(p.iter().all(|&(_, w)| w.abs_diff(35) <= 1));
        }
        flight.push(rx[0].0 - tx[0].0 - delay);
    }
    assert_eq!(flight[0], flight[1]);
    assert!((1..300).contains(&flight[0]));
}

#[test]
fn radar_compression_stagger_and_scan() {
    let iq = &render(include_str!("../../../examples/radar.toml"))["port"];
    let a = envelope(iq);
    let mut starts = vec![];
    let mut levels = vec![];
    let code = [1., 1., 1., 1., 1., -1., -1., 1., 1., -1., 1., -1., 1.];
    for (k, &v) in a.iter().enumerate() {
        if v < 0.3 || starts.last().is_some_and(|&s| k < s + 150) {
            continue;
        }
        starts.push(k);
        levels.push(a[k + 5]);
        let chips: Vec<_> = (0..13).map(|i| iq[k + 5 + i * 10]).collect();
        let correlation = |lag: usize| {
            let mut out = [0.; 2];
            for (chip, c) in chips[lag..].iter().zip(code) {
                out[0] += chip[0] * c;
                out[1] += chip[1] * c;
            }
            level(out)
        };
        let side = (1..13).map(correlation).fold(0., f64::max);
        assert!(correlation(0) / side > 11.);
    }
    assert_eq!(
        starts.windows(2).map(|p| p[1] - p[0]).collect::<Vec<_>>(),
        [4000, 3000, 5000, 4000, 3000, 5000]
    );
    // Boresight crosses the receiver at 1.2 ms.
    assert!(
        levels[3] > 1.25 * levels[0] && levels[3] > 1.25 * levels[6],
        "{levels:?}"
    );
}

// Inverse cosine transform of the square root of the raised-cosine
// *spectrum*, independent of the transmitter's time-domain formula.
fn receive_rrc() -> Vec<f64> {
    (-640..=640)
        .map(|k| {
            (0..320)
                .map(|i| {
                    let f = (i as f64 + 0.5) / 512.;
                    let weight = if f <= 0.375 {
                        1.
                    } else {
                        ((1. + libm::cos(std::f64::consts::PI * (f - 0.375) / 0.25)) / 2.).sqrt()
                    };
                    weight * libm::cos(std::f64::consts::TAU * f * f64::from(k) / 80.)
                })
                .sum::<f64>()
        })
        .collect()
}

fn symbol_error(iq: &[Iq], reference: &[Iq], h: &[f64]) -> f64 {
    // Training symbols estimate one complex scalar. Search a symbol of
    // timing uncertainty about the 10 us propagation delay.
    (60..140)
        .map(|delay| {
            let received: Vec<Iq> = (16..80)
                .map(|n| {
                    let k = delay + 80 * n - 640;
                    let mut out = [0.; 2];
                    for (s, &tap) in iq[k..].iter().zip(h) {
                        out[0] += s[0] * tap;
                        out[1] += s[1] * tap;
                    }
                    out
                })
                .collect();
            let mut cross = [0.; 2];
            let (mut xx, mut yy) = (0., 0.);
            for (&[i, q], &[a, b]) in received.iter().zip(reference.iter().cycle()) {
                cross[0] += i * a + q * b;
                cross[1] += q * a - i * b;
                xx += i * i + q * q;
                yy += a * a + b * b;
            }
            (1. - (cross[0] * cross[0] + cross[1] * cross[1]) / (xx * yy))
                .max(0.)
                .sqrt()
        })
        .fold(1., f64::min)
}

#[test]
fn demodulate_analog_and_matched_filter_symbols() {
    let r = render(include_str!("../../../examples/modulation.toml"));
    let am = &r["am_port"][1280..7680];
    let fm = &r["fm_port"][1280..=7680];
    let step = std::f64::consts::TAU / 640.;
    let mut dc = 0.;
    let mut side = [0.; 2];
    let mut deviation = [0.; 2];
    let peak = fm.iter().copied().map(level).fold(0., f64::max);
    for (k, &sample) in am.iter().enumerate() {
        let [i, q] = fm[k];
        let [j, p] = fm[k + 1];
        assert!((level([i, q]) / peak - 1.).abs() < 1e-5);
        let diff = libm::atan2(i * p - q * j, i * j + q * p) / step;
        let (s, c) = libm::sincos(k as f64 * step);
        dc += level(sample);
        side[0] += level(sample) * c;
        side[1] += level(sample) * s;
        deviation[0] += diff * c;
        deviation[1] += diff * s;
    }
    let depth = 2. * level(side) / dc;
    let beta = 2. * level(deviation) / am.len() as f64;
    assert!(
        (depth - 0.6).abs() < 1e-5 && (beta - 2.).abs() < 0.0001,
        "{depth} {beta}"
    );
    let h = receive_rrc();
    let qpsk = symbol_error(
        &r["psk_port"],
        &[
            [1., 0.],
            [0., 1.],
            [0., -1.],
            [-1., 0.],
            [0., 1.],
            [1., 0.],
            [-1., 0.],
            [0., -1.],
        ],
        &h,
    );
    let qam = symbol_error(
        &r["qam_port"],
        &[
            [-3., -3.],
            [-3., 3.],
            [1., -1.],
            [-1., 1.],
            [-3., 1.],
            [3., -3.],
            [-1., -1.],
            [3., 3.],
        ],
        &h,
    );
    eprintln!("AM depth {depth}, FM index {beta}, QPSK error {qpsk}, QAM error {qam}");
    assert!(qpsk < 0.018 && qam < 0.018);
}

fn schedule(text: &str, switches: &[(i64, bool)]) -> iqsim_behavior::TruthLog {
    use iqsim_behavior::{Command, CommandAction, EntityId};
    use iqsim_runtime::{Pipeline, RunPlan, resolve};
    let scenario = iqsim_scenario::parse(text).unwrap();
    let plan = RunPlan::new(resolve(&scenario, std::path::Path::new(".")).unwrap()).unwrap();
    let mut pipeline = Pipeline::new(&plan).unwrap();
    for &(us, on) in switches {
        let cmd = Command {
            target: EntityId(plan.resolved.emitters[0].entity_id),
            action: CommandAction::SetEnabled(on),
        };
        pipeline
            .admit(iqsim_core::TruthTime::from_ps(us * 1_000_000), cmd)
            .unwrap();
    }
    let cpu = iqsim_render::CpuBackend::new(1);
    while pipeline.step(&cpu).unwrap().is_some() {}
    pipeline.engine().truth().clone()
}

#[test]
fn disabled_radar_advances_the_pri_cycle() {
    let text = include_str!("../../../examples/radar.toml");
    let log = schedule(text, &[(421, false), (720, true)]);
    let times: Vec<_> = log
        .emissions
        .iter()
        .map(|e| e.time.as_ps() / 1_000_000)
        .collect();
    assert_eq!(times, [21, 721, 1221, 1621, 1921, 2421]);
}

#[test]
fn dme_reply_is_timed_from_reception_and_respects_sensitivity() {
    let text = include_str!("../../../examples/dme.toml");
    let log = schedule(text, &[]);
    assert_eq!(log.emissions.len(), 2);
    let reply = &log.emissions[1];
    assert_eq!(reply.cause.trigger, Some(log.emissions[0].id));
    assert_eq!(
        reply.time.as_ps() - log.receptions[0].link.arrival.as_ps(),
        50_000_000
    );
    let weak = schedule(&text.replace("-85 dBm", "-5 dBm"), &[]);
    assert_eq!(weak.receptions.len(), 1);
    assert_eq!(weak.emissions.len(), 1);
}
