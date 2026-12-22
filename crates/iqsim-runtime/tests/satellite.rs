//! Consumer-only PL acquisition and bent-pipe link checks.
#![forbid(unsafe_code)]
use iqsim_runtime::{
    RunOptions, RunPlan, replay, replay_bundle, resolve, run_offline, scene::StaticWaveform,
    write_bundle,
};
use std::{
    fs,
    path::{Path, PathBuf},
};

const SAT: &str = include_str!("../../../examples/satellite.toml");
const DVB: &str = include_str!("../../../examples/dvb_s2.toml");
const TLE: &str = include_str!("../../../examples/satellite/vanguard.tle");
struct Scratch(PathBuf);
impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn render(text: &str, name: &str) -> (Scratch, Vec<[f64; 2]>) {
    let dir = (0..)
        .find_map(|i| {
            let dir =
                std::env::temp_dir().join(format!("iqsim-sat-{name}-{}-{i}", std::process::id()));
            match fs::create_dir(&dir) {
                Ok(()) => Some(Scratch(dir)),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => None,
                Err(e) => panic!("{e}"),
            }
        })
        .unwrap();
    let f = dir.0.join("test.toml");
    fs::write(&f, text).unwrap();
    fs::create_dir(dir.0.join("satellite")).unwrap();
    fs::write(dir.0.join("satellite/vanguard.tle"), TLE).unwrap();
    let out = dir.0.join("out");
    let m = run_offline(&f, &out, RunOptions::with_threads(2)).unwrap();
    let bytes = fs::read(out.join(&m.outputs[0].path)).unwrap();
    let iq = bytes
        .as_chunks::<8>()
        .0
        .iter()
        .map(|pair| {
            let x = |s: &[u8]| f64::from(f32::from_le_bytes(s.try_into().unwrap()));
            [x(&pair[..4]), x(&pair[4..])]
        })
        .collect();
    (dir, iq)
}

// Slide an independent complex matched filter over raw cf32, allowing
// unknown propagation phase. Reference words are fixed for MODCOD 4,
// short frame TYPE 10 and 11 (ETSI EN 302 307-1 §5.5.2).
fn acquire(iq: &[[f64; 2]], pilots: bool) -> Vec<usize> {
    let pls = if pilots {
        0xdbc8_299c_f917_87af_u128
    } else {
        0x8e9d_7cc9_ac42_d2fa
    };
    let word = (0x18d2e82_u128 << 64) | pls;
    let mut found = Vec::new();
    for (start, w) in iq.windows(357).enumerate() {
        let (mut re, mut im, mut power) = (0., 0., 0.);
        for (k, &[i, q]) in w.iter().step_by(4).enumerate() {
            let sign = if word & (1 << (89 - k)) == 0 { 1. } else { -1. };
            let (a, b) = if k % 2 == 0 { (i, q) } else { (q, -i) };
            re += sign * a;
            im += sign * b;
            power += i * i + q * q;
        }
        if re * re + im * im > 0.97 * 0.97 * 90. * power {
            found.push(start);
        }
    }
    found
}

#[test]
fn detect_pl_headers_from_exported_iq() {
    for (pilots, period) in [(true, 8370), (false, 8190)] {
        let text = DVB.replace("pilots = true", &format!("pilots = {pilots}"));
        let (dir, iq) = render(&text, "dvb");
        let found = acquire(&iq, pilots);
        assert_eq!(found.len(), 3, "{found:?}");
        assert_eq!(found[1] - found[0], period * 4);
        assert_eq!(found[2] - found[1], period * 4);
        assert!(acquire(&iq, !pilots).is_empty());
        if pilots {
            replay(
                &dir.0.join("out/run/manifest.json"),
                RunOptions::with_threads(1),
            )
            .unwrap();
        }
    }
}

fn tone(iq: &[[f64; 2]], hz: f64) -> f64 {
    let (mut re, mut im) = (0., 0.);
    for (n, &[i, q]) in iq.iter().enumerate() {
        let (s, c) = libm::sincos(-std::f64::consts::TAU * hz * n as f64 / 1e6);
        re += i * c - q * s;
        im += q * c + i * s;
    }
    libm::hypot(re, im) / iq.len() as f64
}

#[test]
fn translated_tones_intermodulation_and_verified_orbit() {
    let (dir, iq) = render(SAT, "relay");
    // About 780 km of downlink before the epoch-onset relay is audible.
    assert!(iq[..2450].iter().all(|s| *s == [0., 0.]));
    let signal = &iq[5000..];
    // Both legs recede, about -5.5 kHz combined. IM3 appears below
    // the two inputs, though there is no emitter on this frequency.
    assert!(tone(signal, -5500.) > 0.3);
    assert!(tone(signal, 14500.) > 0.1);
    assert!(tone(signal, -25500.) > 0.05);
    assert!(tone(signal, 100000.) < 0.002);
    let report = iqsim_runtime::dry_run(&dir.0.join("test.toml"), Default::default()).unwrap();
    assert!(report.out_of_band.is_empty());
    let m = dir.0.join("out/run/manifest.json");
    let bundle = dir.0.join("bundle");
    write_bundle(&m, &bundle).unwrap();
    fs::write(
        dir.0.join("satellite/vanguard.tle"),
        format!("changed name\n{TLE}"),
    )
    .unwrap();
    assert!(replay(&m, RunOptions::with_threads(1)).is_err());
    replay_bundle(&bundle, RunOptions::with_threads(1)).unwrap();
}

fn plan(text: &str) -> RunPlan {
    let parsed = iqsim_scenario::parse(text).unwrap();
    let base = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
    RunPlan::new(resolve(&parsed, &base).unwrap()).unwrap()
}

fn read(plan: &RunPlan, first: u64, count: usize) -> Vec<[f64; 2]> {
    let StaticWaveform::Continuous(s) = &plan.emitters[0].waveform else {
        panic!()
    };
    let mut out = vec![[0.; 2]; count];
    s.source.0.lock().unwrap().fill(first, &mut out).unwrap();
    out
}

#[test]
fn relay_chunks_are_pure_and_include_filtered_noise() {
    let a = plan(SAT);
    let first = read(&a, 997, 21);
    read(&a, 2000, 9000);
    assert_eq!(first, read(&a, 997, 21));
    let b = plan(&SAT.replace("seed = 27", "seed = 28"));
    assert_ne!(first, read(&b, 997, 21));
    let quiet = SAT
        .replace("noise_figure = \"2 dB\"", "")
        .replace("1500.020 MHz", "1500.300 MHz");
    let filtered = read(&plan(&quiet), 0, 1000);
    let single = read(&plan(&quiet.replace(", \"interferer\"", "")), 0, 1000);
    assert_eq!(filtered, single);
    assert_eq!(
        single,
        read(
            &plan(&quiet.replace(
                "tle = \"satellite/vanguard.tle\"",
                "omm = \"satellite/vanguard.json\""
            )),
            0,
            1000
        )
    );
}

#[test]
fn relay_graph_and_waveform_validation() {
    for text in [
        SAT.replace("\"uplink\", \"interferer\"", "\"downlink\""),
        SAT.replace("\"uplink\", \"interferer\"", "\"uplink\", \"uplink\""),
        SAT.replace("\"uplink\", \"interferer\"", "\"missing\""),
        SAT.replace("100 kHz", "200 kHz"),
        SAT.replace("tle =", "omm = \"other.json\", tle ="),
        DVB.replace("frames = 2", "frames = 0"),
        DVB.replace("rolloff = 0.25", "rolloff = 0.3"),
    ] {
        let s = iqsim_scenario::parse(&text).unwrap();
        assert!(!iqsim_scenario::validate(&s).is_empty(), "{text}");
    }
}

#[test]
fn reverse_order_two_hop_relay_and_feedback() {
    // The first emitter in file order is last in signal-flow order.
    let text = SAT.replacen(
        "[[emitters]]",
        r#"[[emitters]]
name = "return_path"
platform = "ground"
frequency = "1100 MHz"
power = "20 dBm"
behavior = "always_on"
waveform = "relay"
[emitters.relay]
inputs = ["downlink"]
center_frequency = "1200 MHz"
sample_rate = "1 MS/s"
bandwidth = "100 kHz"
saturation_input = "-100 dBm"

[[emitters]]"#,
        1,
    );
    let p = plan(&text);
    assert_eq!(p.resolved.relay_order, [1, 0]);
    assert!(p.resolved.relay_lead_ps > 2_000_000_000);
    let start = read(&p, 0, 4000);
    assert!(start[..2450].iter().all(|s| *s == [0., 0.]));
    assert!(start[3000..].iter().all(|&[i, q]| libm::hypot(i, q) > 0.01));
    let feedback = text.replace("[\"uplink\", \"interferer\"]", "[\"return_path\"]");
    assert!(
        iqsim_scenario::parse(&feedback)
            .unwrap()
            .relay_order()
            .unwrap_err()
            .1
            .contains("cycle")
    );
}

#[test]
fn recover_header_through_moving_relay() {
    let text=SAT.replace("inputs = [\"uplink\", \"interferer\"]","inputs = [\"uplink\"]")
        .replacen("waveform = \"cw\"",r#"waveform = "dvb_s2"
dvb_s2 = { symbol_rate = "50 kS/s", samples_per_symbol = 4, rolloff = 0.25, pilots = true, frames = 1 }"#,1)
        .replace("11 ms","8 ms");
    let (_, iq) = render(&text, "joint");
    // Search around the combined Doppler of the two receding links.
    // The occupied bandwidth fits inside 200 kS/s. Keep four points per symbol.
    let mut hits = Vec::new();
    for hz in (-6000..=-5000).step_by(50) {
        let baseband: Vec<_> = iq
            .iter()
            .step_by(5)
            .enumerate()
            .map(|(n, &[i, q])| {
                let (s, c) =
                    libm::sincos(-std::f64::consts::TAU * f64::from(hz) * n as f64 / 200000.);
                [i * c - q * s, i * s + q * c]
            })
            .collect();
        hits.extend(acquire(&baseband, true));
    }
    // Two approximately 783 km legs give 5.22 ms, versus 31 µs direct.
    assert!(!hits.is_empty());
    assert!(hits.iter().all(|k| (1042..=1046).contains(k)), "{hits:?}");
}
