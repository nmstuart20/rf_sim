//! SSR interrogator and Mode A/C transponder through the runtime (prompt 12):
//! `examples/mode_ac.toml` with real rotating sum/control patterns. Determinism and
//! replay; replies only in the main beam (sidelobe interrogations are suppressed by
//! P2); reply codes and Mode C altitude; per-unit carrier offsets; and the rendered IQ
//! itself: every pulse's half-amplitude leading edge and width in the receiver output
//! where the standard timing and the truth put it (pulses ≥ 30 dB above the noise,
//! within 20 ns and 30 ns: 0.2 and 0.3 samples at 10 MS/s, well inside the standard's
//! ±0.1 µs position tolerance).

#![forbid(unsafe_code)]

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};

use iqsim_behavior::EmittedPulse;
use iqsim_behavior::mode_ac::decode_reply;
use iqsim_core::TapResponse;
use iqsim_geo::GillhamCode;
use iqsim_runtime::{RunOptions, RunPlan, load_scenario, replay, run_offline};
use iqsim_testkit::assert_golden;
use serde_json::Value;

fn workspace_file(relative: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(relative)
}

fn scratch(tag: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let dir = std::env::temp_dir().join(format!(
        "iqsim-mode-ac-{}-{tag}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn example() -> PathBuf {
    workspace_file("examples/mode_ac.toml")
}

fn pulses(e: &Value) -> Vec<EmittedPulse> {
    e["pulses"]
        .as_array()
        .unwrap()
        .iter()
        .map(|p| EmittedPulse {
            start_ps: p["start_ps"].as_i64().unwrap(),
            rise_ps: p["rise_ps"].as_i64().unwrap(),
            fall_start_ps: p["fall_start_ps"].as_i64().unwrap(),
            fall_ps: p["fall_ps"].as_i64().unwrap(),
            amplitude: p["amplitude"].as_f64().unwrap() as f32,
        })
        .collect()
}

/// Runs the example once (shared by the tests that only read its output).
fn run_example(tag: &str, threads: usize) -> (PathBuf, iqsim_contracts::RunManifest) {
    let out = scratch(tag);
    let m = run_offline(&example(), &out, RunOptions::with_threads(threads)).unwrap();
    (out, m)
}

#[test]
fn mode_ac_example_is_deterministic_and_replays() {
    let (out, m1) = run_example("a", 1);
    let (_, m2) = run_example("b", 6);
    assert_eq!(m1.truth.sha256, m2.truth.sha256);
    assert_eq!(m1.outputs, m2.outputs);
    assert_eq!(m1.deterministic_sha256(), m2.deterministic_sha256());
    assert_golden(
        "runtime/mode_ac_truth",
        &fs::read(out.join("run/truth.json")).unwrap(),
    );
    for o in &m1.outputs {
        assert_golden(
            &format!("runtime/mode_ac_{}", o.stream_id.replace('.', "_")),
            &fs::read(out.join(&o.path)).unwrap(),
        );
    }
    replay(&out.join("run/manifest.json"), RunOptions::with_threads(3)).unwrap();
}

/// Azimuth of (lat, lon) from (lat0, lon0), degrees clockwise from north (local flat
/// approximation, ample at 25 km for a 0.1° check).
fn azimuth_deg(lat0: f64, lon0: f64, lat: f64, lon: f64) -> f64 {
    let north = lat - lat0;
    let east = (lon - lon0) * libm::cos(lat0.to_radians());
    libm::atan2(east, north).to_degrees()
}

#[test]
fn transponders_reply_in_the_main_beam_and_are_suppressed_in_the_sidelobes() {
    let (out, _) = run_example("beam", 2);
    let truth: Value =
        serde_json::from_slice(&fs::read(out.join("run/truth.json")).unwrap()).unwrap();
    let b = &truth["behavior"];
    let emissions = b["emissions"].as_array().unwrap();
    let receptions = b["receptions"].as_array().unwrap();
    let by_id = |id: &Value| emissions.iter().find(|e| &e["id"] == id).unwrap();
    let mtl = 1e-3 * libm::pow(10.0, -7.4);
    for (who, lat, lon, squawk, alt_ft, spi) in [
        ("ac1_xpdr", 51.1556, -0.857, 0o4321, 10_000, true),
        ("ac2_xpdr", 51.1886, -0.8054, 0o7000, 18_000, false),
    ] {
        let target_az = azimuth_deg(51.0, -1.0, lat, lon);
        let replies: Vec<&Value> = emissions.iter().filter(|e| e["emitter"] == who).collect();
        assert!(replies.len() >= 10, "{who}: {}", replies.len());
        let answered: Vec<&Value> = replies.iter().map(|r| &r["cause"]["trigger"]).collect();
        let mut sidelobe_suppressed = 0;
        for rec in receptions.iter().filter(|r| r["listener"] == who) {
            let e = by_id(&rec["emission"]);
            if e.get("channel").is_some() {
                continue; // P2: paired below.
            }
            // The beam's azimuth when this interrogation left (scan from 27° at
            // 75°/s, clockwise).
            let t = e["time_ps"].as_f64().unwrap() * 1e-12;
            let beam = 27.0 + 360.0 * t / 4.8;
            let off = (beam - target_az).abs();
            let p1 = rec["received_power_w"].as_f64().unwrap();
            // The control emission made with it, and what it delivered.
            let control = emissions
                .iter()
                .find(|c| {
                    c["time_ps"] == e["time_ps"]
                        && c["emitter"] == "ssr"
                        && c.get("channel").is_some()
                })
                .unwrap();
            let p2 = receptions
                .iter()
                .find(|r| r["listener"] == who && r["emission"] == control["id"])
                .unwrap()["received_power_w"]
                .as_f64()
                .unwrap();
            let margin = 10.0 * libm::log10(p1 / p2);
            let replied = answered.contains(&&e["id"]);
            if replied {
                // Main beam only: within 2° of the aircraft, with P1 ≥ P2.
                assert!(off < 2.0, "{who}: a reply {off:.2}° off the beam");
                assert!(margin > 0.0, "{who}: replied with P2 ≥ P1");
            }
            if margin >= 9.0 && p1 >= mtl {
                assert!(
                    replied,
                    "{who}: {margin:.1} dB margin at {off:.2}° but no reply"
                );
            }
            if margin <= 0.0 && p1 >= mtl {
                // Heard through a sidelobe, above MTL, and suppressed.
                assert!(!replied);
                assert!(off > 1.5, "{who}: P2 ≥ P1 only {off:.2}° off");
                sidelobe_suppressed += 1;
            }
        }
        assert!(sidelobe_suppressed >= 20, "{who}: {sidelobe_suppressed}");
        // Codes: Mode A carries the squawk (and SPI for ac1, whose ident is active),
        // Mode C the Gillham code of the flight level.
        let gillham = GillhamCode::encode_pressure_altitude_ft(f64::from(alt_ft)).unwrap();
        for r in &replies {
            let (bits, has_spi) = decode_reply(&pulses(r)).expect("a valid reply");
            let interrogation = by_id(&r["cause"]["trigger"]);
            let p = pulses(interrogation);
            let spacing = (2 * p[1].start_ps + p[1].rise_ps - 2 * p[0].start_ps - p[0].rise_ps) / 2;
            if spacing == 8_000_000 {
                assert_eq!(bits.squawk(), squawk, "{who}");
                assert_eq!(has_spi, spi, "{who}");
            } else {
                assert_eq!(spacing, 21_000_000);
                assert!(!has_spi);
                let g = gillham.bits();
                let expect = iqsim_waveform::mode_ac::ReplyBits {
                    a1: g.a1,
                    a2: g.a2,
                    a4: g.a4,
                    b1: g.b1,
                    b2: g.b2,
                    b4: g.b4,
                    c1: g.c1,
                    c2: g.c2,
                    c4: g.c4,
                    d1: g.d1,
                    d2: g.d2,
                    d4: g.d4,
                };
                assert_eq!(bits, expect, "{who}");
            }
        }
    }
}

#[test]
fn carrier_offsets_are_per_unit_seeded_and_within_the_spread() {
    let resolved = load_scenario(&example()).unwrap().resolved;
    let offsets: Vec<i64> = resolved
        .emitters
        .iter()
        .filter_map(|e| e.mode_ac_transponder.as_ref().map(|x| (e, x)))
        .map(|(e, x)| {
            assert_eq!(e.carrier_uhz, x.nominal_carrier_uhz + x.carrier_offset_uhz);
            assert!(x.carrier_offset_uhz.abs() <= 1_000_000_000_000);
            x.carrier_offset_uhz
        })
        .collect();
    assert_eq!(offsets.len(), 2);
    assert_ne!(offsets[0], offsets[1]);
    assert_eq!(
        offsets,
        load_scenario(&example())
            .unwrap()
            .resolved
            .emitters
            .iter()
            .filter_map(|e| e.mode_ac_transponder.as_ref().map(|x| x.carrier_offset_uhz))
            .collect::<Vec<_>>()
    );
    // Another seed draws other offsets.
    let dir = scratch("seed");
    let text = fs::read_to_string(example())
        .unwrap()
        .replace("seed = 12", "seed = 13");
    let file = dir.join("mode_ac.toml");
    fs::write(&file, text).unwrap();
    let other: Vec<i64> = load_scenario(&file)
        .unwrap()
        .resolved
        .emitters
        .iter()
        .filter_map(|e| e.mode_ac_transponder.as_ref().map(|x| x.carrier_offset_uhz))
        .collect();
    assert_ne!(offsets, other);
}

/// `interrogators` omitted means every SSR in the scenario; an explicit empty list
/// means none (and that transponder never replies).
#[test]
fn an_empty_interrogator_list_means_none() {
    let listens = |r: &iqsim_runtime::ResolvedScenario| -> Vec<Vec<String>> {
        r.emitters
            .iter()
            .filter_map(|e| e.mode_ac_transponder.as_ref())
            .map(|x| x.interrogators.clone())
            .collect()
    };
    let default = load_scenario(&example()).unwrap().resolved;
    assert_eq!(listens(&default), vec![vec!["ssr".to_owned()]; 2]);
    let dir = scratch("none");
    let text = fs::read_to_string(example())
        .unwrap()
        .replace("squawk = \"7000\"", "squawk = \"7000\"\ninterrogators = []");
    let file = dir.join("mode_ac.toml");
    fs::write(&file, text).unwrap();
    let resolved = load_scenario(&file).unwrap().resolved;
    assert_eq!(listens(&resolved), vec![vec!["ssr".to_owned()], Vec::new()]);
}

/// |x| of a ci16 recording.
fn magnitudes(bytes: &[u8]) -> Vec<f64> {
    bytes
        .as_chunks::<4>()
        .0
        .iter()
        .map(|c| {
            let i = f64::from(i16::from_le_bytes([c[0], c[1]]));
            let q = f64::from(i16::from_le_bytes([c[2], c[3]]));
            libm::sqrt(i * i + q * q)
        })
        .collect()
}

/// The half-amplitude leading and trailing edges of the pulse expected around
/// `[lead, lead + width]` (s), by linear interpolation of |x| at rate `fs`: the
/// threshold is half the mean level over the pulse's middle. `None` when that level
/// is below `floor` (a pulse too weak to time to a few ns).
fn measure(m: &[f64], fs: f64, lead: f64, width: f64, floor: f64) -> Option<(f64, f64)> {
    let at = |t: f64| (t * fs) as usize;
    let mid = &m[at(lead + 0.3 * width)..=at(lead + 0.7 * width)];
    let level = mid.iter().sum::<f64>() / mid.len() as f64;
    if level < floor {
        return None;
    }
    let half = 0.5 * level;
    let cross = |from: usize, to: usize, rising: bool| -> f64 {
        for k in from..to {
            let (a, b) = (m[k], m[k + 1]);
            if (rising && a < half && b >= half) || (!rising && a >= half && b < half) {
                return (k as f64 + (half - a) / (b - a)) / fs;
            }
        }
        panic!(
            "no {} crossing near {lead}",
            if rising { "rising" } else { "falling" }
        );
    };
    let w = (0.2e-6 * fs) as usize;
    Some((
        cross(at(lead) - w, at(lead) + w, true),
        cross(at(lead + width) - w, at(lead + width) + w, false),
    ))
}

#[test]
fn rendered_pulses_sit_at_the_standard_positions_and_widths() {
    let (out, m) = run_example("iq", 4);
    let truth: Value =
        serde_json::from_slice(&fs::read(out.join("run/truth.json")).unwrap()).unwrap();
    let b = &truth["behavior"];
    let emissions = b["emissions"].as_array().unwrap();
    let plan = RunPlan::new(load_scenario(&example()).unwrap().resolved).unwrap();
    let mut checked = [0usize; 2];
    let mut weak = [0usize; 2];
    for (si, stream) in ["rx.uplink", "rx.downlink"].into_iter().enumerate() {
        let s = plan
            .streams
            .iter()
            .find(|s| s.resolved.id == stream)
            .unwrap();
        let t = &s.target;
        let tau_g = TapResponse::new(t.kind, t.response, t.rate, t.center_uhz)
            .unwrap()
            .group_delay_s();
        let fs = t.rate.num() as f64 / t.rate.den() as f64;
        let o = m.outputs.iter().find(|o| o.stream_id == stream).unwrap();
        let mag = magnitudes(&fs::read(out.join(&o.path)).unwrap());
        // Pulses at least 30 dB above the noise (median |x|) are timed.
        let mut sorted = mag.clone();
        sorted.sort_by(f64::total_cmp);
        let floor = 31.6 * sorted[sorted.len() / 2];
        let arrivals: Vec<(&Value, f64)> = b["arrivals"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|a| a["stream"] == stream)
            .map(|a| {
                let e = emissions.iter().find(|e| e["id"] == a["emission"]).unwrap();
                (e, a["first_pulse_arrival_ps"].as_f64().unwrap() * 1e-12)
            })
            .collect();
        for &(e, arrival) in &arrivals {
            let uplink = e["emitter"] == "ssr";
            if uplink != (si == 0) {
                continue;
            }
            // Replies from the two aircraft can overlap at the receiver (garbling):
            // check only replies with no other reply within 30 µs.
            let end = arrival + 30e-6;
            if !uplink
                && arrivals.iter().any(|&(o, a)| {
                    o["id"] != e["id"] && o["emitter"] != "ssr" && (a - arrival).abs() < 30e-6
                })
            {
                continue;
            }
            if end + tau_g + 1e-6 > mag.len() as f64 / fs {
                continue;
            }
            let width = if uplink { 0.8e-6 } else { 0.45e-6 };
            let ps = pulses(e);
            let first = ps[0].start_ps;
            for p in ps {
                // Truth: the arrival record is the first pulse's rise start; each
                // half-amplitude leading edge follows at its own offset, plus the
                // channel's group delay.
                let offset = (p.start_ps - first) as f64 + 0.5 * p.rise_ps as f64;
                let lead = arrival + offset * 1e-12 + tau_g;
                let Some((up, down)) = measure(&mag, fs, lead, width, floor) else {
                    weak[si] += 1;
                    continue;
                };
                assert!(
                    (up - lead).abs() < 20e-9,
                    "{stream} emission {}: leading edge {:.1} ns off",
                    e["id"],
                    (up - lead) * 1e9
                );
                assert!(
                    (down - up - width).abs() < 30e-9,
                    "{stream} emission {}: width {:.1} ns",
                    e["id"],
                    (down - up) * 1e9
                );
                checked[si] += 1;
            }
        }
    }
    // Measured on the example (seed 12): 138 interrogation and 201 reply pulses
    // timed, lead σ ≈ 4 ns, |lead| ≤ 15 ns, |width error| ≤ 20 ns. The rest are
    // sum-pattern rear-lobe P1/P3 too weak to time, or garbled replies.
    assert!(checked[0] >= 120, "{checked:?} timed, {weak:?} weak");
    assert!(checked[1] >= 180, "{checked:?} timed, {weak:?} weak");
}

/// The truth tables and consumer knowledge are regenerated on replay and compared with
/// the manifest's export records (prompt 13): an altered record is refused.
#[test]
fn replay_rejects_an_altered_export_record() {
    let (out, m) = run_example("exports", 2);
    assert_eq!(m.exports.len(), 9);
    for e in &m.exports {
        let bytes = fs::read(out.join(&e.path)).unwrap();
        assert_eq!(sha256_hex(&bytes), e.sha256, "{}", e.name);
    }
    let path = out.join("run/manifest.json");
    let mut v: Value = serde_json::from_str(&fs::read_to_string(&path).unwrap()).unwrap();
    v["exports"][3]["sha256"] = Value::String("0".repeat(64));
    let name = v["exports"][3]["name"].as_str().unwrap().to_owned();
    fs::write(&path, serde_json::to_string_pretty(&v).unwrap()).unwrap();
    let err = replay(&path, RunOptions::with_threads(2))
        .unwrap_err()
        .to_string();
    assert!(err.contains(&format!("export \"{name}\" differs")), "{err}");
}

fn sha256_hex(bytes: &[u8]) -> String {
    use sha2::Digest;
    hex::encode(sha2::Sha256::digest(bytes))
}

/// Review fix (prompt 13): an interrogator whose platform trajectory starts after the
/// epoch renders through the transmitter lookback, so its exports must use the same
/// lookback (emission phase centres before the start) and the knowledge file must take
/// the site and scan where the trajectory exists.
#[test]
fn exports_follow_the_transmitter_lookback_of_a_late_trajectory() {
    let dir = scratch("late");
    let mut text = fs::read_to_string(example()).unwrap();
    let mount = "mounts = [{ name = \"lva\", antenna = \"lva_sum\", lever_arm = { z = \"-12 m\" }, orientation = { pitch = \"90 deg\" } }]\n";
    assert!(text.contains(mount));
    text = text.replacen(
        mount,
        &format!(
            "{mount}trajectory = {{ kind = \"maneuvers\", start = \"40 ms\", heading = \"0 deg\", speed = \"1 m/s\", maneuvers = [{{ kind = \"speed\", speed = \"2 m/s\" }}] }}\n"
        ),
        1,
    );
    let scenario = dir.join("late.toml");
    fs::write(&scenario, text).unwrap();
    let out = dir.join("out");
    let m = run_offline(&scenario, &out, RunOptions::with_threads(2)).unwrap();
    assert_eq!(m.exports.len(), 9);
    let k: Value =
        serde_json::from_str(&fs::read_to_string(out.join("consumer/knowledge.json")).unwrap())
            .unwrap();
    let scan = &k["interrogators"][0]["scan"];
    assert_eq!(
        scan["reference_time"], "2026-01-01T00:00:00.040000000000Z",
        "{scan}"
    );
    assert_eq!(scan["direction"], "clockwise");
    replay(&out.join("run/manifest.json"), RunOptions::with_threads(2)).unwrap();
}
