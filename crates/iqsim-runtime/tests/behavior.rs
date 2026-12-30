//! Behavior through the runtime (prompt 11): scheduled emissions rendered block by
//! block, the truth log, lookahead against an exhaustive render, command causality at
//! the commit boundary with replay of the logged admission, and the link model against
//! the renderer's geometry.

#![forbid(unsafe_code)]

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use iqsim_antenna::link::LinkAntennas;
use iqsim_behavior::{Command, CommandAction, EntityId, LinkQuery, LinkRequest, RxId};
use iqsim_core::{AcqInstant, BlockSpec, TruthTime};
use iqsim_geo::light_time::solve_receive;
use iqsim_geo::{Geodetic, Mounted, Quat, SPEED_OF_LIGHT_M_S, Static, Trajectory, Vec3};
use iqsim_receiver::{PortConverter, Samples};
use iqsim_render::{Backend, CpuBackend};
use iqsim_runtime::antenna::{MountPlan, ResolvedAntennaModel};
use iqsim_runtime::link::LinkModel;
use iqsim_runtime::scene::SceneBuilder;
use iqsim_runtime::{Pipeline, RunOptions, RunPlan, load_scenario, replay, run_offline};
use iqsim_testkit::assert_golden;

/// 2⁶⁴, the scale of an instant's fractional picosecond.
const TWO_64: f64 = 18_446_744_073_709_551_616.0;

fn workspace_file(relative: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(relative)
}

fn scratch(tag: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let dir = std::env::temp_dir().join(format!(
        "iqsim-behavior-{}-{tag}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn ci16_power(bytes: &[u8]) -> Vec<f64> {
    bytes
        .as_chunks::<4>()
        .0
        .iter()
        .map(|c| {
            let i = f64::from(i16::from_le_bytes([c[0], c[1]]));
            let q = f64::from(i16::from_le_bytes([c[2], c[3]]));
            i * i + q * q
        })
        .collect()
}

/// `examples/behavior.toml`: identical sample and truth hashes across runs and thread
/// counts (goldens), replay, causal links in truth, and every pulse in the IQ where
/// truth says it arrives.
#[test]
fn behavior_example_is_deterministic_and_matches_its_truth() {
    let dir = scratch("example");
    let run = |threads: usize, tag: &str| {
        let out = dir.join(tag);
        let m = run_offline(
            &workspace_file("examples/behavior.toml"),
            &out,
            RunOptions::with_threads(threads),
        )
        .unwrap();
        (out, m)
    };
    let (out, m1) = run(1, "a");
    let (_, m2) = run(5, "b");
    assert_eq!(m1.truth.sha256, m2.truth.sha256);
    assert_eq!(m1.outputs, m2.outputs);
    assert_eq!(m1.deterministic_sha256(), m2.deterministic_sha256());
    let truth_bytes = fs::read(out.join("run/truth.json")).unwrap();
    assert_golden("runtime/behavior_truth", &truth_bytes);
    for o in &m1.outputs {
        assert_golden(
            &format!("runtime/behavior_{}", o.stream_id.replace('.', "_")),
            &fs::read(out.join(&o.path)).unwrap(),
        );
    }
    replay(&out.join("run/manifest.json"), RunOptions::with_threads(2)).unwrap();

    let truth: serde_json::Value = serde_json::from_slice(&truth_bytes).unwrap();
    let b = &truth["behavior"];
    let emissions = b["emissions"].as_array().unwrap();
    let radar: Vec<&serde_json::Value> = emissions
        .iter()
        .filter(|e| e["emitter"] == "radar")
        .collect();
    let beacon: Vec<&serde_json::Value> = emissions
        .iter()
        .filter(|e| e["emitter"] == "beacon")
        .collect();
    // 0.2 ms + k·2.5 ms below 20 ms: 8 interrogations, each answered.
    assert_eq!(radar.len(), 8);
    assert_eq!(beacon.len(), 8);
    for (k, r) in radar.iter().enumerate() {
        assert_eq!(r["time_ps"], 200_000_000 + k as i64 * 2_500_000_000);
        assert_eq!(r["cause"]["trigger"], serde_json::Value::Null);
    }
    let links = b["causal_links"].as_array().unwrap();
    assert_eq!(links.len(), 8);
    let receptions = b["receptions"].as_array().unwrap();
    for (reply, link) in beacon.iter().zip(links) {
        assert_eq!(link["emission"], reply["id"]);
        let trigger = link["caused_by_emission"].clone();
        // The reply leaves 3 µs after the interrogation reaches the aircraft.
        let rec = receptions
            .iter()
            .find(|r| r["emission"] == trigger)
            .unwrap();
        assert_eq!(
            reply["time_ps"].as_i64().unwrap(),
            rec["arrival_ps"].as_i64().unwrap() + 3_000_000
        );
        let p_dbm = 10.0 * libm::log10(rec["received_power_w"].as_f64().unwrap()) + 30.0;
        assert!((-70.0..-60.0).contains(&p_dbm), "{p_dbm}");
    }
    // States every 5 ms for both entities; the radar's count matches its emissions.
    let states = b["states"].as_array().unwrap();
    assert_eq!(states.len(), 10);
    let last = states
        .iter()
        .rev()
        .find(|s| s["entity"] == "radar")
        .unwrap();
    assert_eq!(last["time_ps"], 20_000_000_000_i64);
    assert_eq!(last["values"]["emitted"], 8);
    // The commit boundary covers the last block and the filter lead; nothing past it
    // was processed.
    assert_eq!(b["commit_boundary_ps"], b["processed_ps"]);
    assert!(b["commit_boundary_ps"].as_i64().unwrap() >= 20_000_000_000);

    // Each pulse is in the IQ where truth puts it: its own channel, at the first
    // sample at or after the arrival (1 µs = 8 samples for the radar, 450 ns ≈ 4 for
    // the beacon), far above the noise.
    for (stream, who, len) in [("rx.uplink", "radar", 8), ("rx.downlink", "beacon", 4)] {
        let o = m1.outputs.iter().find(|o| o.stream_id == stream).unwrap();
        let p = ci16_power(&fs::read(out.join(&o.path)).unwrap());
        let mut sorted = p.clone();
        sorted.sort_by(f64::total_cmp);
        let noise = sorted[sorted.len() / 2];
        let mut seen = 0;
        for a in b["arrivals"].as_array().unwrap() {
            if a["stream"] != stream {
                continue;
            }
            let id = &a["emission"];
            let e = emissions.iter().find(|e| &e["id"] == id).unwrap();
            if e["emitter"] != who {
                continue;
            }
            let k = a["render_sample_index"].as_u64().unwrap() as usize;
            let inside = p[k + 1..k + len - 1].iter().copied().fold(0.0, f64::max);
            let before = p[k - 30..k - 4].iter().copied().fold(0.0, f64::max);
            assert!(
                inside > 1000.0 * noise,
                "{stream} {id}: {inside} vs {noise}"
            );
            assert!(before < 30.0 * noise, "{stream} {id}: {before} vs {noise}");
            seen += 1;
        }
        assert_eq!(seen, 8);
    }
}

/// A scenario with a far interrogator, a far responder and a chain of long delays
/// (4.7 ms and 9.3 ms paths, 0.7 ms interval), short blocks and two cf32 antenna
/// ports, so that emissions land near block edges and arrive long after they were made.
fn far_scenario(duration: &str, extra: &str) -> String {
    format!(
        r#"schema_version = 1
epoch = 2026-01-01T00:00:00Z
seed = 3
run_mode = "offline"
[metadata]
name = "far"
[render]
duration = "{duration}"
block = "250 us"
[truth]
state_interval = "1 ms"
[[platforms]]
name = "radar_site"
position = {{ lat = 51.0, lon = 0.0, alt = "100 m MSL" }}
[[platforms]]
name = "far_site"
position = {{ lat = 51.0, lon = 20.0, alt = "10000 m MSL" }}
[[platforms]]
name = "rx_site"
position = {{ lat = 51.0, lon = -20.0, alt = "100 m MSL" }}
[[emitters]]
name = "radar"
platform = "radar_site"
frequency = "1030 MHz"
power = "60 dBm"
behavior = "periodic"
waveform = "pulse"
pulse = {{ width = "20 us", rise = "100 ns", fall = "100 ns" }}
periodic = {{ interval = "0.7 ms", start = "0.123 ms" }}
[[emitters]]
name = "beacon"
platform = "far_site"
frequency = "1090 MHz"
power = "60 dBm"
behavior = "responder"
waveform = "pulse"
pulse = {{ width = "30 us", rise = "100 ns", fall = "100 ns" }}
responder = {{ source = "radar", delay = "3 us", sensitivity = "-200 dBm" }}
{extra}
[[antenna_ports]]
name = "up"
platform = "rx_site"
center_frequency = "1030 MHz"
sample_rate = "4 MS/s"
bandwidth = "3 MHz"
full_scale = "-70 dBm"
sinks = ["rec"]
[[antenna_ports]]
name = "down"
platform = "rx_site"
center_frequency = "1090 MHz"
sample_rate = "4 MS/s"
bandwidth = "3 MHz"
full_scale = "-70 dBm"
sinks = ["rec"]
[[sinks]]
name = "rec"
kind = "sigmf"
format = "cf32_le"
"#
    )
}

fn plan_of(text: &str, tag: &str) -> RunPlan {
    let dir = scratch(tag);
    let file = dir.join("s.toml");
    fs::write(&file, text).unwrap();
    RunPlan::new(load_scenario(&file).unwrap().resolved).unwrap()
}

/// Steps a pipeline to the end, collecting each stream's samples; `before_block` may
/// admit commands between blocks.
fn run_pipeline(
    pipe: &mut Pipeline<'_>,
    mut before_block: impl FnMut(&mut Pipeline<'_>, u64),
) -> Vec<Vec<f32>> {
    let backend = CpuBackend::new(3);
    let mut out: Vec<Vec<f32>> = Vec::new();
    let mut b = 0;
    loop {
        before_block(pipe, b);
        let Some(blocks) = pipe.step(&backend).unwrap() else {
            break;
        };
        for (i, s) in blocks {
            if out.len() <= i {
                out.resize(i + 1, Vec::new());
            }
            match s {
                Samples::Cf32(v) => out[i].extend(v),
                Samples::Ci16(_) => panic!("cf32 expected"),
            }
        }
        b += 1;
    }
    out
}

/// The lookahead check through the renderer: every block rendered with only the
/// emissions the engine handed it equals the same block rendered with every emission
/// of the run, bit for bit, on both channels.
#[test]
fn lookahead_hands_every_block_every_emission_that_reaches_it() {
    let plan = plan_of(&far_scenario("30 ms", ""), "lookahead");
    let mut pipe = Pipeline::new(&plan).unwrap();
    let got = run_pipeline(&mut pipe, |_, _| {});
    let result = pipe.finish();
    let all = &result.truth.emissions;
    // The chain worked: interrogations, and replies made ≈4.7 ms after each.
    let replies = all.iter().filter(|e| e.cause.trigger.is_some()).count();
    assert!(replies >= 30, "{replies}");
    let backend = CpuBackend::new(1);
    for (i, s) in plan.streams.iter().enumerate() {
        let r = &s.resolved;
        let builder = SceneBuilder::new(
            &s.scene,
            &s.target,
            &s.clock,
            BlockSpec::new(r.block_len).unwrap(),
        )
        .unwrap()
        .with_sample_limit(r.sample_count);
        let port = PortConverter::new(s.format);
        let mut exhaustive = Vec::new();
        for b in 0..r.sample_count.div_ceil(r.block_len) {
            let (work, _) = builder.build_block_with(b, all).unwrap();
            let mut acc = vec![0_i64; 2 * work.len as usize];
            backend.render(&work, &mut acc).unwrap();
            let take = (r.sample_count - b * r.block_len).min(r.block_len);
            acc.truncate(2 * take as usize);
            match port.convert(&acc).unwrap() {
                Samples::Cf32(v) => exhaustive.extend(v),
                Samples::Ci16(_) => unreachable!(),
            }
        }
        assert_eq!(got[i].len(), exhaustive.len());
        let energy: f64 = got[i].iter().map(|&x| f64::from(x) * f64::from(x)).sum();
        assert!(energy > 0.0, "stream {} heard nothing", r.id);
        let first_diff = got[i]
            .iter()
            .zip(&exhaustive)
            .position(|(a, b)| a.to_bits() != b.to_bits());
        assert_eq!(first_diff, None, "stream {}", r.id);
    }
}

/// Command causality (validation table): a command arrives after behavior lookahead
/// and while emissions are still in flight. It takes effect at C, changes nothing
/// committed, leaves in-flight emissions on air, and the logged admission replays to
/// identical samples and truth.
#[test]
fn a_late_command_changes_nothing_committed_and_replays_identically() {
    let plan = plan_of(&far_scenario("20 ms", ""), "command");
    let disable = Command {
        target: EntityId(
            plan.resolved
                .emitters
                .iter()
                .find(|e| e.name == "radar")
                .unwrap()
                .entity_id,
        ),
        action: CommandAction::SetEnabled(false),
    };
    // Baseline without the command.
    let mut base_pipe = Pipeline::new(&plan).unwrap();
    let base = run_pipeline(&mut base_pipe, |_, _| {});
    let base_truth = base_pipe.finish().truth;

    // Live: after block 31 (C ≈ 8 ms), a command requested for 2 ms.
    let mut live_pipe = Pipeline::new(&plan).unwrap();
    let mut admission = None;
    let live = run_pipeline(&mut live_pipe, |p, b| {
        if b == 32 {
            let status = p.status();
            let a = p.admit(TruthTime::from_ps(2_000_000_000), disable).unwrap();
            assert_eq!(a.effective, status.commit_boundary);
            assert!(a.effective > TruthTime::from_ps(8_000_000_000));
            // Render progress and C are different horizons.
            assert!(
                status.render_progress.iter().all(|(_, n)| *n == 32 * 1000),
                "{status:?}"
            );
            admission = Some(a);
        }
    });
    let live_truth = live_pipe.finish().truth;
    let a = admission.unwrap();
    let t_eff = a.effective;

    // Nothing before C changed; the radar is silent from C on.
    let before = |log: &iqsim_behavior::TruthLog| {
        log.emissions
            .iter()
            .filter(|e| e.time < t_eff)
            .cloned()
            .collect::<Vec<_>>()
    };
    assert_eq!(before(&base_truth), before(&live_truth));
    assert!(
        live_truth
            .emissions
            .iter()
            .all(|e| e.emitter != disable.target || e.time < t_eff)
    );
    // The first interrogation it suppressed would have reached the receiver ≈4.7 ms
    // after it left; until then every sample of both channels is unchanged, so the
    // interrogations in flight at C were still rendered.
    let suppressed = base_truth
        .emissions
        .iter()
        .find(|e| e.emitter == disable.target && e.time >= t_eff)
        .unwrap();
    let rate = 4.0e6;
    let quiet_until = ((suppressed.time.as_ps() as f64 * 1e-12 + 4.6e-3) * rate) as usize;
    let c_index = (t_eff.as_ps() as f64 * 1e-12 * rate) as usize;
    for i in 0..2 {
        // Interleaved I/Q: two values per sample (review fix: compared half the span).
        assert_eq!(
            base[i][..2 * quiet_until],
            live[i][..2 * quiet_until],
            "stream {i}"
        );
    }
    let in_flight: f64 = live[0][2 * c_index..2 * quiet_until]
        .iter()
        .map(|&x| f64::from(x) * f64::from(x))
        .sum();
    assert!(
        in_flight > 0.0,
        "in-flight interrogations were rendered after C"
    );
    assert_ne!(
        base[0], live[0],
        "the command did silence later interrogations"
    );

    // Replay: the logged admission inserted before the run, unchanged.
    let mut replay_pipe = Pipeline::new(&plan).unwrap();
    replay_pipe.insert_logged(&a).unwrap();
    let replayed = run_pipeline(&mut replay_pipe, |_, _| {});
    assert_eq!(replayed, live);
    assert_eq!(replay_pipe.finish().truth, live_truth);
}

fn site(lat_deg: f64, lon_deg: f64, h_m: f64) -> Arc<dyn Trajectory> {
    Arc::new(Static::new(
        Geodetic {
            lat_rad: lat_deg.to_radians(),
            lon_rad: lon_deg.to_radians(),
            h_m,
        },
        Quat::IDENTITY,
    ))
}

/// The link model agrees with the renderer's geometry: its forward light time is the
/// receive-side solution at the arrival, and its power is Friis with the path's
/// antenna gains.
#[test]
fn link_queries_agree_with_the_render_geometry_and_friis() {
    let ground = site(51.0, -1.0, 50.0);
    let air = site(51.1, -1.2, 9000.0);
    let dipole = MountPlan {
        antenna: "dipole".into(),
        model: ResolvedAntennaModel::HalfWaveDipole,
        lever_arm_body_m: Vec3::new(0.0, 0.0, -2.0),
        ..MountPlan::origin()
    };
    let mut links = LinkModel::new();
    let g_iso = links
        .add("ground", Arc::clone(&ground), MountPlan::origin())
        .unwrap();
    let a_iso = links
        .add("air", Arc::clone(&air), MountPlan::origin())
        .unwrap();
    let g_dip = links
        .add("ground-dipole", Arc::clone(&ground), dipole.clone())
        .unwrap();
    let carrier_uhz = 1_090_000_000_000_000;
    let emit = TruthTime::from_ps(3_000_000_000);
    let lambda = SPEED_OF_LIGHT_M_S / 1.09e9;
    for (tx, rx) in [(g_iso, a_iso), (a_iso, g_iso), (g_dip, a_iso)] {
        let rep = links
            .query(&LinkRequest {
                tx,
                rx,
                emit_time: emit,
                carrier_uhz,
                power_w: 100.0,
            })
            .unwrap();
        // Receive-side solution at the exact arrival instant.
        let (tx_t, rx_t, mounted) = match (tx, rx) {
            (t, _) if t == g_dip => (Arc::clone(&ground), Arc::clone(&air), true),
            (t, _) if t == g_iso => (Arc::clone(&ground), Arc::clone(&air), false),
            _ => (Arc::clone(&air), Arc::clone(&ground), false),
        };
        let tx_t: Arc<dyn Trajectory> = if mounted {
            Arc::new(Mounted::new(tx_t, dipole.lever_arm_body_m).unwrap())
        } else {
            tx_t
        };
        let arrival_s = 3.0e-3 + rep.delay_s;
        let whole = (arrival_s * 1e12).floor();
        let frac = ((arrival_s * 1e12 - whole) * TWO_64) as u64;
        let t_rx = AcqInstant::new(TruthTime::from_ps(whole as i64), frac);
        let lt = solve_receive(&*rx_t, &*tx_t, t_rx).unwrap();
        let emit_back = lt.tx.instant.ps().as_ps() as f64 * 1e-12
            + lt.tx.instant.frac() as f64 / TWO_64 * 1e-12;
        assert!((emit_back - 3.0e-3).abs() < 2e-12, "{emit_back}");
        assert!((lt.tau_s - rep.delay_s).abs() < 1e-12);
        assert!(rep.arrival.as_ps() as f64 >= arrival_s * 1e12 - 1e-3);
        assert!((rep.arrival.as_ps() as f64) < arrival_s * 1e12 + 1.0);
        // Power: P·(λ/4πR)²·G_tx·G_rx·polarization·shadow.
        let friis = lambda / (4.0 * std::f64::consts::PI * rep.range_m);
        let expect =
            100.0 * friis * friis * rep.tx_gain * rep.rx_gain * rep.polarization * rep.shadow;
        assert!((rep.received_power_w / expect - 1.0).abs() < 1e-12);
        if mounted {
            // A vertical half-wave dipole toward the aircraft ≈ 27° up (63° off its
            // axis): 1.64·[cos(π/2·cos 63.3°)/sin 63.3°]² ≈ 1.19, and it equals the
            // antenna module's own evaluation.
            let la = LinkAntennas {
                tx: dipole.installation(1.09e9).unwrap(),
                rx: MountPlan::origin().installation(1.09e9).unwrap(),
            };
            let g = la.evaluate(&lt);
            assert!((rep.tx_gain - g.tx_gain).abs() < 1e-9 * g.tx_gain);
            assert!((1.15..1.25).contains(&rep.tx_gain), "{}", rep.tx_gain);
        } else {
            assert_eq!(
                (rep.tx_gain, rep.rx_gain, rep.polarization),
                (1.0, 1.0, 1.0)
            );
        }
    }
    // An unknown antenna is an error, not a panic.
    assert!(
        links
            .query(&LinkRequest {
                tx: g_iso,
                rx: iqsim_behavior::AntennaId(99),
                emit_time: emit,
                carrier_uhz,
                power_w: 1.0,
            })
            .is_err()
    );
}

/// Review fix: link queries look past the render end (an interrogation made just
/// before the end reaches a moving responder 4.7 ms later), so moving trajectories are
/// built far enough past it. Before the fix this run failed with an out-of-span error.
#[test]
fn link_queries_past_the_render_end_stay_inside_the_trajectories() {
    let text = far_scenario("10 ms", "").replace(
        "name = \"far_site\"\nposition = { lat = 51.0, lon = 20.0, alt = \"10000 m MSL\" }\n",
        "name = \"far_site\"\nposition = { lat = 51.0, lon = 20.0, alt = \"10000 m MSL\" }\n\
         [platforms.trajectory]\nkind = \"maneuvers\"\nheading = \"90 deg\"\nspeed = \"250 kt\"\n\
         [[platforms.trajectory.maneuvers]]\nkind = \"straight\"\nduration = \"1 ms\"\n",
    );
    assert!(text.contains("maneuvers"));
    let plan = plan_of(&text, "span");
    let mut pipe = Pipeline::new(&plan).unwrap();
    run_pipeline(&mut pipe, |_, _| {});
    let truth = pipe.finish().truth;
    // The last interrogation (0.123 + 14·0.7 = 9.923 ms) was made and queried.
    let last = truth
        .emissions
        .iter()
        .filter(|e| e.cause.trigger.is_none())
        .map(|e| e.time.as_ps())
        .max()
        .unwrap();
    assert_eq!(last, 9_923_000_000);
    // Receptions are processed up to the final horizon (≈ 10.25 ms): the
    // interrogations made by 5.023 ms, 4.7 ms earlier.
    assert_eq!(truth.receptions.len(), 8);
}

/// Review fix: the latency budget covers the filter lead rendering itself needs, so
/// a narrow, slow antenna port (1 kS/s, 900 Hz: a ≈ 120 ms response) renders a CW
/// scenario; before the fix it exceeded the 100 ms depth.
#[test]
fn a_long_filter_lead_does_not_exceed_the_latency_budget() {
    let text = r#"schema_version = 1
epoch = 2026-01-01T00:00:00Z
seed = 1
run_mode = "offline"
[metadata]
name = "slow"
[render]
duration = "300 ms"
block = "50 ms"
[[platforms]]
name = "a"
position = { lat = 51.0, lon = 0.0, alt = "100 m MSL" }
[[platforms]]
name = "b"
position = { lat = 51.0, lon = 0.1, alt = "100 m MSL" }
[[emitters]]
name = "tone"
platform = "a"
frequency = "100.0001 MHz"
power = "0 dBm"
behavior = "always_on"
waveform = "cw"
[[antenna_ports]]
name = "port"
platform = "b"
center_frequency = "100 MHz"
sample_rate = "1 kS/s"
bandwidth = "900 Hz"
full_scale = "-30 dBm"
sinks = ["rec"]
[[sinks]]
name = "rec"
kind = "sigmf"
format = "cf32_le"
"#;
    let plan = plan_of(text, "slow");
    let mut pipe = Pipeline::new(&plan).unwrap();
    let out = run_pipeline(&mut pipe, |_, _| {});
    assert_eq!(out[0].len(), 2 * 300);
    let status = pipe.status();
    assert!(
        status.behavior_processed > TruthTime::from_ps(400_000_000_000),
        "{status:?}"
    );
}

/// Review fix: with no stream to render, behavior still runs over the render duration
/// (it used to stop at zero blocks with an empty truth log).
#[test]
fn behavior_runs_without_any_stream() {
    let text = far_scenario("5 ms", "");
    let cut = text.find("[[antenna_ports]]").unwrap();
    let plan = plan_of(&text[..cut], "nostream");
    assert!(plan.streams.is_empty());
    let mut pipe = Pipeline::new(&plan).unwrap();
    let out = run_pipeline(&mut pipe, |_, _| {});
    assert!(out.is_empty());
    let status = pipe.status();
    assert_eq!(status.behavior_processed, TruthTime::from_ps(5_000_000_000));
    assert_eq!(status.next_block, 20);
    // 0.123 + k·0.7 ms below 5 ms: 7 interrogations; the first reaches the responder
    // 4.7 ms later, so 1 reply (at 4.826 ms).
    let truth = pipe.finish().truth;
    assert_eq!(truth.emissions.len(), 8);
    assert_eq!(
        truth
            .emissions
            .iter()
            .filter(|e| e.cause.trigger.is_some())
            .count(),
        1
    );
}

/// Steps `plan` through a pipeline, then checks every stream's every block: the work
/// list built from the emissions the engine hands that block equals the one built
/// from every emission of the run, field for field (pulse coordinates included).
/// Returns how many (stream, block) pairs had emissions.
fn assert_windows_match_exhaustive(plan: &RunPlan) -> usize {
    let backend = CpuBackend::new(2);
    let builders: Vec<SceneBuilder<'_>> = plan
        .streams
        .iter()
        .map(|s| {
            let b = SceneBuilder::new(
                &s.scene,
                &s.target,
                &s.clock,
                BlockSpec::new(s.resolved.block_len).unwrap(),
            )
            .unwrap()
            .with_sample_limit(s.resolved.sample_count);
            match &plan.resolved.atmosphere {
                Some(a) => b.with_atmosphere(Arc::clone(&a.model)),
                None => b,
            }
        })
        .collect();
    let mut pipe = Pipeline::new(plan).unwrap();
    let mut sets = Vec::new();
    let mut b = 0;
    while pipe.step(&backend).unwrap().is_some() {
        for (i, s) in plan.streams.iter().enumerate() {
            if b * s.resolved.block_len >= s.resolved.sample_count {
                continue;
            }
            let (first, last) = builders[i].block_span(b).unwrap();
            let to = TruthTime::from_ps(last.ps().as_ps() + 1);
            let set = pipe
                .engine()
                .emissions_for(RxId(i), first.ps(), to)
                .unwrap();
            sets.push((i, b, set));
        }
        b += 1;
    }
    let all = pipe.finish().truth.emissions;
    let mut busy = 0;
    for (i, b, set) in sets {
        busy += usize::from(!set.is_empty());
        let (windowed, _) = builders[i].build_block_with(b, &set).unwrap();
        let (exhaustive, _) = builders[i].build_block_with(b, &all).unwrap();
        assert_eq!(windowed, exhaustive, "stream {i} block {b}");
    }
    busy
}

/// Work lists from the engine's windows equal exhaustive ones: long delays (far), and
/// near-zero delays with a clock offset, a filter lead and a partial last block
/// (review: the long-delay fixture alone cannot show that pre-arrival filter support
/// is handled).
#[test]
fn windowed_work_lists_equal_exhaustive_ones() {
    let far = plan_of(&far_scenario("12 ms", ""), "wl-far");
    // About 10 interrogations and 4 replies arrive, each on one or two blocks.
    assert!(assert_windows_match_exhaustive(&far) >= 20);
    let near = r#"schema_version = 1
epoch = 2026-01-01T00:00:00Z
seed = 5
run_mode = "offline"
[metadata]
name = "near"
[render]
duration = "7.3 ms"
block = "1 ms"
[[platforms]]
name = "radar_site"
position = { lat = 51.0, lon = 0.0, alt = "100 m MSL" }
[[platforms]]
name = "beacon_site"
position = { lat = 51.005, lon = 0.0, alt = "300 m MSL" }
[[platforms]]
name = "rx_site"
position = { lat = 51.0, lon = 0.002, alt = "10 m MSL" }
[[emitters]]
name = "radar"
platform = "radar_site"
frequency = "1030 MHz"
power = "30 dBm"
behavior = "periodic"
waveform = "pulse"
pulse = { width = "2 us", rise = "100 ns", fall = "100 ns" }
periodic = { interval = "0.25 ms", start = "0.0371 ms" }
[[emitters]]
name = "beacon"
platform = "beacon_site"
frequency = "1090 MHz"
power = "30 dBm"
behavior = "responder"
waveform = "pulse"
pulse = { width = "1 us" }
responder = { source = "radar", delay = "3 us", sensitivity = "-200 dBm" }
[[receivers]]
name = "rx"
platform = "rx_site"
[[receivers.channels]]
name = "up"
center_frequency = "1030 MHz"
sample_rate = "2 MS/s"
bandwidth = "1.5 MHz"
clock = { model = "fixed_offset", offset = "3.7 us" }
sinks = ["rec"]
[[antenna_ports]]
name = "down"
platform = "rx_site"
center_frequency = "1090 MHz"
sample_rate = "3 MS/s"
bandwidth = "2 MHz"
full_scale = "-30 dBm"
sinks = ["rec"]
[[sinks]]
name = "rec"
kind = "sigmf"
"#;
    // Every block of both streams hears something.
    assert_eq!(
        assert_windows_match_exhaustive(&plan_of(near, "wl-near")),
        16
    );
    // Atmospheric delays reach listeners and windows too (contracts §32.5).
    let delayed = format!("{near}[atmosphere.troposphere]\nmodel = \"refractivity\"\n");
    assert_eq!(
        assert_windows_match_exhaustive(&plan_of(&delayed, "wl-air")),
        16
    );
}

#[test]
fn obstructed_receptions_export_the_applied_loss_in_json_and_parquet() {
    use iqsim_io::table::{ColumnData, read_parquet};
    let dir = scratch("diffraction");
    let file = dir.join("masked.toml");
    let base = include_str!("../../../examples/behavior.toml")
        .replace("80 m MSL", "10 m MSL")
        .replace("FL100", "10 m MSL")
        .replace("-1.364", "-2.15")
        .replace("20 ms", "4 ms");
    fs::write(&file, format!("{base}\n[propagation.reflection]\n")).unwrap();
    let out = dir.join("out");
    let m = run_offline(&file, &out, RunOptions::with_threads(1)).unwrap();
    let repeat = run_offline(&file, &dir.join("repeat"), RunOptions::with_threads(3)).unwrap();
    assert_eq!(m.truth.sha256, repeat.truth.sha256);
    assert_eq!(m.outputs, repeat.outputs);
    let truth: serde_json::Value =
        serde_json::from_slice(&fs::read(out.join("run/truth.json")).unwrap()).unwrap();
    let rows = truth["behavior"]["receptions"].as_array().unwrap();
    assert_eq!(rows.len(), 2);
    let table = read_parquet(&fs::read(out.join("run/truth/receptions.parquet")).unwrap()).unwrap();
    assert_eq!(
        table.column("obstructed"),
        Some(&ColumnData::Bool(vec![true; rows.len()]))
    );
    let mut losses = Vec::new();
    for row in rows {
        assert_eq!(row["obstructed"], true);
        let loss = row["diffraction_loss_db"].as_f64().unwrap();
        assert!(loss > 30.0);
        let range = row["range_m"].as_f64().unwrap();
        let friis = SPEED_OF_LIGHT_M_S / (1.03e9 * 4.0 * core::f64::consts::PI * range);
        let power = row["received_power_w"].as_f64().unwrap();
        // 50 dBm isotropic. The entire excess loss must be P.526 alone.
        assert!((10.0 * libm::log10(100.0 * friis * friis / power) - loss).abs() < 1e-10);
        losses.push(loss);
    }
    assert_eq!(
        table.column("diffraction_loss_db"),
        Some(&ColumnData::Float64(losses))
    );
    fs::remove_dir_all(dir).unwrap();
}

/// A responder hears an interrogation through the troposphere later by its delay, and
/// the engine's arrival is the renderer's (contracts §32.5).
#[test]
fn listeners_hear_the_atmospheric_delay() {
    let text = far_scenario("12 ms", "");
    let vacuum = plan_of(&text, "air-off");
    let air = plan_of(
        &format!("{text}\n[atmosphere.troposphere]\nmodel = \"refractivity\"\n"),
        "air-on",
    );
    assert!(assert_windows_match_exhaustive(&air) >= 20);
    let backend = CpuBackend::new(1);
    let truth = |plan: &RunPlan| {
        let mut pipe = Pipeline::new(plan).unwrap();
        while pipe.step(&backend).unwrap().is_some() {}
        pipe.finish().truth
    };
    let (v, a) = (truth(&vacuum), truth(&air));
    assert!(!v.receptions.is_empty());
    for (v, a) in v.receptions.iter().zip(&a.receptions) {
        let excess = a.link.delay_s - v.link.delay_s;
        // At most 320 N-units along the ray, and it is never free.
        let bound = 320e-6 * v.link.range_m / 299_792_458.0;
        assert!(excess > 0.0 && excess < bound, "{excess} against {bound}");
        assert_eq!(v.link.range_m, a.link.range_m);
        assert!(a.link.arrival > v.link.arrival);
    }
}
