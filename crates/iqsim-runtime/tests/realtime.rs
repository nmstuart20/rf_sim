//! Real-time scheduling, command causality and failure paths (prompt 14).

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, sync_channel};
use std::time::{Duration, Instant};

use iqsim_behavior::{Admission, Command, CommandAction, EntityId};
use iqsim_core::TruthTime;
use iqsim_receiver::Samples;
use iqsim_render::{Backend, CpuBackend, RenderError};
use iqsim_runtime::pipeline::{OutputBlock, Pacer, RequiredSink, Scheduler, Unpaced, WallClock};
use iqsim_runtime::{
    Pipeline, RunError, RunOptions, RunPlan, load_scenario, replay, run_offline, run_realtime,
};
use iqsim_worklist::BlockWorkList;

fn example(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(name)
}

fn scratch(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("iqsim-pacing-{}-{tag}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn plan(name: &str) -> RunPlan {
    RunPlan::new(load_scenario(&example(name)).unwrap().resolved).unwrap()
}

#[test]
fn paced_and_offline_recordings_match_including_a_partial_final_block() {
    let dir = scratch("match");
    let file = dir.join("case.toml");
    let text = fs::read_to_string(example("minimal.toml"))
        .unwrap()
        .replace("10 ms", "5.5 ms")
        .replace(
            "[render]",
            "[render]\nlatency_budget = \"300 ms\"\ndelivery_timeout = \"250 ms\"",
        );
    fs::write(&file, text).unwrap();
    let offline = run_offline(&file, &dir.join("offline"), RunOptions::with_threads(1)).unwrap();
    let out = dir.join("paced");
    let start = Instant::now();
    let paced = run_realtime(&file, &out, RunOptions::with_threads(3)).unwrap();
    assert!(start.elapsed() >= Duration::from_millis(304));
    assert_eq!(paced.run_mode, "realtime");
    assert_eq!(offline.outputs, paced.outputs);
    assert_eq!(offline.truth, paced.truth);
    assert_eq!(offline.exports, paced.exports);
    assert!(paced.outputs.iter().all(|o| o.sample_count == 55_000));
    let path = out.join("run/telemetry.json");
    let t: serde_json::Value = serde_json::from_slice(&fs::read(&path).unwrap()).unwrap();
    let blocks = t["blocks"].as_array().unwrap();
    assert_eq!(blocks.len(), 6);
    for (i, b) in blocks.iter().enumerate() {
        assert_eq!(b["block"], i);
        assert!(b["render_margin_ns"].as_u64().unwrap() > 0);
        assert!(b["delivery_margin_ns"].as_u64().unwrap() <= 250_000_000);
        // The parts of block building are measured inside the whole.
        let stages = ["fits_ns", "stage1_ns", "arena_ns", "other_ns"];
        let sum: u64 = stages
            .iter()
            .map(|k| b["geometry_stages"][k].as_u64().unwrap())
            .sum();
        assert!(sum > 0 && sum <= b["geometry_ns"].as_u64().unwrap());
    }
    assert!(!out.join("consumer/telemetry.json").exists());
    fs::remove_file(path).unwrap();
    replay(&out.join("run/manifest.json"), RunOptions::with_threads(2)).unwrap();
}

#[derive(Default)]
struct Collect(Vec<Vec<(usize, Samples)>>);
impl RequiredSink for Collect {
    type Output = Vec<Vec<(usize, Samples)>>;
    fn deliver(&mut self, b: &OutputBlock, _: Option<Instant>) -> Result<(), RunError> {
        assert_eq!(self.0.len() as u64, b.number);
        self.0.push(b.streams.clone());
        Ok(())
    }
    fn finish(self, _: Option<Instant>) -> Result<Self::Output, RunError> {
        Ok(self.0)
    }
}

#[test]
fn stalled_preview_does_not_hold_a_credit_or_block_delivery() {
    let mut plan = plan("minimal.toml");
    plan.resolved.latency_budget_ps = Some(2_000_000_000);
    let scheduler = Scheduler::new(&plan, 4).unwrap();
    let (tx, rx) = sync_channel(1);
    let (output, t) = scheduler
        .run(&mut Unpaced, Collect::default(), Some(tx))
        .unwrap();
    // The two ms budget cannot fit two whole blocks plus the filter support.
    assert_eq!(t.capacity_blocks, 1);
    assert_eq!(output.len(), 10);
    assert_eq!(t.preview_drops, 9);
    assert_eq!(rx.recv().unwrap().number, 0);
    assert!(rx.recv().is_err());
    assert!(
        t.blocks
            .iter()
            .all(|m| m.render_margin_ns.is_none() && m.delivery_margin_ns.is_none())
    );
    assert!(
        scheduler
            .run(&mut Unpaced, Collect::default(), None)
            .is_err()
    );
    plan.resolved.latency_budget_ps = Some(plan.resolved.block_ps);
    assert!(matches!(
        Scheduler::new(&plan, 1),
        Err(RunError::Resolve(_))
    ));
}

struct Slow;
impl Backend for Slow {
    fn render(&self, work: &BlockWorkList, acc: &mut [i64]) -> Result<(), RenderError> {
        std::thread::sleep(Duration::from_millis(120));
        CpuBackend::new(1).render(work, acc)
    }
}

#[test]
fn late_render_is_a_hard_error_before_release() {
    let mut plan = plan("minimal.toml");
    for stream in &mut plan.streams {
        stream.resolved.sample_count = stream.resolved.block_len;
    }
    let scheduler = Scheduler::new(&plan, 1).unwrap();
    let (tx, rx) = sync_channel(1);
    let err = scheduler
        .run_with_backend(&mut WallClock, Collect::default(), Some(tx), &Slow)
        .unwrap_err();
    assert!(
        matches!(err, RunError::Underrun { block: 0, stage: "render/reduction", late }
        if late >= Duration::from_millis(100)),
        "{err}"
    );
    assert!(rx.try_recv().is_err());
}

struct Stuck(Receiver<()>, bool);
impl RequiredSink for Stuck {
    type Output = ();
    fn deliver(&mut self, _: &OutputBlock, _: Option<Instant>) -> Result<(), RunError> {
        if !self.1 {
            let _ = self.0.recv();
        }
        Ok(())
    }
    fn finish(self, _: Option<Instant>) -> Result<(), RunError> {
        let _ = self.0.recv();
        Ok(())
    }
}

#[test]
fn enqueue_is_not_delivery_and_end_of_stream_is_bounded_too() {
    for eos in [false, true] {
        let plan = plan("minimal.toml");
        let scheduler = Scheduler::new(&plan, 2).unwrap();
        let (tx, rx) = sync_channel(0);
        let err = scheduler
            .run(&mut WallClock, Stuck(rx, eos), None)
            .unwrap_err();
        // Only unblock the worker once the scheduler has actually timed out.
        drop(tx);
        let expected = if eos { 10 } else { 0 };
        assert!(
            matches!(err, RunError::DeliveryTimeout { block, .. } if block == expected),
            "{err}"
        );
    }
}

// The output authority can be driven by a device instead of a clock. Hold
// release zero until the bounded pipeline fills, then issue a late command.
struct Inject<'a, 'p> {
    scheduler: &'a Scheduler<'p>,
    target: EntityId,
    admission: Option<Admission>,
}
impl Pacer for Inject<'_, '_> {
    fn start(&mut self, _: Duration) -> Option<Instant> {
        None
    }
    fn release(&mut self, b: u64, deadline: Option<Instant>) -> Result<(), RunError> {
        assert!(deadline.is_none());
        if b == 0 {
            let start = Instant::now();
            while self.scheduler.status().next_block < 3 {
                assert!(start.elapsed() < Duration::from_secs(5));
                std::thread::yield_now();
            }
            let status = self.scheduler.status();
            assert_eq!(status.next_block, 3);
            assert!(status.commit_boundary.as_ps() > 3_000_000_000);
            assert!(status.commit_boundary.as_ps() <= 3_500_000_000);
            let a = self.scheduler.admit(
                TruthTime::EPOCH,
                Command {
                    target: self.target,
                    action: CommandAction::SetEnabled(false),
                },
            )?;
            assert_eq!(a.effective, status.commit_boundary);
            self.admission = Some(a);
        }
        Ok(())
    }
}

#[test]
fn command_cannot_change_reserved_work_and_replays_with_another_schedule() {
    let mut plan = plan("behavior.toml");
    plan.resolved.latency_budget_ps = Some(3_500_000_000);
    let base = Scheduler::new(&plan, 2).unwrap();
    let (expected, _) = base.run(&mut Unpaced, Collect::default(), None).unwrap();
    let scheduler = Scheduler::new(&plan, 4).unwrap();
    let target = EntityId(plan.resolved.emitters[0].entity_id);
    let mut pacer = Inject {
        scheduler: &scheduler,
        target,
        admission: None,
    };
    let (live, t) = scheduler.run(&mut pacer, Collect::default(), None).unwrap();
    let a = pacer.admission.unwrap();
    assert_eq!(t.admission_ns.len(), 1);
    assert_eq!(t.command_delay_ps, [a.effective.as_ps() as u64]);
    assert_eq!(t.capacity_blocks, 3);
    assert_eq!(t.blocks[2].commit_boundary_ps, a.effective.as_ps());
    assert_eq!(live[..3], expected[..3]);
    assert_ne!(live[3..], expected[3..]);
    let mut replay = Pipeline::new(&plan).unwrap();
    replay.insert_logged(&a).unwrap();
    for block in live {
        assert_eq!(block, replay.step(&CpuBackend::new(1)).unwrap().unwrap());
    }
    assert_eq!(scheduler.finish().truth, replay.finish().truth);
}

#[test]
fn latency_settings_have_units_and_must_be_positive() {
    let text = fs::read_to_string(example("minimal.toml")).unwrap();
    let bad = text.replace(
        "[render]",
        "[render]\nlatency_budget = \"0 ms\"\ndelivery_timeout = \"0 ms\"",
    );
    assert_eq!(iqsim_scenario::lint(&bad).len(), 2);
    assert!(
        !iqsim_scenario::lint(&text.replace("[render]", "[render]\nlatency_budget = 4")).is_empty()
    );
}

#[test]
#[ignore = "host timing acceptance, run alone in release mode"]
fn reference_realtime() {
    let out = scratch("reference");
    let run = run_realtime(
        &example("reference_modeac.toml"),
        &out,
        RunOptions::with_threads(8),
    )
    .unwrap();
    for o in &run.outputs {
        iqsim_testkit::assert_golden(
            &format!("runtime/reference_{}", o.stream_id.replace('.', "_")),
            &fs::read(out.join(&o.path)).unwrap(),
        );
    }
    iqsim_testkit::assert_golden(
        "runtime/reference_truth",
        &fs::read(out.join(run.truth.path)).unwrap(),
    );
    let t: serde_json::Value =
        serde_json::from_slice(&fs::read(out.join("run/telemetry.json")).unwrap()).unwrap();
    let blocks = t["blocks"].as_array().unwrap();
    assert_eq!(blocks.len(), 1200);
    for key in ["render_margin_ns", "delivery_margin_ns"] {
        let min = blocks
            .iter()
            .map(|b| b[key].as_u64().unwrap())
            .min()
            .unwrap();
        assert!(min > 0);
        eprintln!("minimum {key} = {min}");
    }
}

#[test]
#[ignore = "host timing measurement, run alone in release mode"]
fn reference_control_admission() {
    use iqsim_contracts::control::{
        Action, Command, CommandHandler, ControlService, Envelope, Maneuver, Message, Parameter,
        Snapshot, VERSION,
    };
    // Drive the operator interface from delivered progress so admissions overlap
    // actual rendering and SigMF delivery. Keep the real durable journal.
    // Like the ROUTER adapter, hand every command already due to the runtime
    // in one batch rather than one per poll.
    struct Script(u64);
    impl ControlService for Script {
        fn poll(&mut self, handler: &dyn CommandHandler) -> Result<(), String> {
            let due = if self.0 == 0 {
                1
            } else {
                (handler.snapshot(false).delivered_blocks / 10 + 1).min(101)
            };
            if self.0 >= due {
                std::thread::sleep(Duration::from_millis(1));
                return Ok(());
            }
            let action = |n: u64| match n {
                0 => Action::Start {},
                50 => Action::Set {
                    target: "ssr_n".into(),
                    parameter: Parameter::FrequencyUhz(1_030_100_000_000_000),
                },
                100 => Action::Maneuver {
                    platform: "ac1".into(),
                    primitive: Maneuver::Turn {
                        heading_deg: 290.,
                        bank_deg: 10.,
                    },
                },
                _ if n.is_multiple_of(2) => Action::Set {
                    target: "ssr_n".into(),
                    parameter: Parameter::PowerW(900. + n as f64),
                },
                _ => Action::Set {
                    target: "ac1_xpdr".into(),
                    parameter: Parameter::Squawk(format!("{n:04o}")),
                },
            };
            let requests = (self.0..due)
                .map(|n| Envelope {
                    schema_version: VERSION,
                    client_session_id: "measure".into(),
                    id: n.to_string(),
                    body: Message::Command(Command {
                        requested_ps: 0,
                        action: action(n),
                    }),
                })
                .collect();
            handler.handle_batch(requests, &mut |_, m| {
                assert!(
                    matches!(&m, Message::Ack(a) if a.rejection.is_none()),
                    "{m:?}"
                );
                self.0 += 1;
                true
            });
            Ok(())
        }
        fn finish(&mut self, _: Snapshot) -> Result<(), String> {
            Ok(())
        }
    }

    let out = scratch("reference-control");
    let mut script = Script(0);
    iqsim_runtime::run_controlled(
        &example("reference_modeac.toml"),
        &out,
        RunOptions::with_threads(8),
        true,
        &mut script,
    )
    .unwrap();
    assert_eq!(script.0, 101);
    let t: serde_json::Value =
        serde_json::from_slice(&fs::read(out.join("run/telemetry.json")).unwrap()).unwrap();
    assert_eq!(t["blocks"].as_array().unwrap().len(), 1200);
    // Per command (wall latency) and per lock hold (one sync each, covering
    // the commands that were due together).
    let percentiles = |key: &str, skip: usize| {
        let mut ns: Vec<u64> = serde_json::from_value(t[key].clone()).unwrap();
        ns.drain(..skip); // Exclude Start.
        let n = ns.len();
        ns.sort_unstable();
        eprintln!(
            "{key} n={n} p50={} p99={} max={}",
            ns[n / 2],
            ns[(n * 99).div_ceil(100) - 1],
            ns[n - 1]
        );
        n
    };
    assert_eq!(percentiles("admission_ns", 1), 100);
    let holds = percentiles("admission_lock_ns", 1);
    eprintln!("journal_syncs={}", t["journal_syncs"]);
    assert!(holds <= 100);
    fs::remove_dir_all(out).unwrap();
}

#[test]
#[ignore = "host timing measurement, run alone in release mode"]
fn reference_control_flood() {
    use iqsim_contracts::control::{
        Action, Command, CommandHandler, ControlService, Envelope, Message, Parameter, Snapshot,
        VERSION,
    };
    // Commands as fast as admission accepts them, for most of the run: either
    // one request per poll (a synchronous client) or the adapter's full batch
    // of queued requests per poll (many clients, or a pipelined one).
    struct Flood {
        batch: u64,
        sent: u64,
        acks: u64,
    }
    impl ControlService for Flood {
        fn poll(&mut self, handler: &dyn CommandHandler) -> Result<(), String> {
            let n = if self.sent == 0 {
                1
            } else if handler.snapshot(false).delivered_blocks > 1100 {
                std::thread::sleep(Duration::from_millis(1));
                return Ok(());
            } else {
                self.batch
            };
            let requests = (self.sent..self.sent + n)
                .map(|k| Envelope {
                    schema_version: VERSION,
                    client_session_id: "flood".into(),
                    id: k.to_string(),
                    body: Message::Command(Command {
                        requested_ps: 0,
                        action: if k == 0 {
                            Action::Start {}
                        } else {
                            Action::Set {
                                target: "ssr_n".into(),
                                parameter: Parameter::PowerW(900. + (k % 50) as f64),
                            }
                        },
                    }),
                })
                .collect();
            self.sent += n;
            handler.handle_batch(requests, &mut |_, m| {
                assert!(
                    matches!(&m, Message::Ack(a) if a.rejection.is_none()),
                    "{m:?}"
                );
                self.acks += 1;
                true
            });
            Ok(())
        }
        fn finish(&mut self, _: Snapshot) -> Result<(), String> {
            Ok(())
        }
    }
    for batch in [1, 16] {
        let out = scratch(&format!("flood-{batch}"));
        let mut flood = Flood {
            batch,
            sent: 0,
            acks: 0,
        };
        iqsim_runtime::run_controlled(
            &example("reference_modeac.toml"),
            &out,
            RunOptions::with_threads(8),
            true,
            &mut flood,
        )
        .unwrap();
        assert_eq!(flood.acks, flood.sent);
        let t: serde_json::Value =
            serde_json::from_slice(&fs::read(out.join("run/telemetry.json")).unwrap()).unwrap();
        assert_eq!(t["blocks"].as_array().unwrap().len(), 1200);
        let mut holds: Vec<u64> = serde_json::from_value(t["admission_lock_ns"].clone()).unwrap();
        holds.sort_unstable();
        let min_margin = t["blocks"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|b| b["delivery_margin_ns"].as_u64())
            .min()
            .unwrap();
        eprintln!(
            "batch {batch}: commands={} syncs={} hold p50={} max={} min delivery margin={min_margin} ns",
            flood.sent,
            t["journal_syncs"],
            holds[holds.len() / 2],
            holds[holds.len() - 1],
        );
        fs::remove_dir_all(out).unwrap();
    }
}
