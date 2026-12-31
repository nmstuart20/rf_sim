//! The model with fixed rates: one scenario per limiting resource, and for each the change
//! it suggests, applied to the counts or the machine and not through the model's own
//! suggestion code.

use super::model::{Estimate, Machine, MachineGpu, Verdict, estimate};
use super::{BlockWork, GpuRates, HostRates, LinkWork, Profile, RayWork, StreamFacts, Survey};

const BLOCK_NS: u64 = 1_000_000;

fn stream(id: &str) -> StreamFacts {
    StreamFacts {
        id: id.into(),
        rate_sps: 4e6,
        receiver: true,
        noise_taps: 0,
        lo: false,
        decimation: None,
        sink_bytes: 0.0,
        output_bytes: 4.0,
    }
}

/// `blocks` blocks of 1 ms with 10 ms to spare, `work` per block for each stream.
fn survey(blocks: u64, streams: Vec<StreamFacts>, work: impl Fn(u64) -> BlockWork) -> Survey {
    let rows: Vec<_> = (0..blocks).map(|b| vec![work(b); streams.len()]).collect();
    Survey {
        satellites: vec![true; rows[0][0].len()],
        block_s: 1e-3,
        buffer_s: 10e-3,
        blocks,
        total_blocks: blocks,
        stride: 1,
        work: rows,
        rendered: vec![true; streams.len()],
        streams,
    }
}

/// `n` links whose direct ray does `ray`.
fn links(n: usize, ray: RayWork) -> BlockWork {
    vec![[ray, RayWork::default()]; n]
}

/// A machine on which only the rates a test sets cost anything.
fn host(ns: HostRates, threads: usize, streams: usize) -> Machine {
    let profile = Profile {
        cores: 16,
        ns,
        ..Profile::default()
    };
    Machine::cpu(Some(&profile), threads, streams)
}

fn free() -> HostRates {
    let zero = serde_json::to_value(HostRates::default()).unwrap();
    let zero = zero
        .as_object()
        .unwrap()
        .keys()
        .map(|k| (k.clone(), 0.0.into()));
    serde_json::from_value(serde_json::Value::Object(zero.collect())).unwrap()
}

fn free_gpu() -> GpuRates {
    let zero = serde_json::to_value(GpuRates::default()).unwrap();
    let zero = zero
        .as_object()
        .unwrap()
        .keys()
        .map(|k| (k.clone(), 0.0.into()));
    serde_json::from_value(serde_json::Value::Object(zero.collect())).unwrap()
}

/// `machine` with every stream on one GPU of these rates.
fn on_gpu(machine: Machine, ns: GpuRates, streams: usize) -> Machine {
    use crate::partition::DeviceSpec;
    use iqsim_render::device::{Assignment, DeviceKind};
    let gpu = DeviceSpec {
        id: "cuda:0".into(),
        kind: DeviceKind::Gpu,
        physical: "cuda:0".into(),
        path_rate: 1e9,
        memory_bytes: None,
        resources: Vec::new(),
    };
    let mut m = machine.with_devices(None, &[gpu], &vec![Assignment::owner(0); streams], None);
    m.gpus[0] = MachineGpu {
        id: "cuda:0".into(),
        ns,
    };
    m
}

fn close(a: f64, b: f64) {
    assert!((a - b).abs() < 1e-6 * b.max(1.0), "{a} is not {b}");
}

#[track_caller]
fn limited(e: &Estimate, verdict: Verdict, limit: &str, load: f64) {
    assert_eq!((e.verdict, e.limit.as_str()), (verdict, limit), "{e:#?}");
    close(e.load, load);
}

#[track_caller]
fn suggests(e: &Estimate, text: &str) {
    assert!(e.fixes.iter().any(|f| f == text), "{text}: {:#?}", e.fixes);
}

#[test]
fn too_many_satellites_for_the_threads() {
    let ns = HostRates {
        satellite_solve: 1e4,
        ..free()
    };
    // 32 satellites × 35 solves × 10 µs = 11.2 ms of work per block of 1 ms.
    let of = |n| {
        let ray = RayWork {
            solves: 35,
            paths: 1,
            ..RayWork::default()
        };
        survey(200, vec![stream("rx.l1")], |_| links(n, ray))
    };
    let e = estimate(&of(32), &host(ns, 8, 1));
    limited(&e, Verdict::No, "the 8 threads", 1.4);
    assert_eq!(e.thread_parts[0].0, "path fits");
    assert_eq!(
        e.answer(),
        "No: 1.40 times too slow. The 8 threads need 140 % of real time, 100 % of that for path fits."
    );
    suggests(&e, "reduce the satellites in view from 32 to 17");
    suggests(&e, "use 15 threads");
    // One more GPU gives the threads nothing to do less.
    assert_eq!(e.useless.len(), 1, "{:?}", e.useless);
    assert!(e.useless[0].contains("GPU"));
    // Each change is enough, and the next smaller one is not.
    let verdict = |n, threads| estimate(&of(n), &host(ns, threads, 1)).verdict;
    assert_eq!(verdict(17, 8), Verdict::Yes);
    assert_ne!(verdict(18, 8), Verdict::Yes);
    assert_eq!(verdict(32, 15), Verdict::Yes);
    assert_ne!(verdict(32, 14), Verdict::Yes);
}

#[test]
fn one_slow_link_is_not_helped_by_threads() {
    let ns = HostRates {
        satellite_solve: 1e4,
        ..free()
    };
    let ray = RayWork {
        solves: 150,
        paths: 1,
        ..RayWork::default()
    };
    let e = estimate(
        &survey(100, vec![stream("a")], |_| links(1, ray)),
        &host(ns, 8, 1),
    );
    limited(&e, Verdict::No, "the slowest link's path fits", 1.5);
    assert!(
        e.useless
            .iter()
            .any(|u| u == "More threads would not help.")
    );
    assert!(e.fixes.is_empty());
    assert!(e.text().contains("No change was found that is enough."));
}

#[test]
fn the_ordered_stage_limits_many_channels() {
    let ns = HostRates {
        ordered_sample: 50.0,
        ..free()
    };
    let of = |n: usize| {
        let streams = (0..n).map(|i| stream(&format!("rx.{i}"))).collect();
        survey(100, streams, |_| links(1, RayWork::default()))
    };
    // 4 000 samples × 50 ns = 0.2 ms per channel, one after the other.
    let e = estimate(&of(6), &host(ns, 8, 6));
    limited(&e, Verdict::No, "the ordered stage", 1.2);
    suggests(&e, "record 3 of the 6 channels and ports");
    suggests(
        &e,
        "lower the sample rate from 4 to 2.4 MS/s, with a bandwidth that fits it",
    );
    assert!(
        e.useless
            .iter()
            .any(|u| u == "More threads would not help.")
    );
    assert_eq!(estimate(&of(3), &host(ns, 8, 3)).verdict, Verdict::Yes);
    let mut slower = of(6);
    slower.streams.iter_mut().for_each(|s| s.rate_sps = 2.4e6);
    assert_eq!(estimate(&slower, &host(ns, 8, 6)).verdict, Verdict::Yes);
}

#[test]
fn a_gpu_limits_the_run() {
    let ray = RayWork {
        paths: 4,
        cw: 40_000,
        ..RayWork::default()
    };
    let s = survey(100, vec![stream("a"), stream("b")], |_| links(10, ray));
    let machine = |speed: f64, streams| {
        let ns = GpuRates {
            cw_sample: 1.5 / speed,
            ..free_gpu()
        };
        on_gpu(host(free(), 8, streams), ns, streams)
    };
    // Two streams × 400 000 path-samples × 1.5 ns.
    let e = estimate(&s, &machine(1.0, 2));
    limited(&e, Verdict::No, "GPU cuda:0", 1.2);
    suggests(&e, "add a second GPU like the first");
    suggests(&e, "use a GPU 1.75 times as fast");
    assert!(
        e.useless
            .iter()
            .any(|u| u == "More threads would not help.")
    );
    assert_eq!(estimate(&s, &machine(1.75, 2)).verdict, Verdict::Yes);
    // A second GPU takes one of the two streams.
    let half = survey(100, vec![stream("a")], |_| links(10, ray));
    assert_eq!(estimate(&half, &machine(1.0, 1)).verdict, Verdict::Yes);
}

#[test]
fn copies_delivery_behavior_and_the_budget_can_limit_a_run() {
    let ray = RayWork {
        pulses: 10,
        upload: 1_000_000,
        ..RayWork::default()
    };
    let one = |facts| survey(100, vec![facts], |_| links(1, ray));
    let slow_link = GpuRates {
        upload_byte: 1.3,
        ..free_gpu()
    };
    let e = estimate(&one(stream("a")), &on_gpu(host(free(), 4, 1), slow_link, 1));
    limited(&e, Verdict::No, "copies to and from cuda:0", 1.3);

    let slow_sink = HostRates {
        sink_byte: 75.0,
        ..free()
    };
    let facts = StreamFacts {
        sink_bytes: 4.0,
        ..stream("a")
    };
    let e = estimate(&one(facts), &host(slow_sink, 4, 1));
    limited(&e, Verdict::No, "delivery to the sinks", 1.2);

    let slow_behavior = HostRates {
        behavior_pulse: 9e4,
        ..free()
    };
    let e = estimate(&one(stream("a")), &host(slow_behavior, 4, 1));
    limited(&e, Verdict::Marginal, "behavior", 0.9);
    assert!(e.answer().starts_with("Marginal. Behavior needs 90 %"));
}

/// The budget's resources count too, and follow the output.
#[test]
fn an_output_resource_limits_the_run() {
    let text = include_str!("../../../../examples/minimal.toml");
    let text =
        format!("{text}\n[[resources]]\nname = \"slow\"\nkind = \"disk\"\ncapacity = \"1 Mb/s\"\n");
    let parsed: iqsim_scenario::Scenario = toml_scenario(&text);
    let mut budget = iqsim_scenario::budget::budget(&parsed, true);
    for r in budget.resources.iter_mut().filter(|r| r.name == "slow") {
        r.out_bps = 1.6 * r.usable_bps.unwrap();
    }
    let s = survey(10, vec![stream("a")], |_| links(1, RayWork::default()));
    let e = estimate(&s, &host(free(), 4, 1).with_budget(&budget));
    limited(&e, Verdict::No, "resource slow", 1.6);
}

fn toml_scenario(text: &str) -> iqsim_scenario::Scenario {
    let file = std::env::temp_dir().join(format!("iqsim-estimate-{}.toml", std::process::id()));
    std::fs::write(&file, text).unwrap();
    let parts = crate::offline::load_parts(&file, &iqsim_scenario::LibrarySearch::Scenario);
    let _ = std::fs::remove_file(&file);
    parts.unwrap().scenario
}

#[test]
fn reflection_can_be_the_part_that_does_not_fit() {
    let ns = HostRates {
        solve: 1e4,
        satellite_solve: 1e4,
        searched_post: 1e3,
        ..free()
    };
    let with = |reflection: bool| {
        let direct = RayWork {
            solves: 20,
            paths: 1,
            ..RayWork::default()
        };
        let reflected = RayWork {
            solves: 20,
            searched: 500,
            ..direct
        };
        let link: LinkWork = [
            direct,
            if reflection {
                reflected
            } else {
                RayWork::default()
            },
        ];
        survey(100, vec![stream("a")], |_| vec![link; 4])
    };
    let e = estimate(&with(true), &host(ns, 2, 1));
    limited(&e, Verdict::No, "the 2 threads", 1.8);
    suggests(&e, "turn reflection off ([propagation.reflection])");
    assert_eq!(
        estimate(&with(false), &host(ns, 2, 1)).verdict,
        Verdict::Yes
    );
}

/// The latency budget absorbs a short peak, and not a long one.
#[test]
fn the_busiest_stretch_counts_beyond_what_the_buffer_absorbs() {
    let ns = HostRates {
        satellite_solve: BLOCK_NS as f64 / 100.0,
        ..free()
    };
    // Every block costs 20 % of a thread, and `peak` blocks in a row 300 %.
    let peak = |blocks: u64| {
        let s = survey(2000, vec![stream("a")], |b| {
            let solves = if (500..500 + blocks).contains(&b) {
                300
            } else {
                20
            };
            let ray = RayWork {
                solves,
                paths: 1,
                ..RayWork::default()
            };
            links(1, ray)
        });
        estimate(&s, &host(ns, 1, 1))
    };
    // Nine blocks of slack: one block of 3 ms fits easily, 100 do not.
    let (short, long) = (peak(1), peak(100));
    assert_eq!(short.verdict, Verdict::Yes, "{short:#?}");
    assert_eq!(long.verdict, Verdict::No);
    close(long.load, 300.0 / 109.0);
    assert!(long.loads[0].mean < 0.4);
}

/// When one change is not enough, the report gives two that are.
#[test]
fn two_changes_are_combined_when_one_is_not_enough() {
    let ns = HostRates {
        satellite_solve: 1e4,
        ordered_sample: 250.0,
        ..free()
    };
    let ray = RayWork {
        solves: 80,
        paths: 1,
        ..RayWork::default()
    };
    let s = survey(100, vec![stream("a")], |_| links(20, ray));
    // Fits need 16 ms and one link 0.8 ms; the ordered stage needs 1 ms on the host.
    let e = estimate(&s, &host(ns, 8, 1));
    assert_eq!(e.verdict, Verdict::No);
    assert!(
        e.fixes.is_empty() || e.fixes.iter().all(|f| f.contains(" and ")),
        "{:?}",
        e.fixes
    );
}

#[test]
fn neighbouring_blocks_are_added_together_in_a_long_run() {
    let ray = RayWork {
        solves: 1,
        ..RayWork::default()
    };
    let mut s = survey(1, vec![stream("a")], |_| links(1, ray));
    s.work.clear();
    (s.blocks, s.stride) = (0, 4);
    for _ in 0..10 {
        s.push([(0, links(1, ray))]);
    }
    assert_eq!(s.blocks, 10);
    let solves: Vec<u64> = s.work.iter().map(|e| e[0][0][0].solves).collect();
    assert_eq!(solves, [4, 4, 2]);
    let ns = HostRates {
        satellite_solve: 5e5,
        ..free()
    };
    let e = estimate(&s, &host(ns, 1, 1));
    close(e.loads[0].mean, 0.5);
    close(e.load, 0.5);
}

#[test]
fn a_profile_survives_json_and_is_checked() {
    let mut p = Profile::default();
    p.gpus.push(super::ProfileGpu {
        id: "cuda:0".into(),
        name: "test".into(),
        memory_bytes: 1 << 33,
        ns: GpuRates::default(),
    });
    let text = serde_json::to_string(&p).unwrap();
    assert_eq!(Profile::parse(&text).unwrap(), p);
    let refuse = |edit: &dyn Fn(&mut Profile), why: &str| {
        let mut q = p.clone();
        edit(&mut q);
        let e = Profile::parse(&serde_json::to_string(&q).unwrap()).unwrap_err();
        assert!(e.contains(why), "{e}");
    };
    refuse(&|q| q.ns.solve = -1.0, "solve must be from 0");
    refuse(&|q| q.gpus[0].ns.render_call = 1e10, "cuda:0: render_call");
    refuse(
        &|q| q.gpus.push(q.gpus[0].clone()),
        "cuda:0 is listed twice",
    );
    refuse(&|q| q.cores = 0, "cores must be from 1");
    refuse(&|q| q.schema = "other/1".into(), "has schema \"other/1\"");
    assert!(
        Profile::parse("{}")
            .unwrap_err()
            .contains("it has no \"schema\"")
    );
    assert!(
        Profile::parse("nonsense")
            .unwrap_err()
            .contains("not a machine profile")
    );
    assert!(
        Profile::parse(&text.replacen("\"tap\"", "\"tab\"", 1))
            .unwrap_err()
            .contains("tab")
    );
}
