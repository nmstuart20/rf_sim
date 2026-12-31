//! `iqsim_runtime::dry_run` (prompt 18, contracts §21.3): regressions from the
//! prompt 18 review.

#![forbid(unsafe_code)]

use std::fs;
use std::path::{Path, PathBuf};

use iqsim_runtime::{DryRunOptions, dry_run};

fn workspace(relative: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(relative)
        .canonicalize()
        .unwrap()
}

/// Writes `text` as `<tag>.toml` in a fresh scratch directory.
fn scenario(tag: &str, text: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("iqsim-dry-run-{tag}-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    let path = dir.join(format!("{tag}.toml"));
    fs::write(&path, text).unwrap();
    path
}

fn minimal() -> String {
    fs::read_to_string(workspace("examples/minimal.toml")).unwrap()
}

/// An IQ-file emitter that starts after the run ends is fitted but never in a
/// work list: it is not visible and has no power, and the in-band silence is
/// reported.
#[test]
fn inactive_sampled_source_is_not_visible() {
    let text = fs::read_to_string(workspace("examples/iq_file.toml"))
        .unwrap()
        .replace(
            "path = \"iq/",
            &format!("path = \"{}/", workspace("examples/iq").display()),
        )
        .replace("start = \"0.5 ms\"", "start = \"20 ms\"");
    let path = scenario("late_iq", &text);
    let report = dry_run(&path, DryRunOptions::default()).unwrap();
    assert!(!report.links.is_empty());
    for l in &report.links {
        assert!(l.visible.is_empty(), "{l:?}");
        assert_eq!(l.peak_power_dbm, None);
        assert!(l.bins_dbm.iter().all(Option::is_none));
    }
    assert!(
        report
            .diagnostics
            .iter()
            .any(|d| d.message.contains("never reaches")),
        "{:?}",
        report.diagnostics
    );
    // On time, the same recording is visible.
    let text = text.replace("start = \"20 ms\"", "start = \"0.5 ms\"");
    let report = dry_run(&scenario("on_time_iq", &text), DryRunOptions::default()).unwrap();
    assert!(report.links.iter().all(|l| !l.visible.is_empty()));
}

/// Surveying a stream without sinks must not change latency admission: a budget
/// the run accepts is accepted by the dry run.
#[test]
fn survey_keeps_the_runs_latency_admission() {
    let text = minimal()
        .replace(
            "block = \"1 ms\"",
            "block = \"1 ms\"\nlatency_budget = \"1008 us\"",
        )
        .replace("sinks = [\"recording\"]", "sinks = []");
    let path = scenario("latency", &text);
    let out = path.with_extension("out");
    iqsim_runtime::run_offline(&path, &out, Default::default()).unwrap();
    let report = dry_run(&path, DryRunOptions::default()).unwrap();
    assert!(!report.has_errors());
    assert!(report.targets.iter().any(|t| t.stream == "rx.ch0"));
}

/// A stop-band CW emitter can still be rendered (attenuated): it is visible, far
/// below the passband level, and the warning does not claim nothing records it.
#[test]
fn stop_band_emitters_are_attenuated_not_unrecorded() {
    // The emitter's line only (not `center_frequency`).
    let text = minimal().replace("\nfrequency = \"1090 MHz\"", "\nfrequency = \"1096 MHz\"");
    let report = dry_run(&scenario("stopband", &text), DryRunOptions::default()).unwrap();
    assert_eq!(report.out_of_band, ["cw"]);
    for l in &report.links {
        assert_eq!(l.band, "stop");
    }
    let d = report
        .diagnostics
        .iter()
        .find(|d| d.message.contains("stop band of every"))
        .unwrap();
    assert!(d.message.contains("at least 80 dB down"), "{}", d.message);
    assert!(!d.message.contains("nothing records"));
}

/// Sub-millisecond runs keep their times, and a bin never exceeds the run.
#[test]
fn short_runs_and_huge_bins_report_exact_times() {
    let text = minimal()
        .replace("duration = \"10 ms\"", "duration = \"200 us\"")
        .replace("block = \"1 ms\"", "block = \"100 us\"");
    let path = scenario("short", &text);
    let report = dry_run(
        &path,
        DryRunOptions {
            bin_ps: Some(100_000_000),
            ..Default::default()
        },
    )
    .unwrap();
    let text = report.text();
    assert!(text.contains(": 0.0002 s, 2 blocks of 0.1 ms"), "{text}");
    assert!(text.contains("in 0.0001 s bins"), "{text}");
    assert!(text.contains("0–0.0002 s"), "{text}");
    // The largest bin is clamped to the run, without overflow.
    let report = dry_run(
        &path,
        DryRunOptions {
            bin_ps: Some(i64::MAX),
            ..Default::default()
        },
    )
    .unwrap();
    assert_eq!(report.bin_s, report.duration_s);
}

/// Prompt 21 (contracts §24.4): the dry run plans the scenario's `[[devices]]` and
/// puts their transfers in the resource graph. Whole channels go to devices first;
/// an undersized root fails the real-time budget, behind the link that fits.
#[test]
fn declared_devices_are_planned_and_their_transfers_budgeted() {
    let topology = |root: &str| {
        format!(
            "\n[[resources]]\nname = \"root\"\nkind = \"pcie\"\ncapacity = \"{root}\"\n\
             [[resources]]\nname = \"g0\"\nkind = \"pcie\"\ncapacity = \"16 GB/s\"\nvia = \"root\"\n\
             [[resources]]\nname = \"g1\"\nkind = \"pcie\"\ncapacity = \"16 GB/s\"\nvia = \"root\"\n\
             [[devices]]\nname = \"cuda:0\"\nresources = [\"g0\"]\n\
             [[devices]]\nname = \"cuda:1\"\nresources = [\"g1\"]\npath_rate = 1e9\n"
        )
    };
    let text = minimal()
        .replace("10 MS/s", "100 MS/s")
        .replace("8 MHz", "80 MHz")
        .replace("run_mode = \"offline\"", "run_mode = \"realtime\"")
        // Room for two 400 MB/s recordings on the disk: only PCIe is in question.
        .replace("capacity = \"400 MB/s\"", "capacity = \"4 GB/s\"");
    let realtime = DryRunOptions {
        realtime: Some(true),
        ..DryRunOptions::default()
    };
    let report = dry_run(
        &scenario("devices_fit", &(text.clone() + &topology("16 GB/s"))),
        realtime.clone(),
    )
    .unwrap();
    let plan = report.devices.as_ref().expect("a device plan");
    assert_eq!(plan.devices.len(), 2);
    assert_eq!(plan.devices[1].path_rate, 1e9);
    assert_eq!(plan.assignments.len(), 2);
    // One whole channel per GPU, each finalized where it renders: only output (and LO
    // phases, none here) crosses PCIe.
    let owners: Vec<&str> = plan
        .assignments
        .iter()
        .map(|a| a.finalizer.as_str())
        .collect();
    assert_eq!(owners, ["cuda:0", "cuda:1"]);
    assert_eq!(report.budget.transfers.len(), 2);
    for link in ["g0", "g1"] {
        assert_eq!(
            report
                .budget
                .resources
                .iter()
                .find(|r| r.name == link)
                .unwrap()
                .in_bps,
            3.2e9
        );
    }
    assert!(
        report
            .budget
            .transfers
            .iter()
            .all(|t| t.kind.name() == "output")
    );
    // 100 MS/s sc16 = 400 MB/s = 3.2 Gb/s back per stream.
    assert!(report.budget.transfers.iter().all(|t| t.in_bps == 3.2e9));
    assert!(!report.budget.overloaded());
    assert!(!report.diagnostics.iter().any(|d| d.is_error()));

    // 6.4 Gb/s of output through a 500 MB/s root (3.6 Gb/s usable): an error.
    let report = dry_run(
        &scenario("devices_over", &(text + &topology("500 MB/s"))),
        realtime,
    )
    .unwrap();
    assert!(report.budget.overloaded());
    let root = report
        .budget
        .resources
        .iter()
        .find(|r| r.name == "root")
        .unwrap();
    assert_eq!(root.in_bps, 6.4e9);
    assert!(
        report
            .diagnostics
            .iter()
            .any(|d| d.is_error() && d.message.contains("\"root\"")),
        "{:?}",
        report.diagnostics
    );
    // Without [[devices]] there is no plan.
    let report = dry_run(
        &scenario("devices_none", &minimal()),
        DryRunOptions::default(),
    )
    .unwrap();
    assert!(report.devices.is_none());
}
