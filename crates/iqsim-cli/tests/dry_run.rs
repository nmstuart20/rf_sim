//! Golden text output of `sim lint` and `sim dry-run` (prompt 18) for the reference
//! scenario, the minimal example and deliberately broken scenarios: an over-budget
//! sink, individually valid sinks overloading a shared NIC and a shared disk,
//! explicit fan-out copies, unknown capacity, and lint advisories. Every command
//! runs from the workspace root with a relative path, so the text holds no
//! machine-specific path.

#![forbid(unsafe_code)]

use std::path::{Path, PathBuf};
use std::process::Command;

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .unwrap()
}

/// `exit: N`, then stdout, then stderr (each under its own heading).
fn transcript(args: &[&str]) -> (i32, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_sim"))
        .current_dir(root())
        .args(args)
        .output()
        .expect("run sim");
    let code = output.status.code().unwrap_or(-1);
    let text = format!(
        "$ sim {}\nexit: {code}\n--- stdout ---\n{}--- stderr ---\n{}",
        args.join(" "),
        String::from_utf8(output.stdout).unwrap(),
        String::from_utf8(output.stderr).unwrap()
    );
    (code, text)
}

const FIXTURES: &str = "crates/iqsim-cli/tests/dry_run";

/// (fixture, expected exit of both `sim lint` and `sim dry-run`).
const CASES: [(&str, i32); 6] = [
    ("shared_nic", 1),
    ("over_budget_sink", 1),
    ("fan_out", 0),
    ("shared_disk", 0),
    ("unknown_capacity", 0),
    ("advisories", 0),
];

#[test]
fn broken_scenarios_match_their_golden_lint_and_dry_run_text() {
    for (name, code) in CASES {
        let path = format!("{FIXTURES}/{name}.toml");
        let (lint_code, lint) = transcript(&["lint", &path]);
        assert_eq!(lint_code, code, "{lint}");
        iqsim_testkit::assert_golden_text(&format!("cli/lint_{name}"), &lint);
        let (dry_code, dry) = transcript(&["dry-run", &path]);
        assert_eq!(dry_code, code, "{dry}");
        iqsim_testkit::assert_golden_text(&format!("cli/dry_run_{name}"), &dry);
    }
}

#[test]
fn examples_match_their_golden_dry_run_text() {
    for name in ["reference_modeac", "minimal"] {
        let (code, text) = transcript(&["dry-run", &format!("examples/{name}.toml")]);
        assert_eq!(code, 0, "{text}");
        iqsim_testkit::assert_golden_text(&format!("cli/dry_run_{name}"), &text);
    }
    let (code, text) = transcript(&["lint", "examples/reference_modeac.toml"]);
    assert_eq!(code, 0, "{text}");
    iqsim_testkit::assert_golden_text("cli/lint_reference_modeac", &text);
}

/// The same fan-out overload is a warning offline and an error in real time; the
/// override flags win over the file's `run_mode`.
#[test]
fn pacing_override_turns_an_offline_overload_into_an_error() {
    let path = format!("{FIXTURES}/fan_out.toml");
    let (code, text) = transcript(&["dry-run", "--realtime", &path]);
    assert_eq!(code, 1, "{text}");
    iqsim_testkit::assert_golden_text("cli/dry_run_fan_out_realtime", &text);
    let (code, text) = transcript(&["lint", "--realtime", &path]);
    assert_eq!(code, 1, "{text}");
    assert!(text.contains("error: resource \"gbe\" (nic) is over its real-time budget"));
    let shared = format!("{FIXTURES}/shared_nic.toml");
    let (code, text) = transcript(&["dry-run", "--offline", &shared]);
    assert_eq!(code, 0, "{text}");
    assert!(text.contains("warning: resource \"gbe\" (nic) is over its offline budget"));
}

/// A real-time run refuses a known overload before it opens a sink or writes output.
#[test]
fn realtime_run_refuses_a_known_overload() {
    let dir = std::env::temp_dir().join(format!("iqsim-dry-run-rt-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    let out = dir.join("out");
    let path = format!("{FIXTURES}/shared_nic.toml");
    let (code, text) = transcript(&["run", "--realtime", &path, "--out", out.to_str().unwrap()]);
    assert_eq!(code, 1, "{text}");
    assert!(
        text.contains("the output budget rejects real-time pacing")
            && text.contains("1.36 Gb/s needed outbound, 900 Mb/s usable"),
        "{text}"
    );
    assert!(!out.exists(), "nothing is written");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn json_report_has_every_section_and_counts() {
    let (code, text) = transcript(&["dry-run", "--json", "examples/reference_modeac.toml"]);
    assert_eq!(code, 0, "{text}");
    let json = text
        .split_once("--- stdout ---\n")
        .and_then(|(_, rest)| rest.split_once("--- stderr ---\n"))
        .unwrap()
        .0;
    let v: serde_json::Value = serde_json::from_str(json).unwrap();
    assert_eq!(v["schema"], "iqsim-dry-run/1");
    assert_eq!(v["pacing"], "offline");
    assert_eq!(v["blocks"], 1200);
    assert_eq!(v["targets"].as_array().unwrap().len(), 2);
    // 4 interrogators (with control channels) and 3 transponders, at 2 targets.
    assert_eq!(v["links"].as_array().unwrap().len(), 2 * 11);
    assert_eq!(v["terrain"]["status"], "smooth_earth");
    assert_eq!(v["budget"]["resources"][0]["status"], "ok");
    assert_eq!(v["errors"], 0);
    let downlink = v["links"]
        .as_array()
        .unwrap()
        .iter()
        .find(|l| l["emitter"] == "ac1_xpdr" && l["stream"] == "rx.downlink")
        .unwrap();
    assert_eq!(downlink["band"], "pass");
    assert!(downlink["peak_snr_db"].as_f64().unwrap() > 20.0);
    let uplink = v["links"]
        .as_array()
        .unwrap()
        .iter()
        .find(|l| l["emitter"] == "ac1_xpdr" && l["stream"] == "rx.uplink")
        .unwrap();
    assert_eq!(uplink["band"], "stop");
    // Rendered (its pulse edges' stop-band transients exceed ¼ LSB), but with no
    // narrowband level 60 MHz out.
    assert!(!uplink["visible"].as_array().unwrap().is_empty());
    assert!(uplink["peak_power_dbm"].is_null());
    for d in v["diagnostics"].as_array().unwrap() {
        assert!(d["location"]["line"].as_u64().unwrap() > 0);
        assert!(
            d["help"].is_string(),
            "every message says how to fix it: {d}"
        );
    }
}

/// Every lint and dry-run message of the fixtures (budget errors and warnings,
/// advisories) carries a location and a help line.
#[test]
fn every_message_is_actionable() {
    let runs = CASES.iter().flat_map(|(name, _)| {
        ["lint", "dry-run"].map(|command| (command, format!("{FIXTURES}/{name}.toml")))
    });
    for (command, path) in runs {
        let name = &path;
        let (_, text) = transcript(&[command, &path]);
        let lines: Vec<&str> = text.lines().collect();
        for (i, line) in lines.iter().enumerate() {
            let diagnostic = line.starts_with(&format!("{path}:"))
                && (line.contains(": error: ") || line.contains(": warning: "));
            if diagnostic {
                assert!(
                    lines[i + 1..]
                        .iter()
                        .take_while(
                            |l| !l.starts_with(&format!("{path}:")) || l.contains(": note: ")
                        )
                        .any(|l| l.starts_with("  = help: ")),
                    "{name}: no help for {line}"
                );
            }
        }
    }
}

/// A controlled real-time run refuses a known overload before it binds the
/// control endpoint (no IPC socket file appears).
#[test]
fn controlled_realtime_run_refuses_before_binding() {
    let dir = std::env::temp_dir().join(format!("iqsim-dry-run-ctl-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let socket = dir.join("ctl.sock");
    let out = dir.join("out");
    let path = format!("{FIXTURES}/shared_nic.toml");
    let (code, text) = transcript(&[
        "run",
        "--realtime",
        &path,
        "--out",
        out.to_str().unwrap(),
        "--control",
        &format!("ipc://{}", socket.display()),
    ]);
    assert_eq!(code, 1, "{text}");
    assert!(
        text.contains("the output budget rejects real-time pacing"),
        "{text}"
    );
    assert!(!socket.exists() && !out.exists());
    let _ = std::fs::remove_dir_all(&dir);
}

/// `--json` prints one JSON object even when the scenario fails to load, and a
/// lint error carries a help line.
#[test]
fn failures_are_json_and_lint_errors_have_help() {
    let dir = std::env::temp_dir().join(format!("iqsim-dry-run-bad-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let text = std::fs::read_to_string(root().join(FIXTURES).join("shared_disk.toml"))
        .unwrap()
        .replace(
            "capacity = \"100 MB/s\"",
            "capacity = \"100 MB/s\"\nheadroom = 0.95",
        );
    let bad = dir.join("bad.toml");
    std::fs::write(&bad, text).unwrap();
    let bad = bad.to_str().unwrap();
    let (code, out) = transcript(&["dry-run", "--json", bad]);
    assert_eq!(code, 1, "{out}");
    let json = out
        .split_once("--- stdout ---\n")
        .and_then(|(_, rest)| rest.split_once("--- stderr ---\n"))
        .unwrap()
        .0;
    let v: serde_json::Value = serde_json::from_str(json).unwrap();
    assert_eq!(v["failed"], true);
    assert!(
        v["error"]
            .as_str()
            .unwrap()
            .contains("headroom must be a fraction")
    );
    let (code, out) = transcript(&["lint", bad]);
    assert_eq!(code, 1, "{out}");
    assert!(out.contains("headroom must be a fraction"), "{out}");
    assert!(out.contains("  = help: write it as a fraction"), "{out}");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn lint_and_dry_run_admit_the_same_device_traffic() {
    let dir = std::env::temp_dir().join(format!("iqsim-device-lint-{}", std::process::id()));
    std::fs::create_dir(&dir).unwrap();
    let path = dir.join("devices.toml");
    let file = path.to_str().unwrap();
    let base = include_str!("../../../examples/minimal.toml")
        .replace("10 MS/s", "100 MS/s")
        .replace("8 MHz", "80 MHz")
        .replace("400 MB/s", "4 GB/s");
    std::fs::write(
        &path,
        format!(
            r#"{base}
[[resources]]
name = "root"
kind = "pcie"
capacity = "500 MB/s"

[[devices]]
name = "cuda:0"
resources = ["root"]
"#
        ),
    )
    .unwrap();
    for cmd in ["lint", "dry-run"] {
        let (code, text) = transcript(&[cmd, "--realtime", file]);
        assert_eq!(code, 1, "{text}");
        assert!(
            text.contains("root") && text.contains("cuda:0 output"),
            "{text}"
        );
    }
    std::fs::write(&path, format!("{base}\n[[devices]]\nname = \"cuda:0\"\n")).unwrap();
    for cmd in ["lint", "dry-run"] {
        let (code, text) = transcript(&[cmd, "--realtime", file]);
        assert_eq!(code, 0, "{text}");
        assert!(
            text.contains("cuda:0 output") && text.contains("unverified") && text.contains("PCIe"),
            "{text}"
        );
    }
    let output = dir.join("recorded");
    std::fs::write(&path, base.replace("4 GB/s", "500 MB/s")).unwrap();
    let (code, text) = transcript(&[
        "run",
        "--offline",
        file,
        "--out",
        output.to_str().unwrap(),
        "--backend",
        "cpu",
    ]);
    assert_eq!(code, 0, "{text}");
    assert!(
        text.contains("warning: resource")
            && text.contains("scratch_disk")
            && text.contains("1.78 × real time"),
        "{text}"
    );
    std::fs::remove_dir_all(dir).unwrap();
}

/// `sim dry-run` with terrain (prompt 22): a synthetic DTED Level 1 cell the test
/// writes, the minimal example over it, and a platform outside coverage. The run
/// happens in a scratch directory with relative paths, so the text holds no
/// machine-specific path.
#[test]
fn terrain_coverage_is_reported() {
    use iqsim_terrain::synth::{DtedSpec, dted_bytes};
    let dir = std::env::temp_dir().join(format!("iqsim-cli-terrain-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(dir.join("terrain/w078")).unwrap();
    std::fs::write(
        dir.join("terrain/w078/n38.dt1"),
        dted_bytes(&DtedSpec::new(1, 38, -78), |lat, lon| {
            Some((100.0 + 40.0 * (lat - 38.0) + 25.0 * (lon + 78.0)) as i16)
        }),
    )
    .unwrap();
    let minimal = std::fs::read_to_string(root().join("examples/minimal.toml")).unwrap();
    let scenario = format!(
        "{minimal}\n[terrain]\npath = \"terrain\"\n\n[[platforms]]\nname = \"far\"\nposition = {{ lat = 40.5, lon = -77.0, alt = \"300 m MSL\" }}\n"
    );
    std::fs::write(dir.join("terrain.toml"), scenario).unwrap();
    let run = |args: &[&str]| {
        let output = Command::new(env!("CARGO_BIN_EXE_sim"))
            .current_dir(&dir)
            .args(args)
            .output()
            .expect("run sim");
        (
            output.status.code().unwrap_or(-1),
            format!(
                "$ sim {}\nexit: {}\n--- stdout ---\n{}--- stderr ---\n{}",
                args.join(" "),
                output.status.code().unwrap_or(-1),
                String::from_utf8(output.stdout).unwrap(),
                String::from_utf8(output.stderr).unwrap()
            ),
        )
    };
    let (code, text) = run(&["dry-run", "terrain.toml"]);
    assert_eq!(code, 0, "{text}");
    iqsim_testkit::assert_golden_text("cli/dry_run_terrain", &text);
    let (code, text) = run(&["dry-run", "--json", "terrain.toml"]);
    assert_eq!(code, 0, "{text}");
    let json = text
        .split_once("--- stdout ---\n")
        .and_then(|(_, rest)| rest.split_once("--- stderr ---\n"))
        .unwrap()
        .0;
    let v: serde_json::Value = serde_json::from_str(json).unwrap();
    let t = &v["terrain"];
    assert_eq!(t["status"], "loaded");
    assert_eq!(t["source"], "terrain");
    assert_eq!(t["formats"], serde_json::json!(["dted1"]));
    assert_eq!(t["tiles"][0]["rel_path"], "w078/n38.dt1");
    let platforms = t["platforms"].as_array().unwrap();
    let far = platforms.iter().find(|p| p["platform"] == "far").unwrap();
    assert_eq!(far["covered"], 0);
    assert_eq!(far["outside"], far["samples"]);
    let beacon = platforms
        .iter()
        .find(|p| p["platform"] == "beacon")
        .unwrap();
    assert_eq!(beacon["covered"], beacon["samples"]);
    assert!(
        v["diagnostics"]
            .as_array()
            .unwrap()
            .iter()
            .any(|d| d["message"]
                .as_str()
                .unwrap()
                .contains("\"far\" is outside terrain coverage")),
        "{json}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn propagation_lint_checks_the_material_and_runs() {
    use std::fs;
    let dir = std::env::temp_dir().join(format!("iqsim-ground-lint-{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir(&dir).unwrap();
    let path = dir.join("scenario.toml");
    let file = path.to_str().unwrap();
    let base = include_str!("../../../examples/minimal.toml");
    let scenario = format!("{base}\n[propagation.reflection]\ntable = {{ path = 'soil.json' }}\n");
    fs::write(&path, &scenario).unwrap();
    let table = dir.join("soil.json");
    let data = r#"{"format":"iqsim-ground/1","rows":[{"frequency":"1090 MHz","epsilon_r":4,"sigma_s_m":0.01}]}"#;
    for (bytes, message) in [
        ("{}".to_owned(), "missing field"),
        (data.replace("1090", "1091"), "does not cover"),
    ] {
        fs::write(&table, bytes).unwrap();
        let (code, text) = transcript(&["lint", file]);
        assert_eq!(code, 1, "{text}");
        assert!(text.contains(message) && text.contains("help:"), "{text}");
        let (code, text) = transcript(&["dry-run", file]);
        assert_eq!(code, 1, "{text}");
        assert!(text.contains(message), "{text}");
    }
    fs::write(table, data).unwrap();
    for devices in ["", "[[devices]]\nname='cpu'\n"] {
        fs::write(&path, format!("{scenario}{devices}")).unwrap();
        let (code, text) = transcript(&["lint", file]);
        assert_eq!(code, 0, "{text}");
        assert!(!text.contains("validation only"), "{text}");
    }
    let out = dir.join("out");
    for args in [
        vec!["dry-run", file],
        vec!["run", "--offline", file, "--out", out.to_str().unwrap()],
    ] {
        let (code, text) = transcript(&args);
        assert_eq!(code, 0, "{text}");
        assert!(!text.contains("validation only"), "{text}");
    }
    assert!(out.join("run/manifest.json").exists());
    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn propagation_reports_match_truth_and_keep_consumer_metadata_unchanged() {
    use serde_json::Value;
    use std::fs;
    let dir = std::env::temp_dir().join(format!("iqsim-path-report-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let path = dir.join("case.toml");
    let file = path.to_str().unwrap();
    fs::write(
        &path,
        format!(
            "{}\n[propagation]\nitm = true\n",
            include_str!("../../../examples/minimal.toml")
        ),
    )
    .unwrap();
    let (code, error) = transcript(&["lint", file]);
    assert_eq!(code, 1, "{error}");
    assert!(error.contains("itm"));
    let mut metadata = None;
    for (tag, lon, settings) in [
        ("off", 0.01, ""),
        ("clear", 0.01, "[propagation]"),
        ("bounce", 0.01, "[propagation.reflection]"),
        ("masked", 0.6, "[propagation.reflection]"),
    ] {
        let mut sites = [-lon, 0.0].into_iter();
        let base = include_str!("../../../examples/minimal.toml")
            .lines()
            .map(|line| {
                if line.starts_with("position =") {
                    let x = sites.next().unwrap();
                    format!(
                        "position = {{ lat = 0.0, lon = {x:?}, alt = \"{} m MSL\" }}",
                        if x == 0.0 { 25 } else { 10 }
                    )
                } else {
                    line.replace("10 ms", "2 ms")
                }
            })
            .collect::<Vec<_>>()
            .join("\n");
        fs::write(&path, format!("{base}\n{settings}\n")).unwrap();
        let out = dir.join(tag);
        let (code, msg) = transcript(&["run", "--offline", file, "--out", out.to_str().unwrap()]);
        assert_eq!(code, 0, "{msg}");
        let files = [
            "knowledge.json",
            "recording/rx.ch0.sigmf-meta",
            "port_recording/port.sigmf-meta",
        ]
        .map(|f| fs::read_to_string(out.join("consumer").join(f)).unwrap());
        assert_eq!(&files, metadata.get_or_insert_with(|| files.clone()));
        if tag == "off" {
            continue;
        }
        let (code, text) = transcript(&["dry-run", file]);
        assert_eq!(code, 0, "{text}");
        let masked = tag == "masked";
        let bounce = tag == "bounce";
        assert!(text.contains(if masked { "obstructed" } else { "clear" }));
        assert!(text.contains(if masked {
            "absent"
        } else if bounce {
            "3715.065"
        } else {
            "disabled"
        }));
        for label in [
            "diffraction dB",
            "strongest kept ray",
            "reflection_switch",
            "los_crossing",
        ] {
            assert!(text.contains(label), "{text}");
        }
        assert!(!text.contains("free space") && !text.contains("ITM"));
        let args = ["dry-run", "--json", file];
        let (code, json) = transcript(&args);
        assert_eq!(code, 0, "{json}");
        assert_eq!(transcript(&args).1, json);
        let report: Value = serde_json::from_str(
            json.split_once("--- stdout ---\n")
                .unwrap()
                .1
                .split_once("--- stderr ---")
                .unwrap()
                .0,
        )
        .unwrap();
        let truth: Value =
            serde_json::from_slice(&fs::read(out.join("run/truth.json")).unwrap()).unwrap();
        assert_eq!(truth["truth_schema_version"], 5);
        for record in [&report, &truth] {
            assert!(!record.to_string().to_lowercase().contains("\"itm"));
        }
        assert_eq!(report["links"].as_array().unwrap().len(), 2);
        assert_eq!(truth["links"].as_array().unwrap().len(), 2);
        for (link, actual) in report["links"]
            .as_array()
            .unwrap()
            .iter()
            .zip(truth["links"].as_array().unwrap())
        {
            let prop = &link["propagation"];
            assert_eq!(prop["power_basis"], "strongest_kept_ray");
            assert_eq!(prop["observations"], actual["path_observations"]);
            let first = &prop["observations"][0];
            assert_eq!(first["obstructed"], masked);
            assert_eq!(actual["obstructed"], masked);
            assert_eq!(first["direct_delay_s"], actual["delay_s"]);
            assert_eq!(first["diffraction_loss_db"], actual["diffraction_loss_db"]);
            let loss = first["diffraction_loss_db"].as_f64().unwrap();
            assert!((loss - if masked { 28.056 } else { 0.0 }).abs() < 0.001);
            let power = actual["power_at_target_w"].as_f64().unwrap();
            // 1 W, isotropic, on centre. 10^(-28.056/10) = 0.0015646.
            let range = actual["range_m"].as_f64().unwrap();
            let friis = 299_792_458.0 / (1.09e9 * 4.0 * core::f64::consts::PI * range);
            let expected = friis * friis * if masked { 0.0015646 } else { 1.0 };
            assert!((power / expected - 1.0).abs() < 0.001);
            assert_eq!(actual["reflected"].is_object(), bounce);
            assert_eq!(first["reflected_delay_s"], actual["reflected"]["delay_s"]);
            assert_eq!(link["fit"]["path_blocks"], if bounce { 4 } else { 2 });
            if bounce {
                assert_eq!(actual["reflected_geometry_fit"]["blocks"], 2);
                assert_eq!(prop["reflected_fit"]["segments"], 2);
                assert!(actual["reflected"]["excess_delay_s"].as_f64().unwrap() > 0.0);
            }
        }
        if bounce {
            assert!(report["links"][0]["peak_dbfs"].as_f64().unwrap() < 0.0);
            assert!(
                report["targets"][0]["aggregate_peak_dbfs"]
                    .as_f64()
                    .unwrap()
                    > 0.0
            );
        }
    }
    fs::remove_dir_all(dir).unwrap();
}
