//! Replay bundles (prompt 19, contracts §22): a run with exactly the inputs it permits,
//! replayed after the original files are gone and from a moved bundle, with every kind
//! of recorded input (pattern grid, airframe, geoid, IQ recording, library items) and
//! with `.` and `..` in authored paths; tampered bundles and unbundleable runs are
//! rejected.

#![forbid(unsafe_code)]

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};

use iqsim_runtime::bundle::{BundleIndex, BundleRole};
use iqsim_runtime::{
    RunError, RunOptions, replay_bundle, run_offline, verify_bundle, write_bundle,
};

fn workspace_file(relative: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(relative)
}

fn scratch(tag: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let dir = std::env::temp_dir().join(format!(
        "iqsim-bundle-{}-{tag}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir.canonicalize().unwrap()
}

fn copy_dir(from: &Path, to: &Path) {
    fs::create_dir_all(to).unwrap();
    for e in fs::read_dir(from).unwrap() {
        let e = e.unwrap();
        let target = to.join(e.file_name());
        if e.file_type().unwrap().is_dir() {
            copy_dir(&e.path(), &target);
        } else {
            fs::copy(e.path(), target).unwrap();
        }
    }
}

fn opts() -> RunOptions {
    RunOptions::with_threads(2)
}

/// A coarse, smooth pattern grid.
fn pattern() -> String {
    let thetas = [0, 45, 90, 135, 180];
    let phis = [0, 90, 180, 270];
    let mut out = String::from("iqsim-pattern v1\ntheta");
    for t in thetas {
        out.push_str(&format!(" {t}"));
    }
    out.push_str("\nphi");
    for p in phis {
        out.push_str(&format!(" {p}"));
    }
    out.push('\n');
    for t in thetas {
        for p in phis {
            let a = 0.5 + f64::from(t) / 400.0;
            out.push_str(&format!("{t} {p} {a} 0 0 0.25\n"));
        }
    }
    out
}

/// A small GeographicLib PGM geoid grid.
fn pgm() -> Vec<u8> {
    let width = 144;
    let height = width / 2 + 1;
    let mut out =
        format!("P5\n# Offset -40\n# Scale 0.002\n{width} {height}\n65535\n").into_bytes();
    for i in 0..height {
        for j in 0..width {
            let v = (20_000 + 7 * i * j + 113 * j + 251 * i) % 40_000;
            out.extend_from_slice(&(v as u16).to_be_bytes());
        }
    }
    out
}

/// `examples/minimal.toml`, 1 ms long, in `<src>/scen/`, with a pattern grid through
/// `..`, an airframe file through `.` and a geoid grid; and `examples/iq_file.toml` in
/// `<src>/` with its recording. Returns the two scenario paths.
fn inputs(src: &Path) -> (PathBuf, PathBuf) {
    let scen = src.join("scen");
    let shared = src.join("shared");
    fs::create_dir_all(&scen).unwrap();
    fs::create_dir_all(shared.join("geoid")).unwrap();
    fs::write(shared.join("mast.pattern"), pattern()).unwrap();
    fs::write(shared.join("geoid/g.pgm"), pgm()).unwrap();
    fs::write(
        scen.join("shelter.toml"),
        "fuselage = { radius = \"1 m\", front = { x = \"40 m\", z = \"-1 m\" }, back = { x = \"35 m\", z = \"-1 m\" } }\n",
    )
    .unwrap();
    let base = fs::read_to_string(workspace_file("examples/minimal.toml"))
        .unwrap()
        .replace("duration = \"10 ms\"", "duration = \"1 ms\"");
    let mast = "mounts = [{ name = \"mast\", antenna = \"isotropic\" }]";
    assert!(base.contains(mast));
    let text = base.replace(
        mast,
        "mounts = [{ name = \"mast\", antenna = \"measured\", lever_arm = { z = \"-10 m\" } }]\n\
         airframe = { path = \"./shelter.toml\" }",
    );
    let text = format!(
        "{text}\n[world]\ngeoid = {{ path = \"../shared/geoid/g.pgm\" }}\n\n\
         [[antennas]]\nname = \"measured\"\nkind = \"grid\"\npath = \"../shared/mast.pattern\"\n"
    );
    let files = scen.join("s.toml");
    fs::write(&files, text).unwrap();
    copy_dir(&workspace_file("examples/iq"), &src.join("iq"));
    let iq = src.join("iq_file.toml");
    fs::copy(workspace_file("examples/iq_file.toml"), &iq).unwrap();
    (files, iq)
}

fn roles(index: &BundleIndex, role: BundleRole) -> Vec<String> {
    index
        .files
        .iter()
        .filter(|f| f.role == role)
        .map(|f| f.logical_name.clone())
        .collect()
}

fn expect_bundle_error(result: Result<impl std::fmt::Debug, RunError>, needle: &str) {
    match result {
        Err(RunError::Replay(msg)) => assert!(msg.contains(needle), "{needle}: {msg}"),
        // Refused by the bundle's input policy while the scenario resolves.
        Err(RunError::Resolve(e)) => assert!(e.0.contains(needle), "{needle}: {}", e.0),
        other => panic!("expected a bundle rejection containing {needle:?}, got {other:?}"),
    }
}

/// Every recorded input kind relocates: the bundles replay after the scenario, its
/// inputs and the run directories are deleted, and again after the bundle is moved.
#[test]
fn bundles_replay_after_the_original_inputs_are_gone() {
    let dir = scratch("relocate");
    let src = dir.join("src");
    let (files, iq) = inputs(&src);
    let mut bundles = Vec::new();
    for (name, scenario) in [("files", &files), ("iq", &iq)] {
        let out = dir.join("runs").join(name);
        let m = run_offline(scenario, &out, opts()).unwrap();
        let bundle = dir.join("bundles").join(name);
        let report = write_bundle(&out.join("run/manifest.json"), &bundle).unwrap();
        assert_eq!(
            report.index.manifest_deterministic_sha256,
            m.deterministic_sha256()
        );
        assert_eq!(roles(&report.index, BundleRole::Manifest), ["manifest"]);
        assert_eq!(roles(&report.index, BundleRole::Scenario), ["scenario"]);
        assert!(roles(&report.index, BundleRole::EventLog).is_empty());
        let assets = roles(&report.index, BundleRole::Asset);
        match name {
            "files" => {
                assert_eq!(report.index.recorded_root, src.display().to_string());
                assert_eq!(report.index.scenario, "files/scen/s.toml");
                assert_eq!(assets.len(), 3, "{assets:?}");
                for path in [
                    "files/shared/mast.pattern",
                    "files/shared/geoid/g.pgm",
                    "files/scen/shelter.toml",
                ] {
                    assert!(report.index.files.iter().any(|f| f.path == path), "{path}");
                }
            }
            _ => {
                assert_eq!(assets, ["recording.data", "recording.meta"]);
                assert_eq!(report.index.scenario, "files/iq_file.toml");
            }
        }
        // `bundle.json` is the index the report returned, byte for byte stable.
        let (index, _) = verify_bundle(&bundle).unwrap();
        assert_eq!(index, report.index);
        bundles.push((bundle, m.deterministic_sha256()));
    }
    fs::remove_dir_all(&src).unwrap();
    fs::remove_dir_all(dir.join("runs")).unwrap();
    for (bundle, sha) in &bundles {
        let r = replay_bundle(bundle, RunOptions::with_threads(1)).unwrap();
        assert_eq!(&r.deterministic_sha256, sha);
        assert_eq!(r.outputs_matched, 2);
    }
    // A bundle is relocatable: move it and replay again.
    let moved = dir.join("elsewhere/deeper");
    fs::create_dir_all(moved.parent().unwrap()).unwrap();
    fs::rename(&bundles[0].0, &moved).unwrap();
    replay_bundle(&moved, RunOptions::with_threads(3)).unwrap();
    fs::remove_dir_all(dir).unwrap();
}

/// Library items travel in the bundle's `library/` root and are taken only from there.
#[test]
fn library_items_travel_in_the_bundle() {
    let dir = scratch("library");
    let lib = dir.join("lib");
    copy_dir(&workspace_file("library"), &lib);
    let scenario = dir.join("scenario.toml");
    fs::write(
        &scenario,
        r#"schema_version = 1
epoch = 2026-06-01T09:00:00Z
seed = 3
run_mode = "offline"

[metadata]
name = "bundle_library"

[library]
paths = ["lib"]

[render]
duration = "5 ms"

[[platforms]]
name = "radar_site"
template = "ssr_site"
position = { lat = 52.0, lon = 0.0, alt = "30 m MSL" }

[[platforms]]
name = "rx_site"
position = { lat = 51.91, lon = 0.0, alt = "20 m MSL" }

[[emitters]]
name = "radar"
platform = "radar_site"
preset = "ssr_terminal"

[[receivers]]
name = "rx"
platform = "rx_site"
profile = "dual_1030_1090"

[[receivers.channels]]
name = "uplink"
sinks = ["recording"]

[[receivers.channels]]
name = "downlink"
sinks = ["recording"]

[[sinks]]
name = "recording"
kind = "sigmf"
"#,
    )
    .unwrap();
    let out = dir.join("out");
    run_offline(&scenario, &out, opts()).unwrap();
    let bundle = dir.join("bundle");
    let report = write_bundle(&out.join("run/manifest.json"), &bundle).unwrap();
    let items = roles(&report.index, BundleRole::LibraryItem);
    assert_eq!(
        items,
        [
            "antennas/lva_control",
            "antennas/lva_sum",
            "emitters/ssr_terminal",
            "platforms/ssr_site",
            "receivers/dual_1030_1090",
        ]
    );
    assert!(bundle.join("library/platforms/ssr_site.toml").is_file());
    // The library and the scenario are gone; a changed library would not matter either.
    fs::remove_dir_all(&lib).unwrap();
    fs::remove_dir_all(&out).unwrap();
    fs::remove_file(&scenario).unwrap();
    replay_bundle(&bundle, RunOptions::with_threads(1)).unwrap();
    // A changed item inside the bundle is rejected.
    let item = bundle.join("library/emitters/ssr_terminal.toml");
    let mut text = fs::read_to_string(&item).unwrap();
    text.push_str("# edited\n");
    fs::write(&item, text).unwrap();
    expect_bundle_error(
        replay_bundle(&bundle, opts()),
        "library/emitters/ssr_terminal.toml",
    );
    fs::remove_dir_all(dir).unwrap();
}

/// A minimal run and its bundle, for the rejection tests.
fn minimal_bundle(tag: &str) -> (PathBuf, PathBuf, PathBuf) {
    let dir = scratch(tag);
    let src = dir.join("src");
    let (files, _) = inputs(&src);
    let out = dir.join("out");
    run_offline(&files, &out, opts()).unwrap();
    let bundle = dir.join("bundle");
    write_bundle(&out.join("run/manifest.json"), &bundle).unwrap();
    (dir, out, bundle)
}

/// Changed bytes, a path out of the bundle, a link out of it and a substituted
/// manifest are all rejected before rendering.
#[test]
fn tampered_bundles_are_rejected() {
    let (dir, _, bundle) = minimal_bundle("tamper");
    let original = fs::read(bundle.join("bundle.json")).unwrap();
    let index: serde_json::Value = serde_json::from_slice(&original).unwrap();
    let restore = || fs::write(bundle.join("bundle.json"), &original).unwrap();

    // Changed asset bytes.
    let asset = bundle.join("files/shared/mast.pattern");
    let bytes = fs::read(&asset).unwrap();
    fs::write(&asset, format!("{}# x\n", String::from_utf8_lossy(&bytes))).unwrap();
    expect_bundle_error(replay_bundle(&bundle, opts()), "files/shared/mast.pattern");
    fs::write(&asset, &bytes).unwrap();

    // A changed asset whose index entry was updated to match still fails: replay checks
    // the manifest's own record.
    let edited = format!("{}# x\n", String::from_utf8_lossy(&bytes));
    fs::write(&asset, &edited).unwrap();
    let mut forged = index.clone();
    for f in forged["files"].as_array_mut().unwrap() {
        if f["path"] == "files/shared/mast.pattern" {
            f["byte_len"] = edited.len().into();
            f["sha256"] = iqsim_contracts::sha256_hex(edited.as_bytes()).into();
        }
    }
    fs::write(bundle.join("bundle.json"), forged.to_string()).unwrap();
    expect_bundle_error(
        replay_bundle(&bundle, opts()),
        "files/shared/mast.pattern differs from the manifest's record",
    );
    fs::write(&asset, &bytes).unwrap();
    restore();

    // An index entry that climbs out of the bundle.
    let mut forged = index.clone();
    forged["files"][1]["path"] = "../outside".into();
    fs::write(bundle.join("bundle.json"), forged.to_string()).unwrap();
    expect_bundle_error(verify_bundle(&bundle), "not a plain relative path");
    restore();

    // A bundled file that links out of the bundle, even with the right bytes.
    let outside = dir.join("outside.pattern");
    fs::write(&outside, &bytes).unwrap();
    fs::remove_file(&asset).unwrap();
    std::os::unix::fs::symlink(&outside, &asset).unwrap();
    expect_bundle_error(verify_bundle(&bundle), "symbolic link or special file");
    fs::remove_file(&asset).unwrap();
    fs::write(&asset, &bytes).unwrap();

    // A substituted manifest (index hash updated) differs from the index's identity.
    let manifest = bundle.join("run/manifest.json");
    let m_bytes = fs::read(&manifest).unwrap();
    let mut m: serde_json::Value = serde_json::from_slice(&m_bytes).unwrap();
    m["seed"] = 999.into();
    let new = m.to_string();
    fs::write(&manifest, &new).unwrap();
    let mut forged = index.clone();
    forged["files"][0]["byte_len"] = new.len().into();
    forged["files"][0]["sha256"] = iqsim_contracts::sha256_hex(new.as_bytes()).into();
    fs::write(bundle.join("bundle.json"), forged.to_string()).unwrap();
    assert!(replay_bundle(&bundle, opts()).is_err());
    fs::write(&manifest, &m_bytes).unwrap();
    restore();

    // An unknown format and an unknown field.
    let mut forged = index.clone();
    forged["format"] = "iqsim-replay-bundle/0".into();
    fs::write(bundle.join("bundle.json"), forged.to_string()).unwrap();
    expect_bundle_error(verify_bundle(&bundle), "format");
    let mut forged = index.clone();
    forged["extra"] = 1.into();
    fs::write(bundle.join("bundle.json"), forged.to_string()).unwrap();
    expect_bundle_error(verify_bundle(&bundle), "unknown field");
    restore();

    // Restored, it replays.
    replay_bundle(&bundle, opts()).unwrap();
    fs::remove_dir_all(dir).unwrap();
}

/// `write_bundle` refuses an output directory with files in it, an input that changed
/// since the run, and a run that would not resolve inside the bundle (an input reached
/// through a symbolic link).
#[test]
fn unbundleable_runs_are_refused() {
    let (dir, out, bundle) = minimal_bundle("refuse");
    let manifest = out.join("run/manifest.json");
    expect_bundle_error(write_bundle(&manifest, &bundle), "not empty");

    let asset = dir.join("src/shared/mast.pattern");
    let bytes = fs::read(&asset).unwrap();
    fs::write(&asset, b"changed").unwrap();
    expect_bundle_error(
        write_bundle(&manifest, &dir.join("b2")),
        "changed since the run",
    );
    fs::write(&asset, &bytes).unwrap();
    write_bundle(&manifest, &dir.join("b3")).unwrap();

    // The IQ recording is reached through a linked directory: its recorded (canonical)
    // path is the link target, so the scenario's relative reference cannot resolve in
    // the bundle. Found at bundle time, not on the air-gapped machine.
    let real = dir.join("real");
    copy_dir(&workspace_file("examples/iq"), &real.join("iq"));
    let scen = dir.join("linked");
    fs::create_dir_all(&scen).unwrap();
    std::os::unix::fs::symlink(&real, scen.join("data")).unwrap();
    let text = fs::read_to_string(workspace_file("examples/iq_file.toml"))
        .unwrap()
        .replace(
            "path = \"iq/chirp_2msps\"",
            "path = \"data/iq/chirp_2msps\"",
        );
    fs::write(scen.join("s.toml"), text).unwrap();
    let out = dir.join("linked_out");
    run_offline(&scen.join("s.toml"), &out, opts()).unwrap();
    expect_bundle_error(
        write_bundle(&out.join("run/manifest.json"), &dir.join("b4")),
        "does not resolve as the run did",
    );
    fs::remove_dir_all(dir).unwrap();
}

/// An input named by an absolute path would be read from the replay machine's own
/// files, so the bundle is refused when it is made.
#[test]
fn absolute_input_paths_are_refused() {
    let dir = scratch("absolute");
    let src = dir.join("src");
    let (files, _) = inputs(&src);
    let text = fs::read_to_string(&files).unwrap();
    let grid = src.join("shared/mast.pattern");
    let text = text.replace(
        "path = \"../shared/mast.pattern\"",
        &format!("path = \"{}\"", grid.display()),
    );
    fs::write(&files, text).unwrap();
    let out = dir.join("out");
    run_offline(&files, &out, opts()).unwrap();
    expect_bundle_error(
        write_bundle(&out.join("run/manifest.json"), &dir.join("bundle")),
        "is not one of the bundle's files",
    );
    fs::remove_dir_all(dir).unwrap();
}

/// Rewrites a bundle's scenario (and the manifest's and index's records of it) as a
/// crafted bundle would: the hashes all agree, so only replay's input policy stands
/// between the scenario and the replay machine's files.
fn forge_scenario(bundle: &Path, edit: impl Fn(&str) -> String) {
    let index_path = bundle.join("bundle.json");
    let mut index: serde_json::Value =
        serde_json::from_slice(&fs::read(&index_path).unwrap()).unwrap();
    let scenario_rel = index["scenario"].as_str().unwrap().to_owned();
    let scenario = bundle.join(&scenario_rel);
    let text = edit(&fs::read_to_string(&scenario).unwrap());
    fs::write(&scenario, &text).unwrap();
    let manifest_path = bundle.join("run/manifest.json");
    let mut m: serde_json::Value =
        serde_json::from_slice(&fs::read(&manifest_path).unwrap()).unwrap();
    m["scenario"]["source_sha256"] = iqsim_contracts::sha256_hex(text.as_bytes()).into();
    let m_text = serde_json::to_string_pretty(&m).unwrap();
    fs::write(&manifest_path, &m_text).unwrap();
    let parsed = iqsim_contracts::manifest::RunManifest::from_json(&m_text).unwrap();
    index["manifest_deterministic_sha256"] = parsed.deterministic_sha256().into();
    for f in index["files"].as_array_mut().unwrap() {
        let (len, sha) = if f["path"] == scenario_rel {
            (text.len(), iqsim_contracts::sha256_hex(text.as_bytes()))
        } else if f["path"] == "run/manifest.json" {
            (m_text.len(), iqsim_contracts::sha256_hex(m_text.as_bytes()))
        } else {
            continue;
        };
        f["byte_len"] = len.into();
        f["sha256"] = sha.into();
    }
    fs::write(&index_path, index.to_string()).unwrap();
}

/// A crafted bundle whose scenario names a file outside the bundle (by an absolute
/// path, or by `..` out of `files/`) is refused before resolution opens that file
/// (review fix: it used to be read, then rejected).
#[test]
fn crafted_scenarios_cannot_read_outside_the_bundle() {
    let (dir, _, bundle) = minimal_bundle("crafted");
    let outside = dir.join("outside.pattern");
    fs::copy(bundle.join("files/shared/mast.pattern"), &outside).unwrap();
    for target in [
        outside.display().to_string(),
        "../../../outside.pattern".to_owned(),
    ] {
        let copy = dir.join(format!("b-{}", target.len()));
        copy_dir(&bundle, &copy);
        forge_scenario(&copy, |t| {
            t.replace(
                "path = \"../shared/mast.pattern\"",
                &format!("path = \"{target}\""),
            )
        });
        verify_bundle(&copy).unwrap();
        expect_bundle_error(
            replay_bundle(&copy, opts()),
            "is not one of the bundle's files",
        );
    }
    fs::remove_dir_all(dir).unwrap();
}

/// The index must list exactly the bundle's files, and exactly the files the manifest
/// permits: an extra file, a missing entry, a relabelled role and a substituted
/// scenario entry are refused (review fix).
#[test]
fn the_index_is_exactly_the_manifest_layout() {
    let (_dir, _, bundle) = minimal_bundle("inventory");
    let original = fs::read(bundle.join("bundle.json")).unwrap();
    let index: serde_json::Value = serde_json::from_slice(&original).unwrap();
    let restore = || fs::write(bundle.join("bundle.json"), &original).unwrap();

    fs::write(bundle.join("files/stray.txt"), b"x").unwrap();
    expect_bundle_error(verify_bundle(&bundle), "unlisted");
    fs::remove_file(bundle.join("files/stray.txt")).unwrap();

    let mut forged = index.clone();
    forged["files"]
        .as_array_mut()
        .unwrap()
        .retain(|f| f["path"] != "files/shared/mast.pattern");
    fs::write(bundle.join("bundle.json"), forged.to_string()).unwrap();
    expect_bundle_error(verify_bundle(&bundle), "unlisted");
    restore();

    let mut forged = index.clone();
    for f in forged["files"].as_array_mut().unwrap() {
        if f["path"] == "files/shared/mast.pattern" {
            f["role"] = "library_item".into();
        }
    }
    fs::write(bundle.join("bundle.json"), forged.to_string()).unwrap();
    expect_bundle_error(verify_bundle(&bundle), "differs from the manifest's record");
    restore();

    let mut forged = index.clone();
    forged["scenario"] = "files/scen/shelter.toml".into();
    fs::write(bundle.join("bundle.json"), forged.to_string()).unwrap();
    expect_bundle_error(
        verify_bundle(&bundle),
        "the manifest's is files/scen/s.toml",
    );
    restore();
    verify_bundle(&bundle).unwrap();
    fs::remove_dir_all(_dir).unwrap();
}

/// A `..` that climbs above the recorded root and back down would leave `files/` in
/// the bundle (and read the original file): such a run is refused when bundled.
/// An event log beside a manifest that records none is refused as replay refuses it.
#[test]
fn climbing_references_and_stray_journals_are_refused() {
    let dir = scratch("climb");
    let src = dir.join("work");
    let (files, _) = inputs(&src);
    let text = fs::read_to_string(&files).unwrap();
    // src/scen/s.toml naming ../../work/shared/mast.pattern: the deepest common
    // directory is `work`, and the reference climbs above it.
    let text = text.replace(
        "path = \"../shared/mast.pattern\"",
        "path = \"../../work/shared/mast.pattern\"",
    );
    fs::write(&files, text).unwrap();
    let out = dir.join("out");
    run_offline(&files, &out, opts()).unwrap();
    let manifest = out.join("run/manifest.json");
    expect_bundle_error(
        write_bundle(&manifest, &dir.join("b1")),
        "directory above the recorded root",
    );

    let (dir2, out2, _) = minimal_bundle("journal");
    fs::write(out2.join("run/events.jsonl"), b"{}\n").unwrap();
    expect_bundle_error(
        write_bundle(&out2.join("run/manifest.json"), &dir2.join("b2")),
        "records none",
    );
    fs::remove_dir_all(dir).unwrap();
    fs::remove_dir_all(dir2).unwrap();
}
