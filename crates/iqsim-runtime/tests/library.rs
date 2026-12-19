//! Libraries and templates (prompt 17, contracts §20): resolution order, conflict
//! rules, overrides, manifest assets, changed-content rejection and bundle replay.

#![forbid(unsafe_code)]

use std::fs;
use std::path::{Path, PathBuf};

use iqsim_contracts::{AssetKind, sha256_hex};
use iqsim_runtime::{RunOptions, load_scenario, replay, replay_with, run_offline};

fn workspace_file(relative: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(relative)
}

/// The converted reference example expands to exactly the scenario it replaced (the
/// pre-prompt-17 file, kept as a fixture): the resolved scenarios are equal apart
/// from the library record.
#[test]
fn reference_expands_to_the_inline_scenario() {
    let inline = load_scenario(&workspace_file(
        "crates/iqsim-runtime/tests/library/reference_modeac_inline.toml",
    ))
    .unwrap();
    let library = load_scenario(&workspace_file("examples/reference_modeac.toml")).unwrap();
    assert!(inline.resolved.library.is_none());
    let items: Vec<String> = library
        .resolved
        .library
        .as_ref()
        .unwrap()
        .items
        .iter()
        .map(|i| format!("{}/{}", i.kind, i.name))
        .collect();
    assert_eq!(
        items,
        [
            "antennas/lva_control",
            "antennas/lva_sum",
            "emitters/mode_ac_transponder",
            "emitters/ssr_terminal",
            "platforms/ssr_site",
            "receivers/dual_1030_1090",
        ]
    );
    let a = serde_json::to_value(&inline.resolved).unwrap();
    let mut b = serde_json::to_value(&library.resolved).unwrap();
    b.as_object_mut().unwrap().remove("library");
    assert_eq!(a, b);
}

fn scratch(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "iqsim-runtime-library-{}-{tag}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir.canonicalize().unwrap()
}

/// Copies directory `from` to `to`, recursively.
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

/// A 20 ms scenario from a private copy of the starter library (so tests can change
/// it), searching an initially empty `shadow` root first.
fn setup(tag: &str) -> (PathBuf, PathBuf, PathBuf) {
    let dir = scratch(tag);
    let lib = dir.join("lib");
    copy_dir(&workspace_file("library"), &lib);
    let shadow = dir.join("shadow");
    fs::create_dir_all(&shadow).unwrap();
    let text = r#"schema_version = 1
epoch = 2026-06-01T09:00:00Z
seed = 3
run_mode = "offline"

[metadata]
name = "library_run"

[library]
paths = ["shadow", "lib"]

[render]
duration = "20 ms"

[[platforms]]
name = "radar_site"
template = "ssr_site"
position = { lat = 52.0, lon = 0.0, alt = "30 m MSL" }

[[platforms]]
name = "rx_site"
position = { lat = 51.91, lon = 0.0, alt = "20 m MSL" }

[[platforms]]
name = "ac"
template = "generic_transport"
position = { lat = 52.2606, lon = 0.1133, alt = "FL150" }

[[emitters]]
name = "radar"
platform = "radar_site"
preset = "ssr_terminal"

[emitters.ssr_interrogator]
start_azimuth = "14 deg"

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
"#;
    let scenario = dir.join("scenario.toml");
    fs::write(&scenario, text).unwrap();
    (dir, lib, scenario)
}

/// Every library item used is a `library_item` asset with its path and SHA-256; the
/// run keeps a byte-identical bundle and the expanded scenario, whose hash the
/// resolved scenario records; replay passes.
#[test]
fn library_items_are_assets_and_the_run_keeps_a_bundle() {
    let (dir, lib, scenario) = setup("assets");
    let out = dir.join("out");
    let m = run_offline(&scenario, &out, RunOptions::with_threads(2)).unwrap();
    let items: Vec<_> = m
        .assets
        .iter()
        .filter(|a| a.kind == AssetKind::LibraryItem)
        .collect();
    let names: Vec<&str> = items.iter().map(|a| a.logical_name.as_str()).collect();
    assert_eq!(
        names,
        [
            "antennas/l_band_blade",
            "antennas/lva_control",
            "antennas/lva_sum",
            "emitters/mode_ac_transponder",
            "emitters/ssr_terminal",
            "platforms/generic_transport",
            "platforms/ssr_site",
            "receivers/dual_1030_1090",
        ]
    );
    for a in &items {
        let file = lib.join(format!("{}.toml", a.logical_name));
        assert_eq!(a.resolved_path, file.display().to_string());
        let bytes = fs::read(&file).unwrap();
        assert_eq!(a.sha256, sha256_hex(&bytes));
        assert_eq!(a.byte_len, bytes.len() as u64);
        assert_eq!(a.format, "iqsim-library/1");
        let copy = out
            .join("run/library")
            .join(format!("{}.toml", a.logical_name));
        assert_eq!(fs::read(copy).unwrap(), bytes);
    }
    let library = &m.scenario.resolved["library"];
    assert_eq!(library["items"].as_array().unwrap().len(), items.len());
    assert!(library["items"][0].get("path").is_none());
    let expanded = fs::read(out.join("run/expanded_scenario.json")).unwrap();
    assert_eq!(library["expanded_sha256"], sha256_hex(&expanded));
    let json: serde_json::Value = serde_json::from_slice(&expanded).unwrap();
    assert_eq!(json["emitters"][1]["name"], "ac_xpdr");
    assert_eq!(json["platforms"][2]["mounts"][1]["name"], "bottom_blade");
    // The airframe and blades of the template resolved (phase centres outside the
    // fuselage), and the template transponder is in truth.
    let truth = fs::read_to_string(out.join("run/truth.json")).unwrap();
    assert!(truth.contains("ac_xpdr"));
    replay(&out.join("run/manifest.json"), RunOptions::with_threads(1)).unwrap();
}

/// Replay never picks a changed search-path item: edited content, a new item earlier
/// on the search path (even with the same bytes) and a removed item are rejected
/// before rendering. An explicit bundle replays even after the library changed, and
/// a bundle that does not match the manifest is rejected.
#[test]
fn replay_rejects_changed_items_and_accepts_a_matching_bundle() {
    let (dir, lib, scenario) = setup("replay");
    let out = dir.join("out");
    run_offline(&scenario, &out, RunOptions::with_threads(2)).unwrap();
    let path = out.join("run/manifest.json");
    let options = RunOptions::with_threads(1);
    let err = |r: Result<iqsim_runtime::ReplayReport, iqsim_runtime::RunError>| {
        r.map(|_| ()).unwrap_err().to_string()
    };

    let item = lib.join("antennas/lva_sum.toml");
    let original = fs::read(&item).unwrap();
    fs::write(&item, [original.as_slice(), b"# edited\n"].concat()).unwrap();
    let changed = err(replay(&path, options.clone()));
    assert!(
        changed.contains("antennas/lva_sum") && changed.contains("changed"),
        "{changed}"
    );
    fs::write(&item, &original).unwrap();

    let shadow = dir.join("shadow/antennas/lva_sum.toml");
    fs::create_dir_all(shadow.parent().unwrap()).unwrap();
    fs::write(&shadow, &original).unwrap();
    let shadowed = err(replay(&path, options.clone()));
    assert!(shadowed.contains("asset list differs"), "{shadowed}");
    fs::remove_file(&shadow).unwrap();

    fs::remove_file(&item).unwrap();
    let missing = err(replay(&path, options.clone()));
    assert!(missing.contains("antennas/lva_sum"), "{missing}");

    // The library is now broken; the run's own bundle still replays it.
    let bundle = out.join("run/library");
    replay_with(&path, options.clone(), Some(&bundle)).unwrap();
    // A bundle copied elsewhere works too.
    let moved = dir.join("bundle");
    copy_dir(&bundle, &moved);
    replay_with(&path, options.clone(), Some(&moved)).unwrap();
    let tampered = moved.join("receivers/dual_1030_1090.toml");
    let bytes = fs::read(&tampered).unwrap();
    fs::write(&tampered, [bytes.as_slice(), b"\n"].concat()).unwrap();
    let differs = err(replay_with(&path, options.clone(), Some(&moved)));
    assert!(
        differs.contains("receivers/dual_1030_1090") && differs.contains("differs"),
        "{differs}"
    );
    fs::remove_file(&tampered).unwrap();
    let absent = err(replay_with(&path, options.clone(), Some(&moved)));
    assert!(absent.contains("not in the bundle"), "{absent}");

    // A bundle must hold its items itself: a directory linked to a library with the
    // same bytes is still rejected.
    #[cfg(unix)]
    {
        let linked = dir.join("linked");
        copy_dir(&bundle, &linked);
        fs::remove_dir_all(linked.join("receivers")).unwrap();
        std::os::unix::fs::symlink(bundle.join("receivers"), linked.join("receivers")).unwrap();
        let escapes = err(replay_with(&path, options.clone(), Some(&linked)));
        assert!(escapes.contains("links out of the bundle"), "{escapes}");
    }
}

/// Two items whose names one filesystem folds together cannot both be copied to the
/// run's bundle: the run fails instead of keeping an incomplete bundle.
#[test]
fn a_bundle_name_collision_fails_the_run() {
    let (dir, lib, scenario) = setup("collision");
    let probe = dir.join("CaseProbe");
    fs::write(&probe, "").unwrap();
    let folds = dir.join("caseprobe").exists();
    fs::remove_file(&probe).unwrap();
    if !folds {
        return; // a case-sensitive filesystem keeps both names
    }
    // On a case-insensitive filesystem, `Lva_Sum` finds the same file as `lva_sum`.
    let text = fs::read_to_string(&scenario).unwrap().replace(
        "[[receivers]]",
        "[[antennas]]\nname = \"big\"\npreset = \"Lva_Sum\"\n\n[[receivers]]",
    );
    fs::write(&scenario, text).unwrap();
    assert!(lib.join("antennas/Lva_Sum.toml").exists());
    let out = dir.join("out");
    let e = run_offline(&scenario, &out, RunOptions::with_threads(1))
        .map(|_| ())
        .unwrap_err()
        .to_string();
    assert!(e.contains("library") && e.contains(".toml"), "{e}");
    assert!(!out.join("run/manifest.json").exists());
}
