//! Antenna pattern and airframe files as manifest assets (prompt 10): they resolve
//! into the resolved scenario, register as `antenna_pattern` and `airframe` assets,
//! and replay rejects a changed or missing file before rendering.

#![forbid(unsafe_code)]

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};

use iqsim_contracts::AssetKind;
use iqsim_runtime::{RunError, RunOptions, replay, run_offline};

fn scratch(tag: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let dir = std::env::temp_dir().join(format!(
        "iqsim-antenna-{}-{tag}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

/// `examples/minimal.toml`, 1 ms long, with the site's mast on a pattern grid and an
/// airframe file on the site.
fn scenario() -> String {
    let base = fs::read_to_string(
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/minimal.toml"),
    )
    .unwrap();
    let base = base.replace("duration = \"10 ms\"", "duration = \"1 ms\"");
    let mast = "mounts = [{ name = \"mast\", antenna = \"isotropic\" }]";
    assert!(base.contains(mast));
    let base = base.replace(
        mast,
        "mounts = [{ name = \"mast\", antenna = \"measured\", lever_arm = { z = \"-10 m\" } }]\n\
         airframe = { path = \"shelter.toml\" }",
    );
    format!("{base}\n[[antennas]]\nname = \"measured\"\nkind = \"grid\"\npath = \"mast.pattern\"\n")
}

/// A coarse, smooth grid: e_θ = 0.8·cos(θ/2), e_φ = 0.3j.
fn pattern() -> String {
    let thetas = [0, 30, 60, 90, 120, 150, 180];
    let phis = [0, 90, 180, 270];
    let mut out = String::from("iqsim-pattern v1\n# test grid\ntheta");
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
            let a = 0.8 * libm::cos((f64::from(t) * 0.5).to_radians());
            out.push_str(&format!("{t} {p} {a} 0 0 0.3\n"));
        }
    }
    out
}

/// A small shelter beside the mast (it does not block the beacon).
const SHELTER: &str = "fuselage = { radius = \"1 m\", front = { x = \"40 m\", z = \"-1 m\" }, back = { x = \"35 m\", z = \"-1 m\" } }\n";

fn expect_replay_error(manifest: &Path, what: &str, needle: &str) {
    match replay(manifest, RunOptions::with_threads(1)) {
        Err(RunError::Replay(msg)) => assert!(msg.contains(needle), "{what}: {msg}"),
        other => panic!("{what}: expected a replay rejection, got {other:?}"),
    }
}

#[test]
fn pattern_and_airframe_files_are_assets_that_replay_verifies() {
    let dir = scratch("assets");
    let file = dir.join("s.toml");
    fs::write(&file, scenario()).unwrap();
    fs::write(dir.join("mast.pattern"), pattern()).unwrap();
    fs::write(dir.join("shelter.toml"), SHELTER).unwrap();

    let out = dir.join("out");
    let m = run_offline(&file, &out, RunOptions::default()).unwrap();
    let kinds: Vec<(AssetKind, &str, &str)> = m
        .assets
        .iter()
        .map(|a| (a.kind, a.logical_name.as_str(), a.format.as_str()))
        .collect();
    assert!(
        kinds.contains(&(AssetKind::AntennaPattern, "measured", "iqsim-pattern/1")),
        "{kinds:?}"
    );
    assert!(
        kinds.contains(&(AssetKind::Airframe, "site.airframe", "iqsim-airframe-toml")),
        "{kinds:?}"
    );
    let r = &m.scenario.resolved;
    assert_eq!(r["resolver_version"], iqsim_runtime::plan::RESOLVER_VERSION);
    assert_eq!(r["antennas"][0]["model"]["kind"], "grid");
    let site = r["platforms"]
        .as_array()
        .unwrap()
        .iter()
        .find(|p| p["name"] == "site")
        .unwrap();
    assert_eq!(site["mounts"][0]["antenna"], "measured");
    assert_eq!(site["mounts"][0]["lever_arm_m"][2], -10.0);
    assert_eq!(site["airframe"]["cylinders"][0]["radius_m"], 1.0);

    let manifest = out.join("run/manifest.json");
    replay(&manifest, RunOptions::default()).unwrap();

    // The truth record carries the link's antenna gains.
    let truth: serde_json::Value =
        serde_json::from_str(&fs::read_to_string(out.join("run/truth.json")).unwrap()).unwrap();
    let link = &truth["links"][0];
    assert_eq!(
        truth["truth_schema_version"],
        iqsim_runtime::TRUTH_SCHEMA_VERSION
    );
    assert_eq!(link["antennas"]["rx_mount"], "mast");
    assert!(link["antennas"]["rx_gain_dbi"].is_number(), "{link}");
    assert_eq!(link["antennas"]["rx_blocked"], false);

    // A changed pattern byte, then a changed airframe: rejected before rendering.
    let p = dir.join("mast.pattern");
    let text = fs::read_to_string(&p).unwrap();
    fs::write(&p, text.replacen("0 0 0.3", "0 0 0.31", 1)).unwrap();
    expect_replay_error(
        &manifest,
        "changed pattern",
        "changed since the run was recorded",
    );
    fs::write(&p, &text).unwrap();
    replay(&manifest, RunOptions::default()).unwrap();
    let a = dir.join("shelter.toml");
    fs::write(&a, SHELTER.replace("1 m\"", "1.5 m\"")).unwrap();
    expect_replay_error(
        &manifest,
        "changed airframe",
        "changed since the run was recorded",
    );
    fs::remove_file(&a).unwrap();
    expect_replay_error(&manifest, "missing airframe", "site.airframe");
    fs::write(&a, SHELTER).unwrap();
    replay(&manifest, RunOptions::default()).unwrap();

    // A malformed pattern is a resolution error that names the line.
    fs::write(&p, text.replacen("theta 0", "theta 1", 1)).unwrap();
    match run_offline(&file, &dir.join("out2"), RunOptions::default()) {
        Err(e) => assert!(e.to_string().contains("antenna \"measured\""), "{e}"),
        Ok(_) => panic!("a malformed pattern was accepted"),
    }
}

/// `examples/minimal.toml`, 1 ms long, with `extra` added to the beacon platform.
fn beacon_with(extra: &str, emitter_extra: &str) -> String {
    let base = fs::read_to_string(
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/minimal.toml"),
    )
    .unwrap();
    let base = base.replace("duration = \"10 ms\"", "duration = \"1 ms\"");
    let beacon = "alt = \"10 m AGL\" }\n";
    assert!(base.contains(beacon));
    let base = base.replacen(beacon, &format!("{beacon}{extra}\n"), 1);
    let cw = "platform = \"beacon\"\n";
    assert!(base.contains(cw));
    base.replacen(cw, &format!("{cw}{emitter_extra}"), 1)
}

const FUSELAGE: &str = "airframe = { fuselage = { radius = \"2 m\", front = { x = \"10 m\" }, back = { x = \"-10 m\" } } }";

/// Review regression: an emitter without a mount is an isotropic point at the
/// platform origin, inside the fuselage. It is not blocked by its own airframe (it
/// was: every ray from inside the solid lost the shadow loss), and a mount whose
/// phase centre is inside the fuselage is a resolution error.
#[test]
fn origin_ends_ignore_the_airframe_and_inner_mounts_are_rejected() {
    let dir = scratch("origin");
    let file = dir.join("s.toml");
    fs::write(&file, beacon_with(FUSELAGE, "")).unwrap();
    let out = dir.join("out");
    run_offline(&file, &out, RunOptions::default()).unwrap();
    let truth: serde_json::Value =
        serde_json::from_str(&fs::read_to_string(out.join("run/truth.json")).unwrap()).unwrap();
    for link in truth["links"].as_array().unwrap() {
        assert_eq!(link["antennas"]["path_gain_db"], 0.0, "{link}");
        assert!(link["antennas"].get("tx_blocked").is_none(), "{link}");
    }

    let inner = format!(
        "{FUSELAGE}\nmounts = [{{ name = \"m\", antenna = \"isotropic\", lever_arm = {{ x = \"1 m\" }} }}]"
    );
    fs::write(&file, beacon_with(&inner, "mount = \"m\"\n")).unwrap();
    match run_offline(&file, &dir.join("out2"), RunOptions::default()) {
        Err(e) => assert!(e.to_string().contains("inside the airframe"), "{e}"),
        Ok(_) => panic!("a phase centre inside the fuselage was accepted"),
    }
    // On the surface (2 m below the axis) it is accepted.
    let surface = inner
        .replace("x = \\\"1 m\\\"", "z = \\\"2 m\\\"")
        .replace("x = \"1 m\"", "z = \"2 m\"");
    fs::write(&file, beacon_with(&surface, "mount = \"m\"\n")).unwrap();
    run_offline(&file, &dir.join("out3"), RunOptions::default()).unwrap();
}
