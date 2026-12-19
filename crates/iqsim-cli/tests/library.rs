//! `sim new`, `sim lint` with library items and `sim replay --library-bundle` through
//! the executable (prompt 17, contracts §20).

#![forbid(unsafe_code)]

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};

fn sim(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_sim"))
        .args(args)
        // Templates come from --library or the workspace starter library only.
        .env_remove("IQSIM_LIBRARY_PATH")
        .output()
        .expect("run sim")
}

fn starter() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../library")
        .canonicalize()
        .unwrap()
}

fn scratch(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("iqsim-cli-library-{}-{tag}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn text(bytes: &[u8]) -> String {
    String::from_utf8_lossy(bytes).into_owned()
}

/// `sim new --template terminal_area` writes a scenario that lints, runs offline and
/// replays both from the library and from the run's bundle.
#[test]
fn new_from_template_lints_runs_and_replays_from_its_bundle() {
    let dir = scratch("new");
    let target = dir.join("approach");
    let new = sim(&[
        "new",
        "--template",
        "terminal_area",
        target.to_str().unwrap(),
    ]);
    assert_eq!(new.status.code(), Some(0), "{}", text(&new.stderr));
    let scenario = target.join("scenario.toml");
    assert!(text(&new.stdout).contains("created from template terminal_area"));
    let written = fs::read_to_string(&scenario).unwrap();
    assert!(written.contains("name = 'approach'"));
    assert!(written.contains(&format!("paths = ['{}']", starter().display())));

    let lint = sim(&["lint", scenario.to_str().unwrap()]);
    assert_eq!(lint.status.code(), Some(0), "{}", text(&lint.stderr));

    let out = target.join("out");
    let run = sim(&[
        "run",
        "--offline",
        scenario.to_str().unwrap(),
        "--out",
        out.to_str().unwrap(),
    ]);
    assert_eq!(run.status.code(), Some(0), "{}", text(&run.stderr));
    let manifest = out.join("run/manifest.json");
    let replay = sim(&["replay", manifest.to_str().unwrap()]);
    assert_eq!(replay.status.code(), Some(0), "{}", text(&replay.stderr));
    let bundle = out.join("run/library");
    let from_bundle = sim(&[
        "replay",
        manifest.to_str().unwrap(),
        "--library-bundle",
        bundle.to_str().unwrap(),
    ]);
    assert_eq!(
        from_bundle.status.code(),
        Some(0),
        "{}",
        text(&from_bundle.stderr)
    );
    assert!(text(&from_bundle.stdout).contains("replay ok, 2 outputs match"));

    // A tampered bundle is rejected.
    let item = bundle.join("platforms/generic_business_jet.toml");
    fs::write(&item, "schema_version = 1\n[platform]\n").unwrap();
    let rejected = sim(&[
        "replay",
        manifest.to_str().unwrap(),
        "--library-bundle",
        bundle.to_str().unwrap(),
    ]);
    assert_eq!(rejected.status.code(), Some(1));
    assert!(
        text(&rejected.stderr).contains("platforms/generic_business_jet in the bundle differs")
    );

    // The target is not empty any more; unknown templates list what exists.
    let again = sim(&[
        "new",
        "--template",
        "terminal_area",
        target.to_str().unwrap(),
    ]);
    assert_eq!(again.status.code(), Some(1));
    assert!(text(&again.stderr).contains("is not empty"));
    let unknown = sim(&["new", "--template", "nope", dir.join("x").to_str().unwrap()]);
    assert_eq!(unknown.status.code(), Some(1));
    assert!(text(&unknown.stderr).contains("found: terminal_area"));
    assert!(!dir.join("x").exists());
    let usage = sim(&["new", "--template", "terminal_area"]);
    assert_eq!(usage.status.code(), Some(2));
    fs::remove_dir_all(&dir).unwrap();
}

/// `--library` directories come first; `--list` shows the winning file of each name.
#[test]
fn new_searches_explicit_libraries_first() {
    let dir = scratch("list");
    let own = dir.join("own");
    fs::create_dir_all(own.join("scenarios")).unwrap();
    let template = fs::read_to_string(starter().join("scenarios/terminal_area.toml"))
        .unwrap()
        .replace(
            "paths = [\"..\"]",
            &format!("paths = ['{}']", starter().display()),
        )
        .replace("seed = 1", "seed = 99");
    fs::write(own.join("scenarios/terminal_area.toml"), &template).unwrap();
    fs::write(own.join("scenarios/mine.toml"), &template).unwrap();
    let list = sim(&["new", "--list", "--library", own.to_str().unwrap()]);
    assert_eq!(list.status.code(), Some(0), "{}", text(&list.stderr));
    let own = own.canonicalize().unwrap();
    assert_eq!(
        text(&list.stdout),
        format!(
            "mine\t{0}/scenarios/mine.toml\nterminal_area\t{0}/scenarios/terminal_area.toml\n",
            own.display()
        )
    );
    let target = dir.join("t");
    let new = sim(&[
        "new",
        "--template",
        "terminal_area",
        target.to_str().unwrap(),
        "--library",
        own.to_str().unwrap(),
    ]);
    assert_eq!(new.status.code(), Some(0), "{}", text(&new.stderr));
    assert!(
        fs::read_to_string(target.join("scenario.toml"))
            .unwrap()
            .contains("seed = 99")
    );
    fs::remove_dir_all(&dir).unwrap();
}

/// `sim lint` resolves library items and reports a bad value in the library file
/// that supplied it.
#[test]
fn lint_reports_errors_in_library_files() {
    let dir = scratch("lint");
    let lib = dir.join("lib");
    fs::create_dir_all(lib.join("emitters")).unwrap();
    fs::write(
        lib.join("emitters/loud.toml"),
        "schema_version = 1\n[emitter]\nfrequency = \"1090\"\npower = \"1 W\"\nbehavior = \"always_on\"\nwaveform = \"cw\"\n",
    )
    .unwrap();
    let scenario = dir.join("s.toml");
    fs::write(
        &scenario,
        "schema_version = 1\nepoch = 2026-01-01T00:00:00Z\nseed = 1\nrun_mode = \"offline\"\n[metadata]\nname = \"s\"\n[library]\npaths = [\"lib\"]\n[[platforms]]\nname = \"p\"\nposition = { lat = 1, lon = 1, alt = \"0 m MSL\" }\n[[emitters]]\nname = \"e\"\nplatform = \"p\"\npreset = \"loud\"\n",
    )
    .unwrap();
    let lint = sim(&["lint", scenario.to_str().unwrap()]);
    assert_eq!(lint.status.code(), Some(1));
    let stderr = text(&lint.stderr);
    let file = lib.canonicalize().unwrap().join("emitters/loud.toml");
    assert!(
        stderr.starts_with(&format!(
            "{}:3:13: error: frequency \"1090\" has no unit",
            file.display()
        )),
        "{stderr}"
    );
    assert!(
        stderr.ends_with(&format!("{}: 1 error, 0 warnings\n", scenario.display())),
        "{stderr}"
    );
    fs::remove_dir_all(&dir).unwrap();
}

/// `sim lint` takes relative library paths from the scenario's real directory, as
/// `sim run` does, so a symlinked scenario lints what it runs.
#[cfg(unix)]
#[test]
fn lint_follows_a_symlinked_scenario_like_run() {
    let dir = scratch("symlink");
    let real = dir.join("real");
    fs::create_dir_all(real.join("lib/antennas")).unwrap();
    fs::write(
        real.join("lib/antennas/a.toml"),
        "schema_version = 1\n[antenna]\nkind = \"blade\"\n",
    )
    .unwrap();
    // Beside the link, `lib/antennas/a.toml` is invalid.
    let other = dir.join("other");
    fs::create_dir_all(other.join("lib/antennas")).unwrap();
    fs::write(other.join("lib/antennas/a.toml"), "not toml [").unwrap();
    fs::write(
        real.join("s.toml"),
        "schema_version = 1\nepoch = 2026-01-01T00:00:00Z\nseed = 1\nrun_mode = \"offline\"\n[metadata]\nname = \"s\"\n[library]\npaths = [\"lib\"]\n[[platforms]]\nname = \"p\"\nposition = { lat = 1, lon = 1, alt = \"0 m MSL\" }\nmounts = [{ name = \"m\", antenna = \"a\" }]\n",
    )
    .unwrap();
    let link = other.join("s.toml");
    std::os::unix::fs::symlink(real.join("s.toml"), &link).unwrap();
    let lint = sim(&["lint", link.to_str().unwrap()]);
    assert_eq!(lint.status.code(), Some(0), "{}", text(&lint.stderr));
    fs::remove_dir_all(&dir).unwrap();
}
