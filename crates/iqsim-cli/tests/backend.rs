//! `--backend` and `sim backend` (contracts §23.4), in the default build and, under
//! `cargo xtask gpu-test`, with the `cuda` feature: every backend gives the same
//! outputs and manifest hash, a run on one replays on another, and a CUDA build with
//! no usable device falls back to the CPU, says so and records it.

#![forbid(unsafe_code)]

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

fn sim(args: &[&str], env: &[(&str, &str)]) -> Output {
    let mut c = Command::new(env!("CARGO_BIN_EXE_sim"));
    c.args(args);
    for (k, v) in env {
        c.env(k, v);
    }
    c.output().expect("run sim")
}

fn example() -> String {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/minimal.toml")
        .display()
        .to_string()
}

fn temp(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("iqsim-cli-backend-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

fn text(b: &[u8]) -> String {
    String::from_utf8_lossy(b).into_owned()
}

/// (stdout of a successful run: output hashes and manifest hash, the manifest JSON).
fn run(
    name: &str,
    extra: &[&str],
    env: &[(&str, &str)],
) -> (String, serde_json::Value, PathBuf, String) {
    let out = temp(name);
    let o = out.display().to_string();
    let e = example();
    let mut args = vec!["run", "--offline", e.as_str(), "--out", o.as_str()];
    args.extend_from_slice(extra);
    let r = sim(&args, env);
    assert!(r.status.success(), "{}", text(&r.stderr));
    let stdout = text(&r.stdout).replace(&o, "<out>");
    let manifest = std::fs::read_to_string(out.join("run/manifest.json")).unwrap();
    (
        stdout,
        serde_json::from_str(&manifest).unwrap(),
        out,
        text(&r.stderr),
    )
}

#[test]
fn bad_backends_are_refused() {
    let e = example();
    let o = temp("bad").display().to_string();
    let r = sim(
        &["run", "--offline", &e, "--out", &o, "--backend", "gpu"],
        &[],
    );
    assert_eq!(r.status.code(), Some(2), "{}", text(&r.stderr));
    assert!(text(&r.stderr).contains("unknown backend"));
    let r = sim(&["replay", "x.json", "--backend"], &[]);
    assert_eq!(r.status.code(), Some(2));
    let r = sim(
        &[
            "run",
            "--offline",
            &e,
            "--out",
            &o,
            "--backend",
            "cpu",
            "--backend",
            "cpu",
        ],
        &[],
    );
    assert_eq!(r.status.code(), Some(2));
    // A GPU that cannot be used fails the command (status 1), before anything is written.
    let r = sim(
        &["run", "--offline", &e, "--out", &o, "--backend", "cuda:99"],
        &[],
    );
    assert_eq!(r.status.code(), Some(1), "{}", text(&r.stderr));
    assert!(!Path::new(&o).exists());
    let r = sim(&["backend", "--bogus"], &[]);
    assert_eq!(r.status.code(), Some(2));
}

#[test]
fn cpu_is_the_reference_and_is_recorded() {
    let (a, m, out, _) = run("cpu", &["--backend", "cpu"], &[]);
    assert_eq!(m["backend"]["name"], "cpu");
    assert!(m["backend"].get("device").is_none() && m["backend"].get("fallback").is_none());
    let r = sim(
        &[
            "replay",
            &out.join("run/manifest.json").display().to_string(),
            "--backend",
            "cpu",
        ],
        &[],
    );
    assert!(r.status.success(), "{}", text(&r.stderr));
    let _ = std::fs::remove_dir_all(out);
    assert!(a.contains("manifest "));
}

#[cfg(not(feature = "cuda"))]
#[test]
fn the_default_build_has_no_cuda() {
    let r = sim(&["backend", "--json"], &[]);
    assert!(r.status.success());
    let v: serde_json::Value = serde_json::from_slice(&r.stdout).unwrap();
    assert!(v["cuda_build"].is_null());
    assert_eq!(v["default"], "cpu");
    let e = example();
    let o = temp("nocuda").display().to_string();
    let r = sim(
        &["run", "--offline", &e, "--out", &o, "--backend", "cuda"],
        &[],
    );
    assert_eq!(r.status.code(), Some(1));
    assert!(text(&r.stderr).contains("built without the cuda feature"));
    // auto is the CPU, silently, and the manifest lists no feature.
    let (_, m, out, stderr) = run("auto", &[], &[]);
    assert!(!stderr.contains("CUDA"), "{stderr}");
    assert_eq!(m["build"]["features"], serde_json::json!([]));
    assert!(m["build"].get("cuda").is_none());
    let _ = std::fs::remove_dir_all(out);
}

#[cfg(feature = "cuda")]
#[test]
fn every_backend_gives_the_same_run_and_replays_on_the_others() {
    let r = sim(&["backend", "--json"], &[]);
    assert!(r.status.success());
    let info: serde_json::Value = serde_json::from_slice(&r.stdout).unwrap();
    let fatbin = info["cuda_build"]["fatbin_sha256"]
        .as_str()
        .unwrap()
        .to_owned();
    let (reference, m, cpu_out, _) = run("c-cpu", &["--backend", "cpu"], &[]);
    assert_eq!(m["build"]["features"], serde_json::json!(["cuda"]));
    assert_eq!(m["build"]["cuda"]["fatbin_sha256"], fatbin.as_str());

    // No visible device: auto falls back, says so and records it; output unchanged.
    let (fallback, m, out, stderr) = run("c-fallback", &[], &[("CUDA_VISIBLE_DEVICES", "")]);
    assert!(stderr.contains("using the CPU backend"), "{stderr}");
    assert_eq!(m["backend"]["name"], "cpu");
    assert!(
        m["backend"]["fallback"]
            .as_str()
            .unwrap()
            .contains("0 present")
    );
    assert_eq!(fallback, reference);
    let _ = std::fs::remove_dir_all(out);

    let devices = info["devices"].as_array().cloned().unwrap_or_default();
    if devices.is_empty() {
        eprintln!("skipping the GPU half: {}", info["unavailable"]);
        let _ = std::fs::remove_dir_all(cpu_out);
        return;
    }
    for d in &devices {
        let b = format!("cuda:{}", d["ordinal"]);
        let (got, m, out, stderr) = run(&b.replace(':', "-"), &["--backend", &b], &[]);
        assert!(stderr.contains("rendering on CUDA"), "{stderr}");
        assert_eq!(got, reference, "{b}");
        assert_eq!(m["backend"]["name"], "cuda");
        assert_eq!(m["backend"]["device"], d["describe"]);
        // A GPU run replays on the CPU, and the CPU run on this GPU.
        let manifest = out.join("run/manifest.json").display().to_string();
        let r = sim(&["replay", &manifest, "--backend", "cpu"], &[]);
        assert!(r.status.success(), "{}", text(&r.stderr));
        let manifest = cpu_out.join("run/manifest.json").display().to_string();
        let r = sim(&["replay", &manifest, "--backend", &b], &[]);
        assert!(r.status.success(), "{}", text(&r.stderr));
        let _ = std::fs::remove_dir_all(out);
    }
    let _ = std::fs::remove_dir_all(cpu_out);
}
