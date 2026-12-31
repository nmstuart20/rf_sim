//! `--backend` and `sim backend` (contracts §23.4), in the default build and, under
//! `cargo xtask gpu-test`, with the `cuda` feature: every backend gives the same
//! outputs and manifest hash, a run on one replays on another, and a CUDA build with
//! no usable device falls back to the CPU, says so and records it. Multi-device runs
//! (`--backend cpu,cuda:0,…`, `--partition`, `--finalize`; contracts §24) give the same
//! outputs as the CPU, and `sim bench` writes its report.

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
    assert!(
        !dir.exists(),
        "test output already exists: {}",
        dir.display()
    );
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
    let e = Path::new(env!("CARGO_MANIFEST_DIR")).join("../iqsim-runtime/tests/devices.toml");
    let mut args = vec!["run", "--offline", e.to_str().unwrap(), "--out", o.as_str()];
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

#[test]
fn bad_partition_and_finalize_options_are_usage_errors() {
    let e = example();
    let o = temp("bad-partition").display().to_string();
    for extra in [
        &["--partition", "spread"][..],
        &["--partition"][..],
        &["--finalize", "gpu"][..],
        &["--partition", "split", "--partition", "split"][..],
        &["--backend", "cpu,cpu"][..],
        &["--backend", "cpu,"][..],
    ] {
        let mut args = vec!["run", "--offline", e.as_str(), "--out", o.as_str()];
        args.extend_from_slice(extra);
        let r = sim(&args, &[]);
        assert_eq!(r.status.code(), Some(2), "{extra:?}: {}", text(&r.stderr));
    }
}

#[test]
fn bench_writes_a_report_with_cpu_throughput_and_margins() {
    let dir = temp("bench");
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("bench.json");
    let f = file.display().to_string();
    let r = sim(
        &[
            "bench",
            "--backend",
            "cpu",
            "--no-sinks",
            "--block",
            "2000",
            "--repeats",
            "1",
            "--threads",
            "2",
            "--out",
            &f,
        ],
        &[],
    );
    assert!(r.status.success(), "{}", text(&r.stderr));
    assert!(text(&r.stdout).contains("path-samples/s"));
    let report: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&file).unwrap()).unwrap();
    let cpu = &report["devices"][0];
    assert_eq!(cpu["id"], "cpu");
    assert_eq!(cpu["render"].as_array().unwrap().len(), 3);
    assert!(cpu["render"][0]["path_samples_per_s"].as_f64().unwrap() > 0.0);
    assert_eq!(cpu["margins"][0]["rate_sps"], 10_000_000);
    assert_eq!(cpu["margins"][1]["rate_sps"], 100_000_000);
    assert_eq!(report["sinks"], serde_json::json!([]));
    assert_eq!(report["config"]["block_len"], 2000);
    let too_long = (iqsim_core::MAX_BLOCK_LEN + 1).to_string();
    let r = sim(
        &[
            "bench",
            "--backend",
            "cpu",
            "--no-sinks",
            "--block",
            &too_long,
        ],
        &[],
    );
    assert_eq!(r.status.code(), Some(2));
    // A stray argument is a usage error.
    let r = sim(&["bench", "--no-sinks", "extra"], &[]);
    assert_eq!(r.status.code(), Some(2));
    let _ = std::fs::remove_dir_all(dir);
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
    // auto is the CPU, silently, and the manifest lists only enabled features.
    let (_, m, out, stderr) = run("auto", &[], &[]);
    assert!(!stderr.contains("CUDA"), "{stderr}");
    let expected: &[&str] = if cfg!(feature = "uhd") { &["uhd"] } else { &[] };
    assert_eq!(m["build"]["features"], serde_json::json!(expected));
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
    assert_eq!(
        m["build"]["features"],
        if cfg!(feature = "uhd") {
            serde_json::json!(["cuda", "uhd"])
        } else {
            serde_json::json!(["cuda"])
        }
    );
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
    // A bad control endpoint must never mask the device admission error.
    let dir = temp("admission");
    std::fs::create_dir(&dir).unwrap();
    let scenario = dir.join("over.toml");
    let backend = format!("cuda:{}", devices[0]["ordinal"]);
    std::fs::write(
        &scenario,
        format!(
            r#"{}
[[resources]]
name = "tiny_link"
kind = "pcie"
capacity = "1 Mb/s"

[[devices]]
name = "{backend}"
resources = ["tiny_link"]
"#,
            include_str!("../../../examples/minimal.toml")
        ),
    )
    .unwrap();
    let out = dir.join("out");
    let r = sim(
        &[
            "run",
            "--realtime",
            scenario.to_str().unwrap(),
            "--out",
            out.to_str().unwrap(),
            "--backend",
            &backend,
            "--control",
            "bad://endpoint",
        ],
        &[],
    );
    assert_eq!(r.status.code(), Some(1));
    assert!(text(&r.stderr).contains("tiny_link"), "{}", text(&r.stderr));
    assert!(!out.exists());
    std::fs::remove_dir_all(dir).unwrap();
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
    // Every GPU with the CPU, every stream split over all of them (contracts §24.6),
    // finalized on the host or on the owning GPU, and auto (every GPU): same outputs.
    let all = std::iter::once("cpu".to_owned())
        .chain(devices.iter().map(|d| format!("cuda:{}", d["ordinal"])))
        .collect::<Vec<_>>()
        .join(",");
    for (tag, extra) in [
        (
            "m-split-host",
            vec![
                "--backend",
                &all,
                "--partition",
                "split",
                "--finalize",
                "host",
            ],
        ),
        ("m-split", vec!["--backend", &all, "--partition", "split"]),
        (
            "m-channels",
            vec!["--backend", &all, "--partition", "channels"],
        ),
        ("m-auto", vec![]),
    ] {
        let (got, m, out, stderr) = run(tag, &extra, &[]);
        assert_eq!(got, reference, "{tag}: {stderr}");
        let recorded = m["backend"]["devices"].as_array().unwrap();
        let want = if tag == "m-auto" {
            devices.len()
        } else {
            devices.len() + 1
        };
        assert_eq!(recorded.len(), want, "{tag}: {m}");
        let assignments = m["backend"]["assignments"].as_array().unwrap();
        assert_eq!(assignments.len(), 3, "{tag}");
        if tag.starts_with("m-split") {
            assert!(
                assignments
                    .iter()
                    .all(|a| a["parts"].as_array().unwrap().len() == want)
            );
        }
        if tag == "m-split-host" {
            assert!(assignments.iter().all(|a| a["finalizer"] == "host"));
        }
        let manifest = out.join("run/manifest.json").display().to_string();
        let r = sim(&["replay", &manifest, "--backend", "cpu"], &[]);
        assert!(r.status.success(), "{tag}: {}", text(&r.stderr));
        let _ = std::fs::remove_dir_all(out);
    }
    // The bench measures every GPU and its copy rates.
    let file = temp("bench-gpu.json");
    let f = file.display().to_string();
    let r = sim(
        &[
            "bench",
            "--no-sinks",
            "--block",
            "4000",
            "--repeats",
            "2",
            "--out",
            &f,
        ],
        &[],
    );
    assert!(r.status.success(), "{}", text(&r.stderr));
    let report: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&file).unwrap()).unwrap();
    let measured = report["devices"].as_array().unwrap();
    assert_eq!(measured.len(), devices.len() + 1);
    for g in &measured[1..] {
        assert_eq!(g["kind"], "gpu");
        assert!(g["transfer"]["d2h_bytes_per_s"].as_f64().unwrap() > 0.0);
        assert!(g["margins"][1]["transfer"]["partition_d2h_margin"].is_number());
        assert!(g["margins"][1]["transfer"]["max_finalize_channels"].is_number());
    }
    let _ = std::fs::remove_file(file);
    let _ = std::fs::remove_dir_all(cpu_out);
}

#[cfg(feature = "cuda")]
#[path = "../../iqsim-runtime/tests/common/propagation.rs"]
mod propagation;

#[cfg(feature = "cuda")]
#[test]
fn replay_propagation_transitions_on_every_gpu() {
    let r = sim(&["backend", "--json"], &[]);
    assert!(r.status.success(), "{}", text(&r.stderr));
    let info: serde_json::Value = serde_json::from_slice(&r.stdout).unwrap();
    let devices: Vec<_> = info["devices"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|d| format!("cuda:{}", d["ordinal"]))
        .collect();
    if devices.is_empty() {
        eprintln!("skipping CUDA propagation replay: {}", info["unavailable"]);
        return;
    }
    for valley in [false, true] {
        let (case, file) = propagation::transition(valley);
        let out = case.0.join("cpu");
        let r = sim(
            &[
                "run",
                "--offline",
                file.to_str().unwrap(),
                "--out",
                out.to_str().unwrap(),
                "--backend",
                "cpu",
            ],
            &[],
        );
        assert!(r.status.success(), "{}", text(&r.stderr));
        let manifest = out.join("run/manifest.json");
        let check = |backend: &str, partition: &str| {
            let r = sim(
                &[
                    "replay",
                    manifest.to_str().unwrap(),
                    "--backend",
                    backend,
                    "--partition",
                    partition,
                ],
                &[],
            );
            assert!(
                r.status.success(),
                "{backend} {partition}: {}",
                text(&r.stderr)
            );
        };
        for id in &devices {
            check(id, "channels");
        }
        if devices.len() > 1 {
            let all = devices.join(",");
            check(&all, "channels");
            check(&all, "split");
        }
    }
}

#[cfg(feature = "cuda")]
#[test]
fn expanded_waveforms_replay_on_each_device() {
    let info = sim(&["backend", "--json"], &[]);
    assert!(info.status.success());
    let info: serde_json::Value = serde_json::from_slice(&info.stdout).unwrap();
    for name in [
        "multitone",
        "mode_s",
        "dme",
        "radar",
        "modulation",
        "dvb_s2",
        "satellite",
        "gnss_static",
    ] {
        let file =
            Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../examples/{name}.toml"));
        let out = temp(name);
        let run = sim(
            &[
                "run",
                "--offline",
                file.to_str().unwrap(),
                "--out",
                out.to_str().unwrap(),
                "--backend",
                "cpu",
            ],
            &[],
        );
        assert!(run.status.success(), "{}", text(&run.stderr));
        let manifest = out.join("run/manifest.json");
        let devices = info["devices"].as_array().expect("device list");
        if devices.is_empty() {
            eprintln!("skipping CUDA {name} replay: {}", info["unavailable"]);
        }
        for device in devices {
            let id = format!("cuda:{}", device["ordinal"]);
            let r = sim(
                &["replay", manifest.to_str().unwrap(), "--backend", &id],
                &[],
            );
            assert!(r.status.success(), "{id}: {}", text(&r.stderr));
        }
        std::fs::remove_dir_all(out).unwrap();
    }
}

/// Scenes with satellites, whose chips a GPU filters itself (contracts §5.6), by name.
#[cfg(feature = "cuda")]
fn chip_scenes(dir: &Path) -> Vec<(&'static str, PathBuf)> {
    use iqsim_terrain::synth::{GeoTiffSpec, RasterType, geotiff_bytes};
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    for f in [
        "examples/gnss/brdc1800_24n_subset.24n",
        "library/receivers/gnss_l1.toml",
        "examples/iq/chirp_2msps.sigmf-meta",
        "examples/iq/chirp_2msps.sigmf-data",
    ] {
        std::fs::create_dir_all(dir.join(f).parent().unwrap()).unwrap();
        std::fs::copy(root.join(f), dir.join(f)).unwrap();
    }
    let hills = GeoTiffSpec::geographic(101, 101, -105.3, 40.05, 0.001, 0.001, RasterType::Point);
    let height = |lat: f64, lon: f64| 1500.0 + 20.0 * libm::sin(300.0 * (lat + lon));
    std::fs::create_dir_all(dir.join("examples/terrain")).unwrap();
    std::fs::write(
        dir.join("examples/terrain/map.tif"),
        geotiff_bytes(&hills, height),
    )
    .unwrap();

    let edit = |text: &str, from: &str, to: &str| {
        assert_eq!(text.matches(from).count(), 1, "{from}");
        text.replace(from, to)
    };
    let gnss = include_str!("../../../examples/gnss_static.toml");
    let lasting = |ms: u32| edit(gnss, "\"100 ms\"", &format!("\"{ms} ms\""));
    let site = gnss.lines().find(|l| l.starts_with("position = ")).unwrap();
    // The new ephemerides start two hours early and arrive in this run.
    let turning = edit(
        &edit(
            &lasting(8),
            site,
            "position = { lat = 40.0, lon = -105.25, alt = \"FL100\" }\n\
         trajectory = { kind = \"maneuvers\", heading = \"80 deg\", speed = \"250 kt\", \
         maneuvers = [{ kind = \"turn\", bank = \"25 deg\", direction = \"right\", \
         by = \"30 deg\" }] }",
        ),
        "12:25:37Z",
        "13:59:42.074Z",
    );
    let reflecting = edit(
        &lasting(2),
        "[gnss]\n",
        "[terrain]\npath = \"terrain\"\n\n[propagation]\nreflection = {}\n\n[gnss]\n",
    );
    // The recording is not there yet when the run starts.
    let mixed = lasting(6)
        + r#"
[[platforms]]
name = "mast"
position = { lat = 40.01, lon = -105.25, alt = "1660 m HAE" }

[[emitters]]
name = "tone"
platform = "mast"
frequency = "1575.9 MHz"
power = "-90 dBm"
behavior = "always_on"
waveform = "cw"

[[emitters]]
name = "recorded"
platform = "mast"
frequency = "1575.0 MHz"
power = "-90 dBm"
behavior = "always_on"
waveform = "iq_file"
iq_file = { path = "iq/chirp_2msps", start = "2.5 ms", end = "loop", normalization = "full_scale", sample_rate = "2 MS/s" }
"#;
    [
        ("constellation", lasting(20)),
        ("turning", turning),
        ("reflecting", reflecting),
        ("mixed", mixed),
    ]
    .map(|(name, text)| {
        let file = dir.join(format!("examples/{name}.toml"));
        std::fs::write(&file, text).unwrap();
        (name, file)
    })
    .into()
}

/// Chips filtered on a worker or on any GPU, whole or split, give one run: the same
/// samples, truth and manifest hash, at every thread count, and each replays the other.
#[cfg(feature = "cuda")]
#[test]
fn satellites_render_the_same_on_every_device() {
    let info = sim(&["backend", "--json"], &[]);
    let info: serde_json::Value = serde_json::from_slice(&info.stdout).unwrap();
    let gpus: Vec<String> = info["devices"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|d| format!("cuda:{}", d["ordinal"]))
        .collect();
    if gpus.is_empty() {
        eprintln!("skipping satellites on GPUs: {}", info["unavailable"]);
        return;
    }
    let dir = temp("satellites");
    let mut setups: Vec<(String, &str, &str)> = Vec::new();
    for (gpu, threads) in gpus
        .iter()
        .flat_map(|g| ["1", "2", "7", "16"].map(|t| (g, t)))
    {
        setups.push((gpu.clone(), "channels", threads));
    }
    setups.push((format!("cpu,{}", gpus[0]), "split", "4"));
    if gpus.len() > 1 {
        setups.push((gpus.join(","), "split", "4"));
        setups.push((format!("cpu,{}", gpus.join(",")), "split", "7"));
    }
    let run = |file: &Path, out: &Path, extra: &[&str]| {
        let mut args = vec!["run", "--offline", file.to_str().unwrap()];
        args.extend(["--out", out.to_str().unwrap()]);
        args.extend_from_slice(extra);
        let r = sim(&args, &[]);
        assert!(r.status.success(), "{extra:?}: {}", text(&r.stderr));
        text(&r.stdout).replace(&out.display().to_string(), "<out>")
    };
    let replay = |out: &Path, backend: &str| {
        let manifest = out.join("run/manifest.json");
        let manifest = manifest.to_str().unwrap();
        let r = sim(&["replay", manifest, "--backend", backend], &[]);
        assert!(r.status.success(), "{backend}: {}", text(&r.stderr));
    };
    let check = |name: &str, file: &Path| {
        let cpu = dir.join(format!("{name}-cpu"));
        let reference = run(file, &cpu, &["--backend", "cpu", "--threads", "8"]);
        for (i, (backend, partition, threads)) in setups.iter().enumerate() {
            let out = dir.join(format!("{name}-{i}"));
            let extra = [
                "--backend",
                backend,
                "--partition",
                partition,
                "--threads",
                threads,
            ];
            assert_eq!(run(file, &out, &extra), reference, "{name} {extra:?}");
        }
        for gpu in &gpus {
            replay(&cpu, gpu);
        }
        replay(&dir.join(format!("{name}-0")), "cpu");
    };
    let scenes = chip_scenes(&dir);
    std::thread::scope(|scope| {
        for (name, file) in &scenes {
            scope.spawn(|| check(name, file));
        }
    });

    // A scene over its headroom is refused with the same words.
    let mixed = std::fs::read_to_string(dir.join("examples/mixed.toml")).unwrap();
    let loud = dir.join("examples/loud.toml");
    let louder = mixed.replacen("\"-90 dBm\"", "\"190 dBm\"", 1);
    std::fs::write(&loud, louder).unwrap();
    let error = |backend: &str| {
        let out = dir.join(format!("loud-{}", backend.replace(':', "-")));
        let (file, out) = (loud.to_str().unwrap(), out.to_str().unwrap());
        let r = sim(
            &["run", "--offline", file, "--out", out, "--backend", backend],
            &[],
        );
        assert!(!r.status.success());
        let all = text(&r.stderr);
        all.lines().last().unwrap().to_owned()
    };
    let expected = error("cpu");
    assert!(expected.contains("headroom"), "{expected}");
    for gpu in &gpus {
        assert_eq!(error(gpu), expected, "{gpu}");
    }
    std::fs::remove_dir_all(dir).unwrap();
}

/// `sim bench --profile` measures a machine profile that `dry-run` and `run` read, and a
/// bad profile is refused with a reason.
#[test]
fn a_machine_profile_is_measured_and_read() {
    let dir = temp("profile");
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("machine.json");
    let f = file.to_str().unwrap();
    let r = sim(
        &[
            "bench",
            "--backend",
            "cpu",
            "--no-sinks",
            "--block",
            "2000",
            "--repeats",
            "1",
            "--threads",
            "2",
            "--profile",
            f,
        ],
        &[],
    );
    assert!(r.status.success(), "{}", text(&r.stderr));
    let example = example();
    let estimate = |extra: &[&str]| {
        let mut args = vec!["dry-run", "--json", example.as_str()];
        args.extend_from_slice(extra);
        let r = sim(&args, &[]);
        assert!(r.status.success(), "{}", text(&r.stderr));
        let v: serde_json::Value = serde_json::from_slice(&r.stdout).unwrap();
        v["estimate"].clone()
    };
    let measured = estimate(&["--profile", f]);
    assert_eq!(measured["measured"], true);
    assert_eq!(measured["threads"], 2);
    assert!(measured["load"].as_f64().unwrap() > 0.0);
    let assumed = estimate(&["--threads", "3"]);
    assert_eq!(assumed["measured"], false);
    assert_eq!(assumed["threads"], 3);
    // A GPU that this machine need not have.
    let gpu = estimate(&["--backend", "cuda:7"]);
    let loads = gpu["loads"].as_array().unwrap();
    assert!(loads.iter().any(|l| l["name"] == "GPU cuda:7"), "{gpu}");

    let good = std::fs::read_to_string(&file).unwrap();
    let bad = dir.join("bad.json");
    let b = bad.to_str().unwrap();
    for (from, to, why) in [
        (
            "iqsim-machine-profile/1",
            "iqsim-machine-profile/9",
            "schema",
        ),
        ("\"solve\"", "\"slove\"", "unknown field `slove`"),
        (
            "\"threads\": 2",
            "\"threads\": 0",
            "threads must be from 1 to 4096",
        ),
        ("\"schema\"", "\"name\"", "not a machine profile"),
    ] {
        std::fs::write(&bad, good.replacen(from, to, 1)).unwrap();
        for args in [
            vec!["dry-run", "--profile", b, &example],
            vec!["run", "--offline", &example, "--out", b, "--profile", b],
        ] {
            let r = sim(&args, &[]);
            assert_eq!(r.status.code(), Some(1), "{args:?}");
            assert!(text(&r.stderr).contains(why), "{}", text(&r.stderr));
        }
    }
    std::fs::remove_dir_all(dir).unwrap();
}
