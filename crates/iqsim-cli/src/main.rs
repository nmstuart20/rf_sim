//! Command-line entry point for the simulator.
//! Per the plan section "Interfaces" (CLI), this binary will expose scenario
//! linting, capacity dry runs, execution, and verified replay.
//! `sim lint`, `sim dry-run`, `sim run`, `sim replay`, `sim bundle` and `sim new` are
//! implemented. `sim serve` provides a local map editor and operator console.
//! `sim bundle` packs a run with the inputs it permits for replay on an
//! air-gapped machine (`sim replay --bundle`).
//! `sim receive framed|vita` are the reference consumers of the strict
//! framed ZMQ and VITA-49 sinks, and `sim bridge gnuradio` adapts a framed stream to
//! GNU Radio's ZMQ PULL Source (`docs/transport.md`).
//!
//! Dependencies: iqsim-runtime, iqsim-control, iqsim-hil, iqsim-scenario, iqsim-contracts,
//! iqsim-io (reference consumers), iqsim-core (reported-time formatting),
//! iqsim-terrain and iqsim-geo (local relief), and
//! iqsim-render-cuda with the `cuda` feature (off by default).

#![forbid(unsafe_code)]

mod backend;
mod hil;
mod serve;

use std::env;
use std::ffi::OsString;
use std::fs;
use std::process::ExitCode;

const USAGE: &str = "Usage: sim <COMMAND>

Commands:
  serve [--port <PORT>] [--out <DIR>]    Offline map editor on 127.0.0.1 (port 8080)
    [--terrain <DIR>] [--library <DIR>]  Local elevation tiles and starter library
    [--backend <B>] [--threads <N>]      Auto offers usable GPUs and CPU in the browser
    [--partition <P>] [--finalize <F>]   Serve options except port are editable in the browser
    [--profile <FILE>]                   Machine profile for the real-time estimate
    [--navigation <FILE>]                Offer GPS satellites from a RINEX navigation file
    [--live-iq tcp://<HOST:PORT>]        Offer live raw IQ: ZMQ PUB, one port per channel
    [--positions <ADDRESS:PORT>]         Show positions that a receiver sends over UDP
  lint [--realtime|--offline] <FILE>     Validate a scenario file: errors, warnings and
                                         the output budget (pacing: the file's run_mode)
  dry-run [--realtime|--offline] <FILE>  Run behavior and geometry without rendering:
    [--json] [--bin <SECONDS>]           link visibility and SNR, out-of-band emitters,
                                         fit splits, render cost, the output budget and
    [--profile <FILE>] [--threads <N>]   whether the run keeps up with real time, on the
    [--backend <B>]                      machine of a profile or a typical one
  run --offline <FILE> --out <DIR>       Render a scenario as fast as possible into DIR
    [--control ENDPOINT [--telemetry ENDPOINT]]  Wait for a native Start command
  run --realtime <FILE> --out <DIR>      Pace output with hard deadlines (sdr_rx needs sim-uhd)
    [--control ENDPOINT [--telemetry ENDPOINT]]  Wait for a native Start command
    [--profile <FILE>]                   Machine profile for the estimate shown at the start
  run --hil <FILE> --out <DIR>           Transmit the scenario's [[hil.tx]] antenna ports on
    [--control ENDPOINT [--telemetry ENDPOINT]]  radios (UHD), paced by the radios; other
                                         outputs as usual (needs a `uhd` build: sim-uhd)
  hil probe [--json]                     Show the build's UHD support and the radios found
  calibrate --model <M> --serial <S>     Step frequency and gain transmitting a CW tone,
    --frequencies <F,..|A:B:STEP>        read the measured dBm from stdin and write (or
    --gains <G,..|A:B:STEP> --out <FILE> update) the radio's calibration table
    [--channel N] [--antenna A] [--args UHD_ARGS] [--backoff 10dB]
    [--tone-offset 100kHz] [--rate 1MS/s] [--instrument TEXT] [--yes]
  replay <MANIFEST>                      Verify a run's inputs, re-render it and compare
    [--library-bundle <DIR>]             Take library items only from DIR (e.g. the run's
                                         run/library), verified against the manifest
  replay --bundle <DIR>                  Replay a bundle made by `sim bundle`, reading
                                         every input from it (no other files)
  bundle <MANIFEST> --out <DIR>          Copy a run's manifest, event log, scenario and
                                         every input asset and library item it permits
                                         into DIR, for replay on another machine
  new --template <NAME> <DIR>            Create DIR/scenario.toml from a scenario template
    [--library <LIBDIR>]...              Look in LIBDIR/scenarios first (then
                                         $IQSIM_LIBRARY_PATH, then the starter library)
  new --list [--library <LIBDIR>]...     List the scenario templates found
  receive framed <ENDPOINT> --consumer <NAME> [--out <DIR>] [--timeout <SECONDS>]
                                         Reference strict consumer: READY, check, ACK,
                                         confirm the end of stream; optionally save raw IQ
  receive vita <IP:PORT> [--strict] [--idle <SECONDS>]
                                         Reference VITA-49 consumer: report gaps,
                                         reordering and duplicates until the link is idle
  bridge gnuradio <ENDPOINT> --consumer <NAME> --push <ENDPOINT> [--stream <ID>] [--tags]
                                         Strict consumer that forwards one stream to a
                                         GNU Radio ZMQ PULL Source (optionally with tags)
  backend [--json]                       Show the build's CUDA support and the GPUs found
  bench [--out <FILE>] [--no-sinks]      Measure render throughput per device (synthetic
    [--block <SAMPLES>] [--repeats <N>]  dense, sparse, satellite), host<->GPU copies,
    [--sink-blocks <N>]                  real-time margins at 10 and 100 MS/s and each
                                         software sink's delivery; write a JSON report
    [--profile <FILE>]                   Also measure this machine and write its profile for
                                         dry-run, run and serve (docs/performance.md).
                                         Devices: --backend

Options:
  -h, --help       Print help
  -V, --version    Print version
  --threads <N>    Render threads for run, serve and replay (output does not depend on it)
  --backend <B>    Render devices for run, serve, replay and bench: auto (default; every CUDA
                   device that loads when built with cuda, else the CPU, logged), or a
                   comma-separated list of cpu, cuda (device 0) and cuda:N (fail if one
                   is unavailable). Output does not depend on it.
  --partition <P>  Spread streams over the devices: auto (default; whole channels,
                   splitting a channel's emitters only when no device can carry it),
                   channels or split (every stream over every device)
  --finalize <F>   Where receiver effects run: owner (default; the device holding a
                   whole channel) or host

Exit status: 0 success (warnings allowed), 1 lint, dry-run, run, replay or receive
             failure, 2 usage error,
             3 producer underrun or radio underflow, 4 required delivery timeout,
             required sink failure or radio failure.";

/// Takes `--realtime` or `--offline` out of `args` (at most one).
fn take_pacing(args: &mut Vec<OsString>) -> Result<Option<bool>, String> {
    let mut pacing = None;
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--realtime" || args[i] == "--offline" {
            if pacing.is_some() {
                return Err("choose at most one of --realtime and --offline".to_owned());
            }
            pacing = Some(args[i] == "--realtime");
            args.remove(i);
        } else {
            i += 1;
        }
    }
    Ok(pacing)
}

/// (errors, warnings) of a diagnostic list.
fn counts(diagnostics: &[iqsim_scenario::Diagnostic]) -> (usize, usize) {
    let errors = diagnostics.iter().filter(|d| d.is_error()).count();
    (errors, diagnostics.len() - errors)
}

/// "3 warnings".
fn plural(n: usize, what: &str) -> String {
    format!("{n} {what}{}", if n == 1 { "" } else { "s" })
}

/// `sim lint [--realtime|--offline] <FILE>`: diagnostics go to stderr as
/// `file:line:col: error: ...` (or `warning:`) with a `help:` line; errors fail.
fn lint_source(
    source: &str,
    shown: &str,
    base: &std::path::Path,
    pacing: Option<bool>,
) -> (usize, usize, String) {
    let iqsim_scenario::Load { sources, result } = iqsim_scenario::load(
        source,
        shown,
        base,
        &iqsim_scenario::LibrarySearch::Scenario,
    );
    let diagnostics = match result {
        Ok(loaded) => {
            let realtime = pacing.unwrap_or_else(|| iqsim_scenario::is_realtime(&loaded.scenario));
            let mut all = loaded.warnings;
            match iqsim_runtime::dry_run::lint_advisories(
                &loaded.scenario,
                base,
                source.len(),
                realtime,
            ) {
                Ok(advisories) => all.extend(advisories),
                Err(e) => {
                    return (1, 0, format!("{shown}: error: {e}\n"));
                }
            }
            // In file order: the scenario's spans come first, then each library file.
            all.sort_by_key(|d| {
                d.span
                    .as_ref()
                    .map_or((usize::MAX, 0), |s| (s.start, s.end))
            });
            all
        }
        Err(diagnostics) => diagnostics,
    };
    let text = diagnostics.iter().map(|d| sources.render(d)).collect();
    let (errors, warnings) = counts(&diagnostics);
    (errors, warnings, text)
}

fn lint(mut args: Vec<OsString>) -> ExitCode {
    let pacing = match take_pacing(&mut args) {
        Ok(p) => p,
        Err(e) => return usage_error(&format!("lint: {e}")),
    };
    let path = match args.as_slice() {
        [path] if !path.to_string_lossy().starts_with('-') => path.clone(),
        [] => return usage_error("lint: missing <FILE>"),
        _ => return usage_error("lint: takes exactly one <FILE>"),
    };
    let shown = path.to_string_lossy();
    let source = match fs::read_to_string(&path) {
        Ok(source) => source,
        Err(error) => {
            eprintln!("{shown}: error: cannot read the scenario: {error}");
            return ExitCode::FAILURE;
        }
    };
    // Relative library paths are taken from the scenario file's real directory, as
    // `sim run` does (a symlinked scenario resolves from its target's directory).
    let real = fs::canonicalize(&path).unwrap_or_else(|_| std::path::PathBuf::from(&path));
    let base = real
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(std::path::Path::new("."));
    let (errors, warnings, text) = lint_source(&source, &shown, base, pacing);
    eprint!("{text}");
    if errors > 0 {
        eprintln!(
            "{shown}: {}, {}",
            plural(errors, "error"),
            plural(warnings, "warning")
        );
        ExitCode::FAILURE
    } else if warnings == 0 {
        println!("{shown}: ok");
        ExitCode::SUCCESS
    } else {
        println!("{shown}: ok ({})", plural(warnings, "warning"));
        ExitCode::SUCCESS
    }
}

/// `sim dry-run [--realtime|--offline] [--json] [--bin <SECONDS>] <FILE>`: the report
/// goes to stdout (text or JSON); errors in it fail.
fn dry_run(mut args: Vec<OsString>) -> ExitCode {
    let pacing = match take_pacing(&mut args) {
        Ok(p) => p,
        Err(e) => return usage_error(&format!("dry-run: {e}")),
    };
    let threads = args.iter().any(|a| a == "--threads");
    let threads = match take_threads(&mut args) {
        Ok(o) => threads.then_some(o.threads),
        Err(e) => return usage_error(&format!("dry-run: {e}")),
    };
    let parsed = match Args::parse(&args, &["json"]).and_then(|a| {
        a.check(&["json", "bin", "profile", "backend"], 1)?;
        Ok(a)
    }) {
        Ok(a) => a,
        Err(e) => return usage_error(&format!("dry-run: {e}")),
    };
    let bin_ps = match parsed.value("bin") {
        None => None,
        Some(_) => match parsed.seconds("bin", 0.1) {
            Ok(d) => Some(i64::try_from(d.as_nanos().saturating_mul(1000)).unwrap_or(i64::MAX)),
            Err(e) => return usage_error(&format!("dry-run: {e}")),
        },
    };
    let devices = match parsed.value("backend").map(estimate_devices).transpose() {
        Ok(d) => d.flatten(),
        Err(e) => return usage_error(&format!("dry-run: {e}")),
    };
    let profile = match read_profile(parsed.value("profile").map(OsString::from)) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("sim dry-run: error: {e}");
            return ExitCode::FAILURE;
        }
    };
    let options = iqsim_runtime::DryRunOptions {
        realtime: pacing,
        bin_ps,
        profile,
        threads,
        devices,
    };
    match iqsim_runtime::dry_run(std::path::Path::new(&parsed.positional[0]), options) {
        Ok(report) => {
            if parsed.flag("json") {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&report.json()).expect("JSON serializes")
                );
            } else {
                print!("{}", report.text());
            }
            if report.has_errors() {
                ExitCode::FAILURE
            } else {
                ExitCode::SUCCESS
            }
        }
        Err(e) => {
            if parsed.flag("json") {
                // A failure is still one JSON object on stdout, for tools.
                let failure = serde_json::json!({
                    "schema": "iqsim-dry-run/1",
                    "scenario": parsed.positional[0],
                    "failed": true,
                    "error": e.to_string(),
                });
                println!(
                    "{}",
                    serde_json::to_string_pretty(&failure).expect("JSON serializes")
                );
            }
            eprintln!("sim dry-run: error: {e}");
            ExitCode::FAILURE
        }
    }
}

/// The devices of `--backend` for the real-time estimate, which opens none of them:
/// `None` leaves the choice to the scenario or the profile.
fn estimate_devices(choice: &str) -> Result<Option<Vec<String>>, String> {
    if choice == "auto" {
        return Ok(None);
    }
    let mut out: Vec<String> = Vec::new();
    for item in choice.split(',') {
        let id = match item {
            "cuda" => "cuda:0",
            "cpu" => "cpu",
            gpu if gpu
                .strip_prefix("cuda:")
                .is_some_and(|n| n.parse::<usize>().is_ok()) =>
            {
                gpu
            }
            other => {
                return Err(format!(
                    "unknown backend {other:?}: expected auto, or a comma-separated list of cpu, cuda and cuda:N"
                ));
            }
        };
        if out.iter().any(|o| o == id) {
            return Err(format!("backend {item:?} is listed twice"));
        }
        out.push(id.to_owned());
    }
    Ok(Some(out))
}

/// Reads the machine profile of `--profile`, if one was given.
fn read_profile(path: Option<OsString>) -> Result<Option<iqsim_runtime::Profile>, String> {
    path.map(|p| iqsim_runtime::Profile::read(p.as_ref()))
        .transpose()
}

/// Takes `--profile FILE` out of `args`.
fn take_profile(args: &mut Vec<OsString>) -> Result<Option<OsString>, String> {
    let Some(i) = args.iter().position(|a| a == "--profile") else {
        return Ok(None);
    };
    let file = args.get(i + 1).cloned().ok_or("--profile needs a file")?;
    args.drain(i..i + 2);
    Ok(Some(file))
}

/// Splits `--threads N` and `--backend B` out of `args`. A malformed option is a usage
/// error (status 2); a requested GPU that cannot be used fails the command (status 1).
fn take_run_options(
    args: &mut Vec<OsString>,
    command: &str,
) -> Result<(iqsim_runtime::RunOptions, String), ExitCode> {
    let mut options = take_threads(args).map_err(|e| usage_error(&format!("{command}: {e}")))?;
    match backend::take_backend(args, &mut options) {
        Ok(choice) => Ok((options, choice)),
        Err(backend::Refusal::Usage(e)) => Err(usage_error(&format!("{command}: {e}"))),
        Err(backend::Refusal::Unavailable(e)) => {
            eprintln!("sim {command}: error: {e}");
            Err(ExitCode::FAILURE)
        }
    }
}

/// Splits `--threads N` out of `args`.
fn take_threads(args: &mut Vec<OsString>) -> Result<iqsim_runtime::RunOptions, String> {
    let mut options = iqsim_runtime::RunOptions::default();
    if let Some(i) = args.iter().position(|a| a == "--threads") {
        let value = args
            .get(i + 1)
            .and_then(|v| v.to_str())
            .and_then(|v| v.parse::<usize>().ok())
            .filter(|&n| (1..=256).contains(&n))
            .ok_or("--threads needs a number from 1 to 256")?;
        options.threads = value;
        args.drain(i..i + 2);
    }
    Ok(options)
}

/// Takes the number after `name` out of `args`.
fn take_number(
    args: &mut Vec<OsString>,
    name: &str,
    range: std::ops::RangeInclusive<u64>,
) -> Result<Option<u64>, String> {
    let Some(i) = args.iter().position(|a| a == name) else {
        return Ok(None);
    };
    let value = args
        .get(i + 1)
        .and_then(|v| v.to_str())
        .and_then(|v| v.parse::<u64>().ok())
        .filter(|n| range.contains(n))
        .ok_or_else(|| {
            format!(
                "{name} needs a number from {} to {}",
                range.start(),
                range.end()
            )
        })?;
    args.drain(i..i + 2);
    Ok(Some(value))
}

/// `sim bench`: device throughput, transfer rates, margins and sink delivery.
fn bench(mut args: Vec<OsString>) -> ExitCode {
    use iqsim_runtime::bench::{BenchConfig, bench_devices, cpu_device, device_json, summary};
    let (options, _) = match take_run_options(&mut args, "bench") {
        Ok(o) => o,
        Err(code) => return code,
    };
    let mut config = BenchConfig::default();
    let profile = match take_profile(&mut args) {
        Ok(p) => p,
        Err(e) => return usage_error(&format!("bench: {e}")),
    };
    let parsed = (|| -> Result<(Option<OsString>, bool, u64), String> {
        if let Some(n) = take_number(&mut args, "--block", 1000..=iqsim_core::MAX_BLOCK_LEN)? {
            config.block_len = n;
        }
        if let Some(n) = take_number(&mut args, "--repeats", 1..=10_000)? {
            config.repeats = n as u32;
        }
        let sink_blocks = take_number(&mut args, "--sink-blocks", 10..=1_000_000)?.unwrap_or(500);
        let sinks = match args.iter().position(|a| a == "--no-sinks") {
            Some(i) => {
                args.remove(i);
                false
            }
            None => true,
        };
        let out = match args.iter().position(|a| a == "--out") {
            Some(i) => {
                let v = args.get(i + 1).cloned().ok_or("--out needs a file")?;
                args.drain(i..i + 2);
                Some(v)
            }
            None => None,
        };
        if let Some(a) = args.first() {
            return Err(format!("unexpected argument {}", a.to_string_lossy()));
        }
        Ok((out, sinks, sink_blocks))
    })();
    let (out, sinks, sink_blocks) = match parsed {
        Ok(p) => p,
        Err(e) => return usage_error(&format!("bench: {e}")),
    };
    // Always the CPU, then every other device the backend option opened.
    let mut devices = vec![cpu_device(options.threads)];
    if let Some(b) = &options.backend {
        devices.extend(
            b.devices
                .iter()
                .filter(|d| d.desc().kind.name() != "cpu")
                .cloned(),
        );
    }
    let results = match bench_devices(&devices, &config) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("sim bench: error: {e}");
            return ExitCode::FAILURE;
        }
    };
    print!("{}", summary(&results, &config));
    if let Some(path) = profile {
        let copies = |id: &str| {
            let t = results.iter().find(|r| r.id == id)?.transfer?;
            Some((t.h2d_bytes_per_s, t.d2h_bytes_per_s))
        };
        let written =
            iqsim_runtime::estimate::calibrate::measure(&devices, &copies, options.threads)
                .and_then(|p| {
                    let text = serde_json::to_string_pretty(&p).map_err(|e| e.to_string())?;
                    fs::write(&path, text + "\n")
                        .map_err(|e| format!("{}: {e}", path.to_string_lossy()))
                });
        if let Err(e) = written {
            eprintln!("sim bench: error: {e}");
            return ExitCode::FAILURE;
        }
        println!("machine profile: {}", path.to_string_lossy());
    }
    let mut sink_reports = Vec::new();
    if sinks {
        for (label, rate) in &config.rates {
            for sink in iqsim_io::bench::BenchSink::ALL {
                let sink_config = iqsim_io::bench::SinkBenchConfig {
                    rate_sps: *rate,
                    streams: 1,
                    block_len: (*rate / 1000) as usize,
                    blocks: sink_blocks,
                    cf32: false,
                    // The recorder exclusively creates and cleans up its own child.
                    dir: std::env::temp_dir(),
                };
                let report = match iqsim_io::bench::bench_sink(sink, &sink_config) {
                    Ok(r) => {
                        println!(
                            "sink {:12} {label:9} {:>4} MS/s: {:.0} MB/s sent, overhead {:.2}%, margin p50 {:.3} ms p99 {:.3} ms, {} late, unpaced {:.0} MB/s",
                            sink.name(),
                            rate / 1_000_000,
                            r.sent_bytes_per_s / 1e6,
                            100.0 * r.overhead_fraction,
                            r.margin_ns.p50 / 1e6,
                            r.margin_ns.p99 / 1e6,
                            r.late_blocks,
                            r.unpaced_bytes_per_s / 1e6
                        );
                        let mut j = r.to_json();
                        j["label"] = serde_json::json!(label);
                        j
                    }
                    Err(e) => {
                        println!("sink {:12} {label:9}: failed: {e}", sink.name());
                        serde_json::json!({ "sink": sink.name(), "label": label, "rate_sps": rate, "error": e })
                    }
                };
                sink_reports.push(report);
            }
        }
    }
    let report = serde_json::json!({
        "sim_version": env!("CARGO_PKG_VERSION"),
        "features": FEATURES,
        "threads": options.threads,
        "config": {
            "block_len": config.block_len,
            "dense_paths": config.dense_paths,
            "sparse_paths": config.sparse_paths,
            "repeats": config.repeats,
            "sink_blocks": if sinks { Some(sink_blocks) } else { None },
            "rates": config.rates.iter().map(|(l, r)| serde_json::json!({"label": l, "rate_sps": r})).collect::<Vec<_>>(),
        },
        "devices": results.iter().map(|r| device_json(r, &config)).collect::<Vec<_>>(),
        "sinks": sink_reports,
    });
    if let Some(path) = out {
        let text = serde_json::to_string_pretty(&report).expect("JSON serializes");
        if let Err(e) = fs::write(&path, text + "\n") {
            eprintln!("sim bench: error: {}: {e}", path.to_string_lossy());
            return ExitCode::FAILURE;
        }
        println!("report: {}", path.to_string_lossy());
    }
    ExitCode::SUCCESS
}

/// How `sim run` paces the pipeline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Pacing {
    /// As fast as possible.
    Offline,
    /// The wall clock.
    Realtime,
    /// The radios' backpressure.
    Hil,
}

/// Record a scenario using the selected pacer.
fn run(mut args: Vec<OsString>) -> ExitCode {
    let (options, _) = match take_run_options(&mut args, "run") {
        Ok(o) => o,
        Err(code) => return code,
    };
    let profile = match take_profile(&mut args) {
        Ok(p) => p,
        Err(e) => return usage_error(&format!("run: {e}")),
    };
    let profile = match read_profile(profile) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("sim run: {e}");
            return ExitCode::FAILURE;
        }
    };
    let mut run = None;
    let mut control = None;
    let mut telemetry = None;
    let mut out = None;
    let mut file = None;
    let mut i = 0;
    while i < args.len() {
        let a = &args[i];
        if a == "--offline" || a == "--realtime" || a == "--hil" {
            if run.is_some() {
                return usage_error("run: choose exactly one pacing mode");
            }
            run = Some(if a == "--hil" {
                Pacing::Hil
            } else if a == "--realtime" {
                Pacing::Realtime
            } else {
                Pacing::Offline
            });
        } else if a == "--control" || a == "--telemetry" {
            let Some(address) = args.get(i + 1).and_then(|x| x.to_str()) else {
                return usage_error("run: missing endpoint");
            };
            let slot = if a == "--control" {
                &mut control
            } else {
                &mut telemetry
            };
            if slot.replace(address).is_some() {
                return usage_error("run: duplicate endpoint");
            }
            i += 1;
        } else if a == "--out" {
            let Some(dir) = args.get(i + 1) else {
                return usage_error("run: --out needs a directory");
            };
            out = Some(dir.clone());
            i += 1;
        } else if a.to_string_lossy().starts_with('-') || file.is_some() {
            return usage_error(&format!("run: unexpected argument {}", a.to_string_lossy()));
        } else {
            file = Some(a.clone());
        }
        i += 1;
    }
    let Some(run) = run else {
        return usage_error("run: choose --offline, --realtime or --hil");
    };
    let radios = if run == Pacing::Hil {
        match hil::uhd_opener() {
            Ok(o) => Some(o),
            Err(e) => return usage_error(&format!("run --hil: {e}")),
        }
    } else {
        None
    };
    let (Some(file), Some(out)) = (file, out) else {
        return usage_error("run: needs a scenario <FILE> and --out <DIR>");
    };
    if telemetry.is_some() && control.is_none() {
        return usage_error("run: --telemetry requires --control");
    }
    let prepared = match iqsim_runtime::prepare_run(file.as_ref(), options, run != Pacing::Offline)
    {
        Ok(p) => p,
        Err(e) => {
            eprintln!("sim run: {e}");
            return ExitCode::FAILURE;
        }
    };
    if prepared.rx_config().is_some() && run != Pacing::Realtime {
        return usage_error("sdr_rx needs --realtime");
    }
    eprint!("{}", prepared.budget_warnings());
    if run != Pacing::Offline {
        // Advice only: a run that the estimate doubts still starts (contracts §34).
        match prepared.estimate(profile.as_ref(), std::time::Duration::from_secs(1)) {
            Ok(e) => eprint!("sim run: real time, {}:\n{}", e.basis(), e.text()),
            Err(e) => eprintln!("sim run: no real-time estimate: {e}"),
        }
    }
    let result = if let Some(address) = control {
        let mut service = match iqsim_control::Server::bind(address, telemetry) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("sim run: {e}");
                return ExitCode::FAILURE;
            }
        };
        match radios {
            Some((opener, version)) => {
                hil::record(prepared, out.as_ref(), Some(&mut service), opener, version)
            }
            None => hil::receive(prepared, out.as_ref(), Some(&mut service)),
        }
    } else {
        match radios {
            Some((opener, version)) => hil::record(prepared, out.as_ref(), None, opener, version),
            None => hil::receive(prepared, out.as_ref(), None),
        }
    };
    match result {
        Ok(m) => {
            for w in &m.warnings {
                eprintln!("warning: {w}");
            }
            for o in &m.outputs {
                println!(
                    "{}: {} samples, sha256 {}",
                    o.path, o.sample_count, o.sha256
                );
            }
            println!(
                "{}: manifest {}",
                std::path::Path::new(&out)
                    .join("run/manifest.json")
                    .display(),
                m.deterministic_sha256()
            );
            ExitCode::SUCCESS
        }
        Err(e) => {
            if control.is_some() {
                eprintln!("sim run: incomplete controlled run");
            }
            eprintln!("sim run: error: {e}");
            match e {
                iqsim_runtime::RunError::Underrun { .. }
                | iqsim_runtime::RunError::DeviceUnderflow { .. } => ExitCode::from(3),
                iqsim_runtime::RunError::DeliveryTimeout { .. }
                | iqsim_runtime::RunError::Sink { .. }
                | iqsim_runtime::RunError::Hardware { .. } => ExitCode::from(4),
                _ => ExitCode::FAILURE,
            }
        }
    }
}

/// `sim replay <MANIFEST> [--library-bundle <DIR>]` or `sim replay --bundle <DIR>`.
fn replay(mut args: Vec<OsString>) -> ExitCode {
    let (options, _) = match take_run_options(&mut args, "replay") {
        Ok(o) => o,
        Err(code) => return code,
    };
    if let Some(i) = args.iter().position(|a| a == "--bundle") {
        let Some(dir) = args.get(i + 1).cloned() else {
            return usage_error("replay: --bundle needs a directory");
        };
        args.drain(i..i + 2);
        if !args.is_empty() {
            return usage_error("replay: --bundle takes no <MANIFEST> or other option");
        }
        let shown = dir.to_string_lossy();
        return match iqsim_runtime::replay_bundle(dir.as_ref(), options) {
            Ok(r) => {
                println!(
                    "{shown}: bundle replay ok, {} outputs match (manifest {})",
                    r.outputs_matched, r.deterministic_sha256
                );
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("sim replay: error: {e}");
                ExitCode::FAILURE
            }
        };
    }
    let mut bundle = None;
    if let Some(i) = args.iter().position(|a| a == "--library-bundle") {
        let Some(dir) = args.get(i + 1).cloned() else {
            return usage_error("replay: --library-bundle needs a directory");
        };
        bundle = Some(dir);
        args.drain(i..i + 2);
    }
    let [manifest] = args.as_slice() else {
        return usage_error("replay: takes exactly one <MANIFEST>");
    };
    let bundle = bundle.as_ref().map(std::path::Path::new);
    match iqsim_runtime::replay_with(manifest.as_ref(), options, bundle) {
        Ok(r) => {
            println!(
                "{}: replay ok, {} outputs match (manifest {})",
                manifest.to_string_lossy(),
                r.outputs_matched,
                r.deterministic_sha256
            );
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("sim replay: error: {e}");
            ExitCode::FAILURE
        }
    }
}

/// `sim bundle <MANIFEST> --out <DIR>`.
fn bundle(mut args: Vec<OsString>) -> ExitCode {
    let mut out = None;
    if let Some(i) = args.iter().position(|a| a == "--out") {
        let Some(dir) = args.get(i + 1).cloned() else {
            return usage_error("bundle: --out needs a directory");
        };
        out = Some(dir);
        args.drain(i..i + 2);
    }
    let Some(out) = out else {
        return usage_error("bundle: missing --out <DIR>");
    };
    let manifest = match args.as_slice() {
        [m] if !m.to_string_lossy().starts_with('-') => m.clone(),
        [] => return usage_error("bundle: missing <MANIFEST>"),
        _ => return usage_error("bundle: takes exactly one <MANIFEST> and --out <DIR>"),
    };
    match iqsim_runtime::write_bundle(manifest.as_ref(), out.as_ref()) {
        Ok(report) => {
            let count = |role| report.index.files.iter().filter(|f| f.role == role).count();
            use iqsim_runtime::bundle::BundleRole;
            println!(
                "{}: bundle of manifest {}: scenario, {}, {}, {} event log, {} bytes",
                out.to_string_lossy(),
                report.index.manifest_deterministic_sha256,
                plural(count(BundleRole::Asset), "input asset"),
                plural(count(BundleRole::LibraryItem), "library item"),
                count(BundleRole::EventLog),
                report.total_bytes
            );
            println!(
                "replay it with: sim replay --bundle {}",
                out.to_string_lossy()
            );
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("sim bundle: error: {e}");
            ExitCode::FAILURE
        }
    }
}

/// Enabled cargo features of this binary, sorted.
const FEATURES: &[&str] = &[
    #[cfg(feature = "cuda")]
    "cuda",
    #[cfg(feature = "uhd")]
    "uhd",
];

/// Library roots searched for scenario templates: `--library` directories in order,
/// then `$IQSIM_LIBRARY_PATH` (colon-separated), then the starter library installed
/// beside the executable (`<bin>/../share/iqsim/library`) or, in a development build,
/// the workspace's `library/`. Only existing directories are kept.
fn template_roots(explicit: &[String]) -> Vec<std::path::PathBuf> {
    use std::path::PathBuf;
    let mut roots: Vec<PathBuf> = explicit.iter().map(PathBuf::from).collect();
    if let Some(var) = env::var_os("IQSIM_LIBRARY_PATH") {
        roots.extend(env::split_paths(&var).filter(|p| !p.as_os_str().is_empty()));
    }
    if let Some(bin) = env::current_exe()
        .ok()
        .and_then(|e| e.parent().map(PathBuf::from))
    {
        roots.push(bin.join("../share/iqsim/library"));
    }
    roots.push(PathBuf::from(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../library"
    )));
    let mut seen = Vec::new();
    for r in roots {
        if let Ok(c) = fs::canonicalize(&r)
            && c.is_dir()
            && !seen.contains(&c)
        {
            seen.push(c);
        }
    }
    seen
}

/// Scenario template names under `roots`, sorted, each with the root that wins it.
fn list_templates(roots: &[std::path::PathBuf]) -> Vec<(String, std::path::PathBuf)> {
    let mut found: Vec<(String, std::path::PathBuf)> = Vec::new();
    for root in roots {
        let Ok(entries) = fs::read_dir(root.join(iqsim_scenario::SCENARIO_TEMPLATE_DIR)) else {
            continue;
        };
        for e in entries.flatten() {
            let path = e.path();
            if path.extension().is_some_and(|x| x == "toml")
                && let Some(stem) = path.file_stem().and_then(|s| s.to_str())
                && !found.iter().any(|(n, _)| n == stem)
            {
                found.push((stem.to_owned(), path));
            }
        }
    }
    found.sort();
    found
}

/// `sim new --template <NAME> <DIR> [--library <LIBDIR>]...` and `sim new --list`.
fn new(args: &[OsString]) -> ExitCode {
    let parsed = match Args::parse(args, &["list"]) {
        Ok(p) => p,
        Err(e) => return usage_error(&format!("new: {e}")),
    };
    let mut libraries = Vec::new();
    let mut template = None;
    let mut list = false;
    for (name, value) in &parsed.options {
        match (name.as_str(), value) {
            ("library", Some(v)) => libraries.push(v.clone()),
            ("template", Some(v)) if template.is_none() => template = Some(v.clone()),
            ("list", None) => list = true,
            _ => return usage_error(&format!("new: unexpected option --{name}")),
        }
    }
    let roots = template_roots(&libraries);
    let found = list_templates(&roots);
    if list {
        if template.is_some() || !parsed.positional.is_empty() {
            return usage_error("new: --list takes only --library");
        }
        for (name, path) in &found {
            println!("{name}\t{}", path.display());
        }
        return ExitCode::SUCCESS;
    }
    let (Some(template), [dir]) = (template, parsed.positional.as_slice()) else {
        return usage_error("new: needs --template <NAME> and one <DIR>");
    };
    let Some((_, path)) = found.iter().find(|(n, _)| *n == template) else {
        let names: Vec<&str> = found.iter().map(|(n, _)| n.as_str()).collect();
        let searched: Vec<String> = roots.iter().map(|r| r.display().to_string()).collect();
        eprintln!(
            "sim new: error: no scenario template \"{template}\" (searched {}; found: {})",
            if searched.is_empty() {
                "nothing".to_owned()
            } else {
                searched.join(", ")
            },
            if names.is_empty() {
                "none".to_owned()
            } else {
                names.join(", ")
            }
        );
        return ExitCode::FAILURE;
    };
    let dir = std::path::Path::new(dir);
    match fs::read_dir(dir).map(|mut entries| entries.next().is_some()) {
        Ok(true) => {
            eprintln!("sim new: error: {} is not empty", dir.display());
            return ExitCode::FAILURE;
        }
        Ok(false) => {}
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => {
            eprintln!("sim new: error: {}: {e}", dir.display());
            return ExitCode::FAILURE;
        }
    }
    let text = match fs::read_to_string(path) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("sim new: error: {}: {e}", path.display());
            return ExitCode::FAILURE;
        }
    };
    let template_dir = path.parent().unwrap_or(std::path::Path::new("."));
    let name = dir
        .file_name()
        .and_then(|n| n.to_str())
        .filter(|n| !n.is_empty())
        .unwrap_or(&template)
        .to_owned();
    let scenario = match iqsim_scenario::instantiate_template(&text, template_dir, &name) {
        Ok(s) => s,
        Err(d) => {
            eprint!("{}", d.render(&path.display().to_string(), &text));
            return ExitCode::FAILURE;
        }
    };
    let out = dir.join("scenario.toml");
    // The new scenario must lint clean where it will live (its library paths are now
    // absolute, so the directory need not exist yet).
    let iqsim_scenario::Load { sources, result } = iqsim_scenario::load(
        &scenario,
        &out.display().to_string(),
        dir,
        &iqsim_scenario::LibrarySearch::Scenario,
    );
    if let Err(diagnostics) = result {
        for d in &diagnostics {
            eprint!("{}", sources.render(d));
        }
        eprintln!("sim new: error: template \"{template}\" does not lint clean; nothing written");
        return ExitCode::FAILURE;
    }
    // `create_new`: never replace a file, even one that appeared since the check.
    let written = fs::create_dir_all(dir).and_then(|()| {
        use std::io::Write;
        fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&out)?
            .write_all(scenario.as_bytes())
    });
    if let Err(e) = written {
        eprintln!("sim new: error: {}: {e}", out.display());
        return ExitCode::FAILURE;
    }
    println!(
        "{}: created from template {template} ({})",
        out.display(),
        path.display()
    );
    ExitCode::SUCCESS
}

/// `--name VALUE` options and positional arguments, in order.
struct Args {
    positional: Vec<String>,
    options: Vec<(String, Option<String>)>,
}

impl Args {
    /// Splits `args`; `flags` take no value.
    fn parse(args: &[OsString], flags: &[&str]) -> Result<Self, String> {
        let mut out = Args {
            positional: Vec::new(),
            options: Vec::new(),
        };
        let mut i = 0;
        while i < args.len() {
            let a = args[i].to_str().ok_or("arguments must be UTF-8")?;
            if let Some(name) = a.strip_prefix("--") {
                if flags.contains(&name) {
                    out.options.push((name.to_owned(), None));
                } else {
                    let v = args
                        .get(i + 1)
                        .and_then(|v| v.to_str())
                        .ok_or(format!("--{name} needs a value"))?;
                    out.options.push((name.to_owned(), Some(v.to_owned())));
                    i += 1;
                }
            } else {
                out.positional.push(a.to_owned());
            }
            i += 1;
        }
        Ok(out)
    }

    fn value(&self, name: &str) -> Option<&str> {
        self.options
            .iter()
            .find(|(n, _)| n == name)
            .and_then(|(_, v)| v.as_deref())
    }

    fn flag(&self, name: &str) -> bool {
        self.options.iter().any(|(n, _)| n == name)
    }

    fn seconds(&self, name: &str, default: f64) -> Result<std::time::Duration, String> {
        match self.value(name) {
            None => Ok(std::time::Duration::from_secs_f64(default)),
            Some(v) => v
                .parse::<f64>()
                .ok()
                .filter(|s| s.is_finite() && *s > 0.0 && *s < 1e6)
                .map(std::time::Duration::from_secs_f64)
                .ok_or(format!("--{name} needs a positive number of seconds")),
        }
    }

    fn check(&self, allowed: &[&str], positional: usize) -> Result<(), String> {
        if let Some((n, _)) = self
            .options
            .iter()
            .find(|(n, _)| !allowed.contains(&n.as_str()))
        {
            return Err(format!("unexpected option --{n}"));
        }
        if self.positional.len() != positional {
            return Err(format!("expected {positional} positional argument(s)"));
        }
        Ok(())
    }
}

/// UTC text of a framed-IQ timestamp.
fn utc_text(t: iqsim_contracts::iqframe::UtcTime) -> String {
    let reported = iqsim_core::ReportedTime {
        ps: i64::try_from(t.picoseconds).unwrap_or(0),
        frac: t.frac,
    };
    iqsim_io::utc::format_datetime(t.seconds, 0, reported)
        .unwrap_or_else(|_| format!("{}+{}ps", t.seconds, t.picoseconds))
}

/// `sim receive framed|vita ...`.
fn receive(args: Vec<OsString>) -> ExitCode {
    let Some(kind) = args.first().and_then(|a| a.to_str()) else {
        return usage_error("receive: choose framed or vita");
    };
    match kind {
        "framed" => receive_framed(&args[1..]),
        "vita" => receive_vita(&args[1..]),
        other => usage_error(&format!("receive: unknown kind {other} (framed or vita)")),
    }
}

fn receive_framed(args: &[OsString]) -> ExitCode {
    let parsed = match Args::parse(args, &[]).and_then(|a| {
        a.check(&["consumer", "out", "timeout"], 1)?;
        Ok(a)
    }) {
        Ok(a) => a,
        Err(e) => return usage_error(&format!("receive framed: {e}")),
    };
    let Some(consumer) = parsed.value("consumer") else {
        return usage_error("receive framed: needs --consumer <NAME>");
    };
    let timeout = match parsed.seconds("timeout", 30.0) {
        Ok(t) => t,
        Err(e) => return usage_error(&format!("receive framed: {e}")),
    };
    let out = parsed.value("out").map(std::path::PathBuf::from);
    let mut options = iqsim_io::zmq_framed::ReceiverOptions::new(&parsed.positional[0], consumer);
    options.timeout = timeout;
    let result = (|| -> Result<_, String> {
        let receiver =
            iqsim_io::zmq_framed::FramedReceiver::connect(options).map_err(|e| e.to_string())?;
        let mut files = Vec::new();
        if let Some(dir) = &out {
            fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
            for s in receiver.streams() {
                let path = dir.join(format!("{}.iq", s.name));
                files
                    .push(fs::File::create(&path).map_err(|e| format!("{}: {e}", path.display()))?);
            }
        }
        receiver
            .run(|h, payload| {
                if let Some(f) = files.get_mut(usize::from(h.stream)) {
                    use std::io::Write;
                    f.write_all(payload).map_err(|e| {
                        iqsim_io::zmq_framed::FramedError::Protocol(format!("write: {e}"))
                    })?;
                }
                Ok(())
            })
            .map_err(|e| e.to_string())
    })();
    match result {
        Ok(streams) => {
            for s in &streams {
                println!(
                    "{}: {} blocks, {} samples, sha256 {}, first sample {}",
                    s.name,
                    s.blocks,
                    s.samples,
                    hex::encode(s.sha256()),
                    s.first_timestamp.map_or("-".to_owned(), utc_text)
                );
            }
            println!("end of stream confirmed");
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("sim receive framed: error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn receive_vita(args: &[OsString]) -> ExitCode {
    let parsed = match Args::parse(args, &["strict"]).and_then(|a| {
        a.check(&["strict", "idle"], 1)?;
        Ok(a)
    }) {
        Ok(a) => a,
        Err(e) => return usage_error(&format!("receive vita: {e}")),
    };
    let idle = match parsed.seconds("idle", 2.0) {
        Ok(t) => t,
        Err(e) => return usage_error(&format!("receive vita: {e}")),
    };
    let Ok(addr) = parsed.positional[0].parse::<std::net::SocketAddr>() else {
        return usage_error("receive vita: the address must be <ip>:<port>");
    };
    let result = iqsim_io::vita49::Vita49Receiver::bind(addr, parsed.flag("strict"))
        .and_then(|mut r| r.receive(iqsim_io::vita49::ReceiveUntil::Idle(idle)));
    match result {
        Ok(report) => {
            // UDP gives no delivery guarantee: this is what arrived, not what was sent.
            for (id, s) in &report.streams {
                let t = &s.totals;
                println!(
                    "stream {id:08x}: {} packets, {} samples, {} context packets, gaps {}, duplicates {}, reordered {}, count mismatches {}, sha256 {}",
                    s.packets,
                    s.samples,
                    s.context_packets,
                    t.gaps,
                    t.duplicates,
                    t.reordered,
                    t.count_mismatches,
                    s.sha256
                );
            }
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("sim receive vita: error: {e}");
            ExitCode::FAILURE
        }
    }
}

/// `sim bridge gnuradio ...`.
fn bridge(args: Vec<OsString>) -> ExitCode {
    if args.first().and_then(|a| a.to_str()) != Some("gnuradio") {
        return usage_error("bridge: only `bridge gnuradio` exists");
    }
    let parsed = match Args::parse(&args[1..], &["tags"]).and_then(|a| {
        a.check(&["consumer", "push", "stream", "tags", "timeout"], 1)?;
        Ok(a)
    }) {
        Ok(a) => a,
        Err(e) => return usage_error(&format!("bridge gnuradio: {e}")),
    };
    let (Some(consumer), Some(push)) = (parsed.value("consumer"), parsed.value("push")) else {
        return usage_error("bridge gnuradio: needs --consumer <NAME> and --push <ENDPOINT>");
    };
    let timeout = match parsed.seconds("timeout", 30.0) {
        Ok(t) => t,
        Err(e) => return usage_error(&format!("bridge gnuradio: {e}")),
    };
    let mut framed = iqsim_io::zmq_framed::ReceiverOptions::new(&parsed.positional[0], consumer);
    framed.timeout = timeout;
    let result = iqsim_io::gr_bridge::run_bridge(iqsim_io::gr_bridge::BridgeOptions {
        framed,
        push_endpoint: push.to_owned(),
        stream: parsed.value("stream").map(str::to_owned),
        tags: parsed.flag("tags"),
        push_timeout: timeout,
    });
    match result {
        Ok(streams) => {
            for s in &streams {
                println!(
                    "{}: {} samples, sha256 {}",
                    s.name,
                    s.samples,
                    hex::encode(s.sha256())
                );
            }
            println!("end of stream confirmed");
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("sim bridge gnuradio: error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn usage_error(message: &str) -> ExitCode {
    eprintln!("sim: {message}\nRun `sim --help` for usage.");
    ExitCode::from(2)
}

fn main() -> ExitCode {
    backend::register_build();
    let args: Vec<_> = env::args_os().skip(1).collect();
    match args.as_slice() {
        [] => println!("{USAGE}"),
        [arg] if arg == "--help" || arg == "-h" => println!("{USAGE}"),
        [arg] if arg == "--version" || arg == "-V" => {
            if FEATURES.is_empty() {
                println!("sim {}", env!("CARGO_PKG_VERSION"));
            } else {
                println!(
                    "sim {} (features: {})",
                    env!("CARGO_PKG_VERSION"),
                    FEATURES.join(", ")
                );
            }
        }
        [command, rest @ ..] if command == "serve" => return serve::serve(rest),
        [command, rest @ ..] if command == "lint" => return lint(rest.to_vec()),
        [command, rest @ ..] if command == "dry-run" => return dry_run(rest.to_vec()),
        [command, rest @ ..] if command == "run" => return run(rest.to_vec()),
        [command, rest @ ..] if command == "replay" => return replay(rest.to_vec()),
        [command, rest @ ..] if command == "new" => return new(rest),
        [command, rest @ ..] if command == "bundle" => return bundle(rest.to_vec()),
        [command, rest @ ..] if command == "receive" => return receive(rest.to_vec()),
        [command, rest @ ..] if command == "bridge" => return bridge(rest.to_vec()),
        [command, rest @ ..] if command == "bench" => return bench(rest.to_vec()),
        [command, sub, rest @ ..] if command == "hil" && sub == "probe" => return hil::probe(rest),
        [command, rest @ ..] if command == "calibrate" => return hil::calibrate(rest),
        [command, rest @ ..] if command == "backend" => {
            return match backend::info(rest) {
                Ok(text) => {
                    println!("{text}");
                    ExitCode::SUCCESS
                }
                Err(e) => usage_error(&e),
            };
        }
        _ => {
            return usage_error(&format!(
                "unsupported command or arguments: {}",
                args[0].to_string_lossy()
            ));
        }
    }
    ExitCode::SUCCESS
}
