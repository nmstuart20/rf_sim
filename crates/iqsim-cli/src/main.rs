//! Command-line entry point for the simulator.
//! Per the plan section "Interfaces" (CLI), this binary will expose scenario
//! linting, capacity dry runs, execution, and verified replay.
//! `sim lint`, `sim run` and `sim replay` are implemented; `sim dry-run`
//! is not yet. `sim receive framed|vita` are the reference consumers of the strict
//! framed ZMQ and VITA-49 sinks, and `sim bridge gnuradio` adapts a framed stream to
//! GNU Radio's ZMQ PULL Source (`docs/transport.md`).
//!
//! Dependencies: iqsim-runtime, iqsim-control, iqsim-hil, iqsim-scenario, iqsim-contracts,
//! iqsim-io (reference consumers), iqsim-core (reported-time formatting).

#![forbid(unsafe_code)]

use std::env;
use std::ffi::OsString;
use std::fs;
use std::process::ExitCode;

const USAGE: &str = "Usage: sim <COMMAND>

Commands:
  lint <FILE>                            Validate a scenario file
  dry-run                                Check scenario capacity (not yet implemented)
  run --offline <FILE> --out <DIR>       Render a scenario as fast as possible into DIR
    [--control ENDPOINT [--telemetry ENDPOINT]]  Wait for a native Start command
  run --realtime <FILE> --out <DIR>      Pace output on the wall clock with hard deadlines
    [--control ENDPOINT [--telemetry ENDPOINT]]  Wait for a native Start command
  replay <MANIFEST>                      Verify a run's inputs, re-render it and compare
  receive framed <ENDPOINT> --consumer <NAME> [--out <DIR>] [--timeout <SECONDS>]
                                         Reference strict consumer: READY, check, ACK,
                                         confirm the end of stream; optionally save raw IQ
  receive vita <IP:PORT> [--strict] [--idle <SECONDS>]
                                         Reference VITA-49 consumer: report gaps,
                                         reordering and duplicates until the link is idle
  bridge gnuradio <ENDPOINT> --consumer <NAME> --push <ENDPOINT> [--stream <ID>] [--tags]
                                         Strict consumer that forwards one stream to a
                                         GNU Radio ZMQ PULL Source (optionally with tags)

Options:
  -h, --help       Print help
  -V, --version    Print version
  --threads <N>    Render threads for run and replay (output does not depend on it)

Exit status: 0 success, 1 lint, run, replay or receive failure, 2 usage error,
             3 producer underrun, 4 required delivery timeout or required sink failure.";

/// `sim lint <FILE>`: diagnostics go to stderr as `file:line:col: error: ...`.
fn lint(path: &OsString) -> ExitCode {
    let shown = path.to_string_lossy();
    let source = match fs::read_to_string(path) {
        Ok(source) => source,
        Err(error) => {
            eprintln!("{shown}: error: cannot read the scenario: {error}");
            return ExitCode::FAILURE;
        }
    };
    let diagnostics = iqsim_scenario::lint(&source);
    if diagnostics.is_empty() {
        println!("{shown}: ok");
        return ExitCode::SUCCESS;
    }
    for diagnostic in &diagnostics {
        eprint!("{}", diagnostic.render(&shown, &source));
    }
    let count = diagnostics.len();
    let plural = if count == 1 { "" } else { "s" };
    eprintln!("{shown}: {count} error{plural}");
    ExitCode::FAILURE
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

/// Record a scenario using the selected pacer.
fn run(mut args: Vec<OsString>) -> ExitCode {
    let options = match take_threads(&mut args) {
        Ok(o) => o,
        Err(e) => return usage_error(&format!("run: {e}")),
    };
    let mut run = None;
    let mut control = None;
    let mut telemetry = None;
    let mut out = None;
    let mut file = None;
    let mut i = 0;
    while i < args.len() {
        let a = &args[i];
        if a == "--offline" || a == "--realtime" {
            if run.is_some() {
                return usage_error("run: choose exactly one pacing mode");
            }
            run = Some(a == "--realtime");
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
        return usage_error("run: choose --offline or --realtime");
    };
    let (Some(file), Some(out)) = (file, out) else {
        return usage_error("run: needs a scenario <FILE> and --out <DIR>");
    };
    let result = if let Some(address) = control {
        let mut service = match iqsim_control::Server::bind(address, telemetry) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("sim run: {e}");
                return ExitCode::FAILURE;
            }
        };
        iqsim_runtime::run_controlled(file.as_ref(), out.as_ref(), options, run, &mut service)
    } else {
        if telemetry.is_some() {
            return usage_error("run: --telemetry requires --control");
        }
        let f = if run {
            iqsim_runtime::run_realtime
        } else {
            iqsim_runtime::run_offline
        };
        f(file.as_ref(), out.as_ref(), options)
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
                iqsim_runtime::RunError::Underrun { .. } => ExitCode::from(3),
                iqsim_runtime::RunError::DeliveryTimeout { .. }
                | iqsim_runtime::RunError::Sink { .. } => ExitCode::from(4),
                _ => ExitCode::FAILURE,
            }
        }
    }
}

/// `sim replay <MANIFEST>`.
fn replay(mut args: Vec<OsString>) -> ExitCode {
    let options = match take_threads(&mut args) {
        Ok(o) => o,
        Err(e) => return usage_error(&format!("replay: {e}")),
    };
    let [manifest] = args.as_slice() else {
        return usage_error("replay: takes exactly one <MANIFEST>");
    };
    match iqsim_runtime::replay(manifest.as_ref(), options) {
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
    let args: Vec<_> = env::args_os().skip(1).collect();
    match args.as_slice() {
        [] => println!("{USAGE}"),
        [arg] if arg == "--help" || arg == "-h" => println!("{USAGE}"),
        [arg] if arg == "--version" || arg == "-V" => {
            println!("sim {}", env!("CARGO_PKG_VERSION"));
        }
        [command, file] if command == "lint" => return lint(file),
        [command] if command == "lint" => return usage_error("lint: missing <FILE>"),
        [command, ..] if command == "lint" => return usage_error("lint: takes exactly one <FILE>"),
        [command, rest @ ..] if command == "run" => return run(rest.to_vec()),
        [command, rest @ ..] if command == "replay" => return replay(rest.to_vec()),
        [command, rest @ ..] if command == "receive" => return receive(rest.to_vec()),
        [command, rest @ ..] if command == "bridge" => return bridge(rest.to_vec()),
        _ => {
            return usage_error(&format!(
                "unsupported command or arguments: {}",
                args[0].to_string_lossy()
            ));
        }
    }
    ExitCode::SUCCESS
}
