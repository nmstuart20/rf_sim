//! `cargo xtask validate gnss`: GNSS-SDR as an external check of the simulated GPS
//! constellation (contracts §33.9). [`campaign`] scores its measurements against truth
//! (docs/validation.md). `--smoke` asks only whether it accepts the signal.
//!
//! The smoke test renders [`DURATION`] of `examples/gnss_static.toml`, gives the recording to GNSS-SDR
//! and requires that it acquires and tracks every satellite the truth record calls
//! visible and decodes each one's ephemeris. GNSS-SDR is GPL-3.0 software. It runs as a
//! separate program in a container without network access and is never vendored, linked
//! or copied. The task is not part of `ci`, and skips when the image is not installed.

mod campaign;

use std::collections::BTreeSet;
use std::fs::{self, File};
use std::path::Path;
use std::process::{Child, Command};

use crate::package::{err, podman_has_image, podman_ok};
use crate::{TaskResult, cargo, header, run, workspace_root};

/// The pinned receiver (December 2026, `gnss-sdr` 0.0.22.git-next-e39b75c85).
const IMAGE: &str = "docker.io/carlesfernandez/docker-gnsssdr@sha256:\
                     8d4cd6e0443625f1ddbf62d5b243956819941f37506af71e6c6edc4f8cd58c70";
/// GNSS-SDR needs some 10 s to acquire and to find the subframes, then one whole 30 s
/// frame, wherever it starts.
const DURATION: &str = "45 s";

/// Satellites of `log` lines that hold `before`, then `GPS PRN` and a number.
/// Its threads sometimes print into each other's lines, so an impossible number is skipped.
fn satellites(log: &str, before: &str) -> BTreeSet<u8> {
    log.lines()
        .filter_map(|l| {
            let rest = &l[l.find(before)?..];
            let prn = &rest[rest.find("GPS PRN ")? + 8..];
            let end = prn.find(|c: char| !c.is_ascii_digit());
            prn[..end.unwrap_or(prn.len())].parse().ok()
        })
        .filter(|prn| (1..=32).contains(prn))
        .collect()
}

/// Satellites with an ephemeris in GNSS-SDR's `gps_ephemeris.xml`.
fn ephemerides(xml: &str) -> BTreeSet<u8> {
    xml.split("<PRN>")
        .skip(1)
        .filter_map(|s| s.split('<').next()?.trim().parse().ok())
        .collect()
}

/// Satellites that the truth record calls visible for the whole run of `seconds`.
fn visible(truth: &serde_json::Value, seconds: i64) -> Option<BTreeSet<u8>> {
    truth["gnss"]["streams"][0]["satellites"]
        .as_array()?
        .iter()
        .filter(|s| s["visible_s"] == serde_json::json!([[0, seconds]]))
        .map(|s| s["emitter"].as_str()?.strip_prefix("gps-g")?.parse().ok())
        .collect()
}

/// A `podman run` of the pinned image without network access.
fn podman_run(dir: &Path) -> Command {
    let mut c = Command::new("podman");
    c.args([
        "run",
        "--rm",
        "--network=none",
        "--security-opt=label=disable",
    ])
    .arg(format!("--volume={}:/work", dir.display()))
    .arg("--workdir=/work");
    c
}

/// GNSS-SDR running in the background on `<dir>/gnss-sdr.conf`, with its console output
/// in `<dir>/stdout.txt` and its log in `<dir>/log`.
struct Container {
    name: String,
    child: Child,
}

impl Container {
    fn start(dir: &Path) -> Result<Self, Box<dyn std::error::Error>> {
        let name = format!(
            "iqsim-validate-{}-{}",
            std::process::id(),
            dir.file_name().unwrap_or_default().to_string_lossy()
        );
        let out = File::create(dir.join("stdout.txt"))?;
        let child = podman_run(dir)
            .args(["--name", &name, IMAGE, "gnss-sdr"])
            .args(["--config_file=gnss-sdr.conf", "--keyboard=false"])
            .arg("--log_dir=/work/log")
            .stdout(out.try_clone()?)
            .stderr(out)
            .spawn()?;
        Ok(Self { name, child })
    }

    /// Waits for the end of the recording.
    fn wait(&mut self) -> TaskResult {
        let status = self.child.wait()?;
        if !status.success() {
            return Err(err(format!("gnss-sdr failed: {status} ({})", self.name)));
        }
        Ok(())
    }

    /// Asks a live receiver to finish, so that it writes its files.
    fn stop(&mut self) -> TaskResult {
        if self.child.try_wait()?.is_some() {
            return Err(err("gnss-sdr ended before the live run did"));
        }
        let o = Command::new("podman")
            .args(["kill", "--signal=INT", &self.name])
            .output()?;
        if !o.status.success() {
            return Err(err(format!(
                "podman kill failed: {}",
                String::from_utf8_lossy(&o.stderr)
            )));
        }
        for _ in 0..120 {
            if self.child.try_wait()?.is_some() {
                return self.wait();
            }
            std::thread::sleep(std::time::Duration::from_secs(1));
        }
        Err(err("gnss-sdr did not stop within two minutes"))
    }
}

impl Drop for Container {
    fn drop(&mut self) {
        // Nothing keeps running after a failure.
        if matches!(self.child.try_wait(), Ok(None)) {
            let _ = Command::new("podman")
                .args(["rm", "--force", &self.name])
                .output();
            let _ = self.child.wait();
        }
    }
}

const USAGE: &str = "usage: cargo xtask validate gnss [--smoke | [--case NAME]... [--keep]]";

/// The `validate` subcommand.
pub fn validate(args: &[std::ffi::OsString]) -> TaskResult {
    let args: Option<Vec<&str>> = args.iter().map(|a| a.to_str()).collect();
    let args = args.unwrap_or_default();
    let (mut smoke_only, mut keep, mut cases) = (false, false, BTreeSet::new());
    let Some((&"gnss", mut rest)) = args.split_first() else {
        return Err(err(USAGE));
    };
    loop {
        rest = match rest {
            [] => break,
            ["--smoke", r @ ..] => {
                smoke_only = true;
                r
            }
            ["--keep", r @ ..] => {
                keep = true;
                r
            }
            ["--case", name, r @ ..] if campaign::CASES.contains(name) => {
                cases.insert((*name).to_owned());
                r
            }
            _ => {
                return Err(err(format!(
                    "{USAGE}\ncases: {}",
                    campaign::CASES.join(", ")
                )));
            }
        };
    }
    if smoke_only && (keep || !cases.is_empty()) {
        return Err(err(USAGE));
    }
    if !podman_ok() || !podman_has_image(IMAGE) {
        println!(
            "validate gnss skipped: GNSS-SDR is not installed. It needs podman and the \
             pinned image (2.4 GB): podman pull {IMAGE}"
        );
        return Ok(());
    }
    if smoke_only {
        smoke()
    } else {
        campaign::campaign(&cases, keep)
    }
}

/// `--smoke`.
fn smoke() -> TaskResult {
    let root = workspace_root();
    let work = root.join("target/validate-gnss/smoke");
    if work.exists() {
        fs::remove_dir_all(&work)?;
    }
    fs::create_dir_all(&work)?;
    let example = fs::read_to_string(root.join("examples/gnss_static.toml"))?;
    let scenario = example
        .replace("\"100 ms\"", &format!("\"{DURATION}\""))
        .replace("\"../library\"", "\"../../../library\"")
        .replace("\"gnss/", "\"../../../examples/gnss/");
    if !scenario.contains(DURATION) || !scenario.contains("../../../examples/gnss/") {
        return Err(err(
            "examples/gnss_static.toml no longer has the expected fields",
        ));
    }
    let file = work.join("scenario.toml");
    fs::write(&file, scenario)?;
    let out = work.join("run");
    run(
        &format!("sim run --offline ({DURATION} of examples/gnss_static.toml, several minutes)"),
        cargo()
            .args(["run", "--release", "--offline", "--locked"])
            .args(["-p", "iqsim-cli", "--", "run", "--offline"])
            .arg(&file)
            .arg("--out")
            .arg(&out),
    )?;
    let recording = out.join("consumer/recording");
    fs::copy(
        root.join("tests/gnss-sdr/gnss_sdr.conf"),
        recording.join("gnss_sdr.conf"),
    )?;

    header("GNSS-SDR")?;
    let podman = |args: &[&str]| -> Result<String, Box<dyn std::error::Error>> {
        let o = podman_run(&recording)
            .args([IMAGE, "gnss-sdr"])
            .args(args)
            .output()?;
        let log = String::from_utf8_lossy(&o.stdout).into_owned();
        if !o.status.success() {
            return Err(err(format!(
                "gnss-sdr failed: {}\n{log}\n{}",
                o.status,
                String::from_utf8_lossy(&o.stderr)
            )));
        }
        Ok(log)
    };
    let version = podman(&["--version"])?;
    println!("{}\nimage {IMAGE}", version.trim());
    let log = podman(&["--config_file=gnss_sdr.conf", "--keyboard=false"])?;
    fs::write(work.join("gnss-sdr.log"), &log)?;
    check(&work, &log, &recording)
}

fn check(work: &Path, log: &str, recording: &Path) -> TaskResult {
    let truth = fs::read_to_string(work.join("run/run/truth.json"))?;
    let seconds = DURATION.trim_end_matches(" s").parse()?;
    let expected = visible(&serde_json::from_str(&truth)?, seconds)
        .filter(|v| !v.is_empty())
        .ok_or_else(|| err("the truth record lists no visible satellite"))?;
    let xml = fs::read_to_string(recording.join("gps_ephemeris.xml")).unwrap_or_default();
    println!("visible for the whole run: {expected:?}");
    // A garbled log line must not fail the run: a decoded ephemeris proves the rest.
    let decoded = ephemerides(&xml);
    let logged = |before: &str| &satellites(log, before) | &decoded;
    let mut failed = false;
    for (what, found) in [
        (
            "tracked to bit synchronisation",
            logged("bit synchronization locked"),
        ),
        ("sent a message", logged("New GPS NAV message received")),
        ("ephemeris decoded", decoded.clone()),
    ] {
        let missing: Vec<_> = expected.difference(&found).collect();
        println!("{what}: {found:?}, missing {missing:?}");
        failed |= !missing.is_empty();
    }
    for l in log.lines().filter(|l| l.contains("First position fix")) {
        println!("{}", l.trim());
    }
    if failed {
        return Err(err(format!(
            "GNSS-SDR missed a visible satellite (log: {})",
            work.join("gnss-sdr.log").display()
        )));
    }
    println!("\nvalidate gnss passed.");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn receiver_output_is_read_by_satellite() {
        let log = "GPS L1 C/A histogram bit synchronization locked in channel 3 for satellite GPS PRN 07 (Block IIR-M)\n\
                   New GPS NAV message received in channel 11: subframe 1 from satellite GPS PRN 30 (Block IIF) with CN0=44 dB-Hz\n\
                   GPS L1 C/A histogram bit synchronization locked in channel 0 for satellite GPS PRN 19\n\
                   New GPS NAV message received in channel GPS PRN 130: subframe 2 from satellite 6\n";
        assert_eq!(
            satellites(log, "bit synchronization locked"),
            BTreeSet::from([7, 19])
        );
        assert_eq!(
            satellites(log, "New GPS NAV message received"),
            BTreeSet::from([30])
        );
        assert_eq!(
            ephemerides("<a><PRN>5</PRN></a><a><PRN>17</PRN></a>"),
            BTreeSet::from([5, 17])
        );
    }

    #[test]
    fn only_satellites_visible_throughout_are_required() {
        let truth = serde_json::json!({"gnss": {"streams": [{"satellites": [
            {"emitter": "gps-g05", "visible_s": [[0, 40]]},
            {"emitter": "gps-g06", "visible_s": [[3, 40]]},
            {"emitter": "gps-g07", "visible_s": []},
        ]}]}});
        assert_eq!(visible(&truth, 40), Some(BTreeSet::from([5])));
        assert_eq!(visible(&serde_json::json!({}), 40), None);
    }
}
