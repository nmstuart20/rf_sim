//! The cases of `cargo xtask validate gnss` (docs/validation.md): what is rendered, how
//! GNSS-SDR is configured, and the limits each score must meet. The user approved the
//! limits before the first run; a case that misses one fails and is never retuned here.

use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File};
use std::io::{self, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::mpsc;
use std::thread;
use std::time::Duration;

use serde_json::{Value, json};
use sha2::{Digest, Sha256};

use super::{Container, IMAGE};
use crate::package::err;
use crate::{TaskResult, cargo, find_nvcc, header, run, workspace_root};

type Res<T> = Result<T, Box<dyn std::error::Error>>;
/// Errors that cross a thread.
type Shared<T> = Result<T, String>;

/// Truth time zero of every scenario.
const EPOCH: &str = "2024-06-28T12:25:37Z";
const GPS_UTC_OFFSET_S: i64 = 18;
const NAVIGATION: &str = "examples/gnss/brdc1800_24n_subset.24n";
const SAMPLE_RATE: u64 = 4_000_000;
/// Bytes of a sample: 16-bit I and Q.
const SAMPLE_BYTES: u64 = 4;
/// `PVT.elevation_mask` of the configurations.
const MASK_DEG: f64 = 5.0;
/// kT₀ and the profile's noise figure, dBW/Hz.
const NOISE_DBW_HZ: f64 = -203.975 + 2.0;
/// Klobuchar coefficients of the navigation file, which the satellites broadcast.
const ALPHA: [f64; 4] = [1.77e-8, 2.235e-8, -1.192e-7, -1.192e-7];
const BETA: [f64; 4] = [1.249e5, 1.638e5, -1.966e5, -3.277e5];
/// 40° N, 105.25° W, 1650 m above the ellipsoid.
const SELF_TEST_ECEF_M: [f64; 3] = [-1287267.2865, -4721641.7372, 4079046.1718];
/// The aircraft's five minutes are flown this many times in case 6.
const LIVE_LEGS: usize = 12;

/// The cases by the name `--case` takes.
pub(super) const CASES: [&str; 8] = [
    "self-test",
    "static",
    "atmosphere",
    "motion",
    "clock",
    "antennas",
    "live",
    "determinism",
];

/// One GNSS-SDR run on a recording, and how it is scored.
struct Decode {
    name: &'static str,
    config: &'static str,
    /// Output stream of the rendered scenario.
    stream: &'static str,
    /// Another stream whose antenna the position is also compared with.
    other: Option<&'static str>,
    /// GNSS-SDR corrected for the broadcast atmosphere.
    corrected: bool,
    limits: &'static [Limit],
}

/// How a satellite's or the solution's score is compared.
#[derive(Clone, Copy)]
enum Limit {
    /// |value| of a pointer into every satellite's score.
    Each(&'static str, &'static str, f64),
    /// The same for the code RMS against its predicted noise.
    CodeNoise(&'static str, f64),
    /// |value| of a pointer into the whole score.
    Whole(&'static str, &'static str, f64),
    /// Length of the mean position error: how far the average fix is off. The spread of
    /// single fixes has its own limit where one is set.
    Position(f64),
    /// Its horizontal part.
    Horizontal(f64),
    /// A value that must be at least this.
    AtLeast(&'static str, &'static str, f64),
    /// |RMS| or mean per axis: the largest component of an array.
    Axes(&'static str, &'static str, f64),
    /// Horizontal distance and height difference between the mean position error and its
    /// least-squares prediction.
    Bias(f64, f64),
    /// Carrier-minus-code change against twice the ionospheric change.
    Divergence(f64),
    /// Largest difference of measured and predicted C/N0 steps, and the fewest steps.
    Steps(f64, usize),
    /// Lost locks within this time of a predicted one, and the fewest of them.
    Losses(f64, usize),
    /// No satellite is lost while it is in view and above the receiver's elevation mask.
    Unbroken,
    /// Lost blocks of 1 ms, seen as jumps of the receiver clock.
    NoJumps,
    /// The receiver worked from the first 90 s to the end, and every satellite that it had
    /// to track is in the score.
    Complete,
    /// The same for a stream without a fix, from its tracking channels.
    TrackedToEnd,
    /// What all satellites have in common fits the true oscillator.
    Common,
    /// The first and last clock drift against the scenario's own numbers, in ppm at 0 s and
    /// at 600 s, so that the truth export is not the only witness.
    DriftLaw(f64, f64, f64),
}
use Limit::{
    AtLeast, Axes, Bias, CodeNoise, Common, Complete, Divergence, DriftLaw, Each, Horizontal,
    Losses, NoJumps, Position, Steps, TrackedToEnd, Unbroken, Whole,
};

/// Without an atmosphere there is nothing to correct in the pseudoranges.
const STATIC: &[Limit] = &[
    Each("pseudorange mean, m", "/code/none/mean", 0.5),
    CodeNoise("/code/none/rms", 1.5),
    Each("carrier SD, cycles", "/carrier_sd_cycles", 0.03),
    Each("cycle slips", "/slips", 0.0),
    Each("Doppler mean, Hz", "/doppler/mean", 0.05),
    Each("Doppler RMS above 5°, Hz", "/doppler/rms_above_mask", 3.0),
    Horizontal(0.5),
    Whole("vertical mean, m", "/position/mean_vertical_m", 1.0),
    Unbroken,
    Complete,
    Common,
];

/// The same limits after the broadcast corrections.
const CORRECTED: &[Limit] = &[
    Each("pseudorange mean, m", "/code/receiver/mean", 0.5),
    CodeNoise("/code/receiver/rms", 1.5),
    Each("carrier SD, cycles", "/carrier_sd_cycles", 0.03),
    Each("cycle slips", "/slips", 0.0),
    Each("Doppler mean, Hz", "/doppler/mean", 0.05),
    Each("Doppler RMS above 5°, Hz", "/doppler/rms_above_mask", 3.0),
    Horizontal(0.5),
    Whole("vertical mean, m", "/position/mean_vertical_m", 1.0),
    Unbroken,
    Complete,
    Common,
];

const UNCORRECTED: &[Limit] = &[
    Each("excess minus truth, m", "/code/truth/mean", 0.3),
    Bias(0.5, 1.0),
    Divergence(0.5),
    Unbroken,
    Complete,
    Common,
];

const MAPS: &[Limit] = &[
    Each("residual minus truth, m", "/code/truth/mean", 0.3),
    Bias(0.5, 1.0),
    Divergence(0.5),
    Unbroken,
    Complete,
    Common,
];

const MOTION: &[Limit] = &[
    Position(1.0),
    Whole("horizontal 95 %, m", "/position/p95_horizontal_m", 5.0),
    Whole("vertical 95 %, m", "/position/p95_vertical_m", 8.0),
    Axes("velocity RMS, m/s", "/position/rms_velocity_enu", 1.0),
    Each("carrier SD, cycles", "/carrier_sd_cycles", 0.05),
    Each("cycle slips", "/slips", 0.0),
    Unbroken,
    Complete,
    Common,
];

const CLOCK: &[Limit] = &[
    Whole("drift estimate, ppm", "/clock/drift_error_peak_ppm", 0.01),
    DriftLaw(2.0, 3.0, 0.01),
    Whole(
        "offset slope, ppm",
        "/clock/offset_error_drift_max_ppm",
        0.01,
    ),
    Each("cycle slips", "/slips", 0.0),
    Unbroken,
    Complete,
    Common,
];

const TOP: &[Limit] = &[
    Each("C/N0 deviation, dB", "/cn0/max_abs_dev_db", 1.0),
    Steps(1.0, 3),
    Losses(2.0, 3),
    Position(1.0),
    AtLeast(
        "distance to belly antenna, m",
        "/position/mean_distance_to_other_stream_m",
        9.0,
    ),
    Complete,
    TrackedToEnd,
    Common,
];

const BELLY: &[Limit] = &[
    Each("C/N0 deviation, dB", "/cn0/max_abs_dev_db", 1.0),
    Losses(2.0, 3),
    TrackedToEnd,
];

const SELF_TEST: &[Limit] = &[
    Each("pseudorange mean, m", "/code/none/mean", 1.0),
    Position(2.0),
    Complete,
];

/// A scenario to render and the decodes of its recordings.
struct Render {
    case: &'static str,
    scenario: &'static str,
    decodes: &'static [Decode],
}

const fn plain(name: &'static str, limits: &'static [Limit]) -> Decode {
    Decode {
        name,
        config: "uncorrected",
        stream: "rx.l1",
        other: None,
        corrected: false,
        limits,
    }
}

const RENDERS: [Render; 7] = [
    Render {
        case: "static",
        scenario: "static",
        decodes: &[plain("static", STATIC)],
    },
    Render {
        case: "atmosphere",
        scenario: "klobuchar",
        decodes: &[
            Decode {
                config: "corrected",
                corrected: true,
                ..plain("klobuchar-corrected", CORRECTED)
            },
            plain("klobuchar-uncorrected", UNCORRECTED),
        ],
    },
    Render {
        case: "atmosphere",
        scenario: "ionex",
        decodes: &[Decode {
            config: "corrected",
            corrected: true,
            ..plain("ionex", MAPS)
        }],
    },
    Render {
        case: "motion",
        scenario: "car",
        decodes: &[plain("car", MOTION)],
    },
    Render {
        case: "motion",
        scenario: "aircraft",
        decodes: &[plain("aircraft", MOTION)],
    },
    Render {
        case: "clock",
        scenario: "clock",
        decodes: &[plain("clock", CLOCK)],
    },
    Render {
        case: "antennas",
        scenario: "antennas",
        decodes: &[
            Decode {
                config: "antennas",
                stream: "top.l1",
                other: Some("belly.l1"),
                ..plain("antenna-top", TOP)
            },
            Decode {
                config: "antennas",
                stream: "belly.l1",
                other: None,
                ..plain("antenna-belly", BELLY)
            },
        ],
    },
];

/// One line of the report.
#[derive(Clone)]
struct Check {
    what: String,
    value: String,
    limit: String,
    pass: bool,
}

impl Check {
    fn new(what: &str, value: Option<f64>, limit: f64, pass: impl Fn(f64) -> bool) -> Self {
        Self {
            what: what.to_owned(),
            value: value.map_or("missing".into(), |v| format!("{v:.4}")),
            limit: format!("{limit}"),
            pass: value.is_some_and(|v| v.is_finite() && pass(v)),
        }
    }
}

/// The campaign's paths and tools.
struct Campaign {
    root: PathBuf,
    work: PathBuf,
    keep: bool,
    report: BTreeMap<String, Value>,
    failed: bool,
}

/// Runs the chosen cases (all but none given: every one) and writes `report.json`.
pub(super) fn campaign(cases: &BTreeSet<String>, keep: bool) -> TaskResult {
    let root = workspace_root().to_path_buf();
    let work = root.join("target/validate-gnss/cases");
    fs::create_dir_all(&work)?;
    build(&root)?;
    let mut c = Campaign {
        root,
        work,
        keep,
        report: BTreeMap::new(),
        failed: false,
    };
    let wanted = |case: &str| cases.is_empty() || cases.contains(case);
    println!("image {IMAGE}");
    if wanted("self-test") {
        c.self_test()?;
    }
    c.recordings(&wanted)?;
    if wanted("clock") {
        c.timestamps()?;
    }
    if wanted("determinism") {
        c.determinism()?;
    }
    if wanted("live") {
        c.live()?;
    }
    c.finish()
}

/// Builds the simulator, with CUDA where the toolkit is installed, and the scorer.
fn build(root: &Path) -> TaskResult {
    let mut sim = cargo();
    sim.args(["build", "--release", "--offline", "--locked"])
        .args(["-p", "iqsim-cli"]);
    if find_nvcc().is_some() {
        sim.args(["--features", "cuda"]);
    }
    run("build sim", &mut sim)?;
    run(
        "build the scorer",
        cargo()
            .args(["build", "--release", "--offline", "--locked"])
            .args(["-p", "iqsim-testtools", "--example", "gnss_score"]),
    )?;
    let _ = root;
    Ok(())
}

impl Campaign {
    fn sim(&self) -> Command {
        Command::new(self.root.join("target/release/sim"))
    }

    /// The scenario of a case with its relative paths made absolute and `edits` applied,
    /// each of which must match exactly once.
    fn scenario(&self, name: &str, edits: &[(&str, &str)]) -> Res<String> {
        let path = self.root.join(format!("tests/gnss-sdr/cases/{name}.toml"));
        let mut text = fs::read_to_string(&path)?;
        for (from, to) in edits {
            if text.matches(from).count() != 1 {
                return Err(err(format!("{}: expected one {from:?}", path.display())));
            }
            text = text.replace(from, to);
        }
        let absolute = |dir: &str| format!("\"{}/", self.root.join(dir).display());
        Ok(text
            .replace("\"../../../", &absolute("."))
            .replace("\"../", &absolute("tests/gnss-sdr")))
    }

    /// Renders `text` into `<work>/<name>/run`.
    fn render(&self, name: &str, text: &str, args: &[&str]) -> Res<PathBuf> {
        let dir = self.work.join(name);
        let (file, out) = (dir.join("scenario.toml"), dir.join("run"));
        // A finished run of the same scenario by the same simulator is used again: the
        // determinism case starts from the static one, and `--keep` leaves them all.
        let build = hash(&self.root.join("target/release/sim"))?;
        let stamp = format!("{build} {args:?}\n{text}");
        let stamp_file = dir.join("rendered");
        if fs::read_to_string(&stamp_file).is_ok_and(|s| s == stamp) && intact(&out)? {
            println!("{name}: using the finished recording");
            return Ok(out);
        }
        if dir.exists() {
            fs::remove_dir_all(&dir)?;
        }
        fs::create_dir_all(&dir)?;
        fs::write(&file, text)?;
        let log = File::create(dir.join("sim.log"))?;
        let status = self
            .sim()
            .args(["run", "--offline"])
            .arg(&file)
            .arg("--out")
            .arg(&out)
            .args(args)
            .stdout(log.try_clone()?)
            .stderr(log)
            .status()?;
        if !status.success() {
            return Err(err(format!(
                "sim run failed for {name}, see {}",
                dir.join("sim.log").display()
            )));
        }
        fs::write(stamp_file, stamp)?;
        Ok(out)
    }

    /// Cases 1 to 5: renders one after the other while GNSS-SDR works on the last one.
    fn recordings(&mut self, wanted: &dyn Fn(&str) -> bool) -> TaskResult {
        let renders: Vec<&'static Render> = RENDERS.iter().filter(|r| wanted(r.case)).collect();
        let mut pending: Option<thread::JoinHandle<Shared<Vec<Value>>>> = None;
        let mut previous: Option<&'static Render> = None;
        for r in renders.iter().copied().map(Some).chain([None]) {
            let out = r
                .map(|r| -> Res<PathBuf> {
                    header(&format!("render {}", r.scenario))?;
                    self.render(r.scenario, &self.scenario(r.scenario, &[])?, &[])
                })
                .transpose();
            // Also after a failed rendering: GNSS-SDR must not outlive the campaign.
            if let (Some(handle), Some(p)) = (pending.take(), previous) {
                let scores = handle.join().map_err(|_| err("a decode panicked"))?;
                for (d, score) in p.decodes.iter().zip(scores.map_err(err)?) {
                    self.judge(d.name, &score, d.limits)?;
                }
                // The determinism case still reads this one.
                if !self.keep && !(p.scenario == "static" && wanted("determinism")) {
                    self.drop_recording(p.scenario)?;
                }
            }
            if let (Some(r), Some(out)) = (r, out?) {
                let (root, work) = (self.root.clone(), self.work.clone());
                pending = Some(thread::spawn(move || {
                    // GNSS-SDR uses about three cores.
                    thread::scope(|s| {
                        let all: Vec<_> = r
                            .decodes
                            .iter()
                            .map(|d| {
                                let (root, work, out) = (&root, &work, &out);
                                s.spawn(move || {
                                    decode(root, work, out, d)
                                        .map_err(|e| format!("{}: {e}", d.name))
                                })
                            })
                            .collect();
                        all.into_iter()
                            .map(|h| h.join().map_err(|_| "a decode panicked".to_owned())?)
                            .collect()
                    })
                }));
                previous = Some(r);
            }
        }
        Ok(())
    }

    fn drop_recording(&self, name: &str) -> TaskResult {
        let dir = self.work.join(name);
        let recording = dir.join("run/consumer/recording");
        if recording.exists() {
            fs::remove_dir_all(recording)?;
        }
        let _ = fs::remove_file(dir.join("rendered"));
        Ok(())
    }

    /// Case 0: the harness on a capture of an unrelated simulator.
    fn self_test(&mut self) -> TaskResult {
        header("self-test: gps-sdr-sim")?;
        let tool = std::env::var_os("GPS_SDR_SIM").unwrap_or_else(|| "gps-sdr-sim".into());
        let dir = self.work.join("self-test");
        if dir.exists() {
            fs::remove_dir_all(&dir)?;
        }
        fs::create_dir_all(&dir)?;
        let result = Command::new(&tool)
            .arg("-e")
            .arg(self.root.join(NAVIGATION))
            .args(["-l", "40,-105.25,1650", "-t", "2024/06/28,12:25:55"])
            .args(["-d", "300", "-s", "4000000", "-b", "16", "-i", "-o"])
            .arg(dir.join("samples.iq"))
            .stdout(Stdio::null())
            .stderr(File::create(dir.join("gps-sdr-sim.log"))?)
            .status();
        match result {
            Err(e) if e.kind() == io::ErrorKind::NotFound => {
                println!(
                    "skipped: gps-sdr-sim is not installed (put it in PATH or set GPS_SDR_SIM; \
                     docs/validation.md)"
                );
                self.report
                    .insert("self-test".into(), json!({"skipped": true}));
                return Ok(());
            }
            r if r.as_ref().is_ok_and(|s| s.success()) => {}
            r => return Err(err(format!("gps-sdr-sim failed: {r:?}"))),
        }
        // Its position in ECEF, for the whole capture.
        let [x, y, z] = SELF_TEST_ECEF_M;
        let truth = dir.join("truth.json");
        let at = |t: i64| json!([t * 1_000_000_000_000, x, y, z, 0.0, 0.0, 0.0, 0.0]);
        fs::write(
            &truth,
            serde_json::to_string(&json!({"gnss": {
                "receiver_track_columns": ["time_ps", "x_m", "y_m", "z_m", "vx_m_s", "vy_m_s",
                    "vz_m_s", "oscillator_error_s"],
                "streams": [{"stream": "rx.l1", "receiver_track": [at(0), at(300)],
                    "satellites": []}],
            }}))?,
        )?;
        let job = json!({
            // It moves its satellites on the file's values, not on the message's.
            "quantize_nav": false,
            "truth": truth,
            "stream": "rx.l1",
            "other_stream": null,
            "receiver_corrections": "off",
            "broadcast": null,
            "noise_dbw_hz": null,
        });
        let score = receive(&self.root, &dir, "uncorrected", job)?;
        if !self.keep {
            fs::remove_file(dir.join("samples.iq"))?;
        }
        self.judge("self-test", &score, SELF_TEST)
    }

    /// Case 4, second part: a timestamp offset relabels the samples and changes none.
    fn timestamps(&mut self) -> TaskResult {
        header("timestamp offset")?;
        // Both runs last 60 s: the last block of a run is fitted to trajectories that end
        // just after it, so it is not the same block of a longer run.
        let short = ("\"600 s\"", "\"60 s\"");
        let plain = self.scenario("clock", &[short])?;
        let text = self.scenario(
            "clock",
            &[
                short,
                (
                    "clock = { f",
                    "timestamp = { model = \"independent\", offset = \"250 ms\" }\nclock = { f",
                ),
            ],
        )?;
        let base = self.render("clock-plain", &plain, &[])?;
        let out = self.render("clock-timestamp", &text, &[])?;
        let a = recording_hash(&base, 60)?;
        let b = recording_hash(&out, 60)?;
        let label = |dir: &Path| -> Res<Value> {
            let meta = recording(dir, "rx.l1").with_extension("sigmf-meta");
            let v: Value = serde_json::from_str(&fs::read_to_string(meta)?)?;
            Ok(v["captures"][0]["core:datetime"].clone())
        };
        let mut checks = vec![same("samples of 60 s", &a, &b)];
        for (what, dir, fraction) in [
            ("label of the first sample", &base, ".000000000000Z"),
            ("the same with the offset", &out, ".250000000000Z"),
        ] {
            let (value, limit) = (label(dir)?, EPOCH.replace('Z', fraction));
            checks.push(Check {
                what: what.into(),
                pass: value == limit.as_str(),
                value: value.to_string(),
                limit,
            });
        }
        if !self.keep {
            self.drop_recording("clock-plain")?;
            self.drop_recording("clock-timestamp")?;
        }
        self.record("clock-timestamp", checks, Value::Null)
    }

    /// Case 7: the samples of case 1 on every backend and with other thread counts.
    fn determinism(&mut self) -> TaskResult {
        header("determinism")?;
        let text = self.scenario("static", &[])?;
        let base = self.render("static", &text, &[])?;
        let reference = recording_hash(&base, 600)?;
        let o = self.sim().args(["backend", "--json"]).output()?;
        if !o.status.success() {
            return Err(err("sim backend failed: the GPUs are unknown"));
        }
        let backends: Value = serde_json::from_slice(&o.stdout)?;
        let devices: Vec<u64> = backends["devices"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(|d| d["ordinal"].as_u64())
            .collect();
        println!("{} GPUs", devices.len());
        let mut runs: Vec<(String, bool, Vec<String>)> = devices
            .iter()
            .map(|i| {
                let device = format!("cuda:{i}");
                (
                    format!("600 s on {device}"),
                    true,
                    vec!["--backend".into(), device],
                )
            })
            .collect();
        let cpu = |threads: &str| -> Vec<String> {
            ["--backend", "cpu", "--threads", threads]
                .map(String::from)
                .to_vec()
        };
        runs.push(("600 s on the CPU".into(), true, cpu("8")));
        // The first of these is the reference of the others (see `timestamps`).
        for t in ["8", "1", "3"] {
            runs.push((format!("60 s on the CPU, {t} threads"), false, cpu(t)));
        }
        let mut checks = Vec::new();
        let mut short: Option<String> = None;
        for (what, whole, args) in runs {
            println!("{what}");
            let text = if whole {
                text.clone()
            } else {
                text.replace("\"600 s\"", "\"60 s\"")
            };
            let args: Vec<&str> = args.iter().map(String::as_str).collect();
            let out = self.render("determinism", &text, &args)?;
            let found = recording_hash(&out, if whole { 600 } else { 60 })?;
            let expected = if whole {
                &reference
            } else {
                short.get_or_insert_with(|| found.clone())
            };
            checks.push(same(&what, expected, &found));
            self.drop_recording("determinism")?;
        }
        if !self.keep {
            self.drop_recording("static")?;
        }
        self.record("determinism", checks, json!({"sha256": reference}))
    }

    /// Case 6: an hour of the aircraft, streamed to a live GNSS-SDR.
    fn live(&mut self) -> TaskResult {
        header(&format!("live: {} minutes", 5 * LIVE_LEGS))?;
        let dir = self.work.join("live");
        if dir.exists() {
            fs::remove_dir_all(&dir)?;
        }
        fs::create_dir_all(dir.join("log"))?;
        let socket = format!("ipc://{}", dir.join("iq.sock").display());
        let text = self.scenario("aircraft", &[])?;
        // The manoeuvres once more for every five minutes.
        let (from, to) = (
            text.find("maneuvers = [\n")
                .ok_or_else(|| err("no maneuvers"))?
                + 14,
            text.find("\n]\n")
                .ok_or_else(|| err("no end of maneuvers"))?
                + 1,
        );
        let text = format!(
            "{}{}{}",
            &text[..from],
            text[from..to].repeat(LIVE_LEGS),
            &text[to..]
        )
        .replace("\"300 s\"", &format!("\"{} s\"", 300 * LIVE_LEGS))
        .replace(
            "kind = \"sigmf\"",
            &format!("kind = \"zmq_preview\"\nendpoint = \"{socket}\"\nqueue_blocks = 1000"),
        );
        let file = dir.join("scenario.toml");
        fs::write(&file, text)?;
        fs::copy(
            self.root.join("tests/gnss-sdr/live.conf"),
            dir.join("gnss-sdr.conf"),
        )?;
        // GNSS-SDR copies every sample that reaches it into this pipe, where they are counted.
        let pipe = dir.join("received.fifo");
        if !Command::new("mkfifo").arg(&pipe).status()?.success() {
            return Err(err("mkfifo failed"));
        }
        let (send, received) = mpsc::channel();
        thread::spawn(move || {
            let count = File::open(pipe).and_then(|mut f| io::copy(&mut f, &mut io::sink()));
            let _ = send.send(count);
        });
        let mut receiver = Container::start(&dir)?;
        // The subscriber retries until the simulator opens the socket.
        thread::sleep(Duration::from_secs(3));
        let log = File::create(dir.join("sim.log"))?;
        let status = self
            .sim()
            .args(["run", "--realtime"])
            .arg(&file)
            .arg("--out")
            .arg(dir.join("run"))
            .stdout(log.try_clone()?)
            .stderr(log)
            .status()?;
        thread::sleep(Duration::from_secs(5));
        receiver.stop()?;
        if !status.success() {
            return Err(err(format!(
                "the live run failed, see {}",
                dir.join("sim.log").display()
            )));
        }
        let bytes = received
            .recv_timeout(Duration::from_secs(60))
            .map_err(|_| err("GNSS-SDR never copied its samples"))??;
        let sent = 300 * LIVE_LEGS as u64 * SAMPLE_RATE;
        println!("samples sent {sent}, received {}", bytes / SAMPLE_BYTES);
        let telemetry = dir.join("run/run/telemetry.json");
        let mut checks = vec![Check {
            what: "underruns".into(),
            value: "0".into(),
            limit: "0".into(),
            pass: true, // An underrun fails the run.
        }];
        for key in ["preview_drops", "preview_publisher_drops"] {
            checks.push(Check::new(key, counter(&telemetry, key)?, 0.0, |v| {
                v == 0.0
            }));
        }
        checks.push(Check::new(
            "samples GNSS-SDR did not receive",
            Some(sent as f64 - bytes as f64 / SAMPLE_BYTES as f64),
            0.0,
            |v| v == 0.0,
        ));
        let score = score(
            &self.root,
            &dir,
            job(&dir.join("run"), "rx.l1", None, false),
        )?;
        checks.extend(judge(&score, MOTION));
        checks.extend(judge(&score, &[NoJumps]));
        self.record("live", checks, score)
    }

    fn judge(&mut self, name: &str, score: &Value, limits: &[Limit]) -> TaskResult {
        self.record(name, judge(score, limits), score.clone())
    }

    fn record(&mut self, name: &str, checks: Vec<Check>, score: Value) -> TaskResult {
        println!("\n{name}");
        for c in &checks {
            println!(
                "  {}  {:<38} {:>12}  limit {}",
                if c.pass { "pass" } else { "FAIL" },
                c.what,
                c.value,
                c.limit
            );
            self.failed |= !c.pass;
        }
        let list: Vec<Value> = checks
            .iter()
            .map(|c| json!({"check": c.what, "value": c.value, "limit": c.limit, "pass": c.pass}))
            .collect();
        self.report
            .insert(name.to_owned(), json!({"checks": list, "score": score}));
        // After every case, so that an interrupted campaign keeps its results.
        let text = serde_json::to_string_pretty(&json!({"image": IMAGE, "cases": self.report}))?;
        fs::write(self.work.join("report.json"), text)?;
        Ok(io::stdout().flush()?)
    }

    fn finish(self) -> TaskResult {
        println!("\nreport: {}", self.work.join("report.json").display());
        if self.failed {
            return Err(err("validate gnss: a limit was missed"));
        }
        println!("validate gnss passed.");
        Ok(())
    }
}

fn recording(run: &Path, stream: &str) -> PathBuf {
    run.join(format!("consumer/recording/{stream}.sigmf-data"))
}

fn same(what: &str, a: &str, b: &str) -> Check {
    Check {
        what: what.to_owned(),
        value: b[..12].to_owned(),
        limit: a[..12].to_owned(),
        pass: a == b,
    }
}

/// SHA-256 of a recording that must be `seconds` long.
fn recording_hash(run: &Path, seconds: u64) -> Res<String> {
    let path = recording(run, "rx.l1");
    let (found, due) = (
        fs::metadata(&path)?.len(),
        seconds * SAMPLE_RATE * SAMPLE_BYTES,
    );
    if found != due {
        return Err(err(format!(
            "{} has {found} bytes instead of {due}",
            path.display()
        )));
    }
    hash(&path)
}

/// Whether a finished run still is what its manifest says: its inputs, truth and samples.
fn intact(run: &Path) -> Res<bool> {
    let manifest: Value = serde_json::from_reader(io::BufReader::new(File::open(
        run.join("run/manifest.json"),
    )?))?;
    let mut files = vec![(&manifest["truth"], "path")];
    files.extend(
        manifest["assets"]
            .as_array()
            .into_iter()
            .flatten()
            .map(|a| (a, "resolved_path")),
    );
    let outputs = manifest["outputs"]
        .as_array()
        .map_or(&[][..], Vec::as_slice);
    files.extend(outputs.iter().map(|o| (o, "path")));
    for (record, key) in &files {
        let (Some(path), Some(sha256)) = (record[*key].as_str(), record["sha256"].as_str()) else {
            return Ok(false);
        };
        // An absolute path (an input) replaces the run's directory.
        let path = run.join(path);
        if !path.is_file() || hash(&path)? != sha256 {
            return Ok(false);
        }
    }
    Ok(!outputs.is_empty())
}

/// A counter at the head of a run's telemetry. The file holds a record per block, 1.3 GB
/// for an hour, so it is not parsed.
fn counter(telemetry: &Path, key: &str) -> Res<Option<f64>> {
    let mut head = String::new();
    File::open(telemetry)?
        .take(4096)
        .read_to_string(&mut head)?;
    Ok(head
        .split_once(&format!("\"{key}\":"))
        .and_then(|(_, rest)| rest.split([',', '}']).next())
        .and_then(|v| v.trim().parse().ok()))
}

/// SHA-256 of a file.
fn hash(path: &Path) -> Res<String> {
    let mut file = File::open(path).map_err(|e| err(format!("{}: {e}", path.display())))?;
    let mut h = Sha256::new();
    let mut buffer = vec![0; 1 << 20];
    loop {
        match file.read(&mut buffer)? {
            0 => return Ok(hex::encode(h.finalize())),
            n => h.update(&buffer[..n]),
        }
    }
}

/// The scorer's job for one stream of a run.
fn job(run: &Path, stream: &str, other: Option<&str>, corrected: bool) -> Value {
    json!({
        "quantize_nav": true,
        "truth": run.join("run/truth.json"),
        "stream": stream,
        "other_stream": other,
        "receiver_corrections": if corrected { "broadcast" } else { "off" },
        "broadcast": {"alpha": ALPHA, "beta": BETA},
        "noise_dbw_hz": NOISE_DBW_HZ,
    })
}

/// GNSS-SDR on one recording of `run`, and its score.
fn decode(root: &Path, work: &Path, run: &Path, d: &Decode) -> Res<Value> {
    let dir = work.join(format!("decode-{}", d.name));
    if dir.exists() {
        fs::remove_dir_all(&dir)?;
    }
    fs::create_dir_all(&dir)?;
    fs::hard_link(recording(run, d.stream), dir.join("samples.iq"))?;
    let score = receive(
        root,
        &dir,
        d.config,
        job(run, d.stream, d.other, d.corrected),
    )?;
    fs::remove_file(dir.join("samples.iq"))?;
    Ok(score)
}

/// Runs GNSS-SDR in `dir`, which holds `samples.iq`, and scores its output.
fn receive(root: &Path, dir: &Path, config: &str, job: Value) -> Res<Value> {
    fs::create_dir_all(dir.join("log"))?;
    fs::copy(
        root.join(format!("tests/gnss-sdr/{config}.conf")),
        dir.join("gnss-sdr.conf"),
    )?;
    Container::start(dir)?.wait()?;
    score(root, dir, job)
}

/// Whether GNSS-SDR recorded its tracking channels in `dir`.
fn config_dumps(dir: &Path) -> bool {
    dir.join("tracking_0.dat").is_file()
}

/// Runs the scorer on GNSS-SDR's files in `dir`.
fn score(root: &Path, dir: &Path, mut job: Value) -> Res<Value> {
    // GNSS-SDR names its RINEX files after the time of the run.
    let mut observations = None;
    for f in fs::read_dir(dir)? {
        let p = f?.path();
        let name = p.file_name().unwrap_or_default().to_string_lossy();
        if name.starts_with("GSDR") && name.ends_with('O') {
            if observations.is_some() {
                return Err(err(format!(
                    "several observation files in {}",
                    dir.display()
                )));
            }
            observations = Some(p.clone());
        }
    }
    let dumps = config_dumps(dir);
    // A receiver without a fix writes none; the tracking dump still scores it.
    if observations.is_none() && !dumps {
        return Err(err(format!(
            "GNSS-SDR wrote no observations, see {}",
            dir.join("stdout.txt").display()
        )));
    }
    let map = job.as_object_mut().expect("a job is an object");
    for (key, value) in [
        ("obs", json!(observations)),
        ("nav", json!(root.join(NAVIGATION))),
        ("pvt", json!(dir.join("pvt.dat"))),
        ("stdout", json!(dir.join("stdout.txt"))),
        ("log", json!(dir.join("log/gnss-sdr.log"))),
        ("tracking_dump", json!(dumps.then_some(dir))),
        ("epoch", json!(EPOCH)),
        ("gps_utc_offset_s", json!(GPS_UTC_OFFSET_S)),
        // The antennas configuration drops satellites at this level.
        ("lock_threshold_db_hz", json!(33.0)),
        ("sample_rate_hz", json!(SAMPLE_RATE)),
        ("settle_s", json!(5.0)),
        ("from_s", json!(0.0)),
        ("to_s", json!(1e9)),
        (
            "tracking",
            json!({"dll_bw_hz": 2.0, "integration_s": 0.001, "early_late_chips": 1.0}),
        ),
    ] {
        map.insert(key.to_owned(), value);
    }
    let (input, output) = (dir.join("job.json"), dir.join("score.json"));
    fs::write(&input, serde_json::to_string_pretty(&job)?)?;
    let o = Command::new(root.join("target/release/examples/gnss_score"))
        .arg(&input)
        .arg(&output)
        .output()?;
    if !o.status.success() {
        return Err(err(format!(
            "the scorer failed: {}",
            String::from_utf8_lossy(&o.stderr)
        )));
    }
    Ok(serde_json::from_str(&fs::read_to_string(output)?)?)
}

/// Compares a score with a case's limits.
fn judge(score: &Value, limits: &[Limit]) -> Vec<Check> {
    let empty = Vec::new();
    let satellites = score["satellites"].as_array().unwrap_or(&empty);
    let number = |v: &Value, path: &str| v.pointer(path).and_then(Value::as_f64);
    // The largest magnitude over the satellites, `None` if one that the receiver had to track
    // lacks the value.
    let largest = |value: &dyn Fn(&Value) -> Option<f64>| {
        let missing = |s: &&Value| s["coverage"].is_number() && value(s).is_none();
        if satellites.iter().any(|s| missing(&s)) {
            return None;
        }
        satellites
            .iter()
            .filter_map(value)
            .map(f64::abs)
            .max_by(f64::total_cmp)
    };
    let mut out = Vec::new();
    for limit in limits {
        match *limit {
            Each(what, path, max) => {
                out.push(Check::new(what, largest(&|s| number(s, path)), max, |v| {
                    v <= max
                }));
            }
            CodeNoise(path, max) => {
                let ratio = largest(&|s| Some(number(s, path)? / number(s, "/code_sigma_m")?));
                out.push(Check::new(
                    "pseudorange RMS over predicted",
                    ratio,
                    max,
                    |v| v <= max,
                ));
            }
            Whole(what, path, max) => {
                let v = number(score, path).map(f64::abs);
                out.push(Check::new(what, v, max, |v| v <= max));
            }
            Position(max) => {
                let squares: Option<Vec<f64>> = (0..3)
                    .map(|i| number(score, &format!("/position/mean_enu_m/{i}")).map(|x| x * x))
                    .collect();
                let v = squares.map(|s| s.iter().sum::<f64>().sqrt());
                out.push(Check::new("position mean, m", v, max, |v| v <= max));
            }
            Horizontal(max) => {
                let v = number(score, "/position/mean_enu_m/0")
                    .zip(number(score, "/position/mean_enu_m/1"))
                    .map(|(e, n)| (e * e + n * n).sqrt());
                out.push(Check::new("horizontal mean, m", v, max, |v| v <= max));
            }
            AtLeast(what, path, min) => {
                out.push(Check::new(what, number(score, path), min, |v| v >= min));
            }
            Axes(what, path, max) => {
                let v = score.pointer(path).and_then(Value::as_array).and_then(|a| {
                    a.iter()
                        .filter_map(Value::as_f64)
                        .map(f64::abs)
                        .max_by(f64::total_cmp)
                });
                out.push(Check::new(what, v, max, |v| v <= max));
            }
            Bias(horizontal, vertical) => {
                let at = |i: usize| {
                    let mean = number(score, &format!("/position/mean_enu_m/{i}"))?;
                    Some(mean - number(score, &format!("/position_bias_prediction/enu_m/{i}"))?)
                };
                let h = at(0).zip(at(1)).map(|(e, n)| (e * e + n * n).sqrt());
                out.push(Check::new(
                    "horizontal bias minus predicted, m",
                    h,
                    horizontal,
                    |v| v <= horizontal,
                ));
                out.push(Check::new(
                    "vertical bias minus predicted, m",
                    at(2).map(f64::abs),
                    vertical,
                    |v| v <= vertical,
                ));
            }
            Divergence(max) => {
                let d = largest(&|s| {
                    let seen = number(s, "/code_minus_carrier_change_m")?;
                    Some(seen - number(s, "/ionosphere_change_2x_m")?)
                });
                out.push(Check::new("code minus carrier − 2ΔI, m", d, max, |v| {
                    v <= max
                }));
            }
            Steps(max, least) => {
                let steps: Vec<f64> = satellites
                    .iter()
                    .flat_map(|s| s["cn0"]["steps"].as_array().into_iter().flatten())
                    .filter_map(|s| {
                        Some((number(s, "/measured_db")? - number(s, "/predicted_db")?).abs())
                    })
                    .collect();
                let worst = steps.iter().copied().max_by(f64::total_cmp);
                out.push(Check::new("C/N0 step error, dB", worst, max, |v| v <= max));
                out.push(Check::new(
                    "C/N0 steps seen",
                    Some(steps.len() as f64),
                    least as f64,
                    |v| v >= least as f64,
                ));
            }
            Losses(max, least) => {
                // Every loss has its own cause, and every predicted loss of a held satellite
                // came.
                let mut errors = Vec::new();
                let mut seen = 0;
                for s in satellites {
                    let list = |key: &str| s[key].as_array().into_iter().flatten();
                    let predicted: Vec<(f64, bool)> = list("predicted_losses")
                        .filter_map(|p| Some((number(p, "/time_s")?, p["held"] == true)))
                        .collect();
                    // Without data bits the receiver held no lock that could be lost: it
                    // had just acquired the satellite, or locked beside its carrier. One
                    // that was caught below the receiver's limit may go at any time; it
                    // neither fails nor takes a prediction that is not its own.
                    let lost: Vec<f64> = list("lock_losses")
                        .filter(|l| l["synced"] != false)
                        .filter_map(|l| {
                            let t = number(l, "/time_s")?;
                            let due = predicted.iter().any(|(p, _)| (t - p).abs() <= max);
                            (due || l["caught_below_limit"] != true).then_some(t)
                        })
                        .collect();
                    seen += lost.len();
                    errors.extend(pair_losses(&lost, &predicted));
                }
                let worst = errors.iter().copied().max_by(f64::total_cmp);
                out.push(Check::new("lock lost − predicted, s", worst, max, |v| {
                    v <= max
                }));
                out.push(Check::new(
                    "lost locks seen",
                    Some(seen as f64),
                    least as f64,
                    |v| v >= least as f64,
                ));
            }
            Unbroken => {
                let lost = satellites
                    .iter()
                    .flat_map(|s| s["lock_losses"].as_array().into_iter().flatten())
                    .filter(|l| {
                        // Losing a satellite as it sets is no fault.
                        let predicted = number(l, "/time_s")
                            .zip(number(l, "/predicted_s"))
                            .is_some_and(|(a, b)| (a - b).abs() <= 2.0);
                        let low = number(l, "/elevation_deg").is_some_and(|e| e < MASK_DEG);
                        !predicted && !low
                    })
                    .count();
                let any = (!satellites.is_empty()).then_some(lost as f64);
                out.push(Check::new("satellites lost in view", any, 0.0, |v| {
                    v == 0.0
                }));
            }
            Complete => {
                let first = number(score, "/position/first_fix_s");
                out.push(Check::new("first fix, s", first, 90.0, |v| v <= 90.0));
                // The self-test's truth ends with its capture, the others' 0.1 s before it.
                let missing = number(score, "/window/recording_end_s")
                    .zip(number(score, "/position/last_fix_s"))
                    .map(|(end, last)| end - last);
                out.push(Check::new(
                    "fixes missing at the end, s",
                    missing,
                    1.0,
                    |v| v <= 1.0,
                ));
                let gap = number(score, "/position/max_gap_s");
                out.push(Check::new("longest time without a fix, s", gap, 0.5, |v| {
                    v <= 0.5
                }));
                coverage(satellites, &mut out);
            }
            TrackedToEnd => {
                let missing = number(score, "/tracking_window/recording_end_s")
                    .zip(number(score, "/tracking_window/to_s"))
                    .map(|(end, last)| end - last);
                out.push(Check::new(
                    "tracking missing at the end, s",
                    missing,
                    1.0,
                    |v| v <= 1.0,
                ));
                let unknown = score["unknown_satellites"]
                    .as_array()
                    .map(|u| u.len() as f64);
                out.push(Check::new(
                    "satellites that are not there",
                    unknown,
                    0.0,
                    |v| v == 0.0,
                ));
            }
            Common => {
                let v = number(score, "/common/doppler_error_hz").map(f64::abs);
                out.push(Check::new("common Doppler error, Hz", v, 0.05, |v| {
                    v <= 0.05
                }));
                let v = number(score, "/common/slips");
                out.push(Check::new("common cycle slips", v, 0.0, |v| v == 0.0));
            }
            DriftLaw(from, to, max) => {
                let error = |which: &str| {
                    let t = number(score, &format!("/clock/drift_{which}_s"))?;
                    let seen = number(score, &format!("/clock/drift_{which}_ppm"))?;
                    Some((seen - (from + (to - from) * t / 600.0)).abs())
                };
                let v = error("first").zip(error("last")).map(|(a, b)| a.max(b));
                out.push(Check::new("drift against the scenario, ppm", v, max, |v| {
                    v <= max
                }));
            }
            NoJumps => {
                let n = score["clock"]["jumps"].as_array().map(|j| j.len() as f64);
                out.push(Check::new("lost blocks (clock jumps)", n, 0.0, |v| {
                    v == 0.0
                }));
            }
        }
    }
    out
}

/// Every satellite that the receiver had to track was tracked for 98 % of that time.
fn coverage(satellites: &[Value], out: &mut Vec<Check>) {
    let worst = satellites
        .iter()
        .filter_map(|s| s["coverage"].as_f64())
        .min_by(f64::total_cmp);
    // Without link levels (the self-test) nothing says what had to be tracked.
    if let Some(worst) = worst {
        out.push(Check::new(
            "least tracked satellite",
            Some(worst),
            0.98,
            |v| v >= 0.98,
        ));
    } else {
        let n = satellites.len() as f64;
        out.push(Check::new("satellites", Some(n), 8.0, |v| v >= 8.0));
    }
}

/// Pairs seen losses with predicted ones, nearest first and each at most once. Returns the
/// time differences, and for whatever is left over (a loss without a cause, or a loss that
/// was due on a held satellite and did not come) the distance to the nearest candidate.
fn pair_losses(lost: &[f64], predicted: &[(f64, bool)]) -> Vec<f64> {
    let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
    for (i, l) in lost.iter().enumerate() {
        for (k, (p, _)) in predicted.iter().enumerate() {
            pairs.push(((l - p).abs(), i, k));
        }
    }
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0).then((a.1, a.2).cmp(&(b.1, b.2))));
    let (mut used_l, mut used_p) = (BTreeSet::new(), BTreeSet::new());
    let mut out = Vec::new();
    for &(d, i, k) in &pairs {
        if !used_l.contains(&i) && !used_p.contains(&k) {
            used_l.insert(i);
            used_p.insert(k);
            out.push(d);
        }
    }
    let unpaired = predicted
        .iter()
        .enumerate()
        .filter(|(k, p)| p.1 && !used_p.contains(k))
        .count();
    out.extend((0..lost.len() - used_l.len() + unpaired).map(|_| f64::INFINITY));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn limits_judge_the_worst_satellite_and_fail_on_missing_values() {
        let score = json!({
            "satellites": [
                {"code": {"none": {"mean": 0.1}}, "slips": 0, "lock_losses": []},
                {"code": {"none": {"mean": -0.7}}, "slips": 0,
                 "lock_losses": [{"time_s": 50.0, "predicted_s": null}]},
            ],
            "position": {"mean_enu_m": [3.0, 4.0, 9.0], "rms_velocity_enu": [0.1, -0.4, 0.2]},
            "position_bias_prediction": {"enu_m": [3.0, 3.5, 7.0]},
            "clock": {"jumps": []},
        });
        let pass = |l: Limit| -> Vec<bool> { judge(&score, &[l]).iter().map(|c| c.pass).collect() };
        assert_eq!(pass(Each("mean", "/code/none/mean", 0.7)), [true]);
        assert_eq!(pass(Each("mean", "/code/none/mean", 0.6)), [false]);
        assert_eq!(pass(Each("absent", "/carrier_sd_cycles", 1.0)), [false]);
        assert_eq!(
            pass(Axes("velocity", "/position/rms_velocity_enu", 0.4)),
            [true]
        );
        assert_eq!(pass(Whole("absent", "/position/p95", 1.0)), [false]);
        assert_eq!(pass(Horizontal(5.0)), [true]);
        assert_eq!(pass(Horizontal(4.9)), [false]);
        assert_eq!(pass(Bias(0.5, 1.0)), [true, false]);
        assert_eq!(pass(Unbroken), [false]);
        assert_eq!(pass(NoJumps), [true]);
        for (elevation, held) in [(4.0, true), (6.0, false)] {
            let score = json!({"satellites": [{"lock_losses":
                [{"time_s": 50.0, "predicted_s": null, "elevation_deg": elevation}]}]});
            assert_eq!(judge(&score, &[Unbroken])[0].pass, held, "{elevation}");
        }
        assert_eq!(pass(Losses(2.0, 1)), [false, true]);
        for (caught_below, held) in [(true, true), (false, false)] {
            let score = json!({"satellites": [{
                "lock_losses": [
                    {"time_s": 20.8, "caught_below_limit": caught_below},
                    {"time_s": 159.6, "caught_below_limit": false}],
                "predicted_losses": [{"time_s": 159.2, "held": true}]}]});
            let checks = judge(&score, &[Losses(2.0, 1)]);
            assert_eq!((checks[0].pass, checks[1].pass), (held, true));
        }
        for (synced, held) in [(false, true), (true, false)] {
            let score = json!({"satellites": [{
                "lock_losses": [
                    {"time_s": 275.2, "caught_below_limit": false, "synced": synced},
                    {"time_s": 159.6, "caught_below_limit": false, "synced": true}],
                "predicted_losses": [{"time_s": 159.2, "held": true}]}]});
            assert_eq!(judge(&score, &[Losses(2.0, 1)])[0].pass, held);
        }
        // Being weak at first excuses no loss that was due and did not come.
        let score = json!({"satellites": [{
            "lock_losses": [{"time_s": 20.8, "caught_below_limit": true}],
            "predicted_losses": [{"time_s": 159.2, "held": true}]}]});
        assert!(!judge(&score, &[Losses(2.0, 0)])[0].pass);
        for limits in [
            STATIC,
            CORRECTED,
            UNCORRECTED,
            MAPS,
            MOTION,
            CLOCK,
            TOP,
            BELLY,
        ] {
            for c in judge(&json!({}), limits) {
                assert!(!c.pass, "{} passes without data", c.what);
            }
        }
    }

    #[test]
    fn a_satellite_that_had_to_be_tracked_must_have_every_value() {
        let pass = |s: Value, l: Limit| -> Vec<bool> {
            let score = json!({"satellites": [{"coverage": 1.0, "slips": 0}, s],
                "position": {"first_fix_s": 40.0, "last_fix_s": 599.0, "max_gap_s": 0.1},
                "window": {"recording_end_s": 599.9}});
            judge(&score, &[l]).iter().map(|c| c.pass).collect()
        };
        let slips = Each("slips", "/slips", 0.0);
        assert_eq!(pass(json!({"coverage": 0.99, "slips": 0}), slips), [true]);
        assert_eq!(pass(json!({"coverage": 0.99}), slips), [false]);
        assert_eq!(pass(json!({"coverage": null}), slips), [true]);
        // Seen for half the time it had to be.
        assert_eq!(
            pass(json!({"coverage": 0.5}), Complete),
            [true, true, true, false]
        );
        // A receiver that stopped after 100 s of 600 s.
        let score = json!({"satellites": [{"coverage": 1.0}],
            "position": {"first_fix_s": 40.0, "last_fix_s": 100.0, "max_gap_s": 0.1},
            "window": {"recording_end_s": 599.9}});
        let pass: Vec<bool> = judge(&score, &[Complete]).iter().map(|c| c.pass).collect();
        assert_eq!(pass, [true, false, true, true]);
    }

    #[test]
    fn each_loss_has_its_own_cause() {
        let held = |t: f64| (t, true);
        assert_eq!(
            pair_losses(&[10.5, 50.2], &[held(10.0), held(50.0)]).len(),
            2
        );
        // Two losses cannot share a prediction, nor can one loss stand for two predictions.
        let worst = |l: &[f64], p: &[(f64, bool)]| {
            pair_losses(l, p)
                .into_iter()
                .max_by(f64::total_cmp)
                .unwrap()
        };
        assert!(worst(&[10.5, 11.0], &[held(10.0)]).is_infinite());
        assert!(worst(&[10.5], &[held(10.0), held(11.0)]).is_infinite());
        // A loss that was due on a satellite the receiver did not hold is none.
        assert!((worst(&[10.5], &[held(10.0), (90.0, false)]) - 0.5).abs() < 1e-9);
    }

    #[test]
    fn the_drift_is_checked_against_the_scenario() {
        let v = |last: f64| {
            let score = json!({"clock": {"drift_first_s": 60.0, "drift_first_ppm": 2.1,
                "drift_last_s": 600.0, "drift_last_ppm": last}});
            judge(&score, &[DriftLaw(2.0, 3.0, 0.01)])[0].pass
        };
        assert!(v(3.005));
        // An oscillator that does not age.
        assert!(!v(2.1));
    }

    #[test]
    fn telemetry_counters_come_from_the_head() {
        let path = std::env::temp_dir().join(format!("iqsim-telemetry-{}", std::process::id()));
        fs::write(&path, "{\"a\":1,\"preview_drops\":12,\"blocks\":[]}").unwrap();
        let (seen, absent) = (counter(&path, "preview_drops"), counter(&path, "other"));
        fs::remove_file(&path).unwrap();
        assert_eq!((seen.unwrap(), absent.unwrap()), (Some(12.0), None));
    }

    #[test]
    fn every_case_has_its_files() {
        let root = workspace_root();
        for r in &RENDERS {
            assert!(CASES.contains(&r.case));
            assert!(
                root.join(format!("tests/gnss-sdr/cases/{}.toml", r.scenario))
                    .is_file()
            );
            for d in r.decodes {
                assert!(
                    root.join(format!("tests/gnss-sdr/{}.conf", d.config))
                        .is_file()
                );
            }
        }
    }
}
