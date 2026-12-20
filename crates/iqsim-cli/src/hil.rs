//! Hardware in the loop (contracts §27): `sim run --hil`, `sim hil probe` and
//! `sim calibrate`.
//!
//! The runtime has no hardware dependency. It asks this module for a
//! [`HardwareSink`], which wraps an `iqsim_hil::session::TxSession` built from the
//! resolved `[hil]` plan. Without the `uhd` feature the commands that radiate refuse
//! with exit status 2 and name the `sim-uhd` executable; `sim hil probe` still reports
//! what the build supports.

use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;
use std::time::{Duration, Instant};

use iqsim_hil::device::Opener;
use iqsim_hil::session::{ChannelConfig, RadioConfig, TxSession};
use iqsim_hil::{HilError, HilErrorKind};
use iqsim_runtime::RunError;
use iqsim_runtime::hil::{HardwareBlock, HardwareOutput, HardwareSink, ResolvedHil, Samples};

use crate::usage_error;

const NO_UHD: &str = "this build has no UHD support; use the `sim-uhd` executable from the same package (built with the `uhd` feature)";

fn run_error(e: HilError) -> RunError {
    match e.kind {
        HilErrorKind::Underflow => RunError::DeviceUnderflow {
            device: e.device,
            message: e.message,
        },
        HilErrorKind::Setup | HilErrorKind::Transport => RunError::Hardware {
            device: e.device,
            message: e.message,
        },
    }
}

/// µHz to Hz. Exact for every frequency a radio can tune (below 2⁵³ µHz ≈ 9 GHz).
fn hz(uhz: i64) -> f64 {
    uhz as f64 / 1e6
}

/// The session's radios from the resolved plan, channels in [`ResolvedHil::tx`]
/// order (which is also the order of each block's streams).
pub(crate) fn radio_configs(hil: &ResolvedHil) -> Vec<RadioConfig> {
    hil.devices
        .iter()
        .filter(|d| hil.tx.iter().any(|t| t.device == d.name))
        .map(|d| RadioConfig {
            name: d.name.clone(),
            model: d.model,
            serial: d.serial.clone(),
            args: d.args.clone(),
            clock_source: d.clock_source.clone(),
            time_source: d.time_source.clone(),
            master_clock_hz: d.master_clock_uhz.map(hz),
            rate: hil
                .tx
                .iter()
                .find(|t| t.device == d.name)
                .map_or((1, 1), |t| t.rate),
            start_delay: Duration::from_nanos((d.start_delay_ps / 1000).max(0) as u64),
            level_tolerance_db: d.level_tolerance_db,
            calibration: d.calibration_data.clone(),
            channels: hil
                .tx
                .iter()
                .enumerate()
                .filter(|(_, t)| t.device == d.name)
                .map(|(i, t)| ChannelConfig {
                    stream: t.stream.clone(),
                    stream_index: i,
                    channel: t.channel,
                    antenna: t.antenna.clone(),
                    frequency_hz: hz(t.device_center_uhz),
                    bandwidth_hz: hz(t.bandwidth_uhz),
                    inverted: t.inverted,
                    target_full_scale_dbm: t.target_full_scale_dbm,
                    path_loss_db: t.path_loss_db,
                    planned_gain_db: t.planned_gain_db,
                })
                .collect(),
        })
        .collect()
}

/// [`HardwareSink`] over a [`TxSession`].
struct SessionSink(TxSession);

impl HardwareSink for SessionSink {
    fn deliver(&mut self, block: HardwareBlock<'_>) -> Result<(), RunError> {
        let mut streams = Vec::with_capacity(block.streams.len());
        for s in &block.streams {
            match s {
                Samples::Ci16(v) => streams.push(v.as_slice()),
                Samples::Cf32(_) => {
                    return Err(RunError::Hardware {
                        device: iqsim_runtime::hil::HIL_SINK.to_owned(),
                        message: "a transmitted stream is not sc16".to_owned(),
                    });
                }
            }
        }
        self.0.deliver(&streams).map_err(run_error)
    }

    fn finish(self: Box<Self>, deadline: Option<Instant>) -> Result<HardwareOutput, RunError> {
        let (recordings, record) = self.0.finish(deadline).map_err(run_error)?;
        Ok(HardwareOutput { recordings, record })
    }
}

/// Records `prepared` with its radios opened through `opener`.
pub(crate) fn record(
    prepared: iqsim_runtime::PreparedRun,
    out: &Path,
    service: Option<&mut dyn iqsim_contracts::control::ControlService>,
    opener: Arc<Opener>,
    uhd_version: String,
) -> Result<iqsim_contracts::RunManifest, RunError> {
    prepared.record_hardware(
        out,
        service,
        Box::new(move |hil: &ResolvedHil| {
            let session = TxSession::open(radio_configs(hil), &*opener, uhd_version, hil.tx.len())
                .map_err(run_error)?;
            Ok(Box::new(SessionSink(session)) as Box<dyn HardwareSink>)
        }),
    )
}

/// The real radios' opener and libuhd version, or the reason there are none.
pub(crate) fn uhd_opener() -> Result<(Arc<Opener>, String), &'static str> {
    #[cfg(feature = "uhd")]
    {
        Ok((
            Arc::from(iqsim_hil::uhd::opener()),
            iqsim_hil::uhd::version(),
        ))
    }
    #[cfg(not(feature = "uhd"))]
    {
        Err(NO_UHD)
    }
}

/// `sim hil probe [--json]`.
pub(crate) fn probe(args: &[OsString]) -> ExitCode {
    let json = match args {
        [] => false,
        [a] if a == "--json" => true,
        _ => return usage_error("hil probe: takes only --json"),
    };
    let images = std::env::var("UHD_IMAGES_DIR").ok();
    #[cfg(feature = "uhd")]
    let (version, devices) = (
        Some(iqsim_hil::uhd::version()),
        iqsim_hil::uhd::find("").map_err(|e| e.message),
    );
    #[cfg(not(feature = "uhd"))]
    let (version, devices): (Option<String>, Result<Vec<String>, String>) = (None, Ok(Vec::new()));
    if json {
        let v = serde_json::json!({
            "uhd_support": iqsim_hil::UHD_SUPPORT,
            "uhd_version": version,
            "uhd_images_dir": images,
            "devices": devices.as_ref().ok(),
            "error": devices.as_ref().err(),
        });
        println!("{}", serde_json::to_string_pretty(&v).expect("json"));
    } else {
        match &version {
            Some(v) => println!("UHD support: yes (libuhd {v})"),
            None => println!("UHD support: no ({NO_UHD})"),
        }
        println!(
            "UHD_IMAGES_DIR: {}",
            images
                .as_deref()
                .unwrap_or("(unset: UHD's default images directory)")
        );
        match &devices {
            Ok(d) if d.is_empty() && version.is_some() => println!("devices: none found"),
            Ok(d) => {
                for x in d {
                    println!("device: {x}");
                }
            }
            Err(e) => println!("device search failed: {e}"),
        }
    }
    if devices.is_err() {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}

/// A number with an optional SI unit suffix (`915MHz`, `4 MS/s`, `10dB`, `0.5`).
fn quantity(text: &str, units: &[(&str, f64)]) -> Result<f64, String> {
    let t = text.trim();
    let split = t
        .find(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | '+' | 'e' | 'E')))
        .unwrap_or(t.len());
    // `e` may begin a unit, not an exponent (none of ours do).
    let (num, unit) = t.split_at(split);
    let value: f64 = num
        .parse()
        .map_err(|_| format!("\"{text}\" is not a number"))?;
    let unit = unit.trim();
    if unit.is_empty() {
        return Ok(value);
    }
    units
        .iter()
        .find(|(u, _)| u.eq_ignore_ascii_case(unit))
        .map(|(_, m)| value * m)
        .ok_or_else(|| {
            format!(
                "\"{text}\": unknown unit (use {})",
                units.iter().map(|(u, _)| *u).collect::<Vec<_>>().join(", ")
            )
        })
}

const HZ: &[(&str, f64)] = &[("Hz", 1.0), ("kHz", 1e3), ("MHz", 1e6), ("GHz", 1e9)];
const SPS: &[(&str, f64)] = &[("S/s", 1.0), ("kS/s", 1e3), ("MS/s", 1e6)];
const DB: &[(&str, f64)] = &[("dB", 1.0)];

/// `a,b,c` or `start:stop:step` (inclusive), or a mix.
fn list(text: &str, units: &[(&str, f64)]) -> Result<Vec<f64>, String> {
    let mut out = Vec::new();
    for item in text.split(',') {
        let parts: Vec<&str> = item.split(':').collect();
        match parts.as_slice() {
            [one] => out.push(quantity(one, units)?),
            [a, b, step] => {
                let (a, b, step) = (
                    quantity(a, units)?,
                    quantity(b, units)?,
                    quantity(step, units)?,
                );
                if !step.is_finite() || step <= 0.0 || b < a {
                    return Err(format!(
                        "\"{item}\": use start:stop:step with stop ≥ start and step > 0"
                    ));
                }
                let n = ((b - a) / step + 1e-9).floor() as u64;
                if n > 1000 {
                    return Err(format!("\"{item}\" has more than 1000 points"));
                }
                out.extend((0..=n).map(|k| a + k as f64 * step));
            }
            _ => return Err(format!("\"{item}\": use a value or start:stop:step")),
        }
    }
    if out.windows(2).any(|w| w[1] <= w[0]) {
        return Err(format!("\"{text}\" must be strictly increasing"));
    }
    Ok(out)
}

/// `sim calibrate` options.
#[derive(Debug)]
struct CalibrateArgs {
    plan: iqsim_hil::calibrate::CalibrationPlan,
    args: String,
    out: PathBuf,
    yes: bool,
}

fn parse_calibrate(args: &[OsString]) -> Result<CalibrateArgs, String> {
    let mut map = std::collections::BTreeMap::new();
    let mut yes = false;
    let mut i = 0;
    while i < args.len() {
        let a = args[i].to_string_lossy().into_owned();
        if a == "--yes" {
            yes = true;
            i += 1;
            continue;
        }
        let Some(key) = a.strip_prefix("--") else {
            return Err(format!("unexpected argument {a}"));
        };
        let known = [
            "model",
            "serial",
            "args",
            "channel",
            "antenna",
            "frequencies",
            "gains",
            "backoff",
            "tone-offset",
            "rate",
            "instrument",
            "out",
        ];
        if !known.contains(&key) {
            return Err(format!("unknown option --{key}"));
        }
        let Some(v) = args.get(i + 1) else {
            return Err(format!("--{key} needs a value"));
        };
        if map
            .insert(key.to_owned(), v.to_string_lossy().into_owned())
            .is_some()
        {
            return Err(format!("--{key} given twice"));
        }
        i += 2;
    }
    let need = |k: &str| map.get(k).cloned().ok_or_else(|| format!("missing --{k}"));
    let model_text = need("model")?;
    let model = iqsim_contracts::hil::RadioModel::parse(&model_text)
        .ok_or_else(|| format!("unknown model \"{model_text}\" (b205mini or x410)"))?;
    let caps = model.caps();
    let serial = need("serial")?;
    if serial.trim().is_empty() || serial.contains([',', '=']) {
        return Err("expected a device serial without UHD arguments".to_owned());
    }
    let channel: u32 = map.get("channel").map_or(Ok(0), |c| {
        c.parse()
            .map_err(|_| format!("--channel \"{c}\" is not a channel number"))
    })?;
    if channel >= caps.tx_channels {
        return Err(format!("the {} has no TX channel {channel}", model.name()));
    }
    let antenna = map
        .get("antenna")
        .cloned()
        .unwrap_or_else(|| caps.tx_antennas[0].to_owned());
    if !caps.tx_antennas.contains(&antenna.as_str()) {
        return Err(format!(
            "the {} has no TX antenna \"{antenna}\"",
            model.name()
        ));
    }
    let frequencies_hz = list(&need("frequencies")?, HZ)?;
    if let Some(f) = frequencies_hz
        .iter()
        .find(|f| **f < caps.tune_min_hz || **f > caps.tune_max_hz)
    {
        return Err(format!(
            "{} MHz is outside the {}'s tuning range",
            f / 1e6,
            model.name()
        ));
    }
    let gains_db = list(&need("gains")?, DB)?;
    let mut extra = map.get("args").cloned().unwrap_or_default();
    for key in ["serial", "master_clock_rate", "type"] {
        if extra
            .split(',')
            .any(|kv| kv.split('=').next().map(str::trim) == Some(key))
        {
            return Err(format!("--args must not set `{key}`"));
        }
    }
    let mut uhd_args = format!("serial={serial}");
    if !extra.is_empty() {
        uhd_args.push(',');
        uhd_args.push_str(&std::mem::take(&mut extra));
    }
    Ok(CalibrateArgs {
        plan: iqsim_hil::calibrate::CalibrationPlan {
            model,
            serial,
            channel,
            antenna,
            frequencies_hz,
            gains_db,
            backoff_db: map.get("backoff").map_or(Ok(10.0), |b| quantity(b, DB))?,
            tone_offset_hz: map
                .get("tone-offset")
                .map_or(Ok(100e3), |t| quantity(t, HZ))?,
            rate: map.get("rate").map_or(Ok(1e6), |r| quantity(r, SPS))?,
            instrument: map.get("instrument").cloned().unwrap_or_default(),
        },
        args: uhd_args,
        out: PathBuf::from(need("out")?),
        yes,
    })
}

/// Writes `text` to `path` through a temporary file in the same directory.
fn write_atomic(path: &Path, text: &str) -> std::io::Result<()> {
    let dir = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let tmp = dir.join(format!(
        ".{}.tmp",
        path.file_name()
            .map_or("calibration".into(), |n| n.to_string_lossy())
    ));
    std::fs::write(&tmp, text)?;
    std::fs::rename(&tmp, path)
}

/// Runs a calibration against an opened radio and writes (or merges into) the file.
fn calibrate_with(
    a: &CalibrateArgs,
    opener: &Opener,
    input: &mut dyn std::io::BufRead,
    prompt: &mut dyn std::io::Write,
) -> Result<String, String> {
    let existing = match std::fs::read_to_string(&a.out) {
        Ok(text) => Some(
            iqsim_contracts::hil::TxCalibration::from_json(&text)
                .map_err(|e| format!("{}: {e}", a.out.display()))?,
        ),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => return Err(format!("{}: {e}", a.out.display())),
    };
    let mut dev = opener(&a.args).map_err(|e| e.message)?;
    let cal = iqsim_hil::calibrate::calibrate(&mut *dev, &a.plan, input, prompt)
        .map_err(|e| e.message)?;
    drop(dev);
    let cal = match existing {
        Some(old) => iqsim_hil::calibrate::merge(old, cal)?,
        None => cal,
    };
    let text = cal.to_json();
    write_atomic(&a.out, &text).map_err(|e| format!("{}: {e}", a.out.display()))?;
    Ok(format!(
        "{}: calibration for {} {} channel {} written",
        a.out.display(),
        a.plan.model.name(),
        a.plan.serial,
        a.plan.channel
    ))
}

/// `sim calibrate …`.
pub(crate) fn calibrate(args: &[OsString]) -> ExitCode {
    let a = match parse_calibrate(args) {
        Ok(a) => a,
        Err(e) => return usage_error(&format!("calibrate: {e}")),
    };
    let (opener, _) = match uhd_opener() {
        Ok(o) => o,
        Err(e) => return usage_error(&format!("calibrate: {e}")),
    };
    let freqs: Vec<String> = a
        .plan
        .frequencies_hz
        .iter()
        .map(|f| format!("{} MHz", f / 1e6))
        .collect();
    eprintln!(
        "warning: this transmits a CW tone from {} {} channel {} ({}) at {} (+{} kHz), gains {:?} dB.\n\
         Connect the radio to the analyzer or power meter through a cable and attenuators;\n\
         never radiate into an antenna on frequencies you are not licensed for.",
        a.plan.model.name(),
        a.plan.serial,
        a.plan.channel,
        a.plan.antenna,
        freqs.join(", "),
        a.plan.tone_offset_hz / 1e3,
        a.plan.gains_db
    );
    let stdin = std::io::stdin();
    let mut input = stdin.lock();
    if !a.yes {
        eprint!("transmit? type yes to continue: ");
        let mut line = String::new();
        if std::io::BufRead::read_line(&mut input, &mut line).is_err() || line.trim() != "yes" {
            eprintln!("sim calibrate: not confirmed; nothing transmitted");
            return ExitCode::FAILURE;
        }
    }
    match calibrate_with(&a, &*opener, &mut input, &mut std::io::stderr()) {
        Ok(msg) => {
            println!("{msg}");
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("sim calibrate: error: {e}");
            ExitCode::FAILURE
        }
    }
}

/// Bind a real input only for a live run. Replay never calls this adapter.
pub fn receive(
    prepared: iqsim_runtime::PreparedRun,
    out: &std::path::Path,
    service: Option<&mut dyn iqsim_contracts::control::ControlService>,
) -> Result<iqsim_contracts::manifest::RunManifest, iqsim_runtime::RunError> {
    let Some(config) = prepared.rx_config() else {
        return prepared.record(out, service);
    };
    #[cfg(not(feature = "uhd"))]
    {
        let _ = config;
        Err(iqsim_runtime::RunError::Io(
            "sdr_rx requires sim-uhd run --realtime".into(),
        ))
    }
    #[cfg(feature = "uhd")]
    {
        struct Receiver(iqsim_hil::uhd::Rx);
        impl iqsim_runtime::rx::Device for Receiver {
            fn start(
                &mut self,
                c: &iqsim_runtime::rx::Config,
            ) -> Result<(std::time::Instant, i64), String> {
                self.0.start(c.samples).map_err(|e| e.to_string())
            }
            fn receive(&mut self, b: &mut [[i16; 2]]) -> Result<(usize, i64), String> {
                self.0.receive(b).map_err(|e| e.to_string())
            }
        }
        let dev = iqsim_hil::uhd::Rx::open(
            config.model,
            &config.serial,
            config.channel as usize,
            config.rate[0] as f64 / config.rate[1] as f64,
            config.center_uhz as f64 / 1e6,
            config.gain_db,
        )
        .map_err(|e| iqsim_runtime::RunError::Io(e.to_string()))?;
        prepared.record_rx(out, service, Box::new(Receiver(dev)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use iqsim_hil::fake::{FakeDevice, FakeSettings};

    fn args(s: &str) -> Vec<OsString> {
        s.split_whitespace().map(OsString::from).collect()
    }

    #[test]
    fn quantities_and_lists_parse() {
        assert_eq!(quantity("915MHz", HZ).unwrap(), 915e6);
        assert_eq!(quantity("4 MS/s", SPS).unwrap(), 4e6);
        assert_eq!(list("0:20:10", DB).unwrap(), vec![0.0, 10.0, 20.0]);
        assert_eq!(list("910MHz,915MHz", HZ).unwrap(), vec![910e6, 915e6]);
        assert!(list("915MHz,910MHz", HZ).is_err());
        assert!(quantity("5 furlongs", HZ).is_err());
    }

    #[test]
    fn calibrate_options_are_checked() {
        let ok = parse_calibrate(&args(
            "--model b205mini --serial 31A5 --frequencies 915MHz --gains 0:60:30 --out c.json --yes",
        ))
        .unwrap();
        assert_eq!(ok.args, "serial=31A5");
        assert_eq!(ok.plan.antenna, "TX/RX");
        assert_eq!(ok.plan.gains_db, vec![0.0, 30.0, 60.0]);
        for bad in [
            "--model b205mini --serial 31A5 --frequencies 10MHz --gains 0:60:30 --out c.json",
            "--model b205mini --serial 31A5 --channel 1 --frequencies 915MHz --gains 0:60:30 --out c.json",
            "--model b205mini --serial 31A5 --args serial=9 --frequencies 915MHz --gains 0:60:30 --out c.json",
            "--model b210 --serial 31A5 --frequencies 915MHz --gains 0:60:30 --out c.json",
            "--model b205mini --frequencies 915MHz --gains 0:60:30 --out c.json",
        ] {
            assert!(parse_calibrate(&args(bad)).is_err(), "{bad}");
        }
    }

    #[test]
    fn calibration_is_written_and_merged() {
        let dir = std::env::temp_dir().join(format!("iqsim-cal-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let out = dir.join("cal.json");
        let _ = std::fs::remove_file(&out);
        let a = parse_calibrate(&args(&format!(
            "--model b205mini --serial 31A5 --frequencies 915MHz,920MHz --gains 0:60:30 --out {}",
            out.display()
        )))
        .unwrap();
        let opener: Arc<Opener> = Arc::new(|args: &str| {
            Ok(
                Box::new(FakeDevice::new(FakeSettings::new("B205mini", "31A5", 1), args).0)
                    as Box<dyn iqsim_hil::device::TxDevice>,
            )
        });
        let readings = b"-60\n-30\n0\n-61\n-31\n-1\n";
        calibrate_with(&a, &*opener, &mut &readings[..], &mut Vec::new()).unwrap();
        let cal =
            iqsim_contracts::hil::TxCalibration::from_json(&std::fs::read_to_string(&out).unwrap())
                .unwrap();
        assert_eq!(cal.channels[0].full_scale_dbm[1], vec![-51.0, -21.0, 9.0]);
        // A second run for the same channel replaces it.
        let readings = b"-50\n-20\n10\n-51\n-21\n9\n";
        calibrate_with(&a, &*opener, &mut &readings[..], &mut Vec::new()).unwrap();
        let cal =
            iqsim_contracts::hil::TxCalibration::from_json(&std::fs::read_to_string(&out).unwrap())
                .unwrap();
        assert_eq!(cal.channels.len(), 1);
        assert_eq!(cal.channels[0].full_scale_dbm[0][0], -40.0);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// A copy of `examples/hil_b205mini.toml` and its tables in a fresh directory,
    /// shortened to 20 ms, with `edit` applied to the scenario text.
    fn hil_scenario(tag: &str, edit: &dyn Fn(String) -> String) -> PathBuf {
        let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
        let dir = std::env::temp_dir().join(format!("iqsim-hil-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("hil")).unwrap();
        for f in ["b205mini_calibration.json", "sma_cable.json"] {
            std::fs::copy(examples.join("hil").join(f), dir.join("hil").join(f)).unwrap();
        }
        let text = std::fs::read_to_string(examples.join("hil_b205mini.toml"))
            .unwrap()
            .replace("duration = \"500 ms\"", "duration = \"20 ms\"");
        std::fs::write(dir.join("scenario.toml"), edit(text)).unwrap();
        dir
    }

    type Logs = Arc<std::sync::Mutex<Vec<Arc<std::sync::Mutex<iqsim_hil::fake::FakeLog>>>>>;

    fn fake_opener(serial: &'static str, logs: Logs) -> Arc<Opener> {
        Arc::new(move |args: &str| {
            let mut settings = FakeSettings::new("B205mini", serial, 1);
            settings.master_clock_hz = Some(32e6);
            let (dev, log) = FakeDevice::new(settings, args);
            logs.lock().unwrap().push(log);
            Ok(Box::new(dev) as Box<dyn iqsim_hil::device::TxDevice>)
        })
    }

    fn run_fake(
        dir: &Path,
        serial: &'static str,
    ) -> (Result<iqsim_contracts::RunManifest, RunError>, Logs) {
        let logs = Logs::default();
        let prepared = iqsim_runtime::prepare_run(
            &dir.join("scenario.toml"),
            iqsim_runtime::RunOptions::with_threads(2),
            true,
        )
        .unwrap();
        let m = record(
            prepared,
            &dir.join("out"),
            None,
            fake_opener(serial, logs.clone()),
            "fake".into(),
        );
        (m, logs)
    }

    fn sent_sha(logs: &Logs) -> String {
        use sha2::Digest;
        let logs = logs.lock().unwrap();
        let log = logs[0].lock().unwrap();
        let mut h = sha2::Sha256::new();
        for x in &log.samples[0] {
            h.update(x.to_le_bytes());
        }
        hex::encode(h.finalize())
    }

    #[test]
    fn a_hil_run_transmits_records_and_replays_without_hardware() {
        let dir = hil_scenario("run", &|s| s);
        let (m, logs) = run_fake(&dir, "EXAMPLE0");
        let m = m.unwrap();
        assert_eq!(m.run_mode, "hil");
        let out = m
            .outputs
            .iter()
            .find(|o| o.path == "uhd:b205/0#port")
            .expect("radio output");
        assert_eq!(out.sample_count, 80_000);
        // The record is what the radio was handed.
        assert_eq!(out.sha256, sent_sha(&logs));
        let hil = m.hil.as_ref().expect("hil record");
        let ch = &hil.devices[0].channels[0];
        assert_eq!(hil.devices[0].serial, "EXAMPLE0");
        assert_eq!(
            (ch.rate_hz, ch.rf_freq_hz, ch.samples),
            (4e6, 915e6, 80_000)
        );
        assert!((ch.achieved_full_scale_dbm - -40.0).abs() < 1e-9);
        {
            let logs = logs.lock().unwrap();
            let log = logs[0].lock().unwrap();
            assert_eq!(log.args, "serial=EXAMPLE0,master_clock_rate=32000000");
            // One timed start of burst, one end of burst.
            assert!(log.sends[0].meta.start_of_burst && log.sends[0].meta.time.is_some());
            assert!(log.sends.last().unwrap().meta.end_of_burst);
        }
        let manifest = dir.join("out/run/manifest.json");
        let r =
            iqsim_runtime::replay_with(&manifest, iqsim_runtime::RunOptions::with_threads(2), None)
                .unwrap();
        assert_eq!(r.outputs_matched, 1);
        let bundle = dir.join("bundle");
        iqsim_runtime::write_bundle(&manifest, &bundle).unwrap();
        let replay =
            iqsim_runtime::replay_bundle(&bundle, iqsim_runtime::RunOptions::with_threads(2))
                .unwrap();
        assert_eq!(replay.outputs_matched, 1);
        // A changed calibration table is caught before rendering.
        let cal = dir.join("hil/b205mini_calibration.json");
        let text = std::fs::read_to_string(&cal)
            .unwrap()
            .replace("-32.0", "-31.0");
        std::fs::write(&cal, text).unwrap();
        let e =
            iqsim_runtime::replay_with(&manifest, iqsim_runtime::RunOptions::with_threads(2), None)
                .unwrap_err()
                .to_string();
        assert!(
            e.contains("hil/b205/calibration") && e.contains("changed"),
            "{e}"
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_radio_with_another_serial_is_refused_before_sending() {
        let dir = hil_scenario("serial", &|s| s);
        let (m, logs) = run_fake(&dir, "OTHER");
        let e = m.unwrap_err();
        assert!(matches!(e, RunError::Hardware { .. }), "{e}");
        assert!(e.to_string().contains("serial OTHER"), "{e}");
        assert!(logs.lock().unwrap()[0].lock().unwrap().sends.is_empty());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Tap isolation (contracts §5.5): the bytes handed to the radio do not change
    /// with any virtual-receiver setting or the noise seed.
    #[test]
    fn radio_samples_ignore_virtual_receiver_settings() {
        let receiver = |front_end: &str, extra: &str| {
            format!(
                "\n[[receivers]]\nname = \"rx\"\nplatform = \"site\"\nmount = \"mast\"\n{extra}\n\n\
                 [[receivers.channels]]\nname = \"ch0\"\ncenter_frequency = \"915 MHz\"\n\
                 sample_rate = \"4 MS/s\"\nbandwidth = \"{front_end}\nadc = {{ full_scale = \"-40 dBm\", bits = 12 }}\n\
                 sinks = [\"recording\"]\n\n[[sinks]]\nname = \"recording\"\nkind = \"sigmf\"\n"
            )
        };
        let variants = [
            (
                "base",
                receiver(
                    "3 MHz\"\nfront_end = { gain = \"30 dB\", noise_figure = \"5 dB\" }",
                    "",
                ),
                None,
            ),
            (
                "h_rx",
                receiver(
                    "1 MHz\"\nfront_end = { gain = \"30 dB\", noise_figure = \"5 dB\" }",
                    "",
                ),
                None,
            ),
            (
                "gain_nf",
                receiver(
                    "3 MHz\"\nfront_end = { gain = \"10 dB\", noise_figure = \"12 dB\" }",
                    "",
                ),
                None,
            ),
            (
                "clock",
                receiver(
                    "3 MHz\"\nfront_end = { gain = \"30 dB\", noise_figure = \"5 dB\" }",
                    "clock = { offset = \"40 ns\", frequency_error_ppm = 2.0 }",
                ),
                None,
            ),
            (
                "seed",
                receiver(
                    "3 MHz\"\nfront_end = { gain = \"30 dB\", noise_figure = \"5 dB\" }",
                    "",
                ),
                Some("seed = 43"),
            ),
        ];
        let mut first = None;
        let mut rx_hashes = std::collections::BTreeSet::new();
        for (tag, rx, seed) in variants {
            let dir = hil_scenario(tag, &|s: String| {
                let s = s + &rx;
                match seed {
                    Some(line) => s.replace("seed = 1", line),
                    None => s,
                }
            });
            let (m, logs) = run_fake(&dir, "EXAMPLE0");
            let m = m.unwrap_or_else(|e| panic!("{tag}: {e}"));
            let sent = sent_sha(&logs);
            assert_eq!(
                *first.get_or_insert_with(|| sent.clone()),
                sent,
                "{tag}: radio samples changed"
            );
            let rx = m.outputs.iter().find(|o| o.stream_id == "rx.ch0").unwrap();
            assert!(
                rx_hashes.insert(rx.sha256.clone()),
                "{tag}: receiver output did not change"
            );
            std::fs::remove_dir_all(&dir).unwrap();
        }
    }

    fn configs(tag: &str) -> Vec<RadioConfig> {
        let dir = hil_scenario(tag, &|s| s);
        let prepared = iqsim_runtime::prepare_run(
            &dir.join("scenario.toml"),
            iqsim_runtime::RunOptions::with_threads(2),
            true,
        )
        .unwrap();
        let cfg = radio_configs(prepared.hil_plan().unwrap());
        std::fs::remove_dir_all(dir).unwrap();
        cfg
    }

    #[test]
    fn negotiation_and_async_faults_stop_transmission() {
        use iqsim_hil::device::EventCode::*;
        let cfg = configs("fault");
        let mut settings = FakeSettings::new("B205mini", "EXAMPLE0", 1);
        settings.master_clock_hz = Some(32e6);
        let open = |s: FakeSettings| {
            TxSession::open(
                cfg.clone(),
                &move |a| Ok(Box::new(FakeDevice::new(s.clone(), a).0)),
                "fake".into(),
                1,
            )
        };
        for (s, reason) in [
            (
                FakeSettings {
                    rate_factor: 0.99,
                    ..settings.clone()
                },
                "requested 4000000 S/s, but the radio negotiated 3960000",
            ),
            (
                FakeSettings {
                    freq_error_hz: 2.0,
                    ..settings.clone()
                },
                "tuned",
            ),
            (
                FakeSettings {
                    gain_step_db: 10.0,
                    ..settings.clone()
                },
                "tolerance",
            ),
            (
                FakeSettings {
                    bandwidth_hz: Some(1e6),
                    ..settings.clone()
                },
                "narrower",
            ),
        ] {
            let e = open(s).err().unwrap();
            assert!(e.message.contains(reason), "{e}");
        }
        for code in [
            Underflow,
            UnderflowInPacket,
            TimeError,
            SeqError,
            SeqErrorInBurst,
        ] {
            let mut session = open(FakeSettings {
                fail_after: Some((1, code)),
                ..settings.clone()
            })
            .unwrap();
            let err = run_error(session.deliver(&[&[1, 2]]).unwrap_err());
            assert_eq!(
                matches!(err, RunError::DeviceUnderflow { .. }),
                matches!(code, Underflow | UnderflowInPacket)
            );
        }
        let mut session = open(FakeSettings {
            no_burst_ack: true,
            ..settings
        })
        .unwrap();
        session.deliver(&[&[1, 2]]).unwrap();
        assert!(
            session
                .finish(Some(Instant::now()))
                .unwrap_err()
                .message
                .contains("acknowledge")
        );
    }

    #[test]
    fn pps_start_partial_sends_and_high_side_inversion() {
        let mut a = configs("pps").remove(0);
        a.clock_source = "external".into();
        a.time_source = "external".into();
        let mut b = a.clone();
        b.name = "second".into();
        b.serial = "SECOND".into();
        b.args = "SECOND".into();
        b.channels[0].stream_index = 1;
        b.channels[0].inverted = true;
        b.start_delay = Duration::from_millis(1100);
        let logs = Logs::default();
        let saved = logs.clone();
        let mut session = TxSession::open(
            vec![a, b],
            &move |args| {
                let mut settings = FakeSettings::new(
                    "B205mini",
                    if args == "SECOND" {
                        "SECOND"
                    } else {
                        "EXAMPLE0"
                    },
                    1,
                );
                settings.max_per_send = 1;
                settings.master_clock_hz = Some(32e6);
                let (dev, log) = FakeDevice::new(settings, args);
                saved.lock().unwrap().push(log);
                Ok(Box::new(dev))
            },
            "fake".into(),
            2,
        )
        .unwrap();
        session
            .deliver(&[&[1, 2, 3, 4], &[5, -6, 7, i16::MIN]])
            .unwrap();
        let (_, record) = session.finish(None).unwrap();
        let logs = logs.lock().unwrap();
        for (i, d) in record.devices.iter().enumerate() {
            assert_eq!((d.start_full_secs, d.start_frac_secs), (2, 0.0));
            let log = logs[i].lock().unwrap();
            assert!(log.calls.iter().any(|s| s == "time_next_pps 0"));
            assert_eq!(
                log.samples[0],
                if i == 0 {
                    [1, 2, 3, 4]
                } else {
                    [5, 6, 7, i16::MAX]
                }
            );
            assert!(log.sends[0].meta.time.is_some());
            assert_eq!(log.sends[1].meta.time, None);
            assert!(log.sends[2].meta.end_of_burst);
        }
    }
}
