//! Job JSON configuration types and file loader for the independent GNSS scorer.

use super::super::pvt::parse_pvt_bytes;
use super::super::rinex::{Klobuchar, parse_rinex_nav, parse_rinex_obs};
use super::super::truth::parse_truth_json;
use super::score_gnss;
use serde_json::Value;
use std::path::PathBuf;

/// Atmospheric corrections mode applied by GNSS-SDR's PVT solver.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReceiverCorrections {
    /// No atmospheric corrections (`iono_model=OFF`, `trop_model=OFF`).
    Off,
    /// Broadcast Klobuchar ionosphere + RTKLIB Saastamoinen troposphere.
    Broadcast,
}

/// Tracking loop parameters used to predict theoretical DLL thermal code noise.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackingParams {
    /// Single-sided DLL noise bandwidth in Hz.
    pub dll_bw_hz: f64,
    /// Coherent integration interval in seconds.
    pub integration_s: f64,
    /// Total early-to-late correlator spacing in chips (`(0, 2)`).
    pub early_late_chips: f64,
}

/// Parsed scorer job configuration (`job.json`).
#[derive(Clone, Debug, PartialEq)]
pub struct ScoreJob {
    /// Path to RINEX 3.0x observation file.
    pub obs_path: PathBuf,
    /// Path to scenario RINEX 2.11 or 3.0x GPS navigation file.
    pub nav_path: PathBuf,
    /// Whether to quantize navigation parameters to LNAV scale factors before orbit evaluation.
    pub quantize_nav: bool,
    /// Path to GNSS-SDR binary `pvt.dat` dump.
    pub pvt_path: PathBuf,
    /// Optional path to GNSS-SDR captured stdout.
    pub stdout_path: Option<PathBuf>,
    /// Optional path to GNSS-SDR glog file.
    pub log_path: Option<PathBuf>,
    /// Path to `truth.json`.
    pub truth_path: PathBuf,
    /// Stream identifier in `truth.json` (e.g. `"rx.l1"`).
    pub stream: String,
    /// Optional secondary stream identifier in `truth.json`.
    pub other_stream: Option<String>,
    /// Scenario epoch (`truth time 0`, ISO-8601 UTC).
    pub epoch_utc: String,
    /// `t_GPS - t_UTC` leap-second offset in seconds (e.g. `18.0`).
    pub gps_utc_offset_s: f64,
    /// Atmospheric corrections mode configured in GNSS-SDR's PVT.
    pub receiver_corrections: ReceiverCorrections,
    /// Explicit broadcast Klobuchar coefficients (`None` = use `nav` header).
    pub broadcast: Option<Klobuchar>,
    /// Optional receiver noise power spectral density in dBW/Hz.
    pub noise_dbw_hz: Option<f64>,
    /// Post-acquisition / post-first-fix settling time to skip, in seconds.
    pub settle_s: f64,
    /// Start of truth-time scoring window in seconds.
    pub from_s: f64,
    /// End of truth-time scoring window in seconds.
    pub to_s: f64,
    /// Predicted C/N0 lock threshold in dB-Hz.
    pub lock_threshold_db_hz: f64,
    /// Receiver DLL tracking parameters.
    pub tracking: TrackingParams,
}

impl ScoreJob {
    /// Parse a [`ScoreJob`] from a JSON value.
    pub fn from_json(v: &Value) -> Result<Self, String> {
        let req_str = |key: &str| -> Result<String, String> {
            v.get(key)
                .and_then(Value::as_str)
                .map(str::to_string)
                .ok_or_else(|| format!("missing or non-string field '{key}' in job JSON"))
        };
        let opt_str = |key: &str| -> Result<Option<String>, String> {
            match v.get(key) {
                None | Some(Value::Null) => Ok(None),
                Some(Value::String(s)) => Ok(Some(s.clone())),
                Some(other) => Err(format!("field '{key}' must be string or null, got {other}")),
            }
        };
        let req_num = |key: &str| -> Result<f64, String> {
            let x = v
                .get(key)
                .and_then(Value::as_f64)
                .ok_or_else(|| format!("missing or non-numeric field '{key}' in job JSON"))?;
            if !x.is_finite() {
                return Err(format!("non-finite field '{key}' in job JSON"));
            }
            Ok(x)
        };
        let opt_num = |key: &str| -> Result<Option<f64>, String> {
            match v.get(key) {
                None | Some(Value::Null) => Ok(None),
                Some(n) => {
                    let x = n
                        .as_f64()
                        .ok_or_else(|| format!("field '{key}' must be number or null"))?;
                    if !x.is_finite() {
                        return Err(format!("non-finite field '{key}' in job JSON"));
                    }
                    Ok(Some(x))
                }
            }
        };

        let quantize_nav = v
            .get("quantize_nav")
            .and_then(Value::as_bool)
            .ok_or_else(|| "missing or non-boolean 'quantize_nav' in job JSON".to_string())?;
        let receiver_corrections = match req_str("receiver_corrections")?.as_str() {
            "off" => ReceiverCorrections::Off,
            "broadcast" => ReceiverCorrections::Broadcast,
            other => {
                return Err(format!(
                    "receiver_corrections must be 'off' or 'broadcast', got '{other}'"
                ));
            }
        };
        let broadcast = match v.get("broadcast") {
            None | Some(Value::Null) => None,
            Some(b_obj) => {
                let parse_4 = |k: &str| -> Result<[f64; 4], String> {
                    let arr = b_obj
                        .get(k)
                        .and_then(Value::as_array)
                        .ok_or_else(|| format!("broadcast.{k} must be an array of 4 numbers"))?;
                    if arr.len() != 4 {
                        return Err(format!("broadcast.{k} must have 4 elements"));
                    }
                    let mut out = [0.0f64; 4];
                    for (i, item) in arr.iter().enumerate() {
                        let val = item
                            .as_f64()
                            .ok_or_else(|| format!("broadcast.{k}[{i}] must be a number"))?;
                        if !val.is_finite() {
                            return Err(format!("non-finite broadcast.{k}[{i}]"));
                        }
                        out[i] = val;
                    }
                    Ok(out)
                };
                Some(Klobuchar {
                    alpha: parse_4("alpha")?,
                    beta: parse_4("beta")?,
                })
            }
        };
        let trk = v
            .get("tracking")
            .ok_or_else(|| "missing 'tracking' object in job JSON".to_string())?;
        let trk_num = |k: &str| -> Result<f64, String> {
            let x = trk
                .get(k)
                .and_then(Value::as_f64)
                .ok_or_else(|| format!("missing or non-numeric tracking.{k}"))?;
            if !x.is_finite() {
                return Err(format!("non-finite tracking.{k}"));
            }
            Ok(x)
        };
        let tracking = TrackingParams {
            dll_bw_hz: trk_num("dll_bw_hz")?,
            integration_s: trk_num("integration_s")?,
            early_late_chips: trk_num("early_late_chips")?,
        };

        Ok(Self {
            obs_path: PathBuf::from(req_str("obs")?),
            nav_path: PathBuf::from(req_str("nav")?),
            quantize_nav,
            pvt_path: PathBuf::from(req_str("pvt")?),
            stdout_path: opt_str("stdout")?.map(PathBuf::from),
            log_path: opt_str("log")?.map(PathBuf::from),
            truth_path: PathBuf::from(req_str("truth")?),
            stream: req_str("stream")?,
            other_stream: opt_str("other_stream")?,
            epoch_utc: req_str("epoch")?,
            gps_utc_offset_s: req_num("gps_utc_offset_s")?,
            receiver_corrections,
            broadcast,
            noise_dbw_hz: opt_num("noise_dbw_hz")?,
            settle_s: req_num("settle_s")?,
            from_s: req_num("from_s")?,
            to_s: req_num("to_s")?,
            lock_threshold_db_hz: req_num("lock_threshold_db_hz")?,
            tracking,
        })
    }
}

/// In-memory scorer settings (file-independent core of [`ScoreJob`]).
#[derive(Clone, Debug, PartialEq)]
pub struct ScoreConfig {
    /// Whether to quantize navigation parameters to LNAV scale factors.
    pub quantize_nav: bool,
    /// Scenario epoch (`truth time 0`, ISO-8601 UTC).
    pub epoch_utc: String,
    /// `t_GPS - t_UTC` leap-second offset in seconds.
    pub gps_utc_offset_s: f64,
    /// Atmospheric corrections mode configured in GNSS-SDR's PVT.
    pub receiver_corrections: ReceiverCorrections,
    /// Explicit broadcast Klobuchar coefficients (`None` = use `nav` header).
    pub broadcast: Option<Klobuchar>,
    /// Optional receiver noise power spectral density in dBW/Hz.
    pub noise_dbw_hz: Option<f64>,
    /// Post-acquisition / post-first-fix settling time to skip, in seconds.
    pub settle_s: f64,
    /// Start of truth-time scoring window in seconds.
    pub from_s: f64,
    /// End of truth-time scoring window in seconds.
    pub to_s: f64,
    /// Predicted C/N0 lock threshold in dB-Hz.
    pub lock_threshold_db_hz: f64,
    /// Receiver DLL tracking parameters.
    pub tracking: TrackingParams,
}

/// Read all files referenced by `job` and run the independent GNSS scorer, returning the output JSON.
pub fn run_score_job(job: &ScoreJob) -> Result<Value, String> {
    let obs_txt = std::fs::read_to_string(&job.obs_path)
        .map_err(|e| format!("failed to read obs '{}': {e}", job.obs_path.display()))?;
    let nav_txt = std::fs::read_to_string(&job.nav_path)
        .map_err(|e| format!("failed to read nav '{}': {e}", job.nav_path.display()))?;
    let pvt_bytes = std::fs::read(&job.pvt_path)
        .map_err(|e| format!("failed to read pvt '{}': {e}", job.pvt_path.display()))?;
    let stdout_txt = match &job.stdout_path {
        Some(p) => Some(
            std::fs::read_to_string(p)
                .map_err(|e| format!("failed to read stdout '{}': {e}", p.display()))?,
        ),
        None => None,
    };
    let log_txt = match &job.log_path {
        Some(p) => Some(
            std::fs::read_to_string(p)
                .map_err(|e| format!("failed to read log '{}': {e}", p.display()))?,
        ),
        None => None,
    };
    let truth_txt = std::fs::read_to_string(&job.truth_path)
        .map_err(|e| format!("failed to read truth '{}': {e}", job.truth_path.display()))?;
    let truth_val: Value = serde_json::from_str(&truth_txt)
        .map_err(|e| format!("invalid JSON in truth '{}': {e}", job.truth_path.display()))?;

    let obs = parse_rinex_obs(&obs_txt)?;
    let nav = parse_rinex_nav(&nav_txt)?;
    let pvt = parse_pvt_bytes(&pvt_bytes)?;
    let truth = parse_truth_json(&truth_val, &job.stream, job.other_stream.as_deref())?;

    let cfg = ScoreConfig {
        quantize_nav: job.quantize_nav,
        epoch_utc: job.epoch_utc.clone(),
        gps_utc_offset_s: job.gps_utc_offset_s,
        receiver_corrections: job.receiver_corrections,
        broadcast: job.broadcast,
        noise_dbw_hz: job.noise_dbw_hz,
        settle_s: job.settle_s,
        from_s: job.from_s,
        to_s: job.to_s,
        lock_threshold_db_hz: job.lock_threshold_db_hz,
        tracking: job.tracking,
    };
    score_gnss(
        &cfg,
        &obs,
        &nav,
        &pvt,
        stdout_txt.as_deref(),
        log_txt.as_deref(),
        &truth,
    )
}
