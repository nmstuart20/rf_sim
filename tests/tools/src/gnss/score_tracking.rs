//! C/N0 and lock scores from GNSS-SDR's tracking dump, to 20 ms instead of the 1 s of a
//! RINEX file, and also for a receiver that never hears enough satellites for a fix.

use super::dump::{TrackedArc, read_tracking_dump};
use super::model::{mean_and_rms, median};
use super::score::{ScoreJob, run_score_job};
use super::score_metrics::{
    SatPoint, compute_cn0_steps, compute_predicted_loss_times, compute_qualifying_cn0_10s_windows,
    jnum,
};
use super::truth::{TruthData, parse_truth_json};
use serde_json::{Value, json};
use std::collections::BTreeMap;

/// Shorter arcs are bit synchronisation attempts, not tracking.
const MIN_ARC_S: f64 = 1.0;
/// A satellite tracked until this long before a predicted loss counts as held, if the
/// channel had found its data bits.
const HELD_S: f64 = 2.0;
/// An arc that ends this close to the last sample was not lost.
const END_S: f64 = 0.5;
/// A satellite that ever stood this far above the receiver's limit was not caught below it.
const CLEAR_DB: f64 = 1.0;

/// What the tracking scores need besides the arcs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackingScoreConfig {
    /// Noise density at the antenna, dBW/Hz.
    pub noise_dbw_hz: f64,
    /// C/N0 below which the receiver drops a satellite, dB-Hz.
    pub lock_threshold_db_hz: f64,
    /// Time after the start of an arc that is not scored, seconds.
    pub settle_s: f64,
}

/// Scores `arcs` against truth: `cn0_offset_db` and, per satellite, `cn0`, `arcs`,
/// `lock_losses` and `predicted_losses` as [`super::score::score_gnss`] names them.
///
/// C/N0 counts only once the channel has found the data bits. `unsynced_s` is the time that
/// a satellite was tracked without them.
///
/// Sample times are taken as true times: the oscillator's error stays below 1 ms.
pub fn score_tracking(cfg: &TrackingScoreConfig, arcs: &[TrackedArc], truth: &TruthData) -> Value {
    let end_s = truth.receiver.end_s();
    let mut by_prn: BTreeMap<u8, Vec<&TrackedArc>> = BTreeMap::new();
    for a in arcs {
        if a.is_signal() && a.last_s - a.first_s >= MIN_ARC_S {
            by_prn.entry(a.prn as u8).or_default().push(a);
        }
    }
    for list in by_prn.values_mut() {
        list.sort_by(|a, b| a.first_s.total_cmp(&b.first_s));
    }

    let mut rows = Vec::new();
    let mut all = Vec::new();
    for (&prn, sat) in &truth.satellites {
        let list = by_prn.remove(&prn).unwrap_or_default();
        let predicted = compute_predicted_loss_times(
            sat,
            Some(cfg.noise_dbw_hz),
            cfg.lock_threshold_db_hz,
            0.0,
            end_s,
            end_s,
        );
        let spans: Vec<[f64; 2]> = list.iter().map(|a| [a.first_s, a.last_s]).collect();
        let coverage = sat.coverage(&spans, cfg.noise_dbw_hz);
        if list.is_empty() && predicted.is_empty() && coverage.is_none() {
            continue;
        }
        let points: Vec<SatPoint> = list
            .iter()
            .enumerate()
            .flat_map(|(n, a)| {
                let from = a
                    .synced_s
                    .map_or(f64::INFINITY, |s| s.max(a.first_s + cfg.settle_s));
                a.cn0
                    .iter()
                    .filter(move |&&(t, _)| t >= from)
                    .map(move |&(t, cn0)| point(n, t, cn0))
            })
            .collect();
        let windows =
            compute_qualifying_cn0_10s_windows(&points, sat, cfg.noise_dbw_hz, Some(0.02));
        all.extend_from_slice(&windows);
        let steps = compute_cn0_steps(sat, Some(cfg.noise_dbw_hz), 0.0, end_s, &points);
        rows.push((prn, list, predicted, windows, steps, coverage));
    }
    let offset = median(&all);

    // A satellite that truth does not know cannot have been tracked.
    let unknown: Vec<u8> = by_prn.keys().copied().collect();
    let satellites: Vec<Value> = rows
        .into_iter()
        .map(|(prn, list, predicted, windows, steps, coverage)| {
            let losses: Vec<Value> = list
                .iter()
                .filter(|a| a.last_s < end_s - END_S)
                .map(|a| {
                    let nearest = predicted
                        .iter()
                        .copied()
                        .min_by(|x, y| (x - a.last_s).abs().total_cmp(&(y - a.last_s).abs()));
                    // A receiver that caught a satellite below its own limit drops it as soon
                    // as it looks; no loss is predicted for that.
                    let sat = &truth.satellites[&prn];
                    let limit = cfg.lock_threshold_db_hz;
                    let began_above = sat
                        .predicted_cn0_at(a.first_s, cfg.noise_dbw_hz)
                        .is_some_and(|c| c >= limit);
                    let ever_clear = sat
                        .link_track
                        .iter()
                        .filter(|s| s.t_s >= a.first_s && s.t_s <= a.last_s)
                        .any(|s| {
                            s.cn0(cfg.noise_dbw_hz)
                                .is_some_and(|c| c >= limit + CLEAR_DB)
                        });
                    json!({"time_s": a.last_s, "predicted_s": jnum(nearest),
                        "caught_below_limit": !began_above && !ever_clear,
                        "synced": a.synced_s.is_some()})
                })
                .collect();
            let expected: Vec<Value> = predicted
                .iter()
                .map(|&t| {
                    let held = list.iter().find(|a| {
                        a.synced_s.is_some() && a.first_s <= t - HELD_S && a.last_s >= t - HELD_S
                    });
                    let lost = held.map(|a| a.last_s).filter(|&l| l < end_s - END_S);
                    json!({"time_s": t, "held": held.is_some(), "lost_s": jnum(lost)})
                })
                .collect();
            json!({
                "prn": prn,
                "coverage": jnum(coverage),
                "unsynced_s": list
                    .iter()
                    .map(|a| (a.synced_s.unwrap_or(a.last_s) - a.first_s).max(0.0))
                    .sum::<f64>(),
                "cn0": {
                    "max_abs_dev_db": jnum(windows.iter().map(|d| d.abs()).max_by(f64::total_cmp)),
                    "rms_dev_db": jnum(mean_and_rms(&windows).map(|(_, rms)| rms)),
                    "windows": windows.len(),
                    "steps": steps,
                },
                "arcs": list.iter().map(|a| json!([a.first_s, a.last_s])).collect::<Vec<_>>(),
                "lock_losses": losses,
                "predicted_losses": expected,
            })
        })
        .collect();
    let last = arcs.iter().map(|a| a.last_s).max_by(f64::total_cmp);
    json!({
        "cn0_offset_db": jnum(offset),
        "satellites": satellites,
        "unknown_satellites": unknown,
        "tracking_window": {"to_s": jnum(last), "recording_end_s": end_s},
    })
}

fn point(arc: usize, t_s: f64, cn0: f64) -> SatPoint {
    SatPoint {
        scored_ep: 0,
        t_s,
        el_deg: 0.0,
        cn0_db: Some(cn0),
        sigma_m: None,
        res_none_m: 0.0,
        res_truth_m: 0.0,
        res_rx_m: 0.0,
        dop_res_hz: None,
        p_minus_l_m: None,
        iono_truth_s: 0.0,
        carrier_raw_cyc: None,
        l1c_lli: 0,
        raw_arc_id: arc,
        carrier_subarc_id: 0,
    }
}

/// Runs a job. With `tracking_dump` (a directory of `tracking_<n>.dat` files, needing
/// `sample_rate_hz`), the report's C/N0 and lock scores come from there; `obs` may then
/// be null, and the report holds nothing else.
///
/// # Errors
/// A missing or malformed job field or input file.
pub fn run_job(job: &Value) -> Result<Value, String> {
    let Some(dir) = job.get("tracking_dump").and_then(Value::as_str) else {
        return run_score_job(&ScoreJob::from_json(job)?);
    };
    let number = |key: &str| {
        job.get(key)
            .and_then(Value::as_f64)
            .filter(|x| x.is_finite())
            .ok_or_else(|| format!("missing or non-numeric '{key}' in job JSON"))
    };
    let text = |key: &str| {
        job.get(key)
            .and_then(Value::as_str)
            .ok_or_else(|| format!("missing '{key}' in job JSON"))
    };
    let cfg = TrackingScoreConfig {
        noise_dbw_hz: number("noise_dbw_hz")?,
        lock_threshold_db_hz: number("lock_threshold_db_hz")?,
        settle_s: number("settle_s")?,
    };
    let rate = number("sample_rate_hz")?;
    let truth_path = text("truth")?;
    let truth = std::fs::read_to_string(truth_path).map_err(|e| format!("{truth_path}: {e}"))?;
    let truth: Value =
        serde_json::from_str(&truth).map_err(|e| format!("invalid JSON in {truth_path}: {e}"))?;
    let truth = parse_truth_json(&truth, text("stream")?, None)?;

    let mut arcs = Vec::new();
    let mut files: Vec<_> = std::fs::read_dir(dir)
        .and_then(|d| d.map(|f| f.map(|f| f.path())).collect::<Result<_, _>>())
        .map_err(|e| format!("{dir}: {e}"))?;
    files.sort();
    for f in files {
        let name = f.file_name().unwrap_or_default().to_string_lossy();
        if name.starts_with("tracking_") && name.ends_with(".dat") {
            let bytes = std::fs::read(&f).map_err(|e| format!("{}: {e}", f.display()))?;
            arcs.extend(
                read_tracking_dump(&bytes, rate).map_err(|e| format!("{}: {e}", f.display()))?,
            );
        }
    }
    let tracking = score_tracking(&cfg, &arcs, &truth);
    if job.get("obs").is_none_or(Value::is_null) {
        return Ok(tracking);
    }

    let mut report = run_score_job(&ScoreJob::from_json(job)?)?;
    report["cn0_offset_db"] = tracking["cn0_offset_db"].clone();
    report["unknown_satellites"] = tracking["unknown_satellites"].clone();
    report["tracking_window"] = tracking["tracking_window"].clone();
    let list = report["satellites"]
        .as_array_mut()
        .ok_or("the report has no satellites")?;
    for t in tracking["satellites"].as_array().into_iter().flatten() {
        match list.iter_mut().find(|s| s["prn"] == t["prn"]) {
            Some(s) => {
                for key in [
                    "cn0",
                    "coverage",
                    "unsynced_s",
                    "arcs",
                    "lock_losses",
                    "predicted_losses",
                ] {
                    s[key] = t[key].clone();
                }
            }
            None => list.push(t.clone()),
        }
    }
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 100 s: 45 dB-Hz with an 8 dB step at 30 s, back at 50 s, gone from 70 s to 80 s.
    fn truth() -> TruthData {
        let mut link = Vec::new();
        for k in 0..1000i64 {
            let t = k as f64 / 10.0;
            let blocked = (30.0..50.0).contains(&t);
            let level = match t {
                t if (70.0..80.0).contains(&t) => -180.0,
                _ if blocked => -165.0,
                _ => -157.0,
            };
            link.push(json!([k * 100_000_000_000, level, 0.0, 45.0, blocked]));
        }
        let at = |t: i64| json!([t * 1_000_000_000_000, 6.4e6, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let v = json!({"gnss": {
            "receiver_track_columns": ["time_ps", "x_m", "y_m", "z_m", "vx_m_s", "vy_m_s",
                "vz_m_s", "oscillator_error_s"],
            "link_track_columns": ["time_ps", "received_power_dbw", "rx_gain_dbi",
                "elevation_deg", "rx_blocked"],
            "streams": [{"stream": "rx.l1", "receiver_track": [at(0), at(100)],
                "satellites": [{"emitter": "gps-g07", "visible_s": [[0.0, 100.0]],
                    "link_track": link}]}],
        }});
        parse_truth_json(&v, "rx.l1", None).unwrap()
    }

    fn arc(prn: u32, from: f64, to: f64, step_db: f64) -> TrackedArc {
        let count = ((to - from) / 0.02) as usize;
        TrackedArc {
            prn,
            first_s: from,
            last_s: to,
            cn0: (0..count)
                .map(|k| {
                    let t = from + 0.02 * k as f64;
                    let low = (30.0..50.0).contains(&t);
                    // The receiver reads 1 dB low throughout.
                    (t, if low { 44.0 - step_db } else { 44.0 })
                })
                .collect(),
            lock_test: 0.95,
            synced_s: Some(from),
        }
    }

    const CONFIG: TrackingScoreConfig = TrackingScoreConfig {
        noise_dbw_hz: -202.0,
        lock_threshold_db_hz: 33.0,
        settle_s: 5.0,
    };

    #[test]
    fn steps_losses_and_levels_come_back() {
        let mut noise = arc(7, 71.0, 79.0, 0.0);
        noise.lock_test = 0.1;
        let arcs = [arc(7, 1.0, 70.4, 7.5), noise, arc(7, 82.0, 99.9, 0.0)];
        let v = score_tracking(&CONFIG, &arcs, &truth());
        assert!(
            (v["cn0_offset_db"].as_f64().unwrap() + 1.0).abs() < 1e-9,
            "{v}"
        );
        assert_eq!(v["unknown_satellites"], json!([]));
        let s = &v["satellites"][0];
        // The step is half a decibel smaller than predicted, both ways.
        let steps = s["cn0"]["steps"].as_array().unwrap();
        assert_eq!(steps.len(), 2, "{s}");
        for (step, sign) in steps.iter().zip([-1.0, 1.0]) {
            assert!((step["predicted_db"].as_f64().unwrap() - sign * 8.0).abs() < 1e-6);
            assert!((step["measured_db"].as_f64().unwrap() - sign * 7.5).abs() < 1e-6);
        }
        // The level is judged as it is: the common decibel counts in full.
        assert!(
            (s["cn0"]["max_abs_dev_db"].as_f64().unwrap() - 1.0).abs() < 1e-6,
            "{s}"
        );
        assert_eq!(s["lock_losses"][0]["caught_below_limit"], false);
        assert_eq!(s["arcs"], json!([[1.0, 70.4], [82.0, 99.9]]));
        assert_eq!(s["lock_losses"].as_array().unwrap().len(), 1);
        let p = &s["predicted_losses"][0];
        assert!((p["time_s"].as_f64().unwrap() - 70.0).abs() < 0.1, "{p}");
        assert_eq!((&p["held"], &p["lost_s"]), (&json!(true), &json!(70.4)));
    }

    #[test]
    fn levels_count_only_after_bit_synchronisation() {
        // 4 dB too low until the channel finds the bits at 59 s, as in a false lock.
        let mut a = arc(7, 52.0, 70.4, 0.0);
        for c in &mut a.cn0 {
            c.1 -= if c.0 < 58.0 { 4.0 } else { 0.0 };
        }
        let worst = |synced_s| {
            let arcs = [TrackedArc {
                synced_s,
                ..a.clone()
            }];
            let v = score_tracking(&CONFIG, &arcs, &truth());
            let s = v["satellites"][0].clone();
            (
                s["cn0"]["max_abs_dev_db"].as_f64(),
                s["unsynced_s"].as_f64().unwrap(),
            )
        };
        assert!(worst(Some(52.0)).0.unwrap() > 1.1);
        let (level, unsynced) = worst(Some(59.0));
        assert!((level.unwrap() - 1.0).abs() < 1e-6 && (unsynced - 7.0).abs() < 1e-9);
        let (level, unsynced) = worst(None);
        assert!(level.is_none() && (unsynced - 18.4).abs() < 1e-9);
    }

    #[test]
    fn a_satellite_without_data_bits_was_not_held() {
        // The loss is due at 70 s.
        let row = |synced_s| {
            let a = TrackedArc {
                synced_s,
                ..arc(7, 52.0, 70.4, 0.0)
            };
            let s = score_tracking(&CONFIG, &[a], &truth())["satellites"][0].clone();
            (
                s["predicted_losses"][0]["held"].clone(),
                s["lock_losses"][0]["synced"].clone(),
            )
        };
        assert_eq!(row(Some(57.0)), (json!(true), json!(true)));
        assert_eq!(row(None), (json!(false), json!(false)));
    }

    #[test]
    fn a_step_needs_values_from_the_whole_window() {
        // The step at 30 s is compared with the mean from 25.5 s to 29.5 s.
        let step = |from: f64| {
            let v = score_tracking(&CONFIG, &[arc(7, from, 49.0, 8.0)], &truth());
            v["satellites"][0]["cn0"]["steps"][0]["measured_db"].as_f64()
        };
        assert!((step(10.0).unwrap() + 8.0).abs() < 1e-6);
        // Scored from 29 s on only.
        assert_eq!(step(24.0), None);
    }

    #[test]
    fn only_a_satellite_that_was_always_weak_was_caught_below_the_limit() {
        // The satellite stands at 45 dB-Hz, at 37 dB-Hz from 30 s to 50 s.
        let caught = |limit: f64, from: f64, to: f64| {
            let cfg = TrackingScoreConfig {
                lock_threshold_db_hz: limit,
                ..CONFIG
            };
            let v = score_tracking(&cfg, &[arc(7, from, to, 8.0)], &truth());
            v["satellites"][0]["lock_losses"][0]["caught_below_limit"].clone()
        };
        assert_eq!(caught(40.0, 32.0, 40.0), true);
        assert_eq!(caught(36.0, 32.0, 40.0), false);
        // Caught below the limit, but it rose and was lost at full strength.
        assert_eq!(caught(40.0, 48.0, 60.0), false);
    }

    #[test]
    fn a_satellite_that_was_never_lost_or_never_there_shows() {
        let v = score_tracking(
            &CONFIG,
            &[arc(7, 1.0, 99.9, 8.0), arc(9, 5.0, 20.0, 0.0)],
            &truth(),
        );
        assert_eq!(v["unknown_satellites"], json!([9]));
        // Nothing tracked at all still shows, with nothing covered.
        let none = score_tracking(&CONFIG, &[], &truth());
        assert_eq!(none["satellites"][0]["prn"], 7);
        assert_eq!(none["satellites"][0]["coverage"], json!(null));
        assert_eq!(none["tracking_window"]["to_s"], json!(null));
        let p = &v["satellites"][0]["predicted_losses"][0];
        assert_eq!((&p["held"], &p["lost_s"]), (&json!(true), &Value::Null));
    }
}
