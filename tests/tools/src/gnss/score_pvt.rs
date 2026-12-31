//! PVT position/velocity ENU error and receiver clock offset/drift/jump scoring.

use super::super::model::{median, ols_slope, percentile_95};
use super::super::pvt::PvtRecord;
use super::super::score::ScoreConfig;
use super::super::truth::TruthData;
use super::{jnum, jvec3};
use crate::geodesy::{V3, to_enu, to_geo};
use serde_json::{Value, json};

pub(in super::super) fn score_pvt_and_clock(
    cfg: &ScoreConfig,
    valid_pvt: &[(f64, f64, PvtRecord)],
    paired_drifts: &[(f64, f64)],
    truth: &TruthData,
) -> (Value, Value) {
    let first_fix_t = valid_pvt.first().map(|x| x.1);
    let scored_fixes: Vec<(f64, PvtRecord)> = valid_pvt
        .iter()
        .copied()
        .filter(|&(_, true_s, _)| {
            let settled = cfg.settle_s <= 0.0
                || first_fix_t.is_some_and(|t0| true_s - t0 + 1.0e-4 >= cfg.settle_s);
            settled && true_s >= cfg.from_s && true_s <= cfg.to_s
        })
        .map(|(_, true_s, rec)| (true_s, rec))
        .collect();

    let fixes = scored_fixes.len();
    let position_json = if fixes == 0 {
        json!({
            "fixes": 0,
            "first_fix_s": Value::Null,
            "last_fix_s": Value::Null,
            "mean_enu_m": Value::Null,
            "mean_horizontal_m": Value::Null,
            "mean_vertical_m": Value::Null,
            "rms_enu_m": Value::Null,
            "p95_horizontal_m": Value::Null,
            "p95_vertical_m": Value::Null,
            "mean_velocity_enu": Value::Null,
            "rms_velocity_enu": Value::Null,
            "max_gap_s": Value::Null,
            "mean_distance_to_other_stream_m": Value::Null,
        })
    } else {
        let nf = fixes as f64;
        let mut sum_p = [0.0f64; 3];
        let mut sq_p = [0.0f64; 3];
        let mut sum_v = [0.0f64; 3];
        let mut sq_v = [0.0f64; 3];
        let mut sum_h = 0.0f64;
        let mut horiz_vec = Vec::with_capacity(fixes);
        let mut absu_vec = Vec::with_capacity(fixes);
        let mut sum_other = 0.0f64;

        for &(t_s, rec) in &scored_fixes {
            let (p_tr, v_tr, _, _) = truth.receiver.state_at(t_s);
            let g_tr = to_geo(V3(p_tr));
            let dp = to_enu(g_tr, V3(rec.ecef_pos_m).minus(V3(p_tr)));
            let dv = to_enu(g_tr, V3(rec.ecef_vel_m_s).minus(V3(v_tr)));
            for c in 0..3 {
                sum_p[c] += dp[c];
                sq_p[c] += dp[c] * dp[c];
                sum_v[c] += dv[c];
                sq_v[c] += dv[c] * dv[c];
            }
            let h_err = (dp[0] * dp[0] + dp[1] * dp[1]).sqrt();
            sum_h += h_err;
            horiz_vec.push(h_err);
            absu_vec.push(dp[2].abs());
            if let Some(other_rx) = &truth.other_receiver {
                let (p_oth, _, _, _) = other_rx.state_at(t_s);
                sum_other += V3(rec.ecef_pos_m).minus(V3(p_oth)).norm();
            }
        }

        let max_gap_s = if fixes >= 2 {
            let mut mg = 0.0f64;
            for pair in scored_fixes.windows(2) {
                mg = mg.max(pair[1].0 - pair[0].0);
            }
            Some(mg)
        } else {
            None
        };
        let other_dist = truth.other_receiver.as_ref().map(|_| sum_other / nf);

        json!({
            "fixes": fixes,
            "first_fix_s": jnum(scored_fixes.first().map(|x| x.0)),
            "last_fix_s": jnum(scored_fixes.last().map(|x| x.0)),
            "mean_enu_m": jvec3(Some([sum_p[0] / nf, sum_p[1] / nf, sum_p[2] / nf])),
            "mean_horizontal_m": jnum(Some(sum_h / nf)),
            "mean_vertical_m": jnum(Some(sum_p[2] / nf)),
            "rms_enu_m": jvec3(Some([
                (sq_p[0] / nf).sqrt(),
                (sq_p[1] / nf).sqrt(),
                (sq_p[2] / nf).sqrt(),
            ])),
            "p95_horizontal_m": jnum(percentile_95(&horiz_vec)),
            "p95_vertical_m": jnum(percentile_95(&absu_vec)),
            "mean_velocity_enu": jvec3(Some([sum_v[0] / nf, sum_v[1] / nf, sum_v[2] / nf])),
            "rms_velocity_enu": jvec3(Some([
                (sq_v[0] / nf).sqrt(),
                (sq_v[1] / nf).sqrt(),
                (sq_v[2] / nf).sqrt(),
            ])),
            "max_gap_s": jnum(max_gap_s),
            "mean_distance_to_other_stream_m": jnum(other_dist),
        })
    };

    let offset_first_s = scored_fixes.first().map(|x| x.1.clock_offset_s);
    let offset_last_s = scored_fixes.last().map(|x| x.1.clock_offset_s);

    let offset_error_drift_max_ppm = if scored_fixes.len() >= 2 {
        let mut pvt_diffs = Vec::with_capacity(scored_fixes.len() - 1);
        for pair in scored_fixes.windows(2) {
            if pair[1].0 > pair[0].0 {
                pvt_diffs.push(pair[1].0 - pair[0].0);
            }
        }
        let dt_pvt = median(&pvt_diffs).unwrap_or(0.1).max(1.0e-3);
        let mut w0 = scored_fixes[0].0;
        let t_end = scored_fixes[scored_fixes.len() - 1].0;
        let mut cur = 0usize;
        let mut max_ppm: Option<f64> = None;

        while w0 + 60.0 <= t_end + 0.5 * dt_pvt {
            let w1 = w0 + 60.0;
            while cur < scored_fixes.len() && scored_fixes[cur].0 < w0 - 1.0e-4 {
                cur += 1;
            }
            let mut end_c = cur;
            while end_c < scored_fixes.len() && scored_fixes[end_c].0 < w1 - 1.0e-4 {
                end_c += 1;
            }
            let slice = &scored_fixes[cur..end_c];
            if slice.len() >= 2 {
                let pvt_pts: Vec<(f64, f64)> =
                    slice.iter().map(|&(t, r)| (t, r.clock_offset_s)).collect();
                let tr_pts: Vec<(f64, f64)> = slice
                    .iter()
                    .map(|&(t, _)| (t, truth.receiver.state_at(t).2))
                    .collect();
                if let (Some(sp), Some(st)) = (ols_slope(&pvt_pts), ols_slope(&tr_pts)) {
                    let diff_ppm = ((sp - st) * 1.0e6).abs();
                    max_ppm = Some(max_ppm.map_or(diff_ppm, |m| m.max(diff_ppm)));
                }
            }
            w0 += 60.0;
        }
        max_ppm
    } else {
        None
    };

    let mut jumps = Vec::new();
    if scored_fixes.len() >= 2 {
        let mut rates = Vec::with_capacity(scored_fixes.len() - 1);
        for pair in scored_fixes.windows(2) {
            let dt = pair[1].0 - pair[0].0;
            if dt > 1.0e-9 {
                rates.push((pair[1].1.clock_offset_s - pair[0].1.clock_offset_s) / dt);
            }
        }
        if let Some(med_rate) = median(&rates) {
            for pair in scored_fixes.windows(2) {
                let dt = pair[1].0 - pair[0].0;
                if dt > 1.0e-9 {
                    let dep_s =
                        (pair[1].1.clock_offset_s - pair[0].1.clock_offset_s) - med_rate * dt;
                    if dep_s.abs() > 0.5e-3 {
                        jumps.push(json!({
                            "time_s": jnum(Some(pair[1].0)),
                            "ms": jnum(Some(dep_s * 1.0e3)),
                        }));
                    }
                }
            }
        }
    }

    let settle_ref = first_fix_t
        .or_else(|| paired_drifts.first().map(|x| x.0))
        .unwrap_or(0.0);
    let scored_drifts: Vec<(f64, f64)> = paired_drifts
        .iter()
        .copied()
        .filter(|&(t_s, _)| {
            let settled = cfg.settle_s <= 0.0 || (t_s - settle_ref + 1.0e-4 >= cfg.settle_s);
            settled && t_s >= cfg.from_s && t_s <= cfg.to_s
        })
        .collect();

    let drift_first_ppm = scored_drifts.first().map(|x| x.1);
    let drift_last_ppm = scored_drifts.last().map(|x| x.1);

    // Every single estimate, not only averages: the limits apply to these.
    let drift_error_peak_ppm = scored_drifts
        .iter()
        .map(|&(t, d)| (d - truth.receiver.state_at(t).3).abs())
        .max_by(f64::total_cmp);

    let (drift_error_mean_ppm, drift_error_max_ppm) = if scored_drifts.len() >= 2 {
        let mut dr_diffs = Vec::new();
        for pair in scored_drifts.windows(2) {
            if pair[1].0 > pair[0].0 {
                dr_diffs.push(pair[1].0 - pair[0].0);
            }
        }
        let dt_dr = median(&dr_diffs).unwrap_or(0.5).max(1.0e-3);
        let mut w0 = scored_drifts[0].0;
        let t_end = scored_drifts[scored_drifts.len() - 1].0;
        let mut cur = 0usize;
        let mut win_errs = Vec::new();

        while w0 + 10.0 <= t_end + 0.5 * dt_dr {
            let w1 = w0 + 10.0;
            while cur < scored_drifts.len() && scored_drifts[cur].0 < w0 - 1.0e-4 {
                cur += 1;
            }
            let mut end_c = cur;
            while end_c < scored_drifts.len() && scored_drifts[end_c].0 < w1 - 1.0e-4 {
                end_c += 1;
            }
            let slice = &scored_drifts[cur..end_c];
            if !slice.is_empty() {
                let n = slice.len() as f64;
                let est_mean = slice.iter().map(|&(_, d)| d).sum::<f64>() / n;
                let tr_mean = slice
                    .iter()
                    .map(|&(t, _)| truth.receiver.state_at(t).3)
                    .sum::<f64>()
                    / n;
                win_errs.push(est_mean - tr_mean);
            }
            w0 += 10.0;
        }
        if win_errs.is_empty() {
            (None, None)
        } else {
            let mean_e = win_errs.iter().sum::<f64>() / (win_errs.len() as f64);
            let max_e = win_errs.iter().fold(0.0f64, |acc, &e| acc.max(e.abs()));
            (Some(mean_e), Some(max_e))
        }
    } else {
        (None, None)
    };

    let clock_json = json!({
        "offset_first_s": jnum(offset_first_s),
        "offset_last_s": jnum(offset_last_s),
        "offset_error_drift_max_ppm": jnum(offset_error_drift_max_ppm),
        "drift_error_mean_ppm": jnum(drift_error_mean_ppm),
        "drift_error_max_ppm": jnum(drift_error_max_ppm),
        "drift_error_peak_ppm": jnum(drift_error_peak_ppm),
        "drift_first_ppm": jnum(drift_first_ppm),
        "drift_first_s": jnum(scored_drifts.first().map(|x| x.0)),
        "drift_last_ppm": jnum(drift_last_ppm),
        "drift_last_s": jnum(scored_drifts.last().map(|x| x.0)),
        "jumps": Value::Array(jumps),
    });

    (position_json, clock_json)
}
