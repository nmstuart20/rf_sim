//! Windowed C/N0, code-minus-carrier, lock-loss, position, and clock metric calculators.

#[path = "score_pvt.rs"]
mod score_pvt;

use super::SPEED_OF_LIGHT_MPS;
use super::model::{mean_and_rms, sliding_30s_excess_range};
use super::truth::{HELD_ELEVATION_DEG, SatTruth};
pub(super) use score_pvt::score_pvt_and_clock;
use serde_json::{Map, Value, json};
use std::collections::BTreeSet;

#[derive(Clone, Copy)]
pub(super) struct RawArcSpan {
    pub id: usize,
    pub first_s: f64,
    pub last_s: f64,
    pub last_ep_idx: usize,
}

#[derive(Clone, Copy)]
pub(super) struct SatPoint {
    pub scored_ep: usize,
    pub t_s: f64,
    pub el_deg: f64,
    pub cn0_db: Option<f64>,
    pub sigma_m: Option<f64>,
    pub res_none_m: f64,
    pub res_truth_m: f64,
    pub res_rx_m: f64,
    pub dop_res_hz: Option<f64>,
    pub p_minus_l_m: Option<f64>,
    pub iono_truth_s: f64,
    pub carrier_raw_cyc: Option<f64>,
    pub l1c_lli: u8,
    pub raw_arc_id: usize,
    pub carrier_subarc_id: usize,
}

pub(super) fn jnum(v: Option<f64>) -> Value {
    match v {
        Some(x) if x.is_finite() => json!(x),
        _ => Value::Null,
    }
}

pub(super) fn jvec3(v: Option<[f64; 3]>) -> Value {
    match v {
        Some([a, b, c]) if a.is_finite() && b.is_finite() && c.is_finite() => json!([a, b, c]),
        _ => Value::Null,
    }
}

pub(super) fn compute_cmc_and_iono_change(
    pts: &[SatPoint],
    has_atmosphere: bool,
) -> (Option<f64>, Option<f64>) {
    let mut best_range: Option<(usize, usize, f64)> = None;
    let mut i = 0usize;
    while i < pts.len() {
        if pts[i].p_minus_l_m.is_none() {
            i += 1;
            continue;
        }
        let subarc = pts[i].carrier_subarc_id;
        let mut j = i + 1;
        while j < pts.len() && pts[j].carrier_subarc_id == subarc && pts[j].p_minus_l_m.is_some() {
            j += 1;
        }
        let span = pts[j - 1].t_s - pts[i].t_s;
        let better = match best_range {
            None => true,
            Some((bi, bj, bspan)) => {
                if (span - bspan).abs() > 1.0e-6 {
                    span > bspan
                } else {
                    (j - i) > (bj - bi)
                }
            }
        };
        if better {
            best_range = Some((i, j, span));
        }
        i = j;
    }

    let Some((s_idx, e_idx, span)) = best_range else {
        return (None, None);
    };
    let arc = &pts[s_idx..e_idx];
    if arc.len() < 2 || span <= 60.0 {
        return (None, None);
    }

    let t_first_end = arc[0].t_s + 60.0 - 1.0e-4;
    let t_last_start = arc[arc.len() - 1].t_s - 60.0 + 1.0e-4;

    let mut first_cmc = 0.0f64;
    let mut first_iono = 0.0f64;
    let mut first_n = 0usize;
    let mut last_cmc = 0.0f64;
    let mut last_iono = 0.0f64;
    let mut last_n = 0usize;

    for p in arc {
        let Some(cmc) = p.p_minus_l_m else { continue };
        if p.t_s <= t_first_end {
            first_cmc += cmc;
            first_iono += p.iono_truth_s;
            first_n += 1;
        }
        if p.t_s >= t_last_start {
            last_cmc += cmc;
            last_iono += p.iono_truth_s;
            last_n += 1;
        }
    }
    if first_n == 0 || last_n == 0 {
        return (None, None);
    }

    let cmc_change = (last_cmc / (last_n as f64)) - (first_cmc / (first_n as f64));
    let iono_2x = if has_atmosphere {
        2.0 * SPEED_OF_LIGHT_MPS * ((last_iono / (last_n as f64)) - (first_iono / (first_n as f64)))
    } else {
        0.0
    };
    (Some(cmc_change), Some(iono_2x))
}

pub(super) fn compute_qualifying_cn0_10s_windows(
    pts: &[SatPoint],
    sat_truth: &SatTruth,
    noise_dbw_hz: f64,
    epoch_interval_s: Option<f64>,
) -> Vec<f64> {
    let mut out = Vec::new();
    let dt_ep = epoch_interval_s.unwrap_or(1.0).max(1.0e-3);
    let min_obs = (libm::floor(5.0 / dt_ep) as usize).max(1);

    let mut i = 0usize;
    while i < pts.len() {
        let arc_id = pts[i].raw_arc_id;
        let mut j = i + 1;
        while j < pts.len() && pts[j].raw_arc_id == arc_id {
            j += 1;
        }
        let seg = &pts[i..j];
        let mut w0 = seg[0].t_s;
        let t_end = seg[seg.len() - 1].t_s;
        let mut cursor = 0usize;

        while w0 + 10.0 <= t_end + 0.5 * dt_ep {
            let w1 = w0 + 10.0;
            while cursor < seg.len() && seg[cursor].t_s < w0 - 1.0e-4 {
                cursor += 1;
            }
            let mut end_c = cursor;
            while end_c < seg.len() && seg[end_c].t_s < w1 - 1.0e-4 {
                end_c += 1;
            }
            let slice = &seg[cursor..end_c];

            let mut min_p = f64::INFINITY;
            let mut max_p = f64::NEG_INFINITY;
            let mut ok = true;
            let update_pred =
                |c_opt: Option<f64>, min_p: &mut f64, max_p: &mut f64, ok: &mut bool| match c_opt {
                    Some(c) if c > 33.0 => {
                        *min_p = min_p.min(c);
                        *max_p = max_p.max(c);
                    }
                    _ => *ok = false,
                };

            update_pred(
                sat_truth.predicted_cn0_at(w0, noise_dbw_hz),
                &mut min_p,
                &mut max_p,
                &mut ok,
            );
            update_pred(
                sat_truth.predicted_cn0_at(w1, noise_dbw_hz),
                &mut min_p,
                &mut max_p,
                &mut ok,
            );
            let lt_lo = sat_truth.link_track.partition_point(|s| s.t_s <= w0);
            let lt_hi = sat_truth.link_track.partition_point(|s| s.t_s < w1);
            for s in &sat_truth.link_track[lt_lo..lt_hi] {
                update_pred(s.cn0(noise_dbw_hz), &mut min_p, &mut max_p, &mut ok);
            }

            let mut diff_sum = 0.0f64;
            let mut diff_cnt = 0usize;
            if ok {
                for p in slice {
                    let Some(meas) = p.cn0_db else { continue };
                    let pred_opt = sat_truth.predicted_cn0_at(p.t_s, noise_dbw_hz);
                    update_pred(pred_opt, &mut min_p, &mut max_p, &mut ok);
                    if let Some(pred) = pred_opt {
                        diff_sum += meas - pred;
                        diff_cnt += 1;
                    }
                }
            }

            if ok && diff_cnt >= min_obs && (max_p - min_p) < 1.0 {
                out.push(diff_sum / (diff_cnt as f64));
            }
            w0 += 10.0;
        }
        i = j;
    }
    out
}

pub(super) fn compute_cn0_steps(
    sat_truth: &SatTruth,
    noise_dbw_hz: Option<f64>,
    from_s: f64,
    to_s: f64,
    pts: &[SatPoint],
) -> Vec<Value> {
    let Some(noise_dbw) = noise_dbw_hz else {
        return Vec::new();
    };
    let lt = &sat_truth.link_track;
    if lt.len() < 2 {
        return Vec::new();
    }
    let lt_first = lt[0].t_s;
    let lt_last = lt[lt.len() - 1].t_s;
    let mut out = Vec::new();

    for k in 1..lt.len() {
        if lt[k].rx_blocked == lt[k - 1].rx_blocked {
            continue;
        }
        let t_prev = lt[k - 1].t_s;
        let t_step = lt[k].t_s;
        if t_step < from_s || t_step > to_s {
            continue;
        }
        if t_prev - 5.0 < lt_first - 0.5 || t_step + 5.0 > lt_last + 0.5 {
            continue;
        }

        let left_ok = sat_truth
            .predicted_cn0_at(t_prev - 5.0, noise_dbw)
            .is_some_and(|c| c >= 30.0)
            && {
                let lo = lt.partition_point(|s| s.t_s < t_prev - 5.0);
                lt[lo..=k - 1]
                    .iter()
                    .all(|s| s.cn0(noise_dbw).is_some_and(|c| c >= 30.0))
            };
        let right_ok = sat_truth
            .predicted_cn0_at(t_step + 5.0, noise_dbw)
            .is_some_and(|c| c >= 30.0)
            && {
                let hi = lt.partition_point(|s| s.t_s <= t_step + 5.0);
                lt[k..hi]
                    .iter()
                    .all(|s| s.cn0(noise_dbw).is_some_and(|c| c >= 30.0))
            };
        if !left_ok || !right_ok {
            continue;
        }

        let (Some(pred_before), Some(pred_after)) = (
            sat_truth.mean_predicted_cn0(t_step - 4.5, t_step - 0.5, noise_dbw),
            sat_truth.mean_predicted_cn0(t_step + 1.5, t_step + 5.5, noise_dbw),
        ) else {
            continue;
        };
        let predicted_db = pred_after - pred_before;

        let mean_meas_in = |a: f64, b: f64| -> Option<f64> {
            let lo = pts.partition_point(|p| p.t_s < a - 1.0e-4);
            let hi = pts.partition_point(|p| p.t_s <= b + 1.0e-4);
            let mut s = 0.0f64;
            let mut n = 0usize;
            let (mut first, mut last) = (f64::INFINITY, f64::NEG_INFINITY);
            for p in &pts[lo..hi] {
                if let Some(c) = p.cn0_db {
                    s += c;
                    n += 1;
                    first = first.min(p.t_s);
                    last = last.max(p.t_s);
                }
            }
            // The prediction is a mean over the whole window, so the measurement must be too.
            // Values one second apart span 3 s of its 4 s.
            (last - first >= 2.99).then(|| s / (n as f64))
        };
        let measured_db = match (
            mean_meas_in(t_step - 4.5, t_step - 0.5),
            mean_meas_in(t_step + 1.5, t_step + 5.5),
        ) {
            (Some(mb), Some(ma)) => Some(ma - mb),
            _ => None,
        };

        out.push(json!({
            "time_s": jnum(Some(t_step)),
            "predicted_db": jnum(Some(predicted_db)),
            "measured_db": jnum(measured_db),
        }));
    }
    out
}

pub(super) fn compute_predicted_loss_times(
    sat_truth: &SatTruth,
    noise_dbw_hz: Option<f64>,
    thresh_db_hz: f64,
    from_s: f64,
    to_s: f64,
    truth_end_s: f64,
) -> Vec<f64> {
    let mut events = Vec::new();
    if let Some(noise_dbw) = noise_dbw_hz {
        for pair in sat_truth.link_track.windows(2) {
            let c0 = pair[0].cn0(noise_dbw);
            let c1 = pair[1].cn0(noise_dbw);
            let Some(v0) = c0 else { continue };
            if v0 < thresh_db_hz {
                continue;
            }
            let t_cross = match c1 {
                Some(v1) if v1 < thresh_db_hz => {
                    let denom = v0 - v1;
                    if denom > 1.0e-12 {
                        pair[0].t_s + (pair[1].t_s - pair[0].t_s) * (v0 - thresh_db_hz) / denom
                    } else {
                        pair[1].t_s
                    }
                }
                None => pair[1].t_s,
                _ => continue,
            };
            if t_cross >= from_s && t_cross <= to_s {
                events.push(t_cross);
            }
        }
    }

    for &[_, vis_to] in &sat_truth.visible_s {
        if vis_to < from_s || vis_to > to_s || vis_to >= truth_end_s - 1.0e-6 {
            continue;
        }
        let above_before = match noise_dbw_hz {
            None => true,
            Some(nd) => {
                sat_truth.link_track.is_empty()
                    || sat_truth
                        .predicted_cn0_at((vis_to - 1.0e-3).max(0.0), nd)
                        .is_some_and(|c| c >= thresh_db_hz)
            }
        };
        if above_before && !events.iter().any(|&e| (e - vis_to).abs() <= 0.5) {
            events.push(vis_to);
        }
    }

    events.sort_by(f64::total_cmp);
    events
}

fn jmean_rms(v: Option<(f64, f64)>) -> Value {
    match v {
        Some((m, r)) => json!({ "mean": jnum(Some(m)), "rms": jnum(Some(r)) }),
        None => json!({ "mean": Value::Null, "rms": Value::Null }),
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn build_satellite_json(
    prn: u8,
    pts: &[SatPoint],
    carrier_res: Option<&[(usize, f64)]>,
    slips: usize,
    cn0_win_diffs: Option<&[f64]>,
    coverage: Option<f64>,
    steps: Vec<Value>,
    raw_arcs: &[RawArcSpan],
    pred_times: &[f64],
    epoch_interval_s: Option<f64>,
    has_atmosphere: bool,
    total_win_epochs: usize,
    last_win_ep_idx: usize,
) -> Value {
    let epochs = pts.len();
    let first_s = pts.first().map(|p| p.t_s);
    let last_s = pts.last().map(|p| p.t_s);
    let el_first = pts.first().map(|p| p.el_deg);
    let el_last = pts.last().map(|p| p.el_deg);

    let cn0_vals: Vec<f64> = pts.iter().filter_map(|p| p.cn0_db).collect();
    let cn0_mean = mean_and_rms(&cn0_vals).map(|(m, _)| m);

    let none_vals: Vec<f64> = pts.iter().map(|p| p.res_none_m).collect();
    let truth_vals: Vec<f64> = pts.iter().map(|p| p.res_truth_m).collect();
    let rx_vals: Vec<f64> = pts.iter().map(|p| p.res_rx_m).collect();
    let sig_vals: Vec<f64> = pts.iter().filter_map(|p| p.sigma_m).collect();
    let code_sigma_m = mean_and_rms(&sig_vals).map(|(_, rms)| rms);

    let none_timed: Vec<(f64, f64)> = pts.iter().map(|p| (p.t_s, p.res_none_m)).collect();
    let code_excess_range_m = sliding_30s_excess_range(&none_timed, epoch_interval_s);

    let carrier_sd_cycles = carrier_res.and_then(|cres| {
        let mut distinct_arcs = BTreeSet::new();
        let mut sq = 0.0f64;
        for &(subarc, r) in cres {
            distinct_arcs.insert(subarc);
            sq += r * r;
        }
        let dof = cres.len().saturating_sub(distinct_arcs.len());
        (dof > 0).then(|| (sq / (dof as f64)).sqrt())
    });

    let dop_vals: Vec<f64> = pts.iter().filter_map(|p| p.dop_res_hz).collect();
    let mut doppler = jmean_rms(mean_and_rms(&dop_vals));
    // Close to the horizon the loop noise says more about the level than about the Doppler.
    let high: Vec<f64> = pts
        .iter()
        .filter(|p| p.el_deg >= HELD_ELEVATION_DEG)
        .filter_map(|p| p.dop_res_hz)
        .collect();
    doppler["rms_above_mask"] = jnum(mean_and_rms(&high).map(|(_, rms)| rms));
    let (cmc_change_m, iono_2x_m) = compute_cmc_and_iono_change(pts, has_atmosphere);

    let (cn0_max_abs, cn0_rms) = match cn0_win_diffs {
        Some(diffs) if !diffs.is_empty() => {
            let max_abs = diffs.iter().fold(0.0f64, |acc, &d| acc.max(d.abs()));
            (Some(max_abs), mean_and_rms(diffs).map(|(_, r)| r))
        }
        _ => (None, None),
    };

    let arcs_json: Vec<Value> = raw_arcs
        .iter()
        .map(|a| json!([a.first_s, a.last_s]))
        .collect();

    let mut lock_losses = Vec::new();
    if total_win_epochs > 0 {
        for a in raw_arcs {
            if a.last_ep_idx < last_win_ep_idx {
                let nearest_pred = pred_times
                    .iter()
                    .copied()
                    .min_by(|x, y| (x - a.last_s).abs().total_cmp(&(y - a.last_s).abs()));
                let elevation = pts
                    .iter()
                    .min_by(|x, y| {
                        (x.t_s - a.last_s)
                            .abs()
                            .total_cmp(&(y.t_s - a.last_s).abs())
                    })
                    .map(|p| p.el_deg);
                lock_losses.push(json!({
                    "elevation_deg": jnum(elevation),
                    "time_s": jnum(Some(a.last_s)),
                    "predicted_s": jnum(nearest_pred),
                }));
            }
        }
    }

    let hold_margin = 1.5 * epoch_interval_s.unwrap_or(1.0);
    let mut predicted_losses = Vec::with_capacity(pred_times.len());
    for (p_i, &tp) in pred_times.iter().enumerate() {
        let next_tp = pred_times.get(p_i + 1).copied();
        let matching_arc = raw_arcs
            .iter()
            .find(|a| a.first_s <= tp + 1.0e-4 && a.last_s >= tp - hold_margin);
        let (held, lost_s) = match matching_arc {
            None => (false, None),
            Some(a) => {
                let rode_through_to_next = next_tp.is_some_and(|nt| nt <= a.last_s);
                let lost = if !rode_through_to_next
                    && total_win_epochs > 0
                    && a.last_ep_idx < last_win_ep_idx
                {
                    Some(a.last_s)
                } else {
                    None
                };
                (true, lost)
            }
        };
        predicted_losses.push(json!({
            "time_s": jnum(Some(tp)),
            "held": held,
            "lost_s": jnum(lost_s),
        }));
    }

    let mut sat_map = Map::new();
    sat_map.insert("prn".into(), json!(prn));
    sat_map.insert("epochs".into(), json!(epochs));
    sat_map.insert("coverage".into(), jnum(coverage));
    sat_map.insert("first_s".into(), jnum(first_s));
    sat_map.insert("last_s".into(), jnum(last_s));
    sat_map.insert("cn0_mean".into(), jnum(cn0_mean));
    sat_map.insert("elevation_first_deg".into(), jnum(el_first));
    sat_map.insert("elevation_last_deg".into(), jnum(el_last));
    sat_map.insert(
        "code".into(),
        json!({
            "none": jmean_rms(mean_and_rms(&none_vals)),
            "truth": jmean_rms(mean_and_rms(&truth_vals)),
            "receiver": jmean_rms(mean_and_rms(&rx_vals)),
        }),
    );
    sat_map.insert("code_sigma_m".into(), jnum(code_sigma_m));
    sat_map.insert("code_excess_range_m".into(), jnum(code_excess_range_m));
    sat_map.insert("carrier_sd_cycles".into(), jnum(carrier_sd_cycles));
    sat_map.insert("slips".into(), json!(slips));
    sat_map.insert("doppler".into(), doppler);
    sat_map.insert("code_minus_carrier_change_m".into(), jnum(cmc_change_m));
    sat_map.insert("ionosphere_change_2x_m".into(), jnum(iono_2x_m));
    sat_map.insert(
        "cn0".into(),
        json!({
            "max_abs_dev_db": jnum(cn0_max_abs),
            "rms_dev_db": jnum(cn0_rms),
            "steps": steps,
        }),
    );
    sat_map.insert("arcs".into(), Value::Array(arcs_json));
    sat_map.insert("lock_losses".into(), Value::Array(lock_losses));
    sat_map.insert("predicted_losses".into(), Value::Array(predicted_losses));
    Value::Object(sat_map)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn doppler_noise_counts_only_above_the_mask() {
        let point = |el_deg: f64, doppler: f64| SatPoint {
            scored_ep: 0,
            t_s: 0.0,
            el_deg,
            cn0_db: None,
            sigma_m: None,
            res_none_m: 0.0,
            res_truth_m: 0.0,
            res_rx_m: 0.0,
            dop_res_hz: Some(doppler),
            p_minus_l_m: None,
            iono_truth_s: 0.0,
            carrier_raw_cyc: None,
            l1c_lli: 0,
            raw_arc_id: 0,
            carrier_subarc_id: 0,
        };
        let doppler = |pts: &[SatPoint]| {
            let v = build_satellite_json(
                7,
                pts,
                None,
                0,
                None,
                None,
                Vec::new(),
                &[],
                &[],
                None,
                false,
                0,
                0,
            );
            v["doppler"].clone()
        };
        let d = doppler(&[point(6.0, 2.0), point(5.0, -2.0), point(4.9, 10.0)]);
        assert_eq!(d["rms_above_mask"], 2.0);
        assert_eq!(d["rms"], 6.0);
        assert!(doppler(&[point(2.0, 4.0)])["rms_above_mask"].is_null());
    }
}
