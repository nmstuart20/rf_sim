//! Independent GNSS physics scorer comparing RINEX observations, PVT dumps, and receiver logs
//! against simulated or hand-written scenario truth.

#[path = "score_job.rs"]
mod score_job;

use super::model::{
    dll_sigma_m, klobuchar_l1_m, mean_and_rms, median, predict_doppler_hz,
    rtklib_single_variance_m2, saastamoinen_m, solve_4x4, solve_carrier_ls, sv_link_geometry,
};
use super::pvt::{PvtRecord, pair_clock_drifts};
use super::rinex::{RinexNav, RinexObs};
use super::score_metrics::{
    RawArcSpan, SatPoint, build_satellite_json, compute_cn0_steps, compute_predicted_loss_times,
    compute_qualifying_cn0_10s_windows, jnum, jvec3, score_pvt_and_clock,
};
use super::time::{add_gps, gps_diff_s, parse_iso8601_utc, utc_to_gps};
use super::truth::TruthData;
use super::{L1_HZ, SPEED_OF_LIGHT_MPS};
use crate::geodesy::{V3, to_geo};
pub use score_job::{ReceiverCorrections, ScoreConfig, ScoreJob, TrackingParams, run_score_job};
use serde_json::{Map, Value, json};
use std::collections::{BTreeMap, BTreeSet};

/// A satellite missing for longer than this was lost (as in the tracking dump).
const LOST_S: f64 = 0.1;
/// A carrier step beyond this is a slip, cycles.
const SLIP_CYCLES: f64 = 0.4;

#[derive(Clone, Copy)]
struct EvalSat {
    prn: u8,
    c1c: f64,
    l1c: Option<f64>,
    l1c_lli: u8,
    d1c: Option<f64>,
    s1c: Option<f64>,
    sigma_m: Option<f64>,
    el_rad: f64,
    unit_enu: [f64; 3],
    vac_range_m: f64,
    trop_truth_m: f64,
    iono_truth_m: f64,
    trop_rx_m: f64,
    iono_rx_m: f64,
    doppler_pred_hz: f64,
    rtk_var_m2: f64,
    raw_arc_id: usize,
    settled: bool,
}

struct EvalEpoch {
    t_s: f64,
    dt_s: f64,
    /// The oscillator's true error and rate (ppm).
    osc_s: f64,
    osc_ppm: f64,
    sats: Vec<EvalSat>,
}

/// Score parsed RINEX observations, navigation sets, PVT records, logs, and truth in memory.
pub fn score_gnss(
    cfg: &ScoreConfig,
    obs: &RinexObs,
    raw_nav: &RinexNav,
    pvt: &[PvtRecord],
    stdout: Option<&str>,
    log: Option<&str>,
    truth: &TruthData,
) -> Result<Value, String> {
    if cfg.settle_s < 0.0 || cfg.from_s > cfg.to_s {
        return Err("invalid settle_s or from_s > to_s in scorer config".to_string());
    }
    if cfg.tracking.dll_bw_hz <= 0.0
        || cfg.tracking.integration_s <= 0.0
        || cfg.tracking.early_late_chips <= 0.0
        || cfg.tracking.early_late_chips >= 2.0
    {
        return Err("invalid tracking parameters in scorer config".to_string());
    }

    let (epoch_utc_days, epoch_utc_sec) = parse_iso8601_utc(&cfg.epoch_utc)?;
    let (epoch_week, epoch_sow) = utc_to_gps(epoch_utc_days, epoch_utc_sec, cfg.gps_utc_offset_s);
    let nav = if cfg.quantize_nav {
        raw_nav.quantized()
    } else {
        raw_nav.clone()
    };
    let klob = cfg.broadcast.or(nav.klobuchar);
    let use_bcast_corr = cfg.receiver_corrections == ReceiverCorrections::Broadcast;
    let lambda = SPEED_OF_LIGHT_MPS / L1_HZ;

    // Pre-sort valid PVT records by receiver tag truth time for O(log N) initial clock lookup.
    let mut valid_pvt: Vec<(f64, f64, PvtRecord)> = pvt
        .iter()
        .copied()
        .filter(|r| r.is_valid_fix())
        .map(|r| {
            let rx_tag_s = gps_diff_s(r.week as i32, r.rx_time_s, epoch_week, epoch_sow);
            let true_s = rx_tag_s - r.clock_offset_s;
            (rx_tag_s, true_s, r)
        })
        .collect();
    valid_pvt.sort_by(|a, b| a.1.total_cmp(&b.1));

    // Nominal observation epoch interval from consecutive epoch tags.
    let mut tag_diffs = Vec::new();
    for pair in obs.epochs.windows(2) {
        let d = gps_diff_s(pair[1].week, pair[1].sow, pair[0].week, pair[0].sow);
        if d > 0.0 {
            tag_diffs.push(d);
        }
    }
    let epoch_interval_s = median(&tag_diffs);
    // GNSS-SDR leaves out one epoch of 20 ms for all satellites when one of them sinks below
    // its elevation mask, and keeps tracking them. The slip check covers such a hole; only a
    // longer one ends an arc.
    let gap_limit_s = epoch_interval_s.map(|dt| (1.5 * dt).max(LOST_S) + 1.0e-4);

    // Track per-PRN continuous raw arcs across all epochs before filtering to [from_s, to_s].
    let mut prn_last_tag: [Option<f64>; 33] = [None; 33];
    let mut prn_arc_start_tag: [f64; 33] = [0.0; 33];
    let mut prn_arc_id: [usize; 33] = [0; 33];
    let mut next_raw_arc_id = 0usize;

    let mut window_epochs: Vec<EvalEpoch> = Vec::new();
    let mut raw_arcs_in_win: BTreeMap<u8, Vec<RawArcSpan>> = BTreeMap::new();

    for ep in &obs.epochs {
        let t_tag_s = gps_diff_s(ep.week, ep.sow, epoch_week, epoch_sow);
        let mut usable_sats: Vec<(usize, usize, bool)> = Vec::with_capacity(ep.sats.len());
        let mut settled_usable = 0usize;
        for (s_i, s) in ep.sats.iter().enumerate() {
            if s.c1c.is_none() || nav.select(s.prn, ep.week, ep.sow).is_none() {
                continue;
            }
            let p_idx = usize::from(s.prn);
            let is_new_arc = match (prn_last_tag[p_idx], gap_limit_s) {
                (None, _) => true,
                (Some(prev_t), Some(lim)) => t_tag_s - prev_t > lim || t_tag_s < prev_t,
                (Some(prev_t), None) => t_tag_s < prev_t,
            };
            if is_new_arc {
                prn_arc_id[p_idx] = next_raw_arc_id;
                next_raw_arc_id += 1;
                prn_arc_start_tag[p_idx] = t_tag_s;
            }
            prn_last_tag[p_idx] = Some(t_tag_s);
            let settled = cfg.settle_s <= 0.0
                || (t_tag_s - prn_arc_start_tag[p_idx] + 1.0e-4 >= cfg.settle_s);
            if settled {
                settled_usable += 1;
            }
            usable_sats.push((s_i, prn_arc_id[p_idx], settled));
        }
        if usable_sats.len() < 4 {
            continue;
        }
        let dt_use_settled_only = settled_usable >= 4;

        let mut dt = if let Some(c) = ep.clock_offset_s {
            c
        } else if !valid_pvt.is_empty() {
            let idx = valid_pvt
                .partition_point(|&(rx_s, _, _)| rx_s <= t_tag_s)
                .min(valid_pvt.len() - 1);
            let best = if idx > 0
                && (valid_pvt[idx - 1].0 - t_tag_s).abs() < (valid_pvt[idx].0 - t_tag_s).abs()
            {
                idx - 1
            } else {
                idx
            };
            valid_pvt[best].2.clock_offset_s
        } else {
            0.0
        };

        for _ in 0..8 {
            let t_try = t_tag_s - dt;
            let (rx_pos, _, _, _) = truth.receiver.state_at(t_try);
            let rx_geo = to_geo(V3(rx_pos));
            let (gw, gs) = add_gps(epoch_week, epoch_sow, t_try);
            let mut sum_w = 0.0f64;
            let mut sum_w_dt = 0.0f64;
            for &(s_i, _, settled) in &usable_sats {
                if dt_use_settled_only && !settled {
                    continue;
                }
                let s = &ep.sats[s_i];
                let Some(p_m) = s.c1c else { continue };
                let Some(eph) = nav.select(s.prn, gw, gs) else {
                    continue;
                };
                let geom = sv_link_geometry(eph, rx_pos, rx_geo, gw, gs);
                let (trop_m, iono_m) = truth.atmo_delays_m(s.prn, t_try);
                let pred_m = geom.vac_range_m + trop_m + iono_m;
                let w = match s.s1c {
                    Some(cn0) => {
                        let sig = dll_sigma_m(
                            cn0,
                            cfg.tracking.dll_bw_hz,
                            cfg.tracking.early_late_chips,
                            cfg.tracking.integration_s,
                        );
                        if sig > 0.0 { 1.0 / (sig * sig) } else { 1.0 }
                    }
                    None => 1.0,
                };
                sum_w += w;
                sum_w_dt += w * ((p_m - pred_m) / SPEED_OF_LIGHT_MPS);
            }
            if sum_w <= 0.0 {
                break;
            }
            let next_dt = sum_w_dt / sum_w;
            let done = (next_dt - dt).abs() < 1.0e-13;
            dt = next_dt;
            if done {
                break;
            }
        }

        let t_s = t_tag_s - dt;
        let (rx_pos, _, osc_s, osc_ppm) = truth.receiver.state_at(t_s);
        let rx_geo = to_geo(V3(rx_pos));
        let (lat_rad, lon_rad) = (rx_geo.lat_deg.to_radians(), rx_geo.lon_deg.to_radians());
        let (gw, gs) = add_gps(epoch_week, epoch_sow, t_s);

        let in_win = t_s >= cfg.from_s - 1.0e-3 && t_s <= cfg.to_s + 1.0e-3;
        if !in_win {
            continue;
        }
        let win_ep_idx = window_epochs.len();
        let mut eval_sats = Vec::with_capacity(usable_sats.len());

        for &(s_i, raw_arc_id, settled) in &usable_sats {
            let s = &ep.sats[s_i];
            let Some(c1c) = s.c1c else { continue };
            let Some(eph) = nav.select(s.prn, gw, gs) else {
                continue;
            };

            let arcs_vec = raw_arcs_in_win.entry(s.prn).or_default();
            if let Some(last_arc) = arcs_vec.last_mut()
                && last_arc.id == raw_arc_id
            {
                last_arc.last_s = t_s;
                last_arc.last_ep_idx = win_ep_idx;
            } else {
                arcs_vec.push(RawArcSpan {
                    id: raw_arc_id,
                    first_s: t_s,
                    last_s: t_s,
                    last_ep_idx: win_ep_idx,
                });
            }

            let geom = sv_link_geometry(eph, rx_pos, rx_geo, gw, gs);
            let (trop_truth_m, iono_truth_m) = truth.atmo_delays_m(s.prn, t_s);
            let trop_rx_m = saastamoinen_m(lat_rad, rx_geo.h_m, geom.el_rad);
            let iono_rx_m = klobuchar_l1_m(
                lat_rad,
                lon_rad,
                geom.el_rad,
                geom.az_rad,
                gs,
                klob.as_ref(),
            );
            let doppler_pred_hz = predict_doppler_hz(eph, truth, s.prn, epoch_week, epoch_sow, t_s);
            let sigma_m = s.s1c.map(|cn0| {
                dll_sigma_m(
                    cn0,
                    cfg.tracking.dll_bw_hz,
                    cfg.tracking.early_late_chips,
                    cfg.tracking.integration_s,
                )
            });
            let rtk_var_m2 = rtklib_single_variance_m2(eph, geom.el_rad, use_bcast_corr, iono_rx_m);

            eval_sats.push(EvalSat {
                prn: s.prn,
                c1c,
                l1c: s.l1c,
                l1c_lli: s.l1c_lli,
                d1c: s.d1c,
                s1c: s.s1c,
                sigma_m,
                el_rad: geom.el_rad,
                unit_enu: geom.unit_enu,
                vac_range_m: geom.vac_range_m,
                trop_truth_m,
                iono_truth_m,
                trop_rx_m,
                iono_rx_m,
                doppler_pred_hz,
                rtk_var_m2,
                raw_arc_id,
                settled,
            });
        }

        window_epochs.push(EvalEpoch {
            t_s,
            dt_s: dt,
            osc_s,
            osc_ppm,
            sats: eval_sats,
        });
    }

    let total_win_epochs = window_epochs.len();
    let last_win_ep_idx = total_win_epochs.saturating_sub(1);

    let mut per_sat_points: BTreeMap<u8, Vec<SatPoint>> = BTreeMap::new();
    let mut scored_epoch_times: Vec<f64> = Vec::new();
    let mut bias_pred_shifts: Vec<[f64; 3]> = Vec::new();
    // What the common terms, which every residual loses, should have been: the Doppler shift
    // and the carrier phase of the true oscillator error.
    let mut common_doppler: Vec<f64> = Vec::new();
    let mut code_minus_true_clock: Vec<f64> = Vec::new();

    for ep in &window_epochs {
        let settled_sats: Vec<&EvalSat> = ep.sats.iter().filter(|s| s.settled).collect();
        if settled_sats.len() < 2 {
            continue;
        }
        let scored_ep = scored_epoch_times.len();
        scored_epoch_times.push(ep.t_s);
        let c_dt = SPEED_OF_LIGHT_MPS * ep.dt_s;

        // Weighted common removal for the three code residual models.
        let mut sum_w = 0.0f64;
        let mut sum_none = 0.0f64;
        let mut sum_truth = 0.0f64;
        let mut sum_rx = 0.0f64;
        let mut raw_dops = Vec::with_capacity(settled_sats.len());

        for s in &settled_sats {
            let w = match s.sigma_m {
                Some(sig) if sig > 0.0 => 1.0 / (sig * sig),
                _ => 1.0,
            };
            let r_none = s.c1c - s.vac_range_m - c_dt;
            let r_truth = r_none - (s.trop_truth_m + s.iono_truth_m);
            let r_rx = r_none - (s.trop_rx_m + s.iono_rx_m);
            sum_w += w;
            sum_none += w * r_none;
            sum_truth += w * r_truth;
            sum_rx += w * r_rx;
            if let Some(d1c) = s.d1c {
                raw_dops.push(d1c - s.doppler_pred_hz);
            }
        }
        let mean_none = sum_none / sum_w;
        let mean_truth = sum_truth / sum_w;
        let mean_rx = sum_rx / sum_w;
        let med_dop = median(&raw_dops);
        if let Some(d) = med_dop {
            common_doppler.push(d + ep.osc_ppm * 1.0e-6 * L1_HZ);
        }
        code_minus_true_clock.push((ep.dt_s - ep.osc_s) * L1_HZ);

        // Linearised WLS position bias prediction on satellites with elevation > 5 deg.
        let el_min_rad = 5.0_f64.to_radians();
        let mut htw_h = [[0.0f64; 4]; 4];
        let mut htw_v = [0.0f64; 4];
        let mut n_el5 = 0usize;
        for s in &settled_sats {
            if s.el_rad > el_min_rad {
                n_el5 += 1;
                let w = 1.0 / s.rtk_var_m2;
                let corr_m = if use_bcast_corr {
                    s.trop_rx_m + s.iono_rx_m
                } else {
                    0.0
                };
                let dp = (s.trop_truth_m + s.iono_truth_m) - corr_m;
                let row = [-s.unit_enu[0], -s.unit_enu[1], -s.unit_enu[2], 1.0];
                for r in 0..4 {
                    htw_v[r] += w * row[r] * dp;
                    for c in 0..4 {
                        htw_h[r][c] += w * row[r] * row[c];
                    }
                }
            }
        }
        if n_el5 >= 4
            && let Some(sol) = solve_4x4(htw_h, htw_v)
        {
            bias_pred_shifts.push([sol[0], sol[1], sol[2]]);
        }

        for s in &settled_sats {
            let r_none = (s.c1c - s.vac_range_m - c_dt) - mean_none;
            let r_truth =
                (s.c1c - s.vac_range_m - c_dt - s.trop_truth_m - s.iono_truth_m) - mean_truth;
            let r_rx = (s.c1c - s.vac_range_m - c_dt - s.trop_rx_m - s.iono_rx_m) - mean_rx;
            let dop_res_hz = match (s.d1c, med_dop) {
                (Some(d1c), Some(md)) => Some((d1c - s.doppler_pred_hz) - md),
                _ => None,
            };
            let p_minus_l_m = s.l1c.map(|l| s.c1c - lambda * l);
            let carrier_raw_cyc = s.l1c.map(|l| {
                let pred_m = s.vac_range_m + c_dt + s.trop_truth_m - s.iono_truth_m;
                l - pred_m / lambda
            });
            per_sat_points.entry(s.prn).or_default().push(SatPoint {
                scored_ep,
                t_s: ep.t_s,
                el_deg: s.el_rad.to_degrees(),
                cn0_db: s.s1c,
                sigma_m: s.sigma_m,
                res_none_m: r_none,
                res_truth_m: r_truth,
                res_rx_m: r_rx,
                dop_res_hz,
                p_minus_l_m,
                iono_truth_s: s.iono_truth_m / SPEED_OF_LIGHT_MPS,
                carrier_raw_cyc,
                l1c_lli: s.l1c_lli,
                raw_arc_id: s.raw_arc_id,
                carrier_subarc_id: 0,
            });
        }
    }

    // Cycle-slip detection across consecutive observations within the same raw arc,
    // and carrier constant-bias sub-arc assignment.
    let n_scored = scored_epoch_times.len();
    let mut ep_dr_by_ep: Vec<Vec<f64>> = vec![Vec::new(); n_scored];
    for pts in per_sat_points.values() {
        for pair in pts.windows(2) {
            if pair[0].raw_arc_id == pair[1].raw_arc_id
                && pair[0].scored_ep + 1 == pair[1].scored_ep
                && let (Some(r0), Some(r1)) = (pair[0].carrier_raw_cyc, pair[1].carrier_raw_cyc)
            {
                ep_dr_by_ep[pair[1].scored_ep].push(r1 - r0);
            }
        }
    }
    let ep_med_dr: Vec<Option<f64>> = ep_dr_by_ep.iter().map(|v| median(v)).collect();

    // The common step from one epoch to the next is the oscillator's, whose error the code
    // clock removed only to its own noise. A step of whole cycles on all satellites at once
    // would otherwise go unseen.
    let common_steps: Vec<f64> = (1..n_scored)
        .filter_map(|e| {
            Some(ep_med_dr[e]? + code_minus_true_clock[e] - code_minus_true_clock[e - 1])
        })
        .map(f64::abs)
        .collect();
    let common_slips = common_steps.iter().filter(|s| **s > SLIP_CYCLES).count();

    let mut sat_slips: BTreeMap<u8, usize> = BTreeMap::new();
    let mut total_carrier_arcs = 0usize;
    let mut ls_obs: Vec<(usize, usize, f64)> = Vec::new();
    let mut ls_sat_tag: Vec<(u8, usize)> = Vec::new();

    for (&prn, pts) in &mut per_sat_points {
        let mut slips = 0usize;
        let mut cur_subarc = 0usize;
        let mut have_prev_carrier = false;
        let mut prev_raw_arc = usize::MAX;
        let mut prev_ep = usize::MAX;
        let mut prev_r = 0.0f64;

        for (p_idx, pt) in pts.iter_mut().enumerate() {
            let Some(r_cur) = pt.carrier_raw_cyc else {
                continue;
            };
            if !have_prev_carrier || pt.raw_arc_id != prev_raw_arc {
                cur_subarc = total_carrier_arcs;
                total_carrier_arcs += 1;
                have_prev_carrier = true;
            } else {
                let lli_slip = (pt.l1c_lli & 1) != 0;
                // Over a hole of this satellite alone, the others give the common change.
                let common: Option<f64> =
                    ep_med_dr[prev_ep + 1..=pt.scored_ep].iter().copied().sum();
                let jump_slip = common.is_some_and(|c| ((r_cur - prev_r) - c).abs() > SLIP_CYCLES);
                if lli_slip || jump_slip {
                    slips += 1;
                    cur_subarc = total_carrier_arcs;
                    total_carrier_arcs += 1;
                }
            }
            pt.carrier_subarc_id = cur_subarc;
            prev_raw_arc = pt.raw_arc_id;
            prev_ep = pt.scored_ep;
            prev_r = r_cur;
            ls_obs.push((pt.scored_ep, cur_subarc, r_cur));
            ls_sat_tag.push((prn, p_idx));
        }
        sat_slips.insert(prn, slips);
    }

    let carrier_post_res = solve_carrier_ls(&ls_obs, n_scored, total_carrier_arcs);
    let mut sat_carrier_res: BTreeMap<u8, Vec<(usize, f64)>> = BTreeMap::new();
    for ((&(prn, p_idx), &res), &(_, subarc, _)) in
        ls_sat_tag.iter().zip(&carrier_post_res).zip(&ls_obs)
    {
        let _ = p_idx;
        sat_carrier_res.entry(prn).or_default().push((subarc, res));
    }

    // Collect predicted lock losses and C/N0 steps for every PRN of interest.
    let truth_end_s = truth.receiver.end_s();
    let mut all_prns: BTreeSet<u8> = raw_arcs_in_win.keys().copied().collect();
    let mut pred_loss_times_by_prn: BTreeMap<u8, Vec<f64>> = BTreeMap::new();
    let mut steps_by_prn: BTreeMap<u8, Vec<Value>> = BTreeMap::new();

    for (&prn, sat_truth) in &truth.satellites {
        let preds = compute_predicted_loss_times(
            sat_truth,
            cfg.noise_dbw_hz,
            cfg.lock_threshold_db_hz,
            cfg.from_s,
            cfg.to_s,
            truth_end_s,
        );
        let steps = compute_cn0_steps(
            sat_truth,
            cfg.noise_dbw_hz,
            cfg.from_s,
            cfg.to_s,
            per_sat_points.get(&prn).map(Vec::as_slice).unwrap_or(&[]),
        );
        if !preds.is_empty() || !steps.is_empty() {
            all_prns.insert(prn);
        }
        if !preds.is_empty() {
            pred_loss_times_by_prn.insert(prn, preds);
        }
        if !steps.is_empty() {
            steps_by_prn.insert(prn, steps);
        }
    }

    // Qualifying 10 s C/N0 windows across all satellites.
    let mut sat_cn0_win_diffs: BTreeMap<u8, Vec<f64>> = BTreeMap::new();
    let mut all_cn0_win_diffs: Vec<f64> = Vec::new();
    if let Some(noise_dbw) = cfg.noise_dbw_hz {
        for (&prn, pts) in &per_sat_points {
            let Some(sat_truth) = truth.satellites.get(&prn) else {
                continue;
            };
            if sat_truth.link_track.is_empty() {
                continue;
            }
            let wins =
                compute_qualifying_cn0_10s_windows(pts, sat_truth, noise_dbw, epoch_interval_s);
            all_cn0_win_diffs.extend_from_slice(&wins);
            if !wins.is_empty() {
                sat_cn0_win_diffs.insert(prn, wins);
            }
        }
    }
    let cn0_offset_db = median(&all_cn0_win_diffs);

    // How much of the time in which it had to be tracked each satellite was tracked.
    let coverage = |prn: u8| {
        let arcs: Vec<[f64; 2]> = raw_arcs_in_win
            .get(&prn)
            .into_iter()
            .flatten()
            .map(|a| [a.first_s, a.last_s])
            .collect();
        truth
            .satellites
            .get(&prn)?
            .coverage(&arcs, cfg.noise_dbw_hz?)
    };
    all_prns.extend(truth.satellites.keys().filter(|p| coverage(**p).is_some()));

    // Assemble per-PRN output objects.
    let mut sat_json_list = Vec::with_capacity(all_prns.len());
    for prn in all_prns {
        sat_json_list.push(build_satellite_json(
            prn,
            per_sat_points.get(&prn).map(Vec::as_slice).unwrap_or(&[]),
            sat_carrier_res.get(&prn).map(Vec::as_slice),
            sat_slips.get(&prn).copied().unwrap_or(0),
            sat_cn0_win_diffs.get(&prn).map(Vec::as_slice),
            coverage(prn),
            steps_by_prn.remove(&prn).unwrap_or_default(),
            raw_arcs_in_win.get(&prn).map(Vec::as_slice).unwrap_or(&[]),
            pred_loss_times_by_prn
                .get(&prn)
                .map(Vec::as_slice)
                .unwrap_or(&[]),
            epoch_interval_s,
            truth.has_atmosphere,
            total_win_epochs,
            last_win_ep_idx,
        ));
    }

    // Positionbias prediction mean over epochs.
    let bias_pred_enu = if bias_pred_shifts.is_empty() {
        None
    } else {
        let n = bias_pred_shifts.len() as f64;
        let mut s = [0.0f64; 3];
        for v in &bias_pred_shifts {
            s[0] += v[0];
            s[1] += v[1];
            s[2] += v[2];
        }
        Some([s[0] / n, s[1] / n, s[2] / n])
    };

    // Position & Clock scoring from PVT + paired stdout/log drifts.
    let paired_drifts = pair_clock_drifts(stdout, log, epoch_utc_days, epoch_utc_sec)?;
    let (position_json, clock_json) = score_pvt_and_clock(cfg, &valid_pvt, &paired_drifts, truth);

    let window_json = json!({
        "from_s": jnum(scored_epoch_times.first().copied()),
        "to_s": jnum(scored_epoch_times.last().copied()),
        "epochs": n_scored,
        "epoch_interval_s": jnum(epoch_interval_s),
        "recording_end_s": jnum(Some(truth_end_s)),
    });
    let (common_mean, _) = mean_and_rms(&common_doppler).unzip();
    let common_json = json!({
        "doppler_error_hz": jnum(common_mean),
        "carrier_step_max_cycles": jnum(common_steps.iter().copied().max_by(f64::total_cmp)),
        "slips": (!common_steps.is_empty()).then_some(common_slips),
    });

    let mut out = Map::new();
    out.insert("window".into(), window_json);
    out.insert("common".into(), common_json);
    out.insert("satellites".into(), Value::Array(sat_json_list));
    out.insert("cn0_offset_db".into(), jnum(cn0_offset_db));
    out.insert("position".into(), position_json);
    out.insert(
        "position_bias_prediction".into(),
        json!({ "enu_m": jvec3(bias_pred_enu) }),
    );
    out.insert("clock".into(), clock_json);
    Ok(Value::Object(out))
}
