//! Atmospheric delay models, link geometry, DLL noise, and statistical solvers for GNSS scoring.

use super::nav::rotate_ecef_sagnac;
use super::rinex::{Klobuchar, NavRecord};
use super::time::add_gps;
use super::truth::TruthData;
use super::{CA_CHIP_RATE_HZ, L1_HZ, SPEED_OF_LIGHT_MPS};
use crate::geodesy::{Geo, V3, to_enu};

/// RTKLIB Saastamoinen tropospheric slant delay in metres.
pub fn saastamoinen_m(lat_rad: f64, h_m: f64, el_rad: f64) -> f64 {
    if el_rad <= 1.0e-4 {
        return 0.0;
    }
    let hgt = h_m.max(0.0);
    let base = (1.0 - 2.2557e-5 * hgt).max(0.0);
    let p = 1013.25 * libm::pow(base, 5.2568);
    let t = 15.0 - 6.5e-3 * hgt + 273.16;
    let e = 6.108 * 0.7 * libm::exp((17.15 * t - 4684.0) / (t - 38.45));
    let z = core::f64::consts::FRAC_PI_2 - el_rad;
    let cos_z = libm::cos(z);
    let trph = 0.002_276_8 * p
        / (1.0 - 0.00266 * libm::cos(2.0 * lat_rad) - 0.00028 * hgt / 1.0e3)
        / cos_z;
    let trpw = 0.002_277 * (1255.0 / t + 0.05) * e / cos_z;
    trph + trpw
}

/// IS-GPS-200N §20.3.3.5.2.5 broadcast Klobuchar L1 ionospheric group delay in metres.
pub fn klobuchar_l1_m(
    lat_rad: f64,
    lon_rad: f64,
    el_rad: f64,
    az_rad: f64,
    gps_sow: f64,
    klob: Option<&Klobuchar>,
) -> f64 {
    let Some(k) = klob else {
        return 0.0;
    };
    if el_rad <= 0.0 {
        return 0.0;
    }
    let pi = core::f64::consts::PI;
    let phi_u = lat_rad / pi;
    let lam_u = lon_rad / pi;
    let el_sc = el_rad / pi;
    let psi = 0.0137 / (el_sc + 0.11) - 0.022;
    let phi_i = (phi_u + psi * libm::cos(az_rad)).clamp(-0.416, 0.416);
    let lam_i = lam_u + (psi * libm::sin(az_rad)) / libm::cos(phi_i * pi);
    let phi_m = phi_i + 0.064 * libm::cos((lam_i - 1.617) * pi);
    let raw_t = 43_200.0 * lam_i + gps_sow;
    let t_local = raw_t - 86_400.0 * libm::floor(raw_t / 86_400.0);
    let de = 0.53 - el_sc;
    let obliq = 1.0 + 16.0 * de * de * de;
    let amp =
        (k.alpha[0] + phi_m * (k.alpha[1] + phi_m * (k.alpha[2] + phi_m * k.alpha[3]))).max(0.0);
    let per =
        (k.beta[0] + phi_m * (k.beta[1] + phi_m * (k.beta[2] + phi_m * k.beta[3]))).max(72_000.0);
    let x = 2.0 * pi * (t_local - 50_400.0) / per;
    let delay_s = if x.abs() < 1.57 {
        let x2 = x * x;
        obliq * (5.0e-9 + amp * (1.0 - 0.5 * x2 + (x2 * x2) / 24.0))
    } else {
        obliq * 5.0e-9
    };
    SPEED_OF_LIGHT_MPS * delay_s
}

/// Predicted DLL thermal code noise standard deviation `sigma` in metres from C/N0 (dB-Hz).
pub fn dll_sigma_m(
    cn0_db_hz: f64,
    dll_bw_hz: f64,
    early_late_chips: f64,
    integration_s: f64,
) -> f64 {
    let cn0 = libm::pow(10.0, cn0_db_hz / 10.0).max(1.0e-12);
    let chip = SPEED_OF_LIGHT_MPS / CA_CHIP_RATE_HZ;
    let term = (dll_bw_hz * early_late_chips / (2.0 * cn0))
        * (1.0 + 2.0 / ((2.0 - early_late_chips) * integration_s * cn0));
    chip * term.max(0.0).sqrt()
}

/// Evaluated satellite-to-receiver vacuum range and local ENU line-of-sight geometry.
#[derive(Clone, Copy, Debug)]
pub struct LinkGeom {
    /// Vacuum pseudorange `rho - c * (dt_sv - T_GD)` in metres.
    pub vac_range_m: f64,
    /// Unit line-of-sight vector `[east, north, up]` from receiver to satellite.
    pub unit_enu: [f64; 3],
    /// Satellite elevation angle above the local horizon in radians.
    pub el_rad: f64,
    /// Satellite azimuth angle clockwise from North in radians.
    pub az_rad: f64,
}

/// Solve light-time iteration with Earth-rotation (Sagnac) correction at true receive GPS time
/// `(rx_week, rx_sow)` and receiver ECEF phase-centre `rx_ecef_m`.
pub fn sv_link_geometry(
    eph: &NavRecord,
    rx_ecef_m: [f64; 3],
    rx_geo: Geo,
    rx_week: i32,
    rx_sow: f64,
) -> LinkGeom {
    let mut tau = 0.075f64;
    let mut sat_rot = [0.0f64; 3];
    let mut dt_sv_l1 = 0.0f64;
    let mut rho = 0.0f64;
    for _ in 0..5 {
        let (tx_w, tx_s) = add_gps(rx_week, rx_sow, -tau);
        let (sat_tx, dtsv) = eph.position_and_clock_l1(tx_w, tx_s);
        sat_rot = rotate_ecef_sagnac(sat_tx, tau);
        let dx = sat_rot[0] - rx_ecef_m[0];
        let dy = sat_rot[1] - rx_ecef_m[1];
        let dz = sat_rot[2] - rx_ecef_m[2];
        rho = (dx * dx + dy * dy + dz * dz).sqrt();
        dt_sv_l1 = dtsv;
        tau = rho / SPEED_OF_LIGHT_MPS;
    }
    let enu = to_enu(rx_geo, V3(sat_rot).minus(V3(rx_ecef_m)));
    let inv_r = if rho > 0.0 { 1.0 / rho } else { 0.0 };
    let unit_enu = [enu[0] * inv_r, enu[1] * inv_r, enu[2] * inv_r];
    let el_rad = libm::asin(unit_enu[2].clamp(-1.0, 1.0));
    let az_rad = libm::atan2(unit_enu[0], unit_enu[1]);
    LinkGeom {
        vac_range_m: rho - SPEED_OF_LIGHT_MPS * dt_sv_l1,
        unit_enu,
        el_rad,
        az_rad,
    }
}

/// Predict L1 carrier Doppler (excluding receiver clock rate) in Hz via central difference
/// (`+-5 ms`) of `rho - c * (dt_sv - T_GD) + trop_truth - iono_truth`.
pub fn predict_doppler_hz(
    eph: &NavRecord,
    truth: &TruthData,
    prn: u8,
    epoch_week: i32,
    epoch_sow: f64,
    t_s: f64,
) -> f64 {
    let eval_phase_m = |t_eval: f64| -> f64 {
        let (rx_pos, _, _, _) = truth.receiver.state_at(t_eval);
        let rx_geo = crate::geodesy::to_geo(V3(rx_pos));
        let (w, s) = add_gps(epoch_week, epoch_sow, t_eval);
        let g = sv_link_geometry(eph, rx_pos, rx_geo, w, s);
        let (trop_m, iono_m) = truth.atmo_delays_m(prn, t_eval);
        g.vac_range_m + trop_m - iono_m
    };
    let lambda = SPEED_OF_LIGHT_MPS / L1_HZ;
    let l_plus = eval_phase_m(t_s + 0.005);
    let l_minus = eval_phase_m(t_s - 0.005);
    -(l_plus - l_minus) / (0.010 * lambda)
}

/// RTKLIB single-point pseudorange variance (`m^2`) for elevation `el_rad >= 5 deg`.
pub fn rtklib_single_variance_m2(
    eph: &NavRecord,
    el_rad: f64,
    broadcast_corrections: bool,
    iono_klob_m: f64,
) -> f64 {
    let sin_el = libm::sin(el_rad).max(libm::sin(5.0_f64.to_radians()));
    let err_base = 100.0 * 0.003;
    let varerr = (err_base * err_base) * (1.0 + 1.0 / sin_el);
    let var_ura = eph.rtklib_ura_variance_m2();
    let var_bias = 0.3 * 0.3;
    let (var_iono, var_trop) = if broadcast_corrections {
        let vi = (0.5 * iono_klob_m) * (0.5 * iono_klob_m);
        let t = 0.3 / (sin_el + 0.1);
        (vi, t * t)
    } else {
        (5.0 * 5.0, 3.0 * 3.0)
    };
    varerr + var_ura + var_bias + var_iono + var_trop
}

/// Solve a 4x4 linear system `A x = b` by Gaussian elimination with partial pivoting.
pub fn solve_4x4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> Option<[f64; 4]> {
    for col in 0..4 {
        let mut piv_row = col;
        let mut piv_val = a[col][col].abs();
        for (row, a_row) in a.iter().enumerate().skip(col + 1) {
            let v = a_row[col].abs();
            if v > piv_val {
                piv_val = v;
                piv_row = row;
            }
        }
        if piv_val < 1.0e-18 || !piv_val.is_finite() {
            return None;
        }
        if piv_row != col {
            a.swap(col, piv_row);
            b.swap(col, piv_row);
        }
        let inv = 1.0 / a[col][col];
        let piv = a[col];
        for (row, a_row) in a.iter_mut().enumerate().skip(col + 1) {
            let f = a_row[col] * inv;
            a_row[col] = 0.0;
            for (dst, &pv) in a_row[col + 1..].iter_mut().zip(&piv[col + 1..]) {
                *dst -= f * pv;
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0f64; 4];
    for i in (0..4).rev() {
        let mut s = b[i];
        for k in (i + 1)..4 {
            s -= a[i][k] * x[k];
        }
        x[i] = s / a[i][i];
        if !x[i].is_finite() {
            return None;
        }
    }
    Some(x)
}

/// Median of a slice (clones and sorts a temporary vector; returns `None` if empty).
pub fn median(vals: &[f64]) -> Option<f64> {
    if vals.is_empty() {
        return None;
    }
    let mut buf = vals.to_vec();
    buf.sort_by(f64::total_cmp);
    let mid = buf.len() / 2;
    if buf.len() % 2 == 1 {
        Some(buf[mid])
    } else {
        Some(0.5 * (buf[mid - 1] + buf[mid]))
    }
}

/// 95th percentile of a slice via linear interpolation on sorted values.
pub fn percentile_95(vals: &[f64]) -> Option<f64> {
    if vals.is_empty() {
        return None;
    }
    let mut buf = vals.to_vec();
    buf.sort_by(f64::total_cmp);
    let idx = 0.95 * ((buf.len() - 1) as f64);
    let lo = libm::floor(idx) as usize;
    let hi = (libm::ceil(idx) as usize).min(buf.len() - 1);
    let frac = idx - (lo as f64);
    Some(buf[lo] + frac * (buf[hi] - buf[lo]))
}

/// Arithmetic mean and root-mean-square `(mean, rms)` of `vals` (`None` if empty).
pub fn mean_and_rms(vals: &[f64]) -> Option<(f64, f64)> {
    if vals.is_empty() {
        return None;
    }
    let n = vals.len() as f64;
    let mut s = 0.0f64;
    let mut sq = 0.0f64;
    for &v in vals {
        s += v;
        sq += v * v;
    }
    Some((s / n, (sq / n).sqrt()))
}

/// Ordinary least-squares slope `dy/dt` of `(t, y)` pairs (`None` if `< 2` points or zero `t` variance).
pub fn ols_slope(points: &[(f64, f64)]) -> Option<f64> {
    if points.len() < 2 {
        return None;
    }
    let n = points.len() as f64;
    let mean_t = points.iter().map(|&(t, _)| t).sum::<f64>() / n;
    let mean_y = points.iter().map(|&(_, y)| y).sum::<f64>() / n;
    let mut num = 0.0f64;
    let mut den = 0.0f64;
    for &(t, y) in points {
        let dt = t - mean_t;
        num += dt * (y - mean_y);
        den += dt * dt;
    }
    if den <= 1.0e-18 {
        None
    } else {
        Some(num / den)
    }
}

/// Sliding 30 s boxcar-average `max - min` of `(t_s, residual_m)` in `O(n)`.
pub fn sliding_30s_excess_range(
    samples: &[(f64, f64)],
    epoch_interval_s: Option<f64>,
) -> Option<f64> {
    if samples.len() < 2 {
        return None;
    }
    let dt_ep = epoch_interval_s.unwrap_or(1.0).max(1.0e-3);
    if samples[samples.len() - 1].0 - samples[0].0 < 30.0 - 0.5 * dt_ep {
        return None;
    }
    let min_count = (libm::ceil(15.0 / dt_ep) as usize).max(2);
    let min_span = (30.0 - 1.5 * dt_ep).max(0.0);

    let mut right = 0usize;
    let mut sum = 0.0f64;
    let mut min_avg = f64::INFINITY;
    let mut max_avg = f64::NEG_INFINITY;
    let mut win_count = 0usize;

    for left in 0..samples.len() {
        if left > 0 {
            sum -= samples[left - 1].1;
        }
        let t_end = samples[left].0 + 30.0 - 1.0e-4;
        while right < samples.len() && samples[right].0 <= t_end {
            sum += samples[right].1;
            right += 1;
        }
        let count = right.saturating_sub(left);
        if count >= min_count {
            let span = samples[right - 1].0 - samples[left].0;
            if span >= min_span {
                let avg = sum / (count as f64);
                min_avg = min_avg.min(avg);
                max_avg = max_avg.max(avg);
                win_count += 1;
            }
        }
        if samples[samples.len() - 1].0 - samples[left].0 < min_span {
            break;
        }
    }

    if win_count >= 2 && min_avg.is_finite() && max_avg.is_finite() {
        Some(max_avg - min_avg)
    } else {
        None
    }
}

/// Solve `r_k = common[epoch_k] + bias[arc_k]` by alternating least squares in `O(n)` per step,
/// returning post-fit residuals `r_k - common[epoch_k] - bias[arc_k]`.
pub fn solve_carrier_ls(
    obs: &[(usize, usize, f64)],
    num_epochs: usize,
    num_arcs: usize,
) -> Vec<f64> {
    if obs.is_empty() || num_epochs == 0 || num_arcs == 0 {
        return Vec::new();
    }
    let mut common = vec![0.0f64; num_epochs];
    let mut bias = vec![0.0f64; num_arcs];
    let mut ep_sum = vec![0.0f64; num_epochs];
    let mut ep_cnt = vec![0usize; num_epochs];
    let mut arc_sum = vec![0.0f64; num_arcs];
    let mut arc_cnt = vec![0usize; num_arcs];

    for &(ep, arc, r) in obs {
        ep_cnt[ep] += 1;
        arc_cnt[arc] += 1;
        arc_sum[arc] += r;
    }
    for a in 0..num_arcs {
        if arc_cnt[a] > 0 {
            bias[a] = arc_sum[a] / (arc_cnt[a] as f64);
        }
    }

    for _ in 0..500 {
        ep_sum.fill(0.0);
        for &(ep, arc, r) in obs {
            ep_sum[ep] += r - bias[arc];
        }
        let mut max_step = 0.0f64;
        let mut c_mean_sum = 0.0f64;
        let mut c_mean_cnt = 0usize;
        for e in 0..num_epochs {
            if ep_cnt[e] > 0 {
                let next = ep_sum[e] / (ep_cnt[e] as f64);
                c_mean_sum += next;
                c_mean_cnt += 1;
                common[e] = next;
            }
        }
        let c_off = if c_mean_cnt > 0 {
            c_mean_sum / (c_mean_cnt as f64)
        } else {
            0.0
        };
        for e in 0..num_epochs {
            if ep_cnt[e] > 0 {
                common[e] -= c_off;
            }
        }

        arc_sum.fill(0.0);
        for &(ep, arc, r) in obs {
            arc_sum[arc] += r - common[ep];
        }
        for a in 0..num_arcs {
            if arc_cnt[a] > 0 {
                let next = arc_sum[a] / (arc_cnt[a] as f64);
                max_step = max_step.max((next - bias[a]).abs());
                bias[a] = next;
            }
        }
        if max_step < 1.0e-13 {
            break;
        }
    }

    obs.iter()
        .map(|&(ep, arc, r)| r - common[ep] - bias[arc])
        .collect()
}
