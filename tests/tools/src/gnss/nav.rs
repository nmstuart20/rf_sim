//! Gauss-Newton least-squares ECEF position and receiver clock bias solver
//! with Earth-rotation (Sagnac) correction.

use super::{SPEED_OF_LIGHT_MPS, WGS84_OMEGA_E};

/// Solution returned by [`solve_position`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PositionSolution {
    /// Receiver ECEF coordinates `[x, y, z]` in meters.
    pub ecef_m: [f64; 3],
    /// Receiver clock bias expressed as a range offset `c * dt_rx` in meters.
    pub clock_bias_m: f64,
    /// Receiver clock bias `dt_rx` in seconds (`clock_bias_m / c`).
    pub clock_bias_s: f64,
    /// Root-mean-square post-fit pseudorange residual in meters.
    pub rms_residual_m: f64,
    /// Geometric dilution of precision `sqrt(trace((H^T H)^-1))`.
    pub gdop: f64,
    /// Number of Gauss-Newton iterations executed.
    pub iterations: usize,
}

/// Rotate an ECEF position from transmission-time frame to reception-time frame
/// for a signal transit time `transit_s` (seconds) about the Earth's Z-axis.
///
/// During transit time `tau`, Earth rotates eastward by `+omega_e * tau`, so a
/// satellite fixed at transmission time appears rotated by `-omega_e * tau` in
/// the reception-time ECEF frame:
/// `x' = x cos(theta) + y sin(theta)`, `y' = -x sin(theta) + y cos(theta)`, `z' = z`.
pub fn rotate_ecef_sagnac(sat_ecef_m: [f64; 3], transit_s: f64) -> [f64; 3] {
    let theta = WGS84_OMEGA_E * transit_s;
    let (s, c) = libm::sincos(theta);
    [
        sat_ecef_m[0] * c + sat_ecef_m[1] * s,
        -sat_ecef_m[0] * s + sat_ecef_m[1] * c,
        sat_ecef_m[2],
    ]
}

/// Solve receiver ECEF position and clock bias from `(sat_ecef_m, pseudorange_m)` pairs.
///
/// # Conventions
/// - Each `sat_ecef_m` is the satellite ECEF position at its **signal transmission time**
///   `t_tx` (as returned by [`super::Ephemeris::position`]).
/// - This function **includes** the Sagnac Earth-rotation correction internally using the
///   geometric signal transit time `||r_sat - x_rx|| / c` at each Gauss-Newton iteration.
/// - Each `pseudorange_m` is the SV-clock-corrected pseudorange in meters:
///   `P_i = ||R_z(-omega_e * tau_i) r_sat,i - x_rx|| + c * dt_rx`.
/// - Requires at least 4 non-degenerate observations; returns `None` if fewer than 4
///   observations are provided, if the geometry matrix is singular, or if iteration fails
///   to converge.
pub fn solve_position(observations: &[([f64; 3], f64)]) -> Option<PositionSolution> {
    if observations.len() < 4 {
        return None;
    }

    let mut pos = [0.0f64; 3];
    let mut bias_m = 0.0f64;
    let mut iterations = 0usize;

    for iter in 0..25 {
        iterations = iter + 1;
        let mut hth = [[0.0f64; 4]; 4];
        let mut htv = [0.0f64; 4];

        for &(sat_tx, pr_m) in observations {
            let mut transit_s = if iter == 0 {
                0.070
            } else {
                let dx0 = sat_tx[0] - pos[0];
                let dy0 = sat_tx[1] - pos[1];
                let dz0 = sat_tx[2] - pos[2];
                (dx0 * dx0 + dy0 * dy0 + dz0 * dz0).sqrt() / SPEED_OF_LIGHT_MPS
            };
            let sat = if iter == 0 {
                rotate_ecef_sagnac(sat_tx, transit_s)
            } else {
                let s1 = rotate_ecef_sagnac(sat_tx, transit_s);
                let dx1 = s1[0] - pos[0];
                let dy1 = s1[1] - pos[1];
                let dz1 = s1[2] - pos[2];
                transit_s = (dx1 * dx1 + dy1 * dy1 + dz1 * dz1).sqrt() / SPEED_OF_LIGHT_MPS;
                rotate_ecef_sagnac(sat_tx, transit_s)
            };
            let dx = sat[0] - pos[0];
            let dy = sat[1] - pos[1];
            let dz = sat[2] - pos[2];
            let range = (dx * dx + dy * dy + dz * dz).sqrt();
            if range < 1.0 || !range.is_finite() {
                return None;
            }

            let row = [-dx / range, -dy / range, -dz / range, 1.0];
            let residual = pr_m - (range + bias_m);

            for r in 0..4 {
                htv[r] += row[r] * residual;
                for c in 0..4 {
                    hth[r][c] += row[r] * row[c];
                }
            }
        }

        let delta = solve_4x4(hth, htv)?;
        pos[0] += delta[0];
        pos[1] += delta[1];
        pos[2] += delta[2];
        bias_m += delta[3];

        let step_norm =
            (delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2] + delta[3] * delta[3])
                .sqrt();
        if !step_norm.is_finite() {
            return None;
        }
        if step_norm < 1e-8 {
            break;
        }
    }

    // Recompute final normal matrix and post-fit residuals at the converged solution.
    let mut hth = [[0.0f64; 4]; 4];
    let mut sum_sq = 0.0f64;
    for &(sat_tx, pr_m) in observations {
        let dx0 = sat_tx[0] - pos[0];
        let dy0 = sat_tx[1] - pos[1];
        let dz0 = sat_tx[2] - pos[2];
        let t0 = (dx0 * dx0 + dy0 * dy0 + dz0 * dz0).sqrt() / SPEED_OF_LIGHT_MPS;
        let s1 = rotate_ecef_sagnac(sat_tx, t0);
        let dx1 = s1[0] - pos[0];
        let dy1 = s1[1] - pos[1];
        let dz1 = s1[2] - pos[2];
        let transit_s = (dx1 * dx1 + dy1 * dy1 + dz1 * dz1).sqrt() / SPEED_OF_LIGHT_MPS;
        let sat = rotate_ecef_sagnac(sat_tx, transit_s);
        let dx = sat[0] - pos[0];
        let dy = sat[1] - pos[1];
        let dz = sat[2] - pos[2];
        let range = (dx * dx + dy * dy + dz * dz).sqrt();
        let residual = pr_m - (range + bias_m);
        sum_sq += residual * residual;
        let row = [-dx / range, -dy / range, -dz / range, 1.0];
        for r in 0..4 {
            for c in 0..4 {
                hth[r][c] += row[r] * row[c];
            }
        }
    }

    let rms_residual_m = (sum_sq / (observations.len() as f64)).sqrt();
    let cov = invert_4x4(hth)?;
    let trace = cov[0][0] + cov[1][1] + cov[2][2] + cov[3][3];
    let gdop = if trace >= 0.0 { trace.sqrt() } else { f64::NAN };

    Some(PositionSolution {
        ecef_m: pos,
        clock_bias_m: bias_m,
        clock_bias_s: bias_m / SPEED_OF_LIGHT_MPS,
        rms_residual_m,
        gdop,
        iterations,
    })
}

/// Solve `A x = b` for 4x4 matrix `A` using Gaussian elimination with partial pivoting.
fn solve_4x4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> Option<[f64; 4]> {
    for col in 0..4 {
        let mut pivot_row = col;
        let mut pivot_val = a[col][col].abs();
        for (row, a_row) in a.iter().enumerate().skip(col + 1) {
            let v = a_row[col].abs();
            if v > pivot_val {
                pivot_val = v;
                pivot_row = row;
            }
        }
        if pivot_val < 1e-18 || !pivot_val.is_finite() {
            return None;
        }
        if pivot_row != col {
            a.swap(col, pivot_row);
            b.swap(col, pivot_row);
        }
        let inv_diag = 1.0 / a[col][col];
        let pivot_vals = a[col];
        for (row, a_row) in a.iter_mut().enumerate().skip(col + 1) {
            let factor = a_row[col] * inv_diag;
            a_row[col] = 0.0;
            for (dst, &piv) in a_row[col + 1..].iter_mut().zip(&pivot_vals[col + 1..]) {
                *dst -= factor * piv;
            }
            b[row] -= factor * b[col];
        }
    }

    let mut x = [0.0f64; 4];
    for i in (0..4).rev() {
        let mut sum = b[i];
        for k in (i + 1)..4 {
            sum -= a[i][k] * x[k];
        }
        x[i] = sum / a[i][i];
        if !x[i].is_finite() {
            return None;
        }
    }
    Some(x)
}

/// Invert a 4x4 matrix by solving `A e_j = I_j` for each basis vector.
fn invert_4x4(a: [[f64; 4]; 4]) -> Option<[[f64; 4]; 4]> {
    let mut inv = [[0.0f64; 4]; 4];
    for col in 0..4 {
        let mut rhs = [0.0f64; 4];
        rhs[col] = 1.0;
        let x = solve_4x4(a, rhs)?;
        for row in 0..4 {
            inv[row][col] = x[row];
        }
    }
    Some(inv)
}
