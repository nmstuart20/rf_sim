//! Parallel code-phase GPS L1 C/A acquisition with Doppler/code refinement
//! and calibrated chi-squared detection thresholding.

use super::ca::{CA_CODE_LEN, ca_code_bpsk};
use super::fft::Radix2Fft;
use super::{CA_CHIP_RATE_HZ, Iq, L1_HZ};
use core::f64::consts::TAU;

/// Power-of-two code-phase grid size used for the FFT parallel search.
///
/// 4096 bins over 1023 chips gives ~0.25 chip spacing, keeping worst-case
/// code-phase straddling loss to <= 1.16 dB at any arbitrary sample rate.
const ACQ_FFT_LEN: usize = 4096;

/// Configuration for [`acquire`].
#[derive(Clone, Copy, Debug)]
pub struct AcqOptions {
    /// Nominal carrier frequency offset from baseband DC in Hz (normally `0.0`).
    pub center_offset_hz: f64,
    /// Half-span of the Doppler search around `0.0` in Hz (searches `[-span, +span]`).
    pub doppler_span_hz: f64,
    /// Optional Doppler bin spacing in Hz. When `None`, defaults to `1 / (2 * T_coh)`
    /// (worst-case frequency straddling loss <= 0.91 dB).
    pub doppler_step_hz: Option<f64>,
    /// Coherent integration time in milliseconds (typically 1..=10).
    pub coherent_ms: usize,
    /// Number of noncoherent integrations summed per bit-edge hypothesis.
    pub noncoherent_sums: usize,
    /// Target false-alarm probability per PRN over the entire 2D acquisition grid.
    ///
    /// Thresholding uses the exact central chi-squared (`2 * K` degrees of freedom)
    /// upper-tail survival function with a union bound over all tested cells, so the
    /// true false-alarm probability on AWGN is upper-bounded by `pfa`.
    pub pfa: f64,
}

impl Default for AcqOptions {
    fn default() -> Self {
        Self {
            center_offset_hz: 0.0,
            doppler_span_hz: 6_500.0,
            doppler_step_hz: None,
            coherent_ms: 5,
            noncoherent_sums: 2,
            pfa: 1e-4,
        }
    }
}

/// Output of [`acquire`] for a single PRN.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Acquisition {
    /// Searched GPS PRN number (`1..=32`).
    pub prn: u8,
    /// Refined carrier Doppler frequency relative to `center_offset_hz`, in Hz.
    pub doppler_hz: f64,
    /// Code phase of the received signal at the FIRST sample (`iq[0]`), in `[0, 1023)` chips.
    ///
    /// Specifically, sample `n` of `iq` has received C/A code phase
    /// `(code_phase_chips + n * f_code / fs_hz) mod 1023`, where
    /// `f_code = 1.023e6 * (1 + doppler_hz / 1575.42e6)`.
    pub code_phase_chips: f64,
    /// Ratio of the peak noncoherent correlation power to the estimated noise floor mean.
    pub peak_to_noise: f64,
    /// Ratio of the global peak power to the highest secondary peak outside a ±1.5 chip guard band.
    pub peak_to_second: f64,
    /// Detection threshold on `peak_to_noise` derived from `AcqOptions::pfa`.
    pub threshold: f64,
    /// Whether the signal exceeded the statistically calibrated detection threshold.
    pub detected: bool,
}

/// Upper-tail survival probability `P(S / mu_0 > r | H0)` where `2*k * (S / mu_0) ~ chi^2_{2k}`.
///
/// Exact closed-form Erlang tail: `exp(-k*r) * sum_{j=0}^{k-1} (k*r)^j / j!`.
pub(crate) fn chi2_ratio_survival(k: usize, r: f64) -> f64 {
    if r <= 0.0 {
        return 1.0;
    }
    let x = (k as f64) * r;
    // Compute in log domain when x is large to avoid intermediate overflow,
    // or directly accumulate terms `term_j = exp(-x) * x^j / j!`.
    let mut sum = 0.0;
    let mut log_term = -x;
    for j in 0..k {
        if j > 0 {
            log_term += libm::log(x) - libm::log(j as f64);
        }
        if log_term > -745.0 {
            sum += libm::exp(log_term);
        }
    }
    sum.min(1.0)
}

/// Solve `chi2_ratio_survival(k, gamma) == p_cell` for `gamma > 0` by bisection.
pub(crate) fn chi2_ratio_threshold(k: usize, p_cell: f64) -> f64 {
    let p_target = p_cell.clamp(1e-300, 0.5);
    let mut lo = 1.0;
    let mut hi = 2.0;
    while chi2_ratio_survival(k, hi) > p_target {
        hi *= 2.0;
        if hi > 1e6 {
            break;
        }
    }
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if chi2_ratio_survival(k, mid) > p_target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    hi
}

/// Perform parallel code-phase acquisition for `prn` on complex baseband samples `iq`.
///
/// Handles arbitrary sample rates `fs_hz` (including non-integer samples per ms) by
/// coherently binning each 1 ms segment onto a 4096-point power-of-two code-phase grid
/// for the coarse 2D FFT search, using staggered bit-edge hypotheses when
/// `coherent_ms >= 2` to avoid 20 ms LNAV data-bit transitions, and then refining
/// Doppler and code phase directly on the unbinned input samples.
pub fn acquire(iq: &[Iq], fs_hz: f64, prn: u8, opts: &AcqOptions) -> Acquisition {
    let invalid = Acquisition {
        prn,
        doppler_hz: 0.0,
        code_phase_chips: 0.0,
        peak_to_noise: 0.0,
        peak_to_second: 0.0,
        threshold: f64::INFINITY,
        detected: false,
    };
    let Some(ca_bpsk) = ca_code_bpsk(prn) else {
        return invalid;
    };
    if fs_hz <= 0.0 || !fs_hz.is_finite() {
        return invalid;
    }

    let total_ms = libm::floor((iq.len() as f64) * 1000.0 / fs_hz) as usize;
    if total_ms == 0 {
        return invalid;
    }

    // Adapt coherent/noncoherent integration parameters cleanly to available buffer length.
    let mut coh_ms = opts.coherent_ms.max(1).min(total_ms);
    let mut nc_sums = opts.noncoherent_sums.max(1);

    // Build bit-edge-immune block schedules (each hypothesis is a list of start-ms indices).
    // For 2 <= coh_ms <= 10 with >= 20 ms available, two 10-ms-staggered grids ensure
    // at least one hypothesis is completely free of 20 ms LNAV data-bit transitions.
    let hypotheses: Vec<Vec<usize>> = if (2..=10).contains(&coh_ms) && total_ms >= 10 + coh_ms {
        let max_nc = (total_ms - 10 - coh_ms) / 20 + 1;
        nc_sums = nc_sums.min(max_nc).max(1);
        let h_a: Vec<usize> = (0..nc_sums).map(|s| 20 * s).collect();
        let h_b: Vec<usize> = (0..nc_sums).map(|s| 20 * s + 10).collect();
        vec![h_a, h_b]
    } else {
        if coh_ms * nc_sums > total_ms {
            nc_sums = (total_ms / coh_ms).max(1);
            if nc_sums == 1 && coh_ms > total_ms {
                coh_ms = total_ms;
            }
        }
        let h: Vec<usize> = (0..nc_sums).map(|s| s * coh_ms).collect();
        vec![h]
    };

    let max_ms_needed = hypotheses
        .iter()
        .flat_map(|h| h.iter())
        .map(|&m| m + coh_ms)
        .max()
        .unwrap_or(coh_ms)
        .min(total_ms);

    // Bin each needed 1 ms segment onto the ACQ_FFT_LEN code-phase grid after
    // wiping off any nominal center frequency offset.
    let binned = bin_milliseconds(iq, fs_hz, opts.center_offset_hz, max_ms_needed);

    // Precompute FFT plan and FFT of the local C/A replica on the same grid.
    let fft = Radix2Fft::new(ACQ_FFT_LEN);
    let mut code_fft = vec![Iq::default(); ACQ_FFT_LEN];
    for (b, slot) in code_fft.iter_mut().enumerate() {
        let chip_f = ((b as f64) + 0.5) * (CA_CODE_LEN as f64) / (ACQ_FFT_LEN as f64);
        let chip_idx = (chip_f as usize) % CA_CODE_LEN;
        *slot = Iq {
            i: ca_bpsk[chip_idx],
            q: 0.0,
        };
    }
    fft.forward(&mut code_fft);

    // Construct symmetric Doppler search grid.
    let t_coh_s = (coh_ms as f64) * 1e-3;
    let step_hz = opts
        .doppler_step_hz
        .filter(|&s| s > 0.0 && s.is_finite())
        .unwrap_or(0.5 / t_coh_s);
    let span_hz = opts.doppler_span_hz.max(0.0);
    let half_steps = libm::ceil(span_hz / step_hz) as isize;
    let dopplers: Vec<f64> = (-half_steps..=half_steps)
        .map(|k| (k as f64) * step_hz)
        .collect();

    let n_hyp = hypotheses.len();
    let n_dop = dopplers.len();

    // Evaluate each hypothesis over all Doppler bins and code phases.
    let mut best_power = -1.0f64;
    let mut best_dop_idx = 0usize;
    let mut best_code_bin = 0usize;

    // Store per-hypothesis 2D power grid [dop_idx * ACQ_FFT_LEN + bin] to compute
    // exact noise floor and peak-to-second ratio without re-running FFTs.
    let mut best_hyp_grid = vec![0.0f64; n_dop * ACQ_FFT_LEN];
    let mut cur_grid = vec![0.0f64; n_dop * ACQ_FFT_LEN];
    let mut work = vec![Iq::default(); ACQ_FFT_LEN];

    let bins_per_chip = (ACQ_FFT_LEN as f64) / (CA_CODE_LEN as f64);
    let inv_n_ms = 1e-3 / (ACQ_FFT_LEN as f64);

    for starts in &hypotheses {
        cur_grid.fill(0.0);
        let mut hyp_best = -1.0f64;
        let mut hyp_best_dop = 0usize;
        let mut hyp_best_bin = 0usize;

        for (d_idx, &fd) in dopplers.iter().enumerate() {
            let row = &mut cur_grid[d_idx * ACQ_FFT_LEN..(d_idx + 1) * ACQ_FFT_LEN];

            // Intra-ms carrier wipeoff phasor at bin centers `(b + 0.5) / (1000 * N)`.
            let d_angle = -TAU * fd * inv_n_ms;
            let (d_sin, d_cos) = libm::sincos(d_angle);
            let (init_sin, init_cos) = libm::sincos(0.5 * d_angle);

            for &m0 in starts {
                work.fill(Iq::default());

                // Coherently accumulate `coh_ms` 1-ms binned segments with inter-ms phase.
                for k in 0..coh_ms {
                    let m = m0 + k;
                    let ms_angle = -TAU * fd * (m as f64) * 1e-3;
                    let (ms_sin, ms_cos) = libm::sincos(ms_angle);
                    let src = &binned[m * ACQ_FFT_LEN..(m + 1) * ACQ_FFT_LEN];
                    for (dst, &s) in work.iter_mut().zip(src.iter()) {
                        dst.i += s.i * ms_cos - s.q * ms_sin;
                        dst.q += s.i * ms_sin + s.q * ms_cos;
                    }
                }

                // Apply intra-ms carrier wipeoff.
                let mut cr = init_cos;
                let mut ci = init_sin;
                for v in &mut work {
                    let nr = v.i * cr - v.q * ci;
                    let ni = v.i * ci + v.q * cr;
                    v.i = nr;
                    v.q = ni;
                    let next_r = cr * d_cos - ci * d_sin;
                    let next_i = cr * d_sin + ci * d_cos;
                    cr = next_r;
                    ci = next_i;
                }

                // Circular correlation: IDFT(DFT(work)^* * DFT(code)) peaks at
                // bin corresponding to received code phase at t = m0 ms.
                fft.forward(&mut work);
                for (w, &c) in work.iter_mut().zip(code_fft.iter()) {
                    let wr = w.i;
                    let wi = -w.q; // conjugate
                    w.i = wr * c.i - wi * c.q;
                    w.q = wr * c.q + wi * c.i;
                }
                fft.inverse(&mut work);

                // Code-Doppler bin shift from t=0 to t=m0 ms so all noncoherent
                // sums align to the code phase at sample 0.
                let code_drift_chips = (m0 as f64) * 1e-3 * (fd * CA_CHIP_RATE_HZ / L1_HZ);
                let shift = libm::round(code_drift_chips * bins_per_chip) as isize;

                for (tau, dst) in row.iter_mut().enumerate() {
                    let src_idx =
                        ((tau as isize + shift).rem_euclid(ACQ_FFT_LEN as isize)) as usize;
                    let v = work[src_idx];
                    *dst += v.i * v.i + v.q * v.q;
                }
            }

            for (bin, &p) in row.iter().enumerate() {
                if p > hyp_best {
                    hyp_best = p;
                    hyp_best_dop = d_idx;
                    hyp_best_bin = bin;
                }
            }
        }

        if hyp_best > best_power {
            best_power = hyp_best;
            best_dop_idx = hyp_best_dop;
            best_code_bin = hyp_best_bin;
            core::mem::swap(&mut best_hyp_grid, &mut cur_grid);
        }
    }

    // Estimate noise floor mean and highest secondary peak outside a ±1.5 chip guard band
    // around the peak code phase across all Doppler bins of the winning hypothesis.
    let guard_bins = libm::ceil(1.5 * bins_per_chip) as usize;
    let mut noise_sum = 0.0f64;
    let mut noise_count = 0usize;
    let mut second_peak = 0.0f64;

    for d_idx in 0..n_dop {
        let row = &best_hyp_grid[d_idx * ACQ_FFT_LEN..(d_idx + 1) * ACQ_FFT_LEN];
        for (bin, &p) in row.iter().enumerate() {
            let diff = bin.abs_diff(best_code_bin);
            let circ_dist = diff.min(ACQ_FFT_LEN - diff);
            if circ_dist > guard_bins {
                noise_sum += p;
                noise_count += 1;
                if p > second_peak {
                    second_peak = p;
                }
            }
        }
    }

    let noise_mean = if noise_count > 0 {
        noise_sum / (noise_count as f64)
    } else {
        1.0
    };
    let peak_to_noise = if noise_mean > 0.0 {
        best_power / noise_mean
    } else {
        0.0
    };
    let peak_to_second = if second_peak > 0.0 {
        best_power / second_peak
    } else {
        0.0
    };

    // Calibrated detection threshold via union bound over all tested grid cells.
    let total_cells = (n_hyp * n_dop * ACQ_FFT_LEN) as f64;
    let p_cell = (opts.pfa.clamp(1e-15, 0.5)) / total_cells;
    let threshold = chi2_ratio_threshold(nc_sums, p_cell);
    let detected = peak_to_noise >= threshold;

    let coarse_doppler = dopplers[best_dop_idx];
    let coarse_code =
        wrap_code_phase((best_code_bin as f64) * (CA_CODE_LEN as f64) / (ACQ_FFT_LEN as f64));

    // Refine Doppler and code phase directly on raw IQ samples across the available
    // buffer (up to 100 ms) using contiguous coherent blocks for full integration gain.
    let refine_starts = build_refine_schedule(coh_ms, total_ms);
    let ctx = RefineCtx {
        iq,
        fs_hz,
        center_offset_hz: opts.center_offset_hz,
        ca_bpsk: &ca_bpsk,
        starts_ms: &refine_starts,
        coh_ms,
    };
    let (refined_doppler, refined_code) =
        refine_estimates(&ctx, coarse_doppler, coarse_code, step_hz);

    Acquisition {
        prn,
        doppler_hz: refined_doppler,
        code_phase_chips: refined_code,
        peak_to_noise,
        peak_to_second,
        threshold,
        detected,
    }
}

fn wrap_code_phase(phase: f64) -> f64 {
    let p = libm::fmod(phase, CA_CODE_LEN as f64);
    if p < 0.0 { p + (CA_CODE_LEN as f64) } else { p }
}

/// Bin `n_ms` milliseconds of baseband IQ onto `ACQ_FFT_LEN` code-phase bins per ms.
fn bin_milliseconds(iq: &[Iq], fs_hz: f64, center_offset_hz: f64, n_ms: usize) -> Vec<Iq> {
    let mut binned = vec![Iq::default(); n_ms * ACQ_FFT_LEN];
    let total_samples = libm::floor((n_ms as f64) * fs_hz * 1e-3) as usize;
    let total_samples = total_samples.min(iq.len());
    let ms_per_sample = 1000.0 / fs_hz;

    let has_offset = center_offset_hz.abs() > 0.0;
    let d_angle = -TAU * center_offset_hz / fs_hz;
    let (d_sin, d_cos) = if has_offset {
        libm::sincos(d_angle)
    } else {
        (0.0, 1.0)
    };
    let mut cr = 1.0f64;
    let mut ci = 0.0f64;

    for (n, &sample) in iq.iter().take(total_samples).enumerate() {
        let t_ms = (n as f64) * ms_per_sample;
        let m = t_ms as usize;
        if m >= n_ms {
            break;
        }
        let frac = t_ms - (m as f64);
        let bin = ((frac * (ACQ_FFT_LEN as f64)) as usize).min(ACQ_FFT_LEN - 1);

        let (si, sq) = if has_offset {
            let ri = sample.i * cr - sample.q * ci;
            let rq = sample.i * ci + sample.q * cr;
            let nr = cr * d_cos - ci * d_sin;
            let ni = cr * d_sin + ci * d_cos;
            cr = nr;
            ci = ni;
            if n & 4095 == 4095 {
                let (s, c) = libm::sincos(d_angle * ((n + 1) as f64));
                cr = c;
                ci = s;
            }
            (ri, rq)
        } else {
            (sample.i, sample.q)
        };

        let dst = &mut binned[m * ACQ_FFT_LEN + bin];
        dst.i += si;
        dst.q += sq;
    }

    binned
}

/// Build contiguous `coh_ms`-length block start indices covering up to 100 ms of `iq`
/// for low-variance Doppler and coherent Early-Prompt-Late code-phase refinement.
fn build_refine_schedule(coh_ms: usize, total_ms: usize) -> Vec<usize> {
    let use_ms = total_ms.min(100);
    let block_ms = coh_ms.clamp(1, use_ms);
    let n_blocks = (use_ms / block_ms).max(1);
    (0..n_blocks).map(|k| k * block_ms).collect()
}

struct RefineCtx<'a> {
    iq: &'a [Iq],
    fs_hz: f64,
    center_offset_hz: f64,
    ca_bpsk: &'a [f64; CA_CODE_LEN],
    starts_ms: &'a [usize],
    coh_ms: usize,
}

/// Evaluate coherent Early-Minus-Late dot-product code-phase error over all blocks in `ctx.starts_ms`
/// in a single pass over the raw IQ samples.
///
/// Immune to 180-degree data-bit flips and carrier phase offset, and naturally downweights
/// any block that straddles a data-bit transition via its prompt amplitude.
fn direct_epl_code_delta(
    ctx: &RefineCtx<'_>,
    doppler_hz: f64,
    code_phase_chips: f64,
    spacing: f64,
) -> f64 {
    let mut code_ext = [0.0f64; CA_CODE_LEN + 2];
    code_ext[0] = ctx.ca_bpsk[CA_CODE_LEN - 1];
    code_ext[1..=CA_CODE_LEN].copy_from_slice(ctx.ca_bpsk);
    code_ext[CA_CODE_LEN + 1] = ctx.ca_bpsk[0];

    let total_freq = ctx.center_offset_hz + doppler_hz;
    let code_rate = CA_CHIP_RATE_HZ * (1.0 + doppler_hz / L1_HZ);
    let code_step = code_rate / ctx.fs_hz;
    let d_angle = -TAU * total_freq / ctx.fs_hz;
    let (d_sin, d_cos) = libm::sincos(d_angle);

    let e_off = 1.0 + spacing;
    let l_off = 1.0 - spacing;
    let mut num = 0.0f64;
    let mut den = 0.0f64;

    for &m0 in ctx.starts_ms {
        let n_start = libm::ceil((m0 as f64) * ctx.fs_hz * 1e-3) as usize;
        let n_end =
            (libm::floor(((m0 + ctx.coh_ms) as f64) * ctx.fs_hz * 1e-3) as usize).min(ctx.iq.len());
        if n_end <= n_start {
            continue;
        }
        let (init_sin, init_cos) = libm::sincos(d_angle * (n_start as f64));
        let mut cr = init_cos;
        let mut ci = init_sin;
        let mut code_ph = wrap_code_phase(code_phase_chips + (n_start as f64) * code_step);

        let mut ie = 0.0f64;
        let mut qe = 0.0f64;
        let mut ip = 0.0f64;
        let mut qp = 0.0f64;
        let mut il = 0.0f64;
        let mut ql = 0.0f64;

        for &s in &ctx.iq[n_start..n_end] {
            let ri = s.i * cr - s.q * ci;
            let rq = s.i * ci + s.q * cr;

            let ph = if code_ph < CA_CODE_LEN as f64 {
                code_ph
            } else {
                (CA_CODE_LEN as f64) - 1e-9
            };
            let p_chip = code_ext[(ph + 1.0) as usize];
            let e_chip = code_ext[(ph + e_off) as usize];
            let l_chip = code_ext[(ph + l_off) as usize];

            ip += ri * p_chip;
            qp += rq * p_chip;
            ie += ri * e_chip;
            qe += rq * e_chip;
            il += ri * l_chip;
            ql += rq * l_chip;

            let nr = cr * d_cos - ci * d_sin;
            let ni = cr * d_sin + ci * d_cos;
            cr = nr;
            ci = ni;
            code_ph += code_step;
            if code_ph >= CA_CODE_LEN as f64 {
                code_ph -= CA_CODE_LEN as f64;
            }
        }

        // Re((E - L) * conj(P)) / Re((E + L) * conj(P))
        num += (ie - il) * ip + (qe - ql) * qp;
        den += (ie + il) * ip + (qe + ql) * qp;
    }

    if den > 0.0 {
        let delta = (1.0 - spacing) * (num / den);
        delta.clamp(-spacing, spacing)
    } else {
        0.0
    }
}

/// Direct unbinned correlation over each coherent block in `ctx.starts_ms` at `(doppler_hz, code_phase_chips)`.
fn direct_correlate_blocks(
    ctx: &RefineCtx<'_>,
    doppler_hz: f64,
    code_phase_chips: f64,
    out_blocks: &mut Vec<Iq>,
) -> f64 {
    out_blocks.clear();
    let total_freq = ctx.center_offset_hz + doppler_hz;
    let code_rate = CA_CHIP_RATE_HZ * (1.0 + doppler_hz / L1_HZ);
    let code_step = code_rate / ctx.fs_hz;
    let d_angle = -TAU * total_freq / ctx.fs_hz;
    let (d_sin, d_cos) = libm::sincos(d_angle);

    let mut total_power = 0.0f64;
    for &m0 in ctx.starts_ms {
        let n_start = libm::ceil((m0 as f64) * ctx.fs_hz * 1e-3) as usize;
        let n_end =
            (libm::floor(((m0 + ctx.coh_ms) as f64) * ctx.fs_hz * 1e-3) as usize).min(ctx.iq.len());
        if n_end <= n_start {
            continue;
        }
        let (init_sin, init_cos) = libm::sincos(d_angle * (n_start as f64));
        let mut cr = init_cos;
        let mut ci = init_sin;
        let mut code_ph = wrap_code_phase(code_phase_chips + (n_start as f64) * code_step);

        let mut acc_i = 0.0f64;
        let mut acc_q = 0.0f64;
        for &s in &ctx.iq[n_start..n_end] {
            let chip = ctx.ca_bpsk[(code_ph as usize) % CA_CODE_LEN];
            let ri = s.i * cr - s.q * ci;
            let rq = s.i * ci + s.q * cr;
            acc_i += ri * chip;
            acc_q += rq * chip;

            let nr = cr * d_cos - ci * d_sin;
            let ni = cr * d_sin + ci * d_cos;
            cr = nr;
            ci = ni;
            code_ph += code_step;
            if code_ph >= CA_CODE_LEN as f64 {
                code_ph -= CA_CODE_LEN as f64;
            }
        }
        total_power += acc_i * acc_i + acc_q * acc_q;
        out_blocks.push(Iq { i: acc_i, q: acc_q });
    }
    total_power
}

fn refine_estimates(
    ctx: &RefineCtx<'_>,
    coarse_doppler: f64,
    coarse_code: f64,
    coarse_step_hz: f64,
) -> (f64, f64) {
    let mut blocks = Vec::with_capacity(ctx.starts_ms.len());

    // Step 1: Coarse-to-fine code-phase pull-in using coherent E-P-L dot-product.
    let mut code = coarse_code;
    let mut doppler = coarse_doppler;

    for spacing in [0.5, 0.25] {
        let delta = direct_epl_code_delta(ctx, doppler, code, spacing);
        code = wrap_code_phase(code + delta);
    }

    // Step 2: Fine Doppler search via 9-point scan + golden-section maximization
    // of the unbinned noncoherent correlation power.
    let mut best_f = doppler;
    let mut best_p = -1.0f64;
    let sub_step = coarse_step_hz / 4.0;
    for k in -4..=4 {
        let f = doppler + (k as f64) * sub_step;
        let p = direct_correlate_blocks(ctx, f, code, &mut blocks);
        if p > best_p {
            best_p = p;
            best_f = f;
        }
    }

    let inv_phi = 0.5 * (5.0f64.sqrt() - 1.0); // ~0.618034
    let mut a = best_f - sub_step;
    let mut b = best_f + sub_step;
    let mut x1 = b - inv_phi * (b - a);
    let mut x2 = a + inv_phi * (b - a);
    let mut f1 = direct_correlate_blocks(ctx, x1, code, &mut blocks);
    let mut f2 = direct_correlate_blocks(ctx, x2, code, &mut blocks);
    for _ in 0..16 {
        if f1 < f2 {
            a = x1;
            x1 = x2;
            f1 = f2;
            x2 = a + inv_phi * (b - a);
            f2 = direct_correlate_blocks(ctx, x2, code, &mut blocks);
        } else {
            b = x2;
            x2 = x1;
            f2 = f1;
            x1 = b - inv_phi * (b - a);
            f1 = direct_correlate_blocks(ctx, x1, code, &mut blocks);
        }
    }
    doppler = 0.5 * (a + b);

    // Step 3: Optional inter-block Costas phase-difference Doppler refinement
    // (immune to 180-degree LNAV data-bit flips via double-angle averaging).
    let p_env = direct_correlate_blocks(ctx, doppler, code, &mut blocks);
    if blocks.len() >= 2 {
        let dt_s = ((ctx.starts_ms[1] - ctx.starts_ms[0]) as f64) * 1e-3;
        if dt_s > 0.0 {
            let mut sum_sin2 = 0.0f64;
            let mut sum_cos2 = 0.0f64;
            for pair in blocks.windows(2) {
                let z0 = pair[0];
                let z1 = pair[1];
                let dot = z1.i * z0.i + z1.q * z0.q;
                let cross = z1.q * z0.i - z1.i * z0.q;
                let cos2 = dot * dot - cross * cross;
                let sin2 = 2.0 * dot * cross;
                sum_cos2 += cos2;
                sum_sin2 += sin2;
            }
            if sum_cos2 != 0.0 || sum_sin2 != 0.0 {
                let delta_phase = 0.5 * libm::atan2(sum_sin2, sum_cos2);
                let df = delta_phase / (TAU * dt_s);
                let max_unambiguous = 0.25 / dt_s;
                if df.abs() < 0.8 * max_unambiguous {
                    let candidate = doppler + df;
                    let p_cand = direct_correlate_blocks(ctx, candidate, code, &mut blocks);
                    if p_cand >= 0.90 * p_env {
                        doppler = candidate;
                    }
                }
            }
        }
    }

    // Step 4: Final narrow-correlator coherent E-P-L code-phase refinement at refined Doppler.
    for spacing in [0.25, 0.15, 0.15] {
        let delta = direct_epl_code_delta(ctx, doppler, code, spacing);
        code = wrap_code_phase(code + delta);
    }

    (doppler, code)
}
