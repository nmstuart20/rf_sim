//! Streaming GPS L1 C/A DLL/Costas-PLL tracking loop, bit synchronization,
//! C/N0 estimation, and lock detection.

use super::acq::Acquisition;
use super::ca::{CA_CODE_LEN, ca_code_bpsk};
use super::{CA_CHIP_RATE_HZ, Iq, L1_HZ};
use core::f64::consts::TAU;

/// Default sample-buffer block size for streaming IQ reads (65,536 samples ≈ 16 ms at 4 MS/s).
const STREAM_CHUNK_LEN: usize = 65_536;

/// Configuration for [`track`].
#[derive(Clone, Copy, Debug)]
pub struct TrackOptions {
    /// Nominal carrier frequency offset from baseband DC in Hz (normally `0.0`).
    pub center_offset_hz: f64,
    /// Third-order Costas PLL single-sided noise bandwidth in Hz (default `15.0`).
    pub pll_bw_hz: f64,
    /// Carrier-aided first-order DLL single-sided noise bandwidth in Hz (default `1.5`).
    pub dll_bw_hz: f64,
    /// Early-to-late correlator spacing in chips (must be in `(0, 1]`; default `0.5`, i.e. ±0.25 chip).
    pub dll_spacing_chips: f64,
    /// Duration of the initial FLL-assisted pull-in phase in milliseconds (default `150`).
    pub pull_in_ms: usize,
    /// Grace period in milliseconds after tracking starts before loss-of-lock can be declared (default `500`).
    pub lock_grace_ms: usize,
    /// Optional maximum number of 1 ms code epochs to track (`None` = track until IQ source ends).
    pub max_epochs: Option<usize>,
}

impl Default for TrackOptions {
    fn default() -> Self {
        Self {
            center_offset_hz: 0.0,
            pll_bw_hz: 15.0,
            dll_bw_hz: 1.5,
            dll_spacing_chips: 0.5,
            pull_in_ms: 150,
            lock_grace_ms: 500,
            max_epochs: None,
        }
    }
}

/// Per-epoch (1 ms C/A code period) tracking output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrackEpoch {
    /// Prompt correlator output (sample-averaged complex baseband amplitude) for this 1 ms epoch.
    pub prompt: Iq,
    /// Fractional sample index where this 1 ms code period (chip 0) begins.
    pub start_sample: f64,
    /// Tracked carrier Doppler frequency relative to `center_offset_hz`, in Hz.
    pub doppler_hz: f64,
    /// Accumulated carrier Doppler phase in cycles at `start_sample` (starts at `0.0` at epoch 0).
    ///
    /// Integrates `doppler_hz` (excluding any fixed `center_offset_hz`) continuously across epochs.
    pub carrier_phase_cycles: f64,
    /// Whether the tracking loop was declared in lock at this epoch.
    pub locked: bool,
}

/// Complete output of [`track`].
#[derive(Clone, Debug)]
pub struct Track {
    /// Tracked PRN number (`1..=32`).
    pub prn: u8,
    /// Sample rate in Hz.
    pub fs_hz: f64,
    /// Per-1 ms tracking history.
    pub epochs: Vec<TrackEpoch>,
    /// Epoch index (in `0..20`) where `bits[0]` begins, if bit synchronization succeeded.
    pub first_bit_epoch: Option<usize>,
    /// Hard 50 bit/s LNAV bit decisions (`0` or `1`), one per 20 ms starting at `first_bit_epoch`.
    ///
    /// Because a Costas PLL has a 180-degree phase ambiguity, the entire bitstream may be
    /// inverted (`0 <-> 1`); [`super::decode`] resolves polarity automatically.
    pub bits: Vec<u8>,
    /// Estimated carrier-to-noise density ratio (C/N0) in dB-Hz, computed via the
    /// narrowband-to-wideband power ratio (NWPR) over bit-aligned 20 ms intervals.
    pub cn0_db_hz: f64,
    /// `true` if lock was lost after the initial grace period (or never established).
    pub lock_lost: bool,
    /// First epoch index at which loss of lock was declared, if any.
    pub loss_of_lock_epoch: Option<usize>,
}

/// Reusable streaming buffer backed by a user-supplied block reader closure.
struct StreamReader<F> {
    source: F,
    buf: Vec<Iq>,
    /// Global sample index of `buf[0]`.
    buf_start: u64,
    /// Number of valid samples currently in `buf[0..buf_len]`.
    buf_len: usize,
    eof: bool,
}

impl<F> StreamReader<F>
where
    F: FnMut(u64, &mut [Iq]) -> usize,
{
    fn new(source: F, chunk_len: usize) -> Self {
        Self {
            source,
            buf: vec![Iq::default(); chunk_len.max(4096)],
            buf_start: 0,
            buf_len: 0,
            eof: false,
        }
    }

    /// Ensure `[start, end)` is resident in `self.buf`, returning the slice if available.
    fn slice(&mut self, start: u64, end: u64) -> Option<&[Iq]> {
        if end <= start {
            return Some(&[]);
        }
        let needed = (end - start) as usize;
        if needed > self.buf.len() {
            self.buf.resize(needed + 4096, Iq::default());
        }

        // Fast path: already completely inside the buffer.
        let buf_end = self.buf_start + (self.buf_len as u64);
        if start >= self.buf_start && end <= buf_end {
            let off = (start - self.buf_start) as usize;
            return Some(&self.buf[off..off + needed]);
        }

        if self.eof {
            return None;
        }

        // Retain any overlapping tail before refilling from `source`.
        if start >= self.buf_start && start < buf_end {
            let keep_off = (start - self.buf_start) as usize;
            let keep_len = self.buf_len - keep_off;
            self.buf.copy_within(keep_off..self.buf_len, 0);
            self.buf_start = start;
            self.buf_len = keep_len;
        } else {
            self.buf_start = start;
            self.buf_len = 0;
        }

        while self.buf_len < needed {
            let next_sample = self.buf_start + (self.buf_len as u64);
            let got = (self.source)(next_sample, &mut self.buf[self.buf_len..]);
            if got == 0 {
                self.eof = true;
                return None;
            }
            self.buf_len += got;
        }

        Some(&self.buf[..needed])
    }
}

/// Track a GPS L1 C/A signal using a streaming IQ source.
///
/// `iq_source` is called as `iq_source(first_sample, out_slice) -> samples_written`,
/// where `0` signals end-of-stream. The loop runs an FLL-assisted pull-in followed by
/// a 3rd-order Butterworth Costas PLL (zero steady-state phase error under constant
/// Doppler rate) and a carrier-aided narrow-correlator DLL.
pub fn track<F>(iq_source: F, fs_hz: f64, acq: &Acquisition, opts: &TrackOptions) -> Track
where
    F: FnMut(u64, &mut [Iq]) -> usize,
{
    let empty = Track {
        prn: acq.prn,
        fs_hz,
        epochs: Vec::new(),
        first_bit_epoch: None,
        bits: Vec::new(),
        cn0_db_hz: f64::NEG_INFINITY,
        lock_lost: true,
        loss_of_lock_epoch: Some(0),
    };
    let Some(ca_bpsk) = ca_code_bpsk(acq.prn) else {
        return empty;
    };
    if fs_hz <= 0.0 || !fs_hz.is_finite() {
        return empty;
    }

    // Extended code table with wrap-around padding at index 0 (= chip 1022) and
    // index 1024 (= chip 0) so Early/Prompt/Late indexing has no modulo or branch.
    let mut code_ext = [0.0f64; CA_CODE_LEN + 2];
    code_ext[0] = ca_bpsk[CA_CODE_LEN - 1];
    code_ext[1..=CA_CODE_LEN].copy_from_slice(&ca_bpsk);
    code_ext[CA_CODE_LEN + 1] = ca_bpsk[0];

    let half_spacing = (0.5 * opts.dll_spacing_chips).clamp(0.05, 0.5);
    let dll_gain = 4.0 * opts.dll_bw_hz.max(0.1);

    // 3rd-order Butterworth PLL: H(s) = (2 w0 s^2 + 2 w0^2 s + w0^3) / (s^3 + 2 w0 s^2 + 2 w0^2 s + w0^3)
    // Single-sided noise bandwidth Bn = (5/6) * w0 => w0 = 1.2 * Bn.
    let pll_w0 = 1.2 * opts.pll_bw_hz.max(1.0);
    let pll_w0_sq = pll_w0 * pll_w0;
    let pll_w0_cu = pll_w0_sq * pll_w0;
    let fll_gain = 4.0 * 10.0; // ~10 Hz FLL bandwidth during pull-in

    // Initialize code epoch start from acquisition code phase at sample 0.
    let init_doppler = acq.doppler_hz;
    let init_code_rate = CA_CHIP_RATE_HZ * (1.0 + init_doppler / L1_HZ);
    let mut rem_chips = (CA_CODE_LEN as f64) - libm::fmod(acq.code_phase_chips, CA_CODE_LEN as f64);
    if rem_chips >= CA_CODE_LEN as f64 {
        rem_chips -= CA_CODE_LEN as f64;
    }
    if rem_chips < 0.0 {
        rem_chips += CA_CODE_LEN as f64;
    }
    let mut epoch_start_sample = rem_chips * fs_hz / init_code_rate;

    // Loop filter states.
    let mut pll_acc = 0.0f64; // Hz/s
    let mut pll_vel = init_doppler; // Hz
    let mut carrier_doppler_hz = init_doppler;
    let mut dll_rate_corr_chips_s = 0.0f64;

    // Continuous carrier phase states (cycles).
    let mut baseband_phase_cycles = 0.0f64;
    let mut doppler_phase_cycles = 0.0f64;

    // Previous prompt for FLL discriminator during pull-in.
    let mut prev_prompt: Option<Iq> = None;

    // Lock detector state (smoothed cos(2*dphi), weighted by power).
    let mut lock_nbd_avg = 0.0f64;
    let mut lock_nbp_avg = 0.0f64;
    let mut unlock_streak = 0usize;
    let mut lock_lost = false;
    let mut loss_of_lock_epoch: Option<usize> = None;
    // 20-ms running accumulators for lock indicator.
    let mut win_nbd = 0.0f64;
    let mut win_wbp = 0.0f64;
    let mut win_count = 0usize;
    let mut lock_init = false;

    let chunk_len = STREAM_CHUNK_LEN.max((fs_hz * 0.01) as usize);
    let mut reader = StreamReader::new(iq_source, chunk_len);
    let mut epochs: Vec<TrackEpoch> = Vec::new();
    let max_epochs = opts.max_epochs.unwrap_or(usize::MAX);

    let inv_fs = 1.0 / fs_hz;

    while epochs.len() < max_epochs {
        let code_rate_hz =
            CA_CHIP_RATE_HZ * (1.0 + carrier_doppler_hz / L1_HZ) + dll_rate_corr_chips_s;
        let code_step = code_rate_hz * inv_fs;
        let epoch_samples_f = (CA_CODE_LEN as f64) / code_step;
        let next_epoch_start = epoch_start_sample + epoch_samples_f;
        let dt_s = epoch_samples_f * inv_fs;

        let n0 = libm::ceil(epoch_start_sample) as u64;
        let n1 = libm::ceil(next_epoch_start) as u64;

        let Some(samples) = reader.slice(n0, n1) else {
            break;
        };
        if samples.is_empty() {
            break;
        }

        // Carrier NCO setup for this 1 ms epoch.
        let total_freq_hz = opts.center_offset_hz + carrier_doppler_hz;
        let frac_offset_samples = (n0 as f64) - epoch_start_sample;
        let start_phase_cyc = baseband_phase_cycles + total_freq_hz * frac_offset_samples * inv_fs;
        let phase_frac = start_phase_cyc - libm::floor(start_phase_cyc);
        let (sin0, cos0) = libm::sincos(-TAU * phase_frac);
        let (dsin, dcos) = libm::sincos(-TAU * total_freq_hz * inv_fs);

        let mut cr = cos0;
        let mut ci = sin0;
        let mut code_ph = frac_offset_samples * code_step;

        let mut ie = 0.0f64;
        let mut qe = 0.0f64;
        let mut ip = 0.0f64;
        let mut qp = 0.0f64;
        let mut il = 0.0f64;
        let mut ql = 0.0f64;

        let e_off = 1.0 + half_spacing;
        let l_off = 1.0 - half_spacing;

        for &s in samples {
            let bi = s.i * cr - s.q * ci;
            let bq = s.i * ci + s.q * cr;

            let ph = if code_ph < CA_CODE_LEN as f64 {
                code_ph
            } else {
                (CA_CODE_LEN as f64) - 1e-9
            };
            let p_chip = code_ext[(ph + 1.0) as usize];
            let e_chip = code_ext[(ph + e_off) as usize];
            let l_chip = code_ext[(ph + l_off) as usize];

            ip += bi * p_chip;
            qp += bq * p_chip;
            ie += bi * e_chip;
            qe += bq * e_chip;
            il += bi * l_chip;
            ql += bq * l_chip;

            let nr = cr * dcos - ci * dsin;
            let ni = cr * dsin + ci * dcos;
            cr = nr;
            ci = ni;
            code_ph += code_step;
        }

        let inv_n = 1.0 / (samples.len() as f64);
        let prompt = Iq {
            i: ip * inv_n,
            q: qp * inv_n,
        };

        // Update lock detector over 20 ms windows.
        // Squared per epoch: the windows are not aligned to data bits, and a bit edge
        // inside a coherent sum would cancel it.
        win_nbd += prompt.i * prompt.i - prompt.q * prompt.q;
        win_wbp += prompt.i * prompt.i + prompt.q * prompt.q;
        win_count += 1;
        if win_count == 20 {
            let alpha = 0.2;
            if !lock_init {
                lock_nbd_avg = win_nbd;
                lock_nbp_avg = win_wbp;
                lock_init = true;
            } else {
                lock_nbd_avg = (1.0 - alpha) * lock_nbd_avg + alpha * win_nbd;
                lock_nbp_avg = (1.0 - alpha) * lock_nbp_avg + alpha * win_wbp;
            }
            win_nbd = 0.0;
            win_wbp = 0.0;
            win_count = 0;
        }

        let epoch_idx = epochs.len();
        let phase_lock_metric = if lock_nbp_avg > 0.0 {
            lock_nbd_avg / lock_nbp_avg
        } else {
            0.0
        };
        // The metric is SNR/(SNR + 1) over 1 ms when phase-locked: 0.76 at 35 dB-Hz, and
        // 0 without a signal.
        let is_locked = if epoch_idx < opts.lock_grace_ms {
            true
        } else {
            phase_lock_metric > 0.35
        };

        if epoch_idx >= opts.lock_grace_ms {
            if !is_locked {
                unlock_streak += 1;
                if unlock_streak >= 300 && !lock_lost {
                    lock_lost = true;
                    loss_of_lock_epoch = Some(epoch_idx);
                }
            } else {
                unlock_streak = 0;
            }
        }

        epochs.push(TrackEpoch {
            prompt,
            start_sample: epoch_start_sample,
            doppler_hz: carrier_doppler_hz,
            carrier_phase_cycles: doppler_phase_cycles,
            locked: is_locked && !lock_lost,
        });

        // Advance continuous carrier phase and code epoch boundary to the end of this epoch.
        baseband_phase_cycles += total_freq_hz * dt_s;
        doppler_phase_cycles += carrier_doppler_hz * dt_s;
        epoch_start_sample = next_epoch_start;

        // --- Discriminators & loop filter updates for the NEXT epoch ---

        // DLL: noncoherent Early-Minus-Late Envelope discriminator (in chips).
        let e_mag = (ie * ie + qe * qe).sqrt();
        let l_mag = (il * il + ql * ql).sqrt();
        let code_err_chips = if e_mag + l_mag > 0.0 {
            (1.0 - half_spacing) * (e_mag - l_mag) / (e_mag + l_mag)
        } else {
            0.0
        };
        dll_rate_corr_chips_s = dll_gain * code_err_chips;

        // PLL: 2-quadrant Costas discriminator `atan(Q_P / I_P) / (2*pi)` in cycles.
        let phase_err_cyc = if ip != 0.0 {
            libm::atan(qp / ip) / TAU
        } else if qp != 0.0 {
            if qp > 0.0 { 0.25 } else { -0.25 }
        } else {
            0.0
        };

        if epoch_idx < opts.pull_in_ms {
            // FLL-assisted 2nd-order PLL pull-in.
            let mut df_fll = 0.0f64;
            if let Some(prev) = prev_prompt {
                let dot = prompt.i * prev.i + prompt.q * prev.q;
                let cross = prompt.q * prev.i - prompt.i * prev.q;
                let cos2 = dot * dot - cross * cross;
                let sin2 = 2.0 * dot * cross;
                if cos2 != 0.0 || sin2 != 0.0 {
                    df_fll = (0.5 * libm::atan2(sin2, cos2)) / (TAU * dt_s);
                }
            }
            // Pull-in velocity state updated by FLL + integral PLL.
            pll_vel += (fll_gain * df_fll + 2.0 * pll_w0_sq * phase_err_cyc) * dt_s;
            carrier_doppler_hz = pll_vel + 2.0 * pll_w0 * phase_err_cyc;
        } else {
            // Pure 3rd-order Butterworth Costas PLL (zero steady-state phase error on Doppler rate).
            let acc_new = pll_acc + pll_w0_cu * phase_err_cyc * dt_s;
            let vel_new =
                pll_vel + (2.0 * pll_w0_sq * phase_err_cyc + 0.5 * (pll_acc + acc_new)) * dt_s;
            pll_acc = acc_new;
            pll_vel = vel_new;
            carrier_doppler_hz = pll_vel + 2.0 * pll_w0 * phase_err_cyc;
        }

        prev_prompt = Some(prompt);
    }

    // If tracking ended before lock_grace_ms, evaluate whether lock was actually achieved.
    if epochs.len() < opts.lock_grace_ms && lock_init {
        let phase_lock_metric = if lock_nbp_avg > 0.0 {
            lock_nbd_avg / lock_nbp_avg
        } else {
            0.0
        };
        if phase_lock_metric <= 0.35 {
            lock_lost = true;
            loss_of_lock_epoch = Some(epochs.len().saturating_sub(1));
        }
    }

    // Bit synchronization (maximum-likelihood 20 ms coherent energy alignment).
    let (first_bit_epoch, bits, cn0_db_hz) = sync_bits_and_cn0(&epochs, opts.pull_in_ms);

    Track {
        prn: acq.prn,
        fs_hz,
        epochs,
        first_bit_epoch,
        bits,
        cn0_db_hz,
        lock_lost,
        loss_of_lock_epoch,
    }
}

/// Find the 20 ms nav-data bit boundary maximizing coherent 20 ms prompt energy,
/// extract 50 bit/s hard decisions, and compute the bit-aligned NWPR C/N0 estimate.
fn sync_bits_and_cn0(epochs: &[TrackEpoch], pull_in_ms: usize) -> (Option<usize>, Vec<u8>, f64) {
    if epochs.len() < 40 {
        return (None, Vec::new(), f64::NEG_INFINITY);
    }

    // Score each candidate offset in 0..20 over the post-pull-in locked portion.
    let eval_start = if epochs.len() > pull_in_ms + 40 {
        pull_in_ms
    } else {
        0
    };

    let mut best_offset = 0usize;
    let mut best_energy = -1.0f64;

    for offset in 0..20 {
        // First index >= eval_start congruent to `offset` mod 20.
        let mut idx = eval_start + ((20 + offset - (eval_start % 20)) % 20);
        let mut energy = 0.0f64;
        while idx + 20 <= epochs.len() {
            let mut sum_i = 0.0f64;
            for ep in &epochs[idx..idx + 20] {
                sum_i += ep.prompt.i;
            }
            energy += sum_i.abs();
            idx += 20;
        }
        if energy > best_energy {
            best_energy = energy;
            best_offset = offset;
        }
    }

    // Extract hard bits starting from `best_offset` across the entire track.
    let mut bits = Vec::with_capacity((epochs.len() - best_offset) / 20);
    let mut np_sum = 0.0f64;
    let mut np_count = 0usize;

    let mut idx = best_offset;
    while idx + 20 <= epochs.len() {
        let mut sum_i = 0.0f64;
        let mut sum_q = 0.0f64;
        let mut wbp = 0.0f64;
        let mut all_locked = true;
        for ep in &epochs[idx..idx + 20] {
            sum_i += ep.prompt.i;
            sum_q += ep.prompt.q;
            wbp += ep.prompt.i * ep.prompt.i + ep.prompt.q * ep.prompt.q;
            if !ep.locked {
                all_locked = false;
            }
        }
        // BPSK convention: chip 0 / bit 0 -> +1, chip 1 / bit 1 -> -1.
        bits.push(if sum_i >= 0.0 { 0 } else { 1 });

        if idx >= eval_start && all_locked && wbp > 0.0 {
            let nbp = sum_i * sum_i + sum_q * sum_q;
            np_sum += nbp / wbp;
            np_count += 1;
        }
        idx += 20;
    }

    let cn0_db_hz = if np_count > 0 {
        let mu_np = np_sum / (np_count as f64);
        if mu_np > 1.0 && mu_np < 20.0 {
            let cn0_hz = 1000.0 * (mu_np - 1.0) / (20.0 - mu_np);
            10.0 * libm::log10(cn0_hz)
        } else if mu_np >= 20.0 {
            // Virtually noiseless signal.
            100.0
        } else {
            f64::NEG_INFINITY
        }
    } else {
        f64::NEG_INFINITY
    };

    (Some(best_offset), bits, cn0_db_hz)
}
