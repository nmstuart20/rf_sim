//! Noncoherent pulse detection using the complex envelope magnitude.

/// Controls the initial detection threshold and edge search.
#[derive(Debug, Clone, Copy)]
pub struct DetectorConfig {
    /// Threshold in multiples of RMS noise magnitude (default 6).
    pub threshold_sigma: f64,
    /// Absolute threshold floor in sample units (default 0.00025).
    pub min_amplitude: f64,
    /// Maximum extrapolation of the search beyond each run boundary in seconds.
    pub max_edge_search_s: f64,
    /// Within one threshold run, a part whose peak is more than this many dB below
    /// the run's peak is the band-limited ringing of the strong pulse (seen when the
    /// threshold sits far below it, e.g. without noise), not a pulse (default 24).
    pub dynamic_range_db: f64,
}

impl Default for DetectorConfig {
    fn default() -> Self {
        Self {
            threshold_sigma: 6.0,
            min_amplitude: 2.5e-4,
            max_edge_search_s: 1e-6,
            dynamic_range_db: 24.0,
        }
    }
}

/// A detected pulse timed relative to sample zero.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pulse {
    /// Leading half-amplitude crossing, seconds.
    pub lead_s: f64,
    /// Trailing half-amplitude crossing, seconds.
    pub trail_s: f64,
    /// Mean magnitude of the peak plateau, in sample units.
    pub amplitude: f64,
    /// Amplitude relative to RMS noise, in dB (positive infinity at zero noise).
    pub snr_db: f64,
    /// Another pulse overlaps this one: a crossing of one is hidden by the other, or
    /// the magnitude between them never falls to half the weaker one's amplitude.
    pub overlapped: bool,
}

impl Pulse {
    /// Duration between half-amplitude crossings in seconds.
    pub fn width_s(&self) -> f64 {
        self.trail_s - self.lead_s
    }
}

/// Background noise inferred from the recording.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NoiseEstimate {
    /// RMS complex magnitude, with E[|n|²] = σ².
    pub sigma: f64,
}

fn power([i, q]: [f64; 2]) -> f64 {
    i * i + q * q
}

/// Estimate complex Gaussian noise from median power divided by ln(2).
/// Returns zero for an empty input. Assumes sparse pulse occupancy.
pub fn estimate_noise(samples: &[[f64; 2]]) -> NoiseEstimate {
    if samples.is_empty() {
        return NoiseEstimate { sigma: 0.0 };
    }
    let mut powers: Vec<_> = samples.iter().copied().map(power).collect();
    let mid = powers.len() / 2;
    let (lower, &mut upper, _) = powers.select_nth_unstable_by(mid, f64::total_cmp);
    let median = if samples.len().is_multiple_of(2) {
        (lower.iter().copied().max_by(f64::total_cmp).unwrap() + upper) / 2.0
    } else {
        upper
    };
    NoiseEstimate {
        sigma: (median / std::f64::consts::LN_2).sqrt(),
    }
}

/// Detect pulses in leading-edge order. Each half-amplitude crossing is interpolated
/// with the cubic through the four magnitude samples around it (linear at the ends of
/// the recording).
/// Isolated single samples and incomplete pulses at recording boundaries are discarded.
/// When touching pulses hide a weaker pulse's inner crossing, its time is
/// bounded by the adjacent stronger edge. Such pulses are flagged as overlapped.
pub fn detect(samples: &[[f64; 2]], sample_rate_hz: f64, cfg: &DetectorConfig) -> Vec<Pulse> {
    if !sample_rate_hz.is_finite() || sample_rate_hz <= 0.0 {
        return Vec::new();
    }
    let sigma = estimate_noise(samples).sigma;
    let threshold = (cfg.threshold_sigma * sigma).max(cfg.min_amplitude);
    let magnitudes: Vec<_> = samples.iter().copied().map(|x| power(x).sqrt()).collect();
    let mut pulses = Vec::new();
    let mut pending = Vec::new();
    let mut end = 0;
    while end < magnitudes.len() {
        if magnitudes[end] < threshold || !magnitudes[end].is_finite() {
            end += 1;
            continue;
        }
        let start = end;
        while end < magnitudes.len() && magnitudes[end] >= threshold && magnitudes[end].is_finite()
        {
            end += 1;
        }
        if end - start < 2 {
            continue;
        }
        let first = pulses.len();
        let mut hidden: Vec<(bool, bool)> = Vec::new();
        let run_peak = magnitudes[start..end].iter().copied().fold(0.0, f64::max);
        let floor = run_peak * libm::pow(10.0, -cfg.dynamic_range_db / 20.0);
        pending.push((start..end, f64::NEG_INFINITY..f64::INFINITY));
        // Explicit stack so long runs cannot exhaust the call stack.
        while let Some((run, limits)) = pending.pop() {
            let Some((lead, trail, amplitude)) = measure(
                &magnitudes,
                &run,
                &limits,
                cfg.max_edge_search_s * sample_rate_hz,
            ) else {
                continue;
            };
            let guard = 0.15e-6 * sample_rate_hz;
            let left = run.start..(lead - guard).ceil() as usize;
            let right = ((trail + guard).floor() as usize + 1)..run.end;
            for (remainder, bounds) in [(left, limits.start..lead), (right, trail..limits.end)] {
                if remainder.len() >= 2 && magnitudes[remainder.clone()].iter().any(|&m| m >= floor)
                {
                    pending.push((remainder, bounds));
                }
            }
            // A crossing hidden by an adjacent, stronger pulse: this pulse overlaps the
            // neighbour on that side.
            hidden.push((lead == limits.start, trail == limits.end));
            pulses.push(Pulse {
                lead_s: lead / sample_rate_hz,
                trail_s: trail / sample_rate_hz,
                amplitude,
                snr_db: if sigma == 0.0 {
                    f64::INFINITY
                } else {
                    20.0 * libm::log10(amplitude / sigma)
                },
                overlapped: false,
            });
        }
        // Pulses of one threshold run (at a low threshold, band-limited tails can join
        // pulses that are well apart) overlap only if the magnitude between them stays
        // at or above half the weaker one's amplitude, or one hid the other's crossing.
        // Each adjacent pair is judged on its own (hidden crossings between them, or
        // the valley between them), from flags that this loop does not change.
        let mut run: Vec<(Pulse, (bool, bool))> =
            pulses.drain(first..).zip(hidden.drain(..)).collect();
        run.sort_by(|a, b| a.0.lead_s.total_cmp(&b.0.lead_s));
        let mut overlaps = vec![false; run.len()];
        for k in 1..run.len() {
            let ((a, (_, a_trail_hidden)), (b, (b_lead_hidden, _))) = (run[k - 1], run[k]);
            let from = (a.trail_s * sample_rate_hz).floor().max(0.0) as usize;
            let to = ((b.lead_s * sample_rate_hz).ceil() as usize).min(magnitudes.len() - 1);
            let floor = magnitudes[from.min(to)..=to]
                .iter()
                .copied()
                .fold(f64::INFINITY, f64::min);
            if a_trail_hidden || b_lead_hidden || floor >= 0.5 * a.amplitude.min(b.amplitude) {
                overlaps[k - 1] = true;
                overlaps[k] = true;
            }
        }
        for ((mut p, _), o) in run.into_iter().zip(overlaps) {
            p.overlapped = o;
            pulses.push(p);
        }
    }
    pulses.sort_by(|a, b| a.lead_s.total_cmp(&b.lead_s));
    pulses
}

// Work in fractional samples until both crossings have been located.
fn measure(
    mag: &[f64],
    run: &std::ops::Range<usize>,
    limits: &std::ops::Range<f64>,
    extra: f64,
) -> Option<(f64, f64, f64)> {
    let peak = run.clone().max_by(|&a, &b| mag[a].total_cmp(&mag[b]))?;
    let cutoff = 0.9 * mag[peak];
    let mut sum = 0.0;
    let mut count = 0_usize;
    for &v in &mag[run.clone()] {
        if v >= cutoff {
            sum += v;
            count += 1;
        }
    }
    let amplitude = sum / count as f64;
    let half = amplitude / 2.0;
    let mut left = peak;
    while left > 0 && left as f64 > limits.start && mag[left - 1] >= half {
        left -= 1;
        if (left as f64) < run.start as f64 - extra {
            return None;
        }
    }
    let mut right = peak;
    while right + 1 < mag.len() && (right as f64) < limits.end && mag[right + 1] >= half {
        right += 1;
        if right as f64 > (run.end - 1) as f64 + extra {
            return None;
        }
    }
    let crossing = |i: usize| crossing(mag, i, half);
    // Do not time the weaker pulse from the far side of an already assigned peak.
    let lead = if (left as f64) <= limits.start {
        limits.start
    } else {
        crossing(left.checked_sub(1)?)
    };
    let trail = if right as f64 >= limits.end {
        limits.end
    } else if right + 1 < mag.len() {
        crossing(right)
    } else {
        return None;
    };
    (lead >= run.start as f64 - extra && trail <= (run.end - 1) as f64 + extra)
        .then_some((lead, trail, amplitude))
}

/// The fractional sample index in [i, i + 1] where the magnitude crosses `level`
/// (`mag[i]` and `mag[i + 1]` lie on either side of it). The magnitude between samples
/// is the cubic Lagrange interpolant through samples i − 1 … i + 2 (a band-limited edge
/// is smooth over a few samples, so the cubic removes most of the linear
/// interpolation's bias), solved by bisection; at the recording's ends the linear
/// interpolant is used.
fn crossing(mag: &[f64], i: usize, level: f64) -> f64 {
    let linear = i as f64 + (level - mag[i]) / (mag[i + 1] - mag[i]);
    if i == 0 || i + 2 >= mag.len() {
        return linear;
    }
    let (y0, y1, y2, y3) = (mag[i - 1], mag[i], mag[i + 1], mag[i + 2]);
    // Lagrange basis on nodes −1, 0, 1, 2 at x ∈ [0, 1].
    let cubic = |x: f64| {
        let a = -x * (x - 1.0) * (x - 2.0) / 6.0;
        let b = (x + 1.0) * (x - 1.0) * (x - 2.0) / 2.0;
        let c = -(x + 1.0) * x * (x - 2.0) / 2.0;
        let d = (x + 1.0) * x * (x - 1.0) / 6.0;
        a * y0 + b * y1 + c * y2 + d * y3 - level
    };
    let (mut lo, mut hi) = (0.0_f64, 1.0_f64);
    let f_lo = cubic(lo);
    if f_lo == 0.0 {
        return i as f64;
    }
    if f_lo.signum() == cubic(hi).signum() {
        return linear;
    }
    for _ in 0..48 {
        let mid = 0.5 * (lo + hi);
        if cubic(mid).signum() == f_lo.signum() {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    i as f64 + 0.5 * (lo + hi)
}
