//! Perturbed sampling oscillators, the clock maps they drive, and timestamp clocks
//! (contracts §3).
//!
//! # Model
//!
//! A receiver has one sampling oscillator, shared by all of its channels. Its state is
//! *oscillator time* θ: the time the receiver's sample clock has counted, in nominal
//! seconds (Q64.64 picoseconds here). Channel `c` takes sample `n` when θ reaches the
//! exact nominal grid point `θ_c(n) = o_c + n / F_c`, where `o_c` is the channel's own
//! sampling offset and `F_c` its nominal rate. The oscillator maps θ to truth time:
//!
//! ```text
//! t(θ) = offset + θ − e(θ)
//! ```
//!
//! `e(θ)` is the time the oscillator has *gained* by oscillator time θ. A positive
//! fractional frequency error `y` makes the clock fast: it reaches each grid point
//! early, so samples come `y` seconds earlier per second of oscillator time. The
//! derivative is `dt/dθ = 1 − y(θ)`, and every model keeps `|y| < 2⁻⁹` (about
//! 1953 ppm), so `t(θ)` is strictly increasing.
//!
//! Two forms of `e`:
//!
//! - **Deterministic** ([`OscillatorParams`] without a random process): constant
//!   frequency error `y₀` plus linear drift (aging) `D`, so `y(θ) = y₀ + D·θ` and
//!   `e(θ) = y₀·θ + ½·D·θ²`, evaluated in closed form in integer arithmetic.
//! - **Stochastic** (random-walk FM or a GPSDO): the frequency is held constant over
//!   each update interval `h`, so `e` is piecewise linear with knots at `θ_k = k·h`.
//!   The knot table is integrated once, in order, on the control plane, for the whole
//!   span of the run, then frozen. Every evaluation reads only the frozen table, so it
//!   never depends on block boundaries, partitioning or which device asks.
//!
//! Channels at different rates evaluate the same `e` at their own exact θ, so a shared
//! physical instant has one error for every channel (coherence).
//!
//! # Numeric representation
//!
//! - θ and `e` are Q64.64 picoseconds (`i128`), like [`AcqInstant`].
//! - Frequencies are `i64` in units of 2⁻⁶⁴ (`y·2⁶⁴`, resolution 5.4·10⁻²⁰).
//! - Drift is `i64` in units of 2⁻¹⁰⁴ per picosecond (1 ppb/day ≈ 2.35·10⁵ units).
//! - Products go through [`mul_shr_floor`] (256-bit intermediate, floor), so every
//!   result is a deterministic integer function of the parameters.
//!
//! The f64 process update (random walk and GPSDO loop) runs on the control plane in a
//! fixed operation order with separate multiplies and adds; only its rounded integer
//! output (`y_k·2⁶⁴`) enters the table.

use std::sync::Arc;

use sha2::{Digest, Sha256};

use crate::{
    AcqInstant, ChannelTimebase, ClockMap, ClockMapId, IdealClockMap, NoiseStream, Phase,
    ReportedTime, SampleIndex, StreamId, StreamKind, TimeError, TimestampClock, TruthTime,
};

/// Largest accepted |y|·2⁶⁴: |y| < 2⁻⁹ ≈ 1953 ppm keeps `t(θ)` strictly increasing
/// and every product within [`mul_shr_floor`]'s range.
pub const MAX_FREQUENCY_ERROR_Q64: i64 = 1 << 55;

/// Longest update interval of a stochastic oscillator: just under 2⁴⁰ ps (≈ 1.1 s),
/// so `y·(θ − θ_k)` fits the 256-bit product with room to spare.
pub const MAX_UPDATE_INTERVAL_PS: i64 = 1_000_000_000_000;

/// Shortest update interval of a stochastic oscillator (1 µs).
pub const MIN_UPDATE_INTERVAL_PS: i64 = 1_000_000;

/// Most knots a stochastic oscillator may hold (2²², 96 MiB at most; 116 h at 100 ms).
pub const MAX_KNOTS: u64 = 1 << 22;

/// GPSDO loop damping ζ (critically damped second order: 1/√2).
pub const GPSDO_DAMPING: f64 = core::f64::consts::FRAC_1_SQRT_2;

const PS_PER_S: f64 = 1e12;
const TWO_64: f64 = 18_446_744_073_709_551_616.0;

/// `floor(a·b / 2^shift)` with a 256-bit intermediate product, or `None` if the result
/// does not fit in i128. Exact for every input.
pub fn mul_shr_floor(a: i128, b: i128, shift: u32) -> Option<i128> {
    assert!(shift < 256, "shift must be below 256");
    let negative = (a < 0) != (b < 0);
    let (hi, lo) = mul_u128_wide(a.unsigned_abs(), b.unsigned_abs());
    // Magnitude >> shift, remembering whether any discarded bit was set.
    let (q_hi, q_lo, inexact) = if shift == 0 {
        (hi, lo, false)
    } else if shift < 128 {
        let mask = (1_u128 << shift) - 1;
        (
            hi >> shift,
            (lo >> shift) | (hi << (128 - shift)),
            lo & mask != 0,
        )
    } else {
        let s = shift - 128;
        let mask = if s == 0 { 0 } else { (1_u128 << s) - 1 };
        (0, hi >> s, lo != 0 || hi & mask != 0)
    };
    if q_hi != 0 {
        return None;
    }
    if !negative {
        return i128::try_from(q_lo).ok();
    }
    // Floor of a negative quotient rounds the magnitude up.
    let m = q_lo.checked_add(u128::from(inexact))?;
    if m <= i128::MAX as u128 {
        Some(-(m as i128))
    } else if m == 1_u128 << 127 {
        Some(i128::MIN)
    } else {
        None
    }
}

/// The full 256-bit product `a·b` as (high, low) 128-bit halves.
fn mul_u128_wide(a: u128, b: u128) -> (u128, u128) {
    const M: u128 = u64::MAX as u128;
    let (a1, a0) = (a >> 64, a & M);
    let (b1, b0) = (b >> 64, b & M);
    let p00 = a0 * b0;
    let p01 = a0 * b1;
    let p10 = a1 * b0;
    let p11 = a1 * b1;
    // Each term is below 2⁶⁴, so the sum is below 3·2⁶⁴.
    let mid = (p00 >> 64) + (p01 & M) + (p10 & M);
    let lo = (p00 & M) | (mid << 64);
    let hi = p11 + (p01 >> 64) + (p10 >> 64) + (mid >> 64);
    (hi, lo)
}

/// `y·2⁶⁴` for a fractional frequency error of `ppm` parts per million, rounded to
/// nearest, or `None` if not finite or |y| ≥ 2⁻⁹.
pub fn frequency_q64_from_ppm(ppm: f64) -> Option<i64> {
    let v = libm::round(ppm * 1e-6 * TWO_64);
    (v.is_finite() && v.abs() < MAX_FREQUENCY_ERROR_Q64 as f64).then_some(v as i64)
}

/// Drift in units of 2⁻¹⁰⁴ per picosecond for `ppb_per_day` parts per billion per day,
/// rounded to nearest, or `None` if not finite or out of the i64 range.
pub fn drift_q104_from_ppb_per_day(ppb_per_day: f64) -> Option<i64> {
    // 2¹⁰⁴ / (86400 s · 10¹² ps/s) per (1/ps), times 10⁻⁹ per ppb.
    let two_104 = TWO_64 * 1_099_511_627_776.0;
    let v = libm::round(ppb_per_day * 1e-9 / 86_400.0 / PS_PER_S * two_104);
    (v.is_finite() && v.abs() < 9.0e18).then_some(v as i64)
}

/// Error building an oscillator.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OscillatorError(pub String);

impl std::fmt::Display for OscillatorError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for OscillatorError {}

/// A GPSDO discipline: a second-order type-2 loop that steers the oscillator's
/// frequency toward GPS time from noisy PPS measurements (contracts §3.1).
///
/// At each update `k` the loop measures `m_k = e_k + σ_pps·g_k` (seconds, `g_k` unit
/// Gaussian from Philox), accumulates `I_k = I_{k−1} + m_k·h` and sets the steering
/// `s_k = −(K_p·m_k + K_i·I_k)` with `K_p = 2ζ/τ`, `K_i = 1/τ²`, ζ = [`GPSDO_DAMPING`].
/// The loop starts locked: `I_{−1} = y_free,0 / K_i`, so `s_0 ≈ −y_free,0`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct GpsdoParams {
    /// Loop time constant τ = 1/ω_n, ps. At least 20 update intervals.
    pub time_constant_ps: i64,
    /// RMS PPS measurement noise per update, ps.
    pub pps_noise_ps: i64,
}

/// Parameters of a sampling oscillator (contracts §3.1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OscillatorParams {
    /// Truth time at oscillator time 0, ps (the receiver's sampling epoch).
    pub offset_ps: i64,
    /// Fractional frequency error at θ = 0, `y₀·2⁶⁴`.
    pub frequency_error_q64: i64,
    /// Linear frequency drift (aging), `dy/dθ` in units of 2⁻¹⁰⁴ per ps.
    pub drift_q104_per_ps: i64,
    /// Random-walk FM: the free-running frequency changes by `σ·√h` (h in seconds,
    /// unit Gaussian) at each update. 0 disables it.
    pub random_walk_per_sqrt_s: f64,
    /// Optional GPSDO discipline.
    pub gpsdo: Option<GpsdoParams>,
    /// Update interval `h` of the stochastic process, ps.
    pub update_interval_ps: i64,
    /// Scenario seed (Philox key).
    pub seed: u64,
    /// Receiver entity id (Philox key).
    pub entity: u32,
}

impl OscillatorParams {
    /// An ideal oscillator at `offset_ps`: no frequency error, drift or process.
    pub fn ideal(offset_ps: i64) -> Self {
        Self {
            offset_ps,
            frequency_error_q64: 0,
            drift_q104_per_ps: 0,
            random_walk_per_sqrt_s: 0.0,
            gpsdo: None,
            update_interval_ps: 100_000_000_000,
            seed: 0,
            entity: 0,
        }
    }

    /// Whether the oscillator needs the stochastic knot table.
    pub fn is_stochastic(&self) -> bool {
        self.random_walk_per_sqrt_s != 0.0 || self.gpsdo.is_some()
    }
}

/// One knot of a stochastic oscillator: the gained time at `θ_k` and the frequency
/// held until the next knot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Knot {
    e: i128,
    y: i64,
}

#[derive(Clone, Debug)]
enum Model {
    Deterministic {
        /// `y₀·2¹⁰⁴`.
        y0_q104: i128,
        drift: i128,
    },
    Table {
        h: i64,
        knots: Arc<[Knot]>,
    },
}

/// A receiver's sampling oscillator: the map from oscillator time to truth time.
#[derive(Clone, Debug)]
pub struct Oscillator {
    params: OscillatorParams,
    model: Model,
    span_ps: i64,
    id: ClockMapId,
}

impl Oscillator {
    /// Domain tag of the identity encoding.
    const ID_TAG: &'static [u8] = b"iqsim.oscillator.v1\0";

    /// Builds the oscillator for oscillator times `[0, span_ps]`. Deterministic models
    /// are valid wherever |y| stays below 2⁻⁹ (checked over the span); stochastic
    /// ones integrate their table over the span and refuse to evaluate past it.
    pub fn new(params: OscillatorParams, span_ps: i64) -> Result<Self, OscillatorError> {
        let err = |m: String| Err(OscillatorError(m));
        if span_ps < 0 {
            return err("oscillator span must not be negative".into());
        }
        if params.frequency_error_q64.unsigned_abs() >= MAX_FREQUENCY_ERROR_Q64 as u64 {
            return err("oscillator frequency error must be below 1953 ppm (2^-9)".into());
        }
        let y0_q104 = i128::from(params.frequency_error_q64) << 40;
        let drift = i128::from(params.drift_q104_per_ps);
        // |y(θ)| over the span, in 2⁻¹⁰⁴ units.
        let worst = y0_q104.abs() + drift.abs() * i128::from(span_ps);
        if worst >= i128::from(MAX_FREQUENCY_ERROR_Q64) << 40 {
            return err(format!(
                "oscillator frequency error plus drift over {span_ps} ps exceeds 1953 ppm (2^-9)"
            ));
        }
        let model = if params.is_stochastic() {
            Self::integrate(&params, span_ps)?
        } else {
            Model::Deterministic { y0_q104, drift }
        };
        let id = Self::identity(&params, span_ps, &model);
        Ok(Self {
            params,
            model,
            span_ps,
            id,
        })
    }

    /// The parameters.
    pub fn params(&self) -> &OscillatorParams {
        &self.params
    }

    /// Stable identity of the model, its parameters and (for a stochastic model) its
    /// frozen table.
    pub fn id(&self) -> ClockMapId {
        self.id
    }

    /// The oscillator-time span `[0, span]` it was built for, ps.
    pub fn span_ps(&self) -> i64 {
        self.span_ps
    }

    /// Bounds on the gained time `e(θ)` over `[0, span]`, whole picoseconds (floor of
    /// the smallest, ceiling of the largest, widened by 1 ps). Sizes latency budgets
    /// and trajectory margins.
    pub fn time_error_range_ps(&self) -> (i64, i64) {
        let ps = |q: i128| -> f64 { q as f64 / TWO_64 };
        let mut lo = 0.0_f64;
        let mut hi = 0.0_f64;
        let mut take = |v: f64| {
            lo = lo.min(v);
            hi = hi.max(v);
        };
        match &self.model {
            Model::Deterministic { y0_q104, drift } => {
                let two_104 = TWO_64 * 1_099_511_627_776.0;
                let y0 = *y0_q104 as f64 / two_104;
                let d = *drift as f64 / two_104; // per ps
                let span = self.span_ps as f64;
                take(y0 * span + 0.5 * d * span * span);
                if d != 0.0 {
                    let vertex = -y0 / d;
                    if vertex > 0.0 && vertex < span {
                        take(y0 * vertex + 0.5 * d * vertex * vertex);
                    }
                }
            }
            Model::Table { knots, .. } => {
                for k in knots.iter() {
                    take(ps(k.e));
                }
            }
        }
        (libm::floor(lo) as i64 - 1, libm::ceil(hi) as i64 + 1)
    }

    /// Number of knots of a stochastic model (0 for a deterministic one).
    pub fn knot_count(&self) -> usize {
        match &self.model {
            Model::Deterministic { .. } => 0,
            Model::Table { knots, .. } => knots.len(),
        }
    }

    fn identity(params: &OscillatorParams, span_ps: i64, model: &Model) -> ClockMapId {
        let mut h = Sha256::new();
        h.update(Self::ID_TAG);
        h.update(params.offset_ps.to_le_bytes());
        h.update(params.frequency_error_q64.to_le_bytes());
        h.update(params.drift_q104_per_ps.to_le_bytes());
        if let Model::Table { h: interval, knots } = model {
            h.update(b"table\0");
            h.update(interval.to_le_bytes());
            h.update((knots.len() as u64).to_le_bytes());
            for k in knots.iter() {
                h.update(k.e.to_le_bytes());
                h.update(k.y.to_le_bytes());
            }
        } else {
            h.update(b"deterministic\0");
        }
        h.update(span_ps.to_le_bytes());
        ClockMapId(h.finalize().into())
    }

    /// Integrates the stochastic process over `[0, span]` (module docs, [`GpsdoParams`]).
    fn integrate(p: &OscillatorParams, span_ps: i64) -> Result<Model, OscillatorError> {
        let err = |m: String| Err(OscillatorError(m));
        let h = p.update_interval_ps;
        if !(MIN_UPDATE_INTERVAL_PS..=MAX_UPDATE_INTERVAL_PS).contains(&h) {
            return err(format!(
                "oscillator update interval {h} ps must be between 1 us and 1 s"
            ));
        }
        if !p.random_walk_per_sqrt_s.is_finite() || p.random_walk_per_sqrt_s < 0.0 {
            return err("oscillator random walk must be finite and not negative".into());
        }
        // Knots 0..=K with K·h ≥ span: the last segment ends at or after the span.
        let segments = (span_ps as u64).div_ceil(h as u64).max(1);
        let count = segments + 1;
        if count > MAX_KNOTS {
            return err(format!(
                "oscillator needs {count} knots (more than {MAX_KNOTS}); use a longer update interval"
            ));
        }
        let h_s = h as f64 / PS_PER_S;
        let sqrt_h = h_s.sqrt();
        let y0 = p.frequency_error_q64 as f64 / TWO_64;
        // dy/dθ per second: 2⁻¹⁰⁴ per ps → per s.
        let drift_per_s = p.drift_q104_per_ps as f64 / (TWO_64 * 1_099_511_627_776.0) * PS_PER_S;
        let (kp, ki, sigma_pps) = match p.gpsdo {
            Some(g) => {
                if g.time_constant_ps <= 0 || g.pps_noise_ps < 0 {
                    return err(
                        "GPSDO time constant must be positive and PPS noise not negative".into(),
                    );
                }
                if g.time_constant_ps / 20 < h {
                    return err(format!(
                        "GPSDO time constant {} ps must be at least 20 update intervals ({h} ps)",
                        g.time_constant_ps
                    ));
                }
                let tau = g.time_constant_ps as f64 / PS_PER_S;
                (
                    2.0 * GPSDO_DAMPING / tau,
                    1.0 / (tau * tau),
                    g.pps_noise_ps as f64 / PS_PER_S,
                )
            }
            None => (0.0, 0.0, 0.0),
        };
        let noise = NoiseStream::new(
            p.seed,
            p.entity,
            StreamId::new(StreamKind::ReceiverClock, 0),
        );
        let limit = MAX_FREQUENCY_ERROR_Q64 as f64;
        let mut knots = Vec::with_capacity(count as usize);
        let mut e: i128 = 0;
        let mut walk = 0.0_f64;
        // Locked start: the integrator cancels the initial free-running frequency.
        let mut integral = if p.gpsdo.is_some() { y0 / ki } else { 0.0 };
        for k in 0..count {
            // Two unit Gaussians per update: (PPS measurement, random-walk step).
            let (ga, gb) = noise.sample(SampleIndex::new(k));
            let g_pps = f64::from(ga) * core::f64::consts::SQRT_2;
            let g_walk = f64::from(gb) * core::f64::consts::SQRT_2;
            // Free running: y₀ + drift at the segment midpoint + random walk. The
            // midpoint makes Σ y_j·h equal y₀·θ_k + ½·D·θ_k² at every knot.
            let mid_s = (k as f64 + 0.5) * h_s;
            let free = y0 + drift_per_s * mid_s + walk;
            let steer = if p.gpsdo.is_some() {
                let e_s = e as f64 / TWO_64 / PS_PER_S;
                let m = e_s + sigma_pps * g_pps;
                integral += m * h_s;
                -(kp * m + ki * integral)
            } else {
                0.0
            };
            let y = libm::round((free + steer) * TWO_64);
            if !y.is_finite() || y.abs() >= limit {
                return err(format!(
                    "oscillator frequency error reaches {:.3e} at update {k}, beyond 1953 ppm (2^-9)",
                    (free + steer)
                ));
            }
            let y = y as i64;
            knots.push(Knot { e, y });
            e = e
                .checked_add(i128::from(y) * i128::from(h))
                .ok_or_else(|| OscillatorError("oscillator time error overflows".into()))?;
            walk += p.random_walk_per_sqrt_s * sqrt_h * g_walk;
        }
        Ok(Model::Table {
            h,
            knots: knots.into(),
        })
    }

    /// The time gained `e(θ)` at oscillator time `theta` (Q64.64 ps), floored to the
    /// 2⁻⁶⁴ ps grid.
    pub fn time_error(&self, theta: i128) -> Result<i128, TimeError> {
        match &self.model {
            Model::Deterministic { y0_q104, drift } => {
                if *y0_q104 == 0 && *drift == 0 {
                    return Ok(0);
                }
                // f = y₀ + ½·D·θ (2⁻¹⁰⁴ units, from the full Q64.64 θ), e = f·θ.
                let half_drift = mul_shr_floor(*drift, theta, 65).ok_or(TimeError::TimeOverflow)?;
                let f = y0_q104
                    .checked_add(half_drift)
                    .ok_or(TimeError::TimeOverflow)?;
                mul_shr_floor(f, theta, 104).ok_or(TimeError::TimeOverflow)
            }
            Model::Table { h, knots } => {
                let h = i128::from(*h);
                let theta_ps = theta >> 64;
                let k = if theta < 0 {
                    0
                } else {
                    usize::try_from(theta_ps / h).map_err(|_| TimeError::ClockSpan)?
                };
                // The last knot closes the table: θ may reach it but not pass it.
                let last = knots.len() - 1;
                let k = if k == last && theta == (i128::from(last as u64) * h) << 64 {
                    last - 1
                } else {
                    k
                };
                if k >= last {
                    return Err(TimeError::ClockSpan);
                }
                let knot = knots[k];
                let u = theta - ((i128::from(k as u64) * h) << 64);
                let de = mul_shr_floor(i128::from(knot.y), u, 64).ok_or(TimeError::TimeOverflow)?;
                knot.e.checked_add(de).ok_or(TimeError::TimeOverflow)
            }
        }
    }

    /// The largest oscillator time the model covers (Q64.64 ps): the last knot of a
    /// table; `None` for the closed-form model.
    fn theta_limit(&self) -> Option<i128> {
        match &self.model {
            Model::Deterministic { .. } => None,
            Model::Table { h, knots } => {
                Some((i128::from(*h) * i128::from((knots.len() - 1) as u64)) << 64)
            }
        }
    }

    /// The fractional frequency error at oscillator time `theta` (diagnostic, f64).
    pub fn frequency_error_at(&self, theta: i128) -> Result<f64, TimeError> {
        match &self.model {
            Model::Deterministic { y0_q104, drift } => {
                let theta_ps = (theta >> 64) as f64;
                let two_104 = TWO_64 * 1_099_511_627_776.0;
                Ok((*y0_q104 as f64 + *drift as f64 * theta_ps) / two_104)
            }
            Model::Table { h, knots } => {
                let k = usize::try_from((theta >> 64).max(0) / i128::from(*h))
                    .map_err(|_| TimeError::ClockSpan)?;
                let knot = knots.get(k).ok_or(TimeError::ClockSpan)?;
                Ok(knot.y as f64 / TWO_64)
            }
        }
    }

    /// Truth time at oscillator time `theta`: `offset + θ − e(θ)`, floored.
    pub fn truth_at(&self, theta: i128) -> Result<AcqInstant, TimeError> {
        let e = self.time_error(theta)?;
        let t = (i128::from(self.params.offset_ps) << 64)
            .checked_add(theta)
            .and_then(|v| v.checked_sub(e))
            .ok_or(TimeError::TimeOverflow)?;
        if (t >> 64) > i128::from(i64::MAX) || (t >> 64) < i128::from(i64::MIN) {
            return Err(TimeError::TimeOverflow);
        }
        Ok(AcqInstant::from_q64_64(t))
    }

    /// Oscillator time at truth time `t`: the θ with `truth_at(θ) ≈ t`, by fixed-point
    /// iteration `θ ← t − offset + e(θ)` (a contraction: |de/dθ| < 2⁻⁹). Within a few
    /// 2⁻⁶⁴ ps of the exact inverse; clock maps refine to exact sample indices.
    pub fn oscillator_time_at(&self, t: AcqInstant) -> Result<i128, TimeError> {
        let base = t
            .to_q64_64()
            .checked_sub(i128::from(self.params.offset_ps) << 64)
            .ok_or(TimeError::TimeOverflow)?;
        // Past the table the last valid θ is the best estimate: a slow oscillator's
        // first guess `t − offset` can lie beyond the table although the inverse does
        // not. The iteration then moves back inside it.
        let limit = self.theta_limit();
        let clamp = |theta: i128| limit.map_or(theta, |l| theta.min(l));
        let mut theta = clamp(base);
        for _ in 0..16 {
            let e = self.time_error(theta)?;
            let next = clamp(base.checked_add(e).ok_or(TimeError::TimeOverflow)?);
            if next == theta {
                break;
            }
            theta = next;
        }
        Ok(theta)
    }
}

/// The phase `f·τ` (modulo one cycle) of frequency `frequency_uhz` (µHz, ≥ 0) over
/// the time `tau` (Q64.64 ps), exact and floored to 2⁻⁶⁴ cycle. Unlike
/// [`crate::OffsetFrequency`] (|f| < 2³¹ Hz) it covers any RF carrier, as an LO coupled
/// to the sampling oscillator needs (contracts §3.3).
pub fn carrier_phase(frequency_uhz: i64, tau: i128) -> Result<Phase, TimeError> {
    const E18: i128 = 1_000_000_000_000_000_000;
    if frequency_uhz < 0 {
        return Err(TimeError::TimeOverflow);
    }
    let f = i128::from(frequency_uhz);
    // τ = hi·2⁶⁴ + lo. f·τ/10¹⁸ = Q·2⁶⁴ + (R·2⁶⁴ + f·lo)/10¹⁸ with f·hi = Q·10¹⁸ + R; the
    // whole cycles Q·2⁶⁴ vanish modulo 2⁶⁴.
    let hi = tau >> 64;
    let lo = (tau as u128) & u128::from(u64::MAX);
    let r = f
        .checked_mul(hi)
        .ok_or(TimeError::TimeOverflow)?
        .rem_euclid(E18) as u128;
    let total = (r << 64)
        .checked_add(f as u128 * lo)
        .ok_or(TimeError::TimeOverflow)?;
    // Truncation to u64 keeps the cycle fraction.
    Ok(Phase::from_bits((total / E18 as u128) as u64))
}

/// The clock map of one channel driven by a shared [`Oscillator`]: sample `n` is taken
/// at oscillator time `θ(n) = o_c + n / F_c` (exact, floored to 2⁻⁶⁴ ps), and acquired at
/// `t(θ(n))`.
#[derive(Clone, Debug)]
pub struct OscillatorClockMap {
    oscillator: Arc<Oscillator>,
    /// The nominal grid in oscillator time (epoch = the channel's sampling offset).
    grid: IdealClockMap,
    id: ClockMapId,
}

impl OscillatorClockMap {
    const ID_TAG: &'static [u8] = b"iqsim.clockmap.oscillator.v1\0";

    /// The channel with nominal grid `grid` (epoch = channel offset in oscillator time,
    /// nominal rate) on `oscillator`.
    pub fn new(oscillator: Arc<Oscillator>, grid: ChannelTimebase) -> Self {
        let grid = IdealClockMap::new(grid);
        let mut h = Sha256::new();
        h.update(Self::ID_TAG);
        h.update(oscillator.id().0);
        h.update(grid.id().0);
        Self {
            oscillator,
            grid,
            id: ClockMapId(h.finalize().into()),
        }
    }

    /// The shared oscillator.
    pub fn oscillator(&self) -> &Arc<Oscillator> {
        &self.oscillator
    }

    /// Nominal oscillator time of sample `n` (Q64.64 ps).
    pub fn oscillator_time(&self, n: SampleIndex) -> Result<i128, TimeError> {
        Ok(self.grid.instant(n)?.to_q64_64())
    }

    /// Steps `n` to the smallest index whose instant is `>= t`, from a nearby guess.
    fn refine_after(&self, t: AcqInstant, mut n: SampleIndex) -> Result<SampleIndex, TimeError> {
        for _ in 0..64 {
            if self.instant(n)? < t {
                n = n.checked_add(1)?;
                continue;
            }
            if n.get() > 0 {
                let prev = SampleIndex::new(n.get() - 1);
                if self.instant(prev)? >= t {
                    n = prev;
                    continue;
                }
            }
            return Ok(n);
        }
        Err(TimeError::ClockSpan)
    }
}

impl ClockMap for OscillatorClockMap {
    fn instant(&self, n: SampleIndex) -> Result<AcqInstant, TimeError> {
        self.oscillator.truth_at(self.oscillator_time(n)?)
    }

    fn index_at_or_after(&self, t: AcqInstant) -> Result<SampleIndex, TimeError> {
        let theta = self.oscillator.oscillator_time_at(t)?;
        let guess = self
            .grid
            .index_at_or_after(AcqInstant::from_q64_64(theta))?;
        self.refine_after(t, guess)
    }

    fn index_at_or_before(&self, t: AcqInstant) -> Result<Option<SampleIndex>, TimeError> {
        let after = self.index_at_or_after(t)?;
        if self.instant(after)? == t {
            return Ok(Some(after));
        }
        Ok(after.get().checked_sub(1).map(SampleIndex::new))
    }

    fn id(&self) -> ClockMapId {
        self.id
    }

    fn oscillator_time_error(&self, n: SampleIndex) -> Result<i128, TimeError> {
        self.oscillator.time_error(self.oscillator_time(n)?)
    }
}

/// The sampling clock of one stream: ideal (antenna ports and receivers without a
/// clock profile) or driven by its receiver's oscillator.
#[derive(Clone, Debug)]
pub enum SamplingClock {
    /// The ideal map.
    Ideal(IdealClockMap),
    /// A channel of a shared oscillator.
    Oscillator(OscillatorClockMap),
}

impl ClockMap for SamplingClock {
    fn instant(&self, n: SampleIndex) -> Result<AcqInstant, TimeError> {
        match self {
            Self::Ideal(c) => c.instant(n),
            Self::Oscillator(c) => c.instant(n),
        }
    }
    fn index_at_or_after(&self, t: AcqInstant) -> Result<SampleIndex, TimeError> {
        match self {
            Self::Ideal(c) => c.index_at_or_after(t),
            Self::Oscillator(c) => c.index_at_or_after(t),
        }
    }
    fn index_at_or_before(&self, t: AcqInstant) -> Result<Option<SampleIndex>, TimeError> {
        match self {
            Self::Ideal(c) => c.index_at_or_before(t),
            Self::Oscillator(c) => c.index_at_or_before(t),
        }
    }
    fn id(&self) -> ClockMapId {
        match self {
            Self::Ideal(c) => c.id(),
            Self::Oscillator(c) => c.id(),
        }
    }
    fn oscillator_time_error(&self, n: SampleIndex) -> Result<i128, TimeError> {
        match self {
            Self::Ideal(c) => c.oscillator_time_error(n),
            Self::Oscillator(c) => c.oscillator_time_error(n),
        }
    }
}

/// A receiver's timestamp clock (contracts §3.2). It labels acquisition instants and
/// never moves them.
#[derive(Clone, Debug)]
pub enum ReportedClock {
    /// Reports truth time unchanged.
    Ideal,
    /// Its own clock: `reported = t + offset + y·t` (t from the scenario epoch).
    Independent {
        /// Constant offset, ps.
        offset_ps: i64,
        /// Its own fractional frequency error, `y·2⁶⁴`.
        frequency_error_q64: i64,
    },
    /// Counts the sampling oscillator: `reported = θ(t) + offset`, so it shares the
    /// oscillator's frequency error, drift and process (common reference).
    SampleCounter {
        /// The sampling oscillator.
        oscillator: Arc<Oscillator>,
        /// Constant offset, ps.
        offset_ps: i64,
    },
}

impl ReportedClock {
    /// The label of sample `n` of `clock`. A sample counter on that clock's oscillator
    /// labels `θ(n) + offset` exactly, with no inverse; other models label
    /// `clock.instant(n)`.
    pub fn label_sample(
        &self,
        clock: &SamplingClock,
        n: SampleIndex,
    ) -> Result<ReportedTime, TimeError> {
        if let (
            Self::SampleCounter {
                oscillator,
                offset_ps,
            },
            SamplingClock::Oscillator(map),
        ) = (self, clock)
            && oscillator.id() == map.oscillator().id()
        {
            let q = map
                .oscillator_time(n)?
                .checked_add(i128::from(*offset_ps) << 64)
                .ok_or(TimeError::TimeOverflow)?;
            return reported(q);
        }
        self.label(clock.instant(n)?)
    }
}

/// A Q64.64 ps label as a [`ReportedTime`].
fn reported(q: i128) -> Result<ReportedTime, TimeError> {
    if (q >> 64) > i128::from(i64::MAX) || (q >> 64) < i128::from(i64::MIN) {
        return Err(TimeError::TimeOverflow);
    }
    let a = AcqInstant::from_q64_64(q);
    Ok(ReportedTime {
        ps: a.ps().as_ps(),
        frac: a.frac(),
    })
}

impl TimestampClock for ReportedClock {
    fn label(&self, t: AcqInstant) -> Result<ReportedTime, TimeError> {
        let q = match self {
            Self::Ideal => t.to_q64_64(),
            Self::Independent {
                offset_ps,
                frequency_error_q64,
            } => {
                let tq = t.to_q64_64();
                let drift = mul_shr_floor(tq, i128::from(*frequency_error_q64), 64)
                    .ok_or(TimeError::TimeOverflow)?;
                tq.checked_add(i128::from(*offset_ps) << 64)
                    .and_then(|v| v.checked_add(drift))
                    .ok_or(TimeError::TimeOverflow)?
            }
            Self::SampleCounter {
                oscillator,
                offset_ps,
            } => oscillator
                .oscillator_time_at(t)?
                .checked_add(i128::from(*offset_ps) << 64)
                .ok_or(TimeError::TimeOverflow)?,
        };
        reported(q)
    }

    fn id(&self) -> ClockMapId {
        let mut h = Sha256::new();
        match self {
            Self::Ideal => return crate::IdealTimestampClock.id(),
            Self::Independent {
                offset_ps,
                frequency_error_q64,
            } => {
                h.update(b"iqsim.timestamp.independent.v1\0");
                h.update(offset_ps.to_le_bytes());
                h.update(frequency_error_q64.to_le_bytes());
            }
            Self::SampleCounter {
                oscillator,
                offset_ps,
            } => {
                h.update(b"iqsim.timestamp.sample_counter.v1\0");
                h.update(oscillator.id().0);
                h.update(offset_ps.to_le_bytes());
            }
        }
        ClockMapId(h.finalize().into())
    }
}

/// Q64.64 picoseconds of a [`TruthTime`].
pub fn q64_of(t: TruthTime) -> i128 {
    i128::from(t.as_ps()) << 64
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::SampleRate;

    fn floor_div_ref(a: i128, b: i128, shift: u32) -> i128 {
        // Reference through exact rational floor for products that fit i128.
        let p = a.checked_mul(b).unwrap();
        p >> shift
    }

    #[test]
    fn mul_shr_floor_matches_small_products_and_floors_negatives() {
        for &(a, b) in &[
            (0_i128, 5_i128),
            (7, 3),
            (-7, 3),
            (7, -3),
            (-7, -3),
            (i64::MAX as i128, 12345),
            (-(1 << 60), (1 << 50) + 3),
        ] {
            for shift in [0, 1, 5, 17, 63] {
                assert_eq!(
                    mul_shr_floor(a, b, shift),
                    Some(floor_div_ref(a, b, shift)),
                    "{a} {b} {shift}"
                );
            }
        }
        // Wide products: (2^100)·(2^100) >> 100 = 2^100; negative and inexact.
        assert_eq!(mul_shr_floor(1 << 100, 1 << 100, 100), Some(1 << 100));
        assert_eq!(mul_shr_floor(-(1 << 100), 1 << 100, 100), Some(-(1 << 100)));
        assert_eq!(
            mul_shr_floor(-((1 << 100) + 1), 1 << 100, 101),
            Some(-(1 << 99) - 1)
        );
        assert_eq!(mul_shr_floor(1 << 120, 1 << 120, 100), None);
        assert_eq!(mul_shr_floor(-1, 1, 200), Some(-1));
        assert_eq!(mul_shr_floor(1, 1, 200), Some(0));
        assert_eq!(mul_shr_floor(i128::MIN, 1, 0), Some(i128::MIN));
        assert_eq!(mul_shr_floor(i128::MIN, -1, 0), None);
    }

    fn rate(hz: u64) -> SampleRate {
        SampleRate::from_ratio(hz, 1).unwrap()
    }

    #[test]
    fn ideal_oscillator_equals_the_ideal_map_bit_for_bit() {
        let osc = Arc::new(
            Oscillator::new(OscillatorParams::ideal(3_700_000), 1_000_000_000_000).unwrap(),
        );
        for r in [10_000_000, 8_000_000, 61_440_000] {
            let o = OscillatorClockMap::new(
                Arc::clone(&osc),
                ChannelTimebase::new(TruthTime::from_ps(13_000), rate(r)),
            );
            let i =
                IdealClockMap::new(ChannelTimebase::new(TruthTime::from_ps(3_713_000), rate(r)));
            for n in [0_u64, 1, 2, 999_999, 7_777_777] {
                let n = SampleIndex::new(n);
                assert_eq!(o.instant(n).unwrap(), i.instant(n).unwrap());
                let t = i.instant(n).unwrap();
                let tm = AcqInstant::from_q64_64(t.to_q64_64() - 1);
                assert_eq!(
                    o.index_at_or_after(tm).unwrap(),
                    i.index_at_or_after(tm).unwrap()
                );
                assert_eq!(
                    o.index_at_or_before(t).unwrap(),
                    i.index_at_or_before(t).unwrap()
                );
            }
        }
    }

    #[test]
    fn frequency_error_moves_samples_earlier_and_drift_is_quadratic() {
        let mut p = OscillatorParams::ideal(0);
        p.frequency_error_q64 = frequency_q64_from_ppm(1.0).unwrap();
        let osc = Oscillator::new(p, 10_000_000_000_000).unwrap();
        // 1 ppm fast: after 1 s of oscillator time it has gained 1 µs.
        let e = osc
            .time_error(q64_of(TruthTime::from_ps(1_000_000_000_000)))
            .unwrap();
        let e_ps = e as f64 / TWO_64;
        assert!((e_ps - 1_000_000.0).abs() < 1e-6, "{e_ps}");
        let t = osc
            .truth_at(q64_of(TruthTime::from_ps(1_000_000_000_000)))
            .unwrap();
        assert!((t.ps().as_ps() - 999_999_000_000).abs() <= 1, "{t:?}");

        let mut p = OscillatorParams::ideal(0);
        p.drift_q104_per_ps = drift_q104_from_ppb_per_day(86_400.0).unwrap(); // 1e-9 per s
        let osc = Oscillator::new(p, 100_000_000_000_000).unwrap();
        // e = ½·D·θ² = 0.5·1e-9·100² s = 5 µs at θ = 100 s.
        let e = osc
            .time_error(q64_of(TruthTime::from_ps(100_000_000_000_000)))
            .unwrap();
        let e_ps = e as f64 / TWO_64;
        assert!((e_ps - 5_000_000.0).abs() < 1e-3, "{e_ps}");
    }

    fn stochastic(gpsdo: bool, seed: u64) -> OscillatorParams {
        let mut p = OscillatorParams::ideal(0);
        p.frequency_error_q64 = frequency_q64_from_ppm(0.5).unwrap();
        p.drift_q104_per_ps = drift_q104_from_ppb_per_day(10.0).unwrap();
        p.random_walk_per_sqrt_s = 1e-9;
        p.update_interval_ps = 10_000_000_000; // 10 ms
        p.seed = seed;
        p.entity = 9;
        if gpsdo {
            p.gpsdo = Some(GpsdoParams {
                time_constant_ps: 2_000_000_000_000,
                pps_noise_ps: 20_000,
            });
        }
        p
    }

    #[test]
    fn stochastic_table_is_continuous_monotone_and_seeded() {
        let span = 5_000_000_000_000; // 5 s
        let a = Oscillator::new(stochastic(false, 1), span).unwrap();
        let b = Oscillator::new(stochastic(false, 1), span).unwrap();
        let c = Oscillator::new(stochastic(false, 2), span).unwrap();
        assert_eq!(a.id(), b.id());
        assert_ne!(a.id(), c.id());
        assert_eq!(a.knot_count(), 501);
        // Continuous at a knot (non-decreasing at the 2⁻⁶⁴ ps grid; strictly
        // increasing at sample spacing).
        let knot = q64_of(TruthTime::from_ps(30_000_000_000));
        let before = a.truth_at(knot - 1).unwrap();
        let at = a.truth_at(knot).unwrap();
        assert!(before <= at);
        assert!(at.to_q64_64() - before.to_q64_64() <= 2);
        let ns = 1_i128 << 64; // 1 ps
        assert!(a.truth_at(knot - 1000 * ns).unwrap() < a.truth_at(knot).unwrap());
        // The end of the span evaluates; past it is an error.
        assert!(a.truth_at(q64_of(TruthTime::from_ps(span))).is_ok());
        assert_eq!(
            a.truth_at(q64_of(TruthTime::from_ps(span + 10_000_000_001))),
            Err(TimeError::ClockSpan)
        );
    }

    #[test]
    fn gpsdo_holds_the_time_error_near_zero() {
        let span = 60_000_000_000_000; // 60 s, τ = 2 s
        let free = Oscillator::new(stochastic(false, 3), span).unwrap();
        let locked = Oscillator::new(stochastic(true, 3), span).unwrap();
        let end = q64_of(TruthTime::from_ps(span - 1));
        let e_free = free.time_error(end).unwrap() as f64 / TWO_64;
        let e_locked = locked.time_error(end).unwrap() as f64 / TWO_64;
        // Free running at 0.5 ppm gains about 30 µs; the GPSDO stays within ~100 ns.
        assert!(e_free > 2.5e7, "{e_free}");
        assert!(e_locked.abs() < 1.5e5, "{e_locked}");
    }

    #[test]
    fn coherent_channels_share_the_error_at_common_instants() {
        let osc = Arc::new(Oscillator::new(stochastic(true, 4), 2_000_000_000_000).unwrap());
        let a = OscillatorClockMap::new(
            Arc::clone(&osc),
            ChannelTimebase::new(TruthTime::EPOCH, rate(10_000_000)),
        );
        let b = OscillatorClockMap::new(
            Arc::clone(&osc),
            ChannelTimebase::new(TruthTime::EPOCH, rate(8_000_000)),
        );
        // θ = k µs is sample 10k of a and 8k of b.
        for k in [0_u64, 1, 12_345, 999_999] {
            let na = SampleIndex::new(10 * k);
            let nb = SampleIndex::new(8 * k);
            assert_eq!(a.instant(na).unwrap(), b.instant(nb).unwrap());
            assert_eq!(
                a.oscillator_time_error(na).unwrap(),
                b.oscillator_time_error(nb).unwrap()
            );
        }
    }

    #[test]
    fn inverse_is_exact_at_sample_boundaries() {
        let osc = Arc::new(Oscillator::new(stochastic(false, 5), 2_000_000_000_000).unwrap());
        let m = OscillatorClockMap::new(
            osc,
            ChannelTimebase::new(TruthTime::from_ps(250), rate(61_440_000)),
        );
        for n in [0_u64, 1, 2, 614_400, 100_000_000] {
            let n = SampleIndex::new(n);
            let t = m.instant(n).unwrap();
            assert_eq!(m.index_at_or_after(t).unwrap(), n);
            assert_eq!(m.index_at_or_before(t).unwrap(), Some(n));
            let just_after = AcqInstant::from_q64_64(t.to_q64_64() + 1);
            assert_eq!(m.index_at_or_after(just_after).unwrap().get(), n.get() + 1);
            assert_eq!(m.index_at_or_before(just_after).unwrap(), Some(n));
            let just_before = AcqInstant::from_q64_64(t.to_q64_64() - 1);
            assert_eq!(m.index_at_or_after(just_before).unwrap(), n);
            assert_eq!(
                m.index_at_or_before(just_before).unwrap(),
                n.get().checked_sub(1).map(SampleIndex::new)
            );
        }
        assert_eq!(
            m.index_at_or_before(AcqInstant::from_truth_time(TruthTime::from_ps(0)))
                .unwrap(),
            None
        );
    }

    #[test]
    fn timestamp_clocks_label_without_moving_samples() {
        let mut p = OscillatorParams::ideal(2_000_000);
        p.frequency_error_q64 = frequency_q64_from_ppm(2.0).unwrap();
        let osc = Arc::new(Oscillator::new(p, 2_000_000_000_000).unwrap());
        let m = OscillatorClockMap::new(
            Arc::clone(&osc),
            ChannelTimebase::new(TruthTime::EPOCH, rate(1_000_000)),
        );
        let counter = ReportedClock::SampleCounter {
            oscillator: Arc::clone(&osc),
            offset_ps: 5,
        };
        // The sample counter reports the nominal grid (+ offset) whatever the error.
        for n in [0_u64, 1, 1_000_000] {
            let t = m.instant(SampleIndex::new(n)).unwrap();
            let r = counter.label(t).unwrap();
            let want = n as i128 * 1_000_000 + 5;
            let got = (i128::from(r.ps) << 64) | i128::from(r.frac);
            assert!(
                (got - (want << 64)).abs() <= 4,
                "{n}: {got} vs {}",
                want << 64
            );
        }
        let y = frequency_q64_from_ppm(1.0).unwrap();
        let ind = ReportedClock::Independent {
            offset_ps: 1_000,
            frequency_error_q64: y,
        };
        let t = 1_000_000_000_000_i64;
        let r = ind
            .label(AcqInstant::from_truth_time(TruthTime::from_ps(t)))
            .unwrap();
        let drift = (i128::from(t) * i128::from(y)) >> 64; // whole ps of y·t
        assert_eq!(i128::from(r.ps), i128::from(t) + 1_000 + drift);
        assert!((drift - 1_000_000).abs() <= 1);
        assert_ne!(ind.id(), counter.id());
        assert_eq!(
            ReportedClock::Ideal
                .label(AcqInstant::new(TruthTime::from_ps(7), 9))
                .unwrap(),
            ReportedTime { ps: 7, frac: 9 }
        );
    }

    #[test]
    fn construction_rejects_out_of_range_models() {
        let mut p = OscillatorParams::ideal(0);
        p.frequency_error_q64 = MAX_FREQUENCY_ERROR_Q64;
        assert!(Oscillator::new(p, 0).is_err());
        let mut p = OscillatorParams::ideal(0);
        p.drift_q104_per_ps = i64::MAX;
        assert!(Oscillator::new(p, 1_000_000_000_000_000).is_err());
        let mut p = stochastic(true, 1);
        p.gpsdo = Some(GpsdoParams {
            time_constant_ps: 100_000_000_000,
            pps_noise_ps: 0,
        });
        assert!(Oscillator::new(p, 1_000_000_000_000).is_err(), "τ < 20 h");
        let mut p = stochastic(false, 1);
        p.update_interval_ps = 1_000_000;
        assert!(
            Oscillator::new(p, 10_000_000_000_000).is_err(),
            "too many knots"
        );
        assert!(frequency_q64_from_ppm(f64::NAN).is_none());
        assert!(frequency_q64_from_ppm(2000.0).is_none());
    }

    /// Review regression: aging uses the full Q64.64 θ (it used to drop the
    /// fractional picoseconds before the quadratic term).
    #[test]
    fn aging_uses_the_full_oscillator_time() {
        let mut p = OscillatorParams::ideal(0);
        p.drift_q104_per_ps = drift_q104_from_ppb_per_day(1e6).unwrap();
        assert_eq!(p.drift_q104_per_ps, 234_750_111_153);
        let osc = Oscillator::new(p, 1_000_000_000_000).unwrap();
        // ~33 333.333 ps (sample 1 at 30 MS/s). Exact single floor of D·θ²/2¹⁶⁹:
        // 118 613 323 (118 612 137 before the fix).
        let theta = (33_333_i128 << 64) + 0x5555_5555_5555_5555;
        assert_eq!(osc.time_error(theta).unwrap(), 118_613_323);
    }

    /// Review regression: the inverse of an instant at the last knot of a slow
    /// oscillator's table, whose first guess lies past the table.
    #[test]
    fn inverse_at_the_end_of_a_slow_table() {
        let mut p = OscillatorParams::ideal(0);
        p.frequency_error_q64 = frequency_q64_from_ppm(-100.0).unwrap();
        p.random_walk_per_sqrt_s = 1e-9;
        p.update_interval_ps = 1_000_000_000_000;
        let osc = Arc::new(Oscillator::new(p, 1_000_000_000_000).unwrap());
        let m =
            OscillatorClockMap::new(osc, ChannelTimebase::new(TruthTime::EPOCH, rate(1_000_000)));
        let n = SampleIndex::new(1_000_000); // θ = 1 s, the closing knot
        let t = m.instant(n).unwrap();
        assert!(t.ps().as_ps() > 1_000_000_000_000);
        assert_eq!(m.index_at_or_after(t).unwrap(), n);
        assert_eq!(m.index_at_or_before(t).unwrap(), Some(n));
    }

    /// Review regression: a sample counter labels a known sample `θ(n) + offset`
    /// exactly (the inverse alone can land a 2⁻⁶⁴ ps short, a whole ps once floored).
    #[test]
    fn sample_counter_labels_known_samples_exactly() {
        let mut p = OscillatorParams::ideal(0);
        p.frequency_error_q64 = frequency_q64_from_ppm(1.0).unwrap();
        let osc = Arc::new(Oscillator::new(p, 2_000_000_000_000).unwrap());
        let clock = SamplingClock::Oscillator(OscillatorClockMap::new(
            Arc::clone(&osc),
            ChannelTimebase::new(TruthTime::EPOCH, rate(1_000_000)),
        ));
        let counter = ReportedClock::SampleCounter {
            oscillator: osc,
            offset_ps: 7,
        };
        for n in [0_u64, 1, 1000, 999_999] {
            let r = counter.label_sample(&clock, SampleIndex::new(n)).unwrap();
            assert_eq!((r.ps, r.frac), (n as i64 * 1_000_000 + 7, 0), "{n}");
        }
        // Other models label the instant.
        let r = ReportedClock::Ideal
            .label_sample(&clock, SampleIndex::new(1000))
            .unwrap();
        let t = clock.instant(SampleIndex::new(1000)).unwrap();
        assert_eq!((r.ps, r.frac), (t.ps().as_ps(), t.frac()));
    }

    /// Review regression: the coupled-LO phase covers carriers above 2³¹ Hz, and
    /// agrees with `OffsetFrequency` below.
    #[test]
    fn carrier_phase_covers_any_rf_frequency() {
        let f = crate::OffsetFrequency::from_uhz(1_090_000_000_000_000).unwrap();
        for tau in [
            1_i128,
            (37_i128 << 64) + 12_345,
            -(5_i128 << 64) - 7,
            123_456_789_i128 << 64,
            -(98_765_432_109_i128 << 64) + 3,
        ] {
            let a = carrier_phase(1_090_000_000_000_000, tau).unwrap().to_bits();
            let b = f.phase_at(AcqInstant::from_q64_64(tau)).to_bits();
            assert!(
                a.wrapping_sub(b).min(b.wrapping_sub(a)) <= 1,
                "{tau}: {a} {b}"
            );
        }
        // 31 GHz over 1 ps = 0.031 cycle; 10 GHz over 100 ps = 1 cycle.
        assert_eq!(
            carrier_phase(31_000_000_000_000_000, 1_i128 << 64)
                .unwrap()
                .to_bits(),
            571_849_066_284_996_100
        );
        assert_eq!(
            carrier_phase(10_000_000_000_000_000, 100_i128 << 64)
                .unwrap()
                .to_bits(),
            0
        );
        // 31 GHz over −1 ps is the negated phase: floor(x) + floor(−x) = −1 (mod 2⁶⁴).
        let up = carrier_phase(31_000_000_000_000_000, 1_i128 << 64).unwrap();
        let down = carrier_phase(31_000_000_000_000_000, -(1_i128 << 64)).unwrap();
        assert_eq!(up.wrapping_add(down).to_bits(), u64::MAX);
        assert!(carrier_phase(-1, 1).is_err());
    }
}
