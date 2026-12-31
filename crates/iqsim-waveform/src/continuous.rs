//! Continuous sources and the stage-1 resampling filter (contracts §5.6).
//!
//! A continuous source is a sequence x\[n\] of complex samples at a native rate F_n
//! (an IQ file now, generated waveforms later), normalized so that |x| = 1 is full
//! scale. Sample n is emitted at `start + n/F_n` on the emitter's carrier.
//!
//! # Signal model
//!
//! The continuous emitted envelope is `x(t) = Σ_n x[n]·φ(t − n)` (t in native
//! samples), where φ is the **source reconstruction response**, a zero-group-delay
//! member of the tap-response family (§5.1, [`TapKind::SourceReconstruction`]) with
//! stopband edge ≤ F_n/2, so every image of the native spectrum is at least its
//! attenuation down.
//!
//! For a render target with response H centred Δf = f_e − f_c below the emitter
//! carrier, the band-limited envelope a path delivers is `z(w) = Σ_n x[n]·K(w − n)`
//! with the **combined kernel**
//!
//! ```text
//! K(t) = ∫ Φ(ν·F_n)·H(ν·F_n + Δf)·e^{j2πνt} dν        (ν in cycles per native sample)
//! ```
//!
//! i.e. φ convolved with h shifted to the emitter's offset, as for pulse edge tables.
//! The renderer multiplies z by the path's carrier rotation, which applies the
//! frequency translation exactly at the target rate, so a low native rate never has to
//! translate its own samples (no intermediate aliasing). K is computed from this
//! frequency integral over the finite band where both responses are non-negligible
//! (8-point Gauss–Legendre, a convergence check by doubling), then truncated to the
//! sum of both impulse supports, which costs at most ~10⁻⁷·(‖φ‖₁ + ‖h‖₁).
//!
//! # Stage 1: filtering at the native rate
//!
//! [`ResampleKernel::filter_window`] evaluates z on a grid of U = 2^log2_up points per
//! native sample, `z[m] = Σ_i x[⌊m/U⌋ − i]·K((m mod U)/U + i)`, in f64 with a fixed
//! order (increasing i), and rounds each point once to f32. Each point is a pure
//! function of m and the source (chips of ±1 are summed eight taps at a time, from a
//! table), so windows of different block splits agree bit for bit
//! where they overlap; the filter "history" is recomputed from the immutable source
//! instead of being carried.
//!
//! U is the smallest power of two (≤ 256) for which the 6-tap Lagrange Farrow kernel
//! that reads the window (stage 2, in the renderer) errs by at most
//! [`FARROW_ERROR_BOUND`] at the highest frequency z can contain,
//! `ν_max = min(f_s,φ, |Δf| + f_s,H)/(U·F_n)` ([`lagrange6_error`]).
//!
//! # Rectangular chips
//!
//! A source built with [`ResampleKernel::build_chips`] is `x(t) = Σ_n x[n]·rect(t − n)`:
//! chip n holds its value over [n, n + 1) (GPS L1 C/A, contracts §33). φ is then the
//! transmitter's band limit instead of a reconstruction filter, with its own rate, and
//! may be much wider than F_n. The kernel gains the chip's transform:
//!
//! ```text
//! K(t) = ∫ sinc(ν)·e^{−jπν}·Φ(ν·F_n)·H(ν·F_n + Δf)·e^{j2πνt} dν
//! ```
//!
//! so one sample per chip is exact, with every transition band-limited by φ and H. Only
//! these sources reach U > 16, because only they have a band wider than F_n.
//!
//! # Boundaries ([`EndPolicy`])
//!
//! Before sample 0 the source is zero for every policy, so the onset is band-limited by
//! K. After the last sample it is zero (`Stop`, `ZeroPad`) or periodic,
//! `x[n mod N]` (`Loop`): sample N − 1 is followed directly by sample 0, with no gap or
//! crossfade, and K band-limits the seam. `Stop` is strict: the caller rejects a block
//! whose retarded coordinate passes the last sample ([`SourceTimeline::exhausted`]); the
//! filter halo past the end still reads zeros.

use std::fmt;

use iqsim_core::{ResponseError, ResponseSpec, SampleRate, TapKind, TapResponse, TapResponseId};

use crate::edge::{GL_NODES, GL_WEIGHTS};

/// Largest stage-1 oversampling exponent (U = 256), as in the work list.
pub const MAX_LOG2_UP: u32 = 8;

/// Bound on the stage-2 (Farrow) interpolation error relative to a spectral component's
/// amplitude.
pub const FARROW_ERROR_BOUND: f64 = 2e-6;

/// Bound on the change of any kernel tap between quadrature resolutions, relative to
/// the largest tap.
pub const KERNEL_QUADRATURE_BOUND: f64 = 1e-9;

/// Largest number of native taps per polyphase branch.
pub const MAX_KERNEL_TAPS: i64 = 1 << 16;

/// What happens after a source's last sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum EndPolicy {
    /// The source must cover the run: rendering past the last sample is an error.
    Stop,
    /// Silence after the last sample.
    ZeroPad,
    /// The samples repeat with period N.
    Loop,
}

/// A failure while preparing or filtering a continuous source.
#[derive(Clone, Debug, PartialEq)]
pub enum ContinuousError {
    /// A response is invalid.
    Response(ResponseError),
    /// The kernel quadrature did not converge.
    Quadrature,
    /// The kernel is longer than [`MAX_KERNEL_TAPS`].
    KernelLength,
    /// The source is empty or a window request is out of range.
    Range,
    /// Reading the source failed.
    Source(String),
}

impl fmt::Display for ContinuousError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Response(e) => e.fmt(f),
            Self::Quadrature => f.write_str("resampling kernel quadrature did not converge"),
            Self::KernelLength => f.write_str("resampling kernel is too long"),
            Self::Range => f.write_str("source window request is out of range"),
            Self::Source(e) => write!(f, "source read failed: {e}"),
        }
    }
}

impl std::error::Error for ContinuousError {}

impl From<ResponseError> for ContinuousError {
    fn from(e: ResponseError) -> Self {
        Self::Response(e)
    }
}

/// A sampled source: N normalized complex samples, readable by index.
pub trait ContinuousSource {
    /// Number of samples N (> 0).
    fn len(&self) -> u64;
    /// Whether the source is empty (never, for a valid source).
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// Fills `out` with samples `[first, first + out.len())`, all inside `[0, N)`.
    fn fill(&mut self, first: u64, out: &mut [[f64; 2]]) -> Result<(), String>;
}

/// An in-memory source (tests and generated waveforms).
#[derive(Clone, Debug, PartialEq)]
pub struct MemorySource(pub Vec<[f64; 2]>);

impl MemorySource {
    /// Generate one native period in sample order. Share the result across
    /// targets and let [`SourceTimeline`] loop it, including filter halos.
    pub fn generate(
        period: u32,
        sample: impl FnMut(u32) -> [f64; 2],
    ) -> Result<Self, ContinuousError> {
        if !(1..=1 << 20).contains(&period) {
            return Err(ContinuousError::Range);
        }
        let values: Vec<_> = (0..period).map(sample).collect();
        if !values.iter().flatten().all(|x| x.is_finite()) {
            return Err(ContinuousError::Range);
        }
        Ok(Self(values))
    }

    /// Unit-peak sum of equal complex tones at signed bins of one period.
    /// Reduce each phase exactly before converting it to a fraction of a cycle.
    pub fn multitone(period: u32, bins: &[i32]) -> Result<Self, ContinuousError> {
        if bins.is_empty()
            || bins.len() > 64
            || bins.iter().enumerate().any(|(i, &b)| {
                u64::from(b.unsigned_abs()) * 2 >= u64::from(period) || bins[..i].contains(&b)
            })
        {
            return Err(ContinuousError::Range);
        }
        Self::generate(period, |n| {
            let mut pair = [0., 0.];
            for &b in bins {
                let rem = (i64::from(b) * i64::from(n)).rem_euclid(i64::from(period));
                let phase = iqsim_core::Phase::from_bits(
                    ((rem as u128) << 64).div_euclid(u128::from(period)) as u64,
                );
                let (sin, cos) = iqsim_core::sincos(phase);
                pair[0] += f64::from(cos);
                pair[1] += f64::from(sin);
            }
            pair.map(|v| v / bins.len() as f64)
        })
    }
}

impl ContinuousSource for MemorySource {
    fn len(&self) -> u64 {
        self.0.len() as u64
    }
    fn fill(&mut self, first: u64, out: &mut [[f64; 2]]) -> Result<(), String> {
        let a = usize::try_from(first).map_err(|_| "range".to_owned())?;
        let src = self.0.get(a..a + out.len()).ok_or("range")?;
        out.copy_from_slice(src);
        Ok(())
    }
}

/// A source's length and end policy: the extension of x\[n\] to every integer n.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SourceTimeline {
    /// N.
    pub len: u64,
    /// After the last sample.
    pub policy: EndPolicy,
}

impl SourceTimeline {
    /// Whether a retarded coordinate up to `w_max` native samples (Q32.32 bits, relative
    /// to sample 0) passes the last sample under [`EndPolicy::Stop`].
    pub fn exhausted(&self, w_max_bits: i128) -> bool {
        self.policy == EndPolicy::Stop && w_max_bits > (i128::from(self.len) - 1) << 32
    }

    /// Whether every sample in `[first, last]` is a padding zero.
    pub fn all_zero(&self, first: i64, last: i64) -> bool {
        last < 0 || (self.policy != EndPolicy::Loop && i128::from(first) >= i128::from(self.len))
    }

    /// Fills `out` with the extended samples `[first, first + out.len())`.
    pub fn read(
        &self,
        src: &mut dyn ContinuousSource,
        first: i64,
        out: &mut [[f64; 2]],
    ) -> Result<(), ContinuousError> {
        if self.len == 0 || src.len() != self.len {
            return Err(ContinuousError::Range);
        }
        let n = self.len as i128;
        let mut i = 0usize;
        while i < out.len() {
            let idx = i128::from(first) + i as i128;
            let rest = out.len() - i;
            // Length of the run that maps contiguously, and where it starts in x.
            let (run, start) = if idx < 0 {
                ((-idx).min(rest as i128) as usize, None)
            } else if idx < n || self.policy == EndPolicy::Loop {
                let pos = idx.rem_euclid(n);
                (((n - pos).min(rest as i128)) as usize, Some(pos as u64))
            } else {
                (rest, None)
            };
            let dst = &mut out[i..i + run];
            match start {
                Some(s) => src.fill(s, dst).map_err(ContinuousError::Source)?,
                None => dst.fill([0.0, 0.0]),
            }
            i += run;
        }
        Ok(())
    }
}

/// The defining responses of a kernel: everything K depends on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ResampleKey {
    /// The source reconstruction response (covers its rate).
    pub source: TapResponseId,
    /// The target's tap response (covers tap kind, rate and centre).
    pub target: TapResponseId,
    /// Emitter carrier minus target centre, µHz.
    pub offset_uhz: i64,
    /// The native rate of a source of rectangular chips ([`ResampleKernel::build_chips`]).
    /// `None`: ordinary samples at the source response's rate.
    pub chips: Option<SampleRate>,
}

/// The source reconstruction response for native rate `rate`: passband edge
/// `bandwidth/2`, stopband edge `stopband/2` (µHz, full widths), attenuation in milli-dB.
pub fn source_response(
    rate: SampleRate,
    spec: ResponseSpec,
) -> Result<TapResponse, ContinuousError> {
    Ok(TapResponse::new(
        TapKind::SourceReconstruction,
        spec,
        rate,
        0,
    )?)
}

/// Worst error over μ ∈ [0, 1] (513 points) of the 6-point Lagrange interpolator with
/// nodes −2..3 on a unit complex tone of `nu` cycles per grid sample.
pub fn lagrange6_error(nu: f64) -> f64 {
    let mut worst = 0.0_f64;
    for k in 0..=512 {
        let mu = f64::from(k) / 512.0;
        let (mut re, mut im) = (0.0, 0.0);
        for i in -2..=3_i32 {
            let mut l = 1.0;
            for j in -2..=3_i32 {
                if j != i {
                    l *= (mu - f64::from(j)) / f64::from(i - j);
                }
            }
            let (s, c) = libm::sincos(2.0 * core::f64::consts::PI * nu * (f64::from(i) - mu));
            re += l * c;
            im += l * s;
        }
        let dr = re - 1.0;
        worst = worst.max((dr * dr + im * im).sqrt());
    }
    worst
}

/// The combined kernel K for one (source, target) pair, sampled at its U polyphase
/// branches, with the constants the builder needs.
#[derive(Clone, Debug, PartialEq)]
pub struct ResampleKernel {
    key: ResampleKey,
    log2_up: u32,
    /// Smallest native tap index i of any branch.
    i_lo: i64,
    /// Taps per branch.
    taps_per_branch: usize,
    /// `taps_re[(i − i_lo)·U + j] + j·taps_im[…] = K(j/U + i)`.
    taps_re: Vec<f64>,
    taps_im: Vec<f64>,
    /// For a source of chips: the sums of eight consecutive taps for every pattern of ±1
    /// chips, `[group][pattern][re, im][branch]`. Bit b of the pattern is the chip of the
    /// group's tap b. Empty for sampled sources.
    chip_sums: Vec<f64>,
    l1_max: f64,
    farrow_error: f64,
    nu_max: f64,
}

/// One point of the band integrand: (ν, weight·Φ·H re, im).
struct Node {
    nu: f64,
    re: f64,
    im: f64,
}

impl Node {
    /// Multiplies by the transform of a chip that lasts one native sample,
    /// ∫₀¹ e^{−j2πνt} dt = sinc(ν)·e^{−jπν}.
    fn times_chip(&mut self) {
        let x = core::f64::consts::PI * self.nu;
        let (s, c) = libm::sincos(x);
        let sinc = if x == 0.0 { 1.0 } else { s / x };
        (self.re, self.im) = (
            sinc * (self.re * c + self.im * s),
            sinc * (self.im * c - self.re * s),
        );
    }
}

/// Gauss–Legendre nodes over [lo, hi] (cycles per native sample) with `panels` panels,
/// each carrying weight·Φ(ν F_n)·H(ν F_n + Δf).
fn band_nodes(
    phi: &TapResponse,
    h: &TapResponse,
    rate_hz: f64,
    offset_hz: f64,
    lo: f64,
    hi: f64,
    panels: u32,
) -> Vec<Node> {
    let width = (hi - lo) / f64::from(panels);
    let half = 0.5 * width;
    let mut out = Vec::with_capacity(panels as usize * 8);
    for p in 0..panels {
        let mid = lo + (f64::from(p) + 0.5) * width;
        for i in 0..4 {
            for sign in [-1.0, 1.0] {
                let nu = mid + sign * GL_NODES[i] * half;
                let f = nu * rate_hz;
                let a = phi.magnitude(f);
                let (hr, hi_) = h.response(f + offset_hz);
                let w = GL_WEIGHTS[i] * half;
                out.push(Node {
                    nu,
                    re: w * a * hr,
                    im: w * a * hi_,
                });
            }
        }
    }
    out
}

/// K(t) from band nodes, summed in node order.
fn kernel_at(nodes: &[Node], t: f64) -> [f64; 2] {
    let (mut re, mut im) = (0.0, 0.0);
    for n in nodes {
        let (s, c) = libm::sincos(2.0 * core::f64::consts::PI * n.nu * t);
        re += n.re * c - n.im * s;
        im += n.re * s + n.im * c;
    }
    [re, im]
}

/// K(j/U + i) for `up` branches j and the native taps from `i_lo` on, branch by branch,
/// from band nodes in node order. The rotation e^{j2πν(j/U + i)} is the product of one
/// factor per branch and one per tap, which spares nearly all the sines.
fn kernel_grid(nodes: &[Node], up: i64, i_lo: i64, taps_per_branch: i64) -> Vec<[f64; 2]> {
    let turn = |nu: f64, t: f64| libm::sincos(2.0 * core::f64::consts::PI * nu * t);
    let by_tap: Vec<Vec<[f64; 2]>> = (i_lo..i_lo + taps_per_branch)
        .map(|i| {
            nodes
                .iter()
                .map(|n| {
                    let (s, c) = turn(n.nu, i as f64);
                    [n.re * c - n.im * s, n.re * s + n.im * c]
                })
                .collect()
        })
        .collect();
    let mut out = Vec::with_capacity((up * taps_per_branch) as usize);
    for j in 0..up {
        let by_branch: Vec<(f64, f64)> = nodes
            .iter()
            .map(|n| turn(n.nu, j as f64 / up as f64))
            .collect();
        for tap in &by_tap {
            let (mut re, mut im) = (0.0, 0.0);
            for (a, (s, c)) in tap.iter().zip(&by_branch) {
                re += a[0] * c - a[1] * s;
                im += a[0] * s + a[1] * c;
            }
            out.push([re, im]);
        }
    }
    out
}

/// Frequency (Hz) beyond which a response is below erfc(8)/2 ≈ 10⁻²⁹.
fn band_edge(r: &TapResponse) -> f64 {
    r.cutoff_hz() + 8.0 * core::f64::consts::SQRT_2 * r.sigma_hz()
}

/// The oversampling exponent for a filtered envelope that reaches `f_max` Hz at native
/// rate `rate_hz`, with ν_max and the Farrow error there.
fn oversampling(f_max: f64, rate_hz: f64) -> (u32, f64, f64) {
    let mut log2_up = 0;
    loop {
        let nu = f_max / rate_hz / f64::from(1u32 << log2_up);
        let e = lagrange6_error(nu);
        if e <= FARROW_ERROR_BOUND || log2_up == MAX_LOG2_UP {
            return (log2_up, nu, e);
        }
        log2_up += 1;
    }
}

/// An upper bound on [`ResampleKernel::log2_up`] for a source of native rate `rate` and
/// band limit `phi`, whatever the target.
pub fn max_log2_up(rate: SampleRate, phi: &ResponseSpec) -> u32 {
    let rate_hz = rate.num() as f64 / rate.den() as f64;
    oversampling(phi.stopband_edge_uhz as f64 * 1e-6, rate_hz).0
}

impl ResampleKernel {
    /// Builds K for source response `phi` (native rate) into target response `h` at
    /// carrier offset `offset_uhz` (emitter carrier − target centre).
    pub fn build(
        phi: &TapResponse,
        h: &TapResponse,
        offset_uhz: i64,
    ) -> Result<Self, ContinuousError> {
        Self::build_keyed(
            phi,
            h,
            ResampleKey {
                source: phi.id(),
                target: h.id(),
                offset_uhz,
                chips: None,
            },
        )
    }

    /// Builds K for a source of rectangular chips at `chip_rate` whose transmitter limits
    /// the band to `phi` (module docs).
    pub fn build_chips(
        chip_rate: SampleRate,
        phi: &TapResponse,
        h: &TapResponse,
        offset_uhz: i64,
    ) -> Result<Self, ContinuousError> {
        Self::build_keyed(
            phi,
            h,
            ResampleKey {
                source: phi.id(),
                target: h.id(),
                offset_uhz,
                chips: Some(chip_rate),
            },
        )
    }

    fn build_keyed(
        phi: &TapResponse,
        h: &TapResponse,
        key: ResampleKey,
    ) -> Result<Self, ContinuousError> {
        let offset_uhz = key.offset_uhz;
        let rate = key.chips.unwrap_or(phi.rate());
        let rate_hz = rate.num() as f64 / rate.den() as f64;
        let offset_hz = offset_uhz as f64 * 1e-6;
        // Oversampling: the highest |frequency| z can carry above the responses'
        // stopbands, as cycles per native sample.
        let f_stop_phi = phi.spec().stopband_edge_uhz as f64 * 1e-6;
        let f_stop_h = h.spec().stopband_edge_uhz as f64 * 1e-6;
        let f_max = f_stop_phi.min(offset_hz.abs() + f_stop_h);
        let (log2_up, nu_max, farrow_error) = oversampling(f_max, rate_hz);
        let up = 1i64 << log2_up;

        // Time support of K, native samples: supp φ + supp h, plus the chip's [0, 1).
        let (h_lo, h_hi) = h.support_s();
        let t_phi = phi.half_width_s();
        let t_lo = (h_lo - t_phi) * rate_hz;
        let t_hi = (h_hi + t_phi) * rate_hz + if key.chips.is_some() { 1.0 } else { 0.0 };
        let i_lo = libm::floor(t_lo) as i64 - 1;
        let i_hi = libm::ceil(t_hi) as i64;
        let taps_per_branch = i_hi - i_lo + 1;
        if taps_per_branch > MAX_KERNEL_TAPS {
            return Err(ContinuousError::KernelLength);
        }

        // Integration band: where both responses are non-negligible.
        let lo = (-band_edge(phi)).max(-offset_hz - band_edge(h)) / rate_hz;
        let hi = band_edge(phi).min(-offset_hz + band_edge(h)) / rate_hz;
        let mut taps = vec![[0.0, 0.0]; (up * taps_per_branch) as usize];
        if hi > lo {
            let t_abs = t_lo.abs().max(t_hi.abs());
            // Half a cycle of e^{j2πνt} per panel, and at least 8 panels per σ.
            let sigma = phi.sigma_hz().min(h.sigma_hz()) / rate_hz;
            let base = libm::ceil((hi - lo) * t_abs * 2.0).max(libm::ceil(8.0 * (hi - lo) / sigma));
            let mut panels = (base as u32).max(16);
            let eval = |panels: u32| -> Vec<[f64; 2]> {
                let mut nodes = band_nodes(phi, h, rate_hz, offset_hz, lo, hi, panels);
                if key.chips.is_some() {
                    nodes.iter_mut().for_each(Node::times_chip);
                }
                let time = |j: i64, i: i64| j as f64 / up as f64 + i as f64;
                let outside = |t: f64| t < t_lo || t > t_hi;
                // Two ways to the same integral. Sampled sources keep the first, so that
                // their rounding, and with it every existing output, stays as it was.
                if key.chips.is_none() {
                    let mut v = Vec::with_capacity(taps.len());
                    for j in 0..up {
                        for i in i_lo..=i_hi {
                            let t = time(j, i);
                            v.push(if outside(t) {
                                [0.0, 0.0]
                            } else {
                                kernel_at(&nodes, t)
                            });
                        }
                    }
                    return v;
                }
                let mut v = kernel_grid(&nodes, up, i_lo, taps_per_branch);
                for (k, v) in v.iter_mut().enumerate() {
                    let k = k as i64;
                    if outside(time(k / taps_per_branch, i_lo + k % taps_per_branch)) {
                        *v = [0.0, 0.0];
                    }
                }
                v
            };
            let mut coarse = eval(panels);
            let mut converged = false;
            for _ in 0..6 {
                let fine = eval(2 * panels);
                let peak = fine
                    .iter()
                    .map(|v| (v[0] * v[0] + v[1] * v[1]).sqrt())
                    .fold(0.0, f64::max);
                let diff = coarse
                    .iter()
                    .zip(&fine)
                    .map(|(a, b)| {
                        let (dr, di) = (a[0] - b[0], a[1] - b[1]);
                        (dr * dr + di * di).sqrt()
                    })
                    .fold(0.0, f64::max);
                coarse = fine;
                panels *= 2;
                if diff <= KERNEL_QUADRATURE_BOUND * peak.max(1e-300) {
                    converged = true;
                    break;
                }
            }
            if !converged {
                return Err(ContinuousError::Quadrature);
            }
            taps = coarse;
        }
        let l1_max = (0..up as usize)
            .map(|j| {
                taps[j * taps_per_branch as usize..(j + 1) * taps_per_branch as usize]
                    .iter()
                    .map(|v| (v[0] * v[0] + v[1] * v[1]).sqrt())
                    .sum::<f64>()
            })
            .fold(0.0, f64::max);
        let by_tap = |part: usize| -> Vec<f64> {
            (0..taps_per_branch as usize)
                .flat_map(|k| (0..up as usize).map(move |j| (j, k)))
                .map(|(j, k)| taps[j * taps_per_branch as usize + k][part])
                .collect()
        };
        let (taps_re, taps_im) = (by_tap(0), by_tap(1));
        let mut chip_sums = Vec::new();
        if key.chips.is_some() {
            let up = up as usize;
            for (g_re, g_im) in taps_re.chunks(8 * up).zip(taps_im.chunks(8 * up)) {
                for pattern in 0..256_u32 {
                    for part in [g_re, g_im] {
                        chip_sums.extend((0..up).map(|j| {
                            part.iter().skip(j).step_by(up).enumerate().fold(
                                0.0,
                                |sum, (b, tap)| {
                                    if (pattern >> b) & 1 == 1 {
                                        sum + tap
                                    } else {
                                        sum - tap
                                    }
                                },
                            )
                        }));
                    }
                }
            }
        }
        Ok(Self {
            key,
            log2_up,
            i_lo,
            taps_per_branch: taps_per_branch as usize,
            taps_re,
            taps_im,
            chip_sums,
            l1_max,
            farrow_error,
            nu_max,
        })
    }

    /// The kernel's identity.
    pub fn key(&self) -> ResampleKey {
        self.key
    }

    /// log2 of the stage-1 oversampling U.
    pub fn log2_up(&self) -> u32 {
        self.log2_up
    }

    /// max over branches of Σ|K|: |z| ≤ l1_max·max|x|.
    pub fn l1_max(&self) -> f64 {
        self.l1_max
    }

    /// The Farrow error bound at the selected U ([`lagrange6_error`] at ν_max).
    pub fn farrow_error(&self) -> f64 {
        self.farrow_error
    }

    /// ν_max, cycles per z sample.
    pub fn nu_max(&self) -> f64 {
        self.nu_max
    }

    /// Native samples of lookahead and history a z point needs: z\[m\] reads
    /// x\[⌊m/U⌋ − i\] for i ∈ [`Self::tap_range`].
    pub fn tap_range(&self) -> (i64, i64) {
        (self.i_lo, self.i_lo + self.taps_per_branch as i64 - 1)
    }

    /// K(j/U + i) for branch j and native tap i (0 outside the support).
    pub fn tap(&self, j: u32, i: i64) -> [f64; 2] {
        let k = i - self.i_lo;
        if (j as usize) >= (1usize << self.log2_up) || k < 0 || k >= self.taps_per_branch as i64 {
            return [0.0, 0.0];
        }
        let at = ((k as usize) << self.log2_up) + j as usize;
        [self.taps_re[at], self.taps_im[at]]
    }

    /// Native sample range `[first, last]` that z points `[m_lo, m_lo + len)` read.
    pub fn source_span(&self, m_lo: i64, len: usize) -> (i64, i64) {
        let (i_lo, i_hi) = self.tap_range();
        let m_hi = m_lo + len as i64 - 1;
        let n_lo = m_lo.div_euclid(1 << self.log2_up);
        let n_hi = m_hi.div_euclid(1 << self.log2_up);
        (n_lo - i_hi, n_hi - i_lo)
    }

    /// Stage 1: z points `[m_lo, m_lo + len)` (absolute grid index, U per native
    /// sample), from the extended source, each summed in f64 over increasing native tap i
    /// and rounded once to f32. `scale` multiplies every point (applied in f64 before
    /// rounding).
    pub fn filter_window(
        &self,
        timeline: &SourceTimeline,
        src: &mut dyn ContinuousSource,
        m_lo: i64,
        len: usize,
        scale: f64,
    ) -> Result<Vec<[f32; 2]>, ContinuousError> {
        if len == 0 {
            return Err(ContinuousError::Range);
        }
        let (first, last) = self.source_span(m_lo, len);
        let mut x = vec![
            [0.0, 0.0];
            usize::try_from(last - first + 1).map_err(|_| ContinuousError::Range)?
        ];
        if !timeline.all_zero(first, last) {
            timeline.read(src, first, &mut x)?;
        }
        let up = 1usize << self.log2_up;
        let mut out = Vec::with_capacity(len);
        // Every point sums its taps in increasing i. The branches of one native sample
        // read the same source samples, so they are summed side by side.
        let mut z = [vec![0.0_f64; up], vec![0.0_f64; up]];
        // For chips: the signs of the eight samples up to and including each one, and how
        // many samples up to it are ±1 without a break.
        let mut chips: Vec<(u8, u32)> = Vec::new();
        if !self.chip_sums.is_empty() {
            let (mut signs, mut run) = (0_u8, 0_u32);
            chips.extend(x.iter().map(|v| {
                signs = (signs << 1) | u8::from(v[0] > 0.0);
                run = if v[0].abs() == 1.0 && v[1] == 0.0 {
                    run + 1
                } else {
                    0
                };
                (signs, run)
            }));
        }
        let mut m = m_lo;
        while out.len() < len {
            let n = m.div_euclid(up as i64);
            let j0 = m.rem_euclid(up as i64) as usize;
            let j1 = up.min(j0 + len - out.len());
            let [re, im] = &mut z;
            let (re, im) = (&mut re[j0..j1], &mut im[j0..j1]);
            re.fill(0.0);
            im.fill(0.0);
            // The sample of tap 0, and those of the later taps before it.
            let newest = (n - self.i_lo - first) as usize;
            let by_eights = chips
                .get(newest)
                .is_some_and(|c| c.1 as usize >= self.taps_per_branch);
            if by_eights {
                // All ±1, so sum eight taps at a time. The choice depends only on the
                // samples this point reads, never on where the window starts.
                for (g, table) in self.chip_sums.chunks_exact(512 * up).enumerate() {
                    let at = 2 * up * usize::from(chips[newest - 8 * g].0);
                    let (t_re, t_im) = table[at..at + 2 * up].split_at(up);
                    for (z, t) in re.iter_mut().zip(&t_re[j0..j1]) {
                        *z += t;
                    }
                    for (z, t) in im.iter_mut().zip(&t_im[j0..j1]) {
                        *z += t;
                    }
                }
            }
            let single = if by_eights { 0 } else { self.taps_per_branch };
            for k in 0..single {
                // x index n − i with i = i_lo + k, as an offset into the buffer.
                let v = x[(n - (self.i_lo + k as i64) - first) as usize];
                let row = k * up + j0..k * up + j1;
                let (t_re, t_im) = (&self.taps_re[row.clone()], &self.taps_im[row]);
                let sums = re.iter_mut().zip(im.iter_mut()).zip(t_re.iter().zip(t_im));
                if v[1] == 0.0 {
                    // The products with zero would change no bit of the sums.
                    for ((re, im), (a, b)) in sums {
                        *re += v[0] * a;
                        *im += v[0] * b;
                    }
                } else {
                    for ((re, im), (a, b)) in sums {
                        *re += v[0] * a - v[1] * b;
                        *im += v[0] * b + v[1] * a;
                    }
                }
            }
            for (re, im) in re.iter().zip(im.iter()) {
                let (re, im) = (re * scale, im * scale);
                if !(re.is_finite() && im.is_finite())
                    || re.abs() > f64::from(f32::MAX)
                    || im.abs() > f64::from(f32::MAX)
                {
                    return Err(ContinuousError::Range);
                }
                out.push([re as f32, im as f32]);
            }
            m += (j1 - j0) as i64;
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generated_period_is_built_once_and_read_across_halos() {
        let mut calls = Vec::new();
        let mut src = MemorySource::generate(3, |n| {
            calls.push(n);
            [n as f64, 0.]
        })
        .unwrap();
        let timeline = SourceTimeline {
            len: 3,
            policy: EndPolicy::Loop,
        };
        let mut out = [[0.; 2]; 6];
        for first in [2, 302, 2, -1] {
            timeline.read(&mut src, first, &mut out).unwrap();
            assert_eq!(
                out.map(|x| x[0]),
                [if first < 0 { 0. } else { 2. }, 0., 1., 2., 0., 1.]
            );
        }
        assert_eq!(calls, [0, 1, 2]);
        assert!(MemorySource::generate(1, |_| [f64::NAN, 0.]).is_err());
        assert!(MemorySource::multitone(4, &[2]).is_err());
        let x = MemorySource::multitone(7, &[-3, 1]).unwrap();
        for (n, pair) in x.0.iter().enumerate() {
            let a = core::f64::consts::TAU * n as f64 / 7.;
            let (s, c) = libm::sincos(a);
            let (t, d) = libm::sincos(-3. * a);
            assert!((pair[0] - (c + d) * 0.5).abs() < 1e-7);
            assert!((pair[1] - (s + t) * 0.5).abs() < 1e-7);
        }
    }

    fn rate(hz: u64) -> SampleRate {
        SampleRate::from_hz(hz).unwrap()
    }

    fn spec(bw_hz: i64, stop_hz: i64) -> ResponseSpec {
        ResponseSpec {
            passband_edge_uhz: bw_hz * 500_000,
            stopband_edge_uhz: stop_hz * 500_000,
            stopband_atten_mdb: 80_000,
            group_delay_ps: 0,
        }
    }

    fn phi_2m() -> TapResponse {
        source_response(rate(2_000_000), spec(1_600_000, 2_000_000)).unwrap()
    }

    fn rx_16m(gd_ps: i64) -> TapResponse {
        TapResponse::new(
            TapKind::VirtualReceiver,
            ResponseSpec {
                group_delay_ps: gd_ps,
                ..spec(12_000_000, 15_000_000)
            },
            rate(16_000_000),
            1_090_000_000_000_000,
        )
        .unwrap()
    }

    #[test]
    fn lagrange_error_matches_the_design_table() {
        // Values computed independently in the planning notes.
        assert!((lagrange6_error(0.5 / 16.0) - 2.78e-7).abs() < 0.02e-7);
        assert!((lagrange6_error(0.5 / 8.0) - 1.75e-5).abs() < 0.02e-5);
        assert!(lagrange6_error(0.0) < 1e-15);
    }

    #[test]
    fn kernel_spectrum_is_phi_times_shifted_h() {
        // A tone through stage 1 has gain Φ(f)·H(f + Δf): DTFT of each branch at ν.
        let phi = phi_2m();
        let h = rx_16m(1_000_000);
        let offset = 5_000_000_000_000; // +5 MHz
        let k = ResampleKernel::build(&phi, &h, offset).unwrap();
        assert!(k.log2_up() <= 4 && k.farrow_error() <= FARROW_ERROR_BOUND);
        let (i_lo, i_hi) = k.tap_range();
        for f in [-700_000.0, 0.0, 300_000.0, 790_000.0] {
            let nu = f / 2e6;
            for j in [0u32, 1] {
                let frac = f64::from(j) / f64::from(1u32 << k.log2_up());
                // z(n + frac) for x[n] = e^{j2πνn}: Σ_i e^{j2πν(n−i)}K(frac+i)
                // = e^{j2πν(n+frac)}·G with G = Σ_i K(frac+i)e^{−j2πν(i+frac)}.
                let (mut re, mut im) = (0.0, 0.0);
                for i in i_lo..=i_hi {
                    let t = k.tap(j, i);
                    let (s, c) =
                        libm::sincos(-2.0 * core::f64::consts::PI * nu * (i as f64 + frac));
                    re += t[0] * c - t[1] * s;
                    im += t[0] * s + t[1] * c;
                }
                let (hr, hi) = h.response(f + 5e6);
                let a = phi.magnitude(f);
                let (er, ei) = (re - a * hr, im - a * hi);
                assert!((er * er + ei * ei).sqrt() < 2e-7, "f = {f}, j = {j}");
            }
        }
    }

    #[test]
    fn out_of_band_kernel_is_zero() {
        let phi = phi_2m();
        let h = rx_16m(0);
        // 60 MHz away: no overlap at all.
        let k = ResampleKernel::build(&phi, &h, -60_000_000_000_000).unwrap();
        assert_eq!(k.l1_max(), 0.0);
    }

    #[test]
    fn timeline_padding_and_loop() {
        let mut src = MemorySource((0..5).map(|i| [f64::from(i), 0.0]).collect());
        let mut out = vec![[9.0, 9.0]; 14];
        let lp = SourceTimeline {
            len: 5,
            policy: EndPolicy::Loop,
        };
        lp.read(&mut src, -2, &mut out).unwrap();
        let re: Vec<f64> = out.iter().map(|v| v[0]).collect();
        assert_eq!(re, [0., 0., 0., 1., 2., 3., 4., 0., 1., 2., 3., 4., 0., 1.]);
        let zp = SourceTimeline {
            len: 5,
            policy: EndPolicy::ZeroPad,
        };
        zp.read(&mut src, 3, &mut out).unwrap();
        assert_eq!(out[0][0], 3.0);
        assert!(out[2..].iter().all(|v| *v == [0.0, 0.0]));
        assert!(zp.all_zero(5, 100) && zp.all_zero(-9, -1) && !lp.all_zero(5, 6));
        let st = SourceTimeline {
            len: 5,
            policy: EndPolicy::Stop,
        };
        assert!(!st.exhausted(4 << 32) && st.exhausted((4 << 32) + 1));
        assert!(!zp.exhausted(1 << 40));
    }

    #[test]
    fn windows_agree_bit_for_bit_where_they_overlap() {
        let phi = phi_2m();
        let h = rx_16m(250_000);
        let k = ResampleKernel::build(&phi, &h, 1_234_000_000).unwrap();
        let x: Vec<[f64; 2]> = (0..400)
            .map(|n| {
                let t = f64::from(n);
                [libm::cos(0.3 * t + 0.001 * t * t), libm::sin(0.2 * t)]
            })
            .collect();
        let mut src = MemorySource(x);
        let tl = SourceTimeline {
            len: 400,
            policy: EndPolicy::Loop,
        };
        let a = k.filter_window(&tl, &mut src, -40, 3000, 1.0).unwrap();
        let b = k.filter_window(&tl, &mut src, 1111, 777, 1.0).unwrap();
        assert_eq!(&a[1151..1151 + 777], &b[..]);
        // Looping: z repeats with period N·U once both points are past the onset.
        let p = 400 * (1usize << k.log2_up());
        let c = k
            .filter_window(&tl, &mut src, 1111 + p as i64, 777, 1.0)
            .unwrap();
        assert_eq!(b, c);
    }

    /// Chips through the resampling kernel equal the same chips drawn with the pulse
    /// renderer's step responses, which come from a separate integral.
    #[test]
    fn chips_match_the_edge_tables() {
        use crate::edge::{EdgeShape, build_edge_table};
        let chip_rate = rate(1_023_000);
        // The satellite's band limit is flat over the whole receiver band.
        let phi = source_response(rate(40_920_000), spec(20_460_000, 30_690_000)).unwrap();
        let (h_rate, offset_uhz) = (4_000_000, -3_500_000_000);
        let h = TapResponse::new(
            TapKind::VirtualReceiver,
            spec(3_000_000, 4_000_000),
            rate(h_rate),
            1_575_420_000_000_000,
        )
        .unwrap();
        let k = ResampleKernel::build_chips(chip_rate, &phi, &h, offset_uhz).unwrap();
        assert_eq!(k.log2_up(), 6);
        assert!(k.farrow_error() <= FARROW_ERROR_BOUND);
        assert_ne!(
            k.key(),
            ResampleKernel::build(&phi, &h, offset_uhz).unwrap().key()
        );

        let edge = build_edge_table(&h, EdgeShape::Linear { rise_ps: 0 }, offset_uhz).unwrap();
        let step = |chips: f64| -> [f64; 2] {
            let u = chips / 1.023e6 * h_rate as f64 - edge.u_lo as f64 / 4_294_967_296.0;
            let x = u * f64::from(1u32 << edge.log2_res);
            let last = edge.points.len() - 1;
            if x <= 0.0 {
                return [0.0; 2];
            }
            let i = (x as usize).min(last);
            let (a, b) = (edge.points[i], edge.points[(i + 1).min(last)]);
            let f = (x - i as f64).min(1.0);
            [0, 1].map(|c| f64::from(a[c]) * (1.0 - f) + f64::from(b[c]) * f)
        };
        let chips: Vec<[f64; 2]> = (0..200_u32)
            .map(|n| [if n * n % 7 < 3 { 1.0 } else { -1.0 }, 0.0])
            .collect();
        let timeline = SourceTimeline {
            len: 200,
            policy: EndPolicy::ZeroPad,
        };
        let z = k
            .filter_window(
                &timeline,
                &mut MemorySource(chips.clone()),
                64 * 90,
                640,
                1.0,
            )
            .unwrap();
        let mut worst = 0.0_f64;
        for (m, z) in z.iter().enumerate().step_by(5) {
            let w = 90.0 + m as f64 / 64.0;
            let mut want = [0.0; 2];
            for (n, x) in chips.iter().enumerate() {
                let (on, off) = (step(w - n as f64), step(w - n as f64 - 1.0));
                for c in 0..2 {
                    want[c] += x[0] * (on[c] - off[c]);
                }
            }
            for c in 0..2 {
                worst = worst.max((f64::from(z[c]) - want[c]).abs());
            }
        }
        assert!(worst < 2e-5, "{worst}");
    }

    /// Only chip sources can need more than 16 points per native sample, so raising the
    /// limit left every other kernel as it was.
    #[test]
    fn sampled_sources_never_exceed_sixteen_points() {
        let r = rate(2_000_000);
        assert_eq!(max_log2_up(r, &spec(1_600_000, 2_000_000)), 4);
        let l1 = spec(20_460_000, 30_690_000);
        assert_eq!(max_log2_up(rate(1_023_000), &l1), MAX_LOG2_UP);
    }
}
