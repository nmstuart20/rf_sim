//! Light-time path geometry and per-block polynomial fitting (prompt 9, contracts §14).
//!
//! For one path (an emitter's transmitter trajectory into a receiver trajectory) and
//! one block of a render target, [`fit_path`] produces the fixed-point polynomials the
//! renderer evaluates: delay, retarded waveform coordinate, carrier phase and
//! amplitude, as one or more [`Segment`]s that tile the block.
//!
//! # Exact model at a sample
//!
//! Sample k of the block is acquired at `t = ClockMap.instant(n0 + k)` (Q64.64 ps, the
//! fraction kept). The light time τ solves `|r_rx(t) − r_tx(t − τ)| = c·τ` in ECI
//! ([`iqsim_geo::light_time::solve_receive`]), with its rate τ̇ = dτ/dt. Then:
//!
//! - **delay** `τ·F_s` target samples;
//! - **phase** `φ = f_off·t − f_e·τ` cycles, evaluating CW geometry at
//!   `t − τ_g` with the instantaneous offset `f_inst = f_off − f_e·τ̇`. The exact
//!   value is computed with modular integers only: [`OffsetFrequency::phase_at`] for
//!   `f_off·t`, and [`carrier_phase`] (an exact integer product of the µHz carrier and
//!   τ as Q64.64 ps) for `f_e·τ`. No absolute time or large cycle count ever meets a
//!   floating-point product;
//! - **waveform coordinate** `F·(t − t_ref) − F·τ` (F the coordinate rate: the target
//!   rate for pulses, the native rate for continuous sources), as an exact Q32.32
//!   integer: the interval in exact rational arithmetic minus `F·τ` rounded once;
//! - **amplitude** `√(P·R₀)·λ/(4π·c·τ)` volts (Friis with unit gains at the light-time
//!   range), times `|H(f_inst)|` for CW.
//!
//! With propagation enabled, [`PathModel::exact_paths`] evaluates the direct
//! path and an optional reflected path at a geometry query (contracts §26.6).
//! Each uses its own light time and Doppler in the same exact model.
//!
//! # Fit
//!
//! An interval of n samples is interpolated by a cubic in the segment-local index j
//! through 4 **Chebyshev–Lobatto nodes** `u = 0, ¼, ¾, 1` (`j = round(u·(n − 1))`,
//! duplicates dropped for short intervals, so the degree is ≤ min(3, n − 1)). The
//! nodes are the extrema of the degree-3 Chebyshev polynomial, which include the
//! interval ends, so neighbouring segments and blocks join at exactly evaluated
//! values. Each quantity is fitted as its *variation* from the first node, then:
//!
//! - delay: D0 = τ₀·F_s, D1..D3 from the variation;
//! - phase: D0 is the exact modular phase at j = 0, D1..D3 from the variation in f64;
//! - coordinate: the exact Q32.32 value at j = 0 is kept separately as an i128 (the
//!   caller rebases it), D1..D3 from the variation;
//! - amplitude: an f32 cubic in `x = f32(j)·f32(1/n)` (the kernel's own x).
//!
//! # Checks and refinement (contracts §14.3)
//!
//! Every fit is compared with the exact model at 15 points: the ends, the inner nodes,
//! the three extrema of the nodal polynomial `ω(u) = u(u − ¼)(u − ¾)(u − 1)` (u = ½
//! and ½ ± √(5/32)), where the interpolation error of a smooth function peaks, and the
//! eight odd sixteenths. The fixed-point polynomials are evaluated exactly as the
//! kernel does. An interval is accepted when every residual is at most a quarter of
//! its budget ([`FIT_MARGIN`]): delay 10⁻³ samples, phase 10⁻² rad, coordinate 10⁻³
//! target samples, amplitude 0.01 dB. Point checks are not a proof between points;
//! the margin is the conservative part: on an interval without known discontinuities
//! the error is ≈ f⁽⁴⁾/24·ω(u)·T⁴, so it stays inside the budget unless f⁽⁴⁾ varies by
//! more than 4× across the interval. Otherwise the interval is split in half and both
//! halves are fitted again, down to [`MAX_REFINE_DEPTH`] halvings; beyond that the fit
//! fails ([`FitError::Budget`]).
//!
//! Before any refinement, the block is split at the receiver's trajectory knots and at
//! the transmitter's knots mapped from emission to receive time
//! ([`iqsim_geo::light_time::solve_emit`]): a jerk discontinuity is never inside a
//! fitted interval. Every split is logged ([`Split`]).
//!
//! # Antennas (prompt 10, contracts §15.6)
//!
//! With [`PathModel::antennas`], the trajectories are the antennas' phase centres and
//! every sample carries the path's complex gain `c` ([`LinkAntennas::evaluate`]): the
//! amplitude is multiplied by |c| and the phase gains arg c.
//!
//! - **Signed amplitude.** The fit carries `c` as a signed real amplitude times a
//!   continuous phase branch: at each node the branch ψ or ψ + π that continues the
//!   previous node's is taken, and the amplitude's sign follows. A real pattern that
//!   passes through zero (a dipole's axis, a monopulse difference null) is then smooth,
//!   with no π step in the phase.
//! - **Residuals compare complex values.** Where the exact amplitude is at or above the
//!   null floor `V_ref·10⁻²` (`V_ref` = Friis at the light-time range with both
//!   antennas at peak gain, matched, unblocked, contracts §2), the amplitude error is
//!   relative and the phase error is arg(fit / exact). Below the floor only the complex
//!   error |fit − exact| is checked, against 10⁻⁵·V_ref: phase is never demanded at a
//!   zero.
//! - **Discontinuities.** A pattern region or a blockage flag ([`GainState`]) that
//!   differs between two adjacent check points is bisected to the first sample in the
//!   new state, and the interval is split there ([`SplitReason::Blockage`],
//!   [`SplitReason::PatternRegion`]); no polynomial is fitted across a shadow step or a
//!   pattern edge. So that narrow features are not stepped over, the direction in each
//!   antenna frame may move at most [`ANGULAR_STEP_MAX_RAD`] between adjacent check
//!   points ([`Residuals::angular_step`]); a feature narrower than that can still be
//!   missed (a declared limit).
//! - **Boundaries.** [`PathModel::boundaries`] are effective parameter changes at
//!   receive or emission time; the latter are mapped to receive time like transmitter
//!   knots. Each is a split ([`SplitReason::Boundary`]).
//!
//! # Propagation paths (prompt 23h, contracts §26.7)
//!
//! [`fit_paths`] fits a link's direct ray and its reflection independently, with the
//! same nodes, checks, refinement and gain-state splits as [`fit_path`], and the
//! direct V_ref at the block start for both. Terrain is sampled only by full queries
//! on a fixed grid of update instants ([`Surveys`]); between them each sample uses
//! the held state of its stretch ([`Track`], [`Held`]): interpolated direct
//! diffraction and the reflector re-solved in closed form. Topology changes are cut
//! at their first sample in the new state ([`SplitReason::LosCrossing`],
//! [`SplitReason::ReflectionAppears`], [`SplitReason::ReflectionDisappears`],
//! [`SplitReason::ReflectionSwitch`]); an obstructed direct ray is also cut where its
//! interpolation changes slope ([`SplitReason::TerrainUpdate`]). A reflection has
//! segments only where it is present. A change that starts and ends between two
//! update instants is not seen (a declared limit, like the angular step).

use std::fmt;
use std::sync::Arc;

use iqsim_antenna::C64;
use iqsim_antenna::link::{GainState, LinkAntennas, LinkGain};
use iqsim_core::{
    AcqInstant, ClockMap, DelayPoly, NumericError, OffsetFrequency, Phase, PhasePoly, SampleIndex,
    SampleRate, TapResponse, TimeError, TruthTime,
};
use iqsim_geo::atmosphere::delay::{AtmosphereModel, Excess};
use iqsim_geo::light_time::{self, LightTime};
use iqsim_geo::{GeoError, Trajectory, Vec3};

use iqsim_worklist::AmplitudePoly;

mod excess;
mod paths;
mod track;
mod visibility;
use excess::emission_cuts;
pub use excess::{EXCESS_SPREAD_PS, direct_excess, reflected_excess};
pub(crate) use excess::{
    direct_elevation, excess_spread_ps, receiver_elevation, reflected_elevation,
};
pub use paths::{
    ExactPath, FULL_QUERY_ROUNDS, HELD_EXCESS_SLACK_PS, Held, Interaction, LinkPaths,
    MAX_REFLECTED_EXCESS_PS, PathSolution, Propagation,
};
pub use track::{Piece, Surveys, TERRAIN_UPDATE_PS, Track};
pub(crate) use visibility::{VISIBILITY_STEP_PS, visible, visible_at};

/// Delay budget, target samples (contracts §10).
pub const DELAY_BUDGET_SAMPLES: f64 = 1e-3;
/// Carrier-phase budget, radians (contracts §10).
pub const PHASE_BUDGET_RAD: f64 = 1e-2;
/// Amplitude budget above the null floor: 0.01 dB as a relative error,
/// 10^(0.01/20) − 1 rounded down.
pub const AMPLITUDE_BUDGET_REL: f64 = 1.1519e-3;
/// A fit is accepted when every residual is at most budget / `FIT_MARGIN`.
pub const FIT_MARGIN: f64 = 4.0;
/// Most halvings of one knot-free interval before the fit fails. A satellite's long grid
/// cell gets three more, which take it to a cell of a millisecond.
pub const MAX_REFINE_DEPTH: u32 = 12;

/// The null floor relative to V_ref (contracts §2): amplitude and phase are checked at
/// or above it, the complex error below it.
pub const NULL_FLOOR_REL: f64 = 1e-2;
/// Complex-gain error bound below the null floor, relative to V_ref (contracts §2).
pub const BELOW_FLOOR_ABS_REL: f64 = 1e-5;
/// Largest move of the direction in an antenna frame between adjacent check points,
/// radians (0.25°).
pub const ANGULAR_STEP_MAX_RAD: f64 = 0.25 * core::f64::consts::PI / 180.0;

/// Fit nodes in u ∈ [0, 1]: the degree-3 Chebyshev–Lobatto points.
pub const NODES: [f64; 4] = [0.0, 0.25, 0.75, 1.0];

/// Check points in u ∈ [0, 1] (module docs).
pub const CHECKS: [f64; 15] = [
    0.0,
    0.0625,
    0.104_715_292_478_522_3,
    0.1875,
    0.25,
    0.3125,
    0.4375,
    0.5,
    0.5625,
    0.6875,
    0.75,
    0.8125,
    0.895_284_707_521_477_7,
    0.9375,
    1.0,
];

const TWO_POW_32: f64 = 4_294_967_296.0;
const TWO_POW_64: f64 = 18_446_744_073_709_551_616.0;

/// The two ends of a path.
#[derive(Clone, Debug)]
pub struct PathGeometry {
    /// Receiver trajectory (receive instants).
    pub rx: Arc<dyn Trajectory>,
    /// Transmitter trajectory (emission instants; normally a
    /// [`iqsim_geo::trajectory::Lookback`] so light time can look before its start).
    pub tx: Arc<dyn Trajectory>,
}

impl PathGeometry {
    /// The light-time solution for the sample acquired at `t`.
    pub fn at(&self, t: AcqInstant) -> Result<LightTime, GeoError> {
        light_time::solve_receive(&*self.rx, &*self.tx, t)
    }
}

/// How a path's waveform coordinate is measured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CoordModel {
    /// Coordinate rate F (target rate for pulses, native rate for continuous sources).
    pub rate: SampleRate,
    /// Origin `t_ref` of the source segment (emission reference or sample-0 time).
    pub origin: TruthTime,
}

impl CoordModel {
    fn rate_hz(&self) -> f64 {
        self.rate.num() as f64 / self.rate.den() as f64
    }
}

/// Everything the fit needs about one path into one target.
#[derive(Clone, Debug)]
pub struct PathModel<'a> {
    /// The two trajectories.
    pub geometry: &'a PathGeometry,
    /// Emitter carrier f_e, µHz.
    pub carrier_uhz: i64,
    /// f_off = f_e − f_c, exact.
    pub offset: OffsetFrequency,
    /// f_off, Hz.
    pub offset_hz: f64,
    /// Target sample rate.
    pub target_rate: SampleRate,
    /// The waveform coordinate, if the emission has one (pulses, continuous).
    pub coord: Option<CoordModel>,
    /// f_off, µHz (the nominal response offset).
    pub offset_uhz: i64,
    /// For CW: the target response, folded at the instantaneous offset with its group
    /// delay applied exactly (the geometry is evaluated at `t − τ_g`).
    pub fold: Option<&'a TapResponse>,
    /// Pulses and continuous sources: the target response their tables and kernels are
    /// built from at a segment's Doppler-shifted offset ([`Segment::offset_uhz`]), and
    /// the largest |f_inst − offset| that keeps the response error within a quarter of
    /// the budgets ([`doppler_tolerance_hz`]). `None` for CW.
    pub filtered: Option<(&'a TapResponse, f64)>,
    /// The atmosphere that delays this path (contracts §32), or `None` for vacuum.
    pub atmosphere: Option<&'a AtmosphereModel>,
    /// A navigation satellite's clock and visibility (contracts §33), or `None` for a
    /// transmitter on true time that is always received.
    pub satellite: Option<&'a crate::gnss::Satellite>,
    /// Amplitude × range: `√(P·R₀)·λ/(4π)`, V·m.
    pub volts_m: f64,
    /// The path's antennas, with `geometry` on their phase centres. `None`: isotropic
    /// at the platform origins, gain exactly 1 (module docs).
    pub antennas: Option<&'a LinkAntennas>,
    /// Effective parameter changes that must be segment boundaries.
    pub boundaries: &'a [Boundary],
}

/// Which end's clock a [`Boundary`] is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum BoundarySide {
    /// An emission instant (transmitter side): mapped to receive time by light time.
    Emit,
    /// A receive instant.
    Receive,
}

/// An effective parameter change: no fitted interval may cross it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Boundary {
    /// When it takes effect.
    pub at: TruthTime,
    /// On which clock.
    pub side: BoundarySide,
}

/// Fit residuals (maximum over the check points).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Residuals {
    /// Delay, target samples.
    pub delay_samples: f64,
    /// Carrier phase, radians.
    pub phase_rad: f64,
    /// Waveform coordinate, target samples (0 without a coordinate).
    pub coord_samples: f64,
    /// Amplitude: relative above the null floor; below it the error over
    /// 10⁻⁵·V_ref/[`AMPLITUDE_BUDGET_REL`] (so the acceptance is the contracts §2
    /// absolute bound there).
    pub amplitude_rel: f64,
    /// Response mismatch from Doppler: for CW the largest change of |H| between the
    /// interval's instantaneous offsets and its key, relative (as `amplitude_rel`); for
    /// pulses and continuous sources the largest |f_inst − key| over the budget's
    /// tolerance (accepted at ≤ 1).
    pub response: f64,
    /// Largest move of the direction in either antenna frame between adjacent check
    /// points, over [`ANGULAR_STEP_MAX_RAD`] (accepted at ≤ 1; 0 without antennas).
    pub angular_step: f64,
}

impl Residuals {
    /// The componentwise maximum.
    pub fn max(self, o: Self) -> Self {
        Self {
            delay_samples: self.delay_samples.max(o.delay_samples),
            phase_rad: self.phase_rad.max(o.phase_rad),
            coord_samples: self.coord_samples.max(o.coord_samples),
            amplitude_rel: self.amplitude_rel.max(o.amplitude_rel),
            response: self.response.max(o.response),
            angular_step: self.angular_step.max(o.angular_step),
        }
    }

    /// Whether every residual is within budget / [`FIT_MARGIN`].
    pub fn accepted(&self) -> bool {
        self.delay_samples <= DELAY_BUDGET_SAMPLES / FIT_MARGIN
            && self.phase_rad <= PHASE_BUDGET_RAD / FIT_MARGIN
            && self.coord_samples <= DELAY_BUDGET_SAMPLES / FIT_MARGIN
            && self.amplitude_rel <= AMPLITUDE_BUDGET_REL / FIT_MARGIN
            && self.response <= 1.0
            && self.angular_step <= 1.0
    }
}

impl fmt::Display for Residuals {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "delay {:.3e} samples, phase {:.3e} rad, coordinate {:.3e} samples, amplitude {:.3e}, response {:.3e}, angular step {:.3e}",
            self.delay_samples,
            self.phase_rad,
            self.coord_samples,
            self.amplitude_rel,
            self.response,
            self.angular_step
        )
    }
}

/// A fitted waveform coordinate: the exact Q32.32 value at the segment start, and the
/// variation polynomial (D0 = 0).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Coord {
    /// Exact coordinate at j = 0, Q32.32 bits in the coordinate's units.
    pub start: i128,
    /// `w(j) − w(0)`, Q32.96 registers. D0 is 0, or the fraction of a coordinate bit
    /// that `start` leaves out when the segment is a part of a longer fit.
    pub variation: DelayPoly,
}

impl Coord {
    /// The coordinate at segment index j, Q32.32 bits (as the kernel computes it).
    pub fn at(&self, j: u64) -> Result<i128, NumericError> {
        Ok(self.start + i128::from(self.variation.eval(j)?.to_bits()))
    }
}

/// One fitted interval of a block.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Segment {
    /// Block-local index of the first sample.
    pub first: u64,
    /// Samples.
    pub len: u64,
    /// Delay, target samples.
    pub delay: DelayPoly,
    /// Carrier phase.
    pub phase: PhasePoly,
    /// Waveform coordinate, if the path has one.
    pub coord: Option<Coord>,
    /// Amplitude, volts.
    pub amplitude: AmplitudePoly,
    /// Offset the segment's edge tables or resampling kernel are built at, µHz: f_off
    /// plus the interval's Doppler shift rounded to the tolerance grid (exactly f_off
    /// when there is no Doppler). Unused for CW.
    pub offset_uhz: i64,
    /// Worst residuals at the check points.
    pub residuals: Residuals,
}

impl Segment {
    /// The samples `[from, to)` of this segment, counted from its first, as a segment
    /// that starts at `first`. Every value keeps its bits, for an amplitude that is
    /// constant.
    fn part(&self, from: u64, to: u64, first: u64) -> Result<Self, NumericError> {
        let len = to - from;
        let coord = match &self.coord {
            Some(c) => {
                let variation = c.variation.tail(from, len)?;
                let mut regs = variation.registers();
                let whole = regs[0].hi as i64;
                regs[0].hi = 0;
                Some(Coord {
                    start: c.start + i128::from(whole),
                    variation: DelayPoly::from_registers(regs, len)?,
                })
            }
            None => None,
        };
        debug_assert_eq!(self.amplitude.c[1..], [0.0; 3]);
        Ok(Self {
            first,
            len,
            delay: self.delay.tail(from, len)?,
            phase: self.phase.tail(from, len)?,
            coord,
            amplitude: AmplitudePoly::constant(self.amplitude.c[0], len),
            offset_uhz: self.offset_uhz,
            residuals: self.residuals,
        })
    }
}

/// Why a block's path was split.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SplitReason {
    /// A receiver trajectory knot.
    ReceiverKnot,
    /// A transmitter trajectory knot, mapped to receive time.
    TransmitterKnot,
    /// The fit missed its budget; the interval was halved.
    Refine,
    /// A blockage flag changes: the first sample in the new state.
    Blockage,
    /// A pattern region changes (a pattern edge or kink): the first sample in the new
    /// region.
    PatternRegion,
    /// An effective parameter change ([`Boundary`]).
    Boundary,
    /// The direct ray becomes obstructed or clear (contracts §26.7).
    LosCrossing,
    /// A reflection becomes visible: the first sample with it.
    ReflectionAppears,
    /// A reflection ends: the first sample without it.
    ReflectionDisappears,
    /// The reflection moves to a different specular solution while present.
    ReflectionSwitch,
    /// A terrain update instant or stretch end where an obstructed direct ray's
    /// interpolated diffraction loss changes slope.
    TerrainUpdate,
    /// An atmospheric model's formula or slope changes, for example a Klobuchar day or
    /// night boundary or an IONEX grid cell (contracts §32.1).
    Atmosphere,
    /// The receiver starts or stops seeing a navigation satellite (contracts §33.5).
    Visibility,
}

impl SplitReason {
    /// Name used in logs and the truth record.
    pub const fn name(self) -> &'static str {
        match self {
            Self::ReceiverKnot => "rx_knot",
            Self::TransmitterKnot => "tx_knot",
            Self::Refine => "refine",
            Self::Blockage => "blockage",
            Self::PatternRegion => "pattern_region",
            Self::Boundary => "boundary",
            Self::LosCrossing => "los_crossing",
            Self::ReflectionAppears => "reflection_appears",
            Self::ReflectionDisappears => "reflection_disappears",
            Self::ReflectionSwitch => "reflection_switch",
            Self::TerrainUpdate => "terrain_update",
            Self::Atmosphere => "atmosphere",
            Self::Visibility => "visibility",
        }
    }
}

/// One split of one block's path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Split {
    /// Block-local index where the later interval starts.
    pub at: u64,
    /// Why.
    pub reason: SplitReason,
    /// For a refinement: the residuals of the interval that was halved.
    pub residuals: Option<Residuals>,
    /// For a refinement, blockage or pattern-region split: the interval that was split
    /// (first sample and length).
    pub interval: Option<(u64, u64)>,
}

/// A fit failure.
#[derive(Clone, Debug, PartialEq)]
pub enum FitError {
    /// Geometry (light time, trajectory) failed.
    Geo(GeoError),
    /// A fixed-point conversion failed.
    Numeric(NumericError),
    /// A clock or index operation failed.
    Time(TimeError),
    /// The delay leaves the Q32.32 range (with the contracts §1.3 margin).
    DelayRange {
        /// Delay, target samples.
        samples: f64,
    },
    /// The budget could not be met at the refinement limit.
    Budget {
        /// Block-local first sample of the failing interval.
        first: u64,
        /// Its length.
        len: u64,
        /// Its residuals.
        residuals: Residuals,
    },
}

impl fmt::Display for FitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Geo(e) => e.fmt(f),
            Self::Numeric(e) => e.fmt(f),
            Self::Time(e) => e.fmt(f),
            Self::DelayRange { samples } => {
                write!(
                    f,
                    "path delay {samples} samples is outside the Q32.32 range"
                )
            }
            Self::Budget {
                first,
                len,
                residuals,
            } => write!(
                f,
                "the geometry fit misses its budget after at least {MAX_REFINE_DEPTH} halvings \
                 (samples {first}..{} of the block: {residuals})",
                first + len
            ),
        }
    }
}

impl std::error::Error for FitError {}

impl From<GeoError> for FitError {
    fn from(e: GeoError) -> Self {
        Self::Geo(e)
    }
}
impl From<NumericError> for FitError {
    fn from(e: NumericError) -> Self {
        Self::Numeric(e)
    }
}
impl From<TimeError> for FitError {
    fn from(e: TimeError) -> Self {
        Self::Time(e)
    }
}

/// `f_e·τ` mod 1 cycle, in 2⁻⁶⁴ cycle units, floored: `⌊f_uhz·d / 10¹⁸⌋ mod 2⁶⁴` with d
/// = τ as Q64.64 ps ([`light_time::seconds_to_q64_ps`]). Exact for the given τ: a
/// 64 × 128-bit product in three 64-bit limbs, then long division by 10¹⁸ < 2⁶⁰.
pub fn carrier_phase(carrier_uhz: i64, tau_s: f64) -> Result<Phase, FitError> {
    let d = light_time::seconds_to_q64_ps(tau_s)?;
    if carrier_uhz < 0 || d < 0 {
        return Err(FitError::Numeric(NumericError::OutOfRange));
    }
    let f = carrier_uhz as u128;
    let d = d as u128;
    let (d_hi, d_lo) = (d >> 64, d & u128::from(u64::MAX));
    let lo = f * d_lo;
    let hi = f * d_hi;
    let mid = (lo >> 64) + (hi & u128::from(u64::MAX));
    let limbs = [
        (hi >> 64) + (mid >> 64),
        mid & u128::from(u64::MAX),
        lo & u128::from(u64::MAX),
    ];
    const D: u128 = 1_000_000_000_000_000_000;
    let mut r: u128 = 0;
    let mut q: u128 = 0;
    for limb in limbs {
        let cur = (r << 64) | limb;
        q = cur / D;
        r = cur % D;
    }
    Ok(Phase::from_bits(q as u64))
}

/// [`carrier_phase`] for a delay of either sign. A carrier can arrive ahead of a very
/// short path through a dense ionosphere.
fn signed_carrier_phase(carrier_uhz: i64, tau_s: f64) -> Result<Phase, FitError> {
    if tau_s < 0.0 {
        Ok(Phase::ZERO.wrapping_sub(carrier_phase(carrier_uhz, -tau_s)?))
    } else {
        carrier_phase(carrier_uhz, tau_s)
    }
}

/// Q32.32 samples at `rate` in the interval `ps + frac·2⁻⁶⁴` picoseconds:
/// ⌊dt·num/(den·10¹²)·2³²⌋ to within one unit (the low 32 bits of the fractional
/// product are dropped).
///
/// The whole picoseconds come separately (review fix: two instants ±100 days apart
/// overflow a single Q64.64 i128). |ps| < 2⁶⁵, so `ps·num` < 2¹¹³, and the remainder
/// pieces stay below 2¹⁰⁵: no intermediate leaves i128.
pub(crate) fn interval_to_q32(ps: i128, frac: u64, rate: SampleRate) -> i128 {
    let frac = u128::from(frac);
    let num = i128::from(rate.num());
    let d = i128::from(rate.den()) * 1_000_000_000_000;
    let a = ps * num;
    let q = a.div_euclid(d);
    let r = a.rem_euclid(d);
    let f = ((frac * rate.num() as u128) >> 32) as i128;
    (q << 32) + ((r << 32) + f) / d
}

/// The largest |f_inst − key| (Hz) for which building a pulse's tables or a continuous
/// source's kernel at `key` instead of the instantaneous offset keeps the response
/// error within a quarter of the budgets: |ΔH| ≤ max|H′|·δ with max|H′| = 1/(√(2π)·σ)
/// for the Gaussian transition (≤ ¼ of the 0.01 dB amplitude budget relative to the
/// passband), and the group-delay phase 2π·δ·τ_g ≤ ¼ of the phase budget.
pub fn doppler_tolerance_hz(h: &TapResponse) -> f64 {
    let amp =
        AMPLITUDE_BUDGET_REL / FIT_MARGIN * libm::sqrt(2.0 * core::f64::consts::PI) * h.sigma_hz();
    let tg = h.group_delay_s();
    if tg > 0.0 {
        amp.min(PHASE_BUDGET_RAD / FIT_MARGIN / (2.0 * core::f64::consts::PI * tg))
    } else {
        amp
    }
}

/// The exact model at one sample.
#[derive(Clone, Copy, Debug)]
struct Eval {
    /// Instant the geometry is evaluated at (the acquisition instant, or for CW with a
    /// group delay `t − τ_g`), Q64.64 ps.
    t: i128,
    /// Envelope delay: light time plus the excess group delay, seconds.
    tau: f64,
    /// Carrier-phase delay: light time plus the excess phase delay, seconds. The same
    /// bits as `tau` without an ionosphere.
    tau_phase: f64,
    /// Which formulas the atmosphere used ([`Excess::branch`]).
    branch: [u64; 2],
    /// Which broadcast ephemeris the transmitter used (0 without a transmit clock).
    set: usize,
    /// Instantaneous offset f_off − f_e·dτ_phase/dt, Hz.
    f_inst: f64,
    /// Exact phase, including the CW fold.
    phase: Phase,
    /// Exact coordinate, Q32.32 bits (0 without a coordinate).
    coord: i128,
    /// Amplitude magnitude, volts.
    amplitude: f64,
    /// V_ref: Friis at the light-time range with both antennas at peak gain, without
    /// the response (contracts §2).
    v_ref: f64,
    /// arg of the antenna gain, radians (0 without antennas).
    psi: f64,
    /// Where the gain may be discontinuous.
    state: GainState,
    /// Unit directions in the transmit and receive antenna frames.
    dirs: Option<(Vec3, Vec3)>,
}

/// The exact model at one sample ([`PathModel::exact`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExactSample {
    /// Delay, target samples.
    pub delay_samples: f64,
    /// Carrier phase, antenna phase included.
    pub phase: Phase,
    /// Amplitude magnitude, volts.
    pub amplitude: f64,
    /// V_ref at this sample's range, volts (the fit uses the block start's,
    /// [`PathFit::v_ref`]).
    pub v_ref: f64,
    /// Pattern regions and blockage.
    pub state: GainState,
}

/// Whether a fitted (signed amplitude, phase) meets the budgets against `exact`:
/// relative amplitude and phase at or above the null floor `v_ref·10⁻²`, the complex
/// error 10⁻⁵·`v_ref` below it (contracts §2; `v_ref` is the block's, as in
/// [`PathFit::v_ref`]). Returns (amplitude residual over its budget, phase residual
/// over its budget), each accepted at ≤ 1.
pub fn gain_residuals(a_fit: f64, phase_fit: Phase, exact: &ExactSample, v_ref: f64) -> (f64, f64) {
    let two_pi = 2.0 * core::f64::consts::PI;
    let d = phase_fit.wrapping_sub(exact.phase).to_bits() as i64 as f64 / TWO_POW_64 * two_pi;
    if exact.amplitude >= NULL_FLOOR_REL * v_ref && exact.amplitude > 0.0 {
        let rel = (a_fit.abs() - exact.amplitude).abs() / exact.amplitude;
        let d = if a_fit < 0.0 {
            wrap_pi(d + core::f64::consts::PI)
        } else {
            d
        };
        (rel / AMPLITUDE_BUDGET_REL, d.abs() / PHASE_BUDGET_RAD)
    } else {
        let half = libm::sin(0.5 * d);
        let diff = a_fit - exact.amplitude;
        let err2 = diff * diff + 4.0 * (a_fit * exact.amplitude) * (half * half);
        (
            libm::sqrt(err2.max(0.0)) / (BELOW_FLOOR_ABS_REL * v_ref),
            0.0,
        )
    }
}

/// `c` cycles as a phase, wrapped into [0, 1).
fn cycles_to_phase(c: f64) -> Phase {
    let f = c - libm::floor(c);
    let bits = f * TWO_POW_64;
    if bits >= TWO_POW_64 {
        Phase::ZERO
    } else {
        Phase::from_bits(bits as u64)
    }
}

/// The angle between two unit vectors, radians.
fn angle_between(a: Vec3, b: Vec3) -> f64 {
    2.0 * libm::asin(((a - b).norm() * 0.5).min(1.0))
}

/// `x` wrapped into (−π, π].
fn wrap_pi(x: f64) -> f64 {
    let two_pi = 2.0 * core::f64::consts::PI;
    let y = x - two_pi * libm::floor(x / two_pi + 0.5);
    if y <= -core::f64::consts::PI {
        y + two_pi
    } else {
        y
    }
}

impl PathModel<'_> {
    fn target_rate_hz(&self) -> f64 {
        self.target_rate.num() as f64 / self.target_rate.den() as f64
    }

    fn carrier_hz(&self) -> f64 {
        self.carrier_uhz as f64 * 1e-6
    }

    /// The step of the grid of response offsets, µHz, or `None` for CW.
    pub(crate) fn response_grid_uhz(&self) -> Option<i64> {
        self.filtered
            .map(|(_, tol)| libm::floor(tol * 0.5e6).max(1.0) as i64)
    }

    /// The offset, µHz, whose edge tables or resampling kernel serve an interval of mean
    /// instantaneous offset `f_inst`, Hz: the nearest on the grid.
    fn response_offset(&self, f_inst: f64) -> Result<i64, FitError> {
        let Some(grid) = self.response_grid_uhz() else {
            return Ok(self.offset_uhz);
        };
        let grid = grid as f64;
        let doppler_uhz = (f_inst - self.offset_hz) * 1e6;
        let steps = libm::round(doppler_uhz / grid);
        Ok(self.offset_uhz + iqsim_core::f64_to_i64_ties_even(steps * grid)?)
    }

    /// The response offset of the direct path at channel sample `n`, µHz.
    pub(crate) fn response_offset_at(
        &self,
        clock: &dyn ClockMap,
        n: SampleIndex,
    ) -> Result<i64, FitError> {
        self.response_offset(self.eval(clock, n)?.f_inst)
    }

    pub(crate) fn receive_instant(
        &self,
        clock: &dyn ClockMap,
        n: SampleIndex,
    ) -> Result<AcqInstant, FitError> {
        let acq = clock.instant(n)?;
        // A linear-phase response delays an in-band tone's whole trajectory by τ_g
        // (review fix: the first-order fold −f_inst·τ_g omitted ½τ_g²·φ̈, 0.03 rad for a
        // 31 GHz LEO pass with τ_g = 1 ms). So CW geometry is evaluated at t − τ_g.
        Ok(match self.fold {
            Some(h) if h.group_delay_s() > 0.0 => {
                light_time::instant_offset(acq, -h.group_delay_s())?
            }
            _ => acq,
        })
    }

    fn eval(&self, clock: &dyn ClockMap, n: SampleIndex) -> Result<Eval, FitError> {
        let t = self.receive_instant(clock, n)?;
        let lt = self.geometry.at(t)?;
        crate::estimate::work::count_solve(false);
        self.eval_ray(
            t,
            lt.tx.instant,
            lt.tau_s,
            lt.tau_rate,
            lt.range_m,
            self.antennas.map(|a| a.evaluate(&lt)),
            &self.excess(&lt)?,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn eval_ray(
        &self,
        t: AcqInstant,
        emitted: AcqInstant,
        tau: f64,
        tau_rate: f64,
        range_m: f64,
        coupling: Option<LinkGain>,
        excess: &Excess,
    ) -> Result<Eval, FitError> {
        // The envelope and the carrier take different delays (contracts §14.3, §32.1).
        // A zero excess leaves every bit unchanged.
        let tau_phase = tau + excess.phase_s();
        let tau = tau + excess.group_s();
        let rate = tau_rate + excess.phase_rate();
        // A transmitter clock ahead of true time sends every chip and every cycle early
        // (contracts §33.3).
        let (tau, tau_phase, rate, set) = match self.satellite {
            None => (tau, tau_phase, rate, 0),
            Some(satellite) => {
                let (c, set) = satellite.clock.at(emitted);
                (
                    tau - c.offset_s,
                    tau_phase - c.offset_s,
                    rate - c.rate * (1.0 - tau_rate),
                    set,
                )
            }
        };
        let f_inst = self.offset_hz - self.carrier_hz() * rate;
        let gain = self.fold.map_or(1.0, |h| h.magnitude(f_inst));
        let mut phase = self
            .offset
            .phase_at(t)
            .wrapping_sub(signed_carrier_phase(self.carrier_uhz, tau_phase)?);
        let coord = match self.coord {
            Some(c) => {
                let ps = i128::from(t.ps().as_ps()) - i128::from(c.origin.as_ps());
                let shift = iqsim_core::f64_to_i64_ties_even(tau * c.rate_hz() * TWO_POW_32)?;
                interval_to_q32(ps, t.frac(), c.rate) - i128::from(shift)
            }
            None => 0,
        };
        let v_iso = self.volts_m / range_m;
        let mut amplitude = v_iso * gain;
        let (mut v_ref, mut psi, mut state, mut dirs) = (v_iso, 0.0, GainState::default(), None);
        if let Some(g) = coupling {
            let c: C64 = g.gain;
            amplitude *= c.abs();
            psi = if c == C64::ZERO { 0.0 } else { c.arg() };
            phase = phase.wrapping_add(cycles_to_phase(psi / (2.0 * core::f64::consts::PI)));
            v_ref = v_iso * self.antennas.map_or(1.0, LinkAntennas::reference_gain);
            state = g.state;
            dirs = Some((g.tx_dir_ant, g.rx_dir_ant));
        }
        Ok(Eval {
            t: t.to_q64_64(),
            tau,
            tau_phase,
            branch: excess.branch,
            set,
            f_inst,
            phase,
            coord,
            amplitude,
            v_ref,
            psi,
            state,
            dirs,
        })
    }

    /// The exact model at channel sample `n` (for validation against the fit).
    pub fn exact(&self, clock: &dyn ClockMap, n: SampleIndex) -> Result<ExactSample, FitError> {
        Ok(self.sample(&self.eval(clock, n)?))
    }

    fn sample(&self, e: &Eval) -> ExactSample {
        ExactSample {
            delay_samples: e.tau * self.target_rate_hz(),
            phase: e.phase,
            amplitude: e.amplitude,
            v_ref: e.v_ref,
            state: e.state,
        }
    }

    /// The exact waveform coordinate (Q32.32 bits) at channel sample `n`.
    pub fn exact_coord(&self, clock: &dyn ClockMap, n: SampleIndex) -> Result<i128, FitError> {
        Ok(self.eval(clock, n)?.coord)
    }
}

/// min and max of the power-basis cubic `a` over x ∈ [0, x_max]: the ends and the
/// derivative's real roots inside.
fn cubic_range(a: [f64; 4], x_max: f64) -> (f64, f64) {
    let p = |x: f64| a[0] + x * (a[1] + x * (a[2] + x * a[3]));
    let mut xs = vec![0.0, x_max];
    // p′ = a1 + 2a2·x + 3a3·x².
    let (qa, qb, qc) = (3.0 * a[3], 2.0 * a[2], a[1]);
    if qa != 0.0 {
        let disc = qb * qb - 4.0 * qa * qc;
        if disc >= 0.0 {
            let r = libm::sqrt(disc);
            xs.push((-qb - r) / (2.0 * qa));
            xs.push((-qb + r) / (2.0 * qa));
        }
    } else if qb != 0.0 {
        xs.push(-qc / qb);
    }
    xs.iter()
        .filter(|x| x.is_finite() && (0.0..=x_max).contains(*x))
        .map(|&x| p(x))
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
            (lo.min(v), hi.max(v))
        })
}

/// Power-basis coefficients `a` (in x − xs\[0\]) of the polynomial through the points
/// (Newton divided differences, then expansion). 1 to 4 points with distinct xs.
fn interpolate(xs: &[f64], ys: &[f64]) -> [f64; 4] {
    let m = xs.len();
    let mut c = [0.0_f64; 4];
    c[..m].copy_from_slice(&ys[..m]);
    for level in 1..m {
        for i in (level..m).rev() {
            c[i] = (c[i] - c[i - 1]) / (xs[i] - xs[i - level]);
        }
    }
    // p(x) = c0 + c1·x + c2·x(x − x1) + c3·x(x − x1)(x − x2), x relative to xs[0].
    let x1 = if m > 1 { xs[1] - xs[0] } else { 0.0 };
    let x2 = if m > 2 { xs[2] - xs[0] } else { 0.0 };
    [
        c[0],
        c[1] - c[2] * x1 + c[3] * (x1 * x2),
        c[2] - c[3] * (x1 + x2),
        c[3],
    ]
}

/// Forward differences at j = 0 of the power-basis cubic `a` with unit step.
fn forward_differences(a: [f64; 4]) -> [f64; 4] {
    [
        a[0],
        a[1] + a[2] + a[3],
        2.0 * a[2] + 6.0 * a[3],
        6.0 * a[3],
    ]
}

/// Local indices for fractions `u` of an n-sample interval, deduplicated, ascending.
fn positions(us: &[f64], n: u64) -> Vec<u64> {
    let span = (n - 1) as f64;
    let mut v: Vec<u64> = us
        .iter()
        .map(|u| (libm::round(u * span) as u64).min(n - 1))
        .collect();
    v.sort_unstable();
    v.dedup();
    v
}

/// The continuous antenna-phase branch ψ′ and the amplitude sign at each node, from
/// each node's (ψ = arg c, |c|): ψ′ is ψ or ψ + π, whichever is within π/2 of the
/// previous node's ψ′, and the sign is −1 with ψ + π (contracts §15.6). A node with
/// zero amplitude has no phase: it keeps the previous ψ′ (review fix: arg 0 = 0 reset
/// the branch to an arbitrary reference and could flip the sign of every later node).
fn resolve_branch(nodes: impl Iterator<Item = (f64, f64)>) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    let mut prev: Option<f64> = None;
    for (psi, amplitude) in nodes {
        let Some(p) = prev else {
            out.push((psi, 1.0));
            if amplitude > 0.0 {
                prev = Some(psi);
            }
            continue;
        };
        if amplitude == 0.0 {
            out.push((p, 1.0));
            continue;
        }
        let d = wrap_pi(psi - p);
        let (d, sign) = if d.abs() <= 0.5 * core::f64::consts::PI {
            (d, 1.0)
        } else {
            (wrap_pi(d + core::f64::consts::PI), -1.0)
        };
        out.push((p + d, sign));
        prev = Some(p + d);
    }
    // A leading zero node keeps its own ψ = 0, which is also in the exact phase that
    // becomes D0, so the phase polynomial stays consistent.
    out
}

/// What fitting one interval produced.
enum Fitted {
    /// A segment (accepted or not), boxed: it is far larger than a split.
    Segment(Box<Segment>),
    /// The gain state or the atmosphere's branch changes inside the interval: split at this block-local sample
    /// (the first in the new state), for this reason.
    Split(u64, SplitReason),
}

/// Why the gain changes between states `a` and `b`.
fn state_reason(a: GainState, b: GainState) -> SplitReason {
    if a.tx_blocked != b.tx_blocked || a.rx_blocked != b.rx_blocked {
        SplitReason::Blockage
    } else {
        SplitReason::PatternRegion
    }
}

/// The exact model of one ray at a channel sample.
type EvalFn<'e> = dyn Fn(SampleIndex) -> Result<Eval, FitError> + 'e;

/// Fits one interval `[first, first + n)` of the block starting at sample `n0`,
/// against the exact model `eval`, with the block's `v_ref` (contracts §2).
fn fit_interval(
    model: &PathModel<'_>,
    eval: &EvalFn<'_>,
    v_ref: f64,
    n0: SampleIndex,
    first: u64,
    n: u64,
) -> Result<Fitted, FitError> {
    let at = |j: u64| -> Result<Eval, FitError> { eval(n0.checked_add(first + j)?) };
    // Every check point is evaluated once; the nodes are among them.
    let checks: Vec<(u64, Eval)> = positions(&CHECKS, n)
        .into_iter()
        .map(|j| at(j).map(|e| (j, e)))
        .collect::<Result<_, _>>()?;

    // A gain-state change between adjacent checks: bisect to the first sample in the
    // new state and split there (module docs).
    for w in checks.windows(2) {
        let ((mut lo, a), (mut hi, b)) = (w[0], w[1]);
        if (a.state, a.branch, a.set) != (b.state, b.branch, b.set) {
            let mut right = b;
            while hi - lo > 1 {
                let mid = lo + (hi - lo) / 2;
                let s = at(mid)?;
                if (s.state, s.branch, s.set) == (a.state, a.branch, a.set) {
                    lo = mid;
                } else {
                    hi = mid;
                    right = s;
                }
            }
            let reason = if a.set != right.set {
                SplitReason::TransmitterKnot
            } else if a.state == right.state {
                SplitReason::Atmosphere
            } else {
                state_reason(a.state, right.state)
            };
            return Ok(Fitted::Split(first + hi, reason));
        }
    }

    let nodes = positions(&NODES, n);
    let evals = nodes
        .iter()
        .map(|&j| match checks.iter().find(|(k, _)| *k == j) {
            Some(&(_, e)) => Ok(e),
            None => at(j),
        })
        .collect::<Result<Vec<_>, _>>()?;
    let e0 = evals[0];
    let f_s = model.target_rate_hz();
    let f_e = model.carrier_hz();
    let xs: Vec<f64> = nodes.iter().map(|&j| j as f64).collect();
    let dt = |e: &Eval| (e.t - e0.t) as f64 / TWO_POW_64 / 1e12;

    // The antenna phase branch and the amplitude sign at each node (module docs):
    // ψ′ continues the previous node's branch, and the amplitude takes the sign that
    // goes with it.
    let two_pi = 2.0 * core::f64::consts::PI;
    let branch = resolve_branch(evals.iter().map(|e| (e.psi, e.amplitude)));

    // Delay. The fitted cubic must stay inside ±(2³¹ − 1) samples over the whole
    // interval, interior extrema included (review fix: node checks alone missed an
    // interior crossing that wraps in Q32.32): the contracts §1.3 margin with room to
    // spare.
    let ys: Vec<f64> = evals.iter().map(|e| (e.tau - e0.tau) * f_s).collect();
    let mut a = interpolate(&xs, &ys);
    a[0] = e0.tau * f_s;
    let (lo, hi) = cubic_range(a, (n - 1) as f64);
    for v in [lo, hi] {
        if !v.is_finite() || v.abs() >= 2_147_483_647.0 {
            return Err(FitError::DelayRange { samples: v });
        }
    }
    let mut d = forward_differences(a);
    d[0] = e0.tau * f_s;
    let delay = DelayPoly::from_f64_differences(d, n)?;

    // Phase: the variation in f64 (antenna branch included), D0 exact.
    let ys: Vec<f64> = evals
        .iter()
        .zip(&branch)
        .map(|(e, &(psi, _))| {
            let v = model.offset_hz * dt(e) - f_e * (e.tau_phase - e0.tau_phase);
            if model.antennas.is_some() {
                v + (psi - branch[0].0) / two_pi
            } else {
                v
            }
        })
        .collect();
    let mut d = forward_differences(interpolate(&xs, &ys));
    d[0] = 0.0;
    let mut regs = PhasePoly::from_f64_differences(d, n)?.registers();
    regs[0] = iqsim_core::wide::U128::new(e0.phase.to_bits(), 0);
    let phase = PhasePoly::from_registers(regs, n)?;

    // Coordinate: the variation; the exact start is kept apart.
    let coord = match model.coord {
        Some(c) => {
            let f = c.rate_hz();
            let ys: Vec<f64> = evals
                .iter()
                .map(|e| f * (dt(e) - (e.tau - e0.tau)))
                .collect();
            let mut d = forward_differences(interpolate(&xs, &ys));
            d[0] = 0.0;
            Some(Coord {
                start: e0.coord,
                variation: DelayPoly::from_f64_differences(d, n)?,
            })
        }
        None => None,
    };

    // Amplitude: a signed f32 cubic in the kernel's x.
    let signed: Vec<f64> = evals
        .iter()
        .zip(&branch)
        .map(|(e, &(_, sign))| {
            if sign < 0.0 {
                -e.amplitude
            } else {
                e.amplitude
            }
        })
        .collect();
    let inv_len = (1.0 / n as f64) as f32;
    let amplitude = if model.satellite.is_some() {
        // Constant, so that a fit can be cut anywhere ([`fit_on_grid`]). It moves by far
        // less than the budget within a cell, or the cell is halved.
        let last = signed[signed.len() - 1];
        AmplitudePoly::constant((0.5 * (signed[0] + last)) as f32, n)
    } else if signed.iter().all(|&v| v == signed[0]) {
        AmplitudePoly::constant(signed[0] as f32, n)
    } else {
        let xa: Vec<f64> = nodes
            .iter()
            .map(|&j| f64::from((j as f32) * inv_len))
            .collect();
        let a = interpolate(&xa, &signed);
        AmplitudePoly {
            c: a.map(|v| v as f32),
            inv_len,
        }
    };

    // The response offset: pulses and continuous sources are filtered at the
    // interval's Doppler-shifted offset, on a grid of half the tolerance so blocks of a
    // slowly changing Doppler share tables and kernels (review fix: they were filtered
    // at the nominal offset whatever the Doppler).
    let (f_lo, f_hi) = evals
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), e| {
            (l.min(e.f_inst), h.max(e.f_inst))
        });
    let offset_uhz = model.response_offset(0.5 * (f_lo + f_hi))?;
    let key_hz = offset_uhz as f64 * 1e-6;

    // Residuals against the exact model. The null floor and the below-floor bound use
    // V_ref at the block start (contracts §2).
    let mut residuals = Residuals::default();
    let mut prev: Option<&Eval> = None;
    for (j, e) in &checks {
        let j = *j;
        let mut r = Residuals {
            delay_samples: (delay.eval(j)?.to_samples_f64() - e.tau * f_s).abs(),
            ..Residuals::default()
        };
        if let (Some(c), Some(m)) = (&coord, model.coord) {
            let units = (c.at(j)? - e.coord) as f64 / TWO_POW_32;
            r.coord_samples = (units * f_s / m.rate_hz()).abs();
        }
        // Complex comparison (module docs). At or above the null floor: relative
        // amplitude and arg(fit/exact); below it the absolute bound 10⁻⁵·V_ref
        // (contracts §2), expressed as the relative budget of an amplitude at
        // 10⁻⁵/budget·V_ref (review fix, prompt 9: a deep-stopband value that underflows
        // f32 is a 100 % relative error but no error at all against V_ref).
        let a_fit = f64::from(amplitude.eval(j));
        let d_phase = {
            let bits = phase.eval(j)?.wrapping_sub(e.phase).to_bits() as i64;
            bits as f64 / TWO_POW_64 * two_pi
        };
        if e.amplitude >= NULL_FLOOR_REL * v_ref && e.amplitude > 0.0 {
            r.amplitude_rel = (a_fit.abs() - e.amplitude).abs() / e.amplitude;
            let d = if a_fit < 0.0 {
                wrap_pi(d_phase + core::f64::consts::PI)
            } else {
                d_phase
            };
            r.phase_rad = d.abs();
        } else {
            let half = libm::sin(0.5 * d_phase);
            let diff = a_fit - e.amplitude;
            let err2 = diff * diff + 4.0 * (a_fit * e.amplitude) * (half * half);
            let scale = BELOW_FLOOR_ABS_REL / AMPLITUDE_BUDGET_REL * v_ref;
            if scale > 0.0 {
                r.amplitude_rel = libm::sqrt(err2.max(0.0)) / scale;
            }
        }
        match (model.filtered, model.fold) {
            (Some((_, tol)), _) => r.response = (e.f_inst - key_hz).abs() / tol,
            // CW: |H(f_inst)| must be resolved by the checks: f_inst may move at most
            // σ/8 between adjacent check points (review fix: a sweep across a sharp
            // transition could vanish between checks).
            (None, Some(h)) => {
                if let Some(p) = prev {
                    r.response = (e.f_inst - p.f_inst).abs() / (0.125 * h.sigma_hz());
                }
            }
            (None, None) => {}
        }
        if let (Some((tx, rx)), Some((ptx, prx))) = (e.dirs, prev.and_then(|p| p.dirs)) {
            r.angular_step =
                angle_between(tx, ptx).max(angle_between(rx, prx)) / ANGULAR_STEP_MAX_RAD;
        }
        prev = Some(e);
        residuals = residuals.max(r);
    }
    Ok(Fitted::Segment(Box::new(Segment {
        first,
        len: n,
        delay,
        phase,
        coord,
        amplitude,
        offset_uhz,
        residuals,
    })))
}

/// Fits `[first, first + n)`, splitting at gain-state changes and halving on a missed
/// budget (module docs). State splits do not count toward the refinement depth.
#[allow(clippy::too_many_arguments)]
fn fit_refined(
    model: &PathModel<'_>,
    eval: &EvalFn<'_>,
    v_ref: f64,
    n0: SampleIndex,
    first: u64,
    n: u64,
    depth: u32,
    out: &mut Vec<Segment>,
    splits: &mut Vec<Split>,
) -> Result<(), FitError> {
    let seg = match fit_interval(model, eval, v_ref, n0, first, n)? {
        Fitted::Segment(seg) => *seg,
        Fitted::Split(at, reason) => {
            splits.push(Split {
                at,
                reason,
                residuals: None,
                interval: Some((first, n)),
            });
            fit_refined(
                model,
                eval,
                v_ref,
                n0,
                first,
                at - first,
                depth,
                out,
                splits,
            )?;
            return fit_refined(
                model,
                eval,
                v_ref,
                n0,
                at,
                first + n - at,
                depth,
                out,
                splits,
            );
        }
    };
    if seg.residuals.accepted() {
        out.push(seg);
        return Ok(());
    }
    if depth >= max_depth(model.satellite.is_some()) || n < 2 {
        return Err(FitError::Budget {
            first,
            len: n,
            residuals: seg.residuals,
        });
    }
    let half = n / 2;
    splits.push(Split {
        at: first + half,
        reason: SplitReason::Refine,
        residuals: Some(seg.residuals),
        interval: Some((first, n)),
    });
    fit_refined(model, eval, v_ref, n0, first, half, depth + 1, out, splits)?;
    fit_refined(
        model,
        eval,
        v_ref,
        n0,
        first + half,
        n - half,
        depth + 1,
        out,
        splits,
    )
}

/// The fitted segments of one path over one block, in sample order, and its splits.
#[derive(Clone, Debug, PartialEq)]
pub struct PathFit {
    /// Segments in sample order, tiling the samples where the path is present:
    /// all of `[0, len)` for a free-space or direct path, except where a navigation
    /// satellite is not visible, and possibly none for a reflection ([`fit_paths`]).
    pub segments: Vec<Segment>,
    /// Every split: knots and boundaries first, then state splits and refinements in
    /// the order they happened.
    pub splits: Vec<Split>,
    /// The link's V_ref at the block's first sample, volts (contracts §2).
    pub v_ref: f64,
}

impl PathFit {
    /// Worst residuals over every segment.
    pub fn residuals(&self) -> Residuals {
        self.segments
            .iter()
            .fold(Residuals::default(), |r, s| r.max(s.residuals))
    }
}

/// Fits one path over the block of `len` samples starting at channel sample `n0`
/// (module docs).
pub fn fit_path(
    model: &PathModel<'_>,
    clock: &dyn ClockMap,
    n0: SampleIndex,
    len: u64,
) -> Result<PathFit, FitError> {
    let geo = model.geometry;
    let receive = |j| model.receive_instant(clock, n0.checked_add(j)?);
    let span = (receive(0)?, receive(len - 1)?);
    let ends = (geo.at(span.0)?, geo.at(span.1)?);
    let emit = (ends.0.tx.instant, ends.1.tx.instant);
    let map = |e: AcqInstant| -> Result<Option<AcqInstant>, FitError> {
        Ok(Some(
            light_time::solve_emit(&*geo.rx, &*geo.tx, e)?.rx.instant,
        ))
    };
    let emitted = |j| model.emitted(&geo.at(receive(j)?)?);
    let waveform = (model.emitted(&ends.0)?, model.emitted(&ends.1)?);
    let emit_cut = |e| emission_cuts((0, len), waveform, e, model.branch_step_ps(), &emitted);
    let index = |t| track::first_at_or_after(model, clock, t);
    let mut cuts = knot_cuts(model, n0, len, span, emit, &map, &emit_cut, &index)?;
    let mut ranges = vec![(0, len)];
    let seen = visibility::visible_ranges(model, clock, n0, len, span)?;
    visibility::limit(&mut ranges, seen.as_deref(), &mut cuts);
    let v_ref = model.eval(clock, n0)?.v_ref;
    let eval = |n: SampleIndex| model.eval(clock, n);
    let (segments, splits) = fit_ranges(model, &eval, v_ref, n0, &ranges, cuts)?;
    Ok(PathFit {
        segments,
        splits,
        v_ref,
    })
}

/// First block-local sample in `first..end` whose retarded emission instant is at
/// or after `e`, when `e` lies in `(emit.0, emit.1]`. Matches the inverse light-time
/// query that [`crate::scene::SceneBuilder`] uses to filter emission epochs.
fn inverse_emit_cut(
    (first, end): (u64, u64),
    emit: (AcqInstant, AcqInstant),
    e: AcqInstant,
    emitted: impl Fn(u64) -> Result<AcqInstant, FitError>,
) -> Result<Option<u64>, FitError> {
    if e <= emit.0 || e > emit.1 {
        return Ok(None);
    }
    let (mut lo, mut hi) = (first, end - 1);
    while lo < hi {
        let mid = lo + (hi - lo) / 2;
        if emitted(mid)? < e {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    Ok((first < lo && lo < end).then_some(lo))
}

/// Cuts at the receiver's knots, the transmitter's knots and the boundaries
/// (module docs). `emit` spans the emission instants of the block's first and last
/// samples on this path; `map` takes a transmitter knot's emission instant to its
/// receive instant on this path (`None`: the path is absent then); `emit_cut`
/// locates every crossing of an emission [`Boundary`] on the same inverse light-time clock as epoch
/// filtering.
#[allow(clippy::too_many_arguments)]
fn knot_cuts(
    model: &PathModel<'_>,
    n0: SampleIndex,
    len: u64,
    (t_lo, t_hi): (AcqInstant, AcqInstant),
    emit: (AcqInstant, AcqInstant),
    map: &dyn Fn(AcqInstant) -> Result<Option<AcqInstant>, FitError>,
    emit_cut: &dyn Fn(AcqInstant) -> Result<Vec<u64>, FitError>,
    index: &dyn Fn(AcqInstant) -> Result<u64, FitError>,
) -> Result<Vec<(u64, SplitReason)>, FitError> {
    let mut cuts: Vec<(u64, SplitReason)> = Vec::new();
    let local = |t: AcqInstant| -> Result<Option<u64>, FitError> {
        let idx = index(t)?;
        Ok(idx.checked_sub(n0.get()).filter(|&k| k > 0 && k < len))
    };
    let geo = model.geometry;
    let hi_ps =
        |t: AcqInstant| TruthTime::from_ps(t.ps().as_ps().saturating_add(i64::from(t.frac() > 0)));
    for k in geo.rx.knots(t_lo.ps(), hi_ps(t_hi)) {
        if let Some(c) = local(AcqInstant::from_truth_time(k))? {
            cuts.push((c, SplitReason::ReceiverKnot));
        }
    }
    let (e_lo, e_hi) = emit;
    for k in geo.tx.knots(e_lo.ps(), hi_ps(e_hi)) {
        if let Some(t) = map(AcqInstant::from_truth_time(k))?
            && let Some(c) = local(t)?
        {
            cuts.push((c, SplitReason::TransmitterKnot));
        }
    }
    for b in model.boundaries {
        let at = AcqInstant::from_truth_time(b.at);
        let at_boundary = match b.side {
            // Only inside the block: the boundary list spans the whole run, and an
            // instant before the receiver clock's start has no sample (review fix).
            BoundarySide::Receive if t_lo < at && at <= t_hi => local(at)?.into_iter().collect(),
            BoundarySide::Receive => Vec::new(),
            BoundarySide::Emit => emit_cut(at)?,
        };
        cuts.extend(at_boundary.into_iter().map(|c| (c, SplitReason::Boundary)));
    }
    Ok(cuts)
}

/// Fits the block-local `ranges` (sorted, disjoint), cut at every cut strictly
/// inside a range. Every cut is logged as a split, at most one per sample (the
/// earliest reason in declaration order), then state splits and refinements in
/// the order they happen.
fn fit_ranges(
    model: &PathModel<'_>,
    eval: &EvalFn<'_>,
    v_ref: f64,
    n0: SampleIndex,
    ranges: &[(u64, u64)],
    mut cuts: Vec<(u64, SplitReason)>,
) -> Result<(Vec<Segment>, Vec<Split>), FitError> {
    cuts.sort_by_key(|&(c, r)| (c, r as u8));
    cuts.dedup_by_key(|c| c.0);
    let mut splits: Vec<Split> = cuts
        .iter()
        .map(|&(at, reason)| Split {
            at,
            reason,
            residuals: None,
            interval: None,
        })
        .collect();
    let mut segments = Vec::new();
    for &(a, b) in ranges {
        let mut bounds: Vec<u64> = vec![a];
        bounds.extend(cuts.iter().map(|c| c.0).filter(|&c| a < c && c < b));
        bounds.push(b);
        for w in bounds.windows(2) {
            fit_refined(
                model,
                eval,
                v_ref,
                n0,
                w[0],
                w[1] - w[0],
                0,
                &mut segments,
                &mut splits,
            )?;
        }
    }
    Ok((segments, splits))
}

/// Longest cell of [`grid_cell`], ms. A satellite's path is smooth, and fits limit how
/// many satellites a run can have. Longer cells save little more and are halved more
/// often under a directional antenna that turns.
const GRID_CELL_MS: u128 = 8;

/// Most halvings of an interval. A satellite's long cell must still reach the intervals of
/// a millisecond's cell, which a directional antenna in a turn needs.
fn max_depth(on_grid: bool) -> u32 {
    MAX_REFINE_DEPTH + if on_grid { GRID_CELL_MS.ilog2() } else { 0 }
}

/// Cells of the grid on which a navigation satellite's path is fitted: the largest power
/// of two of samples that lasts at most [`GRID_CELL_MS`].
fn grid_cell(rate: SampleRate) -> u64 {
    let samples = rate.num() as u128 * GRID_CELL_MS / (rate.den() as u128 * 1000);
    1 << samples.clamp(1, 1 << 20).ilog2()
}

/// Fits `[n0, n0 + len)` cell by cell on a grid of the absolute sample index, with
/// `fit(first, len)`, and cuts the result to the block. No block length then changes a
/// bit of the path (contracts §33.7). The run's last sample, before `limit`, ends a cell
/// too, so that no fit depends on what lies beyond it.
pub(crate) fn fit_on_grid(
    model: &PathModel<'_>,
    n0: SampleIndex,
    len: u64,
    limit: Option<u64>,
    mut fit: impl FnMut(SampleIndex, u64) -> Result<[Option<PathFit>; 2], FitError>,
) -> Result<[Option<PathFit>; 2], FitError> {
    let cell = grid_cell(model.target_rate);
    let (n0, end) = (n0.get(), n0.checked_add(len)?.get());
    let mut out: [Option<PathFit>; 2] = [None, None];
    let mut at = n0;
    while at < end {
        let mut a = at - at % cell;
        let mut b = a.saturating_add(cell);
        match limit {
            Some(limit) if at < limit => b = b.min(limit),
            Some(limit) => a = a.max(limit),
            None => {}
        }
        for (all, part) in out.iter_mut().zip(fit(SampleIndex::new(a), b - a)?) {
            let Some(part) = part else { continue };
            let all = all.get_or_insert_with(|| PathFit {
                segments: Vec::new(),
                splits: Vec::new(),
                v_ref: part.v_ref,
            });
            for s in &part.segments {
                let (lo, hi) = ((a + s.first).max(at), (a + s.first + s.len).min(end));
                if lo < hi {
                    let from = a + s.first;
                    all.segments.push(s.part(lo - from, hi - from, lo - n0)?);
                }
            }
            all.splits.extend(
                part.splits
                    .into_iter()
                    .filter(|s| (at.max(n0 + 1)..end).contains(&(a + s.at)))
                    .map(|s| Split {
                        at: a + s.at - n0,
                        // Intervals are given in the block, where they lie inside it.
                        interval: s
                            .interval
                            .and_then(|(first, n)| Some(((a + first).checked_sub(n0)?, n))),
                        ..s
                    }),
            );
        }
        at = b;
    }
    Ok(out)
}

/// Behavior's arrival windows assume a reflection's excess stays near the direct
/// ray's (contracts §32.5). A path outside that is an error, never a lost pulse.
fn check_spread(
    model: &PathModel<'_>,
    reflected: &PathSolution,
    direct: iqsim_geo::light_time::LightTime,
) -> Result<(), FitError> {
    let Some(atmosphere) = model.atmosphere else {
        return Ok(());
    };
    let allowed = excess_spread_ps(atmosphere, &direct.tx, &direct.rx, model.carrier_hz())?;
    let spread = model.solution_excess(reflected)?.group_s() - model.excess(&direct)?.group_s();
    if spread.abs() > allowed as f64 * 1e-12 {
        return Err(FitError::Geo(GeoError::LightTime(format!(
            "the atmosphere delays a reflection {spread} s more than the direct ray, \
             beyond the arrival windows"
        ))));
    }
    Ok(())
}

/// Held geometry at the first sample of a terrain piece within a fitted block.
/// Ranges are absolute, half-open render sample indices, before activity and culling.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct PathObservation {
    /// First sample included.
    pub first: u64,
    /// First sample excluded.
    pub end: u64,
    /// Whether terrain obstructs the direct ray.
    pub obstructed: bool,
    /// Applied P.526 loss at the first sample, dB.
    pub diffraction_loss_db: f64,
    /// Direct light time, seconds.
    pub direct_delay_s: f64,
    /// Reflected light time, seconds, when a visible solution exists.
    pub reflected_delay_s: Option<f64>,
}

/// Held geometry sampled at the first included sample of each terrain piece
/// overlapping `[first_sample, end_sample)` on `model`'s receive geometry clock.
pub(crate) fn observations_in(
    pieces: &[Piece],
    model: &PathModel<'_>,
    propagation: &Propagation<'_>,
    clock: &dyn ClockMap,
    first_sample: u64,
    end_sample: u64,
) -> Result<Vec<PathObservation>, FitError> {
    let mut observations = Vec::new();
    for piece in pieces {
        let first = piece.first.max(first_sample);
        let end = piece.end.min(end_sample);
        if first >= end {
            continue;
        }
        let t = model.receive_instant(clock, SampleIndex::new(first))?;
        let rays = propagation.solve_held(
            model.geometry,
            model.antennas,
            model.carrier_uhz,
            BoundarySide::Receive,
            t,
            &piece.held,
        )?;
        observations.push(PathObservation {
            first,
            end,
            obstructed: piece.obstructed,
            diffraction_loss_db: piece.held.diffraction_at(t).loss_db,
            direct_delay_s: rays.direct.tau_s,
            reflected_delay_s: rays.reflected.map(|r| r.tau_s),
        });
    }
    Ok(observations)
}

/// The direct and reflected fits of one link over one block ([`fit_paths`]).
#[derive(Clone, Debug, PartialEq)]
pub struct LinkFit {
    /// Geometry sampled once per overlapping terrain piece.
    pub observations: Vec<PathObservation>,
    /// The direct ray, always present, with diffraction.
    pub direct: PathFit,
    /// The reflection, when enabled: segments only where it is present, none when
    /// it is absent for the whole block. `None` when reflection is disabled.
    pub reflected: Option<PathFit>,
}

/// Fits a link's direct and reflected rays over the block of `len` samples
/// starting at channel sample `n0`, each independently, with terrain from
/// `surveys` and `track` (contracts §26.7). Both use the direct V_ref at the block
/// start. Topology transitions cut at their first sample in the new state;
/// transmitter knots and emission boundaries map through each ray's own light time.
/// `track` must belong to this link and `clock`; `surveys` to this link.
#[allow(clippy::too_many_arguments)]
pub fn fit_paths(
    model: &PathModel<'_>,
    propagation: &Propagation<'_>,
    surveys: &mut Surveys,
    track: &mut Track,
    clock: &dyn ClockMap,
    n0: SampleIndex,
    len: u64,
) -> Result<LinkFit, FitError> {
    let span = (
        model.receive_instant(clock, n0)?,
        model.receive_instant(clock, n0.checked_add(len - 1)?)?,
    );
    let seen = visibility::visible_ranges(model, clock, n0, len, span)?;
    if seen.as_ref().is_some_and(Vec::is_empty) {
        // Behind the Earth there is no terrain profile to ask for.
        let empty = || PathFit {
            segments: Vec::new(),
            splits: Vec::new(),
            v_ref: 0.0,
        };
        return Ok(LinkFit {
            observations: Vec::new(),
            direct: empty(),
            reflected: propagation.settings.reflection.is_some().then(empty),
        });
    }
    let pieces = track.pieces(surveys, model, propagation, clock, n0, len)?;
    let geo = model.geometry;
    let v_ref = model.eval(clock, n0)?.v_ref;
    let piece_at = |n: u64| -> Result<&Piece, FitError> {
        let i = pieces.partition_point(|p| p.first <= n);
        i.checked_sub(1)
            .map(|i| &pieces[i])
            .filter(|p| n < p.end)
            .ok_or_else(|| {
                FitError::Geo(GeoError::LightTime(format!(
                    "no terrain stretch for sample {n}"
                )))
            })
    };
    let local = |n: u64| n.checked_sub(n0.get()).filter(|&k| k > 0 && k < len);

    // Direct ray: knots as in free space, plus its topology and slope changes.
    let receive = |j| model.receive_instant(clock, n0.checked_add(j)?);
    let index = |t| track::first_at_or_after(model, clock, t);
    let ends = (geo.at(span.0)?, geo.at(span.1)?);
    let emit = (ends.0.tx.instant, ends.1.tx.instant);
    let map = |e: AcqInstant| -> Result<Option<AcqInstant>, FitError> {
        Ok(Some(
            light_time::solve_emit(&*geo.rx, &*geo.tx, e)?.rx.instant,
        ))
    };
    let emitted = |j| model.emitted(&geo.at(receive(j)?)?);
    let waveform = (model.emitted(&ends.0)?, model.emitted(&ends.1)?);
    let emit_cut = |e| emission_cuts((0, len), waveform, e, model.branch_step_ps(), &emitted);
    let mut cuts = knot_cuts(model, n0, len, span, emit, &map, &emit_cut, &index)?;
    for w in pieces.windows(2) {
        let reason = if w[0].obstructed != w[1].obstructed {
            Some(SplitReason::LosCrossing)
        } else if w[0].obstructed {
            Some(SplitReason::TerrainUpdate)
        } else {
            None
        };
        if let (Some(r), Some(c)) = (reason, local(w[1].first)) {
            cuts.push((c, r));
        }
    }
    let mut ranges = vec![(0, len)];
    visibility::limit(&mut ranges, seen.as_deref(), &mut cuts);
    let direct_eval = |n: SampleIndex| -> Result<Eval, FitError> {
        let t = model.receive_instant(clock, n)?;
        let held = &piece_at(n.get())?.held;
        let s = propagation.held_direct(geo, model.antennas, BoundarySide::Receive, t, held)?;
        model.eval_solution(t, &s)
    };
    let (segments, splits) = fit_ranges(model, &direct_eval, v_ref, n0, &ranges, cuts)?;
    let direct = PathFit {
        segments,
        splits,
        v_ref,
    };
    // Use the same held surfaces and clock as the fit, including the CW group delay.
    let observations =
        observations_in(&pieces, model, propagation, clock, n0.get(), n0.get() + len)?;
    if propagation.settings.reflection.is_none() {
        return Ok(LinkFit {
            observations,
            direct,
            reflected: None,
        });
    }

    // Reflected ray: present ranges, transitions, and knots through its own path.
    let mut ranges: Vec<(u64, u64)> = Vec::new();
    for p in pieces.iter().filter(|p| p.reflection.is_some()) {
        let a = p.first.max(n0.get()) - n0.get();
        let b = p.end.min(n0.get() + len) - n0.get();
        if a >= b {
            continue;
        }
        match ranges.last_mut() {
            Some(r) if r.1 == a => r.1 = b,
            _ => ranges.push((a, b)),
        }
    }
    let mut cuts: Vec<(u64, SplitReason)> = Vec::new();
    for w in pieces.windows(2) {
        let reason = match (w[0].reflection, w[1].reflection) {
            (None, Some(_)) => Some(SplitReason::ReflectionAppears),
            (Some(_), None) => Some(SplitReason::ReflectionDisappears),
            (Some(a), Some(b)) if !a.same_solution(&b) => Some(SplitReason::ReflectionSwitch),
            _ => None,
        };
        if let (Some(r), Some(c)) = (reason, local(w[1].first)) {
            cuts.push((c, r));
        }
    }
    let reflected_at = |side: BoundarySide, t: AcqInstant, piece: &Piece| {
        propagation.held_reflection(geo, model.antennas, model.carrier_uhz, side, t, &piece.held)
    };
    // Within one continuous reflector solution the retarded clock is monotone.
    // Across a disappearance or a switch it can jump, even crossing the same
    // emission boundary twice. Map each stretch independently, using the same
    // inverse light-time samples as the epoch filter.
    let present = pieces.chunk_by(|a, b| match (a.reflection, b.reflection) {
        (Some(a), Some(b)) => a.same_solution(&b),
        (None, None) => true,
        _ => false,
    });
    for stretch in present.filter(|s| s[0].reflection.is_some()) {
        let first = stretch[0].first.max(n0.get()) - n0.get();
        let end = stretch.last().unwrap().end.min(n0.get() + len) - n0.get();
        if first >= end {
            continue;
        }
        let solved = |j| -> Result<PathSolution, FitError> {
            let t = receive(j)?;
            reflected_at(BoundarySide::Receive, t, piece_at(n0.get() + j)?)?
                .ok_or_else(|| FitError::Geo(GeoError::LightTime("held reflection absent".into())))
        };
        // Trajectory knots follow the geometric emission instant, operator epochs the
        // waveform's.
        let radiated = |j| -> Result<AcqInstant, FitError> { Ok(solved(j)?.tx.instant) };
        let emitted = |j| model.solution_emitted(&solved(j)?);
        let (a, b) = (solved(first)?, solved(end - 1)?);
        check_spread(model, &a, geo.at(receive(first)?)?)?;
        check_spread(model, &b, geo.at(receive(end - 1)?)?)?;
        let emit = (a.tx.instant, b.tx.instant);
        let waveform = (model.solution_emitted(&a)?, model.solution_emitted(&b)?);
        let step = model.branch_step_ps();
        let emit_cut = |e| emission_cuts((first, end), waveform, e, step, &emitted);
        let map = |e| {
            inverse_emit_cut((first, end), emit, e, radiated)?
                .map(receive)
                .transpose()
        };
        let span = (receive(first)?, receive(end - 1)?);
        cuts.extend(
            knot_cuts(model, n0, len, span, emit, &map, &emit_cut, &index)?
                .into_iter()
                .filter(|&(c, _)| first < c && c < end),
        );
    }
    let reflected_eval = |n: SampleIndex| -> Result<Eval, FitError> {
        let t = model.receive_instant(clock, n)?;
        let s = reflected_at(BoundarySide::Receive, t, piece_at(n.get())?)?.ok_or_else(|| {
            FitError::Geo(GeoError::LightTime(format!(
                "no held reflection at present sample {}",
                n.get()
            )))
        })?;
        model.eval_solution(t, &s)
    };
    visibility::limit(&mut ranges, seen.as_deref(), &mut cuts);
    let (segments, splits) = fit_ranges(model, &reflected_eval, v_ref, n0, &ranges, cuts)?;
    Ok(LinkFit {
        observations,
        direct,
        reflected: Some(PathFit {
            segments,
            splits,
            v_ref,
        }),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Review regression: a node where the gain is exactly zero keeps the branch, so
    /// a real gain changing sign through a zero node stays one smooth signed cubic.
    #[test]
    fn zero_nodes_keep_the_phase_branch() {
        let pi = core::f64::consts::PI;
        // ψ = 1.7 on one side of the zero, 1.7 − π on the other: a sign change. A
        // reset to ψ = 0 at the zero node would see 1.7 − π as within π/2 and keep the
        // sign.
        let b = resolve_branch([(1.7, 1.0), (1.7, 0.5), (0.0, 0.0), (1.7 - pi, 0.5)].into_iter());
        let signs: Vec<f64> = b.iter().map(|x| x.1).collect();
        assert_eq!(signs, [1.0, 1.0, 1.0, -1.0]);
        for (psi, _) in &b {
            assert!((psi - 1.7).abs() < 1e-15, "{b:?}");
        }
        // A leading zero node keeps ψ = 0 and does not pin the branch.
        let b = resolve_branch([(0.0, 0.0), (2.0, 1.0), (2.1, 1.0)].into_iter());
        assert_eq!(b, [(0.0, 1.0), (2.0, 1.0), (2.1, 1.0)]);
    }

    /// A bank that turns a directional antenna away from a satellite failed with long
    /// cells, because twelve halvings of them no longer reached single samples.
    #[test]
    fn long_grid_cells_can_be_halved_as_finely_as_short_ones() {
        for (hz, cell, finest) in [(4_000_000, 16_384, 1), (2_046_000, 8_192, 1)] {
            let got = grid_cell(SampleRate::from_hz(hz).unwrap());
            assert_eq!(got, cell, "{hz}");
            assert!(got >> max_depth(true) <= finest, "{hz}");
        }
        assert_eq!(max_depth(false), MAX_REFINE_DEPTH);
    }

    #[test]
    fn carrier_phase_is_the_exact_fraction() {
        // 1 GHz × 1.5 ns = 1.5 cycles → ½ cycle.
        let p = carrier_phase(1_000_000_000_000_000, 1.5e-9).unwrap();
        let half = 1_u64 << 63;
        assert!(p.to_bits().abs_diff(half) < 1 << 20, "{:x}", p.to_bits());
        // A huge product: 31 GHz over 1.3 s (4·10¹⁰ cycles) keeps its fraction: compare
        // with an independent decomposition f·τ = f·τ_ps·10⁻¹² in exact decimal steps.
        let tau = 1.3;
        let p = carrier_phase(31_000_000_000_000_000, tau).unwrap();
        let d = light_time::seconds_to_q64_ps(tau).unwrap();
        // 31·10⁹ Hz · d·2⁻⁶⁴·10⁻¹² s = 31·10⁻³·d·2⁻⁶⁴ cycles; frac in 2⁻⁶⁴ units is
        // (31·d / 1000) mod 2⁶⁴.
        let want = ((31 * d as u128) / 1000) as u64;
        assert_eq!(p.to_bits(), want);
        assert_eq!(carrier_phase(5, 0.0).unwrap(), Phase::ZERO);
        assert!(carrier_phase(-1, 1.0).is_err());
    }

    #[test]
    fn intervals_far_apart_do_not_overflow() {
        // Review P1: +100 days against an origin at −100 days overflowed a single
        // Q64.64 i128 difference. At 1 S/s that is 17 280 000 samples.
        let day_ps: i128 = 86_400_000_000_000_000;
        let rate = SampleRate::from_hz(1).unwrap();
        let w = interval_to_q32(200 * day_ps, 1 << 63, rate);
        assert_eq!(w >> 32, 17_280_000);
        // The fraction: ½ ps at 1 S/s is 2⁻¹·10⁻¹² samples, below one Q32.32 unit.
        assert_eq!(w & 0xFFFF_FFFF, 0);
        // A fraction that is visible: ½ ps at 1 GS/s = 5·10⁻⁴ samples.
        let g = SampleRate::from_hz(1_000_000_000).unwrap();
        let w = interval_to_q32(0, 1 << 63, g);
        assert_eq!(w, (0.0005_f64 * 4_294_967_296.0) as i128);
        assert_eq!(interval_to_q32(-1, 0, g), -(4_294_967_296_i128 / 1000) - 1);
    }

    #[test]
    fn cubic_range_finds_interior_extrema() {
        // Review P1: 2³¹ + 0.001 − 100(u − 0.4)² over u ∈ [0, 1] (x = u·(n − 1)) peaks
        // inside, above every node value.
        let n = 4_000_000.0_f64;
        let s = n - 1.0;
        let a = [2_147_483_648.001 - 16.0, 80.0 / s, -100.0 / (s * s), 0.0];
        let (lo, hi) = cubic_range(a, s);
        assert!((hi - 2_147_483_648.001).abs() < 1e-3, "{hi}");
        assert!((lo - (2_147_483_648.001 - 36.0)).abs() < 1e-3, "{lo}");
        // A cubic with both critical points inside.
        let (lo, hi) = cubic_range([0.0, -3.0, 0.0, 1.0], 3.0);
        assert_eq!((lo, hi), (-2.0, 18.0));
        assert_eq!(cubic_range([5.0, 0.0, 0.0, 0.0], 0.0), (5.0, 5.0));
    }

    #[test]
    fn interpolation_reproduces_cubics_and_forward_differences_match() {
        let p = |x: f64| 3.0 - 0.5 * x + 1e-3 * x * x + 2e-7 * x * x * x;
        for xs in [
            vec![0.0],
            vec![0.0, 7.0],
            vec![0.0, 2.0, 9.0],
            vec![0.0, 250.0, 750.0, 999.0],
        ] {
            let ys: Vec<f64> = xs.iter().map(|&x| p(x)).collect();
            let a = interpolate(&xs, &ys);
            let q = |x: f64| a[0] + x * (a[1] + x * (a[2] + x * a[3]));
            for &x in &xs {
                assert!((q(x) - p(x)).abs() < 1e-9);
            }
            if xs.len() == 4 {
                let d = forward_differences(a);
                assert!((d[1] - (p(1.0) - p(0.0))).abs() < 1e-12);
                assert!((d[2] - (p(2.0) - 2.0 * p(1.0) + p(0.0))).abs() < 1e-12);
                assert!((d[3] - 6.0 * 2e-7).abs() < 1e-15);
            }
        }
        assert_eq!(positions(&NODES, 1), vec![0]);
        assert_eq!(positions(&NODES, 2), vec![0, 1]);
        assert_eq!(positions(&NODES, 1001), vec![0, 250, 750, 1000]);
    }
}
