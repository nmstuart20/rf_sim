//! Work-list builder over the light-time geometry engine (prompt 9; prompt 5 built
//! its static predecessor).
//!
//! It builds [`BlockWorkList`]s for emitters and one receiver, each on its own
//! [`Trajectory`]. Every acquisition instant comes from a [`ClockMap`], every response
//! effect from the target's [`TapResponse`], and work lists are built per tap.
//!
//! Model, per emitter → receiver path ([`crate::geometry`] has the details):
//!
//! - Light time in ECI at every evaluated receive instant, with the transmitter at the
//!   retarded instant (Earth rotation, Sagnac and both motions included), between the
//!   two antennas' phase centres (prompt 10: [`iqsim_geo::Mounted`] at each mount's
//!   lever arm). The voltage at the target's reference plane is
//!   `|v| = √(P_t·R₀)·λ/(4π·c·τ)·|c|` (Friis, 50 Ω RMS), with `c` the path's complex
//!   antenna gain (patterns, polarization, blockage; [`LinkAntennas`]), whose phase
//!   joins the carrier phase. A path whose mounts are both the isotropic platform
//!   origin without an airframe is computed exactly as before prompt 10.
//! - Delay, phase, waveform coordinate and amplitude polynomials are fitted per block
//!   on Chebyshev–Lobatto nodes and checked against the exact model, split at
//!   trajectory knots and refined until they meet the budgets ([`fit_path`]). A block
//!   can therefore hold several [`PathSegment`]s of one path.
//! - Carrier phase `φ(k) = f_off·t_acq(k) − f_e·τ(k)`, with exact modular integers at
//!   every segment start.
//! - CW: |H(f_inst)| folds into the amplitude and −f_inst·τ_g into the phase, at the
//!   instantaneous (Doppler-shifted) offset. Pulses carry the response in their edge
//!   tables, continuous sources in their resampling kernel.
//! - Continuous sources (IQ files, contracts §5.6): the combined kernel K (source
//!   reconstruction φ ⊛ the target response shifted to the carrier offset) is built
//!   once per (source, target, offset). Per block, one stage-1 window is filtered per
//!   group of paths that share a source, kernel and start, covering all of their
//!   segments' native coordinates, and every segment's coordinate is rebased to its
//!   window's z\[0\], so coordinates stay small for any run length or loop count.
//!
//! A transmitter trajectory with a start is wrapped in a 1 s [`Lookback`]: light time
//! looks before the start, where the start state is extrapolated (C2). The receiver is
//! evaluated only at its own acquisition instants.
//!
//! [`StaticScene`] is a convenience for fixed ECEF positions; it converts into a
//! [`Scene`] of [`Static`] trajectories.

use std::collections::BTreeMap;
use std::fmt;
use std::sync::{Arc, Mutex};

use iqsim_antenna::link::LinkAntennas;
use iqsim_behavior::Emission;
use iqsim_core::amplitude::rms_volts;
use iqsim_core::{
    AcqInstant, AmplitudeError, BlockSpec, ClockMap, DelayPoly, Headroom, NumericError,
    OffsetFrequency, ResponseError, ResponseSpec, SampleIndex, SampleRate, TapKind, TapResponse,
    TargetScale, TimeError, TruthDuration, TruthTime,
};
use iqsim_geo::atmosphere::delay::AtmosphereModel;
use iqsim_geo::trajectory::Lookback;
use iqsim_geo::{Ecef, Mounted, Quat, SPEED_OF_LIGHT_M_S, Static, Trajectory};
use iqsim_render::FARROW_LEBESGUE;
use iqsim_terrain::Terrain;
use iqsim_waveform::continuous::source_response;

use crate::antenna::MountPlan;
use crate::propagation::ResolvedPropagation;
use iqsim_waveform::{
    BuiltEdgeTable, ContinuousError, ContinuousSource, EdgeError, EdgeShape, EdgeTableKey,
    EndPolicy, ResampleKernel, ResampleKey, SourceTimeline, build_edge_table,
};
use iqsim_worklist::{
    BlockWorkList, COORD_NATIVE_SAMPLES, COORD_TARGET_SAMPLES, ContinuousEmission, CwEmission,
    EMISSION_CONTINUOUS, EMISSION_CW, EMISSION_PULSE_TRAIN, EdgeTableArena, EmissionRef,
    FARROW_AFTER, FARROW_BEFORE, MAX_COORD_BITS, MAX_COORD_SAMPLES, MAX_WINDOW_LEN, PathSegment,
    PolyRegisters, Pulse, PulseTrain, SourceWindowArena, TargetDesc, WorkListError, target_desc,
};

use crate::geometry::{
    Boundary, BoundarySide, CoordModel, FitError, LinkFit, PathFit, PathGeometry, PathModel,
    Propagation, Segment, Surveys, TERRAIN_UPDATE_PS, Track, doppler_tolerance_hz, fit_on_grid,
    fit_path, fit_paths, observations_in,
};

/// A continuous source shared by every target and block that reads it. Reads are pure
/// functions of the sample index, so sharing one reader (and its cache) cannot change
/// any value.
#[derive(Clone)]
pub struct SharedSource(pub Arc<Mutex<Box<dyn ContinuousSource + Send>>>);

impl SharedSource {
    /// Wraps a source.
    pub fn new(source: impl ContinuousSource + Send + 'static) -> Self {
        Self(Arc::new(Mutex::new(Box::new(source))))
    }
}

impl fmt::Debug for SharedSource {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("SharedSource(..)")
    }
}

impl PartialEq for SharedSource {
    fn eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.0, &other.0)
    }
}

/// A continuous emission: native samples played from `start` on the emitter carrier.
#[derive(Clone, Debug, PartialEq)]
pub struct ContinuousSpec {
    /// The samples.
    pub source: SharedSource,
    /// Length and end policy.
    pub timeline: SourceTimeline,
    /// Native rate.
    pub rate: SampleRate,
    /// Truth time at which sample 0 is emitted.
    pub start: TruthTime,
    /// Source reconstruction response φ.
    pub response: ResponseSpec,
    /// Level factor applied to the normalized samples (1 for full scale, 1/RMS for RMS
    /// normalization).
    pub scale: f64,
    /// max |x| of the normalized samples (for the pre-filter cull bound).
    pub peak: f64,
    /// `Some`: each sample is a rectangular chip that lasts one native sample, and the
    /// transmitter limits the band to φ, which is sampled at this rate (contracts §33.4).
    pub chips: Option<SampleRate>,
}

impl ContinuousSpec {
    /// The rate at which φ is sampled.
    pub fn response_rate(&self) -> SampleRate {
        self.chips.unwrap_or(self.rate)
    }
}

/// One pulse, in emitted time relative to its train's emission time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PulseSpec {
    /// Start of the rising edge, ps.
    pub start_ps: i64,
    /// Rise duration (linear ramp), ps.
    pub rise_ps: i64,
    /// Start of the falling edge, ps (≥ `start_ps`).
    pub fall_start_ps: i64,
    /// Fall duration (linear ramp), ps.
    pub fall_ps: i64,
    /// Relative amplitude.
    pub amplitude: f32,
}

/// What an emitter transmits.
#[derive(Clone, Debug, PartialEq)]
pub enum StaticWaveform {
    /// An unmodulated carrier, always on.
    Cw,
    /// A continuous sampled source (an IQ file).
    Continuous(ContinuousSpec),
    /// Pulses relative to one emission time.
    Pulses {
        /// Emission reference time (the waveform-coordinate origin).
        emission: TruthTime,
        /// Pulses, sorted by start.
        pulses: Vec<PulseSpec>,
    },
    /// Emissions scheduled by the behavior engine for this entity, handed to each
    /// block by [`SceneBuilder::build_block_with`] (prompt 11). Each emission keeps
    /// its own carrier and power. A retune creates a new carrier epoch. The power
    /// scales the pulse amplitudes by `√(P_emission / P_emitter)`.
    Scheduled {
        /// The emitting entity's id.
        entity: u32,
        /// Which of the entity's antennas ([`iqsim_behavior::Emission::channel`]):
        /// the link renders only that channel's emissions.
        channel: u16,
    },
}

/// A fixed emitter (see [`StaticScene`]).
#[derive(Clone, Debug, PartialEq)]
pub struct StaticEmitter {
    /// Position.
    pub position: Ecef,
    /// Carrier frequency, µHz.
    pub carrier_uhz: i64,
    /// Transmit power (pulse peak or CW), W.
    pub power_w: f64,
    /// Waveform.
    pub waveform: StaticWaveform,
}

/// A fixed receiver and fixed emitters, at exact ECEF positions. It converts into a
/// [`Scene`] of [`Static`] trajectories (identity attitude).
#[derive(Clone, Debug, PartialEq)]
pub struct StaticScene {
    /// Receiver position.
    pub receiver: Ecef,
    /// Emitters, in a fixed order.
    pub emitters: Vec<StaticEmitter>,
}

/// An emitter on a trajectory.
#[derive(Clone, Debug)]
pub struct SceneEmitter {
    /// The transmitter's motion (platform origin).
    pub trajectory: Arc<dyn Trajectory>,
    /// The transmit antenna's mount ([`MountPlan::origin`] for an isotropic antenna at
    /// the platform origin).
    pub mount: MountPlan,
    /// Carrier frequency, µHz.
    pub carrier_uhz: i64,
    /// Transmit power (pulse peak or CW), W.
    pub power_w: f64,
    /// Waveform.
    pub waveform: StaticWaveform,
    /// A navigation satellite's clock and visibility (contracts §33), or `None`.
    pub satellite: Option<crate::gnss::Satellite>,
}

/// A receiver and its emitters, each on a trajectory.
#[derive(Clone, Debug)]
pub struct Scene {
    /// The receiver's motion (platform origin).
    pub receiver: Arc<dyn Trajectory>,
    /// The receive antenna's mount.
    pub receiver_mount: MountPlan,
    /// Emitters, in a fixed order.
    pub emitters: Vec<SceneEmitter>,
}

fn fixed(p: Ecef) -> Arc<dyn Trajectory> {
    Arc::new(Static::from_ecef(p, Quat::IDENTITY))
}

impl From<&StaticScene> for Scene {
    fn from(s: &StaticScene) -> Self {
        Self {
            receiver: fixed(s.receiver),
            receiver_mount: MountPlan::origin(),
            emitters: s
                .emitters
                .iter()
                .map(|e| SceneEmitter {
                    satellite: None,
                    trajectory: fixed(e.position),
                    mount: MountPlan::origin(),
                    carrier_uhz: e.carrier_uhz,
                    power_w: e.power_w,
                    waveform: e.waveform.clone(),
                })
                .collect(),
        }
    }
}

impl From<&Scene> for Scene {
    fn from(s: &Scene) -> Self {
        s.clone()
    }
}

/// One render target: a tap of a receiver channel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StaticTarget {
    /// Antenna port (B_out) or virtual receiver (H_rx).
    pub kind: TapKind,
    /// Channel centre, µHz.
    pub center_uhz: i64,
    /// Output sample rate.
    pub rate: SampleRate,
    /// The tap's pre-sampling response.
    pub response: ResponseSpec,
    /// Full-scale voltage of this target's accumulator scale.
    pub full_scale_volts: f64,
    /// Paths whose peak contribution is below this many LSB are culled. The lossless
    /// default is [`iqsim_core::amplitude::LOSSLESS_CULL_LSB`].
    pub cull_threshold_lsb: f64,
}

/// A failure while building a scene or a block.
#[derive(Clone, Debug, PartialEq)]
pub enum SceneError {
    /// The tap response is invalid.
    Response(ResponseError),
    /// The scale or the headroom proof failed.
    Amplitude(AmplitudeError),
    /// An edge table could not be built.
    Edge(EdgeError),
    /// A work list was malformed.
    WorkList(WorkListError),
    /// A fixed-point conversion failed.
    Numeric(NumericError),
    /// A clock or index operation failed.
    Time(TimeError),
    /// A trajectory could not be prepared.
    Geo(iqsim_geo::GeoError),
    /// A path's geometry fit failed (light time, delay range or budget).
    Fit {
        /// Emitter index.
        index: usize,
        /// Block number.
        block: u64,
        /// What failed.
        error: FitError,
    },
    /// A waveform coordinate or pulse offset is outside ±2³⁰ samples.
    CoordinateRange,
    /// An emitter definition is invalid (power, frequency, pulse order).
    Emitter {
        /// Emitter index.
        index: usize,
    },
    /// A path's antenna pattern could not be built at its carrier.
    Antenna {
        /// Emitter index.
        index: usize,
        /// What failed.
        message: String,
    },
    /// A continuous source could not be prepared or filtered.
    Continuous(ContinuousError),
    /// A block's stage-1 window would exceed `MAX_WINDOW_LEN` points (use shorter
    /// blocks).
    WindowTooLong {
        /// Emitter index.
        index: usize,
        /// Points the window would need.
        points: u64,
    },
    /// A `stop` source does not cover the block: the receiver would hear past its last
    /// sample.
    SourceExhausted {
        /// Emitter index.
        index: usize,
        /// Block number.
        block: u64,
    },
}

impl fmt::Display for SceneError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Response(e) => e.fmt(f),
            Self::Amplitude(e) => e.fmt(f),
            Self::Edge(e) => e.fmt(f),
            Self::WorkList(e) => e.fmt(f),
            Self::Numeric(e) => e.fmt(f),
            Self::Time(e) => e.fmt(f),
            Self::Geo(e) => e.fmt(f),
            Self::Fit {
                index,
                block,
                error,
            } => write!(f, "emitter {index}, block {block}: {error}"),
            Self::CoordinateRange => {
                f.write_str("waveform coordinate outside ±2^30 samples (rebase the source)")
            }
            Self::Emitter { index } => write!(f, "emitter {index} is invalid"),
            Self::Antenna { index, message } => write!(f, "emitter {index}: {message}"),
            Self::Continuous(e) => e.fmt(f),
            Self::WindowTooLong { index, points } => write!(
                f,
                "emitter {index}: a block needs a {points}-point source window, above the \
                 {MAX_WINDOW_LEN}-point limit; use shorter blocks"
            ),
            Self::SourceExhausted { index, block } => write!(
                f,
                "emitter {index}: its IQ file (end = \"stop\") ends before block {block}; \
                 use a longer recording, a shorter run, or end = \"zero_pad\" or \"loop\""
            ),
        }
    }
}

impl std::error::Error for SceneError {}

macro_rules! from_err {
    ($($t:ty => $v:ident),*) => {$(
        impl From<$t> for SceneError {
            fn from(e: $t) -> Self { Self::$v(e) }
        }
    )*};
}
from_err!(ResponseError => Response, AmplitudeError => Amplitude, EdgeError => Edge,
    WorkListError => WorkList, NumericError => Numeric, TimeError => Time,
    ContinuousError => Continuous, iqsim_geo::GeoError => Geo);

/// A continuous link's prepared state.
struct ContinuousLink {
    spec: ContinuousSpec,
    /// Index of the shared source among the builder's distinct sources.
    source_id: usize,
    /// The source reconstruction response φ.
    phi: TapResponse,
}

/// One pulse in target coordinates, with its edge shapes (tables are built per
/// segment offset).
#[derive(Clone, Copy, Debug)]
struct PulseShape {
    start: i64,
    fall_start: i64,
    amplitude: f32,
    rise_ps: i64,
    fall_ps: i64,
}

enum LinkWave {
    Cw,
    Continuous(Box<ContinuousLink>),
    Pulses {
        emission: TruthTime,
        pulses: Vec<PulseShape>,
    },
    Scheduled {
        entity: u32,
        channel: u16,
        power_w: f64,
    },
}

/// One block's pulses of a pulsed link: the coordinate origin and the pulses relative
/// to it, sorted by start.
struct BlockPulses {
    origin: TruthTime,
    pulses: Vec<PulseShape>,
}

struct LinkPropagationState {
    surveys: Mutex<Surveys>,
    track: Mutex<Track>,
}

struct ScenePropagation {
    settings: ResolvedPropagation,
    terrain: Option<Arc<Terrain>>,
    interval_ps: i64,
}

impl ScenePropagation {
    fn as_ref(&self) -> Propagation<'_> {
        Propagation {
            settings: &self.settings,
            terrain: self.terrain.as_deref(),
        }
    }
}

struct Link {
    geometry: PathGeometry,
    /// The antennas; `None` when both ends are the isotropic platform origin without
    /// an airframe (the gain is exactly 1).
    antennas: Option<LinkAntennas>,
    /// Original channel and half-open emission epoch for an operator-controlled link.
    epoch: Option<(usize, TruthTime, TruthTime)>,
    /// Effective parameter changes.
    boundaries: Vec<Boundary>,
    /// A navigation satellite's clock and visibility.
    satellite: Option<crate::gnss::Satellite>,
    /// Per-link terrain memos when propagation is enabled.
    prop: Option<LinkPropagationState>,
    carrier_uhz: i64,
    /// Amplitude × range, V·m.
    volts_m: f64,
    offset_uhz: i64,
    offset_hz: f64,
    offset: OffsetFrequency,
    wave: LinkWave,
}

/// Relative slack on the Farrow envelope bound for its f32 evaluation (a dozen
/// roundings of at most 2⁻²⁴ each, with margin).
const FARROW_ROUNDING_SLACK: f64 = 1e-5;

/// Prepared continuous segments of one block, by (link, is_reflected, segment index).
type PreparedWindows = BTreeMap<(usize, bool, usize), PreparedPath>;

/// A continuous segment's stage-1 window for one block.
struct PreparedPath {
    window: u32,
    /// Native coordinate of the window's z\[0\], Q32.32 bits.
    origin: i128,
    peak_env: f64,
}

/// What one block's geometry fit did for one path.
#[derive(Clone, Debug, PartialEq)]
pub struct PathLog {
    /// Geometry before culling, empty without propagation or for an unfitted link.
    pub observations: Vec<crate::geometry::PathObservation>,
    /// Emitter index.
    pub link: usize,
    /// The direct (or free-space) fit: segments (with residuals) and splits.
    pub fit: PathFit,
    /// The reflected ray's fit, when reflection is enabled.
    pub reflected: Option<PathFit>,
}

/// The geometry-fit log of one block (contracts §14.4).
#[derive(Clone, Debug, PartialEq)]
pub struct BlockLog {
    /// Whether each kept work-list segment is reflected, in work-list order.
    pub reflected_segments: Vec<bool>,
    /// Block number.
    pub block: u64,
    /// One entry per emitter, in emitter order (culled paths included).
    pub paths: Vec<PathLog>,
}

/// Immutable response data shared across scene revisions. Keys include the tap.
#[derive(Default)]
pub(crate) struct ResponseCache {
    /// Edge tables built so far, by key (built when a segment first needs them).
    tables: Mutex<BTreeMap<EdgeTableKey, Arc<BuiltEdgeTable>>>,
    /// Resampling kernels built so far, by key.
    kernels: Mutex<BTreeMap<ResampleKey, Arc<ResampleKernel>>>,
}

impl ResponseCache {
    // Moving uplinks can produce a new Doppler key on every segment.
    // The private relay cache is a memo only. Eviction never affects IQ.
    pub(crate) fn trim_relay_kernels(&self, limit: usize) {
        let mut kernels = self.kernels.lock().unwrap();
        if kernels.len() > limit {
            kernels.clear();
        }
    }
}

/// Builds work lists for one target of a [`Scene`].
pub struct SceneBuilder<'c> {
    response: TapResponse,
    scale: TargetScale,
    desc: TargetDesc,
    rate: SampleRate,
    cull_threshold_lsb: f64,
    clock: &'c (dyn ClockMap + Sync),
    blocks: BlockSpec,
    /// Doppler tolerance of the target response (pulses and continuous sources).
    doppler_tol_hz: f64,
    cache: Arc<ResponseCache>,
    propagation: Option<ScenePropagation>,
    /// Delays on every path beyond the light time (contracts §32).
    atmosphere: Option<Arc<AtmosphereModel>>,
    links: Vec<Link>,
    /// Samples the run keeps in total, if known: a final partial block is checked
    /// against the `stop` policy only up to it.
    sample_limit: Option<u64>,
}

/// The prompt 5 name of [`SceneBuilder`].
pub type StaticSceneBuilder<'c> = SceneBuilder<'c>;

/// Look-back allowed before a transmitter trajectory's start (prompt 9 decision).
const LOOKBACK: TruthDuration = iqsim_geo::MAX_LOOKBACK;

/// The coordinate of `seg` at its index j, Q32.32 bits.
fn coord_of(seg: &Segment, j: u64) -> Result<i128, SceneError> {
    seg.coord
        .as_ref()
        .ok_or(SceneError::CoordinateRange)?
        .at(j)
        .map_err(SceneError::Numeric)
}

/// Q32.32 target samples for `ps` picoseconds at `rate`: ⌊ps·num·2³²/(den·10¹²)⌋.
///
/// The whole-sample quotient and the remainder are split before the shift, so no
/// intermediate exceeds i128: |ps·num| < 2¹¹¹, and the remainder times 2³² < 2¹⁰⁴.
/// Greatest common divisor (Euclid).
fn gcd(mut a: u128, mut b: u128) -> u128 {
    while b != 0 {
        (a, b) = (b, a % b);
    }
    a
}

fn ps_to_coord(ps: i64, rate: SampleRate) -> Result<i64, SceneError> {
    let n = i128::from(ps) * i128::from(rate.num());
    let d = i128::from(rate.den()) * 1_000_000_000_000;
    let whole = n.div_euclid(d);
    let rem = n.rem_euclid(d);
    if whole.abs() >= i128::from(MAX_COORD_SAMPLES) {
        return Err(SceneError::CoordinateRange);
    }
    let frac = (rem << 32) / d;
    // |whole| < 2³⁰ and 0 ≤ frac < 2³², so this fits i64 and stays inside ±2⁶².
    Ok(((whole << 32) + frac) as i64)
}

/// Coordinate registers: `start` (Q32.32 bits, |start| < 2⁶²) and the variation's
/// fraction of a bit as D0, the variation's D1..D3.
fn coord_registers(
    start: i128,
    variation: &DelayPoly,
    len: u64,
) -> Result<PolyRegisters, SceneError> {
    if !(-i128::from(MAX_COORD_BITS)..i128::from(MAX_COORD_BITS)).contains(&start) {
        return Err(SceneError::CoordinateRange);
    }
    let mut regs = variation.registers();
    regs[0].hi = start as i64 as u64;
    Ok(PolyRegisters::from_poly(&DelayPoly::from_registers(
        regs, len,
    )?))
}

/// Rays with their terrain topology held as the renderer holds it.
pub(crate) struct HeldPaths<'a> {
    clock: &'a (dyn ClockMap + Sync),
    model: PathModel<'a>,
    index: usize,
    prop: Propagation<'a>,
    surveys: Surveys,
    track: Track,
}

impl HeldPaths<'_> {
    /// The rays at receive instant `t`, with the topology of channel sample `n`.
    pub(crate) fn at(
        &mut self,
        n: SampleIndex,
        t: AcqInstant,
    ) -> Result<crate::geometry::LinkPaths<crate::geometry::PathSolution>, SceneError> {
        let (model, prop) = (&self.model, &self.prop);
        self.track
            .piece_at(&mut self.surveys, model, prop, self.clock, n)
            .map_err(|error| SceneError::Fit {
                index: self.index,
                block: 0,
                error,
            })
            .and_then(|piece| {
                Ok(prop.solve_held(
                    model.geometry,
                    model.antennas,
                    model.carrier_uhz,
                    BoundarySide::Receive,
                    t,
                    &piece.held,
                )?)
            })
    }
}

impl<'c> SceneBuilder<'c> {
    /// Validates the target and prepares every link. Edge tables and resampling
    /// kernels at each emitter's nominal offset are built here (so a bad pulse or
    /// source fails at once); tables at Doppler-shifted offsets are built when a
    /// segment first needs them, before the block that uses them renders.
    pub fn new<S: Into<Scene>>(
        scene: S,
        target: &StaticTarget,
        clock: &'c (dyn ClockMap + Sync),
        blocks: BlockSpec,
    ) -> Result<Self, SceneError> {
        Self::cached(scene.into(), target, clock, blocks, Arc::default())
    }

    pub(crate) fn cached(
        scene: Scene,
        target: &StaticTarget,
        clock: &'c (dyn ClockMap + Sync),
        blocks: BlockSpec,
        cache: Arc<ResponseCache>,
    ) -> Result<Self, SceneError> {
        let response =
            TapResponse::new(target.kind, target.response, target.rate, target.center_uhz)?;
        let scale = TargetScale::new(target.full_scale_volts)?;
        if !(target.cull_threshold_lsb.is_finite() && target.cull_threshold_lsb >= 0.0) {
            return Err(SceneError::Amplitude(AmplitudeError::Bound));
        }
        let rate = target.rate;
        let mut links = Vec::with_capacity(scene.emitters.len());
        let mut sources: Vec<SharedSource> = Vec::new();
        for (i, e) in scene.emitters.iter().enumerate() {
            if !(e.power_w.is_finite() && e.power_w >= 0.0) || e.carrier_uhz <= 0 {
                return Err(SceneError::Emitter { index: i });
            }
            let carrier_hz = e.carrier_uhz as f64 * 1e-6;
            let lambda = SPEED_OF_LIGHT_M_S / carrier_hz;
            let volts_m = rms_volts(e.power_w) * lambda / (4.0 * core::f64::consts::PI);
            let offset_uhz = e
                .carrier_uhz
                .checked_sub(target.center_uhz)
                .ok_or(SceneError::Emitter { index: i })?;
            let offset_hz = offset_uhz as f64 * 1e-6;
            let wave = match &e.waveform {
                StaticWaveform::Cw => LinkWave::Cw,
                StaticWaveform::Continuous(spec) => {
                    if !(spec.scale.is_finite() && spec.scale >= 0.0)
                        || !(spec.peak.is_finite() && spec.peak >= 0.0)
                    {
                        return Err(SceneError::Emitter { index: i });
                    }
                    let phi = source_response(spec.response_rate(), spec.response)?;
                    let source_id = match sources.iter().position(|s| *s == spec.source) {
                        Some(p) => p,
                        None => {
                            sources.push(spec.source.clone());
                            sources.len() - 1
                        }
                    };
                    LinkWave::Continuous(Box::new(ContinuousLink {
                        spec: spec.clone(),
                        source_id,
                        phi,
                    }))
                }
                StaticWaveform::Pulses { emission, pulses } => {
                    let mut built = Vec::with_capacity(pulses.len());
                    for (j, p) in pulses.iter().enumerate() {
                        if p.fall_start_ps < p.start_ps
                            || !p.amplitude.is_finite()
                            || p.amplitude.abs() > iqsim_worklist::MAX_PULSE_AMPLITUDE
                            || (j > 0 && pulses[j - 1].start_ps > p.start_ps)
                        {
                            return Err(SceneError::Emitter { index: i });
                        }
                        built.push(PulseShape {
                            start: ps_to_coord(p.start_ps, rate)?,
                            fall_start: ps_to_coord(p.fall_start_ps, rate)?,
                            amplitude: p.amplitude,
                            rise_ps: p.rise_ps,
                            fall_ps: p.fall_ps,
                        });
                    }
                    LinkWave::Pulses {
                        emission: *emission,
                        pulses: built,
                    }
                }
                StaticWaveform::Scheduled { entity, channel } => LinkWave::Scheduled {
                    entity: *entity,
                    channel: *channel,
                    power_w: e.power_w,
                },
            };
            // Phase centres and antennas (prompt 10). Two origin mounts keep the exact
            // prompt 9 path: no wrapper, no gain.
            let plain = e.mount.is_origin() && scene.receiver_mount.is_origin();
            let (rx_traj, tx_inner, antennas): (Arc<dyn Trajectory>, Arc<dyn Trajectory>, _) =
                if plain {
                    (Arc::clone(&scene.receiver), Arc::clone(&e.trajectory), None)
                } else {
                    let antenna_err = |message: String| SceneError::Antenna { index: i, message };
                    let link = LinkAntennas {
                        tx: e.mount.installation(carrier_hz).map_err(antenna_err)?,
                        rx: scene
                            .receiver_mount
                            .installation(carrier_hz)
                            .map_err(antenna_err)?,
                    };
                    let rx: Arc<dyn Trajectory> = Arc::new(Mounted::new(
                        Arc::clone(&scene.receiver),
                        scene.receiver_mount.lever_arm_body_m,
                    )?);
                    let tx: Arc<dyn Trajectory> = Arc::new(Mounted::new(
                        Arc::clone(&e.trajectory),
                        e.mount.lever_arm_body_m,
                    )?);
                    let antennas = (!link.is_trivial()).then_some(link);
                    (rx, tx, antennas)
                };
            let tx: Arc<dyn Trajectory> = Arc::new(Lookback::new(tx_inner, LOOKBACK)?);
            links.push(Link {
                geometry: PathGeometry { rx: rx_traj, tx },
                antennas,
                epoch: None,
                boundaries: Vec::new(),
                satellite: e.satellite.clone(),
                prop: None,
                carrier_uhz: e.carrier_uhz,
                volts_m,
                offset_uhz,
                offset_hz,
                offset: OffsetFrequency::from_uhz(offset_uhz)?,
                wave,
            });
        }
        let builder = Self {
            desc: target_desc(target.kind, response.id(), scale.lsb_per_volt()),
            doppler_tol_hz: doppler_tolerance_hz(&response),
            response,
            scale,
            rate,
            cull_threshold_lsb: target.cull_threshold_lsb,
            clock,
            blocks,
            cache,
            propagation: None,
            atmosphere: None,
            links,
            sample_limit: None,
        };
        for link in &builder.links {
            match &link.wave {
                LinkWave::Cw | LinkWave::Scheduled { .. } => {}
                LinkWave::Continuous(c) => {
                    builder.kernel(c, link.offset_uhz)?;
                }
                LinkWave::Pulses { pulses, .. } => {
                    for p in pulses {
                        builder.table(p.rise_ps, link.offset_uhz)?;
                        builder.table(p.fall_ps, link.offset_uhz)?;
                    }
                }
            }
        }
        Ok(builder)
    }

    /// Bind each prepared path to its lifetime in transmitter time. Scheduled
    /// pulses select by emission, so even a long train straddling a retune is intact.
    pub(crate) fn set_epoch(
        &mut self,
        index: usize,
        channel: usize,
        from: TruthTime,
        to: TruthTime,
    ) {
        // The runtime drops empty intervals before building a scene. An empty
        // [MAX, MAX) has no finite split points, so the per-block filter below
        // would skip it and render the path for the whole run.
        debug_assert!(from < to, "empty emission epoch [{from:?}, {to:?})");
        let link = &mut self.links[index];
        link.epoch = Some((channel, from, to));
        if !matches!(link.wave, LinkWave::Scheduled { .. }) {
            for at in [from, to] {
                if at != TruthTime::MIN && at != TruthTime::MAX {
                    link.boundaries.push(Boundary {
                        at,
                        side: crate::geometry::BoundarySide::Emit,
                    });
                }
            }
        }
    }

    /// Prepare scheduled edge shapes known at resolution, before starting the pacer.
    pub(crate) fn prepare_edges(&self, link: usize, edges: [i64; 2]) -> Result<(), SceneError> {
        let path = &self.links[link];
        // A one-sample fit uses the same Doppler grid as the real work list.
        // This is a cache hint only. A different offset still gets its own table.
        let initial = fit_path(&self.model(path, None), self.clock, SampleIndex::ZERO, 1)
            .ok()
            .and_then(|fit| fit.segments.first().map(|s| s.offset_uhz));
        for edge in edges {
            self.table(edge, path.offset_uhz)?;
            if let Some(offset) = initial {
                self.table(edge, offset)?;
            }
        }
        Ok(())
    }

    /// The edge table for a linear edge of `rise_ps` at `offset_uhz`, built once.
    fn table(
        &self,
        rise_ps: i64,
        offset_uhz: i64,
    ) -> Result<(EdgeTableKey, Arc<BuiltEdgeTable>), SceneError> {
        let key = EdgeTableKey {
            response: self.response.id(),
            shape: EdgeShape::Linear { rise_ps },
            offset_uhz,
        };
        let cache = &self.cache.tables;
        let current = cache
            .lock()
            .map_err(|_| ContinuousError::Source("table cache lock poisoned".to_owned()))?;
        if let Some(t) = current.get(&key) {
            return Ok((key, Arc::clone(t)));
        }
        drop(current);
        let t = Arc::new(build_edge_table(&self.response, key.shape, offset_uhz)?);
        cache.lock().unwrap().insert(key, Arc::clone(&t));
        Ok((key, t))
    }

    /// The resampling kernel of φ into this target at `offset_uhz`, built once.
    fn kernel(
        &self,
        source: &ContinuousLink,
        offset_uhz: i64,
    ) -> Result<Arc<ResampleKernel>, SceneError> {
        let phi = &source.phi;
        let chips = source.spec.chips.map(|_| source.spec.rate);
        let key = ResampleKey {
            source: phi.id(),
            target: self.response.id(),
            offset_uhz,
            chips,
        };
        let cache = &self.cache.kernels;
        let current = cache
            .lock()
            .map_err(|_| ContinuousError::Source("kernel cache lock poisoned".to_owned()))?;
        if let Some(k) = current.get(&key) {
            return Ok(Arc::clone(k));
        }
        drop(current);
        let k = Arc::new(match chips {
            None => ResampleKernel::build(phi, &self.response, offset_uhz)?,
            Some(rate) => ResampleKernel::build_chips(rate, phi, &self.response, offset_uhz)?,
        });
        cache.lock().unwrap().insert(key, Arc::clone(&k));
        Ok(k)
    }

    /// Enables propagation (direct diffraction and optional ground reflection)
    /// using the default update interval [`TERRAIN_UPDATE_PS`].
    pub fn with_propagation(
        self,
        settings: ResolvedPropagation,
        terrain: Option<Arc<Terrain>>,
    ) -> Result<Self, SceneError> {
        self.with_propagation_interval(settings, terrain, TERRAIN_UPDATE_PS)
    }

    /// Enables propagation with an explicit terrain update interval, picoseconds.
    pub fn with_propagation_interval(
        mut self,
        settings: ResolvedPropagation,
        terrain: Option<Arc<Terrain>>,
        interval_ps: i64,
    ) -> Result<Self, SceneError> {
        // Validate interval up front.
        Surveys::new(interval_ps).map_err(|error| SceneError::Fit {
            index: 0,
            block: 0,
            error,
        })?;
        for link in &mut self.links {
            link.prop = Some(LinkPropagationState {
                surveys: Mutex::new(Surveys::new(interval_ps).expect("validated interval")),
                track: Mutex::new(Track::new()),
            });
        }
        self.propagation = Some(ScenePropagation {
            settings,
            terrain,
            interval_ps,
        });
        Ok(self)
    }

    /// Delays every path by the run's atmosphere (contracts §32).
    pub fn with_atmosphere(mut self, model: Arc<AtmosphereModel>) -> Self {
        self.atmosphere = Some(model);
        self
    }

    /// Declares how many samples the run keeps, so the `stop` check ignores the
    /// rendered-but-discarded tail of the final block.
    pub fn with_sample_limit(mut self, total: u64) -> Self {
        self.sample_limit = Some(total);
        self
    }

    /// The configured propagation update interval, when propagation is enabled.
    pub fn propagation_interval_ps(&self) -> Option<i64> {
        self.propagation.as_ref().map(|p| p.interval_ps)
    }

    /// The target's response.
    pub fn response(&self) -> &TapResponse {
        &self.response
    }

    /// The target's scale.
    pub fn scale(&self) -> &TargetScale {
        &self.scale
    }

    /// The geometry of emitter `index`'s path (receiver and look-back transmitter).
    pub fn path_geometry(&self, index: usize) -> Option<&PathGeometry> {
        self.links.get(index).map(|l| &l.geometry)
    }

    /// Initial held geometry for privileged truth, even for a silent scheduled link.
    pub(crate) fn initial_paths(
        &self,
        index: usize,
        prop: &Propagation<'_>,
    ) -> Result<crate::geometry::LinkPaths<crate::geometry::PathSolution>, SceneError> {
        let model = self.model(&self.links[index], None);
        let fail = |error| SceneError::Fit {
            index,
            block: 0,
            error,
        };
        let mut surveys = Surveys::new(TERRAIN_UPDATE_PS).map_err(fail)?;
        let piece = Track::new()
            .piece_at(&mut surveys, &model, prop, self.clock, SampleIndex::ZERO)
            .map_err(fail)?;
        let t = model
            .receive_instant(self.clock, SampleIndex::ZERO)
            .map_err(fail)?;
        Ok(prop.solve_held(
            model.geometry,
            model.antennas,
            model.carrier_uhz,
            BoundarySide::Receive,
            t,
            &piece.held,
        )?)
    }

    /// Held rays of emitter `index` at any sample, for the truth log.
    pub(crate) fn held_paths<'a>(&'a self, index: usize, prop: Propagation<'a>) -> HeldPaths<'a> {
        HeldPaths {
            clock: self.clock,
            // Rays are solved at the instant asked for, without a CW tone's shift by
            // the filter's group delay.
            model: PathModel {
                fold: None,
                ..self.model(&self.links[index], None)
            },
            index,
            prop,
            surveys: Surveys::new(TERRAIN_UPDATE_PS).expect("a valid interval"),
            track: Track::new(),
        }
    }

    /// The fit model of `link`; `origin` is a scheduled link's coordinate origin in
    /// the block being built (the epoch when absent).
    fn model<'a>(&'a self, link: &'a Link, origin: Option<TruthTime>) -> PathModel<'a> {
        let coord = match &link.wave {
            LinkWave::Cw => None,
            LinkWave::Continuous(c) => Some(CoordModel {
                rate: c.spec.rate,
                origin: c.spec.start,
            }),
            LinkWave::Pulses { emission, .. } => Some(CoordModel {
                rate: self.rate,
                origin: *emission,
            }),
            LinkWave::Scheduled { .. } => Some(CoordModel {
                rate: self.rate,
                origin: origin.unwrap_or(TruthTime::EPOCH),
            }),
        };
        let cw = matches!(link.wave, LinkWave::Cw);
        PathModel {
            geometry: &link.geometry,
            carrier_uhz: link.carrier_uhz,
            offset: link.offset,
            offset_hz: link.offset_hz,
            offset_uhz: link.offset_uhz,
            target_rate: self.rate,
            coord,
            fold: cw.then_some(&self.response),
            filtered: (!cw).then_some((&self.response, self.doppler_tol_hz)),
            atmosphere: self.atmosphere.as_deref(),
            satellite: link.satellite.as_ref(),
            volts_m: link.volts_m,
            antennas: link.antennas.as_ref(),
            boundaries: &link.boundaries,
        }
    }

    /// The fit model of emitter `index`'s path (for validation against
    /// [`PathModel::exact`]).
    pub fn path_model(&self, index: usize) -> Option<PathModel<'_>> {
        self.links.get(index).map(|l| self.model(l, None))
    }

    /// The ClockMap of this target.
    pub fn clock(&self) -> &dyn ClockMap {
        self.clock
    }

    /// The antennas of emitter `index`'s path (`None`: isotropic platform origins).
    pub fn link_antennas(&self, index: usize) -> Option<&LinkAntennas> {
        self.links.get(index).and_then(|l| l.antennas.as_ref())
    }

    /// Builds the work list of block `b`: fits every path, culls segments below the
    /// threshold, proves headroom and validates the result. Scheduled emitters are
    /// silent (see [`Self::build_block_with`]).
    pub fn build_block(&self, b: u64) -> Result<BlockWorkList, SceneError> {
        self.build_block_logged(b).map(|(w, _)| w)
    }

    /// [`build_block`](Self::build_block), also returning the block's fit log.
    pub fn build_block_logged(&self, b: u64) -> Result<(BlockWorkList, BlockLog), SceneError> {
        self.build_block_with(b, &[])
    }

    /// The truth-time interval `[first acquisition, last acquisition]` of block `b`.
    pub fn block_span(&self, b: u64) -> Result<(AcqInstant, AcqInstant), SceneError> {
        let block = self.blocks.block(b)?;
        let first = self.clock.instant(block.start())?;
        let last = self
            .clock
            .instant(block.start().checked_add(block.len() - 1)?)?;
        Ok((first, last))
    }

    /// The waveform-coordinate origin of every scheduled link in block `b`: the block's
    /// first acquisition, floored to the grid where truth time is a whole number of
    /// samples (contracts §16.2).
    ///
    /// Review fix: the origin used to be the earliest emission handed to the block, so
    /// a pulse's floored Q32.32 coordinate could depend on which other emissions were
    /// in the set. Now it depends only on the block, and on the sample grid the floored
    /// offset of an emission is the same in every block. A rate whose grid is longer
    /// than 2²⁰ samples falls back to the first acquisition itself.
    fn scheduled_origin(&self, b: u64) -> Result<TruthTime, SceneError> {
        let (first, _) = self.block_span(b)?;
        let t = first.ps().as_ps();
        let num = u128::from(self.rate.num());
        let per_ps = u128::from(self.rate.den()) * 1_000_000_000_000;
        let g = gcd(num, per_ps);
        let (period_ps, period_samples) = (per_ps / g, num / g);
        if period_samples > 1 << 20 {
            return Ok(TruthTime::from_ps(t));
        }
        // period_ps = period_samples / rate ≤ 2²⁰ s at a rate ≥ 1 S/s: fits i64.
        let p = i64::try_from(period_ps).map_err(|_| SceneError::CoordinateRange)?;
        Ok(TruthTime::from_ps(t.div_euclid(p) * p))
    }

    /// One block's pulses of every scheduled link, from the emissions handed to it.
    fn scheduled_pulses(
        &self,
        b: u64,
        emissions: &[Arc<Emission>],
    ) -> Result<Vec<Option<BlockPulses>>, SceneError> {
        let mut out = Vec::with_capacity(self.links.len());
        let mut block_origin = None;
        for (i, link) in self.links.iter().enumerate() {
            let wave = match &link.wave {
                LinkWave::Pulses { emission, pulses } => Some(BlockPulses {
                    origin: *emission,
                    pulses: pulses.clone(),
                }),
                LinkWave::Scheduled {
                    entity,
                    channel,
                    power_w,
                } => {
                    let mine: Vec<&Arc<Emission>> = emissions
                        .iter()
                        .filter(|e| {
                            e.emitter.0 == *entity
                                && e.channel == *channel
                                && link
                                    .epoch
                                    .is_none_or(|(_, lo, hi)| lo <= e.time && e.time < hi)
                        })
                        .collect();
                    if mine.is_empty() {
                        None
                    } else {
                        let origin = match block_origin {
                            Some(o) => o,
                            None => *block_origin.insert(self.scheduled_origin(b)?),
                        };
                        {
                            let mut pulses = Vec::new();
                            for e in mine {
                                if e.carrier_uhz != link.carrier_uhz {
                                    return Err(SceneError::Emitter { index: i });
                                }
                                let scale = if e.power_w == *power_w {
                                    1.0
                                } else if *power_w > 0.0 {
                                    libm::sqrt(e.power_w / power_w)
                                } else {
                                    return Err(SceneError::Emitter { index: i });
                                };
                                let shift = e
                                    .time
                                    .checked_since(origin)
                                    .map_err(SceneError::Time)?
                                    .as_ps();
                                let at = |ps: i64| {
                                    shift
                                        .checked_add(ps)
                                        .ok_or(SceneError::CoordinateRange)
                                        .and_then(|v| ps_to_coord(v, self.rate))
                                };
                                for p in &e.pulses {
                                    let amplitude = (f64::from(p.amplitude) * scale) as f32;
                                    if !(amplitude.is_finite()
                                        && amplitude.abs() <= iqsim_worklist::MAX_PULSE_AMPLITUDE)
                                    {
                                        return Err(SceneError::Emitter { index: i });
                                    }
                                    pulses.push(PulseShape {
                                        start: at(p.start_ps)?,
                                        fall_start: at(p.fall_start_ps)?,
                                        amplitude,
                                        rise_ps: p.rise_ps,
                                        fall_ps: p.fall_ps,
                                    });
                                }
                            }
                            // Stable: equal starts keep emission order.
                            pulses.sort_by_key(|p| p.start);
                            Some(BlockPulses { origin, pulses })
                        }
                    }
                }
                LinkWave::Cw | LinkWave::Continuous(_) => None,
            };
            out.push(wave);
        }
        Ok(out)
    }

    /// [`build_block_logged`](Self::build_block_logged) with the behavior engine's
    /// emissions for this block (contracts §16.2): every scheduled link renders the
    /// emissions of its entity. A scheduled link with no emission in the block is not
    /// fitted (its log entry has no segments).
    pub fn build_block_with(
        &self,
        b: u64,
        emissions: &[Arc<Emission>],
    ) -> Result<(BlockWorkList, BlockLog), SceneError> {
        let block = self.blocks.block(b)?;
        let n0 = block.start();
        let len = block.len();
        let waves = self.scheduled_pulses(b, emissions)?;
        let mut fits: Vec<LinkFit> = Vec::with_capacity(self.links.len());
        let has_reflection = self
            .propagation
            .as_ref()
            .is_some_and(|p| p.settings.reflection.is_some());
        for (i, link) in self.links.iter().enumerate() {
            if matches!(link.wave, LinkWave::Scheduled { .. }) && waves[i].is_none() {
                let empty = || PathFit {
                    segments: Vec::new(),
                    splits: Vec::new(),
                    v_ref: 0.0,
                };
                fits.push(LinkFit {
                    observations: Vec::new(),
                    direct: empty(),
                    reflected: has_reflection.then(empty),
                });
                continue;
            }
            let origin = waves[i].as_ref().map(|w| w.origin);
            let model = self.model(link, origin);
            let fit = match (&self.propagation, &link.prop) {
                (Some(prop_cfg), Some(state)) => {
                    let prop = prop_cfg.as_ref();
                    let mut surveys = state.surveys.lock().map_err(|_| {
                        ContinuousError::Source("propagation cache lock poisoned".to_owned())
                    })?;
                    let mut track = state.track.lock().map_err(|_| {
                        ContinuousError::Source("propagation cache lock poisoned".to_owned())
                    })?;
                    let mut fit = (|| -> Result<LinkFit, FitError> {
                        if model.satellite.is_none() {
                            return fit_paths(
                                &model,
                                &prop,
                                &mut surveys,
                                &mut track,
                                self.clock,
                                n0,
                                len,
                            );
                        }
                        let [direct, reflected] =
                            fit_on_grid(&model, n0, len, self.sample_limit, |a, n| {
                                fit_paths(&model, &prop, &mut surveys, &mut track, self.clock, a, n)
                                    .map(|f| [Some(f.direct), f.reflected])
                            })?;
                        let direct = direct.expect("a block holds at least one cell");
                        // Terrain is observed only where the satellite is received.
                        let mut observations = Vec::new();
                        if let (Some(a), Some(z)) =
                            (direct.segments.first(), direct.segments.last())
                        {
                            let (first, end) = (n0.get() + a.first, n0.get() + z.first + z.len);
                            let from = SampleIndex::new(first);
                            let pieces = track.pieces(
                                &mut surveys,
                                &model,
                                &prop,
                                self.clock,
                                from,
                                end - first,
                            )?;
                            observations =
                                observations_in(&pieces, &model, &prop, self.clock, first, end)?;
                        }
                        Ok(LinkFit {
                            observations,
                            direct,
                            reflected,
                        })
                    })()
                    .map_err(|error| SceneError::Fit {
                        index: i,
                        block: b,
                        error,
                    })?;
                    debug_assert!(
                        link.epoch.is_none_or(|(_, lo, hi)| {
                            lo < hi
                                && (!link.boundaries.is_empty()
                                    || matches!(link.wave, LinkWave::Scheduled { .. })
                                    || (lo == TruthTime::MIN && hi == TruthTime::MAX))
                        }),
                        "continuous epoch {:?} has no split points",
                        link.epoch
                    );
                    if let Some((_, lo, hi)) = link.epoch
                        && !link.boundaries.is_empty()
                    {
                        let filter_ray = |ray: &mut PathFit,
                                          is_reflected: bool,
                                          surveys: &mut Surveys,
                                          track: &mut Track|
                         -> Result<(), SceneError> {
                            let mut active = Vec::new();
                            for seg in ray.segments.drain(..) {
                                let n = n0.checked_add(seg.first)?;
                                let emitted = (|| -> Result<Option<TruthTime>, FitError> {
                                    let t = model.receive_instant(self.clock, n)?;
                                    let piece =
                                        track.piece_at(surveys, &model, &prop, self.clock, n)?;
                                    let sol = if is_reflected {
                                        prop.held_reflection(
                                            model.geometry,
                                            model.antennas,
                                            model.carrier_uhz,
                                            BoundarySide::Receive,
                                            t,
                                            &piece.held,
                                        )?
                                    } else {
                                        Some(prop.held_direct(
                                            model.geometry,
                                            model.antennas,
                                            BoundarySide::Receive,
                                            t,
                                            &piece.held,
                                        )?)
                                    };
                                    sol.map(|s| model.solution_waveform_instant(&s).map(|t| t.ps()))
                                        .transpose()
                                })()
                                .map_err(|error| SceneError::Fit {
                                    index: i,
                                    block: b,
                                    error,
                                })?;
                                if emitted.is_some_and(|e| lo <= e && e < hi) {
                                    active.push(seg);
                                }
                            }
                            ray.splits.retain(|sp| {
                                active
                                    .iter()
                                    .any(|s| s.first <= sp.at && sp.at <= s.first + s.len)
                            });
                            ray.segments = active;
                            Ok(())
                        };
                        filter_ray(&mut fit.direct, false, &mut surveys, &mut track)?;
                        if let Some(ref mut refl) = fit.reflected {
                            filter_ray(refl, true, &mut surveys, &mut track)?;
                        }
                        let span_of = |segs: &[Segment]| {
                            segs.first()
                                .zip(segs.last())
                                .map(|(a, z)| (n0.get() + a.first, n0.get() + z.first + z.len))
                        };
                        let d_span = span_of(&fit.direct.segments);
                        let r_span = fit.reflected.as_ref().and_then(|r| span_of(&r.segments));
                        if d_span != Some((n0.get(), n0.get() + len)) {
                            let map_err = |error| SceneError::Fit {
                                index: i,
                                block: b,
                                error,
                            };
                            let pieces = track
                                .pieces(&mut surveys, &model, &prop, self.clock, n0, len)
                                .map_err(map_err)?;
                            let mut obs = Vec::new();
                            if let Some((da, db)) = d_span {
                                obs.extend(
                                    observations_in(&pieces, &model, &prop, self.clock, da, db)
                                        .map_err(map_err)?,
                                );
                                if let Some((_, rb)) = r_span
                                    && rb > db
                                {
                                    obs.extend(
                                        observations_in(&pieces, &model, &prop, self.clock, db, rb)
                                            .map_err(map_err)?,
                                    );
                                }
                            } else if let Some((ra, rb)) = r_span {
                                obs.extend(
                                    observations_in(&pieces, &model, &prop, self.clock, ra, rb)
                                        .map_err(map_err)?,
                                );
                            }
                            fit.observations = obs;
                        }
                    }
                    fit
                }
                _ => {
                    let mut fit = if model.satellite.is_some() {
                        fit_on_grid(&model, n0, len, self.sample_limit, |a, n| {
                            fit_path(&model, self.clock, a, n).map(|f| [Some(f), None])
                        })
                        .map(|[direct, _]| direct.expect("a block holds at least one cell"))
                    } else {
                        fit_path(&model, self.clock, n0, len)
                    }
                    .map_err(|error| SceneError::Fit {
                        index: i,
                        block: b,
                        error,
                    })?;
                    // Continuous epochs are cut at their split points. Without any, an
                    // epoch must cover the whole run, or skipping the filter is wrong.
                    debug_assert!(
                        link.epoch.is_none_or(|(_, lo, hi)| {
                            lo < hi
                                && (!link.boundaries.is_empty()
                                    || matches!(link.wave, LinkWave::Scheduled { .. })
                                    || (lo == TruthTime::MIN && hi == TruthTime::MAX))
                        }),
                        "continuous epoch {:?} has no split points",
                        link.epoch
                    );
                    if let Some((_, lo, hi)) = link.epoch
                        && !link.boundaries.is_empty()
                    {
                        let mut active = Vec::new();
                        for seg in fit.segments {
                            let t = model
                                .receive_instant(self.clock, n0.checked_add(seg.first)?)
                                .map_err(|error| SceneError::Fit {
                                    index: i,
                                    block: b,
                                    error,
                                })?;
                            let emitted = model
                                .waveform_instant(&link.geometry.at(t)?)
                                .map_err(|error| SceneError::Fit {
                                    index: i,
                                    block: b,
                                    error,
                                })?
                                .ps();
                            if lo <= emitted && emitted < hi {
                                active.push(seg);
                            }
                        }
                        fit.splits.retain(|sp| {
                            active
                                .iter()
                                .any(|s| s.first <= sp.at && sp.at <= s.first + s.len)
                        });
                        fit.segments = active;
                    }
                    LinkFit {
                        observations: Vec::new(),
                        direct: fit,
                        reflected: None,
                    }
                }
            };
            fits.push(fit);
        }

        let (windows, prepared) = self.continuous_windows(b, n0, len, &fits)?;
        let mut arena = EdgeTableArena::default();
        let mut arena_index: BTreeMap<EdgeTableKey, u32> = BTreeMap::new();
        let mut work = BlockWorkList {
            target: self.desc,
            block: b,
            first_sample: n0.get(),
            len,
            paths: Vec::new(),
            cw: Vec::new(),
            trains: Vec::new(),
            pulses: Vec::new(),
            continuous: Vec::new(),
            tables: Arc::new(EdgeTableArena::default()),
            windows: Arc::new(windows),
        };
        let mut headroom = Headroom::new();
        let mut reflected_segments = Vec::new();
        for (source, link) in self.links.iter().enumerate() {
            let mut cw_emission: Option<EmissionRef> = None;
            let link_fit = &fits[source];
            let rays = [(false, &link_fit.direct)]
                .into_iter()
                .chain(link_fit.reflected.as_ref().map(|r| (true, r)));
            for (is_reflected, fit) in rays {
                let mut ray_bound = 0.0_f64;
                let mut any = false;
                for (si, seg) in fit.segments.iter().enumerate() {
                    // Per segment: the envelope bound, the emission, the window origin.
                    let (peak_env, emission, origin, native) = match &link.wave {
                        LinkWave::Cw => (1.0, None, 0_i128, false),
                        LinkWave::Continuous(_) => {
                            let Some(p) = prepared.get(&(source, is_reflected, si)) else {
                                continue;
                            };
                            (p.peak_env, Some(Err(p.window)), p.origin, true)
                        }
                        LinkWave::Pulses { .. } | LinkWave::Scheduled { .. } => {
                            let Some(BlockPulses { pulses, .. }) = &waves[source] else {
                                continue;
                            };
                            // The coordinate is non-decreasing, so the segment's ends bound
                            // it.
                            let lo = coord_of(seg, 0)?;
                            let hi = coord_of(seg, seg.len - 1)?;
                            let limit = i128::from(MAX_COORD_BITS);
                            // Clamped to ±2³⁰ samples only for the activity test.
                            let (lo_c, hi_c) = (
                                lo.clamp(-limit, limit) as i64,
                                hi.clamp(-limit, limit) as i64,
                            );
                            // Activity from the nominal-offset tables (built at
                            // construction). A table's extent is its response support,
                            // the same at any offset up to one cell of resolution, so one
                            // sample of margin keeps the test conservative; an extra pulse
                            // only adds zeros.
                            let mut active = Vec::new();
                            for p in pulses {
                                let (_, rt) = self.table(p.rise_ps, link.offset_uhz)?;
                                let (_, ft) = self.table(p.fall_ps, link.offset_uhz)?;
                                let end = |t: &BuiltEdgeTable| {
                                    t.u_lo + ((t.points.len() as i64 - 1) << (32 - t.log2_res))
                                };
                                let margin = 1_i64 << 32;
                                let on = (p.start + rt.u_lo).min(p.fall_start + ft.u_lo) - margin;
                                let off =
                                    (p.start + end(&rt)).max(p.fall_start + end(&ft)) + margin;
                                if on <= hi_c && off >= lo_c {
                                    let (rk, rt) = self.table(p.rise_ps, seg.offset_uhz)?;
                                    let (fk, ft) = self.table(p.fall_ps, seg.offset_uhz)?;
                                    active.push((p, rk, rt, fk, ft));
                                }
                            }
                            if active.is_empty() {
                                continue;
                            }
                            if !(lo.abs() < limit && hi.abs() < limit) {
                                return Err(SceneError::CoordinateRange);
                            }
                            let mut built = Vec::with_capacity(active.len());
                            for (p, rk, rt, fk, ft) in active {
                                let mut id = |k: EdgeTableKey,
                                              t: &BuiltEdgeTable|
                                 -> Result<u32, SceneError> {
                                    if let Some(&i) = arena_index.get(&k) {
                                        return Ok(i);
                                    }
                                    let i = arena.push(t.u_lo, t.log2_res, &t.points)?;
                                    arena_index.insert(k, i);
                                    Ok(i)
                                };
                                let rise_table = id(rk, &rt)?;
                                let fall_table = id(fk, &ft)?;
                                built.push(Pulse {
                                    start: p.start,
                                    fall_start: p.fall_start,
                                    amplitude: p.amplitude,
                                    rise_table,
                                    fall_table,
                                    _pad: 0,
                                });
                            }
                            // Peak envelope: the largest sum of A·(peak_rise + peak_fall)
                            // over pulses whose extents overlap one point (a maximum is
                            // reached at some pulse's start).
                            let extent = |p: &Pulse| {
                                let (on, off) = arena.pulse_extent(p);
                                let pk = f64::from(arena.headers[p.rise_table as usize].peak)
                                    + f64::from(arena.headers[p.fall_table as usize].peak);
                                (on, off, f64::from(p.amplitude.abs()) * pk)
                            };
                            let mut peak = 0.0_f64;
                            for a in &built {
                                let (on_a, _, _) = extent(a);
                                let s: f64 = built
                                    .iter()
                                    .map(extent)
                                    .filter(|&(on, off, _)| on <= on_a && off >= on_a)
                                    .map(|(_, _, v)| v)
                                    .sum();
                                peak = peak.max(s);
                            }
                            (peak, Some(Ok(built)), 0, false)
                        }
                    };
                    // Cull segment by segment (lossless at the default threshold: every
                    // component of a culled segment rounds to 0), and bound each ray by
                    // its largest segment (segments of one ray never overlap in time;
                    // direct and reflected rays sum in headroom).
                    let bound = seg.amplitude.bound();
                    if self.scale.peak_lsb(bound, peak_env)? < self.cull_threshold_lsb {
                        continue;
                    }
                    // The envelope bound is taken as at least 1, so the proof also covers
                    // the kernel's intermediate m = a·lsb_per_volt (contracts §2).
                    ray_bound = ray_bound.max(self.scale.peak_lsb(bound, peak_env.max(1.0))?);
                    any = true;
                    let emission = match emission {
                        Some(Err(window)) => {
                            work.continuous.push(ContinuousEmission { window, _pad: 0 });
                            EmissionRef {
                                kind: EMISSION_CONTINUOUS,
                                index: (work.continuous.len() - 1) as u32,
                            }
                        }
                        Some(Ok(pulses)) => {
                            let first = work.pulses.len() as u32;
                            let count = pulses.len() as u32;
                            work.pulses.extend(pulses);
                            work.trains.push(PulseTrain {
                                first_pulse: first,
                                pulse_count: count,
                            });
                            EmissionRef {
                                kind: EMISSION_PULSE_TRAIN,
                                index: (work.trains.len() - 1) as u32,
                            }
                        }
                        None => *cw_emission.get_or_insert_with(|| {
                            work.cw.push(CwEmission {
                                envelope: [1.0, 0.0],
                            });
                            EmissionRef {
                                kind: EMISSION_CW,
                                index: (work.cw.len() - 1) as u32,
                            }
                        }),
                    };
                    let coord = match &seg.coord {
                        Some(c) => coord_registers(c.start - origin, &c.variation, seg.len)?,
                        None => PolyRegisters::from_poly(&DelayPoly::from_f64_differences(
                            [0.0; 4], seg.len,
                        )?),
                    };
                    reflected_segments.push(is_reflected);
                    work.paths.push(PathSegment {
                        delay: PolyRegisters::from_poly(&seg.delay),
                        coord,
                        phase: PolyRegisters::from_poly(&seg.phase),
                        block: b,
                        amplitude: seg.amplitude,
                        target: 0,
                        coord_units: if native {
                            COORD_NATIVE_SAMPLES
                        } else {
                            COORD_TARGET_SAMPLES
                        },
                        coord_source: source as u32,
                        emission,
                        first: seg.first as u32,
                        len: seg.len as u32,
                    });
                }
                if any {
                    headroom.add(ray_bound)?;
                }
            }
        }
        work.tables = Arc::new(arena);
        work.validate()?;
        let log = BlockLog {
            reflected_segments,
            block: b,
            paths: fits
                .into_iter()
                .enumerate()
                .map(|(link, fit)| PathLog {
                    link: self.links[link].epoch.map_or(link, |x| x.0),
                    observations: fit.observations,
                    fit: fit.direct,
                    reflected: fit.reflected,
                })
                .collect(),
        };
        Ok((work, log))
    }

    /// Stage 1 for block `b`: the windows of every continuous segment that is not
    /// culled, keyed by (link, is_reflected, segment index), with origin and envelope
    /// bound.
    ///
    /// Segments that share a source, ray kind, kernel (so a Doppler-shifted offset),
    /// start, timeline and level factor share one window covering all of their
    /// coordinates. Direct and reflected rays keep separate windows so a large
    /// excess delay does not force filtering the silent gap between them.
    fn continuous_windows(
        &self,
        b: u64,
        n0: SampleIndex,
        len: u64,
        fits: &[LinkFit],
    ) -> Result<(SourceWindowArena, PreparedWindows), SceneError> {
        struct Pending {
            key: (usize, bool, usize),
            /// Absolute native coordinate at the segment start, Q32.32 bits.
            w0: i128,
            /// Absolute native coordinate at the segment end, Q32.32 bits.
            w1: i128,
            kernel: Arc<ResampleKernel>,
        }
        // Grouped by everything the window depends on: source, kernel, start, timeline
        // (review fix: the end policy was missing), level factor, and ray kind.
        type Key = (usize, ResampleKey, i64, u64, EndPolicy, u64, bool);
        let mut groups: BTreeMap<Key, Vec<Pending>> = BTreeMap::new();
        // Samples of this block the run keeps (review fix: `stop` checked the discarded
        // tail of a final partial block).
        let keep = match self.sample_limit {
            Some(total) => total.saturating_sub(b.saturating_mul(len)).min(len),
            None => len,
        };
        for (i, link) in self.links.iter().enumerate() {
            let LinkWave::Continuous(c) = &link.wave else {
                continue;
            };
            let rays = [(false, &fits[i].direct)]
                .into_iter()
                .chain(fits[i].reflected.as_ref().map(|r| (true, r)));
            for (is_reflected, ray) in rays {
                // Retarded time is monotone inside a segment, but can jump at a
                // reflector switch or an ionospheric formula change. Check each kept
                // segment of such a ray for Stop.
                let kept = ray.segments.iter().rev().filter(|seg| seg.first < keep);
                for last in kept.take_while(|_| c.spec.timeline.policy == EndPolicy::Stop) {
                    let end = keep.min(last.first + last.len);
                    let n = n0.checked_add(end - 1)?;
                    let model = self.model(link, None);
                    let w = if is_reflected {
                        let (Some(prop_cfg), Some(state)) = (&self.propagation, &link.prop) else {
                            unreachable!("reflected segments require propagation");
                        };
                        let prop = prop_cfg.as_ref();
                        let mut surveys = state.surveys.lock().map_err(|_| {
                            ContinuousError::Source("propagation cache lock poisoned".to_owned())
                        })?;
                        let mut track = state.track.lock().map_err(|_| {
                            ContinuousError::Source("propagation cache lock poisoned".to_owned())
                        })?;
                        (|| -> Result<i128, FitError> {
                            let exact = track.exact(&mut surveys, &model, &prop, self.clock, n)?;
                            exact.reflected.and_then(|r| r.coord).ok_or_else(|| {
                                FitError::Geo(iqsim_geo::GeoError::LightTime(
                                    "reflected continuous source has no coordinate".into(),
                                ))
                            })
                        })()
                        .map_err(|error| SceneError::Fit {
                            index: i,
                            block: b,
                            error,
                        })?
                    } else {
                        model
                            .exact_coord(self.clock, n)
                            .map_err(|error| SceneError::Fit {
                                index: i,
                                block: b,
                                error,
                            })?
                    };
                    if c.spec.timeline.exhausted(w) {
                        return Err(SceneError::SourceExhausted { index: i, block: b });
                    }
                    let steps = self
                        .atmosphere
                        .as_ref()
                        .is_some_and(|a| a.ionosphere.is_some());
                    if !is_reflected && !steps {
                        break; // Direct emission time is monotone across all segments.
                    }
                }
                for (si, seg) in ray.segments.iter().enumerate() {
                    let kernel = self.kernel(c, seg.offset_uhz)?;
                    // Lossless pre-filter cull: |z| ≤ l1_max·peak|x|, so nothing in this
                    // segment can reach the threshold.
                    let bound = FARROW_LEBESGUE
                        * kernel.l1_max()
                        * c.spec.peak
                        * (1.0 + FARROW_ROUNDING_SLACK);
                    if self
                        .scale
                        .peak_lsb(seg.amplitude.bound() * c.spec.scale, bound)?
                        < self.cull_threshold_lsb
                    {
                        continue;
                    }
                    let t = c.spec.timeline;
                    let key = (
                        c.source_id,
                        kernel.key(),
                        c.spec.start.as_ps(),
                        t.len,
                        t.policy,
                        c.spec.scale.to_bits(),
                        is_reflected,
                    );
                    groups.entry(key).or_default().push(Pending {
                        key: (i, is_reflected, si),
                        w0: coord_of(seg, 0)?,
                        w1: coord_of(seg, seg.len - 1)?,
                        kernel,
                    });
                }
            }
        }
        let mut arena = SourceWindowArena::default();
        let mut out = BTreeMap::new();
        for pending in groups.values() {
            let LinkWave::Continuous(c) = &self.links[pending[0].key.0].wave else {
                unreachable!("grouped links are continuous");
            };
            let kernel = &pending[0].kernel;
            let log2_up = kernel.log2_up();
            let shift = 32 - log2_up;
            let lo = pending.iter().map(|p| p.w0).min().unwrap_or_default();
            let hi = pending.iter().map(|p| p.w1).max().unwrap_or_default();
            // z cells, with the Farrow taps and one cell of margin on each side.
            let m_lo = (lo >> shift) - FARROW_BEFORE as i128 - 1;
            let m_hi = (hi >> shift) + FARROW_AFTER as i128 + 1;
            let m_lo = i64::try_from(m_lo).map_err(|_| SceneError::CoordinateRange)?;
            let z_len = usize::try_from(m_hi - i128::from(m_lo))
                .map_err(|_| SceneError::CoordinateRange)?;
            // Review fix: reject an oversized window before allocating or reading it.
            if z_len > MAX_WINDOW_LEN as usize {
                return Err(SceneError::WindowTooLong {
                    index: pending[0].key.0,
                    points: z_len as u64,
                });
            }
            let (first, last) = kernel.source_span(m_lo, z_len);
            if c.spec.timeline.all_zero(first, last) {
                continue;
            }
            let z = {
                let mut src = c
                    .spec
                    .source
                    .0
                    .lock()
                    .map_err(|_| ContinuousError::Source("source lock poisoned".to_owned()))?;
                kernel.filter_window(&c.spec.timeline, src.as_mut(), m_lo, z_len, c.spec.scale)?
            };
            let window = arena.push(log2_up, &z)?;
            let peak = f64::from(arena.headers[window as usize].peak);
            let origin = i128::from(m_lo) << shift;
            for p in pending {
                let local = p.w0 - origin;
                if !(0..i128::from(MAX_COORD_BITS)).contains(&local) {
                    return Err(SceneError::CoordinateRange);
                }
                out.insert(
                    p.key,
                    PreparedPath {
                        window,
                        origin,
                        peak_env: FARROW_LEBESGUE * peak * (1.0 + FARROW_ROUNDING_SLACK),
                    },
                );
            }
        }
        Ok((arena, out))
    }

    /// Channel sample index of block `b`'s first sample.
    pub fn block_start(&self, b: u64) -> Result<SampleIndex, SceneError> {
        Ok(self.blocks.block(b)?.start())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coordinate_conversion_never_overflows_its_intermediates() {
        // Regression (prompt 5 review): rate (2⁴⁸ − 1)/2³² and 10¹⁶ ps is ≈ 6.55·10⁸
        // samples, in range, but ps·num·2³² needs 134 bits.
        let rate = SampleRate::from_ratio((1 << 48) - 1, 1 << 32).unwrap();
        let ps = 10_000_000_000_000_000_i64;
        let q = ps_to_coord(ps, rate).unwrap();
        // Exact reference: ⌊ps·num·2³²/(den·10¹²)⌋ by big-integer long division in u128
        // pieces: ps·num < 2¹¹¹, so split as (whole, rem) and shift the remainder.
        let n = u128::from(ps as u64) * u128::from(rate.num());
        let d = u128::from(rate.den()) * 1_000_000_000_000;
        let expect = ((n / d) << 32) + ((n % d) << 32) / d;
        assert_eq!(q as u128, expect);
        assert_eq!(q >> 32, 655_359_999);
        // −1 ps = −1.6·10⁻⁵ samples = −68 719.48 Q32.32 units, floored.
        assert_eq!(
            ps_to_coord(-1, SampleRate::from_hz(16_000_000).unwrap()).unwrap(),
            -68_720
        );
        assert_eq!(
            ps_to_coord(i64::MAX, rate),
            Err(SceneError::CoordinateRange)
        );
        assert_eq!(
            ps_to_coord(i64::MIN, rate),
            Err(SceneError::CoordinateRange)
        );
    }

    #[test]
    fn cw_epoch_cuts_direct_and_reflected_at_each_rays_own_emission_time() {
        let rate_hz = 10_000_000;
        let rate = SampleRate::from_hz(rate_hz).unwrap();
        let clock = iqsim_core::IdealClockMap::new(iqsim_core::ChannelTimebase::new(
            TruthTime::EPOCH,
            rate,
        ));
        let blocks = BlockSpec::new(250).unwrap(); // 25 µs block
        let tx = Arc::new(iqsim_geo::Static::new(
            iqsim_geo::Geodetic {
                lat_rad: 0.0,
                lon_rad: 0.0,
                h_m: 10_000.0,
            },
            Quat::IDENTITY,
        ));
        let rx = Arc::new(iqsim_geo::Static::new(
            iqsim_geo::Geodetic {
                lat_rad: 0.0,
                lon_rad: 0.036_f64.to_radians(),
                h_m: 2_000.0,
            },
            Quat::IDENTITY,
        ));
        let carrier = 1_090_000_000_000_000_i64;
        let scene = Scene {
            receiver: Arc::clone(&rx) as Arc<dyn Trajectory>,
            receiver_mount: MountPlan::origin(),
            emitters: vec![SceneEmitter {
                satellite: None,
                trajectory: Arc::clone(&tx) as Arc<dyn Trajectory>,
                mount: MountPlan::origin(),
                carrier_uhz: carrier,
                power_w: 1.0,
                waveform: StaticWaveform::Cw,
            }],
        };
        let half = rate_hz as i64 * 1_000_000 / 2;
        let tgt = StaticTarget {
            kind: TapKind::VirtualReceiver,
            center_uhz: carrier,
            rate,
            response: ResponseSpec {
                passband_edge_uhz: half * 3 / 5,
                stopband_edge_uhz: half * 4 / 5,
                stopband_atten_mdb: 80_000,
                group_delay_ps: 3_000_000,
            },
            full_scale_volts: 1.0,
            cull_threshold_lsb: iqsim_core::amplitude::LOSSLESS_CULL_LSB,
        };
        let row = iqsim_terrain::GroundConstants::new(1.09e9, 4.0, 0.0).unwrap();
        let prop = ResolvedPropagation {
            k_factor: 4.0 / 3.0,
            reflection: Some(crate::propagation::ResolvedReflection {
                roughness_m: 0.0,
                ground: crate::propagation::ResolvedMaterial::Table {
                    path: "in-memory".into(),
                    byte_len: 0,
                    sha256: String::new(),
                    metadata: crate::propagation::TableMetadata {
                        format: "iqsim-ground/1",
                        rows: 1,
                        range_uhz: [carrier; 2],
                    },
                    data: Arc::new(iqsim_terrain::GroundTable::new(vec![row]).unwrap()),
                },
            }),
        };
        let mut builder = SceneBuilder::new(&scene, &tgt, &clock, blocks)
            .unwrap()
            .with_propagation(prop, None)
            .unwrap();
        // Disable at t_emit = 10 µs. Direct delay ≈ 29.8 µs (arrives ≈ 39.8 µs);
        // reflected delay ≈ 42.2 µs (arrives ≈ 52.2 µs).
        let stop_emit = TruthTime::from_ps(10_000_000);
        builder.set_epoch(0, 0, TruthTime::MIN, stop_emit);

        // Block 1 covers 25..50 µs: both rays start on, the 3 µs group delay moves direct turn-off to ~42.9 µs,
        // reflected stays on for the entire block.
        let (w1, log1) = builder.build_block_logged(1).unwrap();
        let d_segs = &log1.paths[0].fit.segments;
        let r_segs = log1.paths[0]
            .reflected
            .as_ref()
            .unwrap()
            .segments
            .as_slice();
        assert_eq!(d_segs.len(), 1, "direct keeps only pre-disable segment");
        assert_eq!(d_segs[0].first, 0);
        assert_eq!(d_segs[0].len, 179); // ceil((39.87 + 3 − 25) µs × 10 MHz)
        assert_eq!(r_segs.len(), 1, "reflected stays on across block 1");
        assert_eq!(r_segs[0].first, 0);
        assert_eq!(r_segs[0].len, 250);
        assert_eq!(w1.paths.len(), 2);

        // Block 2 covers 50..75 µs: direct is completely silent, the delayed reflection runs until ~55.2 µs.
        let (w2, log2) = builder.build_block_logged(2).unwrap();
        assert!(log2.paths[0].fit.segments.is_empty());
        let r_segs2 = log2.paths[0]
            .reflected
            .as_ref()
            .unwrap()
            .segments
            .as_slice();
        assert_eq!(r_segs2.len(), 1);
        assert_eq!(r_segs2[0].first, 0);
        assert_eq!(r_segs2[0].len, 53); // Echo turn-off just after 55.2 µs.
        assert_eq!(w2.paths.len(), 1);
        assert_eq!(w2.paths[0].coord_source, 0);

        // Block 3 covers 75..100 µs: both rays are off.
        let (w3, _) = builder.build_block_logged(3).unwrap();
        assert!(w3.paths.is_empty());

        // Free-space CW uses the same group-delayed clock and inverse boundary cut
        // as the propagation direct ray.
        let mut free = SceneBuilder::new(&scene, &tgt, &clock, blocks).unwrap();
        free.set_epoch(0, 0, TruthTime::MIN, stop_emit);
        let (_, free_log1) = free.build_block_logged(1).unwrap();
        assert_eq!(free_log1.paths[0].fit.segments.len(), 1);
        assert_eq!(free_log1.paths[0].fit.segments[0].first, 0);
        assert_eq!(free_log1.paths[0].fit.segments[0].len, 179);
        assert_eq!(free_log1.paths[0].fit.splits.len(), 1);
        assert_eq!(free_log1.paths[0].fit.splits[0].at, 179);
        let (free_w2, free_log2) = free.build_block_logged(2).unwrap();
        assert!(free_log2.paths[0].fit.segments.is_empty());
        assert!(free_log2.paths[0].fit.splits.is_empty());
        assert!(free_w2.paths.is_empty());
    }
}
