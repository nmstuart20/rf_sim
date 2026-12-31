//! Deterministic numeric and time foundations.
//! Per the plan section "Time, numerics and determinism", this crate owns
//! integer time, fixed-point delay and phase, deterministic sin/cos, and Philox RNG.
//! It also owns the ClockMap trait and shared commit-boundary time types.
//!
//! Implemented so far (prompt 1):
//!
//! - [`TruthTime`] and [`TruthDuration`]: i64 picoseconds, checked arithmetic.
//! - [`SampleRate`]: exact reduced rational with bounded numerator and denominator.
//! - [`SampleIndex`] and [`ChannelTimebase`]: exact index ↔ time conversions.
//! - [`ClockMap`] with [`IdealClockMap`], and the separate [`TimestampClock`].
//! - [`Block`], [`BlockSpec`] and the [`Blocks`] iterator.
//!
//! Prompt 2 added the numeric core every render backend shares, written so the CUDA
//! backend can port it line by line:
//!
//! - [`wide`]: 128-bit wrapping arithmetic from 64-bit primitives.
//! - [`Delay`] (Q32.32 samples) and [`Phase`] (u64 cycle fraction), with the
//!   ties-to-even float → integer rules ([`f64_to_i64_ties_even`]).
//! - [`BlockPoly`] ([`DelayPoly`], [`PhasePoly`]): Newton-form cubic block polynomials
//!   with exact jump and three-add stepping, up to [`MAX_BLOCK_LEN`] samples.
//! - [`sincos`] over [`SIN_TABLE`].
//! - [`OffsetFrequency::phase_at`]: carrier-offset phase from exact time.
//!
//! Prompt 3 added randomness. Every random draw in the simulator comes from here:
//!
//! - [`philox4x32_10`]: the Philox4x32-10 block function (Random123 known answers).
//! - [`StreamId`] (the stream-id registry, [`StreamKind`]) and [`stream_key`]: the key
//!   for (scenario seed, entity id, stream id). [`PhiloxStream`] adds the
//!   (sample index, sub-index) counter.
//! - [`ln`]: a deterministic f32 natural logarithm.
//! - [`noise`] and [`NoiseStream`]: unit-power complex Gaussian noise by Box-Muller.
//!
//! Prompt 5 added the control-plane definitions every render target shares:
//!
//! - [`amplitude`]: 50 Ω RMS normalization, the per-target accumulator scale
//!   ([`TargetScale`]), the headroom proof ([`Headroom`]) and the lossless cull rule.
//! - [`response`]: pre-sampling tap responses H_rx / B_out ([`TapResponse`]) and their
//!   content identity ([`TapResponseId`]).
//!
//! Prompt 15 added [`oscillator`]: perturbed sampling oscillators shared by a
//! receiver's channels ([`Oscillator`], [`OscillatorClockMap`], [`SamplingClock`]) with
//! frequency error, drift, random-walk FM and an optional GPSDO, and the timestamp
//! models ([`ReportedClock`]).
//!
//! Prompt 11 added [`commit`]: the shared exclusive commit boundary
//! ([`CommitBoundary`], contracts §4).
//!
//! See `docs/contracts.md` §1, §2, §3, §5 and §10 for the contracts these types implement.
//!
//! Dependencies: no iqsim crates.

#![forbid(unsafe_code)]

pub mod amplitude;
mod block;
pub mod chips;
mod clock;
pub mod commit;
mod error;
mod fixed;
mod log;
mod noise;
mod offset;
pub mod oscillator;
mod philox;
mod poly;
mod rate;
pub mod response;
mod time;
mod timebase;
mod trig;
pub mod wide;

/// Numeric contract version (`docs/contracts.md`). It is 0 while §10 is still being
/// settled; it is written into every run manifest, and replay requires it to match.
pub const NUMERIC_CONTRACT_VERSION: u32 = 0;

pub use amplitude::{AmplitudeError, Headroom, TargetScale};
pub use block::{Block, BlockSpec, Blocks};
pub use clock::{
    AcqInstant, ClockMap, ClockMapId, IdealClockMap, IdealTimestampClock, ReportedTime,
    TimestampClock,
};
pub use commit::{CommitBoundary, Reservation};
pub use error::{NumericError, TimeError};
pub use fixed::{
    DELAY_FRAC_BITS, Delay, POLY_EXTRA_BITS, Phase, f32_to_i64_ties_even, f64_to_i64_ties_even,
    require_finite_f32, require_finite_f64,
};
pub use log::ln;
pub use noise::{NOISE_SUB_INDEX, NoiseStream, noise};
pub use offset::OffsetFrequency;
pub use oscillator::{
    GpsdoParams, Oscillator, OscillatorClockMap, OscillatorError, OscillatorParams, ReportedClock,
    SamplingClock, carrier_phase,
};
pub use philox::{
    KEY_DOMAIN, PhiloxStream, StreamId, StreamKind, mix64, philox4x32_10, stream_key,
};
pub use poly::{
    BlockPoly, DELAY_RANGE_MARGIN_LSB, DelayPoly, MAX_BLOCK_LEN, PhasePoly, PolyCursor, PolyOutput,
    binomials,
};
pub use rate::{MAX_RATE_DEN, MAX_RATE_HZ, MAX_RATE_NUM, SampleRate};
pub use response::{ResponseError, ResponseSpec, TapKind, TapResponse, TapResponseId};
pub use time::{
    PS_PER_MICROSECOND, PS_PER_MILLISECOND, PS_PER_NANOSECOND, PS_PER_SECOND, TruthDuration,
    TruthTime,
};
pub use timebase::{ChannelTimebase, ExactTime, SampleIndex};
pub use trig::{SIN_TABLE, SIN_TABLE_BITS, sincos};
