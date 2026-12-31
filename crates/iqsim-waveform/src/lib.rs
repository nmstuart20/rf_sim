//! Waveform generation and immutable signal tables.
//! Per the plan section "Emitters, behaviors and waveforms", this crate owns
//! analytic pulse envelopes, continuous native-rate signals, and IQ-file sources.
//! [`mode_ac`] lays out SSR Mode A/C interrogation and reply pulse trains.
//! Tap-specific filtering and fractional-delay tables support deterministic rendering.
//!
//! Dependencies: iqsim-core, iqsim-units.

#![forbid(unsafe_code)]

pub mod continuous;
pub mod dvb_s2;
pub mod edge;
pub mod gps_l1ca;
pub mod mode_ac;
pub mod mode_s;
pub mod modulation;

pub use continuous::{
    ChipBits, ContinuousError, ContinuousSource, EndPolicy, MemorySource, ResampleKernel,
    ResampleKey, SourceTimeline, WindowSamples,
};
pub use edge::{BuiltEdgeTable, EdgeError, EdgeShape, EdgeTableKey, build_edge_table};
