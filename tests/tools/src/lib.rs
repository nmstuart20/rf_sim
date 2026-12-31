//! Independent Mode A/C receiver for validating recorded IQ.
//!
//! This crate and its tests must never depend on any simulator crate or
//! reuse its encoders, decoders, or truth data. The Gillham tests use only
//! the published AirSport table as an external reference.
//!
//! The Philox-only rule for random draws (AGENTS.md) governs the simulator. This
//! crate's test fixtures use their own small generators (an xorshift and an LCG)
//! precisely so that they share nothing with it; they are seeded constants, so the
//! tests are deterministic.
#![forbid(unsafe_code)]

pub mod bistatic;
pub mod geodesy;
pub mod gillham;
pub mod gnss;
pub mod knowledge;
pub mod modeac;
pub mod pulses;
pub mod sigmf;
pub mod vita49;
