//! Open-loop SDR integration and device calibration (plan, "Hardware in the loop";
//! contracts §27).
//!
//! - [`device::TxDevice`] is the narrow radio surface the simulator needs. The
//!   `uhd` module implements it over libuhd's C API (`uhd-sys`, feature `uhd`);
//!   [`fake::FakeDevice`] implements it in memory for tests and for machines without
//!   radios.
//! - [`session::TxSession`] drives one or more radios from the antenna-port tap: it
//!   verifies the negotiated master clock, sample rate, frequency, analog bandwidth,
//!   reference lock and calibrated level before the first sample, starts every radio
//!   with a timed command, sends each block (blocking on the radios' backpressure,
//!   which paces the run) and turns any underflow, sequence or late-start report into
//!   an error.
//! - [`calibrate`] steps frequency and gain, transmitting a CW tone, and records the
//!   levels an analyzer or power meter reads (`sim calibrate`).
//!
//! Virtual-receiver effects never reach this crate: it receives only antenna-port
//! samples (B_out, the ideal output timebase, the port's own full scale).
//!
//! Unsafe code is allowed only in the `uhd` FFI module.
//!
//! Dependencies: iqsim-core, iqsim-contracts, iqsim-io; `uhd-sys` with the `uhd`
//! feature.

#![deny(unsafe_code)]

pub mod calibrate;
pub mod device;
pub mod fake;
pub mod session;
#[cfg(feature = "uhd")]
pub mod uhd;

use std::fmt;

/// Whether this build can drive real radios (the `uhd` feature).
pub const UHD_SUPPORT: bool = cfg!(feature = "uhd");

/// How a hardware failure is classified (contracts §7 failure classes).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HilErrorKind {
    /// Opening or configuring a radio failed, or it negotiated something the
    /// scenario does not allow (rate or frequency coercion, level, reference lock).
    Setup,
    /// The radio ran out of samples (UHD underflow): the producer was late.
    Underflow,
    /// Sending failed: a stalled or failed send, a sequence error (lost packets) or a
    /// late timed start.
    Transport,
}

/// A hardware error, naming the radio.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HilError {
    /// Scenario name of the radio (or the device arguments when it has none).
    pub device: String,
    /// Classification.
    pub kind: HilErrorKind,
    /// What happened and, where known, what to change.
    pub message: String,
}

impl HilError {
    /// A setup error.
    pub fn setup(device: &str, message: impl Into<String>) -> Self {
        Self {
            device: device.to_owned(),
            kind: HilErrorKind::Setup,
            message: message.into(),
        }
    }

    /// A transport error.
    pub fn transport(device: &str, message: impl Into<String>) -> Self {
        Self {
            device: device.to_owned(),
            kind: HilErrorKind::Transport,
            message: message.into(),
        }
    }

    /// An underflow.
    pub fn underflow(device: &str, message: impl Into<String>) -> Self {
        Self {
            device: device.to_owned(),
            kind: HilErrorKind::Underflow,
            message: message.into(),
        }
    }
}

impl fmt::Display for HilError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "radio \"{}\": {}", self.device, self.message)
    }
}

impl std::error::Error for HilError {}
