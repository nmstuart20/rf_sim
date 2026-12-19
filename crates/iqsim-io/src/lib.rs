//! IQ sinks, recordings, and separate privileged exports.
//! Per the plan section "Interfaces" (IQ outputs and Exports), this crate owns
//! strict framed delivery, VITA-49, preview, SigMF, truth, and knowledge exports.
//! Consumer-visible IQ metadata excludes simulation truth and run manifests.
//!
//! [`sigmf`] provides checked recording writes and readback helpers; [`utc`]
//! formats receiver-reported timestamps using integer calendar arithmetic.
//! [`iq_input`] validates SigMF emitter inputs and reads them through a bounded,
//! hash-verified page cache. [`table`] writes column tables as deterministic Parquet
//! files (the truth-log export) and reads them back.
//!
//! Dependencies: iqsim-core, iqsim-contracts; externally `parquet` (writer and reader,
//! no compression codecs, no Arrow) is used only here.

#![forbid(unsafe_code)]

/// Paced delivery and unpaced throughput measurements for the four software sinks.
pub mod bench;
mod error;
pub mod gr_bridge;
pub mod iq_input;
pub mod sigmf;
pub mod table;
pub mod utc;
pub mod vita49;
pub mod zmq_framed;
pub mod zmq_preview;

pub use error::IoError;
