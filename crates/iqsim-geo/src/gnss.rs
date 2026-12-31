//! GPS broadcast ephemerides (prompt 30, contracts §33).
//!
//! - [`rinex`] reads GPS LNAV records from RINEX 2.10/2.11 and 3.02 to 3.05 files.
//! - [`ephemeris`] holds one record as the integers the LNAV message carries, and
//!   evaluates the user algorithms of IS-GPS-200N on them: satellite position, velocity
//!   and acceleration (20.3.3.4.3, Table 20-IV) and clock (20.3.3.3.3).
//! - [`BroadcastOrbit`] is the trajectory of one satellite over its ephemeris sets.
//!
//! Every result uses the *dequantised* message values, never the file's decimals, so a
//! receiver that decodes the message computes the simulated orbit and clock exactly.

pub mod ephemeris;
mod orbit;
pub mod rinex;

pub use ephemeris::{Ephemeris, SatelliteClock};
pub use orbit::{BroadcastOrbit, EphemerisSet};
pub use rinex::{NavFile, Rinex};

/// Seconds in a GPS week.
pub const WEEK_S: i64 = 604_800;

/// LNAV frame length, seconds (IS-GPS-200N 20.3.2: 1500 bits at 50 bit/s). An
/// ephemeris set can change only at a frame boundary.
pub const FRAME_S: i64 = 30;

/// GPS time zero, 1980-01-06 00:00:00, in seconds since 1970-01-01.
pub const GPS_EPOCH_UNIX_S: i64 = 315_964_800;
