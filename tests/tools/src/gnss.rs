//! Independent GPS L1 C/A receiver module (IS-GPS-200N).
//!
//! Provides C/A Gold-code generation, FFT-based parallel code-phase acquisition
//! with calibrated false-alarm thresholding and Doppler/code refinement,
//! streaming DLL/Costas-PLL tracking with bit sync and C/N0 estimation,
//! LNAV subframe decoding with (32,26) Hamming parity, raw integer ephemeris
//! and iono/UTC extraction, broadcast SV orbit/clock evaluation, and
//! least-squares ECEF positioning with Sagnac Earth-rotation correction.

mod acq;
mod ca;
pub mod dump;
mod fft;
mod lnav;
pub mod model;
mod nav;
pub mod pvt;
pub mod rinex;
pub mod score;
mod score_metrics;
pub mod score_tracking;
pub mod time;
mod track;
pub mod truth;

#[cfg(test)]
mod score_tests;
#[cfg(test)]
mod tests;

pub use acq::{AcqOptions, Acquisition, acquire};
pub use ca::{CA_CODE_LEN, ca_code};
pub use lnav::{
    Ephemeris, IonoUtc, Subframe, TLM_PREAMBLE, compute_parity, decode, decode_bits, decode_word,
};
pub use nav::{PositionSolution, rotate_ecef_sagnac, solve_position};
pub use pvt::{PVT_RECORD_LEN, PvtRecord, pair_clock_drifts, parse_pvt_bytes};
pub use rinex::{
    Klobuchar, NavRecord, ObsEpoch, RinexNav, RinexObs, SatObs, parse_fortran_f64, parse_rinex_nav,
    parse_rinex_obs,
};
pub use score::{
    ReceiverCorrections, ScoreConfig, ScoreJob, TrackingParams, run_score_job, score_gnss,
};
pub use score_tracking::run_job;
pub use track::{Track, TrackEpoch, TrackOptions, track};
pub use truth::{
    AtmoKnot, LinkSample, ReceiverKnot, ReceiverTrack, SatTruth, TruthData, parse_truth_json,
};

/// Nominal GPS L1 carrier frequency in Hz (IS-GPS-200N §3.3.1.1).
pub const L1_HZ: f64 = 1_575_420_000.0;

/// Nominal GPS L1 C/A code chipping rate in chips/s (IS-GPS-200N §3.3.2.3).
pub const CA_CHIP_RATE_HZ: f64 = 1_023_000.0;

/// Speed of light in vacuum in m/s (IS-GPS-200N §20.3.3.3.3.1).
pub const SPEED_OF_LIGHT_MPS: f64 = 299_792_458.0;

/// WGS 84 Earth gravitational constant `mu` in m^3/s^2 (IS-GPS-200N Table 20-IV).
pub const WGS84_MU: f64 = 3.986_005e14;

/// WGS 84 Earth rotation rate `Omega_e_dot` in rad/s (IS-GPS-200N Table 20-IV).
pub const WGS84_OMEGA_E: f64 = 7.292_115_146_7e-5;

/// Value of `pi` mandated by IS-GPS-200N §20.3.3.4.3.2 for broadcast ephemeris evaluation.
#[allow(clippy::approx_constant)]
pub const GPS_PI: f64 = 3.141_592_653_589_8;

/// Relativistic clock correction constant `F = -2 sqrt(mu) / c^2` in s / m^(1/2)
/// (IS-GPS-200N §20.3.3.3.3.1).
pub const RELATIVITY_F: f64 = -4.442_807_633e-10;

/// Complex baseband sample with in-phase (`i`) and quadrature (`q`) components.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Iq {
    /// In-phase component.
    pub i: f64,
    /// Quadrature component.
    pub q: f64,
}

impl Iq {
    /// Construct a new complex baseband sample `(i, q)`.
    pub const fn new(i: f64, q: f64) -> Self {
        Self { i, q }
    }

    /// Squared magnitude `i^2 + q^2`.
    pub fn norm_sq(self) -> f64 {
        self.i * self.i + self.q * self.q
    }

    /// Magnitude `sqrt(i^2 + q^2)`.
    pub fn norm(self) -> f64 {
        self.norm_sq().sqrt()
    }
}

impl From<(f64, f64)> for Iq {
    fn from((i, q): (f64, f64)) -> Self {
        Self { i, q }
    }
}

impl From<Iq> for (f64, f64) {
    fn from(v: Iq) -> Self {
        (v.i, v.q)
    }
}

impl From<[f64; 2]> for Iq {
    fn from([i, q]: [f64; 2]) -> Self {
        Self { i, q }
    }
}

impl From<Iq> for [f64; 2] {
    fn from(v: Iq) -> Self {
        [v.i, v.q]
    }
}
