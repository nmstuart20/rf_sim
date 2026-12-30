//! Ionospheric thin-shell delay (contracts §32.3).
//!
//! The first-order group delay is `I = 40.3·TEC/(c·f²)`. The carrier phase advances by
//! the same amount. A ray has an ionospheric delay only when exactly one of its ends is
//! above the shell, so links below it, above it, or grazing it from space have none.
//!
//! Both models have places where their formula or its slope jumps. Each evaluation
//! reports a branch number that changes there. Passing a branch back in evaluates that
//! branch's formula, which keeps the numerical rates one-sided.

use crate::atmosphere::ionex::{Ionex, IonexCell};
use crate::geodetic::SPEED_OF_LIGHT_M_S;
use crate::{GeoError, Vec3};

/// GPS L1, the carrier of the Klobuchar model, Hz.
pub const GPS_L1_HZ: f64 = 1_575.42e6;
/// Shell height of the Klobuchar model above the ellipsoid, m (IS-GPS-200).
pub const KLOBUCHAR_SHELL_M: f64 = 350_000.0;
/// `40.3·10¹⁶`: metres of delay times Hz² per TECU.
pub const DELAY_M_HZ2_PER_TECU: f64 = 40.3e16;
/// Lowest carrier supported with an ionosphere, µHz (100 MHz).
pub const MIN_CARRIER_UHZ: i64 = 100_000_000_000_000;

/// Broadcast single-frequency coefficients (IS-GPS-200 §20.3.3.5.2.5), in seconds
/// per semicircle to the n-th power.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Klobuchar {
    /// Amplitude polynomial α₀…α₃.
    pub alpha: [f64; 4],
    /// Period polynomial β₀…β₃.
    pub beta: [f64; 4],
}

impl Klobuchar {
    /// L1 slant delay in seconds and its branch. Geodetic latitude, longitude and the
    /// ray's azimuth and elevation are in radians at the lower end. Elevations below
    /// zero use zero. `gps_tod_s` is GPS time of day and may lie outside one day.
    pub fn l1_delay_s(
        &self,
        (lat, lon): (f64, f64),
        (azimuth, elevation): (f64, f64),
        gps_tod_s: f64,
        branch: Option<u32>,
    ) -> (f64, u32) {
        let pi = core::f64::consts::PI;
        let e = elevation.max(0.0) / pi;
        let psi = 0.0137 / (e + 0.11) - 0.022;
        let phi = lat / pi + psi * libm::cos(azimuth);
        let clamp = match branch {
            Some(b) => b & 3,
            None if phi > 0.416 => 1,
            None if phi < -0.416 => 2,
            None => 0,
        };
        let phi = match clamp {
            1 => 0.416,
            2 => -0.416,
            _ => phi,
        };
        let lambda = lon / pi + psi * libm::sin(azimuth) / libm::cos(phi * pi);
        let phi_m = phi + 0.064 * libm::cos((lambda - 1.617) * pi);
        let local = 43_200.0 * lambda + gps_tod_s;
        // Days are offset so that the count stays positive over the truth-time range.
        let day = match branch {
            Some(b) => b >> 8,
            None => (libm::floor(local / 86_400.0) + 1_024.0).max(0.0) as u32,
        };
        let local = local - (f64::from(day) - 1_024.0) * 86_400.0;
        let polynomial = |c: &[f64; 4]| c[0] + phi_m * (c[1] + phi_m * (c[2] + phi_m * c[3]));
        let (amplitude, period) = (polynomial(&self.alpha), polynomial(&self.beta));
        let flat = branch.map_or(amplitude < 0.0, |b| b & 4 != 0);
        let short = branch.map_or(period < 72_000.0, |b| b & 8 != 0);
        let amplitude = if flat { 0.0 } else { amplitude };
        let period = if short { 72_000.0 } else { period };
        let x = 2.0 * pi * (local - 50_400.0) / period;
        let daytime = branch.map_or(x.abs() < 1.57, |b| b & 16 != 0);
        let slant = 0.53 - e;
        let f = 1.0 + 16.0 * (slant * slant * slant);
        let mut vertical = 5e-9;
        if daytime {
            let x2 = x * x;
            vertical += amplitude * (1.0 - x2 / 2.0 + x2 * x2 / 24.0);
        }
        let bits = clamp
            | u32::from(flat) << 2
            | u32::from(short) << 3
            | u32::from(daytime) << 4
            | day << 8;
        (f * vertical, bits)
    }
}

/// Source of the total electron content.
#[derive(Clone, Debug, PartialEq)]
pub enum Ionosphere {
    /// The broadcast model, on a shell 350 km above the ellipsoid.
    Klobuchar(Klobuchar),
    /// Vertical TEC maps on a geocentric sphere.
    Ionex {
        /// The maps.
        maps: std::sync::Arc<Ionex>,
        /// Shell height above the maps' base radius, m.
        shell_height_m: f64,
    },
}

impl Ionosphere {
    /// An upper bound on the group delay of one crossing of the shell, seconds.
    pub fn max_delay_s(&self, carrier_hz: f64) -> f64 {
        match self {
            Self::Klobuchar(k) => {
                // |φ_m| ≤ 0.416 + 0.064, the cosine series is at most 1, and the
                // obliquity is largest at zero elevation.
                let polynomial = k.alpha.iter().rev().fold(0.0, |s, a| s * 0.48 + a.abs());
                let scale = GPS_L1_HZ / carrier_hz;
                (5e-9 + polynomial) * (1.0 + 16.0 * 0.148_877) * (scale * scale)
            }
            Self::Ionex { maps, .. } => {
                DELAY_M_HZ2_PER_TECU * maps.max_vertical_tec()
                    / (MIN_PIERCE_COSINE * SPEED_OF_LIGHT_M_S * (carrier_hz * carrier_hz))
            }
        }
    }

    /// Whether a point (Earth-fixed position and its ellipsoid height) is above the
    /// shell.
    pub(super) fn above(&self, p: Vec3, h_m: f64) -> bool {
        match self {
            Self::Klobuchar(_) => h_m > KLOBUCHAR_SHELL_M,
            Self::Ionex {
                maps,
                shell_height_m,
            } => p.norm() > maps.base_radius_m() + shell_height_m,
        }
    }
}

/// Smallest cosine of the zenith angle at the pierce point. Rays from the ground stay
/// above 0.3. Only an end within about 34 km below the shell can graze it, where a thin
/// shell has no meaning and would give an unbounded delay.
const MIN_PIERCE_COSINE: f64 = 0.1;

/// Slant TEC (TECU) of the ray from `low` (inside the shell) to `high` through the maps.
/// Time is `unix_s` whole UTC seconds plus `fraction_s`. The branch holds the map cell
/// and, in bit 32, whether the pierce angle is at its limit.
pub(super) fn slant_tec(
    maps: &Ionex,
    shell_height_m: f64,
    low: Vec3,
    high: Vec3,
    unix_s: i64,
    fraction_s: f64,
    branch: Option<u64>,
) -> Result<(f64, u64), GeoError> {
    let radius = maps.base_radius_m() + shell_height_m;
    let dir = (high - low).normalized();
    let m = low.dot(dir);
    let r = low.norm();
    let s = libm::sqrt((m * m + (radius * radius - r * r)).max(0.0)) - m;
    let q = low + dir * s;
    let lat = libm::atan2(q.z, libm::hypot(q.x, q.y));
    let lon = libm::atan2(q.y, q.x);
    let cosine = q.dot(dir).abs() / q.norm();
    let grazing = branch.map_or(cosine < MIN_PIERCE_COSINE, |b| b >> 32 & 1 != 0);
    let cosine = if grazing { MIN_PIERCE_COSINE } else { cosine };
    let cell = branch.map(|b| IonexCell(b as u32));
    let (vertical, cell) = maps.vertical_tec(lat, lon, unix_s, fraction_s, cell)?;
    Ok((
        vertical / cosine,
        u64::from(grazing) << 32 | u64::from(cell.0),
    ))
}
