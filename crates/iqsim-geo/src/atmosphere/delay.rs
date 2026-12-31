//! The excess delay of one straight ray (contracts §32).
//!
//! The envelope is late by the troposphere plus the ionosphere, and the carrier phase
//! by the troposphere minus the ionosphere ([`Excess::group_s`], [`Excess::phase_s`]).

use iqsim_core::AcqInstant;

use super::ionosphere::{DELAY_M_HZ2_PER_TECU, GPS_L1_HZ, Ionosphere, slant_tec};
use super::troposphere::{RayEnd, Troposphere};
use crate::geodetic::{Ecef, Geodetic, SPEED_OF_LIGHT_M_S};
use crate::{GeoError, Geoid, Vec3};

/// Half step of the numerical rates, seconds.
const RATE_STEP_S: f64 = 1e-3;

/// GPS − UTC since 2017-01-01, seconds.
pub const GPS_UTC_OFFSET_S: i64 = 18;

/// Excess delays of a path, summed over its straight rays.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Excess {
    /// Tropospheric delay T, seconds.
    pub troposphere_s: f64,
    /// dT/dt.
    pub troposphere_rate: f64,
    /// Ionospheric group delay I at the carrier, seconds.
    pub ionosphere_s: f64,
    /// dI/dt.
    pub ionosphere_rate: f64,
    /// Slant total electron content, TECU.
    pub slant_tec: f64,
    /// Changes where a model's formula or slope may jump.
    pub branch: [u64; 2],
}

impl Excess {
    /// Delay of the envelope beyond the geometric light time, seconds.
    pub fn group_s(&self) -> f64 {
        self.troposphere_s + self.ionosphere_s
    }

    /// Delay of the carrier phase beyond the geometric light time, seconds.
    pub fn phase_s(&self) -> f64 {
        self.troposphere_s - self.ionosphere_s
    }

    /// Rate of [`Self::phase_s`].
    pub fn phase_rate(&self) -> f64 {
        self.troposphere_rate - self.ionosphere_rate
    }

    /// The sum over the two legs of a reflected path.
    pub fn plus_leg(&self, second: &Self) -> Self {
        Self {
            troposphere_s: self.troposphere_s + second.troposphere_s,
            troposphere_rate: self.troposphere_rate + second.troposphere_rate,
            ionosphere_s: self.ionosphere_s + second.ionosphere_s,
            ionosphere_rate: self.ionosphere_rate + second.ionosphere_rate,
            slant_tec: self.slant_tec + second.slant_tec,
            branch: [self.branch[0], second.branch[0]],
        }
    }
}

/// The physical atmosphere that delays a run's paths.
#[derive(Clone, Debug, PartialEq)]
pub struct AtmosphereModel {
    /// Tropospheric model, if enabled.
    pub troposphere: Option<Troposphere>,
    /// Ionospheric model, if enabled.
    pub ionosphere: Option<Ionosphere>,
    /// Geoid behind heights above sea level.
    pub geoid: Geoid,
    /// UTC instant of truth time zero, POSIX seconds.
    pub epoch_unix_s: i64,
    /// Nanoseconds of that instant.
    pub epoch_nanos: u32,
    /// GPS − UTC, seconds.
    pub gps_utc_s: i64,
}

/// Azimuth and elevation (rad) of `direction` at geodetic (φ, λ).
fn azimuth_elevation(at: Geodetic, direction: Vec3) -> (f64, f64) {
    let (sf, cf) = (libm::sin(at.lat_rad), libm::cos(at.lat_rad));
    let (sl, cl) = (libm::sin(at.lon_rad), libm::cos(at.lon_rad));
    let d = direction.normalized();
    let east = d.y * cl - d.x * sl;
    let radial = d.x * cl + d.y * sl;
    let north = d.z * cf - radial * sf;
    let up = radial * cf + d.z * sf;
    (
        libm::atan2(east, north),
        libm::atan2(up, libm::hypot(east, north)),
    )
}

/// Elevation (rad) of `to` above the horizontal plane at `at`.
pub fn elevation_from(at: Ecef, to: Ecef) -> Result<f64, GeoError> {
    Ok(azimuth_elevation(at.to_geodetic()?, to.vec() - at.vec()).1)
}

/// Elevation (rad) of the ray `a`–`b` at its lower end, by ellipsoid height.
pub fn elevation_rad(a: Ecef, b: Ecef) -> Result<f64, GeoError> {
    let (ga, gb) = (a.to_geodetic()?, b.to_geodetic()?);
    let (at, d) = if ga.h_m <= gb.h_m {
        (ga, b.vec() - a.vec())
    } else {
        (gb, a.vec() - b.vec())
    };
    Ok(azimuth_elevation(at, d).1)
}

fn moved(e: RayEnd, dt: f64) -> RayEnd {
    RayEnd {
        position: Ecef::from_vec(e.position.vec() + e.velocity * dt),
        velocity: e.velocity,
    }
}

impl AtmosphereModel {
    /// Fractional day of year (January 1, 0 h = 1) at `t_s` seconds of truth time,
    /// counted on from the epoch's year.
    fn day_of_year(&self, t_s: f64) -> f64 {
        let days = self.epoch_unix_s.div_euclid(86_400);
        let second = self.epoch_unix_s.rem_euclid(86_400) as f64;
        // Civil year from days (Hinnant), then its January 1.
        let z = days + 719_468;
        let era = z.div_euclid(146_097);
        let doe = z.rem_euclid(146_097);
        let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
        let doy = doe - (365 * yoe + yoe / 4 - yoe / 100); // from March 1
        let year = yoe + era * 400 + i64::from(doy >= 306);
        let y = year - 1;
        let january = 365 * y + y.div_euclid(4) - y.div_euclid(100) + y.div_euclid(400) - 719_162;
        (days - january) as f64 + 1.0 + (second + t_s) / 86_400.0
    }

    /// Whether a path with these two ends can cross the ionosphere's shell: a ray does
    /// between an end above it and one below, or a reflection's bounce.
    pub fn reaches_ionosphere(&self, a: Ecef, b: Ecef) -> Result<bool, GeoError> {
        let Some(model) = &self.ionosphere else {
            return Ok(false);
        };
        let (ga, gb) = self.heights(a, b)?;
        Ok(model.above(a.vec(), ga.h_m) || model.above(b.vec(), gb.h_m))
    }

    /// An upper bound on the ionospheric group delay of a direct or reflected path,
    /// which crosses the shell at most twice, seconds.
    pub fn max_ionosphere_s(&self, carrier_hz: f64) -> f64 {
        self.ionosphere
            .as_ref()
            .map_or(0.0, |i| 2.0 * i.max_delay_s(carrier_hz))
    }

    fn heights(&self, a: Ecef, b: Ecef) -> Result<(Geodetic, Geodetic), GeoError> {
        Ok((a.to_geodetic()?, b.to_geodetic()?))
    }

    /// The excess delay at truth instant `t` of the straight ray `a`→`b`, both ends in
    /// one Earth-fixed frame, for a carrier in Hz.
    pub fn excess(
        &self,
        a: RayEnd,
        b: RayEnd,
        carrier_hz: f64,
        t: AcqInstant,
    ) -> Result<Excess, GeoError> {
        let mut out = Excess::default();
        let t_s = t.to_q64_64() as f64 / 18_446_744_073_709_551_616.0 * 1e-12;
        let (ga, gb) = self.heights(a.position, b.position)?;
        let (low, high, g_low, g_high) = if ga.h_m <= gb.h_m {
            (a, b, ga, gb)
        } else {
            (b, a, gb, ga)
        };
        if let Some(model) = &self.troposphere {
            let (metres, rate) = if model.uses_closed_form(g_low.h_m, g_high.h_m) {
                out.branch[0] |= 1 << 40;
                let slant = |dt: f64| -> Result<f64, GeoError> {
                    let (l, h) = (moved(low, dt), moved(high, dt));
                    let g = if dt == 0.0 {
                        g_low
                    } else {
                        l.position.to_geodetic()?
                    };
                    let (_, el) = azimuth_elevation(g, h.position.vec() - l.position.vec());
                    let h_msl = g.h_m - self.geoid.height_m(g.lat_rad, g.lon_rad)?;
                    Ok(model.closed_form_m(g, h_msl, el, self.day_of_year(t_s + dt)))
                };
                let (minus, plus) = (slant(-RATE_STEP_S)?, slant(RATE_STEP_S)?);
                (slant(0.0)?, (plus - minus) / (2.0 * RATE_STEP_S))
            } else {
                let geoid = |g: Geodetic| self.geoid.height_m(g.lat_rad, g.lon_rad);
                model.integral(a, b, (geoid(ga)?, geoid(gb)?))
            };
            out.troposphere_s = metres / SPEED_OF_LIGHT_M_S;
            out.troposphere_rate = rate / SPEED_OF_LIGHT_M_S;
        }
        if let Some(model) = &self.ionosphere {
            let above = |e: RayEnd, g: Geodetic| model.above(e.position.vec(), g.h_m);
            let crossing = match (above(a, ga), above(b, gb)) {
                (false, true) => Some((a, b, ga, 1_u64 << 41)),
                (true, false) => Some((b, a, gb, 1_u64 << 42)),
                _ => None,
            };
            if let Some((low, high, g_low, side)) = crossing {
                let slant = |dt: f64, branch: Option<u64>| -> Result<(f64, f64, u64), GeoError> {
                    let (l, h) = (moved(low, dt), moved(high, dt));
                    let nanos = f64::from(self.epoch_nanos) * 1e-9;
                    match model {
                        Ionosphere::Klobuchar(k) => {
                            let g = if dt == 0.0 {
                                g_low
                            } else {
                                l.position.to_geodetic()?
                            };
                            let ray = azimuth_elevation(g, h.position.vec() - l.position.vec());
                            let tod = (self.epoch_unix_s + self.gps_utc_s).rem_euclid(86_400);
                            let (l1, bits) = k.l1_delay_s(
                                (g.lat_rad, g.lon_rad),
                                ray,
                                tod as f64 + (nanos + t_s + dt),
                                branch.map(|b| b as u32),
                            );
                            let scale = GPS_L1_HZ / carrier_hz;
                            let tec = l1 * SPEED_OF_LIGHT_M_S * (GPS_L1_HZ * GPS_L1_HZ)
                                / DELAY_M_HZ2_PER_TECU;
                            Ok((l1 * (scale * scale), tec, u64::from(bits)))
                        }
                        Ionosphere::Ionex {
                            maps,
                            shell_height_m,
                        } => {
                            let (tec, bits) = slant_tec(
                                maps,
                                *shell_height_m,
                                l.position.vec(),
                                h.position.vec(),
                                self.epoch_unix_s,
                                nanos + t_s + dt,
                                branch,
                            )?;
                            let delay = DELAY_M_HZ2_PER_TECU * tec
                                / (SPEED_OF_LIGHT_M_S * (carrier_hz * carrier_hz));
                            Ok((delay, tec, bits))
                        }
                    }
                };
                let (delay, tec, bits) = slant(0.0, None)?;
                let minus = slant(-RATE_STEP_S, Some(bits))?.0;
                let plus = slant(RATE_STEP_S, Some(bits))?.0;
                out.ionosphere_s = delay;
                out.ionosphere_rate = (plus - minus) / (2.0 * RATE_STEP_S);
                out.slant_tec = tec;
                out.branch[0] |= side | bits;
            }
        }
        Ok(out)
    }
}
