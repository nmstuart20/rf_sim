//! One LNAV clock and ephemeris data set, and the user algorithms on it.
//!
//! Sections and tables are those of IS-GPS-200N.

use super::WEEK_S;
use crate::Vec3;

/// π as the user algorithm defines it (Table 20-IV sheet 1).
#[allow(clippy::approx_constant)] // The ICD fixes this value.
pub const GPS_PI: f64 = 3.141_592_653_589_8;
/// WGS 84 value of the Earth's gravitational constant for the GPS user, m³/s²
/// (Table 20-IV sheet 1).
pub const GPS_MU: f64 = 3.986_005e14;
/// WGS 84 value of the Earth's rotation rate for the GPS user, rad/s (Table 20-IV
/// sheet 1).
///
/// The simulator's frames turn at [`crate::EARTH_ROTATION_RATE_RAD_S`] = 7.292115e-5
/// (contracts §12). The two never mix: this constant only turns the orbital plane into
/// the Earth-fixed position at the emission instant, and the frames' rate carries that
/// position through the light time. Had the frames used the GPS value, an Earth-fixed
/// position would move by at most 1.47e-12 rad/s × 0.09 s × 27 000 km ≈ 3.5 µm.
pub const GPS_OMEGA_E: f64 = 7.292_115_146_7e-5;
/// Relativistic clock constant F, s/√m (20.3.3.3.3.1).
pub const GPS_F: f64 = -4.442_807_633e-10;

const fn pow2(e: i32) -> f64 {
    // 2^e for the exponents of the message tables, all normal numbers.
    f64::from_bits(((1023 + e) as u64) << 52)
}

/// A clock and ephemeris data set as message integers (Tables 20-I and 20-III):
/// two's-complement values where the table says so, each times its LSB. Angles are in
/// semicircles.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Ephemeris {
    /// Satellite PRN number, 1 to 32.
    pub prn: u8,
    /// Continuous GPS week (since 1980) that [`Self::toe`] belongs to.
    pub toe_week: i64,
    /// Continuous GPS week that [`Self::toc`] belongs to.
    pub toc_week: i64,
    /// Codes on L2 (2 bits).
    pub codes_on_l2: i64,
    /// User range accuracy index (4 bits, 20.3.3.3.1.3).
    pub ura_index: i64,
    /// Satellite health (6 bits, 20.3.3.3.1.4).
    pub health: i64,
    /// Issue of data, clock (10 bits).
    pub iodc: i64,
    /// L2 P data flag (1 bit).
    pub l2p_flag: i64,
    /// Group delay T_GD, 2⁻³¹ s.
    pub tgd: i64,
    /// Clock reference time, 2⁴ s of the week.
    pub toc: i64,
    /// Clock drift rate, 2⁻⁵⁵ s/s².
    pub af2: i64,
    /// Clock drift, 2⁻⁴³ s/s.
    pub af1: i64,
    /// Clock bias, 2⁻³¹ s.
    pub af0: i64,
    /// Issue of data, ephemeris (8 bits).
    pub iode: i64,
    /// Radius sine correction, 2⁻⁵ m.
    pub crs: i64,
    /// Mean motion difference, 2⁻⁴³ semicircles/s.
    pub delta_n: i64,
    /// Mean anomaly at the reference time, 2⁻³¹ semicircles.
    pub m0: i64,
    /// Latitude argument cosine correction, 2⁻²⁹ rad.
    pub cuc: i64,
    /// Eccentricity, 2⁻³³.
    pub e: i64,
    /// Latitude argument sine correction, 2⁻²⁹ rad.
    pub cus: i64,
    /// Square root of the semi-major axis, 2⁻¹⁹ √m.
    pub sqrt_a: i64,
    /// Ephemeris reference time, 2⁴ s of the week.
    pub toe: i64,
    /// Fit interval flag (0: 4 hours, 1: longer).
    pub fit_flag: i64,
    /// Inclination cosine correction, 2⁻²⁹ rad.
    pub cic: i64,
    /// Longitude of the ascending node at the weekly epoch, 2⁻³¹ semicircles.
    pub omega0: i64,
    /// Inclination sine correction, 2⁻²⁹ rad.
    pub cis: i64,
    /// Inclination at the reference time, 2⁻³¹ semicircles.
    pub i0: i64,
    /// Radius cosine correction, 2⁻⁵ m.
    pub crc: i64,
    /// Argument of perigee, 2⁻³¹ semicircles.
    pub omega: i64,
    /// Rate of right ascension, 2⁻⁴³ semicircles/s.
    pub omega_dot: i64,
    /// Rate of inclination, 2⁻⁴³ semicircles/s.
    pub idot: i64,
    /// Curve fit interval, seconds. Not in the message, which carries
    /// [`Self::fit_flag`] and leaves the length to the IODC (Table 20-XII).
    pub fit_s: i64,
}

/// A satellite clock's offset from GPS time at one instant.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct SatelliteClock {
    /// Satellite time minus GPS time, seconds.
    pub offset_s: f64,
    /// Its rate, s/s.
    pub rate: f64,
}

/// Earth-fixed satellite motion at one instant.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motion {
    /// Antenna phase centre, m.
    pub position: Vec3,
    /// Velocity, m/s.
    pub velocity: Vec3,
    /// Second derivative of the Earth-fixed position, m/s².
    pub acceleration: Vec3,
}

/// Eccentric anomaly with its first two rates.
struct Anomaly {
    e: f64,
    sin: f64,
    cos: f64,
    rate: f64,
    /// 1 − e·cos E.
    q: f64,
}

impl Ephemeris {
    /// Ephemeris reference time, GPS seconds since 1980.
    pub fn toe_gps_s(&self) -> i64 {
        self.toe_week * WEEK_S + self.toe * 16
    }

    /// Clock reference time, GPS seconds since 1980.
    pub fn toc_gps_s(&self) -> i64 {
        self.toc_week * WEEK_S + self.toc * 16
    }

    /// Eccentricity.
    pub fn eccentricity(&self) -> f64 {
        self.e as f64 * pow2(-33)
    }

    /// Group delay T_GD, seconds (20.3.3.3.3.2).
    pub fn tgd_s(&self) -> f64 {
        self.tgd as f64 * pow2(-31)
    }

    fn root_a(&self) -> f64 {
        self.sqrt_a as f64 * pow2(-19)
    }

    /// Kepler's equation at `tk` seconds from the reference time, by Newton's method
    /// from the mean anomaly. With e ≤ 0.03 four steps reach the rounding floor.
    fn anomaly(&self, tk: f64) -> Anomaly {
        let ecc = self.eccentricity();
        let a = self.root_a() * self.root_a();
        let n0 = (GPS_MU / (a * a * a)).sqrt();
        let n = n0 + self.delta_n as f64 * pow2(-43) * GPS_PI;
        let m = self.m0 as f64 * pow2(-31) * GPS_PI + n * tk;
        let mut e = m;
        for _ in 0..8 {
            let (s, c) = libm::sincos(e);
            let step = (m - (e - ecc * s)) / (1.0 - ecc * c);
            e += step;
            if step.abs() < 1e-15 {
                break;
            }
        }
        let (sin, cos) = libm::sincos(e);
        let q = 1.0 - ecc * cos;
        Anomaly {
            e,
            sin,
            cos,
            rate: n / q,
            q,
        }
    }

    /// The eccentric anomaly at `tk` seconds from the reference time, radians.
    pub fn eccentric_anomaly(&self, tk: f64) -> f64 {
        self.anomaly(tk).e
    }

    /// Satellite clock Δt_SV with its relativistic term, without T_GD (20.3.3.3.3.1),
    /// at `dt_toc` and `tk` seconds from the clock and ephemeris reference times.
    pub fn clock(&self, dt_toc: f64, tk: f64) -> SatelliteClock {
        let (a0, a1, a2) = (
            self.af0 as f64 * pow2(-31),
            self.af1 as f64 * pow2(-43),
            self.af2 as f64 * pow2(-55),
        );
        let k = self.anomaly(tk);
        let f = GPS_F * self.eccentricity() * self.root_a();
        SatelliteClock {
            offset_s: a0 + dt_toc * (a1 + dt_toc * a2) + f * k.sin,
            rate: a1 + 2.0 * a2 * dt_toc + f * k.cos * k.rate,
        }
    }

    /// Position (Table 20-IV sheets 1 and 2), velocity (its derivative, as sheet 3)
    /// and acceleration at `tk` seconds from the reference time.
    ///
    /// The acceleration is the exact second derivative of the position equations.
    /// Sheet 4 instead gives the gravitational acceleration of a two-body orbit with
    /// J2, which is not the derivative of sheet 3 (they differ by less than 2e-5 m/s²)
    /// and would break the trajectory contract (§13).
    pub fn motion(&self, tk: f64) -> Motion {
        let ecc = self.eccentricity();
        let a = self.root_a() * self.root_a();
        let k = self.anomaly(tk);
        let e1 = k.rate;
        let e2 = -e1 * e1 * ecc * k.sin / k.q;
        let root = (1.0 - ecc * ecc).sqrt();
        // True anomaly and its rates.
        let nu = libm::atan2(root * k.sin, k.cos - ecc);
        let nu1 = e1 * root / k.q;
        let nu2 = -2.0 * nu1 * ecc * k.sin * e1 / k.q;
        let phi = nu + self.omega as f64 * pow2(-31) * GPS_PI;
        let (s2, c2) = libm::sincos(2.0 * phi);
        // Second-harmonic corrections: value, first and second derivative.
        let harmonic = |cs: f64, cc: f64| {
            let (v, d) = (cs * s2 + cc * c2, 2.0 * (cs * c2 - cc * s2));
            (v, d * nu1, d * nu2 - 4.0 * v * nu1 * nu1)
        };
        let radians = |raw: i64| raw as f64 * pow2(-29);
        let (du, du1, du2) = harmonic(radians(self.cus), radians(self.cuc));
        let (dr, dr1, dr2) = harmonic(self.crs as f64 * pow2(-5), self.crc as f64 * pow2(-5));
        let (di, di1, di2) = harmonic(radians(self.cis), radians(self.cic));
        let (u, u1, u2) = (phi + du, nu1 + du1, nu2 + du2);
        let r = a * k.q + dr;
        let r1 = a * ecc * k.sin * e1 + dr1;
        let r2 = a * ecc * (k.cos * e1 * e1 + k.sin * e2) + dr2;
        let idot = self.idot as f64 * pow2(-43) * GPS_PI;
        let inc = self.i0 as f64 * pow2(-31) * GPS_PI + di + idot * tk;
        let i1 = idot + di1;
        // In the orbital plane.
        let (su, cu) = libm::sincos(u);
        let (x, y) = (r * cu, r * su);
        let (x1, y1) = (r1 * cu - y * u1, r1 * su + x * u1);
        let radial = r2 - r * u1 * u1;
        let along = 2.0 * r1 * u1 + r * u2;
        let (x2, y2) = (radial * cu - along * su, radial * su + along * cu);
        // Tilted by the inclination: w = y·cos i, z = y·sin i.
        let (si, ci) = libm::sincos(inc);
        let (w, z) = (y * ci, y * si);
        let (w1, z1) = (y1 * ci - z * i1, y1 * si + w * i1);
        let w2 = y2 * ci - 2.0 * y1 * si * i1 - w * i1 * i1 - z * di2;
        let z2 = y2 * si + 2.0 * y1 * ci * i1 - z * i1 * i1 + w * di2;
        // Turned to the node's Earth-fixed longitude.
        let node1 = self.omega_dot as f64 * pow2(-43) * GPS_PI - GPS_OMEGA_E;
        let node = self.omega0 as f64 * pow2(-31) * GPS_PI + node1 * tk
            - GPS_OMEGA_E * (self.toe * 16) as f64;
        let (so, co) = libm::sincos(node);
        let turn = |x: f64, w: f64| (x * co - w * so, x * so + w * co);
        let ((px, py), (ax, ay), (bx, by)) = (turn(x, w), turn(x1, w1), turn(x2, w2));
        Motion {
            position: Vec3::new(px, py, z),
            velocity: Vec3::new(ax - node1 * py, ay + node1 * px, z1),
            acceleration: Vec3::new(
                bx - 2.0 * node1 * ay - node1 * node1 * px,
                by + 2.0 * node1 * ax - node1 * node1 * py,
                z2,
            ),
        }
    }
}

/// How one message field is quantised: value = raw × 2^`exp` (× π for `angle`), in
/// `bits` bits, two's complement if `signed`.
#[derive(Clone, Copy)]
pub(super) struct Scale {
    pub exp: i32,
    pub bits: u32,
    pub signed: bool,
    pub angle: bool,
}

impl Scale {
    pub(super) const fn new(exp: i32, bits: u32, signed: bool) -> Self {
        Self {
            exp,
            bits,
            signed,
            angle: false,
        }
    }

    pub(super) const fn angle(exp: i32, bits: u32) -> Self {
        Self {
            exp,
            bits,
            signed: true,
            angle: true,
        }
    }

    /// The nearest message integer to `value`, or why there is none.
    pub(super) fn raw(self, value: f64) -> Result<i64, String> {
        let units = if self.angle { value / GPS_PI } else { value };
        let raw = libm::round(units / pow2(self.exp));
        let (lo, hi) = if self.signed {
            let half = (1_i64 << (self.bits - 1)) as f64;
            (-half, half - 1.0)
        } else {
            (0.0, ((1_i64 << self.bits) - 1) as f64)
        };
        if !(lo..=hi).contains(&raw) {
            return Err(format!(
                "{value:e} does not fit its {}-bit message field",
                self.bits
            ));
        }
        Ok(raw as i64)
    }
}
