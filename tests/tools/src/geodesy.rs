//! WGS84 geodesy and the ISA pressure-altitude conversion, written independently of
//! the simulator's `iqsim-geo` (only the published constants are shared).
//!
//! - Geodetic ↔ ECEF on the WGS84 ellipsoid (a = 6 378 137 m, f = 1/298.257 223 563).
//!   The inverse is a fixed-point iteration on latitude (Heiskanen–Moritz), run until
//!   the latitude changes by less than 10⁻¹⁴ rad.
//! - Local east-north-up axes at a geodetic point.
//! - Pressure altitude → geometric height in the ICAO standard atmosphere (ISA, the
//!   US 1976 standard below 32 km): the pressure altitude *is* the geopotential height
//!   H of the standard atmosphere, and geometric height is `z = r₀·H/(r₀ − H)` with
//!   r₀ = 6 356 766 m. The consumer assumes standard pressure (no QNH correction) and
//!   mean sea level on the ellipsoid (no geoid model); both are declared assumptions of
//!   the estimator ([`crate::bistatic`]).

/// WGS84 semi-major axis, m.
pub const A_M: f64 = 6_378_137.0;
/// WGS84 flattening.
pub const F: f64 = 1.0 / 298.257_223_563;
/// Speed of light in vacuum, m/s.
pub const C_M_S: f64 = 299_792_458.0;
/// Feet in metres (international foot).
pub const FT_M: f64 = 0.3048;
/// The effective Earth radius of the US 1976 geopotential, m.
pub const GEOPOTENTIAL_RADIUS_M: f64 = 6_356_766.0;

const E2: f64 = F * (2.0 - F);

/// A 3-vector in metres (ECEF or a local frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct V3(pub [f64; 3]);

impl V3 {
    /// Component-wise sum.
    pub fn plus(self, o: V3) -> V3 {
        V3([self.0[0] + o.0[0], self.0[1] + o.0[1], self.0[2] + o.0[2]])
    }

    /// Component-wise difference.
    pub fn minus(self, o: V3) -> V3 {
        V3([self.0[0] - o.0[0], self.0[1] - o.0[1], self.0[2] - o.0[2]])
    }

    /// Scaled by `k`.
    pub fn scale(self, k: f64) -> V3 {
        V3([self.0[0] * k, self.0[1] * k, self.0[2] * k])
    }

    /// Dot product.
    pub fn dot(self, o: V3) -> f64 {
        self.0[0] * o.0[0] + self.0[1] * o.0[1] + self.0[2] * o.0[2]
    }

    /// Euclidean length.
    pub fn norm(self) -> f64 {
        self.dot(self).sqrt()
    }
}

/// A WGS84 geodetic position: degrees and metres above the ellipsoid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Geo {
    /// Latitude, degrees.
    pub lat_deg: f64,
    /// Longitude, degrees.
    pub lon_deg: f64,
    /// Height above the ellipsoid, m.
    pub h_m: f64,
}

/// Geodetic → ECEF.
pub fn to_ecef(g: Geo) -> V3 {
    let (lat, lon) = (g.lat_deg.to_radians(), g.lon_deg.to_radians());
    let (sl, cl) = (libm::sin(lat), libm::cos(lat));
    let n = A_M / (1.0 - E2 * sl * sl).sqrt();
    V3([
        (n + g.h_m) * cl * libm::cos(lon),
        (n + g.h_m) * cl * libm::sin(lon),
        (n * (1.0 - E2) + g.h_m) * sl,
    ])
}

/// ECEF → geodetic (module docs). Not for points near the Earth's centre.
pub fn to_geo(p: V3) -> Geo {
    let [x, y, z] = p.0;
    let r = (x * x + y * y).sqrt();
    let lon = libm::atan2(y, x);
    let height = |lat: f64| {
        let sl = libm::sin(lat);
        let n = A_M / (1.0 - E2 * sl * sl).sqrt();
        let h = if libm::fabs(lat) < 1.2 {
            r / libm::cos(lat) - n
        } else {
            z / sl - n * (1.0 - E2)
        };
        (n, h)
    };
    let mut lat = libm::atan2(z, r * (1.0 - E2));
    for _ in 0..20 {
        let (n, h) = height(lat);
        let next = libm::atan2(z, r * (1.0 - E2 * n / (n + h)));
        let done = libm::fabs(next - lat) < 1e-14;
        lat = next;
        if done {
            break;
        }
    }
    Geo {
        lat_deg: lat.to_degrees(),
        lon_deg: lon.to_degrees(),
        h_m: height(lat).1,
    }
}

/// Unit east, north and up vectors (ECEF) at a geodetic point.
pub fn enu_axes(g: Geo) -> [V3; 3] {
    let (lat, lon) = (g.lat_deg.to_radians(), g.lon_deg.to_radians());
    let (sl, cl, so, co) = (
        libm::sin(lat),
        libm::cos(lat),
        libm::sin(lon),
        libm::cos(lon),
    );
    [
        V3([-so, co, 0.0]),
        V3([-sl * co, -sl * so, cl]),
        V3([cl * co, cl * so, sl]),
    ]
}

/// The east, north, up components of ECEF displacement `d` at `g`.
pub fn to_enu(g: Geo, d: V3) -> [f64; 3] {
    let [e, n, u] = enu_axes(g);
    [d.dot(e), d.dot(n), d.dot(u)]
}

/// Geometric height (m above mean sea level) of an ISA pressure altitude in feet.
pub fn pressure_altitude_to_height_m(pressure_altitude_ft: f64) -> f64 {
    let h = pressure_altitude_ft * FT_M; // geopotential height H
    GEOPOTENTIAL_RADIUS_M * h / (GEOPOTENTIAL_RADIUS_M - h)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_and_known_points() {
        // The equator at the prime meridian and the north pole.
        let p = to_ecef(Geo {
            lat_deg: 0.0,
            lon_deg: 0.0,
            h_m: 0.0,
        });
        assert_eq!(p.0, [A_M, 0.0, 0.0]);
        let pole = to_ecef(Geo {
            lat_deg: 90.0,
            lon_deg: 0.0,
            h_m: 0.0,
        });
        assert!(libm::fabs(pole.0[2] - A_M * (1.0 - F)) < 1e-6);
        for (lat, lon, h) in [
            (52.0, 0.0, 40.0),
            (51.7343, -0.076, 102.0),
            (-33.9, 151.2, 12_000.0),
            (89.9, 10.0, 0.0),
            (0.1, -179.9, -50.0),
        ] {
            let g = Geo {
                lat_deg: lat,
                lon_deg: lon,
                h_m: h,
            };
            let b = to_geo(to_ecef(g));
            assert!(libm::fabs(b.lat_deg - lat) < 1e-11, "{b:?}");
            assert!(libm::fabs(b.lon_deg - lon) < 1e-11, "{b:?}");
            assert!(libm::fabs(b.h_m - h) < 1e-6, "{b:?}");
        }
    }

    #[test]
    fn enu_axes_are_orthonormal_and_up_is_the_normal() {
        let g = Geo {
            lat_deg: 52.0,
            lon_deg: 0.3,
            h_m: 0.0,
        };
        let [e, n, u] = enu_axes(g);
        for (a, b) in [(e, n), (n, u), (u, e)] {
            assert!(libm::fabs(a.dot(b)) < 1e-15);
        }
        for a in [e, n, u] {
            assert!(libm::fabs(a.norm() - 1.0) < 1e-15);
        }
        // Moving 1 m along up raises the height by 1 m.
        let p = to_ecef(g).plus(u);
        assert!(libm::fabs(to_geo(p).h_m - 1.0) < 1e-9);
    }

    #[test]
    fn isa_geometric_height() {
        // FL100: H = 3048 m geopotential → 3049.46 m geometric.
        let z = pressure_altitude_to_height_m(10_000.0);
        assert!(libm::fabs(z - 3049.462) < 1e-3, "{z}");
        assert_eq!(pressure_altitude_to_height_m(0.0), 0.0);
    }
}
