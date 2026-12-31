use super::*;

/// Navigation-satellite pattern that gives equal received power over the Earth's disc.
///
/// Boresight is antenna +z, towards the Earth's centre. A user who sees the satellite at
/// elevation e or higher is within the off-boresight angle asin(R·cos e/r) and at the
/// range d(θ) = r·cos θ − √(R² − r²·sin²θ). Up to the angle θ₅ of 5° elevation the gain
/// is proportional to d², so that it cancels the free-space loss of a satellite at the
/// nominal orbit radius r. Beyond θ₅ it falls as a parabola in decibels to a floor 40 dB
/// below the edge.
///
/// This is a declared model, not a measured pattern. Real GPS L1 patterns also peak near
/// the edge of the Earth. The fall of 18 dB at 23° is of the size of the published ones.
/// The gain is relative to the total transmitted power, so it includes the losses and the
/// power radiated elsewhere: the mean over the sphere is below 1.
#[derive(Clone, Copy, Debug)]
pub struct Isoflux {
    edge: f64,
    pol: Polarization,
}

/// Nominal GPS orbit radius, m (IS-GPS-200N Table 20-II, A_REF).
const ORBIT_M: f64 = 26_559_710.0;
/// Earth equatorial radius, m.
const EARTH_M: f64 = 6_378_137.0;
/// Fall beyond the edge: 18 dB at 9.16° from it.
const FALL_DB: f64 = 18.0;
const FALL_RAD: f64 = 9.16 * PI / 180.0;
const FLOOR_DB: f64 = -40.0;

impl Isoflux {
    /// Constructs the pattern from its peak gain (linear), at θ₅.
    pub fn new(edge_gain: f64, polarization: Polarization) -> Result<Self, PatternError> {
        if !(edge_gain.is_finite() && edge_gain > 0.0) {
            return Err(PatternError::new("invalid isoflux gain"));
        }
        Ok(Self {
            edge: edge_gain,
            pol: polarization.validate()?,
        })
    }

    /// Range to the Earth at off-boresight cosine and sine, m.
    fn range(cos: f64, sin: f64) -> f64 {
        ORBIT_M * cos - libm::sqrt((EARTH_M * EARTH_M - square(ORBIT_M * sin)).max(0.0))
    }

    /// sin θ₅.
    fn edge_sin() -> f64 {
        EARTH_M / ORBIT_M * libm::cos(5.0 * PI / 180.0)
    }

    /// Range at 5° elevation from the nominal orbit, m.
    pub fn edge_range_m() -> f64 {
        let s = Self::edge_sin();
        Self::range(libm::sqrt(1.0 - s * s), s)
    }

    /// Gain at off-boresight angle `theta` relative to the edge, dB, with the region:
    /// 0 in the disc, 1 beyond it, 2 on the floor.
    fn beyond_db(theta: f64) -> (f64, u32) {
        let db = -FALL_DB * square((theta - libm::asin(Self::edge_sin())) / FALL_RAD);
        if db > FLOOR_DB {
            (db, 1)
        } else {
            (FLOOR_DB, 2)
        }
    }
}

impl Pattern for Isoflux {
    fn field(&self, dir: Vec3) -> FieldGain {
        let s = spherical(dir);
        let d = unit(dir);
        let sin = libm::hypot(d.x, d.y);
        let relative = if d.z > 0.0 && sin <= Self::edge_sin() {
            Self::range(d.z, sin) / Self::edge_range_m()
        } else {
            libm::exp10(Self::beyond_db(libm::atan2(sin, d.z)).0 / 20.0)
        };
        self.pol.field(&s, libm::sqrt(self.edge) * relative)
    }
    fn peak_gain(&self) -> f64 {
        self.edge
    }
    fn region(&self, dir: Vec3) -> u32 {
        let d = unit(dir);
        let sin = libm::hypot(d.x, d.y);
        if d.z > 0.0 && sin <= Self::edge_sin() {
            0
        } else {
            Self::beyond_db(libm::atan2(sin, d.z)).1
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn received_power_is_flat_over_the_disc_and_falls_outside() {
        let p = Isoflux::new(20.0, Polarization::Rhcp).unwrap();
        let gain = |deg: f64| {
            let (s, c) = libm::sincos(deg * PI / 180.0);
            let f = p.field(Vec3::new(s, 0.0, c));
            square(f.e_theta.abs()) + square(f.e_phi.abs())
        };
        // Geometry solved independently: range at elevation e by the cosine rule.
        let flux = |e_deg: f64| {
            let e = e_deg * PI / 180.0;
            let range = libm::sqrt(square(ORBIT_M) - square(EARTH_M * libm::cos(e)))
                - EARTH_M * libm::sin(e);
            let off = libm::asin(EARTH_M / ORBIT_M * libm::cos(e));
            gain(off * 180.0 / PI) / square(range)
        };
        for e in [6.0, 20.0, 45.0, 70.0, 89.0] {
            assert!((flux(e) / flux(5.0001) - 1.0).abs() < 1e-4, "{e}");
        }
        assert!((Isoflux::edge_range_m() - 25.233e6).abs() < 1e3);
        assert!((gain(13.8) / 20.0 - 1.0).abs() < 0.03);
        let db = |deg| 10.0 * libm::log10(gain(deg) / 20.0);
        assert!((db(23.0) + 18.0).abs() < 0.05, "{}", db(23.0));
        assert!((db(120.0) + 40.0).abs() < 1e-9);
        let regions: Vec<_> = [0.0, 13.8, 13.9, 27.0, 28.0, 180.0]
            .map(|d: f64| {
                let (s, c) = libm::sincos(d * PI / 180.0);
                p.region(Vec3::new(s, 0.0, c))
            })
            .to_vec();
        assert_eq!(regions, [0, 0, 1, 1, 2, 2]);
        // Never more power than it is given.
        let n = 20_000;
        let mean: f64 = (0..n)
            .map(|i| {
                let t = (f64::from(i) + 0.5) * 180.0 / f64::from(n);
                gain(t) * libm::sin(t * PI / 180.0) * PI / f64::from(n) / 2.0
            })
            .sum();
        assert!((0.4..1.0).contains(&mean), "{mean}");
        assert!(Isoflux::new(0.0, Polarization::Rhcp).is_err());
    }
}
