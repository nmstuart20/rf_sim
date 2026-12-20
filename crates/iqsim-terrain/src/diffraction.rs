//! Direct-path diffraction (contracts §26.2).
//!
//! ITU-R P.526-16 §4.4 cascaded obstacles in the knife-edge limit. Each cylinder
//! has radius zero, so the rounded-obstacle term vanishes (§4.2). Equation numbers
//! below are from that edition. The small-angle and terrain assumptions of
//! [line of sight](crate::los) apply here too. On long smooth paths beyond the
//! horizon this model can underestimate loss compared with spherical-Earth §3.

use iqsim_geo::SPEED_OF_LIGHT_M_S;

use crate::{PathProfile, TerrainError};

/// Diffraction on a direct ray. The ray retains its own delay and phase even
/// when obstructed. Only the voltage factor multiplies its complex gain.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DiffractionLoss {
    /// Whole §4.4 result, including Fresnel-zone loss on clear paths, in dB.
    pub raw_loss_db: f64,
    /// Whether the stretched string encounters an obstacle.
    pub obstructed: bool,
    /// Loss applied to the direct ray, in dB. Zero for clear or grazing rays.
    pub loss_db: f64,
    /// Voltage multiplier 10^(−loss_db/20), exactly one on clear rays.
    pub voltage_factor: f64,
}

fn invalid(reason: &str) -> TerrainError {
    TerrainError::Query(format!("diffraction: {reason}"))
}

/// Evaluate the profile from [`crate::clearance`] at the carrier frequency in Hz.
///
/// Distances are measured from the transmitter in metres. Terminal heights
/// replace the endpoint terrain. Use the profile's uncorrected heights and
/// effective radius in metres (+∞ denotes flat Earth in reference profiles).
/// Interior clearances, when present, must be those of the same ray. They
/// preserve the line-of-sight decision at the rounding limit of grazing.
/// Two samples alone, even coincident, give zero loss.
///
/// Returns [`TerrainError::Query`] for invalid geometry, a nonpositive or
/// nonfinite frequency, unordered vertices or unrepresentable calculations.
pub fn diffraction_loss(
    profile: &PathProfile,
    frequency_hz: f64,
) -> Result<DiffractionLoss, TerrainError> {
    let wavelength = SPEED_OF_LIGHT_M_S / frequency_hz;
    if !frequency_hz.is_finite() || frequency_hz <= 0.0 || !wavelength.is_finite() {
        return Err(invalid("expected a positive finite carrier and wavelength"));
    }
    profile.validate_diffraction()?;
    let points = profile.stretched_string()?;
    let obstructed = points.len() > 2;
    let raw_loss_db = profile.cascade(&points, wavelength)?;
    if !raw_loss_db.is_finite() {
        return Err(invalid("nonfinite loss"));
    }
    let loss_db = if obstructed { raw_loss_db } else { 0.0 };
    Ok(DiffractionLoss {
        raw_loss_db,
        obstructed,
        loss_db,
        voltage_factor: libm::pow(10.0, -loss_db / 20.0),
    })
}

// Equation (31), clipping sub-path enhancement as in Attachment 2.
fn knife_edge_db(nu: f64) -> Result<f64, TerrainError> {
    if !nu.is_finite() {
        return Err(invalid("nonfinite knife-edge parameter"));
    }
    if nu <= -0.78 {
        return Ok(0.0);
    }
    let t = nu - 0.1;
    Ok(6.9 + 20.0 * libm::log10(libm::sqrt(t * t + 1.0) + t))
}

struct Vertex {
    distance: f64,
    height_above_ray: f64,
}

impl PathProfile {
    fn validate_diffraction(&self) -> Result<(), TerrainError> {
        let samples = &self.samples;
        if samples.len() < 2 || samples[0].distance_m != 0.0 {
            return Err(invalid("expected at least two samples starting at 0 m"));
        }
        if self.effective_radius_m.is_nan() || self.effective_radius_m <= 0.0 {
            return Err(invalid("expected a positive effective Earth radius"));
        }
        if !self.tx_height_m.is_finite() || !self.rx_height_m.is_finite() {
            return Err(invalid("nonfinite phase-centre height"));
        }
        for (i, s) in samples.iter().enumerate() {
            if !s.distance_m.is_finite()
                || !s.height_m.is_finite()
                || s.clearance_m.is_some_and(|c| !c.is_finite())
            {
                return Err(invalid("nonfinite sample distance, height or clearance"));
            }
            if i > 0
                && s.distance_m <= samples[i - 1].distance_m
                && !(samples.len() == 2 && s.distance_m == 0.0)
            {
                return Err(invalid("sample distances must increase strictly"));
            }
        }
        Ok(())
    }

    fn height(&self, i: usize) -> f64 {
        if i == 0 {
            self.tx_height_m
        } else if i == self.samples.len() - 1 {
            self.rx_height_m
        } else {
            self.samples[i].height_m
        }
    }

    fn span(&self, a: usize, b: usize) -> f64 {
        self.samples[b].distance_m - self.samples[a].distance_m
    }

    fn bulge(&self, a: f64, b: f64) -> f64 {
        a * b / (2.0 * self.effective_radius_m)
    }

    // Eq. (44), also the inward angles of (108) and (109).
    fn elevation(&self, from: usize, to: usize) -> Result<f64, TerrainError> {
        let d = self.span(from, to).abs();
        let angle = (self.height(to) - self.height(from)) / d - self.bulge(d, 1.0);
        if !angle.is_finite() {
            return Err(invalid("nonfinite elevation angle"));
        }
        Ok(angle)
    }

    // The string is the upper hull of h(d) − d²/(2aₑ). Slopes from a fixed
    // origin differ from (44) by a constant. Pop a middle point when the
    // farther sample matches or exceeds its elevation. Each index is pushed
    // once and popped at most once, even over a long smooth Earth.
    fn stretched_string(&self) -> Result<Vec<usize>, TerrainError> {
        let mut points = vec![0];
        for i in 1..self.samples.len() {
            // A point on or below the direct ray cannot be an obstacle.
            // It still participates in the sub-path calculation.
            if i < self.samples.len() - 1 && self.samples[i].clearance_m.is_some_and(|c| c >= 0.0) {
                continue;
            }
            while let &[.., a, b] = points.as_slice() {
                // At grazing, retain §26.1's canonical rounding for the direct
                // ray. Synthetic profiles can omit the stored clearances.
                let above = if a == 0
                    && i == self.samples.len() - 1
                    && let Some(c) = self.samples[b].clearance_m
                {
                    c < 0.0
                } else {
                    self.elevation(a, b)? > self.elevation(a, i)?
                };
                if above {
                    break;
                }
                points.pop();
            }
            points.push(i);
        }
        Ok(points)
    }

    // Attachment 1. The group spans x..=y, with neighbouring contacts w, z.
    fn vertex(&self, w: usize, x: usize, y: usize, z: usize) -> Result<Vertex, TerrainError> {
        let dwz = self.span(w, z);
        let (dwv, hv) = if x == y {
            (self.span(w, x), self.height(x)) // (111), (114)
        } else {
            let aw = self.elevation(w, x)?;
            let az = self.elevation(z, y)?;
            let ae = dwz / self.effective_radius_m;
            let theta = aw + az + ae;
            let dwv = if theta > 0.0 && theta * self.effective_radius_m >= self.span(x, y) {
                ((az + ae / 2.0) * dwz + self.height(z) - self.height(w)) / theta // (112a)
            } else {
                (self.span(w, x) + self.span(w, y)) / 2.0 // (112b)
            };
            (dwv, dwv * aw + self.height(w) + self.bulge(dwv, dwv)) // (115)
        };
        let dvz = dwz - dwv;
        let ray = (self.height(w) * dvz + self.height(z) * dwv) / dwz;
        Ok(Vertex {
            distance: self.samples[w].distance_m + dwv,
            height_above_ray: hv + self.bulge(dwv, dvz) - ray, // (116)
        })
    }

    // Attachment 2, (124)–(129). Trim slopes descending from either end.
    fn subpath_db(&self, u: usize, v: usize, wavelength: f64) -> Result<f64, TerrainError> {
        let (mut p, mut q) = (u + 1, v - 1);
        while p < v && self.height(p) > self.height(p + 1) {
            p += 1;
        }
        while q > u && self.height(q) > self.height(q - 1) {
            q -= 1;
        }
        if p >= q {
            return Ok(0.0);
        }
        let d = self.span(u, v);
        let mut minimum = f64::INFINITY;
        for i in p..=q {
            let (a, b) = (self.span(u, i), self.span(i, v));
            let ray = (self.height(u) * b + self.height(v) * a) / d;
            let ground = self.height(i) + self.bulge(a, b);
            let f1 = libm::sqrt(wavelength * a * b / d);
            let clearance = (ray - ground) / f1;
            if !f1.is_finite() || !clearance.is_finite() {
                return Err(invalid("invalid Fresnel clearance"));
            }
            if clearance < minimum {
                minimum = clearance; // nearest u on a tie
            }
        }
        knife_edge_db(-minimum * std::f64::consts::SQRT_2)
    }

    fn cascade(&self, points: &[usize], wavelength: f64) -> Result<f64, TerrainError> {
        let mut subpaths = self.subpath_db(0, points[1], wavelength)?;
        let mut vertices = Vec::new();
        let mut i = 1;
        while i < points.len() - 1 {
            let (w, x) = (points[i - 1], points[i]);
            // Group only consecutive profile samples, excluding both terminals.
            while i + 2 < points.len()
                && points[i + 1] == points[i] + 1
                && self.span(points[i], points[i + 1]) <= 250.0
            {
                i += 1;
            }
            let (y, z) = (points[i], points[i + 1]);
            vertices.push(self.vertex(w, x, y, z)?);
            subpaths += self.subpath_db(y, z, wavelength)?;
            i += 1;
        }

        let mut edges = 0.0;
        let mut spreading = 0.0;
        let mut previous = 0.0;
        for (i, vertex) in vertices.iter().enumerate() {
            let next = vertices.get(i + 1).map_or(self.length_m(), |v| v.distance);
            let d1 = vertex.distance - previous;
            let d2 = next - vertex.distance;
            if !(d1 > 0.0 && d2 > 0.0) {
                return Err(invalid(
                    "vertices must be in strictly increasing path order",
                ));
            }
            let nu =
                vertex.height_above_ray * libm::sqrt((2.0 / wavelength) * (1.0 / d1 + 1.0 / d2));
            edges += knife_edge_db(nu)?;
            // (46)–(48) telescope. Extending the chain through this vertex
            // multiplies 1/C_N² by (previous+d1)(d1+d2)/(next*d1).
            // Sum in dB so the products cannot overflow on many-edge paths.
            spreading += 10.0 * libm::log10(1.0 + (previous / next) * (d2 / d1));
            previous = vertex.distance;
        }
        Ok(edges + subpaths + spreading) // (45)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{GroundSource, PathSample};

    // Flat Earth, zero-height phase centres. Terrain under them is immaterial.
    fn profile(posts: &[(f64, f64)]) -> PathProfile {
        PathProfile {
            k_factor: f64::INFINITY,
            earth_radius_m: 6_371_000.0,
            effective_radius_m: f64::INFINITY,
            step_m: 1000.0,
            tx_height_m: 0.0,
            rx_height_m: 0.0,
            samples: posts
                .iter()
                .map(|&(distance_m, height_m)| PathSample {
                    distance_m,
                    height_m,
                    lat_deg: 0.0,
                    lon_deg: 0.0,
                    source: GroundSource::Terrain { tile: 0 },
                    clearance_m: None,
                })
                .collect(),
        }
    }

    #[test]
    fn farthest_on_ties_and_no_subpath_enhancement() {
        let p = profile(&[(0., 500.), (100., 1.), (200., 2.), (300., 1.), (400., 500.)]);
        assert_eq!(p.stretched_string().unwrap(), [0, 2, 4]);
        assert_eq!(p.subpath_db(0, 2, 1.0).unwrap(), 0.0); // p = q
        assert_eq!(p.subpath_db(0, 1, 1.0).unwrap(), 0.0); // p > q
        assert_eq!(knife_edge_db(-0.78).unwrap(), 0.0);
        assert!(knife_edge_db(-0.779).unwrap() > 0.0);
    }

    #[test]
    fn grouping_requires_adjacent_samples_at_most_250_m_apart() {
        let loss = |posts: &[_]| {
            diffraction_loss(&profile(posts), SPEED_OF_LIGHT_M_S)
                .unwrap()
                .loss_db
        };
        // The two tangents meet 11.25 m above the direct ray, at the midpoint.
        let grouped = loss(&[(0., 0.), (1000., 10.), (1250., 10.), (2250., 0.)]);
        let single = loss(&[(0., 0.), (1125., 11.25), (2250., 0.)]);
        assert!((grouped - single).abs() < 1e-12);
        let wider = loss(&[(0., 0.), (1000., 10.), (1250.5, 10.), (2250.5, 0.)]);
        let dip = loss(&[
            (0., 0.),
            (1000., 10.),
            (1100., 0.),
            (1250., 10.),
            (2250., 0.),
        ]);
        assert!(wider > grouped + 5.0 && dip > grouped + 5.0);
    }

    #[test]
    fn many_equal_spans_have_finite_spreading_loss() {
        // At 1 km spacing each sample on the curved Earth is a distinct
        // edge. For N equal edges C_N² = (N+1)/2^N, even when the
        // individual length products in (47) and (48) overflow f64.
        let posts: Vec<_> = (0..=128).map(|i| (f64::from(i) * 1000.0, 0.0)).collect();
        let mut p = profile(&posts);
        p.effective_radius_m = 8_000_000.0;
        let result = diffraction_loss(&p, SPEED_OF_LIGHT_M_S).unwrap();
        let edge = knife_edge_db(0.0625 * libm::sqrt(4.0 / 1000.0)).unwrap();
        let expected = 127.0 * edge + 10.0 * 120.0 * libm::log10(2.0);
        assert!((result.loss_db - expected).abs() < 1e-10, "{result:?}");
        assert!(result.voltage_factor > 0.0);
    }

    #[test]
    fn terminal_pairs_have_no_loss_even_at_zero_distance() {
        for length in [0.0, 1.0] {
            let p = profile(&[(0., 999.), (length, 999.)]);
            let result = diffraction_loss(&p, 1090e6).unwrap();
            assert!(!result.obstructed);
            assert_eq!(result.raw_loss_db, 0.0);
            assert_eq!(result.voltage_factor, 1.0);
        }
    }

    #[test]
    fn invalid_inputs_are_query_errors() {
        let fails = |p, f| {
            assert!(matches!(
                diffraction_loss(&p, f),
                Err(TerrainError::Query(_))
            ))
        };
        for posts in [
            &[][..],
            &[(0., 0.)],
            &[(1., 0.), (2., 0.)],
            &[(0., 0.), (-1., 0.)],
            &[(0., 0.), (1., 0.), (1., 0.)],
            &[(0., 0.), (2., 0.), (1., 0.)],
            &[(0., 0.), (f64::INFINITY, 0.)],
            &[(0., 0.), (1., f64::NAN)],
        ] {
            fails(profile(posts), 1090e6);
        }
        let p = profile(&[(0., 0.), (100., 1.), (200., 0.)]);
        for f in [0.0, -1.0, f64::INFINITY, f64::NAN, f64::from_bits(1)] {
            fails(p.clone(), f);
        }
        for radius in [0.0, -1.0, f64::NEG_INFINITY, f64::NAN] {
            fails(
                PathProfile {
                    effective_radius_m: radius,
                    ..p.clone()
                },
                1090e6,
            );
        }
        fails(
            PathProfile {
                tx_height_m: f64::NAN,
                ..p
            },
            1090e6,
        );
    }
}
