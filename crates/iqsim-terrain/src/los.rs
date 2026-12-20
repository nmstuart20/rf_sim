//! Line of sight between two antenna phase centres (contracts §26.1).
//!
//! [`clearance`] samples the path between the sub-points of two phase centres and
//! measures, at every interior sample, the vertical clearance of the ray above the
//! ground in the effective-Earth frame of ITU-R P.526 (the convention of the
//! independent reference in `tests/reference/`):
//!
//! ```text
//! cᵢ = (h_tx·(D − dᵢ) + h_rx·dᵢ) / D − hᵢ − dᵢ·(D − dᵢ) / (2·aₑ)
//! ```
//!
//! - **Datum.** h_tx, h_rx and hᵢ are WGS84 ellipsoid heights in metres: phase centres
//!   from their ECEF positions, terrain from the bilinear [`Terrain::elevation`] (the
//!   geoid N added for MSL tiles). Heights carry no curvature correction; curvature
//!   enters once, through the bulge term.
//! - **Distances.** dᵢ is the distance along the ellipsoid surface from the first
//!   endpoint (the slerp sampling of [`crate::Profile`]), D the path length.
//! - **Curvature.** aₑ = k·R_α, with k the refraction factor (finite and positive,
//!   [`DEFAULT_K_FACTOR`] = 4/3) and R_α the WGS84 normal-section radius in the path's
//!   azimuth α at its midpoint (Euler: 1/R_α = cos²α/M + sin²α/N; √(MN) for a path of
//!   zero length).
//! - **Sampling.** Samples at most `step_m` apart, both endpoints included; the step
//!   defaults to [`Terrain::resolution_m`], or [`SMOOTH_EARTH_STEP_M`] without terrain.
//!   The minimum is taken over the samples; nothing between them is modelled (nor is it
//!   in P.526). On the smooth Earth the minimum sampled clearance is at most
//!   step²/(8aₑ) above the true one (0.15 mm at 100 m and k = 4/3).
//! - **Endpoints.** The two end samples are the terminals' own ground: the phase-centre
//!   heights replace them and they are never obstacles. Each terminal's height above
//!   the ground there is reported; it may be negative for a phase centre close to the
//!   ground, because platforms stand on the bicubic surface (§25.6) while line of sight
//!   uses the bilinear one. The two interpolants agree at every post.
//! - **Grazing.** The link is visible when the minimum clearance is ≥ 0. A link with
//!   no interior sample (coincident sub-points, or one point vertically above the
//!   other) is visible with no minimum.
//! - **Gaps.** With terrain, a void or uncovered sample takes the smooth-Earth height
//!   (the ellipsoid, h = 0) and is flagged; [`Coverage::Terrain`] counts them. Without
//!   terrain every sample is smooth Earth ([`Coverage::SmoothEarth`]).
//! - **Small angles.** The vertical clearance, the ray linear in surface distance and
//!   the parabolic bulge are the small-angle effective-Earth model of P.526 §4.4 (ray
//!   angles below about 5°). For steeper rays the clearance is still a vertical
//!   distance, and the ray's slope ignores the h/R growth of horizontal distance with
//!   height (0.16 % at 10 km): about 0.8 m at 1 km from a ground station for a ray
//!   climbing at 0.5 to an aircraft at 10 km. Such rays rarely pass close to terrain.
//! - **Reciprocity.** The endpoints are put in a canonical order (lexicographic ECEF
//!   coordinates) before anything is computed, so swapping them gives bit-identical
//!   visibility, clearances and minimum; the returned profile is in the caller's order.

use std::cmp::Ordering;

use iqsim_geo::Ecef;

use crate::error::TerrainError;
use crate::terrain::{Sample, Terrain, radii, sample_path, unit_normal};

/// The default effective-Earth-radius factor k (the median 4/3).
pub const DEFAULT_K_FACTOR: f64 = 4.0 / 3.0;

/// The default sample step of a smooth-Earth path (no terrain), metres.
pub const SMOOTH_EARTH_STEP_M: f64 = 100.0;

/// Parameters of a line-of-sight query.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LosParams {
    /// Effective-Earth-radius factor k: finite and positive.
    pub k_factor: f64,
    /// Sample step in metres; `None` for the terrain's finest post spacing, or
    /// [`SMOOTH_EARTH_STEP_M`] without terrain.
    pub step_m: Option<f64>,
}

impl Default for LosParams {
    fn default() -> Self {
        Self {
            k_factor: DEFAULT_K_FACTOR,
            step_m: None,
        }
    }
}

impl LosParams {
    /// Check k and the step.
    pub fn validate(&self) -> Result<(), TerrainError> {
        if !(self.k_factor.is_finite() && self.k_factor > 0.0) {
            return Err(TerrainError::Query(format!(
                "the refraction factor k = {} must be finite and positive (default 4/3)",
                self.k_factor
            )));
        }
        if let Some(s) = self.step_m
            && !(s.is_finite() && s > 0.0)
        {
            return Err(TerrainError::Query(format!(
                "the line-of-sight step {s} m must be finite and positive"
            )));
        }
        Ok(())
    }
}

/// Where a sample's ground height came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GroundSource {
    /// A bilinear terrain height from the tile with this priority index.
    Terrain {
        /// The tile's index in [`Terrain::tiles`].
        tile: usize,
    },
    /// Terrain is loaded, but a post of the cell is void: smooth Earth.
    Void,
    /// Terrain is loaded, but no selected tile covers the sample: smooth Earth.
    Outside,
    /// No terrain is configured: smooth Earth.
    SmoothEarth,
}

impl GroundSource {
    /// Whether the height is the smooth-Earth fill rather than terrain.
    pub fn is_smooth_earth(self) -> bool {
        !matches!(self, Self::Terrain { .. })
    }
}

/// One sample of a line-of-sight path.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PathSample {
    /// Distance from the first endpoint along the ellipsoid surface, metres.
    pub distance_m: f64,
    /// Latitude, degrees.
    pub lat_deg: f64,
    /// Longitude, degrees.
    pub lon_deg: f64,
    /// Ground height above the ellipsoid, metres, without curvature correction.
    pub height_m: f64,
    /// Where the height came from.
    pub source: GroundSource,
    /// Signed vertical clearance of the ray above this sample, metres (module docs);
    /// `None` at the two endpoints.
    pub clearance_m: Option<f64>,
}

/// A sampled path in the P.526 profile convention of `tests/reference/README.md`:
/// distances from the first endpoint, ground heights without curvature, terminal
/// heights separate, and the effective Earth radius.
#[derive(Clone, Debug, PartialEq)]
pub struct PathProfile {
    /// The refraction factor k.
    pub k_factor: f64,
    /// R_α, the normal-section radius along the path at its midpoint, metres.
    pub earth_radius_m: f64,
    /// aₑ = k·R_α, metres.
    pub effective_radius_m: f64,
    /// The sample step used, metres.
    pub step_m: f64,
    /// First endpoint's phase-centre height above the ellipsoid, metres.
    pub tx_height_m: f64,
    /// Last endpoint's phase-centre height above the ellipsoid, metres.
    pub rx_height_m: f64,
    /// The samples, first endpoint to last (at least two).
    pub samples: Vec<PathSample>,
}

impl PathProfile {
    /// The path length D, metres.
    pub fn length_m(&self) -> f64 {
        self.samples.last().map_or(0.0, |s| s.distance_m)
    }
}

/// Terrain coverage of a path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Coverage {
    /// No terrain is configured: the whole path is smooth Earth.
    SmoothEarth,
    /// Terrain is configured. Samples over a void post or outside every tile took the
    /// smooth-Earth height.
    Terrain {
        /// Samples over a void post.
        void: usize,
        /// Samples outside every selected tile.
        outside: usize,
    },
}

impl Coverage {
    /// Whether terrain is configured and every sample has a terrain height.
    pub fn is_complete(&self) -> bool {
        matches!(
            self,
            Self::Terrain {
                void: 0,
                outside: 0
            }
        )
    }
}

/// The result of [`clearance`].
#[derive(Clone, Debug, PartialEq)]
pub struct Clearance {
    /// Whether the ray clears every interior sample (minimum clearance ≥ 0).
    pub visible: bool,
    /// The signed minimum clearance over the interior samples, metres; `None` when
    /// there is no interior sample.
    pub min_clearance_m: Option<f64>,
    /// The sample index (in the caller's order) of that minimum. Ties keep the first
    /// in canonical order.
    pub min_index: Option<usize>,
    /// The first endpoint's phase-centre height above its own ground sample, metres.
    pub tx_above_ground_m: f64,
    /// The last endpoint's phase-centre height above its own ground sample, metres.
    pub rx_above_ground_m: f64,
    /// Terrain coverage of the samples.
    pub coverage: Coverage,
    /// The sampled path, for diffraction.
    pub profile: PathProfile,
}

pub(crate) fn canonical(a: Ecef, b: Ecef) -> Ordering {
    let (a, b) = (a.vec(), b.vec());
    a.x.total_cmp(&b.x)
        .then(a.y.total_cmp(&b.y))
        .then(a.z.total_cmp(&b.z))
}

/// R_α: the WGS84 normal-section radius at the midpoint of the path from `a` to `b`
/// (degrees) in the path's azimuth there, metres.
fn path_radius(a: (f64, f64), b: (f64, f64)) -> f64 {
    let (na, nb) = (unit_normal(a), unit_normal(b));
    let m = [na[0] + nb[0], na[1] + nb[1], na[2] + nb[2]];
    let lat = libm::atan2(m[2], libm::hypot(m[0], m[1]));
    let lon = libm::atan2(m[1], m[0]);
    let (rm, rn) = radii(lat);
    let (sp, cp) = libm::sincos(lat);
    let (sl, cl) = libm::sincos(lon);
    let t = [nb[0] - na[0], nb[1] - na[1], nb[2] - na[2]];
    let tn = -sp * cl * t[0] - sp * sl * t[1] + cp * t[2];
    let te = -sl * t[0] + cl * t[1];
    let q = tn * tn + te * te;
    if q == 0.0 {
        libm::sqrt(rm * rn)
    } else {
        q / (tn * tn / rm + te * te / rn)
    }
}

/// Line of sight from phase centre `tx` to `rx` over `terrain` (or the smooth Earth
/// when `None`). See the module docs for the model.
///
/// Errors: invalid parameters ([`TerrainError::Query`]), a phase centre the geodetic
/// inverse refuses, nearly antipodal endpoints or too many samples
/// ([`TerrainError::Index`]), and tile load or verification failures.
pub fn clearance(
    terrain: Option<&Terrain>,
    tx: Ecef,
    rx: Ecef,
    params: &LosParams,
) -> Result<Clearance, TerrainError> {
    params.validate()?;
    let swapped = canonical(tx, rx) == Ordering::Greater;
    let (a, b) = if swapped { (rx, tx) } else { (tx, rx) };
    let geo = |p: Ecef| {
        p.to_geodetic()
            .map_err(|e| TerrainError::Query(format!("phase centre at {p:?}: {e}")))
    };
    let (ga, gb) = (geo(a)?, geo(b)?);
    let (pa, pb) = ((ga.lat_deg(), ga.lon_deg()), (gb.lat_deg(), gb.lon_deg()));
    let step = params
        .step_m
        .unwrap_or_else(|| terrain.map_or(SMOOTH_EARTH_STEP_M, Terrain::resolution_m));
    let path = sample_path(pa, pb, step)?;
    let earth_radius = path_radius(pa, pb);
    let ae = params.k_factor * earth_radius;

    let mut void = 0;
    let mut outside = 0;
    let mut samples = Vec::with_capacity(path.len());
    for p in &path {
        let (height_m, source) = match terrain {
            None => (0.0, GroundSource::SmoothEarth),
            Some(t) => match t.elevation(p.lat_deg, p.lon_deg)? {
                Sample::Height(e) => (e.ellipsoid_m, GroundSource::Terrain { tile: e.tile }),
                Sample::Void => {
                    void += 1;
                    (0.0, GroundSource::Void)
                }
                Sample::Outside => {
                    outside += 1;
                    (0.0, GroundSource::Outside)
                }
            },
        };
        samples.push(PathSample {
            distance_m: p.distance_m,
            lat_deg: p.lat_deg,
            lon_deg: p.lon_deg,
            height_m,
            source,
            clearance_m: None,
        });
    }

    let n = samples.len();
    let total = samples[n - 1].distance_m;
    let (ha, hb) = (ga.h_m, gb.h_m);
    let mut min: Option<(usize, f64)> = None;
    for (i, s) in samples.iter_mut().enumerate().take(n - 1).skip(1) {
        let d = s.distance_m;
        let rest = total - d;
        let ray = (ha * rest + hb * d) / total;
        let c = ray - s.height_m - d * rest / (2.0 * ae);
        s.clearance_m = Some(c);
        if min.is_none_or(|(_, m)| c < m) {
            min = Some((i, c));
        }
    }
    let above_a = ha - samples[0].height_m;
    let above_b = hb - samples[n - 1].height_m;

    let (tx_height_m, rx_height_m, tx_above, rx_above) = if swapped {
        samples.reverse();
        for s in &mut samples {
            s.distance_m = total - s.distance_m;
        }
        min = min.map(|(i, c)| (n - 1 - i, c));
        (hb, ha, above_b, above_a)
    } else {
        (ha, hb, above_a, above_b)
    };

    Ok(Clearance {
        visible: min.is_none_or(|(_, c)| c >= 0.0),
        min_clearance_m: min.map(|(_, c)| c),
        min_index: min.map(|(i, _)| i),
        tx_above_ground_m: tx_above,
        rx_above_ground_m: rx_above,
        coverage: if terrain.is_some() {
            Coverage::Terrain { void, outside }
        } else {
            Coverage::SmoothEarth
        },
        profile: PathProfile {
            k_factor: params.k_factor,
            earth_radius_m: earth_radius,
            effective_radius_m: ae,
            step_m: step,
            tx_height_m,
            rx_height_m,
            samples,
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_path_radius_follows_euler_between_meridian_and_prime_vertical() {
        let lat = 45.0;
        let (m, n) = radii(lat * core::f64::consts::PI / 180.0);
        // North-south: M. East-west at the midpoint: N (a short arc, so the midpoint
        // azimuth is 90° to within 10⁻⁵).
        let ns = path_radius((lat - 0.05, 10.0), (lat + 0.05, 10.0));
        assert!((ns / m - 1.0).abs() < 1e-7, "{ns} vs {m}");
        let ew = path_radius((lat, 9.95), (lat, 10.05));
        assert!((ew / n - 1.0).abs() < 1e-7, "{ew} vs {n}");
        let zero = path_radius((lat, 10.0), (lat, 10.0));
        assert_eq!(zero, libm::sqrt(m * n));
        // Symmetric in the endpoints, bit for bit.
        let p = ((44.9, 9.8), (45.2, 10.3));
        assert_eq!(path_radius(p.0, p.1), path_radius(p.1, p.0));
    }

    #[test]
    fn invalid_parameters_are_refused() {
        for k in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let p = LosParams {
                k_factor: k,
                step_m: None,
            };
            assert!(matches!(p.validate(), Err(TerrainError::Query(_))), "{k}");
        }
        for s in [0.0, -5.0, f64::NAN, f64::INFINITY] {
            let p = LosParams {
                step_m: Some(s),
                ..LosParams::default()
            };
            assert!(matches!(p.validate(), Err(TerrainError::Query(_))), "{s}");
        }
        assert!(LosParams::default().validate().is_ok());
        assert_eq!(LosParams::default().k_factor, 4.0 / 3.0);
    }
}
