//! Terrain queries over the selected tiles (contracts §25.5, §25.6).
//!
//! - **Which tile.** Tiles are ordered by priority: finer latitude spacing first, then
//!   finer longitude spacing, then relative path. A point belongs to the first tile
//!   whose post extent contains it (edges included).
//! - **Elevation** ([`Terrain::elevation`]): bilinear interpolation of the four posts of
//!   the cell, in GeographicLib's order (`a = (1−fx)v₀₀ + fx·v₀₁`,
//!   `b = (1−fx)v₁₀ + fx·v₁₁`, `(1−fy)a + fy·b`), within one tile. A void post in the
//!   cell makes the point void. Ellipsoid height = native height + the run's geoid
//!   height N for MSL tiles.
//! - **Surface** ([`Terrain::surface`]): the ground that ground platforms follow and AGL
//!   heights are measured from. A bicubic Catmull-Rom interpolant of the 4 × 4 posts
//!   around the cell: it passes through every post, is C1, and has bounded second
//!   derivatives. Stencil posts beyond the tile come from a neighbouring selected tile
//!   with the same spacing on the same post lattice, otherwise by linear extrapolation
//!   from the two nearest posts (the surface is then only C0 across that tile edge).
//!   Derivatives per metre use the meridian and prime-vertical radii (M + h,
//!   (N + h) cos φ); the geoid's own slope (below 10⁻⁴) is not differentiated.
//! - **Profile** ([`Terrain::profile`]): samples along the normal-section path
//!   between two points, see [`Profile`].

use std::collections::BTreeMap;
use std::sync::Arc;

use iqsim_geo::trajectory::{Ground, GroundSurface};
use iqsim_geo::{GeoError, Geoid, WGS84_A_M, WGS84_F};

use crate::cache::{CacheStats, TileCache};
use crate::error::TerrainError;
use crate::geotiff::VerticalDatum;
use crate::grid::PostGrid;
use crate::index::SelectedTile;

const DEG: f64 = core::f64::consts::PI / 180.0;

/// Meridian (M) and prime-vertical (N) radii of curvature at latitude φ, metres.
pub fn radii(lat_rad: f64) -> (f64, f64) {
    let e2 = WGS84_F * (2.0 - WGS84_F);
    let s = libm::sin(lat_rad);
    let w = libm::sqrt(1.0 - e2 * (s * s));
    (WGS84_A_M * (1.0 - e2) / (w * w * w), WGS84_A_M / w)
}

/// A bilinear elevation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Elevation {
    /// Height in the tile's own vertical datum, metres.
    pub native_m: f64,
    /// Height above the WGS84 ellipsoid, metres.
    pub ellipsoid_m: f64,
    /// The tile's vertical datum.
    pub datum: VerticalDatum,
    /// The tile it came from (selection priority index).
    pub tile: usize,
}

/// The result of an elevation lookup.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Sample {
    /// A height.
    Height(Elevation),
    /// Inside a tile, but a post of the cell is void.
    Void,
    /// Outside every selected tile.
    Outside,
}

impl Sample {
    /// The ellipsoid height, if any.
    pub fn ellipsoid_m(&self) -> Option<f64> {
        match self {
            Self::Height(e) => Some(e.ellipsoid_m),
            _ => None,
        }
    }
}

/// One profile sample.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProfilePoint {
    /// Fraction of the path angle from the start (0 to 1).
    pub fraction: f64,
    /// Distance from the start along the ellipsoid surface, metres.
    pub distance_m: f64,
    /// Latitude, degrees.
    pub lat_deg: f64,
    /// Longitude, degrees.
    pub lon_deg: f64,
    /// The bilinear elevation there.
    pub sample: Sample,
}

/// A terrain profile between two points.
///
/// Sampling (documented, deterministic): with unit normals n_a and n_b and the angle θ
/// between them, the path is the slerp n(f) = (sin((1−f)θ) n_a + sin(fθ) n_b)/sin θ,
/// a normal section of the ellipsoid within 10⁻³ of the geodesic for ranges of a few
/// hundred kilometres. Samples sit at f = k/(K−1), k = 0…K−1, with
/// K = max(2, ⌈θ·R/step⌉ + 1), R = a/√(1−e²) the polar radius of curvature (the
/// largest normal-section radius on the ellipsoid), so both endpoints are included and
/// every chord is at most `step`. At most [`MAX_PROFILE_POINTS`] points. The step defaults to
/// [`Terrain::resolution_m`], the finest post spacing of any selected tile, so every
/// cell crossed has at least one sample. `distance_m` accumulates the chords between consecutive
/// samples on the ellipsoid surface (h = 0).
#[derive(Clone, Debug, PartialEq)]
pub struct Profile {
    /// The step used, metres.
    pub step_m: f64,
    /// Samples, start to end.
    pub points: Vec<ProfilePoint>,
}

impl Profile {
    /// Path length along the ellipsoid surface, metres.
    pub fn length_m(&self) -> f64 {
        self.points.last().map_or(0.0, |p| p.distance_m)
    }
}

/// The selected tiles, their cache and the run's geoid.
pub struct Terrain {
    tiles: Vec<SelectedTile>,
    /// Whole-degree cell → tiles touching it, in priority order.
    cells: BTreeMap<(i32, i32), Vec<usize>>,
    cache: TileCache,
    geoid: Geoid,
}

impl std::fmt::Debug for Terrain {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Terrain")
            .field("tiles", &self.tiles.len())
            .field("cache_limit_bytes", &self.cache.limit_bytes())
            .finish()
    }
}

fn floor_i32(x: f64) -> i32 {
    libm::floor(x) as i32
}

/// The tolerance of tile edges, degrees ([`crate::TileInfo::contains`]'s).
const EDGE_EPS_DEG: f64 = 1.0e-9;

/// The most points one profile may have (2²⁴).
pub const MAX_PROFILE_POINTS: usize = 1 << 24;

impl Terrain {
    /// Terrain over `tiles` (in any order; they are sorted by priority), caching at
    /// most `cache_bytes` of decoded posts, with MSL heights converted by `geoid`.
    pub fn new(mut tiles: Vec<SelectedTile>, cache_bytes: u64, geoid: Geoid) -> Self {
        tiles.sort_by(|a, b| {
            a.info
                .dlat_deg
                .total_cmp(&b.info.dlat_deg)
                .then(a.info.dlon_deg.total_cmp(&b.info.dlon_deg))
                .then_with(|| a.info.rel_path.cmp(&b.info.rel_path))
        });
        let mut cells: BTreeMap<(i32, i32), Vec<usize>> = BTreeMap::new();
        for (i, t) in tiles.iter().enumerate() {
            let i0 = &t.info;
            for la in floor_i32(i0.south_deg)..=floor_i32(i0.north_deg()) {
                for lo in floor_i32(i0.west_deg)..=floor_i32(i0.east_deg()) {
                    cells.entry((la, lo)).or_default().push(i);
                }
            }
        }
        Self {
            tiles,
            cells,
            cache: TileCache::new(cache_bytes),
            geoid,
        }
    }

    /// The same terrain, consulting `check` before every tile load (lazy loads and
    /// reloads after eviction included).
    #[must_use]
    pub fn with_input_check(mut self, check: crate::cache::InputCheck) -> Self {
        self.cache = self.cache.with_check(check);
        self
    }

    /// The selected tiles in priority order.
    pub fn tiles(&self) -> &[SelectedTile] {
        &self.tiles
    }

    /// Cache counters.
    pub fn cache_stats(&self) -> CacheStats {
        self.cache.stats()
    }

    /// The finest post spacing of any selected tile, metres (latitude spacing, or the
    /// longitude spacing at the tile's centre latitude if smaller).
    pub fn resolution_m(&self) -> f64 {
        self.tiles
            .iter()
            .map(|t| {
                let i = &t.info;
                let mid = 0.5 * (i.south_deg + i.north_deg()) * DEG;
                let (m, n) = radii(mid);
                (i.dlat_deg * DEG * m).min(i.dlon_deg * DEG * n * libm::cos(mid))
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// The tile containing (lat, lon) degrees, by priority.
    pub fn locate(&self, lat_deg: f64, lon_deg: f64) -> Option<usize> {
        self.first_containing(lat_deg, lon_deg, |_| true)
            .map(|(i, _)| i)
    }

    /// The highest-priority tile that contains (lat, lon) degrees and passes `accept`,
    /// with the longitude in that tile's frame. Every whole-degree bucket within the
    /// edge tolerance is searched (a point on a whole degree may arrive as
    /// 29.999999999999996° after a radian round trip), and across the antimeridian
    /// both representations (λ and λ ∓ 360°).
    fn first_containing(
        &self,
        lat_deg: f64,
        lon_deg: f64,
        accept: impl Fn(usize) -> bool,
    ) -> Option<(usize, f64)> {
        if !(lat_deg.is_finite() && lon_deg.is_finite()) {
            return None;
        }
        let mut best: Option<(usize, f64)> = None;
        for lon in [lon_deg, lon_deg - 360.0, lon_deg + 360.0] {
            if !(-180.0 - EDGE_EPS_DEG..=180.0 + EDGE_EPS_DEG).contains(&lon) {
                continue;
            }
            let las = [
                floor_i32(lat_deg - EDGE_EPS_DEG),
                floor_i32(lat_deg + EDGE_EPS_DEG),
            ];
            let los = [floor_i32(lon - EDGE_EPS_DEG), floor_i32(lon + EDGE_EPS_DEG)];
            for (ia, &la) in las.iter().enumerate() {
                for (io, &lo) in los.iter().enumerate() {
                    if (ia == 1 && la == las[0]) || (io == 1 && lo == los[0]) {
                        continue;
                    }
                    let Some(cands) = self.cells.get(&(la, lo)) else {
                        continue;
                    };
                    // Candidates are in priority order: the first that fits is this
                    // bucket's best.
                    if let Some(&i) = cands.iter().find(|&&i| {
                        best.is_none_or(|(b, _)| i < b)
                            && self.tiles[i].info.contains(lat_deg, lon)
                            && accept(i)
                    }) {
                        best = Some((i, lon));
                    }
                }
            }
        }
        best
    }

    /// Whether (lat, lon) degrees is inside a selected tile (no tile is loaded).
    pub fn covers(&self, lat_deg: f64, lon_deg: f64) -> bool {
        self.locate(lat_deg, lon_deg).is_some()
    }

    pub(crate) fn grid(&self, i: usize) -> Result<Arc<PostGrid>, TerrainError> {
        self.cache.get(i, &self.tiles[i])
    }

    pub(crate) fn geoid_m(
        &self,
        i: usize,
        lat_deg: f64,
        lon_deg: f64,
    ) -> Result<f64, TerrainError> {
        match self.tiles[i].vertical {
            VerticalDatum::Ellipsoid => Ok(0.0),
            VerticalDatum::Msl => self
                .geoid
                .height_m(lat_deg * DEG, lon_deg * DEG)
                .map_err(|e| TerrainError::NoData(format!("geoid: {e}"))),
        }
    }

    /// The bilinear elevation at (lat, lon) degrees.
    pub fn elevation(&self, lat_deg: f64, lon_deg: f64) -> Result<Sample, TerrainError> {
        let Some((i, lon_deg)) = self.first_containing(lat_deg, lon_deg, |_| true) else {
            return Ok(Sample::Outside);
        };
        let g = self.grid(i)?;
        let (r0, ty) = cell(lat_deg, g.south_deg, g.dlat_deg, g.rows);
        let (c0, tx) = cell(lon_deg, g.west_deg, g.dlon_deg, g.cols);
        let p = |r: usize, c: usize| g.post(r, c).map(f64::from);
        let (Some(v00), Some(v01), Some(v10), Some(v11)) =
            (p(r0, c0), p(r0, c0 + 1), p(r0 + 1, c0), p(r0 + 1, c0 + 1))
        else {
            return Ok(Sample::Void);
        };
        let a = (1.0 - tx) * v00 + tx * v01;
        let b = (1.0 - tx) * v10 + tx * v11;
        let native = (1.0 - ty) * a + ty * b;
        Ok(Sample::Height(Elevation {
            native_m: native,
            ellipsoid_m: native + self.geoid_m(i, lat_deg, lon_deg)?,
            datum: self.tiles[i].vertical,
            tile: i,
        }))
    }

    /// A stencil post (`r`, `c` may be one beyond the tile): the tile's own, a
    /// neighbour's on the same lattice, or `None` (to extrapolate). A void post is an
    /// error.
    fn stencil_post(
        &self,
        i: usize,
        g: &PostGrid,
        r: isize,
        c: isize,
    ) -> Result<Option<f64>, TerrainError> {
        let void = |lat: f64, lon: f64| {
            TerrainError::NoData(format!("void terrain post at {lat:.6}°, {lon:.6}°"))
        };
        let lat = g.south_deg + r as f64 * g.dlat_deg;
        let lon = g.west_deg + c as f64 * g.dlon_deg;
        if r >= 0 && c >= 0 && (r as usize) < g.rows && (c as usize) < g.cols {
            return g
                .post(r as usize, c as usize)
                .map(|v| Some(f64::from(v)))
                .ok_or_else(|| void(lat, lon));
        }
        // A neighbour on the same lattice (possibly across the antimeridian), by
        // priority.
        let on_lattice = |j: usize, lon: f64| {
            let t = &self.tiles[j].info;
            let fr = (lat - t.south_deg) / t.dlat_deg;
            let fc = (lon - t.west_deg) / t.dlon_deg;
            let (rr, cc) = (libm::round(fr), libm::round(fc));
            ((fr - rr).abs() <= 1.0e-6 && (fc - cc).abs() <= 1.0e-6).then_some((rr, cc))
        };
        let found = self.first_containing(lat, lon, |j| {
            let t = &self.tiles[j].info;
            j != i
                && t.dlat_deg == g.dlat_deg
                && t.dlon_deg == g.dlon_deg
                && self.tiles[j].vertical == self.tiles[i].vertical
                && [lon, lon - 360.0, lon + 360.0]
                    .into_iter()
                    .any(|l| t.contains(lat, l) && on_lattice(j, l).is_some())
        });
        let Some((j, lon_j)) = found else {
            return Ok(None);
        };
        // (A global tile holds both ±180° representations; take the one on its lattice.)
        let Some((rr, cc)) = [lon_j, lon_j - 360.0, lon_j + 360.0]
            .into_iter()
            .find(|&l| self.tiles[j].info.contains(lat, l))
            .and_then(|l| on_lattice(j, l))
        else {
            return Ok(None);
        };
        let gj = self.grid(j)?;
        gj.post(rr.max(0.0) as usize, cc.max(0.0) as usize)
            .map(|v| Some(f64::from(v)))
            .ok_or_else(|| void(lat, lon))
    }

    /// The bicubic ground surface at (lat, lon) degrees: ellipsoid height and its
    /// derivatives per metre north and east. Outside every tile, or with a void post in
    /// the stencil, it is [`TerrainError::NoData`].
    pub fn surface(&self, lat_deg: f64, lon_deg: f64) -> Result<GroundSurface, TerrainError> {
        let Some((i, lon_deg)) = self.first_containing(lat_deg, lon_deg, |_| true) else {
            return Err(TerrainError::NoData(format!(
                "no selected terrain tile covers {lat_deg:.6}°, {lon_deg:.6}°"
            )));
        };
        let g = self.grid(i)?;
        let (r0, v) = cell(lat_deg, g.south_deg, g.dlat_deg, g.rows);
        let (c0, u) = cell(lon_deg, g.west_deg, g.dlon_deg, g.cols);
        let mut p = [[None; 4]; 4];
        for (a, row) in p.iter_mut().enumerate() {
            for (b, x) in row.iter_mut().enumerate() {
                *x = self.stencil_post(
                    i,
                    &g,
                    r0 as isize + a as isize - 1,
                    c0 as isize + b as isize - 1,
                )?;
            }
        }
        // Linear extrapolation where no neighbour supplied a post: along each row
        // first, then along each column.
        let fill = |q: &mut [Option<f64>; 4]| {
            if let (Some(x1), Some(x2)) = (q[1], q[2]) {
                if q[0].is_none() {
                    q[0] = Some(2.0 * x1 - x2);
                }
                if q[3].is_none() {
                    q[3] = Some(2.0 * x2 - x1);
                }
            }
        };
        for row in p.iter_mut() {
            fill(row);
        }
        #[allow(clippy::needless_range_loop)] // b selects a column across four rows
        for b in 0..4 {
            let mut col = [p[0][b], p[1][b], p[2][b], p[3][b]];
            fill(&mut col);
            for a in 0..4 {
                p[a][b] = col[a];
            }
        }
        let mut q = [[0.0; 4]; 4];
        for (qa, pa) in q.iter_mut().zip(&p) {
            for (x, y) in qa.iter_mut().zip(pa) {
                *x = y.ok_or_else(|| {
                    TerrainError::NoData(format!(
                        "incomplete terrain stencil at {lat_deg:.6}°, {lon_deg:.6}°"
                    ))
                })?;
            }
        }
        let (wv, dv, ddv) = catmull_rom(v);
        let (wu, du, ddu) = catmull_rom(u);
        let mut f = [0.0; 6]; // f, fu, fv, fuu, fuv, fvv
        #[allow(clippy::needless_range_loop)] // a and b index four weight arrays each
        for a in 0..4 {
            for b in 0..4 {
                let x = q[a][b];
                f[0] += wv[a] * wu[b] * x;
                f[1] += wv[a] * du[b] * x;
                f[2] += dv[a] * wu[b] * x;
                f[3] += wv[a] * ddu[b] * x;
                f[4] += dv[a] * du[b] * x;
                f[5] += ddv[a] * wu[b] * x;
            }
        }
        let h = f[0] + self.geoid_m(i, lat_deg, lon_deg)?;
        let lat = lat_deg * DEG;
        let (m, n) = radii(lat);
        let sn = g.dlat_deg * DEG * (m + h);
        let se = g.dlon_deg * DEG * ((n + h) * libm::cos(lat));
        Ok(GroundSurface {
            height_m: h,
            d_north: f[2] / sn,
            d_east: f[1] / se,
            d_north_north: f[5] / (sn * sn),
            d_north_east: f[4] / (sn * se),
            d_east_east: f[3] / (se * se),
        })
    }

    /// The profile from (lat, lon) `a` to `b`, degrees, at most `step_m` apart (default:
    /// [`resolution_m`](Self::resolution_m)). See [`Profile`].
    pub fn profile(
        &self,
        a: (f64, f64),
        b: (f64, f64),
        step_m: Option<f64>,
    ) -> Result<Profile, TerrainError> {
        let step = step_m.unwrap_or_else(|| self.resolution_m());
        let points = sample_path(a, b, step)?
            .into_iter()
            .map(|p| {
                Ok(ProfilePoint {
                    fraction: p.fraction,
                    distance_m: p.distance_m,
                    lat_deg: p.lat_deg,
                    lon_deg: p.lon_deg,
                    sample: self.elevation(p.lat_deg, p.lon_deg)?,
                })
            })
            .collect::<Result<Vec<_>, TerrainError>>()?;
        Ok(Profile {
            step_m: step,
            points,
        })
    }
}

/// A point of the sampled path between two points, without elevation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct PathPoint {
    pub fraction: f64,
    pub distance_m: f64,
    pub lat_deg: f64,
    pub lon_deg: f64,
}

/// The unit ellipsoid normal at geodetic (lat, lon) degrees.
pub(crate) fn unit_normal((la, lo): (f64, f64)) -> [f64; 3] {
    let (sp, cp) = libm::sincos(la * DEG);
    let (sl, cl) = libm::sincos(lo * DEG);
    [cp * cl, cp * sl, sp]
}

/// The documented slerp sampling of [`Profile`] from `a` to `b` (degrees), at most
/// `step` metres apart, without elevations. Shared by [`Terrain::profile`] and the
/// smooth-Earth line of sight ([`crate::los`]).
pub(crate) fn sample_path(
    a: (f64, f64),
    b: (f64, f64),
    step: f64,
) -> Result<Vec<PathPoint>, TerrainError> {
    if !(step.is_finite() && step > 0.0) {
        return Err(TerrainError::Index(format!(
            "profile step {step} m must be positive"
        )));
    }
    let (na, nb) = (unit_normal(a), unit_normal(b));
    let dot = na[0] * nb[0] + na[1] * nb[1] + na[2] * nb[2];
    let cross = [
        na[1] * nb[2] - na[2] * nb[1],
        na[2] * nb[0] - na[0] * nb[2],
        na[0] * nb[1] - na[1] * nb[0],
    ];
    let theta = libm::atan2(
        libm::sqrt(cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]),
        dot,
    );
    if theta > 3.0 {
        return Err(TerrainError::Index(
            "a profile between nearly antipodal points is undefined".to_owned(),
        ));
    }
    let e2 = WGS84_F * (2.0 - WGS84_F);
    // The polar radius of curvature a/√(1−e²) bounds every normal-section radius,
    // so an arc (and its chord) between normals Δθ apart is at most R_max·Δθ.
    let r_max = WGS84_A_M / libm::sqrt(1.0 - e2);
    let k = if theta < 1.0e-12 {
        2
    } else {
        let intervals = libm::ceil(theta * r_max / step);
        if intervals.is_nan() || intervals >= (MAX_PROFILE_POINTS - 1) as f64 {
            return Err(TerrainError::Index(format!(
                "a profile of {:.0} m at {step} m steps exceeds {MAX_PROFILE_POINTS} points",
                theta * r_max
            )));
        }
        (intervals as usize + 1).max(2)
    };
    let surface_point = |nv: [f64; 3]| {
        let w = libm::sqrt(1.0 - e2 * (nv[2] * nv[2]));
        let big_n = WGS84_A_M / w;
        [big_n * nv[0], big_n * nv[1], big_n * (1.0 - e2) * nv[2]]
    };
    let mut points = Vec::with_capacity(k);
    let mut prev: Option<[f64; 3]> = None;
    let mut dist = 0.0;
    for j in 0..k {
        let f = j as f64 / (k - 1) as f64;
        let nv = if theta < 1.0e-12 {
            na
        } else {
            let s = libm::sin(theta);
            let (wa, wb) = (libm::sin((1.0 - f) * theta) / s, libm::sin(f * theta) / s);
            let v = [
                wa * na[0] + wb * nb[0],
                wa * na[1] + wb * nb[1],
                wa * na[2] + wb * nb[2],
            ];
            let l = libm::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            [v[0] / l, v[1] / l, v[2] / l]
        };
        let (lat_deg, lon_deg) = if j == 0 {
            a
        } else if j == k - 1 {
            b
        } else {
            (
                libm::atan2(nv[2], libm::hypot(nv[0], nv[1])) / DEG,
                libm::atan2(nv[1], nv[0]) / DEG,
            )
        };
        let pt = surface_point(nv);
        if let Some(q) = prev {
            let d = [pt[0] - q[0], pt[1] - q[1], pt[2] - q[2]];
            dist += libm::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        }
        prev = Some(pt);
        points.push(PathPoint {
            fraction: f,
            distance_m: dist,
            lat_deg,
            lon_deg,
        });
    }
    Ok(points)
}

/// (first row/column of the cell, fraction within it) for coordinate `x`.
fn cell(x: f64, origin: f64, step: f64, n: usize) -> (usize, f64) {
    let f = (x - origin) / step;
    let i = libm::floor(f).clamp(0.0, (n - 2) as f64);
    let t = (f - i).clamp(0.0, 1.0);
    (i as usize, t)
}

/// Catmull-Rom weights at t and their first and second derivatives.
fn catmull_rom(t: f64) -> ([f64; 4], [f64; 4], [f64; 4]) {
    let (t2, t3) = (t * t, t * t * t);
    (
        [
            0.5 * (-t3 + 2.0 * t2 - t),
            0.5 * (3.0 * t3 - 5.0 * t2 + 2.0),
            0.5 * (-3.0 * t3 + 4.0 * t2 + t),
            0.5 * (t3 - t2),
        ],
        [
            0.5 * (-3.0 * t2 + 4.0 * t - 1.0),
            0.5 * (9.0 * t2 - 10.0 * t),
            0.5 * (-9.0 * t2 + 8.0 * t + 1.0),
            0.5 * (3.0 * t2 - 2.0 * t),
        ],
        [
            0.5 * (-6.0 * t + 4.0),
            0.5 * (18.0 * t - 10.0),
            0.5 * (-18.0 * t + 8.0),
            0.5 * (6.0 * t - 2.0),
        ],
    )
}

/// The terrain as the ground under ground platforms and AGL heights (contracts §25.6):
/// [`Terrain::surface`] in radians.
#[derive(Clone, Debug)]
pub struct TerrainGround {
    terrain: Arc<Terrain>,
}

impl TerrainGround {
    /// The ground of `terrain`.
    pub fn new(terrain: Arc<Terrain>) -> Self {
        Self { terrain }
    }

    /// The terrain.
    pub fn terrain(&self) -> &Arc<Terrain> {
        &self.terrain
    }
}

impl Ground for TerrainGround {
    fn height_m(&self, lat_rad: f64, lon_rad: f64) -> Result<f64, GeoError> {
        Ok(self.surface(lat_rad, lon_rad)?.height_m)
    }

    fn surface(&self, lat_rad: f64, lon_rad: f64) -> Result<GroundSurface, GeoError> {
        Ok(self.terrain.surface(lat_rad / DEG, lon_rad / DEG)?)
    }

    fn resolution_m(&self) -> Option<f64> {
        Some(self.terrain.resolution_m())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catmull_rom_partitions_unity_and_interpolates() {
        for t in [0.0, 0.25, 0.5, 0.9, 1.0] {
            let (w, d, dd) = catmull_rom(t);
            assert!((w.iter().sum::<f64>() - 1.0).abs() < 1e-15);
            assert!(d.iter().sum::<f64>().abs() < 1e-15);
            assert!(dd.iter().sum::<f64>().abs() < 1e-14);
            // Linear data is reproduced with slope 1.
            let lin: f64 = (0..4).map(|k| w[k] * k as f64).sum();
            let slope: f64 = (0..4).map(|k| d[k] * k as f64).sum();
            assert!((lin - (1.0 + t)).abs() < 1e-14 && (slope - 1.0).abs() < 1e-14);
        }
        assert_eq!(catmull_rom(0.0).0, [0.0, 1.0, 0.0, 0.0]);
        assert_eq!(catmull_rom(1.0).0, [0.0, 0.0, 1.0, 0.0]);
    }

    #[test]
    fn cells_clamp_to_the_last_cell() {
        assert_eq!(cell(1.0, 0.0, 0.25, 5), (3, 1.0));
        assert_eq!(cell(0.0, 0.0, 0.25, 5), (0, 0.0));
        let (i, t) = cell(0.3, 0.0, 0.25, 5);
        assert_eq!(i, 1);
        assert!((t - 0.2).abs() < 1e-12);
    }
}
