//! Single-bounce specular geometry in a common ECEF frame (contracts §26.3).
//!
//! Search a corridor of terrain facets along the sub-point path. At each slerp
//! sample (finest terrain spacing), search the containing cell and four cells
//! either side in each grid dimension, including cells of neighbouring tiles.
//! Split complete cells SW–NE and solve both planes exactly by imaging. This
//! finite domain can miss distant off-axis reflectors. Voids and gaps supply
//! no facets. With no terrain configured, solve on the WGS84 ellipsoid instead.
//!
//! The shortest visible path wins, with exact ties ordered by [reflector](Reflector).
//! Refraction k enters only the two [clearance] tests. All lengths and directions
//! are geometric, with no effective-radius correction or timing model.
//!
//! A [`Surface`] holds one selected reflector fixed, so the caller can re-solve the
//! same mirror in closed form without searching again (contracts §26.7).

use std::ops::Range;

use iqsim_geo::{Ecef, Geodetic, LocalNed, Vec3, WGS84_A_M, WGS84_F};

use crate::los::canonical;
use crate::terrain::{PathPoint, sample_path};
use crate::{LosParams, PostGrid, Terrain, TerrainError, TileInfo, clearance};

/// Identity of a reflecting surface within a fixed selection of terrain tiles.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Reflector {
    /// The single convex WGS84 surface when terrain is absent.
    SmoothEarth,
    /// A triangular facet, ordered by tile priority, row, column, then half.
    Facet {
        /// Index in [Terrain::tiles].
        tile: usize,
        /// South row of the cell, counting from zero.
        row: usize,
        /// West column of the cell, counting from zero.
        col: usize,
        /// False for SW–SE–NE, true for SW–NE–NW.
        northwest: bool,
    },
}

/// A visible reflected ray. Directions are unit vectors in the direction of travel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpecularPath {
    /// Stable identity independent of search order and terminal motion within a facet.
    pub reflector: Reflector,
    /// Bounce location, metres.
    pub point: Ecef,
    /// Outward unit surface normal in ECEF.
    pub normal: Vec3,
    /// ECEF direction from transmitter to bounce.
    pub incident: Vec3,
    /// ECEF direction from bounce to receiver.
    pub reflected: Vec3,
    /// Transmitter to bounce distance, metres.
    pub tx_leg_m: f64,
    /// Bounce to receiver distance, metres.
    pub rx_leg_m: f64,
}

impl SpecularPath {
    /// Total broken-ray distance, metres.
    pub fn length_m(&self) -> f64 {
        self.tx_leg_m + self.rx_leg_m
    }

    /// Compare two observations on the same terrain. Crossing a coplanar
    /// facet boundary preserves the mirror solution (normal difference at most
    /// 1e-9 and each point within 1 µm of the other's plane).
    pub fn same_solution(&self, other: &Self) -> bool {
        if self.reflector == other.reflector {
            return true;
        }
        let delta = self.point.vec() - other.point.vec();
        matches!(
            (self.reflector, other.reflector),
            (Reflector::Facet { .. }, Reflector::Facet { .. })
        ) && self.normal.distance(other.normal) <= 1e-9
            && delta.dot(self.normal).abs() <= 1e-6
            && delta.dot(other.normal).abs() <= 1e-6
    }

    fn reverse(self) -> Self {
        Self {
            incident: -self.reflected,
            reflected: -self.incident,
            tx_leg_m: self.rx_leg_m,
            rx_leg_m: self.tx_leg_m,
            ..self
        }
    }
}

// Positive signed height is required on both sides of the bounce. Allow
// nanometre-scale rounding in ECEF differences at the surface.
const EPS_M: f64 = 1e-8;

fn ray(
    a: Vec3,
    b: Vec3,
    point: Vec3,
    normal: Vec3,
    reflector: Reflector,
) -> Result<SpecularPath, TerrainError> {
    let incident = (point - a).normalized();
    let reflected = (b - point).normalized();
    let mirror = incident - normal * (2.0 * normal.dot(incident));
    if !(incident.dot(normal) < 0.0
        && reflected.dot(normal) > 0.0
        && mirror.distance(reflected) <= 1e-8)
    {
        return Err(TerrainError::Numerical(format!(
            "specular ray failed the reflection law at {reflector:?}"
        )));
    }
    Ok(SpecularPath {
        reflector,
        point: Ecef::from_vec(point),
        normal,
        incident,
        reflected,
        tx_leg_m: a.distance(point),
        rx_leg_m: b.distance(point),
    })
}

/// Find the shortest visible specular path in the module's search domain.
/// Supply both phase centres in the same ECEF frame. The caller owns light time.
///
/// Returns `Ok(None)` when there is no front-facing, visible solution.
/// Invalid inputs give [TerrainError::Query], domain limits [TerrainError::Index]
/// and failed geometry [TerrainError::Numerical]. Tile and verification errors
/// propagate unchanged.
pub fn specular_path(
    terrain: Option<&Terrain>,
    tx: Ecef,
    rx: Ecef,
    params: &LosParams,
) -> Result<Option<SpecularPath>, TerrainError> {
    params.validate()?;
    let swapped = canonical(tx, rx).is_gt();
    let (a, b) = if swapped { (rx, tx) } else { (tx, rx) };
    let geo = |p: Ecef| {
        p.to_geodetic()
            .map_err(|e| TerrainError::Query(format!("phase centre at {p:?}: {e}")))
    };
    let (ga, gb) = (geo(a)?, geo(b)?);
    let mut best: Option<SpecularPath> = None;
    let mut consider = |path: SpecularPath| -> Result<(), TerrainError> {
        if best
            .is_some_and(|old| (old.length_m(), old.reflector) <= (path.length_m(), path.reflector))
        {
            return Ok(());
        }
        if clearance(terrain, a, path.point, params)?.visible
            && clearance(terrain, path.point, b, params)?.visible
        {
            best = Some(path);
        }
        Ok(())
    };
    if let Some(t) = terrain {
        let samples = sample_path(
            (ga.lat_deg(), ga.lon_deg()),
            (gb.lat_deg(), gb.lon_deg()),
            t.resolution_m(),
        )?;
        search(t, &samples, a.vec(), b.vec(), consider)?;
    } else if let Some(path) = smooth(a.vec(), b.vec())? {
        consider(path)?;
    }
    Ok(if swapped {
        best.map(SpecularPath::reverse)
    } else {
        best
    })
}

// At a specular point P the weighted mean Q=(1-t)A+tB lies on the
// outward normal, with (1-t)h_A = t h_B for the two signed heights
// over the tangent plane at P. Conversely, projecting Q onto the ellipsoid
// and balancing the heights makes the tangential ray components cancel.
// Any front-facing solution minimizes the convex sum of distances over the
// solid ellipsoid, so there is only one when AB misses the solid.
fn smooth(a: Vec3, b: Vec3) -> Result<Option<SpecularPath>, TerrainError> {
    // A supporting plane cannot have both endpoints strictly above it if
    // the segment touches the solid. Test in coordinates scaled to a sphere.
    let scale = |p: Vec3| Vec3::new(p.x, p.y, p.z / (1.0 - WGS84_F));
    let start = scale(a);
    let d = scale(b) - start;
    let t = if d.dot(d) == 0.0 {
        0.0
    } else {
        (-start.dot(d) / d.dot(d)).clamp(0.0, 1.0)
    };
    if (start + d * t).norm() <= WGS84_A_M + EPS_M {
        return Ok(None);
    }
    let (mut lo, mut hi) = (0.0, 1.0);
    let length = a.distance(b);
    for _ in 0..100 {
        let t = (lo + hi) * 0.5;
        let q = if t <= 0.5 {
            a + (b - a) * t
        } else {
            b + (a - b) * (1.0 - t)
        };
        let g = Ecef::from_vec(q)
            .to_geodetic()
            .map_err(|e| TerrainError::Numerical(e.to_string()))?;
        let frame = LocalNed::new(Geodetic { h_m: 0.0, ..g });
        let p = frame.origin().vec();
        let n = frame.vector_to_ecef(-Vec3::Z);
        let ha = (a - p).dot(n);
        let hb = (b - p).dot(n);
        let imbalance = (1.0 - t) * ha - t * hb;
        let tol = EPS_M * (a.distance(p).min(b.distance(p)) * 0.1).min(1.0);
        if imbalance == 0.0 || (hi - lo) * length <= tol || t == lo || t == hi {
            return ray(a, b, p, n, Reflector::SmoothEarth).map(Some);
        }
        if imbalance > 0.0 {
            lo = t;
        } else {
            hi = t;
        }
    }
    Err(TerrainError::Numerical(
        "smooth Earth bounce did not converge in 100 steps".into(),
    ))
}

// Extend each tile's lattice beyond its edges before clipping the search
// window. This also finds tiles close to, but never crossed by, the baseline.
fn window(x: f64, origin: f64, step: f64, count: usize) -> Range<usize> {
    let i = libm::floor((x - origin) / step);
    let clip = |j: f64| j.clamp(0.0, (count - 1) as f64) as usize;
    clip(i - 4.0)..clip(i + 5.0)
}

// The distinct corridor cells, as disjoint column ranges per row in ascending
// (row, column) order: the cell set and order of a sorted set of (row, col) pairs,
// built from one range per sample row instead of one insertion per cell.
fn corridor(
    info: &TileInfo,
    samples: &[PathPoint],
    budget: &mut usize,
) -> Result<Vec<(usize, Range<usize>)>, TerrainError> {
    let mut spans: Vec<(usize, usize, usize)> = Vec::new();
    for p in samples {
        let rows = window(p.lat_deg, info.south_deg, info.dlat_deg, info.rows);
        if rows.is_empty() {
            continue;
        }
        for lon in [p.lon_deg, p.lon_deg - 360.0, p.lon_deg + 360.0] {
            let cols = window(lon, info.west_deg, info.dlon_deg, info.cols);
            if cols.is_empty() {
                continue;
            }
            for row in rows.clone() {
                spans.push((row, cols.start, cols.end));
            }
        }
    }
    spans.sort_unstable();
    let mut merged: Vec<(usize, Range<usize>)> = Vec::new();
    for (row, lo, hi) in spans {
        match merged.last_mut() {
            Some((r, cols)) if *r == row && lo <= cols.end => cols.end = cols.end.max(hi),
            _ => merged.push((row, lo..hi)),
        }
    }
    let cells: usize = merged.iter().map(|(_, c)| c.len()).sum();
    *budget = budget
        .checked_sub(cells)
        .ok_or_else(|| TerrainError::Index("specular corridor exceeds 2^20 cells".into()))?;
    Ok(merged)
}

// Lazily converted posts of one grid row over the columns `lo..`.
struct PostRow {
    row: usize,
    lo: usize,
    posts: Vec<Option<Option<Vec3>>>,
}

impl PostRow {
    fn new(row: usize, cols: Range<usize>) -> Self {
        Self {
            row,
            lo: cols.start,
            posts: vec![None; cols.len()],
        }
    }

    // Take the already converted posts of the same row over the overlapping columns.
    fn seed(&mut self, other: &Self) {
        let lo = self.lo.max(other.lo);
        let hi = (self.lo + self.posts.len()).min(other.lo + other.posts.len());
        for col in lo..hi {
            self.posts[col - self.lo] = other.posts[col - other.lo];
        }
    }

    fn get(
        &mut self,
        t: &Terrain,
        tile: usize,
        g: &PostGrid,
        col: usize,
    ) -> Result<Option<Vec3>, TerrainError> {
        let slot = &mut self.posts[col - self.lo];
        if let Some(v) = *slot {
            return Ok(v);
        }
        let v = post(t, tile, g, self.row, col)?;
        *slot = Some(v);
        Ok(v)
    }
}

// Posts within this many degrees of ±90° sit on the pole: a pole row computed as
// south + r·dlat can miss ±90° by a few ulps either way (the tile edge tolerance).
const POLE_EPS_DEG: f64 = 1.0e-9;

// ECEF position of one post, or None for a void. The geoid N is added at MSL posts.
// Polar posts snap to ±90° and longitude 0, so a latitude a few ulps past or short
// of the pole never flips cos(φ) negative or leaves a sliver between columns.
fn post(
    t: &Terrain,
    tile: usize,
    g: &PostGrid,
    r: usize,
    c: usize,
) -> Result<Option<Vec3>, TerrainError> {
    let Some(h) = g.post(r, c) else {
        return Ok(None);
    };
    let lat = g.south_deg + r as f64 * g.dlat_deg;
    let (lat, lon) = if lat >= 90.0 - POLE_EPS_DEG {
        (90.0, 0.0)
    } else if lat <= -90.0 + POLE_EPS_DEG {
        (-90.0, 0.0)
    } else {
        (lat, g.west_deg + c as f64 * g.dlon_deg)
    };
    let height = f64::from(h) + t.geoid_m(tile, lat, lon)?;
    Ok(Some(Ecef::from_geodetic(lat, lon, height).vec()))
}

// At ±90° one latitude edge of the cell collapses to the pole, leaving one
// spherical-cap triangle; the other SW–NE half has two vertices at the pole.
fn polar_collapsed(g: &PostGrid, row: usize, northwest: bool) -> bool {
    if northwest {
        g.south_deg + (row + 1) as f64 * g.dlat_deg >= 90.0 - POLE_EPS_DEG
    } else {
        g.south_deg + row as f64 * g.dlat_deg <= -90.0 + POLE_EPS_DEG
    }
}

// Corners SW, SE, NE, NW of one cell, or None when any post is void.
fn corners(
    t: &Terrain,
    tile: usize,
    g: &PostGrid,
    row: usize,
    col: usize,
) -> Result<Option<[Vec3; 4]>, TerrainError> {
    let mut points = [Vec3::ZERO; 4];
    for (point, (r, c)) in points.iter_mut().zip([
        (row, col),
        (row, col + 1),
        (row + 1, col + 1),
        (row + 1, col),
    ]) {
        let Some(v) = post(t, tile, g, r, c)? else {
            return Ok(None);
        };
        *point = v;
    }
    Ok(Some(points))
}

fn search(
    terrain: &Terrain,
    samples: &[PathPoint],
    a: Vec3,
    b: Vec3,
    mut consider: impl FnMut(SpecularPath) -> Result<(), TerrainError>,
) -> Result<(), TerrainError> {
    let mut budget = 1 << 20;
    for (tile, selected) in terrain.tiles().iter().enumerate() {
        let cells = corridor(&selected.info, samples, &mut budget)?;
        if cells.is_empty() {
            continue;
        }
        let grid = terrain.grid(tile)?;
        // Neighbouring cells share posts: convert each once per search, with exactly
        // the values of an uncached conversion. Rows arrive in ascending order, so
        // the upper posts of one row are the lower posts of the next.
        let mut lower: Option<PostRow> = None;
        for (row, cols) in cells {
            let span = cols.start..cols.end + 1;
            let mut below = PostRow::new(row, span.clone());
            if let Some(prev) = lower.take().filter(|r| r.row == row) {
                below.seed(&prev);
            }
            let mut above = PostRow::new(row + 1, span);
            for col in cols {
                let quad = [
                    below.get(terrain, tile, &grid, col)?,
                    below.get(terrain, tile, &grid, col + 1)?,
                    above.get(terrain, tile, &grid, col + 1)?,
                    above.get(terrain, tile, &grid, col)?,
                ];
                let [Some(sw), Some(se), Some(ne), Some(nw)] = quad else {
                    continue;
                };
                for (northwest, triangle) in [(false, [sw, se, ne]), (true, [sw, ne, nw])] {
                    if polar_collapsed(&grid, row, northwest) {
                        continue;
                    }
                    let id = Reflector::Facet {
                        tile,
                        row,
                        col,
                        northwest,
                    };
                    if let Some(path) = facet(a, b, triangle, id, true)?
                        && located(terrain, &path, tile)?
                    {
                        consider(path)?;
                    }
                }
            }
            lower = Some(above);
        }
    }
    Ok(())
}

// A coarser tile must not supply a second surface below the selected one, even
// when the latter has a void.
fn located(terrain: &Terrain, path: &SpecularPath, tile: usize) -> Result<bool, TerrainError> {
    let g = path
        .point
        .to_geodetic()
        .map_err(|e| TerrainError::Numerical(e.to_string()))?;
    Ok(terrain.locate(g.lat_deg(), g.lon_deg()) == Some(tile))
}

// Mirror solve on the plane of triangle [p, q, r]. With `bounded` the hit must lie
// inside the triangle; otherwise anywhere on its plane.
fn facet(
    a: Vec3,
    b: Vec3,
    [p, q, r]: [Vec3; 3],
    id: Reflector,
    bounded: bool,
) -> Result<Option<SpecularPath>, TerrainError> {
    let cross = (q - p).cross(r - p);
    let n = cross.normalized();
    // Compare against the outward ellipsoid normal direction (z scaled by 1/(1−f)²)
    // rather than geocentric p, which tilts up to 0.19° away from geodetic up.
    let one_minus_f = 1.0 - WGS84_F;
    let up = Vec3::new(p.x, p.y, p.z / (one_minus_f * one_minus_f));
    if !(cross.norm() > 0.0 && n.dot(up) > 0.0) {
        return Err(TerrainError::Numerical(format!(
            "degenerate or inverted {id:?}"
        )));
    }
    let ha = (a - p).dot(n);
    let hb = (b - p).dot(n);
    if ha <= EPS_M || hb <= EPS_M {
        return Ok(None);
    }
    // Intersect the line from the image of A to B with the plane.
    // Work relative to p to retain precision at the edges of small facets.
    let image = (a - p) - n * (2.0 * ha);
    let x = image + ((b - p) - image) * (ha / (ha + hb));
    let u = q - p;
    let v = r - p;
    if bounded {
        for (edge, offset) in [(u, x), (v - u, x - u), (-v, x - v)] {
            if n.dot(edge.cross(offset)) < -EPS_M * edge.norm() {
                return Ok(None);
            }
        }
    }
    ray(a, b, p + x, n, id).map(Some)
}

/// One reflector's surface, held fixed between terrain updates (contracts §26.7):
/// the plane of a facet, or the WGS84 ellipsoid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Surface {
    reflector: Reflector,
    // SW-first vertices in the order the search uses; None for the ellipsoid.
    triangle: Option<[Vec3; 3]>,
}

impl Surface {
    /// The surface of `reflector`, built exactly as the search builds it. A facet
    /// needs the terrain it came from; the smooth Earth needs none.
    ///
    /// A void corner, a tile index outside the selection or a facet without
    /// terrain gives [TerrainError::Query]. Tile errors propagate.
    pub fn new(terrain: Option<&Terrain>, reflector: Reflector) -> Result<Self, TerrainError> {
        let triangle = match reflector {
            Reflector::SmoothEarth => None,
            Reflector::Facet {
                tile,
                row,
                col,
                northwest,
            } => {
                let t = terrain
                    .ok_or_else(|| TerrainError::Query(format!("{reflector:?} needs terrain")))?;
                if tile >= t.tiles().len() {
                    return Err(TerrainError::Query(format!("no tile for {reflector:?}")));
                }
                let grid = t.grid(tile)?;
                if polar_collapsed(&grid, row, northwest) {
                    return Err(TerrainError::Query(format!(
                        "{reflector:?} collapses at the pole"
                    )));
                }
                let Some([sw, se, ne, nw]) = corners(t, tile, &grid, row, col)? else {
                    return Err(TerrainError::Query(format!(
                        "{reflector:?} has a void post"
                    )));
                };
                Some(if northwest {
                    [sw, ne, nw]
                } else {
                    [sw, se, ne]
                })
            }
        };
        Ok(Self {
            reflector,
            triangle,
        })
    }

    /// The reflector this surface belongs to.
    pub fn reflector(&self) -> Reflector {
        self.reflector
    }

    /// Solve the mirror on this surface for phase centres in its Earth-fixed frame,
    /// in canonical endpoint order like [specular_path], with no visibility test.
    /// A facet solves on its whole plane, or with `bounded` only inside its
    /// triangle. `Ok(None)` means no front-facing solution (or outside the triangle).
    /// [specular_path]'s geometry errors apply.
    pub fn reflect(
        &self,
        tx: Ecef,
        rx: Ecef,
        bounded: bool,
    ) -> Result<Option<SpecularPath>, TerrainError> {
        let swapped = canonical(tx, rx).is_gt();
        let (a, b) = if swapped { (rx, tx) } else { (tx, rx) };
        let path = match self.triangle {
            Some(triangle) => facet(a.vec(), b.vec(), triangle, self.reflector, bounded)?,
            None => smooth(a.vec(), b.vec())?,
        };
        Ok(if swapped {
            path.map(SpecularPath::reverse)
        } else {
            path
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::TileFormat;

    const ID: Reflector = Reflector::Facet {
        tile: 0,
        row: 0,
        col: 0,
        northwest: false,
    };

    #[test]
    fn front_face_and_triangle_edges() {
        let p = Vec3::X * WGS84_A_M;
        let tri = [p, p + Vec3::Y, p + Vec3::Z];
        for (y, z, inside) in [
            (0.0, 0.0, true),
            (0.25, 0.75, true),
            (0.25, 0.75001, false),
            (-0.1, 0.5, false),
            (0.1, -0.1, false),
        ] {
            let a = p + Vec3::new(2.0, y, z);
            let path = facet(a, a, tri, ID, true).unwrap();
            assert_eq!(path.is_some(), inside);
        }
        for h in [-1.0, 0.0] {
            assert_eq!(
                facet(p + Vec3::X * h, p + Vec3::X, tri, ID, true).unwrap(),
                None
            );
        }
        assert!(matches!(
            facet(p, p, [p; 3], ID, true),
            Err(TerrainError::Numerical(_))
        ));
    }

    // The corridor as one sorted-set insertion per cell, as before prompt 23h.
    fn corridor_by_cell(info: &TileInfo, samples: &[PathPoint]) -> Vec<(usize, usize)> {
        let mut cells = std::collections::BTreeSet::new();
        for p in samples {
            let rows = window(p.lat_deg, info.south_deg, info.dlat_deg, info.rows);
            for lon in [p.lon_deg, p.lon_deg - 360.0, p.lon_deg + 360.0] {
                for col in window(lon, info.west_deg, info.dlon_deg, info.cols) {
                    for row in rows.clone() {
                        cells.insert((row, col));
                    }
                }
            }
        }
        cells.into_iter().collect()
    }

    #[test]
    fn merged_corridor_has_the_cells_and_order_of_a_sorted_set() {
        let info = TileInfo {
            rel_path: "t".into(),
            path: "t".into(),
            byte_len: 0,
            format: TileFormat::GeoTiff,
            south_deg: -1.0,
            west_deg: 179.0,
            dlat_deg: 0.01,
            dlon_deg: 0.01,
            rows: 201,
            cols: 201,
            vertical: None,
            vertical_source: None,
            horizontal: String::new(),
            details: Vec::new(),
        };
        // Diagonal, reversed, wrapping across ±180° and partly off the tile.
        let paths: [((f64, f64), (f64, f64)); 4] = [
            ((-0.95, 179.05), (0.93, 180.9)),
            ((0.7, -179.2), (-0.4, 179.3)),
            ((-1.3, 179.5), (-0.6, 179.5)),
            ((0.2, 179.4), (0.2003, 179.4001)),
        ];
        for (a, b) in paths {
            let samples: Vec<PathPoint> = (0..=500)
                .map(|i| {
                    let f = i as f64 / 500.0;
                    let lon = a.1 + (b.1 - a.1) * f;
                    PathPoint {
                        fraction: f,
                        distance_m: 0.0,
                        lat_deg: a.0 + (b.0 - a.0) * f,
                        lon_deg: if lon > 180.0 { lon - 360.0 } else { lon },
                    }
                })
                .collect();
            let mut budget = 1 << 20;
            let merged = corridor(&info, &samples, &mut budget).unwrap();
            let cells: Vec<(usize, usize)> = merged
                .iter()
                .flat_map(|(row, cols)| cols.clone().map(move |col| (*row, col)))
                .collect();
            let reference = corridor_by_cell(&info, &samples);
            assert_eq!(cells, reference);
            assert_eq!((1 << 20) - budget, reference.len());
        }
        let mut tiny = 3;
        assert!(matches!(
            corridor(
                &info,
                &[PathPoint {
                    fraction: 0.0,
                    distance_m: 0.0,
                    lat_deg: 0.0,
                    lon_deg: 180.0
                }],
                &mut tiny
            ),
            Err(TerrainError::Index(_))
        ));
    }

    #[test]
    fn window_clips_at_tile_boundaries() {
        assert_eq!(window(-2.5, 0.0, 1.0, 10), 0..2);
        assert_eq!(window(5.2, 0.0, 1.0, 11), 1..10);
        assert_eq!(window(9.0, 0.0, 1.0, 10), 5..9);
        assert!(window(20.0, 0.0, 1.0, 10).is_empty());
    }
}
