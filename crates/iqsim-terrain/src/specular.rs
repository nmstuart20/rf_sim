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

use std::collections::BTreeSet;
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
    for _ in 0..80 {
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
        if imbalance == 0.0 || (hi - lo) * length <= EPS_M || t == lo || t == hi {
            return ray(a, b, p, n, Reflector::SmoothEarth).map(Some);
        }
        if imbalance > 0.0 {
            lo = t;
        } else {
            hi = t;
        }
    }
    Err(TerrainError::Numerical(
        "smooth Earth bounce did not converge in 80 steps".into(),
    ))
}

// Extend each tile's lattice beyond its edges before clipping the search
// window. This also finds tiles close to, but never crossed by, the baseline.
fn window(x: f64, origin: f64, step: f64, count: usize) -> Range<usize> {
    let i = libm::floor((x - origin) / step);
    let clip = |j: f64| j.clamp(0.0, (count - 1) as f64) as usize;
    clip(i - 4.0)..clip(i + 5.0)
}

fn corridor(
    info: &TileInfo,
    samples: &[PathPoint],
    budget: &mut usize,
) -> Result<BTreeSet<(usize, usize)>, TerrainError> {
    let mut cells = BTreeSet::new();
    for p in samples {
        let rows = window(p.lat_deg, info.south_deg, info.dlat_deg, info.rows);
        if rows.is_empty() {
            continue;
        }
        for lon in [p.lon_deg, p.lon_deg - 360.0, p.lon_deg + 360.0] {
            let cols = window(lon, info.west_deg, info.dlon_deg, info.cols);
            for col in cols {
                for row in rows.clone() {
                    if cells.insert((row, col)) {
                        *budget = budget.checked_sub(1).ok_or_else(|| {
                            TerrainError::Index("specular corridor exceeds 2^20 cells".into())
                        })?;
                    }
                }
            }
        }
    }
    Ok(cells)
}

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
        let Some(h) = g.post(r, c) else {
            return Ok(None);
        };
        let lat = g.south_deg + r as f64 * g.dlat_deg;
        let lon = g.west_deg + c as f64 * g.dlon_deg;
        let height = f64::from(h) + t.geoid_m(tile, lat, lon)?;
        *point = Ecef::from_geodetic(lat, lon, height).vec();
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
        for (row, col) in cells {
            let Some([sw, se, ne, nw]) = corners(terrain, tile, &grid, row, col)? else {
                continue;
            };
            for (northwest, triangle) in [(false, [sw, se, ne]), (true, [sw, ne, nw])] {
                let id = Reflector::Facet {
                    tile,
                    row,
                    col,
                    northwest,
                };
                if let Some(path) = facet(a, b, triangle, id)? {
                    let g = path
                        .point
                        .to_geodetic()
                        .map_err(|e| TerrainError::Numerical(e.to_string()))?;
                    // A coarser tile must not supply a second surface below
                    // the selected one, even when the latter has a void.
                    if terrain.locate(g.lat_deg(), g.lon_deg()) == Some(tile) {
                        consider(path)?;
                    }
                }
            }
        }
    }
    Ok(())
}

fn facet(
    a: Vec3,
    b: Vec3,
    [p, q, r]: [Vec3; 3],
    id: Reflector,
) -> Result<Option<SpecularPath>, TerrainError> {
    let cross = (q - p).cross(r - p);
    let n = cross.normalized();
    if !(cross.norm() > 0.0 && n.dot(p) > 0.0) {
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
    for (edge, offset) in [(u, x), (v - u, x - u), (-v, x - v)] {
        if n.dot(edge.cross(offset)) < -EPS_M * edge.norm() {
            return Ok(None);
        }
    }
    ray(a, b, p + x, n, id).map(Some)
}

#[cfg(test)]
mod tests {
    use super::*;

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
            let path = facet(a, a, tri, ID).unwrap();
            assert_eq!(path.is_some(), inside);
        }
        for h in [-1.0, 0.0] {
            assert_eq!(facet(p + Vec3::X * h, p + Vec3::X, tri, ID).unwrap(), None);
        }
        assert!(matches!(
            facet(p, p, [p; 3], ID),
            Err(TerrainError::Numerical(_))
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
