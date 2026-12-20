//! Terrain resolution, its manifest records and the run's ground (contracts §25).
//!
//! `[terrain] path` names a directory. Resolution indexes it (headers only), selects
//! the tiles overlapping `bounds` (all without), hashes every selected tile and records
//! each one, with its format, level, post spacing, extent and datums, in the resolved
//! scenario (`world.terrain`). Those records become `terrain_tile` assets. The tiles
//! load lazily through a cache that re-verifies each file's SHA-256 on every load
//! ([`iqsim_terrain::cache`]), so no byte that differs from the recorded identity is
//! ever used.
//!
//! Without `[terrain]` the run uses the smooth Earth: `world.terrain` records
//! `{model: "smooth_earth"}`, AGL heights are above the ellipsoid, and the manifest
//! carries [`SMOOTH_EARTH_WARNING`].

use std::path::Path;
use std::sync::Arc;

use iqsim_geo::Geoid;
use iqsim_geo::trajectory::{FlatGround, Ground};
use iqsim_scenario::{Scenario, VerticalDatumSpec};
use iqsim_terrain::{Bounds, SelectedTile, Terrain, TerrainGround, TileIndex, VerticalDatum};
use serde::Serialize;
use serde_json::json;

use crate::plan::{ResolveError, check_input};

/// The run-manifest warning when no terrain is loaded.
pub const SMOOTH_EARTH_WARNING: &str = "no terrain loaded: smooth Earth (AGL heights are above the WGS84 ellipsoid; no terrain under ground platforms)";

/// Default tile-cache limit, MiB.
pub const DEFAULT_CACHE_MIB: u64 = iqsim_terrain::DEFAULT_CACHE_BYTES >> 20;

/// One selected tile, by content and geometry. Its path is recorded too (like the
/// geoid's), so replay finds it.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedTile {
    /// Path relative to the terrain directory (`/`-separated); the asset's logical
    /// name is `terrain/<rel_path>`.
    pub rel_path: String,
    /// Absolute path it was read from.
    pub path: String,
    /// `dted0`, `dted1`, `dted2` or `geotiff`.
    pub format: String,
    /// File length, bytes.
    pub byte_len: u64,
    /// File SHA-256, hex.
    pub sha256: String,
    /// Post extent: southernmost row, degrees.
    pub south_deg: f64,
    /// Northernmost row, degrees.
    pub north_deg: f64,
    /// Westernmost column, degrees.
    pub west_deg: f64,
    /// Easternmost column, degrees.
    pub east_deg: f64,
    /// Latitude post spacing, arcseconds.
    pub lat_spacing_arcsec: f64,
    /// Longitude post spacing, arcseconds.
    pub lon_spacing_arcsec: f64,
    /// Rows (latitude posts).
    pub rows: usize,
    /// Columns (longitude posts).
    pub cols: usize,
    /// `msl` or `ellipsoid`.
    pub vertical_datum: String,
    /// Where the vertical datum comes from: `dsi:MSL`, `epsg:5773`, … or `scenario`.
    pub vertical_source: String,
    /// Horizontal CRS: `dsi:WGS84`, `epsg:4326`, `epsg:4979` or `wgs84`.
    pub horizontal_crs: String,
}

/// The run's terrain.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "model", rename_all = "snake_case")]
pub enum ResolvedTerrain {
    /// No `[terrain]`: the smooth Earth (the manifest warns).
    SmoothEarth,
    /// Tiles from a directory.
    Tiles {
        /// Absolute path of the terrain directory.
        path: String,
        /// Selection box `[south, north, west, east]`, degrees, if given.
        bounds: Option<[f64; 4]>,
        /// The scenario's vertical datum for GeoTIFFs that declare none, if given.
        default_vertical_datum: Option<String>,
        /// Tile-cache limit, MiB.
        cache_mib: u64,
        /// The formats present, sorted (`dted1`, `geotiff`, …).
        formats: Vec<String>,
        /// Finest post spacing of any tile, metres.
        resolution_m: f64,
        /// The selected tiles, sorted by relative path.
        tiles: Vec<ResolvedTile>,
    },
}

/// The ground under the run's ground platforms and AGL heights: the terrain surface,
/// or the ellipsoid without terrain. [`ResolvedTerrain`] identifies it, so equality
/// compares nothing.
#[derive(Clone, Debug)]
pub struct RunGround {
    ground: Arc<dyn Ground>,
    terrain: Option<Arc<Terrain>>,
}

impl PartialEq for RunGround {
    fn eq(&self, _other: &Self) -> bool {
        true
    }
}

impl Default for RunGround {
    fn default() -> Self {
        Self {
            ground: Arc::new(FlatGround::ELLIPSOID),
            terrain: None,
        }
    }
}

impl RunGround {
    /// The ground.
    pub fn ground(&self) -> &dyn Ground {
        &*self.ground
    }

    /// The terrain, when tiles are loaded.
    pub fn terrain(&self) -> Option<&Arc<Terrain>> {
        self.terrain.as_ref()
    }
}

/// Resolves `[terrain]`: the record, and the run's ground (which converts MSL tiles
/// with `geoid`).
pub fn resolve_terrain(
    scenario: &Scenario,
    base: &Path,
    geoid: &Geoid,
) -> Result<(ResolvedTerrain, RunGround), ResolveError> {
    let Some(spec) = &scenario.terrain else {
        return Ok((ResolvedTerrain::SmoothEarth, RunGround::default()));
    };
    let e = |m: String| ResolveError(format!("terrain: {m}"));
    let rel = Path::new(spec.path.get_ref());
    let dir = if rel.is_absolute() {
        rel.to_path_buf()
    } else {
        base.join(rel)
    };
    let dir = std::path::absolute(&dir).unwrap_or(dir);
    let guard = |p: &Path| check_input(p, "terrain").map_err(|e| e.0);
    let index = TileIndex::scan(&dir, &guard).map_err(|x| e(x.to_string()))?;
    let bounds = match &spec.bounds {
        None => None,
        Some(b) => Some(
            Bounds::new(
                b.south.get_ref().degrees(),
                b.north.get_ref().degrees(),
                b.west.get_ref().degrees(),
                b.east.get_ref().degrees(),
            )
            .map_err(|x| e(x.to_string()))?,
        ),
    };
    let default_vertical = spec.vertical_datum.as_ref().map(|v| match v.get_ref() {
        VerticalDatumSpec::Msl => VerticalDatum::Msl,
        VerticalDatumSpec::Ellipsoid => VerticalDatum::Ellipsoid,
    });
    let selected = index
        .select(bounds.as_ref(), default_vertical, &guard)
        .map_err(|x| e(x.to_string()))?;
    let cache_mib = spec
        .cache_mib
        .as_ref()
        .map_or(DEFAULT_CACHE_MIB, |c| *c.get_ref());
    let mut tiles: Vec<ResolvedTile> = selected.iter().map(resolved_tile).collect();
    tiles.sort_by(|a, b| a.rel_path.cmp(&b.rel_path));
    let mut formats: Vec<String> = tiles.iter().map(|t| t.format.clone()).collect();
    formats.sort();
    formats.dedup();
    let mut terrain = Terrain::new(selected, cache_mib << 20, geoid.clone());
    // Tiles load lazily, during the run and on any thread: they keep the resolution's
    // input guard (bundle replay reads only the bundle's files, contracts §22.4).
    if let Some(g) = crate::plan::current_input_guard() {
        terrain = terrain.with_input_check(g);
    }
    let terrain = Arc::new(terrain);
    let record = ResolvedTerrain::Tiles {
        path: dir.display().to_string(),
        bounds: bounds.map(|b| [b.south_deg, b.north_deg, b.west_deg, b.east_deg]),
        default_vertical_datum: default_vertical.map(|v| v.as_str().to_owned()),
        cache_mib,
        formats,
        resolution_m: terrain.resolution_m(),
        tiles,
    };
    let ground = RunGround {
        ground: Arc::new(TerrainGround::new(Arc::clone(&terrain))),
        terrain: Some(terrain),
    };
    Ok((record, ground))
}

fn resolved_tile(t: &SelectedTile) -> ResolvedTile {
    let i = &t.info;
    ResolvedTile {
        rel_path: i.rel_path.clone(),
        path: i.path.display().to_string(),
        format: i.format.as_str().to_owned(),
        byte_len: i.byte_len,
        sha256: hex::encode(t.sha256),
        south_deg: i.south_deg,
        north_deg: i.north_deg(),
        west_deg: i.west_deg,
        east_deg: i.east_deg(),
        lat_spacing_arcsec: i.lat_spacing_arcsec(),
        lon_spacing_arcsec: i.lon_spacing_arcsec(),
        rows: i.rows,
        cols: i.cols,
        vertical_datum: t.vertical.as_str().to_owned(),
        vertical_source: i
            .vertical_source
            .clone()
            .unwrap_or_else(|| "scenario".to_owned()),
        horizontal_crs: i.horizontal.clone(),
    }
}

/// The manifest metadata of a tile: geometry, level and datums (and the run's geoid
/// model for MSL tiles), canonical JSON.
pub fn tile_metadata(t: &ResolvedTile, geoid_model: &str) -> serde_json::Value {
    json!({
        "format": t.format,
        "south_deg": t.south_deg,
        "north_deg": t.north_deg,
        "west_deg": t.west_deg,
        "east_deg": t.east_deg,
        "lat_spacing_arcsec": t.lat_spacing_arcsec,
        "lon_spacing_arcsec": t.lon_spacing_arcsec,
        "rows": t.rows,
        "cols": t.cols,
        "vertical_datum": t.vertical_datum,
        "vertical_source": t.vertical_source,
        "horizontal_crs": t.horizontal_crs,
        "geoid": if t.vertical_datum == "msl" { geoid_model } else { "none" },
    })
}

impl ResolvedTerrain {
    /// Applies `f` to the directory and every tile path (relocated replay).
    pub(crate) fn map_input_paths(&mut self, f: &mut dyn FnMut(&str) -> String) {
        if let Self::Tiles { path, tiles, .. } = self {
            *path = f(path);
            for t in tiles {
                t.path = f(&t.path);
            }
        }
    }
}
