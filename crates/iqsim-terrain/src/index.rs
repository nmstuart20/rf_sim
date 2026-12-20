//! The tile index over a directory and tile selection (contracts §25.3).
//!
//! [`TileIndex::scan`] walks a directory tree in sorted order, recognises tiles by
//! extension (`.dt0`, `.dt1`, `.dt2`, `.tif`, `.tiff`, any case) and reads only their
//! headers. Other files are ignored; a recognised file that fails to parse is an
//! error, so a damaged tile can never silently vanish from a run. Symbolic links to
//! files are followed, links to directories are not.
//!
//! [`TileIndex::select`] keeps the tiles whose post extent overlaps the selection
//! bounds with positive area (all tiles without bounds), resolves each tile's vertical
//! datum and hashes each selected file ([`hash_file`]). The selection is what a run
//! uses and registers in its manifest; queries never reach an unselected tile.

use std::io::Read;
use std::path::{Path, PathBuf};

use sha2::{Digest, Sha256};

use crate::dted;
use crate::error::TerrainError;
use crate::geotiff::{self, VerticalDatum};

/// A tile file format.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum TileFormat {
    /// DTED of the given level.
    Dted {
        /// 0, 1 or 2.
        level: u8,
    },
    /// GeoTIFF.
    GeoTiff,
}

impl TileFormat {
    /// The manifest format string: `dted0`, `dted1`, `dted2` or `geotiff`.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Dted { level: 0 } => "dted0",
            Self::Dted { level: 1 } => "dted1",
            Self::Dted { .. } => "dted2",
            Self::GeoTiff => "geotiff",
        }
    }
}

/// A latitude/longitude box, degrees (south ≤ north, west ≤ east; no ±180° wrap).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    /// South edge.
    pub south_deg: f64,
    /// North edge.
    pub north_deg: f64,
    /// West edge.
    pub west_deg: f64,
    /// East edge.
    pub east_deg: f64,
}

impl Bounds {
    /// A checked box.
    pub fn new(
        south_deg: f64,
        north_deg: f64,
        west_deg: f64,
        east_deg: f64,
    ) -> Result<Self, TerrainError> {
        let ok = [south_deg, north_deg, west_deg, east_deg]
            .iter()
            .all(|v| v.is_finite())
            && (-90.0..=90.0).contains(&south_deg)
            && (-90.0..=90.0).contains(&north_deg)
            && (-180.0..=180.0).contains(&west_deg)
            && (-180.0..=180.0).contains(&east_deg)
            && south_deg < north_deg
            && west_deg < east_deg;
        if !ok {
            return Err(TerrainError::Index(format!(
                "bounds {south_deg}°..{north_deg}° N, {west_deg}°..{east_deg}° E must have south < north and west < east, within ±90° and ±180°"
            )));
        }
        Ok(Self {
            south_deg,
            north_deg,
            west_deg,
            east_deg,
        })
    }
}

/// One indexed tile: its identity and post geometry, from its header.
#[derive(Clone, Debug, PartialEq)]
pub struct TileInfo {
    /// Path relative to the indexed directory, `/`-separated.
    pub rel_path: String,
    /// Full path (the directory joined with `rel_path`).
    pub path: PathBuf,
    /// File length, bytes.
    pub byte_len: u64,
    /// Format.
    pub format: TileFormat,
    /// Latitude of the first post row, degrees.
    pub south_deg: f64,
    /// Longitude of the first post column, degrees.
    pub west_deg: f64,
    /// Row spacing, degrees.
    pub dlat_deg: f64,
    /// Column spacing, degrees.
    pub dlon_deg: f64,
    /// Rows.
    pub rows: usize,
    /// Columns.
    pub cols: usize,
    /// The vertical datum the file declares (DTED: always MSL).
    pub vertical: Option<VerticalDatum>,
    /// Where the vertical datum comes from: `dsi:MSL`, `dsi:E96`, `epsg:5773`, …
    pub vertical_source: Option<String>,
    /// Horizontal CRS: `dsi:WGS84` or `epsg:4326`, `epsg:4979`, `wgs84` (user-defined).
    pub horizontal: String,
    /// Format-specific details recorded in the manifest (sorted keys).
    pub details: Vec<(String, String)>,
}

impl TileInfo {
    /// Latitude of the last post row.
    pub fn north_deg(&self) -> f64 {
        self.south_deg + (self.rows - 1) as f64 * self.dlat_deg
    }

    /// Longitude of the last post column.
    pub fn east_deg(&self) -> f64 {
        self.west_deg + (self.cols - 1) as f64 * self.dlon_deg
    }

    /// Whether the post extent overlaps `b` with positive area.
    pub fn overlaps(&self, b: &Bounds) -> bool {
        self.south_deg < b.north_deg
            && b.south_deg < self.north_deg()
            && self.west_deg < b.east_deg
            && b.west_deg < self.east_deg()
    }

    /// Whether (lat, lon) degrees is inside the post extent (edges included, with a
    /// tolerance of 10⁻⁹°).
    pub fn contains(&self, lat_deg: f64, lon_deg: f64) -> bool {
        const EPS: f64 = 1.0e-9;
        lat_deg >= self.south_deg - EPS
            && lat_deg <= self.north_deg() + EPS
            && lon_deg >= self.west_deg - EPS
            && lon_deg <= self.east_deg() + EPS
    }

    /// Latitude post spacing, arcseconds.
    pub fn lat_spacing_arcsec(&self) -> f64 {
        self.dlat_deg * 3600.0
    }

    /// Longitude post spacing, arcseconds.
    pub fn lon_spacing_arcsec(&self) -> f64 {
        self.dlon_deg * 3600.0
    }
}

fn io(path: &Path, e: impl std::fmt::Display) -> TerrainError {
    TerrainError::Io(format!("{}: {e}", path.display()))
}

/// Reads a tile's header into a [`TileInfo`].
pub fn read_info(path: &Path, rel_path: &str) -> Result<TileInfo, TerrainError> {
    let file = std::fs::File::open(path).map_err(|e| io(path, e))?;
    let byte_len = file.metadata().map_err(|e| io(path, e))?.len();
    info_from(path, rel_path, byte_len, std::io::BufReader::new(file))
}

/// The header information of a tile whose bytes are in memory (the bytes that were
/// hashed): the same as [`read_info`] gives for an unchanged file.
pub fn info_from_bytes(
    path: &Path,
    rel_path: &str,
    bytes: &[u8],
) -> Result<TileInfo, TerrainError> {
    info_from(
        path,
        rel_path,
        bytes.len() as u64,
        std::io::Cursor::new(bytes),
    )
}

fn info_from<R: Read + std::io::Seek>(
    path: &Path,
    rel_path: &str,
    byte_len: u64,
    file: R,
) -> Result<TileInfo, TerrainError> {
    let ext = Path::new(rel_path)
        .extension()
        .and_then(|e| e.to_str())
        .map(str::to_ascii_lowercase)
        .unwrap_or_default();
    let wrap = |e: TerrainError| match e {
        TerrainError::Dted(m) => TerrainError::Dted(format!("{}: {m}", path.display())),
        TerrainError::GeoTiff(m) => TerrainError::GeoTiff(format!("{}: {m}", path.display())),
        other => other,
    };
    if ext.starts_with("dt") {
        let mut head = vec![0_u8; dted::HEADER_LEN];
        let n = file
            .take(dted::HEADER_LEN as u64)
            .read(&mut head)
            .map_err(|e| io(path, e))?;
        head.truncate(n);
        let len = usize::try_from(byte_len).map_err(|e| io(path, e))?;
        let h = dted::parse_header(&head, len).map_err(wrap)?;
        let (south_deg, west_deg, dlat_deg, dlon_deg, rows, cols) = h.grid_shape();
        if ext != format!("dt{}", h.level) {
            return Err(wrap(TerrainError::Dted(format!(
                "the extension .{ext} does not match the DSI series DTED{}",
                h.level
            ))));
        }
        Ok(TileInfo {
            rel_path: rel_path.to_owned(),
            path: path.to_path_buf(),
            byte_len,
            format: TileFormat::Dted { level: h.level },
            south_deg,
            west_deg,
            dlat_deg,
            dlon_deg,
            rows,
            cols,
            vertical: Some(VerticalDatum::Msl),
            vertical_source: Some(format!("dsi:{}", h.vertical_datum)),
            horizontal: format!("dsi:{}", h.horizontal_datum),
            details: vec![
                ("edition".to_owned(), h.edition.clone()),
                ("partial_cell".to_owned(), h.partial_cell.clone()),
                ("security".to_owned(), h.security.clone()),
                ("unique_ref".to_owned(), h.unique_ref.clone()),
            ],
        })
    } else {
        let h = geotiff::read_header(file).map_err(wrap)?;
        Ok(TileInfo {
            rel_path: rel_path.to_owned(),
            path: path.to_path_buf(),
            byte_len,
            format: TileFormat::GeoTiff,
            south_deg: h.south_deg,
            west_deg: h.west_deg,
            dlat_deg: h.dlat_deg,
            dlon_deg: h.dlon_deg,
            rows: h.height,
            cols: h.width,
            vertical: h.vertical,
            vertical_source: h.vertical_epsg.map(|e| format!("epsg:{e}")),
            horizontal: match h.geographic_epsg {
                0 => "wgs84".to_owned(),
                e => format!("epsg:{e}"),
            },
            details: vec![
                ("compression".to_owned(), h.compression.to_string()),
                ("layout".to_owned(), h.layout.to_owned()),
                (
                    "nodata".to_owned(),
                    h.nodata
                        .map_or_else(|| "none".to_owned(), |n| format!("{n:?}")),
                ),
                ("raster_type".to_owned(), h.raster_type.to_owned()),
                ("sample".to_owned(), h.sample.clone()),
            ],
        })
    }
}

fn is_tile(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    [".dt0", ".dt1", ".dt2", ".tif", ".tiff"]
        .iter()
        .any(|e| lower.ends_with(e))
}

/// The tiles found under one directory, sorted by relative path.
#[derive(Clone, Debug, PartialEq)]
pub struct TileIndex {
    /// The indexed directory.
    pub root: PathBuf,
    /// Tiles, sorted by `rel_path`.
    pub tiles: Vec<TileInfo>,
}

impl TileIndex {
    /// Indexes `root`. `check` is called with each file before it is opened (the
    /// runtime's input guard); its error aborts the scan.
    pub fn scan(
        root: &Path,
        check: &dyn Fn(&Path) -> Result<(), String>,
    ) -> Result<Self, TerrainError> {
        let meta = std::fs::metadata(root).map_err(|e| io(root, e))?;
        if !meta.is_dir() {
            return Err(TerrainError::Index(format!(
                "{} is not a directory",
                root.display()
            )));
        }
        let mut tiles = Vec::new();
        let mut stack = vec![(root.to_path_buf(), String::new())];
        while let Some((dir, rel)) = stack.pop() {
            let mut entries: Vec<(String, PathBuf)> = Vec::new();
            for e in std::fs::read_dir(&dir).map_err(|e| io(&dir, e))? {
                let e = e.map_err(|e| io(&dir, e))?;
                let name = e.file_name().into_string().map_err(|n| {
                    TerrainError::Index(format!("{}: file name {n:?} is not UTF-8", dir.display()))
                })?;
                entries.push((name, e.path()));
            }
            entries.sort();
            // Directories are pushed in reverse so they pop in sorted order.
            let mut subdirs = Vec::new();
            for (name, path) in entries {
                let rel_path = if rel.is_empty() {
                    name.clone()
                } else {
                    format!("{rel}/{name}")
                };
                let lmeta = std::fs::symlink_metadata(&path).map_err(|e| io(&path, e))?;
                if lmeta.is_dir() {
                    subdirs.push((path, rel_path));
                } else if is_tile(&name) {
                    let m = std::fs::metadata(&path).map_err(|e| io(&path, e))?;
                    if !m.is_file() {
                        continue;
                    }
                    check(&path)
                        .map_err(|e| TerrainError::Io(format!("{}: {e}", path.display())))?;
                    tiles.push(read_info(&path, &rel_path)?);
                }
            }
            stack.extend(subdirs.into_iter().rev());
        }
        tiles.sort_by(|a, b| a.rel_path.cmp(&b.rel_path));
        Ok(Self {
            root: root.to_path_buf(),
            tiles,
        })
    }

    /// The tiles a run uses: those overlapping `bounds` (all without bounds), each with
    /// its vertical datum resolved (`default_vertical` for a GeoTIFF that declares none)
    /// and its file hashed. `check` is the input guard, as for [`scan`](Self::scan).
    pub fn select(
        &self,
        bounds: Option<&Bounds>,
        default_vertical: Option<VerticalDatum>,
        check: &dyn Fn(&Path) -> Result<(), String>,
    ) -> Result<Vec<SelectedTile>, TerrainError> {
        let mut out = Vec::new();
        for info in &self.tiles {
            if bounds.is_some_and(|b| !info.overlaps(b)) {
                continue;
            }
            let vertical = match (info.vertical, default_vertical) {
                (Some(v), _) => v,
                (None, Some(v)) => v,
                (None, None) => {
                    return Err(TerrainError::Index(format!(
                        "{}: the GeoTIFF declares no vertical CRS (VerticalCSTypeGeoKey); set [terrain] vertical_datum = \"msl\" or \"ellipsoid\"",
                        info.path.display()
                    )));
                }
            };
            check(&info.path)
                .map_err(|e| TerrainError::Io(format!("{}: {e}", info.path.display())))?;
            // One read: the digest and the recorded metadata describe the same bytes.
            let bytes = std::fs::read(&info.path).map_err(|e| io(&info.path, e))?;
            let sha256: [u8; 32] = Sha256::digest(&bytes).into();
            let again = info_from_bytes(&info.path, &info.rel_path, &bytes)?;
            if again != *info {
                return Err(TerrainError::Verify(format!(
                    "{}: the file changed while it was indexed ({} then {} bytes, or a different header)",
                    info.path.display(),
                    info.byte_len,
                    bytes.len()
                )));
            }
            out.push(SelectedTile {
                info: info.clone(),
                sha256,
                vertical,
            });
        }
        if out.is_empty() {
            return Err(TerrainError::Index(match bounds {
                Some(b) => format!(
                    "no tile under {} overlaps the bounds {}°..{}° N, {}°..{}° E",
                    self.root.display(),
                    b.south_deg,
                    b.north_deg,
                    b.west_deg,
                    b.east_deg
                ),
                None => format!(
                    "no DTED (.dt0/.dt1/.dt2) or GeoTIFF (.tif/.tiff) tile under {}",
                    self.root.display()
                ),
            }));
        }
        Ok(out)
    }
}

/// A tile a run uses, with the identity its bytes must keep.
#[derive(Clone, Debug, PartialEq)]
pub struct SelectedTile {
    /// The indexed header information.
    pub info: TileInfo,
    /// SHA-256 of the file, taken when it was selected.
    pub sha256: [u8; 32],
    /// The vertical datum its heights are in.
    pub vertical: VerticalDatum,
}

/// Streams a file through SHA-256: (length, digest).
pub fn hash_file(path: &Path) -> Result<(u64, [u8; 32]), TerrainError> {
    let mut f = std::fs::File::open(path).map_err(|e| io(path, e))?;
    let mut h = Sha256::new();
    let mut buf = vec![0_u8; 1 << 20];
    let mut len = 0_u64;
    loop {
        let n = f.read(&mut buf).map_err(|e| io(path, e))?;
        if n == 0 {
            break;
        }
        h.update(&buf[..n]);
        len += n as u64;
    }
    Ok((len, h.finalize().into()))
}
