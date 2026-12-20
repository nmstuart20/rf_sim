//! The tile cache (contracts §25.4).
//!
//! Tiles load on first use: the run's input check (the bundle guard on bundle replay)
//! approves the path, the file is read into memory, its SHA-256 compared with the
//! digest taken when it was selected, then its header information re-derived from
//! those bytes and compared with the selection's (geometry, datums, CRS, details), and
//! the grid parsed and compared with it. A mismatch at any step is an error, so a tile changed after
//! selection can never contribute a height. Loaded grids are kept until the decoded
//! posts exceed the byte limit; the least recently used tiles are evicted first (the
//! tile just loaded always stays). An evicted tile is read and verified again on its
//! next use. Eviction changes only timing, never a value.
//!
//! Files are read, not memory-mapped: mapping needs `unsafe` (forbidden in this crate)
//! and a mapped file could change or shrink after its hash was checked.

use std::collections::BTreeMap;
use std::path::Path;
use std::sync::{Arc, Mutex};

use sha2::{Digest, Sha256};

use crate::error::TerrainError;
use crate::grid::PostGrid;
use crate::index::{SelectedTile, TileFormat, info_from_bytes};

/// A thread-safe input check: whether a path may be opened (the runtime's bundle guard;
/// contracts §22.4). It is consulted before every tile load, including reloads after
/// eviction.
pub type InputCheck = Arc<InputCheckFn>;

/// The function behind an [`InputCheck`].
pub type InputCheckFn = dyn Fn(&Path) -> Result<(), String> + Send + Sync;
use crate::{dted, geotiff};

/// Cache counters (for tests and diagnostics).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CacheStats {
    /// Tile loads (reads, verifications and parses).
    pub loads: u64,
    /// Evictions.
    pub evictions: u64,
    /// Bytes of posts held now.
    pub bytes: u64,
    /// Tiles held now.
    pub tiles: usize,
}

#[derive(Debug, Default)]
struct State {
    entries: BTreeMap<usize, (Arc<PostGrid>, u64)>,
    clock: u64,
    stats: CacheStats,
}

/// A size-limited cache of verified, decoded tiles, keyed by selection index.
pub struct TileCache {
    limit_bytes: u64,
    state: Mutex<State>,
    check: Option<InputCheck>,
}

impl std::fmt::Debug for TileCache {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("TileCache")
            .field("limit_bytes", &self.limit_bytes)
            .field("state", &self.state)
            .field("check", &self.check.is_some())
            .finish()
    }
}

impl TileCache {
    /// A cache holding at most `limit_bytes` of decoded posts (but always the tile in
    /// use).
    pub fn new(limit_bytes: u64) -> Self {
        Self {
            limit_bytes,
            state: Mutex::new(State::default()),
            check: None,
        }
    }

    /// The same cache, consulting `check` before every load.
    #[must_use]
    pub fn with_check(mut self, check: InputCheck) -> Self {
        self.check = Some(check);
        self
    }

    /// The byte limit.
    pub fn limit_bytes(&self) -> u64 {
        self.limit_bytes
    }

    /// Counters.
    pub fn stats(&self) -> CacheStats {
        self.state.lock().map(|s| s.stats).unwrap_or_default()
    }

    /// The grid of selected tile `index`, loading and verifying it if needed.
    pub fn get(&self, index: usize, tile: &SelectedTile) -> Result<Arc<PostGrid>, TerrainError> {
        let mut st = self
            .state
            .lock()
            .map_err(|_| TerrainError::Io("terrain cache lock poisoned".to_owned()))?;
        st.clock += 1;
        let now = st.clock;
        if let Some((g, last)) = st.entries.get_mut(&index) {
            *last = now;
            return Ok(Arc::clone(g));
        }
        let grid = Arc::new(load(tile, self.check.as_deref())?);
        st.stats.loads += 1;
        st.stats.bytes += grid.byte_size();
        st.entries.insert(index, (Arc::clone(&grid), now));
        while st.stats.bytes > self.limit_bytes && st.entries.len() > 1 {
            let Some((&victim, _)) = st
                .entries
                .iter()
                .filter(|(k, _)| **k != index)
                .min_by_key(|(k, (_, last))| (*last, **k))
            else {
                break;
            };
            if let Some((g, _)) = st.entries.remove(&victim) {
                st.stats.bytes -= g.byte_size();
                st.stats.evictions += 1;
            }
        }
        st.stats.tiles = st.entries.len();
        Ok(grid)
    }
}

/// Reads, verifies and parses one selected tile, after `check` (if any) approves its
/// path.
pub fn load(tile: &SelectedTile, check: Option<&InputCheckFn>) -> Result<PostGrid, TerrainError> {
    let info = &tile.info;
    let path = info.path.display();
    if let Some(check) = check {
        check(&info.path).map_err(|e| TerrainError::Io(format!("{path}: {e}")))?;
    }
    let bytes = std::fs::read(&info.path).map_err(|e| TerrainError::Io(format!("{path}: {e}")))?;
    let digest: [u8; 32] = Sha256::digest(&bytes).into();
    if digest != tile.sha256 || bytes.len() as u64 != info.byte_len {
        return Err(TerrainError::Verify(format!(
            "{path}: the tile changed after it was selected (SHA-256 {}, {} bytes; selected {}, {} bytes)",
            hex::encode(digest),
            bytes.len(),
            hex::encode(tile.sha256),
            info.byte_len
        )));
    }
    let again = info_from_bytes(&info.path, &info.rel_path, &bytes)?;
    if again != *info {
        return Err(TerrainError::Verify(format!(
            "{path}: the verified bytes' header differs from the selection's"
        )));
    }
    let grid = match info.format {
        TileFormat::Dted { .. } => {
            dted::parse(&bytes)
                .map_err(|e| TerrainError::Dted(format!("{path}: {e}")))?
                .grid
        }
        TileFormat::GeoTiff => {
            geotiff::parse(&bytes)
                .map_err(|e| TerrainError::GeoTiff(format!("{path}: {e}")))?
                .grid
        }
    };
    let same = grid.rows == info.rows
        && grid.cols == info.cols
        && grid.south_deg == info.south_deg
        && grid.west_deg == info.west_deg
        && grid.dlat_deg == info.dlat_deg
        && grid.dlon_deg == info.dlon_deg;
    if !same {
        return Err(TerrainError::Verify(format!(
            "{path}: the decoded grid differs from the indexed header"
        )));
    }
    Ok(grid)
}
