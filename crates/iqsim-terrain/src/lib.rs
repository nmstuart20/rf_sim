//! Terrain assets and terrain-dependent propagation paths.
//!
//! Per the plan section "Antennas and propagation" (Terrain), this crate owns elevation
//! data: an in-house DTED reader for Levels 0, 1 and 2 ([`dted`]), a GeoTIFF reader
//! ([`geotiff`], the TIFF container through the `tiff` crate, GeoKeys parsed here), a
//! tile index over a directory with selection by bounds ([`index`]), a verified,
//! size-limited tile cache ([`cache`]), bilinear elevation queries, the bicubic ground
//! surface that ground platforms follow, and terrain profiles ([`terrain`]). Contracts
//! §25.
//!
//! Prompt 23 (contracts §26): line of sight between two phase centres over the terrain
//! or the smooth Earth, with an effective-Earth refraction factor ([`los`]).
//! [Direct-path diffraction](diffraction) uses the resulting profile.
//! [Specular reflection](specular) checks both legs against the same LOS model.
//! [Electrical ground properties](ground) supply the material at the bounce.
//!
//! [`synth`] writes small synthetic DTED and GeoTIFF files for tests.
//!
//! Dependencies: iqsim-core, iqsim-units, iqsim-geo; external `tiff`, `sha2`, `hex`,
//! `libm`.

#![forbid(unsafe_code)]

pub mod cache;
pub mod diffraction;
pub mod dted;
pub mod error;
pub mod geotiff;
pub mod grid;
pub mod ground;
pub mod index;
pub mod los;
pub mod specular;
pub mod synth;
pub mod terrain;

pub use cache::{CacheStats, InputCheck, TileCache};
pub use diffraction::{DiffractionLoss, diffraction_loss};
pub use error::TerrainError;
pub use geotiff::VerticalDatum;
pub use grid::PostGrid;
pub use ground::{GroundConstants, GroundPreset, GroundTable};
pub use index::{
    Bounds, SelectedTile, TileFormat, TileIndex, TileInfo, hash_file, info_from_bytes,
};
pub use los::{
    Clearance, Coverage, DEFAULT_K_FACTOR, GroundSource, LosParams, PathProfile, PathSample,
    SMOOTH_EARTH_STEP_M, clearance,
};
pub use specular::{Reflector, SpecularPath, Surface, specular_path};
pub use terrain::{Elevation, Profile, ProfilePoint, Sample, Terrain, TerrainGround};

/// Default tile-cache limit: 1 GiB of decoded posts (about 20 Level 2 cells).
pub const DEFAULT_CACHE_BYTES: u64 = 1 << 30;
