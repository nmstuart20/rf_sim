//! Terrain errors.

use std::fmt;

/// Why terrain could not be read, indexed, loaded or queried.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TerrainError {
    /// A DTED file breaks the specification (MIL-PRF-89020B).
    Dted(String),
    /// A GeoTIFF file is malformed or uses something this reader does not support.
    GeoTiff(String),
    /// A file or directory could not be read.
    Io(String),
    /// The tile index or selection is invalid (overlapping identity, empty selection,
    /// a missing vertical datum, …).
    Index(String),
    /// A tile's bytes no longer match the SHA-256 recorded when it was selected.
    Verify(String),
    /// The query point has no terrain: outside every selected tile, or a void post.
    NoData(String),
    /// A query's parameters are invalid (refraction factor, step, endpoints).
    Query(String),
    /// A numerical geometry calculation failed to converge or lost precision.
    Numerical(String),
}

impl fmt::Display for TerrainError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Dted(m) => write!(f, "DTED: {m}"),
            Self::GeoTiff(m) => write!(f, "GeoTIFF: {m}"),
            Self::Numerical(m) => write!(f, "terrain geometry: {m}"),
            Self::Io(m) | Self::Index(m) | Self::Verify(m) | Self::NoData(m) | Self::Query(m) => {
                write!(f, "{m}")
            }
        }
    }
}

impl std::error::Error for TerrainError {}

impl From<TerrainError> for iqsim_geo::GeoError {
    fn from(e: TerrainError) -> Self {
        iqsim_geo::GeoError::Terrain(e.to_string())
    }
}
