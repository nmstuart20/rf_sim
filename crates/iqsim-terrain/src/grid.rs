//! The common in-memory form of a tile: a regular latitude/longitude grid of posts.

/// A regular grid of elevation posts, rows from south to north and columns from west
/// to east, in the tile's own vertical datum (metres). A void post is NaN.
///
/// Post `(r, c)` sits at latitude `south_deg + r·dlat_deg` and longitude
/// `west_deg + c·dlon_deg`. DTED posts are the file's posts; GeoTIFF posts are pixel
/// centres for `PixelIsArea` rasters and the pixels themselves for `PixelIsPoint`.
#[derive(Clone, Debug, PartialEq)]
pub struct PostGrid {
    /// Latitude of row 0, degrees.
    pub south_deg: f64,
    /// Longitude of column 0, degrees.
    pub west_deg: f64,
    /// Row spacing, degrees (positive).
    pub dlat_deg: f64,
    /// Column spacing, degrees (positive).
    pub dlon_deg: f64,
    /// Number of rows (at least 2).
    pub rows: usize,
    /// Number of columns (at least 2).
    pub cols: usize,
    /// Heights, metres, `rows × cols` row-major (`posts[r·cols + c]`); NaN is void.
    pub posts: Vec<f32>,
}

impl PostGrid {
    /// Latitude of the last row, degrees.
    pub fn north_deg(&self) -> f64 {
        self.south_deg + (self.rows - 1) as f64 * self.dlat_deg
    }

    /// Longitude of the last column, degrees.
    pub fn east_deg(&self) -> f64 {
        self.west_deg + (self.cols - 1) as f64 * self.dlon_deg
    }

    /// The post at row `r`, column `c`, or `None` when it is void or outside.
    pub fn post(&self, r: usize, c: usize) -> Option<f32> {
        if r >= self.rows || c >= self.cols {
            return None;
        }
        let v = self.posts[r * self.cols + c];
        (!v.is_nan()).then_some(v)
    }

    /// Bytes held in memory by the posts (the tile cache's unit).
    pub fn byte_size(&self) -> u64 {
        (self.posts.len() * std::mem::size_of::<f32>()) as u64
    }

    /// Number of void posts.
    pub fn void_count(&self) -> usize {
        self.posts.iter().filter(|v| v.is_nan()).count()
    }
}
