//! GeoTIFF elevation reader (contracts §25.2).
//!
//! The TIFF container (strips or tiles; uncompressed, Deflate or LZW; any predictor
//! the `tiff` crate decodes) is read by the pure-Rust `tiff` crate. The GeoTIFF part is
//! parsed here, from the raw tags:
//!
//! - `ModelPixelScaleTag` (33550) and exactly one `ModelTiepointTag` (33922) entry;
//!   `ModelTransformationTag` (34264, rotated or sheared rasters) is refused.
//! - `GeoKeyDirectoryTag` (34735), with `GeoDoubleParamsTag` (34736) and
//!   `GeoAsciiParamsTag` (34737) for keys stored there. Required: `GTModelTypeGeoKey`
//!   (1024) = 2 (geographic); `GeographicTypeGeoKey` (2048) = 4326 or 4979 (WGS84), or
//!   a user-defined (32767) or absent 2048 with `GeogGeodeticDatumGeoKey` (2050) =
//!   6326; `GeogAngularUnitsGeoKey` (2054) absent or 9102 (degree).
//!   `GTRasterTypeGeoKey` (1025): 1 `PixelIsArea` (the default) puts posts at pixel
//!   centres, 2 `PixelIsPoint` on the pixels.
//! - Vertical: `VerticalCSTypeGeoKey` (4096) 5773 (EGM96), 3855 (EGM2008) or 5714
//!   (MSL) heights are mean sea level; 4979 (WGS84 3D) heights are ellipsoidal; absent
//!   leaves the datum to the scenario (`[terrain] vertical_datum`); anything else is
//!   refused. `VerticalUnitsGeoKey` (4099) must be absent or 9001 (metre).
//! - `GDAL_NODATA` (42113, ASCII) marks void posts, as do NaN samples. The value is
//!   compared in the sample's own type (as GDAL does): for floats, the nodata value
//!   rounded to that type; for integers, only an integral value in the type's range
//!   can match.
//! - The vertical transform must be the identity: `ScaleZ` (third pixel scale) absent,
//!   0 or 1 and the tie point's K and Z both 0. Scaled or offset heights are refused
//!   rather than misread.
//!
//! One band (`SamplesPerPixel` 1) of 8-, 16-, 32- or 64-bit integers or 32/64-bit
//! floats, at most [`MAX_POSTS`] posts. Pixel scales must be positive (north-up
//! rasters, rows from north to south). A post that is not void must be finite and
//! within ±[`MAX_ABS_HEIGHT_M`].

use std::io::{Read, Seek};

use tiff::decoder::{Decoder, DecodingResult, Limits};
use tiff::tags::Tag;

use crate::error::TerrainError;
use crate::grid::PostGrid;

/// The vertical reference of a tile's heights.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum VerticalDatum {
    /// Heights above mean sea level (the geoid): the run's geoid model converts them.
    Msl,
    /// Heights above the WGS84 ellipsoid.
    Ellipsoid,
}

impl VerticalDatum {
    /// `msl` or `ellipsoid`.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Msl => "msl",
            Self::Ellipsoid => "ellipsoid",
        }
    }
}

/// What the tile index needs from a GeoTIFF, read from its first IFD without decoding
/// the raster.
#[derive(Clone, Debug, PartialEq)]
pub struct GeoTiffHeader {
    /// Columns.
    pub width: usize,
    /// Rows.
    pub height: usize,
    /// Latitude of the southernmost post row, degrees.
    pub south_deg: f64,
    /// Longitude of the westernmost post column, degrees.
    pub west_deg: f64,
    /// Row spacing, degrees.
    pub dlat_deg: f64,
    /// Column spacing, degrees.
    pub dlon_deg: f64,
    /// `area` or `point`.
    pub raster_type: &'static str,
    /// Geographic CRS EPSG code (4326 or 4979), or 0 for a user-defined WGS84 CRS.
    pub geographic_epsg: u16,
    /// Vertical CRS EPSG code, if the file has one.
    pub vertical_epsg: Option<u16>,
    /// The vertical datum the file declares, if any.
    pub vertical: Option<VerticalDatum>,
    /// Sample format, e.g. `i16`, `f32`.
    pub sample: String,
    /// `GDAL_NODATA` value.
    pub nodata: Option<f64>,
    /// `strips` or `tiles`.
    pub layout: &'static str,
    /// TIFF compression code.
    pub compression: u16,
}

/// The most posts one GeoTIFF may hold (2²⁸: 1 GiB of decoded f32 posts, at most
/// 2 GiB of decoded 64-bit samples).
pub const MAX_POSTS: usize = 1 << 28;

/// The largest magnitude of a height that is not void, metres: anything beyond is a
/// corrupt sample or an undeclared sentinel, never terrain.
pub const MAX_ABS_HEIGHT_M: f64 = 100_000.0;

fn err<T>(m: impl Into<String>) -> Result<T, TerrainError> {
    Err(TerrainError::GeoTiff(m.into()))
}

fn t(e: tiff::TiffError) -> TerrainError {
    TerrainError::GeoTiff(e.to_string())
}

/// One GeoKey value. Values stored in the double or ASCII parameter tags are only
/// range-checked, never copied: no key this reader uses lives there, and copying them
/// would let a small file allocate without bound (many keys over one range).
#[derive(Clone, Copy, Debug, PartialEq)]
enum KeyValue {
    Short(u16),
    Param,
}

fn geokeys<R: Read + Seek>(
    dec: &mut Decoder<R>,
) -> Result<std::collections::BTreeMap<u16, KeyValue>, TerrainError> {
    let dir = match dec.find_tag(Tag::GeoKeyDirectoryTag).map_err(t)? {
        Some(v) => v.into_u16_vec().map_err(t)?,
        None => return err("no GeoKeyDirectoryTag (34735): not a GeoTIFF"),
    };
    let doubles = match dec.find_tag(Tag::Unknown(34736)).map_err(t)? {
        Some(v) => v.into_f64_vec().map_err(t)?.len(),
        None => 0,
    };
    let ascii = match dec.find_tag(Tag::Unknown(34737)).map_err(t)? {
        Some(v) => v.into_string().map_err(t)?.len(),
        None => 0,
    };
    if dir.len() < 4 || dir[0] != 1 {
        return err("the GeoKey directory header is not version 1");
    }
    let n = usize::from(dir[3]);
    if dir.len() < 4 + 4 * n {
        return err(format!(
            "the GeoKey directory declares {n} keys but holds {} values",
            dir.len()
        ));
    }
    let mut keys = std::collections::BTreeMap::new();
    let mut last = 0_u16;
    for k in dir[4..4 + 4 * n].as_chunks::<4>().0 {
        let (id, loc, count, off) = (k[0], k[1], usize::from(k[2]), usize::from(k[3]));
        if id <= last {
            return err(format!("GeoKey {id} is out of order or repeated"));
        }
        last = id;
        let v = match loc {
            0 => KeyValue::Short(k[3]),
            34736 if off + count <= doubles => KeyValue::Param,
            34736 => return err(format!("GeoKey {id} points past GeoDoubleParams")),
            34737 if off + count <= ascii => KeyValue::Param,
            34737 => return err(format!("GeoKey {id} points past GeoAsciiParams")),
            other => return err(format!("GeoKey {id} is stored in unsupported tag {other}")),
        };
        keys.insert(id, v);
    }
    Ok(keys)
}

fn short(
    keys: &std::collections::BTreeMap<u16, KeyValue>,
    id: u16,
) -> Result<Option<u16>, TerrainError> {
    match keys.get(&id) {
        None => Ok(None),
        Some(KeyValue::Short(v)) => Ok(Some(*v)),
        Some(_) => err(format!("GeoKey {id} must be a SHORT value")),
    }
}

fn header_from<R: Read + Seek>(dec: &mut Decoder<R>) -> Result<GeoTiffHeader, TerrainError> {
    let (w, h) = dec.dimensions().map_err(t)?;
    let (width, height) = (w as usize, h as usize);
    if width < 2 || height < 2 {
        return err(format!(
            "a {width}×{height} raster is too small (at least 2×2)"
        ));
    }
    if width.checked_mul(height).is_none_or(|n| n > MAX_POSTS) {
        return err(format!(
            "a {width}×{height} raster exceeds {MAX_POSTS} posts; split it into smaller tiles"
        ));
    }
    if let Some(spp) = dec
        .find_tag_unsigned::<u16>(Tag::SamplesPerPixel)
        .map_err(t)?
        && spp != 1
    {
        return err(format!(
            "{spp} samples per pixel: an elevation raster has one band"
        ));
    }
    let sample_format = dec
        .find_tag_unsigned::<u16>(Tag::SampleFormat)
        .map_err(t)?
        .unwrap_or(1);
    let bits = dec
        .find_tag_unsigned::<u16>(Tag::BitsPerSample)
        .map_err(t)?
        .unwrap_or(1);
    let sample = match (sample_format, bits) {
        (1, 8) => "u8",
        (1, 16) => "u16",
        (1, 32) => "u32",
        (1, 64) => "u64",
        (2, 8) => "i8",
        (2, 16) => "i16",
        (2, 32) => "i32",
        (2, 64) => "i64",
        (3, 32) => "f32",
        (3, 64) => "f64",
        (f, b) => {
            return err(format!(
                "unsupported sample type (SampleFormat {f}, {b} bits per sample)"
            ));
        }
    }
    .to_owned();
    if dec.find_tag(Tag::Unknown(34264)).map_err(t)?.is_some() {
        return err(
            "ModelTransformationTag (rotated or sheared raster) is not supported; warp to a north-up EPSG:4326 grid",
        );
    }
    let scale = match dec.find_tag(Tag::ModelPixelScaleTag).map_err(t)? {
        Some(v) => v.into_f64_vec().map_err(t)?,
        None => return err("no ModelPixelScaleTag (33550)"),
    };
    let tie = match dec.find_tag(Tag::ModelTiepointTag).map_err(t)? {
        Some(v) => v.into_f64_vec().map_err(t)?,
        None => return err("no ModelTiepointTag (33922)"),
    };
    if scale.len() < 2 {
        return err("ModelPixelScaleTag needs at least two values");
    }
    if tie.len() != 6 {
        return err(format!(
            "ModelTiepointTag has {} values; exactly one tie point (6 values) is supported",
            tie.len()
        ));
    }
    let (sx, sy) = (scale[0], scale[1]);
    if !(sx.is_finite() && sy.is_finite() && sx > 0.0 && sy > 0.0) {
        return err(format!(
            "pixel scale ({sx}, {sy}) must be positive (north-up rasters only)"
        ));
    }
    // The vertical part of the raster-to-model transform must be the identity.
    if let Some(&sz) = scale.get(2)
        && sz != 0.0
        && sz != 1.0
    {
        return err(format!(
            "ModelPixelScaleTag ScaleZ {sz}: scaled heights are not supported (store metres, ScaleZ 0 or 1)"
        ));
    }
    if tie[2] != 0.0 || tie[5] != 0.0 {
        return err(format!(
            "ModelTiepointTag has a vertical tie (K {}, Z {}): offset heights are not supported",
            tie[2], tie[5]
        ));
    }
    let nodata =
        match dec.find_tag(Tag::GdalNodata).map_err(t)? {
            Some(v) => {
                let s = v.into_string().map_err(t)?;
                let s = s.trim_matches(|c: char| c == '\0' || c.is_whitespace());
                Some(s.parse::<f64>().map_err(|_| {
                    TerrainError::GeoTiff(format!("GDAL_NODATA {s:?} is not a number"))
                })?)
            }
            None => None,
        };

    let keys = geokeys(dec)?;
    match short(&keys, 1024)? {
        Some(2) => {}
        Some(1) => {
            return err(
                "a projected CRS (GTModelTypeGeoKey 1) is not supported; reproject to EPSG:4326",
            );
        }
        Some(m) => return err(format!("GTModelTypeGeoKey {m} is not geographic (2)")),
        None => return err("no GTModelTypeGeoKey (1024)"),
    }
    let raster_type = match short(&keys, 1025)? {
        None | Some(1) => "area",
        Some(2) => "point",
        Some(r) => {
            return err(format!(
                "GTRasterTypeGeoKey {r} is not 1 (area) or 2 (point)"
            ));
        }
    };
    let geographic_epsg = match (short(&keys, 2048)?, short(&keys, 2050)?) {
        (Some(e @ (4326 | 4979)), _) => e,
        (None | Some(32767), Some(6326)) => 0,
        (Some(e), _) => {
            return err(format!(
                "geographic CRS EPSG:{e} is not WGS84 (4326 or 4979)"
            ));
        }
        (None, _) => {
            return err("no GeographicTypeGeoKey (2048) or WGS84 GeogGeodeticDatumGeoKey (2050)");
        }
    };
    match short(&keys, 2054)? {
        None | Some(9102) => {}
        Some(u) => return err(format!("GeogAngularUnitsGeoKey {u} is not degrees (9102)")),
    }
    let vertical_epsg = short(&keys, 4096)?;
    let vertical = match vertical_epsg {
        None => None,
        Some(5773 | 3855 | 5714) => Some(VerticalDatum::Msl),
        Some(4979) => Some(VerticalDatum::Ellipsoid),
        Some(v) => {
            return err(format!(
                "vertical CRS EPSG:{v} is not supported (EGM96 5773, EGM2008 3855, MSL 5714 or WGS84 ellipsoidal 4979)"
            ));
        }
    };
    match short(&keys, 4099)? {
        None | Some(9001) => {}
        Some(u) => return err(format!("VerticalUnitsGeoKey {u} is not metres (9001)")),
    }

    let off = if raster_type == "area" { 0.5 } else { 0.0 };
    let (i, j, x, y) = (tie[0], tie[1], tie[3], tie[4]);
    let west_deg = x + (off - i) * sx;
    let north_deg = y - (off - j) * sy;
    let south_deg = north_deg - (height - 1) as f64 * sy;
    let east_deg = west_deg + (width - 1) as f64 * sx;
    if !(south_deg >= -90.0 && north_deg <= 90.0 && west_deg >= -180.0 && east_deg <= 180.0) {
        return err(format!(
            "posts span {south_deg}°..{north_deg}° latitude and {west_deg}°..{east_deg}° longitude, outside the globe (or crossing ±180°)"
        ));
    }
    let tiled = dec.find_tag(Tag::TileWidth).map_err(t)?.is_some();
    let compression = dec
        .find_tag_unsigned::<u16>(Tag::Compression)
        .map_err(t)?
        .unwrap_or(1);
    Ok(GeoTiffHeader {
        width,
        height,
        south_deg,
        west_deg,
        dlat_deg: sy,
        dlon_deg: sx,
        raster_type,
        geographic_epsg,
        vertical_epsg,
        vertical,
        sample,
        nodata,
        layout: if tiled { "tiles" } else { "strips" },
        compression,
    })
}

fn decoder<R: Read + Seek>(r: R) -> Result<Decoder<R>, TerrainError> {
    let mut limits = Limits::default();
    limits.decoding_buffer_size = 2 << 30;
    limits.intermediate_buffer_size = 1 << 30;
    Ok(Decoder::new(r).map_err(t)?.with_limits(limits))
}

/// Reads the header of a GeoTIFF (first IFD only; the raster is not decoded).
pub fn read_header<R: Read + Seek>(r: R) -> Result<GeoTiffHeader, TerrainError> {
    header_from(&mut decoder(r)?)
}

/// A parsed GeoTIFF.
#[derive(Clone, Debug, PartialEq)]
pub struct GeoTiffTile {
    /// The header.
    pub header: GeoTiffHeader,
    /// The posts, rows from south to north (void posts NaN).
    pub grid: PostGrid,
}

/// Posts from integer samples: a sample is void when the nodata value is integral and
/// equals it exactly (wide integers compare as i128, never through a float).
fn posts_int<T: Copy>(
    v: &[T],
    w: usize,
    h: usize,
    nodata: Option<f64>,
    wide: impl Fn(T) -> i128,
) -> Result<Vec<f32>, TerrainError> {
    // An integral nodata within ±2⁶⁴ (beyond, no sample of any integer type can match).
    let n = nodata
        .filter(|n| n.fract() == 0.0 && n.abs() <= 1.8446744073709552e19)
        .map(|n| n as i128);
    posts_from(v, w, h, |x| {
        let x = wide(x);
        if n == Some(x) { None } else { Some(x as f64) }
    })
}

/// Rows flipped to south-first; `value` gives a sample's height, or `None` if void.
/// A height that is not finite or beyond ±[`MAX_ABS_HEIGHT_M`] is an error.
fn posts_from<T: Copy>(
    v: &[T],
    w: usize,
    h: usize,
    value: impl Fn(T) -> Option<f64>,
) -> Result<Vec<f32>, TerrainError> {
    if v.len() != w * h {
        return err(format!("decoded {} samples for a {w}×{h} raster", v.len()));
    }
    let mut posts = vec![f32::NAN; w * h];
    for row in 0..h {
        // File rows run north to south; grid rows south to north.
        let r = h - 1 - row;
        for c in 0..w {
            if let Some(x) = value(v[row * w + c]) {
                if !(x.is_finite() && x.abs() <= MAX_ABS_HEIGHT_M) {
                    return err(format!(
                        "sample {x} at row {row}, column {c} is not a height (declare it as GDAL_NODATA if it marks missing data)"
                    ));
                }
                posts[r * w + c] = x as f32;
            }
        }
    }
    Ok(posts)
}

/// Parses a whole GeoTIFF.
pub fn parse(bytes: &[u8]) -> Result<GeoTiffTile, TerrainError> {
    let mut dec = decoder(std::io::Cursor::new(bytes))?;
    let header = header_from(&mut dec)?;
    let image = dec.read_image().map_err(t)?;
    let (w, h) = (header.width, header.height);
    let nodata = header.nodata;
    // Each sample to a post (NaN = void), with nodata compared in the source type.
    let posts = match image {
        DecodingResult::U8(v) => posts_int(&v, w, h, nodata, i128::from)?,
        DecodingResult::U16(v) => posts_int(&v, w, h, nodata, i128::from)?,
        DecodingResult::U32(v) => posts_int(&v, w, h, nodata, i128::from)?,
        DecodingResult::U64(v) => posts_int(&v, w, h, nodata, i128::from)?,
        DecodingResult::I8(v) => posts_int(&v, w, h, nodata, i128::from)?,
        DecodingResult::I16(v) => posts_int(&v, w, h, nodata, i128::from)?,
        DecodingResult::I32(v) => posts_int(&v, w, h, nodata, i128::from)?,
        DecodingResult::I64(v) => posts_int(&v, w, h, nodata, i128::from)?,
        DecodingResult::F32(v) => {
            // GDAL's rule: the nodata value cast to the band type.
            let n = nodata.map(|n| n as f32);
            posts_from(&v, w, h, |x| {
                if x.is_nan() || n.is_some_and(|n| x == n) {
                    None
                } else {
                    Some(f64::from(x))
                }
            })?
        }
        DecodingResult::F64(v) => posts_from(&v, w, h, |x| {
            if x.is_nan() || nodata.is_some_and(|n| x == n) {
                None
            } else {
                Some(x)
            }
        })?,
        _ => return err("unsupported decoded sample type"),
    };
    let grid = PostGrid {
        south_deg: header.south_deg,
        west_deg: header.west_deg,
        dlat_deg: header.dlat_deg,
        dlon_deg: header.dlon_deg,
        rows: h,
        cols: w,
        posts,
    };
    Ok(GeoTiffTile { header, grid })
}
