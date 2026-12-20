//! Synthetic DTED and GeoTIFF writers for tests and examples (contracts §25.7).
//!
//! The tests of this crate, the runtime and the CLI generate their terrain with these
//! functions instead of checking in binary tiles. The DTED writer lays out every
//! header field at its MIL-PRF-89020B offset, independently of the reader's field
//! table (the reader tests also check offsets literally). The GeoTIFF writer emits a
//! little-endian baseline TIFF (one strip or square tiles, uncompressed) with the
//! GeoTIFF tags given.

use crate::dted::{
    ACC_LEN, DSI_LEN, SENTINEL, UHL_LEN, VOID, lat_interval_tenths, zone_multiplier,
};

/// What to write in a synthetic DTED cell.
#[derive(Clone, Debug, PartialEq)]
pub struct DtedSpec {
    /// Level 0, 1 or 2.
    pub level: u8,
    /// South edge, whole degrees.
    pub south_deg: i32,
    /// West edge, whole degrees.
    pub west_deg: i32,
    /// DSI vertical datum (default `MSL`).
    pub vertical_datum: String,
    /// DSI horizontal datum (default `WGS84`).
    pub horizontal_datum: String,
}

impl DtedSpec {
    /// A Level `level` cell with its south-west corner at (`south_deg`, `west_deg`).
    pub fn new(level: u8, south_deg: i32, west_deg: i32) -> Self {
        Self {
            level,
            south_deg,
            west_deg,
            vertical_datum: "MSL".to_owned(),
            horizontal_datum: "WGS84".to_owned(),
        }
    }

    /// (latitude, longitude) intervals, tenths of an arcsecond.
    pub fn intervals(&self) -> (u32, u32) {
        let base = lat_interval_tenths(self.level).expect("level 0, 1 or 2");
        (base, base * zone_multiplier(self.south_deg))
    }

    /// (rows, columns): latitude points per line and longitude lines.
    pub fn shape(&self) -> (usize, usize) {
        let (la, lo) = self.intervals();
        ((36_000 / la) as usize + 1, (36_000 / lo) as usize + 1)
    }
}

/// `D…DMMSS[.S]H` for an angle in tenths of an arcsecond.
fn dms(tenths: i64, deg_digits: usize, with_tenths: bool, pos: char, neg: char) -> String {
    let h = if tenths < 0 { neg } else { pos };
    let t = tenths.unsigned_abs();
    let (d, m, s, f) = (t / 36_000, (t / 600) % 60, (t / 10) % 60, t % 10);
    if with_tenths {
        format!("{d:0deg_digits$}{m:02}{s:02}.{f}{h}")
    } else {
        format!("{d:0deg_digits$}{m:02}{s:02}{h}")
    }
}

fn put(rec: &mut [u8], at: usize, s: &str) {
    rec[at..at + s.len()].copy_from_slice(s.as_bytes());
}

/// Encodes an elevation in signed magnitude (`None` is void).
pub fn encode_elevation(e: Option<i16>) -> [u8; 2] {
    match e {
        None => [0xFF, 0xFF],
        Some(v) if v == VOID || v == i16::MIN => [0xFF, 0xFF],
        Some(v) if v < 0 => (0x8000_u16 | (-v) as u16).to_be_bytes(),
        Some(v) => (v as u16).to_be_bytes(),
    }
}

/// A complete DTED file for `spec`, with the elevation at each post from
/// `height(lat_deg, lon_deg)` (`None` is void).
pub fn dted_bytes(spec: &DtedSpec, height: impl Fn(f64, f64) -> Option<i16>) -> Vec<u8> {
    let (lat_int, lon_int) = spec.intervals();
    let (rows, cols) = spec.shape();
    let (olat, olon) = (
        i64::from(spec.south_deg) * 36_000,
        i64::from(spec.west_deg) * 36_000,
    );
    let mut out = Vec::new();

    let mut uhl = vec![b' '; UHL_LEN];
    put(&mut uhl, 0, "UHL1");
    put(&mut uhl, 4, &dms(olon, 3, false, 'E', 'W'));
    put(&mut uhl, 12, &dms(olat, 3, false, 'N', 'S'));
    put(&mut uhl, 20, &format!("{lon_int:04}"));
    put(&mut uhl, 24, &format!("{lat_int:04}"));
    // Absolute vertical accuracy: right-justified (MIL-PRF-89020B UHL field 7).
    put(&mut uhl, 28, "  NA");
    put(&mut uhl, 32, "U  ");
    put(&mut uhl, 47, &format!("{cols:04}"));
    put(&mut uhl, 51, &format!("{rows:04}"));
    put(&mut uhl, 55, "0");
    out.extend_from_slice(&uhl);

    let mut dsi = vec![b' '; DSI_LEN];
    put(&mut dsi, 0, "DSIU");
    put(&mut dsi, 59, &format!("DTED{}", spec.level));
    put(&mut dsi, 64, "IQSIM-SYNTH");
    put(&mut dsi, 87, "01A");
    put(&mut dsi, 90, "000000000000");
    put(&mut dsi, 102, "IQSIM   ");
    put(&mut dsi, 126, "PRF89020B000005");
    put(&mut dsi, 141, &format!("{:3.3}", spec.vertical_datum));
    put(&mut dsi, 144, &format!("{:5.5}", spec.horizontal_datum));
    put(&mut dsi, 149, "SYNTHETIC ");
    put(&mut dsi, 159, "0000");
    put(&mut dsi, 185, &dms(olat, 2, true, 'N', 'S'));
    put(&mut dsi, 194, &dms(olon, 3, true, 'E', 'W'));
    let corner = |la: i64, lo: i64| {
        format!(
            "{}{}",
            dms(la, 2, false, 'N', 'S'),
            dms(lo, 3, false, 'E', 'W')
        )
    };
    put(&mut dsi, 204, &corner(olat, olon));
    put(&mut dsi, 219, &corner(olat + 36_000, olon));
    put(&mut dsi, 234, &corner(olat + 36_000, olon + 36_000));
    put(&mut dsi, 249, &corner(olat, olon + 36_000));
    put(&mut dsi, 264, "0000000.0");
    put(
        &mut dsi,
        273,
        &format!("{lat_int:04}{lon_int:04}{rows:04}{cols:04}00"),
    );
    out.extend_from_slice(&dsi);

    let mut acc = vec![b' '; ACC_LEN];
    put(&mut acc, 0, "ACCNA  NA  NA  NA  ");
    put(&mut acc, 55, "00");
    out.extend_from_slice(&acc);

    for c in 0..cols {
        let mut rec = Vec::with_capacity(12 + 2 * rows);
        rec.push(SENTINEL);
        rec.extend_from_slice(&(c as u32).to_be_bytes()[1..]);
        rec.extend_from_slice(&(c as u16).to_be_bytes());
        rec.extend_from_slice(&0_u16.to_be_bytes());
        let lon = (olon as f64 + (c as f64) * f64::from(lon_int)) / 36_000.0;
        for r in 0..rows {
            let lat = (olat as f64 + (r as f64) * f64::from(lat_int)) / 36_000.0;
            rec.extend_from_slice(&encode_elevation(height(lat, lon)));
        }
        let sum = rec.iter().fold(0_u32, |s, &b| s.wrapping_add(u32::from(b)));
        rec.extend_from_slice(&sum.to_be_bytes());
        out.extend_from_slice(&rec);
    }
    out
}

/// GeoTIFF raster type (GTRasterTypeGeoKey).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RasterType {
    /// `RasterPixelIsArea` (1): the tie point is a pixel's corner.
    Area,
    /// `RasterPixelIsPoint` (2): the tie point is a pixel's centre.
    Point,
}

/// Sample type of a synthetic GeoTIFF.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SampleType {
    /// Signed 16-bit integers.
    I16,
    /// Unsigned 16-bit integers.
    U16,
    /// Signed 32-bit integers.
    I32,
    /// Signed 64-bit integers.
    I64,
    /// Unsigned 64-bit integers.
    U64,
    /// IEEE single precision.
    F32,
    /// IEEE double precision.
    F64,
}

impl SampleType {
    fn bits(self) -> u16 {
        match self {
            Self::I16 | Self::U16 => 16,
            Self::I32 | Self::F32 => 32,
            Self::I64 | Self::U64 | Self::F64 => 64,
        }
    }

    fn format(self) -> u16 {
        match self {
            Self::U16 | Self::U64 => 1,
            Self::I16 | Self::I32 | Self::I64 => 2,
            Self::F32 | Self::F64 => 3,
        }
    }

    fn encode(self, v: f64, out: &mut Vec<u8>) {
        match self {
            Self::I16 => out.extend_from_slice(&(v as i16).to_le_bytes()),
            Self::U16 => out.extend_from_slice(&(v as u16).to_le_bytes()),
            Self::I32 => out.extend_from_slice(&(v as i32).to_le_bytes()),
            Self::I64 => out.extend_from_slice(&(v as i64).to_le_bytes()),
            Self::U64 => out.extend_from_slice(&(v as u64).to_le_bytes()),
            Self::F32 => out.extend_from_slice(&(v as f32).to_le_bytes()),
            Self::F64 => out.extend_from_slice(&v.to_le_bytes()),
        }
    }
}

/// What to write in a synthetic GeoTIFF.
#[derive(Clone, Debug, PartialEq)]
pub struct GeoTiffSpec {
    /// Columns.
    pub width: usize,
    /// Rows.
    pub height: usize,
    /// Longitude of the tie point (pixel (0, 0)'s corner for `Area`, centre for
    /// `Point`), degrees.
    pub west_deg: f64,
    /// Latitude of the tie point, degrees.
    pub north_deg: f64,
    /// Pixel width, degrees.
    pub dlon_deg: f64,
    /// Pixel height, degrees.
    pub dlat_deg: f64,
    /// Raster type.
    pub raster: RasterType,
    /// Sample type.
    pub sample: SampleType,
    /// GDAL_NODATA text, if any.
    pub nodata: Option<String>,
    /// GeoKey entries `(key, location, count, value)`, written in this order after
    /// the header (sorted by key in a conforming file).
    pub geokeys: Vec<[u16; 4]>,
    /// GeoDoubleParamsTag values.
    pub double_params: Vec<f64>,
    /// GeoAsciiParamsTag text.
    pub ascii_params: String,
    /// Square tiles of this size instead of one strip.
    pub tile: Option<usize>,
    /// The vertical transform: `ScaleZ` (third pixel scale) and the tie point's K and
    /// Z (default all 0, as GDAL writes).
    pub vertical: [f64; 3],
}

impl GeoTiffSpec {
    /// A geographic WGS84 raster with EGM96 heights in metres: `GTModelType` 2,
    /// `GTRasterType`, `GeographicType` 4326, angular unit degree, `VerticalCSType`
    /// 5773 and `VerticalUnits` 9001.
    pub fn geographic(
        width: usize,
        height: usize,
        west_deg: f64,
        north_deg: f64,
        dlon_deg: f64,
        dlat_deg: f64,
        raster: RasterType,
    ) -> Self {
        let rt = match raster {
            RasterType::Area => 1,
            RasterType::Point => 2,
        };
        Self {
            width,
            height,
            west_deg,
            north_deg,
            dlon_deg,
            dlat_deg,
            raster,
            sample: SampleType::I16,
            nodata: None,
            geokeys: vec![
                [1024, 0, 1, 2],
                [1025, 0, 1, rt],
                [2048, 0, 1, 4326],
                [2054, 0, 1, 9102],
                [4096, 0, 1, 5773],
                [4099, 0, 1, 9001],
            ],
            double_params: Vec::new(),
            ascii_params: String::new(),
            tile: None,
            vertical: [0.0; 3],
        }
    }

    /// Replaces (or with `None` removes) the GeoKey `key`.
    pub fn set_key(&mut self, key: u16, value: Option<u16>) {
        self.geokeys.retain(|k| k[0] != key);
        if let Some(v) = value {
            self.geokeys.push([key, 0, 1, v]);
            self.geokeys.sort_by_key(|k| k[0]);
        }
    }

    /// Geographic coordinates (lat, lon) of pixel (row, col)'s post.
    pub fn post(&self, row: usize, col: usize) -> (f64, f64) {
        let off = match self.raster {
            RasterType::Area => 0.5,
            RasterType::Point => 0.0,
        };
        (
            self.north_deg - (row as f64 + off) * self.dlat_deg,
            self.west_deg + (col as f64 + off) * self.dlon_deg,
        )
    }
}

enum Val {
    Short(Vec<u16>),
    Long(Vec<u32>),
    Double(Vec<f64>),
    Ascii(String),
}

impl Val {
    fn bytes(&self) -> (u16, u32, Vec<u8>) {
        match self {
            Self::Short(v) => (
                3,
                v.len() as u32,
                v.iter().flat_map(|x| x.to_le_bytes()).collect(),
            ),
            Self::Long(v) => (
                4,
                v.len() as u32,
                v.iter().flat_map(|x| x.to_le_bytes()).collect(),
            ),
            Self::Double(v) => (
                12,
                v.len() as u32,
                v.iter().flat_map(|x| x.to_le_bytes()).collect(),
            ),
            Self::Ascii(s) => {
                let mut b = s.as_bytes().to_vec();
                b.push(0);
                (2, b.len() as u32, b)
            }
        }
    }
}

/// A complete GeoTIFF for `spec`, with the value of pixel (row, col) from
/// `value(lat_deg, lon_deg)` at its post (rows from north to south).
pub fn geotiff_bytes(spec: &GeoTiffSpec, value: impl Fn(f64, f64) -> f64) -> Vec<u8> {
    let bps = usize::from(spec.sample.bits() / 8);
    // Image data: chunks (one strip, or tiles row-major, padded to full tiles).
    let pixel = |r: usize, c: usize, out: &mut Vec<u8>| {
        if r < spec.height && c < spec.width {
            let (lat, lon) = spec.post(r, c);
            spec.sample.encode(value(lat, lon), out);
        } else {
            out.extend(std::iter::repeat_n(0_u8, bps));
        }
    };
    let mut chunks: Vec<Vec<u8>> = Vec::new();
    match spec.tile {
        None => {
            let mut s = Vec::with_capacity(spec.width * spec.height * bps);
            for r in 0..spec.height {
                for c in 0..spec.width {
                    pixel(r, c, &mut s);
                }
            }
            chunks.push(s);
        }
        Some(t) => {
            for tr in 0..spec.height.div_ceil(t) {
                for tc in 0..spec.width.div_ceil(t) {
                    let mut s = Vec::with_capacity(t * t * bps);
                    for r in tr * t..(tr + 1) * t {
                        for c in tc * t..(tc + 1) * t {
                            pixel(r, c, &mut s);
                        }
                    }
                    chunks.push(s);
                }
            }
        }
    }
    let data_start = 8_u32;
    let mut offsets = Vec::new();
    let mut at = data_start;
    for c in &chunks {
        offsets.push(at);
        at += c.len() as u32;
        at += at % 2;
    }
    let counts: Vec<u32> = chunks.iter().map(|c| c.len() as u32).collect();

    let (tie_i, tie_j) = (0.0, 0.0);
    let mut geokeys = vec![1_u16, 1, 0, spec.geokeys.len() as u16];
    for k in &spec.geokeys {
        geokeys.extend_from_slice(k);
    }
    let mut tags: Vec<(u16, Val)> = vec![
        (256, Val::Long(vec![spec.width as u32])),
        (257, Val::Long(vec![spec.height as u32])),
        (258, Val::Short(vec![spec.sample.bits()])),
        (259, Val::Short(vec![1])),
        (262, Val::Short(vec![1])),
        (277, Val::Short(vec![1])),
        (284, Val::Short(vec![1])),
        (339, Val::Short(vec![spec.sample.format()])),
        (
            33550,
            Val::Double(vec![spec.dlon_deg, spec.dlat_deg, spec.vertical[0]]),
        ),
        (
            33922,
            Val::Double(vec![
                tie_i,
                tie_j,
                spec.vertical[1],
                spec.west_deg,
                spec.north_deg,
                spec.vertical[2],
            ]),
        ),
        (34735, Val::Short(geokeys)),
    ];
    match spec.tile {
        None => {
            tags.push((273, Val::Long(offsets.clone())));
            tags.push((278, Val::Long(vec![spec.height as u32])));
            tags.push((279, Val::Long(counts)));
        }
        Some(t) => {
            tags.push((322, Val::Long(vec![t as u32])));
            tags.push((323, Val::Long(vec![t as u32])));
            tags.push((324, Val::Long(offsets.clone())));
            tags.push((325, Val::Long(counts)));
        }
    }
    if !spec.double_params.is_empty() {
        tags.push((34736, Val::Double(spec.double_params.clone())));
    }
    if !spec.ascii_params.is_empty() {
        tags.push((34737, Val::Ascii(spec.ascii_params.clone())));
    }
    if let Some(n) = &spec.nodata {
        tags.push((42113, Val::Ascii(n.clone())));
    }
    tags.sort_by_key(|t| t.0);

    let ifd_at = at + at % 2;
    let ifd_len = 2 + 12 * tags.len() as u32 + 4;
    let mut extra_at = ifd_at + ifd_len;
    let mut ifd = Vec::new();
    let mut extra = Vec::new();
    ifd.extend_from_slice(&(tags.len() as u16).to_le_bytes());
    for (tag, v) in &tags {
        let (ty, count, bytes) = v.bytes();
        ifd.extend_from_slice(&tag.to_le_bytes());
        ifd.extend_from_slice(&ty.to_le_bytes());
        ifd.extend_from_slice(&count.to_le_bytes());
        if bytes.len() <= 4 {
            let mut b = bytes.clone();
            b.resize(4, 0);
            ifd.extend_from_slice(&b);
        } else {
            ifd.extend_from_slice(&extra_at.to_le_bytes());
            extra.extend_from_slice(&bytes);
            extra_at += bytes.len() as u32;
            if extra_at % 2 == 1 {
                extra.push(0);
                extra_at += 1;
            }
        }
    }
    ifd.extend_from_slice(&0_u32.to_le_bytes());

    let mut out = Vec::new();
    out.extend_from_slice(b"II");
    out.extend_from_slice(&42_u16.to_le_bytes());
    out.extend_from_slice(&ifd_at.to_le_bytes());
    for (c, &o) in chunks.iter().zip(&offsets) {
        out.resize(o as usize, 0);
        out.extend_from_slice(c);
    }
    out.resize(ifd_at as usize, 0);
    out.extend_from_slice(&ifd);
    out.extend_from_slice(&extra);
    out
}
