//! In-house DTED reader for Levels 0, 1 and 2 (MIL-PRF-89020B, contracts §25.1).
//!
//! A DTED file is three fixed-length ASCII headers followed by one data record per
//! longitude line:
//!
//! | Part | Bytes | Content |
//! | --- | --- | --- |
//! | UHL | 80 | `UHL1`, origin (SW corner), intervals, counts |
//! | DSI | 648 | `DSI`, security, product level `DTEDn`, datums, corners, intervals, counts |
//! | ACC | 2700 | `ACC`, absolute and relative accuracies |
//! | records | n_lon × (12 + 2·n_lat) | one per longitude line, west to east |
//!
//! A record is the sentinel `0xAA` (octal 252), a 3-byte data block count, a 2-byte
//! longitude count, a 2-byte latitude count (0), n_lat big-endian signed-magnitude
//! elevations in metres from south to north (−32767 is void), and a 4-byte checksum:
//! the unsigned sum of every preceding byte of the record.
//!
//! Latitude spacing is 30″, 3″ and 1″ for Levels 0, 1 and 2. Longitude spacing grows
//! with latitude: the latitude spacing times 1 (zone I, 0–50°), 2 (II, 50–70°),
//! 3 (III, 70–75°), 4 (IV, 75–80°) or 6 (V, 80–90°), where a cell's zone is that of its
//! edge nearer the equator. Every cell covers one degree, so n = 1°/interval + 1 posts
//! in each direction, edge posts shared with the neighbouring cell.
//!
//! The reader checks every one of these rules and the agreement between UHL and DSI
//! (origin, corners, intervals, counts), requires the WGS84 horizontal datum and an
//! MSL vertical datum, and verifies every record's sentinel, counts and checksum.

use crate::error::TerrainError;
use crate::grid::PostGrid;

/// User header label length.
pub const UHL_LEN: usize = 80;
/// Data set identification record length.
pub const DSI_LEN: usize = 648;
/// Accuracy description record length.
pub const ACC_LEN: usize = 2700;
/// Offset of the first data record.
pub const HEADER_LEN: usize = UHL_LEN + DSI_LEN + ACC_LEN;
/// Data record sentinel (octal 252).
pub const SENTINEL: u8 = 0xAA;
/// Void elevation (signed magnitude 0xFFFF).
pub const VOID: i16 = -32767;

/// Tenths of an arcsecond per degree.
const TENTHS_PER_DEG: u32 = 36_000;

/// The latitude spacing of a level, tenths of an arcsecond.
pub fn lat_interval_tenths(level: u8) -> Option<u32> {
    match level {
        0 => Some(300),
        1 => Some(30),
        2 => Some(10),
        _ => None,
    }
}

/// The longitude-spacing multiplier of the zone of a one-degree cell whose south edge
/// is `south_deg` (zones I–V by the edge nearer the equator).
pub fn zone_multiplier(south_deg: i32) -> u32 {
    let near = if south_deg >= 0 {
        south_deg
    } else {
        -(south_deg + 1)
    };
    match near {
        0..50 => 1,
        50..70 => 2,
        70..75 => 3,
        75..80 => 4,
        _ => 6,
    }
}

/// The header of a DTED file: what the tile index needs, without the data records.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DtedHeader {
    /// Product level (0, 1 or 2) from the DSI series designator.
    pub level: u8,
    /// South-west corner latitude, whole degrees.
    pub south_deg: i32,
    /// South-west corner longitude, whole degrees.
    pub west_deg: i32,
    /// Latitude spacing, tenths of an arcsecond.
    pub lat_interval_tenths: u32,
    /// Longitude spacing, tenths of an arcsecond.
    pub lon_interval_tenths: u32,
    /// Posts per longitude line (rows).
    pub lat_points: usize,
    /// Longitude lines (columns).
    pub lon_lines: usize,
    /// DSI vertical datum (`MSL` or `E96`).
    pub vertical_datum: String,
    /// DSI horizontal datum (`WGS84`).
    pub horizontal_datum: String,
    /// UHL security code.
    pub security: String,
    /// DSI unique reference number.
    pub unique_ref: String,
    /// DSI edition number.
    pub edition: String,
    /// DSI partial-cell indicator (`00` complete, `01`–`99` percent coverage).
    pub partial_cell: String,
    /// UHL absolute vertical accuracy, metres (`None` for `NA`).
    pub vertical_accuracy_m: Option<u32>,
    /// ACC absolute horizontal accuracy, metres (`None` for `NA`).
    pub acc_horizontal_m: Option<u32>,
    /// ACC absolute vertical accuracy, metres (`None` for `NA`).
    pub acc_vertical_m: Option<u32>,
}

impl DtedHeader {
    /// The file length this header implies.
    pub fn file_len(&self) -> usize {
        HEADER_LEN + self.lon_lines * self.record_len()
    }

    /// The length of one data record.
    pub fn record_len(&self) -> usize {
        12 + 2 * self.lat_points
    }

    /// The posts' grid geometry (no data).
    pub fn grid_shape(&self) -> (f64, f64, f64, f64, usize, usize) {
        (
            f64::from(self.south_deg),
            f64::from(self.west_deg),
            f64::from(self.lat_interval_tenths) / f64::from(TENTHS_PER_DEG),
            f64::from(self.lon_interval_tenths) / f64::from(TENTHS_PER_DEG),
            self.lat_points,
            self.lon_lines,
        )
    }
}

fn err<T>(m: impl Into<String>) -> Result<T, TerrainError> {
    Err(TerrainError::Dted(m.into()))
}

fn field<'a>(rec: &'a [u8], at: usize, len: usize, what: &str) -> Result<&'a str, TerrainError> {
    let b = rec
        .get(at..at + len)
        .ok_or_else(|| TerrainError::Dted(format!("{what}: record too short")))?;
    std::str::from_utf8(b)
        .ok()
        .filter(|s| s.is_ascii())
        .ok_or_else(|| TerrainError::Dted(format!("{what}: not ASCII")))
}

fn digits(s: &str, what: &str) -> Result<u32, TerrainError> {
    if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
        return err(format!("{what} {s:?} is not a decimal number"));
    }
    s.parse()
        .map_err(|_| TerrainError::Dted(format!("{what} {s:?} is out of range")))
}

/// An accuracy field: digits (metres) or `NA`, padded with spaces on either side (the
/// UHL field is right-justified by the specification; producers differ).
fn accuracy(s: &str, what: &str) -> Result<Option<u32>, TerrainError> {
    let t = s.trim_matches(' ');
    if t == "NA" {
        return Ok(None);
    }
    digits(t, what).map(Some)
}

/// An angle `D…DMMSS[.S]H` in tenths of an arcsecond, signed by the hemisphere.
fn angle(
    s: &str,
    deg_digits: usize,
    tenths: bool,
    pos: u8,
    neg: u8,
    what: &str,
) -> Result<i64, TerrainError> {
    let b = s.as_bytes();
    let want = deg_digits + 4 + if tenths { 2 } else { 0 } + 1;
    if b.len() != want {
        return err(format!("{what} {s:?} must have {want} characters"));
    }
    let hemi = b[want - 1];
    let sign = if hemi == pos {
        1
    } else if hemi == neg {
        -1
    } else {
        return err(format!(
            "{what} {s:?} must end in {} or {}",
            pos as char, neg as char
        ));
    };
    let d = digits(&s[..deg_digits], what)?;
    let m = digits(&s[deg_digits..deg_digits + 2], what)?;
    let sec = digits(&s[deg_digits + 2..deg_digits + 4], what)?;
    let tenth = if tenths {
        if b[deg_digits + 4] != b'.' {
            return err(format!(
                "{what} {s:?} needs a decimal point before the tenths"
            ));
        }
        digits(&s[deg_digits + 5..deg_digits + 6], what)?
    } else {
        0
    };
    if m >= 60 || sec >= 60 {
        return err(format!("{what} {s:?} has minutes or seconds of 60 or more"));
    }
    let total = i64::from(d) * 36_000 + i64::from(m) * 600 + i64::from(sec) * 10 + i64::from(tenth);
    Ok(sign * total)
}

fn lat(s: &str, deg_digits: usize, tenths: bool, what: &str) -> Result<i64, TerrainError> {
    let v = angle(s, deg_digits, tenths, b'N', b'S', what)?;
    if v.abs() > 90 * 36_000 {
        return err(format!("{what} {s:?} is beyond 90°"));
    }
    Ok(v)
}

fn lon(s: &str, tenths: bool, what: &str) -> Result<i64, TerrainError> {
    let v = angle(s, 3, tenths, b'E', b'W', what)?;
    if v.abs() > 180 * 36_000 {
        return err(format!("{what} {s:?} is beyond 180°"));
    }
    Ok(v)
}

/// Parses and validates the three headers (the first [`HEADER_LEN`] bytes) of a file
/// of `file_len` bytes.
pub fn parse_header(head: &[u8], file_len: usize) -> Result<DtedHeader, TerrainError> {
    if head.len() < HEADER_LEN {
        return err(format!(
            "the file is {} bytes, shorter than its {HEADER_LEN}-byte headers",
            head.len()
        ));
    }
    let uhl = &head[..UHL_LEN];
    let dsi = &head[UHL_LEN..UHL_LEN + DSI_LEN];
    let acc = &head[UHL_LEN + DSI_LEN..HEADER_LEN];

    // UHL.
    if field(uhl, 0, 4, "UHL")? != "UHL1" {
        return err("the file does not start with the user header label UHL1");
    }
    let origin_lon = lon(
        field(uhl, 4, 8, "UHL longitude of origin")?,
        false,
        "UHL longitude of origin",
    )?;
    let origin_lat = lat(
        field(uhl, 12, 8, "UHL latitude of origin")?,
        3,
        false,
        "UHL latitude of origin",
    )?;
    let lon_int = digits(
        field(uhl, 20, 4, "UHL longitude interval")?,
        "UHL longitude interval",
    )?;
    let lat_int = digits(
        field(uhl, 24, 4, "UHL latitude interval")?,
        "UHL latitude interval",
    )?;
    let vertical_accuracy_m = accuracy(
        field(uhl, 28, 4, "UHL vertical accuracy")?,
        "UHL vertical accuracy",
    )?;
    let security = field(uhl, 32, 3, "UHL security code")?
        .trim_end()
        .to_owned();
    let lon_lines = digits(
        field(uhl, 47, 4, "UHL number of longitude lines")?,
        "UHL number of longitude lines",
    )? as usize;
    let lat_points = digits(
        field(uhl, 51, 4, "UHL number of latitude points")?,
        "UHL number of latitude points",
    )? as usize;
    let multiple = field(uhl, 55, 1, "UHL multiple accuracy")?;
    if multiple != "0" && multiple != "1" {
        return err(format!(
            "UHL multiple-accuracy flag {multiple:?} must be 0 or 1"
        ));
    }

    // DSI.
    if field(dsi, 0, 3, "DSI")? != "DSI" {
        return err("the data set identification record does not start with DSI");
    }
    let class = field(dsi, 3, 1, "DSI security classification")?;
    if !matches!(class, "S" | "C" | "U" | "R") {
        return err(format!(
            "DSI security classification {class:?} must be S, C, U or R"
        ));
    }
    let series = field(dsi, 59, 5, "DSI series designator")?;
    let level = match series {
        "DTED0" => 0,
        "DTED1" => 1,
        "DTED2" => 2,
        other => {
            return err(format!(
                "DSI series designator {other:?} is not DTED0, DTED1 or DTED2"
            ));
        }
    };
    let unique_ref = field(dsi, 64, 15, "DSI unique reference")?
        .trim_end()
        .to_owned();
    let edition = field(dsi, 87, 2, "DSI edition")?.to_owned();
    let vertical_datum = field(dsi, 141, 3, "DSI vertical datum")?.to_owned();
    if vertical_datum != "MSL" && vertical_datum != "E96" {
        return err(format!(
            "DSI vertical datum {vertical_datum:?} is not MSL or E96 (only mean-sea-level heights are supported)"
        ));
    }
    let horizontal_datum = field(dsi, 144, 5, "DSI horizontal datum")?.to_owned();
    if horizontal_datum != "WGS84" {
        return err(format!(
            "DSI horizontal datum {horizontal_datum:?} is not WGS84"
        ));
    }
    let dsi_origin_lat = lat(
        field(dsi, 185, 9, "DSI latitude of origin")?,
        2,
        true,
        "DSI latitude of origin",
    )?;
    let dsi_origin_lon = lon(
        field(dsi, 194, 10, "DSI longitude of origin")?,
        true,
        "DSI longitude of origin",
    )?;
    let corner = |at_lat: usize, what: &str| -> Result<(i64, i64), TerrainError> {
        Ok((
            lat(field(dsi, at_lat, 7, what)?, 2, false, what)?,
            lon(field(dsi, at_lat + 7, 8, what)?, false, what)?,
        ))
    };
    let sw = corner(204, "DSI south-west corner")?;
    let nw = corner(219, "DSI north-west corner")?;
    let ne = corner(234, "DSI north-east corner")?;
    let se = corner(249, "DSI south-east corner")?;
    let dsi_lat_int = digits(
        field(dsi, 273, 4, "DSI latitude interval")?,
        "DSI latitude interval",
    )?;
    let dsi_lon_int = digits(
        field(dsi, 277, 4, "DSI longitude interval")?,
        "DSI longitude interval",
    )?;
    let dsi_lat_lines = digits(
        field(dsi, 281, 4, "DSI number of latitude lines")?,
        "DSI number of latitude lines",
    )? as usize;
    let dsi_lon_lines = digits(
        field(dsi, 285, 4, "DSI number of longitude lines")?,
        "DSI number of longitude lines",
    )? as usize;
    let partial_cell = field(dsi, 289, 2, "DSI partial cell indicator")?.to_owned();
    digits(&partial_cell, "DSI partial cell indicator")?;

    // ACC.
    if field(acc, 0, 3, "ACC")? != "ACC" {
        return err("the accuracy description record does not start with ACC");
    }
    let acc_horizontal_m = accuracy(
        field(acc, 3, 4, "ACC absolute horizontal accuracy")?,
        "ACC absolute horizontal accuracy",
    )?;
    let acc_vertical_m = accuracy(
        field(acc, 7, 4, "ACC absolute vertical accuracy")?,
        "ACC absolute vertical accuracy",
    )?;
    accuracy(
        field(acc, 11, 4, "ACC relative horizontal accuracy")?,
        "ACC relative horizontal accuracy",
    )?;
    accuracy(
        field(acc, 15, 4, "ACC relative vertical accuracy")?,
        "ACC relative vertical accuracy",
    )?;

    // One-degree cell on whole degrees.
    if origin_lat % 36_000 != 0 || origin_lon % 36_000 != 0 {
        return err(
            "the UHL origin is not on a whole degree (only one-degree cells are supported)",
        );
    }
    let south_deg = (origin_lat / 36_000) as i32;
    let west_deg = (origin_lon / 36_000) as i32;
    if !(-90..90).contains(&south_deg) || !(-180..180).contains(&west_deg) {
        return err(format!(
            "the cell origin {south_deg}°, {west_deg}° is not a valid cell"
        ));
    }

    // Spacing by level and zone.
    let base = lat_interval_tenths(level).unwrap_or(0);
    let want_lon = base * zone_multiplier(south_deg);
    if lat_int != base {
        return err(format!(
            "UHL latitude interval {lat_int} (tenths of an arcsecond) is not the Level {level} spacing {base}"
        ));
    }
    if lon_int != want_lon {
        return err(format!(
            "UHL longitude interval {lon_int} (tenths of an arcsecond) is not {want_lon}, the Level {level} spacing for a cell at {south_deg}° (zone multiplier {})",
            zone_multiplier(south_deg)
        ));
    }
    let want_rows = (TENTHS_PER_DEG / lat_int) as usize + 1;
    let want_cols = (TENTHS_PER_DEG / lon_int) as usize + 1;
    if lat_points != want_rows || lon_lines != want_cols {
        return err(format!(
            "UHL counts are {lon_lines} longitude lines × {lat_points} latitude points; a one-degree Level {level} cell at {south_deg}° has {want_cols} × {want_rows}"
        ));
    }

    // UHL and DSI agree.
    if dsi_lat_int != lat_int || dsi_lon_int != lon_int {
        return err("DSI intervals differ from the UHL intervals");
    }
    if dsi_lat_lines != lat_points || dsi_lon_lines != lon_lines {
        return err("DSI numbers of latitude and longitude lines differ from the UHL counts");
    }
    if (dsi_origin_lat, dsi_origin_lon) != (origin_lat, origin_lon) {
        return err("the DSI origin differs from the UHL origin");
    }
    let deg = 36_000;
    let want = [
        (sw, (origin_lat, origin_lon), "south-west"),
        (nw, (origin_lat + deg, origin_lon), "north-west"),
        (ne, (origin_lat + deg, origin_lon + deg), "north-east"),
        (se, (origin_lat, origin_lon + deg), "south-east"),
    ];
    for (got, w, name) in want {
        if got != w {
            return err(format!(
                "the DSI {name} corner does not match a one-degree cell at the UHL origin"
            ));
        }
    }

    let header = DtedHeader {
        level,
        south_deg,
        west_deg,
        lat_interval_tenths: lat_int,
        lon_interval_tenths: lon_int,
        lat_points,
        lon_lines,
        vertical_datum,
        horizontal_datum,
        security,
        unique_ref,
        edition,
        partial_cell,
        vertical_accuracy_m,
        acc_horizontal_m,
        acc_vertical_m,
    };
    if file_len != header.file_len() {
        return err(format!(
            "the file is {file_len} bytes; its headers describe {} ({} records of {} bytes after {HEADER_LEN})",
            header.file_len(),
            header.lon_lines,
            header.record_len()
        ));
    }
    Ok(header)
}

/// Decodes one signed-magnitude elevation.
pub fn decode_elevation(hi: u8, lo: u8) -> i16 {
    let raw = u16::from_be_bytes([hi, lo]);
    let mag = (raw & 0x7FFF) as i16;
    if raw & 0x8000 != 0 { -mag } else { mag }
}

/// A parsed DTED file.
#[derive(Clone, Debug, PartialEq)]
pub struct DtedTile {
    /// The headers.
    pub header: DtedHeader,
    /// The posts (void posts NaN).
    pub grid: PostGrid,
}

/// Parses and validates a whole DTED file.
pub fn parse(bytes: &[u8]) -> Result<DtedTile, TerrainError> {
    let header = parse_header(bytes, bytes.len())?;
    let (rows, cols) = (header.lat_points, header.lon_lines);
    let rec_len = header.record_len();
    let mut posts = vec![0.0_f32; rows * cols];
    for c in 0..cols {
        let rec = &bytes[HEADER_LEN + c * rec_len..HEADER_LEN + (c + 1) * rec_len];
        if rec[0] != SENTINEL {
            return err(format!(
                "data record {c} starts with 0x{:02X}, not the sentinel 0xAA",
                rec[0]
            ));
        }
        let block = u32::from_be_bytes([0, rec[1], rec[2], rec[3]]);
        let lon_count = u16::from_be_bytes([rec[4], rec[5]]);
        let lat_count = u16::from_be_bytes([rec[6], rec[7]]);
        if block as usize != c || usize::from(lon_count) != c || lat_count != 0 {
            return err(format!(
                "data record {c} has block count {block}, longitude count {lon_count} and latitude count {lat_count} (expected {c}, {c}, 0)"
            ));
        }
        let body = rec_len - 4;
        let sum = rec[..body]
            .iter()
            .fold(0_u32, |s, &b| s.wrapping_add(u32::from(b)));
        let stored = u32::from_be_bytes([rec[body], rec[body + 1], rec[body + 2], rec[body + 3]]);
        if sum != stored {
            return err(format!(
                "data record {c} checksum is {stored}, but its bytes sum to {sum}"
            ));
        }
        for r in 0..rows {
            let e = decode_elevation(rec[8 + 2 * r], rec[9 + 2 * r]);
            posts[r * cols + c] = if e == VOID { f32::NAN } else { f32::from(e) };
        }
    }
    let (south_deg, west_deg, dlat_deg, dlon_deg, _, _) = header.grid_shape();
    Ok(DtedTile {
        header,
        grid: PostGrid {
            south_deg,
            west_deg,
            dlat_deg,
            dlon_deg,
            rows,
            cols,
            posts,
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zones_follow_the_edge_nearer_the_equator() {
        for (south, m) in [
            (0, 1),
            (49, 1),
            (-50, 1),
            (50, 2),
            (-51, 2),
            (69, 2),
            (70, 3),
            (-75, 3),
            (75, 4),
            (79, 4),
            (-80, 4),
            (80, 6),
            (89, 6),
            (-90, 6),
        ] {
            assert_eq!(zone_multiplier(south), m, "cell at {south}°");
        }
    }

    #[test]
    fn signed_magnitude_elevations() {
        assert_eq!(decode_elevation(0x00, 0x64), 100);
        assert_eq!(decode_elevation(0x80, 0x64), -100);
        assert_eq!(decode_elevation(0xFF, 0xFF), VOID);
        assert_eq!(decode_elevation(0x80, 0x00), 0);
        assert_eq!(decode_elevation(0x7F, 0xFF), 32767);
    }

    #[test]
    fn angles_parse_with_hemispheres() {
        assert_eq!(lat("0340000N", 3, false, "x").unwrap(), 34 * 36_000);
        assert_eq!(
            lat("0343015S", 3, false, "x").unwrap(),
            -(34 * 36_000 + 30 * 600 + 150)
        );
        assert_eq!(lat("340000.5N", 2, true, "x").unwrap(), 34 * 36_000 + 5);
        assert_eq!(lon("0350000W", false, "x").unwrap(), -35 * 36_000);
        assert!(lat("0346000N", 3, false, "x").is_err());
        assert!(lat("0340000E", 3, false, "x").is_err());
        assert!(lat("0910000N", 3, false, "x").is_err());
        assert!(lon("1810000E", false, "x").is_err());
    }
}
