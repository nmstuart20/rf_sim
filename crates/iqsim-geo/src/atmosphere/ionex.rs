//! IONEX 1.0 and 1.1 single-shell vertical TEC maps.

use crate::GeoError;
use sgp4::chrono::NaiveDate;

/// The grid cell and map interval of an evaluation, packed. It changes exactly where
/// the interpolation's slope can.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IonexCell(pub u32);

#[derive(Clone, Debug, PartialEq)]
struct Map {
    epoch: i64,
    // Per latitude row: the exponent may change between rows.
    scales: Vec<f64>,
    // Keep the sentinel unscaled, including when the exponent changes.
    values: Vec<u32>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Axis {
    start: f64,
    step: f64,
    len: usize,
}

/// Parsed single-shell vertical TEC maps.
#[derive(Clone, Debug, PartialEq)]
pub struct Ionex {
    radius_m: f64,
    height_m: f64,
    lat: Axis,
    lon: Axis,
    maps: Vec<Map>,
    max_tec: f64,
}

type Parsed<T> = Result<T, String>;

struct Schedule {
    first: i64,
    last: i64,
    interval: i64,
    count: usize,
}

struct Reader<'a> {
    lines: std::str::Lines<'a>,
    line: usize,
}

fn number<T: std::str::FromStr>(s: &str) -> Parsed<T> {
    s.trim()
        .parse()
        .map_err(|_| format!("invalid number {s:?}"))
}

// Grid definitions are 2X,3F6.1 or 2X,5F6.1. Adjacent negatives need no space.
fn grid<const N: usize>(data: &str) -> Parsed<[f64; N]> {
    let mut fields = [0.0_f64; N];
    let end = 2 + 6 * N;
    if !data[..2].trim().is_empty() || !data[end..].trim().is_empty() {
        return Err("expected fixed-column grid definition".into());
    }
    for (field, start) in fields.iter_mut().zip((2..end).step_by(6)) {
        *field = number(&data[start..start + 6])?;
        if !field.is_finite()
            || (*field * 10.0 - f64::from(tenths(*field))).abs() > 1e-6
            || field.abs() > 9999.9
        {
            return Err("expected finite F6.1 grid value".into());
        }
    }
    Ok(fields)
}

/// A grid value in whole tenths. Decimal tenths such as 1.1 are inexact in binary.
fn tenths(x: f64) -> i32 {
    libm::round(x * 10.0) as i32
}

fn epoch(data: &str) -> Parsed<i64> {
    let mut fields = [0_i32; 6];
    for (field, start) in fields.iter_mut().zip((0..36).step_by(6)) {
        *field = number(&data[start..start + 6])?;
    }
    let [year, month, day, hour, minute, second] = fields;
    if !(1..=9999).contains(&year) || !data[36..].trim().is_empty() {
        return Err("invalid UTC epoch".into());
    }
    // Midnight may be written as 24 h of the day it ends.
    let midnight = (hour, minute, second) == (24, 0, 0);
    let hour = if midnight { 0 } else { hour };
    NaiveDate::from_ymd_opt(year, month as u32, day as u32)
        .and_then(|d| if midnight { d.succ_opt() } else { Some(d) })
        .and_then(|d| d.and_hms_opt(hour as u32, minute as u32, second as u32))
        .map(|d| d.and_utc().timestamp())
        .ok_or_else(|| "invalid UTC epoch".into())
}

fn integer(data: &str) -> Parsed<i64> {
    if !data[6..].trim().is_empty() {
        return Err("expected I6 integer".into());
    }
    number(&data[..6])
}

fn scale(data: &str) -> Parsed<f64> {
    let scale = libm::exp10(integer(data)? as f64);
    if scale == 0.0 || !(scale * 99999.0).is_finite() {
        return Err("EXPONENT outside numeric range".into());
    }
    Ok(scale)
}

impl Axis {
    fn parse(data: &str) -> Parsed<Self> {
        let [start, end, step] = grid(data)?;
        // Integer tenths make validation independent of roundoff.
        let span = tenths(end) - tenths(start);
        let delta = tenths(step);
        if delta == 0 || span % delta != 0 || span / delta < 1 {
            return Err("inconsistent grid endpoints or step".into());
        }
        Ok(Self {
            start,
            step,
            len: (span / delta) as usize + 1,
        })
    }

    fn coord(self, index: usize) -> f64 {
        self.start + self.step * index as f64
    }
}

impl<'a> Reader<'a> {
    fn next(&mut self) -> Parsed<&'a str> {
        self.line += 1;
        let s = self.lines.next().ok_or("truncated file")?;
        if !s.is_ascii() || s.trim_end_matches(' ').len() > 80 || s.contains('\t') {
            return Err("expected an 80-column ASCII record".into());
        }
        Ok(s.trim_end_matches(' '))
    }

    fn record(&mut self) -> Parsed<(&'a str, &'a str)> {
        loop {
            let s = self.next()?;
            if s.len() <= 60 {
                return Err("missing label in columns 61–80".into());
            }
            let (data, label) = s.split_at(60);
            if label != "COMMENT" {
                return Ok((data, label));
            }
        }
    }

    fn parse(&mut self) -> Parsed<Ionex> {
        let (data, label) = self.record()?;
        if label != "IONEX VERSION / TYPE"
            || !matches!(data[..8].trim(), "1.0" | "1.1")
            || !data[8..20].trim().is_empty()
            || !data[20..40].starts_with('I')
        {
            return Err("expected IONEX VERSION / TYPE 1.0 or 1.1, type I".into());
        }
        let mut header = std::collections::BTreeMap::new();
        const REQUIRED: [&str; 10] = [
            "EPOCH OF FIRST MAP",
            "EPOCH OF LAST MAP",
            "INTERVAL",
            "# OF MAPS IN FILE",
            "MAPPING FUNCTION",
            "BASE RADIUS",
            "MAP DIMENSION",
            "HGT1 / HGT2 / DHGT",
            "LAT1 / LAT2 / DLAT",
            "LON1 / LON2 / DLON",
        ];
        loop {
            let (data, label) = self.record()?;
            match label {
                "END OF HEADER" => break,
                "IONEX VERSION / TYPE" => return Err("duplicate version".into()),
                "START OF TEC MAP" | "END OF FILE" => return Err("missing END OF HEADER".into()),
                "EXPONENT" => (),
                _ if REQUIRED.contains(&label) => (),
                _ => continue,
            }
            if header.insert(label, (self.line, data)).is_some() {
                return Err(format!("duplicate {label}"));
            }
        }
        for name in REQUIRED {
            if !header.contains_key(name) {
                return Err(format!("missing {name}"));
            }
        }
        // Report invalid header values at their own lines, then resume at the body.
        let end_header = self.line;
        let mut field = |name: &str| {
            let (line, data) = header[name];
            self.line = line;
            data
        };
        let first = epoch(field("EPOCH OF FIRST MAP"))?;
        let last = epoch(field("EPOCH OF LAST MAP"))?;
        let interval = integer(field("INTERVAL"))?;
        if interval < 0 {
            return Err("negative INTERVAL".into());
        }
        let count = integer(field("# OF MAPS IN FILE"))?;
        if !(2..=10_000).contains(&count) {
            return Err("expected 2 to 10000 TEC maps".into());
        }
        if !matches!(field("MAPPING FUNCTION").trim(), "NONE" | "COSZ" | "QFAC") {
            return Err("unsupported MAPPING FUNCTION".into());
        }
        let radius = field("BASE RADIUS");
        let radius_m = number::<f64>(&radius[..8])? * 1000.;
        if !radius[8..].trim().is_empty() || !radius_m.is_finite() || radius_m <= 0. {
            return Err("invalid BASE RADIUS".into());
        }
        if integer(field("MAP DIMENSION"))? != 2 {
            return Err("expected MAP DIMENSION 2".into());
        }
        let [height, end, step] = grid(field("HGT1 / HGT2 / DHGT"))?;
        if height <= 0. || height != end || step != 0. {
            return Err("expected a single shell".into());
        }
        let lat = Axis::parse(field("LAT1 / LAT2 / DLAT"))?;
        if lat.start.abs() > 90. || lat.coord(lat.len - 1).abs() > 90. + 1e-9 {
            return Err("latitude outside ±90 degrees".into());
        }
        let mut lon = Axis::parse(field("LON1 / LON2 / DLON"))?;
        let width = lon.len;
        let step = tenths(lon.step).unsigned_abs() as usize;
        if (width - 1) * step == 3600 {
            lon.len -= 1;
        }
        if lon.len * step != 3600 {
            return Err("longitude must cover 360 degrees".into());
        }
        if count as u64 * lat.len as u64 * width as u64 > 1 << 24 {
            return Err("more than 2^24 grid values".into());
        }
        if (count - 1) as u64 * (lat.len + 1) as u64 * lon.len as u64 * lon.len as u64 > 1 << 32 {
            return Err("grid cells do not fit in u32".into());
        }
        // An exponent holds for every following data block, across maps, until the next.
        let mut unit = if header.contains_key("EXPONENT") {
            scale(field("EXPONENT"))?
        } else {
            0.1
        };
        self.line = end_header;
        let schedule = Schedule {
            first,
            last,
            interval,
            count: count as usize,
        };
        let mut result = Ionex {
            radius_m,
            height_m: height * 1000.,
            lat,
            lon,
            maps: Vec::new(),
            max_tec: 0.,
        };
        loop {
            let (data, label) = self.record()?;
            match label {
                "END OF FILE" => break,
                "EXPONENT" => unit = scale(data)?,
                "START OF RMS MAP" | "START OF HEIGHT MAP" => {
                    let end = if label == "START OF RMS MAP" {
                        "END OF RMS MAP"
                    } else {
                        "END OF HEIGHT MAP"
                    };
                    loop {
                        let line = self.next()?;
                        let tag = line.get(60..).unwrap_or("");
                        if tag == end {
                            break;
                        }
                        if tag == "EXPONENT" {
                            unit = scale(&line[..60])?;
                        }
                        if tag.starts_with("START OF") || tag.starts_with("END OF") {
                            return Err(format!("expected {end}"));
                        }
                    }
                }
                "START OF TEC MAP" => {
                    let index = result.maps.len() + 1;
                    if index > count as usize || integer(data)? != index as i64 {
                        return Err(format!(
                            "unexpected TEC map number, expected {index} of {count}"
                        ));
                    }
                    let map = self.map(&result, width, &mut unit, &schedule)?;
                    for (row, scale) in map.values.chunks(result.lon.len).zip(&map.scales) {
                        let top = row.iter().filter(|v| **v != 9999).max();
                        result.max_tec = result
                            .max_tec
                            .max(top.map_or(0., |v| f64::from(*v) * scale));
                    }
                    result.maps.push(map);
                }
                _ => return Err(format!("unexpected {label}")),
            }
        }
        if result.maps.len() != count as usize {
            return Err("TEC map count mismatch".into());
        }
        for line in self.lines.by_ref() {
            self.line += 1;
            if !line.trim().is_empty() {
                return Err("data after END OF FILE".into());
            }
        }
        Ok(result)
    }

    fn map(
        &mut self,
        file: &Ionex,
        width: usize,
        unit: &mut f64,
        schedule: &Schedule,
    ) -> Parsed<Map> {
        let Schedule {
            first,
            last,
            interval,
            count,
        } = *schedule;
        let n = file.maps.len() + 1;
        let mut time = None;
        let mut scales = vec![0.; file.lat.len];
        let mut values = vec![0; file.lat.len * file.lon.len];
        let mut seen = vec![false; file.lat.len];
        loop {
            let (data, label) = self.record()?;
            match label {
                "EXPONENT" => *unit = scale(data)?,
                "EPOCH OF CURRENT MAP" if time.is_none() => {
                    let t = epoch(data)?;
                    if let Some(prev) = file.maps.last()
                        && (t <= prev.epoch || (interval != 0 && t - prev.epoch != interval))
                    {
                        return Err("non-increasing epoch or wrong INTERVAL".into());
                    }
                    if (n == 1 && t != first) || (n == count && t != last) {
                        return Err("map epoch differs from header".into());
                    }
                    time = Some(t);
                }
                "LAT/LON1/LON2/DLON/H" if time.is_some() => {
                    let [lat, start, end, step, height] = grid(data)?;
                    let row = libm::round((lat - file.lat.start) / file.lat.step) as usize;
                    if row >= file.lat.len
                        || (file.lat.coord(row) - lat).abs() > 1e-9
                        || seen[row]
                        || start != file.lon.start
                        || (file.lon.coord(width - 1) - end).abs() > 1e-9
                        || step != file.lon.step
                        || height * 1000. != file.height_m
                    {
                        return Err("duplicate or inconsistent TEC row".into());
                    }
                    seen[row] = true;
                    scales[row] = *unit;
                    let base = row * file.lon.len;
                    for x in (0..width).step_by(16) {
                        let line = self.next()?;
                        if line.len() != 5 * (width - x).min(16) {
                            return Err("expected 16I5 TEC row data".into());
                        }
                        for (i, field) in line.as_bytes().as_chunks::<5>().0.iter().enumerate() {
                            let v = number::<u32>(std::str::from_utf8(field).expect("ASCII"))
                                .map_err(|_| "expected nonnegative I5 TEC")?;
                            if x + i == file.lon.len {
                                if values[base] != v {
                                    return Err("duplicated meridians differ".into());
                                }
                            } else {
                                values[base + x + i] = v;
                            }
                        }
                    }
                }
                "END OF TEC MAP" => {
                    if integer(data)? != n as i64 || !seen.iter().all(|v| *v) {
                        return Err("incomplete or mismatched TEC map".into());
                    }
                    return Ok(Map {
                        epoch: time.ok_or("missing map epoch")?,
                        scales,
                        values,
                    });
                }
                _ => return Err(format!("unexpected {label} in TEC map {n}")),
            }
        }
    }
}

impl Ionex {
    /// Parse a single-shell IONEX text file.
    pub fn parse(text: &str) -> Result<Self, GeoError> {
        let mut reader = Reader {
            lines: text.lines(),
            line: 0,
        };
        reader
            .parse()
            .map_err(|why| GeoError::Io(format!("IONEX line {}: {why}", reader.line)))
    }

    /// Base radius, m.
    pub fn base_radius_m(&self) -> f64 {
        self.radius_m
    }

    /// Shell height above the base radius, m.
    pub fn shell_height_m(&self) -> f64 {
        self.height_m
    }

    /// Number of vertical TEC maps, excluding auxiliary maps.
    pub fn map_count(&self) -> usize {
        self.maps.len()
    }

    /// Largest vertical TEC of any map, TECU.
    pub fn max_vertical_tec(&self) -> f64 {
        self.max_tec
    }

    /// Epochs of the first and last map, UTC seconds since 1970.
    pub fn span_unix_s(&self) -> (i64, i64) {
        (self.maps[0].epoch, self.maps[self.maps.len() - 1].epoch)
    }

    /// Sun-fixed vertical TEC in TECU at a geocentric latitude and longitude (rad),
    /// at whole UTC seconds plus a fractional offset (which can span many seconds).
    /// Supplying a previous cell continues its polynomial across nearby boundaries.
    pub fn vertical_tec(
        &self,
        lat_rad: f64,
        lon_rad: f64,
        unix_s: i64,
        fraction_s: f64,
        cell: Option<IonexCell>,
    ) -> Result<(f64, IonexCell), GeoError> {
        let y = (lat_rad.to_degrees() - self.lat.start) / self.lat.step;
        let lon = lon_rad.to_degrees();
        if !y.is_finite() || !lon.is_finite() || !fraction_s.is_finite() {
            return Err(GeoError::NonFinite("IONEX coordinate or time"));
        }
        let (first, last) = self.span_unix_s();
        if unix_s.checked_sub(first).is_none() || unix_s.checked_sub(last).is_none() {
            return Err(GeoError::LightTime(
                "IONEX epoch difference overflows i64".into(),
            ));
        }
        let elapsed = |m: &Map| (unix_s - m.epoch) as f64 + fraction_s;
        let nx = self.lon.len;
        let ny = self.lat.len;
        // Mixed radix: interval, latitude (0 and ny are constant extensions),
        // then one independently rotated longitude per map.
        let (i, row, mut cols) = if let Some(IonexCell(id)) = cell {
            let id = id as usize;
            let q = id / nx / nx;
            let i = q / (ny + 1);
            if i >= self.maps.len() - 1 {
                return Err(GeoError::Io("invalid IONEX cell".into()));
            }
            (i, q % (ny + 1), [id / nx % nx, id % nx])
        } else {
            let next = self.maps.partition_point(|m| elapsed(m) >= 0.);
            let i = next.clamp(1, self.maps.len() - 1) - 1;
            let row = if y < 0. {
                0
            } else if y >= (ny - 1) as f64 {
                ny
            } else {
                y as usize + 1
            };
            (i, row, [0; 2])
        };
        let a = &self.maps[i];
        let b = &self.maps[i + 1];
        let dt = (b.epoch - a.epoch) as f64;
        let mut total = 0.;
        for (j, weight) in [-elapsed(b) / dt, elapsed(a) / dt].into_iter().enumerate() {
            let map = &self.maps[i + j];
            let x = ((lon + elapsed(map) / 240. - self.lon.start) / self.lon.step)
                .rem_euclid(nx as f64);
            if cell.is_none() {
                cols[j] = (x as usize) % nx;
            }
            if weight == 0. {
                continue;
            }
            let left = cols[j];
            // Nearest periodic image to the centre of this particular cell.
            let dx = x - left as f64;
            let fx = dx - nx as f64 * libm::round((dx - 0.5) / nx as f64);
            let top = row.saturating_sub(1);
            let fy = if row == 0 || row == ny {
                0.
            } else {
                y - top as f64
            };
            for (r, wy) in [(top, 1. - fy), (row, fy)] {
                for (c, wx) in [(left, 1. - fx), ((left + 1) % nx, fx)] {
                    if wx == 0. || wy == 0. {
                        continue;
                    }
                    let raw = map.values[r * nx + c];
                    if raw == 9999 {
                        return Err(GeoError::LightTime(format!(
                            "IONEX missing TEC at grid point ({}, {} deg), map {}",
                            self.lat.coord(r),
                            self.lon.coord(c),
                            i + j + 1
                        )));
                    }
                    total += weight * wy * wx * (raw as f64 * map.scales[r]);
                }
            }
        }
        let id = ((i * (ny + 1) + row) * nx + cols[0]) * nx + cols[1];
        Ok((total, IonexCell(id as u32)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FILE: &str = include_str!("../../tests/data/synthetic.ionex");
    const T: i64 = 1_767_225_600;

    #[test]
    fn sun_fixed_interpolation_and_extrapolation() {
        let f = Ionex::parse(FILE).unwrap();
        assert_eq!(f.span_unix_s(), (T, T + 7200));
        assert_eq!(f.map_count(), 3);
        assert_eq!(f.base_radius_m(), 6_371_000.);
        assert_eq!(f.shell_height_m(), 450_000.);
        let value = |lat: f64, lon: f64, t: f64| {
            f.vertical_tec(lat.to_radians(), lon.to_radians(), T, t, None)
                .unwrap()
                .0
        };
        for t in [-1., 0., 1800., 3600., 5400., 7200., 7201.] {
            assert!((value(30., 0., t) - (34. + 5. * t / 3600.)).abs() < 1e-10);
        }
        assert_eq!(value(90., 360., 0.), 39.);
        assert_eq!(value(-90., -360., 0.), 19.);
        // ±7.5 degrees on opposite sides of the seam with a steep final cell.
        assert!((value(0., 180., 1800.) - 25.875).abs() < 1e-10);
        assert!((value(0., 0., 1e-7) - 29. - 5e-7 / 3600.).abs() < 1e-13);
    }

    #[test]
    fn held_cells_join_at_every_edge() {
        let f = Ionex::parse(FILE).unwrap();
        let eval = |lat: f64, lon: f64, t, cell| {
            f.vertical_tec(lat.to_radians(), lon.to_radians(), T, t, cell)
                .unwrap()
        };
        for (lat, lon, t, dy, dx, dt) in [
            (60., 1., 100., 0.001, 0., 0.),
            (-60., 1., 100., 0.001, 0., 0.),
            (0., 1., 100., 0.001, 0., 0.),
            (1., 172.5, 1800., 0., 0.001, 0.),
            (1., -172.5, 1800., 0., 0.001, 0.),
            (1., -7.5, 1800., 0., 0.001, 0.),
            (1., 7.5, 1800., 0., 0.001, 0.),
            (1., 2., 3600., 0., 0., 0.001),
        ] {
            let a = eval(lat - dy, lon - dx, t - dt, None).1;
            let b = eval(lat + dy, lon + dx, t + dt, None).1;
            assert_ne!(a, b);
            let v = eval(lat, lon, t, None).0;
            for c in [a, b] {
                assert!((eval(lat, lon, t, Some(c)).0 - v).abs() < 1e-9);
                let lo = eval(lat - dy, lon - dx, t - dt, Some(c));
                let hi = eval(lat + dy, lon + dx, t + dt, Some(c));
                assert_eq!((lo.1, hi.1), (c, c));
                assert!(((lo.0 + hi.0) * 0.5 - v).abs() < 1e-9);
            }
        }
        assert!(eval(0., 0., 0., None).0 > 0.);
        assert!(
            f.vertical_tec(0., 0., T, 0., Some(IonexCell(u32::MAX)))
                .is_err()
        );
    }

    #[test]
    fn formats_and_missing_points() {
        let mut s = String::new();
        for line in FILE.lines() {
            let line = if line.len() == 15 { &line[..10] } else { line };
            s.push_str(&line.replace(" 180.0", " 160.0"));
            s.push_str("\r\n");
        }
        for mapping in ["NONE", "COSZ", "QFAC"] {
            let s = s
                .replace("NONE", mapping)
                .replacen("1.0 ", "1.1 ", 1)
                .replace("GPS", "MIX")
                .replace("  3600", "     0")
                .replace("  300  310", " 9999  310");
            let aux = format!(
                "START OF RMS MAP\r\n123\r\n{0:60}END OF RMS MAP\r\n{0:60}START OF HEIGHT MAP\r\n{0:60}END OF HEIGHT MAP\r\n{1:60}END OF FILE",
                "     1", ""
            );
            let s = s.replace("END OF FILE", &aux);
            let f = Ionex::parse(&s).unwrap();
            let err = f
                .vertical_tec(1.5, core::f64::consts::PI, T, 0., None)
                .unwrap_err()
                .to_string();
            assert!(err.contains("map 1") && err.contains("60, -180"));
            assert!(f.vertical_tec(0., 0., T, 0., None).is_ok());
            assert!(
                f.vertical_tec(1.5, core::f64::consts::PI, T, 3600., None)
                    .is_ok()
            );
        }
    }

    #[test]
    fn ascending_grid_irregular_epochs_and_local_scale() {
        // Move the middle map to 00:30, list rows opposite the header order
        // and supply a header scale distinct from map 2's override.
        let s = FILE
            .replace("  3600", "     0")
            .replace(
                "  2026     1     1     1     0     0",
                "  2026     1     1     0    30     0",
            )
            .replace("    60.0 -60.0 -60.0", "   -60.0  60.0  60.0")
            .replace("    -1  ", "    -2  ")
            .replace(
                "END OF HEADER",
                &format!(
                    "OPTIONAL FIELD\n{:60}EXPONENT\n{:60}END OF HEADER",
                    "    -2", ""
                ),
            );
        let f = Ionex::parse(&s).unwrap();
        let at = |t| {
            f.vertical_tec(30_f64.to_radians(), 0., T, t, None)
                .unwrap()
                .0
        };
        assert!((at(0.) - 3.4).abs() < 1e-12);
        assert!((at(1800.) - 39.).abs() < 1e-12);
        assert!((at(7200.) - 4.4).abs() < 1e-12);
        // The two maps rotate by +11.25 and -11.25 degrees.
        assert!((at(4500.) - 0.5 * (39. + 11.25 / 20. + 4.4 - 11.25 / 200.)).abs() < 1e-12);
    }

    /// Some producers write the last map's midnight as 24 h.
    #[test]
    fn midnight_may_be_24_h() {
        let field = |s: &str| epoch(&format!("{s:60}"));
        for (late, next) in [
            (
                "  2025    12    31    24     0     0",
                "  2026     1     1     0     0     0",
            ),
            (
                "  2024     2    28    24     0     0",
                "  2024     2    29     0     0     0",
            ),
        ] {
            assert_eq!(field(late).unwrap(), field(next).unwrap());
        }
    }

    /// The format's own example changes the exponent between data blocks. It holds for
    /// every following block, across maps and through skipped ones.
    #[test]
    fn an_exponent_holds_until_the_next() {
        let exponent = |e: i32| format!("{e:6}{:54}EXPONENT\n", "");
        let base = Ionex::parse(FILE).unwrap();
        // Before any map, all three maps without their own exponent change.
        let start = FILE
            .find("     1                                                      START OF TEC")
            .unwrap();
        let mut s = FILE.to_owned();
        s.insert_str(start, &exponent(0));
        let all = Ionex::parse(&s).unwrap();
        assert_eq!(all.maps[0].scales, vec![1.; base.lat.len]);
        // Between the rows of the first map, the rest of the file changes.
        let mut s = FILE.to_owned();
        let row = s.match_indices("LAT/LON1").nth(1).unwrap().0 - 60;
        s.insert_str(row, &exponent(0));
        let rest = Ionex::parse(&s).unwrap();
        assert_eq!(rest.maps[0].scales[0], base.maps[0].scales[0]);
        assert_eq!(rest.maps[0].scales[1..], all.maps[0].scales[1..]);
        assert_eq!(rest.maps[2].scales, all.maps[2].scales);
        assert_eq!(rest.maps[0].values, base.maps[0].values);
        assert!(rest.max_vertical_tec() > base.max_vertical_tec());
    }

    /// 1.1 · 10 is not 11 in binary floating point.
    #[test]
    fn steps_in_inexact_tenths_parse() {
        let lat = Axis::parse(&format!("{:60}", "    55.0 -55.0  -1.1")).unwrap();
        assert_eq!(lat.len, 101);
        assert!(Axis::parse(&format!("{:60}", "    55.0 -55.0  -1.3")).is_err());
    }

    #[test]
    fn malformed_records_are_located() {
        for (old, new) in [
            ("1.0", "2.0"),
            ("IONEX VERSION", " IONEX VERSION"),
            ("NONE", "FAKE"),
            ("  6371.0", "    -1.0"),
            (
                "     2                                                      MAP",
                "     3                                                      MAP",
            ),
            (" 450.0   0.0", " 460.0   0.0"),
            ("  60.0 -60.0", "  95.0 -60.0"),
            ("-60.0 -60.0", "-60.0 -55.0"),
            (" 180.0  20.0", " 160.0  30.0"),
            (" 180.0  20.0", " 140.0  20.0"),
            ("  3600", "    -1"),
            ("  3600", "  3500"),
            ("     3    ", "     1    "),
            ("     3    ", " 10001    "),
            ("     3    ", "     4    "),
            ("  2026     1     1", "  2026     2    29"),
            ("  2026", "  2025"),
            ("     0     0     0 ", "     0     0   0.5 "),
            ("     0     0     0 ", "    24     0     1 "),
            ("     0     0     0 ", "    25     0     0 "),
            ("  300  310", "   -1  310"),
            ("  460  470  300", "  460  470  301"),
            ("  460  470  300", "  460  470"),
            ("60.0-180.", "61.0-180."),
            ("EPOCH OF LAST MAP", "COMMENT"),
            ("END OF TEC MAP", "COMMENT"),
            ("END OF FILE", "COMMENT"),
        ] {
            let bad = FILE.replacen(old, new, 1);
            assert_ne!(bad, FILE);
            let err = Ionex::parse(&bad).expect_err(old).to_string();
            assert!(err.starts_with("IONEX line "), "{err}");
        }
        let bad = FILE.replace("  3600", "     0").replace(
            "     1     1     1     0     0 ",
            "     1     1     0     0     0 ",
        );
        assert!(
            Ionex::parse(&bad)
                .unwrap_err()
                .to_string()
                .contains("non-increasing")
        );
        let dense = FILE.replace("  20.0", "   0.1");
        for (count, msg) in [("  2000", "2^24"), ("   100", "u32")] {
            let bad = dense.replacen("     3    ", &format!("{count}    "), 1);
            assert!(Ionex::parse(&bad).unwrap_err().to_string().contains(msg));
        }
    }
}
