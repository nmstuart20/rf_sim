//! GPS LNAV records from a RINEX navigation file.
//!
//! Supported subset: RINEX 2.10 and 2.11 GPS navigation files, and RINEX 3.02 to 3.05
//! GPS or mixed navigation files, of which only the GPS records are used. Fields are
//! read at the columns of the RINEX tables, because adjacent fields may touch. The
//! header gives the ionospheric and UTC parameters and the leap seconds, if present.
//!
//! Each value is rounded to the nearest message integer ([`Ephemeris`]). A value that
//! does not fit its field is an error with the line number.

use super::ephemeris::{Ephemeris, Scale};
use super::{GPS_EPOCH_UNIX_S, WEEK_S};
use crate::GeoError;
use std::fmt::Display;

/// Leap-second fields of the header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Leap {
    /// GPST − UTC, seconds.
    pub current: i64,
    /// A stated future or recent change: the new count, its continuous GPS week and
    /// its day number (1 to 7).
    pub change: Option<[i64; 3]>,
}

/// A parsed navigation file.
#[derive(Clone, Debug, PartialEq)]
pub struct NavFile {
    /// Format version as hundredths, for example 211 or 304.
    pub version: u32,
    /// Klobuchar α and β as message integers ([`quantize_klobuchar`]), if the header
    /// has both sets.
    pub klobuchar: Option<([i64; 4], [i64; 4])>,
    /// UTC parameters, if the header has them: A₀ (2⁻³⁰ s), A₁ (2⁻⁵⁰ s/s), t_ot (2¹² s
    /// of the week) and WN_t (continuous since 1980).
    pub utc: Option<[i64; 4]>,
    /// Leap seconds, if the header has them.
    pub leap: Option<Leap>,
    /// GPS records in file order.
    pub ephemerides: Vec<Ephemeris>,
}

/// Quantises Klobuchar coefficients as subframe 4 page 18 carries them (Table 20-X):
/// α in 2⁻³⁰, 2⁻²⁷, 2⁻²⁴, 2⁻²⁴ and β in 2¹¹, 2¹⁴, 2¹⁶, 2¹⁶, eight signed bits each.
pub fn quantize_klobuchar(alpha: [f64; 4], beta: [f64; 4]) -> Result<([i64; 4], [i64; 4]), String> {
    Ok((eight_bit(alpha, ALPHA_EXP)?, eight_bit(beta, BETA_EXP)?))
}

const ALPHA_EXP: [i32; 4] = [-30, -27, -24, -24];
const BETA_EXP: [i32; 4] = [11, 14, 16, 16];

fn eight_bit(v: [f64; 4], exps: [i32; 4]) -> Result<[i64; 4], String> {
    let mut out = [0; 4];
    for (o, (v, exp)) in out.iter_mut().zip(v.into_iter().zip(exps)) {
        *o = Scale::new(exp, 8, true).raw(v)?;
    }
    Ok(out)
}

/// The parser: a namespace for [`Rinex::parse`].
#[derive(Debug)]
pub struct Rinex;

/// One line, padded so that every column slice exists.
struct Line {
    number: usize,
    text: String,
}

impl Line {
    fn error(&self, why: impl Display) -> GeoError {
        GeoError::Trajectory(format!("RINEX line {}: {why}", self.number))
    }

    /// Columns `[a, b)`, counted from 0, without surrounding blanks.
    fn columns(&self, a: usize, b: usize) -> &str {
        self.text[a..b].trim()
    }

    /// A number at columns `[a, b)`, or `None` if they are blank.
    fn number(&self, a: usize, b: usize) -> Result<Option<f64>, GeoError> {
        let s = self.columns(a, b);
        if s.is_empty() {
            return Ok(None);
        }
        let value: f64 = s.replace(['D', 'd'], "E").parse().map_err(|_| {
            self.error(format!(
                "expected a number in columns {} to {b}, found {s:?}",
                a + 1
            ))
        })?;
        if !value.is_finite() {
            return Err(self.error(format!("{s} is not finite")));
        }
        Ok(Some(value))
    }

    fn integer(&self, a: usize, b: usize) -> Result<Option<i64>, GeoError> {
        let s = self.columns(a, b);
        if s.is_empty() {
            return Ok(None);
        }
        s.parse().map(Some).map_err(|_| {
            self.error(format!(
                "expected an integer in columns {} to {b}, found {s:?}",
                a + 1
            ))
        })
    }

    fn need<T>(&self, value: Option<T>, what: &str) -> Result<T, GeoError> {
        value.ok_or_else(|| self.error(format!("{what} is missing")))
    }
}

/// Days from 1970-01-01 to a Gregorian date (Hinnant's algorithm).
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + d - 1;
    era * 146_097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719_468
}

/// URA index whose range of 20.3.3.3.1.3 holds `m` metres.
fn ura_index(m: f64) -> i64 {
    const UPPER: [f64; 15] = [
        2.4, 3.4, 4.85, 6.85, 9.65, 13.65, 24.0, 48.0, 96.0, 192.0, 384.0, 768.0, 1536.0, 3072.0,
        6144.0,
    ];
    UPPER.iter().position(|&u| m <= u).unwrap_or(15) as i64
}

/// The fit interval flag and length (s) for a file's hours and an IODC (Table 20-XII).
fn fit(hours: f64, iodc: i64) -> (i64, i64) {
    if hours > 4.0 {
        return (1, libm::round(hours * 3600.0) as i64);
    }
    // Some 3.02 writers store the message flag instead of hours.
    if hours != 1.0 {
        return (0, 4 * 3600);
    }
    let h = match iodc {
        240..=247 => 8,
        248..=255 | 496 => 14,
        497..=503 | 1021..=1023 => 26,
        _ => 6,
    };
    (1, h * 3600)
}

impl Rinex {
    /// Parses `text` (module docs).
    pub fn parse(text: &str) -> Result<NavFile, GeoError> {
        let mut lines = text.lines().enumerate().map(|(i, l)| Line {
            number: i + 1,
            // Columns are bytes, so any non-ASCII text (a comment) keeps its place.
            text: format!(
                "{:<80}",
                l.chars()
                    .map(|c| if c.is_ascii() { c } else { '?' })
                    .collect::<String>()
            ),
        });
        let mut file = Self::header(&mut lines)?;
        let v3 = file.version >= 300;
        let mut lines = lines.peekable();
        while let Some(first) = lines.next() {
            if first.text.trim().is_empty() {
                continue;
            }
            // Continuation lines start with blanks in both versions.
            if first.text.starts_with("   ") {
                return Err(first.error("expected the first line of a record"));
            }
            let gps = !v3 || first.text.starts_with('G');
            let mut body = Vec::new();
            while let Some(l) = lines.next_if(|l| l.text.starts_with("   ")) {
                body.push(l);
            }
            if gps {
                file.ephemerides.push(Self::record(&first, &body, v3)?);
            }
        }
        if file.ephemerides.is_empty() {
            return Err(GeoError::Trajectory(
                "RINEX: no GPS navigation record".into(),
            ));
        }
        Ok(file)
    }

    fn header(lines: &mut impl Iterator<Item = Line>) -> Result<NavFile, GeoError> {
        let first = lines
            .next()
            .ok_or_else(|| GeoError::Trajectory("RINEX: the file is empty".into()))?;
        if first.columns(60, 80) != "RINEX VERSION / TYPE" {
            return Err(first.error("expected RINEX VERSION / TYPE"));
        }
        let version = first.need(first.number(0, 9)?, "the version")?;
        let version = libm::round(version * 100.0) as u32;
        let v3 = match version {
            210 | 211 => false,
            302..=305 => true,
            _ => {
                return Err(first.error(format!(
                    "version {}.{:02} is not supported; use 2.10, 2.11 or 3.02 to 3.05",
                    version / 100,
                    version % 100
                )));
            }
        };
        if first.columns(20, 21) != "N" || v3 && !matches!(first.columns(40, 41), "G" | "M") {
            return Err(first.error("expected a GPS or mixed navigation file"));
        }
        let (mut alpha, mut beta) = (None, None);
        let mut file = NavFile {
            version,
            klobuchar: None,
            utc: None,
            leap: None,
            ephemerides: Vec::new(),
        };
        for l in lines {
            let four = |start: usize, exps: [i32; 4]| -> Result<[i64; 4], GeoError> {
                let mut v = [0.0; 4];
                for (i, v) in v.iter_mut().enumerate() {
                    let a = start + 12 * i;
                    *v = l.need(l.number(a, a + 12)?, "an ionospheric coefficient")?;
                }
                eight_bit(v, exps).map_err(|e| l.error(e))
            };
            let utc = |a0: Option<f64>, a1: Option<f64>, t: Option<f64>, w: Option<i64>| {
                let q = |s: Scale, v: f64| s.raw(v).map_err(|e| l.error(e));
                Ok::<_, GeoError>([
                    q(Scale::new(-30, 32, true), l.need(a0, "A0")?)?,
                    q(Scale::new(-50, 24, true), l.need(a1, "A1")?)?,
                    q(
                        Scale::new(12, 8, false),
                        l.need(t, "the UTC reference time")?,
                    )?,
                    l.need(w, "the UTC reference week")?,
                ])
            };
            match (l.columns(60, 80), l.columns(0, 4)) {
                ("END OF HEADER", _) => {
                    file.klobuchar = alpha.zip(beta);
                    return Ok(file);
                }
                ("ION ALPHA", _) => alpha = Some(four(2, ALPHA_EXP)?),
                ("ION BETA", _) => beta = Some(four(2, BETA_EXP)?),
                ("IONOSPHERIC CORR", "GPSA") => alpha = Some(four(5, ALPHA_EXP)?),
                ("IONOSPHERIC CORR", "GPSB") => beta = Some(four(5, BETA_EXP)?),
                ("DELTA-UTC: A0,A1,T,W", _) => {
                    file.utc = Some(utc(
                        l.number(3, 22)?,
                        l.number(22, 41)?,
                        l.number(41, 50)?,
                        l.integer(50, 59)?,
                    )?);
                }
                ("TIME SYSTEM CORR", "GPUT") => {
                    file.utc = Some(utc(
                        l.number(5, 22)?,
                        l.number(22, 38)?,
                        l.number(38, 45)?,
                        l.integer(45, 50)?,
                    )?);
                }
                // A 3.0x line may count BeiDou leap seconds instead.
                ("LEAP SECONDS", _) if matches!(l.columns(24, 27), "" | "GPS") => {
                    let change = [l.integer(6, 12)?, l.integer(12, 18)?, l.integer(18, 24)?];
                    file.leap = Some(Leap {
                        current: l.need(l.integer(0, 6)?, "the leap second count")?,
                        change: match change {
                            [Some(a), Some(b), Some(c)] => Some([a, b, c]),
                            _ => None,
                        },
                    });
                }
                _ => {}
            }
        }
        Err(GeoError::Trajectory("RINEX: no END OF HEADER".into()))
    }

    fn record(first: &Line, body: &[Line], v3: bool) -> Result<Ephemeris, GeoError> {
        if body.len() != 7 {
            return Err(first.error(format!(
                "a GPS record has 8 lines, this one has {}",
                body.len() + 1
            )));
        }
        // 3.0x shifts every column by one.
        let s = usize::from(v3);
        let prn = first.need(first.integer(s, 2 + s)?, "the PRN")?;
        let prn = u8::try_from(prn)
            .ok()
            .filter(|p| (1..=32).contains(p))
            .ok_or_else(|| first.error(format!("PRN {prn} is not 1 to 32")))?;
        let cells = if v3 {
            [(4, 8), (9, 11), (12, 14), (15, 17), (18, 20), (21, 23)]
        } else {
            [(2, 5), (5, 8), (8, 11), (11, 14), (14, 17), (17, 22)]
        };
        let mut date = [0_i64; 6];
        for (d, (a, b)) in date.iter_mut().zip(cells) {
            let v = first.need(first.number(a, b)?, "part of the epoch")?;
            if libm::round(v) != v {
                return Err(first.error("the clock epoch must be a whole second"));
            }
            *d = v as i64;
        }
        let [mut y, mo, d, h, mi, sec] = date;
        if !v3 {
            if !(0..=99).contains(&y) {
                return Err(first.error("the epoch is not a valid date"));
            }
            y += if y >= 80 { 1900 } else { 2000 };
        }
        if !(1980..=2099).contains(&y)
            || !(1..=12).contains(&mo)
            || d < 1
            || days_from_civil(y, mo, d) >= days_from_civil(y + mo / 12, mo % 12 + 1, 1)
            || !(0..24).contains(&h)
            || !(0..60).contains(&mi)
            || !(0..60).contains(&sec)
        {
            return Err(first.error("the epoch is not a valid date"));
        }
        let toc_s =
            days_from_civil(y, mo, d) * 86_400 - GPS_EPOCH_UNIX_S + h * 3600 + mi * 60 + sec;

        if toc_s < 0 {
            return Err(first.error("the epoch is before GPS time began"));
        }

        // Field j (0 to 3) of body line i. Line `first` has its fields one place later.
        let raw = |l: &Line, j: usize, scale: Scale, what: &str| -> Result<i64, GeoError> {
            let a = 3 + s + 19 * j;
            let v = l.need(l.number(a, a + 19)?, what)?;
            scale.raw(v).map_err(|e| l.error(format!("{what}: {e}")))
        };
        // The flags are zero when the file leaves them blank.
        let value = |l: &Line, j: usize| -> Result<f64, GeoError> {
            let a = 3 + s + 19 * j;
            Ok(l.number(a, a + 19)?.unwrap_or(0.0))
        };
        let flag = |l: &Line, j: usize, bits: u32, what: &str| -> Result<i64, GeoError> {
            Scale::new(0, bits, false)
                .raw(value(l, j)?)
                .map_err(|e| l.error(format!("{what}: {e}")))
        };
        let signed = |exp, bits| Scale::new(exp, bits, true);
        let unsigned = |exp, bits| Scale::new(exp, bits, false);
        let [o1, o2, o3, o4, o5, o6, o7] = body else {
            unreachable!("the length is checked")
        };
        let accuracy = value(o6, 0)?;
        let iodc = raw(o6, 3, unsigned(0, 10), "IODC")?;
        let hours = value(o7, 1)?;
        if !(0.0..=168.0).contains(&hours) {
            return Err(o7.error(format!("a fit interval of {hours} h is out of range")));
        }
        let (fit_flag, fit_s) = fit(hours, iodc);
        // A continuous count here, not the message's ten bits.
        let toe_week = o5.need(o5.number(3 + s + 38, 3 + s + 57)?, "the GPS week")?;
        if !(0.0..=9999.0).contains(&toe_week) || libm::round(toe_week) != toe_week {
            return Err(o5.error(format!("GPS week {toe_week} is not a week number")));
        }
        let toe_week = toe_week as i64;
        let e = Ephemeris {
            prn,
            toe_week,
            toc_week: toc_s.div_euclid(WEEK_S),
            codes_on_l2: flag(o5, 1, 2, "codes on L2")?,
            ura_index: ura_index(accuracy),
            health: flag(o6, 1, 6, "health")?,
            iodc,
            l2p_flag: flag(o5, 3, 1, "L2 P data flag")?,
            tgd: raw(o6, 2, signed(-31, 8), "T_GD")?,
            toc: unsigned(4, 16)
                .raw(toc_s.rem_euclid(WEEK_S) as f64)
                .map_err(|e| first.error(e))?,
            af2: raw(first, 3, signed(-55, 8), "af2")?,
            af1: raw(first, 2, signed(-43, 16), "af1")?,
            af0: raw(first, 1, signed(-31, 22), "af0")?,
            iode: raw(o1, 0, unsigned(0, 8), "IODE")?,
            crs: raw(o1, 1, signed(-5, 16), "Crs")?,
            delta_n: raw(o1, 2, Scale::angle(-43, 16), "delta n")?,
            m0: raw(o1, 3, Scale::angle(-31, 32), "M0")?,
            cuc: raw(o2, 0, signed(-29, 16), "Cuc")?,
            e: raw(o2, 1, unsigned(-33, 32), "eccentricity")?,
            cus: raw(o2, 2, signed(-29, 16), "Cus")?,
            sqrt_a: raw(o2, 3, unsigned(-19, 32), "square root of A")?,
            toe: raw(o3, 0, unsigned(4, 16), "toe")?,
            cic: raw(o3, 1, signed(-29, 16), "Cic")?,
            omega0: raw(o3, 2, Scale::angle(-31, 32), "OMEGA0")?,
            cis: raw(o3, 3, signed(-29, 16), "Cis")?,
            i0: raw(o4, 0, Scale::angle(-31, 32), "i0")?,
            crc: raw(o4, 1, signed(-5, 16), "Crc")?,
            omega: raw(o4, 2, Scale::angle(-31, 32), "omega")?,
            omega_dot: raw(o4, 3, Scale::angle(-43, 24), "OMEGA DOT")?,
            idot: raw(o5, 0, Scale::angle(-43, 14), "IDOT")?,
            fit_flag,
            fit_s,
        };
        // IS-GPS-200N Table 20-III: toe and toc range over one week, and the eccentricity
        // is at most 0.03.
        if e.toe * 16 >= WEEK_S || e.toc * 16 >= WEEK_S {
            return Err(first.error("a reference time is outside the week"));
        }
        if e.eccentricity() > 0.03 || !(2530.0..8192.0).contains(&(e.sqrt_a as f64 / 524_288.0)) {
            return Err(first.error("the eccentricity or semi-major axis is out of range"));
        }
        if (e.toe_gps_s() - e.toc_gps_s()).abs() > WEEK_S / 2 {
            return Err(first.error("the clock epoch and the ephemeris week disagree"));
        }
        Ok(e)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const V2: &str = include_str!("../../../../examples/gnss/brdc1800_24n_subset.24n");
    const V3: &str =
        include_str!("../../../../examples/gnss/BRDC00IGS_R_20241800000_01D_MN_subset.rnx");

    #[test]
    fn both_versions_give_the_same_integers() {
        let (a, b) = (Rinex::parse(V2).unwrap(), Rinex::parse(V3).unwrap());
        assert_eq!((a.version, b.version), (211, 304));
        assert_eq!((a.ephemerides.len(), b.ephemerides.len()), (108, 11));
        let same = b
            .ephemerides
            .iter()
            .filter(|e| a.ephemerides.contains(e))
            .count();
        assert!(same >= 10, "{same}");
        // The headers state the same coefficients with different rounding.
        assert_eq!(a.klobuchar, b.klobuchar);
        assert_eq!(a.klobuchar.unwrap(), ([19, 3, -2, -2], [61, 10, -3, -5]));
        assert_eq!(a.utc.unwrap(), [-3, -2, 15, 2321]);
        assert_eq!((a.leap, b.leap.map(|l| l.current)), (None, Some(18)));
        // A count of BeiDou leap seconds is not GPS's.
        let line = V3.lines().find(|l| l.contains("LEAP SECONDS")).unwrap();
        let beidou = format!("     4                  BDS{}", &line[27..]);
        assert_eq!(Rinex::parse(&V3.replace(line, &beidou)).unwrap().leap, None);
        let e = &a.ephemerides[0];
        assert_eq!((e.prn, e.toe_week, e.toe * 16), (2, 2320, 475_184));
        assert_eq!(
            (e.toc_gps_s(), e.fit_s, e.ura_index),
            (e.toe_gps_s(), 14_400, 0)
        );
        // Dates that a calendar function gets wrong first.
        assert_eq!(days_from_civil(1980, 1, 6) * 86_400, GPS_EPOCH_UNIX_S);
        assert_eq!(
            days_from_civil(2000, 3, 1) - days_from_civil(2000, 2, 28),
            2
        );
        assert_eq!(
            days_from_civil(2100, 3, 1) - days_from_civil(2100, 2, 28),
            1
        );
    }

    #[test]
    fn malformed_files_name_the_line() {
        for (from, to, want) in [
            ("     2.11 ", "     2.12 ", "line 1: version 2.12"),
            ("N: GPS NAV", "O: GPS NAV", "line 1: expected a GPS"),
            ("1.7700D-08", "1.77x0D-08", "line 7: expected a number"),
            ("1.7700D-08", "1.7700D-01", "line 7: "),
            (
                " 2.320000000000D+03",
                " 1.000000000000D+15",
                "line 16: GPS week",
            ),
            (
                " 2.320000000000D+03",
                " 2.320500000000D+03",
                "line 16: GPS week",
            ),
            (
                " 2 24  6 28 11 59 44.0",
                " 2-10  6 28 11 59 44.0",
                "valid date",
            ),
            (
                " 2 24  6 28 11 59 44.0",
                " 2 24  6 31 11 59 44.0",
                "valid date",
            ),
            (
                " 2 24  6 28 11 59 44.0",
                " 2 23  2 29 11 59 44.0",
                "valid date",
            ),
            (
                " 2 24  6 28 11 59 44.0",
                " 2 80  1  5 11 59 44.0",
                "before GPS time",
            ),
            ("END OF HEADER", "COMMENT      ", "no END OF HEADER"),
            (
                " 2 24  6 28 11 59 44.0",
                "33 24  6 28 11 59 44.0",
                "line 11: PRN 33",
            ),
            (
                " 2 24  6 28 11 59 44.0",
                " 2 24 13 28 11 59 44.0",
                "valid date",
            ),
            (
                " 2 24  6 28 11 59 44.0",
                " 2 24  6 21 11 59 43.0",
                "week disagree",
            ),
            ("1.599065947812D-02", "5.599065947812D-02", "eccentricity"),
            ("5.153702114105D+03", "                  ", "is missing"),
        ] {
            let text = V2.replacen(from, to, 1);
            assert_ne!(text, V2, "{from}");
            let e = Rinex::parse(&text).unwrap_err().to_string();
            assert!(e.contains(want), "{from}: {e}");
        }
        let cut: Vec<_> = V2.lines().take(16).collect();
        let e = Rinex::parse(&cut.join("\n")).unwrap_err().to_string();
        assert!(e.contains("has 6"), "{e}");
        assert!(Rinex::parse("").is_err());
        // Truncated trailing blanks and lower-case exponents are legal.
        let bare: Vec<_> = V2.lines().map(str::trim_end).collect();
        let bare = bare.join("\n").replace("D-0", "d-0");
        assert_eq!(Rinex::parse(&bare).unwrap(), Rinex::parse(V2).unwrap());
    }

    #[test]
    fn fit_intervals_and_accuracies() {
        assert_eq!(fit(0.0, 5), (0, 14_400));
        assert_eq!(fit(4.0, 5), (0, 14_400));
        assert_eq!(fit(6.0, 5), (1, 21_600));
        assert_eq!(fit(1.0, 242), (1, 28_800));
        assert_eq!(fit(1.0, 1022), (1, 93_600));
        for (n, m) in [2.0, 2.8, 4.0, 5.7, 8.0, 11.3, 16.0, 32.0]
            .into_iter()
            .enumerate()
        {
            assert_eq!(ura_index(m), n as i64);
        }
        assert_eq!(ura_index(8192.0), 15);
    }
}
