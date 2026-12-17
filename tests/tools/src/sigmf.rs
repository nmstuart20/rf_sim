//! Read single-channel SigMF IQ and the first capture's UTC label.

use serde_json::Value;
use std::{fs, path::Path};

const PS_PER_SECOND: i128 = 1_000_000_000_000;

/// UTC label with picosecond resolution, using Unix time without leap seconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct UtcInstant {
    /// Whole seconds since 1970-01-01T00:00:00Z, rounded down.
    pub unix_seconds: i64,
    /// Fraction of the second in picoseconds, in 0..10¹².
    pub picoseconds: u64,
}

impl UtcInstant {
    /// Signed elapsed seconds, subtracting in integer picoseconds before conversion.
    pub fn seconds_since(&self, earlier: &UtcInstant) -> f64 {
        let seconds = i128::from(self.unix_seconds) - i128::from(earlier.unix_seconds);
        let delta = seconds * PS_PER_SECOND + i128::from(self.picoseconds)
            - i128::from(earlier.picoseconds);
        delta as f64 / PS_PER_SECOND as f64
    }
}

// Count leap days through the preceding December, including for year zero.
fn before_year(year: i64) -> i64 {
    let y = year - 1;
    365 * y + y.div_euclid(4) - y.div_euclid(100) + y.div_euclid(400)
}

/// Parse `YYYY-MM-DDTHH:MM:SS[.fraction]Z` in the proleptic Gregorian calendar.
/// A fraction must contain one to twelve decimal digits.
pub fn parse_datetime(s: &str) -> Result<UtcInstant, String> {
    let invalid = || format!("invalid UTC datetime {s:?}");
    let body = s.strip_suffix('Z').ok_or_else(invalid)?;
    let (whole, fraction) = match body.split_once('.') {
        Some((whole, digits)) if (1..=12).contains(&digits.len()) => (whole, digits),
        Some(_) => return Err(invalid()),
        None => (body, ""),
    };
    let pattern = b"0000-00-00T00:00:00";
    if whole.len() != pattern.len()
        || !whole.bytes().zip(pattern).all(|(c, &p)| {
            if p == b'0' {
                c.is_ascii_digit()
            } else {
                c == p
            }
        })
        || !fraction.bytes().all(|c| c.is_ascii_digit())
    {
        return Err(invalid());
    }
    // Fixed-width ASCII digits were checked above.
    let number = |range: std::ops::Range<usize>| whole[range].parse::<i64>().unwrap();
    let year = number(0..4);
    let month = number(5..7) as usize;
    let day = number(8..10);
    let hour = number(11..13);
    let minute = number(14..16);
    let second = number(17..19);
    let leap = year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
    let lengths = [
        31,
        28 + i64::from(leap),
        31,
        30,
        31,
        30,
        31,
        31,
        30,
        31,
        30,
        31,
    ];
    if !(1..=12).contains(&month)
        || !(1..=lengths[month - 1]).contains(&day)
        || hour >= 24
        || minute >= 60
        || second >= 60
    {
        return Err(invalid());
    }
    let days =
        before_year(year) - before_year(1970) + lengths[..month - 1].iter().sum::<i64>() + day - 1;
    let picoseconds = fraction
        .bytes()
        .fold(0_u64, |ps, c| ps * 10 + u64::from(c - b'0'))
        * 10_u64.pow(12 - fraction.len() as u32);
    Ok(UtcInstant {
        unix_seconds: days * 86400 + hour * 3600 + minute * 60 + second,
        picoseconds,
    })
}

/// One complex sample stream and the tuning at sample zero.
#[derive(Debug)]
pub struct Recording {
    /// Complex samples per second.
    pub sample_rate_hz: f64,
    /// First capture's center frequency in Hz.
    pub center_frequency_hz: f64,
    /// Reported time of sample zero, when present.
    pub datetime: Option<UtcInstant>,
    /// Interleaved I and Q pairs, with integer full scale normalized to one.
    pub samples: Vec<[f64; 2]>,
}

/// Read a `.sigmf-data` file and its sibling `.sigmf-meta`.
///
/// Accepts little-endian complex i16 and f32, with the first capture starting
/// at zero. Returns an error on malformed metadata or a partial sample.
pub fn read_recording(data_path: &Path) -> Result<Recording, String> {
    if data_path.extension().and_then(|s| s.to_str()) != Some("sigmf-data") {
        return Err("expected a .sigmf-data path".into());
    }
    let read = |p: &Path| fs::read(p).map_err(|e| format!("{}: {e}", p.display()));
    let meta: Value = serde_json::from_slice(&read(&data_path.with_extension("sigmf-meta"))?)
        .map_err(|e| format!("invalid SigMF JSON: {e}"))?;
    let global = &meta["global"];
    let capture = &meta["captures"][0];
    let size = match global["core:datatype"].as_str() {
        Some("ci16_le") => 4,
        Some("cf32_le") => 8,
        _ => return Err("expected core:datatype ci16_le or cf32_le".into()),
    };
    if let Some(channels) = global.get("core:num_channels")
        && channels.as_u64() != Some(1)
    {
        return Err("expected single-channel IQ".into());
    }
    let sample_rate_hz = global["core:sample_rate"]
        .as_f64()
        .filter(|&r| r > 0.0)
        .ok_or("expected positive core:sample_rate")?;
    if capture["core:sample_start"].as_u64() != Some(0) {
        return Err("first capture must have core:sample_start 0".into());
    }
    let center_frequency_hz = capture["core:frequency"]
        .as_f64()
        .ok_or("expected numeric core:frequency")?;
    let datetime = capture
        .get("core:datetime")
        .map(|v| parse_datetime(v.as_str().ok_or("expected string core:datetime")?))
        .transpose()?;

    let bytes = read(data_path)?;
    if !bytes.len().is_multiple_of(size) {
        return Err(format!("incomplete {size}-byte IQ sample"));
    }
    let samples: Vec<[f64; 2]> = bytes
        .chunks_exact(size)
        .map(|pair| {
            let component = |b: &[u8]| match b.len() {
                2 => f64::from(i16::from_le_bytes([b[0], b[1]])) / 32768.0,
                _ => f64::from(f32::from_le_bytes([b[0], b[1], b[2], b[3]])),
            };
            let (i, q) = pair.split_at(size / 2);
            [component(i), component(q)]
        })
        .collect();
    // Float recordings may hold NaN or ±inf, which no timing measurement survives.
    if samples.iter().flatten().any(|x| !x.is_finite()) {
        return Err("the recording holds non-finite samples".to_owned());
    }
    Ok(Recording {
        sample_rate_hz,
        center_frequency_hz,
        datetime,
        samples,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn calendar_and_subseconds() {
        let epoch = parse_datetime("1970-01-01T00:00:00Z").unwrap();
        assert_eq!(
            epoch,
            UtcInstant {
                unix_seconds: 0,
                picoseconds: 0
            }
        );
        let before = parse_datetime("1969-12-31T23:59:59.999999999999Z").unwrap();
        assert_eq!(epoch.seconds_since(&before), 1e-12);
        assert_eq!(before.seconds_since(&epoch), -1e-12);
        let leap = parse_datetime("2000-02-29T12:34:56.123Z").unwrap();
        assert_eq!(
            leap,
            UtcInstant {
                unix_seconds: 951827696,
                picoseconds: 123_000_000_000
            }
        );
        let a = parse_datetime("9999-12-31T23:59:59.9Z").unwrap();
        let b = parse_datetime("9999-12-31T23:59:59.900000000001Z").unwrap();
        assert_eq!(b.seconds_since(&a), 1e-12);
        assert_eq!(
            parse_datetime("0000-01-01T00:00:00Z").unwrap().unix_seconds,
            -62_167_219_200
        );
    }

    #[test]
    fn rejects_invalid_datetimes() {
        for s in [
            "1900-02-29T00:00:00Z",
            "2023-02-29T00:00:00Z",
            "2024-04-31T00:00:00Z",
            "2024-00-01T00:00:00Z",
            "2024-13-01T00:00:00Z",
            "2024-01-00T00:00:00Z",
            "2024-01-01T24:00:00Z",
            "2024-01-01T00:60:00Z",
            "2024-01-01T00:00:60Z",
            "2024-01-01T00:00:00",
            "2024-01-01T00:00:00+00:00",
            "2024-01-01T00:00:00.Z",
            "2024-01-01T00:00:00.1234567890123Z",
            "2024-01-01T00:00:00.+1Z",
            "2024-01-01 00:00:00Z",
            "2024-1-01T00:00:00Z",
            "2024-01-01T00:00:éZ",
        ] {
            assert!(parse_datetime(s).is_err(), "{s}");
        }
    }

    #[test]
    fn read_both_formats_and_reject_bad_metadata_and_truncation() {
        let dir = std::env::temp_dir().join(format!("iqsim-testtools-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        let path = dir.join("rx.1.sigmf-data");
        let meta = path.with_extension("sigmf-meta");
        let mut document = json!({
            "global":{"core:datatype":"ci16_le","core:sample_rate":10000000.0},
            "captures":[{"core:sample_start":0,"core:frequency":1030000000.0,
                         "core:datetime":"2026-01-01T00:00:00.000000000001Z"}]
        });
        let read = |v: &Value| {
            fs::write(&meta, v.to_string()).unwrap();
            read_recording(&path)
        };
        fs::write(&path, [0, 128, 255, 127, 0, 64, 0, 192]).unwrap();
        let r = read(&document).unwrap();
        assert_eq!(r.sample_rate_hz, 10e6);
        assert_eq!(r.center_frequency_hz, 1030e6);
        assert_eq!(r.datetime.unwrap().picoseconds, 1);
        assert_eq!(r.samples, [[-1.0, 32767.0 / 32768.0], [0.5, -0.5]]);
        for (pointer, value) in [
            ("/global/core:datatype", json!("ci16_be")),
            ("/global/core:sample_rate", json!("10e6")),
            ("/captures/0/core:sample_start", json!(1)),
            ("/captures/0/core:frequency", Value::Null),
            ("/captures/0/core:datetime", json!("2026-01-01")),
            ("/captures/0/core:datetime", Value::Null),
            ("/captures", json!([])),
        ] {
            let mut bad = document.clone();
            *bad.pointer_mut(pointer).unwrap() = value;
            assert!(read(&bad).is_err(), "{bad}");
        }
        fs::write(&path, [0; 3]).unwrap();
        assert!(read(&document).is_err());
        document["global"]["core:datatype"] = json!("cf32_le");
        document["captures"][0]
            .as_object_mut()
            .unwrap()
            .remove("core:datetime");
        fs::write(&path, [0; 4]).unwrap();
        assert!(read(&document).is_err());
        fs::write(&path, [1.25f32, -0.5].map(f32::to_le_bytes).concat()).unwrap();
        let r = read(&document).unwrap();
        assert_eq!(r.samples, [[1.25, -0.5]]);
        assert_eq!(r.datetime, None);
        for bad in [f32::NAN, f32::INFINITY] {
            fs::write(&path, [1.25f32, bad].map(f32::to_le_bytes).concat()).unwrap();
            assert!(read(&document).is_err(), "{bad}");
        }
        assert!(read_recording(&meta).is_err());
        fs::remove_file(path).unwrap();
        fs::remove_file(meta).unwrap();
        fs::remove_dir(dir).unwrap();
    }
}
