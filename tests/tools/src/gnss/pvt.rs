//! Readers for GNSS-SDR's binary 188-byte `pvt.dat` dump, stdout fix timestamps, and clock-drift log.

use super::time::{gps_diff_s, parse_gnss_sdr_utc};

/// Packed byte length of a single GNSS-SDR `RTKLIB_PVT` binary dump record.
pub const PVT_RECORD_LEN: usize = 188;

/// One 188-byte packed little-endian record from GNSS-SDR's `pvt.dat`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PvtRecord {
    /// GPS time of week in milliseconds (`u32`).
    pub tow_ms: u32,
    /// GPS week number (`u32`).
    pub week: u32,
    /// Receiver time of week in seconds (`f64`).
    pub rx_time_s: f64,
    /// Receiver clock offset in seconds (`f64`; true time = `rx_time_s - clock_offset_s`).
    pub clock_offset_s: f64,
    /// Estimated antenna ECEF position `[x, y, z]` in metres.
    pub ecef_pos_m: [f64; 3],
    /// Estimated antenna ECEF velocity `[vx, vy, vz]` in m/s.
    pub ecef_vel_m_s: [f64; 3],
    /// Position covariance elements `[xx, yy, zz, xy, yz, zx]` in `m^2`.
    pub cov: [f64; 6],
    /// Geodetic latitude in degrees.
    pub lat_deg: f64,
    /// Geodetic longitude in degrees.
    pub lon_deg: f64,
    /// Ellipsoidal height in metres.
    pub height_m: f64,
    /// Number of satellites used in the solution.
    pub nsat: u8,
    /// RTKLIB solution status (`0` = none, `5` = single).
    pub stat: u8,
    /// Solution type flag.
    pub sol_type: u8,
    /// Ambiguity resolution ratio factor.
    pub ratio: f32,
    /// Ambiguity resolution threshold.
    pub thres: f32,
    /// Geometric dilution of precision.
    pub gdop: f64,
    /// Position dilution of precision.
    pub pdop: f64,
    /// Horizontal dilution of precision.
    pub hdop: f64,
    /// Vertical dilution of precision.
    pub vdop: f64,
    /// Galileo HAS satellite count.
    pub n_has: u8,
}

impl PvtRecord {
    /// Returns `true` when `stat != 0` and times, position, and velocity are finite.
    pub fn is_valid_fix(&self) -> bool {
        self.stat != 0
            && self.rx_time_s.is_finite()
            && self.clock_offset_s.is_finite()
            && self.ecef_pos_m.iter().all(|v| v.is_finite())
            && self.ecef_vel_m_s.iter().all(|v| v.is_finite())
    }

    /// True time of this record in truth-time seconds relative to `(epoch_week, epoch_sow)`.
    pub fn true_time_s(&self, epoch_week: i32, epoch_sow: f64) -> f64 {
        gps_diff_s(self.week as i32, self.rx_time_s, epoch_week, epoch_sow) - self.clock_offset_s
    }

    /// Encode this record into its 188-byte packed little-endian binary representation.
    pub fn to_le_bytes(&self) -> [u8; PVT_RECORD_LEN] {
        let mut out = [0u8; PVT_RECORD_LEN];
        out[0..4].copy_from_slice(&self.tow_ms.to_le_bytes());
        out[4..8].copy_from_slice(&self.week.to_le_bytes());
        out[8..16].copy_from_slice(&self.rx_time_s.to_le_bytes());
        out[16..24].copy_from_slice(&self.clock_offset_s.to_le_bytes());
        for (k, &v) in self.ecef_pos_m.iter().enumerate() {
            out[24 + 8 * k..32 + 8 * k].copy_from_slice(&v.to_le_bytes());
        }
        for (k, &v) in self.ecef_vel_m_s.iter().enumerate() {
            out[48 + 8 * k..56 + 8 * k].copy_from_slice(&v.to_le_bytes());
        }
        for (k, &v) in self.cov.iter().enumerate() {
            out[72 + 8 * k..80 + 8 * k].copy_from_slice(&v.to_le_bytes());
        }
        out[120..128].copy_from_slice(&self.lat_deg.to_le_bytes());
        out[128..136].copy_from_slice(&self.lon_deg.to_le_bytes());
        out[136..144].copy_from_slice(&self.height_m.to_le_bytes());
        out[144] = self.nsat;
        out[145] = self.stat;
        out[146] = self.sol_type;
        out[147..151].copy_from_slice(&self.ratio.to_le_bytes());
        out[151..155].copy_from_slice(&self.thres.to_le_bytes());
        out[155..163].copy_from_slice(&self.gdop.to_le_bytes());
        out[163..171].copy_from_slice(&self.pdop.to_le_bytes());
        out[171..179].copy_from_slice(&self.hdop.to_le_bytes());
        out[179..187].copy_from_slice(&self.vdop.to_le_bytes());
        out[187] = self.n_has;
        out
    }
}

fn read_u32_le(b: &[u8], off: usize) -> u32 {
    let mut arr = [0u8; 4];
    arr.copy_from_slice(&b[off..off + 4]);
    u32::from_le_bytes(arr)
}

fn read_f32_le(b: &[u8], off: usize) -> f32 {
    let mut arr = [0u8; 4];
    arr.copy_from_slice(&b[off..off + 4]);
    f32::from_le_bytes(arr)
}

fn read_f64_le(b: &[u8], off: usize) -> f64 {
    let mut arr = [0u8; 8];
    arr.copy_from_slice(&b[off..off + 8]);
    f64::from_le_bytes(arr)
}

/// Parse a binary GNSS-SDR `pvt.dat` buffer of packed 188-byte little-endian records.
pub fn parse_pvt_bytes(bytes: &[u8]) -> Result<Vec<PvtRecord>, String> {
    if !bytes.len().is_multiple_of(PVT_RECORD_LEN) {
        return Err(format!(
            "PVT dump length {} is not a multiple of {} bytes",
            bytes.len(),
            PVT_RECORD_LEN
        ));
    }
    let (chunks, _) = bytes.as_chunks::<PVT_RECORD_LEN>();
    let mut out = Vec::with_capacity(chunks.len());
    for chunk in chunks {
        let ecef_pos_m = [
            read_f64_le(chunk, 24),
            read_f64_le(chunk, 32),
            read_f64_le(chunk, 40),
        ];
        let ecef_vel_m_s = [
            read_f64_le(chunk, 48),
            read_f64_le(chunk, 56),
            read_f64_le(chunk, 64),
        ];
        let cov = [
            read_f64_le(chunk, 72),
            read_f64_le(chunk, 80),
            read_f64_le(chunk, 88),
            read_f64_le(chunk, 96),
            read_f64_le(chunk, 104),
            read_f64_le(chunk, 112),
        ];
        out.push(PvtRecord {
            tow_ms: read_u32_le(chunk, 0),
            week: read_u32_le(chunk, 4),
            rx_time_s: read_f64_le(chunk, 8),
            clock_offset_s: read_f64_le(chunk, 16),
            ecef_pos_m,
            ecef_vel_m_s,
            cov,
            lat_deg: read_f64_le(chunk, 120),
            lon_deg: read_f64_le(chunk, 128),
            height_m: read_f64_le(chunk, 136),
            nsat: chunk[144],
            stat: chunk[145],
            sol_type: chunk[146],
            ratio: read_f32_le(chunk, 147),
            thres: read_f32_le(chunk, 151),
            gdop: read_f64_le(chunk, 155),
            pdop: read_f64_le(chunk, 163),
            hdop: read_f64_le(chunk, 171),
            vdop: read_f64_le(chunk, 179),
            n_has: chunk[187],
        });
    }
    Ok(out)
}

/// Strip ANSI escape sequences (such as `\x1b[1m`, `\x1b[32m`, `\x1b[0m`) from a line.
pub fn strip_ansi(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut chars = s.chars().peekable();
    while let Some(ch) = chars.next() {
        if ch == '\x1b' {
            if chars.peek() == Some(&'[') {
                chars.next();
                for c in chars.by_ref() {
                    if ('\x40'..='\x7e').contains(&c) {
                        break;
                    }
                }
            } else {
                chars.next();
            }
        } else {
            out.push(ch);
        }
    }
    out
}

/// Truth-time seconds (relative to `epoch_utc_days`, `epoch_utc_sec`) of every
/// `Position at <UTC time> UTC` on GNSS-SDR's stdout, in order.
///
/// Its threads write to the console at the same time and cut into each other's lines, but
/// `Position at ` is always written whole. A time that was cut is `None`, so the count holds.
pub fn parse_stdout_position_times(
    stdout: &str,
    epoch_utc_days: i64,
    epoch_utc_sec: f64,
) -> Vec<Option<f64>> {
    let clean = strip_ansi(stdout);
    clean
        .split("Position at ")
        .skip(1)
        .map(|rest| {
            let mut words = rest.split(' ');
            let (date, time) = (words.next()?, words.next()?);
            if words.next()? != "UTC" {
                return None;
            }
            let (days, sec) = parse_gnss_sdr_utc(&format!("{date} {time}"))?;
            Some(((days - epoch_utc_days) as f64) * 86_400.0 + (sec - epoch_utc_sec))
        })
        .collect()
}

/// Extract every `RX clock drift: x [ppm]` value from GNSS-SDR's log file.
pub fn parse_log_clock_drifts(log: &str) -> Result<Vec<f64>, String> {
    let mut out = Vec::new();
    for (idx, line) in log.lines().enumerate() {
        if let Some((_, after)) = line.split_once("RX clock drift:") {
            let tok = after.split_whitespace().next().ok_or_else(|| {
                format!(
                    "missing value after 'RX clock drift:' on log line {}",
                    idx + 1
                )
            })?;
            let val: f64 = tok
                .parse()
                .map_err(|_| format!("invalid drift float '{tok}' on log line {}", idx + 1))?;
            if !val.is_finite() {
                return Err(format!("non-finite drift float on log line {}", idx + 1));
            }
            out.push(val);
        }
    }
    Ok(out)
}

/// Pair GNSS-SDR stdout `Position at ...` timestamps with log `RX clock drift: x [ppm]` lines
/// when both texts are present and have equal non-zero counts. A drift whose time was cut
/// is left out.
pub fn pair_clock_drifts(
    stdout: Option<&str>,
    log: Option<&str>,
    epoch_utc_days: i64,
    epoch_utc_sec: f64,
) -> Result<Vec<(f64, f64)>, String> {
    let (Some(out_txt), Some(log_txt)) = (stdout, log) else {
        return Ok(Vec::new());
    };
    let times = parse_stdout_position_times(out_txt, epoch_utc_days, epoch_utc_sec);
    let drifts = parse_log_clock_drifts(log_txt)?;
    if times.len() != drifts.len() || times.is_empty() {
        return Ok(Vec::new());
    }
    Ok(times
        .into_iter()
        .zip(drifts)
        .filter_map(|(t, d)| Some((t?, d)))
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines_cut_by_another_thread_keep_the_pairs_in_step() {
        // The second line is as GNSS-SDR 0.0.22 printed it.
        let stdout = "\x1b[32mPosition at 1970-Jan-01 00:00:01.500000 UTC using 9\x1b[0m\n\
            Position at Loss of lock in channel 9, satellite 1970-Jan-01 00:00:GPS2 PRN 10 !\n\
            Current time: 3 sPosition at 1970-Jan-01 00:00:02.500000 UTC using 9\n";
        let log = "x RX clock drift: 0.1 [ppm]\nx RX clock drift: 0.2 [ppm]\nother\n\
            x RX clock drift: 0.3 [ppm]\n";
        let pairs = pair_clock_drifts(Some(stdout), Some(log), 0, 0.0).unwrap();
        assert_eq!(pairs, [(1.5, 0.1), (2.5, 0.3)]);
        // Without equal counts there is no telling which belongs to which.
        let short = "x RX clock drift: 0.1 [ppm]\n";
        assert_eq!(
            pair_clock_drifts(Some(stdout), Some(short), 0, 0.0),
            Ok(vec![])
        );
    }
}
