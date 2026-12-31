//! RINEX 3.0x observation file reader (GPS `C1C`, `L1C` + LLI, `D1C`, `S1C`, epoch flag 0/1).

use super::super::time::calendar_to_gps;
use super::{parse_fortran_f64, slice_ascii};

/// One GPS satellite's L1 C/A observations at a single RINEX observation epoch.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SatObs {
    /// GPS PRN number (`1..=32`).
    pub prn: u8,
    /// `C1C` pseudorange in metres.
    pub c1c: Option<f64>,
    /// `L1C` carrier phase in cycles.
    pub l1c: Option<f64>,
    /// Loss-of-lock indicator (LLI) digit (`0..=9`, `0` if blank) of `L1C`.
    pub l1c_lli: u8,
    /// `D1C` Doppler shift in Hz.
    pub d1c: Option<f64>,
    /// `S1C` carrier-to-noise density ratio in dB-Hz.
    pub s1c: Option<f64>,
}

/// One RINEX 3.0x observation epoch (epoch flag `0` or `1`).
#[derive(Clone, Debug, PartialEq)]
pub struct ObsEpoch {
    /// Receiver epoch GPS week.
    pub week: i32,
    /// Receiver epoch GPS time of week in seconds.
    pub sow: f64,
    /// Epoch flag (`0` or `1`).
    pub flag: u8,
    /// Optional receiver clock offset in seconds from the epoch header line.
    pub clock_offset_s: Option<f64>,
    /// GPS satellite observations at this epoch.
    pub sats: Vec<SatObs>,
}

/// Parsed RINEX 3.0x observation file.
#[derive(Clone, Debug, PartialEq)]
pub struct RinexObs {
    /// Declared GPS (`G`) observation type codes from `SYS / # / OBS TYPES`.
    pub gps_obs_types: Vec<String>,
    /// Observation epochs with flag `0` or `1`.
    pub epochs: Vec<ObsEpoch>,
}

/// Parse a RINEX 3.0x observation file from text.
pub fn parse_rinex_obs(input: &str) -> Result<RinexObs, String> {
    let mut lines = input.lines().enumerate();
    let (_, first) = lines
        .next()
        .ok_or_else(|| "empty RINEX observation file".to_string())?;
    if !first.is_ascii() {
        return Err("non-ASCII character in RINEX observation header".to_string());
    }
    let first_label = slice_ascii(first, 60, first.len()).trim();
    if first_label != "RINEX VERSION / TYPE" {
        return Err(format!("missing RINEX VERSION / TYPE header: '{first}'"));
    }
    let ver_str = slice_ascii(first, 0, 20).trim();
    let ver: f64 = ver_str
        .parse()
        .map_err(|_| format!("invalid RINEX version '{ver_str}'"))?;
    if !(3.0..4.0).contains(&ver) {
        return Err(format!("unsupported RINEX observation version {ver_str}"));
    }
    let file_type = slice_ascii(first, 20, 40).trim();
    if !file_type.starts_with('O') {
        return Err(format!(
            "expected RINEX observation file ('O'), got '{file_type}'"
        ));
    }

    let mut gps_obs_types: Vec<String> = Vec::new();
    let mut pending_sys: Option<(char, usize)> = None;
    let mut saw_eoh = false;

    for (line_idx, line) in lines.by_ref() {
        if !line.is_ascii() {
            return Err(format!("non-ASCII character on line {}", line_idx + 1));
        }
        let content = slice_ascii(line, 0, 60);
        let label = slice_ascii(line, 60, line.len()).trim();
        if label == "END OF HEADER" {
            saw_eoh = true;
            break;
        }
        if label == "SYS / # / OBS TYPES" {
            let sys_field = slice_ascii(content, 0, 1).trim();
            let (sys_ch, target_len) = if let Some(ch) = sys_field.chars().next() {
                let count: usize = slice_ascii(content, 1, 6)
                    .trim()
                    .parse()
                    .map_err(|_| format!("invalid obs type count on line {}", line_idx + 1))?;
                if ch == 'G' {
                    gps_obs_types.clear();
                }
                (ch, count)
            } else if let Some(prev) = pending_sys {
                prev
            } else {
                return Err(format!(
                    "unexpected SYS / # / OBS TYPES continuation on line {}",
                    line_idx + 1
                ));
            };
            let mut got = if sys_ch == 'G' {
                gps_obs_types.len()
            } else {
                0
            };
            for tok in slice_ascii(content, 6, 60).split_whitespace() {
                if tok.len() != 3 {
                    return Err(format!("invalid obs code '{tok}' on line {}", line_idx + 1));
                }
                if sys_ch == 'G' {
                    gps_obs_types.push(tok.to_string());
                }
                got += 1;
            }
            pending_sys = if sys_ch == 'G' && gps_obs_types.len() < target_len {
                Some((sys_ch, target_len))
            } else if sys_ch != 'G' && got < target_len {
                Some((sys_ch, target_len - got))
            } else {
                None
            };
        }
    }
    if !saw_eoh {
        return Err("missing END OF HEADER in RINEX observation file".to_string());
    }
    if pending_sys.is_some() {
        return Err("incomplete SYS / # / OBS TYPES continuation in header".to_string());
    }

    let idx_c1c = gps_obs_types.iter().position(|s| s == "C1C");
    let idx_l1c = gps_obs_types.iter().position(|s| s == "L1C");
    let idx_d1c = gps_obs_types.iter().position(|s| s == "D1C");
    let idx_s1c = gps_obs_types.iter().position(|s| s == "S1C");

    let mut epochs = Vec::new();
    while let Some((line_idx, line)) = lines.next() {
        if !line.is_ascii() {
            return Err(format!("non-ASCII character on line {}", line_idx + 1));
        }
        if line.trim().is_empty() {
            continue;
        }
        if !line.starts_with('>') {
            return Err(format!(
                "expected '>' epoch record on line {}, got '{}'",
                line_idx + 1,
                line
            ));
        }
        let (week, sow, flag, num_sats, clock_offset_s) =
            parse_obs_epoch_header(line, line_idx + 1)?;

        if flag > 6 {
            return Err(format!(
                "invalid RINEX epoch flag {flag} on line {}",
                line_idx + 1
            ));
        }
        if flag >= 2 {
            for _ in 0..num_sats {
                lines.next().ok_or_else(|| {
                    format!("truncated special epoch record after line {}", line_idx + 1)
                })?;
            }
            continue;
        }

        let mut sats = Vec::new();
        for _ in 0..num_sats {
            let (s_idx, sline) = lines.next().ok_or_else(|| {
                format!(
                    "truncated satellite list in epoch starting on line {}",
                    line_idx + 1
                )
            })?;
            if !sline.is_ascii() || sline.len() < 3 {
                return Err(format!(
                    "malformed satellite observation line {}",
                    s_idx + 1
                ));
            }
            let sys = sline.as_bytes()[0];
            if sys != b'G' {
                if !matches!(sys, b'R' | b'E' | b'C' | b'J' | b'S' | b'I') {
                    return Err(format!(
                        "invalid satellite system '{}' on line {}",
                        sys as char,
                        s_idx + 1
                    ));
                }
                continue;
            }
            if gps_obs_types.is_empty() {
                return Err("GPS observation present without 'G' SYS / # / OBS TYPES".to_string());
            }
            let prn: u8 = slice_ascii(sline, 1, 3)
                .trim()
                .parse()
                .map_err(|_| format!("invalid GPS PRN on line {}", s_idx + 1))?;
            if !(1..=32).contains(&prn) {
                return Err(format!("GPS PRN {prn} out of range on line {}", s_idx + 1));
            }

            let c1c = read_obs_slot(sline, idx_c1c, s_idx + 1)?.map(|(v, _)| v);
            let l1c_pair = read_obs_slot(sline, idx_l1c, s_idx + 1)?;
            let d1c = read_obs_slot(sline, idx_d1c, s_idx + 1)?.map(|(v, _)| v);
            let s1c = read_obs_slot(sline, idx_s1c, s_idx + 1)?.map(|(v, _)| v);

            sats.push(SatObs {
                prn,
                c1c,
                l1c: l1c_pair.map(|(v, _)| v),
                l1c_lli: l1c_pair.map_or(0, |(_, lli)| lli),
                d1c,
                s1c,
            });
        }

        epochs.push(ObsEpoch {
            week,
            sow,
            flag,
            clock_offset_s,
            sats,
        });
    }

    Ok(RinexObs {
        gps_obs_types,
        epochs,
    })
}

fn parse_obs_epoch_header(
    line: &str,
    line_no: usize,
) -> Result<(i32, f64, u8, usize, Option<f64>), String> {
    if line.len() < 35 {
        return Err(format!("short RINEX 3 epoch header on line {line_no}"));
    }
    let year: i32 = slice_ascii(line, 2, 6)
        .trim()
        .parse()
        .map_err(|_| format!("invalid year on line {line_no}"))?;
    let month: u32 = slice_ascii(line, 7, 9)
        .trim()
        .parse()
        .map_err(|_| format!("invalid month on line {line_no}"))?;
    let day: u32 = slice_ascii(line, 10, 12)
        .trim()
        .parse()
        .map_err(|_| format!("invalid day on line {line_no}"))?;
    let hour: u32 = slice_ascii(line, 13, 15)
        .trim()
        .parse()
        .map_err(|_| format!("invalid hour on line {line_no}"))?;
    let min: u32 = slice_ascii(line, 16, 18)
        .trim()
        .parse()
        .map_err(|_| format!("invalid minute on line {line_no}"))?;
    let sec = parse_fortran_f64(slice_ascii(line, 18, 29))
        .map_err(|_| format!("invalid second on line {line_no}"))?;
    let (week, sow) = calendar_to_gps(year, month, day, hour, min, sec)
        .ok_or_else(|| format!("out-of-range epoch date/time on line {line_no}"))?;
    let flag: u8 = slice_ascii(line, 31, 32)
        .trim()
        .parse()
        .map_err(|_| format!("invalid epoch flag on line {line_no}"))?;
    let num_sats: usize = slice_ascii(line, 32, 35)
        .trim()
        .parse()
        .map_err(|_| format!("invalid satellite count on line {line_no}"))?;
    let clk_str = slice_ascii(line, 41, 56).trim();
    let clock_offset_s = if clk_str.is_empty() {
        None
    } else {
        Some(
            parse_fortran_f64(clk_str)
                .map_err(|_| format!("invalid receiver clock offset on line {line_no}"))?,
        )
    };
    Ok((week, sow, flag, num_sats, clock_offset_s))
}

fn read_obs_slot(
    line: &str,
    slot_idx: Option<usize>,
    line_no: usize,
) -> Result<Option<(f64, u8)>, String> {
    let Some(k) = slot_idx else {
        return Ok(None);
    };
    let start = 3 + 16 * k;
    let val_str = slice_ascii(line, start, start + 14).trim();
    if val_str.is_empty() {
        return Ok(None);
    }
    let val = parse_fortran_f64(val_str)
        .map_err(|_| format!("invalid observation value '{val_str}' on line {line_no}"))?;
    let lli_str = slice_ascii(line, start + 14, start + 15).trim();
    let lli = if lli_str.is_empty() {
        0u8
    } else {
        lli_str
            .parse::<u8>()
            .map_err(|_| format!("invalid LLI digit '{lli_str}' on line {line_no}"))?
    };
    Ok(Some((val, lli)))
}
