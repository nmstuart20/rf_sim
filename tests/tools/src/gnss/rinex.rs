//! Readers for RINEX 2.11 / 3.0x GPS LNAV navigation files and RINEX 3.0x observation files.

#[path = "rinex_obs.rs"]
mod rinex_obs;

use super::time::{add_gps, calendar_to_gps, gps_diff_s, wrap_half_week};
use super::{GPS_PI, RELATIVITY_F, WGS84_MU, WGS84_OMEGA_E};
pub use rinex_obs::{ObsEpoch, RinexObs, SatObs, parse_rinex_obs};

/// Broadcast Klobuchar ionospheric model parameters (`alpha_0..3`, `beta_0..3`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Klobuchar {
    /// Amplitude coefficients in `s`, `s/semi-circle`, `s/semi-circle^2`, `s/semi-circle^3`.
    pub alpha: [f64; 4],
    /// Period coefficients in `s`, `s/semi-circle`, `s/semi-circle^2`, `s/semi-circle^3`.
    pub beta: [f64; 4],
}

/// One broadcast GPS LNAV ephemeris and clock parameter set parsed from RINEX.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NavRecord {
    /// GPS PRN number (`1..=32`).
    pub prn: u8,
    /// GPS week of `toc`.
    pub toc_week: i32,
    /// Clock data reference time of week `t_oc` in seconds.
    pub toc: f64,
    /// SV clock bias `a_f0` in seconds.
    pub af0: f64,
    /// SV clock drift `a_f1` in s/s.
    pub af1: f64,
    /// SV clock drift rate `a_f2` in s/s^2.
    pub af2: f64,
    /// Issue of Data, Ephemeris.
    pub iode: f64,
    /// Sine harmonic correction to orbit radius `C_rs` in metres.
    pub crs: f64,
    /// Mean motion difference `Delta_n` in rad/s.
    pub delta_n: f64,
    /// Mean anomaly at reference time `M_0` in radians.
    pub m0: f64,
    /// Cosine harmonic correction to argument of latitude `C_uc` in radians.
    pub cuc: f64,
    /// Orbital eccentricity `e`.
    pub e: f64,
    /// Sine harmonic correction to argument of latitude `C_us` in radians.
    pub cus: f64,
    /// Square root of semi-major axis `sqrt(A)` in `m^(1/2)`.
    pub sqrt_a: f64,
    /// Continuous GPS week associated with `toe`.
    pub toe_week: i32,
    /// Ephemeris reference time of week `t_oe` in seconds.
    pub toe: f64,
    /// Cosine harmonic correction to inclination `C_ic` in radians.
    pub cic: f64,
    /// Longitude of ascending node at weekly epoch `Omega_0` in radians.
    pub omega0: f64,
    /// Sine harmonic correction to inclination `C_is` in radians.
    pub cis: f64,
    /// Inclination angle at reference time `i_0` in radians.
    pub i0: f64,
    /// Cosine harmonic correction to orbit radius `C_rc` in metres.
    pub crc: f64,
    /// Argument of perigee `omega` in radians.
    pub omega: f64,
    /// Rate of right ascension `Omega_dot` in rad/s.
    pub omega_dot: f64,
    /// Rate of inclination angle `IDOT` in rad/s.
    pub idot: f64,
    /// Codes on L2 channel.
    pub codes_on_l2: f64,
    /// L2 P-code data flag.
    pub l2_p_data_flag: f64,
    /// SV User Range Accuracy (URA) in metres.
    pub sv_accuracy_m: f64,
    /// SV health bits.
    pub sv_health: f64,
    /// Estimated group delay differential `T_GD` in seconds.
    pub tgd: f64,
    /// Issue of Data, Clock.
    pub iodc: f64,
    /// Transmission time of message in GPS seconds of week.
    pub t_tm: f64,
    /// Fit interval in hours (`4.0` when omitted or zero in RINEX).
    pub fit_interval_h: f64,
}

fn quantize_pow2(val: f64, exp: i32) -> f64 {
    libm::ldexp(libm::round(libm::ldexp(val, -exp)), exp)
}

fn quantize_sc_pow2(rad_val: f64, exp: i32) -> f64 {
    quantize_pow2(rad_val / GPS_PI, exp) * GPS_PI
}

impl NavRecord {
    /// Return a copy with every orbit/clock parameter rounded to its LNAV LSB scale factor
    /// per IS-GPS-200N Tables 20-I and 20-III (with angles in semi-circles).
    pub fn quantized(&self) -> Self {
        let mut q = *self;
        q.toc = quantize_pow2(q.toc, 4);
        q.toe = quantize_pow2(q.toe, 4);
        q.af0 = quantize_pow2(q.af0, -31);
        q.af1 = quantize_pow2(q.af1, -43);
        q.af2 = quantize_pow2(q.af2, -55);
        q.tgd = quantize_pow2(q.tgd, -31);
        q.crs = quantize_pow2(q.crs, -5);
        q.crc = quantize_pow2(q.crc, -5);
        q.delta_n = quantize_sc_pow2(q.delta_n, -43);
        q.m0 = quantize_sc_pow2(q.m0, -31);
        q.cuc = quantize_pow2(q.cuc, -29);
        q.cus = quantize_pow2(q.cus, -29);
        q.cic = quantize_pow2(q.cic, -29);
        q.cis = quantize_pow2(q.cis, -29);
        q.e = quantize_pow2(q.e, -33);
        q.sqrt_a = quantize_pow2(q.sqrt_a, -19);
        q.omega0 = quantize_sc_pow2(q.omega0, -31);
        q.i0 = quantize_sc_pow2(q.i0, -31);
        q.omega = quantize_sc_pow2(q.omega, -31);
        q.omega_dot = quantize_sc_pow2(q.omega_dot, -43);
        q.idot = quantize_sc_pow2(q.idot, -43);
        q
    }

    /// Start-of-use GPS time `(week, sow)` = `toe - half_fit` rounded up to a 30 s frame boundary.
    pub fn start_of_use_gps(&self) -> (i32, f64) {
        let half_fit_s = if self.fit_interval_h > 4.0 {
            0.5 * self.fit_interval_h * 3600.0
        } else {
            7200.0
        };
        let (w, s) = add_gps(self.toe_week, self.toe, -half_fit_s);
        let rounded_s = libm::ceil((s - 1e-9) / 30.0) * 30.0;
        add_gps(w, 0.0, rounded_s)
    }

    /// RTKLIB single-point URA variance (`m^2`) mapped from `sv_accuracy_m` (`2.4^2` for URA index 0).
    pub fn rtklib_ura_variance_m2(&self) -> f64 {
        const URA_VALUES: [f64; 15] = [
            2.4, 3.4, 4.85, 6.85, 9.65, 13.65, 24.0, 48.0, 96.0, 192.0, 384.0, 768.0, 1536.0,
            3072.0, 6144.0,
        ];
        if self.sv_accuracy_m < 0.0 || !self.sv_accuracy_m.is_finite() {
            return 6144.0 * 6144.0;
        }
        for &u in &URA_VALUES {
            if self.sv_accuracy_m <= u + 1e-6 {
                return u * u;
            }
        }
        6144.0 * 6144.0
    }

    /// Evaluate SV antenna phase-centre ECEF position `[x, y, z]` (m) and L1 C/A SV clock
    /// correction `dt_sv - T_GD` (s) at GPS transmission time `(week, sow)`.
    pub fn position_and_clock_l1(&self, week: i32, sow: f64) -> ([f64; 3], f64) {
        let a = self.sqrt_a * self.sqrt_a;
        let tk = gps_diff_s(week, sow, self.toe_week, self.toe);
        let n0 = (WGS84_MU / (a * a * a)).sqrt();
        let mk = self.m0 + (n0 + self.delta_n) * tk;

        let mut ek = mk;
        for _ in 0..20 {
            let (sin_e, cos_e) = libm::sincos(ek);
            let step = (mk - ek + self.e * sin_e) / (1.0 - self.e * cos_e);
            ek += step;
            if step.abs() < 1e-14 {
                break;
            }
        }
        let (sin_e, cos_e) = libm::sincos(ek);
        let vk = libm::atan2((1.0 - self.e * self.e).sqrt() * sin_e, cos_e - self.e);
        let phi_k = vk + self.omega;
        let (sin_2phi, cos_2phi) = libm::sincos(2.0 * phi_k);

        let u_k = phi_k + self.cus * sin_2phi + self.cuc * cos_2phi;
        let r_k = a * (1.0 - self.e * cos_e) + self.crs * sin_2phi + self.crc * cos_2phi;
        let i_k = self.i0 + self.cis * sin_2phi + self.cic * cos_2phi + self.idot * tk;

        let (sin_u, cos_u) = libm::sincos(u_k);
        let xp = r_k * cos_u;
        let yp = r_k * sin_u;
        let omega_k =
            self.omega0 + (self.omega_dot - WGS84_OMEGA_E) * tk - WGS84_OMEGA_E * self.toe;
        let (sin_om, cos_om) = libm::sincos(omega_k);
        let (sin_i, cos_i) = libm::sincos(i_k);

        let pos = [
            xp * cos_om - yp * cos_i * sin_om,
            xp * sin_om + yp * cos_i * cos_om,
            yp * sin_i,
        ];

        let dt_oc = gps_diff_s(week, sow, self.toc_week, self.toc);
        let dt_r = RELATIVITY_F * self.e * self.sqrt_a * sin_e;
        let dt_sv_l1 = self.af0 + self.af1 * dt_oc + self.af2 * dt_oc * dt_oc + dt_r - self.tgd;
        (pos, dt_sv_l1)
    }
}

/// Parsed RINEX GPS navigation file.
#[derive(Clone, Debug, PartialEq)]
pub struct RinexNav {
    /// RINEX major version (`2` or `3`).
    pub version_major: u8,
    /// Optional Klobuchar ionospheric coefficients from the header.
    pub klobuchar: Option<Klobuchar>,
    /// Broadcast GPS LNAV ephemeris sets in file order.
    pub records: Vec<NavRecord>,
}

impl RinexNav {
    /// Return a copy with all [`NavRecord`] entries quantized to LNAV scale factors.
    pub fn quantized(&self) -> Self {
        Self {
            version_major: self.version_major,
            klobuchar: self.klobuchar,
            records: self.records.iter().map(NavRecord::quantized).collect(),
        }
    }

    /// Select the active broadcast ephemeris for `prn` at GPS time `(week, sow)`:
    /// among sets with `start_of_use <= t`, the latest one already started.
    pub fn select(&self, prn: u8, week: i32, sow: f64) -> Option<&NavRecord> {
        let mut best_started: Option<(&NavRecord, (i32, f64))> = None;
        let mut earliest: Option<(&NavRecord, (i32, f64))> = None;
        for rec in &self.records {
            if rec.prn != prn {
                continue;
            }
            let start = rec.start_of_use_gps();
            let dt_from_start = gps_diff_s(week, sow, start.0, start.1);
            if dt_from_start >= -1e-6 {
                let replace = match best_started {
                    None => true,
                    Some((prev_rec, prev_start)) => {
                        let cmp_start = gps_diff_s(start.0, start.1, prev_start.0, prev_start.1);
                        if cmp_start.abs() > 1e-6 {
                            cmp_start > 0.0
                        } else {
                            gps_diff_s(rec.toe_week, rec.toe, prev_rec.toe_week, prev_rec.toe)
                                >= 0.0
                        }
                    }
                };
                if replace {
                    best_started = Some((rec, start));
                }
            } else {
                let replace = match earliest {
                    None => true,
                    Some((_, prev_start)) => {
                        gps_diff_s(start.0, start.1, prev_start.0, prev_start.1) < 0.0
                    }
                };
                if replace {
                    earliest = Some((rec, start));
                }
            }
        }
        best_started.or(earliest).map(|(r, _)| r)
    }
}

/// Parse a FORTRAN or standard floating-point token (allowing `D`/`d` exponents and `.1770D-07`).
pub fn parse_fortran_f64(s: &str) -> Result<f64, String> {
    let t = s.trim();
    if t.is_empty() {
        return Err("empty numeric field".to_string());
    }
    let normalized: String = t
        .chars()
        .map(|c| if c == 'D' || c == 'd' { 'E' } else { c })
        .collect();
    let v: f64 = normalized
        .parse()
        .map_err(|_| format!("invalid float '{t}'"))?;
    if !v.is_finite() {
        return Err(format!("non-finite float '{t}'"));
    }
    Ok(v)
}

pub(super) fn slice_ascii(line: &str, start: usize, end: usize) -> &str {
    if start >= line.len() {
        ""
    } else {
        &line[start..end.min(line.len())]
    }
}

fn parse_4_floats_fixed(s: &str, start: usize, width: usize) -> Result<[f64; 4], String> {
    let mut out = [0.0f64; 4];
    let mut ok = true;
    for (k, dst) in out.iter_mut().enumerate() {
        let field = slice_ascii(s, start + k * width, start + (k + 1) * width);
        match parse_fortran_f64(field) {
            Ok(v) => *dst = v,
            Err(_) => {
                ok = false;
                break;
            }
        }
    }
    if ok {
        return Ok(out);
    }
    let mut toks = slice_ascii(s, start, s.len()).split_whitespace();
    for dst in &mut out {
        let tok = toks
            .next()
            .ok_or_else(|| format!("expected 4 floats in '{s}'"))?;
        *dst = parse_fortran_f64(tok)?;
    }
    Ok(out)
}

/// Parse a RINEX 2.11 or 3.0x GPS navigation file from text.
pub fn parse_rinex_nav(input: &str) -> Result<RinexNav, String> {
    let mut lines = input.lines().enumerate().peekable();
    let (_, first) = lines
        .next()
        .ok_or_else(|| "empty RINEX navigation file".to_string())?;
    if !first.is_ascii() {
        return Err("non-ASCII character in RINEX navigation header".to_string());
    }
    let first_label = slice_ascii(first, 60, first.len()).trim();
    if first_label != "RINEX VERSION / TYPE" {
        return Err(format!("missing RINEX VERSION / TYPE header: '{first}'"));
    }
    let ver_str = slice_ascii(first, 0, 20).trim();
    let ver: f64 = ver_str
        .parse()
        .map_err(|_| format!("invalid RINEX version '{ver_str}'"))?;
    let version_major = if (2.0..3.0).contains(&ver) {
        2u8
    } else if (3.0..4.0).contains(&ver) {
        3u8
    } else {
        return Err(format!("unsupported RINEX navigation version {ver_str}"));
    };
    let file_type = slice_ascii(first, 20, 40).trim();
    if !file_type.starts_with('N') {
        return Err(format!(
            "expected RINEX navigation file ('N'), got '{file_type}'"
        ));
    }

    let mut alpha: Option<[f64; 4]> = None;
    let mut beta: Option<[f64; 4]> = None;
    let mut saw_eoh = false;

    for (line_idx, line) in lines.by_ref() {
        if !line.is_ascii() {
            return Err(format!("non-ASCII character on line {}", line_idx + 1));
        }
        let content = slice_ascii(line, 0, 60);
        let label = slice_ascii(line, 60, line.len()).trim();
        match label {
            "END OF HEADER" => {
                saw_eoh = true;
                break;
            }
            "ION ALPHA" => {
                alpha = Some(parse_4_floats_fixed(content, 2, 12)?);
            }
            "ION BETA" => {
                beta = Some(parse_4_floats_fixed(content, 2, 12)?);
            }
            "IONOSPHERIC CORR" => {
                let tag = slice_ascii(content, 0, 4).trim();
                if tag == "GPSA" {
                    alpha = Some(parse_4_floats_fixed(content, 5, 12)?);
                } else if tag == "GPSB" {
                    beta = Some(parse_4_floats_fixed(content, 5, 12)?);
                }
            }
            _ => {}
        }
    }
    if !saw_eoh {
        return Err("missing END OF HEADER in RINEX navigation file".to_string());
    }

    let klobuchar = match (alpha, beta) {
        (Some(a), Some(b)) => Some(Klobuchar { alpha: a, beta: b }),
        _ => None,
    };

    let mut records = Vec::new();
    while let Some((line_idx, hdr)) = lines.next() {
        if !hdr.is_ascii() {
            return Err(format!("non-ASCII character on line {}", line_idx + 1));
        }
        if hdr.trim().is_empty() {
            continue;
        }

        let (prn, toc_week, toc_sow, af0, af1, af2, col_start) = if version_major == 3 {
            let sys = hdr.as_bytes()[0];
            if sys != b'G' {
                if !matches!(sys, b'R' | b'E' | b'C' | b'J' | b'S' | b'I') {
                    return Err(format!(
                        "invalid system '{}' on line {}",
                        sys as char,
                        line_idx + 1
                    ));
                }
                let sat_num: u8 = slice_ascii(hdr, 1, 3)
                    .trim()
                    .parse()
                    .map_err(|_| format!("invalid satellite ID on line {}", line_idx + 1))?;
                if sat_num == 0 {
                    return Err(format!("zero satellite number on line {}", line_idx + 1));
                }
                let mut cont_count = 0usize;
                while let Some(&(_, next_line)) = lines.peek() {
                    if !next_line.is_ascii() {
                        return Err("non-ASCII line in RINEX navigation body".to_string());
                    }
                    if next_line.starts_with(' ') {
                        lines.next();
                        cont_count += 1;
                    } else {
                        break;
                    }
                }
                if cont_count < 3 {
                    return Err(format!(
                        "truncated non-GPS navigation record starting on line {}",
                        line_idx + 1
                    ));
                }
                continue;
            }
            let prn: u8 = slice_ascii(hdr, 1, 3)
                .trim()
                .parse()
                .map_err(|_| format!("invalid GPS PRN on line {}", line_idx + 1))?;
            if !(1..=32).contains(&prn) {
                return Err(format!(
                    "GPS PRN {prn} out of range on line {}",
                    line_idx + 1
                ));
            }
            let (tw, ts) = parse_nav_epoch_v3(slice_ascii(hdr, 3, 23), line_idx + 1)?;
            let af0 = parse_fortran_f64(slice_ascii(hdr, 23, 42))?;
            let af1 = parse_fortran_f64(slice_ascii(hdr, 42, 61))?;
            let af2 = parse_fortran_f64(slice_ascii(hdr, 61, 80))?;
            (prn, tw, ts, af0, af1, af2, 4usize)
        } else {
            let prn: u8 = slice_ascii(hdr, 0, 2)
                .trim()
                .parse()
                .map_err(|_| format!("invalid GPS PRN on line {}", line_idx + 1))?;
            if !(1..=32).contains(&prn) {
                return Err(format!(
                    "GPS PRN {prn} out of range on line {}",
                    line_idx + 1
                ));
            }
            let (tw, ts) = parse_nav_epoch_v2(slice_ascii(hdr, 2, 22), line_idx + 1)?;
            let af0 = parse_fortran_f64(slice_ascii(hdr, 22, 41))?;
            let af1 = parse_fortran_f64(slice_ascii(hdr, 41, 60))?;
            let af2 = parse_fortran_f64(slice_ascii(hdr, 60, 79))?;
            (prn, tw, ts, af0, af1, af2, 3usize)
        };

        let mut vals = [0.0f64; 28];
        for row in 0..7usize {
            let (c_idx, cline) = lines.next().ok_or_else(|| {
                format!(
                    "truncated GPS navigation record starting on line {}",
                    line_idx + 1
                )
            })?;
            if !cline.is_ascii() {
                return Err(format!("non-ASCII character on line {}", c_idx + 1));
            }
            for col in 0..4usize {
                let slot = row * 4 + col;
                let field = slice_ascii(cline, col_start + 19 * col, col_start + 19 * (col + 1));
                if field.trim().is_empty() {
                    // Orbit line 7 fit interval (slot 25) and spare fields (slots 26, 27) may be blank.
                    if slot >= 25 {
                        vals[slot] = 0.0;
                    } else {
                        return Err(format!(
                            "missing required ephemeris field (row {}, col {}) on line {}",
                            row + 1,
                            col + 1,
                            c_idx + 1
                        ));
                    }
                } else {
                    vals[slot] = parse_fortran_f64(field)?;
                }
            }
        }

        let toe = vals[8];
        // Derive continuous toe_week from toc + wrapped (toe - toc) so week rollover and
        // 10-bit week fields are both handled unambiguously.
        let (toe_week, _) = add_gps(toc_week, toc_sow, wrap_half_week(toe - toc_sow));
        let fit_interval_h = if vals[25] > 0.0 { vals[25] } else { 4.0 };
        if vals[7] <= 0.0 || !(0.0..1.0).contains(&vals[5]) {
            return Err(format!(
                "unphysical orbit parameters (sqrt_a={}, e={}) on line {}",
                vals[7],
                vals[5],
                line_idx + 1
            ));
        }

        records.push(NavRecord {
            prn,
            toc_week,
            toc: toc_sow,
            af0,
            af1,
            af2,
            iode: vals[0],
            crs: vals[1],
            delta_n: vals[2],
            m0: vals[3],
            cuc: vals[4],
            e: vals[5],
            cus: vals[6],
            sqrt_a: vals[7],
            toe_week,
            toe,
            cic: vals[9],
            omega0: vals[10],
            cis: vals[11],
            i0: vals[12],
            crc: vals[13],
            omega: vals[14],
            omega_dot: vals[15],
            idot: vals[16],
            codes_on_l2: vals[17],
            l2_p_data_flag: vals[19],
            sv_accuracy_m: vals[20],
            sv_health: vals[21],
            tgd: vals[22],
            iodc: vals[23],
            t_tm: vals[24],
            fit_interval_h,
        });
    }

    Ok(RinexNav {
        version_major,
        klobuchar,
        records,
    })
}

fn parse_nav_epoch_v3(s: &str, line_no: usize) -> Result<(i32, f64), String> {
    let mut it = s.split_whitespace();
    let year: i32 = it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid year on line {line_no}"))?;
    let month: u32 = it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid month on line {line_no}"))?;
    let day: u32 = it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid day on line {line_no}"))?;
    let hour: u32 = it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid hour on line {line_no}"))?;
    let min: u32 = it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid minute on line {line_no}"))?;
    let sec: f64 = it
        .next()
        .and_then(|v| parse_fortran_f64(v).ok())
        .ok_or_else(|| format!("invalid second on line {line_no}"))?;
    calendar_to_gps(year, month, day, hour, min, sec)
        .ok_or_else(|| format!("out-of-range epoch on line {line_no}"))
}

fn parse_nav_epoch_v2(s: &str, line_no: usize) -> Result<(i32, f64), String> {
    let mut it = s.split_whitespace();
    let yy: i32 = it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid 2-digit year on line {line_no}"))?;
    if !(0..=99).contains(&yy) {
        return Err(format!("2-digit year out of range on line {line_no}"));
    }
    let year = if yy >= 80 { 1900 + yy } else { 2000 + yy };
    let month: u32 = it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid month on line {line_no}"))?;
    let day: u32 = it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid day on line {line_no}"))?;
    let hour: u32 = it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid hour on line {line_no}"))?;
    let min: u32 = it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid minute on line {line_no}"))?;
    let sec: f64 = it
        .next()
        .and_then(|v| parse_fortran_f64(v).ok())
        .ok_or_else(|| format!("invalid second on line {line_no}"))?;
    calendar_to_gps(year, month, day, hour, min, sec)
        .ok_or_else(|| format!("out-of-range epoch on line {line_no}"))
}
