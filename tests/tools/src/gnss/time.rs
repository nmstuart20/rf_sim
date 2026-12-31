//! GPS and UTC calendar/time conversions without floating-point epoch loss.

/// Days from 1970-01-01 to the GPS epoch 1980-01-06.
pub const GPS_EPOCH_DAYS: i64 = 3657;

/// Seconds per GPS week.
pub const WEEK_SECONDS: f64 = 604_800.0;

/// Half of a GPS week in seconds.
pub const HALF_WEEK_SECONDS: f64 = 302_400.0;

/// Wrap a time difference into `[-302_400, +302_400]` seconds (modulo one GPS week).
pub fn wrap_half_week(dt: f64) -> f64 {
    dt - WEEK_SECONDS * libm::round(dt / WEEK_SECONDS)
}

/// Normalize `(week, sow)` so that `0.0 <= sow < 604_800.0`.
pub fn normalize_gps(week: i32, sow: f64) -> (i32, f64) {
    let dw = libm::floor(sow / WEEK_SECONDS);
    let mut s = sow - dw * WEEK_SECONDS;
    let mut w = week + (dw as i32);
    if s >= WEEK_SECONDS {
        s -= WEEK_SECONDS;
        w += 1;
    } else if s < 0.0 {
        s += WEEK_SECONDS;
        w -= 1;
    }
    (w, s)
}

/// Advance `(week, sow)` by `dt_s` seconds.
pub fn add_gps(week: i32, sow: f64, dt_s: f64) -> (i32, f64) {
    normalize_gps(week, sow + dt_s)
}

/// Difference `(week_a, sow_a) - (week_b, sow_b)` in seconds, handling week rollover
/// and 10-bit or unset (`0`) week numbers sensibly.
pub fn gps_diff_s(week_a: i32, sow_a: f64, week_b: i32, sow_b: f64) -> f64 {
    if week_a <= 0 || week_b <= 0 {
        return wrap_half_week(sow_a - sow_b);
    }
    let mut wa = week_a;
    if wa < 1024 && week_b >= 1024 {
        let cycles = (week_b - wa + 512).div_euclid(1024);
        wa += cycles * 1024;
    } else if week_b < 1024 && wa >= 1024 {
        let cycles = (wa - week_b + 512).div_euclid(1024);
        wa -= cycles * 1024;
    }
    let raw = f64::from(wa - week_b) * WEEK_SECONDS + (sow_a - sow_b);
    // Guard against off-by-one week tags right on a week-rollover boundary.
    let wrapped = wrap_half_week(sow_a - sow_b);
    if (raw - wrapped).abs() > HALF_WEEK_SECONDS && (wa - week_b).abs() <= 1 {
        wrapped
    } else {
        raw
    }
}

fn is_leap_year(year: i32) -> bool {
    (year % 4 == 0 && year % 100 != 0) || (year % 400 == 0)
}

fn days_in_month(year: i32, month: u32) -> Option<u32> {
    match month {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => Some(31),
        4 | 6 | 9 | 11 => Some(30),
        2 => Some(if is_leap_year(year) { 29 } else { 28 }),
        _ => None,
    }
}

/// Convert a Gregorian date `(year, month, day)` to days since `1970-01-01`.
pub fn days_from_civil(year: i32, month: u32, day: u32) -> Option<i64> {
    let dim = days_in_month(year, month)?;
    if day == 0 || day > dim {
        return None;
    }
    let y = i64::from(year) - i64::from(month <= 2);
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let m = i64::from(month);
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + i64::from(day) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    Some(era * 146_097 + doe - 719_468)
}

/// Convert a calendar timestamp in GPS time to `(gps_week, gps_sow)`.
pub fn calendar_to_gps(
    year: i32,
    month: u32,
    day: u32,
    hour: u32,
    min: u32,
    sec: f64,
) -> Option<(i32, f64)> {
    if hour >= 24 || min >= 60 || !sec.is_finite() || !(0.0..61.0).contains(&sec) {
        return None;
    }
    let days = days_from_civil(year, month, day)? - GPS_EPOCH_DAYS;
    let week = (days.div_euclid(7)) as i32;
    let dow = days.rem_euclid(7);
    let sow = (dow as f64) * 86_400.0 + f64::from(hour) * 3600.0 + f64::from(min) * 60.0 + sec;
    Some(normalize_gps(week, sow))
}

/// Convert UTC `(days_since_1970, sec_of_day)` plus `gps_utc_offset_s` (`t_GPS - t_UTC`)
/// into `(gps_week, gps_sow)`.
pub fn utc_to_gps(utc_days: i64, sec_of_day: f64, gps_utc_offset_s: f64) -> (i32, f64) {
    let gps_days = utc_days - GPS_EPOCH_DAYS;
    let week = (gps_days.div_euclid(7)) as i32;
    let dow = gps_days.rem_euclid(7);
    let sow = (dow as f64) * 86_400.0 + sec_of_day + gps_utc_offset_s;
    normalize_gps(week, sow)
}

/// Parse an ISO-8601 UTC timestamp such as `"2024-06-28T12:25:37Z"` into
/// `(days_since_1970, sec_of_day)`.
pub fn parse_iso8601_utc(s: &str) -> Result<(i64, f64), String> {
    let s = s.trim();
    let core = s
        .strip_suffix('Z')
        .or_else(|| s.strip_suffix('z'))
        .or_else(|| s.strip_suffix("+00:00"))
        .ok_or_else(|| format!("expected UTC timestamp ending in Z: {s}"))?;
    let (date_part, time_part) = core
        .split_once('T')
        .or_else(|| core.split_once('t'))
        .or_else(|| core.split_once(' '))
        .ok_or_else(|| format!("invalid ISO-8601 timestamp: {s}"))?;
    let mut d_it = date_part.split('-');
    let year: i32 = d_it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid year in timestamp: {s}"))?;
    let month: u32 = d_it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid month in timestamp: {s}"))?;
    let day: u32 = d_it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid day in timestamp: {s}"))?;
    if d_it.next().is_some() {
        return Err(format!("extra date component in timestamp: {s}"));
    }
    let (hour, min, sec) = parse_hms(time_part, s)?;
    let days =
        days_from_civil(year, month, day).ok_or_else(|| format!("out-of-range date in: {s}"))?;
    let sec_of_day = f64::from(hour) * 3600.0 + f64::from(min) * 60.0 + sec;
    Ok((days, sec_of_day))
}

/// Parse `"2024-Jun-28 12:26:18.500000"` into UTC `(days_since_1970, sec_of_day)`.
pub fn parse_gnss_sdr_utc(s: &str) -> Option<(i64, f64)> {
    let mut parts = s.split_whitespace();
    let date_part = parts.next()?;
    let time_part = parts.next()?;
    let mut d_it = date_part.split('-');
    let year: i32 = d_it.next()?.parse().ok()?;
    let mon_str = d_it.next()?;
    let month: u32 = match mon_str {
        "Jan" => 1,
        "Feb" => 2,
        "Mar" => 3,
        "Apr" => 4,
        "May" => 5,
        "Jun" => 6,
        "Jul" => 7,
        "Aug" => 8,
        "Sep" => 9,
        "Oct" => 10,
        "Nov" => 11,
        "Dec" => 12,
        other => other.parse().ok()?,
    };
    let day: u32 = d_it.next()?.parse().ok()?;
    if d_it.next().is_some() {
        return None;
    }
    let (hour, min, sec) = parse_hms(time_part, s).ok()?;
    let days = days_from_civil(year, month, day)?;
    Some((days, f64::from(hour) * 3600.0 + f64::from(min) * 60.0 + sec))
}

fn parse_hms(time_part: &str, ctx: &str) -> Result<(u32, u32, f64), String> {
    let mut t_it = time_part.split(':');
    let hour: u32 = t_it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid hour in timestamp: {ctx}"))?;
    let min: u32 = t_it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid minute in timestamp: {ctx}"))?;
    let sec: f64 = t_it
        .next()
        .and_then(|v| v.parse().ok())
        .ok_or_else(|| format!("invalid second in timestamp: {ctx}"))?;
    if t_it.next().is_some()
        || hour >= 24
        || min >= 60
        || !sec.is_finite()
        || !(0.0..61.0).contains(&sec)
    {
        return Err(format!("out-of-range time in timestamp: {ctx}"));
    }
    Ok((hour, min, sec))
}
