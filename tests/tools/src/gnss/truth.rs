//! Truth JSON reader and Hermite / piecewise-linear interpolators for GNSS scoring.

use super::SPEED_OF_LIGHT_MPS;
use serde_json::Value;
use std::collections::BTreeMap;

/// One sample knot of a receiver antenna phase-centre trajectory and oscillator error.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReceiverKnot {
    /// Truth time in seconds (`time_ps * 1e-12`).
    pub t_s: f64,
    /// WGS84 ECEF antenna phase-centre position in metres.
    pub pos_m: [f64; 3],
    /// WGS84 ECEF antenna phase-centre velocity in m/s.
    pub vel_m_s: [f64; 3],
    /// Receiver oscillator time gained (nominal minus actual) in seconds.
    pub osc_err_s: f64,
}

/// Sorted receiver trajectory supporting cubic Hermite position/velocity interpolation
/// and piecewise-linear oscillator error interpolation.
#[derive(Clone, Debug, PartialEq)]
pub struct ReceiverTrack {
    /// Knots sorted in ascending `t_s` order (non-empty).
    pub knots: Vec<ReceiverKnot>,
}

impl ReceiverTrack {
    /// First truth time in seconds.
    pub fn start_s(&self) -> f64 {
        self.knots[0].t_s
    }

    /// Last truth time in seconds.
    pub fn end_s(&self) -> f64 {
        self.knots[self.knots.len() - 1].t_s
    }

    /// Evaluate `(pos_m, vel_m_s, osc_err_s, osc_drift_ppm)` at truth time `t_s`.
    pub fn state_at(&self, t_s: f64) -> ([f64; 3], [f64; 3], f64, f64) {
        let n = self.knots.len();
        if n == 1 {
            let k = &self.knots[0];
            let dt = t_s - k.t_s;
            let pos = [
                k.pos_m[0] + k.vel_m_s[0] * dt,
                k.pos_m[1] + k.vel_m_s[1] * dt,
                k.pos_m[2] + k.vel_m_s[2] * dt,
            ];
            return (pos, k.vel_m_s, k.osc_err_s, 0.0);
        }
        if t_s <= self.knots[0].t_s {
            let k0 = &self.knots[0];
            let k1 = &self.knots[1];
            let dt = t_s - k0.t_s;
            let pos = [
                k0.pos_m[0] + k0.vel_m_s[0] * dt,
                k0.pos_m[1] + k0.vel_m_s[1] * dt,
                k0.pos_m[2] + k0.vel_m_s[2] * dt,
            ];
            let seg_dt = (k1.t_s - k0.t_s).max(1e-12);
            let rate = (k1.osc_err_s - k0.osc_err_s) / seg_dt;
            return (pos, k0.vel_m_s, k0.osc_err_s + rate * dt, rate * 1.0e6);
        }
        if t_s >= self.knots[n - 1].t_s {
            let k0 = &self.knots[n - 2];
            let k1 = &self.knots[n - 1];
            let dt = t_s - k1.t_s;
            let pos = [
                k1.pos_m[0] + k1.vel_m_s[0] * dt,
                k1.pos_m[1] + k1.vel_m_s[1] * dt,
                k1.pos_m[2] + k1.vel_m_s[2] * dt,
            ];
            let seg_dt = (k1.t_s - k0.t_s).max(1e-12);
            let rate = (k1.osc_err_s - k0.osc_err_s) / seg_dt;
            return (pos, k1.vel_m_s, k1.osc_err_s + rate * dt, rate * 1.0e6);
        }

        let hi = self.knots.partition_point(|k| k.t_s <= t_s).clamp(1, n - 1);
        let k0 = &self.knots[hi - 1];
        let k1 = &self.knots[hi];
        let dt = k1.t_s - k0.t_s;
        if dt <= 0.0 {
            return (k0.pos_m, k0.vel_m_s, k0.osc_err_s, 0.0);
        }
        let u = ((t_s - k0.t_s) / dt).clamp(0.0, 1.0);
        let om_u = 1.0 - u;
        let h00 = (1.0 + 2.0 * u) * om_u * om_u;
        let h10 = u * om_u * om_u;
        let h01 = u * u * (3.0 - 2.0 * u);
        let h11 = u * u * (u - 1.0);

        let dh00 = 6.0 * u * (u - 1.0);
        let dh10 = 3.0 * u * u - 4.0 * u + 1.0;
        let dh01 = -dh00;
        let dh11 = 3.0 * u * u - 2.0 * u;

        let mut pos = [0.0f64; 3];
        let mut vel = [0.0f64; 3];
        for c in 0..3 {
            pos[c] = h00 * k0.pos_m[c]
                + h10 * dt * k0.vel_m_s[c]
                + h01 * k1.pos_m[c]
                + h11 * dt * k1.vel_m_s[c];
            vel[c] = (dh00 * k0.pos_m[c] + dh01 * k1.pos_m[c]) / dt
                + dh10 * k0.vel_m_s[c]
                + dh11 * k1.vel_m_s[c];
        }
        let osc = k0.osc_err_s + u * (k1.osc_err_s - k0.osc_err_s);
        let rate = (k1.osc_err_s - k0.osc_err_s) / dt;
        (pos, vel, osc, rate * 1.0e6)
    }
}

/// One sample of a satellite's link budget track in `truth.json`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkSample {
    /// Truth time in seconds (`time_ps * 1e-12`).
    pub t_s: f64,
    /// Received signal power in dBW (`None` when `null` / zero power).
    pub received_power_dbw: Option<f64>,
    /// Whether the link was marked blocked at the receiver.
    pub rx_blocked: bool,
    /// Elevation of the satellite in degrees (90 when the truth does not say).
    pub elevation_deg: f64,
    /// Noise density the other satellites add, W/Hz (see [`CA_ON_CA_PER_HZ`]).
    pub interference_w_hz: f64,
}

/// What a C/A signal of 1 W adds to the noise density behind the correlator of another one,
/// 1/Hz: the integral of the squared sinc² spectrum, 2/(3 f_chip), or −61.9 dB/Hz.
pub const CA_ON_CA_PER_HZ: f64 = 2.0 / (3.0 * 1.023e6);

impl LinkSample {
    /// C/N0 behind the correlator in dB-Hz, with the other satellites counted as noise.
    /// `None` for zero power.
    pub fn cn0(&self, noise_dbw_hz: f64) -> Option<f64> {
        let noise = libm::pow(10.0, noise_dbw_hz / 10.0) + self.interference_w_hz;
        self.received_power_dbw
            .map(|p| p - 10.0 * libm::log10(noise))
    }
}

/// Fills in what the other satellites add to each one's noise, instant by instant.
fn add_interference(satellites: &mut BTreeMap<u8, SatTruth>) {
    let key = |t_s: f64| libm::round(t_s * 1.0e6) as i64;
    let watts = |s: &LinkSample| {
        s.received_power_dbw
            .map_or(0.0, |p| libm::pow(10.0, p / 10.0))
    };
    let mut total: BTreeMap<i64, f64> = BTreeMap::new();
    for s in satellites.values().flat_map(|s| &s.link_track) {
        *total.entry(key(s.t_s)).or_default() += watts(s);
    }
    for s in satellites.values_mut().flat_map(|s| &mut s.link_track) {
        let others = total.get(&key(s.t_s)).copied().unwrap_or(0.0) - watts(s);
        s.interference_w_hz = CA_ON_CA_PER_HZ * others.max(0.0);
    }
}

/// The receiver's elevation mask, degrees.
pub const HELD_ELEVATION_DEG: f64 = 5.0;
/// GNSS-SDR's default carrier lock test gives a satellite up at about 36 dB-Hz.
pub const HELD_DB_HZ: f64 = 38.0;
/// Time for finding a satellite and reading its orbit (30 s to 36 s of message).
pub const ACQUIRE_S: f64 = 60.0;

/// Per-satellite truth visibility intervals and link budget track.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SatTruth {
    /// Visibility intervals `[from_s, to_s]` in truth time.
    pub visible_s: Vec<[f64; 2]>,
    /// Link track samples sorted by `t_s`.
    pub link_track: Vec<LinkSample>,
}

impl SatTruth {
    /// Evaluate predicted C/N0 ([`LinkSample::cn0`], in dB-Hz) by linear interpolation
    /// at truth time `t_s`. Returns `None` when `link_track` is empty or power is zero.
    pub fn predicted_cn0_at(&self, t_s: f64, noise_dbw_hz: f64) -> Option<f64> {
        let n = self.link_track.len();
        if n == 0 {
            return None;
        }
        if n == 1 {
            return self.link_track[0].cn0(noise_dbw_hz);
        }
        if t_s <= self.link_track[0].t_s {
            if t_s < self.link_track[0].t_s - 0.5 {
                return None;
            }
            return self.link_track[0].cn0(noise_dbw_hz);
        }
        if t_s >= self.link_track[n - 1].t_s {
            if t_s > self.link_track[n - 1].t_s + 0.5 {
                return None;
            }
            return self.link_track[n - 1].cn0(noise_dbw_hz);
        }
        let hi = self
            .link_track
            .partition_point(|s| s.t_s <= t_s)
            .clamp(1, n - 1);
        let a = &self.link_track[hi - 1];
        let b = &self.link_track[hi];
        if (t_s - a.t_s).abs() < 1e-9 {
            return a.cn0(noise_dbw_hz);
        }
        if (t_s - b.t_s).abs() < 1e-9 {
            return b.cn0(noise_dbw_hz);
        }
        if a.rx_blocked != b.rx_blocked {
            return a.cn0(noise_dbw_hz);
        }
        let (Some(ca), Some(cb)) = (a.cn0(noise_dbw_hz), b.cn0(noise_dbw_hz)) else {
            return None;
        };
        let dt = b.t_s - a.t_s;
        let u = if dt > 0.0 {
            ((t_s - a.t_s) / dt).clamp(0.0, 1.0)
        } else {
            0.0
        };
        Some(ca + u * (cb - ca))
    }

    /// The smallest part of a time in which the satellite must be tracked that `arcs`
    /// (`[from, to]`, sorted) cover. Such a time is one in which the satellite stays above
    /// [`HELD_ELEVATION_DEG`] and [`HELD_DB_HZ`], after the first [`ACQUIRE_S`] of it.
    /// `None` when there is none of at least 10 s: nothing is required of the satellite.
    pub fn coverage(&self, arcs: &[[f64; 2]], noise_dbw_hz: f64) -> Option<f64> {
        let mut required: Vec<[f64; 2]> = Vec::new();
        let mut last = f64::NEG_INFINITY;
        for s in &self.link_track {
            let held = s.elevation_deg >= HELD_ELEVATION_DEG
                && s.cn0(noise_dbw_hz).is_some_and(|c| c >= HELD_DB_HZ);
            if held {
                match required.last_mut() {
                    Some(r) if r[1] == last => r[1] = s.t_s,
                    _ => required.push([s.t_s, s.t_s]),
                }
            }
            last = s.t_s;
        }
        required
            .iter()
            .map(|r| [r[0] + ACQUIRE_S, r[1]])
            .filter(|r| r[1] - r[0] >= 10.0)
            .map(|r| {
                let covered: f64 = arcs
                    .iter()
                    .map(|a| (a[1].min(r[1]) - a[0].max(r[0])).max(0.0))
                    .sum();
                covered / (r[1] - r[0])
            })
            .min_by(f64::total_cmp)
    }

    /// Time-averaged predicted C/N0 (dB-Hz) over `[t0, t1]` (`t1 > t0`).
    /// Returns `None` if any point in `[t0, t1]` is missing or has zero power.
    pub fn mean_predicted_cn0(&self, t0: f64, t1: f64, noise_dbw_hz: f64) -> Option<f64> {
        if t1 <= t0 || self.link_track.is_empty() {
            return None;
        }
        let c0 = self.predicted_cn0_at(t0, noise_dbw_hz)?;
        let c1 = self.predicted_cn0_at(t1, noise_dbw_hz)?;
        let mut prev_t = t0;
        let mut prev_c = c0;
        let mut area = 0.0f64;

        let start_idx = self.link_track.partition_point(|s| s.t_s <= t0);
        let end_idx = self.link_track.partition_point(|s| s.t_s < t1);
        let mut prev_blocked = if start_idx > 0 {
            self.link_track[start_idx - 1].rx_blocked
        } else {
            self.link_track[0].rx_blocked
        };
        for s in &self.link_track[start_idx..end_idx] {
            let c = s.cn0(noise_dbw_hz)?;
            if s.rx_blocked != prev_blocked {
                area += prev_c * (s.t_s - prev_t);
            } else {
                area += 0.5 * (prev_c + c) * (s.t_s - prev_t);
            }
            prev_t = s.t_s;
            prev_c = c;
            prev_blocked = s.rx_blocked;
        }
        let end_blocked = if end_idx < self.link_track.len() {
            self.link_track[end_idx].rx_blocked
        } else {
            prev_blocked
        };
        if end_blocked != prev_blocked {
            area += prev_c * (t1 - prev_t);
        } else {
            area += 0.5 * (prev_c + c1) * (t1 - prev_t);
        }
        Some(area / (t1 - t0))
    }
}

/// One direct-ray atmospheric delay sample from `truth["atmosphere"]["paths"]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AtmoKnot {
    /// Truth time in seconds (`time_ps * 1e-12`).
    pub t_s: f64,
    /// Tropospheric propagation delay in seconds.
    pub trop_delay_s: f64,
    /// Ionospheric L1 group delay in seconds.
    pub iono_delay_s: f64,
}

/// Parsed truth data for one target stream (and optional `other_stream`).
#[derive(Clone, Debug, PartialEq)]
pub struct TruthData {
    /// Primary stream's antenna phase-centre trajectory and oscillator error.
    pub receiver: ReceiverTrack,
    /// Optional `other_stream`'s antenna phase-centre trajectory.
    pub other_receiver: Option<ReceiverTrack>,
    /// Per-PRN visibility and link tracks.
    pub satellites: BTreeMap<u8, SatTruth>,
    /// Whether `truth["atmosphere"]["paths"]` was present.
    pub has_atmosphere: bool,
    /// Per-PRN direct-ray atmospheric delay tracks sorted by `t_s`.
    pub atmosphere: BTreeMap<u8, Vec<AtmoKnot>>,
}

impl TruthData {
    /// Evaluate `(troposphere_delay_m, ionosphere_group_delay_m)` for `prn` at truth time `t_s`
    /// by linear interpolation (`(0.0, 0.0)` when no atmosphere is present).
    pub fn atmo_delays_m(&self, prn: u8, t_s: f64) -> (f64, f64) {
        let (ts, is) = self.atmo_delays_s(prn, t_s);
        (ts * SPEED_OF_LIGHT_MPS, is * SPEED_OF_LIGHT_MPS)
    }

    /// Evaluate `(troposphere_delay_s, ionosphere_group_delay_s)` for `prn` at truth time `t_s`.
    pub fn atmo_delays_s(&self, prn: u8, t_s: f64) -> (f64, f64) {
        if !self.has_atmosphere {
            return (0.0, 0.0);
        }
        let Some(knots) = self.atmosphere.get(&prn) else {
            return (0.0, 0.0);
        };
        let n = knots.len();
        if n == 0 {
            return (0.0, 0.0);
        }
        if n == 1 || t_s <= knots[0].t_s {
            return (knots[0].trop_delay_s, knots[0].iono_delay_s);
        }
        if t_s >= knots[n - 1].t_s {
            return (knots[n - 1].trop_delay_s, knots[n - 1].iono_delay_s);
        }
        let hi = knots.partition_point(|k| k.t_s <= t_s).clamp(1, n - 1);
        let a = &knots[hi - 1];
        let b = &knots[hi];
        let dt = b.t_s - a.t_s;
        let u = if dt > 0.0 {
            ((t_s - a.t_s) / dt).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (
            a.trop_delay_s + u * (b.trop_delay_s - a.trop_delay_s),
            a.iono_delay_s + u * (b.iono_delay_s - a.iono_delay_s),
        )
    }
}

fn parse_emitter_prn(emitter: &str) -> Option<u8> {
    let lower = emitter.trim().to_ascii_lowercase();
    let digits = lower
        .strip_prefix("gps-g")
        .or_else(|| lower.strip_prefix("gps-"))
        .or_else(|| lower.strip_prefix('g'))?;
    let prn: u8 = digits.parse().ok()?;
    (1..=32).contains(&prn).then_some(prn)
}

fn col_idx(cols: &[&str], name: &str) -> Result<usize, String> {
    cols.iter()
        .position(|&c| c == name)
        .ok_or_else(|| format!("missing required column '{name}' in truth.json"))
}

fn val_f64(v: &Value, ctx: &str) -> Result<f64, String> {
    let x = v
        .as_f64()
        .ok_or_else(|| format!("expected number for {ctx}, got {v}"))?;
    if !x.is_finite() {
        return Err(format!("non-finite number for {ctx}"));
    }
    Ok(x)
}

fn parse_receiver_track(stream_obj: &Value, col_names: &[&str]) -> Result<ReceiverTrack, String> {
    let i_t = col_idx(col_names, "time_ps")?;
    let i_x = col_idx(col_names, "x_m")?;
    let i_y = col_idx(col_names, "y_m")?;
    let i_z = col_idx(col_names, "z_m")?;
    let i_vx = col_idx(col_names, "vx_m_s")?;
    let i_vy = col_idx(col_names, "vy_m_s")?;
    let i_vz = col_idx(col_names, "vz_m_s")?;
    let i_osc = col_idx(col_names, "oscillator_error_s")?;
    let min_len = [i_t, i_x, i_y, i_z, i_vx, i_vy, i_vz, i_osc]
        .into_iter()
        .max()
        .unwrap_or(0)
        + 1;

    let rows = stream_obj
        .get("receiver_track")
        .and_then(Value::as_array)
        .ok_or_else(|| "missing receiver_track array in truth stream".to_string())?;
    if rows.is_empty() {
        return Err("empty receiver_track in truth stream".to_string());
    }
    let mut knots = Vec::with_capacity(rows.len());
    for (r_idx, row_val) in rows.iter().enumerate() {
        let row = row_val
            .as_array()
            .ok_or_else(|| format!("receiver_track[{r_idx}] is not an array"))?;
        if row.len() < min_len {
            return Err(format!("receiver_track[{r_idx}] has too few columns"));
        }
        let t_ps = val_f64(&row[i_t], "time_ps")?;
        knots.push(ReceiverKnot {
            t_s: t_ps * 1.0e-12,
            pos_m: [
                val_f64(&row[i_x], "x_m")?,
                val_f64(&row[i_y], "y_m")?,
                val_f64(&row[i_z], "z_m")?,
            ],
            vel_m_s: [
                val_f64(&row[i_vx], "vx_m_s")?,
                val_f64(&row[i_vy], "vy_m_s")?,
                val_f64(&row[i_vz], "vz_m_s")?,
            ],
            osc_err_s: val_f64(&row[i_osc], "oscillator_error_s")?,
        });
    }
    knots.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
    Ok(ReceiverTrack { knots })
}

/// Parse `truth.json` for `stream` (and optional `other_stream`).
pub fn parse_truth_json(
    root: &Value,
    stream: &str,
    other_stream: Option<&str>,
) -> Result<TruthData, String> {
    let gnss = root
        .get("gnss")
        .ok_or_else(|| "missing 'gnss' object in truth.json".to_string())?;
    let rx_cols_val = gnss
        .get("receiver_track_columns")
        .and_then(Value::as_array)
        .ok_or_else(|| "missing gnss.receiver_track_columns in truth.json".to_string())?;
    let rx_cols: Vec<&str> = rx_cols_val
        .iter()
        .map(|v| {
            v.as_str()
                .ok_or_else(|| "non-string column name".to_string())
        })
        .collect::<Result<_, _>>()?;

    let link_cols: Option<Vec<&str>> = match gnss.get("link_track_columns") {
        Some(Value::Array(arr)) => Some(
            arr.iter()
                .map(|v| {
                    v.as_str()
                        .ok_or_else(|| "non-string link column".to_string())
                })
                .collect::<Result<_, _>>()?,
        ),
        Some(Value::Null) | None => None,
        _ => return Err("gnss.link_track_columns must be an array".to_string()),
    };

    let streams = gnss
        .get("streams")
        .and_then(Value::as_array)
        .ok_or_else(|| "missing gnss.streams array in truth.json".to_string())?;

    let primary_obj = streams
        .iter()
        .find(|s| s.get("stream").and_then(Value::as_str) == Some(stream))
        .ok_or_else(|| format!("stream '{stream}' not found in truth.json"))?;
    let receiver = parse_receiver_track(primary_obj, &rx_cols)?;

    let other_receiver = if let Some(other_name) = other_stream {
        let other_obj = streams
            .iter()
            .find(|s| s.get("stream").and_then(Value::as_str) == Some(other_name))
            .ok_or_else(|| format!("other_stream '{other_name}' not found in truth.json"))?;
        Some(parse_receiver_track(other_obj, &rx_cols)?)
    } else {
        None
    };

    let mut satellites = BTreeMap::new();
    if let Some(sat_arr) = primary_obj.get("satellites").and_then(Value::as_array) {
        for sat_obj in sat_arr {
            let Some(emitter) = sat_obj.get("emitter").and_then(Value::as_str) else {
                continue;
            };
            let Some(prn) = parse_emitter_prn(emitter) else {
                continue;
            };
            let mut visible_s = Vec::new();
            if let Some(vis_arr) = sat_obj.get("visible_s").and_then(Value::as_array) {
                for iv in vis_arr {
                    let pair = iv
                        .as_array()
                        .ok_or_else(|| "visible_s entry must be [from, to]".to_string())?;
                    if pair.len() != 2 {
                        return Err("visible_s entry must have length 2".to_string());
                    }
                    visible_s.push([val_f64(&pair[0], "vis_from")?, val_f64(&pair[1], "vis_to")?]);
                }
            }
            let mut link_track = Vec::new();
            if let Some(lt_arr) = sat_obj.get("link_track").and_then(Value::as_array)
                && !lt_arr.is_empty()
            {
                let cols = link_cols.as_deref().ok_or_else(|| {
                    "non-empty link_track requires gnss.link_track_columns".to_string()
                })?;
                let i_t = col_idx(cols, "time_ps")?;
                let i_p = col_idx(cols, "received_power_dbw")?;
                let i_b = col_idx(cols, "rx_blocked")?;
                let i_e = col_idx(cols, "elevation_deg")?;
                let min_len = [i_t, i_p, i_b, i_e].into_iter().max().unwrap_or(0) + 1;
                for row_v in lt_arr {
                    let row = row_v
                        .as_array()
                        .ok_or_else(|| "link_track row must be an array".to_string())?;
                    if row.len() < min_len {
                        return Err("link_track row has too few columns".to_string());
                    }
                    let t_s = val_f64(&row[i_t], "link time_ps")? * 1.0e-12;
                    let received_power_dbw = if row[i_p].is_null() {
                        None
                    } else {
                        Some(val_f64(&row[i_p], "received_power_dbw")?)
                    };
                    let rx_blocked = match &row[i_b] {
                        Value::Bool(b) => *b,
                        Value::Number(n) => n.as_f64().unwrap_or(0.0) != 0.0,
                        Value::Null => false,
                        other => {
                            return Err(format!("invalid rx_blocked value: {other}"));
                        }
                    };
                    link_track.push(LinkSample {
                        t_s,
                        received_power_dbw,
                        rx_blocked,
                        elevation_deg: val_f64(&row[i_e], "elevation_deg")?,
                        interference_w_hz: 0.0,
                    });
                }
                link_track.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
            }
            satellites.insert(
                prn,
                SatTruth {
                    visible_s,
                    link_track,
                },
            );
        }
    }

    add_interference(&mut satellites);

    let mut has_atmosphere = false;
    let mut atmosphere: BTreeMap<u8, Vec<AtmoKnot>> = BTreeMap::new();
    if let Some(atmo_obj) = root.get("atmosphere")
        && !atmo_obj.is_null()
        && let Some(paths) = atmo_obj.get("paths").and_then(Value::as_array)
    {
        has_atmosphere = true;
        for p_obj in paths {
            if p_obj.get("stream").and_then(Value::as_str) != Some(stream) {
                continue;
            }
            if let Some(ray) = p_obj.get("ray").and_then(Value::as_str)
                && ray != "direct"
            {
                continue;
            }
            let Some(emitter) = p_obj.get("emitter").and_then(Value::as_str) else {
                continue;
            };
            let Some(prn) = parse_emitter_prn(emitter) else {
                continue;
            };
            let t_ps = val_f64(
                p_obj
                    .get("time_ps")
                    .ok_or_else(|| "missing time_ps in atmosphere path".to_string())?,
                "atmosphere time_ps",
            )?;
            let trop_s = val_f64(
                p_obj
                    .get("troposphere_delay_s")
                    .ok_or_else(|| "missing troposphere_delay_s in atmosphere path".to_string())?,
                "troposphere_delay_s",
            )?;
            let iono_s = val_f64(
                p_obj.get("ionosphere_group_delay_s").ok_or_else(|| {
                    "missing ionosphere_group_delay_s in atmosphere path".to_string()
                })?,
                "ionosphere_group_delay_s",
            )?;
            atmosphere.entry(prn).or_default().push(AtmoKnot {
                t_s: t_ps * 1.0e-12,
                trop_delay_s: trop_s,
                iono_delay_s: iono_s,
            });
        }
        for vec in atmosphere.values_mut() {
            vec.sort_by(|a, b| a.t_s.total_cmp(&b.t_s));
        }
    }

    Ok(TruthData {
        receiver,
        other_receiver,
        satellites,
        has_atmosphere,
        atmosphere,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    /// `n` satellites at -157 dBW, 100 s long; the first one is hidden from 0 s to `rise_s`.
    fn truth(n: usize, rise_s: i64) -> TruthData {
        let track = |from: i64| -> Vec<Value> {
            (from..=200)
                .map(|t| json!([t * 1_000_000_000_000i64, -157.0, 0.0, 45.0, false]))
                .collect()
        };
        let sats: Vec<Value> = (0..n)
            .map(|k| {
                json!({"emitter": format!("gps-g{:02}", k + 1), "visible_s": [[0.0, 200.0]],
                    "link_track": track(if k == 0 { rise_s } else { 0 })})
            })
            .collect();
        let v = json!({"gnss": {
            "receiver_track_columns": ["time_ps", "x_m", "y_m", "z_m", "vx_m_s", "vy_m_s",
                "vz_m_s", "oscillator_error_s"],
            "link_track_columns": ["time_ps", "received_power_dbw", "rx_gain_dbi",
                "elevation_deg", "rx_blocked"],
            "streams": [{"stream": "rx", "receiver_track": [[0, 6.4e6, 0, 0, 0, 0, 0, 0]],
                "satellites": sats}],
        }});
        parse_truth_json(&v, "rx", None).unwrap()
    }

    #[test]
    fn other_satellites_add_to_the_noise() {
        let alone = truth(1, 0);
        let cn0 = |t: &TruthData, prn: u8| t.satellites[&prn].predicted_cn0_at(50.0, -202.0);
        assert!((cn0(&alone, 1).unwrap() - 45.0).abs() < 1e-9);
        // Twelve others at 45 dB-Hz: 12 · 10^4.5 / 1.5345e6 = 0.247 of the thermal noise.
        let many = truth(13, 0);
        for prn in 1..=13 {
            assert!((cn0(&many, prn).unwrap() - (45.0 - 0.96)).abs() < 0.01);
        }
    }

    #[test]
    fn coverage_counts_the_time_a_satellite_had_to_be_tracked() {
        let t = truth(1, 40);
        let of = |arcs: &[[f64; 2]], n0: f64| t.satellites[&1].coverage(arcs, n0);
        // It rises at 40 s, so it must be tracked from 100 s to 200 s.
        assert_eq!(of(&[], -202.0), Some(0.0));
        assert_eq!(of(&[[60.0, 200.0]], -202.0), Some(1.0));
        assert_eq!(of(&[[60.0, 120.0], [150.0, 200.0]], -202.0), Some(0.7));
        // Too weak to be required.
        assert_eq!(of(&[], -190.0), None);
    }
}
