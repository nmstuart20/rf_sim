//! Hardware-in-the-loop shared data (contracts §27): the built-in radio capability
//! table, the transmit calibration and path-loss file formats, and the run manifest's
//! record of the hardware a run drove.
//!
//! Everything here is pure data and pure functions. The scenario linter, the resolver
//! and the UHD sink all read the same table and interpolate calibration the same way.
//! Calibration values are control-plane f64 (decibels and hertz); nothing here touches
//! the render path.

use serde::{Deserialize, Serialize};

/// A supported radio model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RadioModel {
    /// Ettus USRP B205mini(-i): 1 × 1, AD9364, USB 3.0.
    B205mini,
    /// Ettus USRP X410: 4 × 4, ZU28DR RFSoC, two QSFP28.
    X410,
}

impl RadioModel {
    /// Every supported model, in table order.
    pub const ALL: [Self; 2] = [Self::B205mini, Self::X410];

    /// The scenario spelling (`b205mini`, `x410`).
    pub fn name(self) -> &'static str {
        match self {
            Self::B205mini => "b205mini",
            Self::X410 => "x410",
        }
    }

    /// Parses the scenario spelling.
    pub fn parse(text: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|m| m.name() == text)
    }

    /// The built-in capabilities.
    pub fn caps(self) -> &'static RadioCaps {
        match self {
            Self::B205mini => &B205MINI,
            Self::X410 => &X410,
        }
    }

    /// Whether a motherboard name UHD reports (`get_mboard_name`) is this model.
    pub fn matches_mboard(self, mboard: &str) -> bool {
        let m = mboard.to_ascii_lowercase();
        match self {
            Self::B205mini => m.contains("b205"),
            Self::X410 => m.contains("x410"),
        }
    }
}

/// The master clock rates a model accepts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MasterClock {
    /// Any rate in `[min, max]` Hz.
    Range {
        /// Lowest rate, Hz.
        min_hz: f64,
        /// Highest rate, Hz.
        max_hz: f64,
    },
    /// Exactly one of these rates, Hz.
    Discrete(&'static [f64]),
}

impl MasterClock {
    /// Whether `hz` is allowed.
    pub fn allows(&self, hz: f64) -> bool {
        match *self {
            Self::Range { min_hz, max_hz } => hz >= min_hz && hz <= max_hz,
            Self::Discrete(list) => list.contains(&hz),
        }
    }

    /// Human-readable list or range, for diagnostics.
    pub fn describe(&self) -> String {
        match *self {
            Self::Range { min_hz, max_hz } => {
                format!("{} to {} MHz", min_hz / 1e6, max_hz / 1e6)
            }
            Self::Discrete(list) => list
                .iter()
                .map(|r| format!("{} MHz", r / 1e6))
                .collect::<Vec<_>>()
                .join(", "),
        }
    }
}

/// The host interface of a radio and its streaming limit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HostLink {
    /// Link type, for diagnostics (`USB 3.0`, `QSFP28 100 GbE`).
    pub kind: &'static str,
    /// Physical links the radio has.
    pub max_links: u32,
    /// Most complex sc16 samples per second (all channels) one link sustains.
    pub samples_per_second: f64,
    /// Sample payload bytes per packet on the wire.
    pub packet_payload_bytes: u32,
    /// Framing bytes per packet (CHDR header and timestamp, plus UDP/IP/Ethernet on
    /// network links), charged to host resources.
    pub packet_overhead_bytes: u32,
}

/// One radio model's limits (plan, "Hardware in the loop", Device limits).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RadioCaps {
    /// The model.
    pub model: RadioModel,
    /// Transmit channels.
    pub tx_channels: u32,
    /// Lowest tunable RF centre, Hz.
    pub tune_min_hz: f64,
    /// Highest tunable RF centre, Hz.
    pub tune_max_hz: f64,
    /// Widest analog bandwidth per channel, Hz.
    pub max_bandwidth_hz: f64,
    /// Highest sample rate per channel, S/s.
    pub max_sample_rate: f64,
    /// Master clock rates; the sample rate is the master clock divided by an integer.
    pub master_clock: MasterClock,
    /// Default master clock when the scenario names none (`None`: UHD chooses one
    /// for the rate, which the sink then verifies).
    pub default_master_clock_hz: Option<f64>,
    /// Host interface.
    pub link: HostLink,
    /// TX antenna port names (first is the default).
    pub tx_antennas: &'static [&'static str],
    /// Whether the radio can carry a GPS-disciplined oscillator (`gpsdo` sources).
    pub gpsdo: bool,
    /// Source of the figures.
    pub source: &'static str,
}

/// USRP B205mini. Channels, tuning range, bandwidth, rate and host link from the
/// vendor product page cited in the plan
/// (<https://digilent.com/shop/ettus-usrp-b205mini-i-1x1-70mhz-6ghz-sdr-cognitive-radio/>):
/// 1 × 1, 70 MHz–6 GHz, 56 MHz instantaneous bandwidth, 61.44 MS/s, USB 3.0. The master
/// clock range 5–61.44 MHz is the UHD B200-series manual's. USB carries the device's
/// full single-channel rate, so the link limit is 61.44 MS/s; packets carry 2040
/// samples (8160 B) with a 16-byte CHDR header and timestamp.
pub const B205MINI: RadioCaps = RadioCaps {
    model: RadioModel::B205mini,
    tx_channels: 1,
    tune_min_hz: 70e6,
    tune_max_hz: 6e9,
    max_bandwidth_hz: 56e6,
    max_sample_rate: 61.44e6,
    master_clock: MasterClock::Range {
        min_hz: 5e6,
        max_hz: 61.44e6,
    },
    default_master_clock_hz: None,
    link: HostLink {
        kind: "USB 3.0",
        max_links: 1,
        samples_per_second: 61.44e6,
        packet_payload_bytes: 8160,
        packet_overhead_bytes: 16,
    },
    tx_antennas: &["TX/RX"],
    gpsdo: false,
    source: "plan Device limits: digilent.com B205mini-i product page; UHD B200 manual (master clock)",
};

/// USRP X410. Channels, tuning range, bandwidth and rates from the NI specifications
/// cited in the plan (<https://ni.com/docs/en-US/bundle/ettus-usrp-x410-specs/page/specs.html>):
/// 4 × 4, 1 MHz–7.2 GHz, 400 MHz per channel, 491.52 or 500 MS/s (master clock 245.76 or
/// 250 MHz with the 200 MHz images, 491.52 or 500 MHz with the 400 MHz images). Host
/// link: two QSFP28; the plan's cited source
/// (<https://www.sdrstore.eu/usrp-n310-vs-x410-4x4-mimo-bandwidth-fpga-networking/>)
/// says four channels at 400 MHz need dual 100 GbE, so one 100 GbE link is taken to
/// carry at most two full-rate channels (2 × 500 MS/s, derived). Packets carry 1992
/// samples (7968 B, jumbo frames) with 16 B CHDR + 8 B UDP + 20 B IPv4 + 38 B Ethernet.
pub const X410: RadioCaps = RadioCaps {
    model: RadioModel::X410,
    tx_channels: 4,
    tune_min_hz: 1e6,
    tune_max_hz: 7.2e9,
    max_bandwidth_hz: 400e6,
    max_sample_rate: 500e6,
    master_clock: MasterClock::Discrete(&[245.76e6, 250e6, 491.52e6, 500e6]),
    default_master_clock_hz: Some(245.76e6),
    link: HostLink {
        kind: "QSFP28 100 GbE",
        max_links: 2,
        samples_per_second: 1e9,
        packet_payload_bytes: 7968,
        packet_overhead_bytes: 82,
    },
    tx_antennas: &["TX/RX0"],
    gpsdo: true,
    source: "plan Device limits: NI X410 specifications; sdrstore.eu (dual 100 GbE, derived per-link limit)",
};

/// Wire bytes per second on a host link for `samples_per_second` sc16 samples
/// (payload plus per-packet framing; partial packets count whole).
pub fn link_bytes_per_second(link: &HostLink, samples_per_second: f64) -> f64 {
    let payload = samples_per_second * 4.0;
    let packets = (payload / f64::from(link.packet_payload_bytes)).ceil();
    payload + packets * f64::from(link.packet_overhead_bytes)
}

// ------------------------------------------------------------------ calibration

/// Format tag of a transmit calibration file.
pub const CALIBRATION_FORMAT: &str = "iqsim-tx-calibration/1";
/// Format tag of a path-loss file.
pub const PATH_LOSS_FORMAT: &str = "iqsim-path-loss/1";

/// A transmit calibration table for one radio (`iqsim-tx-calibration/1`): per channel,
/// the power at the device's RF port of a CW tone at digital full scale (sc16 code
/// 32768), on a rectangular grid of centre frequency × TX gain setting.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TxCalibration {
    /// [`CALIBRATION_FORMAT`].
    pub format: String,
    /// Radio model.
    pub model: RadioModel,
    /// Motherboard serial the values belong to.
    pub serial: String,
    /// Free text: analyzer or power meter, cables, date.
    #[serde(default)]
    pub instrument: String,
    /// The test tone's level below full scale, dB (`full_scale_dbm` = measured +
    /// backoff).
    pub backoff_db: f64,
    /// The test tone's offset from the centre, Hz.
    pub tone_offset_hz: f64,
    /// Calibrated channels.
    pub channels: Vec<ChannelCalibration>,
}

/// One channel's grid.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChannelCalibration {
    /// Device TX channel.
    pub channel: u32,
    /// TX antenna port measured.
    pub antenna: String,
    /// Centre frequencies, Hz, strictly increasing.
    pub frequencies_hz: Vec<f64>,
    /// TX gain settings, dB, strictly increasing (at least two).
    pub gains_db: Vec<f64>,
    /// `full_scale_dbm[i][j]`: dBm at the port at `frequencies_hz[i]`, `gains_db[j]`;
    /// strictly increasing in `j`.
    pub full_scale_dbm: Vec<Vec<f64>>,
}

fn increasing(v: &[f64]) -> bool {
    v.iter().all(|x| x.is_finite()) && v.windows(2).all(|w| w[0] < w[1])
}

/// Linear interpolation weights for `x` on strictly increasing `xs`, without
/// extrapolation: `(i, t)` with value `(1 − t)·y[i] + t·y[i+1]` (`t = 0` and `i` the last
/// index on an exact last match).
fn bracket(xs: &[f64], x: f64) -> Option<(usize, f64)> {
    let last = xs.len().checked_sub(1)?;
    if !x.is_finite() || x < xs[0] || x > xs[last] {
        return None;
    }
    if last == 0 || x == xs[last] {
        return Some((last, 0.0));
    }
    let i = xs.windows(2).position(|w| x >= w[0] && x < w[1])?;
    Some((i, (x - xs[i]) / (xs[i + 1] - xs[i])))
}

fn lerp(y: &[f64], (i, t): (usize, f64)) -> f64 {
    if t == 0.0 {
        y[i]
    } else {
        y[i] * (1.0 - t) + y[i + 1] * t
    }
}

impl ChannelCalibration {
    /// Checks the grid's shape and monotonicity.
    pub fn validate(&self) -> Result<(), String> {
        let ch = self.channel;
        if self.frequencies_hz.is_empty() || !increasing(&self.frequencies_hz) {
            return Err(format!(
                "channel {ch}: frequencies_hz must be finite, non-empty and strictly increasing"
            ));
        }
        if self.gains_db.len() < 2 || !increasing(&self.gains_db) {
            return Err(format!(
                "channel {ch}: gains_db must hold at least two finite, strictly increasing values"
            ));
        }
        if self.full_scale_dbm.len() != self.frequencies_hz.len() {
            return Err(format!(
                "channel {ch}: full_scale_dbm needs one row per frequency ({} rows, {} frequencies)",
                self.full_scale_dbm.len(),
                self.frequencies_hz.len()
            ));
        }
        for (row, f) in self.full_scale_dbm.iter().zip(&self.frequencies_hz) {
            if row.len() != self.gains_db.len() || !increasing(row) {
                return Err(format!(
                    "channel {ch}: the full_scale_dbm row at {f} Hz needs one finite value per gain, strictly increasing with gain"
                ));
            }
        }
        Ok(())
    }

    /// The full-scale level at the port (dBm) across `gains_db` at `frequency_hz`,
    /// interpolated linearly in Hz. `None` outside the calibrated frequencies.
    pub fn row_at(&self, frequency_hz: f64) -> Option<Vec<f64>> {
        let w = bracket(&self.frequencies_hz, frequency_hz)?;
        Some(
            (0..self.gains_db.len())
                .map(|j| {
                    let col: Vec<f64> = self.full_scale_dbm.iter().map(|r| r[j]).collect();
                    lerp(&col, w)
                })
                .collect(),
        )
    }

    /// The full-scale level at the port (dBm) at `frequency_hz` and `gain_db`.
    pub fn full_scale_at(&self, frequency_hz: f64, gain_db: f64) -> Result<f64, String> {
        let row = self
            .row_at(frequency_hz)
            .ok_or_else(|| self.uncovered(frequency_hz))?;
        let w = bracket(&self.gains_db, gain_db).ok_or_else(|| {
            format!(
                "gain {gain_db} dB is outside the calibrated {} to {} dB",
                self.gains_db[0],
                self.gains_db[self.gains_db.len() - 1]
            )
        })?;
        Ok(lerp(&row, w))
    }

    /// The gain setting that puts digital full scale at `target_dbm` at the port, at
    /// `frequency_hz`.
    pub fn gain_for(&self, frequency_hz: f64, target_dbm: f64) -> Result<f64, String> {
        let row = self
            .row_at(frequency_hz)
            .ok_or_else(|| self.uncovered(frequency_hz))?;
        let (lo, hi) = (row[0], row[row.len() - 1]);
        let Some((i, t)) = bracket(&row, target_dbm) else {
            return Err(format!(
                "full scale {target_dbm:.2} dBm at the device port is outside the calibrated {lo:.2} to {hi:.2} dBm at {} MHz",
                frequency_hz / 1e6
            ));
        };
        Ok(lerp(&self.gains_db, (i, t)))
    }

    fn uncovered(&self, frequency_hz: f64) -> String {
        format!(
            "{} MHz is outside the calibrated {} to {} MHz of channel {} (no extrapolation)",
            frequency_hz / 1e6,
            self.frequencies_hz[0] / 1e6,
            self.frequencies_hz[self.frequencies_hz.len() - 1] / 1e6,
            self.channel
        )
    }
}

impl TxCalibration {
    /// Parses and validates a calibration file.
    pub fn from_json(text: &str) -> Result<Self, String> {
        let c: Self = serde_json::from_str(text).map_err(|e| e.to_string())?;
        c.validate()?;
        Ok(c)
    }

    /// Checks the format tag, the backoff and every channel grid.
    pub fn validate(&self) -> Result<(), String> {
        if self.format != CALIBRATION_FORMAT {
            return Err(format!(
                "format is \"{}\"; this build reads \"{CALIBRATION_FORMAT}\"",
                self.format
            ));
        }
        if self.serial.is_empty() {
            return Err("serial must not be empty".to_owned());
        }
        if !self.backoff_db.is_finite() || !self.tone_offset_hz.is_finite() {
            return Err("backoff_db and tone_offset_hz must be finite".to_owned());
        }
        let mut seen = Vec::new();
        for c in &self.channels {
            if seen.contains(&c.channel) {
                return Err(format!("channel {} appears twice", c.channel));
            }
            seen.push(c.channel);
            c.validate()?;
        }
        Ok(())
    }

    /// The grid of `channel`.
    pub fn channel(&self, channel: u32) -> Option<&ChannelCalibration> {
        self.channels.iter().find(|c| c.channel == channel)
    }

    /// Pretty JSON with a trailing newline.
    pub fn to_json(&self) -> String {
        let mut s = serde_json::to_string_pretty(self).expect("calibration serializes");
        s.push('\n');
        s
    }
}

/// A frequency-dependent loss (`iqsim-path-loss/1`): cables, switch-matrix paths,
/// attenuators, or a converter's conversion gain (negative loss).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PathLossTable {
    /// [`PATH_LOSS_FORMAT`].
    pub format: String,
    /// Free text: what was measured and how.
    #[serde(default)]
    pub description: String,
    /// Frequencies, Hz, strictly increasing.
    pub frequencies_hz: Vec<f64>,
    /// Loss at each frequency, dB (negative = gain).
    pub loss_db: Vec<f64>,
}

impl PathLossTable {
    /// Parses and validates a path-loss file.
    pub fn from_json(text: &str) -> Result<Self, String> {
        let t: Self = serde_json::from_str(text).map_err(|e| e.to_string())?;
        if t.format != PATH_LOSS_FORMAT {
            return Err(format!(
                "format is \"{}\"; this build reads \"{PATH_LOSS_FORMAT}\"",
                t.format
            ));
        }
        if t.frequencies_hz.is_empty() || !increasing(&t.frequencies_hz) {
            return Err("frequencies_hz must be finite, non-empty and strictly increasing".into());
        }
        if t.loss_db.len() != t.frequencies_hz.len() || t.loss_db.iter().any(|x| !x.is_finite()) {
            return Err("loss_db needs one finite value per frequency".into());
        }
        Ok(t)
    }

    /// The loss at `frequency_hz`, interpolated linearly in Hz without extrapolation.
    pub fn loss_at(&self, frequency_hz: f64) -> Result<f64, String> {
        let w = bracket(&self.frequencies_hz, frequency_hz).ok_or_else(|| {
            format!(
                "{} MHz is outside the table's {} to {} MHz (no extrapolation)",
                frequency_hz / 1e6,
                self.frequencies_hz[0] / 1e6,
                self.frequencies_hz[self.frequencies_hz.len() - 1] / 1e6
            )
        })?;
        Ok(lerp(&self.loss_db, w))
    }
}

// ------------------------------------------------------------- manifest record

/// What the hardware did in a HIL run (manifest `hil`, outside every deterministic
/// hash: replay re-renders without hardware and cannot regenerate it).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HilRecord {
    /// `uhd_get_version_string` of the loaded libuhd.
    pub uhd_version: String,
    /// Host UTC when the first sample was due on the radios, ns since the Unix epoch
    /// (wall clock: a label, not a measurement).
    pub start_unix_ns: u64,
    /// One record per device, in scenario order.
    pub devices: Vec<HilDeviceRecord>,
}

/// One radio as configured and negotiated.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HilDeviceRecord {
    /// Scenario device name.
    pub name: String,
    /// Model.
    pub model: RadioModel,
    /// Motherboard name UHD reported.
    pub mboard: String,
    /// Motherboard serial UHD reported.
    pub serial: String,
    /// Clock (10 MHz) source in use.
    pub clock_source: String,
    /// Time (PPS) source in use.
    pub time_source: String,
    /// `ref_locked` sensor, when an external or GPSDO reference was used.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ref_locked: Option<bool>,
    /// Actual master clock rate, Hz.
    pub master_clock_hz: f64,
    /// Device time of the first sample: whole seconds.
    pub start_full_secs: i64,
    /// Device time of the first sample: fractional seconds.
    pub start_frac_secs: f64,
    /// Mapped channels.
    pub channels: Vec<HilChannelRecord>,
}

/// One device channel.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HilChannelRecord {
    /// The antenna-port stream it transmitted.
    pub stream: String,
    /// Device TX channel.
    pub channel: u32,
    /// TX antenna port.
    pub antenna: String,
    /// Actual sample rate, S/s.
    pub rate_hz: f64,
    /// Actual RF (LO) frequency, Hz.
    pub rf_freq_hz: f64,
    /// Actual DSP (CORDIC) offset, Hz.
    pub dsp_freq_hz: f64,
    /// Actual analog bandwidth, Hz.
    pub bandwidth_hz: f64,
    /// Actual TX gain, dB.
    pub gain_db: f64,
    /// Calibrated full scale at the device port at that gain, dBm.
    pub device_full_scale_dbm: f64,
    /// Total loss from the device port to the DUT, dB.
    pub path_loss_db: f64,
    /// Full scale delivered at the DUT, dBm.
    pub achieved_full_scale_dbm: f64,
    /// The antenna port's configured full scale, dBm.
    pub target_full_scale_dbm: f64,
    /// Samples sent.
    pub samples: u64,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cal() -> ChannelCalibration {
        ChannelCalibration {
            channel: 0,
            antenna: "TX/RX".into(),
            frequencies_hz: vec![1000e6, 1100e6],
            gains_db: vec![0.0, 40.0, 80.0],
            full_scale_dbm: vec![vec![-60.0, -20.0, 10.0], vec![-62.0, -22.0, 8.0]],
        }
    }

    #[test]
    fn calibration_interpolates_in_frequency_and_solves_gain() {
        let c = cal();
        c.validate().unwrap();
        assert_eq!(c.full_scale_at(1050e6, 40.0).unwrap(), -21.0);
        assert_eq!(c.full_scale_at(1000e6, 20.0).unwrap(), -40.0);
        assert_eq!(c.full_scale_at(1100e6, 80.0).unwrap(), 8.0);
        let g = c.gain_for(1050e6, -41.0).unwrap();
        assert!((g - 20.0).abs() < 1e-12, "{g}");
        let back = c.full_scale_at(1050e6, g).unwrap();
        assert!((back + 41.0).abs() < 1e-12);
        // Between the 40 and 80 dB columns.
        let g = c.gain_for(1000e6, -5.0).unwrap();
        assert!((g - 60.0).abs() < 1e-12, "{g}");
    }

    #[test]
    fn calibration_never_extrapolates() {
        let c = cal();
        assert!(
            c.full_scale_at(999e6, 40.0)
                .unwrap_err()
                .contains("no extrapolation")
        );
        assert!(c.full_scale_at(1101e6, 40.0).is_err());
        assert!(c.full_scale_at(1050e6, 81.0).is_err());
        assert!(
            c.gain_for(1050e6, 9.5)
                .unwrap_err()
                .contains("outside the calibrated")
        );
        assert!(c.gain_for(1050e6, -70.0).is_err());
    }

    #[test]
    fn single_frequency_tables_match_only_that_frequency() {
        let mut c = cal();
        c.frequencies_hz.truncate(1);
        c.full_scale_dbm.truncate(1);
        c.validate().unwrap();
        assert_eq!(c.full_scale_at(1000e6, 0.0).unwrap(), -60.0);
        assert!(c.full_scale_at(1000.1e6, 0.0).is_err());
    }

    #[test]
    fn calibration_validation_rejects_bad_grids() {
        let mut c = cal();
        c.full_scale_dbm[1][1] = -70.0;
        assert!(c.validate().unwrap_err().contains("strictly increasing"));
        let mut c = cal();
        c.gains_db = vec![0.0];
        c.full_scale_dbm = vec![vec![1.0], vec![2.0]];
        assert!(c.validate().is_err());
        let mut c = cal();
        c.frequencies_hz = vec![1100e6, 1000e6];
        assert!(c.validate().is_err());
        let mut c = cal();
        c.full_scale_dbm.pop();
        assert!(c.validate().is_err());
    }

    #[test]
    fn calibration_file_round_trips_and_checks_the_format() {
        let file = TxCalibration {
            format: CALIBRATION_FORMAT.into(),
            model: RadioModel::B205mini,
            serial: "31A5F00".into(),
            instrument: "analyzer".into(),
            backoff_db: 10.0,
            tone_offset_hz: 100e3,
            channels: vec![cal()],
        };
        let text = file.to_json();
        assert_eq!(TxCalibration::from_json(&text).unwrap(), file);
        let other = text.replace(CALIBRATION_FORMAT, "iqsim-tx-calibration/9");
        assert!(
            TxCalibration::from_json(&other)
                .unwrap_err()
                .contains("this build reads")
        );
        let mut dup = file.clone();
        dup.channels.push(cal());
        assert!(dup.validate().unwrap_err().contains("twice"));
    }

    #[test]
    fn path_loss_interpolates_without_extrapolation() {
        let t = PathLossTable::from_json(
            r#"{"format":"iqsim-path-loss/1","frequencies_hz":[1e9,2e9],"loss_db":[1.0,3.0]}"#,
        )
        .unwrap();
        assert_eq!(t.loss_at(1.5e9).unwrap(), 2.0);
        assert_eq!(t.loss_at(2e9).unwrap(), 3.0);
        assert!(t.loss_at(0.5e9).is_err());
        assert!(
            PathLossTable::from_json(
                r#"{"format":"iqsim-path-loss/1","frequencies_hz":[1e9],"loss_db":[]}"#
            )
            .is_err()
        );
    }

    #[test]
    fn capability_table_matches_the_plan() {
        let b = RadioModel::B205mini.caps();
        assert_eq!(
            (b.tx_channels, b.tune_min_hz, b.tune_max_hz),
            (1, 70e6, 6e9)
        );
        assert_eq!((b.max_bandwidth_hz, b.max_sample_rate), (56e6, 61.44e6));
        let x = RadioModel::X410.caps();
        assert_eq!(
            (x.tx_channels, x.tune_min_hz, x.tune_max_hz),
            (4, 1e6, 7.2e9)
        );
        assert_eq!((x.max_bandwidth_hz, x.link.max_links), (400e6, 2));
        assert!(x.master_clock.allows(491.52e6) && !x.master_clock.allows(200e6));
        assert!(b.master_clock.allows(40e6) && !b.master_clock.allows(80e6));
        for m in RadioModel::ALL {
            assert_eq!(RadioModel::parse(m.name()), Some(m));
        }
        assert!(RadioModel::B205mini.matches_mboard("B205mini"));
    }

    #[test]
    fn link_bytes_count_packet_overhead() {
        let l = &B205MINI.link;
        // 2040 samples per packet: 2040 samples/s is exactly one packet.
        assert_eq!(link_bytes_per_second(l, 2040.0), 8160.0 + 16.0);
        assert_eq!(link_bytes_per_second(l, 2041.0), 8164.0 + 32.0);
    }
}
