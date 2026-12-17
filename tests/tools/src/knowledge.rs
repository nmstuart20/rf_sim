//! The consumer-knowledge file (`consumer/knowledge.json`, schema version 1): what a
//! geolocation consumer is told about the interrogators and its own receiver.

use std::path::Path;

use serde_json::Value;

use crate::geodesy::Geo;
use crate::sigmf::{UtcInstant, parse_datetime};

/// One interrogator as the consumer knows it.
#[derive(Clone, Debug, PartialEq)]
pub struct Interrogator {
    /// Name.
    pub name: String,
    /// Surveyed antenna position.
    pub position: Geo,
    /// Stated survey standard deviation per axis, m.
    pub survey_sigma_m: f64,
    /// Nominal PRI, s.
    pub nominal_pri_s: f64,
    /// Scan period, s.
    pub scan_period_s: f64,
    /// Scan reference instant.
    pub scan_reference: UtcInstant,
    /// Boresight azimuth at the reference instant, degrees from north.
    pub azimuth_deg_at_reference: f64,
    /// +1 clockwise (azimuth increasing), −1 counterclockwise.
    pub direction: f64,
}

impl Interrogator {
    /// Boresight azimuth (degrees in [0, 360)) at `t`, given as seconds after the scan
    /// reference instant.
    pub fn azimuth_deg_at(&self, seconds_after_reference: f64) -> f64 {
        let turns = seconds_after_reference / self.scan_period_s;
        let az = self.azimuth_deg_at_reference + self.direction * 360.0 * turns;
        az.rem_euclid(360.0)
    }
}

/// One receiver channel.
#[derive(Clone, Debug, PartialEq)]
pub struct Channel {
    /// Channel name.
    pub name: String,
    /// Centre frequency, Hz.
    pub center_frequency_hz: f64,
    /// Recording paths relative to `consumer/`.
    pub recordings: Vec<String>,
}

/// The receiver site.
#[derive(Clone, Debug, PartialEq)]
pub struct Receiver {
    /// Name.
    pub name: String,
    /// Antenna position.
    pub position: Geo,
    /// Channels.
    pub channels: Vec<Channel>,
}

/// A parsed consumer-knowledge file.
#[derive(Clone, Debug, PartialEq)]
pub struct Knowledge {
    /// Interrogators, in file order.
    pub interrogators: Vec<Interrogator>,
    /// Receivers, in file order.
    pub receivers: Vec<Receiver>,
}

fn num(v: &Value, key: &str) -> Result<f64, String> {
    v.get(key)
        .and_then(Value::as_f64)
        .ok_or_else(|| format!("missing number \"{key}\""))
}

fn text<'a>(v: &'a Value, key: &str) -> Result<&'a str, String> {
    v.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| format!("missing string \"{key}\""))
}

fn geo(v: &Value) -> Result<Geo, String> {
    Ok(Geo {
        lat_deg: num(v, "lat_deg")?,
        lon_deg: num(v, "lon_deg")?,
        h_m: num(v, "height_m")?,
    })
}

impl Knowledge {
    /// Parses the JSON text.
    pub fn parse(text_json: &str) -> Result<Self, String> {
        let v: Value = serde_json::from_str(text_json).map_err(|e| e.to_string())?;
        if v.get("knowledge_schema_version").and_then(Value::as_u64) != Some(1) {
            return Err("knowledge_schema_version must be 1".to_owned());
        }
        let mut interrogators = Vec::new();
        for i in v
            .get("interrogators")
            .and_then(Value::as_array)
            .ok_or("missing interrogators")?
        {
            let scan = i.get("scan").ok_or("missing scan")?;
            interrogators.push(Interrogator {
                name: text(i, "name")?.to_owned(),
                position: geo(i.get("position").ok_or("missing position")?)?,
                survey_sigma_m: num(i, "survey_sigma_m")?,
                nominal_pri_s: num(i, "nominal_pri_s")?,
                scan_period_s: num(scan, "period_s")?,
                scan_reference: parse_datetime(text(scan, "reference_time")?)?,
                azimuth_deg_at_reference: num(scan, "azimuth_deg_at_reference")?,
                direction: match text(scan, "direction")? {
                    "clockwise" => 1.0,
                    "counterclockwise" => -1.0,
                    d => return Err(format!("unknown scan direction \"{d}\"")),
                },
            });
        }
        let mut receivers = Vec::new();
        for r in v
            .get("receivers")
            .and_then(Value::as_array)
            .ok_or("missing receivers")?
        {
            let mut channels = Vec::new();
            for c in r
                .get("channels")
                .and_then(Value::as_array)
                .ok_or("missing channels")?
            {
                channels.push(Channel {
                    name: text(c, "name")?.to_owned(),
                    center_frequency_hz: num(c, "center_frequency_hz")?,
                    recordings: c
                        .get("recordings")
                        .and_then(Value::as_array)
                        .ok_or("missing recordings")?
                        .iter()
                        .map(|p| p.as_str().map(str::to_owned).ok_or("bad recording"))
                        .collect::<Result<_, _>>()?,
                });
            }
            receivers.push(Receiver {
                name: text(r, "name")?.to_owned(),
                position: geo(r.get("position").ok_or("missing position")?)?,
                channels,
            });
        }
        Ok(Self {
            interrogators,
            receivers,
        })
    }

    /// Reads and parses a file.
    pub fn read(path: &Path) -> Result<Self, String> {
        let t = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Self::parse(&t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = r#"{
        "knowledge_schema_version": 1,
        "notes": "ignored",
        "interrogators": [{
            "name": "ssr_n",
            "position": {"lat_deg": 52.28, "lon_deg": 0.08, "height_m": 72.0},
            "survey_sigma_m": 5.0,
            "frequency_hz": 1030000000.0,
            "nominal_prf_hz": 250.0,
            "nominal_pri_s": 0.004,
            "mode_interlace": ["A", "C"],
            "scan": {
                "period_s": 4.0,
                "reference_time": "2026-03-01T12:00:00Z",
                "azimuth_deg_at_reference": 350.0,
                "direction": "clockwise"
            }
        }],
        "receivers": [{
            "name": "rx",
            "position": {"lat_deg": 52.0, "lon_deg": 0.0, "height_m": 50.0},
            "channels": [{
                "name": "uplink",
                "stream": "rx.uplink",
                "center_frequency_hz": 1030000000.0,
                "sample_rate_hz": 10000000.0,
                "recordings": ["recording/rx.uplink.sigmf-data"]
            }]
        }]
    }"#;

    #[test]
    fn parses_the_consumer_knowledge_file() {
        let k = Knowledge::parse(SAMPLE).unwrap();
        let i = &k.interrogators[0];
        assert_eq!(i.name, "ssr_n");
        assert_eq!(i.position.h_m, 72.0);
        assert_eq!(
            (i.survey_sigma_m, i.nominal_pri_s, i.scan_period_s),
            (5.0, 0.004, 4.0)
        );
        assert_eq!(
            i.scan_reference,
            parse_datetime("2026-03-01T12:00:00Z").unwrap()
        );
        // Clockwise, 90° per second, wrapping through north.
        assert!((i.azimuth_deg_at(0.0) - 350.0).abs() < 1e-12);
        assert!((i.azimuth_deg_at(0.5) - 35.0).abs() < 1e-9);
        assert!((i.azimuth_deg_at(-1.0) - 260.0).abs() < 1e-9);
        let r = &k.receivers[0];
        assert_eq!(r.channels[0].recordings, ["recording/rx.uplink.sigmf-data"]);
        assert_eq!(r.channels[0].center_frequency_hz, 1.03e9);

        let ccw = SAMPLE.replace("\"clockwise\"", "\"counterclockwise\"");
        let i = &Knowledge::parse(&ccw).unwrap().interrogators[0];
        assert!((i.azimuth_deg_at(0.5) - 305.0).abs() < 1e-9);
    }

    #[test]
    fn rejects_other_versions_and_malformed_fields() {
        for (from, to) in [
            (
                "\"knowledge_schema_version\": 1",
                "\"knowledge_schema_version\": 2",
            ),
            ("\"clockwise\"", "\"sideways\""),
            ("\"nominal_pri_s\": 0.004", "\"nominal_pri_s\": \"fast\""),
            (
                "\"reference_time\": \"2026-03-01T12:00:00Z\"",
                "\"reference_time\": \"noon\"",
            ),
        ] {
            assert!(Knowledge::parse(&SAMPLE.replace(from, to)).is_err(), "{to}");
        }
        assert!(Knowledge::parse("not json").is_err());
    }
}
