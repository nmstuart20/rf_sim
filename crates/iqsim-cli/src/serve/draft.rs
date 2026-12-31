//! The editor changes scenario data. Only the server chooses paths and sinks.

use super::{Config, Result};
use iqsim_core::{ReportedTime, TruthTime};
use iqsim_geo::gnss::{BroadcastOrbit, GPS_EPOCH_UNIX_S, NavFile, Rinex, WEEK_S};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};

const REFERENCE: &str = include_str!("../../../../examples/reference_modeac.toml");

pub(super) fn reference() -> Value {
    let mut table: toml::Table = REFERENCE.parse().expect("reference scenario");
    let epoch = table.remove("epoch").unwrap().to_string();
    let seed = table.remove("seed").unwrap().to_string();
    for name in ["sinks", "resources", "library", "schema_version"] {
        table.remove(name);
    }
    let mut value = json!(table);
    value["epoch"] = json!(epoch);
    value["seed"] = json!(seed);
    value
}

/// The navigation file of `--navigation`. Drafts never name it.
pub(super) struct Navigation {
    path: PathBuf,
    /// Starter draft: an aircraft with a GPS receiver, at a time the file covers.
    pub starter: Value,
    /// `[atmosphere]` tables by the name the browser shows. Empty if the file has no
    /// ionosphere coefficients, which a receiver needs for its correction.
    pub atmospheres: Value,
}

/// The satellites repeat their message every 25 frames of 30 s, counted from the start of
/// the week. The page with the ionosphere coefficients (18 of subframe 4) starts this far
/// into it.
const MESSAGE_S: i64 = 750;
const IONOSPHERE_PAGE_S: i64 = 17 * 30 + 18;
/// Time for a receiver to find the satellites before that page.
const RECEIVER_START_S: i64 = 28;

/// The first GPS second from `gps_s` on at which a receiver, once started, soon gets the
/// ionosphere page. Otherwise it could wait 12.5 minutes for its correction.
fn before_ionosphere_page(gps_s: i64) -> i64 {
    let into = gps_s.rem_euclid(WEEK_S) % MESSAGE_S;
    gps_s + (IONOSPHERE_PAGE_S - RECEIVER_START_S - into).rem_euclid(MESSAGE_S)
}

/// The broadcast ionosphere of the file, or one half as strong again, which leaves the
/// receiver's correction an error. The troposphere is close to what receivers assume.
fn atmospheres(file: &NavFile) -> Value {
    let Some((alpha, beta)) = file.klobuchar else {
        return json!({});
    };
    // The scales of IS-GPS-200N Table 20-X.
    let scaled = |v: [i64; 4], exponents: [i32; 4]| {
        let mut out = [0.0; 4];
        for (o, (v, e)) in out.iter_mut().zip(v.into_iter().zip(exponents)) {
            *o = libm::ldexp(v as f64, e);
        }
        out
    };
    let alpha = scaled(alpha, [-30, -27, -24, -24]);
    let beta = scaled(beta, [11, 14, 16, 16]);
    let table = |alpha: [f64; 4]| {
        json!({"troposphere":{"model":"saastamoinen"},
            "ionosphere":{"klobuchar":{"alpha":alpha,"beta":beta}}})
    };
    json!({"as broadcast":table(alpha),"50 % stronger than broadcast":table(alpha.map(|a| a * 1.5))})
}

impl Navigation {
    pub fn open(path: &str) -> Result<Self> {
        let error = |e: &dyn std::fmt::Display| format!("--navigation {path}: {e}");
        let bytes = fs::read(path).map_err(|e| error(&e))?;
        let file = Rinex::parse(&String::from_utf8_lossy(&bytes)).map_err(|e| error(&e))?;
        let offset = file.leap.map_or(18, |l| l.current);
        let mut satellites: BTreeMap<u8, Vec<_>> = BTreeMap::new();
        for e in &file.ephemerides {
            satellites.entry(e.prn).or_default().push(*e);
        }
        // The first time from which most satellites cover half an hour, looking just after
        // each reference time.
        let mut times: Vec<_> = file
            .ephemerides
            .iter()
            .map(|e| before_ionosphere_page(e.toe_gps_s()) - offset + GPS_EPOCH_UNIX_S)
            .collect();
        times.sort_unstable();
        times.dedup();
        let second = 1_000_000_000_000;
        let (from, to) = (
            TruthTime::from_ps(-second),
            TruthTime::from_ps(1800 * second),
        );
        let covered = |unix_s: i64| {
            satellites
                .values()
                .filter(|sets| {
                    BroadcastOrbit::new(sets, unix_s, 0, offset)
                        .is_ok_and(|o| o.check_coverage(from, to).is_ok())
                })
                .count()
        };
        let epoch = times
            .into_iter()
            .rev()
            .max_by_key(|&t| covered(t))
            .ok_or_else(|| error(&"no GPS records"))?;
        // Where it is 14:00, when the ionosphere delays most. At night the broadcast model is a
        // constant, so a stronger one would change nothing.
        let hour = epoch.rem_euclid(86_400) as f64 / 3600.0;
        let lon = (libm::round((14.0 - hour) * 15.0) + 180.0).rem_euclid(360.0) - 180.0;
        let epoch = iqsim_io::utc::format_datetime(epoch, 0, ReportedTime { ps: 0, frac: 0 })?;
        // Whole seconds, without the zeros that a sample label carries.
        let epoch = format!("{}Z", epoch.split('.').next().unwrap_or_default());
        // Fewer satellites leave the receiver program some processor time.
        let mut gnss = json!({"elevation_mask":"10 deg"});
        if offset != 18 {
            gnss["gps_utc_offset"] = json!(offset);
        }
        Ok(Self {
            path: Path::new(path).canonicalize()?,
            atmospheres: atmospheres(&file),
            starter: json!({
                "epoch": epoch,
                "seed": "1",
                "run_mode": "realtime",
                "metadata": {"name": "gps"},
                // Two seconds of buffer ride out what else runs on the machine, such as the
                // receiver and the browser. Commands take effect that much later.
                "render": {"duration": "300 s", "block": "1 ms", "latency_budget": "2 s"},
                "gnss": gnss,
                "platforms": [{
                    "name": "aircraft",
                    "position": {"lat": 40.0, "lon": lon, "alt": "4000 m HAE"},
                    "mounts": [{"name": "top", "antenna": "isotropic"}],
                    "trajectory": {
                        "kind": "maneuvers", "heading": "90 deg", "speed": "150 m/s",
                        "maneuvers": [
                            {"kind": "straight", "duration": "60 s"},
                            {"kind": "turn", "rate": "3 deg/s", "by": "180 deg", "direction": "left"},
                            {"kind": "straight", "duration": "60 s"},
                            {"kind": "turn", "rate": "3 deg/s", "by": "180 deg", "direction": "left"}
                        ]
                    }
                }],
                "emitters": [],
                "receivers": [{
                    "name": "rx", "platform": "aircraft", "mount": "top", "profile": "gnss_l1",
                    "channels": [{"name": "l1", "sinks": ["recording"]}]
                }]
            }),
        })
    }
}

/// Where the IQ of a revision goes. The browser picks one by name.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
enum Output {
    /// The SigMF recording.
    Record,
    /// The live endpoint only.
    Live,
    /// Both.
    Both,
}

/// The endpoint of `--live-iq`: `tcp://HOST:PORT` for the first channel, the next ports
/// for the others.
pub(super) struct LiveIq {
    host: String,
    port: u16,
}

impl LiveIq {
    pub fn parse(text: &str) -> Result<Self> {
        text.strip_prefix("tcp://")
            .and_then(|s| s.rsplit_once(':'))
            .filter(|(host, _)| {
                !host.is_empty()
                    && !host.contains(['/', '\\', '\0'])
                    && !host.contains(char::is_whitespace)
            })
            .and_then(|(host, port)| {
                let port = port.parse().ok().filter(|p| *p > 0)?;
                Some(Self {
                    host: host.into(),
                    port,
                })
            })
            .ok_or_else(|| format!("--live-iq {text:?}: expected tcp://HOST:PORT").into())
    }

    /// Attaches one raw ZMQ PUB sink to every channel and returns stream and endpoint
    /// pairs. A live-only draft gets no other sink.
    fn attach(&self, draft: &mut Value, keep: bool) -> Result<Vec<Value>> {
        if draft["run_mode"] != "realtime" {
            return Err("live IQ needs real-time pacing (Run settings)".into());
        }
        let mut sinks = Vec::new();
        let mut live = Vec::new();
        for receiver in draft["receivers"].as_array_mut().into_iter().flatten() {
            let owner = receiver["name"].as_str().unwrap_or_default().to_owned();
            for channel in receiver
                .get_mut("channels")
                .and_then(Value::as_array_mut)
                .into_iter()
                .flatten()
            {
                let port = u16::try_from(sinks.len())
                    .ok()
                    .and_then(|n| self.port.checked_add(n))
                    .ok_or("--live-iq has too few ports above it for every channel")?;
                let name = format!("live_{}", sinks.len() + 1);
                let endpoint = format!("tcp://{}:{port}", self.host);
                let mut attached = match channel.get("sinks").and_then(Value::as_array) {
                    Some(list) if keep => list.clone(),
                    _ => Vec::new(),
                };
                attached.push(json!(name));
                let stream = format!("{owner}.{}", channel["name"].as_str().unwrap_or_default());
                channel
                    .as_object_mut()
                    .ok_or("expected a channel object")?
                    .insert("sinks".into(), json!(attached));
                live.push(json!({"stream":stream,"endpoint":endpoint}));
                sinks.push(json!({"name":name,"kind":"zmq_preview","endpoint":endpoint,
                    "queue_blocks":256,"resources":["live_iq"]}));
            }
        }
        if sinks.is_empty() {
            return Err("live IQ needs a receiver".into());
        }
        let mut resource = json!({"name":"live_iq","kind":"nic"});
        if matches!(self.host.as_str(), "127.0.0.1" | "localhost") {
            resource["capacity"] = json!("10 Gb/s");
        }
        for (key, items) in [("sinks", sinks), ("resources", vec![resource])] {
            let list = draft[key].as_array_mut().ok_or("expected a list")?;
            if !keep {
                list.clear();
            }
            list.extend(items);
        }
        Ok(live)
    }
}

/// What the server, never the browser, puts into a scenario.
#[derive(Clone, Copy, Default)]
struct Inputs<'a> {
    roots: &'a [PathBuf],
    terrain: Option<&'a Path>,
    navigation: Option<&'a Path>,
    live: Option<&'a LiveIq>,
}

// Read only the template fields used by the inspector. Use the scenario unit
// parsers even for preview geometry (e.g. a user library in feet or radians).
#[derive(serde::Deserialize)]
struct Template {
    platform: Geometry,
}

#[derive(serde::Deserialize)]
struct Geometry {
    #[serde(default)]
    mounts: Vec<iqsim_scenario::Mount>,
    airframe: Option<iqsim_scenario::AirframeSpec>,
}

fn platform_info(source: &str, item: &toml::Table, info: &mut Value) -> Result<()> {
    let geometry = toml::from_str::<Template>(source)?.platform;
    let mut mounts = Vec::new();
    for m in &geometry.mounts {
        let arm = m
            .lever_arm
            .as_ref()
            .map_or([0.; 3], |v| v.get_ref().meters());
        let angles = m.orientation.as_ref().map_or([0.; 3], |v| {
            let a = v.get_ref();
            [a.yaw, a.pitch, a.roll].map(|a| a.map_or(0., |v| v.degrees()))
        });
        mounts.push(json!({
            "name": m.name.as_str(), "antenna": m.antenna.as_str(), "arm": arm, "angles": angles
        }));
    }
    info["mounts"] = json!(mounts);
    if let Some(frame) = geometry.airframe {
        if let Some(cylinder) = frame.fuselage {
            let f = cylinder.get_ref();
            info["fuselage"] =
                json!({"front":f.front.meters(),"back":f.back.meters(),"radius":f.radius.meters()});
        }
        let plates: Vec<Vec<_>> = frame
            .plates
            .iter()
            .map(|plate| plate.get_ref().corners.iter().map(|p| p.meters()).collect())
            .collect();
        info["plates"] = json!(plates);
    }
    let emitters: Vec<_> = item["platform"]
        .get("emitters")
        .and_then(|v| v.as_array())
        .into_iter()
        .flatten()
        .map(|e| json!({"name":e.get("name"), "preset":e.get("preset"), "mount":e.get("mount")}))
        .collect();
    info["emitters"] = json!(emitters);
    Ok(())
}

pub(super) fn catalog(roots: &[PathBuf]) -> Result<Value> {
    let mut result = json!({});
    for kind in ["platforms", "emitters", "receivers", "antennas"] {
        let mut items = BTreeMap::new();
        for root in roots {
            let dir = root.join(kind);
            if !dir.is_dir() {
                continue;
            }
            for entry in fs::read_dir(dir)? {
                let path = entry?.path();
                if path.extension().is_none_or(|s| s != "toml") {
                    continue;
                }
                let Some(name) = path.file_stem().and_then(|n| n.to_str()) else {
                    continue;
                };
                if items.contains_key(name) {
                    continue;
                }
                let source = fs::read_to_string(&path)?;
                let item: toml::Table = source.parse()?;
                let channels: Vec<_> = item
                    .get("receiver")
                    .and_then(|r| r.get("channels"))
                    .and_then(|c| c.as_array())
                    .into_iter()
                    .flatten()
                    .filter_map(|c| c.get("name").and_then(|s| s.as_str()))
                    .collect();
                let mut info = json!({"description":item.get("description")});
                match kind {
                    "platforms" => platform_info(&source, &item, &mut info)
                        .map_err(|e| format!("{}: {e}", path.display()))?,
                    "receivers" => {
                        info["channels"] = json!(channels);
                        info["mount"] = json!(item.get("receiver").and_then(|r| r.get("mount")));
                    }
                    "emitters" => {
                        info["mount"] = json!(item.get("emitter").and_then(|e| e.get("mount")))
                    }
                    _ => {}
                }
                items.insert(name.to_string(), info);
            }
        }
        result[kind] = json!(items);
    }
    Ok(result)
}

fn check_fields(value: &Value) -> Result<()> {
    match value {
        Value::Array(a) => {
            for v in a {
                check_fields(v)?
            }
        }
        Value::Object(map) => {
            for (key, v) in map {
                if matches!(
                    key.as_str(),
                    "path" | "paths" | "tle" | "omm" | "ionex" | "endpoint" | "sdr_rx"
                ) || key.starts_with('$')
                {
                    return Err(format!("unsupported editor field {key}").into());
                }
                check_fields(v)?;
            }
        }
        Value::String(s)
            if s.split('/').any(|part| part == "..") || s.starts_with('/') || s.contains('\\') =>
        {
            return Err("set paths in Editor settings".into());
        }
        _ => {}
    }
    Ok(())
}

/// The scenario text of a draft, and its live streams.
fn source(mut draft: Value, inputs: Inputs<'_>) -> Result<(String, Vec<Value>)> {
    check_fields(&draft)?;
    // Not a scenario field: it picks among the outputs of this server.
    let output = match draft.as_object_mut().and_then(|d| d.remove("output")) {
        Some(v) => serde_json::from_value(v).map_err(|_| "output must be record, live or both")?,
        None => Output::Record,
    };
    for key in draft
        .as_object()
        .ok_or("expected a scenario object")?
        .keys()
    {
        if !matches!(
            key.as_str(),
            "epoch"
                | "seed"
                | "metadata"
                | "run_mode"
                | "render"
                | "truth"
                | "consumer_knowledge"
                | "platforms"
                | "emitters"
                | "receivers"
                | "gnss"
                | "atmosphere"
        ) {
            return Err(format!("unsupported scenario field {key}").into());
        }
    }
    let seed = draft["seed"]
        .as_str()
        .ok_or("enter a decimal seed")?
        .parse::<i64>()?;
    draft["seed"] = json!(seed);
    let reference: toml::Table = REFERENCE.parse()?;
    for name in ["sinks", "resources", "schema_version"] {
        draft[name] = json!(reference[name]);
    }
    draft["library"] = json!({"paths":inputs.roots});
    if let Some(path) = inputs.terrain {
        draft["terrain"] = json!({"path":path})
    }
    if let Some(gnss) = draft.get_mut("gnss") {
        let path = inputs
            .navigation
            .ok_or("Choose a navigation file in Editor settings to use GPS satellites.")?;
        gnss.as_object_mut()
            .ok_or("expected gnss settings")?
            .insert("navigation".into(), json!({"path":path}));
    }
    let live = match output {
        Output::Record => Vec::new(),
        _ => inputs
            .live
            .ok_or("Set the Live IQ endpoint in Editor settings.")?
            .attach(&mut draft, output == Output::Both)?,
    };
    Ok((toml::to_string_pretty(&draft)?, live))
}

pub(super) struct Saved {
    pub id: String,
    pub file: PathBuf,
    pub data: Value,
    pub realtime: bool,
    /// Stream and endpoint of every live channel.
    pub live: Vec<Value>,
}

impl Config {
    pub(super) fn save(&self, draft: Value, next: &std::sync::atomic::AtomicU64) -> Result<Saved> {
        let realtime = draft["run_mode"] == "realtime";
        let (text, live) = source(
            draft,
            Inputs {
                roots: &self.roots,
                terrain: self.terrain.as_ref().map(|t| t.path.as_path()),
                navigation: self.navigation.as_ref().map(|n| n.path.as_path()),
                live: self.live.as_ref(),
            },
        )?;
        let (errors, _, diagnostics) = crate::lint_source(&text, "scenario.toml", &self.out, None);
        if errors > 0 {
            return Err(diagnostics.into());
        }
        // Immutable revisions keep the exact source available to manifest replay.
        loop {
            let id = format!(
                "scenario-{:06}",
                next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
            );
            let dir = self.out.join(&id);
            match fs::create_dir(&dir) {
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                other => other?,
            }
            let file = dir.join("scenario.toml");
            let mut output = fs::File::create_new(&file)?;
            output.write_all(text.as_bytes())?;
            output.sync_all()?;
            let data = json!({"id":id,"file":file,"toml":text,"diagnostics":diagnostics});
            return Ok(Saved {
                id,
                file,
                data,
                realtime,
                live,
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn template_preview_uses_scenario_units() {
        let source = r#"
            [[platform.mounts]]
            name = "roof"
            antenna = "isotropic"
            lever_arm = { y = "10 ft" }
            orientation = { yaw = "1.5707963267948966 rad" }
            [[platform.emitters]]
            name = "tx"
            mount = "roof"
            power = "12 dBm"
        "#;
        let mut info = json!({});
        platform_info(source, &source.parse().unwrap(), &mut info).unwrap();
        assert_eq!(info["mounts"][0]["arm"], json!([0., 3.048, 0.]));
        assert_eq!(info["mounts"][0]["angles"], json!([90., 0., 0.]));
        assert_eq!(
            info["emitters"][0],
            json!({"name":"tx","mount":"roof","preset":null})
        );
    }

    #[test]
    fn reference_roundtrip_and_seed_precision() {
        let mut draft = reference();
        draft["seed"] = json!("9223372036854775807");
        let roots = crate::template_roots(&[]);
        let inputs = Inputs {
            roots: &roots,
            ..Inputs::default()
        };
        let (text, live) = source(draft, inputs).unwrap();
        assert!(live.is_empty());
        assert!(text.contains("seed = 9223372036854775807"));
        let (errors, _, message) = crate::lint_source(&text, "editor", Path::new("."), None);
        assert_eq!(errors, 0, "{message}");
    }

    #[test]
    fn reject_client_files_and_outputs() {
        for bad in [
            json!({"library":{}}),
            json!({"sinks":[]}),
            json!({"platforms":[{"trajectory":{"tle":"/tmp/x"}}]}),
            json!({"emitters":[{"preset":"a/../../x"}]}),
            json!({"gnss":{"navigation":{"path":"x"}}}),
            json!({"gnss":{}}),
            json!({"atmosphere":{"ionosphere":{"ionex":"maps.ionex"}}}),
            json!({"output":"live"}),
            json!({"output":"tcp"}),
        ] {
            let mut d = reference();
            d.as_object_mut()
                .unwrap()
                .extend(bad.as_object().unwrap().clone());
            assert!(source(d, Inputs::default()).is_err());
        }
    }

    fn navigation() -> Navigation {
        let file = "/../../examples/gnss/brdc1800_24n_subset.24n";
        Navigation::open(&format!("{}{file}", env!("CARGO_MANIFEST_DIR"))).unwrap()
    }

    #[test]
    fn gps_starter_is_live_only_or_recorded_too() {
        let navigation = navigation();
        assert_eq!(navigation.starter["epoch"], "2024-06-28T12:00:32Z");
        let position = &navigation.starter["platforms"][0]["position"];
        assert_eq!(position["lon"], 30.0);
        let live = LiveIq::parse("tcp://127.0.0.1:5600").unwrap();
        let roots = crate::template_roots(&[]);
        let inputs = Inputs {
            roots: &roots,
            navigation: Some(&navigation.path),
            live: Some(&live),
            ..Inputs::default()
        };
        for (output, sinks, air) in [
            ("live", 1, "as broadcast"),
            ("both", 2, "50 % stronger than broadcast"),
        ] {
            let mut draft = navigation.starter.clone();
            draft["atmosphere"] = navigation.atmospheres[air].clone();
            draft["output"] = json!(output);
            let (text, live) = source(draft, inputs).unwrap();
            assert_eq!(
                live,
                [json!({"stream":"rx.l1","endpoint":"tcp://127.0.0.1:5600"})]
            );
            let table: toml::Table = text.parse().unwrap();
            assert_eq!(table["sinks"].as_array().unwrap().len(), sinks);
            assert!(!table.contains_key("output"));
            let (errors, _, message) = crate::lint_source(&text, "editor", Path::new("."), None);
            assert_eq!(errors, 0, "{message}");
        }
    }

    #[test]
    fn ionosphere_page_soon_after_the_start() {
        // 28 June 2024, 11:59:44 GPS time: 434 s into the message, so 66 s later.
        let gps_s = 2320 * WEEK_S + 5 * 86_400 + 11 * 3600 + 59 * 60 + 44;
        assert_eq!(before_ionosphere_page(gps_s), gps_s + 66);
        assert_eq!(before_ionosphere_page(gps_s + 66), gps_s + 66);
        assert_eq!(before_ionosphere_page(gps_s + 67), gps_s + 66 + MESSAGE_S);
        // The file's header: 1.77e-8 and 1.249e5, as the message carries them.
        let air = &navigation().atmospheres;
        let first = |name: &str, key: &str| {
            air[name]["ionosphere"]["klobuchar"][key][0]
                .as_f64()
                .unwrap()
        };
        assert!((first("as broadcast", "alpha") - 1.77e-8).abs() < 1e-9);
        assert!((first("as broadcast", "beta") - 1.249e5).abs() < 2048.0);
        assert_eq!(
            first("50 % stronger than broadcast", "alpha"),
            1.5 * first("as broadcast", "alpha")
        );
    }

    /// The two GNSS-SDR configurations differ in their corrections and nothing else.
    #[test]
    fn live_receiver_configurations_match() {
        let read = |name: &str| {
            let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/gnss/");
            let text = fs::read_to_string(format!("{dir}{name}")).unwrap();
            text.lines()
                .filter(|l| !l.starts_with(';') && !l.is_empty())
                .map(str::to_owned)
                .collect::<Vec<_>>()
        };
        let (off, on) = (
            read("gnss-sdr-live.conf"),
            read("gnss-sdr-live-corrected.conf"),
        );
        assert_eq!(off.len(), on.len());
        let changed: Vec<_> = on.iter().filter(|l| !off.contains(l)).collect();
        assert_eq!(
            changed,
            ["PVT.iono_model=Broadcast", "PVT.trop_model=Saastamoinen"]
        );
    }

    #[test]
    fn live_channels_take_consecutive_ports_and_real_time() {
        let live = LiveIq::parse("tcp://127.0.0.1:5600").unwrap();
        let inputs = Inputs {
            live: Some(&live),
            ..Inputs::default()
        };
        let mut draft = reference();
        draft["output"] = json!("live");
        draft["run_mode"] = json!("offline");
        assert!(source(draft.clone(), inputs).is_err());
        draft["run_mode"] = json!("realtime");
        let (_, streams) = source(draft, inputs).unwrap();
        let ends: Vec<_> = streams.iter().map(|s| s["endpoint"].clone()).collect();
        assert_eq!(ends, ["tcp://127.0.0.1:5600", "tcp://127.0.0.1:5601"]);
        for bad in [
            "127.0.0.1:5600",
            "tcp://:5600",
            "tcp://a:0",
            "tcp://bad host:5600",
            "tcp://a/path:31",
            "ipc:///x",
            "tcp://a",
        ] {
            assert!(LiveIq::parse(bad).is_err(), "{bad}");
        }
    }
}
