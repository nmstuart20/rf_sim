//! The editor changes scenario data. Only the server chooses paths and sinks.

use super::{App, Result};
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
                    "path" | "paths" | "tle" | "omm" | "endpoint" | "sdr_rx"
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
            return Err("paths are set by sim serve".into());
        }
        _ => {}
    }
    Ok(())
}

fn source(mut draft: Value, roots: &[PathBuf], terrain: Option<&Path>) -> Result<String> {
    check_fields(&draft)?;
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
    draft["library"] = json!({"paths":roots});
    if let Some(path) = terrain {
        draft["terrain"] = json!({"path":path})
    }
    Ok(toml::to_string_pretty(&draft)?)
}

pub(super) struct Saved {
    pub id: String,
    pub file: PathBuf,
    pub data: Value,
    pub realtime: bool,
}

impl App {
    pub(super) fn save(&self, draft: Value) -> Result<Saved> {
        let realtime = draft["run_mode"] == "realtime";
        let text = source(
            draft,
            &self.roots,
            self.terrain.as_ref().map(|t| t.path.as_path()),
        )?;
        let (errors, _, diagnostics) = crate::lint_source(&text, "scenario.toml", &self.out, None);
        if errors > 0 {
            return Err(diagnostics.into());
        }
        // Immutable revisions keep the exact source available to manifest replay.
        loop {
            let id = format!(
                "scenario-{:06}",
                self.next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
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
        let text = source(draft, &crate::template_roots(&[]), None).unwrap();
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
        ] {
            let mut d = reference();
            d.as_object_mut()
                .unwrap()
                .extend(bad.as_object().unwrap().clone());
            assert!(source(d, &[], None).is_err());
        }
    }
}
