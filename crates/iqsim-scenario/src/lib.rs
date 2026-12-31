//! Scenario schema, validation, and resolution.
//! Per the plan section "Interfaces" (Scenario files), this crate owns strict
//! unit-aware configuration and named references to platforms, emitters, receivers,
//! libraries, output sinks, and shared resource capacities.
//!
//! Dependencies: iqsim-core, iqsim-units, iqsim-contracts.
//!
//! Scenario files are TOML. [`parse`] reads one into a [`Scenario`] (every table
//! rejects unknown keys, and every quantity needs a unit), [`validate`] runs the
//! semantic checks, and [`lint`] does both. Diagnostics carry byte spans that
//! [`Diagnostic::render`] turns into `file:line:column` messages.
//! [`scenario_schema_json`] is the JSON Schema checked in at
//! `schema/scenario.schema.json` for editors and adapters.
//!
//! [`load`] is the full path a scenario file takes: parse, expand library references
//! (platform templates, antennas, waveform presets, receiver profiles and emitter
//! presets found on the `[library] paths`, contracts §20), then the typed parse and
//! [`validate`]. Its [`Sources`] render diagnostics in whichever file they point to.

#![forbid(unsafe_code)]

mod advise;
pub mod budget;
mod diagnostic;
mod epoch;
mod ident;
mod library;
mod model;
mod validate;

pub use advise::{PLAUSIBILITY, Plausibility, advise, advise_with_budget, is_realtime};
pub use diagnostic::{Diagnostic, Severity, SourceFile, Sources, line_col};
pub use epoch::Epoch;
pub use ident::{Ident, LibraryRef};
pub use library::{
    BUILTIN_WAVEFORMS, LIBRARY_SCHEMA_VERSION, LibraryFile, LibraryKind, LibrarySearch, Load,
    Loaded, SCENARIO_TEMPLATE_DIR, instantiate_template, load,
};
pub use model::*;
pub use validate::BUILTIN_ISOTROPIC;
pub use validate::validate;

/// Parses scenario TOML. The first syntax, type or unit error stops parsing.
pub fn parse(source: &str) -> Result<Scenario, Diagnostic> {
    toml::from_str(source).map_err(|e| {
        let mut d = Diagnostic::from_toml(&e);
        if ["atmosphere", "gnss"].iter().any(|s| source.contains(s))
            && let Ok(root) = toml::de::DeTable::parse(source)
        {
            library::section_help(&mut d, root.get_ref());
        }
        d
    })
}

/// Parses an airframe file (contracts §15.5): a TOML table with `fuselage`, `plates`
/// and `shadow_loss`, and no `path`.
pub fn parse_airframe(source: &str) -> Result<AirframeSpec, Diagnostic> {
    toml::from_str(source).map_err(|e| Diagnostic::from_toml(&e))
}

/// Validates a parsed airframe file; returns every diagnostic (spans in that file).
pub fn validate_airframe_file(airframe: &AirframeSpec) -> Vec<Diagnostic> {
    validate::airframe_file(airframe)
}

/// Parses and validates `source` alone, without library expansion (a scenario that
/// references library items needs [`load`]); returns every diagnostic (empty when
/// the scenario is clean).
pub fn lint(source: &str) -> Vec<Diagnostic> {
    match parse(source) {
        Ok(scenario) => validate(&scenario),
        Err(diagnostic) => vec![diagnostic],
    }
}

/// The scenario JSON Schema (draft 2020-12).
///
/// TOML has no null, so the `null` alternatives schemars emits for optional fields
/// are removed: an optional key is simply left out.
///
/// The Rust types describe a scenario after library expansion; `authored` adds what
/// a file may say before it (contracts §20): `template`, `preset` and `profile`
/// references, a platform's `emitters`, and the fields an item can supply made
/// optional when the reference is present.
pub fn scenario_schema() -> schemars::Schema {
    let mut value = schemars::schema_for!(Scenario).to_value();
    strip_null(&mut value);
    authored(&mut value);
    schemars::Schema::try_from(value).expect("still a schema object")
}

/// Adds the library references of an authored scenario file to the generated schema.
///
/// Each referencing table (platform, emitter, receiver, antenna) becomes an
/// `Authored…` definition: the table's fields with nothing required, nested tables
/// partial too (an item can supply any field), plus the reference key; and, when the
/// reference is absent, the full table's required fields and nested definitions.
fn authored(schema: &mut serde_json::Value) {
    use serde_json::json;
    let mut defs = std::mem::take(
        schema["$defs"]
            .as_object_mut()
            .expect("the schema has definitions"),
    );
    defs.insert(
        "LibraryName".to_owned(),
        json!({
            "type": "string",
            "pattern": "^[A-Za-z0-9][A-Za-z0-9_-]*$",
            "description": "A library item name: a plain identifier, found on the [library] paths as <kind dir>/<name>.toml (contracts §20).",
        }),
    );
    let reference = |description: &str| json!({ "allOf": [{ "$ref": "#/$defs/LibraryName" }], "description": description });
    let tables = [
        (
            "Platform",
            "template",
            "Platform template (platforms/<name>.toml): airframe, mounts and default emitters merged under this table; the table's own fields win and mounts merge by name.",
            "platforms",
        ),
        (
            "Emitter",
            "preset",
            "Emitter preset (emitters/<name>.toml, e.g. an interrogator or transponder preset) merged under this table; the table's own fields win.",
            "emitters",
        ),
        (
            "Receiver",
            "profile",
            "Receiver profile (receivers/<name>.toml): clocks, LO and channels merged under this table; channels merge by name.",
            "receivers",
        ),
        (
            "AntennaSpec",
            "preset",
            "Library antenna (antennas/<name>.toml) merged under this entry; the entry's own fields win.",
            "antennas",
        ),
    ];
    for (name, key, description, list) in tables {
        let full = defs[name].clone();
        let partial_name = partial(&mut defs, name);
        let mut def = defs[&partial_name].clone();
        def["properties"][key] = reference(description);
        let mut required = vec![json!("name")];
        if name == "Emitter" || name == "Receiver" {
            required.push(json!("platform"));
        }
        def["required"] = json!(required);
        let mut then = json!({ "required": full["required"], "properties": full["properties"] });
        if name == "Emitter" {
            // A waveform preset can supply pulse fields even without an emitter preset.
            then["properties"]["pulse"] = def["properties"]["pulse"].clone();
        }
        if name == "Platform" {
            // Without a template, a platform's emitters must be complete.
            then["properties"]["emitters"] =
                json!({ "items": { "$ref": "#/$defs/StandalonePlatformEmitter" } });
        }
        def["allOf"] = json!([{ "if": { "not": { "required": [key] } }, "then": then }]);
        if name == "Platform" {
            def["properties"]["emitters"] = json!({
                "description": "Emitters on this platform, each named <platform>_<name>: template defaults to override (merged by name) or new ones.",
                "type": "array",
                "items": { "$ref": "#/$defs/PlatformEmitter" },
            });
        }
        let authored_name = format!("Authored{}", name.trim_end_matches("Spec"));
        defs.insert(authored_name.clone(), def);
        schema["properties"][list]["items"] = json!({ "$ref": format!("#/$defs/{authored_name}") });
    }
    let mut platform_emitter = defs["PartialEmitter"].clone();
    platform_emitter["properties"]
        .as_object_mut()
        .expect("properties")
        .remove("platform");
    platform_emitter["properties"]["preset"] =
        defs["AuthoredEmitter"]["properties"]["preset"].clone();
    platform_emitter["required"] = json!(["name"]);
    platform_emitter["description"] = json!(
        "An emitter listed on a platform (no `platform` key): a template default to override, merged by name, or a new emitter."
    );
    let mut standalone = defs["AuthoredEmitter"]["allOf"][0].clone();
    if let Some(required) = standalone["then"]["required"].as_array_mut() {
        required.retain(|k| k != "platform");
    }
    standalone["then"]["properties"]
        .as_object_mut()
        .expect("properties")
        .remove("platform");
    defs.insert(
        "StandalonePlatformEmitter".to_owned(),
        json!({
            "description": "An emitter on a platform without a template: complete unless an emitter preset supplies its fields.",
            "allOf": [{ "$ref": "#/$defs/PlatformEmitter" }, standalone],
        }),
    );
    defs.insert("PlatformEmitter".to_owned(), platform_emitter);
    schema["$defs"] = serde_json::Value::Object(defs);
}

/// Adds `Partial<name>` to `defs`: definition `name` with nothing required but `name`
/// (the key named arrays merge by) and every nested table definition partial too. Returns its name (or `name` itself for a
/// definition that is not a plain table, such as a `oneOf` value).
fn partial(defs: &mut serde_json::Map<String, serde_json::Value>, name: &str) -> String {
    let partial_name = format!("Partial{name}");
    if defs.contains_key(&partial_name) {
        return partial_name;
    }
    let Some(def) = defs.get(name).cloned() else {
        return name.to_owned();
    };
    if def.get("properties").is_none() || def.get("oneOf").is_some() || def.get("anyOf").is_some() {
        return name.to_owned();
    }
    // A placeholder ends recursion through self-referencing definitions.
    defs.insert(partial_name.clone(), serde_json::Value::Null);
    let mut def = def;
    let named = def["required"]
        .as_array()
        .is_some_and(|r| r.iter().any(|k| k == "name"));
    def.as_object_mut().expect("object").remove("required");
    if named {
        def["required"] = serde_json::json!(["name"]);
    }
    rewrite_refs(defs, &mut def["properties"]);
    defs.insert(partial_name.clone(), def);
    partial_name
}

/// Points every `$ref` under `value` at the partial definition.
fn rewrite_refs(
    defs: &mut serde_json::Map<String, serde_json::Value>,
    value: &mut serde_json::Value,
) {
    use serde_json::Value;
    match value {
        Value::Object(map) => {
            if let Some(Value::String(r)) = map.get("$ref")
                && let Some(target) = r.strip_prefix("#/$defs/")
            {
                let target = target.to_owned();
                let p = partial(defs, &target);
                map.insert("$ref".to_owned(), Value::String(format!("#/$defs/{p}")));
            }
            for (k, v) in map.iter_mut() {
                if k != "$ref" {
                    rewrite_refs(defs, v);
                }
            }
        }
        Value::Array(items) => items.iter_mut().for_each(|v| rewrite_refs(defs, v)),
        _ => {}
    }
}

/// Rewrites `anyOf: [X, {type: null}]` to `X` and drops `"null"` from type arrays.
fn strip_null(value: &mut serde_json::Value) {
    use serde_json::Value;
    match value {
        Value::Object(map) => {
            let is_null = |v: &Value| v.get("type").is_some_and(|t| t == "null");
            if let Some(Value::Array(options)) = map.get("anyOf")
                && options.len() == 2
                && options.iter().any(is_null)
            {
                let keep = options.iter().find(|v| !is_null(v)).cloned();
                map.remove("anyOf");
                if let Some(Value::Object(keep)) = keep {
                    map.extend(keep);
                }
            }
            if let Some(Value::Array(types)) = map.get_mut("type") {
                types.retain(|t| t != "null");
                if types.len() == 1 {
                    let only = types.remove(0);
                    map.insert("type".to_owned(), only);
                }
            }
            map.values_mut().for_each(strip_null);
        }
        Value::Array(items) => items.iter_mut().for_each(strip_null),
        _ => {}
    }
}

/// The scenario JSON Schema as pretty-printed JSON with a trailing newline, exactly
/// as checked in at `schema/scenario.schema.json`.
pub fn scenario_schema_json() -> String {
    let mut text = serde_json::to_string_pretty(&scenario_schema()).expect("a schema serializes");
    text.push('\n');
    text
}

#[cfg(test)]
mod atmosphere_tests {
    use super::*;
    const BASE: &str = include_str!("../../../examples/minimal.toml");
    const K: &str = "klobuchar={alpha=[0,0,0,0],beta=[0,0,0,0]}";

    #[test]
    fn atmosphere_diagnostics_have_spans_and_help() {
        for bad in [
            "[atmosphere]",
            "[atmosphere.troposphere]\nmodel='unknown'",
            "[atmosphere.broadcast]\nklobuchar={alpha=[1,2],beta=[0,0,0,0]}",
            "[atmosphere.troposphere.surface]\npressure='1013 hPa'",
            "[atmosphere.ionosphere]\nunknown='map'",
            "[atmosphere]\ngps_utc_offset=61\n[atmosphere.troposphere]",
            "[atmosphere.troposphere]\nmapping='niell'",
            "[atmosphere.ionosphere]",
            "[atmosphere.ionosphere]\nionex={path=' '}",
            "[atmosphere.ionosphere]\nionex={path='map'}\nshell_height='1001 km'",
            &format!("[atmosphere.ionosphere]\n{K}\nshell_height='350 km'"),
            &format!("[atmosphere.ionosphere]\n{K}\nionex={{path='map'}}"),
            "[atmosphere.broadcast]\nklobuchar={alpha=[nan,0,0,0],beta=[0,0,0,0]}",
        ] {
            let diags = lint(&format!("{BASE}\n{bad}"));
            assert_eq!(diags.len(), 1, "{bad}: {diags:?}");
            assert!(
                diags[0].help.is_some() && diags[0].span.is_some(),
                "{diags:?}"
            );
        }
        let errors = lint(&format!(
            "{BASE}\n[atmosphere.troposphere.surface]\npressure='1 Pa'\ntemperature='350 K'\nrelative_humidity=-0.1\nheight='-501 m'"
        ));
        assert_eq!(errors.len(), 4, "{errors:?}");
        assert!(errors.iter().all(|d| d.help.is_some() && d.span.is_some()));
    }

    #[test]
    fn klobuchar_time_and_broadcast_defaults() {
        for section in ["ionosphere", "broadcast"] {
            let input = format!("{BASE}\n[atmosphere.{section}]\n{K}");
            for (date, offset, valid) in [
                ("1980-01-05", true, false),
                ("1980-01-06", true, true),
                ("2016-12-31", false, false),
                ("2017-01-01", false, true),
            ] {
                let mut text = input.replace("2026-01-01", date);
                if offset {
                    text.push_str("\n[atmosphere]\ngps_utc_offset=0");
                }
                assert_eq!(lint(&text).is_empty(), valid, "{date} {section}");
            }
            let d = advise(&parse(&input).unwrap(), input.len(), false);
            assert_eq!(
                d.iter()
                    .any(|d| !d.is_error() && d.message.contains("GNSS-SDR") && d.help.is_some()),
                section == "broadcast"
            );
        }
    }
}

#[cfg(test)]
mod gnss_tests {
    use super::*;
    const BASE: &str = include_str!("../../../examples/minimal.toml");
    const NAV: &str = "navigation = { path = 'nav.24n' }";

    #[test]
    fn gnss_diagnostics_have_spans_and_help() {
        assert!(lint(&format!("{BASE}\n[gnss]\n{NAV}")).is_empty());
        for bad in [
            "",
            "navigation = { path = ' ' }",
            &format!("{NAV}\nunknown = 1"),
            &format!("{NAV}\nsatellites = [5]"),
            &format!("{NAV}\nsatellites = []"),
            &format!("{NAV}\nsatellites = ['G33']"),
            &format!("{NAV}\nsatellites = ['G05', 'G05']"),
            &format!("{NAV}\nelevation_mask = '-1 deg'"),
            &format!("{NAV}\nreceived_power = '-90 dBW'"),
            &format!("{NAV}\ngps_utc_offset = 61"),
            &format!(
                "{NAV}\ngps_utc_offset = 18\n[atmosphere]\ngps_utc_offset = 17\n[atmosphere.troposphere]"
            ),
            &format!("{NAV}\nrandom_clock_error = '2 ms'"),
            &format!("{NAV}\nclock_errors = [{{ satellite = 'E05', offset = '1 us' }}]"),
            &format!("{NAV}\nclock_errors = [{{ satellite = 'G05', offset = '2 ms' }}]"),
            &format!("{NAV}\nclock_errors = [{{ satellite = 'G05', drift_ppb = 1001.0 }}]"),
        ] {
            let diags = lint(&format!("{BASE}\n[gnss]\n{bad}"));
            assert_eq!(diags.len(), 1, "{bad}: {diags:?}");
            assert!(
                diags[0].help.is_some() && diags[0].span.is_some(),
                "{bad}: {diags:?}"
            );
        }
    }

    #[test]
    fn early_epochs_need_the_leap_seconds() {
        for (date, offset, valid) in [
            ("1980-01-05", true, false),
            ("1980-01-06", true, true),
            ("2016-12-31", false, false),
            ("2016-12-31", true, true),
            ("2017-01-01", false, true),
        ] {
            let mut text = format!("{BASE}\n[gnss]\n{NAV}\n").replace("2026-01-01", date);
            if offset {
                text.push_str("gps_utc_offset = 17\n");
            }
            assert_eq!(lint(&text).is_empty(), valid, "{date} {offset}");
        }
    }
}
