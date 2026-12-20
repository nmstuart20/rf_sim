//! Propagation settings and verified ground materials (contracts §26.5).
//! Resolution owns the decoded table. Geometry and retunes never reopen it.

use std::path::Path;
use std::sync::Arc;

use iqsim_scenario::{Diagnostic, GroundPresetSpec, Scenario};
use iqsim_terrain::{DEFAULT_K_FACTOR, GroundConstants, GroundPreset, GroundTable};
use iqsim_units::Frequency;
use serde::{Deserialize, Serialize};

use crate::plan::{ResolveError, check_input};

/// File and manifest format of a JSON ground table.
pub const GROUND_TABLE_FORMAT: &str = "iqsim-ground/1";

/// Resolved direct diffraction settings and optional coherent reflection.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedPropagation {
    /// Effective-Earth-radius multiplier, used for visibility on all legs.
    pub k_factor: f64,
    /// Absent for diffraction alone.
    pub reflection: Option<ResolvedReflection>,
}

/// Material and RMS surface height for the specular path.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedReflection {
    /// RMS surface height in metres.
    pub roughness_m: f64,
    /// Frequency-dependent electrical properties.
    pub ground: ResolvedMaterial,
}

/// Ground material identity. The table's bytes identify its decoded rows.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "model", rename_all = "snake_case")]
pub enum ResolvedMaterial {
    /// Built-in example conditions from ITU-R P.527-6.
    #[serde(rename = "p527-6")]
    Preset {
        /// Material and fixed conditions from §26.4.
        preset: GroundPresetSpec,
    },
    /// Verified external ground data.
    Table {
        /// Absolute path used during resolution.
        path: String,
        /// Length of the parsed bytes.
        byte_len: u64,
        /// SHA-256 of those bytes, in hex.
        sha256: String,
        /// Versioned format and frequency coverage.
        metadata: TableMetadata,
        /// Validated interpolation knots, shared across plan copies.
        #[serde(skip)]
        data: Arc<GroundTable>,
    },
}

/// Interpretation and extent of an external ground table.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct TableMetadata {
    /// File format and version.
    pub format: &'static str,
    /// Number of frequency knots.
    pub rows: usize,
    /// Inclusive carrier limits in microhertz.
    pub range_uhz: [i64; 2],
}

// Serde structs normally also accept positional arrays. Require named
// properties so that the two electrical quantities cannot silently swap.
struct Object<T>(T);

impl<'de, T: Deserialize<'de>> Deserialize<'de> for Object<T> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        use serde::de::{MapAccess, Visitor, value::MapAccessDeserializer};
        struct Named<T>(std::marker::PhantomData<T>);
        impl<'de, T: Deserialize<'de>> Visitor<'de> for Named<T> {
            type Value = Object<T>;

            fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.write_str("a JSON object with named fields")
            }

            fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<Self::Value, A::Error> {
                T::deserialize(MapAccessDeserializer::new(map)).map(Object)
            }
        }
        deserializer.deserialize_map(Named(std::marker::PhantomData))
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TableFile {
    format: String,
    rows: Vec<Object<Row>>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Row {
    frequency: Frequency,
    epsilon_r: f64,
    sigma_s_m: f64,
}

impl ResolvedMaterial {
    fn read(path: &Path) -> Result<Self, ResolveError> {
        let error =
            |message: String| ResolveError(format!("ground table {}: {message}", path.display()));
        let path = std::path::absolute(path).map_err(|e| error(e.to_string()))?;
        let path = path
            .to_str()
            .ok_or_else(|| error("expected a UTF-8 path".into()))?;
        check_input(Path::new(path), "ground table")?;
        let bytes = std::fs::read(path).map_err(|e| error(e.to_string()))?;
        let Object(file): Object<TableFile> =
            serde_json::from_slice(&bytes).map_err(|e| error(e.to_string()))?;
        if file.format != GROUND_TABLE_FORMAT {
            return Err(error(format!("expected format {GROUND_TABLE_FORMAT}")));
        }
        let knots = file
            .rows
            .iter()
            .enumerate()
            .map(|(i, Object(row))| {
                GroundConstants::new(row.frequency.as_hz_f64(), row.epsilon_r, row.sigma_s_m)
                    .map_err(|e| error(format!("row {}: {e}", i + 1)))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let data = GroundTable::new(knots).map_err(|e| error(e.to_string()))?;
        let rows = file.rows.len();
        let metadata = TableMetadata {
            format: GROUND_TABLE_FORMAT,
            rows,
            range_uhz: [
                file.rows[0].0.frequency.as_micro_hz(),
                file.rows[rows - 1].0.frequency.as_micro_hz(),
            ],
        };
        Ok(Self::Table {
            path: path.to_owned(),
            byte_len: bytes.len() as u64,
            sha256: iqsim_contracts::sha256_hex(&bytes),
            metadata,
            data: Arc::new(data),
        })
    }

    /// Query at the emitted carrier. Check exact µHz bounds before conversion
    /// to f64 Hz, which can round a carrier just outside a THz endpoint onto it.
    pub fn at(&self, carrier_uhz: i64) -> Result<GroundConstants, ResolveError> {
        let [low, high] = match self {
            Self::Preset { .. } => [100_000_000_000_000, 1_000_000_000_000_000_000],
            Self::Table { metadata, .. } => metadata.range_uhz,
        };
        let f = Frequency::from_micro_hz(carrier_uhz);
        if !(low..=high).contains(&carrier_uhz) {
            return Err(ResolveError(format!(
                "ground material does not cover {f} (range {} to {})",
                Frequency::from_micro_hz(low),
                Frequency::from_micro_hz(high)
            )));
        }
        let hz = f.as_hz_f64();
        match self {
            Self::Table { data, .. } => data.at(hz),
            Self::Preset { preset } => match preset {
                GroundPresetSpec::DrySiltyLoam => GroundPreset::DrySiltyLoam,
                GroundPresetSpec::WetSiltyLoam => GroundPreset::WetSiltyLoam,
                GroundPresetSpec::PureWater => GroundPreset::PureWater,
                GroundPresetSpec::SeaWater => GroundPreset::SeaWater,
            }
            .at(hz),
        }
        .map_err(|e| ResolveError(e.to_string()))
    }
}

pub(crate) fn resolve_propagation(
    scenario: &Scenario,
    base: &Path,
) -> Result<Option<ResolvedPropagation>, Diagnostic> {
    let Some(settings) = &scenario.propagation else {
        return Ok(None);
    };
    let spec = settings.get_ref();
    if let Some(error) = spec.validate().into_iter().next() {
        return Err(error);
    }
    let reflection = if let Some(r) = &spec.reflection {
        let ground = if let Some(table) = &r.table {
            ResolvedMaterial::read(&base.join(table.path.get_ref())).map_err(|e| {
                Diagnostic::new(table.path.span(), e.0).with_help(
                    "supply a readable iqsim-ground/1 JSON file with increasing frequencies",
                )
            })?
        } else {
            ResolvedMaterial::Preset {
                preset: r.preset.as_ref().map(|p| *p.get_ref()).unwrap_or_default(),
            }
        };
        Some(ResolvedReflection {
            roughness_m: r.roughness.as_ref().map_or(0.0, |h| h.get_ref().meters()),
            ground,
        })
    } else {
        None
    };
    Ok(Some(ResolvedPropagation {
        k_factor: spec
            .k_factor
            .as_ref()
            .map_or(DEFAULT_K_FACTOR, |k| *k.get_ref()),
        reflection,
    }))
}

pub(crate) const VALIDATION_ONLY: &str =
    "[propagation] is available for validation only in this build. Omit it for free-space runs";

/// The normal lint path has no run plan and does not require a render duration.
pub(crate) fn lint_material(scenario: &Scenario, base: &Path) -> Vec<Diagnostic> {
    let settings = match resolve_propagation(scenario, base) {
        Ok(Some(p)) => p,
        Ok(None) => return vec![],
        Err(d) => return vec![d],
    };
    let Some(r) = settings.reflection else {
        return vec![];
    };
    let mut errors = Vec::new();
    for e in &scenario.emitters {
        let name = e.name.as_str();
        let frequency = match &e.mode_ac_transponder {
            None => Ok(e.frequency.get_ref().as_micro_hz()),
            Some(x) => crate::plan::transponder_carrier(
                scenario.seed,
                crate::plan::entity_id(name),
                e,
                x,
                name,
            )
            .map(|(nominal, _, offset)| nominal + offset),
        };
        if let Err(err) = frequency.and_then(|f| r.ground.at(f)) {
            errors.push(Diagnostic::new(e.frequency.span(), format!("emitter {name}: {err}"))
                .with_help("select a ground material covering the emitted carrier, including any transponder offset"));
        }
    }
    errors
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{RunPlan, offline::asset_registry, resolve};
    use serde_json::json;

    const MINIMAL: &str = include_str!("../../../examples/minimal.toml");

    #[test]
    fn propagation_is_opt_in_and_cannot_silently_render() {
        let get = |extra: &str| {
            let s = iqsim_scenario::parse(&format!("{MINIMAL}\n{extra}")).unwrap();
            resolve(&s, Path::new(".")).unwrap()
        };
        let off = get("");
        assert!(off.propagation.is_none());
        assert!(json!(off).get("propagation").is_none());
        RunPlan::new(off).unwrap();

        let direct = get("[propagation]");
        let p = direct.propagation.as_ref().unwrap();
        assert_eq!(p.k_factor, 4.0 / 3.0);
        assert!(p.reflection.is_none());
        assert_eq!(RunPlan::new(direct).unwrap_err().0, VALIDATION_ONLY);

        let default = get("[propagation.reflection]");
        assert_eq!(
            default,
            get("[propagation.reflection]\npreset='dry_silty_loam'\nroughness='0 m'")
        );
        assert!(asset_registry(&default).unwrap().records().is_empty());
        let p = default.propagation.unwrap();
        let r = p.reflection.unwrap();
        assert_eq!(r.roughness_m, 0.0);
        assert_eq!(
            json!(r.ground),
            json!({"model":"p527-6","preset":"dry_silty_loam"})
        );
        assert!(r.ground.at(1_000_000_000_000_000_001).is_err());
        assert!(r.ground.at(1_000_000_000_000_000_000).is_ok());

        for (name, preset) in [
            ("dry_silty_loam", GroundPreset::DrySiltyLoam),
            ("wet_silty_loam", GroundPreset::WetSiltyLoam),
            ("pure_water", GroundPreset::PureWater),
            ("sea_water", GroundPreset::SeaWater),
        ] {
            let s = get(&format!(
                "[propagation]\nk_factor=1.5\n[propagation.reflection]\npreset='{name}'\nroughness='1 ft'"
            ));
            let p = s.propagation.unwrap();
            assert_eq!(p.k_factor, 1.5);
            let r = p.reflection.unwrap();
            assert_eq!(r.roughness_m, 0.3048);
            assert_eq!(json!(r.ground)["preset"], name);
            assert_eq!(
                r.ground.at(1_090_000_000_000_000).unwrap(),
                preset.at(1.09e9).unwrap()
            );
        }
    }

    #[test]
    fn guard_precedes_open_and_rows_are_strict() {
        use std::fs;
        let path = std::env::temp_dir().join(format!("iqsim-ground-{}.json", std::process::id()));
        let blocked =
            crate::plan::with_input_guard(Arc::new(|_| Err("guard rejected".into())), || {
                ResolvedMaterial::read(&path)
            });
        assert!(blocked.unwrap_err().0.contains("guard rejected"));
        let valid = r#"{"format":"iqsim-ground/1","rows":[{"frequency":"1090 MHz","epsilon_r":4,"sigma_s_m":0.1}]}"#;
        for bad in [
            valid.replace("ground/1", "ground/2"),
            valid.replace("1090 MHz", "1090 m"),
            valid.replace("\"1090 MHz\"", "1090000000"),
            valid.replace(":4", ":0.5"),
            valid.replace(":0.1", ":-1"),
            valid.replace(":4", ":4,\"extra\":1"),
            valid.replace(":4", ":4,\"epsilon_r\":5"),
            valid.replace("\"rows\"", "\"extra\":0,\"rows\""),
            r#"{"format":"iqsim-ground/1","rows":[]}"#.into(),
            r#"["iqsim-ground/1",[{"frequency":"1090 MHz","epsilon_r":4,"sigma_s_m":0.1}]]"#.into(),
            r#"{"format":"iqsim-ground/1","rows":[["1090 MHz",4,0.1]]}"#.into(),
        ] {
            fs::write(&path, &bad).unwrap();
            assert!(ResolvedMaterial::read(&path).is_err(), "{bad}");
        }
        fs::write(&path, valid).unwrap();
        let ground = ResolvedMaterial::read(&path).unwrap();
        fs::remove_file(&path).unwrap();
        let f = 1_090_000_000_000_000;
        assert_eq!(ground.at(f).unwrap().epsilon_r(), 4.0);
        assert!(ground.at(f + 1).is_err());
        assert!(ground.at(f - 1).is_err());
    }
}
