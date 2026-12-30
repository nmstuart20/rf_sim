//! Physical atmosphere, independent broadcast parameters and verified IONEX assets.

use std::path::Path;
use std::sync::Arc;

use iqsim_geo::atmosphere::{
    P0_PA, R_AIR,
    delay::{AtmosphereModel, GPS_UTC_OFFSET_S},
    ionex::Ionex,
    ionosphere::{DELAY_M_HZ2_PER_TECU, Ionosphere, Klobuchar, MIN_CARRIER_UHZ},
    troposphere::{MEAN_GRAVITY_M_S2, Mapping, SurfaceWeather, Troposphere},
};
use iqsim_geo::{AltitudeModel, SPEED_OF_LIGHT_M_S};
use iqsim_scenario::{Diagnostic, Scenario, TroposphereMapping, TroposphereModel};
use serde::Serialize;

use crate::plan::{check_input, entity_id, transponder_carrier};

/// How far (ps) outside the IONEX maps a stream may sample: 1 s. The filter's group
/// delay, clock drift and a padded last block reach slightly past the run, where the
/// maps change by nothing that matters.
const COVERAGE_SLACK_PS: i128 = 1_000_000_000_000;

/// Resolved configuration and shared control-plane model.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedAtmosphere {
    /// GPST minus UTC in seconds at the scenario epoch.
    pub gps_utc_offset_s: i64,
    /// Non-dispersive delay.
    pub troposphere: Option<ResolvedTroposphere>,
    /// Dispersive delay.
    pub ionosphere: Option<ResolvedIonosphere>,
    /// Navigation message coefficients, independent of physical delays.
    pub broadcast: Option<ResolvedKlobuchar>,
    /// Parsed inputs and physical models shared by all links.
    #[serde(skip)]
    pub model: Arc<AtmosphereModel>,
}

impl ResolvedAtmosphere {
    /// Checks that the IONEX maps, if any, cover truth instants `first_ps..=last_ps`:
    /// a stream's acquisition instants, which a sampling clock can shift. Up to
    /// [`COVERAGE_SLACK_PS`] outside extends the edge interval.
    pub(crate) fn check_coverage(&self, first_ps: i64, last_ps: i64) -> Result<(), String> {
        let Some(ResolvedIonosphere::Ionex { metadata, .. }) = &self.ionosphere else {
            return Ok(());
        };
        let epoch_ps = |unix_s: i64| {
            i128::from(unix_s - self.model.epoch_unix_s) * 1_000_000_000_000
                - i128::from(self.model.epoch_nanos) * 1000
        };
        let (first, last) = (metadata.first_unix_s, metadata.last_unix_s);
        if i128::from(first_ps) + COVERAGE_SLACK_PS < epoch_ps(first)
            || i128::from(last_ps) - COVERAGE_SLACK_PS > epoch_ps(last)
        {
            return Err(format!(
                "IONEX maps ({first} to {last} UTC Unix seconds) do not cover the stream's \
                 acquisition instants, {first_ps} to {last_ps} ps from the epoch; supply maps \
                 that do, or reduce the receiver clock's offset"
            ));
        }
        Ok(())
    }
}

/// Neutral atmosphere settings with defaults filled in.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedTroposphere {
    /// Selected delay model.
    pub model: TroposphereModel,
    /// Elevation mapping for the closed form only.
    pub mapping: Option<TroposphereMapping>,
    /// Station measurements. Absent for the reference atmosphere.
    pub surface: Option<ResolvedSurface>,
}

/// Weather at the observing station.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedSurface {
    /// Station pressure in pascals.
    pub pressure_pa: f64,
    /// Absolute temperature in kelvin.
    pub temperature_k: f64,
    /// Humidity as a fraction.
    pub relative_humidity: f64,
    /// Height above mean sea level in metres.
    pub height_m: f64,
}

/// GPS Klobuchar parameters in ascending polynomial order.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct ResolvedKlobuchar {
    /// Amplitude coefficients.
    pub alpha: [f64; 4],
    /// Period coefficients.
    pub beta: [f64; 4],
}

impl From<&iqsim_scenario::KlobucharSpec> for ResolvedKlobuchar {
    fn from(k: &iqsim_scenario::KlobucharSpec) -> Self {
        Self {
            alpha: *k.alpha.get_ref(),
            beta: *k.beta.get_ref(),
        }
    }
}

/// Physical ionosphere model.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "model", rename_all = "snake_case")]
pub enum ResolvedIonosphere {
    /// GPS single-frequency model.
    Klobuchar(ResolvedKlobuchar),
    /// Single-shell TEC maps.
    Ionex {
        /// Absolute input path.
        path: String,
        /// Size of the parsed file.
        byte_len: u64,
        /// SHA-256 of the parsed bytes.
        sha256: String,
        /// File metadata, independent of any scenario override.
        metadata: IonexMetadata,
        /// Effective shell height in metres.
        shell_height_m: f64,
    },
}

/// Metadata bound to the IONEX asset in the registry.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct IonexMetadata {
    /// Versioned input format.
    pub format: &'static str,
    /// Number of TEC maps.
    pub maps: usize,
    /// First map time in UTC seconds since 1970.
    pub first_unix_s: i64,
    /// Last map time in UTC seconds since 1970.
    pub last_unix_s: i64,
    /// File's reference sphere radius in metres.
    pub base_radius_m: f64,
    /// File's nominal shell height in metres.
    pub shell_height_m: f64,
}

pub(crate) fn check_carrier(frequency: i64) -> Result<(), String> {
    if frequency < MIN_CARRIER_UHZ {
        return Err("the ionosphere requires an emitted carrier of at least 100 MHz".into());
    }
    Ok(())
}

fn check_emitters(scenario: &Scenario) -> Result<(), Diagnostic> {
    // Relay inputs are themselves emitters. Also check each relay's uplink tuning.
    for e in &scenario.emitters {
        let name = e.name.as_str();
        let error = |why: String| {
            Diagnostic::new(e.frequency.span(), format!("emitter {name}: {why}")).with_help(
                "use at least 100 MHz including any transponder offset or remove the ionosphere",
            )
        };
        let frequency = if let Some(x) = &e.mode_ac_transponder {
            let (nominal, _, offset) =
                transponder_carrier(scenario.seed, entity_id(name), e, x, name)
                    .map_err(|err| error(err.0))?;
            nominal + offset
        } else {
            e.frequency.get_ref().as_micro_hz()
        };
        check_carrier(frequency).map_err(error)?;
        if let Some(relay) = &e.relay {
            check_carrier(relay.center_frequency.as_micro_hz()).map_err(|why| {
                Diagnostic::new(e.name.span(), format!("relay {name} uplink: {why}")).with_help(
                    "set relay.center_frequency to at least 100 MHz or remove the ionosphere",
                )
            })?;
        }
    }
    Ok(())
}

fn resolve_ionosphere(
    s: &Scenario,
    base: &Path,
    spec: &iqsim_scenario::IonosphereSpec,
) -> Result<(ResolvedIonosphere, Ionosphere), Diagnostic> {
    check_emitters(s)?;
    if let Some(k) = &spec.klobuchar {
        let k = ResolvedKlobuchar::from(k);
        return Ok((
            ResolvedIonosphere::Klobuchar(k),
            Ionosphere::Klobuchar(Klobuchar {
                alpha: k.alpha,
                beta: k.beta,
            }),
        ));
    }
    let file = spec.ionex.as_ref().expect("validated ionosphere choice");
    let input = base.join(file.path.get_ref());
    let error = |why: String| {
        Diagnostic::new(
            file.path.span(),
            format!("IONEX {}: {why}", input.display()),
        )
        .with_help("supply a readable IONEX 1.0 or 1.1 single-shell file with global TEC maps")
    };
    let path = std::path::absolute(&input).map_err(|e| error(e.to_string()))?;
    check_input(&path, "IONEX").map_err(|e| error(e.0))?;
    let path = path
        .to_str()
        .ok_or_else(|| error("expected a UTF-8 path".into()))?;
    let text = std::fs::read_to_string(path).map_err(|e| error(e.to_string()))?;
    let maps = Arc::new(Ionex::parse(&text).map_err(|e| error(e.to_string()))?);
    let (first_unix_s, last_unix_s) = maps.span_unix_s();
    let epoch = s.epoch.unix_seconds();
    let duration = s
        .render
        .as_ref()
        .map_or(0, |r| r.duration.get_ref().get().as_ps());
    let end_ps = i128::from(s.epoch.nanosecond()) * 1000 + i128::from(duration);
    if epoch < first_unix_s || end_ps > i128::from(last_unix_s - epoch) * 1_000_000_000_000 {
        let message = format!(
            "IONEX maps ({first_unix_s} to {last_unix_s} UTC Unix seconds) do not cover the run"
        );
        return Err(Diagnostic::new(file.path.span(), message)
            .with_help("supply maps covering epoch through epoch + render.duration or move the run inside the map span"));
    }
    let shell_height_m = spec
        .shell_height
        .as_ref()
        .map_or(maps.shell_height_m(), |h| h.get_ref().meters());
    if !(200_000.0..=1_000_000.0).contains(&shell_height_m) {
        return Err(Diagnostic::new(
            file.path.span(),
            "IONEX shell height is outside 200 to 1000 km",
        )
        .with_help(
            "override atmosphere.ionosphere.shell_height with a value from 200 to 1000 km",
        ));
    }
    let metadata = IonexMetadata {
        format: "ionex/1",
        maps: maps.map_count(),
        first_unix_s,
        last_unix_s,
        base_radius_m: maps.base_radius_m(),
        shell_height_m: maps.shell_height_m(),
    };
    Ok((
        ResolvedIonosphere::Ionex {
            path: path.to_owned(),
            byte_len: text.len() as u64,
            sha256: iqsim_contracts::sha256_hex(text.as_bytes()),
            metadata,
            shell_height_m,
        },
        Ionosphere::Ionex {
            maps,
            shell_height_m,
        },
    ))
}

pub(crate) fn resolve_atmosphere(
    scenario: &Scenario,
    base: &Path,
    altitude: &AltitudeModel,
) -> Result<Option<ResolvedAtmosphere>, Diagnostic> {
    let Some(settings) = &scenario.atmosphere else {
        return Ok(None);
    };
    if let Some(d) = scenario.validate_atmosphere().into_iter().next() {
        return Err(d);
    }
    let a = settings.get_ref();
    let gps_utc_offset_s = a
        .gps_utc_offset
        .as_ref()
        .map_or(GPS_UTC_OFFSET_S, |v| *v.get_ref());
    let mut model = AtmosphereModel {
        geoid: altitude.geoid.clone(),
        epoch_unix_s: scenario.epoch.unix_seconds(),
        epoch_nanos: scenario.epoch.nanosecond(),
        gps_utc_s: gps_utc_offset_s,
        troposphere: None,
        ionosphere: None,
    };
    let troposphere = if let Some(t) = &a.troposphere {
        let surface = t.surface.as_ref().map(|w| ResolvedSurface {
            pressure_pa: w.pressure.get_ref().pascals(),
            temperature_k: w.temperature.get_ref().kelvin(),
            relative_humidity: *w.relative_humidity.get_ref(),
            height_m: w.height.as_ref().map_or(0., |h| h.get_ref().meters()),
        });
        let mut physical = match &surface {
            Some(w) => Troposphere::surface(SurfaceWeather {
                pressure_pa: w.pressure_pa,
                temperature_k: w.temperature_k,
                relative_humidity: w.relative_humidity,
                height_m: w.height_m,
            }),
            None => Troposphere::reference(altitude.atmosphere.pressure_offset_pa()),
        }
        .map_err(|e| {
            Diagnostic::new(settings.span(), e.to_string())
                .with_help("check surface weather and world.pressure_offset")
        })?;
        let mapping = (t.model == TroposphereModel::Saastamoinen)
            .then(|| t.mapping.as_ref().map(|m| *m.get_ref()).unwrap_or_default());
        if let Some(m) = mapping {
            physical = physical.with_closed_form(match m {
                TroposphereMapping::Niell => Mapping::Niell,
                TroposphereMapping::Cosecant => Mapping::Cosecant,
            });
        }
        model.troposphere = Some(physical);
        Some(ResolvedTroposphere {
            model: t.model,
            mapping,
            surface,
        })
    } else {
        None
    };
    let ionosphere = if let Some(i) = &a.ionosphere {
        let (record, physical) = resolve_ionosphere(scenario, base, i.get_ref())?;
        model.ionosphere = Some(physical);
        Some(record)
    } else {
        None
    };
    Ok(Some(ResolvedAtmosphere {
        gps_utc_offset_s,
        troposphere,
        ionosphere,
        broadcast: a
            .broadcast
            .as_ref()
            .map(|b| ResolvedKlobuchar::from(&b.klobuchar)),
        model: Arc::new(model),
    }))
}

/// Lint needs the map bytes and weather but never evaluates a path or opens a geoid.
pub(crate) fn lint_atmosphere(s: &Scenario, base: &Path) -> Vec<Diagnostic> {
    let Some(settings) = &s.atmosphere else {
        return vec![];
    };
    let a = settings.get_ref();
    let resolved = match resolve_atmosphere(s, base, &AltitudeModel::default()) {
        Ok(Some(r)) => r,
        Ok(None) => return vec![],
        Err(d) => return vec![d],
    };
    let mut out = Vec::new();
    if let Some(w) = resolved
        .troposphere
        .as_ref()
        .and_then(|t| t.surface.as_ref())
        && let Some(p) = &s.world.pressure_offset
    {
        let scale = R_AIR * w.temperature_k / MEAN_GRAVITY_M_S2;
        let sea = w.pressure_pa * libm::exp(w.height_m / scale);
        if (sea - P0_PA - p.get_ref().pascals()).abs() > 1000. {
            let message = format!(
                "surface pressure reduced to sea level ({:.2} hPa) differs from the world setting ({:.2} hPa) by more than 10 hPa",
                sea / 100.,
                (P0_PA + p.get_ref().pascals()) / 100.
            );
            out.push(Diagnostic::warning(p.span(), message)
                .with_help("check station pressure and height or adjust world.pressure_offset to match sea-level pressure"));
        }
    }
    if resolved.ionosphere.is_none() {
        return out;
    }
    if let Some(ResolvedIonosphere::Ionex {
        metadata,
        shell_height_m,
        ..
    }) = &resolved.ionosphere
        && *shell_height_m != metadata.shell_height_m
        && let Some(h) = a
            .ionosphere
            .as_ref()
            .and_then(|i| i.get_ref().shell_height.as_ref())
    {
        out.push(
            Diagnostic::warning(
                h.span(),
                format!(
                    "shell_height differs from the IONEX file's {} m",
                    metadata.shell_height_m
                ),
            )
            .with_help(
                "omit shell_height to use the file value or confirm the override is intentional",
            ),
        );
    }
    let channels = s
        .receivers
        .iter()
        .flat_map(|r| &r.channels)
        .map(|c| (&c.name, &c.center_frequency, &c.bandwidth));
    let ports = s
        .antenna_ports
        .iter()
        .map(|p| (&p.name, &p.center_frequency, &p.bandwidth));
    for (name, center, bandwidth) in channels.chain(ports) {
        let f = center.get_ref().as_hz_f64();
        let edge = bandwidth.get_ref().as_hz_f64() / 2.;
        let dispersion = core::f64::consts::TAU * DELAY_M_HZ2_PER_TECU * 280.
            / (SPEED_OF_LIGHT_M_S * f * f * f)
            * edge
            * edge;
        if dispersion > 0.1 {
            let message = format!(
                "{}: neglected in-band ionospheric dispersion exceeds 0.1 rad at the band edge for 280 TECU ({dispersion:.3} rad)",
                name.as_str()
            );
            out.push(Diagnostic::warning(bandwidth.span(), message).with_help(
                "reduce bandwidth or use a higher center_frequency to limit dispersion error",
            ));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{dry_run::lint_advisories, resolve};
    use iqsim_scenario::parse;
    use serde_json::json;

    const BASE: &str = include_str!("../../../examples/minimal.toml");
    const MAP: &str = "[atmosphere.ionosphere]\nionex={path='synthetic.ionex'}";
    const K: &str = "[atmosphere.ionosphere]\nklobuchar={alpha=[1e-8,0,0,0],beta=[1e5,0,0,0]}";
    const DATA: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../iqsim-geo/tests/data");

    #[test]
    fn opt_in_and_resolved_world() {
        let base = Path::new(".");
        let off = resolve(&parse(BASE).unwrap(), base).unwrap();
        assert!(off.atmosphere.is_none() && json!(off).get("atmosphere").is_none());
        let source = format!(
            "{BASE}\n[world]\npressure_offset='15 hPa'\n[atmosphere.troposphere]\nmodel='saastamoinen'\n{K}"
        );
        let s = parse(&source).unwrap();
        let r = resolve(&s, base).unwrap();
        let a = r.atmosphere.unwrap();
        assert_eq!(a.gps_utc_offset_s, 18);
        assert_eq!(
            a.model.troposphere,
            Some(
                Troposphere::reference(1500.)
                    .unwrap()
                    .with_closed_form(Mapping::Niell)
            )
        );
        assert_eq!(json!(a)["troposphere"]["mapping"], "niell");
        assert_eq!(json!(a)["ionosphere"]["model"], "klobuchar");
        assert!(json!(a).get("model").is_none());
        let mut altitude = r.altitude;
        let mut pgm = b"P5\n# Offset 1\n# Scale 1\n4 3\n65535\n".to_vec();
        pgm.extend([0; 24]);
        altitude.geoid =
            iqsim_geo::Geoid::Grid(iqsim_geo::GeoidGrid::from_pgm_bytes(&pgm).unwrap());
        let a = resolve_atmosphere(&s, base, &altitude).unwrap().unwrap();
        assert_eq!(a.model.geoid, altitude.geoid);
    }

    #[test]
    fn guarded_maps_drive_the_resolved_delay_model() {
        use iqsim_geo::{Ecef, Vec3, atmosphere::troposphere::RayEnd};
        let dir = Path::new(DATA);
        let s = parse(&format!("{BASE}\n{MAP}")).unwrap();
        let blocked =
            crate::plan::with_input_guard(Arc::new(|_| Err("guard rejected".into())), || {
                lint_atmosphere(&s, dir)
            });
        assert!(blocked[0].message.contains("guard rejected"));

        let a = resolve(&s, dir).unwrap().atmosphere.unwrap();
        let end = |x| RayEnd {
            position: Ecef::new(x, 0., 0.),
            velocity: Vec3::ZERO,
        };
        let t = iqsim_core::AcqInstant::from_truth_time(iqsim_core::TruthTime::EPOCH);
        // A radial path at (0°, 0°) encounters 29 TECU at the first epoch.
        let excess = a
            .model
            .excess(end(6_378_137.), end(7_000_000.), 1_575_420_000., t)
            .unwrap();
        assert!((excess.slant_tec - 29.).abs() < 1e-10);
        assert!((excess.ionosphere_s * SPEED_OF_LIGHT_M_S - 4.708_800_978).abs() < 0.001);
        assert!(excess.ionosphere_rate.is_finite());
    }

    #[test]
    fn coverage_includes_fractional_epoch_and_last_picosecond() {
        let dir = Path::new(DATA);
        let source = format!("{BASE}\n{MAP}");
        let s = parse(&source).unwrap();
        let r = resolve(&s, dir).unwrap();
        let a = r.atmosphere.unwrap();
        let Some(ResolvedIonosphere::Ionex {
            path,
            metadata,
            shell_height_m,
            ..
        }) = a.ionosphere
        else {
            panic!()
        };
        assert!(Path::new(&path).is_absolute());
        assert_eq!(metadata.maps, 3);
        assert_eq!(shell_height_m, 450_000.);
        let end = source.replace("00:00:00Z", "01:59:59.990Z");
        assert!(resolve(&parse(&end).unwrap(), dir).is_ok());
        for src in [
            end.replace("10 ms", "10000000001 ps"),
            end.replace(".990Z", ".990000001Z"),
            source.replace("2026-01-01", "2025-12-31"),
        ] {
            let s = parse(&src).unwrap();
            assert!(resolve(&s, dir).unwrap_err().0.contains("do not cover"));
            let d = lint_advisories(&s, dir, src.len(), false).unwrap();
            assert!(d.iter().any(|d| d.is_error()
                && d.message.contains("do not cover")
                && d.help.is_some()
                && d.span.is_some()));
        }
    }

    /// A sampling clock can move a stream outside maps that cover the run itself.
    #[test]
    fn coverage_follows_the_sampling_clock() {
        let dir = Path::new(DATA);
        for (offset, ok) in [
            ("0 s", true),
            ("-500 ms", true),
            ("-300 s", false),
            ("7100 s", true),
            ("7300 s", false),
        ] {
            let source = format!("{BASE}\n{MAP}").replacen(
                "\n[[receivers.channels]]",
                &format!("clock = {{ offset = \"{offset}\" }}\n\n[[receivers.channels]]"),
                1,
            );
            let r = resolve(&parse(&source).unwrap(), dir).unwrap();
            let plan = crate::RunPlan::new(r);
            assert_eq!(plan.is_ok(), ok, "{offset}");
            if let Err(e) = plan {
                assert!(e.0.contains("do not cover the stream"), "{}", e.0);
            }
        }
    }

    #[test]
    fn carriers_and_relay_legs() {
        let sat = include_str!("../../../examples/satellite.toml");
        let dir = Path::new(".");
        for bad in [
            BASE.replacen(
                "frequency = \"1090 MHz",
                "frequency = \"99.999999999999 MHz",
                1,
            ),
            sat.replace("1200 MHz", "99 MHz"),
            sat.replace("1500 MHz", "99 MHz"),
            sat.replace("1500.020 MHz", "99 MHz"),
        ] {
            let source = format!("{bad}\n[atmosphere]\ngps_utc_offset=13\n{K}");
            let s = parse(&source).unwrap();
            assert!(resolve(&s, dir).unwrap_err().0.contains("100 MHz"));
            assert!(
                lint_atmosphere(&s, dir)
                    .iter()
                    .any(|d| d.is_error() && d.message.contains("100 MHz"))
            );
        }
        assert!(check_carrier(MIN_CARRIER_UHZ).is_ok());
        let source = format!("{BASE}\n{}", K.replace("ionosphere", "broadcast"))
            .replace("1090 MHz", "90 MHz");
        let a = resolve(&parse(&source).unwrap(), dir)
            .unwrap()
            .atmosphere
            .unwrap();
        assert!(a.model.ionosphere.is_none() && a.broadcast.is_some());
    }

    #[test]
    fn advisories_have_help_and_spans() {
        let source = format!(
            "{BASE}
[world]
pressure_offset='0 Pa'
[atmosphere.troposphere.surface]
pressure='1013.25 hPa'
temperature='12 degC'
relative_humidity=0.6
height='120 m'
{MAP}
shell_height='350 km'"
        )
        .replace("1090 MHz", "150 MHz");
        let d = lint_advisories(
            &parse(&source).unwrap(),
            Path::new(DATA),
            source.len(),
            false,
        )
        .unwrap();
        for (key, n) in [("dispersion", 2), ("sea level", 1), ("shell_height", 1)] {
            assert_eq!(
                d.iter()
                    .filter(|d| !d.is_error()
                        && d.message.contains(key)
                        && d.span.is_some()
                        && d.help.is_some())
                    .count(),
                n,
                "{d:?}"
            );
        }
    }
}
