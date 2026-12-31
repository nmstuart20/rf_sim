//! Antenna, mount and airframe resolution (prompt 10, contracts §15).
//!
//! - `[[antennas]]` resolve to [`ResolvedAntenna`] (kind and parameters in SI units;
//!   a `grid` antenna reads its pattern file once, and records its path, length and
//!   SHA-256 so a changed file changes the resolved hash). The built-in `isotropic` is
//!   implicit.
//! - Each platform's mounts resolve to [`ResolvedMount`] (antenna name, lever arm,
//!   orientation), its airframe to [`ResolvedAirframe`] (inline, or read from a TOML
//!   file whose identity is recorded the same way).
//! - [`MountPlan`] is a mount ready to render: the antenna (patterns are built per link
//!   at the emitter's carrier, because physical sizes scale with the wavelength), the
//!   orientation, the lever arm and the airframe.
//!
//! Pattern grids and airframe files are registered as manifest assets
//! (`antenna_pattern`, `airframe`) by the offline runner.

use std::collections::BTreeMap;
use std::path::Path;
use std::sync::Arc;

use iqsim_antenna::link::{Installation, Scan};
use iqsim_antenna::{
    Airframe, Array, C64, Cylinder, Dipole, Dish, Isoflux, Isotropic, Monopole, Patch, Pattern,
    PatternGrid, Plate, Polarization, SsrAntenna, SsrChannel, SsrParams,
};
use iqsim_geo::{Quat, SPEED_OF_LIGHT_M_S, Vec3};
use iqsim_scenario::{
    AirframeSpec, AntennaKind, AntennaSpec, BUILTIN_ISOTROPIC, PolarizationSpec, Scenario,
    SsrChannelSpec,
};
use serde::Serialize;
use sha2::{Digest, Sha256};

use crate::plan::ResolveError;

fn err<T>(m: impl Into<String>) -> Result<T, ResolveError> {
    Err(ResolveError(m.into()))
}

/// A file's identity: absolute path, length and SHA-256.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct FileIdentity {
    /// Absolute path it was read from.
    pub path: String,
    /// Length, bytes.
    pub byte_len: u64,
    /// SHA-256, hex.
    pub sha256: String,
}

fn read_file(base: &Path, rel: &str, owner: &str) -> Result<(Vec<u8>, FileIdentity), ResolveError> {
    let rel = Path::new(rel);
    let path = if rel.is_absolute() {
        rel.to_path_buf()
    } else {
        base.join(rel)
    };
    crate::plan::check_input(&path, owner)?;
    let bytes = std::fs::read(&path)
        .map_err(|e| ResolveError(format!("{owner}: {}: {e}", path.display())))?;
    let id = FileIdentity {
        path: std::path::absolute(&path)
            .unwrap_or(path)
            .display()
            .to_string(),
        byte_len: bytes.len() as u64,
        sha256: hex::encode(Sha256::digest(&bytes)),
    };
    Ok((bytes, id))
}

/// One array element, resolved.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedArrayElement {
    /// Position in the antenna frame, m.
    pub position_m: [f64; 3],
    /// Weight magnitude, dB.
    pub gain_db: f64,
    /// Weight phase, degrees.
    pub phase_deg: f64,
}

/// An antenna model with SI parameters (contracts §15.3).
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ResolvedAntennaModel {
    /// Isotropic, polarization-agnostic.
    Isotropic,
    /// Short dipole along antenna z.
    ShortDipole,
    /// Half-wave dipole along antenna z.
    HalfWaveDipole,
    /// Monopole along antenna z.
    Monopole {
        /// Height, m.
        height_m: f64,
        /// Ground-plane radius, m (absent: infinite).
        ground_radius_m: Option<f64>,
    },
    /// Quarter-wave blade along antenna z.
    Blade {
        /// Ground-plane radius, m (absent: infinite).
        ground_radius_m: Option<f64>,
    },
    /// SSR large vertical aperture.
    Ssr {
        /// Azimuth 3 dB beamwidth, degrees.
        beamwidth_deg: f64,
        /// Elevation of the peak, degrees.
        elevation_peak_deg: f64,
        /// Lower elevation cutoff, degrees.
        elevation_cutoff_deg: f64,
        /// Control level toward boresight, dB.
        control_fill_db: f64,
        /// `sum`, `difference` or `control`.
        channel: String,
    },
    /// Dish (uniform circular aperture).
    Dish {
        /// Diameter, m.
        diameter_m: f64,
        /// Aperture efficiency.
        efficiency: f64,
        /// `vertical`, `horizontal`, `rhcp` or `lhcp`.
        polarization: String,
    },
    /// Patch, cos^q θ.
    Patch {
        /// Exponent q.
        exponent: f64,
        /// `vertical`, `horizontal`, `rhcp` or `lhcp`.
        polarization: String,
    },
    /// Navigation satellite: equal received power over the Earth's disc (contracts §33.6).
    Isoflux {
        /// Gain at the edge of the disc, dBi.
        peak_gain_dbi: f64,
        /// `vertical`, `horizontal`, `rhcp` or `lhcp`.
        polarization: String,
    },
    /// Element × array factor.
    Array {
        /// The element.
        element: Box<ResolvedAntennaModel>,
        /// Elements.
        elements: Vec<ResolvedArrayElement>,
    },
    /// A pattern grid file.
    Grid {
        /// The file.
        file: FileIdentity,
    },
}

impl ResolvedAntennaModel {
    /// Applies `f` to the path of the pattern grid file, if any (also an array's element).
    pub(crate) fn map_input_paths(&mut self, f: &mut dyn FnMut(&str) -> String) {
        match self {
            Self::Grid { file } => file.path = f(&file.path),
            Self::Array { element, .. } => element.map_input_paths(f),
            _ => {}
        }
    }
}

/// A named antenna.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedAntenna {
    /// Name.
    pub name: String,
    /// Model.
    pub model: ResolvedAntennaModel,
}

/// A resolved mount.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedMount {
    /// Name.
    pub name: String,
    /// Antenna name (`isotropic` or an `[[antennas]]` entry).
    pub antenna: String,
    /// Lever arm, body m.
    pub lever_arm_m: [f64; 3],
    /// Orientation (yaw, pitch, roll), degrees.
    pub orientation_deg: [f64; 3],
}

/// A resolved airframe cylinder.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedCylinder {
    /// Front axis point, body m.
    pub front_m: [f64; 3],
    /// Back axis point, body m.
    pub back_m: [f64; 3],
    /// Radius, m.
    pub radius_m: f64,
}

/// A resolved airframe.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedAirframe {
    /// The file it was read from, if not inline.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub file: Option<FileIdentity>,
    /// Cylinders (the fuselage).
    pub cylinders: Vec<ResolvedCylinder>,
    /// Plates: corners, body m.
    pub plates: Vec<Vec<[f64; 3]>>,
    /// Shadow loss of a blocked ray, dB.
    pub shadow_loss_db: f64,
}

/// Loaded pattern grids by file SHA-256 (content-addressed). Equality compares the
/// keys, which are the content.
#[derive(Clone, Debug, Default)]
pub struct Grids(pub BTreeMap<String, Arc<PatternGrid>>);

impl PartialEq for Grids {
    fn eq(&self, other: &Self) -> bool {
        self.0.keys().eq(other.0.keys())
    }
}

fn polarization_name(p: Option<PolarizationSpec>) -> String {
    match p.unwrap_or(PolarizationSpec::Vertical) {
        PolarizationSpec::Vertical => "vertical",
        PolarizationSpec::Horizontal => "horizontal",
        PolarizationSpec::Rhcp => "rhcp",
        PolarizationSpec::Lhcp => "lhcp",
    }
    .to_owned()
}

fn model_of(
    a: &AntennaSpec,
    all: &[AntennaSpec],
    base: &Path,
    grids: &mut Grids,
) -> Result<ResolvedAntennaModel, ResolveError> {
    let owner = format!("antenna \"{}\"", a.name.as_str());
    macro_rules! m {
        ($d:expr) => {
            $d.as_ref().map(|d| d.get_ref().meters())
        };
    }
    Ok(match a.kind {
        AntennaKind::Isotropic => ResolvedAntennaModel::Isotropic,
        AntennaKind::ShortDipole => ResolvedAntennaModel::ShortDipole,
        AntennaKind::HalfWaveDipole => ResolvedAntennaModel::HalfWaveDipole,
        AntennaKind::Monopole => ResolvedAntennaModel::Monopole {
            height_m: m!(a.height)
                .ok_or_else(|| ResolveError(format!("{owner}: height missing")))?,
            ground_radius_m: m!(a.ground_radius),
        },
        AntennaKind::Blade => ResolvedAntennaModel::Blade {
            ground_radius_m: m!(a.ground_radius),
        },
        AntennaKind::Ssr => ResolvedAntennaModel::Ssr {
            beamwidth_deg: a
                .beamwidth
                .as_ref()
                .ok_or_else(|| ResolveError(format!("{owner}: beamwidth missing")))?
                .get_ref()
                .degrees(),
            elevation_peak_deg: a
                .elevation_peak
                .as_ref()
                .map_or(3.0, |e| e.get_ref().degrees()),
            elevation_cutoff_deg: a
                .elevation_cutoff
                .as_ref()
                .map_or(-5.0, |e| e.get_ref().degrees()),
            control_fill_db: a.control_fill.as_ref().map_or(-15.0, |g| g.get_ref().db()),
            channel: match a.channel.unwrap_or(SsrChannelSpec::Sum) {
                SsrChannelSpec::Sum => "sum",
                SsrChannelSpec::Difference => "difference",
                SsrChannelSpec::Control => "control",
            }
            .to_owned(),
        },
        AntennaKind::Dish => ResolvedAntennaModel::Dish {
            diameter_m: m!(a.diameter)
                .ok_or_else(|| ResolveError(format!("{owner}: diameter missing")))?,
            efficiency: a.efficiency.as_ref().map_or(0.6, |e| *e.get_ref()),
            polarization: polarization_name(a.polarization),
        },
        AntennaKind::Patch => ResolvedAntennaModel::Patch {
            exponent: a.exponent.as_ref().map_or(2.0, |e| *e.get_ref()),
            polarization: polarization_name(a.polarization),
        },
        AntennaKind::Array => {
            let element = a
                .element
                .as_ref()
                .ok_or_else(|| ResolveError(format!("{owner}: element missing")))?;
            let element = if element.as_str() == BUILTIN_ISOTROPIC {
                ResolvedAntennaModel::Isotropic
            } else {
                let spec = all
                    .iter()
                    .find(|x| x.name.as_str() == element.as_str())
                    .ok_or_else(|| {
                        ResolveError(format!("{owner}: unknown element \"{}\"", element.as_str()))
                    })?;
                if spec.kind == AntennaKind::Array {
                    return err(format!("{owner}: an array element cannot be an array"));
                }
                model_of(spec, all, base, grids)?
            };
            ResolvedAntennaModel::Array {
                element: Box::new(element),
                elements: a
                    .elements
                    .iter()
                    .map(|e| {
                        let e = e.get_ref();
                        ResolvedArrayElement {
                            position_m: [e.x, e.y, e.z].map(|c| c.map_or(0.0, |d| d.meters())),
                            gain_db: e.gain.map_or(0.0, |g| g.db()),
                            phase_deg: e.phase.map_or(0.0, |p| p.degrees()),
                        }
                    })
                    .collect(),
            }
        }
        AntennaKind::Grid => {
            let rel = a
                .path
                .as_ref()
                .ok_or_else(|| ResolveError(format!("{owner}: path missing")))?;
            let (bytes, file) = read_file(base, rel.get_ref(), &owner)?;
            let text = std::str::from_utf8(&bytes)
                .map_err(|_| ResolveError(format!("{owner}: {}: not UTF-8 text", file.path)))?;
            let grid = PatternGrid::parse(text)
                .map_err(|e| ResolveError(format!("{owner}: {}: {e}", file.path)))?;
            grids.0.insert(file.sha256.clone(), Arc::new(grid));
            ResolvedAntennaModel::Grid { file }
        }
    })
}

/// Resolves every `[[antennas]]` entry, in file order.
pub fn resolve_antennas(
    scenario: &Scenario,
    base: &Path,
) -> Result<(Vec<ResolvedAntenna>, Grids), ResolveError> {
    let mut grids = Grids::default();
    let mut out = Vec::new();
    for a in &scenario.antennas {
        out.push(ResolvedAntenna {
            name: a.name.as_str().to_owned(),
            model: model_of(a, &scenario.antennas, base, &mut grids)?,
        });
    }
    Ok((out, grids))
}

/// Resolves a platform's mounts.
pub fn resolve_mounts(p: &iqsim_scenario::Platform) -> Vec<ResolvedMount> {
    p.mounts
        .iter()
        .map(|m| {
            let o = m.orientation.as_ref().map(|o| o.get_ref());
            let deg = |a: Option<iqsim_units::Angle>| a.map_or(0.0, |a| a.degrees());
            ResolvedMount {
                name: m.name.as_str().to_owned(),
                antenna: m.antenna.as_str().to_owned(),
                lever_arm_m: m
                    .lever_arm
                    .as_ref()
                    .map_or([0.0; 3], |l| l.get_ref().meters()),
                orientation_deg: o.map_or([0.0; 3], |o| [deg(o.yaw), deg(o.pitch), deg(o.roll)]),
            }
        })
        .collect()
}

fn airframe_of(spec: &AirframeSpec, file: Option<FileIdentity>) -> ResolvedAirframe {
    ResolvedAirframe {
        file,
        cylinders: spec
            .fuselage
            .iter()
            .map(|f| {
                let f = f.get_ref();
                ResolvedCylinder {
                    front_m: f.front.meters(),
                    back_m: f.back.meters(),
                    radius_m: f.radius.meters(),
                }
            })
            .collect(),
        plates: spec
            .plates
            .iter()
            .map(|p| p.get_ref().corners.iter().map(|c| c.meters()).collect())
            .collect(),
        shadow_loss_db: spec
            .shadow_loss
            .as_ref()
            .map_or(Airframe::DEFAULT_SHADOW_LOSS_DB, |g| g.get_ref().db()),
    }
}

/// Resolves a platform's airframe (reading its file, if it names one).
pub fn resolve_airframe(
    p: &iqsim_scenario::Platform,
    base: &Path,
) -> Result<Option<ResolvedAirframe>, ResolveError> {
    let Some(spec) = &p.airframe else {
        return Ok(None);
    };
    let owner = format!("platform \"{}\": airframe", p.name.as_str());
    let spec = spec.get_ref();
    let resolved = match &spec.path {
        None => airframe_of(spec, None),
        Some(rel) => {
            let (bytes, file) = read_file(base, rel.get_ref(), &owner)?;
            let text = std::str::from_utf8(&bytes)
                .map_err(|_| ResolveError(format!("{owner}: {}: not UTF-8 text", file.path)))?;
            let parsed = iqsim_scenario::parse_airframe(text).map_err(|d| {
                ResolveError(format!(
                    "{owner}: {}: {}",
                    file.path,
                    d.render(&file.path, text)
                ))
            })?;
            if let Some(d) = iqsim_scenario::validate_airframe_file(&parsed).first() {
                return err(format!(
                    "{owner}: {}: {}",
                    file.path,
                    d.render(&file.path, text)
                ));
            }
            airframe_of(&parsed, Some(file))
        }
    };
    // Build it once so a degenerate plate fails at resolution.
    build_airframe(&resolved).map_err(|e| ResolveError(format!("{owner}: {e}")))?;
    Ok(Some(resolved))
}

/// The blockage model of a resolved airframe.
pub fn build_airframe(a: &ResolvedAirframe) -> Result<Airframe, String> {
    let v = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
    let cylinders = a
        .cylinders
        .iter()
        .map(|c| Cylinder {
            start: v(c.front_m),
            end: v(c.back_m),
            radius_m: c.radius_m,
        })
        .collect();
    let plates = a
        .plates
        .iter()
        .map(|p| Plate::new(p.iter().copied().map(v).collect()).map_err(|e| e.to_string()))
        .collect::<Result<Vec<_>, _>>()?;
    Airframe::new(cylinders, plates, a.shadow_loss_db).map_err(|e| e.to_string())
}

fn polarization(name: &str) -> Polarization {
    match name {
        "horizontal" => Polarization::Linear {
            reference: Vec3::new(0.0, 1.0, 0.0),
        },
        "rhcp" => Polarization::Rhcp,
        "lhcp" => Polarization::Lhcp,
        _ => Polarization::Linear {
            reference: Vec3::new(1.0, 0.0, 0.0),
        },
    }
}

/// The pattern of `model` at `carrier_hz` (physical sizes become wavelengths there).
pub fn build_pattern(
    model: &ResolvedAntennaModel,
    name: &str,
    grids: &Grids,
    carrier_hz: f64,
) -> Result<Arc<dyn Pattern>, String> {
    let lambda = SPEED_OF_LIGHT_M_S / carrier_hz;
    let e = |x: iqsim_antenna::PatternError| x.to_string();
    Ok(match model {
        ResolvedAntennaModel::Isotropic => Arc::new(Isotropic),
        ResolvedAntennaModel::ShortDipole => Arc::new(Dipole::short().map_err(e)?),
        ResolvedAntennaModel::HalfWaveDipole => Arc::new(Dipole::half_wave().map_err(e)?),
        ResolvedAntennaModel::Monopole {
            height_m,
            ground_radius_m,
        } => {
            let h = height_m / lambda;
            if !(h > 0.0 && h <= 0.5) {
                return Err(format!(
                    "monopole height {height_m} m is {h} wavelengths at {carrier_hz} Hz; it must be in (0, 0.5]"
                ));
            }
            Arc::new(Monopole::new(h, ground_radius_m.map(|r| r / lambda)).map_err(e)?)
        }
        ResolvedAntennaModel::Blade { ground_radius_m } => {
            Arc::new(Monopole::blade(ground_radius_m.map(|r| r / lambda)).map_err(e)?)
        }
        ResolvedAntennaModel::Ssr {
            beamwidth_deg,
            elevation_peak_deg,
            elevation_cutoff_deg,
            control_fill_db,
            channel,
        } => Arc::new(
            SsrAntenna::new(SsrParams {
                az_beamwidth_deg: *beamwidth_deg,
                el_peak_deg: *elevation_peak_deg,
                el_cutoff_deg: *elevation_cutoff_deg,
                control_fill_db: *control_fill_db,
                channel: match channel.as_str() {
                    "difference" => SsrChannel::Difference,
                    "control" => SsrChannel::Control,
                    _ => SsrChannel::Sum,
                },
            })
            .map_err(e)?,
        ),
        ResolvedAntennaModel::Dish {
            diameter_m,
            efficiency,
            polarization: p,
        } => Arc::new(Dish::new(diameter_m / lambda, *efficiency, polarization(p)).map_err(e)?),
        ResolvedAntennaModel::Patch {
            exponent,
            polarization: p,
        } => Arc::new(Patch::new(*exponent, polarization(p)).map_err(e)?),
        ResolvedAntennaModel::Isoflux {
            peak_gain_dbi,
            polarization: p,
        } => Arc::new(Isoflux::new(libm::exp10(peak_gain_dbi / 10.0), polarization(p)).map_err(e)?),
        ResolvedAntennaModel::Array { element, elements } => {
            let el = build_pattern(element, name, grids, carrier_hz)?;
            let positions = elements
                .iter()
                .map(|x| {
                    Vec3::new(x.position_m[0], x.position_m[1], x.position_m[2]) * (1.0 / lambda)
                })
                .collect();
            let weights = elements
                .iter()
                .map(|x| C64::from_polar(libm::exp10(x.gain_db / 20.0), x.phase_deg.to_radians()))
                .collect();
            Arc::new(Array::new(el, positions, weights).map_err(e)?)
        }
        ResolvedAntennaModel::Grid { file } => {
            let g = grids.0.get(&file.sha256).ok_or_else(|| {
                format!(
                    "antenna \"{name}\": its pattern grid {} is not loaded",
                    file.path
                )
            })?;
            Arc::clone(g) as Arc<dyn Pattern>
        }
    })
}

/// A mount ready to render.
#[derive(Clone, Debug)]
pub struct MountPlan {
    /// Antenna name (`isotropic` for the built-in).
    pub antenna: String,
    /// The antenna model (patterns are built per carrier).
    pub model: ResolvedAntennaModel,
    /// Loaded pattern grids.
    pub grids: Grids,
    /// Phase centre, body m.
    pub lever_arm_body_m: Vec3,
    /// Antenna → body.
    pub q_body_ant: Quat,
    /// The platform's airframe.
    pub airframe: Option<Arc<Airframe>>,
    /// A mechanical azimuth scan (an SSR interrogator's antenna, contracts §17.2).
    pub scan: Option<Scan>,
}

impl MountPlan {
    /// The platform origin with an isotropic antenna and no airframe (also an unnamed
    /// mount).
    pub fn origin() -> Self {
        Self {
            antenna: BUILTIN_ISOTROPIC.to_owned(),
            model: ResolvedAntennaModel::Isotropic,
            grids: Grids::default(),
            lever_arm_body_m: Vec3::ZERO,
            q_body_ant: Quat::IDENTITY,
            airframe: None,
            scan: None,
        }
    }

    /// Whether this is [`MountPlan::origin`] (no lever arm, isotropic, no airframe,
    /// no scan).
    pub fn is_origin(&self) -> bool {
        self.model == ResolvedAntennaModel::Isotropic
            && self.lever_arm_body_m == Vec3::ZERO
            && self.airframe.is_none()
            && self.scan.is_none()
    }

    /// The installation at `carrier_hz`.
    pub fn installation(&self, carrier_hz: f64) -> Result<Installation, String> {
        Ok(Installation {
            pattern: build_pattern(&self.model, &self.antenna, &self.grids, carrier_hz)
                .map_err(|e| format!("antenna \"{}\": {e}", self.antenna))?,
            q_body_ant: self.q_body_ant,
            lever_arm_body_m: self.lever_arm_body_m,
            airframe: self.airframe.clone(),
            scan: self.scan,
        })
    }
}

/// The model of antenna `name` (the built-in isotropic or an `[[antennas]]` entry).
pub fn antenna_model(
    antennas: &[ResolvedAntenna],
    name: &str,
) -> Result<ResolvedAntennaModel, ResolveError> {
    if name == BUILTIN_ISOTROPIC {
        return Ok(ResolvedAntennaModel::Isotropic);
    }
    Ok(antennas
        .iter()
        .find(|a| a.name == name)
        .ok_or_else(|| ResolveError(format!("unknown antenna \"{name}\"")))?
        .model
        .clone())
}

/// The plan of `mount` on platform `platform` (`None`: the platform origin, an
/// isotropic point that the airframe does not block: the origin is usually inside the
/// fuselage). A mount whose phase centre lies inside the airframe is an error (review
/// fix: either case blocked every ray).
pub fn mount_plan(
    platforms: &[crate::plan::ResolvedPlatform],
    antennas: &[ResolvedAntenna],
    grids: &Grids,
    platform: &str,
    mount: Option<&str>,
) -> Result<MountPlan, ResolveError> {
    let p = platforms
        .iter()
        .find(|p| p.name == platform)
        .ok_or_else(|| ResolveError(format!("unknown platform \"{platform}\"")))?;
    let Some(mount) = mount else {
        return Ok(MountPlan::origin());
    };
    let airframe = match &p.airframe {
        Some(a) => {
            Some(Arc::new(build_airframe(a).map_err(|e| {
                ResolveError(format!("platform \"{platform}\": {e}"))
            })?))
        }
        None => None,
    };
    let m =
        p.mounts.iter().find(|m| m.name == mount).ok_or_else(|| {
            ResolveError(format!("platform \"{platform}\" has no mount \"{mount}\""))
        })?;
    let model = antenna_model(antennas, &m.antenna)?;
    let [yaw, pitch, roll] = m.orientation_deg.map(f64::to_radians);
    let [x, y, z] = m.lever_arm_m;
    let lever_arm_body_m = Vec3::new(x, y, z);
    if airframe
        .as_ref()
        .is_some_and(|a| a.contains(lever_arm_body_m))
    {
        return err(format!(
            "platform \"{platform}\": mount \"{mount}\": its phase centre ({x}, {y}, {z}) m is inside the airframe"
        ));
    }
    Ok(MountPlan {
        antenna: m.antenna.clone(),
        model,
        grids: grids.clone(),
        lever_arm_body_m,
        q_body_ant: Quat::from_euler_zyx(yaw, pitch, roll),
        airframe,
        scan: None,
    })
}
