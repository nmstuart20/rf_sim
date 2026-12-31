//! The scenario file's top-level types.
//!
//! Every table rejects unknown keys. Fields marked as placeholders hold only the
//! choices that exist today (for example `clock = { model = "ideal" }`); later
//! prompts add variants and fields without changing the surrounding layout.

use iqsim_units::{
    Acceleration, Altitude, Angle, AngularRate, DataRate, Distance, Duration, Frequency, Gain,
    Jerk, Latitude, Longitude, Position, Power, Pressure, SampleRate, Speed, Temperature,
};
use schemars::JsonSchema;
use serde::Deserialize;
use toml::Spanned;

use crate::epoch::Epoch;
use crate::ident::{Ident, LibraryRef};

/// The scenario format version this build reads.
pub const SCENARIO_SCHEMA_VERSION: u32 = 1;

/// A scenario file.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    /// Scenario format version. This build reads version 1.
    #[schemars(with = "u32", extend("const" = SCENARIO_SCHEMA_VERSION))]
    pub schema_version: Spanned<u32>,
    /// Descriptive information.
    pub metadata: Metadata,
    /// UTC instant of truth time zero.
    pub epoch: Epoch,
    /// Seed for every random stream (0 to 2⁶³−1, the TOML integer range).
    pub seed: u64,
    /// How the run is paced.
    pub run_mode: RunMode,
    /// Render settings for `sim run` (duration and block length).
    pub render: Option<Render>,
    /// Earth model: geoid grid and local atmosphere (MSL heights, flight levels and
    /// Mode C altitude).
    #[serde(default)]
    pub world: World,
    /// Terrain elevation data: DTED Levels 0–2 and GeoTIFF tiles in a directory
    /// (contracts §25). Without it the Earth is smooth (the ellipsoid): AGL heights are
    /// above the ellipsoid, and the run manifest carries a warning.
    pub terrain: Option<TerrainSpec>,
    /// Opt in to direct-path diffraction and optionally reflection (§26.5).
    /// Omit for free space.
    #[schemars(with = "Option<PropagationSpec>")]
    pub propagation: Option<Spanned<PropagationSpec>>,
    /// Physical delays and independent broadcast corrections. Omit for vacuum.
    #[schemars(with = "Option<AtmosphereSpec>")]
    pub atmosphere: Option<Spanned<AtmosphereSpec>>,
    /// GPS L1 C/A satellites from a RINEX navigation file (contracts §33).
    #[schemars(with = "Option<GnssSpec>")]
    pub gnss: Option<Spanned<GnssSpec>>,
    /// Where library items are looked up.
    #[serde(default)]
    pub library: Library,
    /// Antenna definitions that mounts refer to (`isotropic` is built in).
    #[serde(default)]
    pub antennas: Vec<AntennaSpec>,
    /// Platforms: anything with a position that carries emitters or receivers.
    #[serde(default)]
    pub platforms: Vec<Platform>,
    /// RF emitters.
    #[serde(default)]
    pub emitters: Vec<Emitter>,
    /// Virtual receivers and their channels.
    #[serde(default)]
    pub receivers: Vec<Receiver>,
    /// Antenna-port outputs (the RF field at an antenna, before any receiver).
    #[serde(default)]
    pub antenna_ports: Vec<AntennaPort>,
    /// Output sinks that channels and antenna ports stream to.
    #[serde(default)]
    pub sinks: Vec<Sink>,
    /// Shared hardware resources (NIC, disk, USB, PCIe) that sinks and devices use.
    #[serde(default)]
    pub resources: Vec<Resource>,
    /// Render devices of the host (the CPU backend and GPUs): the PCIe links their
    /// transfers cross and their measured throughput, for multi-device partitioning
    /// and the resource budget (contracts §24). Excluded from resolved and IQ hashes.
    /// Editing the file changes its source hash and the manifest hash.
    #[serde(default)]
    pub devices: Vec<Device>,
    /// Hardware in the loop: radios and which antenna ports they transmit
    /// (contracts §27). Excluded from nothing: the mapping and calibration identity
    /// are part of the resolved scenario, but never change IQ bits.
    pub hil: Option<HilSpec>,
    /// Truth-log settings (privileged output, never consumer-visible).
    #[serde(default)]
    pub truth: TruthSpec,
    /// What the consumer-knowledge file tells consumers (interrogator survey error).
    #[serde(default)]
    pub consumer_knowledge: ConsumerKnowledgeSpec,
}

/// Consumer-knowledge settings: the `consumer/knowledge.json` file every run writes
/// (interrogator positions, nominal PRI and scan schedules, receiver site).
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ConsumerKnowledgeSpec {
    /// Standard deviation of the survey error added to each interrogator position, per
    /// east, north and up axis (default 0 m: exact positions; not negative).
    #[schemars(with = "Option<Distance>")]
    pub survey_error: Option<Spanned<Distance>>,
}

/// Truth-log settings.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TruthSpec {
    /// Interval of entity-state snapshots (default 100 ms; positive).
    #[schemars(with = "Option<Duration>")]
    pub state_interval: Option<Spanned<Duration>>,
}

/// Descriptive information about the scenario.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Metadata {
    /// Short scenario name.
    #[schemars(with = "String")]
    pub name: Spanned<String>,
    /// Free-text description.
    pub description: Option<String>,
}

/// How a run is paced.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum RunMode {
    /// As fast as possible; no deadlines.
    Offline,
    /// Paced to the wall clock, with sink deadlines and resource budgets.
    Realtime,
}

/// Render settings (`sim run`).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Render {
    /// How much truth time to render, from the epoch.
    #[schemars(with = "Duration")]
    pub duration: Spanned<Duration>,
    /// Block length (default 1 ms). It must be a whole number of samples at every
    /// channel and antenna-port rate.
    #[schemars(with = "Option<Duration>")]
    pub block: Option<Spanned<Duration>>,
    /// Total time allowed for queued blocks and lookahead. Defaults to one
    /// block plus filter support and 100 ms of buffering.
    #[schemars(with = "Option<Duration>")]
    pub latency_budget: Option<Spanned<Duration>>,
    /// Time from scheduled release to required delivery in real time (default 50 ms).
    #[schemars(with = "Option<Duration>")]
    pub delivery_timeout: Option<Spanned<Duration>>,
}

/// Earth model settings (contracts §12.5, §12.6).
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct World {
    /// Geoid grid. Without one, the geoid height is 0 everywhere (MSL is the
    /// ellipsoid) and the run manifest carries a warning.
    pub geoid: Option<GeoidSpec>,
    /// Local sea-level pressure minus 1013.25 hPa (QNH − standard), default 0. Shifts
    /// pressure altitude (Mode C) and the geometric height of flight levels.
    #[schemars(with = "Option<Pressure>")]
    pub pressure_offset: Option<Spanned<Pressure>>,
}

/// Optional propagation delays and independent navigation message coefficients.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
#[schemars(extend("anyOf" = [
    {"required": ["troposphere"]}, {"required": ["ionosphere"]}, {"required": ["broadcast"]}
]))]
pub struct AtmosphereSpec {
    /// GPST minus UTC in seconds. Defaults to 18 for modern epochs.
    #[schemars(with = "Option<i64>", range(min = 0, max = 60))]
    pub gps_utc_offset: Option<Spanned<i64>>,
    /// Neutral atmosphere.
    pub troposphere: Option<TroposphereSpec>,
    /// Dispersive delay at the emitted carrier.
    #[schemars(with = "Option<IonosphereSpec>")]
    pub ionosphere: Option<Spanned<IonosphereSpec>>,
    /// Coefficients transmitted by emitters, independent of path delays.
    pub broadcast: Option<BroadcastSpec>,
}

/// Tropospheric delay model.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, serde::Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TroposphereModel {
    /// Integrate refractivity along the ray.
    #[default]
    Refractivity,
    /// Closed form for ground-to-space links.
    Saastamoinen,
}

/// Elevation mapping for Saastamoinen zenith delays.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, serde::Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TroposphereMapping {
    /// Niell mapping function.
    #[default]
    Niell,
    /// Reciprocal sine of elevation.
    Cosecant,
}

/// Troposphere configuration.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
#[schemars(extend(
    "if" = {"required": ["mapping"]},
    "then" = {"required": ["model"], "properties": {"model": {"const": "saastamoinen"}}}
))]
pub struct TroposphereSpec {
    /// Defaults to the refractivity integral.
    #[serde(default)]
    pub model: TroposphereModel,
    /// Saastamoinen only, default Niell.
    #[schemars(with = "Option<TroposphereMapping>")]
    pub mapping: Option<Spanned<TroposphereMapping>>,
    /// Station observations. Omit for the reference atmosphere.
    pub surface: Option<SurfaceSpec>,
}

/// Station weather for the dry and wet profiles.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SurfaceSpec {
    /// Station pressure, 300 to 1100 hPa.
    #[schemars(with = "Pressure")]
    pub pressure: Spanned<Pressure>,
    /// Station temperature, 180 to 340 K.
    #[schemars(with = "Temperature")]
    pub temperature: Spanned<Temperature>,
    /// Relative humidity as a fraction.
    #[schemars(with = "f64", range(min = 0, max = 1))]
    pub relative_humidity: Spanned<f64>,
    /// Station height above mean sea level, default zero.
    #[schemars(with = "Option<Distance>")]
    pub height: Option<Spanned<Distance>>,
}

/// Vertical TEC maps or the GPS Klobuchar model.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
#[schemars(extend(
    "oneOf" = [{"required": ["klobuchar"]}, {"required": ["ionex"]}],
    "dependentRequired" = {"shell_height": ["ionex"]}
))]
pub struct IonosphereSpec {
    /// Physical Klobuchar coefficients.
    pub klobuchar: Option<KlobucharSpec>,
    /// External TEC maps.
    pub ionex: Option<IonexSpec>,
    /// IONEX only. Override the file's shell height, 200 to 1000 km.
    #[schemars(with = "Option<Distance>")]
    pub shell_height: Option<Spanned<Distance>>,
}

/// Maps relative to the scenario or template directory.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct IonexSpec {
    /// Single-shell IONEX 1.0 or 1.1 file.
    #[schemars(with = "String", extend("pattern" = r"\S"))]
    pub path: Spanned<String>,
}

/// Broadcast parameters independent of the physical model.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct BroadcastSpec {
    /// Navigation message coefficients.
    pub klobuchar: KlobucharSpec,
}

/// GPS Klobuchar polynomial coefficients in ascending order.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct KlobucharSpec {
    /// Amplitude polynomial.
    #[schemars(with = "[f64;4]")]
    pub alpha: Spanned<[f64; 4]>,
    /// Period polynomial.
    #[schemars(with = "[f64;4]")]
    pub beta: Spanned<[f64; 4]>,
}

/// The GPS constellation: one platform and one L1 C/A emitter per satellite, named
/// `gps-g01` to `gps-g32` (contracts §33).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GnssSpec {
    /// Broadcast ephemerides.
    pub navigation: NavigationSpec,
    /// Satellites to transmit, for example `["G05", "G13"]`. Default: every satellite
    /// of the file whose ephemerides cover the run.
    #[schemars(with = "Option<Vec<String>>")]
    pub satellites: Option<Spanned<Vec<Spanned<String>>>>,
    /// Lowest elevation above a receiver's horizontal plane at which it receives a
    /// satellite, 0 to 90 degrees. Default: every satellite that the Earth does not
    /// hide, which includes low ones below the plane of a high receiver.
    #[schemars(with = "Option<Angle>")]
    pub elevation_mask: Option<Spanned<Angle>>,
    /// Power at a 0 dBic antenna from a satellite at 5 degrees elevation, about the
    /// same at any higher elevation (default -158.5 dBW, the IS-GPS-200 minimum).
    #[schemars(with = "Option<Power>")]
    pub received_power: Option<Spanned<Power>>,
    /// GPST minus UTC in seconds, also sent in the message. Default: the value of
    /// `atmosphere.gps_utc_offset`, or 18.
    #[schemars(with = "Option<i64>", range(min = 0, max = 60))]
    pub gps_utc_offset: Option<Spanned<i64>>,
    /// Standard deviation of a constant random clock error drawn for each satellite,
    /// up to 1 ms (default none). The message does not contain it.
    #[schemars(with = "Option<Duration>")]
    pub random_clock_error: Option<Spanned<Duration>>,
    /// Clock errors of chosen satellites that the message does not contain.
    #[serde(default)]
    pub clock_errors: Vec<SatelliteClockErrorSpec>,
}

/// A RINEX navigation file.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NavigationSpec {
    /// RINEX 2.10, 2.11 or 3.02 to 3.05 navigation file, relative to the scenario or
    /// template directory.
    #[schemars(with = "String", extend("pattern" = r"\S"))]
    pub path: Spanned<String>,
}

/// An extra clock error of one satellite.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SatelliteClockErrorSpec {
    /// The satellite, for example `G05`.
    #[schemars(with = "String")]
    pub satellite: Spanned<String>,
    /// How far the clock is ahead at the epoch, up to 1 ms either way (default 0).
    #[schemars(with = "Option<Duration>")]
    pub offset: Option<Spanned<Duration>>,
    /// How fast it gains, parts per billion, up to 1000 either way (default 0).
    #[schemars(with = "Option<f64>", range(min = -1000, max = 1000))]
    pub drift_ppb: Option<Spanned<f64>>,
}

/// The PRN (1 to 32) of a satellite written `G05` or `G5`.
pub fn gps_prn(text: &str) -> Option<u8> {
    let digits = text.strip_prefix('G')?;
    let valid = (1..=2).contains(&digits.len()) && digits.bytes().all(|b| b.is_ascii_digit());
    let prn = valid.then(|| digits.parse().ok()).flatten()?;
    (1..=32).contains(&prn).then_some(prn)
}

/// Platform and emitter name of a satellite.
pub fn gps_name(prn: u8) -> String {
    format!("gps-g{prn:02}")
}

/// Propagation over terrain or the smooth ellipsoid (contracts §26.5).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PropagationSpec {
    /// Finite positive effective-Earth-radius factor (default 4/3).
    #[schemars(with = "Option<f64>", extend("exclusiveMinimum" = 0))]
    pub k_factor: Option<Spanned<f64>>,
    /// Include a specular ray when visible. Omit to disable reflection.
    pub reflection: Option<ReflectionSpec>,
}

/// One homogeneous surface. Choose at most one of `preset` and `table`.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
#[schemars(extend("not" = {"required": ["preset", "table"]}))]
pub struct ReflectionSpec {
    /// P.527-6 material (default dry_silty_loam when no table is given).
    #[schemars(with = "Option<GroundPresetSpec>")]
    pub preset: Option<Spanned<GroundPresetSpec>>,
    /// Site-specific electrical properties instead of a preset.
    pub table: Option<GroundTableSpec>,
    /// Nonnegative RMS surface height, a distance (default 0 m).
    #[schemars(with = "Option<Distance>")]
    pub roughness: Option<Spanned<Distance>>,
}

/// ITU-R P.527-6 example conditions (contracts §26.4).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, serde::Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum GroundPresetSpec {
    /// Silty loam with 7% volumetric water.
    #[default]
    DrySiltyLoam,
    /// Silty loam with 50% volumetric water.
    WetSiltyLoam,
    /// Pure water at 20 °C.
    PureWater,
    /// Seawater at 20 °C with 35 g/kg salinity.
    SeaWater,
}

/// A versioned JSON ground table (contracts §26.5).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GroundTableSpec {
    /// Path relative to the scenario file unless absolute.
    #[schemars(with = "String", extend("pattern" = "\\S"))]
    pub path: Spanned<String>,
}

/// Terrain tiles (contracts §25).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TerrainSpec {
    /// Directory holding the tiles (searched recursively for `.dt0`, `.dt1`, `.dt2`,
    /// `.tif` and `.tiff`), relative to the scenario file unless absolute.
    #[schemars(with = "String")]
    pub path: Spanned<String>,
    /// Only tiles overlapping this box are used and registered in the manifest
    /// (default: every tile in the directory).
    pub bounds: Option<TerrainBounds>,
    /// Vertical datum of GeoTIFF tiles that declare none (`msl` or `ellipsoid`).
    /// DTED is always MSL; a GeoTIFF's own vertical CRS takes precedence.
    #[schemars(with = "Option<VerticalDatumSpec>")]
    pub vertical_datum: Option<Spanned<VerticalDatumSpec>>,
    /// Tile-cache limit in MiB of decoded posts (default 1024, 1 to 1048576). It
    /// changes memory use and load counts, never a height.
    #[schemars(with = "Option<u64>")]
    pub cache_mib: Option<Spanned<u64>>,
}

/// A latitude/longitude box selecting terrain tiles.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TerrainBounds {
    /// South edge.
    #[schemars(with = "Latitude")]
    pub south: Spanned<Latitude>,
    /// North edge (greater than `south`).
    #[schemars(with = "Latitude")]
    pub north: Spanned<Latitude>,
    /// West edge.
    #[schemars(with = "Longitude")]
    pub west: Spanned<Longitude>,
    /// East edge (greater than `west`; boxes do not wrap across ±180°).
    #[schemars(with = "Longitude")]
    pub east: Spanned<Longitude>,
}

/// The vertical reference of terrain heights.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum VerticalDatumSpec {
    /// Mean sea level (the geoid of `[world] geoid`).
    Msl,
    /// The WGS84 ellipsoid.
    Ellipsoid,
}

/// A geoid grid file.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GeoidSpec {
    /// A GeographicLib PGM geoid grid (e.g. `egm96-5.pgm`), relative to the scenario
    /// file unless absolute.
    #[schemars(with = "String")]
    pub path: Spanned<String>,
}

/// Details of a pre-sampling tap response (H_rx or B_out), beyond its bandwidth.
///
/// The response is a linear-phase lowpass with passband edge `bandwidth / 2` and
/// stopband edge `stopband / 2` around the centre (contracts §5.1).
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ResponseDetail {
    /// Full width at which the stopband begins (default: the complex sample rate).
    /// It must exceed the bandwidth and be at most the sample rate.
    #[schemars(with = "Option<Frequency>")]
    pub stopband: Option<Spanned<Frequency>>,
    /// Minimum stopband attenuation (default 80 dB, 20 to 200 dB).
    #[schemars(with = "Option<Gain>")]
    pub attenuation: Option<Spanned<Gain>>,
    /// Group delay (default 0, at most 1 ms).
    #[schemars(with = "Option<Duration>")]
    pub group_delay: Option<Spanned<Duration>>,
}

/// Front-end gain and noise figure (receiver chain stage 1).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FrontEndSpec {
    /// Power gain from the receiver input to the ADC input.
    #[schemars(with = "Gain")]
    pub gain: Spanned<Gain>,
    /// Noise figure (default 0 dB).
    #[schemars(with = "Option<Gain>")]
    pub noise_figure: Option<Spanned<Gain>>,
}

/// IQ imbalance and DC offset (receiver chain stage 4).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct IqSpec {
    /// Q-branch gain relative to I (default 0 dB).
    pub gain_imbalance: Option<Gain>,
    /// Quadrature skew (default 0°, below 45°).
    pub phase_skew: Option<iqsim_units::Angle>,
    /// DC offset on I as a fraction of the ADC full scale (default 0).
    #[serde(default)]
    pub dc_i: f64,
    /// DC offset on Q as a fraction of the ADC full scale (default 0).
    #[serde(default)]
    pub dc_q: f64,
}

/// Digital decimation (receiver chain stage 5).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DecimationSpec {
    /// Decimation factor, at least 2.
    pub factor: u32,
    /// Passband full width (default 0.8 × the output rate).
    pub bandwidth: Option<Frequency>,
    /// Stopband full width (default the output rate).
    pub stopband: Option<Frequency>,
    /// Stopband attenuation (default 80 dB).
    pub attenuation: Option<Gain>,
}

/// Automatic gain control (receiver chain stage 6, off unless given).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AgcSpec {
    /// Target RMS level relative to the ADC full scale (default −12 dB).
    pub target: Option<Gain>,
    /// Power-tracker coefficient, 0 < attack ≤ 1 (default 0.01).
    pub attack: Option<f64>,
    /// Gain step, 0 < step ≤ 1 (default 0.01).
    pub step: Option<f64>,
    /// Smallest AGC gain (default −40 dB).
    pub min_gain: Option<Gain>,
    /// Largest AGC gain (default 40 dB).
    pub max_gain: Option<Gain>,
}

/// The virtual ADC (receiver chain stage 7).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AdcSpec {
    /// Full scale: the power of a CW tone whose components just reach the clip level
    /// (default 0 dBm).
    pub full_scale: Option<Power>,
    /// Resolution, 2 to 16 bits (default 16).
    pub bits: Option<u32>,
    /// Quantize and clip (default true). Off, the channel writes unquantized cf32.
    pub enabled: Option<bool>,
}

/// The library search path.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Library {
    /// Directories searched in order for library items, relative to the scenario
    /// file unless absolute.
    #[serde(default)]
    pub paths: Vec<String>,
}

/// A platform: a body with a position, trajectory and antenna mounts.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Platform {
    /// Unique entity name.
    pub name: Ident,
    /// Initial position (required, except for track and SGP4 trajectories).
    pub position: Option<Position>,
    /// Motion model (default `static`).
    #[serde(default)]
    pub trajectory: Trajectory,
    /// Antenna mounts on the platform body.
    #[serde(default)]
    pub mounts: Vec<Mount>,
    /// Airframe blockage primitives (default: none, nothing is blocked).
    #[schemars(with = "Option<AirframeSpec>")]
    pub airframe: Option<Spanned<AirframeSpec>>,
}

/// A platform motion model (contracts §13). Which fields apply depends on `kind`;
/// `sim lint` rejects the others.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Trajectory {
    /// The trajectory kind (default `static`).
    #[serde(default)]
    pub kind: TrajectoryKind,
    /// One two-line element set file for SGP4.
    #[schemars(with = "Option<String>")]
    pub tle: Option<Spanned<String>>,
    /// One OMM JSON object file for SGP4.
    #[schemars(with = "Option<String>")]
    pub omm: Option<Spanned<String>>,
    /// Truth time of the initial state (maneuvers, route, ground; default 0 s).
    #[schemars(with = "Option<Duration>")]
    pub start: Option<Spanned<Duration>>,
    /// Initial track angle from true north (maneuvers and ground: required; route:
    /// default towards the first waypoint).
    #[schemars(with = "Option<Angle>")]
    pub heading: Option<Spanned<Angle>>,
    /// Initial speed (maneuvers, route, ground: required).
    #[schemars(with = "Option<Speed>")]
    pub speed: Option<Spanned<Speed>>,
    /// Fixed attitude of a static platform (default: nose north, level).
    #[schemars(with = "Option<AttitudeSpec>")]
    pub attitude: Option<Spanned<AttitudeSpec>>,
    /// Angle of attack added to the derived pitch (airborne kinds; default 0°).
    #[schemars(with = "Option<Angle>")]
    pub angle_of_attack: Option<Spanned<Angle>>,
    /// Constant wind, which crabs the derived heading (airborne kinds; default none).
    #[schemars(with = "Option<WindSpec>")]
    pub wind: Option<Spanned<WindSpec>>,
    /// Performance limits and route defaults.
    #[serde(default)]
    pub limits: LimitsSpec,
    /// Maneuver primitives, flown in order (maneuvers; ground).
    #[serde(default)]
    #[schemars(with = "Vec<ManeuverSpec>")]
    pub maneuvers: Vec<Spanned<ManeuverSpec>>,
    /// Waypoints, flown over in order (route; ground).
    #[serde(default)]
    #[schemars(with = "Vec<WaypointSpec>")]
    pub waypoints: Vec<Spanned<WaypointSpec>>,
    /// Recorded positions, in increasing time order (track; at least two).
    #[serde(default)]
    #[schemars(with = "Vec<TrackPointSpec>")]
    pub points: Vec<Spanned<TrackPointSpec>>,
    /// Track smoothing time constant τ (default 0 s, which interpolates the points).
    /// Motion faster than 1/τ rad/s is attenuated by 1/(1 + (ωτ)⁴).
    #[schemars(with = "Option<Duration>")]
    pub smoothing: Option<Spanned<Duration>>,
}

/// Available motion models.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TrajectoryKind {
    /// The platform stays at its position.
    #[default]
    Static,
    /// Maneuver primitives from an initial heading and speed.
    Maneuvers,
    /// A waypoint route.
    Route,
    /// Earth orbit from a TLE or OMM file.
    Sgp4,
    /// A recorded track, smoothed to C2.
    Track,
    /// A ground vehicle, clamped to the ground (the `[terrain]` surface, or the
    /// ellipsoid without terrain): maneuvers without climbs, or waypoints at AGL
    /// heights.
    Ground,
}

/// A fixed attitude relative to local north-east-down.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AttitudeSpec {
    /// Heading (yaw) from true north (default 0°).
    pub heading: Option<Angle>,
    /// Pitch, nose up positive (default 0°).
    pub pitch: Option<Angle>,
    /// Roll, right wing down positive (default 0°).
    pub roll: Option<Angle>,
}

/// A constant wind.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WindSpec {
    /// Wind speed.
    pub speed: Speed,
    /// Direction the wind blows from, from true north.
    pub from: Angle,
}

/// Performance limits (contracts §13.4 has the defaults).
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LimitsSpec {
    /// Bank angle of route turns (default 25°, below 80°).
    #[schemars(with = "Option<Angle>")]
    pub bank: Option<Spanned<Angle>>,
    /// Roll rate (default 10 deg/s).
    #[schemars(with = "Option<AngularRate>")]
    pub roll_rate: Option<Spanned<AngularRate>>,
    /// Largest acceleration in speed changes (default 1 m/s²).
    #[schemars(with = "Option<Acceleration>")]
    pub accel: Option<Spanned<Acceleration>>,
    /// Jerk in speed changes (default 0.5 m/s³).
    #[schemars(with = "Option<Jerk>")]
    pub jerk: Option<Spanned<Jerk>>,
    /// Largest vertical acceleration (default 0.5 m/s²).
    #[schemars(with = "Option<Acceleration>")]
    pub vertical_accel: Option<Spanned<Acceleration>>,
    /// Vertical jerk (default 0.25 m/s³).
    #[schemars(with = "Option<Jerk>")]
    pub vertical_jerk: Option<Spanned<Jerk>>,
    /// Route climb and descent rate (default 1500 ft/min).
    #[schemars(with = "Option<Speed>")]
    pub climb_rate: Option<Spanned<Speed>>,
}

/// One maneuver primitive.
///
/// - `straight`: `duration`.
/// - `turn`: `rate` or `bank`; then `duration`, `heading` or `by`; `direction` is
///   required with `duration` and `by` (with `heading` the default is the shortest
///   way).
/// - `climb`: `vertical_rate` or `angle` (negative descends); then `altitude` or
///   `duration`.
/// - `speed`: `speed`.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ManeuverSpec {
    /// The primitive.
    pub kind: ManeuverKind,
    /// Total duration (straight; turn and climb by duration).
    #[schemars(with = "Option<Duration>")]
    pub duration: Option<Spanned<Duration>>,
    /// Turn rate.
    #[schemars(with = "Option<AngularRate>")]
    pub rate: Option<Spanned<AngularRate>>,
    /// Turn bank angle.
    #[schemars(with = "Option<Angle>")]
    pub bank: Option<Spanned<Angle>>,
    /// Turn direction.
    pub direction: Option<DirectionSpec>,
    /// Turn to this track angle.
    #[schemars(with = "Option<Angle>")]
    pub heading: Option<Spanned<Angle>>,
    /// Turn by this angle relative to a straight path.
    #[schemars(with = "Option<Angle>")]
    pub by: Option<Spanned<Angle>>,
    /// Climb or descent rate.
    #[schemars(with = "Option<Speed>")]
    pub vertical_rate: Option<Spanned<Speed>>,
    /// Climb or descent flight-path angle.
    #[schemars(with = "Option<Angle>")]
    pub angle: Option<Spanned<Angle>>,
    /// Level off at this altitude.
    #[schemars(with = "Option<Altitude>")]
    pub altitude: Option<Spanned<Altitude>>,
    /// Target speed.
    #[schemars(with = "Option<Speed>")]
    pub speed: Option<Spanned<Speed>>,
}

/// Maneuver primitives.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ManeuverKind {
    /// Straight and level.
    Straight,
    /// A coordinated, level turn.
    Turn,
    /// A straight climb or descent.
    Climb,
    /// A straight, level speed change.
    Speed,
}

/// Turn directions.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum DirectionSpec {
    /// Counter-clockwise seen from above.
    Left,
    /// Clockwise seen from above.
    Right,
}

/// A route waypoint.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WaypointSpec {
    /// Latitude.
    pub lat: Latitude,
    /// Longitude.
    pub lon: Longitude,
    /// Altitude reached by the waypoint (AGL for ground platforms).
    #[schemars(with = "Altitude")]
    pub alt: Spanned<Altitude>,
    /// Speed reached by the waypoint (default: unchanged).
    #[schemars(with = "Option<Speed>")]
    pub speed: Option<Spanned<Speed>>,
}

/// A recorded track position.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TrackPointSpec {
    /// Truth time of the fix.
    #[schemars(with = "Duration")]
    pub time: Spanned<Duration>,
    /// Latitude.
    pub lat: Latitude,
    /// Longitude.
    pub lon: Longitude,
    /// Altitude.
    pub alt: Altitude,
}

/// An antenna mount on a platform (contracts §15.4): an antenna, its phase centre's
/// lever arm and its orientation in the body frame.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Mount {
    /// Name, unique within the platform.
    pub name: Ident,
    /// The antenna: the built-in `isotropic` or the name of an `[[antennas]]` entry.
    pub antenna: LibraryRef,
    /// Phase centre offset from the platform origin, body frame (x forward, y right,
    /// z down; default 0).
    #[schemars(with = "Option<BodyVector>")]
    pub lever_arm: Option<Spanned<BodyVector>>,
    /// Antenna frame relative to the body (3-2-1 yaw, pitch, roll; default identity).
    #[schemars(with = "Option<OrientationSpec>")]
    pub orientation: Option<Spanned<OrientationSpec>>,
}

/// A vector in a platform's body frame (x forward, y right, z down).
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct BodyVector {
    /// Forward (default 0).
    pub x: Option<Distance>,
    /// Right (default 0).
    pub y: Option<Distance>,
    /// Down (default 0).
    pub z: Option<Distance>,
}

impl BodyVector {
    /// (x, y, z) in metres, missing components 0.
    pub fn meters(&self) -> [f64; 3] {
        [self.x, self.y, self.z].map(|c| c.map_or(0.0, Distance::meters))
    }
}

/// An antenna frame's orientation relative to the body: `q_body_ant =
/// q_z(yaw) ⊗ q_y(pitch) ⊗ q_x(roll)` (contracts §12.4).
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct OrientationSpec {
    /// Rotation about body z (default 0°).
    pub yaw: Option<Angle>,
    /// Rotation about the new y (default 0°).
    pub pitch: Option<Angle>,
    /// Rotation about the new x (default 0°).
    pub roll: Option<Angle>,
}

/// An antenna definition (contracts §15.3). Which fields apply depends on `kind`;
/// `sim lint` rejects the others. Physical sizes are in length units: the pattern is
/// built at each link's carrier.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AntennaSpec {
    /// Name, referenced by mounts and arrays (not `isotropic`, which is built in).
    pub name: Ident,
    /// The antenna model.
    pub kind: AntennaKind,
    /// Monopole height (monopole: required).
    #[schemars(with = "Option<Distance>")]
    pub height: Option<Spanned<Distance>>,
    /// Ground-plane radius (monopole, blade; default: infinite ground plane).
    #[schemars(with = "Option<Distance>")]
    pub ground_radius: Option<Spanned<Distance>>,
    /// SSR azimuth 3 dB beamwidth (ssr: required).
    #[schemars(with = "Option<Angle>")]
    pub beamwidth: Option<Spanned<Angle>>,
    /// SSR elevation of the beam peak (ssr; default 3°).
    #[schemars(with = "Option<Angle>")]
    pub elevation_peak: Option<Spanned<Angle>>,
    /// SSR lower elevation cutoff (ssr; default −5°).
    #[schemars(with = "Option<Angle>")]
    pub elevation_cutoff: Option<Spanned<Angle>>,
    /// SSR control-pattern level toward boresight relative to its peak (ssr; default
    /// −15 dB).
    #[schemars(with = "Option<Gain>")]
    pub control_fill: Option<Spanned<Gain>>,
    /// SSR channel (ssr; default `sum`).
    pub channel: Option<SsrChannelSpec>,
    /// Dish diameter (dish: required).
    #[schemars(with = "Option<Distance>")]
    pub diameter: Option<Spanned<Distance>>,
    /// Dish aperture efficiency, 0 < η ≤ 1 (dish; default 0.6).
    #[schemars(with = "Option<f64>")]
    pub efficiency: Option<Spanned<f64>>,
    /// Patch power-pattern exponent q in cos^q θ (patch; default 2).
    #[schemars(with = "Option<f64>")]
    pub exponent: Option<Spanned<f64>>,
    /// Polarization (dish, patch; default `vertical`).
    pub polarization: Option<PolarizationSpec>,
    /// Array element antenna (array: required; not itself an array).
    pub element: Option<LibraryRef>,
    /// Array element positions and weights (array: at least one).
    #[serde(default)]
    #[schemars(with = "Vec<ArrayElementSpec>")]
    pub elements: Vec<Spanned<ArrayElementSpec>>,
    /// Pattern file in the `iqsim-pattern v1` format, relative to the scenario file
    /// (grid: required).
    #[schemars(with = "Option<String>")]
    pub path: Option<Spanned<String>>,
}

/// Antenna models (contracts §15.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum AntennaKind {
    /// Isotropic, polarization-agnostic.
    Isotropic,
    /// Short (Hertzian) dipole along antenna z.
    ShortDipole,
    /// Half-wave dipole along antenna z.
    HalfWaveDipole,
    /// Monopole of a given height along antenna z over a ground plane.
    Monopole,
    /// Quarter-wave blade (monopole) along antenna z over a ground plane.
    Blade,
    /// SSR large-vertical-aperture antenna: boresight antenna z, up antenna x.
    Ssr,
    /// Parabolic dish (uniform circular aperture), boresight antenna z.
    Dish,
    /// Patch with a cos^q θ power pattern, boresight antenna z.
    Patch,
    /// Element pattern × array factor.
    Array,
    /// A complex θ/φ pattern grid read from a file.
    Grid,
}

/// SSR pattern channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SsrChannelSpec {
    /// Sum (main beam).
    Sum,
    /// Difference (monopulse, zero at boresight).
    Difference,
    /// Control (sidelobe suppression, notch at boresight).
    Control,
}

/// Antenna polarization (antenna frame).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PolarizationSpec {
    /// Linear along antenna x.
    Vertical,
    /// Linear along antenna y.
    Horizontal,
    /// Right-hand circular (IEEE).
    Rhcp,
    /// Left-hand circular (IEEE).
    Lhcp,
}

/// One array element: position in the antenna frame and complex weight.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ArrayElementSpec {
    /// Position along antenna x (default 0).
    pub x: Option<Distance>,
    /// Position along antenna y (default 0).
    pub y: Option<Distance>,
    /// Position along antenna z (default 0).
    pub z: Option<Distance>,
    /// Weight magnitude (default 0 dB).
    pub gain: Option<Gain>,
    /// Weight phase (default 0°).
    pub phase: Option<Angle>,
}

/// Airframe blockage primitives (contracts §15.5): inline, or a TOML file with the same
/// fields (`fuselage`, `plates`, `shadow_loss`).
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AirframeSpec {
    /// A TOML file with the airframe, relative to the scenario file. Excludes the inline
    /// fields.
    #[schemars(with = "Option<String>")]
    pub path: Option<Spanned<String>>,
    /// The fuselage cylinder.
    #[schemars(with = "Option<FuselageSpec>")]
    pub fuselage: Option<Spanned<FuselageSpec>>,
    /// Flat convex plates (wings, tail).
    #[serde(default)]
    #[schemars(with = "Vec<PlateSpec>")]
    pub plates: Vec<Spanned<PlateSpec>>,
    /// Loss of a blocked ray (default 20 dB).
    #[schemars(with = "Option<Gain>")]
    pub shadow_loss: Option<Spanned<Gain>>,
}

/// A solid cylinder between two axis points in the body frame.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageSpec {
    /// Radius.
    pub radius: Distance,
    /// Front axis point (nose).
    pub front: BodyVector,
    /// Back axis point (tail).
    pub back: BodyVector,
}

/// A flat convex polygon of zero thickness, body frame.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PlateSpec {
    /// Corners in order (at least 3, coplanar, convex).
    pub corners: Vec<BodyVector>,
}

/// An RF emitter on a platform.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Emitter {
    /// Unique entity name.
    pub name: Ident,
    /// The platform carrying the emitter.
    pub platform: Ident,
    /// The mount the emitter radiates from (default: the platform origin).
    pub mount: Option<Ident>,
    /// Carrier frequency.
    #[schemars(with = "Frequency")]
    pub frequency: Spanned<Frequency>,
    /// Transmit power at the antenna input.
    #[schemars(with = "Power")]
    pub power: Spanned<Power>,
    /// Behavior: the built-in `always_on` (continuous waveforms), `periodic` (with
    /// [`Self::periodic`]), `responder` (with [`Self::responder`]),
    /// `ssr_interrogator` (with [`Self::ssr_interrogator`]) or `mode_ac_transponder`
    /// (with [`Self::mode_ac_transponder`]).
    pub behavior: LibraryRef,
    /// Always-on emitters accept cw, multitone, am, fm, psk, qam, dvb_s2, relay, sdr_rx or iq_file.
    /// Periodic emitters accept pulse, adsb, dme or radar. Responders accept pulse,
    /// mode_s_reply or dme. SSR and Mode A/C retain their dedicated waveforms.
    pub waveform: LibraryRef,
    /// The recording an `iq_file` waveform plays (required exactly when
    /// `waveform = "iq_file"`).
    pub iq_file: Option<IqFileSpec>,
    /// Bent-pipe translation from the named uplink emitters.
    pub relay: Option<RelaySpec>,
    /// Short-frame QPSK carrier.
    pub dvb_s2: Option<DvbSpec>,
    /// Native periodic waveform settings, required for `multitone` only.
    pub multitone: Option<MultitoneSpec>,
    /// Sinusoidal modulation for am and fm.
    pub analog: Option<AnalogSpec>,
    /// Periodic symbol stream and pulse shaping for psk and qam.
    pub digital: Option<DigitalSpec>,
    /// Phase code, PRI offsets and scan for a periodic radar.
    pub radar: Option<RadarSpec>,
    /// X or Y spacing for a DME interrogation or response.
    pub dme: Option<DmeMode>,
    /// Address for periodic adsb or triggered mode_s_reply.
    pub mode_s: Option<ModeSSpec>,
    /// Live receiver configuration for the sdr_rx waveform.
    pub sdr_rx: Option<SdrRxSpec>,
    /// The pulse a `pulse` waveform transmits per emission (required exactly when
    /// `waveform = "pulse"`).
    pub pulse: Option<PulseSpec>,
    /// Schedule of a `periodic` emitter (required exactly when
    /// `behavior = "periodic"`).
    pub periodic: Option<PeriodicSpec>,
    /// Trigger of a `responder` emitter (required exactly when
    /// `behavior = "responder"`).
    pub responder: Option<ResponderSpec>,
    /// An SSR interrogator's settings (only with `behavior = "ssr_interrogator"`;
    /// every field has a default except `prf`, so the table is required).
    pub ssr_interrogator: Option<SsrInterrogatorSpec>,
    /// A Mode A/C transponder's settings (required exactly when
    /// `behavior = "mode_ac_transponder"`).
    pub mode_ac_transponder: Option<ModeAcTransponderSpec>,
}

/// Single-tone amplitude or frequency modulation.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AnalogSpec {
    /// Native generation rate.
    pub sample_rate: SampleRate,
    /// Samples per modulating cycle.
    pub period_samples: u32,
    /// AM depth (0…1) or FM deviation divided by tone frequency.
    pub index: f64,
    /// Sample zero, defaults to the epoch.
    pub start: Option<Duration>,
}

/// Periodic symbol sequence with root-raised-cosine interpolation.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DigitalSpec {
    /// Native generation rate.
    pub sample_rate: SampleRate,
    /// Samples per symbol, 3…1024.
    pub samples_per_symbol: u32,
    /// Number of points. QAM requires a square.
    pub order: u16,
    /// Zero-based constellation point indices in transmission order.
    pub symbols: Vec<u16>,
    /// Excess bandwidth fraction, 0…1.
    pub rolloff: f64,
    /// First symbol center, defaults to the epoch.
    pub start: Option<Duration>,
}

impl Emitter {
    /// Built-in waveform names supported by this behavior.
    pub fn allowed_waveforms(&self) -> &'static [&'static str] {
        match self.behavior.as_str() {
            "always_on" => &[
                "cw",
                "iq_file",
                "sdr_rx",
                "multitone",
                "am",
                "fm",
                "psk",
                "qam",
                "relay",
                "dvb_s2",
            ],
            "periodic" => &["pulse", "adsb", "dme", "radar"],
            "responder" => &["pulse", "mode_s_reply", "dme"],
            "ssr_interrogator" => &["mode_ac_interrogation"],
            "mode_ac_transponder" => &["mode_ac_reply"],
            _ => &[],
        }
    }

    /// Validate the symbol and tone bandwidths and bounded period lengths.
    pub fn check_modulation(&self) -> Result<(), &'static str> {
        let kind = self.waveform.as_str();
        if (kind == "relay") != self.relay.is_some() || (kind == "dvb_s2") != self.dvb_s2.is_some()
        {
            return Err("supply relay or dvb_s2 settings exactly for the matching waveform");
        }
        if let Some(d) = &self.dvb_s2 {
            d.period()?;
        }
        if matches!(kind, "am" | "fm") != self.analog.is_some()
            || matches!(kind, "psk" | "qam") != self.digital.is_some()
        {
            return Err("supply analog only for am or fm, and digital only for psk or qam");
        }
        if let Some(a) = &self.analog {
            if !(3..=1 << 20).contains(&a.period_samples)
                || a.start.is_some_and(|v| v.get().as_ps() < 0)
            {
                return Err(
                    "set analog.period_samples to 3…1048576 and start at or after the epoch",
                );
            }
            if kind == "am" && !(0.0..=1.).contains(&a.index) {
                return Err("set the AM index between 0 and 1");
            }
            if kind == "fm"
                && !(a.index >= 0. && 2. * a.index + 12. <= 0.4 * f64::from(a.period_samples))
            {
                return Err(
                    "set a nonnegative FM index with 2 × index + 12 ≤ 0.4 × period_samples",
                );
            }
        }
        if let Some(d) = &self.digital {
            let side = d.order.isqrt();
            if !(2..=256).contains(&d.order) || (kind == "qam" && side * side != d.order) {
                return Err("set digital.order to 2…256 points, a perfect square for QAM");
            }
            if !(3..=1024).contains(&d.samples_per_symbol)
                || d.symbols.is_empty()
                || d.symbols.len() > (1 << 20) / d.samples_per_symbol as usize
            {
                return Err(
                    "use 3…1024 samples per symbol and 1…1048576 samples per digital period",
                );
            }
            if d.symbols.iter().any(|&s| s >= d.order)
                || (kind == "qam"
                    && d.order % 2 == 1
                    && d.symbols.iter().all(|&s| s == d.order / 2))
            {
                return Err(
                    "use symbol indices below digital.order and at least one nonzero constellation point",
                );
            }
            if !(0.0..=1.).contains(&d.rolloff) || d.start.is_some_and(|v| v.get().as_ps() < 0) {
                return Err("set digital.rolloff to 0…1 and start at or after the epoch");
            }
        }
        Ok(())
    }
}

/// Binary phase-coded pulsed radar.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RadarSpec {
    /// Duration of one binary phase chip.
    pub chip: Duration,
    /// Signed chips, each +1 or -1. A single +1 is an uncoded pulse.
    pub code: Vec<i8>,
    /// Cyclic offsets from periodic.interval. Empty gives a fixed PRI.
    #[serde(default)]
    pub stagger: Vec<Duration>,
    /// Time per clockwise revolution. Omit for a fixed mount.
    pub scan_period: Option<Duration>,
    /// Initial clockwise rotation relative to the mount.
    pub start_azimuth: Option<Angle>,
}

impl Emitter {
    /// Validate the radar and return its absolute PRI cycle in picoseconds.
    pub fn radar_intervals(&self) -> Result<Vec<i64>, &'static str> {
        if (self.waveform.as_str() == "radar") != self.radar.is_some() {
            return Err("supply radar exactly for waveform radar");
        }
        let Some(r) = &self.radar else {
            return Ok(vec![]);
        };
        let base = self
            .periodic
            .as_ref()
            .ok_or("supply a periodic radar schedule")?
            .interval
            .get_ref()
            .get()
            .as_ps();
        if !(1..=1024).contains(&r.code.len()) || r.code.iter().any(|v| !matches!(v, 1 | -1)) {
            return Err("set radar.code to 1 to 1024 chips of +1 or -1");
        }
        if r.scan_period
            .is_some_and(|s| s.get().as_ps() <= 0 || self.mount.is_none())
            || (r.start_azimuth.is_some() && r.scan_period.is_none())
        {
            return Err("supply a mount and a positive scan_period for a rotating radar");
        }
        let width = r.chip.get().as_ps().saturating_mul(r.code.len() as i64);
        if !(1..=1_000_000_000_000).contains(&width) || r.stagger.len() > 1024 {
            return Err(
                "set a positive radar pulse duration up to 1 s and at most 1024 PRI offsets",
            );
        }
        let mut cycle = vec![];
        for d in &r.stagger {
            cycle.push(
                base.checked_add(d.get().as_ps())
                    .ok_or("reduce the radar PRI offsets")?,
            );
        }
        if cycle.is_empty() {
            cycle.push(base);
        }
        if cycle.iter().any(|&p| p < width) {
            return Err("increase each radar PRI to cover the entire phase code");
        }
        Ok(cycle)
    }
}

/// DME/N timing mode, with first-pulse to first-pulse reply delay.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, serde::Serialize, JsonSchema)]
pub enum DmeMode {
    /// 12 us in both directions.
    X,
    /// 36 us interrogation, 30 us reply.
    Y,
}

impl DmeMode {
    /// Leading edge separation in picoseconds.
    pub fn spacing_ps(self, reply: bool) -> i64 {
        match (self, reply) {
            (Self::X, _) => 12_000_000,
            (Self::Y, false) => 36_000_000,
            (Self::Y, true) => 30_000_000,
        }
    }
}

impl Emitter {
    /// Require a compatible DME source and the standard reply timing.
    pub fn check_dme(&self, emitters: &[Self]) -> Result<(), &'static str> {
        if (self.waveform.as_str() == "dme") != self.dme.is_some() {
            return Err("supply dme = 'X' or 'Y' exactly for waveform dme");
        }
        let Some(mode) = self.dme else { return Ok(()) };
        if let Some(r) = &self.responder {
            if !emitters.iter().any(|e| {
                e.name.as_str() == r.source.as_str() && e.periodic.is_some() && e.dme == Some(mode)
            }) {
                return Err("select a periodic DME source with the same X or Y mode");
            }
            let delay = match mode {
                DmeMode::X => 50_000_000,
                DmeMode::Y => 56_000_000,
            };
            if r.delay.get_ref().get().as_ps() != delay {
                return Err("set responder.delay to 50 us for DME X or 56 us for DME Y");
            }
        }
        if let Some(p) = &self.periodic
            && p.interval.get_ref().get().as_ps() < mode.spacing_ps(false) + 6_000_000
        {
            return Err("increase periodic.interval to fit the DME interrogation pair");
        }
        Ok(())
    }
}

/// Mode S downlink parameters.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ModeSSpec {
    /// Six hexadecimal ICAO address digits.
    pub icao: String,
}

impl ModeSSpec {
    /// Parse the assigned individual address.
    pub fn address(&self) -> Result<u32, &'static str> {
        let err = "set mode_s.icao to six hex digits from 000001 to FFFFFE";
        if self.icao.len() != 6 || !self.icao.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err(err);
        }
        u32::from_str_radix(&self.icao, 16)
            .ok()
            .filter(|n| (1..0xffffff).contains(n))
            .ok_or(err)
    }
}

/// Equal-amplitude complex tones at signed multiples of the repetition rate.
/// All phases are zero at onset, where the sum reaches full scale.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MultitoneSpec {
    /// Native generation rate before tap filtering.
    pub sample_rate: SampleRate,
    /// One shared cycle, in native samples (1 to 2^20).
    pub period_samples: u32,
    /// Distinct signed tone indices (1 to 64), strictly inside native Nyquist.
    /// Bin b has offset b × sample_rate / period_samples from the carrier.
    pub bins: Vec<i32>,
    /// Emission time of sample zero (defaults to the scenario epoch).
    pub start: Option<Duration>,
}

impl MultitoneSpec {
    /// Check the finite generation budget and reject aliased tones.
    pub fn check(&self) -> Result<(), &'static str> {
        if !(1..=1 << 20).contains(&self.period_samples) {
            return Err("set multitone.period_samples between 1 and 1048576");
        }
        if !(1..=64).contains(&self.bins.len()) {
            return Err("provide 1 to 64 multitone.bins");
        }
        for (i, &b) in self.bins.iter().enumerate() {
            if b.unsigned_abs() > (self.period_samples - 1) / 2 {
                return Err("keep each multitone bin strictly inside ±period_samples/2");
            }
            if self.bins[..i].contains(&b) {
                return Err("remove duplicate multitone bins");
            }
        }
        if self.start.is_some_and(|s| s.get().as_ps() < 0) {
            return Err("set multitone.start to a nonnegative time");
        }
        Ok(())
    }
}

/// An SSR Mode A/C interrogator (contracts §17.3). The emitter's `mount` carries the
/// sum pattern (P1, P3); the control pattern (P2) is `control_antenna` on the same
/// mount. Both turn together with the scan.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SsrInterrogatorSpec {
    /// The antenna radiating P2 (an `[[antennas]]` entry, usually `kind = "ssr"` with
    /// `channel = "control"`), installed like the emitter's mount.
    pub control_antenna: LibraryRef,
    /// P2 power at the control antenna input relative to the P1/P3 power (default
    /// 0 dB; `"off"` is not available: use a very low value).
    #[schemars(with = "Option<Gain>")]
    pub control_power: Option<Spanned<Gain>>,
    /// One antenna revolution (default 4.8 s, 12.5 rpm; positive).
    #[schemars(with = "Option<Duration>")]
    pub scan_period: Option<Spanned<Duration>>,
    /// Scan rotation at truth time 0, clockwise from the mount's orientation seen from
    /// above (default 0°). With a north-looking mount on a level site it is the
    /// boresight's true azimuth.
    pub start_azimuth: Option<Angle>,
    /// Nominal pulse repetition frequency (positive; the PRI is 1/PRF rounded to 1 ps).
    #[schemars(with = "Frequency")]
    pub prf: Spanned<Frequency>,
    /// Offsets added to the PRI in turn, interrogation by interrogation (default none).
    #[serde(default)]
    #[schemars(with = "Vec<Duration>")]
    pub stagger: Vec<Spanned<Duration>>,
    /// Peak PRI jitter: each interval gets a uniform offset in ±jitter from the
    /// interrogator's Philox stream (default 0).
    #[schemars(with = "Option<Duration>")]
    pub jitter: Option<Spanned<Duration>>,
    /// Modes in turn (default `["A", "C"]`).
    #[serde(default)]
    pub interlace: Vec<InterrogationModeSpec>,
    /// Truth time of the first interrogation (default 0 s; not negative).
    #[schemars(with = "Option<Duration>")]
    pub start: Option<Spanned<Duration>>,
    /// Pulse rise time (default 75 ns; 0 to 1 µs).
    #[schemars(with = "Option<Duration>")]
    pub rise: Option<Spanned<Duration>>,
    /// Pulse fall time (default 100 ns; 0 to 1 µs).
    #[schemars(with = "Option<Duration>")]
    pub fall: Option<Spanned<Duration>>,
}

/// A Mode A/C interrogation mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
pub enum InterrogationModeSpec {
    /// Identity (P1 → P3 8 µs).
    A,
    /// Altitude (P1 → P3 21 µs).
    C,
}

/// A Mode A/C transponder (contracts §17.4). It receives with, and replies from, the
/// emitter's mount. The emitter `frequency` is the nominal reply carrier.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ModeAcTransponderSpec {
    /// The interrogators it answers. Omitted: every `ssr_interrogator` emitter; an
    /// empty list: none.
    #[serde(default)]
    pub interrogators: Option<Vec<Ident>>,
    /// Mode A identity code: four octal digits, e.g. `"7000"`.
    #[schemars(with = "String")]
    pub squawk: Spanned<String>,
    /// Whether Mode C replies carry the pressure altitude (default true; otherwise
    /// framing pulses only).
    pub altitude_reporting: Option<bool>,
    /// Minimum triggering level at the antenna (default −74 dBm).
    #[schemars(with = "Option<Power>")]
    pub mtl: Option<Spanned<Power>>,
    /// P3 → F1 reply delay (default 3 µs; 2.5 to 3.5 µs).
    #[schemars(with = "Option<Duration>")]
    pub reply_delay: Option<Spanned<Duration>>,
    /// Peak reply jitter: uniform in ±jitter per reply (default 50 ns; 0 to 50 ns, so
    /// the total stays within 0.1 µs).
    #[schemars(with = "Option<Duration>")]
    pub reply_jitter: Option<Spanned<Duration>>,
    /// Spread of this unit's carrier offset: the reply carrier is `frequency` plus a
    /// uniform draw in ±spread from the unit's Philox stream, at resolution (default
    /// 1 MHz; `"0 Hz"` pins it). The carrier must stay within 1090 ± 3 MHz.
    #[schemars(with = "Option<Frequency>")]
    pub carrier_spread: Option<Spanned<Frequency>>,
    /// Dead time after the end of each reply (default 100 µs; 0 to 125 µs).
    #[schemars(with = "Option<Duration>")]
    pub dead_time: Option<Spanned<Duration>>,
    /// Suppression after a suppressing P1–P2 pair (default 35 µs; 25 to 45 µs).
    #[schemars(with = "Option<Duration>")]
    pub suppression: Option<Spanned<Duration>>,
    /// SPI (ident) activations: Mode A replies inside one carry the SPI pulse.
    #[serde(default)]
    #[schemars(with = "Vec<IdentSpec>")]
    pub ident: Vec<Spanned<IdentSpec>>,
    /// Pulse rise time (default 75 ns; 0 to 1 µs).
    #[schemars(with = "Option<Duration>")]
    pub rise: Option<Spanned<Duration>>,
    /// Pulse fall time (default 100 ns; 0 to 1 µs).
    #[schemars(with = "Option<Duration>")]
    pub fall: Option<Spanned<Duration>>,
}

/// One SPI activation.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct IdentSpec {
    /// Truth time the pilot presses IDENT (not negative).
    pub at: Duration,
    /// How long SPI is sent (default 18 s; 15 to 30 s per Annex 10).
    pub duration: Option<Duration>,
}

/// Default pulse rise and fall, ps (50 ns).
pub const DEFAULT_PULSE_EDGE_PS: i64 = 50_000;

/// Longest pulse rise or fall, ps (1 ms, the renderer's edge-table limit).
pub const MAX_PULSE_EDGE_PS: i64 = 1_000_000_000;

/// One rectangular pulse with linear edges: it rises over `rise` from the emission
/// time, starts to fall at `width` and has fallen by `width + fall`.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PulseSpec {
    /// Rise start to fall start (positive).
    #[schemars(with = "Duration")]
    pub width: Spanned<Duration>,
    /// Rise time (default 50 ns; 0 to `width` and at most 1 ms).
    #[schemars(with = "Option<Duration>")]
    pub rise: Option<Spanned<Duration>>,
    /// Fall time (default 50 ns; 0 to 1 ms).
    #[schemars(with = "Option<Duration>")]
    pub fall: Option<Spanned<Duration>>,
}

/// A periodic emitter's schedule: an emission at `start` and every `interval` after.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PeriodicSpec {
    /// Emission interval (positive).
    #[schemars(with = "Duration")]
    pub interval: Spanned<Duration>,
    /// Truth time of the first emission (default 0 s; not negative).
    #[schemars(with = "Option<Duration>")]
    pub start: Option<Spanned<Duration>>,
}

/// A responder's trigger: it answers each emission of `source` that reaches its antenna
/// (the emitter's mount) with at least `sensitivity`, `delay` after the arrival.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ResponderSpec {
    /// The pulsed emitter it answers (not itself).
    pub source: Ident,
    /// Arrival to reply (not negative).
    #[schemars(with = "Duration")]
    pub delay: Spanned<Duration>,
    /// Smallest received power that triggers a reply.
    pub sensitivity: Power,
}

/// A timed finite sc16 capture on a single UHD channel.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SdrRxSpec {
    /// Radio model (b205mini or x410).
    pub model: String,
    /// Device serial number.
    pub serial: String,
    /// Zero-based RX channel.
    pub channel: u32,
    /// Native sample rate.
    pub sample_rate: SampleRate,
    /// Hardware receive gain.
    pub gain: Gain,
    /// Fixed delay from device sampling to output clock.
    pub latency: Duration,
    /// Host links carrying radio input.
    #[serde(default)]
    pub resources: Vec<Ident>,
    /// Disk storing the required recording.
    pub recording_resource: Option<Ident>,
}

/// An IQ-file emitter: a SigMF ci16_le or cf32_le recording played on the emitter's
/// carrier (contracts §5.6). The emitter `frequency` is the RF frequency of the file's
/// 0 Hz, and its native rate is the recording's `core:sample_rate`.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct IqFileSpec {
    /// The recording: its `.sigmf-meta` or `.sigmf-data` file, or the common stem,
    /// relative to the scenario file unless absolute.
    #[schemars(with = "String")]
    pub path: Spanned<String>,
    /// Truth time at which sample 0 is emitted (default 0 s, not negative).
    #[schemars(with = "Option<Duration>")]
    pub start: Option<Spanned<Duration>>,
    /// What happens after the last sample.
    pub end: EndPolicySpec,
    /// How sample values map to the emitter `power`.
    pub normalization: NormalizationSpec,
    /// The native rate, if stated: it must equal the recording's `core:sample_rate`.
    #[schemars(with = "Option<SampleRate>")]
    pub sample_rate: Option<Spanned<SampleRate>>,
    /// The source reconstruction response (defaults: bandwidth 0.8 × and stopband 1 ×
    /// the native rate, 80 dB).
    #[serde(default)]
    pub response: SourceResponseSpec,
}

/// End-of-file behavior of an IQ-file emitter.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum EndPolicySpec {
    /// The recording must cover the run: rendering past its last sample is an error.
    Stop,
    /// Silence after the last sample.
    ZeroPad,
    /// The recording repeats; its last sample is followed directly by its first.
    Loop,
}

/// Level normalization of an IQ-file emitter.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum NormalizationSpec {
    /// `power` is the power of a full-scale sample (|x| = 1: cf32 magnitude 1, ci16
    /// magnitude 32768).
    FullScale,
    /// `power` is the recording's mean power over all its samples.
    Rms,
}

/// The source reconstruction response of an IQ-file emitter (full widths).
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SourceResponseSpec {
    /// Passband full width (default 0.8 × the native rate).
    #[schemars(with = "Option<Frequency>")]
    pub bandwidth: Option<Spanned<Frequency>>,
    /// Stopband full width (default the native rate, at most the native rate).
    #[schemars(with = "Option<Frequency>")]
    pub stopband: Option<Spanned<Frequency>>,
    /// Stopband attenuation (default 80 dB, 20 to 200 dB).
    #[schemars(with = "Option<Gain>")]
    pub attenuation: Option<Spanned<Gain>>,
}

/// A virtual receiver: an antenna on a platform feeding one or more channels.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Receiver {
    /// Unique entity name.
    pub name: Ident,
    /// The platform carrying the receiver antenna.
    pub platform: Ident,
    /// The mount the receiver antenna sits on (default: the platform origin).
    pub mount: Option<Ident>,
    /// The receiver's sampling oscillator, shared by all its channels (default: ideal).
    pub clock: Option<ReceiverClockSpec>,
    /// The receiver's timestamp clock (default: ideal, reports truth time).
    pub timestamp: Option<TimestampSpec>,
    /// The receiver's common LO error and its coupling (default: coupled to the
    /// sampling oscillator).
    pub lo: Option<ReceiverLoSpec>,
    /// Receiver channels (at least one).
    pub channels: Vec<Channel>,
}

/// A receiver's sampling oscillator (contracts §3.1). Every channel samples on its own
/// nominal grid of this oscillator's time, so channels at different rates share one
/// error process.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ReceiverClockSpec {
    /// Truth time at which the oscillator's time is 0 (default 0 s): every sample is
    /// acquired this much later than nominal.
    #[schemars(with = "Option<Duration>")]
    pub offset: Option<Spanned<Duration>>,
    /// Fractional frequency error at truth time 0, ppm (positive = fast: samples come
    /// early). |error| plus drift over the run must stay below 1953 ppm.
    #[schemars(with = "Option<f64>")]
    pub frequency_error_ppm: Option<Spanned<f64>>,
    /// Linear frequency drift (aging), ppb per day.
    #[schemars(with = "Option<f64>")]
    pub aging_ppb_per_day: Option<Spanned<f64>>,
    /// Random-walk FM: the free-running frequency changes by this times √h (h the
    /// update interval in seconds, unit Gaussian from Philox) at each update.
    #[schemars(with = "Option<f64>")]
    pub random_walk_per_sqrt_s: Option<Spanned<f64>>,
    /// Update interval of the random processes (default 100 ms, 1 µs to 1 s). The
    /// frequency is held constant over each interval.
    #[schemars(with = "Option<Duration>")]
    pub update_interval: Option<Spanned<Duration>>,
    /// Optional GPSDO discipline.
    pub gpsdo: Option<GpsdoSpec>,
}

/// A GPSDO discipline of a receiver oscillator.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct GpsdoSpec {
    /// Loop time constant (at least 20 update intervals; default 100 s).
    #[schemars(with = "Option<Duration>")]
    pub time_constant: Option<Spanned<Duration>>,
    /// RMS PPS measurement noise per update (default 20 ns).
    #[schemars(with = "Option<Duration>")]
    pub pps_noise: Option<Spanned<Duration>>,
}

/// A receiver's timestamp clock (contracts §3.2).
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TimestampSpec {
    /// The timestamp model.
    #[serde(default)]
    pub model: TimestampModel,
    /// Constant offset added to every reported time (default 0 s).
    #[schemars(with = "Option<Duration>")]
    pub offset: Option<Spanned<Duration>>,
    /// Its own fractional frequency error, ppm (`independent` only).
    #[schemars(with = "Option<f64>")]
    pub frequency_error_ppm: Option<Spanned<f64>>,
}

/// Timestamp-clock models.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TimestampModel {
    /// Reports truth time (plus `offset`).
    #[default]
    Ideal,
    /// Counts the sampling oscillator: reports its time (plus `offset`), so it shares
    /// the oscillator's frequency error and process.
    SampleCounter,
    /// An independent clock with its own `frequency_error_ppm` (plus `offset`).
    Independent,
}

/// A receiver's common LO error (contracts §3.3).
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ReceiverLoSpec {
    /// How the LO relates to the sampling oscillator.
    #[serde(default)]
    pub coupling: LoCoupling,
    /// Its own fractional frequency error, ppm (`independent` only): every channel's
    /// LO is off by its centre frequency times this.
    #[schemars(with = "Option<f64>")]
    pub frequency_error_ppm: Option<Spanned<f64>>,
}

/// LO coupling to the sampling oscillator.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum LoCoupling {
    /// Synthesized from the sampling oscillator (common reference): the LO phase error
    /// is the centre frequency times the oscillator's gained time.
    #[default]
    Oscillator,
    /// An independent reference with its own constant `frequency_error_ppm`.
    Independent,
}

/// One tuned channel of a virtual receiver.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Channel {
    /// Name, unique within the receiver.
    pub name: Ident,
    /// Tuned centre frequency.
    #[schemars(with = "Frequency")]
    pub center_frequency: Spanned<Frequency>,
    /// Complex sample rate.
    #[schemars(with = "SampleRate")]
    pub sample_rate: Spanned<SampleRate>,
    /// Passband width of the receiver response H_rx (below its stopband).
    #[schemars(with = "Frequency")]
    pub bandwidth: Spanned<Frequency>,
    /// H_rx details beyond the bandwidth.
    #[serde(default)]
    pub response: ResponseDetail,
    /// Sampling clock model.
    #[serde(default)]
    pub clock: ClockModelSpec,
    /// Local-oscillator model.
    #[serde(default)]
    pub lo: LoModelSpec,
    /// Front-end gain and noise figure (off when absent: 0 dB gain, 0 dB noise figure).
    pub front_end: Option<FrontEndSpec>,
    /// Thermal noise kTBF (default true).
    pub thermal_noise: Option<bool>,
    /// IQ imbalance and DC offset (off when absent).
    pub iq: Option<IqSpec>,
    /// Digital decimation (off when absent).
    pub decimation: Option<DecimationSpec>,
    /// Automatic gain control (off when absent).
    pub agc: Option<AgcSpec>,
    /// The virtual ADC (defaults when absent: 0 dBm full scale, 16 bits, on).
    pub adc: Option<AdcSpec>,
    /// Sinks this channel streams to.
    #[serde(default)]
    pub sinks: Vec<Ident>,
}

/// A sampling-clock model.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ClockModelSpec {
    /// The clock model.
    pub model: ClockModel,
    /// Sampling-instant offset for `fixed_offset`: every sample is acquired this much
    /// later than nominal.
    #[schemars(with = "Option<Duration>")]
    pub offset: Option<Spanned<Duration>>,
}

/// Available sampling-clock models.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ClockModel {
    /// Samples exactly at the nominal instants (`IdealClockMap`).
    #[default]
    Ideal,
    /// Nominal instants shifted by a constant `offset` (an ideal map with a later epoch).
    FixedOffset,
}

/// A local-oscillator model.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LoModelSpec {
    /// The LO model.
    pub model: LoModel,
    /// LO frequency error for `fixed_offset` (LO minus nominal).
    #[schemars(with = "Option<Frequency>")]
    pub offset: Option<Spanned<Frequency>>,
}

/// Available local-oscillator models.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum LoModel {
    /// No frequency or phase error.
    #[default]
    Ideal,
    /// A constant frequency error `offset`; phase noise is not modelled yet.
    FixedOffset,
}

/// An antenna-port output: the field at an antenna, band-limited by B_out, with
/// no virtual-receiver effects (contracts §5).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AntennaPort {
    /// Unique entity name.
    pub name: Ident,
    /// The platform carrying the antenna.
    pub platform: Ident,
    /// The mount the antenna sits on (default: the platform origin).
    pub mount: Option<Ident>,
    /// Output centre frequency.
    #[schemars(with = "Frequency")]
    pub center_frequency: Spanned<Frequency>,
    /// Complex output sample rate.
    #[schemars(with = "SampleRate")]
    pub sample_rate: Spanned<SampleRate>,
    /// Bandwidth of the output response B_out (below its stopband).
    #[schemars(with = "Frequency")]
    pub bandwidth: Spanned<Frequency>,
    /// B_out details beyond the bandwidth.
    #[serde(default)]
    pub response: ResponseDetail,
    /// Output full scale: the power of a CW tone at sc16 code 32768 (default 0 dBm).
    pub full_scale: Option<Power>,
    /// Sinks this output streams to.
    #[serde(default)]
    pub sinks: Vec<Ident>,
}

/// An output sink (placeholder: endpoint and file settings come with the sinks).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Sink {
    /// Unique entity name.
    pub name: Ident,
    /// Sink type.
    pub kind: SinkKind,
    /// Sample format (default `ci16_le`).
    #[serde(default)]
    pub format: SampleFormatSpec,
    /// Shared resources this sink's traffic crosses.
    #[serde(default)]
    pub resources: Vec<Ident>,
    /// Network endpoint (required except for `sigmf`): the ROUTER bind address of a
    /// `zmq_framed` sink and the PUB bind address of a `zmq_preview` sink
    /// (`tcp://host:port` or `ipc://path`); the UDP destination of a `vita49` sink
    /// (`udp://host:port`).
    #[schemars(with = "Option<String>")]
    pub endpoint: Option<Spanned<String>>,
    /// `zmq_framed`: the consumers that must connect. Each receives every stream of
    /// the sink on its own session and queue (explicit fan-out).
    pub consumers: Option<Vec<Ident>>,
    /// `zmq_framed`: most unacknowledged blocks per session (default 8).
    #[schemars(with = "Option<u32>")]
    pub window_blocks: Option<Spanned<u32>>,
    /// `zmq_framed`: most unacknowledged payload bytes per session (default 64 MiB).
    #[schemars(with = "Option<u64>")]
    pub window_bytes: Option<Spanned<u64>>,
    /// `zmq_framed`: how long to wait for every consumer's READY (default 30 s).
    #[schemars(with = "Option<Duration>")]
    pub startup_timeout: Option<Spanned<Duration>>,
    /// `zmq_framed`: offline operation timeout for a block's acknowledgement and the
    /// end-of-stream acknowledgement (default 30 s). Real-time runs use the block
    /// delivery deadline instead.
    #[schemars(with = "Option<Duration>")]
    pub operation_timeout: Option<Spanned<Duration>>,
    /// `vita49`: path MTU in bytes (default 1500, 576 to 9000).
    #[schemars(with = "Option<u16>")]
    pub mtu: Option<Spanned<u16>>,
    /// `vita49`: local address to send from (default `0.0.0.0:0`).
    #[schemars(with = "Option<String>")]
    pub bind: Option<Spanned<String>>,
    /// `vita49`: context packet cadence (default 1 s of samples; also at start).
    #[schemars(with = "Option<Duration>")]
    pub context_interval: Option<Spanned<Duration>>,
    /// `zmq_preview`: publisher queue in blocks (ZMQ send high-water mark, default 16).
    #[schemars(with = "Option<u32>")]
    pub queue_blocks: Option<Spanned<u32>>,
}

/// Sample formats a sink can write.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SampleFormatSpec {
    /// Complex int16, little-endian (sc16).
    #[default]
    Ci16Le,
    /// Complex float32, little-endian.
    Cf32Le,
}

/// Output sink types (plan "Interfaces", IQ outputs).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SinkKind {
    /// SigMF recording.
    Sigmf,
    /// Strict, acknowledged framed ZMQ stream.
    ZmqFramed,
    /// VITA-49 over UDP.
    Vita49,
    /// Best-effort raw ZMQ PUB preview.
    ZmqPreview,
}

/// A shared hardware resource with an optional usable capacity (contracts §8).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Resource {
    /// Unique entity name.
    pub name: Ident,
    /// Resource type.
    pub kind: ResourceKind,
    /// Measured sustained capacity, e.g. "1 Gb/s" (the budget keeps `headroom` of it
    /// free). Omitted means unknown, reported as unverified.
    /// NICs and PCIe links are budgeted per direction, disks and USB controllers on
    /// the sum of both (contracts §8).
    pub capacity: Option<DataRate>,
    /// Fraction of `capacity` kept free for traffic the budget does not see (0 to
    /// 0.9, default 0.1): the usable rate is `capacity × (1 − headroom)`.
    #[schemars(with = "Option<f64>", range(min = 0.0, max = 0.9))]
    pub headroom: Option<Spanned<f64>>,
    /// The resource this one's traffic also crosses: a PCIe link behind a shared root
    /// port or switch, or a NIC on a PCIe root. Everything charged to this resource
    /// is charged to `via` (and to its own `via`, up the chain) as well.
    pub via: Option<Ident>,
}

/// A render device of the host (contracts §24).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Device {
    /// The device, as `sim run --backend` names it: `cpu` or `cuda:N`.
    #[schemars(with = "String")]
    pub name: Spanned<String>,
    /// The PCIe link resources its transfers cross (each with its `via` chain). The
    /// CPU backend transfers nothing over PCIe and names none.
    #[serde(default)]
    pub resources: Vec<Ident>,
    /// Measured sustained render throughput in path-samples per second (output
    /// samples × paths), as `sim bench` reports it. Omitted: a conservative default
    /// (contracts §24.2).
    #[schemars(with = "Option<f64>", range(min = 0.0))]
    pub path_rate: Option<Spanned<f64>>,
}

/// Headroom kept free on a resource when `headroom` is omitted (contracts §8).
pub const DEFAULT_RESOURCE_HEADROOM: f64 = 0.1;

/// Shared resource types.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ResourceKind {
    /// A network interface.
    Nic,
    /// A disk or storage volume.
    Disk,
    /// A USB controller.
    Usb,
    /// A PCIe link or root port.
    Pcie,
}

/// Hardware in the loop (contracts §27): `[[hil.devices]]` and `[[hil.tx]]`.
#[derive(Debug, Default, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HilSpec {
    /// The radios.
    #[serde(default)]
    pub devices: Vec<HilDevice>,
    /// Antenna ports transmitted by device channels (SDR TX).
    #[serde(default)]
    pub tx: Vec<HilTx>,
}

/// A radio driven through UHD.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HilDevice {
    /// Unique entity name (shares the namespace of platforms, sinks, …).
    pub name: Ident,
    /// Radio model: `b205mini` or `x410`.
    #[schemars(with = "String")]
    pub model: Spanned<String>,
    /// Motherboard serial (selects the device and its calibration).
    #[schemars(with = "String")]
    pub serial: Spanned<String>,
    /// Extra UHD device arguments (`key=value,…`), appended after `serial=…` and
    /// `master_clock_rate=…`; for example `addr=192.168.10.2` or `num_send_frames=64`.
    #[schemars(with = "Option<String>")]
    pub args: Option<Spanned<String>>,
    /// 10 MHz reference (default `internal`).
    #[serde(default)]
    pub clock_source: ReferenceSource,
    /// PPS time reference (default `internal`).
    #[serde(default)]
    pub time_source: ReferenceSource,
    /// Master clock rate. Omitted: the model's default, or for the B205mini the rate
    /// UHD picks for the sample rate (verified exactly before the run starts).
    #[schemars(with = "Option<Frequency>")]
    pub master_clock_rate: Option<Spanned<Frequency>>,
    /// Calibration file (`iqsim-tx-calibration/1`), relative to this file.
    #[schemars(with = "String")]
    pub calibration: Spanned<String>,
    /// Host resources the radio's traffic crosses (a USB controller, a NIC).
    #[serde(default)]
    pub resources: Vec<Ident>,
    /// Host links connected (X410: QSFP28 ports at 100 GbE; default 1).
    #[schemars(with = "Option<u32>")]
    pub links: Option<Spanned<u32>>,
    /// Lead between the first block reaching the radio and its timed start (default
    /// 500 ms; with an external or GPSDO PPS, rounded up to the next whole second).
    #[schemars(with = "Option<Duration>")]
    pub start_delay: Option<Spanned<Duration>>,
    /// Largest accepted difference between the configured full scale and the level the
    /// coerced gain achieves at the DUT (default 0.25 dB).
    #[schemars(with = "Option<Gain>")]
    pub level_tolerance: Option<Spanned<Gain>>,
}

/// Where a radio takes its 10 MHz or PPS reference.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ReferenceSource {
    /// The radio's own oscillator.
    #[default]
    Internal,
    /// The rear-panel 10 MHz / PPS inputs (a shared house reference).
    External,
    /// A GPS-disciplined oscillator in the radio.
    Gpsdo,
}

impl ReferenceSource {
    /// The UHD source name.
    pub fn name(self) -> &'static str {
        match self {
            Self::Internal => "internal",
            Self::External => "external",
            Self::Gpsdo => "gpsdo",
        }
    }
}

/// One antenna port transmitted on one device channel.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HilTx {
    /// The antenna port (`[[antenna_ports]]`) to transmit.
    pub port: Ident,
    /// The radio (`[[hil.devices]]`).
    pub device: Ident,
    /// Device TX channel (0-based).
    #[schemars(with = "u32")]
    pub channel: Spanned<u32>,
    /// TX antenna port on the radio (default: the model's first, e.g. `TX/RX`).
    #[schemars(with = "Option<String>")]
    pub antenna: Option<Spanned<String>>,
    /// Losses from the radio's port to the device under test, in order.
    #[serde(default)]
    pub losses: Vec<PathLossSpec>,
    /// An external frequency converter between the radio and the DUT.
    pub converter: Option<ConverterSpec>,
}

/// A fixed or tabulated loss in the RF path (negative values are gains).
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PathLossSpec {
    /// A label for diagnostics and the manifest (cable, matrix, attenuator).
    pub name: Ident,
    /// A fixed loss.
    #[schemars(with = "Option<Gain>")]
    pub loss: Option<Spanned<Gain>>,
    /// A loss table (`iqsim-path-loss/1`), relative to this file.
    #[schemars(with = "Option<String>")]
    pub table: Option<Spanned<String>>,
    /// Which side of a converter the element sits on, so a table is read at that
    /// frequency (default `port`, the antenna port's frequency).
    #[serde(default)]
    pub at: LossSide,
}

/// Where a path element sits relative to a converter.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum LossSide {
    /// Between the converter and the DUT (the antenna port's frequency).
    #[default]
    Port,
    /// Between the radio and the converter (the radio's tuned frequency).
    Device,
}

/// An external up-converter: the radio tunes to the IF, the DUT sees RF.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ConverterSpec {
    /// Local-oscillator frequency.
    #[schemars(with = "Frequency")]
    pub lo: Spanned<Frequency>,
    /// `low`: RF = LO + IF (no inversion). `high`: RF = LO − IF (the spectrum is
    /// inverted, so the sink sends the conjugate).
    pub injection: Injection,
}

/// Converter LO side.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Injection {
    /// LO below RF.
    Low,
    /// LO above RF (spectral inversion).
    High,
}

/// Bent-pipe receive channel. The surrounding emitter sets output frequency and saturation power.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RelaySpec {
    /// Explicit incident signals, including interferers.
    pub inputs: Vec<Ident>,
    /// Onboard receive tuning.
    pub center_frequency: Frequency,
    /// Internal sample rate, at least eight times the passband.
    pub sample_rate: SampleRate,
    /// Full receive passband width. The stopband is twice as wide.
    pub bandwidth: Frequency,
    /// Input power at peak AM/AM output.
    pub saturation_input: Power,
    /// Thermal noise figure at 290 K. Omit to disable onboard noise.
    pub noise_figure: Option<Gain>,
    /// Asymptotic phase shift of the Saleh amplifier, default zero.
    pub phase_shift: Option<Angle>,
}

impl Scenario {
    /// Stable topological order of the relay subgraph, or offending emitter and reason.
    pub fn relay_order(&self) -> Result<Vec<usize>, (usize, String)> {
        use std::collections::{BTreeMap, BTreeSet};
        let names: BTreeMap<_, _> = self
            .emitters
            .iter()
            .enumerate()
            .map(|(i, e)| (e.name.as_str(), i))
            .collect();
        let mut pending = BTreeMap::new();
        for (i, e) in self.emitters.iter().enumerate() {
            let Some(r) = &e.relay else { continue };
            let err = |msg: &str| (i, format!("relay {}: {msg}", e.name.as_str()));
            let rate = r.sample_rate.get();
            let bw = r.bandwidth.as_micro_hz();
            if bw < 2
                || i128::from(bw) * 8 * i128::from(rate.den()) > i128::from(rate.num()) * 1_000_000
                || r.center_frequency.as_micro_hz() <= 0
                || r.saturation_input.watts() <= 0.
                || r.noise_figure
                    .is_some_and(|g| !(0.0..=100.).contains(&g.db()))
            {
                return Err(err(
                    "use positive center, saturation power and bandwidth, sample_rate ≥ 8 × bandwidth and 0…100 dB noise figure",
                ));
            }
            let mut inputs = BTreeSet::new();
            for input in &r.inputs {
                let Some(&index) = names.get(input.as_str()) else {
                    return Err(err(&format!("unknown input {}", input.as_str())));
                };
                let src = &self.emitters[index];
                if src.behavior.as_str() != "always_on"
                    || src.sdr_rx.is_some()
                    || !inputs.insert(index)
                {
                    return Err(err(
                        "list distinct always_on inputs without live SDR capture",
                    ));
                }
            }
            if inputs.is_empty() {
                return Err(err("list at least one uplink input"));
            }
            pending.insert(i, inputs);
        }
        let mut order = Vec::new();
        while let Some((&first, _)) = pending.first_key_value() {
            let Some((&ready, _)) = pending
                .iter()
                .find(|(_, deps)| deps.iter().all(|j| !pending.contains_key(j)))
            else {
                return Err((
                    first,
                    "relay inputs form a cycle. Remove the feedback edge".into(),
                ));
            };
            pending.remove(&ready);
            order.push(ready);
        }
        Ok(order)
    }
}

/// DVB-S2 PL framing, short QPSK frames and a seeded periodic random payload.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DvbSpec {
    /// Symbol rate in symbols per second, written as a sample rate.
    pub symbol_rate: SampleRate,
    /// Native interpolation factor.
    pub samples_per_symbol: u32,
    /// Root-raised-cosine excess bandwidth, 0.20, 0.25 or 0.35.
    pub rolloff: f64,
    /// Insert pilot blocks.
    pub pilots: bool,
    /// Number of distinct frames in the repeated period.
    pub frames: u32,
    /// First header symbol, default epoch.
    pub start: Option<Duration>,
}

impl DvbSpec {
    /// Validated length of the full native period.
    pub fn period(&self) -> Result<u32, &'static str> {
        let count = if self.pilots { 8370_u32 } else { 8190 };
        let n = count
            .checked_mul(self.frames)
            .and_then(|n| n.checked_mul(self.samples_per_symbol));
        let r = self.symbol_rate.get();
        if !(3..=1024).contains(&self.samples_per_symbol)
            || ![0.20, 0.25, 0.35].contains(&self.rolloff)
            || self.start.is_some_and(|t| t.get().as_ps() < 0)
            || u128::from(r.num()) * u128::from(self.samples_per_symbol)
                > 1_000_000_000 * u128::from(r.den())
        {
            return Err(
                "use 3…1024 samples per symbol, ≤1 GS/s native, rolloff 0.20, 0.25 or 0.35 and nonnegative start",
            );
        }
        n.filter(|x| (1..=1 << 20).contains(x))
            .ok_or("use at least one DVB-S2 frame and ≤1048576 native samples per period")
    }
}
