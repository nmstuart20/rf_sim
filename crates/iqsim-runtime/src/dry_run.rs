//! `sim dry-run` (contracts §21): behavior and geometry over the whole scenario,
//! with work lists built for every target but no IQ rendered.
//!
//! The report covers, per (emitter channel, target) link: whether the emitter's
//! carrier falls in the target's passband, transition band or stopband; when the
//! link is *visible* (its path reaches the target above the lossless cull threshold
//! of ¼ LSB, so it changes output samples), in fixed time bins; the peak received
//! power, the peak SNR against the virtual receiver's thermal noise k·T₀·F·B_n
//! (B_n = ∫|H_rx|² df) and the peak relative to the target's full scale. Per target
//! it adds the geometry fit's segment and split counts and the render cost: the
//! work list's path-samples per second of scenario, pulses counted only within their
//! pulse extents (the CPU kernel skips empty chunks), and dense (every segment
//! sample). Emitters in every target's stop band, terrain coverage (the source,
//! levels, spacing and tiles, and per platform how many of its sampled positions the
//! selected tiles cover; contracts §25.8), the output budget (contracts §8) and every
//! lint diagnostic complete it.
//!
//! The received power of a path is its amplitude polynomial's largest magnitude in
//! the block (volts at the target's reference plane, antenna gains and blockage
//! included): the CW tone, the pulse plateau, or a sampled source's reference level
//! (its `normalization`), times the tap response's magnitude |H(f_off)| at the
//! carrier's offset (a CW amplitude already holds it; pulses and sampled sources
//! carry it in their edge tables and kernels). A pulse is thus counted at its
//! narrowband level, a lower bound on a stopband pulse's edge transients.
//!
//! Peak link power and SNR use the strongest kept ray. The clip estimate sums
//! per-ray peak voltages within each link to allow for constructive interference.
//! The clip check takes, per block, the sum of the always-on links' peaks (CW and
//! sampled sources) plus the strongest pulsed link's: short pulses of independent
//! emitters rarely coincide, so summing them all would warn of clips that almost
//! never happen. Actual IQ can show either reinforcement or cancellation.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::Path;

use iqsim_core::TapResponse;
use iqsim_scenario::budget::{self, Budget};
use iqsim_scenario::{Diagnostic, LibrarySearch, Scenario, Sources};
use iqsim_worklist::{
    AmplitudePoly, BlockWorkList, EMISSION_CONTINUOUS, EMISSION_CW, EMISSION_PULSE_TRAIN,
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::offline::{RunError, load_parts};
use crate::pipeline::Pipeline;
use crate::plan::RunPlan;

/// Boltzmann's constant, J/K.
const BOLTZMANN: f64 = 1.380_649e-23;
/// Reference temperature T₀, K.
const T0_K: f64 = 290.0;
/// Reference impedance R₀, Ω (contracts §2).
const R0_OHM: f64 = 50.0;
/// Default visibility bin, ps (100 ms).
pub const DEFAULT_BIN_PS: i64 = 100_000_000_000;
/// Points of the noise-bandwidth integral over the complex sample rate.
const NOISE_BANDWIDTH_POINTS: u32 = 8192;

/// What `sim dry-run` may change.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DryRunOptions {
    /// Check the budget for real-time (`Some(true)`) or offline pacing; `None`
    /// takes the scenario's `run_mode`.
    pub realtime: Option<bool>,
    /// Visibility bin, ps (default [`DEFAULT_BIN_PS`], rounded up to whole blocks
    /// and at most the run).
    pub bin_ps: Option<i64>,
    /// The machine the real-time estimate is for (contracts §34): a profile written by
    /// `sim bench`, or documented default rates.
    pub profile: Option<crate::estimate::Profile>,
    /// Worker threads of the estimate (default: the profile's, or 8).
    pub threads: Option<usize>,
    /// Devices of the estimate, `cpu` or `cuda:N`, without opening them (default: the
    /// scenario's `[[devices]]`, else the profile's GPUs, else the CPU).
    pub devices: Option<Vec<String>>,
}

/// Geometry-fit counts.
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct FitCounts {
    /// Blocks in which the path was fitted.
    pub path_blocks: u64,
    /// Fitted segments.
    pub segments: u64,
    /// Splits by reason, including propagation transitions (§26.7).
    pub splits: BTreeMap<&'static str, u64>,
}

impl FitCounts {
    fn record(&mut self, fit: &crate::geometry::PathFit) {
        if fit.segments.is_empty() {
            return;
        }
        self.path_blocks += 1;
        self.segments += fit.segments.len() as u64;
        for x in &fit.splits {
            *self.splits.entry(x.reason.name()).or_default() += 1;
        }
    }

    fn add(&mut self, other: &Self) {
        self.path_blocks += other.path_blocks;
        self.segments += other.segments;
        for (k, v) in &other.splits {
            *self.splits.entry(k).or_default() += v;
        }
    }
}

/// Render cost of one target, per second of scenario.
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct RenderCost {
    /// Mean work-list paths per block.
    pub paths_per_block_mean: f64,
    /// Most work-list paths in one block.
    pub paths_per_block_max: u64,
    /// CW path-samples per second.
    pub cw_path_samples_per_s: f64,
    /// Pulse path-samples per second within pulse extents.
    pub pulse_path_samples_per_s: f64,
    /// Sampled-source path-samples per second.
    pub continuous_path_samples_per_s: f64,
    /// Every segment sample, per second (no skipping).
    pub dense_path_samples_per_s: f64,
    /// Output samples per second through the tap.
    pub samples_per_s: f64,
}

impl RenderCost {
    /// CW + pulse + sampled-source path-samples per second.
    pub fn path_samples_per_s(&self) -> f64 {
        self.cw_path_samples_per_s
            + self.pulse_path_samples_per_s
            + self.continuous_path_samples_per_s
    }
}

/// One render target (receiver channel or antenna port).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct TargetReport {
    /// Stream id.
    pub stream: String,
    /// `virtual_receiver` or `antenna_port`.
    pub tap: String,
    /// Centre, Hz.
    pub center_hz: f64,
    /// Render rate, samples per second.
    pub rate_sps: f64,
    /// Passband edge (one side), Hz.
    pub passband_edge_hz: f64,
    /// Stopband edge (one side), Hz.
    pub stopband_edge_hz: f64,
    /// Power of a full-scale tone at the reference plane, dBm.
    pub full_scale_dbm: f64,
    /// Input-referred thermal noise power k·T₀·F·B_n, dBm (virtual receiver with
    /// thermal noise on).
    pub noise_floor_dbm: Option<f64>,
    /// Noise bandwidth ∫|H_rx|² df, Hz.
    pub noise_bandwidth_hz: Option<f64>,
    /// Noise figure, dB.
    pub noise_figure_db: Option<f64>,
    /// Largest per-block sum of always-on link peaks plus the strongest pulsed link's
    /// peak, relative to full scale, dB.
    pub aggregate_peak_dbfs: Option<f64>,
    /// Fit counts over every link.
    pub fit: FitCounts,
    /// Render cost.
    pub cost: RenderCost,
}

/// Diagnostics for links with propagation enabled.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct PropagationReport {
    /// Per-link power and SNR convention.
    pub power_basis: &'static str,
    /// Geometry before activity and culling, in render sample order.
    pub observations: Vec<crate::geometry::PathObservation>,
    /// Reflected subset of the link fit counts, absent when disabled.
    pub reflected_fit: Option<FitCounts>,
}

/// One (emitter channel, target) link.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct LinkReport {
    /// Held path timeline and reflected fit breakdown when enabled.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub propagation: Option<PropagationReport>,
    /// Emitter channel (`name`, or `name.control` for an interrogator's control).
    pub emitter: String,
    /// Stream id.
    pub stream: String,
    /// `pass`, `transition` or `stop`.
    pub band: &'static str,
    /// Carrier minus target centre, Hz.
    pub offset_hz: f64,
    /// Seconds of visible bins.
    pub visible_s: f64,
    /// Visible intervals [from, to), seconds.
    pub visible: Vec<[f64; 2]>,
    /// Peak received power, dBm: `None` when never visible, or when visible
    /// with a nil narrowband level (only a stop-band pulse's edge transients
    /// are rendered; "edges only" in the text).
    pub peak_power_dbm: Option<f64>,
    /// Peak SNR against the thermal noise, dB.
    pub peak_snr_db: Option<f64>,
    /// Peak relative to the target's full scale, dB.
    pub peak_dbfs: Option<f64>,
    /// Peak received power per bin, dBm (`null`: not visible).
    pub bins_dbm: Vec<Option<f64>>,
    /// Fit counts.
    pub fit: FitCounts,
}

/// Terrain coverage (contracts §25.8).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct TerrainReport {
    /// `smooth_earth` (no `[terrain]`) or `loaded`.
    pub status: &'static str,
    /// What terrain affects in this build.
    pub note: &'static str,
    /// `terrain.path` as written in the scenario.
    pub source: Option<String>,
    /// Formats present (`dted0`, `dted1`, `dted2`, `geotiff`).
    pub formats: Vec<String>,
    /// Selection box `[south, north, west, east]`, degrees.
    pub bounds: Option<[f64; 4]>,
    /// Finest post spacing, metres.
    pub resolution_m: Option<f64>,
    /// Total bytes of the selected tiles.
    pub bytes: u64,
    /// The selected tiles.
    pub tiles: Vec<TerrainTileReport>,
    /// Per platform, coverage of its sampled positions.
    pub platforms: Vec<PlatformCoverage>,
}

/// One selected tile in the dry run.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct TerrainTileReport {
    /// Path relative to the terrain directory.
    pub rel_path: String,
    /// Format.
    pub format: String,
    /// Latitude post spacing, arcseconds.
    pub lat_spacing_arcsec: f64,
    /// Longitude post spacing, arcseconds.
    pub lon_spacing_arcsec: f64,
    /// `msl` or `ellipsoid`.
    pub vertical_datum: String,
    /// File length.
    pub byte_len: u64,
}

/// How much of a platform's motion the terrain covers: its position sampled at
/// every bin start and at the run's end (within its trajectory's span).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct PlatformCoverage {
    /// Platform.
    pub platform: String,
    /// Trajectory kind.
    pub kind: String,
    /// Positions sampled.
    pub samples: usize,
    /// Over a height.
    pub covered: usize,
    /// Over a void post.
    pub void: usize,
    /// Outside every selected tile.
    pub outside: usize,
    /// First sample not over a height, seconds.
    pub first_gap_s: Option<f64>,
}

const TERRAIN_NOTE: &str = "AGL heights and ground platforms use the terrain; links use free space because [propagation] is omitted";
const SMOOTH_NOTE: &str =
    "no [terrain]: AGL heights are above the WGS84 ellipsoid and links are free space";

/// The terrain section, and a warning per platform that leaves coverage.
fn terrain_report(
    scenario: &Scenario,
    r: &crate::plan::ResolvedScenario,
    bin_ps: i64,
    diagnostics: &mut Vec<Diagnostic>,
) -> Result<TerrainReport, RunError> {
    let crate::terrain::ResolvedTerrain::Tiles {
        bounds,
        formats,
        resolution_m,
        tiles,
        ..
    } = &r.world.terrain
    else {
        return Ok(TerrainReport {
            status: "smooth_earth",
            note: if r.propagation.is_some() {
                "no [terrain], using the WGS84 ellipsoid for heights and propagation"
            } else {
                SMOOTH_NOTE
            },
            source: None,
            formats: Vec::new(),
            bounds: None,
            resolution_m: None,
            bytes: 0,
            tiles: Vec::new(),
            platforms: Vec::new(),
        });
    };
    let terrain = r.ground.terrain().ok_or_else(|| {
        RunError::Resolve(crate::plan::ResolveError(
            "terrain record without loaded tiles".to_owned(),
        ))
    })?;
    // Bin starts and the run end, in integer picoseconds (review fix: summing float
    // seconds could land just short of the end and count it twice).
    let mut times: Vec<i64> = Vec::new();
    let mut t = 0_i64;
    while t < r.duration_ps {
        times.push(t);
        t = t.saturating_add(bin_ps.max(1));
    }
    times.push(r.duration_ps);
    let mut platforms = Vec::new();
    for p in &r.platforms {
        let Some(traj) = r.trajectories.0.get(&p.name) else {
            continue;
        };
        let span = traj.span();
        let mut c = PlatformCoverage {
            platform: p.name.clone(),
            kind: p.kind.clone(),
            samples: 0,
            covered: 0,
            void: 0,
            outside: 0,
            first_gap_s: None,
        };
        for &tp in &times {
            let at = iqsim_core::TruthTime::from_ps(tp);
            let ts = tp as f64 / 1e12;
            if span.start.is_some_and(|s| at < s) || span.end.is_some_and(|e| at > e) {
                continue;
            }
            let g = traj
                .state_at(at)
                .and_then(|st| st.position.to_geodetic())
                .map_err(|e| {
                    RunError::Resolve(crate::plan::ResolveError(format!(
                        "platform \"{}\": {e}",
                        p.name
                    )))
                })?;
            c.samples += 1;
            match terrain.elevation(g.lat_deg(), g.lon_deg()).map_err(|e| {
                RunError::Resolve(crate::plan::ResolveError(format!("terrain: {e}")))
            })? {
                iqsim_terrain::Sample::Height(_) => c.covered += 1,
                iqsim_terrain::Sample::Void => c.void += 1,
                iqsim_terrain::Sample::Outside => c.outside += 1,
            }
            if c.covered < c.samples && c.first_gap_s.is_none() {
                c.first_gap_s = Some(ts);
            }
        }
        if c.covered < c.samples
            && let Some(sp) = scenario
                .platforms
                .iter()
                .find(|x| x.name.as_str() == p.name)
        {
            diagnostics.push(
                Diagnostic::warning(
                    sp.name.span(),
                    format!(
                        "platform \"{}\" is outside terrain coverage (or over void posts) in {} of {} sampled positions, from {:.6} s: there it has no terrain",
                        p.name,
                        c.samples - c.covered,
                        c.samples,
                        c.first_gap_s.unwrap_or(0.0)
                    ),
                )
                .with_help("add tiles that cover it to the terrain directory, or widen [terrain] bounds"),
            );
        }
        platforms.push(c);
    }
    Ok(TerrainReport {
        status: "loaded",
        note: if r.propagation.is_some() {
            "terrain supplies heights and propagation profiles"
        } else {
            TERRAIN_NOTE
        },
        source: scenario.terrain.as_ref().map(|t| t.path.get_ref().clone()),
        formats: formats.clone(),
        bounds: *bounds,
        resolution_m: Some(*resolution_m),
        bytes: tiles.iter().map(|t| t.byte_len).sum(),
        tiles: tiles
            .iter()
            .map(|t| TerrainTileReport {
                rel_path: t.rel_path.clone(),
                format: t.format.clone(),
                lat_spacing_arcsec: t.lat_spacing_arcsec,
                lon_spacing_arcsec: t.lon_spacing_arcsec,
                vertical_datum: t.vertical_datum.clone(),
                byte_len: t.byte_len,
            })
            .collect(),
        platforms,
    })
}

/// The dry-run report.
#[derive(Debug)]
pub struct DryRunReport {
    /// Scenario path as given.
    pub scenario: String,
    /// `metadata.name`.
    pub name: String,
    /// Pacing the budget was checked for.
    pub realtime: bool,
    /// Render duration, seconds.
    pub duration_s: f64,
    /// Block length, seconds.
    pub block_s: f64,
    /// Blocks.
    pub blocks: u64,
    /// Visibility bin, seconds.
    pub bin_s: f64,
    /// Every target.
    pub targets: Vec<TargetReport>,
    /// Every link (emitter channels in scene order within each target).
    pub links: Vec<LinkReport>,
    /// Emitters whose carrier is in the stop band of every target.
    pub out_of_band: Vec<String>,
    /// Terrain coverage.
    pub terrain: TerrainReport,
    /// The output budget, device transfers included.
    pub budget: Budget,
    /// The partition plan over the scenario's `[[devices]]`, when it declares any.
    pub devices: Option<DevicePlanReport>,
    /// Whether the run would keep up with real time, or why that is not known.
    pub estimate: Result<crate::estimate::Estimate, String>,
    /// Every diagnostic: lint, budget and dry-run, in source order.
    pub diagnostics: Vec<Diagnostic>,
    /// The files the diagnostics point into.
    pub sources: Sources,
}

/// The multi-device plan over the declared devices (contracts §24).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct DevicePlanReport {
    /// Per device: id, kind, throughput used (path-samples/s), load assigned.
    pub devices: Vec<DeviceLoadReport>,
    /// Per rendered stream.
    pub assignments: Vec<AssignmentReport>,
    /// The in-flight window the devices' memory allows (absent: no GPU limit).
    pub max_inflight_blocks: Option<u64>,
    /// Memory refusal under the dry run’s assumed device capacity.
    pub memory_error: Option<String>,
    #[serde(skip)]
    render_limits: BTreeMap<usize, u64>,
    /// Some device beyond 80 % of its throughput.
    pub overloaded: bool,
    /// The planner's decisions.
    pub notes: Vec<String>,
}

/// One device of a [`DevicePlanReport`].
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct DeviceLoadReport {
    /// `cpu` or `cuda:N`.
    pub id: String,
    /// `cpu` or `gpu`.
    pub kind: &'static str,
    /// Throughput planned with, path-samples per second.
    pub path_rate: f64,
    /// Load assigned, path-samples per second.
    pub load: f64,
}

/// One stream of a [`DevicePlanReport`].
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct AssignmentReport {
    /// Stream id.
    pub stream: String,
    /// Estimated load, path-samples per second.
    pub load: f64,
    /// (device, weight) parts.
    pub parts: Vec<(String, u32)>,
    /// `host` or the finalizing device.
    pub finalizer: String,
}

impl DryRunReport {
    /// Whether any diagnostic is an error.
    pub fn has_errors(&self) -> bool {
        self.diagnostics.iter().any(Diagnostic::is_error)
    }
}

/// Largest |a| of a segment, evaluated at nine evenly spaced samples.
fn segment_peak(a: &AmplitudePoly, len: u64) -> f64 {
    let last = len.saturating_sub(1);
    (0..=8_u64)
        .map(|j| f64::from(a.eval(last * j / 8).abs()))
        .fold(0.0, f64::max)
}

fn dbm(watts: f64) -> f64 {
    10.0 * libm::log10(watts) + 30.0
}

fn volts_dbm(v: f64) -> f64 {
    dbm(v * v / R0_OHM)
}

fn db20(ratio: f64) -> f64 {
    20.0 * libm::log10(ratio)
}

/// ∫|H(f)|² df over one complex sample rate, Hz (midpoint rule).
fn noise_bandwidth(h: &TapResponse, rate_hz: f64) -> f64 {
    let n = f64::from(NOISE_BANDWIDTH_POINTS);
    let df = rate_hz / n;
    (0..NOISE_BANDWIDTH_POINTS)
        .map(|i| {
            let f = -rate_hz / 2.0 + (f64::from(i) + 0.5) * df;
            let m = h.magnitude(f);
            m * m * df
        })
        .sum()
}

/// Pulse path-samples of one pulse-train segment: each pulse's extent, at most the
/// segment's length in total.
pub(crate) fn pulse_samples(wl: &BlockWorkList, index: u32, len: u64) -> u64 {
    let Some(train) = wl.trains.get(index as usize) else {
        return 0;
    };
    let first = train.first_pulse as usize;
    let pulses = wl
        .pulses
        .get(first..first + train.pulse_count as usize)
        .unwrap_or(&[]);
    let mut total = 0_u64;
    for p in pulses {
        let (on, off) = wl.tables.pulse_extent(p);
        let width = u64::try_from(off.saturating_sub(on) >> 32).unwrap_or(0) + 1;
        total = total.saturating_add(width.min(len));
    }
    total.min(len)
}

/// Seconds as text: to the microsecond (block lengths are whole samples, often
/// sub-millisecond), trailing zeros trimmed.
fn secs(x: f64) -> String {
    let t = format!("{x:.6}");
    let t = t.trim_end_matches('0').trim_end_matches('.');
    if t.is_empty() || t == "-0" {
        "0".to_owned()
    } else {
        t.to_owned()
    }
}

/// Where a stream is defined: the channel's or antenna port's name.
fn stream_span(s: &Scenario, id: &str) -> Option<std::ops::Range<usize>> {
    if let Some((rx, ch)) = id.split_once('.') {
        s.receivers
            .iter()
            .filter(|r| r.name.as_str() == rx)
            .flat_map(|r| &r.channels)
            .find(|c| c.name.as_str() == ch)
            .map(|c| c.name.span())
    } else {
        s.antenna_ports
            .iter()
            .find(|a| a.name.as_str() == id)
            .map(|a| a.name.span())
    }
}

struct LinkAcc {
    propagation: Option<PropagationReport>,
    fit: FitCounts,
    /// Per bin: the peak, when the link is in the work list at all.
    bins: Vec<Option<f64>>,
    peak_v: f64,
    visible: bool,
}

struct TargetAcc {
    paths: u64,
    paths_max: u64,
    cw: u64,
    pulse: u64,
    continuous: u64,
    dense: u64,
    aggregate_v: f64,
}

/// Runs `sim dry-run` on the scenario at `path`.
pub fn dry_run(path: &Path, options: DryRunOptions) -> Result<DryRunReport, RunError> {
    let parts = load_parts(path, &LibrarySearch::Scenario)?;
    let realtime = options
        .realtime
        .unwrap_or_else(|| iqsim_scenario::is_realtime(&parts.scenario));
    let mut diagnostics = parts.warnings.clone();
    let plan = RunPlan::new(parts.loaded.resolved.clone())?;
    let (budget, mut devices) = device_plan(&parts.scenario, &plan, realtime, &mut diagnostics)?;
    diagnostics.extend(iqsim_scenario::advise_with_budget(
        &parts.scenario,
        parts.scenario_len(),
        &budget,
    ));
    let r = &plan.resolved;
    // The survey reports a sampled source at its reference power. Build
    // realistic filter windows for that reference without opening hardware.
    if let Some(c) = crate::rx::config(r) {
        struct ReferenceTone(u64);
        impl iqsim_waveform::ContinuousSource for ReferenceTone {
            fn len(&self) -> u64 {
                self.0
            }
            fn fill(&mut self, _: u64, out: &mut [[f64; 2]]) -> Result<(), String> {
                out.fill([1., 0.]);
                Ok(())
            }
        }
        crate::rx::bind(&plan, ReferenceTone(c.samples));
        let emitter = parts
            .scenario
            .emitters
            .iter()
            .find(|e| e.sdr_rx.is_some())
            .expect("resolved RX");
        diagnostics.push(
            Diagnostic::warning(
                emitter.waveform.span(),
                "sdr_rx survey uses a full-scale tone at the configured carrier".to_owned(),
            )
            .with_help("check actual levels and spectrum in the recorded RX SigMF pair"),
        );
    }
    let mut pipeline = Pipeline::new_survey(&plan)?;
    let blocks = pipeline.block_count();
    let bin_ps = options.bin_ps.unwrap_or(DEFAULT_BIN_PS).max(1);
    let block_ps = u64::try_from(r.block_ps).unwrap_or(1).max(1);
    let bin_blocks = u64::try_from(bin_ps)
        .unwrap_or(1)
        .div_ceil(block_ps)
        .clamp(1, blocks.max(1));
    let nbins = usize::try_from(blocks.div_ceil(bin_blocks)).unwrap_or(0);
    let nemit = plan.emitters.len();
    let mut links: Vec<Vec<LinkAcc>> = (0..plan.streams.len())
        .map(|_| {
            (0..nemit)
                .map(|_| LinkAcc {
                    propagation: r.propagation.as_ref().map(|cfg| PropagationReport {
                        power_basis: "strongest_kept_ray",
                        observations: Vec::new(),
                        reflected_fit: cfg.reflection.as_ref().map(|_| FitCounts::default()),
                    }),
                    fit: FitCounts::default(),
                    bins: vec![None; nbins],
                    peak_v: 0.0,
                    visible: false,
                })
                .collect()
        })
        .collect();
    let mut targets: Vec<TargetAcc> = (0..plan.streams.len())
        .map(|_| TargetAcc {
            paths: 0,
            paths_max: 0,
            cw: 0,
            pulse: 0,
            continuous: 0,
            dense: 0,
            aggregate_v: 0.0,
        })
        .collect();
    // Per target: the tap response, and per link the response magnitude at the
    // carrier for pulsed and sampled emissions (their edge tables and resampling
    // kernels hold the response; a CW path amplitude already folds H(f_off) in).
    // Always-on links (CW, sampled sources) for the clip check.
    let always: Vec<bool> = plan
        .emitters
        .iter()
        .map(|e| {
            matches!(
                e.waveform,
                crate::scene::StaticWaveform::Cw | crate::scene::StaticWaveform::Continuous(_)
            )
        })
        .collect();
    let mut responses = Vec::with_capacity(plan.streams.len());
    let mut gains = Vec::with_capacity(plan.streams.len());
    for s in &plan.streams {
        let h = TapResponse::new(
            s.target.kind,
            s.target.response,
            s.target.rate,
            s.target.center_uhz,
        )
        .map_err(crate::scene::SceneError::Response)?;
        gains.push(
            plan.emitters
                .iter()
                .map(|e| match e.waveform {
                    crate::scene::StaticWaveform::Cw => 1.0,
                    _ => h.magnitude((e.carrier_uhz - s.target.center_uhz) as f64 / 1e6),
                })
                .collect::<Vec<f64>>(),
        );
        responses.push(h);
    }
    let mut survey = crate::estimate::Survey::new(&plan, &pipeline, pipeline.block_count());
    while let Some(mut blocks) = pipeline.survey_step()? {
        survey.push(
            blocks
                .iter_mut()
                .map(|b| (b.stream, core::mem::take(&mut b.work))),
        );
        for block in blocks {
            let (i, wl, log) = (block.stream, block.list, block.log);
            if let Some(report) = &mut devices
                && report.memory_error.is_none()
                && let Some(&limit) = report.render_limits.get(&i)
                && crate::partition::render_bytes(&wl) > limit
            {
                let message = format!(
                    "stream {} block {} exceeds the GPU render allocation of {limit} bytes per part",
                    plan.streams[i].resolved.id, wl.block
                );
                diagnostics.push(
                    Diagnostic::new(parts.scenario.devices[0].name.span(), message.clone())
                        .with_help("shorten render.block or reduce the source count"),
                );
                report.memory_error = Some(message);
                report.max_inflight_blocks = None;
            }
            let bin = usize::try_from(wl.block / bin_blocks)
                .unwrap_or(0)
                .min(nbins - 1);
            // Fit counts: every fitted path, rendered or not.
            for p in &log.paths {
                if p.link >= nemit {
                    continue;
                }
                let l = &mut links[i][p.link];
                l.fit.record(&p.fit);
                if let Some(report) = &mut l.propagation {
                    report.observations.extend_from_slice(&p.observations);
                    if let (Some(counts), Some(ray)) = (&mut report.reflected_fit, &p.reflected) {
                        counts.record(ray);
                        l.fit.record(ray);
                    }
                }
            }
            // Visibility and power: only the segments the work list keeps (active,
            // not culled), mapped to their emitter through the scene link that
            // built them (`coord_source`).
            let mut block_peak: BTreeMap<usize, [f64; 2]> = BTreeMap::new();
            for (seg, &reflected) in wl.paths.iter().zip(&log.reflected_segments) {
                let Some(p) = log.paths.get(seg.coord_source as usize) else {
                    continue;
                };
                if p.link >= nemit {
                    continue;
                }
                let v = segment_peak(&seg.amplitude, u64::from(seg.len)) * gains[i][p.link];
                let e = &mut block_peak.entry(p.link).or_default()[usize::from(reflected)];
                *e = e.max(v);
            }
            // Always-on signals (CW, sampled sources) sum; of pulsed links only the
            // strongest counts, since short pulses of independent emitters rarely meet.
            let mut always_on = 0.0;
            let mut pulsed = 0.0_f64;
            for (&k, &[direct, reflected]) in &block_peak {
                // Report a single-ray level, but allow constructive interference for clipping.
                let peak = direct.max(reflected);
                let combined = direct + reflected;
                if always[k] {
                    always_on += combined;
                } else {
                    pulsed = pulsed.max(combined);
                }
                let l = &mut links[i][k];
                l.bins[bin] = Some(l.bins[bin].unwrap_or(0.0).max(peak));
                l.peak_v = l.peak_v.max(peak);
                l.visible = true;
            }
            let t = &mut targets[i];
            t.aggregate_v = t.aggregate_v.max(always_on + pulsed);
            let n = wl.paths.len() as u64;
            t.paths += n;
            t.paths_max = t.paths_max.max(n);
            for seg in &wl.paths {
                let len = u64::from(seg.len);
                t.dense += len;
                match seg.emission.kind {
                    EMISSION_CW => t.cw += len,
                    EMISSION_CONTINUOUS => t.continuous += len,
                    EMISSION_PULSE_TRAIN => t.pulse += pulse_samples(&wl, seg.emission.index, len),
                    _ => {}
                }
            }
        }
    }
    let duration_s = r.duration_ps as f64 / 1e12;
    let block_s = r.block_ps as f64 / 1e12;
    let bin_s = (bin_blocks as f64 * block_s).min(duration_s);
    let scenario = &parts.scenario;
    let mut target_reports = Vec::new();
    let mut link_reports = Vec::new();
    // Emitter channel → in-band targets it never reached.
    let mut silent: BTreeMap<usize, Vec<String>> = BTreeMap::new();
    for (i, s) in plan.streams.iter().enumerate() {
        let res = &s.resolved;
        let rate_hz = res.rate_num as f64 / res.rate_den as f64;
        let v_fs = res.full_scale_volts;
        let noise = res.chain.filter(|c| c.thermal_noise).map(|c| {
            let bn = noise_bandwidth(&responses[i], rate_hz);
            let nf = c.front_end.map_or(0.0, |f| f.noise_figure_db);
            let watts = BOLTZMANN * T0_K * libm::pow(10.0, nf / 10.0) * bn;
            (dbm(watts), bn, nf, watts)
        });
        let t = &targets[i];
        let mut fit = FitCounts::default();
        for (k, l) in links[i].drain(..).enumerate() {
            fit.add(&l.fit);
            let carrier = plan.emitters[k].carrier_uhz;
            let offset = carrier - res.center_uhz;
            let band = if offset.unsigned_abs() <= res.response.passband_edge_uhz.unsigned_abs() {
                "pass"
            } else if offset.unsigned_abs() < res.response.stopband_edge_uhz.unsigned_abs() {
                "transition"
            } else {
                "stop"
            };
            let mut visible: Vec<[f64; 2]> = Vec::new();
            let mut visible_bins = 0_u64;
            for (b, v) in l.bins.iter().enumerate() {
                if v.is_none() {
                    continue;
                }
                visible_bins += 1;
                let from = (b as u64 * bin_blocks) as f64 * block_s;
                let to =
                    (((b as u64 + 1) * bin_blocks).min(blocks) as f64 * block_s).min(duration_s);
                match visible.last_mut() {
                    Some([_, end]) if *end == from => *end = to,
                    _ => visible.push([from, to]),
                }
            }
            let visible_s = visible.iter().map(|[a, b]| b - a).sum();
            let peak = (l.visible && l.peak_v > 0.0).then_some(l.peak_v);
            link_reports.push(LinkReport {
                propagation: l.propagation,
                emitter: plan.channel_name(k),
                stream: res.id.clone(),
                band,
                offset_hz: offset as f64 / 1e6,
                visible_s,
                visible,
                peak_power_dbm: peak.map(volts_dbm),
                peak_snr_db: peak
                    .zip(noise)
                    .map(|(v, (_, _, _, n))| 10.0 * libm::log10(v * v / R0_OHM / n)),
                peak_dbfs: peak.map(|v| db20(v / v_fs)),
                bins_dbm: l
                    .bins
                    .iter()
                    .map(|v| v.filter(|&v| v > 0.0).map(volts_dbm))
                    .collect(),
                fit: l.fit,
            });
            // An in-band link that never shows is worth a word (control channels too).
            if band != "stop" && !l.visible && visible_bins == 0 {
                silent.entry(k).or_default().push(res.id.clone());
            }
        }
        let aggregate_peak_dbfs = (t.aggregate_v > 0.0).then(|| db20(t.aggregate_v / v_fs));
        if let Some(over) = aggregate_peak_dbfs.filter(|&x| x > 0.0)
            && let Some(span) = stream_span(scenario, &res.id)
        {
            let d = if res.tap == "antenna_port" {
                Diagnostic::warning(
                    span,
                    format!(
                        "the signals at antenna port {} can reach {over:+.1} dBFS: the run fails if a sample exceeds the port's full scale",
                        res.id
                    ),
                )
                .with_help(format!(
                    "raise the antenna port's full_scale by at least {:.1} dB (always-on signals summed with the strongest pulse; phases may keep the actual peak lower)",
                    over
                ))
            } else {
                Diagnostic::warning(
                    span,
                    format!(
                        "the signals at {} can reach {over:+.1} dBFS at the ADC: the receiver may clip (clips are counted, not fatal)",
                        res.id
                    ),
                )
                .with_help(format!(
                    "lower front_end.gain or raise adc.full_scale by at least {over:.1} dB (always-on signals summed with the strongest pulse; phases may keep the actual peak lower)"
                ))
            };
            diagnostics.push(d);
        }
        let per_s = |x: u64| x as f64 / duration_s;
        target_reports.push(TargetReport {
            stream: res.id.clone(),
            tap: res.tap.clone(),
            center_hz: res.center_uhz as f64 / 1e6,
            rate_sps: rate_hz,
            passband_edge_hz: res.response.passband_edge_uhz as f64 / 1e6,
            stopband_edge_hz: res.response.stopband_edge_uhz as f64 / 1e6,
            full_scale_dbm: volts_dbm(v_fs),
            noise_floor_dbm: noise.map(|n| n.0),
            noise_bandwidth_hz: noise.map(|n| n.1),
            noise_figure_db: noise.map(|n| n.2),
            aggregate_peak_dbfs,
            fit,
            cost: RenderCost {
                paths_per_block_mean: if blocks > 0 {
                    t.paths as f64 / blocks as f64
                } else {
                    0.0
                },
                paths_per_block_max: t.paths_max,
                cw_path_samples_per_s: per_s(t.cw),
                pulse_path_samples_per_s: per_s(t.pulse),
                continuous_path_samples_per_s: per_s(t.continuous),
                dense_path_samples_per_s: per_s(t.dense),
                samples_per_s: per_s(res.sample_count),
            },
        });
    }
    for (k, streams) in &silent {
        let (e, ch) = plan.channels[*k];
        let name = &r.emitters[e].name;
        let Some(se) = scenario
            .emitters
            .iter()
            .find(|x| x.name.as_str() == name.as_str())
        else {
            continue;
        };
        let what = if ch == 0 {
            format!("emitter \"{name}\"")
        } else {
            format!("emitter channel \"{}\"", plan.channel_name(*k))
        };
        let responder = se.mode_ac_transponder.is_some()
            && !scenario
                .emitters
                .iter()
                .any(|x| x.ssr_interrogator.is_some());
        let help = if responder {
            "it is a transponder and no interrogator in the scenario triggers it: add an SSR interrogator ([emitters.ssr_interrogator]) in range, or remove it".to_owned()
        } else {
            "if it should be heard there, check its power, start time and behavior (a responder transmits only when triggered), the range, and both antennas' patterns and pointing".to_owned()
        };
        diagnostics.push(
            Diagnostic::warning(
                se.name.span(),
                format!(
                    "{what} is in the band of {} but never reaches {} above ¼ LSB during the run",
                    streams.join(", "),
                    if streams.len() == 1 { "it" } else { "them" }
                ),
            )
            .with_help(help),
        );
    }
    // Emitters (primary channel) in no target's passband or transition band.
    let mut out_of_band = Vec::new();
    for (e, emitter) in r.emitters.iter().enumerate() {
        let Some(k) = plan.channels.iter().position(|&(x, ch)| x == e && ch == 0) else {
            continue;
        };
        let heard = link_reports
            .iter()
            .filter(|l| l.emitter == plan.channel_name(k))
            .any(|l| l.band != "stop");
        // A translated carrier can reach a sink even if every direct
        // receiver rejects its original frequency. Only named edges count.
        let uplink = r.relay_order.iter().any(|&i| {
            crate::relay::config(&r.emitters[i]).is_some_and(|node| {
                node.inputs.contains(&emitter.name)
                    && emitter.carrier_uhz.abs_diff(node.center_uhz)
                        < node.receive.stopband_edge_uhz.unsigned_abs()
            })
        });
        if heard || uplink || plan.streams.is_empty() {
            continue;
        }
        out_of_band.push(emitter.name.clone());
        if let Some(se) = scenario
            .emitters
            .iter()
            .find(|x| x.name.as_str() == emitter.name)
        {
            let nearest = plan
                .streams
                .iter()
                .map(|s| {
                    let off = (plan.emitters[k].carrier_uhz - s.resolved.center_uhz).unsigned_abs();
                    (
                        off.saturating_sub(s.resolved.response.passband_edge_uhz.unsigned_abs()),
                        s,
                    )
                })
                .min_by_key(|(d, _)| *d);
            let mut help = "move `frequency` into a target's passband, or add a channel or antenna port centred near it".to_owned();
            if let Some((d, s)) = nearest {
                let _ = write!(
                    help,
                    "\nnearest: {} at {:.3} MHz, passband ±{:.3} MHz, {:.3} MHz beyond its edge",
                    s.resolved.id,
                    s.resolved.center_uhz as f64 / 1e12,
                    s.resolved.response.passband_edge_uhz as f64 / 1e12,
                    d as f64 / 1e12
                );
            }
            diagnostics.push(
                Diagnostic::warning(
                    se.frequency.span(),
                    format!(
                        "emitter \"{}\" at {:.3} MHz is in the stop band of every receiver channel and antenna port: it reaches them only at least {:.0} dB down",
                        emitter.name,
                        emitter.carrier_uhz as f64 / 1e12,
                        plan.streams
                            .iter()
                            .map(|s| s.resolved.response.stopband_atten_mdb)
                            .min()
                            .unwrap_or(0) as f64
                            / 1000.0
                    ),
                )
                .with_help(help),
            );
        }
    }
    let terrain = terrain_report(
        &parts.scenario,
        r,
        i64::try_from(bin_blocks.saturating_mul(block_ps)).unwrap_or(i64::MAX),
        &mut diagnostics,
    )?;
    diagnostics.sort_by_key(|d| {
        d.span
            .as_ref()
            .map_or((usize::MAX, 0), |s| (s.start, s.end))
    });
    Ok(DryRunReport {
        scenario: path.display().to_string(),
        name: r.name.clone(),
        realtime,
        duration_s,
        block_s,
        blocks,
        bin_s,
        targets: target_reports,
        links: link_reports,
        out_of_band,
        terrain,
        estimate: estimate_for(&parts.scenario, &plan, &survey, &budget, &options),
        budget,
        devices,
        diagnostics,
        sources: parts.sources,
    })
}

/// Check propagation materials and declared devices without surveying the
/// scenario or opening devices. Device planning includes material resolution.
pub fn lint_advisories(
    scenario: &Scenario,
    base: &Path,
    len: usize,
    realtime: bool,
) -> Result<Vec<Diagnostic>, RunError> {
    let mut diagnostics = crate::hil::lint_hil(scenario, base);
    let atmosphere = crate::atmosphere::lint_atmosphere(scenario, base);
    if atmosphere.iter().any(Diagnostic::is_error) {
        // Preserve source spans and help before device planning re-resolves the run.
        diagnostics.extend(atmosphere);
        return Ok(diagnostics);
    }
    diagnostics.extend(atmosphere);
    let gnss = crate::gnss::lint_gnss(scenario, base);
    let failed = gnss.iter().any(Diagnostic::is_error);
    diagnostics.extend(gnss);
    if failed {
        return Ok(diagnostics);
    }
    if scenario.devices.is_empty() && !scenario.emitters.iter().any(|e| e.sdr_rx.is_some()) {
        diagnostics.extend(crate::propagation::lint_material(scenario, base));
        diagnostics.extend(iqsim_scenario::advise(scenario, len, realtime));
        return Ok(diagnostics);
    }
    let plan = RunPlan::for_lint(crate::resolve(scenario, base)?)?;
    let (budget, _) = device_plan(scenario, &plan, realtime, &mut diagnostics)?;
    diagnostics.extend(iqsim_scenario::advise_with_budget(scenario, len, &budget));
    Ok(diagnostics)
}

fn device_plan(
    scenario: &Scenario,
    plan: &RunPlan,
    realtime: bool,
    diagnostics: &mut Vec<Diagnostic>,
) -> Result<(Budget, Option<DevicePlanReport>), RunError> {
    use crate::partition::{
        FinalizePolicy, PartitionPolicy, channel_spec, declared_specs, plan_memory,
        plan_partitions, stream_loads, transfers,
    };
    use iqsim_render::device::Finalizer;
    let declared = crate::partition::declared_devices(scenario);
    if declared.is_empty() {
        return Ok((budget::budget(scenario, realtime), None));
    }
    let workers = crate::offline::RunOptions::default().threads;
    let specs = declared_specs(&declared, workers);
    let loads = stream_loads(plan);
    let rendered: Vec<usize> = (0..plan.streams.len())
        .filter(|&i| !plan.streams[i].resolved.sinks.is_empty())
        .collect();
    let channels: Vec<_> = rendered
        .iter()
        .map(|&i| channel_spec(plan, i, loads[i]))
        .collect();
    let p = plan_partitions(
        &specs,
        &channels,
        PartitionPolicy::Auto,
        FinalizePolicy::Owner,
        &|traffic| crate::partition::overloads(scenario, traffic),
    )
    .map_err(RunError::Budget)?;
    let mut memory_error = None;
    let max_inflight_blocks = match plan_memory(&specs, &channels, &p.assignments, workers) {
        Ok(m) => (m.max_inflight_blocks != usize::MAX).then_some(m.max_inflight_blocks as u64),
        Err(e) => {
            diagnostics.push(
                Diagnostic::new(scenario.devices[0].name.span(), e.clone())
                    .with_help("shorten render.block or reduce the number of channels per GPU"),
            );
            memory_error = Some(e);
            None
        }
    };
    let traffic: Vec<budget::DeviceTraffic> = channels
        .iter()
        .zip(&p.assignments)
        .flat_map(|(c, a)| transfers(&specs, c, a))
        .collect();
    let with = budget::budget_with(scenario, realtime, traffic);
    let report = DevicePlanReport {
        devices: specs
            .iter()
            .zip(&p.device_load)
            .map(|(d, l)| DeviceLoadReport {
                id: d.id.clone(),
                kind: d.kind.name(),
                path_rate: d.path_rate,
                load: *l,
            })
            .collect(),
        assignments: channels
            .iter()
            .zip(&p.assignments)
            .map(|(c, a)| AssignmentReport {
                stream: c.stream.clone(),
                load: c.load,
                parts: a
                    .parts
                    .iter()
                    .map(|x| (specs[x.device].id.clone(), x.weight))
                    .collect(),
                finalizer: match a.finalizer {
                    Finalizer::Host => "host".to_owned(),
                    Finalizer::Device(d) => specs[d].id.clone(),
                },
            })
            .collect(),
        max_inflight_blocks,
        overloaded: p.overloaded,
        notes: p.notes,
        memory_error,
        render_limits: rendered
            .iter()
            .zip(&channels)
            .zip(&p.assignments)
            .filter(|(_, a)| {
                a.parts
                    .iter()
                    .any(|p| specs[p.device].kind == iqsim_render::device::DeviceKind::Gpu)
            })
            .map(|((&i, c), _)| (i, c.render_limit()))
            .collect(),
    };
    Ok((with, Some(report)))
}

/// The estimate on the machine that `options` describe.
fn estimate_for(
    scenario: &Scenario,
    plan: &RunPlan,
    survey: &crate::estimate::Survey,
    budget: &Budget,
    options: &DryRunOptions,
) -> Result<crate::estimate::Estimate, String> {
    use crate::estimate::{Machine, estimate};
    use crate::partition::{
        DeclaredDevice, FinalizePolicy, PartitionPolicy, channel_spec, declared_devices,
        declared_specs, plan_memory, plan_partitions, stream_loads,
    };
    let profile = options.profile.as_ref();
    let threads = options
        .threads
        .unwrap_or_else(|| profile.map_or(8, |p| p.threads));
    let named = |names: &mut dyn Iterator<Item = &String>| -> Vec<DeclaredDevice> {
        names
            .map(|name| DeclaredDevice {
                name: name.clone(),
                ..DeclaredDevice::default()
            })
            .collect()
    };
    let declared = match &options.devices {
        Some(ids) => named(&mut ids.iter()),
        None => {
            let declared = declared_devices(scenario);
            if declared.is_empty() {
                named(&mut profile.iter().flat_map(|p| &p.gpus).map(|g| &g.id))
            } else {
                declared
            }
        }
    };
    let machine = Machine::cpu(profile, threads, survey.streams.len()).with_budget(budget);
    if declared.iter().all(|d| d.name == "cpu") {
        return Ok(estimate(survey, &machine));
    }
    let mut specs = declared_specs(&declared, threads);
    for s in &mut specs {
        if let Some(g) = profile.and_then(|p| p.gpus.iter().find(|g| g.id == s.id)) {
            s.memory_bytes = Some(g.memory_bytes);
        }
    }
    let loads = stream_loads(plan);
    let channels: Vec<_> = (0..plan.streams.len())
        .filter(|&i| !plan.streams[i].resolved.sinks.is_empty())
        .map(|i| channel_spec(plan, i, loads[i]))
        .collect();
    let p = plan_partitions(
        &specs,
        &channels,
        PartitionPolicy::Auto,
        FinalizePolicy::Owner,
        &|traffic| crate::partition::overloads(scenario, traffic),
    )?;
    let memory = plan_memory(&specs, &channels, &p.assignments, threads)?;
    let machine = machine.with_devices(profile, &specs, &p.assignments, Some(&memory));
    Ok(estimate(survey, &machine))
}

/// A column-aligned table, every line indented by two.
fn table(rows: &[Vec<String>]) -> String {
    let columns = rows.iter().map(Vec::len).max().unwrap_or(0);
    let widths: Vec<usize> = (0..columns)
        .map(|c| {
            rows.iter()
                .filter_map(|r| r.get(c))
                .map(|x| x.chars().count())
                .max()
                .unwrap_or(0)
        })
        .collect();
    let mut out = String::new();
    for r in rows {
        let mut line = String::from("  ");
        for (c, cell) in r.iter().enumerate() {
            line.push_str(cell);
            if c + 1 < r.len() {
                line.push_str(&" ".repeat(widths[c] - cell.chars().count() + 2));
            }
        }
        out.push_str(line.trim_end());
        out.push('\n');
    }
    out
}

/// Samples per second with an SI prefix: `10 MS/s`, `1.23 GS/s`.
fn format_sps(x: f64) -> String {
    budget::format_bps(x).replace("b/s", "S/s")
}

fn opt(x: Option<f64>, f: impl Fn(f64) -> String) -> String {
    x.map_or("-".to_owned(), f)
}

impl DryRunReport {
    fn write_terrain(&self, out: &mut String) {
        let t = &self.terrain;
        if t.status == "smooth_earth" {
            let _ = writeln!(out, "Terrain coverage: smooth Earth ({})", t.note);
            return;
        }
        let mut spacings: Vec<String> = t
            .tiles
            .iter()
            .map(|x| {
                format!(
                    "{} {}″×{}″",
                    x.format, x.lat_spacing_arcsec, x.lon_spacing_arcsec
                )
            })
            .collect();
        spacings.sort();
        spacings.dedup();
        let _ = writeln!(
            out,
            "Terrain coverage: {} ({} tile{}, {:.1} MiB; {}; finest post spacing {:.1} m){}",
            t.source.as_deref().unwrap_or("-"),
            t.tiles.len(),
            if t.tiles.len() == 1 { "" } else { "s" },
            t.bytes as f64 / f64::from(1_u32 << 20),
            spacings.join(", "),
            t.resolution_m.unwrap_or(0.0),
            t.bounds.map_or(String::new(), |b| format!(
                ", bounds {}° to {}° N, {}° to {}° E",
                b[0], b[1], b[2], b[3]
            ))
        );
        let mut rows = vec![vec![
            "  tile".to_owned(),
            "format".to_owned(),
            "spacing".to_owned(),
            "vertical".to_owned(),
        ]];
        for x in &t.tiles {
            rows.push(vec![
                format!("  {}", x.rel_path),
                x.format.clone(),
                format!("{}″×{}″", x.lat_spacing_arcsec, x.lon_spacing_arcsec),
                x.vertical_datum.clone(),
            ]);
        }
        out.push_str(&table(&rows));
        let mut rows = vec![vec![
            "  platform".to_owned(),
            "kind".to_owned(),
            "samples".to_owned(),
            "covered".to_owned(),
            "void".to_owned(),
            "outside".to_owned(),
            "first gap".to_owned(),
        ]];
        for p in &t.platforms {
            rows.push(vec![
                format!("  {}", p.platform),
                p.kind.clone(),
                p.samples.to_string(),
                p.covered.to_string(),
                p.void.to_string(),
                p.outside.to_string(),
                opt(p.first_gap_s, |s| format!("{s:.6} s")),
            ]);
        }
        out.push_str(&table(&rows));
        let _ = writeln!(out, "  {}", t.note);
    }

    /// The terminal summary.
    pub fn text(&self) -> String {
        let mut out = String::new();
        let mode = if self.realtime {
            "real time"
        } else {
            "offline"
        };
        let _ = writeln!(
            out,
            "Dry run of {} (\"{}\"): {} s, {} blocks of {} ms, budget for {mode}; behavior and geometry only, no IQ rendered\n",
            self.scenario,
            self.name,
            secs(self.duration_s),
            self.blocks,
            secs(self.block_s * 1e3)
        );
        out.push_str("Targets\n");
        let mut rows = vec![
            [
                "stream",
                "tap",
                "centre",
                "rate",
                "passband",
                "noise floor",
                "NF",
                "full scale",
                "peak",
            ]
            .map(str::to_owned)
            .to_vec(),
        ];
        for t in &self.targets {
            rows.push(vec![
                t.stream.clone(),
                t.tap.replace('_', " "),
                format!("{:.3} MHz", t.center_hz / 1e6),
                format_sps(t.rate_sps),
                format!("±{:.3} MHz", t.passband_edge_hz / 1e6),
                opt(t.noise_floor_dbm, |x| format!("{x:.1} dBm")),
                opt(t.noise_figure_db, |x| format!("{x:.1} dB")),
                format!("{:.1} dBm", t.full_scale_dbm),
                opt(t.aggregate_peak_dbfs, |x| format!("{x:+.1} dBFS")),
            ]);
        }
        out.push_str(&table(&rows));
        let _ = writeln!(
            out,
            "\nLinks (visible: rendered above ¼ LSB, in {} s bins; power at the target's reference plane; SNR against thermal noise)",
            secs(self.bin_s)
        );
        let mut rows = vec![
            [
                "emitter",
                "target",
                "band",
                "offset",
                "visible",
                "peak power",
                "peak SNR",
                "peak",
            ]
            .map(str::to_owned)
            .to_vec(),
        ];
        for l in &self.links {
            let visible = if l.visible.is_empty() {
                "never".to_owned()
            } else {
                l.visible
                    .iter()
                    .map(|[a, b]| format!("{}–{} s", secs(*a), secs(*b)))
                    .collect::<Vec<_>>()
                    .join(", ")
            };
            rows.push(vec![
                l.emitter.clone(),
                l.stream.clone(),
                l.band.to_owned(),
                format!("{:+.3} MHz", l.offset_hz / 1e6),
                visible,
                // Rendered, but the carrier's narrowband level is nil: only the
                // pulse edges' stop-band transients reach the target.
                match l.peak_power_dbm {
                    None if !l.visible.is_empty() => "edges only".to_owned(),
                    p => opt(p, |x| format!("{x:.1} dBm")),
                },
                opt(l.peak_snr_db, |x| format!("{x:.1} dB")),
                opt(l.peak_dbfs, |x| format!("{x:+.1} dBFS")),
            ]);
        }
        out.push_str(&table(&rows));
        let _ = writeln!(
            out,
            "\nEmitters in every target's stop band: {}",
            if self.out_of_band.is_empty() {
                "none".to_owned()
            } else {
                self.out_of_band.join(", ")
            }
        );
        self.write_terrain(&mut out);
        let propagation = self.links.iter().any(|l| l.propagation.is_some());
        if propagation {
            out.push_str("\nPropagation (geometry before culling, sampled at interval starts)\nLink power and SNR use the strongest kept ray. Clip estimates sum ray peak voltages.\n");
            let mut rows = vec![
                [
                    "emitter",
                    "target",
                    "samples [start,end)",
                    "direct",
                    "diffraction dB",
                    "direct ns",
                    "reflected ns",
                ]
                .map(str::to_owned)
                .to_vec(),
            ];
            for link in &self.links {
                let Some(report) = &link.propagation else {
                    continue;
                };
                for o in &report.observations {
                    rows.push(vec![
                        link.emitter.clone(),
                        link.stream.clone(),
                        format!("[{},{})", o.first, o.end),
                        if o.obstructed { "obstructed" } else { "clear" }.into(),
                        format!("{:.3}", o.diffraction_loss_db),
                        format!("{:.6}", o.direct_delay_s * 1e9),
                        match o.reflected_delay_s {
                            Some(t) => format!("{:.6}", t * 1e9),
                            None if report.reflected_fit.is_some() => "absent".into(),
                            None => "disabled".into(),
                        },
                    ]);
                }
            }
            out.push_str(&table(&rows));
        }
        out.push_str("\nGeometry fits (per target, all links)\n");
        let mut reasons = vec![
            "rx_knot",
            "tx_knot",
            "refine",
            "blockage",
            "pattern_region",
            "boundary",
        ];
        if propagation {
            reasons.extend([
                "los_crossing",
                "terrain_update",
                "reflection_appears",
                "reflection_disappears",
                "reflection_switch",
            ]);
        }
        let mut rows = vec![
            ["target", "path-blocks", "segments"]
                .iter()
                .chain(reasons.iter())
                .map(|s| (*s).to_owned())
                .collect::<Vec<_>>(),
        ];
        for t in &self.targets {
            let mut row = vec![
                t.stream.clone(),
                t.fit.path_blocks.to_string(),
                t.fit.segments.to_string(),
            ];
            row.extend(
                reasons
                    .iter()
                    .map(|r| t.fit.splits.get(r).copied().unwrap_or(0).to_string()),
            );
            rows.push(row);
        }
        out.push_str(&table(&rows));
        out.push_str("\nRender cost (estimate, per second of scenario; pulses counted within their extents)\n");
        let mut rows = vec![
            [
                "target",
                "paths/block",
                "max",
                "CW",
                "pulse",
                "sampled",
                "total",
                "dense",
                "output",
            ]
            .map(str::to_owned)
            .to_vec(),
        ];
        let mut total = 0.0;
        let mut dense = 0.0;
        for t in &self.targets {
            let c = &t.cost;
            total += c.path_samples_per_s();
            dense += c.dense_path_samples_per_s;
            rows.push(vec![
                t.stream.clone(),
                format!("{:.2}", c.paths_per_block_mean),
                c.paths_per_block_max.to_string(),
                format_sps(c.cw_path_samples_per_s),
                format_sps(c.pulse_path_samples_per_s),
                format_sps(c.continuous_path_samples_per_s),
                format_sps(c.path_samples_per_s()),
                format_sps(c.dense_path_samples_per_s),
                format_sps(c.samples_per_s),
            ]);
        }
        out.push_str(&table(&rows));
        let _ = writeln!(
            out,
            "  all targets: {} path-samples per second of scenario ({} dense)\n",
            format_sps(total),
            format_sps(dense)
        );
        if let Some(d) = &self.devices {
            out.push_str("Devices (the scenario's [[devices]]; estimated loads, contracts §24)\n");
            let mut rows = vec![vec![
                "device".to_owned(),
                "kind".to_owned(),
                "path-samples/s".to_owned(),
                "assigned".to_owned(),
            ]];
            for x in &d.devices {
                rows.push(vec![
                    x.id.clone(),
                    x.kind.to_owned(),
                    format_sps(x.path_rate),
                    format_sps(x.load),
                ]);
            }
            out.push_str(&table(&rows));
            let mut rows = vec![vec![
                "stream".to_owned(),
                "load".to_owned(),
                "parts".to_owned(),
                "finalized on".to_owned(),
            ]];
            for a in &d.assignments {
                rows.push(vec![
                    a.stream.clone(),
                    format_sps(a.load),
                    a.parts
                        .iter()
                        .map(|(id, w)| {
                            if a.parts.len() == 1 {
                                id.clone()
                            } else {
                                format!("{id}×{w}")
                            }
                        })
                        .collect::<Vec<_>>()
                        .join(" + "),
                    a.finalizer.clone(),
                ]);
            }
            out.push_str(&table(&rows));
            if let Some(n) = d.max_inflight_blocks {
                let _ = writeln!(
                    out,
                    "  in-flight window limited by device memory to {n} blocks"
                );
            }
            for n in &d.notes {
                let _ = writeln!(out, "  {n}");
            }
            out.push('\n');
        }
        out.push_str(&self.budget.summary());
        let basis = self.estimate.as_ref().map_or("no estimate", |e| e.basis());
        let _ = writeln!(out, "\nReal time ({basis}; contracts §34)");
        match &self.estimate {
            Ok(e) => out.push_str(&e.text()),
            Err(e) => {
                let _ = writeln!(out, "  {e}");
            }
        }
        out.push_str(&self.diagnostics_text());
        out
    }

    /// The rendered diagnostics and the count line.
    pub fn diagnostics_text(&self) -> String {
        let mut out = String::new();
        if !self.diagnostics.is_empty() {
            out.push_str("\nDiagnostics\n");
            for d in &self.diagnostics {
                out.push_str(&self.sources.render(d));
            }
        }
        let errors = self.diagnostics.iter().filter(|d| d.is_error()).count();
        let warnings = self.diagnostics.len() - errors;
        let plural = |n: usize, w: &str| format!("{n} {w}{}", if n == 1 { "" } else { "s" });
        let _ = writeln!(
            out,
            "\n{}: {}, {}",
            self.scenario,
            plural(errors, "error"),
            plural(warnings, "warning")
        );
        out
    }

    /// The report as JSON.
    pub fn json(&self) -> Value {
        let b = &self.budget;
        let sinks: Vec<Value> = b
            .sinks
            .iter()
            .map(|k| {
                json!({
                    "name": k.name,
                    "kind": budget::sink_kind_name(k.kind),
                    "transport": k.transport.name(),
                    "streams": k.streams.iter().map(|s| json!({
                        "stream": s.stream,
                        "rate_sps": s.rate.0 as f64 / s.rate.1 as f64,
                        "payload_bps": s.payload_bps,
                    })).collect::<Vec<_>>(),
                    "copies": k.copies,
                    "payload_bps": k.payload_bps,
                    "overhead_bps": k.overhead_bps(),
                    "out_bps": k.out_bps,
                    "in_bps": k.in_bps,
                    "resources": k.resources,
                    "notes": k.notes,
                })
            })
            .collect();
        let resources: Vec<Value> = b
            .resources
            .iter()
            .map(|r| {
                let (status, use_fraction) = match r.status {
                    budget::ResourceStatus::Unused => ("unused", None),
                    budget::ResourceStatus::Unverified => ("unverified", None),
                    budget::ResourceStatus::Ok(x) => ("ok", Some(x)),
                    budget::ResourceStatus::Over(x) => ("over", Some(x)),
                };
                json!({
                    "name": r.name,
                    "capacity_bps": r.capacity_bps,
                    "headroom": r.headroom,
                    "usable_bps": r.usable_bps,
                    "per_direction": r.duplex,
                    "out_bps": r.out_bps,
                    "in_bps": r.in_bps,
                    "needed_bps": r.needed_bps(),
                    "use": use_fraction,
                    "status": status,
                    "contributions": r.contributions.iter().map(|(n, o, i)| json!({
                        "name": n, "out_bps": o, "in_bps": i,
                    })).collect::<Vec<_>>(),
                })
            })
            .collect();
        let diagnostics: Vec<Value> = self
            .diagnostics
            .iter()
            .map(|d| {
                let location = self
                    .sources
                    .location(d)
                    .map(|(f, l, c)| json!({ "file": f, "line": l, "column": c }));
                json!({
                    "severity": d.severity.label(),
                    "message": d.message,
                    "location": location,
                    "help": d.help,
                    "rendered": self.sources.render(d),
                })
            })
            .collect();
        json!({
            "schema": "iqsim-dry-run/1",
            "scenario": self.scenario,
            "name": self.name,
            "pacing": if self.realtime { "realtime" } else { "offline" },
            "duration_s": self.duration_s,
            "block_s": self.block_s,
            "blocks": self.blocks,
            "bin_s": self.bin_s,
            "targets": self.targets,
            "links": self.links,
            "out_of_band": self.out_of_band,
            "terrain": self.terrain,
            "budget": {
                "sinks": sinks,
                "resources": resources,
                "transfers": b.transfers.iter().map(|t| json!({
                    "resources": t.resources, "device": t.device, "stream": t.stream,
                    "kind": t.kind.name(), "out_bps": t.out_bps, "in_bps": t.in_bps,
                })).collect::<Vec<_>>(),
            },
            "devices": self.devices,
            "estimate": match &self.estimate {
                Ok(e) => json!(e),
                Err(e) => json!({ "error": e }),
            },
            "diagnostics": diagnostics,
            "errors": self.diagnostics.iter().filter(|d| d.is_error()).count(),
            "warnings": self.diagnostics.iter().filter(|d| !d.is_error()).count(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn infeasible_device_memory_has_an_error_and_distinct_status() {
        let base = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
        let src = format!(
            "{}\n[[devices]]\nname = \"cuda:0\"\n",
            include_str!("../../../examples/iq_file.toml")
        );
        let scenario = iqsim_scenario::load(&src, "test", &base, &LibrarySearch::Scenario)
            .result
            .unwrap()
            .scenario;
        let mut plan = RunPlan::new(crate::resolve(&scenario, &base).unwrap()).unwrap();
        // Eight independent sources whose stage-1 windows each reach the
        // per-window limit already exceed the 4 GiB assumption with one worker.
        plan.resolved.block_ps = 2_000_000_000_000;
        plan.resolved.emitters = vec![plan.resolved.emitters[0].clone(); 8];
        let mut diagnostics = Vec::new();
        let (_, devices) = device_plan(&scenario, &plan, false, &mut diagnostics).unwrap();
        let devices = devices.unwrap();
        assert!(devices.memory_error.unwrap().contains("cuda:0"));
        assert!(diagnostics.iter().any(|d| d.is_error() && d.help.is_some()));
    }

    #[test]
    fn seconds_trim_trailing_zeros() {
        assert_eq!(secs(1.2), "1.2");
        assert_eq!(secs(0.0), "0");
        assert_eq!(secs(0.0101), "0.0101");
        assert_eq!(secs(0.0001), "0.0001");
        assert_eq!(secs(0.000_000_4), "0");
        assert_eq!(secs(3.0), "3");
    }

    #[test]
    fn noise_bandwidth_of_a_wide_response_is_near_its_width() {
        let rate = iqsim_core::SampleRate::from_hz(10_000_000).unwrap();
        let spec = iqsim_core::ResponseSpec {
            passband_edge_uhz: 4_000_000_000_000,
            stopband_edge_uhz: 5_000_000_000_000,
            stopband_atten_mdb: 80_000,
            group_delay_ps: 0,
        };
        let h = TapResponse::new(iqsim_core::TapKind::VirtualReceiver, spec, rate, 0).unwrap();
        let bn = noise_bandwidth(&h, 10e6);
        // Between the passband (8 MHz) and the stopband (10 MHz) widths.
        assert!((8.0e6..10.0e6).contains(&bn), "{bn}");
    }
}
