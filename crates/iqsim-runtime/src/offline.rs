//! Offline and wall-paced recordings and verified replay.
//!
//! # Run directory
//!
//! ```text
//! <out>/consumer/<sink>/<stream>.sigmf-data   consumer-visible recordings
//! <out>/consumer/<sink>/<stream>.sigmf-meta
//! <out>/run/manifest.json                      privileged: run manifest
//! <out>/run/events.jsonl                       privileged: controlled runs only
//! <out>/run/rx.sigmf-{data,meta}              privileged: captured SDR input only
//! <out>/run/truth.json                         privileged: canonical truth record
//! ```
//!
//! Consumer files hold only samples and SigMF core metadata. The manifest and the truth
//! record never go into `consumer/`.
//!
//! # Pipeline, block by block ([`Scheduler`])
//!
//! Behavior advances to the block's horizon at the commit boundary; then, per stream,
//! work list for block b with the emissions that reach it (light-time geometry fit,
//! [`crate::geometry`]) → CPU render into zeroed i64 accumulators → the complete sum
//! goes once through the virtual-receiver chain ([`ReceiverChannelState`]) or, for an
//! antenna port, the [`iqsim_receiver::PortConverter`] → every SigMF sink of the stream. Blocks run in
//! order. The last block is rendered whole and truncated to the stream's sample count
//! before the chain sees it.
//!
//! # Replay
//!
//! [`replay`] checks, before rendering anything: the manifest schema, the numeric
//! contract version, the build identity, the scenario file hash, the resolved-scenario
//! hash, every asset and the complete journal for controlled runs.
//! It then re-renders and requires every output's count and SHA-256 and the truth
//! hash to match.

use std::collections::BTreeMap;
use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use iqsim_contracts::{
    AssetKind, AssetRecord, AssetRegistry, AssignmentRecord, BackendRecord, BuildIdentity,
    CudaBuildRecord, DeviceRecord, MANIFEST_SCHEMA_VERSION, NondeterministicRecord, OutputRecord,
    RunManifest, ScenarioRecord, TruthRecord, canonical_json, canonical_sha256, sha256_hex,
};
use iqsim_core::{
    AcqInstant, ClockMap, NUMERIC_CONTRACT_VERSION, SampleIndex, TapKind, TapResponse,
};
use iqsim_geo::trajectory::Lookback;
use iqsim_io::IoError;
use iqsim_io::sigmf::{CheckedSampleSink, SampleFormat, SigmfCapture, SigmfGlobal, SigmfWriter};
use iqsim_receiver::{ChainError, OutputFormat, PortError, ReceiverChannelState, Samples};
use iqsim_render::RenderError;
use iqsim_render::device::{DeviceKind, Finalizer, RenderDevice};
use iqsim_scenario::{LibraryFile, LibrarySearch};
use serde_json::{Value, json};

use crate::geometry::{PathGeometry, Residuals};
use crate::partition::{
    DeclaredDevice, FinalizePolicy, PartitionPolicy, RunPartition, declared_devices, plan_run,
};
use crate::pipeline::{
    Control, DeviceSet, Pacer, PipelineResult, Scheduler, Telemetry, Unpaced, WallClock,
};
use crate::plan::{
    ResolveError, ResolvedGeoid, ResolvedLibrary, ResolvedLibraryItem, ResolvedScenario, RunPlan,
    StreamPlan, resolution_warnings, resolve,
};
use crate::scene::SceneError;
use crate::sinks::{
    BlockSink, FramedSink, PerStream, Preview, Sinks, StreamMeta, VitaSink, spawn_preview,
};
use iqsim_behavior::{CommandAction, EngineError, EntityId, EventId, Outcome, StateValue};

/// A failed run or replay.
#[derive(Debug)]
pub enum RunError {
    /// The scenario file could not be read, parsed or validated (rendered diagnostics).
    Scenario(String),
    /// The scenario cannot be run.
    Resolve(ResolveError),
    /// Work-list construction failed.
    Scene(SceneError),
    /// Rendering failed.
    Render(RenderError),
    /// The receiver chain failed.
    Chain(ChainError),
    /// The antenna-port conversion failed.
    Port(PortError),
    /// A file operation failed.
    Io(String),
    /// Replay rejected the manifest or found different output.
    Replay(String),
    /// A block was not ready at its absolute release time.
    Underrun {
        /// Zero-based block.
        block: u64,
        /// Stage which crossed the deadline.
        stage: &'static str,
        /// Total readiness shortfall.
        late: std::time::Duration,
    },
    /// A required write or end-of-stream acknowledgement missed its deadline.
    DeliveryTimeout {
        /// Zero-based block (block count for end of stream).
        block: u64,
        /// Observed deadline overrun.
        late: std::time::Duration,
    },
    /// The behavior engine failed.
    Behavior(EngineError),
    /// The output budget rejects real-time pacing: a shared resource is over its
    /// usable rate (contracts §8). The text holds the rendered diagnostics.
    Budget(String),
    /// A radio could not be set up as the scenario requires, or failed while
    /// transmitting (contracts §27): rate or frequency coercion, a level outside the
    /// tolerance, an unlocked reference, a late start or a failed send.
    Hardware {
        /// The radio.
        device: String,
        /// What failed.
        message: String,
    },
    /// A radio ran out of samples (UHD underflow): the producer was late. Always a
    /// hard error (failure class 1, like a wall-clock underrun).
    DeviceUnderflow {
        /// The radio.
        device: String,
        /// What UHD reported.
        message: String,
    },
    /// An output sink failed (a network sink's startup, delivery, acknowledgement or
    /// end-of-stream confirmation; contracts §7).
    Sink {
        /// The sink.
        sink: String,
        /// What failed.
        message: String,
    },
}

impl fmt::Display for RunError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Scenario(s) => f.write_str(s.trim_end()),
            Self::Resolve(e) => write!(f, "cannot run the scenario: {e}"),
            Self::Scene(e) => write!(f, "work-list construction failed: {e}"),
            Self::Render(e) => write!(f, "render failed: {e}"),
            Self::Chain(e) => write!(f, "receiver chain failed: {e}"),
            Self::Port(e) => write!(f, "antenna-port output failed: {e}"),
            Self::Io(e) => f.write_str(e),
            Self::Replay(e) => write!(f, "replay rejected: {e}"),
            Self::Underrun { block, stage, late } => write!(
                f,
                "underrun at block {block} during {stage}, ready {late:?} late"
            ),
            Self::DeliveryTimeout { block, late } => write!(
                f,
                "required sink deadline missed at block {block} by {late:?}"
            ),
            Self::Behavior(e) => write!(f, "behavior failed: {e}"),
            Self::Sink { sink, message } => write!(f, "sink \"{sink}\" failed: {message}"),
            Self::Hardware { device, message } => write!(f, "radio \"{device}\": {message}"),
            Self::DeviceUnderflow { device, message } => write!(
                f,
                "radio \"{device}\" underflowed: {message} (the pipeline did not keep the radio fed)"
            ),
            Self::Budget(text) => write!(
                f,
                "the output budget rejects real-time pacing (see `sim dry-run --realtime`):\n{}",
                text.trim_end()
            ),
        }
    }
}

impl std::error::Error for RunError {}

macro_rules! from_err {
    ($($t:ty => $v:ident),*) => {$(
        impl From<$t> for RunError {
            fn from(e: $t) -> Self { Self::$v(e) }
        }
    )*};
}
from_err!(ResolveError => Resolve, SceneError => Scene, RenderError => Render,
    ChainError => Chain, PortError => Port);

impl From<IoError> for RunError {
    fn from(e: IoError) -> Self {
        Self::Io(e.to_string())
    }
}

fn io_err(path: &Path, e: std::io::Error) -> RunError {
    RunError::Io(format!("{}: {e}", path.display()))
}

/// Run options that cannot change output bits.
#[derive(Clone, Debug)]
pub struct RunOptions {
    /// Render worker threads (≥ 1).
    pub threads: usize,
    /// The render backend. `None` is the CPU backend (contracts §23.4).
    pub backend: Option<RunBackend>,
}

impl RunOptions {
    /// The CPU backend on `threads` workers.
    pub fn with_threads(threads: usize) -> Self {
        Self {
            threads,
            backend: None,
        }
    }
}

impl Default for RunOptions {
    fn default() -> Self {
        let threads = std::thread::available_parallelism().map_or(1, |n| n.get().min(8));
        Self::with_threads(threads)
    }
}

/// A render backend chosen by the caller, with what the manifest records about it.
/// Every backend produces the same bits (contracts §23.5), so the choice is
/// recorded in the manifest's `backend` section, outside every deterministic hash.
#[derive(Clone)]
pub struct RunBackend {
    /// The render devices, in order. A single CPU device is the plain CPU backend;
    /// anything else is planned over the devices (contracts §24).
    pub devices: Vec<Arc<dyn RenderDevice>>,
    /// Backend name for the manifest (`cpu`, `cuda`).
    pub name: String,
    /// The device used, for the manifest (single-GPU runs).
    pub device: Option<String>,
    /// Why a requested GPU fell back to the CPU, for the manifest.
    pub fallback: Option<String>,
    /// How streams are spread over the devices.
    pub partition: PartitionPolicy,
    /// Where complete sums are finalized.
    pub finalize: FinalizePolicy,
}

impl RunBackend {
    /// Whether this is the plain CPU backend (one CPU device, no forced split), which
    /// the runtime renders with its per-worker CPU path.
    pub fn is_plain_cpu(&self) -> bool {
        matches!(&self.devices[..], [d] if d.desc().kind == DeviceKind::Cpu)
    }
}

impl std::fmt::Debug for RunBackend {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RunBackend")
            .field(
                "devices",
                &self
                    .devices
                    .iter()
                    .map(|d| d.desc().id.clone())
                    .collect::<Vec<_>>(),
            )
            .field("partition", &self.partition)
            .field("finalize", &self.finalize)
            .field("name", &self.name)
            .field("device", &self.device)
            .field("fallback", &self.fallback)
            .finish_non_exhaustive()
    }
}

/// The CUDA kernels compiled into this binary, registered once at startup by the
/// executable that links the CUDA backend (the runtime does not depend on it).
static CUDA_BUILD: OnceLock<CudaBuildRecord> = OnceLock::new();

/// Records that this binary was built with the `cuda` feature and which kernels it
/// embeds, so [`build_identity`] lists the feature and the fatbin (contracts §23.6).
/// Call it once, before the first run or replay; a later different value is an error.
pub fn register_cuda_build(record: CudaBuildRecord) -> Result<(), RunError> {
    let set = CUDA_BUILD.get_or_init(|| record.clone());
    if *set == record {
        Ok(())
    } else {
        Err(RunError::Io(
            "a different CUDA build identity is already registered".into(),
        ))
    }
}

/// Whether the executable drives radios through libuhd (registered at startup).
static UHD_BUILD: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Records that this binary was built with the `uhd` feature, so [`build_identity`]
/// lists it (contracts §6, §27). The runtime itself has no UHD dependency.
pub fn register_uhd_build() {
    UHD_BUILD.store(true, std::sync::atomic::Ordering::Relaxed);
}

/// The build identity of this binary (contracts §6).
pub fn build_identity() -> BuildIdentity {
    let cuda = CUDA_BUILD.get().cloned();
    let mut features = Vec::new();
    if cuda.is_some() {
        features.push("cuda".to_owned());
    }
    if UHD_BUILD.load(std::sync::atomic::Ordering::Relaxed) {
        features.push("uhd".to_owned());
    }
    BuildIdentity {
        package_version: env!("CARGO_PKG_VERSION").to_owned(),
        rustc: env!("IQSIM_RUSTC_RELEASE").to_owned(),
        target: env!("IQSIM_TARGET").to_owned(),
        profile: env!("IQSIM_PROFILE").to_owned(),
        features,
        cargo_lock_sha256: sha256_hex(include_bytes!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../Cargo.lock"
        ))),
        source_sha256: env!("IQSIM_SOURCE_SHA256").to_owned(),
        cuda,
    }
}

/// A scenario file read, expanded, linted and resolved.
#[derive(Clone, Debug)]
pub struct LoadedScenario {
    /// Absolute path.
    pub path: PathBuf,
    /// File bytes.
    pub bytes: Vec<u8>,
    /// Resolved form.
    pub resolved: ResolvedScenario,
    /// Every library file the scenario used (contracts §20), with its bytes.
    pub library: Vec<LibraryFile>,
    /// The expanded scenario as JSON, when a library item was used.
    pub expanded: Option<Value>,
    /// The scenario's `[[devices]]` (outside the resolved scenario and every hash).
    pub devices: Vec<DeclaredDevice>,
}

/// Format of a library item asset record.
pub const LIBRARY_ITEM_FORMAT: &str = "iqsim-library/1";

/// Reads, expands (on the scenario's `[library] paths`), lints and resolves a
/// scenario file.
pub fn load_scenario(path: &Path) -> Result<LoadedScenario, RunError> {
    load_scenario_with(path, &LibrarySearch::Scenario)
}

/// [`load_scenario`] with an explicit library search (replay from a bundle).
pub fn load_scenario_with(path: &Path, search: &LibrarySearch) -> Result<LoadedScenario, RunError> {
    load_parts(path, search).map(|p| p.loaded)
}

/// A loaded scenario with the parsed form and the sources its diagnostics point into.
pub(crate) struct LoadedParts {
    /// The loaded and resolved scenario.
    pub loaded: LoadedScenario,
    /// The expanded, validated scenario.
    pub scenario: iqsim_scenario::Scenario,
    /// The scenario file and every library file read.
    pub sources: iqsim_scenario::Sources,
    /// Library resolution warnings.
    pub warnings: Vec<iqsim_scenario::Diagnostic>,
}

impl LoadedParts {
    /// Length of the scenario file (spans below it are the scenario's own).
    pub fn scenario_len(&self) -> usize {
        self.sources.files()[0].text.len()
    }
}

/// Checks real-time admission for the specified backend and policies.
/// Use [`prepare_run`] to retain the admitted plan for recording.
pub fn check_realtime_budget(path: &Path, options: &RunOptions) -> Result<(), RunError> {
    prepare_run(path, options.clone(), true).map(drop)
}

/// Reads, expands, lints and resolves a scenario file, keeping its parsed form.
pub(crate) fn load_parts(path: &Path, search: &LibrarySearch) -> Result<LoadedParts, RunError> {
    let bytes = fs::read(path).map_err(|e| io_err(path, e))?;
    let abs = fs::canonicalize(path).map_err(|e| io_err(path, e))?;
    let shown = path.display().to_string();
    let source = String::from_utf8(bytes.clone())
        .map_err(|_| RunError::Scenario(format!("{shown}: error: the file is not UTF-8")))?;
    let base = abs.parent().unwrap_or(Path::new("/"));
    let iqsim_scenario::Load { sources, result } =
        iqsim_scenario::load(&source, &shown, base, search);
    let loaded = result.map_err(|diagnostics| {
        RunError::Scenario(diagnostics.iter().map(|d| sources.render(d)).collect())
    })?;
    let mut resolved = resolve(&loaded.scenario, base)?;
    if let Some(expanded) = &loaded.expanded {
        resolved.library = Some(ResolvedLibrary {
            items: loaded
                .library
                .iter()
                .map(|f| ResolvedLibraryItem {
                    kind: f.kind.dir().to_owned(),
                    name: f.name.clone(),
                    byte_len: f.bytes.len() as u64,
                    sha256: sha256_hex(&f.bytes),
                    path: f.path.display().to_string(),
                })
                .collect(),
            expanded_sha256: canonical_sha256(expanded),
        });
    }
    Ok(LoadedParts {
        loaded: LoadedScenario {
            path: abs,
            bytes,
            resolved,
            library: loaded.library,
            expanded: loaded.expanded,
            devices: declared_devices(&loaded.scenario),
        },
        scenario: loaded.scenario,
        sources,
        warnings: loaded.warnings,
    })
}

/// Writes the run's copy of every library item (`run/library/<kind>/<name>.toml`, a
/// bundle `sim replay --library-bundle` accepts) and the expanded scenario
/// (`run/expanded_scenario.json`), when the scenario used the library.
fn write_library(run_dir: &Path, loaded: &LoadedScenario) -> Result<(), RunError> {
    for f in &loaded.library {
        let path = run_dir
            .join("library")
            .join(f.kind.dir())
            .join(format!("{}.toml", f.name));
        if let Some(dir) = path.parent() {
            fs::create_dir_all(dir).map_err(|e| io_err(dir, e))?;
        }
        // `create_new`: two names that one filesystem folds together (`Blade`,
        // `blade`) must fail the run, not leave a bundle missing one of them.
        fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&path)
            .and_then(|mut file| std::io::Write::write_all(&mut file, &f.bytes))
            .map_err(|e| io_err(&path, e))?;
    }
    if let Some(expanded) = &loaded.expanded {
        let path = run_dir.join("expanded_scenario.json");
        fs::write(&path, canonical_json(expanded)).map_err(|e| io_err(&path, e))?;
    }
    Ok(())
}

/// The geometry-fit summary of one (stream, emitter) path over a run (contracts §14.4).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PathFitSummary {
    /// Direct or free-space ray.
    pub direct: RayFitSummary,
    /// Reflected ray, empty when absent.
    pub reflected: RayFitSummary,
    /// Held geometry at each fitted terrain piece in block order.
    pub observations: Vec<crate::geometry::PathObservation>,
}

/// Per-ray fit counts, residual maxima and split locations.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RayFitSummary {
    /// Blocks fitted.
    pub blocks: u64,
    /// Segments over all blocks.
    pub segments: u64,
    /// Worst residuals over every segment of every block.
    pub residuals: Residuals,
    /// Every split: (block, block-local sample, reason, residuals of a refined interval).
    pub splits: Vec<(u64, u64, &'static str, Option<Residuals>)>,
    /// Smallest and largest per-block V_ref (contracts §2), volts.
    pub v_ref_range: Option<(f64, f64)>,
}

impl PathFitSummary {
    /// Records one block's active epoch fits for a single logical emitter channel.
    pub(crate) fn record_block(&mut self, b: u64, logs: &[&crate::scene::PathLog]) {
        if let [p] = logs {
            self.direct.record(b, &p.fit);
            if let Some(ray) = &p.reflected {
                self.reflected.record(b, ray);
            }
            self.observations.extend_from_slice(&p.observations);
            return;
        }
        self.direct.record_epochs(b, logs.iter().map(|p| &p.fit));
        self.reflected
            .record_epochs(b, logs.iter().filter_map(|p| p.reflected.as_ref()));
        let mut cursor = 0_u64;
        for p in logs {
            let (Some(first), Some(last)) = (p.fit.segments.first(), p.fit.segments.last()) else {
                continue;
            };
            let Some(obs0) = p.observations.first() else {
                continue;
            };
            let direct_end = obs0.first + (last.first + last.len - first.first);
            for o in p.observations.iter().filter(|o| o.end <= direct_end) {
                if o.first >= cursor {
                    self.observations.push(*o);
                    cursor = o.end;
                }
            }
        }
        for p in logs {
            for o in &p.observations {
                if o.first >= cursor {
                    self.observations.push(*o);
                    cursor = o.end;
                }
            }
        }
    }
}

impl RayFitSummary {
    pub(crate) fn record(&mut self, b: u64, fit: &crate::geometry::PathFit) {
        if fit.segments.is_empty() {
            return;
        }
        self.blocks += 1;
        self.segments += fit.segments.len() as u64;
        self.residuals = self.residuals.max(fit.residuals());
        let v = fit.v_ref;
        self.v_ref_range = Some(match self.v_ref_range {
            None => (v, v),
            Some((lo, hi)) => (lo.min(v), hi.max(v)),
        });
        self.splits.extend(
            fit.splits
                .iter()
                .map(|x| (b, x.at, x.reason.name(), x.residuals)),
        );
    }

    fn record_epochs<'a>(
        &mut self,
        b: u64,
        fits: impl Iterator<Item = &'a crate::geometry::PathFit>,
    ) {
        let mut any = false;
        let mut seen = std::collections::BTreeSet::new();
        for fit in fits.filter(|f| !f.segments.is_empty()) {
            any = true;
            self.segments += fit.segments.len() as u64;
            self.residuals = self.residuals.max(fit.residuals());
            let v = fit.v_ref;
            self.v_ref_range = Some(match self.v_ref_range {
                None => (v, v),
                Some((lo, hi)) => (lo.min(v), hi.max(v)),
            });
            for x in &fit.splits {
                if seen.insert((x.at, x.reason.name())) {
                    self.splits.push((b, x.at, x.reason.name(), x.residuals));
                }
            }
        }
        if any {
            self.blocks += 1;
        }
    }

    fn json(&self) -> Value {
        let res = |r: &Residuals| {
            json!({
                "delay_samples": r.delay_samples,
                "phase_rad": r.phase_rad,
                "coord_samples": r.coord_samples,
                "amplitude_rel": r.amplitude_rel,
                "angular_step": r.angular_step,
            })
        };
        json!({
            "blocks": self.blocks,
            "segments": self.segments,
            "max_residuals": res(&self.residuals),
            "v_ref_volts": self.v_ref_range.map(|(lo, hi)| [lo, hi]),
            "splits": self.splits.iter().map(|(b, at, why, r)| json!({
                "block": b,
                "sample": at,
                "reason": why,
                "residuals": r.as_ref().map(res),
            })).collect::<Vec<_>>(),
        })
    }
}

/// Per stream id, one [`PathFitSummary`] per emitter (in emitter order).
pub type GeometryLog = BTreeMap<String, Vec<PathFitSummary>>;

fn sigmf_format(f: OutputFormat) -> SampleFormat {
    match f {
        OutputFormat::Ci16 => SampleFormat::Ci16Le,
        OutputFormat::Cf32 => SampleFormat::Cf32Le,
    }
}

/// The output rate of a stream (after decimation).
pub(crate) fn output_rate(plan: &StreamPlan) -> Result<iqsim_core::SampleRate, RunError> {
    match plan.chain {
        Some(c) => Ok(ReceiverChannelState::new(c)?.output_rate()),
        None => Ok(plan.rate()),
    }
}

fn tap_name(plan: &StreamPlan) -> &'static str {
    match plan.target.kind {
        TapKind::AntennaPort => "antenna_port",
        TapKind::VirtualReceiver => "virtual_receiver",
        TapKind::SourceReconstruction => unreachable!("streams are taps"),
    }
}

/// Truth record schema (2 since prompt 9: light-time geometry, Doppler and the
/// geometry-fit log; 3 since prompt 10: antenna gains, polarization, blockage, V_ref
/// and the angular-step residual; 4 since prompt 11: the behavior section; 5 since prompt 23k: per-ray geometry and listener diffraction).
pub const TRUTH_SCHEMA_VERSION: u32 = 5;

/// Truth record schema of a run with an atmosphere (contracts §32.6): each link's
/// delays include it and list their parts, and the `atmosphere` section logs every ray.
/// Runs without one keep [`TRUTH_SCHEMA_VERSION`].
pub const ATMOSPHERE_TRUTH_SCHEMA_VERSION: u32 = 6;

/// Truth record schema of a run with a GPS constellation (contracts §33.8), with or
/// without an atmosphere: satellite links state their clock and visibility, and the
/// `gnss` section when each satellite is received (7) and the receiver's track and each
/// satellite's level over time (8, prompt 31).
pub const GNSS_TRUTH_SCHEMA_VERSION: u32 = 8;

/// The canonical truth record: per stream its index and time mapping; per stream and
/// emitter the path at the stream's first sample (light-time range, range rate,
/// Doppler, emission instant, delay, level) and the run's geometry-fit summary
/// (worst residuals and every split); and the behavior section ([`behavior_record`]).
/// It is a privileged export (never in consumer files).
pub fn truth_record(plan: &RunPlan, run: &PipelineResult) -> Result<Value, RunError> {
    let geometry = &run.geometry;
    let mut links = Vec::new();
    let mut streams = Vec::new();
    for s in &plan.streams {
        let t = &s.target;
        let resp = TapResponse::new(t.kind, t.response, t.rate, t.center_uhz)
            .map_err(SceneError::Response)?;
        let scale =
            iqsim_core::TargetScale::new(t.full_scale_volts).map_err(SceneError::Amplitude)?;
        let rate_hz = t.rate.num() as f64 / t.rate.den() as f64;
        // Index and time mapping: render index n ↔ acquisition instant (ClockMap) ↔
        // reported label (timestamp clock); output index j ↔ render index j·M, plus the
        // decimation filter's (L − 1)/2 render samples of delay.
        let (factor, decim_delay, out_rate) = match s.chain {
            Some(c) => {
                let state = ReceiverChannelState::new(c)?;
                let factor = c.decimation.map_or(1, |d| u64::from(d.factor));
                let delay = state
                    .decimation_taps()
                    .map_or(0, |t| (t.len() as u64 - 1) / 2);
                (factor, delay, state.output_rate())
            }
            None => (1, 0, t.rate),
        };
        let t0 = s
            .clock
            .instant(SampleIndex::ZERO)
            .map_err(SceneError::Time)?;
        let reported = s
            .timestamp
            .label_sample(&s.clock, SampleIndex::ZERO)
            .map_err(SceneError::Time)?;
        streams.push(json!({
            "stream": s.resolved.id,
            "tap": tap_name(s),
            "render_rate": [t.rate.num(), t.rate.den()],
            "render_sample_count": s.resolved.sample_count,
            "output_rate": [out_rate.num(), out_rate.den()],
            "output_sample_count": s.resolved.sample_count.div_ceil(factor),
            "output_index_to_render_index_factor": factor,
            "decimation_delay_render_samples": decim_delay,
            "first_sample_acquisition": [t0.ps().as_ps(), t0.frac()],
            "first_sample_reported": [reported.ps, reported.frac],
            "effective_full_scale_volts": scale.full_scale_effective_volts(),
        }));
        let fits = geometry.get(&s.resolved.id);
        let reflection_enabled = plan
            .resolved
            .propagation
            .as_ref()
            .is_some_and(|p| p.reflection.is_some());
        let initial = plan
            .resolved
            .propagation
            .as_ref()
            .map(|settings| {
                let builder = crate::scene::SceneBuilder::new(
                    s.scene.clone(),
                    t,
                    &s.clock,
                    iqsim_core::BlockSpec::new(s.resolved.block_len).map_err(SceneError::Time)?,
                )?;
                Ok::<_, SceneError>((
                    builder,
                    crate::geometry::Propagation {
                        settings,
                        terrain: plan.resolved.ground.terrain().map(Arc::as_ref),
                    },
                ))
            })
            .transpose()?;
        for (i, e) in s.scene.emitters.iter().enumerate() {
            let re = &plan.resolved.emitters[plan.channels[i].0];
            // The path at the stream's first sample (light time in ECI between the phase
            // centres, contracts §14, §15).
            let carrier_hz = e.carrier_uhz as f64 * 1e-6;
            let rm = &s.scene.receiver_mount;
            let mounted = |t: &Arc<dyn iqsim_geo::Trajectory>, l: iqsim_geo::Vec3| {
                iqsim_geo::Mounted::new(Arc::clone(t), l).map_err(SceneError::Geo)
            };
            let path = PathGeometry {
                rx: Arc::new(mounted(&s.scene.receiver, rm.lever_arm_body_m)?),
                tx: Arc::new(
                    Lookback::new(
                        Arc::new(mounted(&e.trajectory, e.mount.lever_arm_body_m)?),
                        iqsim_geo::MAX_LOOKBACK,
                    )
                    .map_err(SceneError::Geo)?,
                ),
            };
            let received = crate::geometry::visible_at(e.satellite.as_ref(), &path, t0)
                .map_err(|e| RunError::Io(e.to_string()))?;
            // No terrain profile leads through the Earth to a hidden satellite.
            let rays = initial
                .as_ref()
                .filter(|_| received)
                .map(|(builder, prop)| builder.initial_paths(i, prop))
                .transpose()?;
            let lt = path
                .at(rays.as_ref().map_or(t0, |r| r.direct.rx.instant))
                .map_err(SceneError::Geo)?;
            let antennas = if e.mount.is_origin() && rm.is_origin() {
                None
            } else {
                let fail = |message: String| SceneError::Antenna { index: i, message };
                Some(iqsim_antenna::link::LinkAntennas {
                    tx: e.mount.installation(carrier_hz).map_err(fail)?,
                    rx: rm.installation(carrier_hz).map_err(fail)?,
                })
            };
            let link_gain = antennas.as_ref().map(|a| a.evaluate(&lt));
            let antenna_power = rays.as_ref().map_or_else(
                || link_gain.map_or(1.0, |g| g.gain.norm_sqr()),
                |r| r.direct.gain.gain.norm_sqr(),
            );
            let lambda = iqsim_geo::SPEED_OF_LIGHT_M_S / carrier_hz;
            let friis = lambda / (4.0 * core::f64::consts::PI * lt.range_m);
            let offset_hz = (e.carrier_uhz - t.center_uhz) as f64 * 1e-6;
            let atmosphere = plan.resolved.atmosphere.as_ref().map(|a| a.model.as_ref());
            let excess = atmosphere
                .map(|m| crate::geometry::direct_excess(m, &lt.tx, &lt.rx, carrier_hz))
                .transpose()
                .map_err(SceneError::Geo)?
                .unwrap_or_default();
            let clock = e.satellite.as_ref().map(|s| s.clock.at(lt.tx.instant).0);
            // A satellite's clock rate shifts its carrier (contracts §33.3).
            let clock_rate = clock.map_or(0.0, |c| c.rate * (1.0 - lt.tau_rate));
            let doppler_hz = -(carrier_hz * (lt.tau_rate + excess.phase_rate() - clock_rate));
            let gain = resp.magnitude(offset_hz + doppler_hz);
            // The envelope's delay (contracts §32.6).
            let delay_s = lt.tau_s + excess.group_s();
            let mut link = json!({
                "stream": s.resolved.id,
                "emitter": plan.channel_name(i),
                "range_m": lt.range_m,
                "range_rate_m_s": lt.tau_rate * iqsim_geo::SPEED_OF_LIGHT_M_S,
                "doppler_hz": doppler_hz,
                "emission_time": [lt.tx.instant.ps().as_ps(), lt.tx.instant.frac()],
                "delay_s": delay_s,
                "delay_render_samples": delay_s * rate_hz,
                "carrier_offset_hz": offset_hz,
                "response_gain": gain,
                "power_at_target_w": e.power_w * (friis * friis) * (gain * gain) * antenna_power,
            });
            let map = link.as_object_mut().expect("link is an object");
            if let Some(m) = atmosphere {
                let parts = crate::path_delays::RayDelays::direct(m, &lt, carrier_hz)
                    .map_err(SceneError::Geo)?;
                map.insert("atmosphere".into(), json!(parts));
            }
            if let Some(clock) = clock {
                map.insert(
                    "satellite".into(),
                    json!({
                        "visible": received,
                        "elevation_deg": crate::geometry::receiver_elevation(&lt.tx, &lt.rx)
                            .map_err(SceneError::Geo)?
                            .to_degrees(),
                        "clock_offset_s": clock.offset_s,
                        "clock_rate": clock.rate,
                    }),
                );
            }
            let db = |x: f64| 10.0 * libm::log10(x);
            map.insert(
                "antennas".to_owned(),
                match link_gain {
                    None => json!({
                        "tx_mount": re.mount,
                        "rx_mount": s.resolved.mount,
                        "path_gain_db": 0.0,
                    }),
                    Some(g) => json!({
                        "tx_mount": re.mount,
                        "rx_mount": s.resolved.mount,
                        "tx_gain_dbi": db(g.tx_gain),
                        "rx_gain_dbi": db(g.rx_gain),
                        "polarization_db": db(g.polarization),
                        "tx_blocked": g.state.tx_blocked,
                        "rx_blocked": g.state.rx_blocked,
                        "path_gain_db": db(g.gain.norm_sqr()),
                        "path_phase_rad": g.gain.arg(),
                    }),
                },
            );
            if let Some(rays) = rays {
                let loss = rays.direct.diffraction().expect("direct ray");
                map.insert("obstructed".into(), json!(loss.obstructed));
                map.insert("diffraction_loss_db".into(), json!(loss.loss_db));
                map.insert("reflection_enabled".into(), json!(reflection_enabled));
                map.insert(
                    "reflected".into(),
                    json!(rays.reflected.map(|ray| -> Result<Value, SceneError> {
                        let parts = atmosphere
                            .map(|m| {
                                crate::path_delays::RayDelays::reflected(m, &ray, carrier_hz)
                            })
                            .transpose()?
                            .flatten();
                        let excess = match (atmosphere, &ray.interaction) {
                            (
                                Some(m),
                                crate::geometry::Interaction::Reflected { bounce, path },
                            ) => crate::geometry::reflected_excess(
                                m, &ray.tx, &ray.rx, *bounce, path, carrier_hz,
                            )?,
                            _ => Default::default(),
                        };
                        let ray_delay_s = ray.tau_s + excess.group_s();
                        let spreading = lambda / (4.0 * core::f64::consts::PI * ray.range_m);
                        // This ray left at another instant, so it has its own clock rate.
                        let clock_rate = e.satellite.as_ref().map_or(0.0, |s| {
                            s.clock.at(ray.tx.instant).0.rate * (1.0 - ray.tau_rate)
                        });
                        let doppler =
                            -carrier_hz * (ray.tau_rate + excess.phase_rate() - clock_rate);
                        let reference =
                            e.power_w * spreading * spreading * ray.gain.gain.norm_sqr();
                        let mut snapshot = json!({
                            "range_m": ray.range_m,
                            "delay_s": ray_delay_s,
                            "excess_delay_s": ray_delay_s - delay_s,
                            "emission_time": [ray.tx.instant.ps().as_ps(), ray.tx.instant.frac()],
                            "doppler_hz": doppler,
                        });
                        if re.source.is_some() {
                            snapshot["reference_power_at_target_w"] = json!(reference);
                        } else {
                            let h = resp.magnitude(offset_hz + doppler);
                            snapshot["power_at_target_w"] = json!(reference * h * h);
                        }
                        if let Some(parts) = parts {
                            snapshot["atmosphere"] = json!(parts);
                        }
                        Ok(snapshot)
                    }).transpose()?),
                );
            }
            if let Some(src) = &re.source {
                // A wideband source has no single response gain: report the level of
                // its reference (a full-scale or RMS tone) before band limiting, and
                // where its samples land.
                let native_hz = src.rate_num as f64 / src.rate_den as f64;
                map.remove("response_gain");
                map.remove("power_at_target_w");
                map.insert(
                    "reference_power_at_target_w".to_owned(),
                    json!(e.power_w * (friis * friis) * antenna_power),
                );
                map.insert(
                    if src.generator.is_some() {
                        re.waveform.as_str()
                    } else {
                        "iq_file"
                    }
                    .to_owned(),
                    json!({
                        "start_ps": src.start_ps,
                        "native_rate": [src.rate_num, src.rate_den],
                        "delay_native_samples": delay_s * native_hz,
                        "sample_count": src.sample_count,
                        "end": src.end,
                        "group_delay_s": resp.group_delay_s(),
                    }),
                );
            }
            if let Some(f) = fits.and_then(|v| v.get(i)) {
                map.insert("geometry_fit".to_owned(), f.direct.json());
                if plan.resolved.propagation.is_some() {
                    map.insert("path_observations".into(), json!(f.observations));
                    if reflection_enabled {
                        map.insert("reflected_geometry_fit".into(), f.reflected.json());
                    }
                }
            }
            links.push(link);
        }
    }
    let mut record = json!({
        "truth_schema_version": if plan.resolved.gnss.is_some() {
            GNSS_TRUTH_SCHEMA_VERSION
        } else if plan.resolved.atmosphere.is_some() {
            ATMOSPHERE_TRUTH_SCHEMA_VERSION
        } else {
            TRUTH_SCHEMA_VERSION
        },
        "streams": streams,
        "links": links,
        "behavior": behavior_record(plan, run)?,
    });
    if plan.resolved.atmosphere.is_some() {
        record["atmosphere"] = json!({ "paths": crate::path_delays::path_delays(plan, run)? });
    }
    if plan.resolved.gnss.is_some() {
        record["gnss"] = crate::gnss::truth(plan)?;
    }
    if !run.commands.is_empty() {
        record["control"] = json!(run.commands);
    }
    Ok(record)
}

pub(crate) fn state_value(v: StateValue) -> Value {
    match v {
        StateValue::Bool(b) => json!(b),
        StateValue::UInt(u) => json!(u),
        StateValue::Int(i) => json!(i),
    }
}

/// The behavior section of the truth record (contracts §16.5): the final commit
/// boundary and behavior horizon, the entities, every emission with its pulses and
/// cause, the causal links, arrivals at every stream (time and first sample index at or
/// after it), receptions, admissions, applied commands and entity states.
pub fn behavior_record(plan: &RunPlan, run: &PipelineResult) -> Result<Value, RunError> {
    let log = &run.truth;
    let name = |id: EntityId| {
        run.entities
            .get(&id.0)
            .cloned()
            .unwrap_or_else(|| format!("entity {}", id.0))
    };
    let event = |e: EventId| match e {
        EventId::Entity { entity, seq } => json!({ "entity": name(entity), "seq": seq }),
        EventId::Command(i) => json!({ "command": i.0 }),
    };
    let emissions: Vec<Value> = log
        .emissions
        .iter()
        .map(|e| {
            let mut v = json!({
                "id": e.id.0,
                "emitter": name(e.emitter),
                "time_ps": e.time.as_ps(),
                "carrier_uhz": e.carrier_uhz,
                "power_w": e.power_w,
                "pulses": e.pulses.iter().map(|p| json!({
                    "start_ps": p.start_ps,
                    "rise_ps": p.rise_ps,
                    "fall_start_ps": p.fall_start_ps,
                    "fall_ps": p.fall_ps,
                    "amplitude": f64::from(p.amplitude),
                })).collect::<Vec<_>>(),
                "cause": {
                    "event": event(e.cause.event),
                    "event_kind": e.cause.event_kind,
                    "trigger": e.cause.trigger.map(|t| t.0),
                },
            });
            // An auxiliary antenna (an SSR's control pattern is channel 1); absent for
            // the primary antenna, so earlier truth records are unchanged.
            if e.channel != 0 {
                v["channel"] = json!(e.channel);
            }
            v
        })
        .collect();
    let causal: Vec<Value> = log
        .emissions
        .iter()
        .filter_map(|e| {
            e.cause.trigger.map(|t| {
                json!({ "emission": e.id.0, "caused_by_emission": t.0, "via": event(e.cause.event) })
            })
        })
        .collect();
    let mut arrivals = Vec::with_capacity(log.arrivals.len());
    for a in &log.arrivals {
        let stream = &run.receivers[a.receiver.0];
        let s = plan
            .streams
            .iter()
            .find(|s| &s.resolved.id == stream)
            .ok_or_else(|| RunError::Io(format!("unknown stream {stream}")))?;
        let sample = s
            .clock
            .index_at_or_after(AcqInstant::from_truth_time(a.arrival))
            .map_err(SceneError::Time)?;
        arrivals.push(json!({
            "emission": a.emission.0,
            "stream": stream,
            "first_pulse_arrival_ps": a.arrival.as_ps(),
            "delay_s": a.delay_s,
            "render_sample_index": sample.get(),
        }));
    }
    let receptions: Vec<Value> = log
        .receptions
        .iter()
        .map(|r| {
            json!({
                "emission": r.emission.0,
                "listener": name(r.listener),
                "arrival_ps": r.link.arrival.as_ps(),
                "delay_s": r.link.delay_s,
                "range_m": r.link.range_m,
                "received_power_w": r.link.received_power_w,
                "tx_gain": r.link.tx_gain,
                "rx_gain": r.link.rx_gain,
                "polarization": r.link.polarization,
                "shadow": r.link.shadow,
                "obstructed": r.link.obstructed,
                "diffraction_loss_db": r.link.diffraction_loss_db,
            })
        })
        .collect();
    let admissions: Vec<Value> = log
        .admissions
        .iter()
        .map(|a| {
            json!({
                "ingress": a.ingress.0,
                "requested_ps": a.requested.as_ps(),
                "effective_ps": a.effective.as_ps(),
                "target": name(a.command.target),
                "action": match a.command.action {
                    CommandAction::Retire=>json!({"remove_entity":true}),
                    CommandAction::SetEnabled(on) => json!({ "set_enabled": on }),
                    CommandAction::Frequency(f)=>json!({"frequency_uhz":f}),
                    CommandAction::Power(bits)=>json!({"power_w":f64::from_bits(bits)}),
                    CommandAction::Squawk(code)=>json!({"squawk":format!("{code:04o}")}),
                },
                "outcome": match &a.outcome {
                    Outcome::Accepted => json!("accepted"),
                    Outcome::Rejected(why) => json!({ "rejected": why }),
                },
            })
        })
        .collect();
    let applied: Vec<Value> = log
        .applied
        .iter()
        .map(|a| json!({ "ingress": a.ingress.0, "time_ps": a.time.as_ps(), "target": name(a.target) }))
        .collect();
    let states: Vec<Value> = log
        .states
        .iter()
        .map(|st| {
            let values: serde_json::Map<String, Value> = st
                .values
                .iter()
                .map(|(k, v)| ((*k).to_owned(), state_value(*v)))
                .collect();
            json!({
                "time_ps": st.time.as_ps(),
                "entity": name(st.entity),
                "behavior": st.kind,
                "values": values,
            })
        })
        .collect();
    Ok(json!({
        "commit_boundary_ps": run.commit_boundary.as_ps(),
        "processed_ps": run.behavior_processed.as_ps(),
        "state_interval_ps": plan.resolved.truth_state_interval_ps,
        "entities": plan.resolved.emitters.iter().filter(|e| e.is_scheduled()).map(|e| json!({
            "name": e.name,
            "entity_id": e.entity_id,
            "behavior": e.behavior,
        })).collect::<Vec<_>>(),
        "emissions": emissions,
        "causal_links": causal,
        "arrivals": arrivals,
        "receptions": receptions,
        "admissions": admissions,
        "applied_commands": applied,
        "states": states,
    }))
}

/// What a sink factory is asked to build: one configured sink and its streams.
struct SinkSpec<'a> {
    name: &'a str,
    /// The network sink's settings; `None` for SigMF.
    network: Option<&'a crate::plan::ResolvedSink>,
    streams: Vec<StreamMeta>,
}

/// The manifest's record of the backend `options` select.
fn backend_record(options: &RunOptions, partition: Option<&RunPartition>) -> BackendRecord {
    let threads = options.threads.max(1) as u32;
    let mut record = match &options.backend {
        None => BackendRecord {
            name: "cpu".to_owned(),
            threads,
            device: None,
            fallback: None,
            devices: Vec::new(),
            assignments: Vec::new(),
            max_inflight_blocks: None,
        },
        Some(b) => BackendRecord {
            name: b.name.clone(),
            threads,
            device: b.device.clone(),
            fallback: b.fallback.clone(),
            devices: Vec::new(),
            assignments: Vec::new(),
            max_inflight_blocks: None,
        },
    };
    if let Some(p) = partition {
        let id = |d: usize| p.set.devices[d].desc().id.clone();
        record.devices = p
            .set
            .devices
            .iter()
            .map(|d| DeviceRecord {
                id: d.desc().id.clone(),
                kind: d.desc().kind.name().to_owned(),
                name: d.desc().name.clone(),
            })
            .collect();
        record.assignments = p
            .channels
            .iter()
            .zip(&p.set.assignments)
            .filter_map(|(c, a)| Some((c.as_ref()?, a.as_ref()?)))
            .map(|(c, a)| AssignmentRecord {
                stream: c.stream.clone(),
                parts: a.parts.iter().map(|x| (id(x.device), x.weight)).collect(),
                finalizer: match a.finalizer {
                    Finalizer::Host => "host".to_owned(),
                    Finalizer::Device(d) => id(d),
                },
            })
            .collect();
        record.max_inflight_blocks = (p.memory.max_inflight_blocks != usize::MAX)
            .then_some(p.memory.max_inflight_blocks as u64);
    }
    record
}

/// Plans the run's devices (contracts §24): `None` for the plain CPU backend.
/// `over` identifies overloaded resources for a projected placement.
fn plan_backend(
    plan: &RunPlan,
    options: &RunOptions,
    declared: &[DeclaredDevice],
    over: &dyn Fn(&[iqsim_scenario::budget::DeviceTraffic]) -> std::collections::BTreeSet<String>,
) -> Result<Option<RunPartition>, RunError> {
    let Some(b) = &options.backend else {
        return Ok(None);
    };
    if b.devices.is_empty() {
        return Err(RunError::Io("the backend lists no device".into()));
    }
    if b.is_plain_cpu() {
        return Ok(None);
    }
    plan_run(
        plan,
        b.devices.clone(),
        declared,
        options.threads.max(1),
        b.partition,
        b.finalize,
        over,
    )
    .map(Some)
    .map_err(RunError::Budget)
}

/// Use the same scheduler, delivery path and ordered owners for replay and recording.
/// Required sinks are built in order of first attachment (stream order, then each
/// stream's sink order); `zmq_preview` sinks run on the preview thread when
/// `preview` is set and are never required.
fn render_all(
    plan: &RunPlan,
    options: &RunOptions,
    devices: Option<&DeviceSet>,
    pacer: &mut dyn Pacer,
    mut make_sink: impl FnMut(SinkSpec<'_>) -> Result<Box<dyn BlockSink>, RunError>,
    preview: bool,
    control: Control<'_>,
) -> Result<(Vec<OutputRecord>, PipelineResult, Telemetry), RunError> {
    let scheduler = Scheduler::new(plan, options.threads.max(1))?;
    let network = |name: &str| plan.resolved.network_sinks.iter().find(|k| k.name == name);
    let is_preview = |name: &str| network(name).is_some_and(|k| k.kind == "zmq_preview");
    let mut names: Vec<&str> = Vec::new();
    for s in &plan.streams {
        for n in &s.resolved.sinks {
            if !is_preview(n) && !names.contains(&n.as_str()) {
                names.push(n);
            }
        }
    }
    let mut sinks = Vec::with_capacity(names.len());
    for name in &names {
        let attached: Vec<usize> = (0..plan.streams.len())
            .filter(|&i| plan.streams[i].resolved.sinks.iter().any(|n| n == name))
            .collect();
        let streams = attached
            .iter()
            .map(|&i| StreamMeta::new(plan, i))
            .collect::<Result<_, _>>()?;
        let sink = make_sink(SinkSpec {
            name,
            network: network(name),
            streams,
        })?;
        sinks.push(((*name).to_owned(), attached, sink));
    }
    let attached: Vec<Vec<usize>> = sinks.iter().map(|(_, a, _)| a.clone()).collect();
    let preview = if preview { spawn_preview(plan)? } else { None };
    let (tx, preview) = match preview {
        Some((tx, p)) => (Some(tx), Some(p)),
        None => (None, None),
    };
    let (recordings, mut telemetry) = scheduler.controlled(control, || match devices {
        None => scheduler.run(pacer, Sinks { sinks }, tx),
        Some(set) => scheduler.run_with_devices(pacer, Sinks { sinks }, tx, set),
    })?;
    telemetry.preview_publisher_drops = preview.map_or(0, Preview::join);
    scheduler.control_metrics(&mut telemetry);
    let run = scheduler.finish();
    let mut outputs = Vec::new();
    for (i, s) in plan.streams.iter().enumerate() {
        let rate = output_rate(s)?;
        let clipped = run.clipped.get(&s.resolved.id).copied().unwrap_or(0);
        for name in &s.resolved.sinks {
            let Some(k) = recordings.iter().position(|(n, _)| n == name) else {
                continue; // preview
            };
            let slot = attached[k].iter().position(|&j| j == i).expect("attached");
            let (path, count, sha) = recordings[k].1[slot].clone();
            outputs.push(OutputRecord {
                stream_id: s.resolved.id.clone(),
                sink: name.clone(),
                tap: tap_name(s).to_owned(),
                sample_format: s.resolved.format.clone(),
                rate_num: rate.num(),
                rate_den: rate.den(),
                center_uhz: s.resolved.center_uhz,
                first_sample_index: 0,
                sample_count: count,
                sha256: sha,
                path,
                finalized: true,
                adc_clipped_components: clipped,
            });
        }
    }
    Ok((outputs, run, telemetry))
}

/// A SigMF recording of one stream on one sink, with its record path.
fn sigmf_writer(
    plan: &RunPlan,
    out: &Path,
    sink: &str,
    m: &StreamMeta,
    epoch: (i64, u32),
) -> Result<(String, SigmfWriter), RunError> {
    let s = &plan.streams[m.index];
    let dir = out.join("consumer").join(sink);
    fs::create_dir_all(&dir).map_err(|e| io_err(&dir, e))?;
    let reported = m.reported(0)?;
    let datetime = iqsim_io::utc::format_datetime(epoch.0, epoch.1, reported)?;
    let w = SigmfWriter::create(
        &dir,
        &s.resolved.id,
        sigmf_format(s.format),
        SigmfGlobal {
            sample_rate: output_rate(s)?,
            // The stream id only: the scenario's name is author text and could
            // carry truth into consumer files (prompt 13).
            description: Some(s.resolved.id.clone()),
            recorder: format!("iqsim {}", env!("CARGO_PKG_VERSION")),
        },
        vec![SigmfCapture {
            sample_start: 0,
            frequency_hz: s.resolved.center_uhz as f64 / 1e6,
            datetime: Some(datetime),
        }],
    )?;
    Ok((format!("consumer/{sink}/{}.sigmf-data", s.resolved.id), w))
}

fn write_samples_sigmf(w: &mut SigmfWriter, s: &Samples) -> Result<(), RunError> {
    match s {
        Samples::Ci16(v) => w.write_ci16(v)?,
        Samples::Cf32(v) => w.write_cf32(v)?,
    }
    w.flush()?;
    Ok(())
}

/// Every external input the resolved scenario names (contracts §6): per IQ-file
/// emitter its data file (with the parameters that interpret it as metadata) and its
/// `.sigmf-meta` file.
pub fn asset_registry(resolved: &ResolvedScenario) -> Result<AssetRegistry, RunError> {
    let mut reg = AssetRegistry::new();
    let sha = |hex_text: &str| -> Result<[u8; 32], RunError> {
        let mut out = [0u8; 32];
        hex::decode_to_slice(hex_text, &mut out)
            .map_err(|e| RunError::Io(format!("bad asset hash: {e}")))?;
        Ok(out)
    };
    for e in &resolved.emitters {
        let Some(src) = &e.source else { continue };
        if src.rx.is_some() || src.generator.is_some() {
            continue;
        }
        let meta = json!({
            "datatype": src.datatype,
            "rate": [src.rate_num, src.rate_den],
            "sample_count": src.sample_count,
            "start_ps": src.start_ps,
            "end": src.end,
            "normalization": src.normalization,
            "scale": src.scale,
            "response": serde_json::to_value(src.response).expect("response serializes"),
            "meta_sha256": src.meta_sha256,
        });
        reg.register_digest(
            AssetKind::IqInput,
            &format!("{}.data", e.name),
            &src.data_path,
            src.data_byte_len,
            sha(&src.data_sha256)?,
            &format!("sigmf/{}", src.datatype),
            Some(&meta),
        )
        .map_err(|e| RunError::Io(e.to_string()))?;
        reg.register_digest(
            AssetKind::IqInput,
            &format!("{}.meta", e.name),
            &src.meta_path,
            src.meta_byte_len,
            sha(&src.meta_sha256)?,
            "sigmf-meta",
            None,
        )
        .map_err(|e| RunError::Io(e.to_string()))?;
    }
    for p in &resolved.platforms {
        if let Some(o) = &p.orbit {
            reg.register_digest(
                AssetKind::OrbitElements,
                &p.name,
                &o.path,
                o.byte_len,
                sha(&o.sha256)?,
                &o.format,
                None,
            )
            .map_err(|e| RunError::Io(e.to_string()))?;
        }
    }
    if let ResolvedGeoid::Grid {
        path,
        byte_len,
        sha256,
        width,
        height,
        offset_m,
        scale_m,
        interpolation,
    } = &resolved.world.geoid
    {
        let meta = json!({
            "width": width,
            "height": height,
            "offset_m": offset_m,
            "scale_m": scale_m,
            "interpolation": interpolation,
        });
        reg.register_digest(
            AssetKind::GeoidGrid,
            "geoid",
            path,
            *byte_len,
            sha(sha256)?,
            iqsim_geo::geoid::GEOID_FORMAT,
            Some(&meta),
        )
        .map_err(|e| RunError::Io(e.to_string()))?;
    }
    if let Some(h) = &resolved.hil {
        // Calibration and path-loss tables: replay verifies their bytes before
        // rendering (plan, Validation strategy, "Replay inputs").
        for d in &h.devices {
            let meta = json!({"model": d.model.name(), "serial": d.serial});
            reg.register_digest(
                AssetKind::CalibrationTable,
                &format!("hil/{}/calibration", d.name),
                &d.calibration.path,
                d.calibration.byte_len,
                sha(&d.calibration.sha256)?,
                iqsim_contracts::hil::CALIBRATION_FORMAT,
                Some(&meta),
            )
            .map_err(|e| RunError::Io(e.to_string()))?;
        }
        for t in &h.tx {
            for l in &t.losses {
                let Some(table) = &l.table else { continue };
                reg.register_digest(
                    AssetKind::CalibrationTable,
                    &format!("hil/{}/{}/{}", t.device, t.channel, l.name),
                    &table.path,
                    table.byte_len,
                    sha(&table.sha256)?,
                    iqsim_contracts::hil::PATH_LOSS_FORMAT,
                    None,
                )
                .map_err(|e| RunError::Io(e.to_string()))?;
            }
        }
    }
    if let Some(crate::atmosphere::ResolvedIonosphere::Ionex {
        path,
        byte_len,
        sha256,
        metadata,
        ..
    }) = resolved
        .atmosphere
        .as_ref()
        .and_then(|a| a.ionosphere.as_ref())
    {
        reg.register_digest(
            AssetKind::IonexMap,
            "atmosphere.ionosphere.ionex",
            path,
            *byte_len,
            sha(sha256)?,
            metadata.format,
            Some(&json!(metadata)),
        )
        .map_err(|e| RunError::Io(e.to_string()))?;
    }
    if let Some(g) = &resolved.gnss {
        reg.register_digest(
            AssetKind::GnssNavigation,
            "gnss.navigation",
            &g.path,
            g.byte_len,
            sha(&g.sha256)?,
            &g.format,
            None,
        )
        .map_err(|e| RunError::Io(e.to_string()))?;
    }
    if let Some(r) = resolved
        .propagation
        .as_ref()
        .and_then(|p| p.reflection.as_ref())
        && let crate::propagation::ResolvedMaterial::Table {
            path,
            byte_len,
            sha256,
            metadata,
            ..
        } = &r.ground
    {
        reg.register_digest(
            AssetKind::GroundTable,
            "propagation.reflection.table",
            path,
            *byte_len,
            sha(sha256)?,
            metadata.format,
            Some(&json!(metadata)),
        )
        .map_err(|e| RunError::Io(e.to_string()))?;
    }
    if let crate::terrain::ResolvedTerrain::Tiles { tiles, .. } = &resolved.world.terrain {
        let geoid_model = match &resolved.world.geoid {
            ResolvedGeoid::Zero => "zero".to_owned(),
            ResolvedGeoid::Grid { sha256, .. } => format!("grid:{sha256}"),
        };
        for t in tiles {
            reg.register_digest(
                AssetKind::TerrainTile,
                &format!("terrain/{}", t.rel_path),
                &t.path,
                t.byte_len,
                sha(&t.sha256)?,
                &t.format,
                Some(&crate::terrain::tile_metadata(t, &geoid_model)),
            )
            .map_err(|e| RunError::Io(e.to_string()))?;
        }
    }
    for a in &resolved.antennas {
        register_grids(&mut reg, &a.name, &a.model, &sha)?;
    }
    if let Some(library) = &resolved.library {
        for item in &library.items {
            reg.register_digest(
                AssetKind::LibraryItem,
                &format!("{}/{}", item.kind, item.name),
                &item.path,
                item.byte_len,
                sha(&item.sha256)?,
                LIBRARY_ITEM_FORMAT,
                None,
            )
            .map_err(|e| RunError::Io(e.to_string()))?;
        }
    }
    for p in &resolved.platforms {
        if let Some(af) = &p.airframe
            && let Some(f) = &af.file
        {
            reg.register_digest(
                AssetKind::Airframe,
                &format!("{}.airframe", p.name),
                &f.path,
                f.byte_len,
                sha(&f.sha256)?,
                "iqsim-airframe-toml",
                None,
            )
            .map_err(|e| RunError::Io(e.to_string()))?;
        }
    }
    Ok(reg)
}

/// Registers the pattern grid of antenna `name` (or of its array element).
fn register_grids(
    reg: &mut AssetRegistry,
    name: &str,
    model: &crate::antenna::ResolvedAntennaModel,
    sha: &dyn Fn(&str) -> Result<[u8; 32], RunError>,
) -> Result<(), RunError> {
    use crate::antenna::ResolvedAntennaModel as M;
    match model {
        M::Grid { file } => reg
            .register_digest(
                AssetKind::AntennaPattern,
                name,
                &file.path,
                file.byte_len,
                sha(&file.sha256)?,
                "iqsim-pattern/1",
                None,
            )
            .map_err(|e| RunError::Io(e.to_string())),
        M::Array { element, .. } => register_grids(reg, &format!("{name}.element"), element, sha),
        _ => Ok(()),
    }
}

/// Length and SHA-256 of a file, read in bounded chunks.
fn file_digest(path: &str) -> Result<(u64, [u8; 32]), std::io::Error> {
    use sha2::{Digest, Sha256};
    use std::io::Read;
    let mut f = fs::File::open(path)?;
    let mut h = Sha256::new();
    let mut buf = vec![0u8; 1 << 20];
    let mut len = 0u64;
    loop {
        let n = f.read(&mut buf)?;
        if n == 0 {
            break;
        }
        len += n as u64;
        h.update(&buf[..n]);
    }
    Ok((len, h.finalize().into()))
}

fn unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_millis() as u64)
}

/// Runs a scenario offline into `out` (which must not exist or be empty) and returns
/// the manifest it wrote to `out/run/manifest.json`.
pub fn run_offline(
    scenario: &Path,
    out: &Path,
    options: RunOptions,
) -> Result<RunManifest, RunError> {
    prepare_run(scenario, options, false)?.record(out, None)
}

/// Record a wall-clock paced run. Late blocks and required delivery timeouts
/// abort the run and leave no success manifest.
pub fn run_realtime(
    scenario: &Path,
    out: &Path,
    options: RunOptions,
) -> Result<RunManifest, RunError> {
    prepare_run(scenario, options, true)?.record(out, None)
}

/// Record a run under an operator service. The scheduler waits for Start.
pub fn run_controlled(
    scenario: &Path,
    out: &Path,
    options: RunOptions,
    realtime: bool,
    service: &mut dyn iqsim_contracts::control::ControlService,
) -> Result<RunManifest, RunError> {
    prepare_run(scenario, options, realtime)?.record(out, Some(service))
}

// Keep the original resolved inputs in the manifest and consumer knowledge.
// Privileged truth follows the actual flight plans and drained output prefix.
pub(crate) fn final_plan<'a>(
    plan: &'a RunPlan,
    run: &PipelineResult,
) -> std::borrow::Cow<'a, RunPlan> {
    if run.commands.is_empty() {
        return std::borrow::Cow::Borrowed(plan);
    }
    let mut result = plan.clone();
    let r = &mut result.resolved;
    r.duration_ps = r
        .duration_ps
        .min((run.blocks as i64).saturating_mul(r.block_ps));
    if let Some(ts) = &run.trajectories {
        r.trajectories = ts.clone();
        for (i, e) in result.emitters.iter_mut().enumerate() {
            e.trajectory = ts.0[&r.emitters[result.channels[i].0].platform].clone();
        }
    }
    for s in &mut result.streams {
        s.scene.emitters.clone_from(&result.emitters);
        s.scene.receiver = r.trajectories.0[&s.resolved.platform].clone();
        s.resolved.sample_count = s
            .resolved
            .sample_count
            .min(run.blocks.saturating_mul(s.resolved.block_len));
    }
    std::borrow::Cow::Owned(result)
}

/// Validated input and device placement held across control endpoint binding.
pub struct PreparedRun {
    loaded: LoadedScenario,
    plan: RunPlan,
    options: RunOptions,
    partition: Option<RunPartition>,
    realtime: bool,
    warnings: String,
    budget: iqsim_scenario::budget::Budget,
}

/// Plans once and admits the complete budget before creating outputs or endpoints.
pub fn prepare_run(
    scenario: &Path,
    options: RunOptions,
    realtime: bool,
) -> Result<PreparedRun, RunError> {
    let parts = load_parts(scenario, &LibrarySearch::Scenario)?;
    let plan = RunPlan::new(parts.loaded.resolved.clone())?;
    let partition = plan_backend(&plan, &options, &parts.loaded.devices, &|traffic| {
        crate::partition::overloads(&parts.scenario, traffic)
    })?;
    let traffic = partition
        .as_ref()
        .map_or_else(Vec::new, |p| p.transfers.clone());
    let budget = iqsim_scenario::budget::budget_with(&parts.scenario, realtime, traffic);
    let mut warnings = String::new();
    let mut errors = String::new();
    for d in iqsim_scenario::budget::diagnostics(&budget, &parts.scenario) {
        let dst = if d.is_error() {
            &mut errors
        } else {
            &mut warnings
        };
        dst.push_str(&parts.sources.render(&d));
    }
    if !errors.is_empty() {
        return Err(RunError::Budget(errors));
    }
    Ok(PreparedRun {
        loaded: parts.loaded,
        plan,
        options,
        partition,
        realtime,
        warnings,
        budget,
    })
}

impl PreparedRun {
    pub(crate) fn survey(
        &self,
        limit: std::time::Duration,
    ) -> Result<crate::estimate::Survey, RunError> {
        crate::estimate::survey_start(&self.plan, limit)
    }

    /// Whether this run will keep up with real time on this machine (contracts §34), from
    /// at most about `limit` of surveying its start. It changes nothing in the run.
    pub fn estimate(
        &self,
        profile: Option<&crate::estimate::Profile>,
        limit: std::time::Duration,
    ) -> Result<crate::estimate::Estimate, RunError> {
        let survey = self.survey(limit)?;
        let threads = self.options.threads.max(1);
        let machine = crate::estimate::Machine::cpu(profile, threads, survey.streams.len());
        let machine = match &self.partition {
            None => machine,
            Some(p) => {
                machine.with_devices(profile, &p.devices, &p.plan.assignments, Some(&p.memory))
            }
        };
        Ok(crate::estimate::estimate(
            &survey,
            &machine.with_budget(&self.budget),
        ))
    }

    /// Host-specific diagnostics kept outside deterministic run data.
    pub fn budget_warnings(&self) -> &str {
        &self.warnings
    }

    /// The scenario's radios and mappings, when it transmits on hardware (§27).
    pub fn hil_plan(&self) -> Option<&crate::hil::ResolvedHil> {
        self.plan.resolved.hil.as_ref()
    }

    /// Records the admitted run, optionally under an operator service. A scenario
    /// that maps antenna ports to radios is refused: it needs
    /// [`Self::record_hardware`] (`sim run --hil`), since wall-clock and device pacing
    /// never mix.
    pub fn record(
        self,
        out: &Path,
        service: Option<&mut dyn iqsim_contracts::control::ControlService>,
    ) -> Result<RunManifest, RunError> {
        if let Some(h) = self.hil_plan() {
            let radios: Vec<&str> = h.devices.iter().map(|d| d.name.as_str()).collect();
            return Err(RunError::Resolve(ResolveError(format!(
                "the scenario transmits on radio{} {} ([[hil.tx]]); run it with `sim run --hil` (a build with UHD support, `sim-uhd`)",
                if radios.len() == 1 { "" } else { "s" },
                radios.join(", ")
            ))));
        }
        self.record_with(out, service, None, None)
    }

    /// Records a hardware-in-the-loop run (contracts §27): the radios' sink, built by
    /// `factory` from [`Self::hil_plan`], receives every transmitted antenna port and
    /// paces the pipeline through its blocking sends ([`crate::pipeline::DevicePaced`]).
    /// The manifest's `run_mode` is `hil` and its `hil` record holds what the radios
    /// negotiated. Replay needs no hardware: it re-hashes the same streams.
    pub fn record_hardware(
        self,
        out: &Path,
        service: Option<&mut dyn iqsim_contracts::control::ControlService>,
        factory: Box<crate::hil::HardwareFactory<'_>>,
    ) -> Result<RunManifest, RunError> {
        if self.hil_plan().is_none() {
            return Err(RunError::Resolve(ResolveError(
                "`--hil` needs a scenario with [[hil.tx]] mappings".to_owned(),
            )));
        }
        self.record_with(out, service, Some(factory), None)
    }

    /// Expected input device for a live acquisition.
    pub fn rx_config(&self) -> Option<&crate::rx::Config> {
        crate::rx::config(&self.plan.resolved)
    }

    /// Acquire an SDR emitter with a fixed delayed output clock.
    pub fn record_rx(
        self,
        out: &Path,
        service: Option<&mut dyn iqsim_contracts::control::ControlService>,
        device: Box<dyn crate::rx::Device>,
    ) -> Result<RunManifest, RunError> {
        self.record_with(out, service, None, Some(device))
    }

    fn record_with(
        self,
        out: &Path,
        service: Option<&mut dyn iqsim_contracts::control::ControlService>,
        factory: Option<Box<crate::hil::HardwareFactory<'_>>>,
        device: Option<Box<dyn crate::rx::Device>>,
    ) -> Result<RunManifest, RunError> {
        if self.rx_config().is_some() != device.is_some() || (device.is_some() && !self.realtime) {
            return Err(RunError::Io(
                "sdr_rx requires --realtime and an RX device".into(),
            ));
        }
        let start_ms = unix_ms();
        let started = Instant::now();
        let Self {
            loaded,
            plan,
            options,
            partition,
            realtime,
            ..
        } = self;
        let mut device_paced = crate::pipeline::DevicePaced;
        let (mode, default_pacer): (&str, &mut dyn Pacer) = if factory.is_some() {
            ("hil", &mut device_paced)
        } else if realtime {
            ("realtime", &mut WallClock)
        } else {
            ("offline", &mut Unpaced)
        };
        if out.exists() {
            let mut entries = fs::read_dir(out).map_err(|e| io_err(out, e))?;
            if entries.next().is_some() {
                return Err(RunError::Io(format!(
                    "{}: the output directory is not empty",
                    out.display()
                )));
            }
        }
        let run_dir = out.join("run");
        fs::create_dir_all(&run_dir).map_err(|e| io_err(&run_dir, e))?;
        write_library(&run_dir, &loaded)?;
        let mut input = crate::rx::InputClock {
            plan: &plan,
            dir: &run_dir,
            device,
            capture: None,
        };
        let pacer: &mut dyn Pacer = if input.device.is_some() {
            &mut input
        } else {
            default_pacer
        };
        let epoch = (plan.resolved.epoch_unix_seconds, plan.resolved.epoch_nanos);
        let mut factory = factory;
        let hil_record: std::sync::Arc<std::sync::Mutex<Option<iqsim_contracts::hil::HilRecord>>> =
            Default::default();

        let (outputs, run, telemetry) = render_all(
            &plan,
            &options,
            partition.as_ref().map(|p| &p.set),
            pacer,
            |spec| match spec.network {
                None => {
                    let mut writers = Vec::with_capacity(spec.streams.len());
                    for m in &spec.streams {
                        writers.push(sigmf_writer(&plan, out, spec.name, m, epoch)?);
                    }
                    Ok(Box::new(PerStream {
                        writers,
                        write: |(_, w): &mut (String, SigmfWriter), samples: &Samples| {
                            write_samples_sigmf(w, samples)
                        },
                        close: |(path, w): (String, SigmfWriter)| {
                            let summary = w.finish()?;
                            Ok((path, summary.sample_count, summary.sha256_hex()))
                        },
                        // File close also synchronizes all data and metadata to stable storage.
                        timeout: std::time::Duration::from_secs(5),
                    }) as Box<dyn BlockSink>)
                }
                Some(k) if k.kind == "zmq_framed" => {
                    Ok(Box::new(FramedSink::start(k, spec.streams)?) as Box<dyn BlockSink>)
                }
                Some(k) if k.kind == "uhd_tx" => {
                    let (Some(hil), Some(make)) = (plan.resolved.hil.as_ref(), factory.take())
                    else {
                        return Err(RunError::Sink {
                            sink: k.name.clone(),
                            message: "no radio sink was supplied".to_owned(),
                        });
                    };
                    let sink = make(hil)?;
                    Ok(Box::new(crate::sinks::RadioSink::new(
                        hil,
                        &spec.streams,
                        sink,
                        hil_record.clone(),
                    )?) as Box<dyn BlockSink>)
                }
                Some(k) => Ok(Box::new(VitaSink::start(k, spec.streams)?) as Box<dyn BlockSink>),
            },
            true,
            service.map_or(Control::None, |service| Control::Live(&run_dir, service)),
        )?;

        let controlled = run.event_log.is_some();
        let early = controlled
            && u128::from(run.blocks) * (plan.resolved.block_ps as u128)
                < plan.resolved.duration_ps as u128;
        let rx = input
            .capture
            .map(|capture| capture.finish(early))
            .transpose()?;
        crate::rx::verify(&plan.resolved, &run_dir, rx.as_ref(), early)?;
        let telemetry_path = run_dir.join("telemetry.json");
        fs::write(
            &telemetry_path,
            serde_json::to_vec(&telemetry).expect("telemetry serializes"),
        )
        .map_err(|e| io_err(&telemetry_path, e))?;
        let actual = final_plan(&plan, &run);
        let truth = canonical_json(&truth_record(&actual, &run)?);
        let truth_path = run_dir.join("truth.json");
        fs::write(&truth_path, &truth).map_err(|e| io_err(&truth_path, e))?;
        let exports = crate::exports::run_exports(&plan, &run)?;
        for f in &exports {
            let path = out.join(&f.path);
            if let Some(dir) = path.parent() {
                fs::create_dir_all(dir).map_err(|e| io_err(dir, e))?;
            }
            fs::write(&path, &f.bytes).map_err(|e| io_err(&path, e))?;
        }

        let resolved = serde_json::to_value(&plan.resolved).expect("resolved scenario serializes");
        let manifest = RunManifest {
            manifest_schema_version: MANIFEST_SCHEMA_VERSION,
            numeric_contract_version: NUMERIC_CONTRACT_VERSION,
            build: build_identity(),
            scenario: ScenarioRecord {
                source_path: loaded.path.display().to_string(),
                source_sha256: sha256_hex(&loaded.bytes),
                resolved_sha256: canonical_sha256(&resolved),
                resolved,
            },
            seed: plan.resolved.seed,
            run_mode: mode.to_owned(),
            block_ps: plan.resolved.block_ps,
            duration_ps: plan.resolved.duration_ps,
            assets: asset_registry(&plan.resolved)?.records(),
            warnings: resolution_warnings(&plan.resolved),
            event_log: run.event_log.clone(),
            outputs,
            truth: TruthRecord {
                path: "run/truth.json".to_owned(),
                sha256: sha256_hex(&truth),
            },
            exports: exports
                .iter()
                .map(crate::exports::ExportFile::record)
                .collect(),
            backend: backend_record(&options, partition.as_ref()),
            rx,
            hil: hil_record.lock().map_or(None, |mut r| r.take()),
            nondeterministic: NondeterministicRecord {
                wall_clock_start_unix_ms: start_ms,
                wall_clock_end_unix_ms: unix_ms(),
                host: None,
                render_seconds: started.elapsed().as_secs_f64(),
            },
        };
        let manifest_path = run_dir.join("manifest.json");
        fs::write(&manifest_path, manifest.to_json()).map_err(|e| io_err(&manifest_path, e))?;
        Ok(manifest)
    }
}

/// What replay verified.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ReplayReport {
    /// Streams re-rendered and matched.
    pub outputs_matched: usize,
    /// The manifest's deterministic hash.
    pub deterministic_sha256: String,
}

/// Checks a run manifest's inputs, re-renders the run and compares every output and
/// the truth record. Nothing is rendered unless every input check passes.
pub fn replay(manifest_path: &Path, options: RunOptions) -> Result<ReplayReport, RunError> {
    replay_with(manifest_path, options, None)
}

/// The asset records with library items' paths blanked: a bundle replay finds the same
/// bytes at different paths.
fn without_library_paths(records: &[AssetRecord]) -> Vec<AssetRecord> {
    records
        .iter()
        .cloned()
        .map(|mut r| {
            if r.kind == AssetKind::LibraryItem {
                r.resolved_path.clear();
            }
            r
        })
        .collect()
}

/// [`replay`], optionally taking library items only from `library_bundle`, a directory
/// laid out like a library root (the run's own `run/library` is one). Each recorded
/// item must be in the bundle with the recorded length and SHA-256, and the scenario's
/// `[library] paths` are ignored, so nothing on them can be picked up instead.
pub fn replay_with(
    manifest_path: &Path,
    options: RunOptions,
    library_bundle: Option<&Path>,
) -> Result<ReplayReport, RunError> {
    let prepared = prepare_replay(manifest_path, library_bundle, None)?;
    render_replay(prepared, options)
}

/// A run whose every input checked out, ready to re-render.
pub(crate) struct PreparedReplay {
    rx: Option<crate::plan::IqFileSource>,
    /// The run's manifest.
    pub(crate) manifest: RunManifest,
    /// The directory holding the manifest (and the event log, if any).
    pub(crate) dir: PathBuf,
    /// The scenario as resolved from the files actually read (inside a bundle, their
    /// bundle paths).
    pub(crate) resolved: ResolvedScenario,
    /// The scenario's declared devices (contracts §24).
    pub(crate) devices: Vec<DeclaredDevice>,
}

/// Every check replay makes before rendering: the manifest, the build, the scenario
/// source, every asset, the resolved scenario and the asset list. With `relocation`,
/// recorded input paths are read from their bundle copies and the scenario resolved
/// there is compared with the record under its recorded paths.
pub(crate) fn prepare_replay(
    manifest_path: &Path,
    library_bundle: Option<&Path>,
    relocation: Option<&crate::bundle::Relocation>,
) -> Result<PreparedReplay, RunError> {
    // The file a recorded input path is read from.
    let actual = |recorded: &str| -> Result<PathBuf, String> {
        match relocation {
            None => Ok(PathBuf::from(recorded)),
            Some(r) => r.to_actual(recorded),
        }
    };
    let digest = |recorded: &str| -> Result<(u64, [u8; 32]), String> {
        let path = actual(recorded)?;
        if let Some(r) = relocation
            && !path.to_str().is_some_and(|p| r.is_bundled(p))
        {
            return Err(format!(
                "{} is not one of the bundle's files",
                path.display()
            ));
        }
        let text = path
            .to_str()
            .ok_or_else(|| format!("{} is not UTF-8", path.display()))?;
        file_digest(text).map_err(|e| format!("{}: {e}", path.display()))
    };
    if !manifest_path.exists() && manifest_path.with_file_name("events.jsonl").exists() {
        return Err(RunError::Replay(
            "incomplete controlled run, missing manifest".into(),
        ));
    }
    let text = fs::read_to_string(manifest_path).map_err(|e| io_err(manifest_path, e))?;
    let m = RunManifest::from_json(&text).map_err(RunError::Replay)?;
    if m.numeric_contract_version != NUMERIC_CONTRACT_VERSION {
        return Err(RunError::Replay(format!(
            "numeric contract version {} differs from this build's {NUMERIC_CONTRACT_VERSION}",
            m.numeric_contract_version
        )));
    }
    let build = build_identity();
    if m.build != build {
        return Err(RunError::Replay(format!(
            "the run was made by a different build ({:?}); this is {:?}. Compare against stored goldens instead",
            m.build, build
        )));
    }
    if m.rx.is_some() && m.run_mode != "realtime" {
        return Err(RunError::Replay("RX recording needs realtime mode".into()));
    }
    if !matches!(m.run_mode.as_str(), "offline" | "realtime" | "hil") {
        return Err(RunError::Replay(format!("unknown run mode {}", m.run_mode)));
    }
    let dir = manifest_path.parent().unwrap_or(Path::new("."));
    if m.event_log.is_none() && dir.join("events.jsonl").exists() {
        return Err(RunError::Replay(
            "event-log replay: missing log identity".into(),
        ));
    }
    let source = &actual(&m.scenario.source_path).map_err(RunError::Replay)?;
    if let Some(r) = relocation
        && !source.to_str().is_some_and(|p| r.is_bundled(p))
    {
        return Err(RunError::Replay(format!(
            "scenario {} is not one of the bundle's files",
            source.display()
        )));
    }
    let bytes = fs::read(source).map_err(|e| {
        RunError::Replay(format!("scenario {} cannot be read: {e}", source.display()))
    })?;
    if sha256_hex(&bytes) != m.scenario.source_sha256 {
        return Err(RunError::Replay(format!(
            "scenario {} changed since the run",
            source.display()
        )));
    }
    if canonical_sha256(&m.scenario.resolved) != m.scenario.resolved_sha256 {
        return Err(RunError::Replay(
            "the manifest's resolved scenario does not match its hash".to_owned(),
        ));
    }
    let search = match library_bundle {
        None => {
            AssetRegistry::verify_digests(&m.assets, digest)
                .map_err(|e| RunError::Replay(e.to_string()))?;
            LibrarySearch::Scenario
        }
        Some(bundle) => {
            let bundle = fs::canonicalize(bundle).map_err(|e| {
                RunError::Replay(format!(
                    "library bundle {} cannot be opened: {e}",
                    bundle.display()
                ))
            })?;
            let (library, other): (Vec<AssetRecord>, Vec<AssetRecord>) = m
                .assets
                .iter()
                .cloned()
                .partition(|a| a.kind == AssetKind::LibraryItem);
            AssetRegistry::verify_digests(&other, digest)
                .map_err(|e| RunError::Replay(e.to_string()))?;
            for r in &library {
                // `<kind dir>/<name>` only: a manifest cannot point outside the bundle.
                let valid = r.logical_name.split_once('/').is_some_and(|(dir, name)| {
                    iqsim_scenario::LibraryKind::from_dir(dir).is_some()
                        && !name.is_empty()
                        && name
                            .chars()
                            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
                });
                if !valid {
                    return Err(RunError::Replay(format!(
                        "library item name {:?} is not <kind>/<name>",
                        r.logical_name
                    )));
                }
                let path = bundle.join(format!("{}.toml", r.logical_name));
                // The bundle must hold its items itself: no link out of it.
                if fs::canonicalize(&path).is_ok_and(|real| !real.starts_with(&bundle)) {
                    return Err(RunError::Replay(format!(
                        "library item {} links out of the bundle ({})",
                        r.logical_name,
                        path.display()
                    )));
                }
                let (len, sha) = file_digest(&path.display().to_string()).map_err(|e| {
                    RunError::Replay(format!(
                        "library item {} is not in the bundle ({}): {e}",
                        r.logical_name,
                        path.display()
                    ))
                })?;
                if len != r.byte_len || hex::encode(sha) != r.sha256 {
                    return Err(RunError::Replay(format!(
                        "library item {} in the bundle differs from the run's",
                        r.logical_name
                    )));
                }
            }
            LibrarySearch::Only(vec![bundle])
        }
    };
    let loaded = match relocation {
        None => load_scenario_with(source, &search)?,
        Some(r) => {
            // Inside a bundle, resolution may open only the bundle's indexed files:
            // anything else is refused before it is opened (contracts §22.4).
            let r = r.clone();
            let guard: crate::plan::InputGuard = std::sync::Arc::new(move |path: &Path| match path
                .to_str()
            {
                Some(text) if r.is_bundled(text) => Ok(()),
                _ => Err(format!(
                    "{} is not one of the bundle's files; reference inputs by plain paths relative to the scenario so they travel with it",
                    path.display()
                )),
            });
            crate::plan::with_input_guard(guard, || load_scenario_with(source, &search))?
        }
    };
    // The scenario under its recorded input paths (the same as `loaded.resolved` unless
    // it was resolved inside a bundle).
    let mut recorded = loaded.resolved.clone();
    if let Some(r) = relocation {
        // Every input must have been read from the bundle: one named by an absolute
        // path outside it would come from the replay machine's own files.
        let mut outside = Vec::new();
        recorded.map_input_paths(&mut |p| {
            if !r.is_bundled(p) {
                outside.push(p.to_owned());
            }
            r.to_recorded(p)
        });
        if !outside.is_empty() {
            return Err(RunError::Replay(format!(
                "inputs outside the bundle: {}. The scenario names them by absolute paths; reference them relative to the scenario so they travel with it",
                outside.join(", ")
            )));
        }
    }
    let resolved = serde_json::to_value(&recorded).expect("resolved scenario serializes");
    if let Some(r) = relocation
        && serde_json::to_string(&resolved)
            .expect("resolved scenario serializes")
            .contains(&format!("{}/", r.actual_root()))
    {
        return Err(RunError::Replay(
            "a path inside the bundle is left in the resolved scenario: this build cannot relocate every input of this run".to_owned(),
        ));
    }
    if canonical_sha256(&resolved) != m.scenario.resolved_sha256 {
        // Name the terrain when its selection is what changed (a tile added to, or
        // re-dated in, the terrain directory).
        if resolved["world"]["terrain"] != m.scenario.resolved["world"]["terrain"] {
            return Err(RunError::Replay(
                "the scenario resolves differently in this build: the terrain directory now selects different tiles (or tile metadata) than the recorded run".to_owned(),
            ));
        }
        return Err(RunError::Replay(
            "the scenario resolves differently in this build".to_owned(),
        ));
    }
    if m.seed != recorded.seed
        || m.block_ps != recorded.block_ps
        || m.duration_ps != recorded.duration_ps
    {
        return Err(RunError::Replay(
            "seed, block or duration differ from the resolved scenario".to_owned(),
        ));
    }
    if m.warnings != resolution_warnings(&recorded) {
        return Err(RunError::Replay(
            "the manifest's warnings differ from the resolved scenario's".to_owned(),
        ));
    }
    // Every asset the resolved scenario needs, with the same identity and metadata
    // (review fix: an omitted or edited record used to pass, because only the
    // listed files were verified).
    let assets = asset_registry(&recorded)?.records();
    let same = if library_bundle.is_some() {
        without_library_paths(&assets) == without_library_paths(&m.assets)
    } else {
        assets == m.assets
    };
    if !same {
        return Err(RunError::Replay(
            "the manifest's asset list differs from what the scenario resolves to".to_owned(),
        ));
    }
    let rx = crate::rx::verify(&loaded.resolved, dir, m.rx.as_ref(), m.event_log.is_some())?;
    Ok(PreparedReplay {
        rx,
        manifest: m,
        dir: dir.to_path_buf(),
        resolved: loaded.resolved,
        devices: loaded.devices,
    })
}

/// Re-renders a prepared replay into hashing sinks and compares every output, the
/// truth record and the exports with the manifest.
pub(crate) fn render_replay(
    prepared: PreparedReplay,
    options: RunOptions,
) -> Result<ReplayReport, RunError> {
    let PreparedReplay {
        rx,
        manifest: m,
        dir,
        resolved,
        devices,
    } = prepared;
    let dir = dir.as_path();
    // Every input checks out: re-render into hashing sinks.
    let plan = RunPlan::new(resolved)?;
    if let Some(input) = rx {
        crate::rx::bind(&plan, input);
    }
    // Replay is unpaced: device transfers need no budget check.
    let partition = plan_backend(&plan, &options, &devices, &|_| Default::default())?;
    let (outputs, run, _) = render_all(
        &plan,
        &options,
        partition.as_ref().map(|p| &p.set),
        &mut Unpaced,
        |spec| {
            let writers = spec
                .streams
                .iter()
                .map(|m| {
                    let path = match spec.network {
                        None => format!("consumer/{}/{}.sigmf-data", spec.name, m.id),
                        Some(k) if k.kind == "uhd_tx" => plan
                            .resolved
                            .hil
                            .as_ref()
                            .map_or_else(String::new, |h| crate::hil::record_path(h, &m.id)),
                        Some(k) => crate::sinks::network_path(k, &m.id),
                    };
                    (
                        path,
                        CheckedSampleSink::new(std::io::sink(), sigmf_format(m.format)),
                    )
                })
                .collect();
            Ok(Box::new(PerStream {
                writers,
                write: |(_, w): &mut (String, CheckedSampleSink<std::io::Sink>),
                        samples: &Samples| {
                    match samples {
                        Samples::Ci16(v) => w.write_ci16(v)?,
                        Samples::Cf32(v) => w.write_cf32(v)?,
                    }
                    Ok(())
                },
                close: |(path, w): (String, CheckedSampleSink<std::io::Sink>)| {
                    Ok((path, w.sample_count(), hex::encode(w.sha256())))
                },
                timeout: std::time::Duration::from_secs(5),
            }) as Box<dyn BlockSink>)
        },
        false,
        m.event_log
            .as_ref()
            .map_or(Control::None, |e| Control::Replay(dir, e)),
    )?;
    if outputs != m.outputs {
        let which = outputs
            .iter()
            .zip(&m.outputs)
            .find(|(a, b)| a != b)
            .map_or("the stream list".to_owned(), |(a, _)| {
                format!("stream \"{}\"", a.stream_id)
            });
        return Err(RunError::Replay(format!("{which} re-rendered differently")));
    }
    let actual = final_plan(&plan, &run);
    let truth = canonical_json(&truth_record(&actual, &run)?);
    if sha256_hex(&truth) != m.truth.sha256 {
        return Err(RunError::Replay("the truth record differs".to_owned()));
    }
    let exports: Vec<_> = crate::exports::run_exports(&plan, &run)?
        .iter()
        .map(crate::exports::ExportFile::record)
        .collect();
    if exports != m.exports {
        let which = exports
            .iter()
            .zip(&m.exports)
            .find(|(a, b)| a != b)
            .map_or("the export list".to_owned(), |(a, _)| {
                format!("export \"{}\"", a.name)
            });
        return Err(RunError::Replay(format!("{which} differs")));
    }
    Ok(ReplayReport {
        outputs_matched: outputs.len(),
        deterministic_sha256: m.deterministic_sha256(),
    })
}
