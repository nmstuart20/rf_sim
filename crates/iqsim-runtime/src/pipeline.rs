//! The block pipeline: behavior, the shared commit boundary and every stream's render,
//! block by block (contracts §4, §16, §19). [`Scheduler`] runs these stages
//! concurrently with a single bounded window. [`Pipeline::step`] uses the
//! same operations synchronously for validation and manual stepping.
//!
//! One [`Pipeline`] is the v1 commit actor. It owns the [`CommitBoundary`], the
//! behavior [`Engine`] and the [`LinkModel`], so command admission and stage
//! advancement are serialized by `&mut self`. Per block b:
//!
//! 1. For every stream, the block's receive interval `[first acquisition, last
//!    acquisition]` from its ClockMap (the whole block, also when the last one is
//!    truncated).
//! 2. Behavior advances to the largest horizon (interval end plus the stream's filter
//!    lead), reserving `[C, horizon)` first within the shared latency budget.
//!    With no stream at all, behavior advances over the render
//!    duration one nominal block at a time.
//! 3. Each rendered stream gets the emissions that can reach it in its interval, builds
//!    and renders its work list, and runs its receiver chain or port conversion.
//! 4. Emissions that can no longer reach any stream are retired from the store.
//!
//! Render progress (per stream, the next sample index) and C are distinct and both
//! reported by [`Pipeline::status`]. Streams without sinks are not rendered, but they
//! still take part in the horizons, so the behavior truth does not depend on which
//! streams have sinks.

mod ahead;
mod changes;
mod control;
mod pool;
mod schedule;
pub(crate) use control::Control;
use schedule::Trace;
pub use schedule::{
    BlockMetrics, DevicePaced, OutputBlock, Pacer, RequiredSink, Scheduler, Telemetry, Unpaced,
    WallClock,
};
use std::collections::BTreeMap;
use std::sync::{Arc, Mutex};
use std::time::Instant;

use iqsim_behavior::{
    Admission, Command, Emission, EmissionSpec, Engine, EngineConfig, EntityId, EntitySpec,
    ModeAcTransponder, Periodic, RenderReceiver, Responder, RxId, SsrInterrogator, TruthLog,
    single_pulse,
};
use iqsim_core::{
    BlockSpec, ClockMap, CommitBoundary, SampleIndex, TapResponse, TruthDuration, TruthTime,
};
use iqsim_receiver::chain::{ReceiverFront, ReceiverInput};
use iqsim_receiver::{PortConverter, ReceiverChannelState, Samples};
use iqsim_render::device::{
    Assignment, BlockSums, DeviceKind, FinalizeError, RenderDevice, render_assigned,
};
use iqsim_render::{Backend, CpuBackend};

use crate::link::LinkModel;
use crate::offline::{GeometryLog, PathFitSummary, RunError};
use crate::plan::{ResolvedEmitter, RunPlan, StreamPlan};
use crate::scene::{BlockLog, ChipFilter, SceneBuilder, SceneError};

/// Extra filter support beyond the response's own, in target samples, on each side
/// of an arrival (the fitted delay may differ from the link query's by a fraction of
/// a sample; the engine adds its own 1 µs margin as well).
const SUPPORT_MARGIN_SAMPLES: f64 = 2.0;

/// Default extra buffering beyond one block and filter support (100 ms).
pub const PIPELINE_DEPTH_PS: i64 = 100_000_000_000;

struct Render<'p> {
    builder: SceneBuilder<'p>,
    front: Option<ReceiverFront>,
    port: PortConverter,
}

struct Owner {
    chain: Option<ReceiverChannelState>,
    summaries: Vec<PathFitSummary>,
}

struct StreamRun<'p> {
    plan: &'p StreamPlan,
    rx: RxId,
    block_len: u64,
    active: bool,
}

// The ordered worker and delivery thread report completed work independently
// of the commit mutex. Neither should stall behind a durable journal sync.
#[derive(Clone, Copy, Default)]
struct Progress {
    rendered: u64,
    delivered: u64,
    render_margin_ns: Option<u64>,
    delivery_margin_ns: Option<u64>,
}

/// Pipeline horizons and progress.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PipelineStatus {
    /// The commit boundary C.
    pub commit_boundary: TruthTime,
    /// Every behavior event before this time has been processed.
    pub behavior_processed: TruthTime,
    /// Per stream id, the next sample index to render (streams without sinks stay 0).
    pub render_progress: Vec<(String, u64)>,
    /// The next block number.
    pub next_block: u64,
}

/// What a finished pipeline leaves for the truth record.
#[derive(Debug)]
pub struct PipelineResult {
    /// Per rendered stream id, the ADC clip count.
    pub clipped: BTreeMap<String, u64>,
    /// Per rendered stream id, the geometry-fit summaries (emitter order).
    pub geometry: GeometryLog,
    /// The behavior truth log.
    pub truth: TruthLog,
    /// Per render receiver (in [`RxId`] order), its stream id.
    pub receivers: Vec<String>,
    /// Entity names by id.
    pub entities: BTreeMap<u32, String>,
    /// Reservations drained before finalization.
    pub blocks: u64,
    /// Control history, excluding retries and transport diagnostics.
    pub commands: Vec<serde_json::Value>,
    /// Final event log identity for a controlled run.
    pub event_log: Option<iqsim_contracts::EventLogRecord>,
    /// Flight plans after accepted maneuvers.
    pub(crate) trajectories: Option<crate::plan::Trajectories>,
    /// Accepted live retunes per emitter name: effective instant (ps) and carrier
    /// (µHz), in time order.
    pub(crate) retunes: BTreeMap<String, Vec<(i64, i64)>>,
    /// The final commit boundary.
    pub commit_boundary: TruthTime,
    /// The final processed behavior horizon.
    pub behavior_processed: TruthTime,
}

/// The block pipeline of one run (module docs).
pub struct Pipeline<'p> {
    plan: &'p RunPlan,
    session: Option<control::Session>,
    changes: Option<changes::Changes<'p>>,
    cache: Arc<crate::scene::ResponseCache>,
    engine: Engine,
    boundary: CommitBoundary,
    links: LinkModel,
    streams: Vec<StreamRun<'p>>,
    progress: Arc<Mutex<Progress>>,
    renderers: Vec<Option<Render<'p>>>,
    owners: Vec<Option<Owner>>,
    budget_ps: i64,
    lookahead_ps: i64,
    source_lead_ps: i64,
    next_block: u64,
    nblocks: u64,
}

/// `s` seconds as picoseconds, rounded up.
fn ceil_ps(s: f64) -> TruthDuration {
    TruthDuration::from_ps(libm::ceil(s * 1e12) as i64)
}

// The listener selects the first sample at or after reception on its 1 GS/s
// truth grid. The survey at the far end of that sample's interval is inclusive.
const LISTENER_STEP_PS: i64 = 1_000;

/// The emission every pulse of `e` repeats.
fn emission_spec(e: &ResolvedEmitter) -> Option<EmissionSpec> {
    if let Some(r) = &e.radar {
        let pulses = r
            .code
            .iter()
            .enumerate()
            .map(|(i, &chip)| {
                let start_ps = i as i64 * r.chip_ps;
                iqsim_behavior::EmittedPulse {
                    start_ps,
                    rise_ps: 0,
                    fall_start_ps: start_ps + r.chip_ps,
                    fall_ps: 0,
                    amplitude: f32::from(chip),
                }
            })
            .collect();
        return Some(EmissionSpec {
            carrier_uhz: e.carrier_uhz,
            power_w: e.power_w,
            pulses,
        });
    }
    if let Some(mode) = e.dme {
        let spacing = mode.spacing_ps(e.responder.is_some());
        let pulses = [0, spacing].map(|start_ps| iqsim_behavior::EmittedPulse {
            start_ps,
            rise_ps: 2_500_000,
            fall_start_ps: start_ps + 3_500_000,
            fall_ps: 2_500_000,
            amplitude: 1.,
        });
        return Some(EmissionSpec {
            carrier_uhz: e.carrier_uhz,
            power_w: e.power_w,
            pulses: pulses.into(),
        });
    }
    if e.mode_s_address.is_some() {
        // The behavior appends the actual message from truth at transmission time.
        return Some(EmissionSpec {
            carrier_uhz: e.carrier_uhz,
            power_w: e.power_w,
            pulses: iqsim_behavior::mode_s::pulses(&[]),
        });
    }
    let p = e.pulse?;
    Some(EmissionSpec {
        carrier_uhz: e.carrier_uhz,
        power_w: e.power_w,
        pulses: vec![single_pulse(
            TruthDuration::from_ps(p.width_ps),
            TruthDuration::from_ps(p.rise_ps),
            TruthDuration::from_ps(p.fall_ps),
        )],
    })
}

fn edge_shapes(e: &ResolvedEmitter) -> Option<[i64; 2]> {
    if e.dme.is_some() {
        return Some([2_500_000; 2]);
    }
    if e.mode_s_address.is_some() || e.radar.is_some() {
        return Some([0; 2]);
    }
    e.pulse
        .map(|p| [p.rise_ps, p.fall_ps])
        .or_else(|| e.ssr_interrogator.as_ref().map(|p| [p.rise_ps, p.fall_ps]))
        .or_else(|| {
            e.mode_ac_transponder
                .as_ref()
                .map(|p| [p.rise_ps, p.fall_ps])
        })
}
impl<'p> Pipeline<'p> {
    /// Builds the engine, the link model and every stream's state.
    pub fn new(plan: &'p RunPlan) -> Result<Self, RunError> {
        Self::new_with(plan, false)
    }

    /// A pipeline that builds work lists for every stream, with or without sinks,
    /// for [`Pipeline::survey_step`] (`sim dry-run`). Behavior and horizons are the
    /// same as [`Pipeline::new`]'s: streams without sinks take part in those anyway.
    pub(crate) fn new_survey(plan: &'p RunPlan) -> Result<Self, RunError> {
        Self::new_with(plan, true)
    }

    fn new_with(plan: &'p RunPlan, every_stream: bool) -> Result<Self, RunError> {
        let r = &plan.resolved;
        let rendered = |s: &StreamPlan| every_stream || !s.resolved.sinks.is_empty();
        let behavior = |m: String| RunError::Resolve(crate::plan::ResolveError(m));
        // Each stream's filter support: how long before an arrival its output responds
        // (lead) and how long after the emission's end (lag).
        let mut supports = Vec::with_capacity(plan.streams.len());
        for s in &plan.streams {
            let t = &s.target;
            let resp = TapResponse::new(t.kind, t.response, t.rate, t.center_uhz)
                .map_err(SceneError::Response)?;
            let (lo, hi) = resp.support_s();
            let margin = SUPPORT_MARGIN_SAMPLES * t.rate.den() as f64 / t.rate.num() as f64;
            supports.push((
                ceil_ps((-lo).max(0.0) + margin),
                ceil_ps(hi.max(0.0) + margin),
            ));
        }
        // Every stream has an exact integral number of samples per block; its
        // acquisition skew lies in `skew_ps` (constant for ideal and fixed-offset maps).
        // Charge the entire acquisition skew and the maximum forward support once,
        // even when several stages have their own queues. Counter noise reads no
        // future truth, but we still budget its L-1 extra white samples.
        let mut lookahead_ps = 0;
        let mut earliest = 0;
        let mut owners = Vec::new();
        for (s, (lead, _)) in plan.streams.iter().zip(&supports) {
            let chain = s
                .chain
                .filter(|_| rendered(s))
                .map(ReceiverChannelState::new)
                .transpose()?;
            // Only streams with sinks run their receiver chain in a real run, so
            // only they add noise lookahead: a survey's extra chains must not
            // change latency admission or horizons.
            let noise_ps = chain
                .as_ref()
                .filter(|_| !s.resolved.sinks.is_empty())
                .and_then(|c| c.noise_taps())
                .map_or(0, |t| {
                    let rate = s.rate();
                    let ps = ((t.len() - 1) as u128 * u128::from(rate.den()) * 1_000_000_000_000)
                        .div_ceil(u128::from(rate.num()));
                    i64::try_from(ps).unwrap_or(i64::MAX)
                });
            // A perturbed clock's skew varies over the run; charge its extremes.
            let (skew_lo, skew_hi) = s.skew_ps;
            earliest = earliest.min(skew_lo);
            lookahead_ps = lookahead_ps.max(skew_hi.saturating_add(lead.as_ps().max(noise_ps)));
            owners.push(rendered(s).then(|| Owner {
                chain,
                summaries: vec![PathFitSummary::default(); s.scene.emitters.len()],
            }));
        }
        let overflow = || behavior("pipeline latency overflows truth time".into());
        let lookahead_ps = lookahead_ps.checked_sub(earliest).ok_or_else(overflow)?;
        let lookahead_ps = if r.propagation.is_some() {
            lookahead_ps
                .checked_add(crate::geometry::TERRAIN_UPDATE_PS + LISTENER_STEP_PS)
                .ok_or_else(overflow)?
        } else {
            lookahead_ps
        };
        // Stage 1 reads ahead by phi plus the target lead already in the
        // horizon. Allow four forward Farrow cells, one margin, two kernel
        // index roundings and the exclusive upper bound at native rate.
        let mut source_lead_ps = 0;
        for (e, &(index, _)) in plan.emitters.iter().zip(&plan.channels) {
            if r.emitters[index]
                .source
                .as_ref()
                .is_some_and(|s| s.rx.is_some() || s.generator.is_some())
                && let crate::scene::StaticWaveform::Continuous(c) = &e.waveform
            {
                let phi =
                    iqsim_waveform::continuous::source_response(c.response_rate(), c.response)
                        .map_err(|e| behavior(e.to_string()))?;
                source_lead_ps = source_lead_ps.max(
                    ceil_ps(phi.half_width_s() + 8.0 * c.rate.den() as f64 / c.rate.num() as f64)
                        .as_ps(),
                );
            }
        }
        source_lead_ps = source_lead_ps
            .checked_add(r.relay_lead_ps)
            .ok_or_else(overflow)?;
        let lookahead_ps = lookahead_ps
            .checked_add(source_lead_ps)
            .ok_or_else(overflow)?;
        let minimum = r.block_ps.checked_add(lookahead_ps).ok_or_else(overflow)?;
        if crate::rx::config(r).is_some_and(|c| c.latency_ps < minimum) {
            return Err(behavior(format!(
                "sdr_rx latency must cover a block and lookahead ({minimum} ps)"
            )));
        }
        let budget_ps = match r.latency_budget_ps {
            Some(ps) => ps,
            None => minimum
                .checked_add(PIPELINE_DEPTH_PS)
                .ok_or_else(overflow)?,
        };
        if budget_ps < minimum {
            return Err(behavior(format!(
                "latency budget {budget_ps} ps cannot fit one block and lookahead ({minimum} ps)"
            )));
        }
        let mut config = EngineConfig::new(r.seed);
        config.state_interval = Some(TruthDuration::from_ps(r.truth_state_interval_ps));
        config.latency_budget = TruthDuration::from_ps(budget_ps);
        let mut engine = Engine::new(config);
        let mut links = LinkModel::new();
        let id_of = |name: &str| {
            r.emitters
                .iter()
                .find(|e| e.name == name)
                .map(|e| EntityId(e.entity_id))
        };
        links.set_altitude(r.altitude.clone());
        if let Some(a) = &r.atmosphere {
            links.set_atmosphere(Arc::clone(&a.model));
        }
        if let Some(p) = &r.propagation {
            links
                .set_propagation(
                    p,
                    r.ground.terrain().cloned(),
                    crate::geometry::TERRAIN_UPDATE_PS,
                )
                .map_err(behavior)?;
        }
        // Each scheduled emitter's channels, as link-model antennas (channel order).
        let mut antennas: BTreeMap<usize, Vec<iqsim_behavior::AntennaId>> = BTreeMap::new();
        for (i, se) in plan.emitters.iter().enumerate() {
            let (index, _) = plan.channels[i];
            if !r.emitters[index].is_scheduled() {
                continue;
            }
            let antenna = links
                .add(
                    plan.channel_name(i),
                    Arc::clone(&se.trajectory),
                    se.mount.clone(),
                )
                .map_err(SceneError::Geo)?;
            antennas.entry(index).or_default().push(antenna);
        }
        for (index, e) in r.emitters.iter().enumerate() {
            let Some(mut ids) = antennas.remove(&index) else {
                continue;
            };
            let owner = format!("emitter \"{}\"", e.name);
            let primary = ids.remove(0);
            let (b, start, listens_to): (Box<dyn iqsim_behavior::Behavior>, _, _) =
                if let Some(spec) = emission_spec(e) {
                    match (&e.periodic, &e.responder) {
                        (Some(p), None) => (
                            {
                                let timer =
                                    Periodic::new(TruthDuration::from_ps(p.interval_ps), spec)
                                        .map_err(|m| behavior(format!("{owner}: {m}")))?;
                                if let Some(a) = e.mode_s_address {
                                    Box::new(iqsim_behavior::mode_s::ModeS::Broadcast(timer, a))
                                } else if let Some(r) = &e.radar {
                                    Box::new(
                                        iqsim_behavior::library::Staggered::new(
                                            timer,
                                            r.intervals_ps.clone(),
                                        )
                                        .map_err(behavior)?,
                                    )
                                } else {
                                    Box::new(timer)
                                }
                            },
                            Some(TruthTime::from_ps(p.start_ps)),
                            Vec::new(),
                        ),
                        (None, Some(q)) => {
                            let source = id_of(&q.source).ok_or_else(|| {
                                behavior(format!("{owner}: unknown source \"{}\"", q.source))
                            })?;
                            (
                                {
                                    let trigger = Responder::new(
                                        source,
                                        TruthDuration::from_ps(q.delay_ps),
                                        q.sensitivity_w,
                                        spec,
                                    )
                                    .map_err(|m| behavior(format!("{owner}: {m}")))?;
                                    if let Some(a) = e.mode_s_address {
                                        Box::new(iqsim_behavior::mode_s::ModeS::Reply(trigger, a))
                                    } else {
                                        Box::new(trigger)
                                    }
                                },
                                None,
                                vec![source],
                            )
                        }
                        _ => return Err(behavior(format!("{owner}: no pulsed behavior"))),
                    }
                } else if let Some(i) = &e.ssr_interrogator {
                    (
                        Box::new(
                            SsrInterrogator::new(i.config(e.carrier_uhz, e.power_w))
                                .map_err(|m| behavior(format!("{owner}: {m}")))?,
                        ),
                        Some(TruthTime::from_ps(i.start_ps)),
                        Vec::new(),
                    )
                } else if let Some(x) = &e.mode_ac_transponder {
                    let sources = x
                        .interrogators
                        .iter()
                        .map(|n| {
                            id_of(n).ok_or_else(|| {
                                behavior(format!("{owner}: unknown interrogator \"{n}\""))
                            })
                        })
                        .collect::<Result<Vec<_>, _>>()?;
                    (
                        Box::new(
                            ModeAcTransponder::new(x.config(
                                e.carrier_uhz,
                                e.power_w,
                                sources.clone(),
                            )?)
                            .map_err(|m| behavior(format!("{owner}: {m}")))?,
                        ),
                        None,
                        sources,
                    )
                } else {
                    return Err(behavior(format!("{owner}: no scheduled behavior")));
                };
            engine
                .add_entity(EntitySpec {
                    id: EntityId(e.entity_id),
                    name: e.name.clone(),
                    antenna: Some(primary),
                    aux_antennas: ids,
                    listens_to,
                    start,
                    behavior: b,
                })
                .map_err(RunError::Behavior)?;
        }
        let mut streams = Vec::with_capacity(plan.streams.len());
        let mut nblocks = 0;
        let cache = Arc::default();
        let mut renderers = Vec::new();
        for ((s, &(lead, lag)), owner) in plan.streams.iter().zip(&supports).zip(&owners) {
            let res = &s.resolved;
            let antenna = links
                .add(
                    res.id.clone(),
                    Arc::clone(&s.scene.receiver),
                    s.scene.receiver_mount.clone(),
                )
                .map_err(SceneError::Geo)?;
            let rx = engine
                .add_receiver(RenderReceiver { antenna, lead, lag })
                .map_err(RunError::Behavior)?;
            let render = if let Some(owner) = owner {
                let blocks = BlockSpec::new(res.block_len).map_err(SceneError::Time)?;
                let mut builder = SceneBuilder::cached(
                    s.scene.clone(),
                    &s.target,
                    &s.clock,
                    blocks,
                    Arc::clone(&cache),
                )?
                .with_sample_limit(res.sample_count);
                if let Some(p) = &r.propagation {
                    builder = builder.with_propagation(p.clone(), r.ground.terrain().cloned())?;
                }
                if let Some(a) = &r.atmosphere {
                    builder = builder.with_atmosphere(Arc::clone(&a.model));
                }
                Some(Render {
                    builder,
                    front: owner.chain.as_ref().map(ReceiverChannelState::front),
                    port: PortConverter::new(s.format),
                })
            } else {
                None
            };
            renderers.push(render);
            nblocks = nblocks.max(res.sample_count.div_ceil(res.block_len));
            streams.push(StreamRun {
                plan: s,
                rx,
                block_len: res.block_len,
                active: owner.is_some(),
            });
        }
        if streams.is_empty() {
            // Review fix: with no stream at all, behavior still runs over the render
            // duration, one block at a time, so truth is never empty by accident.
            nblocks = u64::try_from(r.duration_ps.div_euclid(r.block_ps))
                .ok()
                .and_then(|n| n.checked_add(u64::from(r.duration_ps % r.block_ps != 0)))
                .ok_or_else(|| behavior("the render duration must be positive".into()))?;
        }
        Ok(Self {
            plan,
            session: None,
            changes: None,
            cache,
            engine,
            boundary: CommitBoundary::new(),
            links,
            streams,
            progress: Arc::default(),
            renderers,
            owners,
            budget_ps,
            lookahead_ps,
            source_lead_ps,
            next_block: 0,
            nblocks,
        })
    }

    /// Admits an operator command atomically at `max(requested, C)` (contracts §4).
    pub fn admit(&mut self, requested: TruthTime, command: Command) -> Result<Admission, RunError> {
        self.engine
            .admit(&self.boundary, requested, command)
            .map_err(RunError::Behavior)
    }

    /// Re-inserts a logged admission unchanged (replay).
    pub fn insert_logged(&mut self, admission: &Admission) -> Result<(), RunError> {
        self.engine
            .insert_logged(&self.boundary, admission)
            .map_err(RunError::Behavior)
    }

    /// Horizons and progress.
    pub fn status(&self) -> PipelineStatus {
        self.status_at(self.progress.lock().unwrap().rendered)
    }

    fn status_at(&self, rendered: u64) -> PipelineStatus {
        PipelineStatus {
            commit_boundary: self.boundary.c(),
            behavior_processed: self.engine.processed(),
            render_progress: self
                .streams
                .iter()
                .map(|s| {
                    let samples = if s.active {
                        rendered
                            .saturating_mul(s.block_len)
                            .min(s.plan.resolved.sample_count)
                    } else {
                        0
                    };
                    (s.plan.resolved.id.clone(), samples)
                })
                .collect(),
            next_block: self.next_block,
        }
    }

    /// The behavior engine (read-only).
    pub fn engine(&self) -> &Engine {
        &self.engine
    }

    /// The link model.
    pub fn links(&self) -> &LinkModel {
        &self.links
    }

    /// The block interval `[from, to)` of stream `s` in block `b` (`None` past its
    /// end).
    fn span(s: &StreamRun<'_>, b: u64) -> Result<Option<(TruthTime, TruthTime)>, RunError> {
        let n0 = b
            .checked_mul(s.block_len)
            .ok_or(SceneError::Time(iqsim_core::TimeError::IndexOverflow))?;
        if n0 >= s.plan.resolved.sample_count {
            return Ok(None);
        }
        let clock = &s.plan.clock;
        let first = clock
            .instant(SampleIndex::new(n0))
            .map_err(SceneError::Time)?;
        let last = clock
            .instant(SampleIndex::new(n0 + s.block_len - 1))
            .map_err(SceneError::Time)?;
        // Exclusive end: past the last instant's fractional picosecond.
        let to = TruthTime::from_ps(last.ps().as_ps().saturating_add(1));
        Ok(Some((first.ps(), to)))
    }

    /// Renders the next block of every rendered stream, or `None` when the run is
    /// complete. Returns (stream index in the plan, output samples).
    pub fn step(
        &mut self,
        backend: &CpuBackend,
    ) -> Result<Option<Vec<(usize, Samples)>>, RunError> {
        let b = self.next_block;
        if b >= self.nblocks {
            return Ok(None);
        }
        let job = self.reserve_block()?;
        let job = build(&self.renderers, b, job)?;
        let trace = Mutex::new(Trace::new(None));
        let renderer = Renderer::Backend(backend);
        let reduced = job
            .into_iter()
            .map(|work| compute_stream(self.plan, &self.renderers, renderer, b, work, &trace))
            .collect::<Result<_, _>>()?;
        let output = finalize(&mut self.owners, b, reduced, None)?;
        self.progress.lock().unwrap().rendered = b + 1;
        Ok(Some(output))
    }

    /// Runs behavior and builds the next block's work lists for every rendered stream, in
    /// the form for a GPU, without rendering them (`sim dry-run`), or `None` when the run
    /// is complete.
    pub(crate) fn survey_step(&mut self) -> Result<Option<Vec<Surveyed>>, RunError> {
        let b = self.next_block;
        if b >= self.nblocks {
            return Ok(None);
        }
        let job = self.reserve_block()?;
        let mut out = Vec::with_capacity(job.len());
        for (i, emissions, builder) in job {
            let render = self.renderers[i].as_ref().expect("active stream");
            let builder = builder.as_deref().unwrap_or(&render.builder);
            let (list, log, work) = builder.survey_block(b, &emissions)?;
            out.push(Surveyed {
                stream: i,
                list,
                log,
                work,
            });
        }
        Ok(Some(out))
    }

    /// What the estimate needs to know about the rendered streams (contracts §34).
    pub(crate) fn stream_facts(&self) -> Vec<Option<crate::estimate::StreamFacts>> {
        let facts = |(s, owner): (&StreamRun<'_>, &Option<Owner>)| {
            let owner = owner
                .as_ref()
                .filter(|_| !s.plan.resolved.sinks.is_empty())?;
            Some(crate::estimate::StreamFacts::new(
                s.plan,
                owner.chain.as_ref(),
            ))
        };
        self.streams.iter().zip(&self.owners).map(facts).collect()
    }

    /// How long a block may wait before its release: the latency budget less the lookahead.
    pub(crate) fn buffer_ps(&self) -> i64 {
        self.budget_ps - self.lookahead_ps
    }

    /// The number of blocks of the run.
    pub(crate) fn block_count(&self) -> u64 {
        self.nblocks
    }

    // Geometry interpolates through the right survey endpoint. A later maneuver
    // must leave that endpoint immutable, even for a block between survey ticks.
    fn dependency_end(&self, until: TruthTime) -> Result<TruthTime, RunError> {
        let until = TruthTime::from_ps(
            until
                .as_ps()
                .checked_add(self.source_lead_ps)
                .ok_or(SceneError::Time(iqsim_core::TimeError::TimeOverflow))?,
        );
        if self.plan.resolved.propagation.is_none() {
            return Ok(until);
        }
        let step = crate::geometry::TERRAIN_UPDATE_PS;
        let end = until
            .as_ps()
            .checked_add(LISTENER_STEP_PS - 1)
            .map(|t| t.div_euclid(step))
            .and_then(|k| (k + 1).checked_mul(step))
            .and_then(|t| t.checked_add(1))
            .ok_or(SceneError::Time(iqsim_core::TimeError::TimeOverflow))?;
        Ok(TruthTime::from_ps(end))
    }

    // One atomic reservation for the union of dependencies. Only immutable
    // inputs and the reserved emission snapshots leave the commit actor.
    fn reserve_block(&mut self) -> Result<Job<'p>, RunError> {
        self.replay_pending()?;
        let b = self.next_block;
        let mut spans = Vec::with_capacity(self.streams.len());
        let (mut render_at, mut until) = if self.streams.is_empty() {
            // No stream: the block's nominal interval of the render duration.
            let r = &self.plan.resolved;
            let from = i64::try_from(b)
                .ok()
                .and_then(|b| b.checked_mul(r.block_ps))
                .ok_or(SceneError::Time(iqsim_core::TimeError::IndexOverflow))?;
            let to = from.saturating_add(r.block_ps).min(r.duration_ps);
            (TruthTime::from_ps(from), TruthTime::from_ps(to))
        } else {
            (TruthTime::MAX, TruthTime::MIN)
        };
        for s in &self.streams {
            let span = Self::span(s, b)?;
            if let Some((from, to)) = span {
                render_at = render_at.min(from);
                until = until.max(self.engine.horizon(s.rx, to).map_err(RunError::Behavior)?);
            }
            spans.push(span);
        }
        self.boundary.reserve(self.dependency_end(until)?);
        self.engine
            .advance(&mut self.boundary, render_at, until, &self.links)
            .map_err(RunError::Behavior)?;
        let mut job = Vec::new();
        for (i, (s, span)) in self.streams.iter().zip(spans).enumerate() {
            if let Some((from, to)) = span
                && s.active
            {
                // Geometry, work lists and the causal receiver own this interval.
                // H_rx / B_out lookahead was already reserved by advance above.
                self.boundary.reserve(to);
                let emissions = self
                    .engine
                    .emissions_for(s.rx, from, to)
                    .map_err(RunError::Behavior)?;
                let builder = self.changes.as_ref().and_then(|c| c.builders[i].clone());
                job.push((i, emissions, builder));
            }
        }
        self.engine.retire(render_at);
        self.next_block += 1;
        self.replay_pending()?;
        Ok(job)
    }

    /// Finishes the run (every block must have been stepped).
    pub fn finish(self) -> PipelineResult {
        let mut clipped = BTreeMap::new();
        let mut geometry = GeometryLog::new();
        let receivers = self
            .streams
            .iter()
            .map(|s| s.plan.resolved.id.clone())
            .collect();
        for (s, owner) in self.streams.into_iter().zip(self.owners) {
            if let Some(r) = owner {
                let id = s.plan.resolved.id.clone();
                clipped.insert(id.clone(), r.chain.map_or(0, |c| c.clipped_total()));
                geometry.insert(id, r.summaries);
            }
        }
        let entities = self
            .plan
            .resolved
            .emitters
            .iter()
            .filter(|e| e.is_scheduled())
            .map(|e| (e.entity_id, e.name.clone()))
            .collect();
        PipelineResult {
            blocks: self.next_block,
            commands: self
                .session
                .as_ref()
                .map_or_else(Vec::new, control::Session::truth),
            retunes: self
                .session
                .as_ref()
                .map_or_else(BTreeMap::new, control::Session::retunes),
            event_log: self.session.and_then(|s| s.identity),
            trajectories: self.changes.map(|c| c.trajectories),
            clipped,
            geometry,
            truth: self.engine.truth().clone(),
            receivers,
            entities,
            commit_boundary: self.boundary.c(),
            behavior_processed: self.engine.processed(),
        }
    }
}

type Job<'p> = Vec<(usize, Vec<Arc<Emission>>, Option<Arc<SceneBuilder<'p>>>)>;
/// One stream's block of a survey.
pub(crate) struct Surveyed {
    /// The stream's index.
    pub(crate) stream: usize,
    pub(crate) list: iqsim_worklist::BlockWorkList,
    pub(crate) log: BlockLog,
    pub(crate) work: crate::estimate::BlockWork,
}

type StreamWork = (usize, iqsim_worklist::BlockWorkList, BlockLog);
type Work = Vec<StreamWork>;

// Prepare scheduled edge tables known at resolution, before pacing starts and
// before any operator admission can need them under the commit lock. Repeating
// it is cheap: the tables live in the run's shared response cache.
fn prepare_tables(plan: &RunPlan, renderers: &[Option<Render<'_>>]) -> Result<(), RunError> {
    for render in renderers.iter().flatten() {
        for (i, &(index, _)) in plan.channels.iter().enumerate() {
            if let Some(edges) = edge_shapes(&plan.resolved.emitters[index]) {
                render.builder.prepare_edges(i, edges)?;
            }
        }
    }
    Ok(())
}

/// Fills the links' caches for the first block on `threads` threads. Building the resampling
/// kernels of a constellation takes longer than a block may wait once pacing has started.
fn warm(renderers: &[Option<Render<'_>>], job: &Job<'_>, threads: usize) {
    let links: Vec<_> = job
        .iter()
        .filter_map(|(i, emissions, builder)| {
            let own = &renderers[*i].as_ref()?.builder;
            Some((builder.as_deref().unwrap_or(own), emissions))
        })
        .flat_map(|(builder, e)| (0..builder.link_count()).map(move |l| (builder, e, l)))
        .collect();
    in_parallel(threads, &links, |&(builder, emissions, link)| {
        builder.warm_link(0, emissions, link);
    });
}

/// Calls `f` for every item, on up to `threads` threads.
fn in_parallel<T: Sync>(threads: usize, items: &[T], f: impl Fn(&T) + Sync) {
    let next = std::sync::atomic::AtomicUsize::new(0);
    std::thread::scope(|scope| {
        for _ in 0..threads.min(items.len()) {
            scope.spawn(|| {
                while let Some(item) =
                    items.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed))
                {
                    f(item);
                }
            });
        }
    });
}

/// Builds a block's work lists on this thread.
fn build(renderers: &[Option<Render<'_>>], b: u64, job: Job<'_>) -> Result<Work, RunError> {
    job.into_iter()
        .map(|(i, emissions, builder)| {
            let render = renderers[i].as_ref().expect("active stream");
            let (work, log) = builder
                .as_deref()
                .unwrap_or(&render.builder)
                .build_block_with(b, &emissions)?;
            Ok((i, work, log))
        })
        .collect()
}

enum TapInput {
    Receiver(ReceiverInput),
    Port(Samples),
    /// A complete sum, through the receiver stages without state, on the device that
    /// finalizes it in the ordered stage with the channel's state (contracts §24).
    Device {
        device: usize,
        sums: Box<dyn iqsim_render::device::ResidentSums>,
        take: usize,
        first: u64,
    },
}
type ComputedStream = (usize, BlockLog, TapInput);
type Computed = Vec<ComputedStream>;

/// The devices a run renders on and each stream's assignment (contracts §24).
pub struct DeviceSet {
    /// The devices, in the run's order.
    pub devices: Vec<Arc<dyn RenderDevice>>,
    /// Per stream (plan order), its assignment; `None` for a stream that is not
    /// rendered.
    pub assignments: Vec<Option<Assignment>>,
    /// The in-flight window every device's memory allows.
    pub max_inflight: usize,
    /// Maximum render allocation per part, by stream (unlimited for CPU-only work).
    pub render_limits: Vec<u64>,
}

impl std::fmt::Debug for DeviceSet {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("DeviceSet")
            .field(
                "devices",
                &self
                    .devices
                    .iter()
                    .map(|d| d.desc().id.clone())
                    .collect::<Vec<_>>(),
            )
            .field("assignments", &self.assignments)
            .field("max_inflight", &self.max_inflight)
            .finish()
    }
}

/// What renders the run's work lists.
#[derive(Clone, Copy)]
pub(crate) enum Renderer<'a> {
    /// One synchronous backend, called by every worker; finalization on the host.
    Backend(&'a (dyn Backend + Sync)),
    /// Several devices with per-stream assignments.
    Devices(&'a DeviceSet),
}

impl Renderer<'_> {
    /// Who filters the chip sources of stream `i`: its device when GPUs alone render it. A
    /// part on the CPU would filter one window for each of its samples' reads, so the
    /// workers do it once for every part.
    fn chip_filter(&self, i: usize) -> ChipFilter {
        let gpus = |set: &DeviceSet| {
            set.assignments[i].as_ref().is_some_and(|a| {
                a.parts
                    .iter()
                    .all(|p| set.devices[p.device].desc().kind == DeviceKind::Gpu)
            })
        };
        match self {
            Self::Devices(set) if gpus(set) => ChipFilter::Device,
            _ => ChipFilter::Host,
        }
    }
}

fn finalize_err(e: FinalizeError) -> RunError {
    match e {
        FinalizeError::Render(e) => RunError::Render(e),
        FinalizeError::Chain(e) => RunError::Chain(e),
        FinalizeError::Port(e) => RunError::Port(e),
    }
}

/// Renders one stream's work list and runs its stateless receiver stages or port
/// conversion.
fn compute_stream(
    plan: &RunPlan,
    renderers: &[Option<Render<'_>>],
    renderer: Renderer<'_>,
    b: u64,
    (i, work, log): StreamWork,
    trace: &Mutex<Trace>,
) -> Result<ComputedStream, RunError> {
    let start = Instant::now();
    let render = renderers[i].as_ref().expect("active stream");
    let s = &plan.streams[i];
    let first = b * s.resolved.block_len;
    let take = (s.resolved.sample_count - first).min(s.resolved.block_len);
    let sums = match renderer {
        Renderer::Backend(backend) => {
            // One CPU partition covers all paths. Backend::render checks every
            // i64 add directly into the global sum. No per-partition conversion.
            let mut acc = vec![0_i64; 2 * work.len as usize];
            backend.render(&work, &mut acc)?;
            BlockSums::Host(acc)
        }
        Renderer::Devices(set) => {
            let a = set.assignments[i]
                .as_ref()
                .ok_or_else(|| RunError::Io(format!("stream {i} has no device assignment")))?;
            // Partitions return raw sums; the exact reduction precedes the one
            // finalization below (contracts §24).
            let limit = set.render_limits[i];
            let bytes = crate::partition::render_bytes(&work);
            if bytes > limit {
                return Err(RunError::Budget(format!(
                    "stream {} block {b} needs {bytes} GPU bytes per part, above the {limit} planned. Shorten render.block or reduce the source count",
                    s.resolved.id
                )));
            }
            render_assigned(&set.devices, a, &work)?
        }
    };
    trace.lock().unwrap().rendered(start.elapsed());
    let start = Instant::now();
    let input = match (sums, &render.front) {
        (BlockSums::Host(mut acc), Some(front)) => {
            acc.truncate(2 * take as usize);
            TapInput::Receiver(front.prepare(b, SampleIndex::new(first), &acc, &s.clock)?)
        }
        (BlockSums::Host(mut acc), None) => {
            acc.truncate(2 * take as usize);
            TapInput::Port(render.port.convert(&acc)?)
        }
        (BlockSums::Resident { device, sums }, None) => {
            let Renderer::Devices(set) = renderer else {
                unreachable!("a backend returns host sums")
            };
            TapInput::Port(
                set.devices[device]
                    .finalize_port(&*sums, take as usize, s.format)
                    .map_err(finalize_err)?,
            )
        }
        (BlockSums::Resident { device, sums }, Some(front)) => {
            let Renderer::Devices(set) = renderer else {
                unreachable!("a backend returns host sums")
            };
            // The stages without state run here, as on the host: only the rest waits for
            // the blocks before it.
            let at = SampleIndex::new(first);
            TapInput::Device {
                device,
                sums: set.devices[device]
                    .prepare_receiver(sums, take as usize, front, at, &s.clock)
                    .map_err(finalize_err)?,
                take: take as usize,
                first,
            }
        }
    };
    trace.lock().unwrap().received(start.elapsed());
    Ok((i, log, input))
}

fn finalize(
    owners: &mut [Option<Owner>],
    b: u64,
    computed: Computed,
    devices: Option<(&DeviceSet, &RunPlan)>,
) -> Result<Vec<(usize, Samples)>, RunError> {
    let mut out = Vec::with_capacity(computed.len());
    for (i, log, input) in computed {
        let owner = owners[i].as_mut().expect("active stream");
        let mut by_link: BTreeMap<usize, Vec<&crate::scene::PathLog>> = BTreeMap::new();
        for p in &log.paths {
            if p.fit.segments.is_empty()
                && p.reflected.as_ref().is_none_or(|r| r.segments.is_empty())
            {
                continue;
            }
            by_link.entry(p.link).or_default().push(p);
        }
        for (link, logs) in by_link {
            if link >= owner.summaries.len() {
                owner.summaries.resize(link + 1, PathFitSummary::default());
            }
            owner.summaries[link].record_block(b, &logs);
        }
        let samples = match input {
            TapInput::Receiver(x) => {
                owner
                    .chain
                    .as_mut()
                    .expect("receiver owner")
                    .process_prepared(x)?
                    .samples
            }
            TapInput::Port(samples) => samples,
            TapInput::Device {
                device,
                sums,
                take,
                first,
            } => {
                let (set, plan) = devices.ok_or_else(|| {
                    RunError::Io("device sums reached a finalizer without devices".into())
                })?;
                let chain = owner.chain.as_mut().expect("receiver owner");
                set.devices[device]
                    .finalize_receiver(
                        &*sums,
                        take,
                        chain,
                        b,
                        SampleIndex::new(first),
                        &plan.streams[i].clock,
                    )
                    .map_err(finalize_err)?
                    .samples
            }
        };
        out.push((i, samples));
    }
    Ok(out)
}
