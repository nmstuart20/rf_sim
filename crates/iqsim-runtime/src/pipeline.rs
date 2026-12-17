//! The block pipeline: behavior, the shared commit boundary and every stream's render,
//! block by block (contracts §4, §16).
//!
//! One [`Pipeline`] is the v1 commit actor. It owns the [`CommitBoundary`], the
//! behavior [`Engine`] and the [`LinkModel`], so command admission and stage
//! advancement are serialized by `&mut self`. Per block b:
//!
//! 1. For every stream, the block's receive interval `[first acquisition, last
//!    acquisition]` from its ClockMap (the whole block, also when the last one is
//!    truncated).
//! 2. Behavior advances to the largest horizon (interval end plus the stream's filter
//!    lead), reserving `[C, horizon)` first, at most one block plus the largest
//!    filter lead plus [`PIPELINE_DEPTH_PS`] past the earliest interval start (the
//!    render progress). With no stream at all, behavior advances over the render
//!    duration one nominal block at a time.
//! 3. Each rendered stream gets the emissions that can reach it in its interval, builds
//!    and renders its work list, and runs its receiver chain or port conversion.
//! 4. Emissions that can no longer reach any stream are retired from the store.
//!
//! Render progress (per stream, the next sample index) and C are distinct and both
//! reported by [`Pipeline::status`]. Streams without sinks are not rendered, but they
//! still take part in the horizons, so the behavior truth does not depend on which
//! streams have sinks.

use std::collections::BTreeMap;
use std::sync::Arc;

use iqsim_behavior::{
    Admission, Command, EmissionSpec, Engine, EngineConfig, EntityId, EntitySpec,
    ModeAcTransponder, Periodic, RenderReceiver, Responder, RxId, SsrInterrogator, TruthLog,
    single_pulse,
};
use iqsim_core::{
    BlockSpec, ClockMap, CommitBoundary, SampleIndex, TapResponse, TruthDuration, TruthTime,
};
use iqsim_receiver::{PortConverter, ReceiverChannelState, Samples};
use iqsim_render::{Backend, CpuBackend};

use crate::link::LinkModel;
use crate::offline::{GeometryLog, PathFitSummary, RunError};
use crate::plan::{ResolvedEmitter, RunPlan, StreamPlan};
use crate::scene::{SceneBuilder, SceneError};

/// Extra filter support beyond the response's own, in target samples, on each side
/// of an arrival (the fitted delay may differ from the link query's by a fraction of
/// a sample; the engine adds its own 1 µs margin as well).
const SUPPORT_MARGIN_SAMPLES: f64 = 2.0;

/// Pipeline depth: how far behavior may look ahead past the block being rendered
/// (contracts §4, proposed default 100 ms).
pub const PIPELINE_DEPTH_PS: i64 = 100_000_000_000;

struct Render<'p> {
    builder: SceneBuilder<'p>,
    chain: Option<ReceiverChannelState>,
    port: PortConverter,
    summaries: Vec<PathFitSummary>,
}

struct StreamRun<'p> {
    plan: &'p StreamPlan,
    rx: RxId,
    block_len: u64,
    render: Option<Render<'p>>,
    /// Render progress: the next sample index to render.
    progress: u64,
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
    /// The final commit boundary.
    pub commit_boundary: TruthTime,
    /// The final processed behavior horizon.
    pub behavior_processed: TruthTime,
}

/// The block pipeline of one run (module docs).
pub struct Pipeline<'p> {
    plan: &'p RunPlan,
    engine: Engine,
    boundary: CommitBoundary,
    links: LinkModel,
    streams: Vec<StreamRun<'p>>,
    next_block: u64,
    nblocks: u64,
}

/// `s` seconds as picoseconds, rounded up.
fn ceil_ps(s: f64) -> TruthDuration {
    TruthDuration::from_ps(libm::ceil(s * 1e12) as i64)
}

/// The emission every pulse of `e` repeats.
fn emission_spec(e: &ResolvedEmitter) -> Option<EmissionSpec> {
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

impl<'p> Pipeline<'p> {
    /// Builds the engine, the link model and every stream's state.
    pub fn new(plan: &'p RunPlan) -> Result<Self, RunError> {
        let r = &plan.resolved;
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
        let max_lead = supports
            .iter()
            .map(|(lead, _)| lead.as_ps())
            .max()
            .unwrap_or(0);
        let mut config = EngineConfig::new(r.seed);
        config.state_interval = Some(TruthDuration::from_ps(r.truth_state_interval_ps));
        // Lookahead is measured from the start of the block being rendered: one block,
        // the filter lead rendering itself needs, and the pipeline depth (contracts
        // §16.1). Review fix: without the lead a narrow filter (a 121 ms response at
        // 1 kS/s) exceeded the budget even with no scheduled emitter.
        config.latency_budget = TruthDuration::from_ps(
            PIPELINE_DEPTH_PS
                .checked_add(r.block_ps)
                .and_then(|t| t.checked_add(max_lead))
                .ok_or_else(|| behavior("the block length overflows the latency budget".into()))?,
        );
        let mut engine = Engine::new(config);
        let mut links = LinkModel::new();
        let id_of = |name: &str| {
            r.emitters
                .iter()
                .find(|e| e.name == name)
                .map(|e| EntityId(e.entity_id))
        };
        links.set_altitude(r.altitude.clone());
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
                            Box::new(
                                Periodic::new(TruthDuration::from_ps(p.interval_ps), spec)
                                    .map_err(|m| behavior(format!("{owner}: {m}")))?,
                            ),
                            Some(TruthTime::from_ps(p.start_ps)),
                            Vec::new(),
                        ),
                        (None, Some(q)) => {
                            let source = id_of(&q.source).ok_or_else(|| {
                                behavior(format!("{owner}: unknown source \"{}\"", q.source))
                            })?;
                            (
                                Box::new(
                                    Responder::new(
                                        source,
                                        TruthDuration::from_ps(q.delay_ps),
                                        q.sensitivity_w,
                                        spec,
                                    )
                                    .map_err(|m| behavior(format!("{owner}: {m}")))?,
                                ),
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
        for (s, &(lead, lag)) in plan.streams.iter().zip(&supports) {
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
            let render = if res.sinks.is_empty() {
                None
            } else {
                let blocks = BlockSpec::new(res.block_len).map_err(SceneError::Time)?;
                Some(Render {
                    builder: SceneBuilder::new(&s.scene, &s.target, &s.clock, blocks)?
                        .with_sample_limit(res.sample_count),
                    chain: match s.chain {
                        Some(c) => Some(ReceiverChannelState::new(c)?),
                        None => None,
                    },
                    port: PortConverter::new(s.format),
                    summaries: vec![PathFitSummary::default(); s.scene.emitters.len()],
                })
            };
            nblocks = nblocks.max(res.sample_count.div_ceil(res.block_len));
            streams.push(StreamRun {
                plan: s,
                rx,
                block_len: res.block_len,
                render,
                progress: 0,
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
            engine,
            boundary: CommitBoundary::new(),
            links,
            streams,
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
        PipelineStatus {
            commit_boundary: self.boundary.c(),
            behavior_processed: self.engine.processed(),
            render_progress: self
                .streams
                .iter()
                .map(|s| (s.plan.resolved.id.clone(), s.progress))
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
        self.engine
            .advance(&mut self.boundary, render_at, until, &self.links)
            .map_err(RunError::Behavior)?;
        let mut out = Vec::new();
        for (i, s) in self.streams.iter_mut().enumerate() {
            let (Some(render), Some((from, to))) = (&mut s.render, spans[i]) else {
                continue;
            };
            let emissions = self
                .engine
                .emissions_for(s.rx, from, to)
                .map_err(RunError::Behavior)?;
            let (work, log) = render.builder.build_block_with(b, &emissions)?;
            for p in &log.paths {
                if p.fit.segments.is_empty() {
                    continue;
                }
                let sum = &mut render.summaries[p.link];
                sum.blocks += 1;
                sum.segments += p.fit.segments.len() as u64;
                sum.residuals = sum.residuals.max(p.fit.residuals());
                let v = p.fit.v_ref;
                sum.v_ref_range = Some(match sum.v_ref_range {
                    None => (v, v),
                    Some((lo, hi)) => (lo.min(v), hi.max(v)),
                });
                sum.splits.extend(
                    p.fit
                        .splits
                        .iter()
                        .map(|x| (b, x.at, x.reason.name(), x.residuals)),
                );
            }
            let mut acc = vec![0_i64; 2 * work.len as usize];
            backend.render(&work, &mut acc)?;
            let total = s.plan.resolved.sample_count;
            let first = b * s.block_len;
            let take = (total - first).min(s.block_len);
            acc.truncate(2 * take as usize);
            let samples = match &mut render.chain {
                Some(state) => {
                    state
                        .process(b, SampleIndex::new(first), &acc, &s.plan.clock)?
                        .samples
                }
                None => render.port.convert(&acc)?,
            };
            s.progress = first + take;
            out.push((i, samples));
        }
        self.engine.retire(render_at);
        self.next_block += 1;
        Ok(Some(out))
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
        for s in self.streams {
            if let Some(r) = s.render {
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
