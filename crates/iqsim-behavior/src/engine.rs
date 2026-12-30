//! The discrete-event engine, its handler context, lookahead and admission
//! (contracts §4, §16).

use std::collections::BTreeMap;
use std::fmt;
use std::sync::Arc;

use iqsim_core::{
    CommitBoundary, PhiloxStream, Reservation, StreamId, StreamKind, TimeError, TruthDuration,
    TruthTime,
};

use crate::emission::{Cause, Emission, EmissionId, EmissionSpec};
use crate::event::{Command, EntityId, Event, EventKey, EventKind, IngressSeq, Lane, Reception};
use crate::link::{AntennaId, ArrivalSpan, LinkQuery, LinkReport, LinkRequest};
use crate::truth::{
    AppliedCommand, ArrivalRecord, ReceptionRecord, StateRecord, StateValue, TruthLog,
};

/// A behavior: when and whether an entity transmits.
///
/// `handle` must be a pure function of the behavior's own state, the event and what
/// the context offers (time, link queries, Philox streams). It must not read the wall
/// clock, global state or anything else that could differ between runs.
pub trait Behavior: Send + fmt::Debug {
    /// The behavior's library name (for truth records).
    fn kind(&self) -> &'static str;

    /// Handles one event: may schedule timers, emit and query links through `ctx`.
    /// An error stops the run.
    fn handle(&mut self, ctx: &mut Ctx<'_>, event: &EventKind) -> Result<(), String>;

    /// A snapshot of the behavior's state for the truth log, in a fixed field order.
    fn state(&self) -> Vec<(&'static str, StateValue)>;
}

/// What a handler may do while it handles one event.
pub struct Ctx<'a> {
    now: TruthTime,
    entity: EntityId,
    antennas: &'a [AntennaId],
    seed: u64,
    links: &'a dyn LinkQuery,
    timers: Vec<(TruthTime, u64)>,
    emissions: Vec<(u16, EmissionSpec)>,
}

impl fmt::Debug for Ctx<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Ctx")
            .field("now", &self.now)
            .field("entity", &self.entity)
            .finish_non_exhaustive()
    }
}

impl Ctx<'_> {
    /// The time of the event being handled.
    pub fn now(&self) -> TruthTime {
        self.now
    }

    /// The handling entity.
    pub fn entity(&self) -> EntityId {
        self.entity
    }

    /// The entity's antenna, if it has one.
    pub fn antenna(&self) -> Option<AntennaId> {
        self.antennas.first().copied()
    }

    /// The entity's antenna on `channel` (0 is the primary antenna).
    pub fn antenna_on(&self, channel: u16) -> Option<AntennaId> {
        self.antennas.get(usize::from(channel)).copied()
    }

    /// Schedules a timer for this entity at `at` (not before now).
    pub fn schedule(&mut self, at: TruthTime, tag: u64) -> Result<(), String> {
        if at < self.now {
            return Err(format!(
                "a timer at {} ps is before the current event at {} ps",
                at.as_ps(),
                self.now.as_ps()
            ));
        }
        self.timers.push((at, tag));
        Ok(())
    }

    /// Schedules a timer `after` from now.
    pub fn schedule_after(&mut self, after: TruthDuration, tag: u64) -> Result<(), String> {
        let at = self.now.checked_add(after).map_err(|e| e.to_string())?;
        self.schedule(at, tag)
    }

    /// Transmits `spec` now, from this entity's antenna.
    pub fn emit(&mut self, spec: EmissionSpec) {
        self.emissions.push((0, spec));
    }

    /// Transmits `spec` now, from the entity's antenna on `channel` (an unknown
    /// channel fails the emission, and the run).
    pub fn emit_on(&mut self, channel: u16, spec: EmissionSpec) {
        self.emissions.push((channel, spec));
    }

    /// The current state of the platform carrying the primary antenna.
    pub fn aircraft(&self) -> Result<iqsim_waveform::mode_s::Aircraft, String> {
        self.links
            .aircraft(self.antenna().ok_or("the entity has no antenna")?, self.now)
    }

    /// The ISA pressure altitude, ft, of this entity's platform now
    /// ([`LinkQuery::pressure_altitude_ft`] of its primary antenna).
    pub fn pressure_altitude_ft(&self) -> Result<f64, String> {
        let antenna = self
            .antenna()
            .ok_or_else(|| "the entity has no antenna".to_owned())?;
        self.links.pressure_altitude_ft(antenna, self.now)
    }

    /// Asks the link model what `request.rx` sees from an emission.
    pub fn link(&self, request: &LinkRequest) -> Result<LinkReport, String> {
        self.links.query(request)
    }

    /// The entity's Philox stream `instance` (keyed by scenario seed, entity id and
    /// [`StreamKind::Behavior`]); use a sample-like counter such as an emission count.
    pub fn philox(&self, instance: u16) -> PhiloxStream {
        PhiloxStream::new(
            self.seed,
            self.entity.0,
            StreamId::new(StreamKind::Behavior, instance),
        )
    }
}

/// An entity to add to the engine.
#[derive(Debug)]
pub struct EntitySpec {
    /// Its id (ordering among entities and Philox key).
    pub id: EntityId,
    /// Its name (for messages and truth).
    pub name: String,
    /// The antenna it radiates from and receives with (channel 0).
    pub antenna: Option<AntennaId>,
    /// Further antennas it may radiate from, as channels 1, 2, … (an SSR's control
    /// pattern). They need a primary antenna.
    pub aux_antennas: Vec<AntennaId>,
    /// Entities whose emissions it receives as [`EventKind::Reception`].
    pub listens_to: Vec<EntityId>,
    /// When its [`EventKind::Start`] event happens (`None`: it only reacts).
    pub start: Option<TruthTime>,
    /// Its behavior.
    pub behavior: Box<dyn Behavior>,
}

/// A render target's antenna and the filter support around an arrival, for lookahead.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RenderReceiver {
    /// The receiving antenna.
    pub antenna: AntennaId,
    /// How long before an arrival the target's output can respond (response support
    /// before the group delay; ≥ 0).
    pub lead: TruthDuration,
    /// How long after an arrival's end the output still responds (≥ 0).
    pub lag: TruthDuration,
}

/// A registered render receiver.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct RxId(pub usize);

/// Engine settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EngineConfig {
    /// Scenario seed (Philox key).
    pub seed: u64,
    /// Entity-state sampling interval for the truth log (`None`: no snapshots).
    pub state_interval: Option<TruthDuration>,
    /// How far behavior may run ahead of render progress.
    pub latency_budget: TruthDuration,
    /// Extra time on both sides of every arrival window, to cover the difference
    /// between the link query's light time and the fitted delay.
    pub window_margin: TruthDuration,
}

impl EngineConfig {
    /// Defaults: no snapshots, a 100 ms latency budget, a 1 µs window margin.
    pub fn new(seed: u64) -> Self {
        Self {
            seed,
            state_interval: None,
            latency_budget: TruthDuration::from_ps(100_000_000_000),
            window_margin: TruthDuration::from_ps(1_000_000),
        }
    }
}

/// The outcome of an admission.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Outcome {
    /// Inserted at its effective time.
    Accepted,
    /// Not inserted, with the reason.
    Rejected(String),
}

/// The record of one admitted (or rejected) command (contracts §4).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Admission {
    /// Ingress sequence.
    pub ingress: IngressSeq,
    /// Requested truth time.
    pub requested: TruthTime,
    /// Effective time `max(requested, C)` (for a rejection, what it would have been).
    pub effective: TruthTime,
    /// The command.
    pub command: Command,
    /// Accepted or rejected.
    pub outcome: Outcome,
}

/// An engine failure. Every one stops the run.
#[derive(Clone, Debug, PartialEq)]
pub enum EngineError {
    /// Two entities share an id.
    DuplicateEntity(EntityId),
    /// An entity listens to an entity that does not exist.
    UnknownSource {
        /// The listener.
        listener: EntityId,
        /// The missing source.
        source: EntityId,
    },
    /// Entities and receivers can only be added before the first advance.
    AlreadyStarted,
    /// The requested advance would run further ahead of rendering than the budget.
    LatencyBudget {
        /// Requested horizon.
        until: TruthTime,
        /// Render progress.
        render_at: TruthTime,
        /// The budget.
        budget: TruthDuration,
    },
    /// The boundary is behind what the engine processed: it was advanced with another
    /// boundary.
    BoundaryBehind {
        /// The boundary's C.
        c: TruthTime,
        /// The engine's processed horizon.
        processed: TruthTime,
    },
    /// A block asked for emissions the engine has not advanced far enough to know.
    NotAdvanced {
        /// The horizon the request needs.
        needed: TruthTime,
        /// The horizon processed so far.
        processed: TruthTime,
    },
    /// Unknown receiver id.
    UnknownReceiver(RxId),
    /// A behavior handler failed.
    Behavior {
        /// The entity.
        entity: EntityId,
        /// The event time.
        time: TruthTime,
        /// What failed.
        message: String,
    },
    /// An emission was invalid or its entity has no antenna.
    Emission {
        /// The entity.
        entity: EntityId,
        /// The emission time.
        time: TruthTime,
        /// What was wrong.
        message: String,
    },
    /// A link query failed.
    Link {
        /// The emitting entity.
        entity: EntityId,
        /// What failed.
        message: String,
    },
    /// A logged admission cannot be replayed (its effective time is before C, or its
    /// ingress sequence is out of order).
    Replay(String),
    /// Truth-time arithmetic overflowed.
    Time(TimeError),
}

impl fmt::Display for EngineError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::DuplicateEntity(e) => write!(f, "two behavior entities share id {}", e.0),
            Self::UnknownSource { listener, source } => write!(
                f,
                "entity {} listens to entity {}, which does not exist",
                listener.0, source.0
            ),
            Self::AlreadyStarted => {
                f.write_str("entities and receivers must be added before the engine advances")
            }
            Self::LatencyBudget {
                until,
                render_at,
                budget,
            } => write!(
                f,
                "behavior would run {} ps ahead of rendering (to {} ps from {} ps), beyond the \
                 {} ps latency budget",
                until.as_ps().saturating_sub(render_at.as_ps()),
                until.as_ps(),
                render_at.as_ps(),
                budget.as_ps()
            ),
            Self::BoundaryBehind { c, processed } => write!(
                f,
                "commit boundary {} ps is behind the processed horizon {} ps",
                c.as_ps(),
                processed.as_ps()
            ),
            Self::NotAdvanced { needed, processed } => write!(
                f,
                "a block needs behavior up to {} ps, but it has only advanced to {} ps",
                needed.as_ps(),
                processed.as_ps()
            ),
            Self::UnknownReceiver(r) => write!(f, "unknown render receiver {}", r.0),
            Self::Behavior {
                entity,
                time,
                message,
            } => write!(f, "entity {} at {} ps: {message}", entity.0, time.as_ps()),
            Self::Emission {
                entity,
                time,
                message,
            } => write!(
                f,
                "entity {} at {} ps: invalid emission: {message}",
                entity.0,
                time.as_ps()
            ),
            Self::Link { entity, message } => {
                write!(f, "entity {}: link query failed: {message}", entity.0)
            }
            Self::Replay(m) => write!(f, "cannot replay a logged command: {m}"),
            Self::Time(e) => e.fmt(f),
        }
    }
}

impl std::error::Error for EngineError {}

impl From<TimeError> for EngineError {
    fn from(e: TimeError) -> Self {
        Self::Time(e)
    }
}

struct Slot {
    retired: bool,
    name: String,
    /// The next per-entity event sequence.
    next_seq: u64,
    /// Channel 0 (the primary antenna) first, then the auxiliary antennas.
    antennas: Vec<AntennaId>,
    behavior: Box<dyn Behavior>,
}

struct Stored {
    emission: Arc<Emission>,
    /// Per receiver: the closed interval of receive truth time the emission can
    /// affect.
    windows: Vec<(TruthTime, TruthTime)>,
}

/// The discrete-event engine.
///
/// Events are processed in [`EventKey`] order: truth time, then commands before entity
/// events, then ingress sequence or entity id, then scheduling order. The engine never
/// processes an event at or after the commit boundary it was given: [`Self::advance`]
/// reserves `[C, until)` before it handles anything, so a command admitted afterwards
/// takes effect at or after `until` and cannot change processed state.
pub struct Engine {
    config: EngineConfig,
    entities: BTreeMap<EntityId, Slot>,
    /// Source → listeners, sorted.
    listeners: BTreeMap<EntityId, Vec<EntityId>>,
    queue: BTreeMap<EventKey, Event>,
    next_ingress: u64,
    next_emission: u64,
    /// Every event before this time has been processed.
    processed: TruthTime,
    started: bool,
    receivers: Vec<RenderReceiver>,
    store: Vec<Stored>,
    next_state: TruthTime,
    truth: TruthLog,
}

impl fmt::Debug for Engine {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Engine")
            .field("processed", &self.processed)
            .field("entities", &self.entities.len())
            .field("queued", &self.queue.len())
            .finish_non_exhaustive()
    }
}

/// `t + d`, saturating at the ends of truth time (windows only widen).
fn sat_add(t: TruthTime, d: TruthDuration) -> TruthTime {
    TruthTime::from_ps(t.as_ps().saturating_add(d.as_ps()))
}

fn sat_sub(t: TruthTime, d: TruthDuration) -> TruthTime {
    TruthTime::from_ps(t.as_ps().saturating_sub(d.as_ps()))
}

/// The receive window of an emission at one render receiver (contracts §16.2):
/// `[first − lead − margin − 1 ps, last + lag + margin]`. `first` is rounded up, so
/// one picosecond back covers the rounding.
fn window(
    span: ArrivalSpan,
    r: &RenderReceiver,
    margin: TruthDuration,
) -> Result<(TruthTime, TruthTime), TimeError> {
    let lo = sat_sub(
        sat_sub(sat_sub(span.first, span.early), r.lead),
        margin.checked_add(TruthDuration::from_ps(1))?,
    );
    let hi = sat_add(sat_add(span.last, r.lag), margin);
    Ok((lo, hi))
}

impl Engine {
    /// An empty engine.
    pub fn new(config: EngineConfig) -> Self {
        Self {
            config,
            entities: BTreeMap::new(),
            listeners: BTreeMap::new(),
            queue: BTreeMap::new(),
            next_ingress: 0,
            next_emission: 0,
            processed: TruthTime::MIN,
            started: false,
            receivers: Vec::new(),
            store: Vec::new(),
            next_state: TruthTime::EPOCH,
            truth: TruthLog::default(),
        }
    }

    /// The entity-lane key for an event at `time` for `entity` (the next number in its
    /// sequence).
    fn entity_key(&mut self, entity: EntityId, time: TruthTime) -> Option<EventKey> {
        let slot = self.entities.get_mut(&entity)?;
        let seq = slot.next_seq;
        slot.next_seq += 1;
        Some(EventKey {
            time,
            lane: Lane::Entity,
            id: u64::from(entity.0),
            seq,
        })
    }

    /// Adds an entity (before the first advance) and schedules its start event.
    pub fn add_entity(&mut self, spec: EntitySpec) -> Result<(), EngineError> {
        if self.started {
            return Err(EngineError::AlreadyStarted);
        }
        if self.entities.contains_key(&spec.id) {
            return Err(EngineError::DuplicateEntity(spec.id));
        }
        if spec.antenna.is_none() && !spec.aux_antennas.is_empty()
            || spec.aux_antennas.len() >= usize::from(u16::MAX)
        {
            return Err(EngineError::Emission {
                entity: spec.id,
                time: spec.start.unwrap_or(TruthTime::EPOCH),
                message: "auxiliary antennas need a primary antenna (and at most 65534)".to_owned(),
            });
        }
        for &source in &spec.listens_to {
            let l = self.listeners.entry(source).or_default();
            if let Err(at) = l.binary_search(&spec.id) {
                l.insert(at, spec.id);
            }
        }
        self.entities.insert(
            spec.id,
            Slot {
                retired: false,
                name: spec.name,
                next_seq: 0,
                antennas: spec.antenna.into_iter().chain(spec.aux_antennas).collect(),
                behavior: spec.behavior,
            },
        );
        if let Some(start) = spec.start
            && let Some(key) = self.entity_key(spec.id, start)
        {
            self.queue.insert(
                key,
                Event {
                    key,
                    target: spec.id,
                    kind: EventKind::Start,
                    parent: None,
                    trigger: None,
                },
            );
        }
        Ok(())
    }

    /// Registers a render target's antenna for lookahead (before the first advance).
    pub fn add_receiver(&mut self, receiver: RenderReceiver) -> Result<RxId, EngineError> {
        if self.started {
            return Err(EngineError::AlreadyStarted);
        }
        self.receivers.push(receiver);
        Ok(RxId(self.receivers.len() - 1))
    }

    fn check_sources(&self) -> Result<(), EngineError> {
        for (source, listeners) in &self.listeners {
            if !self.entities.contains_key(source) {
                return Err(EngineError::UnknownSource {
                    listener: listeners[0],
                    source: *source,
                });
            }
        }
        Ok(())
    }

    /// The name of entity `id`.
    pub fn entity_name(&self, id: EntityId) -> Option<&str> {
        self.entities.get(&id).map(|s| s.name.as_str())
    }

    /// Every event before this time has been processed.
    pub fn processed(&self) -> TruthTime {
        self.processed
    }

    /// Events still queued.
    pub fn queued(&self) -> usize {
        self.queue.len()
    }

    /// Accepted commands not yet processed (for the pending-at-stop record), in
    /// processing order.
    pub fn pending_commands(&self) -> Vec<IngressSeq> {
        self.queue
            .values()
            .filter_map(|e| match e.kind {
                EventKind::Command { ingress, .. } => Some(ingress),
                _ => None,
            })
            .collect()
    }

    /// The truth log so far.
    pub fn truth(&self) -> &TruthLog {
        &self.truth
    }

    /// The horizon behavior must reach before receiver `rx` can render up to `to`
    /// (exclusive): `to` plus the receiver's lead. An emission at time `t` arrives no
    /// earlier than `t` and the output responds at most `lead` before an arrival.
    pub fn horizon(&self, rx: RxId, to: TruthTime) -> Result<TruthTime, EngineError> {
        let r = self
            .receivers
            .get(rx.0)
            .ok_or(EngineError::UnknownReceiver(rx))?;
        Ok(to.checked_add(r.lead)?)
    }

    /// Admits `command` atomically: effective time `max(requested, C)`, the next
    /// ingress sequence, and insertion before anything can advance across the
    /// effective time. An unknown target is rejected (and still numbered).
    pub fn admit(
        &mut self,
        boundary: &CommitBoundary,
        requested: TruthTime,
        command: Command,
    ) -> Result<Admission, EngineError> {
        if boundary.c() < self.processed {
            return Err(EngineError::BoundaryBehind {
                c: boundary.c(),
                processed: self.processed,
            });
        }
        let effective = boundary.effective(requested);
        let ingress = IngressSeq(self.next_ingress);
        self.next_ingress = self
            .next_ingress
            .checked_add(1)
            .ok_or_else(|| EngineError::Replay("the ingress sequence overflows".into()))?;
        let outcome = if self.entities.contains_key(&command.target) {
            self.insert_command(effective, ingress, command);
            Outcome::Accepted
        } else {
            Outcome::Rejected(format!("unknown entity {}", command.target.0))
        };
        let a = Admission {
            ingress,
            requested,
            effective,
            command,
            outcome,
        };
        self.truth.admissions.push(a.clone());
        Ok(a)
    }

    /// Re-inserts a logged admission at its logged effective time and ingress
    /// sequence, without recomputing either (replay). It must still be in the future
    /// of C, and ingress sequences must increase. Rejected records are logged only.
    pub fn insert_logged(
        &mut self,
        boundary: &CommitBoundary,
        admission: &Admission,
    ) -> Result<(), EngineError> {
        if boundary.c() < self.processed {
            return Err(EngineError::BoundaryBehind {
                c: boundary.c(),
                processed: self.processed,
            });
        }
        if admission.ingress.0 < self.next_ingress {
            return Err(EngineError::Replay(format!(
                "ingress {} is not after {}",
                admission.ingress.0,
                self.next_ingress.saturating_sub(1)
            )));
        }
        if admission.effective < boundary.c() {
            return Err(EngineError::Replay(format!(
                "effective time {} ps is before the commit boundary {} ps",
                admission.effective.as_ps(),
                boundary.c().as_ps()
            )));
        }
        // Every check before any change (review fix: an invalid record used to consume
        // its ingress number).
        let next = admission
            .ingress
            .0
            .checked_add(1)
            .ok_or_else(|| EngineError::Replay("the ingress sequence overflows".into()))?;
        let accepted = admission.outcome == Outcome::Accepted;
        if accepted && !self.entities.contains_key(&admission.command.target) {
            return Err(EngineError::Replay(format!(
                "unknown entity {}",
                admission.command.target.0
            )));
        }
        self.next_ingress = next;
        if accepted {
            self.insert_command(admission.effective, admission.ingress, admission.command);
        }
        self.truth.admissions.push(admission.clone());
        Ok(())
    }

    fn insert_command(&mut self, at: TruthTime, ingress: IngressSeq, command: Command) {
        let key = EventKey {
            time: at,
            lane: Lane::Command,
            id: ingress.0,
            seq: 0,
        };
        self.queue.insert(
            key,
            Event {
                key,
                target: command.target,
                kind: EventKind::Command {
                    ingress,
                    action: command.action,
                },
                parent: None,
                trigger: None,
            },
        );
    }

    /// Reserves `[C, until)` at `boundary`, then processes every event before `until`.
    ///
    /// `render_at` is the render progress (the earliest truth time any target still has
    /// to render); `until` may be at most the latency budget ahead of it.
    pub fn advance(
        &mut self,
        boundary: &mut CommitBoundary,
        render_at: TruthTime,
        until: TruthTime,
        links: &dyn LinkQuery,
    ) -> Result<Reservation, EngineError> {
        if boundary.c() < self.processed {
            return Err(EngineError::BoundaryBehind {
                c: boundary.c(),
                processed: self.processed,
            });
        }
        let budget = self.config.latency_budget;
        if until > sat_add(render_at, budget) {
            return Err(EngineError::LatencyBudget {
                until,
                render_at,
                budget,
            });
        }
        if !self.started {
            self.check_sources()?;
            self.started = true;
        }
        // Reserve first: from here on an admission lands at or after `until`.
        let reservation = boundary.reserve(until);
        while let Some(entry) = self.queue.first_entry() {
            if entry.key().time >= until {
                break;
            }
            let event = entry.remove();
            self.record_states_through(event.key.time);
            self.process(event, links)?;
        }
        self.record_states_through(until);
        self.processed = self.processed.max(until);
        Ok(reservation)
    }

    /// Snapshots at every sampling instant `s ≤ t` not yet taken; a snapshot at `s`
    /// reflects every event before `s`.
    fn record_states_through(&mut self, t: TruthTime) {
        let Some(step) = self.config.state_interval else {
            return;
        };
        if step.as_ps() <= 0 {
            return;
        }
        while self.next_state <= t {
            let time = self.next_state;
            for (&entity, slot) in &self.entities {
                if slot.retired {
                    continue;
                }
                self.truth.states.push(StateRecord {
                    time,
                    entity,
                    kind: slot.behavior.kind(),
                    values: slot.behavior.state(),
                });
            }
            match self.next_state.checked_add(step) {
                Ok(n) => self.next_state = n,
                Err(_) => {
                    self.next_state = TruthTime::MAX;
                    break;
                }
            }
        }
    }

    fn process(&mut self, event: Event, links: &dyn LinkQuery) -> Result<(), EngineError> {
        let entity = event.target;
        let now = event.key.time;
        let Some(slot) = self.entities.get_mut(&entity) else {
            // Admission and scheduling only target existing entities.
            return Err(EngineError::Behavior {
                entity,
                time: now,
                message: "event for an unknown entity".to_owned(),
            });
        };
        if slot.retired {
            return Ok(());
        }
        if let EventKind::Command {
            action: crate::CommandAction::Retire,
            ingress,
        } = event.kind
        {
            slot.retired = true;
            // Keep identity for historical truth and retain other listeners'
            // in-flight receptions. No more events target the retired entity.
            self.queue.retain(|_, e| e.target != entity);
            for listeners in self.listeners.values_mut() {
                listeners.retain(|id| *id != entity);
            }
            self.truth.applied.push(AppliedCommand {
                ingress,
                time: now,
                target: entity,
            });
            return Ok(());
        }
        let antennas = slot.antennas.clone();
        let mut ctx = Ctx {
            now,
            entity,
            antennas: &antennas,
            seed: self.config.seed,
            links,
            timers: Vec::new(),
            emissions: Vec::new(),
        };
        slot.behavior
            .handle(&mut ctx, &event.kind)
            .map_err(|message| EngineError::Behavior {
                entity,
                time: now,
                message,
            })?;
        let Ctx {
            timers, emissions, ..
        } = ctx;
        match &event.kind {
            EventKind::Command { ingress, .. } => self.truth.applied.push(AppliedCommand {
                ingress: *ingress,
                time: now,
                target: entity,
            }),
            EventKind::Reception(r) => self.truth.receptions.push(ReceptionRecord {
                emission: r.emission.id,
                listener: entity,
                link: r.link,
            }),
            _ => {}
        }
        let this = event.key.event_id();
        for (at, tag) in timers {
            let Some(key) = self.entity_key(entity, at) else {
                continue;
            };
            self.queue.insert(
                key,
                Event {
                    key,
                    target: entity,
                    kind: EventKind::Timer { tag },
                    parent: Some(this),
                    trigger: event.trigger,
                },
            );
        }
        for (channel, spec) in emissions {
            let cause = Cause {
                event: this,
                event_kind: event.kind.name(),
                trigger: event.trigger,
            };
            let antenna = antennas.get(usize::from(channel)).copied();
            self.emit(entity, (channel, antenna), now, spec, cause, links)?;
        }
        Ok(())
    }

    fn emit(
        &mut self,
        entity: EntityId,
        (channel, antenna): (u16, Option<AntennaId>),
        now: TruthTime,
        spec: EmissionSpec,
        cause: Cause,
        links: &dyn LinkQuery,
    ) -> Result<(), EngineError> {
        let bad = |message: String| EngineError::Emission {
            entity,
            time: now,
            message,
        };
        let antenna = antenna.ok_or_else(|| {
            bad(if channel == 0 {
                "the entity has no antenna".to_owned()
            } else {
                format!("the entity has no antenna on channel {channel}")
            })
        })?;
        let (first, last) = spec.extent().map_err(|m| bad(m.to_owned()))?;
        let emission = Arc::new(Emission {
            id: EmissionId(self.next_emission),
            emitter: entity,
            antenna,
            channel,
            time: now,
            carrier_uhz: spec.carrier_uhz,
            power_w: spec.power_w,
            pulses: spec.pulses,
            extent: (TruthDuration::from_ps(first), TruthDuration::from_ps(last)),
            cause,
        });
        self.next_emission += 1;
        let link_err = |message: String| EngineError::Link { entity, message };
        let request = |rx: AntennaId, at: TruthTime| LinkRequest {
            tx: antenna,
            rx,
            emit_time: at,
            carrier_uhz: emission.carrier_uhz,
            power_w: emission.power_w,
        };
        // Arrival windows: arrival t + τ(t) increases with t, so the first pulse start
        // and the last pulse end bound every arrival of the emission; the link model
        // extends the end over delayed paths (`LinkQuery::arrival_span`).
        let t_first = now.checked_add(emission.extent.0)?;
        let t_last = now.checked_add(emission.extent.1)?;
        let margin = self.config.window_margin;
        let mut windows = Vec::with_capacity(self.receivers.len());
        for (i, r) in self.receivers.iter().enumerate() {
            let span = links
                .arrival_span(&request(r.antenna, t_first), t_last)
                .map_err(link_err)?;
            windows.push(window(span, r, margin)?);
            self.truth.arrivals.push(ArrivalRecord {
                emission: emission.id,
                receiver: RxId(i),
                arrival: span.first,
                delay_s: span.first_delay_s,
            });
        }
        // Deliveries to listeners at their arrival times.
        if let Some(listeners) = self.listeners.get(&entity).cloned() {
            for l in listeners {
                let Some(rx) = self
                    .entities
                    .get(&l)
                    .and_then(|s| s.antennas.first().copied())
                else {
                    continue;
                };
                let report = links.query(&request(rx, now)).map_err(link_err)?;
                if report.arrival < now {
                    return Err(link_err(format!(
                        "arrival {} ps precedes the emission at {} ps",
                        report.arrival.as_ps(),
                        now.as_ps()
                    )));
                }
                let Some(key) = self.entity_key(l, report.arrival) else {
                    continue;
                };
                self.queue.insert(
                    key,
                    Event {
                        key,
                        target: l,
                        kind: EventKind::Reception(Box::new(Reception {
                            emission: Arc::clone(&emission),
                            link: report,
                        })),
                        parent: Some(cause.event),
                        trigger: Some(emission.id),
                    },
                );
            }
        }
        self.truth.emissions.push(Arc::clone(&emission));
        self.store.push(Stored { emission, windows });
        Ok(())
    }

    /// Re-query outstanding receptions and render windows after a trajectory
    /// append. No change is installed if any query fails or crosses the horizon.
    /// The emission, event identity and already processed arrivals stay fixed.
    pub fn refresh_links(&mut self, links: &dyn LinkQuery) -> Result<(), String> {
        let request = |e: &Emission, rx, emit_time| LinkRequest {
            tx: e.antenna,
            rx,
            emit_time,
            carrier_uhz: e.carrier_uhz,
            power_w: e.power_w,
        };
        let query = |e: &Emission, rx, emit_time| links.query(&request(e, rx, emit_time));
        let mut events = Vec::new();
        for (key, event) in &self.queue {
            let EventKind::Reception(rec) = &event.kind else {
                continue;
            };
            let e = &rec.emission;
            let report = query(e, self.entities[&event.target].antennas[0], e.time)?;
            if report.arrival < self.processed {
                return Err("maneuver would move a reception behind C".into());
            }
            events.push((*key, report));
        }
        let mut windows = Vec::new();
        for (k, stored) in self.store.iter().enumerate() {
            let e = &stored.emission;
            for (i, r) in self.receivers.iter().enumerate() {
                let index = e.id.0 as usize * self.receivers.len() + i;
                let first = e.time.checked_add(e.extent.0).map_err(|e| e.to_string())?;
                let last = e.time.checked_add(e.extent.1).map_err(|e| e.to_string())?;
                let span = links.arrival_span(&request(e, r.antenna, first), last)?;
                let old = self.truth.arrivals[index];
                if (old.arrival < self.processed || span.first < self.processed)
                    && (old.arrival != span.first || old.delay_s != span.first_delay_s)
                {
                    return Err("maneuver would change a committed arrival".into());
                }
                let w = window(span, r, self.config.window_margin).map_err(|e| e.to_string())?;
                windows.push((k, i, index, span, w));
            }
        }
        for (key, report) in events {
            let mut event = self.queue.remove(&key).expect("pending reception");
            event.key.time = report.arrival;
            if let EventKind::Reception(r) = &mut event.kind {
                r.link = report;
            }
            self.queue.insert(event.key, event);
        }
        for (k, i, index, span, window) in windows {
            self.store[k].windows[i] = window;
            self.truth.arrivals[index].arrival = span.first;
            self.truth.arrivals[index].delay_s = span.first_delay_s;
        }
        Ok(())
    }

    /// Every emission that can affect receiver `rx` in the receive interval
    /// `[from, to)`, in id order. It fails unless behavior has advanced to
    /// [`Self::horizon`]`(rx, to)`, so no emission can be missing.
    pub fn emissions_for(
        &self,
        rx: RxId,
        from: TruthTime,
        to: TruthTime,
    ) -> Result<Vec<Arc<Emission>>, EngineError> {
        let needed = self.horizon(rx, to)?;
        if self.processed < needed {
            return Err(EngineError::NotAdvanced {
                needed,
                processed: self.processed,
            });
        }
        Ok(self
            .store
            .iter()
            .filter(|s| {
                let (lo, hi) = s.windows[rx.0];
                lo < to && hi >= from
            })
            .map(|s| Arc::clone(&s.emission))
            .collect())
    }

    /// Every stored emission, in id order (for tests that bypass the windows).
    pub fn stored_emissions(&self) -> Vec<Arc<Emission>> {
        self.store.iter().map(|s| Arc::clone(&s.emission)).collect()
    }

    /// Forgets stored emissions that cannot affect any receiver at or after `before`
    /// (the truth log keeps them).
    pub fn retire(&mut self, before: TruthTime) {
        self.store
            .retain(|s| s.windows.iter().any(|&(_, hi)| hi >= before));
    }

    /// The current snapshot of every entity, in id order.
    pub fn snapshot(&self) -> Vec<(EntityId, Vec<(&'static str, StateValue)>)> {
        self.entities
            .iter()
            .filter(|(_, s)| !s.retired)
            .map(|(&e, s)| (e, s.behavior.state()))
            .collect()
    }
}
