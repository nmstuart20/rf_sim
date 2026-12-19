//! Event identities, ordering keys and payloads (contracts §4, §16.1).

use std::sync::Arc;

use iqsim_core::TruthTime;

use crate::emission::{Emission, EmissionId};
use crate::link::LinkReport;

/// A behavior entity. The runtime derives it from the entity name (the same id that
/// keys the entity's Philox streams).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct EntityId(pub u32);

/// An event's identity. Entity events are numbered per entity in the order they were
/// scheduled for it, so the numbering depends only on processing order, never on when
/// commands were inserted or how the engine was advanced. A command is identified by
/// its ingress sequence.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum EventId {
    /// The `seq`-th event scheduled for `entity` (its start event is 0).
    Entity {
        /// The entity.
        entity: EntityId,
        /// Per-entity scheduling sequence.
        seq: u64,
    },
    /// An admitted command.
    Command(IngressSeq),
}

/// The ingress sequence of an admitted command (unique, in admission order).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct IngressSeq(pub u64);

/// Which lane an event is in. At equal truth times commands come first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Lane {
    /// An operator command (ordered among commands by ingress sequence).
    Command = 0,
    /// An entity's own event (ordered among entities by entity id).
    Entity = 1,
}

/// The total order of events: `(time, lane, id, seq)`, compared field by field.
///
/// `id` is the ingress sequence in the command lane and the entity id in the entity
/// lane; `seq` is the per-entity scheduling sequence (0 for commands), which breaks
/// the remaining ties in scheduling order. Every key is unique.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct EventKey {
    /// When the event happens.
    pub time: TruthTime,
    /// Commands before entity events.
    pub lane: Lane,
    /// Ingress sequence (commands) or entity id (entity events).
    pub id: u64,
    /// Per-entity scheduling sequence (0 for commands).
    pub seq: u64,
}

impl EventKey {
    /// The identity of the event with this key.
    pub fn event_id(&self) -> EventId {
        match self.lane {
            Lane::Command => EventId::Command(IngressSeq(self.id)),
            Lane::Entity => EventId::Entity {
                entity: EntityId(self.id as u32),
                seq: self.seq,
            },
        }
    }
}

/// What an operator command does at a scheduled emitter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CommandAction {
    /// Enables or disables the target's future emissions. Emissions already made keep
    /// travelling (contracts §4, in-flight signals).
    SetEnabled(bool),
    /// Stop the entity permanently, including its own timers and listening.
    Retire,
    /// Primary channel watts, encoded as finite f64 bits for exact equality.
    Power(u64),
    /// Change the carrier for subsequent emissions.
    Frequency(i64),
    /// Four octal digits as an integer.
    Squawk(u16),
}

/// An operator command for one entity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Command {
    /// The entity it acts on.
    pub target: EntityId,
    /// What it does.
    pub action: CommandAction,
}

/// An emission arriving at an entity's antenna, decided at link-budget level.
#[derive(Clone, Debug, PartialEq)]
pub struct Reception {
    /// The emission.
    pub emission: Arc<Emission>,
    /// What the listener's antenna sees from it (arrival, power, gains).
    pub link: LinkReport,
}

/// What an event carries to its entity's handler.
#[derive(Clone, Debug, PartialEq)]
pub enum EventKind {
    /// The entity's first event, at its start time.
    Start,
    /// A timer the entity scheduled, with its own tag.
    Timer {
        /// The tag given to [`crate::Ctx::schedule`].
        tag: u64,
    },
    /// An emission from a source the entity listens to, at its arrival time.
    Reception(Box<Reception>),
    /// An admitted operator command, at its effective time.
    Command {
        /// The command's ingress sequence.
        ingress: IngressSeq,
        /// What it does.
        action: CommandAction,
    },
}

impl EventKind {
    /// A short name for logs and truth records.
    pub fn name(&self) -> &'static str {
        match self {
            Self::Start => "start",
            Self::Timer { .. } => "timer",
            Self::Reception(_) => "reception",
            Self::Command { .. } => "command",
        }
    }
}

/// A queued event.
#[derive(Clone, Debug, PartialEq)]
pub struct Event {
    /// Ordering key (its time, lane and identity).
    pub key: EventKey,
    /// The entity that handles it.
    pub target: EntityId,
    /// Payload.
    pub kind: EventKind,
    /// The event whose handler scheduled it (`None` for start events and commands).
    pub parent: Option<EventId>,
    /// The emission that ultimately caused it: a reception's own emission, or the
    /// trigger inherited from the scheduling event.
    pub trigger: Option<EmissionId>,
}
