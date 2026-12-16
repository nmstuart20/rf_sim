//! The behavior truth log: emissions, causal links, receptions, commands and entity
//! states (contracts §16.5). It is privileged: the runtime writes it to the truth
//! record, never to consumer-visible output.

use std::sync::Arc;

use iqsim_core::TruthTime;

use crate::emission::{Emission, EmissionId};
use crate::engine::{Admission, RxId};
use crate::event::{EntityId, IngressSeq};
use crate::link::LinkReport;

/// One value of an entity-state snapshot. Integers only, so snapshots hash exactly.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StateValue {
    /// A flag.
    Bool(bool),
    /// A count or an identifier.
    UInt(u64),
    /// A signed integer quantity (with its unit in the field name).
    Int(i64),
}

/// An entity's state at a sampling instant (reflecting every event before it).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StateRecord {
    /// Sampling instant.
    pub time: TruthTime,
    /// Entity.
    pub entity: EntityId,
    /// Its behavior's library name.
    pub kind: &'static str,
    /// The snapshot, in the behavior's field order.
    pub values: Vec<(&'static str, StateValue)>,
}

/// Where an emission's first pulse start arrives at a render receiver (light time at
/// that instant).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArrivalRecord {
    /// The emission.
    pub emission: EmissionId,
    /// The render receiver.
    pub receiver: RxId,
    /// Arrival of the first pulse start, rounded up to a picosecond.
    pub arrival: TruthTime,
    /// Light time, s.
    pub delay_s: f64,
}

/// An emission delivered to a listening entity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReceptionRecord {
    /// The emission.
    pub emission: EmissionId,
    /// The listener.
    pub listener: EntityId,
    /// What its antenna saw.
    pub link: LinkReport,
}

/// A command processed at its effective time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AppliedCommand {
    /// Its ingress sequence.
    pub ingress: IngressSeq,
    /// When it was processed (its effective time).
    pub time: TruthTime,
    /// The entity it acted on.
    pub target: EntityId,
}

/// Everything behavior did, in processing order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TruthLog {
    /// Every emission, in id order. Its [`Emission::cause`] is its causal link.
    pub emissions: Vec<Arc<Emission>>,
    /// Arrivals at render receivers, per emission in receiver order.
    pub arrivals: Vec<ArrivalRecord>,
    /// Deliveries processed by listeners.
    pub receptions: Vec<ReceptionRecord>,
    /// Admissions (accepted and rejected), in ingress order.
    pub admissions: Vec<Admission>,
    /// Commands processed.
    pub applied: Vec<AppliedCommand>,
    /// Entity-state snapshots, by instant then entity id.
    pub states: Vec<StateRecord>,
}
