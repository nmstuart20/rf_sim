//! Stateful emitter behavior and deterministic event scheduling.
//! Per the plan section "Emitters, behaviors and waveforms", this crate owns
//! transmission decisions and protocol timing, including SSR and transponder events.
//! Events and accepted commands follow deterministic ordering and commit boundaries.
//!
//! Implemented (prompt 11, contracts §4 and §16):
//!
//! - [`Engine`]: a discrete-event engine. Events are ordered by
//!   [`EventKey`] = (truth time, lane, entity id or ingress sequence, scheduling
//!   sequence); at equal times operator commands precede entity events. Handlers
//!   ([`Behavior::handle`]) see only their own state, the event and a [`Ctx`] (time,
//!   timers, emissions, link queries, Philox streams).
//! - Lookahead: [`Engine::advance`] reserves `[C, until)` at the shared
//!   [`iqsim_core::CommitBoundary`] before it processes anything, and stays within the
//!   latency budget of render progress. [`Engine::emissions_for`] hands a block every
//!   emission whose arrival window (light time from the [`LinkQuery`], emission
//!   duration and the target's filter support) overlaps it, and refuses if behavior has
//!   not advanced far enough.
//! - [`Engine::admit`]: atomic admission at `max(requested, C)` with an ingress
//!   sequence; [`Engine::insert_logged`] replays a logged admission unchanged.
//! - [`LinkQuery`]: what an antenna on another platform sees from an emission (arrival,
//!   received power, per-component gains). The runtime implements it.
//! - [`TruthLog`]: emissions with their causal links, arrivals, receptions, commands
//!   and entity states at a configurable rate.
//! - [`library`]: [`Periodic`] and [`Responder`].
//! - [`mode_ac`] (prompt 12, contracts §17): the [`SsrInterrogator`] (sum and
//!   control channels, PRF stagger and jitter, Mode A/C interlace) and the
//!   [`ModeAcTransponder`] (link-budget reception, side-lobe suppression, dead time,
//!   reply jitter, Mode A identity, Mode C altitude, SPI). An entity may radiate from
//!   several antennas ([`EntitySpec::aux_antennas`], [`Ctx::emit_on`]).
//!
//! Dependencies: iqsim-core, iqsim-units, iqsim-contracts, iqsim-scenario, iqsim-geo,
//! iqsim-waveform (Mode A/C pulse layouts), libm.

#![forbid(unsafe_code)]

pub mod emission;
pub mod engine;
pub mod event;
pub mod library;
pub mod link;
pub mod mode_ac;
pub mod mode_s;
pub mod truth;

pub use emission::{Cause, Emission, EmissionId, EmissionSpec, EmittedPulse, MAX_EDGE_PS};
pub use engine::{
    Admission, Behavior, Ctx, Engine, EngineConfig, EngineError, EntitySpec, Outcome,
    RenderReceiver, RxId,
};
pub use event::{
    Command, CommandAction, EntityId, Event, EventId, EventKey, EventKind, IngressSeq, Lane,
    Reception,
};
pub use library::{Periodic, Responder, single_pulse};
pub use link::{AntennaId, ArrivalSpan, LinkQuery, LinkReport, LinkRequest};
pub use mode_ac::{
    CONTROL_CHANNEL, InterrogatorConfig, ModeAcTransponder, SUM_CHANNEL, SsrInterrogator,
    TransponderConfig, TransponderCounts,
};
pub use truth::{
    AppliedCommand, ArrivalRecord, ReceptionRecord, StateRecord, StateValue, TruthLog,
};
