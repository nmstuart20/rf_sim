//! Emission records: what a behavior transmits, when, and why (contracts §16.2).

use iqsim_core::{TruthDuration, TruthTime};

use crate::event::{EntityId, EventId};
use crate::link::AntennaId;

/// Largest |pulse amplitude| (the work list's `MAX_PULSE_AMPLITUDE`).
pub const MAX_PULSE_AMPLITUDE: f32 = 1.0e6;

/// Longest rise or fall, ps (1 ms: the edge tables' `MAX_RISE_PS`).
pub const MAX_EDGE_PS: i64 = 1_000_000_000;

/// An emission, numbered in creation order (unique within a run).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct EmissionId(pub u64);

/// One pulse of an emission, in emitted time relative to the emission time.
///
/// The envelope rises linearly over `[start, start + rise]`, holds, and falls linearly
/// over `[fall_start, fall_start + fall]`. The rise ends by the time the fall starts
/// (`start + rise ≤ fall_start`), and each edge is at most [`MAX_EDGE_PS`]. It is
/// band-limited only by the render
/// target's edge tables (contracts §5.3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EmittedPulse {
    /// Start of the rising edge, ps after the emission time (≥ 0).
    pub start_ps: i64,
    /// Rise duration, ps (≥ 0; 0 is a step).
    pub rise_ps: i64,
    /// Start of the falling edge, ps after the emission time (≥ `start_ps + rise_ps`).
    pub fall_start_ps: i64,
    /// Fall duration, ps (≥ 0).
    pub fall_ps: i64,
    /// Relative field amplitude (1 is the emission's full power).
    pub amplitude: f32,
}

impl EmittedPulse {
    /// End of the falling edge, ps after the emission time.
    pub fn end_ps(&self) -> Option<i64> {
        self.fall_start_ps.checked_add(self.fall_ps)
    }
}

/// What a behavior asks to transmit now.
#[derive(Clone, Debug, PartialEq)]
pub struct EmissionSpec {
    /// Carrier, µHz (> 0).
    pub carrier_uhz: i64,
    /// Peak power at the antenna input, W (finite, ≥ 0).
    pub power_w: f64,
    /// Pulses, sorted by start (at least one).
    pub pulses: Vec<EmittedPulse>,
}

impl EmissionSpec {
    /// Checks the spec and returns the pulses' extent `(first start, last end)` in ps
    /// after the emission time, or why it is invalid.
    pub fn extent(&self) -> Result<(i64, i64), &'static str> {
        if self.carrier_uhz <= 0 {
            return Err("the carrier must be positive");
        }
        if !(self.power_w.is_finite() && self.power_w >= 0.0) {
            return Err("the power must be finite and not negative");
        }
        let Some(first) = self.pulses.first() else {
            return Err("an emission needs at least one pulse");
        };
        let mut end = i64::MIN;
        let mut prev = first.start_ps;
        for p in &self.pulses {
            if p.start_ps < 0 || p.rise_ps < 0 || p.fall_ps < 0 {
                return Err("a pulse has a negative start or edge");
            }
            if p.rise_ps > MAX_EDGE_PS || p.fall_ps > MAX_EDGE_PS {
                return Err("a pulse edge is longer than 1 ms");
            }
            // Review fix: a rise that outlasted the fall start rendered past the end
            // the windows were computed from.
            let risen = p
                .start_ps
                .checked_add(p.rise_ps)
                .ok_or("a pulse rise overflows")?;
            if p.fall_start_ps < risen {
                return Err("a pulse starts to fall before its rise ends");
            }
            if p.start_ps < prev {
                return Err("pulses must be sorted by start");
            }
            if !(p.amplitude.is_finite() && p.amplitude.abs() <= MAX_PULSE_AMPLITUDE) {
                return Err("a pulse amplitude is not finite or exceeds the work-list limit");
            }
            prev = p.start_ps;
            end = end.max(p.end_ps().ok_or("a pulse end overflows")?);
        }
        Ok((first.start_ps, end))
    }
}

/// Why an emission happened (its causal link).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cause {
    /// The event whose handler made the emission.
    pub event: EventId,
    /// That event's kind ([`crate::EventKind::name`]).
    pub event_kind: &'static str,
    /// The emission that ultimately triggered it (a reply's interrogation), if any.
    pub trigger: Option<EmissionId>,
}

/// One emission: a pulse train radiated from an entity's antenna at `time`.
#[derive(Clone, Debug, PartialEq)]
pub struct Emission {
    /// Creation-order id.
    pub id: EmissionId,
    /// The emitting entity.
    pub emitter: EntityId,
    /// The antenna it radiates from.
    pub antenna: AntennaId,
    /// Which of the entity's antennas that is (0: its primary antenna; an SSR's
    /// control pattern is 1). The scene builder renders each channel as its own path.
    pub channel: u16,
    /// Emission time: the time of the event that made it, and the origin of its
    /// pulses' offsets and of the waveform coordinate.
    pub time: TruthTime,
    /// Carrier, µHz (fixed for the emission's whole flight).
    pub carrier_uhz: i64,
    /// Peak power, W.
    pub power_w: f64,
    /// Pulses, sorted by start.
    pub pulses: Vec<EmittedPulse>,
    /// First pulse start and last pulse end, relative to `time`.
    pub extent: (TruthDuration, TruthDuration),
    /// Why it happened.
    pub cause: Cause,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec(p: EmittedPulse) -> EmissionSpec {
        EmissionSpec {
            carrier_uhz: 1,
            power_w: 1.0,
            pulses: vec![p],
        }
    }

    const P: EmittedPulse = EmittedPulse {
        start_ps: 10,
        rise_ps: 50,
        fall_start_ps: 1000,
        fall_ps: 50,
        amplitude: 1.0,
    };

    #[test]
    fn extents_cover_both_edges_and_reject_overlapping_or_long_edges() {
        assert_eq!(spec(P).extent(), Ok((10, 1050)));
        // A rise ending exactly at the fall start is a triangle; one past it overlaps
        // (review fix: its tail outlasted the computed end).
        let tri = EmittedPulse { rise_ps: 990, ..P };
        assert_eq!(spec(tri).extent(), Ok((10, 1050)));
        let over = EmittedPulse { rise_ps: 991, ..P };
        assert!(spec(over).extent().is_err());
        let long = EmittedPulse {
            fall_start_ps: 2 * MAX_EDGE_PS,
            fall_ps: MAX_EDGE_PS + 1,
            ..P
        };
        assert!(spec(long).extent().is_err());
        let long_rise = EmittedPulse {
            rise_ps: MAX_EDGE_PS + 1,
            fall_start_ps: 2 * MAX_EDGE_PS,
            ..P
        };
        assert!(spec(long_rise).extent().is_err());
        let overflow = EmittedPulse {
            start_ps: i64::MAX - 10,
            rise_ps: 20,
            fall_start_ps: i64::MAX,
            ..P
        };
        assert!(spec(overflow).extent().is_err());
    }
}
