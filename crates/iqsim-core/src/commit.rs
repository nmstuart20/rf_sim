//! The shared exclusive commit boundary C (contracts §4).
//!
//! C is a truth time. Every dependency before C has been consumed by some stage
//! (behavior, geometry, work-list construction, receiver processing, filter lookahead)
//! and is immutable. A stage reserves the interval it is about to consume before it
//! advances, which moves C to the end of that interval. A command admitted at
//! requested time `t_req` takes effect at `t_eff = max(t_req, C)`.
//!
//! This type only holds C and its rules. Serializing admission against advancement
//! is the owner's job: in v1 one commit actor owns the boundary and every stage that
//! advances it (`&mut` access serializes them).

use crate::{TimeError, TruthTime};

/// One reservation: the interval a stage consumed, and C before and after it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reservation {
    /// C before the reservation.
    pub from: TruthTime,
    /// C after the reservation (`max(from, requested end)`).
    pub to: TruthTime,
}

/// The exclusive commit boundary C.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CommitBoundary {
    c: TruthTime,
}

impl Default for CommitBoundary {
    fn default() -> Self {
        Self::new()
    }
}

impl CommitBoundary {
    /// A boundary at [`TruthTime::MIN`]: nothing is consumed yet.
    pub const fn new() -> Self {
        Self { c: TruthTime::MIN }
    }

    /// A boundary that starts at `c` (everything before `c` is immutable).
    pub const fn starting_at(c: TruthTime) -> Self {
        Self { c }
    }

    /// The current boundary C (exclusive).
    pub const fn c(&self) -> TruthTime {
        self.c
    }

    /// The effective time of a command requested for `requested`: `max(requested, C)`.
    pub fn effective(&self, requested: TruthTime) -> TruthTime {
        requested.max(self.c)
    }

    /// Reserves `[C, end)`: C becomes `max(C, end)`. Reservations never move C back.
    /// The event-time grid is 1 ps, so an integer-picosecond `end` needs no rounding;
    /// a caller with a fractional end rounds it up first ([`Self::reserve_ceil`]).
    pub fn reserve(&mut self, end: TruthTime) -> Reservation {
        let from = self.c;
        self.c = self.c.max(end);
        Reservation { from, to: self.c }
    }

    /// Reserves up to `end_ps + frac/2⁶⁴` ps, rounded up to the 1 ps grid.
    pub fn reserve_ceil(&mut self, end_ps: TruthTime, frac: u64) -> Result<Reservation, TimeError> {
        let end = if frac == 0 {
            end_ps
        } else {
            TruthTime::from_ps(
                end_ps
                    .as_ps()
                    .checked_add(1)
                    .ok_or(TimeError::TimeOverflow)?,
            )
        };
        Ok(self.reserve(end))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reservations_are_monotone_and_effective_time_is_the_later_one() {
        let mut b = CommitBoundary::starting_at(TruthTime::from_ps(100));
        assert_eq!(b.effective(TruthTime::from_ps(40)), TruthTime::from_ps(100));
        assert_eq!(
            b.effective(TruthTime::from_ps(140)),
            TruthTime::from_ps(140)
        );
        let r = b.reserve(TruthTime::from_ps(250));
        assert_eq!(
            (r.from, r.to),
            (TruthTime::from_ps(100), TruthTime::from_ps(250))
        );
        // A shorter reservation never moves C back.
        let r = b.reserve(TruthTime::from_ps(200));
        assert_eq!(r.to, TruthTime::from_ps(250));
        assert_eq!(b.c(), TruthTime::from_ps(250));
        assert_eq!(
            b.effective(TruthTime::from_ps(249)),
            TruthTime::from_ps(250)
        );
    }

    #[test]
    fn fractional_ends_round_up_to_the_picosecond_grid() {
        let mut b = CommitBoundary::new();
        b.reserve_ceil(TruthTime::from_ps(10), 0).unwrap();
        assert_eq!(b.c(), TruthTime::from_ps(10));
        b.reserve_ceil(TruthTime::from_ps(10), 1).unwrap();
        assert_eq!(b.c(), TruthTime::from_ps(11));
        assert_eq!(
            b.reserve_ceil(TruthTime::MAX, 1),
            Err(TimeError::TimeOverflow)
        );
    }
}
