//! Terrain updates on a fixed grid and the stretches of constant path topology
//! between them (contracts §26.7).
//!
//! Full terrain queries run at update instants `T_k = k·Δ` (receive geometry time,
//! absolute, independent of blocks) and are kept per link in [`Surveys`]. The
//! samples of one render target between `T_k` and `T_{k+1}` are cut into
//! [`Piece`]s: one when both ends have the same topology, otherwise more, each
//! transition found by bisection over samples to the first sample in the new
//! state. Both caches are pure memos: every value is a function of the scenario,
//! k and the target's clock, never of the order in which blocks ask for it.

use std::collections::BTreeMap;

use iqsim_core::{AcqInstant, ClockMap, SampleIndex, TruthTime};
use iqsim_geo::light_time::instant_offset;
use iqsim_terrain::SpecularPath;

use super::paths::{ExactPath, Held, LinkPaths, PathSolution, Propagation};
use super::{BoundarySide, FitError, PathModel};

/// Default terrain update interval Δ, picoseconds (10 ms, contracts §26.7).
pub const TERRAIN_UPDATE_PS: i64 = 10_000_000_000;

/// Full terrain queries at the update instants of one link, shared by all of its
/// render targets.
#[derive(Clone, Debug)]
pub struct Surveys {
    interval_ps: i64,
    at: BTreeMap<i64, LinkPaths<PathSolution>>,
}

impl Surveys {
    /// An empty cache for update interval `interval_ps` (positive).
    pub fn new(interval_ps: i64) -> Result<Self, FitError> {
        if interval_ps <= 0 {
            return Err(FitError::Geo(iqsim_geo::GeoError::LightTime(format!(
                "terrain update interval {interval_ps} ps is not positive"
            ))));
        }
        Ok(Self {
            interval_ps,
            at: BTreeMap::new(),
        })
    }

    /// The update interval Δ, picoseconds.
    pub fn interval_ps(&self) -> i64 {
        self.interval_ps
    }

    /// Number of cached full queries.
    pub fn len(&self) -> usize {
        self.at.len()
    }

    /// Whether the cache is empty.
    pub fn is_empty(&self) -> bool {
        self.at.is_empty()
    }

    /// Update instant `T_k`.
    pub fn instant(&self, k: i64) -> Result<AcqInstant, FitError> {
        let ps = self
            .interval_ps
            .checked_mul(k)
            .ok_or(FitError::Time(iqsim_core::TimeError::TimeOverflow))?;
        Ok(AcqInstant::from_truth_time(TruthTime::from_ps(ps)))
    }

    /// Update instant `T_k`, clamped to the receiver trajectory's start when that
    /// trajectory begins inside `(T_k, T_{k+1})` (transmitters carry look-back,
    /// receivers do not).
    fn effective_instant(&self, k: i64, model: &PathModel<'_>) -> Result<AcqInstant, FitError> {
        let t = self.instant(k)?;
        if let Some(start) = model.geometry.rx.span().start {
            let s = AcqInstant::from_truth_time(start);
            if t < s {
                let next = k
                    .checked_add(1)
                    .ok_or(FitError::Time(iqsim_core::TimeError::TimeOverflow))?;
                if s < self.instant(next)? {
                    return Ok(s);
                }
            }
        }
        Ok(t)
    }

    /// The update interval k with `T_k ≤ t < T_{k+1}`.
    pub fn interval_of(&self, t: AcqInstant) -> i64 {
        // A fraction below one picosecond never crosses an integer multiple.
        t.ps().as_ps().div_euclid(self.interval_ps)
    }

    /// The full query at `T_k` (or the receiver trajectory start if inside `(T_k, T_{k+1})`).
    pub fn get(
        &mut self,
        k: i64,
        model: &PathModel<'_>,
        propagation: &Propagation<'_>,
    ) -> Result<LinkPaths<PathSolution>, FitError> {
        if let Some(s) = self.at.get(&k) {
            return Ok(*s);
        }
        let at = self.effective_instant(k, model)?;
        let s = propagation.solve(
            model.geometry,
            model.antennas,
            model.carrier_uhz,
            BoundarySide::Receive,
            at,
        )?;
        propagation.count_survey(&s);
        self.at.insert(k, s);
        Ok(s)
    }

    fn prune(&mut self, before: i64) {
        self.at = self.at.split_off(&before);
    }
}

/// A stretch `[first, end)` of one target's channel samples with constant path
/// topology, inside one update interval.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Piece {
    /// First channel sample.
    pub first: u64,
    /// One past the last channel sample.
    pub end: u64,
    /// The terrain state held over it.
    pub held: Held,
    /// Whether the direct ray is obstructed.
    pub obstructed: bool,
    /// The reflection found at its start, if any.
    pub reflection: Option<SpecularPath>,
}

impl Piece {
    fn new(
        first: u64,
        end: u64,
        propagation: &Propagation<'_>,
        start: (AcqInstant, &LinkPaths<PathSolution>),
        stop: (AcqInstant, &LinkPaths<PathSolution>),
    ) -> Result<Self, FitError> {
        Ok(Self {
            first,
            end,
            held: Held::between(propagation.terrain, start, stop)?,
            obstructed: start.1.obstructed(),
            reflection: start.1.reflection(),
        })
    }
}

/// The pieces of one link into one render target. Use one track per target clock.
#[derive(Clone, Debug, Default)]
pub struct Track {
    pieces: BTreeMap<i64, Vec<Piece>>,
}

impl Track {
    /// An empty track.
    pub fn new() -> Self {
        Self::default()
    }

    /// The pieces overlapping channel samples `[n0 − 1, n0 + len)` in sample order
    /// (the sample before the block gives the topology a block starts from).
    /// Caches before the interval of sample `n0 − 1` are dropped.
    #[allow(clippy::too_many_arguments)]
    pub fn pieces(
        &mut self,
        surveys: &mut Surveys,
        model: &PathModel<'_>,
        propagation: &Propagation<'_>,
        clock: &dyn ClockMap,
        n0: SampleIndex,
        len: u64,
    ) -> Result<Vec<Piece>, FitError> {
        let first = n0.get().saturating_sub(1);
        let last = n0.checked_add(len.saturating_sub(1))?.get();
        let k_of = |n: u64| -> Result<i64, FitError> {
            Ok(surveys.interval_of(model.receive_instant(clock, SampleIndex::new(n))?))
        };
        let (ka, kb) = (k_of(first)?, k_of(last)?);
        self.pieces = self.pieces.split_off(&ka);
        surveys.prune(ka);
        let mut out = Vec::new();
        for k in ka..=kb {
            for p in self.interval(k, surveys, model, propagation, clock)? {
                if p.end > first && p.first <= last {
                    out.push(*p);
                }
            }
        }
        Ok(out)
    }

    /// The exact held model of both rays at channel sample `n` (what a fit of the
    /// link approximates), with full queries only at update instants and
    /// transitions.
    pub fn exact(
        &mut self,
        surveys: &mut Surveys,
        model: &PathModel<'_>,
        propagation: &Propagation<'_>,
        clock: &dyn ClockMap,
        n: SampleIndex,
    ) -> Result<LinkPaths<ExactPath>, FitError> {
        let t = model.receive_instant(clock, n)?;
        let piece = self.piece_at(surveys, model, propagation, clock, n)?;
        let paths = propagation.solve_held(
            model.geometry,
            model.antennas,
            model.carrier_uhz,
            BoundarySide::Receive,
            t,
            &piece.held,
        )?;
        model.exact_rays(t, paths)
    }

    /// The piece holding channel sample `n`. Unlike [`pieces`](Self::pieces) it
    /// drops no cache.
    pub fn piece_at(
        &mut self,
        surveys: &mut Surveys,
        model: &PathModel<'_>,
        propagation: &Propagation<'_>,
        clock: &dyn ClockMap,
        n: SampleIndex,
    ) -> Result<Piece, FitError> {
        let k = surveys.interval_of(model.receive_instant(clock, n)?);
        self.interval(k, surveys, model, propagation, clock)?
            .iter()
            .find(|p| p.first <= n.get() && n.get() < p.end)
            .copied()
            .ok_or_else(|| {
                FitError::Geo(iqsim_geo::GeoError::LightTime(
                    "sample outside its update interval".into(),
                ))
            })
    }

    /// Drops the pieces and full queries of update intervals before `k`. Both are
    /// pure memos, so this changes no value, only what a later query recomputes.
    pub fn prune(&mut self, surveys: &mut Surveys, k: i64) {
        self.pieces = self.pieces.split_off(&k);
        surveys.prune(k);
    }

    fn interval(
        &mut self,
        k: i64,
        surveys: &mut Surveys,
        model: &PathModel<'_>,
        propagation: &Propagation<'_>,
        clock: &dyn ClockMap,
    ) -> Result<&Vec<Piece>, FitError> {
        Ok(match self.pieces.entry(k) {
            std::collections::btree_map::Entry::Occupied(e) => e.into_mut(),
            std::collections::btree_map::Entry::Vacant(e) => {
                e.insert(build(k, surveys, model, propagation, clock)?)
            }
        })
    }
}

/// The first channel sample whose receive geometry instant is at or after `t`.
pub(crate) fn first_at_or_after(
    model: &PathModel<'_>,
    clock: &dyn ClockMap,
    t: AcqInstant,
) -> Result<u64, FitError> {
    let acq = match model.fold {
        Some(h) if h.group_delay_s() > 0.0 => instant_offset(t, h.group_delay_s())?,
        _ => t,
    };
    let at = |n: u64| model.receive_instant(clock, SampleIndex::new(n));
    let mut n = clock.index_at_or_after(acq)?.get();
    // The group-delay offset is rounded once: correct by whole samples.
    while n > 0 && at(n - 1)? >= t {
        n -= 1;
    }
    while at(n)? < t {
        n += 1;
    }
    Ok(n)
}

// The pieces of update interval k (module docs).
fn build(
    k: i64,
    surveys: &mut Surveys,
    model: &PathModel<'_>,
    propagation: &Propagation<'_>,
    clock: &dyn ClockMap,
) -> Result<Vec<Piece>, FitError> {
    let (ta, tb) = (
        surveys.effective_instant(k, model)?,
        surveys.effective_instant(k + 1, model)?,
    );
    let (sa, sb) = (
        surveys.get(k, model, propagation)?,
        surveys.get(k + 1, model, propagation)?,
    );
    let (na, nb) = (
        first_at_or_after(model, clock, ta)?,
        first_at_or_after(model, clock, tb)?,
    );
    let mut out = Vec::new();
    if na >= nb {
        return Ok(out);
    }
    let survey = |n: u64| -> Result<(AcqInstant, LinkPaths<PathSolution>), FitError> {
        let t = model.receive_instant(clock, SampleIndex::new(n))?;
        let s = propagation.solve(
            model.geometry,
            model.antennas,
            model.carrier_uhz,
            BoundarySide::Receive,
            t,
        )?;
        Ok((t, s))
    };
    let (mut start, mut first) = ((ta, sa), na);
    loop {
        if start.1.same_topology(&sb) {
            out.push(Piece::new(
                first,
                nb,
                propagation,
                (start.0, &start.1),
                (tb, &sb),
            )?);
            return Ok(out);
        }
        // The first sample in [first, nb) whose topology differs from the start's.
        // `lo` is the last known sample in the start's state (first − 1 stands for
        // the start itself); `hi` the first known in another (nb for T_{k+1}).
        let (mut lo, mut hi) = (i128::from(first) - 1, i128::from(nb));
        let (mut lo_s, mut hi_s) = (start, (tb, sb));
        while hi - lo > 1 {
            let mid = lo + (hi - lo) / 2;
            let s = survey(mid as u64)?;
            if s.1.same_topology(&start.1) {
                (lo, lo_s) = (mid, s);
            } else {
                (hi, hi_s) = (mid, s);
            }
        }
        let h = hi as u64;
        if h > first {
            out.push(Piece::new(
                first,
                h,
                propagation,
                (start.0, &start.1),
                (lo_s.0, &lo_s.1),
            )?);
        }
        if h == nb {
            // The change falls after the last sample of this interval: the next
            // interval starts in the new state.
            return Ok(out);
        }
        (start, first) = (hi_s, h);
    }
}
