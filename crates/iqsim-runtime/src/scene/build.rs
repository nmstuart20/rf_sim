//! Building one block's work list in independent pieces (contracts §5.6, §14.4, §19.2).
//!
//! The stages, in the order a serial build runs them:
//!
//! 1. [`SceneBuilder::begin`] selects the block's pulses.
//! 2. [`SceneBuilder::prepare_link`] fits one link and finds the stage-1 windows it needs.
//!    Links are independent, but the terrain caches and the grid-cell memo of a link must
//!    see the blocks in order.
//! 3. [`SceneBuilder::plan_windows`] groups the links' windows and reads their source
//!    samples. Sources see the blocks in order.
//! 4. [`WindowPlan::filter`] computes one piece of one window.
//! 5. [`SceneBuilder::assemble`] puts the pieces together in link and window order.
//!
//! Every stage reports the failure that a serial build would meet first, whatever order
//! its pieces finish in: lowest link (fits before windows), then lowest window.
//! [`SceneBuilder::build_block_with`] runs the stages on the calling thread and the
//! scheduler ([`crate::pipeline`]) runs them on its workers. Neither can change a bit.

use std::sync::atomic::Ordering;
use std::time::Instant;

use crate::estimate::work::{self, BlockWork};
use iqsim_core::Delay;
use iqsim_waveform::{ChipBits, WindowSamples};
use iqsim_worklist::{ChipWindow, WindowPart, peak_abs};

use super::*;
use crate::geometry::Coord;

/// Worker time spent building work lists, by stage (diagnostics only, contracts §19.3:
/// never part of a work list, a log or a hash).
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq, serde::Serialize)]
pub struct BuildTimes {
    /// Path fits, terrain queries included.
    pub fits_ns: u64,
    /// Stage 1 of the resampler, source reads included.
    pub stage1_ns: u64,
    /// Joining the stage-1 pieces into the block's window arena.
    pub arena_ns: u64,
    /// Everything else: pulse selection, kernels, window grouping, culling, edge tables,
    /// headroom and validation.
    pub other_ns: u64,
}

impl BuildTimes {
    /// Adds the time since `last` to `slot`, restarts the interval and returns it.
    fn lap(slot: &mut u64, last: &mut Instant) -> u64 {
        let now = Instant::now();
        let ns = u64::try_from((now - *last).as_nanos()).unwrap_or(u64::MAX);
        *slot = slot.saturating_add(ns);
        *last = now;
        ns
    }

    /// Adds the times of another piece of the same block.
    pub(crate) fn add(&mut self, o: &Self) {
        self.fits_ns += o.fits_ns;
        self.stage1_ns += o.stage1_ns;
        self.arena_ns += o.arena_ns;
        self.other_ns += o.other_ns;
    }

    /// All stages together.
    pub(crate) fn total(&self) -> u64 {
        self.fits_ns + self.stage1_ns + self.arena_ns + self.other_ns
    }
}

/// Work per stage-1 piece, in sums of one tap (or of eight chips at once) into one point:
/// roughly 0.4 ms, far above the few microseconds that handing it to a worker costs.
const PIECE_SUMS: u64 = 1 << 18;

/// Links whose latest fits together cost at least this much go to a worker of their own.
/// Cheaper links share one, so that a block of few links is fitted inline.
pub(crate) const FIT_BATCH_NS: u64 = 100_000;

/// Points of a chip window are computed one by one only when the paths read at most about
/// half of them: six points per output sample, at least this many points apart.
const SPARSE_SPACING: u64 = 12;

/// Most offsets that [`SceneBuilder::coming_kernels`] returns: an emitter whose Doppler
/// sweeps faster would need more kernels than anyone can build in time.
const MAX_KERNELS_PER_STEP: usize = 64;

/// Everything a window depends on: source, kernel, start, timeline (review fix: the end
/// policy was missing), level factor, and ray kind.
type WindowKey = (usize, ResampleKey, i64, u64, EndPolicy, u64, bool);

/// A continuous segment that needs a stage-1 window.
struct Pending {
    group: WindowKey,
    /// (link, is_reflected, segment index)
    key: (usize, bool, usize),
    /// Absolute native coordinate at the segment start, Q32.32 bits.
    w0: i128,
    /// Absolute native coordinate at the segment end, Q32.32 bits.
    w1: i128,
    /// The segment's coordinate and its number of samples.
    coord: Coord,
    len: u64,
    kernel: Arc<ResampleKernel>,
}

/// Cuts items with these costs into batches of at most [`FIT_BATCH_NS`], in order; a dearer
/// item is alone. The links of a batch are fitted one after the other for every block, so
/// one that shared its batch with a dear one would add to what a block has to wait for.
fn batches(costs: impl Iterator<Item = u64>) -> Vec<core::ops::Range<usize>> {
    let mut out = Vec::new();
    let (mut start, mut end, mut sum) = (0, 0, 0_u64);
    for cost in costs {
        if end > start && sum.saturating_add(cost) > FIT_BATCH_NS {
            out.push(start..end);
            (start, sum) = (end, 0);
        }
        sum = sum.saturating_add(cost);
        end += 1;
    }
    out.push(start..end);
    out
}

/// What a block's build starts from.
pub(crate) struct BlockInputs {
    pub(super) b: u64,
    pub(super) n0: SampleIndex,
    pub(super) len: u64,
    /// Samples of this block the run keeps (review fix: `stop` checked the discarded tail
    /// of a final partial block).
    keep: u64,
    /// Each pulsed link's pulses, by link.
    pub(super) waves: Vec<Option<BlockPulses>>,
}

/// One link's part of a block.
pub(crate) struct LinkBuild {
    fit: LinkFit,
    /// Its windows, or why they cannot be planned. A serial build fits every link before
    /// it plans any window, so a failed fit of a later link comes first.
    windows: Result<Vec<Pending>, SceneError>,
}

/// Who computes the points of a chip source's windows (contracts §5.6). Neither choice
/// changes a sample.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum ChipFilter {
    /// Stage 1 on the workers: the work list holds the points.
    Host,
    /// The device that renders the work list, which holds the chips. A window that reads
    /// anything but ±1 is still filtered on the host.
    Device,
}

/// One stage-1 window, its samples read and its points not yet computed.
struct Window {
    /// The chips, for a window that the device filters. It has no pieces.
    chips: Option<ChipBits>,
    /// Number of points.
    len: usize,
    /// A bound of |point| known without computing any: for sources of chips.
    bound: Option<f64>,
    kernel: Arc<ResampleKernel>,
    samples: WindowSamples,
    scale: f64,
    /// Grid index of point 0.
    m_lo: i64,
    /// Native coordinate of point 0, Q32.32 bits.
    origin: i128,
    /// The coordinates of the paths that read the window, relative to point 0, when only
    /// the points they read are computed. `None` computes every point.
    readers: Option<Vec<DelayPoly>>,
    paths: Vec<Pending>,
}

impl Window {
    /// Roughly how many sums computing `points` points of the window takes.
    fn sums(&self, points: usize) -> u64 {
        let (lo, hi) = self.kernel.tap_range();
        let taps = (hi - lo + 1) as u64;
        let per_point = if self.kernel.key().chips.is_some() {
            taps.div_ceil(8)
        } else {
            taps
        };
        // Six points in every SPARSE_SPACING, or fewer.
        points as u64 * per_point / if self.readers.is_some() { 2 } else { 1 }
    }
}

/// A block's fits and stage-1 windows, ready to be filtered.
pub(crate) struct WindowPlan {
    fits: Mutex<Vec<LinkFit>>,
    windows: Vec<Window>,
    /// Window and point range of each piece, in window order.
    pieces: Vec<(usize, core::ops::Range<usize>)>,
    /// Why the windows after these could not be planned or read.
    failed: Option<SceneError>,
}

/// One computed piece of a window.
pub(crate) struct FilteredChunk {
    /// Points the piece covers.
    len: usize,
    /// All of them, or those of `runs`.
    points: Vec<[f32; 2]>,
    runs: Option<Vec<(usize, usize)>>,
    peak: f64,
}

impl WindowPlan {
    /// How many pieces there are to filter.
    pub(crate) fn pieces(&self) -> usize {
        self.pieces.len()
    }

    /// Computes piece `p`. Points that no path reads stay zero (contracts §5.6).
    pub(crate) fn filter(
        &self,
        p: usize,
        times: &mut BuildTimes,
    ) -> Result<FilteredChunk, SceneError> {
        let mut last = Instant::now();
        let (window, range) = &self.pieces[p];
        let w = &self.windows[*window];
        let first = w.m_lo + range.start as i64;
        let (points, runs, peak) = match &w.readers {
            None => {
                let mut points = vec![[0.0_f32; 2]; range.len()];
                w.kernel
                    .filter_points(&w.samples, first, w.scale, &mut points)?;
                let peak = peak_abs(&points);
                (points, None, peak)
            }
            Some(readers) => {
                let runs = read_runs(readers, w.kernel.log2_up(), range)?;
                let (points, square) = w.kernel.filter_runs(&w.samples, first, w.scale, &runs)?;
                (points, Some(runs), square.sqrt())
            }
        };
        BuildTimes::lap(&mut times.stage1_ns, &mut last);
        Ok(FilteredChunk {
            len: range.len(),
            points,
            runs,
            peak,
        })
    }
}

/// The points inside `range` that the coordinates `readers` make stage 2 read, relative to
/// its start, as sorted, disjoint runs `(first, end)`. It steps the same integer
/// polynomials as the render kernel (contracts §1.3), so it can neither miss a point nor
/// round differently.
fn read_runs(
    readers: &[DelayPoly],
    log2_up: u32,
    range: &core::ops::Range<usize>,
) -> Result<Vec<(usize, usize)>, SceneError> {
    const TAPS: usize = (FARROW_BEFORE + FARROW_AFTER) as usize;
    // The window has a margin before the first point read. Should a malformed polynomial
    // leave it, the work list's validation reports that.
    let first = |w: Delay| {
        let m = (w.to_bits() << log2_up) >> 32;
        (m - FARROW_BEFORE as i64).max(0) as usize
    };
    let mut runs: Vec<(usize, usize)> = Vec::new();
    for poly in readers {
        let n = poly.block_len();
        // Coordinates never decrease, so the samples that read the range are adjacent.
        let (mut lo, mut hi) = (0, n);
        while lo < hi {
            let mid = lo + (hi - lo) / 2;
            if first(poly.eval(mid)?) + TAPS <= range.start {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        if lo == n {
            continue;
        }
        let from = runs.len();
        let mut cursor = poly.cursor(lo)?;
        for _ in lo..n {
            let a = first(cursor.value());
            if a >= range.end {
                break;
            }
            let z = (a + TAPS).min(range.end) - range.start;
            let a = a.max(range.start) - range.start;
            match runs[from..].last_mut() {
                Some(r) if a <= r.1 => r.1 = r.1.max(z),
                _ => runs.push((a, z)),
            }
            cursor.step();
        }
    }
    if readers.len() > 1 {
        runs.sort_unstable();
        runs.dedup_by(|next, r| {
            let joined = next.0 <= r.1;
            if joined {
                r.1 = r.1.max(next.1);
            }
            joined
        });
    }
    Ok(runs)
}

impl SceneBuilder<'_> {
    /// [`build_block_logged`](Self::build_block_logged) with the behavior engine's
    /// emissions for this block (contracts §16.2): every scheduled link renders the
    /// emissions of its entity. A scheduled link with no emission in the block is not
    /// fitted (its log entry has no segments).
    pub fn build_block_with(
        &self,
        b: u64,
        emissions: &[Arc<Emission>],
    ) -> Result<(BlockWorkList, BlockLog), SceneError> {
        self.build_block_timed(b, emissions, &mut BuildTimes::default())
    }

    /// [`build_block_with`](Self::build_block_with), adding the time each stage took to
    /// `times`.
    pub(crate) fn build_block_timed(
        &self,
        b: u64,
        emissions: &[Arc<Emission>],
        times: &mut BuildTimes,
    ) -> Result<(BlockWorkList, BlockLog), SceneError> {
        let inputs = self.begin(b, emissions, times)?;
        let links = (0..self.links.len())
            .map(|i| self.prepare_link(&inputs, i, times))
            .collect::<Result<Vec<_>, _>>()?;
        let plan = self.plan_windows(links, ChipFilter::Host, times)?;
        let pieces = (0..plan.pieces())
            .map(|p| plan.filter(p, times))
            .collect::<Vec<_>>();
        self.assemble(&inputs, &plan, pieces, times)
    }

    /// [`build_block_with`](Self::build_block_with) in the form for a GPU, with the work it
    /// takes. The windows of chips are not filtered.
    pub(crate) fn survey_block(
        &self,
        b: u64,
        emissions: &[Arc<Emission>],
    ) -> Result<(BlockWorkList, BlockLog, BlockWork), SceneError> {
        let mut times = BuildTimes::default();
        let inputs = self.begin(b, emissions, &mut times)?;
        let mut links = Vec::with_capacity(self.links.len());
        let mut work = BlockWork::with_capacity(self.links.len());
        for i in 0..self.links.len() {
            let (built, fits) = work::fits_of(|| self.prepare_link(&inputs, i, &mut times));
            links.push(built?);
            work.push(fits);
        }
        let plan = self.plan_windows(links, ChipFilter::Device, &mut times)?;
        for w in &plan.windows {
            self.count_window(w, &mut work);
        }
        let pieces = (0..plan.pieces())
            .map(|p| plan.filter(p, &mut times))
            .collect::<Vec<_>>();
        let (list, log) = self.assemble(&inputs, &plan, pieces, &mut times)?;
        work::add_list(&mut work, &list, &log);
        Ok((list, log, work))
    }

    /// The number of links.
    pub(crate) fn link_count(&self) -> usize {
        self.links.len()
    }

    /// Fits link `i` for block `b` only to fill its caches, before a paced run starts:
    /// its resampling kernels, its first survey of the ground and its first grid cell. A
    /// failure is left for the block itself to report.
    pub(crate) fn warm_link(&self, b: u64, emissions: &[Arc<Emission>], i: usize) {
        let mut times = BuildTimes::default();
        if let Ok(inputs) = self.begin(b, emissions, &mut times) {
            let _ = self.prepare_link(&inputs, i, &mut times);
        }
    }

    /// The offsets, µHz, of the resampling kernels that the direct path of link `i` is
    /// expected to need in the blocks `range`: those between the path's offsets at the
    /// start and at the end, and one more on either side. Empty for a link without kernels
    /// and where the path has no solution, which the blocks report.
    pub(crate) fn coming_kernels(&self, i: usize, range: core::ops::Range<u64>) -> Vec<i64> {
        let link = &self.links[i];
        let model = self.model(link, None);
        let (LinkWave::Continuous(_), Some(grid)) = (&link.wave, model.response_grid_uhz()) else {
            return Vec::new();
        };
        let at = |b: u64| -> Option<i64> {
            let n = self.blocks.block(b).ok()?.start();
            model.response_offset_at(self.clock, n).ok()
        };
        // A trajectory may end with the last block.
        let from = at(range.start);
        let to = at(range.end).or_else(|| at(range.end - 1));
        let (Some(from), Some(to)) = (from.or(to), to.or(from)) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        let mut offset = from.min(to) - grid;
        while offset <= from.max(to) + grid && out.len() < MAX_KERNELS_PER_STEP {
            out.push(offset);
            offset += grid;
        }
        out
    }

    /// Builds the resampling kernel of link `i` at `offset_uhz`, if no block has yet. A
    /// failure is left for the block to report.
    pub(crate) fn warm_kernel(&self, i: usize, offset_uhz: i64) {
        if let LinkWave::Continuous(c) = &self.links[i].wave {
            let _ = self.kernel(c, offset_uhz);
        }
    }

    /// How many resampling kernels the cache holds.
    #[cfg(test)]
    pub(crate) fn kernel_count(&self) -> usize {
        self.cache.kernels.lock().unwrap().len()
    }

    /// Which links share kernels: those of one source response and chip rate.
    pub(crate) fn kernel_family(&self, i: usize) -> Option<ResampleKey> {
        match &self.links[i].wave {
            LinkWave::Continuous(c) => Some(ResampleKey {
                source: c.phi.id(),
                target: self.response.id(),
                offset_uhz: 0,
                chips: c.spec.chips.map(|_| c.spec.rate),
            }),
            _ => None,
        }
    }

    /// Adds what stage 1 of one window costs a worker.
    fn count_window(&self, w: &Window, work: &mut BlockWork) {
        let (link, reflected, _) = w.paths[0].key;
        let LinkWave::Continuous(c) = &self.links[link].wave else {
            unreachable!("windows belong to continuous links");
        };
        let (lo, hi) = w.kernel.tap_range();
        let taps = (hi - lo + 1) as u64;
        let points = w.len as u64;
        let ray = &mut work[link][usize::from(reflected)];
        if w.kernel.chip_tables().is_none() {
            ray.taps += points * taps;
        } else if self.is_sparse(&c.spec, w.kernel.log2_up()) {
            let read: u64 = w.paths.iter().map(|p| 6 * p.len).sum();
            ray.chip_sums += read.min(points) * taps.div_ceil(8);
        } else {
            ray.chip_sums += points * taps.div_ceil(8);
        }
        if let Some(chips) = &w.chips {
            ray.chip_points += points;
            ray.upload += 8 * chips.words.len() as u64;
        } else {
            ray.points += points;
            ray.upload += 8 * points;
        }
    }

    /// Stage 1 of the build: the block's extent and pulses.
    pub(crate) fn begin(
        &self,
        b: u64,
        emissions: &[Arc<Emission>],
        times: &mut BuildTimes,
    ) -> Result<BlockInputs, SceneError> {
        let mut last = Instant::now();
        let block = self.blocks.block(b)?;
        let len = block.len();
        let inputs = BlockInputs {
            b,
            n0: block.start(),
            len,
            keep: match self.sample_limit {
                Some(total) => total.saturating_sub(b.saturating_mul(len)).min(len),
                None => len,
            },
            waves: self.scheduled_pulses(b, emissions)?,
        };
        BuildTimes::lap(&mut times.other_ns, &mut last);
        Ok(inputs)
    }

    /// The links in link order, cut into batches worth a worker's while. The cut follows
    /// what the links cost in the last block and never affects a result.
    pub(crate) fn link_batches(&self) -> Vec<core::ops::Range<usize>> {
        batches(self.links.iter().map(|l| l.cost_ns.load(Ordering::Relaxed)))
    }

    /// Fits link `i` and finds the stage-1 windows it needs. Fails with the link's fit
    /// error only.
    pub(crate) fn prepare_link(
        &self,
        inputs: &BlockInputs,
        i: usize,
        times: &mut BuildTimes,
    ) -> Result<LinkBuild, SceneError> {
        let mut last = Instant::now();
        let fit = self.fit_link(inputs.b, i, inputs.n0, inputs.len, inputs.waves[i].as_ref())?;
        let cost = BuildTimes::lap(&mut times.fits_ns, &mut last);
        self.links[i].cost_ns.store(cost, Ordering::Relaxed);
        let windows = self.link_windows(inputs, i, &fit);
        BuildTimes::lap(&mut times.other_ns, &mut last);
        Ok(LinkBuild { fit, windows })
    }

    /// The segments of link `i` that need a stage-1 window: every continuous segment that
    /// is not culled. Checks a `stop` source against its end.
    fn link_windows(
        &self,
        inputs: &BlockInputs,
        i: usize,
        fit: &LinkFit,
    ) -> Result<Vec<Pending>, SceneError> {
        let &BlockInputs { b, n0, keep, .. } = inputs;
        let link = &self.links[i];
        let mut out = Vec::new();
        let LinkWave::Continuous(c) = &link.wave else {
            return Ok(out);
        };
        let rays = [(false, &fit.direct)]
            .into_iter()
            .chain(fit.reflected.as_ref().map(|r| (true, r)));
        for (is_reflected, ray) in rays {
            // Retarded time is monotone inside a segment, but can jump at a
            // reflector switch or an ionospheric formula change. Check each kept
            // segment of such a ray for Stop.
            let kept = ray.segments.iter().rev().filter(|seg| seg.first < keep);
            for last in kept.take_while(|_| c.spec.timeline.policy == EndPolicy::Stop) {
                let end = keep.min(last.first + last.len);
                let n = n0.checked_add(end - 1)?;
                let model = self.model(link, None);
                let w = if is_reflected {
                    let (Some(prop_cfg), Some(state)) = (&self.propagation, &link.prop) else {
                        unreachable!("reflected segments require propagation");
                    };
                    let prop = prop_cfg.as_ref();
                    let mut surveys = state.surveys.lock().map_err(|_| {
                        ContinuousError::Source("propagation cache lock poisoned".to_owned())
                    })?;
                    let mut track = state.track.lock().map_err(|_| {
                        ContinuousError::Source("propagation cache lock poisoned".to_owned())
                    })?;
                    (|| -> Result<i128, FitError> {
                        let exact = track.exact(&mut surveys, &model, &prop, self.clock, n)?;
                        exact.reflected.and_then(|r| r.coord).ok_or_else(|| {
                            FitError::Geo(iqsim_geo::GeoError::LightTime(
                                "reflected continuous source has no coordinate".into(),
                            ))
                        })
                    })()
                    .map_err(|error| SceneError::Fit {
                        index: i,
                        block: b,
                        error,
                    })?
                } else {
                    model
                        .exact_coord(self.clock, n)
                        .map_err(|error| SceneError::Fit {
                            index: i,
                            block: b,
                            error,
                        })?
                };
                if c.spec.timeline.exhausted(w) {
                    return Err(SceneError::SourceExhausted { index: i, block: b });
                }
                let steps = self
                    .atmosphere
                    .as_ref()
                    .is_some_and(|a| a.ionosphere.is_some());
                if !is_reflected && !steps {
                    break; // Direct emission time is monotone across all segments.
                }
            }
            for (si, seg) in ray.segments.iter().enumerate() {
                let kernel = self.kernel(c, seg.offset_uhz)?;
                // Lossless pre-filter cull: |z| ≤ l1_max·peak|x|, so nothing in this
                // segment can reach the threshold.
                let bound =
                    FARROW_LEBESGUE * kernel.l1_max() * c.spec.peak * (1.0 + FARROW_ROUNDING_SLACK);
                if self
                    .scale
                    .peak_lsb(seg.amplitude.bound() * c.spec.scale, bound)?
                    < self.cull_threshold_lsb
                {
                    continue;
                }
                let t = c.spec.timeline;
                let key = (
                    c.source_id,
                    kernel.key(),
                    c.spec.start.as_ps(),
                    t.len,
                    t.policy,
                    c.spec.scale.to_bits(),
                    is_reflected,
                );
                out.push(Pending {
                    group: key,
                    key: (i, is_reflected, si),
                    w0: coord_of(seg, 0)?,
                    w1: coord_of(seg, seg.len - 1)?,
                    coord: seg.coord.ok_or(SceneError::CoordinateRange)?,
                    len: seg.len,
                    kernel,
                });
            }
        }
        Ok(out)
    }

    /// Groups the links' segments into windows and reads each window's samples.
    ///
    /// Segments that share a source, ray kind, kernel (so a Doppler-shifted offset),
    /// start, timeline and level factor share one window covering all of their
    /// coordinates. Direct and reflected rays keep separate windows so a large
    /// excess delay does not force filtering the silent gap between them.
    ///
    /// A source is locked only while it is read. A window that cannot be read ends the
    /// plan, and [`assemble`](Self::assemble) reports it after the windows before it.
    pub(crate) fn plan_windows(
        &self,
        links: Vec<LinkBuild>,
        filter: ChipFilter,
        times: &mut BuildTimes,
    ) -> Result<WindowPlan, SceneError> {
        let mut last = Instant::now();
        let mut fits = Vec::with_capacity(links.len());
        let mut groups: BTreeMap<WindowKey, Vec<Pending>> = BTreeMap::new();
        let mut windows = Ok(());
        for link in links {
            fits.push(link.fit);
            if windows.is_ok() {
                windows = link.windows.map(|pending| {
                    for p in pending {
                        groups.entry(p.group).or_default().push(p);
                    }
                });
            }
        }
        windows?;
        let mut plan = WindowPlan {
            fits: Mutex::new(fits),
            windows: Vec::with_capacity(groups.len()),
            pieces: Vec::new(),
            failed: None,
        };
        for paths in groups.into_values() {
            match self.plan_window(paths, filter, times, &mut last) {
                Ok(Some(window)) if window.chips.is_some() => plan.windows.push(window),
                Ok(Some(window)) => {
                    let points = window.len;
                    // Equal pieces, so that no worker gets a sliver.
                    let n = window.sums(points).div_ceil(PIECE_SUMS).max(1);
                    let index = plan.windows.len();
                    let cut = |k: u64| (points as u64 * k / n) as usize;
                    plan.pieces
                        .extend((0..n).map(|k| (index, cut(k)..cut(k + 1))));
                    plan.windows.push(window);
                }
                Ok(None) => {}
                Err(e) => {
                    plan.failed = Some(e);
                    break;
                }
            }
        }
        BuildTimes::lap(&mut times.other_ns, &mut last);
        Ok(plan)
    }

    /// The window of one group of segments, or `None` when it lies in the source's padding.
    fn plan_window(
        &self,
        paths: Vec<Pending>,
        filter: ChipFilter,
        times: &mut BuildTimes,
        last: &mut Instant,
    ) -> Result<Option<Window>, SceneError> {
        let index = paths[0].key.0;
        let LinkWave::Continuous(c) = &self.links[index].wave else {
            unreachable!("grouped links are continuous");
        };
        let kernel = Arc::clone(&paths[0].kernel);
        let log2_up = kernel.log2_up();
        let shift = 32 - log2_up;
        let lo = paths.iter().map(|p| p.w0).min().unwrap_or_default();
        let hi = paths.iter().map(|p| p.w1).max().unwrap_or_default();
        // z cells, with the Farrow taps and one cell of margin on each side.
        let m_lo = (lo >> shift) - FARROW_BEFORE as i128 - 1;
        let m_hi = (hi >> shift) + FARROW_AFTER as i128 + 1;
        let m_lo = i64::try_from(m_lo).map_err(|_| SceneError::CoordinateRange)?;
        let z_len =
            usize::try_from(m_hi - i128::from(m_lo)).map_err(|_| SceneError::CoordinateRange)?;
        // Review fix: reject an oversized window before allocating or reading it.
        if z_len > MAX_WINDOW_LEN as usize {
            return Err(SceneError::WindowTooLong {
                index,
                points: z_len as u64,
            });
        }
        let (first, end) = kernel.source_span(m_lo, z_len);
        if c.spec.timeline.all_zero(first, end) {
            return Ok(None);
        }
        BuildTimes::lap(&mut times.other_ns, last);
        let samples = {
            let mut src = c
                .spec
                .source
                .0
                .lock()
                .map_err(|_| ContinuousError::Source("source lock poisoned".to_owned()))?;
            kernel.read_window(&c.spec.timeline, src.as_mut(), m_lo, z_len)?
        };
        let chips = match filter {
            ChipFilter::Device => kernel.pack_chips(&samples, m_lo, z_len),
            ChipFilter::Host => None,
        };
        BuildTimes::lap(&mut times.stage1_ns, last);
        let origin = i128::from(m_lo) << shift;
        // The registers the work list will hold. A coordinate out of range is an error
        // when the window is assembled, so then the points do not matter.
        let sparse = chips.is_none() && self.is_sparse(&c.spec, log2_up);
        let readers = sparse.then(|| {
            paths
                .iter()
                .map(|p| {
                    let start = p.coord.start - origin;
                    let registers = coord_registers(start, &p.coord.variation, p.len)?;
                    Ok(registers.to_poly(p.len)?)
                })
                .collect::<Result<Vec<DelayPoly>, SceneError>>()
                .ok()
        });
        // Every chip is ±1 or, before the first and after the last, 0.
        let bound = kernel.chip_tables().map(|t| t.bound(c.spec.scale));
        Ok(Some(Window {
            chips,
            len: z_len,
            bound,
            readers: readers.flatten(),
            kernel,
            samples,
            scale: c.spec.scale,
            m_lo,
            origin,
            paths,
        }))
    }

    /// Whether stage 2 leaves enough of a window's points unread to skip them: only for
    /// chips (contracts §5.6), whose windows have many points per output sample.
    fn is_sparse(&self, c: &ContinuousSpec, log2_up: u32) -> bool {
        let points = (u128::from(c.rate.num()) << log2_up) * u128::from(self.rate.den());
        let outputs = u128::from(self.rate.num()) * u128::from(c.rate.den());
        c.chips.is_some() && points >= outputs * u128::from(SPARSE_SPACING)
    }

    /// Joins the filtered pieces (one result per piece, in order) into the block's window
    /// arena and builds the work list.
    pub(crate) fn assemble(
        &self,
        inputs: &BlockInputs,
        plan: &WindowPlan,
        pieces: Vec<Result<FilteredChunk, SceneError>>,
        times: &mut BuildTimes,
    ) -> Result<(BlockWorkList, BlockLog), SceneError> {
        let mut last = Instant::now();
        let mut arena = SourceWindowArena::default();
        arena
            .samples
            .reserve_exact(pieces.iter().flatten().map(|p| p.len).sum::<usize>());
        let mut prepared = PreparedWindows::new();
        let mut pieces = pieces.into_iter();
        for (index, w) in plan.windows.iter().enumerate() {
            let window = if let Some(chips) = &w.chips {
                let len = u32::try_from(w.len).map_err(|_| SceneError::CoordinateRange)?;
                let tables = w.kernel.chip_tables().expect("a kernel of chips");
                let window = ChipWindow {
                    scale: w.scale,
                    chips: chips.chips,
                    newest: chips.newest,
                    branch: chips.branch,
                    ..ChipWindow::default()
                };
                arena.push_chips(len, tables, window, &chips.words)?
            } else {
                let n = plan.pieces.iter().filter(|(i, _)| *i == index).count();
                let parts = pieces.by_ref().take(n).collect::<Result<Vec<_>, _>>()?;
                let points: Vec<_> = parts
                    .iter()
                    .map(|p| WindowPart {
                        len: p.len,
                        points: &p.points,
                        runs: p.runs.as_deref(),
                    })
                    .collect();
                // The bound of a source of chips is the same whoever filters it, so every
                // backend proves the same headroom (contracts §2).
                let peak = w
                    .bound
                    .unwrap_or_else(|| parts.iter().map(|p| p.peak).fold(0.0, f64::max));
                arena.push_parts(w.kernel.log2_up(), &points, peak)?
            };
            let peak = f64::from(arena.headers[window as usize].peak);
            for p in &w.paths {
                let local = p.w0 - w.origin;
                if !(0..i128::from(MAX_COORD_BITS)).contains(&local) {
                    return Err(SceneError::CoordinateRange);
                }
                prepared.insert(
                    p.key,
                    PreparedPath {
                        window,
                        origin: w.origin,
                        peak_env: FARROW_LEBESGUE * peak * (1.0 + FARROW_ROUNDING_SLACK),
                    },
                );
            }
        }
        BuildTimes::lap(&mut times.arena_ns, &mut last);
        if let Some(e) = &plan.failed {
            return Err(e.clone());
        }
        let fits = core::mem::take(&mut *plan.fits.lock().unwrap());
        let out = self.assemble_paths(inputs, fits, arena, &prepared);
        BuildTimes::lap(&mut times.other_ns, &mut last);
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A coordinate that starts at `start` and advances `step` (Q32.32) per sample, with a
    /// little curvature.
    fn reader(start: f64, step: f64, len: u64) -> DelayPoly {
        DelayPoly::from_f64_differences([start, step, step * 1e-5, 0.0], len).unwrap()
    }

    #[test]
    fn runs_hold_exactly_the_points_the_kernel_reads() {
        const UP: u32 = 6;
        // One, two overlapping and two separate readers; slow and fast coordinates.
        let cases = [
            vec![reader(3.2, 0.25575, 900)],
            vec![reader(3.2, 0.25575, 900), reader(3.21, 0.25575, 900)],
            vec![reader(1.0, 0.25575, 300), reader(150.4, 0.2, 400)],
            vec![reader(5.0, 0.01, 700)],
            vec![reader(5.0, 1.7, 100), reader(6.0, 0.25, 1)],
        ];
        for readers in cases {
            let len = 260 << UP;
            let mut read = vec![false; len];
            for poly in &readers {
                for n in 0..poly.block_len() {
                    let m = ((poly.eval(n).unwrap().to_bits() << UP) >> 32) as usize;
                    read[m - 2..m + 4].fill(true);
                }
            }
            assert!(read.contains(&true) && read.contains(&false));
            for pieces in [1, 2, 5, 37] {
                let mut seen = vec![false; len];
                for p in 0..pieces {
                    let range = len * p / pieces..len * (p + 1) / pieces;
                    let runs = read_runs(&readers, UP, &range).unwrap();
                    let mut end = 0;
                    for &(a, b) in &runs {
                        assert!(a < b && b <= range.len() && (a > end || end == 0));
                        seen[range.start + a..range.start + b].fill(true);
                        end = b;
                    }
                }
                assert!(seen == read, "{pieces} pieces");
            }
        }
    }

    #[test]
    fn a_dear_link_is_fitted_alone() {
        const N: u64 = FIT_BATCH_NS;
        let cut = |costs: &[u64]| {
            batches(costs.iter().copied())
                .into_iter()
                .map(|r| (r.start, r.end))
                .collect::<Vec<_>>()
        };
        assert_eq!(cut(&[]), [(0, 0)]);
        assert_eq!(cut(&[0, 0, 0]), [(0, 3)]);
        assert_eq!(cut(&[N / 2, N / 2, 1]), [(0, 2), (2, 3)]);
        assert_eq!(cut(&[1, 3 * N, 1, 1]), [(0, 1), (1, 2), (2, 4)]);
        assert_eq!(cut(&[2 * N, 2 * N]), [(0, 1), (1, 2)]);
    }

    #[test]
    fn a_grid_cell_is_fitted_once_and_a_failure_is_not_kept() {
        let memo = CellMemo::default();
        let fits = std::cell::Cell::new(0);
        let cell = |first: u64, len: u64, fail: bool| {
            memo.get(SampleIndex::new(first), len, || {
                fits.set(fits.get() + 1);
                if fail {
                    Err(FitError::DelayRange { samples: 0.0 })
                } else {
                    Ok(CellRays::default())
                }
            })
            .is_ok()
        };
        assert!(cell(0, 2048, false) && cell(0, 2048, false));
        assert_eq!(fits.get(), 1);
        assert!(!cell(2048, 2048, true));
        assert!(cell(2048, 2048, false) && cell(2048, 2048, false));
        assert_eq!(fits.get(), 3);
        // The final cell of a run is shorter.
        assert!(cell(2048, 100, false) && cell(0, 2048, false));
        assert_eq!(fits.get(), 5);
    }
}
