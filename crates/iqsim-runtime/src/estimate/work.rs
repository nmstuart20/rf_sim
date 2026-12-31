//! What one block of a stream costs, in counts that do not depend on the machine.

use std::cell::Cell;

use iqsim_worklist::{
    BlockWorkList, EMISSION_CONTINUOUS, EMISSION_CW, EMISSION_PULSE_TRAIN, WINDOW_CHIPS,
};

use crate::scene::BlockLog;

thread_local! {
    /// Evaluations of the exact model, posts sampled, posts searched and posts sampled
    /// without terrain, for direct and reflected rays.
    static FITS: Cell<[[u64; 4]; 2]> = const { Cell::new([[0; 4]; 2]) };
}

fn count(ray: usize, unit: usize, n: u64) {
    let mut all = FITS.get();
    all[ray][unit] = all[ray][unit].wrapping_add(n);
    FITS.set(all);
}

/// Counts one evaluation of a ray's exact model on this thread.
pub(crate) fn count_solve(reflected: bool) {
    count(usize::from(reflected), 0, 1);
}

/// Counts the ground posts that one survey samples along a ray, to see whether it is clear,
/// and those around which it searches for a reflecting facet.
/// Without terrain, a sample is on the smooth Earth and costs less.
pub(crate) fn count_posts(reflected: bool, terrain: bool, sampled: u64, searched: u64) {
    count(usize::from(reflected), if terrain { 1 } else { 3 }, sampled);
    count(usize::from(reflected), 2, searched);
}

/// The work of one ray of one link in one block (or in several).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RayWork {
    /// Evaluations of the exact model of the link's geometry.
    pub solves: u64,
    /// Ground posts that propagation surveys sample along the ray.
    pub posts: u64,
    /// The same on a smooth Earth, without terrain.
    pub smooth: u64,
    /// Ground posts around which they search for a reflecting facet.
    pub searched: u64,
    /// Stage 1 of sampled sources: sums of one tap into one point.
    pub taps: u64,
    /// Points of those windows, and of windows of chips that only a worker can filter.
    pub points: u64,
    /// Stage 1 of chips on a worker: sums of eight chips into one point.
    pub chip_sums: u64,
    /// Points of the windows of chips a GPU can filter itself.
    pub chip_points: u64,
    /// Path segments.
    pub paths: u64,
    /// Path-samples of CW emitters.
    pub cw: u64,
    /// Path-samples of sampled sources, and of chips that only a worker can filter.
    pub sampled: u64,
    /// Path-samples of windows of chips a GPU can filter itself.
    pub chips: u64,
    /// Sums of eight chips a GPU does for those path-samples.
    pub chip_groups: u64,
    /// Pulses.
    pub pulses: u64,
    /// Path-samples of pulses, within their extents.
    pub pulse_samples: u64,
    /// Bytes of the work list that a GPU receives.
    pub upload: u64,
}

impl RayWork {
    pub(crate) fn add(&mut self, o: &Self) {
        self.solves += o.solves;
        self.posts += o.posts;
        self.smooth += o.smooth;
        self.searched += o.searched;
        self.taps += o.taps;
        self.points += o.points;
        self.chip_sums += o.chip_sums;
        self.chip_points += o.chip_points;
        self.paths += o.paths;
        self.cw += o.cw;
        self.sampled += o.sampled;
        self.chips += o.chips;
        self.chip_groups += o.chip_groups;
        self.pulses += o.pulses;
        self.pulse_samples += o.pulse_samples;
        self.upload += o.upload;
    }
}

/// The work of one link: its direct and its reflected ray.
pub type LinkWork = [RayWork; 2];

/// The work of one stream in one block: one entry per link.
pub type BlockWork = Vec<LinkWork>;

/// Runs `f` and returns what it counted on this thread.
pub(crate) fn fits_of<T>(f: impl FnOnce() -> T) -> (T, LinkWork) {
    let before = FITS.get();
    let out = f();
    let after = FITS.get();
    let work = core::array::from_fn(|ray| RayWork {
        solves: after[ray][0].wrapping_sub(before[ray][0]),
        posts: after[ray][1].wrapping_sub(before[ray][1]),
        searched: after[ray][2].wrapping_sub(before[ray][2]),
        smooth: after[ray][3].wrapping_sub(before[ray][3]),
        ..RayWork::default()
    });
    (out, work)
}

/// Adds what a work list built for a GPU shows.
pub(crate) fn add_list(work: &mut BlockWork, w: &BlockWorkList, log: &BlockLog) {
    for (seg, &reflected) in w.paths.iter().zip(&log.reflected_segments) {
        let ray = &mut work[seg.coord_source as usize][usize::from(reflected)];
        let len = u64::from(seg.len);
        ray.paths += 1;
        ray.upload += size_of_val(seg) as u64;
        match seg.emission.kind {
            EMISSION_CW => ray.cw += len,
            EMISSION_CONTINUOUS => {
                let window = w.continuous[seg.emission.index as usize].window;
                let header = &w.windows.headers[window as usize];
                if header.form == WINDOW_CHIPS {
                    let chips = &w.windows.chips[header.first as usize];
                    let groups = w.windows.kernels[chips.kernel as usize].groups() as u64;
                    ray.chips += len;
                    ray.chip_groups += 6 * len * groups;
                } else {
                    ray.sampled += len;
                }
            }
            EMISSION_PULSE_TRAIN => {
                let train = &w.trains[seg.emission.index as usize];
                ray.pulses += u64::from(train.pulse_count);
                ray.upload += u64::from(train.pulse_count) * size_of_val(&w.pulses[0]) as u64;
                ray.pulse_samples += crate::dry_run::pulse_samples(w, seg.emission.index, len);
            }
            _ => {}
        }
    }
}
