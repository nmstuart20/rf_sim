//! Resampling kernels ahead of a paced run (contracts §19.2).
//!
//! Building a kernel takes tens of milliseconds, and an aircraft in a banked turn needs new
//! ones for every satellite several times a second: longer than a block may wait. So the
//! kernels of the first [`START_PS`] are built before pacing starts, and a thread of its
//! own stays up to [`LEAD_PS`] ahead of the delivered blocks. A kernel depends only on its
//! key, so this never changes a sample. A block that needs a kernel nobody foresaw builds
//! it, as every block of an offline run does.

use std::collections::BTreeSet;
use std::ops::Range;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use super::{Progress, Render, in_parallel};
use crate::scene::SceneBuilder;

/// Simulated time prepared before pacing starts, ps.
const START_PS: i64 = 2_000_000_000_000;
/// How far the thread stays ahead of delivery, ps.
const LEAD_PS: i64 = 10_000_000_000_000;
/// Simulated time looked at in one step, ps.
const STEP_PS: i64 = 100_000_000_000;
/// How often the thread looks whether the run has moved on.
const POLL: Duration = Duration::from_millis(20);

/// The kernels that the streams' own links need as their paths move.
pub(super) struct Ahead<'a, 'p> {
    /// The streams' builders, each with its links that use kernels.
    links: Vec<(&'a SceneBuilder<'p>, usize)>,
    /// Blocks per step.
    step: u64,
    block_ps: i64,
    total: u64,
}

impl<'a, 'p> Ahead<'a, 'p> {
    /// For a run of `total` blocks of `block_ps` each.
    pub(super) fn new(renderers: &'a [Option<Render<'p>>], block_ps: i64, total: u64) -> Self {
        let links = renderers
            .iter()
            .flatten()
            .map(|r| &r.builder)
            .flat_map(|b| (0..b.link_count()).map(move |i| (b, i)))
            .filter(|(b, i)| b.kernel_family(*i).is_some())
            .collect();
        Self {
            links,
            step: (STEP_PS / block_ps).max(1) as u64,
            block_ps,
            total,
        }
    }

    fn blocks(&self, ps: i64) -> u64 {
        (ps / self.block_ps).max(1) as u64
    }

    /// Builds the kernels of the run's start on `threads` threads. Returns the first block
    /// it did not look at.
    pub(super) fn start(&self, threads: usize) -> u64 {
        let end = self.blocks(START_PS).min(self.total);
        let found = Mutex::new(BTreeSet::new());
        in_parallel(threads, &self.links, |&(builder, link)| {
            let family = builder.kernel_family(link).expect("a link with kernels");
            let mut from = 0;
            while from < end {
                let to = (from + self.step).min(end);
                let offsets = builder.coming_kernels(link, from..to);
                let mut found = found.lock().unwrap();
                found.extend(offsets.into_iter().map(|offset| (family, offset)));
                from = to;
            }
        });
        let found: Vec<_> = found.into_inner().unwrap().into_iter().collect();
        in_parallel(threads, &found, |&(family, offset)| {
            let owner = |(b, i): &&(&SceneBuilder<'p>, usize)| b.kernel_family(*i) == Some(family);
            let (builder, link) = self.links.iter().find(owner).expect("a link's family");
            builder.warm_kernel(*link, offset);
        });
        end
    }

    /// Stays ahead of the run from block `from` until its end or `stop`.
    pub(super) fn follow(&self, mut from: u64, progress: &Mutex<Progress>, stop: &AtomicBool) {
        let lead = self.blocks(LEAD_PS);
        while from < self.total && !self.links.is_empty() {
            while from > progress.lock().unwrap().delivered.saturating_add(lead) {
                if stop.load(Ordering::Relaxed) {
                    return;
                }
                std::thread::sleep(POLL);
            }
            let to = (from + self.step).min(self.total);
            self.prepare(from..to, stop);
            if stop.load(Ordering::Relaxed) {
                return;
            }
            from = to;
        }
    }

    /// Builds the missing kernels of the blocks `range`.
    fn prepare(&self, range: Range<u64>, stop: &AtomicBool) {
        for (builder, link) in &self.links {
            for offset in builder.coming_kernels(*link, range.clone()) {
                if stop.load(Ordering::Relaxed) {
                    return;
                }
                builder.warm_kernel(*link, offset);
            }
        }
    }
}

/// Ends [`Ahead::follow`] when the run ends, however it does.
pub(super) struct StopAhead<'a>(pub(super) &'a AtomicBool);

impl Drop for StopAhead<'_> {
    fn drop(&mut self) {
        self.0.store(true, Ordering::Relaxed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::RunPlan;
    use crate::pipeline::Pipeline;

    /// In a turn at 60° of bank the kernels are there before the blocks need them, both at
    /// the start and from the thread. Without it the blocks build many.
    #[test]
    fn kernels_are_ready_before_the_blocks_of_a_turn() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let text = std::fs::read_to_string(root.join("examples/gnss_static.toml")).unwrap();
        let site = text.lines().find(|l| l.starts_with("position = ")).unwrap();
        // The example's paths are relative to it.
        let examples = format!("{}/examples/", root.display());
        let text = text
            .replace(
                site,
                "position = { lat = 40.0, lon = -105.25, alt = \"4000 m HAE\" }\n\
                 trajectory = { kind = \"maneuvers\", heading = \"80 deg\", speed = \"150 m/s\", \
                 maneuvers = [{ kind = \"turn\", bank = \"60 deg\", direction = \"left\", by = \"360 deg\" }] }",
            )
            .replace("[gnss]\n", "[gnss]\nsatellites = [\"G06\", \"G17\"]\n")
            .replace("\"100 ms\"", "\"6 s\"")
            .replace("\"../library\"", &format!("\"{examples}../library\""))
            .replace("\"gnss/", &format!("\"{examples}gnss/"));
        let name = format!("iqsim-kernels-{}.toml", std::process::id());
        let file = std::env::temp_dir().join(name);
        std::fs::write(&file, text).unwrap();
        let resolved = crate::load_scenario(&file);
        std::fs::remove_file(&file).unwrap();
        let plan = RunPlan::new(resolved.unwrap().resolved).unwrap();
        let stop = AtomicBool::new(false);
        for ready in [false, true] {
            let mut p = Pipeline::new(&plan).unwrap();
            p.reserve_block().unwrap();
            let builder = &p.renderers[0].as_ref().unwrap().builder;
            let ahead = Ahead::new(&p.renderers, plan.resolved.block_ps, p.nblocks);
            // Kernels that the blocks of a span had to build themselves.
            let late = |blocks: Range<u64>| {
                let before = builder.kernel_count();
                for b in blocks.step_by(13) {
                    builder.build_block(b).unwrap();
                }
                builder.kernel_count() - before
            };
            if ready {
                let next = ahead.start(4);
                assert_eq!(next, 2000);
                assert_eq!(late(0..next), 0);
                // All of the rest lies within the lead.
                ahead.follow(next, &p.progress, &stop);
                assert_eq!(late(next..p.nblocks), 0);
            } else {
                let late = late(0..p.nblocks);
                assert!(late > 5, "{late}");
            }
        }
    }

    /// The thread waits while it is far enough ahead, and ends when the run does.
    #[test]
    fn the_thread_ends_with_the_run() {
        let ahead = Ahead {
            links: Vec::new(),
            step: 100,
            block_ps: 1_000_000_000,
            total: u64::MAX,
        };
        assert_eq!(ahead.blocks(LEAD_PS), 10_000);
        let stop = AtomicBool::new(false);
        drop(StopAhead(&stop));
        assert!(stop.load(Ordering::Relaxed));
        ahead.follow(1_000_000, &Mutex::default(), &stop);
    }
}
