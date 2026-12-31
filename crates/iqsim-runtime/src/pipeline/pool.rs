//! The workers that build, render and finalize a run's blocks (contracts §19.2).
//!
//! `--threads` workers live as long as the run and share one list of ready work. A free
//! worker takes, in this order: the ordered receiver stage of the next block, the oldest
//! block's ready task, or a newly submitted block. With one worker, everything is serial.
//!
//! A block's streams progress on their own through fits, stage 1, assembly, render and
//! receiver ([`crate::scene`] has the build stages). The last worker to finish one stage of
//! a stream carries on with the next, so a small stream is a single task.
//!
//! **Block order.** Terrain caches, grid-cell memos and sources see blocks in order: a
//! block is started only when every stream of the block before it has finished its fits
//! and source reads.
//!
//! **Errors.** Results are kept by block, stream, link and piece, never by completion.
//! The reported failure is the one that a serial run would meet first: the lowest block,
//! then a build failure of the lowest stream, then its render failure.

use std::collections::{BTreeMap, VecDeque};
use std::ops::Range;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::SyncSender;
use std::sync::{Arc, Condvar, Mutex, OnceLock};

use iqsim_receiver::Samples;

use super::schedule::Trace;
use super::{
    Computed, ComputedStream, Job, Owner, Progress, Render, Renderer, RunError, RunPlan,
    compute_stream, finalize,
};
use crate::scene::{
    BlockInputs, BuildTimes, FilteredChunk, LinkBuild, SceneBuilder, SceneError, WindowPlan,
};

/// A finished block: its measurements and output samples.
pub(super) type Finished = (Trace, Result<Vec<(usize, Samples)>, RunError>);

/// Results of a stage's tasks, by task number, and how many are still missing.
struct Slots<T> {
    missing: usize,
    results: Vec<Option<T>>,
}

impl<T> Slots<T> {
    fn new(n: usize) -> Self {
        Self {
            missing: n,
            results: (0..n).map(|_| None).collect(),
        }
    }

    /// Stores result `i`. The last one gets every result, in task order.
    fn put(&mut self, i: usize, value: T) -> Option<Vec<T>> {
        self.results[i] = Some(value);
        self.missing -= 1;
        (self.missing == 0).then(|| self.results.drain(..).flatten().collect())
    }
}

type Links = Vec<Result<LinkBuild, SceneError>>;

/// One stream of a block in progress.
struct StreamFlight<'p> {
    /// Stream index in the plan.
    index: usize,
    /// The scene revision after operator commands, or the run's own.
    revision: Option<Arc<SceneBuilder<'p>>>,
    inputs: BlockInputs,
    links: Mutex<Slots<Links>>,
    windows: OnceLock<WindowPlan>,
    pieces: Mutex<Slots<Result<FilteredChunk, SceneError>>>,
}

enum Failure {
    Build(SceneError),
    Compute(RunError),
}

/// One block in progress.
struct Flight<'p> {
    b: u64,
    trace: Mutex<Trace>,
    /// The streams whose pulses could be selected, by position in the job.
    streams: Vec<Option<StreamFlight<'p>>>,
    /// Streams that still fit links or read sources.
    unread: AtomicUsize,
    results: Mutex<Slots<Result<ComputedStream, Failure>>>,
}

enum Task<'p> {
    /// Fits a batch of links: stream position, batch number, links.
    Fit(Arc<Flight<'p>>, usize, usize, Range<usize>),
    /// Filters a piece of a window: stream position, piece.
    Filter(Arc<Flight<'p>>, usize, usize),
}

type Submitted<'p> = (u64, Trace, Result<Job<'p>, RunError>);

#[derive(Default)]
struct State<'p> {
    submitted: VecDeque<Submitted<'p>>,
    /// No more blocks will be submitted.
    closed: bool,
    /// The run ends now, finished or not.
    stopped: bool,
    /// A block is fitting links or reading sources.
    reading: bool,
    /// Blocks between their start and their last stream.
    active: usize,
    /// Ready tasks by block, then in the order they became ready.
    tasks: BTreeMap<(u64, u64), Task<'p>>,
    tasks_so_far: u64,
    done: BTreeMap<u64, (Trace, Result<Computed, RunError>)>,
    /// The next block of the ordered stage, and whether a worker is in it.
    next: u64,
    ordering: bool,
}

enum Next<'p> {
    Order(u64, Trace, Result<Computed, RunError>),
    Task(Task<'p>),
    Start(Submitted<'p>),
}

/// The run's shared work (module docs).
pub(super) struct Pool<'a, 'p> {
    plan: &'p RunPlan,
    renderers: &'a [Option<Render<'p>>],
    renderer: Renderer<'a>,
    /// Most blocks in progress at once, which bounds the memory of their windows.
    limit: usize,
    /// The queue depths of [`super::BlockMetrics::queue_depths`].
    depths: &'a [AtomicUsize; 4],
    progress: Arc<Mutex<Progress>>,
    owners: Mutex<Vec<Option<Owner>>>,
    state: Mutex<State<'p>>,
    wake: Condvar,
}

/// Stops the pool when dropped, so that no worker waits for a run that has ended.
pub(super) struct StopOnDrop<'x, 'a, 'p>(pub(super) &'x Pool<'a, 'p>);

impl Drop for StopOnDrop<'_, '_, '_> {
    fn drop(&mut self) {
        self.0.stop();
    }
}

/// Declares, when dropped, that no more blocks follow.
pub(super) struct CloseOnDrop<'x, 'a, 'p>(pub(super) &'x Pool<'a, 'p>);

impl Drop for CloseOnDrop<'_, '_, '_> {
    fn drop(&mut self) {
        self.0
            .state
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .closed = true;
        self.0.wake.notify_all();
    }
}

impl<'a, 'p> Pool<'a, 'p> {
    pub(super) fn new(
        plan: &'p RunPlan,
        renderers: &'a [Option<Render<'p>>],
        renderer: Renderer<'a>,
        owners: Vec<Option<Owner>>,
        progress: Arc<Mutex<Progress>>,
        limit: usize,
        depths: &'a [AtomicUsize; 4],
    ) -> Self {
        Self {
            plan,
            renderers,
            renderer,
            limit,
            depths,
            progress,
            owners: Mutex::new(owners),
            state: Mutex::default(),
            wake: Condvar::new(),
        }
    }

    pub(super) fn into_owners(self) -> Vec<Option<Owner>> {
        self.owners.into_inner().unwrap()
    }

    /// Hands over the next block. Returns whether the run still wants blocks. It never
    /// waits: the credits of the scheduler bound the queue.
    pub(super) fn submit(&self, b: u64, trace: Trace, job: Result<Job<'p>, RunError>) -> bool {
        let mut s = self.state.lock().unwrap();
        if s.stopped {
            return false;
        }
        self.depths[0].fetch_add(1, Ordering::Relaxed);
        s.submitted.push_back((b, trace, job));
        self.wake.notify_one();
        true
    }

    fn stop(&self) {
        // Also reached while a panicking worker unwinds.
        self.state.lock().unwrap_or_else(|e| e.into_inner()).stopped = true;
        self.wake.notify_all();
    }

    /// Works until the run is complete or stopped. Finished blocks go to `ready` in block
    /// order.
    pub(super) fn work(&self, ready: SyncSender<Finished>) {
        struct OnPanic<'x, 'a, 'p>(&'x Pool<'a, 'p>);
        impl Drop for OnPanic<'_, '_, '_> {
            fn drop(&mut self) {
                if std::thread::panicking() {
                    self.0.stop();
                }
            }
        }
        let _guard = OnPanic(self);
        while let Some(next) = self.next() {
            match next {
                Next::Order(b, trace, result) => self.order(b, trace, result, &ready),
                Next::Task(Task::Fit(f, s, batch, links)) => self.fit(&f, s, batch, links),
                Next::Task(Task::Filter(f, s, piece)) => self.filter(&f, s, piece),
                Next::Start((b, trace, job)) => self.start(b, trace, job),
            }
        }
    }

    fn next(&self) -> Option<Next<'p>> {
        let mut s = self.state.lock().unwrap();
        loop {
            if s.stopped {
                return None;
            }
            let b = s.next;
            if !s.ordering
                && let Some((trace, result)) = s.done.remove(&b)
            {
                s.ordering = true;
                self.depths[2].fetch_sub(1, Ordering::Relaxed);
                return Some(Next::Order(b, trace, result));
            }
            if let Some((_, task)) = s.tasks.pop_first() {
                return Some(Next::Task(task));
            }
            if !s.reading
                && s.active < self.limit
                && let Some(block) = s.submitted.pop_front()
            {
                s.reading = true;
                s.active += 1;
                self.depths[0].fetch_sub(1, Ordering::Relaxed);
                self.depths[1].fetch_add(1, Ordering::Relaxed);
                return Some(Next::Start(block));
            }
            if s.closed
                && s.submitted.is_empty()
                && s.active == 0
                && s.done.is_empty()
                && !s.ordering
            {
                self.wake.notify_all();
                return None;
            }
            s = self.wake.wait(s).unwrap();
        }
    }

    fn push(&self, b: u64, tasks: impl Iterator<Item = Task<'p>>) {
        let mut s = self.state.lock().unwrap();
        for task in tasks {
            let n = s.tasks_so_far;
            s.tasks_so_far += 1;
            s.tasks.insert((b, n), task);
            self.wake.notify_one();
        }
    }

    fn builder<'x>(&'x self, s: &'x StreamFlight<'p>) -> &'x SceneBuilder<'p> {
        match &s.revision {
            Some(builder) => builder,
            None => {
                &self.renderers[s.index]
                    .as_ref()
                    .expect("active stream")
                    .builder
            }
        }
    }

    fn start(&self, b: u64, mut trace: Trace, job: Result<Job<'p>, RunError>) {
        trace.end("geometry queue");
        let job = match job {
            Ok(job) if !job.is_empty() => job,
            other => {
                self.read_done();
                self.block_done(b, trace, other.map(|_| Vec::new()));
                return;
            }
        };
        let n = job.len();
        let mut failed = Vec::new();
        let mut batches = Vec::new();
        let mut times = BuildTimes::default();
        let streams = job
            .into_iter()
            .enumerate()
            .map(|(at, (index, emissions, revision))| {
                let own = &self.renderers[index]
                    .as_ref()
                    .expect("active stream")
                    .builder;
                let builder = revision.as_deref().unwrap_or(own);
                match builder.begin(b, &emissions, &mut times) {
                    Ok(inputs) => {
                        let mine = builder.link_batches();
                        let links = Mutex::new(Slots::new(mine.len()));
                        batches.extend(mine.into_iter().enumerate().map(|(i, r)| (at, i, r)));
                        Some(StreamFlight {
                            index,
                            revision,
                            inputs,
                            links,
                            windows: OnceLock::new(),
                            pieces: Mutex::new(Slots::new(0)),
                        })
                    }
                    Err(e) => {
                        failed.push((at, e));
                        None
                    }
                }
            })
            .collect();
        trace.built(&times);
        let flight = Arc::new(Flight {
            b,
            trace: Mutex::new(trace),
            streams,
            unread: AtomicUsize::new(n),
            results: Mutex::new(Slots::new(n)),
        });
        self.push(
            b,
            batches
                .into_iter()
                .map(|(at, i, links)| Task::Fit(Arc::clone(&flight), at, i, links)),
        );
        for (at, e) in failed {
            self.stream_read(&flight);
            self.stream_done(&flight, at, Err(Failure::Build(e)));
        }
    }

    fn fit(&self, f: &Arc<Flight<'p>>, at: usize, batch: usize, links: Range<usize>) {
        let stream = f.streams[at].as_ref().expect("started stream");
        let builder = self.builder(stream);
        let mut times = BuildTimes::default();
        let mut out = Links::with_capacity(links.len());
        for i in links {
            out.push(builder.prepare_link(&stream.inputs, i, &mut times));
            if out.last().is_some_and(Result::is_err) {
                break; // A serial run stops here too.
            }
        }
        let all = stream.links.lock().unwrap().put(batch, out);
        let Some(all) = all else {
            f.trace.lock().unwrap().built(&times);
            return;
        };
        let plan = all
            .into_iter()
            .flatten()
            .collect::<Result<Vec<_>, _>>()
            .and_then(|links| builder.plan_windows(links, &mut times));
        self.stream_read(f);
        f.trace.lock().unwrap().built(&times);
        let plan = match plan {
            Ok(plan) => stream.windows.get_or_init(|| plan),
            Err(e) => return self.stream_done(f, at, Err(Failure::Build(e))),
        };
        let n = plan.pieces();
        if n == 0 {
            return self.complete(f, at, Vec::new());
        }
        *stream.pieces.lock().unwrap() = Slots::new(n);
        if n > 1 {
            self.push(f.b, (1..n).map(|p| Task::Filter(Arc::clone(f), at, p)));
        }
        self.filter(f, at, 0);
    }

    fn filter(&self, f: &Arc<Flight<'p>>, at: usize, piece: usize) {
        let stream = f.streams[at].as_ref().expect("started stream");
        let plan = stream.windows.get().expect("planned windows");
        let mut times = BuildTimes::default();
        let out = plan.filter(piece, &mut times);
        f.trace.lock().unwrap().built(&times);
        let all = stream.pieces.lock().unwrap().put(piece, out);
        if let Some(all) = all {
            self.complete(f, at, all);
        }
    }

    /// Assembles the stream's work list, renders it and runs its receiver stages.
    fn complete(&self, f: &Flight<'p>, at: usize, pieces: Vec<Result<FilteredChunk, SceneError>>) {
        let stream = f.streams[at].as_ref().expect("started stream");
        let plan = stream.windows.get().expect("planned windows");
        let mut times = BuildTimes::default();
        let built = self
            .builder(stream)
            .assemble(&stream.inputs, plan, pieces, &mut times);
        f.trace.lock().unwrap().built(&times);
        let result = built.map_err(Failure::Build).and_then(|(work, log)| {
            compute_stream(
                self.plan,
                self.renderers,
                self.renderer,
                f.b,
                (stream.index, work, log),
                &f.trace,
            )
            .map_err(Failure::Compute)
        });
        self.stream_done(f, at, result);
    }

    /// A stream needs its caches and sources no more. After the last one, the next block
    /// may start.
    fn stream_read(&self, f: &Flight<'p>) {
        if f.unread.fetch_sub(1, Ordering::AcqRel) == 1 {
            self.read_done();
        }
    }

    fn read_done(&self) {
        self.state.lock().unwrap().reading = false;
        self.wake.notify_one();
    }

    fn stream_done(&self, f: &Flight<'p>, at: usize, result: Result<ComputedStream, Failure>) {
        let all = f.results.lock().unwrap().put(at, result);
        let Some(all) = all else { return };
        // A serial run builds every stream before it renders one.
        let mut computed = Computed::with_capacity(all.len());
        let mut compute_error = None;
        let mut build_error = None;
        for r in all {
            match r {
                Ok(stream) => computed.push(stream),
                Err(Failure::Build(e)) => {
                    build_error.get_or_insert(e);
                }
                Err(Failure::Compute(e)) => {
                    compute_error.get_or_insert(e);
                }
            }
        }
        let result = match (build_error, compute_error) {
            (Some(e), _) => Err(RunError::Scene(e)),
            (None, Some(e)) => Err(e),
            (None, None) => Ok(computed),
        };
        let trace = std::mem::replace(&mut *f.trace.lock().unwrap(), Trace::new(None));
        self.block_done(f.b, trace, result);
    }

    fn block_done(&self, b: u64, mut trace: Trace, result: Result<Computed, RunError>) {
        trace.restart();
        self.depths[1].fetch_sub(1, Ordering::Relaxed);
        self.depths[2].fetch_add(1, Ordering::Relaxed);
        let mut s = self.state.lock().unwrap();
        s.active -= 1;
        s.done.insert(b, (trace, result));
        // One worker for the ordered stage, one for the block that may start now.
        self.wake.notify_one();
        self.wake.notify_one();
    }

    fn order(
        &self,
        b: u64,
        mut trace: Trace,
        result: Result<Computed, RunError>,
        ready: &SyncSender<Finished>,
    ) {
        trace.end("ordered queue");
        let devices = match self.renderer {
            Renderer::Devices(set) => Some((set, self.plan)),
            Renderer::Backend(_) => None,
        };
        let samples = result
            .and_then(|computed| finalize(&mut self.owners.lock().unwrap(), b, computed, devices));
        let failed = samples.is_err();
        if !failed {
            self.progress.lock().unwrap().rendered = b + 1;
        }
        trace.metrics.ordered_ns = trace.end("ordered receiver");
        self.depths[3].fetch_add(1, Ordering::Relaxed);
        if ready.send((trace, samples)).is_err() || failed {
            return self.stop();
        }
        let mut s = self.state.lock().unwrap();
        s.next = b + 1;
        s.ordering = false;
        // The next block may be waiting, or this one was the last.
        self.wake.notify_all();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slots_give_results_in_task_order_to_the_last_task_only() {
        let mut slots = Slots::new(3);
        assert_eq!(slots.put(2, "c"), None);
        assert_eq!(slots.put(0, "a"), None);
        assert_eq!(slots.put(1, "b"), Some(vec!["a", "b", "c"]));
    }
}
