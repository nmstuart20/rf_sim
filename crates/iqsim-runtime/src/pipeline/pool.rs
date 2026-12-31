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
//! **Block order.** A link's terrain caches and grid-cell memo see the blocks in order: a
//! link is fitted for a block only when its fit for the block before it is done
//! ([`FitOrder`]). Different links may be at different blocks (prompt 30b). Sources see
//! blocks in order: a block reads them only when every stream of the block before it has.
//!
//! **Errors.** Results are kept by block, stream, link and piece, never by completion.
//! The reported failure is the one that a serial run would meet first: the lowest block,
//! then a build failure of the lowest stream, then its render failure.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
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

/// Lets the links of one scene be fitted for several blocks at once, each link in block
/// order. A block takes a ticket when it starts, and a batch of links is ready when each
/// of them has been fitted for every earlier ticket. A failed fit counts as done, so that
/// no later block waits for it.
struct FitOrder<T> {
    /// Tickets given out.
    tickets: u64,
    /// By link, how many tickets it has been fitted for.
    done: Vec<u64>,
    /// Batches that are not ready: ticket, links and what to run.
    waiting: Vec<(u64, Range<usize>, T)>,
}

impl<T> FitOrder<T> {
    fn new(links: usize) -> Self {
        Self {
            tickets: 0,
            done: vec![0; links],
            waiting: Vec::new(),
        }
    }

    /// Takes the next ticket for `batches`, which together hold every link, and returns
    /// those that are ready.
    fn start(&mut self, batches: impl Iterator<Item = (Range<usize>, T)>) -> Vec<T> {
        let ticket = self.tickets;
        self.tickets += 1;
        self.waiting
            .extend(batches.map(|(links, task)| (ticket, links, task)));
        self.ready()
    }

    /// Records that `links` have been fitted for their next ticket, and returns the batches
    /// that waited for it.
    fn finish(&mut self, links: Range<usize>) -> Vec<T> {
        self.done[links].iter_mut().for_each(|d| *d += 1);
        self.ready()
    }

    fn ready(&mut self) -> Vec<T> {
        let done = &self.done;
        self.waiting
            .extract_if(.., |(ticket, links, _)| {
                done[links.clone()].iter().all(|d| d == ticket)
            })
            .map(|(_, _, task)| task)
            .collect()
    }
}

/// The fit order of one scene of one stream. An operator command replaces the scene, and
/// the new one has caches of its own, so it has an order of its own as well.
type SceneOrder<'p> = Arc<Mutex<FitOrder<Task<'p>>>>;

/// The scene of a stream after operator commands, or `None` for the run's own.
type Revision<'p> = Option<Arc<SceneBuilder<'p>>>;

/// One stream of a block in progress.
struct StreamFlight<'p> {
    /// Stream index in the plan.
    index: usize,
    revision: Revision<'p>,
    inputs: BlockInputs,
    order: SceneOrder<'p>,
    links: Mutex<Slots<Links>>,
    /// The fitted links, until the stream may read its sources.
    fitted: Mutex<Option<Vec<LinkBuild>>>,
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
    /// Streams that have not read their sources yet.
    unread: AtomicUsize,
    results: Mutex<Slots<Result<ComputedStream, Failure>>>,
}

enum Task<'p> {
    /// Fits a batch of links: stream position, batch number, links.
    Fit(Arc<Flight<'p>>, usize, usize, Range<usize>),
    /// Groups a stream's windows and reads its sources: stream position.
    Read(Arc<Flight<'p>>, usize),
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
    /// A worker is starting a block. Blocks start one at a time, in order.
    starting: bool,
    /// The block whose streams may read their sources, and the reads of later blocks.
    read_next: u64,
    reads: BTreeMap<(u64, usize), Task<'p>>,
    /// Later blocks that have nothing left to read.
    read_early: BTreeSet<u64>,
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
    /// By stream, the scene of its latest block (`None`: the run's own) and its fit order.
    orders: Mutex<BTreeMap<usize, (Revision<'p>, SceneOrder<'p>)>>,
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
            orders: Mutex::default(),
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
                Next::Task(Task::Read(f, s)) => self.read(&f, s),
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
            if !s.starting
                && s.active < self.limit
                && let Some(block) = s.submitted.pop_front()
            {
                s.starting = true;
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

    fn push(&self, tasks: impl IntoIterator<Item = Task<'p>>) {
        let mut s = self.state.lock().unwrap();
        for task in tasks {
            let (Task::Fit(f, ..) | Task::Read(f, ..) | Task::Filter(f, ..)) = &task;
            let b = f.b;
            let n = s.tasks_so_far;
            s.tasks_so_far += 1;
            s.tasks.insert((b, n), task);
            self.wake.notify_one();
        }
    }

    /// The fit order of `revision` of stream `index`.
    fn order_of(&self, index: usize, revision: &Revision<'p>, links: usize) -> SceneOrder<'p> {
        let same = |known: &Revision<'p>| match (known, revision) {
            (Some(a), Some(b)) => Arc::ptr_eq(a, b),
            (None, None) => true,
            _ => false,
        };
        let mut orders = self.orders.lock().unwrap();
        match orders.get(&index) {
            Some((known, order)) if same(known) => Arc::clone(order),
            _ => {
                let order = Arc::new(Mutex::new(FitOrder::new(links)));
                orders.insert(index, (revision.clone(), Arc::clone(&order)));
                order
            }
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
                self.started();
                self.block_read(b);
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
                        let count = mine.last().map_or(0, |r| r.end);
                        let order = self.order_of(index, &revision, count);
                        batches.extend(mine.into_iter().enumerate().map(|(i, r)| (at, i, r)));
                        Some(StreamFlight {
                            index,
                            revision,
                            inputs,
                            order,
                            links,
                            fitted: Mutex::new(None),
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
        for (at, stream) in flight.streams.iter().enumerate() {
            let Some(stream) = stream else { continue };
            let mine = batches.iter().filter(|(s, _, _)| *s == at);
            let ready = stream
                .order
                .lock()
                .unwrap()
                .start(mine.map(|(_, i, links)| {
                    let task = Task::Fit(Arc::clone(&flight), at, *i, links.clone());
                    (links.clone(), task)
                }));
            self.push(ready);
        }
        self.started();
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
        for i in links.clone() {
            out.push(builder.prepare_link(&stream.inputs, i, &mut times));
            if out.last().is_some_and(Result::is_err) {
                break; // A serial run stops here too.
            }
        }
        f.trace.lock().unwrap().built(&times);
        let all = stream.links.lock().unwrap().put(batch, out);
        // The next block may fit these links now, also after a failure.
        let next = stream.order.lock().unwrap().finish(links);
        self.push(next);
        let Some(all) = all else { return };
        match all.into_iter().flatten().collect::<Result<Vec<_>, _>>() {
            Err(e) => {
                self.stream_read(f);
                self.stream_done(f, at, Err(Failure::Build(e)));
            }
            Ok(links) => {
                *stream.fitted.lock().unwrap() = Some(links);
                let mut s = self.state.lock().unwrap();
                if s.read_next == f.b {
                    drop(s);
                    self.read(f, at);
                } else {
                    s.reads.insert((f.b, at), Task::Read(Arc::clone(f), at));
                }
            }
        }
    }

    /// Reads the sources of a stream whose links are fitted, and starts its stage 1.
    fn read(&self, f: &Arc<Flight<'p>>, at: usize) {
        let stream = f.streams[at].as_ref().expect("started stream");
        let links = stream.fitted.lock().unwrap().take().expect("fitted links");
        let mut times = BuildTimes::default();
        let filter = self.renderer.chip_filter(stream.index);
        let plan = self.builder(stream).plan_windows(links, filter, &mut times);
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
            self.push((1..n).map(|p| Task::Filter(Arc::clone(f), at, p)));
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

    /// A stream needs its sources no more. After the last one, the next block may read.
    fn stream_read(&self, f: &Flight<'p>) {
        if f.unread.fetch_sub(1, Ordering::AcqRel) == 1 {
            self.block_read(f.b);
        }
    }

    fn block_read(&self, b: u64) {
        let ready = {
            let mut s = self.state.lock().unwrap();
            // A block whose streams all failed is done before the block before it has
            // read. Nothing of it reads, so the order holds.
            s.read_early.insert(b);
            loop {
                let next = s.read_next;
                if !s.read_early.remove(&next) {
                    break;
                }
                s.read_next = next + 1;
            }
            let after = (s.read_next + 1, 0);
            let later = s.reads.split_off(&after);
            std::mem::replace(&mut s.reads, later)
        };
        self.push(ready.into_values());
    }

    /// The next block may start.
    fn started(&self) {
        self.state.lock().unwrap().starting = false;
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

    #[test]
    fn each_link_is_fitted_in_block_order_and_links_do_not_wait_for_each_other() {
        // Three links; the second block cuts them into other batches.
        let mut order = FitOrder::new(3);
        assert_eq!(
            order.start([(0..1, "a0"), (1..3, "a12")].into_iter()),
            ["a0", "a12"]
        );
        assert!(
            order
                .start([(0..2, "b01"), (2..3, "b2")].into_iter())
                .is_empty()
        );
        assert!(
            order
                .start([(0..1, "c0"), (1..3, "c12")].into_iter())
                .is_empty()
        );
        assert!(order.finish(0..1).is_empty()); // b01 also needs link 1.
        assert_eq!(order.finish(1..3), ["b01", "b2"]);
        assert_eq!(order.finish(0..2), ["c0"]); // Link 2 is still at block b.
        assert_eq!(order.finish(2..3), ["c12"]);
        assert!(order.waiting.is_empty());
    }

    #[test]
    fn a_scene_without_links_never_waits() {
        let mut order = FitOrder::new(0);
        assert_eq!(order.start([(0..0, 1)].into_iter()), [1]);
        assert_eq!(order.start([(0..0, 2)].into_iter()), [2]);
    }
}
