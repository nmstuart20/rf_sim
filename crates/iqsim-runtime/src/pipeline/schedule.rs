//! Bounded block scheduling, admission, pacing and delivery (contracts §4).
//! One credit follows a block across *all* queues, including the reorder
//! buffer, until required delivery. Dropping the credit sender cancels the
//! producer. Each stage owns its input receiver so failure propagates upstream.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{
    Arc, Condvar, Mutex, MutexGuard,
    mpsc::{self, SyncSender, sync_channel},
};
use std::thread;
use std::time::{Duration, Instant};

use iqsim_behavior::{Admission, Command};
use iqsim_core::TruthTime;
use iqsim_receiver::Samples;
use iqsim_render::{Backend, CpuBackend};
use serde::Serialize;

use super::{
    DeviceSet, Pipeline, PipelineResult, PipelineStatus, Renderer, RunError, RunPlan, compute,
    finalize,
};

/// A consumer block. Only stream indices and IQ leave the render pipeline.
#[derive(Debug)]
pub struct OutputBlock {
    /// Zero-based block number on the configured output grid.
    pub number: u64,
    /// Stream indices in plan order and their output-rate samples.
    pub streams: Vec<(usize, Samples)>,
}

/// Required delivery runs on a dedicated worker. Return success only after
/// delivery, including any required acknowledgement. Respect the absolute
/// deadline even if the scheduler has already timed out and disconnected.
pub trait RequiredSink: Send + 'static {
    /// The result of closing this sink.
    type Output: Send + 'static;
    /// Deliver one complete block.
    fn deliver(&mut self, block: &OutputBlock, deadline: Option<Instant>) -> Result<(), RunError>;
    /// Deadline allowance for closing the sink. Defaults to the block timeout.
    fn finish_timeout(&self, block_timeout: Duration) -> Duration {
        block_timeout
    }
    /// Finalize the stream, including any required end-of-stream acknowledgement.
    fn finish(self, deadline: Option<Instant>) -> Result<Self::Output, RunError>;
}

// Only one request is outstanding. A block has a timed acknowledgement,
// and an explicit end request returns the finalized sink's result.
struct Delivery<T> {
    requests: SyncSender<(Option<Arc<OutputBlock>>, Option<Instant>)>,
    replies: mpsc::Receiver<(Instant, Result<Option<T>, RunError>)>,
}

impl<T: Send + 'static> Delivery<T> {
    fn start(mut sink: impl RequiredSink<Output = T>) -> Result<Self, RunError> {
        let (deliver, input) = sync_channel::<(Option<Arc<OutputBlock>>, Option<Instant>)>(1);
        let (ack, replies) = sync_channel(1);
        // This thread owns its resources. A stuck OS write cannot make an
        // expired deadline block the caller in a scoped-thread join.
        thread::Builder::new()
            .name("required-output".into())
            .spawn(move || {
                while let Ok((block, deadline)) = input.recv() {
                    let Some(block) = block else {
                        let result = sink.finish(deadline);
                        let _ = ack.send((Instant::now(), result.map(Some)));
                        break;
                    };
                    let result = sink.deliver(&block, deadline);
                    let failed = result.is_err();
                    if ack.send((Instant::now(), result.map(|()| None))).is_err() || failed {
                        break;
                    }
                }
            })
            .map_err(|e| RunError::Io(e.to_string()))?;
        Ok(Self {
            requests: deliver,
            replies,
        })
    }

    fn send(
        &self,
        number: u64,
        block: Option<Arc<OutputBlock>>,
        deadline: Option<Instant>,
    ) -> Result<(Instant, Option<T>), RunError> {
        let expired = || RunError::DeliveryTimeout {
            block: number,
            late: deadline.map_or(Duration::ZERO, |d| d.elapsed()),
        };
        if deadline.is_some_and(|d| Instant::now() >= d) {
            return Err(expired());
        }
        self.requests
            .send((block, deadline))
            .map_err(|_| disconnected())?;
        let (at, reply) = match deadline {
            None => self.replies.recv().map_err(|_| disconnected())?,
            Some(d) => self
                .replies
                .recv_timeout(d.saturating_duration_since(Instant::now()))
                .map_err(|e| match e {
                    mpsc::RecvTimeoutError::Timeout => expired(),
                    mpsc::RecvTimeoutError::Disconnected => disconnected(),
                })?,
        };
        if deadline.is_some_and(|d| at > d) {
            return Err(expired());
        }
        Ok((at, reply?))
    }
}

/// Sole release authority. A hardware implementation can return no wall
/// origin and wait for device backpressure in `release`.
pub trait Pacer {
    /// Arm a timed source after kernel and sink setup, before starting the grid.
    fn arm(&mut self) -> Result<(), RunError> {
        Ok(())
    }
    /// Start the output grid. Return the absolute deadline for block zero
    /// when using wall deadlines.
    fn start(&mut self, buffer: Duration) -> Option<Instant>;
    /// Wait until this block may enter the required sink.
    fn release(&mut self, block: u64, deadline: Option<Instant>) -> Result<(), RunError>;
}

/// Offline execution and verified replay.
pub struct Unpaced;
impl Pacer for Unpaced {
    fn start(&mut self, _: Duration) -> Option<Instant> {
        None
    }
    fn release(&mut self, _: u64, _: Option<Instant>) -> Result<(), RunError> {
        Ok(())
    }
}

/// Hardware pacing (contracts §27): the radios' sample clocks set the pace. There is
/// no wall origin and no deadline; the required sink's sends block while the radios'
/// buffers are full, and a radio that runs dry reports an underflow, which the sink
/// turns into an error. Never mixed with [`WallClock`].
pub struct DevicePaced;
impl Pacer for DevicePaced {
    fn start(&mut self, _: Duration) -> Option<Instant> {
        None
    }
    fn release(&mut self, _: u64, _: Option<Instant>) -> Result<(), RunError> {
        Ok(())
    }
}

/// Monotonic wall-clock release. Every deadline is relative to one epoch.
pub struct WallClock;
impl Pacer for WallClock {
    fn start(&mut self, buffer: Duration) -> Option<Instant> {
        Some(Instant::now() + buffer)
    }
    fn release(&mut self, _: u64, deadline: Option<Instant>) -> Result<(), RunError> {
        let deadline = deadline.expect("wall-clock epoch");
        while let Some(wait) = deadline.checked_duration_since(Instant::now()) {
            thread::sleep(wait);
        }
        Ok(())
    }
}

/// Per-block measurements. All wall-clock quantities are nanoseconds.
#[derive(Debug, Default, Serialize)]
pub struct BlockMetrics {
    /// Block number.
    pub block: u64,
    /// Exclusive boundary when the snapshot left the actor, ps.
    pub commit_boundary_ps: i64,
    /// Behavior and reservation.
    pub behavior_ns: u64,
    /// Geometry fitting and work-list construction.
    pub geometry_ns: u64,
    /// CPU rendering including global checked i64 reduction.
    pub render_ns: u64,
    /// Stateless receiver processing or antenna-port conversion.
    pub receiver_ns: u64,
    /// Ordered history handoff and finalization.
    pub ordered_ns: u64,
    /// Required sink delivery including worker handoff.
    pub delivery_ns: u64,
    /// Time from readiness to scheduled release, absent offline.
    pub render_margin_ns: Option<u64>,
    /// Time left until the required delivery deadline, absent offline.
    pub delivery_margin_ns: Option<u64>,
    /// Snapshots of jobs waiting for geometry, work lists waiting to render,
    /// completions awaiting ordered processing, and blocks awaiting release.
    pub queue_depths: [usize; 4],
}

/// Operator-only diagnostics, excluded from the truth and manifest hashes.
#[derive(Debug, Serialize)]
pub struct Telemetry {
    /// Total latency budget in ps.
    pub latency_budget_ps: i64,
    /// Clock skew and filter lookahead charged against that budget in ps.
    pub lookahead_ps: i64,
    /// Global in-flight limit across the pipeline.
    pub capacity_blocks: usize,
    /// Number of full or disconnected optional preview sends.
    pub preview_drops: u64,
    /// Preview blocks the PUB sockets refused at their high-water mark (per-subscriber
    /// drops inside ZMQ are not observable).
    pub preview_publisher_drops: u64,
    /// Wall-clock time to admit each command, including waiting for the actor.
    pub admission_ns: Vec<u64>,
    /// Time holding the commit mutex for each operator lock hold, which covers
    /// one or more queued requests and one journal sync. Excludes speculative
    /// preparation, lock contention, duty-cap waits and transport delivery.
    pub admission_lock_ns: Vec<u64>,
    /// Journal syncs performed for operator requests (one per lock hold that
    /// appended records), excluding the final sync at sealing.
    pub journal_syncs: u64,
    /// Requested-to-effective command delay in ps, in ingress order.
    pub command_delay_ps: Vec<u64>,
    /// Per-block measurements, in output order.
    pub blocks: Vec<BlockMetrics>,
}

pub(super) fn ns(d: Duration) -> u64 {
    d.as_nanos().try_into().unwrap_or(u64::MAX)
}

// Convert only at the wall-clock boundary. Round the cumulative time up
// once, so fractional-ns block periods never accumulate rounding drift.
fn wall(ps: u128) -> Duration {
    Duration::from_nanos(ps.div_ceil(1000) as u64)
}

pub(super) struct Trace {
    deadline: Option<Instant>,
    last: Instant,
    late: Option<&'static str>,
    metrics: BlockMetrics,
}

impl Trace {
    pub(super) fn new(deadline: Option<Instant>) -> Self {
        Self {
            deadline,
            last: Instant::now(),
            late: None,
            metrics: BlockMetrics::default(),
        }
    }

    fn end(&mut self, stage: &'static str) -> u64 {
        let now = Instant::now();
        if self.deadline.is_some_and(|d| now >= d) {
            self.late.get_or_insert(stage);
        }
        let elapsed = now - self.last;
        self.last = now;
        ns(elapsed)
    }

    fn geometry(&mut self) {
        self.metrics.geometry_ns += self.end("geometry/work list");
    }
    pub(super) fn render(&mut self) {
        self.metrics.render_ns += self.end("render/reduction");
    }
    pub(super) fn receiver(&mut self) {
        self.metrics.receiver_ns += self.end("receiver/port");
    }
}

/// A single-use concurrent run. Admission locks only the commit actor, never
/// a blocking channel, a render worker, the pacer or a sink.
pub struct Scheduler<'p> {
    pub(super) actor: Mutex<Pipeline<'p>>,
    pub(super) admissions: Mutex<Vec<u64>>,
    threads: usize,
    started: std::sync::atomic::AtomicBool,
    pub(super) pending: AtomicUsize,
    pub(super) admitted: Condvar,
    /// End and duration of the latest operator lock hold, for the admission
    /// duty cap (contracts §7).
    pub(super) last_hold: Mutex<Option<(Instant, Duration)>>,
}

fn disconnected() -> RunError {
    RunError::Io("pipeline worker disconnected before completing its block".into())
}

impl<'p> Scheduler<'p> {
    /// Prepare the scenario and its bounded worker pool configuration.
    pub fn new(plan: &'p RunPlan, threads: usize) -> Result<Self, RunError> {
        if !(1..=256).contains(&threads) {
            return Err(RunError::Resolve(crate::ResolveError(
                "expected 1 to 256 workers".into(),
            )));
        }
        Ok(Self {
            actor: Mutex::new(Pipeline::new(plan)?),
            admissions: Mutex::new(Vec::new()),
            threads,
            started: false.into(),
            pending: AtomicUsize::new(0),
            admitted: Condvar::new(),
            last_hold: Mutex::new(None),
        })
    }

    // Mutex acquisition alone does not guarantee that an already waiting
    // admission beats a producer reacquiring the lock for the next block.
    pub(super) fn before_advance(&self) -> MutexGuard<'_, Pipeline<'p>> {
        self.admitted
            .wait_while(self.actor.lock().unwrap(), |_| {
                self.pending.load(Ordering::SeqCst) != 0
            })
            .unwrap()
    }

    /// Atomically number and insert a command before the next reservation.
    pub fn admit(&self, requested: TruthTime, command: Command) -> Result<Admission, RunError> {
        let start = Instant::now();
        self.pending.fetch_add(1, Ordering::SeqCst);
        let mut actor = self.actor.lock().unwrap();
        let result = actor.admit(requested, command);
        if result.is_ok() {
            self.admissions.lock().unwrap().push(ns(start.elapsed()));
        }
        if self.pending.fetch_sub(1, Ordering::SeqCst) == 1 {
            self.admitted.notify_one();
        }
        result
    }

    /// Observe committed truth time separately from ordered sample progress.
    pub fn status(&self) -> PipelineStatus {
        self.actor.lock().unwrap().status()
    }

    /// Finish a successfully completed run.
    pub fn finish(self) -> PipelineResult {
        self.actor.into_inner().unwrap().finish()
    }

    /// Run once. Preview is an independent bounded queue and may lose any
    /// block. A required delivery error aborts the run without a successful EOS.
    pub fn run<S: RequiredSink>(
        &self,
        pacer: &mut dyn Pacer,
        sink: S,
        preview: Option<SyncSender<Arc<OutputBlock>>>,
    ) -> Result<(S::Output, Telemetry), RunError> {
        // Short chunks skip empty regions of sparse pulse trains.
        self.run_with_backend(
            pacer,
            sink,
            preview,
            &CpuBackend::new(1).with_chunk_len(256),
        )
    }

    /// Use the given synchronous backend on each worker, one complete path sum per call.
    pub fn run_with_backend<S: RequiredSink>(
        &self,
        pacer: &mut dyn Pacer,
        sink: S,
        preview: Option<SyncSender<Arc<OutputBlock>>>,
        backend: &(dyn Backend + Sync),
    ) -> Result<(S::Output, Telemetry), RunError> {
        self.run_inner(pacer, sink, preview, Renderer::Backend(backend))
    }

    /// Render on several devices (contracts §24): each stream as its assignment in
    /// `devices` says, raw partition sums reduced exactly on the host, and one
    /// finalization per block on the host or the designated device, in channel order.
    /// The in-flight window is limited to `devices.max_inflight`.
    pub fn run_with_devices<S: RequiredSink>(
        &self,
        pacer: &mut dyn Pacer,
        sink: S,
        preview: Option<SyncSender<Arc<OutputBlock>>>,
        devices: &DeviceSet,
    ) -> Result<(S::Output, Telemetry), RunError> {
        self.run_inner(pacer, sink, preview, Renderer::Devices(devices))
    }

    fn run_inner<S: RequiredSink>(
        &self,
        pacer: &mut dyn Pacer,
        sink: S,
        preview: Option<SyncSender<Arc<OutputBlock>>>,
        renderer: Renderer<'_>,
    ) -> Result<(S::Output, Telemetry), RunError> {
        if self.started.swap(true, Ordering::Relaxed) {
            return Err(RunError::Io("scheduler already started".into()));
        }
        let mut actor = self.before_advance();
        let plan = actor.plan;
        let total = actor.nblocks;
        let block_ps = plan.resolved.block_ps;
        let buffer_ps = actor.budget_ps - actor.lookahead_ps;
        // Cap allocation for very short blocks. The time bound always wins.
        let mut depth = (buffer_ps / block_ps).min(4096).min(total as i64) as usize;
        if let Renderer::Devices(set) = renderer {
            // Resident device sums live until their ordered finalization: keep the
            // window within every device's memory (contracts §24.4).
            depth = depth.min(set.max_inflight.max(1));
        }
        let mut telemetry = Telemetry {
            capacity_blocks: depth,
            latency_budget_ps: actor.budget_ps,
            lookahead_ps: actor.lookahead_ps,
            preview_drops: 0,
            preview_publisher_drops: 0,
            admission_ns: Vec::new(),
            admission_lock_ns: Vec::new(),
            journal_syncs: 0,
            command_delay_ps: Vec::new(),
            blocks: Vec::new(),
        };
        // Reserve block zero before using its initial geometry to prepare tables.
        let mut first = Trace::new(None);
        let first_job = actor.reserve_block()?;
        first.metrics.commit_boundary_ps = actor.boundary.c().as_ps();
        first.metrics.behavior_ns = first.end("behavior");
        let renderers = std::mem::take(&mut actor.renderers);
        let mut owners = std::mem::take(&mut actor.owners);
        let progress = Arc::clone(&actor.progress);
        drop(actor);

        super::prepare_tables(plan, &renderers)?;

        let timeout = wall(plan.resolved.delivery_timeout_ps as u128);
        let finalize_timeout = sink.finish_timeout(timeout);
        let delivery = Delivery::start(sink)?;

        let (credits, returned) = sync_channel(depth);
        let (jobs, requests) =
            sync_channel::<(u64, Trace, Result<super::Job<'_>, RunError>)>(depth);

        let (done, completions) = sync_channel(depth);
        let (ready, output) = sync_channel(depth);
        let queues = [const { AtomicUsize::new(0) }; 4];
        pacer.arm()?;
        let epoch = pacer.start(wall(buffer_ps as u128));
        let release = |b: u64| epoch.map(|t| t + wall(u128::from(b) * block_ps as u128));
        let queues = &queues;
        let renderers = &renderers;
        let result = thread::scope(|scope| -> Result<_, RunError> {
            // Keep large IQ-file windows bounded by the number of workers too.
            let (work, lists) = sync_channel(self.threads.min(depth));
            scope.spawn(move || {
                for (b, mut trace, job) in requests {
                    queues[0].fetch_sub(1, Ordering::Relaxed);
                    trace.end("geometry queue");
                    let built = job.and_then(|j| super::build(renderers, b, j));
                    trace.geometry();
                    let failed = built.is_err();
                    queues[1].fetch_add(1, Ordering::Relaxed);
                    if work.send((b, trace, built)).is_err() || failed {
                        break;
                    }
                }
            });
            let lists = Arc::new(Mutex::new(lists));
            for _ in 0..self.threads.min(depth) {
                let done = done.clone();
                let lists = Arc::clone(&lists);
                scope.spawn(move || {
                    loop {
                        let next = lists.lock().unwrap().recv();
                        let Ok((b, mut trace, job)) = next else { break };
                        queues[1].fetch_sub(1, Ordering::Relaxed);
                        trace.end("render queue");
                        let computed = job
                            .and_then(|job| compute(plan, renderers, renderer, b, job, &mut trace));
                        queues[2].fetch_add(1, Ordering::Relaxed);
                        if done.send((b, trace, computed)).is_err() {
                            break;
                        }
                    }
                });
            }
            drop(lists);
            drop(done);
            scope.spawn(move || {
                first.deadline = release(0);
                first.last = Instant::now();
                queues[0].fetch_add(1, Ordering::Relaxed);
                if jobs.send((0, first, Ok(first_job))).is_err() {
                    return;
                }
                for b in 1..total {
                    if b >= depth as u64 && returned.recv().is_err() {
                        break;
                    }
                    let mut trace = Trace::new(release(b));
                    trace.metrics.block = b;
                    let job = {
                        let mut actor = self.before_advance();
                        if b >= actor.nblocks {
                            break;
                        }
                        let job = actor.reserve_block();
                        trace.metrics.commit_boundary_ps = actor.boundary.c().as_ps();
                        job
                    };
                    trace.metrics.behavior_ns = trace.end("behavior");
                    let failed = job.is_err();
                    queues[0].fetch_add(1, Ordering::Relaxed);
                    if jobs.send((b, trace, job)).is_err() || failed {
                        break;
                    }
                }
            });
            let owners = &mut owners;
            let progress = &progress;
            scope.spawn(move || {
                let mut waiting = BTreeMap::new();
                let mut next = 0;
                for (b, trace, result) in completions {
                    waiting.insert(b, (trace, result));
                    while let Some((mut trace, result)) = waiting.remove(&next) {
                        queues[2].fetch_sub(1, Ordering::Relaxed);
                        trace.end("ordered queue");
                        let devices = match renderer {
                            Renderer::Devices(set) => Some((set, plan)),
                            Renderer::Backend(_) => None,
                        };
                        let samples =
                            result.and_then(|computed| finalize(owners, next, computed, devices));
                        let failed = samples.is_err();
                        if !failed {
                            progress.lock().unwrap().rendered = next + 1;
                        }
                        trace.metrics.ordered_ns = trace.end("ordered receiver");
                        queues[3].fetch_add(1, Ordering::Relaxed);
                        if ready.send((trace, samples)).is_err() || failed {
                            return;
                        }
                        next += 1;
                    }
                }
            });

            // Drop both ends on early return, before the scope joins workers.
            let (credits, output) = (credits, output);
            for b in 0..total {
                let Ok((mut trace, streams)) = output.recv() else {
                    if self.actor.lock().unwrap().nblocks == b {
                        break;
                    }
                    return Err(disconnected());
                };
                queues[3].fetch_sub(1, Ordering::Relaxed);
                let block = Arc::new(OutputBlock {
                    number: b,
                    streams: streams?,
                });
                if let Some(stage) = trace.late {
                    return Err(RunError::Underrun {
                        block: b,
                        stage,
                        late: trace.last - trace.deadline.unwrap(),
                    });
                }
                trace.metrics.render_margin_ns = trace.deadline.map(|d| ns(d - trace.last));
                pacer.release(b, trace.deadline)?;
                let deadline = trace.deadline.map(|d| d + timeout);
                let start = Instant::now();
                let (at, _) = delivery.send(b, Some(Arc::clone(&block)), deadline)?;
                trace.metrics.delivery_ns = ns(at - start);
                trace.metrics.delivery_margin_ns = deadline.map(|d| ns(d - at));
                if let Some(tx) = &preview
                    && tx.try_send(block).is_err()
                {
                    telemetry.preview_drops += 1;
                }
                trace.metrics.queue_depths =
                    std::array::from_fn(|i| queues[i].load(Ordering::Relaxed));
                {
                    let mut progress = progress.lock().unwrap();
                    progress.delivered = b + 1;
                    progress.render_margin_ns = trace.metrics.render_margin_ns;
                    progress.delivery_margin_ns = trace.metrics.delivery_margin_ns;
                }
                telemetry.blocks.push(trace.metrics);
                let _ = credits.send(());
            }
            let (_, result) = delivery.send(
                telemetry.blocks.len() as u64,
                None,
                epoch.map(|_| Instant::now() + finalize_timeout),
            )?;
            Ok(result.expect("final acknowledgement"))
        })?;
        let mut actor = self.actor.lock().unwrap();
        actor.owners = owners;
        telemetry.command_delay_ps = actor
            .engine
            .truth()
            .admissions
            .iter()
            .map(|a| a.effective.as_ps().abs_diff(a.requested.as_ps()))
            .collect();
        telemetry.admission_ns = self.admissions.lock().unwrap().clone();
        Ok((result, telemetry))
    }
}
