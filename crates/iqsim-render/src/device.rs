//! Render devices, emitter partitions and the exact host reduction (contracts §24).
//!
//! A [`RenderDevice`] is anything that turns a block work list into raw i64 I/Q sums:
//! the CPU backend ([`CpuDevice`]) or a GPU (the CUDA backend implements this trait).
//! Every device produces the same sums bit for bit, so where a channel is rendered can
//! never change its output.
//!
//! A channel's [`Assignment`] says which devices render it and where its complete sum
//! is finalized:
//!
//! - **One part (a complete channel).** The owning device renders every path. With
//!   [`Finalizer::Device`] naming the owner, the raw sums stay resident there and the
//!   owner finalizes them (only sc16/cf32 leaves a GPU).
//! - **Several parts (emitter partitions).** [`split_work`] divides the paths among the
//!   parts, keeping every path of one emission together. Each part returns raw i64 I/Q
//!   with no noise, receiver effect, clipping or output conversion. [`reduce_exact`]
//!   adds them on the host with checked i64 adds, and the complete sum is finalized
//!   exactly once, on the host or on one designated device.
//!
//! The headroom proof (contracts §2) bounds the sum of every subset of a block's paths,
//! so no partial sum and no reduction can overflow when the full sum cannot; integer
//! addition makes the result independent of the split and of the order.

use std::any::Any;
use std::collections::BTreeMap;
use std::fmt;
use std::sync::Arc;

use iqsim_core::{ClockMap, SampleIndex};
use iqsim_receiver::{
    ChainError, ChannelOutput, OutputFormat, PortConverter, PortError, ReceiverChannelState,
    ReceiverFront, Samples,
};
use iqsim_worklist::BlockWorkList;

use crate::{Backend, CpuBackend, RenderError};

/// Most bytes of stage-1 kernel tables that a GPU keeps between blocks (contracts §24.3).
/// The least recently used leave first. The memory plan sets this much aside when a
/// source of chips is rendered there.
pub const KERNEL_CACHE_BYTES: u64 = 128 << 20;

/// What kind of processor a device is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum DeviceKind {
    /// The CPU backend (host memory, no PCIe transfer).
    Cpu,
    /// A GPU behind a PCIe link.
    Gpu,
}

impl DeviceKind {
    /// `cpu` or `gpu`.
    pub fn name(self) -> &'static str {
        match self {
            Self::Cpu => "cpu",
            Self::Gpu => "gpu",
        }
    }
}

/// A device's identity and the properties the partitioner reads.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeviceDesc {
    /// Selector, unique within a run: `cpu`, `cuda:0`, or `cuda:0/s1` for one stream of
    /// a GPU that several entries share.
    pub id: String,
    /// CPU or GPU.
    pub kind: DeviceKind,
    /// The physical device whose memory and PCIe link this entry shares (`cpu`,
    /// `cuda:0`). Several entries may name one physical device.
    pub physical: String,
    /// One-line description for logs and the manifest.
    pub name: String,
    /// Device memory available for buffers when it was opened, bytes (free memory as
    /// the driver reports it); `None` for host memory.
    pub memory_bytes: Option<u64>,
}

/// Raw i64 I/Q sums held where a device rendered or received them.
pub trait ResidentSums: Send {
    /// Complex samples held.
    fn len(&self) -> usize;
    /// True when no samples are held.
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// Copies the sums to the host, I/Q interleaved (`2·len` values).
    fn download(&self) -> Result<Vec<i64>, RenderError>;
    /// Synchronously overwrites the preallocated buffer for a transfer benchmark.
    fn copy_from_host(&mut self, _src: &[i64]) -> Result<(), RenderError> {
        Err(RenderError::Assignment("in-place upload unavailable"))
    }
    /// Synchronously downloads into a preallocated transfer benchmark buffer.
    fn copy_to_host(&self, _dst: &mut [i64]) -> Result<(), RenderError> {
        Err(RenderError::Assignment("in-place download unavailable"))
    }
    /// The concrete type, so the device that made the sums can use them in place.
    fn as_any(&self) -> &dyn Any;
}

/// Sums in host memory.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct HostSums(pub Vec<i64>);

impl ResidentSums for HostSums {
    fn len(&self) -> usize {
        self.0.len() / 2
    }
    fn download(&self) -> Result<Vec<i64>, RenderError> {
        Ok(self.0.clone())
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// A finalization failure.
#[derive(Clone, Debug, PartialEq)]
pub enum FinalizeError {
    /// The device failed (driver error, or sums from another device).
    Render(RenderError),
    /// The receiver chain rejected the block.
    Chain(ChainError),
    /// The antenna-port conversion rejected the block (an sc16 clip).
    Port(PortError),
}

impl fmt::Display for FinalizeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Render(e) => write!(f, "{e}"),
            Self::Chain(e) => write!(f, "{e}"),
            Self::Port(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for FinalizeError {}

impl From<RenderError> for FinalizeError {
    fn from(e: RenderError) -> Self {
        Self::Render(e)
    }
}
impl From<ChainError> for FinalizeError {
    fn from(e: ChainError) -> Self {
        Self::Chain(e)
    }
}
impl From<PortError> for FinalizeError {
    fn from(e: PortError) -> Self {
        Self::Port(e)
    }
}

/// A device that renders work lists into raw sums and can finalize a complete sum.
pub trait RenderDevice: Send + Sync {
    /// Identity and properties.
    fn desc(&self) -> &DeviceDesc;

    /// Renders every path of `work` into raw sums starting from zero, kept on the
    /// device. Failures are the CPU backend's (contracts §5.2).
    fn render_resident(&self, work: &BlockWorkList) -> Result<Box<dyn ResidentSums>, RenderError>;

    /// Renders `work` into raw sums from zero and returns them on the host: an
    /// emitter partition's result.
    fn render_raw(&self, work: &BlockWorkList) -> Result<Vec<i64>, RenderError> {
        self.render_resident(work)?.download()
    }

    /// Places a complete sum (I/Q interleaved) on this device for finalization.
    fn upload(&self, acc: Vec<i64>) -> Result<Box<dyn ResidentSums>, RenderError>;

    /// Antenna-port conversion of the first `take` samples (contracts §5.5): no
    /// virtual-receiver effect of any kind.
    fn finalize_port(
        &self,
        sums: &dyn ResidentSums,
        take: usize,
        format: OutputFormat,
    ) -> Result<Samples, FinalizeError>;

    /// Runs the receiver stages that keep no state (0–4) on the first `take` samples of a
    /// complete sum, ahead of the ordered stage. Blocks may be prepared concurrently.
    /// What it returns replaces the sums in [`finalize_receiver`](Self::finalize_receiver)
    /// on this device. By default nothing is done ahead and the sums come back as they are.
    fn prepare_receiver(
        &self,
        sums: Box<dyn ResidentSums>,
        take: usize,
        front: &ReceiverFront,
        first: SampleIndex,
        clock: &dyn ClockMap,
    ) -> Result<Box<dyn ResidentSums>, FinalizeError> {
        let _ = (take, front, first, clock);
        Ok(sums)
    }

    /// The virtual-receiver chain on the first `take` samples, continuing `state`'s
    /// history (contracts §5.4). `state` stays the channel's single owner.
    fn finalize_receiver(
        &self,
        sums: &dyn ResidentSums,
        take: usize,
        state: &mut ReceiverChannelState,
        block: u64,
        first: SampleIndex,
        clock: &dyn ClockMap,
    ) -> Result<ChannelOutput, FinalizeError>;
}

/// The CPU backend as a render device. Its sums live in host memory and it
/// finalizes with the CPU receiver chain and port converter.
#[derive(Clone, Debug)]
pub struct CpuDevice {
    backend: CpuBackend,
    desc: DeviceDesc,
}

impl CpuDevice {
    /// The CPU backend `backend`, with id `cpu`.
    pub fn new(backend: CpuBackend) -> Self {
        Self::with_id(backend, "cpu")
    }

    /// The CPU backend with another id (tests use several CPU entries).
    pub fn with_id(backend: CpuBackend, id: &str) -> Self {
        Self {
            backend,
            desc: DeviceDesc {
                id: id.to_owned(),
                kind: DeviceKind::Cpu,
                physical: "cpu".to_owned(),
                name: format!("CPU backend ({id})"),
                memory_bytes: None,
            },
        }
    }
}

/// The host copy of `sums`: borrowed when they are host sums, else downloaded.
fn host_view(sums: &dyn ResidentSums) -> Result<std::borrow::Cow<'_, [i64]>, RenderError> {
    match sums.as_any().downcast_ref::<HostSums>() {
        Some(h) => Ok(std::borrow::Cow::Borrowed(&h.0)),
        None => Ok(std::borrow::Cow::Owned(sums.download()?)),
    }
}

fn components(len: usize) -> Result<usize, RenderError> {
    len.checked_mul(2)
        .filter(|&n| n <= isize::MAX as usize / size_of::<i64>())
        .ok_or(RenderError::AccumulatorLength {
            expected: usize::MAX,
            actual: 0,
        })
}

fn take_slice(acc: &[i64], take: usize) -> Result<&[i64], FinalizeError> {
    let expected = components(take)?;
    acc.get(..expected)
        .ok_or(FinalizeError::Render(RenderError::AccumulatorLength {
            expected,
            actual: acc.len(),
        }))
}

impl RenderDevice for CpuDevice {
    fn desc(&self) -> &DeviceDesc {
        &self.desc
    }

    fn render_resident(&self, work: &BlockWorkList) -> Result<Box<dyn ResidentSums>, RenderError> {
        Ok(Box::new(HostSums(self.render_raw(work)?)))
    }

    fn render_raw(&self, work: &BlockWorkList) -> Result<Vec<i64>, RenderError> {
        let n = usize::try_from(work.len).map_err(|_| RenderError::AccumulatorLength {
            expected: usize::MAX,
            actual: 0,
        })?;
        work.validate().map_err(RenderError::WorkList)?;
        let mut acc = vec![0_i64; components(n)?];
        self.backend.render(work, &mut acc)?;
        Ok(acc)
    }

    fn upload(&self, acc: Vec<i64>) -> Result<Box<dyn ResidentSums>, RenderError> {
        Ok(Box::new(HostSums(acc)))
    }

    fn finalize_port(
        &self,
        sums: &dyn ResidentSums,
        take: usize,
        format: OutputFormat,
    ) -> Result<Samples, FinalizeError> {
        let acc = host_view(sums)?;
        Ok(PortConverter::new(format).convert(take_slice(&acc, take)?)?)
    }

    fn finalize_receiver(
        &self,
        sums: &dyn ResidentSums,
        take: usize,
        state: &mut ReceiverChannelState,
        block: u64,
        first: SampleIndex,
        clock: &dyn ClockMap,
    ) -> Result<ChannelOutput, FinalizeError> {
        let acc = host_view(sums)?;
        Ok(state.process(block, first, take_slice(&acc, take)?, clock)?)
    }
}

/// Where a channel's complete raw sum is finalized.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Finalizer {
    /// On the host, by the CPU receiver chain or port converter.
    Host,
    /// On device `n` (an index into the run's device list).
    Device(usize),
}

/// One part of a channel: a device and its relative share of the paths.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Part {
    /// Index into the run's device list.
    pub device: usize,
    /// Relative share (≥ 1) of the channel's path-samples.
    pub weight: u32,
}

/// Which devices render one channel and where it is finalized.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Assignment {
    /// The parts, in order. One part is a complete channel; more are emitter
    /// partitions.
    pub parts: Vec<Part>,
    /// Where the complete sum is finalized.
    pub finalizer: Finalizer,
}

impl Assignment {
    /// A complete channel on `device`, finalized there.
    pub fn owner(device: usize) -> Self {
        Self {
            parts: vec![Part { device, weight: 1 }],
            finalizer: Finalizer::Device(device),
        }
    }

    /// A complete channel on `device`, finalized on the host.
    pub fn host_finalized(device: usize) -> Self {
        Self {
            parts: vec![Part { device, weight: 1 }],
            finalizer: Finalizer::Host,
        }
    }

    /// Whether the channel's emitters are split over several parts.
    pub fn is_split(&self) -> bool {
        self.parts.len() > 1
    }

    /// Checks the assignment against a device list of `devices` entries.
    pub fn validate(&self, devices: usize) -> Result<(), &'static str> {
        if self.parts.is_empty() {
            return Err("an assignment needs at least one part");
        }
        if self.parts.iter().any(|p| p.device >= devices) {
            return Err("a part names a device that does not exist");
        }
        if self.parts.iter().any(|p| p.weight == 0) {
            return Err("a part has weight 0");
        }
        if let Finalizer::Device(d) = self.finalizer
            && d >= devices
        {
            return Err("the finalizer names a device that does not exist");
        }
        Ok(())
    }
}

/// Splits `work`'s paths into `weights.len()` work lists, every path of one emission
/// in the same list, balancing segment samples in proportion to the weights.
///
/// In first appearance order, each emission goes to the list with the smallest
/// assigned load divided by weight (ties by list index). Paths keep their order.
/// Every list shares the block's arenas and emission tables, so each is valid when
/// `work` is. The split is a pure function of `work` and `weights`.
pub fn split_work(work: &BlockWorkList, weights: &[u32]) -> Vec<BlockWorkList> {
    let n = weights.len().max(1);
    let mut groups = BTreeMap::new();
    let mut order = Vec::new();
    for p in &work.paths {
        let key = (p.emission.kind, p.emission.index);
        *groups.entry(key).or_insert_with(|| {
            order.push(key);
            0_u64
        }) += u64::from(p.len);
    }
    let weight = |i: usize| u128::from(weights.get(i).copied().unwrap_or(1).max(1));
    let mut load = vec![0_u64; n];
    let mut owner: BTreeMap<(u32, u32), usize> = BTreeMap::new();
    for key in order {
        // Minimize load / weight, compared exactly by cross-multiplication.
        let best = (0..n)
            .min_by(|&a, &b| {
                let la = u128::from(load[a]) * weight(b);
                let lb = u128::from(load[b]) * weight(a);
                la.cmp(&lb).then(a.cmp(&b))
            })
            .unwrap_or(0);
        load[best] += groups[&key];
        owner.insert(key, best);
    }
    (0..n)
        .map(|part| {
            let paths = work
                .paths
                .iter()
                .filter(|p| owner.get(&(p.emission.kind, p.emission.index)) == Some(&part))
                .copied()
                .collect();
            BlockWorkList {
                target: work.target,
                block: work.block,
                first_sample: work.first_sample,
                len: work.len,
                paths,
                cw: work.cw.clone(),
                trains: work.trains.clone(),
                pulses: work.pulses.clone(),
                continuous: work.continuous.clone(),
                tables: Arc::clone(&work.tables),
                windows: Arc::clone(&work.windows),
            }
        })
        .collect()
}

/// Adds partial sums (each `2·len` values, I/Q interleaved) with checked i64 adds.
/// An overflow is [`RenderError::Overflow`] at the first overflowing sample.
pub fn reduce_exact(len: usize, partials: &[Vec<i64>]) -> Result<Vec<i64>, RenderError> {
    let mut out = vec![0_i64; components(len)?];
    for p in partials {
        if p.len() != out.len() {
            return Err(RenderError::AccumulatorLength {
                expected: out.len(),
                actual: p.len(),
            });
        }
        for (i, (o, v)) in out.iter_mut().zip(p).enumerate() {
            *o = o
                .checked_add(*v)
                .ok_or(RenderError::Overflow { k: (i / 2) as u64 })?;
        }
    }
    Ok(out)
}

/// A channel block's complete raw sum, before finalization.
pub enum BlockSums {
    /// On the host (finalized by the CPU chain or port converter).
    Host(Vec<i64>),
    /// Resident on device `device`, which finalizes it.
    Resident {
        /// Index into the run's device list.
        device: usize,
        /// The sums.
        sums: Box<dyn ResidentSums>,
    },
}

impl fmt::Debug for BlockSums {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Host(v) => f.debug_tuple("Host").field(&(v.len() / 2)).finish(),
            Self::Resident { device, sums } => f
                .debug_struct("Resident")
                .field("device", device)
                .field("len", &sums.len())
                .finish(),
        }
    }
}

impl BlockSums {
    /// The raw sums on the host (downloaded when resident).
    pub fn to_host(&self) -> Result<Vec<i64>, RenderError> {
        match self {
            Self::Host(v) => Ok(v.clone()),
            Self::Resident { sums, .. } => sums.download(),
        }
    }
}

/// Renders one block of a channel as `assignment` says (see the module docs). The
/// result is the complete raw sum, on the host for [`Finalizer::Host`] and resident
/// on the finalizing device otherwise. Partitions run concurrently, one thread each.
pub fn render_assigned(
    devices: &[Arc<dyn RenderDevice>],
    assignment: &Assignment,
    work: &BlockWorkList,
) -> Result<BlockSums, RenderError> {
    assignment
        .validate(devices.len())
        .map_err(RenderError::Assignment)?;
    work.validate().map_err(RenderError::WorkList)?;
    let place = |acc: Vec<i64>| -> Result<BlockSums, RenderError> {
        match assignment.finalizer {
            Finalizer::Host => Ok(BlockSums::Host(acc)),
            Finalizer::Device(f) => Ok(BlockSums::Resident {
                device: f,
                sums: devices[f].upload(acc)?,
            }),
        }
    };
    if let [part] = assignment.parts[..] {
        let d = &devices[part.device];
        return match assignment.finalizer {
            Finalizer::Device(f) if f == part.device => Ok(BlockSums::Resident {
                device: f,
                sums: d.render_resident(work)?,
            }),
            _ => place(d.render_raw(work)?),
        };
    }
    let n = usize::try_from(work.len).map_err(|_| RenderError::AccumulatorLength {
        expected: usize::MAX,
        actual: 0,
    })?;
    let weights: Vec<u32> = assignment.parts.iter().map(|p| p.weight).collect();
    let lists = split_work(work, &weights);
    let results: Vec<Option<Result<Vec<i64>, RenderError>>> = std::thread::scope(|scope| {
        let handles: Vec<_> = assignment
            .parts
            .iter()
            .zip(&lists)
            .map(|(part, list)| {
                (!list.paths.is_empty()).then(|| {
                    let d = Arc::clone(&devices[part.device]);
                    scope.spawn(move || d.render_raw(list))
                })
            })
            .collect();
        handles
            .into_iter()
            .map(|h| {
                h.map(|h| {
                    h.join()
                        .unwrap_or(Err(RenderError::Device { code: u32::MAX }))
                })
            })
            .collect()
    });
    let mut partials = Vec::with_capacity(results.len());
    for r in results.into_iter().flatten() {
        partials.push(r?);
    }
    place(reduce_exact(n, &partials)?)
}

/// Converts a complete antenna-port sum (contracts §5.5) where it lies.
pub fn finalize_port(
    devices: &[Arc<dyn RenderDevice>],
    sums: &BlockSums,
    take: usize,
    format: OutputFormat,
) -> Result<Samples, FinalizeError> {
    match sums {
        BlockSums::Host(acc) => Ok(PortConverter::new(format).convert(take_slice(acc, take)?)?),
        BlockSums::Resident { device, sums } => {
            devices[*device].finalize_port(&**sums, take, format)
        }
    }
}

/// Runs the receiver chain on a complete sum where it lies, continuing `state`.
pub fn finalize_receiver(
    devices: &[Arc<dyn RenderDevice>],
    sums: &BlockSums,
    take: usize,
    state: &mut ReceiverChannelState,
    block: u64,
    first: SampleIndex,
    clock: &dyn ClockMap,
) -> Result<ChannelOutput, FinalizeError> {
    match sums {
        BlockSums::Host(acc) => Ok(state.process(block, first, take_slice(acc, take)?, clock)?),
        BlockSums::Resident { device, sums } => {
            devices[*device].finalize_receiver(&**sums, take, state, block, first, clock)
        }
    }
}
