//! CUDA host integration for deterministic render kernels.
//! Per the plan section "Compute backends and scaling", this crate owns CUDA
//! backend loading and partition execution matching the CPU reference bit for bit.
//! Emitter partitions return raw i64 sums before receiver effects or finalization.
//! Unsafe is allowed only in the narrowly scoped, documented FFI module (cudarc).
//!
//! # Build and load (contracts §23)
//!
//! With the `cuda` feature, `build.rs` compiles `src/kernels/iqsim.cu` with nvcc into
//! one fatbin (machine code for sm_75 and sm_86, plus compute_86 PTX) with
//! `--fmad=false -ftz=false -prec-div=true -prec-sqrt=true`, and the fatbin is embedded
//! in the binary. At run time cudarc loads the driver library (`libcuda.so`) with
//! `dlopen`: nothing links against CUDA, so the same binary starts on a machine with
//! no NVIDIA driver, where [`select`] falls back to the CPU backend and says why.
//! Without the feature, the crate builds without a toolkit and [`CudaBackend::new`]
//! reports [`Unavailable::NotBuilt`].
//!
//! # Operations
//!
//! - **Raw sums** ([`CudaBackend::render_sums`]): one block of one render target into
//!   i64 I/Q accumulators that stay on the device ([`DeviceSums`]). Each thread owns a
//!   chunk of output samples and adds every path's contributions with checked i64
//!   adds: no atomics, no receiver effects. [`DeviceSums::download`] returns the raw
//!   sums, which is what an emitter partition hands to the global reduction.
//!   [`CudaBackend`] also implements [`Backend`] this way, so the runtime can use it in
//!   place of the CPU backend.
//! - **Finalization**, only on a complete sum: [`CudaBackend::finalize_receiver`] runs
//!   the virtual-receiver chain (stages 0–7) on the device, taking the channel's
//!   carried state from its [`ReceiverChannelState`] and handing it back, so the owner
//!   stays the single holder of the history whichever device finalizes a block.
//!   [`CudaBackend::finalize_port`] converts an antenna-port sum with no receiver
//!   effect. A sum reduced on the host comes back with [`CudaBackend::upload_sums`].
//!
//! Dependencies: iqsim-core, iqsim-worklist, iqsim-render, iqsim-receiver (the chain
//! constants and state handoff), and with the `cuda` feature cudarc.

#![deny(unsafe_code)]

use std::fmt;
use std::str::FromStr;
use std::sync::Arc;

use iqsim_core::{ClockMap, SampleIndex};
use iqsim_receiver::{
    ChainError, ChannelOutput, OutputFormat, PortError, ReceiverChannelState, ReceiverFront,
    Samples,
};
#[cfg(feature = "cuda")]
use iqsim_render::device::DeviceKind;
pub use iqsim_render::device::KERNEL_CACHE_BYTES;
use iqsim_render::device::{CpuDevice, DeviceDesc, FinalizeError, RenderDevice, ResidentSums};
use iqsim_render::{Backend, CpuBackend, RenderError};
use iqsim_worklist::BlockWorkList;

#[cfg(feature = "cuda")]
#[allow(unsafe_code)]
mod device;

/// GPU code in the fatbin: machine code for sm_75 (Turing, e.g. T1000, GTX 16xx) and
/// sm_86 (Ampere GA10x), and compute_86 PTX that newer GPUs JIT-compile.
pub const ARCHITECTURES: &[&str] = &["sm_75", "sm_86", "compute_86"];

/// Oldest supported driver API version (`cuDriverGetVersion`): CUDA 13.0, Linux
/// driver R580 or later. The fatbin is built by a 13.x toolkit.
pub const MIN_DRIVER_VERSION: i32 = 13_000;

/// What the embedded kernels were built with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CudaBuildInfo {
    /// The `nvcc --version` release line.
    pub toolkit: &'static str,
    /// SHA-256 of the embedded fatbin, hex.
    pub fatbin_sha256: &'static str,
    /// The nvcc flags.
    pub nvcc_flags: &'static str,
    /// [`ARCHITECTURES`].
    pub architectures: &'static [&'static str],
}

/// The kernels' build record, or `None` when the crate was built without `cuda`.
pub fn build_info() -> Option<CudaBuildInfo> {
    #[cfg(feature = "cuda")]
    {
        Some(CudaBuildInfo {
            toolkit: env!("IQSIM_CUDA_TOOLKIT"),
            fatbin_sha256: env!("IQSIM_FATBIN_SHA256"),
            nvcc_flags: env!("IQSIM_NVCC_FLAGS"),
            architectures: ARCHITECTURES,
        })
    }
    #[cfg(not(feature = "cuda"))]
    {
        None
    }
}

/// The embedded fatbin, or `None` without `cuda`.
pub fn fatbin() -> Option<&'static [u8]> {
    #[cfg(feature = "cuda")]
    {
        Some(device::FATBIN)
    }
    #[cfg(not(feature = "cuda"))]
    {
        None
    }
}

/// Why the CUDA backend cannot run.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Unavailable {
    /// This binary was built without the `cuda` feature.
    NotBuilt,
    /// No CUDA driver library (`libcuda.so`) could be loaded.
    NoDriver,
    /// The driver is older than [`MIN_DRIVER_VERSION`].
    DriverTooOld {
        /// The driver's API version (e.g. 12040 for 12.4).
        version: i32,
    },
    /// The requested device does not exist.
    NoDevice {
        /// Requested ordinal.
        ordinal: usize,
        /// Devices present.
        count: usize,
    },
    /// The driver reported an error while starting up.
    Driver(String),
}

impl fmt::Display for Unavailable {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotBuilt => f.write_str("this sim was built without the `cuda` feature"),
            Self::NoDriver => f.write_str("no NVIDIA CUDA driver (libcuda.so) was found"),
            Self::DriverTooOld { version } => write!(
                f,
                "the NVIDIA driver supports CUDA {}.{}, older than the required {}.{} (R580 or later)",
                version / 1000,
                version % 1000 / 10,
                MIN_DRIVER_VERSION / 1000,
                MIN_DRIVER_VERSION % 1000 / 10
            ),
            Self::NoDevice { ordinal, count } => {
                write!(f, "CUDA device {ordinal} requested, {count} present")
            }
            Self::Driver(e) => write!(f, "CUDA driver error: {e}"),
        }
    }
}

impl std::error::Error for Unavailable {}

/// One CUDA device.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeviceInfo {
    /// Device ordinal.
    pub ordinal: usize,
    /// Device name.
    pub name: String,
    /// Compute capability (major, minor).
    pub compute_capability: (i32, i32),
    /// Total device memory, bytes.
    pub total_memory_bytes: u64,
    /// Driver API version (`cuDriverGetVersion`).
    pub driver_version: i32,
}

impl DeviceInfo {
    /// One line: name, ordinal, architecture, memory and driver.
    pub fn describe(&self) -> String {
        format!(
            "{} (device {}, sm_{}{}, {:.1} GiB, driver CUDA {}.{})",
            self.name,
            self.ordinal,
            self.compute_capability.0,
            self.compute_capability.1,
            self.total_memory_bytes as f64 / (1u64 << 30) as f64,
            self.driver_version / 1000,
            self.driver_version % 1000 / 10
        )
    }

    /// Whether the fatbin carries machine code for this device (otherwise the driver
    /// JIT-compiles the compute_86 PTX, which needs compute capability ≥ 8.6).
    pub fn has_machine_code(&self) -> bool {
        matches!(self.compute_capability, (7, 5) | (8, 6))
    }
}

/// Lists the CUDA devices, or says why there are none usable.
pub fn probe() -> Result<Vec<DeviceInfo>, Unavailable> {
    #[cfg(feature = "cuda")]
    {
        device::probe()
    }
    #[cfg(not(feature = "cuda"))]
    {
        Err(Unavailable::NotBuilt)
    }
}

/// A CUDA backend failure.
#[derive(Clone, Debug, PartialEq)]
pub enum CudaError {
    /// A driver call failed.
    Driver {
        /// The `CUresult` code.
        code: u32,
        /// The driver's message.
        message: String,
    },
    /// The block failed exactly as the CPU backend would fail it.
    Render(RenderError),
    /// The receiver chain rejected the block.
    Chain(ChainError),
    /// The antenna-port conversion rejected the block.
    Port(PortError),
    /// A length or index argument is inconsistent.
    Argument(&'static str),
}

impl fmt::Display for CudaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Driver { code, message } => {
                write!(f, "CUDA driver error {code}: {message}")
            }
            Self::Render(e) => write!(f, "{e}"),
            Self::Chain(e) => write!(f, "{e}"),
            Self::Port(e) => write!(f, "{e}"),
            Self::Argument(e) => write!(f, "invalid CUDA backend call: {e}"),
        }
    }
}

impl std::error::Error for CudaError {}

impl From<RenderError> for CudaError {
    fn from(e: RenderError) -> Self {
        Self::Render(e)
    }
}

impl From<ChainError> for CudaError {
    fn from(e: ChainError) -> Self {
        Self::Chain(e)
    }
}

impl From<PortError> for CudaError {
    fn from(e: PortError) -> Self {
        Self::Port(e)
    }
}

/// A polynomial register as `[lo, hi]` by jump and by stepping ([`CudaBackend::poly_many`]).
pub type PolyResult = ([u64; 2], [u64; 2]);

/// Longest default render chunk: output samples per GPU thread.
pub const MAX_DEFAULT_CHUNK_LEN: u64 = 32;

/// GPU threads a block is spread over before its chunks grow.
const DEFAULT_CHUNKS: u64 = 16_384;

/// The render chunk of a block of `len` samples when none is set. A thread sums every path
/// over its chunk, so a short block needs short chunks to occupy the GPU. A sample of a
/// window of chips is work enough for a thread of its own; other samples go in pairs at
/// least, because each thread also costs an error flag that the host reads (prompt 30b).
pub fn default_chunk_len(len: u64, chips: bool) -> u64 {
    len.div_ceil(DEFAULT_CHUNKS)
        .clamp(if chips { 1 } else { 2 }, MAX_DEFAULT_CHUNK_LEN)
}

/// The CUDA render backend on one device.
pub struct CudaBackend {
    #[cfg(feature = "cuda")]
    inner: Arc<device::Device>,
    /// `None`: [`default_chunk_len`].
    #[cfg(feature = "cuda")]
    chunk_len: Option<u64>,
    /// The stream every call uses, or `None` for round robin over the device's
    /// streams.
    #[cfg(feature = "cuda")]
    stream: Option<usize>,
    /// The identity [`RenderDevice::desc`] reports.
    #[cfg(feature = "cuda")]
    desc: DeviceDesc,
    #[cfg(not(feature = "cuda"))]
    never: std::convert::Infallible,
}

impl fmt::Debug for CudaBackend {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("CudaBackend")
            .field("device", &self.device().describe())
            .finish()
    }
}

/// A block's raw i64 I/Q sums, resident on the device that rendered (or received)
/// them.
pub struct DeviceSums {
    #[cfg(feature = "cuda")]
    inner: device::Sums,
    /// Ordinal of the device holding them.
    #[cfg(feature = "cuda")]
    ordinal: usize,
    #[cfg(not(feature = "cuda"))]
    never: std::convert::Infallible,
}

impl DeviceSums {
    /// Complex samples held.
    pub fn len(&self) -> usize {
        #[cfg(feature = "cuda")]
        {
            self.inner.len()
        }
        #[cfg(not(feature = "cuda"))]
        {
            match self.never {}
        }
    }

    /// True when no samples are held.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Copies the raw sums to the host, I/Q interleaved.
    pub fn download(&self) -> Result<Vec<i64>, CudaError> {
        #[cfg(feature = "cuda")]
        {
            self.inner.download()
        }
        #[cfg(not(feature = "cuda"))]
        {
            match self.never {}
        }
    }
}

impl CudaBackend {
    /// Opens device `ordinal`: loads the driver, creates the context, loads the
    /// embedded fatbin and fills its constant tables (sin table, Farrow matrix).
    pub fn new(ordinal: usize) -> Result<Self, Unavailable> {
        #[cfg(feature = "cuda")]
        {
            let inner = Arc::new(device::Device::new(ordinal)?);
            let free = inner.memory().ok().map(|(free, _)| free);
            let info = inner.info().clone();
            Ok(Self {
                desc: DeviceDesc {
                    id: format!("cuda:{ordinal}"),
                    kind: DeviceKind::Gpu,
                    physical: format!("cuda:{ordinal}"),
                    name: info.describe(),
                    memory_bytes: free.or(Some(info.total_memory_bytes)),
                },
                inner,
                chunk_len: None,
                stream: None,
            })
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = ordinal;
            Err(Unavailable::NotBuilt)
        }
    }

    /// Uses `chunk_len` output samples per GPU thread (at least 1) instead of
    /// [`default_chunk_len`]. Output does not depend on it; the tests vary it against the
    /// CPU's chunking.
    pub fn with_chunk_len(self, chunk_len: u64) -> Self {
        #[cfg(feature = "cuda")]
        {
            Self {
                chunk_len: Some(chunk_len.max(1)),
                ..self
            }
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = chunk_len;
            match self.never {}
        }
    }

    #[cfg(feature = "cuda")]
    fn chunk(&self, work: &BlockWorkList) -> u64 {
        self.chunk_len
            .unwrap_or_else(|| default_chunk_len(work.len, !work.windows.chips.is_empty()))
    }

    /// The same device, renders and uploads on stream `index` (modulo the device's stream
    /// count) instead of round robin. Entries pinned to different streams of one GPU
    /// render concurrently; their sums are identical to the CPU's like any other.
    /// Downloads and finalization of sums already on this GPU stay on the
    /// producing stream, even when a different pinned backend requests them.
    pub fn on_stream(&self, index: usize) -> Self {
        #[cfg(feature = "cuda")]
        {
            let ordinal = self.inner.info().ordinal;
            Self {
                inner: Arc::clone(&self.inner),
                chunk_len: self.chunk_len,
                stream: Some(index),
                desc: DeviceDesc {
                    id: format!("cuda:{ordinal}/s{index}"),
                    name: format!("{} stream {index}", self.inner.info().describe()),
                    ..self.desc.clone()
                },
            }
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = index;
            match self.never {}
        }
    }

    /// Streams the device has (calls not pinned with [`Self::on_stream`] rotate over
    /// them).
    pub fn streams(&self) -> usize {
        #[cfg(feature = "cuda")]
        {
            self.inner.stream_count()
        }
        #[cfg(not(feature = "cuda"))]
        {
            match self.never {}
        }
    }

    /// (free, total) device memory now, bytes, as the driver reports it.
    pub fn memory(&self) -> Result<(u64, u64), CudaError> {
        #[cfg(feature = "cuda")]
        {
            self.inner.memory()
        }
        #[cfg(not(feature = "cuda"))]
        {
            match self.never {}
        }
    }

    /// Limits the stage-1 kernel tables that stay on the device to `bytes` instead of
    /// [`KERNEL_CACHE_BYTES`], for every backend that shares this open device. Output never
    /// depends on it.
    pub fn set_kernel_cache_bytes(&self, bytes: u64) {
        #[cfg(feature = "cuda")]
        self.inner.set_kernel_cache_limit(bytes);
        #[cfg(not(feature = "cuda"))]
        {
            let _ = bytes;
            match self.never {}
        }
    }

    /// How many stage-1 kernels are on the device now, and the bytes of their tables.
    pub fn kernel_cache(&self) -> (usize, u64) {
        #[cfg(feature = "cuda")]
        {
            self.inner.kernel_cache()
        }
        #[cfg(not(feature = "cuda"))]
        {
            match self.never {}
        }
    }

    /// The device.
    pub fn device(&self) -> &DeviceInfo {
        #[cfg(feature = "cuda")]
        {
            self.inner.info()
        }
        #[cfg(not(feature = "cuda"))]
        {
            match self.never {}
        }
    }

    /// Renders one block of `work` into raw i64 sums on the device. The work list is
    /// validated first, and a failure is the CPU backend's failure: a contribution
    /// that is not finite or does not fit i64 ([`RenderError::Contribution`]) or an
    /// accumulator overflow ([`RenderError::Overflow`]), reported for the lowest
    /// failing chunk.
    pub fn render_sums(&self, work: &BlockWorkList) -> Result<DeviceSums, CudaError> {
        work.validate().map_err(RenderError::WorkList)?;
        #[cfg(feature = "cuda")]
        {
            Ok(DeviceSums {
                inner: self
                    .inner
                    .render(work, self.chunk(work), None, self.stream)?,
                ordinal: self.inner.info().ordinal,
            })
        }
        #[cfg(not(feature = "cuda"))]
        {
            match self.never {}
        }
    }

    /// Places a complete sum reduced elsewhere (I/Q interleaved) on this device for
    /// finalization.
    pub fn upload_sums(&self, acc: &[i64]) -> Result<DeviceSums, CudaError> {
        if !acc.len().is_multiple_of(2) {
            return Err(CudaError::Argument("sums must be interleaved I/Q pairs"));
        }
        #[cfg(feature = "cuda")]
        {
            Ok(DeviceSums {
                inner: self.inner.upload_sums(acc, self.stream)?,
                ordinal: self.inner.info().ordinal,
            })
        }
        #[cfg(not(feature = "cuda"))]
        {
            match self.never {}
        }
    }

    /// Runs the virtual-receiver chain on the first `take` samples of a complete sum
    /// (`take` < the block length only for a final partial block). `state` must
    /// expect block `block` at channel sample `first`; it supplies every constant and
    /// the carried decimation and AGC state, and receives the new state on success,
    /// exactly as [`ReceiverChannelState::process`] would leave it. `clock` gives the
    /// LO stage its acquisition instants. The output equals the CPU chain's bit for
    /// bit.
    pub fn finalize_receiver(
        &self,
        sums: &DeviceSums,
        take: usize,
        state: &mut ReceiverChannelState,
        block: u64,
        first: SampleIndex,
        clock: &dyn ClockMap,
    ) -> Result<ChannelOutput, CudaError> {
        if take > sums.len() {
            return Err(CudaError::Argument("take exceeds the sums"));
        }
        #[cfg(feature = "cuda")]
        {
            if sums.ordinal != self.inner.info().ordinal {
                return Err(CudaError::Argument("the sums are on another device"));
            }
            state.check_next(block, first)?;
            let front = self
                .inner
                .front(&sums.inner, take, &state.front(), first, clock)?;
            self.inner.finalize_receiver(front, state, block)
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = (state, block, first, clock);
            match self.never {}
        }
    }

    /// Converts the first `take` samples of a complete antenna-port sum to `format`,
    /// as [`iqsim_receiver::PortConverter`] does: no gain, noise, LO, IQ, decimation,
    /// AGC or ADC. A clipping sc16 code is [`PortError::Clip`].
    pub fn finalize_port(
        &self,
        sums: &DeviceSums,
        take: usize,
        format: OutputFormat,
    ) -> Result<Samples, CudaError> {
        if take > sums.len() {
            return Err(CudaError::Argument("take exceeds the sums"));
        }
        #[cfg(feature = "cuda")]
        {
            if sums.ordinal != self.inner.info().ordinal {
                return Err(CudaError::Argument("the sums are on another device"));
            }
            self.inner.finalize_port(&sums.inner, take, format)
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = format;
            match self.never {}
        }
    }

    /// Device `sincos` of each phase (bits), for the primitive tests.
    pub fn sincos_many(&self, phases: &[u64]) -> Result<Vec<(f32, f32)>, CudaError> {
        #[cfg(feature = "cuda")]
        {
            self.inner.sincos_many(phases)
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = phases;
            match self.never {}
        }
    }

    /// Device `ln` of each positive finite input, for the primitive tests.
    pub fn ln_many(&self, x: &[f32]) -> Result<Vec<f32>, CudaError> {
        #[cfg(feature = "cuda")]
        {
            self.inner.ln_many(x)
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = x;
            match self.never {}
        }
    }

    /// Device Gaussian noise samples `first..first + count` of the Philox stream with
    /// `key`, for the primitive tests.
    pub fn noise_many(
        &self,
        key: [u32; 2],
        first: u64,
        count: usize,
    ) -> Result<Vec<(f32, f32)>, CudaError> {
        #[cfg(feature = "cuda")]
        {
            self.inner.noise_many(key, first, count)
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = (key, first, count);
            match self.never {}
        }
    }

    /// For each `(registers, k, from)`: the polynomial register at k by a jump, and by
    /// a cursor jumped to `from` ≤ k and stepped to k, for the primitive tests.
    pub fn poly_many(&self, cases: &[([u64; 8], u64, u64)]) -> Result<Vec<PolyResult>, CudaError> {
        #[cfg(feature = "cuda")]
        {
            self.inner.poly_many(cases)
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = cases;
            match self.never {}
        }
    }

    /// Device f32 → i64 ties-even conversion with the range check, `None` where the
    /// CPU returns an error, for the primitive tests.
    pub fn round_many(&self, x: &[f32]) -> Result<Vec<Option<i64>>, CudaError> {
        #[cfg(feature = "cuda")]
        {
            self.inner.round_many(x)
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = x;
            match self.never {}
        }
    }
}

/// Adds into the caller's accumulator exactly as [`iqsim_render::CpuBackend`] does:
/// the device starts from a copy of `acc` and adds path by path with checked adds, so
/// an overflow is reported where the CPU reports it (even when later paths would
/// cancel it). On success `acc` holds the result; on failure it is left unchanged.
impl Backend for CudaBackend {
    fn render(&self, work: &BlockWorkList, acc: &mut [i64]) -> Result<(), RenderError> {
        work.validate().map_err(RenderError::WorkList)?;
        let expected = 2 * work.len as usize;
        if acc.len() != expected {
            return Err(RenderError::AccumulatorLength {
                expected,
                actual: acc.len(),
            });
        }
        let device = |e: CudaError| match e {
            CudaError::Render(e) => e,
            other => RenderError::Device {
                code: device_code(&other),
            },
        };
        #[cfg(feature = "cuda")]
        {
            let sums = self
                .inner
                .render(work, self.chunk(work), Some(acc), self.stream)
                .map_err(device)?;
            let out = sums.download().map_err(device)?;
            acc.copy_from_slice(&out[..expected]);
            Ok(())
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = device;
            match self.never {}
        }
    }
}

/// The driver error code inside a failure, for [`RenderError::Device`] (0 when the
/// failure carries none).
fn device_code(e: &CudaError) -> u32 {
    match e {
        CudaError::Driver { code, .. } => *code,
        _ => 0,
    }
}

/// A [`CudaError`] as the render interface reports it.
fn render_error(e: CudaError) -> RenderError {
    match e {
        CudaError::Render(e) => e,
        other => RenderError::Device {
            code: device_code(&other),
        },
    }
}

/// A [`CudaError`] as the finalization interface reports it.
fn finalize_error(e: CudaError) -> FinalizeError {
    match e {
        CudaError::Render(e) => FinalizeError::Render(e),
        CudaError::Chain(e) => FinalizeError::Chain(e),
        CudaError::Port(e) => FinalizeError::Port(e),
        other => FinalizeError::Render(RenderError::Device {
            code: device_code(&other),
        }),
    }
}

impl ResidentSums for DeviceSums {
    fn len(&self) -> usize {
        DeviceSums::len(self)
    }
    fn download(&self) -> Result<Vec<i64>, RenderError> {
        DeviceSums::download(self).map_err(render_error)
    }
    #[cfg(feature = "cuda")]
    fn copy_from_host(&mut self, src: &[i64]) -> Result<(), RenderError> {
        self.inner.copy_from_host(src).map_err(render_error)
    }
    #[cfg(feature = "cuda")]
    fn copy_to_host(&self, dst: &mut [i64]) -> Result<(), RenderError> {
        self.inner.copy_to_host(dst).map_err(render_error)
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
}

/// A block after the receiver stages without state, on the device that will finalize it
/// (contracts §23.4). Its raw sums are gone.
struct PreparedBlock {
    /// Taken by the one finalization.
    #[cfg(feature = "cuda")]
    front: std::sync::Mutex<Option<device::Front>>,
    #[cfg(feature = "cuda")]
    ordinal: usize,
    /// The chain that prepared it.
    #[cfg(feature = "cuda")]
    chain: ReceiverFront,
    #[cfg(feature = "cuda")]
    len: usize,
    #[cfg(not(feature = "cuda"))]
    never: std::convert::Infallible,
}

impl ResidentSums for PreparedBlock {
    fn len(&self) -> usize {
        #[cfg(feature = "cuda")]
        {
            self.len
        }
        #[cfg(not(feature = "cuda"))]
        {
            match self.never {}
        }
    }
    fn download(&self) -> Result<Vec<i64>, RenderError> {
        Err(RenderError::Assignment(
            "a prepared block no longer has raw sums",
        ))
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
}

impl CudaBackend {
    /// Finalizes a block that [`RenderDevice::prepare_receiver`] prepared here.
    fn finalize_prepared(
        &self,
        prepared: &PreparedBlock,
        take: usize,
        state: &mut ReceiverChannelState,
        block: u64,
        first: SampleIndex,
    ) -> Result<ChannelOutput, CudaError> {
        #[cfg(feature = "cuda")]
        {
            if prepared.ordinal != self.inner.info().ordinal || !prepared.chain.is_of(state) {
                return Err(CudaError::Argument(
                    "the block was prepared for another device or channel",
                ));
            }
            state.check_next(block, first)?;
            let mut front = prepared.front.lock().expect("prepared block lock");
            match front.take() {
                Some(f) if f.len() == take && f.first() == first => {
                    self.inner.finalize_receiver(f, state, block)
                }
                _ => Err(CudaError::Argument(
                    "the prepared block holds other samples, or was finalized before",
                )),
            }
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = (take, state, block, first);
            match prepared.never {}
        }
    }

    /// Whether `sums` are on this device.
    fn holds(&self, sums: &DeviceSums) -> bool {
        #[cfg(feature = "cuda")]
        {
            sums.ordinal == self.inner.info().ordinal
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = sums;
            match self.never {}
        }
    }

    /// Runs `f` on `sums` as this device's own: in place when they are, otherwise
    /// after downloading them and uploading them here.
    fn with_local<T>(
        &self,
        sums: &dyn ResidentSums,
        f: impl FnOnce(&DeviceSums) -> Result<T, CudaError>,
    ) -> Result<T, FinalizeError> {
        match sums.as_any().downcast_ref::<DeviceSums>() {
            Some(d) if self.holds(d) => f(d).map_err(finalize_error),
            _ => {
                let acc = sums.download()?;
                let up = self.upload_sums(&acc).map_err(finalize_error)?;
                f(&up).map_err(finalize_error)
            }
        }
    }
}

/// The CUDA backend as a multi-device render device (contracts §24): raw sums stay on
/// the GPU until a finalization on this device, or download for a host reduction.
impl RenderDevice for CudaBackend {
    fn desc(&self) -> &DeviceDesc {
        #[cfg(feature = "cuda")]
        {
            &self.desc
        }
        #[cfg(not(feature = "cuda"))]
        {
            match self.never {}
        }
    }

    fn render_resident(&self, work: &BlockWorkList) -> Result<Box<dyn ResidentSums>, RenderError> {
        Ok(Box::new(self.render_sums(work).map_err(render_error)?))
    }

    fn upload(&self, acc: Vec<i64>) -> Result<Box<dyn ResidentSums>, RenderError> {
        Ok(Box::new(self.upload_sums(&acc).map_err(render_error)?))
    }

    fn finalize_port(
        &self,
        sums: &dyn ResidentSums,
        take: usize,
        format: OutputFormat,
    ) -> Result<Samples, FinalizeError> {
        self.with_local(sums, |d| CudaBackend::finalize_port(self, d, take, format))
    }

    fn prepare_receiver(
        &self,
        sums: Box<dyn ResidentSums>,
        take: usize,
        front: &ReceiverFront,
        first: SampleIndex,
        clock: &dyn ClockMap,
    ) -> Result<Box<dyn ResidentSums>, FinalizeError> {
        #[cfg(feature = "cuda")]
        {
            let prepared = self.with_local(&*sums, |d| {
                if take > d.len() {
                    return Err(CudaError::Argument("take exceeds the sums"));
                }
                Ok(PreparedBlock {
                    front: std::sync::Mutex::new(Some(
                        self.inner.front(&d.inner, take, front, first, clock)?,
                    )),
                    ordinal: d.ordinal,
                    chain: front.clone(),
                    len: d.len(),
                })
            })?;
            Ok(Box::new(prepared))
        }
        #[cfg(not(feature = "cuda"))]
        {
            let _ = (sums, take, front, first, clock);
            match self.never {}
        }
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
        if let Some(prepared) = sums.as_any().downcast_ref::<PreparedBlock>() {
            return self
                .finalize_prepared(prepared, take, state, block, first)
                .map_err(finalize_error);
        }
        self.with_local(sums, |d| {
            CudaBackend::finalize_receiver(self, d, take, state, block, first, clock)
        })
    }
}

/// One entry of a device list (`--backend cuda:0,cuda:1,cpu`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum DeviceRequest {
    /// The CPU backend.
    Cpu,
    /// CUDA device N.
    Cuda(usize),
}

/// Parses `auto` (`None`: every usable GPU, else the CPU) or a comma-separated list
/// of `cpu`, `cuda` (device 0) and `cuda:N`, each at most once.
pub fn parse_devices(s: &str) -> Result<Option<Vec<DeviceRequest>>, String> {
    if s == "auto" {
        return Ok(None);
    }
    let mut out: Vec<DeviceRequest> = Vec::new();
    for item in s.split(',') {
        let r = match item {
            "cpu" => DeviceRequest::Cpu,
            "cuda" => DeviceRequest::Cuda(0),
            _ => item
                .strip_prefix("cuda:")
                .and_then(|n| n.parse().ok())
                .map(DeviceRequest::Cuda)
                .ok_or_else(|| {
                    format!(
                        "unknown backend {item:?}: expected auto, or a comma-separated list of cpu, cuda and cuda:N"
                    )
                })?,
        };
        if out.contains(&r) {
            return Err(format!("backend {item:?} is listed twice"));
        }
        out.push(r);
    }
    Ok(Some(out))
}

/// The devices a run renders on.
#[derive(Clone)]
pub struct DeviceSelection {
    /// The devices, in request order (auto: GPUs by ordinal).
    pub devices: Vec<Arc<dyn RenderDevice>>,
    /// The CUDA properties of each entry (`None` for the CPU).
    pub infos: Vec<Option<DeviceInfo>>,
    /// Why no GPU was used, when `auto` fell back to the CPU.
    pub fallback: Option<Unavailable>,
}

impl fmt::Debug for DeviceSelection {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("DeviceSelection")
            .field(
                "devices",
                &self
                    .devices
                    .iter()
                    .map(|d| d.desc().id.clone())
                    .collect::<Vec<_>>(),
            )
            .field("fallback", &self.fallback)
            .finish()
    }
}

/// Opens the devices of `request` (from [`parse_devices`]). `None` (auto) opens every
/// CUDA device that loads the kernels and falls back to the CPU backend, with the
/// reason, when there is none. A list opens exactly what it names; a GPU that cannot
/// be opened is an error.
pub fn open_devices(request: Option<&[DeviceRequest]>) -> Result<DeviceSelection, Unavailable> {
    let cpu = || -> Arc<dyn RenderDevice> { Arc::new(CpuDevice::new(cpu_backend())) };
    let mut sel = DeviceSelection {
        devices: Vec::new(),
        infos: Vec::new(),
        fallback: None,
    };
    match request {
        None => {
            let mut first_failure = None;
            match probe() {
                Ok(found) => {
                    for d in found {
                        match CudaBackend::new(d.ordinal) {
                            Ok(b) => {
                                sel.infos.push(Some(b.device().clone()));
                                sel.devices.push(Arc::new(b));
                            }
                            Err(e) => {
                                first_failure.get_or_insert(e);
                            }
                        }
                    }
                    if sel.devices.is_empty() {
                        sel.fallback = Some(first_failure.unwrap_or(Unavailable::NoDevice {
                            ordinal: 0,
                            count: 0,
                        }));
                    }
                }
                Err(e) => sel.fallback = Some(e),
            }
            if sel.devices.is_empty() {
                sel.devices.push(cpu());
                sel.infos.push(None);
            }
        }
        Some(list) => {
            for r in list {
                match *r {
                    DeviceRequest::Cpu => {
                        sel.devices.push(cpu());
                        sel.infos.push(None);
                    }
                    DeviceRequest::Cuda(n) => {
                        let b = CudaBackend::new(n)?;
                        sel.infos.push(Some(b.device().clone()));
                        sel.devices.push(Arc::new(b));
                    }
                }
            }
        }
    }
    Ok(sel)
}

/// Which backend a run asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BackendRequest {
    /// CUDA device 0 when available, otherwise the CPU backend (logged).
    Auto,
    /// The CPU backend.
    Cpu,
    /// CUDA device N, or an error.
    Cuda(usize),
}

impl FromStr for BackendRequest {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "auto" => Ok(Self::Auto),
            "cpu" => Ok(Self::Cpu),
            "cuda" => Ok(Self::Cuda(0)),
            _ => s
                .strip_prefix("cuda:")
                .and_then(|n| n.parse().ok())
                .map(Self::Cuda)
                .ok_or_else(|| {
                    format!("unknown backend {s:?}: expected auto, cpu, cuda or cuda:N")
                }),
        }
    }
}

/// The backend a run renders with.
#[derive(Clone)]
pub struct Selection {
    /// The backend.
    pub backend: Arc<dyn Backend + Send + Sync>,
    /// `cpu` or `cuda`.
    pub name: &'static str,
    /// The device, for CUDA.
    pub device: Option<DeviceInfo>,
    /// Why CUDA was not used, when `auto` fell back to the CPU.
    pub fallback: Option<Unavailable>,
}

impl fmt::Debug for Selection {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Selection")
            .field("name", &self.name)
            .field("device", &self.device)
            .field("fallback", &self.fallback)
            .finish()
    }
}

/// The CPU backend each runtime worker uses (one thread, short chunks that skip the
/// empty regions of sparse pulse trains).
pub fn cpu_backend() -> CpuBackend {
    CpuBackend::new(1).with_chunk_len(256)
}

/// Chooses the backend for `request`. `Auto` falls back to the CPU backend when CUDA
/// is unavailable and records why in [`Selection::fallback`] (the caller logs it);
/// `Cuda(n)` fails instead.
pub fn select(request: BackendRequest) -> Result<Selection, Unavailable> {
    let cpu = |fallback| Selection {
        backend: Arc::new(cpu_backend()),
        name: "cpu",
        device: None,
        fallback,
    };
    let ordinal = match request {
        BackendRequest::Cpu => return Ok(cpu(None)),
        BackendRequest::Auto => 0,
        BackendRequest::Cuda(n) => n,
    };
    match CudaBackend::new(ordinal) {
        Ok(b) => {
            let device = Some(b.device().clone());
            Ok(Selection {
                backend: Arc::new(b),
                name: "cuda",
                device,
                fallback: None,
            })
        }
        Err(e) if request == BackendRequest::Auto => Ok(cpu(Some(e))),
        Err(e) => Err(e),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chunks_fill_the_gpu_and_stay_short() {
        assert_eq!([4000, 20_000].map(|n| default_chunk_len(n, true)), [1, 2]);
        assert_eq!([1, 10_000].map(|n| default_chunk_len(n, false)), [2, 2]);
        assert_eq!(default_chunk_len(100_000, false), 7);
        assert_eq!(default_chunk_len(u64::MAX, true), MAX_DEFAULT_CHUNK_LEN);
    }

    #[test]
    fn requests_parse() {
        assert_eq!("auto".parse(), Ok(BackendRequest::Auto));
        assert_eq!("cpu".parse(), Ok(BackendRequest::Cpu));
        assert_eq!("cuda".parse(), Ok(BackendRequest::Cuda(0)));
        assert_eq!("cuda:3".parse(), Ok(BackendRequest::Cuda(3)));
        assert!("gpu".parse::<BackendRequest>().is_err());
        assert!("cuda:x".parse::<BackendRequest>().is_err());
    }

    #[cfg(not(feature = "cuda"))]
    #[test]
    fn without_the_feature_auto_falls_back_and_cuda_fails() {
        assert_eq!(build_info(), None);
        assert_eq!(fatbin(), None);
        assert_eq!(probe(), Err(Unavailable::NotBuilt));
        assert_eq!(CudaBackend::new(0).err(), Some(Unavailable::NotBuilt));
        let s = select(BackendRequest::Auto).unwrap();
        assert_eq!(s.name, "cpu");
        assert_eq!(s.fallback, Some(Unavailable::NotBuilt));
        assert_eq!(select(BackendRequest::Cpu).unwrap().fallback, None);
        assert_eq!(
            select(BackendRequest::Cuda(0)).err(),
            Some(Unavailable::NotBuilt)
        );
    }

    #[test]
    fn unavailable_messages_say_what_is_missing() {
        assert!(
            Unavailable::DriverTooOld { version: 12040 }
                .to_string()
                .contains("CUDA 12.4")
        );
        assert!(Unavailable::NoDriver.to_string().contains("libcuda.so"));
        assert!(
            Unavailable::NoDevice {
                ordinal: 2,
                count: 1
            }
            .to_string()
            .contains("device 2")
        );
    }
}
