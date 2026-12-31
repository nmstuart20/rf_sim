//! The FFI module: every call into the CUDA driver (through cudarc) and every kernel
//! launch. It is the only module where unsafe code is allowed (crate level denies it).
//!
//! Unsafe is used for exactly three things, each commented where it occurs:
//!
//! 1. Probing for the driver library and reading its version before anything else
//!    touches it (`is_culib_present`, `cuDriverGetVersion`), so a missing or old driver
//!    is a clean fallback instead of a panic inside cudarc.
//! 2. Viewing `#[repr(C)]` work-list slices as bytes for upload. Those types are plain
//!    data with explicit padding fields and no pointers (iqsim-worklist pins their
//!    sizes), so every byte is initialized; `layout_matches_the_kernels` pins the
//!    field offsets the kernels read.
//! 3. Launching kernels, whose argument lists must match the `extern "C"` signatures in
//!    `kernels/iqsim.cu`. Each launch passes device buffers sized for the indices the
//!    kernel touches (checked here before launch) and scalars of the declared types.

use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use cudarc::driver::{
    CudaContext, CudaFunction, CudaModule, CudaSlice, CudaStream, DevicePtr, DriverError,
    LaunchConfig, PushKernelArg, sys,
};
use cudarc::nvrtc::Ptx;
use iqsim_core::chips::ChipTables;
use iqsim_core::{ClockMap, SIN_TABLE, SampleIndex, TimeError};
use iqsim_receiver::{
    ChainError, ChainHistory, ChannelOutput, OutputFormat, PortError, ReceiverChannelState,
    ReceiverFront, Samples,
};
use iqsim_render::{FARROW, RenderError};
use iqsim_worklist::{BlockWorkList, EdgeTableArena};

use crate::{CudaError, DeviceInfo, KERNEL_CACHE_BYTES, MIN_DRIVER_VERSION, Unavailable};

/// The fatbin built by `build.rs`.
pub(crate) static FATBIN: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/iqsim.fatbin"));

/// Threads per CUDA block for every kernel.
const BLOCK_THREADS: u32 = 128;
/// Complex samples per thread in the output-conversion kernels.
const CONVERT_CHUNK: u64 = 64;
/// Streams per device. Calls from different host threads spread over them.
const STREAMS: usize = 4;
/// Edge-table arenas kept on the device (they are shared by many blocks).
const TABLE_CACHE: usize = 8;
/// `size_of::<ChipKernelRef>()` in the kernels.
const _: () = assert!(size_of::<ChipKernelRef>() == 16);

impl From<DriverError> for CudaError {
    fn from(e: DriverError) -> Self {
        CudaError::Driver {
            code: e.0 as u32,
            message: e.to_string(),
        }
    }
}

fn unavailable(e: DriverError) -> Unavailable {
    Unavailable::Driver(e.to_string())
}

/// The driver's API version, after checking that the library loads.
fn driver_version() -> Result<i32, Unavailable> {
    // SAFETY: `is_culib_present` only tries `dlopen` on the candidate names and
    // closes what it opened; it reads no symbol.
    if !unsafe { sys::is_culib_present() } {
        return Err(Unavailable::NoDriver);
    }
    let mut version = 0;
    // SAFETY: the library is present (above). cuDriverGetVersion exists in every
    // driver, needs no cuInit and writes one int through a valid pointer.
    let r = catch_unwind(AssertUnwindSafe(|| unsafe {
        sys::cuDriverGetVersion(&mut version)
    }))
    .map_err(|_| Unavailable::NoDriver)?;
    if r != sys::CUresult::CUDA_SUCCESS {
        return Err(Unavailable::Driver(format!("cuDriverGetVersion: {r:?}")));
    }
    if version < MIN_DRIVER_VERSION {
        return Err(Unavailable::DriverTooOld { version });
    }
    Ok(version)
}

fn device_count() -> Result<usize, Unavailable> {
    match CudaContext::device_count() {
        Ok(n) => Ok(n.max(0) as usize),
        // No device or no usable one: report it as "0 present".
        Err(DriverError(sys::CUresult::CUDA_ERROR_NO_DEVICE)) => Ok(0),
        Err(e) => Err(unavailable(e)),
    }
}

fn info_of(ctx: &Arc<CudaContext>, driver: i32) -> Result<DeviceInfo, DriverError> {
    Ok(DeviceInfo {
        ordinal: ctx.ordinal(),
        name: ctx.name()?,
        compute_capability: ctx.compute_capability()?,
        total_memory_bytes: ctx.total_mem()? as u64,
        driver_version: driver,
    })
}

/// Every device, opened briefly to read its properties.
pub(crate) fn probe() -> Result<Vec<DeviceInfo>, Unavailable> {
    let driver = driver_version()?;
    catch_unwind(|| {
        sys_init()?;
        probe_each(device_count()?, |ordinal| {
            let ctx = CudaContext::new(ordinal).map_err(unavailable)?;
            info_of(&ctx, driver).map_err(unavailable)
        })
    })
    .unwrap_or_else(|_| Err(Unavailable::Driver("the CUDA driver API panicked".into())))
}

// Property queries and context creation can fail independently per ordinal.
fn probe_each<T>(
    count: usize,
    query: impl Fn(usize) -> Result<T, Unavailable> + std::panic::RefUnwindSafe,
) -> Result<Vec<T>, Unavailable> {
    let mut out = Vec::new();
    let mut first_error = None;
    for ordinal in 0..count {
        match catch_unwind(|| query(ordinal)).unwrap_or_else(|_| {
            Err(Unavailable::Driver(format!(
                "CUDA device {ordinal} probe panicked"
            )))
        }) {
            Ok(info) => out.push(info),
            Err(e) => {
                first_error.get_or_insert(e);
            }
        }
    }
    if out.is_empty()
        && let Some(e) = first_error
    {
        return Err(e);
    }
    Ok(out)
}

#[test]
fn one_failed_probe_does_not_hide_other_devices() {
    let found = probe_each(3, |n| {
        if n == 1 {
            Err(Unavailable::NotBuilt)
        } else {
            Ok(n)
        }
    })
    .unwrap();
    assert_eq!(found, [0, 2]);
    assert!(probe_each::<usize>(2, |_| Err(Unavailable::NotBuilt)).is_err());
}

fn sys_init() -> Result<(), Unavailable> {
    match cudarc::driver::result::init() {
        Ok(()) => Ok(()),
        Err(DriverError(sys::CUresult::CUDA_ERROR_NO_DEVICE)) => Ok(()),
        Err(e) => Err(unavailable(e)),
    }
}

struct Functions {
    render: CudaFunction,
    noise: CudaFunction,
    front: CudaFunction,
    decimate: CudaFunction,
    agc: CudaFunction,
    adc: CudaFunction,
    unquantized: CudaFunction,
    port: CudaFunction,
    test_sincos: CudaFunction,
    test_ln: CudaFunction,
    test_poly: CudaFunction,
    test_round: CudaFunction,
}

/// An edge-table arena resident on the device. Holding the `Arc` keeps its address
/// from being reused, so pointer identity is a sound cache key.
struct CachedTables {
    arena: Arc<EdgeTableArena>,
    headers: CudaSlice<u8>,
    points: CudaSlice<u8>,
}

/// The tables of one chip kernel, resident on the device. As for [`CachedTables`], the
/// `Arc` keeps the address from being reused.
struct CachedKernel {
    tables: Arc<ChipTables>,
    sums: CudaSlice<u8>,
}

/// `ChipKernel` of the kernels: where one kernel's sums are.
#[repr(C)]
#[derive(Clone, Copy)]
struct ChipKernelRef {
    sums: u64,
    groups: u32,
    log2_up: u32,
}

/// The chip kernels on the device, least recently used first. A Doppler shift that moves
/// on selects new kernels for as long as a run lasts, so the bytes are limited. A render
/// call holds what it reads, so evicting a kernel never takes it from a block in flight.
struct KernelCache {
    limit: u64,
    entries: Vec<Arc<CachedKernel>>,
}

impl KernelCache {
    fn get(&mut self, tables: &Arc<ChipTables>) -> Option<Arc<CachedKernel>> {
        let i = self
            .entries
            .iter()
            .position(|k| Arc::ptr_eq(&k.tables, tables))?;
        let k = self.entries.remove(i);
        self.entries.push(Arc::clone(&k));
        Some(k)
    }

    /// Bytes of the tables held.
    fn bytes(&self) -> u64 {
        self.entries.iter().map(|k| k.sums.len() as u64).sum()
    }

    /// Makes room for `bytes`, or says that they never fit.
    fn make_room(&mut self, bytes: u64) -> bool {
        if bytes > self.limit {
            return false;
        }
        while self.bytes() + bytes > self.limit {
            self.entries.remove(0);
        }
        true
    }
}

/// One open device.
pub(crate) struct Device {
    _ctx: Arc<CudaContext>,
    _module: Arc<CudaModule>,
    f: Functions,
    streams: Vec<Arc<CudaStream>>,
    next: AtomicUsize,
    tables: Mutex<Vec<Arc<CachedTables>>>,
    kernels: Mutex<KernelCache>,
    info: DeviceInfo,
}

/// Raw sums on the device, with the stream that produced them.
pub(crate) struct Sums {
    acc: CudaSlice<i64>,
    len: usize,
    stream: Arc<CudaStream>,
}

/// A block's samples after the receiver stages without state, with the stream that
/// computes them.
pub(crate) struct Front {
    x: CudaSlice<f32>,
    take: usize,
    first: SampleIndex,
    stream: Arc<CudaStream>,
}

impl Front {
    pub(crate) fn len(&self) -> usize {
        self.take
    }

    pub(crate) fn first(&self) -> SampleIndex {
        self.first
    }
}

impl Sums {
    pub(crate) fn len(&self) -> usize {
        self.len
    }

    pub(crate) fn copy_from_host(&mut self, src: &[i64]) -> Result<(), CudaError> {
        if src.len() != 2 * self.len {
            return Err(CudaError::Argument("upload length"));
        }
        self.stream.memcpy_htod(src, &mut self.acc)?;
        self.stream.synchronize()?;
        Ok(())
    }

    pub(crate) fn copy_to_host(&self, dst: &mut [i64]) -> Result<(), CudaError> {
        if dst.len() != 2 * self.len {
            return Err(CudaError::Argument("download length"));
        }
        self.stream.memcpy_dtoh(&self.acc, dst)?;
        self.stream.synchronize()?;
        Ok(())
    }

    pub(crate) fn download(&self) -> Result<Vec<i64>, CudaError> {
        if self.len == 0 {
            return Ok(Vec::new());
        }
        let v = self.stream.clone_dtoh(&self.acc.slice(..2 * self.len))?;
        Ok(v)
    }
}

/// Uploads plain `#[repr(C)]` data as bytes (at least 8, so an empty slice still
/// gets a valid device pointer that the kernel never reads).
fn upload<T: Copy>(stream: &Arc<CudaStream>, data: &[T]) -> Result<CudaSlice<u8>, DriverError> {
    let bytes = std::mem::size_of_val(data);
    if bytes == 0 {
        return stream.clone_htod(&[0u8; 8]);
    }
    // SAFETY: T is one of the work-list element types, f32, u64 or i64: plain data
    // with explicit padding fields and no pointers, so all `bytes` bytes behind the
    // slice are initialized and valid as u8 for the slice's lifetime.
    let raw = unsafe { std::slice::from_raw_parts(data.as_ptr().cast::<u8>(), bytes) };
    stream.clone_htod(raw)
}

fn grid(threads: u64) -> Result<LaunchConfig, CudaError> {
    let blocks = threads.div_ceil(u64::from(BLOCK_THREADS));
    let blocks = u32::try_from(blocks.max(1)).map_err(|_| CudaError::Argument("grid too large"))?;
    Ok(LaunchConfig {
        grid_dim: (blocks, 1, 1),
        block_dim: (BLOCK_THREADS, 1, 1),
        shared_mem_bytes: 0,
    })
}

/// The lowest nonzero per-thread flag, if any.
fn first_flag(flags: &[u64]) -> Option<u64> {
    flags.iter().copied().find(|&f| f != 0)
}

impl Device {
    pub(crate) fn new(ordinal: usize) -> Result<Self, Unavailable> {
        let driver = driver_version()?;
        // cudarc panics on a symbol missing from the driver; turn that into a clean
        // fallback too.
        catch_unwind(|| Self::open(ordinal, driver))
            .unwrap_or_else(|_| Err(Unavailable::Driver("the CUDA driver API panicked".into())))
    }

    fn open(ordinal: usize, driver: i32) -> Result<Self, Unavailable> {
        sys_init()?;
        let count = device_count()?;
        if ordinal >= count {
            return Err(Unavailable::NoDevice { ordinal, count });
        }
        let ctx = CudaContext::new(ordinal).map_err(unavailable)?;
        let info = info_of(&ctx, driver).map_err(unavailable)?;
        let module = ctx
            .load_module(Ptx::from_binary(FATBIN.to_vec()))
            .map_err(|e| {
                Unavailable::Driver(format!(
                    "loading the kernels for {} failed ({e}); the fatbin has sm_75 and sm_86 code and compute_86 PTX",
                    info.describe()
                ))
            })?;
        let load = |name: &str| module.load_function(name).map_err(unavailable);
        let f = Functions {
            render: load("iq_render")?,
            noise: load("iq_noise")?,
            front: load("iq_front")?,
            decimate: load("iq_decimate")?,
            agc: load("iq_agc")?,
            adc: load("iq_adc")?,
            unquantized: load("iq_unquantized")?,
            port: load("iq_port")?,
            test_sincos: load("iq_test_sincos")?,
            test_ln: load("iq_test_ln")?,
            test_poly: load("iq_test_poly")?,
            test_round: load("iq_test_round")?,
        };
        let stream = ctx.default_stream();
        Self::fill_constants(&module, &stream).map_err(unavailable)?;
        stream.synchronize().map_err(unavailable)?;
        let streams = (0..STREAMS)
            .map(|_| ctx.new_stream())
            .collect::<Result<Vec<_>, _>>()
            .map_err(unavailable)?;
        Ok(Self {
            _ctx: ctx,
            _module: module,
            f,
            streams,
            next: AtomicUsize::new(0),
            tables: Mutex::new(Vec::new()),
            kernels: Mutex::new(KernelCache {
                limit: KERNEL_CACHE_BYTES,
                entries: Vec::new(),
            }),
            info,
        })
    }

    /// Copies the Rust sin table and Farrow matrix into the kernels' constant memory,
    /// so both backends read the same bits.
    fn fill_constants(
        module: &Arc<CudaModule>,
        stream: &Arc<CudaStream>,
    ) -> Result<(), DriverError> {
        let farrow: Vec<f32> = FARROW.iter().flatten().copied().collect();
        for (name, values) in [("SIN_TABLE", &SIN_TABLE[..]), ("FARROW", &farrow[..])] {
            let mut global = module.get_global(name, stream)?;
            // SAFETY: the symbol is a `__constant__ float` array of exactly
            // `values.len()` elements (iqsim.cu), so viewing its bytes as that many f32
            // stays in bounds.
            let mut view = unsafe { global.transmute_mut::<f32>(values.len()) }
                .ok_or(DriverError(sys::CUresult::CUDA_ERROR_INVALID_VALUE))?;
            stream.memcpy_htod(values, &mut view)?;
        }
        Ok(())
    }

    pub(crate) fn info(&self) -> &DeviceInfo {
        &self.info
    }

    fn stream(&self) -> Arc<CudaStream> {
        self.stream_for(None)
    }

    /// Stream `pin` (modulo the stream count), or the next one in round robin.
    fn stream_for(&self, pin: Option<usize>) -> Arc<CudaStream> {
        let i =
            pin.unwrap_or_else(|| self.next.fetch_add(1, Ordering::Relaxed)) % self.streams.len();
        Arc::clone(&self.streams[i])
    }

    /// Streams this device created.
    pub(crate) fn stream_count(&self) -> usize {
        self.streams.len()
    }

    /// (free, total) device memory, bytes, as the driver reports it now.
    pub(crate) fn memory(&self) -> Result<(u64, u64), CudaError> {
        let (free, total) = self._ctx.mem_get_info()?;
        Ok((free as u64, total as u64))
    }

    fn tables(
        &self,
        stream: &Arc<CudaStream>,
        arena: &Arc<EdgeTableArena>,
    ) -> Result<Arc<CachedTables>, DriverError> {
        let mut cache = self.tables.lock().expect("table cache lock");
        if let Some(t) = cache.iter().find(|t| Arc::ptr_eq(&t.arena, arena)) {
            return Ok(Arc::clone(t));
        }
        let t = Arc::new(CachedTables {
            arena: Arc::clone(arena),
            headers: upload(stream, &arena.headers)?,
            points: upload(stream, &arena.points)?,
        });
        // At most 8 × 8 MiB remains cached inside the context reserve.
        // Larger arenas live only for their budgeted render call.
        if t.headers.len() + t.points.len() > (8 << 20) {
            return Ok(t);
        }
        if cache.len() >= TABLE_CACHE {
            cache.remove(0);
        }
        cache.push(Arc::clone(&t));
        Ok(t)
    }

    /// The device copy of a chip kernel's tables, uploaded unless it is still there.
    fn kernel(
        &self,
        stream: &Arc<CudaStream>,
        tables: &Arc<ChipTables>,
    ) -> Result<Arc<CachedKernel>, DriverError> {
        let mut cache = self.kernels.lock().expect("kernel cache lock");
        if let Some(k) = cache.get(tables) {
            return Ok(k);
        }
        let keep = cache.make_room(std::mem::size_of_val(tables.sums()) as u64);
        let k = Arc::new(CachedKernel {
            tables: Arc::clone(tables),
            sums: upload(stream, tables.sums())?,
        });
        if keep {
            cache.entries.push(Arc::clone(&k));
        }
        Ok(k)
    }

    /// Sets the most bytes of chip kernels kept on the device, for tests.
    pub(crate) fn set_kernel_cache_limit(&self, limit: u64) {
        let mut cache = self.kernels.lock().expect("kernel cache lock");
        cache.limit = limit;
        cache.make_room(0);
    }

    /// Chip kernels on the device and their bytes.
    pub(crate) fn kernel_cache(&self) -> (usize, u64) {
        let cache = self.kernels.lock().expect("kernel cache lock");
        (cache.entries.len(), cache.bytes())
    }

    /// Renders a validated work list (contracts §5.2, §23.3): into raw sums from zero
    /// when `onto` is `None`, otherwise onto a copy of `onto` (2·len values), adding
    /// path by path with checked adds as the CPU backend adds into its caller's sum.
    pub(crate) fn render(
        &self,
        work: &BlockWorkList,
        chunk: u64,
        onto: Option<&[i64]>,
        pin: Option<usize>,
    ) -> Result<Sums, CudaError> {
        let stream = self.stream_for(pin);
        let len = work.len;
        let n = usize::try_from(len).map_err(|_| CudaError::Argument("block too long"))?;
        let chunk = chunk.max(1);
        let tables = self.tables(&stream, &work.tables)?;
        let paths = upload(&stream, &work.paths)?;
        let cw = upload(&stream, &work.cw)?;
        let trains = upload(&stream, &work.trains)?;
        let pulses = upload(&stream, &work.pulses)?;
        let continuous = upload(&stream, &work.continuous)?;
        let wheaders = upload(&stream, &work.windows.headers)?;
        let wsamples = upload(&stream, &work.windows.samples)?;
        let chips = upload(&stream, &work.windows.chips)?;
        let chip_words = upload(&stream, &work.windows.chip_words)?;
        // Both the tables and the guards of their addresses live until the kernel is done:
        // the guards order it after the uploads, which other streams may have made.
        let resident = work
            .windows
            .kernels
            .iter()
            .map(|k| self.kernel(&stream, k))
            .collect::<Result<Vec<_>, _>>()?;
        let (kernels, guards): (Vec<_>, Vec<_>) = resident
            .iter()
            .map(|k| {
                let (sums, guard) = k.sums.device_ptr(&stream);
                let kernel = ChipKernelRef {
                    sums,
                    groups: k.tables.groups() as u32,
                    log2_up: k.tables.log2_up(),
                };
                (kernel, guard)
            })
            .unzip();
        let kernels = upload(&stream, &kernels)?;
        let npaths =
            u32::try_from(work.paths.len()).map_err(|_| CudaError::Argument("too many paths"))?;
        let threads = len.div_ceil(chunk);
        let (mut acc, accumulate) = match onto {
            Some(init) if !init.is_empty() => {
                if init.len() != 2 * n {
                    return Err(CudaError::Argument("accumulator length differs"));
                }
                (stream.clone_htod(init)?, 1u32)
            }
            _ => (stream.alloc_zeros::<i64>(2 * n.max(1))?, 0u32),
        };
        let mut err = stream.alloc_zeros::<u64>(threads.max(1) as usize)?;
        let lsb = work.target.lsb_per_volt;
        let mut b = stream.launch_builder(&self.f.render);
        b.arg(&paths)
            .arg(&npaths)
            .arg(&cw)
            .arg(&trains)
            .arg(&pulses)
            .arg(&continuous)
            .arg(&tables.headers)
            .arg(&tables.points)
            .arg(&wheaders)
            .arg(&wsamples)
            .arg(&chips)
            .arg(&chip_words)
            .arg(&kernels)
            .arg(&len)
            .arg(&chunk)
            .arg(&lsb)
            .arg(&accumulate)
            .arg(&mut acc)
            .arg(&mut err);
        // SAFETY: the arguments match `iq_render`'s signature in order and type. The
        // work list passed `validate()`, so every index the kernel follows (emissions,
        // trains, pulses, tables, table points, windows, their chips and kernels, and the
        // Farrow taps) is inside the uploaded arrays. `kernels` holds the addresses of the
        // tables in `resident`, with the dimensions that `validate()` checked. acc holds 2·len values and err one per thread
        // (⌈len/chunk⌉; the kernel returns early on any thread past that count).
        unsafe { b.launch(grid(threads)?) }?;
        drop(guards);
        // This waits for the kernel, so nothing it reads goes away before it ends.
        let errs = stream.clone_dtoh(&err)?;
        drop(resident);
        if let Some(e) = first_flag(&errs) {
            let k = e & 0xFFFF_FFFF;
            return Err(CudaError::Render(match e >> 32 {
                1 => RenderError::Contribution { k },
                _ => RenderError::Overflow { k },
            }));
        }
        Ok(Sums {
            acc,
            len: n,
            stream,
        })
    }

    pub(crate) fn upload_sums(&self, acc: &[i64], pin: Option<usize>) -> Result<Sums, CudaError> {
        let stream = self.stream_for(pin);
        let len = acc.len() / 2;
        let buf = if acc.is_empty() {
            stream.alloc_zeros::<i64>(2)?
        } else {
            stream.clone_htod(acc)?
        };
        Ok(Sums {
            acc: buf,
            len,
            stream,
        })
    }

    /// The receiver stages without state (0–4) of the first `take` samples (contracts
    /// §5.4, §23.4): volts, gain, noise, LO and IQ. It waits for nothing on the device.
    pub(crate) fn front(
        &self,
        sums: &Sums,
        take: usize,
        front: &ReceiverFront,
        first: SampleIndex,
        clock: &dyn ClockMap,
    ) -> Result<Front, CudaError> {
        let c = front.constants();
        let stream = &sums.stream;
        let n = take as u64;
        let mut x = stream.alloc_zeros::<f32>(2 * take.max(1))?;

        // Stages 0–4.
        let (use_gain, gain) = c.gain.map_or((0u32, 1.0f32), |g| (1, g));
        let (use_noise, white, taps, ntaps) = match &c.noise {
            Some(nc) if take > 0 => {
                let count = n + nc.taps.len() as u64 - 1;
                // The CPU draws noise(first + j) for j < count: the same overflow check.
                first.checked_add(count - 1).map_err(ChainError::Time)?;
                let mut white = stream.alloc_zeros::<f32>(2 * count as usize)?;
                let mut b = stream.launch_builder(&self.f.noise);
                let first_i = first.get();
                b.arg(&nc.key[0])
                    .arg(&nc.key[1])
                    .arg(&first_i)
                    .arg(&count)
                    .arg(&mut white);
                // SAFETY: matches `iq_noise`; white holds 2·count floats.
                unsafe { b.launch(grid(count)?) }?;
                let taps = stream.clone_htod(&nc.taps)?;
                (1u32, white, taps, nc.taps.len() as u32)
            }
            _ => (
                0,
                stream.alloc_zeros::<f32>(2)?,
                stream.alloc_zeros::<f32>(1)?,
                0,
            ),
        };
        let (use_lo, lo) = match front.lo_phases(first, take, clock)? {
            Some(p) if !p.is_empty() => (1u32, stream.clone_htod(&p)?),
            _ => (0, stream.alloc_zeros::<u64>(1)?),
        };
        let (use_iq, iq) = c.iq.map_or((0u32, [0.0f32; 4]), |v| (1, v));
        if take > 0 {
            let mut b = stream.launch_builder(&self.f.front);
            b.arg(&sums.acc)
                .arg(&n)
                .arg(&c.lsb_per_volt)
                .arg(&use_gain)
                .arg(&gain)
                .arg(&use_noise)
                .arg(&white)
                .arg(&taps)
                .arg(&ntaps)
                .arg(&use_lo)
                .arg(&lo)
                .arg(&use_iq)
                .arg(&iq[0])
                .arg(&iq[1])
                .arg(&iq[2])
                .arg(&iq[3])
                .arg(&mut x);
            // SAFETY: matches `iq_front`. acc holds ≥ 2·take values; with noise, white
            // holds take + ntaps − 1 samples, so k + m stays inside; lo holds take
            // phases when the LO stage is on.
            unsafe { b.launch(grid(n)?) }?;
        }
        Ok(Front {
            x,
            take,
            first,
            stream: Arc::clone(stream),
        })
    }

    /// The rest of the virtual-receiver chain, with the channel's state (contracts §5.4,
    /// §23.4). Block `block` must be the next one `state` accepts.
    pub(crate) fn finalize_receiver(
        &self,
        front: Front,
        state: &mut ReceiverChannelState,
        block: u64,
    ) -> Result<ChannelOutput, CudaError> {
        let Front {
            x,
            take,
            first,
            stream,
        } = front;
        state.check_next(block, first)?;
        let c = state.constants();
        let hist = state.history();
        let stream = &stream;
        let n = take as u64;

        // Stage 5: decimation with the owner's history.
        let (first_out, nout) = state.output_span(first, n)?;
        let mut new_hist = hist.decimation.clone();
        let y = match &c.decimation {
            Some((m, dtaps)) => {
                let m = u64::from(*m);
                let h = hist.decimation.len();
                first_out
                    .checked_mul(m)
                    .ok_or(ChainError::Time(TimeError::IndexOverflow))?;
                let hbuf = upload(stream, &hist.decimation)?;
                let tbuf = stream.clone_htod(dtaps)?;
                let mut out = stream.alloc_zeros::<f32>(2 * (nout as usize).max(1))?;
                if nout > 0 {
                    let mut b = stream.launch_builder(&self.f.decimate);
                    let hlen = h as u64;
                    let nt = dtaps.len() as u32;
                    let first_i = first.get();
                    b.arg(&hbuf)
                        .arg(&hlen)
                        .arg(&x)
                        .arg(&tbuf)
                        .arg(&nt)
                        .arg(&m)
                        .arg(&first_i)
                        .arg(&first_out)
                        .arg(&nout)
                        .arg(&mut out);
                    // SAFETY: matches `iq_decimate`. Output j reads buf[pos − k] for
                    // k < ntaps = h + 1 with pos = h + (first_out + j)·m − first, which
                    // lies in [h, h + take), so every index is in the history or in x.
                    unsafe { b.launch(grid(nout)?) }?;
                }
                // The new history: the last h of history ++ x.
                if take >= h {
                    let tail = stream.clone_dtoh(&x.slice(2 * (take - h)..2 * take))?;
                    new_hist = tail.as_chunks::<2>().0.to_vec();
                } else if take > 0 {
                    let all = stream.clone_dtoh(&x.slice(..2 * take))?;
                    new_hist.drain(..take);
                    new_hist.extend_from_slice(all.as_chunks::<2>().0);
                }
                out
            }
            None => x,
        };
        let mut y = y;

        // Stage 6: AGC, sequential.
        let mut agc_state = [hist.agc_gain, hist.agc_power];
        if let Some([t2, alpha, beta, gmin, gmax]) = c.agc
            && nout > 0
        {
            let mut st = stream.clone_htod(&agc_state)?;
            let mut b = stream.launch_builder(&self.f.agc);
            b.arg(&mut y)
                .arg(&nout)
                .arg(&t2)
                .arg(&alpha)
                .arg(&beta)
                .arg(&gmin)
                .arg(&gmax)
                .arg(&mut st);
            // SAFETY: matches `iq_agc`; y holds nout samples, st two floats.
            unsafe { b.launch(grid(1)?) }?;
            let v = stream.clone_dtoh(&st)?;
            agc_state = [v[0], v[1]];
        }

        // Stage 7 and the output format.
        let threads = nout.div_ceil(CONVERT_CHUNK).max(1);
        let mut flags = stream.alloc_zeros::<u64>(threads as usize)?;
        let comps = 2 * (nout as usize).max(1);
        let cf32 = u32::from(c.output == OutputFormat::Cf32);
        let mut out16 = stream.alloc_zeros::<i16>(if cf32 == 0 { comps } else { 1 })?;
        let mut out32 = stream.alloc_zeros::<f32>(if cf32 == 1 { comps } else { 1 })?;
        let mut clipped = 0u64;
        if nout > 0 {
            match c.adc {
                Some((bits, scale)) => {
                    let mut clips = stream.alloc_zeros::<u64>(threads as usize)?;
                    let mut b = stream.launch_builder(&self.f.adc);
                    b.arg(&y)
                        .arg(&nout)
                        .arg(&CONVERT_CHUNK)
                        .arg(&bits)
                        .arg(&scale)
                        .arg(&cf32)
                        .arg(&mut out16)
                        .arg(&mut out32)
                        .arg(&mut clips)
                        .arg(&mut flags);
                    // SAFETY: matches `iq_adc`; y holds nout samples, the selected
                    // output 2·nout components, clips and flags one per thread.
                    unsafe { b.launch(grid(threads)?) }?;
                    clipped = stream.clone_dtoh(&clips)?.iter().sum();
                }
                None => {
                    let mut b = stream.launch_builder(&self.f.unquantized);
                    b.arg(&y)
                        .arg(&nout)
                        .arg(&CONVERT_CHUNK)
                        .arg(&c.inv_fs)
                        .arg(&mut out32)
                        .arg(&mut flags);
                    // SAFETY: matches `iq_unquantized`; sizes as above (cf32 output is
                    // guaranteed: sc16 needs the ADC, checked by the chain's config).
                    unsafe { b.launch(grid(threads)?) }?;
                }
            }
            if first_flag(&stream.clone_dtoh(&flags)?).is_some() {
                return Err(ChainError::NonFinite.into());
            }
        }
        let samples = if nout == 0 {
            match c.output {
                OutputFormat::Ci16 => Samples::Ci16(Vec::new()),
                OutputFormat::Cf32 => Samples::Cf32(Vec::new()),
            }
        } else if cf32 == 1 {
            Samples::Cf32(stream.clone_dtoh(&out32)?)
        } else {
            Samples::Ci16(stream.clone_dtoh(&out16)?)
        };
        let output = ChannelOutput {
            first_index: first_out,
            samples,
            clipped,
        };
        let history = ChainHistory {
            decimation: new_hist,
            agc_gain: agc_state[0],
            agc_power: agc_state[1],
        };
        Ok(state.commit_external(block, first, n, history, output)?)
    }

    /// The antenna-port conversion on the device (contracts §5.5).
    pub(crate) fn finalize_port(
        &self,
        sums: &Sums,
        take: usize,
        format: OutputFormat,
    ) -> Result<Samples, CudaError> {
        let stream = &sums.stream;
        if take == 0 {
            return Ok(match format {
                OutputFormat::Ci16 => Samples::Ci16(Vec::new()),
                OutputFormat::Cf32 => Samples::Cf32(Vec::new()),
            });
        }
        let n = take as u64;
        let threads = n.div_ceil(CONVERT_CHUNK);
        let cf32 = u32::from(format == OutputFormat::Cf32);
        let mut flags = stream.alloc_zeros::<u64>(threads as usize)?;
        let mut out16 = stream.alloc_zeros::<i16>(if cf32 == 0 { 2 * take } else { 1 })?;
        let mut out32 = stream.alloc_zeros::<f32>(if cf32 == 1 { 2 * take } else { 1 })?;
        let mut b = stream.launch_builder(&self.f.port);
        b.arg(&sums.acc)
            .arg(&n)
            .arg(&CONVERT_CHUNK)
            .arg(&cf32)
            .arg(&mut out16)
            .arg(&mut out32)
            .arg(&mut flags);
        // SAFETY: matches `iq_port`; acc holds ≥ 2·take values, the selected output
        // 2·take components and flags one per thread.
        unsafe { b.launch(grid(threads)?) }?;
        if let Some(f) = first_flag(&stream.clone_dtoh(&flags)?) {
            return Err(PortError::Clip {
                k: ((f >> 8) - 1) as usize,
            }
            .into());
        }
        Ok(if cf32 == 1 {
            Samples::Cf32(stream.clone_dtoh(&out32)?)
        } else {
            Samples::Ci16(stream.clone_dtoh(&out16)?)
        })
    }

    pub(crate) fn sincos_many(&self, phases: &[u64]) -> Result<Vec<(f32, f32)>, CudaError> {
        let stream = self.stream();
        let n = phases.len() as u64;
        let input = upload(&stream, phases)?;
        let mut out = stream.alloc_zeros::<f32>(2 * phases.len().max(1))?;
        let mut b = stream.launch_builder(&self.f.test_sincos);
        b.arg(&input).arg(&n).arg(&mut out);
        // SAFETY: matches `iq_test_sincos`; n inputs, 2·n outputs.
        unsafe { b.launch(grid(n)?) }?;
        let v = stream.clone_dtoh(&out)?;
        Ok(v.as_chunks::<2>()
            .0
            .iter()
            .take(phases.len())
            .map(|p| (p[0], p[1]))
            .collect())
    }

    pub(crate) fn ln_many(&self, x: &[f32]) -> Result<Vec<f32>, CudaError> {
        let stream = self.stream();
        let n = x.len() as u64;
        let input = upload(&stream, x)?;
        let mut out = stream.alloc_zeros::<f32>(x.len().max(1))?;
        let mut b = stream.launch_builder(&self.f.test_ln);
        b.arg(&input).arg(&n).arg(&mut out);
        // SAFETY: matches `iq_test_ln`; n inputs, n outputs.
        unsafe { b.launch(grid(n)?) }?;
        let mut v = stream.clone_dtoh(&out)?;
        v.truncate(x.len());
        Ok(v)
    }

    pub(crate) fn noise_many(
        &self,
        key: [u32; 2],
        first: u64,
        count: usize,
    ) -> Result<Vec<(f32, f32)>, CudaError> {
        let stream = self.stream();
        let n = count as u64;
        let mut out = stream.alloc_zeros::<f32>(2 * count.max(1))?;
        let mut b = stream.launch_builder(&self.f.noise);
        b.arg(&key[0])
            .arg(&key[1])
            .arg(&first)
            .arg(&n)
            .arg(&mut out);
        // SAFETY: matches `iq_noise`; 2·count outputs.
        unsafe { b.launch(grid(n)?) }?;
        let v = stream.clone_dtoh(&out)?;
        Ok(v.as_chunks::<2>()
            .0
            .iter()
            .take(count)
            .map(|p| (p[0], p[1]))
            .collect())
    }

    pub(crate) fn poly_many(
        &self,
        cases: &[([u64; 8], u64, u64)],
    ) -> Result<Vec<crate::PolyResult>, CudaError> {
        if cases.iter().any(|&(_, k, from)| from > k) {
            return Err(CudaError::Argument("a cursor cannot step backwards"));
        }
        let stream = self.stream();
        let n = cases.len() as u64;
        let regs: Vec<[u64; 8]> = cases.iter().map(|c| c.0).collect();
        let ks: Vec<u64> = cases.iter().map(|c| c.1).collect();
        let froms: Vec<u64> = cases.iter().map(|c| c.2).collect();
        let r = upload(&stream, &regs)?;
        let k = upload(&stream, &ks)?;
        let f = upload(&stream, &froms)?;
        let mut out = stream.alloc_zeros::<u64>(4 * cases.len().max(1))?;
        let mut b = stream.launch_builder(&self.f.test_poly);
        b.arg(&r).arg(&k).arg(&f).arg(&n).arg(&mut out);
        // SAFETY: matches `iq_test_poly`; n cases, 4·n outputs.
        unsafe { b.launch(grid(n)?) }?;
        let v = stream.clone_dtoh(&out)?;
        Ok(v.as_chunks::<4>()
            .0
            .iter()
            .take(cases.len())
            .map(|w| ([w[0], w[1]], [w[2], w[3]]))
            .collect())
    }

    pub(crate) fn round_many(&self, x: &[f32]) -> Result<Vec<Option<i64>>, CudaError> {
        let stream = self.stream();
        let n = x.len() as u64;
        let input = upload(&stream, x)?;
        let mut out = stream.alloc_zeros::<i64>(x.len().max(1))?;
        let mut ok = stream.alloc_zeros::<u32>(x.len().max(1))?;
        let mut b = stream.launch_builder(&self.f.test_round);
        b.arg(&input).arg(&n).arg(&mut out).arg(&mut ok);
        // SAFETY: matches `iq_test_round`; n inputs, n outputs each.
        unsafe { b.launch(grid(n)?) }?;
        let v = stream.clone_dtoh(&out)?;
        let o = stream.clone_dtoh(&ok)?;
        Ok(v.into_iter()
            .zip(o)
            .take(x.len())
            .map(|(v, ok)| (ok == 1).then_some(v))
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use std::mem::{offset_of, size_of};

    use iqsim_worklist::{
        AmplitudePoly, ChipWindow, EdgeTableHeader, PathSegment, Pulse, SourceWindowHeader,
    };

    /// The kernels read these offsets (struct definitions in iqsim.cu).
    #[test]
    fn layout_matches_the_kernels() {
        assert_eq!(size_of::<PathSegment>(), 248);
        assert_eq!(offset_of!(PathSegment, delay), 0);
        assert_eq!(offset_of!(PathSegment, coord), 64);
        assert_eq!(offset_of!(PathSegment, phase), 128);
        assert_eq!(offset_of!(PathSegment, block), 192);
        assert_eq!(offset_of!(PathSegment, amplitude), 200);
        assert_eq!(offset_of!(AmplitudePoly, inv_len), 16);
        assert_eq!(offset_of!(PathSegment, target), 220);
        assert_eq!(offset_of!(PathSegment, coord_units), 224);
        assert_eq!(offset_of!(PathSegment, coord_source), 228);
        assert_eq!(offset_of!(PathSegment, emission), 232);
        assert_eq!(offset_of!(PathSegment, first), 240);
        assert_eq!(offset_of!(PathSegment, len), 244);
        assert_eq!(size_of::<Pulse>(), 32);
        assert_eq!(offset_of!(Pulse, fall_start), 8);
        assert_eq!(offset_of!(Pulse, amplitude), 16);
        assert_eq!(offset_of!(Pulse, rise_table), 20);
        assert_eq!(offset_of!(Pulse, fall_table), 24);
        assert_eq!(size_of::<EdgeTableHeader>(), 40);
        assert_eq!(offset_of!(EdgeTableHeader, first), 8);
        assert_eq!(offset_of!(EdgeTableHeader, len), 12);
        assert_eq!(offset_of!(EdgeTableHeader, log2_res), 16);
        assert_eq!(offset_of!(EdgeTableHeader, plateau), 24);
        assert_eq!(offset_of!(EdgeTableHeader, peak), 32);
        assert_eq!(size_of::<SourceWindowHeader>(), 24);
        assert_eq!(offset_of!(SourceWindowHeader, log2_up), 8);
        assert_eq!(offset_of!(SourceWindowHeader, form), 12);
        assert_eq!(offset_of!(SourceWindowHeader, peak), 16);
        assert_eq!(size_of::<ChipWindow>(), 32);
        assert_eq!(offset_of!(ChipWindow, first_word), 8);
        assert_eq!(offset_of!(ChipWindow, chips), 12);
        assert_eq!(offset_of!(ChipWindow, newest), 16);
        assert_eq!(offset_of!(ChipWindow, branch), 20);
        assert_eq!(offset_of!(ChipWindow, kernel), 24);
    }
}
