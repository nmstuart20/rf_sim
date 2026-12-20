<!-- Full handoff, moved verbatim from docs/progress.md on 2026-12-19. Summary and current open questions: docs/progress.md. -->

## Prompt 20 — CUDA backend (2026-12-19)

Machine: RHEL 9.8, Intel i7-9700KF (8 cores), NVIDIA RTX 3060 (sm_86, 12 GB) and GTX 1660 SUPER (sm_75, 6 GB), driver 615.71.09 (CUDA 13.4), CUDA toolkit 13.4.92.

**Built**

- **`iqsim-render-cuda`** behind its `cuda` feature (`iqsim-cli/cuda` enables it), contracts §23:
  - `build.rs` compiles `src/kernels/iqsim.cu` into one fatbin: SASS for sm_75 and sm_86, plus compute_86 PTX. The flags are `--fmad=false -ftz=false -prec-div=true -prec-sqrt=true -Werror all-warnings`, with no fast math. It embeds the fatbin with `include_bytes!` and records its SHA-256, the toolkit release and the flags. A missing nvcc fails the build, and the message says to install CUDA 13.x or set `NVCC`/`CUDA_HOME`, and that only the build needs it. Without the feature, the crate builds without nvcc and reports `NotBuilt`.
  - The kernels port the iqsim-core arithmetic line by line:
    - the 128-bit Newton-form delay, coordinate and phase cursors (one jump to the chunk start, then 128-bit steps);
    - sincos with its table in `__constant__` memory, uploaded from the Rust table;
    - `ln`, Philox4x32-10, `radius_uniform` and Box-Muller;
    - f32 → i64 ties-even with the range check, and checked i64 adds;
    - band-limited edge tables in global memory, with the pulse-train narrowing;
    - the 6-tap Farrow resampler of IQ-file windows (`FARROW` in constant memory);
    - the amplitude Horner evaluation.

    Each thread owns a chunk of samples (default 32) and accumulates every path in i64, with no atomics. Errors report the lowest failing chunk's first failing sample, like the CPU.
  - Finalization kernels:
    - the antenna port (sc16 `round_shift` 25 with first-clip error, or cf32 ×2⁻⁴⁰);
    - the receiver chain: gain, Philox noise with its colouring taps, LO rotation by host-computed exact phases, IQ, decimation with carried history, sequential AGC, then ADC to ci16/cf32 or unquantized cf32.
  - Host side (`src/device.rs`, the only module with `unsafe`; the crate is `deny(unsafe_code)`):
    - cudarc 0.19 with `dynamic-loading`, a context and the module per device, and 4 streams in round robin;
    - a small cache of uploaded edge-table and window arenas, keyed by `Arc` identity;
    - a layout test (`offset_of!`) matching the kernels' `static_assert`s.

    Driver start-up is guarded: `is_culib_present` comes first, then `catch_unwind` around calls that panic on missing symbols, and a check for driver version ≥ 13.0.
  - Public API:
    - `probe()`, `build_info()`, `fatbin()`;
    - `CudaBackend::{new, with_chunk_len, render_sums, upload_sums, finalize_port, finalize_receiver}` and `DeviceSums::download`;
    - `impl Backend for CudaBackend`, which adds onto a copy of the caller's accumulator on the device, path by path with checked adds, exactly like the CPU backend;
    - primitive test entry points (`sincos_many`, `ln_many`, `noise_many`, `poly_many`, `round_many`);
    - `BackendRequest` (`auto|cpu|cuda|cuda:N`) and `select()`, where `Auto` falls back with the reason.
- **iqsim-receiver**: `ChainConstants`, `NoiseConstants` and `ChainHistory`, plus `ReceiverChannelState::{constants, history, check_next, lo_phases, output_span, commit_external}`. With these, a GPU finalizes a block with the state's own history. The state checks order, gap, history shape and output span, and commits atomically. CPU and GPU blocks can interleave on one channel. Stage 3 was factored into `lo_rotation` (no behavior change).
- **iqsim-render**: `RenderError::Device { code }` for a driver failure inside `Backend::render`.
- **Runtime, manifest and CLI**:
  - `RunOptions` gained `backend: Option<RunBackend>` and is no longer `Copy`. `RunOptions::with_threads(n)` replaces the struct literal in tests.
  - `render_all` runs the scheduler with that backend.
  - `register_cuda_build` adds `features: ["cuda"]` and `build.cuda {toolkit, fatbin_sha256, architectures}` to `build_identity()`. This implements the user's prompt 19 decision.
  - `BackendRecord` gained `device` and `fallback`. All new fields are omitted when absent, so the schema stays at 3 and default manifests are unchanged.
  - `sim run|replay --backend auto|cpu|cuda|cuda:N` (default `auto`) logs the device or the fallback on stderr. A malformed value exits 2; an unusable requested GPU exits 1. `sim backend [--json]` reports the build, fatbin, devices and default.
- **xtask**:
  - `gpu-test` skips without nvcc. Otherwise it runs clippy and rustdoc with the feature, the GPU equivalence tests on every device, the CLI tests with the feature, and the throughput report.
  - `package --cuda` builds the default `sim` and then `sim-cuda` (`--features cuda`), and ships **both binaries in the one `iqsim` tarball and RPM**, as the user decided (see below). The spec takes `iqsim_cuda` to list `/usr/bin/sim-cuda`. It ships the fatbin copy, extends BUILD-INFO with per-binary features, the `sim-cuda` hash, the toolkit (build time only), fatbin hash, architectures, flags and the runtime driver prerequisite, and checks the `sim-cuda` fallback with every GPU hidden.
  - `container-test --cuda` installs that RPM on a clean UBI 9 container without a driver or network. It checks that `sim` is the default build, the `sim-cuda` fallback and its manifest, replay with `sim-cuda` (and `sim` refusing it), an explicit `--backend cuda` failing, and the quickstart under `sim-cuda`.
  - `container-test` now re-vendors when `vendor/` lacks a locked crate.
  - Package licenses come from `cargo metadata --all-features`, so cudarc and libloading are included.
- **Docs**: contracts §23 is new. §1.4, §6, §9 (new edge) and §22.2 were updated. `install.md` gained a "GPU rendering with sim-cuda" section (build-time nvcc vs runtime driver, supported GPUs, `--backend`, which binary replays which run) and the `package --cuda` and `container-test --cuda` steps.

**Tests**

- `crates/iqsim-render-cuda/tests/gpu.rs` (13 tests plus the throughput test) runs on each device present and skips with a message when there is none. Bit-exact against the CPU (finalized outputs are compared byte for byte and histories bit for bit, not with float `==`):
  - sincos on every table cell and 10⁶ random phases;
  - `ln` on 4095 subnormals and 10⁶ random values;
  - 750 000 Gaussian pairs at three counter origins, one near 2⁶⁴;
  - 20 000 polynomial jumps and steps;
  - f32 → i64 rounding at ties, at the range edges and on non-finite values;
  - **3000 seeded random work lists** (10.3 M samples, 14 518 path segments; raw-sum SHA-256 `09bf49c6…`). They mix CW, pulse trains with random edge tables, IQ-file windows, partial segments, exact ties, subnormal amplitudes on a 2¹²⁷ scale, wrapping phase and near-headroom sums, on both taps, with CPU thread and chunk counts different from the GPU chunk. For each list the raw sums are compared, and so are port ci16/cf32 from the device finalizer. The `Backend` path adds onto a random existing sum;
  - GPU chunk lengths 1 to `u64::MAX` on one list;
  - overflow and out-of-range contribution errors identical per chunking, and malformed lists refused;
  - an overflow of the caller's sum reported even when a later path cancels it, with the sum left unchanged;
  - **receiver finalization over 2–5 consecutive blocks** of arbitrary lengths (not multiples of the decimation factor), with random chains (noise, free or coupled LO, IQ, decimation, AGC, ADC 2–16 bits with ci16/cf32 or unquantized), on an ideal clock and on a random-walk oscillator. Output, history, clip totals and errors match at every block, and a state alternating CPU and GPU blocks matches too;
  - out-of-order blocks, gaps and a bad `take` leave the state untouched;
  - the port's first clip index.

  Sensitivity: building the kernels with `--fmad=true` fails 6 of these tests, and `-ftz=true` fails 2 (subnormal `ln` and the random lists). So the tests detect both forbidden modes.
- `iqsim-cli/tests/backend.rs`:
  - malformed or duplicate `--backend` exits 2, an unusable GPU exits 1 before writing, and `sim backend` rejects stray arguments;
  - the CPU backend is recorded;
  - the default build has no CUDA (`--backend cuda` fails, `auto` is silent, no feature in the manifest);
  - with the feature: `CUDA_VISIBLE_DEVICES=` falls back with a message and a recorded reason, with identical output. Each GPU gives the same outputs and manifest hash as the CPU, its run replays on the CPU, and the CPU run replays on it.
- `cli.rs` checks the version string with the feature.
- `iqsim-receiver/tests/chain.rs`:
  - `commit_external` refuses out-of-order blocks, a gap, a wrong first index, a short history, an odd component count, a short output and the wrong format, without changing the state. A correct commit continues exactly like `process`;
  - `lo_phases` gives the rotation `process` applies.
- `compute-sanitizer --tool memcheck` on the render, chunking (including `chunk_len = 2⁶³`), receiver, port and error tests: 0 errors.
- xtask unit tests: package flavors and stale-vendor detection.
- By hand:
  - The reference scenario (`examples/reference_modeac.toml`, 2 × 12 M samples) on the CPU, the RTX 3060 and the GTX 1660 gives identical output hashes and the same manifest hash (`c717ced3…` for the final build). Each run replays across backends.
  - `cargo xtask package --cuda` passed: `bin/sim` and `bin/sim-cuda`, both linking only base-OS libraries.
  - `cargo xtask container-test --cuda` passed (UBI 9 x86_64, no driver). The RPM `iqsim` installs `/usr/bin/sim` and `/usr/bin/sim-cuda`. `sim-cuda backend` reports "no NVIDIA CUDA driver (libcuda.so) was found". The run falls back and records it, it replays with `sim-cuda` and `sim` refuses it, `--backend cuda` fails, and the quickstart passes with `SIM=sim-cuda`.
  - Plain `cargo xtask package` still produces only `bin/sim`, with no CUDA lines in BUILD-INFO.
  - `cargo xtask package` (default) still passed.
- No golden hash changed.

**Throughput** (`cargo xtask gpu-test`, release; Msample·path/s, i.e. output samples × paths per second; GPU times include the work-list upload and the sum download):

| block | paths | CPU 1 thread | CPU 8 threads | RTX 3060 | GTX 1660 SUPER |
| --- | --- | --- | --- | --- | --- |
| 65 536 | 16 CW | 34 | 124–210 | 735–804 | 589–601 |
| 262 144 | 64 (CW, 2 pulse trains, 4 IQ-file) | 35 | 175–269 | 2533–2605 | 1798–1821 |
| 1 048 576 | 64 (CW, 3 pulse trains, 1 IQ-file) | 34 | 174–261 | 2728–2735 | 1115–1134 |

The ranges span two `gpu-test` runs. The 8-thread CPU figure moved by up to 1.7× between them, while the single-thread and GPU figures held within 10%. On dense blocks the RTX 3060 is about 10–16× the 8-core CPU, and the GTX 1660 SUPER 4–10×.

End to end, the sparse reference scenario is *slower* on the GPU: 2.55 s against 1.78 s on 8 CPU threads (two runs each). The runtime calls `Backend::render` once per (stream, block) work list, from 8 workers, with a synchronous upload, launch and download each time. The work is a few pulse edges per block, so launch and transfer latency dominate. The kernels pay off on dense blocks (many paths, long blocks, IQ-file sources). Scheduling, batching and device-resident finalization belong to prompt 21.

**Deviations**

- **Device finalization is implemented and tested but not yet scheduled by the runtime.** The pipeline uses `CudaBackend` as a `Backend` (raw sums downloaded and finalized on the host). Prompt 21's multi-GPU scheduler is where channels get owning GPUs and partitions get reduced. `finalize_receiver`/`finalize_port` are the API it will call.
- **LO phases are computed on the host.** The exact modular phase goes through the `ClockMap` trait object (oscillator knot tables, arbitrary maps), and the u64 per sample is uploaded: 8 B per sample of H2D. Porting each ClockMap to the device would duplicate it. Revisit if PCIe budgets matter (prompt 21 budgets PCIe, §8).
- **AGC is one sequential device thread**, because the recurrence is serial. It is correct, but slow on long blocks. The CPU does the same work.
- **New internal edge `iqsim-render-cuda → iqsim-receiver`** (contracts §9), so the device finalizer shares the one channel state and constants. `cargo xtask deps` needed no change (render-cuda's dependents are still only the CLI).
- The fatbin also carries **compute_86 PTX**, so sm_89/9.x GPUs work by JIT. 7.0/7.2/8.0 devices have no image and fall back.
- `--backend` defaults to `auto` in both builds. In the default build `auto` is the CPU, silently, so existing commands are unchanged.

**Dependencies**

- **cudarc 0.19.10** (MIT OR Apache-2.0): optional, `iqsim-render-cuda`'s `cuda` feature only, `default-features = false` with `std`, `driver`, `nvrtc` (types only, to load a fatbin image; nvrtc itself is never loaded), `dynamic-loading` and `cuda-13000`. Its build script does no system lookup with a version feature set, and nothing downloads. Rewriting the driver API bindings in-house (several hundred `extern` declarations plus loading) would be more unsafe code to own. cudarc is the most widely used Rust CUDA host crate.
- **libloading 0.9.1** (ISC): cudarc's only new transitive dependency (`cfg-if` and `windows-link` were already locked).
- Both vendor cleanly. Default-build Cargo.lock gains only these entries.
- Dev and build: `sha2` (build-dependency, fatbin hash) and `libm` (tests), both already in the workspace.

**Codex review.** A read-only Codex review (static, about 10 minutes) found 1 P1, 3 P2 and 1 P3. All are fixed, with regression tests:

- P1: a huge `chunk_len` (e.g. 2⁶³) made `tid · chunk` wrap in the render kernel. The extra threads of the first block then wrote past the one-entry error array and raced on the accumulators. The kernel now drops threads past ⌈len/chunk⌉ before multiplying. Tests use chunk lengths up to `u64::MAX` and a one-sample list at 2⁶³, and memcheck is clean.
- P2: the ADC kernel computed `q << shift` on negative codes, which is undefined behavior in C++17 (it happened to match). It is now `q · 2^shift`.
- P2: `Backend::render` summed from zero and then added to the caller's accumulator, so an overflow that a later path cancelled went unreported, unlike the CPU. The device now starts from the caller's accumulator (`iq_render`'s `accumulate` flag) and leaves it unchanged on failure. The random-list test now renders onto random existing sums, and a dedicated test covers the cancelling case.
- P2: `commit_external` accepted an odd component count (`Samples::len` rounds down) and the wrong `Samples` variant. It now requires the configured format and exactly 2·count components. Receiver tests cover each refusal.
- P3: final outputs and histories were compared with float `PartialEq`, so −0.0 against +0.0 would have passed. They are now compared byte for byte (`samples_bytes`, `history_bits`).

**Open questions**

- Should the runtime default to `cpu` instead of `auto` in a CUDA build, given that sparse scenarios are slower on the GPU until prompt 21 batches work? `auto` follows the prompt's "fall back at startup" wording.
- `iqsim-cli/tests/quickstart.rs` failed once during `cargo xtask ci`. In step 6 the consumer "did not acknowledge stream 0 block 0 by its deadline": a wall-clock delivery deadline, missed while the whole workspace's tests ran in parallel. The test passed alone and in the full CI rerun. Should the quickstart test widen its delivery timeout, or run serially?
- ~~One RPM with both binaries, or a separate `iqsim-cuda` that conflicts with `iqsim`?~~ Answered by the user (2026-12-19): **one RPM carrying both binaries**. Implemented: `package --cuda` adds `bin/sim-cuda` to the `iqsim` package. The first version of this prompt built a separate, conflicting `iqsim-cuda` package, and that has been removed.
