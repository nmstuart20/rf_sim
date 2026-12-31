//! CPU vs GPU, bit for bit (contracts §23.5). `cargo xtask gpu-test` runs these with
//! `--features cuda`. Every test runs on every CUDA device present (so one machine with
//! an sm_75 and an sm_86 card checks both code paths of the fatbin), and skips with a
//! message when there is none.
//!
//! `IQSIM_GPU_CASES` scales the number of random work lists (default 3000).

#![cfg(feature = "cuda")]

mod support;

use std::sync::Arc;

use iqsim_core::chips::ChipTables;
use iqsim_core::wide::U128;
use iqsim_core::{
    BlockPoly, ChannelTimebase, ClockMap, Delay, IdealClockMap, NoiseStream, Oscillator,
    OscillatorClockMap, OscillatorParams, ResponseSpec, SIN_TABLE, SampleIndex, SampleRate,
    StreamId, TapKind, TapResponse, TargetScale, TruthTime, f32_to_i64_ties_even, ln, sincos,
    stream_key,
};
use iqsim_receiver::{
    AdcConfig, AgcConfig, ChainConfig, DecimationConfig, FrontEnd, IqImpairment, LoConfig,
    NoiseConfig, OutputFormat, PhaseNoise, PortConverter, PortError, ReceiverChannelState, Samples,
};
use iqsim_render::{Backend, CpuBackend, RenderError};
use iqsim_render_cuda::{CudaBackend, CudaError, probe};
use iqsim_worklist::{
    AmplitudePoly, BlockWorkList, COORD_NATIVE_SAMPLES, ChipWindow, ContinuousEmission,
    EMISSION_CONTINUOUS, EmissionRef, PathSegment, PolyRegisters, SourceWindowArena, TargetDesc,
    WorkListError,
};
use sha2::{Digest, Sha256};
use support::{Flavor, ListSpec, Rng, chip_tables, work_list};

/// Every CUDA device, or none (after printing why).
fn devices() -> Vec<CudaBackend> {
    match probe() {
        Ok(list) if !list.is_empty() => list
            .iter()
            .map(|d| {
                let b = CudaBackend::new(d.ordinal).expect("probed device opens");
                eprintln!("GPU test on {}", b.device().describe());
                b
            })
            .collect(),
        Ok(_) => {
            eprintln!("skipping GPU test: no CUDA device present");
            Vec::new()
        }
        Err(e) => {
            eprintln!("skipping GPU test: {e}");
            Vec::new()
        }
    }
}

fn cases() -> u64 {
    std::env::var("IQSIM_GPU_CASES")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(3000)
}

fn cpu_render(work: &BlockWorkList, backend: CpuBackend) -> Result<Vec<i64>, RenderError> {
    let mut acc = vec![0i64; 2 * work.len as usize];
    backend.render(work, &mut acc).map(|()| acc)
}

fn gpu_render(gpu: &CudaBackend, work: &BlockWorkList) -> Result<Vec<i64>, RenderError> {
    match gpu.render_sums(work) {
        Ok(s) => Ok(s.download().unwrap()),
        Err(CudaError::Render(e)) => Err(e),
        Err(e) => panic!("driver failure: {e}"),
    }
}

/// The output's bytes, tagged with its format.
fn samples_bytes(s: &Samples) -> Vec<u8> {
    match s {
        Samples::Ci16(v) => std::iter::once(0u8)
            .chain(v.iter().flat_map(|x| x.to_le_bytes()))
            .collect(),
        Samples::Cf32(v) => std::iter::once(1u8)
            .chain(v.iter().flat_map(|x| x.to_bits().to_le_bytes()))
            .collect(),
    }
}

/// Bit-exact equality of finalized output (`PartialEq` on floats would accept
/// +0.0 for −0.0, which hash differently; review fix).
fn assert_same_output(
    got: &iqsim_receiver::ChannelOutput,
    want: &iqsim_receiver::ChannelOutput,
    what: &str,
) {
    assert_eq!(got.first_index, want.first_index, "{what}: first index");
    assert_eq!(got.clipped, want.clipped, "{what}: clips");
    assert!(
        samples_bytes(&got.samples) == samples_bytes(&want.samples),
        "{what}: samples differ"
    );
}

fn port_bytes(r: &Result<Samples, PortError>) -> Result<Vec<u8>, PortError> {
    r.as_ref().map(samples_bytes).map_err(Clone::clone)
}

fn history_bits(h: &iqsim_receiver::ChainHistory) -> (Vec<[u32; 2]>, u32, u32) {
    (
        h.decimation
            .iter()
            .map(|v| [v[0].to_bits(), v[1].to_bits()])
            .collect(),
        h.agc_gain.to_bits(),
        h.agc_power.to_bits(),
    )
}

/// The CPU backend adding `work` onto `init`.
fn cpu_render_onto(
    work: &BlockWorkList,
    backend: CpuBackend,
    init: &[i64],
) -> Result<Vec<i64>, RenderError> {
    let mut acc = init.to_vec();
    backend.render(work, &mut acc).map(|()| acc)
}

// ---------------------------------------------------------------------------------
// Primitives
// ---------------------------------------------------------------------------------

#[test]
fn sincos_matches_on_every_table_cell_and_random_phases() {
    let mut rng = Rng::new(1);
    let mut phases: Vec<u64> = (0..1024u64).map(|i| i << 54).collect();
    phases.extend((0..1024u64).map(|i| (i << 54) | ((1 << 54) - 1)));
    phases.extend([0, u64::MAX, 1 << 63, (1 << 62) - 1, 1 << 62]);
    phases.extend((0..1_000_000).map(|_| rng.next_u64()));
    let want: Vec<(u32, u32)> = phases
        .iter()
        .map(|&p| {
            let (s, c) = sincos(iqsim_core::Phase::from_bits(p));
            (s.to_bits(), c.to_bits())
        })
        .collect();
    for gpu in devices() {
        let got: Vec<(u32, u32)> = gpu
            .sincos_many(&phases)
            .unwrap()
            .into_iter()
            .map(|(s, c)| (s.to_bits(), c.to_bits()))
            .collect();
        for (i, (g, w)) in got.iter().zip(&want).enumerate() {
            assert_eq!(g, w, "phase {:#x}", phases[i]);
        }
    }
    // The constant table the kernels read is the Rust table (uploaded at start).
    assert_eq!(SIN_TABLE[256], 1.0);
}

#[test]
fn ln_matches_on_subnormals_and_random_inputs() {
    let mut rng = Rng::new(2);
    let mut x: Vec<f32> = (1..4096u32).map(f32::from_bits).collect(); // subnormals
    x.extend([
        f32::MIN_POSITIVE,
        1.0,
        2.0,
        0.5,
        f32::MAX,
        1.0000001,
        0.99999994,
    ]);
    x.extend((0..500_000).map(|_| f32::from_bits(rng.range(1, 0x7F7F_FFFF) as u32)));
    // The Box-Muller range [2⁻⁶⁵, 1].
    x.extend((0..500_000).map(|_| (rng.unit() as f32).max(f32::from_bits(62 << 23))));
    let want: Vec<u32> = x.iter().map(|&v| ln(v).unwrap().to_bits()).collect();
    for gpu in devices() {
        let got = gpu.ln_many(&x).unwrap();
        for (i, (g, w)) in got.iter().zip(&want).enumerate() {
            assert_eq!(g.to_bits(), *w, "ln({:e})", x[i]);
        }
    }
}

#[test]
fn gaussian_noise_matches_the_philox_stream() {
    let key = stream_key(7, 3, StreamId::receiver_thermal_noise(1));
    let stream = NoiseStream::new(7, 3, StreamId::receiver_thermal_noise(1));
    for first in [0u64, 1 << 32, u64::MAX - 300_000] {
        let want: Vec<(u32, u32)> = (0..250_000u64)
            .map(|j| {
                let (a, b) = stream.sample(SampleIndex::new(first + j));
                (a.to_bits(), b.to_bits())
            })
            .collect();
        for gpu in devices() {
            let got = gpu.noise_many(key, first, 250_000).unwrap();
            for (j, (g, w)) in got.iter().zip(&want).enumerate() {
                assert_eq!(
                    (g.0.to_bits(), g.1.to_bits()),
                    *w,
                    "n = {}",
                    first + j as u64
                );
            }
        }
    }
}

#[test]
fn polynomial_jump_and_step_match_the_cpu() {
    let mut rng = Rng::new(3);
    let mut cases = Vec::new();
    for _ in 0..20_000 {
        let mut words = [0u64; 8];
        for w in &mut words {
            *w = rng.next_u64();
        }
        let k = match rng.range(0, 3) {
            0 => rng.range(0, 64),
            1 => rng.range(0, 100_000),
            _ => rng.range(4_801_000, 4_801_280),
        };
        let from = k.saturating_sub(rng.range(0, 200));
        cases.push((words, k, from));
    }
    let want: Vec<[u64; 2]> = cases
        .iter()
        .map(|(w, k, _)| {
            let d = [0, 1, 2, 3].map(|j| U128::new(w[2 * j + 1], w[2 * j]));
            let p = BlockPoly::<Delay>::from_registers(d, iqsim_core::MAX_BLOCK_LEN).unwrap();
            let r = p.jump(*k).unwrap();
            [r.lo, r.hi]
        })
        .collect();
    for gpu in devices() {
        let got = gpu.poly_many(&cases).unwrap();
        for (i, ((jump, step), w)) in got.iter().zip(&want).enumerate() {
            assert_eq!(jump, w, "case {i}: jump");
            assert_eq!(step, w, "case {i}: step from {}", cases[i].2);
        }
    }
}

#[test]
fn float_to_integer_rounding_and_range_match() {
    let mut x: Vec<f32> = vec![
        0.5,
        1.5,
        2.5,
        -0.5,
        -1.5,
        -2.5,
        0.49999997,
        -0.49999997,
        8_388_607.5,
        -8_388_608.5,
        9.223_371_5e18,
        9.223_372e18,
        -9.223_372e18,
        -9.223_373e18,
        f32::INFINITY,
        f32::NEG_INFINITY,
        f32::NAN,
        f32::from_bits(1),
        -f32::from_bits(1),
        0.0,
        -0.0,
    ];
    let mut rng = Rng::new(4);
    x.extend((0..200_000).map(|_| f32::from_bits(rng.next_u64() as u32)));
    x.extend((0..100_000).map(|_| rng.irange(-(1 << 30), 1 << 30) as f32 + 0.5));
    let want: Vec<Option<i64>> = x.iter().map(|&v| f32_to_i64_ties_even(v).ok()).collect();
    for gpu in devices() {
        let got = gpu.round_many(&x).unwrap();
        for (i, (g, w)) in got.iter().zip(&want).enumerate() {
            assert_eq!(g, w, "round({:e})", x[i]);
        }
    }
}

// ---------------------------------------------------------------------------------
// Random work lists: raw sums and both taps' final output
// ---------------------------------------------------------------------------------

fn random_spec(rng: &mut Rng, case: u64) -> ListSpec {
    let flavor = match case % 10 {
        0 => Flavor::Ties,
        1 => Flavor::Subnormal,
        2 => Flavor::PhaseWrap,
        3 => Flavor::NearHeadroom,
        _ => Flavor::General,
    };
    let len = match rng.range(0, 9) {
        0 => rng.range(1, 8),
        1..=6 => rng.range(9, 1500),
        7 | 8 => rng.range(1500, 6000),
        _ => rng.range(6000, 40_000),
    };
    ListSpec {
        len,
        tap_kind: if rng.chance(0.5) { 1 } else { 2 },
        flavor,
        max_log2_lsb: if rng.chance(0.3) { 20 } else { 50 },
    }
}

fn random_cpu(rng: &mut Rng) -> CpuBackend {
    let b = CpuBackend::new(rng.range(1, 4) as usize);
    if rng.chance(0.6) {
        b.with_chunk_len(rng.range(1, 400))
    } else {
        b
    }
}

#[test]
fn random_work_lists_hash_identically() {
    let gpus = devices();
    if gpus.is_empty() {
        return;
    }
    let mut rng = Rng::new(0x1957_2026);
    let mut cpu_hash = Sha256::new();
    let mut gpu_hash = vec![Sha256::new(); gpus.len()];
    let mut stats = [0u64; 4]; // lists, samples, paths, port clips
    for case in 0..cases() {
        let spec = random_spec(&mut rng, case);
        let work = work_list(&mut rng, &spec);
        let cpu = cpu_render(&work, random_cpu(&mut rng)).expect("valid list renders");
        stats[0] += 1;
        stats[1] += work.len;
        stats[2] += work.paths.len() as u64;
        cpu_hash.update(cpu.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<_>>());
        let take = rng.range(0, work.len) as usize;
        let format = if rng.chance(0.5) {
            OutputFormat::Ci16
        } else {
            OutputFormat::Cf32
        };
        let port = PortConverter::new(format).convert(&cpu[..2 * take]);
        if port.is_err() {
            stats[3] += 1;
        }
        for (g, gpu) in gpus.iter().enumerate() {
            let gpu = CudaBackend::new(gpu.device().ordinal)
                .unwrap()
                .with_chunk_len(rng.range(1, 300));
            let sums = gpu.render_sums(&work).expect("valid list renders");
            let raw = sums.download().unwrap();
            assert_eq!(
                raw,
                cpu,
                "case {case} ({:?}, len {}, {} paths) on {}",
                spec.flavor,
                work.len,
                work.paths.len(),
                gpu.device().describe()
            );
            gpu_hash[g].update(raw.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<_>>());
            // The same sum finalized as an antenna port on the device.
            let got = gpu.finalize_port(&sums, take, format).map_err(|e| match e {
                CudaError::Port(p) => p,
                other => panic!("{other}"),
            });
            assert_eq!(
                port_bytes(&got),
                port_bytes(&port),
                "case {case}: port output"
            );
            // And through the Backend trait, added into an existing sum, as the CPU
            // adds into one.
            let init: Vec<i64> = (0..2 * work.len)
                .map(|_| rng.irange(-(1 << 40), 1 << 40))
                .collect();
            let want = cpu_render_onto(&work, CpuBackend::new(2), &init);
            let mut acc = init.clone();
            let r = gpu.render(&work, &mut acc);
            match want {
                Ok(w) => {
                    r.unwrap();
                    assert_eq!(acc, w, "case {case}: added onto an existing sum");
                }
                Err(e) => {
                    assert_eq!(r, Err(e));
                    assert_eq!(acc, init, "a failed render leaves the sum unchanged");
                }
            }
        }
    }
    let want = cpu_hash.finalize();
    for h in gpu_hash {
        assert_eq!(h.finalize(), want);
    }
    eprintln!(
        "{} lists, {} samples, {} path segments, {} clipping port blocks; raw-sum SHA-256 {}",
        stats[0],
        stats[1],
        stats[2],
        stats[3],
        want.iter().map(|b| format!("{b:02x}")).collect::<String>()
    );
}

#[test]
fn gpu_chunks_need_not_match_cpu_chunks() {
    let gpus = devices();
    let mut rng = Rng::new(77);
    let spec = ListSpec {
        len: 4099,
        tap_kind: 2,
        flavor: Flavor::General,
        max_log2_lsb: 40,
    };
    for _ in 0..20 {
        let work = work_list(&mut rng, &spec);
        let cpu = cpu_render(&work, CpuBackend::new(1)).unwrap();
        for gpu in &gpus {
            // Up to lengths whose thread index · chunk would wrap u64 (review fix: the
            // kernel must drop threads past the last chunk before multiplying).
            for chunk in [
                1,
                2,
                3,
                31,
                32,
                33,
                100,
                1000,
                4098,
                4099,
                100_000,
                1 << 62,
                1 << 63,
                u64::MAX,
            ] {
                let g = CudaBackend::new(gpu.device().ordinal)
                    .unwrap()
                    .with_chunk_len(chunk);
                assert_eq!(gpu_render(&g, &work).unwrap(), cpu, "chunk {chunk}");
            }
        }
    }
}

// ---------------------------------------------------------------------------------
// Unsafe accumulation bounds are rejected, exactly as on the CPU
// ---------------------------------------------------------------------------------

fn overflow_list(len: u64, paths: usize, volts: f32) -> BlockWorkList {
    let mut rng = Rng::new(5);
    let mut w = work_list(
        &mut rng,
        &ListSpec {
            len,
            tap_kind: 1,
            flavor: Flavor::Ties,
            max_log2_lsb: 1,
        },
    );
    w.target.lsb_per_volt = 1.0;
    w.paths.truncate(1);
    if w.paths.is_empty() {
        w.paths.push(iqsim_worklist::PathSegment {
            amplitude: iqsim_worklist::AmplitudePoly::constant(0.0, len),
            first: 0,
            len: len as u32,
            block: w.block,
            emission: iqsim_worklist::EmissionRef {
                kind: iqsim_worklist::EMISSION_CW,
                index: 0,
            },
            coord_units: iqsim_worklist::COORD_TARGET_SAMPLES,
            ..Default::default()
        });
        w.cw = vec![iqsim_worklist::CwEmission {
            envelope: [1.0, 0.0],
        }];
    }
    let mut p = w.paths[0];
    p.first = 0;
    p.len = len as u32;
    p.phase = Default::default();
    p.amplitude = iqsim_worklist::AmplitudePoly::constant(volts, len);
    w.cw[p.emission.index as usize].envelope = [1.0, 0.0];
    w.paths = vec![p; paths];
    w.validate().unwrap();
    w
}

#[test]
fn overflow_and_out_of_range_contributions_fail_like_the_cpu() {
    let gpus = devices();
    // Three paths of 2^62 overflow i64 at the third add of every sample.
    let over = overflow_list(1000, 3, 4.611_686e18);
    // One contribution of 2^64 does not fit i64.
    let huge = overflow_list(1000, 1, 1.844_674_4e19);
    for (work, want) in [
        (&over, RenderError::Overflow { k: 0 }),
        (&huge, RenderError::Contribution { k: 0 }),
    ] {
        // Same chunking: the identical error (lowest failing chunk, its first sample).
        for chunk in [1u64, 7, 64, 1000] {
            let cpu = cpu_render(work, CpuBackend::new(3).with_chunk_len(chunk)).unwrap_err();
            assert_eq!(cpu, want);
            for gpu in &gpus {
                let g = CudaBackend::new(gpu.device().ordinal)
                    .unwrap()
                    .with_chunk_len(chunk);
                assert_eq!(gpu_render(&g, work).unwrap_err(), cpu, "chunk {chunk}");
                let mut acc = vec![0i64; 2000];
                assert_eq!(g.render(work, &mut acc).unwrap_err(), cpu);
            }
        }
    }
    // A sum that is fine on the device but overflows what the caller already holds.
    let ok = overflow_list(10, 1, 4.611_686e18);
    for gpu in &gpus {
        let mut acc = vec![i64::MAX; 20];
        assert_eq!(
            gpu.render(&ok, &mut acc).unwrap_err(),
            RenderError::Overflow { k: 0 }
        );
    }
}

/// Review fix: the device adds onto the caller's sum path by path, so a path that
/// overflows it fails even when a later path would cancel the overflow, as on the CPU.
#[test]
fn adding_onto_an_existing_sum_overflows_where_the_cpu_does() {
    let gpus = devices();
    let mut w = overflow_list(1, 1, 1.0);
    let mut minus = w.paths[0];
    minus.amplitude = iqsim_worklist::AmplitudePoly::constant(-1.0, 1);
    w.paths.push(minus);
    w.validate().unwrap();
    let init = [i64::MAX, 0];
    let cpu = cpu_render_onto(&w, CpuBackend::new(1), &init);
    assert_eq!(cpu, Err(RenderError::Overflow { k: 0 }));
    // From zero the two paths cancel.
    assert_eq!(cpu_render(&w, CpuBackend::new(1)).unwrap(), [0, 0]);
    for gpu in &gpus {
        let mut acc = init;
        assert_eq!(
            gpu.render(&w, &mut acc),
            Err(RenderError::Overflow { k: 0 })
        );
        assert_eq!(acc, init);
        assert_eq!(gpu_render(gpu, &w).unwrap(), [0, 0]);
        // A one-sample list with a chunk length whose index products wrap.
        let huge = CudaBackend::new(gpu.device().ordinal)
            .unwrap()
            .with_chunk_len(1 << 63);
        assert_eq!(gpu_render(&huge, &w).unwrap(), [0, 0]);
        let mut acc = [5, -7];
        huge.render(&w, &mut acc).unwrap();
        assert_eq!(acc, [5, -7]);
    }
}

#[test]
fn malformed_work_lists_are_rejected_before_launch() {
    let gpus = devices();
    let mut rng = Rng::new(6);
    let mut w = work_list(
        &mut rng,
        &ListSpec {
            len: 64,
            tap_kind: 2,
            flavor: Flavor::General,
            max_log2_lsb: 10,
        },
    );
    w.paths.push(iqsim_worklist::PathSegment {
        block: w.block,
        len: 65,
        ..Default::default()
    });
    for gpu in &gpus {
        assert!(matches!(gpu_render(gpu, &w), Err(RenderError::WorkList(_))));
        let mut acc = vec![0i64; 7];
        assert!(gpu.render(&w, &mut acc).is_err());
    }
}

// ---------------------------------------------------------------------------------
// Stage 1 on the GPU: windows that carry chips (contracts §5.6)
// ---------------------------------------------------------------------------------

/// A list of one path that reads a window of `tables` from one end to the other, a little
/// more than one point per sample, so that every branch comes up.
fn chip_list(rng: &mut Rng, tables: &Arc<ChipTables>) -> BlockWorkList {
    let up = 1u32 << tables.log2_up();
    let points = 6 * up + 300;
    let branch = rng.range(0, u64::from(up) - 1) as u32;
    let newest = tables.taps() as u32 - 1;
    let chips = newest + ((branch + points - 1) >> tables.log2_up()) + 1;
    let words: Vec<u32> = (0..(chips as usize + 8).div_ceil(32))
        .map(|_| rng.next_u64() as u32)
        .collect();
    let window = ChipWindow {
        scale: 0.3,
        chips,
        newest,
        branch,
        ..ChipWindow::default()
    };
    let mut windows = SourceWindowArena::default();
    windows.push_chips(points, tables, window, &words).unwrap();
    let mut spec = random_spec(rng, 0);
    spec.flavor = Flavor::Ties;
    spec.len = 1200;
    let mut work = work_list(rng, &spec);
    // Coordinates from point 3 on, about 1.4 points per sample up to the last sample.
    let step = ((i128::from(points - 10) << 32) / i128::from(spec.len)) >> tables.log2_up();
    let mut coord = PolyRegisters::default();
    for (word, value) in [(0, (3_i128 << 32) >> tables.log2_up()), (2, step)] {
        let bits = (value << 64) as u128;
        coord.words[word] = bits as u64;
        coord.words[word + 1] = (bits >> 64) as u64;
    }
    work.paths = vec![PathSegment {
        coord,
        block: work.block,
        amplitude: AmplitudePoly {
            c: [1.0e-3, 0.0, 0.0, 0.0],
            inv_len: 1.0 / spec.len as f32,
        },
        coord_units: COORD_NATIVE_SAMPLES,
        emission: EmissionRef {
            kind: EMISSION_CONTINUOUS,
            index: 0,
        },
        len: spec.len as u32,
        ..PathSegment::default()
    }];
    work.cw.clear();
    work.continuous = vec![ContinuousEmission { window: 0, _pad: 0 }];
    work.windows = Arc::new(windows);
    work.validate().unwrap();
    work
}

#[test]
fn chip_windows_match_at_every_oversampling_and_chunk_length() {
    let gpus = devices();
    let mut rng = Rng::new(0x30B);
    for log2_up in 4..=8 {
        for _ in 0..4 {
            let tables = chip_tables(&mut rng, log2_up);
            let work = chip_list(&mut rng, &tables);
            let cpu = cpu_render(&work, CpuBackend::new(3)).unwrap();
            assert!(cpu.iter().any(|&v| v != 0));
            for gpu in &gpus {
                for chunk in [1, 2, 7, 32, 5000] {
                    let gpu = CudaBackend::new(gpu.device().ordinal)
                        .unwrap()
                        .with_chunk_len(chunk);
                    let got = gpu.render_sums(&work).unwrap().download().unwrap();
                    assert_eq!(got, cpu, "U = 2^{log2_up}, chunks of {chunk}");
                }
            }
        }
    }
}

/// Doppler moves on to new kernels, and a run must not fill the device with old ones.
#[test]
fn kernel_tables_are_evicted_and_come_back() {
    let mut rng = Rng::new(0x30C);
    let lists: Vec<_> = (0..6)
        .map(|_| {
            let tables = chip_tables(&mut rng, 5);
            let work = chip_list(&mut rng, &tables);
            let cpu = cpu_render(&work, CpuBackend::new(2)).unwrap();
            (std::mem::size_of_val(tables.sums()) as u64, work, cpu)
        })
        .collect();
    let largest = lists.iter().map(|l| l.0).max().unwrap();
    let total: u64 = lists.iter().map(|l| l.0).sum();
    for gpu in devices() {
        let gpu = CudaBackend::new(gpu.device().ordinal).unwrap();
        let round = |limit: u64| {
            for (_, work, cpu) in &lists {
                let got = gpu.render_sums(work).unwrap().download().unwrap();
                assert_eq!(&got, cpu);
                assert!(gpu.kernel_cache().1 <= limit);
            }
        };
        round(total);
        assert_eq!(gpu.kernel_cache(), (lists.len(), total));
        // Room for the largest one, then for none: each is uploaded for its block only.
        for limit in [largest, largest + 1, 0] {
            gpu.set_kernel_cache_bytes(limit);
            assert!(gpu.kernel_cache().1 <= limit);
            round(limit);
            round(limit);
        }
        assert_eq!(gpu.kernel_cache(), (0, 0));
        // Workers on several streams that evict each other's kernels.
        gpu.set_kernel_cache_bytes(largest);
        std::thread::scope(|s| {
            for _ in 0..4 {
                s.spawn(|| (0..20).for_each(|_| round(largest)));
            }
        });
    }
}

#[test]
fn a_malformed_chip_window_is_the_same_error_on_every_backend() {
    let mut rng = Rng::new(0x30D);
    let tables = chip_tables(&mut rng, 6);
    let good = chip_list(&mut rng, &tables);
    let edits: [fn(&mut SourceWindowArena); 4] = [
        |a| a.kernels.clear(),
        |a| a.chips[0].newest += 100,
        |a| a.chip_words.clear(),
        |a| a.chips[0].scale = f64::INFINITY,
    ];
    for edit in edits {
        let mut work = good.clone();
        edit(Arc::make_mut(&mut work.windows));
        let want = cpu_render(&work, CpuBackend::new(1)).unwrap_err();
        assert_eq!(want, RenderError::WorkList(WorkListError::Window));
        for gpu in devices() {
            assert_eq!(gpu_render(&gpu, &work).unwrap_err(), want);
        }
    }
}

// ---------------------------------------------------------------------------------
// Receiver finalization across block boundaries
// ---------------------------------------------------------------------------------

const CENTER: i64 = 1_090_000_000_000_000;

fn rate() -> SampleRate {
    SampleRate::from_hz(10_000_000).unwrap()
}

fn h_rx() -> TapResponse {
    TapResponse::new(
        TapKind::VirtualReceiver,
        ResponseSpec {
            passband_edge_uhz: 3_000_000_000_000,
            stopband_edge_uhz: 5_000_000_000_000,
            stopband_atten_mdb: 70_000,
            group_delay_ps: 0,
        },
        rate(),
        CENTER,
    )
    .unwrap()
}

fn clocks() -> Vec<Arc<dyn ClockMap + Send + Sync>> {
    let grid = ChannelTimebase::new(TruthTime::from_ps(0), rate());
    let ideal: Arc<dyn ClockMap + Send + Sync> = Arc::new(IdealClockMap::new(grid));
    // A perturbed oscillator: 37 ppm, aging, random walk.
    let params = OscillatorParams {
        offset_ps: 1_234_567,
        frequency_error_q64: (37e-6 * 18_446_744_073_709_551_616.0) as i64,
        drift_q104_per_ps: 1 << 40,
        random_walk_per_sqrt_s: 1e-7,
        gpsdo: None,
        update_interval_ps: 1_000_000_000,
        seed: 99,
        entity: 5,
    };
    let osc = Arc::new(Oscillator::new(params, 2_000_000_000_000).unwrap());
    let perturbed: Arc<dyn ClockMap + Send + Sync> = Arc::new(OscillatorClockMap::new(osc, grid));
    vec![ideal, perturbed]
}

fn random_chain(rng: &mut Rng) -> ChainConfig {
    let adc_fs = libm::pow(10.0, rng.unit() * 2.0 - 2.5);
    let gain_db = rng.unit() * 40.0 - 10.0;
    let front_end = rng.chance(0.7).then(|| FrontEnd {
        gain_db,
        noise_figure_db: rng.unit() * 8.0,
    });
    let g = front_end.map_or(1.0, |f| libm::pow(10.0, f.gain_db / 20.0));
    let adc = rng.chance(0.75).then(|| AdcConfig {
        bits: rng.range(2, 16) as u32,
    });
    let output = if adc.is_some() && rng.chance(0.5) {
        OutputFormat::Ci16
    } else {
        OutputFormat::Cf32
    };
    let factor = rng.range(2, 7) as u32;
    let out_nyq_uhz = 5_000_000_000_000 / i64::from(factor);
    ChainConfig {
        rate: rate(),
        response: h_rx(),
        input_scale: TargetScale::new(adc_fs / g).unwrap(),
        adc_full_scale_volts: adc_fs,
        output,
        front_end,
        noise: rng.chance(0.8).then(|| NoiseConfig {
            seed: rng.next_u64(),
            entity: rng.next_u64() as u32,
            channel: rng.range(0, 3) as u16,
        }),
        lo: rng.chance(0.7).then(|| LoConfig {
            offset_uhz: rng.irange(-5_000_000_000, 5_000_000_000),
            coupled_uhz: rng.chance(0.5).then_some(CENTER),
            phase_noise: PhaseNoise::None,
        }),
        iq: rng.chance(0.6).then(|| IqImpairment {
            gain_imbalance_db: rng.unit() - 0.5,
            phase_skew_deg: rng.unit() * 4.0 - 2.0,
            dc_i_volts: (rng.unit() - 0.5) * 1e-3 * adc_fs,
            dc_q_volts: (rng.unit() - 0.5) * 1e-3 * adc_fs,
        }),
        decimation: rng.chance(0.7).then(|| DecimationConfig {
            factor,
            filter: ResponseSpec {
                passband_edge_uhz: out_nyq_uhz * 6 / 10,
                stopband_edge_uhz: out_nyq_uhz,
                stopband_atten_mdb: rng.range(40_000, 90_000) as u32,
                group_delay_ps: 0,
            },
        }),
        agc: rng.chance(0.4).then(|| AgcConfig {
            target_volts: adc_fs * 0.1,
            attack: 0.05,
            step: 0.02,
            min_gain_db: -20.0,
            max_gain_db: 20.0,
        }),
        adc,
    }
}

/// A virtual-receiver work list at the chain's input scale, about `log2` LSB peaks.
fn receiver_list(rng: &mut Rng, len: u64, scale: TargetScale, log2: u32) -> BlockWorkList {
    let mut w = work_list(
        rng,
        &ListSpec {
            len,
            tap_kind: 2,
            flavor: Flavor::General,
            max_log2_lsb: log2,
        },
    );
    let old = w.target.lsb_per_volt;
    w.target = TargetDesc {
        lsb_per_volt: scale.lsb_per_volt(),
        ..w.target
    };
    // Keep the peak contributions where they were in LSB.
    let k = old / scale.lsb_per_volt();
    for p in &mut w.paths {
        for c in &mut p.amplitude.c {
            *c *= k;
        }
    }
    w.validate().unwrap();
    w
}

#[test]
fn receiver_finalization_matches_across_block_boundaries() {
    let gpus = devices();
    if gpus.is_empty() {
        return;
    }
    let mut rng = Rng::new(0xF1A1);
    let runs = (cases() / 15).max(20);
    for run in 0..runs {
        let config = random_chain(&mut rng);
        let clock = &clocks()[rng.range(0, 1) as usize];
        for gpu in &gpus {
            let mut cpu_state = ReceiverChannelState::new(config).unwrap();
            let mut gpu_state = ReceiverChannelState::new(config).unwrap();
            // Alternate CPU and GPU finalization on one state: the handoff is exact.
            let mut mixed_state = ReceiverChannelState::new(config).unwrap();
            let mut first = 0u64;
            for block in 0..rng.range(2, 6) {
                // Block lengths vary and need not be multiples of the decimation.
                let len = rng.range(1, 3000);
                let log2 = rng.range(30, 41) as u32;
                let work = receiver_list(&mut rng, len, config.input_scale, log2);
                let take = if rng.chance(0.2) {
                    rng.range(0, len) as usize
                } else {
                    len as usize
                };
                let acc = cpu_render(&work, CpuBackend::new(2)).unwrap();
                let at = SampleIndex::new(first);
                let want = cpu_state.process(block, at, &acc[..2 * take], &**clock);
                let sums = gpu.render_sums(&work).unwrap();
                let got = gpu.finalize_receiver(&sums, take, &mut gpu_state, block, at, &**clock);
                match (&want, &got) {
                    (Ok(w), Ok(g)) => {
                        assert_same_output(g, w, &format!("run {run} block {block}: {config:?}"));
                    }
                    (Err(w), Err(CudaError::Chain(g))) => assert_eq!(g, w),
                    _ => panic!("run {run} block {block}: {want:?} vs {got:?}"),
                }
                if want.is_err() {
                    break;
                }
                assert_eq!(
                    history_bits(&gpu_state.history()),
                    history_bits(&cpu_state.history())
                );
                let mixed = if block % 2 == 0 {
                    let up = gpu.upload_sums(&acc).unwrap();
                    gpu.finalize_receiver(&up, take, &mut mixed_state, block, at, &**clock)
                        .unwrap()
                } else {
                    mixed_state
                        .process(block, at, &acc[..2 * take], &**clock)
                        .unwrap()
                };
                assert_same_output(&mixed, want.as_ref().unwrap(), "mixed handoff");
                first += take as u64;
                if take < len as usize {
                    break;
                }
            }
            assert_eq!(gpu_state.clipped_total(), cpu_state.clipped_total());
            assert_eq!(gpu_state.next_block(), cpu_state.next_block());
        }
    }
}

#[test]
fn receiver_finalization_rejects_out_of_order_blocks() {
    let gpus = devices();
    let mut rng = Rng::new(9);
    let config = random_chain(&mut rng);
    let clock = IdealClockMap::new(ChannelTimebase::new(TruthTime::from_ps(0), rate()));
    for gpu in &gpus {
        let mut state = ReceiverChannelState::new(config).unwrap();
        let sums = gpu.upload_sums(&[0; 200]).unwrap();
        let before = state.history();
        assert!(matches!(
            gpu.finalize_receiver(&sums, 100, &mut state, 1, SampleIndex::new(0), &clock),
            Err(CudaError::Chain(
                iqsim_receiver::ChainError::OutOfOrder { .. }
            ))
        ));
        assert!(matches!(
            gpu.finalize_receiver(&sums, 100, &mut state, 0, SampleIndex::new(5), &clock),
            Err(CudaError::Chain(iqsim_receiver::ChainError::Gap { .. }))
        ));
        assert_eq!(state.history(), before);
        assert_eq!(state.next_block(), 0);
        assert!(matches!(
            gpu.finalize_receiver(&sums, 101, &mut state, 0, SampleIndex::new(0), &clock),
            Err(CudaError::Argument(_))
        ));
    }
}

#[test]
fn antenna_port_clip_reports_the_first_clipping_sample() {
    let gpus = devices();
    let unit = 1i64 << 25;
    let mut acc = vec![0i64; 2 * 5000];
    acc[2 * 4321 + 1] = unit * 40_000;
    acc[2 * 4500] = -unit * 40_000;
    let want = PortConverter::new(OutputFormat::Ci16).convert(&acc);
    assert_eq!(want, Err(PortError::Clip { k: 4321 }));
    for gpu in &gpus {
        let sums = gpu.upload_sums(&acc).unwrap();
        assert_eq!(
            gpu.finalize_port(&sums, 5000, OutputFormat::Ci16),
            Err(CudaError::Port(PortError::Clip { k: 4321 }))
        );
        // cf32 never clips.
        assert_eq!(
            samples_bytes(&gpu.finalize_port(&sums, 5000, OutputFormat::Cf32).unwrap()),
            samples_bytes(
                &PortConverter::new(OutputFormat::Cf32)
                    .convert(&acc)
                    .unwrap()
            )
        );
        // A complete channel finalizes on the GPU and only sc16 leaves it.
        let ok: Vec<i64> = (0..10_000i64)
            .map(|i| ((i * 7919) % 65_535 - 32_768) * unit + (i % 3) * (unit / 4))
            .collect();
        let sums = gpu.upload_sums(&ok).unwrap();
        let got = gpu.finalize_port(&sums, 5000, OutputFormat::Ci16).unwrap();
        assert_eq!(
            samples_bytes(&got),
            samples_bytes(&PortConverter::new(OutputFormat::Ci16).convert(&ok).unwrap())
        );
    }
}

// ---------------------------------------------------------------------------------
// Throughput (recorded in docs/progress.md): `cargo xtask gpu-test` runs it last.
// ---------------------------------------------------------------------------------

/// A dense block: `paths` whole-block paths of each kind, `len` samples.
fn dense_list(rng: &mut Rng, len: u64, paths: usize) -> BlockWorkList {
    let spec = ListSpec {
        len,
        tap_kind: 2,
        flavor: Flavor::General,
        max_log2_lsb: 30,
    };
    let mut w = work_list(rng, &spec);
    while w.paths.len() < paths {
        let more = work_list(rng, &spec);
        // Keep this list's arenas: only CW paths move across (no table references).
        for (p, cw) in more
            .paths
            .iter()
            .filter(|p| p.emission.kind == iqsim_worklist::EMISSION_CW)
            .map(|p| (p, more.cw[p.emission.index as usize]))
        {
            let mut p = *p;
            p.block = w.block;
            p.first = 0;
            p.len = len as u32;
            p.amplitude.inv_len = (1.0 / len as f64) as f32;
            p.emission.index = w.cw.len() as u32;
            w.cw.push(cw);
            w.paths.push(p);
        }
    }
    w.paths.truncate(paths);
    w.validate().unwrap();
    w
}

#[test]
#[ignore = "throughput measurement; run by `cargo xtask gpu-test`"]
fn throughput_cpu_vs_gpu() {
    use std::time::Instant;
    let gpus = devices();
    let cores = std::thread::available_parallelism().map_or(1, |n| n.get());
    let mut rng = Rng::new(42);
    for (len, paths) in [(65_536u64, 16usize), (262_144, 64), (1_048_576, 64)] {
        let work = dense_list(&mut rng, len, paths);
        let units = (len * work.paths.len() as u64) as f64;
        let time = |f: &mut dyn FnMut() -> Vec<i64>| {
            let want = f();
            let reps = 3;
            let t = Instant::now();
            for _ in 0..reps {
                assert_eq!(f(), want);
            }
            (want, t.elapsed().as_secs_f64() / f64::from(reps))
        };
        let (cpu1, t1) =
            time(&mut || cpu_render(&work, CpuBackend::new(1).with_chunk_len(256)).unwrap());
        let (cpun, tn) =
            time(&mut || cpu_render(&work, CpuBackend::new(cores).with_chunk_len(256)).unwrap());
        assert_eq!(cpu1, cpun);
        eprintln!(
            "len {len}, {} paths ({} pulse trains, {} IQ-file): CPU 1 thread {:.1} Msample·path/s, CPU {cores} threads {:.1}",
            work.paths.len(),
            work.trains.len(),
            work.continuous.len(),
            units / t1 / 1e6,
            units / tn / 1e6
        );
        for gpu in &gpus {
            let (g, tg) = time(&mut || gpu.render_sums(&work).unwrap().download().unwrap());
            assert_eq!(g, cpu1);
            eprintln!(
                "  {}: {:.1} Msample·path/s, work-list upload and sum download included ({:.1}x the {cores}-thread CPU)",
                gpu.device().describe(),
                units / tg / 1e6,
                tn / tg,
            );
        }
    }
}
