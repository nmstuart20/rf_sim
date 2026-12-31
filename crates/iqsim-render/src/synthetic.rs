//! Synthetic work lists for benchmarks (`sim bench`, contracts §24.5).
//!
//! Deterministic in their arguments (a Philox stream seeded by `seed`), valid
//! ([`BlockWorkList::validate`]) and well within the headroom proof:
//!
//! - **Dense:** every path covers the whole block. Seven in eight are CW carriers at
//!   random frequency offsets and phases; one in eight plays a sampled source (an
//!   IQ-file window at the target rate through the 6-tap Farrow kernel).
//! - **Satellite:** every path uses a distinct continuous sample window.
//! - **Chips:** every path uses a distinct window of packed ±1 chips (1.023 Mchip/s at
//!   4 MS/s, 64 points per chip) that the device filters with one of 16 kernels of 80
//!   taps, as GPS satellites on a GPU.
//! - **Sparse:** every path is a pulse train of four short pulses (about 4.5 samples
//!   each, Mode A/C-like at 10 MS/s) at random places in the block, so the kernels skip
//!   most chunks.
//!
//! Path-samples are counted as block samples × paths for both, so a sparse figure is
//! a dense-equivalent rate (higher than the work done).

use std::sync::Arc;

use iqsim_core::chips::{CHIP_PATTERNS, ChipTables};
use iqsim_worklist::{
    AmplitudePoly, BlockWorkList, COORD_NATIVE_SAMPLES, COORD_TARGET_SAMPLES, ChipWindow,
    ContinuousEmission, CwEmission, EMISSION_CONTINUOUS, EMISSION_CW, EMISSION_PULSE_TRAIN,
    EdgeTableArena, EmissionRef, PathSegment, PolyRegisters, Pulse, PulseTrain, SourceWindowArena,
    TargetDesc,
};

/// The shape of a synthetic block.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Workload {
    /// Whole-block CW and sampled-source paths.
    Dense,
    /// Short pulse trains.
    Sparse,
    /// One independent continuous Farrow window per satellite carrier.
    Satellite,
    /// One window of chips per satellite, filtered by the device (contracts §5.6).
    Chips,
}

impl Workload {
    /// Benchmark workload label.
    pub fn name(self) -> &'static str {
        match self {
            Self::Dense => "dense",
            Self::Sparse => "sparse",
            Self::Satellite => "satellite",
            Self::Chips => "chips",
        }
    }
}

/// One synthetic emitter's draws, indexed by draw position within the workload.
struct Rng(iqsim_core::PhiloxStream, u64);

impl Rng {
    fn next(&mut self) -> u64 {
        let [lo, hi, _, _] = self.0.block(self.1, 0);
        self.1 += 1;
        u64::from(hi) << 32 | u64::from(lo)
    }

    /// Uniform in [-1, 1).
    fn signed(&mut self) -> f32 {
        ((self.next() >> 40) as f32) * (1.0 / 8_388_608.0) - 1.0
    }
}

/// Registers of a polynomial `d0 + d1·j` with Q32.96 coefficients.
fn linear(d0: i128, d1: i128) -> PolyRegisters {
    let mut words = [0u64; 8];
    for (j, v) in [d0, d1].iter().enumerate() {
        let u = *v as u128;
        words[2 * j] = u as u64;
        words[2 * j + 1] = (u >> 64) as u64;
    }
    PolyRegisters { words }
}

/// A unit edge: 0 to 1 over four samples, 16 points per sample.
fn unit_edge() -> EdgeTableArena {
    let mut t = EdgeTableArena::default();
    let n = 65;
    let points: Vec<[f32; 2]> = (0..n).map(|i| [i as f32 / (n - 1) as f32, 0.0]).collect();
    t.push(-(2_i64 << 32), 4, &points)
        .expect("a valid unit edge");
    t
}

/// Branches (log2) and taps of the synthetic chip kernels.
const CHIP_LOG2_UP: u32 = 6;
const CHIP_TAPS: usize = 80;
/// Chip kernels of a block.
const CHIP_KERNELS: usize = 16;

/// The tables of a kernel whose points stay below 1.
fn chip_tables(rng: &mut Rng) -> Arc<ChipTables> {
    let groups = CHIP_TAPS / 8;
    let peak = 0.5 / groups as f32;
    let sums = (0..(groups * CHIP_PATTERNS) << CHIP_LOG2_UP)
        .map(|_| {
            [
                f64::from(rng.signed() * peak),
                f64::from(rng.signed() * peak),
            ]
        })
        .collect();
    let tables = ChipTables::new(CHIP_LOG2_UP, CHIP_TAPS, sums, 1.0);
    Arc::new(tables.expect("valid tables"))
}

/// A synthetic block of `len` samples (≥ 16) with `paths` paths, for target scale
/// `lsb_per_volt` = 2⁴⁰ (1 V full scale). Each path's peak contribution is 2³⁰ LSB.
pub fn work_list(kind: Workload, len: u64, paths: usize, seed: u64) -> BlockWorkList {
    let len = len.max(16);
    let stream = iqsim_core::StreamId::new(iqsim_core::StreamKind::Behavior, kind as u16);
    let volts = 1.0 / 1024.0; // 2⁻¹⁰ V × 2⁴⁰ LSB/V = 2³⁰ LSB
    let mut list = BlockWorkList {
        target: TargetDesc {
            response: [0x5a; 32],
            tap_kind: 2,
            lsb_per_volt: 1_099_511_627_776.0,
        },
        block: 0,
        first_sample: 0,
        len,
        paths: Vec::with_capacity(paths),
        cw: Vec::new(),
        trains: Vec::new(),
        pulses: Vec::new(),
        continuous: Vec::new(),
        tables: Arc::new(unit_edge()),
        windows: Arc::new(SourceWindowArena::default()),
    };
    let mut windows = SourceWindowArena::default();
    let one = 1_i128 << 96; // one sample per sample, Q32.96
    let mut kernels: Vec<Arc<ChipTables>> = Vec::new();
    for p in 0..paths {
        let mut rng = Rng(iqsim_core::PhiloxStream::new(seed, p as u32, stream), 0);
        // A carrier offset anywhere in the band and a random start phase (0.128).
        let phase = linear(
            i128::from(rng.next()) << 64,
            i128::from(rng.next() as i64) << 64,
        );
        let mut seg = PathSegment {
            delay: PolyRegisters::default(),
            coord: linear(0, one),
            phase,
            block: 0,
            amplitude: AmplitudePoly::constant(volts, len),
            target: 0,
            coord_units: COORD_TARGET_SAMPLES,
            coord_source: 0,
            emission: EmissionRef {
                kind: EMISSION_CW,
                index: 0,
            },
            first: 0,
            len: len as u32,
        };
        match kind {
            Workload::Chips => {
                if kernels.len() < CHIP_KERNELS {
                    kernels.push(chip_tables(&mut rng));
                }
                // 1.023 chips per 4 samples, starting three points into the window.
                let step = one / 4000 * 1023;
                seg.coord = linear((3 * one) >> CHIP_LOG2_UP, step);
                seg.coord_units = COORD_NATIVE_SAMPLES;
                let points = (((i128::from(len) * step) >> (96 - CHIP_LOG2_UP)) + 8) as u32;
                let newest = CHIP_TAPS as u32 - 1;
                let chips = newest + ((points - 1) >> CHIP_LOG2_UP) + 1;
                let words: Vec<u32> = (0..(chips as usize + 8).div_ceil(32))
                    .map(|_| rng.next() as u32)
                    .collect();
                let window = ChipWindow {
                    scale: 1.0,
                    chips,
                    newest,
                    ..ChipWindow::default()
                };
                let w = windows
                    .push_chips(points, &kernels[p % CHIP_KERNELS], window, &words)
                    .expect("a valid window");
                seg.emission = EmissionRef {
                    kind: EMISSION_CONTINUOUS,
                    index: list.continuous.len() as u32,
                };
                list.continuous
                    .push(ContinuousEmission { window: w, _pad: 0 });
            }
            Workload::Dense | Workload::Satellite if kind == Workload::Satellite || p % 8 == 7 => {
                let samples: Vec<[f32; 2]> = (0..len + 8)
                    .map(|_| [rng.signed() * 0.7, rng.signed() * 0.7])
                    .collect();
                let w = windows.push(0, &samples).expect("a valid window");
                seg.emission = EmissionRef {
                    kind: EMISSION_CONTINUOUS,
                    index: list.continuous.len() as u32,
                };
                list.continuous
                    .push(ContinuousEmission { window: w, _pad: 0 });
                seg.coord_units = COORD_NATIVE_SAMPLES;
                seg.coord = linear(3_i128 << 96, one);
            }
            Workload::Dense | Workload::Satellite => {
                seg.emission.index = list.cw.len() as u32;
                list.cw.push(CwEmission {
                    envelope: [1.0, 0.0],
                });
            }
            Workload::Sparse => {
                let first_pulse = list.pulses.len() as u32;
                let mut starts: Vec<i64> = (0..4)
                    .map(|_| ((rng.next() % (len - 12)) as i64 + 4) << 32)
                    .collect();
                starts.sort_unstable();
                for s in starts {
                    list.pulses.push(Pulse {
                        start: s,
                        fall_start: s + (9_i64 << 31),
                        amplitude: 1.0,
                        rise_table: 0,
                        fall_table: 0,
                        _pad: 0,
                    });
                }
                seg.emission = EmissionRef {
                    kind: EMISSION_PULSE_TRAIN,
                    index: list.trains.len() as u32,
                };
                list.trains.push(PulseTrain {
                    first_pulse,
                    pulse_count: 4,
                });
            }
        }
        list.paths.push(seg);
    }
    list.windows = Arc::new(windows);
    list
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Backend, CpuBackend};

    #[test]
    fn synthetic_lists_are_valid_deterministic_and_render() {
        for kind in [
            Workload::Dense,
            Workload::Sparse,
            Workload::Satellite,
            Workload::Chips,
        ] {
            let a = work_list(kind, 4096, 17, 7);
            a.validate().unwrap();
            assert!(
                a.paths
                    .iter()
                    .any(|p| (p.phase.words[3] as i64).unsigned_abs() > 1 << 62)
            );
            assert_eq!(a.paths.len(), 17);
            assert_eq!(
                a.content_hash(),
                work_list(kind, 4096, 17, 7).content_hash()
            );
            assert_ne!(
                a.content_hash(),
                work_list(kind, 4096, 17, 8).content_hash()
            );
            let mut acc = vec![0; 2 * 4096];
            CpuBackend::new(2).render(&a, &mut acc).unwrap();
            assert!(acc.iter().any(|&v| v != 0));
        }
        assert_eq!(
            work_list(Workload::Satellite, 64, 16, 1).continuous.len(),
            16
        );
        assert_eq!(work_list(Workload::Dense, 64, 16, 1).continuous.len(), 2);
        let chips = work_list(Workload::Chips, 64, 20, 1);
        assert_eq!(
            (chips.continuous.len(), chips.windows.kernels.len()),
            (20, 16)
        );
    }
}
