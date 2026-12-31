//! Seeded random work lists for the CPU-vs-GPU tests (contracts §23.5).
//!
//! Every list passes `BlockWorkList::validate`. The generator mixes CW, pulse-train and
//! continuous (IQ-file) emissions, multi-segment paths, cubic coordinates, phase
//! registers that wrap many times per block, and amplitude choices that land on the
//! numeric edges: exact rounding ties, subnormal amplitudes that a flush-to-zero unit
//! would lose, and very small and very large scales.

#![allow(dead_code)]

use std::sync::Arc;

use iqsim_core::chips::{CHIP_PATTERNS, ChipTables};
use iqsim_worklist::{
    AmplitudePoly, BlockWorkList, COORD_NATIVE_SAMPLES, COORD_TARGET_SAMPLES, ChipWindow,
    ContinuousEmission, CwEmission, EMISSION_CONTINUOUS, EMISSION_CW, EMISSION_PULSE_TRAIN,
    EdgeTableArena, EmissionRef, PathSegment, PolyRegisters, Pulse, PulseTrain, SourceWindowArena,
    TargetDesc,
};

/// SplitMix64: small, seedable, and the same everywhere.
#[derive(Clone, Debug)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed)
    }

    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in [lo, hi] (inclusive).
    pub fn range(&mut self, lo: u64, hi: u64) -> u64 {
        lo + self.next_u64() % (hi - lo + 1)
    }

    pub fn irange(&mut self, lo: i64, hi: i64) -> i64 {
        lo + (self.next_u64() % ((hi - lo) as u64 + 1)) as i64
    }

    /// Uniform in [0, 1).
    pub fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    pub fn f32_in(&mut self, lo: f64, hi: f64) -> f32 {
        (lo + (hi - lo) * self.unit()) as f32
    }

    pub fn chance(&mut self, p: f64) -> bool {
        self.unit() < p
    }

    pub fn pick<T: Copy>(&mut self, v: &[T]) -> T {
        v[self.range(0, v.len() as u64 - 1) as usize]
    }
}

/// Registers `[D0, D1, D2, D3]` (each a signed i128 in Q32.96) as words.
pub fn regs(d: [i128; 4]) -> PolyRegisters {
    let mut words = [0u64; 8];
    for (j, v) in d.iter().enumerate() {
        let u = *v as u128;
        words[2 * j] = u as u64;
        words[2 * j + 1] = (u >> 64) as u64;
    }
    PolyRegisters { words }
}

fn random_regs(rng: &mut Rng) -> PolyRegisters {
    let mut words = [0u64; 8];
    for w in &mut words {
        *w = rng.next_u64();
    }
    PolyRegisters { words }
}

/// Q32.32 samples → the Q32.96 register value.
fn q96(samples_q32: i128) -> i128 {
    samples_q32 << 64
}

/// The kind of numeric edge a list leans on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Flavor {
    /// Random everything.
    General,
    /// CW paths whose contributions are exact rounding ties (n + ½ LSB).
    Ties,
    /// Subnormal amplitudes on a huge scale, so the output depends on them.
    Subnormal,
    /// Phase registers that wrap many times within the block.
    PhaseWrap,
    /// Sums near the headroom limit (large but valid).
    NearHeadroom,
}

pub struct ListSpec {
    pub len: u64,
    pub tap_kind: u32,
    pub flavor: Flavor,
    /// Peak contribution per path, log2 LSB.
    pub max_log2_lsb: u32,
}

fn tables(rng: &mut Rng) -> EdgeTableArena {
    let mut t = EdgeTableArena::default();
    let count = rng.range(1, 4);
    let plateau = [rng.f32_in(-1.2, 1.2), rng.f32_in(-1.2, 1.2)];
    for _ in 0..count {
        let log2_res = rng.range(0, 7) as u32;
        let n = rng.range(2, 120) as usize;
        let mut pts: Vec<[f32; 2]> = (0..n)
            .map(|i| {
                let f = i as f32 / (n - 1) as f32;
                [
                    plateau[0] * f + rng.f32_in(-0.05, 0.05),
                    plateau[1] * f + rng.f32_in(-0.05, 0.05),
                ]
            })
            .collect();
        pts[n - 1] = plateau;
        // Table origin a few samples before the edge.
        let u_lo = -rng.irange(0, 8 << 32);
        t.push(u_lo, log2_res, &pts).unwrap();
    }
    t
}

fn windows(rng: &mut Rng) -> SourceWindowArena {
    let mut w = SourceWindowArena::default();
    let count = rng.range(0, 3);
    for _ in 0..count {
        if rng.chance(0.5) {
            chip_window(rng, &mut w);
            continue;
        }
        let log2_up = rng.range(0, 5) as u32;
        let n = rng.range(6, 600) as usize;
        let pts: Vec<[f32; 2]> = (0..n)
            .map(|_| [rng.f32_in(-1.0, 1.0), rng.f32_in(-1.0, 1.0)])
            .collect();
        w.push(log2_up, &pts).unwrap();
    }
    w
}

/// The tables of a kernel of 2^`log2_up` branches with random sums.
pub fn chip_tables(rng: &mut Rng, log2_up: u32) -> Arc<ChipTables> {
    let taps = rng.range(1, 90) as usize;
    let groups = taps.div_ceil(8);
    let sums = (0..(groups * CHIP_PATTERNS) << log2_up)
        .map(|_| [rng.unit() * 2.0 - 1.0, rng.unit() * 2.0 - 1.0])
        .collect();
    Arc::new(ChipTables::new(log2_up, taps, sums, 1.5 * groups as f64).unwrap())
}

/// Appends a window of random chips behind a kernel of random taps: any U the work list
/// allows, any branch, and points that cross chips. A kernel may serve several windows.
fn chip_window(rng: &mut Rng, w: &mut SourceWindowArena) {
    let tables = if !w.kernels.is_empty() && rng.chance(0.3) {
        Arc::clone(&w.kernels[0])
    } else {
        let log2_up = rng.range(0, 8) as u32;
        chip_tables(rng, log2_up)
    };
    let n = rng.range(6, 3000) as u32;
    let up = 1u32 << tables.log2_up();
    let branch = rng.range(0, u64::from(up) - 1) as u32;
    // The chips the points read, and sometimes a few more on both sides.
    let newest = tables.taps() as u32 - 1 + rng.range(0, 3) as u32;
    let chips = newest + ((branch + n - 1) >> tables.log2_up()) + 1 + rng.range(0, 3) as u32;
    let words: Vec<u32> = (0..(chips as usize + 8).div_ceil(32))
        .map(|_| rng.next_u64() as u32)
        .collect();
    let window = ChipWindow {
        scale: rng.unit() * 2.0 - 1.0,
        chips,
        newest,
        branch,
        ..ChipWindow::default()
    };
    w.push_chips(n, &tables, window, &words).unwrap();
}

/// A random amplitude cubic whose peak contribution is about 2^log2 LSB at `lsb`.
fn amplitude(rng: &mut Rng, seg_len: u64, lsb: f32, log2: u32) -> AmplitudePoly {
    let peak = (libm::exp2(f64::from(log2)) / f64::from(lsb)) as f32;
    let c0 = peak * rng.f32_in(-1.0, 1.0);
    let c1 = peak * rng.f32_in(-0.3, 0.3);
    let c2 = peak * rng.f32_in(-0.2, 0.2);
    let c3 = peak * rng.f32_in(-0.1, 0.1);
    AmplitudePoly {
        c: [c0, c1, c2, c3],
        inv_len: (1.0 / seg_len as f64) as f32,
    }
}

/// A monotone coordinate in Q32.32 samples over `seg_len` samples, starting at `w0`
/// with slope `slope` (Q32.32 per sample) and optional positive curvature.
fn coord(rng: &mut Rng, w0: i64, slope: i64, curve: bool) -> PolyRegisters {
    let d0 = q96(i128::from(w0)) + i128::from(rng.next_u64() >> 1);
    let d1 = q96(i128::from(slope)) + i128::from(rng.next_u64() >> 8);
    let (d2, d3) = if curve {
        (
            i128::from(rng.next_u64() >> rng.range(20, 63)),
            i128::from(rng.next_u64() >> rng.range(40, 63)),
        )
    } else {
        (0, 0)
    };
    regs([d0, d1, d2, d3])
}

fn phase_regs(rng: &mut Rng, flavor: Flavor) -> PolyRegisters {
    match flavor {
        Flavor::Ties => PolyRegisters::default(),
        Flavor::PhaseWrap => {
            // A frequency near ±Nyquist plus curvature: the phase wraps every sample or
            // two, and the 128-bit registers wrap too.
            let mut r = random_regs(rng);
            r.words[3] = 0x7FFF_0000_0000_0000 ^ (rng.next_u64() >> 20);
            r
        }
        _ => random_regs(rng),
    }
}

/// One random, valid work list.
pub fn work_list(rng: &mut Rng, spec: &ListSpec) -> BlockWorkList {
    let len = spec.len;
    let lsb = match spec.flavor {
        Flavor::Ties => 1_073_741_824.0,                  // 2^30
        Flavor::Subnormal => f32::from_bits(0x7F00_0000), // 2^127
        _ => libm::exp2(rng.unit() * 40.0 + 20.0) as f32,
    };
    let block = rng.range(0, 1000);
    let mut list = BlockWorkList {
        target: TargetDesc {
            response: [rng.next_u64() as u8; 32],
            tap_kind: spec.tap_kind,
            lsb_per_volt: lsb,
        },
        block,
        first_sample: block * len,
        len,
        paths: Vec::new(),
        cw: Vec::new(),
        trains: Vec::new(),
        pulses: Vec::new(),
        continuous: Vec::new(),
        tables: Arc::new(tables(rng)),
        windows: Arc::new(windows(rng)),
    };
    let npaths = match spec.flavor {
        Flavor::NearHeadroom => rng.range(1, 6),
        _ => rng.range(0, 10),
    };
    for _ in 0..npaths {
        // Segments: the whole block, or a random sub-range.
        let (first, seg_len) = if rng.chance(0.5) {
            (0, len)
        } else {
            let first = rng.range(0, len - 1);
            (first, rng.range(1, len - first))
        };
        let log2 = match spec.flavor {
            Flavor::NearHeadroom => 58,
            _ => rng.range(0, u64::from(spec.max_log2_lsb)) as u32,
        };
        let mut kinds = vec![EMISSION_CW];
        if spec.flavor == Flavor::General || spec.flavor == Flavor::PhaseWrap {
            kinds.push(EMISSION_PULSE_TRAIN);
            if !list.windows.headers.is_empty() {
                kinds.push(EMISSION_CONTINUOUS);
            }
        }
        let kind = rng.pick(&kinds);
        let mut seg = PathSegment {
            delay: random_regs(rng),
            coord: PolyRegisters::default(),
            phase: phase_regs(rng, spec.flavor),
            block,
            amplitude: amplitude(rng, seg_len, lsb, log2),
            target: 0,
            coord_units: COORD_TARGET_SAMPLES,
            coord_source: rng.range(0, 5) as u32,
            emission: EmissionRef { kind, index: 0 },
            first: first as u32,
            len: seg_len as u32,
        };
        match spec.flavor {
            Flavor::Ties => {
                // pr = 1, m = (n + ½): an exact tie, both signs.
                let n = rng.irange(-(1 << 22), 1 << 22);
                let v = (n as f64 + 0.5) / 1_073_741_824.0;
                seg.amplitude = AmplitudePoly {
                    c: [v as f32, 0.0, 0.0, 0.0],
                    inv_len: (1.0 / seg_len as f64) as f32,
                };
            }
            Flavor::Subnormal => {
                // |a| below the smallest normal f32 (1.18e-38): m = a·2^127 is a few
                // LSB, so flushing a to zero would change the output.
                let sub = |rng: &mut Rng| {
                    let bits = rng.range(1, 0x007F_FFFF) as u32;
                    let x = f32::from_bits(bits);
                    if rng.chance(0.5) { -x } else { x }
                };
                seg.amplitude = AmplitudePoly {
                    c: [sub(rng), sub(rng), sub(rng), sub(rng)],
                    inv_len: (1.0 / seg_len as f64) as f32,
                };
            }
            _ => {}
        }
        match kind {
            EMISSION_CW => {
                seg.emission.index = list.cw.len() as u32;
                let env = if spec.flavor == Flavor::Ties {
                    [1.0, 0.0]
                } else {
                    [rng.f32_in(-1.0, 1.0), rng.f32_in(-1.0, 1.0)]
                };
                list.cw.push(CwEmission { envelope: env });
                let w0 = rng.irange(-(1 << 50), 1 << 50);
                let slope = rng.irange(0, 4 << 32);
                let curve = rng.chance(0.5);
                seg.coord = coord(rng, w0, slope, curve);
            }
            EMISSION_PULSE_TRAIN => {
                seg.emission.index = list.trains.len() as u32;
                // Coordinate from about −40 samples, slope near one sample per sample.
                let w0 = rng.irange(-(40 << 32), 10 << 32);
                let slope = (1i64 << 32) + rng.irange(-(1 << 22), 1 << 22);
                let curve = rng.chance(0.3);
                seg.coord = coord(rng, w0, slope, curve);
                let count = rng.range(1, 6) as usize;
                let nt = list.tables.headers.len() as u64;
                let span = (seg_len as i64 + 50) << 32;
                let mut starts: Vec<i64> =
                    (0..count).map(|_| rng.irange(-(30 << 32), span)).collect();
                starts.sort_unstable();
                let first_pulse = list.pulses.len() as u32;
                for s in starts {
                    list.pulses.push(Pulse {
                        start: s,
                        fall_start: s + rng.irange(0, 20 << 32),
                        amplitude: rng.f32_in(-2.0, 2.0),
                        rise_table: rng.range(0, nt - 1) as u32,
                        fall_table: rng.range(0, nt - 1) as u32,
                        _pad: 0,
                    });
                }
                list.trains.push(PulseTrain {
                    first_pulse,
                    pulse_count: count as u32,
                });
            }
            _ => {
                let wi = rng.range(0, list.windows.headers.len() as u64 - 1) as u32;
                seg.emission.index = list.continuous.len() as u32;
                list.continuous.push(ContinuousEmission {
                    window: wi,
                    _pad: 0,
                });
                seg.coord_units = COORD_NATIVE_SAMPLES;
                let h = list.windows.headers[wi as usize];
                let up = 1i64 << h.log2_up;
                // Endpoint cells in [2, len − 4]: coordinate (cells / U) in Q32.32.
                let lo = (3i64 << 32) / up;
                let hi = ((i64::from(h.len) - 5) << 32) / up;
                if hi <= lo {
                    continue;
                }
                let w0 = rng.irange(lo, hi);
                let room = hi - w0;
                let slope = if seg_len > 1 {
                    rng.irange(0, room / (seg_len as i64 - 1))
                } else {
                    0
                };
                seg.coord = regs([q96(i128::from(w0)), q96(i128::from(slope)), 0, 0]);
            }
        }
        list.paths.push(seg);
        if list.validate().is_err() {
            list.paths.pop();
        }
    }
    list.validate().expect("generated list is valid");
    list
}
