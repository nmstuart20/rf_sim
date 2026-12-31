//! Render backend interface and CPU reference backend.
//! Per the plan section "Compute backends and scaling", this crate consumes flat
//! block work lists with stateless kernels and checked i64 accumulation.
//! CPU output supplies the bit-exact reference for every alternate backend.
//!
//! # Per-sample kernel (contracts §5.2)
//!
//! For each path segment and each block sample k in `[first, first + len)`, with the
//! segment-local index j = k − first, in this order, with every f32 operation separate:
//!
//! 1. `a = amplitude.eval(j)` (volts, Horner from scratch).
//! 2. Envelope `(er, ei)`: the CW envelope, or for a pulse train
//!    `Σ_i A_i·(G_rise(w − start_i) − G_fall(w − fall_start_i))` over the train's pulses
//!    in order, with w the waveform coordinate at j. Each G is a linear interpolation
//!    of its edge table ([`edge_value`]). For a continuous emission, the 6-tap Farrow
//!    interpolation of its stage-1 window at w ([`farrow_value`]).
//! 3. `(s, c) = sincos(phase(j))`.
//! 4. `pr = er·c − ei·s`, `pi = er·s + ei·c`.
//! 5. `m = a·lsb_per_volt`, `I = pr·m`, `Q = pi·m`.
//! 6. Each component rounds ties-to-even to i64 and is added with a checked add.
//!
//! The polynomials jump to where the chunk enters the segment and then step, and jump and step agree bit
//! for bit. Every other quantity is computed from k or w alone. Every per-sample
//! contribution is therefore independent of chunking, and integer addition makes the sum
//! independent of path order and thread count.
//!
//! Render devices, emitter partitions and the exact host reduction of multi-device
//! rendering are in [`device`] (contracts §24).
//!
//! Dependencies: iqsim-core, iqsim-worklist, iqsim-waveform, iqsim-receiver (the
//! finalization interface of [`device`]).

#![forbid(unsafe_code)]

pub mod device;
pub mod synthetic;

use std::fmt;

use iqsim_core::{Delay, NumericError, Phase, f32_to_i64_ties_even, sincos};
use iqsim_worklist::{
    BlockWorkList, EMISSION_CONTINUOUS, EMISSION_CW, EMISSION_PULSE_TRAIN, EdgeTableArena,
    FARROW_BEFORE, PathSegment, Pulse, SourceWindowArena, WINDOW_CHIPS, WorkListError,
};

/// A render failure. Every variant is a hard error: no partial block is valid.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RenderError {
    /// The work list failed validation.
    WorkList(WorkListError),
    /// The accumulator slice is not `2 · len` long.
    AccumulatorLength {
        /// Expected length (I/Q interleaved).
        expected: usize,
        /// Supplied length.
        actual: usize,
    },
    /// A contribution was not finite or does not fit i64.
    Contribution {
        /// Local sample index.
        k: u64,
    },
    /// An accumulator add overflowed i64 (the headroom proof was violated).
    Overflow {
        /// Local sample index.
        k: u64,
    },
    /// A polynomial operation failed.
    Numeric(NumericError),
    /// A device backend failed outside the kernel's own checks (a GPU driver call),
    /// with the device API's error code. The block has no valid output.
    Device {
        /// The device API's error code (CUDA: the `CUresult` value).
        code: u32,
    },
    /// A multi-device assignment is malformed (contracts §24).
    Assignment(&'static str),
}

impl fmt::Display for RenderError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::WorkList(e) => write!(f, "invalid work list: {e}"),
            Self::AccumulatorLength { expected, actual } => {
                write!(f, "accumulator holds {actual} values, expected {expected}")
            }
            Self::Contribution { k } => {
                write!(f, "contribution at sample {k} is not finite or exceeds i64")
            }
            Self::Overflow { k } => write!(f, "accumulator overflow at sample {k}"),
            Self::Numeric(e) => write!(f, "numeric error: {e}"),
            Self::Device { code } => write!(f, "GPU backend failed (CUDA error code {code})"),
            Self::Assignment(e) => write!(f, "invalid device assignment: {e}"),
        }
    }
}

impl std::error::Error for RenderError {}

impl From<NumericError> for RenderError {
    fn from(e: NumericError) -> Self {
        Self::Numeric(e)
    }
}

/// A render backend: adds a block's contributions into a target's accumulators.
pub trait Backend {
    /// Adds every path of `work` into `acc`, I/Q interleaved (`acc[2k]` = I,
    /// `acc[2k+1]` = Q, `len = 2·work.len`). The caller owns zeroing and reduction.
    fn render(&self, work: &BlockWorkList, acc: &mut [i64]) -> Result<(), RenderError>;
}

/// Value of an edge table at coordinate `u` (Q32.32 target samples, relative to the
/// edge start): 0 below the table, the plateau from the last point on, linear
/// interpolation in between. The interpolation weight is the top ≤ 24 bits of the
/// fractional cell position, so its conversion to f32 is exact.
#[inline]
pub fn edge_value(tables: &EdgeTableArena, table: u32, u: i64) -> [f32; 2] {
    let h = &tables.headers[table as usize];
    // |u| < 2⁶³ and |u_lo| < 2⁶², so the difference can leave i64 only far outside the
    // table, where saturation gives the same answer (0 below, plateau above).
    let d = u.saturating_sub(h.u_lo);
    if d < 0 {
        return [0.0, 0.0];
    }
    let frac_bits = 32 - h.log2_res;
    let pos = (d >> frac_bits) as u64;
    if pos >= u64::from(h.len) - 1 {
        return h.plateau;
    }
    let frac = (d as u64) & ((1u64 << frac_bits) - 1);
    let w = if frac_bits > 24 {
        ((frac >> (frac_bits - 24)) as f32) * (1.0 / 16_777_216.0)
    } else {
        (frac as f32) * (1.0 / (1u64 << frac_bits) as f32)
    };
    let i = h.first as usize + pos as usize;
    let g0 = tables.points[i];
    let g1 = tables.points[i + 1];
    let dr = g1[0] - g0[0];
    let di = g1[1] - g0[1];
    [g0[0] + dr * w, g0[1] + di * w]
}

/// Power-basis coefficients of the 6-point Lagrange interpolator with nodes −2..3,
/// `FARROW[j][i]` = coefficient of μ^j for node i − 2, each the exact rational rounded
/// to f32 (contracts §5.6). Row 0 is the identity on node 0 and is not used.
pub const FARROW: [[f32; 6]; 6] = [
    [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
    [
        1.0 / 20.0,
        -1.0 / 2.0,
        -1.0 / 3.0,
        1.0,
        -1.0 / 4.0,
        1.0 / 30.0,
    ],
    [
        -1.0 / 24.0,
        2.0 / 3.0,
        -5.0 / 4.0,
        2.0 / 3.0,
        -1.0 / 24.0,
        0.0,
    ],
    [
        -1.0 / 24.0,
        -1.0 / 24.0,
        5.0 / 12.0,
        -7.0 / 12.0,
        7.0 / 24.0,
        -1.0 / 24.0,
    ],
    [
        1.0 / 24.0,
        -1.0 / 6.0,
        1.0 / 4.0,
        -1.0 / 6.0,
        1.0 / 24.0,
        0.0,
    ],
    [
        -1.0 / 120.0,
        1.0 / 24.0,
        -1.0 / 12.0,
        1.0 / 12.0,
        -1.0 / 24.0,
        1.0 / 120.0,
    ],
];

/// Max over μ ∈ [0, 1) of Σ|ℓ_i(μ)| for [`FARROW`] (1.3910…, rounded up): the factor by
/// which interpolation can exceed the window's peak.
pub const FARROW_LEBESGUE: f64 = 1.3911;

/// Value of source window `window` at native coordinate `w` (Q32.32, relative to the
/// window's z\[0\]) by the 6-tap Farrow kernel. The caller guarantees, through
/// [`BlockWorkList::validate`], that all six taps lie inside the window.
///
/// Operation order, per component, every f32 operation separate: `u = w << log2_up`,
/// `m = u >> 32`, μ = the top 24 bits of the fraction (exact in f32);
/// `c_j = Σ_{i=0..5} FARROW[j][i]·z[m − 2 + i]` for j = 1..5 in increasing i, starting
/// from the i = 0 product; then `y = z[m] + μ·(c1 + μ·(c2 + μ·(c3 + μ·(c4 + μ·c5))))`
/// evaluated from the innermost term outward.
#[inline]
pub fn farrow_value(windows: &SourceWindowArena, window: u32, w: i64) -> [f32; 2] {
    let h = &windows.headers[window as usize];
    let u = w << h.log2_up;
    let m = (u >> 32) as usize;
    let mu = (((u as u64) & 0xFFFF_FFFF) >> 8) as f32 * (1.0 / 16_777_216.0);
    let base = m - FARROW_BEFORE as usize;
    let z: [[f32; 2]; 6] = if h.form == WINDOW_CHIPS {
        let chips = &windows.chips[h.first as usize];
        std::array::from_fn(|i| windows.chip_point(chips, (base + i) as u32))
    } else {
        let base = h.first as usize + base;
        std::array::from_fn(|i| windows.samples[base + i])
    };
    let mut out = [0.0_f32; 2];
    for (part, o) in out.iter_mut().enumerate() {
        let mut c = [0.0_f32; 6];
        for (j, cj) in c.iter_mut().enumerate().skip(1) {
            let row = &FARROW[j];
            let mut acc = row[0] * z[0][part];
            for i in 1..6 {
                acc += row[i] * z[i][part];
            }
            *cj = acc;
        }
        let mut y = c[5];
        for j in (1..5).rev() {
            y = c[j] + mu * y;
        }
        *o = z[2][part] + mu * y;
    }
    out
}

/// The multithreaded CPU golden-reference backend.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct CpuBackend {
    threads: usize,
    chunk_len: Option<u64>,
}

impl CpuBackend {
    /// A backend using `threads` worker threads (at least 1). The block is split into
    /// `threads` contiguous chunks.
    pub fn new(threads: usize) -> Self {
        Self {
            threads: threads.max(1),
            chunk_len: None,
        }
    }

    /// Uses chunks of `chunk_len` samples (at least 1), dealt round-robin to the
    /// threads. Output does not depend on it; tests use odd sizes to show that.
    pub fn with_chunk_len(mut self, chunk_len: u64) -> Self {
        self.chunk_len = Some(chunk_len.max(1));
        self
    }
}

/// One path's state prepared for a chunk.
struct PathChunk<'a> {
    path: &'a PathSegment,
    /// Pulses of the train that can be non-zero inside the chunk (empty for CW).
    pulses: Vec<&'a Pulse>,
    cw: [f32; 2],
    kind: u32,
    window: u32,
}

fn render_chunk(
    work: &BlockWorkList,
    k0: u64,
    acc: &mut [i64],
    lsb_per_volt: f32,
) -> Result<(), RenderError> {
    let n = (acc.len() / 2) as u64;
    let k1 = k0 + n;
    let tables = &*work.tables;
    for path in &work.paths {
        // The part of the chunk this segment covers, [s0, s1) in block samples. The
        // segment's polynomials are in j = k − first.
        let first = u64::from(path.first);
        let seg_len = u64::from(path.len);
        let s0 = k0.max(first);
        let s1 = k1.min(first + seg_len);
        if s0 >= s1 {
            continue;
        }
        let (j0, j1) = (s0 - first, s1 - first);
        let coord = path.coord.to_poly::<Delay>(seg_len)?;
        let phase = path.phase.to_poly::<Phase>(seg_len)?;
        let mut pc = PathChunk {
            path,
            pulses: Vec::new(),
            cw: [0.0, 0.0],
            kind: path.emission.kind,
            window: 0,
        };
        if pc.kind == EMISSION_CW {
            pc.cw = work.cw[path.emission.index as usize].envelope;
        } else if pc.kind == EMISSION_CONTINUOUS {
            pc.window = work.continuous[path.emission.index as usize].window;
        } else {
            debug_assert_eq!(path.emission.kind, EMISSION_PULSE_TRAIN);
            // The coordinate is non-decreasing over a segment (checked by `validate`),
            // so the chunk's part spans [w(j0), w(j1 − 1)].
            let w_lo = coord.eval(j0)?.to_bits();
            let w_hi = coord.eval(j1 - 1)?.to_bits();
            let train = work.trains[path.emission.index as usize];
            let first = train.first_pulse as usize;
            for p in &work.pulses[first..first + train.pulse_count as usize] {
                let (on, off) = tables.pulse_extent(p);
                if on <= w_hi && off >= w_lo {
                    pc.pulses.push(p);
                }
            }
            if pc.pulses.is_empty() {
                continue;
            }
        }
        let mut coord_c = coord.cursor(j0)?;
        let mut phase_c = phase.cursor(j0)?;
        for j in j0..j1 {
            let k = first + j;
            let a = pc.path.amplitude.eval(j);
            let env = if pc.kind == EMISSION_CW {
                pc.cw
            } else if pc.kind == EMISSION_CONTINUOUS {
                farrow_value(&work.windows, pc.window, coord_c.value().to_bits())
            } else {
                let w = coord_c.value().to_bits();
                let mut e = [0.0_f32, 0.0_f32];
                for p in &pc.pulses {
                    let r = edge_value(tables, p.rise_table, w - p.start);
                    let f = edge_value(tables, p.fall_table, w - p.fall_start);
                    let dr = r[0] - f[0];
                    let di = r[1] - f[1];
                    e[0] += p.amplitude * dr;
                    e[1] += p.amplitude * di;
                }
                e
            };
            let (s, c) = sincos(phase_c.value());
            let pr = env[0] * c - env[1] * s;
            let pi = env[0] * s + env[1] * c;
            let m = a * lsb_per_volt;
            let vi = f32_to_i64_ties_even(pr * m).map_err(|_| RenderError::Contribution { k })?;
            let vq = f32_to_i64_ties_even(pi * m).map_err(|_| RenderError::Contribution { k })?;
            let i = (k - k0) as usize;
            let slot = &mut acc[2 * i..2 * i + 2];
            slot[0] = slot[0].checked_add(vi).ok_or(RenderError::Overflow { k })?;
            slot[1] = slot[1].checked_add(vq).ok_or(RenderError::Overflow { k })?;
            coord_c.step();
            phase_c.step();
        }
    }
    Ok(())
}

impl Backend for CpuBackend {
    fn render(&self, work: &BlockWorkList, acc: &mut [i64]) -> Result<(), RenderError> {
        work.validate().map_err(RenderError::WorkList)?;
        let expected = 2 * work.len as usize;
        if acc.len() != expected {
            return Err(RenderError::AccumulatorLength {
                expected,
                actual: acc.len(),
            });
        }
        let chunk = self
            .chunk_len
            .unwrap_or_else(|| work.len.div_ceil(self.threads as u64))
            .min(work.len);
        let lsb = work.target.lsb_per_volt;
        let mut chunks: Vec<(u64, &mut [i64])> = acc
            .chunks_mut(2 * chunk as usize)
            .enumerate()
            .map(|(i, c)| (i as u64 * chunk, c))
            .collect();
        let threads = self.threads.min(chunks.len());
        if threads <= 1 {
            for (k0, c) in chunks {
                render_chunk(work, k0, c, lsb)?;
            }
            return Ok(());
        }
        // Deal chunks round-robin; report the error of the lowest failing chunk so the
        // outcome does not depend on scheduling.
        let mut buckets: Vec<Vec<(u64, &mut [i64])>> = (0..threads).map(|_| Vec::new()).collect();
        for (i, c) in chunks.drain(..).enumerate() {
            buckets[i % threads].push(c);
        }
        let results: Vec<Vec<(u64, Result<(), RenderError>)>> = std::thread::scope(|s| {
            let handles: Vec<_> = buckets
                .into_iter()
                .map(|bucket| {
                    s.spawn(move || {
                        bucket
                            .into_iter()
                            .map(|(k0, c)| (k0, render_chunk(work, k0, c, lsb)))
                            .collect::<Vec<_>>()
                    })
                })
                .collect();
            handles
                .into_iter()
                .map(|h| h.join().expect("render worker panicked"))
                .collect()
        });
        let mut errors: Vec<(u64, RenderError)> = results
            .into_iter()
            .flatten()
            .filter_map(|(k0, r)| r.err().map(|e| (k0, e)))
            .collect();
        errors.sort_by_key(|(k0, _)| *k0);
        match errors.first() {
            Some((_, e)) => Err(*e),
            None => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use iqsim_core::wide::U128;
    use iqsim_core::{DelayPoly, PhasePoly};
    use iqsim_worklist::{
        AmplitudePoly, COORD_TARGET_SAMPLES, CwEmission, EmissionRef, PolyRegisters, TargetDesc,
    };
    use std::sync::Arc;

    /// Registers of the same polynomial with its origin moved to index `s`:
    /// `(p(s), Δ1(s), Δ2(s), D3)`, the cursor state at s (contracts §1.3).
    fn shifted(r: &PolyRegisters, s: u64) -> PolyRegisters {
        let w = &r.words;
        let d = [0, 1, 2, 3].map(|j| U128::new(w[2 * j + 1], w[2 * j]));
        let c2 = s * s.saturating_sub(1) / 2;
        let p = d[0]
            .wrapping_add(d[1].wrapping_mul_u64(s))
            .wrapping_add(d[2].wrapping_mul_u64(c2))
            .wrapping_add(d[3].wrapping_mul_u64(if s >= 2 { c2 * (s - 2) / 3 } else { 0 }));
        let d1 = d[1]
            .wrapping_add(d[2].wrapping_mul_u64(s))
            .wrapping_add(d[3].wrapping_mul_u64(c2));
        let d2 = d[2].wrapping_add(d[3].wrapping_mul_u64(s));
        let mut words = [0; 8];
        for (j, x) in [p, d1, d2, d[3]].iter().enumerate() {
            words[2 * j] = x.lo;
            words[2 * j + 1] = x.hi;
        }
        PolyRegisters { words }
    }

    #[test]
    fn segments_render_their_range_and_a_split_path_equals_the_whole() {
        let len = 1000;
        let phase = PhasePoly::from_f64_differences([0.1, 0.0123, 3e-6, -2e-9], len).unwrap();
        let coord = DelayPoly::from_f64_differences([0.0, 1.0, 0.0, 0.0], len).unwrap();
        let whole = PathSegment {
            delay: PolyRegisters::from_poly(&coord),
            coord: PolyRegisters::from_poly(&coord),
            phase: PolyRegisters::from_poly(&phase),
            block: 0,
            amplitude: AmplitudePoly::constant(1e-3, len),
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
        let list = |paths: Vec<PathSegment>| BlockWorkList {
            target: TargetDesc {
                response: [0; 32],
                tap_kind: 2,
                lsb_per_volt: 1e12,
            },
            block: 0,
            first_sample: 0,
            len,
            paths,
            cw: vec![CwEmission {
                envelope: [1.0, 0.0],
            }],
            trains: vec![],
            pulses: vec![],
            continuous: vec![],
            tables: Arc::new(EdgeTableArena::default()),
            windows: Arc::new(SourceWindowArena::default()),
        };
        let render = |w: &BlockWorkList, b: CpuBackend| {
            let mut acc = vec![0_i64; 2 * len as usize];
            b.render(w, &mut acc).unwrap();
            acc
        };
        let reference = render(&list(vec![whole]), CpuBackend::new(1));
        let cuts = [0_u64, 37, 600, len];
        let parts: Vec<PathSegment> = cuts
            .windows(2)
            .map(|c| {
                let n = c[1] - c[0];
                PathSegment {
                    delay: shifted(&whole.delay, c[0]),
                    coord: shifted(&whole.coord, c[0]),
                    phase: shifted(&whole.phase, c[0]),
                    amplitude: AmplitudePoly::constant(1e-3, n),
                    first: c[0] as u32,
                    len: n as u32,
                    ..whole
                }
            })
            .collect();
        let split = list(parts.clone());
        for b in [
            CpuBackend::new(1),
            CpuBackend::new(3),
            CpuBackend::new(2).with_chunk_len(1),
            CpuBackend::new(4).with_chunk_len(77),
        ] {
            assert_eq!(render(&split, b), reference);
        }
        // One segment alone writes only its own range.
        let mid = render(&list(vec![parts[1]]), CpuBackend::new(2).with_chunk_len(50));
        for k in 0..len as usize {
            let inside = (37..600).contains(&k);
            assert_eq!(mid[2 * k] != 0 || mid[2 * k + 1] != 0, inside, "k = {k}");
            if inside {
                assert_eq!(mid[2 * k..2 * k + 2], reference[2 * k..2 * k + 2]);
            }
        }
    }

    #[test]
    fn edge_value_regions_and_interpolation() {
        let mut t = EdgeTableArena::default();
        // Points at u = 2, 2.25, 2.5 (log2_res 2).
        let id = t
            .push(2 << 32, 2, &[[0.0, 0.0], [1.0, -1.0], [2.0, 0.5]])
            .unwrap();
        assert_eq!(edge_value(&t, id, (2 << 32) - 1), [0.0, 0.0]);
        assert_eq!(edge_value(&t, id, 2 << 32), [0.0, 0.0]);
        assert_eq!(edge_value(&t, id, (2 << 32) + (1 << 29)), [0.5, -0.5]);
        assert_eq!(edge_value(&t, id, (2 << 32) + (1 << 30)), [1.0, -1.0]);
        assert_eq!(edge_value(&t, id, (2 << 32) + (1 << 31)), [2.0, 0.5]);
        assert_eq!(edge_value(&t, id, 100 << 32), [2.0, 0.5]);
    }

    #[test]
    fn farrow_reproduces_quintics_and_meets_its_lebesgue_bound() {
        // A quintic through the nodes is reproduced exactly (up to f32 rounding), and
        // the coefficient rows sum to the identity's polynomial (Σ_i row_j = δ_j0).
        let p = |x: f64| 0.3 + x * (-0.2 + x * (0.05 + x * (0.01 + x * (-0.002 + x * 0.0003))));
        let mut a = SourceWindowArena::default();
        let pts: Vec<[f32; 2]> = (0..12).map(|i| [p(f64::from(i)) as f32, 0.0]).collect();
        let win = a.push(0, &pts).unwrap();
        for k in 0..=64 {
            let x = 4.0 + f64::from(k) / 64.0;
            let w = (x * 4_294_967_296.0) as i64;
            let v = farrow_value(&a, win, w);
            assert!((f64::from(v[0]) - p(x)).abs() < 2e-6, "x = {x}");
        }
        for row in &FARROW[1..] {
            let s: f64 = row.iter().map(|&c| f64::from(c)).sum();
            assert!(s.abs() < 1e-7);
        }
        // Lebesgue constant by brute force over μ.
        let mut leb = 0.0_f64;
        for k in 0..=4096 {
            let mu = f64::from(k) / 4096.0;
            let mut s = 0.0;
            for i in -2..=3_i32 {
                let mut l = 1.0;
                for j in -2..=3_i32 {
                    if j != i {
                        l *= (mu - f64::from(j)) / f64::from(i - j);
                    }
                }
                s += f64::abs(l);
            }
            leb = leb.max(s);
        }
        assert!(
            leb <= FARROW_LEBESGUE && leb > FARROW_LEBESGUE - 1e-3,
            "{leb}"
        );
    }
}
