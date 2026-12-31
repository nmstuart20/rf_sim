//! Windows that carry chips instead of points (contracts §5.6): the same bits as stage 1 on
//! the host, and every malformed one is rejected before a backend follows an index.

#![forbid(unsafe_code)]

use std::sync::Arc;

use iqsim_core::{ResponseSpec, SampleRate, TapKind, TapResponse};
use iqsim_render::farrow_value;
use iqsim_waveform::continuous::source_response;
use iqsim_waveform::{EndPolicy, MemorySource, ResampleKernel, SourceTimeline};
use iqsim_worklist::{ChipWindow, SourceWindowArena, WINDOW_CHIPS, WorkListError};

fn rate(hz: u64) -> SampleRate {
    SampleRate::from_hz(hz).unwrap()
}

/// A response that passes `pass` and stops at `stop` thousandths of `hz` (one-sided).
fn spec(hz: u64, pass: i64, stop: i64) -> ResponseSpec {
    ResponseSpec {
        passband_edge_uhz: hz as i64 * 1000 * pass,
        stopband_edge_uhz: hz as i64 * 1000 * stop,
        stopband_atten_mdb: 80_000,
        group_delay_ps: 0,
    }
}

fn receiver(hz: u64) -> TapResponse {
    let kind = TapKind::VirtualReceiver;
    TapResponse::new(kind, spec(hz, 375, 475), rate(hz), 0).unwrap()
}

/// A kernel of 1.023 Mchip/s chips for a receiver of `hz` samples per second, behind a
/// transmitter of `band` samples per second.
fn kernel(hz: u64, band: u64) -> ResampleKernel {
    let phi = source_response(rate(band), spec(band, 375, 475)).unwrap();
    ResampleKernel::build_chips(rate(1_023_000), &phi, &receiver(hz), 1_234_000_000).unwrap()
}

/// Chips without a pattern.
fn chips(n: usize) -> MemorySource {
    MemorySource(
        (0..n as u64)
            .map(|i| {
                let bit = (i.wrapping_mul(0x9E37_79B9_7F4A_7C15) >> 40).count_ones() % 2;
                [if bit == 1 { 1.0 } else { -1.0 }, 0.0]
            })
            .collect(),
    )
}

const TIMELINE: SourceTimeline = SourceTimeline {
    len: 3000,
    policy: EndPolicy::ZeroPad,
};

/// An arena with one window of chips, and the same window as points.
fn pair(k: &ResampleKernel, m_lo: i64, len: usize, scale: f64) -> [SourceWindowArena; 2] {
    let mut src = chips(3000);
    let samples = k.read_window(&TIMELINE, &mut src, m_lo, len).unwrap();
    let bits = k.pack_chips(&samples, m_lo, len).expect("only chips");
    let mut packed = SourceWindowArena::default();
    let window = ChipWindow {
        scale,
        chips: bits.chips,
        newest: bits.newest,
        branch: bits.branch,
        ..ChipWindow::default()
    };
    let tables = k.chip_tables().unwrap();
    // A first window, so that no index is zero by chance.
    packed
        .push_chips(len as u32, tables, window, &bits.words)
        .unwrap();
    assert_eq!(
        packed
            .push_chips(len as u32, tables, window, &bits.words)
            .unwrap(),
        1
    );
    assert_eq!(packed.kernels.len(), 1);
    let mut points = SourceWindowArena::default();
    let z = k
        .filter_window(&TIMELINE, &mut src, m_lo, len, scale)
        .unwrap();
    points.push(k.log2_up(), &z).unwrap();
    [packed, points]
}

#[test]
fn chips_give_the_bits_of_the_filtered_points() {
    let mut seen = Vec::new();
    for (hz, band) in [
        (1_000_000, 1_000_000),
        (4_000_000, 8_000_000),
        (16_000_000, 16_000_000),
        (40_000_000, 40_000_000),
    ] {
        let k = kernel(hz, band);
        seen.push(k.log2_up());
        // Starts on and off a chip edge; the shortest window and one of many chips.
        for (m_lo, len) in [
            (900 << k.log2_up(), 6),
            ((900 << k.log2_up()) + 13, (500 << k.log2_up()) + 1),
        ] {
            let [packed, points] = pair(&k, m_lo, len, 0.7);
            assert_eq!(packed.headers[1].form, WINDOW_CHIPS);
            let peaks = [packed.headers[1].peak, points.headers[0].peak];
            assert!(
                peaks[0] >= peaks[1],
                "{hz} {m_lo} {len}: {peaks:?} {}",
                k.l1_max()
            );
            for i in 0..len {
                let z = packed.chip_point(&packed.chips[1], i as u32);
                let want = points.samples[i];
                assert_eq!(z.map(f32::to_bits), want.map(f32::to_bits), "point {i}");
            }
            for i in 2..len as i64 - 3 {
                let w = ((i << 32) + 0x1234_5678) >> k.log2_up();
                let [a, b] = [farrow_value(&packed, 1, w), farrow_value(&points, 0, w)];
                assert_eq!(a.map(f32::to_bits), b.map(f32::to_bits), "coordinate {i}");
            }
        }
    }
    assert!(
        seen.iter().min() <= Some(&4) && seen.iter().max() == Some(&8),
        "{seen:?}"
    );
}

#[test]
fn windows_that_read_zeros_are_not_packed() {
    let k = kernel(4_000_000, 8_000_000);
    let (lo, hi) = k.tap_range();
    let mut src = chips(3000);
    let mut packs = |first: i64, last: i64| {
        let (m_lo, len) = (
            first << k.log2_up(),
            ((last - first + 1) << k.log2_up()) as usize,
        );
        let samples = k.read_window(&TIMELINE, &mut src, m_lo, len).unwrap();
        k.pack_chips(&samples, m_lo, len).is_some()
    };
    // Chip n reads x[n − hi ..= n − lo].
    assert!(packs(hi, hi + 100) && !packs(hi - 1, hi + 100));
    assert!(packs(2900, 2999 + lo) && !packs(2900, 3000 + lo));
    // A sampled source has no chips.
    let phi = kernel_of_samples();
    let samples = phi.read_window(&TIMELINE, &mut src, 6400, 100).unwrap();
    assert!(phi.pack_chips(&samples, 6400, 100).is_none());
}

fn kernel_of_samples() -> ResampleKernel {
    let phi = source_response(rate(1_023_000), spec(1_023_000, 375, 475)).unwrap();
    ResampleKernel::build(&phi, &receiver(4_000_000), 0).unwrap()
}

#[test]
fn malformed_chip_windows_are_rejected() {
    let k = kernel(4_000_000, 8_000_000);
    let [good, _] = pair(&k, 40_000, 5000, 1.0);
    let base =
        iqsim_render::synthetic::work_list(iqsim_render::synthetic::Workload::Dense, 1000, 1, 1);
    type Edit<'a> = &'a dyn Fn(&mut SourceWindowArena);
    let check = |edit: Edit<'_>| {
        let mut windows = good.clone();
        edit(&mut windows);
        let mut work = base.clone();
        work.paths.clear();
        work.continuous.clear();
        work.windows = Arc::new(windows);
        work.validate()
    };
    assert_eq!(check(&|_| ()), Ok(()));
    let cases: [(&str, Edit<'_>); 15] = [
        ("unknown form", &|a| a.headers[1].form = 2),
        ("no such window", &|a| a.headers[1].first = 2),
        ("missing kernel", &|a| a.kernels.clear()),
        ("no such kernel", &|a| a.chips[1].kernel = 1),
        ("other oversampling", &|a| a.headers[1].log2_up += 1),
        ("branch", &|a| a.chips[1].branch = 1 << k.log2_up()),
        ("taps before the first chip", &|a| a.chips[1].newest -= 1),
        ("points after the last chip", &|a| {
            a.headers[1].len += 1 << 10
        }),
        ("chips", &|a| a.chips[1].chips = 0),
        ("largest indices", &|a| {
            a.chips[1].newest = u32::MAX;
            a.chips[1].chips = u32::MAX;
        }),
        ("missing words", &|a| {
            a.chip_words.pop();
        }),
        ("first word", &|a| a.chips[1].first_word = u32::MAX),
        ("peak below the bound", &|a| a.headers[1].peak *= 0.999),
        ("level not finite", &|a| a.chips[1].scale = f64::NAN),
        ("points beyond f32", &|a| a.chips[1].scale = 1e39),
    ];
    for (what, edit) in cases {
        assert_eq!(check(edit), Err(WorkListError::Window), "{what}");
    }
    let mut arena = SourceWindowArena::default();
    let window = ChipWindow {
        scale: 1e39,
        ..good.chips[0]
    };
    let pushed = arena.push_chips(5000, k.chip_tables().unwrap(), window, &good.chip_words);
    assert_eq!(pushed, Err(WorkListError::Window));
}
