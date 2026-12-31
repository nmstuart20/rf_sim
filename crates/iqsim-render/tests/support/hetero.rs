//! Heterogeneous multi-device equivalence (contracts §24.6), shared by the CPU-only
//! test in `iqsim-render/tests/device.rs` and the GPU test in
//! `iqsim-render-cuda/tests/multi.rs` (included there by path).
//!
//! For every tap configuration and over consecutive blocks, each assignment's raw
//! sums and finalized output must equal an unsplit CPU render and the CPU chain, bit
//! for bit: raw i64 sums, output bytes, carried history, clip counts. The receiver
//! chains enable noise, an LO, IQ imbalance, decimation, AGC and an ADC that clips, so
//! a duplicated effect or an early conversion in any partition changes the output.

#![allow(dead_code)]

use std::sync::Arc;

use iqsim_core::{
    ChannelTimebase, ClockMap, IdealClockMap, Oscillator, OscillatorClockMap, OscillatorParams,
    ResponseSpec, SampleIndex, SampleRate, TapKind, TapResponse, TargetScale, TruthTime,
};
use iqsim_receiver::{
    AdcConfig, AgcConfig, ChainConfig, ChainHistory, ChannelOutput, DecimationConfig, FrontEnd,
    IqImpairment, LoConfig, NoiseConfig, OutputFormat, PhaseNoise, PortConverter,
    ReceiverChannelState, Samples,
};
use iqsim_render::device::{
    Assignment, BlockSums, RenderDevice, finalize_port, finalize_receiver, render_assigned,
};
use iqsim_render::synthetic::{Workload, work_list};
use iqsim_render::{Backend, CpuBackend};
use iqsim_worklist::BlockWorkList;

pub const CENTER: i64 = 1_090_000_000_000_000;

pub fn rate() -> SampleRate {
    SampleRate::from_hz(10_000_000).unwrap()
}

pub fn h_rx() -> TapResponse {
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

/// An ideal clock and a perturbed oscillator (37 ppm, aging, random walk).
pub fn clocks() -> Vec<Arc<dyn ClockMap + Send + Sync>> {
    let grid = ChannelTimebase::new(TruthTime::from_ps(0), rate());
    let ideal: Arc<dyn ClockMap + Send + Sync> = Arc::new(IdealClockMap::new(grid));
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

/// A full chain: gain, noise, coupled LO, IQ imbalance, decimation by 3, optional
/// AGC, 12-bit ADC (ci16 or cf32).
pub fn chain(agc: bool, output: OutputFormat) -> ChainConfig {
    let adc_fs = 0.05;
    let gain_db = 20.0;
    let g = 10.0_f64;
    let out_nyq_uhz = 5_000_000_000_000 / 3;
    ChainConfig {
        rate: rate(),
        response: h_rx(),
        input_scale: TargetScale::new(adc_fs / g).unwrap(),
        adc_full_scale_volts: adc_fs,
        output,
        front_end: Some(FrontEnd {
            gain_db,
            noise_figure_db: 5.0,
        }),
        noise: Some(NoiseConfig {
            seed: 0x5EED,
            entity: 7,
            channel: 1,
        }),
        lo: Some(LoConfig {
            offset_uhz: 1_250_000_000,
            coupled_uhz: Some(CENTER),
            phase_noise: PhaseNoise::None,
        }),
        iq: Some(IqImpairment {
            gain_imbalance_db: 0.3,
            phase_skew_deg: 1.5,
            dc_i_volts: 2e-5,
            dc_q_volts: -1e-5,
        }),
        decimation: Some(DecimationConfig {
            factor: 3,
            filter: ResponseSpec {
                passband_edge_uhz: out_nyq_uhz * 6 / 10,
                stopband_edge_uhz: out_nyq_uhz,
                stopband_atten_mdb: 60_000,
                group_delay_ps: 0,
            },
        }),
        agc: agc.then_some(AgcConfig {
            target_volts: adc_fs * 0.1,
            attack: 0.05,
            step: 0.02,
            min_gain_db: -20.0,
            max_gain_db: 20.0,
        }),
        adc: Some(AdcConfig { bits: 12 }),
    }
}

/// A dense block (CW and sampled sources) merged with a sparse one (pulse trains):
/// every emission kind, many emissions to split. `lsb_per_volt` sets the target
/// scale and each path peaks at about 2^`log2` LSB.
pub fn mixed_list(
    len: u64,
    paths: usize,
    seed: u64,
    lsb_per_volt: f32,
    log2: u32,
) -> BlockWorkList {
    let mut w = work_list(Workload::Dense, len, paths, seed);
    let s = work_list(Workload::Sparse, len, paths / 2 + 1, seed ^ 0xA5A5);
    // Both share the same unit edge table (index 0): move the pulse trains across.
    for p in &s.paths {
        let t = s.trains[p.emission.index as usize];
        let first = w.pulses.len() as u32;
        w.pulses.extend_from_slice(
            &s.pulses[t.first_pulse as usize..(t.first_pulse + t.pulse_count) as usize],
        );
        let mut p = *p;
        p.emission.index = w.trains.len() as u32;
        w.trains.push(iqsim_worklist::PulseTrain {
            first_pulse: first,
            pulse_count: t.pulse_count,
        });
        w.paths.push(p);
    }
    let volts = ((1_u64 << log2) as f64 / f64::from(lsb_per_volt)) as f32;
    w.target.lsb_per_volt = lsb_per_volt;
    for (i, p) in w.paths.iter_mut().enumerate() {
        // Distinct amplitudes and a slow ramp so the paths differ.
        let k = 0.5 + (i % 7) as f32 * 0.1;
        p.amplitude.c = [volts * k, volts * 0.05, 0.0, 0.0];
    }
    w.validate().expect("mixed list is valid");
    w
}

pub fn samples_bytes(s: &Samples) -> Vec<u8> {
    match s {
        Samples::Ci16(v) => std::iter::once(0u8)
            .chain(v.iter().flat_map(|x| x.to_le_bytes()))
            .collect(),
        Samples::Cf32(v) => std::iter::once(1u8)
            .chain(v.iter().flat_map(|x| x.to_bits().to_le_bytes()))
            .collect(),
    }
}

fn history_bits(h: &ChainHistory) -> (Vec<[u32; 2]>, u32, u32) {
    (
        h.decimation
            .iter()
            .map(|v| [v[0].to_bits(), v[1].to_bits()])
            .collect(),
        h.agc_gain.to_bits(),
        h.agc_power.to_bits(),
    )
}

fn assert_same(got: &ChannelOutput, want: &ChannelOutput, what: &str) {
    assert_eq!(got.first_index, want.first_index, "{what}: first index");
    assert_eq!(got.clipped, want.clipped, "{what}: clips");
    assert!(
        samples_bytes(&got.samples) == samples_bytes(&want.samples),
        "{what}: samples differ"
    );
}

/// What one equivalence run covered.
#[derive(Debug, Default)]
pub struct Coverage {
    /// Blocks compared per assignment and tap configuration.
    pub blocks: usize,
    /// ADC clips seen by the reference (the clip path was exercised).
    pub clips: u64,
    /// Assignments with more than one part.
    pub split_assignments: usize,
    /// Assignments finalized on a device.
    pub device_finalized: usize,
}

/// Checks every assignment against the unsplit CPU reference over `blocks`
/// consecutive blocks of each tap configuration (receiver with and without AGC, ci16
/// and cf32; antenna port ci16 and cf32), on both clocks.
pub fn check_equivalence(
    devices: &[Arc<dyn RenderDevice>],
    assignments: &[Assignment],
    blocks: u64,
    seed: u64,
) -> Coverage {
    let reference = CpuBackend::new(3).with_chunk_len(97);
    let mut cov = Coverage {
        split_assignments: assignments.iter().filter(|a| a.is_split()).count(),
        device_finalized: assignments
            .iter()
            .filter(|a| a.finalizer != iqsim_render::device::Finalizer::Host)
            .count(),
        ..Coverage::default()
    };
    let render_ref = |w: &BlockWorkList| {
        let mut acc = vec![0_i64; 2 * w.len as usize];
        reference.render(w, &mut acc).unwrap();
        acc
    };
    // Virtual receiver: chains × clocks.
    let configs = [
        chain(false, OutputFormat::Ci16),
        chain(true, OutputFormat::Ci16),
        chain(false, OutputFormat::Cf32),
        chain(true, OutputFormat::Cf32),
    ];
    for (ci, config) in configs.iter().enumerate() {
        for (ki, clock) in clocks().iter().enumerate() {
            let mut want_state = ReceiverChannelState::new(*config).unwrap();
            let mut states: Vec<ReceiverChannelState> = assignments
                .iter()
                .map(|_| ReceiverChannelState::new(*config).unwrap())
                .collect();
            let mut prepared = states.clone();
            let mut first = 0_u64;
            for b in 0..blocks {
                // Lengths not multiples of the decimation factor; the last block is
                // partial.
                let len = 2000 + (b * 331 + seed % 97) % 1500;
                let take = if b + 1 == blocks { len - 101 } else { len } as usize;
                let lsb = config.input_scale.lsb_per_volt();
                // Peaks of 2^38 LSB on ~37 paths: sums reach past the ADC full scale
                // (2^40 LSB after the gain), so the ADC clips where carriers add up.
                let work = mixed_list(len, 24, seed ^ (b << 8) ^ (ci as u64) << 4, lsb, 38);
                let at = SampleIndex::new(first);
                let acc = render_ref(&work);
                let want = want_state
                    .process(b, at, &acc[..2 * take], &**clock)
                    .unwrap();
                cov.clips += want.clipped;
                for (ai, a) in assignments.iter().enumerate() {
                    let what =
                        format!("receiver config {ci} clock {ki} block {b} assignment {ai} {a:?}");
                    let sums = render_assigned(devices, a, &work).unwrap();
                    assert!(sums.to_host().unwrap() == acc, "{what}: raw sums differ");
                    let got =
                        finalize_receiver(devices, &sums, take, &mut states[ai], b, at, &**clock)
                            .unwrap();
                    assert_same(&got, &want, &what);
                    assert_eq!(
                        history_bits(&states[ai].history()),
                        history_bits(&want_state.history()),
                        "{what}: history"
                    );
                    assert_eq!(states[ai].clipped_total(), want_state.clipped_total());
                    // The same through the stages without state first, as the pipeline runs
                    // them: later blocks may be prepared before this one is finalized.
                    let BlockSums::Resident { device, sums } = sums else {
                        continue;
                    };
                    let front = prepared[ai].front();
                    let sums = devices[device]
                        .prepare_receiver(sums, take, &front, at, &**clock)
                        .unwrap();
                    let sums = BlockSums::Resident { device, sums };
                    let state = &mut prepared[ai];
                    let got =
                        finalize_receiver(devices, &sums, take, state, b, at, &**clock).unwrap();
                    assert_same(&got, &want, &format!("{what}, prepared"));
                    assert_eq!(
                        history_bits(&prepared[ai].history()),
                        history_bits(&want_state.history()),
                        "{what}: history, prepared"
                    );
                }
                first += len;
                cov.blocks += 1;
            }
        }
    }
    // Antenna port: no virtual-receiver effect; sc16 and cf32.
    for format in [OutputFormat::Ci16, OutputFormat::Cf32] {
        let port = PortConverter::new(format);
        for b in 0..blocks {
            let len = 1500 + (b * 517 + seed % 89) % 2000;
            let take = if b + 1 == blocks { len - 7 } else { len } as usize;
            // 2^40 LSB per volt; peaks of 2^30 LSB stay below the sc16 clip.
            let work = mixed_list(len, 20, seed ^ (b << 12) ^ 0xBEEF, 1_099_511_627_776.0, 30);
            let acc = render_ref(&work);
            let want = port.convert(&acc[..2 * take]).unwrap();
            for (ai, a) in assignments.iter().enumerate() {
                let what = format!("port {format:?} block {b} assignment {ai} {a:?}");
                let sums: BlockSums = render_assigned(devices, a, &work).unwrap();
                assert!(sums.to_host().unwrap() == acc, "{what}: raw sums differ");
                let got = finalize_port(devices, &sums, take, format).unwrap();
                assert!(
                    samples_bytes(&got) == samples_bytes(&want),
                    "{what}: samples differ"
                );
            }
            cov.blocks += 1;
        }
    }
    cov
}
