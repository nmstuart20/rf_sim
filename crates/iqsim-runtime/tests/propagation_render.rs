//! Rendering separate direct and reflected paths through block work lists
//! (prompt 23j, contracts §26.5, §26.7–§26.9).
#![forbid(unsafe_code)]

mod common;

use std::sync::Arc;

use iqsim_behavior::{
    Emission, EmissionSpec, Engine, EngineConfig, EntityId, EntitySpec, Periodic, RenderReceiver,
    single_pulse,
};
use iqsim_core::{
    AmplitudeError, BlockSpec, ChannelTimebase, ClockMap, CommitBoundary, IdealClockMap,
    ResponseSpec, SampleIndex, SampleRate, TapKind, TruthDuration, TruthTime,
};
use iqsim_geo::{Geodetic, Quat, Static, Trajectory, light_time};
use iqsim_render::device::{CpuDevice, RenderDevice, reduce_exact, split_work};
use iqsim_render::{Backend, CpuBackend};
use iqsim_runtime::antenna::MountPlan;
use iqsim_runtime::geometry::TERRAIN_UPDATE_PS;
use iqsim_runtime::link::LinkModel;
use iqsim_runtime::partition::{channel_spec, stream_loads};
use iqsim_runtime::propagation::{
    ResolvedMaterial, ResolvedPropagation, ResolvedReflection, TableMetadata,
};
use iqsim_runtime::scene::{
    ContinuousSpec, PulseSpec, Scene, SceneBuilder, SceneEmitter, SharedSource, StaticTarget,
    StaticWaveform,
};
use iqsim_runtime::{RunPlan, resolve};
use iqsim_terrain::{GroundConstants, GroundTable};
use iqsim_waveform::{ContinuousSource, EndPolicy, SourceTimeline};
use iqsim_worklist::{EMISSION_CONTINUOUS, EMISSION_CW, EMISSION_PULSE_TRAIN};

const CARRIER_UHZ: i64 = 1_090_000_000_000_000;
const CARRIER_HZ: f64 = 1.09e9;
const US: i64 = 1_000_000;
const MS: i64 = 1_000_000_000;

fn ideal_clock(epoch: TruthTime, rate: SampleRate) -> IdealClockMap {
    IdealClockMap::new(ChannelTimebase::new(epoch, rate))
}

fn site(lon_deg: f64, h_m: f64) -> Arc<dyn Trajectory> {
    Arc::new(Static::new(
        Geodetic {
            lat_rad: 0.0,
            lon_rad: lon_deg.to_radians(),
            h_m,
        },
        Quat::IDENTITY,
    ))
}

fn prop_settings(reflection: bool, roughness_m: f64) -> ResolvedPropagation {
    let rows = vec![
        GroundConstants::new(CARRIER_HZ, 4.0, 0.0).unwrap(),
        GroundConstants::new(1.092e9, 4.0, 0.0).unwrap(),
    ];
    ResolvedPropagation {
        k_factor: 4.0 / 3.0,
        reflection: reflection.then(|| ResolvedReflection {
            roughness_m,
            ground: ResolvedMaterial::Table {
                path: "in-memory".into(),
                byte_len: 0,
                sha256: String::new(),
                metadata: TableMetadata {
                    format: "iqsim-ground/1",
                    rows: 2,
                    range_uhz: [CARRIER_UHZ, 1_092_000_000_000_000],
                },
                data: Arc::new(GroundTable::new(rows).unwrap()),
            },
        }),
    }
}

fn target(kind: TapKind, rate_hz: u64, full_scale_volts: f64, group_delay_ps: i64) -> StaticTarget {
    let half = rate_hz as i64 * 1_000_000 / 2;
    StaticTarget {
        kind,
        center_uhz: CARRIER_UHZ,
        rate: SampleRate::from_hz(rate_hz).unwrap(),
        response: ResponseSpec {
            passband_edge_uhz: half * 3 / 5,
            stopband_edge_uhz: half * 4 / 5,
            stopband_atten_mdb: 80_000,
            group_delay_ps,
        },
        full_scale_volts,
        cull_threshold_lsb: iqsim_core::amplitude::LOSSLESS_CULL_LSB,
    }
}

fn echo_scene(waveform: StaticWaveform, power_w: f64) -> Scene {
    // Smooth Earth: TX 10 km up, RX 2 km up, ~4 km apart (excess delay ≈ 12.4 µs).
    Scene {
        receiver: site(0.036, 2_000.0),
        receiver_mount: MountPlan::origin(),
        emitters: vec![SceneEmitter {
            satellite: None,
            trajectory: site(0.0, 10_000.0),
            mount: MountPlan::origin(),
            carrier_uhz: CARRIER_UHZ,
            power_w,
            waveform,
        }],
    }
}

fn render_raw(work: &iqsim_worklist::BlockWorkList) -> Vec<i64> {
    let cpu = CpuBackend::new(1);
    let mut acc = vec![0_i64; 2 * work.len as usize];
    cpu.render(work, &mut acc).unwrap();
    acc
}

fn power_at(acc: &[i64], k: usize) -> f64 {
    let i = acc[2 * k] as f64;
    let q = acc[2 * k + 1] as f64;
    i * i + q * q
}

/// Complex baseband tone source for continuous-IQ tests.
struct ToneSource {
    len: u64,
    freq_cyc_per_sample: f64,
}

impl ContinuousSource for ToneSource {
    fn len(&self) -> u64 {
        self.len
    }

    fn fill(&mut self, first: u64, out: &mut [[f64; 2]]) -> Result<(), String> {
        for (i, dst) in out.iter_mut().enumerate() {
            let angle =
                2.0 * core::f64::consts::PI * self.freq_cyc_per_sample * (first + i as u64) as f64;
            *dst = [libm::cos(angle), libm::sin(angle)];
        }
        Ok(())
    }
}

#[test]
fn cw_emits_direct_and_reflected_sharing_one_emission_and_sums_both_rays() {
    let rate = SampleRate::from_hz(10_000_000).unwrap();
    let clock = ideal_clock(TruthTime::EPOCH, rate);
    let blocks = BlockSpec::new(256).unwrap();
    let scene = echo_scene(StaticWaveform::Cw, 1.0);
    let tgt = target(TapKind::VirtualReceiver, 10_000_000, 1.0, 0);

    let direct_only = SceneBuilder::new(&scene, &tgt, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(false, 0.0), None)
        .unwrap();
    let two_ray = SceneBuilder::new(&scene, &tgt, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(true, 0.0), None)
        .unwrap();

    let (w_direct, log_direct) = direct_only.build_block_logged(0).unwrap();
    let (w_two, log_two) = two_ray.build_block_logged(0).unwrap();

    assert_eq!(w_direct.paths.len(), 1);
    assert!(log_direct.paths[0].reflected.is_none());
    assert_eq!(w_two.paths.len(), 2);
    assert!(log_two.paths[0].reflected.is_some());

    // Same emitter identity and shared CW emission record.
    assert_eq!(w_two.cw.len(), 1);
    for p in &w_two.paths {
        assert_eq!(p.coord_source, 0);
        assert_eq!(p.emission.kind, EMISSION_CW);
        assert_eq!(p.emission.index, 0);
    }

    // Direct path in the two-ray list equals the direct-only path bit for bit.
    assert_eq!(w_two.paths[0], w_direct.paths[0]);

    // Reflected path has strictly larger delay than the direct path.
    let d0 = w_two.paths[0]
        .delay
        .to_poly::<iqsim_core::Delay>(256)
        .unwrap()
        .eval(0)
        .unwrap()
        .to_samples_f64();
    let d1 = w_two.paths[1]
        .delay
        .to_poly::<iqsim_core::Delay>(256)
        .unwrap()
        .eval(0)
        .unwrap()
        .to_samples_f64();
    assert!(d1 > d0 + 100.0, "d0={d0}, d1={d1}");

    // Rendered sum differs from direct-only and equals the sum of each path rendered alone.
    let acc_direct = render_raw(&w_direct);
    let acc_two = render_raw(&w_two);
    assert_ne!(acc_two, acc_direct);

    let mut only_refl = w_two.clone();
    only_refl.paths = vec![w_two.paths[1]];
    let acc_refl = render_raw(&only_refl);
    for k in 0..acc_two.len() {
        assert_eq!(acc_two[k], acc_direct[k] + acc_refl[k]);
    }
}

#[test]
fn static_pulses_separate_direct_and_delayed_echo_across_blocks() {
    let rate_hz = 10_000_000;
    let rate = SampleRate::from_hz(rate_hz).unwrap();
    let clock = ideal_clock(TruthTime::EPOCH, rate);
    // 5 µs blocks (50 samples). Excess delay ≈ 12.4 µs → echo lands 2–3 blocks later.
    let blocks = BlockSpec::new(50).unwrap();
    let direct_tau = light_time::solve_receive(
        &*site(0.036, 2_000.0),
        &*site(0.0, 10_000.0),
        clock.instant(SampleIndex::ZERO).unwrap(),
    )
    .unwrap()
    .tau_s;
    let emission = TruthTime::from_ps(0);
    let start_ps = ((direct_tau * 1e12) as i64).max(0);
    // Place pulse right at emission = 0 with offset `start_ps`? Even simpler:
    // set pulse at t = 0 relative to emission = 10 µs so arrival is at ~40 µs.
    let _ = start_ps;
    let scene = echo_scene(
        StaticWaveform::Pulses {
            emission,
            pulses: vec![PulseSpec {
                start_ps: 10 * US,
                rise_ps: 100_000,
                fall_start_ps: 11 * US,
                fall_ps: 100_000,
                amplitude: 1.0,
            }],
        },
        10.0,
    );
    let tgt = target(TapKind::VirtualReceiver, rate_hz, 1.0, 0);
    let direct_only = SceneBuilder::new(&scene, &tgt, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(false, 0.0), None)
        .unwrap();
    let two_ray = SceneBuilder::new(&scene, &tgt, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(true, 0.0), None)
        .unwrap();

    let mut direct_energy_blocks = Vec::new();
    let mut echo_only_blocks = Vec::new();
    for b in 0..20 {
        let wd = direct_only.build_block(b).unwrap();
        let wt = two_ray.build_block(b).unwrap();
        let ad = render_raw(&wd);
        let at = render_raw(&wt);
        let ed: f64 = (0..50).map(|k| power_at(&ad, k)).sum();
        let et: f64 = (0..50).map(|k| power_at(&at, k)).sum();
        if ed > 0.0 {
            direct_energy_blocks.push(b);
        }
        if ed == 0.0 && et > 0.0 {
            echo_only_blocks.push(b);
            assert!(
                wt.paths
                    .iter()
                    .all(|p| { p.coord_source == 0 && p.emission.kind == EMISSION_PULSE_TRAIN })
            );
        }
        // In blocks with no reflection energy, output equals direct-only bit for bit.
        if wt.paths.len() == wd.paths.len() && wd.paths == wt.paths {
            assert_eq!(at, ad);
        }
    }
    assert!(!direct_energy_blocks.is_empty());
    assert!(
        !echo_only_blocks.is_empty(),
        "expected blocks with echo energy after the direct pulse ended"
    );
    assert!(
        echo_only_blocks[0] > *direct_energy_blocks.last().unwrap(),
        "direct={direct_energy_blocks:?}, echo={echo_only_blocks:?}"
    );
}

#[test]
fn scheduled_delayed_echo_matches_all_emissions_with_partial_last_block() {
    let rate_hz = 10_000_000;
    let rate = SampleRate::from_hz(rate_hz).unwrap();
    let clock = ideal_clock(TruthTime::EPOCH, rate);
    let block_len = 50_u64; // 5 µs blocks
    let blocks = BlockSpec::new(block_len).unwrap();
    let tgt = target(TapKind::VirtualReceiver, rate_hz, 1.0, 0);
    let resp =
        iqsim_core::TapResponse::new(tgt.kind, tgt.response, tgt.rate, tgt.center_uhz).unwrap();
    let (lo, hi) = resp.support_s();
    let margin = 2.0 * tgt.rate.den() as f64 / tgt.rate.num() as f64;
    let lead_ps = libm::ceil(((-lo).max(0.0) + margin) * 1e12) as i64;
    let lag_ps = libm::ceil((hi.max(0.0) + margin) * 1e12) as i64;
    // Choose a partial last block length where the last echo is inside the kept samples.
    let n_blocks = 24_u64;
    let sample_limit = (n_blocks - 1) * block_len + 31;

    let tx_traj = site(0.0, 10_000.0);
    let rx_traj = site(0.036, 2_000.0);
    let settings = prop_settings(true, 0.0);
    let scene = echo_scene(
        StaticWaveform::Scheduled {
            entity: 1,
            channel: 0,
        },
        10.0,
    );
    let builder = SceneBuilder::new(&scene, &tgt, &clock, blocks)
        .unwrap()
        .with_propagation(settings.clone(), None)
        .unwrap()
        .with_sample_limit(sample_limit);

    // Build a behavior engine with periodic pulses and a link model using propagation.
    let spec = EmissionSpec {
        carrier_uhz: CARRIER_UHZ,
        power_w: 10.0,
        pulses: vec![single_pulse(
            TruthDuration::from_ps(US),
            TruthDuration::from_ps(100_000),
            TruthDuration::from_ps(100_000),
        )],
    };
    let make_engine = |budget_ps: i64| {
        let mut cfg = EngineConfig::new(42);
        cfg.latency_budget = TruthDuration::from_ps(budget_ps);
        let mut engine = Engine::new(cfg);
        let mut links = LinkModel::new();
        links
            .set_propagation(&settings, None, TERRAIN_UPDATE_PS)
            .unwrap();
        let tx_a = links
            .add("tx", Arc::clone(&tx_traj), MountPlan::origin())
            .unwrap();
        let rx_a = links
            .add("rx", Arc::clone(&rx_traj), MountPlan::origin())
            .unwrap();
        engine
            .add_entity(EntitySpec {
                id: EntityId(1),
                name: "tx".into(),
                antenna: Some(tx_a),
                aux_antennas: Vec::new(),
                listens_to: Vec::new(),
                start: Some(TruthTime::from_ps(0)),
                behavior: Box::new(
                    Periodic::new(TruthDuration::from_ps(25 * US), spec.clone()).unwrap(),
                ),
            })
            .unwrap();
        let rx = engine
            .add_receiver(RenderReceiver {
                antenna: rx_a,
                lead: TruthDuration::from_ps(lead_ps),
                lag: TruthDuration::from_ps(lag_ps),
            })
            .unwrap();
        (engine, links, rx)
    };

    // Exhaustive reference: advance past the entire run with no retirement.
    let (mut ref_engine, ref_links, _) = make_engine(5 * MS);
    let mut ref_boundary = CommitBoundary::new();
    let run_end = TruthTime::from_ps((n_blocks * block_len * 100_000) as i64 + 2 * MS);
    ref_engine
        .advance(&mut ref_boundary, TruthTime::EPOCH, run_end, &ref_links)
        .unwrap();
    let all_emissions: Vec<Arc<Emission>> = ref_engine.truth().emissions.to_vec();
    assert!(all_emissions.len() >= 3);

    // Windowed run: advance, query emissions_for, retire per block.
    let (mut engine, links, rx) = make_engine(200 * US);
    let mut boundary = CommitBoundary::new();
    let mut echo_only_seen = 0;
    let mut partial_last_nonzero = false;

    for b in 0..n_blocks {
        let n0 = b * block_len;
        let first = clock.instant(SampleIndex::new(n0)).unwrap();
        let last = clock.instant(SampleIndex::new(n0 + block_len - 1)).unwrap();
        let to = TruthTime::from_ps(last.ps().as_ps() + 1);
        let until = engine.horizon(rx, to).unwrap();
        engine
            .advance(&mut boundary, first.ps(), until, &links)
            .unwrap();
        let windowed = engine.emissions_for(rx, first.ps(), to).unwrap();
        engine.retire(first.ps());

        let (w_win, _) = builder.build_block_with(b, &windowed).unwrap();
        let (w_all, _) = builder.build_block_with(b, &all_emissions).unwrap();

        let keep = sample_limit.saturating_sub(n0).min(block_len) as usize;
        let mut a_win = render_raw(&w_win);
        let mut a_all = render_raw(&w_all);
        a_win.truncate(2 * keep);
        a_all.truncate(2 * keep);

        assert_eq!(a_win, a_all, "block {b} IQ mismatch");
        assert_eq!(
            w_win.content_hash(),
            w_all.content_hash(),
            "block {b} work list mismatch: win={:?} all={:?} win_paths={} all_paths={}",
            w_win.paths,
            w_all.paths,
            w_win.paths.len(),
            w_all.paths.len()
        );

        if b == n_blocks - 1 {
            partial_last_nonzero = (0..keep).any(|k| power_at(&a_win, k) > 0.0);
        }
        // Check if this block had echo energy with no direct energy.
        let direct_only = SceneBuilder::new(&scene, &tgt, &clock, blocks)
            .unwrap()
            .with_propagation(prop_settings(false, 0.0), None)
            .unwrap();
        let (w_dir, _) = direct_only.build_block_with(b, &all_emissions).unwrap();
        let mut a_dir = render_raw(&w_dir);
        a_dir.truncate(2 * keep);
        let ed: f64 = (0..keep).map(|k| power_at(&a_dir, k)).sum();
        let et: f64 = (0..keep).map(|k| power_at(&a_win, k)).sum();
        if ed == 0.0 && et > 0.0 {
            echo_only_seen += 1;
        }
    }
    assert!(echo_only_seen > 0, "expected echo-only blocks");
    assert!(
        partial_last_nonzero,
        "expected signal in partial last block"
    );
}

#[test]
fn continuous_iq_uses_separate_windows_per_ray_and_delays_echo() {
    let rate_hz = 10_000_000;
    let rate = SampleRate::from_hz(rate_hz).unwrap();
    let clock = ideal_clock(TruthTime::EPOCH, rate);
    let blocks = BlockSpec::new(800).unwrap(); // 80 µs block
    let source = SharedSource::new(ToneSource {
        len: 100, // 10 µs burst
        freq_cyc_per_sample: 0.1,
    });
    let spec = ContinuousSpec {
        chips: None,
        source: source.clone(),
        timeline: SourceTimeline {
            len: 100,
            policy: EndPolicy::ZeroPad,
        },
        rate,
        start: TruthTime::from_ps(20 * US),
        response: ResponseSpec {
            passband_edge_uhz: 3_000_000_000_000,
            stopband_edge_uhz: 4_000_000_000_000,
            stopband_atten_mdb: 80_000,
            group_delay_ps: 0,
        },
        scale: 1.0,
        peak: 1.0,
    };
    let scene = echo_scene(StaticWaveform::Continuous(spec.clone()), 10.0);
    let tgt = target(TapKind::VirtualReceiver, rate_hz, 1.0, 0);
    let two_ray = SceneBuilder::new(&scene, &tgt, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(true, 0.0), None)
        .unwrap();

    // Block 0 covers 0..80 µs: direct burst at ~49.8..59.8 µs, echo at ~62.2..72.2 µs.
    let w = two_ray.build_block(0).unwrap();
    assert_eq!(w.paths.len(), 2);
    assert_eq!(w.continuous.len(), 2);
    assert_eq!(w.windows.headers.len(), 2);
    for p in &w.paths {
        assert_eq!(p.coord_source, 0);
        assert_eq!(p.emission.kind, EMISSION_CONTINUOUS);
    }

    let mut only_direct = w.clone();
    only_direct.paths = vec![w.paths[0]];
    let mut only_refl = w.clone();
    only_refl.paths = vec![w.paths[1]];
    let ad = render_raw(&only_direct);
    let ar = render_raw(&only_refl);
    let centroid = |acc: &[i64]| {
        let mut num = 0.0_f64;
        let mut den = 0.0_f64;
        for k in 0..800 {
            let p = power_at(acc, k);
            num += k as f64 * p;
            den += p;
        }
        assert!(den > 0.0);
        num / den
    };
    let direct_c = centroid(&ad);
    let refl_c = centroid(&ar);
    let delta = refl_c - direct_c;
    // Excess ≈ 12.4 µs ≈ 124 samples at 10 MS/s.
    assert!(
        (120.0..=128.0).contains(&delta),
        "direct_c={direct_c}, refl_c={refl_c}, delta={delta}"
    );
    let combined = render_raw(&w);
    for k in 0..combined.len() {
        assert_eq!(combined[k], ad[k] + ar[k]);
    }

    // EndPolicy::Stop fails once the direct ray passes the end of the recording.
    let stop_spec = ContinuousSpec {
        chips: None,
        timeline: SourceTimeline {
            len: 100,
            policy: EndPolicy::Stop,
        },
        ..spec
    };
    let stop_scene = echo_scene(StaticWaveform::Continuous(stop_spec), 10.0);
    let stop_builder = SceneBuilder::new(&stop_scene, &tgt, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(true, 0.0), None)
        .unwrap();
    assert!(matches!(
        stop_builder.build_block(0),
        Err(iqsim_runtime::scene::SceneError::SourceExhausted { index: 0, block: 0 })
    ));
}

#[test]
fn combined_headroom_rejects_two_rays_and_culling_drops_weak_reflection() {
    let rate_hz = 10_000_000;
    let rate = SampleRate::from_hz(rate_hz).unwrap();
    let clock = ideal_clock(TruthTime::EPOCH, rate);
    let blocks = BlockSpec::new(64).unwrap();
    // Near-grazing geometry where |Γ| ≈ 0.85, so direct + reflected ≈ 1.85 × direct.
    let scene = echo_scene(StaticWaveform::Cw, 1.0);
    let probe = target(TapKind::VirtualReceiver, rate_hz, 1.0, 0);
    let probe_b = SceneBuilder::new(&scene, &probe, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(true, 0.0), None)
        .unwrap();
    let probe_w = probe_b.build_block(0).unwrap();
    let direct_v = probe_w.paths[0].amplitude.bound();
    let refl_v = probe_w.paths[1].amplitude.bound();
    assert!(refl_v > 0.2 * direct_v);

    // Choose V_fs so direct alone is ~0.90 * L (passes) and direct + reflected > L (rejected).
    // FULL_SCALE_PATHS = 2^22, so L = 2^22 * V_fs.
    let full_scale_paths = iqsim_core::amplitude::FULL_SCALE_PATHS as f64;
    let v_fs = (direct_v / 0.90) / full_scale_paths;
    assert!(
        direct_v + refl_v > full_scale_paths * v_fs,
        "direct_v={direct_v}, refl_v={refl_v}, limit={}",
        full_scale_paths * v_fs
    );
    let tight = target(TapKind::VirtualReceiver, rate_hz, v_fs, 0);
    let direct_ok = SceneBuilder::new(&scene, &tight, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(false, 0.0), None)
        .unwrap();
    assert!(direct_ok.build_block(0).is_ok());
    let two_ray_fail = SceneBuilder::new(&scene, &tight, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(true, 0.0), None)
        .unwrap();
    assert!(matches!(
        two_ray_fail.build_block(0),
        Err(iqsim_runtime::scene::SceneError::Amplitude(
            AmplitudeError::Headroom { .. }
        ))
    ));

    // Huge roughness kills the reflection below ¼ LSB → culled losslessly, matches direct-only.
    let direct_norm = SceneBuilder::new(&scene, &probe, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(false, 0.0), None)
        .unwrap();
    let rough_norm = SceneBuilder::new(&scene, &probe, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(true, 100.0), None)
        .unwrap();
    let wd = direct_norm.build_block(0).unwrap();
    let wr = rough_norm.build_block(0).unwrap();
    assert_eq!(wr.paths.len(), 1);
    assert_eq!(render_raw(&wr), render_raw(&wd));
}

#[test]
fn split_work_matches_unsplit_sums_and_keeps_cw_emission_together() {
    let rate_hz = 10_000_000;
    let rate = SampleRate::from_hz(rate_hz).unwrap();
    let clock = ideal_clock(TruthTime::EPOCH, rate);
    let blocks = BlockSpec::new(1000).unwrap(); // 100 µs block covers both direct and echo arrivals
    let scene = Scene {
        receiver: site(0.036, 2_000.0),
        receiver_mount: MountPlan::origin(),
        emitters: vec![
            SceneEmitter {
                satellite: None,
                trajectory: site(0.0, 10_000.0),
                mount: MountPlan::origin(),
                carrier_uhz: CARRIER_UHZ,
                power_w: 1.0,
                waveform: StaticWaveform::Cw,
            },
            SceneEmitter {
                satellite: None,
                trajectory: site(-0.01, 10_000.0),
                mount: MountPlan::origin(),
                carrier_uhz: CARRIER_UHZ + 1_000_000_000_000,
                power_w: 2.0,
                waveform: StaticWaveform::Pulses {
                    emission: TruthTime::from_ps(0),
                    pulses: vec![PulseSpec {
                        start_ps: 0,
                        rise_ps: 100_000,
                        fall_start_ps: 2 * US,
                        fall_ps: 100_000,
                        amplitude: 1.0,
                    }],
                },
            },
        ],
    };
    let tgt = target(TapKind::VirtualReceiver, rate_hz, 1.0, 0);
    let builder = SceneBuilder::new(&scene, &tgt, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(true, 0.0), None)
        .unwrap();
    let w = builder.build_block(0).unwrap();
    assert!(w.paths.len() >= 3);

    let unsplit = render_raw(&w);
    let parts = split_work(&w, &[1, 3, 2]);
    // All CW paths (direct + reflected) land on the same partition.
    let cw_parts: Vec<usize> = parts
        .iter()
        .enumerate()
        .filter(|(_, p)| p.paths.iter().any(|s| s.emission.kind == EMISSION_CW))
        .map(|(i, _)| i)
        .collect();
    assert_eq!(cw_parts.len(), 1);
    assert_eq!(
        parts[cw_parts[0]]
            .paths
            .iter()
            .filter(|s| s.emission.kind == EMISSION_CW)
            .count(),
        2
    );

    let devices = [
        CpuDevice::new(CpuBackend::new(1).with_chunk_len(16)),
        CpuDevice::new(CpuBackend::new(2).with_chunk_len(32)),
        CpuDevice::new(CpuBackend::new(1).with_chunk_len(7)),
    ];
    let partials: Vec<Vec<i64>> = devices
        .iter()
        .zip(&parts)
        .map(|(d, p)| d.render_raw(p).unwrap())
        .collect();
    let reduced = reduce_exact(w.len as usize, &partials).unwrap();
    assert_eq!(reduced, unsplit);
}

#[test]
fn antenna_port_is_isolated_from_virtual_receiver_with_propagation() {
    let rate_hz = 10_000_000;
    let rate = SampleRate::from_hz(rate_hz).unwrap();
    let clock = ideal_clock(TruthTime::EPOCH, rate);
    let blocks = BlockSpec::new(256).unwrap();
    let scene = echo_scene(StaticWaveform::Cw, 1.0);
    let port_target = target(TapKind::AntennaPort, rate_hz, 2.0, 0);
    let port_builder = SceneBuilder::new(&scene, &port_target, &clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(true, 0.0), None)
        .unwrap();
    let port_w1 = port_builder.build_block(0).unwrap();
    let port_s1 = render_raw(&port_w1);
    assert_eq!(port_w1.paths.len(), 2);

    // Build and render a virtual receiver with a different response, V_fs, group delay and clock.
    let rx_clock = ideal_clock(TruthTime::from_ps(5 * US), rate);
    let rx_target = target(TapKind::VirtualReceiver, rate_hz, 0.25, 250_000);
    let rx_builder = SceneBuilder::new(&scene, &rx_target, &rx_clock, blocks)
        .unwrap()
        .with_propagation(prop_settings(true, 0.0), None)
        .unwrap();
    let rx_w = rx_builder.build_block(0).unwrap();
    assert_ne!(rx_w.target.response, port_w1.target.response);
    assert_eq!(rx_w.paths.len(), 2);
    let _ = render_raw(&rx_w);

    // Rebuilding the antenna port produces bit-identical work list and samples.
    let port_w2 = port_builder.build_block(0).unwrap();
    assert_eq!(port_w2.content_hash(), port_w1.content_hash());
    assert_eq!(render_raw(&port_w2), port_s1);
}

#[test]
fn reflection_doubles_partition_load_and_upload_reservation() {
    let base = include_str!("../../../examples/minimal.toml");
    let plan_for = |extra: &str| {
        let s = iqsim_scenario::parse(&format!("{base}\n{extra}")).unwrap();
        RunPlan::new(resolve(&s, std::path::Path::new(".")).unwrap()).unwrap()
    };
    let free = plan_for("");
    let direct = plan_for("[propagation]");
    let refl = plan_for("[propagation.reflection]");

    let l_free = stream_loads(&free);
    let l_direct = stream_loads(&direct);
    let l_refl = stream_loads(&refl);
    assert_eq!(l_direct, l_free);
    assert_eq!(l_refl[0], 2.0 * l_free[0]);

    let c_free = channel_spec(&free, 0, l_free[0]);
    let c_direct = channel_spec(&direct, 0, l_direct[0]);
    let c_refl = channel_spec(&refl, 0, l_refl[0]);
    assert_eq!(c_direct.upload_bytes, c_free.upload_bytes);
    assert!(c_refl.upload_bytes > c_free.upload_bytes);
}

#[test]
fn short_moving_run_covers_and_reserves_the_next_terrain_survey() {
    let base = include_str!("../../../examples/moving.toml");
    let scenario = format!("{base}\n[propagation.reflection]").replace("20 ms", "1 ms");
    let mut settings = iqsim_scenario::parse(&scenario).unwrap();
    // Keep only the initial 5 ms straight leg; the first survey needs 10 ms.
    settings.platforms[1].trajectory.maneuvers.truncate(1);
    let plan = RunPlan::new(resolve(&settings, std::path::Path::new(".")).unwrap()).unwrap();
    let mut pipeline = iqsim_runtime::Pipeline::new(&plan).unwrap();
    assert!(pipeline.step(&CpuBackend::new(1)).unwrap().is_some());
    assert_eq!(
        pipeline.status().commit_boundary.as_ps(),
        TERRAIN_UPDATE_PS + 1
    );
    assert!(pipeline.status().behavior_processed.as_ps() < TERRAIN_UPDATE_PS);
}

#[test]
fn moving_receiver_starting_after_epoch_clamps_left_terrain_survey() {
    use iqsim_behavior::{LinkQuery, LinkRequest};
    use iqsim_geo::altitude::AltitudeModel;
    use iqsim_geo::trajectory::{
        AttitudeMode, FlatGround, Flight, Heights, Limits, Primitive, Start,
    };

    let altitude = AltitudeModel::default();
    let ground = FlatGround { height_m: 0.0 };
    let rx_start = TruthTime::from_ps(3 * MS);
    let flight = Flight::maneuvers(
        Start {
            time: rx_start,
            position: Geodetic::from_degrees(0.0, 0.036, 2_000.0),
            speed_m_s: 120.0,
            track_rad: Some(0.0),
        },
        Limits::default(),
        AttitudeMode::Derived {
            angle_of_attack_rad: 0.0,
            wind_ned_m_s: iqsim_geo::Vec3::ZERO,
        },
        &[Primitive::Straight {
            duration: TruthDuration::from_ps(30 * MS),
        }],
        Heights {
            model: &altitude,
            ground: &ground,
        },
    )
    .unwrap();
    let rx: Arc<dyn Trajectory> = Arc::new(flight);
    let tx = site(0.0, 10_000.0);
    let prop = prop_settings(true, 0.0);

    // Render target whose samples start at 4 ms (>= rx_start = 3 ms), inside [T_0, T_1).
    let rate_hz = 1_000_000;
    let rate = SampleRate::from_hz(rate_hz).unwrap();
    let clock = ideal_clock(TruthTime::from_ps(4 * MS), rate);
    let blocks = BlockSpec::new(1000).unwrap();
    let scene = Scene {
        receiver: Arc::clone(&rx),
        receiver_mount: MountPlan::origin(),
        emitters: vec![SceneEmitter {
            satellite: None,
            trajectory: Arc::clone(&tx),
            mount: MountPlan::origin(),
            carrier_uhz: CARRIER_UHZ,
            power_w: 1.0,
            waveform: StaticWaveform::Cw,
        }],
    };
    let tgt = target(TapKind::VirtualReceiver, rate_hz, 1.0, 0);
    let builder = SceneBuilder::new(&scene, &tgt, &clock, blocks)
        .unwrap()
        .with_propagation(prop.clone(), None)
        .unwrap();
    let (work, log) = builder.build_block_logged(0).unwrap();
    assert_eq!(work.paths.len(), 2);
    assert_eq!(log.paths[0].observations[0].first, 0);
    assert_eq!(log.paths[0].observations[0].end, 1000);

    // A clock that actually asks for sample 0 before rx_start still fails with OutsideSpan.
    let early_clock = ideal_clock(TruthTime::from_ps(2 * MS), rate);
    let early_builder = SceneBuilder::new(&scene, &tgt, &early_clock, blocks)
        .unwrap()
        .with_propagation(prop.clone(), None)
        .unwrap();
    assert!(early_builder.build_block(0).is_err());

    // Behavior listener on the same moving platform receiving inside (3 ms, 10 ms).
    let mut links = LinkModel::new();
    links
        .set_propagation(&prop, None, TERRAIN_UPDATE_PS)
        .unwrap();
    let tx_id = links.add("tx", tx, MountPlan::origin()).unwrap();
    let rx_id = links.add("rx", rx, MountPlan::origin()).unwrap();
    let report = links
        .query(&LinkRequest {
            tx: tx_id,
            rx: rx_id,
            emit_time: TruthTime::from_ps(5 * MS),
            carrier_uhz: CARRIER_UHZ,
            power_w: 1.0,
        })
        .unwrap();
    assert!(report.arrival > rx_start);
}

#[test]
fn controlled_multi_epoch_run_keeps_disjoint_observations_and_replays() {
    use iqsim_contracts::control::{
        Action, Command, CommandHandler, ControlService, Envelope, Message, Parameter, Snapshot,
        VERSION,
    };

    // Two-ray smooth-Earth link with reflection (excess delay ~12.4 µs at 10 MS/s = 124 samples),
    // and asecond obstructed link at 0.6° longitude separation so a retune changes diffraction loss.
    let dir = std::env::temp_dir().join(format!("iqsim-controlled-epochs-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let scenario = dir.join("scene.toml");
    std::fs::write(
        &scenario,
        r#"schema_version = 1
epoch = 2026-01-01T00:00:00Z
seed = 11
run_mode = "offline"
[metadata]
name = "controlled_epochs"
[render]
duration = "300 us"
block = "100 us"
[propagation]
k_factor = 0.15
[propagation.reflection]
preset = "dry_silty_loam"
[[platforms]]
name = "rx_site"
position = { lat = 0.0, lon = 0.036, alt = "2000 m HAE" }
[[platforms]]
name = "near_tx"
position = { lat = 0.0, lon = 0.0, alt = "10000 m HAE" }
[[platforms]]
name = "far_tx"
position = { lat = 0.0, lon = -0.65, alt = "10 m HAE" }
[[emitters]]
name = "echo_cw"
platform = "near_tx"
frequency = "1090 MHz"
power = "30 dBm"
behavior = "always_on"
waveform = "cw"
[[emitters]]
name = "masked_cw"
platform = "far_tx"
frequency = "1090 MHz"
power = "30 dBm"
behavior = "always_on"
waveform = "cw"
[[receivers]]
name = "rx"
platform = "rx_site"
[[receivers.channels]]
name = "ch0"
center_frequency = "1090 MHz"
sample_rate = "10 MS/s"
bandwidth = "8 MHz"
thermal_noise = false
adc = { enabled = false, full_scale = "0 dBm" }
sinks = ["rec"]
[[sinks]]
name = "rec"
kind = "sigmf"
format = "cf32_le"
"#,
    )
    .unwrap();

    struct Script(bool);
    impl ControlService for Script {
        fn poll(&mut self, handler: &dyn CommandHandler) -> Result<(), String> {
            if self.0 {
                return Ok(());
            }
            self.0 = true;
            // Admit Start plus mid-block retunes, power change and disable before block 0 reserves:
            // - echo_cw retunes at 30 µs (arrives in block 0), changes power at 110 µs (block 1),
            //   and disables at 165 µs (direct stops ~194.9 µs in block 1 while echo trails to
            //   ~207.3 µs inside block 2 [200..300 µs]).
            // - masked_cw (obstructed, delay ~254 µs) retunes from 1090 MHz to 1500 MHz at 10 µs
            //   (arrives ~264 µs inside block 2).
            let cmds = [
                (0, Action::Start {}),
                (
                    30 * US,
                    Action::Set {
                        target: "echo_cw".into(),
                        parameter: Parameter::FrequencyUhz(1_091_000_000_000_000),
                    },
                ),
                (
                    110 * US,
                    Action::Set {
                        target: "echo_cw".into(),
                        parameter: Parameter::PowerW(2.0),
                    },
                ),
                (
                    165 * US,
                    Action::Disable {
                        target: "echo_cw".into(),
                    },
                ),
                (
                    10 * US,
                    Action::Set {
                        target: "masked_cw".into(),
                        parameter: Parameter::FrequencyUhz(1_500_000_000_000_000),
                    },
                ),
            ];
            let batch: Vec<_> = cmds
                .into_iter()
                .enumerate()
                .map(|(k, (requested_ps, action))| Envelope {
                    schema_version: VERSION,
                    client_session_id: "review".into(),
                    id: format!("cmd-{k}"),
                    body: Message::Command(Command {
                        requested_ps,
                        action,
                    }),
                })
                .collect();
            handler.handle_batch(batch, &mut |_, msg| {
                assert!(
                    matches!(&msg, Message::Ack(a) if a.rejection.is_none()),
                    "{msg:?}"
                );
                true
            });
            Ok(())
        }
        fn finish(&mut self, _: Snapshot) -> Result<(), String> {
            Ok(())
        }
    }

    let out = dir.join("out");
    let manifest = iqsim_runtime::run_controlled(
        &scenario,
        &out,
        iqsim_runtime::RunOptions::with_threads(2),
        false,
        &mut Script(false),
    )
    .unwrap();
    let truth: serde_json::Value =
        serde_json::from_slice(&std::fs::read(out.join("run/truth.json")).unwrap()).unwrap();
    let links = truth["links"].as_array().unwrap();
    assert_eq!(links.len(), 2);

    for link in links {
        let name = link["emitter"].as_str().unwrap();
        for key in ["geometry_fit", "reflected_geometry_fit"] {
            let fit = &link[key];
            let blocks = fit["blocks"].as_u64().unwrap();
            assert!(blocks <= 3, "{name} {key}: blocks={blocks} > 3");
            let splits = fit["splits"].as_array().unwrap();
            let mut seen = std::collections::BTreeSet::new();
            for sp in splits {
                let id = (
                    sp["block"].as_u64().unwrap(),
                    sp["sample"].as_u64().unwrap(),
                    sp["reason"].as_str().unwrap(),
                );
                assert!(seen.insert(id), "{name} {key}: duplicate split {id:?}");
            }
        }
        let obs = link["path_observations"].as_array().unwrap();
        assert!(!obs.is_empty(), "{name}");
        let mut prev_end = 0_u64;
        for (idx, o) in obs.iter().enumerate() {
            let first = o["first"].as_u64().unwrap();
            let end = o["end"].as_u64().unwrap();
            assert!(first < end, "{name} obs {idx}: {first}..{end}");
            if idx == 0 {
                assert_eq!(first, 0, "{name}");
            } else {
                assert_eq!(
                    first, prev_end,
                    "{name} obs {idx}: gap/overlap {prev_end} -> {first}"
                );
            }
            prev_end = end;
        }
        if name == "echo_cw" {
            // Direct stops in block 1 (~1949), while the reflected echo trails into block 2 (~2073)
            // and stops before the run end (3000).
            assert!(
                prev_end > 2000 && prev_end < 3000,
                "echo_cw observations should end at echo tail in block 2, got {prev_end}"
            );
            assert_eq!(link["geometry_fit"]["blocks"], 2);
            assert_eq!(link["reflected_geometry_fit"]["blocks"], 3);
        } else {
            assert_eq!(prev_end, 3000);
            assert_eq!(
                obs.len(),
                4,
                "masked_cw should split block 2 at retune: {obs:?}"
            );
            // Obstructed link retuned inside block 2: diffraction loss increases with carrier.
            let losses: Vec<f64> = obs
                .iter()
                .map(|o| o["diffraction_loss_db"].as_f64().unwrap())
                .collect();
            assert!(losses[0] > 0.0, "{losses:?}");
            assert!(
                losses.last().unwrap() > losses.first().unwrap(),
                "expected higher diffraction loss after 1090 -> 1500 MHz retune: {losses:?}"
            );
        }
    }

    let rep = iqsim_runtime::replay(
        &out.join("run/manifest.json"),
        iqsim_runtime::RunOptions::default(),
    )
    .unwrap();
    assert_eq!(rep.deterministic_sha256, manifest.deterministic_sha256());
    std::fs::remove_dir_all(&dir).unwrap();
}
