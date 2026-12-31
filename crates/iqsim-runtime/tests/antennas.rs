//! Antennas, mounts and airframe blockage on the render path (prompt 10): a lever arm
//! shifts the delay by its length over c; in a banked turn the fuselage hides a ground
//! site from a belly blade (inside the turn) or a top blade (outside), at an explicit
//! `blockage` boundary; a monopulse
//! difference null and a zenith null inside a block meet the amplitude and phase
//! budgets at every sample; effective parameter changes become explicit boundaries;
//! output does not depend on threads.

#![forbid(unsafe_code)]

use std::sync::Arc;

use iqsim_antenna::{Airframe, Cylinder, Plate};
use iqsim_core::amplitude::LOSSLESS_CULL_LSB;
use iqsim_core::{
    AcqInstant, BlockSpec, ChannelTimebase, ClockMap, IdealClockMap, ResponseSpec, SampleIndex,
    SampleRate, TapKind, TruthDuration, TruthTime,
};
use iqsim_geo::trajectory::{
    AttitudeMode, FlatGround, Heights, Limits, Primitive, Start, TurnDirection, TurnEnd, TurnRate,
};
use iqsim_geo::{
    AltitudeModel, Flight, Geodetic, Quat, SPEED_OF_LIGHT_M_S, Static, Trajectory, Vec3,
};
use iqsim_render::{Backend, CpuBackend};
use iqsim_runtime::antenna::{Grids, MountPlan, ResolvedAntennaModel};
use iqsim_runtime::geometry::{
    Boundary, BoundarySide, DELAY_BUDGET_SAMPLES, SplitReason, fit_path, gain_residuals,
};
use iqsim_runtime::scene::{
    BlockLog, Scene, SceneBuilder, SceneEmitter, StaticTarget, StaticWaveform,
};

const CARRIER_UHZ: i64 = 1_090_000_000_000_000;
const RATE_HZ: u64 = 1_000_000;
const BLOCK: u64 = 1000; // 1 ms

fn rate() -> SampleRate {
    SampleRate::from_hz(RATE_HZ).unwrap()
}

fn target() -> StaticTarget {
    StaticTarget {
        kind: TapKind::AntennaPort,
        center_uhz: CARRIER_UHZ - 100_000_000_000, // tone at +100 kHz
        rate: rate(),
        response: ResponseSpec {
            passband_edge_uhz: 400_000_000_000,
            stopband_edge_uhz: 500_000_000_000,
            stopband_atten_mdb: 80_000,
            group_delay_ps: 0,
        },
        full_scale_volts: 1e-2,
        cull_threshold_lsb: LOSSLESS_CULL_LSB,
    }
}

fn clock() -> IdealClockMap {
    IdealClockMap::new(ChannelTimebase::new(TruthTime::EPOCH, rate()))
}

fn mount(model: ResolvedAntennaModel, lever: Vec3, q_body_ant: Quat) -> MountPlan {
    MountPlan {
        antenna: "test".to_owned(),
        model,
        grids: Grids::default(),
        lever_arm_body_m: lever,
        q_body_ant,
        airframe: None,
        scan: None,
    }
}

fn site(lat: f64, lon: f64, h: f64) -> Arc<dyn Trajectory> {
    Arc::new(Static::new(
        Geodetic::from_degrees(lat, lon, h),
        Quat::IDENTITY,
    ))
}

fn scene(
    rx: Arc<dyn Trajectory>,
    rx_mount: MountPlan,
    tx: Arc<dyn Trajectory>,
    tx_mount: MountPlan,
) -> Scene {
    Scene {
        receiver: rx,
        receiver_mount: rx_mount,
        emitters: vec![SceneEmitter {
            satellite: None,
            trajectory: tx,
            mount: tx_mount,
            carrier_uhz: CARRIER_UHZ,
            power_w: 100.0,
            waveform: StaticWaveform::Cw,
        }],
    }
}

fn flight(
    lat: f64,
    lon: f64,
    h: f64,
    track_deg: f64,
    speed: f64,
    primitives: &[Primitive],
) -> Arc<dyn Trajectory> {
    let model = AltitudeModel::default();
    let f = Flight::maneuvers(
        Start {
            time: TruthTime::EPOCH,
            position: Geodetic::from_degrees(lat, lon, h),
            speed_m_s: speed,
            track_rad: Some(track_deg.to_radians()),
        },
        Limits::default(),
        AttitudeMode::COORDINATED,
        primitives,
        Heights {
            model: &model,
            ground: &FlatGround::ELLIPSOID,
        },
    )
    .unwrap();
    Arc::new(f)
}

fn secs(s: i64) -> TruthDuration {
    TruthDuration::from_secs(s).unwrap()
}

/// Every sample of block `b`'s only path against the exact model: the largest delay,
/// amplitude and phase residuals over their full budgets (each must be ≤ 1).
fn dense(builder: &SceneBuilder<'_>, b: u64) -> (BlockLog, [f64; 3]) {
    let (_, log) = builder.build_block_logged(b).unwrap();
    let model = builder.path_model(0).unwrap();
    let clock = builder.clock();
    let n0 = b * BLOCK;
    let mut worst = [0.0_f64; 3];
    for seg in &log.paths[0].fit.segments {
        for j in 0..seg.len {
            let n = SampleIndex::new(n0 + seg.first + j);
            let e = model.exact(clock, n).unwrap();
            let d = (seg.delay.eval(j).unwrap().to_samples_f64() - e.delay_samples).abs()
                / DELAY_BUDGET_SAMPLES;
            let (ra, rp) = gain_residuals(
                f64::from(seg.amplitude.eval(j)),
                seg.phase.eval(j).unwrap(),
                &e,
                log.paths[0].fit.v_ref,
            );
            worst = [worst[0].max(d), worst[1].max(ra), worst[2].max(rp)];
        }
    }
    (log, worst)
}

#[test]
fn a_lever_arm_shifts_the_delay_by_its_length() {
    // The transmitter's nose points north at the receiver 11 km away; a 20 m forward
    // lever arm brings the phase centre 20 m closer.
    let rx = site(0.1, 0.0, 10.0);
    let tx: Arc<dyn Trajectory> = Arc::new(Static::new(
        Geodetic::from_degrees(0.0, 0.0, 10.0),
        Quat::IDENTITY,
    ));
    let clock = clock();
    let delay = |lever: Vec3| {
        let s = scene(
            Arc::clone(&rx),
            MountPlan::origin(),
            Arc::clone(&tx),
            mount(ResolvedAntennaModel::Isotropic, lever, Quat::IDENTITY),
        );
        let b = SceneBuilder::new(&s, &target(), &clock, BlockSpec::new(BLOCK).unwrap()).unwrap();
        let (_, log) = b.build_block_logged(0).unwrap();
        log.paths[0].fit.segments[0]
            .delay
            .eval(0)
            .unwrap()
            .to_samples_f64()
    };
    let shift = delay(Vec3::ZERO) - delay(Vec3::new(20.0, 0.0, 0.0));
    let want = 20.0 / SPEED_OF_LIGHT_M_S * RATE_HZ as f64; // 66.71 ns at 1 MS/s
    assert!(
        (shift - want).abs() < 1e-4 * DELAY_BUDGET_SAMPLES * 1e3,
        "shift {shift} samples, want {want}"
    );
    // A sideways arm (perpendicular to the line of sight) barely changes it.
    let side = delay(Vec3::ZERO) - delay(Vec3::new(0.0, 20.0, 0.0));
    assert!(side.abs() < 1e-3, "{side}");
}

/// A 30 m fuselage of radius 2 m, wings at the fuselage axis and a blade at the
/// bottom of the fuselage (pointing down along body +z).
fn belly_blade() -> MountPlan {
    blade_on(1.0)
}

/// The same airframe with a blade on top of the fuselage (pointing up: roll 180°).
fn top_blade() -> MountPlan {
    blade_on(-1.0)
}

fn blade_on(side: f64) -> MountPlan {
    let wing = |s: f64| {
        Plate::new(vec![
            Vec3::new(3.0, 2.0 * s, 0.0),
            Vec3::new(-2.0, 2.0 * s, 0.0),
            Vec3::new(-4.0, 17.0 * s, 0.0),
            Vec3::new(-1.0, 17.0 * s, 0.0),
        ])
        .unwrap()
    };
    let airframe = Airframe::new(
        vec![Cylinder {
            start: Vec3::new(15.0, 0.0, 0.0),
            end: Vec3::new(-15.0, 0.0, 0.0),
            radius_m: 2.0,
        }],
        vec![wing(1.0), wing(-1.0)],
        20.0,
    )
    .unwrap();
    MountPlan {
        airframe: Some(Arc::new(airframe)),
        ..mount(
            ResolvedAntennaModel::Blade {
                ground_radius_m: Some(1.5),
            },
            Vec3::new(0.0, 0.0, 2.0 * side),
            if side > 0.0 {
                Quat::IDENTITY
            } else {
                Quat::from_euler_zyx(0.0, 0.0, 180_f64.to_radians())
            },
        )
    }
}

/// The belly blade's link to a site 20 km abeam (8.5° below the horizon) of an
/// aircraft flying north at 3000 m that rolls into a 30° left turn after 2 s.
fn banked(lon: f64, mount: MountPlan) -> Scene {
    let tx = flight(
        0.0,
        0.0,
        3000.0,
        0.0,
        120.0,
        &[
            Primitive::Straight { duration: secs(2) },
            Primitive::Turn {
                rate: TurnRate::Bank(30_f64.to_radians()),
                direction: Some(TurnDirection::Left),
                end: TurnEnd::Duration(secs(30)),
            },
        ],
    );
    scene(site(0.0, lon, 0.0), MountPlan::origin(), tx, mount)
}

/// Blocked at 1 s (level) and at 10 s (steady turn).
fn blocked_level_and_turning(s: &Scene) -> (bool, bool) {
    let clock = clock();
    let b = SceneBuilder::new(s, &target(), &clock, BlockSpec::new(BLOCK).unwrap()).unwrap();
    let model = b.path_model(0).unwrap();
    let at = |ms: u64| {
        model
            .exact(&clock, SampleIndex::new(ms * 1000))
            .unwrap()
            .state
            .tx_blocked
    };
    (at(1000), at(10_000))
}

#[test]
fn a_banked_turn_hides_the_site_behind_the_fuselage() {
    // Rolling left points the belly down and to the right (the outside of the turn)
    // and the top up and to the left: once the bank exceeds the 8.5° depression, the
    // fuselage hides a site on the inside (west) from the belly blade, and a site on
    // the outside (east) from a top-mounted blade.
    assert_eq!(
        blocked_level_and_turning(&banked(0.18, belly_blade())),
        (false, false),
        "belly blade, outside site"
    );
    assert_eq!(
        blocked_level_and_turning(&banked(0.18, top_blade())),
        (true, true),
        "top blade, outside site (below the top antenna's horizon even level)"
    );
    assert_eq!(
        blocked_level_and_turning(&banked(-0.18, belly_blade())),
        (false, true),
        "belly blade, inside site"
    );
}

#[test]
fn a_belly_blade_loses_the_inside_site_at_an_explicit_boundary() {
    let s = banked(-0.18, belly_blade());
    let clock = clock();
    let b = SceneBuilder::new(&s, &target(), &clock, BlockSpec::new(BLOCK).unwrap()).unwrap();
    let model = b.path_model(0).unwrap();
    let state = |ms: u64| model.exact(&clock, SampleIndex::new(ms * 1000)).unwrap();
    let level = state(1000);
    let turning = state(10_000);
    assert!(!level.state.tx_blocked && turning.state.tx_blocked);
    // The shadow loss (20 dB) on top of the blade's pattern change.
    assert!(
        turning.amplitude < 0.1 * level.amplitude,
        "{} vs {}",
        turning.amplitude,
        level.amplitude
    );
    // The amplitude drop shows in the rendered output.
    let power = |blk: u64| {
        let work = b.build_block(blk).unwrap();
        let mut acc = vec![0_i64; 2 * BLOCK as usize];
        CpuBackend::new(1).render(&work, &mut acc).unwrap();
        acc[200..]
            .iter()
            .map(|&v| (v as f64) * (v as f64))
            .sum::<f64>()
    };
    assert!(power(10_000) < 1e-2 * power(1000));

    // The block where it disappears: scan in 1 ms steps.
    let first_blocked = (2000..10_000)
        .find(|&ms| state(ms).state.tx_blocked)
        .unwrap();
    let blk = first_blocked - 1; // the transition is inside this block
    let (log, worst) = dense(&b, blk);
    let split = log.paths[0]
        .fit
        .splits
        .iter()
        .find(|s| s.reason == SplitReason::Blockage)
        .expect("an explicit blockage boundary");
    // The split is the first blocked sample: the one before is visible.
    let n = blk * BLOCK + split.at;
    assert!(
        model
            .exact(&clock, SampleIndex::new(n))
            .unwrap()
            .state
            .tx_blocked
    );
    assert!(
        !model
            .exact(&clock, SampleIndex::new(n - 1))
            .unwrap()
            .state
            .tx_blocked
    );
    for (i, w) in worst.iter().enumerate() {
        assert!(*w <= 1.0, "residual {i} is {w} of its budget");
    }

    // Output is the same with 1, 3 and 8 threads.
    let work = b.build_block(blk).unwrap();
    let render = |threads| {
        let mut acc = vec![0_i64; 2 * BLOCK as usize];
        CpuBackend::new(threads).render(&work, &mut acc).unwrap();
        acc
    };
    let one = render(1);
    assert_eq!(one, render(3));
    assert_eq!(one, render(8));
}

#[test]
fn a_monopulse_difference_null_inside_a_block_meets_the_budgets() {
    // An SSR on the ground looks north (antenna z north, x up: pitch 90°) on its
    // difference channel; an aircraft 20 km north at 3000 m flies east across
    // boresight at 150 m/s. The difference pattern changes sign there.
    let ssr = mount(
        ResolvedAntennaModel::Ssr {
            beamwidth_deg: 2.4,
            elevation_peak_deg: 3.0,
            elevation_cutoff_deg: -5.0,
            control_fill_db: -15.0,
            channel: "difference".to_owned(),
        },
        Vec3::ZERO,
        Quat::from_euler_zyx(0.0, 90_f64.to_radians(), 0.0),
    );
    let rx = site(0.0, 0.0, 10.0);
    let tx = flight(
        0.18,
        -0.01,
        3000.0,
        90.0,
        150.0,
        &[Primitive::Straight { duration: secs(60) }],
    );
    let clock = clock();
    let blade = mount(
        ResolvedAntennaModel::Blade {
            ground_radius_m: None,
        },
        Vec3::ZERO,
        Quat::IDENTITY,
    );
    let s = scene(rx, ssr, tx, blade);
    let b = SceneBuilder::new(&s, &target(), &clock, BlockSpec::new(BLOCK).unwrap()).unwrap();
    // The exact gain's smallest magnitude: a 10 ms scan, then 1 ms around it.
    let model = b.path_model(0).unwrap();
    let amp = |ms: u64| {
        model
            .exact(&clock, SampleIndex::new(ms * 1000))
            .unwrap()
            .amplitude
    };
    let argmin = |range: std::ops::Range<u64>, step: usize| {
        range
            .step_by(step)
            .map(|ms| (ms, amp(ms)))
            .fold((0, f64::INFINITY), |a, b| if b.1 < a.1 { b } else { a })
    };
    let (coarse, _) = argmin(1000..15_000, 10);
    let (m, a_min) = argmin(coarse - 10..coarse + 11, 1);
    assert!(
        a_min < 1e-2 * amp(1000),
        "a deep null: {a_min} vs {}",
        amp(1000)
    );
    // The null lies in block m − 1 or m: the fitted (signed) amplitude changes sign
    // inside it, with no explicit boundary.
    let ends = |blk: u64| {
        let (_, log) = b.build_block_logged(blk).unwrap();
        let segs = &log.paths[0].fit.segments;
        let last = &segs[segs.len() - 1];
        (segs[0].amplitude.eval(0), last.amplitude.eval(last.len - 1))
    };
    let lo = (m - 1..=m)
        .find(|&blk| {
            let (first, last) = ends(blk);
            first.signum() != last.signum()
        })
        .expect("a sign change inside one block");
    let (log, worst) = dense(&b, lo);
    for (i, w) in worst.iter().enumerate() {
        assert!(*w <= 1.0, "residual {i} is {w} of its budget");
    }
    // A smooth zero needs no explicit boundary.
    assert!(
        log.paths[0]
            .fit
            .splits
            .iter()
            .all(|s| s.reason == SplitReason::Refine),
        "{:?}",
        log.paths[0].fit.splits
    );
}

#[test]
fn a_zenith_null_overhead_meets_the_budgets() {
    // A vertical short dipole on the ground (antenna z up: roll 180°) and an aircraft
    // with a belly blade passing straight overhead: both patterns are zero along their
    // axes at the zenith.
    let dipole = mount(
        ResolvedAntennaModel::ShortDipole,
        Vec3::ZERO,
        Quat::from_euler_zyx(0.0, 0.0, 180_f64.to_radians()),
    );
    let blade = mount(
        ResolvedAntennaModel::Blade {
            ground_radius_m: None,
        },
        Vec3::ZERO,
        Quat::IDENTITY,
    );
    let rx = site(0.0, 0.0, 0.0);
    // 120 m/s north from 1.2 km south of the site: overhead after ≈ 10 s.
    let tx = flight(
        -0.01085,
        0.0,
        2000.0,
        0.0,
        120.0,
        &[Primitive::Straight { duration: secs(30) }],
    );
    let clock = clock();
    let s = scene(rx, dipole, tx, blade);
    let b = SceneBuilder::new(&s, &target(), &clock, BlockSpec::new(BLOCK).unwrap()).unwrap();
    let model = b.path_model(0).unwrap();
    // The block with the smallest amplitude.
    let (blk, _) = (8000..12_000)
        .step_by(10)
        .map(|ms: u64| {
            (
                ms,
                model
                    .exact(&clock, SampleIndex::new(ms * 1000))
                    .unwrap()
                    .amplitude,
            )
        })
        .fold((0, f64::INFINITY), |a, b| if b.1 < a.1 { b } else { a });
    let min = model.exact(&clock, SampleIndex::new(blk * 1000)).unwrap();
    assert!(
        min.amplitude < 1e-2 * min.v_ref,
        "below the null floor overhead: {} vs V_ref {}",
        min.amplitude,
        min.v_ref
    );
    for blk in blk.saturating_sub(10)..blk + 10 {
        let (_, worst) = dense(&b, blk);
        for (i, w) in worst.iter().enumerate() {
            assert!(*w <= 1.0, "block {blk}: residual {i} is {w} of its budget");
        }
    }
}

#[test]
fn effective_parameter_changes_are_explicit_boundaries() {
    // A moving transmitter; an emission-time boundary maps to the first sample whose
    // emission instant is at or after it, and a receive-time one to its own sample.
    let rx = site(0.0, 0.0, 10.0);
    let tx = flight(
        0.1,
        0.0,
        3000.0,
        90.0,
        200.0,
        &[Primitive::Straight { duration: secs(10) }],
    );
    let clock = clock();
    let s = scene(rx, MountPlan::origin(), tx, belly_blade());
    let b = SceneBuilder::new(&s, &target(), &clock, BlockSpec::new(BLOCK).unwrap()).unwrap();
    let mut model = b.path_model(0).unwrap();
    let blk = 3000_u64;
    let n0 = SampleIndex::new(blk * BLOCK);
    let emit_at = TruthTime::from_ps(3_000_250_000_000); // 3.00025 s emission time
    let recv_at = TruthTime::from_ps(3_000_700_000_000); // 3.0007 s receive time
    // Boundaries outside the block, on either side and before the clock's start, are
    // ignored (review fix: a receive-side instant was looked up unconditionally).
    let outside = |ps: i64, side| Boundary {
        at: TruthTime::from_ps(ps),
        side,
    };
    let bs = [
        outside(-5_000_000_000_000, BoundarySide::Receive),
        outside(-5_000_000_000_000, BoundarySide::Emit),
        Boundary {
            at: emit_at,
            side: BoundarySide::Emit,
        },
        Boundary {
            at: recv_at,
            side: BoundarySide::Receive,
        },
        outside(9_000_000_000_000, BoundarySide::Receive),
        outside(9_000_000_000_000, BoundarySide::Emit),
    ];
    model.boundaries = &bs;
    let fit = fit_path(&model, &clock, n0, BLOCK).unwrap();
    let cuts: Vec<u64> = fit
        .splits
        .iter()
        .filter(|s| s.reason == SplitReason::Boundary)
        .map(|s| s.at)
        .collect();
    assert_eq!(cuts.len(), 2, "{:?}", fit.splits);
    assert_eq!(cuts[1], 700);
    // The emission boundary: the first sample whose emission instant is ≥ it.
    let geo = b.path_geometry(0).unwrap();
    let emit = |k: u64| {
        geo.at(clock.instant(n0.checked_add(k).unwrap()).unwrap())
            .unwrap()
            .tx
            .instant
    };
    let k = cuts[0];
    assert!(emit(k) >= AcqInstant::from_truth_time(emit_at));
    assert!(emit(k - 1) < AcqInstant::from_truth_time(emit_at));
    // Every segment lies on one side of each boundary.
    assert!(fit.segments.iter().any(|s| s.first == k));
    assert!(fit.segments.iter().any(|s| s.first == 700));
}
