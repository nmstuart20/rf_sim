//! Geometry-time direct and reflected propagation (contracts §26.6).
#![forbid(unsafe_code)]

mod common;

use std::fs;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use common::{C, EciMotion, OMEGA_E, seconds};
use iqsim_antenna::link::LinkAntennas;
use iqsim_antenna::{Airframe, Cylinder};
use iqsim_core::{
    AcqInstant, ChannelTimebase, ClockMap, IdealClockMap, OffsetFrequency, ResponseSpec,
    SampleIndex, SampleRate, TapKind, TapResponse, TruthTime,
};
use iqsim_geo::{
    EarthOrientation, Ecef, Geoid, Mounted, Quat, Static, Trajectory, Vec3, WGS84_A_M,
};
use iqsim_runtime::geometry::{
    BoundarySide, CoordModel, Interaction, PathGeometry, PathModel, PathSolution, Propagation,
};
use iqsim_runtime::propagation::{
    ResolvedMaterial, ResolvedPropagation, ResolvedReflection, TableMetadata,
};
use iqsim_terrain::synth::{GeoTiffSpec, RasterType, geotiff_bytes};
use iqsim_terrain::{GroundConstants, GroundTable, Terrain, TileIndex};

const CARRIER: i64 = 1_090_000_000_000_000;
const HZ: f64 = 1.09e9;
const OFFSET: i64 = 400_000_000_000;
const GRID: f64 = 4_294_967_296.0;

fn settings() -> ResolvedPropagation {
    let row = GroundConstants::new(HZ, 4.0, 0.0).unwrap();
    ResolvedPropagation {
        k_factor: 4.0 / 3.0,
        reflection: Some(ResolvedReflection {
            roughness_m: 0.0,
            ground: ResolvedMaterial::Table {
                path: "in-memory".into(),
                byte_len: 0,
                sha256: String::new(),
                metadata: TableMetadata {
                    format: "iqsim-ground/1",
                    rows: 1,
                    range_uhz: [CARRIER; 2],
                },
                data: Arc::new(GroundTable::new(vec![row]).unwrap()),
            },
        }),
    }
}

struct Tile {
    dir: std::path::PathBuf,
    terrain: Terrain,
}

impl Drop for Tile {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

fn tile(cols: usize, rows: usize, step: f64, height: impl Fn(f64, f64) -> f64) -> Tile {
    static ID: AtomicU32 = AtomicU32::new(0);
    let dir = std::env::temp_dir().join(format!(
        "iqsim-paths-{}-{}",
        std::process::id(),
        ID.fetch_add(1, Ordering::Relaxed)
    ));
    fs::create_dir_all(&dir).unwrap();
    let spec = GeoTiffSpec::geographic(
        cols,
        rows,
        -0.5 * (cols - 1) as f64 * step,
        0.5 * (rows - 1) as f64 * step,
        step,
        step,
        RasterType::Point,
    );
    fs::write(dir.join("plane.tif"), geotiff_bytes(&spec, height)).unwrap();
    let tiles = TileIndex::scan(&dir, &|_| Ok(()))
        .unwrap()
        .select(None, None, &|_| Ok(()))
        .unwrap();
    Tile {
        dir,
        terrain: Terrain::new(tiles, 16 << 20, Geoid::Zero),
    }
}

fn stationary(p: Ecef) -> Arc<dyn Trajectory> {
    Arc::new(Static::from_ecef(p, Quat::IDENTITY))
}

fn model(geometry: &PathGeometry) -> PathModel<'_> {
    PathModel {
        satellite: None,
        geometry,
        carrier_uhz: CARRIER,
        offset: OffsetFrequency::from_uhz(OFFSET).unwrap(),
        offset_hz: 400_000.0,
        offset_uhz: OFFSET,
        target_rate: SampleRate::from_hz(3_000_000).unwrap(),
        coord: Some(CoordModel {
            rate: SampleRate::from_hz(7_000_000).unwrap(),
            origin: TruthTime::EPOCH,
        }),
        fold: None,
        filtered: None,
        atmosphere: None,
        volts_m: 2.0,
        antennas: None,
        boundaries: &[],
    }
}

fn epoch() -> AcqInstant {
    AcqInstant::from_truth_time(TruthTime::EPOCH)
}

fn interval(a: AcqInstant, b: AcqInstant) -> f64 {
    (b.to_q64_64() - a.to_q64_64()) as f64 / 18_446_744_073_709_551_616.0 / 1e12
}

fn check_legs(ray: &PathSolution) {
    let Interaction::Reflected { bounce, path } = ray.interaction else {
        panic!()
    };
    let point = EarthOrientation::at(bounce).ecef_to_eci(path.point).vec();
    for (leg, r, t) in [
        (
            path.tx_leg_m,
            ray.tx.position_eci.vec(),
            interval(ray.tx.instant, bounce),
        ),
        (
            path.rx_leg_m,
            ray.rx.position_eci.vec(),
            interval(bounce, ray.rx.instant),
        ),
    ] {
        assert!(t > 0.0);
        assert!((r.distance(point) - leg).abs() < 1e-7);
        assert!((t - leg / C).abs() < 3e-16);
    }
}

#[test]
fn planar_mirror_excess_delay_phase_spreading_and_coordinate() {
    // Four symmetric posts define exactly x = constant. Both terminals are
    // stationary in ECI. The bounce is within 0.3 ns of epoch, so the plane's
    // normal rotates by < 2e-14 rad from +X. The mirror triangle is 90:120:150.
    let plane = tile(2, 2, 0.002, |_, _| 0.0);
    let x = Ecef::from_geodetic(0.001, 0.001, 0.0).x;
    let end = |h, y| {
        Arc::new(EciMotion::Uniform {
            p0: [x + h, y, 0.0],
            u: [0.0; 3],
        })
    };
    let geometry = PathGeometry {
        tx: end(30.0, -60.0),
        rx: end(60.0, 60.0),
    };
    let model = model(&geometry);
    let clock = IdealClockMap::new(ChannelTimebase::new(TruthTime::EPOCH, model.target_rate));
    let n = SampleIndex::new(1);
    let t = clock.instant(n).unwrap();
    assert_ne!(t.frac(), 0);
    let mut settings = settings();
    let paths = model
        .exact_paths(
            &Propagation {
                settings: &settings,
                terrain: Some(&plane.terrain),
            },
            &clock,
            n,
        )
        .unwrap();
    let d = paths.direct;
    let r = paths.reflected.unwrap();
    check_legs(&r.solution);
    assert_eq!(d.sample, model.exact(&clock, n).unwrap());
    assert_eq!(d.coord, Some(model.exact_coord(&clock, n).unwrap()));
    assert_eq!(r.solution.rx.instant, t);
    assert_eq!(r.sample.v_ref, d.sample.v_ref);
    let direct = libm::hypot(30.0, 120.0);
    let excess = (150.0 - direct) / C;
    let delay_error = ((r.sample.delay_samples - d.sample.delay_samples) / 3e6 - excess).abs();
    let cycles =
        r.sample.phase.wrapping_sub(d.sample.phase).to_bits() as f64 / 18_446_744_073_709_551_616.0;
    let diff = cycles - (0.5 - HZ * excess);
    let phase_error = (diff - libm::round(diff)).abs() * std::f64::consts::TAU;
    eprintln!("mirror excess delay error {delay_error:e} s, phase error {phase_error:e} rad");
    assert!(delay_error < 1e-16 && phase_error < 1e-6);
    let coord = (seconds(t) - 150.0 / C) * 7e6;
    assert!((r.coord.unwrap() as f64 / GRID - coord).abs() < 3.0 / GRID);
    let gamma = (0.6 - libm::sqrt(3.36)) / (0.6 + libm::sqrt(3.36));
    assert!((r.sample.amplitude + 2.0 * gamma / 150.0).abs() < 1e-11);
    // Re-query with a rough surface. Only the reflected amplitude changes.
    settings.reflection.as_mut().unwrap().roughness_m = 0.01;
    let rough = model
        .exact_paths(
            &Propagation {
                settings: &settings,
                terrain: Some(&plane.terrain),
            },
            &clock,
            n,
        )
        .unwrap();
    assert_eq!(rough.direct, d);
    assert!(
        (rough.reflected.unwrap().sample.amplitude / r.sample.amplitude - 0.9631217780411362).abs()
            < 1e-10
    );
}

#[test]
fn masked_direct_retains_timing_and_uses_voltage_loss_once() {
    let geometry = PathGeometry {
        tx: stationary(Ecef::from_geodetic(0., -0.29, 70.)),
        rx: stationary(Ecef::from_geodetic(0., 0.29, 70.)),
    };
    let model = model(&geometry);
    let clock = IdealClockMap::new(ChannelTimebase::new(
        TruthTime::from_ps(8_640_000_000_000_000_000),
        model.target_rate,
    ));
    let n = SampleIndex::new(5);
    let query = |k_factor| {
        let settings = ResolvedPropagation {
            k_factor,
            reflection: None,
        };
        let paths = model
            .exact_paths(
                &Propagation {
                    settings: &settings,
                    terrain: None,
                },
                &clock,
                n,
            )
            .unwrap();
        assert_eq!(paths.reflected, None);
        paths.direct
    };
    let clear = query(4.0 / 3.0);
    assert_eq!(clear.sample, model.exact(&clock, n).unwrap());
    let blocked = query(1.0);
    let Interaction::Direct { diffraction, .. } = blocked.solution.interaction else {
        panic!()
    };
    assert!(diffraction.obstructed && diffraction.loss_db > 0.);
    assert_eq!(clear.sample.delay_samples, blocked.sample.delay_samples);
    assert_eq!(clear.sample.phase, blocked.sample.phase);
    assert_eq!(clear.coord, blocked.coord);
    assert_eq!(clear.sample.v_ref, blocked.sample.v_ref);
    assert_eq!(
        blocked.sample.amplitude,
        clear.sample.amplitude * libm::pow(10., -diffraction.loss_db / 20.)
    );
}

// Independent image method in inertial axes. Rotate the infinite mirror,
// reflect the source across it and intersect the image-to-RX line.
fn mirror_delay(t: f64, tx: &EciMotion, rx: &EciMotion, point: Vec3, normal: Vec3) -> f64 {
    let position = |motion: &EciMotion, time| {
        let ([x, y, z], _, _) = motion.eci(time);
        Vec3::new(x, y, z)
    };
    let b = position(rx, t);
    let (mut emit, mut bounce) = (t, t);
    let mut delay = 0.0;
    for _ in 0..12 {
        let (s, c) = libm::sincos(OMEGA_E * bounce);
        let spin = |v: Vec3| Vec3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z);
        let (p, n) = (spin(point), spin(normal));
        let a = position(tx, emit);
        let image = a - n * (2.0 * (a - p).dot(n));
        let line = image - b;
        delay = line.norm() / C;
        emit = t - delay;
        bounce = t - delay * (p - b).dot(n) / line.dot(n);
    }
    delay
}

#[test]
fn moving_doppler_and_forward_inverse_on_a_rotating_slope() {
    let slope = tile(2, 2, 0.002, |_, lon| if lon > 0. { 80. } else { 0. });
    let west = Ecef::from_geodetic(0.001, -0.001, 0.).vec();
    let east = Ecef::from_geodetic(0.001, 0.001, 80.).vec();
    let normal = (east - west).cross(Vec3::Z).normalized();
    let tx = EciMotion::Uniform {
        p0: [WGS84_A_M + 130., -55., 0.],
        u: [1700., 310., 45.],
    };
    let rx = EciMotion::Uniform {
        p0: [WGS84_A_M + 110., 50., 0.],
        u: [-900., -270., 8.],
    };
    let geometry = PathGeometry {
        tx: Arc::new(tx),
        rx: Arc::new(rx),
    };
    let settings = settings();
    let prop = Propagation {
        settings: &settings,
        terrain: Some(&slope.terrain),
    };
    let delay = |t| mirror_delay(t, &tx, &rx, west, normal);
    let mut worst_hz = 0.0_f64;
    let mut worst_ps = 0.0_f64;
    for ps in [-1_000_000_000, 0, 1_000_000_000] {
        let t = AcqInstant::from_truth_time(TruthTime::from_ps(ps));
        let paths = prop
            .solve(&geometry, None, CARRIER, BoundarySide::Receive, t)
            .unwrap();
        let r = paths.reflected.unwrap();
        check_legs(&r);
        let time = seconds(t);
        let h = 0.0001;
        let rate = (delay(time - 2. * h) - 8. * delay(time - h) + 8. * delay(time + h)
            - delay(time + 2. * h))
            / (12. * h);
        worst_hz = worst_hz.max(HZ * (rate - r.tau_rate).abs());
        assert!((r.tau_s - delay(time)).abs() < 1e-16);
        assert!((rate - paths.direct.tau_rate).abs() > 1e-7);
        for (ray, reflected) in [(paths.direct, false), (r, true)] {
            let forward = prop
                .solve(&geometry, None, CARRIER, BoundarySide::Emit, ray.tx.instant)
                .unwrap();
            let round_trip = if reflected {
                forward.reflected.unwrap()
            } else {
                forward.direct
            };
            if reflected {
                check_legs(&round_trip);
            }
            worst_ps = worst_ps.max(interval(t, round_trip.rx.instant).abs() * 1e12);
            assert!((round_trip.tau_rate - ray.tau_rate).abs() < 1e-14);
            assert!((round_trip.gain.gain - ray.gain.gain).abs() < 1e-10);
        }
    }
    eprintln!("rotating mirror worst Doppler error {worst_hz:e} Hz, round trip {worst_ps:e} ps");
    assert!(worst_hz < 0.0002 && worst_ps < 1e-3);
}

#[test]
fn smooth_earth_cw_uses_actual_clock_and_each_rays_doppler() {
    use iqsim_core::{Oscillator, OscillatorClockMap, OscillatorParams};
    let geometry = PathGeometry {
        tx: Arc::new(EciMotion::Uniform {
            p0: [WGS84_A_M + 5000., -5000., 0.],
            u: [1000., -700., 20.],
        }),
        rx: stationary(Ecef::new(WGS84_A_M + 3000., 2000., 100.)),
    };
    let settings = settings();
    let prop = Propagation {
        settings: &settings,
        terrain: None,
    };
    let mut m = model(&geometry);
    let response = TapResponse::new(
        TapKind::AntennaPort,
        ResponseSpec {
            passband_edge_uhz: 380_000_000_000,
            stopband_edge_uhz: 420_000_000_000,
            stopband_atten_mdb: 80_000,
            group_delay_ps: 1_000_000_000,
        },
        m.target_rate,
        CARRIER - OFFSET,
    )
    .unwrap();
    m.coord = None;
    m.fold = Some(&response);
    let mut params = OscillatorParams::ideal(2_000_000_000);
    params.frequency_error_q64 = 1 << 48;
    let clock = OscillatorClockMap::new(
        Arc::new(Oscillator::new(params, 1_000_000_000_000).unwrap()),
        ChannelTimebase::new(TruthTime::EPOCH, m.target_rate),
    );
    let n = SampleIndex::new(12345);
    let paths = m.exact_paths(&prop, &clock, n).unwrap();
    let t =
        AcqInstant::from_q64_64(clock.instant(n).unwrap().to_q64_64() - (1_000_000_000_i128 << 64));
    assert_ne!(t.frac(), 0);
    assert_eq!(paths.direct.sample, m.exact(&clock, n).unwrap());
    let reflected = paths.reflected.unwrap();
    check_legs(&reflected.solution);
    assert!((reflected.f_inst_hz - paths.direct.f_inst_hz).abs() > 100.);
    for ray in [paths.direct, reflected] {
        let s = ray.solution;
        assert_eq!(s.rx.instant, t);
        assert_eq!(ray.coord, None);
        assert_eq!(ray.f_inst_hz, m.offset_hz - HZ * s.tau_rate);
        let volts = (m.volts_m / s.range_m) * response.magnitude(ray.f_inst_hz) * s.gain.gain.abs();
        assert_eq!(ray.sample.amplitude, volts);
    }
    let delay = |dt| {
        prop.solve(
            &geometry,
            None,
            CARRIER,
            BoundarySide::Receive,
            iqsim_geo::light_time::instant_offset(t, dt).unwrap(),
        )
        .unwrap()
        .reflected
        .unwrap()
        .tau_s
    };
    let rate = (delay(1e-4) - delay(-1e-4)) / 2e-4;
    assert!((rate - reflected.solution.tau_rate).abs() < 2e-13);
}

#[test]
fn mounted_phase_centres_and_ray_specific_airframe_shadow() {
    let plane = tile(2, 2, 0.002, |_, _| 0.0);
    let x = Ecef::from_geodetic(0.001, 0.001, 0.0).x;
    let mount = |height, y, lever| {
        Arc::new(Mounted::new(stationary(Ecef::new(x + height, y, 0.)), lever).unwrap())
    };
    let mut pair = LinkAntennas::isotropic();
    pair.tx.lever_arm_body_m = Vec3::X * 3.;
    pair.rx.lever_arm_body_m = Vec3::X * 5.;
    let geometry = PathGeometry {
        tx: mount(27., -60., pair.tx.lever_arm_body_m),
        rx: mount(55., 60., pair.rx.lever_arm_body_m),
    };
    let settings = settings();
    let prop = Propagation {
        settings: &settings,
        terrain: Some(&plane.terrain),
    };
    let query = |pair: &LinkAntennas| {
        prop.solve(
            &geometry,
            Some(pair),
            CARRIER,
            BoundarySide::Receive,
            epoch(),
        )
        .unwrap()
    };
    let open = query(&pair);
    let r = open.reflected.unwrap();
    // Place an obstruction one metre from TX on the incident ray only.
    let p = pair.tx.lever_arm_body_m + Vec3::new(-0.6, 0.8, 0.);
    pair.tx.airframe = Some(Arc::new(
        Airframe::new(
            vec![Cylinder {
                start: p - Vec3::Z,
                end: p + Vec3::Z,
                radius_m: 0.1,
            }],
            vec![],
            20.,
        )
        .unwrap(),
    ));
    let shadow = query(&pair);
    assert_eq!(shadow.direct, open.direct);
    let blocked = shadow.reflected.unwrap();
    assert!(blocked.gain.state.tx_blocked && !blocked.gain.state.rx_blocked);
    assert!((blocked.gain.gain - r.gain.gain * 0.1).abs() < 1e-14);
    assert_eq!(blocked.tx.state.position.x, x + 30.);
    assert_eq!(blocked.rx.state.position.x, x + 60.);
    assert!((r.range_m - 150.).abs() < 0.001);
    assert_eq!(r.tau_rate, 0.);
}

#[test]
fn one_masked_leg_removes_only_the_reflection() {
    let step = 0.00005;
    let surface = |height| {
        tile(129, 4, step, |_, lon| {
            if (lon / step + 8.).abs() < 1.1 {
                height
            } else {
                0.
            }
        })
    };
    let geometry = PathGeometry {
        tx: stationary(Ecef::new(WGS84_A_M + 20., -95., 5.)),
        rx: stationary(Ecef::new(WGS84_A_M + 60., 305., 5.)),
    };
    let settings = settings();
    let solve = |tile: &Tile| {
        Propagation {
            settings: &settings,
            terrain: Some(&tile.terrain),
        }
        .solve(&geometry, None, CARRIER, BoundarySide::Receive, epoch())
        .unwrap()
    };
    let open = solve(&surface(0.));
    let reflected = open.reflected.unwrap();
    let Interaction::Reflected { path, .. } = reflected.interaction else {
        panic!()
    };
    let ridge = surface(16.);
    let los = |a, b| {
        iqsim_terrain::clearance(Some(&ridge.terrain), a, b, &Default::default())
            .unwrap()
            .visible
    };
    assert!(!los(reflected.tx.state.position, path.point));
    assert!(los(path.point, reflected.rx.state.position));
    let masked = solve(&ridge);
    assert!(masked.reflected.is_none());
    assert_eq!(masked.direct.gain, open.direct.gain);
    assert_eq!(masked.direct.tau_s, open.direct.tau_s);
    let prop = Propagation {
        settings: &settings,
        terrain: Some(&ridge.terrain),
    };
    // Even an absent reflection cannot hide an uncovered emitted carrier.
    assert!(
        prop.solve(&geometry, None, CARRIER + 1, BoundarySide::Receive, epoch())
            .is_err()
    );
}

#[test]
#[ignore = "manual geometry timing, no wall-clock assertion"]
fn terrain_query_cost() {
    use std::time::Instant;
    for (km, repeats) in [(3, 50), (30, 10), (300, 3)] {
        let step = 1. / 3600.;
        let tile = tile(km * 34 + 2, 12, step, |_, _| 0.);
        let half = 500. * km as f64;
        let geometry = PathGeometry {
            tx: stationary(Ecef::new(WGS84_A_M + 5000., -half, 4.)),
            rx: stationary(Ecef::new(WGS84_A_M + 5000., half, 4.)),
        };
        for reflection in [false, true] {
            let mut settings = settings();
            if !reflection {
                settings.reflection = None;
            }
            let prop = Propagation {
                settings: &settings,
                terrain: Some(&tile.terrain),
            };
            let solve = |n: i64| {
                prop.solve(
                    &geometry,
                    None,
                    CARRIER,
                    BoundarySide::Receive,
                    AcqInstant::from_truth_time(TruthTime::from_ps(n * 1_000_000_000)),
                )
                .unwrap()
            };
            assert_eq!(solve(0).reflected.is_some(), reflection);
            let start = Instant::now();
            for n in 1..=repeats {
                std::hint::black_box(solve(n));
            }
            eprintln!(
                "{km} km reflection={reflection} {:.3} ms/query",
                start.elapsed().as_secs_f64() * 1000. / repeats as f64
            );
        }
    }
}
