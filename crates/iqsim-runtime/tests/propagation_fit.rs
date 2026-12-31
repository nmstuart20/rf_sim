//! Fitting direct and reflected paths with transitions (prompt 23h, contracts §26.7).
//!
//! Every test checks split indices and residual budgets separately: splits against
//! a brute-force scan of full terrain queries at every sample, residuals against
//! the held exact model ([`Track::exact`]) at every sample of the block.
#![forbid(unsafe_code)]

mod common;

use std::fs;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use common::EciMotion;
use iqsim_antenna::Dipole;
use iqsim_antenna::link::{Installation, LinkAntennas};
use iqsim_core::{
    AcqInstant, ChannelTimebase, ClockMap, IdealClockMap, OffsetFrequency, SampleIndex, SampleRate,
    TruthTime,
};
use iqsim_geo::trajectory::{Span, State};
use iqsim_geo::{Ecef, GeoError, Geoid, Quat, Static, Trajectory, Vec3, WGS84_A_M};
use iqsim_runtime::geometry::{
    BoundarySide, CoordModel, DELAY_BUDGET_SAMPLES, LinkFit, LinkPaths, PathFit, PathGeometry,
    PathModel, PathSolution, Propagation, SplitReason, Surveys, TERRAIN_UPDATE_PS, Track,
    fit_paths, gain_residuals,
};
use iqsim_runtime::propagation::{
    ResolvedMaterial, ResolvedPropagation, ResolvedReflection, TableMetadata,
};
use iqsim_terrain::synth::{GeoTiffSpec, RasterType, geotiff_bytes};
use iqsim_terrain::{GroundConstants, GroundTable, Terrain, TileIndex};

const CARRIER: i64 = 1_090_000_000_000_000;
const HZ: f64 = 1.09e9;
const OFFSET: i64 = 400_000_000;
/// Test update interval: 1 ms, so a 10 ms block spans several updates.
const UPDATE_PS: i64 = 1_000_000_000;

fn settings(k_factor: f64, reflection: bool) -> ResolvedPropagation {
    let row = GroundConstants::new(HZ, 4.0, 0.0).unwrap();
    ResolvedPropagation {
        k_factor,
        reflection: reflection.then(|| ResolvedReflection {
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

/// A tile of `cols` × `rows` posts centred on (0°, 0°).
fn tile(cols: usize, rows: usize, dlon: f64, dlat: f64, height: impl Fn(f64, f64) -> f64) -> Tile {
    static ID: AtomicU32 = AtomicU32::new(0);
    let dir = std::env::temp_dir().join(format!(
        "iqsim-fit-{}-{}",
        std::process::id(),
        ID.fetch_add(1, Ordering::Relaxed)
    ));
    fs::create_dir_all(&dir).unwrap();
    let spec = GeoTiffSpec::geographic(
        cols,
        rows,
        -0.5 * (cols - 1) as f64 * dlon,
        0.5 * (rows - 1) as f64 * dlat,
        dlon,
        dlat,
        RasterType::Point,
    );
    fs::write(dir.join("t.tif"), geotiff_bytes(&spec, height)).unwrap();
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

fn arr(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn uniform(p0: [f64; 3], u: [f64; 3]) -> Arc<dyn Trajectory> {
    Arc::new(EciMotion::Uniform { p0, u })
}

fn model<'a>(geometry: &'a PathGeometry, rate_hz: u64) -> PathModel<'a> {
    let rate = SampleRate::from_hz(rate_hz).unwrap();
    PathModel {
        satellite: None,
        geometry,
        carrier_uhz: CARRIER,
        offset: OffsetFrequency::from_uhz(OFFSET).unwrap(),
        offset_hz: 400.0,
        offset_uhz: OFFSET,
        target_rate: rate,
        coord: Some(CoordModel {
            rate,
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

fn clock(m: &PathModel<'_>) -> IdealClockMap {
    IdealClockMap::new(ChannelTimebase::new(TruthTime::EPOCH, m.target_rate))
}

/// Samples in `[from, to)` whose full-query topology differs from the previous
/// sample's, with the reason each ray sees (brute force, independent of the grid).
fn transitions(
    m: &PathModel<'_>,
    prop: &Propagation<'_>,
    clock: &dyn ClockMap,
    from: u64,
    to: u64,
) -> Vec<(u64, Option<SplitReason>, Option<SplitReason>)> {
    let at = |n: u64| -> LinkPaths<PathSolution> {
        let t = clock.instant(SampleIndex::new(n)).unwrap();
        prop.solve(m.geometry, m.antennas, CARRIER, BoundarySide::Receive, t)
            .unwrap()
    };
    let mut out = Vec::new();
    let mut prev = at(from);
    for n in from + 1..to {
        let s = at(n);
        if !s.same_topology(&prev) {
            let direct = (s.obstructed() != prev.obstructed()).then_some(SplitReason::LosCrossing);
            let reflected = match (prev.reflection(), s.reflection()) {
                (None, Some(_)) => Some(SplitReason::ReflectionAppears),
                (Some(_), None) => Some(SplitReason::ReflectionDisappears),
                (Some(a), Some(b)) if !a.same_solution(&b) => Some(SplitReason::ReflectionSwitch),
                _ => None,
            };
            out.push((n, direct, reflected));
        }
        prev = s;
    }
    out
}

/// Worst residual over budget at every sample of a fit against the held exact
/// model, and whether the fitted amplitude changes sign. Samples outside the
/// fit's segments must have no exact ray of that kind.
fn check(
    fit: &PathFit,
    m: &PathModel<'_>,
    prop: &Propagation<'_>,
    clock: &dyn ClockMap,
    n0: u64,
    len: u64,
    reflected: bool,
) -> (f64, bool) {
    let mut surveys = Surveys::new(UPDATE_PS).unwrap();
    let mut track = Track::new();
    let (mut worst, mut neg, mut pos) = (0.0_f64, false, false);
    let mut covered = vec![false; len as usize];
    for seg in &fit.segments {
        for j in 0..seg.len {
            let n = n0 + seg.first + j;
            covered[(seg.first + j) as usize] = true;
            let paths = track
                .exact(&mut surveys, m, prop, clock, SampleIndex::new(n))
                .unwrap();
            let e = if reflected {
                paths.reflected.expect("a fitted reflection exists")
            } else {
                paths.direct
            };
            let delay =
                (seg.delay.eval(j).unwrap().to_samples_f64() - e.sample.delay_samples).abs();
            let a = f64::from(seg.amplitude.eval(j));
            let (ra, rp) = gain_residuals(a, seg.phase.eval(j).unwrap(), &e.sample, fit.v_ref);
            let coord = match (seg.coord, e.coord) {
                (Some(c), Some(x)) => (c.at(j).unwrap() - x) as f64 / 4_294_967_296.0,
                _ => 0.0,
            };
            worst = worst
                .max(delay / DELAY_BUDGET_SAMPLES)
                .max(ra)
                .max(rp)
                .max(coord.abs() / DELAY_BUDGET_SAMPLES);
            neg |= a < 0.0;
            pos |= a > 0.0;
        }
    }
    for (j, c) in covered.iter().enumerate() {
        if !c {
            let n = n0 + j as u64;
            let paths = track
                .exact(&mut surveys, m, prop, clock, SampleIndex::new(n))
                .unwrap();
            assert!(
                reflected && paths.reflected.is_none(),
                "sample {n} has no segment"
            );
        }
    }
    (worst, neg && pos)
}

fn fit(
    m: &PathModel<'_>,
    prop: &Propagation<'_>,
    clock: &dyn ClockMap,
    n0: u64,
    len: u64,
) -> LinkFit {
    let mut surveys = Surveys::new(UPDATE_PS).unwrap();
    let mut track = Track::new();
    fit_paths(
        m,
        prop,
        &mut surveys,
        &mut track,
        clock,
        SampleIndex::new(n0),
        len,
    )
    .unwrap()
}

fn reasons(fit: &PathFit, keep: &[SplitReason]) -> Vec<(u64, SplitReason)> {
    fit.splits
        .iter()
        .filter(|s| keep.contains(&s.reason))
        .map(|s| (s.at, s.reason))
        .collect()
}

const TRANSITIONS: [SplitReason; 4] = [
    SplitReason::LosCrossing,
    SplitReason::ReflectionAppears,
    SplitReason::ReflectionDisappears,
    SplitReason::ReflectionSwitch,
];

// A flat strip 2.2 m wide north-south and 222 m east-west, one cell whose four
// symmetric posts are exactly coplanar (more columns would add curvature creases,
// each a facet switch). Gaps supply no reflector, so the bounce, moving north
// across the strip, appears and then disappears in one block.
fn strip() -> (Tile, PathGeometry) {
    let t = tile(2, 2, 0.002, 0.00002, |_, _| 0.0);
    let geometry = PathGeometry {
        tx: uniform([WGS84_A_M + 30.0, -60.0, -3.0], [0.0, 0.0, 500.0]),
        rx: stationary(Ecef::new(WGS84_A_M + 60.0, 60.0, 0.0)),
    };
    (t, geometry)
}

#[test]
fn reflection_appears_and_disappears_within_one_block() {
    let (t, geometry) = strip();
    let m = model(&geometry, 100_000);
    let clock = clock(&m);
    let s = settings(4.0 / 3.0, true);
    let prop = Propagation {
        settings: &s,
        terrain: Some(&t.terrain),
    };
    let len = 1200;
    let truth = transitions(&m, &prop, &clock, 0, len);
    let expected: Vec<(u64, SplitReason)> = truth
        .iter()
        .filter_map(|&(n, _, r)| r.map(|r| (n, r)))
        .collect();
    assert_eq!(
        expected.iter().map(|e| e.1).collect::<Vec<_>>(),
        [
            SplitReason::ReflectionAppears,
            SplitReason::ReflectionDisappears
        ]
    );
    let f = fit(&m, &prop, &clock, 0, len);
    let r = f.reflected.as_ref().unwrap();
    assert_eq!(reasons(r, &TRANSITIONS), expected);
    assert!(reasons(&f.direct, &TRANSITIONS).is_empty());
    let (first, last) = (
        r.segments[0].first,
        r.segments.last().map(|s| s.first + s.len).unwrap(),
    );
    assert_eq!((first, last), (expected[0].0, expected[1].0));
    for o in &f.observations {
        assert_eq!(
            o.reflected_delay_s.is_some(),
            (first..last).contains(&o.first)
        );
        assert!(!(o.first < first && first < o.end || o.first < last && last < o.end));
    }
    assert_eq!(r.v_ref, f.direct.v_ref);
    let (rw, _) = check(r, &m, &prop, &clock, 0, len, true);
    let (dw, _) = check(&f.direct, &m, &prop, &clock, 0, len, false);
    eprintln!(
        "strip: transitions {expected:?}, worst residual/budget reflected {rw:.3e} direct {dw:.3e}"
    );
    assert!(rw <= 1.0 && dw <= 1.0);
}

#[test]
fn a_transition_on_a_block_edge_needs_no_split() {
    let (t, geometry) = strip();
    let m = model(&geometry, 100_000);
    let clock = clock(&m);
    let s = settings(4.0 / 3.0, true);
    let prop = Propagation {
        settings: &s,
        terrain: Some(&t.terrain),
    };
    let h = transitions(&m, &prop, &clock, 0, 1200)[0].0;
    // Ending at the transition: no reflection at all. Starting there: present from 0.
    let before = fit(&m, &prop, &clock, h - 150, 150);
    let r = before.reflected.unwrap();
    assert!(r.segments.is_empty() && reasons(&r, &TRANSITIONS).is_empty());
    let after = fit(&m, &prop, &clock, h, 150);
    let r = after.reflected.unwrap();
    assert_eq!(r.segments[0].first, 0);
    assert!(reasons(&r, &TRANSITIONS).is_empty());
    assert!(check(&r, &m, &prop, &clock, h, 150, true).0 <= 1.0);
    // Straddling it: the split lands on the same absolute sample.
    let mid = fit(&m, &prop, &clock, h - 75, 150).reflected.unwrap();
    assert_eq!(
        reasons(&mid, &TRANSITIONS),
        [(75, SplitReason::ReflectionAppears)]
    );
}

#[test]
fn cached_and_fresh_tracks_give_identical_fits() {
    let (t, geometry) = strip();
    let m = model(&geometry, 100_000);
    let clock = clock(&m);
    let s = settings(4.0 / 3.0, true);
    let prop = Propagation {
        settings: &s,
        terrain: Some(&t.terrain),
    };
    let mut surveys = Surveys::new(UPDATE_PS).unwrap();
    let mut track = Track::new();
    for b in 0..8 {
        let n0 = b * 150;
        let shared = fit_paths(
            &m,
            &prop,
            &mut surveys,
            &mut track,
            &clock,
            SampleIndex::new(n0),
            150,
        )
        .unwrap();
        assert_eq!(shared, fit(&m, &prop, &clock, n0, 150), "block {b}");
        // Old updates are dropped: at most the block's span plus its neighbours.
        assert!(surveys.len() <= 4, "{} cached updates", surveys.len());
    }
    assert_eq!(
        Surveys::new(TERRAIN_UPDATE_PS).unwrap().interval_ps(),
        10_000_000_000
    );
    assert!(Surveys::new(0).is_err());
}

#[test]
fn reflection_switches_valley_walls_while_present() {
    // Walls rise to 30 m at ±111 m from a valley floor at 0°: the shorter bounce
    // moves from the west wall to the east wall as the receiver crosses y = 0.
    let t = tile(3, 2, 0.001, 0.002, |_, lon| {
        if lon.abs() < 0.0001 { 0.0 } else { 30.0 }
    });
    let geometry = PathGeometry {
        tx: stationary(Ecef::new(WGS84_A_M + 100.0, 0.0, -25.0)),
        rx: uniform([WGS84_A_M + 100.0, -3.0, 25.0], [0.0, 1000.0, 0.0]),
    };
    let m = model(&geometry, 100_000);
    let clock = clock(&m);
    let s = settings(4.0 / 3.0, true);
    let prop = Propagation {
        settings: &s,
        terrain: Some(&t.terrain),
    };
    let len = 1000;
    let truth = transitions(&m, &prop, &clock, 0, len);
    let expected: Vec<(u64, SplitReason)> = truth
        .iter()
        .filter_map(|&(n, _, r)| r.map(|r| (n, r)))
        .collect();
    assert_eq!(expected.len(), 1);
    assert_eq!(expected[0].1, SplitReason::ReflectionSwitch);
    let f = fit(&m, &prop, &clock, 0, len);
    let r = f.reflected.as_ref().unwrap();
    assert_eq!(reasons(r, &TRANSITIONS), expected);
    let covered: u64 = r.segments.iter().map(|s| s.len).sum();
    assert_eq!(covered, len);
    let (worst, _) = check(r, &m, &prop, &clock, 0, len, true);
    eprintln!(
        "valley: switch at {}, worst residual/budget {worst:.3e}",
        expected[0].0
    );
    assert!(worst <= 1.0);
}

fn vertical_dipoles() -> LinkAntennas {
    // At (0°, 0°) with identity attitude, antenna z rotated onto ECEF x is vertical.
    let v = Installation {
        pattern: Arc::new(Dipole::short().unwrap()),
        q_body_ant: Quat::from_axis_angle(Vec3::Y, std::f64::consts::FRAC_PI_2),
        ..Installation::isotropic()
    };
    LinkAntennas {
        tx: v.clone(),
        rx: v,
    }
}

#[test]
fn brewster_null_on_the_reflected_ray_is_fitted_through_zero() {
    // ε′ = 4, σ = 0: the TM coefficient is real and crosses zero at the Brewster
    // grazing angle atan(1/2) as the transmitter recedes. Signed amplitude carries
    // it smoothly, so the null makes no split.
    let t = tile(2, 2, 0.002, 0.002, |_, _| 0.0);
    let x = Ecef::from_geodetic(0.001, 0.001, 0.0).x;
    let geometry = PathGeometry {
        tx: uniform([x + 30.0, -115.0, 0.0], [0.0, -1000.0, 0.0]),
        rx: stationary(Ecef::new(x + 60.0, 60.0, 0.0)),
    };
    let antennas = vertical_dipoles();
    let mut m = model(&geometry, 100_000);
    m.antennas = Some(&antennas);
    let clock = clock(&m);
    let s = settings(4.0 / 3.0, true);
    let prop = Propagation {
        settings: &s,
        terrain: Some(&t.terrain),
    };
    let len = 800;
    assert!(transitions(&m, &prop, &clock, 0, len).is_empty());
    let f = fit(&m, &prop, &clock, 0, len);
    let r = f.reflected.as_ref().unwrap();
    assert!(
        r.splits.iter().all(|s| s.reason == SplitReason::Refine),
        "{:?}",
        r.splits
    );
    let (worst, crossed) = check(r, &m, &prop, &clock, 0, len, true);
    // The null is deep: the smallest exact amplitude over the block.
    let mut surveys = Surveys::new(UPDATE_PS).unwrap();
    let mut track = Track::new();
    let (mut lo, mut hi) = (f64::INFINITY, 0.0_f64);
    for n in 0..len {
        let a = track
            .exact(&mut surveys, &m, &prop, &clock, SampleIndex::new(n))
            .unwrap()
            .reflected
            .unwrap()
            .sample
            .amplitude;
        (lo, hi) = (lo.min(a), hi.max(a));
    }
    eprintln!(
        "brewster: reflected amplitude {lo:.3e}..{hi:.3e} V, worst residual/budget {worst:.3e}, {} segments",
        r.segments.len()
    );
    assert!(crossed && worst <= 1.0 && lo < 1e-3 * hi);
}

#[test]
fn los_crossing_with_interpolated_diffraction() {
    // Smooth Earth at k = 1, 64.6 km: the clearance reaches zero near 93.8 m as the
    // transmitter climbs at 2 km/s. Before that the direct ray is obstructed and its
    // loss is interpolated between updates, which cut its fit.
    let geometry = PathGeometry {
        tx: uniform(
            arr(Ecef::from_geodetic(0.0, -0.29, 85.0).vec()),
            arr(Ecef::from_geodetic(0.0, -0.29, 0.0).vec().normalized() * 2000.0),
        ),
        rx: stationary(Ecef::from_geodetic(0.0, 0.29, 70.0)),
    };
    let m = model(&geometry, 100_000);
    let clock = clock(&m);
    let s = settings(1.0, false);
    let prop = Propagation {
        settings: &s,
        terrain: None,
    };
    let len = 1000;
    let truth = transitions(&m, &prop, &clock, 0, len);
    assert_eq!(truth.len(), 1);
    let h = truth[0].0;
    assert_eq!(truth[0].1, Some(SplitReason::LosCrossing));
    let f = fit(&m, &prop, &clock, 0, len);
    assert!(f.reflected.is_none());
    assert_eq!(
        reasons(&f.direct, &TRANSITIONS),
        [(h, SplitReason::LosCrossing)]
    );
    assert!(f.observations.iter().any(|o| o.first == h));
    for o in &f.observations {
        assert_eq!(o.obstructed, o.first < h);
        assert_eq!(o.diffraction_loss_db > 0.0, o.obstructed);
    }
    // Update instants (every 100 samples) before the crossing cut the obstructed fit.
    let updates: Vec<u64> = reasons(&f.direct, &[SplitReason::TerrainUpdate])
        .iter()
        .map(|s| s.0)
        .collect();
    assert_eq!(
        updates,
        (1..=(h - 1) / 100).map(|k| k * 100).collect::<Vec<_>>()
    );
    let (worst, _) = check(&f.direct, &m, &prop, &clock, 0, len, false);
    // Interpolation against full queries at every obstructed sample.
    let mut surveys = Surveys::new(UPDATE_PS).unwrap();
    let mut track = Track::new();
    let mut err_db = 0.0_f64;
    for n in 0..h {
        let n = SampleIndex::new(n);
        let held = track
            .exact(&mut surveys, &m, &prop, &clock, n)
            .unwrap()
            .direct;
        let full = m.exact_paths(&prop, &clock, n).unwrap().direct;
        assert_eq!(held.sample.delay_samples, full.sample.delay_samples);
        assert_eq!(held.sample.phase, full.sample.phase);
        err_db =
            err_db.max((20.0 * libm::log10(held.sample.amplitude / full.sample.amplitude)).abs());
    }
    eprintln!(
        "los: crossing at {h}, interpolation error {err_db:.3e} dB, worst residual/budget {worst:.3e}"
    );
    assert!(worst <= 1.0 && err_db < 0.01);
    // Clear after the crossing: exactly the free-space model.
    let n = SampleIndex::new(h + 10);
    let mut surveys = Surveys::new(UPDATE_PS).unwrap();
    let held = Track::new()
        .exact(&mut surveys, &m, &prop, &clock, n)
        .unwrap()
        .direct;
    assert_eq!(held.sample, m.exact(&clock, n).unwrap());
}

/// A trajectory with declared knots and no actual discontinuity.
#[derive(Debug)]
struct Knotted {
    inner: EciMotion,
    knots: Vec<TruthTime>,
}

impl Trajectory for Knotted {
    fn state(&self, t: AcqInstant) -> Result<State, GeoError> {
        self.inner.state(t)
    }

    fn span(&self) -> Span {
        Span {
            start: None,
            end: None,
        }
    }

    fn knots(&self, from: TruthTime, to: TruthTime) -> Vec<TruthTime> {
        self.knots
            .iter()
            .copied()
            .filter(|&k| from <= k && k <= to)
            .collect()
    }
}

#[test]
fn transmitter_knots_map_through_each_rays_own_delay() {
    // 3 km above a plane, 1 km apart: the reflected ray is 5.08 km longer, 17 samples
    // at 1 MS/s, so one transmitter knot lands on different samples per ray.
    let t = tile(2, 2, 0.002, 0.002, |_, _| 0.0);
    let x = Ecef::from_geodetic(0.001, 0.001, 0.0).x;
    let knot = TruthTime::from_ps(1_000_000_000);
    let geometry = PathGeometry {
        tx: Arc::new(Knotted {
            inner: EciMotion::Uniform {
                p0: [x + 3000.0, -500.0, 0.0],
                u: [0.0, 0.0, 0.0],
            },
            knots: vec![knot],
        }),
        rx: stationary(Ecef::new(x + 3000.0, 500.0, 0.0)),
    };
    let m = model(&geometry, 1_000_000);
    let clock = clock(&m);
    let s = settings(4.0 / 3.0, true);
    let prop = Propagation {
        settings: &s,
        terrain: Some(&t.terrain),
    };
    let paths = prop
        .solve(
            &geometry,
            None,
            CARRIER,
            BoundarySide::Emit,
            AcqInstant::from_truth_time(knot),
        )
        .unwrap();
    let idx = |t: AcqInstant| clock.index_at_or_after(t).unwrap().get();
    let (d, r) = (
        idx(paths.direct.rx.instant),
        idx(paths.reflected.unwrap().rx.instant),
    );
    assert!(r >= d + 16, "{d} {r}");
    let f = fit(&m, &prop, &clock, 0, 2000);
    let knots = |fit: &PathFit| reasons(fit, &[SplitReason::TransmitterKnot]);
    assert_eq!(knots(&f.direct), [(d, SplitReason::TransmitterKnot)]);
    assert_eq!(
        knots(f.reflected.as_ref().unwrap()),
        [(r, SplitReason::TransmitterKnot)]
    );
}

#[test]
fn every_crease_switch_on_curved_ground_is_found() {
    // The same strip as 101 columns: Earth curvature creases constant-height ground,
    // and Earth rotation drifts the bounce west across them, so each crossing is a
    // switch between non-coplanar facets (§26.3). The fit finds every transition
    // the brute-force scan finds, at the same samples.
    let t = tile(101, 2, 0.00002, 0.00002, |_, _| 0.0);
    let (_, geometry) = strip();
    let m = model(&geometry, 100_000);
    let clock = clock(&m);
    let s = settings(4.0 / 3.0, true);
    let prop = Propagation {
        settings: &s,
        terrain: Some(&t.terrain),
    };
    let len = 1200;
    let expected: Vec<(u64, SplitReason)> = transitions(&m, &prop, &clock, 0, len)
        .iter()
        .filter_map(|&(n, _, r)| r.map(|r| (n, r)))
        .collect();
    assert!(
        expected
            .iter()
            .any(|e| e.1 == SplitReason::ReflectionSwitch)
    );
    let r = fit(&m, &prop, &clock, 0, len).reflected.unwrap();
    assert_eq!(reasons(&r, &TRANSITIONS), expected);
    assert!(check(&r, &m, &prop, &clock, 0, len, true).0 <= 1.0);
}

#[test]
fn an_excursion_between_two_updates_is_missed() {
    // The declared detection limit (§26.7): with the default 10 ms grid the strip's
    // 6.6 ms reflection lies wholly between the updates at 0 and 10 ms.
    let (t, geometry) = strip();
    let m = model(&geometry, 100_000);
    let clock = clock(&m);
    let s = settings(4.0 / 3.0, true);
    let prop = Propagation {
        settings: &s,
        terrain: Some(&t.terrain),
    };
    assert_eq!(transitions(&m, &prop, &clock, 0, 1000).len(), 2);
    let mut surveys = Surveys::new(TERRAIN_UPDATE_PS).unwrap();
    let mut track = Track::new();
    let f = fit_paths(
        &m,
        &prop,
        &mut surveys,
        &mut track,
        &clock,
        SampleIndex::ZERO,
        1000,
    )
    .unwrap();
    let r = f.reflected.unwrap();
    assert!(r.segments.is_empty() && r.splits.is_empty());
}

#[test]
#[ignore = "manual geometry timing, no wall-clock assertion"]
fn fit_cost_per_millisecond_of_signal() {
    use std::time::Instant;
    for km in [3_usize, 30, 300] {
        // Flat 1″ (DTED Level 2 spacing) strip, an aircraft at 250 m/s and 5 km.
        let step = 1.0 / 3600.0;
        let t = tile(km * 34 + 2, 12, step, step, |_, _| 0.0);
        let half = 500.0 * km as f64;
        let geometry = PathGeometry {
            tx: uniform([WGS84_A_M + 5000.0, -half, 4.0], [0.0, 250.0, 0.0]),
            rx: stationary(Ecef::new(WGS84_A_M + 5000.0, half, 4.0)),
        };
        let m = model(&geometry, 1_000_000);
        let clock = clock(&m);
        let blocks = 100;
        let start = Instant::now();
        for b in 0..blocks {
            iqsim_runtime::geometry::fit_path(&m, &clock, SampleIndex::new(b * 1000), 1000)
                .unwrap();
        }
        eprintln!(
            "{km} km free space: {:.3} ms CPU per ms of signal",
            start.elapsed().as_secs_f64() * 1000.0 / blocks as f64
        );
        for reflection in [false, true] {
            let s = settings(4.0 / 3.0, reflection);
            let prop = Propagation {
                settings: &s,
                terrain: Some(&t.terrain),
            };
            let mut surveys = Surveys::new(TERRAIN_UPDATE_PS).unwrap();
            let mut track = Track::new();
            let mut present = 0;
            let start = Instant::now();
            for b in 0..blocks {
                let f = fit_paths(
                    &m,
                    &prop,
                    &mut surveys,
                    &mut track,
                    &clock,
                    SampleIndex::new(b * 1000),
                    1000,
                )
                .unwrap();
                present += usize::from(f.reflected.is_some_and(|r| !r.segments.is_empty()));
            }
            eprintln!(
                "{km} km reflection={reflection}: {:.3} ms CPU per ms of signal, reflection in {present}/{blocks} blocks",
                start.elapsed().as_secs_f64() * 1000.0 / blocks as f64
            );
        }
    }
}
