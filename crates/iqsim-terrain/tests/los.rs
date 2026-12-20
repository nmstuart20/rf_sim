//! Line of sight between two phase centres (prompt 23b; contracts §26.1).
//!
//! Every tile is generated with `iqsim_terrain::synth`. Expected clearances are
//! computed here from the analytic terrain, the ray and the bulge, independently of
//! the crate's own evaluation.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};

use iqsim_geo::{Ecef, Geoid, WGS84_A_M, WGS84_F};
use iqsim_terrain::synth::{GeoTiffSpec, RasterType, SampleType, geotiff_bytes};
use iqsim_terrain::{
    Coverage, DEFAULT_CACHE_BYTES, GroundSource, LosParams, Terrain, TerrainError, TileIndex,
    clearance, diffraction_loss,
};

const DEG: f64 = core::f64::consts::PI / 180.0;

fn scratch(tag: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let dir = std::env::temp_dir().join(format!(
        "iqsim-los-{}-{tag}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn no_guard(_: &Path) -> Result<(), String> {
    Ok(())
}

/// Base terrain height and the ridge: a north-south triangle of `peak` metres above
/// the base, centred on 7.3°E, 0.01° half-width, so its knots sit on posts and the
/// bilinear surface reproduces it exactly.
const BASE_M: f64 = 100.0;

fn ridge(peak: f64) -> impl Fn(f64) -> f64 {
    move |lon: f64| BASE_M + peak * (1.0 - (lon - 7.3).abs() / 0.01).max(0.0)
}

/// A 0.6° × 0.3° float GeoTIFF (45.0–45.3°N, 7.0–7.6°E, 0.001° posts) of `f(lon)`,
/// with posts where `void(lat, lon)` holds set to nodata.
fn terrain_with(peak: f64, void: impl Fn(f64, f64) -> bool) -> Terrain {
    let dir = scratch("ridge");
    let mut spec = GeoTiffSpec::geographic(601, 301, 7.0, 45.3, 0.001, 0.001, RasterType::Point);
    spec.sample = SampleType::F64;
    spec.nodata = Some("-9999".to_owned());
    let f = ridge(peak);
    fs::write(
        dir.join("ridge.tif"),
        geotiff_bytes(
            &spec,
            |lat, lon| {
                if void(lat, lon) { -9999.0 } else { f(lon) }
            },
        ),
    )
    .unwrap();
    let idx = TileIndex::scan(&dir, &no_guard).unwrap();
    let sel = idx.select(None, None, &no_guard).unwrap();
    Terrain::new(sel, DEFAULT_CACHE_BYTES, Geoid::Zero)
}

fn terrain(peak: f64) -> Terrain {
    terrain_with(peak, |_, _| false)
}

fn at(lat: f64, lon: f64, h: f64) -> Ecef {
    Ecef::from_geodetic(lat, lon, h)
}

/// WGS84 radii of curvature (M, N), computed here independently of the crate.
fn mn(lat_deg: f64) -> (f64, f64) {
    let e2 = WGS84_F * (2.0 - WGS84_F);
    let s = libm::sin(lat_deg * DEG);
    let w = libm::sqrt(1.0 - e2 * s * s);
    (WGS84_A_M * (1.0 - e2) / (w * w * w), WGS84_A_M / w)
}

const LAT: f64 = 45.15;
const WEST: f64 = 7.05;
const EAST: f64 = 7.55;

fn k(k_factor: f64) -> LosParams {
    LosParams {
        k_factor,
        step_m: None,
    }
}

#[test]
fn a_clear_path_and_a_ridge_that_masks_it() {
    // Flat 100 m terrain, terminals at 150 m, ~39 km east-west: the k = 4/3 bulge at
    // mid-path is ~22 m, so the ray clears by ~28 m.
    let flat = terrain(0.0);
    let (tx, rx) = (at(LAT, WEST, 150.0), at(LAT, EAST, 150.0));
    let c = clearance(Some(&flat), tx, rx, &LosParams::default()).unwrap();
    assert!(c.visible);
    assert!(c.coverage.is_complete());
    assert_eq!(
        c.coverage,
        Coverage::Terrain {
            void: 0,
            outside: 0
        }
    );
    let min = c.min_clearance_m.unwrap();
    assert!(min > 20.0 && min < 35.0, "{min}");
    // The minimum is at mid-path, where the bulge is largest.
    let mid = c.profile.samples[c.min_index.unwrap()].lon_deg;
    assert!((mid - 7.3).abs() < 0.01, "{mid}");
    assert!((c.tx_above_ground_m - 50.0).abs() < 1e-6);
    assert!((c.rx_above_ground_m - 50.0).abs() < 1e-6);

    // A 100 m ridge at 7.3°E masks it.
    let t = terrain(100.0);
    let c = clearance(Some(&t), tx, rx, &LosParams::default()).unwrap();
    assert!(!c.visible);
    let p = &c.profile;
    // Default step: the 0.001° longitude spacing at the tile's centre latitude.
    let (m, n) = mn(LAT);
    assert!((p.step_m - 0.001 * DEG * n * libm::cos(45.15 * DEG)).abs() < 0.5);
    // R_α of an east-west path is N at its latitude (to the midpoint azimuth's ~10⁻⁵).
    assert!(
        (p.earth_radius_m / n - 1.0).abs() < 1e-5,
        "{}",
        p.earth_radius_m
    );
    assert!(p.earth_radius_m > m);
    assert_eq!(p.effective_radius_m, p.k_factor * p.earth_radius_m);
    // Every interior clearance against the analytic terrain, ray and bulge.
    let f = ridge(100.0);
    let total = p.length_m();
    let ae = (4.0 / 3.0) * n;
    let mut worst = 0.0f64;
    let mut expected_min = f64::INFINITY;
    for s in &p.samples[1..p.samples.len() - 1] {
        let d = s.distance_m;
        let ray = (150.0 * (total - d) + 150.0 * d) / total;
        let expect = ray - f(s.lon_deg) - d * (total - d) / (2.0 * ae);
        worst = worst.max((s.clearance_m.unwrap() - expect).abs());
        expected_min = expected_min.min(expect);
        assert!((s.height_m - f(s.lon_deg)).abs() < 1e-6);
        assert!(matches!(s.source, GroundSource::Terrain { tile: 0 }));
    }
    assert!(worst < 2e-4, "worst clearance error {worst} m");
    assert!((c.min_clearance_m.unwrap() - expected_min).abs() < 2e-4);
    // Near the ridge top: about 150 − 200 − 22 = −72 m. The nearest sample may sit up
    // to half a step (~40 m) from the peak, where the ridge is up to ~5 m lower.
    assert!(c.min_clearance_m.unwrap() < -60.0);
    assert!(c.min_clearance_m.unwrap() > -73.0);
    // The path length matches an independent spherical estimate at N within 0.1 %.
    let approx = n * libm::cos(LAT * DEG) * (EAST - WEST) * DEG;
    assert!((total / approx - 1.0).abs() < 1e-3, "{total} vs {approx}");
}

#[test]
fn a_raised_endpoint_restores_visibility() {
    let t = terrain(100.0);
    let tx = at(LAT, WEST, 150.0);
    // The ray at the ridge needs (150 + h)/2 − ~22 m > 200 m, so h > ~294 m.
    let low = clearance(Some(&t), tx, at(LAT, EAST, 280.0), &LosParams::default()).unwrap();
    assert!(!low.visible);
    let high = clearance(Some(&t), tx, at(LAT, EAST, 320.0), &LosParams::default()).unwrap();
    assert!(high.visible, "{:?}", high.min_clearance_m);
    assert!((high.rx_above_ground_m - 220.0).abs() < 1e-6);
}

#[test]
fn diffraction_keeps_the_direct_ray_across_the_ridge() {
    let t = terrain(100.0);
    let tx = at(LAT, WEST, 150.0);
    for (height, blocked) in [(280.0, true), (320.0, false)] {
        let rx = at(LAT, EAST, height);
        for (a, b) in [(tx, rx), (rx, tx)] {
            let c = clearance(Some(&t), a, b, &LosParams::default()).unwrap();
            let result = diffraction_loss(&c.profile, 1090e6).unwrap();
            assert_eq!(result.obstructed, blocked);
            assert_eq!(result.obstructed, !c.visible);
            assert!(result.voltage_factor > 0.0);
            assert_eq!(result.voltage_factor == 1.0, c.visible);
            assert_eq!(result, diffraction_loss(&c.profile, 1090e6).unwrap());
        }
    }
}

#[test]
fn grazing_counts_as_clear() {
    let t = terrain(100.0);
    let base = clearance(
        Some(&t),
        at(LAT, WEST, 150.0),
        at(LAT, EAST, 150.0),
        &LosParams::default(),
    )
    .unwrap();
    let (i, c0) = (base.min_index.unwrap(), base.min_clearance_m.unwrap());
    // Raising both terminals by δ raises every clearance by δ: put the minimum ±1 cm
    // either side of grazing.
    for (offset, visible) in [(0.01, true), (-0.01, false)] {
        let h = 150.0 - c0 + offset;
        let c = clearance(
            Some(&t),
            at(LAT, WEST, h),
            at(LAT, EAST, h),
            &LosParams::default(),
        )
        .unwrap();
        assert_eq!(c.min_index, Some(i));
        assert!((c.min_clearance_m.unwrap() - offset).abs() < 1e-6);
        assert_eq!(c.visible, visible, "offset {offset}");
    }
}

#[test]
fn the_smooth_earth_horizon_moves_with_k() {
    // No terrain: the ellipsoid. North-south, so R_α = M at the midpoint. Two
    // terminals at h₁ and h₂ see each other exactly when
    // D ≤ √(2aₑh₁) + √(2aₑh₂).
    let (h1, h2) = (100.0, 50.0);
    for k_factor in [4.0 / 3.0, 1.0, 2.0] {
        let probe = clearance(None, at(45.0, 7.0, h1), at(45.3, 7.0, h2), &k(k_factor)).unwrap();
        let mid_lat = 45.0 + 0.5 * 0.3;
        let ae = k_factor * mn(mid_lat).0;
        let horizon = libm::sqrt(2.0 * ae * h1) + libm::sqrt(2.0 * ae * h2);
        // Place the receiver at 0.99 and 1.01 of the horizon distance along the
        // meridian (angle ≈ D / M).
        for (frac, visible) in [(0.99, true), (1.01, false)] {
            let dlat = frac * horizon / mn(45.0 + 0.5 * frac * horizon / 111_000.0).0 / DEG;
            let c = clearance(
                None,
                at(45.0, 7.0, h1),
                at(45.0 + dlat, 7.0, h2),
                &k(k_factor),
            )
            .unwrap();
            let d = c.profile.length_m();
            assert!((d / horizon - frac).abs() < 2e-3, "{d} vs {horizon}");
            assert_eq!(c.visible, visible, "k {k_factor}, {frac} of the horizon");
            assert_eq!(c.coverage, Coverage::SmoothEarth);
            assert!(
                c.profile
                    .samples
                    .iter()
                    .all(|s| s.source == GroundSource::SmoothEarth && s.height_m == 0.0)
            );
            // Smooth-Earth default step.
            assert_eq!(c.profile.step_m, 100.0);
        }
        assert_eq!(probe.coverage, Coverage::SmoothEarth);
    }
    // The k = 4/3 horizon (~70 km for these heights) is beyond the k = 1 horizon
    // (~61 km): at 65 km one sees the other only with k = 4/3.
    let rx = at(45.0 + 65_000.0 / mn(45.3).0 / DEG, 7.0, h2);
    let tx = at(45.0, 7.0, h1);
    assert!(clearance(None, tx, rx, &k(4.0 / 3.0)).unwrap().visible);
    assert!(!clearance(None, tx, rx, &k(1.0)).unwrap().visible);
}

#[test]
fn k_equal_one_matches_the_straight_ecef_line() {
    // Without refraction the effective Earth is the real one: the lowest ellipsoid
    // height of the straight ECEF segment (found independently by dense sampling and
    // the geodetic inverse) equals the minimum clearance. Applying the bulge twice
    // would be off by ~D²/(8R) ≈ 20 m here.
    let tx = at(45.0, 7.0, 200.0);
    let rx = at(45.1, 7.4, 200.0);
    let c = clearance(None, tx, rx, &k(1.0)).unwrap();
    let (a, b) = (tx.vec(), rx.vec());
    let mut lowest = f64::INFINITY;
    let n = 20_000;
    for i in 1..n {
        let f = i as f64 / n as f64;
        let p = Ecef::new(
            a.x + (b.x - a.x) * f,
            a.y + (b.y - a.y) * f,
            a.z + (b.z - a.z) * f,
        );
        lowest = lowest.min(p.to_geodetic().unwrap().h_m);
    }
    let min = c.min_clearance_m.unwrap();
    assert!(
        (min - lowest).abs() < 0.01,
        "clearance {min} m vs line {lowest} m"
    );
    // The minimum is interior: ~200 m less a bulge of ~D²/(8R) ≈ 21 m.
    assert!(min > 170.0 && min < 190.0, "{min}");
}

#[test]
fn short_and_vertical_links_have_no_interior_sample() {
    let t = terrain(100.0);
    // One point vertically above the other.
    let c = clearance(
        Some(&t),
        at(LAT, 7.3, 205.0),
        at(LAT, 7.3, 9000.0),
        &LosParams::default(),
    )
    .unwrap();
    assert!(c.visible);
    assert_eq!((c.min_clearance_m, c.min_index), (None, None));
    assert_eq!(c.profile.samples.len(), 2);
    assert!((c.tx_above_ground_m - 5.0).abs() < 1e-6);
    // Two points 30 m apart with a 100 m step.
    let lon2 = 7.2 + 30.0 / (mn(LAT).1 * libm::cos(LAT * DEG) * DEG);
    let p = LosParams {
        step_m: Some(100.0),
        ..LosParams::default()
    };
    let c = clearance(Some(&t), at(LAT, 7.2, 110.0), at(LAT, lon2, 110.0), &p).unwrap();
    assert!(c.visible && c.min_clearance_m.is_none());
    assert_eq!(c.profile.samples.len(), 2);
    assert!((c.profile.length_m() - 30.0).abs() < 1e-3);
    // Coincident phase centres.
    let x = at(LAT, 7.2, 120.0);
    let c = clearance(Some(&t), x, x, &LosParams::default()).unwrap();
    assert!(c.visible && c.profile.length_m() == 0.0);
    // Nearly vertical link with sub-micrometre horizontal offset (0 < θ < 10⁻¹² rad)
    // and an explicit fine step smaller than θ·R_max: must stay two-sample with no NaN.
    let tiny = LosParams {
        step_m: Some(1.0e-6),
        ..LosParams::default()
    };
    let c = clearance(
        Some(&t),
        at(LAT, 7.2, 120.0),
        at(LAT + 3.0e-11, 7.2, 220.0),
        &tiny,
    )
    .unwrap();
    assert!(c.visible);
    assert_eq!((c.min_clearance_m, c.min_index), (None, None));
    assert_eq!(c.profile.samples.len(), 2);
    let d = diffraction_loss(&c.profile, 1.09e9).unwrap();
    assert!(!d.obstructed && d.raw_loss_db == 0.0 && d.voltage_factor == 1.0);
}

#[test]
fn gaps_fall_back_to_the_smooth_earth_and_are_counted() {
    // Void posts over 7.40–7.45°E, and a path that leaves the tile at 7.6°E.
    let t = terrain_with(0.0, |_, lon| (7.4..=7.45).contains(&lon));
    let c = clearance(
        Some(&t),
        at(LAT, 7.35, 150.0),
        at(LAT, 7.75, 150.0),
        &LosParams::default(),
    )
    .unwrap();
    let Coverage::Terrain { void, outside } = c.coverage else {
        panic!("{:?}", c.coverage);
    };
    assert!(void > 0 && outside > 0, "{void} void, {outside} outside");
    assert!(!c.coverage.is_complete());
    let count = |g: GroundSource| c.profile.samples.iter().filter(|s| s.source == g).count();
    assert_eq!(count(GroundSource::Void), void);
    assert_eq!(count(GroundSource::Outside), outside);
    for s in &c.profile.samples {
        if s.source.is_smooth_earth() {
            assert_eq!(s.height_m, 0.0);
            assert!(s.lon_deg > 7.39);
        } else {
            assert_eq!(s.height_m, BASE_M);
        }
    }
    // The receiver end is outside the tile, so its ground is the ellipsoid.
    assert!((c.rx_above_ground_m - 150.0).abs() < 1e-6);

    // Filling (not skipping) keeps the Earth's curvature: two low terminals 60 km
    // apart, almost all of it beyond the tile, are below each other's horizon.
    let c = clearance(
        Some(&t),
        at(LAT, 7.55, 110.0),
        at(LAT, 8.35, 20.0),
        &LosParams::default(),
    )
    .unwrap();
    assert!(!c.visible);
    assert!(matches!(c.coverage, Coverage::Terrain { outside, .. } if outside > 0));
    // A missing configuration is a different status from uncovered samples.
    let c = clearance(
        None,
        at(LAT, 7.55, 110.0),
        at(LAT, 7.56, 110.0),
        &LosParams::default(),
    )
    .unwrap();
    assert_eq!(c.coverage, Coverage::SmoothEarth);
}

#[test]
fn results_are_deterministic_and_reciprocal() {
    let t = terrain(60.0);
    let (a, b) = (at(LAT, WEST, 140.0), at(45.2, EAST, 175.0));
    let p = LosParams::default();
    let ab = clearance(Some(&t), a, b, &p).unwrap();
    assert_eq!(clearance(Some(&t), a, b, &p).unwrap(), ab);
    let ba = clearance(Some(&t), b, a, &p).unwrap();
    assert_eq!(ab.visible, ba.visible);
    assert_eq!(
        ab.min_clearance_m.map(f64::to_bits),
        ba.min_clearance_m.map(f64::to_bits)
    );
    let n = ab.profile.samples.len();
    assert_eq!(ba.profile.samples.len(), n);
    assert_eq!(ba.min_index, ab.min_index.map(|i| n - 1 - i));
    assert_eq!(ab.profile.tx_height_m, ba.profile.rx_height_m);
    assert_eq!(ab.tx_above_ground_m, ba.rx_above_ground_m);
    assert_eq!(ab.profile.effective_radius_m, ba.profile.effective_radius_m);
    for (x, y) in ab
        .profile
        .samples
        .iter()
        .zip(ba.profile.samples.iter().rev())
    {
        assert_eq!(x.clearance_m, y.clearance_m);
        assert_eq!(x.height_m, y.height_m);
        assert_eq!((x.lat_deg, x.lon_deg), (y.lat_deg, y.lon_deg));
        assert!((x.distance_m - (ab.profile.length_m() - y.distance_m)).abs() < 1e-6);
    }
    // Distances run from 0 to D, strictly increasing, in the caller's order.
    for c in [&ab, &ba] {
        let s = &c.profile.samples;
        assert_eq!(s[0].distance_m, 0.0);
        assert!(s.windows(2).all(|w| w[1].distance_m > w[0].distance_m));
        assert!(s[0].clearance_m.is_none() && s[n - 1].clearance_m.is_none());
    }
}

#[test]
fn invalid_queries_are_refused() {
    let t = terrain(0.0);
    let (a, b) = (at(LAT, WEST, 150.0), at(LAT, EAST, 150.0));
    for k_factor in [0.0, -4.0 / 3.0, f64::NAN, f64::INFINITY] {
        let e = clearance(Some(&t), a, b, &k(k_factor)).unwrap_err();
        assert!(matches!(e, TerrainError::Query(_)), "{e}");
        assert!(e.to_string().contains("refraction factor"), "{e}");
    }
    let e = clearance(
        Some(&t),
        a,
        b,
        &LosParams {
            step_m: Some(-1.0),
            ..LosParams::default()
        },
    )
    .unwrap_err();
    assert!(matches!(e, TerrainError::Query(_)), "{e}");
    // A phase centre at the Earth's centre has no geodetic position.
    let e = clearance(Some(&t), Ecef::new(0.0, 0.0, 0.0), b, &LosParams::default()).unwrap_err();
    assert!(matches!(e, TerrainError::Query(_)), "{e}");
    // Nearly antipodal endpoints.
    let e = clearance(
        None,
        at(10.0, 20.0, 0.0),
        at(-10.0, -160.0, 0.0),
        &LosParams::default(),
    )
    .unwrap_err();
    assert!(e.to_string().contains("antipodal"), "{e}");
}
