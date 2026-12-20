//! Specular geometry over synthetic GeoTIFFs and the smooth Earth (§26.3).
use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};

use iqsim_geo::{Ecef, Geoid, Vec3, WGS84_A_M};
use iqsim_terrain::synth::{GeoTiffSpec, RasterType, SampleType, geotiff_bytes};
use iqsim_terrain::{
    LosParams, Reflector, SpecularPath, Surface, Terrain, TerrainError, TileIndex, clearance,
    specular_path,
};

struct Fixture {
    dir: PathBuf,
    terrain: Terrain,
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

fn fixture(cols: usize, step: f64, value: impl Fn(f64, f64) -> f64) -> Fixture {
    static ID: AtomicU32 = AtomicU32::new(0);
    let dir = std::env::temp_dir().join(format!(
        "iqsim-specular-{}-{}",
        std::process::id(),
        ID.fetch_add(1, Ordering::Relaxed)
    ));
    fs::create_dir_all(&dir).unwrap();
    let mut spec = GeoTiffSpec::geographic(
        cols,
        2,
        -0.5 * (cols - 1) as f64 * step,
        step,
        step,
        2.0 * step,
        RasterType::Point,
    );
    spec.sample = SampleType::F32;
    spec.nodata = Some("-9999".into());
    fs::write(dir.join("surface.tif"), geotiff_bytes(&spec, value)).unwrap();
    let index = TileIndex::scan(&dir, &|_| Ok(())).unwrap();
    let tiles = index.select(None, None, &|_| Ok(())).unwrap();
    Fixture {
        dir,
        terrain: Terrain::new(tiles, 1024, Geoid::Zero),
    }
}

fn solve(f: &Fixture, a: Ecef, b: Ecef) -> SpecularPath {
    specular_path(Some(&f.terrain), a, b, &LosParams::default())
        .unwrap()
        .expect("visible bounce")
}

fn check_rays(path: SpecularPath, a: Ecef, b: Ecef) {
    let n = path.normal;
    let i = path.incident;
    let r = path.reflected;
    for v in [n, i, r] {
        assert!((v.norm() - 1.0).abs() < 1e-14);
    }
    assert!(i.dot(n) < 0.0 && r.dot(n) > 0.0);
    assert!((i.dot(n) + r.dot(n)).abs() < 1e-9);
    assert!(n.cross(i - r).norm() < 1e-9);
    assert!((a.vec() + i * path.tx_leg_m).distance(path.point.vec()) < 1e-7);
    assert!((path.point.vec() + r * path.rx_leg_m).distance(b.vec()) < 1e-7);
}

#[test]
fn unequal_heights_against_mirror_source_and_motion_across_diagonal() {
    // All four posts have exactly the same ECEF x by symmetry. The plane
    // really is flat, even though the input coordinates are geodetic.
    let f = fixture(2, 0.002, |_, _| 0.0);
    let x = Ecef::from_geodetic(0.002, 0.001, 0.0).x;
    let a = Ecef::new(x + 30.0, -60.0, 0.0);
    let mut previous: Option<SpecularPath> = None;
    let mut crossed = false;
    for y in [60.0, 90.0, 120.0, 150.0] {
        let b = Ecef::new(x + 60.0, y, 0.0);
        let path = solve(&f, a, b);
        let hit_y = -60.0 + (y + 60.0) / 3.0;
        let distance = libm::hypot(90.0, y + 60.0);
        let miss = path.point.distance(Ecef::new(x, hit_y, 0.0));
        let error = (path.length_m() - distance).abs();
        eprintln!("RX y={y} m, bounce error {miss:e} m, length error {error:e} m");
        assert!(miss < 1e-8 && error < 1e-8);
        assert_eq!(path.normal, Vec3::X);
        assert!((path.tx_leg_m - distance / 3.0).abs() < 1e-8);
        check_rays(path, a, b);
        if let Some(last) = previous {
            crossed |= last.reflector != path.reflector;
            assert!(path.same_solution(&last));
        }
        previous = Some(path);
        let reverse = solve(&f, b, a);
        assert_eq!(reverse.point, path.point);
        assert_eq!(reverse.reflector, path.reflector);
        assert_eq!(reverse.incident, -path.reflected);
        assert_eq!(reverse.reflected, -path.incident);
        assert_eq!(reverse.tx_leg_m, path.rx_leg_m);
        assert_eq!(reverse.rx_leg_m, path.tx_leg_m);
    }
    assert!(crossed);
}

#[test]
fn north_slope_deflects_the_bounce_off_the_baseline() {
    // The two east-west post pairs define one plane rising to the north.
    let f = fixture(2, 0.001, |lat, _| if lat > 0.0 { 40.0 } else { 0.0 });
    let north = Ecef::from_geodetic(0.001, 0.0005, 40.0);
    let south = Ecef::from_geodetic(-0.001, 0.0005, 0.0);
    let slope = (north.x - south.x) / (north.z - south.z);
    let normal = Vec3::new(1.0, 0.0, -slope).normalized();
    let expected = Vec3::new(north.x - slope * north.z, 10.0, 0.0);
    let a = Ecef::from_vec(expected + normal * 50.0 - Vec3::Y * 40.0);
    let b = Ecef::from_vec(expected + normal * 50.0 + Vec3::Y * 40.0);
    let path = solve(&f, a, b);
    assert!(path.point.vec().distance(expected) < 1e-8);
    assert!(path.normal.distance(normal) < 1e-12);
    assert!((path.length_m() - libm::hypot(100.0, 80.0)).abs() < 1e-8);
    assert!((path.point.z - a.z).abs() > 8.0);
    check_rays(path, a, b);
}

#[test]
fn convex_crease_does_not_make_an_edge_reflector() {
    // Equal geodetic heights on a curved Earth give two slightly different
    // facet normals. Each plane's image hits just beyond that face.
    let flat = fixture(3, 0.0002, |_, _| 0.0);
    let a = Ecef::new(WGS84_A_M + 20.0, -100.0, 5.0);
    let b = Ecef::new(WGS84_A_M + 60.0, 300.0, 5.0);
    assert_eq!(
        specular_path(Some(&flat.terrain), a, b, &LosParams::default()).unwrap(),
        None
    );
}

#[test]
fn ridge_on_either_leg_removes_an_otherwise_visible_bounce() {
    let step = 0.0002;
    let surface = |ridge: f64| {
        fixture(33, step, |_, lon| {
            if (lon / step - ridge).abs() < 0.1 {
                16.0
            } else {
                0.0
            }
        })
    };
    let a = Ecef::new(WGS84_A_M + 20.0, -95.0, 5.0);
    let b = Ecef::new(WGS84_A_M + 60.0, 305.0, 5.0);
    let params = LosParams {
        step_m: Some(2.0),
        ..LosParams::default()
    };
    let flat = surface(100.0);
    let bounce = specular_path(Some(&flat.terrain), a, b, &params)
        .unwrap()
        .unwrap()
        .point;
    for ridge in [-2.0, 2.0] {
        let f = surface(ridge);
        let t = Some(&f.terrain);
        assert!(clearance(t, a, b, &params).unwrap().visible);
        assert_eq!(
            clearance(t, a, bounce, &params).unwrap().visible,
            ridge > 0.0
        );
        assert_eq!(
            clearance(t, bounce, b, &params).unwrap().visible,
            ridge < 0.0
        );
        assert_eq!(specular_path(t, a, b, &params).unwrap(), None);
    }
}

#[test]
fn two_valley_walls_compete_and_the_winner_switches_without_history() {
    let valley = |omit: f64| {
        fixture(3, 0.001, |_, lon| {
            if lon.abs() < 0.0001 {
                0.0
            } else if lon * omit > 0.0 {
                -9999.0
            } else {
                30.0
            }
        })
    };
    let both = valley(0.0);
    let west = valley(1.0);
    let east = valley(-1.0);
    let a = Ecef::new(WGS84_A_M + 100.0, 0.0, -25.0);
    let at = |y| Ecef::new(WGS84_A_M + 100.0, y, 25.0);
    let first = solve(&both, a, at(-5.0));
    let last = solve(&both, a, at(5.0));
    assert!(!first.same_solution(&last));
    assert!(first.point.y < -20.0 && last.point.y > 20.0);
    for y in [5.0, -5.0, 0.0, -5.0, 5.0] {
        let b = at(y);
        let left = solve(&west, a, b);
        let right = solve(&east, a, b);
        let chosen = solve(&both, a, b);
        if y == 0.0 {
            assert_eq!(left.length_m(), right.length_m());
            assert_eq!(chosen, left);
        } else if y < 0.0 {
            assert!(left.length_m() < right.length_m());
            assert_eq!(chosen, left);
            assert_eq!(chosen, first);
        } else {
            assert!(left.length_m() > right.length_m());
            assert_eq!(chosen, right);
            assert_eq!(chosen, last);
        }
    }
}

#[test]
fn smooth_earth_projection_horizon_and_unequal_heights() {
    let solve = |a, b| specular_path(None, a, b, &LosParams::default()).unwrap();
    let a = Ecef::from_geodetic(0.0, -0.1, 100.0);
    let b = Ecef::from_geodetic(0.0, 0.1, 100.0);
    let path = solve(a, b).unwrap();
    assert_eq!(path.reflector, Reflector::SmoothEarth);
    assert!(path.point.distance(Ecef::new(WGS84_A_M, 0.0, 0.0)) < 1e-8);
    check_rays(path, a, b);
    assert_eq!(solve(a, Ecef::from_geodetic(0.0, 2.0, 100.0)), None);
    assert_eq!(solve(a, Ecef::from_geodetic(0.0, 0.0, 0.0)), None);
    let a = Ecef::from_geodetic(48.0, 179.99, 15.0);
    for b in [a, Ecef::from_geodetic(48.1, -179.9, 1500.0)] {
        let hit = solve(a, b).unwrap();
        assert!(hit.point.to_geodetic().unwrap().h_m.abs() < 1e-8);
        assert!(hit.same_solution(&path));
        check_rays(hit, a, b);
        assert_eq!(hit.point, solve(b, a).unwrap().point);
    }
}

#[test]
fn smooth_earth_recovers_constructed_rays_at_oblique_incidence() {
    // Construct terminals outwards from known points. Use geodetic up
    // and east, with opposite tangential and equal normal components.
    let params = LosParams::default();
    for lat in [-75.0_f64, -31.0, 0.0, 45.0, 89.0] {
        let (s, c) = libm::sincos(lat.to_radians());
        let normal = Vec3::new(c, 0.0, s);
        let p = Ecef::from_geodetic(lat, 0.0, 0.0);
        for (d1, d2) in [(1.0, 10.0), (15.0, 100_000.0), (2000.0, 30_000.0)] {
            let a = Ecef::from_vec(p.vec() + (normal * 0.6 - Vec3::Y * 0.8) * d1);
            let b = Ecef::from_vec(p.vec() + (normal * 0.6 + Vec3::Y * 0.8) * d2);
            let path = specular_path(None, a, b, &params).unwrap().unwrap();
            assert!(path.point.distance(p) < 1e-6, "{lat} {d1} {d2} {path:?}");
            assert!((path.length_m() - (d1 + d2)).abs() < 1e-7);
        }
    }
}

#[test]
fn gaps_do_not_reflect_and_errors_are_not_absence() {
    let a = Ecef::new(WGS84_A_M + 10.0, 0.0, 0.0);
    let params = LosParams::default();
    let f = fixture(2, 0.001, |_, _| -9999.0);
    assert_eq!(
        specular_path(Some(&f.terrain), a, a, &params).unwrap(),
        None
    );
    let f = fixture(2, 0.001, |_, _| 0.0);
    let outside = Ecef::from_geodetic(1.0, 0.0, 10.0);
    assert_eq!(
        specular_path(Some(&f.terrain), outside, outside, &params).unwrap(),
        None
    );
    for (b, k_factor) in [(Ecef::default(), 1.0), (a, f64::NAN)] {
        assert!(matches!(
            specular_path(None, a, b, &LosParams { k_factor, ..params }),
            Err(TerrainError::Query(_))
        ));
    }
    fs::write(f.dir.join("surface.tif"), b"changed").unwrap();
    assert!(matches!(
        specular_path(Some(&f.terrain), a, a, &params),
        Err(TerrainError::Verify(_))
    ));
}

#[test]
fn a_held_surface_reproduces_the_search_and_extends_its_plane() {
    // Prompt 23h (§26.7): re-solving the selected reflector gives the search's
    // result bit for bit, in either endpoint order. Unbounded, the plane extends
    // past the triangle; bounded, the triangle limits it like the search.
    let f = fixture(2, 0.002, |_, _| 0.0);
    let x = Ecef::from_geodetic(0.002, 0.001, 0.0).x;
    let a = Ecef::new(x + 30.0, -60.0, 0.0);
    for y in [60.0, 90.0, 150.0] {
        let b = Ecef::new(x + 60.0, y, 0.0);
        let path = solve(&f, a, b);
        let surface = Surface::new(Some(&f.terrain), path.reflector).unwrap();
        assert_eq!(surface.reflector(), path.reflector);
        for bounded in [true, false] {
            assert_eq!(surface.reflect(a, b, bounded).unwrap(), Some(path));
            let back = surface.reflect(b, a, bounded).unwrap().unwrap();
            assert_eq!((back.point, back.tx_leg_m), (path.point, path.rx_leg_m));
        }
    }
    let path = solve(&f, a, Ecef::new(x + 60.0, 60.0, 0.0));
    let surface = Surface::new(Some(&f.terrain), path.reflector).unwrap();
    // Far beyond the 222 m tile: no triangle contains the bounce, the plane does.
    let (far_a, far_b) = (
        Ecef::new(x + 30.0, 900.0, 0.0),
        Ecef::new(x + 60.0, 1020.0, 0.0),
    );
    assert_eq!(surface.reflect(far_a, far_b, true).unwrap(), None);
    let far = surface.reflect(far_a, far_b, false).unwrap().unwrap();
    check_rays(far, far_a, far_b);
    assert!(far.point.distance(Ecef::new(x, 940.0, 0.0)) < 1e-8);
    // An endpoint behind the plane has no front-facing solution either way.
    assert_eq!(
        surface
            .reflect(Ecef::new(x - 5.0, 0.0, 0.0), far_b, false)
            .unwrap(),
        None
    );
    // The ellipsoid needs no terrain; a facet does.
    let (ea, eb) = (
        Ecef::from_geodetic(0.0, -0.1, 100.0),
        Ecef::from_geodetic(0.0, 0.1, 100.0),
    );
    let smooth = specular_path(None, ea, eb, &LosParams::default())
        .unwrap()
        .unwrap();
    let ellipsoid = Surface::new(None, Reflector::SmoothEarth).unwrap();
    assert_eq!(ellipsoid.reflect(ea, eb, true).unwrap(), Some(smooth));
    assert!(matches!(
        Surface::new(None, path.reflector),
        Err(TerrainError::Query(_))
    ));
    let missing = Reflector::Facet {
        tile: 7,
        row: 0,
        col: 0,
        northwest: false,
    };
    assert!(matches!(
        Surface::new(Some(&f.terrain), missing),
        Err(TerrainError::Query(_))
    ));
}

#[test]
fn smooth_earth_low_height_terminal_converges_without_numerical_error() {
    let params = LosParams::default();
    for (lat_b, hb) in [(0.5, 10_000.0), (5.0, 500_000.0), (20.0, 35_786_000.0)] {
        let b = Ecef::from_geodetic(lat_b, 0.0, hb);
        for ha in [2.0e-7, 1.0e-5, 1.0e-3, 5.0e-2] {
            let a = Ecef::from_geodetic(0.0, 0.0, ha);
            let ab = specular_path(None, a, b, &params)
                .unwrap()
                .expect("visible smooth-Earth bounce");
            let ba = specular_path(None, b, a, &params)
                .unwrap()
                .expect("reciprocal smooth-Earth bounce");
            assert!(ab.tx_leg_m < 1.0, "{lat_b} {hb} {ha}: {}", ab.tx_leg_m);
            assert_eq!((ab.point, ab.tx_leg_m), (ba.point, ba.rx_leg_m));
            check_rays(ab, a, b);
        }
    }
}

#[test]
fn steep_midlatitude_cliff_and_polar_caps_do_not_invert_corridor() {
    static ID: AtomicU32 = AtomicU32::new(1000);
    let make = |west: f64,
                north: f64,
                cols: usize,
                rows: usize,
                dx: f64,
                dy: f64,
                f: &dyn Fn(f64, f64) -> f64| {
        let dir = std::env::temp_dir().join(format!(
            "iqsim-specular-review-{}-{}",
            std::process::id(),
            ID.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let mut spec = GeoTiffSpec::geographic(cols, rows, west, north, dx, dy, RasterType::Point);
        spec.sample = SampleType::F32;
        fs::write(dir.join("surface.tif"), geotiff_bytes(&spec, f)).unwrap();
        let index = TileIndex::scan(&dir, &|_| Ok(())).unwrap();
        let tiles = index.select(None, None, &|_| Ok(())).unwrap();
        Fixture {
            dir,
            terrain: Terrain::new(tiles, 1024, Geoid::Zero),
        }
    };

    // 45°N fine GeoTIFF (~1.1 m posts) with a 350 m north-facing cliff inside the
    // 9×9 search corridor beside a flat reflecting terrace.
    let cliff = make(-2.0e-5, 45.00004, 5, 5, 1.0e-5, 1.0e-5, &|lat, lon| {
        if lon > 0.5e-5 && lat <= 45.00001 {
            350.0
        } else {
            0.0
        }
    });
    let a = Ecef::from_geodetic(45.000022, -1.6e-5, 0.2);
    let b = Ecef::from_geodetic(45.000028, -1.4e-5, 0.2);
    let hit = solve(&cliff, a, b);
    check_rays(hit, a, b);

    // North and South Pole tiles whose pole row has unequal column elevations.
    let north_pole = make(0.0, 90.0, 4, 3, 10.0, 0.01, &|lat, lon| {
        if lat >= 89.999 { lon * 0.001 } else { 0.0 }
    });
    let na = Ecef::from_geodetic(89.992, 4.0, 5.0);
    let nb = Ecef::from_geodetic(89.998, 6.0, 5.0);
    let nhit = solve(&north_pole, na, nb);
    check_rays(nhit, na, nb);
    assert!(matches!(
        Surface::new(
            Some(&north_pole.terrain),
            Reflector::Facet {
                tile: 0,
                row: 1,
                col: 0,
                northwest: true,
            }
        ),
        Err(TerrainError::Query(_))
    ));

    let south_pole = make(0.0, -89.98, 4, 3, 10.0, 0.01, &|lat, lon| {
        if lat <= -89.999 { lon * 0.001 } else { 0.0 }
    });
    let sa = Ecef::from_geodetic(-89.998, 4.0, 5.0);
    let sb = Ecef::from_geodetic(-89.992, 6.0, 5.0);
    let shit = solve(&south_pole, sa, sb);
    check_rays(shit, sa, sb);
    assert!(matches!(
        Surface::new(
            Some(&south_pole.terrain),
            Reflector::Facet {
                tile: 0,
                row: 0,
                col: 0,
                northwest: false,
            }
        ),
        Err(TerrainError::Query(_))
    ));
}
