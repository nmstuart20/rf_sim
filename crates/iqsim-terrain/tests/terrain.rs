//! Tile index, cache, elevation queries, the ground surface and profiles (prompt 22;
//! contracts §25.3–§25.6).

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use iqsim_geo::Geoid;
use iqsim_geo::trajectory::Ground;
use iqsim_terrain::synth::{
    DtedSpec, GeoTiffSpec, RasterType, SampleType, dted_bytes, geotiff_bytes,
};
use iqsim_terrain::{
    Bounds, DEFAULT_CACHE_BYTES, Sample, Terrain, TerrainError, TerrainGround, TileFormat,
    TileIndex, VerticalDatum,
};

fn scratch(tag: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let dir = std::env::temp_dir().join(format!(
        "iqsim-terrain-{}-{tag}-{}",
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

/// A smooth analytic terrain in metres (i16 posts round it).
fn hills(lat: f64, lon: f64) -> f64 {
    300.0 + 120.0 * libm::sin(lat * 40.0) * libm::cos(lon * 30.0) + 50.0 * (lat - 34.0)
}

fn dted_hills(lat: f64, lon: f64) -> Option<i16> {
    Some(libm::round(hills(lat, lon)) as i16)
}

fn write(dir: &Path, rel: &str, bytes: &[u8]) {
    let p = dir.join(rel);
    fs::create_dir_all(p.parent().unwrap()).unwrap();
    fs::write(p, bytes).unwrap();
}

/// Two adjacent Level 0 cells (34–35°N, 10–12°E) in the standard layout, a README and
/// an unrelated file.
fn dted_dir() -> PathBuf {
    let dir = scratch("dted");
    write(
        &dir,
        "e010/n34.dt0",
        &dted_bytes(&DtedSpec::new(0, 34, 10), dted_hills),
    );
    write(
        &dir,
        "e011/n34.dt0",
        &dted_bytes(&DtedSpec::new(0, 34, 11), dted_hills),
    );
    write(&dir, "README.txt", b"not a tile");
    write(&dir, "e011/notes.md", b"also not a tile");
    dir
}

fn open(dir: &Path, bounds: Option<&Bounds>, cache: u64) -> Terrain {
    let idx = TileIndex::scan(dir, &no_guard).unwrap();
    let sel = idx.select(bounds, None, &no_guard).unwrap();
    Terrain::new(sel, cache, Geoid::Zero)
}

#[test]
fn the_index_scans_sorted_tiles_and_selects_by_bounds() {
    let dir = dted_dir();
    let idx = TileIndex::scan(&dir, &no_guard).unwrap();
    let names: Vec<_> = idx.tiles.iter().map(|t| t.rel_path.as_str()).collect();
    assert_eq!(names, ["e010/n34.dt0", "e011/n34.dt0"]);
    let t = &idx.tiles[0];
    assert_eq!(t.format, TileFormat::Dted { level: 0 });
    assert_eq!((t.rows, t.cols), (121, 121));
    assert_eq!(t.lat_spacing_arcsec(), 30.0);
    assert_eq!(t.vertical, Some(VerticalDatum::Msl));
    assert_eq!(t.vertical_source.as_deref(), Some("dsi:MSL"));

    let b = Bounds::new(34.2, 34.4, 10.1, 10.9).unwrap();
    let sel = idx.select(Some(&b), None, &no_guard).unwrap();
    assert_eq!(sel.len(), 1);
    assert_eq!(sel[0].info.rel_path, "e010/n34.dt0");
    let (len, sha) = iqsim_terrain::hash_file(&dir.join("e010/n34.dt0")).unwrap();
    assert_eq!((sel[0].sha256, sel[0].info.byte_len), (sha, len));
    // Touching an edge is not overlapping.
    let edge = Bounds::new(35.0, 35.5, 10.0, 12.0).unwrap();
    assert!(matches!(
        idx.select(Some(&edge), None, &no_guard),
        Err(TerrainError::Index(_))
    ));
    assert_eq!(idx.select(None, None, &no_guard).unwrap().len(), 2);
    assert!(Bounds::new(35.0, 34.0, 0.0, 1.0).is_err());

    // The guard sees every tile before it is opened.
    let refused = |p: &Path| {
        if p.ends_with("n34.dt0") && p.parent().unwrap().ends_with("e011") {
            Err("not in the bundle".to_owned())
        } else {
            Ok(())
        }
    };
    let e = TileIndex::scan(&dir, &refused).unwrap_err().to_string();
    assert!(e.contains("not in the bundle"), "{e}");

    // A damaged tile fails the scan; so does a wrong extension.
    let bad = dted_dir();
    fs::write(bad.join("e010/n34.dt0"), b"UHL1 truncated").unwrap();
    assert!(
        TileIndex::scan(&bad, &no_guard)
            .unwrap_err()
            .to_string()
            .contains("n34.dt0")
    );
    let ext = scratch("ext");
    write(
        &ext,
        "n34.dt1",
        &dted_bytes(&DtedSpec::new(0, 34, 10), dted_hills),
    );
    assert!(
        TileIndex::scan(&ext, &no_guard)
            .unwrap_err()
            .to_string()
            .contains("extension")
    );
    let empty = scratch("empty");
    assert!(
        TileIndex::scan(&empty, &no_guard)
            .unwrap()
            .select(None, None, &no_guard)
            .is_err()
    );
}

#[test]
fn bilinear_elevations_match_posts_and_interpolate_linearly() {
    // A float GeoTIFF of a plane: bilinear reproduces it to f32 rounding.
    let dir = scratch("plane");
    let plane = |lat: f64, lon: f64| 100.0 + 2000.0 * (lat - 45.0) - 500.0 * (lon - 7.0);
    let mut spec = GeoTiffSpec::geographic(51, 41, 7.0, 45.4, 0.01, 0.01, RasterType::Point);
    spec.sample = SampleType::F64;
    write(&dir, "plane.tif", &geotiff_bytes(&spec, plane));
    let t = open(&dir, None, DEFAULT_CACHE_BYTES);
    for (lat, lon) in [(45.0, 7.0), (45.123, 7.377), (45.4, 7.5), (45.2999, 7.0001)] {
        let Sample::Height(e) = t.elevation(lat, lon).unwrap() else {
            panic!("no height at {lat}, {lon}");
        };
        assert!(
            (e.native_m - plane(lat, lon)).abs() < 2e-3,
            "{lat}, {lon}: {}",
            e.native_m
        );
        assert_eq!(e.ellipsoid_m, e.native_m);
        assert_eq!(e.datum, VerticalDatum::Msl);
    }
    assert_eq!(t.elevation(45.5, 7.0).unwrap(), Sample::Outside);
    assert_eq!(t.elevation(f64::NAN, 7.0).unwrap(), Sample::Outside);

    // DTED: exact at posts, and continuous across the shared cell edge.
    let t = open(&dted_dir(), None, DEFAULT_CACHE_BYTES);
    let post = |lat: f64, lon: f64| t.elevation(lat, lon).unwrap().ellipsoid_m().unwrap();
    assert_eq!(
        post(34.5, 10.25),
        f64::from(dted_hills(34.5, 10.25).unwrap())
    );
    let edge = post(34.4321, 11.0);
    assert!((post(34.4321, 11.0 - 1e-12) - edge).abs() < 1e-6);
    assert!((post(34.4321, 11.0 + 1e-12) - edge).abs() < 1e-6);
}

#[test]
fn void_posts_make_void_samples() {
    let dir = scratch("void");
    write(
        &dir,
        "e010/n34.dt0",
        &dted_bytes(&DtedSpec::new(0, 34, 10), |lat, lon| {
            (lat < 34.5 || lon < 10.5).then_some(10)
        }),
    );
    let t = open(&dir, None, DEFAULT_CACHE_BYTES);
    assert!(matches!(
        t.elevation(34.2, 10.2).unwrap(),
        Sample::Height(_)
    ));
    assert_eq!(t.elevation(34.8, 10.8).unwrap(), Sample::Void);
    assert!(matches!(
        t.surface(34.8, 10.8),
        Err(TerrainError::NoData(_))
    ));
}

#[test]
fn the_surface_passes_through_posts_with_consistent_derivatives() {
    let t = open(&dted_dir(), None, DEFAULT_CACHE_BYTES);
    // Through the posts.
    for (lat, lon) in [(34.5, 10.5), (34.25, 11.75), (34.0 + 30.0 / 3600.0, 10.0)] {
        let s = t.surface(lat, lon).unwrap();
        assert!(
            (s.height_m - f64::from(dted_hills(lat, lon).unwrap())).abs() < 1e-9,
            "{lat}, {lon}"
        );
    }
    // Derivatives against central differences of the surface itself.
    let (m, n) = iqsim_terrain::terrain::radii(34.3 * core::f64::consts::PI / 180.0);
    for (lat, lon) in [(34.3011, 10.4567), (34.3011, 10.9993), (34.3011, 11.0004)] {
        let s = t.surface(lat, lon).unwrap();
        let dlat: f64 = 1e-6;
        let dlon: f64 = 1e-6;
        let north_m = dlat.to_radians() * (m + s.height_m);
        let east_m = dlon.to_radians() * (n + s.height_m) * libm::cos(lat.to_radians());
        let hn = |d: f64| t.surface(lat + d, lon).unwrap().height_m;
        let he = |d: f64| t.surface(lat, lon + d).unwrap().height_m;
        let fd_n = (hn(dlat) - hn(-dlat)) / (2.0 * north_m);
        let fd_e = (he(dlon) - he(-dlon)) / (2.0 * east_m);
        assert!(
            (fd_n - s.d_north).abs() < 1e-4,
            "north slope {fd_n} vs {}",
            s.d_north
        );
        assert!(
            (fd_e - s.d_east).abs() < 1e-4,
            "east slope {fd_e} vs {}",
            s.d_east
        );
        let dn = |d: f64| t.surface(lat + d, lon).unwrap().d_north;
        let fd_nn = (dn(dlat) - dn(-dlat)) / (2.0 * north_m);
        assert!(
            (fd_nn - s.d_north_north).abs() < 1e-6,
            "{fd_nn} vs {}",
            s.d_north_north
        );
    }
    // The neighbour's posts make the slope continuous across the cell edge (C1).
    let left = t.surface(34.3011, 11.0 - 1e-10).unwrap();
    let right = t.surface(34.3011, 11.0 + 1e-10).unwrap();
    assert!(
        (left.d_east - right.d_east).abs() < 1e-6,
        "{} vs {}",
        left.d_east,
        right.d_east
    );
    assert!((left.height_m - right.height_m).abs() < 1e-6);
    // Outside: no data.
    assert!(matches!(
        t.surface(36.0, 10.0),
        Err(TerrainError::NoData(_))
    ));
}

#[test]
fn finer_tiles_take_priority_and_ellipsoidal_tiles_skip_the_geoid() {
    let dir = dted_dir();
    // A finer GeoTIFF patch inside the first cell, ellipsoidal, 1000 m higher.
    let mut spec = GeoTiffSpec::geographic(21, 21, 10.4, 34.6, 0.001, 0.001, RasterType::Point);
    spec.set_key(4096, Some(4979));
    spec.sample = SampleType::F32;
    write(
        &dir,
        "patch/fine.tif",
        &geotiff_bytes(&spec, |lat, lon| hills(lat, lon) + 1000.0),
    );
    let t = open(&dir, None, DEFAULT_CACHE_BYTES);
    assert_eq!(t.tiles()[0].info.rel_path, "patch/fine.tif");
    let Sample::Height(e) = t.elevation(34.59, 10.41).unwrap() else {
        panic!()
    };
    assert_eq!(e.tile, 0);
    assert_eq!(e.datum, VerticalDatum::Ellipsoid);
    assert!(e.native_m > 1000.0);
    let Sample::Height(e) = t.elevation(34.2, 10.41).unwrap() else {
        panic!()
    };
    assert_eq!(t.tiles()[e.tile].info.rel_path, "e010/n34.dt0");
    // Finest spacing: the patch's 0.001° of longitude at 34.59°N (~91.6 m).
    let want = 0.001_f64.to_radians() * 6.385e6 * libm::cos(34.59_f64.to_radians());
    assert!(
        (t.resolution_m() - want).abs() < 0.5,
        "{} vs {want}",
        t.resolution_m()
    );

    // MSL tiles add the geoid height; a GeoTIFF without a vertical key needs a default.
    let gdir = scratch("geoid");
    let mut spec = GeoTiffSpec::geographic(5, 5, 10.0, 35.0, 0.25, 0.25, RasterType::Point);
    spec.set_key(4096, None);
    write(&gdir, "x.tif", &geotiff_bytes(&spec, |_, _| 50.0));
    let idx = TileIndex::scan(&gdir, &no_guard).unwrap();
    let e = idx.select(None, None, &no_guard).unwrap_err().to_string();
    assert!(e.contains("vertical_datum"), "{e}");
    let sel = idx
        .select(None, Some(VerticalDatum::Msl), &no_guard)
        .unwrap();
    let pgm = {
        let width = 8;
        let mut out = format!(
            "P5\n# Offset -100\n# Scale 1\n{width} {}\n65535\n",
            width / 2 + 1
        )
        .into_bytes();
        for _ in 0..(width * (width / 2 + 1)) {
            out.extend_from_slice(&130_u16.to_be_bytes());
        }
        out
    };
    let geoid = Geoid::Grid(iqsim_geo::GeoidGrid::from_pgm_bytes(&pgm).unwrap());
    let t = Terrain::new(sel, DEFAULT_CACHE_BYTES, geoid);
    let Sample::Height(e) = t.elevation(34.5, 10.5).unwrap() else {
        panic!()
    };
    assert_eq!((e.native_m, e.ellipsoid_m), (50.0, 80.0));
    assert!((t.surface(34.5, 10.5).unwrap().height_m - 80.0).abs() < 1e-9);
}

#[test]
fn the_cache_evicts_by_size_and_verifies_every_load() {
    let dir = dted_dir();
    let one_tile = 121 * 121 * 4;
    let t = open(&dir, None, one_tile);
    let a = t.elevation(34.5, 10.5).unwrap();
    let b = t.elevation(34.5, 11.5).unwrap();
    assert_eq!(t.elevation(34.5, 10.5).unwrap(), a);
    assert_eq!(t.elevation(34.5, 11.5).unwrap(), b);
    let s = t.cache_stats();
    assert_eq!((s.loads, s.evictions, s.tiles), (4, 3, 1));
    assert!(s.bytes <= one_tile);
    // A large cache loads each tile once.
    let big = open(&dir, None, DEFAULT_CACHE_BYTES);
    for _ in 0..3 {
        big.elevation(34.5, 10.5).unwrap();
        big.elevation(34.5, 11.5).unwrap();
    }
    assert_eq!(big.cache_stats().loads, 2);

    // A tile changed after selection never contributes a height.
    let changed = open(&dir, None, DEFAULT_CACHE_BYTES);
    let mut bytes = fs::read(dir.join("e011/n34.dt0")).unwrap();
    let last = bytes.len() - 5;
    bytes[last] ^= 1;
    fs::write(dir.join("e011/n34.dt0"), bytes).unwrap();
    assert!(changed.elevation(34.5, 10.5).is_ok());
    let e = changed.elevation(34.5, 11.5).unwrap_err();
    assert!(matches!(e, TerrainError::Verify(_)), "{e}");
    assert!(e.to_string().contains("changed after it was selected"));
}

#[test]
fn profiles_sample_both_endpoints_at_most_one_step_apart() {
    let t = open(&dted_dir(), None, DEFAULT_CACHE_BYTES);
    let a = (34.1, 10.2);
    let b = (34.7, 11.9);
    let p = t.profile(a, b, None).unwrap();
    let pts = &p.points;
    assert_eq!((pts[0].lat_deg, pts[0].lon_deg), a);
    let end = pts.last().unwrap();
    assert_eq!((end.lat_deg, end.lon_deg), b);
    assert_eq!((pts[0].fraction, end.fraction), (0.0, 1.0));
    // Default step: the finest post spacing, 30″ of longitude at ~34.5°N (~765 m).
    assert!((p.step_m - 765.0).abs() < 5.0, "{}", p.step_m);
    for w in pts.windows(2) {
        let d = w[1].distance_m - w[0].distance_m;
        assert!(d > 0.0 && d <= p.step_m, "spacing {d}");
    }
    // ~170 km, within 0.1 % of a spherical estimate.
    let approx = 6_371_000.0
        * libm::acos(
            libm::sin(a.0.to_radians()) * libm::sin(b.0.to_radians())
                + libm::cos(a.0.to_radians())
                    * libm::cos(b.0.to_radians())
                    * libm::cos((b.1 - a.1).to_radians()),
        );
    assert!(
        (p.length_m() / approx - 1.0).abs() < 3e-3,
        "{} vs {approx}",
        p.length_m()
    );
    assert!(pts.iter().all(|q| matches!(q.sample, Sample::Height(_))));
    // Beyond coverage, samples are Outside; a fixed step gives at most 1 % more
    // samples than the length needs.
    let p = t.profile((34.5, 11.5), (34.5, 12.5), Some(1000.0)).unwrap();
    assert!(matches!(p.points.last().unwrap().sample, Sample::Outside));
    let need = libm::ceil(p.length_m() / 1000.0) as usize + 1;
    assert!(
        p.points.len() >= need && p.points.len() <= need + need / 100 + 1,
        "{} vs {need}",
        p.points.len()
    );
    // Review fix: the bound holds where the Gaussian radius underestimates (the
    // equator, east-west; the pole, north-south), and the count is capped.
    for (a, b) in [((0.0, 0.0), (0.0, 1.0)), ((88.0, 10.0), (89.9, 10.0))] {
        let p = t.profile(a, b, Some(100.0)).unwrap();
        for w in p.points.windows(2) {
            let d = w[1].distance_m - w[0].distance_m;
            assert!(d <= 100.0, "{a:?}–{b:?}: chord {d}");
        }
    }
    let e = t.profile(a, b, Some(1e-6)).unwrap_err().to_string();
    assert!(e.contains("exceeds"), "{e}");
    assert!(t.profile(a, b, Some(0.0)).is_err());
    let p = t.profile(a, a, None).unwrap();
    assert_eq!(p.points.len(), 2);
}

#[test]
fn terrain_ground_is_the_surface_in_radians() {
    let t = Arc::new(open(&dted_dir(), None, DEFAULT_CACHE_BYTES));
    let g = TerrainGround::new(Arc::clone(&t));
    assert!(!g.is_flat());
    let (lat, lon) = (34.3, 10.7);
    let s = t.surface(lat, lon).unwrap();
    assert_eq!(g.surface(lat.to_radians(), lon.to_radians()).unwrap(), s);
    assert_eq!(
        g.height_m(lat.to_radians(), lon.to_radians()).unwrap(),
        s.height_m
    );
    assert!(matches!(
        g.height_m(0.0, 0.0),
        Err(iqsim_geo::GeoError::Terrain(_))
    ));
    assert_eq!(g.resolution_m(), Some(t.resolution_m()));
}

/// Review fixes: a point on a whole degree that arrives a few ulps below it after a
/// radian round trip still finds its tile, and tiles on both sides of the antimeridian
/// are neighbours (one surface, C1 across ±180°, either representation).
#[test]
fn whole_degree_edges_and_the_antimeridian() {
    let dir = scratch("edges");
    // Periodic in longitude (whole cycles per 360°), so continuous across ±180°.
    let f = |lat: f64, lon: f64| {
        Some(
            libm::round(300.0 + 80.0 * libm::sin(lat * 0.2) * libm::cos(lon.to_radians() * 200.0))
                as i16,
        )
    };
    write(
        &dir,
        "e010/n29.dt0",
        &dted_bytes(&DtedSpec::new(0, 29, 10), f),
    );
    write(
        &dir,
        "e010/n30.dt0",
        &dted_bytes(&DtedSpec::new(0, 30, 10), f),
    );
    write(
        &dir,
        "e179/n20.dt0",
        &dted_bytes(&DtedSpec::new(0, 20, 179), f),
    );
    write(
        &dir,
        "w180/n20.dt0",
        &dted_bytes(&DtedSpec::new(0, 20, -180), f),
    );
    let t = Arc::new(open(&dir, None, DEFAULT_CACHE_BYTES));

    // 30° → radians → degrees is 29.999999999999996°: still on the n30/n29 edge.
    let lat30 = 30.0_f64.to_radians().to_degrees();
    assert!(lat30 < 30.0);
    assert!(t.covers(lat30, 10.5));
    let g = TerrainGround::new(Arc::clone(&t));
    let s = g
        .surface(30.0_f64.to_radians(), 10.5_f64.to_radians())
        .unwrap();
    let below = t.surface(29.999_999_9, 10.5).unwrap();
    let above = t.surface(30.000_000_1, 10.5).unwrap();
    assert!(
        (s.height_m - below.height_m).abs() < 1e-3 && (s.height_m - above.height_m).abs() < 1e-3
    );
    assert!(
        (below.d_north - above.d_north).abs() < 1e-6,
        "{below:?} vs {above:?}"
    );

    // ±180°: the same post from either representation, and C1 across the meridian
    // (the east tile's stencil takes the west tile's posts instead of extrapolating).
    for lat in [20.25, 20.6] {
        let east = t.elevation(lat, 180.0).unwrap();
        let west = t.elevation(lat, -180.0).unwrap();
        let (Sample::Height(e), Sample::Height(w)) = (east, west) else {
            panic!("{east:?} {west:?}");
        };
        assert_eq!(e.native_m, w.native_m);
        let a = t.surface(lat, 179.999_999_9).unwrap();
        let b = t.surface(lat, -179.999_999_9).unwrap();
        assert!((a.height_m - b.height_m).abs() < 1e-3, "{a:?} {b:?}");
        assert!((a.d_east - b.d_east).abs() < 1e-6, "{a:?} {b:?}");
        // Without the neighbour the east edge would extrapolate: the slope there
        // follows the periodic surface, not a straight line through the last posts.
        let lin = t.surface(lat, 179.996).unwrap();
        assert!(lin.d_east.is_finite());
    }
    assert!(t.covers(20.5, 180.0) && t.covers(20.5, -180.0));
}

/// Review fixes: a tile replaced between indexing and selection by a same-size file
/// with a different header (here its vertical CRS) is refused, and the input check is
/// consulted on every load, reloads after eviction included.
#[test]
fn selection_binds_metadata_to_hashed_bytes_and_loads_are_checked() {
    let dir = scratch("bind");
    let spec = GeoTiffSpec::geographic(20, 20, 7.0, 45.2, 0.01, 0.01, RasterType::Point);
    write(&dir, "a.tif", &geotiff_bytes(&spec, |_, _| 100.0));
    let idx = TileIndex::scan(&dir, &no_guard).unwrap();
    let mut changed = spec.clone();
    changed.set_key(4096, Some(4979));
    let bytes = geotiff_bytes(&changed, |_, _| 100.0);
    assert_eq!(bytes.len() as u64, idx.tiles[0].byte_len);
    write(&dir, "a.tif", &bytes);
    let e = idx.select(None, None, &no_guard).unwrap_err().to_string();
    assert!(e.contains("changed while it was indexed"), "{e}");

    // Loads (first and after eviction) pass the input check.
    write(&dir, "a.tif", &geotiff_bytes(&spec, |_, _| 100.0));
    let mut spec_b = spec.clone();
    spec_b.west_deg = 7.3;
    write(&dir, "b.tif", &geotiff_bytes(&spec_b, |_, _| 50.0));
    let sel = TileIndex::scan(&dir, &no_guard)
        .unwrap()
        .select(None, None, &no_guard)
        .unwrap();
    let allowed = Arc::new(std::sync::Mutex::new(true));
    let seen = Arc::new(std::sync::Mutex::new(Vec::<String>::new()));
    let (a2, s2) = (Arc::clone(&allowed), Arc::clone(&seen));
    let t = Terrain::new(sel, 1, Geoid::Zero).with_input_check(Arc::new(move |p: &Path| {
        s2.lock()
            .unwrap()
            .push(p.file_name().unwrap().to_string_lossy().into_owned());
        if *a2.lock().unwrap() {
            Ok(())
        } else {
            Err("not one of the bundle's files".to_owned())
        }
    }));
    assert!(t.elevation(45.1, 7.05).is_ok());
    assert!(t.elevation(45.1, 7.35).is_ok()); // evicts a.tif (1-byte limit)
    *allowed.lock().unwrap() = false;
    let e = t.elevation(45.1, 7.05).unwrap_err().to_string();
    assert!(e.contains("not one of the bundle's files"), "{e}");
    assert_eq!(*seen.lock().unwrap(), ["a.tif", "b.tif", "a.tif"]);
}
