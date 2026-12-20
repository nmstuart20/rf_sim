//! Terrain in runs: resolution records, manifest assets, replay verification, AGL
//! heights and ground platforms (prompt 22; contracts §25; validation table "Replay
//! inputs" for terrain tiles).

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};

use iqsim_contracts::AssetKind;
use iqsim_core::TruthTime;
use iqsim_runtime::terrain::{ResolvedTerrain, SMOOTH_EARTH_WARNING};
use iqsim_runtime::{
    DryRunOptions, RunError, RunOptions, dry_run, load_scenario, replay, replay_bundle,
    run_offline, write_bundle,
};
use iqsim_terrain::synth::{
    DtedSpec, GeoTiffSpec, RasterType, SampleType, dted_bytes, geotiff_bytes,
};

fn scratch(tag: &str) -> PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let dir = std::env::temp_dir().join(format!(
        "iqsim-rt-terrain-{}-{tag}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

/// Rolling hills, metres above MSL.
fn hills(lat: f64, lon: f64) -> f64 {
    150.0 + 60.0 * libm::sin(lat * 300.0) * libm::cos(lon * 250.0)
}

/// The DTED Level 1 cell under the minimal scenario (38–39°N, 78–77°W), a cell north
/// of it, and a README.
fn terrain_dir(dir: &Path) {
    let t = dir.join("terrain");
    for (south, sub) in [(38, "w078/n38.dt1"), (39, "w078/n39.dt1")] {
        let p = t.join(sub);
        fs::create_dir_all(p.parent().unwrap()).unwrap();
        fs::write(
            &p,
            dted_bytes(&DtedSpec::new(1, south, -78), |lat, lon| {
                Some(libm::round(hills(lat, lon)) as i16)
            }),
        )
        .unwrap();
    }
    fs::write(t.join("README"), "terrain for the test").unwrap();
}

/// `examples/minimal.toml` shortened to 1 ms, with `extra` appended.
fn minimal(extra: &str) -> String {
    let base = fs::read_to_string(
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/minimal.toml"),
    )
    .unwrap();
    let base = base.replace("duration = \"10 ms\"", "duration = \"1 ms\"");
    format!("{base}\n{extra}")
}

const TERRAIN: &str = "[terrain]\npath = \"terrain\"\nbounds = { south = 38.5, north = 38.99, west = -77.5, east = -76.5 }\n";

/// A ground vehicle at 2 m AGL driving east then turning, inside the cell.
const TRUCK: &str = r#"
[[platforms]]
name = "truck"
position = { lat = 38.9, lon = -77.1, alt = "2 m AGL" }

[platforms.trajectory]
kind = "ground"
heading = "80 deg"
speed = "12 m/s"
maneuvers = [
  { kind = "straight", duration = "20 s" },
  { kind = "turn", rate = "5 deg/s", direction = "right", by = "60 deg" },
]
"#;

fn expect_replay_error(manifest: &Path, needle: &str) {
    match replay(manifest, RunOptions::default()) {
        Err(RunError::Replay(m)) | Err(RunError::Resolve(iqsim_runtime::plan::ResolveError(m))) => {
            assert!(m.contains(needle), "expected {needle:?} in {m:?}")
        }
        other => panic!("expected a replay rejection containing {needle:?}, got {other:?}"),
    }
}

#[test]
fn tiles_are_recorded_registered_and_verified_on_replay() {
    let dir = scratch("assets");
    terrain_dir(&dir);
    let file = dir.join("s.toml");
    fs::write(&file, minimal(TERRAIN)).unwrap();
    let out = dir.join("out");
    let m = run_offline(&file, &out, RunOptions::default()).unwrap();

    // Only the overlapping tile is selected; no smooth-Earth warning.
    assert!(
        !m.warnings.iter().any(|w| w == SMOOTH_EARTH_WARNING),
        "{:?}",
        m.warnings
    );
    let w = &m.scenario.resolved["world"]["terrain"];
    assert_eq!(w["model"], "tiles");
    assert_eq!(w["formats"], serde_json::json!(["dted1"]));
    assert_eq!(w["cache_mib"], 1024);
    assert_eq!(w["bounds"], serde_json::json!([38.5, 38.99, -77.5, -76.5]));
    let tiles = w["tiles"].as_array().unwrap();
    assert_eq!(tiles.len(), 1);
    assert_eq!(tiles[0]["rel_path"], "w078/n38.dt1");
    assert_eq!(tiles[0]["lat_spacing_arcsec"], 3.0);
    assert_eq!(tiles[0]["vertical_datum"], "msl");
    assert_eq!(tiles[0]["vertical_source"], "dsi:MSL");
    assert_eq!(tiles[0]["horizontal_crs"], "dsi:WGS84");
    let assets: Vec<_> = m
        .assets
        .iter()
        .filter(|a| a.kind == AssetKind::TerrainTile)
        .collect();
    assert_eq!(assets.len(), 1);
    let a = assets[0];
    assert_eq!(a.logical_name, "terrain/w078/n38.dt1");
    assert_eq!(a.format, "dted1");
    let bytes = fs::read(dir.join("terrain/w078/n38.dt1")).unwrap();
    assert_eq!(a.byte_len, bytes.len() as u64);
    assert!(a.metadata_sha256.is_some());
    let manifest = out.join("run/manifest.json");
    replay(&manifest, RunOptions::default()).unwrap();

    // A tile outside the bounds is not an input: adding one changes nothing.
    let t = dir.join("terrain/w077/n38.dt1");
    fs::create_dir_all(t.parent().unwrap()).unwrap();
    // (DTED for 37–38°N under a misleading name: it is indexed by its header, which
    // lies outside the bounds.)
    fs::write(&t, dted_bytes(&DtedSpec::new(1, 37, -77), |_, _| Some(5))).unwrap();
    replay(&manifest, RunOptions::default()).unwrap();

    // A changed selected tile is rejected before rendering.
    let mut changed = bytes.clone();
    let k = changed.len() - 7;
    changed[k] ^= 0x01;
    fs::write(dir.join("terrain/w078/n38.dt1"), &changed).unwrap();
    expect_replay_error(&manifest, "n38.dt1");
    fs::write(dir.join("terrain/w078/n38.dt1"), &bytes).unwrap();
    replay(&manifest, RunOptions::default()).unwrap();

    // A removed tile is rejected.
    fs::rename(dir.join("terrain/w078/n38.dt1"), dir.join("moved.dt1")).unwrap();
    expect_replay_error(&manifest, "n38.dt1");
    fs::rename(dir.join("moved.dt1"), dir.join("terrain/w078/n38.dt1")).unwrap();

    // A new tile inside the bounds would be selected: the asset list differs.
    let mut spec = GeoTiffSpec::geographic(11, 11, -77.3, 38.95, 0.01, 0.01, RasterType::Point);
    spec.sample = SampleType::F32;
    fs::write(
        dir.join("terrain/patch.tif"),
        geotiff_bytes(&spec, |_, _| 99.0),
    )
    .unwrap();
    expect_replay_error(&manifest, "terrain directory now selects different tiles");
}

#[test]
fn agl_heights_and_ground_platforms_use_the_terrain() {
    let dir = scratch("agl");
    terrain_dir(&dir);
    let flat = dir.join("flat.toml");
    fs::write(&flat, minimal(TRUCK)).unwrap();
    let file = dir.join("s.toml");
    fs::write(&file, minimal(&format!("{TERRAIN}{TRUCK}"))).unwrap();
    let l0 = load_scenario(&flat).unwrap();
    let l1 = load_scenario(&file).unwrap();
    let terrain = l1.resolved.ground.terrain().unwrap().clone();

    // The beacon (10 m AGL) sits 10 m above the terrain surface (zero geoid here).
    let pos = |l: &iqsim_runtime::LoadedScenario| {
        let e = &l.resolved.emitters[0].position_ecef_m;
        iqsim_geo::Ecef::new(e[0], e[1], e[2])
            .to_geodetic()
            .unwrap()
    };
    let (g0, g1) = (pos(&l0), pos(&l1));
    assert!((g0.h_m - 10.0).abs() < 1e-6);
    let s = terrain.surface(g1.lat_deg(), g1.lon_deg()).unwrap();
    assert!(
        (g1.h_m - (s.height_m + 10.0)).abs() < 1e-6,
        "{} vs {}",
        g1.h_m,
        s.height_m
    );
    assert!(s.height_m > 80.0);

    // The truck follows the surface at 2 m.
    let truck = l1.resolved.trajectories.0.get("truck").unwrap();
    for i in 0..=200 {
        let t = TruthTime::from_ps(i * 130_000_000_000);
        let st = truck.state_at(t).unwrap();
        let g = st.position.to_geodetic().unwrap();
        let s = terrain.surface(g.lat_deg(), g.lon_deg()).unwrap();
        assert!(
            (g.h_m - (s.height_m + 2.0)).abs() < 0.05,
            "at {i}: {}",
            g.h_m - s.height_m
        );
    }
    let truck0 = l0.resolved.trajectories.0.get("truck").unwrap();
    let g = truck0
        .state_at(TruthTime::from_ps(5_000_000_000_000))
        .unwrap()
        .position
        .to_geodetic()
        .unwrap();
    assert!((g.h_m - 2.0).abs() < 1e-6, "flat: 2 m above the ellipsoid");
    // The fingerprints differ, so replay can tell the two apart.
    let fp = |l: &iqsim_runtime::LoadedScenario| {
        l.resolved
            .platforms
            .iter()
            .find(|p| p.name == "truck")
            .unwrap()
            .trajectory_sha256
            .clone()
    };
    assert_ne!(fp(&l0), fp(&l1));
    match &l1.resolved.world.terrain {
        ResolvedTerrain::Tiles { resolution_m, .. } => {
            assert!((*resolution_m - 72.1).abs() < 1.0, "{resolution_m}")
        }
        ResolvedTerrain::SmoothEarth => panic!("terrain expected"),
    }

    // A run with terrain replays, ground vehicle included, and so does its bundle
    // (which carries the selected tile, not the unselected one) after the original
    // terrain directory is gone.
    let out = dir.join("out");
    run_offline(&file, &out, RunOptions::default()).unwrap();
    let manifest = out.join("run/manifest.json");
    replay(&manifest, RunOptions::default()).unwrap();
    let bundle = dir.join("bundle");
    write_bundle(&manifest, &bundle).unwrap();
    let names: Vec<String> = walk(&bundle);
    assert!(
        names.iter().any(|n| n.ends_with("terrain/w078/n38.dt1")),
        "{names:?}"
    );
    assert!(!names.iter().any(|n| n.ends_with("n39.dt1")), "{names:?}");
    let moved = scratch("agl-moved");
    fs::rename(&bundle, moved.join("bundle")).unwrap();
    fs::remove_dir_all(dir.join("terrain")).unwrap();
    replay_bundle(&moved.join("bundle"), RunOptions::default()).unwrap();
}

fn walk(dir: &Path) -> Vec<String> {
    let mut out = Vec::new();
    for e in fs::read_dir(dir).unwrap() {
        let p = e.unwrap().path();
        if p.is_dir() {
            out.extend(walk(&p));
        } else {
            out.push(p.display().to_string());
        }
    }
    out
}

#[test]
fn resolution_errors_name_the_problem() {
    let dir = scratch("errors");
    terrain_dir(&dir);
    // A ground vehicle that drives off the selected tiles.
    let off = TRUCK.replace("duration = \"20 s\"", "duration = \"4000 s\"");
    let file = dir.join("off.toml");
    fs::write(&file, minimal(&format!("{TERRAIN}{off}"))).unwrap();
    let e = load_scenario(&file).unwrap_err().to_string();
    assert!(e.contains("truck") && e.contains("terrain"), "{e}");

    // An AGL position outside coverage.
    let file = dir.join("agl.toml");
    let text = minimal(
        "[terrain]\npath = \"terrain\"\nbounds = { south = 39.1, north = 39.5, west = -78, east = -77 }\n",
    );
    fs::write(&file, text).unwrap();
    let e = load_scenario(&file).unwrap_err().to_string();
    assert!(
        e.contains("beacon") && e.contains("no selected terrain tile"),
        "{e}"
    );

    // A missing directory and an empty selection.
    fs::write(&file, minimal("[terrain]\npath = \"nowhere\"\n")).unwrap();
    assert!(
        load_scenario(&file)
            .unwrap_err()
            .to_string()
            .contains("nowhere")
    );
    fs::write(
        &file,
        minimal("[terrain]\npath = \"terrain\"\nbounds = { south = 10, north = 11, west = 0, east = 1 }\n"),
    )
    .unwrap();
    assert!(
        load_scenario(&file)
            .unwrap_err()
            .to_string()
            .contains("no tile")
    );
}

/// Review fixes: a terrain directory that is the scenario's own directory (and so the
/// bundle root) relocates, and dry-run coverage samples each bin start and the end
/// exactly once (integer picoseconds).
#[test]
fn root_terrain_bundles_and_coverage_instants() {
    let dir = scratch("root");
    let cell = dir.join("w078");
    fs::create_dir_all(&cell).unwrap();
    fs::write(
        cell.join("n38.dt1"),
        dted_bytes(&DtedSpec::new(1, 38, -78), |lat, lon| {
            Some(libm::round(hills(lat, lon)) as i16)
        }),
    )
    .unwrap();
    let file = dir.join("s.toml");
    fs::write(&file, minimal("[terrain]\npath = \".\"\n")).unwrap();
    let work = scratch("root-out");
    let out = work.join("out");
    run_offline(&file, &out, RunOptions::default()).unwrap();
    let manifest = out.join("run/manifest.json");
    let bundle = work.join("bundle");
    write_bundle(&manifest, &bundle).unwrap();
    let moved = scratch("root-moved");
    fs::rename(&bundle, moved.join("bundle")).unwrap();
    fs::remove_dir_all(&dir).unwrap();
    replay_bundle(&moved.join("bundle"), RunOptions::default()).unwrap();

    let dir = scratch("instants");
    terrain_dir(&dir);
    let file = dir.join("s.toml");
    fs::write(
        &file,
        minimal(TERRAIN).replace("duration = \"1 ms\"", "duration = \"1 s\""),
    )
    .unwrap();
    let report = dry_run(
        &file,
        DryRunOptions {
            bin_ps: Some(100_000_000_000),
            ..DryRunOptions::default()
        },
    )
    .unwrap();
    let beacon = report
        .terrain
        .platforms
        .iter()
        .find(|p| p.platform == "beacon")
        .unwrap();
    assert_eq!(beacon.samples, 11);
    assert_eq!(beacon.covered, 11);
}
