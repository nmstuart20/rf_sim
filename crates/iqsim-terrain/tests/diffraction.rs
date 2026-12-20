//! Direct-path loss against the independent prompt 23a fixtures (§26.2).

use std::fs;
use std::path::Path;

use iqsim_terrain::{GroundSource, PathProfile, PathSample, diffraction_loss};
use serde::Deserialize;
use sha2::{Digest, Sha256};

const REFERENCE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../tests/reference/p526");

#[derive(Deserialize)]
struct Index {
    fixtures: Vec<Entry>,
}

#[derive(Deserialize)]
struct Entry {
    id: String,
    file: String,
    sha256: String,
}

#[derive(Deserialize)]
struct Case {
    id: String,
    inputs: Inputs,
    expected: Expected,
}

#[derive(Deserialize)]
struct Expected {
    obstructed: bool,
    raw_loss_db: f64,
    applied_loss_db: f64,
}

#[derive(Deserialize)]
struct Inputs {
    frequency_hz: f64,
    k_factor: Option<f64>,
    effective_earth_radius_m: Option<f64>,
    tx_height_m: f64,
    rx_height_m: f64,
    distance_m: Vec<f64>,
    terrain_height_m: Vec<f64>,
}

impl Inputs {
    fn profile(&self) -> PathProfile {
        assert_eq!(self.distance_m.len(), self.terrain_height_m.len());
        PathProfile {
            k_factor: self.k_factor.unwrap_or(f64::INFINITY),
            earth_radius_m: 6_371_000.0,
            effective_radius_m: self.effective_earth_radius_m.unwrap_or(f64::INFINITY),
            step_m: self
                .distance_m
                .windows(2)
                .map(|d| d[1] - d[0])
                .fold(0.0, f64::max),
            tx_height_m: self.tx_height_m,
            rx_height_m: self.rx_height_m,
            samples: self
                .distance_m
                .iter()
                .zip(&self.terrain_height_m)
                .map(|(&distance_m, &height_m)| PathSample {
                    distance_m,
                    height_m,
                    lat_deg: 0.0,
                    lon_deg: 0.0,
                    source: GroundSource::Terrain { tile: 0 },
                    clearance_m: None,
                })
                .collect(),
        }
    }
}

#[test]
fn every_p526_case_within_one_tenth_db() {
    let dir = Path::new(REFERENCE);
    let index: Index = serde_json::from_slice(&fs::read(dir.join("index.json")).unwrap()).unwrap();
    let mut worst = (-1.0, "");
    assert!(index.fixtures.len() >= 25);
    for entry in &index.fixtures {
        let id = entry.id.as_str();
        let bytes = fs::read(dir.join(&entry.file)).unwrap();
        assert_eq!(hex::encode(Sha256::digest(&bytes)), entry.sha256, "{id}");
        let case: Case = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(case.id, id);
        let profile = case.inputs.profile();
        let actual = diffraction_loss(&profile, case.inputs.frequency_hz)
            .unwrap_or_else(|e| panic!("{id}: {e}"));
        let expected = case.expected;
        assert_eq!(actual.obstructed, expected.obstructed, "{id}");
        if !expected.obstructed {
            assert_eq!(actual.loss_db, 0.0, "{id}");
            assert_eq!(actual.voltage_factor, 1.0, "{id}");
        } else {
            assert_eq!(actual.loss_db, actual.raw_loss_db, "{id}");
            assert!(
                actual.voltage_factor > 0.0 && actual.voltage_factor < 1.0,
                "{id}"
            );
            assert!(
                (20.0 * libm::log10(actual.voltage_factor) + actual.loss_db).abs() < 1e-12,
                "{id}"
            );
        }
        let raw = (actual.raw_loss_db - expected.raw_loss_db).abs();
        let applied = (actual.loss_db - expected.applied_loss_db).abs();
        assert!(
            raw <= 0.1 && applied <= 0.1,
            "{id}: raw error {raw} dB, applied {applied} dB"
        );
        if raw.max(applied) > worst.0 {
            worst = (raw.max(applied), id);
        }
    }
    eprintln!(
        "{} P.526 cases, worst absolute error {:e} dB ({})",
        index.fixtures.len(),
        worst.0,
        worst.1
    );
}

#[test]
fn carrier_alone_changes_the_loss_of_the_same_ridge() {
    let case: Case = serde_json::from_str(include_str!(
        "../../../tests/reference/p526/single_edge_100mhz.json"
    ))
    .unwrap();
    let p = case.inputs.profile();
    let [low, mid, high] = [100e6, 1_030e6, 10e9].map(|f| diffraction_loss(&p, f).unwrap());
    assert!(low.obstructed && mid.obstructed && high.obstructed);
    assert!(low.loss_db < mid.loss_db && mid.loss_db < high.loss_db);
    assert!(low.voltage_factor > mid.voltage_factor && mid.voltage_factor > high.voltage_factor);
}
