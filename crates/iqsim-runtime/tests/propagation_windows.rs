//! Arrival windows, retirement and listener links with propagation (prompt 23i,
//! contracts §26.8).
//!
//! Each window test runs the behavior engine block by block as the pipeline does
//! (advance to the horizon, take `emissions_for`, retire) and compares its
//! selection with a brute-force scan over every emission of the run, never
//! retired: a ray present at a render sample whose emission instant falls inside
//! an emission's pulse extent puts energy into every block within the target's
//! response support of that sample. The rays come from the renderer's held exact
//! model ([`Track::exact`]).
#![forbid(unsafe_code)]

mod common;

use std::collections::BTreeSet;
use std::fs;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use common::{EciMotion, seconds};
use iqsim_behavior::{
    AntennaId, Emission, EmissionSpec, EmittedPulse, Engine, EngineConfig, EntityId, EntitySpec,
    LinkQuery, LinkRequest, Periodic, RenderReceiver, Responder, RxId,
};
use iqsim_core::{
    AcqInstant, ChannelTimebase, ClockMap, CommitBoundary, IdealClockMap, OffsetFrequency,
    SampleIndex, SampleRate, TruthDuration, TruthTime,
};
use iqsim_geo::trajectory::{Lookback, Span, State};
use iqsim_geo::{
    Ecef, GeoError, Geodetic, Geoid, MAX_LOOKBACK, Quat, Static, Trajectory, WGS84_A_M, light_time,
};
use iqsim_runtime::antenna::MountPlan;
use iqsim_runtime::geometry::{
    BoundarySide, CoordModel, Held, PathGeometry, PathModel, Propagation, Surveys, Track,
};
use iqsim_runtime::link::{LinkModel, REFLECTED_WINDOW_PS};
use iqsim_runtime::propagation::{
    ResolvedMaterial, ResolvedPropagation, ResolvedReflection, TableMetadata,
};
use iqsim_terrain::synth::{GeoTiffSpec, RasterType, geotiff_bytes};
use iqsim_terrain::{GroundConstants, GroundTable, Terrain, TileIndex};

const CARRIER: i64 = 1_090_000_000_000_000;
const HZ: f64 = 1.09e9;
const US: i64 = 1_000_000;
const MS: i64 = 1_000_000_000;
/// Update interval for these tests: 1 ms, so a short reflection is surveyed.
const UPDATE_PS: i64 = MS;
/// Render target: 1 MS/s, responding 2 µs before and 3 µs after an arrival.
const RATE_HZ: u64 = 1_000_000;
const LEAD_PS: i64 = 2 * US;
const LAG_PS: i64 = 3 * US;

fn t(ps: i64) -> TruthTime {
    TruthTime::from_ps(ps)
}

fn d(ps: i64) -> TruthDuration {
    TruthDuration::from_ps(ps)
}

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
    terrain: Arc<Terrain>,
}

impl Drop for Tile {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

/// A tile of `cols` × `rows` posts centred on (0°, 0°); `height(lat, lon)`.
fn tile(cols: usize, rows: usize, dlon: f64, dlat: f64, height: impl Fn(f64, f64) -> f64) -> Tile {
    static ID: AtomicU32 = AtomicU32::new(0);
    let dir = std::env::temp_dir().join(format!(
        "iqsim-windows-{}-{}",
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
        terrain: Arc::new(Terrain::new(tiles, 16 << 20, Geoid::Zero)),
    }
}

fn stationary(p: Ecef) -> Arc<dyn Trajectory> {
    Arc::new(Static::from_ecef(p, Quat::IDENTITY))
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

fn uniform(p0: [f64; 3], u: [f64; 3]) -> Arc<dyn Trajectory> {
    Arc::new(EciMotion::Uniform { p0, u })
}

/// Uniform ECI motion that changes velocity at `at_s` (a maneuver), continuously.
#[derive(Debug)]
struct Switch {
    before: EciMotion,
    after: EciMotion,
    at: TruthTime,
    at_s: f64,
}

impl Switch {
    fn new(p0: [f64; 3], u0: [f64; 3], at: TruthTime, u1: [f64; 3]) -> Self {
        let at_s = at.as_ps() as f64 * 1e-12;
        let p = [0, 1, 2].map(|i| p0[i] + u0[i] * at_s - u1[i] * at_s);
        Self {
            before: EciMotion::Uniform { p0, u: u0 },
            after: EciMotion::Uniform { p0: p, u: u1 },
            at,
            at_s,
        }
    }
}

impl Trajectory for Switch {
    fn state(&self, t: AcqInstant) -> Result<State, GeoError> {
        if seconds(t) < self.at_s {
            self.before.state(t)
        } else {
            self.after.state(t)
        }
    }

    fn span(&self) -> Span {
        Span {
            start: None,
            end: None,
        }
    }

    fn knots(&self, from: TruthTime, to: TruthTime) -> Vec<TruthTime> {
        if from <= self.at && self.at <= to {
            vec![self.at]
        } else {
            Vec::new()
        }
    }
}

/// A link model with one transmit and one receive antenna (isotropic origins), and
/// the renderer's geometry of the same path.
struct Link {
    links: LinkModel,
    tx: AntennaId,
    rx: AntennaId,
    geometry: PathGeometry,
}

fn link(
    tx: Arc<dyn Trajectory>,
    rx: Arc<dyn Trajectory>,
    propagation: Option<(&ResolvedPropagation, Option<Arc<Terrain>>)>,
) -> Link {
    let mut links = LinkModel::new();
    if let Some((s, terrain)) = propagation {
        links.set_propagation(s, terrain, UPDATE_PS).unwrap();
    }
    let a = links
        .add("tx", Arc::clone(&tx), MountPlan::origin())
        .unwrap();
    let b = links
        .add("rx", Arc::clone(&rx), MountPlan::origin())
        .unwrap();
    Link {
        links,
        tx: a,
        rx: b,
        geometry: PathGeometry {
            rx,
            tx: Arc::new(Lookback::new(tx, MAX_LOOKBACK).unwrap()),
        },
    }
}

fn spec(width_ps: i64, pulses: usize, spacing_ps: i64) -> EmissionSpec {
    EmissionSpec {
        carrier_uhz: CARRIER,
        power_w: 100.0,
        pulses: (0..pulses as i64)
            .map(|k| EmittedPulse {
                start_ps: k * spacing_ps,
                rise_ps: 50_000,
                fall_start_ps: k * spacing_ps + width_ps - 50_000,
                fall_ps: 50_000,
                amplitude: 1.0,
            })
            .collect(),
    }
}

fn periodic(id: u32, antenna: AntennaId, start: i64, interval: i64, s: EmissionSpec) -> EntitySpec {
    EntitySpec {
        id: EntityId(id),
        name: format!("e{id}"),
        antenna: Some(antenna),
        aux_antennas: Vec::new(),
        listens_to: Vec::new(),
        start: Some(t(start)),
        behavior: Box::new(Periodic::new(d(interval), s).unwrap()),
    }
}

fn render_clock() -> IdealClockMap {
    IdealClockMap::new(ChannelTimebase::new(
        TruthTime::EPOCH,
        SampleRate::from_hz(RATE_HZ).unwrap(),
    ))
}

/// Receive truth interval of render block `j`: first acquisition to last + 1 ps.
fn block(clock: &dyn ClockMap, j: u64, len: u64) -> (TruthTime, TruthTime) {
    let first = clock.instant(SampleIndex::new(j * len)).unwrap().ps();
    let last = clock.instant(SampleIndex::new((j + 1) * len - 1)).unwrap();
    (first, t(last.ps().as_ps() + 1))
}

/// Runs the engine block by block like the pipeline: advance to the block's
/// horizon, select its emissions, retire behind it. `refresh` runs once before
/// block `at`, and later blocks use its link model.
fn run_blocks(
    engine: &mut Engine,
    rx: RxId,
    links: &dyn LinkQuery,
    blocks: u64,
    len: u64,
    mut refresh: Option<(u64, &dyn LinkQuery)>,
) -> Vec<BTreeSet<u64>> {
    let clock = render_clock();
    let mut boundary = CommitBoundary::new();
    let mut active = links;
    let mut out = Vec::new();
    for j in 0..blocks {
        if let Some((at, next)) = refresh
            && at == j
        {
            engine.refresh_links(next).unwrap();
            active = next;
            refresh = None;
        }
        let (from, to) = block(&clock, j, len);
        let horizon = engine.horizon(rx, to).unwrap();
        if horizon > engine.processed() {
            engine
                .advance(&mut boundary, from, horizon, active)
                .unwrap();
        }
        out.push(
            engine
                .emissions_for(rx, from, to)
                .unwrap()
                .iter()
                .map(|e| e.id.0)
                .collect(),
        );
        engine.retire(from);
    }
    out
}

fn engine(entities: Vec<EntitySpec>, rx: AntennaId) -> (Engine, RxId) {
    let mut e = Engine::new(EngineConfig::new(7));
    for s in entities {
        e.add_entity(s).unwrap();
    }
    let r = e
        .add_receiver(RenderReceiver {
            antenna: rx,
            lead: d(LEAD_PS),
            lag: d(LAG_PS),
        })
        .unwrap();
    (e, r)
}

/// Brute-force energy per block, over every emission (none retired).
struct Energy {
    /// Emissions with energy in each block, by id.
    any: Vec<BTreeSet<u64>>,
    /// Emissions whose energy in a block comes only from the reflected ray.
    echo_only: Vec<BTreeSet<u64>>,
    /// Emission instants (ps) of reflected rays inside some emission's extent.
    reflected_emit_ps: Vec<f64>,
    /// Largest direct delay minus reflected delay over all samples, s (≤ 0).
    worst_lead_s: f64,
}

fn energy(
    emissions: &[Arc<Emission>],
    geometry: &PathGeometry,
    propagation: &Propagation<'_>,
    blocks: u64,
    len: u64,
) -> Energy {
    let clock = render_clock();
    let rate = SampleRate::from_hz(RATE_HZ).unwrap();
    let m = PathModel {
        satellite: None,
        geometry,
        carrier_uhz: CARRIER,
        offset: OffsetFrequency::from_uhz(0).unwrap(),
        offset_hz: 0.0,
        offset_uhz: 0,
        target_rate: rate,
        coord: Some(CoordModel {
            rate,
            origin: TruthTime::EPOCH,
        }),
        fold: None,
        filtered: None,
        atmosphere: None,
        volts_m: 1.0,
        antennas: None,
        boundaries: &[],
    };
    let mut surveys = Surveys::new(UPDATE_PS).unwrap();
    let mut track = Track::new();
    let extents: Vec<(u64, f64, f64)> = emissions
        .iter()
        .map(|e| {
            let at = |x: TruthDuration| (e.time.as_ps() + x.as_ps()) as f64;
            (e.id.0, at(e.extent.0), at(e.extent.1))
        })
        .collect();
    // (receive ps, emission id, reflected)
    let mut marks = Vec::new();
    let mut reflected_emit_ps = Vec::new();
    let mut worst_lead_s = f64::NEG_INFINITY;
    for n in 0..blocks * len {
        let paths = track
            .exact(&mut surveys, &m, propagation, &clock, SampleIndex::new(n))
            .unwrap();
        let rx_ps = clock.instant(SampleIndex::new(n)).unwrap().ps().as_ps();
        let mut rays = vec![(paths.direct, false)];
        if let Some(r) = paths.reflected {
            worst_lead_s = worst_lead_s.max(paths.direct.solution.tau_s - r.solution.tau_s);
            rays.push((r, true));
        }
        for (ray, reflected) in rays {
            let emit = rx_ps as f64 - ray.solution.tau_s * 1e12;
            for &(id, lo, hi) in &extents {
                if (lo..=hi).contains(&emit) {
                    marks.push((rx_ps, id, reflected));
                    if reflected {
                        reflected_emit_ps.push(emit);
                    }
                }
            }
        }
    }
    let mut any = vec![BTreeSet::new(); blocks as usize];
    let mut direct = vec![BTreeSet::new(); blocks as usize];
    for j in 0..blocks {
        let (from, to) = block(&clock, j, len);
        for &(s, id, reflected) in &marks {
            // An arrival at s reaches outputs in [s − lead, s + lag].
            if s - LEAD_PS < to.as_ps() && s + LAG_PS >= from.as_ps() {
                any[j as usize].insert(id);
                if !reflected {
                    direct[j as usize].insert(id);
                }
            }
        }
    }
    let echo_only = any
        .iter()
        .zip(&direct)
        .map(|(a, d)| a.difference(d).copied().collect())
        .collect();
    Energy {
        any,
        echo_only,
        reflected_emit_ps,
        worst_lead_s,
    }
}

/// Blocks whose energetic emissions are missing from the selection.
fn missed(energy: &[BTreeSet<u64>], selected: &[BTreeSet<u64>]) -> Vec<(usize, Vec<u64>)> {
    energy
        .iter()
        .zip(selected)
        .enumerate()
        .filter_map(|(j, (e, s))| {
            let m: Vec<u64> = e.difference(s).copied().collect();
            (!m.is_empty()).then_some((j, m))
        })
        .collect()
}

// Smooth Earth, TX 10 km and RX 2 km high, 4 km apart: the ground bounce is
// 3.7 km longer than the direct ray (12.4 µs), far more than a 2 µs pulse plus
// the target's response support.
fn echo_geometry() -> (Arc<dyn Trajectory>, Arc<dyn Trajectory>) {
    (
        stationary(Ecef::new(WGS84_A_M + 10_000.0, -2_000.0, 0.0)),
        stationary(Ecef::new(WGS84_A_M + 2_000.0, 2_000.0, 0.0)),
    )
}

#[test]
fn an_echo_after_the_direct_pulse_ends_keeps_its_emission_in_later_blocks() {
    let (txt, rxt) = echo_geometry();
    let with = settings(4.0 / 3.0, true);
    let without = settings(4.0 / 3.0, false);
    let (blocks, len) = (30, 10);
    let entities = |l: &Link| vec![periodic(1, l.tx, 10 * US, 40 * US, spec(2 * US, 1, 0))];

    let full = link(Arc::clone(&txt), Arc::clone(&rxt), Some((&with, None)));
    let (mut e, rx) = engine(entities(&full), full.rx);
    let selected = run_blocks(&mut e, rx, &full.links, blocks, len, None);
    let all = e.truth().emissions.clone();
    let prop = Propagation {
        settings: &with,
        terrain: None,
    };
    let energy = energy(&all, &full.geometry, &prop, blocks, len);
    assert!(all.len() >= 7, "{} emissions", all.len());
    assert!(
        energy.worst_lead_s <= 0.0,
        "a reflection arrived {} s before the direct ray",
        energy.worst_lead_s
    );
    let echo_blocks: Vec<usize> = (0..blocks as usize)
        .filter(|&j| !energy.echo_only[j].is_empty())
        .collect();
    assert!(
        echo_blocks.len() >= all.len() - 1,
        "echo-only blocks {echo_blocks:?}"
    );
    assert_eq!(missed(&energy.any, &selected), []);

    // Windows from the direct ray alone lose the echoes.
    let direct = link(txt, rxt, Some((&without, None)));
    let (mut e, rx) = engine(entities(&direct), direct.rx);
    let selected_direct = run_blocks(&mut e, rx, &direct.links, blocks, len, None);
    let lost = missed(&energy.any, &selected_direct);
    assert!(!lost.is_empty());
    for (j, ids) in &lost {
        for id in ids {
            assert!(energy.echo_only[*j].contains(id), "block {j}: {id}");
        }
    }
    let extra: usize = selected
        .iter()
        .zip(&energy.any)
        .map(|(s, e)| s.len() - e.len())
        .sum();
    eprintln!(
        "echo: {} emissions, echo-only blocks {echo_blocks:?}, lost without the \
         reflection window {lost:?}, extra selections {extra} (window +{} ps)",
        all.len(),
        REFLECTED_WINDOW_PS
    );
}

// A 2.2 m strip of flat ground (one coplanar cell; gaps elsewhere supply no
// reflector). The transmitter climbs north at 2 km/s, so the bounce crosses the
// strip at 500 m/s: absent for the first pulses of a 4.9 ms train, present at its
// end. The echo trails the direct ray by 5.5 µs.
#[test]
fn a_reflection_that_appears_during_a_train_is_covered_to_its_last_echo() {
    let t0 = tile(2, 2, 0.002, 0.00002, |_, _| 0.0);
    let txt = uniform([WGS84_A_M + 3_000.0, -1_500.0, -10.0], [0.0, 0.0, 2_000.0]);
    let rxt = stationary(Ecef::new(WGS84_A_M + 1_000.0, 500.0, 0.0));
    let with = settings(4.0 / 3.0, true);
    let without = settings(4.0 / 3.0, false);
    let terrain = Some(Arc::clone(&t0.terrain));
    let (blocks, len) = (3500, 2);
    let train = || spec(2 * US, 50, 100 * US);
    let entities = |l: &Link| vec![periodic(1, l.tx, MS, 20 * MS, train())];

    let full = link(
        Arc::clone(&txt),
        Arc::clone(&rxt),
        Some((&with, terrain.clone())),
    );
    let (mut e, rx) = engine(entities(&full), full.rx);
    let selected = run_blocks(&mut e, rx, &full.links, blocks, len, None);
    let all = e.truth().emissions.clone();
    assert_eq!(all.len(), 1);
    let prop = Propagation {
        settings: &with,
        terrain: Some(&t0.terrain),
    };
    let energy = energy(&all, &full.geometry, &prop, blocks, len);
    let first_echo = energy
        .reflected_emit_ps
        .iter()
        .copied()
        .fold(f64::INFINITY, f64::min);
    let last_echo = energy
        .reflected_emit_ps
        .iter()
        .copied()
        .fold(f64::NEG_INFINITY, f64::max);
    let (start, end) = (
        (all[0].time.as_ps() + all[0].extent.0.as_ps()) as f64,
        (all[0].time.as_ps() + all[0].extent.1.as_ps()) as f64,
    );
    // Partial presence: no echo of the first 1.5 ms of the train, echoes to its end.
    assert!(first_echo > start + 1.5e9, "first echo at {first_echo} ps");
    assert!(end - last_echo < 1.0e6, "last echo at {last_echo} ps");
    assert!(energy.worst_lead_s <= 0.0);
    assert_eq!(missed(&energy.any, &selected), []);

    let direct = link(txt, rxt, Some((&without, terrain)));
    let (mut e, rx) = engine(entities(&direct), direct.rx);
    let selected_direct = run_blocks(&mut e, rx, &direct.links, blocks, len, None);
    let lost = missed(&energy.any, &selected_direct);
    assert!(!lost.is_empty());
    assert!(
        lost.iter()
            .all(|(j, ids)| ids == &vec![0] && energy.echo_only[*j].contains(&0))
    );
    eprintln!(
        "train: echoes from {:.3} ms to {:.3} ms of a {:.3}–{:.3} ms train; lost without the \
         reflection window in blocks {:?}",
        first_echo * 1e-9,
        last_echo * 1e-9,
        start * 1e-9,
        end * 1e-9,
        lost.iter().map(|l| l.0).collect::<Vec<_>>()
    );
}

/// The emissions of entity `id` in the truth log.
fn emitted_by(e: &Engine, id: u32) -> usize {
    e.truth()
        .emissions
        .iter()
        .filter(|x| x.emitter == EntityId(id))
        .count()
}

// Two ground sites 10 m up, 2.2 km apart, either side of a 300 m ridge. The
// responder hears the interrogator through diffraction alone.
#[test]
fn a_responder_behind_a_ridge_falls_below_its_sensitivity() {
    let ridge = tile(61, 5, 0.0005, 0.0005, |_, lon| {
        300.0 * libm::exp(-(lon / 0.001) * (lon / 0.001))
    });
    let (txt, rxt) = (site(-0.01, 10.0), site(0.01, 10.0));
    let free = link(Arc::clone(&txt), Arc::clone(&rxt), None);
    let request = |l: &Link, at: i64| LinkRequest {
        tx: l.tx,
        rx: l.rx,
        emit_time: t(at),
        carrier_uhz: CARRIER,
        power_w: 100.0,
    };
    let p_free = free.links.query(&request(&free, 0)).unwrap();
    let diffraction = settings(4.0 / 3.0, false);
    let reflection = settings(4.0 / 3.0, true);
    let terrain = Some(Arc::clone(&ridge.terrain));
    let blocked = link(
        Arc::clone(&txt),
        Arc::clone(&rxt),
        Some((&diffraction, terrain.clone())),
    );
    let p = blocked.links.query(&request(&blocked, 0)).unwrap();
    assert!(p.obstructed && !p_free.obstructed);
    assert!(p.diffraction_loss_db > 20.0, "{} dB", p.diffraction_loss_db);
    // Timing and every other field are the free-space ones.
    assert_eq!(
        (p.arrival, p.delay_s, p.range_m, p.free_space),
        (
            p_free.arrival,
            p_free.delay_s,
            p_free.range_m,
            p_free.free_space
        )
    );
    let v = libm::pow(10.0, -p.diffraction_loss_db / 20.0);
    assert_eq!(p.received_power_w, p_free.received_power_w * (v * v));
    // A reflection never changes what a listener hears (§26.8).
    let both = link(
        Arc::clone(&txt),
        Arc::clone(&rxt),
        Some((&reflection, terrain)),
    );
    assert_eq!(both.links.query(&request(&both, 0)).unwrap(), p);

    let sensitivity = libm::sqrt(p_free.received_power_w * p.received_power_w);
    let run = |l: &Link| {
        let mut e = Engine::new(EngineConfig::new(7));
        e.add_entity(periodic(1, l.tx, 0, MS, spec(US, 1, 0)))
            .unwrap();
        e.add_entity(EntitySpec {
            id: EntityId(2),
            name: "responder".into(),
            antenna: Some(l.rx),
            aux_antennas: Vec::new(),
            listens_to: vec![EntityId(1)],
            start: None,
            behavior: Box::new(
                Responder::new(EntityId(1), d(10 * US), sensitivity, spec(US, 1, 0)).unwrap(),
            ),
        })
        .unwrap();
        let mut b = CommitBoundary::new();
        for k in 1..=5 {
            e.advance(&mut b, t((k - 1) * MS), t(k * MS), &l.links)
                .unwrap();
        }
        e
    };
    let heard_free = run(&free);
    assert_eq!(emitted_by(&heard_free, 2), 5);
    let behind = run(&blocked);
    assert_eq!(emitted_by(&behind, 2), 0);
    let receptions = &behind.truth().receptions;
    assert_eq!(receptions.len(), 5);

    // Consistent with the renderer: the loss is the held diffraction between the
    // full queries at the update instants around each reception.
    let prop = Propagation {
        settings: &diffraction,
        terrain: Some(&ridge.terrain),
    };
    for r in receptions {
        let lt = light_time::solve_emit(
            &*blocked.geometry.rx,
            &*blocked.geometry.tx,
            AcqInstant::from_truth_time(r.link.emit_time),
        )
        .unwrap();
        let k = lt.rx.instant.ps().as_ps().div_euclid(UPDATE_PS);
        let at = |k: i64| {
            let ti = AcqInstant::from_truth_time(t(k * UPDATE_PS));
            let s = prop
                .solve(&blocked.geometry, None, CARRIER, BoundarySide::Receive, ti)
                .unwrap();
            (ti, s)
        };
        let (a, b) = (at(k), at(k + 1));
        let held = Held::between(Some(&ridge.terrain), (a.0, &a.1), (b.0, &b.1)).unwrap();
        let expected = held.diffraction_at(lt.rx.instant);
        assert!(r.link.obstructed);
        assert_eq!(r.link.diffraction_loss_db, expected.loss_db);
        assert!(r.link.received_power_w < sensitivity);
    }
    eprintln!(
        "ridge: free space {:.3e} W, behind the ridge {:.3e} W ({:.2} dB), sensitivity {:.3e} W",
        p_free.received_power_w, p.received_power_w, p.diffraction_loss_db, sensitivity
    );
}

// The receiver changes velocity at the commit boundary while an echo is in
// flight. The revision keeps the reflection window, leaves emissions and
// committed arrivals unchanged, and replays identically; a maneuver behind the
// boundary is refused without changing anything.
#[test]
fn a_maneuver_with_energy_in_flight_keeps_every_echo_and_committed_arrival() {
    let (txt, _) = echo_geometry();
    let (p0, u0) = ([WGS84_A_M + 2_000.0, 2_000.0, 0.0], [0.0, 0.0, 0.0]);
    let u1 = [0.0, -2_000.0, 0.0];
    let with = settings(4.0 / 3.0, true);
    let (blocks, len, at_block) = (30, 10, 12);
    let entities = |l: &Link| vec![periodic(1, l.tx, 10 * US, 30 * US, spec(2 * US, 1, 0))];
    let before = link(Arc::clone(&txt), uniform(p0, u0), Some((&with, None)));

    // Where the boundary will be when block `at_block` is reached.
    let (mut probe, rx) = engine(entities(&before), before.rx);
    run_blocks(&mut probe, rx, &before.links, at_block, len, None);
    let c = probe.processed();
    let in_flight: Vec<_> = probe
        .truth()
        .arrivals
        .iter()
        .filter(|a| a.arrival >= c)
        .map(|a| a.emission)
        .collect();
    assert!(!in_flight.is_empty(), "no emission in flight at {c:?}");

    let after = link(
        Arc::clone(&txt),
        Arc::new(Switch::new(p0, u0, c, u1)),
        Some((&with, None)),
    );
    let maneuver = |e: &mut Engine, rx| {
        run_blocks(
            e,
            rx,
            &before.links,
            blocks,
            len,
            Some((at_block, &after.links as &dyn LinkQuery)),
        )
    };
    let (mut e, rx) = engine(entities(&before), before.rx);
    let selected = maneuver(&mut e, rx);
    let (mut again, rx2) = engine(entities(&before), before.rx);
    assert_eq!(maneuver(&mut again, rx2), selected);
    assert_eq!(again.truth().arrivals, e.truth().arrivals);

    // Emissions and committed arrivals are unchanged; in-flight arrivals moved.
    let probe_truth = probe.truth();
    for (old, new) in probe_truth.emissions.iter().zip(&e.truth().emissions) {
        assert_eq!(old, new);
    }
    for (old, new) in probe_truth.arrivals.iter().zip(&e.truth().arrivals) {
        if old.arrival < c {
            assert_eq!(old, new);
        }
    }
    assert!(in_flight.iter().any(|id| {
        let find =
            |l: &[iqsim_behavior::ArrivalRecord]| *l.iter().find(|a| a.emission == *id).unwrap();
        find(&probe_truth.arrivals).delay_s != find(&e.truth().arrivals).delay_s
    }));

    let prop = Propagation {
        settings: &with,
        terrain: None,
    };
    let energy = energy(&e.truth().emissions, &after.geometry, &prop, blocks, len);
    assert!(
        (at_block as usize..blocks as usize).any(|j| !energy.echo_only[j].is_empty()),
        "no echo after the maneuver"
    );
    assert_eq!(missed(&energy.any, &selected), []);

    // A maneuver taking effect behind the boundary changes committed arrivals.
    let behind = link(
        txt,
        Arc::new(Switch::new(
            p0,
            u0,
            t(c.as_ps() - 40 * US),
            [0.0, -200_000.0, 0.0],
        )),
        Some((&with, None)),
    );
    let snapshot = probe.truth().arrivals.clone();
    assert!(probe.refresh_links(&behind.links).is_err());
    assert_eq!(probe.truth().arrivals, snapshot);
    eprintln!(
        "maneuver at {} ps: {} emissions in flight, {} emissions in all",
        c.as_ps(),
        in_flight.len(),
        e.truth().emissions.len()
    );
}

// Over smooth ground a bounce between two terminals h₁ and h₂ high and a
// horizontal distance x apart is longer than the direct ray by
// √(x² + (h₁+h₂)²) − √(x² + (h₁−h₂)²), up to 2·min(h₁, h₂) for x → 0. Two
// terminals 140 km up, 20 km apart, stay under the 1 ms limit (0.87 ms on a flat
// Earth); at 170 km (1.07 ms) they are over it, and the full query reports no
// reflection.
#[test]
fn reflections_beyond_the_excess_limit_are_absent() {
    let with = settings(4.0 / 3.0, true);
    let prop = Propagation {
        settings: &with,
        terrain: None,
    };
    let excess = |h: f64| {
        let geometry = PathGeometry {
            rx: stationary(Ecef::new(WGS84_A_M + h, 10_000.0, 0.0)),
            tx: stationary(Ecef::new(WGS84_A_M + h, -10_000.0, 0.0)),
        };
        let at = AcqInstant::from_truth_time(t(MS));
        let s = prop
            .solve(&geometry, None, CARRIER, BoundarySide::Receive, at)
            .unwrap();
        s.reflected.map(|r| r.tau_s - s.direct.tau_s)
    };
    let below = excess(140_000.0).expect("a bounce under the limit");
    assert!(
        below > 0.8e-3 && below <= iqsim_runtime::geometry::MAX_REFLECTED_EXCESS_PS as f64 * 1e-12,
        "{below} s"
    );
    assert_eq!(excess(170_000.0), None);
}
