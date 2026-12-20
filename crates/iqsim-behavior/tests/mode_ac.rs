//! SSR interrogator and Mode A/C transponder on the engine (prompt 12): standard pulse
//! timing, interlace, stagger and jitter, side-lobe suppression, suppression windows,
//! dead time, MTL, reply codes (Mode A, SPI, Mode C) and reproducible randomness.
//! Links come from a mock with chosen powers, so each rule is tested in isolation; the
//! runtime tests exercise the same behaviors through the real antennas.

use std::collections::BTreeMap;

use iqsim_behavior::mode_ac::{decode_reply, uniform_symmetric, uniform_unit};
use iqsim_behavior::{
    AntennaId, CONTROL_CHANNEL, Command, CommandAction, Emission, Engine, EngineConfig, EntityId,
    EntitySpec, InterrogatorConfig, LinkQuery, LinkReport, LinkRequest, ModeAcTransponder,
    SUM_CHANNEL, SsrInterrogator, StateValue, TransponderConfig, TruthLog,
};
use iqsim_core::{CommitBoundary, PhiloxStream, StreamId, StreamKind, TruthDuration, TruthTime};
use iqsim_geo::GillhamCode;
use iqsim_waveform::mode_ac::{Edges, Mode, ReplyBits};

const C: f64 = 299_792_458.0;
const US: i64 = 1_000_000;
const MS: i64 = 1_000_000_000;
const MW: f64 = 1e-3;

fn t(ps: i64) -> TruthTime {
    TruthTime::from_ps(ps)
}

fn d(ps: i64) -> TruthDuration {
    TruthDuration::from_ps(ps)
}

fn dbm(x: f64) -> f64 {
    MW * libm::pow(10.0, x / 10.0)
}

/// Antennas on a line (m); the received power is the transmit power times a chosen
/// link gain (no range law), so each test sets levels directly.
struct Mock {
    pos: Vec<f64>,
    gain: BTreeMap<(u32, u32), f64>,
    altitude_ft: f64,
    /// (TX antenna, from): that antenna radiates nothing from this emission instant
    /// on (a beam that leaves the transponder mid-interrogation).
    fade: Option<(u32, i64)>,
}

impl LinkQuery for Mock {
    fn query(&self, r: &LinkRequest) -> Result<LinkReport, String> {
        let range = (self.pos[r.rx.0 as usize] - self.pos[r.tx.0 as usize]).abs();
        let tau = range / C;
        let mut g = self.gain.get(&(r.tx.0, r.rx.0)).copied().unwrap_or(1.0);
        if let Some((tx, from)) = self.fade
            && tx == r.tx.0
            && r.emit_time.as_ps() >= from
        {
            g = 0.0;
        }
        Ok(LinkReport {
            emit_time: r.emit_time,
            delay_s: tau,
            arrival: t(r.emit_time.as_ps() + (tau * 1e12).ceil() as i64),
            range_m: range,
            free_space: 1.0,
            tx_gain: g,
            rx_gain: 1.0,
            polarization: 1.0,
            shadow: 1.0,
            tx_blocked: false,
            rx_blocked: false,
            obstructed: false,
            diffraction_loss_db: 0.0,
            received_power_w: r.power_w * g,
        })
    }

    fn pressure_altitude_ft(&self, _: AntennaId, _: TruthTime) -> Result<f64, String> {
        Ok(self.altitude_ft)
    }
}

const XPDR: u32 = 100;

fn interrogator_config() -> InterrogatorConfig {
    InterrogatorConfig {
        carrier_uhz: 1_030_000_000_000_000,
        power_w: 1000.0,
        control_power_w: 1000.0,
        pri: d(4 * MS),
        stagger: Vec::new(),
        jitter: d(0),
        interlace: vec![Mode::A, Mode::C],
        edges: Edges::INTERROGATION,
    }
}

fn transponder_config(interrogators: Vec<EntityId>) -> TransponderConfig {
    TransponderConfig {
        carrier_uhz: 1_090_000_000_000_000,
        power_w: 250.0,
        interrogators,
        squawk: 0o4321,
        altitude_reporting: true,
        mtl_w: dbm(-74.0),
        reply_delay: d(3 * US),
        reply_jitter: d(0),
        dead_time: d(100 * US),
        suppression: d(35 * US),
        ident: Vec::new(),
        edges: Edges::REPLY,
    }
}

/// Interrogator `id` with sum antenna `2·id` and control antenna `2·id + 1`.
fn interrogator(id: u32, start: i64, config: InterrogatorConfig) -> EntitySpec {
    EntitySpec {
        id: EntityId(id),
        name: format!("ssr{id}"),
        antenna: Some(AntennaId(2 * id)),
        aux_antennas: vec![AntennaId(2 * id + 1)],
        listens_to: Vec::new(),
        start: Some(t(start)),
        behavior: Box::new(SsrInterrogator::new(config).unwrap()),
    }
}

/// A transponder on antenna `antenna`.
fn transponder(antenna: u32, config: TransponderConfig) -> EntitySpec {
    EntitySpec {
        id: EntityId(XPDR),
        name: "xpdr".into(),
        antenna: Some(AntennaId(antenna)),
        aux_antennas: Vec::new(),
        listens_to: config.interrogators.clone(),
        start: None,
        behavior: Box::new(ModeAcTransponder::new(config).unwrap()),
    }
}

fn run(seed: u64, entities: Vec<EntitySpec>, links: &Mock, until: i64) -> Engine {
    let mut config = EngineConfig::new(seed);
    config.state_interval = Some(d(until));
    let mut engine = Engine::new(config);
    for e in entities {
        engine.add_entity(e).unwrap();
    }
    let mut boundary = CommitBoundary::new();
    let step = 10 * MS;
    let mut at = 0;
    while at < until {
        at = (at + step).min(until);
        engine.advance(&mut boundary, t(at), t(at), links).unwrap();
    }
    engine
}

fn by(log: &TruthLog, emitter: u32) -> Vec<&Emission> {
    log.emissions
        .iter()
        .map(|e| &**e)
        .filter(|e| e.emitter.0 == emitter)
        .collect()
}

/// The final value of `field` for `entity`.
fn state(log: &TruthLog, entity: u32, field: &str) -> u64 {
    let s = log
        .states
        .iter()
        .rev()
        .find(|s| s.entity.0 == entity)
        .expect("a snapshot");
    match s.values.iter().find(|(k, _)| *k == field).unwrap().1 {
        StateValue::UInt(v) => v,
        StateValue::Int(v) => v as u64,
        StateValue::Bool(b) => u64::from(b),
    }
}

/// Twice the half-amplitude leading edge of a pulse, ps.
fn lead_x2(p: &iqsim_behavior::EmittedPulse) -> i64 {
    2 * p.start_ps + p.rise_ps
}

/// Mock positions: ssr1 at 0 (antennas 2, 3), ssr2 at 0 (4, 5), the transponder at
/// 30 km (antenna 0).
fn mock(gains: &[((u32, u32), f64)]) -> Mock {
    Mock {
        pos: vec![30_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        gain: gains.iter().copied().collect(),
        altitude_ft: 12_345.0,
        fade: None,
    }
}

/// P1 at −60 dBm, P2 at `p2_db` relative to P1, at the transponder (antenna 0).
fn levels(ssr: u32, p2_db: f64) -> Vec<((u32, u32), f64)> {
    vec![
        ((2 * ssr, 0), dbm(-60.0) / 1000.0),
        ((2 * ssr + 1, 0), dbm(-60.0 + p2_db) / 1000.0),
    ]
}

#[test]
fn interrogations_follow_the_standard_timing_and_the_interlace() {
    let links = mock(&levels(1, -20.0));
    let engine = run(
        1,
        vec![interrogator(1, MS, interrogator_config())],
        &links,
        30 * MS,
    );
    let log = engine.truth();
    let e = by(log, 1);
    // Ticks at 1, 5, …, 29 ms: 8 interrogations, two emissions each.
    assert_eq!(e.len(), 16);
    for (k, pair) in e.chunks(2).enumerate() {
        let (sum, control) = (pair[0], pair[1]);
        assert_eq!(sum.time, t(MS + k as i64 * 4 * MS));
        assert_eq!(control.time, sum.time);
        assert_eq!(
            (sum.channel, control.channel),
            (SUM_CHANNEL, CONTROL_CHANNEL)
        );
        assert_eq!(sum.antenna, AntennaId(2));
        assert_eq!(control.antenna, AntennaId(3));
        let (p1, p3, p2) = (&sum.pulses[0], &sum.pulses[1], &control.pulses[0]);
        let spacing = if k % 2 == 0 { 8 * US } else { 21 * US };
        assert_eq!(lead_x2(p3) - lead_x2(p1), 2 * spacing, "tick {k}");
        assert_eq!(lead_x2(p2) - lead_x2(p1), 2 * 2 * US);
        for p in [p1, p2, p3] {
            // 0.8 µs between half-amplitude points (75 ns rise, 100 ns fall).
            let width_x2 = 2 * p.fall_start_ps + p.fall_ps - lead_x2(p);
            assert!((width_x2 - 1_600_000).abs() <= 1, "{p:?}");
            assert_eq!((p.rise_ps, p.fall_ps), (75_000, 100_000));
        }
        assert_eq!(sum.carrier_uhz, 1_030_000_000_000_000);
    }
    assert_eq!(state(log, 1, "mode_a"), 4);
    assert_eq!(state(log, 1, "mode_c"), 4);
}

#[test]
fn stagger_and_jitter_set_the_intervals_reproducibly() {
    let config = InterrogatorConfig {
        stagger: vec![d(0), d(37 * US), d(-23 * US)],
        jitter: d(5 * US),
        interlace: vec![Mode::A, Mode::A, Mode::C],
        ..interrogator_config()
    };
    let links = mock(&[]);
    let times = |seed: u64| -> Vec<i64> {
        let engine = run(
            seed,
            vec![interrogator(1, 0, config.clone())],
            &links,
            60 * MS,
        );
        by(engine.truth(), 1)
            .iter()
            .filter(|e| e.channel == SUM_CHANNEL)
            .map(|e| e.time.as_ps())
            .collect()
    };
    let a = times(7);
    assert_eq!(a, times(7));
    let b = times(8);
    assert_ne!(a, b);
    // Every interval is PRI + stagger[k mod 3] + a jitter within ±5 µs, drawn from
    // the entity's PRI-jitter stream at counter k.
    let stream = PhiloxStream::new(7, 1, StreamId::new(StreamKind::Behavior, 0));
    let mut jitters = Vec::new();
    for (k, w) in a.windows(2).enumerate() {
        let stagger = [0, 37 * US, -23 * US][k % 3];
        let j = w[1] - w[0] - 4 * MS - stagger;
        assert!(j.abs() <= 5 * US, "{j}");
        assert_eq!(j, uniform_symmetric(stream, k as u64, 5 * US));
        jitters.push(j);
    }
    // The jitter is not degenerate.
    assert!(jitters.iter().any(|&j| j > US) && jitters.iter().any(|&j| j < -US));
    // The interlace A, A, C.
    let engine = run(7, vec![interrogator(1, 0, config.clone())], &links, 60 * MS);
    let modes: Vec<i64> = by(engine.truth(), 1)
        .iter()
        .filter(|e| e.channel == SUM_CHANNEL)
        .map(|e| (lead_x2(&e.pulses[1]) - lead_x2(&e.pulses[0])) / 2)
        .collect();
    for (k, s) in modes.iter().enumerate() {
        assert_eq!(*s, if k % 3 == 2 { 21 * US } else { 8 * US });
    }
    // A PRI shorter than an interrogation is refused.
    let bad = InterrogatorConfig {
        pri: d(30 * US),
        jitter: d(10 * US),
        ..interrogator_config()
    };
    assert!(SsrInterrogator::new(bad).is_err());
}

/// Every reply of the transponder: (P3 arrival it answers, reply emission).
fn replies(log: &TruthLog) -> Vec<&Emission> {
    by(log, XPDR)
}

#[test]
fn replies_carry_the_code_the_altitude_and_spi_at_the_standard_delay() {
    let mut x = transponder_config(vec![EntityId(1)]);
    // SPI between 6 and 14 ms.
    x.ident = vec![(t(6 * MS), t(14 * MS))];
    let links = mock(&levels(1, -20.0));
    let engine = run(
        3,
        vec![
            interrogator(1, MS, interrogator_config()),
            transponder(0, x),
        ],
        &links,
        30 * MS,
    );
    let log = engine.truth();
    let r = replies(log);
    assert_eq!(r.len(), 8);
    let alt = GillhamCode::encode_pressure_altitude_ft(12_345.0).unwrap();
    assert_eq!(alt.altitude_ft(), 12_300);
    let g = alt.bits();
    for (k, reply) in r.iter().enumerate() {
        let (bits, spi) = decode_reply(&reply.pulses).expect("a well-formed reply");
        let mode_a = k % 2 == 0;
        if mode_a {
            assert_eq!(bits.squawk(), 0o4321);
            // Interrogations at 1, 9, 17, 25 ms (Mode A): SPI only at 9 ms.
            assert_eq!(spi, k == 2, "reply {k}");
        } else {
            assert!(!spi);
            let expect = ReplyBits {
                a1: g.a1,
                a2: g.a2,
                a4: g.a4,
                b1: g.b1,
                b2: g.b2,
                b4: g.b4,
                c1: g.c1,
                c2: g.c2,
                c4: g.c4,
                d1: g.d1,
                d2: g.d2,
                d4: g.d4,
            };
            assert_eq!(bits, expect, "reply {k}");
        }
        // The reply answers the sum emission; F1's half-amplitude point is 3 µs after
        // P3's at the transponder (within the ½ ps rounding of each edge).
        let cause = reply.cause.trigger.expect("a trigger");
        let interrogation = log.emissions[cause.0 as usize].clone();
        assert_eq!(interrogation.channel, SUM_CHANNEL);
        let rx = log
            .receptions
            .iter()
            .find(|r| r.emission == cause && r.listener.0 == XPDR)
            .unwrap();
        let p3_x2 = 2 * rx.link.arrival.as_ps() + lead_x2(&interrogation.pulses[1]);
        let f1_x2 = 2 * reply.time.as_ps() + lead_x2(&reply.pulses[0]);
        // Exact: both rises are even, so no rounding is involved.
        assert_eq!(f1_x2 - p3_x2, 2 * 3 * US);
        assert_eq!(reply.carrier_uhz, 1_090_000_000_000_000);
    }
    assert_eq!(state(log, XPDR, "replies_a"), 4);
    assert_eq!(state(log, XPDR, "replies_c"), 4);
    assert_eq!(state(log, XPDR, "altitude_ft"), 12_300);
}

#[test]
fn a_transponder_in_the_sidelobes_is_suppressed() {
    // P2 at or above P1 (a sidelobe): no reply, and every interrogation counts as
    // suppressed. P2 9 dB or more below P1 (the main beam): every interrogation gets a
    // reply.
    for (p2_db, replies_expected) in [(0.0, 0), (3.0, 0), (-9.0, 8), (-20.0, 8)] {
        let links = mock(&levels(1, p2_db));
        let engine = run(
            5,
            vec![
                interrogator(1, MS, interrogator_config()),
                transponder(0, transponder_config(vec![EntityId(1)])),
            ],
            &links,
            30 * MS,
        );
        let log = engine.truth();
        assert_eq!(replies(log).len(), replies_expected, "P2 {p2_db} dB");
        assert_eq!(
            state(log, XPDR, "sls_suppressed"),
            8 - replies_expected as u64,
            "P2 {p2_db} dB"
        );
        assert_eq!(state(log, XPDR, "heard"), 8);
    }
    // Without a P2 (no control emission) there is nothing to suppress.
    let mut quiet = interrogator_config();
    quiet.control_power_w = 0.0;
    let links = mock(&levels(1, 10.0));
    let engine = run(
        5,
        vec![
            interrogator(1, MS, quiet),
            transponder(0, transponder_config(vec![EntityId(1)])),
        ],
        &links,
        30 * MS,
    );
    assert_eq!(replies(engine.truth()).len(), 8);
}

#[test]
fn the_sls_band_replies_with_the_specified_probability() {
    // P2 4.5 dB below P1: half way through the 0–9 dB band, so each interrogation is
    // answered with probability ½, decided by the transponder's SLS stream.
    let links = mock(&levels(1, -4.5));
    let config = InterrogatorConfig {
        pri: d(MS),
        ..interrogator_config()
    };
    let engine = run(
        9,
        vec![
            interrogator(1, 0, config),
            transponder(0, transponder_config(vec![EntityId(1)])),
        ],
        &links,
        400 * MS,
    );
    let log = engine.truth();
    let n = state(log, XPDR, "heard");
    let draws = state(log, XPDR, "sls_draws");
    let replied = replies(log).len() as u64;
    assert_eq!(draws, n);
    assert_eq!(replied + state(log, XPDR, "sls_suppressed"), n);
    // The replies are exactly the draws below the threshold.
    let stream = PhiloxStream::new(9, XPDR, StreamId::new(StreamKind::Behavior, 1));
    let margin = 10.0 * libm::log10(dbm(-60.0) / dbm(-64.5));
    let expected = (0..draws)
        .filter(|&k| uniform_unit(stream, k) < margin / 9.0)
        .count() as u64;
    assert_eq!(replied, expected);
    // 400 draws at p = ½: within 5 σ (σ = 10).
    assert!((replied as i64 - 200).abs() < 50, "{replied}");
}

#[test]
fn a_suppression_window_blocks_other_interrogators() {
    // ssr1 reaches the transponder through a sidelobe (P2 = P1: it suppresses for
    // 35 µs from its P2); ssr2's main beam interrogates 20 µs later (inside the
    // window) and, in the second run, 60 µs later (outside it).
    let mut gains = levels(1, 0.0);
    gains.extend(levels(2, -20.0));
    let links = mock(&gains);
    let x = transponder_config(vec![EntityId(1), EntityId(2)]);
    for (offset, answered) in [(20 * US, 0), (60 * US, 4)] {
        let mut config = interrogator_config();
        config.pri = d(7 * MS);
        let engine = run(
            2,
            vec![
                interrogator(1, MS, config.clone()),
                interrogator(2, MS + offset, config),
                transponder(0, x.clone()),
            ],
            &links,
            28 * MS,
        );
        let log = engine.truth();
        assert_eq!(replies(log).len(), answered, "offset {offset}");
        assert_eq!(state(log, XPDR, "sls_suppressed"), 4);
        assert_eq!(state(log, XPDR, "suppressed"), 4 - answered as u64);
    }
}

#[test]
fn dead_time_follows_every_reply() {
    // Two main-beam interrogators. ssr2 interrogates `offset` after ssr1. The reply to
    // ssr1 ends ≈ 3 + 8 (Mode A P3) + 21 µs after ssr1's P1, and the dead time lasts
    // 100 µs after that: an ssr2 interrogation 80 µs later is dropped, one 200 µs
    // later is answered.
    let mut gains = levels(1, -20.0);
    gains.extend(levels(2, -20.0));
    let links = mock(&gains);
    let x = transponder_config(vec![EntityId(1), EntityId(2)]);
    let mut config = interrogator_config();
    config.interlace = vec![Mode::A];
    for (offset, total, dropped) in [(80 * US, 4, 4), (200 * US, 8, 0)] {
        let engine = run(
            4,
            vec![
                interrogator(1, MS, config.clone()),
                interrogator(2, MS + offset, config.clone()),
                transponder(0, x.clone()),
            ],
            &links,
            16 * MS,
        );
        let log = engine.truth();
        assert_eq!(replies(log).len(), total, "offset {offset}");
        assert_eq!(state(log, XPDR, "dead_time"), dropped, "offset {offset}");
        // Every reply answers ssr1 when ssr2 is dropped.
        if dropped > 0 {
            for r in replies(log) {
                let cause = r.cause.trigger.unwrap();
                assert_eq!(log.emissions[cause.0 as usize].emitter, EntityId(1));
            }
        }
    }
    // The dead time is measured from the end of the reply: with no dead time an
    // interrogation 80 µs later is answered.
    let mut quick = x.clone();
    quick.dead_time = d(0);
    let engine = run(
        4,
        vec![
            interrogator(1, MS, config.clone()),
            interrogator(2, MS + 80 * US, config),
            transponder(0, quick),
        ],
        &links,
        16 * MS,
    );
    assert_eq!(replies(engine.truth()).len(), 8);
}

#[test]
fn interrogations_below_mtl_are_not_answered() {
    // P1 and P3 at −74 dBm reach MTL exactly; 0.1 dB less does not.
    for (p1_dbm, expected) in [(-74.0, 8), (-74.1, 0)] {
        let links = mock(&[
            ((2, 0), dbm(p1_dbm) / 1000.0),
            ((3, 0), dbm(p1_dbm - 20.0) / 1000.0),
        ]);
        let engine = run(
            6,
            vec![
                interrogator(1, MS, interrogator_config()),
                transponder(0, transponder_config(vec![EntityId(1)])),
            ],
            &links,
            30 * MS,
        );
        let log = engine.truth();
        assert_eq!(replies(log).len(), expected, "{p1_dbm} dBm");
        assert_eq!(state(log, XPDR, "below_mtl"), 8 - expected as u64);
    }
}

#[test]
fn reply_jitter_is_reproducible_and_bounded() {
    let mut x = transponder_config(vec![EntityId(1)]);
    x.reply_jitter = d(50_000);
    let config = InterrogatorConfig {
        pri: d(MS),
        ..interrogator_config()
    };
    let links = mock(&levels(1, -20.0));
    let delays = |seed: u64| -> Vec<i64> {
        let engine = run(
            seed,
            vec![
                interrogator(1, 0, config.clone()),
                transponder(0, x.clone()),
            ],
            &links,
            100 * MS,
        );
        let log = engine.truth().clone();
        replies(&log)
            .iter()
            .map(|r| {
                let cause = r.cause.trigger.unwrap();
                let i = &log.emissions[cause.0 as usize];
                let rx = log
                    .receptions
                    .iter()
                    .find(|q| q.emission == cause && q.listener.0 == XPDR)
                    .unwrap();
                let p3_x2 = 2 * rx.link.arrival.as_ps() + lead_x2(&i.pulses[1]);
                (2 * r.time.as_ps() + lead_x2(&r.pulses[0]) - p3_x2) / 2
            })
            .collect()
    };
    let a = delays(11);
    assert_eq!(a.len(), 100);
    assert_eq!(a, delays(11));
    assert_ne!(a, delays(12));
    for &x in &a {
        // 3 µs ± 50 ns, plus the ps rounding of the half-amplitude points.
        assert!((x - 3 * US).abs() <= 50_001, "{x}");
    }
    let spread = a.iter().max().unwrap() - a.iter().min().unwrap();
    assert!(spread > 80_000, "{spread}");
    // The whole truth log is identical across runs with the same seed.
    let truth = |seed| {
        run(
            seed,
            vec![
                interrogator(1, 0, config.clone()),
                transponder(0, x.clone()),
            ],
            &links,
            20 * MS,
        )
        .truth()
        .clone()
    };
    assert_eq!(truth(11), truth(11));
}

#[test]
fn mode_c_without_altitude_reporting_sends_framing_only() {
    let mut x = transponder_config(vec![EntityId(1)]);
    x.altitude_reporting = false;
    let links = mock(&levels(1, -20.0));
    let engine = run(
        3,
        vec![
            interrogator(1, MS, interrogator_config()),
            transponder(0, x),
        ],
        &links,
        10 * MS,
    );
    let log = engine.truth();
    let r = replies(log);
    assert_eq!(r.len(), 3);
    // Mode C without altitude reporting: F1 and F2 only.
    assert_eq!(r[1].pulses.len(), 2);
    assert_eq!(
        decode_reply(&r[1].pulses),
        Some((ReplyBits::default(), false))
    );
    assert_eq!(state(log, XPDR, "no_altitude"), 1);
    // A config with an invalid squawk is refused.
    let mut bad = transponder_config(vec![EntityId(1)]);
    bad.squawk = 0o10000;
    assert!(ModeAcTransponder::new(bad).is_err());
}

/// The reply delay is rounded once, not twice: with odd rises on both sides (75 001
/// ps) F1's half-amplitude point is within ½ ps of P3's + 3 µs (it used to be 1 ps
/// early: P3's half point and F1's half rise were each rounded).
#[test]
fn the_reply_delay_is_exact_to_half_a_picosecond() {
    let odd = Edges {
        rise_ps: 75_001,
        fall_ps: 100_001,
    };
    let mut ic = interrogator_config();
    ic.edges = odd;
    let mut x = transponder_config(vec![EntityId(1)]);
    x.edges = odd;
    let links = mock(&levels(1, -20.0));
    let engine = run(
        9,
        vec![interrogator(1, MS, ic), transponder(0, x)],
        &links,
        10 * MS,
    );
    let log = engine.truth();
    assert_eq!(replies(log).len(), 3);
    for reply in replies(log) {
        let cause = reply.cause.trigger.unwrap();
        let p3 = &log.emissions[cause.0 as usize].pulses[1];
        let rx = log
            .receptions
            .iter()
            .find(|r| r.emission == cause && r.listener.0 == XPDR)
            .unwrap();
        let p3_x2 = 2 * rx.link.arrival.as_ps() + lead_x2(p3);
        let f1_x2 = 2 * reply.time.as_ps() + lead_x2(&reply.pulses[0]);
        assert!(
            (0..=1).contains(&(f1_x2 - p3_x2 - 2 * 3 * US)),
            "{}",
            f1_x2 - p3_x2
        );
    }
}

/// Another interrogator's suppressing P2 at exactly the instant of P3 suppresses the
/// pair, whatever order the two events were scheduled in; 1 ps later it does not.
#[test]
fn a_suppression_starting_exactly_at_p3_counts() {
    // ssr1: main beam, Mode A, P1 at 1 ms. ssr2: sidelobe (P2 = P1), its P2 2 µs
    // after its P1; starting 6 µs after ssr1 puts its P2 exactly on ssr1's P3.
    let mut gains = levels(1, -20.0);
    gains.extend(levels(2, 0.0));
    let links = mock(&gains);
    let mut config = interrogator_config();
    config.interlace = vec![Mode::A];
    for (offset, answered) in [(6 * US - 1, 0), (6 * US, 0), (6 * US + 1, 1)] {
        let engine = run(
            5,
            vec![
                interrogator(1, MS, config.clone()),
                interrogator(2, MS + offset, config.clone()),
                transponder(0, transponder_config(vec![EntityId(1), EntityId(2)])),
            ],
            &links,
            3 * MS,
        );
        let log = engine.truth();
        assert_eq!(replies(log).len(), answered, "offset {offset}");
        assert_eq!(state(log, XPDR, "suppressed"), 1 - answered as u64);
        assert_eq!(state(log, XPDR, "sls_suppressed"), 1);
    }
}

/// A reply cancelled before it starts (disabled after P3, before F1) leaves no dead
/// time: once re-enabled, the transponder answers the next interrogation.
#[test]
fn a_cancelled_reply_leaves_no_dead_time() {
    let mut gains = levels(1, -20.0);
    gains.extend(levels(2, -20.0));
    let links = mock(&gains);
    let mut config = interrogator_config();
    config.interlace = vec![Mode::A];
    // ssr1's P3 reaches the transponder ≈ 1 ms + 108.1 µs, its reply would start ≈
    // 111 µs; disable at 110 µs, enable at 130 µs. ssr2's P1 arrives ≈ 160 µs, inside
    // the dead time a radiated reply would have caused.
    let mut cfg = EngineConfig::new(6);
    cfg.state_interval = Some(d(3 * MS));
    let mut engine = Engine::new(cfg);
    for e in [
        interrogator(1, MS, config.clone()),
        interrogator(2, MS + 60 * US, config),
        transponder(0, transponder_config(vec![EntityId(1), EntityId(2)])),
    ] {
        engine.add_entity(e).unwrap();
    }
    let mut b = CommitBoundary::new();
    for (at, on) in [(MS + 110 * US, false), (MS + 130 * US, true)] {
        engine.advance(&mut b, t(at), t(at), &links).unwrap();
        let a = engine
            .admit(
                &b,
                t(at),
                Command {
                    target: EntityId(XPDR),
                    action: CommandAction::SetEnabled(on),
                },
            )
            .unwrap();
        assert_eq!(a.effective, t(at));
    }
    engine
        .advance(&mut b, t(3 * MS), t(3 * MS), &links)
        .unwrap();
    let log = engine.truth();
    let r = replies(log);
    assert_eq!(r.len(), 1);
    assert_eq!(
        log.emissions[r[0].cause.trigger.unwrap().0 as usize].emitter,
        EntityId(2)
    );
    assert_eq!(state(log, XPDR, "disabled"), 1);
    assert_eq!(state(log, XPDR, "dead_time"), 0);
}

/// Each pulse has its own link budget: a beam that leaves the transponder between P1
/// and P3 (P3 radiated with no gain) is below MTL and gets no reply, although the
/// link at the interrogation's start was strong.
#[test]
fn each_pulse_is_received_with_its_own_link_budget() {
    let mut config = interrogator_config();
    config.interlace = vec![Mode::C];
    for (fade, answered, low) in [(None, 1, 0), (Some((2, MS + 5 * US)), 0, 1)] {
        let mut links = mock(&levels(1, -20.0));
        links.fade = fade;
        let engine = run(
            7,
            vec![
                interrogator(1, MS, config.clone()),
                transponder(0, transponder_config(vec![EntityId(1)])),
            ],
            &links,
            3 * MS,
        );
        let log = engine.truth();
        assert_eq!(replies(log).len(), answered);
        assert_eq!(state(log, XPDR, "below_mtl"), low);
    }
}

/// The dead time ends exactly where it should: an interrogation whose P1 arrives at
/// the end of the dead time is answered, one 1 ps earlier is not.
#[test]
fn dead_time_ends_exactly() {
    let mut gains = levels(1, -20.0);
    gains.extend(levels(2, -20.0));
    let links = mock(&gains);
    let mut config = interrogator_config();
    config.interlace = vec![Mode::A];
    let x = transponder_config(vec![EntityId(1), EntityId(2)]);
    let entities = |start2: i64| {
        vec![
            interrogator(1, MS, config.clone()),
            interrogator(2, start2, config.clone()),
            transponder(0, x.clone()),
        ]
    };
    // The reply to ssr1 (ssr2 far later), and where its dead time ends.
    let first = run(8, entities(3 * MS), &links, 2 * MS);
    let r = replies(first.truth())[0].clone();
    let end = r
        .pulses
        .iter()
        .map(|p| p.fall_start_ps + p.fall_ps)
        .max()
        .unwrap();
    let dead_until = r.time.as_ps() + end + 100 * US;
    // ssr2's P1 half-amplitude point at the transponder: start + ⌈τ⌉ + rise/2.
    let tau = (30_000.0 / C * 1e12).ceil() as i64;
    let start2 = dead_until - tau - Edges::INTERROGATION.rise_ps / 2;
    for (s, answered) in [(start2, 2), (start2 - 1, 1)] {
        let engine = run(8, entities(s), &links, 4 * MS);
        assert_eq!(replies(engine.truth()).len(), answered, "start {s}");
    }
}

/// A generic responder whose source is an SSR answers only the sum channel: once per
/// interrogation, never to the control emission (whose P2 arrives 2 µs after the
/// emission instant the reception is delivered at).
#[test]
fn a_generic_responder_ignores_the_control_channel() {
    let links = mock(&levels(1, -20.0));
    let pulse = iqsim_behavior::EmissionSpec {
        carrier_uhz: 1_090_000_000_000_000,
        power_w: 1.0,
        pulses: vec![iqsim_behavior::EmittedPulse {
            start_ps: 0,
            rise_ps: 50_000,
            fall_start_ps: 450_000,
            fall_ps: 50_000,
            amplitude: 1.0,
        }],
    };
    let responder = EntitySpec {
        id: EntityId(XPDR),
        name: "echo".into(),
        antenna: Some(AntennaId(0)),
        aux_antennas: Vec::new(),
        listens_to: vec![EntityId(1)],
        start: None,
        behavior: Box::new(iqsim_behavior::Responder::new(EntityId(1), d(0), 0.0, pulse).unwrap()),
    };
    let engine = run(
        10,
        vec![interrogator(1, MS, interrogator_config()), responder],
        &links,
        10 * MS,
    );
    let log = engine.truth();
    let r = by(log, XPDR);
    assert_eq!(r.len(), 3);
    for reply in r {
        let cause = &log.emissions[reply.cause.trigger.unwrap().0 as usize];
        assert_eq!(cause.channel, SUM_CHANNEL);
    }
}
