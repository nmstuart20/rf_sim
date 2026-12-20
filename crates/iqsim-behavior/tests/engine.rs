//! Engine tests: ordering, lookahead, admission at the commit boundary, replay of
//! logged admissions, causal links and determinism (prompt 11).

use iqsim_behavior::{
    AntennaId, Behavior, Command, CommandAction, Ctx, EmissionSpec, EmittedPulse, Engine,
    EngineConfig, EngineError, EntityId, EntitySpec, EventKind, IngressSeq, LinkQuery, LinkReport,
    LinkRequest, Outcome, Periodic, RenderReceiver, Responder, RxId, StateValue, TruthLog,
    single_pulse,
};
use iqsim_core::{CommitBoundary, TruthDuration, TruthTime};

const C: f64 = 299_792_458.0;
const MS: i64 = 1_000_000_000;
const US: i64 = 1_000_000;

fn t(ps: i64) -> TruthTime {
    TruthTime::from_ps(ps)
}

fn d(ps: i64) -> TruthDuration {
    TruthDuration::from_ps(ps)
}

/// Static antennas on a line (metres); free-space delay and a 1/R² power law.
struct Line(Vec<f64>);

impl LinkQuery for Line {
    fn query(&self, r: &LinkRequest) -> Result<LinkReport, String> {
        let (a, b) = (self.0[r.tx.0 as usize], self.0[r.rx.0 as usize]);
        let range = (b - a).abs();
        if range == 0.0 {
            return Err("coincident antennas".to_owned());
        }
        let tau = range / C;
        let arrival = r.emit_time.as_ps() + (tau * 1e12).ceil() as i64;
        let free_space = 1.0 / (range * range);
        Ok(LinkReport {
            emit_time: r.emit_time,
            delay_s: tau,
            arrival: t(arrival),
            range_m: range,
            free_space,
            tx_gain: 1.0,
            rx_gain: 1.0,
            polarization: 1.0,
            shadow: 1.0,
            tx_blocked: false,
            rx_blocked: false,
            obstructed: false,
            diffraction_loss_db: 0.0,
            received_power_w: r.power_w * free_space,
        })
    }
}

fn pulse_spec(width_ps: i64, amplitude: f32) -> EmissionSpec {
    EmissionSpec {
        carrier_uhz: 1_090_000_000_000_000,
        power_w: 100.0,
        pulses: vec![EmittedPulse {
            amplitude,
            ..single_pulse(d(width_ps), d(50_000), d(50_000))
        }],
    }
}

fn periodic(id: u32, antenna: u32, start: i64, interval: i64) -> EntitySpec {
    EntitySpec {
        id: EntityId(id),
        name: format!("p{id}"),
        antenna: Some(AntennaId(antenna)),
        aux_antennas: Vec::new(),
        listens_to: Vec::new(),
        start: Some(t(start)),
        behavior: Box::new(Periodic::new(d(interval), pulse_spec(US, 1.0)).unwrap()),
    }
}

/// Emits at start, and schedules two timers at the same instant whose emissions carry
/// the timer tag as their amplitude.
#[derive(Debug)]
struct Twins;

impl Behavior for Twins {
    fn kind(&self) -> &'static str {
        "twins"
    }
    fn handle(&mut self, ctx: &mut Ctx<'_>, event: &EventKind) -> Result<(), String> {
        match event {
            EventKind::Start => {
                ctx.emit(pulse_spec(US, 1.0));
                // Scheduled in the order 2, 1: they must run in that order.
                ctx.schedule_after(d(MS), 2)?;
                ctx.schedule_after(d(MS), 1)?;
            }
            EventKind::Timer { tag } => ctx.emit(pulse_spec(US, *tag as f32 + 10.0)),
            _ => {}
        }
        Ok(())
    }
    fn state(&self) -> Vec<(&'static str, StateValue)> {
        Vec::new()
    }
}

fn twins(id: u32) -> EntitySpec {
    EntitySpec {
        id: EntityId(id),
        name: format!("t{id}"),
        antenna: Some(AntennaId(0)),
        aux_antennas: Vec::new(),
        listens_to: Vec::new(),
        start: Some(t(0)),
        behavior: Box::new(Twins),
    }
}

fn emission_order(log: &TruthLog) -> Vec<(i64, u32, f32)> {
    log.emissions
        .iter()
        .map(|e| (e.time.as_ps(), e.emitter.0, e.pulses[0].amplitude))
        .collect()
}

#[test]
fn ties_resolve_by_time_entity_and_scheduling_order_whatever_the_insertion_order() {
    let ids = [7_u32, 3, 5];
    let orders = [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ];
    let line = Line(vec![0.0, 1000.0]);
    let mut reference = None;
    for order in orders {
        let mut e = Engine::new(EngineConfig::new(1));
        for &i in &order {
            e.add_entity(twins(ids[i])).unwrap();
        }
        let mut b = CommitBoundary::new();
        e.advance(&mut b, t(0), t(5 * MS), &line).unwrap();
        let got = emission_order(e.truth());
        // Entity order 3, 5, 7 at each instant; the same-time timers in the order
        // they were scheduled (tag 2, then 1).
        assert_eq!(
            got,
            vec![
                (0, 3, 1.0),
                (0, 5, 1.0),
                (0, 7, 1.0),
                (MS, 3, 12.0),
                (MS, 3, 11.0),
                (MS, 5, 12.0),
                (MS, 5, 11.0),
                (MS, 7, 12.0),
                (MS, 7, 11.0),
            ]
        );
        match &reference {
            None => reference = Some(e.truth().clone()),
            Some(r) => assert_eq!(r, e.truth()),
        }
    }
}

#[test]
fn commands_precede_entity_events_at_equal_times_and_follow_ingress_order() {
    let line = Line(vec![0.0, 1000.0]);
    let mut e = Engine::new(EngineConfig::new(1));
    e.add_entity(periodic(3, 0, 0, MS)).unwrap();
    e.add_entity(periodic(9, 0, 0, MS)).unwrap();
    let b = CommitBoundary::new();
    // At 2 ms: entity 3 is disabled before its timer. At 3 ms: disabled then
    // re-enabled (ingress order), so it emits.
    for (at, on, who) in [(2, false, 3), (3, false, 3), (3, true, 3), (2, false, 9)] {
        let a = e
            .admit(
                &b,
                t(at * MS),
                Command {
                    target: EntityId(who),
                    action: CommandAction::SetEnabled(on),
                },
            )
            .unwrap();
        assert_eq!(a.outcome, Outcome::Accepted);
        assert_eq!(a.effective, t(at * MS));
    }
    let mut b = b;
    e.advance(&mut b, t(0), t(4 * MS + 1), &line).unwrap();
    let times = |who: u32| -> Vec<i64> {
        e.truth()
            .emissions
            .iter()
            .filter(|x| x.emitter == EntityId(who))
            .map(|x| x.time.as_ps() / MS)
            .collect()
    };
    assert_eq!(times(3), vec![0, 1, 3, 4]);
    assert_eq!(times(9), vec![0, 1]);
    let applied: Vec<u64> = e.truth().applied.iter().map(|a| a.ingress.0).collect();
    assert_eq!(applied, vec![0, 3, 1, 2]);
}

#[test]
fn an_admitted_command_cannot_be_overtaken_by_behavior_advancement() {
    let line = Line(vec![0.0, 1000.0]);
    let mut e = Engine::new(EngineConfig::new(1));
    e.add_entity(periodic(4, 0, 0, MS)).unwrap();
    let mut b = CommitBoundary::new();
    e.advance(&mut b, t(0), t(10 * MS), &line).unwrap();
    assert_eq!(b.c(), t(10 * MS));
    assert_eq!(e.processed(), t(10 * MS));
    let before = e.truth().emissions.len();
    assert_eq!(before, 10, "emissions at 0..9 ms");

    // Requested in the past: it takes effect at C, which is exactly the next timer.
    let disable = Command {
        target: EntityId(4),
        action: CommandAction::SetEnabled(false),
    };
    let a = e.admit(&b, t(2 * MS), disable).unwrap();
    assert_eq!((a.requested, a.effective), (t(2 * MS), t(10 * MS)));
    // Committed state is untouched.
    assert_eq!(e.truth().emissions.len(), before);
    assert_eq!(e.pending_commands(), vec![a.ingress]);

    // The command runs before the entity's own event at 10 ms: nothing at or after it.
    e.advance(&mut b, t(10 * MS), t(20 * MS), &line).unwrap();
    assert_eq!(e.truth().emissions.len(), before);
    assert_eq!(e.truth().applied[0].time, t(10 * MS));
    assert!(e.pending_commands().is_empty());

    // Advancing with a boundary behind the engine is refused, and so is admitting
    // through one.
    let mut stale = CommitBoundary::starting_at(t(5 * MS));
    assert!(matches!(
        e.advance(&mut stale, t(20 * MS), t(25 * MS), &line),
        Err(EngineError::BoundaryBehind { .. })
    ));
    assert!(matches!(
        e.admit(&stale, t(0), disable),
        Err(EngineError::BoundaryBehind { .. })
    ));
    // Behavior cannot run further ahead of rendering than the latency budget.
    assert!(matches!(
        e.advance(&mut b, t(20 * MS), t(121 * MS), &line),
        Err(EngineError::LatencyBudget { .. })
    ));
    // An unknown target is rejected but numbered and logged.
    let r = e
        .admit(
            &b,
            t(30 * MS),
            Command {
                target: EntityId(99),
                action: CommandAction::SetEnabled(true),
            },
        )
        .unwrap();
    assert!(matches!(r.outcome, Outcome::Rejected(_)));
    assert_eq!(r.ingress.0, 1);
    assert_eq!(e.truth().admissions.len(), 2);
}

#[test]
fn logged_admissions_replay_identically_whatever_the_advance_pattern() {
    let line = Line(vec![0.0, 30_000.0, 3_000_000.0]);
    let build = || {
        let mut cfg = EngineConfig::new(5);
        cfg.state_interval = Some(d(MS));
        let mut e = Engine::new(cfg);
        e.add_entity(periodic(1, 0, 0, 700 * US)).unwrap();
        e.add_entity(EntitySpec {
            id: EntityId(2),
            name: "r".into(),
            antenna: Some(AntennaId(2)),
            aux_antennas: Vec::new(),
            listens_to: vec![EntityId(1)],
            start: None,
            behavior: Box::new(
                Responder::new(EntityId(1), d(3 * US), 0.0, pulse_spec(US, 1.0)).unwrap(),
            ),
        })
        .unwrap();
        e
    };
    // Live: advance in 1 ms steps; disable the responder late (requested 3 ms, after
    // lookahead reached 6 ms), then re-enable it.
    let mut live = build();
    let mut b = CommitBoundary::new();
    let mut log = Vec::new();
    for k in 1..=20 {
        live.advance(&mut b, t((k - 1) * MS), t(k * MS), &line)
            .unwrap();
        if k == 6 {
            log.push(
                live.admit(
                    &b,
                    t(3 * MS),
                    Command {
                        target: EntityId(2),
                        action: CommandAction::SetEnabled(false),
                    },
                )
                .unwrap(),
            );
        }
        if k == 11 {
            log.push(
                live.admit(
                    &b,
                    t(14 * MS),
                    Command {
                        target: EntityId(2),
                        action: CommandAction::SetEnabled(true),
                    },
                )
                .unwrap(),
            );
        }
    }
    assert_eq!(log[0].effective, t(6 * MS));
    assert_eq!(log[1].effective, t(14 * MS));
    // The responder (10 ms away) decides at each arrival: arrivals between 6 ms and
    // 14 ms find it disabled, so no reply falls in that span (a reply scheduled before
    // 6 ms and due after it is suppressed too).
    let replies: Vec<i64> = live
        .truth()
        .emissions
        .iter()
        .filter(|x| x.emitter == EntityId(2))
        .map(|x| x.time.as_ps())
        .collect();
    assert!(!replies.is_empty());
    assert!(
        replies
            .iter()
            .all(|&r| !(6 * MS + 3 * US..14 * MS).contains(&r))
    );

    // Replay: the logged admissions inserted up front, with a different advance
    // pattern (3 ms steps). Same truth, record for record.
    for step in [3 * MS, 20 * MS, 250 * US] {
        let mut replay = build();
        let mut b = CommitBoundary::new();
        for a in &log {
            replay.insert_logged(&b, a).unwrap();
        }
        let mut at = 0;
        while at < 20 * MS {
            let next = (at + step).min(20 * MS);
            replay.advance(&mut b, t(at), t(next), &line).unwrap();
            at = next;
        }
        assert_eq!(replay.truth(), live.truth(), "step {step}");
    }

    // A logged admission whose effective time is already behind C cannot be replayed.
    let mut late = build();
    let mut b = CommitBoundary::new();
    late.advance(&mut b, t(0), t(7 * MS), &line).unwrap();
    assert!(matches!(
        late.insert_logged(&b, &log[0]),
        Err(EngineError::Replay(_))
    ));

    // A record that fails its checks changes nothing (review fix): an accepted command
    // for an unknown entity, or an ingress number at the end of the range, is refused
    // and the valid log still replays from the start.
    let mut fresh = build();
    let b = CommitBoundary::new();
    let mut bogus = log[0].clone();
    bogus.command.target = EntityId(999);
    bogus.outcome = Outcome::Accepted;
    assert!(matches!(
        fresh.insert_logged(&b, &bogus),
        Err(EngineError::Replay(_))
    ));
    let mut last = log[0].clone();
    last.ingress = IngressSeq(u64::MAX);
    assert!(matches!(
        fresh.insert_logged(&b, &last),
        Err(EngineError::Replay(_))
    ));
    assert!(fresh.truth().admissions.is_empty());
    for a in &log {
        fresh.insert_logged(&b, a).unwrap();
    }
}

#[test]
fn replies_carry_their_causal_link_and_honour_sensitivity() {
    // Source at 0 m; a near responder at 30 km and a far one at 1500 km with a
    // sensitivity the far one misses (1/R² law).
    let line = Line(vec![0.0, 30_000.0, 1_500_000.0]);
    let mut e = Engine::new(EngineConfig::new(1));
    e.add_entity(periodic(1, 0, 0, 2 * MS)).unwrap();
    let threshold = 100.0 / (1.0e6 * 1.0e6);
    for (id, ant) in [(2, 1), (3, 2)] {
        e.add_entity(EntitySpec {
            id: EntityId(id),
            name: format!("r{id}"),
            antenna: Some(AntennaId(ant)),
            aux_antennas: Vec::new(),
            listens_to: vec![EntityId(1)],
            start: None,
            behavior: Box::new(
                Responder::new(EntityId(1), d(3 * US), threshold, pulse_spec(450_000, 1.0))
                    .unwrap(),
            ),
        })
        .unwrap();
    }
    let mut b = CommitBoundary::new();
    e.advance(&mut b, t(0), t(9 * MS), &line).unwrap();
    let log = e.truth();
    let sources: Vec<_> = log
        .emissions
        .iter()
        .filter(|x| x.emitter == EntityId(1))
        .collect();
    let replies: Vec<_> = log
        .emissions
        .iter()
        .filter(|x| x.emitter == EntityId(2))
        .collect();
    assert_eq!(sources.len(), 5);
    assert!(log.emissions.iter().all(|x| x.emitter != EntityId(3)));
    assert_eq!(replies.len(), 5);
    let tau_ps = (30_000.0 / C * 1e12_f64).ceil() as i64;
    for (s, r) in sources.iter().zip(&replies) {
        assert_eq!(r.cause.trigger, Some(s.id));
        assert_eq!(r.cause.event_kind, "timer");
        assert_eq!(r.time.as_ps(), s.time.as_ps() + tau_ps + 3 * US);
        assert_eq!(s.cause.trigger, None);
    }
    // Both responders heard everything that arrived; the far one was below
    // sensitivity every time.
    let rec = |who| {
        log.receptions
            .iter()
            .filter(|r| r.listener == EntityId(who))
            .count()
    };
    assert_eq!(rec(2), 5);
    // 5 ms away: the 0 and 2 ms emissions arrived; the 4 ms one arrives after 9 ms.
    assert_eq!(rec(3), 2);
}

/// Draws one Philox value per emission into the pulse amplitude.
#[derive(Debug)]
struct Noisy(u64);

impl Behavior for Noisy {
    fn kind(&self) -> &'static str {
        "noisy"
    }
    fn handle(&mut self, ctx: &mut Ctx<'_>, _event: &EventKind) -> Result<(), String> {
        let x = ctx.philox(7).block(self.0, 0)[0];
        self.0 += 1;
        ctx.emit(pulse_spec(US, (x >> 8) as f32 / (1 << 24) as f32));
        ctx.schedule_after(d(MS), 0)
    }
    fn state(&self) -> Vec<(&'static str, StateValue)> {
        vec![("draws", StateValue::UInt(self.0))]
    }
}

#[test]
fn behavior_randomness_is_keyed_by_seed_and_entity() {
    let line = Line(vec![0.0, 1000.0]);
    let run = |seed: u64, id: u32| {
        let mut e = Engine::new(EngineConfig::new(seed));
        e.add_entity(EntitySpec {
            id: EntityId(id),
            name: "n".into(),
            antenna: Some(AntennaId(0)),
            aux_antennas: Vec::new(),
            listens_to: Vec::new(),
            start: Some(t(0)),
            behavior: Box::new(Noisy(0)),
        })
        .unwrap();
        let mut b = CommitBoundary::new();
        e.advance(&mut b, t(0), t(5 * MS), &line).unwrap();
        emission_order(e.truth())
            .into_iter()
            .map(|x| x.2)
            .collect::<Vec<_>>()
    };
    assert_eq!(run(1, 1), run(1, 1));
    assert_ne!(run(1, 1), run(2, 1));
    assert_ne!(run(1, 1), run(1, 2));
}

#[test]
fn invalid_emissions_and_timers_stop_the_run() {
    #[derive(Debug)]
    struct Bad(u8);
    impl Behavior for Bad {
        fn kind(&self) -> &'static str {
            "bad"
        }
        fn handle(&mut self, ctx: &mut Ctx<'_>, _e: &EventKind) -> Result<(), String> {
            match self.0 {
                0 => {
                    let mut s = pulse_spec(US, 1.0);
                    s.pulses.insert(
                        0,
                        EmittedPulse {
                            start_ps: 5 * US,
                            ..s.pulses[0]
                        },
                    );
                    ctx.emit(s);
                    Ok(())
                }
                1 => ctx.schedule(TruthTime::from_ps(-1), 0),
                _ => {
                    ctx.emit(pulse_spec(US, 1.0));
                    Ok(())
                }
            }
        }
        fn state(&self) -> Vec<(&'static str, StateValue)> {
            Vec::new()
        }
    }
    let line = Line(vec![0.0, 1000.0]);
    for (kind, antenna) in [(0, Some(AntennaId(0))), (1, Some(AntennaId(0))), (2, None)] {
        let mut e = Engine::new(EngineConfig::new(1));
        e.add_entity(EntitySpec {
            id: EntityId(1),
            name: "bad".into(),
            antenna,
            aux_antennas: Vec::new(),
            listens_to: Vec::new(),
            start: Some(t(0)),
            behavior: Box::new(Bad(kind)),
        })
        .unwrap();
        let mut b = CommitBoundary::new();
        let r = e.advance(&mut b, t(0), t(MS), &line);
        match kind {
            1 => assert!(matches!(r, Err(EngineError::Behavior { .. })), "{r:?}"),
            _ => assert!(matches!(r, Err(EngineError::Emission { .. })), "{r:?}"),
        }
    }
    // Duplicate entities, unknown sources and late additions.
    let mut e = Engine::new(EngineConfig::new(1));
    e.add_entity(periodic(1, 0, 0, MS)).unwrap();
    assert_eq!(
        e.add_entity(periodic(1, 0, 0, MS)),
        Err(EngineError::DuplicateEntity(EntityId(1)))
    );
    e.add_entity(EntitySpec {
        id: EntityId(2),
        name: "r".into(),
        antenna: Some(AntennaId(1)),
        aux_antennas: Vec::new(),
        listens_to: vec![EntityId(42)],
        start: None,
        behavior: Box::new(Responder::new(EntityId(42), d(0), 0.0, pulse_spec(US, 1.0)).unwrap()),
    })
    .unwrap();
    let mut b = CommitBoundary::new();
    assert!(matches!(
        e.advance(&mut b, t(0), t(MS), &line),
        Err(EngineError::UnknownSource { .. })
    ));
    let mut e = Engine::new(EngineConfig::new(1));
    e.add_entity(periodic(1, 0, 0, MS)).unwrap();
    e.advance(&mut b, t(0), t(MS), &line).unwrap();
    assert_eq!(
        e.add_entity(periodic(2, 0, 0, MS)),
        Err(EngineError::AlreadyStarted)
    );
}

/// The adversarial lookahead check: long and very different delays, a chain of
/// responders (emissions created late, far from their cause), short blocks with
/// filter support on both sides. Every emission whose exact arrival footprint touches a
/// block is handed to that block, and asking too early fails.
#[test]
fn lookahead_never_misses_an_emission() {
    // Antennas: interrogator 0 m, transponders at 1 500 km and 2 990 km (5 and ≈10 ms),
    // a relay at 299.8 m (1 µs); receivers at 3 000 km and next to the interrogator.
    let line = Line(vec![0.0, 1.5e6, 2.99e6, 299.792458, 3.0e6, 10.0]);
    let mut e = Engine::new(EngineConfig::new(9));
    e.add_entity(periodic(10, 0, 0, 1_337 * US)).unwrap();
    let responder = |id: u32, ant: u32, src: u32, delay: i64, width: i64| EntitySpec {
        id: EntityId(id),
        name: format!("r{id}"),
        antenna: Some(AntennaId(ant)),
        aux_antennas: Vec::new(),
        listens_to: vec![EntityId(src)],
        start: None,
        behavior: Box::new(
            Responder::new(EntityId(src), d(delay), 0.0, pulse_spec(width, 1.0)).unwrap(),
        ),
    };
    e.add_entity(responder(11, 1, 10, 3 * US, 20 * US)).unwrap();
    e.add_entity(responder(12, 2, 11, 997 * US, 450_000))
        .unwrap();
    e.add_entity(responder(13, 3, 12, 0, 2 * MS)).unwrap();
    let rx = [
        RenderReceiver {
            antenna: AntennaId(4),
            lead: d(3 * US),
            lag: d(7 * US),
        },
        RenderReceiver {
            antenna: AntennaId(5),
            lead: d(0),
            lag: d(250_000),
        },
    ];
    let ids: Vec<RxId> = rx.iter().map(|r| e.add_receiver(*r).unwrap()).collect();
    let mut b = CommitBoundary::new();
    let block = 250 * US;
    let blocks = 160;
    let mut handed: Vec<Vec<Vec<u64>>> = vec![Vec::new(); rx.len()];
    for k in 0..blocks {
        let (from, to) = (t(k * block), t((k + 1) * block));
        let horizon = ids
            .iter()
            .map(|&r| e.horizon(r, to).unwrap())
            .max()
            .unwrap();
        // One picosecond short of the horizon is not enough.
        if horizon > t(1) && e.processed() < horizon {
            let short = TruthTime::from_ps(horizon.as_ps() - 1);
            e.advance(&mut b, from, short, &line).unwrap();
            let r = ids
                .iter()
                .find(|&&r| e.horizon(r, to).unwrap() == horizon)
                .unwrap();
            assert!(matches!(
                e.emissions_for(*r, from, to),
                Err(EngineError::NotAdvanced { .. })
            ));
        }
        e.advance(&mut b, from, horizon, &line).unwrap();
        for (i, &r) in ids.iter().enumerate() {
            handed[i].push(
                e.emissions_for(r, from, to)
                    .unwrap()
                    .iter()
                    .map(|x| x.id.0)
                    .collect(),
            );
        }
        e.retire(from);
    }
    let log = e.truth();
    assert!(
        log.emissions.iter().any(|x| x.emitter == EntityId(13)),
        "the chain completed"
    );
    let mut checked = 0;
    for x in &log.emissions {
        for (i, r) in rx.iter().enumerate() {
            // Exact footprint from the mock's own light time.
            let q = |at: TruthTime| {
                line.query(&LinkRequest {
                    tx: x.antenna,
                    rx: r.antenna,
                    emit_time: at,
                    carrier_uhz: x.carrier_uhz,
                    power_w: x.power_w,
                })
                .unwrap()
                .arrival
                .as_ps()
            };
            let lo = q(x.time.checked_add(x.extent.0).unwrap()) - r.lead.as_ps();
            let hi = q(x.time.checked_add(x.extent.1).unwrap()) + r.lag.as_ps();
            for k in 0..blocks {
                let (from, to) = (k * block, (k + 1) * block);
                if lo < to && hi >= from {
                    assert!(
                        handed[i][k as usize].contains(&x.id.0),
                        "emission {} missed by receiver {i} in block {k}",
                        x.id.0
                    );
                    checked += 1;
                }
            }
        }
    }
    assert!(checked > 200, "{checked} block/emission pairs checked");
}
