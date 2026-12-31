//! The actor owns the journal and request cache. Replay visits the same reservation
//! boundaries to reproduce geometry snapshots, even with a different worker count.
use super::{Pipeline, RunError, Scheduler, changes::Changes};
use iqsim_behavior::{Admission, IngressSeq, Outcome};
use iqsim_contracts::{
    EventLogRecord,
    control::{
        Ack, Action, Command, CommandHandler, ControlService, Envelope, Message, Parameter,
        PlatformPosition, Snapshot, StatusProvider,
    },
};
use iqsim_core::TruthTime;
use serde::{Deserialize, Serialize};
use serde_json::json;
use sha2::{Digest, Sha256};
use std::collections::{BTreeMap, VecDeque};
use std::fs::{self, File};
use std::io::Write;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

const PATH: &str = "run/events.jsonl";

pub(crate) enum Control<'a> {
    None,
    Live(&'a Path, &'a mut dyn ControlService),
    Replay(&'a Path, &'a EventLogRecord),
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Entry {
    block: u64,
    client_session_id: String,
    id: String,
    pub command: Command,
    pub ack: Ack,
    duplicate: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "record", rename_all = "snake_case", deny_unknown_fields)]
enum Record {
    Request(Entry),
    Pending {
        ingress: u64,
    },
    End {
        blocks: u64,
        commit_ps: i64,
        final_output: BTreeMap<String, u64>,
    },
}

#[derive(Default)]
pub(super) struct Session {
    file: Option<File>,
    digest: Sha256,
    count: u64,
    entries: Vec<Entry>,
    index: BTreeMap<(String, String), usize>,
    replay: VecDeque<Entry>,
    status: Snapshot,
    admission_lock_ns: Vec<u64>,
    /// Records written since the last sync.
    dirty: bool,
    /// Syncs made for operator requests (group commits).
    syncs: u64,
    failed: Option<String>,
    pub identity: Option<EventLogRecord>,
}

fn io(e: std::io::Error) -> RunError {
    RunError::Io(format!("incomplete run, event log: {e}"))
}
fn invalid() -> RunError {
    RunError::Replay("event-log replay: invalid, inconsistent or incomplete records".into())
}
impl Session {
    // Write a record. It is durable only after the next `sync`, which the
    // actor performs before releasing the lock or any outcome (group commit).
    fn append(&mut self, record: &Record) -> Result<(), RunError> {
        let mut bytes = serde_json::to_vec(record).expect("typed log");
        bytes.push(b'\n');
        if let Some(f) = &mut self.file {
            f.write_all(&bytes).map_err(io)?;
            self.dirty = true;
        }
        self.digest.update(bytes);
        self.count += 1;
        Ok(())
    }

    // One sync covers every record written since the previous one.
    fn sync(&mut self) -> Result<bool, RunError> {
        if !self.dirty {
            return Ok(false);
        }
        self.file
            .as_mut()
            .expect("dirty journal")
            .sync_all()
            .map_err(io)?;
        self.dirty = false;
        Ok(true)
    }

    pub(super) fn truth(&self) -> Vec<serde_json::Value> {
        self.entries
            .iter()
            .map(|e| json!({"command":e.command,"ack":e.ack}))
            .collect()
    }

    pub(super) fn retunes(&self) -> BTreeMap<String, Vec<(i64, i64)>> {
        let mut accepted: Vec<_> = self
            .entries
            .iter()
            .filter(|e| e.ack.rejection.is_none())
            .collect();
        accepted.sort_by_key(|e| (e.ack.effective_ps, e.ack.ingress));
        let mut out: BTreeMap<String, Vec<(i64, i64)>> = BTreeMap::new();
        for e in accepted {
            if let Action::Set {
                target,
                parameter: iqsim_contracts::control::Parameter::FrequencyUhz(f),
            } = &e.command.action
            {
                out.entry(target.clone())
                    .or_default()
                    .push((e.ack.effective_ps, *f));
            }
        }
        out
    }

    fn lookup(&self, session: &str, id: &str) -> Option<&Entry> {
        self.index
            .get(&(session.into(), id.into()))
            .map(|&i| &self.entries[i])
    }

    fn load(dir: &Path, expected: &EventLogRecord) -> Result<Self, RunError> {
        if expected.path != PATH {
            return Err(invalid());
        }
        let bytes = fs::read(dir.join("events.jsonl"))
            .map_err(|e| RunError::Replay(format!("event-log replay: {e}")))?;
        if iqsim_contracts::sha256_hex(&bytes) != expected.sha256 || !bytes.ends_with(b"\n") {
            return Err(invalid());
        }
        let mut s = Self::default();
        let mut ended = false;
        let mut pending = false;
        let mut block = 0;
        for line in bytes[..bytes.len() - 1].split(|b| *b == b'\n') {
            if ended {
                return Err(invalid());
            }
            match serde_json::from_slice::<Record>(line).map_err(|_| invalid())? {
                Record::Request(e)
                    if !pending
                        && e.block >= block
                        && [&e.id, &e.client_session_id]
                            .iter()
                            .all(|x| (1..=128).contains(&x.chars().count())) =>
                {
                    block = e.block;
                    s.replay.push_back(e);
                }
                Record::Pending { .. } => pending = true,
                Record::End { .. } => ended = true,
                _ => return Err(invalid()),
            }
        }
        if !ended {
            return Err(invalid());
        }
        Ok(s)
    }
}

impl Pipeline<'_> {
    fn outputs(&self, blocks: u64) -> BTreeMap<String, u64> {
        self.streams
            .iter()
            .filter(|s| s.active)
            .map(|s| {
                let res = &s.plan.resolved;
                let factor = s
                    .plan
                    .chain
                    .and_then(|c| c.decimation)
                    .map_or(1, |d| u64::from(d.factor));
                (
                    res.id.clone(),
                    blocks
                        .saturating_mul(s.block_len)
                        .min(res.sample_count)
                        .div_ceil(factor),
                )
            })
            .collect()
    }

    // Stop drains the shortest complete block prefix whose dependencies reach
    // the effective time. The initial Start always commits at least block zero.
    fn drain(&self, at: i64) -> Result<u64, RunError> {
        let mut lo = self.next_block.max(1);
        let mut hi = self.nblocks;
        if self.boundary.c().as_ps() >= at {
            return Ok(lo);
        }
        while lo < hi {
            let mid = lo + (hi - lo) / 2;
            let mut horizon = i64::MIN;
            if self.streams.is_empty() {
                horizon = (mid as i64).saturating_mul(self.plan.resolved.block_ps);
            }
            for s in &self.streams {
                if let Some((_, to)) = Self::span(s, mid - 1)? {
                    horizon = horizon.max(
                        self.engine
                            .horizon(s.rx, to)
                            .map_err(RunError::Behavior)?
                            .as_ps(),
                    );
                }
            }
            if self.dependency_end(TruthTime::from_ps(horizon))?.as_ps() >= at {
                hi = mid
            } else {
                lo = mid + 1
            }
        }
        Ok(lo)
    }

    // Admit or answer one request. Journal records written here become durable
    // only at the caller's `Session::sync`, which must precede releasing the
    // actor or the returned outcome.
    fn submit(
        &mut self,
        session: String,
        id: String,
        command: Command,
        logged: Option<&Entry>,
    ) -> Result<Message, RunError> {
        let s = self.session.as_ref().expect("controlled");
        if let Some(failure) = &s.failed {
            return Err(RunError::Io(failure.clone()));
        }
        let original = s.lookup(&session, &id);
        if original.is_some_and(|e| e.command != command) {
            // A conflicting identity is a protocol error. It cannot be a
            // journaled retry, even if its ack matches the original.
            if logged.is_some() {
                return Err(invalid());
            }
            return Ok(Message::Error {
                message: "request id already used for a different command in this session".into(),
            });
        }
        let requested = TruthTime::from_ps(command.requested_ps);
        let effective = match logged {
            None => self.boundary.effective(requested),
            Some(e) => {
                let at = TruthTime::from_ps(e.ack.effective_ps);
                if original.is_none()
                    && (at < requested
                        || at < self.boundary.c()
                        || at != requested && at != self.boundary.c())
                {
                    return Err(invalid());
                }
                at
            }
        };
        let ingress = s.entries.len() as u64 + 1;
        let mut ack = Ack {
            ingress,
            effective_ps: effective.as_ps(),
            rejection: None,
            final_output: BTreeMap::new(),
        };
        let mut entry = Entry {
            block: self.next_block,
            client_session_id: session,
            id,
            command,
            ack: ack.clone(),
            duplicate: original.is_some(),
        };
        let mut change = None;
        let mut stop = None;
        if let Some(original) = original {
            ack = original.ack.clone();
        } else if !matches!(s.status.state.as_str(), "running" | "waiting" | "") {
            ack.rejection = Some("run is draining".into());
        } else if matches!(entry.command.action, Action::Start {}) {
            if s.status.state == "running" || entry.command.requested_ps != 0 {
                ack.rejection = Some("start requires a waiting run and requested_ps 0".into());
            }
        } else if s.status.state != "running" {
            ack.rejection = Some("send start first".into());
        } else if matches!(entry.command.action, Action::Stop {}) {
            let blocks = self.drain(effective.as_ps())?;
            ack.final_output = self.outputs(blocks);
            stop = Some(blocks);
        } else {
            let mut timeline: Vec<_> = s
                .entries
                .iter()
                .filter(|e| e.ack.rejection.is_none())
                .collect();
            timeline.push(&entry);
            match Changes::prepare(self.plan, &self.cache, timeline, ingress) {
                Ok(c) => change = Some(c),
                Err(why) => ack.rejection = Some(why),
            }
        }
        if let Some(c) = &change
            && matches!(entry.command.action, Action::Maneuver { .. })
            && let Err(err) = self.engine.refresh_links(&c.links)
        {
            ack.rejection = Some(err);
            change = None;
        }
        entry.ack = ack.clone();
        if logged.is_some_and(|e| e != &entry) {
            return Err(invalid());
        }
        let s = self.session.as_mut().unwrap();
        s.append(&Record::Request(entry.clone()))?;
        if !entry.duplicate {
            if ack.rejection.is_none() {
                if matches!(entry.command.action, Action::Start {}) {
                    s.status.state = "running".into();
                }
                if let Some(n) = stop {
                    self.nblocks = n;
                    s.status.state = "draining".into();
                    s.status.final_output = ack.final_output.clone();
                }
                if let Some(mut c) = change {
                    if let Some(command) = c.command {
                        let admission = Admission {
                            requested,
                            effective,
                            command,
                            ingress: IngressSeq(ingress),
                            outcome: Outcome::Accepted,
                        };
                        self.engine
                            .insert_logged(&self.boundary, &admission)
                            .map_err(RunError::Behavior)?;
                    }
                    self.links = std::mem::take(&mut c.links);
                    self.changes = Some(c);
                }
            }
            s.status.command_delay_ps = Some(ack.effective_ps.abs_diff(entry.command.requested_ps));
            s.index.insert(
                (entry.client_session_id.clone(), entry.id.clone()),
                s.entries.len(),
            );
            s.entries.push(entry);
        }
        Ok(Message::Ack(ack))
    }

    pub(super) fn replay_pending(&mut self) -> Result<(), RunError> {
        while let Some(s) = &mut self.session {
            if let Some(error) = &s.failed {
                return Err(RunError::Io(error.clone()));
            }
            if !s.replay.front().is_some_and(|e| e.block == self.next_block) {
                break;
            }
            let e = s.replay.pop_front().unwrap();
            self.submit(
                e.client_session_id.clone(),
                e.id.clone(),
                e.command.clone(),
                Some(&e),
            )?;
        }
        Ok(())
    }

    fn seal(&mut self) -> Result<(), RunError> {
        let final_output = self.outputs(self.next_block);
        let s = self.session.as_mut().unwrap();
        if let Some(f) = &s.failed {
            return Err(RunError::Io(f.clone()));
        }
        if !s.replay.is_empty()
            || !matches!(s.status.state.as_str(), "running" | "draining")
            || self.next_block != self.nblocks
        {
            return Err(invalid());
        }
        let commit_ps = self.boundary.c().as_ps();
        for i in 0..s.entries.len() {
            let e = &s.entries[i];
            if e.ack.rejection.is_none()
                && e.ack.effective_ps >= commit_ps
                && !matches!(e.command.action, Action::Start {} | Action::Stop {})
            {
                s.append(&Record::Pending {
                    ingress: e.ack.ingress,
                })?;
            }
        }
        s.status.final_output = final_output.clone();
        s.append(&Record::End {
            blocks: self.next_block,
            commit_ps,
            final_output,
        })?;
        s.sync()?;
        s.identity = Some(EventLogRecord {
            path: PATH.into(),
            sha256: hex::encode(s.digest.clone().finalize()),
            record_count: s.count,
            first_sequence: 1,
            last_sequence: s.entries.len() as u64,
            final_commit_ps: commit_ps,
        });
        s.status.state = "finished".into();
        Ok(())
    }

    fn snapshot(&mut self, publish: bool) -> Snapshot {
        let progress = *self.progress.lock().unwrap();
        let status = self.status_at(progress.rendered);
        let Some(s) = &mut self.session else {
            return Snapshot::default();
        };
        if publish {
            s.status.sequence += 1;
        }
        let mut snap = s.status.clone();
        snap.delivered_blocks = progress.delivered;
        snap.render_margin_ns = progress.render_margin_ns;
        snap.delivery_margin_ns = progress.delivery_margin_ns;
        snap.commit_ps = status.commit_boundary.as_ps();
        snap.processed_ps = status.behavior_processed.as_ps();
        snap.render = status.render_progress.into_iter().collect();
        for e in &self.plan.resolved.emitters {
            let state = snap.entities.entry(e.name.clone()).or_default();
            state.insert("frequency_uhz".into(), json!(e.carrier_uhz));
            state.insert("power_w".into(), json!(e.power_w));
            state.insert("enabled".into(), json!(true));
        }
        for (id, values) in self.engine.snapshot() {
            let name = self.engine.entity_name(id).unwrap();
            let state = snap.entities.entry(name.into()).or_default();
            for (key, value) in values {
                state.insert(key.into(), crate::offline::state_value(value));
            }
        }
        let mut timeline: Vec<_> = s
            .entries
            .iter()
            .filter(|e| e.ack.rejection.is_none() && e.ack.effective_ps < snap.commit_ps)
            .collect();
        timeline.sort_by_key(|e| (e.ack.effective_ps, e.ack.ingress));
        for e in timeline {
            match &e.command.action {
                Action::AddEntity(x) | Action::Inject { source: x, .. } => {
                    let state = snap.entities.entry(x.name.clone()).or_default();
                    state.insert("frequency_uhz".into(), json!(x.frequency_uhz));
                    state.insert("power_w".into(), json!(x.power_w));
                    state.insert("enabled".into(), json!(true));
                }
                Action::Enable { target } | Action::Disable { target } => {
                    snap.entities.entry(target.clone()).or_default().insert(
                        "enabled".into(),
                        json!(matches!(e.command.action, Action::Enable { .. })),
                    );
                }
                Action::Set { target, parameter } => {
                    let state = snap.entities.entry(target.clone()).or_default();
                    match parameter {
                        Parameter::FrequencyUhz(f) => {
                            state.insert("frequency_uhz".into(), json!(f));
                        }
                        Parameter::PowerW(v) => {
                            state.insert("power_w".into(), json!(v));
                        }
                        Parameter::Squawk(code) => {
                            state.insert("squawk".into(), json!(code));
                        }
                    }
                }
                Action::RemoveEntity { target } => {
                    snap.entities.remove(target);
                }
                _ => {}
            }
        }
        let log = self.engine.truth();
        for r in log.receptions.iter().rev().take(256) {
            let tx = log.emissions[r.emission.0 as usize].emitter;
            let key = format!(
                "{} -> {}",
                self.engine.entity_name(tx).unwrap(),
                self.engine.entity_name(r.listener).unwrap()
            );
            snap.links.entry(key).or_insert(r.link.received_power_w);
        }
        snap
    }
}

impl StatusProvider for Scheduler<'_> {
    fn snapshot(&self, publish: bool) -> Snapshot {
        self.actor.lock().unwrap().snapshot(publish)
    }

    fn platforms(&self) -> BTreeMap<String, PlatformPosition> {
        // Evaluated outside the lock, which block reservations need.
        let (trajectories, plan, delivered) = {
            let actor = self.actor.lock().unwrap();
            let changed = actor.changes.as_ref().map(|c| &c.trajectories);
            (
                changed.unwrap_or(&actor.plan.resolved.trajectories).clone(),
                actor.plan,
                actor.progress.lock().unwrap().delivered,
            )
        };
        let r = &plan.resolved;
        let t = TruthTime::from_ps((delivered as i64).saturating_mul(r.block_ps));
        let satellite = |name: &str| {
            r.gnss
                .as_ref()
                .is_some_and(|g| g.satellites.iter().any(|s| s.name == name))
        };
        trajectories
            .0
            .iter()
            .filter(|(name, _)| !satellite(name))
            // A platform that does not exist yet, or no longer, is left out.
            .filter_map(|(name, trajectory)| Some((name.clone(), position(&**trajectory, t)?)))
            .collect()
    }
}

fn position(trajectory: &dyn iqsim_geo::Trajectory, t: TruthTime) -> Option<PlatformPosition> {
    let state = trajectory.state_at(t).ok()?;
    let at = state.position.to_geodetic().ok()?;
    let v = iqsim_geo::LocalNed::new(at).vector_to_ned(state.velocity);
    let course = libm::atan2(v.y, v.x).to_degrees();
    Some(PlatformPosition {
        lat: at.lat_deg(),
        lon: at.lon_deg(),
        alt_m: at.h_m,
        course_deg: (libm::hypot(v.x, v.y) >= 0.1).then_some((course + 360.0) % 360.0),
    })
}
/// Requests admitted under one lock hold stop being added once the hold has
/// lasted this long. The rest wait for the next hold, after the duty-cap gap.
const HOLD_BUDGET: Duration = Duration::from_millis(2);

/// How long the next operator lock hold must wait so that admissions occupy at
/// most half of wall time: a hold of `h` that ended at `end` is followed by at
/// least `h` without one (contracts §7). Reservations take the lock freely in
/// that gap, so a command flood cannot starve the block producer.
pub(super) fn duty_cap_wait(last: Option<(Instant, Duration)>, now: Instant) -> Duration {
    last.map_or(Duration::ZERO, |(end, hold)| {
        (end + hold).saturating_duration_since(now)
    })
}

impl Scheduler<'_> {
    // Warm response tables outside admission. No timing decision from this
    // speculative pass survives. The actor checks the current timeline again
    // under its lock, using the same response keys, before numbering the request.
    fn warm(&self, request: &Envelope) {
        let Message::Command(command) = &request.body else {
            return;
        };
        if !matches!(
            command.action,
            Action::Set {
                parameter: Parameter::FrequencyUhz(_),
                ..
            } | Action::Inject {
                noise_rate_hz: Some(_),
                ..
            }
        ) {
            return;
        }
        let actor = self.actor.lock().unwrap();
        let Some(s) = &actor.session else {
            return;
        };
        if s.status.state != "running"
            || s.lookup(&request.client_session_id, &request.id).is_some()
        {
            return;
        }
        let plan = actor.plan;
        let cache = actor.cache.clone();
        let mut entries = s.entries.clone();
        let ingress = entries.len() as u64 + 1;
        entries.push(Entry {
            block: actor.next_block,
            client_session_id: request.client_session_id.clone(),
            id: request.id.clone(),
            command: command.clone(),
            duplicate: false,
            ack: Ack {
                ingress,
                effective_ps: actor
                    .boundary
                    .effective(TruthTime::from_ps(command.requested_ps))
                    .as_ps(),
                rejection: None,
                final_output: BTreeMap::new(),
            },
        });
        drop(actor);
        let _ = Changes::prepare(
            plan,
            &cache,
            entries
                .iter()
                .filter(|e| e.ack.rejection.is_none())
                .collect(),
            ingress,
        );
    }

    // Answer one request under the actor lock. Command outcomes are not yet
    // durable: the caller syncs before releasing the lock or any reply.
    fn respond(actor: &mut Pipeline<'_>, request: Envelope) -> Message {
        match request.body {
            Message::Command(command) => {
                match actor.submit(request.client_session_id, request.id, command, None) {
                    Ok(response) => response,
                    Err(e) => {
                        actor.session.as_mut().unwrap().failed = Some(e.to_string());
                        Message::Error {
                            message: e.to_string(),
                        }
                    }
                }
            }
            Message::Status { command_id } => {
                let mut snap = actor.snapshot(false);
                if let Some(id) = command_id {
                    snap.command = actor
                        .session
                        .as_ref()
                        .unwrap()
                        .lookup(&request.client_session_id, &id)
                        .map(|e| e.ack.clone());
                }
                Message::Snapshot(snap)
            }
            _ => Message::Error {
                message: "expected command or status".into(),
            },
        }
    }
}

impl CommandHandler for Scheduler<'_> {
    fn handle(&self, request: Envelope, reply: &mut dyn FnMut(Message) -> bool) {
        self.handle_batch(vec![request], &mut |_, m| reply(m));
    }

    // Group commit: every request admitted in one lock hold shares one journal
    // sync, made before the hold ends, so no stage can advance across an
    // effective time and no reply leaves before its record is durable.
    fn handle_batch(&self, requests: Vec<Envelope>, reply: &mut dyn FnMut(usize, Message) -> bool) {
        let start = Instant::now();
        let mut failures = 0;
        let mut queue = VecDeque::new();
        let active = self.actor.lock().unwrap().session.is_some();
        for (i, request) in requests.into_iter().enumerate() {
            let message = if request.schema_version != iqsim_contracts::control::VERSION
                || [&request.id, &request.client_session_id]
                    .iter()
                    .any(|x| !(1..=128).contains(&x.chars().count()))
            {
                "invalid control version or identity"
            } else if !active {
                "no active operator session"
            } else {
                self.warm(&request);
                queue.push_back((i, request));
                continue;
            };
            failures += u64::from(!reply(
                i,
                Message::Error {
                    message: message.into(),
                },
            ));
        }
        while !queue.is_empty() {
            let last = *self.last_hold.lock().unwrap();
            let wait = duty_cap_wait(last, Instant::now());
            if !wait.is_zero() {
                std::thread::sleep(wait);
            }
            self.pending.fetch_add(1, Ordering::SeqCst);
            let mut actor = self.actor.lock().unwrap();
            let acquired = Instant::now();
            let mut done = Vec::new();
            let mut commands = 0;
            while let Some((i, request)) = queue.pop_front() {
                commands += usize::from(matches!(request.body, Message::Command(_)));
                done.push((i, Self::respond(&mut actor, request)));
                if acquired.elapsed() >= HOLD_BUDGET {
                    break;
                }
            }
            let session = actor.session.as_mut().unwrap();
            match session.sync() {
                Ok(synced) => session.syncs += u64::from(synced),
                Err(e) => {
                    // Nothing appended in this hold is durable: no ack may leave.
                    let message = e.to_string();
                    session.failed = Some(message.clone());
                    for (_, response) in &mut done {
                        if matches!(response, Message::Ack(_)) {
                            *response = Message::Error {
                                message: message.clone(),
                            };
                        }
                    }
                }
            }
            if self.pending.fetch_sub(1, Ordering::SeqCst) == 1 {
                self.admitted.notify_one();
            }
            let end = Instant::now();
            if commands > 0 {
                let total = super::schedule::ns(end - start);
                self.admissions
                    .lock()
                    .unwrap()
                    .extend(std::iter::repeat_n(total, commands));
                session_of(&mut actor)
                    .admission_lock_ns
                    .push(super::schedule::ns(end - acquired));
            }
            *self.last_hold.lock().unwrap() = Some((end, end - acquired));
            // Both the mutex and the reservation priority gate must be released
            // before calling the transport, which can block until its send deadline.
            drop(actor);
            for (i, response) in done {
                failures += u64::from(!reply(i, response));
            }
        }
        if failures > 0
            && let Some(s) = &mut self.actor.lock().unwrap().session
        {
            s.status.reply_failures += failures;
        }
    }
}

fn session_of<'a>(actor: &'a mut Pipeline<'_>) -> &'a mut Session {
    actor.session.as_mut().expect("controlled")
}

impl Scheduler<'_> {
    // Sample after joining the operator worker. A retry has a wall duration
    // but no new command delay or ingress sequence.
    pub(crate) fn control_metrics(&self, metrics: &mut super::Telemetry) {
        if let Some(s) = &self.actor.lock().unwrap().session {
            metrics.command_delay_ps = s
                .entries
                .iter()
                .map(|e| e.ack.effective_ps.abs_diff(e.command.requested_ps))
                .collect();
            metrics.admission_lock_ns.clone_from(&s.admission_lock_ns);
            metrics.journal_syncs = s.syncs;
            metrics.admission_ns = self.admissions.lock().unwrap().clone();
        }
    }
    pub(crate) fn controlled<T>(
        &self,
        control: Control<'_>,
        run: impl FnOnce() -> Result<T, RunError>,
    ) -> Result<T, RunError> {
        match control {
            Control::None => run(),
            Control::Replay(dir, identity) => {
                let log = Session::load(dir, identity)?;
                // Preflight the complete journal, including outcomes, ordering, end
                // indices and all prepared resources, before starting any renderer.
                let mut check = Pipeline::new(self.actor.lock().unwrap().plan)?;
                check.cache = self.actor.lock().unwrap().cache.clone();
                check.session = Some(Session {
                    replay: log.replay.clone(),
                    ..Session::default()
                });
                check.replay_pending()?;
                while check.next_block < check.nblocks {
                    check.reserve_block()?;
                }
                check.seal()?;
                if check.session.unwrap().identity.as_ref() != Some(identity) {
                    return Err(invalid());
                }
                self.actor.lock().unwrap().session = Some(log);
                let output = run()?;
                let mut actor = self.actor.lock().unwrap();
                actor.seal()?;
                if actor.session.as_ref().unwrap().identity.as_ref() != Some(identity) {
                    return Err(invalid());
                }
                Ok(output)
            }
            Control::Live(dir, service) => {
                // Build the initial pulse tables before polling, so the first
                // command after Start finds them in the shared cache instead of
                // building them while holding the commit lock.
                {
                    let actor = self.actor.lock().unwrap();
                    super::prepare_tables(actor.plan, &actor.renderers)?;
                }
                let file = File::create_new(dir.join("events.jsonl")).map_err(io)?;
                File::open(dir).and_then(|f| f.sync_all()).map_err(io)?;
                let mut session = Session {
                    file: Some(file),
                    ..Session::default()
                };
                session.status.state = "waiting".into();
                self.actor.lock().unwrap().session = Some(session);
                loop {
                    service.poll(self).map_err(RunError::Io)?;
                    let actor = self.actor.lock().unwrap();
                    let s = actor.session.as_ref().unwrap();
                    if let Some(e) = &s.failed {
                        return Err(RunError::Io(e.clone()));
                    }
                    if s.status.state == "running" {
                        break;
                    }
                }
                let done = AtomicBool::new(false);
                let result = std::thread::scope(|scope| {
                    let worker = scope.spawn(|| {
                        while !done.load(Ordering::Acquire) {
                            if let Err(e) = service.poll(self) {
                                self.actor.lock().unwrap().session.as_mut().unwrap().failed =
                                    Some(e);
                                break;
                            }
                        }
                    });
                    let result = run();
                    done.store(true, Ordering::Release);
                    worker.join().expect("control worker");
                    result.and_then(|result| {
                        self.actor.lock().unwrap().seal()?;
                        Ok(result)
                    })
                });
                if let Err(e) = &result {
                    let mut actor = self.actor.lock().unwrap();
                    let s = actor.session.as_mut().unwrap();
                    s.status.state = "incomplete".into();
                    s.status.underruns = u64::from(matches!(e, RunError::Underrun { .. }));
                }
                service.finish(self.snapshot(true)).map_err(RunError::Io)?;
                result
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{RunPlan, load_scenario};
    use iqsim_contracts::control::{Maneuver, Source};
    use iqsim_render::CpuBackend;
    const MS: i64 = 1_000_000_000;
    fn plan(name: &str) -> RunPlan {
        RunPlan::new(
            load_scenario(
                &Path::new(env!("CARGO_MANIFEST_DIR"))
                    .join("../../examples")
                    .join(name),
            )
            .unwrap()
            .resolved,
        )
        .unwrap()
    }
    fn live(plan: &RunPlan) -> Pipeline<'_> {
        let mut p = Pipeline::new(plan).unwrap();
        p.session = Some(Session::default());
        send(&mut p, 0, Action::Start {});
        p
    }
    fn submit(p: &mut Pipeline<'_>, at: i64, action: Action) -> Ack {
        let id = p.session.as_ref().unwrap().entries.len().to_string();
        let Message::Ack(ack) = p
            .submit(
                "test".into(),
                id,
                Command {
                    requested_ps: at,
                    action,
                },
                None,
            )
            .unwrap()
        else {
            panic!("expected ack")
        };
        ack
    }
    fn send(p: &mut Pipeline<'_>, at: i64, action: Action) -> Ack {
        let ack = submit(p, at, action);
        assert_eq!(ack.rejection, None);
        ack
    }

    fn power(watts: f64) -> Action {
        Action::Set {
            target: "cw".into(),
            parameter: Parameter::PowerW(watts),
        }
    }

    #[test]
    fn relay_dependencies_are_immutable() {
        let plan = plan("satellite.toml");
        let mut p = live(&plan);
        let ack = submit(
            &mut p,
            0,
            Action::Disable {
                target: "uplink".into(),
            },
        );
        assert!(ack.rejection.is_some());
        send(
            &mut p,
            0,
            Action::Disable {
                target: "downlink".into(),
            },
        );
    }

    #[test]
    fn max_time_change_is_pending_and_never_renders() {
        let plan = plan("minimal.toml");
        let cpu = CpuBackend::new(1);
        let mut baseline = Pipeline::new(&plan).unwrap();
        let mut p = live(&plan);
        let ack = send(&mut p, i64::MAX, power(0.25));
        assert_eq!(ack.effective_ps, i64::MAX);
        while let Some(samples) = baseline.step(&cpu).unwrap() {
            assert!(
                p.step(&cpu).unwrap().as_ref() == Some(&samples),
                "block {}",
                baseline.next_block - 1
            );
        }
        assert_eq!(p.snapshot(false).entities["cw"]["power_w"], 1.);
        p.seal().unwrap();
        // Start, set, pending and end.
        assert_eq!(p.session.unwrap().count, 4);
    }

    #[test]
    fn reflection_rejects_uncovered_carriers_before_installation() {
        let text = format!(
            "{}\n[propagation.reflection]",
            include_str!("../../../../examples/minimal.toml")
        );
        let scenario = iqsim_scenario::parse(&text).unwrap();
        let plan = RunPlan::for_lint(crate::resolve(&scenario, Path::new(".")).unwrap()).unwrap();
        let mut p = live(&plan);
        let source = Source {
            name: "aux".into(),
            platform: "beacon".into(),
            frequency_uhz: 99_999_999_999_999,
            power_w: 1.0,
        };
        let tune = |f| Action::Set {
            target: "cw".into(),
            parameter: Parameter::FrequencyUhz(f),
        };
        for action in [
            tune(1_000_000_000_000_000_001),
            Action::AddEntity(source.clone()),
            Action::Inject {
                source,
                noise_rate_hz: Some(10_000_000),
            },
        ] {
            assert!(
                submit(&mut p, 0, action)
                    .rejection
                    .unwrap()
                    .contains("ground material")
            );
            assert!(p.changes.is_none());
        }
        send(&mut p, 0, tune(1_091_000_000_000_000));
    }

    #[test]
    fn out_of_range_changes_are_rejected_before_installation() {
        let minimal = plan("minimal.toml");
        let mut p = live(&minimal);
        let source = Source {
            name: "aux".into(),
            platform: "beacon".into(),
            frequency_uhz: 1_090_000_000_000_000,
            power_w: 1e12,
        };
        for action in [
            power(1_000_001.),
            power(1e12),
            Action::AddEntity(source.clone()),
            Action::Inject {
                source,
                noise_rate_hz: Some(10_000_000),
            },
        ] {
            assert!(
                submit(&mut p, 0, action)
                    .rejection
                    .unwrap()
                    .contains("watts")
            );
            assert!(p.changes.is_none());
        }
        send(&mut p, 0, power(0.5));
        p.reserve_block().unwrap();
        assert_eq!(p.snapshot(false).entities["cw"]["power_w"], 0.5);

        let flight = plan("behavior.toml");
        let mut p = live(&flight);
        let turn = |bank_deg| Action::Maneuver {
            platform: "aircraft".into(),
            primitive: Maneuver::Turn {
                heading_deg: 95.,
                bank_deg,
            },
        };
        for bank in [60.01, 89.99] {
            assert!(
                submit(&mut p, 0, turn(bank))
                    .rejection
                    .unwrap()
                    .contains("bank")
            );
            assert!(p.changes.is_none());
        }
        send(&mut p, 0, turn(60.));
    }

    #[test]
    fn conflicting_id_preserves_original_and_replay_refuses_false_retry() {
        let plan = plan("minimal.toml");
        let mut p = live(&plan);
        let original = send(&mut p, MS, power(0.5));
        let mut retry = p.session.as_ref().unwrap().entries[1].clone();
        retry.duplicate = true;
        for (at, watts) in [(MS, 0.75), (2 * MS, 0.5)] {
            retry.command = Command {
                requested_ps: at,
                action: power(watts),
            };
            let issue = |p: &mut Pipeline<'_>, logged| {
                p.submit("test".into(), "1".into(), retry.command.clone(), logged)
            };
            assert!(
                matches!(issue(&mut p, None).unwrap(), Message::Error { message } if message.contains("different command"))
            );
            assert!(matches!(
                issue(&mut p, Some(&retry)),
                Err(RunError::Replay(_))
            ));
        }
        let s = p.session.as_ref().unwrap();
        assert_eq!(s.lookup("test", "1").unwrap().ack, original);
        assert_eq!(s.count, 2);
        assert_eq!(send(&mut p, 2 * MS, power(0.25)).ingress, 3);
    }

    #[test]
    fn control_epochs_apply_in_emission_time_and_noise_is_seeded() {
        let plan = plan("minimal.toml");
        let cpu = CpuBackend::new(1);
        let render = || {
            let mut p = live(&plan);
            let source = Source {
                name: "aux".into(),
                platform: "beacon".into(),
                frequency_uhz: 1_090_100_000_000_000,
                power_w: 1.,
            };
            send(
                &mut p,
                MS,
                Action::Disable {
                    target: "cw".into(),
                },
            );
            send(&mut p, 3 * MS, Action::AddEntity(source.clone()));
            send(
                &mut p,
                4 * MS,
                Action::Set {
                    target: "aux".into(),
                    parameter: Parameter::PowerW(0.25),
                },
            );
            send(
                &mut p,
                5 * MS,
                Action::RemoveEntity {
                    target: "aux".into(),
                },
            );
            send(
                &mut p,
                7 * MS,
                Action::Inject {
                    source: Source {
                        name: "noise".into(),
                        ..source
                    },
                    noise_rate_hz: Some(10_000_000),
                },
            );
            let mut blocks = Vec::new();
            while let Some(mut x) = p.step(&cpu).unwrap() {
                blocks.push(x.pop().unwrap().1);
            }
            let snap = p.snapshot(false);
            assert!(!snap.entities.contains_key("aux"));
            assert_eq!(snap.entities["noise"]["enabled"], true);
            blocks
        };
        let blocks = render();
        assert_eq!(blocks, render());
        assert_ne!(blocks[0], blocks[2]);
        assert_eq!(blocks[2], blocks[6]);
        assert_ne!(blocks[4], blocks[6]);
        assert_ne!(blocks[8], blocks[6]);
        assert_ne!(blocks[8], blocks[9]);
    }

    #[test]
    fn append_squawk_and_rejection_leave_history_unchanged() {
        let mut plan = plan("mode_ac.toml");
        // Only behavior, including in-flight receptions, needs to run here.
        for stream in &mut plan.streams {
            stream.resolved.sinks.clear();
        }
        let mut p = live(&plan);
        for _ in 0..5 {
            p.reserve_block().unwrap();
        }
        let old = p.engine.truth().emissions.clone();
        let ack = send(
            &mut p,
            1,
            Action::Maneuver {
                platform: "ac1".into(),
                primitive: Maneuver::Turn {
                    heading_deg: 45.,
                    bank_deg: 10.,
                },
            },
        );
        let before = TruthTime::from_ps(ack.effective_ps - 1);
        let t = &p.changes.as_ref().unwrap().trajectories.0["ac1"];
        let base = &plan.resolved.trajectories.0["ac1"];
        assert_eq!(t.state_at(before).unwrap(), base.state_at(before).unwrap());
        assert_ne!(
            t.state_at(TruthTime::from_ps(100 * MS)).unwrap(),
            base.state_at(TruthTime::from_ps(100 * MS)).unwrap()
        );
        let code = |s: &str| Action::Set {
            target: "ac1_xpdr".into(),
            parameter: Parameter::Squawk(s.into()),
        };
        send(&mut p, 0, code("1234"));
        assert!(submit(&mut p, 0, code("8999")).rejection.is_some());
        p.reserve_block().unwrap();
        assert_eq!(p.snapshot(false).entities["ac1_xpdr"]["squawk"], "1234");
        assert_eq!(&p.engine.truth().emissions[..old.len()], &old);
    }

    #[test]
    fn distinct_commands_racing_reservation_replay_in_admitted_order() {
        let plan = plan("behavior.toml");
        let dir = std::env::temp_dir().join(format!("iqsim-control-race-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        let scheduler = Scheduler::new(&plan, 1).unwrap();
        let cpu = CpuBackend::new(1);
        let mut blocks = Vec::new();
        let before = {
            let mut actor = scheduler.before_advance();
            actor.session = Some(Session {
                file: Some(File::create_new(dir.join("events.jsonl")).unwrap()),
                ..Session::default()
            });
            send(&mut actor, 0, Action::Start {});
            blocks.push(actor.step(&cpu).unwrap().unwrap());
            actor.boundary.c().as_ps()
        };
        let barrier = std::sync::Barrier::new(3);
        std::thread::scope(|scope| {
            for watts in [50., 75.] {
                let barrier = &barrier;
                let scheduler = &scheduler;
                scope.spawn(move || {
                    let request = Envelope {
                        schema_version: 1,
                        client_session_id: "test".into(),
                        id: watts.to_string(),
                        body: Message::Command(Command {
                            requested_ps: 0,
                            action: Action::Set {
                                target: "radar".into(),
                                parameter: Parameter::PowerW(watts),
                            },
                        }),
                    };
                    barrier.wait();
                    scheduler.handle(request, &mut |m| {
                        assert!(matches!(m, Message::Ack(a) if a.rejection.is_none()));
                        true
                    });
                });
            }
            barrier.wait();
            blocks.push(scheduler.before_advance().step(&cpu).unwrap().unwrap());
        });
        let mut actor = scheduler.before_advance();
        let after = actor.boundary.c().as_ps();
        assert!(after > before);
        while let Some(x) = actor.step(&cpu).unwrap() {
            blocks.push(x);
        }
        actor.seal().unwrap();
        let s = actor.session.as_ref().unwrap();
        assert_eq!(s.entries.len(), 3);
        let truth = actor.engine.truth();
        assert_eq!(truth.applied.len(), 2);
        for (i, e) in s.entries[1..].iter().enumerate() {
            assert_eq!(e.ack.ingress, 2 + i as u64);
            assert_eq!(
                e.ack.effective_ps,
                match e.block {
                    1 => before,
                    2 => after,
                    _ => panic!("admission outside the raced reservation"),
                }
            );
            assert_eq!(truth.applied[i].ingress.0, e.ack.ingress);
            assert_eq!(truth.applied[i].time.as_ps(), e.ack.effective_ps);
        }
        let replay = Scheduler::new(&plan, 2).unwrap();
        replay
            .controlled(Control::Replay(&dir, s.identity.as_ref().unwrap()), || {
                let mut check = replay.before_advance();
                let cpu = CpuBackend::new(2);
                for expected in blocks {
                    assert!(check.step(&cpu)?.as_ref() == Some(&expected));
                }
                assert_eq!(check.engine.truth(), truth);
                Ok(())
            })
            .unwrap();
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn duty_cap_leaves_the_lock_free_for_as_long_as_it_was_held() {
        let now = Instant::now();
        let hold = Duration::from_millis(5);
        assert_eq!(duty_cap_wait(None, now), Duration::ZERO);
        assert_eq!(duty_cap_wait(Some((now, hold)), now), hold);
        let later = now + Duration::from_millis(2);
        assert_eq!(
            duty_cap_wait(Some((now, hold)), later),
            Duration::from_millis(3)
        );
        assert_eq!(
            duty_cap_wait(Some((now, hold)), now + Duration::from_millis(10)),
            Duration::ZERO
        );
    }

    #[test]
    fn queued_requests_share_one_sync_and_reply_after_release() {
        let plan = plan("minimal.toml");
        let dir = std::env::temp_dir().join(format!("iqsim-control-batch-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir(&dir).unwrap();
        let scheduler = Scheduler::new(&plan, 1).unwrap();
        scheduler.actor.lock().unwrap().session = Some(Session {
            file: Some(File::create_new(dir.join("events.jsonl")).unwrap()),
            ..Session::default()
        });
        let envelope = |id: &str, body| Envelope {
            schema_version: 1,
            client_session_id: "test".into(),
            id: id.into(),
            body,
        };
        let command = |at, action| {
            Message::Command(Command {
                requested_ps: at,
                action,
            })
        };
        scheduler.handle(envelope("start", command(0, Action::Start {})), &mut |m| {
            assert!(matches!(m, Message::Ack(_)));
            true
        });
        let requests = vec![
            envelope("a", command(MS, power(0.5))),
            envelope("b", command(2 * MS, power(0.25))),
            envelope("a", command(MS, power(0.75))),
            envelope("", command(MS, power(0.75))),
            envelope(
                "q",
                Message::Status {
                    command_id: Some("b".into()),
                },
            ),
        ];
        let mut replies = BTreeMap::new();
        scheduler.handle_batch(requests, &mut |i, m| {
            // Released, and an admission's ack leaves only after its record:
            // both admissions are in the journal before either is answered.
            // The malformed request (3) is answered before admission starts.
            assert_eq!(scheduler.pending.load(Ordering::SeqCst), 0);
            assert!(scheduler.actor.try_lock().is_ok());
            if i < 2 {
                let journal = fs::read_to_string(dir.join("events.jsonl")).unwrap();
                assert_eq!(journal.lines().count(), 3);
            }
            assert!(replies.insert(i, m).is_none(), "one reply per request");
            true
        });
        assert_eq!(replies.len(), 5);
        let Message::Ack(b) = &replies[&1] else {
            panic!("{:?}", replies[&1])
        };
        assert!(matches!(&replies[&0], Message::Ack(a) if a.ingress == 2));
        assert_eq!(b.ingress, 3);
        assert!(
            matches!(&replies[&2], Message::Error { message } if message.contains("different command"))
        );
        assert!(matches!(&replies[&3], Message::Error { message } if message.contains("identity")));
        assert!(matches!(&replies[&4], Message::Snapshot(s) if s.command.as_ref() == Some(b)));
        let actor = scheduler.actor.lock().unwrap();
        let s = actor.session.as_ref().unwrap();
        // Start, then one hold with one sync for both admissions.
        assert_eq!(s.syncs, 2);
        assert_eq!(s.admission_lock_ns.len(), 2);
        assert!(scheduler.last_hold.lock().unwrap().is_some());
        drop(actor);
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn failed_reply_and_concurrent_retries_retire_only_once() {
        let mut plan = plan("behavior.toml");
        for stream in &mut plan.streams {
            stream.resolved.sinks.clear();
        }
        let scheduler = Scheduler::new(&plan, 1).unwrap();
        let mut actor = live(&plan);
        actor.reserve_block().unwrap();
        let boundary = actor.boundary.c().as_ps();
        *scheduler.actor.lock().unwrap() = actor;
        let request = Envelope {
            schema_version: 1,
            client_session_id: "a".into(),
            id: "remove".into(),
            body: Message::Command(Command {
                requested_ps: 0,
                action: Action::RemoveEntity {
                    target: "radar".into(),
                },
            }),
        };
        let mut result = None;
        scheduler.handle(request.clone(), &mut |m| {
            assert_eq!(scheduler.pending.load(Ordering::SeqCst), 0);
            assert!(scheduler.actor.try_lock().is_ok());
            result = Some(m);
            false
        });
        let original = result.unwrap();
        assert!(matches!(&original,Message::Ack(a) if a.ingress==2 && a.effective_ps==boundary));
        std::thread::scope(|scope| {
            for _ in 0..4 {
                scope.spawn(|| {
                    scheduler.handle(request.clone(), &mut |m| {
                        assert_eq!(m, original);
                        true
                    })
                });
            }
            scope.spawn(|| {
                scheduler.before_advance().reserve_block().unwrap();
            });
        });
        assert_eq!(scheduler.snapshot(false).reply_failures, 1);
        let mut actor = scheduler.before_advance();
        assert_eq!(actor.engine.truth().applied.len(), 1);
        assert!(!actor.snapshot(false).entities.contains_key("radar"));
        let s = actor.session.as_ref().unwrap();
        assert_eq!(s.count, 6);
        assert_eq!(s.entries.len(), 2);
    }

    #[test]
    fn retune_keeps_delayed_emissions_and_immutable_jobs() {
        let mut plan = plan("behavior.toml");
        // Move the receiver to the opposite hemisphere for a 30 ms flight.
        let far: std::sync::Arc<dyn iqsim_geo::Trajectory> =
            std::sync::Arc::new(iqsim_geo::Static::from_ecef(
                iqsim_geo::Ecef::new(-6_378_137., 0., 0.),
                iqsim_geo::Quat::IDENTITY,
            ));
        plan.resolved
            .trajectories
            .0
            .insert("rx_site".into(), far.clone());
        plan.streams.truncate(1);
        let s = &mut plan.streams[0];
        s.scene.receiver = far;
        s.resolved.sample_count = s.resolved.block_len * 55;
        let mut p = live(&plan);
        let mut base = Pipeline::new(&plan).unwrap();
        let cpu = CpuBackend::new(1);
        for _ in 0..5 {
            assert_eq!(p.step(&cpu).unwrap(), base.step(&cpu).unwrap());
        }
        let ack = send(
            &mut p,
            0,
            Action::Set {
                target: "radar".into(),
                parameter: Parameter::FrequencyUhz(1_030_500_000_000_000),
            },
        );
        assert_eq!(ack.effective_ps, p.boundary.c().as_ps());
        let retune = (ack.effective_ps, 1_030_500_000_000_000);
        assert_eq!(
            p.session.as_ref().unwrap().retunes(),
            BTreeMap::from([("radar".to_owned(), vec![retune])])
        );
        let mut difference = false;
        let first_change = p.engine.truth().arrivals[0].arrival.as_ps() + ack.effective_ps - MS;
        for b in 5..55 {
            let live = p.step(&cpu).unwrap();
            let expected = base.step(&cpu).unwrap();
            if (b + 1) * MS < first_change {
                assert_eq!(live, expected);
            }
            difference |= live != expected;
        }
        assert!(difference);
        let log = p.engine.truth();
        assert_eq!(log.emissions[0].carrier_uhz, 1_030_000_000_000_000);
        assert_eq!(log.applied.len(), 1);
        assert!(log.arrivals[0].arrival.as_ps() > ack.effective_ps + 20 * MS);
    }
}
