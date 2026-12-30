//! Run exports (contracts §18): the truth log as Parquet tables and the
//! consumer-knowledge file.
//!
//! Both are deterministic functions of the resolved scenario and the run, so
//! `sim run` writes them, records each file's SHA-256 in the manifest, and replay
//! regenerates them and compares the hashes.
//!
//! - **Truth tables** (privileged, `run/truth/<table>.parquet`, written with
//!   [`iqsim_io::table`]): `platform_states`, `emissions`, `pulses`, `causal_links`,
//!   `arrivals` (with render and output sample indices), `receptions`, `entity_states`,
//!   `admissions` and, with an atmosphere, `path_delays`. Column lists are in contracts §18.1.
//! - **Consumer knowledge** (`consumer/knowledge.json`, consumer-visible): what a
//!   consumer of the receiver streams is allowed to know: each SSR interrogator's
//!   surveyed antenna position (with the drawn survey error), carrier, nominal PRF/PRI,
//!   mode interlace and scan schedule, and the receiver site with its channels and
//!   recordings. It never carries the true stagger or jitter, aircraft, transponders
//!   or anything else from truth (§18.2).

use std::sync::Arc;

use iqsim_behavior::{CommandAction, EventId, Outcome, StateValue};
use iqsim_contracts::{ExportRecord, sha256_hex};
use iqsim_core::{AcqInstant, ClockMap, TimestampClock, TruthTime};
use iqsim_geo::trajectory::Lookback;
use iqsim_geo::{Ecef, LocalNed, MAX_LOOKBACK, Mounted, Trajectory, Vec3};
use iqsim_io::table::{ColumnData, Table, write_parquet};
use iqsim_receiver::ReceiverChannelState;
use serde_json::{Value, json};

use crate::offline::RunError;
use crate::pipeline::PipelineResult;
use crate::plan::RunPlan;
use crate::scene::SceneError;

/// Consumer-knowledge format version.
pub const KNOWLEDGE_SCHEMA_VERSION: u32 = 1;

/// Path of the consumer-knowledge file, relative to the run directory.
pub const KNOWLEDGE_PATH: &str = "consumer/knowledge.json";

/// Directory of the truth tables, relative to the run directory.
pub const TRUTH_TABLE_DIR: &str = "run/truth";

/// One export file, ready to write.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExportFile {
    /// Export name (`truth.<table>` or `consumer_knowledge`).
    pub name: String,
    /// Path relative to the run directory.
    pub path: String,
    /// `parquet` or `json`.
    pub format: &'static str,
    /// Under `consumer/`.
    pub consumer_visible: bool,
    /// File content.
    pub bytes: Vec<u8>,
}

impl ExportFile {
    /// The manifest record (name, path, format, visibility, SHA-256).
    pub fn record(&self) -> ExportRecord {
        ExportRecord {
            name: self.name.clone(),
            path: self.path.clone(),
            format: self.format.to_owned(),
            consumer_visible: self.consumer_visible,
            sha256: sha256_hex(&self.bytes),
        }
    }
}

fn created_by() -> String {
    format!("iqsim {}", env!("CARGO_PKG_VERSION"))
}

fn io(e: iqsim_io::IoError) -> RunError {
    RunError::Io(e.to_string())
}

fn geo(e: iqsim_geo::GeoError) -> RunError {
    RunError::Scene(SceneError::Geo(e))
}

/// Every export of a run, sorted by name.
pub fn run_exports(plan: &RunPlan, run: &PipelineResult) -> Result<Vec<ExportFile>, RunError> {
    let actual = crate::offline::final_plan(plan, run);
    let mut files = truth_tables(&actual, run)?;
    let knowledge = consumer_knowledge(plan)?;
    let mut bytes = serde_json::to_vec_pretty(&knowledge).expect("knowledge serializes");
    bytes.push(b'\n');
    files.push(ExportFile {
        name: "consumer_knowledge".to_owned(),
        path: KNOWLEDGE_PATH.to_owned(),
        format: "json",
        consumer_visible: true,
        bytes,
    });
    files.sort_by(|a, b| a.name.cmp(&b.name));
    Ok(files)
}

/// The scene-emitter index of (entity, channel), if it is rendered.
fn scene_index(plan: &RunPlan, entity: u32, channel: u16) -> Option<usize> {
    let resolved = plan
        .resolved
        .emitters
        .iter()
        .position(|e| e.entity_id == entity)?;
    plan.channels
        .iter()
        .position(|&(r, c)| r == resolved && c == channel)
}

/// The phase centre of scene emitter `i` as a transmitter trajectory: with the same
/// [`Lookback`] before its start as the renderer and link model use, so every emission
/// that rendered can be exported.
fn phase_centre(plan: &RunPlan, i: usize) -> Result<Lookback, RunError> {
    let e = &plan.emitters[i];
    let mounted = Mounted::new(Arc::clone(&e.trajectory), e.mount.lever_arm_body_m).map_err(geo)?;
    Lookback::new(Arc::new(mounted), MAX_LOOKBACK).map_err(geo)
}

/// The platform trajectory of scene emitter `i`, with the transmitter lookback.
fn platform_tx(plan: &RunPlan, i: usize) -> Result<Lookback, RunError> {
    Lookback::new(Arc::clone(&plan.emitters[i].trajectory), MAX_LOOKBACK).map_err(geo)
}

/// The first instant at or after truth time 0 where `t` is defined.
fn first_defined(t: &dyn Trajectory) -> TruthTime {
    t.span()
        .start
        .map_or(TruthTime::from_ps(0), |s| s.max(TruthTime::from_ps(0)))
}

fn u64_col(v: impl IntoIterator<Item = u64>) -> ColumnData {
    ColumnData::UInt64(v.into_iter().collect())
}

fn i64_col(v: impl IntoIterator<Item = i64>) -> ColumnData {
    ColumnData::Int64(v.into_iter().collect())
}

fn f64_col(v: impl IntoIterator<Item = f64>) -> ColumnData {
    ColumnData::Float64(v.into_iter().collect())
}

fn str_col<S: Into<String>>(v: impl IntoIterator<Item = S>) -> ColumnData {
    ColumnData::Utf8(v.into_iter().map(Into::into).collect())
}

/// Builds a table from (name, column) pairs.
fn table(cols: Vec<(&str, ColumnData)>) -> Result<Table, RunError> {
    let mut t = Table::new();
    for (name, data) in cols {
        t.push(name, data).map_err(io)?;
    }
    Ok(t)
}

fn parquet_file(name: &str, t: &Table) -> Result<ExportFile, RunError> {
    Ok(ExportFile {
        name: format!("truth.{name}"),
        path: format!("{TRUTH_TABLE_DIR}/{name}.parquet"),
        format: "parquet",
        consumer_visible: false,
        bytes: write_parquet(t, &created_by()).map_err(io)?,
    })
}

/// Geodetic latitude and longitude in degrees and ellipsoidal height in metres.
fn geodetic_deg(p: Ecef) -> Result<(f64, f64, f64), RunError> {
    let g = p.to_geodetic().map_err(geo)?;
    Ok((g.lat_rad.to_degrees(), g.lon_rad.to_degrees(), g.h_m))
}

/// An event reference as (kind-free) entity, sequence and command columns.
fn event_parts(run: &PipelineResult, e: EventId) -> (Option<String>, Option<u64>, Option<u64>) {
    match e {
        EventId::Entity { entity, seq } => (
            Some(
                run.entities
                    .get(&entity.0)
                    .cloned()
                    .unwrap_or_else(|| format!("entity {}", entity.0)),
            ),
            Some(seq),
            None,
        ),
        EventId::Command(i) => (None, None, Some(i.0)),
    }
}

/// The truth log as Parquet tables (contracts §18.1).
pub fn truth_tables(plan: &RunPlan, run: &PipelineResult) -> Result<Vec<ExportFile>, RunError> {
    let log = &run.truth;
    let name = |id: u32| {
        run.entities
            .get(&id)
            .cloned()
            .unwrap_or_else(|| format!("entity {id}"))
    };
    let altitude = &plan.resolved.altitude;
    let mut files = Vec::new();

    // Platform kinematic states at every multiple of the truth-state interval in
    // [0, duration] where the trajectory is defined.
    {
        let interval = plan.resolved.truth_state_interval_ps.max(1);
        let (mut t_ps, mut pf, mut pos, mut vel, mut geod, mut pa) = (
            Vec::new(),
            Vec::new(),
            [Vec::new(), Vec::new(), Vec::new()],
            [Vec::new(), Vec::new(), Vec::new()],
            [Vec::new(), Vec::new(), Vec::new()],
            Vec::new(),
        );
        let mut t = 0_i64;
        while t <= plan.resolved.duration_ps {
            for p in &plan.resolved.platforms {
                let Some(traj) = plan.resolved.trajectories.0.get(&p.name) else {
                    continue;
                };
                let Ok(s) = traj.state_at(TruthTime::from_ps(t)) else {
                    continue;
                };
                let (lat, lon, h) = geodetic_deg(s.position)?;
                t_ps.push(t);
                pf.push(p.name.clone());
                for (k, v) in [s.position.x, s.position.y, s.position.z]
                    .into_iter()
                    .enumerate()
                {
                    pos[k].push(v);
                }
                for (k, v) in [s.velocity.x, s.velocity.y, s.velocity.z]
                    .into_iter()
                    .enumerate()
                {
                    vel[k].push(v);
                }
                for (k, v) in [lat, lon, h].into_iter().enumerate() {
                    geod[k].push(v);
                }
                pa.push(
                    s.position
                        .to_geodetic()
                        .ok()
                        .and_then(|g| altitude.pressure_altitude_ft(g).ok()),
                );
            }
            t = match t.checked_add(interval) {
                Some(n) => n,
                None => break,
            };
        }
        let [x, y, z] = pos;
        let [vx, vy, vz] = vel;
        let [lat, lon, h] = geod;
        files.push(parquet_file(
            "platform_states",
            &table(vec![
                ("time_ps", i64_col(t_ps)),
                ("platform", str_col(pf)),
                ("x_m", f64_col(x)),
                ("y_m", f64_col(y)),
                ("z_m", f64_col(z)),
                ("vx_m_s", f64_col(vx)),
                ("vy_m_s", f64_col(vy)),
                ("vz_m_s", f64_col(vz)),
                ("lat_deg", f64_col(lat)),
                ("lon_deg", f64_col(lon)),
                ("height_m", f64_col(h)),
                ("pressure_altitude_ft", ColumnData::OptFloat64(pa)),
            ])?,
        )?);
    }

    // Atmospheric delays of every ray at the truth-state interval (contracts §32.6).
    if plan.resolved.atmosphere.is_some() {
        let rows = crate::path_delays::path_delays(plan, run)?;
        let part = |f: fn(&crate::path_delays::RayDelays) -> f64| {
            f64_col(rows.iter().map(|r| f(&r.delays)))
        };
        files.push(parquet_file(
            "path_delays",
            &table(vec![
                ("time_ps", i64_col(rows.iter().map(|r| r.time_ps))),
                ("stream", str_col(rows.iter().map(|r| r.stream.as_str()))),
                ("emitter", str_col(rows.iter().map(|r| r.emitter.as_str()))),
                ("ray", str_col(rows.iter().map(|r| r.ray))),
                ("geometric_delay_s", part(|d| d.geometric_delay_s)),
                ("troposphere_delay_s", part(|d| d.troposphere_delay_s)),
                (
                    "ionosphere_group_delay_s",
                    part(|d| d.ionosphere_group_delay_s),
                ),
                ("slant_tec_tecu", part(|d| d.slant_tec_tecu)),
                ("elevation_rad", part(|d| d.elevation_rad)),
            ])?,
        )?);
    }

    // Emissions, with the radiating phase centre at the emission time.
    {
        let n = log.emissions.len();
        let mut c = EmissionColumns::with_capacity(n);
        for e in &log.emissions {
            c.id.push(e.id.0);
            c.emitter.push(name(e.emitter.0));
            c.channel.push(i64::from(e.channel));
            c.time.push(e.time.as_ps());
            c.carrier.push(e.carrier_uhz);
            c.power.push(e.power_w);
            c.pulses.push(e.pulses.len() as u64);
            c.first.push(e.extent.0.as_ps());
            c.last.push(e.extent.1.as_ps());
            c.kind.push(e.cause.event_kind.to_owned());
            let (ent, seq, cmd) = event_parts(run, e.cause.event);
            c.cause_entity.push(ent);
            c.cause_seq.push(seq);
            c.cause_command.push(cmd);
            c.trigger.push(e.cause.trigger.map(|t| t.0));
            match scene_index(plan, e.emitter.0, e.channel) {
                Some(i) => {
                    let pc = phase_centre(plan, i)?;
                    let s = pc.state(AcqInstant::from_truth_time(e.time)).map_err(geo)?;
                    let (lat, lon, h) = geodetic_deg(s.position)?;
                    let platform = platform_tx(plan, i)?.state_at(e.time).map_err(geo)?;
                    c.tx[0].push(Some(s.position.x));
                    c.tx[1].push(Some(s.position.y));
                    c.tx[2].push(Some(s.position.z));
                    c.geod[0].push(Some(lat));
                    c.geod[1].push(Some(lon));
                    c.geod[2].push(Some(h));
                    c.pa.push(
                        platform
                            .position
                            .to_geodetic()
                            .ok()
                            .and_then(|g| altitude.pressure_altitude_ft(g).ok()),
                    );
                }
                None => {
                    for k in 0..3 {
                        c.tx[k].push(None);
                        c.geod[k].push(None);
                    }
                    c.pa.push(None);
                }
            }
        }
        let [tx, ty, tz] = c.tx;
        let [lat, lon, h] = c.geod;
        files.push(parquet_file(
            "emissions",
            &table(vec![
                ("emission_id", u64_col(c.id)),
                ("emitter", str_col(c.emitter)),
                ("channel", i64_col(c.channel)),
                ("time_ps", i64_col(c.time)),
                ("carrier_uhz", i64_col(c.carrier)),
                ("power_w", f64_col(c.power)),
                ("pulse_count", u64_col(c.pulses)),
                ("first_pulse_start_ps", i64_col(c.first)),
                ("last_pulse_end_ps", i64_col(c.last)),
                ("cause_event_kind", str_col(c.kind)),
                ("cause_entity", ColumnData::OptUtf8(c.cause_entity)),
                ("cause_seq", ColumnData::OptUInt64(c.cause_seq)),
                ("cause_command", ColumnData::OptUInt64(c.cause_command)),
                ("trigger_emission", ColumnData::OptUInt64(c.trigger)),
                ("tx_x_m", ColumnData::OptFloat64(tx)),
                ("tx_y_m", ColumnData::OptFloat64(ty)),
                ("tx_z_m", ColumnData::OptFloat64(tz)),
                ("tx_lat_deg", ColumnData::OptFloat64(lat)),
                ("tx_lon_deg", ColumnData::OptFloat64(lon)),
                ("tx_height_m", ColumnData::OptFloat64(h)),
                (
                    "platform_pressure_altitude_ft",
                    ColumnData::OptFloat64(c.pa),
                ),
            ])?,
        )?);
    }

    // Pulses of every emission.
    {
        let (mut id, mut idx, mut start, mut rise, mut fs, mut fall, mut amp) = (
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
        );
        for e in &log.emissions {
            for (k, p) in e.pulses.iter().enumerate() {
                id.push(e.id.0);
                idx.push(k as u64);
                start.push(p.start_ps);
                rise.push(p.rise_ps);
                fs.push(p.fall_start_ps);
                fall.push(p.fall_ps);
                amp.push(f64::from(p.amplitude));
            }
        }
        files.push(parquet_file(
            "pulses",
            &table(vec![
                ("emission_id", u64_col(id)),
                ("pulse_index", u64_col(idx)),
                ("start_ps", i64_col(start)),
                ("rise_ps", i64_col(rise)),
                ("fall_start_ps", i64_col(fs)),
                ("fall_ps", i64_col(fall)),
                ("amplitude", f64_col(amp)),
            ])?,
        )?);
    }

    // Causal links: every triggered emission and its trigger.
    {
        let (mut em, mut by, mut kind, mut ent, mut seq, mut cmd) = (
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
        );
        for e in &log.emissions {
            if let Some(t) = e.cause.trigger {
                em.push(e.id.0);
                by.push(t.0);
                kind.push(e.cause.event_kind.to_owned());
                let (a, b, c) = event_parts(run, e.cause.event);
                ent.push(a);
                seq.push(b);
                cmd.push(c);
            }
        }
        files.push(parquet_file(
            "causal_links",
            &table(vec![
                ("emission_id", u64_col(em)),
                ("caused_by_emission", u64_col(by)),
                ("via_event_kind", str_col(kind)),
                ("via_entity", ColumnData::OptUtf8(ent)),
                ("via_seq", ColumnData::OptUInt64(seq)),
                ("via_command", ColumnData::OptUInt64(cmd)),
            ])?,
        )?);
    }

    // Arrivals at every stream, with render and output sample indices.
    {
        let (mut id, mut stream, mut at, mut delay, mut render, mut output) = (
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
        );
        // The render sample's actual acquisition instant (ClockMap) and the time the
        // receiver reports for it (timestamp clock), floored to ps (contracts §3).
        let (mut acquired, mut reported) = (Vec::new(), Vec::new());
        // Decimation factor M and filter delay d (render samples) per stream.
        let mut decimation = std::collections::BTreeMap::new();
        for s in &plan.streams {
            let md = match s.chain {
                Some(c) => {
                    let state = ReceiverChannelState::new(c)?;
                    let m = c.decimation.map_or(1, |x| u64::from(x.factor));
                    let d = state
                        .decimation_taps()
                        .map_or(0, |t| (t.len() as u64 - 1) / 2);
                    (m, d)
                }
                None => (1, 0),
            };
            decimation.insert(s.resolved.id.clone(), md);
        }
        for a in &log.arrivals {
            let sid = &run.receivers[a.receiver.0];
            let s = plan
                .streams
                .iter()
                .find(|s| &s.resolved.id == sid)
                .ok_or_else(|| RunError::Io(format!("unknown stream {sid}")))?;
            let n = s
                .clock
                .index_at_or_after(AcqInstant::from_truth_time(a.arrival))
                .map_err(SceneError::Time)?
                .get();
            // Output index j holds render index j·M − d (decimation by M with d render
            // samples of filter delay), so render sample n appears at ⌈(n + d)/M⌉.
            let (m, d) = decimation[sid];
            id.push(a.emission.0);
            stream.push(sid.clone());
            at.push(a.arrival.as_ps());
            delay.push(a.delay_s);
            let t = s
                .clock
                .instant(iqsim_core::SampleIndex::new(n))
                .map_err(SceneError::Time)?;
            acquired.push(t.ps().as_ps());
            reported.push(s.timestamp.label(t).map_err(SceneError::Time)?.ps);
            render.push(n);
            output.push((n + d).div_ceil(m));
        }
        files.push(parquet_file(
            "arrivals",
            &table(vec![
                ("emission_id", u64_col(id)),
                ("stream", str_col(stream)),
                ("first_pulse_arrival_ps", i64_col(at)),
                ("delay_s", f64_col(delay)),
                ("render_sample_index", u64_col(render)),
                ("output_sample_index", u64_col(output)),
                ("render_sample_acquisition_ps", i64_col(acquired)),
                ("render_sample_reported_ps", i64_col(reported)),
            ])?,
        )?);
    }

    // Receptions processed by listeners.
    {
        let r = &log.receptions;
        files.push(parquet_file(
            "receptions",
            &table(vec![
                ("emission_id", u64_col(r.iter().map(|x| x.emission.0))),
                ("listener", str_col(r.iter().map(|x| name(x.listener.0)))),
                (
                    "arrival_ps",
                    i64_col(r.iter().map(|x| x.link.arrival.as_ps())),
                ),
                ("delay_s", f64_col(r.iter().map(|x| x.link.delay_s))),
                ("range_m", f64_col(r.iter().map(|x| x.link.range_m))),
                (
                    "received_power_w",
                    f64_col(r.iter().map(|x| x.link.received_power_w)),
                ),
                ("tx_gain", f64_col(r.iter().map(|x| x.link.tx_gain))),
                ("rx_gain", f64_col(r.iter().map(|x| x.link.rx_gain))),
                (
                    "polarization",
                    f64_col(r.iter().map(|x| x.link.polarization)),
                ),
                ("shadow", f64_col(r.iter().map(|x| x.link.shadow))),
                (
                    "obstructed",
                    ColumnData::Bool(r.iter().map(|x| x.link.obstructed).collect()),
                ),
                (
                    "diffraction_loss_db",
                    f64_col(r.iter().map(|x| x.link.diffraction_loss_db)),
                ),
            ])?,
        )?);
    }

    // Behavior state snapshots, one row per (instant, entity, field).
    {
        let (mut t, mut ent, mut beh, mut key, mut kind, mut val) = (
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
        );
        for st in &log.states {
            for (k, v) in &st.values {
                let (kd, x) = match *v {
                    StateValue::Bool(b) => ("bool", i64::from(b)),
                    StateValue::Int(i) => ("int", i),
                    StateValue::UInt(u) => (
                        "uint",
                        i64::try_from(u).map_err(|_| {
                            RunError::Io(format!("state {k} = {u} does not fit in i64"))
                        })?,
                    ),
                };
                t.push(st.time.as_ps());
                ent.push(name(st.entity.0));
                beh.push(st.kind.to_owned());
                key.push((*k).to_owned());
                kind.push(kd.to_owned());
                val.push(x);
            }
        }
        files.push(parquet_file(
            "entity_states",
            &table(vec![
                ("time_ps", i64_col(t)),
                ("entity", str_col(ent)),
                ("behavior", str_col(beh)),
                ("key", str_col(key)),
                ("value_kind", str_col(kind)),
                ("value", i64_col(val)),
            ])?,
        )?);
    }

    // Command admissions (empty without live commands).
    {
        let a = &log.admissions;
        files.push(parquet_file(
            "admissions",
            &table(vec![
                ("ingress", u64_col(a.iter().map(|x| x.ingress.0))),
                (
                    "requested_ps",
                    i64_col(a.iter().map(|x| x.requested.as_ps())),
                ),
                (
                    "effective_ps",
                    i64_col(a.iter().map(|x| x.effective.as_ps())),
                ),
                (
                    "target",
                    str_col(a.iter().map(|x| name(x.command.target.0))),
                ),
                (
                    "action",
                    str_col(a.iter().map(|x| match x.command.action {
                        CommandAction::Retire => "remove_entity".into(),
                        CommandAction::SetEnabled(on) => format!("set_enabled={on}"),
                        CommandAction::Frequency(f) => format!("frequency_uhz={f}"),
                        CommandAction::Power(bits) => format!("power_w={}", f64::from_bits(bits)),
                        CommandAction::Squawk(code) => format!("squawk={code:04o}"),
                    })),
                ),
                (
                    "outcome",
                    str_col(a.iter().map(|x| match &x.outcome {
                        Outcome::Accepted => "accepted".to_owned(),
                        Outcome::Rejected(why) => format!("rejected: {why}"),
                    })),
                ),
            ])?,
        )?);
    }
    Ok(files)
}

/// Columns of the emissions table.
struct EmissionColumns {
    id: Vec<u64>,
    emitter: Vec<String>,
    channel: Vec<i64>,
    time: Vec<i64>,
    carrier: Vec<i64>,
    power: Vec<f64>,
    pulses: Vec<u64>,
    first: Vec<i64>,
    last: Vec<i64>,
    kind: Vec<String>,
    cause_entity: Vec<Option<String>>,
    cause_seq: Vec<Option<u64>>,
    cause_command: Vec<Option<u64>>,
    trigger: Vec<Option<u64>>,
    tx: [Vec<Option<f64>>; 3],
    geod: [Vec<Option<f64>>; 3],
    pa: Vec<Option<f64>>,
}

impl EmissionColumns {
    fn with_capacity(n: usize) -> Self {
        Self {
            id: Vec::with_capacity(n),
            emitter: Vec::with_capacity(n),
            channel: Vec::with_capacity(n),
            time: Vec::with_capacity(n),
            carrier: Vec::with_capacity(n),
            power: Vec::with_capacity(n),
            pulses: Vec::with_capacity(n),
            first: Vec::with_capacity(n),
            last: Vec::with_capacity(n),
            kind: Vec::with_capacity(n),
            cause_entity: Vec::with_capacity(n),
            cause_seq: Vec::with_capacity(n),
            cause_command: Vec::with_capacity(n),
            trigger: Vec::with_capacity(n),
            tx: [Vec::new(), Vec::new(), Vec::new()],
            geod: [Vec::new(), Vec::new(), Vec::new()],
            pa: Vec::with_capacity(n),
        }
    }
}

/// Azimuth (degrees from north, clockwise, in [0, 360)) of the antenna boresight of
/// scene emitter `i` at `t`.
fn boresight_azimuth_deg(plan: &RunPlan, i: usize, t: AcqInstant) -> Result<f64, RunError> {
    let e = &plan.emitters[i];
    let state = e.trajectory.state(t).map_err(geo)?;
    let q_body_ant = match &e.mount.scan {
        None => e.mount.q_body_ant,
        Some(s) => s.rotation(t) * e.mount.q_body_ant,
    };
    let dir = state
        .q_ecef_body
        .rotate(q_body_ant.rotate(Vec3::new(0.0, 0.0, 1.0)));
    let ned = LocalNed::new(state.position.to_geodetic().map_err(geo)?).vector_to_ned(dir);
    let az = libm::atan2(ned.y, ned.x).to_degrees();
    Ok(if az < 0.0 { az + 360.0 } else { az })
}

/// A UTC instant as the receiver's SigMF `core:datetime` string.
fn utc(plan: &RunPlan, t: TruthTime) -> Result<String, RunError> {
    let r = &plan.resolved;
    Ok(iqsim_io::utc::format_datetime(
        r.epoch_unix_seconds,
        r.epoch_nanos,
        iqsim_core::IdealTimestampClock
            .label(AcqInstant::from_truth_time(t))
            .map_err(SceneError::Time)?,
    )?)
}

fn position_json(p: Ecef) -> Result<Value, RunError> {
    let (lat, lon, h) = geodetic_deg(p)?;
    Ok(json!({ "lat_deg": lat, "lon_deg": lon, "height_m": h }))
}

/// The consumer-knowledge document (contracts §18.2).
pub fn consumer_knowledge(plan: &RunPlan) -> Result<Value, RunError> {
    let r = &plan.resolved;
    let knowledge = r.consumer_knowledge.as_ref();
    let mut interrogators = Vec::new();
    for (k, e) in r.emitters.iter().enumerate() {
        let Some(x) = &e.ssr_interrogator else {
            continue;
        };
        let Some(i) = plan.channels.iter().position(|&(j, c)| j == k && c == 0) else {
            continue;
        };
        // Evaluated at the first instant the site exists (truth 0 for fixed sites),
        // which is also the scan's reference time.
        let tk = first_defined(plan.emitters[i].trajectory.as_ref());
        let at = AcqInstant::from_truth_time(tk);
        let centre = phase_centre(plan, i)?.state(at).map_err(geo)?.position;
        let (sigma, offset) = knowledge.map_or((0.0, [0.0; 3]), |kn| {
            (
                kn.survey_error_m,
                kn.survey_offsets
                    .iter()
                    .find(|o| o.emitter == e.name)
                    .map_or([0.0; 3], |o| o.enu_m),
            )
        });
        // The surveyed position: the phase centre moved by the drawn error (east,
        // north, up in its local frame).
        let ned = LocalNed::new(centre.to_geodetic().map_err(geo)?);
        let d = ned.vector_to_ecef(Vec3::new(offset[1], offset[0], -offset[2]));
        let surveyed = Ecef::new(centre.x + d.x, centre.y + d.y, centre.z + d.z);
        let az0 = boresight_azimuth_deg(plan, i, at)?;
        // The direction from a short step (1/64 turn, within the run, where every
        // trajectory is defined).
        let step = (x.scan_period_ps / 64).clamp(1, r.duration_ps.max(1));
        let probe =
            AcqInstant::from_truth_time(TruthTime::from_ps(tk.as_ps().saturating_add(step)));
        let az1 = boresight_azimuth_deg(plan, i, probe)?;
        let turn = (az1 - az0).rem_euclid(360.0);
        let direction = if turn < 180.0 {
            "clockwise"
        } else {
            "counterclockwise"
        };
        interrogators.push(json!({
            "name": e.name,
            "position": position_json(surveyed)?,
            "survey_sigma_m": sigma,
            "frequency_hz": e.carrier_uhz as f64 * 1e-6,
            "nominal_prf_hz": 1e12 / x.pri_ps as f64,
            "nominal_pri_s": x.pri_ps as f64 * 1e-12,
            "mode_interlace": x.interlace,
            "scan": {
                "period_s": x.scan_period_ps as f64 * 1e-12,
                "reference_time": utc(plan, tk)?,
                "azimuth_deg_at_reference": az0,
                "direction": direction,
            },
        }));
    }
    let mut receivers: Vec<Value> = Vec::new();
    for s in &plan.streams {
        if s.chain.is_none() {
            continue; // antenna ports are not receivers
        }
        let rx = s.resolved.entity.clone();
        let channel_name = s
            .resolved
            .id
            .strip_prefix(&format!("{rx}."))
            .unwrap_or(&s.resolved.id)
            .to_owned();
        let site = Mounted::new(
            Arc::clone(&s.scene.receiver),
            s.scene.receiver_mount.lever_arm_body_m,
        )
        .map_err(geo)?
        .state(AcqInstant::from_truth_time(first_defined(
            s.scene.receiver.as_ref(),
        )))
        .map_err(geo)?
        .position;
        let rate = crate::offline::output_rate(s)?;
        let channel = json!({
            "name": channel_name,
            "stream": s.resolved.id,
            "center_frequency_hz": s.resolved.center_uhz as f64 * 1e-6,
            "sample_rate_hz": rate.num() as f64 / rate.den() as f64,
            // Only SigMF sinks write recordings; network sinks write no files.
            "recordings": s.resolved.sinks.iter()
                .filter(|k| !plan.resolved.network_sinks.iter().any(|n| &n.name == *k))
                .map(|k| format!("{k}/{}.sigmf-data", s.resolved.id))
                .collect::<Vec<_>>(),
        });
        match receivers.iter_mut().find(|v| v["name"] == json!(rx)) {
            Some(v) => v["channels"]
                .as_array_mut()
                .expect("channels is an array")
                .push(channel),
            None => receivers.push(json!({
                "name": rx,
                "position": position_json(site)?,
                "channels": [channel],
            })),
        }
    }
    Ok(json!({
        "knowledge_schema_version": KNOWLEDGE_SCHEMA_VERSION,
        "notes": "Positions are WGS84 geodetic (height above the ellipsoid) of the antenna \
                  phase centres; interrogator positions carry the stated survey error. \
                  PRF/PRI and scan schedules are nominal. Scan azimuth is degrees from true \
                  north at the reference time, turning at 360°/period in the stated direction. \
                  Times are UTC as in the recordings' core:datetime.",
        "interrogators": interrogators,
        "receivers": receivers,
    }))
}
