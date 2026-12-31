//! Compile a prospective command timeline without mutating any reserved job.
use super::control::Entry;
use crate::{
    antenna::MountPlan,
    link::LinkModel,
    plan::{RunPlan, Trajectories, entity_id},
    scene::{ContinuousSpec, SceneBuilder, SceneEmitter, SharedSource, StaticWaveform},
};
use iqsim_behavior::{Command, CommandAction, EntityId};
use iqsim_contracts::control::{Action, Maneuver, Parameter, Source};
use iqsim_core::{
    BlockSpec, NoiseStream, ResponseSpec, SampleIndex, SampleRate, StreamId, StreamKind,
    TruthDuration, TruthTime,
};
use iqsim_geo::trajectory::{Heights, Primitive, TurnEnd, TurnRate};
use iqsim_waveform::{ContinuousSource, EndPolicy, SourceTimeline};
use std::{
    collections::{BTreeMap, BTreeSet},
    sync::Arc,
};

// Round sqrt(65 ln 2) up, with slack for the f32 Box-Muller operations.
const NOISE_PEAK: f64 = 6.72;

struct Gaussian(NoiseStream);
impl ContinuousSource for Gaussian {
    fn len(&self) -> u64 {
        u64::MAX
    }
    fn fill(&mut self, first: u64, out: &mut [[f64; 2]]) -> Result<(), String> {
        for (i, pair) in out.iter_mut().enumerate() {
            let (i, q) = self.0.sample(SampleIndex::new(
                first.checked_add(i as u64).ok_or("noise index overflow")?,
            ));
            *pair = [i.into(), q.into()];
        }
        Ok(())
    }
}

fn waveform(
    plan: &RunPlan,
    source: &Source,
    rate: Option<u64>,
    at: TruthTime,
) -> Result<StaticWaveform, String> {
    let Some(hz) = rate else {
        return Ok(StaticWaveform::Cw);
    };
    let rate = SampleRate::from_hz(hz).map_err(|e| e.to_string())?;
    let stream = NoiseStream::new(
        plan.resolved.seed,
        entity_id(&source.name),
        StreamId::new(StreamKind::InjectedNoise, 0),
    );
    Ok(StaticWaveform::Continuous(ContinuousSpec {
        chips: None,
        source: SharedSource::new(Gaussian(stream)),
        timeline: SourceTimeline {
            len: u64::MAX,
            policy: EndPolicy::ZeroPad,
        },
        rate,
        start: at,
        response: ResponseSpec {
            passband_edge_uhz: hz as i64 * 400_000,
            stopband_edge_uhz: hz as i64 * 500_000,
            stopband_atten_mdb: 80_000,
            group_delay_ps: 0,
        },
        scale: 1.,
        peak: NOISE_PEAK,
    }))
}

// A new epoch starts at each RF change. A previous epoch remains available for
// propagation and pulse tails, even after a disable or removal.
#[derive(Clone)]
struct Epoch {
    channel: usize,
    platform: String,
    path: SceneEmitter,
    from: TruthTime,
    to: TruthTime,
    enabled: bool,
}
impl Epoch {
    fn scheduled(&self) -> bool {
        matches!(self.path.waveform, StaticWaveform::Scheduled { .. })
    }
}

pub(super) struct Changes<'p> {
    pub builders: Vec<Option<Arc<SceneBuilder<'p>>>>,
    pub trajectories: Trajectories,
    pub links: LinkModel,
    pub command: Option<Command>,
}

fn append(
    plan: &RunPlan,
    ts: &mut Trajectories,
    name: &str,
    at: TruthTime,
    m: &Maneuver,
) -> Result<(), String> {
    let t = ts.0.get_mut(name).ok_or("unknown platform")?;
    let mut f = t
        .flight()
        .ok_or("maneuver requires a moving platform")?
        .clone();
    let primitive = match *m {
        Maneuver::SpeedMps(v) if v > 0. && v <= 2000. => Primitive::Speed { speed_m_s: v },
        Maneuver::StraightPs(ps) if ps > 0 => Primitive::Straight {
            duration: TruthDuration::from_ps(ps),
        },
        Maneuver::Turn {
            heading_deg,
            bank_deg,
        } if (0.0..360.).contains(&heading_deg) && (0.01..=60.).contains(&bank_deg) => {
            Primitive::Turn {
                rate: TurnRate::Bank(bank_deg.to_radians()),
                direction: None,
                end: TurnEnd::Heading(heading_deg.to_radians()),
            }
        }
        _ => {
            return Err(
                "invalid maneuver speed, duration, heading or bank (0.01 to 60 degrees)".into(),
            );
        }
    };
    let heights = Heights {
        model: &plan.resolved.altitude,
        ground: plan.resolved.ground.ground(),
    };
    f.append(at, &[primitive], heights)
        .map_err(|e| e.to_string())?;
    if let Some(end) = t.span().end {
        f.extend_to(end, heights).map_err(|e| e.to_string())?;
    }
    *t = Arc::new(f);
    Ok(())
}

// Limit operator-supplied settings only. A disable must still work for a
// scenario emitter whose original peak power exceeds the live control range.
fn check_power(power: f64) -> Result<(), String> {
    if !(0.0..=1_000_000.).contains(&power) {
        return Err("expected power from 0 to 1000000 watts".into());
    }
    Ok(())
}

fn check_frequency(plan: &RunPlan, frequency: i64) -> Result<(), String> {
    if frequency <= 0 {
        return Err("expected positive frequency".into());
    }
    if plan
        .resolved
        .atmosphere
        .as_ref()
        .is_some_and(|a| a.ionosphere.is_some())
    {
        crate::atmosphere::check_carrier(frequency)?;
    }
    if let Some(r) = plan
        .resolved
        .propagation
        .as_ref()
        .and_then(|p| p.reflection.as_ref())
    {
        r.ground.at(frequency).map_err(|e| e.0)?;
    }
    Ok(())
}

impl<'p> Changes<'p> {
    pub fn prepare(
        plan: &'p RunPlan,
        cache: &Arc<crate::scene::ResponseCache>,
        mut entries: Vec<&Entry>,
        ingress: u64,
    ) -> Result<Self, String> {
        let r = &plan.resolved;
        let mut trajectories = r.trajectories.clone();
        let mut active: BTreeMap<String, Vec<Epoch>> = BTreeMap::new();
        let mut history = Vec::new();
        let mut reserved = BTreeSet::new();
        let mut command = None;
        for (i, &(index, _)) in plan.channels.iter().enumerate() {
            let e = &r.emitters[index];
            reserved.insert(e.entity_id);
            active.entry(e.name.clone()).or_default().push(Epoch {
                channel: i,
                platform: e.platform.clone(),
                path: plan.emitters[i].clone(),
                from: TruthTime::MIN,
                to: TruthTime::MAX,
                enabled: true,
            });
        }
        let mut next = plan.channels.len();
        entries.sort_by_key(|e| (e.ack.effective_ps, e.ack.ingress));
        for e in entries {
            let at = TruthTime::from_ps(e.ack.effective_ps);
            let action = &e.command.action;
            for &node in &r.relay_order {
                let relay = &r.emitters[node];
                let cfg = crate::relay::config(relay).ok_or("missing relay")?;
                let protected = match action {
                    Action::Maneuver { platform, .. } => {
                        *platform == relay.platform
                            || r.emitters
                                .iter()
                                .any(|p| p.platform == *platform && cfg.inputs.contains(&p.name))
                    }
                    Action::Enable { target }
                    | Action::Disable { target }
                    | Action::RemoveEntity { target }
                    | Action::Set { target, .. } => cfg.inputs.contains(target),
                    _ => false,
                };
                if protected {
                    return Err(format!(
                        "command changes a fixed input to relay {}",
                        relay.name
                    ));
                }
            }
            match action {
                Action::Start {} | Action::Stop {} => {}
                Action::Maneuver {
                    platform,
                    primitive,
                } => append(plan, &mut trajectories, platform, at, primitive)?,
                Action::AddEntity(source) | Action::Inject { source, .. } => {
                    if source.name.is_empty()
                        || source.name.len() > 128
                        || !reserved.insert(entity_id(&source.name))
                    {
                        return Err("missing or reused emitter name or entity id".into());
                    }
                    check_power(source.power_w)?;
                    check_frequency(plan, source.frequency_uhz)?;
                    let rate = match action {
                        Action::Inject { noise_rate_hz, .. } => *noise_rate_hz,
                        _ => None,
                    };
                    let path = SceneEmitter {
                        satellite: None,
                        trajectory: trajectories
                            .0
                            .get(&source.platform)
                            .ok_or("unknown source platform")?
                            .clone(),
                        mount: MountPlan::origin(),
                        carrier_uhz: source.frequency_uhz,
                        power_w: source.power_w,
                        waveform: waveform(plan, source, rate, at)?,
                    };
                    active.insert(
                        source.name.clone(),
                        vec![Epoch {
                            channel: next,
                            platform: source.platform.clone(),
                            path,
                            from: at,
                            to: TruthTime::MAX,
                            enabled: true,
                        }],
                    );
                    next += 1;
                }
                Action::Enable { target }
                | Action::Disable { target }
                | Action::RemoveEntity { target }
                | Action::Set { target, .. } => {
                    let mut paths = active
                        .remove(target)
                        .ok_or_else(|| format!("unknown or removed emitter {target:?}"))?;
                    let scheduled = paths[0].scheduled();
                    let change =
                        match action {
                            Action::Set { parameter, .. } => match parameter {
                                Parameter::Squawk(v) => {
                                    if !r.emitters.iter().any(|x| {
                                        x.name == *target && x.mode_ac_transponder.is_some()
                                    }) || v.len() != 4
                                        || !v.bytes().all(|b| matches!(b, b'0'..=b'7'))
                                    {
                                        return Err(
                                            "squawk requires a transponder and four octal digits"
                                                .into(),
                                        );
                                    }
                                    CommandAction::Squawk(
                                        u16::from_str_radix(v, 8).expect("validated octal"),
                                    )
                                }
                                Parameter::PowerW(w) => {
                                    check_power(*w)?;
                                    CommandAction::Power(w.to_bits())
                                }
                                Parameter::FrequencyUhz(f) => {
                                    check_frequency(plan, *f)?;
                                    CommandAction::Frequency(*f)
                                }
                            },
                            _ => CommandAction::SetEnabled(matches!(action, Action::Enable { .. })),
                        };
                    if scheduled && e.ack.ingress == ingress {
                        command = Some(Command {
                            target: EntityId(entity_id(target)),
                            action: if matches!(action, Action::RemoveEntity { .. }) {
                                CommandAction::Retire
                            } else {
                                change
                            },
                        })
                    }
                    for (k, p) in paths.iter_mut().enumerate() {
                        if matches!(change, CommandAction::Squawk(_))
                            || scheduled && matches!(change, CommandAction::SetEnabled(_))
                        {
                            continue;
                        }
                        if p.enabled && p.from < at {
                            history.push(Epoch {
                                to: at,
                                ..p.clone()
                            });
                        }
                        p.from = at;
                        match change {
                            CommandAction::Power(bits) if k == 0 => {
                                p.path.power_w = f64::from_bits(bits)
                            }
                            CommandAction::Frequency(f) => p.path.carrier_uhz = f,
                            CommandAction::SetEnabled(on) => p.enabled = on,
                            _ => {}
                        }
                        if scheduled {
                            let re = &r.emitters[plan.channels[p.channel].0];
                            if let Some(x) = &re.ssr_interrogator {
                                x.config(p.path.carrier_uhz, p.path.power_w).check()?;
                            }
                            if let Some(x) = &re.mode_ac_transponder {
                                x.config(p.path.carrier_uhz, p.path.power_w, vec![])
                                    .map_err(|e| e.to_string())?
                                    .check()?;
                            }
                        }
                    }
                    if matches!(action, Action::RemoveEntity { .. }) {
                        if scheduled {
                            history.extend(paths.into_iter().map(|p| Epoch { to: at, ..p }));
                        }
                    } else {
                        active.insert(target.clone(), paths);
                    }
                }
            }
        }
        history.extend(active.into_values().flatten().filter(|p| p.enabled));
        // [MAX, MAX) has no finite split points. Never give an empty epoch
        // to the fitter (or prepare resources for it), even for a new source.
        history.retain(|p| p.from < p.to);
        history.sort_by_key(|p| (p.channel, p.from));
        for p in &mut history {
            p.path.trajectory = trajectories.0[&p.platform].clone();
        }
        let mut links = LinkModel::new();
        links.set_altitude(r.altitude.clone());
        if let Some(a) = &r.atmosphere {
            links.set_atmosphere(Arc::clone(&a.model));
        }
        if let Some(p) = &r.propagation {
            links.set_propagation(
                p,
                r.ground.terrain().cloned(),
                crate::geometry::TERRAIN_UPDATE_PS,
            )?;
        }
        for (i, &(index, _)) in plan.channels.iter().enumerate() {
            let e = &r.emitters[index];
            if e.is_scheduled() {
                links
                    .add(
                        plan.channel_name(i),
                        trajectories.0[&e.platform].clone(),
                        plan.emitters[i].mount.clone(),
                    )
                    .map_err(|e| e.to_string())?;
            }
        }
        let mut builders = Vec::new();
        for s in &plan.streams {
            let res = &s.resolved;
            let mut scene = s.scene.clone();
            scene.receiver = trajectories.0[&res.platform].clone();
            links
                .add(
                    &res.id,
                    scene.receiver.clone(),
                    scene.receiver_mount.clone(),
                )
                .map_err(|e| e.to_string())?;
            if res.sinks.is_empty() {
                builders.push(None);
                continue;
            }
            scene.emitters = history.iter().map(|p| p.path.clone()).collect();
            let blocks = BlockSpec::new(res.block_len).map_err(|e| e.to_string())?;
            let mut builder =
                SceneBuilder::cached(scene, &s.target, &s.clock, blocks, Arc::clone(cache))
                    .map_err(|e| e.to_string())?
                    .with_sample_limit(res.sample_count);
            if let Some(p) = &r.propagation {
                builder = builder
                    .with_propagation(p.clone(), r.ground.terrain().cloned())
                    .map_err(|e| e.to_string())?;
            }
            if let Some(a) = &r.atmosphere {
                builder = builder.with_atmosphere(Arc::clone(&a.model));
            }
            // All epochs of a channel share mounts, trajectories and pulse shapes.
            // Its initial Doppler fit and table keys are independent of power.
            let mut warmed = BTreeSet::new();
            for (i, p) in history.iter().enumerate() {
                builder.set_epoch(i, p.channel, p.from, p.to);
                if p.scheduled() && warmed.insert((p.channel, p.path.carrier_uhz)) {
                    let e = &r.emitters[plan.channels[p.channel].0];
                    if let Some(edges) = super::edge_shapes(e) {
                        builder.prepare_edges(i, edges).map_err(|e| e.to_string())?;
                    }
                }
                if p.channel >= plan.channels.len() {
                    let at = iqsim_core::AcqInstant::from_truth_time(p.from);
                    builder
                        .path_geometry(i)
                        .unwrap()
                        .at(at)
                        .map_err(|e| e.to_string())?;
                }
            }
            builders.push(Some(Arc::new(builder)));
        }
        Ok(Self {
            builders,
            trajectories,
            links,
            command,
        })
    }
}

#[test]
fn injected_peak_covers_the_smallest_radius_uniform() {
    let radius = (65. * core::f64::consts::LN_2).sqrt();
    assert!(NOISE_PEAK >= radius * (1. + 1e-6));
}

#[test]
fn ionosphere_limits_live_retunes() {
    use iqsim_geo::atmosphere::ionosphere::MIN_CARRIER_UHZ;
    let base = include_str!("../../../../examples/minimal.toml");
    let source =
        format!("{base}\n[atmosphere.ionosphere]\nklobuchar={{alpha=[0,0,0,0],beta=[0,0,0,0]}}");
    let s = iqsim_scenario::parse(&source).unwrap();
    let plan = RunPlan::new(crate::resolve(&s, std::path::Path::new(".")).unwrap()).unwrap();
    assert!(
        check_frequency(&plan, MIN_CARRIER_UHZ - 1)
            .unwrap_err()
            .contains("100 MHz")
    );
    assert!(check_frequency(&plan, MIN_CARRIER_UHZ).is_ok());
}
