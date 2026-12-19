//! The SSR Mode A/C interrogator and transponder (contracts §17).
//!
//! Both are [`Behavior`]s on the prompt 11 engine. Pulse layouts and timing constants
//! come from [`iqsim_waveform::mode_ac`], which cites ICAO Annex 10 Volume IV for each.
//!
//! - [`SsrInterrogator`]: on each tick it radiates P1 and P3 on its sum antenna
//!   (channel 0) and P2 on its control antenna (channel 1) as two emissions with the
//!   same emission time; the mode follows the interlace pattern. The scan is part of
//!   the antennas (the runtime gives both channels the same rotating mount), so the
//!   P1/P2 ratio a transponder sees comes from the two patterns at the emission
//!   instant. The next tick is one PRI later: the nominal PRI, plus the stagger entry
//!   for this tick, plus a uniform jitter drawn from Philox.
//! - [`ModeAcTransponder`]: decides at link-budget level, never from IQ. The sum
//!   emission's reception gives P1, P3 and the mode (from the P1 → P3 spacing); the
//!   control emission's gives P2. Each pulse's power and arrival come from its own
//!   link query at its own emission instant (a scanning beam changes between P1 and
//!   P3). Side-lobe suppression is decided at P2's arrival, the reply 1 ps after P3's
//!   (so a suppression starting exactly at P3 counts); a reply goes out after the
//!   reply delay plus jitter. Dead time follows each radiated reply, and suppression
//!   windows follow each suppressing P1–P2 pair.

use std::collections::BTreeMap;

use iqsim_core::{PhiloxStream, TruthDuration, TruthTime};
use iqsim_geo::GillhamCode;
use iqsim_waveform::mode_ac::{self as std_ac, Edges, LinearPulse, Mode, ReplyBits};

use crate::emission::{EmissionSpec, EmittedPulse};
use crate::engine::{Behavior, Ctx};
use crate::event::{CommandAction, EntityId, EventKind};
use crate::link::LinkRequest;
use crate::truth::StateValue;

/// The sum-pattern channel (P1, P3; a transponder's only antenna).
pub const SUM_CHANNEL: u16 = 0;
/// The control-pattern channel (P2).
pub const CONTROL_CHANNEL: u16 = 1;

/// Philox stream instance of the interrogator's PRI jitter (counter: tick number).
pub const STREAM_PRI_JITTER: u16 = 0;
/// Philox stream instance of the transponder's reply jitter (counter: replies
/// decided).
pub const STREAM_REPLY_JITTER: u16 = 0;
/// Philox stream instance of the transponder's side-lobe-suppression draws in the
/// 0–9 dB band (counter: draws made).
pub const STREAM_SLS: u16 = 1;
/// Philox stream instance of a transponder's per-unit carrier offset (drawn once, at
/// resolution, counter 0).
pub const STREAM_CARRIER_OFFSET: u16 = 2;

/// A uniform integer in `[-peak, peak]` from the 64 bits of `stream` at `counter`
/// (multiply-shift; the bias is below 2⁻⁴⁰ for any peak under 2²⁴ ps·10⁶).
pub fn uniform_symmetric(stream: PhiloxStream, counter: u64, peak: i64) -> i64 {
    if peak <= 0 {
        return 0;
    }
    let [a, b, _, _] = stream.block(counter, 0);
    let x = u128::from(u64::from(a) | (u64::from(b) << 32));
    let range = 2 * peak as u128 + 1;
    ((x * range) >> 64) as i64 - peak
}

/// A uniform value in `[0, 1)` (53 bits) from `stream` at `counter`.
pub fn uniform_unit(stream: PhiloxStream, counter: u64) -> f64 {
    let [a, b, _, _] = stream.block(counter, 0);
    let x = u64::from(a) | (u64::from(b) << 32);
    (x >> 11) as f64 * (1.0 / 9_007_199_254_740_992.0)
}

fn emitted(p: &LinearPulse) -> EmittedPulse {
    EmittedPulse {
        start_ps: p.start_ps,
        rise_ps: p.rise_ps,
        fall_start_ps: p.fall_start_ps,
        fall_ps: p.fall_ps,
        amplitude: p.amplitude,
    }
}

fn linear(p: &EmittedPulse) -> LinearPulse {
    LinearPulse {
        start_ps: p.start_ps,
        rise_ps: p.rise_ps,
        fall_start_ps: p.fall_start_ps,
        fall_ps: p.fall_ps,
        amplitude: p.amplitude,
    }
}

/// The half-amplitude point of `p`'s leading edge, `origin` + offset, rounded down to
/// a picosecond.
fn lead_half(origin: TruthTime, p: &EmittedPulse) -> Result<TruthTime, String> {
    origin
        .checked_add(TruthDuration::from_ps(
            linear(p).lead_half_x2().div_euclid(2),
        ))
        .map_err(|e| e.to_string())
}

// ------------------------------------------------------------------- interrogator

/// The longest PRI an interrogator accepts, ps (10 s, a PRF of 0.1 Hz).
pub const MAX_PRI_PS: i64 = 10_000_000_000_000;

/// An SSR interrogator's configuration.
#[derive(Clone, Debug, PartialEq)]
pub struct InterrogatorConfig {
    /// Carrier, µHz (1030 MHz nominal).
    pub carrier_uhz: i64,
    /// P1/P3 peak power at the sum antenna input, W.
    pub power_w: f64,
    /// P2 peak power at the control antenna input, W (0: no P2 is radiated).
    pub control_power_w: f64,
    /// Nominal pulse repetition interval.
    pub pri: TruthDuration,
    /// Offsets added to the PRI in turn, tick by tick (empty: none).
    pub stagger: Vec<TruthDuration>,
    /// Peak PRI jitter: each interval also gets a uniform offset in `[−jitter,
    /// +jitter]`, whole picoseconds.
    pub jitter: TruthDuration,
    /// Modes in turn, tick by tick (at least one).
    pub interlace: Vec<Mode>,
    /// Pulse edges.
    pub edges: Edges,
}

impl InterrogatorConfig {
    /// The shortest interval this configuration can produce, ps.
    pub fn min_interval_ps(&self) -> i64 {
        let low = self
            .stagger
            .iter()
            .map(|s| s.as_ps())
            .min()
            .unwrap_or(0)
            .min(0);
        self.pri.as_ps() + low - self.jitter.as_ps()
    }

    /// Checks the configuration: carrier and powers valid, a non-empty interlace,
    /// edges that fit a 0.8 µs pulse, and every interval at least one interrogation
    /// long (so interrogations never overlap).
    pub fn check(&self) -> Result<(), String> {
        if self.carrier_uhz <= 0
            || !(self.power_w.is_finite() && self.power_w >= 0.0)
            || !(self.control_power_w.is_finite() && self.control_power_w >= 0.0)
        {
            return Err("the carrier must be positive and powers finite, not negative".into());
        }
        if self.interlace.is_empty() {
            return Err("the interlace pattern needs at least one mode".into());
        }
        let f = self.carrier_uhz as f64 * 1e-6;
        if (f - std_ac::INTERROGATION_CARRIER_HZ).abs() > std_ac::INTERROGATION_CARRIER_TOLERANCE_HZ
        {
            return Err("the carrier must be 1030 ± 0.2 MHz".into());
        }
        if self.jitter.as_ps() < 0 {
            return Err("the PRI jitter cannot be negative".into());
        }
        // Bounded offsets keep every interval within 30 s: no overflow anywhere.
        let pri = self.pri.as_ps();
        if !(1..=MAX_PRI_PS).contains(&pri)
            || self.jitter.as_ps() > pri
            || self
                .stagger
                .iter()
                .any(|s| s.as_ps().unsigned_abs() > pri as u64)
        {
            return Err(
                "the PRI must be at most 10 s, and each stagger and the jitter within ±PRI".into(),
            );
        }
        self.edges.check(std_ac::INTERROGATION_PULSE_PS)?;
        let min = self
            .pri
            .as_ps()
            .checked_add(
                self.stagger
                    .iter()
                    .map(|s| s.as_ps())
                    .min()
                    .unwrap_or(0)
                    .min(0),
            )
            .and_then(|t| t.checked_sub(self.jitter.as_ps()));
        if min.is_none_or(|m| m < std_ac::MAX_INTERROGATION_SPAN_PS) {
            return Err(format!(
                "the shortest PRI (nominal + most negative stagger − jitter) must be at least {} µs",
                std_ac::MAX_INTERROGATION_SPAN_PS / 1_000_000
            ));
        }
        Ok(())
    }
}

/// The SSR Mode A/C interrogator (module docs).
#[derive(Clone, Debug, PartialEq)]
pub struct SsrInterrogator {
    config: InterrogatorConfig,
    /// Whether it transmits (ticks continue while disabled, on the same schedule).
    pub enabled: bool,
    /// Ticks so far (the stagger, interlace and jitter index).
    pub ticks: u64,
    /// Mode A interrogations radiated.
    pub mode_a: u64,
    /// Mode C interrogations radiated.
    pub mode_c: u64,
    /// The last interval scheduled, ps.
    pub last_interval_ps: i64,
}

impl SsrInterrogator {
    /// An enabled interrogator.
    pub fn new(config: InterrogatorConfig) -> Result<Self, String> {
        config.check()?;
        Ok(Self {
            config,
            enabled: true,
            ticks: 0,
            mode_a: 0,
            mode_c: 0,
            last_interval_ps: 0,
        })
    }

    /// The configuration.
    pub fn config(&self) -> &InterrogatorConfig {
        &self.config
    }

    /// The mode of tick `k`.
    pub fn mode_of(&self, k: u64) -> Mode {
        let n = self.config.interlace.len() as u64;
        self.config.interlace[(k % n) as usize]
    }

    /// The interval after tick `k`, ps: PRI + stagger[k mod n] + jitter(k).
    pub fn interval_ps(&self, stream: PhiloxStream, k: u64) -> i64 {
        let c = &self.config;
        let stagger = if c.stagger.is_empty() {
            0
        } else {
            c.stagger[(k % c.stagger.len() as u64) as usize].as_ps()
        };
        c.pri.as_ps() + stagger + uniform_symmetric(stream, k, c.jitter.as_ps())
    }

    /// The two emissions of one interrogation: (sum: P1, P3; control: P2).
    pub fn emissions(&self, mode: Mode) -> Result<(EmissionSpec, EmissionSpec), String> {
        let c = &self.config;
        let sum = std_ac::interrogation_sum(mode, c.edges)?;
        let p2 = std_ac::interrogation_control(c.edges)?;
        Ok((
            EmissionSpec {
                carrier_uhz: c.carrier_uhz,
                power_w: c.power_w,
                pulses: sum.iter().map(emitted).collect(),
            },
            EmissionSpec {
                carrier_uhz: c.carrier_uhz,
                power_w: c.control_power_w,
                pulses: vec![emitted(&p2)],
            },
        ))
    }
}

impl Behavior for SsrInterrogator {
    fn kind(&self) -> &'static str {
        "ssr_interrogator"
    }

    fn handle(&mut self, ctx: &mut Ctx<'_>, event: &EventKind) -> Result<(), String> {
        match event {
            EventKind::Start | EventKind::Timer { .. } => {
                let k = self.ticks;
                let mode = self.mode_of(k);
                if self.enabled {
                    let (sum, control) = self.emissions(mode)?;
                    ctx.emit_on(SUM_CHANNEL, sum);
                    if self.config.control_power_w > 0.0 {
                        ctx.emit_on(CONTROL_CHANNEL, control);
                    }
                    match mode {
                        Mode::A => self.mode_a += 1,
                        Mode::C => self.mode_c += 1,
                    }
                }
                let interval = self.interval_ps(ctx.philox(STREAM_PRI_JITTER), k);
                self.ticks += 1;
                self.last_interval_ps = interval;
                ctx.schedule_after(TruthDuration::from_ps(interval), 0)
            }
            EventKind::Command { action, .. } => {
                match *action {
                    CommandAction::SetEnabled(on) => self.enabled = on,
                    CommandAction::Retire => self.enabled = false,
                    CommandAction::Power(bits) => self.config.power_w = f64::from_bits(bits),
                    CommandAction::Frequency(uhz) => self.config.carrier_uhz = uhz,
                    CommandAction::Squawk(_) => return Err("squawk requires a transponder".into()),
                }
                Ok(())
            }
            EventKind::Reception(_) => Ok(()),
        }
    }

    fn state(&self) -> Vec<(&'static str, StateValue)> {
        vec![
            ("enabled", StateValue::Bool(self.enabled)),
            ("ticks", StateValue::UInt(self.ticks)),
            ("mode_a", StateValue::UInt(self.mode_a)),
            ("mode_c", StateValue::UInt(self.mode_c)),
            ("last_interval_ps", StateValue::Int(self.last_interval_ps)),
        ]
    }
}

// -------------------------------------------------------------------- transponder

/// A Mode A/C transponder's configuration.
#[derive(Clone, Debug, PartialEq)]
pub struct TransponderConfig {
    /// Reply carrier, µHz (1090 MHz plus this unit's offset).
    pub carrier_uhz: i64,
    /// Reply peak power at the antenna input, W.
    pub power_w: f64,
    /// The interrogators it answers.
    pub interrogators: Vec<EntityId>,
    /// Mode A identity code, `0o0000..=0o7777`.
    pub squawk: u16,
    /// Whether Mode C replies carry the altitude (otherwise framing pulses only).
    pub altitude_reporting: bool,
    /// Minimum triggering level at the antenna, W: P1 and P3 must reach it.
    pub mtl_w: f64,
    /// Reply delay from P3 to F1 (half-amplitude leading edges).
    pub reply_delay: TruthDuration,
    /// Peak reply jitter: each reply gets a uniform offset in `[−jitter, +jitter]`.
    pub reply_jitter: TruthDuration,
    /// Dead time after the end of each reply.
    pub dead_time: TruthDuration,
    /// Suppression after a suppressing P1–P2 pair, from P2.
    pub suppression: TruthDuration,
    /// SPI windows `[start, end)`: Mode A replies made inside one carry SPI.
    pub ident: Vec<(TruthTime, TruthTime)>,
    /// Pulse edges.
    pub edges: Edges,
}

impl TransponderConfig {
    /// Checks the configuration.
    pub fn check(&self) -> Result<(), String> {
        if self.carrier_uhz <= 0 || !(self.power_w.is_finite() && self.power_w >= 0.0) {
            return Err("the carrier must be positive and the power finite, not negative".into());
        }
        if self.squawk > 0o7777 {
            return Err("the squawk must be four octal digits".into());
        }
        let f = self.carrier_uhz as f64 * 1e-6;
        if (f - std_ac::REPLY_CARRIER_HZ).abs() > std_ac::REPLY_CARRIER_TOLERANCE_HZ {
            return Err("the carrier must be 1090 ± 3 MHz".into());
        }
        if !(self.mtl_w.is_finite() && self.mtl_w > 0.0) {
            return Err("the minimum triggering level must be positive".into());
        }
        if self.reply_jitter.as_ps() < 0
            || self.dead_time.as_ps() < 0
            || self.suppression.as_ps() < 0
        {
            return Err("jitter, dead time and suppression cannot be negative".into());
        }
        // Every reply delay, jitter included, within 3 ± 0.5 µs (which also puts F1's
        // rise start well after P3's half-amplitude point).
        let (d, j) = (self.reply_delay.as_ps(), self.reply_jitter.as_ps());
        if d - j < std_ac::REPLY_DELAY_PS - std_ac::REPLY_DELAY_TOLERANCE_PS
            || d + j > std_ac::REPLY_DELAY_PS + std_ac::REPLY_DELAY_TOLERANCE_PS
        {
            return Err("the reply delay ± jitter must stay within 3 ± 0.5 µs".into());
        }
        if self.ident.iter().any(|(a, b)| b < a) {
            return Err("an ident window ends before it starts".into());
        }
        self.edges.check(std_ac::REPLY_PULSE_PS)?;
        Ok(())
    }
}

/// An interrogation being received (from its P1 to its P3).
#[derive(Clone, Debug, PartialEq)]
struct Pending {
    source: EntityId,
    emission_time: TruthTime,
    mode: Option<Mode>,
    p1_w: f64,
    p3_w: f64,
    /// 0 until the control emission arrives (no P2: no suppression).
    p2_w: f64,
    /// Half-amplitude leading edge of P1 and P3 at the antenna (rounded down).
    t_p1: TruthTime,
    t_p3: TruthTime,
    /// Twice P3's exact half-amplitude arrival, ps (its rise-start arrival plus half
    /// its rise), for the reply time without double rounding.
    t_p3_x2: i128,
    /// Suppressed by its own P2.
    sls: bool,
}

/// A reply decided at P3, to be radiated by its timer.
#[derive(Clone, Debug, PartialEq)]
struct PlannedReply {
    mode: Mode,
    spec: EmissionSpec,
    /// The Mode C altitude it reports, ft (`None`: Mode A, or framing only).
    altitude_ft: Option<i32>,
    /// A Mode C reply without altitude.
    no_altitude: bool,
}

const TAG_SLS: u64 = 0;
const TAG_DECIDE: u64 = 1;
const TAG_REPLY: u64 = 2;

/// Counters of what happened to the interrogations a transponder heard.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TransponderCounts {
    /// Sum-channel interrogations heard (above MTL or not).
    pub heard: u64,
    /// P1 or P3 below MTL.
    pub below_mtl: u64,
    /// P1 → P3 spacing is neither Mode A nor Mode C.
    pub unknown_mode: u64,
    /// Suppressed by their own P2 (side-lobe suppression).
    pub sls_suppressed: u64,
    /// Arrived inside another pair's suppression window.
    pub suppressed: u64,
    /// Arrived inside the dead time after a reply.
    pub dead_time: u64,
    /// Not answered because the transponder was disabled.
    pub disabled: u64,
    /// Mode A replies made.
    pub replies_a: u64,
    /// Mode C replies made.
    pub replies_c: u64,
    /// Mode C replies without altitude (reporting off or out of Gillham range).
    pub no_altitude: u64,
    /// Side-lobe-suppression draws made (the 0–9 dB band).
    pub sls_draws: u64,
}

/// The Mode A/C transponder (module docs).
#[derive(Clone, Debug, PartialEq)]
pub struct ModeAcTransponder {
    config: TransponderConfig,
    /// Whether it replies.
    pub enabled: bool,
    /// What happened so far.
    pub counts: TransponderCounts,
    /// Replies decided (the jitter counter).
    decided: u64,
    next_pending: u64,
    pending: BTreeMap<u64, Pending>,
    planned: BTreeMap<u64, PlannedReply>,
    /// Suppression windows `[P2 arrival, + suppression)` (recent ones only).
    windows: Vec<(TruthTime, TruthTime)>,
    /// Committed to the planned reply until its end (cleared if it is cancelled).
    busy_until: TruthTime,
    /// Dead until this (end of the last radiated reply plus the dead time).
    dead_until: TruthTime,
    /// The last Mode C altitude reported, ft (`None` before any).
    last_altitude_ft: Option<i32>,
}

impl ModeAcTransponder {
    /// An enabled transponder.
    pub fn new(config: TransponderConfig) -> Result<Self, String> {
        config.check()?;
        Ok(Self {
            config,
            enabled: true,
            counts: TransponderCounts::default(),
            decided: 0,
            next_pending: 0,
            pending: BTreeMap::new(),
            planned: BTreeMap::new(),
            windows: Vec::new(),
            busy_until: TruthTime::MIN,
            dead_until: TruthTime::MIN,
            last_altitude_ft: None,
        })
    }

    /// The configuration.
    pub fn config(&self) -> &TransponderConfig {
        &self.config
    }

    fn spi_at(&self, t: TruthTime) -> bool {
        self.config.ident.iter().any(|&(a, b)| a <= t && t < b)
    }

    /// The reply for `mode` at `t` (the Mode C altitude comes from `ctx`).
    fn reply(&self, ctx: &Ctx<'_>, mode: Mode, t: TruthTime) -> Result<PlannedReply, String> {
        let (bits, spi, altitude_ft) = match mode {
            Mode::A => (
                ReplyBits::from_squawk(self.config.squawk).ok_or("invalid squawk")?,
                self.spi_at(t),
                None,
            ),
            Mode::C => {
                let code = if self.config.altitude_reporting {
                    GillhamCode::encode_pressure_altitude_ft(ctx.pressure_altitude_ft()?).ok()
                } else {
                    None
                };
                match code {
                    Some(c) => {
                        let g = c.bits();
                        (
                            ReplyBits {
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
                            },
                            false,
                            Some(c.altitude_ft()),
                        )
                    }
                    // No altitude: framing pulses only (Annex 10 Vol IV 3.1.1.6,
                    // absence of altitude information).
                    None => (ReplyBits::default(), false, None),
                }
            }
        };
        let pulses = std_ac::reply(bits, spi, self.config.edges)?;
        Ok(PlannedReply {
            mode,
            spec: EmissionSpec {
                carrier_uhz: self.config.carrier_uhz,
                power_w: self.config.power_w,
                pulses: pulses.iter().map(emitted).collect(),
            },
            altitude_ft,
            no_altitude: mode == Mode::C && altitude_ft.is_none(),
        })
    }

    /// Pulse `p` of `e` at this transponder: the arrival of its rise start and its
    /// received peak power, from a link query at the pulse's own emission instant.
    fn pulse_at(
        ctx: &Ctx<'_>,
        e: &crate::emission::Emission,
        p: &EmittedPulse,
    ) -> Result<(TruthTime, f64), String> {
        let rx = ctx.antenna().ok_or("a transponder needs an antenna")?;
        let emit_time = e
            .time
            .checked_add(TruthDuration::from_ps(p.start_ps))
            .map_err(|e| e.to_string())?;
        let link = ctx.link(&LinkRequest {
            tx: e.antenna,
            rx,
            emit_time,
            carrier_uhz: e.carrier_uhz,
            power_w: e.power_w,
        })?;
        let a = f64::from(p.amplitude);
        Ok((link.arrival, link.received_power_w * a * a))
    }

    fn on_sum(&mut self, ctx: &mut Ctx<'_>, r: &crate::event::Reception) -> Result<(), String> {
        let e = &r.emission;
        let [p1, p3] = match e.pulses.as_slice() {
            [a, b] => [a, b],
            _ => return Ok(()), // Not a P1–P3 pair.
        };
        self.counts.heard += 1;
        let spacing = (linear(p3).lead_half_x2() - linear(p1).lead_half_x2()).div_euclid(2);
        let (a1, p1_w) = Self::pulse_at(ctx, e, p1)?;
        let (a3, p3_w) = Self::pulse_at(ctx, e, p3)?;
        let id = self.next_pending;
        self.next_pending += 1;
        let t_p3 = lead_half(a3, &EmittedPulse { start_ps: 0, ..*p3 })?;
        self.pending.insert(
            id,
            Pending {
                source: e.emitter,
                emission_time: e.time,
                mode: Mode::from_spacing(spacing),
                p1_w,
                p3_w,
                p2_w: 0.0,
                t_p1: lead_half(a1, &EmittedPulse { start_ps: 0, ..*p1 })?,
                t_p3,
                t_p3_x2: 2 * i128::from(a3.as_ps()) + i128::from(p3.rise_ps),
                sls: false,
            },
        );
        // 1 ps after P3: every suppression starting at or before P3 is in by then.
        let decide = t_p3
            .checked_add(TruthDuration::from_ps(1))
            .map_err(|e| e.to_string())?;
        ctx.schedule(decide.max(ctx.now()), id * 4 + TAG_DECIDE)
    }

    fn on_control(&mut self, ctx: &mut Ctx<'_>, r: &crate::event::Reception) -> Result<(), String> {
        let e = &r.emission;
        let Some(p2) = e.pulses.first() else {
            return Ok(());
        };
        // Its interrogation's sum emission (same emitter and emission time) was
        // delivered first: it was emitted first, from the same phase centre.
        let Some(&id) = self
            .pending
            .iter()
            .find(|(_, p)| p.source == e.emitter && p.emission_time == e.time)
            .map(|(id, _)| id)
        else {
            return Ok(());
        };
        let (a2, p2_w) = Self::pulse_at(ctx, e, p2)?;
        let t_p2 = lead_half(a2, &EmittedPulse { start_ps: 0, ..*p2 })?;
        if let Some(p) = self.pending.get_mut(&id) {
            p.p2_w = p2_w;
        }
        ctx.schedule(t_p2.max(ctx.now()), id * 4 + TAG_SLS)
    }

    /// At P2: side-lobe suppression (Annex 10 Vol IV 3.1.1.7, side-lobe suppression
    /// characteristics). P2 ≥ P1 suppresses; P1 ≥ P2 + 9 dB never does; in between,
    /// the reply probability rises linearly in dB from 0 to 1 (a Philox draw).
    fn sls(&mut self, ctx: &mut Ctx<'_>, id: u64) -> Result<(), String> {
        let Some(p) = self.pending.get(&id) else {
            return Ok(());
        };
        if p.p1_w < self.config.mtl_w || p.p2_w <= 0.0 {
            return Ok(());
        }
        let margin_db = 10.0 * libm::log10(p.p1_w / p.p2_w);
        let suppress = if margin_db <= 0.0 {
            true
        } else if margin_db >= std_ac::SLS_REPLY_MARGIN_DB {
            false
        } else {
            let u = uniform_unit(ctx.philox(STREAM_SLS), self.counts.sls_draws);
            self.counts.sls_draws += 1;
            u >= margin_db / std_ac::SLS_REPLY_MARGIN_DB
        };
        if suppress {
            let now = ctx.now();
            let until = now
                .checked_add(self.config.suppression)
                .map_err(|e| e.to_string())?;
            // Windows that ended over 1 ms ago cannot overlap any interrogation still
            // pending (P1 → decision is under 22 µs).
            let horizon = now.as_ps().saturating_sub(1_000_000_000);
            self.windows.retain(|&(_, end)| end.as_ps() > horizon);
            self.windows.push((now, until));
            if let Some(p) = self.pending.get_mut(&id) {
                p.sls = true;
            }
        }
        Ok(())
    }

    /// Just after P3: decide whether to reply, and plan the reply.
    fn decide(&mut self, ctx: &mut Ctx<'_>, id: u64) -> Result<(), String> {
        let Some(p) = self.pending.remove(&id) else {
            return Ok(());
        };
        let c = &self.config;
        if p.p1_w < c.mtl_w || p.p3_w < c.mtl_w {
            self.counts.below_mtl += 1;
            return Ok(());
        }
        let Some(mode) = p.mode else {
            self.counts.unknown_mode += 1;
            return Ok(());
        };
        if p.sls {
            self.counts.sls_suppressed += 1;
            return Ok(());
        }
        // A reply in progress, its dead time, or a suppression window overlapping
        // P1 → P3 (started at or before P3, ending after P1) blocks the pair.
        if self.busy_until > p.t_p1 || self.dead_until > p.t_p1 {
            self.counts.dead_time += 1;
            return Ok(());
        }
        if self
            .windows
            .iter()
            .any(|&(from, until)| from <= p.t_p3 && until > p.t_p1)
        {
            self.counts.suppressed += 1;
            return Ok(());
        }
        if !self.enabled {
            self.counts.disabled += 1;
            return Ok(());
        }
        let jitter = uniform_symmetric(
            ctx.philox(STREAM_REPLY_JITTER),
            self.decided,
            c.reply_jitter.as_ps(),
        );
        self.decided += 1;
        // F1's half-amplitude point at P3's + delay + jitter, both exact in half
        // picoseconds; F1's rise starts half its rise earlier (rounded down once).
        let start_x2 = p.t_p3_x2 + 2 * i128::from(c.reply_delay.as_ps() + jitter)
            - i128::from(c.edges.rise_ps);
        let t_reply = i64::try_from(start_x2.div_euclid(2))
            .map(TruthTime::from_ps)
            .map_err(|_| "reply time out of range".to_owned())?;
        let planned = self.reply(ctx, mode, t_reply)?;
        let end = planned
            .spec
            .pulses
            .iter()
            .map(|q| q.fall_start_ps + q.fall_ps)
            .max()
            .unwrap_or(0);
        self.busy_until = t_reply
            .checked_add(TruthDuration::from_ps(end))
            .map_err(|e| e.to_string())?;
        self.planned.insert(id, planned);
        ctx.schedule(t_reply, id * 4 + TAG_REPLY)
    }

    fn radiate(&mut self, ctx: &mut Ctx<'_>, id: u64) -> Result<(), String> {
        let Some(mut r) = self.planned.remove(&id) else {
            return Ok(());
        };
        if !self.enabled {
            // Cancelled: nothing radiated, so no dead time follows.
            self.counts.disabled += 1;
            self.busy_until = TruthTime::MIN;
            return Ok(());
        }
        // Timers are plans. RF parameters and Mode A code are settled at emission.
        r.spec.power_w = self.config.power_w;
        r.spec.carrier_uhz = self.config.carrier_uhz;
        if r.mode == Mode::A {
            r.spec = self.reply(ctx, Mode::A, ctx.now())?.spec;
        }
        let end = r
            .spec
            .pulses
            .iter()
            .map(|q| q.fall_start_ps + q.fall_ps)
            .max()
            .unwrap_or(0);
        self.dead_until = ctx
            .now()
            .checked_add(TruthDuration::from_ps(end))
            .and_then(|t| t.checked_add(self.config.dead_time))
            .map_err(|e| e.to_string())?;
        match r.mode {
            Mode::A => self.counts.replies_a += 1,
            Mode::C => self.counts.replies_c += 1,
        }
        if r.no_altitude {
            self.counts.no_altitude += 1;
        }
        if r.altitude_ft.is_some() {
            self.last_altitude_ft = r.altitude_ft;
        }
        ctx.emit_on(SUM_CHANNEL, r.spec);
        Ok(())
    }
}

impl Behavior for ModeAcTransponder {
    fn kind(&self) -> &'static str {
        "mode_ac_transponder"
    }

    fn handle(&mut self, ctx: &mut Ctx<'_>, event: &EventKind) -> Result<(), String> {
        match event {
            EventKind::Reception(r) => {
                if !self.config.interrogators.contains(&r.emission.emitter) {
                    return Ok(());
                }
                match r.emission.channel {
                    SUM_CHANNEL => self.on_sum(ctx, r),
                    CONTROL_CHANNEL => self.on_control(ctx, r),
                    _ => Ok(()),
                }
            }
            EventKind::Timer { tag } => {
                let id = tag / 4;
                match tag % 4 {
                    TAG_SLS => self.sls(ctx, id),
                    TAG_DECIDE => self.decide(ctx, id),
                    TAG_REPLY => self.radiate(ctx, id),
                    _ => Ok(()),
                }
            }
            EventKind::Command { action, .. } => {
                match *action {
                    CommandAction::SetEnabled(on) => self.enabled = on,
                    CommandAction::Retire => self.enabled = false,
                    CommandAction::Power(bits) => self.config.power_w = f64::from_bits(bits),
                    CommandAction::Frequency(uhz) => self.config.carrier_uhz = uhz,
                    CommandAction::Squawk(code) => self.config.squawk = code,
                }
                Ok(())
            }
            EventKind::Start => Ok(()),
        }
    }

    fn state(&self) -> Vec<(&'static str, StateValue)> {
        let c = &self.counts;
        let squawk = format!("{:04o}", self.config.squawk);
        vec![
            ("enabled", StateValue::Bool(self.enabled)),
            ("squawk", StateValue::UInt(squawk.parse().unwrap_or(0))),
            ("heard", StateValue::UInt(c.heard)),
            ("below_mtl", StateValue::UInt(c.below_mtl)),
            ("unknown_mode", StateValue::UInt(c.unknown_mode)),
            ("sls_suppressed", StateValue::UInt(c.sls_suppressed)),
            ("suppressed", StateValue::UInt(c.suppressed)),
            ("dead_time", StateValue::UInt(c.dead_time)),
            ("disabled", StateValue::UInt(c.disabled)),
            ("replies_a", StateValue::UInt(c.replies_a)),
            ("replies_c", StateValue::UInt(c.replies_c)),
            ("no_altitude", StateValue::UInt(c.no_altitude)),
            ("sls_draws", StateValue::UInt(c.sls_draws)),
            (
                "altitude_reported",
                StateValue::Bool(self.last_altitude_ft.is_some()),
            ),
            (
                "altitude_ft",
                StateValue::Int(self.last_altitude_ft.map_or(0, i64::from)),
            ),
        ]
    }
}

/// Reads a Mode A/C reply emission back (bits, SPI), with a 1 ns position tolerance
/// (for tests and truth checks).
pub fn decode_reply(pulses: &[EmittedPulse]) -> Option<(ReplyBits, bool)> {
    let lin: Vec<LinearPulse> = pulses.iter().map(linear).collect();
    std_ac::decode_reply(&lin, 1_000)
}
