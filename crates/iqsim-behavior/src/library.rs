//! Generic library behaviors (contracts §16.4): a periodic pulsed emitter and a
//! responder that answers another entity's emissions after a fixed delay. They are the
//! minimal vehicles for scheduled emissions and causal links; the SSR interrogator and
//! the Mode A/C transponder (prompt 12) follow the same pattern.

use iqsim_core::{TruthDuration, TruthTime};

use crate::emission::{EmissionSpec, EmittedPulse};
use crate::engine::{Behavior, Ctx};
use crate::event::{CommandAction, EntityId, EventKind};
use crate::truth::StateValue;

/// One rectangular pulse with linear edges, starting at the emission time.
pub fn single_pulse(
    width: TruthDuration,
    rise: TruthDuration,
    fall: TruthDuration,
) -> EmittedPulse {
    EmittedPulse {
        start_ps: 0,
        rise_ps: rise.as_ps(),
        fall_start_ps: width.as_ps(),
        fall_ps: fall.as_ps(),
        amplitude: 1.0,
    }
}

/// Emits `waveform` at its start time and then every `interval`, while enabled.
///
/// A disabled emitter keeps its timer running, so re-enabling it resumes on the
/// original grid.
#[derive(Clone, Debug, PartialEq)]
pub struct Periodic {
    /// Emission interval (> 0).
    pub interval: TruthDuration,
    /// What each emission transmits.
    pub waveform: EmissionSpec,
    /// Whether it transmits.
    pub enabled: bool,
    /// Emissions so far.
    pub emitted: u64,
    /// Timer ticks so far (emitting or not).
    pub ticks: u64,
}

impl Periodic {
    /// An enabled periodic emitter.
    pub fn new(interval: TruthDuration, waveform: EmissionSpec) -> Result<Self, String> {
        if interval.as_ps() <= 0 {
            return Err("the interval must be positive".to_owned());
        }
        waveform.extent().map_err(str::to_owned)?;
        Ok(Self {
            interval,
            waveform,
            enabled: true,
            emitted: 0,
            ticks: 0,
        })
    }
}

impl Behavior for Periodic {
    fn kind(&self) -> &'static str {
        "periodic"
    }

    fn handle(&mut self, ctx: &mut Ctx<'_>, event: &EventKind) -> Result<(), String> {
        match event {
            EventKind::Start | EventKind::Timer { .. } => {
                self.ticks += 1;
                if self.enabled {
                    ctx.emit(self.waveform.clone());
                    self.emitted += 1;
                }
                ctx.schedule_after(self.interval, 0)
            }
            EventKind::Command { action, .. } => {
                match *action {
                    CommandAction::SetEnabled(on) => self.enabled = on,
                    CommandAction::Retire => self.enabled = false,
                    CommandAction::Power(bits) => self.waveform.power_w = f64::from_bits(bits),
                    CommandAction::Frequency(uhz) => self.waveform.carrier_uhz = uhz,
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
            ("emitted", StateValue::UInt(self.emitted)),
            ("ticks", StateValue::UInt(self.ticks)),
        ]
    }
}

/// Answers each emission of `source` that reaches its antenna with at least
/// `sensitivity_w`, `delay` after the arrival, while enabled. Each reply's causal link
/// names the emission it answers.
#[derive(Clone, Debug, PartialEq)]
pub struct Responder {
    /// The entity it answers.
    pub source: EntityId,
    /// Arrival → reply delay (≥ 0).
    pub delay: TruthDuration,
    /// Smallest received power that triggers a reply, W.
    pub sensitivity_w: f64,
    /// What each reply transmits.
    pub waveform: EmissionSpec,
    /// Whether it replies.
    pub enabled: bool,
    /// Source emissions that arrived (above or below sensitivity).
    pub heard: u64,
    /// Arrivals below sensitivity.
    pub below_sensitivity: u64,
    /// Replies made.
    pub replies: u64,
    /// Replies scheduled but suppressed because it was disabled meanwhile.
    pub suppressed: u64,
}

impl Responder {
    /// An enabled responder.
    pub fn new(
        source: EntityId,
        delay: TruthDuration,
        sensitivity_w: f64,
        waveform: EmissionSpec,
    ) -> Result<Self, String> {
        if delay.as_ps() < 0 {
            return Err("the reply delay cannot be negative".to_owned());
        }
        if !(sensitivity_w.is_finite() && sensitivity_w >= 0.0) {
            return Err("the sensitivity must be finite and not negative".to_owned());
        }
        waveform.extent().map_err(str::to_owned)?;
        Ok(Self {
            source,
            delay,
            sensitivity_w,
            waveform,
            enabled: true,
            heard: 0,
            below_sensitivity: 0,
            replies: 0,
            suppressed: 0,
        })
    }
}

impl Behavior for Responder {
    fn kind(&self) -> &'static str {
        "responder"
    }

    fn handle(&mut self, ctx: &mut Ctx<'_>, event: &EventKind) -> Result<(), String> {
        match event {
            EventKind::Reception(r) => {
                // Only the source's primary channel: a reception is delivered at the
                // arrival of its emission instant, and another channel's pulses (an
                // SSR's P2) may start later than that.
                if r.emission.emitter != self.source || r.emission.channel != 0 {
                    return Ok(());
                }
                self.heard += 1;
                if r.link.received_power_w < self.sensitivity_w {
                    self.below_sensitivity += 1;
                    return Ok(());
                }
                if self.enabled {
                    // The tag is the triggering emission's id (the causal link itself
                    // travels with the event's trigger).
                    ctx.schedule_after(self.delay, r.emission.id.0)?;
                }
                Ok(())
            }
            EventKind::Timer { .. } => {
                if self.enabled {
                    ctx.emit(self.waveform.clone());
                    self.replies += 1;
                } else {
                    self.suppressed += 1;
                }
                Ok(())
            }
            EventKind::Command { action, .. } => {
                match *action {
                    CommandAction::SetEnabled(on) => self.enabled = on,
                    CommandAction::Retire => self.enabled = false,
                    CommandAction::Power(bits) => self.waveform.power_w = f64::from_bits(bits),
                    CommandAction::Frequency(uhz) => self.waveform.carrier_uhz = uhz,
                    CommandAction::Squawk(_) => return Err("squawk requires a transponder".into()),
                }
                Ok(())
            }
            EventKind::Start => Ok(()),
        }
    }

    fn state(&self) -> Vec<(&'static str, StateValue)> {
        vec![
            ("enabled", StateValue::Bool(self.enabled)),
            ("heard", StateValue::UInt(self.heard)),
            (
                "below_sensitivity",
                StateValue::UInt(self.below_sensitivity),
            ),
            ("replies", StateValue::UInt(self.replies)),
            ("suppressed", StateValue::UInt(self.suppressed)),
        ]
    }
}

/// The time of the `n`-th periodic emission after `start` (for tests and truth
/// cross-checks).
pub fn periodic_time(start: TruthTime, interval: TruthDuration, n: u64) -> Option<TruthTime> {
    let k = i64::try_from(n).ok()?;
    let offset = interval.as_ps().checked_mul(k)?;
    start.as_ps().checked_add(offset).map(TruthTime::from_ps)
}

/// A periodic transmitter that cycles through absolute intervals, even while disabled.
#[derive(Debug)]
pub struct Staggered {
    timer: Periodic,
    intervals: Vec<i64>,
}

impl Staggered {
    /// Set the intervals following successive emissions (ps).
    pub fn new(timer: Periodic, intervals: Vec<i64>) -> Result<Self, String> {
        if intervals.is_empty() || intervals.iter().any(|&p| p <= 0) {
            return Err("supply at least one PRI, all positive".into());
        }
        Ok(Self { timer, intervals })
    }
}

impl Behavior for Staggered {
    fn kind(&self) -> &'static str {
        "radar"
    }
    fn handle(&mut self, ctx: &mut Ctx<'_>, event: &EventKind) -> Result<(), String> {
        let i = (self.timer.ticks % self.intervals.len() as u64) as usize;
        self.timer.interval = TruthDuration::from_ps(self.intervals[i]);
        self.timer.handle(ctx, event)
    }
    fn state(&self) -> Vec<(&'static str, StateValue)> {
        self.timer.state()
    }
}
