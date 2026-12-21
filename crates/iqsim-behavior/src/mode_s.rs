//! Truth-dependent downlinks on the ordinary periodic and responder schedules.
use crate::{Behavior, Ctx, EmittedPulse, EventKind, Periodic, Responder, StateValue};
use iqsim_waveform::mode_s::{reply, slots, squitter};

/// A downlink schedule and its 24-bit ICAO address.
#[derive(Debug)]
pub enum ModeS {
    /// Broadcast DF17 squitters.
    Broadcast(Periodic, u32),
    /// Answer the configured interrogation with DF4.
    Reply(Responder, u32),
}

/// Merge touching PPM slots before the tap's edge filtering.
pub fn pulses(word: &[u8]) -> Vec<EmittedPulse> {
    let mut out: Vec<EmittedPulse> = Vec::new();
    for slot in slots(word) {
        let start_ps = slot as i64 * 500_000;
        if let Some(last) = out.last_mut()
            && last.fall_start_ps == start_ps
        {
            last.fall_start_ps += 500_000;
        } else {
            out.push(EmittedPulse {
                start_ps,
                rise_ps: 0,
                fall_start_ps: start_ps + 500_000,
                fall_ps: 0,
                amplitude: 1.,
            });
        }
    }
    out
}

impl Behavior for ModeS {
    fn kind(&self) -> &'static str {
        match self {
            Self::Broadcast(..) => "adsb",
            Self::Reply(..) => "mode_s_reply",
        }
    }

    fn handle(&mut self, ctx: &mut Ctx<'_>, event: &EventKind) -> Result<(), String> {
        match self {
            Self::Broadcast(p, address) => {
                if p.enabled && matches!(event, EventKind::Start | EventKind::Timer { .. }) {
                    p.waveform.pulses = pulses(&squitter(*address, ctx.aircraft()?, p.emitted));
                }
                p.handle(ctx, event)
            }
            Self::Reply(r, address) => {
                if r.enabled && matches!(event, EventKind::Timer { .. }) {
                    r.waveform.pulses = pulses(&reply(*address, ctx.pressure_altitude_ft()?));
                }
                r.handle(ctx, event)
            }
        }
    }
    fn state(&self) -> Vec<(&'static str, StateValue)> {
        match self {
            Self::Broadcast(p, _) => p.state(),
            Self::Reply(r, _) => r.state(),
        }
    }
}
