//! Receiver clock profiles: resolution of a receiver's oscillator, timestamp clock and
//! LO coupling, and the runtime clocks built from them (contracts §3).
//!
//! A receiver without a `clock`, `timestamp` or `lo` table keeps the earlier models:
//! each channel an [`IdealClockMap`] at its own `fixed_offset` epoch, an ideal
//! timestamp clock and only the channel's `fixed_offset` LO error. Such receivers add
//! nothing to the resolved scenario, so earlier resolved scenarios serialize
//! unchanged.

use std::sync::Arc;

use iqsim_core::oscillator::{drift_q104_from_ppb_per_day, frequency_q64_from_ppm, mul_shr_floor};
use iqsim_core::{
    ChannelTimebase, GpsdoParams, IdealClockMap, Oscillator, OscillatorClockMap, OscillatorParams,
    ReportedClock, SampleRate, SamplingClock, TruthTime,
};
use iqsim_scenario::{LoCoupling, Receiver, TimestampModel};
use serde::Serialize;

use crate::plan::{ResolveError, ResolvedStream};

/// Default update interval of an oscillator's random processes (100 ms).
pub const DEFAULT_UPDATE_INTERVAL_PS: i64 = 100_000_000_000;
/// Default GPSDO loop time constant (100 s).
pub const DEFAULT_GPSDO_TIME_CONSTANT_PS: i64 = 100_000_000_000_000;
/// Default GPSDO PPS measurement noise (20 ns RMS).
pub const DEFAULT_PPS_NOISE_PS: i64 = 20_000;
/// Oscillator time past the last block that a run may still evaluate: arrivals
/// mapped to sample indices up to the final behavior horizon (1 s).
pub const CLOCK_SPAN_MARGIN_PS: i64 = 1_000_000_000_000;

/// A resolved GPSDO.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct ResolvedGpsdo {
    /// Loop time constant, ps.
    pub time_constant_ps: i64,
    /// RMS PPS measurement noise per update, ps.
    pub pps_noise_ps: i64,
}

/// A resolved timestamp clock.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct ResolvedTimestamp {
    /// `ideal`, `sample_counter` or `independent`.
    pub model: String,
    /// Offset added to every reported time, ps.
    pub offset_ps: i64,
    /// Own frequency error `y·2⁶⁴` (`independent`; 0 otherwise).
    pub frequency_error_q64: i64,
}

/// A resolved common LO error.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct ResolvedLo {
    /// `oscillator` or `independent`.
    pub coupling: String,
    /// Own frequency error `y·2⁶⁴` (`independent`; 0 otherwise).
    pub frequency_error_q64: i64,
}

/// A receiver's resolved clock profile (contracts §3).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedReceiverClock {
    /// Receiver name.
    pub receiver: String,
    /// Receiver entity id (the Philox key of its oscillator process).
    pub entity_id: u32,
    /// Truth time at oscillator time 0, ps.
    pub offset_ps: i64,
    /// Frequency error at θ = 0, `y₀·2⁶⁴`.
    pub frequency_error_q64: i64,
    /// Drift, 2⁻¹⁰⁴ per ps.
    pub drift_q104_per_ps: i64,
    /// Random-walk FM, per √s.
    pub random_walk_per_sqrt_s: f64,
    /// Update interval of the random processes, ps.
    pub update_interval_ps: i64,
    /// GPSDO discipline.
    pub gpsdo: Option<ResolvedGpsdo>,
    /// Oscillator-time span the process covers, ps.
    pub span_ps: i64,
    /// The timestamp clock.
    pub timestamp: ResolvedTimestamp,
    /// The LO error and coupling.
    pub lo: ResolvedLo,
}

impl ResolvedReceiverClock {
    /// The oscillator parameters.
    pub fn params(&self, seed: u64) -> OscillatorParams {
        OscillatorParams {
            offset_ps: self.offset_ps,
            frequency_error_q64: self.frequency_error_q64,
            drift_q104_per_ps: self.drift_q104_per_ps,
            random_walk_per_sqrt_s: self.random_walk_per_sqrt_s,
            gpsdo: self.gpsdo.map(|g| GpsdoParams {
                time_constant_ps: g.time_constant_ps,
                pps_noise_ps: g.pps_noise_ps,
            }),
            update_interval_ps: self.update_interval_ps,
            seed,
            entity: self.entity_id,
        }
    }

    /// Builds (and checks) the oscillator.
    pub fn oscillator(&self, seed: u64) -> Result<Oscillator, ResolveError> {
        Oscillator::new(self.params(seed), self.span_ps)
            .map_err(|e| ResolveError(format!("receiver \"{}\": {e}", self.receiver)))
    }

    /// Whether the oscillator moves any sample away from its ideal instant.
    pub fn oscillator_is_perturbed(&self) -> bool {
        self.frequency_error_q64 != 0
            || self.drift_q104_per_ps != 0
            || self.random_walk_per_sqrt_s != 0.0
            || self.gpsdo.is_some()
    }
}

fn ppm_q64(v: Option<f64>, what: &str, owner: &str) -> Result<i64, ResolveError> {
    match v {
        None => Ok(0),
        Some(x) => frequency_q64_from_ppm(x)
            .ok_or_else(|| ResolveError(format!("{owner}: {what} is out of range"))),
    }
}

/// Resolves a receiver's clock profile, or `None` if it has none. `span_ps` is the
/// oscillator time the run may evaluate.
pub fn resolve_receiver_clock(
    r: &Receiver,
    entity_id: u32,
    seed: u64,
    span_ps: i64,
) -> Result<Option<ResolvedReceiverClock>, ResolveError> {
    if r.clock.is_none() && r.timestamp.is_none() && r.lo.is_none() {
        return Ok(None);
    }
    let owner = format!("receiver \"{}\"", r.name.as_str());
    let c = r.clock.as_ref();
    // Durations as ps, with a default when absent.
    macro_rules! dur {
        ($d:expr, $default:expr $(,)?) => {
            $d.map_or($default, |x| x.get_ref().get().as_ps())
        };
    }
    let drift = match c.and_then(|c| c.aging_ppb_per_day.as_ref()) {
        None => 0,
        Some(a) => drift_q104_from_ppb_per_day(*a.get_ref())
            .ok_or_else(|| ResolveError(format!("{owner}: aging is out of range")))?,
    };
    let ts = r.timestamp.as_ref();
    let lo = r.lo.as_ref();
    let resolved = ResolvedReceiverClock {
        receiver: r.name.as_str().to_owned(),
        entity_id,
        offset_ps: dur!(c.and_then(|c| c.offset.as_ref()), 0),
        frequency_error_q64: ppm_q64(
            c.and_then(|c| c.frequency_error_ppm.as_ref())
                .map(|x| *x.get_ref()),
            "the frequency error",
            &owner,
        )?,
        drift_q104_per_ps: drift,
        random_walk_per_sqrt_s: c
            .and_then(|c| c.random_walk_per_sqrt_s.as_ref())
            .map_or(0.0, |w| *w.get_ref()),
        update_interval_ps: dur!(
            c.and_then(|c| c.update_interval.as_ref()),
            DEFAULT_UPDATE_INTERVAL_PS,
        ),
        gpsdo: c.and_then(|c| c.gpsdo.as_ref()).map(|g| ResolvedGpsdo {
            time_constant_ps: dur!(g.time_constant.as_ref(), DEFAULT_GPSDO_TIME_CONSTANT_PS),
            pps_noise_ps: dur!(g.pps_noise.as_ref(), DEFAULT_PPS_NOISE_PS),
        }),
        span_ps,
        timestamp: ResolvedTimestamp {
            model: match ts.map_or(TimestampModel::Ideal, |t| t.model) {
                TimestampModel::Ideal => "ideal",
                TimestampModel::SampleCounter => "sample_counter",
                TimestampModel::Independent => "independent",
            }
            .to_owned(),
            offset_ps: dur!(ts.and_then(|t| t.offset.as_ref()), 0),
            frequency_error_q64: ppm_q64(
                ts.and_then(|t| t.frequency_error_ppm.as_ref())
                    .map(|x| *x.get_ref()),
                "the timestamp frequency error",
                &owner,
            )?,
        },
        lo: ResolvedLo {
            coupling: match lo.map_or(LoCoupling::Oscillator, |l| l.coupling) {
                LoCoupling::Oscillator => "oscillator",
                LoCoupling::Independent => "independent",
            }
            .to_owned(),
            frequency_error_q64: ppm_q64(
                lo.and_then(|l| l.frequency_error_ppm.as_ref())
                    .map(|x| *x.get_ref()),
                "the LO frequency error",
                &owner,
            )?,
        },
    };
    // Build it once now, so an invalid model fails at resolution.
    resolved.oscillator(seed)?;
    Ok(Some(resolved))
}

/// The independent LO's extra frequency error at centre `center_uhz`, µHz:
/// `round(f_c·y)`, exact in integers.
pub fn independent_lo_uhz(center_uhz: i64, frequency_error_q64: i64) -> i64 {
    // |f_c| < 2⁶³ µHz and |y·2⁶⁴| < 2⁵⁵: the product fits the 256-bit helper.
    let half = 1_i128 << 63;
    let v = mul_shr_floor(i128::from(center_uhz), i128::from(frequency_error_q64), 0)
        .expect("µHz times a 2^-64 fraction fits i128");
    i64::try_from((v + half) >> 64).expect("LO error fits i64 µHz")
}

/// A stream's runtime clocks.
#[derive(Clone, Debug)]
pub struct StreamClocks {
    /// The sampling clock (geometry, delay, phase and coordinates).
    pub sampling: SamplingClock,
    /// The timestamp clock (consumer labels only).
    pub timestamp: ReportedClock,
    /// Bounds on `instant(n) − n/F` over the run, ps (acquisition skew).
    pub skew_ps: (i64, i64),
}

/// Builds a stream's clocks. `oscillators` holds every receiver's built oscillator.
pub fn stream_clocks(
    s: &ResolvedStream,
    rate: SampleRate,
    profile: Option<(&ResolvedReceiverClock, &Arc<Oscillator>)>,
) -> StreamClocks {
    match profile {
        // Antenna ports and receivers without a profile: the ideal map (contracts §5.5).
        None => StreamClocks {
            sampling: SamplingClock::Ideal(IdealClockMap::new(ChannelTimebase::new(
                TruthTime::from_ps(s.clock_offset_ps),
                rate,
            ))),
            timestamp: ReportedClock::Ideal,
            skew_ps: (s.clock_offset_ps, s.clock_offset_ps),
        },
        Some((p, osc)) => {
            let grid = ChannelTimebase::new(TruthTime::from_ps(s.clock_offset_ps), rate);
            let (lo, hi) = osc.time_error_range_ps();
            let base = p.offset_ps.saturating_add(s.clock_offset_ps);
            let timestamp = match p.timestamp.model.as_str() {
                "sample_counter" => ReportedClock::SampleCounter {
                    oscillator: Arc::clone(osc),
                    offset_ps: p.timestamp.offset_ps,
                },
                "independent" => ReportedClock::Independent {
                    offset_ps: p.timestamp.offset_ps,
                    frequency_error_q64: p.timestamp.frequency_error_q64,
                },
                _ if p.timestamp.offset_ps != 0 => ReportedClock::Independent {
                    offset_ps: p.timestamp.offset_ps,
                    frequency_error_q64: 0,
                },
                _ => ReportedClock::Ideal,
            };
            StreamClocks {
                sampling: SamplingClock::Oscillator(OscillatorClockMap::new(Arc::clone(osc), grid)),
                timestamp,
                // t = offset + θ − e: the skew is offset + o_c − e.
                skew_ps: (base.saturating_sub(hi), base.saturating_sub(lo)),
            }
        }
    }
}
