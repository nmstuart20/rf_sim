//! Scenario resolution: a parsed scenario becomes a [`ResolvedScenario`] (every default
//! filled in, serializable, hashed into the run manifest) and then a [`RunPlan`] of
//! runtime objects.
//!
//! What a v1 offline run supports, and how each scenario item maps:
//!
//! - Platforms are static. A position becomes WGS84 ECEF. An MSL height adds the
//!   geoid height N(φ, λ) from `[world] geoid` (N = 0 without a grid, with a manifest
//!   warning). A flight level is a pressure altitude: it goes through the inverse ISA
//!   chain with `[world] pressure_offset`, then the geoid (contracts §12.6). AGL
//!   heights use the terrain or the smooth ellipsoid (§25). Optional propagation
//!   settings and verified ground materials resolve separately (§26.5).
//! - Antennas, mounts and airframes (prompt 10, [`crate::antenna`]): `[[antennas]]`
//!   resolve with SI parameters (a pattern grid is read and hashed), each platform
//!   records its mounts and airframe, and emitters and streams name their mount. An
//!   emitter or stream without a mount is an isotropic antenna at the platform
//!   origin (still subject to the platform's airframe).
//! - A geoid grid is read once here; its file SHA-256, length and header values go
//!   into the resolved scenario (so a changed grid changes the resolved hash) and the
//!   manifest registers it as a `geoid_grid` asset.
//! - Always-on waveforms include CW, generated periods, IQ files and timed SDR input.
//! - An `iq_file` path is relative to the scenario file. Resolution opens the recording
//!   (one streaming pass: validation, hashes, peak and mean power) and records its
//!   native rate (the shortest decimal of `core:sample_rate`, parsed exactly), length,
//!   start, end policy, normalization factor, reconstruction response and the SHA-256
//!   of both files, so a changed recording changes the resolved hash.
//! - Each receiver channel is one virtual-receiver stream (`<receiver>.<channel>`), and
//!   each antenna port one antenna-port stream (`<port>`). Only SigMF sinks are written.
//! - A response's passband edge is `bandwidth / 2` and its stopband edge `stopband / 2`
//!   (default: the sample rate), both floored to whole µHz.
//! - The virtual target's accumulator full scale is the ADC full scale referred to the
//!   receiver input (`V_adc / g`), so the accumulator and the ADC use the same headroom.
//! - Receiver entity ids are the first four bytes (little-endian) of
//!   SHA-256(`"iqsim.entity.v1\0"` ‖ name), so they do not depend on file order.

use std::collections::BTreeMap;
use std::fmt;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// A check every scenario input file must pass before resolution opens it.
pub(crate) type InputGuard = std::sync::Arc<dyn Fn(&Path) -> Result<(), String> + Send + Sync>;

thread_local! {
    /// The input guard of the resolution running on this thread, if any.
    static INPUT_GUARD: std::cell::RefCell<Option<InputGuard>> =
        const { std::cell::RefCell::new(None) };
}

/// Runs `f` (a resolution) with `guard` consulted before every input file is opened
/// (bundle replay: only the bundle's own files may be read, contracts §22.4).
pub(crate) fn with_input_guard<T>(guard: InputGuard, f: impl FnOnce() -> T) -> T {
    struct Reset(Option<InputGuard>);
    impl Drop for Reset {
        fn drop(&mut self) {
            let previous = self.0.take();
            INPUT_GUARD.with(|g| *g.borrow_mut() = previous);
        }
    }
    let _reset = Reset(INPUT_GUARD.with(|g| g.borrow_mut().replace(guard)));
    f()
}

/// The input guard of the resolution running on this thread, if any (terrain keeps it
/// for the tiles it loads later, on any thread).
pub(crate) fn current_input_guard() -> Option<InputGuard> {
    INPUT_GUARD.with(|g| g.borrow().clone())
}

/// Asks the current input guard (if any) whether `path` may be opened.
pub(crate) fn check_input(path: &Path, owner: &str) -> Result<(), ResolveError> {
    let guard = INPUT_GUARD.with(|g| g.borrow().clone());
    match guard {
        None => Ok(()),
        Some(g) => g(path).map_err(|e| ResolveError(format!("{owner}: {e}"))),
    }
}

use iqsim_core::amplitude::{LOSSLESS_CULL_LSB, rms_volts};
use iqsim_core::{
    ChannelTimebase, MAX_BLOCK_LEN, ResponseSpec, SampleRate, TapKind, TapResponse, TargetScale,
    TruthTime,
};
use iqsim_geo::{AltitudeModel, Atmosphere, Geoid, GeoidGrid, Trajectory};
use iqsim_io::iq_input::IqInput;
use iqsim_receiver::{
    AdcConfig, AgcConfig, ChainConfig, DecimationConfig, FrontEnd, IqImpairment, LoConfig,
    NoiseConfig, OutputFormat, PhaseNoise,
};
use iqsim_scenario::{
    ClockModel, EndPolicySpec, IqFileSpec, LoModel, MAX_PULSE_EDGE_PS, NormalizationSpec,
    ResponseDetail, SampleFormatSpec, Scenario, SinkKind, TrajectoryKind,
};
use iqsim_units::Frequency;
use iqsim_waveform::continuous::source_response;
use iqsim_waveform::{EndPolicy, SourceTimeline};
use serde::Serialize;
use sha2::{Digest, Sha256};

use crate::antenna::{
    Grids, MountPlan, ResolvedAirframe, ResolvedAntenna, ResolvedMount, antenna_model, mount_plan,
    resolve_airframe, resolve_antennas, resolve_mounts,
};
use crate::scene::{
    ContinuousSpec, Scene, SceneEmitter, SharedSource, StaticTarget, StaticWaveform,
};

/// Pages an IQ-file reader may cache (64 MiB at 1 MiB per page).
pub const IQ_CACHE_PAGES: usize = 64;

/// Default block length, ps (1 ms).
pub const DEFAULT_BLOCK_PS: i64 = 1_000_000_000;

/// Default stopband attenuation, milli-dB (80 dB).
pub const DEFAULT_ATTENUATION_MDB: u32 = 80_000;

/// A scenario that cannot be run.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ResolveError(pub String);

impl fmt::Display for ResolveError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ResolveError {}

fn err<T>(msg: impl Into<String>) -> Result<T, ResolveError> {
    Err(ResolveError(msg.into()))
}

/// A pre-sampling response definition.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct ResolvedResponse {
    /// Passband edge, µHz.
    pub passband_edge_uhz: i64,
    /// Stopband edge, µHz.
    pub stopband_edge_uhz: i64,
    /// Stopband attenuation, milli-dB.
    pub stopband_atten_mdb: u32,
    /// Group delay, ps.
    pub group_delay_ps: i64,
}

impl ResolvedResponse {
    pub(crate) fn spec(self) -> ResponseSpec {
        ResponseSpec {
            passband_edge_uhz: self.passband_edge_uhz,
            stopband_edge_uhz: self.stopband_edge_uhz,
            stopband_atten_mdb: self.stopband_atten_mdb,
            group_delay_ps: self.group_delay_ps,
        }
    }
}

/// Resolved front end.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct ResolvedFrontEnd {
    /// Gain, dB.
    pub gain_db: f64,
    /// Noise figure, dB.
    pub noise_figure_db: f64,
}

/// Resolved IQ impairment.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct ResolvedIq {
    /// Q gain relative to I, dB.
    pub gain_imbalance_db: f64,
    /// Quadrature skew, degrees.
    pub phase_skew_deg: f64,
    /// DC on I, volts at the ADC input.
    pub dc_i_volts: f64,
    /// DC on Q, volts at the ADC input.
    pub dc_q_volts: f64,
}

/// Resolved decimation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct ResolvedDecimation {
    /// Factor.
    pub factor: u32,
    /// Filter at the input rate (group delay 0).
    pub filter: ResolvedResponse,
}

/// Resolved AGC.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct ResolvedAgc {
    /// Target RMS, volts at the ADC input.
    pub target_volts: f64,
    /// Attack coefficient.
    pub attack: f64,
    /// Gain step.
    pub step: f64,
    /// Smallest gain, dB.
    pub min_gain_db: f64,
    /// Largest gain, dB.
    pub max_gain_db: f64,
}

/// Resolved receiver chain of one channel.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct ResolvedChain {
    /// Stage 1.
    pub front_end: Option<ResolvedFrontEnd>,
    /// Stage 2 on.
    pub thermal_noise: bool,
    /// Stage 3: LO offset, µHz (the channel's own offset plus an independent
    /// receiver LO error).
    pub lo_offset_uhz: Option<i64>,
    /// Stage 3: the LO is synthesized from the receiver's perturbed oscillator, at this
    /// LO frequency, µHz (contracts §3.3).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lo_coupled_uhz: Option<i64>,
    /// Stage 4.
    pub iq: Option<ResolvedIq>,
    /// Stage 5.
    pub decimation: Option<ResolvedDecimation>,
    /// Stage 6.
    pub agc: Option<ResolvedAgc>,
    /// ADC full scale, volts per component.
    pub adc_full_scale_volts: f64,
    /// Stage 7: ADC bits when quantizing.
    pub adc_bits: Option<u32>,
}

/// One resolved emitter.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedEmitter {
    /// Name.
    pub name: String,
    /// Platform name (its trajectory carries the emitter).
    pub platform: String,
    /// ECEF position at truth time 0 (or the trajectory start, if later), m.
    pub position_ecef_m: [f64; 3],
    /// Carrier, µHz.
    pub carrier_uhz: i64,
    /// Power, W.
    pub power_w: f64,
    /// The mount it radiates from (absent: the platform origin, isotropic).
    pub mount: Option<String>,
    /// Built-in waveform name.
    pub waveform: String,
    /// Continuous source settings for generated, recorded or live IQ.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source: Option<ResolvedIqSource>,
    /// Built-in behavior: `always_on`, `periodic` or `responder`.
    pub behavior: String,
    /// Behavior entity id ([`entity_id`] of the name; orders events and keys Philox).
    pub entity_id: u32,
    /// Phase-coded pulse and its schedule and rotation.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub radar: Option<ResolvedRadar>,
    /// DME mode, scheduled as an interrogation or reply pair.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub dme: Option<iqsim_scenario::DmeMode>,
    /// ICAO address of an ADS-B broadcast or a Mode S altitude reply.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mode_s_address: Option<u32>,
    /// The pulse of a `pulse` waveform.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pulse: Option<ResolvedPulse>,
    /// The schedule of a `periodic` emitter.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub periodic: Option<ResolvedPeriodic>,
    /// The trigger of a `responder` emitter.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub responder: Option<ResolvedResponder>,
    /// An `ssr_interrogator`'s settings.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ssr_interrogator: Option<ResolvedInterrogator>,
    /// A `mode_ac_transponder`'s settings.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mode_ac_transponder: Option<ResolvedTransponder>,
}

impl ResolvedEmitter {
    /// Whether the behavior engine schedules this emitter's emissions.
    pub fn is_scheduled(&self) -> bool {
        self.pulse.is_some()
            || self.mode_s_address.is_some()
            || self.dme.is_some()
            || self.radar.is_some()
            || self.ssr_interrogator.is_some()
            || self.mode_ac_transponder.is_some()
    }
}

/// Radar parameters after converting the stagger offsets to absolute intervals.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedRadar {
    /// One chip duration in ps.
    pub chip_ps: i64,
    /// In-phase pulse amplitudes.
    pub code: Vec<i8>,
    /// Repeating pulse repetition intervals in ps.
    pub intervals_ps: Vec<i64>,
    /// One full revolution, ps, or a fixed mount.
    pub scan_period_ps: Option<i64>,
    /// Initial clockwise rotation, degrees.
    pub start_azimuth_deg: f64,
}

/// A resolved SSR interrogator (contracts §17.3).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedInterrogator {
    /// The antenna radiating P2 (on the emitter's mount).
    pub control_antenna: String,
    /// P2 power at the control antenna input, W.
    pub control_power_w: f64,
    /// Scan period, ps.
    pub scan_period_ps: i64,
    /// Scan rotation at truth time 0, degrees.
    pub start_azimuth_deg: f64,
    /// Nominal PRI (1/PRF rounded to 1 ps), ps.
    pub pri_ps: i64,
    /// PRI offsets in turn, ps.
    pub stagger_ps: Vec<i64>,
    /// Peak PRI jitter, ps.
    pub jitter_ps: i64,
    /// Modes in turn (`"A"`, `"C"`).
    pub interlace: Vec<String>,
    /// First interrogation, ps.
    pub start_ps: i64,
    /// Rise, ps.
    pub rise_ps: i64,
    /// Fall, ps.
    pub fall_ps: i64,
}

/// A resolved Mode A/C transponder (contracts §17.4).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedTransponder {
    /// The interrogators it answers, by name.
    pub interrogators: Vec<String>,
    /// Mode A identity code (four octal digits).
    pub squawk: String,
    /// Whether Mode C replies carry altitude.
    pub altitude_reporting: bool,
    /// Minimum triggering level, W.
    pub mtl_w: f64,
    /// Reply delay, ps.
    pub reply_delay_ps: i64,
    /// Peak reply jitter, ps.
    pub reply_jitter_ps: i64,
    /// The scenario `frequency`, µHz.
    pub nominal_carrier_uhz: i64,
    /// Carrier spread, µHz.
    pub carrier_spread_uhz: i64,
    /// This unit's drawn carrier offset, µHz (the emitter's `carrier_uhz` is the
    /// nominal carrier plus this).
    pub carrier_offset_uhz: i64,
    /// Dead time, ps.
    pub dead_time_ps: i64,
    /// Suppression, ps.
    pub suppression_ps: i64,
    /// SPI windows `[start, end)`, ps.
    pub ident_ps: Vec<[i64; 2]>,
    /// Rise, ps.
    pub rise_ps: i64,
    /// Fall, ps.
    pub fall_ps: i64,
}

/// A resolved pulse (contracts §16.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct ResolvedPulse {
    /// Rise start to fall start, ps.
    pub width_ps: i64,
    /// Rise, ps.
    pub rise_ps: i64,
    /// Fall, ps.
    pub fall_ps: i64,
}

/// A resolved periodic schedule.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub struct ResolvedPeriodic {
    /// Interval, ps.
    pub interval_ps: i64,
    /// First emission, ps.
    pub start_ps: i64,
}

/// A resolved responder trigger.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedResponder {
    /// The source emitter's name.
    pub source: String,
    /// Arrival to reply, ps.
    pub delay_ps: i64,
    /// Sensitivity, W.
    pub sensitivity_w: f64,
}

/// Native periodic generator settings. The surrounding source records rate and length.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Generator {
    /// Sampled output of a relay with fixed dependencies.
    Relay(crate::relay::Config),
    /// Short-frame DVB-S2 structure.
    DvbS2 {
        /// Scenario seed.
        seed: u64,
        /// Payload stream identity.
        entity: u32,
        /// PL frames per period.
        frames: u32,
        /// Pilot block insertion.
        pilots: bool,
        /// Native interpolation.
        samples_per_symbol: u32,
        /// RRC excess bandwidth.
        rolloff: f64,
    },
    /// The chips of one GPS satellite (contracts §33).
    GpsL1Ca {
        /// PRN.
        prn: u8,
        /// Satellite time of the first chip, GPS seconds since 1980.
        start_gps_s: i64,
        /// Satellite time after the last chip.
        end_gps_s: i64,
        /// The navigation message. The navigation file's hash identifies it.
        #[serde(skip)]
        message: Arc<iqsim_waveform::gps_l1ca::Lnav>,
    },
    /// Equal-amplitude signed bins in accumulation order.
    Multitone(Vec<i32>),
    /// Amplitude modulation depth.
    Am(f64),
    /// Frequency modulation index.
    Fm(f64),
    /// Periodic constellation indices and RRC parameters.
    Digital {
        /// Square QAM if true, PSK otherwise.
        qam: bool,
        /// Number of points.
        order: u16,
        /// Indices on that constellation.
        symbols: Vec<u16>,
        /// Native samples per symbol.
        samples_per_symbol: u32,
        /// RRC excess bandwidth.
        rolloff: f64,
    },
}

impl Generator {
    fn generate(
        &self,
        n: u32,
    ) -> Result<iqsim_waveform::MemorySource, iqsim_waveform::ContinuousError> {
        use iqsim_waveform::{
            MemorySource,
            modulation::{Analog, Constellation},
        };
        match self {
            Self::DvbS2 {
                seed,
                entity,
                frames,
                pilots,
                samples_per_symbol,
                rolloff,
            } => MemorySource::dvb_s2(
                *seed,
                *entity,
                *frames,
                *pilots,
                *samples_per_symbol,
                *rolloff,
            ),
            Self::Relay(_) | Self::GpsL1Ca { .. } => Err(iqsim_waveform::ContinuousError::Range),
            Self::Multitone(bins) => MemorySource::multitone(n, bins),
            Self::Am(m) => MemorySource::analog(n, Analog::Am(*m)),
            Self::Fm(b) => MemorySource::analog(n, Analog::Fm(*b)),
            Self::Digital {
                qam,
                order,
                symbols,
                samples_per_symbol,
                rolloff,
            } => {
                let c = if *qam {
                    Constellation::Qam(*order)
                } else {
                    Constellation::Psk(*order)
                };
                MemorySource::digital(c, symbols, *samples_per_symbol, *rolloff)
            }
        }
    }
}

/// A generated period, continuous recording or timed input. Generated sources
/// have no file paths or digests. For live inputs, file paths and
/// digests are empty until acquisition. The manifest RX record identifies
/// the finalized recording and its actual length.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedIqSource {
    /// Periodic generator or shared relay source for every render target.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub generator: Option<Generator>,
    /// Live acquisition settings. The finalized files are run inputs.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rx: Option<crate::rx::Config>,
    /// Absolute path of the `.sigmf-meta` file.
    pub meta_path: String,
    /// Absolute path of the `.sigmf-data` file.
    pub data_path: String,
    /// `ci16_le`, `cf32_le` or `generated`.
    pub datatype: String,
    /// Native rate numerator.
    pub rate_num: u64,
    /// Native rate denominator.
    pub rate_den: u64,
    /// Complex samples N.
    pub sample_count: u64,
    /// Emission time of sample 0, ps.
    pub start_ps: i64,
    /// `stop`, `zero_pad` or `loop`.
    pub end: String,
    /// `full_scale` or `rms`.
    pub normalization: String,
    /// Factor applied to the normalized samples (1, or 1/RMS).
    pub scale: f64,
    /// max |x| of the normalized samples.
    pub peak: f64,
    /// Source reconstruction response φ.
    pub response: ResolvedResponse,
    /// Data file length, bytes.
    pub data_byte_len: u64,
    /// SHA-256 of the data file.
    pub data_sha256: String,
    /// Metadata file length, bytes.
    pub meta_byte_len: u64,
    /// SHA-256 of the metadata file.
    pub meta_sha256: String,
}

/// The `.sigmf-meta` and `.sigmf-data` paths for a scenario `iq_file.path`.
fn recording_paths(base: &Path, text: &str) -> (PathBuf, PathBuf) {
    let stem = text
        .strip_suffix(".sigmf-meta")
        .or_else(|| text.strip_suffix(".sigmf-data"))
        .unwrap_or(text);
    let stem = base.join(stem);
    let with = |ext: &str| {
        let mut p = stem.clone().into_os_string();
        p.push(ext);
        PathBuf::from(p)
    };
    (with(".sigmf-meta"), with(".sigmf-data"))
}

/// The exact rate a SigMF `core:sample_rate` names: its shortest round-trip decimal,
/// parsed as an exact quantity.
fn exact_rate(hz: f64, owner: &str) -> Result<SampleRate, ResolveError> {
    let text = format!("{hz} S/s");
    text.parse::<iqsim_units::SampleRate>()
        .map(|r| r.get())
        .map_err(|e| ResolveError(format!("{owner}: core:sample_rate {hz}: {e}")))
}

fn resolve_iq(q: &IqFileSpec, base: &Path, owner: &str) -> Result<ResolvedIqSource, ResolveError> {
    let (meta, data) = recording_paths(base, q.path.get_ref());
    check_input(&meta, owner)?;
    check_input(&data, owner)?;
    let canon = |p: &Path| {
        std::fs::canonicalize(p).map_err(|e| ResolveError(format!("{owner}: {}: {e}", p.display())))
    };
    let (meta, data) = (canon(&meta)?, canon(&data)?);
    let input = IqInput::open(&meta, &data).map_err(|e| ResolveError(format!("{owner}: {e}")))?;
    let m = input.meta();
    let sum = input.summary();
    let rate = exact_rate(m.sample_rate_hz, owner)?;
    if let Some(stated) = &q.sample_rate
        && stated.get_ref().get() != rate
    {
        return err(format!(
            "{owner}: iq_file.sample_rate {} differs from the recording's {}",
            stated.get_ref(),
            iqsim_units::SampleRate::new(rate)
        ));
    }
    let rate_uhz = rate_uhz(rate);
    let r = &q.response;
    let bw = r
        .bandwidth
        .as_ref()
        .map_or(rate_uhz / 5 * 4, |b| b.get_ref().as_micro_hz());
    let stop = r
        .stopband
        .as_ref()
        .map_or(rate_uhz, |b| b.get_ref().as_micro_hz());
    let atten = match &r.attenuation {
        Some(a) => {
            let mdb = libm::round(a.get_ref().db() * 1000.0);
            if !(20_000.0..=200_000.0).contains(&mdb) {
                return err(format!("{owner}: attenuation must be 20 to 200 dB"));
            }
            mdb as u32
        }
        None => DEFAULT_ATTENUATION_MDB,
    };
    let response = ResolvedResponse {
        passband_edge_uhz: bw / 2,
        stopband_edge_uhz: stop / 2,
        stopband_atten_mdb: atten,
        group_delay_ps: 0,
    };
    source_response(rate, response.spec())
        .map_err(|e| ResolveError(format!("{owner}: iq_file response: {e}")))?;
    let scale = match q.normalization {
        NormalizationSpec::FullScale => 1.0,
        NormalizationSpec::Rms => {
            let mean = sum.sum_power / sum.sample_count as f64;
            if mean.is_nan() || mean <= 0.0 {
                return err(format!(
                    "{owner}: an all-zero recording cannot be RMS-normalized"
                ));
            }
            1.0 / mean.sqrt()
        }
    };
    Ok(ResolvedIqSource {
        generator: None,
        rx: None,
        meta_path: meta.display().to_string(),
        data_path: data.display().to_string(),
        datatype: m.datatype.name().to_owned(),
        rate_num: rate.num(),
        rate_den: rate.den(),
        sample_count: sum.sample_count,
        start_ps: q.start.as_ref().map_or(0, |s| s.get_ref().get().as_ps()),
        end: match q.end {
            EndPolicySpec::Stop => "stop",
            EndPolicySpec::ZeroPad => "zero_pad",
            EndPolicySpec::Loop => "loop",
        }
        .to_owned(),
        normalization: match q.normalization {
            NormalizationSpec::FullScale => "full_scale",
            NormalizationSpec::Rms => "rms",
        }
        .to_owned(),
        scale,
        peak: sum.peak_magnitude,
        response,
        data_byte_len: sum.byte_len,
        data_sha256: hex::encode(sum.sha256),
        meta_byte_len: m.meta_byte_len,
        meta_sha256: hex::encode(m.meta_sha256),
    })
}

/// One resolved output stream (a tap of a channel).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedStream {
    /// Stream id.
    pub id: String,
    /// `virtual_receiver` or `antenna_port`.
    pub tap: String,
    /// Receiver or antenna-port name.
    pub entity: String,
    /// Receiver entity id (noise key), 0 for antenna ports.
    pub entity_id: u32,
    /// Channel index within the receiver.
    pub channel_index: u16,
    /// Platform name (its trajectory carries the antenna).
    pub platform: String,
    /// The mount of the antenna (absent: the platform origin, isotropic).
    pub mount: Option<String>,
    /// ECEF position of the platform at truth time 0 (or its trajectory start), m.
    pub position_ecef_m: [f64; 3],
    /// Centre, µHz.
    pub center_uhz: i64,
    /// Render rate numerator.
    pub rate_num: u64,
    /// Render rate denominator.
    pub rate_den: u64,
    /// Block length, samples at the render rate.
    pub block_len: u64,
    /// Samples at the render rate.
    pub sample_count: u64,
    /// H_rx or B_out.
    pub response: ResolvedResponse,
    /// Accumulator full scale, volts.
    pub full_scale_volts: f64,
    /// Sampling-instant offset, ps (virtual receiver only).
    pub clock_offset_ps: i64,
    /// Receiver chain (virtual receiver only).
    pub chain: Option<ResolvedChain>,
    /// `ci16_le` or `cf32_le`.
    pub format: String,
    /// SigMF sinks.
    pub sinks: Vec<String>,
}

/// The resolved geoid model.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(tag = "model", rename_all = "snake_case")]
pub enum ResolvedGeoid {
    /// No grid configured: N = 0 (MSL is the ellipsoid). The manifest carries
    /// [`ZERO_GEOID_WARNING`].
    Zero,
    /// A GeographicLib PGM grid.
    Grid {
        /// Absolute path it was read from.
        path: String,
        /// File length, bytes.
        byte_len: u64,
        /// File SHA-256, hex.
        sha256: String,
        /// Columns.
        width: usize,
        /// Rows.
        height: usize,
        /// Header `Offset`, m.
        offset_m: f64,
        /// Header `Scale`, m per count.
        scale_m: f64,
        /// Interpolation (`bilinear`).
        interpolation: String,
    },
}

/// The resolved Earth model.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedWorld {
    /// Geoid.
    pub geoid: ResolvedGeoid,
    /// Sea-level pressure offset from 1013.25 hPa, Pa.
    pub pressure_offset_pa: f64,
    /// Terrain tiles, or the explicit smooth-Earth fallback (since resolver 11,
    /// contracts §25).
    pub terrain: crate::terrain::ResolvedTerrain,
}

/// The run-manifest warning when no geoid grid is configured.
pub const ZERO_GEOID_WARNING: &str =
    "no geoid grid configured: geoid height is 0 everywhere (MSL heights are ellipsoid heights)";

/// Warnings a run with this resolved scenario records in its manifest.
pub fn resolution_warnings(resolved: &ResolvedScenario) -> Vec<String> {
    let mut w = Vec::new();
    if resolved.world.geoid == ResolvedGeoid::Zero {
        w.push(ZERO_GEOID_WARNING.to_owned());
    }
    if resolved.world.terrain == crate::terrain::ResolvedTerrain::SmoothEarth {
        w.push(crate::terrain::SMOOTH_EARTH_WARNING.to_owned());
    }
    w
}

/// A scenario with every default filled in. Its canonical JSON hash identifies the run
/// configuration in the manifest.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedScenario {
    /// Indices of relays in upstream-first order.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub relay_order: Vec<usize>,
    /// Conservative extra reservation for the longest relay chain.
    pub relay_lead_ps: i64,
    /// Resolution rules version.
    pub resolver_version: u32,
    /// Scenario name.
    pub name: String,
    /// Epoch, POSIX seconds.
    pub epoch_unix_seconds: i64,
    /// Epoch nanoseconds.
    pub epoch_nanos: u32,
    /// Seed.
    pub seed: u64,
    /// Rendered duration, ps.
    pub duration_ps: i64,
    /// Block length, ps.
    pub block_ps: i64,
    /// Total pipeline latency bound, or automatic sizing from the filter support.
    pub latency_budget_ps: Option<i64>,
    /// Required-sink deadline relative to scheduled release, in ps.
    pub delivery_timeout_ps: i64,
    /// Earth model.
    pub world: ResolvedWorld,
    /// Absent for legacy free-space propagation, with or without terrain.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub propagation: Option<crate::propagation::ResolvedPropagation>,
    /// Optional physical delays and broadcast corrections.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub atmosphere: Option<crate::atmosphere::ResolvedAtmosphere>,
    /// The GPS constellation, whose satellites are also platforms and emitters
    /// (resolver 19).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gnss: Option<crate::gnss::ResolvedGnss>,
    /// Antenna definitions, in file order.
    pub antennas: Vec<ResolvedAntenna>,
    /// Platforms, in file order, with their trajectory fingerprints, mounts and
    /// airframes.
    pub platforms: Vec<ResolvedPlatform>,
    /// Emitters, in file order.
    pub emitters: Vec<ResolvedEmitter>,
    /// Streams: receiver channels in file order, then antenna ports.
    pub streams: Vec<ResolvedStream>,
    /// Entity-state snapshot interval of the truth log, ps.
    pub truth_state_interval_ps: i64,
    /// Consumer-knowledge settings and the drawn survey errors (since resolver 7;
    /// absent when the scenario has no `survey_error`, so earlier resolved scenarios
    /// serialize unchanged).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub consumer_knowledge: Option<ResolvedKnowledge>,
    /// Receiver clock profiles (contracts §3; only receivers with a `clock`,
    /// `timestamp` or `lo` table).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub receiver_clocks: Vec<crate::clocks::ResolvedReceiverClock>,
    /// Network sinks (`zmq_framed`, `vita49`, `zmq_preview`; contracts §7).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub network_sinks: Vec<ResolvedSink>,
    /// Radios and the antenna ports they transmit (contracts §27; resolver 13).
    /// Omitted without `[hil]`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hil: Option<crate::hil::ResolvedHil>,
    /// The library items the scenario used and the identity of its expanded form
    /// (contracts §20; since resolver 10, absent when no item was used, so a scenario
    /// without library references serializes as before apart from the version).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub library: Option<ResolvedLibrary>,
    /// The built trajectories by platform name. Not serialized: they are derived from
    /// the scenario and the Earth model, and [`ResolvedPlatform::trajectory_sha256`]
    /// identifies each one in the canonical form.
    #[serde(skip)]
    pub trajectories: Trajectories,
    /// The loaded pattern grids. Not serialized: the antennas' file identities are.
    #[serde(skip)]
    pub grids: Grids,
    /// The run's altitude model (geoid and local pressure), for Mode C. Not
    /// serialized: [`Self::world`] identifies it.
    #[serde(skip)]
    pub altitude: AltitudeModel,
    /// The ground under ground platforms and AGL heights (terrain, or the ellipsoid).
    /// Not serialized: `world.terrain` identifies it.
    #[serde(skip)]
    pub ground: crate::terrain::RunGround,
}

impl ResolvedScenario {
    /// Applies `f` to the path of every external input file the scenario records: IQ
    /// recordings (data and metadata), the geoid grid, pattern grids and airframe files,
    /// which are the paths [`crate::offline::asset_registry`] registers. Library items
    /// keep their paths out of the resolved scenario and are not mapped. A relocated
    /// replay from a bundle (contracts §22) uses this to compare a scenario resolved
    /// inside the bundle with the run's record.
    pub(crate) fn map_input_paths(&mut self, f: &mut dyn FnMut(&str) -> String) {
        for e in &mut self.emitters {
            if let Some(src) = &mut e.source
                && src.rx.is_none()
                && src.generator.is_none()
            {
                src.data_path = f(&src.data_path);
                src.meta_path = f(&src.meta_path);
            }
        }
        if let ResolvedGeoid::Grid { path, .. } = &mut self.world.geoid {
            *path = f(path);
        }
        self.world.terrain.map_input_paths(f);
        if let Some(crate::atmosphere::ResolvedIonosphere::Ionex { path, .. }) =
            self.atmosphere.as_mut().and_then(|a| a.ionosphere.as_mut())
        {
            *path = f(path);
        }
        if let Some(g) = &mut self.gnss {
            g.path = f(&g.path);
        }
        if let Some(hil) = &mut self.hil {
            for d in &mut hil.devices {
                d.calibration.path = f(&d.calibration.path);
            }
            for table in hil
                .tx
                .iter_mut()
                .flat_map(|t| &mut t.losses)
                .filter_map(|l| l.table.as_mut())
            {
                table.path = f(&table.path);
            }
        }
        if let Some(r) = self
            .propagation
            .as_mut()
            .and_then(|p| p.reflection.as_mut())
            && let crate::propagation::ResolvedMaterial::Table { path, .. } = &mut r.ground
        {
            *path = f(path);
        }
        for a in &mut self.antennas {
            a.model.map_input_paths(f);
        }
        for p in &mut self.platforms {
            if let Some(o) = &mut p.orbit {
                o.path = f(&o.path);
            }
            if let Some(file) = p.airframe.as_mut().and_then(|a| a.file.as_mut()) {
                file.path = f(&file.path);
            }
        }
    }
}

/// The library items a scenario used (contracts §20).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedLibrary {
    /// Each item, sorted by kind directory and name.
    pub items: Vec<ResolvedLibraryItem>,
    /// SHA-256 of the expanded scenario's canonical JSON (`run/expanded_scenario.json`).
    pub expanded_sha256: String,
}

/// One library item by content. Its path is not part of the canonical form, so a
/// replay from a bundle with the same bytes resolves to the same scenario; the
/// manifest's asset record carries the path.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedLibraryItem {
    /// Kind directory (`platforms`, `antennas`, `waveforms`, `receivers`, `emitters`).
    pub kind: String,
    /// The name it was referenced by.
    pub name: String,
    /// File length, bytes.
    pub byte_len: u64,
    /// File SHA-256, hex.
    pub sha256: String,
    /// Where it was found.
    #[serde(skip)]
    pub path: String,
}

/// Consumer-knowledge settings (contracts §18.2).
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedKnowledge {
    /// Survey-error standard deviation per east, north and up axis, m.
    pub survey_error_m: f64,
    /// The error drawn for each SSR interrogator, in emitter order.
    pub survey_offsets: Vec<SurveyOffset>,
}

/// The survey error added to one interrogator's position in the consumer-knowledge
/// file.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct SurveyOffset {
    /// The interrogator emitter.
    pub emitter: String,
    /// East, north and up error at the antenna phase centre, m.
    pub enu_m: [f64; 3],
}

/// Draws an interrogator's survey error: three Gaussian components of standard
/// deviation `sigma_m` from Philox (seed, the interrogator's entity id,
/// `StreamKind::SurveyError`, instance 0), counter 0 for east and north and counter 1
/// for up. The noise samples have unit complex power (each component variance ½), so
/// each component is scaled by √2·σ.
pub fn survey_offset(seed: u64, entity: u32, sigma_m: f64) -> [f64; 3] {
    let stream = iqsim_core::NoiseStream::new(
        seed,
        entity,
        iqsim_core::StreamId::new(iqsim_core::StreamKind::SurveyError, 0),
    );
    let (e, n) = stream.sample(iqsim_core::SampleIndex::new(0));
    let (u, _) = stream.sample(iqsim_core::SampleIndex::new(1));
    let k = core::f64::consts::SQRT_2 * sigma_m;
    [f64::from(e) * k, f64::from(n) * k, f64::from(u) * k]
}

/// The run's trajectories by platform name. Equality compares the names only; the
/// fingerprints in [`ResolvedScenario::platforms`] compare the content.
#[derive(Clone, Debug, Default)]
pub struct Trajectories(pub BTreeMap<String, Arc<dyn Trajectory>>);

impl PartialEq for Trajectories {
    fn eq(&self, other: &Self) -> bool {
        self.0.keys().eq(other.0.keys())
    }
}

/// Verified orbital elements used for a trajectory.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct OrbitFile {
    /// Absolute file name.
    pub path: String,
    /// TLE or OMM JSON.
    pub format: String,
    /// Input size in bytes.
    pub byte_len: u64,
    /// Hex digest of the original input.
    pub sha256: String,
}

/// One resolved platform.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ResolvedPlatform {
    /// File used by the SGP4 trajectory.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub orbit: Option<OrbitFile>,
    /// Name.
    pub name: String,
    /// Trajectory kind: `static`, `maneuvers`, `route`, `track`, `sgp4`, `ground` or
    /// `gps` (a satellite of the `[gnss]` section).
    pub kind: String,
    /// Trajectory span start, ps (absent: unbounded).
    pub span_start_ps: Option<i64>,
    /// Trajectory span end, ps (absent: unbounded).
    pub span_end_ps: Option<i64>,
    /// Knots (jerk discontinuities) from the evaluated start to the run end.
    pub knots: u64,
    /// SHA-256 over the states at the evaluated start, every knot and the run end
    /// (module docs).
    pub trajectory_sha256: String,
    /// Antenna mounts.
    pub mounts: Vec<ResolvedMount>,
    /// Airframe blockage primitives.
    pub airframe: Option<ResolvedAirframe>,
}

/// Lookback before a trajectory start that light time may evaluate (prompt 9).
const FINGERPRINT_LOOKBACK_PS: i64 = 1_000_000_000_000;

/// The platform record: span, knot count, and the fingerprint
/// `SHA-256("iqsim.trajectory-fingerprint.v1\0" ‖ for each instant: ps (i64 LE) ‖
/// position, velocity, acceleration, q_ecef_body (w, x, y, z), angular rate as f64
/// bits LE)` over the instants max(span start, −1 s), every knot up to the run end,
/// and the run end.
fn resolved_platform(
    name: &str,
    kind: &str,
    t: &dyn Trajectory,
    until: TruthTime,
) -> Result<ResolvedPlatform, ResolveError> {
    let span = t.span();
    let from = span
        .start
        .unwrap_or(TruthTime::MIN)
        .max(TruthTime::from_ps(-FINGERPRINT_LOOKBACK_PS));
    let to = span.end.unwrap_or(TruthTime::MAX).min(until);
    let knots = t.knots(from, to);
    let mut h = Sha256::new();
    h.update(b"iqsim.trajectory-fingerprint.v1\0");
    let mut instants = vec![from];
    instants.extend(knots.iter().copied().filter(|&k| k > from && k < to));
    instants.push(to);
    for at in instants {
        let st = t
            .state_at(at)
            .map_err(|e| ResolveError(format!("platform \"{name}\": {e}")))?;
        h.update(at.as_ps().to_le_bytes());
        let q = st.q_ecef_body;
        for v in [
            st.position.x,
            st.position.y,
            st.position.z,
            st.velocity.x,
            st.velocity.y,
            st.velocity.z,
            st.acceleration.x,
            st.acceleration.y,
            st.acceleration.z,
            q.w,
            q.x,
            q.y,
            q.z,
            st.angular_rate_body.x,
            st.angular_rate_body.y,
            st.angular_rate_body.z,
        ] {
            h.update(v.to_bits().to_le_bytes());
        }
    }
    Ok(ResolvedPlatform {
        orbit: None,
        name: name.to_owned(),
        kind: kind.to_owned(),
        span_start_ps: span.start.map(TruthTime::as_ps),
        span_end_ps: span.end.map(TruthTime::as_ps),
        knots: knots.len() as u64,
        trajectory_sha256: hex::encode(h.finalize()),
        mounts: Vec::new(),
        airframe: None,
    })
}

/// Receiver entity id from its name (module docs).
pub fn entity_id(name: &str) -> u32 {
    let mut h = Sha256::new();
    h.update(b"iqsim.entity.v1\0");
    h.update(name.as_bytes());
    let d = h.finalize();
    u32::from_le_bytes([d[0], d[1], d[2], d[3]])
}

/// `num·10⁶/den` floored: a rate in µHz.
fn rate_uhz(rate: SampleRate) -> i64 {
    (i128::from(rate.num()) * 1_000_000 / i128::from(rate.den())) as i64
}

/// Samples in `ps` at `rate`, exactly, or an error.
fn exact_samples(ps: i64, rate: SampleRate, what: &str) -> Result<u64, ResolveError> {
    let n = i128::from(ps) * i128::from(rate.num());
    let d = i128::from(rate.den()) * 1_000_000_000_000;
    if n % d != 0 {
        return err(format!(
            "{what}: the block is not a whole number of samples"
        ));
    }
    u64::try_from(n / d).map_err(|_| ResolveError(format!("{what}: block too long")))
}

fn response(
    bandwidth: Frequency,
    rate: SampleRate,
    detail: &ResponseDetail,
) -> Result<ResolvedResponse, ResolveError> {
    let stop = detail
        .stopband
        .as_ref()
        .map_or(rate_uhz(rate), |s| s.get_ref().as_micro_hz());
    let atten = match &detail.attenuation {
        Some(a) => {
            let mdb = libm::round(a.get_ref().db() * 1000.0);
            if !(20_000.0..=200_000.0).contains(&mdb) {
                return err("stopband attenuation must be 20 to 200 dB");
            }
            mdb as u32
        }
        None => DEFAULT_ATTENUATION_MDB,
    };
    Ok(ResolvedResponse {
        passband_edge_uhz: bandwidth.as_micro_hz() / 2,
        stopband_edge_uhz: stop / 2,
        stopband_atten_mdb: atten,
        group_delay_ps: detail
            .group_delay
            .as_ref()
            .map_or(0, |d| d.get_ref().get().as_ps()),
    })
}

/// A resolved network sink (contracts §7). Defaults are filled in.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct ResolvedSink {
    /// Sink name.
    pub name: String,
    /// `zmq_framed`, `vita49` or `zmq_preview`.
    pub kind: String,
    /// `ci16_le` or `cf32_le`.
    pub format: String,
    /// Bind address (ZMQ) or UDP destination (`udp://ip:port`).
    pub endpoint: String,
    /// `zmq_framed`: required consumers, in order.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub consumers: Vec<String>,
    /// `zmq_framed`: unacknowledged block window per session.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub window_blocks: Option<u32>,
    /// `zmq_framed`: unacknowledged byte window per session.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub window_bytes: Option<u64>,
    /// `zmq_framed`: READY wait, ps.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub startup_timeout_ps: Option<i64>,
    /// `zmq_framed`: offline acknowledgement wait, ps.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub operation_timeout_ps: Option<i64>,
    /// `vita49`: path MTU, bytes.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mtu: Option<u16>,
    /// `vita49`: local send address.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bind: Option<String>,
    /// `vita49`: context cadence, ps.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub context_interval_ps: Option<i64>,
    /// `zmq_preview`: publisher high-water mark in blocks.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub queue_blocks: Option<u32>,
}

/// Resolves every network sink of the scenario, in declaration order.
fn resolve_network_sinks(scenario: &Scenario) -> Result<Vec<ResolvedSink>, ResolveError> {
    let mut out = Vec::new();
    for k in &scenario.sinks {
        let kind = match k.kind {
            SinkKind::Sigmf => continue,
            SinkKind::ZmqFramed => "zmq_framed",
            SinkKind::Vita49 => "vita49",
            SinkKind::ZmqPreview => "zmq_preview",
        };
        let owner = format!("sink \"{}\"", k.name.as_str());
        let endpoint = k
            .endpoint
            .as_ref()
            .ok_or_else(|| ResolveError(format!("{owner}: needs an endpoint")))?
            .get_ref()
            .clone();
        macro_rules! ps {
            ($d:expr) => {
                $d.as_ref().map(|x| x.get_ref().get().as_ps())
            };
        }
        let framed = k.kind == SinkKind::ZmqFramed;
        let vita = k.kind == SinkKind::Vita49;
        out.push(ResolvedSink {
            name: k.name.as_str().to_owned(),
            kind: kind.to_owned(),
            format: match k.format {
                SampleFormatSpec::Ci16Le => "ci16_le",
                SampleFormatSpec::Cf32Le => "cf32_le",
            }
            .to_owned(),
            endpoint,
            consumers: k
                .consumers
                .iter()
                .flatten()
                .map(|c| c.as_str().to_owned())
                .collect(),
            window_blocks: framed.then(|| k.window_blocks.as_ref().map_or(8, |w| *w.get_ref())),
            window_bytes: framed
                .then(|| k.window_bytes.as_ref().map_or(64 << 20, |w| *w.get_ref())),
            startup_timeout_ps: framed
                .then(|| ps!(k.startup_timeout).unwrap_or(30_000_000_000_000)),
            operation_timeout_ps: framed
                .then(|| ps!(k.operation_timeout).unwrap_or(30_000_000_000_000)),
            mtu: vita.then(|| k.mtu.as_ref().map_or(1500, |m| *m.get_ref())),
            bind: vita.then(|| {
                k.bind
                    .as_ref()
                    .map_or_else(|| "0.0.0.0:0".to_owned(), |b| b.get_ref().clone())
            }),
            context_interval_ps: vita.then(|| ps!(k.context_interval).unwrap_or(1_000_000_000_000)),
            queue_blocks: (k.kind == SinkKind::ZmqPreview)
                .then(|| k.queue_blocks.as_ref().map_or(16, |q| *q.get_ref())),
        });
    }
    Ok(out)
}

fn format_of(
    scenario: &Scenario,
    sinks: &[iqsim_scenario::Ident],
    owner: &str,
) -> Result<(String, Vec<String>), ResolveError> {
    let mut format: Option<SampleFormatSpec> = None;
    let mut names = Vec::new();
    for s in sinks {
        let Some(sink) = scenario
            .sinks
            .iter()
            .find(|k| k.name.as_str() == s.as_str())
        else {
            return err(format!("{owner}: unknown sink \"{}\"", s.as_str()));
        };
        if format.is_some_and(|f| f != sink.format) {
            return err(format!(
                "{owner}: its sinks ask for different sample formats"
            ));
        }
        format = Some(sink.format);
        names.push(s.as_str().to_owned());
    }
    let f = match format.unwrap_or_default() {
        SampleFormatSpec::Ci16Le => "ci16_le",
        SampleFormatSpec::Cf32Le => "cf32_le",
    };
    Ok((f.to_owned(), names))
}

/// Resolves a parsed, lint-clean scenario. Relative input paths are taken from
/// `base`, the scenario file's directory.
pub fn resolve(scenario: &Scenario, base: &Path) -> Result<ResolvedScenario, ResolveError> {
    let Some(render) = &scenario.render else {
        return err("`sim run` needs a [render] table with a duration");
    };
    let duration_ps = render.duration.get_ref().get().as_ps();
    let block_ps = render
        .block
        .as_ref()
        .map_or(DEFAULT_BLOCK_PS, |b| b.get_ref().get().as_ps());
    if duration_ps <= 0 || block_ps <= 0 {
        return err("render duration and block must be positive");
    }
    let relay_order = scenario
        .relay_order()
        .map_err(|(_, why)| ResolveError(why))?;
    let mut relays = BTreeMap::new();
    let mut leads = BTreeMap::new();
    for &i in &relay_order {
        let e = &scenario.emitters[i];
        let cfg = crate::relay::Config::resolve(e.relay.as_ref().unwrap())?;
        let upstream = cfg
            .inputs
            .iter()
            .filter_map(|s| leads.get(s))
            .copied()
            .max()
            .unwrap_or(0);
        let total = cfg
            .lead_ps
            .checked_add(upstream)
            .ok_or_else(|| ResolveError("relay latency overflow".into()))?;
        leads.insert(e.name.as_str().to_owned(), total);
        relays.insert(e.name.as_str(), cfg);
    }
    let relay_lead_ps = leads.values().copied().max().unwrap_or(0);
    let (world, model, ground) = resolve_world(scenario, base)?;
    let atmosphere = crate::atmosphere::resolve_atmosphere(scenario, base, &model)
        .map_err(|d| ResolveError(d.message))?;
    let propagation = crate::propagation::resolve_propagation(scenario, base)
        .map_err(|d| ResolveError(d.message))?;
    let (mut antennas, grids) = resolve_antennas(scenario, base)?;
    // Every trajectory, built until the last instant the run evaluates (a plan that
    // ends earlier continues straight and level), with a fingerprint of what it
    // evaluates to. The last block is fitted whole and a clock offset moves sampling
    // instants later (review fix: extending to the nominal duration left the final
    // block's tail outside the span), so the margin is one block plus the largest
    // clock offset plus 1 ms.
    let clock_margin = scenario
        .receivers
        .iter()
        .flat_map(|r| &r.channels)
        .filter(|c| c.clock.model == ClockModel::FixedOffset)
        .filter_map(|c| c.clock.offset.as_ref().map(|o| o.get_ref().get().as_ps()))
        .fold(0_i64, i64::max);
    // Receiver clock profiles (prompt 15). Behavior runs to the latest horizon of any
    // stream, and records arrivals at every receiver up to it, so each oscillator's
    // table covers the run plus every receiver's fixed offsets, plus the most any
    // oscillator can lag (|y| < 2⁻⁹, bounded by 2⁻⁸ of that), plus a margin.
    let mut receiver_clocks = Vec::new();
    for r in &scenario.receivers {
        if let Some(rc) =
            crate::clocks::resolve_receiver_clock(r, entity_id(r.name.as_str()), scenario.seed, 0)?
        {
            receiver_clocks.push(rc);
        }
    }
    let fixed_offsets = receiver_clocks
        .iter()
        .map(|rc| rc.offset_ps)
        .fold(0_i64, i64::max)
        .checked_add(clock_margin)
        .ok_or_else(|| ResolveError("receiver clock offsets overflow truth time".to_owned()))?;
    let clock_base = duration_ps
        .checked_add(block_ps.saturating_mul(2))
        .and_then(|t| t.checked_add(fixed_offsets))
        .ok_or_else(|| ResolveError("the run end overflows truth time".to_owned()))?;
    let span = clock_base
        .checked_add(clock_base / 256)
        .and_then(|t| t.checked_add(crate::clocks::CLOCK_SPAN_MARGIN_PS))
        .ok_or_else(|| ResolveError("the run end overflows truth time".to_owned()))?;
    let mut clock_margin = clock_margin;
    for rc in &mut receiver_clocks {
        rc.span_ps = span;
        let r = scenario
            .receivers
            .iter()
            .find(|r| r.name.as_str() == rc.receiver)
            .expect("resolved from this receiver");
        let max_channel_offset = r
            .channels
            .iter()
            .filter(|c| c.clock.model == ClockModel::FixedOffset)
            .filter_map(|c| c.clock.offset.as_ref().map(|o| o.get_ref().get().as_ps()))
            .fold(0_i64, i64::max);
        let (lo, _) = rc.oscillator(scenario.seed)?.time_error_range_ps();
        clock_margin = clock_margin.max(
            rc.offset_ps
                .saturating_add(max_channel_offset)
                .saturating_sub(lo.min(0)),
        );
    }
    let mut network_sinks = resolve_network_sinks(scenario)?;
    let hil = crate::hil::resolve_for_run(scenario, base)?;
    // Behavior's link queries look further (review fix): an emission made before the
    // final behavior horizon (last block end plus a filter lead) is queried at the end
    // of its last pulse plus the light time. With scheduled emitters the trajectories
    // also cover the longest pulse plus BEHAVIOR_SPAN_MARGIN_PS.
    let behavior_margin = scenario
        .emitters
        .iter()
        .filter_map(|e| e.pulse.as_ref())
        .map(|p| {
            p.width
                .get_ref()
                .get()
                .as_ps()
                .max(0)
                .saturating_add(
                    p.fall
                        .as_ref()
                        .map_or(DEFAULT_EDGE_PS, |f| f.get_ref().get().as_ps())
                        .max(0),
                )
                .saturating_add(BEHAVIOR_SPAN_MARGIN_PS)
        })
        .chain(
            scenario
                .emitters
                .iter()
                .filter(|e| e.ssr_interrogator.is_some() || e.mode_ac_transponder.is_some())
                .map(|_| {
                    iqsim_waveform::mode_ac::MAX_REPLY_SPAN_PS
                        .max(iqsim_waveform::mode_ac::MAX_INTERROGATION_SPAN_PS)
                        .saturating_add(BEHAVIOR_SPAN_MARGIN_PS)
                }),
        )
        .chain(
            scenario
                .emitters
                .iter()
                .filter_map(|e| e.radar.as_ref())
                .map(|r| {
                    BEHAVIOR_SPAN_MARGIN_PS.saturating_add(
                        r.chip
                            .get()
                            .as_ps()
                            .saturating_mul(r.code.len() as i64)
                            .max(0),
                    )
                }),
        )
        .chain(
            scenario
                .emitters
                .iter()
                .filter(|e| e.mode_s.is_some() || e.dme.is_some())
                .map(|_| BEHAVIOR_SPAN_MARGIN_PS + 120_000_000),
        )
        .max()
        .unwrap_or(0);
    let until = TruthTime::from_ps(
        duration_ps
            .checked_add(block_ps)
            .and_then(|t| t.checked_add(clock_margin))
            .and_then(|t| t.checked_add(1_000_000_000))
            .and_then(|t| t.checked_add(behavior_margin))
            .and_then(|t| t.checked_add(relay_lead_ps))
            // Held propagation queries the far endpoint of the final survey interval.
            .and_then(|t| {
                t.checked_add(if propagation.is_some() {
                    crate::geometry::TERRAIN_UPDATE_PS
                } else {
                    0
                })
            })
            .ok_or_else(|| ResolveError("the run end overflows truth time".to_owned()))?,
    );
    let mut platforms = Vec::new();
    let mut trajectories = Trajectories::default();
    for p in &scenario.platforms {
        let name = p.name.as_str().to_owned();
        let mut file = None;
        let t: Arc<dyn Trajectory> = if p.trajectory.kind == TrajectoryKind::Sgp4 {
            let (format, input) = match (&p.trajectory.tle, &p.trajectory.omm) {
                (Some(t), None) => ("tle", t),
                (None, Some(t)) => ("omm-json", t),
                _ => return err(format!("platform {name}: supply a tle or omm file")),
            };
            let error =
                |why: String| ResolveError(format!("platform {name} orbital elements: {why}"));
            let path = std::path::absolute(base.join(input.get_ref()))
                .map_err(|e| error(e.to_string()))?;
            check_input(&path, &name)?;
            let text = std::fs::read_to_string(&path).map_err(|e| error(e.to_string()))?;
            let parse = if format == "tle" {
                iqsim_geo::orbit::Orbit::tle
            } else {
                iqsim_geo::orbit::Orbit::omm
            };
            let orbit = parse(
                &text,
                scenario.epoch.unix_seconds(),
                scenario.epoch.nanosecond(),
            )
            .map_err(|e| error(e.to_string()))?;
            file = Some(OrbitFile {
                path: path
                    .to_str()
                    .ok_or_else(|| error("expected UTF-8 path".into()))?
                    .to_owned(),
                format: format.into(),
                byte_len: text.len() as u64,
                sha256: hex::encode(Sha256::digest(text.as_bytes())),
            });
            Arc::new(orbit)
        } else {
            crate::trajectory::build_until(p, &model, ground.ground(), until)?
        };
        let kind = match p.trajectory.kind {
            TrajectoryKind::Static => "static",
            TrajectoryKind::Maneuvers => "maneuvers",
            TrajectoryKind::Route => "route",
            TrajectoryKind::Track => "track",
            TrajectoryKind::Sgp4 => "sgp4",
            TrajectoryKind::Ground => "ground",
        };
        let mut rp = resolved_platform(&name, kind, &*t, until)?;
        rp.orbit = file;
        rp.mounts = resolve_mounts(p);
        rp.airframe = resolve_airframe(p, base)?;
        platforms.push(rp);
        trajectories.0.insert(name, t);
    }
    let constellation =
        crate::gnss::resolve_gnss(scenario, base, until).map_err(|d| ResolveError(d.message))?;
    if let Some(c) = &constellation {
        antennas.push(c.antenna.clone());
        for s in &c.gnss.satellites {
            let mut rp = resolved_platform(&s.name, "gps", &*s.orbit, until)?;
            rp.mounts.push(c.mount.clone());
            platforms.push(rp);
            let orbit: Arc<dyn Trajectory> = Arc::clone(&s.orbit) as _;
            trajectories.0.insert(s.name.clone(), orbit);
        }
    }
    let position_of = |name: &str, owner: &str| -> Result<[f64; 3], ResolveError> {
        let t = trajectories
            .0
            .get(name)
            .ok_or_else(|| ResolveError(format!("{owner}: unknown platform \"{name}\"")))?;
        let at = t
            .span()
            .start
            .unwrap_or(TruthTime::EPOCH)
            .max(TruthTime::EPOCH);
        let st = t
            .state_at(at)
            .map_err(|e| ResolveError(format!("{owner}: platform \"{name}\": {e}")))?;
        Ok([st.position.x, st.position.y, st.position.z])
    };

    let mut emitters = Vec::new();
    let mut live = false;
    for e in &scenario.emitters {
        let owner = format!("emitter \"{}\"", e.name.as_str());
        let waveform = e.waveform.as_str();
        let behavior = e.behavior.as_str();
        let intervals_ps = e
            .radar_intervals()
            .map_err(|msg| ResolveError(format!("{owner}: {msg}")))?;
        let radar = e.radar.as_ref().map(|r| ResolvedRadar {
            chip_ps: r.chip.get().as_ps(),
            code: r.code.clone(),
            intervals_ps,
            scan_period_ps: r.scan_period.map(|d| d.get().as_ps()),
            start_azimuth_deg: r.start_azimuth.map_or(0., |a| a.degrees()),
        });
        e.check_dme(&scenario.emitters)
            .map_err(|msg| ResolveError(format!("{owner}: {msg}")))?;
        let allowed = e.allowed_waveforms();
        if !allowed.contains(&waveform) {
            return err(format!(
                "{owner}: behavior \"{behavior}\" with waveform \"{waveform}\" is not available. Choose a built-in behavior and a compatible waveform ({})",
                allowed.join(", ")
            ));
        }
        e.check_modulation()
            .map_err(|msg| ResolveError(format!("{owner}: {msg}")))?;
        if (waveform == "multitone") != e.multitone.is_some() {
            return err(format!(
                "{owner}: supply multitone exactly for waveform multitone"
            ));
        }
        let source = match (&e.iq_file, waveform) {
            (None, "dvb_s2" | "relay" | "multitone" | "am" | "fm" | "psk" | "qam") => {
                let (rate, start, period, generator) = if let Some(r) = &e.relay {
                    (
                        r.sample_rate.get(),
                        None,
                        0,
                        Generator::Relay(
                            relays
                                .remove(e.name.as_str())
                                .ok_or_else(|| ResolveError("missing relay".into()))?,
                        ),
                    )
                } else if let Some(d) = &e.dvb_s2 {
                    let rate = d.symbol_rate.get();
                    let native = SampleRate::from_ratio(
                        rate.num() * u64::from(d.samples_per_symbol),
                        rate.den(),
                    )
                    .map_err(|e| ResolveError(format!("{owner}: {e}")))?;
                    (
                        native,
                        d.start,
                        d.period().map_err(|s| ResolveError(s.into()))?,
                        Generator::DvbS2 {
                            seed: scenario.seed,
                            entity: entity_id(e.name.as_str()),
                            frames: d.frames,
                            pilots: d.pilots,
                            samples_per_symbol: d.samples_per_symbol,
                            rolloff: d.rolloff,
                        },
                    )
                } else if let Some(a) = &e.analog {
                    let g = if waveform == "am" {
                        Generator::Am(a.index)
                    } else {
                        Generator::Fm(a.index)
                    };
                    (a.sample_rate.get(), a.start, a.period_samples, g)
                } else if let Some(d) = &e.digital {
                    let g = Generator::Digital {
                        qam: waveform == "qam",
                        order: d.order,
                        symbols: d.symbols.clone(),
                        samples_per_symbol: d.samples_per_symbol,
                        rolloff: d.rolloff,
                    };
                    (
                        d.sample_rate.get(),
                        d.start,
                        d.samples_per_symbol * d.symbols.len() as u32,
                        g,
                    )
                } else {
                    let m = e.multitone.as_ref().expect("checked above");
                    m.check()
                        .map_err(|msg| ResolveError(format!("{owner}: {msg}")))?;
                    (
                        m.sample_rate.get(),
                        m.start,
                        m.period_samples,
                        Generator::Multitone(m.bins.clone()),
                    )
                };
                Some(ResolvedIqSource {
                    generator: Some(generator),
                    sample_count: if e.relay.is_some() {
                        u64::MAX
                    } else {
                        u64::from(period)
                    },
                    start_ps: start.map_or(0, |s| s.get().as_ps()),
                    rx: None,
                    rate_num: rate.num(),
                    rate_den: rate.den(),
                    datatype: "generated".into(),
                    end: if e.relay.is_some() {
                        "zero_pad"
                    } else {
                        "loop"
                    }
                    .into(),
                    normalization: "full_scale".into(),
                    scale: 1.0,
                    // Includes sincos rounding and the ordered sum of up to 64 terms.
                    peak: 1.000001,
                    response: native_response(rate, &owner)?,
                    meta_path: String::new(),
                    data_path: String::new(),
                    data_byte_len: 0,
                    meta_byte_len: 0,
                    data_sha256: String::new(),
                    meta_sha256: String::new(),
                })
            }
            (None, "sdr_rx") => {
                if live || scenario.hil.is_some() {
                    return err("use one sdr_rx emitter per run without HIL TX".to_owned());
                }
                live = true;
                let q = e
                    .sdr_rx
                    .as_ref()
                    .ok_or_else(|| ResolveError(format!("{owner}: missing sdr_rx")))?;
                let rate = q.sample_rate.get();
                let config = crate::rx::Config::resolve(
                    q,
                    e.frequency.get_ref().as_micro_hz(),
                    e.power.get_ref().watts(),
                    duration_ps,
                )?;
                let response = native_response(rate, &owner)?;
                Some(ResolvedIqSource {
                    sample_count: config.samples,
                    data_byte_len: config.samples * 4,
                    generator: None,
                    rx: Some(config),
                    rate_num: rate.num(),
                    rate_den: rate.den(),
                    start_ps: 0,
                    datatype: "ci16_le".into(),
                    end: "zero_pad".into(),
                    normalization: "full_scale".into(),
                    scale: 1.0,
                    peak: std::f64::consts::SQRT_2,
                    response,
                    meta_path: String::new(),
                    data_path: String::new(),
                    meta_byte_len: 0,
                    data_sha256: String::new(),
                    meta_sha256: String::new(),
                })
            }
            (Some(q), "iq_file") => Some(resolve_iq(q, base, &owner)?),
            (
                None,
                "cw"
                | "radar"
                | "dme"
                | "adsb"
                | "mode_s_reply"
                | "pulse"
                | "mode_ac_interrogation"
                | "mode_ac_reply",
            ) => None,
            _ => {
                return err(format!(
                    "{owner}: iq_file must be given exactly for waveform \"iq_file\""
                ));
            }
        };
        let ps = |d: &iqsim_units::Duration| d.get().as_ps();
        let pulse = match (&e.pulse, waveform == "pulse") {
            (Some(p), true) => {
                let width_ps = ps(p.width.get_ref());
                let rise_ps = p.rise.as_ref().map_or(DEFAULT_EDGE_PS, |d| ps(d.get_ref()));
                let fall_ps = p.fall.as_ref().map_or(DEFAULT_EDGE_PS, |d| ps(d.get_ref()));
                if width_ps <= 0
                    || !(0..=width_ps.min(MAX_PULSE_EDGE_PS)).contains(&rise_ps)
                    || !(0..=MAX_PULSE_EDGE_PS).contains(&fall_ps)
                {
                    return err(format!(
                        "{owner}: pulse width must be positive, rise 0 to width and edges 0 to 1 ms"
                    ));
                }
                Some(ResolvedPulse {
                    width_ps,
                    rise_ps,
                    fall_ps,
                })
            }
            (None, false) => None,
            _ => {
                return err(format!(
                    "{owner}: a pulse table goes exactly with waveform \"pulse\""
                ));
            }
        };
        let periodic = match (&e.periodic, behavior) {
            (Some(p), "periodic") => {
                let interval_ps = ps(p.interval.get_ref());
                let start_ps = p.start.as_ref().map_or(0, |d| ps(d.get_ref()));
                if interval_ps <= 0 || start_ps < 0 {
                    return err(format!(
                        "{owner}: periodic interval must be positive and start not negative"
                    ));
                }
                Some(ResolvedPeriodic {
                    interval_ps,
                    start_ps,
                })
            }
            (None, b) if b != "periodic" => None,
            _ => {
                return err(format!(
                    "{owner}: a periodic table goes exactly with behavior \"periodic\""
                ));
            }
        };
        if matches!(waveform, "adsb" | "mode_s_reply") != e.mode_s.is_some() {
            return err(format!(
                "{owner}: supply mode_s exactly for adsb or mode_s_reply"
            ));
        }
        let mode_s_address = e
            .mode_s
            .as_ref()
            .map(|s| s.address())
            .transpose()
            .map_err(|msg| ResolveError(format!("{owner}: {msg}")))?;
        if mode_s_address.is_some()
            && periodic
                .as_ref()
                .is_some_and(|p| p.interval_ps < 120_000_000)
        {
            return err(format!(
                "{owner}: space ADS-B transmissions by at least 120 us"
            ));
        }
        let responder = match (&e.responder, behavior) {
            (Some(r), "responder") => {
                let source = r.source.as_str();
                let pulsed_source = scenario.emitters.iter().any(|x| {
                    x.name.as_str() == source
                        && source != e.name.as_str()
                        && matches!(
                            x.behavior.as_str(),
                            "periodic" | "responder" | "ssr_interrogator" | "mode_ac_transponder"
                        )
                });
                if !pulsed_source || ps(r.delay.get_ref()) < 0 {
                    return err(format!(
                        "{owner}: responder.source must name another pulsed emitter and the delay cannot be negative"
                    ));
                }
                Some(ResolvedResponder {
                    source: source.to_owned(),
                    delay_ps: ps(r.delay.get_ref()),
                    sensitivity_w: r.sensitivity.watts(),
                })
            }
            (None, b) if b != "responder" => None,
            _ => {
                return err(format!(
                    "{owner}: a responder table goes exactly with behavior \"responder\""
                ));
            }
        };
        let entity = entity_id(e.name.as_str());
        let ssr_interrogator = match (&e.ssr_interrogator, behavior) {
            (Some(i), "ssr_interrogator") => Some(resolve_interrogator(e, i, &owner)?),
            (None, b) if b != "ssr_interrogator" => None,
            _ => {
                return err(format!(
                    "{owner}: an ssr_interrogator table goes exactly with behavior \"ssr_interrogator\""
                ));
            }
        };
        let mode_ac_transponder = match (&e.mode_ac_transponder, behavior) {
            (Some(x), "mode_ac_transponder") => Some(resolve_transponder(
                scenario.seed,
                entity,
                scenario,
                e,
                x,
                &owner,
            )?),
            (None, b) if b != "mode_ac_transponder" => None,
            _ => {
                return err(format!(
                    "{owner}: a mode_ac_transponder table goes exactly with behavior \"mode_ac_transponder\""
                ));
            }
        };
        let carrier_uhz = match &mode_ac_transponder {
            Some(x) => x.nominal_carrier_uhz + x.carrier_offset_uhz,
            None => e.frequency.get_ref().as_micro_hz(),
        };
        if let Some(r) = propagation.as_ref().and_then(|p| p.reflection.as_ref()) {
            r.ground
                .at(carrier_uhz)
                .map_err(|e| ResolveError(format!("{owner}: {e}")))?;
        }
        if let Some(other) = emitters
            .iter()
            .find(|x: &&ResolvedEmitter| x.entity_id == entity)
        {
            return err(format!(
                "emitters \"{}\" and \"{}\" hash to the same entity id; rename one",
                other.name,
                e.name.as_str()
            ));
        }
        emitters.push(ResolvedEmitter {
            name: e.name.as_str().to_owned(),
            platform: e.platform.as_str().to_owned(),
            position_ecef_m: position_of(e.platform.as_str(), &owner)?,
            carrier_uhz,
            power_w: e.power.get_ref().watts(),
            mount: e.mount.as_ref().map(|m| m.as_str().to_owned()),
            waveform: waveform.to_owned(),
            source,
            behavior: behavior.to_owned(),
            entity_id: entity,
            radar,
            dme: e.dme,
            mode_s_address,
            pulse,
            periodic,
            responder,
            ssr_interrogator,
            mode_ac_transponder,
        });
    }

    let mut streams = Vec::new();
    let mut ids: Vec<(u32, String)> = Vec::new();
    for r in &scenario.receivers {
        let id = entity_id(r.name.as_str());
        if let Some((_, other)) = ids.iter().find(|(i, _)| *i == id) {
            return err(format!(
                "receivers \"{other}\" and \"{}\" hash to the same entity id; rename one",
                r.name.as_str()
            ));
        }
        ids.push((id, r.name.as_str().to_owned()));
        let profile = receiver_clocks
            .iter()
            .find(|p: &&crate::clocks::ResolvedReceiverClock| p.receiver == r.name.as_str());
        let position = position_of(
            r.platform.as_str(),
            &format!("receiver \"{}\"", r.name.as_str()),
        )?;
        for (ci, c) in r.channels.iter().enumerate() {
            let sid = format!("{}.{}", r.name.as_str(), c.name.as_str());
            let owner = format!("channel \"{sid}\"");
            let rate = c.sample_rate.get_ref().get();
            let resp = response(*c.bandwidth.get_ref(), rate, &c.response)?;
            let front_end = c.front_end.as_ref().map(|f| ResolvedFrontEnd {
                gain_db: f.gain.get_ref().db(),
                noise_figure_db: f.noise_figure.as_ref().map_or(0.0, |n| n.get_ref().db()),
            });
            let adc_fs_w = c
                .adc
                .as_ref()
                .and_then(|a| a.full_scale)
                .map_or(1e-3, |p| p.watts());
            let v_adc = rms_volts(adc_fs_w);
            let quantize = c.adc.as_ref().and_then(|a| a.enabled).unwrap_or(true);
            let adc_bits = quantize.then(|| c.adc.as_ref().and_then(|a| a.bits).unwrap_or(16));
            let decimation = match &c.decimation {
                Some(d) => {
                    if d.factor < 2 {
                        return err(format!("{owner}: decimation factor must be at least 2"));
                    }
                    let out_uhz = rate_uhz(rate) / i64::from(d.factor);
                    let bw = d.bandwidth.map_or(out_uhz * 4 / 5, |b| b.as_micro_hz());
                    let stop = d.stopband.map_or(out_uhz, |b| b.as_micro_hz());
                    let atten = d.attenuation.map_or(DEFAULT_ATTENUATION_MDB, |a| {
                        libm::round(a.db() * 1000.0) as u32
                    });
                    Some(ResolvedDecimation {
                        factor: d.factor,
                        filter: ResolvedResponse {
                            passband_edge_uhz: bw / 2,
                            stopband_edge_uhz: stop / 2,
                            stopband_atten_mdb: atten,
                            group_delay_ps: 0,
                        },
                    })
                }
                None => None,
            };
            let chain = ResolvedChain {
                front_end,
                thermal_noise: c.thermal_noise.unwrap_or(true),
                lo_offset_uhz: {
                    let own = match c.lo.model {
                        LoModel::Ideal => None,
                        LoModel::FixedOffset => Some(
                            c.lo.offset
                                .as_ref()
                                .ok_or_else(|| ResolveError(format!("{owner}: LO offset missing")))?
                                .get_ref()
                                .as_micro_hz(),
                        ),
                    };
                    // An independent receiver LO adds f_c·y to every channel.
                    let independent = profile
                        .filter(|p| p.lo.coupling == "independent" && p.lo.frequency_error_q64 != 0)
                        .map(|p| {
                            crate::clocks::independent_lo_uhz(
                                c.center_frequency.get_ref().as_micro_hz(),
                                p.lo.frequency_error_q64,
                            )
                        });
                    match (own, independent) {
                        (None, None) => None,
                        (a, b) => {
                            Some(a.unwrap_or(0).checked_add(b.unwrap_or(0)).ok_or_else(|| {
                                ResolveError(format!("{owner}: LO offset overflows"))
                            })?)
                        }
                    }
                },
                lo_coupled_uhz: profile
                    .filter(|p| p.lo.coupling == "oscillator" && p.oscillator_is_perturbed())
                    .map(|_| c.center_frequency.get_ref().as_micro_hz()),
                iq: c.iq.as_ref().map(|q| ResolvedIq {
                    gain_imbalance_db: q.gain_imbalance.map_or(0.0, |g| g.db()),
                    phase_skew_deg: q.phase_skew.map_or(0.0, |a| a.degrees()),
                    dc_i_volts: q.dc_i * v_adc,
                    dc_q_volts: q.dc_q * v_adc,
                }),
                decimation,
                agc: c.agc.as_ref().map(|a| ResolvedAgc {
                    target_volts: v_adc * libm::exp10(a.target.map_or(-12.0, |g| g.db()) / 20.0),
                    attack: a.attack.unwrap_or(0.01),
                    step: a.step.unwrap_or(0.01),
                    min_gain_db: a.min_gain.map_or(-40.0, |g| g.db()),
                    max_gain_db: a.max_gain.map_or(40.0, |g| g.db()),
                }),
                adc_full_scale_volts: v_adc,
                adc_bits,
            };
            let g = front_end.map_or(1.0, |f| libm::exp10(f.gain_db / 20.0));
            let (format, sinks) = format_of(scenario, &c.sinks, &owner)?;
            if format == "ci16_le" && adc_bits.is_none() {
                return err(format!("{owner}: ci16_le output needs the ADC enabled"));
            }
            let clock_offset_ps = match c.clock.model {
                ClockModel::Ideal => 0,
                ClockModel::FixedOffset => c
                    .clock
                    .offset
                    .as_ref()
                    .ok_or_else(|| ResolveError(format!("{owner}: clock offset missing")))?
                    .get_ref()
                    .get()
                    .as_ps(),
            };
            streams.push(stream(
                sid,
                "virtual_receiver",
                r.name.as_str(),
                id,
                ci,
                r.platform.as_str(),
                r.mount.as_ref().map(|m| m.as_str().to_owned()),
                position,
                c.center_frequency.get_ref().as_micro_hz(),
                rate,
                block_ps,
                duration_ps,
                resp,
                v_adc / g,
                clock_offset_ps,
                Some(chain),
                format,
                sinks,
            )?);
        }
    }
    for a in &scenario.antenna_ports {
        let owner = format!("antenna port \"{}\"", a.name.as_str());
        let rate = a.sample_rate.get_ref().get();
        let resp = response(*a.bandwidth.get_ref(), rate, &a.response)?;
        let (format, sinks) = format_of(scenario, &a.sinks, &owner)?;
        let v_fs = rms_volts(a.full_scale.map_or(1e-3, |p| p.watts()));
        streams.push(stream(
            a.name.as_str().to_owned(),
            "antenna_port",
            a.name.as_str(),
            0,
            0,
            a.platform.as_str(),
            a.mount.as_ref().map(|m| m.as_str().to_owned()),
            position_of(a.platform.as_str(), &owner)?,
            a.center_frequency.get_ref().as_micro_hz(),
            rate,
            block_ps,
            duration_ps,
            resp,
            v_fs,
            0,
            None,
            format,
            sinks,
        )?);
    }
    // Every radio of the run is one required sink, `hil.tx` (kind `uhd_tx`; the dot
    // keeps it apart from scenario names), attached to each transmitted port, so the
    // ports render and record like any other output (contracts §27).
    if let Some(h) = &hil {
        network_sinks.push(ResolvedSink {
            name: crate::hil::HIL_SINK.to_owned(),
            kind: "uhd_tx".to_owned(),
            format: "ci16_le".to_owned(),
            endpoint: "uhd".to_owned(),
            consumers: Vec::new(),
            window_blocks: None,
            window_bytes: None,
            startup_timeout_ps: None,
            operation_timeout_ps: None,
            mtu: None,
            bind: None,
            context_interval_ps: None,
            queue_blocks: None,
        });
        for t in &h.tx {
            if let Some(stream) = streams
                .iter_mut()
                .find(|x| x.tap == "antenna_port" && x.id == t.stream)
            {
                if stream.format != "ci16_le" {
                    return err(format!(
                        "antenna port \"{}\": a transmitted port streams ci16_le",
                        t.stream
                    ));
                }
                if !stream.sinks.iter().any(|k| k == crate::hil::HIL_SINK) {
                    stream.sinks.push(crate::hil::HIL_SINK.to_owned());
                }
            }
        }
    }
    let gnss = constellation.map(|c| {
        emitters.extend(c.emitters);
        c.gnss
    });
    let consumer_knowledge = scenario.consumer_knowledge.survey_error.as_ref().map(|e| {
        let sigma = e.get_ref().meters();
        ResolvedKnowledge {
            survey_error_m: sigma,
            survey_offsets: emitters
                .iter()
                .filter(|x: &&ResolvedEmitter| x.ssr_interrogator.is_some())
                .map(|x| SurveyOffset {
                    emitter: x.name.clone(),
                    enu_m: survey_offset(scenario.seed, x.entity_id, sigma),
                })
                .collect(),
        }
    });
    Ok(ResolvedScenario {
        relay_order,
        relay_lead_ps,
        resolver_version: RESOLVER_VERSION,
        name: scenario.metadata.name.get_ref().clone(),
        epoch_unix_seconds: scenario.epoch.unix_seconds(),
        epoch_nanos: scenario.epoch.nanosecond(),
        seed: scenario.seed,
        duration_ps,
        block_ps,
        latency_budget_ps: render
            .latency_budget
            .as_ref()
            .map(|d| d.get_ref().get().as_ps()),
        delivery_timeout_ps: render
            .delivery_timeout
            .as_ref()
            .map_or(50_000_000_000, |d| d.get_ref().get().as_ps()),
        world,
        propagation,
        atmosphere,
        gnss,
        antennas,
        platforms,
        emitters,
        streams,
        truth_state_interval_ps: scenario
            .truth
            .state_interval
            .as_ref()
            .map_or(DEFAULT_STATE_INTERVAL_PS, |d| d.get_ref().get().as_ps()),
        consumer_knowledge,
        receiver_clocks,
        network_sinks,
        hil,
        library: None,
        trajectories,
        grids,
        altitude: model,
        ground,
    })
}

/// Resolution rules version (2 since prompt 7: the Earth model; 3 since prompt 9:
/// platforms and their trajectories; 4 since prompt 10: antennas, mounts and
/// airframes; 5 since prompt 11: behaviors, pulses, entity ids and the truth-state
/// interval; 6 since prompt 12: SSR interrogators and Mode A/C transponders; 7 since
/// prompt 13: consumer knowledge; 8 since prompt 14: latency and delivery bounds; 9
/// since prompt 15: receiver clock profiles, LO coupling and network sinks; 10 since
/// prompt 17: library items; 11 since prompt 22: terrain, `world.terrain`;
/// 12 since prompt 23f: propagation settings and ground materials; 13 since prompt 24:
/// hardware-in-the-loop radios, mappings and calibration; 14 since prompt 25:
/// timed SDR input; 15 since prompt 26: generated multitone periods; 16: expanded waveform library;
/// 17 since prompt 27: SGP4, relay dependencies and PL frames,
/// 18 since prompt 29: atmosphere models, broadcast coefficients and IONEX maps,
/// 19 since prompt 30: the GPS constellation).
pub const RESOLVER_VERSION: u32 = 19;

/// Default pulse rise and fall, ps (50 ns; the scenario's default).
pub const DEFAULT_EDGE_PS: i64 = iqsim_scenario::DEFAULT_PULSE_EDGE_PS;

/// How far past the render end (beyond one block, the clock offsets, 1 ms and the
/// longest pulse) trajectories are built when the scenario has scheduled emitters, ps
/// (2 s): it covers the final filter lead and the light time of behavior's link
/// queries (contracts §16.3). A longer reach is an out-of-span error, never a silent
/// extrapolation.
pub const BEHAVIOR_SPAN_MARGIN_PS: i64 = 2_000_000_000_000;

/// Default truth-state snapshot interval, ps (100 ms).
pub const DEFAULT_STATE_INTERVAL_PS: i64 = 100_000_000_000;

/// An optional duration field in ps, or its default.
fn ps_or(d: Option<iqsim_units::Duration>, default: i64) -> i64 {
    d.map_or(default, |d| d.get().as_ps())
}

/// Default SSR scan period, ps (4.8 s: 12.5 rpm, a typical terminal SSR).
pub const DEFAULT_SCAN_PERIOD_PS: i64 = 4_800_000_000_000;

/// Default transponder dead time, ps (100 µs, inside the 125 µs limit).
pub const DEFAULT_DEAD_TIME_PS: i64 = 100_000_000;

/// Default peak reply jitter, ps (50 ns: a total spread of 0.1 µs, the limit).
pub const DEFAULT_REPLY_JITTER_PS: i64 = 50_000;

/// Default carrier spread of a transponder, µHz (1 MHz).
pub const DEFAULT_CARRIER_SPREAD_UHZ: i64 = 1_000_000_000_000;

/// Default SPI duration, ps (18 s, inside Annex 10's 15–30 s).
pub const DEFAULT_IDENT_PS: i64 = 18_000_000_000_000;

fn resolve_interrogator(
    e: &iqsim_scenario::Emitter,
    i: &iqsim_scenario::SsrInterrogatorSpec,
    owner: &str,
) -> Result<ResolvedInterrogator, ResolveError> {
    use iqsim_waveform::mode_ac as ac;
    if e.mount.is_none() {
        return err(format!(
            "{owner}: an ssr_interrogator needs a mount (its sum antenna)"
        ));
    }
    let prf = i.prf.get_ref().as_micro_hz();
    if prf <= 0 {
        return err(format!("{owner}: ssr_interrogator.prf must be positive"));
    }
    let pri_ps = ((1_000_000_000_000_000_000_u128 + prf as u128 / 2) / prf as u128) as i64;
    let scan_period_ps = ps_or(
        i.scan_period.as_ref().map(|s| *s.get_ref()),
        DEFAULT_SCAN_PERIOD_PS,
    );
    if scan_period_ps <= 0 {
        return err(format!(
            "{owner}: ssr_interrogator.scan_period must be positive"
        ));
    }
    let start_ps = ps_or(i.start.as_ref().map(|s| *s.get_ref()), 0);
    if start_ps < 0 {
        return err(format!(
            "{owner}: ssr_interrogator.start cannot be negative"
        ));
    }
    let interlace: Vec<String> = if i.interlace.is_empty() {
        vec!["A".into(), "C".into()]
    } else {
        i.interlace
            .iter()
            .map(|m| match m {
                iqsim_scenario::InterrogationModeSpec::A => "A".to_owned(),
                iqsim_scenario::InterrogationModeSpec::C => "C".to_owned(),
            })
            .collect()
    };
    let r = ResolvedInterrogator {
        control_antenna: i.control_antenna.as_str().to_owned(),
        control_power_w: e.power.get_ref().watts()
            * i.control_power
                .as_ref()
                .map_or(1.0, |g| g.get_ref().power_ratio()),
        scan_period_ps,
        start_azimuth_deg: i.start_azimuth.map_or(0.0, |a| a.degrees()),
        pri_ps,
        stagger_ps: i
            .stagger
            .iter()
            .map(|s| s.get_ref().get().as_ps())
            .collect(),
        jitter_ps: ps_or(i.jitter.as_ref().map(|s| *s.get_ref()), 0),
        interlace,
        start_ps,
        rise_ps: ps_or(
            i.rise.as_ref().map(|s| *s.get_ref()),
            ac::INTERROGATION_RISE_PS,
        ),
        fall_ps: ps_or(
            i.fall.as_ref().map(|s| *s.get_ref()),
            ac::INTERROGATION_FALL_PS,
        ),
    };
    r.config(
        e.frequency.get_ref().as_micro_hz(),
        e.power.get_ref().watts(),
    )
    .check()
    .map_err(|m| ResolveError(format!("{owner}: ssr_interrogator: {m}")))?;
    Ok(r)
}

impl ResolvedInterrogator {
    /// The behavior configuration at `carrier_uhz` and `power_w`.
    pub fn config(&self, carrier_uhz: i64, power_w: f64) -> iqsim_behavior::InterrogatorConfig {
        use iqsim_core::TruthDuration as D;
        use iqsim_waveform::mode_ac::{Edges, Mode};
        iqsim_behavior::InterrogatorConfig {
            carrier_uhz,
            power_w,
            control_power_w: self.control_power_w,
            pri: D::from_ps(self.pri_ps),
            stagger: self.stagger_ps.iter().map(|&s| D::from_ps(s)).collect(),
            jitter: D::from_ps(self.jitter_ps),
            interlace: self
                .interlace
                .iter()
                .map(|m| if m == "C" { Mode::C } else { Mode::A })
                .collect(),
            edges: Edges {
                rise_ps: self.rise_ps,
                fall_ps: self.fall_ps,
            },
        }
    }

    /// The scan of both channels.
    pub fn scan(&self) -> iqsim_antenna::link::Scan {
        iqsim_antenna::link::Scan {
            period_ps: self.scan_period_ps,
            azimuth0_rad: self.start_azimuth_deg.to_radians(),
        }
    }
}

/// Nominal carrier, spread and actual offset in µHz. Lint must check the
/// same per-unit carrier as resolution, even for a single-row material table.
pub(crate) fn transponder_carrier(
    seed: u64,
    entity: u32,
    e: &iqsim_scenario::Emitter,
    x: &iqsim_scenario::ModeAcTransponderSpec,
    owner: &str,
) -> Result<(i64, i64, i64), ResolveError> {
    use iqsim_waveform::mode_ac as ac;
    let nominal = e.frequency.get_ref().as_micro_hz();
    let spread = x
        .carrier_spread
        .as_ref()
        .map_or(DEFAULT_CARRIER_SPREAD_UHZ, |f| f.get_ref().as_micro_hz());
    let tol = (ac::REPLY_CARRIER_TOLERANCE_HZ * 1e6) as i64;
    let center = (ac::REPLY_CARRIER_HZ * 1e6) as i64;
    if spread < 0
        || nominal.saturating_sub(spread) < center - tol
        || nominal.saturating_add(spread) > center + tol
    {
        return err(format!(
            "{owner}: the frequency ± mode_ac_transponder.carrier_spread must stay within 1090 ± 3 MHz"
        ));
    }
    // The per-unit offset: one draw from the unit's own stream (contracts §17.4).
    let stream = iqsim_core::PhiloxStream::new(
        seed,
        entity,
        iqsim_core::StreamId::new(
            iqsim_core::StreamKind::Behavior,
            iqsim_behavior::mode_ac::STREAM_CARRIER_OFFSET,
        ),
    );
    let carrier_offset_uhz = iqsim_behavior::mode_ac::uniform_symmetric(stream, 0, spread);
    Ok((nominal, spread, carrier_offset_uhz))
}

fn resolve_transponder(
    seed: u64,
    entity: u32,
    scenario: &Scenario,
    e: &iqsim_scenario::Emitter,
    x: &iqsim_scenario::ModeAcTransponderSpec,
    owner: &str,
) -> Result<ResolvedTransponder, ResolveError> {
    use iqsim_waveform::mode_ac as ac;
    // Omitted: every SSR in the scenario; an explicit empty list: none.
    let interrogators: Vec<String> = match &x.interrogators {
        None => scenario
            .emitters
            .iter()
            .filter(|i| i.behavior.as_str() == "ssr_interrogator")
            .map(|i| i.name.as_str().to_owned())
            .collect(),
        Some(list) => list.iter().map(|i| i.as_str().to_owned()).collect(),
    };
    for i in &interrogators {
        if !scenario
            .emitters
            .iter()
            .any(|s| s.name.as_str() == i && s.behavior.as_str() == "ssr_interrogator")
        {
            return err(format!(
                "{owner}: mode_ac_transponder.interrogators: \"{i}\" is not an ssr_interrogator"
            ));
        }
    }
    let squawk = x.squawk.get_ref().clone();
    if squawk.len() != 4 || u16::from_str_radix(&squawk, 8).is_err() {
        return err(format!(
            "{owner}: mode_ac_transponder.squawk must be four octal digits"
        ));
    }
    let (nominal, spread, carrier_offset_uhz) = transponder_carrier(seed, entity, e, x, owner)?;
    let mut ident_ps = Vec::new();
    for w in &x.ident {
        let w = w.get_ref();
        let at = w.at.get().as_ps();
        let end = at
            .checked_add(w.duration.map_or(DEFAULT_IDENT_PS, |d| d.get().as_ps()))
            .ok_or_else(|| ResolveError(format!("{owner}: an ident window overflows")))?;
        ident_ps.push([at, end]);
    }
    let r = ResolvedTransponder {
        interrogators,
        squawk,
        altitude_reporting: x.altitude_reporting.unwrap_or(true),
        mtl_w: x
            .mtl
            .as_ref()
            .map_or(1e-3 * libm::pow(10.0, ac::MTL_DBM / 10.0), |p| {
                p.get_ref().watts()
            }),
        reply_delay_ps: ps_or(
            x.reply_delay.as_ref().map(|s| *s.get_ref()),
            ac::REPLY_DELAY_PS,
        ),
        reply_jitter_ps: ps_or(
            x.reply_jitter.as_ref().map(|s| *s.get_ref()),
            DEFAULT_REPLY_JITTER_PS,
        ),
        nominal_carrier_uhz: nominal,
        carrier_spread_uhz: spread,
        carrier_offset_uhz,
        dead_time_ps: ps_or(
            x.dead_time.as_ref().map(|s| *s.get_ref()),
            DEFAULT_DEAD_TIME_PS,
        ),
        suppression_ps: ps_or(
            x.suppression.as_ref().map(|s| *s.get_ref()),
            ac::SUPPRESSION_PS,
        ),
        ident_ps,
        rise_ps: ps_or(x.rise.as_ref().map(|s| *s.get_ref()), ac::REPLY_RISE_PS),
        fall_ps: ps_or(x.fall.as_ref().map(|s| *s.get_ref()), ac::REPLY_FALL_PS),
    };
    r.config(
        nominal + carrier_offset_uhz,
        e.power.get_ref().watts(),
        Vec::new(),
    )?
    .check()
    .map_err(|m| ResolveError(format!("{owner}: mode_ac_transponder: {m}")))?;
    Ok(r)
}

impl ResolvedTransponder {
    /// The behavior configuration, with the interrogators' entity ids.
    pub fn config(
        &self,
        carrier_uhz: i64,
        power_w: f64,
        interrogators: Vec<iqsim_behavior::EntityId>,
    ) -> Result<iqsim_behavior::TransponderConfig, ResolveError> {
        use iqsim_core::{TruthDuration as D, TruthTime as T};
        Ok(iqsim_behavior::TransponderConfig {
            carrier_uhz,
            power_w,
            interrogators,
            squawk: u16::from_str_radix(&self.squawk, 8)
                .map_err(|_| ResolveError("the squawk must be four octal digits".into()))?,
            altitude_reporting: self.altitude_reporting,
            mtl_w: self.mtl_w,
            reply_delay: D::from_ps(self.reply_delay_ps),
            reply_jitter: D::from_ps(self.reply_jitter_ps),
            dead_time: D::from_ps(self.dead_time_ps),
            suppression: D::from_ps(self.suppression_ps),
            ident: self
                .ident_ps
                .iter()
                .map(|&[a, b]| (T::from_ps(a), T::from_ps(b)))
                .collect(),
            edges: iqsim_waveform::mode_ac::Edges {
                rise_ps: self.rise_ps,
                fall_ps: self.fall_ps,
            },
        })
    }
}

/// Reads the geoid grid (if any), builds the altitude model and resolves the terrain.
fn resolve_world(
    scenario: &Scenario,
    base: &Path,
) -> Result<(ResolvedWorld, AltitudeModel, crate::terrain::RunGround), ResolveError> {
    let pressure_offset_pa = scenario
        .world
        .pressure_offset
        .as_ref()
        .map_or(0.0, |p| p.get_ref().pascals());
    let atmosphere = Atmosphere::new(pressure_offset_pa)
        .map_err(|e| ResolveError(format!("world.pressure_offset: {e}")))?;
    let (geoid, resolved) = match &scenario.world.geoid {
        None => (Geoid::Zero, ResolvedGeoid::Zero),
        Some(g) => {
            let rel = Path::new(g.path.get_ref());
            let path = if rel.is_absolute() {
                rel.to_path_buf()
            } else {
                base.join(rel)
            };
            check_input(&path, "world.geoid")?;
            let bytes = std::fs::read(&path)
                .map_err(|e| ResolveError(format!("world.geoid: {}: {e}", path.display())))?;
            let grid = GeoidGrid::from_pgm_bytes(&bytes)
                .map_err(|e| ResolveError(format!("world.geoid: {}: {e}", path.display())))?;
            let m = grid.metadata();
            let resolved = ResolvedGeoid::Grid {
                path: std::path::absolute(&path)
                    .unwrap_or(path)
                    .display()
                    .to_string(),
                byte_len: bytes.len() as u64,
                sha256: hex::encode(Sha256::digest(&bytes)),
                width: m.width,
                height: m.height,
                offset_m: m.offset_m,
                scale_m: m.scale_m,
                interpolation: m.interpolation.to_owned(),
            };
            (Geoid::Grid(grid), resolved)
        }
    };
    let (terrain, ground) = crate::terrain::resolve_terrain(scenario, base, &geoid)?;
    Ok((
        ResolvedWorld {
            geoid: resolved,
            pressure_offset_pa,
            terrain,
        },
        AltitudeModel::new(geoid, atmosphere),
        ground,
    ))
}

#[allow(clippy::too_many_arguments)]
fn stream(
    id: String,
    tap: &str,
    entity: &str,
    entity_id: u32,
    channel_index: usize,
    platform: &str,
    mount: Option<String>,
    position_ecef_m: [f64; 3],
    center_uhz: i64,
    rate: SampleRate,
    block_ps: i64,
    duration_ps: i64,
    response: ResolvedResponse,
    full_scale_volts: f64,
    clock_offset_ps: i64,
    chain: Option<ResolvedChain>,
    format: String,
    sinks: Vec<String>,
) -> Result<ResolvedStream, ResolveError> {
    let owner = format!("stream \"{id}\"");
    let block_len = exact_samples(block_ps, rate, &owner)?;
    if block_len == 0 || block_len > MAX_BLOCK_LEN {
        return err(format!(
            "{owner}: block length {block_len} samples is out of range"
        ));
    }
    let tb = ChannelTimebase::new(TruthTime::from_ps(0), rate);
    let sample_count = tb
        .index_at_or_after(TruthTime::from_ps(duration_ps))
        .map_err(|e| ResolveError(format!("{owner}: {e}")))?
        .get();
    Ok(ResolvedStream {
        id,
        tap: tap.to_owned(),
        entity: entity.to_owned(),
        entity_id,
        channel_index: u16::try_from(channel_index)
            .map_err(|_| ResolveError(format!("{owner}: too many channels")))?,
        platform: platform.to_owned(),
        mount,
        position_ecef_m,
        center_uhz,
        rate_num: rate.num(),
        rate_den: rate.den(),
        block_len,
        sample_count,
        response,
        full_scale_volts,
        clock_offset_ps,
        chain,
        format,
        sinks,
    })
}

/// Runtime objects for one stream.
#[derive(Clone, Debug)]
pub struct StreamPlan {
    /// The resolved stream.
    pub resolved: ResolvedStream,
    /// The scene seen from this stream's antenna.
    pub scene: Scene,
    /// The render target.
    pub target: StaticTarget,
    /// The stream's sampling clock (ClockMap).
    pub clock: iqsim_core::SamplingClock,
    /// The stream's timestamp clock (consumer labels only).
    pub timestamp: iqsim_core::ReportedClock,
    /// Bounds on `instant(n) − n/F` over the run, ps (acquisition skew).
    pub skew_ps: (i64, i64),
    /// The receiver chain (virtual receiver only).
    pub chain: Option<ChainConfig>,
    /// Output format.
    pub format: OutputFormat,
}

impl StreamPlan {
    /// The render rate.
    pub fn rate(&self) -> SampleRate {
        self.target.rate
    }
}

/// Everything an offline run needs.
#[derive(Clone, Debug)]
pub struct RunPlan {
    /// The resolved scenario.
    pub resolved: ResolvedScenario,
    /// One plan per stream.
    pub streams: Vec<StreamPlan>,
    /// Every emitter channel on its trajectory and mount (the scene of every stream
    /// holds the same list): each resolved emitter in order, and after an SSR
    /// interrogator its control channel.
    pub emitters: Vec<SceneEmitter>,
    /// Per entry of [`Self::emitters`]: (index into the resolved emitters, channel).
    pub channels: Vec<(usize, u16)>,
}

impl RunPlan {
    /// The display name of scene emitter `i`: the emitter's name, with `.control`
    /// for an interrogator's control channel.
    pub fn channel_name(&self, i: usize) -> String {
        let (e, ch) = self.channels[i];
        let name = &self.resolved.emitters[e].name;
        match ch {
            0 => name.clone(),
            iqsim_behavior::CONTROL_CHANNEL => format!("{name}.control"),
            c => format!("{name}.{c}"),
        }
    }
}

impl RunPlan {
    /// Builds runtime objects from a resolved scenario.
    pub fn new(resolved: ResolvedScenario) -> Result<Self, ResolveError> {
        Self::for_lint(resolved)
    }

    /// Construct stream and device loads for lint without enabling a run.
    pub(crate) fn for_lint(resolved: ResolvedScenario) -> Result<Self, ResolveError> {
        let trajectory = |name: &str, owner: &str| {
            resolved.trajectories.0.get(name).cloned().ok_or_else(|| {
                ResolveError(format!("{owner}: platform \"{name}\" has no trajectory"))
            })
        };
        let mut emitters: Vec<SceneEmitter> = Vec::new();
        let mut channels = Vec::new();
        for (index, e) in resolved.emitters.iter().enumerate() {
            let waveform = match &e.source {
                None if e.is_scheduled() => StaticWaveform::Scheduled {
                    entity: e.entity_id,
                    channel: 0,
                },
                None => StaticWaveform::Cw,
                Some(src) => StaticWaveform::Continuous(open_source(src, &e.name)?),
            };
            let owner = format!("emitter \"{}\"", e.name);
            let mut mount = mount_plan(
                &resolved.platforms,
                &resolved.antennas,
                &resolved.grids,
                &e.platform,
                e.mount.as_deref(),
            )
            .map_err(|x| ResolveError(format!("{owner}: {}", x.0)))?;
            if let Some(i) = &e.ssr_interrogator {
                mount.scan = Some(i.scan());
            }
            if let Some(r) = &e.radar {
                mount.scan = r.scan_period_ps.map(|period_ps| iqsim_antenna::link::Scan {
                    period_ps,
                    azimuth0_rad: r.start_azimuth_deg.to_radians(),
                });
            }
            emitters.push(SceneEmitter {
                satellite: resolved.gnss.as_ref().and_then(|g| g.satellite(&e.name)),
                trajectory: trajectory(&e.platform, &owner)?,
                mount: mount.clone(),
                carrier_uhz: e.carrier_uhz,
                power_w: e.power_w,
                waveform,
            });
            channels.push((index, 0));
            if let Some(i) = &e.ssr_interrogator {
                // The control pattern on the same mount, turning with the same scan.
                let control = MountPlan {
                    antenna: i.control_antenna.clone(),
                    model: antenna_model(&resolved.antennas, &i.control_antenna)
                        .map_err(|x| ResolveError(format!("{owner}: {}", x.0)))?,
                    ..mount
                };
                emitters.push(SceneEmitter {
                    satellite: None,
                    trajectory: trajectory(&e.platform, &owner)?,
                    mount: control,
                    carrier_uhz: e.carrier_uhz,
                    power_w: i.control_power_w,
                    waveform: StaticWaveform::Scheduled {
                        entity: e.entity_id,
                        channel: iqsim_behavior::CONTROL_CHANNEL,
                    },
                });
                channels.push((index, iqsim_behavior::CONTROL_CHANNEL));
            }
        }
        crate::relay::bind(&resolved, &channels, &mut emitters)?;
        // One oscillator per receiver profile, shared by its channels (coherence).
        let mut oscillators = Vec::new();
        for p in &resolved.receiver_clocks {
            oscillators.push((p, Arc::new(p.oscillator(resolved.seed)?)));
        }
        let mut streams = Vec::new();
        for s in &resolved.streams {
            let owner = format!("stream \"{}\"", s.id);
            let rate = SampleRate::from_ratio(s.rate_num, s.rate_den)
                .map_err(|e| ResolveError(format!("{owner}: {e}")))?;
            let kind = if s.chain.is_some() {
                TapKind::VirtualReceiver
            } else {
                TapKind::AntennaPort
            };
            let target = StaticTarget {
                kind,
                center_uhz: s.center_uhz,
                rate,
                response: s.response.spec(),
                full_scale_volts: s.full_scale_volts,
                cull_threshold_lsb: LOSSLESS_CULL_LSB,
            };
            let profile = (s.tap == "virtual_receiver")
                .then(|| oscillators.iter().find(|(p, _)| p.receiver == s.entity))
                .flatten()
                .map(|(p, o)| (*p, o));
            let clocks = crate::clocks::stream_clocks(s, rate, profile);
            if let Some(a) = &resolved.atmosphere {
                use iqsim_core::{ClockMap, SampleIndex};
                let at = |n| {
                    let t = clocks.sampling.instant(SampleIndex::new(n));
                    t.map(|t| t.ps().as_ps())
                        .map_err(|e| ResolveError(format!("{owner}: {e}")))
                };
                a.check_coverage(at(0)?, at(s.sample_count.saturating_sub(1))?)
                    .map_err(|e| ResolveError(format!("{owner}: {e}")))?;
            }
            if let Some(g) = &resolved.gnss {
                let first =
                    iqsim_core::ClockMap::instant(&clocks.sampling, iqsim_core::SampleIndex::ZERO);
                first
                    .map_err(|e| e.to_string())
                    .and_then(|t| g.check_start(t.ps().as_ps()))
                    .map_err(|e| ResolveError(format!("{owner}: {e}")))?;
            }
            let format = if s.format == "ci16_le" {
                OutputFormat::Ci16
            } else {
                OutputFormat::Cf32
            };
            let chain = match &s.chain {
                Some(c) => Some(
                    chain_config(&resolved, s, c, &target, format)
                        .map_err(|e| ResolveError(format!("{owner}: {e}")))?,
                ),
                None => None,
            };
            streams.push(StreamPlan {
                resolved: s.clone(),
                scene: Scene {
                    receiver: trajectory(&s.platform, &owner)?,
                    receiver_mount: mount_plan(
                        &resolved.platforms,
                        &resolved.antennas,
                        &resolved.grids,
                        &s.platform,
                        s.mount.as_deref(),
                    )
                    .map_err(|x| ResolveError(format!("{owner}: {}", x.0)))?,
                    emitters: emitters.clone(),
                },
                target,
                clock: clocks.sampling,
                timestamp: clocks.timestamp,
                skew_ps: clocks.skew_ps,
                chain,
                format,
            });
        }
        Ok(Self {
            resolved,
            streams,
            emitters,
            channels,
        })
    }
}

/// The [`iqsim_waveform::ContinuousSource`] view of an IQ-file reader.
pub(crate) struct IqFileSource {
    pub(crate) len: u64,
    pub(crate) reader: iqsim_io::iq_input::IqFileReader,
}

impl iqsim_waveform::ContinuousSource for IqFileSource {
    fn len(&self) -> u64 {
        self.len
    }
    fn fill(&mut self, first: u64, out: &mut [[f64; 2]]) -> Result<(), String> {
        self.reader.read(first, out).map_err(|e| e.to_string())
    }
}

/// Default reconstruction for generated periods and timed input.
pub(crate) fn native_response(
    rate: SampleRate,
    owner: &str,
) -> Result<ResolvedResponse, ResolveError> {
    let hz = rate_uhz(rate);
    let response = ResolvedResponse {
        passband_edge_uhz: hz / 5 * 2,
        stopband_edge_uhz: hz / 2,
        stopband_atten_mdb: DEFAULT_ATTENUATION_MDB,
        group_delay_ps: 0,
    };
    source_response(rate, response.spec()).map_err(|e| ResolveError(format!("{owner}: {e}")))?;
    Ok(response)
}

fn open_source(src: &ResolvedIqSource, name: &str) -> Result<ContinuousSpec, ResolveError> {
    let owner = format!("emitter \"{name}\"");
    let mut chips = None;
    let source = if matches!(src.generator, Some(Generator::Relay(_))) {
        // Replaced in topological order after resolving every antenna mount.
        SharedSource::new(crate::rx::Unbound(src.sample_count))
    } else if let Some(Generator::GpsL1Ca {
        prn,
        start_gps_s,
        end_gps_s,
        message,
    }) = &src.generator
    {
        chips = Some(
            SampleRate::from_hz(crate::gnss::RESPONSE_RATE_HZ)
                .map_err(|e| ResolveError(format!("{owner}: {e}")))?,
        );
        let source = iqsim_waveform::gps_l1ca::L1ca::new(
            *prn,
            iqsim_waveform::gps_l1ca::Lnav::clone(message),
            *start_gps_s,
            *end_gps_s,
        );
        SharedSource::new(
            source.ok_or_else(|| ResolveError(format!("{owner}: invalid chip range")))?,
        )
    } else if let Some(generator) = &src.generator {
        let period = u32::try_from(src.sample_count)
            .map_err(|_| ResolveError(format!("{owner}: invalid generated period")))?;
        SharedSource::new(
            generator
                .generate(period)
                .map_err(|e| ResolveError(format!("{owner}: {e}")))?,
        )
    } else if src.rx.is_some() {
        SharedSource::new(crate::rx::Unbound(src.sample_count))
    } else {
        let input = IqInput::open(Path::new(&src.meta_path), Path::new(&src.data_path))
            .map_err(|e| ResolveError(format!("{owner}: {e}")))?;
        if hex::encode(input.summary().sha256) != src.data_sha256
            || hex::encode(input.meta().meta_sha256) != src.meta_sha256
        {
            return err(format!(
                "{owner}: the recording changed since it was resolved"
            ));
        }
        SharedSource::new(IqFileSource {
            len: src.sample_count,
            reader: input.reader(IQ_CACHE_PAGES),
        })
    };
    let rate = SampleRate::from_ratio(src.rate_num, src.rate_den)
        .map_err(|e| ResolveError(format!("{owner}: {e}")))?;
    let policy = match src.end.as_str() {
        "stop" => EndPolicy::Stop,
        "zero_pad" => EndPolicy::ZeroPad,
        "loop" => EndPolicy::Loop,
        other => return err(format!("{owner}: unknown end policy {other}")),
    };
    Ok(ContinuousSpec {
        source,
        timeline: SourceTimeline {
            len: src.sample_count,
            policy,
        },
        rate,
        start: TruthTime::from_ps(src.start_ps),
        response: src.response.spec(),
        scale: src.scale,
        peak: src.peak,
        chips,
    })
}

fn chain_config(
    resolved: &ResolvedScenario,
    s: &ResolvedStream,
    c: &ResolvedChain,
    target: &StaticTarget,
    output: OutputFormat,
) -> Result<ChainConfig, String> {
    let response = TapResponse::new(target.kind, target.response, target.rate, target.center_uhz)
        .map_err(|e| e.to_string())?;
    let input_scale = TargetScale::new(target.full_scale_volts).map_err(|e| e.to_string())?;
    Ok(ChainConfig {
        rate: target.rate,
        response,
        input_scale,
        adc_full_scale_volts: c.adc_full_scale_volts,
        output,
        front_end: c.front_end.map(|f| FrontEnd {
            gain_db: f.gain_db,
            noise_figure_db: f.noise_figure_db,
        }),
        noise: c.thermal_noise.then_some(NoiseConfig {
            seed: resolved.seed,
            entity: s.entity_id,
            channel: s.channel_index,
        }),
        lo: (c.lo_offset_uhz.is_some() || c.lo_coupled_uhz.is_some()).then(|| LoConfig {
            offset_uhz: c.lo_offset_uhz.unwrap_or(0),
            coupled_uhz: c.lo_coupled_uhz,
            phase_noise: PhaseNoise::None,
        }),
        iq: c.iq.map(|q| IqImpairment {
            gain_imbalance_db: q.gain_imbalance_db,
            phase_skew_deg: q.phase_skew_deg,
            dc_i_volts: q.dc_i_volts,
            dc_q_volts: q.dc_q_volts,
        }),
        decimation: c.decimation.map(|d| DecimationConfig {
            factor: d.factor,
            filter: d.filter.spec(),
        }),
        agc: c.agc.map(|a| AgcConfig {
            target_volts: a.target_volts,
            attack: a.attack,
            step: a.step,
            min_gain_db: a.min_gain_db,
            max_gain_db: a.max_gain_db,
        }),
        adc: c.adc_bits.map(|bits| AdcConfig { bits }),
    })
}

#[cfg(test)]
mod tests {
    use super::survey_offset;

    #[test]
    fn survey_offsets_are_seeded_per_entity_and_scale_with_sigma() {
        let a = survey_offset(13, 4, 5.0);
        assert_eq!(a, survey_offset(13, 4, 5.0));
        assert_ne!(a, survey_offset(14, 4, 5.0));
        assert_ne!(a, survey_offset(13, 5, 5.0));
        assert_eq!(survey_offset(13, 4, 0.0), [0.0; 3]);
        let b = survey_offset(13, 4, 10.0);
        for k in 0..3 {
            assert!((b[k] - 2.0 * a[k]).abs() <= 1e-9 * b[k].abs().max(1.0));
        }
        // Unit-variance components: over many entities the per-axis RMS is about σ.
        let n = 4000;
        let mut sum2 = [0.0_f64; 3];
        for e in 0..n {
            let o = survey_offset(1, e, 1.0);
            for k in 0..3 {
                sum2[k] += o[k] * o[k];
            }
        }
        for s in sum2 {
            let rms = (s / f64::from(n)).sqrt();
            assert!((rms - 1.0).abs() < 0.05, "{rms}");
        }
    }
}
