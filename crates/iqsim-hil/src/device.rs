//! The radio interface the simulator drives.

use std::time::Duration;

use crate::HilError;

/// A UHD time spec: whole seconds plus a fraction (device time).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TimeSpec {
    /// Whole seconds.
    pub full_secs: i64,
    /// Fractional seconds in [0, 1).
    pub frac_secs: f64,
}

impl TimeSpec {
    /// A time of `full_secs` + `frac_secs`, normalized so the fraction is in [0, 1).
    pub fn new(full_secs: i64, frac_secs: f64) -> Self {
        let whole = frac_secs.floor();
        Self {
            full_secs: full_secs + whole as i64,
            frac_secs: frac_secs - whole,
        }
    }

    /// Seconds as one f64 (diagnostics only).
    pub fn as_secs_f64(self) -> f64 {
        self.full_secs as f64 + self.frac_secs
    }

    /// This time plus `d`.
    pub fn plus(self, d: Duration) -> Self {
        Self::new(
            self.full_secs + d.as_secs() as i64,
            self.frac_secs + f64::from(d.subsec_nanos()) * 1e-9,
        )
    }

    /// The next whole second at or after this time.
    pub fn ceil_secs(self) -> Self {
        if self.frac_secs == 0.0 {
            self
        } else {
            Self::new(self.full_secs + 1, 0.0)
        }
    }

    /// Whether this time is later than `other`.
    pub fn after(self, other: Self) -> bool {
        (self.full_secs, self.frac_secs) > (other.full_secs, other.frac_secs)
    }
}

/// What a tune request achieved.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TuneResult {
    /// Actual RF (LO) frequency, Hz.
    pub rf_freq_hz: f64,
    /// Actual DSP (CORDIC) frequency, Hz.
    pub dsp_freq_hz: f64,
}

/// Metadata of one send call.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SendMeta {
    /// Device time of the first sample of this call, if timed.
    pub time: Option<TimeSpec>,
    /// First packet of a burst.
    pub start_of_burst: bool,
    /// Last packet of a burst.
    pub end_of_burst: bool,
}

/// An asynchronous TX report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EventCode {
    /// The burst ended cleanly after an end-of-burst packet.
    BurstAck,
    /// The radio ran out of samples between packets.
    Underflow,
    /// Packets were lost or reordered on the host link.
    SeqError,
    /// A timed packet arrived after its time.
    TimeError,
    /// The radio ran out of samples inside a packet.
    UnderflowInPacket,
    /// Packets were lost inside a burst.
    SeqErrorInBurst,
    /// A user payload (ignored).
    UserPayload,
    /// Any other code.
    Other(u32),
}

impl EventCode {
    /// The UHD event code value.
    pub fn from_code(code: u32) -> Self {
        match code {
            0x1 => Self::BurstAck,
            0x2 => Self::Underflow,
            0x4 => Self::SeqError,
            0x8 => Self::TimeError,
            0x10 => Self::UnderflowInPacket,
            0x20 => Self::SeqErrorInBurst,
            0x40 => Self::UserPayload,
            other => Self::Other(other),
        }
    }
}

/// One asynchronous report.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AsyncEvent {
    /// What happened.
    pub code: EventCode,
    /// The streamer channel index it concerns.
    pub channel: usize,
    /// Device time, when reported.
    pub time: Option<TimeSpec>,
}

/// The subset of a UHD `multi_usrp` and its TX streamer the simulator uses. All
/// channel indices are device TX channels except in [`Self::send`] and
/// [`AsyncEvent::channel`], which index the streamer's channel list.
pub trait TxDevice: Send {
    /// `get_mboard_name(0)`.
    fn mboard_name(&mut self) -> Result<String, HilError>;
    /// The motherboard serial (`get_usrp_tx_info(0).mboard_serial`).
    fn serial(&mut self) -> Result<String, HilError>;
    /// TX channels.
    fn num_tx_channels(&mut self) -> Result<usize, HilError>;
    /// Selects the 10 MHz source.
    fn set_clock_source(&mut self, source: &str) -> Result<(), HilError>;
    /// Selects the PPS source.
    fn set_time_source(&mut self, source: &str) -> Result<(), HilError>;
    /// The `ref_locked` motherboard sensor, `None` when the radio has none.
    fn ref_locked(&mut self) -> Result<Option<bool>, HilError>;
    /// The actual master clock rate, Hz.
    fn master_clock_rate(&mut self) -> Result<f64, HilError>;
    /// Requests a sample rate.
    fn set_tx_rate(&mut self, rate: f64, channel: usize) -> Result<(), HilError>;
    /// The actual sample rate.
    fn tx_rate(&mut self, channel: usize) -> Result<f64, HilError>;
    /// Tunes (automatic RF and DSP policy).
    fn tune(&mut self, freq_hz: f64, channel: usize) -> Result<TuneResult, HilError>;
    /// The actual overall TX centre frequency, Hz.
    fn tx_freq(&mut self, channel: usize) -> Result<f64, HilError>;
    /// Sets the overall TX gain, dB.
    fn set_tx_gain(&mut self, gain_db: f64, channel: usize) -> Result<(), HilError>;
    /// The actual overall TX gain, dB.
    fn tx_gain(&mut self, channel: usize) -> Result<f64, HilError>;
    /// Selects the TX antenna port.
    fn set_tx_antenna(&mut self, antenna: &str, channel: usize) -> Result<(), HilError>;
    /// Requests an analog bandwidth.
    fn set_tx_bandwidth(&mut self, bandwidth_hz: f64, channel: usize) -> Result<(), HilError>;
    /// The actual analog bandwidth.
    fn tx_bandwidth(&mut self, channel: usize) -> Result<f64, HilError>;
    /// Sets device time now.
    fn set_time_now(&mut self, time: TimeSpec) -> Result<(), HilError>;
    /// Sets device time at the next PPS edge.
    fn set_time_next_pps(&mut self, time: TimeSpec) -> Result<(), HilError>;
    /// Device time now.
    fn time_now(&mut self) -> Result<TimeSpec, HilError>;
    /// Device time latched at the last PPS edge.
    fn time_last_pps(&mut self) -> Result<TimeSpec, HilError>;
    /// Creates the sc16 TX streamer over these device channels.
    fn open_stream(&mut self, channels: &[usize]) -> Result<(), HilError>;
    /// Sends interleaved sc16 samples, one buffer per streamer channel (equal lengths,
    /// in samples = `len / 2`). Returns the samples accepted before `timeout`.
    fn send(
        &mut self,
        buffers: &[&[i16]],
        meta: SendMeta,
        timeout: Duration,
    ) -> Result<usize, HilError>;
    /// The next asynchronous report, waiting up to `timeout`.
    fn poll_event(&mut self, timeout: Duration) -> Result<Option<AsyncEvent>, HilError>;
}

/// Opens a radio from its UHD device arguments (`serial=…,…`).
pub type Opener = dyn Fn(&str) -> Result<Box<dyn TxDevice>, HilError> + Send + Sync;
