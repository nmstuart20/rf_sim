//! An in-memory radio for tests and for machines without hardware.
//!
//! [`FakeDevice`] accepts every [`TxDevice`] call, records what it was told and what it
//! was sent in a shared [`FakeLog`], and can be told to misbehave: coerce the sample
//! rate or master clock, tune off frequency, quantize gain, refuse to lock, report a
//! different serial, accept only a few samples per call, or report an underflow,
//! sequence error or late start after a given number of samples.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use crate::HilError;
use crate::device::{AsyncEvent, EventCode, SendMeta, TimeSpec, TuneResult, TxDevice};

/// How a fake radio behaves.
#[derive(Clone, Debug)]
pub struct FakeSettings {
    /// Motherboard name.
    pub mboard: String,
    /// Motherboard serial.
    pub serial: String,
    /// TX channels.
    pub channels: usize,
    /// Master clock, Hz (`None`: the first requested rate times four).
    pub master_clock_hz: Option<f64>,
    /// Multiplies every requested rate (1.0: exact).
    pub rate_factor: f64,
    /// Added to every requested frequency, Hz.
    pub freq_error_hz: f64,
    /// Gain step, dB (0: continuous).
    pub gain_step_db: f64,
    /// Fixed analog bandwidth, Hz (`None`: as requested).
    pub bandwidth_hz: Option<f64>,
    /// `ref_locked` sensor value.
    pub ref_locked: Option<bool>,
    /// Whether PPS edges arrive.
    pub pps: bool,
    /// Most samples accepted per send call (0: all).
    pub max_per_send: usize,
    /// Report this event once this many samples have been sent per channel.
    pub fail_after: Option<(u64, EventCode)>,
    /// Never acknowledge the end of a burst.
    pub no_burst_ack: bool,
}

impl FakeSettings {
    /// A well-behaved radio of `model` with `serial`.
    pub fn new(mboard: &str, serial: &str, channels: usize) -> Self {
        Self {
            mboard: mboard.to_owned(),
            serial: serial.to_owned(),
            channels,
            master_clock_hz: None,
            rate_factor: 1.0,
            freq_error_hz: 0.0,
            gain_step_db: 0.0,
            bandwidth_hz: None,
            ref_locked: Some(true),
            pps: true,
            max_per_send: 0,
            fail_after: None,
            no_burst_ack: false,
        }
    }
}

/// One send call as the fake saw it.
#[derive(Clone, Debug, PartialEq)]
pub struct SentCall {
    /// Samples accepted.
    pub accepted: usize,
    /// Its metadata.
    pub meta: SendMeta,
}

/// What a fake radio was told and sent.
#[derive(Clone, Debug, Default)]
pub struct FakeLog {
    /// UHD device arguments it was opened with.
    pub args: String,
    /// Interleaved sc16 per streamer channel.
    pub samples: Vec<Vec<i16>>,
    /// Every send call.
    pub sends: Vec<SentCall>,
    /// Configuration calls, in order (`rate 0 10000000`, `freq 0 …`, `gain 0 …`, …).
    pub calls: Vec<String>,
}

/// An in-memory radio.
pub struct FakeDevice {
    settings: FakeSettings,
    log: Arc<Mutex<FakeLog>>,
    rates: Vec<f64>,
    freqs: Vec<f64>,
    gains: Vec<f64>,
    bandwidths: Vec<f64>,
    time: TimeSpec,
    last_pps: TimeSpec,
    next_pps: Option<TimeSpec>,
    streamer: Vec<usize>,
    events: VecDeque<AsyncEvent>,
    failed: bool,
}

impl FakeDevice {
    /// A fake radio and the log it writes.
    pub fn new(settings: FakeSettings, args: &str) -> (Self, Arc<Mutex<FakeLog>>) {
        let log = Arc::new(Mutex::new(FakeLog {
            args: args.to_owned(),
            ..FakeLog::default()
        }));
        let n = settings.channels;
        (
            Self {
                settings,
                log: log.clone(),
                rates: vec![0.0; n],
                freqs: vec![0.0; n],
                gains: vec![0.0; n],
                bandwidths: vec![0.0; n],
                time: TimeSpec::default(),
                last_pps: TimeSpec::new(1234, 0.0),
                next_pps: None,
                streamer: Vec::new(),
                events: VecDeque::new(),
                failed: false,
            },
            log,
        )
    }

    fn call(&self, text: String) {
        if let Ok(mut l) = self.log.lock() {
            l.calls.push(text);
        }
    }

    fn channel(&self, channel: usize) -> Result<(), HilError> {
        if channel < self.settings.channels {
            Ok(())
        } else {
            Err(HilError::setup("fake", format!("no channel {channel}")))
        }
    }
}

impl TxDevice for FakeDevice {
    fn mboard_name(&mut self) -> Result<String, HilError> {
        Ok(self.settings.mboard.clone())
    }
    fn serial(&mut self) -> Result<String, HilError> {
        Ok(self.settings.serial.clone())
    }
    fn num_tx_channels(&mut self) -> Result<usize, HilError> {
        Ok(self.settings.channels)
    }
    fn set_clock_source(&mut self, source: &str) -> Result<(), HilError> {
        self.call(format!("clock_source {source}"));
        Ok(())
    }
    fn set_time_source(&mut self, source: &str) -> Result<(), HilError> {
        self.call(format!("time_source {source}"));
        Ok(())
    }
    fn ref_locked(&mut self) -> Result<Option<bool>, HilError> {
        Ok(self.settings.ref_locked)
    }
    fn master_clock_rate(&mut self) -> Result<f64, HilError> {
        Ok(self
            .settings
            .master_clock_hz
            .unwrap_or_else(|| self.rates.iter().copied().fold(0.0, f64::max) * 4.0))
    }
    fn set_tx_rate(&mut self, rate: f64, channel: usize) -> Result<(), HilError> {
        self.channel(channel)?;
        self.call(format!("rate {channel} {rate}"));
        self.rates[channel] = rate * self.settings.rate_factor;
        Ok(())
    }
    fn tx_rate(&mut self, channel: usize) -> Result<f64, HilError> {
        self.channel(channel)?;
        Ok(self.rates[channel])
    }
    fn tune(&mut self, freq_hz: f64, channel: usize) -> Result<TuneResult, HilError> {
        self.channel(channel)?;
        self.call(format!("freq {channel} {freq_hz}"));
        let actual = freq_hz + self.settings.freq_error_hz;
        self.freqs[channel] = actual;
        Ok(TuneResult {
            rf_freq_hz: actual,
            dsp_freq_hz: 0.0,
        })
    }
    fn tx_freq(&mut self, channel: usize) -> Result<f64, HilError> {
        self.channel(channel)?;
        Ok(self.freqs[channel])
    }
    fn set_tx_gain(&mut self, gain_db: f64, channel: usize) -> Result<(), HilError> {
        self.channel(channel)?;
        self.call(format!("gain {channel} {gain_db}"));
        let step = self.settings.gain_step_db;
        self.gains[channel] = if step > 0.0 {
            (gain_db / step).round() * step
        } else {
            gain_db
        };
        Ok(())
    }
    fn tx_gain(&mut self, channel: usize) -> Result<f64, HilError> {
        self.channel(channel)?;
        Ok(self.gains[channel])
    }
    fn set_tx_antenna(&mut self, antenna: &str, channel: usize) -> Result<(), HilError> {
        self.channel(channel)?;
        self.call(format!("antenna {channel} {antenna}"));
        Ok(())
    }
    fn set_tx_bandwidth(&mut self, bandwidth_hz: f64, channel: usize) -> Result<(), HilError> {
        self.channel(channel)?;
        self.bandwidths[channel] = self.settings.bandwidth_hz.unwrap_or(bandwidth_hz);
        Ok(())
    }
    fn tx_bandwidth(&mut self, channel: usize) -> Result<f64, HilError> {
        self.channel(channel)?;
        Ok(self.bandwidths[channel])
    }
    fn set_time_now(&mut self, time: TimeSpec) -> Result<(), HilError> {
        self.call(format!("time_now {}", time.as_secs_f64()));
        self.time = time;
        Ok(())
    }
    fn set_time_next_pps(&mut self, time: TimeSpec) -> Result<(), HilError> {
        self.call(format!("time_next_pps {}", time.as_secs_f64()));
        self.next_pps = Some(time);
        Ok(())
    }
    fn time_now(&mut self) -> Result<TimeSpec, HilError> {
        Ok(self.time)
    }
    fn time_last_pps(&mut self) -> Result<TimeSpec, HilError> {
        // Every read sees a new edge when PPS is present.
        if self.settings.pps {
            self.last_pps = match self.next_pps.take() {
                Some(t) => {
                    self.time = t;
                    t
                }
                None => TimeSpec::new(self.last_pps.full_secs + 1, 0.0),
            };
        }
        Ok(self.last_pps)
    }
    fn open_stream(&mut self, channels: &[usize]) -> Result<(), HilError> {
        for &c in channels {
            self.channel(c)?;
        }
        self.call(format!("stream {channels:?}"));
        self.streamer = channels.to_vec();
        if let Ok(mut l) = self.log.lock() {
            l.samples = vec![Vec::new(); channels.len()];
        }
        Ok(())
    }
    fn send(&mut self, buffers: &[&[i16]], meta: SendMeta, _: Duration) -> Result<usize, HilError> {
        if buffers.len() != self.streamer.len() {
            return Err(HilError::transport(
                "fake",
                "buffer count differs from the streamer",
            ));
        }
        let len = buffers.first().map_or(0, |b| b.len() / 2);
        let accepted = match self.settings.max_per_send {
            0 => len,
            m => len.min(m),
        };
        let mut log = self.log.lock().expect("fake log");
        for (k, b) in buffers.iter().enumerate() {
            log.samples[k].extend_from_slice(&b[..2 * accepted]);
        }
        log.sends.push(SentCall { accepted, meta });
        let total = log.samples.first().map_or(0, |s| s.len() / 2) as u64;
        drop(log);
        if let Some((after, code)) = self.settings.fail_after
            && !self.failed
            && total >= after
        {
            self.failed = true;
            self.events.push_back(AsyncEvent {
                code,
                channel: 0,
                time: Some(self.time),
            });
        }
        if meta.end_of_burst && !self.settings.no_burst_ack {
            self.events.push_back(AsyncEvent {
                code: EventCode::BurstAck,
                channel: 0,
                time: None,
            });
        }
        Ok(accepted)
    }
    fn poll_event(&mut self, timeout: Duration) -> Result<Option<AsyncEvent>, HilError> {
        let e = self.events.pop_front();
        if e.is_none() && !timeout.is_zero() {
            std::thread::sleep(timeout.min(Duration::from_millis(5)));
        }
        Ok(e)
    }
}
