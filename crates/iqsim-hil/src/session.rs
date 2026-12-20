//! Transmitting antenna-port streams on radios (contracts §27).
//!
//! [`TxSession::open`] configures every radio and verifies what it negotiated before
//! anything is sent: the motherboard model and serial, the reference lock, the master
//! clock and sample rate (exactly, no coercion), the overall centre frequency (within
//! [`FREQUENCY_TOLERANCE_HZ`]), an analog bandwidth at least as wide as B_out, and the
//! level the coerced gain achieves at the device under test (within the radio's
//! `level_tolerance`, from the calibration table and the path loss).
//!
//! [`TxSession::deliver`] sends one block to every radio. The first block carries a
//! timed start-of-burst: device time now plus `start_delay`, rounded up to a whole
//! second on radios with a shared PPS so they all start on the same edge. Sends are
//! interleaved across radios in bounded slices, so one radio's full buffer never
//! starves another, and they block while the radios' buffers are full: that is the
//! run's pacing. Every block ends with a poll of the radios' asynchronous reports; an
//! underflow, a sequence error or a late timed start is an error.
//! [`TxSession::finish`] ends each burst and waits for its acknowledgement.

use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use iqsim_contracts::hil::{
    HilChannelRecord, HilDeviceRecord, HilRecord, RadioModel, TxCalibration,
};
use sha2::{Digest, Sha256};

use crate::HilError;
use crate::device::{AsyncEvent, EventCode, Opener, SendMeta, TimeSpec, TxDevice};

/// Largest accepted difference between the requested and actual overall TX centre.
pub const FREQUENCY_TOLERANCE_HZ: f64 = 1.0;
/// Largest relative difference between a requested and an actual rate (f64 rounding
/// of an exact ratio; anything larger is coercion).
pub const RATE_TOLERANCE: f64 = 1e-12;
/// How long one send call may wait before the session moves to the next radio.
const SEND_SLICE: Duration = Duration::from_millis(5);
/// How long to wait for a reference to lock or a PPS edge.
const LOCK_TIMEOUT: Duration = Duration::from_millis(2000);

/// One radio as the session drives it.
#[derive(Clone, Debug)]
pub struct RadioConfig {
    /// Scenario name.
    pub name: String,
    /// Model.
    pub model: RadioModel,
    /// Motherboard serial the scenario expects.
    pub serial: String,
    /// UHD device arguments.
    pub args: String,
    /// 10 MHz source.
    pub clock_source: String,
    /// PPS source.
    pub time_source: String,
    /// Required master clock, Hz (`None`: whatever the radio uses, verified only
    /// through the sample rate).
    pub master_clock_hz: Option<f64>,
    /// Exact sample rate (numerator, denominator), S/s.
    pub rate: (u64, u64),
    /// Lead between the first block and the timed start.
    pub start_delay: Duration,
    /// Accepted level error at the DUT, dB.
    pub level_tolerance_db: f64,
    /// The radio's calibration.
    pub calibration: Arc<TxCalibration>,
    /// Mapped channels, in streamer order.
    pub channels: Vec<ChannelConfig>,
}

/// One mapped channel.
#[derive(Clone, Debug)]
pub struct ChannelConfig {
    /// Antenna-port stream id.
    pub stream: String,
    /// Index of the stream in each delivered block.
    pub stream_index: usize,
    /// Device TX channel.
    pub channel: u32,
    /// TX antenna port.
    pub antenna: String,
    /// Radio centre frequency, Hz.
    pub frequency_hz: f64,
    /// B_out bandwidth, Hz.
    pub bandwidth_hz: f64,
    /// Send the conjugate (a high-side converter inverts the spectrum).
    pub inverted: bool,
    /// Full scale wanted at the DUT, dBm.
    pub target_full_scale_dbm: f64,
    /// Loss from the radio to the DUT, dB.
    pub path_loss_db: f64,
    /// Gain from the calibration, dB.
    pub planned_gain_db: f64,
}

impl RadioConfig {
    fn rate_hz(&self) -> f64 {
        self.rate.0 as f64 / self.rate.1 as f64
    }

    fn shared_time(&self) -> bool {
        self.time_source != "internal"
    }
}

struct Radio {
    cfg: RadioConfig,
    dev: Box<dyn TxDevice>,
    record: HilDeviceRecord,
    start: Option<TimeSpec>,
    sent_any: bool,
    acked: bool,
    scratch: Vec<Vec<i16>>,
}

/// Radios transmitting antenna-port streams.
pub struct TxSession {
    radios: Vec<Radio>,
    /// Per delivered stream: samples and SHA-256 of its sc16 little-endian bytes.
    hashes: Vec<(u64, Sha256)>,
    uhd_version: String,
    start_unix_ns: u64,
    started: bool,
}

fn relative_error(actual: f64, wanted: f64) -> f64 {
    if !actual.is_finite() || !wanted.is_finite() || wanted <= 0.0 {
        return f64::INFINITY;
    }
    ((actual - wanted) / wanted).abs()
}

fn wait_for(
    timeout: Duration,
    mut probe: impl FnMut() -> Result<bool, HilError>,
) -> Result<bool, HilError> {
    let until = Instant::now() + timeout;
    loop {
        if probe()? {
            return Ok(true);
        }
        if Instant::now() >= until {
            return Ok(false);
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}

/// Opens and verifies one radio (module docs).
fn configure(cfg: RadioConfig, opener: &Opener) -> Result<Radio, HilError> {
    let name = cfg.name.clone();
    let setup = |m: String| HilError::setup(&name, m);
    let mut dev = opener(&cfg.args).map_err(|e| HilError::setup(&name, e.message))?;
    let mboard = dev.mboard_name()?;
    if !cfg.model.matches_mboard(&mboard) {
        return Err(setup(format!(
            "the device at \"{}\" is a {mboard}, not a {}",
            cfg.args,
            cfg.model.name()
        )));
    }
    let serial = dev.serial()?;
    if serial != cfg.serial {
        return Err(setup(format!(
            "the device opened has serial {serial}, not {} (calibration is per unit)",
            cfg.serial
        )));
    }
    let channels = dev.num_tx_channels()?;
    for c in &cfg.channels {
        if c.channel as usize >= channels {
            return Err(setup(format!(
                "TX channel {} does not exist (the device has {channels})",
                c.channel
            )));
        }
    }
    dev.set_clock_source(&cfg.clock_source)?;
    dev.set_time_source(&cfg.time_source)?;
    let mut ref_locked = None;
    if cfg.clock_source != "internal" {
        let mut last = None;
        wait_for(LOCK_TIMEOUT, || {
            last = dev.ref_locked()?;
            Ok(last == Some(true))
        })?;
        if last != Some(true) {
            return Err(setup(format!(
                "the {} 10 MHz reference did not lock within {} s; check the reference cable and level",
                cfg.clock_source,
                LOCK_TIMEOUT.as_secs_f64()
            )));
        }
        ref_locked = last;
    }

    let rate = cfg.rate_hz();
    let mut records = Vec::new();
    for c in &cfg.channels {
        let ch = c.channel as usize;
        dev.set_tx_antenna(&c.antenna, ch)?;
        dev.set_tx_rate(rate, ch)?;
        let actual = dev.tx_rate(ch)?;
        if relative_error(actual, rate) > RATE_TOLERANCE {
            let mcr = dev.master_clock_rate().unwrap_or(f64::NAN);
            return Err(setup(format!(
                "channel {ch}: requested {} S/s, but the radio negotiated {} S/s (master clock {} Hz); the scenario's sample rate must be exact: set master_clock_rate to a whole multiple of it, or change the antenna port's sample_rate",
                rate, actual, mcr
            )));
        }
        let tune = dev.tune(c.frequency_hz, ch)?;
        let freq = dev.tx_freq(ch)?;
        if !freq.is_finite() || (freq - c.frequency_hz).abs() > FREQUENCY_TOLERANCE_HZ {
            return Err(setup(format!(
                "channel {ch}: requested {} Hz, but the radio tuned to {} Hz (more than {FREQUENCY_TOLERANCE_HZ} Hz off)",
                c.frequency_hz, freq
            )));
        }
        let caps = cfg.model.caps();
        // The analog filter passes everything the samples carry, so B_out alone
        // shapes the output.
        let wanted_bw = caps.max_bandwidth_hz.min(rate);
        let _ = dev.set_tx_bandwidth(wanted_bw, ch);
        let bandwidth = dev.tx_bandwidth(ch)?;
        if !bandwidth.is_finite() || bandwidth < c.bandwidth_hz * (1.0 - 1e-9) {
            return Err(setup(format!(
                "channel {ch}: the radio's analog bandwidth is {} Hz, narrower than the antenna port's B_out {} Hz",
                bandwidth, c.bandwidth_hz
            )));
        }
        dev.set_tx_gain(c.planned_gain_db, ch)?;
        let gain = dev.tx_gain(ch)?;
        let table = cfg
            .calibration
            .channel(c.channel)
            .ok_or_else(|| setup(format!("the calibration has no channel {}", c.channel)))?;
        let device_fs = table
            .full_scale_at(c.frequency_hz, gain)
            .map_err(|e| setup(format!("channel {ch}: at the coerced gain {gain} dB: {e}")))?;
        let achieved = device_fs - c.path_loss_db;
        let error = achieved - c.target_full_scale_dbm;
        if error.abs() > cfg.level_tolerance_db {
            return Err(setup(format!(
                "channel {ch}: the radio set gain {gain} dB (asked {} dB), which gives {achieved:.3} dBm full scale at the DUT, {error:+.3} dB from the port's {:.3} dBm (tolerance {} dB)",
                c.planned_gain_db, c.target_full_scale_dbm, cfg.level_tolerance_db
            )));
        }
        records.push(HilChannelRecord {
            stream: c.stream.clone(),
            channel: c.channel,
            antenna: c.antenna.clone(),
            rate_hz: actual,
            rf_freq_hz: tune.rf_freq_hz,
            dsp_freq_hz: tune.dsp_freq_hz,
            bandwidth_hz: bandwidth,
            gain_db: gain,
            device_full_scale_dbm: device_fs,
            path_loss_db: c.path_loss_db,
            achieved_full_scale_dbm: achieved,
            target_full_scale_dbm: c.target_full_scale_dbm,
            samples: 0,
        });
    }
    let mcr = dev.master_clock_rate()?;
    if let Some(wanted) = cfg.master_clock_hz
        && relative_error(mcr, wanted) > RATE_TOLERANCE
    {
        return Err(setup(format!(
            "requested master clock {wanted} Hz, but the radio runs at {mcr} Hz"
        )));
    }

    let streamer: Vec<usize> = cfg.channels.iter().map(|c| c.channel as usize).collect();
    dev.open_stream(&streamer)?;
    let record = HilDeviceRecord {
        name: cfg.name.clone(),
        model: cfg.model,
        mboard,
        serial,
        clock_source: cfg.clock_source.clone(),
        time_source: cfg.time_source.clone(),
        ref_locked,
        master_clock_hz: mcr,
        start_full_secs: 0,
        start_frac_secs: 0.0,
        channels: records,
    };
    Ok(Radio {
        scratch: vec![Vec::new(); cfg.channels.len()],
        cfg,
        dev,
        record,
        start: None,
        sent_any: false,
        acked: false,
    })
}

/// Wait for a fresh edge, then arm every board before the following edge.
/// Waiting for each board to latch before arming the next offsets their epochs.
fn synchronize(radios: &mut [Radio]) -> Result<(), HilError> {
    let mut shared = Vec::new();
    for radio in radios {
        if radio.cfg.shared_time() {
            shared.push(radio);
        } else {
            radio.dev.set_time_now(TimeSpec::default())?;
        }
    }
    // A board with no PPS can return zero indefinitely. Require evidence
    // of a ticking input on every board before using zero as the latch value.
    for r in &mut shared {
        let before = r.dev.time_last_pps()?;
        if !wait_for(LOCK_TIMEOUT, || {
            let edge = r.dev.time_last_pps()?;
            Ok(edge != before && edge != TimeSpec::default())
        })? {
            return Err(HilError::setup(
                &r.cfg.name,
                "no advancing PPS input within 2 s",
            ));
        }
    }
    let Some(leader) = shared.first_mut() else {
        return Ok(());
    };
    let first = leader.dev.time_last_pps()?;
    let mut observed = Instant::now();
    if !wait_for(LOCK_TIMEOUT, || {
        let edge = leader.dev.time_last_pps()?;
        if edge != first {
            return Ok(true);
        }
        observed = Instant::now();
        Ok(false)
    })? {
        return Err(HilError::setup(&leader.cfg.name, "no PPS edge within 2 s"));
    }
    for r in &mut shared {
        r.dev.set_time_next_pps(TimeSpec::default())?;
    }
    if observed.elapsed() >= Duration::from_millis(800) {
        return Err(HilError::setup(
            "hil.tx",
            "could not arm every radio within one PPS interval",
        ));
    }
    for r in &mut shared {
        if !wait_for(LOCK_TIMEOUT, || {
            Ok(r.dev.time_last_pps()? == TimeSpec::default())
        })? {
            return Err(HilError::setup(
                &r.cfg.name,
                "device time did not latch at the common PPS edge",
            ));
        }
    }
    Ok(())
}

impl Radio {
    /// Turns an asynchronous report into an error where it is one.
    fn check(&mut self, event: AsyncEvent) -> Result<(), HilError> {
        let at = event.time.map_or(String::new(), |t| {
            format!(" at device time {:.6} s", t.as_secs_f64())
        });
        let stream = self.cfg.channels.get(event.channel).map_or_else(
            || format!("channel {}", event.channel),
            |c| format!("stream \"{}\"", c.stream),
        );
        match event.code {
            EventCode::BurstAck => {
                self.acked = true;
                Ok(())
            }
            EventCode::Underflow | EventCode::UnderflowInPacket => Err(HilError::underflow(
                &self.cfg.name,
                format!("{stream} ran out of samples{at}"),
            )),
            EventCode::SeqError | EventCode::SeqErrorInBurst => Err(HilError::transport(
                &self.cfg.name,
                format!("{stream}: packets were lost on the host link{at}"),
            )),
            EventCode::TimeError => Err(HilError::transport(
                &self.cfg.name,
                format!(
                    "{stream}: the first samples arrived after the timed start{at}; raise start_delay"
                ),
            )),
            EventCode::UserPayload | EventCode::Other(_) => Ok(()),
        }
    }

    fn drain_events(&mut self) -> Result<(), HilError> {
        while let Some(e) = self.dev.poll_event(Duration::ZERO)? {
            self.check(e)?;
        }
        Ok(())
    }
}

impl TxSession {
    /// Opens and verifies every radio (module docs). `streams` is the number of
    /// streams each delivered block carries.
    pub fn open(
        radios: Vec<RadioConfig>,
        opener: &Opener,
        uhd_version: String,
        streams: usize,
    ) -> Result<Self, HilError> {
        if radios.is_empty()
            || radios.iter().any(|r| {
                r.channels.is_empty() || r.channels.iter().any(|c| c.stream_index >= streams)
            })
        {
            return Err(HilError::setup(
                "hil.tx",
                "missing radio, channel or input stream",
            ));
        }
        let mut radios = radios
            .into_iter()
            .map(|cfg| configure(cfg, opener))
            .collect::<Result<Vec<_>, _>>()?;
        synchronize(&mut radios)?;
        Ok(Self {
            radios,
            hashes: (0..streams).map(|_| (0, Sha256::new())).collect(),
            uhd_version,
            start_unix_ns: 0,
            started: false,
        })
    }

    /// Chooses every radio's timed start (module docs).
    fn start(&mut self) -> Result<(), HilError> {
        let wall = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos() as u64);
        let mut nows = Vec::with_capacity(self.radios.len());
        for r in &mut self.radios {
            nows.push(r.dev.time_now()?);
        }
        // Radios on a shared PPS share one timebase and one start edge.
        let shared = self
            .radios
            .iter()
            .zip(&nows)
            .filter(|(r, _)| r.cfg.shared_time())
            .map(|(r, now)| now.plus(r.cfg.start_delay))
            .fold(None::<TimeSpec>, |acc, t| match acc {
                Some(a) if a.after(t) => Some(a),
                _ => Some(t),
            })
            .map(TimeSpec::ceil_secs);
        let mut lead = 0.0_f64;
        for (r, now) in self.radios.iter_mut().zip(&nows) {
            let start = match (r.cfg.shared_time(), shared) {
                (true, Some(s)) => s,
                _ => now.plus(r.cfg.start_delay),
            };
            lead = lead.max(start.as_secs_f64() - now.as_secs_f64());
            r.start = Some(start);
            r.record.start_full_secs = start.full_secs;
            r.record.start_frac_secs = start.frac_secs;
        }
        self.start_unix_ns = wall + (lead.max(0.0) * 1e9) as u64;
        self.started = true;
        Ok(())
    }

    /// Sends one block: `streams[i]` is interleaved sc16 of stream `i`.
    pub fn deliver(&mut self, streams: &[&[i16]]) -> Result<(), HilError> {
        if streams.len() != self.hashes.len() {
            return Err(HilError::transport(
                "hil.tx",
                format!(
                    "a block carried {} streams, not {}",
                    streams.len(),
                    self.hashes.len()
                ),
            ));
        }
        for (s, (count, h)) in streams.iter().zip(&mut self.hashes) {
            if !s.len().is_multiple_of(2) {
                return Err(HilError::transport("hil.tx", "incomplete IQ pair"));
            }
            *count += (s.len() / 2) as u64;
            // Feed the digest in batches, keeping the byte order independent of the host.
            let mut bytes = [0_u8; 4096];
            for batch in s.chunks(bytes.len() / 2) {
                for (dst, x) in bytes.as_chunks_mut::<2>().0.iter_mut().zip(batch) {
                    *dst = x.to_le_bytes();
                }
                h.update(&bytes[..batch.len() * 2]);
            }
        }
        if !self.started {
            self.start()?;
        }
        // Per radio: its buffers for this block (conjugated where inverted).
        let mut lens = Vec::with_capacity(self.radios.len());
        for r in &mut self.radios {
            let mut len = None;
            for (k, c) in r.cfg.channels.iter().enumerate() {
                let s = streams[c.stream_index];
                if *len.get_or_insert(s.len()) != s.len() {
                    return Err(HilError::transport(
                        &r.cfg.name,
                        "its channels' blocks differ in length",
                    ));
                }
                if c.inverted {
                    let buf = &mut r.scratch[k];
                    buf.clear();
                    buf.extend(
                        s.as_chunks::<2>()
                            .0
                            .iter()
                            .flat_map(|iq| [iq[0], iq[1].saturating_neg()]),
                    );
                }
            }
            lens.push(len.unwrap_or(0) / 2);
        }
        let mut sent = vec![0usize; self.radios.len()];
        let block_secs = self
            .radios
            .iter()
            .zip(&lens)
            .map(|(r, &n)| n as f64 / r.cfg.rate_hz())
            .fold(0.0, f64::max);
        let mut last_progress = Instant::now();
        loop {
            let mut pending = false;
            for (i, r) in self.radios.iter_mut().enumerate() {
                let (n, done) = (lens[i], sent[i]);
                if done >= n {
                    continue;
                }
                pending = true;
                let buffers: Vec<&[i16]> = r
                    .cfg
                    .channels
                    .iter()
                    .enumerate()
                    .map(|(k, c)| {
                        let s: &[i16] = if c.inverted {
                            &r.scratch[k]
                        } else {
                            streams[c.stream_index]
                        };
                        &s[2 * done..]
                    })
                    .collect();
                let meta = if r.sent_any {
                    SendMeta::default()
                } else {
                    SendMeta {
                        time: r.start,
                        start_of_burst: true,
                        end_of_burst: false,
                    }
                };
                let accepted = r.dev.send(&buffers, meta, SEND_SLICE)?;
                if accepted > 0 {
                    r.sent_any = true;
                    sent[i] += accepted.min(n - done);
                    last_progress = Instant::now();
                }
            }
            if !pending {
                break;
            }
            // Before the first start the radios may hold everything until the start
            // time; afterwards they drain at their rate.
            let stall = self
                .radios
                .iter()
                .map(|r| r.cfg.start_delay)
                .max()
                .unwrap_or_default()
                + Duration::from_secs(1)
                + Duration::from_secs_f64(block_secs * 2.0);
            if last_progress.elapsed() > stall {
                let (i, r) = self
                    .radios
                    .iter()
                    .enumerate()
                    .find(|(i, _)| sent[*i] < lens[*i])
                    .expect("a radio is pending");
                return Err(HilError::transport(
                    &r.cfg.name,
                    format!(
                        "the radio accepted no samples for {:.1} s ({} of {} sent in this block)",
                        stall.as_secs_f64(),
                        sent[i],
                        lens[i]
                    ),
                ));
            }
            for r in &mut self.radios {
                r.drain_events()?;
            }
        }
        for (r, &n) in self.radios.iter_mut().zip(&lens) {
            for c in &mut r.record.channels {
                c.samples += n as u64;
            }
            r.drain_events()?;
        }
        Ok(())
    }

    /// Ends every burst, waits for the acknowledgements until `deadline` (at least
    /// the samples still buffered plus 2 s), and reports per stream (samples, SHA-256
    /// hex) with the manifest record.
    pub fn finish(
        mut self,
        deadline: Option<Instant>,
    ) -> Result<(Vec<(u64, String)>, HilRecord), HilError> {
        if self.started {
            for r in &mut self.radios {
                let empty: Vec<&[i16]> = r.cfg.channels.iter().map(|_| &[][..]).collect();
                r.dev.send(
                    &empty,
                    SendMeta {
                        time: None,
                        start_of_burst: false,
                        end_of_burst: true,
                    },
                    Duration::from_secs(1),
                )?;
            }
            let lead = self
                .radios
                .iter()
                .map(|r| r.cfg.start_delay)
                .max()
                .unwrap_or_default();
            let until = deadline.unwrap_or_else(|| Instant::now() + lead + Duration::from_secs(5));
            for r in &mut self.radios {
                while !r.acked {
                    let left = until.saturating_duration_since(Instant::now());
                    if left.is_zero() {
                        return Err(HilError::transport(
                            &r.cfg.name,
                            "the radio did not acknowledge the end of the burst",
                        ));
                    }
                    if let Some(e) = r.dev.poll_event(left.min(Duration::from_millis(100)))? {
                        r.check(e)?;
                    }
                }
                r.drain_events()?;
            }
        }
        let recordings = self
            .hashes
            .into_iter()
            .map(|(n, h)| (n, hex::encode(h.finalize())))
            .collect();
        Ok((
            recordings,
            HilRecord {
                uhd_version: self.uhd_version,
                start_unix_ns: self.start_unix_ns,
                devices: self.radios.into_iter().map(|r| r.record).collect(),
            },
        ))
    }
}
