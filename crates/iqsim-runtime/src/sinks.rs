//! Required output sinks behind one replaceable interface (prompt 15, contracts §7).
//!
//! The scheduler's required-delivery worker owns one [`Sinks`] value. It holds one
//! [`BlockSink`] per configured sink (SigMF recording, strict framed ZMQ, VITA-49 UDP,
//! or a hashing stand-in for replay), each with the streams attached to it. A block is
//! delivered to every sink in declaration order; any sink error fails the run.
//!
//! Per-block metadata comes from [`StreamMeta`]: the first output-sample index of the
//! block and its reported (timestamp-clock) time, which labels the sample acquired at
//! the ClockMap instant of render index `j·M`. No truth field reaches a sink.
//!
//! The optional preview (`zmq_preview` sinks) is not a required sink: it is fed from
//! the scheduler's bounded, non-blocking preview channel on its own thread
//! ([`spawn_preview`]), so it can never stall required output.

use std::sync::Arc;
use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use iqsim_contracts::iqframe::{Datatype, StreamContext, UtcTime};
use iqsim_core::{ReportedClock, ReportedTime, SampleIndex, SamplingClock};
use iqsim_io::vita49::{SamplesRef, StreamConfig, Vita49Sender};
use iqsim_io::zmq_framed::{FramedConfig, FramedSender};
use iqsim_io::zmq_preview::PreviewPublisher;
use iqsim_receiver::{OutputFormat, ReceiverChannelState, Samples};

use crate::offline::{RunError, output_rate};
use crate::pipeline::{OutputBlock, RequiredSink};
use crate::plan::{ResolvedSink, RunPlan};
use crate::scene::SceneError;

/// (record path, sample count, SHA-256 hex) of one stream on one sink.
pub(crate) type Recording = (String, u64, String);

/// Consumer-visible description of one stream.
#[derive(Clone, Debug)]
pub(crate) struct StreamMeta {
    /// Index into the plan's streams.
    pub index: usize,
    /// Stream id.
    pub id: String,
    /// Sample format.
    pub format: OutputFormat,
    /// Render samples per output sample.
    pub factor: u64,
    clock: SamplingClock,
    timestamp: ReportedClock,
    /// UTC of reported time 0.
    pub epoch: (i64, u32),
    /// RF reference (centre), µHz.
    pub center_uhz: i64,
    /// Output rate.
    pub rate: (u64, u64),
    /// Two-sided bandwidth (twice the final passband edge), µHz.
    pub bandwidth_uhz: i64,
    /// Fixed front-end gain, mdB (0 without a front end).
    pub gain_mdb: i32,
}

impl StreamMeta {
    /// The description of plan stream `index`.
    pub fn new(plan: &RunPlan, index: usize) -> Result<Self, RunError> {
        let s = &plan.streams[index];
        let out = output_rate(s)?;
        let (factor, edge) = match &s.resolved.chain {
            Some(c) => match &c.decimation {
                Some(d) => (u64::from(d.factor), d.filter.passband_edge_uhz),
                None => (1, s.resolved.response.passband_edge_uhz),
            },
            None => (1, s.resolved.response.passband_edge_uhz),
        };
        // Cross-check the factor against the chain state (the output rate).
        if let Some(c) = s.chain {
            let _ = ReceiverChannelState::new(c)?;
        }
        let gain_db = s
            .resolved
            .chain
            .as_ref()
            .and_then(|c| c.front_end.as_ref())
            .map_or(0.0, |f| f.gain_db);
        Ok(Self {
            index,
            id: s.resolved.id.clone(),
            format: s.format,
            factor,
            clock: s.clock.clone(),
            timestamp: s.timestamp.clone(),
            epoch: (plan.resolved.epoch_unix_seconds, plan.resolved.epoch_nanos),
            center_uhz: s.resolved.center_uhz,
            rate: (out.num(), out.den()),
            bandwidth_uhz: edge.saturating_mul(2),
            gain_mdb: libm::round(gain_db * 1000.0) as i32,
        })
    }

    /// Reported time of output sample `first`.
    pub fn reported(&self, first: u64) -> Result<ReportedTime, RunError> {
        let n = first
            .checked_mul(self.factor)
            .ok_or_else(|| RunError::Io("output index overflows the render index".into()))?;
        Ok(self
            .timestamp
            .label_sample(&self.clock, SampleIndex::new(n))
            .map_err(SceneError::Time)?)
    }

    /// The framed-IQ context of this stream.
    pub fn framed_context(&self) -> StreamContext {
        StreamContext {
            version: 1,
            datatype: match self.format {
                OutputFormat::Ci16 => Datatype::Ci16Le,
                OutputFormat::Cf32 => Datatype::Cf32Le,
            },
            rf_reference_uhz: self.center_uhz,
            rate_num: self.rate.0,
            rate_den: self.rate.1,
            bandwidth_uhz: self.bandwidth_uhz,
            gain_mdb: self.gain_mdb,
        }
    }
}

/// Complex samples in a block (interleaved I/Q values / 2).
fn complex_len(s: &Samples) -> usize {
    match s {
        Samples::Ci16(v) => v.len() / 2,
        Samples::Cf32(v) => v.len() / 2,
    }
}

/// Little-endian bytes of the samples (the SigMF, framed and preview byte order).
pub(crate) fn le_bytes(s: &Samples) -> Vec<u8> {
    match s {
        Samples::Ci16(v) => v.iter().flat_map(|x| x.to_le_bytes()).collect(),
        Samples::Cf32(v) => v.iter().flat_map(|x| x.to_le_bytes()).collect(),
    }
}

/// One configured sink with its attached streams.
pub(crate) trait BlockSink: Send {
    /// Delivers one block: `streams[k]` are the samples of attached stream `k`.
    fn deliver(&mut self, streams: &[&Samples], deadline: Option<Instant>) -> Result<(), RunError>;
    /// Allowance for closing the sink.
    fn finish_timeout(&self) -> Duration;
    /// Closes the sink; one recording per attached stream, in order.
    fn finish(self: Box<Self>, deadline: Option<Instant>) -> Result<Vec<Recording>, RunError>;
}

/// A sink built from per-stream writers (SigMF files, replay hashing).
pub(crate) struct PerStream<S> {
    pub writers: Vec<S>,
    pub write: fn(&mut S, &Samples) -> Result<(), RunError>,
    pub close: fn(S) -> Result<Recording, RunError>,
    pub timeout: Duration,
}

impl<S: Send> BlockSink for PerStream<S> {
    fn deliver(&mut self, streams: &[&Samples], _: Option<Instant>) -> Result<(), RunError> {
        for (w, s) in self.writers.iter_mut().zip(streams) {
            (self.write)(w, s)?;
        }
        Ok(())
    }

    fn finish_timeout(&self) -> Duration {
        self.timeout
    }

    fn finish(self: Box<Self>, _: Option<Instant>) -> Result<Vec<Recording>, RunError> {
        let close = self.close;
        self.writers.into_iter().map(close).collect()
    }
}

fn sink_err(sink: &str, e: impl std::fmt::Display) -> RunError {
    RunError::Sink {
        sink: sink.to_owned(),
        message: e.to_string(),
    }
}

fn ps_duration(ps: i64) -> Duration {
    Duration::from_nanos(u64::try_from(ps / 1000).unwrap_or(0))
}

/// The record path of a network sink's stream (the configured endpoint, so a
/// wildcard port records identically in replay).
pub(crate) fn network_path(sink: &ResolvedSink, stream: &str) -> String {
    format!("{}#{stream}", sink.endpoint)
}

/// Strict framed ZMQ delivery (module docs of [`iqsim_io::zmq_framed`]).
pub(crate) struct FramedSink {
    name: String,
    endpoint: String,
    sender: FramedSender,
    streams: Vec<StreamMeta>,
    counts: Vec<u64>,
    operation_timeout: Duration,
}

impl FramedSink {
    /// Binds and waits for every consumer's READY (the startup timeout).
    pub fn start(sink: &ResolvedSink, streams: Vec<StreamMeta>) -> Result<Self, RunError> {
        let epoch = streams.first().map_or((0, 0), |s| s.epoch);
        let config = FramedConfig {
            endpoint: sink.endpoint.clone(),
            consumers: sink.consumers.clone(),
            window_blocks: sink.window_blocks.unwrap_or(8) as usize,
            window_bytes: sink.window_bytes.unwrap_or(64 << 20),
            epoch,
            streams: streams
                .iter()
                .map(|s| (s.id.clone(), s.framed_context()))
                .collect(),
        };
        let mut sender = FramedSender::bind(config).map_err(|e| sink_err(&sink.name, e))?;
        let startup = ps_duration(sink.startup_timeout_ps.unwrap_or(30_000_000_000_000));
        sender
            .wait_ready(Instant::now() + startup)
            .map_err(|e| sink_err(&sink.name, e))?;
        Ok(Self {
            name: sink.name.clone(),
            endpoint: sink.endpoint.clone(),
            counts: vec![0; streams.len()],
            streams,
            sender,
            operation_timeout: ps_duration(sink.operation_timeout_ps.unwrap_or(30_000_000_000_000)),
        })
    }
}

impl BlockSink for FramedSink {
    fn deliver(&mut self, streams: &[&Samples], deadline: Option<Instant>) -> Result<(), RunError> {
        // Real time: the block's delivery deadline bounds both window admission and
        // its acknowledgement (checked at the next block and at end of stream).
        // Offline: the operation timeout from now.
        let deadline = deadline.unwrap_or_else(|| Instant::now() + self.operation_timeout);
        for (k, samples) in streams.iter().enumerate() {
            let meta = &self.streams[k];
            let first = self.counts[k];
            let r = meta.reported(first)?;
            let ts = UtcTime::from_reported(meta.epoch.0, meta.epoch.1, r.ps, r.frac)
                .ok_or_else(|| sink_err(&self.name, "reported time out of range"))?;
            let n = complex_len(samples);
            self.sender
                .send_block(
                    k,
                    first,
                    ts,
                    &le_bytes(samples),
                    n as u32,
                    deadline,
                    deadline,
                )
                .map_err(|e| sink_err(&self.name, e))?;
            self.counts[k] += n as u64;
        }
        Ok(())
    }

    fn finish_timeout(&self) -> Duration {
        self.operation_timeout
    }

    fn finish(self: Box<Self>, deadline: Option<Instant>) -> Result<Vec<Recording>, RunError> {
        // Its own operation timeout bounds END_ACK even when another sink's longer
        // allowance sets the shared deadline.
        let own = Instant::now() + self.operation_timeout;
        let deadline = deadline.map_or(own, |d| d.min(own));
        let name = self.name.clone();
        let summary = self
            .sender
            .finish(deadline)
            .map_err(|e| sink_err(&name, e))?;
        Ok(summary
            .into_iter()
            .map(|s| {
                (
                    format!("{}#{}", self.endpoint, s.name),
                    s.samples,
                    hex::encode(s.sha256),
                )
            })
            .collect())
    }
}

/// VITA-49 over UDP (no delivery guarantee; contracts §7).
pub(crate) struct VitaSink {
    name: String,
    endpoint: String,
    sender: Vita49Sender,
    streams: Vec<StreamMeta>,
    counts: Vec<u64>,
}

impl VitaSink {
    /// Binds the UDP socket.
    pub fn start(sink: &ResolvedSink, streams: Vec<StreamMeta>) -> Result<Self, RunError> {
        let dest: std::net::SocketAddr = sink
            .endpoint
            .strip_prefix("udp://")
            .unwrap_or(&sink.endpoint)
            .parse()
            .map_err(|e| sink_err(&sink.name, e))?;
        let bind: std::net::SocketAddr = sink
            .bind
            .as_deref()
            .unwrap_or("0.0.0.0:0")
            .parse()
            .map_err(|e| sink_err(&sink.name, e))?;
        let interval_ps = sink.context_interval_ps.unwrap_or(1_000_000_000_000);
        let configs = streams
            .iter()
            .map(|s| {
                // Samples per context interval, at least one.
                let n = (i128::from(interval_ps) * i128::from(s.rate.0)
                    / (i128::from(s.rate.1) * 1_000_000_000_000))
                    .max(1);
                StreamConfig {
                    name: s.id.clone(),
                    stream_id: iqsim_contracts::vita49::stream_id_for(&s.id),
                    format: match s.format {
                        OutputFormat::Ci16 => iqsim_contracts::vita49::SampleFormat::Sc16,
                        OutputFormat::Cf32 => iqsim_contracts::vita49::SampleFormat::Cf32,
                    },
                    sample_rate: s.rate,
                    bandwidth_hz: s.bandwidth_uhz as f64 * 1e-6,
                    rf_reference_hz: s.center_uhz as f64 * 1e-6,
                    gain_db: f64::from(s.gain_mdb) * 1e-3,
                    context_interval_samples: u64::try_from(n).unwrap_or(u64::MAX),
                }
            })
            .collect();
        let profile = iqsim_contracts::vita49::Profile {
            mtu: sink.mtu.unwrap_or(1500),
        };
        let sender =
            Vita49Sender::new(dest, bind, profile, configs).map_err(|e| sink_err(&sink.name, e))?;
        Ok(Self {
            name: sink.name.clone(),
            endpoint: sink.endpoint.clone(),
            counts: vec![0; streams.len()],
            streams,
            sender,
        })
    }
}

impl BlockSink for VitaSink {
    fn deliver(&mut self, streams: &[&Samples], _: Option<Instant>) -> Result<(), RunError> {
        for (k, samples) in streams.iter().enumerate() {
            let meta = &self.streams[k];
            let first = self.counts[k];
            // Every packet (and context packet) is labelled at its own first sample
            // through the sampling and timestamp clocks, not by nominal spacing from the
            // block start. VITA-49 carries whole picoseconds: the sub-ps fraction is
            // floored.
            let mut failure = None;
            let mut time_of = |index: u64| {
                let r = meta.reported(index).map_err(|e| {
                    failure = Some(e);
                    iqsim_io::vita49::Vita49IoError::Overflow
                })?;
                iqsim_contracts::vita49::Timestamp::from_reported(meta.epoch.0, meta.epoch.1, r.ps)
                    .map_err(iqsim_io::vita49::Vita49IoError::Codec)
            };
            // Interleaved I/Q viewed as pairs: no copy.
            let samples_ref = match samples {
                Samples::Ci16(v) => SamplesRef::Ci16(v.as_chunks::<2>().0),
                Samples::Cf32(v) => SamplesRef::Cf32(v.as_chunks::<2>().0),
            };
            let sent = self
                .sender
                .send_block_clocked(k, first, samples_ref, &mut time_of);
            if let Some(e) = failure {
                return Err(e);
            }
            sent.map_err(|e| sink_err(&self.name, e))?;
            self.counts[k] += complex_len(samples) as u64;
        }
        Ok(())
    }

    fn finish_timeout(&self) -> Duration {
        Duration::from_secs(1)
    }

    fn finish(self: Box<Self>, _: Option<Instant>) -> Result<Vec<Recording>, RunError> {
        Ok(self
            .sender
            .finish()
            .into_iter()
            .map(|s| (format!("{}#{}", self.endpoint, s.name), s.samples, s.sha256))
            .collect())
    }
}

/// Every required sink of a run: (name, attached plan-stream indices, sink).
pub(crate) struct Sinks {
    pub sinks: Vec<(String, Vec<usize>, Box<dyn BlockSink>)>,
}

impl RequiredSink for Sinks {
    type Output = Vec<(String, Vec<Recording>)>;

    fn deliver(&mut self, block: &OutputBlock, deadline: Option<Instant>) -> Result<(), RunError> {
        for (name, attached, sink) in &mut self.sinks {
            let mut streams = Vec::with_capacity(attached.len());
            for i in attached.iter() {
                let s = block
                    .streams
                    .iter()
                    .find(|(j, _)| j == i)
                    .map(|(_, s)| s)
                    .ok_or_else(|| sink_err(name, format!("block lacks stream {i}")))?;
                streams.push(s);
            }
            sink.deliver(&streams, deadline)?;
        }
        Ok(())
    }

    fn finish_timeout(&self, _: Duration) -> Duration {
        self.sinks
            .iter()
            .map(|(_, _, s)| s.finish_timeout())
            .max()
            .unwrap_or(Duration::from_secs(5))
    }

    fn finish(self, deadline: Option<Instant>) -> Result<Self::Output, RunError> {
        self.sinks
            .into_iter()
            .map(|(name, _, sink)| Ok((name, sink.finish(deadline)?)))
            .collect()
    }
}

/// A running preview thread.
pub(crate) struct Preview {
    handle: JoinHandle<u64>,
}

impl Preview {
    /// Waits for the thread (after the scheduler dropped its sender) and returns the
    /// blocks the PUB sockets refused.
    pub fn join(self) -> u64 {
        self.handle.join().unwrap_or(0)
    }
}

/// The scheduler's end of the preview channel and the thread behind it.
pub(crate) type PreviewHandle = (SyncSender<Arc<OutputBlock>>, Preview);

/// Binds one PUB socket per preview sink and publishes blocks from a bounded channel
/// on a dedicated thread. Returns `None` when the run has no preview sink.
pub(crate) fn spawn_preview(plan: &RunPlan) -> Result<Option<PreviewHandle>, RunError> {
    let mut publishers: Vec<(Vec<usize>, PreviewPublisher)> = Vec::new();
    let mut depth = 1;
    for k in plan
        .resolved
        .network_sinks
        .iter()
        .filter(|k| k.kind == "zmq_preview")
    {
        let streams: Vec<usize> = plan
            .streams
            .iter()
            .enumerate()
            .filter(|(_, s)| s.resolved.sinks.contains(&k.name))
            .map(|(i, _)| i)
            .collect();
        let queue = k.queue_blocks.unwrap_or(16);
        depth = depth.max(queue as usize);
        let p = PreviewPublisher::bind(&k.endpoint, queue).map_err(|e| sink_err(&k.name, e))?;
        publishers.push((streams, p));
    }
    if publishers.is_empty() {
        return Ok(None);
    }
    let (tx, rx): (SyncSender<Arc<OutputBlock>>, Receiver<Arc<OutputBlock>>) = sync_channel(depth);
    let handle = std::thread::Builder::new()
        .name("preview".into())
        .spawn(move || {
            while let Ok(block) = rx.recv() {
                for (streams, p) in &mut publishers {
                    for (i, s) in &block.streams {
                        if streams.contains(i) {
                            p.publish(&le_bytes(s));
                        }
                    }
                }
            }
            publishers.iter().map(|(_, p)| p.dropped()).sum()
        })
        .map_err(|e| RunError::Io(e.to_string()))?;
    Ok(Some((tx, Preview { handle })))
}

/// The radios of a hardware-in-the-loop run behind the [`BlockSink`] interface
/// (contracts §27). Attached streams arrive in plan order; the hardware sink takes
/// them in `[[hil.tx]]` order.
pub(crate) struct RadioSink {
    sink: Option<Box<dyn crate::hil::HardwareSink>>,
    /// For each mapping, its index among the attached streams.
    order: Vec<usize>,
    /// For each attached stream: its record path and its first mapping.
    attached: Vec<(String, usize)>,
    block: u64,
    lead: Duration,
    record: Arc<std::sync::Mutex<Option<iqsim_contracts::hil::HilRecord>>>,
}

impl RadioSink {
    /// Wraps the executable's hardware sink.
    pub fn new(
        hil: &crate::hil::ResolvedHil,
        streams: &[StreamMeta],
        sink: Box<dyn crate::hil::HardwareSink>,
        record: Arc<std::sync::Mutex<Option<iqsim_contracts::hil::HilRecord>>>,
    ) -> Result<Self, RunError> {
        let missing = |id: &str| RunError::Sink {
            sink: crate::hil::HIL_SINK.to_owned(),
            message: format!("stream \"{id}\" is not attached"),
        };
        let order = hil
            .tx
            .iter()
            .map(|t| {
                streams
                    .iter()
                    .position(|m| m.id == t.stream)
                    .ok_or_else(|| missing(&t.stream))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let attached = streams
            .iter()
            .map(|m| {
                hil.tx
                    .iter()
                    .position(|t| t.stream == m.id)
                    .map(|k| (crate::hil::record_path(hil, &m.id), k))
                    .ok_or_else(|| missing(&m.id))
            })
            .collect::<Result<Vec<_>, _>>()?;
        Ok(Self {
            sink: Some(sink),
            order,
            attached,
            block: 0,
            lead: Duration::from_nanos(
                hil.devices
                    .iter()
                    .map(|d| d.start_delay_ps as u64 / 1000)
                    .max()
                    .unwrap_or_default(),
            ),
            record,
        })
    }
}

impl BlockSink for RadioSink {
    fn deliver(&mut self, streams: &[&Samples], _: Option<Instant>) -> Result<(), RunError> {
        let sink = self.sink.as_mut().expect("radio sink is open");
        sink.deliver(crate::hil::HardwareBlock {
            number: self.block,
            streams: self.order.iter().map(|&i| streams[i]).collect(),
        })?;
        self.block += 1;
        Ok(())
    }

    fn finish_timeout(&self) -> Duration {
        // Short runs can finish queuing before the timed start.
        self.lead + Duration::from_secs(5)
    }

    fn finish(mut self: Box<Self>, deadline: Option<Instant>) -> Result<Vec<Recording>, RunError> {
        let sink = self.sink.take().expect("radio sink is open");
        let out = sink.finish(deadline)?;
        if out.recordings.len() != self.order.len() {
            return Err(sink_err(
                crate::hil::HIL_SINK,
                "the radio sink reported a different number of streams",
            ));
        }
        if let Ok(mut slot) = self.record.lock() {
            *slot = Some(out.record);
        }
        Ok(self
            .attached
            .iter()
            .map(|(path, k)| {
                let (count, sha) = out.recordings[*k].clone();
                (path.clone(), count, sha)
            })
            .collect())
    }
}
