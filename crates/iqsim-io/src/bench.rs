//! Each pass sends identical, preallocated samples to one consumer per stream.
//! Only the paced pass contributes byte counts, loss and latency. Delivery starts
//! at actual dispatch, so margin excludes scheduler lateness. The unpaced rate
//! covers up to 200 blocks, excluding setup, drain and finalization.
//!
//! Counts are application bytes, excluding connection management, ZMTP and
//! network headers. Copies count fan-out only. Encoding, hashing and transport
//! copies contribute to timings but are not individually instrumented.
//!
//! * SigMF flushes every stream each block. Final sync and length checks happen
//!   outside the timer. Sent bytes include metadata, received bytes are verified
//!   data file lengths. Short runs can measure the filesystem cache.
//! * Framed TCP uses a shared one-message window and an ACK per DATA. The
//!   sender has no standalone ACK wait. A zero-sample DATA after each paced
//!   group forces it to process the last payload ACK before stopping the timer.
//!   Its header and ACK are included in the totals. This adds a send and may
//!   add a wait at the next dispatch. The unpaced pass needs only one such
//!   message at the end. ACK bytes use the encoded ACK size. The final
//!   message's ACK is inferred from successful completion with ACKs enabled
//!   for every DATA. Session setup and END exchanges are excluded.
//! * VITA-49 uses MTU 1500 and one-second context refresh. Missing data packets
//!   are sent minus those accepted by the continuity checker, including tail
//!   loss and packets unusable after a missing context.
//! * Preview uses one PUB/SUB pair per stream, HWM 16, warmed up with short
//!   probes excluded from all counts. Raw messages have no sequence numbers,
//!   so loss is the shortfall in whole messages. PUB acceptance can hide drops.
//!   Both best-effort sinks measure sender handoff and then allow the
//!   consumer to drain until 50 ms of inactivity.

use std::fs;
use std::io::ErrorKind;
use std::net::{Ipv4Addr, SocketAddr, TcpListener, UdpSocket};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, mpsc};
use std::thread;
use std::time::{Duration, Instant};

use iqsim_contracts::iqframe::{Datatype, Message, StreamContext, UtcTime};
use iqsim_contracts::vita49::{Profile, SampleFormat, Timestamp, stream_id_for};
use iqsim_core::SampleRate;
use serde_json::{Value, json};

use crate::sigmf::{self, SigmfCapture, SigmfGlobal, SigmfWriter};
use crate::vita49::{SamplesRef, StreamConfig, Vita49IoError, Vita49Receiver, Vita49Sender};
use crate::zmq_framed::{FramedConfig, FramedReceiver, FramedSender, ReceiverOptions};
use crate::zmq_preview::{PreviewPublisher, PreviewSubscriber};

const TCP: &str = "tcp://127.0.0.1:*";
const TIMEOUT: Duration = Duration::from_secs(5);
const IDLE: Duration = Duration::from_millis(50);
type ResultOf<T> = Result<T, Box<dyn std::error::Error + Send + Sync>>;

/// Which sink to measure.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BenchSink {
    /// Checked SigMF recordings.
    Sigmf,
    /// Strict framed IQ over loopback TCP.
    ZmqFramed,
    /// VITA-49 over loopback UDP.
    Vita49,
    /// Best-effort raw preview over loopback TCP.
    ZmqPreview,
}

impl BenchSink {
    /// All supported benchmark sinks in report order.
    pub const ALL: [Self; 4] = [Self::Sigmf, Self::ZmqFramed, Self::Vita49, Self::ZmqPreview];

    /// Stable sink identifier used in JSON.
    pub fn name(self) -> &'static str {
        match self {
            Self::Sigmf => "sigmf",
            Self::ZmqFramed => "zmq_framed",
            Self::Vita49 => "vita49",
            Self::ZmqPreview => "zmq_preview",
        }
    }
}

/// Common workload for all sinks.
#[derive(Clone, Debug)]
pub struct SinkBenchConfig {
    /// Complex samples per second per stream.
    pub rate_sps: u64,
    /// Number of simultaneous streams, at least one.
    pub streams: usize,
    /// Complex samples per stream per block.
    pub block_len: usize,
    /// Number of paced blocks.
    pub blocks: u64,
    /// Use complex f32 instead of complex i16.
    pub cf32: bool,
    /// Parent of temporary SigMF recordings, created if necessary.
    pub dir: PathBuf,
}

/// Order statistics using index floor((n − 1) × quantile).
#[derive(Clone, Copy, Debug)]
pub struct Percentiles {
    /// Smallest observation.
    pub min: f64,
    /// Median (lower middle for even lengths).
    pub p50: f64,
    /// 99th percentile.
    pub p99: f64,
    /// Largest observation.
    pub max: f64,
}

impl Percentiles {
    fn sorted(v: &[f64]) -> Self {
        let last = v.len() - 1;
        Self {
            min: v[0],
            p50: v[last / 2],
            p99: v[last - last.div_ceil(100)],
            max: v[last],
        }
    }

    fn to_json(self) -> Value {
        json!({"min": self.min, "p50": self.p50, "p99": self.p99, "max": self.max})
    }
}

/// Observed sink performance. See the [module documentation](crate::bench) for accounting.
#[derive(Clone, Debug)]
pub struct SinkBenchResult {
    /// Stable sink identifier.
    pub sink: &'static str,
    /// File, loopback TCP or loopback UDP.
    pub transport: &'static str,
    /// Complex samples per second per stream.
    pub rate_sps: u64,
    /// Number of streams.
    pub streams: usize,
    /// Complex samples per stream per block.
    pub block_len: usize,
    /// Number of paced blocks.
    pub blocks: u64,
    /// Bytes per complex sample.
    pub bytes_per_sample: u64,
    /// Nominal block period rounded down to nanoseconds.
    pub block_period_ns: u64,
    /// Total offered sample bytes, one copy across all streams.
    pub payload_bytes: u64,
    /// Application bytes handed to the sink, including framing.
    pub sent_bytes: u64,
    /// Offered sample bytes rejected by the publisher before handoff.
    pub sender_rejected_bytes: u64,
    /// Application bytes sent per second of actual paced dispatch time.
    pub sent_bytes_per_s: f64,
    /// Reverse application ACK bytes.
    pub ack_bytes: u64,
    /// Number of framed ACK messages.
    pub ack_messages: u64,
    /// Copies per stream (one destination).
    pub copies: u32,
    /// Excess sent and ACK bytes as a fraction of accepted payload (zero if none).
    pub overhead_fraction: f64,
    /// Time to dispatch all streams, including strict payload ACKs, in ns.
    pub delivery_ns: Percentiles,
    /// Signed block period minus delivery time, in ns.
    pub margin_ns: Percentiles,
    /// Number of dispatches longer than the nominal period.
    pub late_blocks: u64,
    /// Accepted payload bytes per second in the back-to-back pass.
    pub unpaced_bytes_per_s: f64,
    /// Missing VITA data packets or preview messages, zero for file and strict.
    pub consumer_lost: u64,
    /// Sample bytes accepted by the consumer.
    pub consumer_received_bytes: u64,
}

impl SinkBenchResult {
    /// JSON object with the same field names and nested percentile objects.
    pub fn to_json(&self) -> Value {
        json!({
            "sink": self.sink, "transport": self.transport, "rate_sps": self.rate_sps,
            "streams": self.streams, "block_len": self.block_len, "blocks": self.blocks,
            "bytes_per_sample": self.bytes_per_sample, "block_period_ns": self.block_period_ns,
            "payload_bytes": self.payload_bytes, "sent_bytes": self.sent_bytes,
            "sender_rejected_bytes": self.sender_rejected_bytes, "sent_bytes_per_s": self.sent_bytes_per_s,
            "ack_bytes": self.ack_bytes, "ack_messages": self.ack_messages, "copies": self.copies,
            "overhead_fraction": self.overhead_fraction, "delivery_ns": self.delivery_ns.to_json(),
            "margin_ns": self.margin_ns.to_json(), "late_blocks": self.late_blocks,
            "unpaced_bytes_per_s": self.unpaced_bytes_per_s, "consumer_lost": self.consumer_lost,
            "consumer_received_bytes": self.consumer_received_bytes,
        })
    }
}

#[derive(Default)]
struct Counts {
    sent: u64,
    rejected: u64,
    acks: u64,
    ack_bytes: u64,
    lost: u64,
    received: u64,
}

impl Counts {
    fn overhead(&self, offered: u64) -> f64 {
        let accepted = offered - self.rejected;
        if accepted == 0 {
            return 0.0;
        }
        ((self.sent - accepted) as f64 + self.ack_bytes as f64) / accepted as f64
    }
}

struct Pass {
    blocks: u64,
    period: Duration,
    deadline: Instant,
    paced: bool,
    delivery: Vec<f64>,
    elapsed: Duration,
}

/// Run a paced workload and a fresh unpaced pass on the same sink.
///
/// Returns an error for invalid dimensions, a failed sink or consumer, or a
/// timeout. A stalled OS write or sync may finish after the timeout.
pub fn bench_sink(sink: BenchSink, config: &SinkBenchConfig) -> Result<SinkBenchResult, String> {
    benchmark(sink, config).map_err(|e| format!("{} benchmark failed ({e})", sink.name()))
}

fn benchmark(sink: BenchSink, c: &SinkBenchConfig) -> ResultOf<SinkBenchResult> {
    SampleRate::from_hz(c.rate_sps)?;
    if c.streams == 0 || c.streams > u16::MAX as usize || c.block_len == 0 || c.blocks == 0 {
        return Err("need 1..=65535 streams and nonzero block length and count".into());
    }
    let width = if c.cf32 { 8 } else { 4 };
    let len = u32::try_from(c.block_len)?
        .checked_mul(width)
        .ok_or("block exceeds frame size")?;
    let group = u64::from(len) * c.streams as u64;
    let payload = group.checked_mul(c.blocks).ok_or("payload size overflow")?;
    let ns = c.block_len as u64 * 1_000_000_000 / c.rate_sps;
    let period = Duration::from_nanos(ns);
    let span = ns.checked_mul(c.blocks).ok_or("schedule overflow")?;
    // With socket creation denied, libzmq can abort in its internal
    // signaler before bind returns an error. Check loopback first.
    if matches!(sink, BenchSink::ZmqFramed | BenchSink::ZmqPreview) {
        drop(TcpListener::bind((Ipv4Addr::LOCALHOST, 0))?);
    }
    let (mut pass, counts) = run(sink, c.clone(), period, true, span, payload)?;
    let mut burst = c.clone();
    burst.blocks = burst.blocks.min(200);
    let bytes = group * burst.blocks;
    let (unpaced, burst_counts) = run(sink, burst, period, false, 0, bytes)?;
    let (delivery_ns, margin_ns, late_blocks) = summarize(&mut pass.delivery, ns);
    Ok(SinkBenchResult {
        sink: sink.name(),
        transport: match sink {
            BenchSink::Sigmf => "file",
            BenchSink::Vita49 => "udp",
            BenchSink::ZmqFramed | BenchSink::ZmqPreview => "tcp",
        },
        rate_sps: c.rate_sps,
        streams: c.streams,
        block_len: c.block_len,
        blocks: c.blocks,
        bytes_per_sample: width.into(),
        block_period_ns: ns,
        payload_bytes: payload,
        sent_bytes: counts.sent,
        ack_messages: counts.acks,
        ack_bytes: counts.ack_bytes,
        copies: 1,
        sender_rejected_bytes: counts.rejected,
        sent_bytes_per_s: counts.sent as f64 / pass.elapsed.as_secs_f64().max(1e-9),
        overhead_fraction: counts.overhead(payload),
        delivery_ns,
        margin_ns,
        late_blocks,
        unpaced_bytes_per_s: (bytes - burst_counts.rejected) as f64
            / unpaced.elapsed.as_secs_f64().max(1e-9),
        consumer_lost: counts.lost,
        consumer_received_bytes: counts.received,
    })
}

fn summarize(v: &mut [f64], period_ns: u64) -> (Percentiles, Percentiles, u64) {
    v.sort_unstable_by(f64::total_cmp);
    let delivery = Percentiles::sorted(v);
    // Subtraction reverses order. Compute margin quantiles independently.
    v.reverse();
    for t in v.iter_mut() {
        *t = period_ns as f64 - *t;
    }
    (
        delivery,
        Percentiles::sorted(v),
        v.partition_point(|&t| t < 0.0) as u64,
    )
}

// Keep a deadline outside the worker too. File sync and the sender's UDP
// socket have no portable cancellable wait.
fn run(
    sink: BenchSink,
    config: SinkBenchConfig,
    period: Duration,
    paced: bool,
    span: u64,
    bytes: u64,
) -> ResultOf<(Pass, Counts)> {
    let budget = Duration::from_nanos(span) + Duration::from_secs(30 + bytes / (1 << 20));
    let deadline = Instant::now()
        .checked_add(budget)
        .ok_or("deadline overflow")?;
    let worker = spawn(move || {
        let mut pass = Pass {
            blocks: config.blocks,
            period,
            deadline,
            paced,
            delivery: Vec::new(),
            elapsed: Duration::ZERO,
        };
        if paced {
            pass.delivery
                .try_reserve_exact(usize::try_from(config.blocks)?)?;
        }
        let counts = match sink {
            BenchSink::Sigmf => record(&mut pass, &config),
            BenchSink::ZmqFramed => framed(&mut pass, &config),
            BenchSink::Vita49 => vita(&mut pass, &config),
            BenchSink::ZmqPreview => preview(&mut pass, &config),
        }?;
        Ok((pass, counts))
    })?;
    worker.join(deadline)
}

struct Worker<T> {
    handle: thread::JoinHandle<ResultOf<T>>,
    done: mpsc::Receiver<()>,
}

// Avoid waking a watchdog on every millisecond of a timing-sensitive run.
fn spawn<T: Send + 'static>(
    task: impl FnOnce() -> ResultOf<T> + Send + 'static,
) -> ResultOf<Worker<T>> {
    let (notify, done) = mpsc::channel();
    let handle = thread::Builder::new().spawn(move || {
        let result = task();
        let _ = notify.send(());
        result
    })?;
    Ok(Worker { handle, done })
}

impl<T> Worker<T> {
    fn join(self, deadline: Instant) -> ResultOf<T> {
        let left = deadline.saturating_duration_since(Instant::now());
        self.done.recv_timeout(left)?;
        self.handle.join().map_err(|_| "worker panicked")?
    }
}

impl Pass {
    fn measure(&mut self, mut send: impl FnMut(u64) -> ResultOf<()>) -> ResultOf<()> {
        let start = Instant::now();
        let mut due = start;
        for b in 0..self.blocks {
            if self.paced {
                if due >= self.deadline {
                    return Err("pacing deadline exceeded".into());
                }
                let left = due.saturating_duration_since(Instant::now());
                if left > Duration::from_micros(200) {
                    thread::sleep(left - Duration::from_micros(100));
                }
                while Instant::now() < due {
                    std::hint::spin_loop();
                }
                due += self.period;
            }
            let t = Instant::now();
            if t >= self.deadline {
                return Err("pass timed out".into());
            }
            send(b)?;
            if self.paced {
                self.delivery.push(t.elapsed().as_nanos() as f64);
            }
        }
        self.elapsed = start.elapsed();
        Ok(())
    }
}

impl SinkBenchConfig {
    fn payload(&self) -> Vec<u8> {
        vec![0x5a; self.block_len * if self.cf32 { 8 } else { 4 }]
    }

    fn with_samples<T>(&self, f: impl FnOnce(SamplesRef<'_>) -> T) -> T {
        if self.cf32 {
            f(SamplesRef::Cf32(&vec![
                [f32::from_le_bytes([0x5a; 4]); 2];
                self.block_len
            ]))
        } else {
            f(SamplesRef::Ci16(&vec![[0x5a5a; 2]; self.block_len]))
        }
    }

    fn timestamp(&self, first: u64) -> UtcTime {
        UtcTime {
            seconds: (first / self.rate_sps) as i64,
            picoseconds: (u128::from(first % self.rate_sps) * 1_000_000_000_000
                / u128::from(self.rate_sps)) as u64,
            frac: 0,
        }
    }
}

fn record(pass: &mut Pass, c: &SinkBenchConfig) -> ResultOf<Counts> {
    // Exclusively create a child so cleanup never targets the caller's files.
    static NEXT: AtomicU64 = AtomicU64::new(0);
    fs::create_dir_all(&c.dir)?;
    let path = loop {
        let path = c.dir.join(format!(
            "iqsim-bench-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        match fs::create_dir(&path) {
            Ok(()) => break path,
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(e.into()),
        }
    };
    let result = (|| {
        let format = if c.cf32 {
            sigmf::SampleFormat::Cf32Le
        } else {
            sigmf::SampleFormat::Ci16Le
        };
        let mut writers = Vec::new();
        for i in 0..c.streams {
            writers.push(SigmfWriter::create(
                &path,
                &format!("stream{i}"),
                format,
                SigmfGlobal {
                    sample_rate: SampleRate::from_hz(c.rate_sps)?,
                    description: None,
                    recorder: "iqsim".into(),
                },
                vec![SigmfCapture {
                    sample_start: 0,
                    frequency_hz: 1090e6,
                    datetime: None,
                }],
            )?);
        }
        c.with_samples(|samples| {
            pass.measure(|_| {
                for w in &mut writers {
                    match samples {
                        SamplesRef::Ci16(v) => w.write_ci16(v.as_flattened())?,
                        SamplesRef::Cf32(v) => w.write_cf32(v.as_flattened())?,
                    }
                    w.flush()?;
                }
                Ok(())
            })
        })?;
        let mut counts = Counts::default();
        for w in writers {
            let summary = w.finish()?;
            counts.received += summary.byte_len;
            counts.sent += summary.byte_len + fs::metadata(summary.meta_path)?.len();
        }
        Ok(counts)
    })();
    fs::remove_dir_all(path)?;
    result
}

fn framed(pass: &mut Pass, c: &SinkBenchConfig) -> ResultOf<Counts> {
    let payload = c.payload();
    let context = StreamContext {
        version: 1,
        datatype: if c.cf32 {
            Datatype::Cf32Le
        } else {
            Datatype::Ci16Le
        },
        rf_reference_uhz: 1_090_000_000_000_000,
        rate_num: c.rate_sps,
        rate_den: 1,
        bandwidth_uhz: c.rate_sps as i64 * 800_000,
        gain_mdb: 0,
    };
    let mut tx = FramedSender::bind(FramedConfig {
        endpoint: TCP.into(),
        consumers: vec!["bench".into()],
        window_blocks: 1,
        window_bytes: payload.len() as u64,
        epoch: (0, 0),
        streams: (0..c.streams)
            .map(|i| (format!("stream{i}"), context.clone()))
            .collect(),
    })?;
    let mut opts = ReceiverOptions::new(tx.endpoint()?, "bench");
    let idle = if pass.paced {
        TIMEOUT + pass.period
    } else {
        TIMEOUT
    };
    opts.timeout = idle;
    opts.ack_every = 1;
    let consumer = spawn(move || {
        let mut received = 0;
        FramedReceiver::connect(opts)?.run(|_, data| {
            received += data.len() as u64;
            Ok(())
        })?;
        Ok(received)
    })?;
    let sent = (|| -> ResultOf<_> {
        tx.wait_ready(Instant::now() + TIMEOUT)?;
        let paced = pass.paced;
        pass.measure(|b| {
            let first = b * c.block_len as u64;
            let timestamp = c.timestamp(first);
            let deadline = Instant::now() + TIMEOUT;
            for s in 0..c.streams {
                tx.send_block(
                    s,
                    first,
                    timestamp,
                    &payload,
                    c.block_len as u32,
                    deadline,
                    deadline,
                )?;
            }
            if paced || b + 1 == c.blocks {
                // No more payload can be outstanding once this send acquires
                // the single window slot. Its own ACK can wait until next dispatch.
                let next = first + c.block_len as u64;
                tx.send_block(
                    0,
                    next,
                    c.timestamp(next),
                    &[],
                    0,
                    deadline,
                    deadline + idle,
                )?;
            }
            Ok(())
        })?;
        let counters = tx.counters();
        tx.finish(Instant::now() + TIMEOUT)?;
        Ok(counters)
    })();
    let received = consumer.join(Instant::now() + TIMEOUT);
    let counters = sent?;
    // The sender has serviced every ACK except the last empty DATA's at
    // the snapshot. The receiver sends that ACK before processing END.
    let acks = counters.acks + 1;
    if acks != counters.data_messages {
        return Err("unexpected framed ACK count".into());
    }
    let ack = Message::Ack {
        session: 1,
        stream: 0,
        next_block: 1,
    };
    let size: usize = ack.encode().iter().map(Vec::len).sum();
    Ok(Counts {
        sent: counters.header_bytes + counters.payload_bytes,
        acks,
        ack_bytes: acks * size as u64,
        received: received?,
        lost: 0,
        rejected: 0,
    })
}

fn vita(pass: &mut Pass, c: &SinkBenchConfig) -> ResultOf<Counts> {
    let addr = SocketAddr::from((Ipv4Addr::LOCALHOST, 0));
    let socket = UdpSocket::bind(addr)?;
    socket.set_read_timeout(Some(IDLE))?;
    let format = if c.cf32 {
        SampleFormat::Cf32
    } else {
        SampleFormat::Sc16
    };
    let streams = (0..c.streams)
        .map(|i| {
            let name = format!("stream{i}");
            StreamConfig {
                stream_id: stream_id_for(&name),
                name,
                format,
                sample_rate: (c.rate_sps, 1),
                bandwidth_hz: c.rate_sps as f64 * 0.8,
                rf_reference_hz: 1090e6,
                gain_db: 0.0,
                context_interval_samples: c.rate_sps,
            }
        })
        .collect();
    let mut tx = Vita49Sender::new(socket.local_addr()?, addr, Profile::default(), streams)?;
    let sending = Arc::new(());
    let sender = Arc::downgrade(&sending);
    let deadline = pass.deadline;
    let consumer = spawn(move || {
        let mut rx = Vita49Receiver::new(false);
        let mut buf = [0; 1500];
        loop {
            if Instant::now() >= deadline {
                return Err("UDP consumer timed out".into());
            }
            let draining = sender.strong_count() == 0;
            match socket.recv(&mut buf) {
                Ok(n) => match rx.feed_datagram(&buf[..n]) {
                    Ok(_) | Err(Vita49IoError::MissingContext(_)) => (),
                    Err(e) => return Err(e.into()),
                },
                Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                    if draining {
                        break;
                    }
                }
                Err(e) => return Err(e.into()),
            }
        }
        Ok(rx.report())
    })?;
    let sent = c.with_samples(|samples| {
        pass.measure(|b| {
            let first = b * c.block_len as u64;
            let time = c.timestamp(first);
            let ts = Timestamp {
                integer_s: time.seconds.try_into()?,
                fractional_ps: time.picoseconds,
            };
            for i in 0..c.streams {
                tx.send_block(i, first, ts, samples)?;
            }
            Ok(())
        })
    });
    drop(sending);
    let summary = tx.finish();
    let report = consumer.join(Instant::now() + TIMEOUT)?;
    sent?;
    let packets: u64 = summary.iter().map(|s| s.packets).sum();
    let accepted: u64 = report
        .streams
        .values()
        .map(|s| s.packets - s.totals.duplicates - s.totals.reordered)
        .sum();
    Ok(Counts {
        sent: summary.iter().map(|s| s.datagram_bytes).sum(),
        received: report.streams.values().map(|s| s.samples).sum::<u64>()
            * format.bytes_per_sample() as u64,
        lost: packets
            .checked_sub(accepted)
            .ok_or("unexpected UDP packets")?,
        ..Counts::default()
    })
}

fn preview(pass: &mut Pass, c: &SinkBenchConfig) -> ResultOf<Counts> {
    let payload = c.payload();
    let len = payload.len();
    let blocks = c.blocks;
    let deadline = pass.deadline;
    let sending = Arc::new(());
    let mut publishers = Vec::new();
    let mut consumers = Vec::new();
    for _ in 0..c.streams {
        let mut tx = PreviewPublisher::bind(TCP, 16)?;
        let rx = PreviewSubscriber::connect(&tx.endpoint()?, 16)?;
        // PUB has no subscription handshake. A one-byte probe cannot be
        // confused with a block, even if several probes are still queued.
        let ready_by = Instant::now() + TIMEOUT;
        loop {
            if Instant::now() >= ready_by {
                return Err("preview subscription timed out".into());
            }
            tx.publish(&[0]);
            if rx.recv(Duration::from_millis(5))?.is_some() {
                break;
            }
        }
        publishers.push(tx);
        let sender = Arc::downgrade(&sending);
        consumers.push(spawn(move || {
            let mut received = 0u64;
            while received < blocks {
                if Instant::now() >= deadline {
                    return Err("preview consumer timed out".into());
                }
                let draining = sender.strong_count() == 0;
                match rx.recv(IDLE)? {
                    Some(data) if data.len() == len => received += 1,
                    Some(data) if data == [0] => (),
                    Some(_) => return Err("unexpected preview message length".into()),
                    None if draining => break,
                    None => (),
                }
            }
            Ok(received)
        })?);
    }
    let expected = blocks * c.streams as u64;
    let mut sent = 0;
    let result = pass.measure(|_| {
        for tx in &mut publishers {
            if tx.publish(&payload) {
                sent += len as u64;
            }
        }
        Ok(())
    });
    drop(sending);
    let mut received = 0;
    let drain_by = Instant::now() + TIMEOUT;
    for consumer in consumers {
        received += consumer.join(drain_by)?;
    }
    result?;
    Ok(Counts {
        sent,
        rejected: expected * len as u64 - sent,
        received: received * len as u64,
        lost: expected - received,
        ..Counts::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preview_rejection_is_separate_from_overhead() {
        for rejected in [0, 20, 100] {
            let c = Counts {
                sent: 100 - rejected,
                rejected,
                ..Counts::default()
            };
            assert_eq!(c.overhead(100), 0.0);
        }
    }

    fn tiny() -> SinkBenchConfig {
        SinkBenchConfig {
            rate_sps: 1_000_000,
            streams: 2,
            block_len: 1000,
            blocks: 20,
            cf32: false,
            dir: std::env::temp_dir(),
        }
    }

    fn check(sink: BenchSink, c: &SinkBenchConfig) -> SinkBenchResult {
        let r = bench_sink(sink, c).unwrap();
        let width = if c.cf32 { 8 } else { 4 };
        assert_eq!(r.payload_bytes, 2 * 1000 * width * 20);
        assert!(r.sent_bytes >= r.payload_bytes - r.sender_rejected_bytes);
        assert!(r.sent_bytes_per_s > 0.0);
        assert_eq!(r.block_period_ns, 1_000_000);
        assert_eq!(r.bytes_per_sample, width);
        assert_eq!(r.copies, 1);
        if matches!(sink, BenchSink::Sigmf | BenchSink::ZmqFramed) {
            assert_eq!(r.consumer_received_bytes, r.payload_bytes);
            assert_eq!(r.consumer_lost, 0);
        }
        if sink != BenchSink::ZmqFramed {
            assert_eq!((r.ack_bytes, r.ack_messages), (0, 0));
        }
        let j = r.to_json();
        assert_eq!(j["sink"], sink.name());
        assert_eq!(j["transport"], r.transport);
        for key in [
            "rate_sps",
            "streams",
            "block_len",
            "blocks",
            "bytes_per_sample",
            "block_period_ns",
            "payload_bytes",
            "sent_bytes",
            "ack_bytes",
            "ack_messages",
            "copies",
            "overhead_fraction",
            "late_blocks",
            "unpaced_bytes_per_s",
            "consumer_lost",
            "consumer_received_bytes",
        ] {
            assert!(j[key].is_number(), "{key}");
        }
        for key in ["delivery_ns", "margin_ns"] {
            for p in ["min", "p50", "p99", "max"] {
                assert!(j[key][p].is_number(), "{key}.{p}");
            }
        }
        r
    }

    #[test]
    fn sigmf_recordings_are_removed() {
        let mut c = tiny();
        c.dir
            .push(format!("iqsim-bench-test-{}", std::process::id()));
        fs::create_dir(&c.dir).unwrap();
        let collision = c.dir.join(format!("iqsim-bench-{}-0", std::process::id()));
        fs::create_dir(&collision).unwrap();
        let keep = collision.join("prior.data");
        fs::write(&keep, b"keep").unwrap();
        let r = check(BenchSink::Sigmf, &c);
        assert_eq!(fs::read(&keep).unwrap(), b"keep");
        fs::remove_file(keep).unwrap();
        fs::remove_dir(collision).unwrap();
        assert_eq!(r.transport, "file");
        assert!(r.sent_bytes > r.payload_bytes);
        c.cf32 = true;
        check(BenchSink::Sigmf, &c);
        fs::remove_dir(c.dir).unwrap();
    }

    #[test]
    fn framed_counts_data_and_ack_frames() {
        let r = check(BenchSink::ZmqFramed, &tiny());
        assert_eq!(r.transport, "tcp");
        let messages = 20 * (2 + 1);
        assert_eq!(r.sent_bytes, r.payload_bytes + messages * 72);
        assert_eq!(r.ack_messages, messages);
        assert_eq!(r.ack_bytes, messages * 26);
        check(
            BenchSink::ZmqFramed,
            &SinkBenchConfig {
                cf32: true,
                ..tiny()
            },
        );
    }

    #[test]
    fn vita_counts_context_and_packet_headers() {
        let r = check(BenchSink::Vita49, &tiny());
        assert_eq!(r.transport, "udp");
        // Three data packets per stream per block plus initial contexts.
        assert!(r.sent_bytes > r.payload_bytes + 20 * 2 * 3 * 20);
        assert!(r.consumer_lost <= 20 * 2 * 3);
        assert!(r.consumer_received_bytes <= r.payload_bytes);
        check(
            BenchSink::Vita49,
            &SinkBenchConfig {
                cf32: true,
                ..tiny()
            },
        );
    }

    #[test]
    fn preview_counts_whole_messages() {
        let r = check(BenchSink::ZmqPreview, &tiny());
        assert_eq!(r.transport, "tcp");
        assert_eq!(r.sent_bytes, r.payload_bytes);
        assert_eq!(
            r.consumer_received_bytes + r.consumer_lost * 4000,
            r.payload_bytes
        );
        check(
            BenchSink::ZmqPreview,
            &SinkBenchConfig {
                cf32: true,
                ..tiny()
            },
        );
    }

    #[test]
    fn signed_margins_reverse_the_distribution() {
        let (delivery, margin, late) = summarize(&mut [13.0, 7.0, 11.0, 10.0], 10);
        assert_eq!(late, 2);
        assert_eq!((delivery.p50, delivery.p99), (10.0, 11.0));
        assert_eq!(
            (margin.min, margin.p50, margin.p99, margin.max),
            (-3.0, -1.0, 0.0, 3.0)
        );
    }

    #[test]
    fn expired_join_returns_an_error_for_a_blocked_worker() {
        let (release, wait) = mpsc::channel::<()>();
        let worker = spawn(move || Ok(wait.recv_timeout(TIMEOUT)?)).unwrap();
        assert!(worker.join(Instant::now()).is_err());
        drop(release);
    }

    #[test]
    fn rejects_invalid_dimensions() {
        for bad in [
            SinkBenchConfig {
                streams: 0,
                ..tiny()
            },
            SinkBenchConfig {
                block_len: 0,
                ..tiny()
            },
            SinkBenchConfig {
                blocks: 0,
                ..tiny()
            },
            SinkBenchConfig {
                rate_sps: 0,
                ..tiny()
            },
            SinkBenchConfig {
                blocks: u64::MAX,
                ..tiny()
            },
            SinkBenchConfig {
                block_len: usize::MAX,
                ..tiny()
            },
        ] {
            assert!(bench_sink(BenchSink::Sigmf, &bad).is_err());
        }
    }
}
