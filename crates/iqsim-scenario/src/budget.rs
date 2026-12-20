//! Output and shared-resource budget (contracts §8; plan "Interfaces", IQ outputs).
//!
//! Every sink's traffic is summed along every shared resource it names (NIC, disk,
//! USB controller, PCIe link or root): payload, protocol framing and packet
//! overhead, acknowledgements and fan-out copies, plus the i64 emitter-partition
//! transfers of multi-GPU rendering (none until prompt 21). The rates are those of
//! real-time pacing; an offline run produces the same bytes more slowly.
//!
//! Bytes are counted block by block, as the sinks send them, over one second of
//! blocks, then divided by that time.
//!
//! - **Payload:** a block's output samples (render samples ⌈bL/M⌉ … for a
//!   decimation factor M) × bytes per complex sample (4 for `ci16_le`, 8 for
//!   `cf32_le`), exactly.
//! - **SigMF:** the payload is written to disk; nothing else is counted.
//! - **Strict framed ZMQ:** per block, stream and consumer one DATA message (the
//!   72-byte IQSF header frame and the payload frame, each with its ZMTP frame
//!   header) and one IQSF ACK back (its own TCP segment). Over TCP each message is
//!   cut into ⌈len / MSS⌉ segments of its own (MSS 1448: MTU 1500, IPv4 20 + TCP 32
//!   with timestamps), each with 38 bytes of Ethernet framing (preamble, header,
//!   FCS and inter-frame gap), and the receiver acknowledges every second segment.
//!   Over IPC only the ZMTP bytes count.
//! - **VITA-49:** the packetizer's cuts: a packet starts at each block and at each
//!   context boundary, and ends after the MTU's samples per packet (contracts §7);
//!   each has the 20-byte VRT header, UDP 8, IPv4 20 and Ethernet 38 bytes; one
//!   60-byte context packet per context interval touched. No traffic comes back.
//! - **Preview:** one PUB message per block and stream to one subscriber (more
//!   subscribers are more copies, which the publisher cannot know).
//! - **Device transfers** (multi-device rendering, contracts §24): per device and
//!   stream, what crosses the device's PCIe link: 16 bytes (two i64) per complex
//!   sample per emitter partition or host-finalized channel (device to host), the
//!   finalized output of a channel finalized on its GPU (device to host), and the
//!   reduced sum plus LO phases sent to a designated finalizing device (host to
//!   device).
//! - **Topology:** a resource's `via` names the shared resource behind it (a GPU
//!   link's root port, a NIC's PCIe root). Everything charged to a resource is also
//!   charged to every resource up its `via` chain.
//!
//! A NIC or PCIe link is full duplex: each direction is checked against the usable
//! rate. A disk or USB controller is checked on the sum of both directions. The
//! usable rate is `capacity × (1 − headroom)` (headroom default 0.1). A resource
//! without a capacity is *unverified*, never passing, and so is a sink that names
//! no resource.

use std::fmt::Write as _;

use iqsim_contracts::hil::{RadioModel, link_bytes_per_second};
use iqsim_contracts::iqframe::{DATA_HEADER_LEN, Message};
use iqsim_contracts::vita49::{self, CONTEXT_PACKET_BYTES};

use crate::diagnostic::Diagnostic;
use crate::model::{
    DEFAULT_RESOURCE_HEADROOM, ResourceKind, SampleFormatSpec, Scenario, Sink, SinkKind,
};

/// Ethernet bytes per frame beyond its payload: preamble and start delimiter 8,
/// MAC header 14, FCS 4 and the inter-frame gap 12.
pub const ETHERNET_FRAME_OVERHEAD_BYTES: f64 = 38.0;
/// IPv4 header bytes.
pub const IPV4_HEADER_BYTES: f64 = 20.0;
/// IPv6 header bytes.
pub const IPV6_HEADER_BYTES: f64 = 40.0;
/// UDP header bytes.
pub const UDP_HEADER_BYTES: f64 = 8.0;
/// TCP header bytes with the timestamp option (the Linux default).
pub const TCP_HEADER_BYTES: f64 = 32.0;
/// Path MTU assumed for TCP endpoints (standard Ethernet).
pub const TCP_PATH_MTU_BYTES: f64 = 1500.0;
/// Emitter-partition transfer: two i64 per complex sample (contracts §8).
pub const PARTITION_BYTES_PER_SAMPLE: u64 = 16;
/// Default VITA-49 MTU (contracts §7).
const DEFAULT_MTU: u16 = 1500;
/// Default VITA-49 context cadence, ps (1 s).
const DEFAULT_CONTEXT_INTERVAL_PS: i64 = 1_000_000_000_000;
/// Relative tolerance of the usable-rate comparison (rounding of f64 products).
const USABLE_TOLERANCE: f64 = 1e-9;
/// Default block length, ps (1 ms).
const DEFAULT_BLOCK_PS: i64 = 1_000_000_000;

/// The transport a sink's bytes take.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Transport {
    /// A local file (SigMF).
    File,
    /// TCP over IPv4 or IPv6.
    Tcp {
        /// IPv6 headers.
        ipv6: bool,
    },
    /// A local IPC socket (no network headers).
    Ipc,
    /// UDP over IPv4 or IPv6.
    Udp {
        /// IPv6 headers.
        ipv6: bool,
    },
}

impl Transport {
    fn of(sink: &Sink) -> Self {
        let endpoint = sink.endpoint.as_ref().map_or("", |e| e.get_ref().as_str());
        let ipv6 = |rest: &str| rest.starts_with('[');
        if sink.kind == SinkKind::Sigmf {
            Self::File
        } else if let Some(rest) = endpoint.strip_prefix("tcp://") {
            Self::Tcp { ipv6: ipv6(rest) }
        } else if let Some(rest) = endpoint.strip_prefix("udp://") {
            Self::Udp { ipv6: ipv6(rest) }
        } else if endpoint.starts_with("ipc://") {
            Self::Ipc
        } else {
            // Lint rejects any other endpoint; budget it as TCP over IPv4.
            Self::Tcp { ipv6: false }
        }
    }

    fn ip_header(self) -> f64 {
        match self {
            Self::Tcp { ipv6: true } | Self::Udp { ipv6: true } => IPV6_HEADER_BYTES,
            _ => IPV4_HEADER_BYTES,
        }
    }

    /// Wire bytes of one message written to a TCP stream, and the bytes of the
    /// receiver's TCP acknowledgements (one per second segment, rounded up). The
    /// message is cut into ⌈len / MSS⌉ segments of its own: nothing guarantees
    /// that it shares a segment with the next (a one-block window cannot), so
    /// this is exact without coalescing and an upper bound with it. Identity for
    /// IPC and files.
    fn segments(self, app: f64) -> (f64, f64) {
        match self {
            Self::Tcp { .. } => {
                let per_segment = self.ip_header() + TCP_HEADER_BYTES;
                let mss = TCP_PATH_MTU_BYTES - per_segment;
                let segments = (app / mss).ceil().max(1.0);
                let frame = per_segment + ETHERNET_FRAME_OVERHEAD_BYTES;
                (app + segments * frame, (segments / 2.0).ceil() * frame)
            }
            _ => (app, 0.0),
        }
    }

    /// Wire bytes of one small message sent in its own segment or datagram.
    fn message(self, app: f64) -> f64 {
        match self {
            Self::Tcp { .. } => {
                app + self.ip_header() + TCP_HEADER_BYTES + ETHERNET_FRAME_OVERHEAD_BYTES
            }
            Self::Udp { .. } => {
                app + self.ip_header() + UDP_HEADER_BYTES + ETHERNET_FRAME_OVERHEAD_BYTES
            }
            Self::File | Self::Ipc => app,
        }
    }

    /// `tcp`, `ipc`, `udp`, `file` (with `/ipv6`).
    pub fn name(self) -> &'static str {
        match self {
            Self::File => "file",
            Self::Tcp { ipv6: false } => "tcp",
            Self::Tcp { ipv6: true } => "tcp/ipv6",
            Self::Ipc => "ipc",
            Self::Udp { ipv6: false } => "udp",
            Self::Udp { ipv6: true } => "udp/ipv6",
        }
    }
}

/// ZMTP 3 frame header: one flag byte and a one- or eight-byte length.
fn zmtp_frame(len: f64) -> f64 {
    if len <= 255.0 { 2.0 } else { 9.0 }
}

/// One stream a sink carries.
#[derive(Clone, Debug, PartialEq)]
pub struct StreamRate {
    /// Stream id (`receiver.channel` or the antenna-port name).
    pub stream: String,
    /// Output rate, samples per second: (numerator, denominator).
    pub rate: (u64, u64),
    /// Payload, bits per second.
    pub payload_bps: f64,
}

/// What one sink sends and receives, at real-time pacing.
#[derive(Clone, Debug, PartialEq)]
pub struct SinkTraffic {
    /// Index of the sink in the scenario.
    pub index: usize,
    /// Sink name.
    pub name: String,
    /// Sink kind.
    pub kind: SinkKind,
    /// Its transport.
    pub transport: Transport,
    /// Sample format.
    pub format: SampleFormatSpec,
    /// Attached streams, in scenario order (channels, then antenna ports).
    pub streams: Vec<StreamRate>,
    /// Copies of every stream (consumers of a strict framed sink; 1 otherwise).
    pub copies: u32,
    /// Payload of one copy of every stream, bits per second.
    pub payload_bps: f64,
    /// Everything the host sends (payload copies, framing, packet overhead), b/s.
    pub out_bps: f64,
    /// Everything the host receives (acknowledgements), b/s.
    pub in_bps: f64,
    /// Resources it crosses (scenario order, each once).
    pub resources: Vec<String>,
    /// Assumptions worth showing.
    pub notes: Vec<String>,
}

impl SinkTraffic {
    /// Framing, packet and acknowledgement overhead in both directions, b/s.
    pub fn overhead_bps(&self) -> f64 {
        self.out_bps + self.in_bps - self.payload_bps * f64::from(self.copies)
    }
}

/// Emitter-partition transfers along one resource (multi-GPU rendering): the
/// partition-only form of [`DeviceTraffic`].
#[derive(Clone, Debug, PartialEq)]
pub struct PartitionTraffic {
    /// The PCIe link or root they cross.
    pub resource: String,
    /// The render target (stream id).
    pub stream: String,
    /// Render rate, samples per second: (numerator, denominator).
    pub rate: (u64, u64),
    /// Partitions returning raw sums across this resource.
    pub partitions: u32,
}

impl PartitionTraffic {
    /// Bits per second: 16 bytes per complex sample per partition.
    pub fn bps(&self) -> f64 {
        let bytes = u128::from(self.rate.0)
            * u128::from(PARTITION_BYTES_PER_SAMPLE)
            * u128::from(self.partitions)
            * 8;
        bytes as f64 / self.rate.1 as f64
    }
}

/// What a host–device transfer carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TransferKind {
    /// An emitter partition's raw i64 sums (device to host).
    Partition,
    /// A complete channel's raw i64 sums, finalized on the host (device to host).
    Sums,
    /// Finalized sc16/cf32 output of a channel finalized on its GPU (device to host).
    Output,
    /// A reduced sum and LO phases sent to the finalizing device (host to device).
    Finalize,
}

impl TransferKind {
    /// `partition`, `sums`, `output`, `finalize`.
    pub fn name(self) -> &'static str {
        match self {
            Self::Partition => "partition",
            Self::Sums => "sums",
            Self::Output => "output",
            Self::Finalize => "finalize",
        }
    }
}

/// Host–device transfers of one device for one stream, along the PCIe link it
/// crosses (contracts §24). The budget also charges every resource up the link's
/// `via` chain.
#[derive(Clone, Debug, PartialEq)]
pub struct DeviceTraffic {
    /// Direct PCIe links crossed by this transfer, empty for unknown topology.
    pub resources: Vec<String>,
    /// The device (`cuda:0`).
    pub device: String,
    /// The render target (stream id).
    pub stream: String,
    /// What the transfer carries.
    pub kind: TransferKind,
    /// Host to device, b/s.
    pub out_bps: f64,
    /// Device to host, b/s.
    pub in_bps: f64,
}

impl DeviceTraffic {
    /// `cuda:0 partition rx.ch0`.
    pub fn label(&self) -> String {
        format!("{} {} {}", self.device, self.kind.name(), self.stream)
    }
}

impl From<PartitionTraffic> for DeviceTraffic {
    fn from(p: PartitionTraffic) -> Self {
        Self {
            resources: vec![p.resource.clone()],
            device: format!("partitions ×{}", p.partitions),
            stream: p.stream.clone(),
            kind: TransferKind::Partition,
            out_bps: 0.0,
            in_bps: p.bps(),
        }
    }
}

/// How a resource fares.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ResourceStatus {
    /// Nothing crosses it.
    Unused,
    /// Traffic crosses it but its capacity is unknown.
    Unverified,
    /// Within the usable rate; the fraction of it used.
    Ok(f64),
    /// Beyond the usable rate; the fraction of it needed.
    Over(f64),
}

/// The traffic along one resource.
#[derive(Clone, Debug, PartialEq)]
pub struct ResourceLoad {
    /// Index of the resource in the scenario.
    pub index: usize,
    /// Name.
    pub name: String,
    /// Kind.
    pub kind: ResourceKind,
    /// Declared capacity, b/s.
    pub capacity_bps: Option<u64>,
    /// Fraction kept free.
    pub headroom: f64,
    /// `capacity × (1 − headroom)`, b/s.
    pub usable_bps: Option<f64>,
    /// Whether each direction is budgeted separately (NIC, PCIe).
    pub duplex: bool,
    /// Outbound from the host, b/s.
    pub out_bps: f64,
    /// Inbound to the host, b/s.
    pub in_bps: f64,
    /// Per contributor (sink name or a device transfer's label): (out, in), b/s.
    pub contributions: Vec<(String, f64, f64)>,
    /// The outcome.
    pub status: ResourceStatus,
}

impl ResourceLoad {
    /// The rate compared with the usable rate: the larger direction for a duplex
    /// resource, the sum otherwise.
    pub fn needed_bps(&self) -> f64 {
        if self.duplex {
            self.out_bps.max(self.in_bps)
        } else {
            self.out_bps + self.in_bps
        }
    }
}

/// The whole budget.
#[derive(Clone, Debug, PartialEq)]
pub struct Budget {
    /// Checked for real-time pacing (overloads are errors) or offline (warnings).
    pub realtime: bool,
    /// Block length, seconds (framing and packet cadence).
    pub block_s: f64,
    /// Every sink, in scenario order.
    pub sinks: Vec<SinkTraffic>,
    /// Every resource, in scenario order.
    pub resources: Vec<ResourceLoad>,
    /// Host–device transfers of multi-device rendering (empty on the CPU backend).
    pub transfers: Vec<DeviceTraffic>,
    /// HIL radios and the TX traffic their host links carry (contracts §27).
    pub radios: Vec<RadioTraffic>,
}

/// One HIL radio's TX traffic (contracts §27). A radio drains samples at its own
/// clock and cannot slow down, so an overload is always an error.
#[derive(Clone, Debug, PartialEq)]
pub struct RadioTraffic {
    /// Index of the radio in `[[hil.devices]]`.
    pub index: usize,
    /// Radio name.
    pub name: String,
    /// Model.
    pub model: RadioModel,
    /// Mapped antenna ports (stream ids), in `[[hil.tx]]` order.
    pub streams: Vec<String>,
    /// Complex samples per second over all mapped channels.
    pub samples_per_second: f64,
    /// Host links connected.
    pub links: u32,
    /// Samples per second those links sustain (built-in table).
    pub link_capacity: f64,
    /// Wire traffic host → radio including packet framing, b/s.
    pub out_bps: f64,
    /// Host resources crossed (each `via` chain expanded).
    pub resources: Vec<String>,
}

impl RadioTraffic {
    /// Whether the radio's own host links are over their streaming limit.
    pub fn over_link(&self) -> bool {
        self.samples_per_second > self.link_capacity * (1.0 + USABLE_TOLERANCE)
    }
}

impl Budget {
    /// Whether some resource is over its usable rate.
    pub fn overloaded(&self) -> bool {
        self.radios.iter().any(RadioTraffic::over_link)
            || self
                .resources
                .iter()
                .any(|r| matches!(r.status, ResourceStatus::Over(_)))
    }
}

/// The streams of a scenario, each with the sinks it names, in scenario order.
/// One stream as the budget sees it.
struct StreamShape<'a> {
    id: String,
    /// Output rate (render rate / decimation factor).
    rate: (u64, u64),
    /// Render samples per block.
    block_len: u64,
    /// Decimation factor (1 without decimation).
    factor: u64,
    sinks: Vec<&'a str>,
}

impl StreamShape<'_> {
    /// Output samples [first, end) of block `b`: output sample j is render sample
    /// j·M (contracts §5.4), so block b holds ⌈bL/M⌉ to ⌈(b+1)L/M⌉.
    fn outputs(&self, b: u64) -> (u64, u64) {
        let l = u128::from(self.block_len);
        let m = u128::from(self.factor);
        let at = |b: u64| u64::try_from((u128::from(b) * l).div_ceil(m)).unwrap_or(u64::MAX);
        (at(b), at(b + 1))
    }
}

fn streams(s: &Scenario, block_ps: i64) -> Vec<StreamShape<'_>> {
    let block_len = |num: u64, den: u64| {
        let n = i128::from(num) * i128::from(block_ps) / (i128::from(den) * 1_000_000_000_000);
        u64::try_from(n).unwrap_or(1).max(1)
    };
    let mut out = Vec::new();
    for r in &s.receivers {
        for c in &r.channels {
            let rate = c.sample_rate.get_ref().get();
            let factor = c.decimation.as_ref().map_or(1, |d| d.factor.max(1));
            out.push(StreamShape {
                id: format!("{}.{}", r.name.as_str(), c.name.as_str()),
                rate: reduce(rate.num(), rate.den() * u64::from(factor)),
                block_len: block_len(rate.num(), rate.den()),
                factor: u64::from(factor),
                sinks: c.sinks.iter().map(|k| k.as_str()).collect(),
            });
        }
    }
    for a in &s.antenna_ports {
        let rate = a.sample_rate.get_ref().get();
        out.push(StreamShape {
            id: a.name.as_str().to_owned(),
            rate: (rate.num(), rate.den()),
            block_len: block_len(rate.num(), rate.den()),
            factor: 1,
            sinks: a.sinks.iter().map(|k| k.as_str()).collect(),
        });
    }
    out
}

/// Data packets the VITA-49 packetizer sends for output samples [a, e) of one
/// block: it starts a packet at the block's first sample and at every context
/// boundary (a multiple of `cadence`), and cuts at `limit` samples.
fn vita_packets(a: u64, e: u64, cadence: u64, limit: u64) -> u64 {
    if e <= a {
        return 0;
    }
    let next = (a / cadence + 1).saturating_mul(cadence);
    if next >= e {
        return (e - a).div_ceil(limit);
    }
    let full = (e - next) / cadence;
    let last = (e - next) % cadence;
    (next - a).div_ceil(limit) + full * cadence.div_ceil(limit) + last.div_ceil(limit)
}

fn reduce(a: u64, b: u64) -> (u64, u64) {
    let (mut x, mut y) = (a, b);
    while y != 0 {
        (x, y) = (y, x % y);
    }
    let g = x.max(1);
    (a / g, b / g)
}

/// The budget of `scenario` (assumed lint-clean), for real-time pacing when
/// `realtime`, else offline.
pub fn budget(scenario: &Scenario, realtime: bool) -> Budget {
    budget_with(scenario, realtime, Vec::new())
}

/// Every resource from `names` up their `via` chains, each once, in the order
/// reached. Unknown names are kept (the diagnostics report them); a cycle (a lint
/// error) stops at the first repeat.
pub fn crossed(scenario: &Scenario, names: &[&str]) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for &n in names {
        let mut at = Some(n);
        while let Some(name) = at {
            if out.iter().any(|x| x == name) {
                break;
            }
            out.push(name.to_owned());
            at = scenario
                .resources
                .iter()
                .find(|r| r.name.as_str() == name)
                .and_then(|r| r.via.as_ref())
                .map(|v| v.as_str());
        }
    }
    out
}

/// [`budget`] with the host–device transfers of a multi-device partition plan.
pub fn budget_with(scenario: &Scenario, realtime: bool, transfers: Vec<DeviceTraffic>) -> Budget {
    let block_ps = scenario
        .render
        .as_ref()
        .and_then(|r| r.block.as_ref())
        .map_or(DEFAULT_BLOCK_PS, |b| b.get_ref().get().as_ps())
        .max(1);
    let block_s = block_ps as f64 / 1e12;
    // Rates are averaged over one second of blocks (at least one block), which
    // covers the block-to-block pattern of decimated output counts and context
    // boundaries.
    let window = u64::try_from(1_000_000_000_000 / block_ps)
        .unwrap_or(1)
        .clamp(1, 1_000_000);
    let window_s = window as f64 * block_s;
    let all = streams(scenario, block_ps);
    let ack_len = Message::Ack {
        session: 0,
        stream: 0,
        next_block: 0,
    }
    .encode()[0]
        .len() as f64;
    let mut sinks = Vec::new();
    for (index, k) in scenario.sinks.iter().enumerate() {
        let bytes = match k.format {
            SampleFormatSpec::Ci16Le => 4_u64,
            SampleFormatSpec::Cf32Le => 8,
        };
        let transport = Transport::of(k);
        let shapes: Vec<&StreamShape<'_>> = all
            .iter()
            .filter(|s| s.sinks.contains(&k.name.as_str()))
            .collect();
        let streams: Vec<StreamRate> = shapes
            .iter()
            .map(|s| StreamRate {
                stream: s.id.clone(),
                rate: s.rate,
                payload_bps: (u128::from(s.rate.0) * u128::from(bytes) * 8) as f64
                    / s.rate.1 as f64,
            })
            .collect();
        let copies = match k.kind {
            SinkKind::ZmqFramed => k.consumers.as_ref().map_or(1, |c| c.len().max(1) as u32),
            _ => 1,
        };
        let mut notes = Vec::new();
        let (mut out_bps, mut in_bps) = (0.0, 0.0);
        let payload_bps: f64 = streams.iter().map(|s| s.payload_bps).sum();
        let mtu = k.mtu.as_ref().map_or(DEFAULT_MTU, |m| *m.get_ref());
        let vita_format = match k.format {
            SampleFormatSpec::Ci16Le => vita49::SampleFormat::Sc16,
            SampleFormatSpec::Cf32Le => vita49::SampleFormat::Cf32,
        };
        let limit = vita49::samples_per_packet(vita_format, mtu.clamp(576, 9000))
            .map_or(1, |n| n.max(1) as u64);
        let interval_ps = k
            .context_interval
            .as_ref()
            .map(|c| c.get_ref().get().as_ps())
            .filter(|&x| x > 0)
            .unwrap_or(DEFAULT_CONTEXT_INTERVAL_PS);
        for s in &shapes {
            // Bytes over the window, block by block, as the sink sends them.
            let (mut o, mut i) = (0.0, 0.0);
            // Samples per context interval, at least one (as the VITA-49 sink).
            let cadence = u64::try_from(
                (i128::from(interval_ps) * i128::from(s.rate.0)
                    / (i128::from(s.rate.1) * 1_000_000_000_000))
                    .max(1),
            )
            .unwrap_or(u64::MAX);
            for b in 0..window {
                let (a, e) = s.outputs(b);
                let block_bytes = ((e - a) * bytes) as f64;
                match k.kind {
                    SinkKind::Sigmf => o += block_bytes,
                    SinkKind::ZmqFramed => {
                        let header = DATA_HEADER_LEN as f64;
                        let message =
                            header + zmtp_frame(header) + block_bytes + zmtp_frame(block_bytes);
                        let (wire, tcp_acks) = transport.segments(message);
                        o += wire;
                        i += tcp_acks + transport.message(ack_len + zmtp_frame(ack_len));
                    }
                    SinkKind::ZmqPreview => {
                        let (wire, tcp_acks) =
                            transport.segments(block_bytes + zmtp_frame(block_bytes));
                        o += wire;
                        i += tcp_acks;
                    }
                    SinkKind::Vita49 => {
                        let packets = vita_packets(a, e, cadence, limit) as f64;
                        o += block_bytes + packets * transport.message(vita49::HEADER_BYTES as f64);
                    }
                }
            }
            if k.kind == SinkKind::Vita49 {
                // One context packet per context interval the samples touch.
                let total = s.outputs(window - 1).1;
                let contexts = total.div_ceil(cadence) as f64;
                o += contexts * transport.message(CONTEXT_PACKET_BYTES as f64);
            }
            let (o, i) = (o / window_s, i / window_s);
            out_bps += o * f64::from(copies);
            in_bps += i * f64::from(copies);
        }
        // Bits.
        out_bps *= 8.0;
        in_bps *= 8.0;
        if k.kind == SinkKind::ZmqPreview {
            notes.push("one subscriber assumed; each further subscriber adds a copy".to_owned());
        }
        if copies > 1 {
            notes.push(format!("fan-out: {copies} consumers, one copy each"));
        }
        let declared: Vec<&str> = k.resources.iter().map(|r| r.as_str()).collect();
        let resources = crossed(scenario, &declared);
        sinks.push(SinkTraffic {
            index,
            name: k.name.as_str().to_owned(),
            kind: k.kind,
            transport,
            format: k.format,
            streams,
            copies,
            payload_bps,
            out_bps,
            in_bps,
            resources,
            notes,
        });
    }
    let radios = radio_traffic(scenario);
    let routes: Vec<_> = transfers
        .iter()
        .map(|t| {
            crossed(
                scenario,
                &t.resources.iter().map(String::as_str).collect::<Vec<_>>(),
            )
        })
        .collect();
    let resources = scenario
        .resources
        .iter()
        .enumerate()
        .map(|(index, r)| {
            let mut contributions = Vec::new();
            for k in &sinks {
                if k.resources.iter().any(|x| x == r.name.as_str()) {
                    contributions.push((k.name.clone(), k.out_bps, k.in_bps));
                }
            }
            for (t, route) in transfers.iter().zip(&routes) {
                if route.iter().any(|x| x == r.name.as_str()) {
                    // Raw sums and finalized output travel from the GPUs to the host
                    // (against sink traffic, host to NIC or radio); a designated
                    // finalizer receives the reduced sum from the host.
                    contributions.push((t.label(), t.out_bps, t.in_bps));
                }
            }
            for e in &scenario.emitters {
                let Some(rx) = &e.sdr_rx else { continue };
                let Some(model) = RadioModel::parse(&rx.model) else {
                    continue;
                };
                let rate = rx.sample_rate.get();
                let hz = rate.num() as f64 / rate.den() as f64;
                let on_route = |names: &[&str]| {
                    crossed(scenario, names)
                        .iter()
                        .any(|x| x == r.name.as_str())
                };
                if on_route(&rx.resources.iter().map(|x| x.as_str()).collect::<Vec<_>>()) {
                    contributions.push((
                        format!("RX {}", e.name.as_str()),
                        0.,
                        8. * link_bytes_per_second(&model.caps().link, hz),
                    ));
                }
                if rx
                    .recording_resource
                    .as_ref()
                    .is_some_and(|x| on_route(&[x.as_str()]))
                {
                    contributions.push((format!("RX recording {}", e.name.as_str()), 32. * hz, 0.));
                }
            }
            for radio in &radios {
                if radio.resources.iter().any(|x| x == r.name.as_str()) {
                    contributions.push((format!("radio {}", radio.name), radio.out_bps, 0.0));
                }
            }
            let out_bps = contributions.iter().map(|c| c.1).sum();
            let in_bps = contributions.iter().map(|c| c.2).sum();
            let headroom = r
                .headroom
                .as_ref()
                .map_or(DEFAULT_RESOURCE_HEADROOM, |h| *h.get_ref());
            let capacity_bps = r.capacity.map(|c| c.bits_per_second());
            let usable_bps = capacity_bps.map(|c| c as f64 * (1.0 - headroom));
            let mut load = ResourceLoad {
                index,
                name: r.name.as_str().to_owned(),
                kind: r.kind,
                capacity_bps,
                headroom,
                usable_bps,
                duplex: matches!(r.kind, ResourceKind::Nic | ResourceKind::Pcie),
                out_bps,
                in_bps,
                contributions,
                status: ResourceStatus::Unused,
            };
            let needed = load.needed_bps();
            load.status = match usable_bps {
                _ if load.contributions.is_empty() => ResourceStatus::Unused,
                None => ResourceStatus::Unverified,
                // Exactly at the usable rate fits: the tolerance absorbs the
                // rounding of capacity × (1 − headroom) and of the sums.
                Some(u) if needed > u * (1.0 + USABLE_TOLERANCE) => {
                    ResourceStatus::Over(needed / u)
                }
                Some(u) => ResourceStatus::Ok(if u > 0.0 { needed / u } else { 0.0 }),
            };
            load
        })
        .collect();
    Budget {
        realtime,
        block_s,
        sinks,
        resources,
        transfers,
        radios,
    }
}

/// TX traffic of every HIL radio with a known model: the sum of its mapped antenna
/// ports' rates as sc16, with the model's packet framing.
fn radio_traffic(scenario: &Scenario) -> Vec<RadioTraffic> {
    let Some(h) = &scenario.hil else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for (index, d) in h.devices.iter().enumerate() {
        let Some(model) = RadioModel::parse(d.model.get_ref()) else {
            continue;
        };
        let caps = model.caps();
        let mut streams = Vec::new();
        let mut samples_per_second = 0.0;
        for t in h.tx.iter().filter(|t| t.device.as_str() == d.name.as_str()) {
            let Some(port) = scenario
                .antenna_ports
                .iter()
                .find(|a| a.name.as_str() == t.port.as_str())
            else {
                continue;
            };
            let rate = port.sample_rate.get_ref().get();
            samples_per_second += rate.num() as f64 / rate.den() as f64;
            streams.push(port.name.as_str().to_owned());
        }
        if streams.is_empty() {
            continue;
        }
        let links = d.links.as_ref().map_or(1, |l| *l.get_ref()).max(1);
        let declared: Vec<&str> = d.resources.iter().map(|r| r.as_str()).collect();
        out.push(RadioTraffic {
            index,
            name: d.name.as_str().to_owned(),
            model,
            streams,
            samples_per_second,
            links,
            link_capacity: f64::from(links) * caps.link.samples_per_second,
            out_bps: link_bytes_per_second(&caps.link, samples_per_second) * 8.0,
            resources: crossed(scenario, &declared),
        });
    }
    out
}

/// A bit rate with three significant digits: `640 Mb/s`, `1.28 Gb/s`.
pub fn format_bps(bps: f64) -> String {
    const PREFIXES: [(f64, &str); 5] = [
        (1e12, "Tb/s"),
        (1e9, "Gb/s"),
        (1e6, "Mb/s"),
        (1e3, "kb/s"),
        (1.0, "b/s"),
    ];
    if bps.is_nan() || bps <= 0.0 {
        return "0 b/s".to_owned();
    }
    let (scale, unit) = PREFIXES
        .iter()
        .find(|(s, _)| bps >= *s)
        .copied()
        .unwrap_or((1.0, "b/s"));
    let v = bps / scale;
    let decimals = if v < 10.0 {
        2
    } else if v < 100.0 {
        1
    } else {
        0
    };
    format!("{v:.decimals$} {unit}")
}

fn kind_name(k: ResourceKind) -> &'static str {
    match k {
        ResourceKind::Nic => "nic",
        ResourceKind::Disk => "disk",
        ResourceKind::Usb => "usb",
        ResourceKind::Pcie => "pcie",
    }
}

/// The sink kind as written in a scenario.
pub fn sink_kind_name(k: SinkKind) -> &'static str {
    match k {
        SinkKind::Sigmf => "sigmf",
        SinkKind::ZmqFramed => "zmq_framed",
        SinkKind::Vita49 => "vita49",
        SinkKind::ZmqPreview => "zmq_preview",
    }
}

/// How to measure a resource's usable rate.
fn measure_hint(k: ResourceKind) -> &'static str {
    match k {
        ResourceKind::Nic => {
            "measure the usable rate to the consumer host (for example `iperf3 -c <host> -t 30`, and `-u -b <rate>` for UDP sinks) and set capacity = \"<rate> Gb/s\""
        }
        ResourceKind::Disk => {
            "measure sustained writes on the output volume (for example `fio --name=w --rw=write --bs=1M --direct=1 --size=8G`) and set capacity = \"<rate> MB/s\""
        }
        ResourceKind::Usb => {
            "measure the controller's sustained rate with the device attached (for example the SDR vendor's streaming benchmark) and set capacity = \"<rate> MB/s\""
        }
        ResourceKind::Pcie => {
            "read the negotiated link (`lspci -vv`, LnkSta) and measure host-device transfers (for example CUDA's bandwidthTest) and set capacity = \"<rate> GB/s\""
        }
    }
}

/// Lint and dry-run diagnostics of a budget: overloads (errors in real time,
/// warnings offline), unverified resources and sinks, and sinks with no stream.
pub fn diagnostics(b: &Budget, scenario: &Scenario) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    for e in &scenario.emitters {
        if let Some(rx) = &e.sdr_rx
            && (rx.resources.is_empty() || rx.recording_resource.is_none())
        {
            out.push(
                Diagnostic::warning(
                    e.name.span(),
                    format!(
                        "{}: RX host link or recording disk unverified",
                        e.name.as_str()
                    ),
                )
                .with_help(
                    "set sdr_rx.resources and sdr_rx.recording_resource to measured resources",
                ),
            );
        }
    }
    for k in &b.sinks {
        let sink = &scenario.sinks[k.index];
        if k.streams.is_empty() {
            out.push(
                Diagnostic::warning(
                    sink.name.span(),
                    format!(
                        "sink \"{}\" receives no stream: no channel or antenna port lists it in `sinks`",
                        k.name
                    ),
                )
                .with_help("add it to a channel's or antenna port's `sinks`, or remove it"),
            );
        } else if k.resources.is_empty() {
            out.push(
                Diagnostic::warning(
                    sink.name.span(),
                    format!(
                        "sink \"{}\" names no resources, so its {} is not checked against any NIC, disk, USB or PCIe capacity (unverified)",
                        k.name,
                        format_bps(k.out_bps.max(k.in_bps))
                    ),
                )
                .with_help(
                    "add resources = [\"<name>\"] naming the NIC or disk its traffic crosses, and declare that [[resources]] entry with its measured capacity",
                ),
            );
        }
    }
    // Validation errors prevent loading. Keep this advisory here so the
    // resource and calibration checks still run on unsynchronized radios.
    use crate::model::ReferenceSource;
    if let Some(h) = &scenario.hil
        && b.radios.len() > 1
        && let Some(d) = b.radios.iter().map(|r| &h.devices[r.index]).find(|d| {
            d.clock_source == ReferenceSource::Internal
                || d.time_source == ReferenceSource::Internal
        })
    {
        out.push(
                Diagnostic::warning(
                    d.name.span(),
                    format!(
                        "{} radios transmit, but radio \"{}\" does not take a shared 10 MHz and PPS reference: their sample clocks will drift apart and their timed starts will not align",
                        b.radios.len(),
                        d.name.as_str()
                    ),
                )
                .with_help("connect every radio to one 10 MHz and PPS distribution and set clock_source = \"external\" and time_source = \"external\" (or \"gpsdo\")"),
            );
    }
    for radio in &b.radios {
        let Some(d) = scenario.hil.as_ref().map(|h| &h.devices[radio.index]) else {
            continue;
        };
        let caps = radio.model.caps();
        if radio.over_link() {
            out.push(
                Diagnostic::new(
                    d.name.span(),
                    format!(
                        "radio \"{}\" needs {:.2} MS/s over its host link{}, but {} {} link{} carr{} at most {:.2} MS/s ({}: {})",
                        radio.name,
                        radio.samples_per_second / 1e6,
                        if radio.links == 1 { "" } else { "s" },
                        radio.links,
                        caps.link.kind,
                        if radio.links == 1 { "" } else { "s" },
                        if radio.links == 1 { "ies" } else { "y" },
                        radio.link_capacity / 1e6,
                        radio.model.name(),
                        radio.streams.join(", ")
                    ),
                )
                .with_help(if radio.links < caps.link.max_links {
                    format!(
                        "connect more host links and set links = {} (the {} has {}), lower the ports' sample rates, or spread them over more radios",
                        caps.link.max_links,
                        radio.model.name(),
                        caps.link.max_links
                    )
                } else {
                    "lower the mapped ports' sample rates or spread them over more radios".to_owned()
                }),
            );
        }
        if radio.resources.is_empty() {
            out.push(
                Diagnostic::warning(
                    d.name.span(),
                    format!(
                        "radio \"{}\" names no resources, so its {} of TX traffic is not checked against the host's {} capacity (unverified)",
                        radio.name,
                        format_bps(radio.out_bps),
                        caps.link.kind
                    ),
                )
                .with_help("add resources = [\"<name>\"] naming the USB controller or NIC the radio is on, and declare it in [[resources]] with a measured capacity (the vendor's benchmark_rate)"),
            );
        }
    }
    // Device transfers over a resource the scenario does not declare.
    let mut reported: Vec<&str> = Vec::new();
    for t in &b.transfers {
        let declaration = scenario
            .devices
            .iter()
            .find(|d| d.name.get_ref() == &t.device);
        if t.resources.is_empty() {
            let message = format!(
                "device transfer {} ({}) has no PCIe resources (unverified)",
                t.label(),
                format_bps(t.out_bps.max(t.in_bps))
            );
            let help = format!(
                "set resources for {} in [[devices]] and declare the PCIe links and shared root with measured capacities in [[resources]]",
                t.device
            );
            out.push(Diagnostic {
                span: declaration.map(|d| d.name.span()),
                ..Diagnostic::warning(0..0, message).with_help(help)
            });
        }
        for resource in &t.resources {
            if !b.resources.iter().any(|r| r.name == *resource)
                && !reported.contains(&resource.as_str())
            {
                reported.push(resource);
                let total: f64 = b
                    .transfers
                    .iter()
                    .filter(|x| x.resources.contains(resource))
                    .map(|x| x.out_bps.max(x.in_bps))
                    .sum();
                let message = format!(
                    "device transfers ({}, {}) cross resource \"{}\", which the scenario does not declare (unverified)",
                    t.label(),
                    format_bps(total),
                    resource
                );
                let help = format!(
                    "declare [[resources]] name = \"{resource}\", kind = \"pcie\" with its measured capacity (for example from `lspci -vv` link speed and width)"
                );
                out.push(Diagnostic {
                    span: None,
                    ..Diagnostic::warning(0..0, message).with_help(help)
                });
            }
        }
    }
    for r in &b.resources {
        let resource = &scenario.resources[r.index];
        let span = resource.name.span();
        let who = r
            .contributions
            .iter()
            .map(|(n, o, i)| {
                format!(
                    "{n} {}",
                    format_bps(if r.duplex { o.max(*i) } else { o + i })
                )
            })
            .collect::<Vec<_>>()
            .join(", ");
        match r.status {
            ResourceStatus::Unused | ResourceStatus::Ok(_) => {}
            ResourceStatus::Unverified => out.push(
                Diagnostic::warning(
                    span,
                    format!(
                        "resource \"{}\" ({}) has no capacity, so the {} through it is unverified ({who})",
                        r.name,
                        kind_name(r.kind),
                        format_bps(r.needed_bps())
                    ),
                )
                .with_help(measure_hint(r.kind)),
            ),
            ResourceStatus::Over(ratio) => {
                let usable = r.usable_bps.unwrap_or(0.0);
                let direction = if !r.duplex {
                    "in total"
                } else if r.out_bps >= r.in_bps {
                    "outbound"
                } else {
                    "inbound"
                };
                let mode = if b.realtime { "real-time" } else { "offline" };
                let message = format!(
                    "resource \"{}\" ({}) is over its {mode} budget: {} needed {direction}, {} usable ({} capacity less {:.0} % headroom); {who}",
                    r.name,
                    kind_name(r.kind),
                    format_bps(r.needed_bps()),
                    format_bps(usable),
                    format_bps(r.capacity_bps.unwrap_or(0) as f64),
                    r.headroom * 100.0
                );
                let remedies = remedies(b, r);
                let lossy: Vec<&str> = r
                    .contributions
                    .iter()
                    .filter_map(|(n, _, _)| {
                        b.sinks
                            .iter()
                            .find(|k| &k.name == n)
                            .filter(|k| matches!(k.kind, SinkKind::Vita49 | SinkKind::ZmqPreview))
                            .map(|k| k.name.as_str())
                    })
                    .collect();
                let radio_loaded = r.contributions.iter().any(|(n, _, _)| n.starts_with("radio "));
                let d = if radio_loaded {
                    Diagnostic::new(span, message).with_help(format!(
                        "a radio drains samples at its own clock and cannot be slowed down; {remedies}"
                    ))
                } else if b.realtime {
                    Diagnostic::new(span, message).with_help(format!(
                        "{remedies}; or run with --offline, where pacing slows the run instead"
                    ))
                } else {
                    let mut help = format!(
                        "offline pacing slows the run to fit (at least {ratio:.2} × real time); {remedies}"
                    );
                    if !lossy.is_empty() {
                        let _ = write!(
                            help,
                            "\n{} cannot slow the sender down (UDP or PUB): an offline run may still overrun it and lose data at the consumer",
                            lossy.join(", ")
                        );
                    }
                    Diagnostic::warning(span, message).with_help(help)
                };
                out.push(d);
            }
        }
    }
    out
}

/// The ways out of an overload, for the sinks that load this resource.
fn remedies(b: &Budget, r: &ResourceLoad) -> String {
    let sinks: Vec<&SinkTraffic> = r
        .contributions
        .iter()
        .filter_map(|(n, _, _)| b.sinks.iter().find(|k| &k.name == n))
        .collect();
    let quote = |v: Vec<&SinkTraffic>| {
        v.iter()
            .map(|k| format!("\"{}\"", k.name))
            .collect::<Vec<_>>()
            .join(", ")
    };
    let mut ways = Vec::new();
    if !sinks.is_empty() {
        ways.push(format!(
            "lower the sample rate of the streams on {}",
            quote(sinks.clone())
        ));
    }
    let radios: Vec<&str> = r
        .contributions
        .iter()
        .filter_map(|(n, _, _)| n.strip_prefix("radio "))
        .collect();
    if !radios.is_empty() {
        ways.push(format!(
            "lower the sample rate of the ports radio{} {} transmit{}, or plug {} into a host controller of its own",
            if radios.len() == 1 { "" } else { "s" },
            radios.iter().map(|n| format!("\"{n}\"")).collect::<Vec<_>>().join(", "),
            if radios.len() == 1 { "s" } else { "" },
            if radios.len() == 1 { "it" } else { "one" },
        ));
    }
    let wide: Vec<&SinkTraffic> = sinks
        .iter()
        .copied()
        .filter(|k| k.format == SampleFormatSpec::Cf32Le)
        .collect();
    if !wide.is_empty() {
        ways.push(format!(
            "write format = \"ci16_le\" on {} (half the bytes of cf32_le)",
            quote(wide)
        ));
    }
    let fanned: Vec<&SinkTraffic> = sinks.iter().copied().filter(|k| k.copies > 1).collect();
    if !fanned.is_empty() {
        ways.push(format!(
            "drop consumers of {} (each consumer is another copy on the wire)",
            quote(fanned)
        ));
    }
    if sinks.len() > 1 {
        ways.push(format!(
            "move one of {} to a resource of its own",
            quote(sinks.clone())
        ));
    }
    ways.push("raise `capacity` (or lower `headroom`) only if a measurement shows more".to_owned());
    let last = ways.pop().unwrap_or_default();
    format!("{}, or {last}", ways.join(", "))
}

/// A column-aligned table, two spaces between columns, every line indented by two.
fn table(rows: &[Vec<String>]) -> String {
    let columns = rows.iter().map(Vec::len).max().unwrap_or(0);
    let widths: Vec<usize> = (0..columns)
        .map(|c| {
            rows.iter()
                .filter_map(|r| r.get(c))
                .map(|x| x.chars().count())
                .max()
                .unwrap_or(0)
        })
        .collect();
    let mut out = String::new();
    for r in rows {
        let mut line = String::from("  ");
        for (c, cell) in r.iter().enumerate() {
            let pad = widths[c] - cell.chars().count();
            line.push_str(cell);
            if c + 1 < r.len() {
                line.push_str(&" ".repeat(pad + 2));
            }
        }
        out.push_str(line.trim_end());
        out.push('\n');
    }
    out
}

impl Budget {
    /// The terminal summary: per-sink rates, per-resource totals and status.
    pub fn summary(&self) -> String {
        let mut out = String::new();
        let mode = if !self.radios.is_empty() {
            "hardware pacing: a radio overload is an error"
        } else if self.realtime {
            "real-time pacing: an overload is an error"
        } else {
            "offline: rates at real-time pacing; an overload only slows the run"
        };
        let _ = writeln!(out, "Output budget ({mode})");
        if self.sinks.is_empty() {
            if self.radios.is_empty() {
                out.push_str("  no sinks\n");
            }
        } else {
            let mut rows = vec![vec![
                "sink".to_owned(),
                "kind".to_owned(),
                "transport".to_owned(),
                "streams".to_owned(),
                "copies".to_owned(),
                "payload".to_owned(),
                "overhead".to_owned(),
                "out".to_owned(),
                "in".to_owned(),
                "resources".to_owned(),
            ]];
            for k in &self.sinks {
                rows.push(vec![
                    k.name.clone(),
                    sink_kind_name(k.kind).to_owned(),
                    k.transport.name().to_owned(),
                    k.streams.len().to_string(),
                    k.copies.to_string(),
                    format_bps(k.payload_bps),
                    format_bps(k.overhead_bps()),
                    format_bps(k.out_bps),
                    format_bps(k.in_bps),
                    if k.resources.is_empty() {
                        "(none: unverified)".to_owned()
                    } else {
                        k.resources.join(", ")
                    },
                ]);
            }
            out.push_str(&table(&rows));
            for k in &self.sinks {
                for n in &k.notes {
                    let _ = writeln!(out, "  note: {}: {n}", k.name);
                }
            }
        }
        if !self.resources.is_empty() {
            let mut rows = vec![vec![
                "resource".to_owned(),
                "kind".to_owned(),
                "capacity".to_owned(),
                "headroom".to_owned(),
                "usable".to_owned(),
                "out".to_owned(),
                "in".to_owned(),
                "checked".to_owned(),
                "use".to_owned(),
                "status".to_owned(),
            ]];
            for r in &self.resources {
                let (usage, status) = match r.status {
                    ResourceStatus::Unused => ("-".to_owned(), "unused"),
                    ResourceStatus::Unverified => ("-".to_owned(), "UNVERIFIED"),
                    ResourceStatus::Ok(x) => (format!("{:.0} %", x * 100.0), "ok"),
                    ResourceStatus::Over(x) => (format!("{:.0} %", x * 100.0), "OVER"),
                };
                rows.push(vec![
                    r.name.clone(),
                    kind_name(r.kind).to_owned(),
                    r.capacity_bps
                        .map_or("unknown".to_owned(), |c| format_bps(c as f64)),
                    format!("{:.0} %", r.headroom * 100.0),
                    r.usable_bps.map_or("-".to_owned(), format_bps),
                    format_bps(r.out_bps),
                    format_bps(r.in_bps),
                    if r.duplex { "per direction" } else { "sum" }.to_owned(),
                    usage,
                    status.to_owned(),
                ]);
            }
            out.push('\n');
            out.push_str(&table(&rows));
        }
        if self.transfers.is_empty() {
            out.push_str("  emitter partitions: none (CPU backend, one partition per target)\n");
        } else {
            for t in &self.transfers {
                let _ = writeln!(
                    out,
                    "  device transfer: {} on {}: {} to device, {} to host",
                    t.label(),
                    if t.resources.is_empty() {
                        "unverified PCIe route".into()
                    } else {
                        t.resources.join(", ")
                    },
                    format_bps(t.out_bps),
                    format_bps(t.in_bps)
                );
            }
        }
        for r in &self.radios {
            let _ = writeln!(
                out,
                "  radio {} ({}): {} ({:.2} MS/s sc16, {} on {} host link{}, limit {:.2} MS/s{}){}",
                r.name,
                r.model.name(),
                format_bps(r.out_bps),
                r.samples_per_second / 1e6,
                r.streams.join(", "),
                r.links,
                if r.links == 1 { "" } else { "s" },
                r.link_capacity / 1e6,
                if r.over_link() { ", OVER" } else { "" },
                if r.resources.is_empty() {
                    ", host resources unverified".to_owned()
                } else {
                    format!(", via {}", r.resources.join(", "))
                }
            );
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rates_format_with_three_significant_digits() {
        assert_eq!(format_bps(0.0), "0 b/s");
        assert_eq!(format_bps(640e6), "640 Mb/s");
        assert_eq!(format_bps(1.28e9), "1.28 Gb/s");
        assert_eq!(format_bps(12_345.0), "12.3 kb/s");
        assert_eq!(format_bps(7.0), "7.00 b/s");
    }

    #[test]
    fn partitions_move_two_i64_per_sample() {
        let p = PartitionTraffic {
            resource: "pcie0".into(),
            stream: "rx.ch0".into(),
            rate: (100_000_000, 1),
            partitions: 1,
        };
        // 1.6 GB/s per partition at 100 MS/s (plan, "Compute backends").
        assert_eq!(p.bps(), 12.8e9);
    }

    /// The packetizer starts a packet at each block and each context boundary.
    #[test]
    fn vita_packets_split_at_blocks_contexts_and_the_mtu() {
        // One block of 1000 samples, no boundary inside, 363 per packet.
        assert_eq!(vita_packets(0, 1000, 1_000_000, 363), 3);
        // Context every 100 samples: ten intervals of one packet each.
        assert_eq!(vita_packets(0, 1000, 100, 363), 10);
        // A block that starts mid-interval: 50 + 3 × 100 + 30 samples.
        assert_eq!(vita_packets(50, 430, 100, 363), 5);
        // Interval longer than a packet: 500-sample intervals, 363 per packet.
        assert_eq!(vita_packets(0, 1000, 500, 363), 4);
        assert_eq!(vita_packets(7, 7, 100, 363), 0);
    }

    /// Decimated output counts alternate between blocks (727 render samples,
    /// factor 2: 364, 363, 364, …).
    #[test]
    fn decimated_outputs_follow_the_render_index_grid() {
        let s = StreamShape {
            id: String::new(),
            rate: (727_000, 2),
            block_len: 727,
            factor: 2,
            sinks: Vec::new(),
        };
        assert_eq!(s.outputs(0), (0, 364));
        assert_eq!(s.outputs(1), (364, 727));
        assert_eq!(s.outputs(2), (727, 1091));
    }

    #[test]
    fn tcp_segments_carry_header_and_framing_overhead() {
        let (wire, acks) = Transport::Tcp { ipv6: false }.segments(1448.0);
        assert_eq!(wire, 1448.0 + 90.0);
        assert_eq!(acks, 90.0);
        // A message one byte over the MSS takes two whole segments and one ACK.
        assert_eq!(
            Transport::Tcp { ipv6: false }.segments(1449.0),
            (1449.0 + 180.0, 90.0)
        );
        // A small message still takes a segment of its own.
        assert_eq!(
            Transport::Tcp { ipv6: false }.segments(483.0),
            (483.0 + 90.0, 90.0)
        );
        assert_eq!(Transport::Ipc.segments(1448.0), (1448.0, 0.0));
        assert_eq!(
            Transport::Udp { ipv6: true }.message(100.0),
            100.0 + 40.0 + 8.0 + 38.0
        );
    }
}
