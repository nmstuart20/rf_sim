//! Multi-device partitioning, device memory sizing and host–device traffic
//! (contracts §24; plan, "Compute backends and scaling").
//!
//! [`plan_partitions`] gives every rendered channel an [`Assignment`]:
//!
//! 1. **Complete channels first.** Channels are taken in decreasing order of their
//!    estimated load (path-samples per second; ties by stream order). Each goes whole
//!    to the device with the most spare capacity that can carry it (ties: the lower
//!    index). A complete channel on a GPU is finalized there under
//!    [`FinalizePolicy::Owner`], so only its sc16/cf32 output crosses PCIe; on the CPU
//!    it is finalized on the host.
//! 2. **Split only when justified.** A channel that no single device can carry is
//!    split over the fewest devices (most spare capacity first) whose spare capacity
//!    covers it, with weights in proportion to that spare capacity, and only if the
//!    added transfers (16 B per complex sample per GPU partition) overload no shared
//!    resource that was not already overloaded. Otherwise it goes whole to the device
//!    with the most spare capacity and the plan says it is overloaded.
//! 3. A split channel is reduced on the host and finalized once: on the host, or
//!    under [`FinalizePolicy::Owner`] on its largest GPU part (the reduced sum is sent
//!    there).
//!
//! [`PartitionPolicy::Channels`] never splits; [`PartitionPolicy::Split`] splits every
//! channel over every device (tests and benchmarks). None of this can change output
//! bits: every device and every split gives the same sums.
//!
//! [`plan_memory`] sizes the run's in-flight window from each GPU's reported memory,
//! and [`transfers`] lists what crosses each device's PCIe link for the budget.

use std::collections::BTreeSet;
use std::sync::Arc;

use iqsim_core::TapResponse;
use iqsim_receiver::OutputFormat;
use iqsim_render::device::{
    Assignment, DeviceKind, Finalizer, KERNEL_CACHE_BYTES, Part, RenderDevice,
};
use iqsim_scenario::budget::{DeviceTraffic, PARTITION_BYTES_PER_SAMPLE, TransferKind};
use iqsim_waveform::continuous::{max_chip_table_bytes, source_response};

use crate::pipeline::DeviceSet;
use crate::plan::RunPlan;

/// Default CPU throughput per render worker, path-samples per second, when no
/// measurement is declared (prompt 20 measured about 34·10⁶ per thread).
pub const DEFAULT_CPU_PATH_RATE_PER_WORKER: f64 = 3.0e7;
/// Default GPU throughput, path-samples per second, when no measurement is declared.
/// Conservative: a T1000 is expected near 10⁹ on dense blocks (plan, "Capacity
/// estimate"); prompt 20 measured 1.1–2.7·10⁹ on a GTX 1660 SUPER and an RTX 3060.
pub const DEFAULT_GPU_PATH_RATE: f64 = 1.0e9;
/// Fraction of a device's throughput the planner fills.
pub const UTILIZATION: f64 = 0.8;
/// Minimum device memory planned for when a GPU reports none: the T1000 4 GB target.
pub const MIN_TARGET_MEMORY_BYTES: u64 = 4 << 30;
/// Device memory kept for the context, module, constant tables and edge-table cache.
pub const MEMORY_RESERVE_BYTES: u64 = 256 << 20;
/// Fraction of the remaining device memory left unused (fragmentation, other users).
pub const MEMORY_HEADROOM: f64 = 0.15;
/// Per-sample scratch allowance for rendering and port conversion. The render
/// kernel uses 16 B of sums and at most 8 B of error flags per sample.
pub const TRANSIENT_BYTES_PER_SAMPLE: u64 = 64;
/// Device bytes per render sample of a block held resident until its ordered
/// finalization (the i64 I/Q sums).
pub const RESIDENT_BYTES_PER_SAMPLE: u64 = 16;
/// Device bytes of one receiver filter: at most 2,000,001 f32 taps, with 8 B per tap of
/// history or extended white noise.
const FILTER_BYTES: u64 = 12 * 2_000_001;
/// Host-to-device bytes per render sample of the LO phases a receiver chain with an
/// LO stage uploads for device finalization (contracts §23.4).
pub const LO_PHASE_BYTES_PER_SAMPLE: u64 = 8;

/// How channels are spread over devices.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum PartitionPolicy {
    /// Complete channels first; split a channel only when no device can carry it
    /// and the shared links allow it.
    #[default]
    Auto,
    /// Never split a channel.
    Channels,
    /// Split every channel over every device.
    Split,
}

impl std::str::FromStr for PartitionPolicy {
    type Err = String;
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "auto" => Ok(Self::Auto),
            "channels" => Ok(Self::Channels),
            "split" => Ok(Self::Split),
            _ => Err(format!(
                "unknown partition policy {s:?}: expected auto, channels or split"
            )),
        }
    }
}

/// Where complete sums are finalized.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FinalizePolicy {
    /// On the owning GPU of a complete channel, or the largest GPU part of a split
    /// channel; on the host when there is no GPU part.
    #[default]
    Owner,
    /// Always on the host.
    Host,
}

impl std::str::FromStr for FinalizePolicy {
    type Err = String;
    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s {
            "owner" => Ok(Self::Owner),
            "host" => Ok(Self::Host),
            _ => Err(format!(
                "unknown finalize policy {s:?}: expected owner or host"
            )),
        }
    }
}

/// A device as the planner sees it.
#[derive(Clone, Debug, PartialEq)]
pub struct DeviceSpec {
    /// Selector (`cpu`, `cuda:0`, `cuda:0/s1`).
    pub id: String,
    /// CPU or GPU.
    pub kind: DeviceKind,
    /// The physical device whose memory and link this entry shares.
    pub physical: String,
    /// Sustained throughput, path-samples per second.
    pub path_rate: f64,
    /// Device memory available for buffers, bytes (`None`: host memory).
    pub memory_bytes: Option<u64>,
    /// The PCIe link resources its transfers cross.
    pub resources: Vec<String>,
}

/// A rendered channel as the planner sees it.
#[derive(Clone, Debug, PartialEq)]
pub struct ChannelSpec {
    /// Stream id.
    pub stream: String,
    /// Render rate, samples per second.
    pub rate_sps: f64,
    /// Render samples per block.
    pub block_len: u64,
    /// Estimated variable upload storage per part, including stage-1 IQ windows.
    pub upload_bytes: u64,
    /// One stage-1 kernel's tables for every source of chips and ray of the channel, on a
    /// GPU: zero without such sources. The render workers share them.
    pub kernel_bytes: u64,
    /// Scratch of the receiver stages without state beyond the per-sample allowance, per
    /// render worker: the noise filter.
    pub front_bytes: u64,
    /// Ordered receiver scratch, which may overlap the render workers.
    pub receiver_bytes: u64,
    /// Estimated load, path-samples per second.
    pub load: f64,
    /// Finalized output, bytes per second (after decimation, in the sink format).
    pub output_bytes_per_s: f64,
    /// A virtual receiver whose chain has an LO stage (device finalization uploads
    /// its phases).
    pub lo_phases: bool,
}

impl ChannelSpec {
    pub(crate) fn render_limit(&self) -> u64 {
        self.block_len
            .saturating_mul(TRANSIENT_BYTES_PER_SAMPLE)
            .saturating_add(self.upload_bytes)
    }
}

/// The planner's result.
#[derive(Clone, Debug, PartialEq)]
pub struct PartitionPlan {
    /// Per channel, in the order given.
    pub assignments: Vec<Assignment>,
    /// Per device, the load assigned, path-samples per second.
    pub device_load: Vec<f64>,
    /// Whether some device carries more than [`UTILIZATION`] of its throughput.
    pub overloaded: bool,
    /// What the planner decided and why, for logs and the dry run.
    pub notes: Vec<String>,
}

/// Names of resources whose aggregate traffic exceeds usable capacity.
pub(crate) fn overloads(
    scenario: &iqsim_scenario::Scenario,
    traffic: &[DeviceTraffic],
) -> BTreeSet<String> {
    use iqsim_scenario::budget::{ResourceStatus, budget_with};
    budget_with(scenario, true, traffic.to_vec())
        .resources
        .into_iter()
        .filter(|r| matches!(r.status, ResourceStatus::Over(_)))
        .map(|r| r.name)
        .collect()
}

/// Plans channels over devices. The callback returns overloaded resource names
/// for a complete traffic projection. Return an empty set without a topology.
pub fn plan_partitions(
    devices: &[DeviceSpec],
    channels: &[ChannelSpec],
    policy: PartitionPolicy,
    finalize: FinalizePolicy,
    over: &dyn Fn(&[DeviceTraffic]) -> BTreeSet<String>,
) -> Result<PartitionPlan, String> {
    if devices.is_empty() && !channels.is_empty() {
        return Err("no devices for rendered channels".into());
    }
    if devices
        .iter()
        .any(|d| !d.path_rate.is_finite() || d.path_rate <= 0.0)
        || channels.iter().any(|c| {
            !c.load.is_finite()
                || c.load < 0.0
                || !c.rate_sps.is_finite()
                || c.rate_sps <= 0.0
                || !c.output_bytes_per_s.is_finite()
                || c.output_bytes_per_s < 0.0
                || c.block_len == 0
        })
    {
        return Err("invalid device throughput or channel dimensions".into());
    }
    let mut plan = PartitionPlan {
        assignments: Vec::with_capacity(channels.len()),
        device_load: vec![0.0; devices.len()],
        overloaded: false,
        notes: Vec::new(),
    };
    if devices.is_empty() {
        return Ok(plan);
    }
    let capacity: Vec<f64> = devices
        .iter()
        .map(|d| (d.path_rate * UTILIZATION).max(0.0))
        .collect();
    let complete = |d: usize| {
        if devices[d].kind == DeviceKind::Gpu && finalize == FinalizePolicy::Owner {
            Assignment::owner(d)
        } else {
            Assignment::host_finalized(d)
        }
    };
    let split_finalizer = |parts: &[Part]| match finalize {
        FinalizePolicy::Host => Finalizer::Host,
        FinalizePolicy::Owner => parts
            .iter()
            .filter(|p| devices[p.device].kind == DeviceKind::Gpu)
            .max_by(|a, b| a.weight.cmp(&b.weight).then(b.device.cmp(&a.device)))
            .map_or(Finalizer::Host, |p| Finalizer::Device(p.device)),
    };
    let mut slots: Vec<Option<Assignment>> = vec![None; channels.len()];
    if policy == PartitionPolicy::Split && devices.len() > 1 {
        let max = devices.iter().map(|d| d.path_rate).fold(0.0, f64::max);
        let parts: Vec<Part> = (0..devices.len())
            .map(|d| Part {
                device: d,
                weight: weight_of(devices[d].path_rate, max),
            })
            .collect();
        let split = Assignment {
            finalizer: split_finalizer(&parts),
            parts,
        };
        for (c, ch) in channels.iter().enumerate() {
            charge(&mut plan.device_load, ch, &split);
            slots[c] = Some(split.clone());
        }
        plan.notes.push(format!(
            "every channel split over {} devices (partition policy split)",
            devices.len()
        ));
    } else {
        let mut order: Vec<usize> = (0..channels.len()).collect();
        order.sort_by(|&a, &b| {
            channels[b]
                .load
                .total_cmp(&channels[a].load)
                .then(a.cmp(&b))
        });
        let spare = |load: &[f64], d: usize| capacity[d] - load[d];
        let best_device = |load: &[f64]| {
            (0..devices.len())
                .max_by(|&a, &b| spare(load, a).total_cmp(&spare(load, b)).then(b.cmp(&a)))
                .expect("nonempty device list")
        };
        // Complete the remaining placement with whole channels. This reserves
        // their bandwidth, including changes of owner caused by earlier splits.
        let project = |mut load: Vec<f64>, rest: &[usize], mut traffic: Vec<DeviceTraffic>| {
            for &i in rest {
                let d = best_device(&load);
                load[d] += channels[i].load;
                traffic.extend(transfers(devices, &channels[i], &complete(d)));
            }
            over(&traffic)
        };
        let mut baseline = None;
        let mut placed = Vec::new();
        for (pos, &c) in order.iter().enumerate() {
            let ch = &channels[c];
            let best = best_device(&plan.device_load);
            let whole_fits = spare(&plan.device_load, best) >= ch.load;
            let mut chosen = None;
            if !whole_fits && policy == PartitionPolicy::Auto && devices.len() > 1 {
                let mut by_spare: Vec<usize> = (0..devices.len())
                    .filter(|&d| spare(&plan.device_load, d) > 0.0)
                    .collect();
                by_spare.sort_by(|&a, &b| {
                    spare(&plan.device_load, b)
                        .total_cmp(&spare(&plan.device_load, a))
                        .then(a.cmp(&b))
                });
                let mut set = Vec::new();
                let mut sum = 0.0;
                for d in by_spare {
                    set.push(d);
                    sum += spare(&plan.device_load, d);
                    if sum >= ch.load {
                        break;
                    }
                }
                if set.len() > 1 && sum >= ch.load {
                    let max = set
                        .iter()
                        .map(|&d| spare(&plan.device_load, d))
                        .fold(0.0, f64::max);
                    let parts: Vec<Part> = set
                        .iter()
                        .map(|&d| Part {
                            device: d,
                            weight: weight_of(spare(&plan.device_load, d), max),
                        })
                        .collect();
                    let candidate = Assignment {
                        finalizer: split_finalizer(&parts),
                        parts,
                    };
                    let whole = baseline
                        .get_or_insert_with(|| project(vec![0.0; devices.len()], &order, vec![]));
                    let mut with = placed.clone();
                    with.extend(transfers(devices, ch, &candidate));
                    let mut load = plan.device_load.clone();
                    charge(&mut load, ch, &candidate);
                    if project(load, &order[pos + 1..], with).is_subset(whole) {
                        plan.notes.push(format!(
                            "{} ({:.3e} path-samples/s) exceeds every device: split over {}",
                            ch.stream,
                            ch.load,
                            set.iter()
                                .map(|&d| devices[d].id.as_str())
                                .collect::<Vec<_>>()
                                .join(", ")
                        ));
                        chosen = Some(candidate);
                    } else {
                        plan.notes.push(format!(
                            "{} exceeds every device, but splitting it would overload a shared link; kept whole on {}",
                            ch.stream, devices[best].id
                        ));
                    }
                }
            }
            let a = chosen.unwrap_or_else(|| complete(best));
            charge(&mut plan.device_load, ch, &a);
            placed.extend(transfers(devices, ch, &a));
            slots[c] = Some(a);
        }
    }
    plan.assignments = slots
        .into_iter()
        .map(|a| a.expect("every channel assigned"))
        .collect();
    if !plan.device_load.iter().all(|v| v.is_finite()) {
        return Err("device load overflow".into());
    }
    plan.overloaded = plan
        .device_load
        .iter()
        .zip(&capacity)
        .any(|(l, c)| *l > *c * (1.0 + 1e-12));
    if plan.overloaded {
        plan.notes.push(
            "a device carries more than 80 % of its throughput: real-time pacing may underrun"
                .to_owned(),
        );
    }
    Ok(plan)
}

/// A u32 weight in proportion to `x / max` (1 to 1000).
fn weight_of(x: f64, max: f64) -> u32 {
    if max.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) || !x.is_finite() {
        return 1;
    }
    let w = (x / max * 1000.0).round();
    if w < 1.0 { 1 } else { w.min(1000.0) as u32 }
}

fn charge(load: &mut [f64], ch: &ChannelSpec, a: &Assignment) {
    let total: f64 = a.parts.iter().map(|p| f64::from(p.weight)).sum();
    for p in &a.parts {
        load[p.device] += ch.load * (f64::from(p.weight) / total);
    }
}

/// What `assignment` moves across each GPU's PCIe links for `channel`, in bits per
/// second (contracts §24.3). CPU parts move nothing.
pub fn transfers(
    devices: &[DeviceSpec],
    channel: &ChannelSpec,
    assignment: &Assignment,
) -> Vec<DeviceTraffic> {
    let sums_bps = channel.rate_sps * PARTITION_BYTES_PER_SAMPLE as f64 * 8.0;
    let output_bps = channel.output_bytes_per_s * 8.0;
    let phases_bps = if channel.lo_phases {
        channel.rate_sps * LO_PHASE_BYTES_PER_SAMPLE as f64 * 8.0
    } else {
        0.0
    };
    let mut out = Vec::new();
    let mut push = |d: usize, kind: TransferKind, out_bps: f64, in_bps: f64| {
        let dev = &devices[d];
        if dev.kind != DeviceKind::Gpu {
            return;
        }
        out.push(DeviceTraffic {
            resources: dev.resources.clone(),
            device: dev.id.clone(),
            stream: channel.stream.clone(),
            kind,
            out_bps,
            in_bps,
        });
    };
    if let [part] = assignment.parts[..] {
        match assignment.finalizer {
            Finalizer::Device(f) if f == part.device => {
                push(f, TransferKind::Output, phases_bps, output_bps);
            }
            Finalizer::Device(f) => {
                push(part.device, TransferKind::Sums, 0.0, sums_bps);
                push(f, TransferKind::Finalize, sums_bps + phases_bps, output_bps);
            }
            Finalizer::Host => push(part.device, TransferKind::Sums, 0.0, sums_bps),
        }
    } else {
        for p in &assignment.parts {
            push(p.device, TransferKind::Partition, 0.0, sums_bps);
        }
        if let Finalizer::Device(f) = assignment.finalizer {
            push(f, TransferKind::Finalize, sums_bps + phases_bps, output_bps);
        }
    }
    out
}

/// One physical GPU's memory plan.
#[derive(Clone, Debug, PartialEq)]
pub struct DeviceMemory {
    /// The physical device.
    pub physical: String,
    /// Memory reported (or the 4 GB minimum target when none was), bytes.
    pub reported_bytes: u64,
    /// What buffers may use: reported − reserve, less the headroom, bytes.
    pub usable_bytes: u64,
    /// Transient bytes of the concurrent render and finalization calls, and the kernel
    /// tables kept between blocks.
    pub transient_bytes: u64,
    /// Resident bytes per in-flight block (sums awaiting ordered finalization).
    pub resident_bytes_per_block: u64,
    /// Blocks that fit in flight (`usize::MAX` when nothing stays resident).
    pub max_blocks: usize,
}

/// The run's memory plan.
#[derive(Clone, Debug, PartialEq)]
pub struct MemoryPlan {
    /// Per physical GPU, in first-use order.
    pub devices: Vec<DeviceMemory>,
    /// The in-flight window every device allows (`usize::MAX`: no GPU limit).
    pub max_inflight_blocks: usize,
}

/// Sizes the in-flight window per physical GPU (§24.3). Each worker computes
/// one stream at a time, but all parts of that stream can be live simultaneously.
/// The ordered receiver stage runs concurrently with those workers.
pub fn plan_memory(
    devices: &[DeviceSpec],
    channels: &[ChannelSpec],
    assignments: &[Assignment],
    workers: usize,
) -> Result<MemoryPlan, String> {
    if channels.len() != assignments.len() {
        return Err("missing channel assignments".into());
    }
    for a in assignments {
        a.validate(devices.len())?;
    }
    let mut plan = MemoryPlan {
        devices: Vec::new(),
        max_inflight_blocks: usize::MAX,
    };
    for dev in devices.iter().filter(|d| d.kind == DeviceKind::Gpu) {
        let p = &dev.physical;
        if plan.devices.iter().any(|d| &d.physical == p) {
            continue;
        }
        let reported = devices
            .iter()
            .filter(|d| &d.physical == p)
            .filter_map(|d| d.memory_bytes)
            .min()
            .unwrap_or(MIN_TARGET_MEMORY_BYTES);
        let mut largest = 0;
        let mut resident = 0_u64;
        let mut ordered = 0;
        let (mut kernels, mut chip_channels) = (0, 0);
        for (ch, a) in channels.iter().zip(assignments) {
            let parts = a
                .parts
                .iter()
                .filter(|part| &devices[part.device].physical == p)
                .count() as u64;
            let scratch = ch.block_len.saturating_mul(TRANSIENT_BYTES_PER_SAMPLE);
            largest = largest.max(ch.render_limit().saturating_mul(parts));
            if parts > 0 && ch.kernel_bytes > 0 {
                kernels = kernels.max(ch.kernel_bytes);
                chip_channels += 1;
            }
            if let Finalizer::Device(f) = a.finalizer
                && &devices[f].physical == p
            {
                largest = largest.max(scratch.saturating_add(ch.front_bytes));
                ordered = ordered.max(ch.receiver_bytes);
                resident =
                    resident.saturating_add(ch.block_len.saturating_mul(RESIDENT_BYTES_PER_SAMPLE));
            }
        }
        let after_reserve = reported.saturating_sub(MEMORY_RESERVE_BYTES);
        let usable = (after_reserve as f64 * (1.0 - MEMORY_HEADROOM)) as u64;
        let calls = workers.max(1) as u64;
        // The blocks in flight follow each other, and a link moves on to its next kernel at
        // most once in a block. So c blocks of a channel read at most c + 1 kernels of a
        // link. They may have left the cache while they are still read.
        let kernels = match chip_channels {
            0 => 0,
            n => KERNEL_CACHE_BYTES.saturating_add(kernels.saturating_mul(calls + calls.min(n))),
        };
        let transient = largest
            .saturating_mul(calls)
            .saturating_add(ordered)
            .saturating_add(kernels);
        let room = usable.saturating_sub(transient);
        let max_blocks = match room.checked_div(resident) {
            Some(n) => usize::try_from(n).unwrap_or(usize::MAX),
            None if transient > usable => 0,
            None => usize::MAX,
        };
        let mib = |b: u64| b as f64 / f64::from(1u32 << 20);
        if max_blocks < 2 {
            return Err(format!(
                "{p} reports {:.0} MiB; {:.0} MiB is usable after the {:.0} MiB reserve and {:.0} % headroom, but {} concurrent workers and ordered finalization need {:.0} MiB and two blocks of resident sums {:.0} MiB more. Shorten render.block, run fewer render threads (--threads), or put fewer channels on {p}",
                mib(reported),
                mib(usable),
                mib(MEMORY_RESERVE_BYTES),
                MEMORY_HEADROOM * 100.0,
                workers.max(1),
                mib(transient),
                mib(resident.saturating_mul(2)),
            ));
        }
        plan.max_inflight_blocks = plan.max_inflight_blocks.min(max_blocks);
        plan.devices.push(DeviceMemory {
            physical: p.clone(),
            reported_bytes: reported,
            usable_bytes: usable,
            transient_bytes: transient,
            resident_bytes_per_block: resident,
            max_blocks,
        });
    }
    Ok(plan)
}

/// Time on the air charged per scheduled emission by the load estimate: a Mode A/C
/// interrogation (P1 to P3 plus edges, about 22 µs) or reply (20.3 µs plus SPI), with
/// filter support.
pub const SCHEDULED_EMISSION_PS: i64 = 30_000_000;

/// A device the scenario declares (`[[devices]]`, contracts §24).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DeclaredDevice {
    /// `cpu` or `cuda:N`.
    pub name: String,
    /// The PCIe link resources it crosses.
    pub resources: Vec<String>,
    /// Measured throughput, path-samples per second.
    pub path_rate: Option<f64>,
}

/// The `[[devices]]` of a scenario.
pub fn declared_devices(s: &iqsim_scenario::Scenario) -> Vec<DeclaredDevice> {
    s.devices
        .iter()
        .map(|d| DeclaredDevice {
            name: d.name.get_ref().clone(),
            resources: d.resources.iter().map(|r| r.as_str().to_owned()).collect(),
            path_rate: d.path_rate.as_ref().map(|r| *r.get_ref()),
        })
        .collect()
}

/// The planner's view of `devices`: throughput and links from the declared device
/// with the same id or physical device, otherwise the defaults
/// ([`DEFAULT_CPU_PATH_RATE_PER_WORKER`] × `workers`, [`DEFAULT_GPU_PATH_RATE`]).
pub fn device_specs(
    devices: &[Arc<dyn RenderDevice>],
    declared: &[DeclaredDevice],
    workers: usize,
) -> Vec<DeviceSpec> {
    devices
        .iter()
        .map(|d| {
            let desc = d.desc();
            let decl = declared
                .iter()
                .find(|x| x.name == desc.id)
                .or_else(|| declared.iter().find(|x| x.name == desc.physical));
            let default = match desc.kind {
                DeviceKind::Cpu => DEFAULT_CPU_PATH_RATE_PER_WORKER * workers.max(1) as f64,
                DeviceKind::Gpu => DEFAULT_GPU_PATH_RATE,
            };
            DeviceSpec {
                id: desc.id.clone(),
                kind: desc.kind,
                physical: desc.physical.clone(),
                path_rate: decl.and_then(|x| x.path_rate).unwrap_or(default),
                memory_bytes: desc.memory_bytes,
                resources: decl.map(|x| x.resources.clone()).unwrap_or_default(),
            }
        })
        .collect()
}

/// The planner's view of declared devices alone (the dry run, which opens none):
/// kind from the name, memory unknown (planned at the 4 GB minimum target).
pub fn declared_specs(declared: &[DeclaredDevice], workers: usize) -> Vec<DeviceSpec> {
    declared
        .iter()
        .map(|d| {
            let kind = if d.name == "cpu" {
                DeviceKind::Cpu
            } else {
                DeviceKind::Gpu
            };
            let default = match kind {
                DeviceKind::Cpu => DEFAULT_CPU_PATH_RATE_PER_WORKER * workers.max(1) as f64,
                DeviceKind::Gpu => DEFAULT_GPU_PATH_RATE,
            };
            DeviceSpec {
                id: d.name.clone(),
                kind,
                physical: d.name.clone(),
                path_rate: d.path_rate.unwrap_or(default),
                memory_bytes: None,
                resources: d.resources.clone(),
            }
        })
        .collect()
}

/// Number of simultaneous propagation paths per emitter channel the planner
/// budgets for: 2 when ground reflection is enabled (direct + reflected), else 1.
fn paths_per_channel(plan: &RunPlan) -> u64 {
    if plan
        .resolved
        .propagation
        .as_ref()
        .is_some_and(|p| p.reflection.is_some())
    {
        2
    } else {
        1
    }
}

/// The estimated load of every stream: render rate × the expected number of
/// emitter channels on the air (contracts §24.2), doubled when reflection is enabled.
/// An always-on emitter (CW, IQ file) counts 1; a scheduled one its duty: a `pulse`
/// its rise + width + fall over its period (1 ms for a responder), an SSR interrogator
/// channel [`SCHEDULED_EMISSION_PS`] per PRI, a transponder that time per PRI of every
/// interrogator it answers. Each duty is capped at 1.
pub fn stream_loads(plan: &RunPlan) -> Vec<f64> {
    let emitters = &plan.resolved.emitters;
    let pri_of = |name: &str| {
        emitters
            .iter()
            .find(|e| e.name == name)
            .and_then(|e| e.ssr_interrogator.as_ref())
            .map(|i| i.pri_ps)
    };
    let duty: f64 = plan
        .channels
        .iter()
        .map(|&(e, _)| {
            let e = &emitters[e];
            let d = if let Some(i) = &e.ssr_interrogator {
                SCHEDULED_EMISSION_PS as f64 / i.pri_ps.max(1) as f64
            } else if let Some(t) = &e.mode_ac_transponder {
                t.interrogators
                    .iter()
                    .filter_map(|n| pri_of(n))
                    .map(|pri| SCHEDULED_EMISSION_PS as f64 / pri.max(1) as f64)
                    .sum()
            } else if let Some(p) = &e.pulse {
                let on =
                    (i128::from(p.rise_ps) + i128::from(p.width_ps) + i128::from(p.fall_ps)) as f64;
                let period = e.periodic.as_ref().map_or(1e9, |x| x.interval_ps as f64);
                on / period.max(1.0)
            } else {
                1.0
            };
            d.clamp(0.0, 1.0)
        })
        .sum();
    let rays = paths_per_channel(plan) as f64;
    plan.streams
        .iter()
        .map(|s| s.rate().num() as f64 / s.rate().den() as f64 * duty * rays)
        .collect()
}

/// Upper bound on CUDA render allocations for a part. Splitting retains the
/// full arenas and emission tables and only removes paths. Empty arrays are
/// uploaded as eight-byte placeholders. Chunk length one maximizes flags. The kernel
/// tables are not included: the calls share them, and [`plan_memory`] counts them.
pub(crate) fn render_bytes(w: &iqsim_worklist::BlockWorkList) -> u64 {
    fn bytes<T>(s: &[T]) -> u64 {
        (size_of_val(s) as u64).max(8)
    }
    [
        bytes(&w.paths),
        bytes(&w.cw),
        bytes(&w.trains),
        bytes(&w.pulses),
        bytes(&w.continuous),
        bytes(&w.tables.headers),
        bytes(&w.tables.points),
        bytes(&w.windows.headers),
        bytes(&w.windows.samples),
        bytes(&w.windows.chips),
        bytes(&w.windows.chip_words),
        // An address and the dimensions of each kernel.
        (16 * w.windows.kernels.len() as u64).max(8),
    ]
    .into_iter()
    .fold(w.len.saturating_mul(24), u64::saturating_add)
}

/// Largest oversampling exponent a source can need, whatever the target: 5 (32 points
/// per native sample, twice what any sampled source uses) or, for a source of chips
/// whose band is wider than its rate, what that band needs.
fn window_log2_up(src: &crate::plan::ResolvedIqSource) -> u32 {
    use crate::plan::Generator;
    match (
        &src.generator,
        iqsim_core::SampleRate::from_ratio(src.rate_num, src.rate_den),
    ) {
        (Some(Generator::GpsL1Ca { .. }), Ok(rate)) => {
            iqsim_waveform::continuous::max_log2_up(rate, &src.response.spec())
        }
        _ => 5,
    }
}

/// Reserve one maximum-upsampling window per source, with Farrow padding.
/// Motion, segment splits and edge tables depend on the actual work list, so
/// the pipeline also checks the complete allocation before any part uploads.
fn upload_reservation(plan: &RunPlan) -> u64 {
    use iqsim_worklist::{MAX_WINDOW_LEN, PathSegment, SourceWindowHeader};
    let rays = paths_per_channel(plan);
    let mut bytes = (4_u64 << 20).saturating_add(
        (plan.channels.len() as u64)
            .saturating_mul(rays)
            .saturating_mul(size_of::<PathSegment>() as u64 + 8),
    );
    for src in plan
        .resolved
        .emitters
        .iter()
        .filter_map(|e| e.source.as_ref())
    {
        let points = ((plan.resolved.block_ps as u128 * u128::from(src.rate_num))
            << window_log2_up(src))
        .div_ceil(1_000_000_000_000 * u128::from(src.rate_den))
            + 8;
        let n = points.min(u128::from(MAX_WINDOW_LEN)) as u64;
        bytes = bytes
            .saturating_add((n * 8 + size_of::<SourceWindowHeader>() as u64).saturating_mul(rays));
    }
    bytes
}

/// Largest Doppler shift the kernel reservation allows for, as a fraction of the carrier:
/// 30 km/s of range rate. A live retune may take a source further out and its kernels
/// beyond the reservation. The memory headroom is there for that.
const MAX_DOPPLER: f64 = 1e-4;

/// The tables of one kernel for every source of chips and ray into stream `s`.
fn kernel_reservation(plan: &RunPlan, s: &crate::plan::StreamPlan) -> u64 {
    use crate::scene::StaticWaveform;
    let t = &s.target;
    let Ok(h) = TapResponse::new(t.kind, t.response, t.rate, t.center_uhz) else {
        return 0;
    };
    plan.emitters
        .iter()
        .filter_map(|e| match &e.waveform {
            StaticWaveform::Continuous(c) if c.chips.is_some() => {
                let phi = source_response(c.response_rate(), c.response).ok()?;
                let offset = e.carrier_uhz.abs_diff(t.center_uhz)
                    + (e.carrier_uhz as f64 * MAX_DOPPLER) as u64;
                Some(max_chip_table_bytes(c.rate, &phi, &h, offset))
            }
            _ => None,
        })
        .fold(0_u64, u64::saturating_add)
        .saturating_mul(paths_per_channel(plan))
}

/// The planner's view of stream `i` of `plan`, with load `load`.
pub fn channel_spec(plan: &RunPlan, i: usize, load: f64) -> ChannelSpec {
    let s = &plan.streams[i];
    let rate = s.rate().num() as f64 / s.rate().den() as f64;
    let factor = s
        .chain
        .as_ref()
        .and_then(|c| c.decimation.as_ref())
        .map_or(1.0, |d| f64::from(d.factor.max(1)));
    let bytes = match s.format {
        OutputFormat::Ci16 => 4.0,
        OutputFormat::Cf32 => 8.0,
    };
    ChannelSpec {
        stream: s.resolved.id.clone(),
        rate_sps: rate,
        block_len: s.resolved.block_len,
        upload_bytes: upload_reservation(plan),
        kernel_bytes: kernel_reservation(plan, s),
        // White noise, phases and x fit the per-sample allowance of a worker, whose render
        // buffers are free by then.
        front_bytes: s
            .chain
            .as_ref()
            .and_then(|c| c.noise.as_ref())
            .map_or(0, |_| FILTER_BYTES),
        // x, decimation, output and flags. Allow for scalar and empty buffers too.
        receiver_bytes: s.chain.as_ref().map_or(0, |c| {
            let filters = u64::from(c.decimation.is_some());
            64 * s.resolved.block_len + FILTER_BYTES * filters + 4096
        }),
        load,
        output_bytes_per_s: rate / factor * bytes,
        lo_phases: s.chain.as_ref().is_some_and(|c| c.lo.is_some()),
    }
}

/// A run's device plan: what the scheduler renders with and what the manifest and
/// the budget record.
#[derive(Debug)]
pub struct RunPartition {
    /// The devices and per-stream assignments.
    pub set: DeviceSet,
    /// The devices as planned.
    pub devices: Vec<DeviceSpec>,
    /// Per stream (plan order), its planner view, for rendered streams.
    pub channels: Vec<Option<ChannelSpec>>,
    /// The partition plan over the rendered streams.
    pub plan: PartitionPlan,
    /// The memory plan.
    pub memory: MemoryPlan,
    /// Host–device transfers of the plan.
    pub transfers: Vec<DeviceTraffic>,
}

/// Plans `plan`'s rendered streams (those with sinks) over `devices` and sizes the
/// in-flight window (contracts §24).
pub fn plan_run(
    plan: &RunPlan,
    devices: Vec<Arc<dyn RenderDevice>>,
    declared: &[DeclaredDevice],
    workers: usize,
    policy: PartitionPolicy,
    finalize: FinalizePolicy,
    over: &dyn Fn(&[DeviceTraffic]) -> BTreeSet<String>,
) -> Result<RunPartition, String> {
    let specs = device_specs(&devices, declared, workers);
    let loads = stream_loads(plan);
    let rendered: Vec<usize> = (0..plan.streams.len())
        .filter(|&i| !plan.streams[i].resolved.sinks.is_empty())
        .collect();
    let channels: Vec<ChannelSpec> = rendered
        .iter()
        .map(|&i| channel_spec(plan, i, loads[i]))
        .collect();
    let p = plan_partitions(&specs, &channels, policy, finalize, over)?;
    let memory = plan_memory(&specs, &channels, &p.assignments, workers)?;
    let transfers = channels
        .iter()
        .zip(&p.assignments)
        .flat_map(|(c, a)| transfers(&specs, c, a))
        .collect();
    let mut assignments = vec![None; plan.streams.len()];
    let mut per_stream = vec![None; plan.streams.len()];
    let mut render_limits = vec![u64::MAX; plan.streams.len()];
    for ((&i, a), c) in rendered.iter().zip(&p.assignments).zip(&channels) {
        if a.parts
            .iter()
            .any(|p| specs[p.device].kind == DeviceKind::Gpu)
        {
            render_limits[i] = c.render_limit();
        }
        assignments[i] = Some(a.clone());
        per_stream[i] = Some(c.clone());
    }
    Ok(RunPartition {
        set: DeviceSet {
            devices,
            assignments,
            max_inflight: memory.max_inflight_blocks,
            render_limits,
        },
        devices: specs,
        channels: per_stream,
        plan: p,
        memory,
        transfers,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gpu(id: &str, rate: f64) -> DeviceSpec {
        DeviceSpec {
            id: id.into(),
            kind: DeviceKind::Gpu,
            physical: id.into(),
            path_rate: rate,
            memory_bytes: Some(4 << 30),
            resources: vec![format!("{id}_link")],
        }
    }

    fn cpu(rate: f64) -> DeviceSpec {
        DeviceSpec {
            id: "cpu".into(),
            kind: DeviceKind::Cpu,
            physical: "cpu".into(),
            path_rate: rate,
            memory_bytes: None,
            resources: Vec::new(),
        }
    }

    fn channel(name: &str, rate: f64, paths: f64) -> ChannelSpec {
        ChannelSpec {
            stream: name.into(),
            rate_sps: rate,
            block_len: (rate / 1000.0) as u64,
            upload_bytes: 0,
            kernel_bytes: 0,
            front_bytes: 0,
            receiver_bytes: 0,
            load: rate * paths,
            output_bytes_per_s: rate * 4.0,
            lo_phases: false,
        }
    }

    #[test]
    fn complete_channels_spread_before_any_split() {
        let devices = [gpu("cuda:0", 1e9), gpu("cuda:1", 1e9)];
        // Four 100 MS/s channels of 3 paths: 3·10⁸ each, two per GPU.
        let channels: Vec<_> = (0..4)
            .map(|i| channel(&format!("rx.c{i}"), 1e8, 3.0))
            .collect();
        let p = plan_partitions(
            &devices,
            &channels,
            PartitionPolicy::Auto,
            FinalizePolicy::Owner,
            &|_| BTreeSet::new(),
        )
        .unwrap();
        assert!(p.assignments.iter().all(|a| !a.is_split()));
        assert_eq!(p.device_load, vec![6e8, 6e8]);
        assert!(!p.overloaded);
        // Owner finalization: only the output crosses the link.
        assert_eq!(p.assignments[0], Assignment::owner(0));
        let t = transfers(&devices, &channels[0], &p.assignments[0]);
        assert_eq!(t.len(), 1);
        assert_eq!(t[0].kind, TransferKind::Output);
        assert_eq!(t[0].in_bps, 1e8 * 4.0 * 8.0); // 400 MB/s
    }

    #[test]
    fn a_channel_beyond_every_device_is_split_in_proportion() {
        let devices = [gpu("cuda:0", 1e9), gpu("cuda:1", 1e9), cpu(2.5e8)];
        // 100 MS/s × 12 paths = 1.2·10⁹ > 0.8·10⁹ per GPU.
        let channels = [channel("rx.big", 1e8, 12.0)];
        let p = plan_partitions(
            &devices,
            &channels,
            PartitionPolicy::Auto,
            FinalizePolicy::Host,
            &|_| BTreeSet::new(),
        )
        .unwrap();
        let a = &p.assignments[0];
        assert!(a.is_split());
        assert_eq!(
            a.parts,
            vec![
                Part {
                    device: 0,
                    weight: 1000
                },
                Part {
                    device: 1,
                    weight: 1000
                }
            ]
        );
        assert_eq!(a.finalizer, Finalizer::Host);
        // Each GPU partition returns 16 B per sample: 1.6 GB/s.
        let t = transfers(&devices, &channels[0], a);
        assert_eq!(t.len(), 2);
        assert!(
            t.iter()
                .all(|t| t.kind == TransferKind::Partition && t.in_bps == 12.8e9)
        );
        assert!(!p.overloaded);
    }

    #[test]
    fn a_split_that_would_overload_a_link_is_refused() {
        let devices = [gpu("cuda:0", 1e9), gpu("cuda:1", 1e9)];
        let channels = [channel("rx.big", 1e8, 12.0)];
        let p = plan_partitions(
            &devices,
            &channels,
            PartitionPolicy::Auto,
            FinalizePolicy::Owner,
            &|t| {
                let mut overloaded = BTreeSet::from(["disk".into()]);
                if t.iter().any(|t| t.kind == TransferKind::Partition) {
                    overloaded.insert("root".into());
                }
                overloaded
            },
        )
        .unwrap();
        assert!(!p.assignments[0].is_split());
        assert!(p.overloaded);
        assert!(
            p.notes.iter().any(|n| n.contains("shared link")),
            "{:?}",
            p.notes
        );
    }

    #[test]
    fn split_checks_complete_placement_and_existing_overloads() {
        let devices = [gpu("cuda:0", 1e9), gpu("cuda:1", 1e9)];
        let channels = [channel("big", 1e8, 9.0), channel("later", 3e7, 9.0)];
        let plan = |limit| {
            plan_partitions(
                &devices,
                &channels,
                PartitionPolicy::Auto,
                FinalizePolicy::Owner,
                &|traffic| {
                    assert!(traffic.iter().any(|t| t.stream == "later"));
                    if traffic.iter().map(|t| t.in_bps).sum::<f64>() > limit * 8.0 {
                        BTreeSet::from(["root".into()])
                    } else {
                        BTreeSet::new()
                    }
                },
            )
            .unwrap()
        };
        assert!(!plan(3.65e9).assignments[0].is_split());
        assert!(plan(0.45e9).assignments[0].is_split());
    }

    #[test]
    fn invalid_inputs_are_not_empty_successes() {
        let mut c = channel("a", 1e6, 1.0);
        let plan = |devices: &[DeviceSpec], c| {
            plan_partitions(
                devices,
                &[c],
                PartitionPolicy::Auto,
                FinalizePolicy::Owner,
                &|_| BTreeSet::new(),
            )
        };
        assert!(plan(&[], c.clone()).is_err());
        c.load = f64::NAN;
        assert!(plan(&[cpu(1e8)], c).is_err());
    }

    #[test]
    fn channels_policy_never_splits_and_split_policy_always_does() {
        let devices = [gpu("cuda:0", 1e9), cpu(1e8)];
        let channels = [channel("a", 1e8, 12.0), channel("b", 1e6, 1.0)];
        let p = plan_partitions(
            &devices,
            &channels,
            PartitionPolicy::Channels,
            FinalizePolicy::Owner,
            &|_| BTreeSet::new(),
        )
        .unwrap();
        assert!(p.assignments.iter().all(|a| !a.is_split()));
        let p = plan_partitions(
            &devices,
            &channels,
            PartitionPolicy::Split,
            FinalizePolicy::Owner,
            &|_| BTreeSet::new(),
        )
        .unwrap();
        for a in &p.assignments {
            assert_eq!(a.parts.len(), 2);
            assert_eq!(a.parts[0].weight, 1000);
            assert_eq!(a.parts[1].weight, 100);
            // Owner: the GPU part finalizes after the host reduction.
            assert_eq!(a.finalizer, Finalizer::Device(0));
        }
    }

    #[test]
    fn complete_cpu_channels_finalize_on_the_host() {
        let p = plan_partitions(
            &[cpu(1e8)],
            &[channel("a", 1e6, 1.0)],
            PartitionPolicy::Auto,
            FinalizePolicy::Owner,
            &|_| BTreeSet::new(),
        )
        .unwrap();
        assert_eq!(p.assignments[0], Assignment::host_finalized(0));
        assert!(transfers(&[cpu(1e8)], &channel("a", 1e6, 1.0), &p.assignments[0]).is_empty());
    }

    /// Buffers are sized from reported memory, and a 4 GB T1000 holds the target
    /// load: four 100 MS/s channels in 10 ms blocks on one card, eight workers.
    #[test]
    fn a_4_gb_t1000_holds_the_target_load() {
        let devices = [gpu("cuda:0", 1e9)];
        let channels: Vec<_> = (0..4)
            .map(|i| ChannelSpec {
                block_len: 1_000_000,
                ..channel(&format!("c{i}"), 1e8, 1.0)
            })
            .collect();
        let a = vec![Assignment::owner(0); 4];
        let m = plan_memory(&devices, &channels, &a, 8).unwrap();
        let d = &m.devices[0];
        assert_eq!(d.reported_bytes, 4 << 30);
        assert_eq!(d.transient_bytes, 8 * 64_000_000);
        assert_eq!(d.resident_bytes_per_block, 4 * 16_000_000);
        // (0.85 × (4096 − 256) MiB − 512 MB) / 64 MB = 45.5: 45 blocks in flight.
        assert_eq!(m.max_inflight_blocks, 45);
        // The 3 GiB a T1000 might report free still holds the window (fewer blocks).
        let mut small = devices.clone();
        small[0].memory_bytes = Some(3 << 30);
        assert!(
            plan_memory(&small, &channels, &a, 8)
                .unwrap()
                .max_inflight_blocks
                >= 2
        );
    }

    #[test]
    fn too_little_memory_is_refused_with_what_to_change() {
        let mut devices = [gpu("cuda:0", 1e9)];
        devices[0].memory_bytes = Some(512 << 20);
        let channels = [ChannelSpec {
            block_len: 1_000_000,
            ..channel("c", 1e8, 1.0)
        }];
        let e = plan_memory(&devices, &channels, &[Assignment::owner(0)], 8).unwrap_err();
        assert!(e.contains("cuda:0") && e.contains("render.block"), "{e}");
        // Unknown memory plans for the 4 GB minimum target.
        devices[0].memory_bytes = None;
        assert!(plan_memory(&devices, &channels, &[Assignment::owner(0)], 8).is_ok());
    }

    #[test]
    fn windows_and_concurrent_parts_are_charged_per_physical_gpu() {
        let mut a = gpu("a", 1e9);
        a.physical = "shared".into();
        let mut b = a.clone();
        b.id = "b".into();
        let mut c = channel("c", 1e8, 8.0);
        c.block_len = 1_000_000;
        c.upload_bytes = 8 * 8 * 8 * c.block_len;
        let devices = [a, b];
        let channels = [c];
        let split = Assignment {
            parts: vec![
                Part {
                    device: 0,
                    weight: 1,
                },
                Part {
                    device: 1,
                    weight: 1,
                },
            ],
            finalizer: Finalizer::Host,
        };
        assert!(plan_memory(&devices, &channels, &[Assignment::owner(0)], 8).is_err());
        let m = plan_memory(&devices, &channels, &[split], 2).unwrap();
        assert_eq!(m.devices[0].transient_bytes, 4 * 576_000_000);
        let w = iqsim_render::synthetic::work_list(
            iqsim_render::synthetic::Workload::Dense,
            1000,
            64,
            21,
        );
        assert!(render_bytes(&w) > 24_000 + 8 * 8 * 1000);
    }

    /// The cache is there once, and each block in flight adds one kernel per link to it.
    #[test]
    fn kernel_tables_are_counted_once_for_all_workers() {
        let devices = [gpu("cuda:0", 1e9)];
        let with = |kernel_bytes, name| ChannelSpec {
            kernel_bytes,
            ..channel(name, 1e8, 1.0)
        };
        let owner = Assignment::owner(0);
        let bytes = |channels: &[ChannelSpec], workers| {
            let a = vec![owner.clone(); channels.len()];
            let m = plan_memory(&devices, channels, &a, workers).unwrap();
            m.devices[0].transient_bytes
        };
        let none = [with(0, "a"), with(0, "b")];
        let one = [with(1000, "a"), with(0, "b")];
        let two = [with(1000, "a"), with(700, "b")];
        for workers in [1, 8] {
            let rest = bytes(&none, workers) + KERNEL_CACHE_BYTES;
            let w = workers as u64;
            assert_eq!(bytes(&one, workers), rest + (w + 1) * 1000);
            assert_eq!(bytes(&two, workers), rest + (w + w.min(2)) * 1000);
        }
    }

    #[test]
    fn two_streams_of_one_gpu_share_its_memory() {
        let mut s0 = gpu("cuda:0/s0", 1e9);
        let mut s1 = gpu("cuda:0/s1", 1e9);
        s0.physical = "cuda:0".into();
        s1.physical = "cuda:0".into();
        let channels = [channel("a", 1e8, 1.0), channel("b", 1e8, 1.0)];
        let a = [Assignment::owner(0), Assignment::owner(1)];
        let m = plan_memory(&[s0, s1], &channels, &a, 4).unwrap();
        assert_eq!(m.devices.len(), 1);
        assert_eq!(m.devices[0].resident_bytes_per_block, 2 * 100_000 * 16);
    }
}
