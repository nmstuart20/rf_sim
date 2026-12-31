//! The load of every resource from the counted work and a machine's rates, and the changes
//! that would make a run fit.

use iqsim_render::device::{Assignment, DeviceKind, Finalizer};
use serde::Serialize;

use super::profile::{GpuRates, HostRates, Profile};
use super::{BlockWork, RayWork, Survey};
use crate::partition::{DeviceSpec, MemoryPlan};

/// Largest load of the busiest resource for a plain "yes".
pub const YES_LOAD: f64 = 0.75;

/// Whether a run keeps up with real time.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Verdict {
    /// The busiest resource needs at most 75 % of real time.
    Yes,
    /// It needs at most 100 %.
    Marginal,
    /// It needs more than there is.
    No,
}

/// One GPU of a [`Machine`].
#[derive(Clone, Debug, PartialEq)]
pub struct MachineGpu {
    /// Device id.
    pub id: String,
    /// What it needs per unit.
    pub ns: GpuRates,
}

/// Where a stream is rendered: (GPU or `None` for the CPU, share of the paths).
#[derive(Clone, Debug, PartialEq)]
struct Placement {
    parts: Vec<(Option<usize>, f64)>,
    finalizer: Option<usize>,
}

/// The machine and the setup a scenario would run with.
#[derive(Clone, Debug, PartialEq)]
pub struct Machine {
    /// Whether the rates were measured on this machine (`sim bench`).
    pub measured: bool,
    /// Worker threads of the run.
    pub threads: usize,
    /// Processor cores.
    pub cores: usize,
    /// The processor's rates.
    pub ns: HostRates,
    /// The GPUs the run uses.
    pub gpus: Vec<MachineGpu>,
    placement: Vec<Placement>,
    /// Blocks in flight that the GPUs' memory allows.
    max_inflight: Option<u64>,
    /// GPU memory: name and share used.
    memory: Vec<(String, f64)>,
    /// The output budget's resources: name and share used.
    budget: Vec<(String, f64)>,
}

impl Machine {
    /// Every stream on the CPU, with `profile`'s rates or, without one, the documented
    /// defaults.
    pub fn cpu(profile: Option<&Profile>, threads: usize, streams: usize) -> Self {
        let rates = profile.cloned().unwrap_or_default();
        Self {
            measured: profile.is_some(),
            threads,
            cores: if profile.is_some() {
                rates.cores
            } else {
                rates.cores.max(threads)
            },
            ns: rates.ns,
            gpus: Vec::new(),
            placement: vec![
                Placement {
                    parts: vec![(None, 1.0)],
                    finalizer: None,
                };
                streams
            ],
            max_inflight: None,
            memory: Vec::new(),
            budget: Vec::new(),
        }
    }

    /// The same machine with the rendered streams placed on `devices`.
    #[must_use]
    pub fn with_devices(
        mut self,
        profile: Option<&Profile>,
        devices: &[DeviceSpec],
        assignments: &[Assignment],
        memory: Option<&MemoryPlan>,
    ) -> Self {
        let mut index = vec![None; devices.len()];
        for (i, d) in devices.iter().enumerate() {
            if d.kind != DeviceKind::Gpu {
                continue;
            }
            // Two names of one GPU share it.
            let known = (0..i).find(|&j| devices[j].physical == d.physical);
            index[i] = known.and_then(|j| index[j]).or_else(|| {
                let ns = profile
                    .and_then(|p| p.gpus.iter().find(|g| g.id == d.id))
                    .map(|g| g.ns);
                self.measured &= ns.is_some();
                self.gpus.push(MachineGpu {
                    id: d.id.clone(),
                    ns: ns.unwrap_or_default(),
                });
                Some(self.gpus.len() - 1)
            });
        }
        self.placement = assignments
            .iter()
            .map(|a| {
                let total: f64 = a.parts.iter().map(|p| f64::from(p.weight)).sum();
                Placement {
                    parts: a
                        .parts
                        .iter()
                        .map(|p| (index[p.device], f64::from(p.weight) / total.max(1.0)))
                        .collect(),
                    finalizer: match a.finalizer {
                        Finalizer::Host => None,
                        Finalizer::Device(d) => index[d],
                    },
                }
            })
            .collect();
        if let Some(m) = memory {
            self.max_inflight = Some(m.max_inflight_blocks as u64);
            self.memory = m
                .devices
                .iter()
                .map(|d| {
                    let needed = d.transient_bytes + 2 * d.resident_bytes_per_block;
                    (
                        d.physical.clone(),
                        needed as f64 / d.usable_bytes.max(1) as f64,
                    )
                })
                .collect();
        }
        self
    }

    /// Adds the output budget's resources (contracts §8).
    #[must_use]
    pub fn with_budget(mut self, budget: &iqsim_scenario::budget::Budget) -> Self {
        self.budget = budget
            .resources
            .iter()
            .filter_map(|r| {
                let usable = r.usable_bps.filter(|u| *u > 0.0)?;
                Some((r.name.clone(), r.needed_bps() / usable))
            })
            .collect();
        self
    }
}

/// The load of one resource, as a share of real time.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Load {
    /// What it is, for a person.
    pub name: String,
    /// Over the whole survey.
    pub mean: f64,
    /// In the busiest stretch that the latency budget cannot absorb.
    pub busiest: f64,
}

/// Whether a run keeps up, and what limits it.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Estimate {
    /// The answer.
    pub verdict: Verdict,
    /// Whether the rates were measured on this machine.
    pub measured: bool,
    /// Worker threads.
    pub threads: usize,
    /// Seconds of signal the survey covered.
    pub surveyed_s: f64,
    /// Seconds of signal of the run.
    pub total_s: f64,
    /// Every resource's load, in a fixed order.
    pub loads: Vec<Load>,
    /// Shares of the threads' busiest load, largest first.
    pub thread_parts: Vec<(&'static str, f64)>,
    /// The resource that limits the run.
    pub limit: String,
    /// Its load: above 1, how many times too slow the run is.
    pub load: f64,
    /// GPU memory: name and share used.
    pub memory: Vec<(String, f64)>,
    /// Changes that make the answer a yes, or a statement that none was found.
    pub fixes: Vec<String>,
    /// Changes that would not help.
    pub useless: Vec<String>,
}

/// A change to a scenario or a machine that the model can evaluate.
#[derive(Clone, Debug)]
struct Setup {
    machine: Machine,
    /// Links that stay.
    links: Vec<bool>,
    /// Streams that stay.
    streams: Vec<bool>,
    reflection: bool,
    /// Whether surveys of the ground stay.
    propagation: bool,
    /// Factor on every sample rate.
    rate: f64,
}

const PARTS: [&str; 7] = [
    "path fits",
    "filtering source samples",
    "building work lists",
    "rendering",
    "waiting for the GPU",
    "receivers",
    "the ordered stage",
];

/// What one entry of the survey costs, in nanoseconds.
#[derive(Clone, Default)]
struct Cost {
    parts: [f64; PARTS.len()],
    ordered: f64,
    behavior: f64,
    delivery: f64,
    /// The slowest link's fits.
    chain: f64,
    reads: f64,
    gpus: Vec<f64>,
    links: Vec<f64>,
}

/// One series of costs per resource.
struct Series {
    name: String,
    ns: Vec<f64>,
    /// How many of it there are.
    count: f64,
}

/// The smallest speed, as a share of what is available, at which the work never falls
/// further behind than `slack_ns`: the largest `cost / (time + slack)` over every stretch.
fn busiest(costs: &[f64], entry_ns: f64, slack_ns: f64) -> f64 {
    let fits = |load: f64| {
        let mut behind = 0.0_f64;
        costs.iter().all(|c| {
            behind = (behind + c - load * entry_ns).max(0.0);
            behind <= load * slack_ns
        })
    };
    let mut hi = costs.iter().fold(0.0_f64, |a, &c| a.max(c)) / entry_ns;
    let mut lo = 0.0;
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if fits(mid) { hi = mid } else { lo = mid }
    }
    hi
}

impl Setup {
    fn new(survey: &Survey, machine: &Machine) -> Self {
        Self {
            machine: machine.clone(),
            links: vec![true; survey.satellites.len()],
            streams: vec![true; survey.streams.len()],
            reflection: true,
            propagation: true,
            rate: 1.0,
        }
    }

    /// The rendered work of one ray on the host (`None`) or a GPU, ns.
    fn render_ns(&self, w: &RayWork, gpu: Option<usize>, filtered: bool) -> f64 {
        let r = self.rate;
        match gpu {
            None => {
                let ns = &self.machine.ns;
                r * (w.cw as f64 * ns.cw_sample
                    + (w.sampled + w.chips) as f64 * ns.sampled_sample
                    + w.pulse_samples as f64 * ns.pulse_sample)
            }
            Some(g) => {
                let ns = &self.machine.gpus[g].ns;
                // A GPU that shares a stream with the CPU gets filtered points.
                let chips = if filtered {
                    r * w.chips as f64 * ns.sampled_sample
                } else {
                    r * w.chip_groups as f64 * ns.chip_group
                };
                r * (w.cw as f64 * ns.cw_sample
                    + w.sampled as f64 * ns.sampled_sample
                    + w.pulse_samples as f64 * ns.pulse_sample)
                    + chips
            }
        }
    }

    /// Adds what `work` of stream `s` over `blocks` blocks costs.
    fn stream(&self, survey: &Survey, s: usize, work: &BlockWork, blocks: f64, c: &mut Cost) {
        let facts = &survey.streams[s];
        let place = &self.machine.placement[s];
        let ns = &self.machine.ns;
        let samples = blocks * facts.rate_sps * survey.block_s * self.rate;
        // Workers filter chips when any part of the stream is on the CPU (contracts §5.6).
        let filtered = place.parts.iter().any(|(g, _)| g.is_none());
        let mut render = vec![0.0; place.parts.len()];
        for (l, link) in work.iter().enumerate() {
            if !self.links.get(l).copied().unwrap_or(true) {
                continue;
            }
            let satellite = survey.satellites.get(l) == Some(&true);
            let solve = if satellite {
                ns.satellite_solve
            } else {
                ns.solve
            };
            let mut fits = 0.0;
            let rays = [solve, solve + ns.reflected_solve];
            for (w, solve) in link.iter().zip(rays).take(1 + usize::from(self.reflection)) {
                fits += w.solves as f64 * solve;
                if self.propagation {
                    fits += w.posts as f64 * ns.ground_post
                        + w.smooth as f64 * ns.smooth_post
                        + w.searched as f64 * ns.searched_post;
                }
                c.parts[1] += w.taps as f64 * ns.tap;
                let mut points = w.points as f64;
                if filtered {
                    c.parts[1] += w.chip_sums as f64 * ns.chip_sum * self.rate;
                    points += w.chip_points as f64;
                }
                let lists = w.paths as f64 * ns.path;
                c.reads += lists;
                c.parts[2] += lists + points * ns.point + w.pulses as f64 * ns.pulse;
                c.behavior += w.pulses as f64 * ns.behavior_pulse;
                for ((gpu, share), sum) in place.parts.iter().zip(&mut render) {
                    *sum += share * self.render_ns(w, *gpu, filtered);
                }
            }
            c.parts[0] += fits;
            if c.links.len() <= l {
                c.links.resize(l + 1, 0.0);
            }
            c.links[l] = c.links[l].max(fits);
        }
        let split = place.parts.len() > 1;
        let mut wait = 0.0_f64;
        for ((gpu, _), sum) in place.parts.iter().zip(render) {
            let Some(g) = *gpu else {
                c.parts[3] += sum;
                continue;
            };
            let r = &self.machine.gpus[g].ns;
            // Complete sums stay on the GPU that finalizes them (contracts §24.3).
            let copies = f64::from(u8::from(split || place.finalizer.is_none()));
            let call = blocks * r.render_call + sum + copies * 16.0 * samples * r.download_byte;
            c.gpus[g] += call;
            wait = wait.max(call);
        }
        c.parts[4] += wait;
        let lo = if facts.lo {
            samples * ns.lo_sample
        } else {
            0.0
        };
        let decimation = facts.decimation.map_or(0.0, |(m, taps)| {
            samples / m as f64 * taps as f64 * ns.decimation_tap
        });
        let (parallel, ordered) = match place.finalizer.filter(|_| facts.receiver) {
            Some(g) => {
                let r = &self.machine.gpus[g].ns;
                let upload = if split {
                    16.0 * samples * r.upload_byte
                } else {
                    0.0
                };
                let front = blocks * r.receiver_call + samples * r.receiver_sample + upload;
                let ordered = blocks * r.ordered_call + samples * r.ordered_sample;
                c.gpus[g] += front + ordered;
                (front + lo, ordered)
            }
            None => {
                let noise = samples * facts.noise_taps as f64 * ns.noise_tap;
                let ordered = if facts.receiver {
                    samples * ns.ordered_sample + decimation
                } else {
                    0.0
                };
                (samples * ns.receiver_sample + noise + lo, ordered)
            }
        };
        c.parts[5] += parallel;
        c.parts[6] += ordered;
        c.ordered += ordered;
        c.delivery += samples * facts.sink_bytes * ns.sink_byte;
    }

    fn cost(&self, survey: &Survey, entry: usize) -> Cost {
        let blocks = survey.entry_blocks(entry);
        let mut c = Cost {
            gpus: vec![0.0; self.machine.gpus.len()],
            ..Cost::default()
        };
        for (s, work) in survey.work[entry].iter().enumerate() {
            if self.streams[s] {
                self.stream(survey, s, work, blocks, &mut c);
            }
        }
        // Cheap links share a batch, whose links are fitted one after the other.
        let batch = (blocks * crate::scene::FIT_BATCH_NS as f64).min(c.parts[0]);
        c.chain = c.links.iter().fold(batch, |a, &b| a.max(b));
        c
    }

    fn series(&self, survey: &Survey) -> (Vec<Series>, Vec<Cost>) {
        let costs: Vec<Cost> = (0..survey.work.len())
            .map(|e| self.cost(survey, e))
            .collect();
        let one = |name: &str, count: f64, f: &dyn Fn(&Cost) -> f64| Series {
            name: name.to_owned(),
            ns: costs.iter().map(f).collect(),
            count,
        };
        let m = &self.machine;
        let threads = m.threads.min(m.cores).max(1) as f64;
        let mut all = vec![
            one(&thread_name(m.threads), threads, &|c| c.parts.iter().sum()),
            one("the slowest link's path fits", 1.0, &|c| c.chain),
            one("reading sources in order", 1.0, &|c| c.reads),
            one("the ordered stage", 1.0, &|c| c.ordered),
            one("behavior", 1.0, &|c| c.behavior),
            one("delivery to the sinks", 1.0, &|c| c.delivery),
        ];
        for (g, gpu) in m.gpus.iter().enumerate() {
            all.push(one(&format!("GPU {}", gpu.id), 1.0, &|c| c.gpus[g]));
        }
        for (g, gpu) in m.gpus.iter().enumerate() {
            let (up, down) = self.copies(survey, g);
            let ns = &gpu.ns;
            all.push(Series {
                name: format!("copies to and from {}", gpu.id),
                ns: up
                    .iter()
                    .zip(&down)
                    .map(|(u, d)| (u * ns.upload_byte).max(d * ns.download_byte))
                    .collect(),
                count: 1.0,
            });
        }
        (all, costs)
    }

    /// Bytes copied to and from GPU `g`, per entry.
    fn copies(&self, survey: &Survey, g: usize) -> (Vec<f64>, Vec<f64>) {
        let mut up = vec![0.0; survey.work.len()];
        let mut down = up.clone();
        for (e, streams) in survey.work.iter().enumerate() {
            for (s, work) in streams.iter().enumerate().filter(|(s, _)| self.streams[*s]) {
                let place = &self.machine.placement[s];
                let facts = &survey.streams[s];
                let samples = survey.entry_blocks(e) * facts.rate_sps * survey.block_s * self.rate;
                let filtered = place.parts.iter().any(|(p, _)| p.is_none());
                let split = place.parts.len() > 1;
                for (_, share) in place.parts.iter().filter(|(p, _)| *p == Some(g)) {
                    let bytes: u64 = work
                        .iter()
                        .enumerate()
                        .filter(|(l, _)| self.links.get(*l).copied().unwrap_or(true))
                        .flat_map(|(_, l)| &l[..1 + usize::from(self.reflection)])
                        .map(|w| w.upload + if filtered { 8 * w.chip_points } else { 0 })
                        .sum();
                    up[e] += share * bytes as f64;
                    if split || place.finalizer.is_none() {
                        down[e] += 16.0 * samples;
                    }
                }
                if place.finalizer == Some(g) {
                    down[e] += samples * facts.output_bytes;
                    if split {
                        up[e] += 16.0 * samples;
                    }
                }
            }
        }
        (up, down)
    }

    /// Every load, and the threads' parts in proportion.
    fn loads(&self, survey: &Survey) -> (Vec<Load>, Vec<(&'static str, f64)>) {
        let (series, costs) = self.series(survey);
        let block_ns = survey.block_s * 1e9;
        // A block in flight is late when it has not finished by its release.
        let depth = (survey.buffer_s / survey.block_s)
            .min(4096.0)
            .min(survey.total_blocks as f64)
            .min(
                self.machine
                    .max_inflight
                    .map_or(f64::INFINITY, |n| n as f64),
            );
        let slack = (depth - 1.0).max(0.0) * block_ns;
        let mut loads: Vec<Load> = series
            .into_iter()
            .map(|s| {
                let ns: Vec<f64> = s.ns.iter().map(|x| x / s.count).collect();
                let total: f64 = ns.iter().sum();
                let mean = total / (survey.blocks.max(1) as f64 * block_ns);
                // The buffer hides part of a short run's load; what the run needs in the
                // long term still counts.
                let busiest = busiest(&ns, survey.stride as f64 * block_ns, slack).max(mean);
                Load {
                    name: s.name,
                    mean,
                    busiest,
                }
            })
            .collect();
        let bytes = |kept: bool| -> f64 {
            survey
                .streams
                .iter()
                .zip(&self.streams)
                .filter(|(_, keep)| !kept || **keep)
                .map(|(s, _)| s.rate_sps * s.sink_bytes)
                .sum()
        };
        let all = bytes(false);
        let share = self.rate * if all > 0.0 { bytes(true) / all } else { 1.0 };
        for (name, load) in &self.machine.budget {
            loads.push(Load {
                name: format!("resource {name}"),
                mean: load * share,
                busiest: load * share,
            });
        }
        let mut sums = [0.0; PARTS.len()];
        for c in &costs {
            for (s, x) in sums.iter_mut().zip(c.parts) {
                *s += x;
            }
        }
        let total: f64 = sums.iter().sum::<f64>().max(1e-9);
        let mut parts: Vec<_> = PARTS
            .into_iter()
            .zip(sums)
            .map(|(name, x)| (name, x / total * loads[0].busiest))
            .collect();
        parts.sort_by(|a, b| b.1.total_cmp(&a.1));
        (loads, parts)
    }

    fn peak(&self, survey: &Survey) -> f64 {
        let (loads, _) = self.loads(survey);
        loads.iter().fold(0.0, |a, l| a.max(l.busiest))
    }

    fn fits(&self, survey: &Survey) -> bool {
        self.peak(survey) <= YES_LOAD
    }
}

impl Survey {
    fn entry_blocks(&self, entry: usize) -> f64 {
        let first = entry as u64 * self.stride;
        self.stride.min(self.blocks.saturating_sub(first)) as f64
    }

    /// The links `pick` accepts that render anything, dearest first.
    fn dearest(&self, setup: &Setup, pick: impl Fn(usize) -> bool) -> Vec<usize> {
        let mut cost = vec![0.0; self.satellites.len()];
        let mut paths = vec![0; self.satellites.len()];
        for streams in &self.work {
            for work in streams {
                for (l, link) in work.iter().enumerate().take(self.satellites.len()) {
                    for w in link {
                        paths[l] += w.paths;
                        cost[l] += w.solves as f64 * setup.machine.ns.satellite_solve
                            + w.taps as f64 * setup.machine.ns.tap
                            + w.chip_sums as f64 * setup.machine.ns.chip_sum;
                    }
                }
            }
        }
        let mut order: Vec<usize> = (0..self.satellites.len())
            .filter(|&l| paths[l] > 0 && pick(l))
            .collect();
        order.sort_by(|a, b| cost[*b].total_cmp(&cost[*a]).then(a.cmp(b)));
        order
    }
}

fn thread_name(n: usize) -> String {
    if n == 1 {
        "the worker thread".into()
    } else {
        format!("the {n} threads")
    }
}

/// The largest `n` in `lo..hi` that `ok` accepts, if `ok` holds below some limit.
fn largest(mut lo: usize, mut hi: usize, ok: impl Fn(usize) -> bool) -> Option<usize> {
    if lo >= hi || !ok(lo) {
        return None;
    }
    while hi - lo > 1 {
        let mid = lo.midpoint(hi);
        if ok(mid) { lo = mid } else { hi = mid }
    }
    Some(lo)
}

/// A change with a size: its best (smallest) size that makes `setup` fit, and its text.
fn sized(survey: &Survey, setup: &Setup) -> Vec<(String, Setup)> {
    let mut out = Vec::new();
    let fits = |s: &Setup| s.fits(survey);
    // Fewer satellites, or fewer emitters.
    for (satellite, what) in [(true, "satellites in view"), (false, "emitters")] {
        let order = survey.dearest(setup, |l| survey.satellites[l] == satellite);
        // The dearest stay, so that the answer holds whichever are taken out.
        let keep = |n: usize| {
            let mut s = setup.clone();
            for &l in &order[n..] {
                s.links[l] = false;
            }
            s
        };
        if let Some(n) = largest(1, order.len(), |n| fits(&keep(n))) {
            out.push((
                format!("reduce the {what} from {} to {n}", order.len()),
                keep(n),
            ));
        }
    }
    // More threads.
    let with = |n: usize| {
        let mut s = setup.clone();
        s.machine.threads = n;
        s.machine.cores = s.machine.cores.max(n);
        s
    };
    let now = setup.machine.threads;
    // `largest` looks for the last count that fits, counted down from 256.
    if let Some(n) = largest(0, 256_usize.saturating_sub(now), |n| fits(&with(256 - n))) {
        let n = 256 - n;
        let cores = setup.machine.cores;
        let note = if n > cores {
            format!(", which needs a processor with {n} cores ({cores} here)")
        } else {
            String::new()
        };
        out.push((format!("use {n} threads{note}"), with(n)));
    }
    // A faster GPU.
    if !setup.machine.gpus.is_empty() {
        let with = |quarters: usize| {
            let mut s = setup.clone();
            let f = quarters as f64 / 4.0;
            for g in &mut s.machine.gpus {
                g.ns = GpuRates {
                    render_call: g.ns.render_call / f,
                    cw_sample: g.ns.cw_sample / f,
                    sampled_sample: g.ns.sampled_sample / f,
                    pulse_sample: g.ns.pulse_sample / f,
                    chip_group: g.ns.chip_group / f,
                    receiver_call: g.ns.receiver_call / f,
                    receiver_sample: g.ns.receiver_sample / f,
                    ordered_call: g.ns.ordered_call / f,
                    ordered_sample: g.ns.ordered_sample / f,
                    ..g.ns
                };
            }
            s
        };
        if let Some(n) = largest(0, 28, |n| fits(&with(32 - n))) {
            let n = 32 - n;
            out.push((
                format!("use a GPU {} times as fast", n as f64 / 4.0),
                with(n),
            ));
        }
    }
    // A lower sample rate, in twentieths.
    let with = |n: usize| {
        let mut s = setup.clone();
        s.rate *= n as f64 / 20.0;
        s
    };
    if let Some(n) = largest(4, 20, |n| fits(&with(n))) {
        let now = survey
            .streams
            .iter()
            .map(|s| s.rate_sps)
            .fold(0.0, f64::max)
            / 1e6;
        out.push((
            format!(
                "lower the sample rate from {now} to {} MS/s, with a bandwidth that fits it",
                (now * n as f64 * 50.0).floor() / 1000.0
            ),
            with(n),
        ));
    }
    // Fewer channels.
    let n = survey.streams.len();
    let with = |n: usize| {
        let mut s = setup.clone();
        s.streams[n..].fill(false);
        s
    };
    if let Some(k) = largest(1, n, |k| fits(&with(k))) {
        out.push((format!("record {k} of the {n} channels and ports"), with(k)));
    }
    out
}

/// Changes without a size.
fn switches(survey: &Survey, setup: &Setup) -> Vec<(String, Setup)> {
    let mut out = Vec::new();
    let reflected = |b: &BlockWork| b.iter().any(|l| l[1].solves > 0);
    if survey.work.iter().flatten().any(reflected) {
        let mut s = setup.clone();
        s.reflection = false;
        out.push(("turn reflection off ([propagation.reflection])".into(), s));
    }
    let surveyed = |b: &BlockWork| b.iter().any(|l| l[0].posts + l[0].smooth > 0);
    if survey.work.iter().flatten().any(surveyed) {
        let mut s = setup.clone();
        s.reflection = false;
        s.propagation = false;
        let name = "leave out [propagation], so that links are in free space";
        out.push((name.into(), s));
    }
    let m = &setup.machine;
    if m.placement.iter().any(|p| p.finalizer.is_some()) {
        let mut s = setup.clone();
        for p in &mut s.machine.placement {
            p.finalizer = None;
        }
        out.push(("run the receivers on the host (--finalize host)".into(), s));
    }
    out.push(another_gpu(survey, setup));
    out
}

/// The setup with one more GPU like the first, or with a first one.
fn another_gpu(survey: &Survey, setup: &Setup) -> (String, Setup) {
    let mut s = setup.clone();
    let m = &mut s.machine;
    let Some(first) = m.gpus.first().cloned() else {
        m.gpus.push(MachineGpu {
            id: "cuda:0".into(),
            ns: GpuRates::default(),
        });
        for (p, facts) in m.placement.iter_mut().zip(&survey.streams) {
            p.parts = vec![(Some(0), 1.0)];
            p.finalizer = facts.receiver.then_some(0);
        }
        return ("render on a GPU like an NVIDIA RTX 3060".into(), s);
    };
    let new = m.gpus.len();
    m.gpus.push(MachineGpu {
        id: "the new GPU".into(),
        ns: first.ns,
    });
    if m.placement.len() == 1 {
        let p = &mut m.placement[0];
        for (_, share) in &mut p.parts {
            *share *= new as f64 / (new + 1) as f64;
        }
        p.parts.push((Some(new), 1.0 / (new + 1) as f64));
    } else {
        // Every (n+1)-th stream moves whole.
        for p in m.placement.iter_mut().skip(new).step_by(new + 1) {
            p.parts = vec![(Some(new), 1.0)];
            p.finalizer = p.finalizer.map(|_| new);
        }
    }
    let name = match new {
        1 => "add a second GPU like the first".into(),
        n => format!("add GPU number {}", n + 1),
    };
    (name, s)
}

/// The estimate of `survey` on `machine`.
pub fn estimate(survey: &Survey, machine: &Machine) -> Estimate {
    let setup = Setup::new(survey, machine);
    let (loads, thread_parts) = setup.loads(survey);
    let limit = loads
        .iter()
        .max_by(|a, b| a.busiest.total_cmp(&b.busiest))
        .expect("a machine has resources")
        .clone();
    let verdict = match limit.busiest {
        x if x <= YES_LOAD => Verdict::Yes,
        x if x <= 1.0 => Verdict::Marginal,
        _ => Verdict::No,
    };
    let mut fixes = Vec::new();
    let mut useless = Vec::new();
    if verdict != Verdict::Yes {
        let switches = switches(survey, &setup);
        for (name, s) in &switches {
            if s.fits(survey) {
                fixes.push(name.clone());
            }
        }
        fixes.extend(sized(survey, &setup).into_iter().map(|(name, _)| name));
        if fixes.is_empty() {
            // One change is not enough: a switch and a sized change, else two sized ones.
            let mut starts = switches.clone();
            if let Some(half) = largest_half(survey, &setup) {
                starts.push(half);
            }
            for (name, s) in &starts {
                if let Some((more, _)) = sized(survey, s).into_iter().next() {
                    fixes.push(format!("{name} and {more}"));
                }
            }
        }
        // Obvious changes that change nothing.
        let helps = |s: &Setup| s.peak(survey) < 0.95 * limit.busiest;
        let (name, more) = another_gpu(survey, &setup);
        if !helps(&more) {
            useless.push(if machine.gpus.is_empty() {
                format!("To {name} would not help.")
            } else {
                "Another GPU would not help.".into()
            });
        }
        let mut more = setup.clone();
        more.machine.threads = 256;
        more.machine.cores = 256;
        if !helps(&more) {
            useless.push("More threads would not help.".into());
        }
    }
    Estimate {
        verdict,
        measured: machine.measured,
        threads: machine.threads,
        surveyed_s: survey.blocks as f64 * survey.block_s,
        total_s: survey.total_blocks as f64 * survey.block_s,
        loads,
        thread_parts,
        limit: limit.name,
        load: limit.busiest,
        memory: machine.memory.clone(),
        fixes,
        useless,
    }
}

/// Half the satellites or emitters, as a first step of a combination.
fn largest_half(survey: &Survey, setup: &Setup) -> Option<(String, Setup)> {
    let order = survey.dearest(setup, |_| true);
    let n = order.len().div_ceil(2);
    if n == order.len() {
        return None;
    }
    let mut s = setup.clone();
    for &l in &order[n..] {
        s.links[l] = false;
    }
    Some((
        format!("reduce the emitters from {} to {n}", order.len()),
        s,
    ))
}
