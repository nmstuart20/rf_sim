//! Whether a machine can render a scenario in real time (contracts §34).
//!
//! A survey ([`Survey`]) counts the work of every block of every link from the dry run's
//! work lists, in units that do not depend on the machine. A [`Profile`] holds what each unit
//! costs on one machine; `sim bench` measures it. [`estimate`] multiplies the two and gives
//! the load of every resource as a share of real time, the resource that limits the run,
//! and changes that would make it fit. Nothing here changes a sample, a device assignment
//! or a manifest.

pub mod calibrate;
mod model;
mod profile;
mod report;
pub(crate) mod work;

pub use model::{Estimate, Load, Machine, MachineGpu, Verdict, estimate};
pub use profile::{GpuRates, HostRates, PROFILE_SCHEMA, Profile, ProfileGpu};
pub use work::{BlockWork, LinkWork, RayWork};

use iqsim_receiver::ReceiverChannelState;

use crate::offline::RunError;
use crate::pipeline::Pipeline;
use crate::plan::{RunPlan, StreamPlan};

/// Most link entries a survey keeps; longer runs add neighbouring blocks together.
const MAX_ENTRIES: u64 = 1 << 17;

/// What the estimate needs to know about a stream besides its work lists.
#[derive(Clone, Debug, PartialEq)]
pub struct StreamFacts {
    /// Stream id.
    pub id: String,
    /// Render samples per second.
    pub rate_sps: f64,
    /// Whether it is a receiver channel (an antenna port otherwise).
    pub receiver: bool,
    /// Taps of the thermal-noise filter, or 0.
    pub noise_taps: u64,
    /// Whether the local oscillator turns every sample.
    pub lo: bool,
    /// Decimation factor and taps.
    pub decimation: Option<(u64, u64)>,
    /// Bytes per render sample delivered to sinks, over every attached sink.
    pub sink_bytes: f64,
    /// Bytes per render sample of output.
    pub output_bytes: f64,
}

impl StreamFacts {
    pub(crate) fn new(s: &StreamPlan, chain: Option<&ReceiverChannelState>) -> Self {
        let decimation = chain.and_then(|c| {
            let taps = c.decimation_taps()?.len() as u64;
            Some((
                u64::from(c.config().decimation.as_ref()?.factor.max(1)),
                taps,
            ))
        });
        let bytes = match s.format {
            iqsim_receiver::OutputFormat::Ci16 => 4.0,
            iqsim_receiver::OutputFormat::Cf32 => 8.0,
        };
        let output_bytes = bytes / decimation.map_or(1.0, |(m, _)| m as f64);
        Self {
            id: s.resolved.id.clone(),
            rate_sps: s.rate().num() as f64 / s.rate().den() as f64,
            receiver: chain.is_some(),
            noise_taps: chain
                .and_then(ReceiverChannelState::noise_taps)
                .map_or(0, |t| t.len() as u64),
            lo: chain.is_some_and(|c| c.config().lo.is_some()),
            decimation,
            sink_bytes: output_bytes * s.resolved.sinks.len() as f64,
            output_bytes,
        }
    }
}

/// The work of a scenario, counted from its work lists.
#[derive(Clone, Debug, PartialEq)]
pub struct Survey {
    /// The rendered streams.
    pub streams: Vec<StreamFacts>,
    /// Per link, the same for every stream: whether it is a navigation satellite, whose
    /// exact model costs more.
    pub satellites: Vec<bool>,
    /// Block length, seconds.
    pub block_s: f64,
    /// How long a block may wait before its release, seconds.
    pub buffer_s: f64,
    /// Blocks surveyed.
    pub blocks: u64,
    /// Blocks of the run.
    pub total_blocks: u64,
    /// Blocks added together in one entry of `work`.
    pub stride: u64,
    /// Per entry and stream, the work of each link.
    pub work: Vec<Vec<BlockWork>>,
    /// Which streams of the plan are rendered.
    rendered: Vec<bool>,
}

impl Survey {
    pub(crate) fn new(plan: &RunPlan, pipeline: &Pipeline<'_>, blocks: u64) -> Self {
        let facts = pipeline.stream_facts();
        let rendered = facts.iter().map(Option::is_some).collect();
        let streams: Vec<_> = facts.into_iter().flatten().collect();
        let satellites: Vec<bool> = plan
            .streams
            .iter()
            .map(|s| &s.scene.emitters)
            .max_by_key(|e| e.len())
            .into_iter()
            .flatten()
            .map(|e| e.satellite.is_some())
            .collect();
        let entries = blocks * streams.len().max(1) as u64 * satellites.len().max(1) as u64;
        Self {
            block_s: plan.resolved.block_ps as f64 / 1e12,
            buffer_s: pipeline.buffer_ps() as f64 / 1e12,
            blocks: 0,
            total_blocks: pipeline.block_count(),
            stride: entries.div_ceil(MAX_ENTRIES).max(1),
            work: Vec::new(),
            rendered,
            streams,
            satellites,
        }
    }

    /// Adds the next block: (stream of the plan, work), in stream order. Streams that no
    /// sink takes are not rendered in a run, and are left out.
    pub(crate) fn push(&mut self, streams: impl IntoIterator<Item = (usize, BlockWork)>) {
        let streams: Vec<BlockWork> = streams
            .into_iter()
            .filter(|(i, _)| self.rendered[*i])
            .map(|(_, work)| work)
            .collect();
        if self.blocks.is_multiple_of(self.stride) {
            self.work.push(streams);
        } else if let Some(last) = self.work.last_mut() {
            for (sum, add) in last.iter_mut().zip(&streams) {
                sum.resize(sum.len().max(add.len()), LinkWork::default());
                for (a, b) in sum.iter_mut().zip(add) {
                    a[0].add(&b[0]);
                    a[1].add(&b[1]);
                }
            }
        }
        self.blocks += 1;
    }
}

/// Surveys the start of a run: at most `limit` of wall-clock time, and at least one block.
pub fn survey_start(plan: &RunPlan, limit: std::time::Duration) -> Result<Survey, RunError> {
    let start = std::time::Instant::now();
    let mut pipeline = Pipeline::new(plan)?;
    let mut survey = Survey::new(plan, &pipeline, pipeline.block_count());
    while let Some(blocks) = pipeline.survey_step()? {
        survey.push(blocks.into_iter().map(|b| (b.stream, b.work)));
        if start.elapsed() >= limit {
            break;
        }
    }
    Ok(survey)
}

#[cfg(test)]
mod tests;
