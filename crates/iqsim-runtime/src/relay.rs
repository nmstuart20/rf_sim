//! Block-local bent pipes. Each shared source pulls only its predecessors,
//! in a graph checked for cycles before any source mutex can be acquired.
use crate::{
    plan::{Generator, ResolveError, ResolvedEmitter, ResolvedResponse, ResolvedScenario},
    scene::{
        ResponseCache, Scene, SceneBuilder, SceneEmitter, SharedSource, StaticTarget,
        StaticWaveform,
    },
};
use iqsim_core::{
    BlockSpec, ChannelTimebase, IdealClockMap, NoiseStream, SampleIndex, SampleRate, StreamId,
    StreamKind, TapKind, TapResponse, TruthTime,
    amplitude::{LOSSLESS_CULL_LSB, rms_volts},
};
use iqsim_render::{Backend, CpuBackend};
use iqsim_waveform::ContinuousSource;
use std::sync::Arc;

/// Onboard receiver and amplifier. Downlink carrier and peak power belong to the emitter.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct Config {
    /// Input names in the order used to build the receive scene.
    pub inputs: Vec<String>,
    /// Tuning in microhertz.
    pub center_uhz: i64,
    /// Receive filter, before the nonlinear stage.
    pub receive: ResolvedResponse,
    /// Voltage at which the output reaches its declared power.
    pub saturation_v: f64,
    /// Optional noise figure in dB.
    pub noise_figure_db: Option<f64>,
    /// AM/PM asymptote in radians.
    pub phase_rad: f64,
    /// Fixed native samples in a memoized uplink block.
    pub chunk: u64,
    /// Additional exclusive dependency for this receive stage, ps.
    pub lead_ps: i64,
}

impl Config {
    pub(crate) fn resolve(r: &iqsim_scenario::RelaySpec) -> Result<Self, ResolveError> {
        let rate = r.sample_rate.get();
        let hz = rate.num() as f64 / rate.den() as f64;
        let chunk = (rate.num() / rate.den() / 1000).clamp(1, 2048);
        let center_uhz = r.center_frequency.as_micro_hz();
        let bw = r.bandwidth.as_micro_hz();
        let receive = ResolvedResponse {
            passband_edge_uhz: bw / 2,
            stopband_edge_uhz: bw,
            stopband_atten_mdb: 80000,
            group_delay_ps: 0,
        };
        let filter = TapResponse::new(TapKind::VirtualReceiver, receive.spec(), rate, center_uhz)
            .map_err(error)?;
        let phi = iqsim_waveform::continuous::source_response(
            rate,
            crate::plan::native_response(rate, "relay")?.spec(),
        )
        .map_err(error)?;
        // Cover a whole aligned upstream block, receive and reconstruction
        // support, interpolation halo and both ends of the noise correlation.
        let ahead = (chunk + 12) as f64 / hz + 2. * filter.half_width_s() + phi.half_width_s();
        let lead_ps = iqsim_core::f64_to_i64_ties_even(libm::ceil(ahead * 1e12)).map_err(error)?;
        Ok(Self {
            inputs: r.inputs.iter().map(|n| n.as_str().to_owned()).collect(),
            center_uhz,
            receive,
            saturation_v: rms_volts(r.saturation_input.watts()),
            noise_figure_db: r.noise_figure.map(|g| g.db()),
            phase_rad: r.phase_shift.map_or(0., |a| a.radians()),
            chunk,
            lead_ps,
        })
    }
}

fn error(e: impl std::fmt::Display) -> ResolveError {
    ResolveError(format!("relay: {e}"))
}

pub(crate) fn config(e: &ResolvedEmitter) -> Option<&Config> {
    match e.source.as_ref()?.generator.as_ref()? {
        Generator::Relay(r) => Some(r),
        _ => None,
    }
}

/// Bind in topological order, so each edge captures the already bound upstream
/// source. A shared ancestor has one mutex and one bounded memo across all paths.
pub(crate) fn bind(
    r: &ResolvedScenario,
    channels: &[(usize, u16)],
    emitters: &mut [SceneEmitter],
) -> Result<(), ResolveError> {
    for &index in &r.relay_order {
        let e = &r.emitters[index];
        let cfg = config(e).ok_or_else(|| error("missing relay configuration"))?;
        let channel = |j| {
            channels
                .iter()
                .position(|p| *p == (j, 0))
                .ok_or_else(|| error("missing emitter channel"))
        };
        let i = channel(index)?;
        let mut inputs = Vec::new();
        for name in &cfg.inputs {
            let j = r
                .emitters
                .iter()
                .position(|e| &e.name == name)
                .ok_or_else(|| error("unknown input"))?;
            inputs.push(emitters[channel(j)?].clone());
        }
        let scene = Scene {
            receiver: emitters[i].trajectory.clone(),
            receiver_mount: emitters[i].mount.clone(),
            emitters: inputs,
        };
        let StaticWaveform::Continuous(src) = &mut emitters[i].waveform else {
            return Err(error("expected a continuous relay"));
        };
        let target = StaticTarget {
            kind: TapKind::VirtualReceiver,
            center_uhz: cfg.center_uhz,
            rate: src.rate,
            response: cfg.receive.spec(),
            full_scale_volts: cfg.saturation_v,
            cull_threshold_lsb: LOSSLESS_CULL_LSB,
        };
        let filter = TapResponse::new(target.kind, target.response, src.rate, target.center_uhz)
            .map_err(error)?;
        let taps = if let Some(db) = cfg.noise_figure_db {
            let hz = src.rate.num() as f64 / src.rate.den() as f64;
            let watts = iqsim_receiver::BOLTZMANN_J_PER_K
                * iqsim_receiver::REFERENCE_TEMPERATURE_K
                * libm::exp10(db / 10.)
                * hz;
            iqsim_receiver::chain::sampled_response(&filter, hz, rms_volts(watts)).map_err(error)?
        } else {
            vec![]
        };
        let node = Node {
            scene,
            target,
            chunk: cfg.chunk,
            phase: cfg.phase_rad,
            taps,
            noise: NoiseStream::new(
                r.seed,
                e.entity_id,
                StreamId::new(StreamKind::RelayNoise, 0),
            ),
            prop: r.propagation.clone(),
            atmosphere: r.atmosphere.as_ref().map(|a| Arc::clone(&a.model)),
            terrain: r.ground.terrain().cloned(),
            cache: Arc::default(),
            blocks: Default::default(),
        };
        let clock = clock(src.rate);
        node.builder(&clock).map_err(error)?;
        src.source = SharedSource::new(node);
    }
    Ok(())
}

fn clock(rate: SampleRate) -> IdealClockMap {
    IdealClockMap::new(ChannelTimebase::new(TruthTime::EPOCH, rate))
}

struct Node {
    scene: Scene,
    target: StaticTarget,
    chunk: u64,
    phase: f64,
    noise: NoiseStream,
    taps: Vec<f32>,
    prop: Option<crate::propagation::ResolvedPropagation>,
    atmosphere: Option<Arc<iqsim_geo::atmosphere::delay::AtmosphereModel>>,
    terrain: Option<Arc<iqsim_terrain::Terrain>>,
    cache: Arc<ResponseCache>,
    blocks: std::collections::VecDeque<(u64, Vec<[f64; 2]>)>,
}

// Input is in units of the physical saturation voltage. The output
// magnitude 2r/(1+r²) is bounded by one, including at the origin.
fn saleh([i, q]: [f64; 2], phase: f64) -> [f64; 2] {
    let power = i * i + q * q;
    let gain = 2. / (1. + power);
    let (s, c) = libm::sincos(phase * power / (1. + power));
    [(i * c - q * s) * gain, (i * s + q * c) * gain]
}

impl Node {
    fn builder<'a>(
        &self,
        clock: &'a IdealClockMap,
    ) -> Result<SceneBuilder<'a>, crate::scene::SceneError> {
        let mut b = SceneBuilder::cached(
            self.scene.clone(),
            &self.target,
            clock,
            BlockSpec::new(self.chunk)?,
            self.cache.clone(),
        )?;
        if let Some(p) = &self.prop {
            b = b.with_propagation(p.clone(), self.terrain.clone())?;
        }
        if let Some(a) = &self.atmosphere {
            b = b.with_atmosphere(Arc::clone(a));
        }
        Ok(b)
    }

    fn render(&self, b: u64) -> Result<Vec<[f64; 2]>, String> {
        let clock = clock(self.target.rate);
        let builder = self.builder(&clock).map_err(|e| e.to_string())?;
        let work = builder.build_block(b).map_err(|e| e.to_string())?;
        self.cache.trim_relay_kernels(8 * self.scene.emitters.len());
        let mut sums = vec![0; self.chunk as usize * 2];
        CpuBackend::new(1)
            .render(&work, &mut sums)
            .map_err(|e| e.to_string())?;
        let lsb = builder.scale().lsb_volts();
        let first = b.checked_mul(self.chunk).ok_or("relay sample overflow")?;
        let mut white = Vec::new();
        if !self.taps.is_empty() {
            for n in 0..self.chunk + self.taps.len() as u64 - 1 {
                white.push(self.noise.sample(SampleIndex::new(
                    first.checked_add(n).ok_or("relay noise overflow")?,
                )));
            }
        }
        let mut result = Vec::with_capacity(self.chunk as usize);
        for (n, pair) in sums.as_chunks::<2>().0.iter().enumerate() {
            let mut i = pair[0] as f64 * lsb;
            let mut q = pair[1] as f64 * lsb;
            for (k, &tap) in self.taps.iter().enumerate() {
                let (a, b) = white[n + k];
                i += f64::from(tap) * f64::from(a);
                q += f64::from(tap) * f64::from(b);
            }
            let v = self.target.full_scale_volts;
            result.push(saleh([i / v, q / v], self.phase));
        }
        Ok(result)
    }
}

impl ContinuousSource for Node {
    fn len(&self) -> u64 {
        u64::MAX
    }
    fn fill(&mut self, mut first: u64, mut out: &mut [[f64; 2]]) -> Result<(), String> {
        while !out.is_empty() {
            let b = first / self.chunk;
            let offset = (first % self.chunk) as usize;
            let block = if let Some((_, samples)) = self.blocks.iter().find(|(key, _)| *key == b) {
                samples
            } else {
                let samples = self.render(b)?;
                if self.blocks.len() == 8 {
                    self.blocks.pop_front();
                }
                self.blocks.push_back((b, samples));
                &self.blocks.back().unwrap().1
            };
            let len = out.len().min(block.len() - offset);
            out[..len].copy_from_slice(&block[offset..offset + len]);
            first = first
                .checked_add(len as u64)
                .ok_or("relay source overflow")?;
            out = &mut out[len..];
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn saturation_phase_and_bound() {
        assert_eq!(saleh([0., 0.], 1.), [0., 0.]);
        let [i, q] = saleh([1., 0.], std::f64::consts::PI);
        assert!(i.abs() < 1e-15 && (q - 1.).abs() < 1e-15);
        for k in 0..1000 {
            let [i, q] = saleh([f64::from(k) / 100., 0.5], 1.2);
            assert!(i * i + q * q <= 1. + 1e-15);
        }
    }
}
