//! The truth log of atmospheric delays (contracts §32.6): for every stream, emitter and
//! ray, the delay parts at the entity-state rate. Privileged: nothing here reaches a
//! consumer-visible file.

use iqsim_core::{AcqInstant, ClockMap, SampleIndex, TruthTime};
use iqsim_geo::GeoError;
use iqsim_geo::atmosphere::delay::{AtmosphereModel, Excess};
use serde::Serialize;

use crate::geometry::{
    LinkPaths, PathGeometry, PathSolution, Propagation, direct_elevation, direct_excess,
    reflected_elevation, reflected_excess,
};
use crate::offline::RunError;
use crate::pipeline::PipelineResult;
use crate::plan::{RunPlan, StreamPlan};
use crate::scene::{SceneBuilder, SceneError};

/// The delays of one ray at one receive instant.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct RayDelays {
    /// Light time of the ray's geometry, seconds.
    pub geometric_delay_s: f64,
    /// Tropospheric delay, seconds, the same for the envelope and the carrier.
    pub troposphere_delay_s: f64,
    /// Ionospheric group delay, seconds. The carrier phase advances by as much.
    pub ionosphere_group_delay_s: f64,
    /// Slant electron content, TECU.
    pub slant_tec_tecu: f64,
    /// Elevation of the direct ray at its lower end, or of the reflected ray's leg to
    /// the higher end at the bounce, radians above the ellipsoid's horizon.
    pub elevation_rad: f64,
}

impl RayDelays {
    fn new(tau_s: f64, excess: &Excess, elevation_rad: f64) -> Self {
        Self {
            geometric_delay_s: tau_s,
            troposphere_delay_s: excess.troposphere_s,
            ionosphere_group_delay_s: excess.ionosphere_s,
            slant_tec_tecu: excess.slant_tec,
            elevation_rad,
        }
    }

    /// Of a direct light-time solution.
    pub(crate) fn direct(
        model: &AtmosphereModel,
        lt: &iqsim_geo::light_time::LightTime,
        carrier_hz: f64,
    ) -> Result<Self, GeoError> {
        Ok(Self::new(
            lt.tau_s,
            &direct_excess(model, &lt.tx, &lt.rx, carrier_hz)?,
            direct_elevation(&lt.tx, &lt.rx)?,
        ))
    }

    /// Of a reflected solution (`None` for a direct one).
    pub(crate) fn reflected(
        model: &AtmosphereModel,
        s: &PathSolution,
        carrier_hz: f64,
    ) -> Result<Option<Self>, GeoError> {
        let crate::geometry::Interaction::Reflected { bounce, path } = &s.interaction else {
            return Ok(None);
        };
        let excess = reflected_excess(model, &s.tx, &s.rx, *bounce, path, carrier_hz)?;
        let elevation = reflected_elevation(&s.tx, &s.rx, *bounce, path)?;
        Ok(Some(Self::new(s.tau_s, &excess, elevation)))
    }
}

/// One row of the log.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct PathDelay {
    /// Receive instant, picoseconds of truth time.
    pub time_ps: i64,
    /// Stream id.
    pub stream: String,
    /// Emitter channel, as in the truth record's links.
    pub emitter: String,
    /// `direct` or `reflected`.
    pub ray: &'static str,
    /// The delay parts.
    #[serde(flatten)]
    pub delays: RayDelays,
}

/// Every row of a run with an atmosphere, by stream, emitter, time and ray. Rows cover
/// the multiples of the truth-state interval inside each stream. An instant where a
/// trajectory is undefined has no row. The carrier follows live retunes, by the
/// geometric emission instant. Emitters added live have no rows, as in `links`.
pub(crate) fn path_delays(
    plan: &RunPlan,
    run: &PipelineResult,
) -> Result<Vec<PathDelay>, RunError> {
    let mut out = Vec::new();
    let Some(atmosphere) = &plan.resolved.atmosphere else {
        return Ok(out);
    };
    for s in &plan.streams {
        for i in 0..s.scene.emitters.len() {
            let name = &plan.resolved.emitters[plan.channels[i].0].name;
            let retunes = run.retunes.get(name).map_or(&[][..], Vec::as_slice);
            link_delays(plan, s, i, (&atmosphere.model, retunes), &mut out)?;
        }
    }
    Ok(out)
}

fn link_delays(
    plan: &RunPlan,
    s: &StreamPlan,
    i: usize,
    (model, retunes): (&AtmosphereModel, &[(i64, i64)]),
    out: &mut Vec<PathDelay>,
) -> Result<(), RunError> {
    let interval = plan.resolved.truth_state_interval_ps.max(1);
    let blocks = iqsim_core::BlockSpec::new(s.resolved.block_len).map_err(SceneError::Time)?;
    let builder = SceneBuilder::new(s.scene.clone(), &s.target, &s.clock, blocks)?;
    let geometry: &PathGeometry = builder.path_geometry(i).expect("a scene emitter");
    let carrier_hz = |emitted: AcqInstant| {
        let k = retunes.partition_point(|&(from, _)| from <= emitted.ps().as_ps());
        let uhz = k
            .checked_sub(1)
            .map_or(s.scene.emitters[i].carrier_uhz, |k| retunes[k].1);
        uhz as f64 * 1e-6
    };
    let mut rays = plan.resolved.propagation.as_ref().map(|settings| {
        builder.held_paths(
            i,
            Propagation {
                settings,
                terrain: plan.resolved.ground.terrain().map(std::sync::Arc::as_ref),
            },
        )
    });
    // The stream's own span: its sampling clock may start before or after truth zero.
    let start = s
        .clock
        .instant(SampleIndex::ZERO)
        .map_err(SceneError::Time)?;
    let start = start.ps().as_ps() + i64::from(start.frac() > 0);
    let mut t = (start.div_euclid(interval) + i64::from(start.rem_euclid(interval) > 0))
        .saturating_mul(interval);
    loop {
        let at = AcqInstant::from_truth_time(TruthTime::from_ps(t));
        let sample = s.clock.index_at_or_after(at).map_err(SceneError::Time)?;
        if sample.get() >= s.resolved.sample_count {
            break;
        }
        let mut push = |ray, delays| {
            out.push(PathDelay {
                time_ps: t,
                stream: s.resolved.id.clone(),
                emitter: plan.channel_name(i),
                ray,
                delays,
            });
        };
        let satellite = s.scene.emitters[i].satellite.as_ref();
        match geometry.at(at) {
            // A satellite behind the Earth has no ray to delay.
            Ok(_)
                if !crate::geometry::visible_at(satellite, geometry, at)
                    .map_err(|e| RunError::Io(e.to_string()))? => {}
            Ok(lt) => {
                push(
                    "direct",
                    RayDelays::direct(model, &lt, carrier_hz(lt.tx.instant))
                        .map_err(SceneError::Geo)?,
                );
                if let Some(rays) = &mut rays {
                    let paths: LinkPaths<PathSolution> = rays.at(sample, at)?;
                    if let Some(r) = &paths.reflected
                        && let Some(d) = RayDelays::reflected(model, r, carrier_hz(r.tx.instant))
                            .map_err(SceneError::Geo)?
                    {
                        push("reflected", d);
                    }
                }
            }
            Err(GeoError::OutsideSpan { .. }) => {}
            Err(e) => return Err(SceneError::Geo(e).into()),
        }
        t = match t.checked_add(interval) {
            Some(n) => n,
            None => break,
        };
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    const LEO: &str = include_str!("../../../examples/atmosphere_leo.toml");

    fn rows(text: &str, retunes: &[(i64, i64)]) -> Vec<PathDelay> {
        let base = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples");
        let plan =
            RunPlan::new(crate::resolve(&iqsim_scenario::parse(text).unwrap(), &base).unwrap())
                .unwrap();
        let mut run = crate::Pipeline::new(&plan).unwrap().finish();
        run.retunes.insert("downlink".into(), retunes.to_vec());
        path_delays(&plan, &run).unwrap()
    }

    /// The ionospheric delay follows the carrier that was on the air.
    #[test]
    fn a_live_retune_changes_the_logged_delay() {
        const MS: i64 = 1_000_000_000;
        let text = LEO.replace(
            "[atmosphere]",
            "[truth]\nstate_interval = \"1 ms\"\n[atmosphere]",
        );
        let before = rows(&text, &[]);
        let after = rows(&text, &[(5 * MS, 400_000_000_000_000)]);
        assert_eq!(before.len(), 10);
        let mut changed = 0;
        for (b, a) in before.iter().zip(&after) {
            let ratio = a.delays.ionosphere_group_delay_s / b.delays.ionosphere_group_delay_s;
            // Emitted one light time before it arrives.
            let emitted = b.time_ps - (b.delays.geometric_delay_s * 1e12) as i64;
            let want = if emitted >= 5 * MS {
                1575.42 * 1575.42 / 160_000.0
            } else {
                1.0
            };
            changed += usize::from(want != 1.0);
            assert!(
                (ratio / want - 1.0).abs() < 1e-12,
                "{ratio} at {}",
                b.time_ps
            );
            assert_eq!(a.delays.troposphere_delay_s, b.delays.troposphere_delay_s);
        }
        assert!((1..9).contains(&changed), "{changed}");
    }

    /// Rows cover the stream's own span when its sampling clock is offset.
    #[test]
    fn rows_follow_an_offset_sampling_clock() {
        const MS: i64 = 1_000_000_000;
        let text = LEO
            .replace(
                "[atmosphere]",
                "[truth]\nstate_interval = \"4 ms\"\n[atmosphere]",
            )
            .replace(
                "mount = \"origin\"\n\n[[receivers.channels]]",
                "mount = \"origin\"\nclock = { offset = \"5 ms\" }\n\n[[receivers.channels]]",
            );
        let times: Vec<_> = rows(&text, &[]).iter().map(|r| r.time_ps / MS).collect();
        assert_eq!(times, [8, 12]);
    }
}
