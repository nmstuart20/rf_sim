//! Atmospheric excess delay of a solved path (contracts §32.1).
//!
//! The light time stays geometric. It gives the emission instant of the transmitter's
//! trajectory, attitude and gain. The waveform is late by the excess group delay as
//! well, so the emission instant that operator epochs and waveform coordinates use is
//! earlier by that amount ([`PathModel::waveform_instant`]).

use iqsim_core::AcqInstant;
use iqsim_geo::atmosphere::delay::{AtmosphereModel, Excess, elevation_from, elevation_rad};
use iqsim_geo::atmosphere::troposphere::RayEnd;
use iqsim_geo::light_time::{LightTime, PathEnd, instant_offset};
use iqsim_geo::{EarthOrientation, Ecef, GeoError, Vec3};
use iqsim_terrain::SpecularPath;

use super::paths::{Interaction, PathSolution, bounce_frame, rotations};
use super::{FitError, PathModel, inverse_emit_cut};

/// Allowance (ps) for the troposphere's part of the window margin, and for the
/// receiver's motion during the excess delay (contracts §32.5). Two horizon legs take
/// 0.6 µs.
pub const EXCESS_SPREAD_PS: i64 = 2_000_000;

/// How early or late, relative to the direct ray between `tx` and `rx`, the atmosphere
/// can move another path or another part of the same emission, picoseconds: a bound
/// that does not depend on the air the direct ray crosses. Zero when the model cannot
/// delay any path between these ends.
pub(crate) fn excess_spread_ps(
    model: &AtmosphereModel,
    tx: &PathEnd,
    rx: &PathEnd,
    carrier_hz: f64,
) -> Result<i64, GeoError> {
    let ionosphere = if model.reaches_ionosphere(tx.state.position, rx.state.position)? {
        libm::ceil(1e12 * model.max_ionosphere_s(carrier_hz)) as i64
    } else {
        0
    };
    Ok(if model.troposphere.is_none() && ionosphere == 0 {
        0
    } else {
        EXCESS_SPREAD_PS.saturating_add(ionosphere)
    })
}

/// The excess of the straight ray of a light-time solution, in the Earth-fixed frame at
/// reception.
pub fn direct_excess(
    model: &AtmosphereModel,
    tx: &PathEnd,
    rx: &PathEnd,
    carrier_hz: f64,
) -> Result<Excess, GeoError> {
    let (a, b) = direct_ends(tx, rx);
    model.excess(a, b, carrier_hz, rx.instant)
}

/// Both ends of a direct ray in the Earth-fixed frame at reception.
pub(super) fn direct_ends(tx: &PathEnd, rx: &PathEnd) -> (RayEnd, RayEnd) {
    let turn = AcqInstant::from_q64_64(rx.instant.to_q64_64() - tx.instant.to_q64_64());
    let rotation = EarthOrientation::at(turn);
    (
        RayEnd {
            position: Ecef::from_vec(rotation.vector_to_ecef(tx.state.position.vec())),
            velocity: rotation.vector_to_ecef(tx.state.velocity),
        },
        RayEnd {
            position: rx.state.position,
            velocity: rx.state.velocity,
        },
    )
}

/// Elevation (rad) of a direct ray at its lower end.
pub(crate) fn direct_elevation(tx: &PathEnd, rx: &PathEnd) -> Result<f64, GeoError> {
    let (a, b) = direct_ends(tx, rx);
    elevation_rad(a.position, b.position)
}

/// Elevation (rad) of the transmitter above the receiver's horizontal plane, whichever
/// end is higher.
pub(crate) fn receiver_elevation(tx: &PathEnd, rx: &PathEnd) -> Result<f64, GeoError> {
    let (a, b) = direct_ends(tx, rx);
    elevation_from(b.position, a.position)
}

/// Elevation (rad) at the bounce of a reflected path's leg to its higher end.
pub(crate) fn reflected_elevation(
    tx: &PathEnd,
    rx: &PathEnd,
    bounce: AcqInstant,
    path: &SpecularPath,
) -> Result<f64, GeoError> {
    let (a, b) = bounce_frame(*tx, *rx, bounce);
    let higher = if a.to_geodetic()?.h_m >= b.to_geodetic()?.h_m {
        a
    } else {
        b
    };
    elevation_rad(path.point, higher)
}

/// The excess of both legs of a reflected path, in the bounce-time frame. The bounce
/// point's velocity is the ends' tangential velocity weighted by the leg lengths. It
/// enters only the rates, and so only the choice of filter offset.
pub fn reflected_excess(
    model: &AtmosphereModel,
    tx: &PathEnd,
    rx: &PathEnd,
    bounce: AcqInstant,
    path: &SpecularPath,
    carrier_hz: f64,
) -> Result<Excess, GeoError> {
    let (left, right) = rotations(*tx, *rx, bounce);
    let (tx_position, rx_position) = bounce_frame(*tx, *rx, bounce);
    let a = RayEnd {
        position: tx_position,
        velocity: left.vector_to_ecef(tx.state.velocity),
    };
    let b = RayEnd {
        position: rx_position,
        velocity: right.vector_to_eci(rx.state.velocity),
    };
    let weight = path.tx_leg_m / path.length_m();
    let mean = a.velocity * (1.0 - weight) + b.velocity * weight;
    let normal: Vec3 = path.normal;
    let point = RayEnd {
        position: path.point,
        velocity: mean - normal * mean.dot(normal),
    };
    let first = model.excess(a, point, carrier_hz, rx.instant)?;
    let second = model.excess(point, b, carrier_hz, rx.instant)?;
    Ok(first.plus_leg(&second))
}

impl PathModel<'_> {
    /// The atmosphere's excess on a direct light-time solution (zero without one).
    pub(crate) fn excess(&self, lt: &LightTime) -> Result<Excess, GeoError> {
        match self.atmosphere {
            None => Ok(Excess::default()),
            Some(m) => direct_excess(m, &lt.tx, &lt.rx, self.carrier_hz()),
        }
    }

    /// [`Self::excess`] without the rates, which only the carrier's Doppler needs.
    fn delay_only(&self, lt: &LightTime) -> Result<Excess, GeoError> {
        let Some(m) = self.atmosphere else {
            return Ok(Excess::default());
        };
        let (a, b) = direct_ends(&lt.tx, &lt.rx);
        m.excess_without_rates(a, b, self.carrier_hz(), lt.rx.instant)
    }

    /// The atmosphere's excess on a solved direct or reflected ray.
    pub(crate) fn solution_excess(&self, s: &PathSolution) -> Result<Excess, GeoError> {
        let Some(m) = self.atmosphere else {
            return Ok(Excess::default());
        };
        match &s.interaction {
            Interaction::Direct { .. } => direct_excess(m, &s.tx, &s.rx, self.carrier_hz()),
            Interaction::Reflected { bounce, path } => {
                reflected_excess(m, &s.tx, &s.rx, *bounce, path, self.carrier_hz())
            }
        }
    }

    /// When the waveform arriving with geometric emission instant `tx` was emitted:
    /// earlier than `tx` by the excess group delay.
    fn retarded(tx: AcqInstant, excess: &Excess) -> Result<AcqInstant, FitError> {
        let group = excess.group_s();
        Ok(if group == 0.0 {
            tx
        } else {
            instant_offset(tx, -group)?
        })
    }

    /// The waveform's emission instant on the direct ray of `lt`.
    pub(crate) fn waveform_instant(&self, lt: &LightTime) -> Result<AcqInstant, FitError> {
        Self::retarded(lt.tx.instant, &self.delay_only(lt)?)
    }

    /// The waveform's emission instant on a solved ray.
    pub(crate) fn solution_waveform_instant(
        &self,
        s: &PathSolution,
    ) -> Result<AcqInstant, FitError> {
        Self::retarded(s.tx.instant, &self.solution_excess(s)?)
    }

    /// [`Self::waveform_instant`] and the atmosphere's branch.
    pub(super) fn emitted(&self, lt: &LightTime) -> Result<Emitted, FitError> {
        let excess = self.delay_only(lt)?;
        Ok((Self::retarded(lt.tx.instant, &excess)?, excess.branch))
    }

    /// [`Self::solution_waveform_instant`] and the atmosphere's branch.
    pub(super) fn solution_emitted(&self, s: &PathSolution) -> Result<Emitted, FitError> {
        let excess = self.solution_excess(s)?;
        Ok((Self::retarded(s.tx.instant, &excess)?, excess.branch))
    }

    /// Margin, ps, by which the waveform clock can step at a branch change.
    pub(super) fn branch_step_ps(&self) -> i64 {
        let bound = self
            .atmosphere
            .map_or(0.0, |m| m.max_ionosphere_s(self.carrier_hz()));
        libm::ceil(1e12 * bound) as i64
    }
}

/// A sample's waveform emission instant and [`Excess::branch`].
pub(super) type Emitted = (AcqInstant, [u64; 2]);

/// Block-local samples in `first..end` at which the waveform clock reaches emission
/// boundary `e`. The clock is monotone within one atmosphere branch but can step back
/// where the branch changes, and then cross `e` again. Each stretch between branch
/// changes is mapped on its own ([`inverse_emit_cut`]), and a step over `e` is a cut.
/// Branch changes are found as the fit finds them, so every one is also a split.
/// `step_ps` bounds the clock's step.
pub(super) fn emission_cuts(
    (first, end): (u64, u64),
    (a, b): (Emitted, Emitted),
    e: AcqInstant,
    step_ps: i64,
    emitted: &dyn Fn(u64) -> Result<Emitted, FitError>,
) -> Result<Vec<u64>, FitError> {
    if a.1 == b.1 {
        let cut = inverse_emit_cut((first, end), (a.0, b.0), e, |j| Ok(emitted(j)?.0))?;
        return Ok(cut.into_iter().collect());
    }
    // Most boundaries are far from the block.
    let step = step_ps.saturating_add(1);
    let (low, high) = (a.0.min(b.0).ps().as_ps(), a.0.max(b.0).ps().as_ps());
    let at = e.ps().as_ps();
    if at < low.saturating_sub(step) || at > high.saturating_add(step) {
        return Ok(Vec::new());
    }
    let (mut lo, mut hi) = (first, end - 1);
    while hi - lo > 1 {
        let mid = lo + (hi - lo) / 2;
        if emitted(mid)?.1 == a.1 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let (left, right) = (emitted(lo)?, emitted(hi)?);
    let mut cuts = emission_cuts((first, hi), (a, left), e, step_ps, emitted)?;
    if left.0 < e && e <= right.0 {
        cuts.push(hi);
    }
    cuts.extend(emission_cuts((hi, end), (right, b), e, step_ps, emitted)?);
    Ok(cuts)
}

#[cfg(test)]
mod tests {
    use super::*;
    use iqsim_core::TruthTime;
    use iqsim_geo::Geoid;
    use iqsim_geo::atmosphere::ionosphere::{Ionosphere, Klobuchar};
    use iqsim_geo::atmosphere::troposphere::Troposphere;
    use iqsim_geo::{Quat, Static};

    fn at(ps: i64) -> AcqInstant {
        AcqInstant::from_truth_time(TruthTime::from_ps(ps))
    }

    /// Epochs chosen at segment starts, as the scene does, must be right at every
    /// sample, also when the waveform clock steps back over a boundary.
    #[test]
    fn epoch_cuts_follow_a_clock_that_steps_back() {
        const LEN: u64 = 1000;
        // 1000 ps per sample. The clock steps at samples 300 and 700.
        for (first, second) in [(-50_000, 20_000), (30_000, -90_000), (-7_500, -7_500)] {
            let branch = |j: u64| u64::from(j >= 300) + u64::from(j >= 700);
            let clock = |j: u64| {
                let step = [0, first, first + second][branch(j) as usize];
                j as i64 * 1000 + step
            };
            let emitted = |j: u64| Ok((at(clock(j)), [branch(j), 0]));
            let ends = (emitted(0).unwrap(), emitted(LEN - 1).unwrap());
            for e in (-120_000..1_100_000).step_by(1700) {
                let cuts = emission_cuts((0, LEN), ends, at(e), 100_000, &emitted).unwrap();
                let mut starts = vec![0, 300, 700];
                starts.extend(&cuts);
                starts.sort_unstable();
                for j in 0..LEN {
                    let start = starts[starts.partition_point(|s| *s <= j) - 1];
                    assert_eq!(clock(start) >= e, clock(j) >= e, "{first} {e} sample {j}");
                }
            }
        }
    }

    /// The windows' allowance must not follow the air that the direct ray happens to
    /// cross, and a model that cannot delay a path must not widen them.
    #[test]
    fn the_spread_bounds_every_ray_and_vanishes_below_the_shell() {
        let model = |troposphere, ionosphere| AtmosphereModel {
            troposphere,
            ionosphere,
            geoid: Geoid::Zero,
            epoch_unix_s: 1_767_225_600,
            epoch_nanos: 0,
            gps_utc_s: 18,
        };
        let klobuchar = Ionosphere::Klobuchar(Klobuchar {
            alpha: [3e-8, 0.0, 0.0, 0.0],
            beta: [9e4, 0.0, 0.0, 0.0],
        });
        let link = |x: f64, t| {
            let fixed = |x| -> std::sync::Arc<dyn iqsim_geo::Trajectory> {
                std::sync::Arc::new(Static::from_ecef(Ecef::new(x, 0.0, 0.0), Quat::IDENTITY))
            };
            let path = crate::geometry::PathGeometry {
                tx: fixed(x),
                rx: fixed(6_378_137.0),
            };
            path.at(at(t)).unwrap()
        };
        let iono = model(None, Some(klobuchar));
        let spread = |m: &AtmosphereModel, x: f64, t: i64, hz: f64| {
            let lt = link(x, t);
            excess_spread_ps(m, &lt.tx, &lt.rx, hz).unwrap()
        };
        let hour = 3_600_000_000_000_000;
        let (night, day) = (2 * hour, 14 * hour);
        let excess = |t| {
            let lt = link(7_300_000.0, t);
            direct_excess(&iono, &lt.tx, &lt.rx, 150e6)
                .unwrap()
                .ionosphere_s
        };
        // At night the direct ray's own delay says nothing about the day side.
        assert!(excess(day) > 5.0 * excess(night));
        let allowed = spread(&iono, 7_300_000.0, night, 150e6);
        assert_eq!(allowed, spread(&iono, 7_300_000.0, day, 150e6));
        assert!(allowed as f64 * 1e-12 > 2.0 * excess(day));
        assert_eq!(spread(&iono, 6_390_000.0, day, 150e6), 0);
        assert_eq!(spread(&model(None, None), 7_300_000.0, day, 150e6), 0);
        let both = model(Troposphere::reference(0.0).ok(), None);
        assert_eq!(spread(&both, 6_390_000.0, day, 150e6), EXCESS_SPREAD_PS);
    }
}
