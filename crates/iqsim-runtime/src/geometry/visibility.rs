//! Which navigation satellites a receiver sees (contracts §33.5).
//!
//! The state is decided at each whole second of true receive time and holds until the
//! next, so it does not depend on how the run is cut into blocks. A satellite is
//! received while the straight line to it misses the Earth ellipsoid and, with a mask,
//! while its elevation is at least the mask. Terrain has no part in it.

use iqsim_core::{AcqInstant, ClockMap, SampleIndex, TruthTime};
use iqsim_geo::{Ecef, Vec3, geodetic};

use super::excess::direct_ends;
use super::{FitError, PathGeometry, PathModel, SplitReason, receiver_elevation, track};
use crate::gnss::Satellite;

/// Visibility update interval, ps.
pub(crate) const VISIBILITY_STEP_PS: i64 = 1_000_000_000_000;

/// Whether the straight line between two Earth-fixed points misses the ellipsoid. An end
/// below the ellipsoid (a receiver at a place where the sea lies lower) does not block
/// its own sky.
fn clear(tx: Ecef, rx: Ecef) -> bool {
    // Scale z so that the ellipsoid becomes a sphere.
    let k = geodetic::WGS84_A_M / geodetic::wgs84_b_m();
    let sphere = |p: Ecef| Vec3::new(p.x, p.y, p.z * k);
    let (a, b) = (sphere(rx), sphere(tx));
    let ray = b - a;
    let s = -a.dot(ray) / ray.dot(ray);
    if !(s > 0.0 && s < 1.0) {
        return true;
    }
    (a + ray * s).norm() >= geodetic::WGS84_A_M.min(a.norm()).min(b.norm())
}

/// Whether `geometry`'s receiver sees the satellite in the second that starts at
/// `second`.
pub(crate) fn visible(
    satellite: &Satellite,
    geometry: &PathGeometry,
    second: i64,
) -> Result<bool, FitError> {
    let span = geometry.rx.span();
    let t = TruthTime::from_ps(second.saturating_mul(VISIBILITY_STEP_PS))
        .max(span.start.unwrap_or(TruthTime::MIN))
        .min(span.end.unwrap_or(TruthTime::MAX));
    let lt = geometry.at(AcqInstant::from_truth_time(t))?;
    let (tx, rx) = direct_ends(&lt.tx, &lt.rx);
    Ok(clear(tx.position, rx.position)
        && match satellite.elevation_mask_rad {
            None => true,
            Some(mask) => receiver_elevation(&lt.tx, &lt.rx)? >= mask,
        })
}

/// [`visible`] in the second that holds the receive instant `t`; always for a
/// transmitter without a visibility rule.
pub(crate) fn visible_at(
    satellite: Option<&Satellite>,
    geometry: &PathGeometry,
    t: AcqInstant,
) -> Result<bool, FitError> {
    satellite.map_or(Ok(true), |s| {
        visible(s, geometry, t.ps().as_ps().div_euclid(VISIBILITY_STEP_PS))
    })
}

/// The block-local ranges in which the receiver sees the transmitter, or `None` for a
/// transmitter without a visibility rule.
pub(super) fn visible_ranges(
    model: &PathModel<'_>,
    clock: &dyn ClockMap,
    n0: SampleIndex,
    len: u64,
    (first, last): (AcqInstant, AcqInstant),
) -> Result<Option<Vec<(u64, u64)>>, FitError> {
    let Some(satellite) = model.satellite else {
        return Ok(None);
    };
    let second = |t: AcqInstant| t.ps().as_ps().div_euclid(VISIBILITY_STEP_PS);
    let mut out: Vec<(u64, u64)> = Vec::new();
    let mut start = 0;
    for s in second(first)..=second(last) {
        let end = if s == second(last) {
            len
        } else {
            let next = TruthTime::from_ps((s + 1) * VISIBILITY_STEP_PS);
            track::first_at_or_after(model, clock, AcqInstant::from_truth_time(next))?
                .saturating_sub(n0.get())
                .min(len)
        };
        if start < end && visible(satellite, model.geometry, s)? {
            match out.last_mut() {
                Some(r) if r.1 == start => r.1 = end,
                _ => out.push((start, end)),
            }
        }
        start = end;
    }
    Ok(Some(out))
}

/// `ranges` limited to the visible ones. Adds a cut at every change of visibility inside
/// them and drops the cuts of samples that are not fitted.
pub(super) fn limit(
    ranges: &mut Vec<(u64, u64)>,
    visible: Option<&[(u64, u64)]>,
    cuts: &mut Vec<(u64, SplitReason)>,
) {
    let Some(visible) = visible else {
        return;
    };
    let whole = std::mem::take(ranges);
    for &(a, b) in &whole {
        for &(c, d) in visible {
            let (lo, hi) = (a.max(c), b.min(d));
            if lo < hi {
                ranges.push((lo, hi));
                cuts.extend((lo > a).then_some((lo, SplitReason::Visibility)));
                cuts.extend((hi < b).then_some((hi, SplitReason::Visibility)));
            }
        }
    }
    cuts.retain(|c| ranges.iter().any(|r| r.0 <= c.0 && c.0 <= r.1));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_ellipsoid_hides_what_is_behind_it() {
        let (a, b) = (geodetic::WGS84_A_M, geodetic::wgs84_b_m());
        let far = 2.66e7;
        // Receivers on the equator and at the pole, on the horizon plane.
        assert!(clear(Ecef::new(a, far, 0.0), Ecef::new(a, 0.0, 0.0)));
        assert!(clear(Ecef::new(far, 0.0, b), Ecef::new(0.0, 0.0, b)));
        assert!(!clear(Ecef::new(a - 1e4, far, 0.0), Ecef::new(a, 0.0, 0.0)));
        assert!(!clear(Ecef::new(far, 0.0, b - 1e4), Ecef::new(0.0, 0.0, b)));
        // The polar radius is shorter: a line that an equatorial sphere would block.
        let z = 0.5 * (a + b);
        assert!(clear(Ecef::new(far, 0.0, z), Ecef::new(-far, 0.0, z)));
        assert!(!clear(Ecef::new(far, z, 0.0), Ecef::new(-far, z, 0.0)));
        // 400 km up, 10 degrees below the horizontal is still open sky.
        let r = a + 4e5;
        let below = Ecef::new(r - far * 0.17, far, 0.0);
        assert!(clear(below, Ecef::new(r, 0.0, 0.0)));
        // A receiver 50 m below the ellipsoid keeps its sky and loses its ground.
        let low = Ecef::new(a - 50.0, 0.0, 0.0);
        assert!(clear(Ecef::new(far, 1e6, 0.0), low));
        assert!(!clear(Ecef::new(-far, 1e6, 0.0), low));
    }

    #[test]
    fn ranges_and_cuts_follow_visibility() {
        let mut cuts = vec![
            (5, SplitReason::TransmitterKnot),
            (25, SplitReason::Boundary),
        ];
        let mut ranges = vec![(0, 40)];
        limit(&mut ranges, Some(&[(0, 10), (20, 40)]), &mut cuts);
        assert_eq!(ranges, [(0, 10), (20, 40)]);
        assert_eq!(
            cuts,
            [
                (5, SplitReason::TransmitterKnot),
                (25, SplitReason::Boundary),
                (10, SplitReason::Visibility),
                (20, SplitReason::Visibility)
            ]
        );
        limit(&mut ranges, Some(&[]), &mut cuts);
        assert!(ranges.is_empty() && cuts.is_empty());
    }
}
