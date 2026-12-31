//! The trajectory and clock of one GPS satellite over its ephemeris sets.

use iqsim_core::{AcqInstant, TruthTime};

use super::ephemeris::{Ephemeris, Motion, SatelliteClock};
use super::{FRAME_S, GPS_EPOCH_UNIX_S};
use crate::{EARTH_ROTATION_RATE_RAD_S, Ecef, GeoError, Mat3, Quat, Span, State, Trajectory, Vec3};

const PS_PER_S: i128 = 1_000_000_000_000;

/// An ephemeris and when it goes on the air.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EphemerisSet {
    /// First instant of use, GPS seconds since 1980: the first frame boundary at or
    /// after the start of the curve fit interval.
    pub from_gps_s: i64,
    /// The data set.
    pub ephemeris: Ephemeris,
}

impl EphemerisSet {
    /// End of the curve fit interval, GPS seconds since 1980.
    pub fn end_gps_s(&self) -> i64 {
        self.ephemeris.toe_gps_s() + self.ephemeris.fit_s / 2
    }
}

/// One satellite: its broadcast orbit as a [`Trajectory`], and its clock.
///
/// - The set in use is the latest whose curve fit interval has begun
///   ([`EphemerisSet::from_gps_s`]); of sets that begin together, the one with the later
///   reference time. A change of set is a knot. Position and clock step there by the
///   difference of the two broadcasts, up to a few metres.
/// - The position is the antenna phase centre (Table 20-IV), so no phase-centre offset
///   applies.
/// - Attitude: body z points to the Earth's centre, y is opposite to the orbit normal
///   and x completes the frame, near the velocity. A real satellite turns about z to
///   point its solar panels, which only turns the carrier phase of a circularly
///   polarised signal (a declared simplification).
#[derive(Clone, Debug, PartialEq)]
pub struct BroadcastOrbit {
    sets: Vec<EphemerisSet>,
    /// GPS time at truth time 0, picoseconds since 1980.
    epoch_gps_ps: i128,
}

fn error(why: String) -> GeoError {
    GeoError::Trajectory(why)
}

/// GPS time, in picoseconds since 1980, of a UTC instant `gps_utc_s` seconds behind it.
fn gps_ps(unix_s: i64, nanos: u32, gps_utc_s: i64) -> i128 {
    i128::from(unix_s - GPS_EPOCH_UNIX_S + gps_utc_s) * PS_PER_S + i128::from(nanos) * 1000
}

impl BroadcastOrbit {
    /// The satellite of `ephemerides` (one PRN, any order) in a run whose epoch is the
    /// UTC instant `unix_s` + `nanos`, with GPST − UTC = `gps_utc_s`. A set repeated
    /// with the same reference time counts once: the last one given.
    pub fn new(
        ephemerides: &[Ephemeris],
        unix_s: i64,
        nanos: u32,
        gps_utc_s: i64,
    ) -> Result<Self, GeoError> {
        let mut sets: Vec<EphemerisSet> = Vec::new();
        for &ephemeris in ephemerides {
            if ephemeris.prn != ephemerides[0].prn {
                return Err(error("one orbit needs one PRN".into()));
            }
            let start = ephemeris.toe_gps_s() - ephemeris.fit_s / 2;
            // Weeks are whole numbers of frames, so frame boundaries are multiples of
            // the frame length in absolute GPS seconds as well.
            let set = EphemerisSet {
                from_gps_s: start.div_euclid(FRAME_S) * FRAME_S
                    + if start.rem_euclid(FRAME_S) > 0 {
                        FRAME_S
                    } else {
                        0
                    },
                ephemeris,
            };
            sets.retain(|s| {
                s.from_gps_s != set.from_gps_s || s.ephemeris.toe_gps_s() > ephemeris.toe_gps_s()
            });
            if !sets.iter().any(|s| s.from_gps_s == set.from_gps_s) {
                sets.push(set);
            }
        }
        if sets.is_empty() {
            return Err(error("no ephemeris".into()));
        }
        sets.sort_by_key(|s| s.from_gps_s);
        Ok(Self {
            sets,
            epoch_gps_ps: gps_ps(unix_s, nanos, gps_utc_s),
        })
    }

    /// The sets in order of use.
    pub fn sets(&self) -> &[EphemerisSet] {
        &self.sets
    }

    /// The sets in use at some instant of `[from, to]`.
    pub fn sets_between(&self, from: TruthTime, to: TruthTime) -> &[EphemerisSet] {
        let at = |t| self.set_at(AcqInstant::from_truth_time(t));
        &self.sets[at(from)..=at(to).max(at(from))]
    }

    /// GPS time at truth time 0, picoseconds since 1980.
    pub fn epoch_gps_ps(&self) -> i128 {
        self.epoch_gps_ps
    }

    /// Whether some set's curve fit interval covers every instant of `[from, to]`, or
    /// the first GPS second that none covers.
    pub fn check_coverage(&self, from: TruthTime, to: TruthTime) -> Result<(), i64> {
        let gps = |t: TruthTime| self.epoch_gps_ps + i128::from(t.as_ps());
        let second = |t: i128| t.div_euclid(PS_PER_S) as i64;
        let (from, to) = (gps(from), gps(to));
        if from < i128::from(self.sets[0].from_gps_s) * PS_PER_S {
            return Err(second(from));
        }
        for (i, s) in self.sets.iter().enumerate() {
            // This set is in use over [lo, hi].
            let lo = from.max(i128::from(s.from_gps_s) * PS_PER_S);
            let hi = match self.sets.get(i + 1) {
                Some(n) => to.min(i128::from(n.from_gps_s) * PS_PER_S),
                None => to,
            };
            // Its successor already holds at the instant it starts.
            let used = lo < hi || (lo == hi && i + 1 == self.sets.len());
            if used && hi > i128::from(s.end_gps_s()) * PS_PER_S {
                return Err(s.end_gps_s().max(second(lo)));
            }
        }
        Ok(())
    }

    /// Index of the set in use at `t`.
    pub fn set_at(&self, t: AcqInstant) -> usize {
        let ps = self.epoch_gps_ps + i128::from(t.ps().as_ps());
        self.sets
            .partition_point(|s| i128::from(s.from_gps_s) * PS_PER_S <= ps)
            .saturating_sub(1)
    }

    /// `t` minus the GPS second `reference`, seconds, rounded once.
    fn since(&self, t: AcqInstant, reference: i64) -> f64 {
        let ps = self.epoch_gps_ps + i128::from(t.ps().as_ps()) - i128::from(reference) * PS_PER_S;
        (ps as f64 + t.frac() as f64 / 18_446_744_073_709_551_616.0) / 1e12
    }

    /// The satellite clock at true time `t` as the L1 C/A signal shows it:
    /// Δt_SV − T_GD (20.3.3.3.3.1 and 20.3.3.3.3.2). A single-frequency user who applies
    /// both message terms recovers true time.
    pub fn l1_clock(&self, t: AcqInstant) -> SatelliteClock {
        let e = &self.sets[self.set_at(t)].ephemeris;
        let clock = e.clock(self.since(t, e.toc_gps_s()), self.since(t, e.toe_gps_s()));
        SatelliteClock {
            offset_s: clock.offset_s - e.tgd_s(),
            rate: clock.rate,
        }
    }
}

/// Body axes in the Earth-fixed frame.
fn axes(m: &Motion) -> [Vec3; 3] {
    let z = -m.position.normalized();
    let inertial = m.velocity + Vec3::new(0.0, 0.0, EARTH_ROTATION_RATE_RAD_S).cross(m.position);
    let y = (-m.position.cross(inertial)).normalized();
    [y.cross(z), y, z]
}

impl Trajectory for BroadcastOrbit {
    fn state(&self, t: AcqInstant) -> Result<State, GeoError> {
        let e = &self.sets[self.set_at(t)].ephemeris;
        let tk = self.since(t, e.toe_gps_s());
        let now = e.motion(tk);
        let [x, y, z] = axes(&now);
        // The axes turn once per orbit, so a centred 100 ms stencil has a relative
        // error below 1e-10.
        let (m, p) = (axes(&e.motion(tk - 0.1)), axes(&e.motion(tk + 0.1)));
        let angular_rate_body =
            Vec3::new(z.dot(p[1] - m[1]), x.dot(p[2] - m[2]), y.dot(p[0] - m[0])) * 5.0;
        Ok(State {
            position: Ecef::from_vec(now.position),
            velocity: now.velocity,
            acceleration: now.acceleration,
            q_ecef_body: Quat::from_mat3(&Mat3::from_rows(x, y, z).transpose()),
            angular_rate_body,
        })
    }

    fn span(&self) -> Span {
        Span {
            start: None,
            end: None,
        }
    }

    fn knots(&self, from: TruthTime, to: TruthTime) -> Vec<TruthTime> {
        self.sets
            .iter()
            .skip(1)
            .filter_map(|s| {
                let ps = i128::from(s.from_gps_s) * PS_PER_S - self.epoch_gps_ps;
                i64::try_from(ps).ok().map(TruthTime::from_ps)
            })
            .filter(|k| (from..=to).contains(k))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gnss::Rinex;

    const FILE: &str = include_str!("../../../../examples/gnss/brdc1800_24n_subset.24n");
    /// 2024-06-28 12:00:00 UTC.
    const NOON: i64 = 1_719_576_000;

    fn orbit(prn: u8, unix_s: i64) -> BroadcastOrbit {
        let all = Rinex::parse(FILE).unwrap().ephemerides;
        let mine: Vec<_> = all.into_iter().filter(|e| e.prn == prn).collect();
        BroadcastOrbit::new(&mine, unix_s, 0, 18).unwrap()
    }

    fn at(s: f64) -> AcqInstant {
        AcqInstant::from_truth_time(TruthTime::from_ps((s * 1e12) as i64))
    }

    /// Velocity, acceleration, angular rate and clock rate are the derivatives of what
    /// they claim to be.
    #[test]
    fn rates_match_central_differences() {
        for prn in 1..=32 {
            let o = orbit(prn, NOON);
            // Four-point stencil, step 1 s.
            let d = |f: &dyn Fn(f64) -> Vec3| {
                (f(-2.0) - f(2.0)) * (1.0 / 12.0) + (f(1.0) - f(-1.0)) * (2.0 / 3.0)
            };
            let t = 1234.5;
            let state = |dt: f64| o.state(at(t + dt)).unwrap();
            let s = state(0.0);
            assert!((26.0e6..27.2e6).contains(&s.position.vec().norm()));
            let v = d(&|dt| state(dt).position.vec());
            assert!(v.distance(s.velocity) < 1e-6, "{prn}: {v:?}");
            let a = d(&|dt| state(dt).velocity);
            assert!(a.distance(s.acceleration) < 1e-9, "{prn}: {a:?}");
            for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                let turned = d(&|dt| state(dt).q_ecef_body.rotate(axis));
                let rate = s.q_ecef_body.rotate(s.angular_rate_body.cross(axis));
                assert!(turned.distance(rate) < 1e-12, "{prn}: {turned:?}");
            }
            let down = s.q_ecef_body.rotate(Vec3::Z);
            assert!(down.distance(-s.position.vec().normalized()) < 1e-14);
            assert!(s.q_ecef_body.rotate(Vec3::X).dot(s.velocity) > 0.0);
            let clock = |dt: f64| o.l1_clock(at(t + dt)).offset_s;
            let rate = (clock(10.0) - clock(-10.0)) / 20.0;
            assert!((rate - o.l1_clock(at(t)).rate).abs() < 1e-16, "{prn}");
        }
    }

    #[test]
    fn sets_change_at_frame_boundaries_and_cover_their_fit() {
        // PRN 2 has sets with reference times 11:59:44, 12:00:00 and later.
        let o = orbit(2, NOON);
        let from: Vec<_> = o.sets().iter().map(|s| s.from_gps_s).collect();
        assert!(from.windows(2).all(|w| w[0] < w[1]), "{from:?}");
        assert!(from.iter().all(|t| t % 30 == 0));
        // The set of 14:00 GPS time takes over at 12:00 GPS, 18 s before noon UTC.
        let next = o.knots(TruthTime::from_ps(-20_000_000_000_000), TruthTime::EPOCH);
        assert_eq!(next, [TruthTime::from_ps(-18_000_000_000_000)]);
        let k = AcqInstant::from_truth_time(next[0]);
        let before = AcqInstant::from_q64_64(k.to_q64_64() - 1);
        assert_eq!(o.set_at(k), o.set_at(before) + 1);
        let step = o
            .state(k)
            .unwrap()
            .position
            .vec()
            .distance(o.state(before).unwrap().position.vec());
        assert!(step > 0.0 && step < 5.0, "{step}");

        let s = |h: i64| TruthTime::from_ps(h * 3_600_000_000_000_000);
        assert_eq!(o.check_coverage(s(-1), s(2)), Ok(()));
        let first = o.sets()[0].from_gps_s;
        assert!(o.check_coverage(s(-4), s(1)).unwrap_err() < first);
        let end = o.sets().last().unwrap().end_gps_s();
        assert_eq!(o.check_coverage(s(0), s(9)), Err(end));

        // A gap between two sets: a run may start with the second.
        let toe = |s: &EphemerisSet| s.ephemeris.toe * 16 % 86_400;
        let pick = |want| o.sets().iter().find(|s| toe(s) == want).unwrap().ephemeris;
        let o = BroadcastOrbit::new(&[pick(43_184), pick(57_600)], NOON, 0, 18).unwrap();
        let start = o.sets()[1].from_gps_s;
        assert!(o.sets()[0].end_gps_s() < start);
        let at = |gps: i64| {
            TruthTime::from_ps((gps - (o.epoch_gps_ps() / PS_PER_S) as i64) * 1_000_000_000_000)
        };
        assert_eq!(o.check_coverage(at(start), at(start + 60)), Ok(()));
        assert!(o.check_coverage(at(start - 1), at(start + 60)).is_err());
    }

    /// Reception across a change of ephemeris always solves, whether the satellite steps
    /// closer (two solutions for a few nanoseconds) or away (none).
    #[test]
    fn light_time_solves_across_an_ephemeris_change() {
        use crate::light_time::{solve_emit, solve_receive};
        let rx = crate::Static::from_ecef(Ecef::new(-1.28e6, -4.72e6, 4.08e6), Quat::IDENTITY);
        let knot = TruthTime::from_ps(-18_000_000_000_000);
        let (mut away, mut closer, mut cycles) = (0, 0, 0);
        for prn in 1..=32 {
            let o = orbit(prn, NOON);
            assert_eq!(o.knots(knot, knot).len(), 1);
            let e = AcqInstant::from_truth_time(knot);
            let after = solve_emit(&rx, &o, e).unwrap();
            let old = AcqInstant::from_q64_64(e.to_q64_64() - 1);
            let before = solve_emit(&rx, &o, old).unwrap();
            let step = after.tau_s - before.tau_s;
            if step > 0.0 {
                away += 1
            } else {
                closer += 1
            }
            let mut seen_new = false;
            for ps in (-15_000..15_000).step_by(50) {
                let t =
                    AcqInstant::from_q64_64(after.rx.instant.to_q64_64() + (i128::from(ps) << 64));
                let lt = solve_receive(&rx, &o, t).unwrap();
                cycles += u32::from(lt.iterations == crate::light_time::LIGHT_TIME_MAX_ITERATIONS);
                let new = lt.tx.instant >= e;
                assert!(new || !seen_new || step < 0.0, "PRN {prn} at {ps}");
                seen_new |= new;
                // Always one of the two broadcasts, never something between.
                let near = |tau: f64| (lt.tau_s - tau).abs() < 1e-13;
                assert!(near(after.tau_s) || near(before.tau_s), "PRN {prn} at {ps}");
            }
            assert!(seen_new);
        }
        assert!(
            away > 0 && closer > 0 && cycles > 10,
            "{away} {closer} {cycles}"
        );
    }
}
