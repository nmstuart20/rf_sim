//! A baseline bistatic-ellipse geolocation estimator for Mode A/C replies.
//!
//! **Inputs** are only what a passive consumer has: the receiver's 1030 MHz and
//! 1090 MHz IQ recordings with their SigMF metadata, and the consumer-knowledge file
//! (surveyed interrogator positions, nominal PRIs, scan schedules, the receiver site).
//! No simulator code, truth identifier, true stagger schedule or causal link is used.
//!
//! **Measurement model.** An interrogation radiated by SSR `S` at `t_e` reaches the
//! receiver `R` directly and the aircraft `A`, which replies after its transponder
//! delay `d` (measured from P3 to F1). At the receiver, the reply's F1 follows the
//! interrogation's P3 by
//!
//! ```text
//! Δ = d + (|S − A| + |A − R| − |S − R|) / c,
//! ```
//!
//! so `L = c·(Δ − d) + |S − R|` is the bistatic range sum: `A` lies on the prolate
//! ellipsoid with foci `S` and `R`. The aircraft replies only while the SSR main beam
//! is on it (side-lobe suppression), so the middle of a reply burst dates the instant
//! the beam pointed at it, and the scan schedule turns that instant into an azimuth
//! from `S`. Mode C gives the pressure altitude. The fix is the point at that azimuth
//! from `S`, on the ellipsoid, at that height. That point is usually unique, but not
//! always: at a fixed height the range sum can first fall along the beam (aircraft
//! high and close to `S`, towards `R`), so [`solve`] counts the roots and rejects the
//! burst when there are two ([`Rejection::AmbiguousGeometry`]).
//!
//! **Association** uses observable timing and codes only:
//! 1. Every reply is paired with every decoded interrogation whose P3 precedes it by a
//!    plausible Δ (`d ± jitter` to `d + jitter + max_excess/c`).
//! 2. Pairs are linked when their Δ agree within `link_tolerance_s` and their replies
//!    are at most `max_gap_s` apart; linked groups are reply **bursts** (one SSR, one
//!    aircraft, one beam dwell: Δ is nearly constant because the geometry barely changes
//!    in 50 ms, while chance pairings scatter). A reply claimed by two bursts goes to the
//!    larger; a tie leaves it out (counted as ambiguous).
//! 3. The burst's interrogations are consecutive pulses of one SSR, so their median
//!    spacing is that SSR's PRI. The SSR whose nominal PRI is closest is chosen if it is
//!    within `pri_tolerance` and no other is (else the burst is reported ambiguous).
//! 4. Mode A replies give the identity (squawk, strict majority, else none), Mode C replies the altitude
//!    (median of the Gillham-decoded values); the reply's mode is the mode of its
//!    matched interrogation (P1–P3 spacing on 1030 MHz).
//!
//! **Declared assumptions** ([`Assumptions`]): the transponder's mean delay is the
//! nominal 3.0 µs and its jitter is uniform within ±100 ns; both channels share one
//! sampling clock and equal filter group delays (their TOAs agree within 15 ns);
//! aircraft are within 100 km of every SSR (excess ≤ 200 km); stagger plus jitter stay
//! within ±5 % of the nominal PRI and the nominal PRIs differ by more than 10 %; the
//! reply region is symmetric about the beam axis; altitude is ISA pressure altitude
//! with mean sea level on the WGS84 ellipsoid (no QNH, no geoid). A burst needs at
//! least 4 replies and a Mode C altitude.
//!
//! **Error budget** (per fix, derived from these assumptions, never from truth):
//! - range sum: σ_L = c·√(J²/(3N) + Σ(σ_P3² + σ_F1²)/N²) over the N pairs (J the
//!   jitter bound; each edge's TOA σ is half a sample over its amplitude SNR, P3 on the
//!   uplink and F1 on the downlink), plus a bias bound c·15 ns;
//! - beam azimuth: the first and last answered interrogations each fall up to one PRI
//!   inside the reply region, so the midpoint error has σ = ω·PRI/√24, plus the
//!   random reply-region edges, σ_edge/√2 for the midpoint. Side-lobe suppression
//!   (Annex 10 Vol IV 3.1.1.7.4) makes the transponder reply when P1 exceeds P2 by
//!   9 dB or more, suppress when P2 ≥ P1, and do either in between, so each edge lies
//!   anywhere the sum-to-control ratio is within 0–9 dB. Assuming that ratio falls by
//!   at least 10 dB per degree near the edge of a 2–3° SSR beam (an LVA whose control
//!   pattern fills the sum's side lobes), the band is at most 0.9° wide, and a uniform
//!   edge in it has σ_edge ≤ 0.26°: taken as 0.25°. That also covers an edge
//!   interrogation lost under another interrogator's pulses at the receiver (shifting
//!   the midpoint by ω·PRI/2);
//! - altitude: the 100 ft Mode C quantum, σ = 100 ft/√12;
//! - the stated survey σ of the SSR, per axis.
//!
//! These map to east/north/up through the solver's Jacobian (central differences).

use crate::geodesy::{
    C_M_S, FT_M, Geo, V3, enu_axes, pressure_altitude_to_height_m, to_ecef, to_geo,
};
use crate::gillham;
use crate::knowledge::{Interrogator, Knowledge};
use crate::modeac::{
    Interrogation, InterrogationConfig, InterrogationMode, Reply, ReplyConfig, find_interrogations,
    find_replies,
};
use crate::pulses::{DetectorConfig, Pulse, detect, estimate_noise};
use crate::sigmf::Recording;

/// The estimator's declared assumptions and tuning (module docs).
#[derive(Clone, Debug, PartialEq)]
pub struct Assumptions {
    /// Mean transponder delay, P3 → F1, s.
    pub reply_delay_s: f64,
    /// Bound of the uniform reply jitter, s.
    pub reply_jitter_bound_s: f64,
    /// Bound of the TOA bias between the two channels, s.
    pub toa_bias_bound_s: f64,
    /// Largest bistatic excess |S−A| + |A−R| − |S−R| considered, m.
    pub max_excess_m: f64,
    /// Largest Δ difference between replies of one burst, s.
    pub link_tolerance_s: f64,
    /// Largest gap between replies of one burst, in nominal PRIs of the slowest SSR.
    pub max_gap_pris: f64,
    /// Fewest replies for a fix.
    pub min_replies: usize,
    /// Relative tolerance of a burst's median interrogation spacing against a nominal
    /// PRI.
    pub pri_tolerance: f64,
    /// Standard deviation of one reply-region edge, degrees.
    pub edge_sigma_deg: f64,
}

impl Default for Assumptions {
    fn default() -> Self {
        Self {
            reply_delay_s: 3.0e-6,
            reply_jitter_bound_s: 100e-9,
            toa_bias_bound_s: 15e-9,
            max_excess_m: 200e3,
            link_tolerance_s: 0.25e-6,
            max_gap_pris: 3.5,
            min_replies: 4,
            pri_tolerance: 0.05,
            edge_sigma_deg: 0.25,
        }
    }
}

/// A decoded interrogation, times in seconds after the knowledge reference instant.
#[derive(Clone, Debug, PartialEq)]
pub struct TimedInterrogation {
    /// P1 half-amplitude leading edge at the receiver.
    pub p1_s: f64,
    /// P3 half-amplitude leading edge at the receiver.
    pub p3_s: f64,
    /// The decoded mode.
    pub mode: InterrogationMode,
    /// Amplitude SNR of P3 (linear; infinite without noise).
    pub snr: f64,
    /// The decoder's record.
    pub decoded: Interrogation,
}

/// A decoded reply, times in seconds after the knowledge reference instant.
#[derive(Clone, Debug, PartialEq)]
pub struct TimedReply {
    /// F1 half-amplitude leading edge at the receiver.
    pub f1_s: f64,
    /// Amplitude SNR of the framing pulses (linear; infinite without noise).
    pub snr: f64,
    /// The decoder's record.
    pub decoded: Reply,
}

/// Everything decoded from the two recordings.
#[derive(Clone, Debug, PartialEq)]
pub struct Decoded {
    /// Interrogations heard on the uplink channel.
    pub interrogations: Vec<TimedInterrogation>,
    /// Every reply heard on the downlink channel, garbled ones included.
    pub replies: Vec<TimedReply>,
    /// Pulses detected on the uplink channel.
    pub uplink_pulses: usize,
    /// Pulses detected on the downlink channel.
    pub downlink_pulses: usize,
    /// Uplink sample rate, Hz.
    pub uplink_rate_hz: f64,
    /// Downlink sample rate, Hz.
    pub downlink_rate_hz: f64,
}

/// One geolocation fix.
#[derive(Clone, Debug, PartialEq)]
pub struct Fix {
    /// The interrogator whose beam produced the burst.
    pub interrogator: String,
    /// The Mode A identity (majority of the burst's Mode A replies), if any.
    pub squawk: Option<String>,
    /// Any Mode A reply carried SPI.
    pub spi: bool,
    /// Pressure altitude from Mode C, ft.
    pub pressure_altitude_ft: i32,
    /// Epoch of the fix: the beam-centre emission time plus |S − A|/c, s after the
    /// reference instant.
    pub time_s: f64,
    /// The estimated position.
    pub position: Geo,
    /// The same, ECEF.
    pub ecef: V3,
    /// Bistatic range sum, m.
    pub range_sum_m: f64,
    /// Beam azimuth from the SSR, degrees.
    pub azimuth_deg: f64,
    /// Replies used.
    pub replies: usize,
    /// F1 times of those replies, s after the reference instant.
    pub reply_times_s: Vec<f64>,
    /// Standard deviation of the horizontal error, m (√(σ_E² + σ_N²)).
    pub sigma_horizontal_m: f64,
    /// Standard deviation of the vertical error, m.
    pub sigma_vertical_m: f64,
    /// Bound of the bias from the inter-channel TOA bias, horizontal, m.
    pub bias_horizontal_m: f64,
    /// Bound of that bias, vertical, m.
    pub bias_vertical_m: f64,
    /// East-north-up covariance at the fix, m².
    pub covariance_enu: [[f64; 3]; 3],
}

/// Why a burst gave no fix.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Rejection {
    /// Its interrogation spacing matches no nominal PRI, or more than one.
    AmbiguousInterrogator,
    /// No Mode C reply decoded to an altitude.
    NoAltitude,
    /// The range sum is shorter than the SSR–receiver baseline, or the solver failed.
    NoSolution,
    /// The beam half-plane at the reported height meets the range-sum ellipsoid more
    /// than once (aircraft high and close to the SSR, towards the receiver).
    AmbiguousGeometry,
}

/// A burst that gave no fix.
#[derive(Clone, Debug, PartialEq)]
pub struct RejectedBurst {
    /// Why.
    pub reason: Rejection,
    /// Its replies.
    pub replies: usize,
    /// Its first reply, s after the reference instant.
    pub first_reply_s: f64,
}

/// The estimator's output.
#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    /// What was decoded.
    pub decoded: Decoded,
    /// Fixes, in time order.
    pub fixes: Vec<Fix>,
    /// Bursts without a fix.
    pub rejected: Vec<RejectedBurst>,
    /// Groups of linked replies smaller than `min_replies`.
    pub fragments: usize,
    /// Replies claimed by two equally large bursts (left out).
    pub ambiguous_replies: usize,
    /// Clean replies in no burst of `min_replies` or more (none ambiguous): no
    /// plausible interrogation, or only a fragment.
    pub unassociated_replies: usize,
}

/// Decodes both recordings. Times are converted to seconds after `reference` through
/// each recording's `core:datetime` (which must be present).
pub fn decode(
    uplink: &Recording,
    downlink: &Recording,
    reference: &crate::sigmf::UtcInstant,
) -> Result<Decoded, String> {
    let offset = |r: &Recording| {
        r.datetime
            .as_ref()
            .map(|d| d.seconds_since(reference))
            .ok_or_else(|| "a recording has no core:datetime".to_owned())
    };
    let (up0, dn0) = (offset(uplink)?, offset(downlink)?);
    let cfg = DetectorConfig::default();
    let up: Vec<Pulse> = detect(&uplink.samples, uplink.sample_rate_hz, &cfg);
    let dn: Vec<Pulse> = detect(&downlink.samples, downlink.sample_rate_hz, &cfg);
    let sigma = estimate_noise(&downlink.samples).sigma;
    let sigma_up = estimate_noise(&uplink.samples).sigma;
    let ratio = |a: f64, s: f64| if s > 0.0 { a / s } else { f64::INFINITY };
    let interrogations = find_interrogations(&up, &InterrogationConfig::default())
        .into_iter()
        .map(|i| TimedInterrogation {
            p1_s: up0 + i.p1_lead_s,
            p3_s: up0 + i.p3_lead_s,
            mode: i.mode,
            snr: ratio(i.p3_amplitude, sigma_up),
            decoded: i,
        })
        .collect();
    let replies = find_replies(&dn, &ReplyConfig::default())
        .into_iter()
        .map(|r| TimedReply {
            f1_s: dn0 + r.f1_lead_s,
            snr: ratio(r.amplitude, sigma),
            decoded: r,
        })
        .collect();
    Ok(Decoded {
        interrogations,
        replies,
        uplink_pulses: up.len(),
        downlink_pulses: dn.len(),
        uplink_rate_hz: uplink.sample_rate_hz,
        downlink_rate_hz: downlink.sample_rate_hz,
    })
}

/// Union-find over pair indices.
struct Sets(Vec<usize>);

impl Sets {
    fn find(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }

    fn union(&mut self, a: usize, b: usize) {
        let (ra, rb) = (self.find(a), self.find(b));
        if ra != rb {
            let (lo, hi) = if ra < rb { (ra, rb) } else { (rb, ra) };
            self.0[hi] = lo;
        }
    }
}

/// A candidate (reply, interrogation) pairing.
#[derive(Clone, Copy, Debug)]
struct Pair {
    reply: usize,
    interrogation: usize,
    delta_s: f64,
}

/// The receiver position and the knowledge reference instant.
fn receiver(k: &Knowledge) -> Result<V3, String> {
    let r = k
        .receivers
        .first()
        .ok_or("the knowledge file has no receiver")?;
    Ok(to_ecef(r.position))
}

/// Runs the whole chain on two recordings (module docs): [`decode`], then [`locate`].
pub fn estimate(
    uplink: &Recording,
    downlink: &Recording,
    knowledge: &Knowledge,
    a: &Assumptions,
) -> Result<Report, String> {
    let first = knowledge
        .interrogators
        .first()
        .ok_or("the knowledge file has no interrogator")?;
    let reference = first.scan_reference;
    let decoded = decode(uplink, downlink, &reference)?;
    locate(decoded, knowledge, a)
}

/// Associates already decoded interrogations and replies, identifies the
/// interrogators and solves the fixes (steps 1–4 of the module docs).
pub fn locate(decoded: Decoded, knowledge: &Knowledge, a: &Assumptions) -> Result<Report, String> {
    let rx = receiver(knowledge)?;

    // 1. Candidate pairs (clean replies only).
    let ints = &decoded.interrogations;
    let lo = a.reply_delay_s - a.reply_jitter_bound_s - 0.2e-6;
    let hi = a.reply_delay_s + a.reply_jitter_bound_s + a.max_excess_m / C_M_S + 0.2e-6;
    let mut by_p3: Vec<usize> = (0..ints.len()).collect();
    by_p3.sort_by(|&x, &y| ints[x].p3_s.total_cmp(&ints[y].p3_s));
    let mut pairs = Vec::new();
    for (ri, r) in decoded.replies.iter().enumerate() {
        if r.decoded.garbled || r.decoded.x_pulse {
            continue;
        }
        let start = by_p3.partition_point(|&j| ints[j].p3_s < r.f1_s - hi);
        for &j in &by_p3[start..] {
            let delta = r.f1_s - ints[j].p3_s;
            if delta < lo {
                break;
            }
            pairs.push(Pair {
                reply: ri,
                interrogation: j,
                delta_s: delta,
            });
        }
    }

    // 2. Link pairs into bursts (single linkage in Δ and time).
    let slowest = knowledge
        .interrogators
        .iter()
        .map(|i| i.nominal_pri_s)
        .fold(0.0, f64::max);
    let max_gap = a.max_gap_pris * slowest;
    let mut order: Vec<usize> = (0..pairs.len()).collect();
    order.sort_by(|&x, &y| pairs[x].delta_s.total_cmp(&pairs[y].delta_s));
    let mut sets = Sets((0..pairs.len()).collect());
    for (k, &p) in order.iter().enumerate() {
        for &q in &order[k + 1..] {
            if pairs[q].delta_s - pairs[p].delta_s > a.link_tolerance_s {
                break;
            }
            let (tp, tq) = (
                decoded.replies[pairs[p].reply].f1_s,
                decoded.replies[pairs[q].reply].f1_s,
            );
            if pairs[p].reply != pairs[q].reply && libm::fabs(tp - tq) <= max_gap {
                sets.union(p, q);
            }
        }
    }
    let mut groups: std::collections::BTreeMap<usize, Vec<usize>> = Default::default();
    for p in 0..pairs.len() {
        let root = sets.find(p);
        groups.entry(root).or_default().push(p);
    }
    // Distinct replies per group; a reply in several groups goes to the largest.
    let size = |g: &Vec<usize>| {
        let mut r: Vec<usize> = g.iter().map(|&p| pairs[p].reply).collect();
        r.sort_unstable();
        r.dedup();
        r.len()
    };
    let sizes: std::collections::BTreeMap<usize, usize> =
        groups.iter().map(|(k, g)| (*k, size(g))).collect();
    // Every group claiming each reply, decided after all claims: the largest group
    // owns it; a tie for the largest leaves it unowned (ambiguous).
    let mut claims: std::collections::BTreeMap<usize, std::collections::BTreeSet<usize>> =
        Default::default();
    for (root, g) in &groups {
        for &p in g {
            claims.entry(pairs[p].reply).or_default().insert(*root);
        }
    }
    let mut owner: std::collections::BTreeMap<usize, Option<usize>> = Default::default();
    let mut ambiguous_replies = 0;
    for (r, roots) in &claims {
        let best = roots.iter().map(|g| sizes[g]).max().unwrap_or(0);
        let mut top = roots.iter().filter(|g| sizes[*g] == best);
        let first = top.next().copied();
        owner.insert(*r, if top.next().is_some() { None } else { first });
    }
    ambiguous_replies += owner.values().filter(|o| o.is_none()).count();

    let mut fixes = Vec::new();
    let mut rejected = Vec::new();
    let mut fragments = 0;
    for (root, g) in &groups {
        // This group's pairs whose reply it owns; one pair per reply (the one closest
        // to the group's median Δ).
        let mut mine: Vec<Pair> = g
            .iter()
            .map(|&p| pairs[p])
            .filter(|p| owner.get(&p.reply) == Some(&Some(*root)))
            .collect();
        if mine.is_empty() {
            continue;
        }
        let mut ds: Vec<f64> = mine.iter().map(|p| p.delta_s).collect();
        ds.sort_by(f64::total_cmp);
        let median = ds[ds.len() / 2];
        mine.sort_by(|x, y| {
            x.reply
                .cmp(&y.reply)
                .then(libm::fabs(x.delta_s - median).total_cmp(&libm::fabs(y.delta_s - median)))
        });
        mine.dedup_by_key(|p| p.reply);
        if mine.len() < a.min_replies {
            fragments += 1;
            continue;
        }
        let first_reply_s = mine
            .iter()
            .map(|p| decoded.replies[p.reply].f1_s)
            .fold(f64::INFINITY, f64::min);
        match burst_fix(&decoded, &mine, knowledge, rx, a) {
            Ok(f) => fixes.push(f),
            Err(reason) => rejected.push(RejectedBurst {
                reason,
                replies: mine.len(),
                first_reply_s,
            }),
        }
    }
    let in_bursts: usize = fixes.iter().map(|f| f.replies).sum::<usize>()
        + rejected.iter().map(|r| r.replies).sum::<usize>();
    let clean = decoded
        .replies
        .iter()
        .filter(|r| !r.decoded.garbled && !r.decoded.x_pulse)
        .count();
    fixes.sort_by(|x, y| x.time_s.total_cmp(&y.time_s));
    Ok(Report {
        unassociated_replies: clean.saturating_sub(in_bursts + ambiguous_replies),
        decoded,
        fixes,
        rejected,
        fragments,
        ambiguous_replies,
    })
}

/// Identifies the burst's SSR, measures it and solves the fix.
fn burst_fix(
    d: &Decoded,
    pairs: &[Pair],
    k: &Knowledge,
    rx: V3,
    a: &Assumptions,
) -> Result<Fix, Rejection> {
    // The SSR: median spacing of the burst's interrogations against nominal PRIs.
    let mut p1: Vec<f64> = pairs
        .iter()
        .map(|p| d.interrogations[p.interrogation].p1_s)
        .collect();
    p1.sort_by(f64::total_cmp);
    let mut gaps: Vec<f64> = p1.windows(2).map(|w| w[1] - w[0]).collect();
    if gaps.is_empty() {
        return Err(Rejection::AmbiguousInterrogator);
    }
    gaps.sort_by(f64::total_cmp);
    let spacing = gaps[gaps.len() / 2];
    let mut scored: Vec<(f64, &Interrogator)> = k
        .interrogators
        .iter()
        .map(|i| (libm::fabs(spacing - i.nominal_pri_s) / i.nominal_pri_s, i))
        .collect();
    scored.sort_by(|x, y| x.0.total_cmp(&y.0));
    let (best, ssr) = scored[0];
    if best > a.pri_tolerance || scored.get(1).is_some_and(|s| s.0 <= a.pri_tolerance) {
        return Err(Rejection::AmbiguousInterrogator);
    }

    // Altitude (Mode C) and identity (Mode A).
    let mut alts = Vec::new();
    let mut squawks: Vec<String> = Vec::new();
    let mut spi = false;
    for p in pairs {
        let r = &d.replies[p.reply].decoded;
        match d.interrogations[p.interrogation].mode {
            InterrogationMode::C => {
                if let Some(ft) = gillham::altitude_ft(r.code) {
                    alts.push(ft);
                }
            }
            InterrogationMode::A => {
                squawks.push(r.code.squawk());
                spi |= r.spi;
            }
            _ => {}
        }
    }
    if alts.is_empty() {
        return Err(Rejection::NoAltitude);
    }
    alts.sort_unstable();
    let altitude_ft = alts[alts.len() / 2];
    squawks.sort();
    let squawk = majority(&squawks);

    // Range sum.
    let n = pairs.len() as f64;
    let delta = pairs.iter().map(|p| p.delta_s).sum::<f64>() / n;
    let s = to_ecef(ssr.position);
    let baseline = s.minus(rx).norm();
    let excess = C_M_S * (delta - a.reply_delay_s);

    // Beam centre: first and last answered interrogations, back to their emission.
    let t_first = p1[0] - baseline / C_M_S;
    let t_last = p1[p1.len() - 1] - baseline / C_M_S;
    let t_mid = 0.5 * (t_first + t_last);
    let shift = k
        .interrogators
        .first()
        .map_or(0.0, |f| f.scan_reference.seconds_since(&ssr.scan_reference));
    let theta = ssr.azimuth_deg_at(t_mid + shift);
    let height = pressure_altitude_to_height_m(f64::from(altitude_ft));

    let solve_at = |excess: f64, theta: f64, h: f64, ds: [f64; 3]| {
        let g = ssr.position;
        let [e, nn, u] = enu_axes(g);
        let s2 = s
            .plus(e.scale(ds[0]))
            .plus(nn.scale(ds[1]))
            .plus(u.scale(ds[2]));
        let l = excess + s2.minus(rx).norm();
        solve(s2, rx, theta, h, l)
    };
    let p = solve_at(excess, theta, height, [0.0; 3])?;
    let geo = to_geo(p);

    // Error budget through the Jacobian (central differences).
    // TOA noise of each edge: half a sample over its amplitude SNR, P3 on the uplink
    // and F1 on the downlink; Δ̄ averages N pairs.
    let toa = |rate: f64, snr: f64| {
        if snr.is_finite() && snr > 0.0 {
            0.5 / rate / snr
        } else {
            0.0
        }
    };
    let toa_var: f64 = pairs
        .iter()
        .map(|p| {
            let up = toa(d.uplink_rate_hz, d.interrogations[p.interrogation].snr);
            let dn = toa(d.downlink_rate_hz, d.replies[p.reply].snr);
            up * up + dn * dn
        })
        .sum();
    let j = a.reply_jitter_bound_s;
    let sigma_excess = C_M_S * (j * j / 3.0 / n + toa_var / (n * n)).sqrt();
    let omega = 360.0 / ssr.scan_period_s;
    let q = omega * ssr.nominal_pri_s;
    let sigma_theta = (q * q / 24.0 + a.edge_sigma_deg * a.edge_sigma_deg / 2.0).sqrt();
    let sigma_h = 100.0 * FT_M / 12.0_f64.sqrt();
    let sv = ssr.survey_sigma_m;
    let axes = enu_axes(geo);
    let to_local = |v: V3| [v.dot(axes[0]), v.dot(axes[1]), v.dot(axes[2])];
    let deriv =
        |f: &dyn Fn(f64) -> Result<V3, Rejection>, step: f64| -> Result<[f64; 3], Rejection> {
            let (plus, minus) = (f(step)?, f(-step)?);
            let v = to_local(plus.minus(minus).scale(0.5 / step));
            Ok(v)
        };
    let terms: [([f64; 3], f64); 6] = [
        (
            deriv(&|x| solve_at(excess + x, theta, height, [0.0; 3]), 1.0)?,
            sigma_excess,
        ),
        (
            deriv(&|x| solve_at(excess, theta + x, height, [0.0; 3]), 1e-3)?,
            sigma_theta,
        ),
        (
            deriv(&|x| solve_at(excess, theta, height + x, [0.0; 3]), 1.0)?,
            sigma_h,
        ),
        (
            deriv(&|x| solve_at(excess, theta, height, [x, 0.0, 0.0]), 1.0)?,
            sv,
        ),
        (
            deriv(&|x| solve_at(excess, theta, height, [0.0, x, 0.0]), 1.0)?,
            sv,
        ),
        (
            deriv(&|x| solve_at(excess, theta, height, [0.0, 0.0, x]), 1.0)?,
            sv,
        ),
    ];
    let mut cov = [[0.0; 3]; 3];
    for (g, s) in &terms {
        for r in 0..3 {
            for c in 0..3 {
                cov[r][c] += g[r] * g[c] * s * s;
            }
        }
    }
    let bias = terms[0].0.map(|x| x * C_M_S * a.toa_bias_bound_s);
    let range_from_ssr = p.minus(s).norm();
    Ok(Fix {
        interrogator: ssr.name.clone(),
        squawk,
        spi,
        pressure_altitude_ft: altitude_ft,
        time_s: t_mid + range_from_ssr / C_M_S,
        position: geo,
        ecef: p,
        range_sum_m: excess + baseline,
        azimuth_deg: theta,
        replies: pairs.len(),
        reply_times_s: {
            let mut t: Vec<f64> = pairs.iter().map(|p| d.replies[p.reply].f1_s).collect();
            t.sort_by(f64::total_cmp);
            t
        },
        sigma_horizontal_m: (cov[0][0] + cov[1][1]).sqrt(),
        sigma_vertical_m: cov[2][2].sqrt(),
        bias_horizontal_m: (bias[0] * bias[0] + bias[1] * bias[1]).sqrt(),
        bias_vertical_m: libm::fabs(bias[2]),
        covariance_enu: cov,
    })
}

/// The value held by more than half of `sorted` (sorted), if any: a tie or a mere
/// plurality gives no identity.
fn majority(sorted: &[String]) -> Option<String> {
    let mut i = 0;
    while i < sorted.len() {
        let mut j = i;
        while j < sorted.len() && sorted[j] == sorted[i] {
            j += 1;
        }
        if 2 * (j - i) > sorted.len() {
            return Some(sorted[i].clone());
        }
        i = j;
    }
    None
}

/// The point at azimuth `theta_deg` from `s` (in the vertical half-plane through `s`),
/// at ellipsoidal height `h_m`, whose range sum to `s` and `r` is `l_m`.
///
/// Along the curve of points at height `h_m` in that half-plane (horizontal distance ρ
/// from `s`), the range sum need not be monotonic: near `s` and towards `r` it first
/// falls. So the curve is scanned for sign changes of (range sum − `l_m`) over
/// ρ ∈ [0, `l_m`] in steps of `l_m`/2000, and the root is refined by bisection. No sign
/// change is [`Rejection::NoSolution`]; more than one is
/// [`Rejection::AmbiguousGeometry`] (roots closer than one step are not separated).
pub fn solve(s: V3, r: V3, theta_deg: f64, h_m: f64, l_m: f64) -> Result<V3, Rejection> {
    if l_m.partial_cmp(&s.minus(r).norm()) != Some(std::cmp::Ordering::Greater) {
        return Err(Rejection::NoSolution);
    }
    let g = to_geo(s);
    let [e, n, u] = enu_axes(g);
    let th = theta_deg.to_radians();
    let dir = e.scale(libm::sin(th)).plus(n.scale(libm::cos(th)));
    // The point at horizontal distance ρ and height h_m (the up offset by fixed-point
    // iteration on the geodetic height).
    let at = |rho: f64| -> V3 {
        let mut z = h_m - g.h_m;
        let mut p = s.plus(dir.scale(rho)).plus(u.scale(z));
        for _ in 0..30 {
            let dz = h_m - to_geo(p).h_m;
            z += dz;
            p = s.plus(dir.scale(rho)).plus(u.scale(z));
            if libm::fabs(dz) < 1e-9 {
                break;
            }
        }
        p
    };
    let f = |rho: f64| {
        let p = at(rho);
        p.minus(s).norm() + p.minus(r).norm() - l_m
    };
    const STEPS: usize = 2000;
    let step = l_m / STEPS as f64;
    let mut brackets = Vec::new();
    let mut prev = f(0.0);
    for k in 1..=STEPS {
        let rho = step * k as f64;
        let v = f(rho);
        if !(v.is_finite() && prev.is_finite()) {
            return Err(Rejection::NoSolution);
        }
        if (prev < 0.0) != (v < 0.0) || v == 0.0 {
            brackets.push((rho - step, rho));
        }
        prev = v;
    }
    let (mut lo, mut hi) = match brackets.as_slice() {
        [] => return Err(Rejection::NoSolution),
        [b] => *b,
        _ => return Err(Rejection::AmbiguousGeometry),
    };
    let lo_negative = f(lo) < 0.0;
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if (f(mid) < 0.0) == lo_negative {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Ok(at(0.5 * (lo + hi)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solve_recovers_a_point_from_its_own_measurements() {
        let s = to_ecef(Geo {
            lat_deg: 52.28,
            lon_deg: 0.08,
            h_m: 120.0,
        });
        let r = to_ecef(Geo {
            lat_deg: 52.0,
            lon_deg: 0.0,
            h_m: 50.0,
        });
        for (lat, lon, h) in [
            (52.11, 0.19, 3700.0),
            (51.83, 0.16, 2450.0),
            (51.92, -0.19, 6100.0),
        ] {
            let a = to_ecef(Geo {
                lat_deg: lat,
                lon_deg: lon,
                h_m: h,
            });
            let l = a.minus(s).norm() + a.minus(r).norm();
            let gs = to_geo(s);
            let enu = crate::geodesy::to_enu(gs, a.minus(s));
            let theta = libm::atan2(enu[0], enu[1]).to_degrees();
            let p = solve(s, r, theta, h, l).expect("unique");
            assert!(p.minus(a).norm() < 1e-3, "{}", p.minus(a).norm());
        }
        // A range sum below the baseline has no solution.
        assert_eq!(
            solve(s, r, 10.0, 1000.0, s.minus(r).norm() * 0.99),
            Err(Rejection::NoSolution)
        );
    }

    use crate::geodesy::to_enu;
    use crate::knowledge::{Interrogator, Receiver};
    use crate::modeac::{Interrogation, Reply, ReplyCode};
    use crate::sigmf::UtcInstant;

    const REFERENCE: UtcInstant = UtcInstant {
        unix_seconds: 0,
        picoseconds: 0,
    };

    fn bearing_deg(from: V3, to: V3) -> f64 {
        let en = to_enu(to_geo(from), to.minus(from));
        libm::atan2(en[0], en[1]).to_degrees()
    }

    /// A scanning SSR whose beam crosses `aircraft` at `t_cross` s.
    fn ssr(name: &str, at: Geo, pri: f64, period: f64, aircraft: V3, t_cross: f64) -> Interrogator {
        let b = bearing_deg(to_ecef(at), aircraft);
        Interrogator {
            name: name.to_owned(),
            position: at,
            survey_sigma_m: 0.0,
            nominal_pri_s: pri,
            scan_period_s: period,
            scan_reference: REFERENCE,
            azimuth_deg_at_reference: (b - 360.0 * t_cross / period).rem_euclid(360.0),
            direction: 1.0,
        }
    }

    fn reply(f1: f64, code: u16) -> TimedReply {
        TimedReply {
            f1_s: f1,
            snr: f64::INFINITY,
            decoded: Reply {
                f1_lead_s: f1,
                f2_lead_s: f1 + 20.3e-6,
                code: ReplyCode { bits: code },
                spi: false,
                x_pulse: false,
                garbled: false,
                amplitude: 1.0,
            },
        }
    }

    /// Two interrogators, one aircraft at FL120 squawking 4521, plus uncorrelated
    /// replies (fruit); all times exact. Returns the decoded view, the knowledge and
    /// the aircraft position.
    fn scene(second_pri: f64) -> (Decoded, Knowledge, V3) {
        let rx_geo = Geo {
            lat_deg: 52.0,
            lon_deg: 0.0,
            h_m: 50.0,
        };
        let alt_ft = 12_000;
        let a_geo = Geo {
            lat_deg: 52.12,
            lon_deg: 0.18,
            h_m: pressure_altitude_to_height_m(f64::from(alt_ft)),
        };
        let (rx, ac) = (to_ecef(rx_geo), to_ecef(a_geo));
        let ssrs = [
            ssr(
                "north",
                Geo {
                    lat_deg: 52.28,
                    lon_deg: 0.08,
                    h_m: 60.0,
                },
                4.0e-3,
                5.0,
                ac,
                0.10,
            ),
            ssr(
                "west",
                Geo {
                    lat_deg: 52.05,
                    lon_deg: -0.52,
                    h_m: 70.0,
                },
                second_pri,
                6.0,
                ac,
                0.20,
            ),
        ];
        let mode_c = gillham::encode_ft(alt_ft).expect("in range").bits;
        let mut interrogations = Vec::new();
        let mut replies = Vec::new();
        for (k, i) in ssrs.iter().enumerate() {
            let s = to_ecef(i.position);
            let (sr, sa, ar) = (s.minus(rx).norm(), s.minus(ac).norm(), ac.minus(rx).norm());
            let bearing = bearing_deg(s, ac);
            let mut t = 0.001 * (k as f64 + 1.0);
            let mut n = 0;
            while t < 0.35 {
                let mode = if n % 2 == 0 {
                    InterrogationMode::A
                } else {
                    InterrogationMode::C
                };
                let spacing = if n % 2 == 0 { 8e-6 } else { 21e-6 };
                let p1 = t + sr / C_M_S;
                interrogations.push(TimedInterrogation {
                    p1_s: p1,
                    p3_s: p1 + spacing,
                    mode,
                    snr: f64::INFINITY,
                    decoded: Interrogation {
                        p1_lead_s: p1,
                        p3_lead_s: p1 + spacing,
                        mode,
                        p1_amplitude: 1.0,
                        p3_amplitude: 1.0,
                        p2_amplitude: None,
                    },
                });
                let mut off = i.azimuth_deg_at(t) - bearing;
                off = (off + 180.0).rem_euclid(360.0) - 180.0;
                if off.abs() <= 1.3 {
                    let f1 = t + spacing + sa / C_M_S + 3e-6 + ar / C_M_S;
                    let code = if n % 2 == 0 { 0o4521 } else { mode_c };
                    replies.push(reply(f1, code));
                }
                // ±40 µs stagger.
                t += i.nominal_pri_s + [0.0, 40e-6, -40e-6][n % 3];
                n += 1;
            }
        }
        // Fruit: replies with no interrogation behind them, from a fixed LCG.
        let mut x: u64 = 0x2545_f491_4f6c_dd1d;
        for _ in 0..200 {
            x = x
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            let t = (x >> 11) as f64 / (1u64 << 53) as f64 * 0.35;
            replies.push(reply(t, (x >> 7) as u16 & 0o7777));
        }
        interrogations.sort_by(|a, b| a.p1_s.total_cmp(&b.p1_s));
        replies.sort_by(|a, b| a.f1_s.total_cmp(&b.f1_s));
        let knowledge = Knowledge {
            interrogators: ssrs.to_vec(),
            receivers: vec![Receiver {
                name: "rx".to_owned(),
                position: rx_geo,
                channels: Vec::new(),
            }],
        };
        let decoded = Decoded {
            interrogations,
            replies,
            uplink_pulses: 0,
            downlink_pulses: 0,
            uplink_rate_hz: 10e6,
            downlink_rate_hz: 10e6,
        };
        (decoded, knowledge, ac)
    }

    #[test]
    fn synthetic_bursts_give_one_fix_per_interrogator_within_budget() {
        let (decoded, knowledge, ac) = scene(2.326e-3);
        let r = locate(decoded, &knowledge, &Assumptions::default()).expect("locates");
        assert!(r.rejected.is_empty(), "{:?}", r.rejected);
        let names: Vec<&str> = r.fixes.iter().map(|f| f.interrogator.as_str()).collect();
        assert_eq!(names, ["north", "west"]);
        for f in &r.fixes {
            assert_eq!(f.squawk.as_deref(), Some("4521"));
            assert_eq!(f.pressure_altitude_ft, 12_000);
            assert!(!f.spi);
            // Exact times: only the beam-centre quantization remains (no jitter, no
            // edge randomness), well inside the declared σ.
            let e = f.ecef.minus(ac).norm();
            assert!(
                e < f.sigma_horizontal_m,
                "{} error {e} σ {}",
                f.interrogator,
                f.sigma_horizontal_m
            );
            assert!(f.sigma_horizontal_m > 10.0 && f.sigma_horizontal_m < 500.0);
        }
        // The fruit never forms a burst.
        assert_eq!(
            r.fixes.iter().map(|f| f.replies).sum::<usize>()
                + r.unassociated_replies
                + r.ambiguous_replies,
            r.decoded.replies.len()
        );
    }

    #[test]
    fn interrogators_with_indistinguishable_pris_are_reported_ambiguous() {
        // 4.1 ms is within 5 % of the other interrogator's 4.0 ms.
        let (decoded, knowledge, _) = scene(4.1e-3);
        let r = locate(decoded, &knowledge, &Assumptions::default()).expect("runs");
        assert!(r.fixes.is_empty(), "{:?}", r.fixes);
        assert_eq!(r.rejected.len(), 2);
        assert!(
            r.rejected
                .iter()
                .all(|b| b.reason == Rejection::AmbiguousInterrogator)
        );
    }

    #[test]
    fn two_points_with_one_azimuth_height_and_range_sum_are_ambiguous() {
        // Review case: an equatorial 40 km baseline; aircraft at FL100 10 km and 30 km
        // along it share the azimuth, the height and (nearly) the range sum.
        let s = to_ecef(Geo {
            lat_deg: 0.0,
            lon_deg: 0.0,
            h_m: 0.0,
        });
        let r = to_ecef(Geo {
            lat_deg: 0.0,
            lon_deg: 40e3 / 111_319.49,
            h_m: 0.0,
        });
        let h = pressure_altitude_to_height_m(10_000.0);
        let a = to_ecef(Geo {
            lat_deg: 0.0,
            lon_deg: 10e3 / 111_319.49,
            h_m: h,
        });
        let l = a.minus(s).norm() + a.minus(r).norm();
        assert_eq!(solve(s, r, 90.0, h, l), Err(Rejection::AmbiguousGeometry));
        // Across the baseline the range sum only grows along the beam: no point this
        // close, and exactly one with a longer range sum.
        assert_eq!(solve(s, r, 0.0, h, l), Err(Rejection::NoSolution));
        let p = solve(s, r, 0.0, h, l + 20e3).expect("unique");
        assert!((p.minus(s).norm() + p.minus(r).norm() - l - 20e3).abs() < 1e-3);
    }

    #[test]
    fn majority_vote() {
        let v = |x: &[&str]| x.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        assert_eq!(
            majority(&v(&["1200", "1200", "4521"])).as_deref(),
            Some("1200")
        );
        // A tie or a plurality is no identity.
        assert_eq!(majority(&v(&["1200", "4521"])), None);
        assert_eq!(
            majority(&v(&["1200", "1200", "4521", "4521", "7000"])),
            None
        );
        assert_eq!(majority(&[]), None);
    }
}
