//! Interrogation and reply decoding from measured half-amplitude pulse times.
//! Pulse positions follow ICAO Annex 10, Volume IV, §3.1.1.

use crate::pulses::Pulse;
use std::borrow::Cow;

/// A named information bit. The discriminant is its position in [`ReplyCode::bits`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CodeBit {
    /// A digit, weight 1.
    A1 = 9,
    /// A digit, weight 2.
    A2 = 10,
    /// A digit, weight 4.
    A4 = 11,
    /// B digit, weight 1.
    B1 = 6,
    /// B digit, weight 2.
    B2 = 7,
    /// B digit, weight 4.
    B4 = 8,
    /// C digit, weight 1.
    C1 = 3,
    /// C digit, weight 2.
    C2 = 4,
    /// C digit, weight 4.
    C4 = 5,
    /// D digit, weight 1.
    D1 = 0,
    /// D digit, weight 2.
    D2 = 1,
    /// D digit, weight 4.
    D4 = 2,
}

/// Twelve information bits, without framing, X or SPI.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ReplyCode {
    /// Bits 11 through 0 are A4 A2 A1 B4 B2 B1 C4 C2 C1 D4 D2 D1.
    /// For example, squawk 4321 is exactly `0o4321`.
    pub bits: u16,
}

impl ReplyCode {
    /// Whether the named information pulse is present.
    pub fn bit(&self, name: CodeBit) -> bool {
        self.bits & (1 << name as u8) != 0
    }

    /// Return the octal digits in A, B, C, D order.
    pub fn squawk_digits(&self) -> [u8; 4] {
        [9, 6, 3, 0].map(|shift| ((self.bits >> shift) & 7u16) as u8)
    }

    /// Four octal digits, including any leading zeros.
    pub fn squawk(&self) -> String {
        format!("{:04o}", self.bits & 0o7777)
    }

    /// Parse exactly four octal digits.
    pub fn from_squawk(s: &str) -> Option<Self> {
        if s.len() != 4 || !s.bytes().all(|c| matches!(c, b'0'..=b'7')) {
            return None;
        }
        Some(Self {
            bits: u16::from_str_radix(s, 8).ok()?,
        })
    }
}

/// Interrogation mode identified by leading-edge spacing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InterrogationMode {
    /// 8 µs spacing.
    A,
    /// 17 µs spacing.
    B,
    /// 21 µs spacing.
    C,
    /// 25 µs spacing.
    D,
}

/// A matched P1/P3 pair and optional side-lobe suppression pulse.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Interrogation {
    /// P1 leading edge in seconds from sample zero.
    pub p1_lead_s: f64,
    /// P3 leading edge in seconds from sample zero.
    pub p3_lead_s: f64,
    /// Mode indicated by the P1 to P3 spacing.
    pub mode: InterrogationMode,
    /// P1 magnitude in sample units.
    pub p1_amplitude: f64,
    /// P3 magnitude in sample units.
    pub p3_amplitude: f64,
    /// Magnitude of the P2 pulse near P1 + 2 µs, if present.
    pub p2_amplitude: Option<f64>,
}

/// Acceptance limits for 1030 MHz interrogations.
#[derive(Clone, Copy, Debug)]
pub struct InterrogationConfig {
    /// Allowed deviation from 0.8 µs in seconds.
    pub width_tolerance_s: f64,
    /// Allowed P1 to P3 spacing error in seconds.
    pub spacing_tolerance_s: f64,
    /// Maximum absolute P1 to P3 magnitude difference in dB.
    pub max_p1_p3_ratio_db: f64,
}

impl Default for InterrogationConfig {
    fn default() -> Self {
        Self {
            width_tolerance_s: 0.25e-6,
            spacing_tolerance_s: 0.2e-6,
            max_p1_p3_ratio_db: 6.0,
        }
    }
}

fn chronological(pulses: &[Pulse]) -> Cow<'_, [Pulse]> {
    if pulses.is_sorted_by(|a, b| a.lead_s <= b.lead_s) {
        return Cow::Borrowed(pulses);
    }
    let mut sorted = pulses.to_vec();
    sorted.sort_by(|a, b| a.lead_s.total_cmp(&b.lead_s));
    Cow::Owned(sorted)
}

// A few ulps cover rounding of absolute timestamps at inclusive boundaries.
fn slack(t: f64) -> f64 {
    4.0 * f64::EPSILON * t.abs()
}

fn window(pulses: &[Pulse], start: f64, end: f64) -> std::ops::Range<usize> {
    let first = pulses.partition_point(|p| p.lead_s < start - slack(start));
    let past = pulses.partition_point(|p| p.lead_s <= end + slack(end));
    first..past
}

fn width_ok(p: &Pulse, nominal: f64, tolerance: f64) -> bool {
    (p.width_s() - nominal).abs() <= tolerance + slack(p.trail_s)
}

fn comparable(a: f64, b: f64, ratio: f64) -> bool {
    a > 0.0 && b > 0.0 && a.max(b) <= ratio * a.min(b)
}

/// Greedily pair pulses by P1 time, choosing the closest nominal spacing.
/// P1 and P3 are consumed once. P2 is an independent observation.
pub fn find_interrogations(pulses: &[Pulse], cfg: &InterrogationConfig) -> Vec<Interrogation> {
    use InterrogationMode::*;
    let pulses = chronological(pulses);
    let ratio = libm::pow(10.0, cfg.max_p1_p3_ratio_db / 20.0);
    let width = |p: &Pulse| width_ok(p, 0.8e-6, cfg.width_tolerance_s);
    let mut used = vec![false; pulses.len()];
    let mut result = Vec::new();
    for (i, p1) in pulses.iter().enumerate() {
        if used[i] || !width(p1) {
            continue;
        }
        let mut best = None;
        for (mode, delay) in [(A, 8e-6), (B, 17e-6), (C, 21e-6), (D, 25e-6)] {
            let target = p1.lead_s + delay;
            let tol = cfg.spacing_tolerance_s;
            for j in window(&pulses, target - tol, target + tol) {
                let p3 = &pulses[j];
                if j <= i || used[j] || !width(p3) || !comparable(p1.amplitude, p3.amplitude, ratio)
                {
                    continue;
                }
                let error = (p3.lead_s - target).abs();
                if best.is_none_or(|(prev, _, _)| error < prev) {
                    best = Some((error, j, mode));
                }
            }
        }
        let Some((_, j, mode)) = best else { continue };
        used[i] = true;
        used[j] = true;
        let target = p1.lead_s + 2e-6;
        let p2_amplitude = pulses[window(&pulses, target - 0.15e-6, target + 0.15e-6)]
            .iter()
            .filter(|p| width(p))
            .min_by(|a, b| {
                (a.lead_s - target)
                    .abs()
                    .total_cmp(&(b.lead_s - target).abs())
            })
            .map(|p| p.amplitude);
        result.push(Interrogation {
            p1_lead_s: p1.lead_s,
            p3_lead_s: pulses[j].lead_s,
            mode,
            p1_amplitude: p1.amplitude,
            p3_amplitude: pulses[j].amplitude,
            p2_amplitude,
        });
    }
    result
}

/// A possible 1090 MHz reply, including ambiguous and contaminated frames.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Reply {
    /// F1 leading edge in seconds from sample zero.
    pub f1_lead_s: f64,
    /// F2 leading edge in seconds from sample zero.
    pub f2_lead_s: f64,
    /// Accepted information bits.
    pub code: ReplyCode,
    /// Whether a valid ident pulse followed F2.
    pub spi: bool,
    /// Whether a pulse occupied the reserved seventh slot, which also flags garble.
    pub x_pulse: bool,
    /// Extra, rejected or overlapped pulses contaminated this frame.
    pub garbled: bool,
    /// Mean magnitude of F1 and F2.
    pub amplitude: f64,
}

/// Acceptance limits for a transponder reply.
#[derive(Clone, Copy, Debug)]
pub struct ReplyConfig {
    /// Allowed deviation from 0.45 µs in seconds.
    pub width_tolerance_s: f64,
    /// Allowed deviation from 20.3 µs framing in seconds.
    pub framing_tolerance_s: f64,
    /// Allowed deviation from a nominal information or SPI position in seconds.
    pub slot_tolerance_s: f64,
    /// Maximum difference in dB between frames or from the framing mean.
    pub max_amplitude_ratio_db: f64,
    /// Pulses more than this many dB below the framing mean are ignored: too weak to
    /// be mistaken for, or to corrupt, a code pulse.
    pub ignore_below_db: f64,
}

impl Default for ReplyConfig {
    fn default() -> Self {
        Self {
            width_tolerance_s: 0.2e-6,
            framing_tolerance_s: 0.10e-6,
            slot_tolerance_s: 0.10e-6,
            max_amplitude_ratio_db: 6.0,
            ignore_below_db: 20.0,
        }
    }
}

/// Report every matching F1/F2 pair in leading-edge order, including phantoms.
/// Pulses can participate in multiple candidate frames.
///
/// Besides the local pulse-window test, a frame whose F1 lies inside an earlier
/// clean frame (from its F1 to its last pulse: F2 or SPI, plus 0.45 µs and the slot
/// tolerance) is marked `garbled`: it is either a phantom made of that reply's own
/// pulses (slot k and slot k + 14 are 20.3 µs apart, e.g. C2 and SPI) or a second
/// reply overlapping it. Frames are processed in F1 order and a frame marked this way
/// does not shadow later ones, so a clean reply after a phantom stays clean.
pub fn find_replies(pulses: &[Pulse], cfg: &ReplyConfig) -> Vec<Reply> {
    let mut frames = candidate_frames(pulses, cfg);
    frames.sort_by(|a, b| a.f1_lead_s.total_cmp(&b.f1_lead_s));
    let mut clean_end = f64::NEG_INFINITY;
    for r in &mut frames {
        if r.f1_lead_s < clean_end {
            r.garbled = true;
            continue;
        }
        if !r.garbled {
            let last = if r.spi {
                r.f2_lead_s + 4.35e-6
            } else {
                r.f2_lead_s
            };
            clean_end = last + 0.45e-6 + cfg.slot_tolerance_s;
        }
    }
    frames
}

fn candidate_frames(pulses: &[Pulse], cfg: &ReplyConfig) -> Vec<Reply> {
    let pulses = chronological(pulses);
    let ratio = libm::pow(10.0, cfg.max_amplitude_ratio_db / 20.0);
    let mut result = Vec::new();
    for (i, f1) in pulses.iter().enumerate() {
        if !width_ok(f1, 0.45e-6, cfg.width_tolerance_s) {
            continue;
        }
        let nominal = f1.lead_s + 20.3e-6;
        let tol = cfg.framing_tolerance_s;
        for j in window(&pulses, nominal - tol, nominal + tol) {
            let f2 = &pulses[j];
            if j > i
                && width_ok(f2, 0.45e-6, cfg.width_tolerance_s)
                && comparable(f1.amplitude, f2.amplitude, ratio)
            {
                result.push(decode_frame(&pulses, i, j, cfg, ratio));
            }
        }
    }
    result
}

fn decode_frame(pulses: &[Pulse], i: usize, j: usize, cfg: &ReplyConfig, ratio: f64) -> Reply {
    use CodeBit::*;
    const SLOTS: [Option<CodeBit>; 13] = [
        Some(C1),
        Some(A1),
        Some(C2),
        Some(A2),
        Some(C4),
        Some(A4),
        None,
        Some(B1),
        Some(D1),
        Some(B2),
        Some(D2),
        Some(B4),
        Some(D4),
    ];
    let f1 = pulses[i];
    let f2 = pulses[j];
    let spi_time = f2.lead_s + 4.35e-6;
    let mut reply = Reply {
        f1_lead_s: f1.lead_s,
        f2_lead_s: f2.lead_s,
        code: ReplyCode::default(),
        spi: false,
        x_pulse: false,
        garbled: f1.overlapped || f2.overlapped,
        amplitude: (f1.amplitude + f2.amplitude) / 2.0,
    };
    for k in window(pulses, f1.lead_s - 0.5e-6, spi_time + 0.5e-6) {
        if k == i || k == j {
            continue;
        }
        let p = &pulses[k];
        if p.amplitude < reply.amplitude * libm::pow(10.0, -cfg.ignore_below_db / 20.0) {
            continue;
        }
        reply.garbled |= p.overlapped;
        let valid = width_ok(p, 0.45e-6, cfg.width_tolerance_s)
            && comparable(p.amplitude, reply.amplitude, ratio);
        let near = |t: f64| (p.lead_s - t).abs() <= cfg.slot_tolerance_s + slack(t);
        if near(spi_time) && valid && !reply.spi {
            reply.spi = true;
            continue;
        }
        let slot = ((p.lead_s - f1.lead_s) / 1.45e-6).round() as usize;
        if (1..=13).contains(&slot) && near(f1.lead_s + slot as f64 * 1.45e-6) {
            if let Some(bit) = SLOTS[slot - 1] {
                if valid && !reply.code.bit(bit) {
                    reply.code.bits |= 1 << bit as u8;
                    continue;
                }
            } else {
                reply.x_pulse = true;
            }
        }
        // Includes duplicates, the reserved X position and rejected slot pulses.
        reply.garbled = true;
    }
    reply
}
