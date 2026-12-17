//! SSR Mode A/C pulse layouts (contracts §17.1).
//!
//! Interrogations (P1, P2, P3) and replies (F1, the twelve code pulses, F2, SPI) as
//! trains of linear-edged pulses. Every time is an integer picosecond offset from the
//! emission time, where the first pulse's rise starts.
//!
//! **Timing reference.** The standard specifies positions and durations at the
//! half-amplitude (half-voltage) points of the edges. A pulse whose half-amplitude
//! leading edge is at `p` and whose half-amplitude duration is `w`, with linear rise
//! `r` and fall `f`, starts to rise at `p − r/2` and starts to fall at `p + w − f/2`.
//! All pulses of one train share `r` and `f`, so the spacing of their rise starts is
//! exactly the specified spacing of their half-amplitude leading edges. The fall start
//! is computed as `start + ⌊(r + 2w − f)/2⌋`, within ½ ps of the exact value.
//!
//! **Sources.** ICAO Annex 10, Volume IV (Surveillance and Collision Avoidance Systems),
//! Chapter 3, §3.1.1 "Systems having Mode A and Mode C capabilities only". Paragraph
//! numbers follow the editions consulted for this module; check them against the
//! edition in force. Rise and fall defaults are typical values inside the specified
//! ranges.

/// One picosecond-exact linear-edged pulse, relative to the emission time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinearPulse {
    /// Start of the rising edge, ps (≥ 0).
    pub start_ps: i64,
    /// Rise duration, ps.
    pub rise_ps: i64,
    /// Start of the falling edge, ps (≥ `start_ps + rise_ps`).
    pub fall_start_ps: i64,
    /// Fall duration, ps.
    pub fall_ps: i64,
    /// Relative field amplitude (1 = the emission's peak power).
    pub amplitude: f32,
}

impl LinearPulse {
    /// The half-amplitude point of the leading edge, ps ×2 (exact).
    pub fn lead_half_x2(&self) -> i64 {
        2 * self.start_ps + self.rise_ps
    }

    /// The half-amplitude duration, ps ×2 (exact).
    pub fn duration_half_x2(&self) -> i64 {
        (2 * self.fall_start_ps + self.fall_ps) - (2 * self.start_ps + self.rise_ps)
    }

    /// End of the falling edge, ps.
    pub fn end_ps(&self) -> i64 {
        self.fall_start_ps + self.fall_ps
    }
}

const US: i64 = 1_000_000;
const NS: i64 = 1_000;

/// P1, P2 and P3 half-amplitude duration: 0.8 ± 0.1 µs (Annex 10 Vol IV 3.1.1.4,
/// interrogation and control transmission pulse shapes).
pub const INTERROGATION_PULSE_PS: i64 = 800 * NS;
/// P1 → P2 spacing: 2.0 ± 0.15 µs (Annex 10 Vol IV 3.1.1.5, side-lobe suppression
/// control transmission).
pub const P1_P2_PS: i64 = 2 * US;
/// P1 → P3 spacing in Mode A: 8 ± 0.2 µs (Annex 10 Vol IV 3.1.1.4, interrogation
/// modes).
pub const MODE_A_P1_P3_PS: i64 = 8 * US;
/// P1 → P3 spacing in Mode C: 21 ± 0.2 µs (Annex 10 Vol IV 3.1.1.4).
pub const MODE_C_P1_P3_PS: i64 = 21 * US;
/// Tolerance on P1 → P3 within which a transponder accepts the mode: ±0.2 µs (Annex
/// 10 Vol IV 3.1.1.4, interrogation pulse spacing).
pub const P1_P3_TOLERANCE_PS: i64 = 200 * NS;
/// Interrogation edges: rise 0.05–0.1 µs, decay 0.05–0.2 µs (Annex 10 Vol IV
/// 3.1.1.4). Default rise.
pub const INTERROGATION_RISE_PS: i64 = 75 * NS;
/// Default interrogation decay (inside 0.05–0.2 µs).
pub const INTERROGATION_FALL_PS: i64 = 100 * NS;

/// Reply pulse half-amplitude duration: 0.45 ± 0.1 µs (Annex 10 Vol IV 3.1.1.6.4,
/// reply pulse shape).
pub const REPLY_PULSE_PS: i64 = 450 * NS;
/// Reply edges: rise 0.05–0.1 µs, decay 0.05–0.2 µs (Annex 10 Vol IV 3.1.1.6.4).
/// Default rise.
pub const REPLY_RISE_PS: i64 = 75 * NS;
/// Default reply decay (inside 0.05–0.2 µs).
pub const REPLY_FALL_PS: i64 = 100 * NS;
/// F1 → F2 spacing: 20.3 ± 0.1 µs (Annex 10 Vol IV 3.1.1.6.1, framing pulses).
pub const F1_F2_PS: i64 = 20_300 * NS;
/// Information-pulse grid: positions in increments of 1.45 µs from F1 (Annex 10 Vol IV
/// 3.1.1.6.2, information pulses).
pub const CODE_GRID_PS: i64 = 1_450 * NS;
/// SPI: 4.35 µs after F2, in Mode A replies only (Annex 10 Vol IV 3.1.1.6.3).
pub const F2_SPI_PS: i64 = 4_350 * NS;
/// Reply delay: 3.0 ± 0.5 µs from the half-amplitude leading edge of P3 to that of F1
/// (Annex 10 Vol IV 3.1.1.7.10, reply delay and jitter).
pub const REPLY_DELAY_PS: i64 = 3 * US;
/// Reply-delay tolerance: ±0.5 µs (Annex 10 Vol IV 3.1.1.7.10).
pub const REPLY_DELAY_TOLERANCE_PS: i64 = 500 * NS;
/// Largest total jitter of the reply group relative to P3: 0.1 µs (Annex 10 Vol IV
/// 3.1.1.7.10).
pub const REPLY_JITTER_MAX_PS: i64 = 100 * NS;
/// Suppression after a P1–P2 pair: 35 ± 10 µs (Annex 10 Vol IV 3.1.1.7, side-lobe
/// suppression characteristics; quoted in ICAO APAC SURICG-9 IP05).
pub const SUPPRESSION_PS: i64 = 35 * US;
/// Upper limit of the dead time after a reply: it ends no later than 125 µs after the
/// last reply pulse (Annex 10 Vol IV 3.1.1.7, transponder dead time).
pub const DEAD_TIME_MAX_PS: i64 = 125 * US;
/// A transponder replies to ≥ 90 % of interrogations whose P1 exceeds P2 by 9 dB or
/// more and is suppressed when P2 ≥ P1 (Annex 10 Vol IV 3.1.1.7, side-lobe suppression
/// characteristics).
pub const SLS_REPLY_MARGIN_DB: f64 = 9.0;
/// Default minimum triggering level, −74 dBm at the antenna end of the transmission
/// line. The standard's MTL is nominally −71 dBm with limits −69 to −77 dBm (Annex 10
/// Vol IV 3.1.1.7, receiver sensitivity; also FAA TSO-C74c); typical equipment is more
/// sensitive than nominal (14 CFR 43 App. F tests −73 ± 4 dBm), hence −74 dBm.
pub const MTL_DBM: f64 = -74.0;
/// Interrogation carrier: 1030 ± 0.2 MHz (Annex 10 Vol IV 3.1.1.1).
pub const INTERROGATION_CARRIER_HZ: f64 = 1.030e9;
/// Interrogation carrier tolerance: ±0.2 MHz (Annex 10 Vol IV 3.1.1.1).
pub const INTERROGATION_CARRIER_TOLERANCE_HZ: f64 = 0.2e6;
/// Reply carrier: 1090 ± 3 MHz (Annex 10 Vol IV 3.1.1.2).
pub const REPLY_CARRIER_HZ: f64 = 1.090e9;
/// Reply carrier tolerance: ±3 MHz (Annex 10 Vol IV 3.1.1.2).
pub const REPLY_CARRIER_TOLERANCE_HZ: f64 = 3.0e6;

/// The longest reply from F1's rise start: SPI's leading edge at 24.65 µs plus a pulse
/// and the longest edges this module accepts (1 µs).
pub const MAX_REPLY_SPAN_PS: i64 = F1_F2_PS + F2_SPI_PS + REPLY_PULSE_PS + 2 * US;
/// The longest interrogation (Mode C) from P1's rise start, with the same allowance.
pub const MAX_INTERROGATION_SPAN_PS: i64 = MODE_C_P1_P3_PS + INTERROGATION_PULSE_PS + 2 * US;

/// Interrogation mode (Mode A/C only).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Mode {
    /// Identity (P1 → P3 8 µs).
    A,
    /// Altitude (P1 → P3 21 µs).
    C,
}

impl Mode {
    /// The nominal P1 → P3 spacing, ps.
    pub fn p1_p3_ps(self) -> i64 {
        match self {
            Self::A => MODE_A_P1_P3_PS,
            Self::C => MODE_C_P1_P3_PS,
        }
    }

    /// The mode whose spacing is within [`P1_P3_TOLERANCE_PS`] of `spacing_ps`.
    pub fn from_spacing(spacing_ps: i64) -> Option<Self> {
        [Self::A, Self::C]
            .into_iter()
            .find(|m| (spacing_ps - m.p1_p3_ps()).abs() <= P1_P3_TOLERANCE_PS)
    }

    /// `"A"` or `"C"`.
    pub fn name(self) -> &'static str {
        match self {
            Self::A => "A",
            Self::C => "C",
        }
    }
}

/// Linear edge durations shared by every pulse of a train.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Edges {
    /// Rise, ps.
    pub rise_ps: i64,
    /// Fall, ps.
    pub fall_ps: i64,
}

impl Edges {
    /// Default interrogation edges.
    pub const INTERROGATION: Self = Self {
        rise_ps: INTERROGATION_RISE_PS,
        fall_ps: INTERROGATION_FALL_PS,
    };
    /// Default reply edges.
    pub const REPLY: Self = Self {
        rise_ps: REPLY_RISE_PS,
        fall_ps: REPLY_FALL_PS,
    };

    /// Checks that a pulse of half-amplitude duration `duration_ps` can carry these
    /// edges: both 0 to 1 µs and `(rise + fall)/2 ≤ duration`, so the rise ends before
    /// the fall starts.
    pub fn check(self, duration_ps: i64) -> Result<(), &'static str> {
        if !(0..=US).contains(&self.rise_ps) || !(0..=US).contains(&self.fall_ps) {
            return Err("pulse edges must be 0 to 1 µs");
        }
        if self.rise_ps + self.fall_ps > 2 * duration_ps {
            return Err("rise + fall must be at most twice the half-amplitude pulse duration");
        }
        Ok(())
    }

    /// A pulse whose rise starts at `start_ps` with half-amplitude duration
    /// `duration_ps`.
    fn pulse(self, start_ps: i64, duration_ps: i64, amplitude: f32) -> LinearPulse {
        LinearPulse {
            start_ps,
            rise_ps: self.rise_ps,
            fall_start_ps: start_ps + (self.rise_ps + 2 * duration_ps - self.fall_ps).div_euclid(2),
            fall_ps: self.fall_ps,
            amplitude,
        }
    }
}

/// P1 and P3 (radiated on the sum pattern), P1's rise starting at 0.
pub fn interrogation_sum(mode: Mode, edges: Edges) -> Result<[LinearPulse; 2], &'static str> {
    edges.check(INTERROGATION_PULSE_PS)?;
    Ok([
        edges.pulse(0, INTERROGATION_PULSE_PS, 1.0),
        edges.pulse(mode.p1_p3_ps(), INTERROGATION_PULSE_PS, 1.0),
    ])
}

/// P2 (radiated on the control pattern), on the same time origin as
/// [`interrogation_sum`].
pub fn interrogation_control(edges: Edges) -> Result<LinearPulse, &'static str> {
    edges.check(INTERROGATION_PULSE_PS)?;
    Ok(edges.pulse(P1_P2_PS, INTERROGATION_PULSE_PS, 1.0))
}

/// The twelve information bits of a reply (Annex 10 Vol IV 3.1.1.6.2). In Mode A they
/// carry the identity code ABCD (each digit octal, weight 4-2-1); in Mode C the Gillham
/// altitude code in the same positions.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[allow(missing_docs)] // Field names are the standard pulse designations.
pub struct ReplyBits {
    pub a1: bool,
    pub a2: bool,
    pub a4: bool,
    pub b1: bool,
    pub b2: bool,
    pub b4: bool,
    pub c1: bool,
    pub c2: bool,
    pub c4: bool,
    pub d1: bool,
    pub d2: bool,
    pub d4: bool,
}

/// The information-pulse positions after F1, in units of [`CODE_GRID_PS`] (Annex 10
/// Vol IV 3.1.1.6.2): C1 1, A1 2, C2 3, A2 4, C4 5, A4 6, (X 7, not transmitted),
/// B1 8, D1 9, B2 10, D2 11, B4 12, D4 13; F2 is at 14.
pub const CODE_SLOTS: [(&str, u8); 12] = [
    ("C1", 1),
    ("A1", 2),
    ("C2", 3),
    ("A2", 4),
    ("C4", 5),
    ("A4", 6),
    ("B1", 8),
    ("D1", 9),
    ("B2", 10),
    ("D2", 11),
    ("B4", 12),
    ("D4", 13),
];

impl ReplyBits {
    /// The identity code from four octal digits as a number `0o0000..=0o7777`
    /// (A is the most significant digit), or `None` if it is out of range.
    pub fn from_squawk(code: u16) -> Option<Self> {
        if code > 0o7777 {
            return None;
        }
        let digit = |shift: u16| (code >> shift) & 7;
        let (a, b, c, d) = (digit(9), digit(6), digit(3), digit(0));
        Some(Self {
            a1: a & 1 != 0,
            a2: a & 2 != 0,
            a4: a & 4 != 0,
            b1: b & 1 != 0,
            b2: b & 2 != 0,
            b4: b & 4 != 0,
            c1: c & 1 != 0,
            c2: c & 2 != 0,
            c4: c & 4 != 0,
            d1: d & 1 != 0,
            d2: d & 2 != 0,
            d4: d & 4 != 0,
        })
    }

    /// The bits as an identity number `0o0000..=0o7777` (A most significant).
    pub fn squawk(self) -> u16 {
        let digit =
            |b1: bool, b2: bool, b4: bool| u16::from(b1) | u16::from(b2) << 1 | u16::from(b4) << 2;
        digit(self.a1, self.a2, self.a4) << 9
            | digit(self.b1, self.b2, self.b4) << 6
            | digit(self.c1, self.c2, self.c4) << 3
            | digit(self.d1, self.d2, self.d4)
    }

    /// The bit in slot order ([`CODE_SLOTS`]).
    pub fn slots(self) -> [bool; 12] {
        [
            self.c1, self.a1, self.c2, self.a2, self.c4, self.a4, self.b1, self.d1, self.b2,
            self.d2, self.b4, self.d4,
        ]
    }

    /// The bits from slot order ([`CODE_SLOTS`]).
    pub fn from_slots(s: [bool; 12]) -> Self {
        Self {
            c1: s[0],
            a1: s[1],
            c2: s[2],
            a2: s[3],
            c4: s[4],
            a4: s[5],
            b1: s[6],
            d1: s[7],
            b2: s[8],
            d2: s[9],
            b4: s[10],
            d4: s[11],
        }
    }
}

/// A reply: F1 (rise at 0), the code pulses that are set, F2, and SPI when `spi`.
pub fn reply(bits: ReplyBits, spi: bool, edges: Edges) -> Result<Vec<LinearPulse>, &'static str> {
    edges.check(REPLY_PULSE_PS)?;
    let mut out = vec![edges.pulse(0, REPLY_PULSE_PS, 1.0)];
    for ((_, slot), on) in CODE_SLOTS.iter().zip(bits.slots()) {
        if on {
            out.push(edges.pulse(i64::from(*slot) * CODE_GRID_PS, REPLY_PULSE_PS, 1.0));
        }
    }
    out.push(edges.pulse(F1_F2_PS, REPLY_PULSE_PS, 1.0));
    if spi {
        out.push(edges.pulse(F1_F2_PS + F2_SPI_PS, REPLY_PULSE_PS, 1.0));
    }
    Ok(out)
}

/// Reads a reply back from its pulses' leading-edge half-amplitude points (the
/// inverse of [`reply`], for tests and truth checks): the first pulse is F1, a pulse
/// 20.3 µs later must be F2, and every other pulse must sit on the 1.45 µs grid within
/// `tolerance_ps`. Returns the bits and whether SPI is present.
pub fn decode_reply(pulses: &[LinearPulse], tolerance_ps: i64) -> Option<(ReplyBits, bool)> {
    let f1 = pulses.first()?.lead_half_x2();
    let mut slots = [false; 12];
    let (mut f2, mut spi) = (false, false);
    for p in &pulses[1..] {
        let rel = p.lead_half_x2() - f1;
        let near = |target: i64| (rel - 2 * target).abs() <= 2 * tolerance_ps;
        if near(F1_F2_PS) {
            f2 = true;
        } else if near(F1_F2_PS + F2_SPI_PS) {
            spi = true;
        } else {
            let i = CODE_SLOTS
                .iter()
                .position(|(_, s)| near(i64::from(*s) * CODE_GRID_PS))?;
            slots[i] = true;
        }
    }
    f2.then_some((ReplyBits::from_slots(slots), spi))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interrogation_pulses_sit_at_the_standard_half_amplitude_points() {
        for (mode, p3) in [(Mode::A, 8_000_000), (Mode::C, 21_000_000)] {
            for edges in [
                Edges::INTERROGATION,
                Edges {
                    rise_ps: 50_000,
                    fall_ps: 200_000,
                },
                Edges {
                    rise_ps: 0,
                    fall_ps: 0,
                },
            ] {
                let [p1, p3p] = interrogation_sum(mode, edges).unwrap();
                let p2 = interrogation_control(edges).unwrap();
                assert_eq!(p1.start_ps, 0);
                // Spacings between half-amplitude leading edges.
                assert_eq!(p3p.lead_half_x2() - p1.lead_half_x2(), 2 * p3);
                assert_eq!(p2.lead_half_x2() - p1.lead_half_x2(), 2 * 2_000_000);
                for p in [p1, p2, p3p] {
                    // 0.8 µs between half-amplitude points, within the ½ ps rounding.
                    assert!((p.duration_half_x2() - 1_600_000).abs() <= 1, "{p:?}");
                    assert!(p.fall_start_ps >= p.start_ps + p.rise_ps);
                }
                assert_eq!(Mode::from_spacing(p3), Some(mode));
            }
        }
        assert_eq!(Mode::from_spacing(8_200_000), Some(Mode::A));
        assert_eq!(Mode::from_spacing(8_200_001), None);
        assert_eq!(Mode::from_spacing(17_000_000), None); // Mode B is not Mode A/C.
        assert!(
            interrogation_sum(
                Mode::A,
                Edges {
                    rise_ps: 1_000_000,
                    fall_ps: 700_000
                }
            )
            .is_err()
        );
        assert!(
            interrogation_sum(
                Mode::A,
                Edges {
                    rise_ps: -1,
                    fall_ps: 0
                }
            )
            .is_err()
        );
    }

    #[test]
    fn reply_pulses_follow_the_standard_grid() {
        let bits = ReplyBits::from_squawk(0o7777).unwrap();
        let r = reply(bits, true, Edges::REPLY).unwrap();
        // F1, 12 code pulses, F2, SPI.
        assert_eq!(r.len(), 15);
        let f1 = r[0].lead_half_x2();
        let rel: Vec<i64> = r.iter().map(|p| (p.lead_half_x2() - f1) / 2).collect();
        assert_eq!(
            rel,
            vec![
                0, 1_450_000, 2_900_000, 4_350_000, 5_800_000, 7_250_000, 8_700_000, 11_600_000,
                13_050_000, 14_500_000, 15_950_000, 17_400_000, 18_850_000, 20_300_000, 24_650_000
            ]
        );
        for p in &r {
            assert!((p.duration_half_x2() - 900_000).abs() <= 1);
        }
        // No pulse in the X position (10.15 µs).
        assert!(!rel.contains(&10_150_000));
        let none = reply(ReplyBits::default(), false, Edges::REPLY).unwrap();
        assert_eq!(none.len(), 2);
        assert_eq!(
            none[1].lead_half_x2() - none[0].lead_half_x2(),
            2 * 20_300_000
        );
    }

    /// Each code bit alone, against positions written out from the standard's reply
    /// layout (F1, C1 A1 C2 A2 C4 A4 X B1 D1 B2 D2 B4 D4, F2 on a 1.45 µs grid), not
    /// from [`CODE_SLOTS`]: a permutation shared by encoder and decoder fails here.
    #[test]
    fn each_code_bit_alone_sits_at_its_standard_position() {
        type Set = fn(&mut ReplyBits);
        let table: [(Set, i64); 12] = [
            (|b| b.c1 = true, 1_450_000),
            (|b| b.a1 = true, 2_900_000),
            (|b| b.c2 = true, 4_350_000),
            (|b| b.a2 = true, 5_800_000),
            (|b| b.c4 = true, 7_250_000),
            (|b| b.a4 = true, 8_700_000),
            (|b| b.b1 = true, 11_600_000),
            (|b| b.d1 = true, 13_050_000),
            (|b| b.b2 = true, 14_500_000),
            (|b| b.d2 = true, 15_950_000),
            (|b| b.b4 = true, 17_400_000),
            (|b| b.d4 = true, 18_850_000),
        ];
        for (set, at) in table {
            let mut bits = ReplyBits::default();
            set(&mut bits);
            let r = reply(bits, false, Edges::REPLY).unwrap();
            assert_eq!(r.len(), 3);
            assert_eq!(
                r[1].lead_half_x2() - r[0].lead_half_x2(),
                2 * at,
                "{bits:?}"
            );
        }
        // Squawk digits map to A4A2A1 B4B2B1 C4C2C1 D4D2D1: 4000 is A4, 0040 is C4.
        let only = |code: u16| ReplyBits::from_squawk(code).unwrap();
        assert_eq!(
            only(0o4000),
            ReplyBits {
                a4: true,
                ..ReplyBits::default()
            }
        );
        assert_eq!(
            only(0o0200),
            ReplyBits {
                b2: true,
                ..ReplyBits::default()
            }
        );
        assert_eq!(
            only(0o0040),
            ReplyBits {
                c4: true,
                ..ReplyBits::default()
            }
        );
        assert_eq!(
            only(0o0001),
            ReplyBits {
                d1: true,
                ..ReplyBits::default()
            }
        );
    }

    #[test]
    fn squawks_round_trip_through_pulse_positions() {
        for code in [
            0o0000, 0o7700, 0o1200, 0o7500, 0o4321, 0o0001, 0o7777, 0o2345,
        ] {
            let bits = ReplyBits::from_squawk(code).unwrap();
            assert_eq!(bits.squawk(), code);
            for spi in [false, true] {
                let r = reply(bits, spi, Edges::REPLY).unwrap();
                assert_eq!(decode_reply(&r, 1_000), Some((bits, spi)));
            }
        }
        // 1200: A1 and B2 only, in slots 2 and 10.
        let b = ReplyBits::from_squawk(0o1200).unwrap();
        assert_eq!(
            b,
            ReplyBits {
                a1: true,
                b2: true,
                ..ReplyBits::default()
            }
        );
        assert!(ReplyBits::from_squawk(0o10000).is_none());
        // A stray pulse off the grid does not decode.
        let mut r = reply(b, false, Edges::REPLY).unwrap();
        r.push(Edges::REPLY.pulse(10_150_000, REPLY_PULSE_PS, 1.0));
        assert_eq!(decode_reply(&r, 1_000), None);
    }
}
