//! The GPS L1 C/A signal of one satellite: C/A code ⊕ LNAV message (contracts §33).
//!
//! Sections and tables are those of IS-GPS-200N.
//!
//! - [`ca_code`]: the 1023-chip Gold codes of PRN 1 to 32 (3.3.2.3, Table 3-Ia).
//! - [`Lnav`]: the 50 bit/s legacy navigation message (Appendix II, 20.3): 30 s frames
//!   of five 300-bit subframes, encoded from message integers.
//! - [`L1ca`]: the ±1 chip stream as a [`ContinuousSource`] with one sample per chip.
//!   A chip lasts a whole sample, so the resampling kernel supplies the rectangular
//!   chip, the satellite's band limit and the receiver's response
//!   ([`crate::continuous::ResampleKernel::build_chips`]).

use crate::continuous::ContinuousSource;

/// C/A code rate, chips/s (3.3.2.3).
pub const CHIP_RATE_HZ: u64 = 1_023_000;
/// Chips in one code period of 1 ms.
pub const CODE_CHIPS: u64 = 1023;
/// L1 carrier, µHz (3.3.1.1: 1575.42 MHz).
pub const L1_UHZ: i64 = 1_575_420_000_000_000;
/// Chips in one message bit of 20 ms.
pub const BIT_CHIPS: u64 = 20 * CODE_CHIPS;
/// Chips in one 300-bit, 6 s subframe.
pub const SUBFRAME_CHIPS: u64 = 300 * BIT_CHIPS;
/// Subframe length, seconds.
pub const SUBFRAME_S: i64 = 6;
/// Seconds in a GPS week.
const WEEK_S: i64 = 604_800;

/// G2 output taps per PRN (Table 3-Ia, "Code phase selection, G2 taps").
const G2_TAPS: [(u32, u32); 32] = [
    (2, 6),
    (3, 7),
    (4, 8),
    (5, 9),
    (1, 9),
    (2, 10),
    (1, 8),
    (2, 9),
    (3, 10),
    (2, 3),
    (3, 4),
    (5, 6),
    (6, 7),
    (7, 8),
    (8, 9),
    (9, 10),
    (1, 4),
    (2, 5),
    (3, 6),
    (4, 7),
    (5, 8),
    (6, 9),
    (1, 3),
    (4, 6),
    (5, 7),
    (6, 8),
    (7, 9),
    (8, 10),
    (1, 6),
    (2, 7),
    (3, 8),
    (4, 9),
];

/// The C/A code of `prn` (1 to 32) as logic levels, first chip first: G1 ⊕ G2i with
/// G1 = 1 + X³ + X¹⁰ and G2 = 1 + X² + X³ + X⁶ + X⁸ + X⁹ + X¹⁰, both registers starting
/// at all ones (3.3.2.3, Figures 3-8 to 3-10).
pub fn ca_code(prn: u8) -> Option<[u8; CODE_CHIPS as usize]> {
    let (a, b) = *G2_TAPS.get(usize::from(prn).checked_sub(1)?)?;
    // Stage k of a register is bit k − 1.
    let (mut g1, mut g2) = (0x3ff_u32, 0x3ff_u32);
    let tap = |r: u32, stage: u32| (r >> (stage - 1)) & 1;
    let mut out = [0; CODE_CHIPS as usize];
    for chip in &mut out {
        *chip = (tap(g1, 10) ^ tap(g2, a) ^ tap(g2, b)) as u8;
        let f1 = tap(g1, 3) ^ tap(g1, 10);
        let f2 = [2, 3, 6, 8, 9, 10]
            .iter()
            .fold(0, |f, &stage| f ^ tap(g2, stage));
        g1 = (g1 << 1 | f1) & 0x3ff;
        g2 = (g2 << 1 | f2) & 0x3ff;
    }
    Some(out)
}

/// Clock and ephemeris data as message integers (Tables 20-I and 20-III), and when the
/// set is transmitted. Signed fields hold their value, not their bit pattern.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[allow(missing_docs)] // The fields are the parameters of the two tables, by name.
pub struct ClockEphemeris {
    /// Start of transmission, GPS seconds since 1980, a multiple of 30.
    pub from_gps_s: i64,
    pub codes_on_l2: i64,
    pub ura_index: i64,
    pub health: i64,
    pub iodc: i64,
    pub l2p_flag: i64,
    pub tgd: i64,
    pub toc: i64,
    pub af2: i64,
    pub af1: i64,
    pub af0: i64,
    pub iode: i64,
    pub crs: i64,
    pub delta_n: i64,
    pub m0: i64,
    pub cuc: i64,
    pub e: i64,
    pub cus: i64,
    pub sqrt_a: i64,
    pub toe: i64,
    pub fit_flag: i64,
    pub cic: i64,
    pub omega0: i64,
    pub cis: i64,
    pub i0: i64,
    pub crc: i64,
    pub omega: i64,
    pub omega_dot: i64,
    pub idot: i64,
}

/// Ionospheric and UTC parameters of subframe 4 page 18 as message integers (Tables
/// 20-IX and 20-X). Weeks are continuous; the message carries them modulo 256.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct IonoUtc {
    /// Klobuchar amplitude coefficients.
    pub alpha: [i64; 4],
    /// Klobuchar period coefficients.
    pub beta: [i64; 4],
    /// A₀.
    pub a0: i64,
    /// A₁.
    pub a1: i64,
    /// t_ot.
    pub tot: i64,
    /// WN_t.
    pub wnt: i64,
    /// Δt_LS.
    pub dt_ls: i64,
    /// WN_LSF.
    pub wn_lsf: i64,
    /// DN.
    pub dn: i64,
    /// Δt_LSF.
    pub dt_lsf: i64,
}

/// The message of one satellite.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Lnav {
    /// Clock and ephemeris sets in order of [`ClockEphemeris::from_gps_s`], not empty.
    pub sets: Vec<ClockEphemeris>,
    /// Subframe 4 page 18.
    pub iono_utc: IonoUtc,
    /// Six-bit health of PRN 1 to 32 for the almanac health pages.
    pub health: [u8; 32],
}

/// The 24 data bits of ten words while a subframe is assembled.
struct Words([u32; 10]);

impl Words {
    /// Writes the low `bits` bits of `value` (two's complement) at bit `first` of
    /// `word`, both counted from 1 as in Figure 20-1.
    fn put(&mut self, word: usize, first: u32, bits: u32, value: i64) {
        let mask = (1_u32 << bits) - 1;
        self.0[word - 1] |= (value as u32 & mask) << (25 - first - bits);
    }

    /// A `bits`-bit value whose most significant part is at bit `first` of `word` up to
    /// its bit 24, and the rest at the start of the next word.
    fn split(&mut self, word: usize, first: u32, bits: u32, value: i64) {
        let low = bits - (25 - first);
        self.put(word, first, 25 - first, value >> low);
        self.put(word + 1, 1, low, value);
    }

    /// Alternating ones and zeros, a one first, from bit `first` of `word` to the end of
    /// the data (word 10 bit 22). Each word starts again with a one.
    fn alternate(&mut self, word: usize, first: u32) {
        for w in word..=10 {
            let start = if w == word { first } else { 1 };
            let end = if w == 10 { 22 } else { 24 };
            for (i, bit) in (start..=end).enumerate() {
                self.put(w, bit, 1, i64::from(i % 2 == 0));
            }
        }
    }

    /// The transmitted words: parity (Table 20-XIV) from D29* = D30* = 0, which every
    /// subframe's last word leaves, and bits 23 and 24 of words 2 and 10 chosen so that
    /// their parity ends in zeros (20.3.3.2).
    fn encode(self) -> [u32; 10] {
        let mut out = [0; 10];
        let (mut d29, mut d30) = (0, 0);
        for (i, (word, mut data)) in out.iter_mut().zip(self.0).enumerate() {
            if i == 1 || i == 9 {
                // D29 depends on d24 and not on d23, D30 on both.
                data |= parity(data, d29, d30) >> 1 & 1;
                data |= (parity(data, d29, d30) & 1) << 1;
            }
            let p = parity(data, d29, d30);
            let sent = if d30 == 1 { !data & 0xff_ffff } else { data };
            *word = sent << 6 | p;
            (d29, d30) = (p >> 1 & 1, p & 1);
        }
        out
    }
}

/// Parity bits D25 to D30 of 24 data bits after a word that ended in `d29`, `d30`
/// (Table 20-XIV). Bit 23 of a mask is data bit d1.
fn parity(data: u32, d29: u32, d30: u32) -> u32 {
    const MASKS: [(u32, bool); 6] = [
        (0b1110_1100_0111_1100_1101_0010, false),
        (0b0111_0110_0011_1110_0110_1001, true),
        (0b1011_1011_0001_1111_0011_0100, false),
        (0b0101_1101_1000_1111_1001_1010, true),
        (0b1010_1110_1100_0111_1100_1101, true),
        (0b0010_1101_1110_1010_0010_0111, false),
    ];
    MASKS.iter().fold(0, |p, &(mask, with_d30)| {
        let star = if with_d30 { d30 } else { d29 };
        p << 1 | ((data & mask).count_ones() & 1 ^ star)
    })
}

/// Subframe 4 pages that repeat a reserved page id, with that id (Table 20-V).
const RESERVED_PAGES: [(i64, i64); 14] = [
    (1, 57),
    (6, 57),
    (11, 57),
    (12, 62),
    (14, 53),
    (15, 54),
    (16, 57),
    (19, 58),
    (20, 59),
    (21, 57),
    (22, 60),
    (23, 61),
    (24, 62),
    // Page 13 (NMCT) has its own content.
    (13, 52),
];

impl Lnav {
    /// The ten 30-bit words (D1 in bit 29) of the subframe that begins at GPS second
    /// `gps_s` (a multiple of 6, since 1980).
    ///
    /// Declared content: TLM message, reserved bits, alert and anti-spoof flags are zero,
    /// AODO is 31 (no correction table). Almanac pages carry dummy satellite 0 and
    /// reserved pages alternating bits, as 20.3.3.5.1 prescribes for unused pages.
    pub fn subframe(&self, gps_s: i64) -> [u32; 10] {
        let sow = gps_s.rem_euclid(WEEK_S);
        let id = sow / SUBFRAME_S % 5 + 1;
        let frame = gps_s - (id - 1) * SUBFRAME_S;
        let mut w = Words([0; 10]);
        w.put(1, 1, 8, 0b1000_1011);
        // The count of the next subframe's start, in 6 s units (20.3.3.2).
        w.put(2, 1, 17, (sow + SUBFRAME_S) % WEEK_S / SUBFRAME_S);
        w.put(2, 20, 3, id);
        let page = frame.rem_euclid(WEEK_S) / 30 % 25 + 1;
        match id {
            1..=3 => {
                let at = self.sets.partition_point(|s| s.from_gps_s <= frame);
                let set = &self.sets[at.saturating_sub(1)];
                self.ephemeris(&mut w, id, set, frame.div_euclid(WEEK_S));
            }
            4 => self.subframe_4(&mut w, page),
            _ => self.subframe_5(&mut w, page, frame.div_euclid(WEEK_S)),
        }
        w.encode()
    }

    /// Subframes 1 to 3 (Figure 20-1 sheets 1 to 3).
    fn ephemeris(&self, w: &mut Words, id: i64, e: &ClockEphemeris, week: i64) {
        match id {
            1 => {
                // The current week (20.3.3.3.1.1). A satellite changes its set at every
                // week epoch; a set held past one for want of a successor must still
                // agree with the time of week, or a receiver is a week off.
                w.put(3, 1, 10, week);
                w.put(3, 11, 2, e.codes_on_l2);
                w.put(3, 13, 4, e.ura_index);
                w.put(3, 17, 6, e.health);
                w.put(3, 23, 2, e.iodc >> 8);
                w.put(4, 1, 1, e.l2p_flag);
                w.put(7, 17, 8, e.tgd);
                w.put(8, 1, 8, e.iodc);
                w.put(8, 9, 16, e.toc);
                w.put(9, 1, 8, e.af2);
                w.put(9, 9, 16, e.af1);
                w.put(10, 1, 22, e.af0);
            }
            2 => {
                w.put(3, 1, 8, e.iode);
                w.put(3, 9, 16, e.crs);
                w.put(4, 1, 16, e.delta_n);
                w.split(4, 17, 32, e.m0);
                w.put(6, 1, 16, e.cuc);
                w.split(6, 17, 32, e.e);
                w.put(8, 1, 16, e.cus);
                w.split(8, 17, 32, e.sqrt_a);
                w.put(10, 1, 16, e.toe);
                w.put(10, 17, 1, e.fit_flag);
                w.put(10, 18, 5, 31);
            }
            _ => {
                w.put(3, 1, 16, e.cic);
                w.split(3, 17, 32, e.omega0);
                w.put(5, 1, 16, e.cis);
                w.split(5, 17, 32, e.i0);
                w.put(7, 1, 16, e.crc);
                w.split(7, 17, 32, e.omega);
                w.put(9, 1, 24, e.omega_dot);
                w.put(10, 1, 8, e.iode);
                w.put(10, 9, 14, e.idot);
            }
        }
    }

    fn subframe_4(&self, w: &mut Words, page: i64) {
        // Data id 01 (20.3.3.5.1.1).
        w.put(3, 1, 2, 1);
        match page {
            2..=5 | 7..=10 => w.alternate(3, 9),
            13 => {
                // Correction table not available, no range corrections (20.3.3.5.1.9).
                w.put(3, 3, 6, 52);
                w.put(3, 9, 2, 0b10);
                // Thirty 6-bit values "100000" from word 3 bit 11.
                for bit in 0..180 {
                    let at = 58 + bit;
                    w.put(
                        at / 24 + 1,
                        (at % 24) as u32 + 1,
                        1,
                        i64::from(bit % 6 == 0),
                    );
                }
            }
            17 => {
                // 22 characters (20.3.3.5.1.8), all spaces.
                w.put(3, 3, 6, 55);
                for c in 0..22 {
                    let at = 56 + 8 * c;
                    w.put(at / 24 + 1, (at % 24) as u32 + 1, 8, 0x20);
                }
            }
            18 => {
                let p = &self.iono_utc;
                w.put(3, 3, 6, 56);
                w.put(3, 9, 8, p.alpha[0]);
                w.put(3, 17, 8, p.alpha[1]);
                w.put(4, 1, 8, p.alpha[2]);
                w.put(4, 9, 8, p.alpha[3]);
                w.put(4, 17, 8, p.beta[0]);
                w.put(5, 1, 8, p.beta[1]);
                w.put(5, 9, 8, p.beta[2]);
                w.put(5, 17, 8, p.beta[3]);
                w.put(6, 1, 24, p.a1);
                w.put(7, 1, 24, p.a0 >> 8);
                w.put(8, 1, 8, p.a0);
                w.put(8, 9, 8, p.tot);
                w.put(8, 17, 8, p.wnt);
                w.put(9, 1, 8, p.dt_ls);
                w.put(9, 9, 8, p.wn_lsf);
                w.put(9, 17, 8, p.dn);
                w.put(10, 1, 8, p.dt_lsf);
            }
            25 => {
                // Anti-spoof off and configuration 001 for every satellite
                // (20.3.3.5.1.4), then the health of PRN 25 to 32.
                w.put(3, 3, 6, 63);
                for sv in 0..32 {
                    let at = 56 + 4 * sv;
                    // Words 4 to 7 hold six values each, word 3 four, word 8 four.
                    w.put(at / 24 + 1, (at % 24) as u32 + 1, 4, 0b0001);
                }
                for (i, &h) in self.health[24..].iter().enumerate() {
                    let at = 186 + 6 * i;
                    w.put(at / 24 + 1, (at % 24) as u32 + 1, 6, i64::from(h));
                }
            }
            _ => {
                let id = RESERVED_PAGES
                    .iter()
                    .find(|(p, _)| *p == page)
                    .map_or(0, |(_, id)| *id);
                w.put(3, 3, 6, id);
                w.alternate(3, 9);
            }
        }
    }

    fn subframe_5(&self, w: &mut Words, page: i64, week: i64) {
        w.put(3, 1, 2, 1);
        if page < 25 {
            w.alternate(3, 9);
            return;
        }
        // Almanac reference time 0 of this week and the health of PRN 1 to 24
        // (20.3.3.5.1.3).
        w.put(3, 3, 6, 51);
        w.put(3, 17, 8, week);
        for (i, &h) in self.health[..24].iter().enumerate() {
            w.put(4 + i / 4, (i % 4) as u32 * 6 + 1, 6, i64::from(h));
        }
    }
}

/// One satellite's chip stream: sample n is chip n after [`Self::start_gps_s`] in
/// satellite time, +1 for logic 0 and −1 for logic 1 (code ⊕ data).
#[derive(Clone, Debug)]
pub struct L1ca {
    code: [u8; CODE_CHIPS as usize],
    message: Lnav,
    start_gps_s: i64,
    len: u64,
    /// The most recent subframe: its number since the start, and its words.
    cached: Option<(u64, [u32; 10])>,
}

impl L1ca {
    /// Transmits `message` with the code of `prn` over `[start_gps_s, end_gps_s)`, both
    /// multiples of 6 s of GPS time since 1980.
    pub fn new(prn: u8, message: Lnav, start_gps_s: i64, end_gps_s: i64) -> Option<Self> {
        let subframes = u64::try_from(end_gps_s.checked_sub(start_gps_s)? / SUBFRAME_S).ok()?;
        if message.sets.is_empty()
            || subframes == 0
            || start_gps_s % SUBFRAME_S != 0
            || end_gps_s % SUBFRAME_S != 0
        {
            return None;
        }
        Some(Self {
            code: ca_code(prn)?,
            message,
            start_gps_s,
            len: subframes.checked_mul(SUBFRAME_CHIPS)?,
            cached: None,
        })
    }

    /// Satellite time of chip 0, GPS seconds since 1980.
    pub fn start_gps_s(&self) -> i64 {
        self.start_gps_s
    }

    fn words(&mut self, subframe: u64) -> [u32; 10] {
        match self.cached {
            Some((n, words)) if n == subframe => words,
            _ => {
                let at = self.start_gps_s + subframe as i64 * SUBFRAME_S;
                let words = self.message.subframe(at);
                self.cached = Some((subframe, words));
                words
            }
        }
    }
}

impl ContinuousSource for L1ca {
    fn len(&self) -> u64 {
        self.len
    }

    fn fill(&mut self, first: u64, out: &mut [[f64; 2]]) -> Result<(), String> {
        let end = first.checked_add(out.len() as u64).ok_or("range")?;
        if end > self.len {
            return Err("chip range".into());
        }
        let mut n = first;
        let mut out = out;
        while !out.is_empty() {
            // Up to the end of this message bit.
            let bit = n / BIT_CHIPS;
            let run = ((bit + 1) * BIT_CHIPS - n).min(out.len() as u64) as usize;
            let (subframe, bit) = (bit / 300, (bit % 300) as usize);
            let word = self.words(subframe)[bit / 30];
            let data = (word >> (29 - bit % 30) & 1) as u8;
            let (now, rest) = out.split_at_mut(run);
            for (k, v) in now.iter_mut().enumerate() {
                let chip = self.code[((n + k as u64) % CODE_CHIPS) as usize] ^ data;
                *v = [1.0 - 2.0 * f64::from(chip), 0.0];
            }
            out = rest;
            n += run as u64;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// First ten chips in octal (Table 3-Ia).
    const FIRST: [u32; 32] = [
        0o1440, 0o1620, 0o1710, 0o1744, 0o1133, 0o1455, 0o1131, 0o1454, 0o1626, 0o1504, 0o1642,
        0o1750, 0o1764, 0o1772, 0o1775, 0o1776, 0o1156, 0o1467, 0o1633, 0o1715, 0o1746, 0o1763,
        0o1063, 0o1706, 0o1743, 0o1761, 0o1770, 0o1774, 0o1127, 0o1453, 0o1625, 0o1712,
    ];

    #[test]
    fn codes_match_the_icd_table_and_are_gold_codes() {
        let codes: Vec<_> = (1..=32).map(|p| ca_code(p).unwrap()).collect();
        for (code, first) in codes.iter().zip(FIRST) {
            let head = code[..10].iter().fold(0, |v, &c| v << 1 | u32::from(c));
            assert_eq!(head, first, "{head:o} {first:o}");
            assert_eq!(code.iter().map(|&c| u32::from(c)).sum::<u32>(), 512);
        }
        let correlate = |a: &[u8], b: &[u8], shift: usize| -> i32 {
            (0..1023)
                .map(|i| 1 - 2 * i32::from(a[i] ^ b[(i + shift) % 1023]))
                .sum()
        };
        for shift in 1..1023 {
            assert!([-65, -1, 63].contains(&correlate(&codes[4], &codes[4], shift)));
            assert!([-65, -1, 63].contains(&correlate(&codes[4], &codes[20], shift)));
        }
        assert!(ca_code(0).is_none() && ca_code(33).is_none());
    }

    fn message() -> Lnav {
        let set = |from_gps_s, iodc| ClockEphemeris {
            from_gps_s,
            iodc,
            iode: iodc & 0xff,
            m0: -5,
            sqrt_a: 0xa10d_1234,
            ..Default::default()
        };
        Lnav {
            sets: vec![set(0, 0x155), set(7200, 0x2aa)],
            iono_utc: IonoUtc::default(),
            health: [0; 32],
        }
    }

    /// Checks parity as a receiver does and returns the 24 data bits of each word.
    fn receive(words: &[u32; 10]) -> [u32; 10] {
        let (mut d29, mut d30) = (0, 0);
        words.map(|w| {
            let data = if d30 == 1 { !(w >> 6) } else { w >> 6 } & 0xff_ffff;
            assert_eq!(parity(data, d29, d30), w & 63);
            (d29, d30) = (w >> 1 & 1, w & 1);
            data
        })
    }

    #[test]
    fn every_page_has_parity_and_the_right_labels() {
        let m = message();
        for n in 0..125 * 2 {
            let start = WEEK_S - 750 + 6 * n;
            let words = m.subframe(start);
            let data = receive(&words);
            assert_eq!(data[0], 0b1000_1011 << 16);
            assert_eq!((words[1] & 3, words[9] & 3), (0, 0));
            let count = i64::from(data[1] >> 7);
            assert_eq!(count, (start / 6 + 1) % 100_800);
            assert_eq!(i64::from(data[1] >> 2 & 7), n % 5 + 1);
        }
        // A split field: the eccentric word pair of M0 = −5.
        let sf2 = receive(&m.subframe(6));
        assert_eq!((sf2[3] & 0xff, sf2[4]), (0xff, 0xff_fffb));
        assert_eq!((sf2[7] & 0xff, sf2[8]), (0xa1, 0x0d_1234));
        // The second set takes over at its frame.
        let iodc = |s: i64| {
            let d = receive(&m.subframe(s));
            (d[2] & 3) << 8 | d[7] >> 16
        };
        assert_eq!((iodc(7170), iodc(7200)), (0x155, 0x2aa));
        // A set held into the next week is sent with the week of its frame.
        let week = |s: i64| receive(&m.subframe(s))[2] >> 14;
        assert_eq!((week(WEEK_S - 30), week(WEEK_S)), (0, 1));
    }

    #[test]
    fn chips_are_code_times_data_in_any_split() {
        let mut s = L1ca::new(7, message(), 30, 60).unwrap();
        assert_eq!(s.len(), 5 * SUBFRAME_CHIPS);
        let first = SUBFRAME_CHIPS - 3 * BIT_CHIPS / 2;
        let mut all = vec![[0.0; 2]; 3 * BIT_CHIPS as usize];
        s.fill(first, &mut all).unwrap();
        let mut parts = vec![[0.0; 2]; all.len()];
        for (i, chunk) in parts.chunks_mut(777).enumerate() {
            s.fill(first + 777 * i as u64, chunk).unwrap();
        }
        assert_eq!(all, parts);
        let code = ca_code(7).unwrap();
        let (a, b) = (message().subframe(30), message().subframe(36));
        for (k, v) in all.iter().enumerate() {
            let n = first + k as u64;
            let bit = (n % SUBFRAME_CHIPS / BIT_CHIPS) as usize;
            let words = if n < SUBFRAME_CHIPS { &a } else { &b };
            let data = words[bit / 30] >> (29 - bit % 30) & 1;
            let chip = u32::from(code[(n % 1023) as usize]) ^ data;
            assert_eq!(*v, [1.0 - 2.0 * f64::from(chip), 0.0]);
        }
        assert!(s.fill(s.len() - 1, &mut [[0.0; 2]; 2]).is_err());
        assert!(L1ca::new(7, message(), 30, 30).is_none());
        assert!(L1ca::new(7, message(), 31, 60).is_none());
        assert!(L1ca::new(33, message(), 30, 60).is_none());
    }
}
