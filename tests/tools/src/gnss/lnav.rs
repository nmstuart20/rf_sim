//! GPS LNAV frame synchronization, (32,26) Hamming parity verification,
//! subframe decoding, raw ephemeris & iono/UTC extraction, and broadcast
//! orbit/clock equations per IS-GPS-200N Appendix II.

use super::track::Track;
use super::{GPS_PI, RELATIVITY_F, WGS84_MU, WGS84_OMEGA_E};

/// TLM preamble byte (`10001011`, IS-GPS-200N §20.3.3.1 Figure 20-2).
pub const TLM_PREAMBLE: u8 = 0b1000_1011;

/// Build a 24-bit parity mask where 1-indexed bit `b` (`1..=24`) maps to `1 << (24 - b)`.
const fn parity_mask(bits: &[u8]) -> u32 {
    let mut m = 0u32;
    let mut i = 0;
    while i < bits.len() {
        m |= 1u32 << (24 - bits[i]);
        i += 1;
    }
    m
}

// Parity bit masks from IS-GPS-200N Table 20-XIV (p. 139).
const MASK_D25: u32 = parity_mask(&[1, 2, 3, 5, 6, 10, 11, 12, 13, 14, 17, 18, 20, 23]);
const MASK_D26: u32 = parity_mask(&[2, 3, 4, 6, 7, 11, 12, 13, 14, 15, 18, 19, 21, 24]);
const MASK_D27: u32 = parity_mask(&[1, 3, 4, 5, 7, 8, 12, 13, 14, 15, 16, 19, 20, 22]);
const MASK_D28: u32 = parity_mask(&[2, 4, 5, 6, 8, 9, 13, 14, 15, 16, 17, 20, 21, 23]);
const MASK_D29: u32 = parity_mask(&[1, 3, 5, 6, 7, 9, 10, 14, 15, 16, 17, 18, 21, 22, 24]);
const MASK_D30: u32 = parity_mask(&[3, 5, 6, 8, 9, 10, 11, 13, 15, 19, 22, 23, 24]);

/// Compute the 6 LNAV parity bits `D25..D30` (in bits 5..=0) from 24 source bits `d1..d24`
/// (MSB bit 23 = `d1`, LSB bit 0 = `d24`) and previous word bits `d29_star`, `d30_star` (0 or 1).
pub fn compute_parity(data24: u32, d29_star: u8, d30_star: u8) -> u8 {
    let d29 = u32::from(d29_star & 1);
    let d30 = u32::from(d30_star & 1);
    let p25 = (d29 ^ (data24 & MASK_D25).count_ones()) & 1;
    let p26 = (d30 ^ (data24 & MASK_D26).count_ones()) & 1;
    let p27 = (d29 ^ (data24 & MASK_D27).count_ones()) & 1;
    let p28 = (d30 ^ (data24 & MASK_D28).count_ones()) & 1;
    let p29 = (d30 ^ (data24 & MASK_D29).count_ones()) & 1;
    let p30 = (d29 ^ (data24 & MASK_D30).count_ones()) & 1;
    ((p25 << 5) | (p26 << 4) | (p27 << 3) | (p28 << 2) | (p29 << 1) | p30) as u8
}

/// Recover the 24 source bits `d1..d24` and verify the 6 parity bits of a 30-bit LNAV word.
///
/// `word30` holds transmitted bits `D1..D30` (bit 29 = `D1`, bit 0 = `D30`).
/// `d29_star` and `d30_star` are the last two transmitted bits (`D29`, `D30`) of the
/// preceding word (both `0` before word 1 of any subframe). Returns `(data24, parity_ok)`.
pub fn decode_word(word30: u32, d29_star: u8, d30_star: u8) -> (u32, bool) {
    let raw_d = (word30 >> 6) & 0x00FF_FFFF;
    let data24 = if (d30_star & 1) != 0 {
        raw_d ^ 0x00FF_FFFF
    } else {
        raw_d
    };
    let expected_parity = compute_parity(data24, d29_star, d30_star);
    let rx_parity = (word30 & 0x3F) as u8;
    (data24, expected_parity == rx_parity)
}

/// A decoded 300-bit (6-second) GPS LNAV subframe.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Subframe {
    /// Subframe ID (`1..=5`) from HOW bits 20–22.
    pub id: u8,
    /// Truncated 17-bit TOW count from HOW bits 1–17 (in units of 6 s, `0..100_800`).
    ///
    /// Per IS-GPS-200N §20.3.3.2, this is the TOW count at the start (leading edge)
    /// of the *next* subframe.
    pub tow_count: u32,
    /// Fractional sample index where this subframe's first bit (TLM bit 1) begins.
    ///
    /// When decoded via [`decode_bits`] without a [`Track`], this is the 0-based bit index.
    pub start_sample: f64,
    /// Polarity-resolved transmitted 30-bit words `D1..D30` (bit 29 = `D1`, bit 0 = `D30`).
    pub words: [u32; 10],
    /// Recovered 24-bit source data words `d1..d24` (bit 23 = `d1`, bit 0 = `d24`).
    pub data: [u32; 10],
    /// Per-word (32,26) Hamming parity verification result (Table 20-XIV).
    pub parity_ok: [bool; 10],
}

impl Subframe {
    /// Returns `true` if all ten words passed parity verification.
    pub fn all_parity_ok(&self) -> bool {
        self.parity_ok.iter().all(|&ok| ok)
    }
}

/// Decode all LNAV subframes from a [`Track`], resolving carrier polarity ambiguity
/// and computing the fractional sample start position of each subframe.
pub fn decode(track: &Track) -> Vec<Subframe> {
    let Some(first_bit_epoch) = track.first_bit_epoch else {
        return Vec::new();
    };
    decode_with_positions(&track.bits, |bit_idx| {
        let ep_idx = first_bit_epoch + 20 * bit_idx;
        track.epochs[ep_idx].start_sample
    })
}

/// Decode all LNAV subframes from a slice of hard bits (`0` or `1`).
///
/// Resolves 180-degree polarity ambiguity and checks TLM/HOW parity plus next-subframe
/// preamble/TOW/ID consistency when a following subframe is present. `Subframe::start_sample`
/// is populated with the 0-based bit index of the first bit of each subframe.
pub fn decode_bits(bits: &[u8]) -> Vec<Subframe> {
    decode_with_positions(bits, |bit_idx| bit_idx as f64)
}

fn read_word(bits: &[u8], start: usize, invert: bool) -> u32 {
    let inv = u32::from(invert);
    let mut w = 0u32;
    for &b in &bits[start..start + 30] {
        w = (w << 1) | (u32::from(b & 1) ^ inv);
    }
    w
}

fn check_tlm_how(bits: &[u8], pos: usize, invert: bool) -> Option<(u8, u32)> {
    if pos + 60 > bits.len() {
        return None;
    }
    // If preceded by at least 2 bits from the prior subframe's word 10,
    // verify that D29* == 0 and D30* == 0 after polarity correction.
    let inv = u8::from(invert);
    let (d29_prev, d30_prev) = if pos >= 2 {
        ((bits[pos - 2] & 1) ^ inv, (bits[pos - 1] & 1) ^ inv)
    } else {
        (0, 0)
    };
    if d29_prev != 0 || d30_prev != 0 {
        return None;
    }

    let w1 = read_word(bits, pos, invert);
    let (d1, ok1) = decode_word(w1, 0, 0);
    if !ok1 || ((d1 >> 16) as u8) != TLM_PREAMBLE {
        return None;
    }

    let w2 = read_word(bits, pos + 30, invert);
    let d29_1 = ((w1 >> 1) & 1) as u8;
    let d30_1 = (w1 & 1) as u8;
    let (d2, ok2) = decode_word(w2, d29_1, d30_1);
    if !ok2 {
        return None;
    }
    // HOW bits D29 and D30 are always forced to 0 (IS-GPS-200N Figure 20-2).
    if (w2 & 0b11) != 0 {
        return None;
    }

    let tow_count = bits_u32(d2, 1, 17);
    let id = bits_u32(d2, 20, 3) as u8;
    if !(1..=5).contains(&id) || tow_count >= 100_800 {
        return None;
    }
    Some((id, tow_count))
}

fn decode_with_positions<F>(bits: &[u8], mut bit_pos_fn: F) -> Vec<Subframe>
where
    F: FnMut(usize) -> f64,
{
    let mut out = Vec::new();
    if bits.len() < 300 {
        return out;
    }

    let mut pos = 0usize;
    let mut last_locked: Option<(usize, u8, u32, bool)> = None;

    while pos + 300 <= bits.len() {
        let mut matched = None;
        for invert in [false, true] {
            let Some((id, tow)) = check_tlm_how(bits, pos, invert) else {
                continue;
            };

            // Verify consistency with the next subframe (300 bits later) when available,
            // or with an already-locked preceding subframe, or full 10-word parity if standalone.
            let next_available = pos + 360 <= bits.len();
            let consistent = if next_available {
                if let Some((next_id, next_tow)) = check_tlm_how(bits, pos + 300, invert) {
                    next_id == (id % 5) + 1 && next_tow == (tow + 1) % 100_800
                } else {
                    false
                }
            } else if let Some((prev_pos, prev_id, prev_tow, prev_inv)) = last_locked {
                pos == prev_pos + 300
                    && invert == prev_inv
                    && id == (prev_id % 5) + 1
                    && tow == (prev_tow + 1) % 100_800
            } else {
                // Single-subframe buffer: require all 10 words to pass parity and word 10
                // to end with D29=0, D30=0.
                let mut d29 = 0u8;
                let mut d30 = 0u8;
                let mut all_ok = true;
                for w_idx in 0..10 {
                    let w = read_word(bits, pos + 30 * w_idx, invert);
                    let (_, ok) = decode_word(w, d29, d30);
                    if !ok {
                        all_ok = false;
                        break;
                    }
                    d29 = ((w >> 1) & 1) as u8;
                    d30 = (w & 1) as u8;
                }
                all_ok && d29 == 0 && d30 == 0
            };

            if consistent {
                matched = Some((id, tow, invert));
                break;
            }
        }

        if let Some((id, tow_count, invert)) = matched {
            let mut words = [0u32; 10];
            let mut data = [0u32; 10];
            let mut parity_ok = [false; 10];
            let mut d29 = 0u8;
            let mut d30 = 0u8;

            for w_idx in 0..10 {
                let w = read_word(bits, pos + 30 * w_idx, invert);
                let (d, ok) = decode_word(w, d29, d30);
                words[w_idx] = w;
                data[w_idx] = d;
                parity_ok[w_idx] = ok;
                d29 = ((w >> 1) & 1) as u8;
                d30 = (w & 1) as u8;
            }

            out.push(Subframe {
                id,
                tow_count,
                start_sample: bit_pos_fn(pos),
                words,
                data,
                parity_ok,
            });
            last_locked = Some((pos, id, tow_count, invert));
            pos += 300;
        } else {
            pos += 1;
        }
    }

    out
}

/// Extract `nbits` bits starting at 1-indexed bit `first_bit` (`1..=24`) from a 24-bit word.
const fn bits_u32(d: u32, first_bit: u32, nbits: u32) -> u32 {
    let shift = 24 - (first_bit - 1 + nbits);
    (d >> shift) & ((1u32 << nbits) - 1)
}

/// Two's complement sign extension of an `nbits`-bit unsigned integer (`1..=32`) into `i32`.
const fn sign_extend(v: u32, nbits: u32) -> i32 {
    let shift = 32 - nbits;
    ((v << shift) as i32) >> shift
}

/// Wrap time difference into `[-302_400, +302_400]` s to account for GPS week rollover.
fn wrap_half_week(mut dt: f64) -> f64 {
    while dt > 302_400.0 {
        dt -= 604_800.0;
    }
    while dt < -302_400.0 {
        dt += 604_800.0;
    }
    dt
}

/// Raw, unscaled integer GPS LNAV ephemeris and clock parameters decoded from subframes 1–3
/// per IS-GPS-200N Figure 20-1, Table 20-I, and Table 20-III.
///
/// Signed fields are two's complement decoded; no LSB scale factors have been applied.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ephemeris {
    // --- Subframe 1 ---
    /// Modulo-1024 GPS transmission week number (10 bits unsigned, scale 1 week).
    pub wn: u16,
    /// Codes on L2 channel (2 bits unsigned).
    pub codes_on_l2: u8,
    /// User Range Accuracy (URA) index `0..=15` (4 bits unsigned).
    pub ura_index: u8,
    /// SV health summary and component health bits (6 bits unsigned).
    pub sv_health: u8,
    /// Issue of Data, Clock (10 bits unsigned).
    pub iodc: u16,
    /// Data flag for L2 P-code (`true` = LNAV data commanded OFF on L2 P).
    pub l2_p_data_flag: bool,
    /// Estimated group delay differential `T_GD` (8 bits signed, scale `2^-31` s).
    pub t_gd: i8,
    /// Clock data reference time `t_oc` (16 bits unsigned, scale `2^4` s).
    pub t_oc: u16,
    /// SV clock drift rate `a_f2` (8 bits signed, scale `2^-55` s/s^2).
    pub a_f2: i8,
    /// SV clock drift `a_f1` (16 bits signed, scale `2^-43` s/s).
    pub a_f1: i16,
    /// SV clock bias `a_f0` (22 bits signed, scale `2^-31` s).
    pub a_f0: i32,

    // --- Subframe 2 ---
    /// Issue of Data, Ephemeris from subframe 2 (8 bits unsigned).
    pub iode_sf2: u8,
    /// Sine harmonic correction to orbit radius `C_rs` (16 bits signed, scale `2^-5` m).
    pub c_rs: i16,
    /// Mean motion difference `Delta_n` (16 bits signed, scale `2^-43` semi-circles/s).
    pub delta_n: i16,
    /// Mean anomaly at reference time `M_0` (32 bits signed, scale `2^-31` semi-circles).
    pub m_0: i32,
    /// Cosine harmonic correction to argument of latitude `C_uc` (16 bits signed, scale `2^-29` rad).
    pub c_uc: i16,
    /// Eccentricity `e` (32 bits unsigned, scale `2^-33`).
    pub e: u32,
    /// Sine harmonic correction to argument of latitude `C_us` (16 bits signed, scale `2^-29` rad).
    pub c_us: i16,
    /// Square root of semi-major axis `sqrt(A)` (32 bits unsigned, scale `2^-19` m^(1/2)).
    pub sqrt_a: u32,
    /// Ephemeris reference time `t_oe` (16 bits unsigned, scale `2^4` s).
    pub t_oe: u16,
    /// Fit interval flag (`false` = 4 hours, `true` = > 4 hours).
    pub fit_interval_flag: bool,
    /// Age of Data Offset `AODO` (5 bits unsigned, scale 900 s).
    pub aodo: u8,

    // --- Subframe 3 ---
    /// Cosine harmonic correction to angle of inclination `C_ic` (16 bits signed, scale `2^-29` rad).
    pub c_ic: i16,
    /// Longitude of ascending node at weekly epoch `Omega_0` (32 bits signed, scale `2^-31` semi-circles).
    pub omega_0: i32,
    /// Sine harmonic correction to angle of inclination `C_is` (16 bits signed, scale `2^-29` rad).
    pub c_is: i16,
    /// Inclination angle at reference time `i_0` (32 bits signed, scale `2^-31` semi-circles).
    pub i_0: i32,
    /// Cosine harmonic correction to orbit radius `C_rc` (16 bits signed, scale `2^-5` m).
    pub c_rc: i16,
    /// Argument of perigee `omega` (32 bits signed, scale `2^-31` semi-circles).
    pub omega: i32,
    /// Rate of right ascension `Omega_dot` (24 bits signed, scale `2^-43` semi-circles/s).
    pub omega_dot: i32,
    /// Issue of Data, Ephemeris from subframe 3 (8 bits unsigned).
    pub iode_sf3: u8,
    /// Rate of inclination angle `IDOT` (14 bits signed, scale `2^-43` semi-circles/s).
    pub idot: i16,
}

impl Ephemeris {
    /// Assemble an [`Ephemeris`] from a triple of subframes `(sf1, sf2, sf3)`.
    ///
    /// Returns `None` if subframe IDs are not `(1, 2, 3)`, if any word failed parity,
    /// or if the 8 LSBs of `IODC` do not match `IODE` in both subframes 2 and 3.
    pub fn from_triple(sf1: &Subframe, sf2: &Subframe, sf3: &Subframe) -> Option<Self> {
        if sf1.id != 1 || sf2.id != 2 || sf3.id != 3 {
            return None;
        }
        if !sf1.all_parity_ok() || !sf2.all_parity_ok() || !sf3.all_parity_ok() {
            return None;
        }
        let d1 = &sf1.data;
        let d2 = &sf2.data;
        let d3 = &sf3.data;

        let eph = Self {
            // Subframe 1
            wn: bits_u32(d1[2], 1, 10) as u16,
            codes_on_l2: bits_u32(d1[2], 11, 2) as u8,
            ura_index: bits_u32(d1[2], 13, 4) as u8,
            sv_health: bits_u32(d1[2], 17, 6) as u8,
            iodc: ((bits_u32(d1[2], 23, 2) << 8) | bits_u32(d1[7], 1, 8)) as u16,
            l2_p_data_flag: bits_u32(d1[3], 1, 1) != 0,
            t_gd: sign_extend(bits_u32(d1[6], 17, 8), 8) as i8,
            t_oc: bits_u32(d1[7], 9, 16) as u16,
            a_f2: sign_extend(bits_u32(d1[8], 1, 8), 8) as i8,
            a_f1: sign_extend(bits_u32(d1[8], 9, 16), 16) as i16,
            a_f0: sign_extend(bits_u32(d1[9], 1, 22), 22),

            // Subframe 2
            iode_sf2: bits_u32(d2[2], 1, 8) as u8,
            c_rs: sign_extend(bits_u32(d2[2], 9, 16), 16) as i16,
            delta_n: sign_extend(bits_u32(d2[3], 1, 16), 16) as i16,
            m_0: ((bits_u32(d2[3], 17, 8) << 24) | bits_u32(d2[4], 1, 24)) as i32,
            c_uc: sign_extend(bits_u32(d2[5], 1, 16), 16) as i16,
            e: (bits_u32(d2[5], 17, 8) << 24) | bits_u32(d2[6], 1, 24),
            c_us: sign_extend(bits_u32(d2[7], 1, 16), 16) as i16,
            sqrt_a: (bits_u32(d2[7], 17, 8) << 24) | bits_u32(d2[8], 1, 24),
            t_oe: bits_u32(d2[9], 1, 16) as u16,
            fit_interval_flag: bits_u32(d2[9], 17, 1) != 0,
            aodo: bits_u32(d2[9], 18, 5) as u8,

            // Subframe 3
            c_ic: sign_extend(bits_u32(d3[2], 1, 16), 16) as i16,
            omega_0: ((bits_u32(d3[2], 17, 8) << 24) | bits_u32(d3[3], 1, 24)) as i32,
            c_is: sign_extend(bits_u32(d3[4], 1, 16), 16) as i16,
            i_0: ((bits_u32(d3[4], 17, 8) << 24) | bits_u32(d3[5], 1, 24)) as i32,
            c_rc: sign_extend(bits_u32(d3[6], 1, 16), 16) as i16,
            omega: ((bits_u32(d3[6], 17, 8) << 24) | bits_u32(d3[7], 1, 24)) as i32,
            omega_dot: sign_extend(bits_u32(d3[8], 1, 24), 24),
            iode_sf3: bits_u32(d3[9], 1, 8) as u8,
            idot: sign_extend(bits_u32(d3[9], 9, 14), 14) as i16,
        };

        if eph.is_consistent() { Some(eph) } else { None }
    }

    /// Extract the first consistent, parity-valid [`Ephemeris`] from a sequence of subframes.
    pub fn from_subframes(subframes: &[Subframe]) -> Option<Self> {
        let mut latest_sf1: Option<&Subframe> = None;
        let mut latest_sf2: Option<&Subframe> = None;
        let mut latest_sf3: Option<&Subframe> = None;

        for sf in subframes {
            if !sf.all_parity_ok() {
                continue;
            }
            match sf.id {
                1 => latest_sf1 = Some(sf),
                2 => latest_sf2 = Some(sf),
                3 => latest_sf3 = Some(sf),
                _ => {}
            }
            if let (Some(s1), Some(s2), Some(s3)) = (latest_sf1, latest_sf2, latest_sf3)
                && let Some(eph) = Self::from_triple(s1, s2, s3)
            {
                return Some(eph);
            }
        }
        None
    }

    /// Verify IS-GPS-200N §20.3.3.4.1 issue-of-data consistency:
    /// `IODC[7:0] == IODE (SF2) == IODE (SF3)`.
    pub fn is_consistent(&self) -> bool {
        let iodc_lsb = (self.iodc & 0xFF) as u8;
        iodc_lsb == self.iode_sf2 && self.iode_sf2 == self.iode_sf3
    }

    /// Solve Kepler's equation for eccentric anomaly `E_k` (radians) at GPS time of week `gps_sow`.
    fn eccentric_anomaly(&self, gps_sow: f64) -> (f64, f64, f64, f64, f64) {
        let sqrt_a = libm::ldexp(f64::from(self.sqrt_a), -19);
        let a = sqrt_a * sqrt_a;
        let e = libm::ldexp(f64::from(self.e), -33);
        let toe = libm::ldexp(f64::from(self.t_oe), 4);
        let delta_n = libm::ldexp(f64::from(self.delta_n), -43) * GPS_PI;
        let m0 = libm::ldexp(f64::from(self.m_0), -31) * GPS_PI;

        let n0 = (WGS84_MU / (a * a * a)).sqrt();
        let tk = wrap_half_week(gps_sow - toe);
        let n = n0 + delta_n;
        let mk = m0 + n * tk;

        let mut ek = mk;
        for _ in 0..20 {
            let (sin_e, cos_e) = libm::sincos(ek);
            let step = (mk - ek + e * sin_e) / (1.0 - e * cos_e);
            ek += step;
            if step.abs() < 1e-14 {
                break;
            }
        }
        (ek, tk, a, e, sqrt_a)
    }

    /// Compute the SV antenna phase-center ECEF position `[x, y, z]` in meters at GPS
    /// time of week `gps_sow` (seconds) per IS-GPS-200N Table 20-IV.
    pub fn position(&self, gps_sow: f64) -> [f64; 3] {
        let (ek, tk, a, e, _) = self.eccentric_anomaly(gps_sow);
        let (sin_e, cos_e) = libm::sincos(ek);

        let toe = libm::ldexp(f64::from(self.t_oe), 4);
        let cuc = libm::ldexp(f64::from(self.c_uc), -29);
        let cus = libm::ldexp(f64::from(self.c_us), -29);
        let crc = libm::ldexp(f64::from(self.c_rc), -5);
        let crs = libm::ldexp(f64::from(self.c_rs), -5);
        let cic = libm::ldexp(f64::from(self.c_ic), -29);
        let cis = libm::ldexp(f64::from(self.c_is), -29);
        let omega = libm::ldexp(f64::from(self.omega), -31) * GPS_PI;
        let omega0 = libm::ldexp(f64::from(self.omega_0), -31) * GPS_PI;
        let omega_dot = libm::ldexp(f64::from(self.omega_dot), -43) * GPS_PI;
        let i0 = libm::ldexp(f64::from(self.i_0), -31) * GPS_PI;
        let idot = libm::ldexp(f64::from(self.idot), -43) * GPS_PI;

        let vk = libm::atan2((1.0 - e * e).sqrt() * sin_e, cos_e - e);
        let phi_k = vk + omega;
        let (sin_2phi, cos_2phi) = libm::sincos(2.0 * phi_k);

        let du_k = cus * sin_2phi + cuc * cos_2phi;
        let dr_k = crs * sin_2phi + crc * cos_2phi;
        let di_k = cis * sin_2phi + cic * cos_2phi;

        let u_k = phi_k + du_k;
        let r_k = a * (1.0 - e * cos_e) + dr_k;
        let i_k = i0 + di_k + idot * tk;

        let (sin_u, cos_u) = libm::sincos(u_k);
        let xp = r_k * cos_u;
        let yp = r_k * sin_u;

        let omega_k = omega0 + (omega_dot - WGS84_OMEGA_E) * tk - WGS84_OMEGA_E * toe;
        let (sin_om, cos_om) = libm::sincos(omega_k);
        let (sin_i, cos_i) = libm::sincos(i_k);

        let x = xp * cos_om - yp * cos_i * sin_om;
        let y = xp * sin_om + yp * cos_i * cos_om;
        let z = yp * sin_i;
        [x, y, z]
    }

    /// Compute the SV clock correction `Delta_t_SV` in seconds at GPS time of week `gps_sow`
    /// per IS-GPS-200N §20.3.3.3.3.1 (polynomial plus relativistic term `Delta_t_r`, without `T_GD`).
    ///
    /// GPS system time relates to SV code phase time by `t = t_SV - Delta_t_SV`.
    pub fn clock(&self, gps_sow: f64) -> f64 {
        let (ek, _, _, e, sqrt_a) = self.eccentric_anomaly(gps_sow);
        let toc = libm::ldexp(f64::from(self.t_oc), 4);
        let af0 = libm::ldexp(f64::from(self.a_f0), -31);
        let af1 = libm::ldexp(f64::from(self.a_f1), -43);
        let af2 = libm::ldexp(f64::from(self.a_f2), -55);

        let dt = wrap_half_week(gps_sow - toc);
        let dt_r = RELATIVITY_F * e * sqrt_a * libm::sin(ek);
        af0 + af1 * dt + af2 * dt * dt + dt_r
    }

    /// Compute the single-frequency L1 C/A SV clock correction `(Delta_t_SV)_L1C/A = Delta_t_SV - T_GD`
    /// in seconds per IS-GPS-200N §20.3.3.3.3.2.
    pub fn clock_l1_ca(&self, gps_sow: f64) -> f64 {
        let t_gd = libm::ldexp(f64::from(self.t_gd), -31);
        self.clock(gps_sow) - t_gd
    }
}

/// Raw, unscaled integer ionospheric (Klobuchar) and UTC parameters from Subframe 4 Page 18
/// (SV/Page ID = 56) per IS-GPS-200N Figure 20-1 (sheet 8), Table 20-IX, and Table 20-X.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct IonoUtc {
    /// Klobuchar `alpha_0` (8 bits signed, scale `2^-30` s).
    pub alpha0: i8,
    /// Klobuchar `alpha_1` (8 bits signed, scale `2^-27` s/semi-circle).
    pub alpha1: i8,
    /// Klobuchar `alpha_2` (8 bits signed, scale `2^-24` s/semi-circle^2).
    pub alpha2: i8,
    /// Klobuchar `alpha_3` (8 bits signed, scale `2^-24` s/semi-circle^3).
    pub alpha3: i8,
    /// Klobuchar `beta_0` (8 bits signed, scale `2^11` s).
    pub beta0: i8,
    /// Klobuchar `beta_1` (8 bits signed, scale `2^14` s/semi-circle).
    pub beta1: i8,
    /// Klobuchar `beta_2` (8 bits signed, scale `2^16` s/semi-circle^2).
    pub beta2: i8,
    /// Klobuchar `beta_3` (8 bits signed, scale `2^16` s/semi-circle^3).
    pub beta3: i8,
    /// UTC first-order polynomial term `A_1` (24 bits signed, scale `2^-50` s/s).
    pub a1: i32,
    /// UTC constant polynomial term `A_0` (32 bits signed, scale `2^-30` s).
    pub a0: i32,
    /// UTC reference time of week `t_ot` (8 bits unsigned, scale `2^12` s).
    pub t_ot: u8,
    /// UTC reference week number `WN_t` (8 bits unsigned, modulo 256 weeks).
    pub wn_t: u8,
    /// Current leap second count `Delta_t_LS` (8 bits signed, seconds).
    pub dt_ls: i8,
    /// Future leap second week number `WN_LSF` (8 bits unsigned, modulo 256 weeks).
    pub wn_lsf: u8,
    /// Future leap second day number `DN` (8 bits unsigned, `1..=7`).
    pub dn: u8,
    /// Future leap second count `Delta_t_LSF` (8 bits signed, seconds).
    pub dt_lsf: i8,
}

impl IonoUtc {
    /// Extract [`IonoUtc`] from a Subframe 4 Page 18 (`id == 4`, `sv_id == 56`) subframe.
    ///
    /// Returns `None` if the subframe is not Subframe 4 Page 18 or if any word failed parity.
    pub fn from_subframe(sf: &Subframe) -> Option<Self> {
        if sf.id != 4 || !sf.all_parity_ok() {
            return None;
        }
        let d = &sf.data;
        let sv_id = bits_u32(d[2], 3, 6);
        if sv_id != 56 {
            return None;
        }
        Some(Self {
            alpha0: sign_extend(bits_u32(d[2], 9, 8), 8) as i8,
            alpha1: sign_extend(bits_u32(d[2], 17, 8), 8) as i8,
            alpha2: sign_extend(bits_u32(d[3], 1, 8), 8) as i8,
            alpha3: sign_extend(bits_u32(d[3], 9, 8), 8) as i8,
            beta0: sign_extend(bits_u32(d[3], 17, 8), 8) as i8,
            beta1: sign_extend(bits_u32(d[4], 1, 8), 8) as i8,
            beta2: sign_extend(bits_u32(d[4], 9, 8), 8) as i8,
            beta3: sign_extend(bits_u32(d[4], 17, 8), 8) as i8,
            a1: sign_extend(bits_u32(d[5], 1, 24), 24),
            a0: ((bits_u32(d[6], 1, 24) << 8) | bits_u32(d[7], 1, 8)) as i32,
            t_ot: bits_u32(d[7], 9, 8) as u8,
            wn_t: bits_u32(d[7], 17, 8) as u8,
            dt_ls: sign_extend(bits_u32(d[8], 1, 8), 8) as i8,
            wn_lsf: bits_u32(d[8], 9, 8) as u8,
            dn: bits_u32(d[8], 17, 8) as u8,
            dt_lsf: sign_extend(bits_u32(d[9], 1, 8), 8) as i8,
        })
    }
}
