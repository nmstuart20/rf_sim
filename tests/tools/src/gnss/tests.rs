use super::acq::{AcqOptions, acquire, chi2_ratio_survival, chi2_ratio_threshold};
use super::ca::{CA_CODE_LEN, ca_code, ca_code_bpsk};
use super::fft::Radix2Fft;
use super::lnav::{
    Ephemeris, IonoUtc, TLM_PREAMBLE, compute_parity, decode, decode_bits, decode_word,
};
use super::nav::{rotate_ecef_sagnac, solve_position};
use super::track::{TrackOptions, track};
use super::{CA_CHIP_RATE_HZ, Iq, L1_HZ, SPEED_OF_LIGHT_MPS};
use core::f64::consts::TAU;

// ---------------------------------------------------------------------------
// Independent test-only PRNG, LNAV encoder, and baseband IQ signal generator
// ---------------------------------------------------------------------------

struct Xorshift64 {
    state: u64,
}

impl Xorshift64 {
    fn new(seed: u64) -> Self {
        Self { state: seed.max(1) }
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.state;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.state = x;
        x
    }

    /// Uniform float in `(0, 1)`.
    fn next_f64(&mut self) -> f64 {
        let bits = self.next_u64() >> 11;
        ((bits as f64) + 0.5) * (1.0 / ((1u64 << 53) as f64))
    }

    /// Standard complex Gaussian pair `(n_i, n_q)` with `Var(n_i) = Var(n_q) = sigma^2`.
    fn next_complex_gaussian(&mut self, sigma: f64) -> Iq {
        let u1 = self.next_f64();
        let u2 = self.next_f64();
        let r = (-2.0 * libm::log(u1)).sqrt() * sigma;
        let (s, c) = libm::sincos(TAU * u2);
        Iq { i: r * c, q: r * s }
    }
}

/// Encode a 24-bit source word `d1..d24` into a 30-bit transmitted word `D1..D30`.
fn encode_word(data24: u32, d29_star: u8, d30_star: u8) -> u32 {
    let parity = u32::from(compute_parity(data24, d29_star, d30_star));
    let tx_d = if (d30_star & 1) != 0 {
        (data24 & 0x00FF_FFFF) ^ 0x00FF_FFFF
    } else {
        data24 & 0x00FF_FFFF
    };
    (tx_d << 6) | parity
}

/// Encode a 22-bit source word (HOW or Word 10), solving the 2 non-information bits
/// `d23, d24` so that transmitted parity bits `D29` and `D30` are both `0`.
fn encode_word_solve_t(data22_shifted: u32, d29_star: u8, d30_star: u8) -> u32 {
    let base = data22_shifted & 0x00FF_FFFC;
    for t in 0..4u32 {
        let w = encode_word(base | t, d29_star, d30_star);
        if (w & 0b11) == 0 {
            return w;
        }
    }
    unreachable!("Hamming (32,26) parity always admits a t in 0..4 forcing D29=D30=0")
}

/// Encode a full 10-word subframe given source words `d[0..10]` (where `d[1]` and `d[9]`
/// have their bottom 2 bits solved automatically for `D29 = D30 = 0`).
fn encode_subframe(mut src: [u32; 10]) -> [u32; 10] {
    let mut words = [0u32; 10];
    let mut d29 = 0u8;
    let mut d30 = 0u8;
    for i in 0..10 {
        let w = if i == 1 || i == 9 {
            encode_word_solve_t(src[i], d29, d30)
        } else {
            encode_word(src[i], d29, d30)
        };
        words[i] = w;
        // Record solved bits if needed.
        src[i] = decode_word(w, d29, d30).0;
        d29 = ((w >> 1) & 1) as u8;
        d30 = (w & 1) as u8;
    }
    assert_eq!(d29, 0);
    assert_eq!(d30, 0);
    words
}

fn make_tlm(tlm_msg: u32) -> u32 {
    (u32::from(TLM_PREAMBLE) << 16) | ((tlm_msg & 0x3FFF) << 2)
}

fn make_how(tow_count: u32, alert: bool, anti_spoof: bool, sf_id: u8) -> u32 {
    ((tow_count & 0x1FFFF) << 7)
        | (u32::from(alert) << 6)
        | (u32::from(anti_spoof) << 5)
        | (u32::from(sf_id & 0x7) << 2)
}

fn pack_sf1(eph: &Ephemeris, tow_count: u32) -> [u32; 10] {
    let w1 = make_tlm(0x1234);
    let w2 = make_how(tow_count, false, true, 1);
    let w3 = (u32::from(eph.wn & 0x3FF) << 14)
        | (u32::from(eph.codes_on_l2 & 0x3) << 12)
        | (u32::from(eph.ura_index & 0xF) << 8)
        | (u32::from(eph.sv_health & 0x3F) << 2)
        | u32::from((eph.iodc >> 8) & 0x3);
    let w4 = u32::from(eph.l2_p_data_flag) << 23;
    let w5 = 0;
    let w6 = 0;
    let w7 = u32::from(eph.t_gd as u8);
    let w8 = (u32::from((eph.iodc & 0xFF) as u8) << 16) | u32::from(eph.t_oc);
    let w9 = (u32::from(eph.a_f2 as u8) << 16) | u32::from(eph.a_f1 as u16);
    let w10 = ((eph.a_f0 as u32) & 0x3F_FFFF) << 2;
    encode_subframe([w1, w2, w3, w4, w5, w6, w7, w8, w9, w10])
}

fn pack_sf2(eph: &Ephemeris, tow_count: u32) -> [u32; 10] {
    let w1 = make_tlm(0x1234);
    let w2 = make_how(tow_count, false, true, 2);
    let w3 = (u32::from(eph.iode_sf2) << 16) | u32::from(eph.c_rs as u16);
    let m0_u = eph.m_0 as u32;
    let w4 = (u32::from(eph.delta_n as u16) << 8) | ((m0_u >> 24) & 0xFF);
    let w5 = m0_u & 0xFF_FFFF;
    let w6 = (u32::from(eph.c_uc as u16) << 8) | ((eph.e >> 24) & 0xFF);
    let w7 = eph.e & 0xFF_FFFF;
    let w8 = (u32::from(eph.c_us as u16) << 8) | ((eph.sqrt_a >> 24) & 0xFF);
    let w9 = eph.sqrt_a & 0xFF_FFFF;
    let w10 = (u32::from(eph.t_oe) << 8)
        | (u32::from(eph.fit_interval_flag) << 7)
        | (u32::from(eph.aodo & 0x1F) << 2);
    encode_subframe([w1, w2, w3, w4, w5, w6, w7, w8, w9, w10])
}

fn pack_sf3(eph: &Ephemeris, tow_count: u32) -> [u32; 10] {
    let w1 = make_tlm(0x1234);
    let w2 = make_how(tow_count, false, true, 3);
    let om0_u = eph.omega_0 as u32;
    let i0_u = eph.i_0 as u32;
    let om_u = eph.omega as u32;
    let w3 = (u32::from(eph.c_ic as u16) << 8) | ((om0_u >> 24) & 0xFF);
    let w4 = om0_u & 0xFF_FFFF;
    let w5 = (u32::from(eph.c_is as u16) << 8) | ((i0_u >> 24) & 0xFF);
    let w6 = i0_u & 0xFF_FFFF;
    let w7 = (u32::from(eph.c_rc as u16) << 8) | ((om_u >> 24) & 0xFF);
    let w8 = om_u & 0xFF_FFFF;
    let w9 = (eph.omega_dot as u32) & 0xFF_FFFF;
    let w10 = (u32::from(eph.iode_sf3) << 16) | (u32::from((eph.idot as u16) & 0x3FFF) << 2);
    encode_subframe([w1, w2, w3, w4, w5, w6, w7, w8, w9, w10])
}

fn pack_sf4_page18(iu: &IonoUtc, tow_count: u32) -> [u32; 10] {
    let w1 = make_tlm(0x1234);
    let w2 = make_how(tow_count, false, true, 4);
    let data_id = 0b01u32;
    let sv_id = 56u32;
    let a0_u = iu.a0 as u32;
    let w3 = (data_id << 22)
        | (sv_id << 16)
        | (u32::from(iu.alpha0 as u8) << 8)
        | u32::from(iu.alpha1 as u8);
    let w4 = (u32::from(iu.alpha2 as u8) << 16)
        | (u32::from(iu.alpha3 as u8) << 8)
        | u32::from(iu.beta0 as u8);
    let w5 = (u32::from(iu.beta1 as u8) << 16)
        | (u32::from(iu.beta2 as u8) << 8)
        | u32::from(iu.beta3 as u8);
    let w6 = (iu.a1 as u32) & 0xFF_FFFF;
    let w7 = (a0_u >> 8) & 0xFF_FFFF;
    let w8 = ((a0_u & 0xFF) << 16) | (u32::from(iu.t_ot) << 8) | u32::from(iu.wn_t);
    let w9 = (u32::from(iu.dt_ls as u8) << 16) | (u32::from(iu.wn_lsf) << 8) | u32::from(iu.dn);
    let w10 = u32::from(iu.dt_lsf as u8) << 16;
    encode_subframe([w1, w2, w3, w4, w5, w6, w7, w8, w9, w10])
}

fn words_to_bits(words: &[[u32; 10]]) -> Vec<u8> {
    let mut bits = Vec::with_capacity(words.len() * 300);
    for sf in words {
        for &w in sf {
            for shift in (0..30).rev() {
                bits.push(((w >> shift) & 1) as u8);
            }
        }
    }
    bits
}

fn sample_ephemeris() -> Ephemeris {
    // Realistic GPS MEO orbital & clock parameters with both positive and negative signed fields.
    Ephemeris {
        wn: 345,
        codes_on_l2: 1,
        ura_index: 2,
        sv_health: 0,
        iodc: 0x15A, // 10-bit; 8 LSBs = 0x5A = 90
        l2_p_data_flag: false,
        t_gd: -11,
        t_oc: 18_000, // 288_000 s
        a_f2: -1,
        a_f1: -420,
        a_f0: -125_432,

        iode_sf2: 0x5A,
        c_rs: -1_024,
        delta_n: 12_345,
        m_0: -512_345_678,
        c_uc: -1_450,
        e: 42_000_000, // ~0.00489
        c_us: 3_210,
        sqrt_a: 2_701_975_552, // ~5153.6 m^(1/2) -> A ~ 26_559.6 km
        t_oe: 18_000,          // 288_000 s
        fit_interval_flag: false,
        aodo: 7,

        c_ic: -82,
        omega_0: 823_456_789,
        c_is: 95,
        i_0: 656_000_000, // ~0.3055 semi-circles ~ 55.0 deg
        c_rc: 7_890,
        omega: -412_345_678,
        omega_dot: -22_000, // ~ -7.9e-9 rad/s
        iode_sf3: 0x5A,
        idot: -450,
    }
}

fn sample_iono_utc() -> IonoUtc {
    IonoUtc {
        alpha0: 12,
        alpha1: -18,
        alpha2: -59,
        alpha3: 74,
        beta0: 44,
        beta1: -32,
        beta2: -64,
        beta3: 112,
        a1: -3_456,
        a0: -123_456_789,
        t_ot: 99,
        wn_t: 210,
        dt_ls: 18,
        wn_lsf: 215,
        dn: 5,
        dt_lsf: 18,
    }
}

/// Independent synthetic GPS L1 C/A baseband signal generator with Doppler + Doppler rate,
/// coherently coupled code Doppler, arbitrary initial code phase and bit phase, and AWGN.
struct SyntheticSignal {
    ca_bpsk: [f64; CA_CODE_LEN],
    fs_hz: f64,
    center_offset_hz: f64,
    doppler_hz: f64,
    doppler_rate_hz_s: f64,
    /// Continuous code phase in chips at sample 0 (can exceed 1023 to encode initial bit/epoch offset).
    init_total_chips: f64,
    init_carrier_phase_rad: f64,
    amplitude: f64,
    noise_sigma: f64,
    nav_bits: Vec<u8>,
    dropout_after_sample: Option<u64>,
    rng: Xorshift64,
}

impl SyntheticSignal {
    #[allow(clippy::too_many_arguments)]
    fn new(
        prn: u8,
        fs_hz: f64,
        center_offset_hz: f64,
        doppler_hz: f64,
        doppler_rate_hz_s: f64,
        init_total_chips: f64,
        init_carrier_phase_rad: f64,
        cn0_db_hz: f64,
        nav_bits: Vec<u8>,
        seed: u64,
    ) -> Self {
        let ca_bpsk = ca_code_bpsk(prn).expect("valid PRN");
        let amplitude = 1.0;
        let noise_sigma = if cn0_db_hz.is_finite() {
            let cn0_lin = libm::pow(10.0, cn0_db_hz / 10.0);
            amplitude * (fs_hz / (2.0 * cn0_lin)).sqrt()
        } else {
            0.0
        };
        Self {
            ca_bpsk,
            fs_hz,
            center_offset_hz,
            doppler_hz,
            doppler_rate_hz_s,
            init_total_chips,
            init_carrier_phase_rad,
            amplitude,
            noise_sigma,
            nav_bits,
            dropout_after_sample: None,
            rng: Xorshift64::new(seed),
        }
    }

    /// Exact total chip count at continuous sample index `s`.
    fn total_chips_at_sample(&self, sample_f: f64) -> f64 {
        let t = sample_f / self.fs_hz;
        let carrier_cycles_dopp = self.doppler_hz * t + 0.5 * self.doppler_rate_hz_s * t * t;
        self.init_total_chips
            + CA_CHIP_RATE_HZ * t
            + carrier_cycles_dopp * (CA_CHIP_RATE_HZ / L1_HZ)
    }

    /// Exact fractional sample index where `target_total_chips` occurs (Newton solve).
    fn sample_at_total_chips(&self, target_total_chips: f64) -> f64 {
        let mut s = (target_total_chips - self.init_total_chips) * self.fs_hz / CA_CHIP_RATE_HZ;
        for _ in 0..8 {
            let f = self.total_chips_at_sample(s) - target_total_chips;
            let t = s / self.fs_hz;
            let f_d = self.doppler_hz + self.doppler_rate_hz_s * t;
            let df_ds = CA_CHIP_RATE_HZ * (1.0 + f_d / L1_HZ) / self.fs_hz;
            s -= f / df_ds;
        }
        s
    }

    /// Fill `out` starting at global sample index `first_sample` (deterministic per sample block).
    fn generate(&mut self, first_sample: u64, out: &mut [Iq]) {
        let inv_fs = 1.0 / self.fs_hz;
        let code_ratio = CA_CHIP_RATE_HZ / L1_HZ;

        for (k, dst) in out.iter_mut().enumerate() {
            let n = first_sample + (k as u64);
            let noise = if self.noise_sigma > 0.0 {
                self.rng.next_complex_gaussian(self.noise_sigma)
            } else {
                Iq::default()
            };

            if let Some(drop) = self.dropout_after_sample
                && n >= drop
            {
                *dst = noise;
                continue;
            }

            let t = (n as f64) * inv_fs;
            let dopp_cyc = self.doppler_hz * t + 0.5 * self.doppler_rate_hz_s * t * t;
            let total_cyc = self.center_offset_hz * t + dopp_cyc;
            let phase = self.init_carrier_phase_rad + TAU * (total_cyc - libm::floor(total_cyc));
            let (s_ph, c_ph) = libm::sincos(phase);

            let total_chips = self.init_total_chips + CA_CHIP_RATE_HZ * t + dopp_cyc * code_ratio;
            let chip_total_idx = libm::floor(total_chips) as u64;
            let ca_idx = (chip_total_idx % (CA_CODE_LEN as u64)) as usize;
            let bit_idx = (chip_total_idx / ((CA_CODE_LEN as u64) * 20)) as usize;
            let data_bit = self.nav_bits[bit_idx % self.nav_bits.len()];
            let data_sign = if data_bit == 0 { 1.0 } else { -1.0 };
            let mod_sign = self.amplitude * data_sign * self.ca_bpsk[ca_idx];

            *dst = Iq {
                i: mod_sign * c_ph + noise.i,
                q: mod_sign * s_ph + noise.q,
            };
        }
    }
}

// ---------------------------------------------------------------------------
// 1. Gold Code Tests (Table 3-Ia octal + auto/cross-correlation {-65,-1,63})
// ---------------------------------------------------------------------------

#[test]
fn ca_code_matches_is_gps_200n_table_3_ia() {
    // First 10 chips in octal from IS-GPS-200N Table 3-Ia (pages 6-7).
    const EXPECTED_OCTAL: [u16; 32] = [
        0o1440, 0o1620, 0o1710, 0o1744, 0o1133, 0o1455, 0o1131, 0o1454, // PRN 1..8
        0o1626, 0o1504, 0o1642, 0o1750, 0o1764, 0o1772, 0o1775, 0o1776, // PRN 9..16
        0o1156, 0o1467, 0o1633, 0o1715, 0o1746, 0o1763, 0o1063, 0o1706, // PRN 17..24
        0o1743, 0o1761, 0o1770, 0o1774, 0o1127, 0o1453, 0o1625, 0o1712, // PRN 25..32
    ];

    assert_eq!(ca_code(0), None);
    assert_eq!(ca_code(33), None);

    for prn in 1..=32u8 {
        let code = ca_code(prn).expect("valid PRN");
        let mut first10 = 0u16;
        for &c in &code[..10] {
            assert!(c <= 1);
            first10 = (first10 << 1) | u16::from(c);
        }
        assert_eq!(
            first10,
            EXPECTED_OCTAL[usize::from(prn - 1)],
            "PRN {prn}: got {first10:04o}, expected {:04o}",
            EXPECTED_OCTAL[usize::from(prn - 1)]
        );
    }
}

#[test]
fn ca_code_gold_auto_and_cross_correlation() {
    let codes: Vec<[i32; CA_CODE_LEN]> = (1..=32)
        .map(|prn| {
            let c = ca_code(prn).unwrap();
            let mut v = [0i32; CA_CODE_LEN];
            for i in 0..CA_CODE_LEN {
                v[i] = if c[i] == 0 { 1 } else { -1 };
            }
            v
        })
        .collect();

    // Autocorrelation for all 32 PRNs.
    for (idx, c) in codes.iter().enumerate() {
        for lag in 0..CA_CODE_LEN {
            let mut sum = 0i32;
            for i in 0..CA_CODE_LEN {
                sum += c[i] * c[(i + lag) % CA_CODE_LEN];
            }
            if lag == 0 {
                assert_eq!(sum, 1023, "PRN {} lag 0", idx + 1);
            } else {
                assert!(
                    matches!(sum, -65 | -1 | 63),
                    "PRN {} lag {} auto-corr = {sum}",
                    idx + 1,
                    lag
                );
            }
        }
    }

    // Cross-correlation for a broad set of PRN pairs across all 1023 lags.
    let pairs = [(0, 1), (0, 15), (4, 18), (6, 23), (11, 31), (20, 29)];
    for &(a, b) in &pairs {
        for lag in 0..CA_CODE_LEN {
            let mut sum = 0i32;
            for i in 0..CA_CODE_LEN {
                sum += codes[a][i] * codes[b][(i + lag) % CA_CODE_LEN];
            }
            assert!(
                matches!(sum, -65 | -1 | 63),
                "PRN {}/{} lag {} cross-corr = {sum}",
                a + 1,
                b + 1,
                lag
            );
        }
    }
}

// ---------------------------------------------------------------------------
// 2. FFT Correctness Test
// ---------------------------------------------------------------------------

#[test]
fn radix2_fft_matches_naive_dft_and_roundtrips() {
    let n = 64;
    let fft = Radix2Fft::new(n);
    let mut rng = Xorshift64::new(0x1234_5678);
    let orig: Vec<Iq> = (0..n).map(|_| rng.next_complex_gaussian(1.0)).collect();

    // Naive DFT reference.
    let mut naive = vec![Iq::default(); n];
    for (k, dst) in naive.iter_mut().enumerate() {
        let mut re = 0.0;
        let mut im = 0.0;
        for (m, &x) in orig.iter().enumerate() {
            let ang = -TAU * ((k * m) as f64) / (n as f64);
            let (s, c) = libm::sincos(ang);
            re += x.i * c - x.q * s;
            im += x.i * s + x.q * c;
        }
        *dst = Iq { i: re, q: im };
    }

    let mut buf = orig.clone();
    fft.forward(&mut buf);
    for (a, b) in buf.iter().zip(&naive) {
        assert!((a.i - b.i).abs() < 1e-11 && (a.q - b.q).abs() < 1e-11);
    }

    fft.inverse(&mut buf);
    for (a, b) in buf.iter().zip(&orig) {
        assert!((a.i - b.i).abs() < 1e-12 && (a.q - b.q).abs() < 1e-12);
    }
}

// ---------------------------------------------------------------------------
// 3. LNAV Parity, Hand-Checked Word, Polarity Inversion, Ephemeris & IonoUtc
// ---------------------------------------------------------------------------

#[test]
fn lnav_parity_hand_checked_words_and_single_bit_error_detection() {
    // Hand-checked Word A (from IS-GPS-200N Table 20-XIV):
    // d29*=0, d30*=0, data24 = 0x8B0000 (preamble 10001011, active bits d1,d5,d7,d8).
    // D25={1,5}->0, D26={7}->1, D27={1,5,7,8}->0, D28={5,8}->0, D29={1,5,7}->1, D30={5,8}->0
    // => parity = 0b010010 = 0x12, word30 = (0x8B0000 << 6) | 0x12 = 0x22C0_0012.
    let hand_w1: u32 = 0x22C0_0012;
    assert_eq!(compute_parity(0x8B0000, 0, 0), 0x12);
    assert_eq!(decode_word(hand_w1, 0, 0), (0x8B0000, true));

    // Hand-checked Word B:
    // d29*=1, d30*=1, data24 = 0x000001 (only d24=1).
    // D25=1, D26=1^1=0, D27=1, D28=1, D29=1^1=0, D30=1^1=0 => parity = 0b101100 = 0x2C.
    // Transmitted D1..D24 inverted by d30*=1 => 0xFFFFFE, word30 = 0x3FFF_FFAC.
    let hand_w2: u32 = 0x3FFF_FFAC;
    assert_eq!(compute_parity(0x000001, 1, 1), 0x2C);
    assert_eq!(decode_word(hand_w2, 1, 1), (0x000001, true));

    // Round-trip & single-bit error detection across all 30 bit positions and all (d29*, d30*).
    let test_words = [0x000000u32, 0x8B1234, 0x5A_A55A, 0xFF_FFFF, 0x13_579B];
    for &data24 in &test_words {
        for d29 in 0..=1u8 {
            for d30 in 0..=1u8 {
                let w = encode_word(data24, d29, d30);
                let (dec, ok) = decode_word(w, d29, d30);
                assert!(ok);
                assert_eq!(dec, data24);

                for bit in 0..30 {
                    let corrupted = w ^ (1u32 << bit);
                    let (_, ok_bad) = decode_word(corrupted, d29, d30);
                    assert!(
                        !ok_bad,
                        "single-bit flip at bit {bit} not detected for data={data24:#x}"
                    );
                }
            }
        }
    }
}

#[test]
fn lnav_decode_normal_and_inverted_polarity_ephemeris_and_iono_utc() {
    let eph = sample_ephemeris();
    let iu = sample_iono_utc();
    let tow0 = 48_000u32;

    let sf1 = pack_sf1(&eph, tow0);
    let sf2 = pack_sf2(&eph, tow0 + 1);
    let sf3 = pack_sf3(&eph, tow0 + 2);
    let sf4 = pack_sf4_page18(&iu, tow0 + 3);
    let sf5 = encode_subframe([
        make_tlm(0x1234),
        make_how(tow0 + 4, false, true, 5),
        0x555555,
        0xAAAAAA,
        0x123456,
        0x654321,
        0x0F0F0F,
        0xF0F0F0,
        0x010203,
        0x040500,
    ]);

    // Prepend 47 leading garbage bits (ending with `0, 0` before sf1, just like a real word 10).
    let mut bits = vec![1u8, 0, 1, 1, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0, 1, 0];
    bits.resize(45, 1);
    bits.push(0);
    bits.push(0);
    bits.extend_from_slice(&words_to_bits(&[sf1, sf2, sf3, sf4, sf5]));

    for invert in [false, true] {
        let stream: Vec<u8> = if invert {
            bits.iter().map(|&b| b ^ 1).collect()
        } else {
            bits.clone()
        };
        let decoded = decode_bits(&stream);
        assert_eq!(decoded.len(), 5, "invert={invert}");
        for (idx, sf) in decoded.iter().enumerate() {
            assert_eq!(sf.id, (idx + 1) as u8);
            assert_eq!(sf.tow_count, tow0 + (idx as u32));
            assert_eq!(sf.start_sample, (47 + 300 * idx) as f64);
            assert!(sf.all_parity_ok());
        }
        assert_eq!(decoded[0].words, sf1);
        assert_eq!(decoded[1].words, sf2);
        assert_eq!(decoded[2].words, sf3);
        assert_eq!(decoded[3].words, sf4);
        assert_eq!(decoded[4].words, sf5);

        let eph_dec = Ephemeris::from_subframes(&decoded).expect("valid ephemeris");
        assert_eq!(eph_dec, eph);
        assert!(eph_dec.is_consistent());

        let iu_dec = IonoUtc::from_subframe(&decoded[3]).expect("valid SF4 page 18");
        assert_eq!(iu_dec, iu);
        assert_eq!(IonoUtc::from_subframe(&decoded[0]), None);
    }

    // Verify IODC/IODE inconsistency is rejected.
    let mut bad_eph = eph;
    bad_eph.iode_sf3 = eph.iode_sf3.wrapping_add(1);
    let bad_sfs = decode_bits(&words_to_bits(&[
        pack_sf1(&bad_eph, tow0),
        pack_sf2(&bad_eph, tow0 + 1),
        pack_sf3(&bad_eph, tow0 + 2),
    ]));
    assert_eq!(bad_sfs.len(), 3);
    assert_eq!(Ephemeris::from_subframes(&bad_sfs), None);
}

// ---------------------------------------------------------------------------
// 4. Broadcast Orbit, Clock & Least-Squares Positioning (with Sagnac)
// ---------------------------------------------------------------------------

#[test]
fn ephemeris_orbit_clock_and_least_squares_position_solution() {
    let base_eph = sample_ephemeris();
    let t_eval = 288_300.0; // toe + 300 s

    // Verify GPS MEO orbit radius (~26,560 km) and clock correction sanity.
    let pos = base_eph.position(t_eval);
    let radius = (pos[0] * pos[0] + pos[1] * pos[1] + pos[2] * pos[2]).sqrt();
    assert!(
        (26_000_000.0..27_200_000.0).contains(&radius),
        "unexpected orbital radius {radius}"
    );
    let clk = base_eph.clock(t_eval);
    let clk_l1 = base_eph.clock_l1_ca(t_eval);
    let expected_tgd = libm::ldexp(f64::from(base_eph.t_gd), -31);
    assert!(((clk - clk_l1) - expected_tgd).abs() < 1e-18);

    // Build a 6-satellite constellation by varying ascending node and mean anomaly.
    let rx_true = [1_113_194.9, -4_844_555.2, 3_989_012.7]; // ~mid-latitude surface ECEF
    let rx_bias_m = 43_210.5; // ~144 microseconds receiver clock bias

    let configs: [(i32, i32, i32); 6] = [
        (-900_000_000, -400_000_000, 656_000_000),
        (-300_000_000, 200_000_000, 656_000_000),
        (300_000_000, -100_000_000, 656_000_000),
        (900_000_000, 600_000_000, 656_000_000),
        (1_400_000_000, -800_000_000, 656_000_000),
        (-1_500_000_000, 900_000_000, 656_000_000),
    ];

    let mut obs = Vec::new();
    for &(omega0, m0, i0) in &configs {
        let mut e = base_eph;
        e.omega_0 = omega0;
        e.m_0 = m0;
        e.i_0 = i0;
        let sat_tx = e.position(t_eval);

        // Compute exact geometric range including Sagnac Earth rotation.
        let mut transit_s = 0.070;
        for _ in 0..6 {
            let sat_rx = rotate_ecef_sagnac(sat_tx, transit_s);
            let dx = sat_rx[0] - rx_true[0];
            let dy = sat_rx[1] - rx_true[1];
            let dz = sat_rx[2] - rx_true[2];
            transit_s = (dx * dx + dy * dy + dz * dz).sqrt() / SPEED_OF_LIGHT_MPS;
        }
        let sat_rx = rotate_ecef_sagnac(sat_tx, transit_s);
        let dx = sat_rx[0] - rx_true[0];
        let dy = sat_rx[1] - rx_true[1];
        let dz = sat_rx[2] - rx_true[2];
        let geom_range = (dx * dx + dy * dy + dz * dz).sqrt();
        obs.push((sat_tx, geom_range + rx_bias_m));
    }

    let sol = solve_position(&obs).expect("position solution");
    let err_m = ((sol.ecef_m[0] - rx_true[0]) * (sol.ecef_m[0] - rx_true[0])
        + (sol.ecef_m[1] - rx_true[1]) * (sol.ecef_m[1] - rx_true[1])
        + (sol.ecef_m[2] - rx_true[2]) * (sol.ecef_m[2] - rx_true[2]))
        .sqrt();
    assert!(err_m < 1e-6, "position error {err_m} m");
    assert!(
        (sol.clock_bias_m - rx_bias_m).abs() < 1e-6,
        "clock bias error {} m",
        sol.clock_bias_m - rx_bias_m
    );
    assert!(sol.rms_residual_m < 1e-6);
    assert!(sol.gdop > 0.0 && sol.gdop < 10.0);

    // Fewer than 4 satellites must return None.
    assert_eq!(solve_position(&obs[..3]), None);
}

// ---------------------------------------------------------------------------
// 5. Acquisition Tests (±6 kHz at 43 dB-Hz, Refinement at 45 dB-Hz, Noise PFA)
// ---------------------------------------------------------------------------

#[test]
fn chi2_threshold_monotonic_and_exact() {
    for k in [1usize, 2, 4, 8] {
        let p = 1e-9;
        let gamma = chi2_ratio_threshold(k, p);
        let surv = chi2_ratio_survival(k, gamma);
        assert!(surv <= p * 1.05, "k={k}, surv={surv}, p={p}");
        assert!(chi2_ratio_survival(k, gamma * 0.99) >= p * 0.5);
    }
}

#[test]
fn acquisition_over_plus_minus_6khz_at_43db_hz_and_arbitrary_fs() {
    // Test across ±6 kHz Dopplers, arbitrary sample rates (4.0 MS/s and 2.6 MS/s),
    // data-bit transitions inside the acquisition window, and non-zero center_offset_hz.
    let cases: &[(u8, f64, f64, f64, f64, u64)] = &[
        (1, 4_000_000.0, 0.0, -5_842.3, 123.45, 101),
        (7, 4_000_000.0, 0.0, -2_130.7, 891.20, 202),
        (14, 2_600_000.0, 0.0, 37.8, 0.40, 303),
        (23, 2_600_000.0, 12_500.0, 3_415.2, 512.75, 404),
        (32, 4_000_000.0, 0.0, 5_912.6, 1022.65, 505),
    ];

    // Alternating nav bits guarantee a bit transition every 20 ms!
    let nav_bits = vec![0u8, 1, 0, 1, 0, 1, 0, 1];

    for &(prn, fs_hz, center_off, true_doppler, true_code_phase, seed) in cases {
        // Place a bit transition right in the middle of the first 10 ms by starting at
        // 15 ms + true_code_phase chips into a bit.
        let init_total_chips = 15.0 * (CA_CODE_LEN as f64) + true_code_phase;
        let mut sig = SyntheticSignal::new(
            prn,
            fs_hz,
            center_off,
            true_doppler,
            0.0,
            init_total_chips,
            0.7,
            43.0,
            nav_bits.clone(),
            seed,
        );

        let n_samples = (fs_hz * 0.045) as usize; // 45 ms
        let mut iq = vec![Iq::default(); n_samples];
        sig.generate(0, &mut iq);

        let opts = AcqOptions {
            center_offset_hz: center_off,
            doppler_span_hz: 6_200.0,
            doppler_step_hz: None,
            coherent_ms: 5,
            noncoherent_sums: 2,
            pfa: 1e-4,
        };
        let acq = acquire(&iq, fs_hz, prn, &opts);
        assert!(
            acq.detected,
            "PRN {prn} at {true_doppler} Hz (fs={fs_hz}) not detected: p2n={:.2}, thr={:.2}",
            acq.peak_to_noise, acq.threshold
        );

        let dopp_err = (acq.doppler_hz - true_doppler).abs();
        let mut code_err = (acq.code_phase_chips - true_code_phase).abs();
        if code_err > 511.5 {
            code_err = (CA_CODE_LEN as f64) - code_err;
        }
        assert!(
            dopp_err < 10.0,
            "PRN {prn}: doppler error {dopp_err:.2} Hz (est={:.2}, true={:.2})",
            acq.doppler_hz,
            true_doppler
        );
        assert!(
            code_err < 0.04,
            "PRN {prn}: code error {code_err:.4} chips (est={:.4}, true={:.4})",
            acq.code_phase_chips,
            true_code_phase
        );
    }
}

#[test]
fn acquisition_refinement_accuracy_at_45db_hz() {
    let fs_hz = 4_000_000.0;
    let nav_bits = vec![0u8, 1, 1, 0, 1, 0, 0, 1];
    let opts = AcqOptions {
        center_offset_hz: 0.0,
        doppler_span_hz: 6_000.0,
        doppler_step_hz: None,
        coherent_ms: 5,
        noncoherent_sums: 2,
        pfa: 1e-4,
    };

    let trials: &[(u8, f64, f64, u64)] = &[
        (3, -4_321.7, 234.56, 1001),
        (11, 1_876.3, 678.91, 1002),
        (19, -512.4, 901.23, 1003),
        (27, 4_987.1, 45.67, 1004),
    ];

    let mut max_code_err = 0.0f64;
    let mut max_dopp_err = 0.0f64;

    for &(prn, true_dopp, true_code, seed) in trials {
        let mut sig = SyntheticSignal::new(
            prn,
            fs_hz,
            0.0,
            true_dopp,
            0.0,
            7.0 * (CA_CODE_LEN as f64) + true_code,
            1.1,
            45.0,
            nav_bits.clone(),
            seed,
        );
        // 80 ms allows refinement to combine up to 4 bit-edge-free 5-ms blocks (20 ms total).
        let n_samples = (fs_hz * 0.080) as usize;
        let mut iq = vec![Iq::default(); n_samples];
        sig.generate(0, &mut iq);

        let acq = acquire(&iq, fs_hz, prn, &opts);
        assert!(acq.detected);
        let dopp_err = (acq.doppler_hz - true_dopp).abs();
        let mut code_err = (acq.code_phase_chips - true_code).abs();
        if code_err > 511.5 {
            code_err = (CA_CODE_LEN as f64) - code_err;
        }
        max_code_err = max_code_err.max(code_err);
        max_dopp_err = max_dopp_err.max(dopp_err);
        assert!(
            code_err < 0.02,
            "PRN {prn} @ 45 dB-Hz: code_err = {code_err:.4} chips (>= 0.02)"
        );
        assert!(
            dopp_err < 5.0,
            "PRN {prn} @ 45 dB-Hz: dopp_err = {dopp_err:.2} Hz (>= 5.0)"
        );
    }

    assert!(max_code_err < 0.02 && max_dopp_err < 5.0);
}

#[test]
fn acquisition_false_alarm_on_noise_only_32_prns() {
    let fs_hz = 2_600_000.0;
    let n_samples = (fs_hz * 0.045) as usize;
    let mut rng = Xorshift64::new(0xDEAD_BEEF_CAFE_1234);
    let iq: Vec<Iq> = (0..n_samples)
        .map(|_| rng.next_complex_gaussian(1.0))
        .collect();

    let opts = AcqOptions {
        center_offset_hz: 0.0,
        doppler_span_hz: 6_000.0,
        doppler_step_hz: None,
        coherent_ms: 5,
        noncoherent_sums: 2,
        pfa: 1e-4,
    };

    let mut false_alarms = 0usize;
    for prn in 1..=32u8 {
        let acq = acquire(&iq, fs_hz, prn, &opts);
        if acq.detected {
            false_alarms += 1;
        }
    }
    assert_eq!(
        false_alarms, 0,
        "expected 0 false alarms across 32 PRNs at pfa=1e-4, got {false_alarms}"
    );
}

// ---------------------------------------------------------------------------
// 6. Full End-to-End Streaming Tracking + Decode + Ephemeris + Timing (24.5 s)
// ---------------------------------------------------------------------------

#[test]
fn end_to_end_acquire_track_decode_24s_with_doppler_rate() {
    let prn = 5u8;
    let fs_hz = 4_000_000.0;
    let true_doppler_0 = 2_345.6; // Hz at t=0
    let true_doppler_rate = -0.85; // Hz/s (realistic MEO GPS Doppler rate)
    let cn0_true_db_hz = 45.0;

    // Build a 5-subframe (30 s) LNAV message containing SF1, SF2, SF3, SF4 (page 18), SF5.
    let eph = sample_ephemeris();
    let iu = sample_iono_utc();
    let tow0 = 12_345u32;
    let sf1 = pack_sf1(&eph, tow0);
    let sf2 = pack_sf2(&eph, tow0 + 1);
    let sf3 = pack_sf3(&eph, tow0 + 2);
    let sf4 = pack_sf4_page18(&iu, tow0 + 3);
    let sf5 = encode_subframe([
        make_tlm(0x1234),
        make_how(tow0 + 4, false, true, 5),
        0x112233,
        0x445566,
        0x778899,
        0xAABBCC,
        0xDDEEFF,
        0x012345,
        0x6789AB,
        0xCDEF00,
    ]);

    // Prepend 17 bits (0.34 s) before SF1 starts (ending in 0, 0 like a prior word 10)
    // so tracking settles cleanly before SF1, and SF1..SF4 all fit inside 24.8 s!
    let leading_bits = 17usize;
    let mut nav_bits = vec![0u8, 1, 0, 1, 1, 0, 0, 1, 0, 1, 1, 0, 1, 0, 1, 0, 0];
    assert_eq!(nav_bits.len(), leading_bits);
    nav_bits.extend_from_slice(&words_to_bits(&[sf1, sf2, sf3, sf4, sf5]));

    // Start at an arbitrary fractional code phase inside bit 0 (6 ms + 347.625 chips).
    let init_total_chips = 6.0 * (CA_CODE_LEN as f64) + 347.625;
    let mut sig = SyntheticSignal::new(
        prn,
        fs_hz,
        0.0,
        true_doppler_0,
        true_doppler_rate,
        init_total_chips,
        1.234, // arbitrary initial carrier phase (tests Costas polarity resolution too)
        cn0_true_db_hz,
        nav_bits,
        0x0BAD_F00D,
    );

    // 1. Acquisition on the first 60 ms.
    let acq_len = (fs_hz * 0.060) as usize;
    let mut acq_iq = vec![Iq::default(); acq_len];
    sig.generate(0, &mut acq_iq);

    let acq = acquire(&acq_iq, fs_hz, prn, &AcqOptions::default());
    assert!(acq.detected, "acquisition failed: {acq:?}");

    // 2. Streaming tracking over 24.8 seconds (99.2M samples at 4 MS/s!) without allocating a full Vec.
    let total_samples = (fs_hz * 24.8) as u64;
    // Re-seed generator for deterministic streaming from sample 0.
    sig.rng = Xorshift64::new(0x0BAD_F00D);
    let trk = track(
        |first_sample, out| {
            if first_sample >= total_samples {
                return 0;
            }
            let avail = (total_samples - first_sample).min(out.len() as u64) as usize;
            sig.generate(first_sample, &mut out[..avail]);
            avail
        },
        fs_hz,
        &acq,
        &TrackOptions::default(),
    );

    assert!(
        !trk.lock_lost,
        "unexpected loss of lock at {:?}",
        trk.loss_of_lock_epoch
    );
    assert!(trk.epochs.len() > 24_700);
    assert!(
        (trk.cn0_db_hz - cn0_true_db_hz).abs() < 1.5,
        "C/N0 estimate {:.2} dB-Hz too far from {:.2} dB-Hz",
        trk.cn0_db_hz,
        cn0_true_db_hz
    );

    // Verify tracked Doppler and accumulated carrier phase against analytical ground truth
    // between t = 2 s and t = 22 s.
    let ep_a = trk.epochs[2_000];
    let ep_b = trk.epochs[22_000];
    let t_b = ep_b.start_sample / fs_hz;
    let true_dopp_b = true_doppler_0 + true_doppler_rate * t_b;
    assert!(
        (ep_b.doppler_hz - true_dopp_b).abs() < 3.0,
        "Doppler at 22s: tracked={:.2}, true={:.2}",
        ep_b.doppler_hz,
        true_dopp_b
    );
    let t_a = ep_a.start_sample / fs_hz;
    let true_dphase =
        true_doppler_0 * (t_b - t_a) + 0.5 * true_doppler_rate * (t_b * t_b - t_a * t_a);
    let meas_dphase = ep_b.carrier_phase_cycles - ep_a.carrier_phase_cycles;
    assert!(
        (meas_dphase - true_dphase).abs() < 0.05,
        "carrier phase delta error: meas={meas_dphase:.6}, true={true_dphase:.6}"
    );

    // 3. LNAV decoding of subframes 1, 2, 3, 4 (all four fit completely in 24.8 s).
    let subframes = decode(&trk);
    assert_eq!(
        subframes.len(),
        4,
        "expected 4 subframes, got {}",
        subframes.len()
    );
    let expected_words = [sf1, sf2, sf3, sf4];

    for (idx, sf) in subframes.iter().enumerate() {
        assert_eq!(sf.id, (idx + 1) as u8);
        assert_eq!(sf.tow_count, tow0 + (idx as u32));
        assert!(
            sf.all_parity_ok(),
            "SF{} parity failed: {:?}",
            sf.id,
            sf.parity_ok
        );
        assert_eq!(sf.words, expected_words[idx], "SF{} word mismatch", sf.id);

        // Verify subframe start_sample accuracy against exact analytical chip timestamp!
        let sf_first_bit_idx = leading_bits + 300 * idx;
        let sf_total_chips = (sf_first_bit_idx as f64) * 20.0 * (CA_CODE_LEN as f64);
        let true_start_sample = sig.sample_at_total_chips(sf_total_chips);
        let sample_err = (sf.start_sample - true_start_sample).abs();
        let chip_err = sample_err * CA_CHIP_RATE_HZ / fs_hz;
        assert!(
            sample_err < 0.15,
            "SF{} start_sample error: {:.4} samples ({:.5} chips), meas={:.3}, true={:.3}",
            sf.id,
            sample_err,
            chip_err,
            sf.start_sample,
            true_start_sample
        );
    }

    // 4. Verify Ephemeris & IonoUtc raw integer recovery.
    let eph_dec = Ephemeris::from_subframes(&subframes).expect("ephemeris");
    assert_eq!(eph_dec, eph);
    let iu_dec = IonoUtc::from_subframe(&subframes[3]).expect("iono/utc");
    assert_eq!(iu_dec, iu);
}

#[test]
fn tracking_reports_loss_of_lock_on_signal_dropout() {
    let prn = 12u8;
    let fs_hz = 2_600_000.0;
    let nav_bits = vec![0u8, 1, 0, 0, 1, 1, 0, 1];
    let mut sig = SyntheticSignal::new(
        prn,
        fs_hz,
        0.0,
        -1_200.0,
        0.0,
        500.25,
        0.3,
        45.0,
        nav_bits,
        0x5555_AAAA,
    );
    // Drop signal cleanly to pure noise after 1.5 s.
    sig.dropout_after_sample = Some((fs_hz * 1.5) as u64);

    let acq_len = (fs_hz * 0.045) as usize;
    let mut acq_iq = vec![Iq::default(); acq_len];
    sig.generate(0, &mut acq_iq);
    let acq = acquire(&acq_iq, fs_hz, prn, &AcqOptions::default());
    assert!(acq.detected);

    let total_samples = (fs_hz * 3.0) as u64;
    sig.rng = Xorshift64::new(0x5555_AAAA);
    let trk = track(
        |first_sample, out| {
            if first_sample >= total_samples {
                return 0;
            }
            let avail = (total_samples - first_sample).min(out.len() as u64) as usize;
            sig.generate(first_sample, &mut out[..avail]);
            avail
        },
        fs_hz,
        &acq,
        &TrackOptions::default(),
    );

    assert!(trk.lock_lost, "expected lock_lost=true after dropout");
    let lol_ep = trk.loss_of_lock_epoch.expect("loss_of_lock_epoch");
    assert!(
        (1_500..2_500).contains(&lol_ep),
        "loss of lock declared at unexpected epoch {lol_ep}"
    );
}

#[test]
#[ignore = "performance and accuracy report benchmark (run with --release -- --ignored --nocapture)"]
fn benchmark_accuracies_and_release_speed() {
    use std::time::Instant;

    let fs_hz = 4_000_000.0;
    let nav_bits = vec![0u8, 1, 1, 0, 1, 0, 0, 1];
    let opts = AcqOptions::default();

    // 1. Acquisition accuracy & speed at 45 dB-Hz (80 ms) and 43 dB-Hz (45 ms).
    for &(label, cn0_db, dur_s) in &[
        ("45 dB-Hz / 80 ms", 45.0, 0.080),
        ("43 dB-Hz / 45 ms", 43.0, 0.045),
    ] {
        let mut code_sq = 0.0;
        let mut code_max = 0.0f64;
        let mut dopp_sq = 0.0;
        let mut dopp_max = 0.0f64;
        let mut total_acq_s = 0.0;
        let n_trials = 10usize;

        for t in 0..n_trials {
            let prn = ((t * 3) % 32 + 1) as u8;
            let true_dopp = -5_500.0 + (t as f64) * 1_217.3;
            let true_code = libm::fmod(73.17 + (t as f64) * 111.37, CA_CODE_LEN as f64);
            let mut sig = SyntheticSignal::new(
                prn,
                fs_hz,
                0.0,
                true_dopp,
                0.0,
                ((t * 3 + 5) % 20) as f64 * (CA_CODE_LEN as f64) + true_code,
                0.4 * (t as f64),
                cn0_db,
                nav_bits.clone(),
                5000 + t as u64,
            );
            let n_samples = (fs_hz * dur_s) as usize;
            let mut iq = vec![Iq::default(); n_samples];
            sig.generate(0, &mut iq);

            let t0 = Instant::now();
            let acq = acquire(&iq, fs_hz, prn, &opts);
            total_acq_s += t0.elapsed().as_secs_f64();
            assert!(acq.detected, "{label} trial {t} failed");

            let de = (acq.doppler_hz - true_dopp).abs();
            let mut ce = (acq.code_phase_chips - true_code).abs();
            if ce > 511.5 {
                ce = (CA_CODE_LEN as f64) - ce;
            }
            code_sq += ce * ce;
            code_max = code_max.max(ce);
            dopp_sq += de * de;
            dopp_max = dopp_max.max(de);
        }
        let code_rms = (code_sq / n_trials as f64).sqrt();
        let dopp_rms = (dopp_sq / n_trials as f64).sqrt();
        let mean_ms = 1000.0 * total_acq_s / n_trials as f64;
        println!(
            "ACQ [{label}]: code_rms={code_rms:.5} chip (max={code_max:.5}), \
             dopp_rms={dopp_rms:.2} Hz (max={dopp_max:.2}), mean_time={mean_ms:.1} ms/PRN"
        );
    }

    // 2. End-to-end 24.8 s @ 4 MS/s tracking + LNAV decode accuracy metrics.
    {
        let prn = 5u8;
        let true_dopp0 = 2_345.6;
        let true_rate = -0.85;
        let eph = sample_ephemeris();
        let iu = sample_iono_utc();
        let tow0 = 12_345u32;
        let sf1 = pack_sf1(&eph, tow0);
        let sf2 = pack_sf2(&eph, tow0 + 1);
        let sf3 = pack_sf3(&eph, tow0 + 2);
        let sf4 = pack_sf4_page18(&iu, tow0 + 3);
        let sf5 = encode_subframe([
            make_tlm(0x1234),
            make_how(tow0 + 4, false, true, 5),
            0x112233,
            0x445566,
            0x778899,
            0xAABBCC,
            0xDDEEFF,
            0x012345,
            0x6789AB,
            0xCDEF00,
        ]);
        let leading_bits = 17usize;
        let mut bits = vec![0u8, 1, 0, 1, 1, 0, 0, 1, 0, 1, 1, 0, 1, 0, 1, 0, 0];
        bits.extend_from_slice(&words_to_bits(&[sf1, sf2, sf3, sf4, sf5]));
        let init_chips = 6.0 * (CA_CODE_LEN as f64) + 347.625;
        let mut sig = SyntheticSignal::new(
            prn,
            fs_hz,
            0.0,
            true_dopp0,
            true_rate,
            init_chips,
            1.234,
            45.0,
            bits,
            0x0BAD_F00D,
        );
        let mut acq_iq = vec![Iq::default(); (fs_hz * 0.060) as usize];
        sig.generate(0, &mut acq_iq);
        let acq = acquire(&acq_iq, fs_hz, prn, &opts);

        let total_samples = (fs_hz * 24.8) as u64;
        sig.rng = Xorshift64::new(0x0BAD_F00D);
        let mut gen_time_s = 0.0;
        let t_all = Instant::now();
        let trk = track(
            |first, out| {
                if first >= total_samples {
                    return 0;
                }
                let avail = (total_samples - first).min(out.len() as u64) as usize;
                let tg = Instant::now();
                sig.generate(first, &mut out[..avail]);
                gen_time_s += tg.elapsed().as_secs_f64();
                avail
            },
            fs_hz,
            &acq,
            &TrackOptions::default(),
        );
        let total_s = t_all.elapsed().as_secs_f64();
        let track_only_s = total_s - gen_time_s;
        let sfs = decode(&trk);

        let mut max_sf_sample_err = 0.0f64;
        for (idx, sf) in sfs.iter().enumerate() {
            let sf_chips = ((leading_bits + 300 * idx) as f64) * 20.0 * (CA_CODE_LEN as f64);
            let true_s = sig.sample_at_total_chips(sf_chips);
            max_sf_sample_err = max_sf_sample_err.max((sf.start_sample - true_s).abs());
        }
        let ep_a = trk.epochs[2_000];
        let ep_b = trk.epochs[22_000];
        let t_a = ep_a.start_sample / fs_hz;
        let t_b = ep_b.start_sample / fs_hz;
        let dopp_err = (ep_b.doppler_hz - (true_dopp0 + true_rate * t_b)).abs();
        let true_dph = true_dopp0 * (t_b - t_a) + 0.5 * true_rate * (t_b * t_b - t_a * t_a);
        let phase_err = ((ep_b.carrier_phase_cycles - ep_a.carrier_phase_cycles) - true_dph).abs();

        println!(
            "TRACK 24.8s @ 4 MS/s: cn0={:.2} dB-Hz (true 45.00), dopp_err={dopp_err:.3} Hz, \
             phase_err={phase_err:.5} cyc, max_sf_start_err={max_sf_sample_err:.4} samples \
             ({:.5} chips), track_only={track_only_s:.3} s ({:.1}x realtime)",
            trk.cn0_db_hz,
            max_sf_sample_err * CA_CHIP_RATE_HZ / fs_hz,
            24.8 / track_only_s
        );
    }

    // 3. Pure 60 s @ 4 MS/s streaming tracking speed benchmark (pre-baked 1 s signal tiled).
    {
        let prn = 1u8;
        let one_sec_len = fs_hz as usize; // 4,000,000 samples (exact 1000 C/A periods at 0 Doppler)
        let mut sig = SyntheticSignal::new(
            prn,
            fs_hz,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            45.0,
            vec![0u8; 50],
            0xCAFE,
        );
        let mut one_sec = vec![Iq::default(); one_sec_len];
        sig.generate(0, &mut one_sec);
        let acq = acquire(&one_sec[..(fs_hz * 0.045) as usize], fs_hz, prn, &opts);
        assert!(acq.detected);

        let total_60s = (one_sec_len as u64) * 60;
        let t0 = Instant::now();
        let trk = track(
            |first, out| {
                if first >= total_60s {
                    return 0;
                }
                let avail = (total_60s - first).min(out.len() as u64) as usize;
                let off = (first % (one_sec_len as u64)) as usize;
                let first_part = avail.min(one_sec_len - off);
                out[..first_part].copy_from_slice(&one_sec[off..off + first_part]);
                if first_part < avail {
                    let rem = avail - first_part;
                    out[first_part..avail].copy_from_slice(&one_sec[..rem]);
                }
                avail
            },
            fs_hz,
            &acq,
            &TrackOptions::default(),
        );
        let elapsed = t0.elapsed().as_secs_f64();
        assert!(!trk.lock_lost);
        assert!(trk.epochs.len() >= 59_990);
        println!(
            "TRACK 60.0s @ 4 MS/s (240M samples): elapsed={elapsed:.3} s ({:.1}x realtime), \
             epochs={}, cn0={:.2} dB-Hz",
            60.0 / elapsed,
            trk.epochs.len(),
            trk.cn0_db_hz
        );
    }
}
