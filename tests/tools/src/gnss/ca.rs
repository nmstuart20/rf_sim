//! GPS L1 C/A Gold-code generator per IS-GPS-200N §3.3.2.3 and Table 3-Ia.

/// Number of chips in one C/A code period (1 ms nominal).
pub const CA_CODE_LEN: usize = 1023;

/// G2 phase-selection tap pairs (1-indexed stages) for PRNs 1–32 from IS-GPS-200N Table 3-Ia.
const G2_TAPS: [(usize, usize); 32] = [
    (2, 6),  // PRN 1
    (3, 7),  // PRN 2
    (4, 8),  // PRN 3
    (5, 9),  // PRN 4
    (1, 9),  // PRN 5
    (2, 10), // PRN 6
    (1, 8),  // PRN 7
    (2, 9),  // PRN 8
    (3, 10), // PRN 9
    (2, 3),  // PRN 10
    (3, 4),  // PRN 11
    (5, 6),  // PRN 12
    (6, 7),  // PRN 13
    (7, 8),  // PRN 14
    (8, 9),  // PRN 15
    (9, 10), // PRN 16
    (1, 4),  // PRN 17
    (2, 5),  // PRN 18
    (3, 6),  // PRN 19
    (4, 7),  // PRN 20
    (5, 8),  // PRN 21
    (6, 9),  // PRN 22
    (1, 3),  // PRN 23
    (4, 6),  // PRN 24
    (5, 7),  // PRN 25
    (6, 8),  // PRN 26
    (7, 9),  // PRN 27
    (8, 10), // PRN 28
    (1, 6),  // PRN 29
    (2, 7),  // PRN 30
    (3, 8),  // PRN 31
    (4, 9),  // PRN 32
];

/// Generate the 1023-chip L1 C/A Gold code for `prn` in `1..=32`.
///
/// Each output element is `0` or `1` per IS-GPS-200N §3.3.2.3 (G1 polynomial
/// `X^10 + X^3 + 1`, G2 polynomial `X^10 + X^9 + X^8 + X^6 + X^3 + X^2 + 1`,
/// both initialized to all ones, with Table 3-Ia G2 tap pairs). Returns `None`
/// if `prn` is outside `1..=32`.
pub fn ca_code(prn: u8) -> Option<[u8; CA_CODE_LEN]> {
    if !(1..=32).contains(&prn) {
        return None;
    }
    let (tap1, tap2) = G2_TAPS[usize::from(prn - 1)];
    // Shift registers stored with stage 1 at index 0 and stage 10 at index 9.
    let mut g1 = [1u8; 10];
    let mut g2 = [1u8; 10];
    let mut out = [0u8; CA_CODE_LEN];

    for chip in &mut out {
        let g1_out = g1[9];
        let g2_out = g2[tap1 - 1] ^ g2[tap2 - 1];
        *chip = g1_out ^ g2_out;

        let g1_fb = g1[2] ^ g1[9];
        let g2_fb = g2[1] ^ g2[2] ^ g2[5] ^ g2[7] ^ g2[8] ^ g2[9];

        let mut i = 9;
        while i > 0 {
            g1[i] = g1[i - 1];
            g2[i] = g2[i - 1];
            i -= 1;
        }
        g1[0] = g1_fb;
        g2[0] = g2_fb;
    }

    Some(out)
}

/// Map a 1023-chip `0`/`1` C/A code to BPSK `+1.0`/`-1.0` (`0 -> +1.0`, `1 -> -1.0`).
pub(crate) fn ca_code_bpsk(prn: u8) -> Option<[f64; CA_CODE_LEN]> {
    let chips = ca_code(prn)?;
    let mut bpsk = [0.0f64; CA_CODE_LEN];
    for (dst, &src) in bpsk.iter_mut().zip(&chips) {
        *dst = if src == 0 { 1.0 } else { -1.0 };
    }
    Some(bpsk)
}
