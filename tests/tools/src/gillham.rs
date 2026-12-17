//! Mode C pressure altitude in 100-foot steps, per ICAO Annex 10, Vol IV §3.1.1.7.12.2.

use crate::modeac::{
    CodeBit::{self, *},
    ReplyCode,
};

// Most significant first. The next higher Gray bit (D1) must be zero.
const BAND: [CodeBit; 8] = [D2, D4, A1, A2, A4, B1, B2, B4];
// C1 C2 C4 in increasing altitude order for an even band.
const STEPS: [u16; 5] = [0b001, 0b011, 0b010, 0b110, 0b100];

fn reflect(band: i32, step: usize) -> usize {
    if band % 2 == 0 { step } else { 4 - step }
}

/// Decode a valid Gillham word to pressure altitude in feet.
/// Rejects high bits, D1, and unused C patterns.
pub fn altitude_ft(code: ReplyCode) -> Option<i32> {
    if code.bits > 0o7777 || code.bit(D1) {
        return None;
    }
    // Each binary digit is the prefix XOR of the Gray digits.
    let mut band = 0;
    let mut digit = false;
    for bit in BAND {
        digit ^= code.bit(bit);
        band = 2 * band + i32::from(digit);
    }
    let c = [C1, C2, C4]
        .into_iter()
        .fold(0, |v, bit| 2 * v + u16::from(code.bit(bit)));
    let step = STEPS.iter().position(|&pattern| pattern == c)?;
    Some(-1200 + 500 * band + 100 * reflect(band, step) as i32)
}

/// Encode an exact multiple of 100 ft from −1200 through 126700 ft.
/// Returns `None` for other inputs without rounding them.
pub fn encode_ft(altitude_ft: i32) -> Option<ReplyCode> {
    if !(-1200..=126700).contains(&altitude_ft) || altitude_ft % 100 != 0 {
        return None;
    }
    let count = (altitude_ft + 1200) / 100;
    let band = count / 5;
    let gray = band ^ (band >> 1);
    let c = STEPS[reflect(band, (count % 5) as usize)];
    let mut bits = 0;
    for (i, bit) in BAND.into_iter().rev().enumerate() {
        bits |= ((gray as u16 >> i) & 1) << bit as u8;
    }
    for (i, bit) in [C4, C2, C1].into_iter().enumerate() {
        bits |= ((c >> i) & 1) << bit as u8;
    }
    Some(ReplyCode { bits })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn airsport_table() {
        let table = include_str!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../crates/iqsim-geo/tests/data/airsport_modecascii.txt"
        ));
        let mut rows = 0;
        for line in table.lines() {
            let mut fields = line.split_whitespace();
            let Some(feet) = fields.next().and_then(|f| f.parse::<i32>().ok()) else {
                continue;
            };
            assert_eq!(feet, -1200 + 100 * rows);
            let mut bits = 0;
            for bit in [A1, A2, A4, B1, B2, B4, C1, C2, C4, D1, D2, D4] {
                match fields.next() {
                    Some("1") => bits |= 1 << bit as u8,
                    Some("0") => (),
                    _ => panic!("invalid row {line}"),
                }
            }
            let code = ReplyCode { bits };
            assert_eq!(code.squawk(), fields.next().unwrap(), "{feet} ft");
            assert_eq!(altitude_ft(code), Some(feet));
            assert_eq!(encode_ft(feet), Some(code));
            rows += 1;
        }
        assert_eq!(rows, 1280);
    }

    #[test]
    fn all_words() {
        let mut valid = 0;
        for bits in 0..4096 {
            let code = ReplyCode { bits };
            if let Some(feet) = altitude_ft(code) {
                assert_eq!(encode_ft(feet), Some(code));
                valid += 1;
            }
        }
        assert_eq!(valid, 1280);
        for feet in [i32::MIN, -1300, 1, 126800, i32::MAX] {
            assert_eq!(encode_ft(feet), None);
        }
    }
}
