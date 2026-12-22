//! Short-frame QPSK physical layer structure (ETSI EN 302 307-1 §5.5).
//! Random symbols take the place of the FEC encoder's output.
use crate::{ContinuousError, MemorySource, modulation::Constellation};
use iqsim_core::{PhiloxStream, StreamId, StreamKind};

// Indices in the existing square QAM constellation for π/4 + k·π/2.
const QUADRANTS: [u16; 4] = [3, 2, 0, 1];

fn header(pilots: bool) -> [u16; 90] {
    std::array::from_fn(|n| {
        let bit = if n < 26 {
            (0x18d2e82_usize >> (25 - n)) & 1
        } else {
            let j = n - 26;
            // MODCOD 00100 selects row three. Short frames add the
            // all-ones sixth row. TYPE bit 0 complements odd indices.
            let data = 1 ^ ((j / 8) & 1) ^ (usize::from(pilots) & j);
            data ^ ((0x719d_83c9_5342_2dfa_u64 >> (63 - j)) & 1) as usize
        };
        QUADRANTS[(n & 1) + 2 * bit]
    })
}

// Gold sequence number zero, reset after every header. Only the first
// 8280 quarter turns are needed, including all five pilot blocks.
fn rotations() -> Vec<usize> {
    let (mut x, mut y) = (1_u32, 0x3ffff_u32);
    let z: Vec<_> = (0..131072 + 8280)
        .map(|_| {
            let bit = ((x ^ y) & 1) as usize;
            let a = (x ^ (x >> 7)) & 1;
            let b = (y ^ (y >> 5) ^ (y >> 7) ^ (y >> 10)) & 1;
            x = (x >> 1) | (a << 17);
            y = (y >> 1) | (b << 17);
            bit
        })
        .collect();
    (0..8280).map(|i| z[i] + 2 * z[i + 131072]).collect()
}

fn frame(pilots: bool, rng: PhiloxStream, index: u32, turns: &[usize], out: &mut Vec<u16>) {
    out.extend(header(pilots));
    let mut cursor = 0;
    let mut push = |q: usize| {
        out.push(QUADRANTS[(q + turns[cursor]) % 4]);
        cursor += 1;
    };
    for i in 0..8100 {
        if pilots && i > 0 && i % 1440 == 0 {
            for _ in 0..36 {
                push(0);
            }
        }
        let bits = rng.block(u64::from(index) * 8100 + i, 0)[0] & 3;
        push([0, 3, 1, 2][bits as usize]);
    }
}

impl MemorySource {
    /// One bounded period of short QPSK frames with MODCOD 4 signalling,
    /// optional pilots, physical scrambling and circular RRC interpolation.
    pub fn dvb_s2(
        seed: u64,
        entity: u32,
        frames: u32,
        pilots: bool,
        sps: u32,
        rolloff: f64,
    ) -> Result<Self, ContinuousError> {
        let count = if pilots { 8370 } else { 8190 };
        if frames == 0
            || !(3..=1024).contains(&sps)
            || frames > (1 << 20) / sps / count
            || ![0.20, 0.25, 0.35].contains(&rolloff)
        {
            return Err(ContinuousError::Range);
        }
        let rng = PhiloxStream::new(seed, entity, StreamId::new(StreamKind::DvbPayload, 0));
        let turns = rotations();
        let mut symbols = Vec::with_capacity((frames * count) as usize);
        for index in 0..frames {
            frame(pilots, rng, index, &turns, &mut symbols);
        }
        Self::digital(Constellation::Qam(4), &symbols, sps, rolloff)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn framing_and_pilots() {
        let rng = PhiloxStream::new(2, 3, StreamId::new(StreamKind::DvbPayload, 0));
        let turns = rotations();
        for pilots in [true, false] {
            let mut a = Vec::new();
            frame(pilots, rng, 0, &turns, &mut a);
            let n = if pilots { 8370 } else { 8190 };
            assert_eq!(a.len(), n);
            frame(pilots, rng, 1, &turns, &mut a);
            assert_eq!(a[..90], a[n..n + 90]);
            assert_ne!(a[90..n], a[n + 90..]);
            if pilots {
                for k in 0..5 {
                    let start = 90 + 1440 + k * 1476;
                    assert_eq!(a[start..start + 36], a[n + start..n + start + 36]);
                }
            }
        }
        assert!(MemorySource::dvb_s2(1, 1, u32::MAX, true, 4, 0.2).is_err());
    }
}
