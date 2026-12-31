//! Sums of a stage-1 filter over chips of ±1 (contracts §5.6, §33.4).
//!
//! A grid point z of a source of chips is `Σ_i x[n − i]·K(i)` with every x = ±1. The taps
//! are summed in groups of eight from a table with one row per sign pattern, in f64 and in
//! group order. This type is shared by the builder that makes the tables, the work list
//! that refers to them and the backends that read them, so that all of them add the same
//! numbers in the same order.

/// Patterns of eight chips of which the sums are stored. The other 128 are complements,
/// with exactly negated sums.
pub const CHIP_PATTERNS: usize = 128;
/// Taps summed by one table row.
pub const CHIP_GROUP_TAPS: usize = 8;
/// Most tap groups of a kernel.
pub const MAX_CHIP_GROUPS: usize = 1 << 13;

/// The sums of eight consecutive taps for every sign pattern and branch of one kernel.
#[derive(Clone, Debug, PartialEq)]
pub struct ChipTables {
    log2_up: u32,
    taps: usize,
    sums: Vec<[f64; 2]>,
    l1_max: f64,
}

impl ChipTables {
    /// Tables of a kernel with 2^`log2_up` branches of `taps` taps each. `sums` is
    /// `[group][pattern][branch]`, with zero taps after the last one up to a whole group.
    /// Bit b of a pattern is set when the group's tap b meets a chip of +1. `l1_max` is
    /// the largest Σ|K| of a branch. `None` if the dimensions do not agree or a value is
    /// not finite.
    pub fn new(log2_up: u32, taps: usize, sums: Vec<[f64; 2]>, l1_max: f64) -> Option<Self> {
        let groups = taps.div_ceil(CHIP_GROUP_TAPS);
        let ok = log2_up <= 8
            && (1..=MAX_CHIP_GROUPS).contains(&groups)
            && sums.len() == (groups * CHIP_PATTERNS) << log2_up
            && l1_max.is_finite()
            && l1_max >= 0.0
            && sums.iter().flatten().all(|v| v.is_finite());
        ok.then_some(Self {
            log2_up,
            taps,
            sums,
            l1_max,
        })
    }

    /// log2 of the number of branches (grid points per chip).
    pub fn log2_up(&self) -> u32 {
        self.log2_up
    }

    /// Taps per branch, without the padding.
    pub fn taps(&self) -> usize {
        self.taps
    }

    /// Groups of eight taps.
    pub fn groups(&self) -> usize {
        self.taps.div_ceil(CHIP_GROUP_TAPS)
    }

    /// Every sum, `[group][pattern][branch]`.
    pub fn sums(&self) -> &[[f64; 2]] {
        &self.sums
    }

    /// The largest Σ|K| of a branch: no point exceeds it in magnitude.
    pub fn l1_max(&self) -> f64 {
        self.l1_max
    }

    /// A bound of |point| for the level factor `scale`, after the point is rounded to f32.
    /// The margin 2⁻²³ covers that rounding (at most 2⁻²⁴ of the point) and the f64 sums: a
    /// kernel with few taps does reach Σ|K|.
    pub fn bound(&self, scale: f64) -> f64 {
        self.l1_max * scale.abs() * (1.0 + 1.0 / 8_388_608.0)
    }

    /// Where the sums of tap group `g` start for the eight chips `signs` (bit b is the chip
    /// of tap b), and the sign to give them.
    #[inline]
    pub fn row(&self, g: usize, signs: u8) -> (usize, f64) {
        let signs = usize::from(signs);
        let negate = signs >= CHIP_PATTERNS;
        let pattern = if negate { 255 - signs } else { signs };
        let row = (g * CHIP_PATTERNS + pattern) << self.log2_up;
        (row, if negate { -1.0 } else { 1.0 })
    }

    /// The point of `branch`, before the level factor. `signs(g)` gives the chips of tap
    /// group g.
    #[inline]
    pub fn point(&self, branch: usize, signs: impl Fn(usize) -> u8) -> [f64; 2] {
        let mut z = [0.0_f64; 2];
        for g in 0..self.groups() {
            let (row, sign) = self.row(g, signs(g));
            let t = self.sums[row + branch];
            z[0] += sign * t[0];
            z[1] += sign * t[1];
        }
        z
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn points_are_the_signed_sums_of_the_taps() {
        // Two branches, 11 taps: two groups, the second padded.
        let tap = |j: usize, i: usize| {
            if i < 11 {
                [(i * 2 + j + 1) as f64, -((i + j) as f64)]
            } else {
                [0.0; 2]
            }
        };
        let mut sums = Vec::new();
        for g in 0..2 {
            for p in 0..CHIP_PATTERNS {
                for j in 0..2 {
                    let mut s = [0.0; 2];
                    for b in 0..8 {
                        let t = tap(j, 8 * g + b);
                        let sign = if (p >> b) & 1 == 1 { 1.0 } else { -1.0 };
                        s = [s[0] + sign * t[0], s[1] + sign * t[1]];
                    }
                    sums.push(s);
                }
            }
        }
        let tables = ChipTables::new(1, 11, sums.clone(), 500.0).unwrap();
        for chips in [0_u16, 0x7FF, 0x2A5, 0x51C, 0x480] {
            for j in 0..2 {
                let want = (0..11).fold([0.0; 2], |s, i| {
                    let sign = if (chips >> i) & 1 == 1 { 1.0 } else { -1.0 };
                    let t = tap(j, i);
                    [s[0] + sign * t[0], s[1] + sign * t[1]]
                });
                assert_eq!(tables.point(j, |g| (chips >> (8 * g)) as u8), want);
            }
        }
        assert!(ChipTables::new(1, 17, sums.clone(), 1.0).is_none());
        assert!(ChipTables::new(1, 11, sums.clone(), f64::NAN).is_none());
        sums[3][1] = f64::INFINITY;
        assert!(ChipTables::new(1, 11, sums, 1.0).is_none());
    }
}
