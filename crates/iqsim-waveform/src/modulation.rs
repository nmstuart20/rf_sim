//! Native periodic modulation, before source reconstruction and tap selection.
use crate::{ContinuousError, MemorySource};
use std::f64::consts::{PI, TAU};

/// Amplitude or frequency modulation by one real sinusoid per period.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Analog {
    /// Depth, relative to the carrier.
    Am(f64),
    /// Peak deviation divided by modulating frequency.
    Fm(f64),
}

/// The symbol number is a point index, with no implicit bit or Gray mapping.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Constellation {
    /// Counterclockwise points starting on positive I.
    Psk(u16),
    /// Rows from negative to positive Q, then columns in increasing I.
    Qam(u16),
}

impl Constellation {
    fn points(self) -> Result<Vec<[f64; 2]>, ContinuousError> {
        match self {
            Self::Psk(m) if (2..=256).contains(&m) => Ok((0..m)
                .map(|i| {
                    let (s, c) = libm::sincos(TAU * f64::from(i) / f64::from(m));
                    [c, s]
                })
                .collect()),
            Self::Qam(m) if (4..=256).contains(&m) && m.isqrt().pow(2) == m => {
                let side = m.isqrt();
                let axis = |i: u16| 2. * f64::from(i) + 1. - f64::from(side);
                Ok((0..m).map(|i| [axis(i % side), axis(i / side)]).collect())
            }
            _ => Err(ContinuousError::Range),
        }
    }
}

// Unit symbol time. Evaluate the two removable singularities analytically.
fn rrc(t: f64, b: f64) -> f64 {
    if t == 0. {
        return 1. + b * (4. / PI - 1.);
    }
    let x = 4. * b * t;
    if (x.abs() - 1.).abs() < 1e-8 {
        let (s, c) = libm::sincos(PI / (4. * b));
        return b / std::f64::consts::SQRT_2 * ((1. + 2. / PI) * s + (1. - 2. / PI) * c);
    }
    (libm::sin(PI * t * (1. - b)) + x * libm::cos(PI * t * (1. + b))) / (PI * t * (1. - x * x))
}

impl MemorySource {
    /// One full-scale AM or FM period. Reserve space for the FM sidebands
    /// inside the reconstruction passband.
    pub fn analog(period: u32, modulation: Analog) -> Result<Self, ContinuousError> {
        match modulation {
            Analog::Am(m) if period >= 3 && (0.0..=1.).contains(&m) => {}
            Analog::Fm(b) if b >= 0. && 2. * b + 12. <= 0.4 * f64::from(period) => {}
            _ => return Err(ContinuousError::Range),
        }
        Self::generate(period, |n| {
            let theta = TAU * f64::from(n) / f64::from(period);
            match modulation {
                Analog::Am(m) => [(1. + m * libm::cos(theta)) / (1. + m), 0.],
                Analog::Fm(b) => {
                    let (s, c) = libm::sincos(b * libm::sin(theta));
                    [c, s]
                }
            }
        })
    }

    /// Circular root-raised-cosine interpolation over ± eight symbols,
    /// normalized to the largest native sample magnitude of the period.
    pub fn digital(
        constellation: Constellation,
        symbols: &[u16],
        sps: u32,
        rolloff: f64,
    ) -> Result<Self, ContinuousError> {
        let period = u32::try_from(symbols.len())
            .ok()
            .and_then(|n| n.checked_mul(sps))
            .ok_or(ContinuousError::Range)?;
        let points = constellation.points()?;
        if !(1..=1 << 20).contains(&period)
            || !(3..=1024).contains(&sps)
            || !(0.0..=1.).contains(&rolloff)
            || symbols.iter().any(|&i| usize::from(i) >= points.len())
        {
            return Err(ContinuousError::Range);
        }
        let radius = 8 * sps as i32;
        let taps: Vec<_> = (-radius..=radius)
            .map(|i| rrc(f64::from(i) / f64::from(sps), rolloff))
            .collect();
        let mut source = Self::generate(period, |n| {
            let mut value = [0.; 2];
            let center = (n / sps) as i32;
            for j in center - 8..=center + 8 {
                let tap = n as i32 - j * sps as i32 + radius;
                let Some(&h) = taps.get(tap as usize) else {
                    continue;
                };
                let symbol = symbols[j.rem_euclid(symbols.len() as i32) as usize];
                let [i, q] = points[usize::from(symbol)];
                value[0] += i * h;
                value[1] += q * h;
            }
            value
        })?;
        let peak = source
            .0
            .iter()
            .map(|&[i, q]| libm::hypot(i, q))
            .fold(0., f64::max);
        if peak == 0. {
            return Err(ContinuousError::Range);
        }
        for x in &mut source.0 {
            x[0] /= peak;
            x[1] /= peak;
        }
        Ok(source)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn tone_extrema_and_band_guard() {
        let a = MemorySource::analog(64, Analog::Am(1.)).unwrap();
        assert_eq!(a.0[0], [1., 0.]);
        assert_eq!(a.0[32], [0., 0.]);
        assert!(MemorySource::analog(32, Analog::Fm(4.)).is_err());
        for [i, q] in MemorySource::analog(128, Analog::Fm(4.)).unwrap().0 {
            assert!((i * i + q * q - 1.).abs() < 1e-14);
        }
    }

    #[test]
    fn singularities_and_circular_interpolation() {
        assert!((rrc(1., 0.25) + 0.06423715577699857).abs() < 1e-14);
        assert!((rrc(0., 0.) - 1.).abs() < 1e-14);
        for c in [Constellation::Psk(8), Constellation::Qam(16)] {
            let a = MemorySource::digital(c, &[3, 0, 7], 8, 0.25).unwrap();
            let b = MemorySource::digital(c, &[0, 7, 3], 8, 0.25).unwrap();
            for i in 0..24 {
                assert_eq!(a.0[(i + 8) % 24], b.0[i]);
            }
        }
        assert!(MemorySource::digital(Constellation::Qam(8), &[1], 4, 0.3).is_err());
        assert!(MemorySource::digital(Constellation::Psk(4), &[4], 4, 0.3).is_err());
        assert!(MemorySource::digital(Constellation::Qam(9), &[4], 4, 0.3).is_err());
    }
}
