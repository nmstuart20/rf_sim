//! Self-contained iterative radix-2 Cooley-Tukey FFT using `libm`.

use super::Iq;
use core::f64::consts::TAU;

/// Precomputed radix-2 FFT plan for a fixed power-of-two transform length.
pub(crate) struct Radix2Fft {
    len: usize,
    bit_rev: Vec<usize>,
    /// Precomputed twiddle factors `exp(-j * 2*pi * k / len)` for `k in 0..len/2`.
    twiddles_fwd: Vec<Iq>,
}

impl Radix2Fft {
    /// Build a plan for `len`, which must be a power of two and at least 2.
    pub(crate) fn new(len: usize) -> Self {
        assert!(
            len >= 2 && len.is_power_of_two(),
            "FFT length must be power of 2 >= 2"
        );
        let bits = len.trailing_zeros();
        let bit_rev = (0..len)
            .map(|i| i.reverse_bits() >> (usize::BITS - bits))
            .collect();
        let half = len / 2;
        let mut twiddles_fwd = Vec::with_capacity(half);
        for k in 0..half {
            let angle = -TAU * (k as f64) / (len as f64);
            let (s, c) = libm::sincos(angle);
            twiddles_fwd.push(Iq { i: c, q: s });
        }
        Self {
            len,
            bit_rev,
            twiddles_fwd,
        }
    }

    /// Transform length.
    #[allow(dead_code)]
    pub(crate) fn len(&self) -> usize {
        self.len
    }

    /// Compute the forward DFT in place: `X[k] = sum_n x[n] * exp(-j 2*pi k n / N)`.
    pub(crate) fn forward(&self, buf: &mut [Iq]) {
        self.transform(buf, false);
    }

    /// Compute the inverse DFT in place: `x[n] = (1/N) * sum_k X[k] * exp(+j 2*pi k n / N)`.
    pub(crate) fn inverse(&self, buf: &mut [Iq]) {
        self.transform(buf, true);
        let inv_n = 1.0 / (self.len as f64);
        for v in buf.iter_mut() {
            v.i *= inv_n;
            v.q *= inv_n;
        }
    }

    fn transform(&self, buf: &mut [Iq], inverse: bool) {
        let n = self.len;
        assert_eq!(buf.len(), n);

        // Bit-reversal permutation.
        for i in 0..n {
            let j = self.bit_rev[i];
            if i < j {
                buf.swap(i, j);
            }
        }

        // Iterative decimation-in-time butterflies.
        let mut size = 2;
        while size <= n {
            let half = size / 2;
            let step = n / size;
            let mut start = 0;
            while start < n {
                for j in 0..half {
                    let tw = self.twiddles_fwd[j * step];
                    let (wr, wi) = if inverse { (tw.i, -tw.q) } else { (tw.i, tw.q) };
                    let u = buf[start + j];
                    let v = buf[start + j + half];
                    let tr = wr * v.i - wi * v.q;
                    let ti = wr * v.q + wi * v.i;
                    buf[start + j] = Iq {
                        i: u.i + tr,
                        q: u.q + ti,
                    };
                    buf[start + j + half] = Iq {
                        i: u.i - tr,
                        q: u.q - ti,
                    };
                }
                start += size;
            }
            size <<= 1;
        }
    }
}
