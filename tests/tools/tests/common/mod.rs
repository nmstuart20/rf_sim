//! Independent Gaussian-filtered pulse and complex white noise fixtures.

use std::f64::consts::{SQRT_2, TAU};

pub struct Signal {
    pub iq: Vec<[f64; 2]>,
    pub rate: f64,
    state: u64,
}

impl Signal {
    pub fn new(rate: f64, len: usize) -> Self {
        Self {
            iq: vec![[0.0; 2]; len],
            rate,
            state: 0x9724_c36a_ab07_8ef9,
        }
    }

    // xorshift64, with a nonzero seed and uniforms in (0, 1].
    fn uniform(&mut self) -> f64 {
        self.state ^= self.state << 13;
        self.state ^= self.state >> 7;
        self.state ^= self.state << 17;
        ((self.state >> 11) + 1) as f64 / (1u64 << 53) as f64
    }

    pub fn noise(&mut self, sigma: f64) {
        for i in 0..self.iq.len() {
            let r = sigma * (-libm::log(self.uniform())).sqrt();
            let (s, c) = libm::sincos(TAU * self.uniform());
            self.iq[i][0] += r * c;
            self.iq[i][1] += r * s;
        }
    }

    pub fn pulse(&mut self, start: f64, width: f64, amplitude: f64) {
        let phase = TAU * self.uniform();
        let offset = 1e6 * (2.0 * self.uniform() - 1.0);
        let scale = SQRT_2 * 60e-9;
        let first = ((start - 1e-6) * self.rate) as usize;
        let end = (((start + width + 1e-6) * self.rate).ceil() as usize).min(self.iq.len());
        for i in first..end {
            let t = i as f64 / self.rate - start;
            let v = amplitude / 2.0 * (libm::erf(t / scale) - libm::erf((t - width) / scale));
            let (s, c) = libm::sincos(phase + TAU * offset * t);
            self.iq[i][0] += v * c;
            self.iq[i][1] += v * s;
        }
    }
}
