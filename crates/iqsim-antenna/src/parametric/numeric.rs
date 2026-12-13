//! Fixed-order quadrature and scalar peak search.
use std::f64::consts::PI;

// Positive Gauss–Legendre abscissae and weights of order 16, smallest first.
pub(super) const GL16: [(f64, f64); 8] = [
    (0.09501250983763744, 0.1894506104550685),
    (0.2816035507792589, 0.18260341504492358),
    (0.45801677765722737, 0.16915651939500254),
    (0.6178762444026438, 0.14959598881657674),
    (0.755404408355003, 0.12462897125553388),
    (0.8656312023878318, 0.09515851168249279),
    (0.9445750230732326, 0.06225352393864789),
    (0.9894009349916499, 0.02715245941175409),
];

pub(super) fn gauss(lo: f64, hi: f64, panels: usize, f: impl Fn(f64) -> f64) -> f64 {
    let width = (hi - lo) / panels as f64;
    let mut sum = 0.0;
    for i in 0..panels {
        let mid = lo + (i as f64 + 0.5) * width;
        for (x, w) in GL16 {
            let dx = 0.5 * width * x;
            sum += w * (f(mid - dx) + f(mid + dx));
        }
    }
    sum * (0.5 * width)
}

// Include endpoints (which can represent one-sided limits at a region edge).
pub(super) fn unimodal_peak(mut lo: f64, mut hi: f64, f: impl Fn(f64) -> f64) -> f64 {
    let mut best = f(lo).max(f(hi));
    for _ in 0..80 {
        let delta = (hi - lo) / 3.0;
        let (a, b) = (lo + delta, hi - delta);
        let (fa, fb) = (f(a), f(b));
        best = best.max(fa).max(fb);
        if fa > fb {
            hi = b;
        } else {
            lo = a;
        }
    }
    best
}

pub(super) fn sinc(x: f64) -> f64 {
    if x == 0.0 { 1.0 } else { libm::sin(x) / x }
}

// Integral of sinc² from 0 to u. Beyond 64 use ∫₀^∞ sinc² = π/2,
// writing the tail as 1/(2u) − Re ∫ᵤ^∞ exp(2it)/t² dt / 2.
// Eight integrations by parts leave an absolute error below 3e-14.
pub(super) fn sinc_power_integral(u: f64) -> f64 {
    if u <= 64.0 {
        return gauss(0.0, u, 1 + (u / PI) as usize, |x| square(sinc(x)));
    }
    if u > 1e15 {
        return PI / 2.0;
    }
    let (s, c) = libm::sincos(2.0 * u);
    let mut term = 0.5 / u / u;
    let mut cosine_tail = 0.0;
    for i in 0..8 {
        cosine_tail += term * [-s, c, s, -c][i % 4];
        term *= (i + 2) as f64 / (2.0 * u);
    }
    PI / 2.0 - 0.5 / u + 0.5 * cosine_tail
}

pub(super) fn square(x: f64) -> f64 {
    x * x
}
