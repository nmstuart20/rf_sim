//! Upper bounds on the peak of a finite plane-wave sum.
use super::*;
use std::collections::BTreeMap;

impl Array {
    // Exact two-phasor bound. The accessible relative phases form the interval
    // arg(b/a) ± 2π|baseline|. Find its closest approach to phase alignment.
    pub(super) fn factor_bound(&self) -> f64 {
        if let [(p, a), (q, b)] = self.entries.as_slice() {
            let delta = *q - *p;
            let span = TAU * libm::hypot(libm::hypot(delta.x, delta.y), delta.z);
            let anti = ((PI - (*b * a.conj()).arg().abs()) + span).min(PI);
            return libm::hypot(
                a.abs() - b.abs(),
                2.0 * libm::sqrt(a.abs() * b.abs()) * libm::sin(0.5 * anti),
            );
        }
        self.entries.iter().map(|(_, w)| w.abs()).sum()
    }

    // For F = |AF|², each cross term is 2 Re(wᵢwⱼ* exp(jkᵢⱼ·d)).
    // In either spherical coordinate |d'|, |d''| ≤ 1. Thus the sum of
    // 2|wᵢwⱼ| (|kᵢⱼ|²+|kᵢⱼ|) bounds each pure second derivative of F.
    // The bilinear interpolation error on a box of widths h,l is then
    // ≤ M(h²+l²)/8. A bound needs only the four corner powers.
    pub(super) fn refine_bound(&self, mut upper: f64, measured: f64) -> f64 {
        if self.entries.len() < 3 || upper <= measured * (1.0 + 5e-7) {
            return upper;
        }
        let mut curvature = 0.0;
        for (i, &(p, w)) in self.entries.iter().enumerate() {
            for &(q, v) in &self.entries[..i] {
                let k = TAU * (p - q).norm();
                curvature += (2.0 * w.abs() * v.abs()) * (k * k + k);
            }
        }
        if !curvature.is_finite() {
            return upper;
        }
        // An axis-aligned line has only one independent direction cosine.
        let line = [Vec3::X, Vec3::Y, Vec3::Z].into_iter().find(|&axis| {
            self.entries
                .iter()
                .all(|(p, _)| p.cross(axis) == Vec3::ZERO)
        });
        let g = self.element.peak_gain() * square(self.scale);
        let bound = |cell: Cell| {
            let mut peak = 0.0_f64;
            for t in [cell.t, cell.t + cell.h] {
                if let Some(axis) = line {
                    peak = peak.max(self.factor(axis * t).norm_sqr());
                } else {
                    let (r, z) = libm::sincos(t);
                    for p in [cell.p, cell.p + cell.l] {
                        let (s, c) = libm::sincos(p);
                        peak = peak.max(self.factor(Vec3::new(r * c, r * s, z)).norm_sqr());
                    }
                }
            }
            g * (peak + curvature * (square(cell.h) + square(cell.l)) / 8.0)
        };
        let initial = if line.is_some() {
            Cell {
                t: -1.0,
                p: 0.0,
                h: 2.0,
                l: 0.0,
            }
        } else {
            Cell {
                t: 0.0,
                p: -PI,
                h: PI,
                l: TAU,
            }
        };
        // Nonnegative finite f64 values order identically to their bit patterns.
        // Serial indices deterministically break ties without dropping boxes.
        let mut cells = BTreeMap::new();
        cells.insert((upper.to_bits(), 0), initial);
        for i in 0..2048 {
            let Some(((bits, _), cell)) = cells.pop_last() else {
                break;
            };
            upper = f64::from_bits(bits);
            if upper <= measured * (1.0 + 5e-7) {
                break;
            }
            let (mut a, mut b) = (cell, cell);
            if cell.h >= cell.l {
                a.h *= 0.5;
                b.h = a.h;
                b.t += a.h;
            } else {
                a.l *= 0.5;
                b.l = a.l;
                b.p += a.l;
            }
            for (j, child) in [a, b].into_iter().enumerate() {
                let key = bound(child).min(upper).to_bits();
                cells.insert((key, 2 * i + j + 1), child);
            }
        }
        upper.max(measured)
    }
}
#[derive(Clone, Copy)]
struct Cell {
    t: f64,
    p: f64,
    h: f64,
    l: f64,
}
