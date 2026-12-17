//! Coherent weighted arrays in element-frame wavelengths.
use super::*;
use std::sync::Arc;
mod peak;

/// An element field multiplied by Σ wₙ exp(+j2π pₙ·d̂) and a positive scale.
///
/// Positions are in wavelengths. A common translation changes only field phase.
/// The voltage scale preserves the element's spherical power integral, including
/// its efficiency. Quadrature uses composite GL16 in cosθ, split at the
/// horizon, and uniformly spaced φ midpoints. Both resolutions grow with
/// aperture. For long baselines, each interference term instead uses a polar
/// axis along its baseline. A two-node linear Filon rule integrates the
/// oscillating exponential exactly against a linear approximation of the
/// azimuth-averaged element gain in each direction-cosine interval.
/// Successive doubled rules must agree on the normalization to
/// 2·10⁻⁸ relative. Highly oscillatory or insufficiently resolved patterns
/// can return a construction error. As with any sampled quadrature the
/// element's angular structure must be resolved by the nodes.
///
/// The peak search includes the Cartesian axes and quadrature directions,
/// then refines the best sample in its tangent plane. The triangle inequality
/// supplies a global upper bound G_element,max (scale Σ|wₙ|)². A pair has
/// an exact factor bound from its accessible phase interval. Larger arrays
/// tighten the bound by bisecting up to 2048 angular boxes in descending
/// bound order, using the interpolation error from the factor power’s
/// second derivatives. Axis-aligned lines use one direction cosine. When the
/// search reaches that bound to 10⁻⁶ relative, its peak is certified.
/// Otherwise the reference gain uses the upper bound. For a custom element,
/// the pattern interface gives no local gain bounds between search points.
#[derive(Clone, Debug)]
pub struct Array {
    element: Arc<dyn Pattern>,
    origin: Vec3,
    entries: Vec<(Vec3, C64)>,
    scale: f64,
    peak: f64,
}

impl Array {
    /// Constructs a normalized array of equally oriented elements. Weights
    /// retain their relative complex phases and input order. Lengths must
    /// agree and the weighted field must radiate finite, nonzero power.
    pub fn new(
        element: Arc<dyn Pattern>,
        positions_wl: Vec<Vec3>,
        weights: Vec<C64>,
    ) -> Result<Self, PatternError> {
        if positions_wl.is_empty() || positions_wl.len() != weights.len() {
            return Err(PatternError::new(
                "expected one position and weight per array element",
            ));
        }
        if !positions_wl.iter().copied().all(finite)
            || weights
                .iter()
                .any(|w| !w.re.is_finite() || !w.im.is_finite())
        {
            return Err(PatternError::new("non-finite array position or weight"));
        }
        // A common positive weight scale cancels in the normalization.
        let weight_max = weights
            .iter()
            .map(|w| w.re.abs().max(w.im.abs()))
            .fold(0.0, f64::max);
        if weight_max == 0.0 {
            return Err(PatternError::new("array weights are all zero"));
        }
        // Summing weights of colocated elements first preserves exact cancellation
        // even when their common phase would round the individual products.
        let mut entries: Vec<(Vec3, C64)> = Vec::with_capacity(weights.len());
        for (p, w) in positions_wl.into_iter().zip(weights) {
            let w = C64::new(w.re / weight_max, w.im / weight_max);
            if let Some((_, old)) = entries.iter_mut().find(|(q, _)| *q == p) {
                *old += w;
            } else {
                entries.push((p, w));
            }
        }
        entries.retain(|(_, w)| *w != C64::ZERO);
        if entries.is_empty() {
            return Err(PatternError::new("array weights cancel at every position"));
        }
        let origin = entries[0].0;
        for (p, _) in &mut entries {
            *p = *p - origin;
        }
        let mut array = Self {
            element,
            origin,
            entries,
            scale: 1.0,
            peak: 0.0,
        };
        if array.entries.len() == 1 {
            let w = array.entries[0].1;
            array.entries[0].1 = C64::new(w.re / w.abs(), w.im / w.abs());
            array.peak = array.element.peak_gain();
            return Ok(array);
        }
        let radius = array
            .entries
            .iter()
            .map(|(p, _)| libm::hypot(libm::hypot(p.x, p.y), p.z))
            .fold(0.0, f64::max);
        if !(4.0 * PI * radius).is_finite() {
            return Err(PatternError::new("unrepresentable array baseline phase"));
        }
        let mut best = (0.0, Vec3::Z);
        for dir in [Vec3::Z, -Vec3::Z, Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y] {
            let gain = array.power(dir);
            if gain > best.0 {
                best = (gain, dir);
            }
        }
        let mut integrate = |refinement| {
            if radius > 12.0 {
                array.baseline_ratio(16 * refinement, &mut best)
            } else {
                let panels = (1.0 + radius / 3.0).ceil() as usize;
                array.integral_ratio(panels * refinement, &mut best)
            }
        };
        let mut prev = integrate(1)?;
        let mut converged = false;
        for refinement in [2, 4, 8] {
            let ratio = integrate(refinement)?;
            if (ratio - prev).abs() <= 2e-8 * ratio {
                array.scale = libm::sqrt(ratio);
                converged = true;
                break;
            }
            prev = ratio;
        }
        if !converged {
            return Err(PatternError::new(
                "array power normalization did not converge",
            ));
        }
        let mut upper = array.element.peak_gain() * square(array.scale * array.factor_bound());
        if !upper.is_finite() {
            return Err(PatternError::new("non-finite array peak bound"));
        }
        let mut measured = best.0 * square(array.scale);
        if measured < upper * (1.0 - 5e-7) {
            measured = array.refine_peak(best) * square(array.scale);
            upper = array.refine_bound(upper, measured);
        }
        // Keeping the upper end also avoids accumulating one search tolerance
        // per level if a caller constructs an array of arrays.
        array.peak = upper.max(measured);
        Ok(array)
    }
    fn factor(&self, d: Vec3) -> C64 {
        let mut sum = C64::ZERO;
        for &(delta, w) in &self.entries {
            sum += w * C64::from_polar(1.0, TAU * delta.dot(d));
        }
        sum
    }
    fn power(&self, d: Vec3) -> f64 {
        self.element.field(d).gain() * self.factor(d).norm_sqr()
    }

    // The diagonal terms integrate to |wᵢ|² times element power. For each
    // off-diagonal term align the polar axis with pᵢ−pⱼ, giving exp(jkx).
    // On a cell of half-width h the exact exponential moments for 1 and
    // (x−mid)/h are sinc(kh) and j(sinc(kh)−cos(kh))/(kh).
    fn baseline_ratio(&self, n: usize, best: &mut (f64, Vec3)) -> Result<f64, PatternError> {
        let mut relative_power: f64 = self.entries.iter().map(|(_, w)| w.norm_sqr()).sum();
        let meridians: Vec<_> = (0..2 * n)
            .map(|i| libm::sincos(PI * (i as f64 + 0.5) / n as f64))
            .collect();
        let root3 = libm::sqrt(3.0);
        for (i, &(p, a)) in self.entries.iter().enumerate() {
            for &(q, b) in &self.entries[..i] {
                let delta = p - q;
                let axis = unit(delta);
                let basis = spherical(axis);
                let k = TAU * libm::hypot(libm::hypot(delta.x, delta.y), delta.z);
                let kh = k / n as f64;
                let m0 = sinc(kh);
                let m1 = if kh < 1e-3 {
                    kh * (1.0 / 3.0 - kh * kh / 30.0)
                } else {
                    (m0 - libm::cos(kh)) / kh
                };
                let mut moment = C64::ZERO;
                let mut power = 0.0;
                for cell in 0..n {
                    let mid = (2 * cell + 1) as f64 / n as f64 - 1.0;
                    let mut g = [0.0; 2];
                    for (&sign, gain) in [-1.0, 1.0].iter().zip(&mut g) {
                        let x = mid + sign / (n as f64 * root3);
                        let r = libm::sqrt((1.0 - x) * (1.0 + x));
                        for &(s, c) in &meridians {
                            let d = axis * x + (basis.theta_hat * c + basis.phi_hat * s) * r;
                            let element = self.element.field(d).gain();
                            *gain += element;
                            let sampled = element * self.factor(d).norm_sqr();
                            if sampled > best.0 {
                                *best = (sampled, d);
                            }
                        }
                    }
                    let avg = 0.5 * (g[0] + g[1]);
                    power += avg;
                    moment += C64::from_polar(1.0, k * mid)
                        * C64::new(m0 * avg, m1 * (0.5 * root3) * (g[1] - g[0]));
                }
                relative_power += 2.0 * (a * b.conj() * moment).re / power;
            }
        }
        let ratio = 1.0 / relative_power;
        if ratio > 0.0 && ratio.is_finite() {
            Ok(ratio)
        } else {
            Err(PatternError::new("array baseline power is unresolved"))
        }
    }

    fn integral_ratio(&self, panels: usize, best: &mut (f64, Vec3)) -> Result<f64, PatternError> {
        let count = 32 * panels;
        let meridians: Vec<_> = (0..count)
            .map(|i| libm::sincos(TAU * (i as f64 + 0.5) / count as f64))
            .collect();
        let mut powers = [0.0; 2];
        for hemisphere in [-1.0, 1.0] {
            for panel in 0..panels {
                for (node, weight) in super::numeric::GL16 {
                    for sign in [-1.0, 1.0] {
                        let z =
                            hemisphere * (panel as f64 + 0.5 + 0.5 * sign * node) / panels as f64;
                        let r = libm::sqrt((1.0 - z) * (1.0 + z));
                        for &(s, c) in &meridians {
                            let d = Vec3::new(r * c, r * s, z);
                            let element = self.element.field(d).gain();
                            let array = element * self.factor(d).norm_sqr();
                            powers[0] += weight * element;
                            powers[1] += weight * array;
                            if array > best.0 {
                                *best = (array, d);
                            }
                        }
                    }
                }
            }
        }
        let ratio = powers[0] / powers[1];
        if ratio.is_finite() && ratio > 0.0 {
            Ok(ratio)
        } else {
            Err(PatternError::new(
                "array has zero or non-finite integrated power",
            ))
        }
    }
    fn refine_peak(&self, (mut best, mut dir): (f64, Vec3)) -> f64 {
        let mut step = 0.1;
        for _ in 0..64 {
            let s = spherical(dir);
            let centre = dir;
            for (x, y) in [
                (1.0, 0.0),
                (-1.0, 0.0),
                (0.0, 1.0),
                (0.0, -1.0),
                (0.7, 0.7),
                (-0.7, 0.7),
                (0.7, -0.7),
                (-0.7, -0.7),
            ] {
                let d = unit(centre + (s.theta_hat * x + s.phi_hat * y) * step);
                let gain = self.power(d);
                if gain > best {
                    best = gain;
                    dir = d;
                }
            }
            if dir == centre {
                step *= 0.5;
            }
        }
        best
    }
}
impl Pattern for Array {
    fn field(&self, dir: Vec3) -> FieldGain {
        let d = unit(dir);
        // Reduce each translation component modulo a cycle before adding.
        // Even finite absolute coordinates near f64::MAX then have a finite
        // common phase and leave the relative array geometry intact.
        let cycles = (self.origin.x * d.x).fract()
            + (self.origin.y * d.y).fract()
            + (self.origin.z * d.z).fract();
        let common = C64::from_polar(self.scale, TAU * cycles);
        self.element.field(dir).times(self.factor(d) * common)
    }
    fn peak_gain(&self) -> f64 {
        self.peak
    }
    fn polarization_agnostic(&self) -> bool {
        self.element.polarization_agnostic()
    }
    fn region(&self, dir: Vec3) -> u32 {
        self.element.region(dir)
    }
}
