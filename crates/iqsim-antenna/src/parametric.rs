//! Analytic antenna fields, with normalization computed once at construction.
//! Each quadrature visits a deterministic number and order of nodes for a
//! given geometry. The model docs describe the integration coordinates.
//! Independent midpoint integrals (see the crate's directivity tests) agree
//! with the expected mean gains within 5.3·10⁻¹⁰ for the wire and patch
//! cases, 4.8·10⁻⁸ for the 10-wavelength dish, 1.5·10⁻⁸ for the three
//! SSR channels and 4.5·10⁻⁷ for the 2-, 4- and 8-element broadside arrays.
use crate::{
    C64, FieldGain, Pattern, PatternError, SphericalDir,
    jones::{finite, unit},
    spherical,
};
use iqsim_geo::Vec3;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};
mod array;
mod isoflux;
mod numeric;
mod ssr;
pub use array::Array;
pub use isoflux::Isoflux;
use numeric::{gauss, sinc, square, unimodal_peak};
pub use ssr::{SsrAntenna, SsrChannel, SsrParams};

fn theta_field(amplitude: f64) -> FieldGain {
    FieldGain {
        e_theta: C64::new(amplitude, 0.0),
        e_phi: C64::ZERO,
    }
}

/// Ideal lossless isotropic radiator with adaptive polarization.
#[derive(Clone, Copy, Debug, Default)]
pub struct Isotropic;
impl Pattern for Isotropic {
    fn field(&self, _dir: Vec3) -> FieldGain {
        theta_field(1.0)
    }
    fn peak_gain(&self) -> f64 {
        1.0
    }
    fn polarization_agnostic(&self) -> bool {
        true
    }
}

/// A lossless, θ̂-polarized thin wire along +z.
#[derive(Clone, Copy, Debug)]
pub struct Dipole {
    half_wave: bool,
}
impl Dipole {
    /// Short dipole with gain 1.5 sin²θ.
    pub fn short() -> Result<Self, PatternError> {
        Ok(Self { half_wave: false })
    }
    /// Half-wave dipole with sinusoidal element current.
    pub fn half_wave() -> Result<Self, PatternError> {
        Ok(Self { half_wave: true })
    }
}

// [cos(k cosθ) − cos(k)]/sinθ, divided by k²/2, using the
// difference-of-cosines identity. This stays conditioned at poles and tiny k.
fn wire(k: f64, radial: f64, z: f64) -> f64 {
    radial * sinc(0.5 * k * (1.0 + z)) * sinc(0.5 * k * (1.0 - z))
}
impl Pattern for Dipole {
    fn field(&self, dir: Vec3) -> FieldGain {
        let d = unit(dir);
        let radial = libm::hypot(d.x, d.y);
        let shape = if self.half_wave {
            (FRAC_PI_2 * FRAC_PI_2 / 2.0) * wire(FRAC_PI_2, radial, d.z)
        } else {
            radial
        };
        theta_field(libm::sqrt(self.peak_gain()) * shape)
    }
    fn peak_gain(&self) -> f64 {
        // 4/Cin(2π), from integrating (1−cos t)/t by its convergent
        // Taylor series Σ (−1)^(n+1) (2π)^(2n)/((2n)(2n)!), n ≥ 1.
        if self.half_wave {
            1.640_922_376_984_585
        } else {
            1.5
        }
    }
}

/// Vertical monopole of electrical height h over the x–y ground plane.
///
/// An infinite plane uses the image-theory wire field above the horizon.
/// A finite disk is an engineering approximation. With elevation e and
/// e₀ = atan(1/(2πR)), the horizon voltage fraction is L = sin(e₀).
/// The upper wire field is multiplied by 1−(1−L)exp(−e/e₀). The lower
/// hemisphere mirrors the wire field and multiplies it by L exp(e/e₀).
/// Integrating power with cos(e) de uses four GL16 panels on each side of
/// the scale break min(32e₀,π/2), separately on each hemisphere. An
/// 80-step ternary search includes the ends of both upper intervals.
#[derive(Clone, Copy, Debug)]
pub struct Monopole {
    k: f64,
    disk: Option<(f64, f64)>,
    scale: f64,
    peak: f64,
}
impl Monopole {
    /// Constructs a monopole with 0 < h ≤ ½ wavelength. A finite disk
    /// radius must be positive and is measured in wavelengths.
    pub fn new(height_wl: f64, ground_radius_wl: Option<f64>) -> Result<Self, PatternError> {
        if !(0.0 < height_wl && height_wl <= 0.5) {
            return Err(PatternError::new(
                "monopole height must be in (0, 0.5] wavelengths",
            ));
        }
        let mut model = Self {
            k: TAU * height_wl,
            disk: None,
            scale: 1.0,
            peak: 0.0,
        };
        let split = if let Some(r) = ground_radius_wl {
            if !(r.is_finite() && r > 0.0) {
                return Err(PatternError::new(
                    "ground radius must be positive and finite",
                ));
            }
            let e0 = libm::atan2(1.0 / TAU, r);
            model.disk = Some((e0, libm::sin(e0)));
            (32.0 * e0).min(FRAC_PI_2)
        } else {
            FRAC_PI_2
        };
        let raw = |e: f64, lower| {
            let (z, r) = libm::sincos(e);
            wire(model.k, r, z) * model.taper(e, lower)
        };
        let mut power = 0.0;
        let mut peak = 0.0_f64;
        for (a, b) in [(0.0, split), (split, FRAC_PI_2)] {
            if a == b {
                continue;
            }
            power += gauss(a, b, 4, |e| {
                (square(raw(e, false)) + square(raw(e, true))) * libm::cos(e)
            });
            peak = peak.max(unimodal_peak(a, b, |e| raw(e, false)));
        }
        model.scale = libm::sqrt(2.0 / power);
        model.peak = square(peak * model.scale);
        Ok(model)
    }
    /// Quarter-wave blade above the specified ground plane.
    pub fn blade(ground_radius_wl: Option<f64>) -> Result<Self, PatternError> {
        Self::new(0.25, ground_radius_wl)
    }
    fn taper(&self, e_abs: f64, lower: bool) -> f64 {
        match self.disk {
            None => {
                if lower {
                    0.0
                } else {
                    1.0
                }
            }
            Some((e0, leak)) => {
                if lower {
                    leak * libm::exp(-e_abs / e0)
                } else {
                    leak - (1.0 - leak) * libm::expm1(-e_abs / e0)
                }
            }
        }
    }
}
impl Pattern for Monopole {
    fn field(&self, dir: Vec3) -> FieldGain {
        let d = unit(dir);
        let radial = libm::hypot(d.x, d.y);
        let e = libm::atan2(d.z.abs(), radial);
        theta_field(self.scale * wire(self.k, radial, d.z.abs()) * self.taper(e, d.z <= 0.0))
    }
    fn peak_gain(&self) -> f64 {
        self.peak
    }
    fn region(&self, dir: Vec3) -> u32 {
        u32::from(dir.z <= 0.0)
    }
}

/// Polarization of an aperture field in the antenna frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Polarization {
    /// Unit transverse projection of a real reference vector.
    Linear {
        /// Nonzero real reference in antenna coordinates.
        reference: Vec3,
    },
    /// IEEE right-hand circular with exp(+jωt) time dependence.
    Rhcp,
    /// IEEE left-hand circular with exp(+jωt) time dependence.
    Lhcp,
}
impl Polarization {
    fn validate(self) -> Result<Self, PatternError> {
        if let Self::Linear { reference } = self
            && (!finite(reference) || reference == Vec3::ZERO)
        {
            return Err(PatternError::new(
                "linear polarization needs a nonzero finite reference",
            ));
        }
        Ok(self)
    }
    fn field(self, s: &SphericalDir, a: f64) -> FieldGain {
        if let Self::Linear { reference } = self {
            return FieldGain::linear(reference, s, C64::new(a, 0.0));
        }
        let sign = if self == Self::Rhcp { -1.0 } else { 1.0 };
        let e_theta = C64::from_polar(a * FRAC_1_SQRT_2, sign * s.phi);
        FieldGain {
            e_theta,
            e_phi: C64::new(-sign * e_theta.im, sign * e_theta.re),
        }
    }
}

/// Front-hemisphere uniform circular aperture with Airy voltage 2J₁(u)/u,
/// u = πD sinθ. Its spherical mean gain is η[1−J₁(2πD)/(πD)].
/// Integrating with sinθ dθ gives the circular-piston radiation-resistance
/// integral ([García et al., Eq. 4](https://doi.org/10.1121/10.0013569)).
#[derive(Clone, Copy, Debug)]
pub struct Dish {
    k: f64,
    peak: f64,
    pol: Polarization,
}
impl Dish {
    /// Positive diameter in wavelengths and aperture efficiency in [0, 1].
    pub fn new(
        diameter_wl: f64,
        efficiency: f64,
        polarization: Polarization,
    ) -> Result<Self, PatternError> {
        let k = PI * diameter_wl;
        let peak = efficiency * (k * k);
        if !(k > 0.0 && peak.is_finite() && (0.0..=1.0).contains(&efficiency)) {
            return Err(PatternError::new(
                "invalid dish diameter, efficiency or peak gain",
            ));
        }
        Ok(Self {
            k,
            peak,
            pol: polarization.validate()?,
        })
    }
}
impl Pattern for Dish {
    fn field(&self, dir: Vec3) -> FieldGain {
        if dir.z <= 0.0 {
            return FieldGain::ZERO;
        }
        let s = spherical(dir);
        let u = -self.k * s.theta_hat.z;
        let shape = if u.abs() < 1e-5 {
            1.0 - u * u / 8.0
        } else {
            2.0 * libm::j1(u) / u
        };
        self.pol.field(&s, libm::sqrt(self.peak) * shape)
    }
    fn peak_gain(&self) -> f64 {
        self.peak
    }
    fn region(&self, dir: Vec3) -> u32 {
        u32::from(dir.z <= 0.0)
    }
}

/// Lossless front-hemisphere patch with gain 2(q+1) cos^q θ.
#[derive(Clone, Copy, Debug)]
pub struct Patch {
    q: f64,
    pol: Polarization,
}
impl Patch {
    /// Constructs a patch with positive finite exponent and representable peak.
    pub fn new(q: f64, polarization: Polarization) -> Result<Self, PatternError> {
        if !(q > 0.0 && (2.0 * (q + 1.0)).is_finite()) {
            return Err(PatternError::new("invalid patch exponent"));
        }
        Ok(Self {
            q,
            pol: polarization.validate()?,
        })
    }
}
impl Pattern for Patch {
    fn field(&self, dir: Vec3) -> FieldGain {
        if dir.z <= 0.0 {
            return FieldGain::ZERO;
        }
        let s = spherical(dir);
        self.pol.field(
            &s,
            libm::sqrt(self.peak_gain()) * libm::pow(unit(dir).z.min(1.0), 0.5 * self.q),
        )
    }
    fn peak_gain(&self) -> f64 {
        2.0 * (self.q + 1.0)
    }
    fn region(&self, dir: Vec3) -> u32 {
        u32::from(dir.z <= 0.0)
    }
}
