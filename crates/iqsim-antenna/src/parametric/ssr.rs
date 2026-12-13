//! Separable SSR aperture patterns.
use super::numeric::sinc_power_integral;
use super::*;

const HALF_POWER_U: f64 = 1.391_557;

/// SSR sum, monopulse difference or sidelobe-control channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SsrChannel {
    /// Even sinc main beam.
    Sum,
    /// Signed derivative-of-Gaussian beam.
    Difference,
    /// Wide coverage with a boresight notch.
    Control,
}

/// Angular and polarization-independent parameters of a vertical SSR aperture.
#[derive(Clone, Copy, Debug)]
pub struct SsrParams {
    /// Full azimuth half-power beamwidth in degrees, in (0,180].
    pub az_beamwidth_deg: f64,
    /// Elevation of maximum gain, in degrees, strictly between cutoff and zenith.
    pub el_peak_deg: f64,
    /// Elevation at the start of the rising edge, in degrees, at least −90.
    pub el_cutoff_deg: f64,
    /// Control gain at boresight relative to its peak, in dB (zero or negative).
    pub control_fill_db: f64,
    /// Channel to construct.
    pub channel: SsrChannel,
}

/// Lossless, vertically polarized SSR aperture. Let b be the half-beamwidth
/// in radians and t = az/b. The front sum voltage is sinc(1.391557 t).
/// The difference voltage t exp((1−t²)/2) has an odd null and peaks at ±b.
/// Both rear hemispheres use a constant power pedestal min(0.001, 0.05 b),
/// signed in voltage on the difference channel. This gives −30 dB for the
/// reference beam and keeps rear power proportional to main-beam area when
/// the beam gets very narrow.
///
/// Control voltage rises from its specified fill to unity at the first sum
/// null (angle a, capped at π/2) with a raised cosine in power. Beyond a it
/// follows max(a/|az|, floor), with floor² = min(1,0.84 b).
/// This covers the sinc sidelobes and supplies a broad constant pedestal.
/// The design margin is 3 dB at the sum sidelobes for a 2.4° beam with
/// −20 dB control fill and equal total channel powers.
///
/// In x = sin(el), voltage rises linearly from zero at cutoff to one at peak,
/// then follows B/(B + x − x_peak), B = max(x_peak,0.05). For x_peak ≥ 0.05
/// this gives the cosecant-squared power law. The field is that amplitude times
/// the transverse projection of x̂ (not its unit vector), so it carries the
/// obliquity factor cos(el) = √(1 − x²) and vanishes smoothly at the zenith (the
/// cone of silence) instead of flipping polarization there (review fix). Power
/// separates in d(az) dx.
/// GL16 integrates the smooth pieces separately. The sinc tail uses
/// integration by parts and the inverse-angle control shoulder integrates exactly. The peak search includes the elevation kink and
/// each channel's main-lobe extrema and one-sided region limits.
#[derive(Clone, Copy, Debug)]
pub struct SsrAntenna {
    half_width: f64,
    cut: f64,
    top: f64,
    control_edge: f64,
    control_floor: f64,
    back: f64,
    fill: f64,
    channel: SsrChannel,
    scale: f64,
    peak: f64,
}

impl SsrAntenna {
    /// Validates a channel and normalizes its total realized gain to 4π.
    pub fn new(params: SsrParams) -> Result<Self, PatternError> {
        let b = params.az_beamwidth_deg.to_radians() * 0.5;
        if !(b > 0.0 && b <= FRAC_PI_2 && (PI / b).is_finite()) {
            return Err(PatternError::new("invalid SSR azimuth beamwidth"));
        }
        if !(-90.0..90.0).contains(&params.el_cutoff_deg)
            || !(params.el_peak_deg > params.el_cutoff_deg && params.el_peak_deg < 90.0)
        {
            return Err(PatternError::new(
                "expected −90 ≤ elevation cutoff < peak < 90 degrees",
            ));
        }
        if !(params.control_fill_db <= 0.0 && params.control_fill_db.is_finite()) {
            return Err(PatternError::new(
                "control fill must be finite and nonpositive in dB",
            ));
        }
        let mut model = Self {
            half_width: b,
            cut: libm::sin(params.el_cutoff_deg.to_radians()),
            top: libm::sin(params.el_peak_deg.to_radians()),
            control_edge: (PI * b / HALF_POWER_U).min(FRAC_PI_2),
            control_floor: libm::sqrt((0.84 * b).min(1.0)),
            back: libm::sqrt((0.05 * b).min(0.001)),
            fill: libm::pow(10.0, params.control_fill_db / 20.0),
            channel: params.channel,
            scale: 1.0,
            peak: 0.0,
        };
        if model.top <= model.cut {
            return Err(PatternError::new(
                "elevation nodes coincide at f64 precision",
            ));
        }
        let el_power = gauss(model.cut, model.top, 1, |x| {
            square(model.elevation(x)) * oblique(x)
        }) + gauss(model.top, 1.0, 12, |x| {
            square(model.elevation(x)) * oblique(x)
        });
        let az_power = match params.channel {
            SsrChannel::Sum => {
                let width = b / HALF_POWER_U;
                2.0 * width * sinc_power_integral(FRAC_PI_2 / width) + PI * square(model.back)
            }
            SsrChannel::Difference => {
                let end = (FRAC_PI_2 / b).min(32.0);
                2.0 * b * gauss(0.0, end, 16, |t| square(difference(t))) + PI * square(model.back)
            }
            SsrChannel::Control => {
                let edge = model.control_edge;
                let flat = (edge / model.control_floor).min(PI);
                2.0 * (gauss(0.0, edge, 1, |a| square(model.control(a)))
                    // Integral of (edge/az)² across the falling shoulder.
                    + edge * (1.0 - edge/flat)
                    + (PI - flat) * square(model.control_floor))
            }
        };
        model.scale = libm::sqrt(4.0 * PI / (az_power * el_power));
        let end = match params.channel {
            SsrChannel::Sum | SsrChannel::Difference => b,
            SsrChannel::Control => model.control_edge,
        };
        let max_az = unimodal_peak(0.0, end, |az| model.azimuth(az).abs());
        // The difference maximum can coincide with the open front boundary.
        let max_az = if params.channel == SsrChannel::Difference {
            max_az.max(difference(1.0))
        } else {
            max_az
        };
        // (x − cut)·√(1 − x²) is log-concave, so unimodal on [cut, top]; above top
        // both factors fall.
        let max_el = unimodal_peak(model.cut, model.top, |x| {
            model.elevation(x) * libm::sqrt(oblique(x))
        });
        model.peak = square(model.scale * max_az * max_el);
        if !model.peak.is_finite() {
            return Err(PatternError::new("unrepresentable SSR peak"));
        }
        Ok(model)
    }
    fn elevation(&self, x: f64) -> f64 {
        if x <= self.cut {
            0.0
        } else if x <= self.top {
            (x - self.cut) / (self.top - self.cut)
        } else {
            let b = self.top.max(0.05);
            b / (b + (x - self.top))
        }
    }
    fn control(&self, az: f64) -> f64 {
        if az >= self.control_edge {
            return (self.control_edge / az).max(self.control_floor);
        }
        let rise = libm::sin(FRAC_PI_2 * (az / self.control_edge));
        libm::sqrt(self.fill * self.fill + (1.0 - self.fill * self.fill) * rise * rise)
    }
    fn azimuth(&self, az: f64) -> f64 {
        match self.channel {
            SsrChannel::Control => self.control(az.abs()),
            SsrChannel::Sum if az.abs() >= FRAC_PI_2 => self.back,
            SsrChannel::Difference if az.abs() >= FRAC_PI_2 => self.back.copysign(az),
            SsrChannel::Sum => sinc(HALF_POWER_U * (az / self.half_width)),
            SsrChannel::Difference => difference(az / self.half_width),
        }
    }
}
/// cos²(el) = 1 − x², the obliquity of an x̂-polarized aperture in power.
fn oblique(x: f64) -> f64 {
    (1.0 - x) * (1.0 + x)
}

fn difference(t: f64) -> f64 {
    if t.abs() > 40.0 {
        0.0
    } else {
        t * libm::exp(0.5 * (1.0 - t * t))
    }
}
impl Pattern for SsrAntenna {
    fn field(&self, dir: Vec3) -> FieldGain {
        let el = self.elevation(unit(dir).x);
        let az = libm::atan2(dir.y, dir.z);
        let a = self.scale * self.azimuth(az) * el;
        // The unnormalized transverse projection of x̂: |E| = a·cos(el).
        let s = spherical(dir);
        FieldGain {
            e_theta: C64::new(a * s.theta_hat.x, 0.0),
            e_phi: C64::new(a * s.phi_hat.x, 0.0),
        }
    }
    fn peak_gain(&self) -> f64 {
        self.peak
    }
    fn region(&self, dir: Vec3) -> u32 {
        if dir.y == 0.0 && dir.z == 0.0 {
            return 12;
        }
        let x = unit(dir).x;
        let el = if x <= self.cut {
            0
        } else if x < self.top {
            1
        } else {
            2
        };
        let az = libm::atan2(dir.y, dir.z);
        let zone = match self.channel {
            SsrChannel::Control if az.abs() >= self.control_edge / self.control_floor => 2,
            SsrChannel::Control => u32::from(az.abs() >= self.control_edge),
            SsrChannel::Difference if az <= -FRAC_PI_2 => 2,
            _ => u32::from(az.abs() >= FRAC_PI_2),
        };
        el * 3 + zone
    }
}
