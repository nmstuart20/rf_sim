//! Ground electrical properties for coherent reflection (contracts §26.4).
//!
//! The presets evaluate [ITU-R P.527-6 (09/2021)](https://www.itu.int/rec/R-REC-P.527-6-202109-I/en),
//! Annex 1, over the plotted range 0.1–1000 GHz. External tables supply the
//! real relative permittivity and **total** effective conductivity at each
//! carrier, including dielectric losses. The phasor convention is exp(+jωt).

use crate::TerrainError;

/// Vacuum permittivity in F/m, fixed for conversions to effective conductivity.
const EPSILON_0: f64 = 8.854_187_812_8e-12;

fn omega_epsilon(frequency_hz: f64) -> f64 {
    (std::f64::consts::TAU * EPSILON_0) * frequency_hz
}

/// Validated electrical properties of a nonmagnetic half-space at one frequency.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GroundConstants {
    frequency_hz: f64,
    epsilon_r: f64,
    sigma_s_m: f64,
}

impl GroundConstants {
    /// Require a positive frequency, relative permittivity ≥ 1, nonnegative
    /// effective conductivity and finite inputs, wavelength and loss term.
    pub fn new(frequency_hz: f64, epsilon_r: f64, sigma_s_m: f64) -> Result<Self, TerrainError> {
        let ground = Self {
            frequency_hz,
            epsilon_r,
            sigma_s_m,
        };
        if !frequency_hz.is_finite()
            || frequency_hz <= 0.0
            || !(iqsim_geo::SPEED_OF_LIGHT_M_S / frequency_hz).is_finite()
        {
            return Err(TerrainError::Query(
                "expected positive finite ground frequency in Hz with finite wavelength".into(),
            ));
        }
        if !epsilon_r.is_finite() || epsilon_r < 1.0 {
            return Err(TerrainError::Query(
                "expected finite relative permittivity >= 1".into(),
            ));
        }
        if !sigma_s_m.is_finite() || sigma_s_m < 0.0 || !ground.loss().is_finite() {
            return Err(TerrainError::Query(
                "expected nonnegative finite conductivity in S/m with finite loss".into(),
            ));
        }
        Ok(ground)
    }

    /// Carrier in Hz.
    pub fn frequency_hz(self) -> f64 {
        self.frequency_hz
    }

    /// Real part ε′ of the relative permittivity.
    pub fn epsilon_r(self) -> f64 {
        self.epsilon_r
    }

    /// Effective conductivity in S/m.
    pub fn sigma_s_m(self) -> f64 {
        self.sigma_s_m
    }

    /// Nonnegative ε″ in ε′ − jε″ (P.527-6 eqs. 1b–2).
    pub fn loss(self) -> f64 {
        self.sigma_s_m / omega_epsilon(self.frequency_hz)
    }
}

/// P.527-6 example materials, evaluated at the carrier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GroundPreset {
    /// §5.2, Table 2 class 3 and Fig. 16, 7% volumetric water at 23 °C.
    DrySiltyLoam,
    /// §5.2, Table 2 class 3 and Fig. 14, 50% volumetric water at 23 °C.
    WetSiltyLoam,
    /// §5.1.1, Fig. 2, pure water at 20 °C.
    PureWater,
    /// §5.1.2, Fig. 2, 35 g/kg salinity at 20 °C.
    SeaWater,
}

impl GroundPreset {
    /// Evaluate between 100 MHz and 1 THz inclusive, without extrapolation.
    pub fn at(self, frequency_hz: f64) -> Result<GroundConstants, TerrainError> {
        if !(1e8..=1e12).contains(&frequency_hz) {
            return Err(TerrainError::Query(format!(
                "ground preset {self:?} requires 100 MHz to 1 THz, got {frequency_hz} Hz"
            )));
        }
        let ghz = frequency_hz / 1e9;
        let (real, loss) = match self {
            Self::DrySiltyLoam => silty_loam(ghz, 0.07),
            Self::WetSiltyLoam => silty_loam(ghz, 0.5),
            Self::PureWater => water(ghz, 20.0, false),
            Self::SeaWater => water(ghz, 20.0, true),
        };
        GroundConstants::new(frequency_hz, real, loss * omega_epsilon(frequency_hz))
    }
}

// P.527-6 eqs. 5–27. Two Debye relaxations, with salinity corrections
// for sea water only. Keep the recommendation's factor 18 in eq. 16.
fn water(f: f64, t: f64, sea: bool) -> (f64, f64) {
    let theta = 300.0 / (t + 273.15) - 1.0;
    let mut es = 77.66 + 103.3 * theta;
    let mut e1 = 0.0671 * es;
    let mut einf = 3.52 - 7.52 * theta;
    let mut f1 = 20.20 - 146.4 * theta + 316.0 * theta * theta;
    let mut f2 = 39.8 * f1;
    let mut sigma = 0.0;
    if sea {
        let s = 35.0;
        es *= libm::exp(-3.33330e-3 * s + 4.74868e-6 * s * s);
        f1 *= 1.0
            + s * (2.3232e-3 - 7.9208e-5 * t
                + 3.6764e-6 * t * t
                + 3.5594e-7 * t * t * t
                + 8.9795e-9 * t * t * t * t);
        e1 *= libm::exp(-6.28908e-3 * s + 1.76032e-4 * s * s - 9.22144e-5 * t * s);
        f2 *= 1.0 + s * (-1.99723e-2 + 1.81176e-4 * t);
        einf *= 1.0 + s * (-2.04265e-3 + 1.57883e-4 * t);
        let sigma35 = 2.903602 + 8.607e-2 * t + 4.738817e-4 * t * t - 2.991e-6 * t * t * t
            + 4.3047e-9 * t * t * t * t;
        let r15 = s * (37.5109 + 5.45216 * s + 1.4409e-2 * s * s) / (1004.75 + 182.283 * s + s * s);
        let a0 = (6.9431 + 3.2841 * s - 9.9486e-2 * s * s) / (84.850 + 69.024 * s + s * s);
        let a1 = 49.843 - 0.2276 * s + 0.198e-2 * s * s;
        sigma = sigma35 * r15 * (1.0 + a0 * (t - 15.0) / (a1 + t));
    }
    let x = f / f1;
    let y = f / f2;
    let a = (es - e1) / (1.0 + x * x);
    let b = (e1 - einf) / (1.0 + y * y);
    (a + b + einf, x * a + y * b + 18.0 * sigma / f)
}

// P.527-6 Table 2, class 3, eqs. 58–70. The two effective conductivity
// terms modify the free water before the nonlinear mixing step.
fn silty_loam(f: f64, moisture: f64) -> (f64, f64) {
    let (sand, clay, rho_s, rho_b) = (30.63, 13.48, 2.59, 1.5750);
    let alpha = 0.65;
    let mineral = 1.01 + 0.44 * rho_s;
    let esm = mineral * mineral - 0.062;
    let beta1 = 1.2748 - 0.00519 * sand - 0.00152 * clay;
    let beta2 = 1.33797 - 0.00603 * sand - 0.00166 * clay;
    let sigma1 = 0.0467 + 0.2204 * rho_b - 0.004111 * sand - 0.006614 * clay;
    let sigma2 = -1.645 + 1.939 * rho_b - 0.0225622 * sand + 0.01594 * clay;
    let x = f / 1.35;
    let delta = (sigma1 - sigma2) / (1.0 + x * x);
    let scale = (18.0 / f) * (rho_s - rho_b) / (rho_s * moisture);
    let (real, loss) = water(f, 23.0, false);
    let fw_real = real + scale * x * delta;
    let fw_loss = loss + scale * (sigma2 + delta);
    let mix = 1.0
        + (rho_b / rho_s) * (libm::pow(esm, alpha) - 1.0)
        + libm::pow(moisture, beta1) * libm::pow(fw_real, alpha)
        - moisture;
    (
        libm::pow(mix, 1.0 / alpha),
        libm::pow(moisture, beta2 / alpha) * fw_loss,
    )
}

/// A nonempty, strictly frequency-ordered external ground table.
/// A single entry is valid only at its exact frequency.
#[derive(Clone, Debug, PartialEq)]
pub struct GroundTable(Vec<GroundConstants>);

impl GroundTable {
    /// Validate in file order. Never sort or merge ambiguous rows.
    pub fn new(rows: Vec<GroundConstants>) -> Result<Self, TerrainError> {
        if rows.is_empty()
            || rows
                .windows(2)
                .any(|w| w[0].frequency_hz >= w[1].frequency_hz)
        {
            return Err(TerrainError::Query(
                "ground table needs one or more rows in strictly increasing frequency order".into(),
            ));
        }
        Ok(Self(rows))
    }

    /// Interpolate ε′ and effective σ linearly in Hz between rows.
    /// Exact knots return the original values. Outside the table is an error.
    pub fn at(&self, frequency_hz: f64) -> Result<GroundConstants, TerrainError> {
        let i = self.0.partition_point(|r| r.frequency_hz < frequency_hz);
        if !frequency_hz.is_finite() || i == self.0.len() || frequency_hz < self.0[0].frequency_hz {
            return Err(TerrainError::Query(format!(
                "ground table does not cover {frequency_hz} Hz"
            )));
        }
        let b = self.0[i];
        if b.frequency_hz == frequency_hz {
            return Ok(b);
        }
        let a = self.0[i - 1];
        let t = (frequency_hz - a.frequency_hz) / (b.frequency_hz - a.frequency_hz);
        let lerp = |x: f64, y: f64| x + t * (y - x);
        GroundConstants::new(
            frequency_hz,
            lerp(a.epsilon_r, b.epsilon_r),
            lerp(a.sigma_s_m, b.sigma_s_m),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn preset_examples() {
        use GroundPreset::*;
        // Independent complex Debye calculation with 1/(1+j f/f_i) and
        // σ₂ + (σ₁−σ₂)/(1−j f/1.35) for the soil conductivity correction.
        for (preset, real, loss) in [
            (DrySiltyLoam, 4.333990847839654, 0.47369688481459177),
            (WetSiltyLoam, 30.384761722480803, 3.1527494791981527),
            (PureWater, 79.76620910155013, 4.786809379963182),
            (SeaWater, 71.48951735064412, 82.61043539993709),
        ] {
            let g = preset.at(1.09e9).unwrap();
            assert!((g.epsilon_r() - real).abs() < 1e-12);
            assert!((g.loss() - loss).abs() < 1e-12);
            assert!(preset.at(1e8).unwrap().epsilon_r() > preset.at(1e12).unwrap().epsilon_r());
            for f in [f64::NAN, 1e8 - 1.0, 1e12 + 1.0] {
                assert!(preset.at(f).is_err());
            }
        }
    }

    #[test]
    fn table_interpolates_conductivity_before_converting_to_loss() {
        let a = GroundConstants::new(1e8, 10.0, 0.01).unwrap();
        let b = GroundConstants::new(5e8, 6.0, 0.09).unwrap();
        let t = GroundTable::new(vec![a, b]).unwrap();
        assert_eq!(t.at(1e8).unwrap(), a);
        assert_eq!(t.at(5e8).unwrap(), b);
        let g = t.at(2e8).unwrap();
        assert_eq!(g.epsilon_r(), 9.0);
        assert_eq!(g.sigma_s_m(), 0.03);
        assert_eq!(g.frequency_hz(), 2e8);
        for f in [f64::NAN, f64::INFINITY, 1e8 - 1.0, 5e8 + 1.0] {
            assert!(t.at(f).is_err());
        }
        let single = GroundTable::new(vec![b]).unwrap();
        assert_eq!(single.at(5e8).unwrap(), b);
        assert!(single.at(2e8).is_err());
    }

    #[test]
    fn rejects_invalid_ground_data() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.0] {
            assert!(GroundConstants::new(bad, 4.0, 0.0).is_err());
            assert!(GroundConstants::new(1e9, bad, 0.0).is_err());
            assert!(GroundConstants::new(1e9, 4.0, bad).is_err());
        }
        assert!(GroundConstants::new(0.0, 4.0, 0.0).is_err());
        assert!(GroundConstants::new(1e9, 0.99, 0.0).is_err());
        assert!(GroundConstants::new(1e9, 4.0, f64::MAX).is_err());
        let a = GroundPreset::PureWater.at(1e9).unwrap();
        let b = GroundPreset::SeaWater.at(1e9).unwrap();
        let c = GroundPreset::SeaWater.at(2e9).unwrap();
        for rows in [vec![], vec![a, b], vec![c, a]] {
            assert!(GroundTable::new(rows).is_err());
        }
    }
}
