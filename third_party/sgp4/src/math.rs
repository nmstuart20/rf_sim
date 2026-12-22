// Parquet enables num-traits/std for the entire graph, overriding its libm
// implementations. Bind the SGP4 operations directly in this no_std crate.
pub(crate) trait Float {
    fn det_sin(self) -> f64;
    fn det_cos(self) -> f64;
    fn det_sqrt(self) -> f64;
    fn det_atan2(self, x: f64) -> f64;
    fn det_powf(self, n: f64) -> f64;
    fn det_powi(self, n: i32) -> f64;
    fn det_floor(self) -> f64;
    fn det_round(self) -> f64;
}

impl Float for f64 {
    fn det_sin(self) -> f64 {
        libm::sin(self)
    }
    fn det_cos(self) -> f64 {
        libm::cos(self)
    }
    fn det_sqrt(self) -> f64 {
        libm::sqrt(self)
    }
    fn det_atan2(self, x: f64) -> f64 {
        libm::atan2(self, x)
    }
    fn det_powf(self, n: f64) -> f64 {
        libm::pow(self, n)
    }
    fn det_powi(self, n: i32) -> f64 {
        match n {
            2 => self * self,
            3 => self * self * self,
            4 => (self * self) * (self * self),
            _ => libm::pow(self, f64::from(n)),
        }
    }
    fn det_floor(self) -> f64 {
        libm::floor(self)
    }
    fn det_round(self) -> f64 {
        libm::round(self)
    }
}
