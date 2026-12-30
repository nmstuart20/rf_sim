//! Control-plane quantities kept as f64 in SI units: power, gain, distance, speed.
//!
//! Each converts from its exact decimal text with as few roundings as possible:
//! decimal unit factors (km, mW, ft = 0.3048 m, nmi = 1852 m) are applied exactly
//! before the single correctly rounded conversion to f64. dB conversions use `libm`.

use std::fmt;

use crate::decimal::Decimal;
use crate::error::{QuantityKind, UnitError};
use crate::text::{TextQuantity, finite, number_and_unit, text_quantity_impls, unit_pattern};

fn unknown(kind: &'static QuantityKind, unit: &str) -> UnitError {
    UnitError::UnknownUnit {
        kind,
        unit: unit.to_owned(),
    }
}

fn overflow(kind: &'static QuantityKind, text: &str) -> UnitError {
    UnitError::OutOfRange {
        kind,
        text: text.to_owned(),
        limit: "the value overflows a 64-bit float".to_owned(),
    }
}

/// `value · factor · 10^shift` exactly, then rounded once to f64. If the exact
/// product needs more than 38 digits, it rounds twice instead (decimal to f64, then
/// the multiply).
fn exact_f64(
    kind: &'static QuantityKind,
    text: &str,
    value: Decimal,
    factor: u128,
    shift: i32,
) -> Result<f64, UnitError> {
    let shifted = value.shifted(shift).ok_or_else(|| overflow(kind, text))?;
    let result = match shifted.mul_u128(factor) {
        Some(exact) => exact.to_f64(),
        None => shifted.to_f64() * factor as f64,
    };
    finite(kind, text, result)
}

// ---------------------------------------------------------------- Power

static POWER: QuantityKind = QuantityKind {
    name: "power",
    units: &["W", "mW", "dBm", "dBW"],
    example: "30 dBm",
};

/// A non-negative power in watts.
///
/// Units: W, mW, dBm, dBW. dB values convert with `libm::exp10`.
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub struct Power {
    watts: f64,
}

impl Power {
    /// A power of `watts`. `None` unless finite and non-negative.
    pub fn from_watts(watts: f64) -> Option<Self> {
        (watts.is_finite() && watts >= 0.0).then_some(Self { watts })
    }

    /// The power in watts.
    pub fn watts(self) -> f64 {
        self.watts
    }

    /// The power in dBW (−∞ for zero).
    pub fn dbw(self) -> f64 {
        10.0 * libm::log10(self.watts)
    }

    /// The power in dBm (−∞ for zero).
    pub fn dbm(self) -> f64 {
        self.dbw() + 30.0
    }
}

impl TextQuantity for Power {
    const KIND: &'static QuantityKind = &POWER;

    fn parse_text(text: &str) -> Result<Self, UnitError> {
        let kind = Self::KIND;
        let (value, unit) = number_and_unit(kind, text)?;
        let watts = match unit {
            "W" => exact_f64(kind, text, value, 1, 0)?,
            "mW" => exact_f64(kind, text, value, 1, -3)?,
            "dBW" => libm::exp10(finite(kind, text, value.to_f64())? / 10.0),
            "dBm" => libm::exp10((finite(kind, text, value.to_f64())? - 30.0) / 10.0),
            _ => return Err(unknown(kind, unit)),
        };
        if value.is_negative() && matches!(unit, "W" | "mW") {
            return Err(UnitError::OutOfRange {
                kind,
                text: text.to_owned(),
                limit: "a power in W or mW cannot be negative (use dBm or dBW for small powers)"
                    .to_owned(),
            });
        }
        Ok(Self {
            watts: finite(kind, text, watts)?,
        })
    }
}

impl fmt::Display for Power {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} W", self.watts)
    }
}

text_quantity_impls!(Power, Some(unit_pattern(POWER.units)));

// ---------------------------------------------------------------- Gain

static GAIN: QuantityKind = QuantityKind {
    name: "gain",
    units: &["dB", "dBi"],
    example: "3 dBi",
};

/// A signed gain in decibels. Units: dB, dBi (both stored as dB).
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub struct Gain {
    db: f64,
}

impl Gain {
    /// A gain of `db` decibels. `None` unless finite.
    pub fn from_db(db: f64) -> Option<Self> {
        db.is_finite().then_some(Self { db })
    }

    /// The gain in dB.
    pub fn db(self) -> f64 {
        self.db
    }

    /// The linear power ratio, 10^(dB/10).
    pub fn power_ratio(self) -> f64 {
        libm::exp10(self.db / 10.0)
    }
}

impl TextQuantity for Gain {
    const KIND: &'static QuantityKind = &GAIN;

    fn parse_text(text: &str) -> Result<Self, UnitError> {
        let (value, unit) = number_and_unit(Self::KIND, text)?;
        match unit {
            "dB" | "dBi" => Ok(Self {
                db: finite(Self::KIND, text, value.to_f64())?,
            }),
            _ => Err(unknown(Self::KIND, unit)),
        }
    }
}

impl fmt::Display for Gain {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} dB", self.db)
    }
}

text_quantity_impls!(Gain, Some(unit_pattern(GAIN.units)));

// ---------------------------------------------------------------- Distance

static DISTANCE: QuantityKind = QuantityKind {
    name: "distance",
    units: &["m", "km", "ft", "nmi"],
    example: "20 nmi",
};

/// A signed distance in metres. Units: m, km, ft (0.3048 m), nmi (1852 m).
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub struct Distance {
    meters: f64,
}

impl Distance {
    /// A distance of `meters`. `None` unless finite.
    pub fn from_meters(meters: f64) -> Option<Self> {
        meters.is_finite().then_some(Self { meters })
    }

    /// The distance in metres.
    pub fn meters(self) -> f64 {
        self.meters
    }
}

/// Metres from a decimal in `unit`, if it is a length unit.
pub(crate) fn length_meters(
    kind: &'static QuantityKind,
    text: &str,
    value: Decimal,
    unit: &str,
) -> Option<Result<f64, UnitError>> {
    Some(match unit {
        "m" => exact_f64(kind, text, value, 1, 0),
        "km" => exact_f64(kind, text, value, 1, 3),
        "ft" => exact_f64(kind, text, value, 3048, -4),
        "nmi" => exact_f64(kind, text, value, 1852, 0),
        _ => return None,
    })
}

impl TextQuantity for Distance {
    const KIND: &'static QuantityKind = &DISTANCE;

    fn parse_text(text: &str) -> Result<Self, UnitError> {
        let (value, unit) = number_and_unit(Self::KIND, text)?;
        let meters = length_meters(Self::KIND, text, value, unit)
            .ok_or_else(|| unknown(Self::KIND, unit))??;
        Ok(Self { meters })
    }
}

impl fmt::Display for Distance {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} m", self.meters)
    }
}

text_quantity_impls!(Distance, Some(unit_pattern(DISTANCE.units)));

// ---------------------------------------------------------------- Speed

static SPEED: QuantityKind = QuantityKind {
    name: "speed",
    units: &["m/s", "km/h", "kt", "ft/min"],
    example: "250 kt",
};

/// A signed speed in metres per second. Units: m/s, km/h, kt (1852/3600 m/s), ft/min
/// (0.3048/60 m/s, for vertical rates).
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub struct Speed {
    meters_per_second: f64,
}

impl Speed {
    /// A speed of `meters_per_second`. `None` unless finite.
    pub fn from_meters_per_second(meters_per_second: f64) -> Option<Self> {
        meters_per_second
            .is_finite()
            .then_some(Self { meters_per_second })
    }

    /// The speed in metres per second.
    pub fn meters_per_second(self) -> f64 {
        self.meters_per_second
    }
}

impl TextQuantity for Speed {
    const KIND: &'static QuantityKind = &SPEED;

    fn parse_text(text: &str) -> Result<Self, UnitError> {
        let kind = Self::KIND;
        let (value, unit) = number_and_unit(kind, text)?;
        // Exact numerator, then one division by an exactly representable integer.
        let meters_per_second = match unit {
            "m/s" => exact_f64(kind, text, value, 1, 0)?,
            "km/h" => exact_f64(kind, text, value, 1000, 0)? / 3600.0,
            "kt" => exact_f64(kind, text, value, 1852, 0)? / 3600.0,
            "ft/min" => exact_f64(kind, text, value, 3048, -4)? / 60.0,
            _ => return Err(unknown(kind, unit)),
        };
        Ok(Self { meters_per_second })
    }
}

impl fmt::Display for Speed {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} m/s", self.meters_per_second)
    }
}

text_quantity_impls!(Speed, Some(unit_pattern(SPEED.units)));

// ---------------------------------------------------------------- Temperature

static TEMPERATURE: QuantityKind = QuantityKind {
    name: "temperature",
    units: &["K", "degC", "°C"],
    example: "12 degC",
};

/// An absolute temperature in kelvin. Accepts K, degC and °C.
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub struct Temperature {
    kelvin: f64,
}

impl Temperature {
    /// Construct a finite temperature at or above absolute zero.
    pub fn from_kelvin(kelvin: f64) -> Option<Self> {
        (kelvin.is_finite() && kelvin >= 0.).then_some(Self { kelvin })
    }

    /// The temperature in kelvin.
    pub fn kelvin(self) -> f64 {
        self.kelvin
    }
}

impl TextQuantity for Temperature {
    const KIND: &'static QuantityKind = &TEMPERATURE;

    fn parse_text(text: &str) -> Result<Self, UnitError> {
        let kind = Self::KIND;
        let (value, unit) = number_and_unit(kind, text)?;
        let below_zero = || UnitError::OutOfRange {
            kind,
            text: text.to_owned(),
            limit: "temperature must be at least 0 K (−273.15 °C)".to_owned(),
        };
        let v = finite(kind, text, value.to_f64())?;
        let kelvin = match unit {
            "K" if value.is_negative() => return Err(below_zero()),
            "K" => v,
            "degC" | "°C" if value.is_negative() => {
                // Subtract in exact hundredths when close to absolute zero, so
                // decimal inputs just below the limit cannot round up to it.
                let (magnitude, _) = number_and_unit(kind, &text.trim_start()[1..])?;
                match magnitude.ratio(2) {
                    Some((n, d)) if d <= u128::MAX / 27315 => {
                        let diff = (27315 * d).checked_sub(n).ok_or_else(below_zero)?;
                        diff as f64 / d as f64 / 100.
                    }
                    _ => v + 273.15,
                }
            }
            "degC" | "°C" => v + 273.15,
            _ => return Err(unknown(kind, unit)),
        };
        Self::from_kelvin(kelvin).ok_or_else(below_zero)
    }
}

impl fmt::Display for Temperature {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} K", self.kelvin)
    }
}

text_quantity_impls!(Temperature, Some(unit_pattern(TEMPERATURE.units)));

// ---------------------------------------------------------------- Pressure

static PRESSURE: QuantityKind = QuantityKind {
    name: "pressure",
    units: &["Pa", "hPa", "mbar", "inHg"],
    example: "1013.25 hPa",
};

/// A signed pressure (or pressure difference) in pascals. Units: Pa, hPa, mbar
/// (= hPa), inHg (conventional, 3386.389 Pa).
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub struct Pressure {
    pascals: f64,
}

impl Pressure {
    /// A pressure of `pascals`. `None` unless finite.
    pub fn from_pascals(pascals: f64) -> Option<Self> {
        pascals.is_finite().then_some(Self { pascals })
    }

    /// The pressure in pascals.
    pub fn pascals(self) -> f64 {
        self.pascals
    }
}

impl TextQuantity for Pressure {
    const KIND: &'static QuantityKind = &PRESSURE;

    fn parse_text(text: &str) -> Result<Self, UnitError> {
        let (value, unit) = number_and_unit(Self::KIND, text)?;
        let pascals = match unit {
            "Pa" => exact_f64(Self::KIND, text, value, 1, 0),
            "hPa" | "mbar" => exact_f64(Self::KIND, text, value, 1, 2),
            "inHg" => exact_f64(Self::KIND, text, value, 3_386_389, -3),
            _ => return Err(unknown(Self::KIND, unit)),
        }?;
        Ok(Self { pascals })
    }
}

impl fmt::Display for Pressure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} Pa", self.pascals)
    }
}

text_quantity_impls!(Pressure, Some(unit_pattern(PRESSURE.units)));

// ---------------------------------------------------------------- Angular rate

static ANGULAR_RATE: QuantityKind = QuantityKind {
    name: "angular rate",
    units: &["deg/s", "°/s", "rad/s"],
    example: "3 deg/s",
};

/// A signed angular rate in degrees per second. Units: deg/s, °/s, rad/s.
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub struct AngularRate {
    degrees_per_second: f64,
}

impl AngularRate {
    /// A rate of `degrees_per_second`. `None` unless finite.
    pub fn from_degrees_per_second(degrees_per_second: f64) -> Option<Self> {
        degrees_per_second
            .is_finite()
            .then_some(Self { degrees_per_second })
    }

    /// The rate in degrees per second.
    pub fn degrees_per_second(self) -> f64 {
        self.degrees_per_second
    }

    /// The rate in radians per second.
    pub fn radians_per_second(self) -> f64 {
        self.degrees_per_second.to_radians()
    }
}

impl TextQuantity for AngularRate {
    const KIND: &'static QuantityKind = &ANGULAR_RATE;

    fn parse_text(text: &str) -> Result<Self, UnitError> {
        let kind = Self::KIND;
        let (value, unit) = number_and_unit(kind, text)?;
        let degrees_per_second = match unit {
            "deg/s" | "°/s" => exact_f64(kind, text, value, 1, 0)?,
            "rad/s" => finite(kind, text, exact_f64(kind, text, value, 1, 0)?.to_degrees())?,
            _ => return Err(unknown(kind, unit)),
        };
        Ok(Self { degrees_per_second })
    }
}

impl fmt::Display for AngularRate {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} deg/s", self.degrees_per_second)
    }
}

text_quantity_impls!(AngularRate, Some(unit_pattern(ANGULAR_RATE.units)));

// ---------------------------------------------------------------- Acceleration

static ACCELERATION: QuantityKind = QuantityKind {
    name: "acceleration",
    units: &["m/s²", "m/s^2", "g"],
    example: "1.5 m/s²",
};

/// A signed acceleration in m/s². Units: m/s² (also m/s^2), g (standard gravity,
/// 9.806 65 m/s²).
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub struct Acceleration {
    meters_per_second_squared: f64,
}

impl Acceleration {
    /// An acceleration of `meters_per_second_squared`. `None` unless finite.
    pub fn from_meters_per_second_squared(meters_per_second_squared: f64) -> Option<Self> {
        meters_per_second_squared.is_finite().then_some(Self {
            meters_per_second_squared,
        })
    }

    /// The acceleration in m/s².
    pub fn meters_per_second_squared(self) -> f64 {
        self.meters_per_second_squared
    }
}

impl TextQuantity for Acceleration {
    const KIND: &'static QuantityKind = &ACCELERATION;

    fn parse_text(text: &str) -> Result<Self, UnitError> {
        let kind = Self::KIND;
        let (value, unit) = number_and_unit(kind, text)?;
        let meters_per_second_squared = match unit {
            "m/s²" | "m/s^2" => exact_f64(kind, text, value, 1, 0)?,
            "g" => exact_f64(kind, text, value, 980_665, -5)?,
            _ => return Err(unknown(kind, unit)),
        };
        Ok(Self {
            meters_per_second_squared,
        })
    }
}

impl fmt::Display for Acceleration {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} m/s²", self.meters_per_second_squared)
    }
}

text_quantity_impls!(Acceleration, Some(unit_pattern(ACCELERATION.units)));

// ---------------------------------------------------------------- Jerk

static JERK: QuantityKind = QuantityKind {
    name: "jerk",
    units: &["m/s³", "m/s^3"],
    example: "0.5 m/s³",
};

/// A signed jerk (rate of change of acceleration) in m/s³. Units: m/s³ (also m/s^3).
#[derive(Clone, Copy, Debug, PartialEq, PartialOrd)]
pub struct Jerk {
    meters_per_second_cubed: f64,
}

impl Jerk {
    /// A jerk of `meters_per_second_cubed`. `None` unless finite.
    pub fn from_meters_per_second_cubed(meters_per_second_cubed: f64) -> Option<Self> {
        meters_per_second_cubed.is_finite().then_some(Self {
            meters_per_second_cubed,
        })
    }

    /// The jerk in m/s³.
    pub fn meters_per_second_cubed(self) -> f64 {
        self.meters_per_second_cubed
    }
}

impl TextQuantity for Jerk {
    const KIND: &'static QuantityKind = &JERK;

    fn parse_text(text: &str) -> Result<Self, UnitError> {
        let kind = Self::KIND;
        let (value, unit) = number_and_unit(kind, text)?;
        let meters_per_second_cubed = match unit {
            "m/s³" | "m/s^3" => exact_f64(kind, text, value, 1, 0)?,
            _ => return Err(unknown(kind, unit)),
        };
        Ok(Self {
            meters_per_second_cubed,
        })
    }
}

impl fmt::Display for Jerk {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} m/s³", self.meters_per_second_cubed)
    }
}

text_quantity_impls!(Jerk, Some(unit_pattern(JERK.units)));

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn power_units() {
        let w = |s: &str| s.parse::<Power>().map(Power::watts);
        assert_eq!(w("2.5 W"), Ok(2.5));
        assert_eq!(w("0.1 mW"), Ok(0.0001));
        assert_eq!(w("0 dBW"), Ok(1.0));
        assert_eq!(w("30 dBm"), Ok(1.0));
        assert_eq!(w("20 dBW"), Ok(100.0));
        assert!((w("-3 dBm").unwrap() - 5.011_872_336_272_722e-4).abs() < 1e-18);
        assert!(matches!(w("-1 W"), Err(UnitError::OutOfRange { .. })));
        assert!(matches!(w("1e400 W"), Err(UnitError::OutOfRange { .. })));
        assert!(matches!(w("1e400 dBm"), Err(UnitError::OutOfRange { .. })));
        assert!(matches!(w("10 dbm"), Err(UnitError::UnknownUnit { .. })));
        let p: Power = "36 dBm".parse().unwrap();
        assert!((p.dbm() - 36.0).abs() < 1e-12);
    }

    #[test]
    fn gain_distance_speed_units() {
        assert_eq!("-3 dBi".parse::<Gain>().unwrap().db(), -3.0);
        assert_eq!("10 dB".parse::<Gain>().unwrap().power_ratio(), 10.0);
        let m = |s: &str| s.parse::<Distance>().map(Distance::meters);
        assert_eq!(m("1 ft"), Ok(0.3048));
        assert_eq!(m("35000 ft"), Ok(10_668.0));
        assert_eq!(m("2.5 km"), Ok(2500.0));
        assert_eq!(m("20 nmi"), Ok(37_040.0));
        // Found by review: a 38-digit mantissa times 3048 no longer overflows.
        let long = m("1.2345678901234567890123456789012345678 ft").unwrap();
        assert!((long - 1.234_567_890_123_456_7 * 0.3048).abs() < 1e-15);
        assert!(matches!(m("3 yd"), Err(UnitError::UnknownUnit { .. })));
        let v = |s: &str| s.parse::<Speed>().map(Speed::meters_per_second);
        assert_eq!(v("250 kt"), Ok(463_000.0 / 3600.0));
        assert_eq!(v("36 km/h"), Ok(10.0));
        assert_eq!(v("-5 m/s"), Ok(-5.0));
        assert!(matches!(v("250 knots"), Err(UnitError::UnknownUnit { .. })));
        assert_eq!(v("1500 ft/min"), Ok(457.2 / 60.0));
        assert_eq!(v("-600 ft/min"), Ok(-3.048));
    }

    #[test]
    fn rate_acceleration_jerk_units() {
        let r = |s: &str| {
            s.parse::<AngularRate>()
                .map(AngularRate::degrees_per_second)
        };
        assert_eq!(r("3 deg/s"), Ok(3.0));
        assert_eq!(r("-1.5 °/s"), Ok(-1.5));
        assert!((r("1 rad/s").unwrap() - 57.295_779_513_082_32).abs() < 1e-12);
        assert!(matches!(r("3 deg"), Err(UnitError::UnknownUnit { .. })));
        let a = |s: &str| {
            s.parse::<Acceleration>()
                .map(Acceleration::meters_per_second_squared)
        };
        assert_eq!(a("1.5 m/s²"), Ok(1.5));
        assert_eq!(a("2 m/s^2"), Ok(2.0));
        assert_eq!(a("1 g"), Ok(9.806_65));
        assert_eq!(a("0.1 g"), Ok(0.980_665));
        let j = |s: &str| s.parse::<Jerk>().map(Jerk::meters_per_second_cubed);
        assert_eq!(j("0.5 m/s³"), Ok(0.5));
        assert_eq!(j("0.25 m/s^3"), Ok(0.25));
        assert!(matches!(j("1 m/s²"), Err(UnitError::UnknownUnit { .. })));
        // Display parses back.
        let x: AngularRate = "0.1 rad/s".parse().unwrap();
        assert_eq!(x.to_string().parse::<AngularRate>(), Ok(x));
        let y: Acceleration = "0.3 g".parse().unwrap();
        assert_eq!(y.to_string().parse::<Acceleration>(), Ok(y));
        let z: Jerk = "0.7 m/s³".parse().unwrap();
        assert_eq!(z.to_string().parse::<Jerk>(), Ok(z));
    }

    #[test]
    fn temperature_units() {
        let t = |s: &str| s.parse::<Temperature>().map(Temperature::kelvin);
        assert_eq!(t("12 degC"), Ok(285.15));
        assert_eq!(t("-273.15°C"), Ok(0.));
        assert_eq!(t("0 K"), Ok(0.));
        assert_eq!(
            "-40 °C".parse::<Temperature>().unwrap().to_string(),
            "233.15 K"
        );
        for bad in [
            "-0.1 K",
            "-1e-999 K",
            "-273.150000000000001 degC",
            "1e500 K",
            "20 C",
            "20",
        ] {
            assert!(t(bad).is_err(), "{bad}");
        }
        assert!(Temperature::from_kelvin(f64::NAN).is_none());
    }

    #[test]
    fn pressure_units() {
        let p = |s: &str| s.parse::<Pressure>().map(Pressure::pascals);
        assert_eq!(p("1013.25 hPa"), Ok(101_325.0));
        assert_eq!(p("-3.5 mbar"), Ok(-350.0));
        assert_eq!(p("+12 Pa"), Ok(12.0));
        assert_eq!(p("29.92 inHg"), Ok(101_320.758_88));
        assert_eq!(p("1 inHg"), Ok(3386.389));
        assert!(matches!(p("10 hpa"), Err(UnitError::UnknownUnit { .. })));
        assert!(matches!(p("1e400 Pa"), Err(UnitError::OutOfRange { .. })));
        assert_eq!("2 hPa".parse::<Pressure>().unwrap().to_string(), "200 Pa");
    }
}
