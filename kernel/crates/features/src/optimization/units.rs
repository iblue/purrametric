//! Dimensional checks and conversions of the user's loads and limits to N, mm, kg and MPa.

use pm_expression::{MILLIMETRES_PER_CENTIMETRE, MILLIMETRES_PER_INCH, MILLIMETRES_PER_METRE};
use pm_optimization::{Failure, Limit};

/// Unit of a stored measurement. The study checks the dimension at resolution.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Unit {
    /// N.
    Newton,
    /// kN.
    Kilonewton,
    /// lbf.
    PoundForce,
    /// Pa.
    Pascal,
    /// kPa.
    Kilopascal,
    /// MPa, equivalent to N/mm².
    Megapascal,
    /// bar.
    Bar,
    /// lbf/in².
    Psi,
    /// Thousands of lbf/in².
    Ksi,
    /// N m.
    NewtonMetre,
    /// N mm.
    NewtonMillimetre,
    /// lbf ft.
    PoundFoot,
    /// lbf in.
    PoundInch,
    /// kg.
    Kilogram,
    /// g.
    Gram,
    /// lb.
    Pound,
    /// oz.
    Ounce,
    /// mm.
    Millimetre,
    /// cm.
    Centimetre,
    /// m.
    Metre,
    /// in.
    Inch,
    /// Hundredths of the corresponding reference value.
    Percent,
}

/// A magnitude as entered. Its sign specifies the sense of a load.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Measure {
    /// Displayed number.
    pub value: f64,
    /// Unit associated with the number in the model.
    pub unit: Unit,
}

/// One maximum. All maxima in a feature apply to the same design and load case.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Maximum {
    /// Mass or percent of source mass.
    Mass(Measure),
    /// Equivalent stress or percent of ultimate tensile strength.
    Stress(Measure),
    /// Displacement magnitude.
    Displacement(Measure),
}

/// SI prefix kilo.
const KILO: f64 = 1000.0;
/// Fraction of the reference value corresponding to one percent.
const PERCENT: f64 = 0.01;
/// Mass of one international avoirdupois pound in kilograms.
const POUND: f64 = 0.453_592_37;
/// By definition one avoirdupois pound has this many ounces.
const OUNCES_PER_POUND: f64 = 16.0;
/// Standard gravity in m/s², used to define pound-force.
const STANDARD_GRAVITY: f64 = 9.806_65;
/// Force of one lbf in newtons.
const LBF: f64 = POUND * STANDARD_GRAVITY;
/// One foot expressed in inches.
const INCHES_PER_FOOT: f64 = 12.0;
/// Pressure of one lbf per square inch in N/mm².
const PSI: f64 = LBF / (MILLIMETRES_PER_INCH * MILLIMETRES_PER_INCH);
/// One bar is one hundred kilopascals.
const BAR: f64 = 100.0 / KILO;

/// Dimensions accepted at a given position in a study.
#[derive(Clone, Copy, Eq, PartialEq)]
pub(super) enum Dimension {
    Force,
    Pressure,
    Torque,
    Mass,
    Length,
    Fraction,
}

impl Unit {
    /// The physical dimension and scale of one unit in the structural model.
    fn scale(self) -> (Dimension, f64) {
        use Dimension::{Force, Fraction, Length, Mass, Pressure, Torque};
        match self {
            Self::Newton => (Force, 1.0),
            Self::Kilonewton => (Force, KILO),
            Self::PoundForce => (Force, LBF),
            Self::Pascal => (Pressure, 1.0 / (KILO * KILO)),
            Self::Kilopascal => (Pressure, 1.0 / KILO),
            Self::Megapascal => (Pressure, 1.0),
            Self::Bar => (Pressure, BAR),
            Self::Psi => (Pressure, PSI),
            Self::Ksi => (Pressure, KILO * PSI),
            Self::NewtonMetre => (Torque, MILLIMETRES_PER_METRE),
            Self::NewtonMillimetre => (Torque, 1.0),
            Self::PoundFoot => (Torque, LBF * INCHES_PER_FOOT * MILLIMETRES_PER_INCH),
            Self::PoundInch => (Torque, LBF * MILLIMETRES_PER_INCH),
            Self::Kilogram => (Mass, 1.0),
            Self::Gram => (Mass, 1.0 / KILO),
            Self::Pound => (Mass, POUND),
            Self::Ounce => (Mass, POUND / OUNCES_PER_POUND),
            Self::Millimetre => (Length, 1.0),
            Self::Centimetre => (Length, MILLIMETRES_PER_CENTIMETRE),
            Self::Metre => (Length, MILLIMETRES_PER_METRE),
            Self::Inch => (Length, MILLIMETRES_PER_INCH),
            Self::Percent => (Fraction, PERCENT),
        }
    }
}

impl Measure {
    /// The signed value in the solver's units. Reject a dimension mismatch or overflow.
    pub(super) fn read(self, expected: Dimension) -> Result<f64, Failure> {
        let (dimension, factor) = self.unit.scale();
        let value = self.value * factor;
        if dimension != expected || !value.is_finite() {
            return Err(Failure::Quantity);
        }
        Ok(value)
    }
}

impl Maximum {
    /// The bound in solver units. Only mass and strength have a reference for percentages.
    pub(super) fn limit(self) -> Result<Limit, Failure> {
        Ok(match self {
            Self::Mass(x) if x.unit == Unit::Percent => Limit::MassFraction(x.read(Dimension::Fraction)?),
            Self::Stress(x) if x.unit == Unit::Percent => Limit::StrengthFraction(x.read(Dimension::Fraction)?),
            Self::Mass(x) => Limit::Mass(x.read(Dimension::Mass)?),
            Self::Stress(x) => Limit::Stress(x.read(Dimension::Pressure)?),
            Self::Displacement(x) => Limit::Displacement(x.read(Dimension::Length)?),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use Dimension::*;
    use Unit::*;

    #[test]
    fn factors_and_incompatible_dimensions() {
        for (unit, dimension, expected) in [
            (Newton, Force, 1.0),
            (Kilonewton, Force, 1000.0),
            (PoundForce, Force, 4.4482216152605),
            (Pascal, Pressure, 1e-6),
            (Kilopascal, Pressure, 1e-3),
            (Megapascal, Pressure, 1.0),
            (Bar, Pressure, 0.1),
            (Psi, Pressure, 0.006894757293168),
            (Ksi, Pressure, 6.894757293168),
            (NewtonMetre, Torque, 1000.0),
            (NewtonMillimetre, Torque, 1.0),
            (PoundFoot, Torque, 1355.8179483314),
            (PoundInch, Torque, 112.9848290276),
            (Kilogram, Mass, 1.0),
            (Gram, Mass, 1e-3),
            (Pound, Mass, 0.45359237),
            (Ounce, Mass, 0.028349523125),
            (Millimetre, Length, 1.0),
            (Centimetre, Length, 10.0),
            (Metre, Length, 1000.0),
            (Inch, Length, 25.4),
            (Percent, Fraction, 0.01),
        ] {
            let input = Measure { value: -1.0, unit };
            assert!((input.read(dimension).unwrap() + expected).abs() < 1e-10);
            assert_eq!(input.read(Length).is_ok(), dimension == Length);
        }
        assert_eq!(
            Measure {
                unit: Kilonewton,
                value: f64::MAX
            }
            .read(Force),
            Err(Failure::Quantity)
        );
        let half = Measure {
            unit: Percent,
            value: 50.0,
        };
        assert_eq!(Maximum::Mass(half).limit(), Ok(Limit::MassFraction(0.5)));
        assert_eq!(Maximum::Stress(half).limit(), Ok(Limit::StrengthFraction(0.5)));
        assert_eq!(Maximum::Displacement(half).limit(), Err(Failure::Quantity));
    }
}
