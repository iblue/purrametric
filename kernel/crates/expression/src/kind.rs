//! The kinds of numbers: what a number of a feature or a sketch dimension accepts and how it stores a value.

use std::cmp::Ordering;

use pm_numerics::{Comparison, compare_exact, compare_with_tolerance, parameter_resolution_at};

use crate::error::ExpressionError;
use crate::quantity::{Quantity, Value};

/// The radians of one degree: an angle is entered in degrees and stored in radians.
const RADIANS_PER_DEGREE: f64 = std::f64::consts::PI / 180.0;

/// The percent of a whole: a share is entered in percent and stored as a fraction of 1.
const PERCENT: f64 = 100.0;

/// The kind of a number: what it accepts and how its value is stored. A property of the number, not of the
/// expression entered into it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NumberKind {
    /// A length: accepts a length, or a plain value as millimetres; stores millimetres.
    Length,
    /// An angle: accepts an angle, or a plain value as degrees; stores radians.
    Angle,
    /// A share: accepts a plain value as percent; stores the share, the value / 100.
    Percent,
    /// A factor or a number of revolutions: accepts a plain value; stores it.
    Plain,
    /// A count: accepts a plain value that is whole within the relative resolution and lies in 0 to 2³² − 1; stores
    /// the whole number.
    Count,
}

/// A stored number: a real value (in millimetres, radians, a share or plain, as its kind says) or a count.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Number {
    /// A real value.
    Real(f64),
    /// A whole number of instances.
    Count(u32),
}

impl NumberKind {
    /// The one conversion from the value of an expression to the stored number of this kind: millimetres for a
    /// length, radians for an angle (the only place where degrees become radians), the share for a percentage, the
    /// whole number for a count. A count is whole if it lies within [`parameter_resolution_at`] of its rounding, the
    /// relative resolution of a number computed in double precision; it is then rounded. A count of 0 is a count;
    /// whether a feature can build with it is the matter of the feature.
    ///
    /// # Parameters
    /// - `value`: the value of an expression.
    ///
    /// # Returns
    /// The stored number: [`Number::Count`] for a count, [`Number::Real`] for every other kind.
    ///
    /// # Errors
    /// - [`ExpressionError::WrongQuantity`] with the quantity of `value` if this kind does not take it: a length for
    ///   an angle, an angle for a length, either for a percentage, a plain number or a count.
    /// - [`ExpressionError::NotACount`] for a count that is not whole or lies outside 0 to 2³² − 1.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{ExpressionError, Number, NumberKind, Quantity, Value};
    ///
    /// // A plain value in an angle is degrees.
    /// let Number::Real(radians) = NumberKind::Angle.accept(Value::plain(180.0))? else { unreachable!() };
    /// assert!((radians - std::f64::consts::PI).abs() < 1e-15);
    /// assert_eq!(NumberKind::Count.accept(Value::plain(3.0)), Ok(Number::Count(3)));
    /// assert_eq!(NumberKind::Count.accept(Value::plain(3.5)), Err(ExpressionError::NotACount { value: 3.5 }));
    /// let length = Value { value: 2.0, quantity: Quantity::Length };
    /// assert_eq!(
    ///     NumberKind::Angle.accept(length),
    ///     Err(ExpressionError::WrongQuantity { found: Quantity::Length })
    /// );
    /// # Ok::<(), ExpressionError>(())
    /// ```
    pub fn accept(self, value: Value) -> Result<Number, ExpressionError> {
        let Value { value, quantity } = value;
        let wrong = Err(ExpressionError::WrongQuantity { found: quantity });
        match (self, quantity) {
            (NumberKind::Length, Quantity::Length | Quantity::Plain) => Ok(Number::Real(value)),
            (NumberKind::Angle, Quantity::Angle | Quantity::Plain) => Ok(Number::Real(value * RADIANS_PER_DEGREE)),
            (NumberKind::Percent, Quantity::Plain) => Ok(Number::Real(value / PERCENT)),
            (NumberKind::Plain, Quantity::Plain) => Ok(Number::Real(value)),
            (NumberKind::Count, Quantity::Plain) => count(value),
            (NumberKind::Length, Quantity::Angle)
            | (NumberKind::Angle, Quantity::Length)
            | (NumberKind::Percent | NumberKind::Plain | NumberKind::Count, Quantity::Length | Quantity::Angle) => {
                wrong
            }
        }
    }

    /// The value a user reads of a stored number of this kind, the inverse of [`NumberKind::accept`] for a plain
    /// entry: millimetres, degrees, percent, the plain value, the count.
    ///
    /// # Parameters
    /// - `number`: a stored number of this kind.
    ///
    /// # Returns
    /// The value in the unit of the kind's entry.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Number, NumberKind};
    ///
    /// assert_eq!(NumberKind::Percent.shown(Number::Real(0.25)), 25.0);
    /// assert_eq!(NumberKind::Count.shown(Number::Count(6)), 6.0);
    /// ```
    pub fn shown(self, number: Number) -> f64 {
        match (self, number) {
            (_, Number::Count(count)) => f64::from(count),
            (NumberKind::Angle, Number::Real(radians)) => radians / RADIANS_PER_DEGREE,
            (NumberKind::Percent, Number::Real(share)) => share * PERCENT,
            (NumberKind::Length | NumberKind::Plain | NumberKind::Count, Number::Real(value)) => value,
        }
    }
}

/// The count `value` is, if it is whole within its relative resolution and lies in 0 to 2³² − 1.
fn count(value: f64) -> Result<Number, ExpressionError> {
    let rounded = value.round();
    let not_a_count = Err(ExpressionError::NotACount { value });
    match compare_with_tolerance(value, rounded, parameter_resolution_at(value)) {
        Comparison::Within => {}
        Comparison::Less | Comparison::Greater => return not_a_count,
    }
    let below = compare_exact(rounded, 0.0, "a whole number against the least count") == Ordering::Less;
    let above =
        compare_exact(rounded, f64::from(u32::MAX), "a whole number against the largest count") == Ordering::Greater;
    if below || above {
        return not_a_count;
    }
    // A whole number from 0 to u32::MAX, checked above; -0 casts to 0.
    Ok(Number::Count(rounded as u32))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn length(value: f64) -> Value {
        Value {
            value,
            quantity: Quantity::Length,
        }
    }

    fn angle(value: f64) -> Value {
        Value {
            value,
            quantity: Quantity::Angle,
        }
    }

    #[test]
    fn a_plain_value_is_a_millimetre_in_a_length_and_a_degree_in_an_angle() {
        assert_eq!(NumberKind::Length.accept(Value::plain(12.5)), Ok(Number::Real(12.5)));
        assert_eq!(NumberKind::Length.accept(length(12.5)), Ok(Number::Real(12.5)));
        let Ok(Number::Real(radians)) = NumberKind::Angle.accept(Value::plain(90.0)) else {
            panic!("an angle");
        };
        assert!((radians - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
        assert_eq!(
            NumberKind::Angle.accept(angle(90.0)),
            NumberKind::Angle.accept(Value::plain(90.0))
        );
    }

    #[test]
    fn a_percentage_is_stored_as_its_share() {
        assert_eq!(NumberKind::Percent.accept(Value::plain(50.0)), Ok(Number::Real(0.5)));
        assert_eq!(NumberKind::Percent.shown(Number::Real(0.5)), 50.0);
        assert_eq!(
            NumberKind::Percent.accept(length(50.0)),
            Err(ExpressionError::WrongQuantity {
                found: Quantity::Length
            })
        );
    }

    #[test]
    fn a_number_refuses_a_quantity_it_does_not_take() {
        let wrong = |found| Err(ExpressionError::WrongQuantity { found });
        assert_eq!(NumberKind::Length.accept(angle(1.0)), wrong(Quantity::Angle));
        assert_eq!(NumberKind::Angle.accept(length(1.0)), wrong(Quantity::Length));
        assert_eq!(NumberKind::Plain.accept(angle(1.0)), wrong(Quantity::Angle));
        assert_eq!(NumberKind::Count.accept(length(1.0)), wrong(Quantity::Length));
        assert_eq!(NumberKind::Plain.accept(Value::plain(1.5)), Ok(Number::Real(1.5)));
    }

    #[test]
    fn a_count_is_whole_within_the_relative_resolution_and_fits_32_bits() {
        assert_eq!(NumberKind::Count.accept(Value::plain(3.0)), Ok(Number::Count(3)));
        assert_eq!(
            NumberKind::Count.accept(Value::plain(3.0 + 1e-15)),
            Ok(Number::Count(3))
        );
        assert_eq!(NumberKind::Count.accept(Value::plain(0.0)), Ok(Number::Count(0)));
        assert_eq!(NumberKind::Count.accept(Value::plain(-0.0)), Ok(Number::Count(0)));
        let refused =
            |value: f64| NumberKind::Count.accept(Value::plain(value)) == Err(ExpressionError::NotACount { value });
        assert!(refused(3.5));
        assert!(refused(3.0 + 1e-9));
        assert!(refused(-1.0));
        assert!(refused(4_294_967_296.0));
        assert_eq!(
            NumberKind::Count.accept(Value::plain(4_294_967_295.0)),
            Ok(Number::Count(u32::MAX))
        );
    }

    #[test]
    fn what_is_shown_is_what_a_plain_entry_gives() {
        for (kind, entered) in [
            (NumberKind::Length, 7.25),
            (NumberKind::Angle, 30.0),
            (NumberKind::Percent, 12.5),
            (NumberKind::Plain, 3.0),
            (NumberKind::Count, 9.0),
        ] {
            let stored = kind.accept(Value::plain(entered)).expect("a value of the kind");
            assert!((kind.shown(stored) - entered).abs() < 1e-12, "{kind:?}");
        }
    }
}
