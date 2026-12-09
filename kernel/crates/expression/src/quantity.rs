//! The quantities of the values of expressions and how the operations combine them.

use crate::error::ExpressionError;

/// What a value of an expression measures. A number without a unit is plain; `mm`, `cm`, `m` and `in` make a length,
/// `deg` and `°` an angle. A plain operand takes the quantity of the other operand.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quantity {
    /// No unit: a factor, a count, or a length in mm or an angle in degrees where the number takes one.
    Plain,
    /// A length, its value in millimetres.
    Length,
    /// An angle, its value in degrees.
    Angle,
}

impl Quantity {
    /// The quantity of a sum or a difference of `self` and `other`: the same quantity, or one of them plain.
    ///
    /// # Parameters
    /// - `other`: the quantity of the second operand.
    /// - `at`: the place of the operator in the text as entered, in characters.
    ///
    /// # Returns
    /// The quantity of the result.
    ///
    /// # Errors
    /// [`ExpressionError::Quantities`] at `at` for a length and an angle.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{ExpressionError, Quantity};
    ///
    /// assert_eq!(Quantity::Length.sum(Quantity::Plain, 3), Ok(Quantity::Length));
    /// assert_eq!(Quantity::Length.sum(Quantity::Angle, 3), Err(ExpressionError::Quantities { at: 3 }));
    /// ```
    pub fn sum(self, other: Quantity, at: usize) -> Result<Quantity, ExpressionError> {
        match (self, other) {
            (a, Quantity::Plain) => Ok(a),
            (Quantity::Plain, b) => Ok(b),
            (a, b) if a == b => Ok(a),
            _ => Err(ExpressionError::Quantities { at }),
        }
    }

    /// The quantity of a product of `self` and `other`: at most one of them is not plain, and the product has its
    /// quantity. An area or the square of an angle is no quantity of the language.
    ///
    /// # Parameters
    /// - `other`: the quantity of the second factor.
    /// - `at`: the place of the operator in the text as entered, in characters.
    ///
    /// # Returns
    /// The quantity of the result.
    ///
    /// # Errors
    /// [`ExpressionError::Quantities`] at `at` if neither factor is plain.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{ExpressionError, Quantity};
    ///
    /// assert_eq!(Quantity::Plain.product(Quantity::Angle, 1), Ok(Quantity::Angle));
    /// assert_eq!(Quantity::Length.product(Quantity::Length, 1), Err(ExpressionError::Quantities { at: 1 }));
    /// ```
    pub fn product(self, other: Quantity, at: usize) -> Result<Quantity, ExpressionError> {
        match (self, other) {
            (a, Quantity::Plain) => Ok(a),
            (Quantity::Plain, b) => Ok(b),
            _ => Err(ExpressionError::Quantities { at }),
        }
    }

    /// The quantity of a quotient of `self` by `other`: the quantity of `self` for a plain divisor, plain for two of
    /// the same quantity (a ratio). The reciprocal of a length or an angle is no quantity of the language.
    ///
    /// # Parameters
    /// - `other`: the quantity of the divisor.
    /// - `at`: the place of the operator in the text as entered, in characters.
    ///
    /// # Returns
    /// The quantity of the result.
    ///
    /// # Errors
    /// [`ExpressionError::Quantities`] at `at` for a divisor that is not plain and not of the quantity of `self`.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{ExpressionError, Quantity};
    ///
    /// assert_eq!(Quantity::Length.quotient(Quantity::Length, 2), Ok(Quantity::Plain));
    /// assert_eq!(Quantity::Plain.quotient(Quantity::Length, 2), Err(ExpressionError::Quantities { at: 2 }));
    /// ```
    pub fn quotient(self, other: Quantity, at: usize) -> Result<Quantity, ExpressionError> {
        match (self, other) {
            (a, Quantity::Plain) => Ok(a),
            (a, b) if a == b => Ok(Quantity::Plain),
            _ => Err(ExpressionError::Quantities { at }),
        }
    }

    /// Checks that a value of this quantity is plain, as a power, a root and the operand of a power need it.
    ///
    /// # Parameters
    /// - `at`: the place of the operator or the function in the text as entered, in characters.
    ///
    /// # Errors
    /// [`ExpressionError::Quantities`] at `at` for a length or an angle.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{ExpressionError, Quantity};
    ///
    /// assert_eq!(Quantity::Plain.plain(0), Ok(()));
    /// assert_eq!(Quantity::Length.plain(0), Err(ExpressionError::Quantities { at: 0 }));
    /// ```
    pub fn plain(self, at: usize) -> Result<(), ExpressionError> {
        match self {
            Quantity::Plain => Ok(()),
            Quantity::Length | Quantity::Angle => Err(ExpressionError::Quantities { at }),
        }
    }

    /// Checks that a value of this quantity is an angle, as the trigonometric functions take it: plain (taken as
    /// degrees) or an angle.
    ///
    /// # Parameters
    /// - `at`: the place of the function in the text as entered, in characters.
    ///
    /// # Errors
    /// [`ExpressionError::Quantities`] at `at` for a length.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{ExpressionError, Quantity};
    ///
    /// assert_eq!(Quantity::Angle.angle(0), Ok(()));
    /// assert_eq!(Quantity::Length.angle(0), Err(ExpressionError::Quantities { at: 0 }));
    /// ```
    pub fn angle(self, at: usize) -> Result<(), ExpressionError> {
        match self {
            Quantity::Plain | Quantity::Angle => Ok(()),
            Quantity::Length => Err(ExpressionError::Quantities { at }),
        }
    }
}

/// The value of an expression: a finite number and its quantity, a length in millimetres and an angle in degrees.
///
/// Invariant: `value` is finite. Established by the evaluation ([`crate::Expression::evaluate`]), which fails with
/// [`ExpressionError::NoValue`] where a result is not.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Value {
    /// The number, in millimetres for a length and in degrees for an angle.
    pub value: f64,
    /// What it measures.
    pub quantity: Quantity,
}

impl Value {
    /// A plain value.
    ///
    /// # Parameters
    /// - `value`: the number, finite.
    ///
    /// # Returns
    /// The value without a quantity.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::{Quantity, Value};
    ///
    /// assert_eq!(Value::plain(2.0), Value { value: 2.0, quantity: Quantity::Plain });
    /// ```
    pub fn plain(value: f64) -> Value {
        Value {
            value,
            quantity: Quantity::Plain,
        }
    }
}
