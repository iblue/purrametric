//! The failures of an expression: of its text, of its quantities, of its value and of the number it is entered into.

use crate::quantity::Quantity;

/// The operation that has no finite value ([`ExpressionError::NoValue`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    /// A division by zero.
    Divide,
    /// A power without a real value (a negative base and an exponent that is not whole, zero to a negative power) or
    /// beyond the range of `f64`.
    Power,
    /// The square root of a negative number.
    Root,
    /// The tangent at an odd number of quarter turns.
    Tangent,
    /// A literal, a sum, a product or a quotient beyond the range of `f64`.
    Overflow,
}

/// Why an expression gives no number. Every place (`at`, `len`) counts characters of the text as entered, the
/// leading `=` and whitespace included, so that an application marks the error where the user typed it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ExpressionError {
    /// The text is no expression of the language: an unexpected character or token at `at`, the end of the text
    /// where more is needed, or nesting deeper than [`crate::MAX_NESTING`].
    Syntax {
        /// Where the text stops being an expression.
        at: usize,
    },
    /// A name is no variable of the table.
    UnknownName {
        /// Where the name starts.
        at: usize,
        /// Its length in characters.
        len: usize,
    },
    /// An operation gets quantities it does not combine, e.g. `10 mm + 30 deg` or `sqrt(4 mm)`.
    Quantities {
        /// Where the operator or the function stands.
        at: usize,
    },
    /// The result is of a quantity the number does not take, e.g. a length for an angle.
    WrongQuantity {
        /// The quantity of the result.
        found: Quantity,
    },
    /// A result is not a finite number.
    NoValue {
        /// Which operation.
        operation: Operation,
        /// Where its operator, its function or its literal stands.
        at: usize,
    },
    /// A count is not a whole number, or lies outside 0 to 2³² − 1.
    NotACount {
        /// The value.
        value: f64,
    },
}
