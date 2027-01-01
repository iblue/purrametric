//! Expressions of variables, the way a user enters a number of a part: `10`, `2 in`, `=m2*(zp2+zg2)/2`.
//!
//! An expression is a way of entering a number, not a kind of number: every number of a part keeps its value, and a
//! driven number also keeps the expression whose value it holds. This crate knows the language and nothing of the
//! part:
//!
//! - [`Expression`]: the text of an expression parsed into a program, its variables, its rename and its evaluation to
//!   a [`Value`] of a [`Quantity`] (plain, a length in mm, an angle in degrees).
//! - [`NumberKind`]: what a number of a feature or a sketch dimension accepts and how it stores it, the one conversion
//!   from an evaluated value to the stored [`Number`] (millimetres, radians, a share, a count).
//! - [`VariableTable`]: the named expressions of a part and their evaluation to [`VariableValues`], with every error of
//!   a row ([`VariableError`]).
//!
//! The language:
//!
//! ```text
//! input     = [ "=" ] sum
//! sum       = product { ( "+" | "-" ) product }
//! product   = power { ( "*" | "/" ) power }
//! power     = primary [ "^" power ]                 right-associative: 2^3^2 = 2^9
//! primary   = "(" sum ")"
//!           | "-" power | "+" power                 a sign binds looser than ^: -2^2 = -4, 2^-2 = 0.25
//!           | function "(" sum ")"                  sin(30)^2 = (sin 30)^2
//!           | "pi"
//!           | variable
//!           | number [ unit ]
//! number    = ( digits [ point [ digits ] ] | point digits ) [ exponent ]
//! point     = "." | ","                             a comma is a decimal point
//! exponent  = ( "e" | "E" ) [ "+" | "-" ] digits    only if digits follow
//! unit      = "mm" | "cm" | "m" | "in" | "deg" | "°"
//! function  = "sqrt" | "sin" | "cos" | "tan" | "abs"
//! variable  = ( letter | "_" ) { letter | digit | "_" }
//! ```
//!
//! Whitespace may stand between any two tokens. Units, functions and `pi` ignore case and are reserved; variable names
//! are ASCII and case-sensitive. A plain length is a millimetre, a plain angle a degree.

mod error;
mod expression;
mod kind;
mod parse;
mod quantity;
mod table;
#[cfg(test)]
mod tests;

pub use error::{ExpressionError, Operation};
pub use expression::Expression;
pub use kind::{Number, NumberKind};
pub use parse::{MILLIMETRES_PER_CENTIMETRE, MILLIMETRES_PER_INCH, MILLIMETRES_PER_METRE};
pub use quantity::{Quantity, Value};
pub use table::{Variable, VariableError, VariableTable, VariableValues, is_reserved, is_variable_name};

/// How deep parentheses, signs and function calls nest at most in an expression. Far beyond any expression a person
/// writes; it bounds the depth of the recursive parse, and so the stack it takes. Deeper nesting is a syntax error at
/// the place where the limit is reached.
pub const MAX_NESTING: usize = 256;
