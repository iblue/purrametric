//! The variables of a part and the expressions of its numbers on the wire.
//!
//! A part has a table of variables, each a name and an expression. A number of a feature or a dimension of a sketch
//! can follow an expression of them: the UI sends the text the user typed, the kernel evaluates it, keeps it where it
//! names a variable, and reports what it kept. Texts go over the wire as the user typed them; the kernel parses them
//! and answers with values or with errors as codes ([`ErrorView`]) whose numbers place them in the text.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::error::ErrorView;
use crate::feature::FeatureParameter;

/// A variable of a part as the user enters it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct VariableView {
    /// Its name, e.g. `m2`.
    pub name: String,
    /// Its expression as entered, e.g. `1.25` or `m2*(zp2+zg2)/2`.
    pub expression: String,
}

/// A variable of the part with its value, as the equations dialog shows it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct VariableValueView {
    /// Its name.
    pub name: String,
    /// Its expression, without a leading `=`.
    pub expression: String,
    /// Its value: in millimetres for a length, in degrees for an angle, as it is for a plain number.
    pub value: f64,
    /// The quantity of its value.
    pub quantity: QuantityView,
}

/// The quantity of a value of an expression.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum QuantityView {
    /// A number without a unit.
    Plain,
    /// A length, in millimetres.
    Length,
    /// An angle, in degrees.
    Angle,
}

/// What a number of a feature or a field stores, which decides what an expression for it may give and how its value is
/// stored.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum NumberKindView {
    /// A length: a length, or a plain number as millimetres; stored in millimetres.
    Length,
    /// An angle: an angle, or a plain number as degrees; stored in radians.
    Angle,
    /// A share: a plain number as percent; stored as the share, the number / 100.
    Percent,
    /// A plain number, stored as it is.
    Plain,
    /// A count: a whole plain number from 0 to 2³² − 1.
    Count,
}

/// The expression a number of a feature follows, or that the user typed for it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DriverView {
    /// The number.
    pub number: FeatureParameter,
    /// The expression as typed, with or without a leading `=`.
    pub expression: String,
}

/// The value of an expression, or why it has none.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum EvaluationView {
    /// The value: for a number as it is stored (millimetres, radians, a share, a count); for a variable as
    /// [`VariableValueView::value`] gives it, with its quantity.
    Value {
        /// The value.
        value: f64,
        /// The quantity of the value of the expression, before it is stored as a number of a kind.
        quantity: QuantityView,
    },
    /// Why there is none: an error `Expression.<variant>` with the places in the text as its numbers, or for a row of
    /// a table `Variable.<variant>` with the row first.
    Error {
        /// The error.
        error: ErrorView,
    },
}
