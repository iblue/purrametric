//! Errors on the wire.
//!
//! The kernel's errors are enums with data. On the wire, each is an [`ErrorView`]: a code that names the variant and
//! the data it carries. The UI chooses the text by the code and marks the objects and the position. One generic form
//! for all errors keeps the wire format stable while the kernel's error enums grow.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::name::NameId;

/// An error of the kernel as data.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ErrorView {
    /// The path of the variant, outer to inner, joined by dots, e.g. `"Parameter.LengthNotPositive"` or
    /// `"Operation.Profile.GapAtCorner"`. The UI's translations are keyed by it.
    pub code: String,
    /// The objects involved, in the order of the variant's fields.
    pub objects: Vec<NameId>,
    /// The numbers the variant carries (indices, lengths, angles), in the order of its fields.
    pub numbers: Vec<f64>,
    /// Where in space the error occurred, if it has a place.
    pub position: Option<[f64; 3]>,
}

/// Why a request failed as a whole, as opposed to a feature that fails inside a regeneration (which is part of a
/// successful reply).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum RequestError {
    /// The request could not be decoded or names something that does not exist in the session.
    BadRequest {
        /// What was wrong, for the request log of developers (never shown to the user).
        detail: String,
    },
    /// The request is valid, but the kernel does not implement it yet, e.g. a feature kind without an implementation.
    Unsupported {
        /// The code of what is missing, e.g. `"Feature.Fillet"`.
        code: String,
    },
    /// The request is not allowed in the session's current state, e.g. editing a sketch while none is open.
    WrongState {
        /// The code of the state the request needs, e.g. `"SketchOpen"`.
        code: String,
    },
    /// A sketch operation failed; the sketch is unchanged.
    Sketch {
        /// The sketch's error.
        error: ErrorView,
    },
    /// A bug in the kernel stopped the request. The session's state is unchanged.
    Internal {
        /// The bug, as data.
        error: ErrorView,
    },
}
