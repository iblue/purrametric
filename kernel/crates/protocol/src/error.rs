//! Errors on the wire.
//!
//! The kernel's errors are enums with data. On the wire, each is an [`ErrorView`]: a code that names the variant and
//! the data it carries. The UI chooses the text by the code and marks the objects and the position. One generic form
//! for all errors keeps the wire format stable while the kernel's error enums grow.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::feature::FeatureParameter;
use crate::name::NameId;
use crate::subd::SubdErrorView;

/// An error of the kernel as data.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ErrorView {
    /// The path of the variant, outer to inner, joined by dots, e.g. `"Parameter.LengthNotPositive"` or
    /// `"Operation.Profile.GapAtCorner"`. The UI's translations are keyed by it. The first segment is the error enum
    /// of the layer that failed as the feature reports it (`Parameter`, `Reference`, `Operation`, `Sketch`, `Check`);
    /// a bug is `Internal.<BugKind>`. A sketch error outside a feature, in [`RequestError::Sketch`], is
    /// `Sketch.<SketchError>` as well.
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
        /// The code of what is missing, e.g. `"Sketch.Constraint"`.
        code: String,
    },
    /// The request is not allowed in the session's current state, e.g. editing a sketch while none is open.
    WrongState {
        /// The code of the state the request needs, e.g. `"SketchOpen"`.
        code: String,
    },
    /// The handshake ([`crate::RequestBody::Hello`]) names another protocol version than the kernel's: the kernel
    /// does not talk to that UI, since either side could misread the other.
    ProtocolVersion {
        /// The kernel's [`crate::PROTOCOL_VERSION`].
        kernel: u32,
    },
    /// A change of the model was refused for a reason of the model, e.g. a feature that cannot move before one it
    /// depends on (`Reorder.DependsOn`), an object chosen for a reference that cannot be found again reliably
    /// (`Reference.<variant>`) or an object chosen for a sketch that does not fit it (`Parameter.<variant>`). The
    /// session is unchanged.
    Refused {
        /// Why, with the objects involved.
        error: ErrorView,
    },
    /// A sketch operation failed; the sketch is unchanged.
    Sketch {
        /// The sketch's error.
        error: ErrorView,
    },
    /// An expression typed for a number of an edit or for a dimension or a number of instances of the open sketch has
    /// no value of the number: `Expression.<variant>`, with the places in the text as its numbers. The session is
    /// unchanged.
    Expression {
        /// The number of the feature the expression was typed for; none for a number of the sketch.
        number: Option<FeatureParameter>,
        /// Why.
        error: ErrorView,
    },
    /// An operation or a request on the open cage failed: the cage names something it does not have, or the operation
    /// cannot be carried out on it. The cage and the session are unchanged.
    Subd {
        /// Why, with the elements involved.
        error: SubdErrorView,
    },
    /// The session the request names does not exist (any more), e.g. because the native kernel restarted. The UI
    /// starts a new session and restores its part.
    SessionLost,
    /// The request was stopped from outside before it ended: the user cancelled it, and the kernel stopped at its next
    /// check. The session's state is unchanged, as if the request had never been sent.
    Stopped,
    /// A bug in the kernel stopped the request. The session's state is unchanged.
    Internal {
        /// The bug, as data.
        error: ErrorView,
    },
}
