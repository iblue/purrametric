//! What the translation of a file of the earlier application reports beside the document it opens.
//!
//! The kernel opens a part or assembly file of the earlier application by translating it feature by feature. A
//! translation that ends before the last feature of the file still opens what it built; the reply that carries the
//! document says where each translation ended, so that the UI tells the user what the document lacks.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::error::ErrorView;

/// How the translation of a file of the earlier application went, in the reply that opens or inserts the file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct TranslationView {
    /// The old features a translation stopped at: at most one for a part file, and for an assembly file one per
    /// embedded part whose translation stopped, in the order the parts were inserted. Empty where every feature of
    /// the file is in the document.
    pub stops: Vec<TranslationStopView>,
    /// What the translation left out without ending, for the request log of developers (never shown to the user).
    pub notes: Vec<String>,
}

/// The old feature the translation of a part stopped at. The document holds what the features before it became; none
/// of the features behind it is translated.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct TranslationStopView {
    /// The label of the embedded part of an assembly the feature belongs to; none for the part of a part file.
    pub part: Option<String>,
    /// The name the user gave the old feature in the earlier application, if the file has one.
    pub label: Option<String>,
    /// Why the translation stopped: `Translation.Unsupported` (the kernel has no counterpart for the feature or for
    /// one of its options), `Translation.Unresolved` (a reference of the feature names no object of the translated
    /// part) or `Translation.Malformed` (the feature does not have the form of the file format), each for a feature
    /// that is not in the document; `Translation.Failed` for a feature that is in the document and failed there, with
    /// the feature of the kernel that failed as its object where the part is the document itself. The numbers of every
    /// code are the position of the old feature in the list of its file, from 1, and the number of features behind it.
    pub cause: ErrorView,
    /// What the translation met, for the request log of developers (never shown to the user).
    pub detail: String,
}
