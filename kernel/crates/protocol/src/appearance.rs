//! The appearance of the part on the wire: the looks the part keeps for itself, its features and its faces, how the
//! UI changes them ([`crate::FeatureEdit::SetAppearance`]), and the look each face of a view shows.
//!
//! A look names a material of the UI's library by its code; the kernel keeps and validates it, the UI renders it.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::name::NameId;

/// A direction along an axis of the world.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum BuildDirection {
    /// +x.
    PlusX,
    /// −x.
    MinusX,
    /// +y.
    PlusY,
    /// −y.
    MinusY,
    /// +z.
    PlusZ,
    /// −z.
    MinusZ,
}

/// An axis of the world.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum LookAxis {
    /// The x axis.
    X,
    /// The y axis.
    Y,
    /// The z axis.
    Z,
}

/// How a face looks: a material of the UI's library and its settings, each absent for the library's default.
///
/// Invariant (checked by the kernel, which refuses an edit with a look that violates it with the code
/// `Look.<field>`): `material` is 1 to 64 ASCII letters and digits; the colour and the roughness lie in [0, 1]; the
/// layer, the tool diameter and the scale are above 0 and finite.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct LookView {
    /// The code of the material in the UI's library, e.g. `aluBrushed`.
    pub material: String,
    /// The tint: linear red, green and blue from 0 to 1.
    pub color: Option<[f64; 3]>,
    /// The roughness, from 0 (polished) to 1 (matte).
    pub roughness: Option<f64>,
    /// The height of the layers of a print, in mm.
    pub layer: Option<f64>,
    /// The direction a print was built in.
    pub build_direction: Option<BuildDirection>,
    /// The axis the pattern of the material runs along.
    pub axis: Option<LookAxis>,
    /// The diameter of a milling tool, in mm.
    pub tool_diameter: Option<f64>,
    /// The size of the texture relative to the library's.
    pub scale: Option<f64>,
}

/// What a look is set for.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum AppearanceTarget {
    /// The whole part.
    Part,
    /// The faces these features created, also after later features split or merged them.
    Features {
        /// The features.
        features: Vec<NameId>,
    },
    /// These faces of the state the main view shows, followed through later regenerations.
    Faces {
        /// The faces.
        faces: Vec<NameId>,
    },
}

/// The look of a feature.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FeatureLookView {
    /// The feature.
    pub feature: NameId,
    /// Its look.
    pub look: LookView,
}

/// A look set for a face, with the faces it reaches in the state the main view shows.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FacesLookView {
    /// The faces the look reaches: the face it was set for, or its pieces after a split; empty where the face is gone.
    pub faces: Vec<NameId>,
    /// The look.
    pub look: LookView,
}

/// The looks the part keeps, as the Appearance page shows and edits them.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct AppearanceView {
    /// The look of the part.
    pub part: Option<LookView>,
    /// The looks of features, in the order they were set.
    pub features: Vec<FeatureLookView>,
    /// The looks of faces, in the order they were set.
    pub faces: Vec<FacesLookView>,
}

/// The look a face of a view shows, by its place in [`crate::model::ModelView::looks`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FaceLookView {
    /// The face.
    pub face: NameId,
    /// The index of its look.
    pub look: u32,
}
