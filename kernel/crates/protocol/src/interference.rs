//! The answers of interference detection: which solids share volume, by how much and where, which only touch, and
//! the region of a pair for its view. The same kinds serve the bodies of a part and the occurrences of an assembly.
//!
//! Volumes are mm³, areas mm², lengths mm, places in world coordinates (of the part, or of the assembly).

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::envelope::{F32Buffer, U32Buffer};
use crate::error::ErrorView;
use crate::name::NameId;

/// Where two solids touch outside the region they share: the largest dimension among the places where they touch,
/// with its measure summed over the places of that dimension.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ContactView {
    /// In points only.
    Point,
    /// Along curves.
    Curve {
        /// Their length altogether, in mm.
        length: f64,
    },
    /// In areas.
    Area {
        /// Their area altogether, in mm².
        area: f64,
    },
}

/// How two solids meet. A pair that shares volume and touches beside it is listed twice, once as each.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum MeetingView {
    /// They share volume.
    Interference {
        /// The volume they share, in mm³.
        volume: f64,
        /// Its centroid.
        centroid: [f64; 3],
        /// The corner of a box around it with the smallest coordinates.
        min: [f64; 3],
        /// The corner of that box with the largest coordinates.
        max: [f64; 3],
    },
    /// They touch outside any volume they share.
    Contact {
        /// Where they touch.
        contact: ContactView,
    },
    /// Whether they share volume could not be decided. Its code is `Interference.Undecided.Operation.Boolean.<the
    /// code of the boolean's failure>` (e.g. `Interference.Undecided.Operation.Boolean.IntersectionFailed.NotConverged`),
    /// with the objects and the place it names; `Interference.Undecided.Measure` where a measure of the region did not
    /// converge.
    Undecided {
        /// The failure.
        error: ErrorView,
    },
}

/// Two bodies of a part and how they meet.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct BodyPairView {
    /// The first body, before `b` in the order of the part.
    pub a: NameId,
    /// The second body.
    pub b: NameId,
    /// How they meet.
    pub meeting: MeetingView,
}

/// The answer to [`crate::RequestBody::Interference`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct BodyInterferenceView {
    /// The solids checked, in the order of the part.
    pub solids: Vec<NameId>,
    /// The pairs that share volume, touch (where contacts were asked for) or are undecided, sorted by `a`, then `b`
    /// in the order of `solids`.
    pub pairs: Vec<BodyPairView>,
}

/// What a check of interference over an assembly lists and which solids it takes.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct InterferenceOptionsView {
    /// List the pairs that only touch too.
    pub contacts: bool,
    /// Take every sub-assembly as one component: the solids inside one sub-assembly are not checked against each
    /// other.
    pub sub_assemblies: bool,
    /// Check the bodies of one occurrence of a multi-body part against each other.
    pub multi_body: bool,
    /// Check hidden occurrences too; suppressed ones are never checked.
    pub hidden: bool,
}

/// A solid of an occurrence of an assembly: a body of the definition the occurrence places.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct OccurrenceSolidView {
    /// The occurrence: the path of component names from the root down.
    pub path: Vec<NameId>,
    /// The body, by its name in the definition.
    pub body: NameId,
}

/// Two solids of occurrences and how they meet.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct OccurrencePairView {
    /// The first solid, before `b` in the order of the solids checked.
    pub a: OccurrenceSolidView,
    /// The second solid.
    pub b: OccurrenceSolidView,
    /// How they meet.
    pub meeting: MeetingView,
}

/// The answer to [`crate::assembly::AssemblyRequest::Interference`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct AssemblyInterferenceView {
    /// The solids checked: the occurrences in the order of the tree, the solids of each in the order of its
    /// definition.
    pub solids: Vec<OccurrenceSolidView>,
    /// The pairs that share volume, touch (where contacts were asked for) or are undecided, sorted by `a`, then `b`
    /// in the order of `solids`.
    pub pairs: Vec<OccurrencePairView>,
}

/// The triangles of faces of a region, in world coordinates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct RegionMeshView {
    /// The corners of the triangles, each once: `x, y, z` per point.
    pub positions: F32Buffer,
    /// The normal at each point, out of the region: `x, y, z` per point.
    pub normals: F32Buffer,
    /// Indices into the points, three per triangle, counterclockwise seen from outside the region.
    pub triangles: U32Buffer,
}

/// What two solids share and where they touch, for the view of their pair: the answer to
/// [`crate::RequestBody::InterferenceRegion`] and to [`crate::assembly::AssemblyRequest::InterferenceRegion`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct InterferenceRegionView {
    /// The faces that bound the region inside both, one mesh per face; empty where they share no volume.
    pub shared: Vec<RegionMeshView>,
    /// The faces where they touch in an area, one mesh per face.
    pub areas: Vec<RegionMeshView>,
    /// The curves along which they touch, as polylines: `x, y, z` per point.
    pub curves: Vec<F32Buffer>,
    /// The points where they touch: `x, y, z` per point.
    pub points: F32Buffer,
}
