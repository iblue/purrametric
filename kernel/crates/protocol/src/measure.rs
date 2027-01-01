//! What a part measures: the answers to the measuring and inspecting requests of the tools of the UI's Evaluate tab
//! (mass properties, measure, the direction of a pick, continuity, curvature combs, and the maps of curvature and normals
//! the faces are coloured by).
//!
//! Lengths are millimetres. A mass has the unit the density was given in: the request names a density as a mass per
//! cubic millimetre in a unit of the UI's choice, and every mass and every moment of inertia of the answer comes in
//! that unit of mass (times mm² for a moment).

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::envelope::{F32Buffer, U8Buffer};
use crate::feature::BasePlane;
use crate::model::CurveKind;
use crate::name::NameId;

/// The mass properties of bodies of a part taken together, the answer to
/// [`crate::RequestBody::MassProperties`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct MassPropertiesView {
    /// The bodies measured, in the order of the state: those asked for, or every body of the part.
    pub bodies: Vec<NameId>,
    /// The density the masses are computed with, as the request gave it: a mass per mm³.
    pub density: f64,
    /// The area of the faces of all measured bodies, solids and sheets, in mm².
    pub area: f64,
    /// What the solids among the bodies weigh, taken together; none if there is no solid among them: a sheet bounds
    /// no material and has an area only.
    pub solids: Option<SolidPropertiesView>,
}

/// The volume, the mass and the moments of inertia of solids taken together.
///
/// Every tensor of inertia is given by its three moments and its three products. A moment is that about an axis:
/// xx = ∫ (y² + z²) dm, and so on. A product is the integral of the two coordinates, xy = ∫ x y dm, positive as
/// written; the tensor of physics has it negated beside its diagonal.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SolidPropertiesView {
    /// The volume, in mm³. Solids that overlap count twice where they do.
    pub volume: f64,
    /// The mass: the density times the volume.
    pub mass: f64,
    /// The centre of mass, in world coordinates.
    pub center: [f64; 3],
    /// The principal moments of inertia at the centre of mass, in ascending order, in mass · mm².
    pub principal_moments: [f64; 3],
    /// The principal axes of inertia, unit vectors in world coordinates, in the order of their moments; right-handed.
    /// Where two moments are equal, every axis in their plane is principal, and these are two of them.
    pub principal_axes: [[f64; 3]; 3],
    /// The moments of inertia at the centre of mass about axes along those of the world: xx, yy, zz, in mass · mm².
    pub center_moments: [f64; 3],
    /// The products of inertia at the centre of mass along the axes of the world: xy, yz, zx, in mass · mm².
    pub center_products: [f64; 3],
    /// The moments of inertia about the axes of the world through its origin: xx, yy, zz, in mass · mm².
    pub origin_moments: [f64; 3],
    /// The products of inertia at the origin of the world: xy, yz, zx, in mass · mm².
    pub origin_products: [f64; 3],
}

/// The kind of the surface of a face.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum SurfaceKind {
    /// A subdivision Surface.
    Subd,
    /// A plane.
    Plane,
    /// A circular cylinder.
    Cylinder,
    /// A circular cone.
    Cone,
    /// A sphere.
    Sphere,
    /// A torus.
    Torus,
    /// A NURBS surface.
    Nurbs,
    /// A profile swept along a straight direction.
    Extrusion,
    /// The surface of a fillet.
    Blend,
    /// A profile swept along a path.
    Sweep,
    /// A surface through sections.
    Loft,
    /// A surface through sections along guides.
    GuidedLoft,
    /// The surface a distance from another along its normal, e.g. a wall of a hollow.
    Offset,
}

/// What one object measures, the answer to [`crate::RequestBody::Measure`] per object.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum MeasureItemView {
    /// A face.
    Face {
        /// The face.
        face: NameId,
        /// The kind of its surface.
        surface: SurfaceKind,
        /// Its area, in mm².
        area: f64,
        /// The normal of a planar face, out of the material, a unit vector.
        normal: Option<[f64; 3]>,
        /// The radius of a cylinder or a sphere, in mm.
        radius: Option<f64>,
        /// The centre of a sphere or a torus, or the point of the axis of a cylinder or a cone level with the middle of
        /// the face.
        center: Option<[f64; 3]>,
        /// The axis of a cylinder, a cone or a torus, a unit vector.
        axis: Option<[f64; 3]>,
    },
    /// An edge.
    Edge {
        /// The edge.
        edge: NameId,
        /// The kind of its curve.
        curve: CurveKind,
        /// Its length, in mm.
        length: f64,
        /// The radius of a circle, in mm.
        radius: Option<f64>,
        /// The centre of a circle.
        center: Option<[f64; 3]>,
        /// The axis of a circle, the normal of its plane, a unit vector.
        axis: Option<[f64; 3]>,
        /// The direction of a straight edge, of rising parameter, a unit vector.
        direction: Option<[f64; 3]>,
    },
    /// A vertex.
    Vertex {
        /// The vertex.
        vertex: NameId,
        /// Its point.
        point: [f64; 3],
    },
}

/// What two objects measure against each other.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct MeasurePairView {
    /// The minimum distance, in mm: between `from` and `to`.
    pub distance: f64,
    /// The nearest point of the first object.
    pub from: [f64; 3],
    /// The nearest point of the second object.
    pub to: [f64; 3],
    /// The magnitudes of the components of `to` − `from` along the axes of the world, in mm.
    pub delta: [f64; 3],
    /// A distance no two points of the objects come closer than, in mm: at least `distance` minus the accuracy of a
    /// measurement where `certified`.
    pub lower: f64,
    /// Whether the search proved the distance to the accuracy of a measurement; false where the nearest points form a
    /// curve or an area and the search ended at its budget with `lower`.
    pub certified: bool,
    /// The angle between two planes, two lines, or a plane and a line, in rad, from 0 to π/2.
    pub angle: Option<f64>,
    /// The distance of two parallel planes along their normal, in mm.
    pub normal_distance: Option<f64>,
    /// The distance of the centres, or of the axes where both are parallel, in mm.
    pub center_distance: Option<f64>,
}

/// The answer to [`crate::RequestBody::Measure`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct MeasureView {
    /// What each object measures, in the order asked for.
    pub items: Vec<MeasureItemView>,
    /// What two objects measure against each other; none for one object.
    pub pair: Option<MeasurePairView>,
}

/// What a direction is taken from in [`crate::RequestBody::Direction`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum DirectionTarget {
    /// A planar face, a straight edge, a construction plane or a line of a sketch.
    Object {
        /// The object.
        object: NameId,
    },
    /// A base plane.
    BasePlane {
        /// The plane.
        plane: BasePlane,
    },
}

/// A direction picked from the model: the normal of a plane or the direction of a line.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct DirectionView {
    /// The direction, a unit vector: the normal of a planar face out of its material, the z axis of a plane, the
    /// direction of a line of rising parameter.
    pub direction: [f64; 3],
    /// A point of the plane or the line, where an arrow of the direction can stand.
    pub origin: [f64; 3],
}

/// A level of geometric continuity where two faces or two curves meet; each holds the ones below it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum ContinuityLevel {
    /// They meet.
    G0,
    /// They are tangent.
    G1,
    /// Their curvatures agree (across the edge of two faces).
    G2,
    /// The rates of their curvatures agree.
    G3,
}

/// The tolerances of the levels of continuity, each above 0 and finite.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ContinuityTolerancesView {
    /// G0: the largest gap, in mm.
    pub gap: f64,
    /// G1: the largest angle between the normals, in rad.
    pub angle: f64,
    /// G2: the largest relative difference of the curvatures across the edge, e.g. 0.05 for 5 %.
    pub curvature: f64,
    /// G3: the largest relative difference of their rates.
    pub rate: f64,
}

/// Which edges a continuity check takes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(tag = "type", rename_all = "camelCase", rename_all_fields = "camelCase")]
#[ts(export)]
pub enum ContinuityScope {
    /// Every edge of the bodies whose faces come within 10° of each other somewhere along it.
    Whole,
    /// Edges, and the edges of faces, each once.
    Objects {
        /// The edges and faces.
        objects: Vec<NameId>,
    },
}

/// The judgement of continuity of a sample or an edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum ContinuityStatus {
    /// Within the tolerances up to the required level.
    Ok,
    /// The first level beyond its tolerance by at most three times it.
    Warn,
    /// Beyond by more.
    Fail,
}

/// What an edge is to a continuity check.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum EdgeContinuityKind {
    /// Two faces join along it: judged.
    Judged,
    /// Its faces meet at an angle beyond a hundred times the tolerance of G1 everywhere: not judged.
    Corner,
    /// It bounds one face and lies along no open edge of another: not judged.
    Open,
}

/// A sample of a continuity check along an edge.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ContinuitySampleView {
    /// The parameter on the edge.
    pub t: f64,
    /// The length of the edge from its start to here, in mm.
    pub along: f64,
    /// The point of the edge.
    pub at: [f64; 3],
    /// The mean of the normals of both faces, a unit vector, along which a plot of the values stands.
    pub normal: [f64; 3],
    /// G0: the gap, in mm.
    pub gap: f64,
    /// G1: the angle between the normals, in rad.
    pub angle: f64,
    /// The curvatures of both faces across the edge, signed by their normals, in 1/mm.
    pub curvatures: Option<[f64; 2]>,
    /// G2: the relative difference of the curvatures.
    pub g2: Option<f64>,
    /// The rates of the curvatures stepping into each face, in 1/mm².
    pub rates: Option<[f64; 2]>,
    /// G3: the relative difference of the rates, which add to 0 at a G3 joint.
    pub g3: Option<f64>,
    /// The judgement; none on an edge that is not judged.
    pub status: Option<ContinuityStatus>,
}

/// The worst place of an edge.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ContinuityWorstView {
    /// The parameter on the edge, refined between the samples.
    pub t: f64,
    /// The point of the edge there.
    pub at: [f64; 3],
    /// The level that decides there.
    pub level: ContinuityLevel,
    /// Its value there: mm for G0, rad for G1, a ratio for G2 and G3.
    pub value: f64,
}

/// The continuity of one edge.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct EdgeContinuityView {
    /// The edge.
    pub edge: NameId,
    /// Its faces; of an edge checked against another one its own and that of the other.
    pub faces: Vec<NameId>,
    /// The open edge of another sheet it lies along and is checked against; none where its own faces are checked.
    pub beside: Option<NameId>,
    /// What it is to the check.
    pub kind: EdgeContinuityKind,
    /// Its worst judgement; none unless judged.
    pub status: Option<ContinuityStatus>,
    /// Its length, in mm.
    pub length: f64,
    /// The largest value of G0, G1, G2 and G3 over the samples where every lower level holds, refined between
    /// samples; none where there is none or the edge is not judged.
    pub max: [Option<f64>; 4],
    /// Its worst place; none unless judged.
    pub worst: Option<ContinuityWorstView>,
    /// The samples, by rising parameter; none on an open edge.
    pub samples: Vec<ContinuitySampleView>,
}

/// The answer to [`crate::RequestBody::Continuity`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ContinuityView {
    /// The edges of two faces, in the order of the state, then the open ones.
    pub edges: Vec<EdgeContinuityView>,
}

/// Which parameter lines of a face a curvature comb follows.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum IsolineDirections {
    /// The lines along u.
    U,
    /// The lines along v.
    V,
    /// Both.
    Both,
}

/// A run of teeth of a curvature comb, within one span of its curve: the envelope through the tips breaks between
/// runs.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CombRunView {
    /// The points of the curve the teeth stand on: `x, y, z` per tooth.
    pub points: F32Buffer,
    /// The curvature vector at each point: towards the centre of curvature, of length 1/r in 1/mm; `x, y, z` per
    /// tooth.
    pub curvatures: F32Buffer,
}

/// The sharpest tooth of a comb.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CombPeakView {
    /// Where it stands.
    pub at: [f64; 3],
    /// Its curvature, in 1/mm, above 0.
    pub curvature: f64,
}

/// The curvature comb of one object.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CombView {
    /// The edge, the face (its parameter lines) or the entity of a sketch.
    pub object: NameId,
    /// The runs of teeth.
    pub runs: Vec<CombRunView>,
    /// The sharpest tooth; none where every tooth is straight.
    pub peak: Option<CombPeakView>,
}

/// Values of a quantity of one face over the triangles of the mesh the UI holds of it, dense enough that what lies
/// between them shows the face and not its triangles.
///
/// A triangle of level m > 0 has its sides divided into m parts, which cut it into m² small triangles, and the values at
/// their corners and at the middles of their sides: the (2m + 1)(m + 1) points of a lattice with 2m steps along each
/// side. The value at a place of a small triangle is that of the quadratic through its six points. A triangle of level 0
/// has one value.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FaceValuesView {
    /// The face.
    pub face: NameId,
    /// The level of each triangle, in the order of the triangles of the mesh: 0 or a power of two up to 16.
    pub levels: U8Buffer,
    /// The values, one triangle after the other, of each its lattice row by row from corner 0 to corner 2, a row from
    /// the side opposite corner 1 on towards corner 1; the point (a, b), a steps towards corner 1 and b towards corner 2,
    /// stands at b(2m + 1) − b(b − 1)/2 + a. The numbers of one point stand together.
    pub values: F32Buffer,
}

/// A quantity a curvature map colours by, made of the principal curvatures k1 ≥ k2.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum CurvatureQuantityView {
    /// The Gaussian curvature k1 · k2.
    Gaussian,
    /// The mean curvature (k1 + k2) / 2.
    Mean,
    /// The larger principal curvature k1.
    Max,
    /// The smaller principal curvature k2.
    Min,
    /// The smallest radius 1 / max(|k1|, |k2|).
    Radius,
}

/// The colours of a curvature map: the quantity and the values at the two ends of the colours.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CurvatureScaleView {
    /// The quantity.
    pub quantity: CurvatureQuantityView,
    /// Its values `[lo, hi]` at the ends, finite and lo < hi, in the unit of the quantity as in
    /// [`CurvatureRangesView`].
    pub range: [f64; 2],
}

/// The automatic ranges of a curvature map, each `[lo, hi]`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CurvatureRangesView {
    /// The Gaussian curvature, in 1/mm², symmetric about 0.
    pub gaussian: [f64; 2],
    /// The mean curvature, in 1/mm, symmetric about 0.
    pub mean: [f64; 2],
    /// The larger principal curvature, in 1/mm, symmetric about 0.
    pub max: [f64; 2],
    /// The smaller principal curvature, in 1/mm, symmetric about 0.
    pub min: [f64; 2],
    /// The radius of the curved points, in mm.
    pub radius: [f64; 2],
}

/// The answer to [`crate::RequestBody::CurvatureMap`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CurvatureMapView {
    /// The faces asked for, in the order of the state, with their principal curvatures: `k1, k2` per point, k1 ≥ k2, in
    /// 1/mm, positive where the face bulges out of its material.
    pub faces: Vec<FaceValuesView>,
    /// The automatic ranges over these faces: per quantity the 5th to the 95th percentile by area of the points where
    /// it is not flat, a fixed range where every point is.
    pub ranges: CurvatureRangesView,
    /// The curvature below which a point counts as flat, in 1/mm: it has no radius.
    pub flat: f64,
}

/// The answer to [`crate::RequestBody::NormalMap`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct NormalMapView {
    /// The faces asked for, in the order of the state, with their unit normals out of the material: `x, y, z` per point.
    /// What lies between the points is made a unit vector again.
    pub faces: Vec<FaceValuesView>,
}

/// The answer to [`crate::RequestBody::CurvatureAt`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CurvatureAtView {
    /// The point of the face nearest to the point asked about.
    pub point: [f64; 3],
    /// The larger principal curvature, in 1/mm, positive where the face bulges out.
    pub k1: f64,
    /// The smaller principal curvature, in 1/mm.
    pub k2: f64,
    /// The direction of `k1`, a unit vector.
    pub d1: [f64; 3],
    /// The direction of `k2`, a unit vector.
    pub d2: [f64; 3],
    /// The Gaussian curvature k1 · k2, in 1/mm².
    pub gaussian: f64,
    /// The mean curvature (k1 + k2) / 2, in 1/mm.
    pub mean: f64,
}
