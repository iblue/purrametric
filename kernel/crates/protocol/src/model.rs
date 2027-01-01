//! What the UI shows of a state of the part: the meshes of its faces, the sketches with their regions, the
//! construction planes and points and the cosmetic threads on its faces.
//!
//! The session tessellates each state incrementally and sends a [`ModelView`] as a change against the view it sent
//! last for the same [`ViewKind`]: faces that are new or changed, and the names of faces that are gone. A face's mesh
//! changes only when the face changes, so a regeneration that touches a few faces sends a few meshes.

use serde::{Deserialize, Serialize};
use ts_rs::TS;

use crate::appearance::{FaceLookView, LookView};
use crate::envelope::{F32Buffer, U32Buffer};
use crate::feature::Thread;
use crate::name::NameId;
use crate::sketch::{FrameView, RegionGapView, RegionView};

/// Which view a [`ModelView`] updates. The UI keeps one set of meshes per kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[ts(export)]
pub enum ViewKind {
    /// The part at its rollback marker, as applied.
    Main,
    /// The part with an edit that is not applied yet (a feature's page is open).
    Preview,
    /// The visible part before the feature whose page or sketch is open: its original input, drawn and picked.
    Base,
    /// Sketches and planes of the input, including hidden ones, available only for explicit reference hover.
    Reference,
}

/// The quality a request asks the meshes and polylines of the views it changes to have: of the faces, and of the
/// curves and regions of the sketches in the views. The UI derives it from its view (e.g. half a pixel in model units);
/// a request without one gets the kernel's default.
///
/// Invariant (checked by the kernel, which refuses a request that violates it as a bad request): both positive and
/// finite.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct MeshQualityView {
    /// The largest deviation of a mesh from its surface and of a polyline from its curve, in mm.
    pub chord: f64,
    /// The largest angle between the normals of neighbouring points of a mesh and between the tangents at the ends
    /// of a segment of a polyline, in rad.
    pub angle: f64,
}

/// A change of the view of one kind.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ModelView {
    /// Which view changes.
    pub kind: ViewKind,
    /// Drop everything of this view before applying the change: the session has no earlier view the change could
    /// refer to (the first view, or a view after the kernel restarted).
    pub reset: bool,
    /// The bodies of the state, in the state's order. Always complete; bodies are few.
    pub bodies: Vec<BodyView>,
    /// Faces whose meshes are new or changed.
    pub faces: Vec<FaceMesh>,
    /// Faces that are gone.
    pub removed_faces: Vec<NameId>,
    /// The solved sketches of the state. Always complete; sketches are small.
    pub sketches: Vec<SketchDisplay>,
    /// The construction planes of the state. Always complete; planes are few and small.
    pub planes: Vec<PlaneDisplay>,
    /// The construction points of the state. Always complete; points are few and small.
    pub points: Vec<PointDisplay>,
    /// The construction curves of the state. Always complete; they are few.
    pub curves: Vec<CurveDisplay>,
    /// The pieces of the edges of the state between the points sketches put on them, by edge and along it; none of an
    /// edge without such a point, which is its own only piece. Always complete; they are few.
    pub edge_pieces: Vec<EdgePieceView>,
    /// The cosmetic threads on the faces of the state, by the features that made them in the order of regeneration.
    /// Always complete; threads are few, and their faces are names.
    pub threads: Vec<ThreadView>,
    /// The looks the faces of the state show, each once. Always complete; looks are few.
    pub looks: Vec<LookView>,
    /// The look of every face of the state that has one, by its place in `looks`, one entry per face; a face without
    /// an entry shows the UI's default. The precedence (a face's own look, that of the feature that created it, that of
    /// the part) is decided by the kernel. Always complete.
    pub face_looks: Vec<FaceLookView>,
    /// A box along the axes of the world that holds every body of the state, e.g. where a section plane starts by
    /// default: conservative, it may reach somewhat beyond curved faces. None for a state without a body. Always
    /// complete.
    pub bounds: Option<BoundsView>,
}

/// A box along the axes of the world.
///
/// Invariant: `min` ≤ `max` in every coordinate. Established by the kernel.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct BoundsView {
    /// The smallest corner.
    pub min: [f64; 3],
    /// The largest corner.
    pub max: [f64; 3],
}

/// A cosmetic thread on faces of the state: data for drawings, export and manufacturing, not geometry; the meshes of
/// its faces show no thread; the UI shows it on them from its holes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ThreadView {
    /// The feature that made it, e.g. a hole with a thread.
    pub feature: NameId,
    /// The thread.
    pub thread: Thread,
    /// The faces that carry it, never empty: all of them, also the pieces of a face a later feature split.
    pub faces: Vec<NameId>,
    /// Where it lies, per hole: its axis and the faces of the hole that carry it.
    pub holes: Vec<ThreadHoleView>,
}

/// A hole a cosmetic thread lies on: its axis from the start of the hole, from which a thread of a depth is measured,
/// and the faces of the hole that carry the thread.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct ThreadHoleView {
    /// The start of the hole on its axis.
    pub start: [f64; 3],
    /// The direction of the axis into the hole, a unit vector.
    pub direction: [f64; 3],
    /// A unit vector perpendicular to the axis, from which the turns of the thread are counted.
    pub radial: [f64; 3],
    /// The faces of the hole that carry the thread; empty if a later feature removed them.
    pub faces: Vec<NameId>,
}

/// A body of the state.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct BodyView {
    /// Its name.
    pub name: NameId,
    /// Whether it is a solid (otherwise a sheet).
    pub solid: bool,
    /// Its faces.
    pub faces: Vec<NameId>,
}

/// The mesh of one face: triangles for shading and picking, and the boundary as polylines on the mesh's points.
///
/// The points of different faces are separate even where they coincide in space; the indices are local to the face.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct FaceMesh {
    /// The face.
    pub face: NameId,
    /// The body the face belongs to.
    pub body: NameId,
    /// The feature the face belongs to by its name (the feature that created it, also a pattern or a mirror for a
    /// copy), so that a page can take a feature by one of its faces; none for a face between the objects of several
    /// features.
    pub feature: Option<NameId>,
    /// Whether its surface is a plane, so that a sketch can be placed on it.
    pub planar: bool,
    /// Corner points of all triangles, each once: `x, y, z` per point.
    pub positions: F32Buffer,
    /// The face's normal at each point, out of the material: `x, y, z` per point.
    pub normals: F32Buffer,
    /// The face's normal at the middle of each side of each triangle, three per triangle in the order of its sides
    /// (corner 0 to 1, 1 to 2, 2 to 0): `x, y, z` per side. The renderer interpolates the normal quadratically with
    /// them, so that large triangles over curved faces shade without visible facets.
    pub side_normals: F32Buffer,
    /// Indices into the points, three per triangle, counterclockwise seen from outside.
    pub triangles: U32Buffer,
    /// The boundary of the face, one polyline per lane.
    pub edges: Vec<MeshEdge>,
    /// The corners of the face.
    pub vertices: Vec<MeshVertex>,
}

/// The kind of curve an edge or a curve of a sketch lies on, so that the UI can tell what a sketch can do with it
/// (e.g. which constraints it allows), as the kernel decides it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub enum CurveKind {
    /// A straight line.
    Line,
    /// A circle, or an arc of it.
    Circle,
    /// An ellipse, or an arc of it.
    Ellipse,
    /// A NURBS curve, or a piece of it; also the branch of an intersection, which is one.
    Nurbs,
    /// A curve on a surface, given by a curve in its parameter plane.
    OnSurface,
}

/// The boundary of a face along one edge.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct MeshEdge {
    /// The edge.
    pub edge: NameId,
    /// The kind of its curve.
    pub curve: CurveKind,
    /// Indices into the face's points along the lane, in the lane's direction.
    pub indices: U32Buffer,
    /// The unit tangent of the edge's curve at each of these points, in the lane's direction: `x, y, z` per point.
    /// With them a renderer can draw the edge as a Hermite curve between the points.
    pub tangents: F32Buffer,
    /// The curvature vector of the edge's curve at each of these points: towards the centre of curvature, of length
    /// 1/r in 1/mm, zero on a line; `x, y, z` per point.
    pub curvatures: F32Buffer,
    /// The point of the edge's curve in the middle of the edge's range by parameter, in world coordinates: a point
    /// on the edge away from its ends, where the UI can show a label of the edge. The same on every face at the edge.
    pub middle: [f64; 3],
}

/// A corner of a face.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct MeshVertex {
    /// The vertex.
    pub vertex: NameId,
    /// The index of its point in the face's points.
    pub index: u32,
}

/// A solved sketch of the state, as the model view shows it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchDisplay {
    /// The sketch feature.
    pub feature: NameId,
    /// The sketch's coordinate system.
    pub frame: FrameView,
    /// The entities that are not construction geometry, as polylines in world coordinates.
    pub curves: Vec<SketchCurveView>,
    /// The regions, in world coordinates.
    pub regions: Vec<RegionView>,
    /// Why curves of a 3D sketch bound no regions, for the feature that asks for some; empty for every other sketch.
    pub region_gaps: Vec<RegionGapView>,
    /// The points, also of construction geometry, which other features may pass through.
    pub points: Vec<SketchDisplayPoint>,
    /// The pieces of the curves between the points of the sketch on them, by entity and along it; none of a curve
    /// without such a point inside its range, which is its own only piece.
    pub pieces: Vec<SketchPieceView>,
}

/// A piece of a curve of a solved sketch: the curve of an entity between two neighbouring places where it is cut, or
/// such a place and an end of the entity, which a field that takes pieces picks in place of the entity. Points of its
/// sketch on it cut it, and from outside points and ends of curves of other sketches and Vertices of Bodies.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchPieceView {
    /// The piece.
    pub name: NameId,
    /// The entity it is a piece of.
    pub entity: NameId,
    /// Points along the piece from its start to its end in the direction of the entity: `x, y, z` per point, in world
    /// coordinates.
    pub polyline: F32Buffer,
    /// The point of the piece in the middle of its range by parameter, in world coordinates, where the UI can show a
    /// label of it; on a Surface Sketch the middle of what of the piece lies on the Faces.
    pub middle: [f64; 3],
}

/// A piece of an edge of a body: the edge between two neighbouring points that sketches put on it, or such a point and
/// an end of the edge, which a field that takes pieces picks in place of the edge.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct EdgePieceView {
    /// The piece.
    pub name: NameId,
    /// The edge it is a piece of.
    pub edge: NameId,
    /// Points along the piece from its start to its end in the direction of the edge: `x, y, z` per point, in world
    /// coordinates.
    pub polyline: F32Buffer,
    /// The point of the piece in the middle of its range by parameter, in world coordinates, where the UI can show a
    /// label of it.
    pub middle: [f64; 3],
}

/// A point of a solved sketch, as the model view shows it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchDisplayPoint {
    /// The point.
    pub point: NameId,
    /// Where it lies, in world coordinates.
    pub position: [f64; 3],
}

/// A construction plane of the state, as the model view shows it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct PlaneDisplay {
    /// The plane feature, which names the plane.
    pub name: NameId,
    /// The plane's coordinate system: z its normal, the origin the foot of the world's origin on it; the plane is
    /// z = 0.
    pub frame: FrameView,
    /// Where the plane is drawn; none for a plane made of no object with a place (e.g. offset from a base plane), which
    /// is drawn about the origin of its frame as the base planes are.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    #[ts(optional)]
    pub place: Option<PlanePlaceView>,
}

/// Where a construction plane is drawn: about the objects it is made of. For display alone.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct PlanePlaceView {
    /// The middle of the objects as they lie on the plane, in world coordinates.
    pub centre: [f64; 3],
    /// How far the objects reach from the centre along the plane, in millimetres; 0 for a single point.
    pub reach: f64,
}

/// A construction point of the state, as the model view shows it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct PointDisplay {
    /// The point feature, which names the point.
    pub name: NameId,
    /// Where it lies, in world coordinates.
    pub position: [f64; 3],
}

/// A construction curve of the state (a helix, a projection of curves), as the model view shows it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct CurveDisplay {
    /// The feature, which names the curve.
    pub name: NameId,
    /// Points along the curve from its start to its end: `x, y, z` per point, in world coordinates.
    pub polyline: F32Buffer,
    /// The point of the curve in the middle of its range by parameter, in world coordinates, where the UI can show a
    /// label of it.
    pub middle: [f64; 3],
    /// Its named points: its start, its joints in order and the end of an open curve, for picking and as markers.
    pub points: Vec<PointDisplay>,
}

/// An entity of a solved sketch as a polyline.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, TS)]
#[serde(rename_all = "camelCase")]
#[ts(export)]
pub struct SketchCurveView {
    /// The entity.
    pub entity: NameId,
    /// The kind of its curve; empty for a point entity, a text (whose curves are its strokes), or an entity that is
    /// degenerate where it was solved.
    pub curve: Option<CurveKind>,
    /// Points along its curves: `x, y, z` per point, one polyline per connected piece (the curve of most entities, a
    /// contour of a text).
    pub polylines: Vec<F32Buffer>,
    /// The point of its curve in the middle of its range by parameter, in world coordinates: a point on the entity
    /// away from its ends, where the UI can show a label of it; on a Surface Sketch the middle of what of the curve
    /// lies on the Faces. Empty where `curve` is, and where nothing of the curve lies on the Faces.
    pub middle: Option<[f64; 3]>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::feature::ThreadExtent;

    #[test]
    fn a_thread_carries_its_feature_its_numbers_its_faces_and_its_holes_on_the_wire() {
        let thread = ThreadView {
            feature: NameId(4),
            thread: Thread {
                major_diameter: 6.0,
                pitch: 1.0,
                extent: ThreadExtent::Full,
                designation: None,
            },
            faces: vec![NameId(7), NameId(9)],
            holes: vec![ThreadHoleView {
                start: [1.0, 2.0, 3.0],
                direction: [0.0, 0.0, -1.0],
                radial: [1.0, 0.0, 0.0],
                faces: vec![NameId(7)],
            }],
        };
        let json = serde_json::to_string(&thread).expect("serializes");
        assert_eq!(
            json,
            concat!(
                r#"{"feature":4,"thread":{"majorDiameter":6.0,"pitch":1.0,"extent":{"type":"full"},"#,
                r#""designation":null},"faces":[7,9],"holes":[{"start":[1.0,2.0,3.0],"direction":[0.0,0.0,-1.0],"#,
                r#""radial":[1.0,0.0,0.0],"faces":[7]}]}"#
            )
        );
        assert_eq!(serde_json::from_str::<ThreadView>(&json).expect("parses"), thread);
    }
}
