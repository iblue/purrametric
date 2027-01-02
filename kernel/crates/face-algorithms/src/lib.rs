//! Face algorithms: intersections and classification that take the topology into account. Whether a point lies in a
//! face, a point sure to lie inside a face, the opening of an edge, where a curve meets the boundary of a face, the
//! intersections of vertices and edges with edges and faces, which pieces of the intersection of two surfaces lie in
//! both faces, and whether a point lies in a body. The layer knows the oriented geometry and everything below; it uses
//! the geometric algorithms for the untrimmed intersections and trims their results with the loops of the faces.
//!
//! The algorithms are extensions of the handles of the topology ([`FaceAlgorithmsFaceRef`],
//! [`FaceAlgorithmsVertexRef`], [`FaceAlgorithmsEdgeRef`], [`FaceAlgorithmsBodyRef`], exported in the [`prelude`]),
//! e.g. `world.face(f).classify(uv)`. Tolerances come from the objects (`tol` of edges and vertices) or as parameters;
//! what the algorithms decide they do not remember. The intersections of surfaces are asked through the world
//! ([`FaceAlgorithmsWorld`]), which gives them the answers the running operation kept.
//!
//! **Every place has one source.** The questions of low dimension (a vertex on an edge or a face, an edge against an
//! edge or a face) deliver only what lies in the interior of both objects: a hit at the end of an edge or on the
//! boundary of a face belongs to the question of lower dimension, which asks with at least the same tolerance and
//! therefore finds it.
//!
//! The algorithms read a face through an interface ([`FaceSource`] inside the crate), so that each serves created
//! faces, loops planned on an existing face ([`FaceAlgorithmsFaceRef::try_classify_against`]) and a borrowed
//! [`PlannedFace`] before it is inserted ([`FaceAlgorithmsPlannedFace`]).

#![cfg_attr(dylint_lib = "float_comparison", deny(float_comparison))]

mod body;
mod chains;
mod classify;
mod convexity;
mod crossings;
mod cuts;
mod enclosed_body;
mod enclosed_face;
mod face_face;
mod lanes;
mod lower;
mod section;
mod self_contact;
mod sides;
mod source;
mod swept_face;
#[cfg(any(test, feature = "test-support"))]
pub mod test_support;

#[cfg(test)]
mod lying_tests;
#[cfg(test)]
mod tests;

pub use body::{FaceIndex, NearestFaces};
pub use enclosed_body::EnclosedBody;
pub use enclosed_face::EnclosedFace;
pub use face_face::{pair_tolerance, settle_uncertain};
pub use lanes::LaneIndex;
pub use self_contact::SelfContact;
pub use sides::NoSides;

use std::cell::OnceCell;
use std::collections::BTreeSet;
use std::sync::Arc;

use pm_geometric_algorithms::{
    BranchEnds, Contact, CurveIntersection, CurveOverlap, CurveSurfaceIntersection, GeometricAlgorithmsCurve,
    GeometricAlgorithmsSurface, Hints, IntersectionAnswers, IntersectionBranch, IntersectionError, IntersectionPoint,
    Orientation, SearchRegion, SharedSurfaces, SurfaceIntersection, UncertainRegion,
};
use pm_geometry::CurveEval;
use pm_geometry::{
    Continuation, Curve, CurveContinuation, DomainLimit, JointKind, Line, PCurve, PCurveEval, Plane, SidePiece,
    Surface, SurfaceEval,
};
use pm_numerics::{Box2, Box3, LINEAR_RESOLUTION, Range, Vec2, Vec3, floored_tolerance};
use pm_oriented_geometry::{OrientedFaceRef, PlannedFace};
use pm_topology::{
    BodyRef, Direction, EdgeId, EdgeRef, FaceId, FaceRef, LaneId, LanePos, LoopSpec, ShellId, ShellRef, VertexId,
    VertexRef, World,
};

use crate::source::Against;

/// Classification of a face's planned boundary, using the same algorithm as created faces.
pub trait FaceAlgorithmsPlannedFace {
    /// Whether `uv` lies in the plan, including periodic bands and holes on closed surfaces. Empty if every path is
    /// degenerate or the boundary has inconsistent crossings, as can happen before an operation finishes trimming it.
    ///
    /// # Preconditions
    /// The plan satisfies its boundary invariants. Overlapping loops are allowed during planning; their crossing
    /// counts can be inconsistent, so a result does not validate the whole boundary.
    ///
    /// # Errors
    /// None; an undecidable or inconsistent classification returns `None`.
    ///
    /// # Cost
    /// As [`FaceAlgorithmsFaceRef::classify`].
    fn try_classify(self, uv: Vec2) -> Option<Containment>;
}

impl FaceAlgorithmsPlannedFace for PlannedFace<'_> {
    fn try_classify(self, uv: Vec2) -> Option<Containment> {
        classify::query_in(Against::planned(self), uv, None).ok().flatten()
    }
}

/// Fraction of the parameter range of the lane by which the reference point of the point-in-face test moves when its
/// path is degenerate (through a vertex, touching or along a lane).
///
/// A tenth leaves an isolated degeneracy surely and stays far from the ends of the lane. Depends on nothing else.
pub const CLASSIFY_RETRY_FRACTION: f64 = 0.1;

/// Most moves of the reference point of the point-in-face test.
///
/// Twice to each side, together at most two tenths from the middle, so still on the lane. A degeneracy shared by
/// these reference points is tried from another lane, then with crossings resolved finer.
pub const CLASSIFY_MAX_RETRIES: usize = 4;

/// The tolerance in the parameter plane with which the path of the point-in-face test meets the lanes: the linear
/// resolution, taken as if (u, v) were millimetres.
///
/// It decides only whether a crossing is clean; a path that passes within it of a vertex, touches a lane or runs
/// along one is retried from another reference point. If every coarse path is degenerate, classification retries
/// with the spatial resolution divided by a Lipschitz bound of the surface, so a large parameter scale cannot hide
/// a point clear of the boundary in space, and then with the parameter resolution, so that a sharp
/// corner cannot hide a point just beyond it. Depends on the linear resolution.
pub const UV_CROSSING_TOL: f64 = LINEAR_RESOLUTION;

/// Where a point lies relative to a face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Containment {
    /// In the interior.
    Inside,
    /// Outside.
    Outside,
    /// On the boundary within the tolerance of the edge: the place of the lane and the parameter there.
    Boundary(LanePos, f64),
}

/// A place of a face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FacePlace {
    /// In the interior, at these parameters.
    Inside(Vec2),
    /// On the boundary: the place of the lane and the parameter there.
    Boundary(LanePos, f64),
}

/// Where a face comes nearest to a point ([`FaceAlgorithmsFaceRef::nearest_below`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NearestPlace {
    /// The distance between the two, in mm.
    pub distance: f64,
    /// The place of the face.
    pub at: FacePlace,
}

/// Where a point lies relative to a solid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Containment3 {
    /// In the material.
    Inside,
    /// Outside the material.
    Outside,
    /// On the boundary within the tolerance, at this place of this face.
    OnFace(FaceId, Vec2),
}

/// The side to which an edge opens between its two faces at a parameter, over a size
/// ([`FaceAlgorithmsEdgeRef::convexity`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Convexity {
    /// The faces bend outwards; the angle by which they turn across the edge, 0 < angle ≤ π.
    Convex(f64),
    /// The faces bend inwards (a hollow edge); the angle by which they turn across the edge.
    Concave(f64),
    /// The edge is stored as smooth, or its faces part over the size by no more than an edge may be off: it has no
    /// side.
    Smooth,
}

impl Convexity {
    /// Whether the faces bend outwards.
    ///
    /// # Cost
    /// O(1).
    pub fn is_convex(self) -> bool {
        matches!(self, Convexity::Convex(_))
    }

    /// Whether the faces bend inwards: the material fills more than half of the space around the edge there.
    ///
    /// # Cost
    /// O(1).
    pub fn is_concave(self) -> bool {
        matches!(self, Convexity::Concave(_))
    }

    /// Whether the faces are smooth.
    ///
    /// # Cost
    /// O(1).
    pub fn is_smooth(self) -> bool {
        matches!(self, Convexity::Smooth)
    }
}

/// The wedge at an edge whose two faces are tangent along it with opposite normals, so that they fold onto each other
/// ([`FaceAlgorithmsEdgeRef::cusp_at`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cusp {
    /// The material between the faces has no angle: the limit of a convex edge.
    Knife,
    /// The empty space between the faces has no angle, and the material takes the full turn: the limit of a concave
    /// edge.
    Crack,
}

/// The curve of an edge extended across the end of its data ([`FaceAlgorithmsEdgeRef::extended_beyond`]).
///
/// Invariant: `joined` is the curve of the edge with the curves of its lanes over the range of their data and on to
/// `reach` beyond their end `end`, the curves in the parameter planes in the order of the lanes of the edge.
/// Established by [`FaceAlgorithmsEdgeRef::extended_beyond`].
///
/// # Cost
/// Three curves, shared where they hold data.
#[derive(Clone, Debug, PartialEq)]
pub struct ExtendedEdge {
    /// The end of the edge (0 at t0, 1 at t1) across which its curve is extended.
    pub end: usize,
    /// The parameter up to which the curve was asked for.
    pub reach: f64,
    /// The curve of the edge with the curves of its lanes, extended across the end of their data
    /// ([`pm_geometry::Continuation::extended`]).
    pub joined: CurveContinuation,
}

/// A lane of a face that a curve meets: where it meets it, in the parameter of the curve and in that of the edge.
///
/// Invariants: `t0 <= t1`, equal for a hit in a point; both come from the same hit of curve × curve as `lane_t0` and
/// `lane_t1`. Established by [`FaceAlgorithmsFaceRef::crossings`].
///
/// The range on the curve is carried with each lane, although a crossing has the range of the whole place: a place
/// along a chain of lanes needs the range of each, and that range is known only from the hit itself.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LaneSpan {
    /// The place of the lane.
    pub lane: LanePos,
    /// The parameter of the curve where it meets the lane.
    pub t0: f64,
    /// Where it leaves it; equal to `t0` for a hit in a point.
    pub t1: f64,
    /// The parameter of the edge where the curve meets the lane.
    pub lane_t0: f64,
    /// Where it leaves it; equal to `lane_t0` for a hit in a point.
    pub lane_t1: f64,
}

/// How a curve passes the boundary of a face at a crossing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Transition {
    /// From outside into the face.
    Entering,
    /// Out of the face.
    Leaving,
    /// Without changing the side: touching, or along the boundary and back.
    Touching,
}

/// A connected place where a Curve meets the boundary of a Face. Established by
/// [`FaceAlgorithmsFaceRef::crossings`]. The ordered bounds include stretches classified on the
/// boundary within tolerance. The individual Lane spans retain the measured hits.
#[derive(Clone, Debug, PartialEq)]
pub struct Crossing {
    /// The parameter of the curve where the place begins.
    pub t0: f64,
    /// Where this place ends. See [`Crossing::in_a_point`] for the extent of the hits themselves.
    pub t1: f64,
    /// The lanes met, in the order of the middles of their spans along the curve: one in the interior of a lane, two at
    /// a vertex, a chain where the curve runs along the boundary, from the lane met in the vertex where a run starts to
    /// the one met where it ends.
    pub lanes: Vec<LaneSpan>,
    /// From the side before `t0` to the side after `t1`.
    pub kind: Transition,
}

/// A stretch of a Curve on a Face, inside it or along its boundary ([`FaceAlgorithmsFaceRef::stretches`]).
///
/// Invariant: t0 < t1. Established by [`FaceAlgorithmsFaceRef::stretches`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stretch {
    /// The parameter of the curve where it begins.
    pub t0: f64,
    /// Where it ends.
    pub t1: f64,
    /// Whether it runs along the boundary, within the tolerances there, else inside the face.
    pub is_along_boundary: bool,
}

/// A place where a Curve lying on the Surface of a Face is cut by the boundary of the Face, or where the range asked of
/// it ends ([`FaceAlgorithmsFaceRef::cuts`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CutPlace {
    /// The parameter of the Curve.
    pub t: f64,
    /// The end of the range the place is, 0 for the start and 1 for the end, if any.
    pub end: Option<usize>,
    /// The lane of the Face it lies on, with the parameter of the lane's Edge there, if any.
    pub on: Option<(LanePos, f64)>,
}

/// What the two ends of the range of a Curve cut by a Face are ([`FaceAlgorithmsFaceRef::cuts`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RangeEnds {
    /// Two places of the Curve.
    Apart,
    /// One place of the Curve, at which it is cut: the Curve and its curve in the parameter plane repeat over the range.
    OnePlace,
    /// One point and no place of the Curve, which is closed, has no start and repeats over the range with its curve in
    /// the parameter plane: it runs on across it.
    NoPlace,
}

/// A stretch of a Curve on a Face with the places it ends at ([`FaceAlgorithmsFaceRef::cuts`]).
///
/// Invariant: from.t < to.t. Established by [`FaceAlgorithmsFaceRef::cuts`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceCut {
    /// Where it begins.
    pub from: CutPlace,
    /// Where it ends.
    pub to: CutPlace,
    /// The lane it runs along; empty for a stretch inside the Face.
    pub along: Option<LanePos>,
}

impl Crossing {
    /// Whether every Lane met here was hit in a point. The bounds of the crossing can still be apart
    /// where hits join at a Vertex or a stretch reaches a Curve end within tolerance.
    ///
    /// # Preconditions
    /// The spans are those of the original Curve intersections.
    ///
    /// # Returns
    /// True exactly when none of the Lane spans follows the boundary over an interval.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// O(number of Lane spans), no allocation.
    ///
    /// # Examples
    /// ```
    /// # fn inspect(hit: &pm_face_algorithms::Crossing) {
    /// if hit.in_a_point() {
    ///     assert!(hit.lanes.iter().all(|span| span.t0 == span.t1));
    /// }
    /// # }
    /// ```
    pub fn in_a_point(&self) -> bool {
        self.runs().next().is_none()
    }

    /// The Lane spans on which the Curve follows the boundary over an interval, in Curve order.
    /// Omits point incidences, including those at the Vertices between successive Lanes.
    ///
    /// # Preconditions
    /// The spans are those of the original Curve intersections.
    ///
    /// # Errors
    /// None.
    ///
    /// # Cost
    /// One pass over the Lane spans, no allocation.
    ///
    /// # Examples
    /// ```
    /// # fn inspect(hit: &pm_face_algorithms::Crossing) {
    /// for span in hit.runs() {
    ///     assert!(span.t0 < span.t1);
    /// }
    /// # }
    /// ```
    pub fn runs(&self) -> impl Iterator<Item = &LaneSpan> {
        self.lanes.iter().filter(|span| {
            pm_numerics::compare_exact(
                span.t1,
                span.t0,
                "the ends of a Lane span are equal by construction for a hit in a point",
            ) == std::cmp::Ordering::Greater
        })
    }
}

/// Where a line crosses the boundary of a solid ([`FaceAlgorithmsBodyRef::line_crossings`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LineCrossing {
    /// The parameter along the line; with its unit direction, the distance from its origin.
    pub t: f64,
    /// The face crossed.
    pub face: FaceId,
    /// The place in the face.
    pub uv: Vec2,
    /// Into or out of the material, or not decided.
    pub passage: Passage,
}

/// How a line passes the boundary of a solid at one crossing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Passage {
    /// Into the material: the line runs against the normal of the face.
    Enter,
    /// Out of the material: the line runs along the normal.
    Leave,
    /// Not decided within the tolerance: the place lies on the boundary of its face, the line grazes the surface there,
    /// or another crossing lies as near within the sum of their tolerances.
    Undecided,
}

/// Why the crossings of a line with a solid cannot be found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LineCrossingError {
    /// The line runs in the surface of this face over a stretch.
    InSurface(FaceId),
    /// The line cannot be intersected with the surface of this face, for this reason.
    IntersectionFailed(FaceId, IntersectionError),
}

/// A point where an edge pierces or touches a face, in the interior of both.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeFacePoint {
    /// The parameter of the edge.
    pub t: f64,
    /// The parameters on the surface of the face.
    pub uv: Vec2,
    /// The point.
    pub position: Vec3,
    /// Transversal: the edge pierces the face; tangential: it touches it.
    pub contact: Contact,
}

/// A piece of an edge that lies on the surface of a face and in the face.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeFaceSection {
    /// The start on the edge.
    pub t0: f64,
    /// The end on the edge.
    pub t1: f64,
    /// The curve of the edge on the surface of the face, in the parameter of the curve.
    pub pcurve: PCurve,
    /// The largest distance of the edge from the surface in the section.
    pub deviation: f64,
    /// The lane of the face on whose edge the section lies; empty in the interior of the face.
    pub along: Option<LanePos>,
}

impl EdgeFaceSection {
    /// The tolerance of the section: its stored deviation, at least the linear resolution, as for the sections of the
    /// geometric algorithms.
    ///
    /// # Cost
    /// O(1).
    pub fn tolerance(&self) -> f64 {
        floored_tolerance(self.deviation)
    }
}

/// The intersection of an edge with a face.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EdgeFaceIntersection {
    /// The points in the interior of edge and face, ascending by t.
    pub points: Vec<EdgeFacePoint>,
    /// The pieces of the edge on the surface and in the face, ascending by t0.
    pub sections: Vec<EdgeFaceSection>,
}

/// A piece of an intersection curve of two faces that lies in both.
#[derive(Clone, Debug, PartialEq)]
pub struct FacePiece {
    /// The curve.
    pub curve: Curve,
    /// On the surface of the first face (self), in the parameter of `curve`.
    pub pcurve_a: PCurve,
    /// On the surface of the second face.
    pub pcurve_b: PCurve,
    /// The start.
    pub t0: f64,
    /// The end.
    pub t1: f64,
    /// The points at its ends, indices into [`FaceIntersection::points`].
    pub ends: BranchEnds,
    /// Whether the faces cross or touch along it.
    pub contact: Contact,
    /// The largest deviation of the three curves.
    pub deviation: f64,
    /// The index of the known branch the piece is, empty for a computed one.
    ///
    /// Whoever passed the known branches already has them (in the boolean they are sections of edges that
    /// are or become edges), and must not turn them into edges a second time.
    pub known: Option<usize>,
}

impl FacePiece {
    /// The tolerance of the piece: its stored deviation, at least the linear resolution, as for the branches of the
    /// geometric algorithms.
    ///
    /// # Cost
    /// O(1).
    pub fn tolerance(&self) -> f64 {
        floored_tolerance(self.deviation)
    }
}

/// The pieces of the intersection curves of two faces that lie in both, with their end points.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FaceIntersection {
    /// The pieces.
    pub pieces: Vec<FacePiece>,
    /// The points of the intersection of the surfaces that are ends of pieces, points of `through` (with `hint` set),
    /// or points `Touching` in both faces (inside or on the boundary of each), in the order of the intersection of the
    /// surfaces.
    pub points: Vec<IntersectionPoint>,
    /// The regions the intersection of the surfaces left undecided, each beside one of the faces (see
    /// [`settle_uncertain`]): they fell away, and are kept to tell how often that happens.
    pub uncertain: Vec<UncertainRegion>,
}

/// A curve in which the surface of a face meets a plane, within the face ([`FaceAlgorithmsFaceRef::section`]).
///
/// Invariant: `pcurve` describes `curve` on the surface of the face within `deviation`; t0 < t1; a closed curve runs
/// over one period. Established by [`FaceAlgorithmsFaceRef::section`].
#[derive(Clone, Debug, PartialEq)]
pub struct FaceSection {
    /// The curve, in the plane.
    pub curve: Curve,
    /// On the surface of the face, in the parameter of `curve`.
    pub pcurve: PCurve,
    /// The start.
    pub t0: f64,
    /// The end.
    pub t1: f64,
    /// Whether the curve closes on itself: it has no ends.
    pub closed: bool,
    /// The largest deviation of the two curves.
    pub deviation: f64,
}

impl FaceSection {
    /// The tolerance of the curve: its deviation, at least the linear resolution, as for the pieces of two faces.
    ///
    /// # Cost
    /// O(1).
    pub fn tolerance(&self) -> f64 {
        floored_tolerance(self.deviation)
    }
}

/// What [`FaceAlgorithmsFaceRef::shares_surface`] reads of a face besides its surface and facing, each a pass over
/// its lanes, computed when first asked for and then kept: for many pairs with the same faces (merging along the
/// edges of a boolean, where the plate with a thousand holes meets every hole) once per face, and not at all for a
/// face whose pairs the definitions of the surfaces decide.
///
/// Invariant: the values of the face it was made from ([`FaceExtent::new`]), which cannot change while the extent
/// borrows the topology.
#[derive(Clone, Debug)]
pub struct FaceExtent<'w> {
    face: FaceRef<'w>,
    tolerance: OnceCell<f64>,
    /// The range in the parameter plane and the box in space over it.
    area: OnceCell<(Box2, Box3)>,
}

impl<'w> FaceExtent<'w> {
    /// The extent of `face`, nothing computed yet.
    ///
    /// # Cost
    /// O(1).
    pub fn new(face: FaceRef<'w>) -> FaceExtent<'w> {
        FaceExtent {
            face,
            tolerance: OnceCell::new(),
            area: OnceCell::new(),
        }
    }

    /// The largest tolerance of the edges of the face ([`FaceRef::largest_edge_tolerance`]).
    ///
    /// # Cost
    /// On the first call a pass over the lanes; then O(1).
    pub fn tolerance(&self) -> f64 {
        *self.tolerance.get_or_init(|| self.face.largest_edge_tolerance())
    }

    /// The range of the face in the parameter plane ([`pm_oriented_geometry::OrientedFaceRef::uv_box`]).
    ///
    /// # Cost
    /// On the first call of this or [`FaceExtent::space`] the layout of the face and the box of its surface over it;
    /// then O(1).
    pub fn uv(&self) -> Box2 {
        self.area().0
    }

    /// The box of the face in space ([`pm_oriented_geometry::OrientedFaceRef::space_box`]).
    ///
    /// # Cost
    /// As [`FaceExtent::uv`].
    pub fn space(&self) -> Box3 {
        self.area().1
    }

    /// The range and the box in space over it, which is that of the surface, so the layout is computed once.
    fn area(&self) -> (Box2, Box3) {
        *self.area.get_or_init(|| {
            let uv = self.face.uv_box();
            (uv, self.face.surface().bounding_box(uv))
        })
    }
}

/// The extension of [`FaceRef`].
pub trait FaceAlgorithmsFaceRef {
    /// Whether the point (u, v) of the surface lies in the face: `Boundary` if the point lies within the tolerance of
    /// an edge of the face, measured in space (the nearest lane, on equal distances the first); otherwise the signed
    /// crossings of the path from a reference point in the middle of the first lane to (u, v) with the lanes of every
    /// loop, shifted by the periods where they can reach the path: 0 is inside, −1 outside. A path through a vertex,
    /// touching or along a lane is retried from a reference point moved by [`CLASSIFY_RETRY_FRACTION`] of the lane.
    /// If every lane leaves the coarse paths degenerate, the crossings are resolved again with the spatial
    /// resolution divided by a bound of the surface's stretch over the face and the point, where that is finer.
    /// Without loops every point is inside.
    ///
    /// # Preconditions
    /// (u, v) lies in the domain of the surface ([`pm_geometry::SurfaceEval::domain`]): the surface is evaluated
    /// there. A place of the parameter plane that need not be a point of the surface, e.g. one beyond the box of the
    /// loops, is asked with [`FaceAlgorithmsFaceRef::try_lies_within_against`].
    ///
    /// # Errors
    /// None; a sum other than 0 and −1 (an overlapping face, an open loop) or degenerate paths after
    /// [`CLASSIFY_MAX_RETRIES`] moves are bugs ([`pm_errors::BugKind::Inconsistent`]).
    ///
    /// # Cost
    /// O(lanes × shifts by periods) intersections in the parameter plane, without allocation besides the results of
    /// the intersections. Only where all coarse paths fail, one Lipschitz bound of the surface and the paths again.
    fn classify(self, uv: Vec2) -> Containment;

    /// As [`FaceAlgorithmsFaceRef::classify`], with the lanes near the point and the paths found through `index`, for
    /// classifying many points in a face with many loops.
    ///
    /// # Preconditions
    /// `index` is built over this face, which has not changed since.
    ///
    /// # Cost
    /// Per path a query of the trees and the intersections with the lanes near it; one allocation per query and for
    /// the walk over the lanes nearest to the point.
    fn classify_with(self, uv: Vec2, index: &LaneIndex) -> Containment;

    /// As [`FaceAlgorithmsFaceRef::classify`], against the region the planned loops `loops` would bound on the surface
    /// of this face with its facing, instead of its own loops. Used before a face is split: which loops fall into which
    /// piece. Empty instead of a bug where every path to `uv` is degenerate or the crossings of one are inconsistent,
    /// as for a planned Face ([`FaceAlgorithmsPlannedFace::try_classify`]): the loops an operation plans may not bound
    /// an area, or cross one another.
    ///
    /// # Preconditions
    /// The edges of `loops` are created; every loop is a chain whose curves in the parameter plane are aligned.
    ///
    /// # Cost
    /// As [`FaceAlgorithmsFaceRef::classify`].
    fn try_classify_against(self, loops: &[LoopSpec], uv: Vec2) -> Option<Containment>;

    /// [`FaceAlgorithmsFaceRef::classify`], empty instead of a bug where every path to `uv` is degenerate or the
    /// crossings of one are inconsistent: for a caller that asks of a face whose loops it is rebuilding, which may
    /// cross one another until it is done.
    ///
    /// # Cost
    /// As for [`FaceAlgorithmsFaceRef::classify`].
    fn try_classify(self, uv: Vec2) -> Option<Containment>;

    /// Whether the region the planned loops `loops` would bound on the surface of this face with its facing lies within
    /// the box `reach` of the parameter plane, which holds them, so that a place beyond that box is outside the region
    /// without classifying it: true on a surface without periods where the place beyond the box, as far beyond its
    /// upper corner as the box is wide and high, lies outside the region. False where the region reaches beyond its
    /// loops (around a hole, without loops), where the surface has a period, and where the box is unbounded. Empty
    /// where every path to the place is degenerate (a region without area, whose paths run along its lanes) or the
    /// crossings of one are inconsistent (loops that cross one another). Used before
    /// a face is split: whether a loop beyond the box of the planned ones falls into the piece they bound is then
    /// decided by that box.
    ///
    /// The place is decided by the crossings of a path to it alone, as [`FaceAlgorithmsFaceRef::classify`] decides a
    /// point off the boundary, and the surface is not evaluated there: the place may lie beyond the domain of the
    /// surface, e.g. beyond the data of a blend surface, which end a strip beyond its face.
    ///
    /// # Preconditions
    /// As for [`FaceAlgorithmsFaceRef::try_classify_against`]; `reach` holds the curves of all lanes of `loops`
    /// ([`pm_oriented_geometry::OrientedFaceRef::spec_uv_box`]).
    ///
    /// # Cost
    /// On a surface without periods one classification without the search for the boundary in space; O(1) otherwise.
    fn try_lies_within_against(self, loops: &[LoopSpec], reach: Box2) -> Option<bool>;

    /// The distance from `p` to the trimmed face, if it is below `bound`: to the foot on the surface where that lies in
    /// the face, otherwise to the nearest edge. With `bound` at infinity this is the distance, e.g. to compare two
    /// shapes point by point.
    ///
    /// Only the nearest foot over the range of the face is asked ([`pm_geometric_algorithms::GeometricAlgorithmsSurface::project`]). Where it
    /// lies outside the trim and a farther stationary point of the distance lies inside, the result is that of the
    /// edges: an upper bound of the true distance. A point on the face is unaffected: its foot is itself.
    ///
    /// # Preconditions
    /// `bound` > 0.
    ///
    /// # Errors
    /// None. A foot whose classification is undecided counts as outside.
    ///
    /// # Cost
    /// A projection onto the surface; if it comes nearer than `bound` a classification and, off the face, a projection
    /// per lane.
    fn distance_below(self, p: Vec3, bound: f64) -> Option<f64>;

    /// The place at which the trimmed face comes nearest to `p`, with its distance, if that is below `bound`: what
    /// [`FaceAlgorithmsFaceRef::distance_below`] measures to. Of places of the boundary equally near, e.g. the end of
    /// one lane and the start of the next, the first in the order of the loops and their lanes.
    ///
    /// # Preconditions
    /// `bound` > 0.
    ///
    /// # Errors
    /// None. A foot whose classification is undecided counts as outside.
    ///
    /// # Cost
    /// That of [`FaceAlgorithmsFaceRef::distance_below`].
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::FacePlace;
    /// use pm_face_algorithms::prelude::*;
    /// use pm_geometry::{Curve, Frame, Line, Line2, PCurve, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{Vec2, Vec3};
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// // The square from (0, 0) to (1, 1) in the plane z = 0.
    /// let name = |k: u32| Name::numbered(None, Token::Extrude, k);
    /// let mut world = World::new();
    /// let sheet = world.add_body(BodyKind::Sheet, name(1));
    /// let shell = world.add_shell(sheet);
    /// let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(x, y)| Vec2::new(x, y));
    /// let vertices = corners.map(|c| world.add_vertex(Vec3::new(c.x, c.y, 0.0), None, None));
    /// let lanes = (0..4)
    ///     .map(|k| {
    ///         let (from, to) = (corners[k], corners[(k + 1) % 4]);
    ///         let along = Vec3::new(to.x - from.x, to.y - from.y, 0.0);
    ///         let curve = Curve::Line(Line::new(Vec3::new(from.x, from.y, 0.0), along));
    ///         let edge = world.add_edge(curve, 0.0, 1.0, Some(vertices[k]), Some(vertices[(k + 1) % 4]), None, None);
    ///         LaneSpec { edge, direction: Direction::Along, pcurve: PCurve::Line2(Line2::new(from, to - from)) }
    ///     })
    ///     .collect();
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let square = world.add_face(shell, plane, Facing::Outward, name(2), None, vec![LoopSpec { lanes }]);
    ///
    /// // Above its middle the place lies inside, beside it on the side that is nearest.
    /// let above = world.face(square).nearest_below(Vec3::new(0.5, 0.5, 2.0), f64::INFINITY).expect("any distance");
    /// assert_eq!((above.distance, above.at), (2.0, FacePlace::Inside(Vec2::new(0.5, 0.5))));
    /// let beside = world.face(square).nearest_below(Vec3::new(3.0, 0.25, 0.0), f64::INFINITY).expect("any distance");
    /// assert!(matches!(beside.at, FacePlace::Boundary(lane, t) if lane.index == 1 && t == 0.25));
    /// ```
    fn nearest_below(self, p: Vec3, bound: f64) -> Option<NearestPlace>;

    /// How deep the foot of `p` lies inside the face: the distance in space from the foot on the surface to the nearest
    /// edge of the face; 0 where the foot lies outside the face or on its boundary, infinite for a face without edges
    /// (a closed surface). With the distance of [`FaceAlgorithmsFaceRef::distance_below`] it tells a point over the
    /// interior of a face (its distance small against its depth) from one beside it.
    ///
    /// Only the nearest foot over the range of the face is asked, as for [`FaceAlgorithmsFaceRef::distance_below`].
    ///
    /// # Errors
    /// None. A foot whose classification is undecided counts as outside.
    ///
    /// # Cost
    /// A projection onto the surface and a classification; inside the face a projection onto every edge of it.
    fn depth_of_foot(self, p: Vec3) -> f64;

    /// A point (u, v) surely in the interior of the face, deterministic: the middle of the longest piece inside of a
    /// line of constant v through the face, at the middle of the range of v or else at the v of the middle of each
    /// lane, or else at the middles between consecutive ones of these levels and the ends of the range of v; without
    /// loops the middle of the range of the face.
    ///
    /// # Errors
    /// None; a face that no such line meets inside is narrower than the minimum size, a bug
    /// ([`pm_errors::BugKind::Inconsistent`]).
    ///
    /// # Cost
    /// Per line its intersections with the lanes and a classification per piece.
    fn inner_point(self) -> Vec2;

    /// Points (u, v) surely in the interior of the face, deterministic, the first that of
    /// [`FaceAlgorithmsFaceRef::inner_point`]: for a decision at a point of the face that one point may leave open,
    /// e.g. where it lies on the boundary of another body that the face only touches there. On the lines of constant
    /// v of that function, line by line, per line the middles of its pieces inside the face from the longest on, then
    /// likewise on lines of constant u; without loops the middle of the range of the face and the middles of its four
    /// quarters. Finite; empty only for a face narrower than the minimum size. A point may come again where a line of
    /// constant v and one of constant u cross in it.
    ///
    /// # Cost
    /// Lazy: per line its intersections with the lanes when its first point is asked, a classification per piece
    /// when it is its turn.
    fn inner_points(self) -> impl Iterator<Item = Vec2>;

    /// Points (u, v) all over the interior of the face, deterministic: on `lines` lines of constant v, evenly over the
    /// range of v, and on every piece of a line inside the face so many, evenly over it, that a line across the whole
    /// range of u has `lines` of them, at least one. For a statement about all of a face that is asked at places of it:
    /// the [`FaceAlgorithmsFaceRef::inner_points`] all lie in the middle of the face, and none near its corners. Empty
    /// for a face that no such line meets inside.
    ///
    /// # Preconditions
    /// `lines` > 0.
    ///
    /// # Cost
    /// An index of the lanes ([`LaneIndex::new`]). Then lazy: per line its intersections with the lanes and a
    /// classification per point of it when its first point is asked.
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::prelude::*;
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_oriented_geometry::prelude::*;
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// // A whole sphere about the origin: on two lines, one on either side of the equator, two points each.
    /// let mut world = World::new();
    /// let body = world.add_body(BodyKind::Solid, Name::numbered(None, Token::Body, 1));
    /// let shell = world.add_shell(body);
    /// let ball = Sphere::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 2.0);
    /// let name = Name::numbered(None, Token::Face, 1);
    /// let face = world.add_face(shell, Surface::Sphere(ball), Facing::Outward, name, None, vec![]);
    /// let heights: Vec<f64> = world.face(face).spread_points(2).map(|uv| world.face(face).point(uv).z).collect();
    /// assert_eq!(heights.len(), 4);
    /// assert_eq!(heights.iter().filter(|&&z| z > 1.0).count(), 2);
    /// ```
    fn spread_points(self, lines: usize) -> impl Iterator<Item = Vec2>;

    /// The places in [t0, t1] where `curve`, whose curve on the surface of the face is `pcurve`, meets the boundary
    /// of the face or lies on it for a while, ascending, with the transition: curve × curve in space against every
    /// lane whose edge comes near, with the tolerance `tol` of the curve plus that of the edge; hits at a vertex and
    /// hits along the boundary across a vertex joined; the sides decided by `classify` at the middles between the
    /// places (the missing side at an end of the range counting as the other one). Where a middle lies on the
    /// boundary, the curve lies on it from place to place (or to the end of the range), and the places beside the
    /// middle are one place along the boundary. The curve in space is taken beside `pcurve`, since the intersection
    /// is computed in space.
    ///
    /// # Preconditions
    /// `pcurve` describes `curve` on the surface over [t0, t1]; t0 ≤ t1; `tol` > 0.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if an intersection fails.
    fn crossings(
        self,
        curve: &Curve,
        pcurve: &PCurve,
        t0: f64,
        t1: f64,
        tol: f64,
    ) -> Result<Vec<Crossing>, IntersectionError>;

    /// The stretches of `curve` over [t0, t1] on the face, ascending and apart from one another only where the curve
    /// leaves the face or its kind changes: those inside, between the places where it meets the boundary
    /// ([`FaceAlgorithmsFaceRef::crossings`], with the tolerance `tol` of the curve), and those along the boundary. A
    /// place where the curve only touches the face, as short as the tolerances there, is none.
    ///
    /// # Preconditions
    /// As for [`FaceAlgorithmsFaceRef::crossings`].
    ///
    /// # Errors
    /// As for [`FaceAlgorithmsFaceRef::crossings`].
    ///
    /// # Cost
    /// The crossings and a classification per stretch between them.
    fn stretches(
        self,
        curve: &Curve,
        pcurve: &PCurve,
        t0: f64,
        t1: f64,
        tol: f64,
    ) -> Result<Vec<Stretch>, IntersectionError>;

    /// The stretches of `curve` over `range` that lie on the face, whose surface it lies on, ascending, with the places
    /// they end at: those inside it between the places where the curve meets the boundary
    /// ([`FaceAlgorithmsFaceRef::crossings`]), decided by their middles, each ending where it meets the lane there; and
    /// those along a lane, with that lane. Unlike [`FaceAlgorithmsFaceRef::stretches`] it says where on which edge a
    /// stretch ends, for the caller that splits the edges there. A stretch that ends at a place where the curve meets
    /// the boundary is none where it is no longer than `tol`: there the curve only passes the boundary. So the first
    /// place on the boundary is the start of the range where no stretch lies before it, and the last one its end where
    /// none lies after it.
    ///
    /// Where the curve and its curve in the parameter plane repeat over the range, its ends are one point, and a place
    /// on the boundary at one end is the place at the other ([`RangeEnds::OnePlace`]). Where they are moreover no place
    /// of the curve ([`RangeEnds::NoPlace`]), it is not cut there: the stretch after the last place on the boundary
    /// runs on across the end of the range to the first one, which it reaches a period later. Without a place on the
    /// boundary the stretch is the whole range, as otherwise.
    ///
    /// # Parameters
    /// - `curve`: the curve in space.
    /// - `pcurve`: the same curve in the parameter plane of the face, in the same parameter.
    /// - `range`: the start and the end of the range asked for.
    /// - `ends`: what the ends of the range are.
    /// - `tol`: the tolerance of the curve.
    ///
    /// # Returns
    /// The stretches, the end of one the start of the next where the curve goes on across a lane.
    ///
    /// # Preconditions
    /// Those of [`FaceAlgorithmsFaceRef::crossings`]; unless `ends` is [`RangeEnds::Apart`], both curves repeat over the
    /// range ([`pm_geometry::Curve::repeats_over`]).
    ///
    /// # Errors
    /// Those of [`FaceAlgorithmsFaceRef::crossings`], and [`IntersectionError::NotConverged`] where the length of a
    /// stretch cannot be measured.
    ///
    /// # Cost
    /// That of [`FaceAlgorithmsFaceRef::crossings`]; a length of the curve (in closed form on a line or a circle) per
    /// stretch that ends at a place on the boundary and per hit on the first and the last place, from the end of the
    /// range; a classification per stretch between the places.
    fn cuts(
        self,
        curve: &Curve,
        pcurve: &PCurve,
        range: (f64, f64),
        ends: RangeEnds,
        tol: f64,
    ) -> Result<Vec<FaceCut>, IntersectionError>;

    /// True if `curve` over [t0, t1], whose curve on the surface of the face is `pcurve`, has a point on the face:
    /// its middle on the face or on its boundary, or a place where it meets the boundary
    /// ([`FaceAlgorithmsFaceRef::crossings`], with the tolerance `tol` of the curve). A curve that meets no boundary
    /// lies wholly on one side of it, the side of its middle.
    ///
    /// # Preconditions
    /// As for [`FaceAlgorithmsFaceRef::crossings`].
    ///
    /// # Errors
    /// As for [`FaceAlgorithmsFaceRef::crossings`].
    ///
    /// # Cost
    /// One classification; where the middle lies outside, the crossings.
    fn meets(self, curve: &Curve, pcurve: &PCurve, t0: f64, t1: f64, tol: f64) -> Result<bool, IntersectionError>;

    /// Like [`FaceAlgorithmsFaceRef::meets`], omitting isolated hits on the boundary at the marked
    /// ends of the Curve range. The flags in `except` refer to `t0` and `t1`, respectively.
    /// The middle on the Face, interior crossings and intervals along a Lane always count.
    ///
    /// # Preconditions
    /// As for [`FaceAlgorithmsFaceRef::crossings`].
    ///
    /// # Errors
    /// As for [`FaceAlgorithmsFaceRef::crossings`].
    ///
    /// # Cost
    /// One classification, then for a middle outside the Face one pass over its crossings.
    fn meets_except_ends(
        self,
        curve: &Curve,
        pcurve: &PCurve,
        t0: f64,
        t1: f64,
        tol: f64,
        except: [bool; 2],
    ) -> Result<bool, IntersectionError>;

    /// The pieces of the intersection curves of this face (a) and `other` (b) that lie in both: the intersection of
    /// the surfaces within the ranges of both faces and the meet of their boxes grown by the tolerance, with the
    /// tolerance of the largest edge of both faces, with the hints `hints` ([`Hints`]): split at the points `through`,
    /// with the branches `known` taken over and the points of `touching` as places where the surfaces touch; every
    /// piece that is not known kept if it lies inside both faces, by its middle or, where that lies on the boundary of
    /// a face, by the first of a few more points along it that does not; a piece on the boundary of a face at all of
    /// those points that ends at a point of `through` dropped, it lies in the zone of the touch an edge found there; of
    /// the points those at the ends of the pieces, those of `through` and the points `Touching` in both faces
    /// ([`FaceIntersection::points`]).
    ///
    /// # Preconditions
    /// As for [`pm_geometric_algorithms::GeometricAlgorithmsSurface::intersect`]: the ends of an open known branch and
    /// the points of `touching` are indices into `through`.
    ///
    /// # Errors
    /// The errors of the intersection of the surfaces; [`IntersectionError::NotConverged`] at the middle of a piece
    /// that is no known branch, lies on the boundary of a face at all of those points and ends at no point of
    /// `through` (an edge the questions of lower dimension did not find on the other face, so that two answers
    /// contradict each other).
    fn intersect(self, other: FaceRef<'_>, hints: &Hints) -> Result<FaceIntersection, IntersectionError>;

    /// True if the rectangle `uv` of the parameter plane of the face, grown by the parameter length that covers `tol`
    /// in space ([`pm_geometry::Surface::grown_range`]), lies beside the face: no loop of the face meets it and one of
    /// its corners lies outside it. A face without loops has nothing beside it. What an intersection of the surface of
    /// the face leaves undecided in such a rectangle concerns nothing of the face.
    ///
    /// # Cost
    /// Per side of the rectangle an intersection with every lane whose box meets it, a containment per loop and one
    /// classification.
    fn lies_beside(self, uv: Box2, tol: f64) -> bool;

    /// The tolerance with which [`FaceAlgorithmsFaceRef::intersect`] intersects this face and `other` and decides
    /// whether they lie on each other: the largest tolerance of the edges of both plus the linear resolution. Points
    /// of their intersection within it of each other are one.
    ///
    /// # Cost
    /// O(lanes of both faces).
    fn intersection_tolerance(self, other: FaceRef<'_>) -> f64;

    /// The region over which [`FaceAlgorithmsFaceRef::intersect`] intersects the surfaces of this face (a) and `other`
    /// (b) with the hints `hints`: the ranges of both faces in their parameter planes, and in space the common part of
    /// the boxes of both faces, each grown by the tolerance of the pair
    /// ([`FaceAlgorithmsFaceRef::intersection_tolerance`]), or where that is empty the box of the points `through`
    /// grown by it. None where there is nothing to search: the boxes apart, and neither points nor known branches.
    ///
    /// # Cost
    /// The boxes of both faces in space and in their parameter planes, O(lanes).
    fn search_region(self, other: FaceRef<'_>, hints: &Hints) -> Option<SearchRegion>;

    /// Whether this face and `other` lie on each other in their common region, which the branches of `ring` bound:
    /// the largest distance of the surface of the smaller face from that of the other, over the points inside it whose
    /// projection lies inside the other, within the tolerance of the largest edge of both faces. The points are the
    /// samples of a grid over the box of the curves of `ring` on the face (grown to the poles the region reaches
    /// beyond a ring around a period), from the other face if the samples of the smaller find no common point, and
    /// the points next to the ring, the middles of the ways from the middle of each branch along its normal to the
    /// next crossing with the ring, which find a common region of any width. Between two analytic surfaces the
    /// samples come first and the points next to the ring where they find none; for any other surface the points
    /// next to the ring, whose ways meet the ring again or leave its box decide that there is no common region where
    /// none of them is a common point, and the samples verify a region they find.
    /// `Same` if their normals point the same way at the first such point, otherwise `Opposite`; empty if the
    /// distance exceeds the tolerance, if the ring encloses nothing (its curves on either face lie on one line of
    /// constant parameter, unless it goes around a period of a surface whose face reaches a pole beyond it: the
    /// region is then the cap up to the pole) or if the faces have no common point. `ring`: the pieces of the edges of either
    /// face lying on the other, with their curves on this face (`pcurve_a`) and on `other` (`pcurve_b`), as the
    /// known branches of [`FaceAlgorithmsFaceRef::intersect`]. `indices`: of this face and of `other`, built before,
    /// for classifying the samples; empty, then without. The measure cannot fail on the surfaces there are; where a
    /// surface needs a solver for the largest distance, the result becomes a `Result`.
    ///
    /// The ring, because the common region lies inside the box of its boundary, which can be a thin part
    /// of either face (two discs overlapping in a narrow lens) that the samples over a whole face step over.
    ///
    /// # Preconditions
    /// `ring` is not empty.
    ///
    /// # Cost
    /// Per sample over the box of the ring on the smaller face a projection onto the other; a classification in both
    /// faces only until the first common sample is found, then only for a sample farther than the tolerance (see
    /// [`pm_geometric_algorithms::GeometricAlgorithmsSurface::lying_at`]). A box per branch of the ring. Per branch of
    /// the ring two lines against the branches and a classification per point next to the ring, which for a surface
    /// that is not analytic come before the samples and spare them where the ring decides.
    fn coincidence(
        self,
        other: FaceRef<'_>,
        ring: &[IntersectionBranch],
        indices: [Option<&LaneIndex>; 2],
    ) -> Option<Orientation>;

    /// Whether this face and `other` lie on one surface and face the same way, so that they could be one face, e.g.
    /// two faces side by side across an edge after a boolean. Either both have the same surface (equal values) and
    /// the same facing, as the pieces of a split face; or the surfaces lie on each other by
    /// [`pm_geometric_algorithms::GeometricAlgorithmsSurface::lies_on`] over the region of both faces, with the tolerance with which the
    /// faces are intersected, and the normals of the faces point the same way there (the orientation of the surfaces
    /// combined with the facings). A pair whose definitions are two sets of points
    /// ([`pm_geometry::Surface::coincidence`], the special case of `lies_on` without a region) does not lie on each
    /// other, without asking about the region.
    ///
    /// Two planes, or two surfaces of revolution about a common axis whose profiles lie on each other, lie on each
    /// other everywhere, so the answer holds for the whole of both faces; other surfaces count as one only if they are
    /// equal. A pair missed so stays two faces where one would do, which is allowed.
    ///
    /// # Errors
    /// The errors of [`pm_geometric_algorithms::GeometricAlgorithmsSurface::lies_on`], only for a pair the
    /// definitions do not tell apart.
    ///
    /// # Cost
    /// O(1) for equal surfaces and for a pair without a closed form; otherwise a pass over the lanes of both faces for
    /// their tolerances and the comparison of the definitions, and only where that does not tell them apart or a
    /// direction decides it, the boxes of both faces from their lanes, and a closed form.
    fn shares_surface(self, other: FaceRef<'_>) -> Result<bool, IntersectionError>;

    /// [`FaceAlgorithmsFaceRef::shares_surface`] with the extents of this face and of `other`, which keep what they
    /// compute for the further pairs of a face.
    ///
    /// # Preconditions
    /// `extents` are those of this face and of `other` ([`FaceExtent::new`]).
    ///
    /// # Errors
    /// As [`FaceAlgorithmsFaceRef::shares_surface`].
    ///
    /// # Cost
    /// As [`FaceAlgorithmsFaceRef::shares_surface`], each part of an extent only once per face.
    fn shares_surface_with(self, other: FaceRef<'_>, extents: [&FaceExtent<'_>; 2]) -> Result<bool, IntersectionError>;

    /// How the face lies in the unbounded plane `plane`: [`Orientation::Same`] if it lies in it with its normal (out of
    /// the material) along the normal of the plane, [`Orientation::Opposite`] if against it, none if it does not lie
    /// in it: its surface is no plane, or a plane apart from `plane` or across it. Lying in it is decided as for
    /// [`FaceAlgorithmsFaceRef::shares_surface`], within the largest tolerance of the edges of the face plus the linear
    /// resolution, over the extent of the face. E.g. which of the pieces of a tool cut by a body still touch the plane
    /// the tool starts at.
    ///
    /// # Parameters
    /// - `plane`: the unbounded plane, with the normal of its frame.
    ///
    /// # Returns
    /// The orientation of the normal of the face against that of the plane where the face lies in it; none otherwise.
    ///
    /// # Cost
    /// O(1) for a face on another surface; otherwise the extent of the face (two passes over its lanes) and the closed
    /// form of two planes.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_face_algorithms::prelude::*;
    /// use pm_geometric_algorithms::Orientation;
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame, Plane, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// // A disc of radius 2 in the plane z = 3, its normal up.
    /// let mut world = World::new();
    /// # let name = Name::numbered(None, Token::Extrude, 1);
    /// let frame = Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
    /// let plane = Plane::new(frame);
    /// # let body = world.add_body(BodyKind::Sheet, name.clone());
    /// # let shell = world.add_shell(body);
    /// # let rim = Curve::Circle(Circle::new(frame, 2.0));
    /// # let edge = world.add_edge(rim, 0.0, TAU, None, None, None, None);
    /// # let (pcurve, _) = world.edge(edge).curve().on_plane(&plane, 0.0, TAU);
    /// # let lanes = vec![LaneSpec { edge, direction: Direction::Along, pcurve }];
    /// let disc = world.add_face(shell, Surface::Plane(plane), Facing::Outward, name, None, vec![LoopSpec { lanes }]);
    ///
    /// // Any plane z = 3 holds it, along its normal or against it; z = 4 does not.
    /// let at = |z: f64, normal: Vec3| {
    ///     Plane::new(Frame::new(Vec3::new(7.0, 1.0, z), normal, Vec3::X).expect("not parallel"))
    /// };
    /// assert_eq!(world.face(disc).lies_in_plane(&at(3.0, Vec3::Z)), Some(Orientation::Same));
    /// assert_eq!(world.face(disc).lies_in_plane(&at(3.0, -Vec3::Z)), Some(Orientation::Opposite));
    /// assert_eq!(world.face(disc).lies_in_plane(&at(4.0, Vec3::Z)), None);
    /// ```
    fn lies_in_plane(self, plane: &Plane) -> Option<Orientation>;

    /// The curves in which the surface of the face meets `plane`, within the face, in no particular order: the
    /// intersection of the surfaces over the range of the face, with the tolerance of the largest edge of the face,
    /// split at the places where an edge of the face pierces the plane or lies in it, each branch kept where it lies
    /// inside the face. A branch that lies along the boundary of the face (an edge in the plane) is no cut: the edge is
    /// the answer there. Empty for a face the plane does not reach, and for a face that lies in the plane.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] where an intersection fails, or a region the intersection of the surfaces
    /// leaves undecided lies in the face ([`settle_uncertain`]).
    ///
    /// # Cost
    /// The intersection of the surface of the face with the plane, one intersection of an edge with the plane per
    /// edge, a classification per branch.
    fn section(self, plane: &Plane) -> Result<Vec<FaceSection>, IntersectionError>;

    /// The boundary chains of the Face in its parameter plane, in the order round its loop, each a chain of pieces (the
    /// curve of a lane over the range of its edge, run as the lane runs). One loop is cut at its four corners, told
    /// from the kinks within a side by how far the edges turn at each vertex ([`pm_geometry::square_corners`]); the
    /// first side begins at the first corner after the start of the Loop. Two Loops with zero winding and without a
    /// corner give the two closed chains in their traversal order. For two winding Loops of one Lane each (the rings of
    /// a tube), the first ring, the segment of the parameter plane to the start of the second, the second ring and the
    /// segment back. What SubD From Faces and the sides map of a Freeform take.
    ///
    /// The pieces of a side follow each other within the tolerances of the vertices between them. A side may have
    /// kinks: whoever fits it decides whether to follow them or to round them.
    ///
    /// # Returns
    /// Four sides or two closed rims.
    ///
    /// # Errors
    /// [`NoSides`]: why the Face has neither.
    ///
    /// # Cost
    /// Two derivatives per vertex of the loop; a clone of every curve in the parameter plane.
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::prelude::*;
    /// use pm_geometry::{Curve, Frame, Line, Plane, Surface};
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// // The square [0, 2]² of the plane z = 0 as a sheet of one face, its edges lines between its corners.
    /// let mut world = World::new();
    /// # let name = Name::numbered(None, Token::Extrude, 1);
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// let corners = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    /// # let body = world.add_body(BodyKind::Sheet, name.clone());
    /// # let shell = world.add_shell(body);
    /// # let vertices = corners.map(|p| world.add_vertex(p, None, None));
    /// let lanes = (0..4)
    ///     .map(|k| {
    ///         let (a, b) = (corners[k], corners[(k + 1) % 4]);
    ///         let line = Curve::Line(Line::new(a, (b - a).normalized().expect("apart")));
    /// #       let edge = world.add_edge(line, 0.0, 2.0, Some(vertices[k]), Some(vertices[(k + 1) % 4]), None, None);
    /// #       let (pcurve, _) = world.edge(edge).curve().on_plane(&plane, 0.0, 2.0);
    ///         LaneSpec { edge, direction: Direction::Along, pcurve }
    ///     })
    ///     .collect();
    /// let square = world.add_face(shell, Surface::Plane(plane), Facing::Outward, name, None, vec![LoopSpec { lanes }]);
    ///
    /// // Four sides of one edge each, the lanes of the loop in its order.
    /// let sides = world.face(square).sides().expect("four corners");
    /// assert_eq!(sides.len(), 4);
    /// assert!(sides.iter().all(|side| side.len() == 1));
    /// assert_eq!(world.face(square).side_lanes().concat().len(), 4);
    /// ```
    fn sides(self) -> Result<Vec<Vec<SidePiece>>, NoSides>;

    /// The lanes of the pieces of [`FaceAlgorithmsFaceRef::sides`] of a face of one loop cut at four corners, in the
    /// same order. Empty for any other face, the tube included, whose segments are no lanes.
    ///
    /// # Cost
    /// Two derivatives per vertex of the loop.
    fn side_lanes(self) -> Vec<Vec<LaneId>>;

    /// The lanes of the only loop of the face cut at the four vertices `corners`, whatever their order: four sides of
    /// lanes in the order they run, the first behind the first corner the loop comes to. For a face whose loop has more
    /// or fewer than four corners by [`FaceAlgorithmsFaceRef::side_lanes`]. Empty for a face of more loops and where
    /// the loop does not come through four of the vertices.
    ///
    /// # Cost
    /// O(lanes of the face).
    fn side_lanes_at(self, corners: [VertexId; 4]) -> Vec<Vec<LaneId>>;
}

/// The extension of [`VertexRef`].
pub trait FaceAlgorithmsVertexRef {
    /// The parameter of the point of `edge` nearest to the vertex, if it lies at most the sum of the tolerances of
    /// vertex and edge away and in the interior of the edge: not within the tolerances of the vertex and an end vertex
    /// of the edge from that end (the comparison of the vertices finds that place).
    fn on_edge(self, edge: EdgeRef<'_>) -> Option<f64>;

    /// The parameters of the point of the surface of `face` nearest to the vertex (over the range of the face), if it
    /// lies at most the tolerance of the vertex plus the linear resolution away and inside the face. None at once for a
    /// vertex that coincides with a corner of the face, within the tolerances of both: it lies on the rim.
    ///
    /// # Cost
    /// O(lanes of the face) for the corners; otherwise a projection onto the surface and the classification of the
    /// point against the loops.
    fn on_face(self, face: FaceRef<'_>) -> Option<Vec2>;

    /// How a run through the edge `arriving` that ends at the vertex goes on through the edge `leaving`, which starts
    /// there: tangent, a corner or back, by the rule of joints within the tolerance of the vertex
    /// ([`pm_geometry::ChainPiece::joint_with`]).
    ///
    /// # Parameters
    /// - `arriving`: an edge and the direction in which it is run, ending at the vertex.
    /// - `leaving`: an edge and the direction in which it is run, starting at the vertex.
    ///
    /// # Preconditions
    /// The runs end and start at the vertex.
    ///
    /// # Cost
    /// Two derivatives and the lengths of both edges.
    fn joint(self, arriving: (EdgeRef<'_>, Direction), leaving: (EdgeRef<'_>, Direction)) -> JointKind;

    /// The only run through an edge of the vertex that leaves it and continues the run `arriving` tangentially; none
    /// where none does or several do.
    ///
    /// # Preconditions
    /// The edge of `arriving` run in its direction ends at the vertex.
    ///
    /// # Cost
    /// A joint per edge of the vertex.
    fn continuation(self, arriving: (EdgeRef<'_>, Direction)) -> Option<(EdgeId, Direction)>;
}

/// The extension of [`EdgeRef`].
pub trait FaceAlgorithmsEdgeRef {
    /// The tangent chain of the edge: the edge and, from each of its ends on, the edges that continue it tangentially
    /// where exactly one does ([`FaceAlgorithmsVertexRef::continuation`]), until the chain ends at a corner, a free end
    /// or a branch, runs into itself or closes. In the order of the chain, from the end it reaches against the
    /// direction of the edge to the one it reaches along it; a closed chain from the edge on. A ring edge is its own
    /// chain.
    ///
    /// # Cost
    /// Per edge of the chain the joints at its vertex.
    fn tangent_chain(self) -> Vec<EdgeId>;

    /// The side to which the edge opens at t for what reaches `size` beside it: the radius of a round, the distance of
    /// an offset. By the angle of its [opening](FaceAlgorithmsEdgeRef::opening) its faces part over that size by angle
    /// times size. Where that is no more than an edge may be off ([`MAX_LOCAL_TOL`](pm_numerics::MAX_LOCAL_TOL)), the
    /// edge has no side and is `Smooth`: a band on it would be narrower than an edge is known, and the sign of so small
    /// an angle may be the noise of the normals. Otherwise it is `Convex` or `Concave`, with the angle.
    ///
    /// The one place where a side is told from the normals of the faces.
    ///
    /// # Parameters
    /// - `size`: how far what is made at the edge reaches beside it, in mm.
    ///
    /// # Preconditions
    /// Those of [`FaceAlgorithmsEdgeRef::opening`]; `size` is finite and not negative.
    ///
    /// # Cost
    /// That of [`FaceAlgorithmsEdgeRef::opening`].
    fn convexity(self, t: f64, size: f64) -> Convexity;

    /// The opening of the edge at t: the angle by which its faces turn against each other about the edge, seen along
    /// its tangent, with a sign. It is positive where the direction into the first face points against the normal of
    /// the second (the faces bend outwards), negative where it points with it (inwards), and 0 where the edge is stored
    /// as smooth or the faces do not turn across it within the angular resolution. Where the normals are opposite, a
    /// crack is negative and a knife positive ([`FaceAlgorithmsEdgeRef::cusp_at`]), and faces that do not part from
    /// each other at all are taken as a knife. Where the curve of the edge stands still it has no direction to turn
    /// about: the whole angle between the normals is taken there, as positive.
    ///
    /// Where the edge lies on the intersection of its faces, both normals are perpendicular to it, and the opening is
    /// the whole angle between them. An edge that both faces hold within its tolerance only can lie beside that
    /// intersection. There the faces also part along it: the gap between them grows from one place of the edge to the
    /// next, and their normals lean against each other along the edge by the slope of that gap. That lean opens no
    /// wedge about the edge, and a ball that rolls along it finds its contact points no farther apart across it. So it
    /// counts neither for the size of the opening nor for its sign: near a place where the faces become tangent it can
    /// be the larger part of the angle between the normals, which does not go through 0 there.
    ///
    /// Along an edge whose faces cross each other's tangent plane the opening changes its sign where they are tangent
    /// across it, and a root search finds that place on it. It is a measured value: whoever asks for the side of the
    /// edge asks [`FaceAlgorithmsEdgeRef::convexity`], which knows from which angle on the sign means something.
    ///
    /// # Preconditions
    /// The edge has two lanes in different faces.
    ///
    /// # Cost
    /// The normals of both faces and the tangent of the edge; where the normals are opposite, also the second
    /// derivatives of the faces.
    fn opening(self, t: f64) -> f64;

    /// The side to which the edge opens in the middle of its range, by parameter, over its own extent, the diagonal of
    /// its box ([`FaceAlgorithmsEdgeRef::convexity`]): for whoever makes nothing of a size at it. It speaks for the
    /// whole edge where its faces open the same way all along it; an edge that changes between convex and concave opens
    /// the other way elsewhere.
    ///
    /// # Preconditions
    /// The edge has two lanes in different faces.
    ///
    /// # Cost
    /// That of [`FaceAlgorithmsEdgeRef::convexity`].
    fn middle_convexity(self) -> Convexity;

    /// Where along the edge its faces turn least against each other, and by how much there: the angle by which they
    /// turn across it, whichever way the edge opens ([`FaceAlgorithmsEdgeRef::convexity`]).
    ///
    /// The angle is asked at `samples` places at equal steps of the parameter, the two ends of the edge among them.
    /// Beside every place that is no higher than its neighbours, on a ring also across the place where it closes, the
    /// least angle is sought between those neighbours ([`Extremum`](pm_numerics::Extremum)). A dip that lies between
    /// two places and shows in neither is not found.
    ///
    /// # Parameters
    /// - `samples`: how many places are asked before the search between them.
    ///
    /// # Returns
    /// The parameter and the angle in [0, π] there; of places with the same angle the first.
    ///
    /// # Preconditions
    /// `samples` ≥ 2; the edge has two lanes that form no slit.
    ///
    /// # Cost
    /// `samples` openings; where they differ, some 30 more per place that is no higher than its neighbours.
    fn least_turn(self, samples: usize) -> (f64, f64);

    /// The wedge between the two faces of the edge at t where they are tangent there with opposite normals: whether the
    /// material between them has no angle or the empty space. The tangent planes do not tell the two apart, the
    /// normal curvatures across the edge do.
    ///
    /// # Parameters
    /// - `t`: the parameter on the edge.
    /// - `tol`: the distance over the size of the edge up to which its faces count as opposite and as not parting from
    ///   each other.
    ///
    /// # Returns
    /// Empty where the normals are not opposite, where the faces do not part within the size of the edge, at a pole,
    /// and for an edge without two lanes.
    ///
    /// # Cost
    /// The normals and the second derivatives of both faces.
    fn cusp_at(self, t: f64, tol: f64) -> Option<Cusp>;

    /// The parameter of the edge at its vertex `v` and the direction of the edge there, a unit vector pointing away
    /// from `v` along the edge: the direction in which the surfaces of its two faces cross there, n_a × n_b at the
    /// points of its lanes (the normals [`FaceAlgorithmsEdgeRef::convexity`] reads the opening from), with the sense of
    /// the tangent of its curve. The tangent of the curve itself ([`EdgeRef::leaving`], normalized) only where the faces
    /// give no direction: at an edge with one lane or more than two, a slit, an edge stored as smooth, and where the
    /// normals of the faces do not resolve the angle between them. They resolve it where its sine s is certainly larger
    /// than the uncertainty of the normals: their rounding, and their turn (the largest principal curvatures of both
    /// surfaces) over the distance 2τ / s from the line where the surfaces cross at which the tolerance τ of the edge
    /// holds the points of its lanes. The faces are tangent or nearly so where they do not, s² below about twice the
    /// tolerance times those curvatures.
    ///
    /// The one place this direction is computed: every decision that compares directions of edges at a vertex reads
    /// it. The faces of two edges that continue each other at a vertex are the same or tangent there, and their
    /// directions are read from the same normals, whose errors are common to both; a curve whose end is no node of its
    /// data (a traced intersection cut where it crosses another edge) carries a noise in its end tangent of its own,
    /// which does not depend on any lever.
    ///
    /// Empty direction where the tangent of the curve vanishes, so that no sense is known.
    ///
    /// # Preconditions
    /// `v` is a vertex of the edge; for an edge whose both ends lie at `v` the start counts.
    ///
    /// # Cost
    /// One derivative of the curve; for an edge with two lanes in two faces that is not stored as smooth, also the
    /// second derivatives of both surfaces.
    fn direction_at(self, v: VertexId) -> (f64, Option<Vec3>);

    /// The parameter of the edge at its end (t1) if `at_end`, at its start (t0) otherwise, and the direction of the
    /// edge there pointing away from that end along the edge, as [`FaceAlgorithmsEdgeRef::direction_at`] reads it at
    /// the vertex there: also for each end of an edge whose both ends lie at one vertex, where the vertex does not tell
    /// the ends apart, and for a ring.
    ///
    /// # Cost
    /// That of [`FaceAlgorithmsEdgeRef::direction_at`].
    fn direction_at_end(self, at_end: bool) -> (f64, Option<Vec3>);

    /// Whether the faces of the edge join tangentially at t for what reaches `size` beside it, the one test of
    /// smoothness at a place: the edge is stored as smooth ([`EdgeRef::is_smooth`]), or it has two lanes that form no
    /// slit and no side over that size ([`FaceAlgorithmsEdgeRef::convexity`] is `Smooth`). False for an edge with one
    /// lane and for a slit, which join no two sides.
    ///
    /// The stored flag proves the join along the whole edge, set by the operation that built it. An operation that
    /// cannot prove a join leaves it unset (a side edge of a loft along a guide, whose faces are moved onto the guide
    /// one by one; the edges of a boolean or of an import), and there the geometry at t decides.
    ///
    /// # Cost
    /// O(1) for an edge stored as smooth; otherwise two normals.
    fn joins_smoothly_at(self, t: f64, size: f64) -> bool;

    /// Whether the faces of the edge join tangentially along the whole edge, measured: the edge is stored as smooth
    /// ([`EdgeRef::is_smooth`]), or it has two lanes that form no slit, and at each of `samples` places at equal steps
    /// of its parameter, its two ends among them, the normals of its faces point the same way within the tolerance of
    /// the edge over the extent of both faces (angle times lever, [`pm_numerics::Vec3::is_same_direction_within`]).
    /// False for an edge with one lane or more than two and for a slit.
    ///
    /// The lever is the diagonal of the box around the two faces: by that angle they deviate from one tangential
    /// surface over their whole size. The answer is therefore a property of the body, the same for whoever asks, and
    /// may be stored as the flag of the edge. [`FaceAlgorithmsEdgeRef::joins_smoothly_at`] asks at one place for the
    /// size of what is made there, which is mostly far below that of the faces.
    ///
    /// Faces that open between two of the places and close again are taken for smooth.
    ///
    /// # Preconditions
    /// `samples` ≥ 2.
    ///
    /// # Cost
    /// O(1) for an edge stored as smooth. Otherwise two normals and three points of the curve for an edge whose faces
    /// open at its start over its own reach, which every sharp edge of a model does; for the others the boxes of
    /// both faces and two normals per place up to the first where the faces open.
    fn joins_smoothly_along(self, samples: usize) -> bool;

    /// Curve × curve over the ranges of both edges with the sum of their tolerances. Points at an end of either edge
    /// fall away (the vertex questions find them): within the sum of the tolerance of the end vertex and that of the
    /// other edge, and a crossing or a touch whose zone holds an end vertex that lies on the other edge. The zone is
    /// the stretch over which the curves stay within the width of the meeting at the vertex, the sum of the
    /// tolerances of the edges and twice that of the vertex (the end of the edge and the place of the other that the
    /// vertex lies on may lie that far apart): that of a crossing by the angle of the curves, that of a touch by their
    /// curvatures. Sections stay whole, also where they end at a vertex.
    ///
    /// # Errors
    /// As for [`pm_geometric_algorithms::GeometricAlgorithmsCurve::intersect_curve`].
    fn intersect_edge(self, other: EdgeRef<'_>) -> Result<CurveIntersection, IntersectionError>;

    /// Where the curve of the edge meets itself over the range of the edge, within twice its tolerance, the sum for its
    /// two places. The joint of a closed edge or a ring is no such place, nor is a meeting at an end vertex of the
    /// edge, within its tolerance and that of the edge (the vertex question finds it).
    ///
    /// # Returns
    /// The points and sections as [`pm_geometric_algorithms::GeometricAlgorithmsCurve::self_crossings`] gives them,
    /// both parameters on the edge; none for a line, and for a circle and an ellipse within a period.
    ///
    /// # Errors
    /// As for [`pm_geometric_algorithms::GeometricAlgorithmsCurve::self_crossings`].
    ///
    /// # Cost
    /// That of [`pm_geometric_algorithms::GeometricAlgorithmsCurve::self_crossings`]: nothing for an analytic curve,
    /// one cone for a NURBS curve whose control points run forward along one direction.
    fn self_crossings(self) -> Result<CurveIntersection, IntersectionError>;

    /// True if every crossing of the curves of the edge and `other` lies in the zone of the crossing at the one vertex
    /// they share, so that [`FaceAlgorithmsEdgeRef::intersect_edge`] keeps no transversal point: decided by the cones
    /// of the tangents the curves store ([`pm_geometry::CurveEval::hull_tangent_cone`]), without intersecting them.
    /// False where the cones do not decide, which says nothing about a crossing.
    ///
    /// The rule: the edges share exactly one vertex V, each at one of its ends only, and their cones, turned to point
    /// away from V, are narrower than π/2 and lie at least the angle φ₀ > 0 apart ([`pm_geometry::NormalCone::angles_to`]).
    /// A cone narrower than π/2 holds every sum of its directions, so a(t) − a_V lies in the cone of the edge, a_V the
    /// point of its curve at V, and b(s) − b_V in that of `other`. Two vectors at least φ₀ apart differ by at least
    /// sin(min(φ₀, π/2)) times the longer one, so where the curves come within the sum tol of the tolerances of the
    /// edges, both points lie within r = max(|a_V − V|, |b_V − V|) + (tol + |a_V − b_V|) / sin(min(φ₀, π/2)) of V.
    /// The curves cross there at an angle between the least and the largest angle of the cones, whose sine is at most
    /// s₁, that of the angle among them nearest π/2; the zone of a crossing at V reaches at least w / s₁, w the width
    /// of the meeting at V (the sum of tol and twice the tolerance of V). Where r lies within it and the end of one
    /// edge lies on V within the tolerances of V and of that edge, every crossing is the one at V.
    ///
    /// # Cost
    /// Two hull tangent cones, the points of both curves at V, an angle and two sines; no intersection.
    fn crosses_only_at_shared_vertex(self, other: EdgeRef<'_>) -> bool;

    /// Whether `section`, over which the edge and `other` lie on each other within the sum of their tolerances, is only
    /// their departure from a vertex the two share. Two edges that leave a vertex along one tangent lie on each other
    /// up to where their curvatures part them (the tip of a crescent): that stretch belongs to the vertex, as a touch
    /// there does. A stretch over which they lie on each other before they part does not: it is long against the slope
    /// at which it ends.
    ///
    /// # Preconditions
    /// `section` is a section of the intersection of the edge with `other`, in that order
    /// ([`FaceAlgorithmsEdgeRef::intersect_edge`]).
    ///
    /// # Cost
    /// Two points of the curve of the edge and a tangent of each curve.
    fn leaves_shared_vertex_along(self, other: EdgeRef<'_>, section: &CurveOverlap) -> bool;

    /// The curve of the edge against the surface of `face` over its range, with the tolerance of the edge plus the
    /// linear resolution, trimmed with the face: points kept inside the face and away from the ends of the edge;
    /// sections split at their crossings with the boundary, the pieces along a lane marked with it, the pieces between
    /// kept where they lie inside. The faces of the edge carry it with the curves of its lanes
    /// ([`pm_geometric_algorithms::GeometricAlgorithmsCurve::intersect_surface_knowing`]): where `face` lies on the
    /// surface of one of them, the curve of that lane is the section.
    ///
    /// # Errors
    /// As for [`pm_geometric_algorithms::GeometricAlgorithmsCurve::intersect_surface`] and
    /// [`FaceAlgorithmsFaceRef::crossings`].
    fn intersect_face(self, face: FaceRef<'_>) -> Result<EdgeFaceIntersection, IntersectionError>;

    /// [`FaceAlgorithmsEdgeRef::intersect_face`] for an edge that may share vertices with the face, where the question
    /// is whether the two meet anywhere else. The part that belongs to a shared vertex reaches along the edge by the
    /// smallest size of a feature ([`pm_numerics::MIN_FEATURE_FACTOR`]) at the width of the meeting there: the
    /// tolerance of the edge, the linear resolution and twice the tolerance of the vertex. What a fitted curve does
    /// closer to its end than that is no place of its own. An edge that leaves the vertex along the face lies on it
    /// farther than that, up to where the two part, and that stretch belongs to the vertex as well; one over which the
    /// edge lies in the face before it turns off from it does not.
    ///
    /// The part beyond the shared vertices is tried to be proven apart from the face
    /// ([`pm_geometric_algorithms::EnclosedSurface::is_apart_from_curve`]), and the whole edge is intersected, where
    /// that does not converge the part beyond the shared vertices alone. The proof comes first; between an analytic
    /// curve and an analytic surface, whose closed form costs less, it is asked only for what the intersection found or
    /// left undecided.
    ///
    /// # Parameters
    /// - `face`: the face, which the edge does not bound, enclosed: what is enclosed for one edge serves the next.
    ///
    /// # Returns
    /// The points and sections as [`FaceAlgorithmsEdgeRef::intersect_face`] has them, of the whole edge or of what lies
    /// beyond the shared vertices; none where that is proven apart, and for an edge no longer than what those reach.
    ///
    /// # Errors
    /// As for [`FaceAlgorithmsEdgeRef::intersect_face`]; [`IntersectionError::NotConverged`] only for a place beyond
    /// the shared vertices, or where the edge shares none.
    ///
    /// # Cost
    /// The proof, and where it does not decide, that of [`FaceAlgorithmsEdgeRef::intersect_face`] as well, twice where
    /// the first does not converge; between analytic partners mostly that of the closed form alone.
    fn intersect_face_beyond_shared_vertices(
        self,
        face: &mut EnclosedFace<'_>,
    ) -> Result<EdgeFaceIntersection, IntersectionError>;

    /// The stretch [t0, t1] of the edge as a section on `face`, where it lies on the surface within the tolerances over
    /// all of it and inside the face.
    ///
    /// [`FaceAlgorithmsEdgeRef::intersect_face`] tells of the whole edge how it meets the face: an edge that touches a
    /// round, or crosses it at a flat angle, has a point there, although it stays within the tolerance of the round on
    /// a stretch about it. Whoever knows two places at which the edge meets the face asks here whether it lies on the
    /// face between them.
    ///
    /// # Returns
    /// The section over exactly [t0, t1], in the interior of the face (`along` empty). Empty where the stretch leaves
    /// the tolerance of the surface or the face, where it only passes through the surface within the tolerance (its
    /// ends and its middle have one foot there), and where it runs along the boundary of the face, which the question
    /// of the edge against the edges of the face answers.
    ///
    /// # Preconditions
    /// t0 < t1, in the domain of the curve; the edge meets no edge and no vertex of the face between them: the sides of
    /// the boundary are asked at single places of the stretch.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] where the curve on the surface cannot be fitted.
    ///
    /// # Cost
    /// A projection onto the surface and a classification; for a stretch that lies on the face at its middle two more
    /// projections, the fit of its curve on the surface and the measure of its distance
    /// ([`pm_geometric_algorithms`]).
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_face_algorithms::prelude::*;
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame, Line, Plane, Surface};
    /// # use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// // A disc of radius 2 in the plane z = 0, and a line in that plane that runs through it from x = −5 to 5.
    /// let mut world = World::new();
    /// # let name = Name::numbered(None, Token::Extrude, 1);
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let plane = Plane::new(frame);
    /// # let body = world.add_body(BodyKind::Sheet, name.clone());
    /// # let shell = world.add_shell(body);
    /// # let rim = Curve::Circle(Circle::new(frame, 2.0));
    /// # let edge = world.add_edge(rim, 0.0, TAU, None, None, None, None);
    /// # let (pcurve, _) = world.edge(edge).curve().on_plane(&plane, 0.0, TAU);
    /// # let lanes = vec![LaneSpec { edge, direction: Direction::Along, pcurve }];
    /// let disc = world.add_face(shell, Surface::Plane(plane), Facing::Outward, name, None, vec![LoopSpec { lanes }]);
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let ends = [-5.0, 5.0].map(|x| Some(world.add_vertex(Vec3::new(x, 0.0, 0.0), None, None)));
    /// let edge = world.add_edge(line, -5.0, 5.0, ends[0], ends[1], None, None);
    ///
    /// // Between two places in the disc the line lies on it, beyond its rim it does not.
    /// let section = world.edge(edge).section_over(world.face(disc), -1.0, 1.5)?.expect("it lies on the disc");
    /// assert_eq!((section.t0, section.t1), (-1.0, 1.5));
    /// assert!(world.edge(edge).section_over(world.face(disc), 3.0, 4.0)?.is_none());
    /// # Ok::<(), pm_geometric_algorithms::IntersectionError>(())
    /// ```
    fn section_over(self, face: FaceRef<'_>, t0: f64, t1: f64) -> Result<Option<EdgeFaceSection>, IntersectionError>;

    /// The intersection of the curve of the edge over [t0, t1] with `surface` over `uv`, untrimmed, knowing that the
    /// faces of the edge carry it with the curves of its lanes
    /// ([`pm_geometric_algorithms::GeometricAlgorithmsCurve::intersect_surface_knowing`]): where `surface` is the
    /// surface of one of them, the curve of that lane is the section, not a fit (and on a procedural surface, which has
    /// no inverse to fit on, the only section there is). The topology knows on which surfaces the curve of an edge
    /// lies; the curve does not.
    ///
    /// # Parameters
    /// - `surface`: the surface to intersect with.
    /// - `t0`: the start of the range of the curve.
    /// - `t1`: the end of the range.
    /// - `uv`: the range of the parameters of `surface` to search.
    /// - `tol`: the tolerance of the intersection, in mm.
    ///
    /// # Returns
    /// The points and sections, as [`pm_geometric_algorithms::GeometricAlgorithmsCurve::intersect_surface`] gives them.
    ///
    /// # Preconditions
    /// [t0, t1] lies in the domain of the curve of the edge and of the curves of its lanes, within the parameter
    /// resolution (a curve of an intersection ends with its data, and a continuation beyond them is a curve of its
    /// own); those of [`pm_geometric_algorithms::GeometricAlgorithmsCurve::intersect_surface`].
    ///
    /// # Errors
    /// As for [`pm_geometric_algorithms::GeometricAlgorithmsCurve::intersect_surface`].
    ///
    /// # Cost
    /// That of the intersection; the domains of the three curves; per lane a comparison of the surfaces.
    fn intersect_surface(
        self,
        surface: &Surface,
        t0: f64,
        t1: f64,
        uv: Box2,
        tol: f64,
    ) -> Result<CurveSurfaceIntersection, IntersectionError>;

    /// The curve of the edge with the curves of its two lanes, extended across the end of its data at its end `end` (0
    /// at t0, 1 at t1) up to the parameter `reach` by `continuation`, the continuation of the edge
    /// ([`FaceAlgorithmsEdgeRef::continuation`], [`pm_geometry::Continuation::extended`]): one curve across the end
    /// of the data, the geometry of an object that grows along the edge beyond its vertex. The edge stays as it is;
    /// whoever asks keeps the answer for the operation, and the continuation, shared by every question about the edge
    /// in an operation, traces a branch once.
    ///
    /// With `grown`, the curves the running operation got for the edge from this method at its other end, the
    /// extension starts from them, so that one curve reaches beyond both ends; without it from the curves the edge
    /// has. The one function for an edge beyond the end of its data: the blend beyond a vertex and the extension of
    /// a sheet both ask it.
    ///
    /// # Preconditions
    /// `end` is 0 or 1; the edge has two lanes; `continuation` is the continuation of the edge; its curve (that of
    /// `grown`, where given) ends at `end` before `reach` by more than the parameter resolution (where it reaches, it
    /// is its own extension); `grown` holds the curve of the edge with the curves of its lanes in their order.
    ///
    /// # Errors
    /// The reason why the continuation does not reach `reach` ([`pm_geometry::Continuation::extended`]), never a
    /// shorter one; [`DomainLimit::Singular`] where what lies beyond does not continue the curves of the edge as the
    /// same curve or the joined data cannot be proven regular.
    ///
    /// # Cost
    /// The continuation up to `reach`: for an intersection its branch (traced once per continuation and end) and the
    /// joins of the three curves. A separately fitted planar Lane can require a height check and a
    /// conversion over the original knot intervals. A contact curve adds the chunks its blend lacks
    /// and fits over the whole range.
    fn extended_beyond(
        self,
        continuation: &dyn Continuation,
        end: usize,
        reach: f64,
        grown: Option<&CurveContinuation>,
    ) -> Result<ExtendedEdge, DomainLimit>;

    /// The continuation of the curve of the edge beyond the ends of its data, by its definition
    /// ([`pm_geometry::Continuation`]), for an object built along it beyond them (a blend surface, a face that grows
    /// along the edge), with the curves of its two lanes on the surfaces of their faces:
    ///
    /// | Curve of the edge | Its definition | The continuation |
    /// |---|---|---|
    /// | the data of an intersection | the intersection of the surfaces of its two faces | traced on from the end of the data as it is asked ([`pm_geometric_algorithms::IntersectionContinuation`]) |
    /// | the contact curve of a blend surface with a support | the blend | fitted to the blend over the longer range ([`pm_geometric_algorithms::ContactContinuation`]) |
    ///
    /// Empty where the curve ends at neither end where its data end ([`DomainLimit::EndOfData`]): it goes on as it is,
    /// or ends for a reason nothing continues past; where the edge is not where two faces meet (the rim of a sheet,
    /// one lane; a slit, both lanes in one face), whose curve is defined by no two surfaces; and for a curve on a
    /// surface that is not the contact curve of the blend surface of one face with the surface of the other.
    ///
    /// # Cost
    /// The domain of the curve; clones of the curve, of the curves of the lanes and of the surfaces (shared); for a
    /// curve on a blend surface whose data end, four exact cross sections at most. For a separately
    /// fitted planar Lane of a bounded intersection, a height check over the knot intervals and
    /// conversion of the control points into plane coordinates. Tracing starts on demand.
    fn continuation(self) -> Option<Arc<dyn Continuation>>;

    /// The parameter of the point of the edge nearest to `point`, over the range of the edge, and the distance
    /// between them; see [`pm_geometric_algorithms::GeometricAlgorithmsCurve::project`].
    ///
    /// # Cost
    /// One projection onto the curve of the edge.
    fn project(self, point: Vec3) -> (f64, f64);
}

/// The extension of [`BodyRef`].
pub trait FaceAlgorithmsBodyRef {
    /// True if two faces of the body that have no edge and no vertex in common cut each other along a curve, so that
    /// the body runs through itself: a body the construction of a sweep can leave and the topology cannot see. A pair
    /// whose intersection fails tells nothing and counts as not cutting; so does a pair that shares an edge or a vertex
    /// and cuts elsewhere as well, because their contact there is tangent as often as not.
    ///
    /// # Cost
    /// O(faces²) box tests after O(lanes) for the boxes; an intersection of the faces per pair whose boxes meet, up to
    /// the first that cuts.
    fn crosses_itself(self) -> bool;

    /// The first pair of faces of the body that cut each other as [`FaceAlgorithmsBodyRef::crosses_itself`] decides,
    /// in the order of the faces of the body; none where it does not run through itself.
    ///
    /// # Cost
    /// That of [`FaceAlgorithmsBodyRef::crosses_itself`].
    fn crossing_faces(self) -> Option<(FaceId, FaceId)>;

    /// The first pair of faces of the body that cut each other as [`FaceAlgorithmsBodyRef::crosses_itself`] decides
    /// and of which at least one is in `faces`, in the order of the faces of the body; none where no such pair cuts.
    /// The answer of [`FaceAlgorithmsBodyRef::crossing_faces`] where every pair that cuts has a face in `faces`: what
    /// an operation asks that changed those faces of a body that did not run through itself.
    ///
    /// # Cost
    /// O(faces · `faces`) box tests after O(lanes) for the boxes and O(`faces` · log `faces`) for the set; an
    /// intersection per pair whose boxes meet, up to the first that cuts.
    fn crossing_faces_of(self, faces: &[FaceId]) -> Option<(FaceId, FaceId)>;

    /// The places where the body touches or passes through itself although its topology does not join it there
    /// ([`SelfContact`]), as far as they concern `faces`: each is of two objects that lie on two faces of the body, at
    /// least one of them in `faces`. What an operation asks that changed those faces of a body without such places.
    ///
    /// | The body | The contact |
    /// |---|---|
    /// | a face runs through a face it is not joined to | the edge of either that ends the cut, or the two faces where the cut is closed |
    /// | an edge lies on a face it does not bound (a wall of no thickness) | the edge in the face, with its vertices |
    /// | two faces joined along one edge lie on each other beside it | an edge of the one in the other, or a vertex of the one on an edge of the other |
    /// | an edge runs through a vertex or an edge it is not joined to | the two |
    /// | two loops of a face cross at a vertex of one | the vertex on the edge of the other |
    /// | two loops of a face touch at a point, or cross away from the vertices | none: the loops of one face are compared with each other elsewhere |
    /// | two edges leave a vertex they share along one tangent and lie on each other up to where they part | none: the stretch belongs to the vertex ([`FaceAlgorithmsEdgeRef::leaves_shared_vertex_along`]) |
    /// | an edge touches or runs through itself | the edge with itself |
    /// | a face on a sweep surface, or an offset surface on a sweep by a screw, touches or runs through itself | the face with itself |
    /// | a face on another surface without a closed form touches or runs through itself and its edges do not | none: not asked |
    /// | two faces that share an edge or a vertex cut each other along a closed curve inside both | none: not asked |
    ///
    /// A question the geometry does not decide is a contact as well ([`SelfContact::is_undecided`]), since nothing says
    /// that the body is apart there; but only where no contact is found, whose place it may be.
    ///
    /// # Parameters
    /// - `faces`: the faces asked, all of this body.
    ///
    /// # Returns
    /// The contacts, by the dimensions of the two objects and then by their IDs.
    ///
    /// # Cost
    /// The boxes of all faces, edges and vertices of the body and a tree over those of the faces; per pair of faces
    /// whose boxes meet and of which one is asked [`EnclosedFace::is_apart_from`]; then, in parallel, per pair of
    /// objects on two faces not proven apart and whose boxes meet a projection (with a vertex) or an intersection, per
    /// edge without a closed form [`FaceAlgorithmsEdgeRef::self_crossings`], and per face on a sweep surface the
    /// sections of it ([`pm_geometric_algorithms::SweptPath::meeting`]).
    fn self_contacts_of(self, faces: &[FaceId]) -> Vec<SelfContact>;

    /// The solids that the shells of the body bound: per shell whose normals point out of what it encloses
    /// ([`FaceAlgorithmsShellRef::points_outward`]) that shell and the cavities in it, the shells that point into what
    /// they enclose. A cavity belongs to the innermost outer shell around it. What an operation asks that leaves closed
    /// shells without knowing how they lie to each other.
    ///
    /// # Preconditions
    /// Every shell is closed, and no two of them cut each other.
    ///
    /// # Returns
    /// The solids in the order of their outer shells in the body, the cavities of each in their order there.
    ///
    /// # Errors
    /// A face of the first shell that bounds no solid: one that encloses nothing thicker than the tolerances
    /// ([`FaceAlgorithmsShellRef::try_points_outward`]), or a cavity that lies in no outer shell.
    ///
    /// # Cost
    /// Per shell an index of its faces and the decision of a point in body; per cavity such a decision against every
    /// outer shell, for the first point of it that lies on none of them.
    ///
    /// # Examples
    /// ```
    /// use pm_face_algorithms::prelude::*;
    /// use pm_geometry::{Frame, Sphere, Surface};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_topology::{BodyKind, Facing, World};
    ///
    /// // A ball of radius 5 with a cavity of radius 2, and beside it a ball of radius 1.
    /// let mut world = World::new();
    /// let name = Name::numbered(None, Token::Body, 1);
    /// let body = world.add_body(BodyKind::Solid, name.clone());
    /// let mut shells = Vec::new();
    /// for (x, radius, facing) in [
    ///     (0.0, 5.0, Facing::Outward),
    ///     (1.0, 2.0, Facing::Inward),
    ///     (9.0, 1.0, Facing::Outward),
    /// ] {
    ///     let shell = world.add_shell(body);
    ///     let frame = Frame::new(Vec3::new(x, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    ///     let sphere = Surface::Sphere(Sphere::new(frame, radius));
    ///     world.add_face(shell, sphere, facing, name.clone(), None, Vec::new());
    ///     shells.push(shell);
    /// }
    /// let solids = world.body(body).shells_by_solid();
    /// assert_eq!(solids, Ok(vec![(shells[0], vec![shells[1]]), (shells[2], Vec::new())]));
    /// ```
    fn shells_by_solid(self) -> Result<Vec<(ShellId, Vec<ShellId>)>, FaceId>;

    /// Whether `p` lies in the material of the solid. The nearest hit decides, not the parity: a segment from `p` to
    /// the inner point of a face meets the boundary of the body first at a place h; pointing along the normal there it
    /// comes from inside. Faces are tried by the distance of their box from `p`; a hit on a boundary, a grazing hit or
    /// two equally near hits make the face degenerate, and the next is tried. `index`: built before over the faces of
    /// the body; empty, then the method builds it.
    ///
    /// # Preconditions
    /// The body is a solid.
    ///
    /// # Errors
    /// None; if every face is degenerate it is a bug ([`pm_errors::BugKind::Inconsistent`]).
    ///
    /// # Cost
    /// An inner point and the intersections of the segment with the faces its box meets, per face tried; usually
    /// one, taken nearest first from the index in O(log faces) (without an index, building one first).
    fn classify(self, p: Vec3, index: Option<&FaceIndex>) -> Containment3;

    /// On which side of the sheet `p` lies: `Inside` behind it (on the side its normals point away from), `Outside`
    /// in front of it, `OnFace` on it; decided by the nearest hit as [`FaceAlgorithmsBodyRef::classify`] decides
    /// for a solid, but without the shortcut for a point outside the box, which a sheet does not bound. Meaningful
    /// where the sheet divides the space around `p` (a point beyond its rim gets the side of the face it is tried
    /// against).
    ///
    /// # Returns
    /// The side; none where the sheet has none at `p`: every face is degenerate, e.g. for a point in the plane of a
    /// flat sheet beyond its rim, from which every segment to the sheet runs along it. A sheet bounds no region, so
    /// unlike for a solid that is an answer and no bug.
    ///
    /// # Preconditions
    /// The body is a sheet.
    ///
    /// # Cost
    /// As [`FaceAlgorithmsBodyRef::classify`].
    fn side(self, p: Vec3, index: Option<&FaceIndex>) -> Option<Containment3>;

    /// Where `line` crosses the boundary of the solid over `range`, in the order of the parameter (then of the faces),
    /// each crossing entering, leaving or undecided. An undecided crossing (on the boundary of a face, grazing, or as
    /// near as another within their tolerances) is reported as such and not guessed: the caller decides whether it
    /// matters, e.g. only crossings before the first entry. The hits are found as for
    /// [`FaceAlgorithmsBodyRef::classify`]. `index`: built before over the faces of the body; empty, then the method
    /// builds it.
    ///
    /// # Preconditions
    /// The body is a solid; the direction of `line` is a unit vector.
    ///
    /// # Errors
    /// [`LineCrossingError::InSurface`] where the line runs in the surface of a face over a stretch;
    /// [`LineCrossingError::IntersectionFailed`] for a face whose surface the line cannot be intersected with.
    ///
    /// # Cost
    /// The faces whose boxes the segment meets, from the index in O(log faces) each; per face a curve-surface
    /// intersection and the classification of its hits in the face; O(k²) for k hits to find those equally near
    /// (without an index, building one first).
    fn line_crossings(
        self,
        line: &Line,
        range: Range,
        index: Option<&FaceIndex>,
    ) -> Result<Vec<LineCrossing>, LineCrossingError>;
}

/// The extension of [`ShellRef`].
pub trait FaceAlgorithmsShellRef {
    /// True if the normals of the closed shell point out of the region it encloses (the outer shell of a solid), false
    /// if they point into it (a cavity): the first hit of a segment from a point outside the box of the shell to the
    /// inner point of one of its faces enters the region, and its normal points against the segment exactly for an
    /// outward shell. Faces are tried as for [`FaceAlgorithmsBodyRef::classify`]. `index`: built before over the faces
    /// of the shell; empty, then the method builds it.
    ///
    /// # Preconditions
    /// The shell is closed and has faces.
    ///
    /// # Errors
    /// None; if every segment is degenerate it is a bug ([`pm_errors::BugKind::Inconsistent`]). Whoever cannot rule out
    /// a shell without a thickness asks [`FaceAlgorithmsShellRef::try_points_outward`].
    ///
    /// # Cost
    /// As [`FaceAlgorithmsBodyRef::classify`] over the faces of the shell, usually one segment.
    fn points_outward(self, index: Option<&FaceIndex>) -> bool;

    /// As [`FaceAlgorithmsShellRef::points_outward`], but empty where no segment decides: a shell that encloses nothing
    /// thicker than its tolerances, such as two pieces of faces that lie on each other, has no orientation. An
    /// operation can leave one of operands that meet within their tolerances.
    ///
    /// # Preconditions
    /// The shell is closed and has faces.
    ///
    /// # Cost
    /// As for [`FaceAlgorithmsShellRef::points_outward`]; a segment per face where none decides.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_face_algorithms::prelude::*;
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Circle, Curve, Frame, Plane, Surface};
    /// # use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_topology::{BodyKind, Direction, Facing, LaneSpec, LoopSpec, World};
    ///
    /// // Two discs on each other along one rim: a closed shell that encloses nothing.
    /// let mut world = World::new();
    /// # let name = Name::numbered(None, Token::Extrude, 1);
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let plane = Plane::new(frame);
    /// let body = world.add_body(BodyKind::Solid, name.clone());
    /// let shell = world.add_shell(body);
    /// let rim = world.add_edge(Curve::Circle(Circle::new(frame, 2.0)), 0.0, TAU, None, None, None, None);
    /// for (facing, direction) in [(Facing::Outward, Direction::Along), (Facing::Inward, Direction::Against)] {
    ///     let (pcurve, _) = world.edge(rim).curve().on_plane(&plane, 0.0, TAU);
    ///     let lanes = vec![LaneSpec { edge: rim, direction, pcurve }];
    ///     world.add_face(shell, Surface::Plane(plane), facing, name.clone(), None, vec![LoopSpec { lanes }]);
    /// }
    /// assert_eq!(world.shell(shell).try_points_outward(None), None);
    /// ```
    fn try_points_outward(self, index: Option<&FaceIndex>) -> Option<bool>;

    /// Whether `p` lies in the region the shell encloses, as [`FaceAlgorithmsBodyRef::classify`] does for a solid:
    /// e.g. in which outer shell a cavity lies.
    ///
    /// # Preconditions
    /// The shell is closed and points outwards.
    ///
    /// # Errors
    /// As for [`FaceAlgorithmsBodyRef::classify`].
    ///
    /// # Cost
    /// As for [`FaceAlgorithmsBodyRef::classify`].
    fn classify(self, p: Vec3, index: Option<&FaceIndex>) -> Containment3;
}

impl FaceAlgorithmsShellRef for ShellRef<'_> {
    fn points_outward(self, index: Option<&FaceIndex>) -> bool {
        match index {
            Some(index) => body::points_outward(self, index),
            None => body::points_outward(self, &FaceIndex::of_shell(self)),
        }
    }

    fn try_points_outward(self, index: Option<&FaceIndex>) -> Option<bool> {
        match index {
            Some(index) => body::try_points_outward(self, index),
            None => body::try_points_outward(self, &FaceIndex::of_shell(self)),
        }
    }

    fn classify(self, p: Vec3, index: Option<&FaceIndex>) -> Containment3 {
        let owner = self.body().name();
        match index {
            Some(index) => body::classify_faces(self.world(), p, index, owner),
            None => body::classify_faces(self.world(), p, &FaceIndex::of_shell(self), owner),
        }
    }
}

impl FaceAlgorithmsFaceRef for FaceRef<'_> {
    fn classify(self, uv: Vec2) -> Containment {
        classify::classify(self, uv)
    }

    fn classify_with(self, uv: Vec2, index: &LaneIndex) -> Containment {
        classify::classify_in(self, uv, Some(index))
    }

    fn try_classify_against(self, loops: &[LoopSpec], uv: Vec2) -> Option<Containment> {
        classify::query_in(Against::new(self, loops), uv, None).ok().flatten()
    }

    fn try_classify(self, uv: Vec2) -> Option<Containment> {
        classify::query_in(self, uv, None).ok().flatten()
    }

    fn try_lies_within_against(self, loops: &[LoopSpec], reach: Box2) -> Option<bool> {
        classify::lies_within(Against::new(self, loops), reach)
    }

    fn distance_below(self, p: Vec3, bound: f64) -> Option<f64> {
        self.nearest_below(p, bound).map(|nearest| nearest.distance)
    }

    fn nearest_below(self, p: Vec3, bound: f64) -> Option<NearestPlace> {
        body::nearest_below(self, p, bound)
    }

    fn depth_of_foot(self, p: Vec3) -> f64 {
        body::depth_of_foot(self, p)
    }

    fn inner_point(self) -> Vec2 {
        classify::inner_point(self)
    }

    fn inner_points(self) -> impl Iterator<Item = Vec2> {
        classify::inner_points(self)
    }

    fn spread_points(self, lines: usize) -> impl Iterator<Item = Vec2> {
        classify::spread_points(self, lines)
    }

    fn crossings(
        self,
        curve: &Curve,
        pcurve: &PCurve,
        t0: f64,
        t1: f64,
        tol: f64,
    ) -> Result<Vec<Crossing>, IntersectionError> {
        crossings::crossings(self, curve, pcurve, t0, t1, tol)
    }

    fn stretches(
        self,
        curve: &Curve,
        pcurve: &PCurve,
        t0: f64,
        t1: f64,
        tol: f64,
    ) -> Result<Vec<Stretch>, IntersectionError> {
        crossings::stretches(self, curve, pcurve, t0, t1, tol)
    }

    fn cuts(
        self,
        curve: &Curve,
        pcurve: &PCurve,
        range: (f64, f64),
        ends: RangeEnds,
        tol: f64,
    ) -> Result<Vec<FaceCut>, IntersectionError> {
        cuts::cuts(self, curve, pcurve, range, ends, tol)
    }

    fn meets(self, curve: &Curve, pcurve: &PCurve, t0: f64, t1: f64, tol: f64) -> Result<bool, IntersectionError> {
        self.meets_except_ends(curve, pcurve, t0, t1, tol, [false; 2])
    }

    fn meets_except_ends(
        self,
        curve: &Curve,
        pcurve: &PCurve,
        t0: f64,
        t1: f64,
        tol: f64,
        except: [bool; 2],
    ) -> Result<bool, IntersectionError> {
        if self.classify(pcurve.eval((t0 + t1) / 2.0)) != Containment::Outside {
            return Ok(true);
        }
        let crossings = self.crossings(curve, pcurve, t0, t1, tol)?;
        let omitted = |t| {
            let position = curve.eval(t);
            [t0, t1]
                .into_iter()
                .zip(except)
                .any(|(end, omit)| omit && position.coincides(curve.eval(end), tol))
        };
        Ok(crossings
            .iter()
            .any(|hit| !hit.in_a_point() || hit.lanes.iter().any(|lane| !omitted(lane.t0))))
    }

    fn intersect(self, other: FaceRef<'_>, hints: &Hints) -> Result<FaceIntersection, IntersectionError> {
        face_face::intersect(self, other, hints)
    }

    fn lies_beside(self, uv: Box2, tol: f64) -> bool {
        classify::lies_beside(self, uv, tol, None)
    }

    fn intersection_tolerance(self, other: FaceRef<'_>) -> f64 {
        face_face::tolerance(self, other)
    }

    fn search_region(self, other: FaceRef<'_>, hints: &Hints) -> Option<SearchRegion> {
        face_face::search_region(self, other, hints, face_face::tolerance(self, other))
    }

    fn coincidence(
        self,
        other: FaceRef<'_>,
        ring: &[IntersectionBranch],
        indices: [Option<&LaneIndex>; 2],
    ) -> Option<Orientation> {
        face_face::coincidence(self, other, ring, indices)
    }

    fn shares_surface(self, other: FaceRef<'_>) -> Result<bool, IntersectionError> {
        face_face::shares_surface(self, other)
    }

    fn shares_surface_with(self, other: FaceRef<'_>, extents: [&FaceExtent<'_>; 2]) -> Result<bool, IntersectionError> {
        face_face::shares_surface_with(self, other, extents)
    }

    fn lies_in_plane(self, plane: &Plane) -> Option<Orientation> {
        face_face::lies_in_plane(self, plane)
    }

    fn section(self, plane: &Plane) -> Result<Vec<FaceSection>, IntersectionError> {
        section::section(self, plane)
    }

    fn sides(self) -> Result<Vec<Vec<SidePiece>>, NoSides> {
        sides::face_sides(self)
    }

    fn side_lanes(self) -> Vec<Vec<LaneId>> {
        sides::side_lanes(self)
    }

    fn side_lanes_at(self, corners: [VertexId; 4]) -> Vec<Vec<LaneId>> {
        sides::side_lanes_at(self, corners)
    }
}

impl FaceAlgorithmsVertexRef for VertexRef<'_> {
    fn on_edge(self, edge: EdgeRef<'_>) -> Option<f64> {
        lower::on_edge(self, edge)
    }

    fn on_face(self, face: FaceRef<'_>) -> Option<Vec2> {
        lower::on_face(self, face)
    }

    fn joint(self, arriving: (EdgeRef<'_>, Direction), leaving: (EdgeRef<'_>, Direction)) -> JointKind {
        chains::joint(self, arriving, leaving)
    }

    fn continuation(self, arriving: (EdgeRef<'_>, Direction)) -> Option<(EdgeId, Direction)> {
        chains::continuation(self, arriving)
    }
}

impl FaceAlgorithmsEdgeRef for EdgeRef<'_> {
    fn tangent_chain(self) -> Vec<EdgeId> {
        chains::tangent_chain(self)
    }

    fn convexity(self, t: f64, size: f64) -> Convexity {
        convexity::convexity(self, t, size)
    }

    fn opening(self, t: f64) -> f64 {
        convexity::opening(self, t)
    }

    fn middle_convexity(self) -> Convexity {
        convexity::middle_convexity(self)
    }

    fn least_turn(self, samples: usize) -> (f64, f64) {
        convexity::least_turn(self, samples)
    }

    fn cusp_at(self, t: f64, tol: f64) -> Option<Cusp> {
        convexity::cusp_at(self, t, tol)
    }

    fn direction_at(self, v: VertexId) -> (f64, Option<Vec3>) {
        convexity::direction_at(self, v)
    }

    fn direction_at_end(self, at_end: bool) -> (f64, Option<Vec3>) {
        convexity::direction_at_end(self, at_end)
    }

    fn joins_smoothly_at(self, t: f64, size: f64) -> bool {
        convexity::joins_smoothly_at(self, t, size)
    }

    fn joins_smoothly_along(self, samples: usize) -> bool {
        convexity::joins_smoothly_along(self, samples)
    }

    fn intersect_edge(self, other: EdgeRef<'_>) -> Result<CurveIntersection, IntersectionError> {
        lower::intersect_edge(self, other)
    }

    fn self_crossings(self) -> Result<CurveIntersection, IntersectionError> {
        lower::self_crossings(self)
    }

    fn leaves_shared_vertex_along(self, other: EdgeRef<'_>, section: &CurveOverlap) -> bool {
        self_contact::leaves_shared_vertex_along(self, other, section)
    }

    fn crosses_only_at_shared_vertex(self, other: EdgeRef<'_>) -> bool {
        lower::crosses_only_at_shared_vertex(self, other)
    }

    fn intersect_face(self, face: FaceRef<'_>) -> Result<EdgeFaceIntersection, IntersectionError> {
        lower::intersect_face(self, face)
    }

    fn intersect_face_beyond_shared_vertices(
        self,
        face: &mut EnclosedFace<'_>,
    ) -> Result<EdgeFaceIntersection, IntersectionError> {
        lower::intersect_face_beyond_shared_vertices(self, face)
    }

    fn section_over(self, face: FaceRef<'_>, t0: f64, t1: f64) -> Result<Option<EdgeFaceSection>, IntersectionError> {
        lower::section_over(self, face, (t0, t1))
    }

    fn intersect_surface(
        self,
        surface: &Surface,
        t0: f64,
        t1: f64,
        uv: Box2,
        tol: f64,
    ) -> Result<CurveSurfaceIntersection, IntersectionError> {
        lower::intersect_surface(self, surface, (t0, t1), uv, tol)
    }

    fn extended_beyond(
        self,
        continuation: &dyn Continuation,
        end: usize,
        reach: f64,
        grown: Option<&CurveContinuation>,
    ) -> Result<ExtendedEdge, DomainLimit> {
        lower::extended_beyond(self, continuation, end, reach, grown)
    }

    fn continuation(self) -> Option<Arc<dyn Continuation>> {
        lower::continuation(self)
    }

    fn project(self, point: Vec3) -> (f64, f64) {
        self.curve().project(point, self.t0(), self.t1())
    }
}

impl FaceAlgorithmsBodyRef for BodyRef<'_> {
    fn crosses_itself(self) -> bool {
        body::crossing_faces(self, |_| true).is_some()
    }

    fn crossing_faces(self) -> Option<(FaceId, FaceId)> {
        body::crossing_faces(self, |_| true)
    }

    fn crossing_faces_of(self, faces: &[FaceId]) -> Option<(FaceId, FaceId)> {
        let asked: BTreeSet<FaceId> = faces.iter().copied().collect();
        body::crossing_faces(self, |face| asked.contains(&face))
    }

    fn self_contacts_of(self, faces: &[FaceId]) -> Vec<SelfContact> {
        self_contact::self_contacts(self, &faces.iter().copied().collect())
    }

    fn shells_by_solid(self) -> Result<Vec<(ShellId, Vec<ShellId>)>, FaceId> {
        body::shells_by_solid(self)
    }

    fn classify(self, p: Vec3, index: Option<&FaceIndex>) -> Containment3 {
        match index {
            Some(index) => body::classify(self, p, index),
            None => body::classify(self, p, &FaceIndex::new(self)),
        }
    }

    fn side(self, p: Vec3, index: Option<&FaceIndex>) -> Option<Containment3> {
        match index {
            Some(index) => body::side(self, p, index),
            None => body::side(self, p, &FaceIndex::new(self)),
        }
    }

    fn line_crossings(
        self,
        line: &Line,
        range: Range,
        index: Option<&FaceIndex>,
    ) -> Result<Vec<LineCrossing>, LineCrossingError> {
        match index {
            Some(index) => body::line_crossings(self, line, range, index),
            None => body::line_crossings(self, line, range, &FaceIndex::new(self)),
        }
    }
}

/// The intersections of surfaces of the operation that runs on a world: the answers it keeps are those of its scope
/// ([`World::begin_scope`]), so that the intersection the operation asked before is not computed a second time.
pub trait FaceAlgorithmsWorld {
    /// [`GeometricAlgorithmsSurface::intersect`] of `a` with `b`; where the world has a scope, the answer to the same
    /// question kept in it ([`IntersectionAnswers::intersect`]).
    ///
    /// # Preconditions
    /// As for [`GeometricAlgorithmsSurface::intersect`].
    ///
    /// # Errors
    /// Those of the intersection.
    ///
    /// # Cost
    /// That of the intersection, or a lookup and a clone of the answer where it was kept.
    fn intersect_surfaces(
        &self,
        a: &Surface,
        b: &Surface,
        region: &SearchRegion,
        hints: &Hints,
        tol: f64,
    ) -> Result<SurfaceIntersection, IntersectionError>;

    /// A surface equal to `surface` that the running operation or the one before it made already, else `surface`
    /// ([`SharedSurfaces`]): for an operation that makes the surfaces of its faces anew each time it tries. Outside an
    /// operation `surface`.
    ///
    /// # Cost
    /// That of [`SharedSurfaces::shared`].
    fn shared_surface(&self, surface: Surface) -> Surface;
}

impl FaceAlgorithmsWorld for World {
    fn shared_surface(&self, surface: Surface) -> Surface {
        match self.scope() {
            Some(scope) => scope.slot::<SharedSurfaces>().shared(surface),
            None => surface,
        }
    }

    fn intersect_surfaces(
        &self,
        a: &Surface,
        b: &Surface,
        region: &SearchRegion,
        hints: &Hints,
        tol: f64,
    ) -> Result<SurfaceIntersection, IntersectionError> {
        match self.scope() {
            Some(scope) => scope.slot::<IntersectionAnswers>().intersect(a, b, region, hints, tol),
            None => a.intersect(b, region, hints, tol),
        }
    }
}

/// The extensions of this layer, to import with `use pm_face_algorithms::prelude::*`.
pub mod prelude {
    pub use crate::FaceAlgorithmsPlannedFace;
    pub use crate::FaceAlgorithmsWorld;
    pub use crate::{
        FaceAlgorithmsBodyRef, FaceAlgorithmsEdgeRef, FaceAlgorithmsFaceRef, FaceAlgorithmsShellRef,
        FaceAlgorithmsVertexRef,
    };
}
