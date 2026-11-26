//! The skin of faces: their offset along their normals, each face by its own distance d (one distance for all in the
//! offset of a sheet, the thickness on the kept faces and 0 on the open ones in a hollow), as a new body. The offset
//! keeps the topology and replaces the geometry:
//!
//! 1. **Every face lies on the offset of its surface**, the surface of the points S(u, v) + d · n(u, v)
//!    ([`GeometricAlgorithmsSurface::offset`]), with the parameters of the surface up to a fixed move; at d = 0 on
//!    the surface itself.
//! 2. **Every edge lies where the offsets of its faces meet.**
//! 3. **Every vertex lies where its edges meet.**
//!
//! | Edge | Its new curve |
//! |---|---|
//! | on the boundary of the faces (one face) | its image: the curve with the same curve in the parameter plane on the offset of the surface |
//! | between two faces moved by one distance whose images of it agree: they are tangent along it, or the distance is 0 | its image, which is the same on both offsets |
//! | smooth, between two faces moved by different distances (a step) | its image on the offset of each, and between them the step face on the ruled surface along their common normal ([`crate::ruled`]) |
//! | sharp | the branch of the intersection of the two offsets that continues it: towards the convex side the faces grow up to it, towards the concave side they are cut at it |
//!
//! | Vertex | Its new point |
//! |---|---|
//! | all its faces move by one distance and their images of it agree: one normal there, or the distance 0 | its image P + d · n |
//! | otherwise | the common point of its new edges: the two that meet most steeply give it, every other one runs through it |
//! | at a step | per corner of a face at a step a point: an edge ends where it meets the image of the step on its face, and where the two edges of a corner end apart, the line between them is an edge of the face and of the step face ([`step_vertex_plan`]) |
//! | its corners end at different points | as many points as its corners have, with new edges between them ([`split`]) |
//!
//! An edge that has to run on beyond its old end to its new vertex runs on along its curve. What does not work out
//! fails ([`SkinError`]); the topology changes only at steps and at vertices that split: no face vanishes, and none
//! appears but the step faces.
//! Where it would have to, the plan finds it: an edge that turns around, two loops of a face that pass each other
//! ([`loops_keep_sides`]), and for the offset of a solid two faces apart whose offsets cut each other.
//!
//! The plan of all new geometry is made before the world changes ([`planned`]), then the body is built from it: a
//! sheet of the faces given, or a solid of all faces of a solid.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{BranchEnds, BranchGuess, SearchRegion};
use pm_geometry::{Circle, Curve, CurveEval, Line, PCurve, PCurveEval, Surface, SurfaceCurve, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, DisjointSets, LINEAR_RESOLUTION, Range, Transform, Vec2, Vec3, classify,
    compare_exact, compare_parameters, compare_with_tolerance, equal_exact, floored_tolerance, larger_exact,
    larger_tolerance, part_bound, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, FaceRef, Facing, LaneId, LaneRef, LaneSpec, LoopSpec,
    VertexId, VertexRef, World,
};

use crate::ruled::{SideMiss, line_between, normal_along, on_side, ruled_side};

mod split;

use split::split_vertex_plan;

/// Why faces have no skin at a distance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SkinError {
    /// The surface of the face has no offset at the distance over the face: the distance reaches a centre of
    /// curvature (a cylinder of radius 20 by 25 towards its axis), or the surface ends within what the face needs.
    SurfaceEnds(FaceId),
    /// The edge would keep no length or turn around: its new vertices pass each other (the middle one of three walls,
    /// 20 wide, cut by 12 from both sides).
    Collapses(EdgeId),
    /// The step face at the smooth edge between faces that move by different distances does not close: no ruled
    /// surface holds its images, its images end at one point, or a corner of it is no edge of exactly two faces.
    Steps(EdgeId),
    /// The offsets of the two faces, which share no edge and no vertex, cut each other: the offset of a solid would
    /// run through itself, e.g. where a hole near a wall grows into the offset of the wall.
    Crosses(FaceId, FaceId),
    /// The new edges of the vertex do not meet in one point, and no rule splits it: a closed fan of three faces, or
    /// one with no triangulation or several in which no face is turned over ([`split`]); for a thickened sheet a
    /// vertex of its boundary that splits in both skins, whose new edges would have to be joined by faces between them.
    VertexSplits(VertexId),
    /// Two loops of the face pass each other: a point of one lies on the other side of the other than before, so the
    /// face would turn inside out (the two circles of a short cylinder whose ends move past each other, the plate of
    /// 3 hollowed by 2 from both sides).
    LoopsPass(FaceId),
    /// The offsets of the two faces of the sharp edge do not meet near it, their intersection cannot be found, or a
    /// curve the edge has to run on along ends before its new vertex.
    EdgeLost(EdgeId),
}

/// What of a skin gets a name from the caller.
#[derive(Clone, Copy, Debug)]
pub enum SkinCell<'a> {
    /// The new body.
    Body,
    /// The face that is the offset of the face of this name.
    Face(&'a Name),
    /// The step face at the step edge of this name, if it has one: between the offsets of its two faces.
    Step(Option<&'a Name>),
}

/// A skin built by [`crate::OperationsWorld::offset_faces`] or [`crate::OperationsWorld::offset_solid`].
///
/// Invariant: every face of the faces given has exactly one image in `body`; every edge one, and a step edge two,
/// one on the offset of each of its faces; every vertex one, and a vertex at a step one per point it resolves into.
/// The maps list them in the order of the faces given, each object where it first occurs in their loops; the step
/// faces and the edges at the corners of steps are images of nothing. Established by the operation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Skin {
    /// The new body: a sheet, or a solid for the offset of a solid.
    pub body: BodyId,
    /// Per face given its image.
    pub faces: Vec<(FaceId, FaceId)>,
    /// Per edge of the faces given its image.
    pub edges: Vec<(EdgeId, EdgeId)>,
    /// Per vertex of the faces given its images: one, or one per point where it splits.
    pub vertices: Vec<(VertexId, VertexId)>,
    /// Per point of a vertex of the faces given (the vertex and the index of the point in its plan) its image.
    pub points: Vec<((VertexId, usize), VertexId)>,
    /// Per new edge between two points of a vertex (the vertex and the index of the edge in its plan) the edge.
    pub corners: Vec<((VertexId, usize), EdgeId)>,
}

/// The places along an edge, with its ends, at which its faces are compared: their normals, and a candidate of its
/// image against the curve on the offset. Four parts: the ends, the middle and the quarters, where a curve between
/// two analytic surfaces that agrees at the ends and in the middle may still leave.
const EDGE_PLACES: usize = 4;

/// The length along its curve over which an edge is first searched for the point its new vertex lies at, as a
/// multiple of the distance: the distance itself, which holds the vertex where the faces meet at a right angle.
const MEET_REACH_FIRST: f64 = 1.0;

/// The factor by which that length grows per attempt: doubled.
const MEET_REACH_GROWTH: f64 = 2.0;

/// The most attempts to search an edge for its new vertex: six, up to 32 times the distance, which holds the vertex
/// of faces that meet at an angle of up to about 176° between their normals. Sharper than that the faces are a knife
/// edge, whose offset runs away from it.
const MEET_REACH_ATTEMPTS: usize = 6;

/// The offset of a face.
struct FacePlan {
    /// The offset of its surface.
    surface: Surface,
    /// What a point of the face moves by in the parameter plane to lie at its place on the offset.
    shift: Vec2,
    /// The region of the offset the face may use.
    region: Box2,
    /// The distance along the normal of the face, as given.
    distance: f64,
    /// The distance along the normal of the surface.
    signed: f64,
    /// How far the offset may lie from the exact one.
    deviation: f64,
}

/// The new geometry of an edge.
struct EdgePlan {
    /// Its new curve.
    curve: Curve,
    /// The parameters of the new curve near which the old start and the old end of the edge lie.
    at: [f64; 2],
    /// Per lane of the edge in the faces given, its curve on the offset of its face.
    lanes: Vec<(LaneId, PCurve)>,
    /// Whether the new curve runs against the old one.
    reversed: bool,
    /// The faces over whose regions the new curve is a branch of the intersection of their offsets: it ends at their
    /// regions and runs on where these grow. Empty for an image of the old curve.
    over: Vec<FaceId>,
    /// The tolerance of the new edge.
    tol: f64,
}

/// What a new edge of a skin is the image of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Image {
    /// An edge of the faces given, with one new curve.
    Of(EdgeId),
    /// A step edge on the offset of one of its faces: a step has an image on each.
    Step(EdgeId, FaceId),
}

impl Image {
    /// The image of the edge of `lane` on the offset of the face of the lane.
    fn of_lane(lane: LaneRef<'_>, steps: &BTreeSet<EdgeId>) -> Image {
        let edge = lane.edge().id();
        if steps.contains(&edge) {
            Image::Step(edge, lane.face().id())
        } else {
            Image::Of(edge)
        }
    }

    /// The edge of the faces given.
    fn edge(self) -> EdgeId {
        match self {
            Image::Of(edge) | Image::Step(edge, _) => edge,
        }
    }
}

/// The new points of a vertex: one, or several where it lies at a step ([`step_vertex_plan`]) or its edges do not meet
/// in one point ([`split`]), with the point and the parameter of every new edge that ends at it, per end of the edge (0
/// its start, 1 its end), and the edges between its points.
struct VertexPlan {
    /// The points with their tolerances.
    points: Vec<(Vec3, f64)>,
    on: BTreeMap<(Image, usize), (usize, f64)>,
    corners: Vec<CornerPlan>,
}

/// A new edge between two points of a vertex: the end of a step face, shared with a face whose corner it splits or with
/// another step face; the edge between two faces that become neighbours; or a free edge of a face at the boundary.
///
/// Invariant: `ends` are two different points of the vertex; the curve runs from the first to the second over `range`.
/// It has two faces in `faces` and `steps` together, or one face as a free edge. Established by [`step_vertex_plan`] and
/// [`split_vertex_plan`].
struct CornerPlan {
    ends: [usize; 2],
    curve: Curve,
    range: (f64, f64),
    /// The faces of the skin whose corner it splits: the face, the lane into the vertex after which it runs, alone or
    /// with further edges of that corner, and its curve on the offset of the face.
    faces: Vec<(FaceId, LaneId, PCurve)>,
    /// The step edges whose step faces it closes.
    steps: Vec<EdgeId>,
    tol: f64,
}

/// A new edge of a step face, by what it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum StepEdge {
    /// An image of the step edge.
    Image(Image),
    /// The corner at this place of the corners of a vertex.
    Corner(VertexId, usize),
}

/// The step face at a step edge: between its two images, on the ruled surface along the common normal.
struct StepPlan {
    edge: EdgeId,
    surface: Surface,
    facing: Facing,
    /// Its loops, one, or two for a ring: the edges with their directions and their curves on the surface.
    loops: Vec<Vec<(StepEdge, Direction, PCurve)>>,
    deviation: f64,
}

/// The plan of a skin: the new geometry of every object, in the order of [`Skin`], with the range of every new edge
/// between its new vertices in the direction of its new curve.
///
/// Invariant: a plan that exists can be built: every edge keeps a length, and every curve is defined over its
/// range. Established by [`planned`].
pub(crate) struct Plan {
    faces: Vec<(FaceId, FacePlan)>,
    edges: Vec<(Image, EdgePlan)>,
    vertices: Vec<(VertexId, VertexPlan)>,
    ranges: Vec<(f64, f64)>,
    steps: Vec<StepPlan>,
}

impl Plan {
    /// The new curve of the edge `edge` of the faces of the plan, its range on it, and whether it runs against the
    /// old curve.
    ///
    /// # Preconditions
    /// The edge is one of the faces the plan was made for, and no step: the faces on its sides move by one distance.
    pub(crate) fn edge(&self, edge: EdgeId) -> (&Curve, (f64, f64), bool) {
        let at = self
            .edges
            .iter()
            .position(|(image, _)| *image == Image::Of(edge))
            .expect("an edge of the faces of the plan, no step");
        (&self.edges[at].1.curve, self.ranges[at], self.edges[at].1.reversed)
    }

    /// The point of the vertex `vertex` at which the image of the edge `edge` ends at its end `end` (0 its start, 1 its
    /// end): its index among the points of the vertex and the point.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for, and the edge, no step, ends there at `end`.
    pub(crate) fn end_point(&self, vertex: VertexId, edge: EdgeId, end: usize) -> (usize, Vec3) {
        let plan = self.vertex_plan(vertex);
        let (k, _) = plan.on[&(Image::Of(edge), end)];
        (k, plan.points[k].0)
    }

    /// The new edges between two points of the vertex `vertex` that bound one face only (free edges at the boundary of
    /// the faces): per edge its index in the plan of the vertex and its two points, by their indices, in the direction
    /// of its curve.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for.
    pub(crate) fn free_corners(&self, vertex: VertexId) -> Vec<(usize, [usize; 2])> {
        let plan = self.vertex_plan(vertex);
        plan.corners
            .iter()
            .enumerate()
            .filter(|(_, corner)| corner.faces.len() == 1 && corner.steps.is_empty())
            .map(|(k, corner)| (k, corner.ends))
            .collect()
    }

    /// The new edge `corner` between two points of the vertex `vertex`: its curve, its range and its tolerance.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for, and the edge one of its new edges.
    pub(crate) fn corner(&self, vertex: VertexId, corner: usize) -> (&Curve, (f64, f64), f64) {
        let corner = &self.vertex_plan(vertex).corners[corner];
        (&corner.curve, corner.range, corner.tol)
    }

    /// The point `point` of the vertex `vertex`.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for, and the point one of its points.
    pub(crate) fn point(&self, vertex: VertexId, point: usize) -> Vec3 {
        self.vertex_plan(vertex).points[point].0
    }

    /// The plan of the vertex `vertex`.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for.
    fn vertex_plan(&self, vertex: VertexId) -> &VertexPlan {
        &self
            .vertices
            .iter()
            .find(|(id, _)| *id == vertex)
            .expect("a vertex of the faces of the plan")
            .1
    }
}

/// The sign of the normal of a face against that of its surface.
fn facing_sign(face: FaceRef<'_>) -> f64 {
    match face.facing() {
        Facing::Outward => 1.0,
        Facing::Inward => -1.0,
    }
}

/// The normal of `face` at the place (u, v) of its surface, on the side the face faces.
fn normal_at(face: FaceRef<'_>, uv: Vec2) -> Vec3 {
    face.surface().normal(uv.x, uv.y) * facing_sign(face)
}

/// Whether two unit normals agree for an offset by up to `lever`: a point moved by that distance along either lands
/// at one place within the linear resolution, |a − b| · lever ≤ the resolution. Any two normals agree for a lever of
/// zero: a point that does not move is its own image on both faces.
fn agree(a: Vec3, b: Vec3, lever: f64) -> bool {
    (a * lever.abs()).coincides(b * lever.abs(), LINEAR_RESOLUTION)
}

/// Whether two faces move by the same distance: the distances as given, which are the same number where the caller
/// gave one distance to both.
fn same_distance(a: f64, b: f64) -> bool {
    equal_exact(
        &a,
        &b,
        "distances of faces as the caller gave them: one distance given to both is the same number",
    )
}

/// The point at the distance `da` from the tangent plane of the unit normal `a` through `p` and at `db` from that of
/// `b`, the one nearest to `p`: where the offsets of two faces that meet at `p` meet, to first order. It lies in the
/// plane of the normals, p + α · a + β · b with α + β · c = da and α · c + β = db for c = a · b; with the mean m and
/// the half difference h of the distances that is p + m · (a + b) / (1 + c) + h · (a − b) / (1 − c), the mitre of one
/// distance plus what the difference adds. None where the distances differ and the normals are the same within the
/// angular resolution: the planes are parallel and apart.
fn mitre(p: Vec3, a: Vec3, b: Vec3, da: f64, db: f64) -> Option<Vec3> {
    let c = a.dot(b);
    let (m, h) = ((da + db) / 2.0, (da - db) / 2.0);
    let common = p + (a + b) * (m / (1.0 + c));
    if same_distance(da, db) {
        return Some(common);
    }
    match classify((a - b).length(), ANGULAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => None,
        Comparison::Greater => Some(common + (a - b) * (h / (1.0 - c))),
    }
}

/// The lanes of `edge` in the faces of the plan, in the order of the lanes of the edge.
fn lanes_in<'w>(edge: EdgeRef<'w>, faces: &BTreeMap<FaceId, usize>) -> Vec<LaneRef<'w>> {
    edge.lanes()
        .filter(|lane| faces.contains_key(&lane.face().id()))
        .collect()
}

/// The image of the curve `curve` of an edge over [t0, t1] on the offset `plan` of the surface `base` of one of its
/// faces: the curve with the parameter of the old one whose point at t is that of the old curve moved along the normal
/// of the face, with how far it lies from that. The general case is the curve on the offset with the moved curve
/// `on_offset` in its parameter plane. Special cases, each measured against it at [`EDGE_PLACES`] parts and taken
/// only where it lies within the linear resolution of it:
///
/// | Old curve | Image |
/// |---|---|
/// | any, on a plane | the curve moved with the plane |
/// | a line | the line through the image of a point with the same direction: a ruling of a cylinder or a cone |
/// | a circle | the circle about the same axis through the image of a point: a circle around a surface of revolution |
///
/// # Cost
/// One evaluation of the curve and of the offset per place; O(1) on a plane.
fn image(curve: &Curve, (t0, t1): (f64, f64), base: &Surface, plan: &FacePlan, on_offset: &PCurve) -> (Curve, f64) {
    if let Surface::Plane(plane) = base {
        let by = Transform::from_translation(plane.normal(0.0, 0.0) * plan.signed);
        return (curve.transformed(&by), 0.0);
    }
    let exact = |t: f64| {
        let uv = on_offset.eval(t);
        plan.surface.eval(uv.x, uv.y)
    };
    let candidate = match curve {
        Curve::Line(line) => {
            let moved = exact(t0) - line.eval(t0);
            Some(Curve::Line(Line::new(line.origin() + moved, line.direction())))
        }
        Curve::Circle(circle) => {
            // The image of a point of the circle, in the frame of the circle: along the axis the centre moves, away
            // from the axis the radius grows.
            let frame = circle.frame();
            let from_centre = exact(t0) - frame.origin();
            let along = from_centre.dot(frame.z());
            let radius = (from_centre - frame.z() * along).length();
            let centre = Transform::from_translation(frame.z() * along);
            (compare_exact(
                radius,
                LINEAR_RESOLUTION,
                "a radius against the smallest length: a circle below it is none",
            ) == Ordering::Greater)
                .then(|| Curve::Circle(Circle::new(frame.transformed(&centre), radius)))
        }
        Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => None,
    };
    let general = || {
        let on = SurfaceCurve::new(plan.surface.clone(), on_offset.clone());
        (Curve::Surface(Arc::new(on)), 0.0)
    };
    let Some(candidate) = candidate else {
        return general();
    };
    let mut deviation = 0.0;
    for k in 0..=EDGE_PLACES {
        let t = part_bound(t0, t1, EDGE_PLACES, k);
        deviation = larger_exact(
            deviation,
            candidate.eval(t).dist(exact(t)),
            "distances of a candidate from the curve on the offset, the largest of which is its deviation",
        );
    }
    match compare_exact(
        deviation,
        LINEAR_RESOLUTION,
        "the deviation of a special case against the resolution it has to meet: at it, it has met it",
    ) {
        Ordering::Less | Ordering::Equal => (candidate, deviation),
        Ordering::Greater => general(),
    }
}

/// How much longer a length in the direction `along` (a vector in space, of which the part in the tangent plane
/// counts) on `surface` at (u, v) is than its image on the offset by `signed` along the normal of the surface: the
/// offset scales it by 1 − signed · k, k the normal curvature in that direction (positive where the surface bends
/// towards its normal), so a length on the offset needs 1 / (1 − signed · k) of it on the surface; at least 1. None
/// where the distance reaches the centre of that curvature within the linear resolution, where the offset has no
/// length there. A point without a normal or second derivatives, and a direction without a part in the tangent plane,
/// stretch nothing that is known: 1. A plane stretches nothing, which the general case gives as well.
///
/// # Cost
/// One evaluation of the surface with its second derivatives; nothing for a plane.
fn stretch(surface: &Surface, uv: Vec2, signed: f64, along: Vec3) -> Option<f64> {
    if let Surface::Plane(_) = surface {
        return Some(1.0);
    }
    let at = surface.derivatives(uv.x, uv.y, 2);
    let (Some(normal), Some(forms)) = (at.normal(), at.fundamental_forms()) else {
        return Some(1.0);
    };
    let Some(direction) = (along - normal * along.dot(normal))
        .normalized()
        .and_then(|w| at.resolved_parameters_of(w))
    else {
        return Some(1.0);
    };
    let curvature = forms.normal_curvature(direction);
    let towards = compare_exact(
        curvature * signed,
        0.0,
        "the product of a curvature and a distance: positive where the offset moves towards the centre",
    ) == Ordering::Greater;
    if towards {
        match compare_with_tolerance(signed.abs(), 1.0 / curvature.abs(), LINEAR_RESOLUTION) {
            Comparison::Less => {}
            Comparison::Within | Comparison::Greater => return None,
        }
    }
    Some(larger_exact(
        1.0,
        1.0 / (1.0 - signed * curvature),
        "a factor on a length against 1: a length on the surface is never taken shorter than on the offset",
    ))
}

/// The offset of the face `id` ([`FacePlan`]) at its distance in `distances` (same index as the faces of `index`) over
/// the box of its face grown by what its sharp edges may make it grow, times `widen`: at a sharp edge the distance from
/// the image of the edge to the mitre there ([`mitre`]), d · tan(θ / 2) for one distance d and the angle θ between the
/// normals. That length lies on the offset; on the surface of the face it is longer where the offset moves towards a
/// centre of curvature ([`stretch`]). The mitre is a first-order estimate of where the offsets meet; where they meet
/// beyond it, the plan widens the face ([`planned`]). Beside the face its surface runs on straight
/// ([`Surface::straight_beyond`]).
///
/// # Errors
/// [`SkinError::SurfaceEnds`] where its surface has no offset over that region.
fn face_plan(
    world: &World,
    id: FaceId,
    index: &BTreeMap<FaceId, usize>,
    distances: &[f64],
    widen: f64,
) -> Result<FacePlan, SkinError> {
    let face = world.face(id);
    let surface = face.surface();
    let distance = distances[index[&id]];
    let signed = distance * facing_sign(face);
    // How far the face may grow beyond its boundary: the longest mitre at its sharp edges.
    let mut growth = 0.0;
    for lane in face.lanes() {
        let edge = lane.edge();
        let lanes = lanes_in(edge, index);
        let [first, second] = lanes.as_slice() else {
            continue;
        };
        // This face first: the mitre is measured from the image of the edge on its own offset.
        let (own_lane, other_lane) = if first.face().id() == id {
            (first, second)
        } else {
            (second, first)
        };
        let (da, db) = (distance, distances[index[&other_lane.face().id()]]);
        for k in 0..=EDGE_PLACES {
            let t = part_bound(edge.t0(), edge.t1(), EDGE_PLACES, k);
            let (a, b) = (
                normal_at(own_lane.face(), own_lane.pcurve().eval(t)),
                normal_at(other_lane.face(), other_lane.pcurve().eval(t)),
            );
            let p = edge.curve().eval(t);
            // Faces that lie apart along the edge do not meet: the edge fails when it is planned.
            let Some(meet) = mitre(p, a, b, da, db) else {
                continue;
            };
            let own_image = p + a * da;
            let Some(stretch) = stretch(surface, own_lane.pcurve().eval(t), signed, meet - own_image) else {
                // The distance reaches a centre of curvature: the offset of the surface fails below.
                continue;
            };
            growth = larger_exact(
                growth,
                meet.dist(own_image) * stretch,
                "lengths of mitres along the edges of a face, the longest of which bounds its growth",
            );
        }
    }
    let own = face.uv_box();
    // Beside the face its surface goes on as straight as it leaves the face, so that offsets of faces that are tangent
    // where they meet part beyond and meet what they grow towards.
    let surface = &surface.straight_beyond(own);
    let corners = [
        own.min,
        own.max,
        Vec2::new(own.min.x, own.max.y),
        Vec2::new(own.max.x, own.min.y),
    ];
    let reach = surface.parameter_reach(corners, growth * widen + LINEAR_RESOLUTION);
    let grown = Box2::new(own.min - reach, own.max + reach);
    // What of that the surface has: beyond an end of the surface there is nothing to offset.
    let region = surface.domain(grown).range;
    let found = surface.offset(signed, region).map_err(|_| SkinError::SurfaceEnds(id))?;
    Ok(FacePlan {
        region: region.translated(found.shift),
        surface: found.surface,
        shift: found.shift,
        distance,
        signed,
        deviation: found.deviation,
    })
}

/// Whether the faces of the two lanes `first` and `second` of `edge` are tangent along it for an offset by up to
/// `lever`: the edge is stored as smooth, or their normals agree at every place of it ([`agree`]).
fn is_smooth(edge: EdgeRef<'_>, first: LaneRef<'_>, second: LaneRef<'_>, lever: f64) -> bool {
    edge.is_smooth()
        || (0..=EDGE_PLACES).all(|k| {
            let t = part_bound(edge.t0(), edge.t1(), EDGE_PLACES, k);
            agree(
                normal_at(first.face(), first.pcurve().eval(t)),
                normal_at(second.face(), second.pcurve().eval(t)),
                lever,
            )
        })
}

/// The longer of two distances, as a lever: how far the offset of either face moves a point.
fn lever(da: f64, db: f64) -> f64 {
    larger_exact(
        da.abs(),
        db.abs(),
        "lengths as given, the longer of which is how far a point moves",
    )
}

/// The new geometry of `edge` ([`EdgePlan`]): its image for an edge of one face of the skin or between two faces that
/// are tangent along it and move by one distance, the branch of the intersection of the offsets of its two faces that
/// continues it for a sharp one ([`GeometricAlgorithmsSurface::branch_near`] at the mitre in the middle of the edge),
/// and for a step, a smooth edge between faces that move by different distances, its image on the offset of each.
///
/// # Errors
/// [`SkinError::EdgeLost`] where the offsets of the faces of a sharp edge do not meet near it or their intersection
/// fails.
fn edge_plan(
    edge: EdgeRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
) -> Result<Vec<(Image, EdgePlan)>, SkinError> {
    let lanes = lanes_in(edge, index);
    let plan_of = |face: FaceId| &faces[index[&face]].1;
    let range = (edge.t0(), edge.t1());
    let moved = |lane: &LaneRef<'_>| lane.pcurve().shifted(plan_of(lane.face().id()).shift);
    let sharp = match lanes.as_slice() {
        [first, second] if first.face().id() != second.face().id() => {
            let (da, db) = (
                plan_of(first.face().id()).distance,
                plan_of(second.face().id()).distance,
            );
            let sharp = !is_smooth(edge, *first, *second, lever(da, db));
            if !sharp && !same_distance(da, db) {
                // A step: the offsets lie apart along the edge, each with an image of it.
                return Ok(lanes
                    .iter()
                    .map(|lane| {
                        let plan = plan_of(lane.face().id());
                        let on_offset = moved(lane);
                        let (curve, deviation) = image(edge.curve(), range, lane.face().surface(), plan, &on_offset);
                        let deviation = larger_tolerance(deviation, plan.deviation);
                        let image = EdgePlan {
                            curve,
                            at: [range.0, range.1],
                            lanes: vec![(lane.id(), on_offset)],
                            reversed: false,
                            over: Vec::new(),
                            tol: floored_tolerance(larger_tolerance(edge.tolerance(), deviation)),
                        };
                        (Image::Step(edge.id(), lane.face().id()), image)
                    })
                    .collect());
            }
            sharp
        }
        _ => false,
    };
    if !sharp {
        // The image on the offset of the face of the first lane; on the offset of a second face tangent along the
        // edge it is the same curve within what the edge holds.
        let first = lanes[0];
        let plan = plan_of(first.face().id());
        let on_offset = moved(&first);
        let (curve, mut deviation) = image(edge.curve(), range, first.face().surface(), plan, &on_offset);
        let mut on = Vec::with_capacity(lanes.len());
        for lane in &lanes {
            let there = plan_of(lane.face().id());
            let pcurve = moved(lane);
            let off = curve.deviation_on_surface(&there.surface, &pcurve, range.0, range.1);
            deviation = larger_tolerance(deviation, larger_tolerance(off, there.deviation));
            on.push((lane.id(), pcurve));
        }
        return Ok(vec![(
            Image::Of(edge.id()),
            EdgePlan {
                curve,
                at: [range.0, range.1],
                lanes: on,
                reversed: false,
                over: Vec::new(),
                tol: floored_tolerance(larger_tolerance(edge.tolerance(), deviation)),
            },
        )]);
    }
    let lost = SkinError::EdgeLost(edge.id());
    let (first, second) = (lanes[0], lanes[1]);
    let (a, b) = (plan_of(first.face().id()), plan_of(second.face().id()));
    let reach = lever(a.distance, b.distance);
    // Where the offsets meet to first order: the mitre of the two normals along the edge.
    let mitre_at = |t: f64| {
        mitre(
            edge.curve().eval(t),
            normal_at(first.face(), first.pcurve().eval(t)),
            normal_at(second.face(), second.pcurve().eval(t)),
            a.distance,
            b.distance,
        )
        .ok_or(lost)
    };
    let region = search_region(a, b).ok_or(lost)?;
    let tol = floored_tolerance(larger_tolerance(
        edge.tolerance(),
        larger_tolerance(a.deviation, b.deviation),
    ));
    // The new edge continues the old one: its point beside the middle of the old edge is the one of both offsets near
    // the mitre there, and its curve the branch through it.
    let middle = (range.0 + range.1) / 2.0;
    let target = mitre_at(middle)?;
    let along = edge.curve().derivatives(middle, 1).at(1);
    let guess = BranchGuess {
        point: target,
        along: along.normalized().ok_or(lost)?,
        uv_a: moved(&first).eval(middle),
        uv_b: moved(&second).eval(middle),
    };
    // An edge that closes on itself (a ring, or one that starts and ends at one vertex) goes once around.
    let closes = match (edge.start(), edge.end()) {
        (Some(start), Some(end)) => start.id() == end.id(),
        _ => true,
    };
    // Where the faces are tangent at an end of the edge and move by one distance, the image of that end is a point of
    // both offsets with one normal, where they cross in two branches: the new edge runs straight through it.
    let mut through = Vec::new();
    if !closes && same_distance(a.distance, b.distance) {
        for t in [range.0, range.1] {
            let normal = normal_at(first.face(), first.pcurve().eval(t));
            if agree(normal, normal_at(second.face(), second.pcurve().eval(t)), reach) {
                through.push(edge.curve().eval(t) + normal * a.distance);
            }
        }
    }
    let found = a
        .surface
        .branch_near(&b.surface, &region, &guess, &through, tol)
        .map_err(|_| lost)?
        .ok_or(lost)?;
    let (branch, at_middle) = (&found.branch, found.at);
    // A point farther from the mitre than the faces moved is another meeting of the two surfaces.
    match compare_with_tolerance(branch.curve.eval(at_middle).dist(target), reach, tol) {
        Comparison::Less | Comparison::Within => {}
        Comparison::Greater => return Err(lost),
    }
    let reversed = compare_exact(
        branch.curve.derivatives(at_middle, 1).at(1).dot(along),
        0.0,
        "the tangents of an edge and of the intersection of the offsets of its faces, which run along each other: \
         the sign of their product tells whether in one direction",
    ) == Ordering::Less;
    // The branch of an edge that closes goes once around, from its start to its end in the direction of the edge.
    let ends = if reversed {
        [branch.t1, branch.t0]
    } else {
        [branch.t0, branch.t1]
    };
    let at = if closes {
        if !matches!(branch.ends, BranchEnds::Closed) {
            return Err(lost);
        }
        ends
    } else {
        // Near its mitre; where the offsets have none at an end of the edge, the branch runs on beyond the end of their
        // regions.
        [(range.0, ends[0]), (range.1, ends[1])]
            .map(|(t, end)| mitre_at(t).map_or(end, |near| branch.curve.project(near, branch.t0, branch.t1).0))
    };
    // The curves of the intersection, laid where the moved curves of the lanes lie on periodic surfaces.
    let laid = |plan: &FacePlan, pcurve: &PCurve, lane: &LaneRef<'_>| {
        plan.surface
            .unrolled_pcurve(pcurve, at_middle, moved(lane).eval(middle))
    };
    Ok(vec![(
        Image::Of(edge.id()),
        EdgePlan {
            curve: branch.curve.clone(),
            at,
            lanes: vec![
                (first.id(), laid(a, &branch.pcurve_a, &first)),
                (second.id(), laid(b, &branch.pcurve_b, &second)),
            ],
            reversed,
            over: vec![first.face().id(), second.face().id()],
            tol: floored_tolerance(larger_tolerance(tol, branch.tolerance())),
        },
    )])
}

/// Where the offsets `a` and `b` can meet: their regions, in the space where both have points; none where that is empty.
fn search_region(a: &FacePlan, b: &FacePlan) -> Option<SearchRegion> {
    let space = a
        .surface
        .bounding_box(a.region)
        .intersection(&b.surface.bounding_box(b.region));
    (!space.is_empty()).then(|| SearchRegion {
        uv_a: a.region,
        uv_b: b.region,
        space: space.expanded(LINEAR_RESOLUTION),
    })
}

/// The range of `curve` within `reach` of length of its parameter `at`, as far as the curve is defined; empty where
/// it is not defined at `at`.
fn around(curve: &Curve, at: f64, reach: f64) -> Option<(f64, f64)> {
    let by = curve.parameter_reach(at, reach);
    curve.domain(at - by, at + by).range.map(|range| range.ends())
}

/// The point of `curve` nearest to `point` around its parameter `at`: searched over the length `reach` on either side
/// of `at`, which grows as the search of [`vertex_plan`] does ([`MEET_REACH_GROWTH`], [`MEET_REACH_ATTEMPTS`]) while
/// the nearest point lies at an end of the range searched and the curve goes on beyond it. The parameter and the
/// distance; none where the curve is not defined at `at`.
///
/// # Cost
/// Up to [`MEET_REACH_ATTEMPTS`] projections onto the curve.
fn nearest_around(curve: &Curve, at: f64, point: Vec3, reach: f64) -> Option<(f64, f64)> {
    let mut reach = reach;
    let mut nearest = None;
    for _ in 0..MEET_REACH_ATTEMPTS {
        let Some((lo, hi)) = around(curve, at, reach) else {
            break;
        };
        let (t, d) = curve.project(point, lo, hi);
        nearest = Some((t, d));
        let at_end = |end: f64| compare_parameters(t, end) == Comparison::Within;
        // A nearest point at an end of the range lies there because the range ends, unless the curve ends there.
        let grown = around(curve, at, reach * MEET_REACH_GROWTH);
        let goes_on = grown.is_some_and(|(glo, ghi)| {
            (at_end(lo) && compare_parameters(glo, lo) == Comparison::Less)
                || (at_end(hi) && compare_parameters(ghi, hi) == Comparison::Greater)
        });
        if !goes_on {
            break;
        }
        reach *= MEET_REACH_GROWTH;
    }
    nearest
}

/// A new curve as it is searched for another: from the parameter `at`, with the tolerance `tol`, and the faces over
/// whose regions it is a branch ([`EdgePlan::over`]).
#[derive(Clone, Copy)]
struct Searched<'e> {
    curve: &'e Curve,
    at: f64,
    tol: f64,
    over: &'e [FaceId],
}

impl Searched<'_> {
    /// Whether the curve, searched over `reach`, ends within that because the offsets of its faces do, on its way to the
    /// point `towards` gives for an end: beyond the end its tangent comes nearer to that point.
    ///
    /// # Cost
    /// Up to two evaluations of the curve and of `towards`.
    fn is_cut_short(&self, reach: f64, towards: impl Fn(Vec3) -> Vec3) -> bool {
        let by = self.curve.parameter_reach(self.at, reach);
        let (Some((lo, hi)), false) = (around(self.curve, self.at, reach), self.over.is_empty()) else {
            return false;
        };
        [(lo, self.at - by, -1.0), (hi, self.at + by, 1.0)]
            .into_iter()
            .any(|(end, asked, out)| {
                let on = self.curve.derivatives(end, 1);
                let way = towards(on.at(0)) - on.at(0);
                compare_parameters(end, asked) != Comparison::Within
                    && on.at(1).normalized().is_some_and(|tangent| {
                        classify(way.dot(tangent * out), LINEAR_RESOLUTION) == Comparison::Greater
                    })
            })
    }

    /// The point of the curve nearest to `point` within `reach` of where it is searched from; `point` where it is not
    /// defined there.
    fn nearest(&self, point: Vec3, reach: f64) -> Vec3 {
        around(self.curve, self.at, reach)
            .map_or(point, |(lo, hi)| self.curve.eval(self.curve.project(point, lo, hi).0))
    }
}

/// Why a part of a plan does not work out: the failure, where nothing more can be planned, and the faces the plan may
/// work out over wider regions of, where their offsets may end before what was searched (empty if there are none).
struct Miss {
    error: SkinError,
    beyond: Vec<FaceId>,
}

impl From<SkinError> for Miss {
    fn from(error: SkinError) -> Miss {
        Miss {
            error,
            beyond: Vec::new(),
        }
    }
}

/// The new curve of `edges` that ends at `key` as it is searched from that end.
fn searched<'e>(key: (Image, usize), edges: &BTreeMap<Image, &'e EdgePlan>) -> Searched<'e> {
    let plan = edges[&key.0];
    Searched {
        curve: &plan.curve,
        at: plan.at[key.1],
        tol: plan.tol,
        over: &plan.over,
    }
}

/// Where the new curves `first` and `second` meet within their tolerances next to where they are searched from, over a
/// reach that grows from `reach` ([`MEET_REACH_GROWTH`], [`MEET_REACH_ATTEMPTS`]): the parameters on
/// both and their distance.
///
/// # Errors
/// Where they do not meet, the faces of those of them that are cut short on their way to the other
/// ([`Searched::is_cut_short`]).
///
/// # Cost
/// Up to [`MEET_REACH_ATTEMPTS`] closest approaches of two curves.
fn meet(first: Searched<'_>, second: Searched<'_>, reach: f64) -> Result<(f64, f64, f64), Vec<FaceId>> {
    let within = first.tol + second.tol;
    let (mut reach, mut last) = (reach, reach);
    for _ in 0..MEET_REACH_ATTEMPTS {
        let over_first = around(first.curve, first.at, reach).ok_or_else(Vec::new)?;
        let over_second = around(second.curve, second.at, reach).ok_or_else(Vec::new)?;
        let met = first
            .curve
            .meeting_near(over_first, second.curve, over_second, within, (first.at, second.at))
            .map_err(|_| Vec::new())?;
        if let Some(met) = met {
            return Ok(met);
        }
        last = reach;
        reach *= MEET_REACH_GROWTH;
    }
    let mut beyond = Vec::new();
    for (curve, other) in [(&first, &second), (&second, &first)] {
        if curve.is_cut_short(last, |end| other.nearest(end, last)) {
            beyond.extend_from_slice(curve.over);
        }
    }
    Err(beyond)
}

/// A corner of a face of the skin at a vertex: two lanes of one of its loops, one ending at the vertex and the next
/// starting there.
#[derive(Clone, Copy)]
struct Corner<'w> {
    face: FaceId,
    into: LaneRef<'w>,
    out: LaneRef<'w>,
}

/// The corners of the faces of the skin (`index` by their IDs) at `vertex`, in the order of its faces and their loops.
fn corners_at<'w>(vertex: VertexRef<'w>, index: &BTreeMap<FaceId, usize>) -> Vec<Corner<'w>> {
    let here = |v: Option<VertexRef<'_>>| v.is_some_and(|v| v.id() == vertex.id());
    let mut corners: Vec<Corner<'w>> = Vec::new();
    for face in vertex.faces().filter(|f| index.contains_key(&f.id())) {
        for l in face.loops() {
            let lanes: Vec<LaneRef<'w>> = l.lanes().collect();
            for k in 0..lanes.len() {
                let (into, out) = (lanes[k], lanes[(k + 1) % lanes.len()]);
                if here(into.end_vertex()) && !corners.iter().any(|c| c.into.id() == into.id()) {
                    corners.push(Corner {
                        face: face.id(),
                        into,
                        out,
                    });
                }
            }
        }
    }
    corners
}

/// The place of `point` among `points` (each with its tolerance): that of one it coincides with within both
/// tolerances, which takes the larger of them, or a new one.
fn place(points: &mut Vec<(Vec3, f64)>, point: Vec3, tol: f64) -> usize {
    match points.iter().position(|&(p, own)| p.coincides(point, own + tol)) {
        Some(k) => {
            points[k].1 = larger_tolerance(points[k].1, tol);
            k
        }
        None => {
            points.push((point, tol));
            points.len() - 1
        }
    }
}

/// The end at `vertex` of the image of the edge of `lane` on the face of the lane: the image and the end of the edge
/// there (0 its start, 1 its end), for a lane that ends at the vertex (`entering`) or starts there.
fn lane_end(lane: LaneRef<'_>, entering: bool, steps: &BTreeSet<EdgeId>) -> (Image, usize) {
    let end = match (lane.direction(), entering) {
        (Direction::Along, true) | (Direction::Against, false) => 1,
        (Direction::Along, false) | (Direction::Against, true) => 0,
    };
    (Image::of_lane(lane, steps), end)
}

/// The new points of `vertex` where a step edge ends at it ([`VertexPlan`]), by the rule of steps: an edge that ends at
/// the vertex where a face of it has a step there ends where it meets the image of the step on that face; a step
/// image ends where it meets the other edge of its face there. Where the two edges of a corner of a face end at
/// different points, the line between them is an edge of that face and of the step face; lines with the same ends are
/// one edge, which every step face at the vertex closes and which has exactly two faces.
///
/// # Errors
/// [`SkinError::VertexSplits`] where two edges do not meet, an edge meets two steps at different points, or an edge
/// has a corner of no step at both its faces; [`SkinError::Steps`] with the step whose face does not close: its images
/// end at one point, or its end at the vertex is no edge of exactly two faces, or such an edge does not lie on the
/// offset of its face.
///
/// # Cost
/// Per corner of a face at the vertex a closest approach of two curves, per new edge at most its curve on a face.
fn step_vertex_plan(
    vertex: VertexRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<Image, &EdgePlan>,
    steps: &BTreeSet<EdgeId>,
    reach: f64,
) -> Result<VertexPlan, Miss> {
    let splits = SkinError::VertexSplits(vertex.id());
    let corners = corners_at(vertex, index);
    // Per end of a new edge at the vertex: where it ends, its parameter there and the tolerance of that point.
    let mut ends: BTreeMap<(Image, usize), (Vec3, f64, f64)> = BTreeMap::new();
    let mut record = |key: (Image, usize), point: Vec3, at: f64, tol: f64| -> Result<(), SkinError> {
        match ends.get(&key) {
            Some(&(was, _, was_tol)) if !was.coincides(point, was_tol + tol) => Err(splits),
            Some(_) => Ok(()),
            None => {
                ends.insert(key, (point, at, tol));
                Ok(())
            }
        }
    };
    for corner in &corners {
        let (a, b) = (lane_end(corner.into, true, steps), lane_end(corner.out, false, steps));
        if !steps.contains(&corner.into.edge().id()) && !steps.contains(&corner.out.edge().id()) {
            continue;
        }
        let (first, second) = (edges[&a.0], edges[&b.0]);
        let (t, s, gap) =
            meet(searched(a, edges), searched(b, edges), reach).map_err(|beyond| Miss { error: splits, beyond })?;
        let point = (first.curve.eval(t) + second.curve.eval(s)) * 0.5;
        let tol = larger_tolerance(vertex.tolerance(), gap);
        record(a, point, t, tol)?;
        record(b, point, s, tol)?;
    }
    // Every end of a new edge has its point: an edge whose corners have no step at either face would have to meet its
    // neighbours somewhere else.
    for corner in &corners {
        for key in [lane_end(corner.into, true, steps), lane_end(corner.out, false, steps)] {
            if !ends.contains_key(&key) {
                return Err(splits.into());
            }
        }
    }
    // The points: the ends that coincide within their tolerances are one.
    let mut points: Vec<(Vec3, f64)> = Vec::new();
    let mut on = BTreeMap::new();
    for (&key, &(point, at, tol)) in &ends {
        let k = place(&mut points, point, tol);
        on.insert(key, (k, at));
    }
    let point_of = |key: (Image, usize)| on[&key].0;
    // The lines between points: the split corners of faces without a step there, and the ends of the step faces.
    // Per line its ends, the faces whose corner it splits (with the lane after which it runs) and the steps it closes.
    struct Line {
        ends: [usize; 2],
        faces: Vec<(FaceId, LaneId)>,
        steps: Vec<EdgeId>,
    }
    let mut lines: Vec<Line> = Vec::new();
    let mut add = |ends: [usize; 2], face: Option<(FaceId, LaneId)>, step: Option<EdgeId>| {
        let same = |e: &[usize; 2]| (e[0] == ends[0] && e[1] == ends[1]) || (e[0] == ends[1] && e[1] == ends[0]);
        let at = match lines.iter().position(|line| same(&line.ends)) {
            Some(at) => at,
            None => {
                lines.push(Line {
                    ends,
                    faces: Vec::new(),
                    steps: Vec::new(),
                });
                lines.len() - 1
            }
        };
        lines[at].faces.extend(face);
        lines[at].steps.extend(step);
    };
    for corner in &corners {
        let (a, b) = (lane_end(corner.into, true, steps), lane_end(corner.out, false, steps));
        let (pa, pb) = (point_of(a), point_of(b));
        if pa != pb {
            add([pa, pb], Some((corner.face, corner.into.id())), None);
        }
    }
    // Per step at the vertex the ends of its two images there, one on each face.
    let mut images: BTreeMap<EdgeId, Vec<(Image, usize)>> = BTreeMap::new();
    for corner in &corners {
        for (lane, entering) in [(corner.into, true), (corner.out, false)] {
            if steps.contains(&lane.edge().id()) {
                let key = lane_end(lane, entering, steps);
                let list = images.entry(lane.edge().id()).or_default();
                if !list.contains(&key) {
                    list.push(key);
                }
            }
        }
    }
    for (step, ends) in images {
        let failed = SkinError::Steps(step);
        let [first, second] = ends[..] else {
            return Err(failed.into());
        };
        let (p, q) = (point_of(first), point_of(second));
        if p == q {
            return Err(failed.into());
        }
        add([p, q], None, Some(step));
    }
    let mut planned = Vec::with_capacity(lines.len());
    for Line {
        ends,
        faces: on_faces,
        steps: on_steps,
    } in lines
    {
        // A corner of a face split where no step face closes it would leave a hole.
        let failed = on_steps.first().map_or(splits, |&step| SkinError::Steps(step));
        if on_faces.len() + on_steps.len() != 2 || on_steps.is_empty() {
            return Err(failed.into());
        }
        let (from, to) = (points[ends[0]].0, points[ends[1]].0);
        let (curve, length) = line_between(from, to).ok_or(failed)?;
        let tol = floored_tolerance(larger_tolerance(points[ends[0]].1, points[ends[1]].1));
        let mut on_offsets = Vec::with_capacity(on_faces.len());
        for (face, lane) in on_faces {
            let plan = &faces[index[&face]].1;
            let (pcurve, off) = on_side(&plan.surface, &curve, (0.0, length), false).ok_or(failed)?;
            match classify(off, tol) {
                Comparison::Less | Comparison::Within => {}
                Comparison::Greater => return Err(failed.into()),
            }
            on_offsets.push((face, lane, pcurve));
        }
        planned.push(CornerPlan {
            ends,
            curve,
            range: (0.0, length),
            faces: on_offsets,
            steps: on_steps,
            tol,
        });
    }
    Ok(VertexPlan {
        points,
        on,
        corners: planned,
    })
}

/// The new place of `vertex` ([`VertexPlan`]). Where all its faces of the skin move by one distance and their images
/// of it agree, its image. Otherwise the point where the new curves of the two edges that meet most steeply at it
/// come closest, searched along both from where they were, over a reach that grows until they meet
/// ([`MEET_REACH_FIRST`]); every other edge of the vertex has to pass that point within its tolerance, searched along
/// it the same way ([`nearest_around`]). Where a step edge ends at the vertex, the rule of steps
/// ([`step_vertex_plan`]).
///
/// # Errors
/// [`SkinError::VertexSplits`] where the two edges do not meet within their tolerances, or another edge does not pass
/// the point; those of [`step_vertex_plan`].
fn vertex_plan(
    vertex: VertexRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<Image, &EdgePlan>,
    steps: &BTreeSet<EdgeId>,
) -> Result<VertexPlan, Miss> {
    let splits = SkinError::VertexSplits(vertex.id());
    let p = vertex.point();
    // The ends of the edges of the skin at the vertex, with the parameter of the old edge there.
    let mut uses: Vec<(EdgeRef<'_>, usize, f64)> = Vec::new();
    for edge in vertex
        .edges()
        .filter(|edge| edges.contains_key(&Image::Of(edge.id())) || steps.contains(&edge.id()))
    {
        for (end, at, t) in [(0, edge.start(), edge.t0()), (1, edge.end(), edge.t1())] {
            let here = at.is_some_and(|v| v.id() == vertex.id());
            if here && !uses.iter().any(|(e, k, _)| e.id() == edge.id() && *k == end) {
                uses.push((edge, end, t));
            }
        }
    }
    // The normals of the faces of the skin around the vertex, with the distances of the faces.
    let mut normals: Vec<(Vec3, f64)> = Vec::new();
    for (edge, _, t) in &uses {
        for lane in lanes_in(*edge, index) {
            let distance = faces[index[&lane.face().id()]].1.distance;
            normals.push((normal_at(lane.face(), lane.pcurve().eval(*t)), distance));
        }
    }
    let (first, distance) = *normals
        .first()
        .expect("a vertex of the skin lies on an edge with a lane in it");
    let reach_of = normals.iter().fold(0.0, |most, (_, d)| lever(most, *d));
    if uses.iter().any(|(edge, _, _)| steps.contains(&edge.id())) {
        return step_vertex_plan(vertex, index, faces, edges, steps, MEET_REACH_FIRST * reach_of);
    }
    let guess = |edge: EdgeRef<'_>, end: usize| edges[&Image::Of(edge.id())].at[end];
    if normals
        .iter()
        .all(|(n, d)| same_distance(distance, *d) && agree(first, *n, reach_of))
    {
        // Every curve at the vertex is an image, with the parameter of the old one.
        return Ok(VertexPlan {
            points: vec![(p + first * distance, vertex.tolerance())],
            on: uses
                .iter()
                .map(|(edge, end, _)| ((Image::Of(edge.id()), *end), (0, guess(*edge, *end))))
                .collect(),
            corners: Vec::new(),
        });
    }
    let reach = MEET_REACH_FIRST * reach_of;
    // Where the curves may meet beyond the regions of their faces, that is searched before the vertex is split.
    common_point(vertex, &uses, edges, reach)
        .or_else(|beyond| {
            if beyond.is_empty() {
                split_vertex_plan(vertex, index, faces, edges, reach)
            } else {
                Err(beyond)
            }
        })
        .map_err(|beyond| Miss { error: splits, beyond })
}

/// The new place of `vertex` where the new curves of all its edges meet in one point ([`vertex_plan`]): `uses` are the
/// ends of its edges with the parameters of the old edges there, `edges` the new edges, and `reach` is how far an edge is
/// first searched.
///
/// # Errors
/// Where they do not, the faces of those curves that are cut short on their way to the others.
///
/// # Cost
/// A closest approach of two curves, and a projection onto every other one.
fn common_point(
    vertex: VertexRef<'_>,
    uses: &[(EdgeRef<'_>, usize, f64)],
    edges: &BTreeMap<Image, &EdgePlan>,
    reach: f64,
) -> Result<VertexPlan, Vec<FaceId>> {
    // The two edges that meet most steeply: the largest sine between their tangents at the vertex.
    let tangent = |edge: EdgeRef<'_>, t: f64| edge.curve().derivatives(t, 1).at(1).normalized();
    let mut steepest: Option<(usize, usize, f64)> = None;
    for i in 0..uses.len() {
        for j in i + 1..uses.len() {
            let (Some(a), Some(b)) = (tangent(uses[i].0, uses[i].2), tangent(uses[j].0, uses[j].2)) else {
                continue;
            };
            let sine = a.cross(b).length();
            let steeper = steepest.is_none_or(|(_, _, most)| {
                compare_exact(
                    sine,
                    most,
                    "sines between tangents, the largest of which is taken; a tie keeps the first",
                ) == Ordering::Greater
            });
            if steeper {
                steepest = Some((i, j, sine));
            }
        }
    }
    let (i, j, _) = steepest.ok_or_else(Vec::new)?;
    let plan = |k: usize| edges[&Image::Of(uses[k].0.id())];
    let (first, second) = (plan(i), plan(j));
    let within = first.tol + second.tol;
    let key = |k: usize| (Image::Of(uses[k].0.id()), uses[k].1);
    let (t, s, gap) = meet(searched(key(i), edges), searched(key(j), edges), reach)?;
    let point = (first.curve.eval(t) + second.curve.eval(s)) * 0.5;
    let mut on = BTreeMap::new();
    on.insert((Image::Of(uses[i].0.id()), uses[i].1), (0, t));
    on.insert((Image::Of(uses[j].0.id()), uses[j].1), (0, s));
    let mut tol = larger_tolerance(vertex.tolerance(), gap);
    for (k, (edge, end, _)) in uses.iter().enumerate() {
        if k == i || k == j {
            continue;
        }
        let other = plan(k);
        let curve = searched((Image::Of(edge.id()), *end), edges);
        let (at, off) = nearest_around(curve.curve, curve.at, point, reach).ok_or_else(Vec::new)?;
        match compare_with_tolerance(off, 0.0, other.tol + within) {
            Comparison::Less | Comparison::Within => {}
            Comparison::Greater => {
                let short = curve.is_cut_short(curve.curve.eval(curve.at).dist(point), |_| point);
                return Err(if short { curve.over.to_vec() } else { Vec::new() });
            }
        }
        tol = larger_tolerance(tol, off);
        on.insert((Image::Of(edge.id()), *end), (0, at));
    }
    Ok(VertexPlan {
        points: vec![(point, tol)],
        on,
        corners: Vec::new(),
    })
}

/// The other direction.
fn opposite(direction: Direction) -> Direction {
    match direction {
        Direction::Along => Direction::Against,
        Direction::Against => Direction::Along,
    }
}

/// The step face at the step edge `edge` ([`StepPlan`]) with the images `images` (each with its plan and its range):
/// the ruled side along the normal of its faces between their offsets ([`ruled_side`]), bounded by the two images and
/// by the corners that close it at the vertices of the edge ([`step_vertex_plan`]). Each image runs in it against the
/// lane of the image in its face, and the face lies left of its lanes, which tells its facing.
///
/// # Errors
/// [`SkinError::Steps`] where no ruled side holds the images and the corners.
///
/// # Cost
/// That of [`ruled_side`].
fn step_plan(
    edge: EdgeRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    images: &[(Image, &EdgePlan, (f64, f64))],
    vertices: &BTreeMap<VertexId, &VertexPlan>,
) -> Result<StepPlan, SkinError> {
    let failed = SkinError::Steps(edge.id());
    let lanes = lanes_in(edge, index);
    let (&[a, b], &[image_a, image_b]) = (lanes.as_slice(), images) else {
        return Err(failed);
    };
    let image_on = |lane: LaneRef<'_>| -> Result<(Image, &EdgePlan, (f64, f64)), SkinError> {
        [image_a, image_b]
            .into_iter()
            .find(|(image, _, _)| *image == Image::Step(edge.id(), lane.face().id()))
            .ok_or(failed)
    };
    let (on_a, on_b) = (image_on(a)?, image_on(b)?);
    let (da, db) = (
        faces[index[&a.face().id()]].1.distance,
        faces[index[&b.face().id()]].1.distance,
    );
    // The images run in the step against their lanes in the faces: the image on a from the vertex it ends at in a.
    let (dir_a, dir_b) = (opposite(a.direction()), opposite(b.direction()));
    // The end of the edge at which the image on a ends, as it runs in the step.
    let end_a = match dir_a {
        Direction::Along => 1,
        Direction::Against => 0,
    };
    let vertex_at = |end: usize| if end == 1 { edge.end() } else { edge.start() };
    // The corner that closes the step at the end `end` of the edge: the vertex, its place there, and its direction in
    // the step, which leaves the end of the image that arrives there.
    let corner_at =
        |end: usize, arriving: (Image, &EdgePlan, (f64, f64))| -> Result<(VertexId, usize, Direction), SkinError> {
            let vertex = vertex_at(end).ok_or(failed)?;
            let plan = vertices[&vertex.id()];
            let k = plan
                .corners
                .iter()
                .position(|c| c.steps.contains(&edge.id()))
                .ok_or(failed)?;
            let from = plan.on[&(arriving.0, end)].0;
            let direction = if plan.corners[k].ends[0] == from {
                Direction::Along
            } else {
                Direction::Against
            };
            Ok((vertex.id(), k, direction))
        };
    let ring = edge.is_ring();
    let corners = if ring {
        Vec::new()
    } else {
        // At the end of the image on a, then at the other end, where the image on b arrives.
        vec![corner_at(end_a, on_a)?, corner_at(1 - end_a, on_b)?]
    };
    let closing: Vec<(&Curve, (f64, f64))> = corners
        .iter()
        .map(|&(vertex, k, _)| {
            let corner = &vertices[&vertex].corners[k];
            (&corner.curve, corner.range)
        })
        .collect();
    let (lo, hi) =
        if compare_exact(da, db, "distances of faces as given, ordered for the range of the step") == Ordering::Less {
            (da, db)
        } else {
            (db, da)
        };
    let tol = floored_tolerance(larger_tolerance(on_a.1.tol, on_b.1.tol));
    let (curve_a, range_a) = (&on_a.1.curve, on_a.2);
    // The face lies left of its lanes: from the image on a towards that on b, along the normal by db − da.
    let facing = |surface: &Surface, region: Box2| {
        let middle = (range_a.0 + range_a.1) / 2.0;
        let tangent = curve_a.derivatives(middle, 1).at(1);
        let tangent = match dir_a {
            Direction::Along => tangent,
            Direction::Against => -tangent,
        };
        let towards = normal_along(a, (edge.t0() + edge.t1()) / 2.0) * (db - da);
        let (uv, _) = surface.project(curve_a.eval(middle), region);
        match compare_exact(
            surface.normal(uv.x, uv.y).cross(tangent).dot(towards),
            0.0,
            "the direction into a step face from one image against the other image, which lies to one side of it",
        ) {
            Ordering::Greater => Some(Facing::Outward),
            Ordering::Less => Some(Facing::Inward),
            Ordering::Equal => None,
        }
    };
    // The step spans the edge where both images do: they keep the parameter of the edge.
    let along = (
        larger_exact(
            on_a.2.0,
            on_b.2.0,
            "parameters of images of one edge, which share its parameter",
        ),
        smaller_exact(
            on_a.2.1,
            on_b.2.1,
            "parameters of images of one edge, which share its parameter",
        ),
    );
    let side = ruled_side(
        a,
        along,
        (lo, hi),
        &[(curve_a, range_a), (&on_b.1.curve, on_b.2)],
        &closing,
        tol,
        facing,
    )
    .map_err(|_: SideMiss| failed)?;
    let mut pcurves = side.images.into_iter();
    let (pcurve_a, pcurve_b) = (pcurves.next().ok_or(failed)?, pcurves.next().ok_or(failed)?);
    let loops = if ring {
        vec![
            vec![(StepEdge::Image(on_a.0), dir_a, pcurve_a)],
            vec![(StepEdge::Image(on_b.0), dir_b, pcurve_b)],
        ]
    } else {
        let mut across = side.closing.into_iter();
        let (first, second) = (corners[0], corners[1]);
        vec![vec![
            (StepEdge::Image(on_a.0), dir_a, pcurve_a),
            (
                StepEdge::Corner(first.0, first.1),
                first.2,
                across.next().ok_or(failed)?,
            ),
            (StepEdge::Image(on_b.0), dir_b, pcurve_b),
            (
                StepEdge::Corner(second.0, second.1),
                second.2,
                across.next().ok_or(failed)?,
            ),
        ]]
    };
    Ok(StepPlan {
        edge: edge.id(),
        surface: side.surface,
        facing: side.facing,
        loops,
        deviation: side.deviation,
    })
}

/// Adds `found` to the misses of a plan: their faces with the error of the first. Ends the plan with `found` where it
/// names no faces.
fn collect(missed: &mut Option<Miss>, found: Miss) -> Result<(), Miss> {
    if found.beyond.is_empty() {
        return Err(found);
    }
    match missed {
        Some(miss) => miss.beyond.extend(found.beyond),
        None => *missed = Some(found),
    }
    Ok(())
}

/// The parts of a plan over the offsets of its faces ([`planned_edges`]), as in [`Plan`].
struct PlannedEdges {
    edges: Vec<(Image, EdgePlan)>,
    /// The step edges.
    steps: BTreeSet<EdgeId>,
    vertices: Vec<(VertexId, VertexPlan)>,
    ranges: Vec<(f64, f64)>,
}

/// The new edges, the step edges, the new vertices and the ranges of the new edges of a plan over the offsets of its
/// faces `faces` ([`edge_plan`], [`vertex_plan`], [`new_range`]), for the edges `edge_ids` and the vertices
/// `vertex_ids` of the faces.
///
/// # Errors
/// Those of [`edge_plan`], [`vertex_plan`] and [`new_range`].
fn planned_edges(
    world: &World,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edge_ids: &[EdgeId],
    vertex_ids: &[VertexId],
) -> Result<PlannedEdges, Miss> {
    // The faces a part of the plan may work out over wider regions of, with the first failure that names some: the rest is
    // planned on, to widen all of them at once.
    let mut missed: Option<Miss> = None;
    // The offsets of the faces of an edge that is lost may meet beyond the regions they were planned over.
    let of_edge = |error: SkinError| {
        let beyond = match error {
            SkinError::EdgeLost(edge) => lanes_in(world.edge(edge), index)
                .iter()
                .map(|lane| lane.face().id())
                .collect(),
            SkinError::SurfaceEnds(_)
            | SkinError::Collapses(_)
            | SkinError::Steps(_)
            | SkinError::Crosses(..)
            | SkinError::VertexSplits(_)
            | SkinError::LoopsPass(_) => Vec::new(),
        };
        Miss { error, beyond }
    };
    let mut edge_plans = Vec::with_capacity(edge_ids.len());
    for &id in edge_ids {
        match edge_plan(world.edge(id), index, faces) {
            Ok(plans) => edge_plans.extend(plans),
            Err(error) => collect(&mut missed, of_edge(error))?,
        }
    }
    if let Some(miss) = missed {
        return Err(miss);
    }
    let mut missed: Option<Miss> = None;
    let steps: BTreeSet<EdgeId> = edge_plans
        .iter()
        .filter_map(|(image, _)| match image {
            Image::Step(edge, _) => Some(*edge),
            Image::Of(_) => None,
        })
        .collect();
    let by_edge: BTreeMap<Image, &EdgePlan> = edge_plans.iter().map(|(image, plan)| (*image, plan)).collect();
    let mut vertex_plans = Vec::with_capacity(vertex_ids.len());
    for &id in vertex_ids {
        match vertex_plan(world.vertex(id), index, faces, &by_edge, &steps) {
            Ok(plan) => vertex_plans.push((id, plan)),
            Err(found) => collect(&mut missed, found)?,
        }
    }
    if let Some(miss) = missed {
        return Err(miss);
    }
    let by_vertex: BTreeMap<VertexId, &VertexPlan> = vertex_plans.iter().map(|(id, v)| (*id, v)).collect();
    let mut ranges = Vec::with_capacity(edge_plans.len());
    for (image, edge) in &edge_plans {
        ranges.push(new_range(world.edge(image.edge()), *image, edge, &by_vertex).map_err(of_edge)?);
    }
    Ok(PlannedEdges {
        edges: edge_plans,
        steps,
        vertices: vertex_plans,
        ranges,
    })
}

/// The plan of the skin of `faces`, each at its distance in `distances` (same index), read from the world without
/// changing it ([`crate::OperationsWorld::offset_faces`] names the rule and the failures). Every face is offset over
/// its box grown to the mitres of its edges ([`face_plan`]); where what is searched lies beyond the regions of its
/// faces ([`Miss`]: the offsets of an edge do not meet within them, or a new curve ends there on its way to its
/// vertex), the growth of these faces doubles ([`MEET_REACH_GROWTH`]) and the edges are planned again, up to
/// [`MEET_REACH_ATTEMPTS`] times per face, as the search for a vertex grows.
///
/// # Preconditions
/// At least one face, each named once; as many distances as faces, all finite and not all zero.
///
/// # Cost
/// Per face an offset of its surface over its box, per sharp edge the tracing of one branch of two offsets, per vertex where
/// faces meet sharply a closest approach of two curves; per widening the offsets of two faces again and all edges and
/// vertices.
pub(crate) fn planned(world: &World, faces: &[FaceId], distances: &[f64]) -> Result<Plan, SkinError> {
    assert!(!faces.is_empty(), "a skin is the offset of at least one face");
    assert!(
        faces.iter().enumerate().all(|(k, face)| !faces[..k].contains(face)),
        "the faces of a skin are named once each"
    );
    let zero = |d: &f64| compare_exact(*d, 0.0, "a distance as given, checked as the precondition") == Ordering::Equal;
    assert!(
        distances.len() == faces.len() && distances.iter().all(|d| d.is_finite()) && !distances.iter().all(zero),
        "a skin has a finite distance per face, not all zero, got {distances:?} for {} faces",
        faces.len()
    );
    let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
    // The edges and the vertices in the order they first occur in the loops of the faces.
    let mut edge_ids: Vec<EdgeId> = Vec::new();
    let mut vertex_ids: Vec<VertexId> = Vec::new();
    for &face in faces {
        for lane in world.face(face).lanes() {
            let edge = lane.edge();
            if !edge_ids.contains(&edge.id()) {
                edge_ids.push(edge.id());
                for vertex in [edge.start(), edge.end()].into_iter().flatten() {
                    if !vertex_ids.contains(&vertex.id()) {
                        vertex_ids.push(vertex.id());
                    }
                }
            }
        }
    }
    let mut widen = vec![1.0; faces.len()];
    let mut widenings = vec![0; faces.len()];
    let mut face_plans = Vec::with_capacity(faces.len());
    for &id in faces {
        face_plans.push((id, face_plan(world, id, &index, distances, 1.0)?));
    }
    let PlannedEdges {
        edges: mut edge_plans,
        steps,
        vertices: mut vertex_plans,
        ranges,
    } = loop {
        let Miss { error, beyond } = match planned_edges(world, &index, &face_plans, &edge_ids, &vertex_ids) {
            Ok(planned) => break planned,
            Err(miss) => miss,
        };
        // What was searched lies beyond the regions of these faces: they widen.
        let wider: BTreeSet<usize> = beyond
            .iter()
            .map(|face| index[face])
            .filter(|&k| widenings[k] + 1 < MEET_REACH_ATTEMPTS)
            .collect();
        if wider.is_empty() {
            return Err(error);
        }
        for k in wider {
            widenings[k] += 1;
            widen[k] *= MEET_REACH_GROWTH;
            face_plans[k].1 = face_plan(world, faces[k], &index, distances, widen[k])?;
        }
    };
    let by_vertex: BTreeMap<VertexId, &VertexPlan> = vertex_plans.iter().map(|(id, v)| (*id, v)).collect();
    let mut step_plans = Vec::with_capacity(steps.len());
    for &step in &steps {
        let images: Vec<(Image, &EdgePlan, (f64, f64))> = edge_plans
            .iter()
            .zip(&ranges)
            .filter(|((image, _), _)| image.edge() == step)
            .map(|((image, plan), range)| (*image, plan, *range))
            .collect();
        step_plans.push(step_plan(world.edge(step), &index, &face_plans, &images, &by_vertex)?);
    }
    // The images of a step and the corners of its face lie on it within its deviation.
    for step in &step_plans {
        for (image, plan) in &mut edge_plans {
            if image.edge() == step.edge {
                plan.tol = larger_tolerance(plan.tol, step.deviation);
            }
        }
    }
    for (_, vertex) in &mut vertex_plans {
        for corner in &mut vertex.corners {
            let deviation = step_plans
                .iter()
                .filter(|s| corner.steps.contains(&s.edge))
                .fold(0.0, |most, s| larger_tolerance(most, s.deviation));
            corner.tol = floored_tolerance(larger_tolerance(corner.tol, deviation));
        }
    }
    let plan = Plan {
        faces: face_plans,
        edges: edge_plans,
        vertices: vertex_plans,
        ranges,
        steps: step_plans,
    };
    for &face in faces {
        if !loops_keep_sides(world.face(face), &plan, &index) {
            return Err(SkinError::LoopsPass(face));
        }
    }
    Ok(plan)
}

/// The places along a lane at which a loop is tested against the other loops of its face: its start and its middle.
const LOOP_PLACES: [f64; 2] = [0.0, 0.5];

/// A lane as the side test of loops reads it ([`side_of`]): the curve of its edge, its curve on the surface, its range
/// and whether it runs along the curve.
struct SideLane<'a> {
    curve: &'a Curve,
    pcurve: &'a PCurve,
    range: (f64, f64),
    along: bool,
}

impl SideLane<'_> {
    /// The parameter at the part `part` of the lane in its direction (0 its start, 1 its end).
    fn at(&self, part: f64) -> f64 {
        let (t0, t1) = self.range;
        if self.along {
            t0 + (t1 - t0) * part
        } else {
            t1 - (t1 - t0) * part
        }
    }
}

/// On which side of the loop `lanes` (in the order of the loop) on the surface `surface` (with the normal of the
/// face, `sign` against that of the surface) the point `p` lies, seen at the point q of the loop nearest to it. The
/// face lies left of every lane, in the direction normal × tangent; the part of p − q in the tangent plane at q,
/// measured along that direction against the linear resolution, tells the side:
///
/// | q lies | p is on the side of the face where it lies |
/// |---|---|
/// | inside a lane | left of the lane |
/// | at the corner of two lanes that turns left (towards the face) | left of both |
/// | at the corner of two lanes that turns right | left of either |
/// | at a corner without a turn (the lanes run on into each other) | left of the lane before it |
///
/// Greater on the side of the face, Less on the other; Equal for a point on the loop within the linear resolution,
/// which lies on neither side, and for a loop without lanes.
///
/// # Cost
/// A projection onto the curve of every lane of the loop.
fn side_of(lanes: &[SideLane<'_>], surface: &Surface, sign: f64, p: Vec3) -> Ordering {
    let mut nearest: Option<(usize, f64, f64)> = None;
    for (k, lane) in lanes.iter().enumerate() {
        let (t, d) = lane.curve.project(p, lane.range.0, lane.range.1);
        let nearer = nearest.is_none_or(|(_, _, least)| {
            compare_exact(
                d,
                least,
                "distances of a point from the lanes of a loop, the least of which is taken",
            ) == Ordering::Less
        });
        if nearer {
            nearest = Some((k, t, d));
        }
    }
    let Some((k, t, _)) = nearest else {
        return Ordering::Equal;
    };
    let lane = &lanes[k];
    let q = lane.curve.eval(t);
    let uv = lane.pcurve.eval(t);
    let normal = surface.normal(uv.x, uv.y) * sign;
    let off = p - q;
    let across = off - normal * off.dot(normal);
    // The unit tangent of a lane at the parameter `at` in the direction of the loop; none where it has no direction.
    let tangent = |lane: &SideLane<'_>, at: f64| {
        let direction = lane.curve.derivatives(at, 1).at(1).normalized()?;
        Some(if lane.along { direction } else { -direction })
    };
    // The side of p across a lane of that tangent: its distance from the lane along the direction into the face.
    let left_of = |tangent: Option<Vec3>| match tangent {
        Some(tangent) => match classify(across.dot(normal.cross(tangent)), LINEAR_RESOLUTION) {
            Comparison::Greater => Ordering::Greater,
            Comparison::Less => Ordering::Less,
            Comparison::Within => Ordering::Equal,
        },
        None => Ordering::Equal,
    };
    let n = lanes.len();
    let at_end = |part: f64| match compare_parameters(t, lane.at(part)) {
        Comparison::Within => true,
        Comparison::Less | Comparison::Greater => false,
    };
    let corner = if at_end(1.0) {
        Some((k, (k + 1) % n))
    } else if at_end(0.0) {
        Some(((k + n - 1) % n, k))
    } else {
        None
    };
    let Some((before, after)) = corner.filter(|(before, after)| before != after) else {
        return left_of(tangent(lane, t));
    };
    let (incoming, outgoing) = (
        tangent(&lanes[before], lanes[before].at(1.0)),
        tangent(&lanes[after], lanes[after].at(0.0)),
    );
    let (a, b) = (left_of(incoming), left_of(outgoing));
    if a == Ordering::Equal || b == Ordering::Equal {
        return Ordering::Equal;
    }
    let inside = |side: Ordering| side == Ordering::Greater;
    // The sine of the turn of the loop at the corner, against the angular resolution.
    let turn = match (incoming, outgoing) {
        (Some(incoming), Some(outgoing)) => classify(incoming.cross(outgoing).dot(normal), ANGULAR_RESOLUTION),
        _ => Comparison::Within,
    };
    let on_the_face = match turn {
        Comparison::Greater => inside(a) && inside(b),
        Comparison::Less => inside(a) || inside(b),
        Comparison::Within => inside(a),
    };
    if on_the_face { Ordering::Greater } else { Ordering::Less }
}

/// Whether the loops of `face` keep their sides in `plan`: every point at [`LOOP_PLACES`] of each lane of one loop
/// lies on the same side of every other loop ([`side_of`]) on the offset as on the face. A loop that crosses another
/// between those points is not seen.
///
/// # Cost
/// For a face of k loops of n lanes, O(k · n²) projections onto curves; nothing for a face of one loop.
fn loops_keep_sides(face: FaceRef<'_>, plan: &Plan, index: &BTreeMap<FaceId, usize>) -> bool {
    let loops: Vec<Vec<LaneRef<'_>>> = face.loops().map(|l| l.lanes().collect()).collect();
    if loops.len() < 2 {
        return true;
    }
    let face_plan = &plan.faces[index[&face.id()]].1;
    let steps: BTreeSet<EdgeId> = plan.steps.iter().map(|step| step.edge).collect();
    let edge_at = |lane: LaneRef<'_>| {
        let image = Image::of_lane(lane, &steps);
        plan.edges
            .iter()
            .position(|(id, _)| *id == image)
            .expect("an edge of the faces of the plan")
    };
    let along = |direction: Direction| direction == Direction::Along;
    let old: Vec<Vec<SideLane<'_>>> = loops
        .iter()
        .map(|lanes| {
            lanes
                .iter()
                .map(|lane| SideLane {
                    curve: lane.edge().curve(),
                    pcurve: lane.pcurve(),
                    range: (lane.edge().t0(), lane.edge().t1()),
                    along: along(lane.direction()),
                })
                .collect()
        })
        .collect();
    let new: Vec<Vec<SideLane<'_>>> = loops
        .iter()
        .map(|lanes| {
            lanes
                .iter()
                .map(|lane| {
                    let at = edge_at(*lane);
                    let edge = &plan.edges[at].1;
                    let pcurve = &edge
                        .lanes
                        .iter()
                        .find(|(id, _)| *id == lane.id())
                        .expect("every lane of the faces of the plan has its curve")
                        .1;
                    SideLane {
                        curve: &edge.curve,
                        pcurve,
                        range: plan.ranges[at],
                        along: along(lane.direction()) != edge.reversed,
                    }
                })
                .collect()
        })
        .collect();
    let sign = facing_sign(face);
    (0..loops.len()).all(|i| {
        (0..loops.len()).filter(|&j| j != i).all(|j| {
            old[j].iter().zip(&new[j]).all(|(was, is)| {
                LOOP_PLACES.iter().all(|&part| {
                    let before = side_of(&old[i], face.surface(), sign, was.curve.eval(was.at(part)));
                    let after = side_of(&new[i], &face_plan.surface, sign, is.curve.eval(is.at(part)));
                    before == after
                })
            })
        })
    })
}

/// The range of the new edge `image` of `edge` between its new vertices, in the direction of its new curve: the
/// parameters of its old start and of its old end on the new curve, in the order the new curve runs through them.
///
/// # Errors
/// [`SkinError::Collapses`] where they pass each other or fall together; [`SkinError::EdgeLost`] where a curve of a
/// lane is not defined over the range.
fn new_range(
    edge: EdgeRef<'_>,
    image: Image,
    plan: &EdgePlan,
    vertices: &BTreeMap<VertexId, &VertexPlan>,
) -> Result<(f64, f64), SkinError> {
    let on = |end: usize, vertex: Option<VertexRef<'_>>| {
        vertex.map_or(plan.at[end], |v| vertices[&v.id()].on[&(image, end)].1)
    };
    let mut ends = (on(0, edge.start()), on(1, edge.end()));
    // An edge that starts and ends at one vertex goes once around from there.
    let closed = match (edge.start(), edge.end()) {
        (Some(a), Some(b)) => a.id() == b.id(),
        _ => false,
    };
    if closed {
        ends.1 = ends.0 + (plan.at[1] - plan.at[0]);
    }
    let (lo, hi) = if plan.reversed { (ends.1, ends.0) } else { ends };
    match compare_parameters(lo, hi) {
        Comparison::Less => {}
        Comparison::Within | Comparison::Greater => return Err(SkinError::Collapses(edge.id())),
    }
    let defined = |range: Option<Range>| {
        range.is_some_and(|r| {
            compare_parameters(r.lo(), lo) != Comparison::Greater && compare_parameters(r.hi(), hi) != Comparison::Less
        })
    };
    let whole = defined(plan.curve.domain(lo, hi).range)
        && plan
            .lanes
            .iter()
            .all(|(_, pcurve)| defined(pcurve.domain(lo, hi).range));
    if !whole {
        return Err(SkinError::EdgeLost(edge.id()));
    }
    // An edge no longer than its tolerance has no length left.
    let length = plan.curve.length(lo, hi).map_err(|_| SkinError::EdgeLost(edge.id()))?;
    match classify(length, plan.tol) {
        Comparison::Greater => Ok((lo, hi)),
        Comparison::Less | Comparison::Within => Err(SkinError::Collapses(edge.id())),
    }
}

/// See [`crate::OperationsWorld::offset_faces`].
pub(crate) fn offset_faces(
    world: &mut World,
    faces: &[FaceId],
    distance: f64,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> Result<Vec<Skin>, SkinError> {
    let mut plans = Vec::new();
    for piece in connected(world, faces) {
        plans.push(planned(world, &piece, &vec![distance; piece.len()])?);
    }
    Ok(plans
        .iter()
        .map(|plan| built(world, plan, BodyKind::Sheet, &name))
        .collect())
}

/// The connected pieces of `faces`: two faces are connected that share an edge, directly or over others of `faces`.
/// The faces of a piece in the order given, the pieces in the order of their first faces.
///
/// # Cost
/// O(lanes of the faces · log(faces)).
fn connected(world: &World, faces: &[FaceId]) -> Vec<Vec<FaceId>> {
    let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
    let mut sets = DisjointSets::new(faces.len());
    for (k, &face) in faces.iter().enumerate() {
        for lane in world.face(face).lanes() {
            for other in lanes_in(lane.edge(), &index) {
                sets.union(k, index[&other.face().id()]);
            }
        }
    }
    sets.groups_of(faces)
}

/// The skin of all faces of the solid `body`, each moved by its own distance (`distance`), as a new solid: the plan
/// ([`planned`]) built ([`built`]) and checked for faces apart that cut each other. The first step of
/// [`crate::OperationsWorld::offset_solid`], which holds where the raw offset keeps the topology of the solid.
///
/// # Preconditions
/// `body` is a solid; every distance is finite, and not all are zero.
///
/// # Errors
/// Those of [`planned`]; [`SkinError::Crosses`] where two faces of the new solid that share no edge and no vertex cut
/// each other. The world is unchanged then.
///
/// # Cost
/// That of the plan for all faces of the solid, and the check of the new solid for faces that cut each other
/// ([`pm_face_algorithms::FaceAlgorithmsBodyRef::crossing_faces`]).
pub(crate) fn solid_skin(
    world: &mut World,
    body: BodyId,
    distance: impl Fn(FaceId) -> f64,
    name: impl Fn(SkinCell<'_>) -> Name,
) -> Result<Skin, SkinError> {
    assert!(
        world.body(body).kind() == BodyKind::Solid,
        "the offset of a solid is taken of a solid"
    );
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let distances: Vec<f64> = faces.iter().map(|&face| distance(face)).collect();
    let plan = planned(world, &faces, &distances)?;
    let skin = built(world, &plan, BodyKind::Solid, name);
    // The plan holds every face, edge and vertex where its neighbours put it; faces apart may still run into each
    // other. Such a body is no solid: it is taken back.
    if let Some(pair) = world.body(skin.body).crossing_faces() {
        let source = |new: FaceId| {
            skin.faces
                .iter()
                .find(|(_, image)| *image == new)
                .expect("every face of the offset is the image of a face")
                .0
        };
        world.remove_body(skin.body);
        return Err(SkinError::Crosses(source(pair.0), source(pair.1)));
    }
    Ok(skin)
}

/// Builds the body of `plan`, of the kind `kind`: a new body with the topology of the faces the plan was made for, on
/// its geometry.
///
/// # Preconditions
/// The world is the one the plan was made in, unchanged in those faces since; a solid is built of all faces of a
/// solid.
///
/// # Cost
/// O(objects of the faces).
pub(crate) fn built(world: &mut World, plan: &Plan, kind: BodyKind, name: impl Fn(SkinCell<'_>) -> Name) -> Skin {
    // Everything is known: the body is built.
    let body = world.add_body(kind, name(SkinCell::Body));
    let shell = world.add_shell(body);
    let mut vertices = Vec::with_capacity(plan.vertices.len());
    let mut vertex_of: BTreeMap<(VertexId, usize), VertexId> = BTreeMap::new();
    for (id, vertex) in &plan.vertices {
        for (k, &(point, tol)) in vertex.points.iter().enumerate() {
            let new = world.add_vertex(point, Some(floored_tolerance(tol)), None);
            vertex_of.insert((*id, k), new);
            vertices.push((*id, new));
        }
    }
    let vertex_plans: BTreeMap<VertexId, &VertexPlan> = plan.vertices.iter().map(|(id, v)| (*id, v)).collect();
    // The new vertex at which the end `end` of the image `image` lies, at the old vertex `old`.
    let at = |old: Option<VertexRef<'_>>, image: Image, end: usize| {
        old.map(|v| vertex_of[&(v.id(), vertex_plans[&v.id()].on[&(image, end)].0)])
    };
    let mut edges = Vec::with_capacity(plan.edges.len());
    let mut edge_of: BTreeMap<Image, EdgeId> = BTreeMap::new();
    let mut lane_plans: BTreeMap<LaneId, (&PCurve, bool, Image)> = BTreeMap::new();
    for ((image, edge), &(lo, hi)) in plan.edges.iter().zip(&plan.ranges) {
        let old = world.edge(image.edge());
        // An image of a step borders the step face, across a sharp edge.
        let smooth = old.is_smooth() && matches!(image, Image::Of(_));
        let (start, end) = (at(old.start(), *image, 0), at(old.end(), *image, 1));
        let (start, end) = if edge.reversed { (end, start) } else { (start, end) };
        let new = world.add_edge(edge.curve.clone(), lo, hi, start, end, Some(edge.tol), None);
        world.edge_mut(new).set_smooth(smooth);
        for (lane, pcurve) in &edge.lanes {
            lane_plans.insert(*lane, (pcurve, edge.reversed, *image));
        }
        edge_of.insert(*image, new);
        edges.push((image.edge(), new));
    }
    // The edges between the points of a vertex, and per lane into a vertex those after it in its face, in the order of the
    // loop: the edge, its direction there and its curve on the offset of the face.
    let mut corner_of: BTreeMap<(VertexId, usize), EdgeId> = BTreeMap::new();
    let mut after: BTreeMap<LaneId, Vec<(EdgeId, Direction, &PCurve)>> = BTreeMap::new();
    for (id, vertex) in &plan.vertices {
        for (k, corner) in vertex.corners.iter().enumerate() {
            let (from, to) = (vertex_of[&(*id, corner.ends[0])], vertex_of[&(*id, corner.ends[1])]);
            let new = world.add_edge(
                corner.curve.clone(),
                corner.range.0,
                corner.range.1,
                Some(from),
                Some(to),
                Some(corner.tol),
                None,
            );
            corner_of.insert((*id, k), new);
        }
        let into: BTreeSet<LaneId> = vertex
            .corners
            .iter()
            .flat_map(|corner| corner.faces.iter().map(|(_, lane, _)| *lane))
            .collect();
        for lane in into {
            // From the end of the lane, each edge from where the one before it ended.
            let (_, _, image) = lane_plans[&lane];
            let end = match world.lane(lane).direction() {
                Direction::Along => 1,
                Direction::Against => 0,
            };
            let mut at = vertex.on[&(image, end)].0;
            let mut rest: Vec<(usize, &PCurve)> = vertex
                .corners
                .iter()
                .enumerate()
                .flat_map(|(k, corner)| corner.faces.iter().map(move |face| (k, face)))
                .filter(|(_, (_, l, _))| *l == lane)
                .map(|(k, (_, _, pcurve))| (k, pcurve))
                .collect();
            let path = after.entry(lane).or_default();
            while let Some(next) = rest.iter().position(|(k, _)| vertex.corners[*k].ends.contains(&at)) {
                let (k, pcurve) = rest.swap_remove(next);
                let ends = vertex.corners[k].ends;
                let (direction, to) = if at == ends[0] {
                    (Direction::Along, ends[1])
                } else {
                    (Direction::Against, ends[0])
                };
                path.push((corner_of[&(*id, k)], direction, pcurve));
                at = to;
            }
        }
    }
    let mut made = Vec::with_capacity(plan.faces.len());
    for (id, face) in &plan.faces {
        let old = world.face(*id);
        let (facing, source) = (old.facing(), old.name().clone());
        let loops: Vec<LoopSpec> = old
            .loops()
            .map(|lane_loop| {
                let mut lanes = Vec::new();
                for lane in lane_loop.lanes() {
                    let (pcurve, reversed, image) = lane_plans[&lane.id()];
                    let direction = match (lane.direction(), reversed) {
                        (direction, false) => direction,
                        (Direction::Along, true) => Direction::Against,
                        (Direction::Against, true) => Direction::Along,
                    };
                    lanes.push(LaneSpec {
                        edge: edge_of[&image],
                        direction,
                        pcurve: pcurve.clone(),
                    });
                    for &(corner, direction, pcurve) in after.get(&lane.id()).into_iter().flatten() {
                        lanes.push(LaneSpec {
                            edge: corner,
                            direction,
                            pcurve: pcurve.clone(),
                        });
                    }
                }
                LoopSpec { lanes }
            })
            .collect();
        let new = world.add_face(
            shell,
            face.surface.clone(),
            facing,
            name(SkinCell::Face(&source)),
            None,
            loops,
        );
        made.push((*id, new));
    }
    for step in &plan.steps {
        let source = world.edge(step.edge).name().cloned();
        let loops: Vec<LoopSpec> = step
            .loops
            .iter()
            .map(|lanes| LoopSpec {
                lanes: lanes
                    .iter()
                    .map(|(edge, direction, pcurve)| LaneSpec {
                        edge: match edge {
                            StepEdge::Image(image) => edge_of[image],
                            StepEdge::Corner(vertex, k) => corner_of[&(*vertex, *k)],
                        },
                        direction: *direction,
                        pcurve: pcurve.clone(),
                    })
                    .collect(),
            })
            .collect();
        world.add_face(
            shell,
            step.surface.clone(),
            step.facing,
            name(SkinCell::Step(source.as_ref())),
            None,
            loops,
        );
    }
    // A new vertex covers the ends of the curves of its edges and of their curves on the faces. Each of those lies
    // within the tolerance of its edge of the curve, whose end lies within the planned tolerance of the point: the
    // vertex takes the largest distance measured, which is at most their sum.
    for &(_, new) in &vertices {
        let vertex = world.vertex(new);
        let deviation = vertex.deviation();
        let bound = vertex.tolerance()
            + vertex
                .edges()
                .fold(0.0, |most, edge| larger_tolerance(most, edge.tolerance()));
        assert!(
            compare_exact(
                deviation,
                bound,
                "a measured deviation against the bound the tolerances of its objects give, as the full check compares"
            ) != Ordering::Greater,
            "the ends at a new vertex lie within the tolerances of its point and its edges: {deviation} against {bound}"
        );
        world.vertex_mut(new).raise_tol(deviation);
    }
    world.regroup_shells(body);
    Skin {
        body,
        faces: made,
        edges,
        vertices,
        points: vertex_of.into_iter().collect(),
        corners: corner_of.into_iter().collect(),
    }
}
