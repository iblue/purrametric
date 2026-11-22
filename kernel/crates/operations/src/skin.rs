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
//! | smooth, between two faces moved by different distances | none: the offsets lie apart along it ([`SkinError::Steps`]) |
//! | sharp | the intersection of the two offsets: towards the convex side the faces grow up to it, towards the concave side they are cut at it |
//!
//! | Vertex | Its new point |
//! |---|---|
//! | all its faces move by one distance and their images of it agree: one normal there, or the distance 0 | its image P + d · n |
//! | otherwise | the common point of its new edges: the two that meet most steeply give it, every other one runs through it |
//!
//! An edge that has to run on beyond its old end to its new vertex runs on along its curve. What does not work out
//! fails ([`SkinError`]); the topology never changes: no face vanishes and none appears. Where it would have to,
//! the plan finds it: an edge that turns around, two loops of a face that pass each other ([`loops_keep_sides`]),
//! and for the offset of a solid two faces apart whose offsets cut each other.
//!
//! The plan of all new geometry is made before the world changes ([`planned`]), then the body is built from it: a
//! sheet of the faces given, or a solid of all faces of a solid.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{BranchEnds, Hints, SearchRegion};
use pm_geometry::{Circle, Curve, CurveEval, Line, PCurve, PCurveEval, Surface, SurfaceCurve, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, LINEAR_RESOLUTION, Range, Transform, Vec2, Vec3, classify, compare_exact,
    compare_parameters, compare_with_tolerance, equal_exact, floored_tolerance, larger_exact, larger_tolerance,
    part_bound,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, EdgeRef, FaceId, FaceRef, Facing, LaneId, LaneRef, LaneSpec, LoopSpec,
    VertexId, VertexRef, World,
};

/// Why faces have no skin at a distance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SkinError {
    /// The surface of the face has no offset at the distance over the face: the distance reaches a centre of
    /// curvature (a cylinder of radius 20 by 25 towards its axis), or the surface ends within what the face needs.
    SurfaceEnds(FaceId),
    /// The edge would keep no length or turn around: its new vertices pass each other (the middle one of three walls,
    /// 20 wide, cut by 12 from both sides).
    Collapses(EdgeId),
    /// The two faces of the smooth edge move by different distances: their offsets lie apart along it and meet
    /// nowhere near it, so no edge joins them.
    Steps(EdgeId),
    /// The offsets of the two faces, which share no edge and no vertex, cut each other: the offset of a solid would
    /// run through itself, e.g. where a hole near a wall grows into the offset of the wall.
    Crosses(FaceId, FaceId),
    /// The new edges of the vertex do not meet in one point: an edge or a face would have to appear there.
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
}

/// A skin built by [`crate::OperationsWorld::offset_faces`] or [`crate::OperationsWorld::offset_solid`].
///
/// Invariant: every face, edge and vertex of the faces given has exactly one image in `body`, and the maps list them
/// in the order of the faces given, each object where it first occurs in their loops. Established by the operation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Skin {
    /// The new body: a sheet, or a solid for the offset of a solid.
    pub body: BodyId,
    /// Per face given its image.
    pub faces: Vec<(FaceId, FaceId)>,
    /// Per edge of the faces given its image.
    pub edges: Vec<(EdgeId, EdgeId)>,
    /// Per vertex of the faces given its image.
    pub vertices: Vec<(VertexId, VertexId)>,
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
    /// The tolerance of the new edge.
    tol: f64,
}

/// The new place of a vertex, with the parameter it has on the new curve of every edge that ends at it, per end of the
/// edge (0 its start, 1 its end).
struct VertexPlan {
    point: Vec3,
    tol: f64,
    on: BTreeMap<(EdgeId, usize), f64>,
}

/// The plan of a skin: the new geometry of every object, in the order of [`Skin`], with the range of every new edge
/// between its new vertices in the direction of its new curve.
///
/// Invariant: a plan that exists can be built: every edge keeps a length, and every curve is defined over its
/// range. Established by [`planned`].
pub(crate) struct Plan {
    faces: Vec<(FaceId, FacePlan)>,
    edges: Vec<(EdgeId, EdgePlan)>,
    vertices: Vec<(VertexId, VertexPlan)>,
    ranges: Vec<(f64, f64)>,
}

impl Plan {
    /// The new curve of the edge `edge` of the faces of the plan, its range on it, and whether it runs against the
    /// old curve.
    ///
    /// # Preconditions
    /// The edge is one of the faces the plan was made for.
    pub(crate) fn edge(&self, edge: EdgeId) -> (&Curve, (f64, f64), bool) {
        let at = self
            .edges
            .iter()
            .position(|(id, _)| *id == edge)
            .expect("an edge of the faces of the plan");
        (&self.edges[at].1.curve, self.ranges[at], self.edges[at].1.reversed)
    }

    /// The new place of the vertex `vertex` of the faces of the plan.
    ///
    /// # Preconditions
    /// The vertex is one of the faces the plan was made for.
    pub(crate) fn vertex(&self, vertex: VertexId) -> Vec3 {
        self.vertices
            .iter()
            .find(|(id, _)| *id == vertex)
            .expect("a vertex of the faces of the plan")
            .1
            .point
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
/// distance plus what the difference adds. None where the distances differ and the normals agree: the planes are
/// parallel and apart.
fn mitre(p: Vec3, a: Vec3, b: Vec3, da: f64, db: f64) -> Option<Vec3> {
    let c = a.dot(b);
    let (m, h) = ((da + db) / 2.0, (da - db) / 2.0);
    let common = p + (a + b) * (m / (1.0 + c));
    if same_distance(da, db) {
        return Some(common);
    }
    let apart = (a - b) * (h / (1.0 - c));
    apart.is_finite().then(|| common + apart)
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

/// The bending of the offset by `signed` along the normal of `surface` at (u, v), as the growth of a face needs it
/// ([`face_plans`]).
struct Bending {
    /// How much longer a length on the surface is than its image on the offset: along a principal direction of
    /// curvature k (positive where the surface bends towards its normal) the offset scales lengths by
    /// 1 − signed · k, so a length on the offset needs 1 / (1 − signed · k) of it on the surface. The larger over both
    /// principal directions, and at least 1.
    stretch: f64,
    /// The largest principal curvature of the offset in magnitude, |k| / (1 − signed · k) over both directions.
    curvature: f64,
}

/// The [`Bending`] of the offset of `surface` at (u, v) by `signed`; none where the distance reaches a centre of
/// curvature within the linear resolution, where the offset has no length there. A point without a normal or second
/// derivatives bends nothing that is known: 1 and 0. A plane bends nowhere, which the general case gives as well.
///
/// # Cost
/// One evaluation of the surface with its second derivatives; nothing for a plane.
fn bending(surface: &Surface, uv: Vec2, signed: f64) -> Option<Bending> {
    let mut bent = Bending {
        stretch: 1.0,
        curvature: 0.0,
    };
    if let Surface::Plane(_) = surface {
        return Some(bent);
    }
    let at = surface.derivatives(uv.x, uv.y, 2);
    let (Some(_), Some(forms)) = (at.normal(), at.fundamental_forms()) else {
        return Some(bent);
    };
    let principal = forms.principal();
    for curvature in [principal.k1, principal.k2] {
        let towards = compare_exact(
            curvature * signed,
            0.0,
            "the product of a curvature and a distance: positive where the offset moves towards the centre",
        ) == Ordering::Greater;
        let scale = if towards {
            let radius = 1.0 / curvature.abs();
            match compare_with_tolerance(signed.abs(), radius, LINEAR_RESOLUTION) {
                Comparison::Less => {}
                Comparison::Within | Comparison::Greater => return None,
            }
            (radius - signed.abs()) / radius
        } else {
            1.0 + (curvature * signed).abs()
        };
        bent.stretch = larger_exact(
            bent.stretch,
            1.0 / scale,
            "the factors of both principal directions, the larger of which bounds the stretch",
        );
        bent.curvature = larger_exact(
            bent.curvature,
            curvature.abs() / scale,
            "the curvatures of the offset in both principal directions, the larger of which bounds its bending",
        );
    }
    Some(bent)
}

/// The offsets of the faces ([`FacePlan`]), each at its distance in `distances` (same index as `faces`) over the box
/// of its face grown by what its sharp edges may make it grow: at a sharp edge the distance from the image of the
/// edge to the mitre there ([`mitre`]), d · tan(θ / 2) for one distance d and the angle θ between the normals, and
/// what the bending of both offsets adds to it; that length lies on the offset, and on the surface of the face it is
/// longer where the offset moves towards a centre of curvature ([`Bending`]).
///
/// # Errors
/// [`SkinError::SurfaceEnds`] for a face whose surface has no offset over that region.
fn face_plans(
    world: &World,
    faces: &[FaceId],
    index: &BTreeMap<FaceId, usize>,
    distances: &[f64],
) -> Result<Vec<(FaceId, FacePlan)>, SkinError> {
    let mut plans = Vec::with_capacity(faces.len());
    for (&id, &distance) in faces.iter().zip(distances) {
        let face = world.face(id);
        let surface = face.surface();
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
                let other_signed = db * facing_sign(other_lane.face());
                let (Some(own), Some(other)) = (
                    bending(surface, own_lane.pcurve().eval(t), signed),
                    bending(other_lane.face().surface(), other_lane.pcurve().eval(t), other_signed),
                ) else {
                    // The distance reaches a centre of curvature: the offset of the surface fails below.
                    continue;
                };
                // The mitre is where the tangent planes of the offsets meet; the offsets bend away from them by up to
                // κ · L² / 2 over the length L, which moves their meeting along the face by that over the sine of
                // the angle between the normals.
                let along = meet.dist(p + a * da);
                let sine = a.cross(b).length();
                let bent = (own.curvature + other.curvature) * along * along / 2.0;
                let beyond = match classify(sine, ANGULAR_RESOLUTION) {
                    Comparison::Greater => bent / sine,
                    Comparison::Less | Comparison::Within => 0.0,
                };
                let reach = (along + beyond) * own.stretch;
                growth = larger_exact(
                    growth,
                    reach,
                    "lengths of mitres along the edges of a face, the longest of which bounds its growth",
                );
            }
        }
        let own = face.uv_box();
        let corners = [
            own.min,
            own.max,
            Vec2::new(own.min.x, own.max.y),
            Vec2::new(own.max.x, own.min.y),
        ];
        let reach = surface.parameter_reach(corners, growth + LINEAR_RESOLUTION);
        let grown = Box2::new(own.min - reach, own.max + reach);
        // What of that the surface has: beyond an end of the surface there is nothing to offset.
        let region = surface.domain(grown).range;
        let found = surface.offset(signed, region).map_err(|_| SkinError::SurfaceEnds(id))?;
        plans.push((
            id,
            FacePlan {
                region: region.translated(found.shift),
                surface: found.surface,
                shift: found.shift,
                distance,
                signed,
                deviation: found.deviation,
            },
        ));
    }
    Ok(plans)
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
/// are tangent along it and move by one distance, the intersection of the offsets of its two faces for a sharp one.
///
/// # Errors
/// [`SkinError::Steps`] where the faces of a smooth edge move by different distances; [`SkinError::EdgeLost`] where
/// the offsets of the faces of a sharp edge do not meet near it or their intersection fails.
fn edge_plan(
    edge: EdgeRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
) -> Result<EdgePlan, SkinError> {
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
                return Err(SkinError::Steps(edge.id()));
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
        return Ok(EdgePlan {
            curve,
            at: [range.0, range.1],
            lanes: on,
            reversed: false,
            tol: floored_tolerance(larger_tolerance(edge.tolerance(), deviation)),
        });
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
    // Where both offsets have points: they meet nowhere else.
    let space = a
        .surface
        .bounding_box(a.region)
        .intersection(&b.surface.bounding_box(b.region));
    if space.is_empty() {
        return Err(lost);
    }
    let region = SearchRegion {
        uv_a: a.region,
        uv_b: b.region,
        space: space.expanded(LINEAR_RESOLUTION),
    };
    let tol = floored_tolerance(larger_tolerance(
        edge.tolerance(),
        larger_tolerance(a.deviation, b.deviation),
    ));
    let found = a
        .surface
        .intersect(&b.surface, &region, &Hints::default(), tol)
        .map_err(|_| lost)?;
    // The branch that passes the mitre in the middle of the edge nearest, within the distance and the tolerance: a
    // branch farther from the edge than its faces moved is another meeting of the two surfaces.
    let middle = (range.0 + range.1) / 2.0;
    let target = mitre_at(middle)?;
    let mut nearest: Option<(usize, f64, f64)> = None;
    for (k, branch) in found.branches.iter().enumerate() {
        let (t, d) = branch.curve.project(target, branch.t0, branch.t1);
        let nearer = nearest.is_none_or(|(_, _, least)| {
            compare_exact(
                d,
                least,
                "distances of branches from a point, the least of which is taken",
            ) == Ordering::Less
        });
        if nearer {
            nearest = Some((k, t, d));
        }
    }
    let (k, at_middle, off) = nearest.ok_or(lost)?;
    match compare_with_tolerance(off, reach, tol) {
        Comparison::Less | Comparison::Within => {}
        Comparison::Greater => return Err(lost),
    }
    let branch = &found.branches[k];
    let along = edge.curve().derivatives(middle, 1).at(1);
    let reversed = compare_exact(
        branch.curve.derivatives(at_middle, 1).at(1).dot(along),
        0.0,
        "the tangents of an edge and of the intersection of the offsets of its faces, which run along each other: \
         the sign of their product tells whether in one direction",
    ) == Ordering::Less;
    // An edge that closes on itself (a ring, or one that starts and ends at one vertex) goes once around: so does
    // the branch, from its start to its end in the direction of the edge.
    let closes = match (edge.start(), edge.end()) {
        (Some(start), Some(end)) => start.id() == end.id(),
        _ => true,
    };
    let at = if closes {
        if !matches!(branch.ends, BranchEnds::Closed) {
            return Err(lost);
        }
        if reversed {
            [branch.t1, branch.t0]
        } else {
            [branch.t0, branch.t1]
        }
    } else {
        let mut at = [range.0, range.1];
        for t in &mut at {
            *t = branch.curve.project(mitre_at(*t)?, branch.t0, branch.t1).0;
        }
        at
    };
    // The curves of the intersection, laid where the moved curves of the lanes lie on periodic surfaces.
    let laid = |plan: &FacePlan, pcurve: &PCurve, lane: &LaneRef<'_>| {
        plan.surface
            .unrolled_pcurve(pcurve, at_middle, moved(lane).eval(middle))
    };
    Ok(EdgePlan {
        curve: branch.curve.clone(),
        at,
        lanes: vec![
            (first.id(), laid(a, &branch.pcurve_a, &first)),
            (second.id(), laid(b, &branch.pcurve_b, &second)),
        ],
        reversed,
        tol: floored_tolerance(larger_tolerance(tol, branch.tolerance())),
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

/// The new place of `vertex` ([`VertexPlan`]). Where all its faces of the skin move by one distance and their images
/// of it agree, its image. Otherwise the point where the new curves of the two edges that meet most steeply at it
/// come closest, searched along both from where they were, over a reach that grows until they meet
/// ([`MEET_REACH_FIRST`]); every other edge of the vertex has to pass that point within its tolerance, searched along
/// it the same way ([`nearest_around`]).
///
/// # Errors
/// [`SkinError::VertexSplits`] where the two edges do not meet within their tolerances, or another edge does not pass
/// the point.
fn vertex_plan(
    vertex: VertexRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    edges: &BTreeMap<EdgeId, &EdgePlan>,
) -> Result<VertexPlan, SkinError> {
    let splits = SkinError::VertexSplits(vertex.id());
    let p = vertex.point();
    // The ends of the edges of the skin at the vertex, with the parameter of the old edge there.
    let mut uses: Vec<(EdgeRef<'_>, usize, f64)> = Vec::new();
    for edge in vertex.edges().filter(|edge| edges.contains_key(&edge.id())) {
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
    let guess = |edge: EdgeRef<'_>, end: usize| edges[&edge.id()].at[end];
    if normals
        .iter()
        .all(|(n, d)| same_distance(distance, *d) && agree(first, *n, reach_of))
    {
        // Every curve at the vertex is an image, with the parameter of the old one.
        return Ok(VertexPlan {
            point: p + first * distance,
            tol: vertex.tolerance(),
            on: uses
                .iter()
                .map(|(edge, end, _)| ((edge.id(), *end), guess(*edge, *end)))
                .collect(),
        });
    }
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
    let (i, j, _) = steepest.ok_or(splits)?;
    let plan = |k: usize| edges[&uses[k].0.id()];
    let (first, second) = (plan(i), plan(j));
    let (at_first, at_second) = (guess(uses[i].0, uses[i].1), guess(uses[j].0, uses[j].1));
    let within = first.tol + second.tol;
    let mut met = None;
    let mut reach = MEET_REACH_FIRST * reach_of;
    for _ in 0..MEET_REACH_ATTEMPTS {
        let (Some(over_first), Some(over_second)) = (
            around(&first.curve, at_first, reach),
            around(&second.curve, at_second, reach),
        ) else {
            break;
        };
        met = first
            .curve
            .closest_approach(over_first, &second.curve, over_second, within)
            .map_err(|_| splits)?;
        if met.is_some() {
            break;
        }
        reach *= MEET_REACH_GROWTH;
    }
    let (t, s, gap) = met.ok_or(splits)?;
    let point = (first.curve.eval(t) + second.curve.eval(s)) * 0.5;
    let mut on = BTreeMap::new();
    on.insert((uses[i].0.id(), uses[i].1), t);
    on.insert((uses[j].0.id(), uses[j].1), s);
    let mut tol = larger_tolerance(vertex.tolerance(), gap);
    for (k, (edge, end, _)) in uses.iter().enumerate() {
        if k == i || k == j {
            continue;
        }
        let other = plan(k);
        let (at, off) =
            nearest_around(&other.curve, guess(*edge, *end), point, MEET_REACH_FIRST * reach_of).ok_or(splits)?;
        match compare_with_tolerance(off, 0.0, other.tol + within) {
            Comparison::Less | Comparison::Within => {}
            Comparison::Greater => return Err(splits),
        }
        tol = larger_tolerance(tol, off);
        on.insert((edge.id(), *end), at);
    }
    Ok(VertexPlan { point, tol, on })
}

/// The plan of the skin of `faces`, each at its distance in `distances` (same index), read from the world without
/// changing it ([`crate::OperationsWorld::offset_faces`] names the rule and the failures).
///
/// # Preconditions
/// At least one face, each named once; as many distances as faces, all finite and not all zero.
///
/// # Cost
/// Per face an offset of its surface over its box, per sharp edge an intersection of two offsets, per vertex where
/// faces meet sharply a closest approach of two curves.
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
    let face_plans = face_plans(world, faces, &index, distances)?;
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
    let mut edge_plans = Vec::with_capacity(edge_ids.len());
    for &id in &edge_ids {
        edge_plans.push((id, edge_plan(world.edge(id), &index, &face_plans)?));
    }
    let by_edge: BTreeMap<EdgeId, &EdgePlan> = edge_plans.iter().map(|(id, plan)| (*id, plan)).collect();
    let mut vertex_plans = Vec::with_capacity(vertex_ids.len());
    for &id in &vertex_ids {
        vertex_plans.push((id, vertex_plan(world.vertex(id), &index, &face_plans, &by_edge)?));
    }
    let by_vertex: BTreeMap<VertexId, &VertexPlan> = vertex_plans.iter().map(|(id, v)| (*id, v)).collect();
    let mut ranges = Vec::with_capacity(edge_plans.len());
    for (id, edge) in &edge_plans {
        ranges.push(new_range(world.edge(*id), edge, &by_vertex)?);
    }
    let plan = Plan {
        faces: face_plans,
        edges: edge_plans,
        vertices: vertex_plans,
        ranges,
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
    let edge_at = |edge: EdgeId| {
        plan.edges
            .iter()
            .position(|(id, _)| *id == edge)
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
                    let at = edge_at(lane.edge().id());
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

/// The range of the new edge of `edge` between its new vertices, in the direction of its new curve: the parameters
/// of its old start and of its old end on the new curve, in the order the new curve runs through them.
///
/// # Errors
/// [`SkinError::Collapses`] where they pass each other or fall together; [`SkinError::EdgeLost`] where a curve of a
/// lane is not defined over the range.
fn new_range(
    edge: EdgeRef<'_>,
    plan: &EdgePlan,
    vertices: &BTreeMap<VertexId, &VertexPlan>,
) -> Result<(f64, f64), SkinError> {
    let on = |end: usize, vertex: Option<VertexRef<'_>>| {
        vertex.map_or(plan.at[end], |v| vertices[&v.id()].on[&(edge.id(), end)])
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
) -> Result<Skin, SkinError> {
    let plan = planned(world, faces, &vec![distance; faces.len()])?;
    Ok(built(world, &plan, BodyKind::Sheet, name))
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
    let mut vertex_of = BTreeMap::new();
    for (id, vertex) in &plan.vertices {
        let new = world.add_vertex(vertex.point, Some(floored_tolerance(vertex.tol)), None);
        vertex_of.insert(*id, new);
        vertices.push((*id, new));
    }
    let mut edges = Vec::with_capacity(plan.edges.len());
    let mut edge_of = BTreeMap::new();
    let mut lane_plans: BTreeMap<LaneId, (&PCurve, bool)> = BTreeMap::new();
    for ((id, edge), &(lo, hi)) in plan.edges.iter().zip(&plan.ranges) {
        let old = world.edge(*id);
        let (smooth, start, end) = (
            old.is_smooth(),
            old.start().map(|v| vertex_of[&v.id()]),
            old.end().map(|v| vertex_of[&v.id()]),
        );
        let (start, end) = if edge.reversed { (end, start) } else { (start, end) };
        let new = world.add_edge(edge.curve.clone(), lo, hi, start, end, Some(edge.tol), None);
        world.edge_mut(new).set_smooth(smooth);
        for (lane, pcurve) in &edge.lanes {
            lane_plans.insert(*lane, (pcurve, edge.reversed));
        }
        edge_of.insert(*id, new);
        edges.push((*id, new));
    }
    let mut made = Vec::with_capacity(plan.faces.len());
    for (id, face) in &plan.faces {
        let old = world.face(*id);
        let (facing, source) = (old.facing(), old.name().clone());
        let loops: Vec<LoopSpec> = old
            .loops()
            .map(|lane_loop| LoopSpec {
                lanes: lane_loop
                    .lanes()
                    .map(|lane| {
                        let (pcurve, reversed) = lane_plans[&lane.id()];
                        let direction = match (lane.direction(), reversed) {
                            (direction, false) => direction,
                            (Direction::Along, true) => Direction::Against,
                            (Direction::Against, true) => Direction::Along,
                        };
                        LaneSpec {
                            edge: edge_of[&lane.edge().id()],
                            direction,
                            pcurve: pcurve.clone(),
                        }
                    })
                    .collect(),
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
    world.regroup_shells(body);
    Skin {
        body,
        faces: made,
        edges,
        vertices,
    }
}
