//! The skin of faces: their offset by a distance along their normals, as a new sheet. The offset keeps the topology
//! and replaces the geometry:
//!
//! 1. **Every face lies on the offset of its surface**, the surface of the points S(u, v) + d · n(u, v)
//!    ([`GeometricAlgorithmsSurface::offset`]), with the parameters of the surface up to a fixed move.
//! 2. **Every edge lies where the offsets of its faces meet.**
//! 3. **Every vertex lies where its edges meet.**
//!
//! | Edge | Its new curve |
//! |---|---|
//! | on the boundary of the faces (one face) | its image: the curve with the same curve in the parameter plane on the offset of the surface |
//! | smooth, between two faces whose normals agree along it | its image, which is the same on both offsets |
//! | sharp | the intersection of the two offsets: towards the convex side the faces grow up to it, towards the concave side they are cut at it |
//!
//! | Vertex | Its new point |
//! |---|---|
//! | all its faces have one normal there | its image P + d · n |
//! | otherwise | the common point of its new edges: the two that meet most steeply give it, every other one runs through it |
//!
//! An edge that has to run on beyond its old end to its new vertex runs on along its curve. What does not work out
//! fails ([`SkinError`]); the topology never changes: no face vanishes and none appears.
//!
//! The plan of all new geometry is made before the world changes ([`planned`]), then the sheet is built from it.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{BranchEnds, Hints, SearchRegion};
use pm_geometry::{Circle, Curve, CurveEval, Line, PCurve, PCurveEval, Surface, SurfaceCurve, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Range, Transform, Vec2, Vec3, classify, compare_exact, compare_parameters,
    compare_with_tolerance, floored_tolerance, larger_exact, larger_tolerance, part_bound,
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
    /// The new edges of the vertex do not meet in one point: an edge or a face would have to appear there.
    VertexSplits(VertexId),
    /// The offsets of the two faces of the sharp edge do not meet near it, their intersection cannot be found, or a
    /// curve the edge has to run on along ends before its new vertex.
    EdgeLost(EdgeId),
}

/// What of a skin gets a name from the caller.
#[derive(Clone, Copy, Debug)]
pub enum SkinCell<'a> {
    /// The new sheet.
    Body,
    /// The face that is the offset of the face of this name.
    Face(&'a Name),
}

/// A skin built by [`crate::OperationsWorld::offset_faces`].
///
/// Invariant: every face, edge and vertex of the faces given has exactly one image in `body`, and the maps list them
/// in the order of the faces given, each object where it first occurs in their loops. Established by the operation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Skin {
    /// The new sheet.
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

/// Whether two unit normals agree for an offset by `distance`: they differ by less than moves a point at the distance
/// by the linear resolution.
fn agree(a: Vec3, b: Vec3, distance: f64) -> bool {
    a.is_same_direction_within(b, distance.abs(), LINEAR_RESOLUTION)
}

/// The point at the distance `distance` from the two tangent planes of the unit normals `a` and `b` through `p`
/// that lies nearest to `p`: where the offsets of two faces that meet at `p` meet, to first order.
fn mitre(p: Vec3, a: Vec3, b: Vec3, distance: f64) -> Vec3 {
    p + (a + b) * (distance / (1.0 + a.dot(b)))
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

/// The offsets of the faces ([`FacePlan`]), each over the box of its face grown by what its sharp edges may make it
/// grow: at a sharp edge a face grows by d · tan(θ / 2) for the angle θ between the normals, the length of the mitre
/// there.
///
/// # Errors
/// [`SkinError::SurfaceEnds`] for a face whose surface has no offset over that region.
fn face_plans(
    world: &World,
    faces: &[FaceId],
    index: &BTreeMap<FaceId, usize>,
    distance: f64,
) -> Result<Vec<(FaceId, FacePlan)>, SkinError> {
    let mut plans = Vec::with_capacity(faces.len());
    for &id in faces {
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
            for k in 0..=EDGE_PLACES {
                let t = part_bound(edge.t0(), edge.t1(), EDGE_PLACES, k);
                let (a, b) = (
                    normal_at(first.face(), first.pcurve().eval(t)),
                    normal_at(second.face(), second.pcurve().eval(t)),
                );
                let p = edge.curve().eval(t);
                let reach = mitre(p, a, b, distance).dist(p + a * distance);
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
                signed,
                deviation: found.deviation,
            },
        ));
    }
    Ok(plans)
}

/// Whether the faces of the two lanes `first` and `second` of `edge` are tangent along it for an offset by
/// `distance`: the edge is stored as smooth, or their normals agree at every place of it ([`agree`]).
fn is_smooth(edge: EdgeRef<'_>, first: LaneRef<'_>, second: LaneRef<'_>, distance: f64) -> bool {
    edge.is_smooth()
        || (0..=EDGE_PLACES).all(|k| {
            let t = part_bound(edge.t0(), edge.t1(), EDGE_PLACES, k);
            agree(
                normal_at(first.face(), first.pcurve().eval(t)),
                normal_at(second.face(), second.pcurve().eval(t)),
                distance,
            )
        })
}

/// The new geometry of `edge` ([`EdgePlan`]): its image for an edge of one face of the skin or between two faces that
/// are tangent along it, the intersection of the offsets of its two faces for a sharp one.
///
/// # Errors
/// [`SkinError::EdgeLost`] where the offsets of the faces of a sharp edge do not meet near it or their intersection
/// fails.
fn edge_plan(
    edge: EdgeRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    faces: &[(FaceId, FacePlan)],
    distance: f64,
) -> Result<EdgePlan, SkinError> {
    let lanes = lanes_in(edge, index);
    let plan_of = |face: FaceId| &faces[index[&face]].1;
    let range = (edge.t0(), edge.t1());
    let moved = |lane: &LaneRef<'_>| lane.pcurve().translated(plan_of(lane.face().id()).shift);
    let sharp = match lanes.as_slice() {
        [first, second] if first.face().id() != second.face().id() => !is_smooth(edge, *first, *second, distance),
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
    // Where the offsets meet to first order: the mitre of the two normals along the edge.
    let mitre_at = |t: f64| {
        mitre(
            edge.curve().eval(t),
            normal_at(first.face(), first.pcurve().eval(t)),
            normal_at(second.face(), second.pcurve().eval(t)),
            distance,
        )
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
    // The branch that passes the mitre in the middle of the edge nearest, within the distance: a branch farther
    // from the edge than its faces moved is another meeting of the two surfaces.
    let middle = (range.0 + range.1) / 2.0;
    let target = mitre_at(middle);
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
    if compare_exact(
        off,
        distance.abs(),
        "the distance of a branch from the mitre against the distance of the offset, the bound of the search",
    ) == Ordering::Greater
    {
        return Err(lost);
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
        [range.0, range.1].map(|t| branch.curve.project(mitre_at(t), branch.t0, branch.t1).0)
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

/// The new place of `vertex` ([`VertexPlan`]). Where all its faces of the skin have one normal there, its image.
/// Otherwise the point where the new curves of the two edges that meet most steeply at it come closest, searched
/// along both from where they were, over a reach that grows until they meet ([`MEET_REACH_FIRST`]); every other edge
/// of the vertex has to pass that point within its tolerance.
///
/// # Errors
/// [`SkinError::VertexSplits`] where the two edges do not meet within their tolerances, or another edge does not pass
/// the point.
fn vertex_plan(
    vertex: VertexRef<'_>,
    index: &BTreeMap<FaceId, usize>,
    edges: &BTreeMap<EdgeId, &EdgePlan>,
    distance: f64,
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
    // The normals of the faces of the skin around the vertex.
    let mut normals: Vec<Vec3> = Vec::new();
    for (edge, _, t) in &uses {
        for lane in lanes_in(*edge, index) {
            normals.push(normal_at(lane.face(), lane.pcurve().eval(*t)));
        }
    }
    let first = *normals
        .first()
        .expect("a vertex of the skin lies on an edge with a lane in it");
    let guess = |edge: EdgeRef<'_>, end: usize| edges[&edge.id()].at[end];
    if normals.iter().all(|n| agree(first, *n, distance)) {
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
    let mut reach = MEET_REACH_FIRST * distance.abs();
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
        let over = around(&other.curve, guess(*edge, *end), reach).ok_or(splits)?;
        let (at, off) = other.curve.project(point, over.0, over.1);
        match compare_with_tolerance(off, 0.0, other.tol + within) {
            Comparison::Less | Comparison::Within => {}
            Comparison::Greater => return Err(splits),
        }
        tol = larger_tolerance(tol, off);
        on.insert((edge.id(), *end), at);
    }
    Ok(VertexPlan { point, tol, on })
}

/// The plan of the skin of `faces` at `distance`, read from the world without changing it
/// ([`crate::OperationsWorld::offset_faces`] names the rule and the failures).
///
/// # Preconditions
/// Those of [`crate::OperationsWorld::offset_faces`].
pub(crate) fn planned(world: &World, faces: &[FaceId], distance: f64) -> Result<Plan, SkinError> {
    assert!(!faces.is_empty(), "a skin is the offset of at least one face");
    assert!(
        faces.iter().enumerate().all(|(k, face)| !faces[..k].contains(face)),
        "the faces of a skin are named once each"
    );
    assert!(
        distance.is_finite()
            && compare_exact(distance, 0.0, "a distance as given, checked as the precondition") != Ordering::Equal,
        "a skin lies at a finite distance that is not zero, got {distance}"
    );
    let index: BTreeMap<FaceId, usize> = faces.iter().enumerate().map(|(k, &f)| (f, k)).collect();
    let face_plans = face_plans(world, faces, &index, distance)?;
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
        edge_plans.push((id, edge_plan(world.edge(id), &index, &face_plans, distance)?));
    }
    let by_edge: BTreeMap<EdgeId, &EdgePlan> = edge_plans.iter().map(|(id, plan)| (*id, plan)).collect();
    let mut vertex_plans = Vec::with_capacity(vertex_ids.len());
    for &id in &vertex_ids {
        vertex_plans.push((id, vertex_plan(world.vertex(id), &index, &by_edge, distance)?));
    }
    let by_vertex: BTreeMap<VertexId, &VertexPlan> = vertex_plans.iter().map(|(id, v)| (*id, v)).collect();
    let mut ranges = Vec::with_capacity(edge_plans.len());
    for (id, edge) in &edge_plans {
        ranges.push(new_range(world.edge(*id), edge, &by_vertex)?);
    }
    Ok(Plan {
        faces: face_plans,
        edges: edge_plans,
        vertices: vertex_plans,
        ranges,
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
    let plan = planned(world, faces, distance)?;
    Ok(built(world, &plan, name))
}

/// Builds the sheet of `plan`: a new body with the topology of the faces the plan was made for, on its geometry.
///
/// # Preconditions
/// The world is the one the plan was made in, unchanged in those faces since.
///
/// # Cost
/// O(objects of the faces).
pub(crate) fn built(world: &mut World, plan: &Plan, name: impl Fn(SkinCell<'_>) -> Name) -> Skin {
    // Everything is known: the sheet is built.
    let body = world.add_body(BodyKind::Sheet, name(SkinCell::Body));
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
