//! The extrusion of a planar profile with drafted sides: the profile moved along the normal of its plane while every
//! edge of its boundary moves in its plane along its own normal, away from the face (outward) or into it (inward), by
//! the distance travelled times the taper (the tangent of the draft angle). Neighbouring edges are extended or cut back
//! to where they meet again, so that a corner stays a corner and a tangential join stays tangential. The cells are
//! those of the straight extrusion ([`SweepCell`]), with other geometry:
//!
//! | Cell | Geometry |
//! |---|---|
//! | side face of a line | the plane through the line, tilted by the draft angle against the direction |
//! | side face of an arc or a circle | the cone about the axis of the circle with the draft angle as its half opening angle |
//! | side face of an ellipse or a spline | the swept ruling: the line through each point of the edge tilted by the draft angle in the plane across the edge there, carried along it without a turn about its tangent, the drafted surface of its straight extrusion ([`GeometricAlgorithmsSurface::drafted`]) |
//! | side edge at a tangential join | the common generator of both faces, a line; beside an ellipse or a spline its ruling at the vertex |
//! | side edge between two lines | the line in which their planes meet |
//! | side edge between a line and an arc, or two arcs | the conic in which their surfaces meet, exact as a rational quadratic curve: a plane meets a cone in a conic of the plane, and two cones with parallel axes and the same angle meet in a plane, because the squares of the height cancel in the difference of their equations |
//! | copy of an edge at the start | the edge as it is |
//! | copy of an edge at the end | the edge moved along its normal: a parallel line, a concentric circle of the radius grown or shrunk, cut where the side edges reach the end; for an ellipse or a spline the parameter line of its swept ruling at the end fitted in space, a NURBS curve in the plane of the cap |
//! | caps | the face of the profile, and the face of the moved edges at the end |
//!
//! **One rule for every corner.** At height s the corner is the crossing of the two moved edges next to it. In the
//! frame of the corner its point is v + s·m + (η(s) − η(0))·w with η(s) = ε·√D(s) for a quadratic D: two lines give a
//! constant D (a line), a line and a circle a linear D (a parabola in the plane of the line), two circles a quadratic
//! D (a conic in the plane where the cones meet), a tangential join a constant D along the common generator. The sign
//! ε picks the crossing the corner starts in at the vertex and keeps while D stays positive: where D reaches 0 the two
//! crossings meet and the corner is lost.
//!
//! **Edges that vanish.** The boundary moves up as a front (module `front`): where an edge shrinks to nothing before the
//! end, its side face ends in a point, and from there on its neighbours meet in a corner of their own by the same rule.
//! A loop whose edges all vanish in one point closes there: a circle alone in the apex of its cone, lines in that of a
//! pyramid, an arc at a corner and then the lines that stay. A hole that closes leaves the cap at the end without it; an
//! outer loop that closes ends the body there, without a cap at the end. What remains as a ridge is not built
//! ([`SweepError::DraftCollapses`]).
//!
//! **Checked at the end and where edges vanish.** Between two such heights a drafted body is valid where the upper one
//! is: the length of a line between two corners and the radius of a circle are linear in the height, so positive between
//! two positive values; a corner exists over the whole height where D does (its minimum over the height in closed form);
//! a boundary that overlaps itself somewhere overlaps further, because every edge moves at the same rate in the same
//! sense relative to the face, up to a hole that lies around the outer loop at the end instead of in it. An ellipse or a
//! spline is checked over the whole height: its swept ruling is proven regular over the side face, else its moved copy
//! reaches a centre of its curvature on the way ([`SweepError::DraftCollapses`]). A corner beside one is built where
//! the join is tangential; a sharp one would have as its side edge the curve in which the swept ruling meets the
//! surface of the neighbour, which has no closed form ([`SweepError::Unsupported`]).
//!
//! **Cost:** O(objects of the profile) objects and, at each corner beside a cone, a fit of the curve of the side edge in
//! the parameter plane of the cone; O(n²) boxes and an intersection per pair of the n edges at the end whose boxes meet,
//! to check that they do not cross, and as much for a loop at each height where edges of it vanish.

mod front;

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometric_algorithms::Draft as NeutralDraft;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{PlanarLoop, PlanarPiece};
use pm_geometry::{
    AnalyticSurface, Circle, Cone, Curve, CurveEval, ExtrusionSurface, Frame, Line, Line2, NormalSide, PCurve,
    PCurveEval, Plane, Surface, SurfaceCurve, SurfaceEval, unroll,
};
use pm_naming::Name;
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Transform, Vec2, Vec3, atan,
    atan2, classify, compare_exact, compare_with_tolerance, cos, largest_tolerance,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, LaneSpec, VertexId, World};
use pm_trace::{Module, Span, Trace};

use self::front::{LoopFront, Place, Rail};
use crate::planar::{CurveSpan, SpanJoint, first_meeting};
use crate::product::{
    Profile, SideLoops, SidePiece, Step, Swept, add_cap, add_side, is_smooth, rail_directions, rim_directions,
    sheet_profile, side_facing, tolerance,
};
use crate::sweep::{SweepCell, SweepEnd, SweepError};
use crate::unnamed;

/// The surface a drafted side face lies on, with the curves of its rims in its parameter plane, in the parameter of the
/// edge of the profile: what [`Swept::Drafted`] holds.
///
/// Invariant: `start` is the copy of the edge at the start on `surface`, `end` the moved copy at the end; both run with
/// the parameter of the edge (a moved line, a concentric circle and a parameter line of the swept ruling keep it).
/// Established by [`drafted_edge`].
#[derive(Clone, Debug)]
pub(crate) struct DraftedSide {
    /// The plane, the cone or the swept ruling.
    pub(crate) surface: Surface,
    /// The copy of the edge at the start, in the parameter plane.
    pub(crate) start: PCurve,
    /// The moved copy at the end, in the parameter plane.
    pub(crate) end: PCurve,
    /// True if the normal of the surface points against the tangent of the edge times the direction.
    pub(crate) normal_reversed: bool,
}

/// What an edge of the profile is, for the corners beside it: where its moved copies lie at every height.
#[derive(Clone, Copy, Debug)]
enum Shape {
    /// A line along the unit vector `direction`, moving along its outward normal `outward`.
    Line { direction: Vec3, outward: Vec3 },
    /// A circle about `centre` of `radius`, whose radius grows by `rate` per unit of height (`taper` where the face lies
    /// inside the circle, −`taper` where it lies outside).
    Circle { centre: Vec3, radius: f64, rate: f64 },
    /// An ellipse or a spline, whose side face is its swept ruling: its moved copies are parameter lines of that
    /// surface, without a closed form a sharp corner beside it could be found by.
    Swept,
}

impl Shape {
    /// The shape of the moved copy at `height`.
    fn moved(self, height: f64, draft: &Draft) -> Shape {
        match self {
            Shape::Circle { centre, radius, rate } => Shape::Circle {
                centre: centre + draft.direction * height,
                radius: radius + rate * height,
                rate,
            },
            Shape::Line { .. } | Shape::Swept => self,
        }
    }
}

/// A side edge as one of the two faces beside it sees it: the edge, its curve in the parameter plane of the face, and
/// their range.
type RailPiece = (EdgeId, PCurve, (f64, f64));

/// An edge of the profile with what the draft makes of it.
#[derive(Clone, Debug)]
struct DraftedEdge {
    /// Where its moved copies lie.
    shape: Shape,
    /// Its side face.
    side: DraftedSide,
    /// Its moved copy at the end, over the whole curve: a line, a circle or the fit of the parameter line of a swept
    /// ruling, in the parameter of the edge; none for a circle that shrinks to its centre by the end.
    end_curve: Option<Curve>,
    /// How far the moved copy lies from the rim at the end of the side face at most: 0 where it is the rim (a line, a
    /// circle), the deviation of the fit for a swept ruling.
    deviation: f64,
}

impl DraftedEdge {
    /// The moved copy of the edge `e` at `height`, over the whole curve in the parameter of the edge: a line, a circle or
    /// the parameter line of its swept ruling; none for a circle that has shrunk to its centre there.
    fn moved(&self, world: &World, e: EdgeId, height: f64, draft: &Draft) -> Option<Curve> {
        match (world.edge(e).curve(), self.shape) {
            (Curve::Line(line), Shape::Line { outward, .. }) => {
                let travel = draft.direction + outward * draft.taper;
                Some(Curve::Line(Line::new(
                    line.origin() + travel * height,
                    line.direction(),
                )))
            }
            (Curve::Circle(circle), Shape::Circle { radius, rate, .. }) => {
                let radius = radius + rate * height;
                // A circle shrunk to its centre within the tolerance has closed.
                match classify(radius, draft.tol) {
                    Comparison::Greater => {
                        let lift = Transform::from_translation(draft.direction * height);
                        Some(Curve::Circle(Circle::new(circle.frame().transformed(&lift), radius)))
                    }
                    Comparison::Within | Comparison::Less => None,
                }
            }
            (_, Shape::Swept) => {
                let (PCurve::Line2(start), PCurve::Line2(end)) = (&self.side.start, &self.side.end) else {
                    unreachable!("the rims of a swept ruling are parameter lines");
                };
                let foot = start.origin() + (end.origin() - start.origin()) * (height / draft.height);
                let rim = PCurve::Line2(Line2::new(foot, start.direction()));
                Some(Curve::Surface(Arc::new(SurfaceCurve::new(
                    self.side.surface.clone(),
                    rim,
                ))))
            }
            (curve, shape) => unreachable!("the shape {shape:?} is that of the curve of the edge, not of {curve:?}"),
        }
    }

    /// The range of `curve`, the moved copy of the edge `e` at some height, between the corners there at the start and at
    /// the end of the edge (`corners`): a line from the projection of the one corner to that of the other, an arc
    /// between their angles unrolled next to those of the edge; the range of the edge for a ring, which has no corners,
    /// and for an ellipse or a spline, whose corners are tangential and whose moved copy, a parameter line of its swept
    /// ruling, keeps the parameter of the edge.
    ///
    /// # Errors
    /// [`SweepError::DraftCollapses`] where the moved copy is no longer than the minimum size, or runs backwards, or
    /// where an arc has lost more than a half turn at one of its ends; for an ellipse or a spline also where its length does not converge, which proves no length.
    fn range_between(
        &self,
        world: &World,
        e: EdgeId,
        curve: &Curve,
        corners: Option<(Vec3, Vec3)>,
        draft: &Draft,
    ) -> Result<(f64, f64), SweepError> {
        let edge = world.edge(e);
        let (t0, t1, length) = match (self.shape, corners, curve) {
            (Shape::Swept, _, _) => {
                let length = curve
                    .length(edge.t0(), edge.t1())
                    .map_err(|_| SweepError::DraftCollapses(e))?;
                (edge.t0(), edge.t1(), length)
            }
            (_, None, _) => return Ok((edge.t0(), edge.t1())),
            (_, Some((from, to)), Curve::Line(line)) => {
                let at = |p: Vec3| (p - line.origin()).dot(line.direction());
                let (t0, t1) = (at(from), at(to));
                (t0, t1, t1 - t0)
            }
            (_, Some((from, to)), Curve::Circle(circle)) => {
                let frame = circle.frame();
                let angle = |p: Vec3| {
                    let local = frame.local(p);
                    atan2(local.y, local.x)
                };
                let (t0, t1) = (unroll(angle(from), edge.t0(), TAU), unroll(angle(to), edge.t1(), TAU));
                // Corners that have cut the arc back by more than a half turn unroll to a range of more than a turn.
                match compare_with_tolerance(TAU * circle.radius(), (t1 - t0) * circle.radius(), draft.tol) {
                    Comparison::Greater => {}
                    Comparison::Within | Comparison::Less => return Err(SweepError::DraftCollapses(e)),
                }
                (t0, t1, (t1 - t0) * circle.radius())
            }
            (_, _, other) => panic!("the moved copy of a line or a circle is of its kind, not {other:?}"),
        };
        match compare_with_tolerance(length, MIN_FEATURE_FACTOR * draft.tol, draft.tol) {
            Comparison::Greater => Ok((t0, t1)),
            Comparison::Within | Comparison::Less => Err(SweepError::DraftCollapses(e)),
        }
    }
}

/// See [`crate::OperationsWorld::extrude_drafted`].
pub(crate) fn extrude_drafted(
    world: &mut World,
    profile_body: BodyId,
    vector: Vec3,
    taper: f64,
    body: Name,
    mut name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, SweepError> {
    Trace::span(Span::Extrude, Module::Operations, || {
        let p = sheet_profile(world, profile_body);
        assert!(
            taper.is_finite() && compare_exact(taper, 0.0, "a taper as given, checked as given") != Ordering::Equal,
            "the taper of a drafted extrusion is finite and not 0 (without a draft it is the straight extrusion), got \
             {taper}"
        );
        let height = vector.dot(p.normal);
        let off = (vector - p.normal * height).length();
        assert!(
            matches!(classify(off, LINEAR_RESOLUTION), Comparison::Less | Comparison::Within),
            "a drafted extrusion goes along the normal of its profile, got {vector:?} for {:?}",
            p.normal
        );
        let tol = tolerance(world, &p);
        // A height within the tolerance of the minimum size does not surely reach it, and fails as below it.
        match compare_with_tolerance(height.abs(), MIN_FEATURE_FACTOR * tol, tol) {
            Comparison::Less | Comparison::Within => return Err(SweepError::TooShort(height)),
            Comparison::Greater => {}
        }
        let up = compare_exact(height, 0.0, "a height beyond the minimum size, which is not zero") == Ordering::Greater;
        let draft = Draft {
            normal: p.normal,
            direction: if up { p.normal } else { -p.normal },
            height: height.abs(),
            taper,
            up,
            tol,
        };
        built(world, &p, &draft, body, &mut name)
    })
}

/// What the corners and the faces of a drafted extrusion are derived from.
#[derive(Clone, Copy, Debug)]
struct Draft {
    /// The normal of the profile: the material of the face lies left of its lanes seen from it.
    normal: Vec3,
    /// The unit direction of travel, ± the normal.
    direction: Vec3,
    /// How far it travels, above the minimum size.
    height: f64,
    /// How far the boundary moves outwards per unit of travel; negative inwards.
    taper: f64,
    /// True if it travels along the normal.
    up: bool,
    /// The tolerance of the decisions about the profile.
    tol: f64,
}

/// The body of the drafted extrusion of `p` (see [`extrude_drafted`]).
///
/// # Errors
/// As [`crate::OperationsWorld::extrude_drafted`].
fn built(
    world: &mut World,
    p: &Profile,
    draft: &Draft,
    body: Name,
    name: &mut impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, SweepError> {
    let face = p.face();
    let up = draft.up;
    let mut edges: BTreeMap<EdgeId, DraftedEdge> = BTreeMap::new();
    for &e in &p.edges {
        edges.insert(e, drafted_edge(world, e, p.direction_of(e), draft)?);
    }
    let fronts: Vec<LoopFront> = p
        .contours
        .iter()
        .map(|steps| {
            let smooth = |v: VertexId| {
                let joins = p.joins[&v]
                    .through()
                    .expect("a vertex of the face of a sheet lies inside a closed loop");
                is_smooth(world, v, joins)
            };
            LoopFront::of(world, steps, &edges, smooth, draft)
        })
        .collect::<Result<_, _>>()?;
    let closed = |l: usize| fronts[l].open.is_empty();
    // An outer loop closes only where the face shrinks, and then every hole grows into it before.
    if p.contours.len() > 1
        && let Some(outer) = (0..p.contours.len()).find(|&l| {
            closed(l) && compare_exact(draft.taper, 0.0, "a taper as given, which is not 0") == Ordering::Less
        })
    {
        let other = if outer == 0 { 1 } else { 0 };
        return Err(SweepError::DraftCrosses(
            p.contours[outer][0].edge,
            p.contours[other][0].edge,
        ));
    }
    let mut loop_of: BTreeMap<EdgeId, usize> = BTreeMap::new();
    let mut loop_of_vertex: BTreeMap<VertexId, usize> = BTreeMap::new();
    for (l, steps) in p.contours.iter().enumerate() {
        for step in steps {
            loop_of.insert(step.edge, l);
            let (start, end) = step.vertices(world);
            for v in start.into_iter().chain(end) {
                loop_of_vertex.insert(v, l);
            }
        }
    }
    // Per edge that reaches the end its range there, and its corners there at the start and at the end of its curve.
    let mut ends: BTreeMap<EdgeId, (f64, f64)> = BTreeMap::new();
    let mut end_corners: BTreeMap<EdgeId, (Place, Place)> = BTreeMap::new();
    for front in &fronts {
        for (step, corners) in &front.open {
            let drafted = &edges[&step.edge];
            // An arc that the front could not follow to nothing, as a sharp corner uses it up, may be gone at the end.
            let curve = drafted
                .end_curve
                .as_ref()
                .ok_or(SweepError::DraftCollapses(step.edge))?;
            let ordered = corners.map(|[from, to]| step.direction.ordered(from, to));
            let points = ordered.map(|(from, to)| (front.tops[from].point, front.tops[to].point));
            ends.insert(
                step.edge,
                drafted.range_between(world, step.edge, curve, points, draft)?,
            );
            if let Some((from, to)) = ordered {
                end_corners.insert(step.edge, (Place::Top(from), Place::Top(to)));
            }
        }
    }
    check_end(world, p, &edges, &ends, &fronts, draft)?;

    let mut face_name = |world: &World, cell: SweepCell| name(world, cell).unwrap_or_else(|| unnamed(cell));
    let start_cap = face_name(world, SweepCell::Cap(face.face, SweepEnd::Start));
    let end_cap = face_name(world, SweepCell::Cap(face.face, SweepEnd::End));
    let sides: Vec<(EdgeId, Name)> = p
        .edges
        .iter()
        .map(|&e| (e, face_name(world, SweepCell::Side(e, 0))))
        .collect();
    let result = world.add_body(BodyKind::Solid, body);
    let shell = world.add_shell(result);
    let mut bottom_vertex = BTreeMap::new();
    // Per loop and place above the start the vertex there.
    let mut above: BTreeMap<(usize, Place), VertexId> = BTreeMap::new();
    let mut add_above =
        |world: &mut World, name: &mut dyn FnMut(&World, SweepCell) -> Option<Name>, l: usize, at: Place| {
            if above.contains_key(&(l, at)) {
                return;
            }
            let vertex = match at {
                Place::Event(event) => world.add_vertex(fronts[l].events[event], Some(draft.tol), None),
                Place::Top(top) => {
                    let top = fronts[l].tops[top];
                    let tol = top.vertex.map_or(Some(draft.tol), |v| world.vertex(v).tol());
                    let at_end = top.vertex.and_then(|v| name(world, SweepCell::VertexCopy(v, 1)));
                    world.add_vertex(top.point, tol, at_end)
                }
                Place::Start(_) => unreachable!("a side edge ends above the start"),
            };
            above.insert((l, at), vertex);
        };
    // The side edges as (loop, index): those of the vertices of the profile in their order, then those that start above.
    let rails = || (0..fronts.len()).flat_map(|l| (0..fronts[l].rails.len()).map(move |r| (l, r)));
    let mut rail_of: BTreeMap<VertexId, (usize, usize)> = BTreeMap::new();
    for (l, r) in rails() {
        if let Place::Start(v) = fronts[l].rails[r].from {
            rail_of.insert(v, (l, r));
        }
    }
    let above_start = rails().filter(|&(l, r)| !matches!(fronts[l].rails[r].from, Place::Start(_)));
    let order: Vec<(usize, usize)> = p.vertices.iter().map(|v| rail_of[v]).chain(above_start).collect();
    for &v in &p.vertices {
        let (point, vertex_tol) = (world.vertex(v).point(), world.vertex(v).tol());
        let at_start = name(world, SweepCell::VertexCopy(v, 0));
        bottom_vertex.insert(v, world.add_vertex(point, vertex_tol, at_start));
        let (l, r) = rail_of[&v];
        add_above(world, name, l, fronts[l].rails[r].to);
    }
    for &(l, r) in &order[p.vertices.len()..] {
        add_above(world, name, l, fronts[l].rails[r].to);
    }
    let mut bottom_edge = BTreeMap::new();
    let mut top_edge = BTreeMap::new();
    for &e in &p.edges {
        let data = world.edge(e).data().clone();
        let at = |vertices: &BTreeMap<VertexId, VertexId>, v: Option<VertexId>| v.map(|v| vertices[&v]);
        let start = (at(&bottom_vertex, data.start()), at(&bottom_vertex, data.end()));
        let copy = name(world, SweepCell::EdgeCopy(e, 0));
        let bottom = world.add_edge(
            data.curve().clone(),
            data.t0(),
            data.t1(),
            start.0,
            start.1,
            data.tol(),
            copy,
        );
        bottom_edge.insert(e, bottom);
        let (Some(&(t0, t1)), Some(curve)) = (ends.get(&e), &edges[&e].end_curve) else {
            continue;
        };
        let corners = end_corners.get(&e);
        let end = (
            corners.map(|(from, _)| above[&(loop_of[&e], *from)]),
            corners.map(|(_, to)| above[&(loop_of[&e], *to)]),
        );
        let moved = name(world, SweepCell::EdgeCopy(e, 1));
        // A line and a circle are the rims of their side faces; the fit of the moved copy of an ellipse or a spline
        // lies as far from the rim of its swept ruling as the fit deviates.
        let tol = match edges[&e].shape {
            Shape::Line { .. } | Shape::Circle { .. } => data.tol(),
            Shape::Swept => Some(largest_tolerance(data.tol().into_iter().chain([edges[&e].deviation]))),
        };
        let top = world.add_edge(curve.clone(), t0, t1, end.0, end.1, tol, moved);
        top_edge.insert(e, top);
    }
    // Per loop and side edge the edge, and its curve in the parameter plane of the side face of each edge beside it.
    // An edge meets the side edges at the end of its step as the first of their two, those at its start as the second.
    let mut beside: BTreeMap<(EdgeId, usize), Vec<RailPiece>> = BTreeMap::new();
    for (l, r) in order {
        let found = &fronts[l].rails[r];
        let mut deviation = draft.tol;
        let mut pcurves = Vec::with_capacity(found.edges.len());
        for (i, &edge) in found.edges.iter().enumerate() {
            let direction = p.direction_of(edge);
            let (from, to) = Step { edge, direction }.range(world);
            let at_vertex = if i == 0 { to } else { from };
            let (pcurve, fitted) = rail_pcurve(found, &edges[&edge].side, at_vertex, draft).expect(
                "a sharp corner on a cone between two positive radii stays away from its apex, where the fit converges",
            );
            deviation = largest_tolerance([deviation, fitted]);
            pcurves.push(pcurve);
        }
        let (cell, start) = match found.from {
            Place::Start(v) => (name(world, SweepCell::Rail(v, 0)), bottom_vertex[&v]),
            Place::Event(_) | Place::Top(_) => (None, above[&(l, found.from)]),
        };
        let edge = world.add_edge(
            found.curve.clone(),
            found.range.0,
            found.range.1,
            Some(start),
            Some(above[&(l, found.to)]),
            Some(deviation),
            cell,
        );
        if found.smooth {
            world.edge_mut(edge).set_smooth(true);
        }
        for (i, (&of, pcurve)) in found.edges.iter().zip(pcurves).enumerate() {
            beside.entry((of, i)).or_default().push((edge, pcurve, found.range));
        }
    }
    add_cap(
        world,
        shell,
        face,
        face.plane.clone(),
        |lane| {
            Some(LaneSpec {
                edge: bottom_edge[&lane.edge],
                ..lane
            })
        },
        up,
        start_cap,
    );
    let shift = Transform::from_translation(draft.direction * draft.height);
    let top_plane = face.plane.transformed(&shift);
    let Surface::Plane(top) = top_plane.clone() else {
        unreachable!("the plane of the face moved is a plane");
    };
    // The cap at the end holds the edges that reach it; where the outer loop closes, the body ends at its apex.
    if (0..p.contours.len()).any(|l| !closed(l)) {
        add_cap(
            world,
            shell,
            face,
            top_plane,
            |lane| {
                let (&(t0, t1), Some(curve)) = (ends.get(&lane.edge)?, &edges[&lane.edge].end_curve) else {
                    return None;
                };
                Some(LaneSpec {
                    edge: top_edge[&lane.edge],
                    direction: lane.direction,
                    pcurve: curve.on_plane(&top, t0, t1).0,
                })
            },
            !up,
            end_cap,
        );
    }
    for (e, side_name) in sides {
        let step = Step {
            edge: e,
            direction: p.direction_of(e),
        };
        let drafted = &edges[&e];
        let swept = Swept::Drafted(Box::new(drafted.side.clone()));
        let data = world.edge(e).data().clone();
        let (bottom, top) = rim_directions(step.direction, up);
        let (ahead, back) = rail_directions(false);
        let lane = |edge, direction, pcurve: PCurve| LaneSpec {
            edge,
            direction,
            pcurve,
        };
        let start_piece = (
            lane(bottom_edge[&e], bottom, drafted.side.start.clone()),
            data.t0(),
            data.t1(),
        );
        // The side edges at the start or at the end of the curve of the edge, from the start up.
        let side_edges = |at_end_of_curve: bool, direction: Direction| -> Vec<SidePiece> {
            let at_end_of_step = at_end_of_curve == (step.direction == Direction::Along);
            let rails = beside.get(&(e, usize::from(!at_end_of_step)));
            rails
                .into_iter()
                .flatten()
                .map(|(edge, pcurve, (r0, r1))| (lane(*edge, direction, pcurve.clone()), *r0, *r1))
                .collect()
        };
        // The side edge ahead of the copy at the start, run up, and the one behind it, run down.
        let ahead_of = || side_edges(bottom == Direction::Along, ahead);
        let behind = || {
            let mut edges = side_edges(bottom == Direction::Against, back);
            edges.reverse();
            edges
        };
        let end_piece = ends
            .get(&e)
            .map(|&(t0, t1)| (lane(top_edge[&e], top, drafted.side.end.clone()), t0, t1));
        let loops = match ((data.start(), data.end()), end_piece) {
            ((Some(_), Some(_)), Some(end_piece)) => SideLoops::Between {
                bottom: start_piece,
                ahead: ahead_of(),
                top: end_piece,
                back: behind(),
            },
            ((Some(_), Some(_)), None) => SideLoops::Apex {
                bottom: Some(start_piece),
                ahead: ahead_of(),
                back: behind(),
            },
            (_, Some(end_piece)) => SideLoops::Rings {
                bottom: start_piece,
                top: end_piece,
            },
            (_, None) => SideLoops::Apex {
                bottom: Some(start_piece),
                ahead: Vec::new(),
                back: Vec::new(),
            },
        };
        let facing = side_facing(step.direction, up, &swept);
        add_side(world, shell, &swept, facing, loops, side_name);
    }
    Ok(result)
}

/// The outward normal of the boundary at the parameter `t` of the edge `e`, whose lane in the face runs `direction`:
/// the tangent of the lane times the normal of the profile, since the face lies left of its lanes seen from it.
fn outward(world: &World, e: EdgeId, direction: Direction, t: f64, normal: Vec3) -> Vec3 {
    let tangent = world.edge(e).tangent_along(direction, t);
    tangent
        .cross(normal)
        .normalized()
        .expect("the tangent of an edge in the plane of the profile is not along its normal")
}

/// The edge `e` of the profile, whose lane runs `direction`, under the draft: its shape, its side face and its moved
/// copy, none for a circle that shrinks to its centre by the end.
///
/// # Errors
/// Those of [`swept_edge`] for an edge that is neither a line nor a circle.
fn drafted_edge(world: &World, e: EdgeId, direction: Direction, draft: &Draft) -> Result<DraftedEdge, SweepError> {
    let edge = world.edge(e);
    let n = draft.direction;
    let k = draft.taper;
    let h = draft.height;
    let middle = 0.5 * (edge.t0() + edge.t1());
    match edge.curve() {
        Curve::Line(line) => {
            let out = outward(world, e, direction, middle, draft.normal);
            let travel = n + out * k;
            let z = line
                .direction()
                .cross(travel)
                .normalized()
                .expect("the travel of a moved line leaves the line");
            let frame = Frame::new(line.origin(), z, line.direction()).expect("the line runs across the normal");
            let plane = Plane::new(frame);
            let shape = Shape::Line {
                direction: line.direction(),
                outward: out,
            };
            let start = edge.curve().on_plane(&plane, edge.t0(), edge.t1()).0;
            let moved = Curve::Line(Line::new(line.origin() + travel * h, line.direction()));
            let end = moved.on_plane(&plane, edge.t0(), edge.t1()).0;
            let side = side_of(Surface::Plane(plane), start, end, edge.curve(), middle, n);
            Ok(DraftedEdge {
                shape,
                side,
                end_curve: Some(moved),
                deviation: 0.0,
            })
        }
        Curve::Circle(circle) => {
            let frame = circle.frame();
            let axis = frame.z();
            // The circle lies in the plane of the profile: its axis is the normal or the normal turned.
            let along_normal = match classify(axis.dot(draft.normal), ANGULAR_RESOLUTION) {
                Comparison::Greater => true,
                Comparison::Less => false,
                Comparison::Within => panic!("a circle of a planar face lies in the plane of the face"),
            };
            // The face lies inside the circle where its lane runs counterclockwise about the normal.
            let inside = along_normal == (direction == Direction::Along);
            let rate = if inside { k } else { -k };
            let widening = compare_exact(rate, 0.0, "a taper as given, which is not 0") == Ordering::Greater;
            let cone_axis = if widening { n } else { -n };
            let cone_frame =
                Frame::new(frame.origin(), cone_axis, frame.x()).expect("the x axis of a circle is across");
            let half_angle = atan(rate.abs());
            let cone = Cone::new(cone_frame, circle.radius(), half_angle);
            // u runs with the angle of the circle where both axes agree, against it otherwise: the axis of the cone is
            // the direction of travel where it widens, which is the normal where the extrusion goes up. v is the length
            // along the generator, cos α of it in height, positive towards the wider end.
            let cone_along_normal = widening == draft.up;
            let u_rate = if cone_along_normal == along_normal { 1.0 } else { -1.0 };
            let end_v = if widening { h } else { -h } / cos(half_angle);
            let start = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(u_rate, 0.0)));
            let end = PCurve::Line2(Line2::new(Vec2::new(0.0, end_v), Vec2::new(u_rate, 0.0)));
            let shape = Shape::Circle {
                centre: frame.origin(),
                radius: circle.radius(),
                rate,
            };
            let side = side_of(Surface::Cone(cone), start, end, edge.curve(), middle, n);
            let mut drafted = DraftedEdge {
                shape,
                side,
                end_curve: None,
                deviation: 0.0,
            };
            drafted.end_curve = drafted.moved(world, e, h, draft);
            Ok(drafted)
        }
        Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => swept_edge(world, e, direction, draft),
    }
}

/// The edge `e` of the profile, an ellipse, a spline or another curve without a drafted surface of a closed form, whose
/// lane runs `direction`, under the draft: its side face the drafted surface of its straight extrusion about the plane
/// of the profile ([`GeometricAlgorithmsSurface::drafted`]), the line through each point of the edge tilted by the
/// draft angle in the plane across the edge, out of the face where the draft goes outward, carried along the edge
/// without a turn about its tangent; its moved copy the parameter line of that surface at the height of the end,
/// fitted in space with the parameter of the edge (periodic for a ring), a NURBS curve in the plane of the end.
///
/// The drafted surface takes the length along the straight lines of the extrusion to that along its rulings, so that
/// the end at the height h lies at the length h / cos α along the rulings, α the draft angle.
///
/// # Errors
/// [`SweepError::Unsupported`] where the edge has no drafted surface: it leaves the plane of the profile or has no
/// spine ([`pm_geometric_algorithms::DraftRefusal`]), or where the fit of its moved copy does not reach its accuracy;
/// [`SweepError::DraftCollapses`] where the swept ruling is not proven regular over the side face: the moved copy
/// reaches a centre of curvature of the edge before the end.
///
/// # Cost
/// The drafted surface (a sweep surface, or the spine of a curve without its higher derivatives fitted), the proof of
/// its regularity over the side face and the fit of the moved copy.
fn swept_edge(world: &World, e: EdgeId, direction: Direction, draft: &Draft) -> Result<DraftedEdge, SweepError> {
    let edge = world.edge(e);
    let n = draft.direction;
    let (t0, t1) = (edge.t0(), edge.t1());
    let middle = 0.5 * (t0 + t1);
    let curve = edge.curve();
    let angle = atan(draft.taper.abs());
    let reach = draft.height / cos(angle);
    let straight = Surface::Extrusion(Arc::new(ExtrusionSurface::new(curve.clone(), n)));
    // The part narrows along the pull: against the travel where the boundary moves outward, along it inward.
    let widening = compare_exact(draft.taper, 0.0, "a taper as given, which is not 0") == Ordering::Greater;
    let pull = if widening { -n } else { n };
    let out = outward(world, e, direction, middle, draft.normal);
    // The straight side face faces out of the face or into it, never along its boundary.
    let outside = match classify(straight.normal(middle, 0.0).dot(out), ANGULAR_RESOLUTION) {
        Comparison::Greater => NormalSide::Positive,
        Comparison::Less => NormalSide::Negative,
        Comparison::Within => panic!("the extrusion of an edge of a planar profile along its normal faces across it"),
    };
    let region = Box2::new(Vec2::new(t0, 0.0), Vec2::new(t1, reach));
    let neutral = NeutralDraft::new(curve.eval(middle), pull, angle);
    let (surface, map) = straight
        .drafted(region, &neutral, outside, draft.tol)
        .map_err(|_| SweepError::Unsupported(e, 0))?;
    let corners = [(t0, 0.0), (t1, 0.0), (t0, reach), (t1, reach)].map(|(u, v)| map.global(Vec2::new(u, v)));
    if !surface.is_proven_regular_over(Box2::from_points(corners)) {
        return Err(SweepError::DraftCollapses(e));
    }
    let rim = |along: f64| PCurve::Line2(Line2::new(map.global(Vec2::new(0.0, along)), map.x()));
    let (start, end) = (rim(0.0), rim(reach));
    let on_side = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), end.clone())));
    let ring = edge.start().is_none();
    let (fit, deviation) = on_side
        .fitted(t0, t1, ring)
        .map_err(|_| SweepError::Unsupported(e, 0))?;
    let side = side_of(surface, start, end, curve, middle, n);
    Ok(DraftedEdge {
        shape: Shape::Swept,
        side,
        end_curve: Some(Curve::Nurbs(Arc::new(fit))),
        deviation,
    })
}

/// The side face on `surface` with the rims `start` and `end` of the edge on `curve`, its normal compared at the middle
/// `t` of the edge with the tangent of the edge times the direction `n`.
fn side_of(surface: Surface, start: PCurve, end: PCurve, curve: &Curve, t: f64, n: Vec3) -> DraftedSide {
    let uv = start.eval(t);
    let normal = surface.normal(uv.x, uv.y);
    let rule = curve.derivative(t).cross(n);
    // The side face is tilted by less than a right angle from the straight one: its normal is never across the rule.
    let normal_reversed = match classify(normal.dot(rule), ANGULAR_RESOLUTION * rule.length()) {
        Comparison::Greater => false,
        Comparison::Less => true,
        Comparison::Within => panic!("a draft below a right angle tilts a side face by less than a right angle"),
    };
    DraftedSide {
        surface,
        start,
        end,
        normal_reversed,
    }
}

/// The curve of the side edge `rail` in the parameter plane of the side face `side`, whose edge has the parameter
/// `at_vertex` at the end the side edge starts at or beside, with the deviation of the curve: exact on a plane
/// ([`GeometricAlgorithmsCurve::on_plane`]); at a tangential corner on a cone or a swept ruling, also up to the apex of
/// a cone, a parameter line across the rims, exact: the ruling through the point where the side edge starts; at a sharp
/// corner on a cone fitted from the parameters of its points unrolled next to that point ([`Surface::fit_pcurve`]).
/// Beside a swept ruling every corner is tangential and starts at a vertex of the profile.
///
/// # Errors
/// [`pm_numerics::SolveError`] where the fit does not converge.
fn rail_pcurve(
    rail: &Rail,
    side: &DraftedSide,
    at_vertex: f64,
    draft: &Draft,
) -> Result<(PCurve, f64), pm_numerics::SolveError> {
    let (r0, r1) = rail.range;
    let at_rim = side.start.eval(at_vertex);
    let start = match (&side.surface, rail.from) {
        (Surface::Cone(cone), Place::Event(_) | Place::Top(_)) => cone.uv_of(rail.curve.eval(r0), at_rim),
        _ => at_rim,
    };
    match &side.surface {
        Surface::Plane(plane) => Ok(rail.curve.on_plane(plane, r0, r1)),
        Surface::Cone(cone) if !rail.smooth => side
            .surface
            .fit_pcurve(vec![r0, r1], None, |t| Ok(cone.uv_of(rail.curve.eval(t), start))),
        Surface::Cone(_) | Surface::Sweep(_) => {
            let risen = (side.end.eval(at_vertex) - at_rim) * (rail.rise / draft.height);
            let line = Line2::over(start, risen, (r0, r1)).expect("a rail rises along the side it lies on");
            Ok((PCurve::Line2(line), 0.0))
        }
        other => panic!("a drafted side face lies on a plane, a cone or a swept ruling, not on {other:?}"),
    }
}

/// Checks that the moved copies of the edges at the end, those with a range in `ends` (of the loops that stay open),
/// bound a face: no two of them meet elsewhere than at the corner between two that follow each other in a loop
/// ([`first_meeting`]), the moved copy of a ring edge following itself at its start; and the moved copy of every hole
/// lies inside that of the outer loop. Without that a hole that grew past the outer loop on every side, as in a narrow
/// ring, meets it nowhere at the end though it crossed it on the way.
///
/// # Errors
/// [`SweepError::DraftCrosses`] with the first two edges whose moved copies meet, or with the first edges of the outer
/// loop and of a hole that is not proven to lie in it. [`SweepError::DraftCollapses`] with an edge where the area of
/// the moved outer loop is not resolved.
///
/// # Cost
/// As [`first_meeting`] for the edges of the profile, and [`PlanarLoop::contains`] per hole.
fn check_end(
    world: &World,
    p: &Profile,
    edges: &BTreeMap<EdgeId, DraftedEdge>,
    ends: &BTreeMap<EdgeId, (f64, f64)>,
    fronts: &[LoopFront],
    draft: &Draft,
) -> Result<(), SweepError> {
    let open: Vec<EdgeId> = p.edges.iter().copied().filter(|e| ends.contains_key(e)).collect();
    let spans: Vec<CurveSpan<'_>> = open
        .iter()
        .map(|e| CurveSpan {
            curve: edges[e]
                .end_curve
                .as_ref()
                .expect("an edge of a loop that stays open has a moved copy at the end"),
            t0: ends[e].0,
            t1: ends[e].1,
            tol: draft.tol,
        })
        .collect();
    let index = |e: EdgeId| open.iter().position(|&x| x == e);
    let rings = open
        .iter()
        .enumerate()
        .filter(|&(_, &e)| world.edge(e).start().is_none())
        .map(|(i, _)| SpanJoint {
            first: i,
            second: i,
            point: spans[i].curve.eval(spans[i].t0),
            tol: draft.tol,
        });
    let corners_met = fronts.iter().flat_map(|front| {
        let count = front.open.len();
        (0..count).filter_map(move |i| {
            let (before, (step, corners)) = (front.open[(i + count - 1) % count].0, front.open[i]);
            Some(SpanJoint {
                first: index(before.edge)?,
                second: index(step.edge)?,
                point: front.tops[corners?[0]].point,
                tol: draft.tol,
            })
        })
    });
    let joints: Vec<SpanJoint> = rings.chain(corners_met).collect();
    if let Some((i, j)) = first_meeting(&spans, &joints, draft.normal, &|_, _, _| true) {
        return Err(SweepError::DraftCrosses(open[i], open[j]));
    }
    // The moved copies of the loops that stay open, each in the direction of travel of its loop.
    let moved: Vec<(EdgeId, Vec<PlanarPiece<'_>>)> = fronts
        .iter()
        .filter(|front| !front.open.is_empty())
        .map(|front| {
            let pieces = front.open.iter().map(|(step, _)| {
                let span = &spans[index(step.edge).expect("an edge that reaches the end has a range there")];
                PlanarPiece {
                    curve: span.curve,
                    t0: span.t0,
                    t1: span.t1,
                    reversed: step.direction == Direction::Against,
                }
            });
            (front.open[0].0.edge, pieces.collect())
        })
        .collect();
    if moved.len() < 2 {
        return Ok(());
    }
    let tops: Vec<Vec3> = fronts
        .iter()
        .flat_map(|front| &front.tops)
        .map(|top| top.point)
        .collect();
    let rings: Vec<(EdgeId, PlanarLoop<'_>)> = moved
        .iter()
        .map(|(first, pieces)| {
            let corners = &tops;
            (*first, PlanarLoop { pieces, corners })
        })
        .collect();
    // The material lies left of every loop: the outer one runs counterclockwise about the normal, the holes clockwise.
    let resolved = draft.tol * p.size;
    let outer = rings.iter().find(|(_, ring)| {
        ring.signed_area(draft.normal, resolved)
            .is_ok_and(|area| classify(area, resolved) == Comparison::Greater)
    });
    let Some((outer, around)) = outer else {
        return Err(SweepError::DraftCollapses(rings[0].0));
    };
    let bounds = around.pieces.iter().fold(Box3::empty(), |bounds, piece| {
        bounds.union(&piece.curve.bounding_box(piece.t0, piece.t1))
    });
    let along = draft.normal.any_perpendicular();
    for (hole, within) in rings.iter().filter(|(first, _)| first != outer) {
        match around.contains(within, &bounds, along, draft.normal) {
            Some(true) => {}
            Some(false) | None => return Err(SweepError::DraftCrosses(*outer, *hole)),
        }
    }
    Ok(())
}
