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
//! **Checked at the end.** A drafted body is valid where its end is: the length of a line between two corners and the
//! radius of a circle are linear in the height, so positive between two positive values; a corner exists over the
//! whole height where D does (its minimum over the height in closed form); a boundary that overlaps itself somewhere
//! overlaps further, because every edge moves at the same rate in the same sense relative to the face, up to a hole
//! that lies around the outer loop at the end instead of in it. An ellipse or a
//! spline is checked over the whole height: its swept ruling is proven regular over the side face, else its moved copy
//! reaches a centre of its curvature on the way ([`SweepError::DraftCollapses`]). A corner beside one is built where
//! the join is tangential; a sharp one would have as its side edge the curve in which the swept ruling meets the
//! surface of the neighbour, which has no closed form ([`SweepError::Unsupported`]).
//!
//! **A loop that closes.** A loop ends where its moved copy encloses no area any more: its side faces meet in what
//! remains of it. Built where that is a point ([`LoopEnd::Apex`]): a circle alone that shrinks to its centre (a cone
//! up to its apex), lines whose corners all meet where the first edge vanishes (a pyramid). A hole that closes leaves
//! the cap at the end without it; an outer loop that closes ends the body there, without a cap at the end. What
//! remains as a ridge, and an edge that vanishes alone, are events the drafted extrusion does not build
//! ([`SweepError::DraftCollapses`]).
//!
//! **Cost:** O(objects of the profile) objects and, at each corner beside a cone, a fit of the curve of the side edge in
//! the parameter plane of the cone; O(n²) boxes and an intersection per pair of the n edges at the end whose boxes meet,
//! to check that they do not cross.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometric_algorithms::Draft as NeutralDraft;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{PlanarLoop, PlanarPiece};
use pm_geometry::{
    AnalyticSurface, Circle, Cone, Curve, CurveEval, ExtrusionSurface, Frame, KnotVector, Line, Line2, NormalSide,
    NurbsCurve, PCurve, PCurveEval, Plane, Surface, SurfaceCurve, SurfaceEval, unroll,
};
use pm_naming::Name;
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Transform, Vec2, Vec3, atan,
    atan2, classify, compare_exact, compare_with_tolerance, cos, largest_tolerance, smallest_exact, sqrt,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, LaneSpec, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::planar::{CurveSpan, SpanJoint, first_meeting};
use crate::product::{
    Profile, SideLoops, Step, Swept, add_cap, add_side, is_smooth, rail_directions, rim_directions, sheet_profile,
    side_facing, tolerance,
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

/// Where a loop of the profile ends, by the rule of the module.
#[derive(Clone, Copy, Debug)]
enum LoopEnd {
    /// At the end of the height: its moved copy bounds the cap there.
    Open,
    /// In `point`, before the end or at it: every edge of the loop shrinks to nothing there at once; its side faces
    /// meet there, at the apex of a cone or of a pyramid.
    Apex {
        /// Where the loop closes.
        point: Vec3,
    },
}

/// Where the corner at a vertex lies at every height s from the start: origin + s·along, moved across by a bend where
/// a circle meets it.
///
/// Invariant: `along` has a component 1 along the direction of travel. Established by [`corner_track`].
#[derive(Clone, Copy, Debug)]
struct Track {
    /// The vertex.
    origin: Vec3,
    /// How far the corner moves per unit of height, without the bend.
    along: Vec3,
    /// How the corner moves across; none where it moves straight (two lines, a tangential join).
    bend: Option<Bend>,
}

/// The bend of a [`Track`]: (η(s) − η(0))·across with η(s) = sign·√D(s), D(s) = a·s² + b·s + c.
///
/// Invariant: `across` is a unit vector perpendicular to the `along` of its track; D(0) > 0; `sign` is ±1. Established
/// by [`corner_track`].
#[derive(Clone, Copy, Debug)]
struct Bend {
    across: Vec3,
    quadratic: [f64; 3],
    sign: f64,
}

impl Bend {
    /// D(s).
    fn discriminant(&self, s: f64) -> f64 {
        let [a, b, c] = self.quadratic;
        (a * s + b) * s + c
    }

    /// η(s) − η(0): how far the corner has moved across at height s.
    ///
    /// # Preconditions
    /// D(s) ≥ 0.
    fn moved(&self, s: f64) -> f64 {
        self.sign * (sqrt(self.discriminant(s)) - sqrt(self.discriminant(0.0)))
    }

    /// The slope dη/ds at height s.
    ///
    /// # Preconditions
    /// D(s) > 0.
    fn slope(&self, s: f64) -> f64 {
        let [a, b, _] = self.quadratic;
        self.sign * (2.0 * a * s + b) / (2.0 * sqrt(self.discriminant(s)))
    }

    /// The smallest value of D over [0, h]: at an end, or at the vertex of the parabola D where it lies inside (a
    /// maximum there is no smaller than the ends, so it may stand among them).
    fn smallest(&self, h: f64) -> f64 {
        let [a, b, _] = self.quadratic;
        let ends = [self.discriminant(0.0), self.discriminant(h)];
        // A leading coefficient of exactly 0 is a D linear by construction; a parabola however flat has its vertex
        // where the formula puts it, inside or far outside the height.
        let flat = compare_exact(
            a,
            0.0,
            "the leading coefficient as constructed: exactly 0 for a linear D",
        ) == Ordering::Equal;
        let vertex = (!flat).then(|| -b / (2.0 * a)).filter(|&s| {
            compare_exact(
                s,
                0.0,
                "the vertex of a parabola against the start of the height, exact as computed",
            ) == Ordering::Greater
                && compare_exact(
                    s,
                    h,
                    "the vertex of a parabola against the end of the height, exact as computed",
                ) == Ordering::Less
        });
        smallest_exact(
            ends.into_iter().chain(vertex.map(|s| self.discriminant(s))),
            f64::INFINITY,
            "values of one polynomial, the smallest of which bounds it over the height",
        )
    }
}

impl Track {
    /// The point of the corner at height s.
    fn point(&self, s: f64) -> Vec3 {
        let moved = self.bend.map_or(Vec3::ZERO, |bend| bend.across * bend.moved(s));
        self.origin + self.along * s + moved
    }
}

/// The corner at a vertex as it reaches the end at height `h`: its side edge and its point there.
#[derive(Clone, Debug)]
struct Corner {
    /// The curve of the side edge from the vertex to `top`, over [`Corner::range`].
    curve: Curve,
    /// The range of the curve.
    range: (f64, f64),
    /// Its point at the end.
    top: Vec3,
    /// True if the edges join tangentially there.
    smooth: bool,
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
    let mut tracks: BTreeMap<VertexId, (Track, bool)> = BTreeMap::new();
    for &v in &p.vertices {
        let joins = p.joins[&v]
            .through()
            .expect("a vertex of the face of a sheet lies inside a closed loop");
        let smooth = is_smooth(world, v, joins);
        tracks.insert(v, (corner_track(world, v, joins, &edges, draft, smooth)?, smooth));
    }
    let loop_ends: Vec<LoopEnd> = p
        .contours
        .iter()
        .map(|steps| loop_end(world, steps, &edges, &tracks, draft))
        .collect::<Result<_, _>>()?;
    let closed = |l: usize| matches!(loop_ends[l], LoopEnd::Apex { .. });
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
    let mut corners: BTreeMap<VertexId, Corner> = BTreeMap::new();
    for &v in &p.vertices {
        let (track, smooth) = tracks[&v];
        let incoming = p.joins[&v].any().edge;
        let corner = match loop_ends[loop_of_vertex[&v]] {
            LoopEnd::Open => corner(&track, smooth, incoming, draft)?,
            LoopEnd::Apex { point, .. } => apex_corner(track.origin, point, smooth),
        };
        corners.insert(v, corner);
    }
    let mut ends: BTreeMap<EdgeId, (f64, f64)> = BTreeMap::new();
    for &e in p.edges.iter().filter(|e| !closed(loop_of[e])) {
        ends.insert(e, end_range(world, e, &edges[&e], &corners, draft)?);
    }
    check_end(world, p, &edges, &ends, &corners, draft)?;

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
    let mut top_vertex = BTreeMap::new();
    // Per loop that closes in a point of its corners, the vertex there.
    let mut apex_vertex: BTreeMap<usize, VertexId> = BTreeMap::new();
    for &v in &p.vertices {
        let (point, vertex_tol) = (world.vertex(v).point(), world.vertex(v).tol());
        let at_start = name(world, SweepCell::VertexCopy(v, 0));
        bottom_vertex.insert(v, world.add_vertex(point, vertex_tol, at_start));
        let l = loop_of_vertex[&v];
        let top = match loop_ends[l] {
            LoopEnd::Open => {
                let at_end = name(world, SweepCell::VertexCopy(v, 1));
                world.add_vertex(corners[&v].top, vertex_tol, at_end)
            }
            LoopEnd::Apex { point, .. } => *apex_vertex
                .entry(l)
                .or_insert_with(|| world.add_vertex(point, Some(draft.tol), None)),
        };
        top_vertex.insert(v, top);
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
        let end = (at(&top_vertex, data.start()), at(&top_vertex, data.end()));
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
    // Per vertex its side edge, and its curve in the parameter plane of the side face of each edge beside it.
    let mut rail = BTreeMap::new();
    let mut rail_pcurves: BTreeMap<(VertexId, EdgeId), PCurve> = BTreeMap::new();
    for &v in &p.vertices {
        let c = &corners[&v];
        let (incoming, outgoing) = p.joins[&v].through().expect("a vertex inside a closed loop");
        let mut deviation = draft.tol;
        for (step, at_vertex) in [(incoming, incoming.range(world).1), (outgoing, outgoing.range(world).0)] {
            let (pcurve, fitted) = rail_pcurve(c, &edges[&step.edge].side, at_vertex).expect(
                "a side edge on a cone between two positive radii stays away from its apex, where the fit converges",
            );
            deviation = largest_tolerance([deviation, fitted]);
            rail_pcurves.insert((v, step.edge), pcurve);
        }
        let cell = name(world, SweepCell::Rail(v, 0));
        let (r0, r1) = c.range;
        let edge = world.add_edge(
            c.curve.clone(),
            r0,
            r1,
            Some(bottom_vertex[&v]),
            Some(top_vertex[&v]),
            Some(deviation),
            cell,
        );
        if c.smooth {
            world.edge_mut(edge).set_smooth(true);
        }
        rail.insert(v, edge);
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
    // The cap at the end holds the loops that stay open; where the outer loop closes, the body ends at its apex.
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
        let side_edge = |v: VertexId, direction: Direction| {
            let (r0, r1) = corners[&v].range;
            (lane(rail[&v], direction, rail_pcurves[&(v, e)].clone()), r0, r1)
        };
        let end_piece = ends
            .get(&e)
            .map(|&(t0, t1)| (lane(top_edge[&e], top, drafted.side.end.clone()), t0, t1));
        let loops = match ((data.start(), data.end()), end_piece) {
            ((Some(start), Some(end)), Some(end_piece)) => {
                let (a, b) = bottom.ordered(start, end);
                SideLoops::Between {
                    bottom: start_piece,
                    ahead: vec![side_edge(b, ahead)],
                    top: end_piece,
                    back: vec![side_edge(a, back)],
                }
            }
            ((Some(start), Some(end)), None) => {
                let (a, b) = bottom.ordered(start, end);
                SideLoops::Apex {
                    bottom: Some(start_piece),
                    ahead: vec![side_edge(b, ahead)],
                    back: vec![side_edge(a, back)],
                }
            }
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
            let end_curve = Curve::Line(Line::new(line.origin() + travel * h, line.direction()));
            let shape = Shape::Line {
                direction: line.direction(),
                outward: out,
            };
            let start = edge.curve().on_plane(&plane, edge.t0(), edge.t1()).0;
            let end = end_curve.on_plane(&plane, edge.t0(), edge.t1()).0;
            let side = side_of(Surface::Plane(plane), start, end, edge.curve(), middle, n);
            Ok(DraftedEdge {
                shape,
                side,
                end_curve: Some(end_curve),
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
            let end_radius = circle.radius() + rate * h;
            let moved = frame.transformed(&Transform::from_translation(n * h));
            // A circle shrunk to its centre within the tolerance has closed, its loop ends at the apex of its cone.
            let end_curve = match classify(end_radius, draft.tol) {
                Comparison::Greater => Some(Curve::Circle(Circle::new(moved, end_radius))),
                Comparison::Within | Comparison::Less => None,
            };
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
            Ok(DraftedEdge {
                shape,
                side,
                end_curve,
                deviation: 0.0,
            })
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

/// The corner of `track` moved by the draft to the end: its side edge ([`rail_curve`]) and its point at the end,
/// `smooth` where its edges join tangentially.
///
/// # Errors
/// [`SweepError::DraftCollapses`] with the edge `incoming` before the corner where the two moved edges stop crossing
/// before the end: their two crossings come within the tolerance of each other, D within its square.
fn corner(track: &Track, smooth: bool, incoming: EdgeId, draft: &Draft) -> Result<Corner, SweepError> {
    if let Some(bend) = &track.bend {
        // The two crossings lie 2·√D apart along `across`: within the tolerance they are one, and the corner is lost.
        match classify(bend.smallest(draft.height), draft.tol * draft.tol) {
            Comparison::Greater => {}
            Comparison::Within | Comparison::Less => return Err(SweepError::DraftCollapses(incoming)),
        }
    }
    let (curve, range) = rail_curve(track, draft.height, draft.tol);
    Ok(Corner {
        curve,
        range,
        top: track.point(draft.height),
        smooth,
    })
}

/// The corner at the vertex at `origin` of a loop that closes in `apex` ([`LoopEnd::Apex`]): its side edge the line
/// from the vertex to the apex, along which the corner of two lines moves.
fn apex_corner(origin: Vec3, apex: Vec3, smooth: bool) -> Corner {
    let chord = apex - origin;
    let length = chord.length();
    Corner {
        curve: Curve::Line(Line::new(origin, chord * (1.0 / length))),
        range: (0.0, length),
        top: apex,
        smooth,
    }
}

/// Where the loop `steps` of the profile ends, by the rule of the module, from the moved edges and the tracks of its
/// corners:
///
/// | Loop | End |
/// |---|---|
/// | a circle alone shrunk to its centre by the end | [`LoopEnd::Apex`] at its centre, at the height r / \|ρ′\| |
/// | lines only, the first edge of which vanishes by the end where the corners all meet in a point | [`LoopEnd::Apex`] there |
/// | lines only, the first edge of which vanishes by the end elsewhere (a ridge remains, an edge vanishes alone) | [`SweepError::DraftCollapses`] with that edge |
/// | an arc shrunk to its centre | [`SweepError::DraftCollapses`] with the arc |
/// | otherwise | [`LoopEnd::Open`]; [`end_range`] decides whether its moved edges keep a length |
///
/// The length of a line between two corners that move straight is linear in the height; the first to vanish sets the
/// height where the loop may close, its corners meeting within the tolerance of the profile.
///
/// # Errors
/// [`SweepError::DraftCollapses`] as the table says.
fn loop_end(
    world: &World,
    steps: &[Step],
    edges: &BTreeMap<EdgeId, DraftedEdge>,
    tracks: &BTreeMap<VertexId, (Track, bool)>,
    draft: &Draft,
) -> Result<LoopEnd, SweepError> {
    let (n, h) = (draft.direction, draft.height);
    if let [step] = steps
        && let Shape::Circle { centre, radius, rate } = edges[&step.edge].shape
        && world.edge(step.edge).start().is_none()
    {
        return Ok(match edges[&step.edge].end_curve {
            Some(_) => LoopEnd::Open,
            None => LoopEnd::Apex {
                point: centre + n * (radius / -rate),
            },
        });
    }
    if let Some(arc) = steps.iter().find(|step| edges[&step.edge].end_curve.is_none()) {
        return Err(SweepError::DraftCollapses(arc.edge));
    }
    let lines = steps
        .iter()
        .all(|step| matches!(edges[&step.edge].shape, Shape::Line { .. }));
    if !lines {
        return Ok(LoopEnd::Open);
    }
    // Per edge the height where its moved length L₀ + s·m (along the edge) reaches 0, where it shrinks.
    let minimum = MIN_FEATURE_FACTOR * draft.tol;
    let mut first: Option<(EdgeId, f64)> = None;
    for step in steps {
        let edge = world.edge(step.edge);
        let (Some(a), Some(b)) = (edge.start(), edge.end()) else {
            return Ok(LoopEnd::Open);
        };
        let Shape::Line { direction, .. } = edges[&step.edge].shape else {
            unreachable!("the loop holds lines only");
        };
        let (ta, tb) = (&tracks[&a.id()].0, &tracks[&b.id()].0);
        let length = |s: f64| (tb.point(s) - ta.point(s)).dot(direction);
        match compare_with_tolerance(length(h), minimum, draft.tol) {
            Comparison::Greater => continue,
            Comparison::Within | Comparison::Less => {}
        }
        let (start, slope) = (length(0.0), (tb.along - ta.along).dot(direction));
        // An edge of the profile keeps the minimum size; one that is that short at the end shrinks.
        let shrinks = compare_exact(
            slope,
            0.0,
            "the rate of a length that ends below the minimum size, negative",
        ) == Ordering::Less;
        if !shrinks {
            continue;
        }
        let vanishes = -start / slope;
        let earlier = first.is_none_or(|(_, height)| {
            compare_exact(
                vanishes,
                height,
                "heights of one construction, the smallest of which comes first",
            ) == Ordering::Less
        });
        if earlier {
            first = Some((step.edge, vanishes));
        }
    }
    let Some((edge, height)) = first else {
        return Ok(LoopEnd::Open);
    };
    let points: Vec<Vec3> = steps
        .iter()
        .filter_map(|step| world.edge(step.edge).start())
        .map(|v| tracks[&v.id()].0.point(height))
        .collect();
    let point = points.iter().fold(Vec3::ZERO, |sum, &p| sum + p) * (1.0 / points.len() as f64);
    if points.iter().all(|p| p.coincides(point, draft.tol)) {
        Ok(LoopEnd::Apex { point })
    } else {
        Err(SweepError::DraftCollapses(edge))
    }
}

/// Where the corner at `v` runs (see [`Track`] and the rule of the module):
///
/// | Corner | along | bend |
/// |---|---|---|
/// | tangential (`smooth`) | n + k·N, N the outward normal there | none |
/// | two lines with outward normals Nₐ, N_b | n + k·(Nₐ + N_b)/(1 + Nₐ·N_b), where both moved lines meet | none |
/// | a line (unit direction d, outward N) and a circle (centre c, radius r growing by ρ′) | n + k·N | across d, D(s) = β² + λ·s with β = d·(c − v), λ = 2·(k·N·(c − v) + ρ′·r), the sign against β |
/// | two circles (centres cₐ, c_b, radii rₐ, r_b growing by ρ′ₐ, ρ′_b) | n + a₁·û, û from cₐ to c_b | across ŵ = N × û, D(s) = ρₐ(s)² − a(s)², a(s) = a₀ + a₁·s the distance of the crossings from cₐ along û, the sign that of v − cₐ along ŵ |
///
/// with n the direction of travel, N the normal of the profile and k the taper. A line and a circle cross where the
/// point at τ along the moved line lies on the moved circle: τ² − 2βτ − λs = 0, its root τ = β + sign·√D through τ = 0
/// at the start. Two circles cross at a(s) along û and ±√D across, and ρₐ² − ρ_b² is linear in s (both radii change at
/// the rate of the taper), so a(s) is too. The sign of β, and of v − cₐ along ŵ, is that of a quantity a sharp corner
/// keeps away from 0: it is 0 only where the line or the second circle is tangent to the circle at v.
///
/// A sharp corner beside an ellipse or a spline has no track of a closed form: the moved edges meet where the swept
/// ruling meets the surface of the neighbour.
///
/// # Errors
/// [`SweepError::DraftCollapses`] with the incoming edge for two lines that turn back on each other, whose moved lines
/// do not meet; [`SweepError::Unsupported`] with the ellipse or the spline at a sharp corner beside one.
fn corner_track(
    world: &World,
    v: VertexId,
    (incoming, outgoing): (Step, Step),
    edges: &BTreeMap<EdgeId, DraftedEdge>,
    draft: &Draft,
    smooth: bool,
) -> Result<Track, SweepError> {
    let origin = world.vertex(v).point();
    let (n, k) = (draft.direction, draft.taper);
    let straight = |along: Vec3| Track {
        origin,
        along,
        bend: None,
    };
    if smooth {
        let normal = outward(
            world,
            incoming.edge,
            incoming.direction,
            incoming.range(world).1,
            draft.normal,
        );
        return Ok(straight(n + normal * k));
    }
    let sign = |c: Vec3, along: Vec3| {
        let side = compare_exact(
            c.dot(along),
            0.0,
            "the side of a sharp corner a centre lies on, which only a tangential join puts on the line",
        );
        if side == Ordering::Greater { 1.0 } else { -1.0 }
    };
    match (edges[&incoming.edge].shape, edges[&outgoing.edge].shape) {
        (Shape::Swept, _) => Err(SweepError::Unsupported(incoming.edge, 0)),
        (_, Shape::Swept) => Err(SweepError::Unsupported(outgoing.edge, 0)),
        (Shape::Line { outward: a, .. }, Shape::Line { outward: b, .. }) => {
            let opening = 1.0 + a.dot(b);
            // The normals of two lines that turn back on each other are opposite: their moved lines never meet.
            match classify(opening, ANGULAR_RESOLUTION) {
                Comparison::Greater => Ok(straight(n + (a + b) * (k / opening))),
                Comparison::Within | Comparison::Less => Err(SweepError::DraftCollapses(incoming.edge)),
            }
        }
        (Shape::Line { direction, outward }, Shape::Circle { centre, radius, rate })
        | (Shape::Circle { centre, radius, rate }, Shape::Line { direction, outward }) => {
            let c = centre - origin;
            let beta = direction.dot(c);
            let lambda = 2.0 * (k * outward.dot(c) + rate * radius);
            Ok(Track {
                origin,
                along: n + outward * k,
                bend: Some(Bend {
                    across: direction,
                    quadratic: [0.0, lambda, beta * beta],
                    sign: -sign(c, direction),
                }),
            })
        }
        (
            Shape::Circle {
                centre: ca,
                radius: ra,
                rate: pa,
            },
            Shape::Circle {
                centre: cb,
                radius: rb,
                rate: pb,
            },
        ) => {
            let between = cb - ca;
            let distance = between.length();
            assert!(
                classify(distance, draft.tol) == Comparison::Greater,
                "two circles that meet at a corner that is not tangential have different centres"
            );
            let u = between * (1.0 / distance);
            let w = draft.normal.cross(u);
            let a0 = (distance * distance + ra * ra - rb * rb) / (2.0 * distance);
            let a1 = (pa * ra - pb * rb) / distance;
            Ok(Track {
                origin,
                along: n + u * a1,
                bend: Some(Bend {
                    across: w,
                    quadratic: [pa * pa - a1 * a1, 2.0 * (pa * ra - a0 * a1), ra * ra - a0 * a0],
                    sign: sign(origin - ca, w),
                }),
            })
        }
    }
}

/// The side edge of `track` over the height `h`: a line from the vertex to the corner at the end where the corner moves
/// straight or its bend stays within `tol` of the chord at half the height (the special case of a conic that is flat
/// within the tolerance), over its length; otherwise the conic as one rational quadratic piece over [0, 1].
///
/// The conic is built in the plane of the track with the coordinates (ξ, η) of origin + ξ·along + η·across, an affine
/// map that keeps conics, tangents and barycentric coordinates: the ends (0, 0) and (h, η(h)), their tangents of slope
/// η′ meeting at the middle control point, and the weight w = b₁ / (2·√(b₀·b₂)) from the barycentric coordinates of
/// the point at h/2 in the triangle of the control points, the one weight a conic through it has.
///
/// # Cost
/// O(1): three points of the track and a 2 × 2 solve.
fn rail_curve(track: &Track, h: f64, tol: f64) -> (Curve, (f64, f64)) {
    let (start, end) = (track.point(0.0), track.point(h));
    let chord = end - start;
    let length = chord.length();
    let line = || {
        let direction = chord * (1.0 / length);
        (Curve::Line(Line::new(start, direction)), (0.0, length))
    };
    let Some(bend) = track.bend else {
        return line();
    };
    let middle = track.point(0.5 * h);
    let sagitta = (middle - start).cross(chord).length() / length;
    match classify(sagitta, tol) {
        Comparison::Less | Comparison::Within => return line(),
        Comparison::Greater => {}
    }
    let (rise, s0, s2) = (bend.moved(h), bend.slope(0.0), bend.slope(h));
    // The tangents η = s₀·ξ at the start and η = rise + s₂·(ξ − h) at the end meet at the middle control point.
    let xi = (rise - s2 * h) / (s0 - s2);
    let control = Vec2::new(xi, s0 * xi);
    let far = Vec2::new(h, rise);
    let through = Vec2::new(0.5 * h, bend.moved(0.5 * h));
    // through = b₁·control + b₂·far (the start is the origin), b₀ = 1 − b₁ − b₂.
    let det = control.x * far.y - control.y * far.x;
    let b1 = (through.x * far.y - through.y * far.x) / det;
    let b2 = (control.x * through.y - control.y * through.x) / det;
    let b0 = 1.0 - b1 - b2;
    let weight = b1 / (2.0 * sqrt(b0 * b2));
    let place = |p: Vec2| track.origin + track.along * p.x + bend.across * p.y;
    let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("a Bézier piece"));
    let conic = NurbsCurve::new(knots, vec![start, place(control), end], vec![1.0, weight, 1.0])
        .expect("three control points with positive weights of a conic arc inside the triangle of its tangents");
    (Curve::Nurbs(Arc::new(conic)), (0.0, 1.0))
}

/// The curve of the side edge of `corner` in the parameter plane of the side face `side`, whose edge has the parameter
/// `at_vertex` at the vertex, with the deviation of the curve: exact on a plane
/// ([`GeometricAlgorithmsCurve::on_plane`]), fitted on a cone from the parameters of its points unrolled next to the
/// vertex ([`Surface::fit_pcurve`]), and on a swept ruling, beside which every corner is tangential, the ruling at the
/// vertex: the parameter line through the points of the rims there, exact.
///
/// # Errors
/// [`pm_numerics::SolveError`] where the fit does not converge.
fn rail_pcurve(corner: &Corner, side: &DraftedSide, at_vertex: f64) -> Result<(PCurve, f64), pm_numerics::SolveError> {
    let (r0, r1) = corner.range;
    match &side.surface {
        Surface::Plane(plane) => Ok(corner.curve.on_plane(plane, r0, r1)),
        Surface::Cone(cone) => {
            let near = side.start.eval(at_vertex);
            side.surface
                .fit_pcurve(vec![r0, r1], None, |t| Ok(cone.uv_of(corner.curve.eval(t), near)))
        }
        Surface::Sweep(_) => {
            let (from, to) = (side.start.eval(at_vertex), side.end.eval(at_vertex));
            let rate = (to - from) * (1.0 / (r1 - r0));
            Ok((PCurve::Line2(Line2::new(from - rate * r0, rate)), 0.0))
        }
        other => panic!("a drafted side face lies on a plane, a cone or a swept ruling, not on {other:?}"),
    }
}

/// The range of the moved copy of the edge `e` at the end, between the corners at its vertices: a line from the
/// projection of the one corner to that of the other, an arc between their angles unrolled next to those of the edge;
/// the range of the edge for a ring and for an ellipse or a spline, whose corners are tangential and whose moved copy,
/// a parameter line of its swept ruling, keeps the parameter of the edge.
///
/// # Errors
/// [`SweepError::DraftCollapses`] where the moved copy is no longer than the minimum size, or runs backwards; for an
/// ellipse or a spline also where its length does not converge, which proves no length.
fn end_range(
    world: &World,
    e: EdgeId,
    drafted: &DraftedEdge,
    corners: &BTreeMap<VertexId, Corner>,
    draft: &Draft,
) -> Result<(f64, f64), SweepError> {
    let edge = world.edge(e);
    let curve = drafted
        .end_curve
        .as_ref()
        .expect("an edge of a loop that stays open has a moved copy at the end");
    if let Shape::Swept = drafted.shape {
        let length = curve
            .length(edge.t0(), edge.t1())
            .map_err(|_| SweepError::DraftCollapses(e))?;
        return match compare_with_tolerance(length, MIN_FEATURE_FACTOR * draft.tol, draft.tol) {
            Comparison::Greater => Ok((edge.t0(), edge.t1())),
            Comparison::Within | Comparison::Less => Err(SweepError::DraftCollapses(e)),
        };
    }
    let (Some(start), Some(end)) = (edge.start(), edge.end()) else {
        return Ok((edge.t0(), edge.t1()));
    };
    let (from, to) = (corners[&start.id()].top, corners[&end.id()].top);
    let (t0, t1, length) = match curve {
        Curve::Line(line) => {
            let at = |p: Vec3| (p - line.origin()).dot(line.direction());
            let (t0, t1) = (at(from), at(to));
            (t0, t1, t1 - t0)
        }
        Curve::Circle(circle) => {
            let frame = circle.frame();
            let angle = |p: Vec3| {
                let local = frame.local(p);
                atan2(local.y, local.x)
            };
            let (t0, t1) = (unroll(angle(from), edge.t0(), TAU), unroll(angle(to), edge.t1(), TAU));
            (t0, t1, (t1 - t0) * circle.radius())
        }
        other => panic!("the moved copy of an edge is a line or a circle, not {other:?}"),
    };
    match compare_with_tolerance(length, MIN_FEATURE_FACTOR * draft.tol, draft.tol) {
        Comparison::Greater => Ok((t0, t1)),
        Comparison::Within | Comparison::Less => Err(SweepError::DraftCollapses(e)),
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
    corners: &BTreeMap<VertexId, Corner>,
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
    let corners_met = p.vertices.iter().filter_map(|v| {
        let (incoming, outgoing) = p.joins[v].through().expect("a vertex inside a closed loop");
        Some(SpanJoint {
            first: index(incoming.edge)?,
            second: index(outgoing.edge)?,
            point: corners[v].top,
            tol: draft.tol,
        })
    });
    let joints: Vec<SpanJoint> = rings.chain(corners_met).collect();
    if let Some((i, j)) = first_meeting(&spans, &joints, &|_, _, _| true) {
        return Err(SweepError::DraftCrosses(open[i], open[j]));
    }
    // The moved copies of the loops that stay open, each in the direction of travel of its loop.
    let moved: Vec<(EdgeId, Vec<PlanarPiece<'_>>)> = p
        .contours
        .iter()
        .filter(|steps| ends.contains_key(&steps[0].edge))
        .map(|steps| {
            let pieces = steps.iter().map(|step| {
                let span = &spans[index(step.edge).expect("the edges of a loop stay open together")];
                PlanarPiece {
                    curve: span.curve,
                    t0: span.t0,
                    t1: span.t1,
                    reversed: step.direction == Direction::Against,
                }
            });
            (steps[0].edge, pieces.collect())
        })
        .collect();
    if moved.len() < 2 {
        return Ok(());
    }
    let tops: Vec<Vec3> = corners.values().map(|c| c.top).collect();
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
