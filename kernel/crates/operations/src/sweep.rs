//! The sweep of a planar profile along a path, built as a product of the profile with the path. The path is a chain of
//! motions of the profile, each a translation or a turn about an axis: an extrusion is one translation, a revolution
//! one turn, a sweep along a chain of lines and arcs one motion per piece.
//!
//! | Profile | × vertex (joint) of the path | × segment of the path |
//! |---|---|---|
//! | vertex | vertex (a copy of it) | edge (side edge: a line, or a circle about the axis of a turn) |
//! | edge | edge (a copy of it) | face (side face) |
//! | face | face (a cap at the start and the end of an open path) | the volume, no object of its own |
//!
//! **Degenerate cells.** An object of the profile on the axis of a turn does not move: a vertex there gives no side
//! edge, and its copies at both ends of the turn are one vertex; an edge there gives no side face, and its copies are
//! one edge. A full turn has no joints at all: no caps and no copies, the side edges are ring edges, and a vertex or
//! an edge on the axis gives nothing.
//!
//! **Cost:** O(objects of the profile × segments of the path): per vertex and joint a vertex, per edge and joint an
//! edge, per vertex and segment a side edge, per edge and segment a side face with a surface.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

use pm_errors::{Bug, BugKind};
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Extruded, Revolved};
use pm_geometry::{Circle, Curve, CurveEval, Frame, Line, PCurve, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    Comparison, DisjointSets, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Transform, Vec2, Vec3, classify, compare_exact,
    compare_with_tolerance, larger_exact, largest_tolerance, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, FaceId, Facing, LaneId, LaneSpec, LoopSpec, ShellId, VertexId, World,
};
use pm_trace::{Module, Span, Trace};

use crate::align::aligned;
use crate::unnamed;

/// An end of the path of a sweep.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum SweepEnd {
    /// The start of the path; for an extrusion the profile in its place.
    Start,
    /// The end of the path; for an extrusion the profile moved by the vector.
    End,
}

/// What an object of the result arises from: an object of the profile times an object of the path. The IDs are those
/// of the profile, which lies in the same world as the result; segments and joints are numbered along the path from
/// 0, joint k at the start of segment k (an open path of n segments has the joints 0 to n, a closed one 0 to n − 1).
///
/// Deviation: the cells of edges and vertices carry the segment or the joint of the path instead of only the two ends,
/// because a path of several segments has side faces per segment and copies at every joint between them.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum SweepCell {
    /// Edge × segment of the path: a side face.
    Side(EdgeId, u32),
    /// Face × end of the path: a cap.
    Cap(FaceId, SweepEnd),
    /// Vertex × segment of the path: a side edge.
    Rail(VertexId, u32),
    /// Edge × joint of the path: a copy of the edge; for copies that are one edge (an edge on the axis of a turn) the
    /// first of their joints.
    EdgeCopy(EdgeId, u32),
    /// Vertex × joint of the path: a copy of the vertex; for copies that are one vertex the first of their joints.
    VertexCopy(VertexId, u32),
}

/// Why a sweep fails. A profile that is not a planar sheet and a face the callback leaves unnamed are violated
/// preconditions, bugs of the caller, not failures.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SweepError {
    /// A segment of the path moves the profile less than the minimum size: the height of a translation over the
    /// plane of the profile, or the arc the point of the profile farthest from the axis describes in a turn. The
    /// measured height or arc length, with the sign of the side for a translation.
    TooShort(f64),
    /// The axis of the turn of this segment does not lie in the plane of the profile there: the profile would sweep
    /// a surface of revolution of no analytic type, or not move out of its plane.
    AxisNotInPlane(u32),
    /// The profile lies on both sides of the axis of the turn of this segment: the result would intersect itself.
    CrossesAxis(u32),
    /// The surface this edge of the profile sweeps in the turn of this segment has no type of the geometry yet (e.g.
    /// the revolution of an ellipse).
    Unsupported(EdgeId, u32),
    /// The curve of this segment of the path is neither a line nor a circle: it is no motion of the profile.
    UnsupportedPath(u32),
    /// The path has a corner at this joint: the segments before and after it do not join tangentially.
    PathCorner(u32),
    /// This segment sweeps the profile to the other side than the segments before it: the result would fold back on
    /// itself.
    Reverses(u32),
}

/// A piece of the path of a sweep: a range of a line or a circle, run in a direction.
///
/// Invariant: t0 < t1. Established by the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct PathSegment {
    /// The curve: a line moves the profile along it, a circle turns it about its axis.
    pub curve: Curve,
    /// Start of the range of the curve.
    pub t0: f64,
    /// End of the range of the curve.
    pub t1: f64,
    /// `Along`: the path runs through the curve from t0 to t1; `Against`: the other way.
    pub direction: Direction,
}

/// The path of a sweep: segments in the direction of travel, each beginning where the one before ends.
///
/// Invariant: at least one segment; consecutive segments meet within the linear resolution, and for a closed path
/// the last ends where the first begins; a closed path of one segment is a full circle. Established by the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct SweepPath {
    /// The segments in the direction of travel.
    pub segments: Vec<PathSegment>,
    /// The path returns to its start: no caps.
    pub closed: bool,
}

/// A piece of a [`SweepPath`], see [`SweepPath::pieces`].
#[derive(Clone, Debug, PartialEq)]
pub struct SweepPiece {
    /// The rigid motion that carries what lies at the start of the whole path to the start of the piece.
    pub place: Transform,
    /// The piece, open.
    pub path: SweepPath,
    /// Per segment of the piece the segment of the whole path it comes from.
    pub segments: Vec<usize>,
}

impl PathSegment {
    /// The first half of the segment in its direction of travel, or the second.
    fn half(&self, first: bool) -> PathSegment {
        let middle = (self.t0 + self.t1) / 2.0;
        let (t0, t1) = if first == (self.direction == Direction::Along) {
            (self.t0, middle)
        } else {
            (middle, self.t1)
        };
        PathSegment {
            curve: self.curve.clone(),
            t0,
            t1,
            direction: self.direction,
        }
    }

    /// The parameter of the middle of the segment.
    fn middle(&self) -> f64 {
        (self.t0 + self.t1) / 2.0
    }
}

impl SweepPath {
    /// The path cut at the middle of every segment: each piece holds one joint and two half segments (an end of an
    /// open path gets a half segment of its own), so that it does not run through itself unless two neighbouring
    /// segments alone do, and two pieces meet in a plane across a segment, on the same side surfaces. The pieces of a
    /// closed path wrap around its last joint.
    ///
    /// Decision: at the middles, not at the joints. Pieces cut at a joint meet on surfaces that are tangent along the
    /// whole section there, an intersection without a closed form; cut at a middle they lie on one surface.
    ///
    /// # Preconditions
    /// Every segment up to the end is a line or a circle.
    ///
    /// # Errors
    /// [`SweepError::UnsupportedPath`] for a segment that is neither.
    ///
    /// # Cost
    /// O(segments²): the place of every piece.
    pub fn pieces(&self) -> Result<Vec<SweepPiece>, SweepError> {
        let n = self.segments.len();
        let piece = |from: usize, to: usize, place: Transform| SweepPiece {
            place,
            path: SweepPath {
                segments: vec![self.segments[from].half(false), self.segments[to].half(true)],
                closed: false,
            },
            segments: vec![from, to],
        };
        let mut pieces = Vec::with_capacity(n + 1);
        if !self.closed {
            pieces.push(SweepPiece {
                place: Transform::IDENTITY,
                path: SweepPath {
                    segments: vec![self.segments[0].half(true)],
                    closed: false,
                },
                segments: vec![0],
            });
        }
        for k in 1..n {
            pieces.push(piece(k - 1, k, self.place_at(k - 1, self.segments[k - 1].middle())?));
        }
        if self.closed {
            pieces.push(piece(n - 1, 0, self.place_at(n - 1, self.segments[n - 1].middle())?));
        } else {
            pieces.push(SweepPiece {
                place: self.place_at(n - 1, self.segments[n - 1].middle())?,
                path: SweepPath {
                    segments: vec![self.segments[n - 1].half(false)],
                    closed: false,
                },
                segments: vec![n - 1],
            });
        }
        Ok(pieces)
    }

    /// The rigid motion that carries what lies at the start of the path to the point at the parameter `t` of the
    /// segment `segment`, along the path: whoever has a profile there and wants it swept along the whole path moves
    /// it back to the start by the inverse.
    ///
    /// # Preconditions
    /// `segment` is below the number of segments, `t` lies in its range.
    ///
    /// # Errors
    /// [`SweepError::UnsupportedPath`] for a segment up to `segment` that is neither a line nor a circle.
    ///
    /// # Cost
    /// O(segments), no allocation.
    pub fn place_at(&self, segment: usize, t: f64) -> Result<Transform, SweepError> {
        let motion = |k: usize, s: &PathSegment| {
            let index = u32::try_from(k).expect("a path has fewer than 2³² segments");
            Motion::of(s).ok_or(SweepError::UnsupportedPath(index))
        };
        let mut place = Transform::IDENTITY;
        for (k, s) in self.segments[..segment].iter().enumerate() {
            place = place.then(&motion(k, s)?.transform());
        }
        let last = &self.segments[segment];
        let (t0, t1) = match last.direction {
            Direction::Along => (last.t0, t),
            Direction::Against => (t, last.t1),
        };
        let part = PathSegment {
            curve: last.curve.clone(),
            t0,
            t1,
            direction: last.direction,
        };
        Ok(place.then(&motion(segment, &part)?.transform()))
    }
}

/// One segment of the path as the motion of the profile.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Motion {
    /// Moved by the vector.
    Translation(Vec3),
    /// Turned about the axis by the angle in (0, 2π] (counterclockwise looking against the direction of the axis).
    Turn(Line, f64),
}

impl Motion {
    /// The motion of the segment `s`, none for a curve that is neither a line nor a circle.
    fn of(s: &PathSegment) -> Option<Motion> {
        match &s.curve {
            Curve::Line(_) => {
                let (from, to) = s.direction.ordered(s.curve.eval(s.t0), s.curve.eval(s.t1));
                Some(Motion::Translation(to - from))
            }
            Curve::Circle(circle) => {
                let z = circle.frame().z();
                let direction = match s.direction {
                    Direction::Along => z,
                    Direction::Against => -z,
                };
                Some(Motion::Turn(Line::new(circle.frame().origin(), direction), s.t1 - s.t0))
            }
            Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Intersection(_) | Curve::Surface(_) => None,
        }
    }

    /// The rigid motion that maps the profile at the start of the segment onto the profile at its end.
    fn transform(&self) -> Transform {
        match *self {
            Motion::Translation(v) => Transform::from_translation(v),
            Motion::Turn(axis, angle) => Transform::from_rotation_about(axis.origin(), axis.direction(), angle),
        }
    }

    /// The length of the side edges in their parameter: the length of the vector, or the angle of the turn.
    fn rail_length(&self) -> f64 {
        match *self {
            Motion::Translation(v) => v.length(),
            Motion::Turn(_, angle) => angle,
        }
    }
}

/// The profile of a sweep, gathered over the loops of its face.
struct Profile {
    face: FaceId,
    facing: Facing,
    plane: Surface,
    /// The normal of the face (out of the material of the sheet), where the material of a sweep goes for `up`.
    normal: Vec3,
    /// A point of the plane.
    origin: Vec3,
    /// The diagonal of the box of the face: the length over which the angle of an axis to the plane counts.
    size: f64,
    /// The lanes, loop by loop.
    loops: Vec<Vec<LaneId>>,
    /// The edges in the order they first occur.
    edges: Vec<EdgeId>,
    /// The vertices in the order they first occur at the edges.
    vertices: Vec<VertexId>,
    /// Per vertex the lane that ends there and the lane that starts there, in the loop of their first occurrence.
    joins: BTreeMap<VertexId, (LaneId, LaneId)>,
}

/// The profile of `body` if it is a sheet of one face on a plane.
fn profile(world: &World, body: BodyId) -> Option<Profile> {
    let b = world.body(body);
    if b.kind() != BodyKind::Sheet {
        return None;
    }
    let mut faces = b.faces();
    let face = faces.next()?;
    if faces.next().is_some() || !matches!(face.surface(), Surface::Plane(_)) {
        return None;
    }
    let (edges, vertices) = world.edges_and_vertices(&[face.id()]);
    let mut loops = Vec::new();
    let mut joins = BTreeMap::new();
    for lp in face.loops() {
        let lanes: Vec<LaneId> = lp.lanes().map(|l| l.id()).collect();
        for lane in lp.lanes() {
            if let Some(v) = lane.end_vertex() {
                joins.entry(v.id()).or_insert((lane.id(), lane.next().id()));
            }
        }
        loops.push(lanes);
    }
    let Surface::Plane(plane) = face.surface() else {
        unreachable!("the surface of the face was matched as a plane");
    };
    let space = face.space_box();
    Some(Profile {
        face: face.id(),
        facing: face.facing(),
        plane: face.surface().clone(),
        normal: face.normal(Vec2::ZERO),
        origin: plane.frame().origin(),
        size: (space.max - space.min).length(),
        loops,
        edges,
        vertices,
        joins,
    })
}

/// The largest tolerance of the profile, at least the linear resolution: the tolerance of the decisions about it.
fn tolerance(world: &World, p: &Profile) -> f64 {
    let edges = p.edges.iter().map(|&e| world.edge(e).tolerance());
    let vertices = p.vertices.iter().map(|&v| world.vertex(v).tolerance());
    largest_tolerance(edges.chain(vertices))
}

/// True if the two edges of the profile at the vertex join tangentially: the angle between the tangents of the lane
/// that ends there and the lane that starts there, times the length of the shorter edge, at most the tolerance of the
/// vertex.
fn is_smooth(world: &World, vertex: VertexId, (incoming, outgoing): (LaneId, LaneId)) -> bool {
    let (a, b) = (world.lane(incoming), world.lane(outgoing));
    let ta = a.tangent(a.range().1);
    let tb = b.tangent(b.range().0);
    let angle = ta.angle(tb);
    let shorter = smaller_exact(
        a.edge().length(),
        b.edge().length(),
        "lengths of two edges, the shorter of which is the lever; a tie changes nothing",
    );
    match classify(angle * shorter, world.vertex(vertex).tolerance()) {
        // An angle is not negative; within the tolerance the edges join tangentially.
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// The surface an edge sweeps in one segment, with the curves of its rims and side edges in its parameter plane.
enum Swept {
    /// Along a translation.
    Extruded(Extruded),
    /// In a turn.
    Revolved(Revolved),
}

impl Swept {
    fn surface(&self) -> &Surface {
        match self {
            Swept::Extruded(e) => &e.surface,
            Swept::Revolved(r) => &r.surface,
        }
    }

    fn start(&self) -> &PCurve {
        match self {
            Swept::Extruded(e) => &e.start,
            Swept::Revolved(r) => &r.start,
        }
    }

    fn end(&self) -> &PCurve {
        match self {
            Swept::Extruded(e) => &e.end,
            Swept::Revolved(r) => &r.end,
        }
    }

    fn side(&self, t: f64) -> PCurve {
        match self {
            Swept::Extruded(e) => e.side(t),
            Swept::Revolved(r) => r.side(t),
        }
    }

    fn normal_reversed(&self) -> bool {
        match self {
            Swept::Extruded(e) => e.normal_reversed,
            Swept::Revolved(r) => r.normal_reversed,
        }
    }
}

/// Everything decided about the sweep before anything is created: the motions, where the profile lies at every
/// joint, which objects of the profile lie on the axis of a turn, and the surfaces of the side faces.
struct Plan {
    motions: Vec<Motion>,
    closed: bool,
    /// The profile at joint j is the profile moved by `places[j]`; `places[0]` is the identity. One more than the
    /// segments, also for a closed path, whose last place maps back onto the first.
    places: Vec<Transform>,
    /// The material goes to the side of the normal of the profile.
    up: bool,
    /// Per segment the vertices of the profile on the axis of its turn.
    vertices_on_axis: Vec<Vec<VertexId>>,
    /// Per segment the edges of the profile on the axis of its turn.
    edges_on_axis: Vec<Vec<EdgeId>>,
    /// Per segment and edge off its axis the swept surface.
    swept: Vec<BTreeMap<EdgeId, Swept>>,
}

impl Plan {
    /// The number of joints: one more than the segments for an open path, as many for a closed one, none for a full
    /// turn.
    fn joints(&self) -> usize {
        match (self.closed, self.motions.len()) {
            (false, n) => n + 1,
            (true, 1) => 0,
            (true, n) => n,
        }
    }

    /// The joint at the end of segment `k`.
    fn end_joint(&self, k: usize) -> usize {
        if self.closed {
            (k + 1) % self.motions.len()
        } else {
            k + 1
        }
    }

    /// True if the joint lies between two segments, not at an end of an open path.
    fn is_interior(&self, joint: usize) -> bool {
        self.closed || (joint > 0 && joint < self.motions.len())
    }

    /// The copies of objects that are one object, per joint the first joint of its class: joints across a segment on
    /// whose axis the object lies are joined.
    fn classes(&self, on_axis: impl Fn(usize) -> bool) -> Vec<usize> {
        let joints = self.joints();
        let mut sets = DisjointSets::new(joints);
        if joints > 0 {
            for k in 0..self.motions.len() {
                if on_axis(k) {
                    sets.union(k, self.end_joint(k));
                }
            }
        }
        (0..joints).map(|j| sets.find(j)).collect()
    }
}

/// The motions of a path: a line moves the profile from the start of its range to its end in the direction of
/// travel, a circle turns it about its axis (against the axis for `Against`) by the angle of its range.
///
/// # Errors
/// [`SweepError::UnsupportedPath`] for a curve that is neither; [`SweepError::PathCorner`] where two segments do not
/// join tangentially: the angle between their tangents at the joint times the length of the shorter one above the
/// linear resolution, the rule for directions the kernel decides with everywhere.
fn motions(path: &SweepPath) -> Result<Vec<Motion>, SweepError> {
    let mut motions = Vec::with_capacity(path.segments.len());
    for (k, s) in path.segments.iter().enumerate() {
        let index = u32::try_from(k).expect("a path has fewer than 2³² segments");
        motions.push(Motion::of(s).ok_or(SweepError::UnsupportedPath(index))?);
    }
    let n = path.segments.len();
    let joints = if path.closed { n } else { n - 1 };
    for k in 0..joints {
        let (a, b) = (&path.segments[k], &path.segments[(k + 1) % n]);
        let tangent = |s: &PathSegment, at_end: bool| {
            let t = if at_end == (s.direction == Direction::Along) {
                s.t1
            } else {
                s.t0
            };
            match s.direction {
                Direction::Along => s.curve.derivative(t),
                Direction::Against => -s.curve.derivative(t),
            }
        };
        let angle = tangent(a, true).angle(tangent(b, false));
        let length = |s: &PathSegment| s.curve.length(s.t0, s.t1).unwrap_or(f64::INFINITY);
        let shorter = smaller_exact(
            length(a),
            length(b),
            "lengths of two segments, the shorter of which is the lever; a tie changes nothing",
        );
        // An angle is not negative; within the resolution the segments join tangentially.
        let corner = match classify(angle * shorter, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => false,
            Comparison::Greater => true,
        };
        if corner {
            let joint = u32::try_from((k + 1) % n).expect("a path has fewer than 2³² segments");
            return Err(SweepError::PathCorner(joint));
        }
    }
    Ok(motions)
}

/// The lowest and the highest x of the profile `p`, moved by `place`, in `frame`, from the exact boxes of its curves.
fn extent_across(world: &World, p: &Profile, place: &Transform, frame: &Frame) -> (f64, f64) {
    let local = frame.to_world().inverse();
    let (mut lowest, mut highest) = (f64::INFINITY, f64::NEG_INFINITY);
    for &e in &p.edges {
        let edge = world.edge(e);
        let b = edge
            .curve()
            .transformed(place)
            .transformed(&local)
            .bounding_box(edge.t0(), edge.t1());
        lowest = smaller_exact(
            lowest,
            b.min.x,
            "bounds of exact boxes, the lowest of which bounds the profile; a tie changes nothing",
        );
        highest = larger_exact(
            highest,
            b.max.x,
            "bounds of exact boxes, the highest of which bounds the profile; a tie changes nothing",
        );
    }
    (lowest, highest)
}

/// True if a turn of the profile `p` about `axis` by `angle` leaves a gap between its ends below the minimum size:
/// the arc of the point of the profile farthest from the axis over the rest of the full turn does not surely reach
/// it (within the tolerance of the profile it fails as below it, as [`SweepError::TooShort`] does). Such a turn is a
/// full turn.
///
/// Decision: the gap is measured at the farthest point of the profile, the reverse of [`SweepError::TooShort`]. The
/// end faces then move by at most the minimum size, so the closed body is the same model within what the kernel can
/// tell apart anywhere; a turn whose gap is wider stays a turn with two end faces, even if they come closer than the
/// minimum size near the axis (with a gap of 1.75·10⁻⁴ mm at 100 mm from the axis, 8.4·10⁻⁵ mm at 48 mm), which a
/// wedge on an axis does at every angle. Rejected: the nearest point of the profile, where the end faces come
/// closest: it moves the geometry far from the axis by as many times the minimum size as the profile is farther out
/// than in, with no bound for a profile near the axis, and a profile that touches the axis would close at every
/// angle, because the gap there is 0.
fn closes_the_turn(world: &World, p: &Profile, axis: &Line, angle: f64) -> bool {
    let Some(frame) = Frame::new(axis.origin(), axis.direction(), axis.direction().cross(p.normal)) else {
        return false;
    };
    let (lowest, highest) = extent_across(world, p, &Transform::IDENTITY, &frame);
    let reach = larger_exact(
        highest,
        -lowest,
        "bounds of exact boxes about one axis, the larger of which is the reach; a tie changes nothing",
    );
    let tol = tolerance(world, p);
    match compare_with_tolerance(reach * (TAU - angle), MIN_FEATURE_FACTOR * tol, tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// Decides everything about the sweep of the profile `p` by `motions` before anything is created (see [`Plan`]).
///
/// Per segment, with N the normal of the profile there:
/// - A translation by v: its height v · N must reach the minimum size; up is height > 0.
/// - A turn about an axis: the axis must lie in the plane of the profile (its angle to the plane times the size of
///   the profile, and the distance of its origin from the plane, at most the tolerance of the profile). The profile
///   must lie on one side of the axis: its extent across the axis, from the exact boxes of its curves in the frame of
///   the axis, may reach over it by the tolerance at most. The arc of its farthest point must reach the minimum size.
///   up is (axis × x) · N > 0 with x the direction from the axis to the profile. A vertex within its tolerance of the
///   axis lies on it, and so does a line between two such vertices.
/// - Every segment must sweep to the same side as the first.
fn plan(world: &World, p: &Profile, motions: Vec<Motion>, closed: bool) -> Result<Plan, SweepError> {
    let tol = tolerance(world, p);
    let minimum = MIN_FEATURE_FACTOR * tol;
    let mut places = vec![Transform::IDENTITY];
    for m in &motions {
        let last = *places.last().expect("the first place is the identity");
        places.push(last.then(&m.transform()));
    }
    let mut up = None;
    let mut vertices_on_axis = Vec::with_capacity(motions.len());
    let mut edges_on_axis = Vec::with_capacity(motions.len());
    let mut swept = Vec::with_capacity(motions.len());
    for (k, motion) in motions.iter().enumerate() {
        let index = u32::try_from(k).expect("a path has fewer than 2³² segments");
        let place = &places[k];
        let normal = place.apply_vector(p.normal);
        let mut on_axis_v = Vec::new();
        let mut on_axis_e = Vec::new();
        let mut surfaces = BTreeMap::new();
        let segment_up = match *motion {
            Motion::Translation(v) => {
                let height = v.dot(normal);
                // A height within the tolerance of the minimum size does not surely reach it, and fails as below it.
                match compare_with_tolerance(height.abs(), minimum, tol) {
                    Comparison::Less | Comparison::Within => return Err(SweepError::TooShort(height)),
                    Comparison::Greater => {}
                }
                for &e in &p.edges {
                    let edge = world.edge(e);
                    let curve = edge.curve().transformed(place);
                    surfaces.insert(e, Swept::Extruded(curve.extrude(v, edge.tolerance())));
                }
                compare_exact(height, 0.0, "a height beyond the minimum size, which is not zero") == Ordering::Greater
            }
            Motion::Turn(axis, angle) => {
                let a = axis.direction();
                let origin = place.apply_point(p.origin);
                let tilt = a.dot(normal).abs() * p.size;
                let offset = (axis.origin() - origin).dot(normal).abs();
                // Within the tolerance of the profile, the axis lies in its plane.
                let off = |deviation: f64| match classify(deviation, tol) {
                    Comparison::Less | Comparison::Within => false,
                    Comparison::Greater => true,
                };
                if off(tilt) || off(offset) {
                    return Err(SweepError::AxisNotInPlane(index));
                }
                let across = normal.cross(a);
                let frame = Frame::new(axis.origin(), a, across).expect("the axis lies in the plane of the profile");
                let (lowest, highest) = extent_across(world, p, place, &frame);
                // Within the tolerance of the profile, an extent across the axis reaches up to it, not over it.
                let (over, under) = (classify(highest, tol), classify(lowest, tol));
                if over == Comparison::Greater && under == Comparison::Less {
                    return Err(SweepError::CrossesAxis(index));
                }
                let (side, reach) = match over {
                    Comparison::Greater => (frame.x(), highest),
                    // Not above the axis by more than the tolerance: the profile lies below it, or on it, where the
                    // reach below fails as too short.
                    Comparison::Less | Comparison::Within => (-frame.x(), -lowest),
                };
                // An arc within the tolerance of the minimum size does not surely reach it, and fails as below it.
                match compare_with_tolerance(reach * angle, minimum, tol) {
                    Comparison::Less | Comparison::Within => return Err(SweepError::TooShort(reach * angle)),
                    Comparison::Greater => {}
                }
                let distance = |q: Vec3| (q - axis.origin()).perpendicular_to(a).length();
                for &v in &p.vertices {
                    let vertex = world.vertex(v);
                    match classify(distance(place.apply_point(vertex.point())), vertex.tolerance()) {
                        // Within its tolerance of the axis, the vertex lies on it. A distance is not negative.
                        Comparison::Less | Comparison::Within => on_axis_v.push(v),
                        Comparison::Greater => {}
                    }
                }
                for &e in &p.edges {
                    let edge = world.edge(e);
                    let on_axis =
                        matches!(edge.curve(), Curve::Line(_)) && edge.vertices().all(|v| on_axis_v.contains(&v.id()));
                    if on_axis {
                        on_axis_e.push(e);
                        continue;
                    }
                    let curve = edge.curve().transformed(place);
                    let Some(r) = curve.revolve(edge.t0(), edge.t1(), &axis, angle, edge.tolerance()) else {
                        return Err(SweepError::Unsupported(e, index));
                    };
                    surfaces.insert(e, Swept::Revolved(r));
                }
                compare_exact(
                    a.cross(side).dot(normal),
                    0.0,
                    "(axis × side) · N of three directions of one frame, ±1: far from zero",
                ) == Ordering::Greater
            }
        };
        match up {
            None => up = Some(segment_up),
            Some(first) if first != segment_up => return Err(SweepError::Reverses(index)),
            Some(_) => {}
        }
        vertices_on_axis.push(on_axis_v);
        edges_on_axis.push(on_axis_e);
        swept.push(surfaces);
    }
    Ok(Plan {
        motions,
        closed,
        places,
        up: up.expect("a path has at least one segment"),
        vertices_on_axis,
        edges_on_axis,
        swept,
    })
}

/// The part of the sweep built so far, for the caps and the side faces: the plan and the maps from the profile to
/// the copies and side edges.
struct Sweep {
    shell: ShellId,
    plan: Plan,
    /// Per edge and joint its copy.
    edge_copy: BTreeMap<(EdgeId, usize), EdgeId>,
    /// Per vertex and segment its side edge; none for a vertex on the axis of the turn.
    rail: BTreeMap<(VertexId, usize), EdgeId>,
}

/// See [`crate::OperationsWorld::extrude`].
pub(crate) fn extrude(
    world: &mut World,
    profile_body: BodyId,
    vector: Vec3,
    body: Name,
    name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, SweepError> {
    Trace::span(Span::Extrude, Module::Operations, || {
        product(
            world,
            profile_body,
            vec![Motion::Translation(vector)],
            false,
            body,
            name,
        )
    })
}

/// See [`crate::OperationsWorld::revolve`].
pub(crate) fn revolve(
    world: &mut World,
    profile_body: BodyId,
    axis: &Line,
    angle: f64,
    body: Name,
    name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, SweepError> {
    assert!(
        compare_exact(angle, 0.0, "an angle as given against its range, checked as given") == Ordering::Greater
            && compare_exact(angle, TAU, "an angle as given against its range, checked as given") != Ordering::Greater,
        "a profile is revolved by an angle in (0, 2π], got {angle}"
    );
    Trace::span(Span::Revolve, Module::Operations, || {
        let closes = profile(world, profile_body).is_some_and(|p| closes_the_turn(world, &p, axis, angle));
        let (angle, full) = if closes { (TAU, true) } else { (angle, false) };
        product(world, profile_body, vec![Motion::Turn(*axis, angle)], full, body, name)
    })
}

/// See [`crate::OperationsWorld::sweep`].
pub(crate) fn sweep(
    world: &mut World,
    profile_body: BodyId,
    path: &SweepPath,
    body: Name,
    name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, SweepError> {
    assert!(!path.segments.is_empty(), "a path has at least one segment");
    Trace::span(Span::Sweep, Module::Operations, || {
        let motions = motions(path)?;
        if let [Motion::Turn(_, angle)] = motions[..] {
            assert!(
                !path.closed
                    || compare_exact(angle, TAU, "an angle of a path as given: a full turn is given as 2π")
                        == Ordering::Equal,
                "a closed path of one segment is a full circle, got the angle {angle}"
            );
        }
        product(world, profile_body, motions, path.closed, body, name)
    })
}

/// The product of the profile of `profile_body` with the path of `motions`: plans, asks the names of all faces, then
/// creates the vertices, edges, side edges, caps and side faces.
fn product(
    world: &mut World,
    profile_body: BodyId,
    motions: Vec<Motion>,
    closed: bool,
    body: Name,
    mut name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, SweepError> {
    let Some(p) = profile(world, profile_body) else {
        panic!("the profile {profile_body:?} of a sweep is a sheet of one face on a plane");
    };
    let plan = plan(world, &p, motions, closed)?;
    let segments = plan.motions.len();
    let joints = plan.joints();
    let cell_index = |i: usize| u32::try_from(i).expect("a path has fewer than 2³² segments");
    let mut face_name = |cell: SweepCell| name(world, cell).unwrap_or_else(|| unnamed(cell));
    let caps = (!plan.closed).then(|| {
        (
            face_name(SweepCell::Cap(p.face, SweepEnd::Start)),
            face_name(SweepCell::Cap(p.face, SweepEnd::End)),
        )
    });
    let mut sides = BTreeMap::new();
    for k in 0..segments {
        for &e in &p.edges {
            if plan.swept[k].contains_key(&e) {
                sides.insert((e, k), face_name(SweepCell::Side(e, cell_index(k))));
            }
        }
    }
    let result = world.add_body(BodyKind::Solid, body);
    let shell = world.add_shell(result);
    let mut vertex_copy: BTreeMap<(VertexId, usize), VertexId> = BTreeMap::new();
    for &v in &p.vertices {
        let classes = plan.classes(|k| plan.vertices_on_axis[k].contains(&v));
        let (point, tol) = (world.vertex(v).point(), world.vertex(v).tol());
        for (j, &first) in classes.iter().enumerate() {
            let copy = if first == j {
                let cell = SweepCell::VertexCopy(v, cell_index(j));
                world.add_vertex(plan.places[j].apply_point(point), tol, name(world, cell))
            } else {
                vertex_copy[&(v, first)]
            };
            vertex_copy.insert((v, j), copy);
        }
    }
    let mut sweep = Sweep {
        shell,
        plan,
        edge_copy: BTreeMap::new(),
        rail: BTreeMap::new(),
    };
    for &e in &p.edges {
        let classes = sweep.plan.classes(|k| sweep.plan.edges_on_axis[k].contains(&e));
        let data = world.edge(e).data().clone();
        for (j, &first) in classes.iter().enumerate() {
            if first != j {
                let copy = sweep.edge_copy[&(e, first)];
                sweep.edge_copy.insert((e, j), copy);
                continue;
            }
            let at = |v: Option<VertexId>| v.map(|v| vertex_copy[&(v, j)]);
            let curve = if j == 0 {
                data.curve().clone()
            } else {
                data.curve().transformed(&sweep.plan.places[j])
            };
            let cell = SweepCell::EdgeCopy(e, cell_index(j));
            let copy = world.add_edge(
                curve,
                data.t0(),
                data.t1(),
                at(data.start()),
                at(data.end()),
                data.tol(),
                name(world, cell),
            );
            let alone = classes.iter().filter(|&&c| c == j).count() == 1;
            if alone && sweep.plan.is_interior(j) {
                world.edge_mut(copy).set_smooth(true);
            }
            sweep.edge_copy.insert((e, j), copy);
        }
    }
    for &v in &p.vertices {
        let (point, tol) = (world.vertex(v).point(), world.vertex(v).tol());
        let smooth = p.joins.get(&v).is_some_and(|&join| is_smooth(world, v, join));
        for k in 0..segments {
            if sweep.plan.vertices_on_axis[k].contains(&v) {
                continue;
            }
            let at = sweep.plan.places[k].apply_point(point);
            let curve = match sweep.plan.motions[k] {
                Motion::Translation(vector) => Curve::Line(Line::new(
                    at,
                    vector.normalized().expect("a translation reaches the minimum size"),
                )),
                Motion::Turn(axis, _) => {
                    let foot = axis.origin() + axis.direction() * (at - axis.origin()).dot(axis.direction());
                    let frame = Frame::new(foot, axis.direction(), at - foot).expect("the vertex lies off the axis");
                    Curve::Circle(Circle::new(frame, (at - foot).length()))
                }
            };
            let ends = (joints > 0).then(|| (vertex_copy[&(v, k)], vertex_copy[&(v, sweep.plan.end_joint(k))]));
            let cell = SweepCell::Rail(v, cell_index(k));
            let rail = world.add_edge(
                curve,
                0.0,
                sweep.plan.motions[k].rail_length(),
                ends.map(|(a, _)| a),
                ends.map(|(_, b)| b),
                tol,
                name(world, cell),
            );
            if smooth {
                world.edge_mut(rail).set_smooth(true);
            }
            sweep.rail.insert((v, k), rail);
        }
    }
    if let Some((start_cap, end_cap)) = caps {
        let up = sweep.plan.up;
        sweep.add_cap(world, &p, 0, up, start_cap);
        sweep.add_cap(world, &p, segments, !up, end_cap);
    }
    for k in 0..segments {
        for lanes in &p.loops {
            for &lane in lanes {
                let edge = world.lane(lane).edge().id();
                if let Some(name) = sides.get(&(edge, k)) {
                    sweep.add_side(world, lane, k, name.clone());
                }
            }
        }
    }
    if sweep.plan.closed {
        arrange_shells(world, result);
    }
    Ok(result)
}

/// Splits the one shell a closed sweep is built in into its connected pieces and makes the one that points outwards
/// the outer shell; the others are cavities.
///
/// A closed path has no caps, which in an open one connect the side faces of all loops of the profile and of all
/// pieces of a loop between the edges it has on the axis of a turn. Without them every inner loop sweeps a shell of
/// its own (e.g. a tube around a ring-shaped cavity), and so does every piece of a loop between two contacts with the
/// axis of a full turn (e.g. a half annulus about its diameter: an outer sphere around a spherical cavity). The
/// profile is one face, so the swept volume is connected: exactly one of the pieces bounds it from outside.
///
/// Decision: the outer shell is the one that points outwards, as the geometry decides it for the shells of a
/// boolean. Rejected: deciding from the profile which loop or piece is outermost, which needs the same geometric
/// questions per path and would be a second implementation of them.
///
/// # Cost
/// O(faces of the world + lanes of the body) for regrouping; only with more than one piece a box tree and a decision
/// of the point in body per piece.
fn arrange_shells(world: &mut World, body: BodyId) {
    let shells = world.regroup_shells(body);
    if shells.len() == 1 {
        return;
    }
    let outer: Vec<ShellId> = shells
        .iter()
        .copied()
        .filter(|&s| world.shell(s).points_outward(None))
        .collect();
    match outer[..] {
        [shell] => world.set_outer_shell(shell),
        _ => Bug::raise(
            BugKind::Inconsistent,
            Module::Operations,
            vec![world.body(body).name().clone()],
            format!(
                "of the {} shells of a closed sweep of one face, {} point outwards instead of one",
                shells.len(),
                outer.len()
            ),
        ),
    }
}

impl Sweep {
    /// The copy of the profile face at the joint `joint` (the start or the end of an open path), named `name`: the
    /// plane of the profile moved there, loops of the copied edges with the curves of the lanes of the profile (a
    /// rigid motion of a plane keeps its parametrization). `reversed` switches the facing, reverses every loop and
    /// switches every direction, as reversing a shell does.
    fn add_cap(&self, world: &mut World, p: &Profile, joint: usize, reversed: bool, name: Name) {
        let surface = if joint == 0 {
            p.plane.clone()
        } else {
            p.plane.transformed(&self.plan.places[joint])
        };
        let loops = p
            .loops
            .iter()
            .map(|lanes| {
                let copy = LoopSpec {
                    lanes: lanes
                        .iter()
                        .map(|&l| {
                            let lane = world.lane(l);
                            LaneSpec {
                                edge: self.edge_copy[&(lane.edge().id(), joint)],
                                direction: lane.direction(),
                                pcurve: lane.pcurve().clone(),
                            }
                        })
                        .collect(),
                };
                if reversed { copy.reversed() } else { copy }
            })
            .collect();
        let facing = if reversed { p.facing.reversed() } else { p.facing };
        world.add_face(self.shell, surface, facing, name, None, loops);
    }

    /// The side face of the edge of `lane` in segment `k`, named `name`. The edge swept in the segment gives the
    /// surface and the curves of its rims and side edges in the parameter plane, exact from the construction. With
    /// `bottom` the direction of the copy at the start of the segment (the lane's direction if up, reversed otherwise)
    /// and a, b the vertices at its start and end, the loop runs: the copy at the start in `bottom`, the side edge at b
    /// forwards, the copy at the end reversed, the side edge at a backwards; a side edge is missing where its vertex
    /// lies on the axis of a turn. A full turn has no copies, and every side edge (a ring edge) is a loop of its own;
    /// a ring edge of the profile gives two loops, its copies at both ends, or none in a full turn.
    ///
    /// The curves of a loop on the surface of a translation are aligned (without effect on a plane; on a cylinder from
    /// an arc it normalizes the start). Those of a turn are built in one chain from u = 0 and stay as they are: a loop
    /// through a pole jumps there in u, where every u is the same point, and aligning would move the next curve by a
    /// period.
    fn add_side(&self, world: &mut World, lane: LaneId, k: usize, name: Name) {
        let l = world.lane(lane);
        let e = l.edge();
        let edge = e.id();
        let swept = &self.plan.swept[k][&edge];
        let joints = self.plan.joints() > 0;
        let end = self.plan.end_joint(k);
        let bottom = if self.plan.up {
            l.direction()
        } else {
            l.direction().reversed()
        };
        let top = bottom.reversed();
        let length = self.plan.motions[k].rail_length();
        let lane_spec = |edge, direction, pcurve: PCurve| LaneSpec {
            edge,
            direction,
            pcurve,
        };
        let copy = |joint: usize, direction: Direction, pcurve: &PCurve| {
            (
                lane_spec(self.edge_copy[&(edge, joint)], direction, pcurve.clone()),
                e.t0(),
                e.t1(),
            )
        };
        let mut loops = Vec::new();
        match (e.start(), e.end()) {
            (Some(start), Some(end_vertex)) => {
                let ((a, b), (ta, tb)) = (
                    bottom.ordered(start.id(), end_vertex.id()),
                    bottom.ordered(e.t0(), e.t1()),
                );
                let rail = |v: VertexId, direction: Direction, t: f64| {
                    self.rail
                        .get(&(v, k))
                        .map(|&r| (lane_spec(r, direction, swept.side(t)), 0.0, length))
                };
                let forwards = rail(b, Direction::Along, tb);
                let backwards = rail(a, Direction::Against, ta);
                if joints {
                    let mut lanes = vec![copy(k, bottom, swept.start())];
                    lanes.extend(forwards);
                    lanes.push(copy(end, top, swept.end()));
                    lanes.extend(backwards);
                    loops.push(lanes);
                } else {
                    loops.extend(forwards.into_iter().chain(backwards).map(|r| vec![r]));
                }
            }
            _ if joints => {
                loops.push(vec![copy(k, bottom, swept.start())]);
                loops.push(vec![copy(end, top, swept.end())]);
            }
            _ => {}
        }
        let along = l.direction() == Direction::Along;
        let facing = if along == self.plan.up {
            Facing::Outward
        } else {
            Facing::Inward
        };
        let facing = if swept.normal_reversed() {
            facing.reversed()
        } else {
            facing
        };
        let surface = swept.surface().clone();
        let loops = loops
            .into_iter()
            .map(|pieces| LoopSpec {
                lanes: match swept {
                    Swept::Extruded(_) => aligned(world, &surface, pieces, None, facing),
                    Swept::Revolved(_) => pieces.into_iter().map(|(spec, _, _)| spec).collect(),
                },
            })
            .collect();
        world.add_face(self.shell, surface, facing, name, None, loops);
    }
}
