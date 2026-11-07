//! The sweep of a planar profile along a path, built as a product of the profile with the path. The path is a chain of
//! motions of the profile, each a translation, a turn about an axis or the motion along a plane curve with a twist about
//! it: an extrusion is one translation, a revolution one turn, a sweep along a chain of plane curves one motion per
//! piece (a line or an arc without twist a translation or a turn, every other piece a motion along it).
//!
//! | Profile | × vertex (joint) of the path | × segment of the path |
//! |---|---|---|
//! | vertex | vertex (a copy of it) | edge (side edge: a line, a circle about the axis, a rail along a curve) |
//! | edge | edge (a copy of it) | face (side face) |
//! | face | face (a cap at the start and the end of an open path) | the volume, no object of its own |
//!
//! **A closed segment with a twist.** Whole turns of the frame over the path close it without a joint: side faces and
//! side edges are rings. A twist that maps the profile onto itself after a part of a turn (a rectangle by half a turn)
//! closes too, a band: the edges of the profile fall into orbits under that part, and one side face and one side edge
//! run through the whole orbit, several times around the path, named after all its members.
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
use std::f64::consts::{FRAC_PI_2, TAU};

use pm_errors::{Bug, BugKind};
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Extruded, Revolved, SweptAlong};
use pm_geometry::{
    Circle, Curve, CurveEval, Frame, Line, PCurve, ParameterAxis, Surface, SurfaceEval, SweepMotion, SweepSurface,
    Twist,
};
use pm_naming::Name;
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, DisjointSets, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Range, Transform, Vec2, Vec3,
    classify, compare_exact, compare_with_tolerance, larger_exact, largest_tolerance, same_parameter, smaller_exact,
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
/// A closed segment that the sweep carries the profile along as its two halves ([`sweep`]) gives two cells per object
/// of the profile with the number 0, and has a second joint 1 at its middle.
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
    /// The curve of this segment of the path is no motion of the profile: it does not lie in the plane of the path, has
    /// no tangent in closed form (a curve of an intersection or on a surface), or is a NURBS curve that is rational or
    /// whose tangent turns by more than half a turn, which could sweep through itself within one side face.
    UnsupportedPath(u32),
    /// This segment carries a point of the profile backwards across the profile as it moved on: a part of the profile
    /// lies at or beyond the centre of curvature of the path, or an oblique profile on a straight path twisted so fast
    /// that a screw line through it crosses its plane again. The result would fold over itself.
    Folds(u32),
    /// The profile does not lie in the plane perpendicular to the path at the start of this segment, which bends: an
    /// oblique profile is swept only along a straight segment.
    NotNormalToPath(u32),
    /// The twist of a closed path is no whole number of turns: the profile does not meet itself at the start, so the
    /// path has no product with it. The caller can sweep the path cut open ([`SweepPath::opened`]) instead.
    TwistDoesNotClose,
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
/// the last ends where the first begins; a closed path of one segment is a whole circle or ellipse; `normal` is a unit
/// vector, and every segment lies in a plane perpendicular to it; `twist` is finite. Established by the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct SweepPath {
    /// The segments in the direction of travel.
    pub segments: Vec<PathSegment>,
    /// The path returns to its start: no caps.
    pub closed: bool,
    /// The unit normal of the plane of the path, the binormal of the frame that carries the profile.
    pub normal: Vec3,
    /// The twist in radians per length of the path: the profile turns about the tangent by this much per unit of arc
    /// length, counterclockwise looking against the direction of travel for a positive twist.
    pub twist: f64,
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
        let (before, after) = self.split_at((self.t0 + self.t1) / 2.0);
        if first { before } else { after }
    }

    /// The segment cut at the parameter `t` in its range: the part before `t` and the part after it, in the direction
    /// of travel.
    fn split_at(&self, t: f64) -> (PathSegment, PathSegment) {
        let part = |t0, t1| PathSegment {
            curve: self.curve.clone(),
            t0,
            t1,
            direction: self.direction,
        };
        match self.direction {
            Direction::Along => (part(self.t0, t), part(t, self.t1)),
            Direction::Against => (part(t, self.t1), part(self.t0, t)),
        }
    }

    /// The closed segment run from its parameter `t` once around: the range of the same length that starts at `t` in
    /// the direction of travel, beyond the range of the curve where it wraps.
    fn around_from(&self, t: f64) -> PathSegment {
        let period = self.t1 - self.t0;
        let (t0, t1) = match self.direction {
            Direction::Along => (t, t + period),
            Direction::Against => (t - period, t),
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
    /// The closed path cut open, for a twist that does not close it: the same way with the same rate, from the
    /// parameter `t` of the segment `segment` once around to the same point, or from the start of the path for None.
    /// Returns the open path and, per segment, the segment of this path it comes from: a segment cut at `t` gives its
    /// part after `t` first and its part before `t` last, a `t` at an end of a segment (the same parameter) cuts between
    /// two segments, and a lone closed segment stays one segment, whose range starts at `t` and may run beyond that of
    /// its curve.
    ///
    /// # Preconditions
    /// The path is closed; `segment` is below the number of segments; `t` lies in the range of the segment; a lone
    /// segment is a curve periodic in its parameter (a circle or an ellipse).
    ///
    /// # Cost
    /// O(segments), a clone of every curve.
    pub fn opened(&self, at: Option<(usize, f64)>) -> (SweepPath, Vec<usize>) {
        assert!(self.closed, "only a closed path is cut open");
        let n = self.segments.len();
        let mut segments = Vec::with_capacity(n + 1);
        let mut origin = Vec::with_capacity(n + 1);
        match at {
            None => {
                segments.extend_from_slice(&self.segments);
                origin.extend(0..n);
            }
            Some((k, t)) if n == 1 => {
                assert!(k == 0, "a path of one segment is cut in segment 0, got {k}");
                segments.push(self.segments[0].around_from(t));
                origin.push(0);
            }
            Some((k, t)) => {
                assert!(k < n, "a path of {n} segments is cut in one of them, got {k}");
                let cut = &self.segments[k];
                let (start, end) = cut.direction.ordered(cut.t0, cut.t1);
                let first = if same_parameter(t, start) {
                    Some(k)
                } else if same_parameter(t, end) {
                    Some((k + 1) % n)
                } else {
                    None
                };
                if let Some(first) = first {
                    for i in 0..n {
                        segments.push(self.segments[(first + i) % n].clone());
                        origin.push((first + i) % n);
                    }
                } else {
                    let (before, after) = cut.split_at(t);
                    segments.push(after);
                    origin.push(k);
                    for i in 1..n {
                        segments.push(self.segments[(k + i) % n].clone());
                        origin.push((k + i) % n);
                    }
                    segments.push(before);
                    origin.push(k);
                }
            }
        }
        let path = SweepPath {
            segments,
            closed: false,
            normal: self.normal,
            twist: self.twist,
        };
        (path, origin)
    }

    /// The open path cut in two at the middle of its middle segment, the fewest pieces in which its ends lie in
    /// different bodies. [`SweepPiece::segments`] numbers the segments of this path.
    ///
    /// Decision: at a middle for the reason of [`SweepPath::pieces`]. Rejected: [`SweepPath::pieces`] itself for a path
    /// that does not run through itself, a union of one more body per segment.
    ///
    /// # Preconditions
    /// The path is open.
    ///
    /// # Errors
    /// [`SweepError::UnsupportedPath`] for a segment that is no motion of the profile (see [`SweepPath::place_at`]).
    ///
    /// # Cost
    /// O(segments), a clone of every curve.
    pub fn halves(&self) -> Result<[SweepPiece; 2], SweepError> {
        assert!(!self.closed, "only an open path has two ends to keep apart");
        let n = self.segments.len();
        let k = n / 2;
        let open = |segments: Vec<PathSegment>| SweepPath {
            segments,
            closed: false,
            normal: self.normal,
            twist: self.twist,
        };
        let mut before = self.segments[..k].to_vec();
        before.push(self.segments[k].half(true));
        let mut after = vec![self.segments[k].half(false)];
        after.extend_from_slice(&self.segments[k + 1..]);
        Ok([
            SweepPiece {
                place: Transform::IDENTITY,
                path: open(before),
                segments: (0..=k).collect(),
            },
            SweepPiece {
                place: self.place_at(k, self.segments[k].middle())?,
                path: open(after),
                segments: (k..n).collect(),
            },
        ])
    }

    /// The path cut at the middle of every segment: each piece holds one joint and two half segments (an end of an
    /// open path gets a half segment of its own), so that it does not run through itself unless two neighbouring
    /// segments alone do, and two pieces meet in a plane across a segment, on the same side surfaces. The pieces of a
    /// closed path wrap around its last joint.
    ///
    /// Decision: at the middles, not at the joints. Pieces cut at a joint meet on surfaces that are tangent along the
    /// whole section there, an intersection without a closed form; cut at a middle they lie on one surface.
    ///
    /// # Errors
    /// [`SweepError::UnsupportedPath`] for a segment that is no motion of the profile (see [`SweepPath::place_at`]).
    ///
    /// # Cost
    /// O(segments²): the place of every piece.
    pub fn pieces(&self) -> Result<Vec<SweepPiece>, SweepError> {
        let n = self.segments.len();
        let open = |segments: Vec<PathSegment>| SweepPath {
            segments,
            closed: false,
            normal: self.normal,
            twist: self.twist,
        };
        let piece = |from: usize, to: usize, place: Transform| SweepPiece {
            place,
            path: open(vec![self.segments[from].half(false), self.segments[to].half(true)]),
            segments: vec![from, to],
        };
        let mut pieces = Vec::with_capacity(n + 1);
        if !self.closed {
            pieces.push(SweepPiece {
                place: Transform::IDENTITY,
                path: open(vec![self.segments[0].half(true)]),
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
                path: open(vec![self.segments[n - 1].half(false)]),
                segments: vec![n - 1],
            });
        }
        Ok(pieces)
    }

    /// The rigid motion that carries what lies at the start of the path to the point at the parameter `t` of the
    /// segment `segment`, along the path: whoever has a profile there and wants it swept along the whole path moves
    /// it back to the start by the inverse. With the twist of the path as given: the sweep itself drops a twist below
    /// the tolerance of its profile, which moves the place by less than that.
    ///
    /// # Preconditions
    /// `segment` is below the number of segments, `t` lies in its range.
    ///
    /// # Errors
    /// [`SweepError::UnsupportedPath`] for a segment up to `segment` that is no motion of the profile (see
    /// [`SweepError::UnsupportedPath`]).
    ///
    /// # Cost
    /// O(segments), no allocation for a path of lines and arcs without twist.
    pub fn place_at(&self, segment: usize, t: f64) -> Result<Transform, SweepError> {
        let motion = |k: usize, s: &PathSegment| Motion::of(k, s, self.normal, Twist::Rate(self.twist));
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
#[derive(Clone, Debug, PartialEq)]
enum Motion {
    /// Moved by the vector.
    Translation(Vec3),
    /// Turned about the axis by the angle in (0, 2π] (counterclockwise looking against the direction of the axis).
    Turn(Line, f64),
    /// Carried along a piece of a plane curve and twisted about it: the motion of a sweep from the parameter of the
    /// curve where the segment starts (its `at`) to the parameter where it ends. Every segment that is no translation
    /// or turn without twist: a line or an arc with twist, an ellipse or a NURBS curve with or without.
    Along(Box<SweepMotion>, f64),
}

/// How often the cells of the profile and of a bending segment are halved at most in the search for a fold
/// ([`bends_past_its_centre`]): 2⁻¹² of an edge and of the segment, finer than a profile that comes within the
/// tolerance of the centre of curvature needs to be told from one that reaches it; a cell that is still not clear of it
/// counts as folding. Depends on nothing else.
const FOLD_HALVINGS: usize = 12;

/// The two ends of a range in ascending order.
fn ascending(a: f64, b: f64) -> (f64, f64) {
    (
        smaller_exact(a, b, "two ends of a range, ordered; a tie changes nothing"),
        larger_exact(a, b, "two ends of a range, ordered; a tie changes nothing"),
    )
}

/// The largest distance of the profile `p`, moved by `place`, from the point `from` (with `along` a unit direction:
/// from the line through it), from the corners of the exact boxes of its curves.
fn reach_from(world: &World, p: &Profile, place: &Transform, from: Vec3, along: Option<Vec3>) -> f64 {
    let mut reach: f64 = 0.0;
    for &e in &p.edges {
        let edge = world.edge(e);
        let b = edge.curve().transformed(place).bounding_box(edge.t0(), edge.t1());
        for c in b.corners() {
            let d = match along {
                Some(a) => (c - from).perpendicular_to(a).length(),
                None => c.dist(from),
            };
            reach = larger_exact(
                reach,
                d,
                "distances of the corners of exact boxes, the largest of which bounds; a tie changes nothing",
            );
        }
    }
    reach
}

/// True if a screw line through a point of the oblique profile `p` (moved by `place`) along a straight segment with
/// the unit tangent `travel` and the twist `rate` crosses the plane of the profile a second time: the profile tilted
/// by the angle φ against the plane across the path rises by tan φ · ρ over the distance ρ from the path, a screw line
/// of that radius by 1 / |rate| per radian; the profile stays ahead of its own screw lines if tan φ · ρ · |rate| < 1.
/// Decided as lengths, sin φ · ρ against cos φ / |rate|, with the tolerance of the profile: within it the profile
/// folds.
fn screw_crosses_profile(world: &World, p: &Profile, place: &Transform, travel: Vec3, rate: f64, tol: f64) -> bool {
    if compare_exact(rate, 0.0, "a rate decided beforehand: exactly 0 is no twist") == Ordering::Equal {
        return false;
    }
    let normal = place.apply_vector(p.normal);
    let (sin, cos) = (normal.cross(travel).length(), normal.dot(travel).abs());
    let rho = reach_from(world, p, place, place.apply_point(p.origin), Some(travel));
    match compare_with_tolerance(sin * rho, cos / rate.abs(), tol) {
        Comparison::Less => false,
        Comparison::Within | Comparison::Greater => true,
    }
}

/// True if a bending segment carried by `motion` up to `to` takes a point of the profile `p` (moved by `place`) to its
/// centre of curvature or beyond: with N = B × T, κ the signed curvature of the path about B and X the coordinate of a
/// point along N as the twist turns it, a point moves forward while 1 − κ · X > 0. Decided per cell of an edge of the
/// profile and a part of the segment by interval arithmetic: the box of the edge in the frame of the motion turned by
/// the range of the twist ([`SweepSurface::turned`]) times the range of κ ([`Curve::signed_curvature_range`]); a cell
/// is clear where the distance from the centre, (1 − sup κX) / sup |κ|, exceeds the tolerance, otherwise it is
/// quartered, up to [`FOLD_HALVINGS`] times. A cell not clear then folds, as one within the tolerance of folding does.
///
/// Decision: interval arithmetic over cells, not a Lipschitz search on 1 − κ · X: X over a part of an edge has its
/// exact range from the box of the curve, and κ over a part of the path from its own closed form, which together bound
/// the function without a Lipschitz constant of either.
fn bends_past_its_centre(
    world: &World,
    p: &Profile,
    place: &Transform,
    motion: &SweepMotion,
    to: f64,
    tol: f64,
) -> bool {
    let local = motion.start().to_world().inverse();
    let (v0, v1) = ascending(motion.at(), to);
    let mut cells: Vec<(Curve, f64, f64, f64, f64, usize)> = p
        .edges
        .iter()
        .map(|&e| {
            let edge = world.edge(e);
            (
                edge.curve().transformed(place).transformed(&local),
                edge.t0(),
                edge.t1(),
                v0,
                v1,
                0,
            )
        })
        .collect();
    while let Some((curve, u0, u1, a, b, depth)) = cells.pop() {
        let Some(kappa) = motion.spine().signed_curvature_range(a, b, motion.binormal()) else {
            return true;
        };
        let q = curve.bounding_box(u0, u1);
        let (x, _) = SweepSurface::turned(
            Range::new(q.min.x, q.max.x),
            Range::new(q.min.y, q.max.y),
            motion.twist_range(a, b),
        );
        let reach = 1.0 - kappa.times(x).hi();
        // The distance from the centre of curvature against the tolerance: beyond it the cell is clear.
        if classify(reach, tol * kappa.largest_magnitude()) == Comparison::Greater {
            continue;
        }
        if depth == FOLD_HALVINGS {
            return true;
        }
        let (um, vm) = ((u0 + u1) / 2.0, (a + b) / 2.0);
        for (c0, c1) in [(u0, um), (um, u1)] {
            for (d0, d1) in [(a, vm), (vm, b)] {
                cells.push((curve.clone(), c0, c1, d0, d1, depth + 1));
            }
        }
    }
    false
}

/// Per joint of the path with `motions` whether the side faces of the segments before and after it join tangentially
/// there, for the smooth flag of the copies of the edges of the profile at the joint. With the twist `rate` the normal
/// of a side face at a point at the distance x along N and r from the path is along a · (c′ × T) + rate · (c′ · r) · T
/// with a = 1 − κ · x: where the curvature κ of the path jumps, the normal turns by about rate · ρ² · Δκ for a profile
/// of the reach ρ. Smooth where the path has no twist, or that angle times the lever ρ, |rate| · Δκ · ρ³, lies within
/// the tolerance `tol`. The ends of an open path are no joints between two segments.
fn smooth_joints(
    world: &World,
    p: &Profile,
    motions: &[Motion],
    places: &[Transform],
    closed: bool,
    tol: f64,
) -> Vec<bool> {
    let n = motions.len();
    let curvature = |m: &Motion, at_end: bool| match m {
        Motion::Translation(_) | Motion::Turn(..) => None,
        Motion::Along(motion, to) => {
            let v = if at_end { *to } else { motion.at() };
            motion
                .spine()
                .signed_curvature_range(v, v, motion.binormal())
                .map(|k| (k.lo(), motion.rate(), v))
        }
    };
    let joints = match (closed, n) {
        (false, n) => n + 1,
        (true, n) => n,
    };
    (0..joints)
        .map(|j| {
            let interior = closed || (j > 0 && j < n);
            if !interior {
                return false;
            }
            let (before, after) = (&motions[(j + n - 1) % n], &motions[j % n]);
            match (curvature(before, true), curvature(after, false)) {
                (Some((ka, rate, _)), Some((kb, _, v))) => {
                    if compare_exact(rate, 0.0, "a rate decided beforehand: exactly 0 is no twist") == Ordering::Equal {
                        return true;
                    }
                    let Motion::Along(motion, _) = after else {
                        unreachable!("a curvature comes from a carried segment")
                    };
                    let rho = reach_from(world, p, &places[j % places.len()], motion.spine().eval(v), None);
                    // The turn of the normal times its lever against the tolerance: within it the faces join smoothly.
                    match classify(rate.abs() * (ka - kb).abs() * rho * rho * rho, tol) {
                        Comparison::Less | Comparison::Within => true,
                        Comparison::Greater => false,
                    }
                }
                _ => true,
            }
        })
        .collect()
}

/// The side edge of the vertex `v` of the profile `p` (moved by `place`) carried by `motion`: the path of its point as
/// the v line of the side surface of the edge that ends at it, with the parameter of the path (exact, folded to a line,
/// a circle or a curve on a cylinder or a torus where it is one, see [`SweepSurface`]). The side faces of both edges at
/// the vertex hold that path, one of them exactly.
fn path_of_vertex(world: &World, p: &Profile, v: VertexId, place: &Transform, motion: &SweepMotion) -> Curve {
    let (incoming, _) = p.joins[&v];
    let edge = world.lane(incoming).edge();
    let t = if edge.start().is_some_and(|s| s.id() == v) {
        edge.t0()
    } else {
        edge.t1()
    };
    let surface = SweepSurface::new(
        edge.curve().transformed(place),
        motion.spine().clone(),
        motion.binormal(),
        motion.at(),
        motion.twist(),
    );
    surface
        .parameter_line(ParameterAxis::V, t)
        .expect("a point carried along a curve moves: only a turn without twist keeps a point on its axis")
}

/// True if the twist is none at all: a rate of exactly 0 or no whole turn.
fn untwisted(twist: Twist) -> bool {
    match twist {
        Twist::Rate(r) => compare_exact(r, 0.0, "a rate decided beforehand: exactly 0 is no twist") == Ordering::Equal,
        Twist::Turns { turns, .. } => turns == 0,
    }
}

/// True if the curve of `s` lies in the plane perpendicular to `normal` as the frame of a sweep needs it: a line or the
/// axis of a conic perpendicular or parallel to it within the angular resolution (the frame of the motion is built from
/// the tangent and the normal, which must be perpendicular to that resolution), the control points of a NURBS curve
/// within the linear resolution of the plane through the first, and its tangents at both ends within the angular
/// resolution.
fn lies_in_path_plane(s: &PathSegment, normal: Vec3) -> bool {
    match &s.curve {
        Curve::Line(l) => l.direction().is_perpendicular_within(normal, 1.0, ANGULAR_RESOLUTION),
        Curve::Circle(c) => c.frame().z().is_parallel_within(normal, 1.0, ANGULAR_RESOLUTION),
        Curve::Ellipse(e) => e.frame().z().is_parallel_within(normal, 1.0, ANGULAR_RESOLUTION),
        Curve::Nurbs(n) => {
            let base = n.points()[0];
            // The offset of each control point from the plane through the first against the linear resolution: within
            // it the hull, and so the curve, lies in that plane.
            let flat = n
                .points()
                .iter()
                .all(|&p| classify((p - base).dot(normal), LINEAR_RESOLUTION) == Comparison::Within);
            let across = |t: f64| {
                s.curve
                    .derivative(t)
                    .normalized()
                    .is_some_and(|d| d.is_perpendicular_within(normal, 1.0, ANGULAR_RESOLUTION))
            };
            flat && across(s.t0) && across(s.t1)
        }
        Curve::Intersection(_) | Curve::Surface(_) => false,
    }
}

impl Motion {
    /// The motion of the segment `s` (number `k`) of a path in the plane with the unit normal `normal`, twisted by
    /// `twist`: a translation along a line and a turn about the axis of a circle without twist, exactly as before the
    /// twist existed; [`Motion::Along`] for every other segment that lies in the plane.
    ///
    /// # Errors
    /// [`SweepError::UnsupportedPath`] for a curve out of the plane, of an intersection or on a surface, a rational
    /// NURBS curve, and a NURBS curve whose tangent cone is wider than a right angle: its tangent may turn by more than
    /// half a turn, and the side faces of one segment could then run through each other, which nothing checks.
    ///
    /// Decision: no check of a jump of the curvature at an inner knot of a NURBS segment, which with a twist would put
    /// a kink into a side face: the knots of a NURBS curve have a multiplicity of at most degree − 2, so the curve is
    /// C2 and its curvature continuous.
    fn of(k: usize, s: &PathSegment, normal: Vec3, twist: Twist) -> Result<Motion, SweepError> {
        let index = u32::try_from(k).expect("a path has fewer than 2³² segments");
        let unsupported = Err(SweepError::UnsupportedPath(index));
        match &s.curve {
            Curve::Line(_) if untwisted(twist) => {
                let (from, to) = s.direction.ordered(s.curve.eval(s.t0), s.curve.eval(s.t1));
                return Ok(Motion::Translation(to - from));
            }
            Curve::Circle(circle) if untwisted(twist) => {
                let z = circle.frame().z();
                let direction = match s.direction {
                    Direction::Along => z,
                    Direction::Against => -z,
                };
                return Ok(Motion::Turn(Line::new(circle.frame().origin(), direction), s.t1 - s.t0));
            }
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) => {}
            Curve::Nurbs(n) => {
                let wide = compare_exact(
                    s.curve.tangent_cone(s.t0, s.t1).half_angle(),
                    FRAC_PI_2,
                    "a half angle grown by the angular resolution against a right angle: a tie may turn half a turn",
                ) != Ordering::Less;
                if n.is_rational() || wide {
                    return unsupported;
                }
            }
            Curve::Intersection(_) | Curve::Surface(_) => return unsupported,
        }
        if !lies_in_path_plane(s, normal) {
            return unsupported;
        }
        let (at, to) = s.direction.ordered(s.t0, s.t1);
        // A profile that the twist maps onto itself runs on around the closed path until it meets itself.
        let to = match twist {
            Twist::Turns { runs, .. } => at + (to - at) * f64::from(runs),
            Twist::Rate(_) => to,
        };
        Ok(Motion::Along(
            Box::new(SweepMotion::new(s.curve.clone(), normal, at, twist)),
            to,
        ))
    }

    /// The rigid motion that maps the profile at the start of the segment onto the profile at its end.
    fn transform(&self) -> Transform {
        match self {
            Motion::Translation(v) => Transform::from_translation(*v),
            Motion::Turn(axis, angle) => Transform::from_rotation_about(axis.origin(), axis.direction(), *angle),
            Motion::Along(motion, to) => motion.transform(*to),
        }
    }

    /// The range of the side edges in their parameter: from 0 to the length of the vector or the angle of the turn;
    /// the range of the curve of a segment carried along it, from the start of the segment to its end, ascending.
    fn rail_range(&self) -> (f64, f64) {
        match self {
            Motion::Translation(v) => (0.0, v.length()),
            Motion::Turn(_, angle) => (0.0, *angle),
            Motion::Along(motion, to) => {
                let at = motion.at();
                ascending(at, *to)
            }
        }
    }

    /// True if the side edges run against their parameter: a segment carried along a curve that it runs against.
    fn rails_reversed(&self) -> bool {
        match self {
            Motion::Translation(_) | Motion::Turn(..) => false,
            Motion::Along(motion, to) => {
                compare_exact(*to, motion.at(), "the ends of a segment, which differ") == Ordering::Less
            }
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
    /// Carried along a curve.
    Along(SweptAlong),
}

impl Swept {
    fn surface(&self) -> &Surface {
        match self {
            Swept::Extruded(e) => &e.surface,
            Swept::Revolved(r) => &r.surface,
            Swept::Along(a) => &a.surface,
        }
    }

    fn start(&self) -> &PCurve {
        match self {
            Swept::Extruded(e) => &e.start,
            Swept::Revolved(r) => &r.start,
            Swept::Along(a) => &a.start,
        }
    }

    fn end(&self) -> &PCurve {
        match self {
            Swept::Extruded(e) => &e.end,
            Swept::Revolved(r) => &r.end,
            Swept::Along(a) => &a.end,
        }
    }

    fn side(&self, t: f64) -> PCurve {
        match self {
            Swept::Extruded(e) => e.side(t),
            Swept::Revolved(r) => r.side(t),
            Swept::Along(a) => a.side(t),
        }
    }

    fn normal_reversed(&self) -> bool {
        match self {
            Swept::Extruded(e) => e.normal_reversed,
            Swept::Revolved(r) => r.normal_reversed,
            Swept::Along(a) => a.normal_reversed,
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
    /// Per joint: the side faces of the segments before and after it join tangentially there
    /// ([`smooth_joints`]).
    smooth: Vec<bool>,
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

/// The motions of a path twisted by `twist` ([`Motion::of`]): without twist a line moves the profile from the start of
/// its range to its end in the direction of travel, a circle turns it about its axis (against the axis for `Against`)
/// by the angle of its range; every other segment carries it along its curve.
///
/// # Errors
/// [`SweepError::UnsupportedPath`] for a segment that is no motion; [`SweepError::PathCorner`] where two segments do not
/// join tangentially: the angle between their tangents at the joint times the length of the shorter one above the
/// linear resolution, the rule for directions the kernel decides with everywhere.
fn motions(path: &SweepPath, twist: Twist) -> Result<Vec<Motion>, SweepError> {
    let mut motions = Vec::with_capacity(path.segments.len());
    for (k, s) in path.segments.iter().enumerate() {
        motions.push(Motion::of(k, s, path.normal, twist)?);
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
            Motion::Along(ref motion, to) => {
                let at = motion.at();
                let spine = motion.spine();
                let forward = match compare_exact(to, at, "the ends of a segment, which differ") {
                    Ordering::Greater => 1.0,
                    Ordering::Less | Ordering::Equal => -1.0,
                };
                let travel = spine
                    .derivative(at)
                    .normalized()
                    .expect("a path has a tangent everywhere")
                    * forward;
                let straight = matches!(spine, Curve::Line(_));
                // The angle of the profile against the plane across the path, times its size, against the tolerance:
                // within it the profile lies across the path where a bending segment starts.
                if !straight && classify(normal.cross(travel).length() * p.size, tol) == Comparison::Greater {
                    return Err(SweepError::NotNormalToPath(index));
                }
                let (lo, hi) = ascending(at, to);
                let length = spine.length(lo, hi).unwrap_or(f64::INFINITY);
                let height = length * travel.dot(normal);
                // A height within the tolerance of the minimum size does not surely reach it, and fails as below it.
                match compare_with_tolerance(height.abs(), minimum, tol) {
                    Comparison::Less | Comparison::Within => return Err(SweepError::TooShort(height)),
                    Comparison::Greater => {}
                }
                let folds = if straight {
                    screw_crosses_profile(world, p, place, travel, motion.rate(), tol)
                } else {
                    bends_past_its_centre(world, p, place, motion, to, tol)
                };
                if folds {
                    return Err(SweepError::Folds(index));
                }
                for &e in &p.edges {
                    let edge = world.edge(e);
                    let curve = edge.curve().transformed(place);
                    let swept = curve.sweep_along(
                        edge.t0(),
                        edge.t1(),
                        spine,
                        motion.binormal(),
                        (at, to),
                        motion.twist(),
                        edge.tolerance(),
                    );
                    surfaces.insert(e, Swept::Along(swept));
                }
                compare_exact(height, 0.0, "a height beyond the minimum size, which is not zero") == Ordering::Greater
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
    let smooth = smooth_joints(world, p, &motions, &places, closed, tol);
    Ok(Plan {
        motions,
        closed,
        places,
        up: up.expect("a path has at least one segment"),
        vertices_on_axis,
        edges_on_axis,
        swept,
        smooth,
    })
}

/// The part of the sweep built so far, for the caps and the side faces: the plan and the maps from the profile to
/// the copies and side edges.
struct Sweep {
    shell: ShellId,
    plan: Plan,
    /// Per edge and joint its copy.
    edge_copy: BTreeMap<(EdgeId, usize), EdgeId>,
    /// Per vertex and segment its side edge; none for a vertex on the axis of the turn; only the first of an orbit.
    rail: BTreeMap<(VertexId, usize), EdgeId>,
    /// The objects of the profile that are one side face or side edge.
    orbits: Orbits,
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
            &Orbits::default(),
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
        product(
            world,
            profile_body,
            vec![Motion::Turn(*axis, angle)],
            full,
            &Orbits::default(),
            body,
            name,
        )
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
    assert!(
        path.twist.is_finite(),
        "the twist of a path is finite, got {}",
        path.twist
    );
    Trace::span(Span::Sweep, Module::Operations, || {
        let Some(p) = profile(world, profile_body) else {
            panic!("the profile {profile_body:?} of a sweep is a sheet of one face on a plane");
        };
        let (path, twist, orbits) = twist_of(world, &p, path)?;
        let motions = motions(&path, twist)?;
        if let [Motion::Turn(_, angle)] = motions[..] {
            assert!(
                !path.closed
                    || compare_exact(angle, TAU, "an angle of a path as given: a full turn is given as 2π")
                        == Ordering::Equal,
                "a closed path of one segment is a full circle, got the angle {angle}"
            );
        }
        product(world, profile_body, motions, path.closed, &orbits, body, name)
    })
}

/// The path as it is swept and the twist of its motions, decided against the profile `p`:
/// - **No twist** where the whole angle times the reach of the profile from the start of the path is within the
///   tolerance of the profile: the rate is exactly 0, so that lines and arcs move by the translations and turns of a
///   path without twist and the result is the same bit for bit.
/// - **A closed path** turns by a whole number k of turns: the angle within the tolerance at the same lever of 2π · k,
///   then exactly so, the rate 2π · k / L over the length L of the path, so that the profile meets itself at the start.
/// - **A closed path of one segment** whose profile the twist maps onto itself runs n > 1 times around, where n times
///   the angle is k whole turns ([`profile_orbits`]): the side face of an edge goes on as the side faces of the edges
///   it is turned onto, a rectangle by half a turn a band of Möbius with two side faces and two side edges, a square by
///   a quarter turn one side face on both rims of one side edge.
///
/// Decision: a closed path of one segment is swept whole, as a full turn is, with side faces between ring edges and no
/// copy of the profile. Rejected: its two halves with two joints, whose copies of the edges lean against the cross
/// sections of a twisted surface by the rate of the twist: a round that runs along a side edge crosses them away from
/// its joints, and it failed on the ring and on the band.
///
/// # Errors
/// [`SweepError::TwistDoesNotClose`] for a closed path whose twist is no whole number of turns and does not map the
/// profile onto itself.
fn twist_of(world: &World, p: &Profile, path: &SweepPath) -> Result<(SweepPath, Twist, Orbits), SweepError> {
    let tol = tolerance(world, p);
    let length: f64 = path
        .segments
        .iter()
        .map(|s| s.curve.length(s.t0, s.t1).unwrap_or(f64::INFINITY))
        .sum();
    let first = &path.segments[0];
    let start = first.curve.eval(first.direction.ordered(first.t0, first.t1).0);
    let reach = reach_from(world, p, &Transform::IDENTITY, start, None);
    let angle = path.twist * length;
    // The angle times the lever of the profile against its tolerance: within it there is no twist.
    let rate = match classify(angle.abs() * reach, tol) {
        Comparison::Less | Comparison::Within => 0.0,
        Comparison::Greater => path.twist,
    };
    let mut path = SweepPath {
        twist: rate,
        ..path.clone()
    };
    if !path.closed {
        return Ok((path, Twist::Rate(rate), Orbits::default()));
    }
    let carried_whole = |path: &SweepPath, turns: i32| match &path.segments[..] {
        [s] => match s.curve {
            Curve::Circle(_) => turns != 0,
            Curve::Line(_) | Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Intersection(_) | Curve::Surface(_) => true,
        },
        _ => false,
    };
    // The angle off a whole number of turns times the lever against the tolerance: within it the twist closes.
    let closing = |runs: f64| {
        let turns = (rate * length * runs / TAU).round();
        match classify((rate * length * runs - TAU * turns).abs() * reach, tol) {
            Comparison::Less | Comparison::Within => Some(turns),
            Comparison::Greater => None,
        }
    };
    if let Some(turns) = closing(1.0) {
        let whole = turns as i32;
        path.twist = TAU * turns / length;
        let twist = if carried_whole(&path, whole) {
            Twist::Turns { turns: whole, runs: 1 }
        } else {
            Twist::Rate(path.twist)
        };
        return Ok((path, twist, Orbits::default()));
    }
    let [segment] = &path.segments[..] else {
        return Err(SweepError::TwistDoesNotClose);
    };
    // A profile is mapped onto itself at most by as many parts of a turn as it has edges.
    let (runs, turns) = (2..=p.edges.len() as u32)
        .find_map(|runs| closing(f64::from(runs)).map(|turns| (runs, turns as i32)))
        .ok_or(SweepError::TwistDoesNotClose)?;
    let twist = Twist::Turns { turns, runs };
    let (at, to) = segment.direction.ordered(segment.t0, segment.t1);
    let around = SweepMotion::new(segment.curve.clone(), path.normal, at, twist).transform(to);
    let orbits = profile_orbits(world, p, (&around, to - at), runs, tol).ok_or(SweepError::TwistDoesNotClose)?;
    path.twist = TAU * f64::from(turns) / (f64::from(runs) * length);
    Ok((path, twist, orbits))
}

/// The objects of a profile that a twist around a closed path maps onto each other. The side face of the first edge of
/// an orbit goes on as those of the others, and the side edge of the first vertex as those of the others, each a period
/// of the path later per step of the orbit. Empty for a path that closes after one period.
#[derive(Clone, Debug, Default)]
struct Orbits {
    /// Per edge the first edge of its orbit: the edge that the turn maps onto it after some steps.
    edges: BTreeMap<EdgeId, EdgeId>,
    /// Per vertex the first vertex of its orbit, and how many steps of the turn map that onto this one.
    vertices: BTreeMap<VertexId, (VertexId, usize)>,
    /// The signed change of the parameter of the path over one period along the path: a point turned by one step lies
    /// at v where the point before it lies at v plus this.
    step: f64,
}

impl Orbits {
    /// The first edge of the orbit of `edge`, whose side face is that of `edge` too.
    fn first_of_edge(&self, edge: EdgeId) -> EdgeId {
        self.edges.get(&edge).copied().unwrap_or(edge)
    }

    /// The first vertex of the orbit of `vertex`, whose side edge is that of `vertex` too, and by how much the
    /// parameter of that side edge exceeds the parameter of the path at which `vertex` lies there.
    fn of_vertex(&self, vertex: VertexId) -> (VertexId, f64) {
        match self.vertices.get(&vertex) {
            Some(&(first, steps)) => (first, steps as f64 * self.step),
            None => (vertex, 0.0),
        }
    }

    /// True if `vertex` makes a side edge of its own.
    fn starts_with_vertex(&self, vertex: VertexId) -> bool {
        self.of_vertex(vertex).0 == vertex
    }
}

/// The orbits of the edges and vertices of the profile `p` under the rigid motion `turn`, n = `runs` of whose steps are
/// the identity, with the change `step` of the parameter of the path over one of them; empty where it does not map the
/// profile onto itself within the tolerance `tol`, or an object onto itself before n steps, whose side face would run
/// over itself (a circle about the path, an edge across it).
///
/// Both ends of an edge may lie in one orbit (a square by a quarter turn, a regular triangle by a third): the side
/// face of the edge then has both rims on one side edge, a step of the path apart, and that edge has two lanes in two
/// loops of the same face without being a slit ([`pm_topology::EdgeRef::is_slit`]). A point of it lies at two places
/// (u, v) of the face: the operations take the place of a point on it from the lane, and the intersection of two
/// surfaces tells points apart by their places as well as by their positions
/// ([`pm_geometry::SurfaceEval::is_same_place`]).
///
/// Decision: such a face is built as any other side face. Rejected: the ring as the union of its two halves, as for a
/// profile the twist does not map onto itself, whose joints a round along a side edge crosses away from its vertices,
/// where it failed (and a reference to a side edge made at another twist found the smooth edges of the joints between
/// the same sides); splitting the side face along a smooth edge in the middle of the edge of the profile, so that each
/// rim lies on an edge of its own, an edge that bounds nothing and a face that is two.
///
/// # Cost
/// O(edges²) comparisons of end points and middles.
fn profile_orbits(world: &World, p: &Profile, (turn, step): (&Transform, f64), runs: u32, tol: f64) -> Option<Orbits> {
    let image_of = |e: EdgeId| -> Option<EdgeId> {
        let edge = world.edge(e);
        let (start, end) = (edge.start()?, edge.end()?);
        let middle = turn.apply_point(edge.curve().eval((edge.t0() + edge.t1()) / 2.0));
        let (a, b) = (turn.apply_point(start.point()), turn.apply_point(end.point()));
        p.edges.iter().copied().find(|&f| {
            let other = world.edge(f);
            other.start().is_some_and(|s| s.point().coincides(a, tol))
                && other.end().is_some_and(|s| s.point().coincides(b, tol))
                && other
                    .curve()
                    .eval((other.t0() + other.t1()) / 2.0)
                    .coincides(middle, tol)
        })
    };
    let mut orbits = Orbits {
        step,
        ..Orbits::default()
    };
    for &e in &p.edges {
        if orbits.edges.contains_key(&e) {
            continue;
        }
        let mut at = e;
        for step in 0..runs {
            if step > 0 && at == e {
                return None;
            }
            orbits.edges.insert(at, e);
            at = image_of(at)?;
        }
        if at != e {
            return None;
        }
    }
    for &v in &p.vertices {
        if orbits.vertices.contains_key(&v) {
            continue;
        }
        let mut at = v;
        for step in 0..runs as usize {
            if step > 0 && at == v {
                return None;
            }
            orbits.vertices.insert(at, (v, step));
            let image = turn.apply_point(world.vertex(at).point());
            at = p
                .vertices
                .iter()
                .copied()
                .find(|&w| world.vertex(w).point().coincides(image, tol))?;
        }
        if at != v {
            return None;
        }
    }
    Some(orbits)
}

/// The names of the side edges that run through several vertices of the profile, by the first vertex of the orbit: each
/// the merged edges between the sides at those vertices. All side edges of such a sweep can lie between the same two
/// faces, so the names of the faces do not tell them apart, while a corner of the profile does: a reference to the
/// edge between two sides finds the one side edge that runs through their corner.
fn merged_rail_names(
    world: &World,
    p: &Profile,
    orbits: &Orbits,
    side_names: &BTreeMap<(EdgeId, usize), Name>,
) -> BTreeMap<VertexId, Name> {
    let mut parts: BTreeMap<VertexId, Vec<Name>> = BTreeMap::new();
    for &v in p.vertices.iter().filter(|&&v| orbits.vertices.contains_key(&v)) {
        let at_vertex = |&&e: &&EdgeId| {
            let edge = world.edge(e);
            edge.start().is_some_and(|s| s.id() == v) || edge.end().is_some_and(|s| s.id() == v)
        };
        let sides = p
            .edges
            .iter()
            .filter(at_vertex)
            .map(|&e| side_names[&(e, 0)].clone())
            .collect();
        parts.entry(orbits.of_vertex(v).0).or_default().push(Name::edge(sides));
    }
    parts
        .into_iter()
        .map(|(first, of_orbit)| (first, Name::merged_or_single(of_orbit)))
        .collect()
}

/// The product of the profile of `profile_body` with the path of `motions`: plans, asks the names of all faces, then
/// creates the vertices, edges, side edges, caps and side faces.
fn product(
    world: &mut World,
    profile_body: BodyId,
    motions: Vec<Motion>,
    closed: bool,
    orbits: &Orbits,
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
    let mut side_names = BTreeMap::new();
    for k in 0..segments {
        for &e in &p.edges {
            if plan.swept[k].contains_key(&e) {
                side_names.insert((e, k), face_name(SweepCell::Side(e, cell_index(k))));
            }
        }
    }
    // A face is the side of every edge of its orbit, and a reference to any of them finds it.
    let mut parts: BTreeMap<(EdgeId, usize), Vec<Name>> = BTreeMap::new();
    for (&(e, k), side) in &side_names {
        parts
            .entry((orbits.first_of_edge(e), k))
            .or_default()
            .push(side.clone());
    }
    let sides: BTreeMap<_, _> = parts
        .into_iter()
        .map(|(at, of_orbit)| (at, Name::merged_or_single(of_orbit)))
        .collect();
    let rail_names = merged_rail_names(world, &p, orbits, &side_names);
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
        orbits: orbits.clone(),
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
            if alone && sweep.plan.is_interior(j) && sweep.plan.smooth[j] {
                world.edge_mut(copy).set_smooth(true);
            }
            sweep.edge_copy.insert((e, j), copy);
        }
    }
    for &v in p.vertices.iter().filter(|&&v| orbits.starts_with_vertex(v)) {
        let (point, tol) = (world.vertex(v).point(), world.vertex(v).tol());
        let smooth = p.joins.get(&v).is_some_and(|&join| is_smooth(world, v, join));
        for k in 0..segments {
            if sweep.plan.vertices_on_axis[k].contains(&v) {
                continue;
            }
            let at = sweep.plan.places[k].apply_point(point);
            let motion = &sweep.plan.motions[k];
            let curve = match motion {
                &Motion::Translation(vector) => Curve::Line(Line::new(
                    at,
                    vector.normalized().expect("a translation reaches the minimum size"),
                )),
                &Motion::Turn(axis, _) => {
                    let foot = axis.origin() + axis.direction() * (at - axis.origin()).dot(axis.direction());
                    let frame = Frame::new(foot, axis.direction(), at - foot).expect("the vertex lies off the axis");
                    Curve::Circle(Circle::new(frame, (at - foot).length()))
                }
                Motion::Along(carried, _) => path_of_vertex(world, &p, v, &sweep.plan.places[k], carried),
            };
            let ends = (joints > 0).then(|| (vertex_copy[&(v, k)], vertex_copy[&(v, sweep.plan.end_joint(k))]));
            // A segment run against the parameter of its curve has its side edges run against theirs as well.
            let ends = ends.map(|(a, b)| if motion.rails_reversed() { (b, a) } else { (a, b) });
            let cell = SweepCell::Rail(v, cell_index(k));
            let (r0, r1) = motion.rail_range();
            let rail = world.add_edge(
                curve,
                r0,
                r1,
                ends.map(|(a, _)| a),
                ends.map(|(_, b)| b),
                tol,
                name(world, cell).or_else(|| rail_names.get(&v).cloned()),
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
        let motion = &self.plan.motions[k];
        let (r0, r1) = motion.rail_range();
        // The side edges run from the copy at the start of the segment to that at its end, unless they run against
        // their parameter there.
        let (ahead, back) = if motion.rails_reversed() {
            (Direction::Against, Direction::Along)
        } else {
            (Direction::Along, Direction::Against)
        };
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
                    let (first, ahead_by) = self.orbits.of_vertex(v);
                    self.rail.get(&(first, k)).map(|&r| {
                        let side = match swept.side(t) {
                            PCurve::Line2(line) => PCurve::Line2(line.reparametrized(1.0, -ahead_by)),
                            side => side,
                        };
                        (lane_spec(r, direction, side), r0, r1)
                    })
                };
                let forwards = rail(b, ahead, tb);
                let backwards = rail(a, back, ta);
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
                    Swept::Revolved(_) | Swept::Along(_) => pieces.into_iter().map(|(spec, _, _)| spec).collect(),
                },
            })
            .collect();
        world.add_face(self.shell, surface, facing, name, None, loops);
    }
}
