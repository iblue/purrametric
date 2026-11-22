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
//! **The dimension of the profile.** A profile with a face (the sheet of a region) gives a solid. A profile of curves
//! ([`CurveProfile`]) has the first two rows only and gives sheets: the same product without caps. What only the caps
//! hold in a solid is no part of a sheet: an edge on the axis of every segment, which sweeps no side face, and a vertex
//! left without such an edge. Each connected piece of the side faces is a sheet of its own. The side faces face as
//! those of the solid whose area lies left of the contours, so the front of a sheet lies right of its contour, seen
//! from the normal of the plane of the profile.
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
use pm_geometry::{
    ChainPiece, Circle, Curve, CurveChain, CurveEval, Frame, Line, PCurve, ParameterAxis, SurfaceEval, SweepMotion,
    SweepSurface, Twist,
};
use pm_naming::Name;
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, DisjointSets, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Range, Transform, Vec3,
    classify, compare_exact, compare_with_tolerance, larger_exact, smaller_exact,
};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, FaceId, LaneSpec, ShellId, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::product::{
    Profile, ProfileFace, SideLoops, Step, Swept, add_cap, add_side, curves_profile, is_smooth, rail_directions,
    rim_directions, sheet_bodies, sheet_profile, side_facing, tolerance,
};
use crate::profile::CurveProfile;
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
/// of the profile (the sheet, or the curves of a [`CurveProfile`]), which lies in the same world as the result;
/// segments and joints are numbered along the path from
/// 0, joint k at the start of segment k (an open path of n segments has the joints 0 to n, a closed one 0 to n − 1).
/// A closed segment that the sweep carries the profile along as its two halves ([`sweep`]) gives two cells per object
/// of the profile with the number 0, and has a second joint 1 at its middle.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum SweepCell {
    /// Edge × segment of the path: a side face.
    Side(EdgeId, u32),
    /// Face × end of the path: a cap. A profile of curves has none.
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
    /// A contour of a profile of curves runs through a vertex that lies on the axis of every segment, between these two
    /// edges off the axis: the sheets they sweep would touch in that point alone. A solid holds there, because its caps
    /// close it around the point.
    TouchesAxis(EdgeId, EdgeId),
    /// A drafted extrusion moves this edge of the profile to nothing before the end, or backwards: a line between two
    /// corners or an arc no longer than the minimum size, a circle shrunk to its centre, or a corner after this edge
    /// whose two moved edges stop crossing.
    DraftCollapses(EdgeId),
    /// A drafted extrusion moves these two edges of the profile onto each other: at the end their moved copies meet
    /// elsewhere than at a corner between them.
    DraftCrosses(EdgeId, EdgeId),
}

/// The path of a sweep: a chain of segments in the direction of travel ([`CurveChain`]), each beginning where the one
/// before ends; a line moves the profile along it, a circle turns it about its axis, any other plane curve carries it
/// along. A closed chain returns to its start: no caps.
///
/// Invariant: consecutive segments meet within the linear resolution, and for a closed path the last ends where the
/// first begins; a closed path of one segment is a whole circle or ellipse; `normal` is a unit vector, and every
/// segment lies in a plane perpendicular to it; `twist` is finite. Established by the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct SweepPath {
    /// The segments in the direction of travel.
    pub chain: CurveChain,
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
        let (chain, origin) = self.chain.opened(at);
        let path = SweepPath {
            chain,
            normal: self.normal,
            twist: self.twist,
        };
        (path, origin)
    }

    /// The open path cut in two at the middle of its middle segment, the fewest pieces in which its ends lie in
    /// different bodies. [`SweepPiece::segments`] numbers the segments of this path.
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
        assert!(!self.chain.is_closed(), "only an open path has two ends to keep apart");
        let segments = self.chain.pieces();
        let n = segments.len();
        let k = n / 2;
        let (first, second) = segments[k].halves();
        let mut before = segments[..k].to_vec();
        before.push(first);
        let mut after = vec![second];
        after.extend_from_slice(&segments[k + 1..]);
        let open = |pieces: Vec<ChainPiece>| self.open(pieces);
        Ok([
            SweepPiece {
                place: Transform::IDENTITY,
                path: open(before),
                segments: (0..=k).collect(),
            },
            SweepPiece {
                place: self.place_at(k, segments[k].middle())?,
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
    /// # Errors
    /// [`SweepError::UnsupportedPath`] for a segment that is no motion of the profile (see [`SweepPath::place_at`]).
    ///
    /// # Cost
    /// O(segments²): the place of every piece.
    pub fn pieces(&self) -> Result<Vec<SweepPiece>, SweepError> {
        let segments = self.chain.pieces();
        let n = segments.len();
        let piece = |from: usize, to: usize, place: Transform| SweepPiece {
            place,
            path: self.open(vec![segments[from].halves().1, segments[to].halves().0]),
            segments: vec![from, to],
        };
        let mut pieces = Vec::with_capacity(n + 1);
        if !self.chain.is_closed() {
            pieces.push(SweepPiece {
                place: Transform::IDENTITY,
                path: self.open(vec![segments[0].halves().0]),
                segments: vec![0],
            });
        }
        for k in 1..n {
            pieces.push(piece(k - 1, k, self.place_at(k - 1, segments[k - 1].middle())?));
        }
        if self.chain.is_closed() {
            pieces.push(piece(n - 1, 0, self.place_at(n - 1, segments[n - 1].middle())?));
        } else {
            pieces.push(SweepPiece {
                place: self.place_at(n - 1, segments[n - 1].middle())?,
                path: self.open(vec![segments[n - 1].halves().1]),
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
        let motion = |k: usize, s: &ChainPiece| Motion::of(k, s, self.normal, Twist::Rate(self.twist));
        let segments = self.chain.pieces();
        let mut place = Transform::IDENTITY;
        for (k, s) in segments[..segment].iter().enumerate() {
            place = place.then(&motion(k, s)?.transform());
        }
        let last = &segments[segment];
        // At the start of the segment the profile lies where the segments before it carried it.
        if compare_exact(
            t,
            last.start_parameter(),
            "a parameter at the start of a segment as given",
        ) == Ordering::Equal
        {
            return Ok(place);
        }
        let (t0, t1) = if last.reversed { (t, last.t1) } else { (last.t0, t) };
        let part = ChainPiece::new(last.curve.clone(), t0, t1, last.reversed);
        Ok(place.then(&motion(segment, &part)?.transform()))
    }

    /// The open path of `segments` with the normal and the twist of this one.
    fn open(&self, segments: Vec<ChainPiece>) -> SweepPath {
        SweepPath {
            chain: CurveChain::new(segments, false),
            normal: self.normal,
            twist: self.twist,
        }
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
    let edge = world.edge(p.joins[&v].any().edge);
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
fn lies_in_path_plane(s: &ChainPiece, normal: Vec3) -> bool {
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
        Curve::Surface(_) => false,
    }
}

impl Motion {
    /// The motion of the segment `s` (number `k`) of a path in the plane with the unit normal `normal`, twisted by
    /// `twist`: a translation along a line and a turn about the axis of a circle without twist, exactly the motions of
    /// a sweep without a twist; [`Motion::Along`] for every other segment that lies in the plane. A jump of the
    /// curvature at an inner knot of a NURBS segment is not checked: the knots of a NURBS curve have a multiplicity of
    /// at most degree − 2, so the curve is C2 and its curvature continuous.
    ///
    /// # Errors
    /// [`SweepError::UnsupportedPath`] for a curve out of the plane, of an intersection or on a surface, a rational
    /// NURBS curve, and a NURBS curve whose tangent cone is wider than a right angle: its tangent may turn by more than
    /// half a turn, and the side faces of one segment could then run through each other, which nothing checks.
    fn of(k: usize, s: &ChainPiece, normal: Vec3, twist: Twist) -> Result<Motion, SweepError> {
        let index = u32::try_from(k).expect("a path has fewer than 2³² segments");
        let unsupported = Err(SweepError::UnsupportedPath(index));
        match &s.curve {
            Curve::Line(_) if untwisted(twist) => {
                let (from, to) = (s.start(), s.end());
                return Ok(Motion::Translation(to - from));
            }
            Curve::Circle(circle) if untwisted(twist) => {
                let z = circle.frame().z();
                let direction = if s.reversed { -z } else { z };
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
            Curve::Surface(_) => return unsupported,
        }
        if !lies_in_path_plane(s, normal) {
            return unsupported;
        }
        let (at, to) = (s.start_parameter(), s.end_parameter());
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

    /// True if some segment sweeps a side face of `edge`: the edge lies off the axis of that segment.
    fn sweeps(&self, edge: EdgeId) -> bool {
        self.swept.iter().any(|of_segment| of_segment.contains_key(&edge))
    }

    /// True if the result holds copies of `edge` of the profile `p`: always in a solid, whose caps hold every edge;
    /// in a sheet only an edge that some segment sweeps.
    fn holds_edge(&self, p: &Profile, edge: EdgeId) -> bool {
        p.cap.is_some() || self.sweeps(edge)
    }

    /// True if the result holds copies of `vertex` of the profile `p`: always in a solid; in a sheet only a vertex
    /// with an edge the result holds ([`Plan::holds_edge`]).
    fn holds_vertex(&self, p: &Profile, vertex: VertexId) -> bool {
        let join = p.joins[&vertex];
        p.cap.is_some()
            || [join.incoming, join.outgoing]
                .into_iter()
                .flatten()
                .any(|step| self.sweeps(step.edge))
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
    let segments = path.chain.pieces();
    let mut motions = Vec::with_capacity(segments.len());
    for (k, s) in segments.iter().enumerate() {
        motions.push(Motion::of(k, s, path.normal, twist)?);
    }
    if let Some(joint) = path.chain.corner(LINEAR_RESOLUTION) {
        let joint = u32::try_from(joint).expect("a path has fewer than 2³² segments");
        return Err(SweepError::PathCorner(joint));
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
/// full turn. The gap is measured at the farthest point of the profile, the reverse of [`SweepError::TooShort`]: the
/// end faces then move by at most the minimum size anywhere, while a turn with a wider gap keeps its two end faces even
/// where they come closer than the minimum size near the axis.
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
///
/// A profile of curves must not run through a vertex on the axis of every segment between two edges that are swept
/// ([`SweepError::TouchesAxis`]): no side edge leaves that vertex, so the side faces of the two edges would share the
/// point and no edge.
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
    let plan = Plan {
        motions,
        closed,
        places,
        up: up.expect("a path has at least one segment"),
        vertices_on_axis,
        edges_on_axis,
        swept,
        smooth,
    };
    if p.cap.is_none() {
        for (v, join) in &p.joins {
            let Some((a, b)) = join.through() else {
                continue;
            };
            let on_every_axis = plan.vertices_on_axis.iter().all(|on_axis| on_axis.contains(v));
            if on_every_axis && plan.sweeps(a.edge) && plan.sweeps(b.edge) {
                return Err(SweepError::TouchesAxis(a.edge, b.edge));
            }
        }
    }
    Ok(plan)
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
        let p = sheet_profile(world, profile_body);
        translated(world, &p, vector, body, name)
    })
}

/// See [`crate::OperationsWorld::extrude_curves`].
pub(crate) fn extrude_curves(
    world: &mut World,
    curves: &CurveProfile,
    vector: Vec3,
    body: Name,
    name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<Vec<BodyId>, SweepError> {
    Trace::span(Span::Extrude, Module::Operations, || {
        let p = curves_profile(world, curves);
        let sheet = translated(world, &p, vector, body, name)?;
        Ok(sheet_bodies(world, sheet))
    })
}

/// The product of the profile `p` with the translation by `vector`: one body, a solid for a profile with a face, a
/// sheet of one shell for a profile of curves.
fn translated(
    world: &mut World,
    p: &Profile,
    vector: Vec3,
    body: Name,
    name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, SweepError> {
    product(
        world,
        p,
        vec![Motion::Translation(vector)],
        false,
        &Orbits::default(),
        body,
        name,
    )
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
    Trace::span(Span::Revolve, Module::Operations, || {
        let p = sheet_profile(world, profile_body);
        turned(world, &p, axis, angle, body, name)
    })
}

/// See [`crate::OperationsWorld::revolve_curves`].
pub(crate) fn revolve_curves(
    world: &mut World,
    curves: &CurveProfile,
    axis: &Line,
    angle: f64,
    body: Name,
    name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<Vec<BodyId>, SweepError> {
    Trace::span(Span::Revolve, Module::Operations, || {
        let p = curves_profile(world, curves);
        let sheet = turned(world, &p, axis, angle, body, name)?;
        Ok(sheet_bodies(world, sheet))
    })
}

/// The product of the profile `p` with the turn about `axis` by `angle`, a full turn where the turn leaves its ends
/// closer than the minimum size ([`closes_the_turn`]): one body, as [`translated`].
///
/// # Preconditions
/// 0 < `angle` ≤ 2π.
fn turned(
    world: &mut World,
    p: &Profile,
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
    let (angle, full) = if closes_the_turn(world, p, axis, angle) {
        (TAU, true)
    } else {
        (angle, false)
    };
    product(
        world,
        p,
        vec![Motion::Turn(*axis, angle)],
        full,
        &Orbits::default(),
        body,
        name,
    )
}

/// See [`crate::OperationsWorld::sweep`].
pub(crate) fn sweep(
    world: &mut World,
    profile_body: BodyId,
    path: &SweepPath,
    body: Name,
    name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, SweepError> {
    Trace::span(Span::Sweep, Module::Operations, || {
        let p = sheet_profile(world, profile_body);
        carried(world, &p, path, body, name)
    })
}

/// See [`crate::OperationsWorld::sweep_curves`].
pub(crate) fn sweep_curves(
    world: &mut World,
    curves: &CurveProfile,
    path: &SweepPath,
    body: Name,
    name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<Vec<BodyId>, SweepError> {
    Trace::span(Span::Sweep, Module::Operations, || {
        let p = curves_profile(world, curves);
        let sheet = carried(world, &p, path, body, name)?;
        Ok(sheet_bodies(world, sheet))
    })
}

/// The product of the profile `p` with the motions of `path`, twisted as [`twist_of`] decides: one body, as
/// [`translated`].
///
/// # Preconditions
/// The twist of the path is finite; a closed path of one circle is a full circle.
fn carried(
    world: &mut World,
    p: &Profile,
    path: &SweepPath,
    body: Name,
    name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, SweepError> {
    assert!(
        path.twist.is_finite(),
        "the twist of a path is finite, got {}",
        path.twist
    );
    let (path, twist, orbits) = twist_of(world, p, path)?;
    let motions = motions(&path, twist)?;
    if let [Motion::Turn(_, angle)] = motions[..] {
        assert!(
            !path.chain.is_closed()
                || compare_exact(angle, TAU, "an angle of a path as given: a full turn is given as 2π")
                    == Ordering::Equal,
            "a closed path of one segment is a full circle, got the angle {angle}"
        );
    }
    product(world, p, motions, path.chain.is_closed(), &orbits, body, name)
}

/// The path as it is swept and the twist of its motions, decided against the profile `p`:
/// - **No twist** where the whole angle times the reach of the profile from the start of the path is within the
///   tolerance of the profile: the rate is exactly 0, so that lines and arcs move by the translations and turns of a
///   path without twist and the result is the same.
/// - **A closed path** turns by a whole number k of turns: the angle within the tolerance at the same lever of 2π · k,
///   then exactly so, the rate 2π · k / L over the length L of the path, so that the profile meets itself at the start.
/// - **A closed path of one segment** whose profile the twist maps onto itself runs n > 1 times around, where n times
///   the angle is k whole turns ([`profile_orbits`]): the side face of an edge goes on as the side faces of the edges
///   it is turned onto, a rectangle by half a turn a band of Möbius with two side faces and two side edges, a square by
///   a quarter turn one side face on both rims of one side edge.
///
/// A closed path of one segment is swept whole, as a full turn is, with side faces between ring edges and no copy of
/// the profile.
///
/// # Errors
/// [`SweepError::TwistDoesNotClose`] for a closed path whose twist is no whole number of turns and does not map the
/// profile onto itself.
fn twist_of(world: &World, p: &Profile, path: &SweepPath) -> Result<(SweepPath, Twist, Orbits), SweepError> {
    let tol = tolerance(world, p);
    let length: f64 = path
        .chain
        .pieces()
        .iter()
        .map(|s| s.length().unwrap_or(f64::INFINITY))
        .sum();
    let start = path.chain.pieces()[0].start();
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
    if !path.chain.is_closed() {
        return Ok((path, Twist::Rate(rate), Orbits::default()));
    }
    let carried_whole = |path: &SweepPath, turns: i32| match path.chain.pieces() {
        [s] => match s.curve {
            Curve::Circle(_) => turns != 0,
            Curve::Line(_) | Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => true,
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
    let [segment] = path.chain.pieces() else {
        return Err(SweepError::TwistDoesNotClose);
    };
    // A profile is mapped onto itself at most by as many parts of a turn as it has edges.
    let (runs, turns) = (2..=p.edges.len() as u32)
        .find_map(|runs| closing(f64::from(runs)).map(|turns| (runs, turns as i32)))
        .ok_or(SweepError::TwistDoesNotClose)?;
    let twist = Twist::Turns { turns, runs };
    let (at, to) = (segment.start_parameter(), segment.end_parameter());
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

/// The product of the profile `p` with the path of `motions`: plans, asks the names of all faces, then creates the
/// vertices, edges, side edges, caps and side faces, in one body of one shell: a solid for a profile with a face (its
/// shells arranged where a closed path leaves several), a sheet for a profile of curves, without caps and without what
/// no segment moves ([`Plan::holds_edge`], [`Plan::holds_vertex`]); the caller makes bodies of its pieces
/// ([`sheet_bodies`]).
fn product(
    world: &mut World,
    p: &Profile,
    motions: Vec<Motion>,
    closed: bool,
    orbits: &Orbits,
    body: Name,
    mut name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, SweepError> {
    let plan = plan(world, p, motions, closed)?;
    let segments = plan.motions.len();
    let joints = plan.joints();
    let cell_index = |i: usize| u32::try_from(i).expect("a path has fewer than 2³² segments");
    let mut face_name = |cell: SweepCell| name(world, cell).unwrap_or_else(|| unnamed(cell));
    let caps = p.cap.as_ref().filter(|_| !plan.closed).map(|face| {
        (
            face_name(SweepCell::Cap(face.face, SweepEnd::Start)),
            face_name(SweepCell::Cap(face.face, SweepEnd::End)),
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
    let rail_names = merged_rail_names(world, p, orbits, &side_names);
    let kind = match p.cap {
        Some(_) => BodyKind::Solid,
        None => BodyKind::Sheet,
    };
    let result = world.add_body(kind, body);
    let shell = world.add_shell(result);
    let mut vertex_copy: BTreeMap<(VertexId, usize), VertexId> = BTreeMap::new();
    for &v in p.vertices.iter().filter(|&&v| plan.holds_vertex(p, v)) {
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
    let held: Vec<EdgeId> = p
        .edges
        .iter()
        .copied()
        .filter(|&e| sweep.plan.holds_edge(p, e))
        .collect();
    for e in held {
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
        let smooth = p.joins[&v].through().is_some_and(|steps| is_smooth(world, v, steps));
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
                Motion::Along(carried, _) => path_of_vertex(world, p, v, &sweep.plan.places[k], carried),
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
    if let (Some(face), Some((start_cap, end_cap))) = (&p.cap, caps) {
        let up = sweep.plan.up;
        sweep.add_cap(world, face, 0, up, start_cap);
        sweep.add_cap(world, face, segments, !up, end_cap);
    }
    for k in 0..segments {
        for &step in p.contours.iter().flatten() {
            if let Some(name) = sides.get(&(step.edge, k)) {
                sweep.add_side(world, step, k, name.clone());
            }
        }
    }
    if p.cap.is_some() && sweep.plan.closed {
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
    /// The copy of the face `face` of the profile at the joint `joint` (the start or the end of an open path), named
    /// `name`: the plane of the profile moved there, with the copies of the edges there ([`add_cap`]).
    fn add_cap(&self, world: &mut World, face: &ProfileFace, joint: usize, reversed: bool, name: Name) {
        let surface = if joint == 0 {
            face.plane.clone()
        } else {
            face.plane.transformed(&self.plan.places[joint])
        };
        add_cap(
            world,
            self.shell,
            face,
            surface,
            |lane| {
                Some(LaneSpec {
                    edge: self.edge_copy[&(lane.edge, joint)],
                    ..lane
                })
            },
            reversed,
            name,
        );
    }

    /// The side face of the edge of `step` in segment `k`, named `name`. The edge swept in the segment gives the
    /// surface and the curves of its rims and side edges in the parameter plane, exact from the construction. With
    /// `bottom` the direction of the copy at the start of the segment ([`rim_directions`]) and a, b the vertices at its
    /// start and end, the loop runs: the copy at the start in `bottom`, the side edge at b forwards, the copy at the
    /// end reversed, the side edge at a backwards; a side edge is missing where its vertex lies on the axis of a turn.
    /// A full turn has no copies, and every side edge (a ring edge) is a loop of its own; a ring edge of the profile
    /// gives two loops, its copies at both ends, or none in a full turn. The side edge of a vertex in an orbit is that
    /// of the first vertex of the orbit, its curve in the parameter plane moved back by the steps between them.
    fn add_side(&self, world: &mut World, step: Step, k: usize, name: Name) {
        let e = world.edge(step.edge);
        let edge = step.edge;
        let swept = &self.plan.swept[k][&edge];
        let joints = self.plan.joints() > 0;
        let end = self.plan.end_joint(k);
        let (bottom, top) = rim_directions(step.direction, self.plan.up);
        let motion = &self.plan.motions[k];
        let (r0, r1) = motion.rail_range();
        // The side edges run from the copy at the start of the segment to that at its end, unless they run against
        // their parameter there.
        let (ahead, back) = rail_directions(motion.rails_reversed());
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
        let loops = match (e.start(), e.end()) {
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
                    SideLoops::Between {
                        bottom: copy(k, bottom, swept.start()),
                        ahead: forwards.into_iter().collect(),
                        top: copy(end, top, swept.end()),
                        back: backwards.into_iter().collect(),
                    }
                } else {
                    SideLoops::Rails(forwards.into_iter().chain(backwards).collect())
                }
            }
            _ if joints => SideLoops::Rings {
                bottom: copy(k, bottom, swept.start()),
                top: copy(end, top, swept.end()),
            },
            _ => SideLoops::Rails(Vec::new()),
        };
        let facing = side_facing(step.direction, self.plan.up, swept);
        add_side(world, self.shell, swept, facing, loops, name);
    }
}
