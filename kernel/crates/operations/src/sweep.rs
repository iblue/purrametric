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
//! **Corners.** Where two straight segments meet at an angle, the frame turns by it about the axis across both
//! tangents, and each segment runs on, or stops short, to the plane that halves the angle (a mitre): the copies of the
//! edges of the profile at that joint lie on it, the profile moved along the tangent onto the plane, the same curves
//! from both sides, and the side edges run from mitre to mitre.
//!
//! **The dimension of the profile.** A profile with a face (the sheet of a region) gives a solid. A profile of curves
//! ([`CurveProfile`]) has the first two rows only and gives sheets: the same product without caps. What only the caps
//! hold in a solid is no part of a sheet: an edge on the axis of every segment, which sweeps no side face, and a vertex
//! left without such an edge. Each connected piece of the side faces is a sheet of its own. The side faces face as
//! those of the solid whose area lies left of the contours, so the front of a sheet lies right of its contour, seen
//! from the normal of the plane of the profile.
//!
//! **A profile that keeps its direction** ([`SweepOrientation::Kept`]) is moved by the path and not turned: a point p
//! of it runs along p + P(v) − P(0), so that every side edge is the path itself, moved, and every side face the
//! translational surface of an edge and a segment, whose two curves may change places. The copy of the profile at a
//! joint is a translate of it, whatever the path does there: a tangential joint of the path stays one of the side
//! faces, one with equal curvatures keeps those of the side faces equal, and at a corner the side faces of both
//! segments meet in that copy at an angle, without a mitre. Whether it sweeps a body is decided for the whole path at
//! once ([`kept::carry`]).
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
use std::f64::consts::{PI, TAU};

use pm_errors::{Bug, BugKind};
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::CurveImage;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    CarriedCurve, ChainPiece, Circle, Curve, CurveChain, CurveEval, FOLD_HALVINGS, Frame, JointKind, Line, NormalCone,
    PCurve, ParameterAxis, Plane, PlaneCrossing, SurfaceEval, SweepMotion, SweepSurface, Twist, Winding,
};
use pm_naming::Name;
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, DisjointSets, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Range, Transform, Vec2, Vec3,
    acos, atan2, clamp_exact, classify, compare_exact, compare_with_tolerance, larger_exact, larger_tolerance,
    largest_exact, sin_cos, smaller_exact,
};
use pm_topology::{BodyId, BodyKind, Direction, EdgeId, FaceId, LaneSpec, ShellId, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::planar::{CurveSpan, Meeting, SpanJoint, first_meeting};
use crate::product::{
    Profile, ProfileFace, SideLoops, Step, Swept, add_cap, add_side, curves_profile, is_smooth, rail_directions,
    rim_directions, sheet_bodies, sheet_profile, side_facing, tolerance,
};
use crate::profile::{CurveContour, CurveProfile, ProfilePlane};
use crate::unnamed;

mod kept;
mod sections;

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
    /// plane of the profile (along a segment between corners from mitre to mitre, the shortest travel of a point of the
    /// profile, below zero where the mitres cross within it), or the arc the point of the profile farthest from the
    /// axis describes in a turn. The measured height or arc length, with the sign of the side for a translation; for a
    /// profile of curves that stays in its plane the width of the narrowest strip its edges sweep across themselves.
    TooShort(f64),
    /// The profile lies on both sides of the axis of the turn of this segment, or, for an axis off the plane of the
    /// profile, on both sides of the line in its plane where the turn moves its points along the plane: the result
    /// would intersect itself.
    CrossesAxis(u32),
    /// The surface this edge of the profile sweeps in the turn of this segment has no type of its own (e.g. that of a
    /// curve on a surface) and it touches the axis, where the sweep surface along a circle about the axis would
    /// not be regular, or its copy on the mitre at the start of this segment has no exact form (a curve on a surface, a
    /// rational or periodic NURBS curve); or, for an extrusion of curves read over a plane, segment 0, the image of
    /// this edge along the direction is not provably regular or its fit does not reach its accuracy
    /// ([`GeometricAlgorithmsCurve::image_along`]).
    Unsupported(EdgeId, u32),
    /// The curve of this segment of the path is no motion of the profile: a curve on a surface along a straight line
    /// of its parameter plane that is no helix about its direction (a helix with another direction than its axis, a
    /// line or a circle on a cylinder), or a curve on a surface whose fit as the spine
    /// ([`GeometricAlgorithmsCurve::spine`]) does not reach its accuracy.
    UnsupportedPath(u32),
    /// The tangent of this segment runs along the direction its frame takes its binormal from, somewhere within the
    /// angular resolution: the frame by that direction is not defined there.
    TangentAlongDirection(u32),
    /// Along this segment, a helix, the turns of the profile overlap or touch: the profile spans not less than the
    /// distance of the turns in the height that the motion keeps (see [`turns_apart`]), or it reaches the axis.
    TurnsOverlap(u32),
    /// This segment carries a point of the profile backwards across the profile as it moved on, or along its plane: a
    /// part of the profile lies at or beyond the centre of curvature of the path, an oblique profile meets its own side
    /// lines, or a twist turns it faster than it moves. The result would fold over itself.
    Folds(u32),
    /// Two places of the path in these two segments, the same one twice where a segment meets itself or runs into an
    /// end of the path of its own, lie so close to each other that the profile there touches or crosses itself: the
    /// path crosses itself, or passes itself nearer than the profile is wide. The segments are one, or follow each
    /// other; where two others meet, their Faces do, which share no Edge, and the check of the Body finds it.
    MeetsItself(u32, u32),
    /// The twist of a closed path, with the turn about the path that its frames gather around it (none in a plane), is
    /// no whole number of turns: the profile does not meet itself at the start, so the path has no product with it. The
    /// caller can sweep the path cut open ([`SweepPath::opened`]) instead.
    TwistDoesNotClose,
    /// The path cannot be mitred at this joint: it runs back the way it came, or one of the segments before and after
    /// its corner is no translation (it bends or is twisted), whose sweep does not run on beyond its end on the
    /// surfaces it already has.
    PathCorner(u32),
    /// This segment sweeps the profile to the other side than the segments before it: the result would fold back on
    /// itself.
    Reverses(u32),
    /// This segment carries a profile that keeps its direction ([`SweepOrientation::Kept`]) along its own plane
    /// somewhere, or turns back through it: what it sweeps there has no thickness, or lies on what it swept before. A
    /// sheet holds there all the same where the path lies in a plane that its contours cross one way.
    AlongProfile(u32),
    /// The path is closed and the profile, which has a face, keeps its direction ([`SweepOrientation::Kept`]): the path
    /// comes back through the plane of the profile, so that what it sweeps on the way back lies on what it swept on
    /// the way out.
    ClosedPath,
    /// A contour of a profile of curves runs through a vertex that lies on the axis of every segment, between these two
    /// edges off the axis: the sheets they sweep would touch in that point alone. A solid holds there, because its caps
    /// close it around the point.
    TouchesAxis(EdgeId, EdgeId),
    /// A drafted extrusion moves this edge of the profile to nothing before the end, or backwards, and its neighbours
    /// cannot go on without it: a line or an arc no longer than the minimum size, edges that vanish in a ridge, or a
    /// corner after this edge whose two moved edges stop crossing.
    DraftCollapses(EdgeId),
    /// A drafted extrusion moves these two edges of the profile onto each other: at the end their moved copies meet
    /// elsewhere than at a corner between them.
    DraftCrosses(EdgeId, EdgeId),
    /// An extrusion of a profile of curves, or a sweep that keeps its direction, would sweep a sheet through itself: a
    /// contour carried out of its plane crosses or touches itself, or two points of a contour read over the plane
    /// across the direction lie on one line along it within the length. The two edges of the contour there, the same
    /// one twice where an edge meets itself.
    CrossesItself(EdgeId, EdgeId),
}

/// How the profile moves along the path of a sweep.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SweepOrientation {
    /// It turns with the path: its frame follows the tangent, about which the twist turns it.
    #[default]
    FollowsPath,
    /// It keeps its direction in space: every point of it moves by the way the path has come, a translation. The
    /// directions of the frames and the twist of the path mean nothing then.
    Kept,
}

/// The path of a sweep: a chain of segments in the direction of travel ([`CurveChain`]), each beginning where the one
/// before ends; a line moves the profile along it, a circle turns it about its axis, any other curve carries it along.
/// A closed chain returns to its start: no caps. The segments may lie in different planes: each carries what lies at
/// its start with its own frame, the frame by the direction of the segment ([`pm_geometry::SweepMotion::new`]) or,
/// for a segment without a direction, the frame that does not turn about the tangent
/// ([`pm_geometry::SweepMotion::minimizing`]), which in a plane is the frame of the plane.
///
/// The curve of every segment is its spine ([`GeometricAlgorithmsCurve::spine`]): the curve itself where it has its
/// fourth and fifth derivatives in closed form, which the frame that carries the profile needs, and otherwise (a curve
/// on a surface without them) its fit in space with the point and the tangent of the curve at both ends. The sweep
/// builds every Face, Edge and Vertex on the spines, so they agree with each other exactly, and lie within the
/// deviation of a fit, below the linear resolution and so within the tolerance of every Edge and Vertex, of the curve
/// given; a point of a profile that turns with the path moves, at a distance from it, as well by that distance times
/// the angle by which the frame of a fit turns away from that of the curve, a deviation of the shape alone.
///
/// Invariant: every segment is its spine; consecutive segments meet within the linear resolution, and for a closed path
/// the last ends where the first begins; a closed path of one segment is a curve periodic over its range;
/// `directions` has an entry per segment, a unit vector or none; `twist` is finite. Established by [`SweepPath::new`]
/// and [`SweepPath::planar`], which take the spines of the chain given; a path built from its fields holds it by its
/// builder. A segment whose tangent runs along its direction somewhere is refused by the sweep
/// ([`SweepError::TangentAlongDirection`]), and so is a helix with another direction than its axis
/// ([`SweepError::UnsupportedPath`]).
#[derive(Clone, Debug, PartialEq)]
pub struct SweepPath {
    /// The segments in the direction of travel.
    pub chain: CurveChain,
    /// Per segment the direction the frame that carries the profile along it takes its binormal from: for a piece in a
    /// plane the unit normal of its plane, the binormal itself; for a line any normal of it, which gives the same
    /// motion; for a helix its axis; for a curve in space one the caller chooses. None for the frame that does not turn
    /// about the tangent, which in a plane is the frame of the plane.
    pub directions: Vec<Option<Vec3>>,
    /// The twist in radians per length of the path: the profile turns about the tangent by this much per unit of arc
    /// length, counterclockwise looking against the direction of travel for a positive twist.
    pub twist: f64,
    /// Whether the profile turns with the path or keeps its direction.
    pub orientation: SweepOrientation,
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
    /// The path along `chain` with the frames by `directions`, twisted by the rate `twist`: every segment its spine
    /// ([`GeometricAlgorithmsChain::spines`]), the one rule by which a sweep takes the curves it is given.
    ///
    /// # Parameters
    /// - `chain`: the segments in the direction of travel.
    /// - `directions`: per segment the direction its frame takes its binormal from, or none
    ///   ([`SweepPath::directions`]).
    /// - `twist`: the twist in radians per length of the path.
    ///
    /// # Returns
    /// The path.
    ///
    /// # Preconditions
    /// Those of the invariant of [`SweepPath`] but the spines, for `chain`; `directions` has an entry per segment.
    ///
    /// # Errors
    /// [`SweepError::UnsupportedPath`] for a segment whose fit does not reach its accuracy.
    ///
    /// # Cost
    /// A clone of every curve and per curve without its higher derivatives in closed form its fit
    /// ([`GeometricAlgorithmsCurve::spine`]).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
    /// use pm_numerics::Vec3;
    /// use pm_operations::SweepPath;
    ///
    /// // A line is its own spine: the path holds it as it is.
    /// let line = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), 0.0, 5.0, false);
    /// let chain = CurveChain::new(vec![line], false);
    /// let path = SweepPath::new(chain.clone(), vec![Some(Vec3::X)], 0.0).expect("a line");
    /// assert_eq!(path.chain, chain);
    /// ```
    pub fn new(chain: CurveChain, directions: Vec<Option<Vec3>>, twist: f64) -> Result<SweepPath, SweepError> {
        assert!(
            directions.len() == chain.pieces().len(),
            "a path has a direction or none per segment, got {} for {} segments",
            directions.len(),
            chain.pieces().len()
        );
        let unsupported = |k: usize| SweepError::UnsupportedPath(u32::try_from(k).expect("fewer than 2³² segments"));
        Ok(SweepPath {
            chain: chain.spines().map_err(unsupported)?,
            directions,
            twist,
            orientation: SweepOrientation::FollowsPath,
        })
    }

    /// The path along `chain` that moves the profile without turning it ([`SweepOrientation::Kept`]), every segment its
    /// spine as in [`SweepPath::new`]: a profile C and a path P sweep C + P, the translational surface. No segment
    /// needs a direction, and a corner no mitre: the profile there is the same copy for the segments on both sides.
    ///
    /// # Preconditions
    /// Those of [`SweepPath::new`] for `chain`.
    ///
    /// # Errors
    /// Those of [`SweepPath::new`].
    ///
    /// # Cost
    /// That of [`SweepPath::new`].
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame};
    /// use pm_numerics::Vec3;
    /// use pm_operations::SweepPath;
    ///
    /// // A quarter of a circle carries every point by the same way, whatever lies at its start.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let quarter = ChainPiece::new(Curve::Circle(Circle::new(frame, 2.0)), 0.0, FRAC_PI_2, false);
    /// let path = SweepPath::kept(CurveChain::new(vec![quarter], false)).expect("an arc");
    /// let moved = path.place_at(0, FRAC_PI_2).expect("an open path").apply_point(Vec3::new(7.0, 0.0, 1.0));
    /// assert!(moved.dist(Vec3::new(5.0, 2.0, 1.0)) < 1e-12);
    /// ```
    pub fn kept(chain: CurveChain) -> Result<SweepPath, SweepError> {
        let directions = vec![None; chain.pieces().len()];
        Ok(SweepPath {
            orientation: SweepOrientation::Kept,
            ..SweepPath::new(chain, directions, 0.0)?
        })
    }

    /// The path of `chain` in the plane with the unit normal `normal`, twisted by the rate `twist`: every segment with
    /// that normal as its direction ([`SweepPath::new`]).
    ///
    /// # Preconditions
    /// Those of [`SweepPath::new`].
    ///
    /// # Errors
    /// Those of [`SweepPath::new`].
    ///
    /// # Cost
    /// That of [`SweepPath::new`].
    pub fn planar(chain: CurveChain, normal: Vec3, twist: f64) -> Result<SweepPath, SweepError> {
        let directions = vec![Some(normal); chain.pieces().len()];
        SweepPath::new(chain, directions, twist)
    }

    /// The closed path cut open, for a twist that does not close it: the same way with the same rate, from the
    /// parameter `t` of the segment `segment` once around to the same point, or from the start of the path for None.
    /// Returns the open path and, per segment, the segment of this path it comes from: a segment cut at `t` gives its
    /// part after `t` first and its part before `t` last, a `t` at an end of a segment (the same parameter) cuts between
    /// two segments, and a lone closed segment stays one segment, whose range starts at `t` and may run beyond that of
    /// its curve.
    ///
    /// # Preconditions
    /// The path is closed; `segment` is below the number of segments; `t` lies in the range of the segment; a lone
    /// segment is a curve periodic in its parameter (a circle, an ellipse, a periodic NURBS curve).
    ///
    /// # Cost
    /// O(segments), a clone of every curve.
    pub fn opened(&self, at: Option<(usize, f64)>) -> (SweepPath, Vec<usize>) {
        let (chain, origin) = self.chain.opened(at);
        let path = SweepPath {
            chain,
            directions: origin.iter().map(|&k| self.directions[k]).collect(),
            twist: self.twist,
            orientation: self.orientation,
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
        let (first_segments, second_segments): (Vec<usize>, Vec<usize>) = ((0..=k).collect(), (k..n).collect());
        Ok([
            SweepPiece {
                place: Transform::IDENTITY,
                path: self.open(before, &first_segments),
                segments: first_segments,
            },
            SweepPiece {
                place: self.place_at(k, segments[k].middle())?,
                path: self.open(after, &second_segments),
                segments: second_segments,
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
            path: self.open(vec![segments[from].halves().1, segments[to].halves().0], &[from, to]),
            segments: vec![from, to],
        };
        let mut pieces = Vec::with_capacity(n + 1);
        if !self.chain.is_closed() {
            pieces.push(SweepPiece {
                place: Transform::IDENTITY,
                path: self.open(vec![segments[0].halves().0], &[0]),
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
                path: self.open(vec![segments[n - 1].halves().1], &[n - 1]),
                segments: vec![n - 1],
            });
        }
        Ok(pieces)
    }

    /// The rigid motion that carries what lies at the start of the path to the point at the parameter `t` of the
    /// segment `segment`, along the path, turned at every corner on the way ([`SweepPath::mitres`]): whoever has a
    /// profile there and wants it swept along the whole path moves it back to the start by the inverse. With the
    /// twist of the path as given: the sweep itself drops a twist below the tolerance of its profile, which moves the
    /// place by less than that.
    ///
    /// # Preconditions
    /// `segment` is below the number of segments, `t` lies in its range.
    ///
    /// # Errors
    /// [`SweepError::UnsupportedPath`] for a segment up to `segment` that is no motion of the profile (see
    /// [`SweepError::UnsupportedPath`]); [`SweepError::PathCorner`] for a joint up to `segment` where the path runs
    /// back.
    ///
    /// # Cost
    /// O(segments), one allocation for the corners.
    pub fn place_at(&self, segment: usize, t: f64) -> Result<Transform, SweepError> {
        let motion = |k: usize, s: &ChainPiece| self.motion(k, s, Twist::Rate(self.twist));
        let segments = self.chain.pieces();
        let mitres = self.mitres()?;
        let mut place = Transform::IDENTITY;
        for (k, s) in segments[..segment].iter().enumerate() {
            place = place.then(&motion(k, s)?.transform());
            if let Some(mitre) = &mitres[k + 1] {
                place = place.then(&mitre.turn);
            }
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

    /// The motion of `s`, the segment `segment` of the path or a part of it, twisted by `twist` ([`Motion::of`]), or
    /// without turning the profile ([`Motion::kept`]), as the orientation of the path has it.
    ///
    /// # Errors
    /// Those of [`Motion::of`]; none for a profile that keeps its direction.
    fn motion(&self, segment: usize, s: &ChainPiece, twist: Twist) -> Result<Motion, SweepError> {
        match self.orientation {
            SweepOrientation::FollowsPath => Motion::of(segment, s, self.directions[segment], twist),
            SweepOrientation::Kept => Ok(Motion::kept(s)),
        }
    }

    /// Per joint of the path (one more than the segments for an open path, as many for a closed one) its corner, if
    /// the segments meet there at an angle ([`JointKind::Corner`] with the linear resolution as the tolerance of the
    /// chain, the rule for directions the kernel decides with everywhere): the frame turns about the axis t₁ × t₂
    /// through the corner by the angle between the tangent t₁ of the segment before at its end and the tangent t₂ of
    /// the segment after at its start, and both segments meet on the plane through the corner that halves that angle,
    /// with the normal t₁ + t₂, which the reflection in it maps the side lines of one segment onto those of the other.
    /// None at a tangential joint and at the ends of an open path, and at every joint for a profile that keeps its
    /// direction, which does not turn at a corner.
    ///
    /// # Errors
    /// [`SweepError::PathCorner`] where the path runs back the way it came ([`JointKind::Reversal`]): no plane halves
    /// the angle, and what the segment after sweeps lies on what the one before swept.
    ///
    /// # Cost
    /// Per joint two derivatives and the lengths of two segments.
    fn mitres(&self) -> Result<Vec<Option<Mitre>>, SweepError> {
        let segments = self.chain.pieces();
        let n = segments.len();
        let closed = self.chain.is_closed();
        let joints = if closed { n } else { n + 1 };
        let mut mitres = Vec::with_capacity(joints);
        for j in 0..joints {
            let interior = if closed { n > 1 } else { j > 0 && j < n };
            if !interior {
                mitres.push(None);
                continue;
            }
            let index = u32::try_from(j).expect("a path has fewer than 2³² segments");
            match self.chain.joint(j, LINEAR_RESOLUTION) {
                JointKind::Tangent => mitres.push(None),
                JointKind::Reversal => return Err(SweepError::PathCorner(index)),
                JointKind::Corner if self.orientation == SweepOrientation::Kept => mitres.push(None),
                JointKind::Corner => {
                    let (before, after) = (&segments[(j + n - 1) % n], &segments[j]);
                    let behind = before
                        .tangent_at(before.end_parameter())
                        .normalized()
                        .expect("a path has a tangent everywhere");
                    let ahead = after
                        .tangent_at(after.start_parameter())
                        .normalized()
                        .expect("a path has a tangent everywhere");
                    let corner = after.start();
                    let axis = behind.cross(ahead);
                    let frame = Frame::new(corner, behind + ahead, axis)
                        .expect("the tangents at a corner are neither parallel nor opposite");
                    mitres.push(Some(Mitre {
                        plane: Plane::new(frame),
                        turn: Transform::from_rotation_about(corner, axis, behind.angle(ahead)),
                        ahead,
                    }));
                }
            }
        }
        Ok(mitres)
    }

    /// The path with the least twist added that brings the profile back unturned by the frames of a closed path: the
    /// angle they gather around it ([`SweepPath::holonomy`], in (−π, π]) taken away evenly over its length, so that the
    /// path closes where its own twist makes whole turns. A turn within the angular resolution is none (a path in a
    /// plane, whose frames turn about its normal alone), and so is every turn of a path with a corner, which takes no
    /// twist at all: its mitres join straight pieces without twist only ([`SweepError::PathCorner`]). An open path is
    /// returned as it is, and so is one along which the profile keeps its direction.
    ///
    /// # Errors
    /// Those of [`SweepPath::holonomy`] for a closed path.
    ///
    /// # Cost
    /// For a closed path the motions of all segments and the corners, O(segments); a clone of every curve.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame};
    /// use pm_numerics::Vec3;
    /// use pm_operations::SweepPath;
    ///
    /// // A circle in a plane: its frames turn about its normal alone and come back as they left.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let ring = ChainPiece::new(Curve::Circle(Circle::new(frame, 2.0)), 0.0, TAU, false);
    /// let path = SweepPath::planar(CurveChain::new(vec![ring], true), Vec3::Z, 0.0).expect("a circle");
    /// assert_eq!(path.frames_closed().expect("a circle").twist, 0.0);
    /// ```
    pub fn frames_closed(&self) -> Result<SweepPath, SweepError> {
        let turns = self.orientation == SweepOrientation::FollowsPath;
        if !turns || !self.chain.is_closed() || self.mitres()?.iter().any(Option::is_some) {
            return Ok(self.clone());
        }
        let turned = self.holonomy()?;
        // The angle against the angular resolution: within it the frames come back as they left.
        match classify(turned, ANGULAR_RESOLUTION) {
            Comparison::Within => return Ok(self.clone()),
            Comparison::Less | Comparison::Greater => {}
        }
        let length: f64 = self
            .chain
            .pieces()
            .iter()
            .map(|s| {
                s.length()
                    .expect("a segment of a path is regular, so the quadrature of its speed converges")
            })
            .sum();
        Ok(SweepPath {
            twist: self.twist - turned / length,
            ..self.clone()
        })
    }

    /// The angle by which a profile carried once around the closed path without twist comes back turned about the
    /// tangent at its start (the motions of its segments and the turns at its corners, [`SweepPath::place_at`]), in
    /// the sense of the twist, in (−π, π]: 0 within the rounding for a path in a plane, whose frames turn about its
    /// normal alone; in space the turn about the path that the frames of segments in different planes, the turns at
    /// corners about different axes and the frame that does not turn about the tangent gather as they go round.
    ///
    /// # Preconditions
    /// The path is closed.
    ///
    /// # Errors
    /// Those of [`SweepPath::place_at`] at the end of the last segment, and [`SweepError::PathCorner`] where the path
    /// runs back at its start.
    ///
    /// # Cost
    /// The motions of all segments and the corners, O(segments).
    fn holonomy(&self) -> Result<f64, SweepError> {
        assert!(self.chain.is_closed(), "only a closed path comes back to its start");
        let segments = self.chain.pieces();
        let last = segments.len() - 1;
        let untwisted = SweepPath {
            twist: 0.0,
            ..self.clone()
        };
        let mut around = untwisted.place_at(last, segments[last].end_parameter())?;
        if let Some(corner) = &self.mitres()?[0] {
            around = around.then(&corner.turn);
        }
        let first = &segments[0];
        let tangent = first
            .tangent_at(first.start_parameter())
            .normalized()
            .expect("a path has a tangent everywhere");
        let across = tangent.any_perpendicular();
        let turned = around.apply_vector(across);
        Ok(across.angle_about(turned, tangent))
    }

    /// The open path of `segments`, from the segments `origin` of this one, with their directions, the twist and the
    /// orientation of this one.
    fn open(&self, segments: Vec<ChainPiece>, origin: &[usize]) -> SweepPath {
        SweepPath {
            chain: CurveChain::new(segments, false),
            directions: origin.iter().map(|&k| self.directions[k]).collect(),
            twist: self.twist,
            orientation: self.orientation,
        }
    }
}

/// A corner of the path ([`SweepPath::mitres`]).
///
/// Invariant: `plane` passes through the corner with the normal along t₁ + t₂ of the unit tangents before and after
/// it; `turn` is the rotation about t₁ × t₂ through the corner that maps t₁ onto t₂; `ahead` is t₂. Established by
/// [`SweepPath::mitres`].
///
/// # Cost
/// A plane, a transform and a vector, about 250 bytes.
#[derive(Clone, Debug)]
struct Mitre {
    /// The plane that halves the angle of the corner, on which the segments on both sides meet.
    plane: Plane,
    /// The turn of the frame at the corner.
    turn: Transform,
    /// The unit tangent of the segment after the corner at its start, along which the profile there moves onto the
    /// plane.
    ahead: Vec3,
}

impl Mitre {
    /// The point `at` of the profile at the start of the segment after the corner, moved along its tangent onto the
    /// plane of the corner: where its side edges on both sides meet.
    fn point(&self, at: Vec3) -> Vec3 {
        at + self.ahead * self.plane.distance_along(at, self.ahead)
    }

    /// The gradient of the distance of a point along `direction` to the plane of the corner: −m / (direction · m) with
    /// the normal m of the plane.
    ///
    /// # Preconditions
    /// `direction` does not run along the plane.
    fn gradient_along(&self, direction: Vec3) -> Vec3 {
        let normal = self.plane.frame().z();
        normal * (-1.0 / direction.dot(normal))
    }
}

/// One segment of the path as the motion of the profile.
#[derive(Clone, Debug, PartialEq)]
enum Motion {
    /// Moved by the vector.
    Translation(Vec3),
    /// Turned about the axis by the angle in (0, 2π] (counterclockwise looking against the direction of the axis).
    Turn(Line, f64),
    /// Carried along a piece of a curve and turned with it, or not ([`SweepMotion::follows`]): the motion of a sweep
    /// from the parameter of the curve where the segment starts (its `at`) to the parameter where it ends. Every
    /// segment that is no translation or turn without twist: a line or an arc with twist, an ellipse or a NURBS curve
    /// with or without; for a profile that keeps its direction every segment that is no line.
    Along(Box<SweepMotion>, f64),
}

/// The pieces each edge of the profile is cut into to bound the span of the profile in the height a screw keeps from
/// the boxes of the pieces ([`turns_apart`]): the bound exceeds the span by about the reach of a box, 1/64 of the edge,
/// as a box of a smooth piece is about as large as the piece. Depends on nothing else.
const SCREW_EDGE_PIECES: usize = 64;

/// The winding of a motion along a helix on a cylinder or a cone ([`SurfaceCurve::winding`]); none for every other
/// spine.
fn helix_of(motion: &SweepMotion) -> Option<Winding> {
    let Curve::Surface(curve) = motion.spine() else {
        return None;
    };
    curve.winding()
}

/// Whether the turns of the sweep of the profile `p` (moved by `place`) along a helix with the winding `helix`, the
/// spine of `motion` from the parameter `from` to `to`, stay apart.
///
/// Seen from axes that turn with the helix about its axis (radial, tangential, along the axis), the frame of the
/// motion moves along the generator of the cone the helix runs on, by c · (tan α, 1) per radian in (r, h), r the
/// distance from the axis, h the height along it, c the rise per radian and α the half angle (0 on a cylinder, where the
/// motion is a screw). So every point keeps g = h · cos α + r · sin α − c / cos α · φ, φ its angle about the axis,
/// continuous over the profile, and two points of the profile meet only where their g differ by whole turns,
/// 2π · |c| / cos α apart. On a cone the frame also tilts against the turning axes as the radius grows, monotonically
/// along the helix: a point leaves its place by at most the reach of the profile from the spine times the angle by
/// which the frame turns between the ends of the segment, which changes its g by at most that times
/// 1 + |c| / (cos α · r_min), r_min the least distance of the profile from the axis; 0 on a cylinder. The turns stay
/// apart where the span of the profile in g and twice that drift fall short of the distance of the turns, and wherever
/// the helix and the angle the profile spans make less than a turn: nothing comes round to the profile. The span is
/// bounded from the boxes of the edges of the profile in the frame of the axis, each edge cut into
/// [`SCREW_EDGE_PIECES`] pieces: conservative, it takes a profile whose parts lie at different distances from the axis
/// and would pass each other as overlapping. False also for a profile that reaches the axis within `tol` or round its
/// back, which has no continuous angle.
///
/// # Cost
/// A box per piece of every edge of the profile.
fn turns_apart(
    world: &World,
    p: &Profile,
    place: &Transform,
    motion: &SweepMotion,
    helix: Winding,
    (from, to): (f64, f64),
    tol: f64,
) -> bool {
    let frame = Frame::new(helix.origin, helix.axis, helix.axis.any_perpendicular()).expect("a unit axis");
    let local = frame.to_world().inverse();
    let (sine, cosine) = sin_cos(helix.half_angle);
    // The rise per radian along the generator, over its height.
    let along = helix.rise / helix.rate / cosine;
    let apart = (along * TAU).abs();
    let first = world.edge(p.edges[0]);
    let start = local.apply_point(place.apply_point(first.curve().eval(first.t0())));
    let reference = atan2(start.y, start.x);
    let (sin_ref, cos_ref) = sin_cos(reference);
    // The angle of a point of the plane of the axis from the reference, in (−π, π].
    let angle = |x: f64, y: f64| atan2(y * cos_ref - x * sin_ref, x * cos_ref + y * sin_ref);
    // Whether a range of a coordinate reaches 0 within the tolerance.
    let reaches_zero = |lo: f64, hi: f64| {
        compare_with_tolerance(lo, 0.0, tol) != Comparison::Greater
            && compare_with_tolerance(hi, 0.0, tol) != Comparison::Less
    };
    let spine_start = local.apply_point(motion.spine().eval(from));
    let (mut g_range, mut angles): (Option<Range>, Option<Range>) = (None, None);
    let (mut nearest, mut reach) = (f64::INFINITY, 0.0);
    for &e in &p.edges {
        let edge = world.edge(e);
        let curve = edge.curve().transformed(place).transformed(&local);
        let (t0, t1) = (edge.t0(), edge.t1());
        for k in 0..SCREW_EDGE_PIECES {
            let at = |i: usize| t0 + (t1 - t0) * i as f64 / SCREW_EDGE_PIECES as f64;
            let b = curve.bounding_box(at(k), at(k + 1));
            let (xs, ys) = (Range::new(b.min.x, b.max.x), Range::new(b.min.y, b.max.y));
            if reaches_zero(xs.lo(), xs.hi()) && reaches_zero(ys.lo(), ys.hi()) {
                return false;
            }
            let corners = [
                (b.min.x, b.min.y),
                (b.max.x, b.min.y),
                (b.min.x, b.max.y),
                (b.max.x, b.max.y),
            ];
            let piece = Range::hull(corners.map(|(x, y)| angle(x, y))).expect("four corners");
            // A box beside the axis spans less than half a turn; more is one across the back, where the angle jumps.
            match compare_with_tolerance(piece.hi() - piece.lo(), PI, ANGULAR_RESOLUTION) {
                Comparison::Less => {}
                Comparison::Within | Comparison::Greater => return false,
            }
            // The distance from the axis: least at the point of the rectangle nearest to it, largest at a corner.
            let nearest_x = clamp_exact(
                0.0,
                xs.lo(),
                xs.hi(),
                "0 held to a range of coordinates; a tie is 0 itself",
            );
            let nearest_y = clamp_exact(
                0.0,
                ys.lo(),
                ys.hi(),
                "0 held to a range of coordinates; a tie is 0 itself",
            );
            let radii = Range::new(
                Vec2::new(nearest_x, nearest_y).length(),
                largest_exact(
                    corners.map(|(x, y)| Vec2::new(x, y).length()),
                    0.0,
                    "the distances of four corners, the largest of which bounds the rectangle; a tie changes nothing",
                ),
            );
            nearest = smaller_exact(
                nearest,
                radii.lo(),
                "two distances, the smaller bounds; a tie changes nothing",
            );
            for corner in b.corners() {
                reach = larger_exact(
                    reach,
                    corner.dist(spine_start),
                    "two distances, the larger bounds; a tie changes nothing",
                );
            }
            let g = Range::new(b.min.z, b.max.z)
                .scaled(cosine)
                .plus(radii.scaled(sine))
                .minus(piece.scaled(along));
            g_range = Some(g_range.map_or(g, |r| r.union(g)));
            angles = Some(angles.map_or(piece, |r| r.union(piece)));
        }
    }
    let (Some(g), Some(angles)) = (g_range, angles) else {
        return true;
    };
    let turn = helix.rate.abs() * (to - from).abs() + (angles.hi() - angles.lo());
    match compare_with_tolerance(turn, TAU, ANGULAR_RESOLUTION) {
        Comparison::Less => return true,
        Comparison::Within | Comparison::Greater => {}
    }
    let tilt = tilt_between(motion, &local, from, to);
    let drift = reach * tilt * (1.0 + along.abs() / nearest);
    match compare_with_tolerance(g.hi() - g.lo() + 2.0 * drift, apart, tol) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    }
}

/// The angle by which the frame of `motion` turns between the parameters `a` and `b` of its spine as seen from axes
/// that turn with the spine about the axis of its helix (radial, tangential, along the axis; `local` carries the world
/// into a frame whose z is that axis): the angle of the rotation between the two frames written in those axes,
/// arccos((tr R − 1) / 2). 0 on a cylinder, where the tangent keeps its place against the turning axes.
fn tilt_between(motion: &SweepMotion, local: &Transform, a: f64, b: f64) -> f64 {
    let frame_at = |v: f64| {
        let spine = motion.spine();
        let p = local.apply_point(spine.eval(v));
        let tangent = spine.derivative(v).normalized().expect("a helix has a tangent");
        let (normal, binormal) = motion.axes(v, tangent);
        let radial = Vec3::new(p.x, p.y, 0.0)
            .normalized()
            .expect("a helix lies off its axis");
        let around = Vec3::Z.cross(radial);
        let turning = |w: Vec3| {
            let w = local.apply_vector(w);
            Vec3::new(w.dot(radial), w.dot(around), w.dot(Vec3::Z))
        };
        [turning(normal), turning(binormal), turning(tangent)]
    };
    let ([n0, b0, t0], [n1, b1, t1]) = (frame_at(a), frame_at(b));
    let trace = n0.dot(n1) + b0.dot(b1) + t0.dot(t1);
    acos(clamp_exact(
        (trace - 1.0) / 2.0,
        -1.0,
        1.0,
        "a cosine from rounded products, held to its range; a tie is the bound itself",
    ))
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

/// The side to which `motion`, run up to `to` in the direction `forward` (1 along the parameter of its spine, −1
/// against it), carries every point of the edges `edges` of the profile `p` (moved by `place`) through the plane of the
/// profile, decided by [`SweepMotion::plane_crossing`] on the curves of the edges: true if forward, false if backward,
/// none where the surface would fold over itself or no point leaves the plane (a profile that moves only along its plane
/// sweeps nothing). `analytic` tells which edges have a surface that stays regular where its points move along the
/// plane.
#[allow(
    clippy::too_many_arguments,
    reason = "the profile and its edges asked about, the motion as placed and run, which surfaces stay regular, and \
              the tolerance"
)]
fn forward_side(
    world: &World,
    p: &Profile,
    edges: &[EdgeId],
    place: &Transform,
    motion: &SweepMotion,
    (to, forward): (f64, f64),
    analytic: impl Fn(EdgeId) -> bool,
    tol: f64,
) -> Option<bool> {
    let curves: Vec<CarriedCurve> = edges
        .iter()
        .map(|&e| {
            let edge = world.edge(e);
            CarriedCurve {
                curve: edge.curve().transformed(place),
                t0: edge.t0(),
                t1: edge.t1(),
                analytic: analytic(e),
            }
        })
        .collect();
    match motion.plane_crossing(&curves, place.apply_vector(p.normal), (to, forward), None, tol) {
        PlaneCrossing::Forward => Some(true),
        PlaneCrossing::Backward => Some(false),
        PlaneCrossing::Along | PlaneCrossing::Folds => None,
    }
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
    let surface = SweepSurface::along(edge.curve().transformed(place), motion.clone());
    surface
        .parameter_line(ParameterAxis::V, t)
        .expect("a point carried along a curve moves: only a turn without twist keeps a point on its axis")
}

/// The motion of a sweep along the curve of `s` from its parameter `at`, twisted by `twist`, with the frame by
/// `direction` ([`SweepMotion::new`]) or, without one, the frame that does not turn about the tangent
/// ([`SweepMotion::minimizing`], over the range of `s`); none where that has none, along a spline that turns round in a
/// cusp but for the linear resolution.
///
/// # Preconditions
/// Those of the constructor taken.
fn carrying(s: &ChainPiece, direction: Option<Vec3>, at: f64, twist: Twist) -> Option<SweepMotion> {
    match direction {
        Some(d) => Some(SweepMotion::new(s.curve.clone(), d, at, twist)),
        None => SweepMotion::minimizing(s.curve.clone(), (s.t0, s.t1), at, twist),
    }
}

/// True if the twist is none at all: a rate of exactly 0 or no whole turn.
fn untwisted(twist: Twist) -> bool {
    match twist {
        Twist::Rate(r) => compare_exact(r, 0.0, "a rate decided beforehand: exactly 0 is no twist") == Ordering::Equal,
        Twist::Turns { turns, .. } => turns == 0,
    }
}

/// The winding of the curve of `s` where it is a helix on a cylinder or a cone about `direction` (its axis parallel to
/// the direction within the angular resolution, as the frame of the motion is built from the tangent and the
/// direction); none for every other curve and without a direction.
fn helix_about(s: &ChainPiece, direction: Option<Vec3>) -> Option<Winding> {
    let (Curve::Surface(curve), Some(direction)) = (&s.curve, direction) else {
        return None;
    };
    let winding = curve.winding()?;
    winding
        .axis
        .is_parallel_within(direction, 1.0, ANGULAR_RESOLUTION)
        .then_some(winding)
}

impl Motion {
    /// The motion of the segment `s` (number `k`) of a path with the unit direction `direction`, twisted by `twist`: the
    /// frame by the direction ([`SweepMotion::new`]), or without one the frame that does not turn about the tangent
    /// ([`SweepMotion::minimizing`]), as [`Motion::Along`]. Its exact forms without twist: a translation along a line,
    /// whose frame does not turn whatever the direction, and a turn about the axis of a circle whose frame is that of
    /// its plane ([`SweepMotion::lies_across`]). A helix on a cylinder or a cone is carried only about its own axis
    /// ([`helix_about`]), the screw whose turns the plan proves apart ([`turns_apart`]). A jump of the curvature at an
    /// inner knot of a NURBS segment is not checked: the knots of a NURBS curve have a multiplicity of at most
    /// degree − 2, so the curve is C2 and its curvature continuous.
    ///
    /// # Errors
    /// [`SweepError::UnsupportedPath`] for a curve on a surface that is no helix about the direction (a helix without
    /// its axis as the direction, a line or a circle on a cylinder; a spine has no other curve on a surface).
    /// [`SweepError::TangentAlongDirection`] for a segment other than a line without twist whose tangent runs along the
    /// direction somewhere ([`CurveEval::tangent_along`]), where its frame is not defined. [`SweepError::Folds`] for
    /// one that turns round in a cusp but for the linear resolution.
    fn of(k: usize, s: &ChainPiece, direction: Option<Vec3>, twist: Twist) -> Result<Motion, SweepError> {
        let index = u32::try_from(k).expect("a path has fewer than 2³² segments");
        match &s.curve {
            Curve::Line(_) if untwisted(twist) => {
                let (from, to) = (s.start(), s.end());
                return Ok(Motion::Translation(to - from));
            }
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) => {}
            Curve::Surface(_) => {
                if helix_about(s, direction).is_none() {
                    return Err(SweepError::UnsupportedPath(index));
                }
            }
        }
        if let Some(d) = direction
            && s.curve.tangent_along(d, s.t0, s.t1).is_some()
        {
            return Err(SweepError::TangentAlongDirection(index));
        }
        let (at, to) = (s.start_parameter(), s.end_parameter());
        // A cusp has its centre of curvature on the path, where every profile folds.
        let motion = carrying(s, direction, at, twist).ok_or(SweepError::Folds(index))?;
        if let Curve::Circle(circle) = &s.curve
            && untwisted(twist)
            && motion.lies_across()
        {
            let z = circle.frame().z();
            let axis = if s.reversed { -z } else { z };
            return Ok(Motion::Turn(Line::new(circle.frame().origin(), axis), s.t1 - s.t0));
        }
        // A profile that the twist maps onto itself runs on around the closed path until it meets itself.
        let to = match twist {
            Twist::Turns { runs, .. } => at + (to - at) * f64::from(runs),
            Twist::Rate(_) => to,
        };
        Ok(Motion::Along(Box::new(motion), to))
    }

    /// The motion of the segment `s` that carries the profile without turning it: a translation along a line, along
    /// every other curve [`Motion::Along`] with [`SweepMotion::translating`].
    fn kept(s: &ChainPiece) -> Motion {
        if let Curve::Line(_) = &s.curve {
            return Motion::Translation(s.end() - s.start());
        }
        let motion = SweepMotion::translating(s.curve.clone(), s.start_parameter());
        Motion::Along(Box::new(motion), s.end_parameter())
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
                let range = Range::spanning(motion.at(), *to);
                (range.lo(), range.hi())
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

/// The copy of an edge of the profile on the plane of a corner ([`Mitre`]): the edge as it starts the segment after the
/// corner, moved along its tangent onto the plane ([`Curve::projected_along`]), with its curves on the side faces of
/// both segments.
///
/// Invariant: `range` is the range of the edge mapped into the parameter of `curve`; `before` and `after` lie on the
/// surfaces of the edge in the segments before and after the corner at the points of `curve`, in its parameter.
/// Established by [`plan`].
struct MitreCopy {
    /// The curve of the copy.
    curve: Curve,
    /// Its range.
    range: (f64, f64),
    /// Its curve in the parameter plane of the side surface of the segment before the corner.
    before: PCurve,
    /// Its curve in the parameter plane of the side surface of the segment after the corner.
    after: PCurve,
}

/// Everything decided about the sweep before anything is created: the motions, where the profile lies at every
/// joint, which objects of the profile lie on the axis of a turn, the surfaces of the side faces and the copies on the
/// corners.
struct Plan {
    motions: Vec<Motion>,
    closed: bool,
    /// The profile at the start of segment k is the profile moved by `places[k]`, turned at a corner before it;
    /// `places[0]` is the identity. One more than the segments, also for a closed path, whose last place maps back
    /// onto the first.
    places: Vec<Transform>,
    /// Per joint its corner, as [`SweepPath::mitres`] numbers them; empty for a motion without joints between
    /// segments.
    mitres: Vec<Option<Mitre>>,
    /// Per edge of the profile and joint with a corner the copy on it.
    mitre_copies: BTreeMap<(EdgeId, usize), MitreCopy>,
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

    /// The corner at joint `joint`, if the path has one there.
    fn mitre(&self, joint: usize) -> Option<&Mitre> {
        self.mitres.get(joint).and_then(Option::as_ref)
    }

    /// The place of the copy of the point `point` of the profile at joint `joint`: the point moved by the place of
    /// the profile there, onto the plane of a corner.
    fn copy_of_point(&self, joint: usize, point: Vec3) -> Vec3 {
        let at = self.places[joint].apply_point(point);
        match self.mitre(joint) {
            Some(mitre) => mitre.point(at),
            None => at,
        }
    }

    /// The range of the side edge of the point `point` of the profile in segment `k`, in its parameter
    /// ([`Motion::rail_range`]); along a translation from the plane of a corner at its start to that of a corner at
    /// its end, in the arc length from the point at the start of the segment.
    fn rail_range(&self, k: usize, point: Vec3) -> (f64, f64) {
        let motion = &self.motions[k];
        let Motion::Translation(vector) = *motion else {
            return motion.rail_range();
        };
        let direction = vector.normalized().expect("a translation reaches the minimum size");
        let at = self.places[k].apply_point(point);
        let start = self
            .mitre(k)
            .map_or(0.0, |mitre| mitre.plane.distance_along(at, direction));
        let end = self
            .mitre(self.end_joint(k))
            .map_or(0.0, |mitre| mitre.plane.distance_along(at + vector, direction));
        (start, vector.length() + end)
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

/// The way of a profile: the motions of its segments, one after the other, and how they join.
///
/// Invariant: at least one motion; `mitres` has an entry per joint, as [`SweepPath::mitres`] numbers them, or is empty
/// for a motion without joints between segments; a corner lies between two translations only; with
/// [`SweepOrientation::Kept`] no motion turns the profile and there is no corner. Established by [`course_of`] and
/// [`Course::of_one`].
struct Course {
    motions: Vec<Motion>,
    /// Per joint its corner.
    mitres: Vec<Option<Mitre>>,
    /// The way returns to its start.
    closed: bool,
    /// Whether the profile turns with the path.
    orientation: SweepOrientation,
}

impl Course {
    /// The way of the one motion `motion`, `closed` for a full turn.
    fn of_one(motion: Motion, closed: bool) -> Course {
        Course {
            motions: vec![motion],
            mitres: Vec::new(),
            closed,
            orientation: SweepOrientation::FollowsPath,
        }
    }
}

/// The motions of a path twisted by `twist` ([`Motion::of`]): without twist a line moves the profile from the start of
/// its range to its end in the direction of travel, a circle turns it about its axis (against the axis for `Against`)
/// by the angle of its range; every other segment carries it along its curve; without turning it where the path keeps
/// its direction ([`Motion::kept`]). With them the corners of the path ([`SweepPath::mitres`]), per joint.
///
/// # Errors
/// [`SweepError::UnsupportedPath`] for a segment that is no motion; [`SweepError::PathCorner`] where the path runs
/// back, and at a corner next to a segment that is no translation: the mitre is built only between segments whose
/// side faces run on beyond their ends on the same surfaces, straight ones without twist.
fn course_of(path: &SweepPath, twist: Twist) -> Result<Course, SweepError> {
    let segments = path.chain.pieces();
    let mut motions = Vec::with_capacity(segments.len());
    for (k, s) in segments.iter().enumerate() {
        motions.push(path.motion(k, s, twist)?);
    }
    let mitres = path.mitres()?;
    let n = motions.len();
    for (j, mitre) in mitres.iter().enumerate() {
        let straight = |k: usize| matches!(motions[k], Motion::Translation(_));
        if mitre.is_some() && !(straight((j + n - 1) % n) && straight(j % n)) {
            let joint = u32::try_from(j).expect("a path has fewer than 2³² segments");
            return Err(SweepError::PathCorner(joint));
        }
    }
    Ok(Course {
        motions,
        mitres,
        closed: path.chain.is_closed(),
        orientation: path.orientation,
    })
}

/// The shortest travel of a point of the profile `p` (moved by `place`) along the translation by `vector`: from the
/// plane of the corner `start` (from the profile itself without one) to the plane of the corner `end` (to the profile
/// moved by the vector without one), measured along the vector. The travel is an affine function of the point, so
/// it is smallest at the extreme of the profile against its gradient, from the exact boxes of its curves
/// ([`extent_across`]); without corners it is the length of the vector.
///
/// # Preconditions
/// `vector` is not zero.
fn shortest_travel(
    world: &World,
    p: &Profile,
    place: &Transform,
    vector: Vec3,
    start: Option<&Mitre>,
    end: Option<&Mitre>,
) -> f64 {
    let direction = vector.normalized().expect("a translation by a vector that is not zero");
    let origin = place.apply_point(p.origin);
    let travel = |q: Vec3| {
        let from = start.map_or(0.0, |m| m.plane.distance_along(q, direction));
        let to = end.map_or(0.0, |m| m.plane.distance_along(q + vector, direction));
        vector.length() + to - from
    };
    let gradient = |mitre: Option<&Mitre>| mitre.map_or(Vec3::ZERO, |m| m.gradient_along(direction));
    let rate = gradient(end) - gradient(start);
    let Some(x) = rate.normalized() else {
        return travel(origin);
    };
    let frame = Frame::new(origin, x.any_perpendicular(), x).expect("an axis perpendicular to x");
    let (lowest, _) = extent_across(world, p, place, &frame);
    travel(origin) + rate.length() * lowest
}

/// Whether the axis `axis` of a turn lies in the plane of the profile `p` moved by `place`, within the tolerance `tol`
/// of the profile: its angle to the plane times the size of the profile, and the distance of its origin from the plane.
fn holds_axis(p: &Profile, place: &Transform, axis: &Line, tol: f64) -> bool {
    let normal = place.apply_vector(p.normal);
    let tilt = axis.direction().dot(normal).abs() * p.size;
    let offset = (axis.origin() - place.apply_point(p.origin)).dot(normal).abs();
    [tilt, offset]
        .into_iter()
        .all(|deviation| classify(deviation, tol) != Comparison::Greater)
}

/// The frame of the axis `axis` of a turn in the plane of the profile `p` moved by `place`, x across the axis in that
/// plane.
///
/// # Preconditions
/// The plane holds the axis ([`holds_axis`]).
fn across_axis(p: &Profile, place: &Transform, axis: &Line) -> Frame {
    let across = place.apply_vector(p.normal).cross(axis.direction());
    Frame::new(axis.origin(), axis.direction(), across).expect("the axis lies in the plane of the profile")
}

/// The turn about `axis` as the motion along the circle of radius `radius` about it, from the angle 0 in the direction
/// `x` on, without twist: the frame of a circle about B turns about B by the angle, whatever the radius, so the motion
/// is the turn itself, and its parameter is the angle, as that of the side edges of a turn.
///
/// # Preconditions
/// `x` is perpendicular to the axis; `radius` > 0.
fn around(axis: &Line, x: Vec3, radius: f64) -> SweepMotion {
    let frame = Frame::new(axis.origin(), axis.direction(), x).expect("an axis and a direction perpendicular to it");
    let circle = Curve::Circle(Circle::new(frame, radius));
    SweepMotion::new(circle, axis.direction(), 0.0, Twist::Rate(0.0))
}

/// The surface `motion` sweeps the edge `e` of a profile (moved by `place`) into, carried along the spine from the
/// start of the motion to `to` ([`GeometricAlgorithmsCurve::sweep_along`]).
///
/// # Preconditions
/// The points of the edge move forward through the plane of the profile ([`forward_side`]): there the surface is
/// regular.
fn carried_surface(world: &World, e: EdgeId, place: &Transform, motion: &SweepMotion, to: f64) -> Swept {
    let edge = world.edge(e);
    Swept::Along(
        edge.curve()
            .transformed(place)
            .sweep_along(edge.t0(), edge.t1(), motion, to, edge.tolerance()),
    )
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

/// To which side a segment carries the profile, which every segment of a path must agree on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Carry {
    /// Through the plane of the profile, to the side of its normal (`true`) or against it: a profile of a face sweeps
    /// its volume there, a profile of curves a sheet whose front is the right of its contour seen from the normal.
    Through(bool),
    /// Within the plane of a profile of curves, across its edges everywhere: the contour runs across the motion from
    /// its right to its left seen from the normal (`true`) or from its left to its right. The sheet lies in the plane;
    /// its front is the product of its contour with the motion.
    Within(bool),
}

/// To which side the translation by `vector` carries every edge of the profile `p` (moved by `place`) across itself
/// within the plane of the profile: true if the contour runs across the motion from its right to its left seen from
/// the normal of the profile at every point, false if it does so from its left to its right. What a point of an edge
/// moves across the tangent of the edge is (t̂ × v) · N = t̂ · (v × N), with t̂ the unit tangent in the direction of the
/// contour: the strip the edge sweeps is as wide, and has its front on the side of N where this is above zero. It must
/// reach the minimum size at every point and have one sign over the whole profile, or a strip would be narrower than
/// the minimum size somewhere, or lie on another. Decided per cell of an edge by the cone of its tangents, halved up to
/// [`FOLD_HALVINGS`] times where a cell is not clear of both signs.
///
/// # Preconditions
/// `vector` is not zero; the profile has no face, and its curves lie in the plane with the normal `p.normal` moved by
/// `place`.
///
/// # Errors
/// [`SweepError::Folds`] with `index` if the contour crosses the motion to both sides: its strips lie on each other;
/// [`SweepError::TooShort`] with the width of the strip where an edge moves along itself, or across itself by less than
/// the minimum size, within the tolerance of the profile.
///
/// # Cost
/// A cone of tangents per cell: one cell for a line, at most 2 · 2^[`FOLD_HALVINGS`] for a curve.
fn crossing_side(
    world: &World,
    p: &Profile,
    place: &Transform,
    vector: Vec3,
    minimum: f64,
    tol: f64,
    index: u32,
) -> Result<bool, SweepError> {
    let across = vector.cross(place.apply_vector(p.normal));
    let (mut ahead, mut back) = (false, false);
    let mut narrowest = f64::INFINITY;
    for step in p.contours.iter().flatten() {
        let edge = world.edge(step.edge);
        let curve = edge.curve().transformed(place);
        let lane = match step.direction {
            Direction::Along => across,
            Direction::Against => -across,
        };
        let mut cells = vec![(edge.t0(), edge.t1(), 0)];
        while let Some((a, b, depth)) = cells.pop() {
            let cone = curve.tangent_cone(a, b);
            // The bounds of t̂ · lane over the tangents of the cell.
            let (lowest, highest) = (-cone.largest_dot([-lane]), cone.largest_dot([lane]));
            match (
                compare_with_tolerance(lowest, minimum, tol),
                compare_with_tolerance(-highest, minimum, tol),
            ) {
                (Comparison::Greater, _) => ahead = true,
                (_, Comparison::Greater) => back = true,
                _ if depth == FOLD_HALVINGS => {
                    narrowest = smaller_exact(
                        narrowest,
                        larger_exact(
                            lowest.abs(),
                            highest.abs(),
                            "the bounds of the width of a cell, the larger of which bounds its narrowest place",
                        ),
                        "the widths of the cells the search could not clear, the narrowest of which is reported",
                    );
                }
                _ => {
                    let middle = (a + b) / 2.0;
                    cells.push((a, middle, depth + 1));
                    cells.push((middle, b, depth + 1));
                }
            }
        }
    }
    match (ahead, back, narrowest.is_finite()) {
        (true, true, _) => Err(SweepError::Folds(index)),
        (_, _, true) => Err(SweepError::TooShort(narrowest)),
        (ahead, _, false) => Ok(ahead),
    }
}

/// Decides everything about the sweep of the profile `p` by `motions` before anything is created (see [`Plan`]).
///
/// Per segment, with N the normal of the profile there:
/// - A translation by v: its height over the plane of the profile must reach the minimum size, the shortest travel of
///   a point of the profile from the plane where the segment starts (the profile, or the plane of a corner) to the
///   plane where it ends ([`shortest_travel`]) times v̂ · N; up is v · N > 0. A profile of curves that does not leave
///   its plane instead moves across its edges by the minimum size at least ([`crossing_side`]), where no corner cuts
///   the segment ([`SweepError::PathCorner`] otherwise).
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
///
/// The segments of a path along which the profile keeps its direction are decided together instead ([`kept::carry`]).
///
/// A segment must stay clear of itself, and of the one after it where the path goes on tangentially
/// ([`sections::meeting`], [`SweepError::MeetsItself`] otherwise).
///
/// At every corner of `mitres` the profile turns, and the copies of its edges lie on the plane of the corner
/// ([`MitreCopy`]); an edge whose copy there has no exact form (a curve on a surface, a rational or periodic NURBS
/// curve, whose curve on the side faces is none) fails as [`SweepError::Unsupported`] with the segment after the
/// corner.
fn plan(world: &World, p: &Profile, course: Course) -> Result<Plan, SweepError> {
    let tol = tolerance(world, p);
    let minimum = MIN_FEATURE_FACTOR * tol;
    let kept = kept::carry(world, p, &course, tol)?;
    let Course {
        motions,
        mitres,
        closed,
        ..
    } = course;
    let n = motions.len();
    let mitre_at = |joint: usize| mitres.get(joint).and_then(Option::as_ref);
    let end_joint = |k: usize| if closed { (k + 1) % n } else { k + 1 };
    let mut places = vec![Transform::IDENTITY];
    for (k, m) in motions.iter().enumerate() {
        let last = *places.last().expect("the first place is the identity");
        let arrived = last.then(&m.transform());
        places.push(match mitre_at(end_joint(k)) {
            Some(mitre) => arrived.then(&mitre.turn),
            None => arrived,
        });
    }
    let mut up = kept;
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
        if kept.is_some() {
            vertices_on_axis.push(on_axis_v);
            edges_on_axis.push(on_axis_e);
            swept.push(kept::surfaces(world, p, place, motion));
            continue;
        }
        let carried = match *motion {
            Motion::Translation(v) => {
                let Some(direction) = v.normalized() else {
                    return Err(SweepError::TooShort(0.0));
                };
                let rise = direction.dot(normal);
                let travel = shortest_travel(world, p, place, v, mitre_at(k), mitre_at(end_joint(k)));
                // A height within the tolerance of the minimum size does not surely reach it; a travel below zero,
                // where the planes of two corners cross within the profile, falls below it too.
                let leaves = match compare_with_tolerance(travel * rise.abs(), minimum, tol) {
                    Comparison::Less | Comparison::Within => false,
                    Comparison::Greater => true,
                };
                // A face sweeps no volume where it does not leave its plane; a curve sweeps a sheet where it moves
                // across itself, in its plane too ([`crossing_side`]), where no corner cuts the faces of the segment.
                let within = match (leaves, p.cap.is_some()) {
                    (true, _) => None,
                    (false, true) => return Err(SweepError::TooShort(travel * rise)),
                    (false, false) => {
                        if let Some(joint) = [k, end_joint(k)].into_iter().find(|&j| mitre_at(j).is_some()) {
                            return Err(SweepError::PathCorner(
                                u32::try_from(joint).expect("a path has fewer than 2³² segments"),
                            ));
                        }
                        Some(crossing_side(world, p, place, v, minimum, tol, index)?)
                    }
                };
                for &e in &p.edges {
                    let edge = world.edge(e);
                    let curve = edge.curve().transformed(place);
                    surfaces.insert(e, Swept::Extruded(curve.extrude(v, edge.tolerance())));
                }
                match within {
                    Some(crossing) => Carry::Within(crossing),
                    None => Carry::Through(
                        compare_exact(
                            rise,
                            0.0,
                            "a rise of a height beyond the minimum size, which is not zero",
                        ) == Ordering::Greater,
                    ),
                }
            }
            Motion::Turn(axis, angle) => {
                let a = axis.direction();
                if !holds_axis(p, place, &axis, tol) {
                    // The turn of a profile whose plane does not hold the axis: the motion along a circle about it.
                    let reach = reach_from(world, p, place, axis.origin(), Some(a));
                    // An arc within the tolerance of the minimum size does not surely reach it, and fails as below it.
                    match compare_with_tolerance(reach * angle, minimum, tol) {
                        Comparison::Less | Comparison::Within => return Err(SweepError::TooShort(reach * angle)),
                        Comparison::Greater => {}
                    }
                    // Per edge the surface of revolution: analytic where the edge lies in a plane through the axis or
                    // is a line across it, else the sweep surface along a circle about the axis, the same turn, built
                    // once the profile is known to move forward, where it is regular.
                    let carried = around(&axis, a.any_perpendicular(), reach);
                    for &e in &p.edges {
                        let edge = world.edge(e);
                        let curve = edge.curve().transformed(place);
                        let (t0, t1, tol) = (edge.t0(), edge.t1(), edge.tolerance());
                        let revolved = curve
                            .is_meridian(t0, t1, &axis, tol)
                            .then(|| curve.revolve(t0, t1, &axis, angle, tol));
                        if let Some(revolved) = revolved.flatten() {
                            surfaces.insert(e, Swept::Revolved(revolved));
                        }
                    }
                    let analytic = |e: EdgeId| surfaces.contains_key(&e);
                    let side = forward_side(world, p, &p.edges, place, &carried, (angle, 1.0), analytic, tol)
                        .ok_or(SweepError::CrossesAxis(index))?;
                    for &e in &p.edges {
                        surfaces
                            .entry(e)
                            .or_insert_with(|| carried_surface(world, e, place, &carried, angle));
                    }
                    Carry::Through(side)
                } else {
                    let frame = across_axis(p, place, &axis);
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
                    let mut general = Vec::new();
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
                        let on_axis = matches!(edge.curve(), Curve::Line(_))
                            && edge.vertices().all(|v| on_axis_v.contains(&v.id()));
                        if on_axis {
                            on_axis_e.push(e);
                            continue;
                        }
                        let curve = edge.curve().transformed(place);
                        match curve.revolve(edge.t0(), edge.t1(), &axis, angle, edge.tolerance()) {
                            Some(r) => {
                                surfaces.insert(e, Swept::Revolved(r));
                            }
                            None => general.push(e),
                        }
                    }
                    let up = compare_exact(
                        a.cross(side).dot(normal),
                        0.0,
                        "(axis × side) · N of three directions of one frame, ±1: far from zero",
                    ) == Ordering::Greater;
                    // An edge without an analytic surface of revolution sweeps the sweep surface along a circle about
                    // the axis, the same turn, regular where its points move through the plane: off the axis.
                    if let Some(&first) = general.first() {
                        let carried = around(&axis, a.any_perpendicular(), reach);
                        match forward_side(world, p, &general, place, &carried, (angle, 1.0), |_| false, tol) {
                            Some(moving) if moving == up => {}
                            Some(_) | None => return Err(SweepError::Unsupported(first, index)),
                        }
                        for &e in &general {
                            surfaces.insert(e, carried_surface(world, e, place, &carried, angle));
                        }
                    }
                    Carry::Through(up)
                }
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
                let range = Range::spanning(at, to);
                let (lo, hi) = (range.lo(), range.hi());
                let length = spine.length(lo, hi).unwrap_or(f64::INFINITY);
                let height = length * travel.dot(normal);
                // A height within the tolerance of the minimum size does not surely reach it, and fails as below it.
                match compare_with_tolerance(height.abs(), minimum, tol) {
                    Comparison::Less | Comparison::Within => return Err(SweepError::TooShort(height)),
                    Comparison::Greater => {}
                }
                let side = forward_side(world, p, &p.edges, place, motion, (to, forward), |_| false, tol)
                    .ok_or(SweepError::Folds(index))?;
                if let Some(helix) = helix_of(motion)
                    && !turns_apart(world, p, place, motion, helix, (at, to), tol)
                {
                    return Err(SweepError::TurnsOverlap(index));
                }
                for &e in &p.edges {
                    surfaces.insert(e, carried_surface(world, e, place, motion, to));
                }
                Carry::Through(side)
            }
        };
        match up {
            None => up = Some(carried),
            Some(first) if first != carried => return Err(SweepError::Reverses(index)),
            Some(_) => {}
        }
        vertices_on_axis.push(on_axis_v);
        edges_on_axis.push(on_axis_e);
        swept.push(surfaces);
    }
    let mut mitre_copies = BTreeMap::new();
    for (j, mitre) in mitres.iter().enumerate() {
        let Some(mitre) = mitre else {
            continue;
        };
        let (before, after) = ((j + n - 1) % n, j);
        let segment = u32::try_from(after).expect("a path has fewer than 2³² segments");
        for &e in &p.edges {
            let edge = world.edge(e);
            let unsupported = SweepError::Unsupported(e, segment);
            let at = |k: usize| edge.curve().transformed(&places[k]);
            let curve = at(after);
            let (image, scale, shift) = curve.projected_along(mitre.ahead, &mitre.plane).ok_or(unsupported)?;
            let section = |k: usize, curve: &Curve| match &swept[k][&e] {
                Swept::Extruded(extruded) => extruded.section(curve, &mitre.plane, scale, shift),
                Swept::Revolved(_) | Swept::Along(_) | Swept::Lofted(_) | Swept::Drafted(_) => {
                    unreachable!("a corner lies between two translations")
                }
            };
            let copy = MitreCopy {
                range: (scale * edge.t0() + shift, scale * edge.t1() + shift),
                before: section(before, &at(before)).ok_or(unsupported)?,
                after: section(after, &curve).ok_or(unsupported)?,
                curve: image,
            };
            mitre_copies.insert((e, j), copy);
        }
    }
    let plan = Plan {
        motions,
        closed,
        places,
        mitres,
        mitre_copies,
        up: match up.expect("a path has at least one segment") {
            Carry::Through(up) => up,
            // The sheet that stays in its plane has the product of its contour with the motion for its front, the
            // front of a sheet that goes to the side of the normal.
            Carry::Within(_) => true,
        },
        vertices_on_axis,
        edges_on_axis,
        swept,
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
    if kept.is_none()
        && let Some([segment, other]) = sections::meeting(world, p, &plan, tol)
    {
        return Err(SweepError::MeetsItself(segment, other));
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

/// A solid swept from a planar Face of a solid. Both caps take `cap`, the strips take the
/// supplied Face names in Lane order. The original Body is unchanged and the temporary sheet
/// is removed even when extrusion fails.
///
/// # Preconditions
/// The Face has a simple boundary. Each Lane has one strip name. The vector crosses
/// the plane of the Face and is longer than the linear resolution.
///
/// # Errors
/// Returns None when the profile cannot be extruded into a single regular prism.
///
/// # Cost
/// One sheet copy, one name lookup per strip and one extrusion. For n Lanes the copy and
/// strip map take O(n log n) time and O(n) storage.
pub(crate) fn face_prism(world: &mut World, face: FaceId, vector: Vec3, cap: &Name, strips: &[Name]) -> Option<BodyId> {
    let source = world.face(face);
    let rest = source.body().name().clone();
    assert_eq!(
        source.lanes().count(),
        strips.len(),
        "a prism has a strip name for each Lane"
    );
    let profile = world.copy_face_sheet(face, rest.clone());
    let names: BTreeMap<_, _> = world
        .body(profile)
        .faces()
        .flat_map(|f| f.lanes())
        .map(|lane| lane.edge().id())
        .zip(strips)
        .collect();
    let tool = extrude(world, profile, vector, rest.clone(), |_, cell| match cell {
        SweepCell::Side(edge, _) => Some(names[&edge].clone()),
        SweepCell::Cap(..) => Some(cap.clone()),
        _ => None,
    });
    world.remove_body(profile);
    tool.ok()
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
        sheet_arises_once(world, curves, &p, vector)?;
        let sheet = translated(world, &p, vector, body, name)?;
        Ok(sheet_bodies(world, sheet))
    })
}

/// The product of the curves `curves` with the translation by `vector` as [`extrude_curves`] builds it, without the
/// check that every point of a sheet arises once ([`sheet_arises_once`]): for a projection, which intersects the sheet
/// of a contour that crosses itself with Faces and branches where its image does.
///
/// # Preconditions
/// Those of [`extrude_curves`].
///
/// # Errors
/// Those of [`extrude_curves`] but [`SweepError::CrossesItself`].
pub(crate) fn extruded_curves(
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

/// Decides before anything is created that the translation by `vector` of the profile of curves `curves`, read as `p`,
/// sweeps a sheet in which every point arises once, from one point of a contour and one length:
///
/// - Curves in their plane ([`ProfilePlane::Given`]) that `vector` carries out of it by the minimum size: no contour
///   crosses or touches itself, its edges meeting only at the vertices where they follow each other
///   ([`first_meeting`]). Every tangent lies in the plane, which the motion leaves, so none runs along it. A motion
///   within the plane the plan decides ([`crossing_side`]).
/// - Curves read over the plane across `vector` ([`ProfilePlane::ReadOver`]): every edge moves across itself by the
///   minimum size ([`moves_across_itself`]), and no two points of a contour lie on one line along `vector` within its
///   length of each other. Such points have one image along `vector` on the plane
///   ([`GeometricAlgorithmsCurve::image_along`]), so the images of the edges of a contour are intersected
///   ([`first_meeting`]): they may meet where the edges follow each other, and elsewhere only at points whose heights
///   along `vector` lie farther apart than the length. Where two images lie on each other, the difference of the
///   heights of the points with one image changes continuously along the section: it stays beyond the length if it
///   is beyond it at the start of the section and nowhere equals the length, either way, which is where an edge
///   moved by the length, forward or back, meets the other ([`GeometricAlgorithmsCurve::intersect_curve`]).
///
/// Contours apart may cross each other: each sweeps a sheet of its own.
///
/// # Errors
/// [`SweepError::TooShort`] with the narrowest width of the strip an edge of curves read over the plane sweeps across
/// itself where a tangent runs along `vector`; [`SweepError::Unsupported`] with the edge and segment 0 where the image
/// of such an edge is not provably regular or its fit does not reach its accuracy; [`SweepError::CrossesItself`] with
/// the two edges where a contour meets itself.
///
/// # Preconditions
/// The plane of `curves` is given ([`CurveProfile::given_plane`]); for curves read over a plane `vector` runs along
/// its normal.
///
/// # Cost
/// Per contour carried out of its plane or read over the plane, the meetings of its edges ([`first_meeting`]); for
/// curves read over the plane per edge the cones of its cells and its image, a fit for a curve without an exact
/// image, and two intersections of curves per section on which two images lie on each other.
fn sheet_arises_once(world: &World, curves: &CurveProfile, p: &Profile, vector: Vec3) -> Result<(), SweepError> {
    let tol = tolerance(world, p);
    let minimum = MIN_FEATURE_FACTOR * tol;
    let length = vector.length();
    let Some(d) = vector.normalized() else {
        return Err(SweepError::TooShort(0.0));
    };
    let read_over = match &curves.plane {
        ProfilePlane::Given(_) => None,
        ProfilePlane::ReadOver(plane) => Some(plane),
        ProfilePlane::OfCurves => panic!("a profile of curves that is extruded has a given plane"),
    };
    let Some(plane) = read_over else {
        // Within the tolerance of the minimum size the motion does not surely leave the plane: the plan decides it as
        // a motion within the plane.
        match compare_with_tolerance(length * d.dot(p.normal).abs(), minimum, tol) {
            Comparison::Less | Comparison::Within => return Ok(()),
            Comparison::Greater => {}
        }
        return contours_are_simple(world, curves, p.normal);
    };
    moves_across_itself(world, p, vector, minimum, tol)?;
    let shifted = |a: &EdgeImage<'_>, by: f64| a.curve.transformed(&Transform::from_translation(d * by));
    for contour in &curves.contours {
        let mut images = Vec::with_capacity(contour.steps.len());
        for step in &contour.steps {
            let edge = world.edge(step.edge);
            let image = edge
                .curve()
                .image_along(edge.t0(), edge.t1(), d, plane)
                .ok()
                .flatten()
                .ok_or(SweepError::Unsupported(step.edge, 0))?;
            images.push(EdgeImage {
                edge: step.edge,
                curve: edge.curve(),
                image,
            });
        }
        let onto = |point: Vec3| point + d * plane.distance_along(point, d);
        // Two points with one image whose heights lie within the tolerance of the length apart touch across the sheet:
        // they fail as a crossing.
        let beyond = |apart: f64| match compare_with_tolerance(apart, length, tol) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        };
        let counts = |i: usize, j: usize, meeting: Meeting<'_>| {
            let (a, b) = (&images[i], &images[j]);
            match meeting {
                Meeting::Point(hit) => !beyond((b.height_at_image(hit.s, d) - a.height_at_image(hit.t, d)).abs()),
                Meeting::Overlap(overlap) => {
                    let start = (b.height_at_image(overlap.s0, d) - a.height_at_image(overlap.t0, d)).abs();
                    let (s0, s1) = overlap.second_range(b.image.curve.period());
                    let (first, second) = (a.source_range(overlap.t0, overlap.t1), b.source_range(s0, s1));
                    let tol = larger_tolerance(
                        world.edge(a.edge).tolerance() + world.edge(b.edge).tolerance(),
                        LINEAR_RESOLUTION,
                    );
                    !beyond(start)
                        || [length, -length].into_iter().any(|by| {
                            !matches!(
                                shifted(a, by).intersect_curve(b.curve, first.0, first.1, second.0, second.1, tol),
                                Ok(found) if found.points.is_empty() && found.overlaps.is_empty()
                            )
                        })
                }
            }
        };
        if let Some((a, b)) = contour_meeting(world, contour, &images, plane.frame().z(), onto, &counts) {
            return Err(SweepError::CrossesItself(images[a].edge, images[b].edge));
        }
    }
    Ok(())
}

/// Decides that no contour of `curves` crosses or touches itself in their plane with the unit normal `normal`: its
/// edges meet only at the vertices where they follow each other ([`first_meeting`]). Contours apart may cross each
/// other.
///
/// # Errors
/// [`SweepError::CrossesItself`] with the two edges where a contour meets itself.
///
/// # Cost
/// That of [`first_meeting`] per contour.
fn contours_are_simple(world: &World, curves: &CurveProfile, normal: Vec3) -> Result<(), SweepError> {
    for contour in &curves.contours {
        let images: Vec<EdgeImage<'_>> = contour
            .steps
            .iter()
            .map(|step| EdgeImage::itself(world, step.edge))
            .collect();
        if let Some((a, b)) = contour_meeting(world, contour, &images, normal, |p| p, &|_, _, _| true) {
            return Err(SweepError::CrossesItself(images[a].edge, images[b].edge));
        }
    }
    Ok(())
}

/// The width |t̂ × `vector`| of the strip the translation by `vector` sweeps across `curve` at t, with t̂ its unit
/// tangent there.
fn width_at(curve: &Curve, t: f64, vector: Vec3) -> f64 {
    curve
        .derivative(t)
        .normalized()
        .map_or(0.0, |tangent| tangent.cross(vector).length())
}

/// True if every edge of the profile `p` moves across itself by the minimum size `minimum` in the translation by
/// `vector`: the strip it sweeps, |t̂ × v| wide at every point with t̂ its unit tangent, reaches the minimum size, which
/// fails where a tangent runs along `vector`. Decided per cell of an edge by the cone of its tangents, whose smallest
/// angle to the line along `vector` bounds the width from below, halved up to [`FOLD_HALVINGS`] times where a cell is
/// not clear of the minimum size within `tol`.
///
/// # Errors
/// [`SweepError::TooShort`] with the narrowest width at the middle of a cell the halvings could not clear.
///
/// # Preconditions
/// `vector` is not zero.
///
/// # Cost
/// A cone of tangents per cell: one cell for a line, at most 2 · 2^[`FOLD_HALVINGS`] for a curve.
fn moves_across_itself(world: &World, p: &Profile, vector: Vec3, minimum: f64, tol: f64) -> Result<(), SweepError> {
    let (length, along) = (
        vector.length(),
        NormalCone::new(vector.normalized().expect("a translation that is not zero"), 0.0),
    );
    let mut narrowest = f64::INFINITY;
    for &e in &p.edges {
        let edge = world.edge(e);
        let curve = edge.curve();
        let mut cells = vec![(edge.t0(), edge.t1(), 0)];
        while let Some((a, b, depth)) = cells.pop() {
            let (least, largest) = curve.tangent_cone(a, b).angles_to(&along);
            let angle = smaller_exact(
                least,
                PI - largest,
                "the angles of a cone to a direction and to its opposite, the smaller of which is its angle to the line",
            );
            let (sine, _) = sin_cos(angle);
            match compare_with_tolerance(length * sine, minimum, tol) {
                Comparison::Greater => continue,
                Comparison::Less | Comparison::Within => {}
            }
            let middle = (a + b) / 2.0;
            if depth == FOLD_HALVINGS {
                narrowest = smaller_exact(
                    narrowest,
                    width_at(curve, middle, vector),
                    "the widths of the cells the search could not clear, the narrowest of which is reported",
                );
                continue;
            }
            cells.push((a, middle, depth + 1));
            cells.push((middle, b, depth + 1));
        }
    }
    if narrowest.is_finite() {
        Err(SweepError::TooShort(narrowest))
    } else {
        Ok(())
    }
}

/// An edge of a contour of curves with the curve the meetings of its contour are sought on: its image along the
/// direction of an extrusion onto the plane the curves are read over, or its curve itself for curves in their plane.
///
/// Invariant: `image` is the image of `curve`, the curve of `edge`, over the range of the edge, or `curve` itself with
/// the identity map. Established by [`EdgeImage::itself`] and by [`sheet_arises_once`].
struct EdgeImage<'w> {
    /// The edge.
    edge: EdgeId,
    /// Its curve.
    curve: &'w Curve,
    /// The curve the meetings are sought on, with the map of the parameter.
    image: CurveImage,
}

impl<'w> EdgeImage<'w> {
    /// The edge `edge` as it is: its image is its curve.
    fn itself(world: &'w World, edge: EdgeId) -> EdgeImage<'w> {
        let curve = world.edge(edge).curve();
        EdgeImage {
            edge,
            curve,
            image: CurveImage {
                curve: curve.clone(),
                scale: 1.0,
                shift: 0.0,
                deviation: 0.0,
            },
        }
    }

    /// The range of the curve whose image is the section [u0, u1] of the image, ascending as the section.
    fn source_range(&self, u0: f64, u1: f64) -> (f64, f64) {
        (self.image.source(u0), self.image.source(u1))
    }

    /// The height along `d` of the point of the curve whose image lies at the parameter `u` of the image.
    fn height_at_image(&self, u: f64, d: Vec3) -> f64 {
        self.curve.eval(self.image.source(u)).dot(d)
    }
}

/// The first two edges of `contour` that meet elsewhere than at the vertex where they follow each other, or the first
/// that meets itself, sought on their images `images` (one per step, within the tolerance of the edge and the
/// deviation of the image) whose vertices lie at `onto` of the points of the vertices ([`first_meeting`], with
/// `counts`): the indices of the steps.
///
/// # Preconditions
/// The images lie in one plane with the unit normal `normal`, each within its tolerance.
///
/// # Cost
/// That of [`first_meeting`] for the images.
fn contour_meeting(
    world: &World,
    contour: &CurveContour,
    images: &[EdgeImage<'_>],
    normal: Vec3,
    onto: impl Fn(Vec3) -> Vec3,
    counts: &dyn Fn(usize, usize, Meeting<'_>) -> bool,
) -> Option<(usize, usize)> {
    let spans: Vec<CurveSpan<'_>> = images
        .iter()
        .map(|image| {
            let edge = world.edge(image.edge);
            CurveSpan {
                curve: &image.image.curve,
                t0: image.image.at(edge.t0()),
                t1: image.image.at(edge.t1()),
                tol: edge.tolerance() + image.image.deviation,
            }
        })
        .collect();
    let n = contour.steps.len();
    let follows = if contour.closed { n } else { n - 1 };
    let joints: Vec<SpanJoint> = (0..follows)
        .map(|k| {
            let (first, second) = (k, (k + 1) % n);
            let (_, end) = contour.steps[first].vertices(world);
            let (point, tol) = match end {
                Some(v) => (world.vertex(v).point(), world.vertex(v).tolerance()),
                // A ring edge follows itself at the start of its curve.
                None => {
                    let edge = world.edge(contour.steps[first].edge);
                    (edge.curve().eval(edge.t0()), edge.tolerance())
                }
            };
            SpanJoint {
                first,
                second,
                point: onto(point),
                tol,
            }
        })
        .collect();
    first_meeting(&spans, &joints, normal, counts)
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
        Course::of_one(Motion::Translation(vector), false),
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
        Course::of_one(Motion::Turn(*axis, angle), full),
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
        // A profile that turns with the path sweeps a contour that crosses itself as it is given.
        if path.orientation == SweepOrientation::Kept {
            contours_are_simple(world, curves, p.normal)?;
        }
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
    let course = course_of(&path, twist)?;
    if let [Motion::Turn(_, angle)] = course.motions[..] {
        assert!(
            !path.chain.is_closed()
                || compare_exact(angle, TAU, "an angle of a path as given: a full turn is given as 2π")
                    == Ordering::Equal,
            "a closed path of one segment is a full circle, got the angle {angle}"
        );
    }
    product(world, p, course, &orbits, body, name)
}

/// The path as it is swept and the twist of its motions, decided against the profile `p`:
/// - **A profile that keeps its direction** takes no twist, and comes back unturned on every closed path.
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
/// A closed path brings the profile back turned about the tangent at its start by the twist over its length and by the
/// turn of its frames around it ([`SweepPath::holonomy`], 0 for a path in a plane): it closes where both together make
/// whole turns, and the rate is set so that they do exactly.
///
/// # Errors
/// [`SweepError::TwistDoesNotClose`] for a closed path whose twist with the turn of its frames is no whole number of
/// turns and does not map the profile onto itself; those of [`SweepPath::place_at`] around a closed path.
fn twist_of(world: &World, p: &Profile, path: &SweepPath) -> Result<(SweepPath, Twist, Orbits), SweepError> {
    if path.orientation == SweepOrientation::Kept {
        let path = SweepPath {
            twist: 0.0,
            ..path.clone()
        };
        return Ok((path, Twist::Rate(0.0), Orbits::default()));
    }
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
    let holonomy = path.holonomy()?;
    // The angle by which the profile comes back, off a whole number of turns, times the lever against the tolerance:
    // within it the path closes.
    let closing = |runs: f64| {
        let angle = (rate * length + holonomy) * runs;
        let turns = (angle / TAU).round();
        match classify((angle - TAU * turns).abs() * reach, tol) {
            Comparison::Less | Comparison::Within => Some(turns),
            Comparison::Greater => None,
        }
    };
    if let Some(turns) = closing(1.0) {
        let whole = turns as i32;
        path.twist = (TAU * turns - holonomy) / length;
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
    let around = carrying(segment, path.directions[0], at, twist)
        .ok_or(SweepError::Folds(0))?
        .transform(to);
    let orbits = profile_orbits(world, p, (&around, to - at), runs, tol).ok_or(SweepError::TwistDoesNotClose)?;
    path.twist = (TAU * f64::from(turns) - holonomy * f64::from(runs)) / (f64::from(runs) * length);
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

/// The product of the profile `p` with the way `course`: plans, asks the names of all faces, then creates the vertices,
/// edges, side edges, caps and side faces, in one body of one shell: a solid for a profile with a face (its shells
/// arranged where a closed path leaves several), a sheet for a profile of curves, without caps and without what no
/// segment moves ([`Plan::holds_edge`], [`Plan::holds_vertex`]); the caller makes bodies of its pieces
/// ([`sheet_bodies`]).
fn product(
    world: &mut World,
    p: &Profile,
    course: Course,
    orbits: &Orbits,
    body: Name,
    mut name: impl FnMut(&World, SweepCell) -> Option<Name>,
) -> Result<BodyId, SweepError> {
    let plan = plan(world, p, course)?;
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
                world.add_vertex(plan.copy_of_point(j, point), tol, name(world, cell))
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
    let mut joint_edges = Vec::new();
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
            let (curve, (t0, t1)) = match sweep.plan.mitre_copies.get(&(e, j)) {
                Some(mitred) => (mitred.curve.clone(), mitred.range),
                None if j == 0 => (data.curve().clone(), (data.t0(), data.t1())),
                None => (data.curve().transformed(&sweep.plan.places[j]), (data.t0(), data.t1())),
            };
            let cell = SweepCell::EdgeCopy(e, cell_index(j));
            let copy = world.add_edge(
                curve,
                t0,
                t1,
                at(data.start()),
                at(data.end()),
                data.tol(),
                name(world, cell),
            );
            let alone = classes.iter().filter(|&&c| c == j).count() == 1;
            if alone && sweep.plan.is_interior(j) && sweep.plan.mitre(j).is_none() {
                joint_edges.push(copy);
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
            let (r0, r1) = sweep.plan.rail_range(k, point);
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
    // A tangent path can still turn the normals of an oblique profile. Each copied Edge
    // has both incident Lanes now, including the closing joint of a periodic Sweep.
    for copy in joint_edges {
        if world.edge(copy).joins_smoothly_along(crate::CONVEXITY_SAMPLES) {
            world.edge_mut(copy).set_smooth(true);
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
        // The side edges run from the copy at the start of the segment to that at its end, unless they run against
        // their parameter there.
        let (ahead, back) = rail_directions(motion.rails_reversed());
        let lane_spec = |edge, direction, pcurve: PCurve| LaneSpec {
            edge,
            direction,
            pcurve,
        };
        // A copy on the plane of a corner has a curve of its own on the surfaces of both segments, the segment after
        // the corner at the start of the side face, the one before it at its end.
        let copy = |joint: usize, direction: Direction, pcurve: &PCurve| {
            let (pcurve, (t0, t1)) = match self.plan.mitre_copies.get(&(edge, joint)) {
                Some(mitred) if joint == k => (mitred.after.clone(), mitred.range),
                Some(mitred) => (mitred.before.clone(), mitred.range),
                None => (pcurve.clone(), (e.t0(), e.t1())),
            };
            (lane_spec(self.edge_copy[&(edge, joint)], direction, pcurve), t0, t1)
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
                        let rail = world.edge(r);
                        (lane_spec(r, direction, side), rail.t0(), rail.t1())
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
