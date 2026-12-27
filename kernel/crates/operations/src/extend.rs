//! Extending a sheet: boundary edges move outward across the surfaces of their faces by a distance, and the faces grow
//! up to them ([`crate::OperationsWorld::extend_edges`]). No face is created: every surface is defined on its whole
//! natural range, so a face that grows only gets a new boundary.
//!
//! **The rule.** What moves is the boundary of the sheet. The new Vertices follow from what joins the chosen
//! Edge at each end, each from a length along a Curve or from equations solved at the old Vertex.
//!
//! | What joins a chosen edge at an end | How it grows | The new vertex |
//! |---|---|---|
//! | an edge between two faces of the sheet | by the distance along its curve, whether one of its faces grows or both | its new end |
//! | a boundary edge that is not chosen, at an angle | along its curve until it lies at the distance from the chosen edge | its new end |
//! | a free boundary whose data end at the vertex | a new path with the same geodesic curvature | its new end |
//! | a chosen boundary edge of the same face, at an angle | not at all: both move | the point at the distance from both |
//! | a chosen boundary edge that continues it smoothly | not at all: both move | the end of the geodesic that leaves the old vertex perpendicularly, after the distance |
//! | an edge that continues it smoothly and is not chosen | not at all: it cannot grow sideways | the end of that geodesic, which is a new edge; the old vertex stays |
//! | nothing: a ring edge | | none; the new ring closes |
//!
//! The distance from a chosen edge is measured along the geodesics that leave it perpendicularly, and beyond an end
//! of the edge from the path that continues it there with its direction and geodesic curvature
//! ([`Offsets`]): a line goes on straight, a circle as that circle.
//!
//! **An edge between two faces stays their common edge.** Where both faces grow, its new part lies between them; where
//! one grows, it is a boundary edge of that face, and a face that grows later is joined to it as far as it reaches
//! instead of getting a second edge on the same curve. Extending two faces in one call or one after the other by one
//! distance gives the same sheet.
//!
//! **An Edge grows on its Surfaces.** A shared line, circle or ellipse continues in closed form where its
//! new endpoint still lies on both Surfaces. Otherwise the new Edge follows their transverse intersection.
//! Data end where nobody asked for more, and an edge between two faces whose data end grows along what its
//! definition has beyond them ([`grown`], [`FaceAlgorithmsEdgeRef::continuation`]): the data of an intersection
//! along the intersection of the surfaces of its faces, traced on from their end and joined to them; the contact
//! curve of a blend along the contact curve of the blend over the longer range. The edge, its new part and a
//! boundary of a face extended before that lies on that curve all take the extended curve ([`Regrown`]): the pieces
//! of one edge carry one curve, so that they merge into one edge again, also where the edge grows at both ends
//! ([`Growths`]). On a closed Curve an Edge grows by less than what it leaves of the turn. A free boundary whose data
//! end at the vertex stays in place. A new edge on the face continues it at its terminal geodesic curvature up to the
//! moved boundary. No curve is evaluated beyond its data.
//!
//! **A chosen edge moves as a whole.** Its new curve runs between the places of the edge its two new vertices lie
//! opposite, at the distance each of them has from it; between them the distance changes in proportion to the length
//! of the edge passed ([`Offsets::curve`]). At a boundary all distances are the one given, and the curve is the offset
//! of the edge; an edge between two faces grows by its own length, which leaves its new end at another distance.
//! Where the offset on a continuation would cross that side at the new corner, [`Offsets::curve_with_sides`]
//! restores the original angle on the continuation and leaves the distance law on the old Edge unchanged.
//!
//! **A new vertex holds all that ends at it.** It is a point of one curve. The other curve comes within the linear
//! resolution of it and is fitted to it, and a lane lies beside its curve by up to the tolerance of its edge, also
//! where the edge grows. The vertex takes the largest distance measured as its tolerance ([`hold_ends`]). An operation
//! leaves no more than [`pm_numerics::MAX_LOCAL_TOL`]: a side whose curve leaves the surface of its face by more, on
//! the way or at its new end, does not close the boundary.
//!
//! **Around a periodic surface.** A face whose boundary has sides in a periodic direction of its surface may grow
//! there by less than what is left of a turn: after a whole turn it would lie on itself. A boundary that runs around
//! the surface (the rim of a tube) has no sides in that direction and is not bound by it.
//!
//! The world is changed only after every new boundary is known.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::rc::Rc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Foot, OffsetError, OffsetPoint, Offsets};
use pm_geometry::{
    Carrier, Curve, CurveContinuation, CurveEval, DomainLimit, PCurve, PCurveEval, Surface, SurfaceEval,
    representative_from,
};
use pm_naming::Name;
use pm_numerics::{
    Box2, Comparison, FIT_ACCURACY, GN_MAX_SHRINKS, LINEAR_RESOLUTION, MODEL_EXTENT, NEWTON_MAX_STEPS, Newton, Range,
    Vec2, Vec3, clamp_exact, compare_exact, compare_parameters, compare_with_tolerance, exceeds_local_tolerance,
    exceeds_stored_tolerance, floored_tolerance, larger_exact, larger_tolerance, parameter_resolution_at,
    smaller_exact, smallest_exact, total_order_key,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{Direction, EdgeId, EdgeRef, FaceId, LaneId, LaneRef, LaneSpec, VertexId, World};

use crate::arrangement::join::seal_vertices;
use crate::sheet::Side;

/// Why a sheet could not be extended. All are failures, not bugs: they depend on the model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExtendError {
    /// The edge lies between two faces, or on none: only a boundary edge of a sheet moves.
    NotBoundary(EdgeId),
    /// The Edge reaches a limit of its Curve or no continuation reaches the requested length.
    EdgeEnds(EdgeId),
    /// The surface of the face ends before the distance, for this reason.
    SurfaceEnds(FaceId, DomainLimit),
    /// What joins the moved edge at an end does not reach the distance from it (it runs beside the moved edge), or
    /// the new ends of this edge pass each other: its sides run together and meet before the distance. Or what joins
    /// it lies farther from the surface of the face, on the way to its new end or there, than an edge or a vertex that
    /// an operation makes may hold ([`pm_numerics::MAX_LOCAL_TOL`]).
    SidesDoNotMeet(EdgeId),
    /// The new boundary of this face would cover a place of its surface twice: the moved edge would run back on
    /// itself (the distance reaches a centre of its curvature on the side it moves to) or over itself (what joins it
    /// reaches the distance only after more than a turn around its closed curve), the face would reach once around a
    /// periodic surface or the new boundary fails [`AnalysisWorld::check_faces`].
    CrossesItself(FaceId),
    /// The curve of the moved edge of this face, or the surface of the sections of a new face beside an edge of it,
    /// could not be fitted to its accuracy.
    NotConverged(FaceId),
    /// A section of a new face beside this edge does not reach the plane it is to end at ahead of the edge: the end of
    /// the section moves along it or away from it, or the edge lies on it.
    TargetNotReached(EdgeId),
    /// Chosen edges meet at this vertex with new faces beside them whose sections there differ, or more than two of
    /// them: the corner between the new faces would need a face of its own, which is not built.
    CornerNotBuilt(VertexId),
}

/// What extending a sheet left.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Extended {
    /// The edges that took the place of the chosen ones, in their order.
    pub moved: Vec<EdgeId>,
    /// Every edge of the new boundaries, ascending: the moved edges, the sides that grew, the new parts of the edges
    /// between two faces, the new edges at vertices that stay, and the boundary edges of faces extended before that a
    /// face was joined to. At their vertices an edge may continue another on one curve (an edge between two faces and
    /// its new part), for [`crate::OperationsWorld::merge_faces_along`].
    pub edges: Vec<EdgeId>,
}

/// A lane of a loop as the loop runs through it, with the curve it lies on.
#[derive(Clone, Copy)]
pub(crate) struct Run<'w> {
    pub(crate) lane: LaneRef<'w>,
    /// The parameters at its start and at its end in the direction of travel.
    pub(crate) entry: f64,
    pub(crate) exit: f64,
}

impl<'w> Run<'w> {
    /// The lane `lane` with its range in the direction of travel.
    pub(crate) fn of(lane: LaneRef<'w>) -> Run<'w> {
        let (entry, exit) = lane.range();
        Run { lane, entry, exit }
    }

    /// The surface of the face of the lane.
    pub(crate) fn surface(&self) -> &'w Surface {
        self.lane.face().surface()
    }

    /// The parameter at the end `end` (0 the start, 1 the end) in the direction of travel.
    pub(crate) fn at(&self, end: usize) -> f64 {
        if end == 0 { self.entry } else { self.exit }
    }

    /// The step of the parameter that leads out of the lane beyond its end `end`: against the travel before the
    /// start, with it beyond the end; +1 or −1.
    fn beyond(&self, end: usize) -> f64 {
        let forward = match self.lane.direction() {
            Direction::Along => 1.0,
            Direction::Against => -1.0,
        };
        if end == 0 { -forward } else { forward }
    }

    /// The unit tangent of the lane in the direction of travel at its end `end`.
    fn tangent(&self, end: usize) -> Option<Vec3> {
        self.lane.tangent(self.at(end)).normalized()
    }
}

/// A chosen lane with the points at a distance from it.
pub(crate) struct Chosen<'w> {
    pub(crate) run: Run<'w>,
    /// The distance signed as [`Offsets::point`] reads it: towards the outside of the face where the distance given
    /// is positive, into the face where it is negative.
    pub(crate) signed: f64,
    pub(crate) offsets: Offsets<'w>,
}

impl<'w> Chosen<'w> {
    /// The chosen lane `run`, to move by the signed `distance` across its face: to the outside where it is positive,
    /// into the face where it is negative.
    ///
    /// # Errors
    /// [`ExtendError::SurfaceEnds`] or [`ExtendError::CrossesItself`] where the lane has no normal of its surface or no
    /// tangent at an end.
    pub(crate) fn new(run: Run<'w>, distance: f64) -> Result<Chosen<'w>, ExtendError> {
        let middle = (run.entry + run.exit) / 2.0;
        let pcurve: &'w PCurve = run.lane.pcurve();
        let uv = pcurve.eval(middle);
        let d = run.surface().derivatives(uv.x, uv.y, 1);
        let along = d.image(pcurve.derivatives(middle, 1).at(1));
        // Left of the curve seen against S_u × S_v, the side a positive distance lies on; the face lies on one side,
        // told by the direction into it, which is perpendicular to the curve in the tangent plane like this one.
        let left = d.at(1, 0).cross(d.at(0, 1)).cross(along);
        let face_on_left = compare_exact(
            left.dot(run.lane.inward(middle)),
            0.0,
            "two directions perpendicular to a curve in one tangent plane: parallel, and their product not zero",
        ) == Ordering::Greater;
        let signed = if face_on_left { -distance } else { distance };
        let (lo, hi) = ordered(run.entry, run.exit);
        let face = run.lane.face().id();
        let offsets = pcurve
            .offsets_along(run.surface(), run.lane.edge().curve(), lo, hi)
            .map_err(|error| failed(face, error))?;
        Ok(Chosen { run, signed, offsets })
    }

    /// The face of the lane.
    pub(crate) fn face(&self) -> FaceId {
        self.run.lane.face().id()
    }

    /// The point at the signed distance `distance` from the place `t` of the lane, also beyond its ends.
    fn point(&self, t: f64, distance: f64) -> Result<OffsetPoint, ExtendError> {
        self.offsets
            .point(t, distance)
            .map_err(|error| failed(self.face(), error))
    }

    /// The point of [`Chosen::point`] in space with the axes of the tangent plane there: the direction the point
    /// moves in with the distance, and the direction perpendicular to it.
    fn placed(&self, t: f64, distance: f64) -> Result<(OffsetPoint, Vec3, [Vec3; 2]), ExtendError> {
        let point = self.point(t, distance)?;
        let surface = self.run.surface();
        let normal = surface
            .derivatives(point.uv.x, point.uv.y, 1)
            .normal()
            .ok_or(ExtendError::SurfaceEnds(self.face(), DomainLimit::Pole))?;
        let at = surface.eval(point.uv.x, point.uv.y);
        Ok((point, at, [point.across, normal.cross(point.across)]))
    }
}

/// The failure of an extension for the failure `error` of an offset on the face `face`.
pub(crate) fn failed(face: FaceId, error: OffsetError) -> ExtendError {
    match error {
        OffsetError::SurfaceEnds(limit) => ExtendError::SurfaceEnds(face, limit),
        OffsetError::NotRegular => ExtendError::CrossesItself(face),
        OffsetError::NotConverged => ExtendError::NotConverged(face),
    }
}

/// Two parameters in ascending order.
pub(crate) fn ordered(a: f64, b: f64) -> (f64, f64) {
    (
        smaller_exact(a, b, "two ends of a range, the smaller of which is its start"),
        larger_exact(a, b, "two ends of a range, the larger of which is its end"),
    )
}

/// The curve of an edge along `pcurve` on `surface` from `from` to `to` in either direction. A line of the
/// parameter plane becomes the parameter line or the line it is ([`Side::between`]), every other curve the one it
/// describes on the surface ([`PCurve::lane_on`]). With the range of the edge on its curve, whether that curve runs
/// from the point at `from` to the point at `to` ([`Direction::Along`]) or back, and the curve of the edge in the
/// parameter plane in the parameter of its curve.
///
/// # Cost
/// O(1) for a line; a clone of the curve otherwise.
pub(crate) fn edge_curve(
    surface: &Surface,
    pcurve: PCurve,
    (from, to): (f64, f64),
) -> (Curve, f64, f64, Direction, PCurve) {
    match &pcurve {
        PCurve::Line2(_) => {
            let side = Side::between(surface, pcurve.eval(from), pcurve.eval(to));
            (side.curve, side.t0, side.t1, side.direction, side.pcurve)
        }
        _ => {
            let (curve, pcurve, scale, shift) = pcurve.lane_on(surface);
            let (from, to) = (scale * from + shift, scale * to + shift);
            let direction = match compare_exact(from, to, "the directed range of the path as given") {
                Ordering::Less => Direction::Along,
                Ordering::Greater => Direction::Against,
                Ordering::Equal => unreachable!("a path has distinct ends"),
            };
            let (lo, hi) = ordered(from, to);
            (curve, lo, hi, direction, pcurve)
        }
    }
}

/// Whether a curve is defined from its parameter `at` to `to`, by its definition or its data.
///
/// # Cost
/// The domain of the curve over that range.
fn reaches(curve: &Curve, at: f64, to: f64) -> bool {
    let (lo, hi) = ordered(at, to);
    curve.domain(lo, hi).range.is_some_and(|range| {
        compare_parameters(range.lo(), lo) != Comparison::Greater
            && compare_parameters(range.hi(), hi) != Comparison::Less
    })
}

/// Newton on a system whose evaluation can fail, each step shrunk at most `shrinks` times: the solution within
/// [`FIT_ACCURACY`], which every curve built from it has as well; otherwise the failure of the last evaluation, where it
/// failed, or none where the system did not converge. With fewer shrinkings than Newton takes ([`GN_MAX_SHRINKS`]) a
/// failure may say no more than that the last step was too long.
///
/// # Cost
/// That of [`Newton::solve_within`].
fn solved<const N: usize>(
    mut system: impl FnMut(&[f64; N]) -> Result<([f64; N], [[f64; N]; N]), ExtendError>,
    start: [f64; N],
    lower: [f64; N],
    upper: [f64; N],
    shrinks: usize,
) -> Result<[f64; N], Option<ExtendError>> {
    let mut failure = None;
    let found = Newton::solve_within(
        |x| match system(x) {
            Ok(values) => {
                failure = None;
                values
            }
            Err(error) => {
                // No number: the step that led here is shortened.
                failure = Some(error);
                ([f64::NAN; N], [[f64::NAN; N]; N])
            }
        },
        start,
        (lower, upper),
        FIT_ACCURACY,
        (NEWTON_MAX_STEPS, shrinks),
    );
    found.map_err(|_| failure)
}

/// The values and the Jacobian of a system for [`solved`], with the gap in space whose coordinates in a tangent plane
/// the values are.
type Evaluated<const N: usize> = ([f64; N], [[f64; N]; N], f64);

/// The parts of the distance in which a corner is followed from the old vertex where one solve does not hold
/// ([`tracked`]): 64. The least step is one of them: a corner that Newton cannot follow over a 64th of the distance with
/// all its shrinkings does not exist. A power of two, so that halved steps are whole parts and every share is exact.
const TRACK_PARTS: usize = 64;

/// The most shrinkings of a step of Newton where a corner is followed over half of the distance ([`tracked`]): fifteen.
/// Half of the distance from its start, the solution may lie where the first step of Newton leads far past it, up to
/// 2¹⁵ times too far.
const TRACK_SHRINKS_FAR: usize = 15;

/// The most shrinkings of a step of Newton where a corner is followed over less than half of the distance, but more than
/// the least step ([`tracked`]): three. Such a solve starts near its solution, where Newton takes whole steps; one that
/// needs more started too far from it, and half the step decides more cheaply. An evaluation is a geodesic, whose cost
/// grows with how far a step that has to be shrunk led astray.
const TRACK_SHRINKS_NEAR: usize = 3;

/// The solution of a system that depends on the share of the distance reached, at the whole distance: by one solve
/// from `start`, and where that fails or ends at a place whose gap in space is not closed (the values are the
/// coordinates of the gap in a tangent plane, which also vanish for a gap along the normal, e.g. between two places
/// across a cylinder), followed from `origin`, the solution without distance, in steps of the distance, each solve from
/// the solution before it: a step begins as half of the distance and is halved where its solve does not hold, down to
/// one of [`TRACK_PARTS`] parts. The nearer a solve starts to its solution, the less its steps are shrunk
/// ([`TRACK_SHRINKS_FAR`], [`TRACK_SHRINKS_NEAR`]); over the least step, whose failure ends the search, as often as Newton
/// does.
///
/// # Errors
/// As [`solved`], of the solve over the least step, and where that has no reason, of the one over the whole distance.
///
/// # Cost
/// One solve of [`solved`] where it holds; otherwise at most one per part and one per halving. Where there is no
/// solution beyond a share of the distance, one per halving that fails and at most one that holds before it.
fn tracked<const N: usize>(
    system: impl Fn(f64, &[f64; N]) -> Result<Evaluated<N>, ExtendError>,
    origin: [f64; N],
    start: [f64; N],
    lower: [f64; N],
    upper: [f64; N],
) -> Result<[f64; N], Option<ExtendError>> {
    // A gap within the linear resolution is closed: the values of a solution are below the accuracy of a fit.
    let closed = |gap: f64| match compare_with_tolerance(gap, 0.0, LINEAR_RESOLUTION) {
        Comparison::Within | Comparison::Less => true,
        Comparison::Greater => false,
    };
    let at = |share: f64, from: [f64; N], shrinks: usize| -> Result<[f64; N], Option<ExtendError>> {
        let found = solved(
            |x| system(share, x).map(|(values, jacobian, _)| (values, jacobian)),
            from,
            lower,
            upper,
            shrinks,
        )?;
        match system(share, &found) {
            Ok((_, _, gap)) if closed(gap) => Ok(found),
            Ok(_) => Err(None),
            Err(error) => Err(Some(error)),
        }
    };
    let failure = match at(1.0, start, GN_MAX_SHRINKS) {
        Ok(found) => return Ok(found),
        Err(failure) => failure,
    };
    // The parts reached and the solution there. The step divides what is left: it is halved only.
    let (mut reached, mut x, mut step) = (0, origin, TRACK_PARTS / 2);
    while reached < TRACK_PARTS {
        let shrinks = match step {
            1 => GN_MAX_SHRINKS,
            _ if step < TRACK_PARTS / 2 => TRACK_SHRINKS_NEAR,
            _ => TRACK_SHRINKS_FAR,
        };
        match at((reached + step) as f64 / TRACK_PARTS as f64, x, shrinks) {
            Ok(found) => (reached, x) = (reached + step, found),
            Err(now) if step == 1 => return Err(now.or(failure)),
            // The solve was given up early: what failed in it says nothing about the corner.
            Err(_) => step /= 2,
        }
    }
    Ok(x)
}

/// Where the lane `other`, which is not chosen, lies at the distance from the chosen lane on its own curve: the place of
/// the chosen lane it lies opposite, its parameter there and the point. The search starts at the end `other_end` of the
/// lane, whose foot on the chosen lane is `from`: a lane that joins the chosen one starts at its vertex, without a
/// distance ([`at_vertex`]), one farther along the boundary at the foot of the lane before it ([`foot_past`]). On a curve with a period the place is found modulo it: a point of a closed curve lies on the edge of the other
/// lane or on the rest of the turn that the edge leaves free, which is where it grows beyond its end (see the module),
/// so its parameter is that of the edge, or the one beyond its end by less than that rest.
///
/// # Errors
/// [`ExtendError::EdgeEnds`] where the curve of the other lane ends before it lies at the distance;
/// [`ExtendError::SidesDoNotMeet`] where it does not reach the distance; the failure of a point at the distance from
/// the chosen lane.
///
/// # Cost
/// A geodesic per step of Newton.
pub(crate) fn meets_neighbour(
    chosen: &Chosen<'_>,
    from: Foot,
    other: &Run<'_>,
    other_end: usize,
) -> Result<(f64, f64, Vec3), ExtendError> {
    let edge = other.lane.edge();
    let curve = edge.curve();
    let at = other.at(other_end);
    let system = |share: f64, x: &[f64; 2]| {
        if !reaches(curve, at, x[1]) {
            return Err(ExtendError::EdgeEnds(edge.id()));
        }
        let (point, place, axes) = chosen.placed(x[0], from.distance + (chosen.signed - from.distance) * share)?;
        let on = curve.derivatives(x[1], 1);
        let gap = place - on.at(0);
        Ok((
            axes.map(|axis| gap.dot(axis)),
            axes.map(|axis| [point.along.dot(axis), -on.at(1).dot(axis)]),
            gap.length(),
        ))
    };
    let start = [from.t, at];
    match tracked(system, start, start, [f64::NEG_INFINITY; 2], [f64::INFINITY; 2]) {
        Ok([t, s]) => {
            let s = match curve.period() {
                Some(period) => {
                    let beyond = other.beyond(other_end);
                    let past = representative_from(beyond * (s - at), 0.0, period);
                    let free = period - beyond * (at - other.at(1 - other_end));
                    match compare_parameters(past, free) {
                        Comparison::Less => at + beyond * past,
                        Comparison::Within | Comparison::Greater => at - beyond * (period - past),
                    }
                }
                None => s,
            };
            Ok((t, s, curve.eval(s)))
        }
        Err(Some(error)) => Err(error),
        Err(None) => Err(ExtendError::SidesDoNotMeet(edge.id())),
    }
}

/// The point at the distance from two chosen lanes of one face that follow each other at an angle: the place of each
/// it lies opposite, and the point.
///
/// # Errors
/// [`ExtendError::SidesDoNotMeet`] where there is none; the failure of a point at the distance from either lane.
///
/// # Cost
/// Two geodesics per step of Newton.
fn meets_chosen(before: &Chosen<'_>, after: &Chosen<'_>) -> Result<(f64, f64, Vec3), ExtendError> {
    let surface = before.run.surface();
    let system = |share: f64, x: &[f64; 2]| {
        let (first, place, axes) = before.placed(x[0], before.signed * share)?;
        let second = after.point(x[1], after.signed * share)?;
        let gap = place - surface.eval(second.uv.x, second.uv.y);
        Ok((
            axes.map(|axis| gap.dot(axis)),
            axes.map(|axis| [first.along.dot(axis), -second.along.dot(axis)]),
            gap.length(),
        ))
    };
    let start = [before.run.exit, after.run.entry];
    match tracked(system, start, start, [f64::NEG_INFINITY; 2], [f64::INFINITY; 2]) {
        Ok([t, s]) => {
            let (_, place, _) = before.placed(t, before.signed)?;
            Ok((t, s, place))
        }
        Err(Some(error)) => Err(error),
        Err(None) => Err(ExtendError::SidesDoNotMeet(after.run.lane.edge().id())),
    }
}

/// The Curve along which a shared Edge grows. When `joined` is present the two PCurves on its Faces use
/// the parameter of `curve`. Established by [`grown`] from the Edge, a continuation or a new intersection.
struct Grown {
    curve: Curve,
    joined: Option<[(FaceId, PCurve); 2]>,
}

/// How the Edges between two Faces grow in one extension. Each end grows once, whichever Face asks.
/// Data joined to the original Curve are shared by both ends. A new intersection beyond an analytic
/// Curve has its own parameter speed and covers only one end. Established by [`grown`].
#[derive(Default)]
pub(crate) struct Growths {
    along: BTreeMap<EdgeId, Rc<Grown>>,
    separate: BTreeMap<(EdgeId, usize), Grown>,
    to: BTreeMap<(EdgeId, usize), f64>,
}

impl Growths {
    /// The Curve and terminal parameter of an end already requested with [`grown`].
    fn extent(&self, edge: EdgeId, end: usize) -> (&Grown, f64) {
        let key = (edge, end);
        let path = self.separate.get(&key).unwrap_or_else(|| &self.along[&edge]);
        (path, self.to[&key])
    }
}

/// A closed form shared by two Faces can leave their Surfaces beyond the trim. Check the end on
/// each Surface, including a fresh projection if the extrapolated PCurve has drifted away.
/// The corner equations require closure within the linear resolution.
fn stays_on_carriers(edge: EdgeRef<'_>, from: f64, to: f64) -> bool {
    let curve = edge.curve();
    let (lo, hi) = ordered(from, to);
    let point = curve.eval(to);
    edge.lanes().all(|lane| {
        let surface = lane.face().surface();
        let on = |uv: Vec2| {
            let at = Box2::from_point(uv);
            surface.domain(at).is_whole(at) && surface.eval(uv.x, uv.y).coincides(point, LINEAR_RESOLUTION)
        };
        let pcurve = lane.pcurve();
        if pcurve.held_range().holds(to) == pm_numerics::Placement::Within && on(pcurve.eval(to)) {
            return true;
        }
        curve
            .continued_pcurve(surface, pcurve, (lo, hi), from, LINEAR_RESOLUTION)
            .is_ok_and(|(fitted, _)| on(fitted.eval(to)))
    })
}

/// How far beyond the end of its data the curve of an edge is asked for at first, as a multiple of the parameter the
/// distance takes at the speed of that end ([`grown`]): one and a half, room for a curve that slows down by a third.
const REACH_FIRST: f64 = 1.5;

/// The factor by which that reach grows per attempt: doubled.
const REACH_GROWTH: f64 = 2.0;

/// The most attempts of [`grown`] to ask for more of a curve: four, up to twelve times the parameter the distance
/// takes at the speed of the end. A curve that slows down more than that on the way ends in a singular place.
const REACH_ATTEMPTS: usize = 4;

/// How far an edge grows along its curve at most, in mm: as far as the model space is wide ([`MODEL_EXTENT`]). A
/// straight edge ends outside of it beyond that, and along a curve that winds a length no longer tells a place.
const LONGEST_GROWTH: f64 = 2.0 * MODEL_EXTENT;

/// Grow the end `at` of the shared Edge of `lane` by `distance` in the direction `beyond` (+1 or −1), for the Face
/// of `lane`. Returns the end index for [`Growths::extent`]. Both Faces share that entry. A continuation joined
/// to the original data carries both ends. A separate intersection covers only the requested end.
///
/// # Errors
/// [`ExtendError::CrossesItself`] with the Face of `lane` if the Edge lies on a closed Curve and comes around to its
/// other end within the distance. [`ExtendError::EdgeEnds`] if the Curve stands still at the end, runs out of data and
/// has no continuation, if the intersection cannot be followed up to the requested distance, or if that is longer than
/// [`LONGEST_GROWTH`].
///
/// # Cost
/// One arc length per Newton step, on a closed Curve one more and none over more than a turn. An analytic Curve needs
/// an endpoint check on each carrier, including a PCurve fit if the old one drifts. A departure or an end of data can
/// require tracing an intersection. A repeated request for the same end takes only a map lookup.
fn grown(lane: LaneRef<'_>, at: f64, beyond: f64, distance: f64, known: &mut Growths) -> Result<usize, ExtendError> {
    let edge = lane.edge();
    let end = usize::from(compare_parameters(at, edge.t1()) == Comparison::Within);
    let key = (edge.id(), end);
    if known.to.contains_key(&key) {
        return Ok(end);
    }
    let ends = ExtendError::EdgeEnds(edge.id());
    match compare_with_tolerance(distance, LONGEST_GROWTH, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => {}
        Comparison::Greater => return Err(ends),
    }
    let current = known.along.get(&edge.id()).cloned().unwrap_or_else(|| {
        Rc::new(Grown {
            curve: edge.curve().clone(),
            joined: None,
        })
    });
    // At the speed of the end of the edge the length takes this much of the parameter.
    let velocity = edge.curve().derivatives(at, 1).at(1);
    velocity.normalized().ok_or(ends)?;
    let step = distance / velocity.length();
    // On a closed curve the end comes around to the other end of the edge, where that has grown to.
    let other = (edge.id(), 1 - end);
    let other_end = known.to.get(&other).filter(|_| !known.separate.contains_key(&other));
    let other_end = other_end.copied().unwrap_or([edge.t0(), edge.t1()][1 - end]);
    let around = |curve: &Curve| curve.period().map(|period| other_end + beyond * period);
    let length_to = |curve: &Curve, to: f64| {
        let (a, b) = ordered(at, to);
        curve.length(a, b).map_err(|_| ends)
    };
    let reached = |curve: &Curve, estimate: f64| {
        let system = |x: &[f64; 1]| {
            if !reaches(curve, at, x[0]) {
                return Err(ends);
            }
            Ok((
                [length_to(curve, x[0])? - distance],
                [[beyond * curve.derivatives(x[0], 1).at(1).length()]],
            ))
        };
        let (lower, upper) = ordered(at, around(curve).unwrap_or(beyond * f64::INFINITY));
        let first = clamp_exact(
            at + beyond * estimate,
            lower,
            upper,
            "a first guess held to where the end may lie",
        );
        solved(system, [first], [lower], [upper], GN_MAX_SHRINKS).map(|[to]| to)
    };
    let comes_around = match around(&current.curve).filter(|&to| reaches(&current.curve, at, to)) {
        Some(to) => {
            let left = length_to(&current.curve, to)?;
            (compare_with_tolerance(distance, left, LINEAR_RESOLUTION) != Comparison::Less).then_some(to)
        }
        None => None,
    };
    let directly = match comes_around {
        Some(_) => None,
        None => reached(&current.curve, step).ok(),
    };
    let separate = match edge.curve() {
        Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) => {
            // A closed curve that leaves a face does so in the middle of what the edge leaves of the turn.
            let to = directly.or(comes_around.map(|to| (at + to) / 2.0));
            to.is_some_and(|to| !stays_on_carriers(edge, at, to))
        }
        Curve::Nurbs(_) | Curve::Surface(_) => false,
    };
    if comes_around.is_some() && !separate {
        return Err(ExtendError::CrossesItself(lane.face().id()));
    }
    if let Some(to) = directly
        && !separate
    {
        known.along.insert(edge.id(), current);
        known.to.insert(key, to);
        return Ok(end);
    }
    let lanes: Vec<LaneRef<'_>> = edge.lanes().collect();
    let [first, second] = lanes.as_slice() else {
        return Err(ends);
    };
    let faces = [first.face().id(), second.face().id()];
    let continuation = if separate {
        None
    } else {
        Some(edge.continuation().ok_or(ends)?)
    };
    let prior = current.joined.as_ref().map(|[(_, a), (_, b)]| CurveContinuation {
        curve: current.curve.clone(),
        pcurves: [a.clone(), b.clone()],
    });
    let carriers = [first, second].map(|lane| Carrier {
        surface: lane.face().surface(),
        pcurve: lane.pcurve().clone(),
    });
    // The trace starts at unit speed. A joined Curve retains the parameter of the original Edge.
    let estimate = if separate { distance } else { step };
    let first = if separate { 1.0 } else { REACH_FIRST };
    let ask = |target: f64| {
        match &continuation {
            Some(data) => edge
                .extended_beyond(data.as_ref(), end, target, prior.as_ref())
                .map(|result| result.joined),
            None => edge.curve().intersection_from(carriers.each_ref(), at, target),
        }
        .ok()
    };
    let (path, to) = asked_until(at, beyond * first * estimate, ask, |path| {
        reached(&path.curve, estimate).ok()
    })
    .ok_or(ends)?;
    let [a, b] = path.pcurves;
    let along = Grown {
        curve: path.curve,
        joined: Some([(faces[0], a), (faces[1], b)]),
    };
    if separate {
        known.separate.insert(key, along);
    } else {
        known.along.insert(edge.id(), Rc::new(along));
    }
    known.to.insert(key, to);
    Ok(end)
}

/// An edge between two faces as it runs on beyond its ends along both of them ([`run_on`]).
#[derive(Clone, Debug)]
pub(crate) struct RunOn {
    /// The curve of the edge, with more of it where its data end before the new ends.
    pub(crate) curve: Curve,
    /// The parameters of the new ends: that of an end which stays is its own.
    pub(crate) ends: [f64; 2],
    /// The curves of its lanes in the parameter planes of their faces, in the order of the lanes.
    pub(crate) pcurves: [PCurve; 2],
    /// The largest distance of the curve from the image of one of these.
    pub(crate) deviation: f64,
}

/// The edge `edge` between two faces run on beyond its start by the length `by[0]` and beyond its end by `by[1]`, as an
/// edge between two faces of a sheet grows (see the module), on one curve; where a length is 0 the end stays. The
/// curves in the parameter planes may lie on more of the surfaces than the faces have data for
/// ([`GeometricAlgorithmsSurface::with_data_over`]).
///
/// # Preconditions
/// The edge has two lanes; the lengths are not negative.
///
/// # Errors
/// [`ExtendError::EdgeEnds`] where the curve has no more data and no continuation, or where it leaves one of the two
/// surfaces, along which only another curve goes on; [`ExtendError::CrossesItself`] where the edge would come around to
/// its other end on a closed curve.
///
/// # Cost
/// That of the growth of each end that moves ([`grown`]), and of a curve in the parameter plane per lane.
pub(crate) fn run_on(edge: EdgeRef<'_>, by: [f64; 2]) -> Result<RunOn, ExtendError> {
    let failed = ExtendError::EdgeEnds(edge.id());
    let [first, second] = both_lanes(edge);
    let mut growths = Growths::default();
    let mut ends = [edge.t0(), edge.t1()];
    for (end, beyond) in [-1.0, 1.0].into_iter().enumerate() {
        if compare_exact(by[end], 0.0, "a length as given: 0 for an end that stays") == Ordering::Greater {
            grown(first, ends[end], beyond, by[end], &mut growths)?;
            let key = (edge.id(), end);
            if growths.separate.contains_key(&key) {
                return Err(failed);
            }
            ends[end] = growths.to[&key];
        }
    }
    let along = growths.along.get(&edge.id());
    let curve = along.map_or(edge.curve(), |along| &along.curve).clone();
    let joined = along.and_then(|along| along.joined.as_ref());
    along_both([first, second], curve, joined, ends)
}

/// The edge `edge` between two faces run on beyond its end `end` (0 at t0, 1 at t1) as by [`run_on`], over all that it
/// leaves of its closed curve: up to its own other end.
///
/// # Preconditions
/// The edge has two lanes.
///
/// # Errors
/// [`ExtendError::EdgeEnds`] where its curve is not closed or has no data over the rest, or where it leaves one of the
/// two surfaces there.
///
/// # Cost
/// A curve in the parameter plane per lane.
pub(crate) fn run_around(edge: EdgeRef<'_>, end: usize) -> Result<RunOn, ExtendError> {
    let failed = ExtendError::EdgeEnds(edge.id());
    let [first, second] = both_lanes(edge);
    let curve = edge.curve().clone();
    let period = curve.period().ok_or(failed)?;
    let mut ends = [edge.t0(), edge.t1()];
    let at = ends[end];
    ends[end] = ends[1 - end] + [-period, period][end];
    if !reaches(&curve, at, ends[end]) {
        return Err(failed);
    }
    along_both([first, second], curve, None, ends)
}

/// The two lanes of an edge that runs on.
///
/// # Preconditions
/// The edge has two lanes.
fn both_lanes(edge: EdgeRef<'_>) -> [LaneRef<'_>; 2] {
    let lanes: Vec<LaneRef<'_>> = edge.lanes().collect();
    let &[first, second] = lanes.as_slice() else {
        panic!(
            "an edge that runs on along two faces has two lanes, got {}",
            lanes.len()
        );
    };
    [first, second]
}

/// The edge of the lanes `lanes` as it runs on along their faces on `curve` between the parameters `ends`: with the
/// curves in the parameter planes that `joined` holds, where the curve has grown with them, and otherwise with those of
/// the lanes, continued.
///
/// # Errors
/// [`ExtendError::EdgeEnds`] where one of these has no continuation.
fn along_both(
    lanes: [LaneRef<'_>; 2],
    curve: Curve,
    joined: Option<&[(FaceId, PCurve); 2]>,
    ends: [f64; 2],
) -> Result<RunOn, ExtendError> {
    let edge = lanes[0].edge();
    let failed = ExtendError::EdgeEnds(edge.id());
    let mut deviation = edge.tolerance();
    let mut pcurves = Vec::with_capacity(2);
    for (k, lane) in lanes.into_iter().enumerate() {
        let surface = lane.face().surface();
        let (pcurve, off) = match joined {
            Some(joined) => {
                let pcurve = joined[k].1.clone();
                // The curve has grown on more of the surface than the face has.
                let larger = surface.with_data_over(pcurve.bounding_box(ends[0], ends[1]));
                let surface = larger.as_ref().unwrap_or(surface);
                let off = curve.deviation_on_surface(surface, &pcurve, ends[0], ends[1]);
                (pcurve, off)
            }
            None => curve
                .continued_pcurve(surface, lane.pcurve(), (ends[0], ends[1]), edge.t0(), edge.tolerance())
                .map_err(|_| failed)?,
        };
        deviation = larger_tolerance(deviation, off);
        pcurves.push(pcurve);
    }
    let pcurves = <[PCurve; 2]>::try_from(pcurves).expect("one curve per lane");
    Ok(RunOn {
        curve,
        ends,
        pcurves,
        deviation,
    })
}

/// The curves `ask` gives up to a parameter beyond `at`, asked for as far as `reached` finds its place on them, with
/// that place: first up to `at + step`, then each time [`REACH_GROWTH`] times as far, at most [`REACH_ATTEMPTS`] times.
/// None where `ask` gives none on the way or the last do not hold the place.
///
/// # Preconditions
/// `step` is finite and not zero: its sign is the end beyond which the curves are asked for.
///
/// # Cost
/// `ask` and `reached` once per attempt.
fn asked_until<T>(
    at: f64,
    step: f64,
    ask: impl Fn(f64) -> Option<CurveContinuation>,
    reached: impl Fn(&CurveContinuation) -> Option<T>,
) -> Option<(CurveContinuation, T)> {
    let mut reach = step;
    for _ in 0..REACH_ATTEMPTS {
        let path = ask(at + reach)?;
        if let Some(found) = reached(&path) {
            return Some((path, found));
        }
        reach *= REACH_GROWTH;
    }
    None
}

/// The curve of `edge` with the curves of its lanes, grown across the end of its data at its end `end` (0 at t0, 1 at
/// t1) until `reached` finds its place on them, with that place. `distance` is a length the place lies at least away
/// from the end, in mm; `prior` holds the curves grown at the other end before, which the new ones hold as well.
/// None where the curve does not end there with its data ([`Curve::given`]) or has no continuation
/// ([`FaceAlgorithmsEdgeRef::continuation`]), it stands still at the end of the edge, what lies beyond is no
/// continuation of it, or the place is not on it as far as [`REACH_ATTEMPTS`] go. The data may reach beyond the end of
/// the edge, which can be a part of its curve; they grow from where they end.
///
/// # Preconditions
/// The edge has two lanes; `distance` > 0.
///
/// # Cost
/// [`FaceAlgorithmsEdgeRef::extended_beyond`] and `reached` once per attempt; the branch is traced once.
pub(crate) fn grown_until<T>(
    edge: EdgeRef<'_>,
    end: usize,
    distance: f64,
    prior: Option<&CurveContinuation>,
    reached: impl Fn(&CurveContinuation) -> Option<T>,
) -> Option<(CurveContinuation, T)> {
    let continuation = edge.continuation()?;
    let given = prior.map_or(edge.curve(), |grown| &grown.curve).given();
    let range = given.range?;
    let (at, limit, ends, beyond) = [
        (edge.t0(), given.start, range.lo(), -1.0),
        (edge.t1(), given.end, range.hi(), 1.0),
    ][end];
    if limit != Some(DomainLimit::EndOfData) {
        return None;
    }
    let velocity = edge.curve().derivatives(at, 1).at(1);
    velocity.normalized()?;
    let step = REACH_FIRST * distance / velocity.length();
    let ask = |target: f64| {
        edge.extended_beyond(continuation.as_ref(), end, target, prior)
            .ok()
            .map(|result| result.joined)
    };
    asked_until(ends, beyond * step, ask, reached)
}

/// The foot of the vertex at the end `end` of the chosen lane: itself, without a distance.
pub(crate) fn at_vertex(chosen: &Chosen<'_>, end: usize) -> Foot {
    Foot {
        t: chosen.run.at(end),
        distance: 0.0,
    }
}

/// The foot on the chosen lane of the far end of the lane `other`, followed along it from its end `other_end`, whose
/// foot is `from`.
///
/// # Errors
/// As [`foot_of`]: also where the far end lies on the other side of the chosen lane than the distance.
///
/// # Cost
/// That of [`foot_of`].
pub(crate) fn foot_past(
    chosen: &Chosen<'_>,
    from: Foot,
    other: &Run<'_>,
    other_end: usize,
) -> Result<Foot, ExtendError> {
    let (near, far) = (other.at(other_end), other.at(1 - other_end));
    let curve = other.lane.edge().curve();
    foot_of(chosen, from, |share| curve.eval(near + (far - near) * share))
}

/// Whether the lane `other`, which joins the chosen lane at its end `end` with its own end `other_end`, leaves the
/// vertex towards the side of the distance: into the face where the chosen lane moves into it. Not where it runs along
/// the chosen lane or back beside it, within the linear resolution over the distance, or has no tangent there.
pub(crate) fn leaves_with_distance(chosen: &Chosen<'_>, end: usize, other: &Run<'_>, other_end: usize) -> bool {
    let (Ok((_, _, [across, _])), Some(travel)) = (chosen.placed(chosen.run.at(end), 0.0), other.tangent(other_end))
    else {
        return false;
    };
    let away = if other_end == 0 { travel } else { -travel };
    let towards = match compare_exact(
        chosen.signed,
        0.0,
        "a signed distance, not zero: its sign names the side",
    ) {
        Ordering::Less => -across,
        Ordering::Greater | Ordering::Equal => across,
    };
    match away.side_within(towards, chosen.signed.abs(), LINEAR_RESOLUTION) {
        Comparison::Greater => true,
        Comparison::Within | Comparison::Less => false,
    }
}

/// The place of the chosen lane that a moving point lies opposite in the end, with the distance of the point from the
/// lane there: its foot. `grown_to` gives the point at a share of its way, e.g. the end of an edge that grows from a
/// vertex of the lane; `from` is the foot of the point at none of it.
///
/// # Errors
/// [`ExtendError::SidesDoNotMeet`] where the point lies opposite no place; the failure of a point at a distance from
/// the lane.
///
/// # Cost
/// A geodesic per step of Newton.
fn foot_of(chosen: &Chosen<'_>, from: Foot, grown_to: impl Fn(f64) -> Vec3) -> Result<Foot, ExtendError> {
    let system = |share: f64, x: &[f64; 2]| {
        let (moved, place, axes) = chosen.placed(x[0], x[1])?;
        let gap = place - grown_to(share);
        Ok((
            axes.map(|axis| gap.dot(axis)),
            axes.map(|axis| [moved.along.dot(axis), moved.across.dot(axis)]),
            gap.length(),
        ))
    };
    // The point lies on the side of the distance.
    let outside = compare_exact(
        chosen.signed,
        0.0,
        "a signed distance, not zero: its sign names the side",
    );
    let (lower, upper) = match outside {
        Ordering::Greater => (0.0, f64::INFINITY),
        Ordering::Less | Ordering::Equal => (f64::NEG_INFINITY, 0.0),
    };
    match tracked(
        system,
        [from.t, from.distance],
        [from.t, chosen.signed],
        [f64::NEG_INFINITY, lower],
        [f64::INFINITY, upper],
    ) {
        Ok([t, distance]) => Ok(Foot { t, distance }),
        Err(Some(error)) => Err(error),
        Err(None) => Err(ExtendError::SidesDoNotMeet(chosen.run.lane.edge().id())),
    }
}

/// What becomes of the vertex between two lanes of a loop that follow each other ([`moved_end`]).
pub(crate) enum Corner {
    /// Nothing changes there.
    Kept,
    /// The vertex moves to `point`: the lane before ends at `exit` of its curve, the lane after begins at `entry` of
    /// its; for a chosen lane the place it has the point opposite at the distance.
    Moved { exit: f64, entry: f64, point: Vec3 },
    /// The vertex stays and a new edge joins it to the end of the chosen lane beside it, which lies at `point`,
    /// opposite the foot `at` of that lane. For the lane on the other side of the vertex nothing changes.
    Joined { at: Foot, point: Vec3, by: Lateral },
}

/// The new edge between a vertex that stays and the moved end of a chosen lane.
pub(crate) enum Lateral {
    /// The path on the face from the kept vertex to the moved end, its directed range and the deviation of the fit.
    Path {
        path: PCurve,
        range: (f64, f64),
        deviation: f64,
    },
    /// The end of a shared Edge whose growth is stored in [`Growths`]. The two tangents point back along the
    /// Edge from the original and the new corner, respectively.
    Along {
        edge: EdgeId,
        end: usize,
        tangents: [Vec3; 2],
    },
}

/// The distance at one end of a moved Lane, with tangents only where a shared Edge grows along itself.
/// Collected in Lane order from the two corners by the boundary planner.
#[derive(Clone, Copy)]
struct EndOffset {
    distance: f64,
    side: Option<[Vec3; 2]>,
}

/// An edge of a new boundary before it exists.
struct PlannedEdge {
    curve: Curve,
    t0: f64,
    t1: f64,
    /// The planned vertices at t0 and at t1; none for a ring edge, which has no vertex.
    ends: [Option<usize>; 2],
    tol: f64,
    name: Option<Name>,
}

/// A vertex of a new boundary before it exists.
enum PlannedVertex {
    /// A vertex of the world that stays.
    Kept(VertexId),
    /// A new vertex at a point, with the name of the vertex it replaces, if any.
    At(Vec3, Option<Name>),
}

/// The edge of a lane of a new boundary.
#[derive(Clone, Copy)]
enum Source {
    /// A planned edge.
    New(usize),
    /// An edge of the world: the boundary of a face extended before, on the curve this lane continues.
    Existing(EdgeId),
    /// The part of such an edge next to the vertex that stays, after the planned split of this index.
    Near(usize),
}

/// An edge of the world to split before the new boundaries are built: the boundary of a face extended before that
/// reaches further than the face that is joined to it now.
struct Split {
    edge: EdgeId,
    /// The parameter and the planned vertex of the split.
    t: f64,
    vertex: usize,
    /// Whether the part next to the vertex that stays is the one before `t`.
    near_first: bool,
}

/// A lane of a new boundary before it exists: its edge, the direction of travel, the curve in the parameter plane and
/// the range of the edge it runs over.
struct PlannedLane {
    edge: Source,
    direction: Direction,
    pcurve: PCurve,
    t0: f64,
    t1: f64,
}

/// A run of lanes of a loop to replace, with what replaces it.
struct Stretch {
    face: FaceId,
    from: LaneId,
    to: LaneId,
    lanes: Vec<PlannedLane>,
}

/// An edge of the world that takes more of its curve before the new boundaries are built: an edge between two faces
/// whose data ended where it grows ([`Grown`]), and the boundary of a face extended before that lies on that curve.
/// All pieces of one edge that grew carry one curve, so that they merge into one edge again.
struct Regrown {
    curve: Curve,
    /// The curve on it in the parameter plane of the faces of the edge, for each lane the edge has there.
    lanes: Vec<(FaceId, PCurve)>,
}

/// The plan of all new boundaries.
#[derive(Default)]
struct Plan {
    vertices: Vec<PlannedVertex>,
    edges: Vec<PlannedEdge>,
    regrown: BTreeMap<EdgeId, Regrown>,
    splits: Vec<Split>,
    stretches: Vec<Stretch>,
    /// Per edge between two faces and end of it that grows: the planned vertex at its new end and the planned edge of
    /// its new part, which the second of its faces takes over.
    shared: BTreeMap<(EdgeId, VertexId), (usize, usize)>,
    /// The planned edge of every chosen edge.
    moved: BTreeMap<EdgeId, usize>,
}

impl Plan {
    fn vertex(&mut self, vertex: PlannedVertex) -> usize {
        self.vertices.push(vertex);
        self.vertices.len() - 1
    }

    fn edge(&mut self, edge: PlannedEdge) -> usize {
        self.edges.push(edge);
        self.edges.len() - 1
    }
}

/// See [`crate::OperationsWorld::extend_edges`].
pub(crate) fn extend_edges(world: &mut World, edges: &[EdgeId], distance: f64) -> Result<Extended, ExtendError> {
    assert!(
        compare_exact(distance, 0.0, "a distance as given, checked as the precondition") == Ordering::Greater
            && distance.is_finite(),
        "a sheet is extended by a positive distance, got {distance}"
    );
    // With an error the world is what it was: the surfaces of its faces may grow below, and the plan is applied
    // before the grown faces are checked.
    let before = world.clone();
    let done = grown_and_checked(world, edges, distance);
    if done.is_err() {
        *world = before;
    }
    done
}

/// Extends the sheets of `world` at `edges` ([`extend_edges`]); with an error the world is left as it happens to be.
///
/// The surfaces first: a face whose surface has data over a window only gets more of them from its definition, as
/// often as the plan ends where those data end. Then the plan is applied, the vertices of the new boundaries take the
/// tolerance that holds their ends ([`hold_ends`]), and every face that grew is checked to be a valid face
/// ([`AnalysisWorld::check_faces`]): a boundary that is none covers a place of the surface twice; and whose surface
/// does not fold over itself inside it ([`AnalysisWorld::fold_check_faces`]): its definition goes on regularly only so
/// far.
fn grown_and_checked(world: &mut World, edges: &[EdgeId], distance: f64) -> Result<Extended, ExtendError> {
    let plan = loop {
        match planned(world, edges, distance) {
            Err(ExtendError::SurfaceEnds(face, DomainLimit::EndOfData)) => {
                let Some(larger) = world.face(face).surface().with_more_data() else {
                    return Err(ExtendError::SurfaceEnds(face, DomainLimit::EndOfData));
                };
                world.face_mut(face).set_surface(larger);
            }
            other => break other?,
        }
    };
    let mut grown: Vec<FaceId> = plan.stretches.iter().map(|stretch| stretch.face).collect();
    grown.sort_unstable();
    grown.dedup();
    let extended = applied(world, plan, edges);
    hold_ends(world, edges, &extended)?;
    for face in grown {
        if !world.check_faces(&[face]).is_empty() {
            return Err(ExtendError::CrossesItself(face));
        }
        if !world.fold_check_faces(&[face]).is_empty() {
            return Err(ExtendError::SurfaceEnds(face, DomainLimit::Folds));
        }
    }
    Ok(extended)
}

/// Raises the tolerance of the vertices of the new boundaries of `extended` to what lies off them (see the module). One
/// that holds its ends keeps its tolerance, also where a file gave it more than an operation may.
///
/// # Errors
/// [`ExtendError::SidesDoNotMeet`] where a vertex would need more than [`pm_numerics::MAX_LOCAL_TOL`], with the edge of
/// `edges` whose new edge ends nearest to it, the first of several.
///
/// # Cost
/// One evaluation per edge and per lane at each of the vertices, and at those raised once more.
fn hold_ends(world: &mut World, edges: &[EdgeId], extended: &Extended) -> Result<(), ExtendError> {
    let loose: BTreeSet<VertexId> = extended
        .edges
        .iter()
        .flat_map(|&edge| world.edge(edge).vertices())
        .filter(|vertex| exceeds_stored_tolerance(vertex.deviation(), vertex.tolerance()))
        .map(|vertex| vertex.id())
        .collect();
    seal_vertices(world, loose).map_err(|at| {
        let away = |moved: EdgeId| {
            let ends = world.edge(moved).vertices().map(|v| v.point().dist(at.position));
            total_order_key(smallest_exact(
                ends,
                f64::INFINITY,
                "distances to the ends of an edge, the smaller of which counts",
            ))
        };
        let chosen = edges.iter().zip(&extended.moved);
        let (&nearest, _) = chosen
            .min_by_key(|&(_, &moved)| away(moved))
            .expect("the edges that moved are those chosen");
        ExtendError::SidesDoNotMeet(nearest)
    })
}

/// The tolerance of a new part of `edge` whose curve in the parameter plane lies off it by `deviation`: at least that
/// of the edge, which it keeps also where a file gave it more than an operation may.
///
/// # Errors
/// [`ExtendError::SidesDoNotMeet`] where it lies off by more than the edge and than [`pm_numerics::MAX_LOCAL_TOL`]: the
/// curve left the surface of the face on the way to its new end.
///
/// # Cost
/// O(1).
fn grown_tolerance(edge: EdgeRef<'_>, deviation: f64) -> Result<f64, ExtendError> {
    let farther = compare_exact(
        deviation,
        edge.tolerance(),
        "a measured deviation against the tolerance the edge has, which its new part keeps",
    ) == Ordering::Greater;
    if farther && exceeds_local_tolerance(deviation) {
        return Err(ExtendError::SidesDoNotMeet(edge.id()));
    }
    Ok(floored_tolerance(larger_tolerance(edge.tolerance(), deviation)))
}

/// The plan of the new boundaries of the faces at `edges`, read from the world without changing it.
fn planned(world: &World, edges: &[EdgeId], distance: f64) -> Result<Plan, ExtendError> {
    let mut chosen: Vec<LaneId> = Vec::with_capacity(edges.len());
    for &edge in edges {
        let mut lanes = world.edge(edge).lanes();
        match (lanes.next(), lanes.next()) {
            (Some(lane), None) => chosen.push(lane.id()),
            _ => return Err(ExtendError::NotBoundary(edge)),
        }
    }
    chosen.sort_unstable();
    chosen.dedup();
    // The loops with a chosen lane, each once, in the order of their first chosen lane.
    let mut loops = Vec::new();
    for &lane in &chosen {
        let id = world.lane(lane).r#loop().id();
        if !loops.contains(&id) {
            loops.push(id);
        }
    }
    let mut plan = Plan::default();
    let mut growths = Growths::default();
    let mut cornered = Vec::with_capacity(loops.len());
    for &id in &loops {
        let runs: Vec<Run<'_>> = world.r#loop(id).lanes().map(Run::of).collect();
        let picked = runs
            .iter()
            .map(|run| {
                chosen
                    .binary_search(&run.lane.id())
                    .is_ok()
                    .then(|| Chosen::new(*run, distance))
                    .transpose()
            })
            .collect::<Result<Vec<Option<Chosen<'_>>>, ExtendError>>()?;
        let corners = corners(&runs, &picked, distance, &mut growths)?;
        cornered.push((runs, picked, corners));
    }
    // Every growth is known now: the new boundaries take the curve each edge grows along as it is in the end,
    // extended across both ends where the edge grows at both.
    for (runs, picked, corners) in &cornered {
        stretches(world, runs, picked, corners, &growths, &mut plan)?;
    }
    Ok(plan)
}

/// The corners of a loop of a sheet: `corners[i]` is what becomes of the vertex between lane i and the lane after it
/// ([`moved_end`]). A lane that is not chosen grows along itself where its edge lies between two faces of the sheet.
fn corners(
    runs: &[Run<'_>],
    picked: &[Option<Chosen<'_>>],
    distance: f64,
    growths: &mut Growths,
) -> Result<Vec<Corner>, ExtendError> {
    let n = runs.len();
    let between_faces = |edge: EdgeRef<'_>| edge.lanes().count() != 1;
    (0..n)
        .map(|i| {
            let j = (i + 1) % n;
            moved_end(
                [&runs[i], &runs[j]],
                [picked[i].as_ref(), picked[j].as_ref()],
                distance,
                &between_faces,
                growths,
            )
        })
        .collect()
}

/// What becomes of the vertex between the lanes `runs` of a loop, the one before it and the one after it, where the
/// chosen lanes among them (`picked`, with their points at a distance) move across their face by the signed
/// `distance` (to the outside where positive, into the face where negative): the table of new vertices of the module.
///
/// | What joins a chosen lane at the vertex | The corner |
/// |---|---|
/// | nothing: the lane is a ring | [`Corner::Kept`]: its offset closes |
/// | a lane that is not chosen either | [`Corner::Kept`] |
/// | a chosen lane, at an angle | [`Corner::Moved`] to the point at the distance from both: a mitre |
/// | a chosen lane that continues it smoothly | [`Corner::Moved`] to the end of the geodesic that leaves the vertex perpendicularly, after the distance |
/// | a free Lane with no data beyond its Vertex | [`Corner::Joined`] by a path of constant geodesic curvature |
/// | a lane that is not chosen and continues it smoothly | [`Corner::Joined`] by that geodesic ([`Lateral::Path`]): the vertex stays |
/// | a lane that is not chosen, at an angle, whose edge grows along itself (`grows`) | [`Corner::Joined`] along its curve grown by the distance ([`Lateral::Along`]) |
/// | any other lane that is not chosen, at an angle | [`Corner::Moved`] to the point of its curve at the distance from the chosen lane, on the edge or beyond its vertex |
///
/// # Errors
/// [`ExtendError::SidesDoNotMeet`] where a point at the distance does not exist; [`ExtendError::EdgeEnds`] where the
/// curve of a lane that is not chosen ends before it lies at the distance; the failures of a point at the distance
/// from a chosen lane ([`failed`]).
///
/// # Cost
/// Nothing for a corner that is kept; otherwise one point problem of a few geodesics per step of Newton, or a
/// geodesic of the distance, or the growth of an edge ([`grown`]).
pub(crate) fn moved_end(
    [before, after]: [&Run<'_>; 2],
    picked: [Option<&Chosen<'_>>; 2],
    distance: f64,
    grows: &dyn Fn(EdgeRef<'_>) -> bool,
    growths: &mut Growths,
) -> Result<Corner, ExtendError> {
    if before.lane.end_vertex().is_none() {
        // A ring edge: its offset closes on itself.
        return Ok(Corner::Kept);
    }
    match picked {
        [None, None] => Ok(Corner::Kept),
        [Some(a), Some(b)] => mitre(a, b, distance),
        [Some(a), None] => side(a, 1, after, 0, distance, grows, growths),
        [None, Some(b)] => side(b, 0, before, 1, distance, grows, growths),
    }
}

/// Whether two lanes that follow each other continue each other smoothly at their vertex, so that offsets of both by
/// the signed `distance` end at the same point: the tangents there differ by less than moves a point at the distance
/// by the linear resolution. An end without a tangent is not smooth.
fn smooth(before: &Run<'_>, after: &Run<'_>, distance: f64) -> bool {
    match (before.tangent(1), after.tangent(0)) {
        (Some(a), Some(b)) => a.is_same_direction_within(b, distance.abs(), LINEAR_RESOLUTION),
        _ => false,
    }
}

/// The corner between two chosen lanes: the point at the signed distance from both.
fn mitre(before: &Chosen<'_>, after: &Chosen<'_>, distance: f64) -> Result<Corner, ExtendError> {
    if smooth(&before.run, &after.run, distance) {
        let (_, point, _) = before.placed(before.run.exit, before.signed)?;
        return Ok(Corner::Moved {
            exit: before.run.exit,
            entry: after.run.entry,
            point,
        });
    }
    let (exit, entry, point) = meets_chosen(before, after)?;
    Ok(Corner::Moved { exit, entry, point })
}

/// The corner between a chosen lane, at its end `end`, and the lane `other` that is not chosen and joins it there with
/// its end `other_end`, for the signed `distance`; `grows` tells whether the edge of `other` grows along itself.
fn side(
    chosen: &Chosen<'_>,
    end: usize,
    other: &Run<'_>,
    other_end: usize,
    distance: f64,
    grows: &dyn Fn(EdgeRef<'_>) -> bool,
    growths: &mut Growths,
) -> Result<Corner, ExtendError> {
    let run = &chosen.run;
    let (before, after) = if end == 1 { (run, other) } else { (other, run) };
    let at = run.at(end);
    if smooth(before, after, distance) {
        // The end of the chosen lane takes its own path: the geodesic perpendicular to it, out of the face for a
        // positive distance and into it for a negative one.
        let uv = run.lane.pcurve().eval(at);
        let inward = run
            .lane
            .inward(at)
            .normalized()
            .expect("a regular lane has a direction into its face");
        let into_face = compare_exact(
            distance,
            0.0,
            "a signed distance as given, not zero: its sign names the side",
        ) == Ordering::Less;
        let direction = if into_face { inward } else { -inward };
        let length = distance.abs();
        let (path, deviation) = run
            .surface()
            .geodesic_curve(uv, direction, length)
            .map_err(|error| failed(chosen.face(), error))?;
        let reached = path.eval(length);
        return Ok(Corner::Joined {
            at: Foot {
                t: at,
                distance: chosen.signed,
            },
            point: run.surface().eval(reached.x, reached.y),
            by: Lateral::Path {
                path,
                range: (0.0, length),
                deviation,
            },
        });
    }
    let edge = other.lane.edge();
    if !grows(edge) {
        let (place, parameter, point) = match meets_neighbour(chosen, at_vertex(chosen, end), other, other_end) {
            Err(ExtendError::EdgeEnds(_))
                if compare_exact(distance, 0.0, "a signed distance as given, positive for growth")
                    == Ordering::Greater =>
            {
                return continued_corner(chosen, end, other, other_end);
            }
            result => result?,
        };
        let (exit, entry) = if end == 1 {
            (place, parameter)
        } else {
            (parameter, place)
        };
        return Ok(Corner::Moved { exit, entry, point });
    }
    // An edge between two faces grows by the distance along itself; the chosen lane ends opposite its new end.
    let from = other.at(other_end);
    let which = grown(other.lane, from, other.beyond(other_end), distance, growths)?;
    let (along, to) = growths.extent(edge.id(), which);
    let tangent = |curve: &Curve, t| {
        curve
            .derivative(t)
            .normalized()
            .map(|unit| unit * (-other.beyond(other_end)))
            .ok_or(ExtendError::EdgeEnds(edge.id()))
    };
    Ok(Corner::Joined {
        at: foot_of(chosen, at_vertex(chosen, end), |share| {
            along.curve.eval(from + (to - from) * share)
        })?,
        point: along.curve.eval(to),
        by: Lateral::Along {
            edge: edge.id(),
            end: which,
            tangents: [tangent(edge.curve(), from)?, tangent(&along.curve, to)?],
        },
    })
}

/// The corner where a free boundary runs out of data at its vertex. The original boundary stays in place.
/// On its continuation, the parameter speed and geodesic curvature are those at the vertex. The intersection
/// with the moved edge and the new lateral path use this same continuation.
///
/// # Errors
/// [`ExtendError::EdgeEnds`] if the path would turn back, bypass existing data or cross a geometric limit.
/// Otherwise the failures of [`meets_chosen`] and fitting the path.
fn continued_corner(chosen: &Chosen<'_>, end: usize, other: &Run<'_>, other_end: usize) -> Result<Corner, ExtendError> {
    let side = Chosen::new(*other, 0.0)?;
    let (t, to, point) = if end == 1 {
        meets_chosen(chosen, &side)?
    } else {
        let (s, t, point) = meets_chosen(&side, chosen)?;
        (t, s, point)
    };
    let from = other.at(other_end);
    let edge = other.lane.edge();
    let (lo, hi) = ordered(from, to);
    // Include the original edge so the domain has positive width even when it ends exactly at the vertex.
    let fixed = other.at(1 - other_end);
    let ends_here = match compare_parameters(to, from) {
        Comparison::Within => false,
        Comparison::Less if compare_parameters(fixed, from) == Comparison::Greater => {
            let domain = edge.curve().domain(to, fixed);
            domain.start == Some(DomainLimit::EndOfData)
                && domain
                    .range
                    .is_some_and(|r| compare_parameters(r.lo(), from) == Comparison::Within)
        }
        Comparison::Greater if compare_parameters(fixed, from) == Comparison::Less => {
            let domain = edge.curve().domain(fixed, to);
            domain.end == Some(DomainLimit::EndOfData)
                && domain
                    .range
                    .is_some_and(|r| compare_parameters(r.hi(), from) == Comparison::Within)
        }
        Comparison::Less | Comparison::Greater => false,
    };
    if !ends_here {
        return Err(ExtendError::EdgeEnds(edge.id()));
    }
    let foot = |t| Foot { t, distance: 0.0 };
    let (path, deviation) = side
        .offsets
        .curve(foot(lo), foot(hi), false)
        .map_err(|error| failed(chosen.face(), error))?;
    Ok(Corner::Joined {
        at: Foot {
            t,
            distance: chosen.signed,
        },
        point,
        by: Lateral::Path {
            path,
            range: (from, to),
            deviation,
        },
    })
}

/// Plans the stretches of a loop: every run of lanes that change (chosen ones, and boundary lanes that grow at an
/// end) is replaced by its new lanes.
fn stretches(
    world: &World,
    runs: &[Run<'_>],
    picked: &[Option<Chosen<'_>>],
    corners: &[Corner],
    growths: &Growths,
    plan: &mut Plan,
) -> Result<(), ExtendError> {
    let n = runs.len();
    let before = |i: usize| &corners[(i + n - 1) % n];
    // A lane changes if it is chosen or a corner moves one of its ends.
    let changes = |i: usize| {
        picked[i].is_some() || matches!(before(i), Corner::Moved { .. }) || matches!(&corners[i], Corner::Moved { .. })
    };
    let changed: Vec<bool> = (0..n).map(changes).collect();
    if !changed.contains(&true) {
        return Ok(());
    }
    // The start of the first stretch: a changed lane after an unchanged one, or after a corner that keeps its vertex;
    // none in a loop that changes as a whole, which is replaced closed, begun at its first lane.
    let breaks = |i: usize| !changed[(i + n - 1) % n] || !matches!(before(i), Corner::Moved { .. });
    let whole = (0..n).all(|i| changed[i] && !breaks(i));
    let first = if whole {
        0
    } else {
        (0..n)
            .find(|&i| changed[i] && breaks(i))
            .expect("a loop that does not change as a whole begins a stretch")
    };
    let face = runs[0].lane.face().id();
    // The box of the new loop in the parameter plane and how far the loop leads on from its start to its end (around
    // a periodic surface by a period): of the lanes that stay, and below of those planned.
    let mut extent = Box2::empty();
    let mut travel = Vec2::ZERO;
    for (run, _) in runs.iter().zip(&changed).filter(|(_, changed)| !**changed) {
        let (lo, hi) = ordered(run.entry, run.exit);
        extent = extent.union(&run.lane.pcurve().bounding_box(lo, hi));
        travel = travel + (run.lane.pcurve().eval(run.exit) - run.lane.pcurve().eval(run.entry));
    }
    // The planned vertex at every corner that moves, made when the lane before it is planned.
    let mut at_corner: BTreeMap<usize, usize> = BTreeMap::new();
    let mut k = 0;
    while k < n {
        let i = (first + k) % n;
        if !changed[i] {
            k += 1;
            continue;
        }
        // The stretch from lane i on: up to the last changed lane before a corner that keeps its vertex.
        let mut length = 1;
        while k + length < n
            && changed[(i + length) % n]
            && matches!(&corners[(i + length - 1) % n], Corner::Moved { .. })
        {
            length += 1;
        }
        let mut lanes = Vec::new();
        for m in 0..length {
            let at = (i + m) % n;
            let run = &runs[at];
            let chosen = picked[at].as_ref();
            let (entering, leaving) = (before(at), &corners[at]);
            let kept = |end: usize| {
                let vertex = if end == 0 {
                    run.lane.start_vertex()
                } else {
                    run.lane.end_vertex()
                };
                vertex.map(|v| v.id())
            };
            // The parameters of the new lane, for a chosen one the distances there, and the planned vertices at its
            // ends, in the direction of travel.
            let mut ends: [Option<usize>; 2] = [None, None];
            let mut range = [run.entry, run.exit];
            let mut offsets = chosen.map(|chosen| {
                [EndOffset {
                    distance: chosen.signed,
                    side: None,
                }; 2]
            });
            let mut laterals: [Option<(&Lateral, Vec3)>; 2] = [None, None];
            for (end, corner) in [(0, entering), (1, leaving)] {
                let corner_index = if end == 0 { (at + n - 1) % n } else { at };
                match (corner, &mut offsets) {
                    // A new edge at a vertex that stays belongs to the chosen lane beside it.
                    (Corner::Kept, _) | (Corner::Joined { .. }, None) => {
                        // A ring edge has no vertex.
                        ends[end] = kept(end).map(|vertex| plan.vertex(PlannedVertex::Kept(vertex)));
                    }
                    (Corner::Moved { exit, entry, point }, _) => {
                        range[end] = if end == 0 { *entry } else { *exit };
                        let name = kept(end).and_then(|v| world.vertex(v).name().cloned());
                        ends[end] = Some(match at_corner.get(&corner_index) {
                            Some(&vertex) => vertex,
                            None => {
                                let vertex = plan.vertex(PlannedVertex::At(*point, name));
                                at_corner.insert(corner_index, vertex);
                                vertex
                            }
                        });
                    }
                    (Corner::Joined { at: foot, point, by }, Some(offsets)) => {
                        range[end] = foot.t;
                        offsets[end].distance = foot.distance;
                        if let Lateral::Along { tangents, .. } = by {
                            offsets[end].side = Some(*tangents);
                        }
                        // The vertex at the moved end is made with the lateral edge below.
                        laterals[end] = Some((by, *point));
                    }
                }
            }
            // A moved edge covers no place of its curve twice: between its feet it runs over one period of a closed
            // curve at most, as a ring does. Known before any curve is fitted.
            if chosen.is_some()
                && let Some(period) = run.lane.edge().curve().period()
            {
                match compare_parameters((range[1] - range[0]).abs(), period) {
                    Comparison::Less | Comparison::Within => {}
                    Comparison::Greater => return Err(ExtendError::CrossesItself(face)),
                }
            }
            if let Some(path) = laterals[0] {
                let vertex = kept(0).expect("a lateral edge starts at a vertex");
                let (lateral, moved_end) = lateral_lanes(world, run, 0, path, vertex, growths, plan)?;
                ends[0] = Some(moved_end);
                lanes.extend(lateral);
            }
            let mut after = Vec::new();
            if let Some(path) = laterals[1] {
                let vertex = kept(1).expect("a lateral edge ends at a vertex");
                let (lateral, moved_end) = lateral_lanes(world, run, 1, path, vertex, growths, plan)?;
                ends[1] = Some(moved_end);
                after = lateral;
            }
            lanes.push(new_lane(run, chosen.zip(offsets), range, ends, plan)?);
            lanes.extend(after);
        }
        for lane in &lanes {
            extent = extent.union(&lane.pcurve.bounding_box(lane.t0, lane.t1));
            let (entry, exit) = match lane.direction {
                Direction::Along => (lane.t0, lane.t1),
                Direction::Against => (lane.t1, lane.t0),
            };
            travel = travel + (lane.pcurve.eval(exit) - lane.pcurve.eval(entry));
        }
        plan.stretches.push(Stretch {
            face,
            from: runs[i].lane.id(),
            to: runs[(i + length - 1) % n].lane.id(),
            lanes,
        });
        k += length;
    }
    // Around a periodic surface a face with sides may grow by less than what is left of a turn: after a whole turn
    // it would lie on itself. A loop that runs around the surface (it ends a period from where it began) has no sides
    // in that direction and is as wide as the period by its nature.
    let (around_u, around_v) = runs[0].surface().periods();
    let along = [
        (around_u, extent.max.x - extent.min.x, travel.x),
        (around_v, extent.max.y - extent.min.y, travel.y),
    ];
    for (period, width, led) in along {
        let Some(period) = period else {
            continue;
        };
        let resolution = parameter_resolution_at(period);
        // A loop leads on by whole periods: by none, by one, or by more. Half a period tells none from one, one and
        // a half tell one from more.
        let closes = match compare_with_tolerance(led.abs(), period / 2.0, resolution) {
            Comparison::Less => true,
            Comparison::Within | Comparison::Greater => false,
        };
        let once_at_most = match compare_with_tolerance(led.abs(), period + period / 2.0, resolution) {
            Comparison::Less => true,
            Comparison::Within | Comparison::Greater => false,
        };
        // A face exactly as wide as the period would meet itself along a line: it lies on itself there.
        let fits = match compare_with_tolerance(width, period, resolution) {
            Comparison::Less => true,
            Comparison::Within | Comparison::Greater => false,
        };
        // A loop with sides in this direction is narrower than the period; one that leads around the surface does
        // so once: after the first turn the face would lie on itself.
        if (closes && !fits) || !once_at_most {
            return Err(ExtendError::CrossesItself(face));
        }
    }
    Ok(())
}

/// The new lane of the lane `run` over the parameters `range` (start and end in the direction of travel) between the
/// planned vertices `ends`: for a chosen lane, given with the distances at its two ends, its moved curve between the
/// feet of that range and those distances; otherwise the lane on its own curve with a new range.
fn new_lane(
    run: &Run<'_>,
    chosen: Option<(&Chosen<'_>, [EndOffset; 2])>,
    range: [f64; 2],
    ends: [Option<usize>; 2],
    plan: &mut Plan,
) -> Result<PlannedLane, ExtendError> {
    let edge = run.lane.edge();
    let forward = match run.lane.direction() {
        Direction::Along => Ordering::Less,
        Direction::Against => Ordering::Greater,
    };
    // A lane whose ends passed each other: its sides met before the distance.
    if compare_parameters(range[0], range[1]) == Comparison::Within
        || compare_exact(
            range[0],
            range[1],
            "the ends of a new lane in the direction of travel, checked to follow it",
        ) != forward
    {
        return Err(ExtendError::SidesDoNotMeet(edge.id()));
    }
    let (lo, hi) = ordered(range[0], range[1]);
    let name = edge.name().cloned();
    let surface = run.surface();
    let Some((chosen, offsets)) = chosen else {
        // The lane keeps its curve, which goes on: its new end was found on it. Its curve in the parameter plane
        // holds at a place of its old range within the new one.
        let at = clamp_exact(edge.t0(), lo, hi, "the start of an edge held to its new range");
        let (pcurve, deviation) = edge
            .curve()
            .continued_pcurve(surface, run.lane.pcurve(), (lo, hi), at, edge.tolerance())
            .map_err(|_| ExtendError::EdgeEnds(edge.id()))?;
        let (start, end) = match run.lane.direction() {
            Direction::Along => (ends[0], ends[1]),
            Direction::Against => (ends[1], ends[0]),
        };
        let index = plan.edge(PlannedEdge {
            curve: edge.curve().clone(),
            t0: lo,
            t1: hi,
            ends: [start, end],
            tol: grown_tolerance(edge, deviation)?,
            name,
        });
        return Ok(PlannedLane {
            edge: Source::New(index),
            direction: run.lane.direction(),
            pcurve,
            t0: lo,
            t1: hi,
        });
    };
    // The feet in the order of the curve: a lane that runs against its curve starts at the upper one.
    let order = match run.lane.direction() {
        Direction::Along => [0, 1],
        Direction::Against => [1, 0],
    };
    let [from, to] = order.map(|end| Foot {
        t: range[end],
        distance: offsets[end].distance,
    });
    let (moved, deviation) = if ends[0].is_none() {
        chosen.offsets.curve(from, to, true)
    } else {
        chosen
            .offsets
            .curve_with_sides(from, to, order.map(|end| offsets[end].side))
    }
    .map_err(|error| failed(chosen.face(), error))?;
    let tol = floored_tolerance(larger_tolerance(edge.tolerance(), deviation));
    let (curve, t0, t1, along, pcurve) = edge_curve(surface, moved, (lo, hi));
    // `along`: whether the new curve runs from the lower parameter of the old one to the higher.
    let direction = match (run.lane.direction(), along) {
        (Direction::Along, Direction::Along) | (Direction::Against, Direction::Against) => Direction::Along,
        _ => Direction::Against,
    };
    let (start, end) = match direction {
        Direction::Along => (ends[0], ends[1]),
        Direction::Against => (ends[1], ends[0]),
    };
    let index = plan.edge(PlannedEdge {
        curve,
        t0,
        t1,
        ends: [start, end],
        tol,
        name,
    });
    plan.moved.insert(edge.id(), index);
    Ok(PlannedLane {
        edge: Source::New(index),
        direction,
        pcurve,
        t0,
        t1,
    })
}

/// The curve in the parameter plane of `face` among those joined for the two faces of an edge ([`Grown`]).
fn on_face(joined: &[(FaceId, PCurve); 2], face: FaceId) -> &PCurve {
    let (_, pcurve) = joined
        .iter()
        .find(|(of, _)| *of == face)
        .expect("the curves joined for an edge are those of its two faces");
    pcurve
}

/// The boundary edge of the other face of `edge` that already lies on the curve `edge` grows along, from `vertex` on,
/// where the parameter of that curve is `from`: the new part `edge` got when that face was extended before. It has
/// the parameter of that curve and lies on it over a shared interval longer than the parameter resolution,
/// checked at the far end of the overlap and at its midpoint.
fn rim_along<'w>(
    world: &'w World,
    edge: EdgeRef<'w>,
    along: &Grown,
    vertex: VertexId,
    face: FaceId,
    (from, to): (f64, f64),
) -> Option<EdgeRef<'w>> {
    world.vertex(vertex).edges().find(|other| {
        let mut lanes = other.lanes();
        let (Some(lane), None) = (lanes.next(), lanes.next()) else {
            return false;
        };
        let starts =
            |at: Option<VertexId>, t: f64| at == Some(vertex) && compare_parameters(t, from) == Comparison::Within;
        let first = starts(other.start().map(|v| v.id()), other.t0());
        if other.id() == edge.id()
            || lane.face().id() == face
            || !edge.lanes().any(|of| of.face().id() == lane.face().id())
            || !(first || starts(other.end().map(|v| v.id()), other.t1()))
        {
            return false;
        }
        let rim = Range::new(other.t0(), other.t1());
        let Some(overlap) = rim.overlap(Range::spanning(from, to)) else {
            return false;
        };
        let upto = if first { overlap.hi() } else { overlap.lo() };
        let tol = larger_tolerance(other.tolerance(), LINEAR_RESOLUTION);
        [overlap.middle(), upto]
            .into_iter()
            .all(|t| other.curve().eval(t).coincides(along.curve.eval(t), tol))
    })
}

/// The lanes of the lateral edge at the end `end` of the chosen lane `run`, in the direction of travel, and the
/// planned vertex at the moved end of the chosen lane, which lies at `point`. `vertex` is the vertex that stays.
fn lateral_lanes(
    world: &World,
    run: &Run<'_>,
    end: usize,
    (by, point): (&Lateral, Vec3),
    vertex: VertexId,
    growths: &Growths,
    plan: &mut Plan,
) -> Result<(Vec<PlannedLane>, usize), ExtendError> {
    let surface = run.surface();
    let face = run.lane.face().id();
    // Away from the vertex that stays: with the travel before the start of the chosen lane, against it after its end.
    let away = if end == 0 { Direction::Along } else { Direction::Against };
    match by {
        Lateral::Path { path, range, deviation } => {
            let kept = plan.vertex(PlannedVertex::Kept(vertex));
            let moved = plan.vertex(PlannedVertex::At(point, None));
            let (curve, t0, t1, along, pcurve) = edge_curve(surface, path.clone(), *range);
            let ends = match along {
                Direction::Along => [Some(kept), Some(moved)],
                Direction::Against => [Some(moved), Some(kept)],
            };
            let edge = plan.edge(PlannedEdge {
                curve,
                t0,
                t1,
                ends,
                tol: floored_tolerance(*deviation),
                name: None,
            });
            let direction = if along == away {
                Direction::Along
            } else {
                Direction::Against
            };
            Ok((
                vec![PlannedLane {
                    edge: Source::New(edge),
                    direction,
                    pcurve,
                    t0,
                    t1,
                }],
                moved,
            ))
        }
        Lateral::Along { edge, end: which, .. } => {
            let (along, to) = growths.extent(*edge, *which);
            let on = world.edge(*edge);
            let own = on
                .lanes()
                .find(|lane| lane.face().id() == face)
                .expect("the edge that joins a lane of a face has a lane in that face");
            let from = if *which == 0 { on.t0() } else { on.t1() };
            // The lane of this face on the curve of the edge from `a` to `b`, away from the vertex that stays, on the
            // edge `source`; with the deviation of its curve in the parameter plane.
            let lane_on = |a: f64, b: f64, source: Source| -> Result<(PlannedLane, f64), ExtendError> {
                let (lo, hi) = ordered(a, b);
                // The curve of the lane holds at the vertex that stays: it is continued from there, also for a piece
                // that begins further on.
                let reach = (
                    smaller_exact(
                        lo,
                        from,
                        "the start of a piece against the place its curve is continued from",
                    ),
                    larger_exact(
                        hi,
                        from,
                        "the end of a piece against the place its curve is continued from",
                    ),
                );
                let (pcurve, deviation) = match &along.joined {
                    // More of the curve came with the curves of both lanes.
                    Some(joined) => {
                        let pcurve = on_face(joined, face).clone();
                        let deviation = along.curve.deviation_on_surface(surface, &pcurve, lo, hi);
                        (pcurve, deviation)
                    }
                    None => along
                        .curve
                        .continued_pcurve(surface, own.pcurve(), reach, from, on.tolerance())
                        .map_err(|_| ExtendError::EdgeEnds(*edge))?,
                };
                let ascending = compare_exact(a, b, "the ends of a piece of a curve, which differ") == Ordering::Less;
                let direction = if ascending == (away == Direction::Along) {
                    Direction::Along
                } else {
                    Direction::Against
                };
                Ok((
                    PlannedLane {
                        edge: source,
                        direction,
                        pcurve,
                        t0: lo,
                        t1: hi,
                    },
                    deviation,
                ))
            };
            // A new edge on the curve from `a` at the planned vertex `first` to `b` at the planned vertex `second`,
            // with the lane of this face on it.
            let new_piece = |plan: &mut Plan, a: f64, b: f64, first: usize, second: usize| {
                let (lo, hi) = ordered(a, b);
                let ascending = compare_exact(a, b, "the ends of a piece of a curve, which differ") == Ordering::Less;
                let index = plan.edges.len();
                let (lane, deviation) = lane_on(a, b, Source::New(index))?;
                plan.edge(PlannedEdge {
                    curve: along.curve.clone(),
                    t0: lo,
                    t1: hi,
                    ends: if ascending {
                        [Some(first), Some(second)]
                    } else {
                        [Some(second), Some(first)]
                    },
                    tol: grown_tolerance(on, deviation)?,
                    name: None,
                });
                Ok::<_, ExtendError>((lane, index))
            };
            // Only a continuation joined to the original data can replace the original Curve.
            if let Some(joined) = &along.joined
                && !growths.separate.contains_key(&(*edge, *which))
            {
                plan.regrown.entry(*edge).or_insert_with(|| Regrown {
                    curve: along.curve.clone(),
                    lanes: joined.to_vec(),
                });
            }
            // The other face of the edge grew in this call: its new part is the edge between the two.
            if let Some(&(moved, shared)) = plan.shared.get(&(*edge, vertex)) {
                let (lane, _) = lane_on(from, to, Source::New(shared))?;
                return Ok((vec![lane], moved));
            }
            let Some(rim) = rim_along(world, on, along, vertex, face, (from, to)) else {
                let kept = plan.vertex(PlannedVertex::Kept(vertex));
                let moved = plan.vertex(PlannedVertex::At(point, None));
                let (lane, index) = new_piece(plan, from, to, kept, moved)?;
                plan.shared.insert((*edge, vertex), (moved, index));
                return Ok((vec![lane], moved));
            };
            // The other face was extended before and has this curve as its boundary from the vertex on: this face is
            // joined to it as far as both reach, and the boundary takes the curve with what was joined to it since.
            if let Some(joined) = &along.joined
                && rim.curve() != &along.curve
                && reaches(&along.curve, rim.t0(), rim.t1())
            {
                let lane = rim.lanes().next().expect("a boundary edge has a lane");
                let there = lane.face();
                let laid = there
                    .surface()
                    .unrolled_pcurve(on_face(joined, there.id()), from, lane.pcurve().eval(from));
                plan.regrown.entry(rim.id()).or_insert_with(|| Regrown {
                    curve: along.curve.clone(),
                    lanes: vec![(there.id(), laid)],
                });
            }
            let first =
                compare_parameters(rim.t0(), from) == Comparison::Within && rim.start().map(|v| v.id()) == Some(vertex);
            let (far, far_vertex) = if first {
                (rim.t1(), rim.end())
            } else {
                (rim.t0(), rim.start())
            };
            let far_vertex = far_vertex.expect("an edge that starts at a vertex ends at one");
            if point.coincides(far_vertex.point(), larger_tolerance(rim.tolerance(), LINEAR_RESOLUTION)) {
                let (lane, _) = lane_on(from, far, Source::Existing(rim.id()))?;
                let moved = plan.vertex(PlannedVertex::Kept(far_vertex.id()));
                return Ok((vec![lane], moved));
            }
            let shorter = compare_exact(
                (to - from).abs(),
                (far - from).abs(),
                "the ways along one curve to two points that do not coincide, of which one is shorter",
            ) == Ordering::Less;
            if shorter {
                let moved = plan.vertex(PlannedVertex::At(point, None));
                let split = plan.splits.len();
                plan.splits.push(Split {
                    edge: rim.id(),
                    t: to,
                    vertex: moved,
                    near_first: first,
                });
                let (lane, _) = lane_on(from, to, Source::Near(split))?;
                return Ok((vec![lane], moved));
            }
            let (near, _) = lane_on(from, far, Source::Existing(rim.id()))?;
            let reached = plan.vertex(PlannedVertex::Kept(far_vertex.id()));
            let moved = plan.vertex(PlannedVertex::At(point, None));
            let (beyond, _) = new_piece(plan, far, to, reached, moved)?;
            // In the direction of travel: away from the vertex the near part first, towards it last.
            let lanes = if away == Direction::Along {
                vec![near, beyond]
            } else {
                vec![beyond, near]
            };
            Ok((lanes, moved))
        }
    }
}

/// Builds the planned boundaries in the world and returns what they are made of: the edges that take the place of
/// `edges`, in their order, and all edges of the new boundaries.
fn applied(world: &mut World, plan: Plan, edges: &[EdgeId]) -> Extended {
    let vertices: Vec<VertexId> = plan
        .vertices
        .iter()
        .map(|vertex| match vertex {
            PlannedVertex::Kept(id) => *id,
            PlannedVertex::At(point, name) => world.add_vertex(*point, None, name.clone()),
        })
        .collect();
    // More of their curve first: the parts of an edge split below share its curve.
    for (edge, regrown) in plan.regrown {
        let lanes: Vec<(LaneId, FaceId)> = world
            .edge(edge)
            .lanes()
            .map(|lane| (lane.id(), lane.face().id()))
            .collect();
        // The surfaces first: a face holds the data its curves lie on, so a curve that grew on more of the surface of a
        // face than the face has gives the face its surface with data over the curve. A curve without ends in the
        // parameter plane (a line) lies on a surface without a window.
        for (face, pcurve) in &regrown.lanes {
            let Some(range) = pcurve.domain(f64::NEG_INFINITY, f64::INFINITY).range else {
                continue;
            };
            if !(range.lo().is_finite() && range.hi().is_finite()) {
                continue;
            }
            let region = pcurve.bounding_box(range.lo(), range.hi());
            if let Some(larger) = world.face(*face).surface().with_data_over(region) {
                world.face_mut(*face).set_surface(larger);
            }
        }
        world.edge_mut(edge).set_curve(regrown.curve);
        for (lane, face) in lanes {
            if let Some((_, pcurve)) = regrown.lanes.iter().find(|(of, _)| *of == face) {
                world.lane_mut(lane).set_pcurve(pcurve.clone());
            }
        }
    }
    // The part of a split edge next to the vertex that stays: the edge itself keeps the part before the split.
    let near: Vec<EdgeId> = plan
        .splits
        .iter()
        .map(|split| {
            let after = world
                .split_edge(split.edge, split.t, vertices[split.vertex])
                .expect("an edge with vertices is split in two");
            if split.near_first { split.edge } else { after }
        })
        .collect();
    let at = |index: Option<usize>| index.map(|i| vertices[i]);
    let built: Vec<EdgeId> = plan
        .edges
        .into_iter()
        .map(|edge| {
            world.add_edge(
                edge.curve,
                edge.t0,
                edge.t1,
                at(edge.ends[0]),
                at(edge.ends[1]),
                Some(edge.tol),
                edge.name,
            )
        })
        .collect();
    let mut all = built.clone();
    for stretch in plan.stretches {
        let path = stretch
            .lanes
            .into_iter()
            .map(|lane| {
                let edge = match lane.edge {
                    Source::New(index) => built[index],
                    Source::Existing(edge) => edge,
                    Source::Near(split) => near[split],
                };
                all.push(edge);
                LaneSpec {
                    edge,
                    direction: lane.direction,
                    pcurve: lane.pcurve,
                }
            })
            .collect();
        world.reroute_loop(stretch.face, stretch.from, stretch.to, path);
    }
    let moved = edges.iter().map(|edge| built[plan.moved[edge]]).collect();
    all.sort_unstable();
    all.dedup();
    Extended { moved, edges: all }
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::sync::Arc;

    use pm_geometry::{Circle2, Cylinder, Frame, Frame2, KnotVector, Line2, NurbsCurve2, Plane, Sinusoid2};
    use pm_numerics::{cos, sin};

    use super::*;
    use crate::boolean_tests::block;

    const ANYWHERE: ([f64; 2], [f64; 2]) = ([f64::NEG_INFINITY; 2], [f64::INFINITY; 2]);

    /// [`tracked`] as it is defined without a shorter way: in [`TRACK_PARTS`] equal steps, each solve with every
    /// shrinking Newton has.
    fn in_equal_steps(
        system: impl Fn(f64, &[f64; 2]) -> Result<Evaluated<2>, ExtendError>,
        origin: [f64; 2],
    ) -> Option<[f64; 2]> {
        (1..=TRACK_PARTS).try_fold(origin, |from, part| {
            let share = part as f64 / TRACK_PARTS as f64;
            let values = |x: &[f64; 2]| system(share, x).map(|(values, jacobian, _)| (values, jacobian));
            let found = solved(values, from, ANYWHERE.0, ANYWHERE.1, GN_MAX_SHRINKS).ok()?;
            let (_, _, gap) = system(share, &found).ok()?;
            (gap <= LINEAR_RESOLUTION).then_some(found)
        })
    }

    /// A failure of an evaluation: that the curve of an edge ends.
    fn edge_ends() -> ExtendError {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        ExtendError::EdgeEnds(world.body(body).edges().next().expect("a block has edges").id())
    }

    /// The point at the angle x₀ and the radius x₁ against the point that runs on the circle of radius 10 from the
    /// angle 0 to `turn`.
    fn around(turn: f64, share: f64, x: &[f64; 2]) -> Evaluated<2> {
        let (c, s) = (cos(x[0]), sin(x[0]));
        let to = Vec2::new(10.0 * cos(turn * share), 10.0 * sin(turn * share));
        let gap = Vec2::new(x[1] * c, x[1] * s) - to;
        ([gap.x, gap.y], [[-x[1] * s, c], [x[1] * c, s]], gap.length())
    }

    /// The edge along `pcurve` between `from` and `to` on `surface`, whose curve and whose curve in the parameter plane
    /// describe the points of `pcurve` with one parameter, whichever way it is run through. Its curve.
    fn edge_along(surface: &Surface, pcurve: &PCurve, from: f64, to: f64) -> Curve {
        let [there, back] = [(from, to), (to, from)].map(|(a, b)| {
            let (curve, t0, t1, direction, lane) = edge_curve(surface, pcurve.clone(), (a, b));
            assert!(t0 < t1, "{curve}: [{t0}, {t1}]");
            let ends = match direction {
                Direction::Along => [t0, t1],
                Direction::Against => [t1, t0],
            };
            for (t, given) in ends.into_iter().zip([a, b]) {
                assert!(
                    curve.eval(t).dist(pcurve.eval_on(surface, given)) < 1e-12,
                    "{curve} at {t}"
                );
            }
            for t in [t0, 0.7 * t0 + 0.3 * t1, t1] {
                assert!(curve.eval(t).dist(lane.eval_on(surface, t)) < 1e-12, "{curve} at {t}");
            }
            curve
        });
        assert_eq!(there.to_string(), back.to_string());
        there
    }

    #[test]
    fn an_edge_along_a_curve_of_the_parameter_plane_is_the_analytic_curve_that_describes() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let plane = Surface::Plane(Plane::new(frame));
        let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let line = |dx: f64, dy: f64| PCurve::Line2(Line2::new(Vec2::new(0.4, 1.0), Vec2::new(dx, dy)));
        let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(0.5, 1.0), Vec2::X, Vec2::Y), 0.3));
        // The section of the cylinder by a slanted plane, from u = 0.3 on.
        let wave = PCurve::Sinusoid2(Sinusoid2::new(Vec2::new(0.3, 1.0), 1.0, 0.5, -0.2));
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots");
        let points = vec![Vec2::ZERO, Vec2::new(0.5, 1.0), Vec2::new(1.0, 0.0)];
        let bent = NurbsCurve2::new(Arc::new(knots), points, vec![1.0; 3]).expect("regular");
        let bent = PCurve::Nurbs2(Arc::new(bent));
        for (surface, pcurve, range, wanted) in [
            (&plane, line(0.6, 0.8), (0.5, 2.0), "line"),
            (&plane, circle.clone(), (0.2, 1.5), "circle"),
            (&plane, bent.clone(), (0.0, 1.0), "nurbs"),
            (&cylinder, line(0.0, 1.0), (0.5, 2.0), "line"),
            (&cylinder, line(1.0, 0.0), (0.5, 2.0), "circle"),
            (&cylinder, line(0.6, 0.8), (0.5, 2.0), "curve on a surface"),
            (&cylinder, wave, (0.2, 1.5), "ellipse"),
            (&cylinder, circle, (0.2, 1.5), "curve on a surface"),
            (&cylinder, bent, (0.0, 1.0), "curve on a surface"),
        ] {
            let kind = match edge_along(surface, &pcurve, range.0, range.1) {
                Curve::Line(_) => "line",
                Curve::Circle(_) => "circle",
                Curve::Ellipse(_) => "ellipse",
                Curve::Nurbs(_) => "nurbs",
                Curve::Surface(_) => "curve on a surface",
            };
            assert_eq!(kind, wanted, "{pcurve} on {surface}");
        }
    }

    #[test]
    fn a_corner_that_one_solve_does_not_reach_is_the_one_followed_in_equal_steps() {
        let failure = edge_ends();
        let origin = [0.0, 10.0];
        for turn in [0.1, 1.0, 2.0, 3.0, 5.0, 6.0] {
            // The solve over the whole distance begins where the evaluation fails, so that the corner is followed.
            let nowhere = [0.0, 0.5];
            let system = |share: f64, x: &[f64; 2]| {
                if *x == nowhere {
                    return Err(failure);
                }
                Ok(around(turn, share, x))
            };
            let found = tracked(system, origin, nowhere, ANYWHERE.0, ANYWHERE.1).expect("the circle is followed");
            let general = in_equal_steps(system, origin).expect("the circle is followed");
            // The angle is the same up to whole turns: a solve over half of the distance may go around the circle.
            let at = |x: [f64; 2]| Vec2::new(x[1] * cos(x[0]), x[1] * sin(x[0]));
            let apart = (at(found) - at(general)).length();
            assert!(apart <= LINEAR_RESOLUTION, "{turn}: {found:?} against {general:?}");
            assert!((general[0] - turn).abs() < 1e-6, "{turn}: {general:?}");
        }
    }

    #[test]
    fn a_corner_that_does_not_exist_is_given_up_for_the_reason_of_its_last_failure() {
        // x₀² = 1 − share / end has a root up to the share `end` only, where the corner ends: Newton does not converge
        // beyond it.
        for end in [0.01, 0.3, 0.77, 0.99] {
            let system = |share: f64, x: &[f64; 2]| {
                let value = x[0] * x[0] - (1.0 - share / end);
                Ok(([value, x[1]], [[2.0 * x[0], 0.0], [0.0, 1.0]], value.abs()))
            };
            let origin = [1.0, 0.0];
            assert_eq!(
                tracked(system, origin, origin, ANYWHERE.0, ANYWHERE.1),
                Err(None),
                "{end}"
            );
            assert_eq!(in_equal_steps(system, origin), None, "{end}");
        }
    }

    #[test]
    fn a_corner_that_ends_costs_a_few_solves_however_far_it_was_followed() {
        let failure = edge_ends();
        for end in [0.0, 0.3, 0.6, 0.99] {
            // The shares of the solves, one after the other: every solve has another share than the one before it.
            let shares = RefCell::new(Vec::new());
            let system = |share: f64, x: &[f64; 2]| {
                let mut shares = shares.borrow_mut();
                if shares.last() != Some(&share) {
                    shares.push(share);
                }
                if share > end {
                    return Err(failure);
                }
                Ok(([x[0] - share, x[1]], [[1.0, 0.0], [0.0, 1.0]], (x[0] - share).abs()))
            };
            let origin = [0.0, 0.0];
            assert_eq!(
                tracked(system, origin, origin, ANYWHERE.0, ANYWHERE.1),
                Err(Some(failure)),
                "{end}"
            );
            // One over the whole distance, one per halving that fails, from 1/2 down to one part, and at most one that
            // holds before each of them.
            let halvings = TRACK_PARTS.ilog2() as usize;
            let solves = shares.borrow().len();
            assert!(solves <= 1 + 2 * halvings, "{end}: solves at {:?}", shares.borrow());
        }
    }
}
