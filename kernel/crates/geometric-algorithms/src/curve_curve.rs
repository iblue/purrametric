//! The intersection of two curves: points where they cross or touch and sections where they lie on each other,
//! decided with a tolerance.
//!
//! Closed forms for line × line, line × circle and circle × circle; every other pair by the general way. The closed
//! forms decide by depth: in a common plane two curves that cut each other less deeply than the tolerance touch (one
//! tangential point where they come closest), deeper they cross; out of a common plane they cross where one passes
//! through the plane of the other. The general way finds the minima of the distance from start values on both
//! curves, the sections from runs of start values within the tolerance, confirmed by the largest distance in both
//! directions, and decides the contact at a point by following both curves away from it until they lie
//! [`CONTACT_PROBE_FACTOR`] tolerances apart: on the same side they touch, on opposite sides they cross. Points between
//! which the curves stay within the tolerance are joined into one touch, the shallow cut that the closed forms report
//! as one tangential point. So is a meeting in a common plane that the second curve crosses there and back within the
//! tolerance, as a line across both legs of a needle ([`Turns`]). The closed forms are optimizations that give the same
//! within the tolerance and are tested against the general way.
//!
//! The start values of a curve are taken only where it may come within the tolerance of the other: a cover by the
//! Lipschitz constant of the distance, the bound of the speed of the curve, proves the rest farther away and leaves
//! it out (see [`scan`]). The scan of every start value is the general way of which this is an optimization; the
//! tests compare both.
//!
//! **An overlap of the general way ends where a range ends, or where the curves part without having bent apart.**
//! Coincident curves lie on each other beyond their ranges too, so the run of start values within the tolerance where
//! they overlap reaches an end of the range of one of them at each of its ends. A run that ends where the curves part
//! inside both ranges is decided as the band decides a part with borders of one sign ([`Pair::lies_over_run`]): where
//! the curves bend apart over the whole run (their curvatures differ along the side they part to), they pass each other
//! in a shallow cut, however many start values it holds: a touch where they come closest, as the closed forms decide
//! a circle tangent to a line; where they do not, they lie on each other over the run and leave each other at its ends,
//! an overlap from border to border (an edge lying on an edge of another face over a part of it). How many start
//! values such a run holds depends on the spans, not on the geometry: an intersection curve that ends tangentially on
//! a line (the end of the curve of two cylinders on a line of the tangent plane of one of them) has dense spans there.
//! The same rule decides the sections of a curve on a surface (see
//! [`crate::GeometricAlgorithmsCurve::intersect_surface`]).
//!
//! Ends of the requested ranges and their projections also supply overlap candidates, confirmed by the same distance
//! checks: a short overlap bounded by an end of each long arc can lie between the start values of both scans. The
//! start values come from both curves, so that the search does not depend on which curve comes first or how their
//! sizes compare.
//!
//! A start value knows the other curve by its nearest place, on whichever branch that lies. Between start values where
//! the nearest place may change the branch, as where a spline turns sharply beside itself or beside the other curve,
//! the stretches of both curves that come near each other are scanned against each other alone ([`gaps`]), so that no
//! crossing is lost behind a nearer branch. A crossing that only one of the two scans finds divides the gap of the
//! other one in which it lies, so that a second one beside it there is found as well.
//!
//! A line or a circle and a curve known to lie in a common plane (curves of the parameter plane, see
//! [`intersect_pcurve`], or the curves of a sketch, see [`intersect_curve_in_plane`]) take, in place of the start
//! values of the line or the circle, the roots and the extrema of the signed distance of the curve from it between the
//! start values of the curve: m · (B − o) from a line, |B − c| − r from a circle. The start values of a line lie
//! far from the curve, each a projection onto the whole of it (e.g. a ray of a classification against a long
//! intersection curve), while the signed distance needs only the curve; its extrema find where two crossings lie
//! closer than two start values of the curve (a shallow cut, or a flat crossing beside a common end), which the
//! distance without sign misses.

use std::cell::{OnceCell, RefCell};
use std::cmp::Ordering;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_cache::Cache;
use pm_geometry::{
    Circle, Continuation, Curve, CurveContinuation, CurveDerivatives, CurveEval, DomainLimit, Frame, Line, Line2,
    NormalCone, PCurve, PCurveEval, Plane, Wave, WaveZeros, Winding, clamp_periodic, covers_period, periods_meeting,
    representative_in, unroll,
};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Box3, Comparison, Lipschitz, MODEL_EXTENT, Placement, Range, Roots, Vec2, Vec3, atan2,
    clamp_exact, classify, compare_exact, compare_parameters, compare_with_tolerance, equal_exact, is_finite_range,
    is_tangent_within, larger_exact, larger_tolerance, nearest_approaches, parameter_resolution_at, part_bound,
    same_parameter, smaller_exact, smallest_exact, sqrt, total_order_key,
};

mod gaps;

use self::gaps::{Gap, Gaps, Passings, Seen, ascending};
use crate::create;
use crate::curve_distance::{
    PreparedCurve, Separation, SpanBoxes, distance_samples, is_longer_than, max_distance_between,
    max_distance_to_piece, project, project_from, separation,
};
use crate::line_crossing::{clean_crossings, lies_along, passes_within};
use crate::{
    CONTACT_PROBE_FACTOR, Contact, CurveIntersection, CurveOverlap, CurvePoint, DISTANCE_SAMPLES, DistanceCheck,
    IntersectionError, PROJECTION_TARGET,
};

/// Factor by which the step grows while the contact at a point is probed: doubling reaches the distance of the
/// probe from a step of one tolerance in about log₂(length / tolerance) steps and overshoots it at most twofold.
pub(crate) const PROBE_GROWTH: f64 = 2.0;

/// Factor by which the window of b in which a probe of a is projected exceeds the step on a converted by the ratio of
/// the speeds: where the curves meet they run alike to first order, so the foot moves about the converted step; twice
/// that holds the foot also where their speeds change over the step, and keeps the projection finite on a curve that
/// reaches to infinity (a NURBS with its straight extension).
const PROBE_WINDOW: f64 = 2.0;

/// Steps of the golden section that places a touch of the general way ([`Pair::touch`]): each shrinks the stretch by
/// 1/φ, 24 of them to 10⁻⁵ of it. A stretch within the tolerance is about √(8 · tol · r) long for curves whose radii
/// of curvature differ by r, under 0.1 for r up to 100 at the linear resolution, so the touch is placed to a tenth of
/// the tolerance; along the touch the curves part only quadratically, so its place matters no finer. Depends on the
/// linear resolution.
const TOUCH_SECTIONS: usize = 24;

/// How many parts a run within the tolerance is cut into to ask the curvatures of both curves at its places
/// ([`Pair::lies_over_run`]): 4, the ends, the quarters and the middle. A touch has one curvature difference over its
/// zone, so a few places tell it from curves that lie on each other over a part, whose difference vanishes there.
const RUN_PLACES: usize = 4;

/// The share of the depth of a run within the tolerance below which the slope of the distance at a place, over half
/// the run, leaves it level there ([`Pair::lies_over_run`]): a half. Curves that pass each other at a flat angle make
/// the whole depth by their slope over half the run, at every place; curves that lie on each other make none of it
/// where they do. Half of it leaves room between the two for the places that are not the middle of the run.
const TOUCH_DEPTH_SHARE: f64 = 0.5;

/// The share of the first order of the separation of two curves that the second order may be at the end of the probe
/// for the curves to cross by their tangents alone ([`Pair::parts_by_first_order`]): a half, so that the second order
/// bends a separation by at most 30° and the separations before and after the point keep their opposite directions.
const SECOND_ORDER_SHARE: f64 = 0.5;

/// The factor of the reach of the probe beyond which the angle between two curves decides their contact by the first
/// order ([`Pair::parts_by_first_order`]). At the arc length h from the common point the separation is h · sin α, α the
/// angle between the tangents, plus or minus Δκ · h² / 2, Δκ the difference of the curvature vectors. The probe ends at
/// the separation P of [`CONTACT_PROBE_FACTOR`] tolerances by steps that grow by [`PROBE_GROWTH`], so at an arc length
/// of at most [`PROBE_GROWTH`] · P / (sin α · (1 − γ)), where the second order is the share γ of the first. That is at
/// most [`SECOND_ORDER_SHARE`] where sin² α ≥ Δκ · PROBE_GROWTH · P / (2 · γ · (1 − γ)), which is [`is_tangent_within`]
/// (angle ≤ √(Δκ · T / 2)) beyond the reach T = PROBE_GROWTH · P / (γ · (1 − γ)): this factor, 4 for the share ½, times
/// PROBE_GROWTH · P.
const CROSSING_MARGIN: f64 = 1.0 / (SECOND_ORDER_SHARE * (1.0 - SECOND_ORDER_SHARE));

/// What the probe of the contact at a common point finds ([`Pair::probe`]).
///
/// Invariant: `side` is a unit vector and present exactly for a tangential contact. Established by [`Pair::probe`].
struct Probe {
    contact: Contact,
    /// The side both separations point to, for a touch.
    side: Option<Vec3>,
    /// Per side (before, after) the first step of the probe at which the curves lie beyond the tolerance.
    beyond: [Option<f64>; 2],
}

impl Probe {
    /// A crossing: what the probe finds where the curves part to opposite sides, or one of them ends or never parts
    /// within the model space.
    const CROSSING: Probe = Probe {
        contact: Contact::Transversal,
        side: None,
        beyond: [None, None],
    };
}

/// The crossings that the candidates of one meeting find ([`Pair::is_one_meeting`]), for two curves in a common plane:
/// to which side `b` crosses `a` at the first and at the last of them along `b`.
///
/// `b` crosses `a` to its left and to its right in turn. So it is on the other side of `a` after them exactly if the
/// first and the last go to the same side, however many lie between, and however often a scan has found one of them.
/// Otherwise `b` has come back: beside the tip of a needle, or in a bend sharper than the tolerance, both legs cross
/// `a` in one meeting, and each of them alone would be a crossing.
#[derive(Clone, Copy, Debug)]
struct Turns {
    first: (f64, Ordering),
    last: (f64, Ordering),
}

impl Turns {
    /// The crossing at the parameter `s` of `b` alone, to the side `side` of `a`.
    fn at(s: f64, side: Ordering) -> Turns {
        Turns {
            first: (s, side),
            last: (s, side),
        }
    }

    /// With another crossing at the parameter `s` of `b`, to the side `side` of `a`.
    fn and(self, s: f64, side: Ordering) -> Turns {
        let order = |known: f64| compare_exact(s, known, "crossings in their order along b, of which two may be one");
        Turns {
            first: if order(self.first.0) == Ordering::Less {
                (s, side)
            } else {
                self.first
            },
            last: if order(self.last.0) == Ordering::Greater {
                (s, side)
            } else {
                self.last
            },
        }
    }

    /// Whether `b` lies on the side of `a` it came from after all of them.
    fn come_back(self) -> bool {
        self.first.1 != self.last.1
    }
}

/// What continues a curve beyond the ends of its data by its definition, as the caller of an intersection knows it
/// ([`Continuation`]): asked on first use, where a contact is followed across such an end.
pub(crate) type Beyond<'c> = &'c dyn Fn() -> Option<Arc<dyn Continuation>>;

/// A ball of space in which a caller wants no meeting of two curves: a meeting whose point lies within `radius` of
/// `center` is neither classified nor reported. E.g. the neighbourhood of an end vertex of an edge, where the question
/// of two edges leaves the meeting to the question of the vertex.
///
/// # Invariants
/// `radius` is not negative. Established by [`Zone::new`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Zone {
    center: Vec3,
    radius: f64,
}

impl Zone {
    /// The ball of `radius` about `center`.
    ///
    /// # Preconditions
    /// `radius` is finite and not negative.
    ///
    /// # Cost
    /// O(1).
    pub fn new(center: Vec3, radius: f64) -> Zone {
        assert!(
            radius.is_finite() && compare_exact(radius, 0.0, "a radius as given, a precondition") != Ordering::Less,
            "the radius of a zone is finite and not negative, got {radius}"
        );
        Zone { center, radius }
    }

    /// True if `p` lies within the radius of the centre, within the linear resolution ([`Vec3::coincides`]).
    fn holds(&self, p: Vec3) -> bool {
        self.center.coincides(p, self.radius)
    }
}

/// No continuation: for a curve whose caller knows no definition of it beyond its data.
pub(crate) fn nothing_beyond() -> Option<Arc<dyn Continuation>> {
    None
}

/// See [`crate::GeometricAlgorithmsCurve::intersect_curve`].
pub(crate) fn intersect_curve(
    a: &Curve,
    b: &Curve,
    t0: f64,
    t1: f64,
    s0: f64,
    s1: f64,
    tol: f64,
) -> Result<CurveIntersection, IntersectionError> {
    intersect(a, b, (t0, t1), (s0, s1), tol, Asked::default())
}

/// See [`crate::GeometricAlgorithmsCurve::intersect_curve_knowing`]: [`intersect_curve`] with what continues each
/// curve beyond the ends of its data ([`Pair::probe`]).
pub(crate) fn intersect_curve_knowing(
    a: &Curve,
    b: &Curve,
    (t0, t1): (f64, f64),
    (s0, s1): (f64, f64),
    tol: f64,
    beyond: [Beyond<'_>; 2],
    zones: &[Zone],
) -> Result<CurveIntersection, IntersectionError> {
    intersect(
        a,
        b,
        (t0, t1),
        (s0, s1),
        tol,
        Asked {
            beyond,
            zones,
            ..Asked::default()
        },
    )
}

/// See [`crate::GeometricAlgorithmsCurve::intersect_curve_in_plane`]: [`intersect_curve`] of two curves known to lie
/// in the plane with the unit normal `normal`, a line or a circle against a curve without a closed form by the signed
/// distance (see the module).
pub(crate) fn intersect_curve_in_plane(
    a: &Curve,
    b: &Curve,
    (t0, t1): (f64, f64),
    (s0, s1): (f64, f64),
    tol: f64,
    normal: Vec3,
) -> Result<CurveIntersection, IntersectionError> {
    intersect(
        a,
        b,
        (t0, t1),
        (s0, s1),
        tol,
        Asked {
            plane: Some(normal),
            ..Asked::default()
        },
    )
}

/// How many tolerances two places of a curve in one meeting with another curve may lie apart: 3. Each lies within the
/// tolerance of its place on the other curve, and those two within the tolerance of each other.
const PLACES_OF_A_MEETING: f64 = 3.0;

/// The most cuts of a piece of a curve while it is cut into pieces that do not meet themselves ([`self_crossings`]):
/// after 20 halvings a piece is a millionth (2⁻²⁰) of its span, over which the tangent of a regular curve turns by far
/// less than a right angle, but at a sharp turn, which one cut divides ([`cut_of_turn`]). Bounds the search only for a
/// curve that is not regular. Depends on the parametrization, not on the size.
const SIMPLE_PIECE_CUTS: usize = 20;

/// The half angle of a cone of tangents within which the piece of curve it bounds runs forward along its axis: 80°,
/// whose cosine is 0.17. Two points of the piece are then at least a sixth as far apart as the arc between them is
/// long, so the piece comes within a tolerance of itself only over an arc of six times the tolerance. Up to a right
/// angle it could still not cross itself, but run back along itself within the tolerance over any length; a smaller
/// bound cuts more pieces, whose neighbours have to be intersected.
const FORWARD_HALF_ANGLE: f64 = PI * 4.0 / 9.0;

/// Whether a piece of curve whose tangents lie in a cone of the half angle `half_angle` runs forward along its axis
/// ([`FORWARD_HALF_ANGLE`]).
fn runs_forward(half_angle: f64) -> bool {
    compare_exact(
        half_angle,
        FORWARD_HALF_ANGLE,
        "the half angle of a cone grown outward against a bound of choice: at a tie either would do",
    ) == Ordering::Less
}

/// The half angle of the cones of the pieces into which a curve is cut for the question whether it meets itself
/// ([`self_crossings`]): half of [`FORWARD_HALF_ANGLE`], so that two neighbours on a curve without a corner between
/// them run forward together and need no intersection.
const PIECE_HALF_ANGLE: f64 = FORWARD_HALF_ANGLE / 2.0;

/// Whether a piece of curve with the tangent cone `cone` is straight enough to stay whole ([`PIECE_HALF_ANGLE`]).
fn stays_whole(cone: &NormalCone) -> bool {
    compare_exact(
        cone.half_angle(),
        PIECE_HALF_ANGLE,
        "the half angle of a cone grown outward against a bound of choice: at a tie either would do",
    ) != Ordering::Greater
}

/// Whether two neighbouring pieces of a curve with the tangent cones `a` and `b` run forward together along one
/// direction ([`runs_forward`]): so does the smallest cone that holds both, of the larger of their half angles and half
/// the largest angle between a direction of one and one of the other ([`NormalCone::angles_to`]). The two then meet
/// only at their joint.
fn run_forward_together(a: &NormalCone, b: &NormalCone) -> bool {
    let (_, largest) = a.angles_to(b);
    runs_forward(a.half_angle()) && runs_forward(b.half_angle()) && runs_forward(largest / 2.0)
}

/// Where `curve` is cut between `lo` and `hi` so that its tangent turns on both sides of the cut: the middle, but where
/// the tangent there is more than a right angle from the one at an end alone, the turn lies between the two and is
/// sought there, down to the parameter resolution. A turn far shorter than the piece, whose sides run back along each
/// other, is thereby cut in the turn itself.
///
/// # Cost
/// A tangent at both ends and at the middle, for a sharp turn one per halving down to it (some 40 at most).
fn cut_of_turn(curve: &Curve, lo: f64, hi: f64) -> f64 {
    let (at_lo, at_hi) = (curve.derivative(lo), curve.derivative(hi));
    let is_turned = |a: Vec3, b: Vec3| Roots::sign(a.dot(b)) == Ordering::Less;
    let (mut before, mut after) = (lo, hi);
    loop {
        let middle = (before + after) / 2.0;
        if same_parameter(before, after) {
            return middle;
        }
        let tangent = curve.derivative(middle);
        match (is_turned(at_lo, tangent), is_turned(tangent, at_hi)) {
            (true, false) => after = middle,
            (false, true) => before = middle,
            (true, true) | (false, false) => return middle,
        }
    }
}

/// A curve over the range in which it is intersected with itself ([`self_crossings`]): tells whether two places of it
/// within the tolerance of each other are a meeting, or the two sides of a turn sharper than the tolerance beside its
/// corner, where the curve is one curve and does not meet itself.
struct Turning<'c> {
    curve: &'c Curve,
    range: (f64, f64),
    closed: bool,
    tol: f64,
}

impl Turning<'_> {
    /// Whether the pieces `a` and `b` of the curve, which meet in a turn, lie on each other within `tol`, as sure as a
    /// projection is ([`PROJECTION_TARGET`]): where they part is found as the place at the tolerance.
    ///
    /// # Cost
    /// The largest distance of each from the other, up to the first point farther than the tolerance.
    fn lie_on_each_other(&self, a: (f64, f64), b: (f64, f64), tol: f64) -> bool {
        let is_point = |range: (f64, f64)| same_parameter(range.0, range.1);
        if is_point(a) || is_point(b) {
            return [a, b]
                .into_iter()
                .all(|(lo, hi)| is_point((lo, hi)) || !is_longer_than(self.curve, lo, hi, tol));
        }
        [(a, b), (b, a)].into_iter().all(|((t0, t1), (s0, s1))| {
            let distance = max_distance_to_piece(self.curve, self.curve, t0, t1, s0, s1, tol + PROJECTION_TARGET);
            matches!(distance, DistanceCheck::Within(_))
        })
    }

    /// Whether the curve only turns between `t` and `s`, t < s, two places within `tol` of each other: it stays there,
    /// or it turns once ([`cut_of_turn`]) and its sides lie on each other from there as far as to the two.
    fn turns_between(&self, t: f64, s: f64, tol: f64) -> bool {
        !is_longer_than(self.curve, t, s, tol) || {
            let turn = cut_of_turn(self.curve, t, s);
            self.lie_on_each_other((t, turn), (turn, s), tol)
        }
    }

    /// [`Turning::turns_between`] the other way around a closed curve, from `s` over its joint to `t`, t < s: a curve
    /// with a period runs on over the joint, one without can only turn in it.
    fn turns_around(&self, t: f64, s: f64, tol: f64) -> bool {
        let (t0, t1) = self.range;
        match (self.closed, self.curve.period()) {
            (false, _) => false,
            (true, Some(period)) => self.turns_between(s, t + period, tol),
            (true, None) => self.lie_on_each_other((t0, t), (s, t1), tol),
        }
    }

    /// Whether the curve meets itself at `point`.
    fn meets_at(&self, point: &CurvePoint) -> bool {
        !self.turns_between(point.t, point.s, self.tol) && !self.turns_around(point.t, point.s, self.tol)
    }

    /// Whether the curve lies on itself along `section`: in one direction always; back along itself where the sides do
    /// not part beside a turn, but stay on each other up to an end of the curve, or all around a closed one from one
    /// turn to another.
    fn lies_on_itself(&self, section: &CurveOverlap) -> bool {
        let CurveOverlap { t0, t1, s0, s1, .. } = *section;
        // By the parameters, not by the tangents, which turn along a section in a sharp corner itself.
        let runs_back = compare_exact(
            s1,
            s0,
            "the ends of a section on a piece of the curve, which has a length",
        ) == Ordering::Less;
        if !runs_back {
            return true;
        }
        let tol = larger_tolerance(self.tol, section.deviation);
        let (between, around) = (self.turns_between(t0, s0, tol), self.turns_around(t1, s1, tol));
        let is_at_end = !self.closed && (same_parameter(t0, self.range.0) || same_parameter(s0, self.range.1));
        between == around || is_at_end
    }
}

/// Whether a helix never comes back within `tol` of itself: two places of it at most half a turn apart lie the farther
/// from each other the longer the curve between them, and two farther apart differ in height by half the rise of a turn
/// or more.
fn turns_part(helix: &Winding, tol: f64) -> bool {
    classify(PI * (helix.rise / helix.rate).abs(), tol) == Comparison::Greater
}

/// See [`crate::GeometricAlgorithmsCurve::self_crossings`]: what a range longer than the period of the curve runs
/// through again; within a period none for a line, a circle or an ellipse, which never meet
/// themselves within a period, and for a helix whose turns lie apart ([`turns_part`]); every other curve is cut at its
/// spans and then where it turns ([`cut_of_turn`]) until every piece runs forward along the axis of its tangent cone
/// ([`runs_forward`], [`CurveEval::tangent_cone`]) and so does not meet itself, with its neighbour neither but at a
/// corner ([`PIECE_HALF_ANGLE`]). Spans along which it turns less are joined into one piece. Every two pieces whose
/// boxes meet are intersected, in the plane with the normal `normal` where one is given. The joint of two neighbouring
/// pieces is where they meet, no point of the curve meeting itself, and is left out; so is the joint of the ends of a
/// `closed` curve, and what the sides of a turn sharper than the tolerance have in common beside its corner
/// ([`Turning`]). Two neighbours that run forward together ([`run_forward_together`]) meet only at their joint and are
/// not intersected.
pub(crate) fn self_crossings(
    curve: &Curve,
    (t0, t1): (f64, f64),
    closed: bool,
    tol: f64,
    normal: Option<Vec3>,
) -> Result<CurveIntersection, IntersectionError> {
    if let Some(period) = curve.period()
        && compare_parameters(t1 - t0, period) == Comparison::Greater
    {
        let again = CurveOverlap {
            t0,
            t1: t1 - period,
            s0: t0 + period,
            s1: t1,
            same_direction: true,
            deviation: 0.0,
        };
        return Ok(CurveIntersection {
            overlaps: vec![again],
            ..CurveIntersection::default()
        });
    }
    match curve {
        Curve::Line(_) => return Ok(CurveIntersection::default()),
        Curve::Circle(_) | Curve::Ellipse(_) => return Ok(CurveIntersection::default()),
        Curve::Surface(wound) if wound.winding().is_some_and(|helix| turns_part(&helix, tol)) => {
            return Ok(CurveIntersection::default());
        }
        Curve::Nurbs(_) | Curve::Surface(_) => {}
    }
    // A whole curve that runs forward needs no pieces.
    if runs_forward(curve.hull_tangent_cone(t0, t1).half_angle()) {
        return Ok(CurveIntersection::default());
    }
    // The pieces, as the parameters between them, and their tangent cones: the spans, each cut while it turns too far
    // and joined to the piece before it while both together do not. The stack takes the lower part first, so the pieces
    // of a span come in order.
    let mut pieces: Vec<f64> = Vec::new();
    let mut cones: Vec<NormalCone> = Vec::new();
    for span in curve.spans(t0, t1).windows(2) {
        let mut stack = vec![(span[0], span[1], 0)];
        while let Some((lo, hi, depth)) = stack.pop() {
            let cone = curve.tangent_cone(lo, hi);
            // A piece within the tolerance of its start does not meet itself, whatever its tangents.
            let is_cut = !stays_whole(&cone) && depth < SIMPLE_PIECE_CUTS && is_longer_than(curve, lo, hi, tol);
            let cut = is_cut
                .then(|| cut_of_turn(curve, lo, hi))
                // A turn within the parameter resolution of an end is cut there.
                .filter(|&cut| !same_parameter(lo, cut) && !same_parameter(cut, hi));
            match cut {
                Some(cut) => {
                    stack.push((cut, hi, depth + 1));
                    stack.push((lo, cut, depth + 1));
                }
                None => {
                    let joined = cones.last().map(|before| before.merged(&cone)).filter(stays_whole);
                    match (joined, cones.last_mut()) {
                        (Some(joined), Some(before)) => *before = joined,
                        _ => {
                            pieces.push(lo);
                            cones.push(cone);
                        }
                    }
                }
            }
        }
    }
    pieces.push(t1);
    let count = pieces.len() - 1;
    let boxes: Vec<Box3> = pieces
        .windows(2)
        .map(|w| curve.bounding_box(w[0], w[1]).expanded(tol))
        .collect();
    let tree = pm_numerics::BoxTree::new(boxes.clone());
    let mut found = CurveIntersection::default();
    for (k, b) in boxes.iter().enumerate() {
        for l in tree.query(b) {
            if l <= k {
                continue;
            }
            let neighbours = l == k + 1 || (closed && k == 0 && l == count - 1);
            if neighbours && run_forward_together(&cones[k], &cones[l]) {
                continue;
            }
            let (range_k, range_l) = ((pieces[k], pieces[k + 1]), (pieces[l], pieces[l + 1]));
            let x = match normal {
                Some(n) => intersect_curve_in_plane(curve, curve, range_k, range_l, tol, n)?,
                None => intersect(curve, curve, range_k, range_l, tol, Asked::default())?,
            };
            // The joints of neighbours: the end of piece k at the start of piece l, and on a closed curve the end of the
            // last at the start of the first.
            let joint = |t: f64, s: f64| {
                (l == k + 1 && same_parameter(t, range_k.1) && same_parameter(s, range_l.0))
                    || (closed
                        && k == 0
                        && l == count - 1
                        && same_parameter(t, range_k.0)
                        && same_parameter(s, range_l.1))
            };
            found.points.extend(x.points.into_iter().filter(|p| !joint(p.t, p.s)));
            found.overlaps.extend(x.overlaps);
        }
    }
    let turning = Turning {
        curve,
        range: (t0, t1),
        closed,
        tol,
    };
    found.points.retain(|point| turning.meets_at(point));
    found.overlaps.retain(|section| turning.lies_on_itself(section));
    found.points.sort_by(|a, b| {
        compare_exact(
            a.t,
            b.t,
            "parameters of points, sorted exactly: a tolerance would not be transitive",
        )
    });
    found.overlaps.sort_by(|a, b| {
        compare_exact(
            a.t0,
            b.t0,
            "parameters of sections, sorted exactly: a tolerance would not be transitive",
        )
    });
    Ok(found)
}

/// A curve in the parameter plane over a range, prepared for many intersections with other curves of that plane (a lane
/// of a face against the paths of many classifications): the boxes of its spans and its image in the plane z = 0, on
/// which it is intersected, each built when first needed and then kept.
///
/// Invariant: `spans`, once built, holds what [`PCurveEval::span_boxes`] gives for `curve` over `range`, and `image`
/// the curve carried onto the plane z = 0, where (u, v) are (x, y). Established by `spans` and `image`.
///
/// # Cost
/// The curve (cheap to clone) and nothing until it is intersected; then 40 bytes per span for the bounds and boxes and
/// the image (for a NURBS its points and what it keeps of them).
#[derive(Clone, Debug)]
pub struct PreparedPCurve {
    curve: PCurve,
    range: (f64, f64),
    spans: Cache<(Vec<f64>, Vec<Box2>)>,
    image: Cache<Curve>,
}

impl PreparedPCurve {
    /// `curve` over [t0, t1], prepared.
    ///
    /// # Parameters
    /// - `curve`: the curve in the parameter plane.
    /// - `t0`: the start of the range over which it is intersected.
    /// - `t1`: its end.
    ///
    /// # Returns
    /// The prepared curve, with nothing computed yet.
    ///
    /// # Preconditions
    /// Those of [`crate::GeometricAlgorithmsPCurve::intersect_pcurve`] for one of its curves and its range.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::PreparedPCurve;
    /// use pm_geometry::{Line2, PCurve};
    /// use pm_numerics::Vec2;
    ///
    /// let u_axis = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
    /// let prepared = PreparedPCurve::new(u_axis.clone(), 0.0, 2.0);
    /// assert_eq!((prepared.curve(), prepared.range()), (&u_axis, (0.0, 2.0)));
    /// ```
    pub fn new(curve: PCurve, t0: f64, t1: f64) -> PreparedPCurve {
        PreparedPCurve {
            curve,
            range: (t0, t1),
            spans: Cache::new(),
            image: Cache::new(),
        }
    }

    /// The curve.
    pub fn curve(&self) -> &PCurve {
        &self.curve
    }

    /// The range (t0, t1) over which it is prepared.
    pub fn range(&self) -> (f64, f64) {
        self.range
    }

    /// The place of the curve beside the point `p` of the parameter plane: where the distance from it is least along
    /// the curve, sought from the middle of the span whose box lies nearest to it, or the end of the range up to which
    /// it falls. Where the curve comes near the point in several parts, that of any of them, not always of the nearest.
    ///
    /// # Parameters
    /// - `p`: the point.
    ///
    /// # Returns
    /// The parameter of the place, in the range.
    ///
    /// # Cost
    /// On the first ask what the prepared curve keeps; then the distances of the boxes of its spans and those of
    /// [`crate::GeometricAlgorithmsCurve::foot_near`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::PreparedPCurve;
    /// use pm_geometry::{Line2, PCurve};
    /// use pm_numerics::Vec2;
    ///
    /// let u_axis = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0)));
    /// let prepared = PreparedPCurve::new(u_axis, 0.0, 2.0);
    /// assert!((prepared.place_beside(Vec2::new(0.5, 3.0)) - 0.5).abs() < 1e-12);
    /// // Beyond an end the end is nearest.
    /// assert_eq!(prepared.place_beside(Vec2::new(5.0, 1.0)), 2.0);
    /// ```
    pub fn place_beside(&self, p: Vec2) -> f64 {
        let (t0, t1) = self.range;
        let (bounds, boxes) = self.spans();
        let nearest = boxes.iter().map(|b| b.distance_to(p)).enumerate().min_by(|a, b| {
            compare_exact(
                a.1,
                b.1,
                "distances of boxes of which the nearest is a start of a search; of two alike the first",
            )
        });
        let start = nearest.map_or(t0, |(span, _)| (bounds[span] + bounds[span + 1]) / 2.0);
        project_from(self.image(), Vec3::new(p.x, p.y, 0.0), t0, t1, start).0
    }

    /// The spans of the curve over the range with their boxes ([`PCurveEval::span_boxes`]).
    ///
    /// # Cost
    /// On the first ask those of [`PCurveEval::span_boxes`]; then a read.
    fn spans(&self) -> &(Vec<f64>, Vec<Box2>) {
        self.spans
            .get_or_build(|| self.curve.span_boxes(self.range.0, self.range.1))
    }

    /// The curve carried onto the plane z = 0 with the same parameter.
    ///
    /// # Cost
    /// On the first ask the map of the curve onto the plane (for a NURBS its points); then a read.
    fn image(&self) -> &Curve {
        self.image.get_or_build(|| {
            let plane = Plane::new(Frame::from_axes(Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z));
            create::on(&self.curve, &plane)
        })
    }
}

/// See [`crate::GeometricAlgorithmsPCurve::intersect_pcurve`]: [`intersect_prepared`] with `b` prepared for this one
/// intersection.
pub(crate) fn intersect_pcurve(
    a: &PCurve,
    b: &PCurve,
    range: (f64, f64),
    (s0, s1): (f64, f64),
    tol: f64,
) -> Result<CurveIntersection, IntersectionError> {
    intersect_prepared(a, range, &PreparedPCurve::new(b.clone(), s0, s1), tol)
}

/// See [`crate::GeometricAlgorithmsPCurve::intersect_prepared`]: a line against a curve all of whose parts are far
/// from it or cross it cleanly is answered by those crossings alone ([`clean_crossings`], over the spans the line may
/// reach); every other pair by the general way ([`intersect_prepared_general`]), which the clean way is an
/// optimization of. The general way looks for a section from the start values of `b` and finds none on a segment that
/// lies between two of them; where the coefficients of `b` prove one ([`lies_along`]), it is taken from the ends of
/// both ranges ([`section_along`]).
///
/// # Cost
/// That of [`clean_in_reach`] where it answers, otherwise that of [`intersect_prepared_general`] on top; where that
/// finds no section, O(degree) per piece of `b`.
pub(crate) fn intersect_prepared(
    a: &PCurve,
    (t0, t1): (f64, f64),
    b: &PreparedPCurve,
    tol: f64,
) -> Result<CurveIntersection, IntersectionError> {
    if let PCurve::Line2(line) = a
        && let Some(found) = clean_in_reach(a, line, (t0, t1), b, tol)
    {
        return Ok(found);
    }
    let found = intersect_prepared_general(a, (t0, t1), b, tol)?;
    if let PCurve::Line2(line) = a
        && found.overlaps.is_empty()
        && lies_along(line, (t0, t1), b.curve(), b.range(), tol)
        && let Some(section) = section_along(a, (t0, t1), b, tol)
    {
        return Ok(section);
    }
    Ok(found)
}

/// The section of `a` over [t0, t1] with `b` between the ends of both ranges ([`Pair::endpoint_overlaps`]), for a pair
/// proven to run along each other ([`lies_along`]); none where its confirmation fails.
///
/// # Cost
/// That of [`Pair::endpoint_overlaps`].
fn section_along(a: &PCurve, (t0, t1): (f64, f64), b: &PreparedPCurve, tol: f64) -> Option<CurveIntersection> {
    let a = PreparedPCurve::new(a.clone(), t0, t1);
    let (s0, s1) = b.range();
    let pair = Pair {
        a: a.image(),
        b: b.image(),
        t0,
        t1,
        s0,
        s1,
        tol,
        plane: Some(Vec3::Z),
        beyond: [&nothing_beyond; 2],
        zones: &[],
    };
    let onto = [PreparedCurve::new(pair.a, t0, t1), PreparedCurve::new(pair.b, s0, s1)];
    let overlaps = pair.endpoint_overlaps(&onto[0], &onto[1]);
    (!overlaps.is_empty()).then(|| CurveIntersection {
        points: Vec::new(),
        overlaps,
    })
}

/// See [`crate::GeometricAlgorithmsPCurve::touches`]: a line against a curve that is far from it or crosses it cleanly
/// is answered by those crossings ([`clean_in_reach`]), one against a curve with a point of its own within the
/// tolerance by that point ([`passes_within`]), and every other pair by the general way.
///
/// # Cost
/// That of [`clean_in_reach`], and O(pieces) for the points; otherwise that of [`intersect_prepared_general`] on top.
pub(crate) fn touches(a: &PCurve, (t0, t1): (f64, f64), b: &PreparedPCurve, tol: f64) -> bool {
    if let PCurve::Line2(line) = a {
        if let Some(found) = clean_in_reach(a, line, (t0, t1), b, tol) {
            return !found.points.is_empty();
        }
        if passes_within(line, (t0, t1), b.curve(), b.range(), tol) {
            return true;
        }
    }
    intersect_prepared_general(a, (t0, t1), b, tol)
        .map_or(true, |found| !(found.points.is_empty() && found.overlaps.is_empty()))
}

/// [`clean_crossings`] of the line `a`, which is `line`, over [t0, t1] with `b`, over the hull of the spans of a NURBS curve that the
/// segment may reach ([`near_hull`], [`reach_of`]) instead of all of them; where it reaches none, the curves meet
/// nowhere and the answer is that.
///
/// # Cost
/// The boxes of the spans of `b`, once for all its intersections, and a test of each; then that of [`clean_crossings`]
/// over the spans of the hull.
fn clean_in_reach(
    a: &PCurve,
    line: &Line2,
    (t0, t1): (f64, f64),
    b: &PreparedPCurve,
    tol: f64,
) -> Option<CurveIntersection> {
    let range = match b.curve() {
        PCurve::Nurbs2(_) => {
            let reach = reach_of(a, (t0, t1), tol);
            match near_hull(b, reach) {
                Some(hull) => hull,
                None => return Some(CurveIntersection::default()),
            }
        }
        PCurve::Line2(_) | PCurve::Circle2(_) | PCurve::Ellipse2(_) | PCurve::Sinusoid2(_) => b.range(),
    };
    clean_crossings(line, (t0, t1), b.curve(), range, tol)
}

/// [`intersect_prepared`] by the general way alone: both curves carried onto the plane z = 0 and intersected there as
/// curves in a common plane (a line against a curve without a closed form by the signed distance, see the module); a
/// pair without a closed form over the hulls of the spans of each curve that come within the tolerance of the other
/// ([`near_hull`], [`reach_of`]), first the range of `b` against `a`, then that of `a` against what remains of `b`. The
/// ranges are cut to what comes near the other curve before the intersection; over the cut ranges the general way
/// finds the same within the tolerance.
///
/// # Cost
/// Per curve without a closed form against the other its spans and the box of each in the parameter plane (those of `b`
/// once for all its intersections); then the intersection over the hulls.
pub(crate) fn intersect_prepared_general(
    a: &PCurve,
    (t0, t1): (f64, f64),
    b: &PreparedPCurve,
    tol: f64,
) -> Result<CurveIntersection, IntersectionError> {
    let closed_form = |c: &PCurve| matches!(c, PCurve::Line2(_) | PCurve::Circle2(_));
    let a = PreparedPCurve::new(a.clone(), t0, t1);
    let (ta, sb) = if closed_form(&a.curve) && closed_form(&b.curve) {
        (a.range, b.range)
    } else {
        let Some(sb) = near_hull(b, reach_of(&a.curve, a.range, tol)) else {
            return Ok(CurveIntersection::default());
        };
        let Some(ta) = near_hull(&a, reach_of(&b.curve, sb, tol)) else {
            return Ok(CurveIntersection::default());
        };
        (ta, sb)
    };
    intersect(
        a.image(),
        b.image(),
        ta,
        sb,
        tol,
        Asked {
            plane: Some(Vec3::Z),
            ..Asked::default()
        },
    )
}

/// Whether a box of the parameter plane comes within `tol` of `curve` over [t0, t1], conservatively: for a line,
/// whether its segment passes through the box grown by `tol`; otherwise whether the box grown by `tol` meets the box
/// of the curve. A box within `tol` of the curve passes both; one that passes may still lie farther.
///
/// # Cost
/// The box of the curve over the range once; per box O(1).
fn reach_of(curve: &PCurve, (t0, t1): (f64, f64), tol: f64) -> impl Fn(Box2) -> bool {
    let segment = match curve {
        PCurve::Line2(line) => Some((line.origin(), line.direction())),
        _ => None,
    };
    let whole = curve.bounding_box(t0, t1);
    move |b: Box2| {
        let grown = b.expanded(tol);
        match segment {
            Some((origin, direction)) => grown
                .clip_line(origin, direction)
                .is_some_and(|through| through.meet_exact(Range::new(t0, t1)).is_some()),
            None => grown.intersects(&whole),
        }
    }
}

/// The hull of the spans of `piece` over its range whose boxes in the parameter plane the other curve may reach
/// (`reaches`, see [`reach_of`]), grown by one span at each end where the range goes on; empty where it reaches none.
/// With a single span the whole range where it reaches its box.
///
/// The general way over the hull finds the same within the tolerance as over the whole range: every point of
/// `curve` within the tolerance of the other curve lies in a span whose box that curve reaches, so in the hull;
/// projected onto the hull, a point of the other curve within the tolerance of `curve` finds the same nearest point.
/// The span added at each end keeps the new ends of the range out of reach: the other curve does not reach its box,
/// so the new end lies farther than the tolerance from it. The general way takes an end of a range as a candidate only
/// where it lies near the other curve and lets an overlap end only at the end of a range, so a new end adds neither.
/// The probe of the contact at a point follows the curves beyond their ranges anyway.
///
/// # Cost
/// The spans of the curve over the range and a box per span, kept by `piece`; for a single span a box of the curve.
fn near_hull(piece: &PreparedPCurve, reaches: impl Fn(Box2) -> bool) -> Option<(f64, f64)> {
    let (lo, hi) = piece.range;
    let (spans, boxes) = piece.spans();
    let count = boxes.len();
    if count <= 1 {
        return reaches(piece.curve.bounding_box(lo, hi)).then_some((lo, hi));
    }
    let meets = |k: &usize| reaches(boxes[*k]);
    let first = (0..count).find(meets)?;
    let last = (first..count)
        .rev()
        .find(meets)
        .expect("the span `first` is reached, so a last one is");
    Some((spans[first.saturating_sub(1)], spans[(last + 2).min(count)]))
}

/// The candidates of the scan of the general way ([`scan`]) with `within` as its tolerance, in both directions, as far
/// as they lie within it: the parameters on both curves and their distance, ascending by the parameters, so that the
/// order does not depend on that of the scans. The second scan runs only where the first left windows, as in the general
/// way ([`Pair::general_near`]).
fn approaches(
    a: &Curve,
    (t0, t1): (f64, f64),
    b: &Curve,
    (s0, s1): (f64, f64),
    within: f64,
) -> Result<Vec<(f64, f64, f64)>, IntersectionError> {
    assert!(
        is_finite_range(t0, t1) && is_finite_range(s0, s1),
        "a closest approach of curves needs finite ranges, got [{t0}, {t1}] and [{s0}, {s1}]"
    );
    assert!(
        compare_exact(within, 0.0, "a reach as given, a precondition") == Ordering::Greater,
        "the reach of a closest approach is positive, got {within}"
    );
    let (onto_a, onto_b) = (PreparedCurve::new(a, t0, t1), PreparedCurve::new(b, s0, s1));
    let (spans_a, spans_b) = (onto_a.span_boxes(), onto_b.span_boxes());
    let near_b = Reach::near(spans_b, spans_a, within);
    let mut candidates: Vec<(f64, f64)> = Vec::new();
    let windows = scan(
        spans_a,
        (&onto_b, &near_b, None),
        (within, Scan::Covered),
        |t, s| candidates.push((t, s)),
        |_, _| {},
        |_| {},
    )?;
    scan(
        spans_b,
        (&onto_a, &Reach::within(spans_a, &windows), None),
        (within, Scan::Covered),
        |s, t| candidates.push((t, s)),
        |_, _| {},
        |_| {},
    )?;
    let mut found: Vec<(f64, f64, f64)> = candidates
        .into_iter()
        .map(|(t, s)| (t, s, a.eval(t).dist(b.eval(s))))
        // A distance, not negative, against the reach: a candidate at the reach lies within it.
        .filter(|&(_, _, d)| classify(d, within) == Comparison::Within)
        .collect();
    found.sort_by_key(|&(t, s, _)| (total_order_key(t), total_order_key(s)));
    Ok(found)
}

/// The one of `found` with the smallest distance, the first of those with the same.
fn closest(found: impl IntoIterator<Item = (f64, f64, f64)>) -> Option<(f64, f64, f64)> {
    found.into_iter().min_by(|x, y| {
        compare_exact(
            x.2,
            y.2,
            "distances of the candidates, the smallest of which is the closest approach; a tie keeps the first",
        )
    })
}

/// See [`crate::GeometricAlgorithmsCurve::closest_approach`]: the smallest of the [`approaches`].
pub(crate) fn closest_approach(
    a: &Curve,
    range: (f64, f64),
    b: &Curve,
    other: (f64, f64),
    within: f64,
) -> Result<Option<(f64, f64, f64)>, IntersectionError> {
    Ok(closest(approaches(a, range, b, other, within)?))
}

/// See [`crate::GeometricAlgorithmsCurve::meeting_near`]: of the [`approaches`] the one nearest to the points at `at`,
/// and the smallest of those of one meeting with it, between which the curves stay within `within`.
pub(crate) fn meeting_near(
    a: &Curve,
    range: (f64, f64),
    b: &Curve,
    other: (f64, f64),
    within: f64,
    at: (f64, f64),
) -> Result<Option<(f64, f64, f64)>, IntersectionError> {
    let found = approaches(a, range, b, other, within)?;
    let (from_a, from_b) = (a.eval(at.0), b.eval(at.1));
    let nearest = found
        .iter()
        .map(|&(t, s, d)| (a.eval(t).dist(from_a) + b.eval(s).dist(from_b), (t, s, d)))
        .min_by(|x, y| {
            compare_exact(
                x.0,
                y.0,
                "distances of the candidates from where the curves are followed from, the smallest of which is taken; \
                 a tie keeps the first",
            )
        });
    let Some((_, nearest)) = nearest else {
        return Ok(None);
    };
    let one = |&(t, s, _): &(f64, f64, f64)| {
        let (p, q) = (a.eval((t + nearest.0) / 2.0), b.eval((s + nearest.1) / 2.0));
        classify(p.dist(q), within) == Comparison::Within
    };
    Ok(closest(found.into_iter().filter(one)))
}

/// What the caller of an intersection of two curves knows and asks besides the curves, their ranges and the tolerance:
/// the unit normal of a plane both lie in, what continues each beyond the ends of its data, and the zones of space in
/// which it wants no meeting. The default knows and asks nothing.
#[derive(Clone, Copy)]
struct Asked<'c> {
    plane: Option<Vec3>,
    beyond: [Beyond<'c>; 2],
    zones: &'c [Zone],
}

impl Default for Asked<'_> {
    fn default() -> Self {
        Asked {
            plane: None,
            beyond: [&nothing_beyond; 2],
            zones: &[],
        }
    }
}

/// The intersection of two curves, in a common plane with the unit normal `asked.plane` if given. Every unordered pair
/// once, the earlier variant first.
fn intersect(
    a: &Curve,
    b: &Curve,
    (t0, t1): (f64, f64),
    (s0, s1): (f64, f64),
    tol: f64,
    asked: Asked<'_>,
) -> Result<CurveIntersection, IntersectionError> {
    assert!(
        is_finite_range(t0, t1) && is_finite_range(s0, s1),
        "an intersection of curves needs finite ranges, got [{t0}, {t1}] and [{s0}, {s1}]"
    );
    assert!(
        compare_exact(tol, 0.0, "a tolerance as given, a precondition") == Ordering::Greater,
        "a tolerance is positive, got {tol}"
    );
    let pair = Pair {
        a,
        b,
        t0,
        t1,
        s0,
        s1,
        tol,
        plane: asked.plane,
        beyond: asked.beyond,
        zones: asked.zones,
    };
    let swapped = || {
        let [of_a, of_b] = asked.beyond;
        let asked = Asked {
            beyond: [of_b, of_a],
            ..asked
        };
        Ok(pair.restated(intersect(b, a, (s0, s1), (t0, t1), tol, asked)?))
    };
    match (a, b) {
        (Curve::Line(x), Curve::Line(y)) => Ok(pair.line_line(x, y)),
        (Curve::Line(x), Curve::Circle(y)) => Ok(pair.line_circle(x, y)),
        (Curve::Circle(_), Curve::Line(_)) => swapped(),
        (Curve::Circle(x), Curve::Circle(y)) => Ok(pair.circle_circle(x, y)),
        (Curve::Line(_), Curve::Ellipse(_))
        | (Curve::Circle(_), Curve::Ellipse(_))
        | (Curve::Ellipse(_), Curve::Ellipse(_)) => pair.general(),
        (Curve::Ellipse(_), Curve::Line(_)) | (Curve::Ellipse(_), Curve::Circle(_)) => swapped(),
        (Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_), Curve::Nurbs(_))
        | (
            Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_),
            Curve::Surface(_),
        ) => pair.general(),
        (Curve::Nurbs(_), Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_))
        | (Curve::Surface(_), Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_)) => swapped(),
    }
}

/// A place where two curves meet: their parameters there and the point on the first of them.
type Place = ((f64, f64), Vec3);

impl CurvePoint {
    /// Its place on the two curves.
    fn place(&self) -> Place {
        ((self.t, self.s), self.position)
    }
}

/// Two curves with their ranges and the tolerance, the unit normal of a plane both lie in, if known, and what
/// continues each beyond the ends of its data, as the caller knows it.
#[derive(Clone, Copy)]
struct Pair<'c> {
    a: &'c Curve,
    b: &'c Curve,
    t0: f64,
    t1: f64,
    s0: f64,
    s1: f64,
    tol: f64,
    plane: Option<Vec3>,
    beyond: [Beyond<'c>; 2],
    zones: &'c [Zone],
}

/// The range of the data of a piece that continues a curve ([`Continuation::beyond`]).
///
/// # Preconditions
/// The piece has data that end at both ends.
pub(crate) fn data_range(piece: &Curve) -> (f64, f64) {
    let data = match piece {
        Curve::Surface(on) => on.pcurve().domain(f64::NEG_INFINITY, f64::INFINITY),
        Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Nurbs(_) => {
            piece.domain(f64::NEG_INFINITY, f64::INFINITY)
        }
    };
    data.range.expect("a piece that continues a curve has data").ends()
}

/// A curve followed along its whole extension by the probe of a contact: itself as far as it goes, and beyond an end
/// of its data ([`DomainLimit::EndOfData`]) what its definition has there, where its caller knows a continuation.
///
/// Invariant: `pieces[end]` is the piece of the continuation from the end `end` of the data (0 the start, 1 the end)
/// that was asked for last, if any. Established by [`Followed::beyond_end`].
struct Followed<'c> {
    curve: &'c Curve,
    beyond: Beyond<'c>,
    continuation: OnceCell<Option<Arc<dyn Continuation>>>,
    pieces: [RefCell<Option<CurveContinuation>>; 2],
}

impl<'c> Followed<'c> {
    fn new(curve: &'c Curve, beyond: Beyond<'c>) -> Followed<'c> {
        Followed {
            curve,
            beyond,
            continuation: OnceCell::new(),
            pieces: [RefCell::new(None), RefCell::new(None)],
        }
    }

    /// The piece of the continuation of the curve from the end of its data beyond `from` (a parameter in its domain)
    /// up to x. Empty where the curve does not end with its data before x, where nothing continues it, and where its
    /// definition ends before x as well.
    ///
    /// # Cost
    /// The domain of the curve over the stretch; a piece of the continuation where the last one does not reach x.
    fn beyond_end(&self, from: f64, x: f64) -> Option<CurveContinuation> {
        let ahead = compare_exact(
            x,
            from,
            "a parameter against the one the probe started from, which differ",
        ) == Ordering::Greater;
        let limit = if ahead {
            self.curve.domain(from, x).end
        } else {
            self.curve.domain(x, from).start
        };
        if limit != Some(DomainLimit::EndOfData) {
            return None;
        }
        let end = usize::from(ahead);
        let mut held = self.pieces[end].borrow_mut();
        let reaches = held.as_ref().is_some_and(|piece| {
            let (lo, hi) = data_range(&piece.curve);
            if ahead {
                compare_parameters(x, hi) != Comparison::Greater
            } else {
                compare_parameters(x, lo) != Comparison::Less
            }
        });
        if !reaches {
            let continuation = self.continuation.get_or_init(|| (self.beyond)()).as_ref()?;
            *held = Some(continuation.beyond(None, end, x).ok()?);
        }
        held.clone()
    }

    /// The point at x, a step of at most `reach` from the parameter t of the curve: of the curve where the probe may
    /// follow it there ([`local_range`]), of its continuation beyond an end of its data. Empty where the curve ends
    /// before x.
    fn point(&self, t: f64, reach: f64, x: f64) -> Option<Vec3> {
        if local_range(self.curve, t, reach).holds(x) {
            return Some(self.curve.eval(x));
        }
        self.beyond_end(t, x).map(|piece| piece.curve.eval(x))
    }

    /// The point nearest to `q` within the window of `reach` about the parameter s of the curve: its parameter, the
    /// distance and, where it lies beyond an end of the data, the piece of the continuation it lies on
    /// ([`Followed::at`] gives the point). On the curve where the probe may follow it ([`local_range`]), from the
    /// start `guess` by Newton, by the general projection where that does not converge; and, where the window reaches
    /// beyond an end of the data, on the continuation there, whichever is nearer.
    ///
    /// # Cost
    /// A projection onto the curve within the window; one more per end of the data in the window.
    fn foot(&self, q: Vec3, s: f64, reach: f64, guess: f64) -> (f64, f64, Option<CurveContinuation>) {
        let window = local_range(self.curve, s, reach);
        let onto = PreparedCurve::new(self.curve, window.lo, window.hi);
        let (y, d) = onto.project_near(q, guess).unwrap_or_else(|| onto.project(q));
        let mut nearest = (y, d, None);
        for (open, target) in [(window.lo_open, s - reach), (window.hi_open, s + reach)] {
            if !open {
                continue;
            }
            let Some(piece) = self.beyond_end(s, target) else {
                continue;
            };
            let (lo, hi) = data_range(&piece.curve);
            let (y, d) = PreparedCurve::new(&piece.curve, lo, hi).project(q);
            if compare_exact(
                d,
                nearest.1,
                "distances of feet on a curve and on its continuation, the smaller of which is the foot",
            ) == Ordering::Less
            {
                nearest = (y, d, Some(piece));
            }
        }
        nearest
    }

    /// The point at the parameter y of a foot ([`Followed::foot`]): of the piece it lies on, or of the curve.
    fn at(&self, y: f64, piece: Option<&CurveContinuation>) -> Vec3 {
        piece.map_or_else(|| self.curve.eval(y), |piece| piece.curve.eval(y))
    }
}

/// The range within `reach` of t that the probe of the contact may follow: on a closed or a wound curve less than half
/// a repeat to each side, otherwise the domain of the curve over [t − reach, t + reach]; the ends where it stops: an
/// end at half a repeat or at an end of the domain is excluded, an end at the reach is not. The domain is taken only
/// within the reach, never over the whole parameter line.
///
/// # Preconditions
/// `reach` is finite and positive; t lies in the domain of the curve.
///
/// # Cost
/// O(1) on a closed or a wound curve; otherwise one domain of the curve over the window.
fn local_range(curve: &Curve, t: f64, reach: f64) -> ProbeRange {
    assert!(
        reach.is_finite() && compare_exact(reach, 0.0, "a reach as given, a precondition") == Ordering::Greater,
        "the probe of a contact reaches a finite positive length, got {reach}"
    );
    match curve.repeat() {
        Some(p) => {
            let half = p / 2.0;
            // Half a repeat bounds the probe, which goes no farther around the curve: at it the bound ends the range.
            if compare_exact(
                half,
                reach,
                "half a repeat against the reach of the probe, a bound of the probe",
            ) != Ordering::Greater
            {
                ProbeRange {
                    lo: t - half,
                    hi: t + half,
                    lo_open: true,
                    hi_open: true,
                }
            } else {
                ProbeRange {
                    lo: t - reach,
                    hi: t + reach,
                    lo_open: false,
                    hi_open: false,
                }
            }
        }
        None => {
            let d = curve.domain(t - reach, t + reach);
            let (lo, hi) = d.range.expect("the request holds t, which lies in the domain").ends();
            ProbeRange {
                lo,
                hi,
                lo_open: d.start.is_some(),
                hi_open: d.end.is_some(),
            }
        }
    }
}

/// The range a probe of the contact may follow around a point ([`local_range`]): [lo, hi], each end excluded where it
/// is `open` (the curve or half its repeat ends there) and included where only the reach of the probe ends there.
#[derive(Clone, Copy, Debug)]
struct ProbeRange {
    lo: f64,
    hi: f64,
    lo_open: bool,
    hi_open: bool,
}

impl ProbeRange {
    /// Whether the probe may follow the curve to x. Compared exactly: the ends are bounds of the probe (an end of the
    /// domain, half a repeat, or the reach of the step itself, which the probe's parameter meets exactly), not
    /// measurements.
    fn holds(&self, x: f64) -> bool {
        let above = match compare_exact(x, self.lo, "a probe against the ends of its range, bounds of the probe") {
            Ordering::Greater => true,
            Ordering::Equal => !self.lo_open,
            Ordering::Less => false,
        };
        let below = match compare_exact(x, self.hi, "a probe against the ends of its range, bounds of the probe") {
            Ordering::Less => true,
            Ordering::Equal => !self.hi_open,
            Ordering::Greater => false,
        };
        above && below
    }
}

impl Pair<'_> {
    /// Brings a candidate of a closed form into the ranges and keeps it if the curves come within the tolerance
    /// there: inside both ranges as it is ([`Pair::inside`]), otherwise moved to them ([`Pair::moved`]).
    fn settle(&self, t: f64, s: f64) -> Option<(f64, f64)> {
        self.meeting(self.inside(t, s).unwrap_or_else(|| self.moved(t)))
    }

    /// [`Pair::settle`] for a crossing (t, s) of two whole curves that cross in a second place: a place moved to the
    /// ranges is kept only on the side of its own crossing, by the `side` of a parameter of `a` on which each of the
    /// two crossings lies alone. A crossing far beyond the ranges is moved to an end of them, which can lie within the
    /// tolerance of `b` at the other crossing: that place belongs to the other crossing, and kept for this one it would
    /// be one crossing counted twice.
    ///
    /// # Preconditions
    /// Where `side` changes the curves lie farther apart than the tolerance.
    ///
    /// # Cost
    /// That of [`Pair::settle`]; two calls of `side` for a place moved.
    fn settle_apart(&self, (t, s): (f64, f64), side: impl Fn(f64) -> Ordering) -> Option<(f64, f64)> {
        if let Some(place) = self.inside(t, s) {
            return self.meeting(place);
        }
        self.meeting(self.moved(t)).filter(|&(moved, _)| side(moved) == side(t))
    }

    /// The parameters (t, s) in both ranges, moved by whole periods; empty where one lies beyond its range.
    fn inside(&self, t: f64, s: f64) -> Option<(f64, f64)> {
        Some((
            representative_in(t, self.t0, self.t1, self.a.period())?,
            representative_in(s, self.s0, self.s1, self.b.period())?,
        ))
    }

    /// The place in both ranges for the parameter t of `a`: moved into the range of `a`, projected onto `b` within its
    /// range and back onto `a`.
    fn moved(&self, t: f64) -> (f64, f64) {
        let t = clamp_periodic(t, self.t0, self.t1, self.a.period());
        let (s, _) = project(self.b, self.a.eval(t), self.s0, self.s1);
        let (t, _) = project(self.a, self.b.eval(s), self.t0, self.t1);
        (t, s)
    }

    /// The parameters (t, s) if the curves come within the tolerance of each other there.
    fn meeting(&self, (t, s): (f64, f64)) -> Option<(f64, f64)> {
        self.a.eval(t).coincides(self.b.eval(s), self.tol).then_some((t, s))
    }

    /// The point at (t, s) with `contact`.
    fn point(&self, (t, s): (f64, f64), contact: Contact) -> CurvePoint {
        CurvePoint {
            t,
            s,
            position: self.a.eval(t),
            contact,
        }
    }

    /// The contact at a common point (t, s): both curves followed from it to each side until they lie
    /// [`CONTACT_PROBE_FACTOR`] tolerances apart, along their whole extension (contact is a property of the curves at
    /// the point, not of the ranges). Touching if the separations on both sides point to the same side, otherwise
    /// crossing; also crossing if one side never separates within the model space. Each probe of a is projected onto b
    /// within a window around s (see [`PROBE_WINDOW`]), continued from the foot of the probe before it moved on as the
    /// step grows ([`PROBE_GROWTH`]: to first order the foot moves from s as the probe from t), by
    /// [`PreparedCurve::project_near`]; by the general projection where Newton from there does not converge. The foot
    /// is the nearest point of b in the window, not only a local one.
    ///
    /// The whole extension of a curve whose data end ([`DomainLimit::EndOfData`]) is that of the object the data
    /// describe: beyond that end either curve is followed along what its definition has there ([`Followed`]), where
    /// the caller knows its continuation. A curve ends there only where nothing continues it.
    fn classify(&self, t: f64, s: f64) -> Contact {
        self.probe(t, s).contact
    }

    /// True if the curves cross at the common point (t, s) by their tangents alone: the angle between them lies beyond
    /// what the difference of their curvature vectors leaves open at [`CROSSING_MARGIN`] · [`PROBE_GROWTH`] ·
    /// [`CONTACT_PROBE_FACTOR`] tolerances ([`is_tangent_within`]), and the walk of [`Pair::probe`] would stay on the
    /// definition of both curves: within the arc length it ends at ([`PROBE_GROWTH`] · P / (sin α · (1 − γ)), see
    /// [`CROSSING_MARGIN`]) of the point on `a`, and the window of the foot on `b` ([`PROBE_WINDOW`] times that), neither
    /// curve ends in the data or at half its repeat ([`local_range`]), where its continuation or its other side would
    /// decide. Then the walk ends with separations to opposite sides, as the first order says. False where a tangent or
    /// a curvature is not defined.
    ///
    /// # Cost
    /// The derivatives of both curves to the second order at the point, and the domain of each over its window.
    fn parts_by_first_order(&self, t: f64, s: f64) -> bool {
        let (da, db) = (self.a.derivatives(t, 2), self.b.derivatives(s, 2));
        let (Some(ta), Some(tb)) = (da.at(1).normalized(), db.at(1).normalized()) else {
            return false;
        };
        let (Some(ka), Some(kb)) = (da.curvature(), db.curvature()) else {
            return false;
        };
        // The angle between the lines of the tangents, the same for the curves that run towards or against each other.
        let sine = ta.cross(tb).length();
        let angle = atan2(sine, ta.dot(tb).abs());
        let probe = CONTACT_PROBE_FACTOR * self.tol;
        if is_tangent_within(angle, (ka - kb).length(), CROSSING_MARGIN * PROBE_GROWTH * probe) {
            return false;
        }
        let arc = PROBE_GROWTH * probe / (sine * (1.0 - SECOND_ORDER_SHARE));
        let (speed_a, speed_b) = (da.at(1).length(), db.at(1).length());
        let closed = |range: ProbeRange| !range.lo_open && !range.hi_open;
        closed(local_range(self.a, t, arc / speed_a)) && closed(local_range(self.b, s, PROBE_WINDOW * arc / speed_b))
    }

    /// The probe of [`Pair::classify`] at (t, s), with what a touch needs besides the contact: the side both
    /// separations point to and, per side, the first step at which the curves lie beyond the tolerance. Where the
    /// curves part by their tangents alone ([`Pair::parts_by_first_order`]) it is a crossing, without the walk.
    fn probe(&self, t: f64, s: f64) -> Probe {
        if self.parts_by_first_order(t, s) {
            Probe::CROSSING
        } else {
            self.walk(t, s)
        }
    }

    /// The probe of [`Pair::probe`] by the walk itself, from the point (t, s) along both curves.
    fn walk(&self, t: f64, s: f64) -> Probe {
        let crossing = Probe::CROSSING;
        let probe = CONTACT_PROBE_FACTOR * self.tol;
        let speed = self.a.derivative(t).length();
        let speed_b = self.b.derivative(s).length();
        // The steps are divided by the speeds: only a standstill, a speed of exactly zero, gives none.
        let standstill =
            |v: f64| compare_exact(v, 0.0, "a speed as a divisor, undefined only at zero") == Ordering::Equal;
        if standstill(speed) || standstill(speed_b) {
            return crossing;
        }
        let (a, b) = (
            Followed::new(self.a, self.beyond[0]),
            Followed::new(self.b, self.beyond[1]),
        );
        let mut sides = [None, None];
        let mut beyond = [None, None];
        for ((side, first_beyond), sign) in sides.iter_mut().zip(beyond.iter_mut()).zip([-1.0, 1.0]) {
            let mut step = self.tol / speed;
            let mut foot = s;
            while compare_exact(
                step * speed,
                2.0 * MODEL_EXTENT,
                "the length of a step against the model space, a bound of the probe",
            ) != Ordering::Greater
            {
                let x = t + sign * step;
                let Some(q) = a.point(t, step, x) else {
                    break;
                };
                let reach = PROBE_WINDOW * step * speed / speed_b;
                let (y, d, piece) = b.foot(q, s, reach, s + PROBE_GROWTH * (foot - s));
                foot = y;
                // The first step beyond the tolerance bounds the stretch of a touch on this side.
                if first_beyond.is_none()
                    && compare_exact(
                        d,
                        self.tol,
                        "a distance against the tolerance, the end of a stretch of a touch",
                    ) == Ordering::Greater
                {
                    *first_beyond = Some(step);
                }
                // The distance of the probe is a bound of the search, twice the tolerance: a separation on either side
                // of it lies beyond the tolerance, and the next step only doubles it.
                if compare_exact(
                    d,
                    probe,
                    "a distance against the separation the probe seeks, a bound of the search beyond the tolerance",
                ) != Ordering::Less
                {
                    *side = Some(q - b.at(y, piece.as_ref()));
                    break;
                }
                step *= PROBE_GROWTH;
            }
        }
        match sides {
            [Some(before), Some(after)] => {
                let contact = self.contact_of_sides(before, after, probe);
                let side = match contact {
                    Contact::Tangential => (before.normalized().expect("a separation is at least the probe long")
                        + after.normalized().expect("a separation is at least the probe long"))
                    .normalized(),
                    Contact::Transversal => None,
                };
                Probe { contact, side, beyond }
            }
            _ => crossing,
        }
    }

    /// Where the curves touching at (t, s) come closest within the range of `a` (see [`Probe`]): the least signed
    /// distance from `b` along the side both separations of the probe point to, between the first steps of the probe
    /// beyond the tolerance on either side, cut to the range of `a` (on a range of a whole period of a closed `a` the
    /// steps are not cut, and the result is taken into the range). Found by the golden section, [`TOUCH_SECTIONS`]
    /// times; the parameter of `b` at it by projection. The touch lies where the curves come closest, as the closed
    /// forms place it, not where a start value happened to meet the curves; at an end of a range that lies on that
    /// stretch, if they come as close there ([`Pair::end_as_close_as`]): the distance grows by the square of the way
    /// beside the least one, so it tells the place only to the root of its accuracy, more than the tolerance where the
    /// curves bend nearly alike, while an end is known.
    ///
    /// # Cost
    /// [`TOUCH_SECTIONS`] + 2 projections onto `b` within a window, mostly by Newton from the foot before, one onto the
    /// whole range, and those of the ends.
    fn touch(&self, (t, s): (f64, f64), side: Vec3, beyond: [Option<f64>; 2]) -> (f64, f64) {
        let whole_turn = self
            .a
            .period()
            .is_some_and(|p| compare_parameters(self.t1, self.t0 + p) != Comparison::Less);
        let range = Range::new(self.t0, self.t1);
        let end = |offset: Option<f64>, after: bool| {
            // A side never beyond the tolerance within the model space reaches as far as the range does.
            let x = match (offset, after) {
                (Some(o), false) => t - o,
                (Some(o), true) => t + o,
                (None, false) => self.t0,
                (None, true) => self.t1,
            };
            if whole_turn {
                x
            } else {
                clamp_exact(x, range.lo(), range.hi(), "a parameter cut to the range of a")
            }
        };
        let (mut lo, mut hi) = (end(beyond[0], false), end(beyond[1], true));
        // A stretch cut to a single parameter by the range leaves nothing to search.
        if compare_exact(lo, hi, "the ends of a stretch as cut, a single point where equal") != Ordering::Less {
            return (t, s);
        }
        let stretch = (lo, hi);
        // Each probe projected onto b within a window around s that holds the feet of the stretch, from the foot of the
        // probe before, as the probe of the contact projects.
        let reach = PROBE_WINDOW * (hi - lo) * self.a.derivative(t).length() / self.b.derivative(s).length();
        let window = local_range(self.b, s, reach);
        let onto = PreparedCurve::new(self.b, window.lo, window.hi);
        let mut foot = s;
        let mut depth = |x: f64| {
            let p = self.a.eval(x);
            let (y, _) = onto.project_near(p, foot).unwrap_or_else(|| onto.project(p));
            foot = y;
            (p - self.b.eval(y)).dot(side)
        };
        // The golden section: the interval shrinks by 1/φ per step, keeping the inner point of the smaller value.
        let ratio = (sqrt(5.0) - 1.0) / 2.0;
        let (mut x1, mut x2) = (hi - ratio * (hi - lo), lo + ratio * (hi - lo));
        let (mut d1, mut d2) = (depth(x1), depth(x2));
        for _ in 0..TOUCH_SECTIONS {
            if compare_exact(
                d1,
                d2,
                "depths of two probes, the smaller of which keeps its side; a tie keeps the left",
            ) != Ordering::Greater
            {
                hi = x2;
                (x2, d2) = (x1, d1);
                x1 = hi - ratio * (hi - lo);
                d1 = depth(x1);
            } else {
                lo = x1;
                (x1, d1) = (x2, d2);
                x2 = lo + ratio * (hi - lo);
                d2 = depth(x2);
            }
        }
        let middle = (lo + hi) / 2.0;
        // A stretch of a whole turn is not cut to the range.
        let in_range = |x: f64| match whole_turn {
            true => clamp_periodic(x, self.t0, self.t1, self.a.period()),
            false => x,
        };
        let middle = in_range(middle);
        let (sm, _) = project(self.b, self.a.eval(middle), self.s0, self.s1);
        // The touch must still be one: where the minimum leaves the tolerance (it cannot within a touch), the point found.
        let closest = match self.a.eval(middle).coincides(self.b.eval(sm), self.tol) {
            true => (middle, sm),
            false => (t, s),
        };
        self.end_as_close_as(closest, stretch)
            .map_or(closest, |(t, s)| (in_range(t), s))
    }

    /// The contact of two curves from their separations `before` and `after` on both sides of a common point, each at
    /// least `probe` long: touching where both point to the same side, crossing where they point to opposite sides.
    ///
    /// The tolerance of the side is the target of the projections ([`PROJECTION_TARGET`]), a target of a computation
    /// taken as the tolerance of a measurement: each separation runs from a point of `a` to its foot on `b`, found by a
    /// projection that converged to that target and is known no finer. Its direction is therefore known to that
    /// target over its length, and the lever is `probe`, the least length of a separation: the sign of the dot product
    /// of the directions is decided where it exceeds PROJECTION_TARGET / `probe`.
    ///
    /// # Cost
    /// O(1), two normalizations.
    fn contact_of_sides(&self, before: Vec3, after: Vec3, probe: f64) -> Contact {
        let direction = |v: Vec3| {
            v.normalized()
                .expect("a separation is at least the distance of the probe long")
        };
        match direction(before).side_within(direction(after), probe, PROJECTION_TARGET) {
            Comparison::Greater => Contact::Tangential,
            // Perpendicular within the tolerance: the curves part in different directions, neither to one side nor
            // across; no touch, which needs both separations on one side.
            Comparison::Within => Contact::Transversal,
            Comparison::Less => Contact::Transversal,
        }
    }

    /// The side of `a` to which `b` crosses it at (t, s) by their tangents, `Greater` for the left seen against the
    /// normal of their common plane. None for curves in no common plane, and where a tangent is not defined or the
    /// tangents are parallel within the angular resolution.
    ///
    /// # Cost
    /// The first derivative of both curves.
    fn side_crossed_to(&self, (t, s): (f64, f64)) -> Option<Ordering> {
        let normal = self.plane?;
        let along = self.a.derivative(t).normalized()?;
        let across = self.b.derivative(s).normalized()?;
        match classify(normal.dot(along.cross(across)), ANGULAR_RESOLUTION) {
            Comparison::Less => Some(Ordering::Less),
            Comparison::Within => None,
            Comparison::Greater => Some(Ordering::Greater),
        }
    }

    /// The overlap of `a` over [ta, tb] with `b`, if the curves lie within the tolerance of each other there in both
    /// directions and the section is longer than the tolerance on both of them; the parameters of `b` at the ends by
    /// projection.
    fn overlap(&self, ta: f64, tb: f64) -> Option<CurveOverlap> {
        let (sa, _) = project(self.b, self.a.eval(ta), self.s0, self.s1);
        let (sb, _) = project(self.b, self.a.eval(tb), self.s0, self.s1);
        self.overlap_with(ta, tb, sa, sb)
    }

    /// As [`Pair::overlap`] with the parameters `sa` and `sb` of `b` at the ends known, which the overlap keeps. The
    /// section on `b` that the checks measure runs from `sa` in its direction (along `b` where the tangents agree at
    /// the middle of the section, otherwise against it): on a closed `b` to the representative of `sb` it reaches
    /// first, a whole turn where that is `sa` itself ([`CurveOverlap::second_range`], which reads the overlap so);
    /// otherwise between `sa` and `sb`. The end on a closed `b` is the one reached in the direction of the section, not
    /// the larger of the two projections.
    fn overlap_with(&self, ta: f64, tb: f64, sa: f64, sb: f64) -> Option<CurveOverlap> {
        // The ends as the run or the closed form gives them; their distance in space decides the length.
        let reversed = compare_exact(
            ta,
            tb,
            "the ends of a section in the order of its run, an empty one none",
        ) != Ordering::Less;
        if reversed || !is_longer_than(self.a, ta, tb, self.tol) {
            return None;
        }
        let middle = (ta + tb) / 2.0;
        let (sm, _) = project(self.b, self.a.eval(middle), self.s0, self.s1);
        let along = self.a.derivative(middle).dot(self.b.derivative(sm));
        // The tangents of curves that lie on each other are parallel or opposite: the sign of their product is far
        // from zero.
        let same_direction = compare_exact(
            along,
            0.0,
            "the product of the tangents of curves on each other, far from zero: its sign",
        ) == Ordering::Greater;
        let section = CurveOverlap {
            t0: ta,
            t1: tb,
            s0: sa,
            s1: sb,
            same_direction,
            deviation: 0.0,
        };
        let (lo, hi) = section.second_range(self.b.period());
        // The checks of the largest distance need a range on the second curve; how long it is in space they decide.
        if compare_exact(lo, hi, "the ordered ends on the second curve, equal ones no range") != Ordering::Less {
            return None;
        }
        // A section is a stretch of both curves: one that is a point on `b` is where `a` crosses it, however long its
        // run within the tolerance on `a` is (a crossing at the end of the range of `a`: the whole run, a tolerance
        // long, within the tolerance of the foot).
        if !is_longer_than(self.b, lo, hi, self.tol) {
            return None;
        }
        // The ends of a run lie where the distance reaches the tolerance, known to the target of the root search.
        let limit = self.tol + PROJECTION_TARGET;
        let onto_b = PreparedCurve::new(self.b, self.s0, self.s1);
        let DistanceCheck::Within(there) = max_distance_between(self.a, &onto_b, ta, tb, Some(limit)) else {
            return None;
        };
        let onto_a = PreparedCurve::new(self.a, self.t0, self.t1);
        let DistanceCheck::Within(back) = max_distance_between(self.b, &onto_a, lo, hi, Some(limit)) else {
            return None;
        };
        Some(CurveOverlap {
            deviation: larger_exact(
                there,
                back,
                "the largest distances in both directions, the larger of which is the deviation; a tie changes nothing",
            ),
            ..section
        })
    }

    /// Sorts and merges the overlaps, drops the points in them (their ends included) and keeps of points within the
    /// tolerance of each other the one where the curves come closest ([`closer`]; on a tie the first by t), sorted by
    /// t.
    ///
    /// # Cost
    /// The overlaps sorted and each point tested against them; O(n log n) evaluations of `b` for the n points and
    /// O(n²) tests of coincidence.
    fn finish(&self, mut points: Vec<CurvePoint>, mut overlaps: Vec<CurveOverlap>) -> CurveIntersection {
        overlaps.sort_by(|x, y| {
            compare_exact(
                x.t0,
                y.t0,
                "starts of sections, sorted exactly (a tolerance would not be transitive); a tie keeps their order",
            )
        });
        let mut merged: Vec<CurveOverlap> = Vec::with_capacity(overlaps.len());
        for o in overlaps {
            // Sections that overlap or meet within the parameter resolution are one.
            let meets = |last: &CurveOverlap| match compare_parameters(o.t0, last.t1) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            };
            match merged.last_mut() {
                Some(last) if meets(last) => {
                    if compare_exact(
                        o.t1,
                        last.t1,
                        "the ends of joined sections, the later of which ends the union; a tie changes nothing",
                    ) == Ordering::Greater
                    {
                        last.t1 = o.t1;
                        last.s1 = o.s1;
                    }
                    last.deviation = larger_exact(
                        last.deviation,
                        o.deviation,
                        "deviations of joined sections, the largest of which bounds the union; a tie changes nothing",
                    );
                }
                _ => merged.push(o),
            }
        }
        // A point in a section, its ends included within the parameter resolution, is part of it.
        points.retain(|p| {
            !merged
                .iter()
                .any(|o| Range::new(o.t0, o.t1).holds(p.t) == Placement::Within)
        });
        let by_t = |x: &CurvePoint, y: &CurvePoint| {
            compare_exact(
                x.t,
                y.t,
                "parameters of points, sorted exactly (a tolerance would not be transitive); a tie keeps their order",
            )
        };
        points.sort_by(by_t);
        // The sort is stable: points at the same distance keep their order by t.
        let distance = |p: &CurvePoint| p.position.dist(self.b.eval(p.s));
        points.sort_by(|x, y| closer(distance(x), distance(y)));
        let mut kept: Vec<CurvePoint> = Vec::with_capacity(points.len());
        for p in points {
            if kept.iter().all(|k| !self.is_one_meeting(k.place(), p.place())) {
                kept.push(p);
            }
        }
        // A zone owns the whole meeting, including any duplicate candidates
        // merged into its representative. Closed forms also pass through here.
        kept.retain(|p| !self.in_zone(p.position));
        kept.sort_by(by_t);
        CurveIntersection {
            points: kept,
            overlaps: merged,
        }
    }

    /// Whether the curves meet at two places, each its parameters and its point, in one meeting: the places lie within
    /// the tolerance of each other, and both curves stay there between them. A curve that goes away and comes back, as
    /// the sides of a sharp turn do across a line, passes the place twice, in a meeting each.
    ///
    /// # Cost
    /// O(1), and for places within the tolerance of each other a few evaluations of the curves.
    fn is_one_meeting(&self, ((t, s), one): Place, ((t_other, s_other), other): Place) -> bool {
        one.coincides(other, self.tol)
            && self.stays(self.a, (self.t0, self.t1), t, t_other)
            && self.stays(self.b, (self.s0, self.s1), s, s_other)
    }

    /// Whether `curve` runs directly between its places at `u` and `v`, which lie in one meeting by the distance of the
    /// other curve: from the one to the other, over a period of it, or over the joint of a range whose ends meet.
    fn stays(&self, curve: &Curve, (lo, hi): (f64, f64), u: f64, v: f64) -> bool {
        let runs_directly = |from: f64, to: f64| {
            let (start, end) = (curve.eval(from), curve.eval(to));
            start.coincides(end, PLACES_OF_A_MEETING * self.tol)
                && curve.eval((from + to) / 2.0).coincides((start + end) * 0.5, self.tol)
        };
        let v = curve.period().map_or(v, |period| unroll(v, u, period));
        let (first, last) = (
            smaller_exact(u, v, "two parameters in their order"),
            larger_exact(u, v, "two parameters in their order"),
        );
        runs_directly(first, last)
            || (curve.eval(lo).coincides(curve.eval(hi), self.tol)
                && runs_directly(lo, first)
                && runs_directly(last, hi))
    }

    /// The caller already owns a meeting at this position.
    fn in_zone(&self, position: Vec3) -> bool {
        self.zones.iter().any(|zone| zone.holds(position))
    }

    /// Two lines. Parallel if they deviate over the shorter range by at most the tolerance (angle times length); then
    /// the section where they lie within the tolerance, a point if it is not longer than the tolerance. Otherwise the
    /// closest points of the lines, a crossing.
    fn line_line(&self, x: &Line, y: &Line) -> CurveIntersection {
        let (u, w) = (x.direction(), y.direction());
        let extent = smaller_exact(
            self.t1 - self.t0,
            self.s1 - self.s0,
            "the lengths of the ranges of two lines, the shorter of which bounds their deviation",
        );
        if u.is_parallel_within(w, extent, self.tol) {
            return self.parallel_lines(x, y);
        }
        let (t, s) = x.closest_parameters(y).expect(
            "lines that are not parallel within the tolerance over a range have directions not exactly parallel",
        );
        let points = self
            .settle(t, s)
            .map(|ts| self.point(ts, Contact::Transversal))
            .into_iter()
            .collect();
        self.finish(points, Vec::new())
    }

    /// Two parallel lines: the distance of x(t) from y is |q0 + t·q1| with q the part perpendicular to y, below the
    /// tolerance on an interval from a quadratic; cut to the range of x and to the range of y carried over to x. What
    /// is left is one point if it is not longer than the tolerance on either line, a touch where they come closest if
    /// the lines part inside both ranges (see the module: an overlap ends only where a range ends), else an overlap.
    fn parallel_lines(&self, x: &Line, y: &Line) -> CurveIntersection {
        let (u, w) = (x.direction(), y.direction());
        let offset = x.origin() - y.origin();
        let (q0, q1) = (offset.perpendicular_to(w), u.perpendicular_to(w));
        let (qa, qb, qc) = (q1.dot(q1), q0.dot(q1), q0.dot(q0) - self.tol * self.tol);
        // The quadratic qa·t² + 2·qb·t + qc is divided by qa: only exactly parallel lines (qa = 0) keep one distance.
        let (near_lo, near_hi) =
            if compare_exact(qa, 0.0, "a coefficient as a divisor, undefined only at zero") == Ordering::Equal {
                // The distance of the lines, not negative, against the tolerance: within it they lie on each other.
                if classify(q0.length(), self.tol) == Comparison::Greater {
                    return CurveIntersection::default();
                }
                (f64::NEG_INFINITY, f64::INFINITY)
            } else {
                // −discriminant / qa is the least squared distance less the squared tolerance: the root below needs it
                // not negative, and at zero the least distance is the tolerance, within it, an interval of no width.
                let discriminant = qb * qb - qa * qc;
                if compare_exact(
                    discriminant,
                    0.0,
                    "a discriminant under a square root, which needs it not negative; zero is a root",
                ) == Ordering::Less
                {
                    return CurveIntersection::default();
                }
                let root = sqrt(discriminant);
                ((-qb - root) / qa, (-qb + root) / qa)
            };
        let (k, c) = (u.dot(w), offset.dot(w));
        // The point of x at t has its foot at s = c + t·k on y; the range of y carried over to x is
        // [(s0 − c) / k, (s1 − c) / k], in either order. k is the product of two unit directions that the test above
        // took for parallel; at exactly zero (perpendicular lines, parallel only over a range no longer than the
        // tolerance) there is no map of the parameters, and the case is the limit of the formula: one foot c for every
        // t, so the whole of x where c lies in the range of y (its ends included within the parameter resolution),
        // nothing otherwise.
        let (y_lo, y_hi) = if compare_exact(k, 0.0, "a product as a divisor, undefined only at zero") == Ordering::Equal
        {
            match Range::new(self.s0, self.s1).holds(c) {
                Placement::Within => (f64::NEG_INFINITY, f64::INFINITY),
                Placement::Before | Placement::Beyond => return CurveIntersection::default(),
            }
        } else {
            let (ya, yb) = ((self.s0 - c) / k, (self.s1 - c) / k);
            (
                smaller_exact(ya, yb, "the range of the second line on the first, in either order"),
                larger_exact(ya, yb, "the range of the second line on the first, in either order"),
            )
        };
        let (start, end) = (
            larger_exact(
                self.t0,
                y_lo,
                "the ends of the ranges of both lines on the first, of which the intersection is taken",
            ),
            smaller_exact(
                self.t1,
                y_hi,
                "the ends of the ranges of both lines on the first, of which the intersection is taken",
            ),
        );
        let lo = larger_exact(
            near_lo,
            start,
            "the ends of two intervals, of which the intersection is taken",
        );
        let hi = smaller_exact(
            near_hi,
            end,
            "the ends of two intervals, of which the intersection is taken",
        );
        // Lengths along the first line, whose parameter is its arc length, and on the second, shorter by the cosine of
        // their angle: a gap beyond the tolerance leaves nothing, an interval within it on either line is one point.
        if classify(lo - hi, self.tol) == Comparison::Greater {
            return CurveIntersection::default();
        }
        let short = classify((hi - lo) * k.abs(), self.tol) != Comparison::Greater;
        // The interval of the quadratic ends inside both ranges by more than the parameter resolution; an infinite one
        // is that of lines at one distance, which never part.
        let parted = |near: f64, range_end: f64, inside: Comparison| {
            near.is_finite() && compare_parameters(near, range_end) == inside
        };
        if short || parted(near_lo, start, Comparison::Greater) || parted(near_hi, end, Comparison::Less) {
            // Where the lines come closest in the interval (the middle of one too short to tell), held in the range of
            // the first line.
            let closest = if short {
                (lo + hi) / 2.0
            } else {
                clamp_exact(-qb / qa, lo, hi, "the closest place held in the interval of a touch")
            };
            let at = clamp_exact(
                closest,
                self.t0,
                self.t1,
                "a place of a short interval, held in the range of the first line",
            );
            let points = self
                .settle(at, c + at * k)
                .map(|ts| self.point(ts, Contact::Tangential))
                .into_iter()
                .collect();
            return self.finish(points, Vec::new());
        }
        let overlaps = self.overlap(lo, hi).into_iter().collect();
        self.finish(Vec::new(), overlaps)
    }

    /// A line and a circle. In the plane of the circle (the line within the tolerance of it over its range, and not
    /// steeper than 45°): with δ the distance of the centre from the line, a tangential point at the foot of the
    /// centre where |ρ − δ| is at most the tolerance, two crossings where the line cuts deeper. Out of the plane: the
    /// point where the line passes through the plane, a crossing or a touch by the probe.
    fn line_circle(&self, x: &Line, c: &Circle) -> CurveIntersection {
        let f = c.frame();
        let a = f.local(x.origin());
        let u = f.local_vector(x.direction());
        let height = larger_exact(
            (a.z + self.t0 * u.z).abs(),
            (a.z + self.t1 * u.z).abs(),
            "the heights of the ends of a line over a plane, the larger of which bounds it over its range",
        );
        let v = u.xy();
        let (vv, speed) = (v.dot(v), v.length());
        let mut points = Vec::new();
        // In the plane: the line within the tolerance of it (a height, not negative) and not steeper than 45°, a bound
        // that chooses between the two ways, which both find the points of a line that lies so flat in the plane.
        let in_plane = classify(height, self.tol) == Comparison::Within
            && compare_exact(
                u.z.abs(),
                speed,
                "the rise of the line against its run in the plane, the bound of 45° that chooses the way",
            ) != Ordering::Greater;
        if in_plane {
            let p0 = a.xy();
            let tau = -p0.dot(v) / vv;
            let foot = p0 + v * tau;
            let distance = foot.length();
            // How deep the line cuts the circle, a length: within the tolerance it touches, beyond it it misses or
            // crosses twice.
            let candidates: Vec<(f64, Contact)> = match classify(c.radius() - distance, self.tol) {
                Comparison::Less => Vec::new(),
                Comparison::Within => vec![(tau, Contact::Tangential)],
                Comparison::Greater => {
                    let h = sqrt(c.radius() * c.radius() - distance * distance) / speed;
                    vec![(tau - h, Contact::Transversal), (tau + h, Contact::Transversal)]
                }
            };
            for (t, contact) in candidates {
                let s = c.frame().local(x.eval(t)).azimuth();
                let settled = match contact {
                    Contact::Tangential => self.settle(t, s),
                    // Between the two crossings lies the foot of the centre.
                    Contact::Transversal => self.settle_apart((t, s), |t| {
                        compare_exact(
                            t,
                            tau,
                            "a place where a line meets a circle against its deepest place inside, which lies farther \
                             from the circle than the tolerance",
                        )
                    }),
                };
                points.extend(settled.map(|ts| self.point(ts, contact)));
            }
        } else if compare_exact(u.z, 0.0, "a rise as a divisor, undefined only at zero") != Ordering::Equal {
            let t = -a.z / u.z;
            let s = c.frame().local(x.eval(t)).azimuth();
            if let Some((t, s)) = self.settle(t, s) {
                points.push(self.point((t, s), self.classify(t, s)));
            }
        }
        self.finish(points, Vec::new())
    }

    /// Two circles. In a common plane (the whole second circle within the tolerance of the plane of the first): with D
    /// the distance of the centres, circles that lie on each other all around, their farthest gap D + |ρ1 − ρ2| within
    /// the tolerance, overlap; circles whose outer or inner gap |D − (ρ1 + ρ2)| or ||ρ1 − ρ2| − D| is within the
    /// tolerance touch on the line of the centres; otherwise they cross twice or not at all. Out of a common plane: the points where the first passes through the plane of the
    /// second (or comes closest to it), each a crossing or a touch by the probe.
    ///
    /// Restricted arcs can overlap even when their supporting circles are not concentric. An overlap ends only at
    /// an end of a requested range: the same endpoint candidates and directed distance checks as the general
    /// intersection supply these overlaps. The isolated crossings still follow from the supporting circles.
    fn circle_circle(&self, c1: &Circle, c2: &Circle) -> CurveIntersection {
        let (f1, f2) = (c1.frame(), c2.frame());
        let (r1, r2) = (c1.radius(), c2.radius());
        let centre = f1.local(f2.origin());
        let (lx, ly) = (f1.local_vector(f2.x()), f1.local_vector(f2.y()));
        let lift = centre.z.abs() + r2 * Vec2::new(lx.z, ly.z).length();
        let mut points = Vec::new();
        let mut overlaps = Vec::new();
        // Lengths, compared with the tolerance: the lift of the second circle off the plane of the first (not
        // negative), the farthest gap of the whole circles (not negative) and the nearest ones.
        let within = |length: f64| classify(length, self.tol) == Comparison::Within;
        if within(lift) {
            let c = centre.xy();
            let distance = c.length();
            if within(distance + (r1 - r2).abs()) {
                self.concentric(c1, lx, ly, &mut points, &mut overlaps);
                return self.finish(points, overlaps);
            }
            let outer = distance - (r1 + r2);
            let inner = (r1 - r2).abs() - distance;
            let apart = |gap: f64| classify(gap, self.tol) == Comparison::Greater;
            if apart(outer) || apart(inner) {
                return self.finish(points, overlaps);
            }
            overlaps = self.endpoint_overlaps(
                &PreparedCurve::new(self.a, self.t0, self.t1),
                &PreparedCurve::new(self.b, self.s0, self.s1),
            );
            let phi = centre.azimuth();
            let candidates: Vec<(f64, Contact)> = if within(outer) {
                vec![(phi, Contact::Tangential)]
            } else if within(inner) {
                // Neither the radii nor the centres of circles that touch inside are equal: their difference and their
                // distance lie within the tolerance of each other, and their sum is beyond it. The larger holds the other.
                let first_outside = compare_exact(
                    r1,
                    r2,
                    "the radii of circles touching inside, apart by more than nothing: the larger holds the other",
                ) != Ordering::Less;
                vec![(if first_outside { phi } else { phi + PI }, Contact::Tangential)]
            } else {
                let along = (distance * distance + r1 * r1 - r2 * r2) / (2.0 * distance);
                let height = larger_exact(
                    r1 * r1 - along * along,
                    0.0,
                    "a square under a root, below zero only by rounding where the circles almost touch",
                );
                let beta = atan2(sqrt(height), along);
                vec![(phi - beta, Contact::Transversal), (phi + beta, Contact::Transversal)]
            };
            for (t, contact) in candidates {
                let s = c2.frame().local(c1.eval(t)).azimuth();
                let settled = match contact {
                    Contact::Tangential => self.settle(t, s),
                    // Between the two crossings lies the line of the centres.
                    Contact::Transversal => self.settle_apart((t, s), |t| {
                        compare_exact(
                            f1.local(c1.eval(t)).xy().dot(c.perpendicular()),
                            0.0,
                            "the side of a place where two circles meet of the line of their centres, on which they \
                             lie farther apart than the tolerance",
                        )
                    }),
                };
                points.extend(settled.map(|ts| self.point(ts, contact)));
            }
            return self.finish(points, overlaps);
        }
        // The height of the first circle over the plane of the second. Parallel planes have no amplitude and, with the
        // lift beyond the tolerance, no zeros.
        let n2 = f2.z();
        let height = Wave::new(
            (f1.origin() - f2.origin()).dot(n2),
            r1 * f1.x().dot(n2),
            r1 * f1.y().dot(n2),
        );
        let candidates = match height.zeros(self.tol) {
            WaveZeros::None => Vec::new(),
            WaveZeros::Touch(t) => vec![t],
            WaveZeros::Two(a, b) => vec![a, b],
        };
        // The two passes through the plane lie on either side of the first centre along the direction common to both
        // planes; at the centre along it the first circle lies farthest from the plane.
        let along = f1.z().cross(n2);
        let twice = candidates.len() > 1;
        for t in candidates {
            let s = c2.frame().local(c1.eval(t)).azimuth();
            let settled = if twice {
                self.settle_apart((t, s), |t| {
                    compare_exact(
                        (c1.eval(t) - f1.origin()).dot(along),
                        0.0,
                        "the side of a place where a circle passes a plane of the direction in which it lies farthest \
                         from the plane, beyond the tolerance",
                    )
                })
            } else {
                self.settle(t, s)
            };
            points.extend(settled.map(|(t, s)| self.point((t, s), self.classify(t, s))));
        }
        self.finish(points, overlaps)
    }

    /// Two concentric coplanar circles of equal radius within the tolerance: the second circle runs at the angle
    /// φ(s) = φ0 ± s of the first (+ if both run the same way), so its range is an interval of angles of the first,
    /// repeated every period. Each piece where it meets the range of the first is an overlap; where its length on the
    /// circle, signed so that the ranges past each other have a negative one, lies within the tolerance, the ranges
    /// touch in a tangential point, as the general way finds it. The periods are counted over the range of the second
    /// circle grown by the angle of the tolerance, the reach of the decision on each of them.
    fn concentric(
        &self,
        c1: &Circle,
        lx: Vec3,
        ly: Vec3,
        points: &mut Vec<CurvePoint>,
        overlaps: &mut Vec<CurveOverlap>,
    ) {
        let phi0 = lx.azimuth();
        // The normal of the second circle in the frame of the first, ±1 along its axis for coplanar circles.
        let sign = match compare_exact(
            lx.cross(ly).z,
            0.0,
            "the normal of a coplanar circle along the axis of the first, far from zero: its sign",
        ) {
            Ordering::Greater | Ordering::Equal => 1.0,
            Ordering::Less => -1.0,
        };
        let (ja, jb) = (phi0 + sign * self.s0, phi0 + sign * self.s1);
        let (own, other) = (Range::new(self.t0, self.t1), Range::spanning(ja, jb));
        let reach = self.tol / c1.radius();
        for k in periods_meeting(other.plus(Range::new(-reach, reach)), own, Some(TAU)) {
            let turn = TAU * k as f64;
            let (lo, hi) = own.inner_ends(Range::new(other.lo() + turn, other.hi() + turn));
            let s_of = |t: f64| (t - turn - phi0) * sign;
            match classify(c1.radius() * (hi - lo), self.tol) {
                Comparison::Greater => {
                    if let Some(o) = self.overlap_with(lo, hi, s_of(lo), s_of(hi)) {
                        overlaps.push(o);
                    }
                }
                Comparison::Within => {
                    let middle = (lo + hi) / 2.0;
                    if let Some(ts) = self.settle(middle, s_of(middle)) {
                        points.push(self.point(ts, Contact::Tangential));
                    }
                }
                // Past each other by more than the tolerance: nothing in common at this period.
                Comparison::Less => {}
            }
        }
    }

    /// The general way (see the module): candidates and runs from both curves, overlaps confirmed, the remaining
    /// points within the tolerance classified by the probe.
    ///
    /// Both curves are prepared once for the projections onto them and with the boxes of their spans, which the scans
    /// in both directions share.
    fn general(&self) -> Result<CurveIntersection, IntersectionError> {
        let (onto_a, onto_b) = (
            PreparedCurve::new(self.a, self.t0, self.t1),
            PreparedCurve::new(self.b, self.s0, self.s1),
        );
        let (spans_a, spans_b) = (onto_a.span_boxes(), onto_b.span_boxes());
        let near = [
            Reach::near(spans_a, spans_b, self.tol),
            Reach::near(spans_b, spans_a, self.tol),
        ];
        self.general_near((&onto_a, spans_a), (&onto_b, spans_b), &near, Scan::Covered)
    }

    /// [`Pair::general`] with each curve prepared and where each lies near the other (`near`, a then b): the scans
    /// visit only the spans of one curve that meet the reach of the other, the way `way` chooses. The second scan, of
    /// `b`, visits only what the first left in its windows: against `a` the spans of `a` that hold a window of the
    /// scan of `a` ([`Reach::within`]); where the first is the scan of `b` against the line or circle `a` in a common
    /// plane, only the spans of `b` that hold one of its windows. That loses nothing: the windows of a scan hold every
    /// point of its curve within the tolerance of the other, and a point of `b` within the tolerance of `a` has its
    /// partner on `a` in a window of the scan of `a`.
    fn general_near(
        &self,
        (onto_a, spans_a): (&PreparedCurve, &SpanBoxes),
        (onto_b, spans_b): (&PreparedCurve, &SpanBoxes),
        [near_a, near_b]: &[Reach; 2],
        way: Scan,
    ) -> Result<CurveIntersection, IntersectionError> {
        let mut candidates: Vec<(f64, f64)> = Vec::new();
        let mut runs: Vec<(f64, f64)> = Vec::new();
        let in_plane = match (self.a, self.plane) {
            (Curve::Line(line), Some(normal)) => Some((Signed::Line(line), normal)),
            (Curve::Circle(circle), Some(normal)) => Some((Signed::Circle(circle), normal)),
            _ => None,
        };
        let (mut gaps_a, mut gaps_b) = (Gaps::default(), Gaps::default());
        let first = match in_plane {
            Some((signed, normal)) => signed_scan(
                (signed, (self.t0, self.t1), near_a),
                normal,
                spans_b,
                (self.tol, way),
                |t, s| candidates.push((t, s)),
            )?,
            None => scan(
                spans_a,
                (onto_b, near_b, None),
                (self.tol, way),
                |t, s| candidates.push((t, s)),
                |lo, hi| runs.push((lo, hi)),
                |gap| gaps_a.push(gap),
            )?,
        };
        let by_a = 0..candidates.len();
        let within_a;
        let (near, within) = match in_plane {
            Some(_) => (near_a, Some(&first[..])),
            None => {
                within_a = Reach::within(spans_a, &first);
                (&within_a, None)
            }
        };
        let mut mapped: Vec<(f64, f64)> = Vec::new();
        scan(
            spans_b,
            (onto_a, near, within),
            (self.tol, way),
            |s, t| candidates.push((t, s)),
            |lo, hi| mapped.push((lo, hi)),
            |gap| gaps_b.push(gap),
        )?;
        for (lo, hi) in mapped {
            self.carry_run(onto_a, (lo, hi), &mut runs);
        }
        runs.sort_by(|x, y| {
            compare_exact(
                x.0,
                y.0,
                "starts of runs, sorted exactly (a tolerance would not be transitive); a tie keeps their order",
            )
        });
        let mut joined: Vec<(f64, f64)> = Vec::with_capacity(runs.len());
        for run in runs {
            // Runs that overlap or meet within the parameter resolution are one.
            let meets = |last: &(f64, f64)| match compare_parameters(run.0, last.1) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            };
            match joined.last_mut() {
                Some(last) if meets(last) => {
                    last.1 = larger_exact(
                        last.1,
                        run.1,
                        "the ends of joined runs, the later of which ends the union; a tie changes nothing",
                    );
                }
                _ => joined.push(run),
            }
        }
        let mut overlaps: Vec<_> = joined
            .into_iter()
            .filter(|&(lo, hi)| (self.may_end_overlap(lo) && self.may_end_overlap(hi)) || self.lies_over_run(lo, hi))
            .filter_map(|(lo, hi)| self.overlap(lo, hi))
            .collect();
        // The scan of the signed distance of a line or a circle has no gaps: it has no foot that could jump.
        if in_plane.is_none() {
            gaps_a.leave_out(&overlaps);
            let by_b = by_a.end..candidates.len();
            self.beside_meetings((onto_a, &gaps_a), (onto_b, &gaps_b), [by_a, by_b], &mut candidates)?;
            self.unseen((&gaps_a, &gaps_b), &mut candidates)?;
        }
        if self.uncovered_endpoints(&candidates, &overlaps) {
            overlaps.extend(self.endpoint_overlaps(onto_a, onto_b));
        }
        candidates.sort_by(|x, y| {
            compare_exact(
                x.0,
                y.0,
                "parameters of candidates, sorted exactly (a tolerance would not be transitive) so that repeated \
                 candidates lie next to each other and candidates at the same distance keep an order that does not \
                 depend on the scans",
            )
            .then(compare_exact(
                x.1,
                y.1,
                "parameters of candidates, sorted exactly (a tolerance would not be transitive) so that repeated \
                 candidates lie next to each other and candidates at the same distance keep an order that does not \
                 depend on the scans",
            ))
        });
        let points = self.candidate_points(&candidates, &overlaps);
        Ok(self.finish(self.join_shallow(points), overlaps))
    }

    /// The points of the candidates `candidates` (sorted by t, then s) outside the overlaps `overlaps`: each where the
    /// curves meet there within the tolerance, apart from a point already found, classified by the probe and moved to
    /// the place of its touch ([`Pair::probe`], [`Pair::touch`]). The candidates are taken the closest first
    /// ([`closer`]; on a tie in their order), so that of candidates within the tolerance of each other the point is
    /// where the curves come closest, not an end of a range beside it that still lies within the tolerance. An end
    /// where they come as close as there, as far as distances are known ([`is_as_close`]), is the point all the same:
    /// at a flat angle a crossing is found off its place by the accuracy of the distance over that angle, and a caller
    /// who knows the end would take it for another one. A candidate that repeats an earlier one ([`repeats_earlier`])
    /// is skipped: the same candidate gives the same point. A point that is a crossing by itself is a touch if `b` has
    /// come back over `a` after all the candidates of its meeting ([`Turns`]).
    ///
    /// # Cost
    /// Per candidate two evaluations, a test against the overlaps and against the earlier candidates with the same t
    /// (O(1) where they are few); the candidates within the tolerance sorted by distance and each tested against the
    /// points so far; per point the candidates once more, for an end, a probe and, at a touch, its golden section; per
    /// further candidate of the meeting of a crossing the tangents there. One allocation for the candidates within the
    /// tolerance beyond the points and one for the crossings.
    fn candidate_points(&self, candidates: &[(f64, f64)], overlaps: &[CurveOverlap]) -> Vec<CurvePoint> {
        // The candidates where the curves meet within the tolerance: the distance there, the index, the point on `a`.
        let mut meeting: Vec<(f64, usize, Vec3)> = Vec::new();
        for (i, &(t, s)) in candidates.iter().enumerate() {
            if repeats_earlier(candidates, i) {
                continue;
            }
            let (position, other) = (self.a.eval(t), self.b.eval(s));
            // A point in a section, its ends included within the parameter resolution, is part of it.
            if !position.coincides(other, self.tol)
                || overlaps
                    .iter()
                    .any(|o| Range::new(o.t0, o.t1).holds(t) == Placement::Within)
            {
                continue;
            }
            meeting.push((position.dist(other), i, position));
        }
        meeting.sort_by(|x, y| closer(x.0, y.0));
        let mut points: Vec<CurvePoint> = Vec::with_capacity(meeting.len());
        // Per point the candidate it was found at, and the crossings of the candidates of its meeting.
        let mut found: Vec<((f64, f64), Option<Turns>)> = Vec::with_capacity(meeting.len());
        // The places of the meetings in the zones: they take the candidates within the tolerance of them as a reported
        // point would, but are not probed.
        let mut left_out: Vec<Vec3> = Vec::new();
        for &(least, i, position) in &meeting {
            let is_there = |p: &CurvePoint| self.is_one_meeting(p.place(), (candidates[i], position));
            if let Some(k) = points.iter().position(is_there) {
                if points[k].contact == Contact::Transversal {
                    let (place, turns) = &mut found[k];
                    let (t, s) = candidates[i];
                    *turns = turns.or_else(|| Some(Turns::at(place.1, self.side_crossed_to(*place)?)));
                    if let (Some(known), Some(side)) = (*turns, self.side_crossed_to((t, s))) {
                        // Beside the seam of a closed curve the crossings follow each other over it.
                        let s = self.b.period().map_or(s, |period| unroll(s, place.1, period));
                        *turns = Some(known.and(s, side));
                    }
                }
                continue;
            }
            if left_out.iter().any(|p| p.coincides(position, self.tol)) {
                continue;
            }
            if self.in_zone(position) {
                left_out.push(position);
                continue;
            }
            let of_meeting = |&&(distance, k, there): &&(f64, usize, Vec3)| {
                is_as_close(distance, least)
                    && self.is_at_an_end(candidates[k])
                    && self.is_one_meeting((candidates[i], position), (candidates[k], there))
            };
            let (t, s) = candidates[meeting.iter().find(of_meeting).map_or(i, |&(_, end, _)| end)];
            let probe = self.probe(t, s);
            let at = match probe.side {
                Some(side) => self.touch((t, s), side, probe.beyond),
                None => (t, s),
            };
            points.push(self.point(at, probe.contact));
            found.push(((t, s), None));
        }
        for (point, (_, turns)) in points.iter_mut().zip(found) {
            if turns.is_some_and(Turns::come_back) {
                point.contact = Contact::Tangential;
            }
        }
        points
    }

    /// Whether the scans found distinct geometric range ends within the tolerance outside their confirmed overlaps.
    /// The scans already projected those ends: no extra projections are needed to rule out a missing overlap, the
    /// usual case. A seam of a full turn is not a geometric end.
    ///
    /// # Cost
    /// O(candidates · overlaps), two evaluations per uncovered endpoint candidate, no allocation.
    fn uncovered_endpoints(&self, candidates: &[(f64, f64)], overlaps: &[CurveOverlap]) -> bool {
        let mut first = None;
        for &(t, s) in candidates {
            if !self.is_at_an_end((t, s))
                || overlaps
                    .iter()
                    .any(|o| Range::new(o.t0, o.t1).holds(t) == Placement::Within)
            {
                continue;
            }
            let position = self.a.eval(t);
            if !position.coincides(self.b.eval(s), self.tol) {
                continue;
            }
            match first {
                None => first = Some(position),
                Some(p) if !position.coincides(p, self.tol) => return true,
                Some(_) => {}
            }
        }
        false
    }

    /// Overlaps bounded by ends of the requested ranges. Their ends on `a` are its own ends or the feet of the ends
    /// of `b`. Each neighbouring pair is confirmed by the same two directed distance checks as a sampled run.
    ///
    /// A partial overlap can be shorter than the spacing of the start values on both long arcs. Neither scan then
    /// finds two neighbouring values within the tolerance, although an end of each arc bounds a common stretch.
    /// The endpoints supply those candidates independently of the sampling density; no interior shallow cut can
    /// become an overlap, since every candidate is an end of a requested range.
    ///
    /// # Cost
    /// At most five projections and three overlap checks; one allocation of at most four parameters and the result.
    fn endpoint_overlaps(&self, onto_a: &PreparedCurve, onto_b: &PreparedCurve) -> Vec<CurveOverlap> {
        let (whole_a, whole_b) = self.whole_ranges();
        // A whole turn has a seam, not a geometric end that can bound a partial overlap. When only `a` is whole,
        // a section bounded by the ends of `b` can cross that seam: the same mapping as for a sampled run splits it.
        if whole_a {
            if whole_b {
                return Vec::new();
            }
            for s in [self.s0, self.s1] {
                let (_, distance) = onto_a.project(self.b.eval(s));
                match classify(distance, self.tol) {
                    Comparison::Less | Comparison::Within => {}
                    Comparison::Greater => return Vec::new(),
                }
            }
            let mut ranges = Vec::new();
            self.carry_run(onto_a, (self.s0, self.s1), &mut ranges);
            return ranges.into_iter().filter_map(|(lo, hi)| self.overlap(lo, hi)).collect();
        }
        let mut bounds = Vec::new();
        for t in [self.t0, self.t1] {
            let (_, distance) = onto_b.project(self.a.eval(t));
            match classify(distance, self.tol) {
                Comparison::Less | Comparison::Within => bounds.push(t),
                Comparison::Greater => {}
            }
        }
        for s in [self.s0, self.s1].into_iter().filter(|_| !whole_b) {
            let (t, distance) = onto_a.project(self.b.eval(s));
            match classify(distance, self.tol) {
                Comparison::Less | Comparison::Within => bounds.push(t),
                Comparison::Greater => {}
            }
        }
        bounds.sort_by(|a, b| compare_exact(*a, *b, "parameters on the first curve, sorted for adjacent candidates"));
        bounds.dedup_by(|a, b| same_parameter(*a, *b));
        bounds.windows(2).filter_map(|w| self.overlap(w[0], w[1])).collect()
    }

    /// Whether each requested range covers a whole closed curve: its ends are a seam, not geometric boundaries.
    ///
    /// # Cost
    /// O(1), no allocation.
    fn whole_ranges(&self) -> (bool, bool) {
        let whole = |curve: &Curve, lo, hi| curve.period().is_some_and(|p| covers_period(lo, hi, p));
        (whole(self.a, self.t0, self.t1), whole(self.b, self.s0, self.s1))
    }

    /// Carries the run [lo, hi] of `b` onto `a` (prepared as `onto_a`) and adds it to `runs`: between the feet of its
    /// ends, ascending. On a closed `a` a run whose foot of its middle lies outside that interval passes the seam of
    /// the range of `a` (or, on a range of less than a period, the part of `a` outside it): its parts from the later
    /// foot to the end of the range and from the start of the range to the earlier foot. A run over a whole turn of
    /// both curves has its ends on one foot and covers the range.
    ///
    /// # Cost
    /// Two projections onto `a`, a third on a closed `a`.
    fn carry_run(&self, onto_a: &PreparedCurve, (lo, hi): (f64, f64), runs: &mut Vec<(f64, f64)>) {
        let (ta, _) = onto_a.project(self.b.eval(lo));
        let (tb, _) = onto_a.project(self.b.eval(hi));
        let (first, last) = (
            smaller_exact(
                ta,
                tb,
                "the ends of a run carried onto the first curve, in either order",
            ),
            larger_exact(
                ta,
                tb,
                "the ends of a run carried onto the first curve, in either order",
            ),
        );
        if self.a.period().is_some() {
            let (middle, _) = onto_a.project(self.b.eval((lo + hi) / 2.0));
            // Feet on one curve, compared exactly: the middle lies between the ends or it does not.
            let inside = compare_exact(first, middle, "feet on one curve, of the same parameter") != Ordering::Greater
                && compare_exact(middle, last, "feet on one curve, of the same parameter") != Ordering::Greater;
            if !inside {
                runs.push((last, self.t1));
                runs.push((self.t0, first));
                return;
            }
        }
        runs.push((first, last));
    }

    /// The intersection `x` of `b` with `a` (the roles swapped) stated with `a` first ([`CurveIntersection::swapped`]),
    /// its sections on a closed `a` by their range on `a` ([`CurveOverlap::second_range`] of `x`), which runs from the
    /// end at the start of the section on `b` in its direction and is a whole turn where both ends are one point. A
    /// section whose range leaves the range of `a` is moved by whole periods onto it and split at its ends
    /// ([`periods_meeting`]), each part confirmed as an overlap of its own ([`Pair::overlap`]). The sections of the first
    /// curve lie within its range, those of the second may run across its seam.
    ///
    /// # Cost
    /// That of [`CurveIntersection::swapped`]; per section that leaves the range the checks of each part.
    fn restated(&self, x: CurveIntersection) -> CurveIntersection {
        let Some(period) = self.a.period() else {
            return x.swapped();
        };
        if x.overlaps.is_empty() {
            return x.swapped();
        }
        let own = Range::new(self.t0, self.t1);
        let mut overlaps = Vec::with_capacity(x.overlaps.len());
        for o in &x.overlaps {
            let (lo, hi) = o.second_range(Some(period));
            if own.holds(lo) != Placement::Before && own.holds(hi) != Placement::Beyond {
                // The end of the section on `b` that meets `lo` on `a`: its start where both run the same way.
                let (s0, s1) = if o.same_direction { (o.t0, o.t1) } else { (o.t1, o.t0) };
                overlaps.push(CurveOverlap {
                    t0: lo,
                    t1: hi,
                    s0,
                    s1,
                    ..*o
                });
                continue;
            }
            let section = Range::new(lo, hi);
            for k in periods_meeting(section, own, Some(period)) {
                let turn = period * k as f64;
                let (lo, hi) = own.inner_ends(Range::new(section.lo() + turn, section.hi() + turn));
                overlaps.extend(self.overlap(lo, hi));
            }
        }
        let points = CurveIntersection {
            points: x.points,
            overlaps: Vec::new(),
        }
        .swapped()
        .points;
        self.finish(points, overlaps)
    }

    /// True if an overlap of the general way may end at t on `a` (see the module): at an end of the range of `a`, or
    /// within the tolerance of an end of the range of `b` (the target of the root search that found the end added),
    /// where the curves lie on each other beyond the end. Elsewhere they part inside both ranges.
    ///
    /// # Cost
    /// Three evaluations.
    fn may_end_overlap(&self, t: f64) -> bool {
        let p = self.a.eval(t);
        let limit = self.tol + PROJECTION_TARGET;
        same_parameter(t, self.t0)
            || same_parameter(t, self.t1)
            || p.coincides(self.b.eval(self.s0), limit)
            || p.coincides(self.b.eval(self.s1), limit)
    }

    /// True if the curves lie on each other over the run [lo, hi] of `a` that ends inside both ranges (where the
    /// distance reaches the tolerance on both sides), decided as the band decides a part with borders of one sign
    /// ([`pm_numerics::Band`]): the curves part to the same side at both ends (the separations from `b` there point the
    /// same way, beyond the accuracy of their product: not a crossing, whose separations are opposite), and the
    /// distance is level at some place of the run and not curved over it ([`RUN_PLACES`] places from end to end, each
    /// change over half the run in space): level where the velocity of `a` across `b` along that side does not change
    /// it by [`TOUCH_DEPTH_SHARE`] of the depth (the tolerance less the closest distance at the places), curved where
    /// half the difference of the curvature vectors along it times the square of half the run changes it by more than
    /// the accuracy of the distance, [`PROJECTION_TARGET`], at every place, with one sign. Such a run is the band of
    /// curves lying on each other: an overlap, which [`Pair::overlap`] confirms by the largest distance in both
    /// directions. A touch bends apart over its whole run; two curves that pass each other at a flat angle part by
    /// their slope everywhere, level nowhere, also where their curvatures hardly differ. The curvatures are measured at
    /// the places of the run, not proven over it.
    ///
    /// # Cost
    /// Two projections at the ends and per place a projection and the second derivatives of both curves.
    fn lies_over_run(&self, lo: f64, hi: f64) -> bool {
        let separation = |t: f64| {
            let p = self.a.eval(t);
            let (s, _) = project(self.b, p, self.s0, self.s1);
            (p - self.b.eval(s), s)
        };
        let ((before, _), (after, _)) = (separation(lo), separation(hi));
        // Each separation is about the tolerance long and placed to the target of the projection: their product is
        // known to the tolerance times that target.
        match classify(before.dot(after), self.tol * PROJECTION_TARGET) {
            Comparison::Greater => {}
            Comparison::Within | Comparison::Less => return false,
        }
        let Some(side) = (before + after).normalized() else {
            return false;
        };
        let reach = self.a.eval(lo).dist(self.a.eval(hi)) / 2.0;
        let places: Vec<(f64, f64, f64)> = (0..=RUN_PLACES)
            .map(|k| {
                let t = part_bound(lo, hi, RUN_PLACES, k);
                let (gap, s) = separation(t);
                (t, s, gap.length())
            })
            .collect();
        // The depth of the run below the tolerance, which a touch makes by the difference of its curvatures over its
        // half width: its share of it is what the curvature at a place must account for.
        let closest = smallest_exact(
            places.iter().map(|&(_, _, d)| d),
            self.tol,
            "distances at the places of a run, the smallest of which is its depth; a tie changes nothing",
        );
        let depth = larger_exact(
            (self.tol - closest) * TOUCH_DEPTH_SHARE,
            0.0,
            "a share of the depth of a run, not negative where its closest place lies at the tolerance by rounding",
        );
        // Per place the change of the distance over half the run by the velocity of `a` across `b` along the side
        // (the first order) and by the difference of the curvatures along it (the second), each against the share of
        // the depth.
        let mut sign: Option<Comparison> = None;
        let mut level = false;
        let mut curved = true;
        for &(t, s, _) in &places {
            let (da, db) = (self.a.derivatives(t, 2), self.b.derivatives(s, 2));
            let (Some(ka), Some(kb), Some(along)) = (da.curvature(), db.curvature(), db.at(1).normalized()) else {
                return false;
            };
            let across = da.at(1).perpendicular_to(along).dot(side);
            level |= classify(across * reach, depth) == Comparison::Within;
            curved &= match classify((ka - kb).dot(side) * reach * reach / 2.0, PROJECTION_TARGET) {
                Comparison::Within => false,
                apart => *sign.get_or_insert(apart) == apart,
            };
        }
        level && !curved
    }

    /// Whether the place (t, s) lies at an end of the range of one of the curves. A seam of a full turn is no end.
    ///
    /// # Cost
    /// O(1).
    fn is_at_an_end(&self, (t, s): (f64, f64)) -> bool {
        let (whole_a, whole_b) = self.whole_ranges();
        !whole_a && (same_parameter(t, self.t0) || same_parameter(t, self.t1))
            || !whole_b && (same_parameter(s, self.s0) || same_parameter(s, self.s1))
    }

    /// Of the ends of the ranges that lie on the stretch [lo, hi] of `a` within the tolerance of the other curve, the
    /// one where the curves come closest, if they come as close there as at the place (t, s) of the stretch as far as
    /// distances are known ([`PROJECTION_TARGET`]).
    ///
    /// # Cost
    /// A projection per end.
    fn end_as_close_as(&self, (t, s): (f64, f64), (lo, hi): (f64, f64)) -> Option<(f64, f64)> {
        let (whole_a, whole_b) = self.whole_ranges();
        let stretch = Range::new(lo, hi);
        let of_a = [self.t0, self.t1]
            .into_iter()
            .filter(|&end| !whole_a && stretch.holds(end) == Placement::Within)
            .map(|end| (end, project(self.b, self.a.eval(end), self.s0, self.s1).0));
        let of_b = [self.s0, self.s1]
            .into_iter()
            .filter(|_| !whole_b)
            .map(|end| (project(self.a, self.b.eval(end), lo, hi).0, end));
        let apart = |(t, s): (f64, f64)| self.a.eval(t).dist(self.b.eval(s));
        let (end, distance) = of_a
            .chain(of_b)
            .map(|end| (end, apart(end)))
            .min_by(|x, y| closer(x.1, y.1))?;
        is_as_close(distance, apart((t, s))).then_some(end)
    }

    /// Joins points between which the curves stay within the tolerance of each other, each of them, into one tangential
    /// point: the curves cut each other less deeply than the tolerance there, the case the closed forms report as one
    /// touch where they come closest. It lies in the middle of the chain, but at an end of one of the curves where one
    /// is in the chain and they come as close there as at its other points ([`is_as_close`]), of several such ends at
    /// the closest: curves that leave a common end along each other lie within the tolerance beside it, far longer than
    /// that where they bend alike, and a caller who knows the end would take a place beside it for another one.
    fn join_shallow(&self, mut points: Vec<CurvePoint>) -> Vec<CurvePoint> {
        points.sort_by(|x, y| {
            compare_exact(
                x.t,
                y.t,
                "parameters of points, sorted exactly (a tolerance would not be transitive); a tie keeps their order",
            )
        });
        if points.len() < 2 {
            return points;
        }
        let onto = PreparedCurve::new(self.b, self.s0, self.s1);
        let lies_on = |check: DistanceCheck| matches!(check, DistanceCheck::Within(_));
        let within = |from: f64, to: f64| lies_on(max_distance_between(self.a, &onto, from, to, Some(self.tol)));
        // The same of `b` between two points: it may leave `a` and come back to it.
        let within_on_b = |from: f64, to: f64| {
            let to = self.b.period().map_or(to, |period| unroll(to, from, period));
            let (first, last) = (
                smaller_exact(from, to, "two parameters in their order"),
                larger_exact(from, to, "two parameters in their order"),
            );
            same_parameter(first, last)
                || lies_on(max_distance_to_piece(
                    self.b, self.a, first, last, self.t0, self.t1, self.tol,
                ))
        };
        let mut joined: Vec<CurvePoint> = Vec::with_capacity(points.len());
        let mut chain_start: Option<f64> = None;
        // The places of the chain with the distances of the curves there, the closest first.
        let mut places: Vec<((f64, f64), f64)> = Vec::new();
        for p in points {
            // From the place of the chain so far, which lies in it.
            let close = joined
                .last()
                .is_some_and(|last: &CurvePoint| within(last.t, p.t) && within_on_b(last.s, p.s));
            if !close {
                chain_start = Some(p.t);
                places.clear();
            }
            places.push(((p.t, p.s), p.position.dist(self.b.eval(p.s))));
            places.sort_by(|x, y| closer(x.1, y.1));
            if !close {
                joined.push(p);
                continue;
            }
            let end = places
                .iter()
                .find(|&&(at, distance)| self.is_at_an_end(at) && is_as_close(distance, places[0].1));
            let at = end.map_or_else(
                || {
                    let start = chain_start.expect("a chain starts with the first point");
                    let middle = (start + p.t) / 2.0;
                    (middle, project(self.b, self.a.eval(middle), self.s0, self.s1).0)
                },
                |&(at, _)| at,
            );
            if let Some(last) = joined.last_mut() {
                *last = self.point(at, Contact::Tangential);
            }
        }
        // On a closed curve over a whole period the last and the first point may be one touch across the seam; the
        // first stays. Over more than a period the first point a period later may lie before the last one, the same
        // touch found again: the curves are checked between the two in their order.
        // A range of a period within the parameter resolution is a whole period.
        if let Some(period) = self.a.period()
            && compare_parameters(self.t1, self.t0 + period) != Comparison::Less
            && joined.len() > 1
        {
            let (first, last) = (joined[0].t, joined[joined.len() - 1].t);
            let again = first + period;
            let (from, to) = (
                smaller_exact(
                    last,
                    again,
                    "the last point and the first a period later, in their order",
                ),
                larger_exact(
                    last,
                    again,
                    "the last point and the first a period later, in their order",
                ),
            );
            if within(from, to) {
                joined.pop();
                joined[0].contact = Contact::Tangential;
            }
        }
        joined
    }
}

/// How the general way chooses the stretches of a group of spans it scans at the start values of the sampled scan. The
/// sampled scan is the covered one with the whole group as its one window, so the tests compare both through the same
/// code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Scan {
    /// Only the windows where the Lipschitz constant of the distance cannot exclude the tolerance ([`windows`]).
    Covered,
    /// The whole group: the sampled scan, of which the windows are an optimization.
    #[cfg(test)]
    Sampled,
}

/// Scans the curve of `a` over its range against `b`, prepared for the projection onto it, for the candidates (t, s)
/// and the runs (lo, hi) of the general way: the separations at those ends of the range of `a` that lie in a group of
/// spans near `b` are candidates; within every group the windows where `a` may come within the tolerance of `b`
/// ([`windows`] with the distance D(t) of a(t) from `b`) are scanned at their ends and at the start values of the
/// sampled scan in them ([`scan_values`]), and what lies between those values is told to `gap`, ascending. Returns the
/// windows, ascending. `way` is [`Scan::Covered`] but in the tests.
///
/// Only the spans of `a` whose box, widened by the tolerance, meets `near`, where `b` lies near `a` ([`Reach`]), and
/// that meet one of the intervals `within` where given, are scanned, each group of such spans in a row for itself
/// ([`near_groups`]): a point of `a` within the tolerance of `b` lies in such a span, and so does every run, because
/// between two groups `a` lies farther from `b` than the tolerance. A long curve that comes near the other only in a
/// few spans so costs the start values of those, and an end of the range outside every group, farther than the
/// tolerance from `b`, would only be a candidate that the general way drops.
///
/// The windows lose no point and no run of the sampled scan (all start values of the group): D is 1-Lipschitz in
/// a(t), so over a span the bound of the speed of `a` is a Lipschitz constant of D − tol, and a part of a span left
/// out of the windows has D > tol throughout ([`Lipschitz::cover`]). Every candidate the general way keeps lies within
/// the tolerance ([`Pair::general_near`] drops the others), so a minimum of D in such a part, which the sampled scan
/// finds as well, was never a result; a run is a stretch within the tolerance and lies in a window. A window is a
/// union of leaves of the halving of a span, whose ends are start values of the sampled scan (up to the rounding of
/// the halving, where a value of its own takes the place of one), so it holds the start values of the sampled scan
/// over its stretch, and where it borders a part left out its end lies beyond the tolerance. The brackets of the
/// minima, and those in which the ends of runs are refined between a start value within and one beyond the tolerance,
/// are therefore those of the sampled scan: the candidates and the runs are the same within the target of their root
/// searches, and their treatment after the scan is unchanged.
///
/// # Errors
/// [`IntersectionError::NotConverged`] if a root search fails (only for values that are not numbers).
///
/// # Cost
/// Per group the evaluations of [`windows`] and those of [`scan_values`] in the windows, each a projection onto `b`.
/// A span that comes no nearer to `b` than about the length of a leaf in space falls away after one projection, where
/// the sampled scan took [`DISTANCE_SAMPLES`].
fn scan(
    a: &SpanBoxes,
    (b, near, within): (&PreparedCurve, &Reach, Option<&[(f64, f64)]>),
    (tol, way): (f64, Scan),
    mut candidate: impl FnMut(f64, f64),
    mut run: impl FnMut(f64, f64),
    mut gap: impl FnMut(Gap),
) -> Result<Vec<(f64, f64)>, IntersectionError> {
    let (curve, (t0, t1)) = (a.curve(), a.range());
    let separation = |t: f64| separation(curve, b, t);
    let groups = near_groups(a, near, tol, within);
    for t in group_ends(&groups, t0, t1) {
        candidate(t, separation(t).s);
    }
    let mut scanned = Vec::new();
    for group in groups {
        let mut known = Known::default();
        let windows = match way {
            Scan::Covered => windows(curve, (&group, group_boxes(a, &group)), (near, tol), |t| {
                let s = separation(t);
                known.keep(t, s);
                s.distance - tol
            }),
            #[cfg(test)]
            Scan::Sampled => vec![(group[0], group[group.len() - 1])],
        };
        let known = known.sorted();
        let samples = known.snapped(distance_samples(&group));
        let evaluate = |t: f64| known.get(t).unwrap_or_else(|| separation(t));
        for &w in &windows {
            scan_values(
                curve,
                (&evaluate, &separation),
                &window_values(w, &samples),
                tol,
                (&mut candidate, &mut run, &mut gap),
            )?;
        }
        scanned.extend(windows);
    }
    Ok(scanned)
}

/// The boxes of the spans of `group`, a group of the spans of `spans` ([`near_groups`]).
///
/// # Cost
/// A binary search in the bounds of the spans.
fn group_boxes<'s>(spans: &'s SpanBoxes, group: &[f64]) -> &'s [Box3] {
    let first = spans.bounds().partition_point(|&b| {
        compare_exact(
            b,
            group[0],
            "the bounds of the spans, of which the bounds of a group are copies",
        ) == Ordering::Less
    });
    &spans.boxes()[first..first + group.len() - 1]
}

/// The ends of the range [t0, t1] of a curve that lie in one of `groups` ([`near_groups`]): the first bound of the
/// first group and the last of the last where they are the ends of the range.
///
/// # Cost
/// O(1), no allocation.
fn group_ends(groups: &[Vec<f64>], t0: f64, t1: f64) -> impl Iterator<Item = f64> {
    let at = |bound: f64, end: f64| {
        compare_exact(
            bound,
            end,
            "a bound of the spans against an end of the range, which the first and the last bound are themselves",
        ) == Ordering::Equal
    };
    let start = groups.first().is_some_and(|g| at(g[0], t0));
    let end = groups.last().is_some_and(|g| at(g[g.len() - 1], t1));
    [(start, t0), (end, t1)]
        .into_iter()
        .filter(|&(near, _)| near)
        .map(|(_, t)| t)
}

/// The values of a function at the parameters where a cover evaluated it ([`windows`]), so that the scan of its
/// windows at the start values of the sampled scan evaluates none of them again: the middles of the parts of the
/// halving of a span are start values up to the rounding of the halving.
///
/// Invariant: after [`Known::sorted`], `at` ascends by the parameter. Established by [`Known::sorted`].
///
/// # Cost
/// The parameter and the value per evaluation of the cover; one allocation, growing with them.
struct Known<T> {
    at: Vec<(f64, T)>,
}

impl<T> Default for Known<T> {
    fn default() -> Known<T> {
        Known { at: Vec::new() }
    }
}

impl<T: Copy> Known<T> {
    /// Keeps `value` at `t`.
    fn keep(&mut self, t: f64, value: T) {
        self.at.push((t, value));
    }

    /// The same, ascending by the parameter, for the lookups.
    fn sorted(mut self) -> Known<T> {
        self.at.sort_by(|x, y| {
            compare_exact(
                x.0,
                y.0,
                "parameters of the evaluations of a cover, sorted exactly for the lookup of exactly these",
            )
        });
        self
    }

    /// `samples`, ascending, each replaced by a parameter kept within the parameter resolution of it, so that its
    /// value is found by [`Known::get`].
    ///
    /// # Cost
    /// A binary search per sample.
    fn snapped(&self, mut samples: Vec<f64>) -> Vec<f64> {
        for t in &mut samples {
            // The search finds the neighbours of the sample; whether one is near it decides the parameter resolution.
            let i = self.at.partition_point(|k| {
                compare_exact(
                    k.0,
                    *t,
                    "parameters sorted exactly, searched for the neighbours of a sample",
                ) == Ordering::Less
            });
            let near = [i.checked_sub(1), Some(i)]
                .into_iter()
                .flatten()
                .filter_map(|j| self.at.get(j));
            if let Some(&(k, _)) = near.into_iter().find(|k| same_parameter(k.0, *t)) {
                *t = k;
            }
        }
        samples
    }

    /// The value kept at exactly `t`.
    ///
    /// # Cost
    /// A binary search.
    fn get(&self, t: f64) -> Option<T> {
        let i = self
            .at
            .binary_search_by(|k| {
                compare_exact(
                    k.0,
                    t,
                    "parameters at which values are kept, looked up by exactly these",
                )
            })
            .ok()?;
        Some(self.at[i].1)
    }
}

/// The windows of the group of spans `spans` of `curve`, with their boxes `boxes`, where a distance d of the curve from
/// something that lies in `near` may come within the tolerance `tol`, ascending and disjoint, from f(t) = d − tol,
/// `excess`: per span the parts whose boxes may come within the tolerance of `near` ([`near_parts`]), and on each the
/// cover of f ([`Lipschitz::cover`]) with the bound of the speed of the curve over the span as its Lipschitz constant
/// (a distance from a fixed set is 1-Lipschitz in space, so it changes by at most |C′| per unit of t) and the target
/// of the projection as the accuracy of d. A part where f at its middle exceeds that constant times the reach by more
/// than the accuracy has d > tol throughout and falls away; the rest are the windows,
/// joined where they meet at the bound of two spans. A part over which the curve has no finite bound of its speed, or
/// whose leaves would not be wider than the parameter resolution, is a window as a whole: the sampled scan there.
///
/// The parts are parts of the halving of the span down to its leaves, which the cover would visit as well, so that the
/// cover of a part judges the parts below it as the cover of the span does; a part that falls away by its boxes falls
/// away without an evaluation, as it would by f, since every point of the curve within the tolerance of the other lies
/// in a part whose box comes within the tolerance of `near`.
///
/// The leaves of the cover are a span over half of [`DISTANCE_SAMPLES`] wide (grown by the parameter resolution for the
/// rounding of the halving), so that the middle of every part the cover judges, down to the leaves, is a start value
/// of the sampled scan, and the ends of the windows are start values: the scan of a window then takes the values of
/// the cover at its start values ([`Known`]) and evaluates no parameter twice, and the windows together never cost
/// more evaluations than the sampled scan.
///
/// # Cost
/// Per span the boxes of [`near_parts`] and the evaluations of the cover, each at a start value of the sampled scan:
/// one at the middle of a span that falls away at once, at most [`DISTANCE_SAMPLES`] − 1 for a span near the tolerance
/// throughout, none for a span whose parts all fall away by their boxes. One allocation for the windows and three per
/// span for its parts and the cover.
fn windows(
    curve: &Curve,
    (spans, boxes): (&[f64], &[Box3]),
    (near, tol): (&Reach, f64),
    mut excess: impl FnMut(f64) -> f64,
) -> Vec<(f64, f64)> {
    let mut windows: Vec<(f64, f64)> = Vec::new();
    for (w, whole) in spans.windows(2).zip(boxes) {
        let (lo, hi) = (w[0], w[1]);
        let resolution = parameter_resolution_at(larger_exact(
            lo.abs(),
            hi.abs(),
            "the magnitudes of the ends of a span, the larger of which sets the resolution",
        ));
        let width = (hi - lo) / (DISTANCE_SAMPLES / 2) as f64 + resolution;
        let constant = curve.derivative_bound(lo, hi).filter(|b| b.is_finite());
        // Leaves no wider than the resolution leave the part to the sampled scan, which is right on either side.
        let wide = compare_exact(
            width,
            2.0 * resolution,
            "the width of the leaves against the resolution, the bound below which the cover gives way to the scan",
        ) == Ordering::Greater;
        for (a, b) in near_parts(curve, (lo, hi), whole, (near, tol)) {
            match constant {
                Some(constant) if wide => {
                    for c in Lipschitz::cover(&mut excess, a, b, constant, width, PROJECTION_TARGET) {
                        join(&mut windows, c);
                    }
                }
                _ => join(&mut windows, (a, b)),
            }
        }
    }
    windows
}

/// How many halvings of a span its parts are divided into for their boxes ([`near_parts`]): four, sixteenths of the
/// span, two halvings below the leaves of the cover (quarters, see [`windows`]). A leaf falls away by its boxes where
/// none of its sixteenths comes within the tolerance of the other curve. On the round of the rim of a bore through a
/// half torus, a contact curve a millimetre beside the edge of its support, the pieces of the edge, seven millimetres
/// long, are told apart from the boxes of the contact curve by boxes of sixteenths (0.44 mm) but not of quarters
/// (1.75 mm); each halving more doubles the boxes of a leaf near the other curve.
const BOX_HALVINGS: u32 = 4;

/// How many halvings of a span reach its leaves, the parts the cover of [`windows`] judges as a whole: a span into
/// half of [`DISTANCE_SAMPLES`].
const LEAF_HALVINGS: u32 = (DISTANCE_SAMPLES / 2).trailing_zeros();

/// How much larger than every box of the reach of the other curve that it meets a part must be before it is halved for
/// its boxes ([`near_parts`]): twice, so that its halves are still no smaller than those boxes. A part no larger than
/// the boxes it meets is told apart from them no better by its halves, whose boxes are new boxes of the curve each (a
/// pass over the patches of a surface for a curve on it), where the box of a span is kept.
const BOX_REFINEMENT_RATIO: f64 = 2.0;

/// The parts of the span [lo, hi] of `curve`, whose box is `whole`, that may come within `tol` of `near`, ascending:
/// parts of the halving of the span down to its leaves ([`LEAF_HALVINGS`]). A part whose box, widened by `tol`, misses
/// `near` falls away; a part no more than [`BOX_REFINEMENT_RATIO`] times as large as every box of `near` it meets is
/// kept whole; any other is halved, and kept whole again where both halves are. A leaf is kept where one of its parts
/// of [`BOX_HALVINGS`] halvings of the span comes within `tol` of `near` by its box.
///
/// # Preconditions
/// `whole` holds the curve over [lo, hi] and meets `near` widened by `tol` (the span lies in a group near it).
///
/// # Cost
/// Two boxes of the curve ([`CurveEval::part_box`]) per part halved, and per kept leaf the boxes of its parts down to
/// [`BOX_HALVINGS`] until one meets `near`; a test of each box against `near`. One allocation.
fn near_parts(curve: &Curve, (lo, hi): (f64, f64), whole: &Box3, (near, tol): (&Reach, f64)) -> Vec<(f64, f64)> {
    let mut parts = Vec::new();
    halve_near(curve, (lo, hi), whole, (near, tol), 0, &mut parts);
    parts
}

/// The parts of [lo, hi], a part of the halving of a span `depth` halvings down with the box `whole`, for
/// [`near_parts`], appended to `parts`.
fn halve_near(
    curve: &Curve,
    (lo, hi): (f64, f64),
    whole: &Box3,
    (near, tol): (&Reach, f64),
    depth: u32,
    parts: &mut Vec<(f64, f64)>,
) {
    if depth == LEAF_HALVINGS {
        if meets_below(curve, (lo, hi), (near, tol), depth) {
            parts.push((lo, hi));
        }
        return;
    }
    if !near.is_finer_than(whole, tol) {
        parts.push((lo, hi));
        return;
    }
    let middle = lo + (hi - lo) / 2.0;
    let before = parts.len();
    let mut kept_whole = 0;
    for half in [(lo, middle), (middle, hi)] {
        let b = curve.part_box(half.0, half.1);
        if near.meets(&b.expanded(tol)) {
            let from = parts.len();
            halve_near(curve, half, &b, (near, tol), depth + 1, parts);
            let whole = parts.len() == from + 1
                && equal_exact(
                    &parts[from],
                    &half,
                    "a piece handed on as it came: its bounds are copies",
                );
            if whole {
                kept_whole += 1;
            }
        }
    }
    if kept_whole == 2 {
        parts.truncate(before);
        parts.push((lo, hi));
    }
}

/// True if a part of [lo, hi], a part of the halving of a span `depth` halvings down, of [`BOX_HALVINGS`] halvings of
/// the span comes within `tol` of `near` by its box.
fn meets_below(curve: &Curve, (lo, hi): (f64, f64), (near, tol): (&Reach, f64), depth: u32) -> bool {
    if depth == BOX_HALVINGS {
        return true;
    }
    let middle = lo + (hi - lo) / 2.0;
    [(lo, middle), (middle, hi)].into_iter().any(|half| {
        near.meets(&curve.part_box(half.0, half.1).expanded(tol)) && meets_below(curve, half, (near, tol), depth + 1)
    })
}

/// The halving of a span reaches its start values only if their number is a power of two.
const _: () = assert!(DISTANCE_SAMPLES.is_power_of_two());

/// Adds the window (lo, hi), which starts no earlier than the last of `windows` starts, joined with the last where
/// they meet.
fn join(windows: &mut Vec<(f64, f64)>, (lo, hi): (f64, f64)) {
    // The windows are parts of the halving of the spans, which meet at the same bound.
    match windows.last_mut() {
        Some(last)
            if compare_exact(
                lo,
                last.1,
                "the ends of windows, bounds of the halving of the spans that meet at the same value",
            ) != Ordering::Greater =>
        {
            last.1 = larger_exact(
                last.1,
                hi,
                "the ends of joined windows, the later of which ends the union; a tie changes nothing",
            );
        }
        _ => windows.push((lo, hi)),
    }
}

/// The values at which the window (lo, hi) is scanned, ascending: its ends and the start values of the sampled scan
/// in it (`samples`, ascending), each with whether it is a start value. An end within the parameter resolution of a
/// start value gives way to it, so that no bracket between two values is narrower than the resolution.
///
/// # Cost
/// Two binary searches in `samples` and one allocation.
fn window_values((lo, hi): (f64, f64), samples: &[f64]) -> Vec<(f64, bool)> {
    // Within the parameter resolution of an end a start value takes its place, as its end.
    let first = samples.partition_point(|&t| compare_parameters(t, lo) == Comparison::Less);
    let inside = &samples[first..];
    let inside = &inside[..inside.partition_point(|&t| compare_parameters(t, hi) != Comparison::Greater)];
    let mut values = Vec::with_capacity(inside.len() + 2);
    if inside.first().is_none_or(|&t| !same_parameter(t, lo)) {
        values.push((lo, false));
    }
    values.extend(inside.iter().map(|&t| (t, true)));
    if values.last().is_some_and(|&(t, _)| !same_parameter(t, hi)) {
        values.push((hi, false));
    }
    values
}

/// The order of two candidates of one point of an intersection by the distances `x` and `y` of the curves at them,
/// the closest first: a point lies where the curves come closest, at the minimum of their distance, as the closed forms
/// place it, not where another candidate within the tolerance of it (an end of a range, a start value) still meets the
/// other curve.
fn closer(x: f64, y: f64) -> Ordering {
    compare_exact(
        x,
        y,
        "distances of the curves at candidates of one point, sorted exactly (a tolerance would not be transitive): \
         the closest is the point",
    )
}

/// Whether two curves that lie `distance` apart at one place come as close there as at another one where they lie
/// `least` apart, as far as distances are known: each comes from a projection to its target ([`PROJECTION_TARGET`]).
fn is_as_close(distance: f64, least: f64) -> bool {
    match compare_with_tolerance(distance, least, PROJECTION_TARGET) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// True if the candidate `i` of `candidates` (sorted by t, then s) is the same as an earlier one: both parameters
/// within the parameter resolution of it ([`same_parameter`]). The earlier ones with the same t lie right before it,
/// as the candidates are sorted by t, so the search stops at the first earlier t that is not the same.
///
/// # Preconditions
/// `i` < `candidates.len()`; `candidates` sorted by t.
///
/// # Cost
/// O(number of earlier candidates with the same t), no allocation.
fn repeats_earlier(candidates: &[(f64, f64)], i: usize) -> bool {
    let (t, s) = candidates[i];
    candidates[..i]
        .iter()
        .rev()
        .take_while(|&&(u, _)| same_parameter(u, t))
        .any(|&(_, r)| same_parameter(r, s))
}

/// The candidates and the runs of [`scan`] among `values`, ascending parameters of the scanned curve `a`, each with
/// whether it is a start value of the sampled scan, `separation` that of `a` from the other curve at t and `evaluate`
/// the same where the values are known already (for the values themselves; the root searches between them use
/// `separation`): every value where the curves meet within the target of the searches ([`PROJECTION_TARGET`]), every
/// value that is a nearest approach of the distance by its slope ([`nearest_approaches`] with
/// [`Separation::slope_side`]: flat over the shorter of its gaps, between a falling and a rising slope), and every
/// minimum of the distance between neighbouring values whose slopes lie beyond their tolerance (from falling to rising,
/// refined by the safeguarded root search), is a candidate (t, s), and so is every place between neighbouring values,
/// or between them and the minimum found there, where the curves pass each other from one side to the other
/// ([`Passings::between`]: e.g. beside the largest distance between two crossings, where the distance falls to it over
/// the first crossing, or runs flat at it, and the slopes tell nothing of the crossing); every stretch of neighbouring
/// values within the tolerance that holds at least two start values is a run (lo, hi), its ends refined to where the
/// distance reaches the tolerance, or the first or the last value where the stretch begins or ends with it. A run
/// reaches the end of a group only at the end of the range of `a`, where it ends there. Every stretch between two
/// neighbouring places at which the separation is known in the end, the values, the minima and the passings, is a gap,
/// told ascending.
///
/// Where the curves run on each other over a stretch, D′ vanishes there up to its rounding, and the root search of a
/// minimum returns some change of sign of that rounding within the stretch, not its start. The ends of a stretch
/// therefore come only from the refinement of the distance against the tolerance, as the ends of its run; the caller
/// drops the candidates inside a run.
///
/// # Errors
/// [`IntersectionError::NotConverged`] if a root search fails (only for values that are not numbers).
///
/// # Cost
/// A separation per value not known yet, a root search per minimum, per passing and per refined end of a run; four
/// allocations (the separations, the sides, the parameters and the approaches) and one more per pair of values between
/// which a place is found.
fn scan_values(
    a: &Curve,
    (evaluate, separation): (&impl Fn(f64) -> Separation, &impl Fn(f64) -> Separation),
    values: &[(f64, bool)],
    tol: f64,
    (candidate, run, gap): (
        &mut impl FnMut(f64, f64),
        &mut impl FnMut(f64, f64),
        &mut impl FnMut(Gap),
    ),
) -> Result<(), IntersectionError> {
    let seps: Vec<Separation> = values.iter().map(|&(t, _)| evaluate(t)).collect();
    let n = values.len();
    let at = |i: usize| values[i].0;
    let slope = |x: f64| {
        let s = separation(x);
        (s.slope, s.curvature)
    };
    // The distance against the target: within it the curves meet at the value, which is a candidate of its own.
    let sides: Vec<Comparison> = seps.iter().map(|s| classify(s.distance, PROJECTION_TARGET)).collect();
    let approaches = nearest_approaches(
        &values.iter().map(|&(t, _)| t).collect::<Vec<f64>>(),
        &sides,
        |i, lever| seps[i].slope_side(lever),
    );
    // A distance, not negative, against the tolerance: within it the curves meet there.
    let meets = |i: usize| classify(seps[i].distance, tol) == Comparison::Within;
    let passings = Passings { a, separation, tol };
    for i in 0..n {
        match sides[i] {
            Comparison::Less | Comparison::Within => candidate(at(i), seps[i].s),
            Comparison::Greater => {
                if approaches[i] {
                    candidate(at(i), seps[i].s);
                }
            }
        }
        if i + 1 < n {
            let lever = at(i + 1) - at(i);
            let falls_and_rises = match (seps[i].slope_side(lever), seps[i + 1].slope_side(lever)) {
                (Comparison::Less, Comparison::Greater) => true,
                // A slope within its tolerance: the extremum of the gap lies at that value, a candidate there.
                (Comparison::Within, _) | (_, Comparison::Within) => false,
                (Comparison::Less, Comparison::Less)
                | (Comparison::Greater, Comparison::Less | Comparison::Greater) => false,
            };
            let (lo, hi): (Seen, Seen) = ((at(i), seps[i]), (at(i + 1), seps[i + 1]));
            let mut found: Vec<Seen> = Vec::new();
            let is_told = if falls_and_rises {
                let t = Roots::find_in(slope, at(i), at(i + 1), 0.0)
                    .map_err(|_| IntersectionError::NotConverged(a.eval(at(i))))?;
                let least = (t, separation(t));
                found.push(least);
                let before = passings.between(lo, least, &mut found)?;
                passings.between(least, hi, &mut found)? && before
            } else {
                passings.between(lo, hi, &mut found)?
            };
            for &(t, there) in &found {
                candidate(t, there.s);
            }
            let mut last = lo;
            for next in ascending(found).into_iter().chain([hi]) {
                gap(Gap::between(&last, &next, is_told));
                last = next;
            }
        }
    }
    let reach = |x: f64| {
        let s = separation(x);
        (s.distance - tol, s.distance_slope())
    };
    let refine = |lo: f64, hi: f64| {
        Roots::find_in(reach, lo, hi, PROJECTION_TARGET).map_err(|_| IntersectionError::NotConverged(a.eval(lo)))
    };
    let mut i = 0;
    while i < n {
        if !meets(i) {
            i += 1;
            continue;
        }
        let mut j = i;
        while j + 1 < n && meets(j + 1) {
            j += 1;
        }
        if values[i..=j].iter().filter(|(_, sampled)| *sampled).count() >= 2 {
            let lo = if i == 0 { at(0) } else { refine(at(i - 1), at(i))? };
            let hi = if j == n - 1 {
                at(n - 1)
            } else {
                refine(at(j), at(j + 1))?
            };
            run(lo, hi);
        }
        i = j + 1;
    }
    Ok(())
}

/// Where a curve over its range lies near another, for telling which spans of the other come near it: a line as its
/// segment, whose box would hold a whole face for a slanted one (a ray of a classification across a face), any other
/// curve as the boxes of its spans that meet the box of the other, widened by the tolerance.
///
/// Invariant: the boxes of `Boxes` hold the curve wherever it comes within the tolerance of the other. Established by
/// [`Reach::near`].
enum Reach {
    Segment(Vec3, Vec3),
    Boxes(Vec<Box3>),
}

impl Reach {
    /// Where the curve of `spans` over its range lies near the curve of `other` within `tol`.
    ///
    /// # Cost
    /// For a curve that is no line a test of the box of every span against the box of `other` and one allocation.
    fn near(spans: &SpanBoxes, other: &SpanBoxes, tol: f64) -> Reach {
        match spans.curve() {
            Curve::Line(line) => {
                let (t0, t1) = spans.range();
                Reach::Segment(line.eval(t0), line.eval(t1))
            }
            _ => {
                let around = other.whole().expanded(tol);
                Reach::Boxes(
                    spans
                        .boxes()
                        .iter()
                        .filter(|b| b.intersects(&around))
                        .copied()
                        .collect(),
                )
            }
        }
    }

    /// Where the curve of `spans` lies near another, known from the windows of its scan against it (`windows`,
    /// ascending, see [`scan`]), which hold every point of the curve within the tolerance of the other: a line as the
    /// segment from the start of the first window to the end of the last, any other curve as the boxes of the spans
    /// that meet a window. Nowhere where there is no window.
    ///
    /// # Cost
    /// For a curve that is no line a test of every span against the windows, which ascend as the spans do, and one
    /// allocation.
    fn within(spans: &SpanBoxes, windows: &[(f64, f64)]) -> Reach {
        let (Some(first), Some(last)) = (windows.first(), windows.last()) else {
            return Reach::Boxes(Vec::new());
        };
        if let Curve::Line(line) = spans.curve() {
            return Reach::Segment(line.eval(first.0), line.eval(last.1));
        }
        let mut boxes = Vec::new();
        let mut next = 0;
        for (w, b) in spans.bounds().windows(2).zip(spans.boxes()) {
            while next < windows.len() && before_span(windows[next].1, w[0]) {
                next += 1;
            }
            if next < windows.len() && !before_span(w[1], windows[next].0) {
                boxes.push(*b);
            }
        }
        Reach::Boxes(boxes)
    }

    /// True if `part`, the box of a part of a curve, is more than [`BOX_REFINEMENT_RATIO`] times as large (by its
    /// diagonal) as every box of it that `part` widened by `tol` meets, so that the boxes of the halves of the part may
    /// tell it apart where its own box does not; always against a segment, which has no width.
    ///
    /// # Cost
    /// A test against every box.
    fn is_finer_than(&self, part: &Box3, tol: f64) -> bool {
        match self {
            Reach::Segment(..) => true,
            Reach::Boxes(boxes) => {
                let widened = part.expanded(tol);
                let size = part.diagonal();
                boxes.iter().filter(|r| widened.intersects(r)).all(|r| {
                    compare_exact(
                        size,
                        BOX_REFINEMENT_RATIO * r.diagonal(),
                        "the size of a box against a multiple of another, a bound of the refinement, right either way",
                    ) == Ordering::Greater
                })
            }
        }
    }

    /// True if `b` meets it.
    ///
    /// # Cost
    /// A test against the segment or against every box.
    fn meets(&self, b: &Box3) -> bool {
        match self {
            Reach::Segment(p, q) => b.intersects_segment(*p, *q),
            Reach::Boxes(boxes) => boxes.iter().any(|r| b.intersects(r)),
        }
    }
}

/// True if the end `end` of an interval lies before the start `start` of another, both parameters of the same curve
/// from its spans and the halving of them (the windows of a scan, the bounds of the spans): an interval that ends where
/// the other starts meets it. Compared exactly: the ends of the windows are bounds of that halving, the same values as
/// the bounds of the spans where they meet them.
///
/// # Cost
/// O(1).
fn before_span(end: f64, start: f64) -> bool {
    compare_exact(
        end,
        start,
        "the ends of windows and spans from the halving of the same spans, which meet at the same value",
    ) == Ordering::Less
}

/// The groups of the spans of `spans` in a row whose boxes, widened by `tol`, meet `near`, and that meet one of the
/// intervals `within` (ascending) where given, each as the bounds of its spans.
///
/// # Cost
/// A test of the box of every span against `near` and against the intervals, which ascend as the spans do; an
/// allocation per group.
fn near_groups(spans: &SpanBoxes, near: &Reach, tol: f64, within: Option<&[(f64, f64)]>) -> Vec<Vec<f64>> {
    let mut groups = Vec::new();
    let mut group: Vec<f64> = Vec::new();
    let mut next = 0;
    for (w, b) in spans.bounds().windows(2).zip(spans.boxes()) {
        let inside = within.is_none_or(|within| {
            while next < within.len() && before_span(within[next].1, w[0]) {
                next += 1;
            }
            next < within.len() && !before_span(w[1], within[next].0)
        });
        if inside && near.meets(&b.expanded(tol)) {
            if group.is_empty() {
                group.push(w[0]);
            }
            group.push(w[1]);
        } else if !group.is_empty() {
            groups.push(std::mem::take(&mut group));
        }
    }
    if !group.is_empty() {
        groups.push(group);
    }
    groups
}

/// A curve with a signed distance in closed form in a plane it lies in, against which another curve of the plane is
/// scanned by that distance ([`signed_scan`]): a line, or a circle.
#[derive(Clone, Copy)]
enum Signed<'c> {
    /// g = m · (B − o), m the unit normal of the line in the plane (normal × direction), o its origin.
    Line(&'c Line),
    /// g = ρ − r, ρ the distance of B from the centre in the plane, r the radius: positive outside.
    Circle(&'c Circle),
}

impl Signed<'_> {
    /// g, g′ and g″ along the other curve, from its point and its first two derivatives `d` at a parameter, in the plane
    /// with the unit normal `normal`. For a circle the components along the normal are left out, so that ρ is the
    /// distance within the plane; at the centre itself, where the distance has no derivative, g′ and g″ are 0.
    ///
    /// # Cost
    /// O(1), one square root for a circle.
    fn signed(&self, d: &CurveDerivatives, normal: Vec3) -> [f64; 3] {
        match *self {
            Signed::Line(line) => {
                let across = normal.cross(line.direction());
                [
                    across.dot(d.at(0) - line.origin()),
                    across.dot(d.at(1)),
                    across.dot(d.at(2)),
                ]
            }
            Signed::Circle(circle) => {
                let flat = |v: Vec3| v - normal * v.dot(normal);
                let (q, q1, q2) = (flat(d.at(0) - circle.frame().origin()), flat(d.at(1)), flat(d.at(2)));
                let rho = q.length();
                if compare_exact(rho, 0.0, "a distance from the centre, zero only there exactly") != Ordering::Greater {
                    return [-circle.radius(), 0.0, 0.0];
                }
                let slope = q.dot(q1) / rho;
                [
                    rho - circle.radius(),
                    slope,
                    (q1.dot(q1) + q.dot(q2)) / rho - slope * slope / rho,
                ]
            }
        }
    }

    /// The foot of `p` on the curve over [t0, t1]: the parameter of its nearest point on the whole line or circle,
    /// clamped into the range, whose nearest point beyond it is the nearer end (on a circle across its period).
    ///
    /// # Cost
    /// O(1), an arc tangent for a circle.
    fn foot(&self, p: Vec3, (t0, t1): (f64, f64)) -> f64 {
        match *self {
            Signed::Line(line) => clamp_exact(
                (p - line.origin()).dot(line.direction()),
                t0,
                t1,
                "the foot on the whole line clamped into its range, whose nearest point beyond it is the end",
            ),
            Signed::Circle(circle) => {
                let local = circle.frame().local(p);
                clamp_periodic(atan2(local.y, local.x), t0, t1, Some(TAU))
            }
        }
    }
}

/// The candidates of the line or circle `signed` over [t0, t1], with `near` where it lies ([`Reach::near`]), against
/// the curve of `b` over its range in a common plane with the unit normal `normal` (see the module): with g(s) the
/// signed distance of `b` from it ([`Signed::signed`]), |g| is the distance of B(s) from the whole line or circle, and
/// the windows where it may come within the tolerance ([`windows`] with |g|) are scanned at their ends and at the start
/// values of the sampled scan in them ([`line_values`]): every extremum of g within the tolerance between neighbouring
/// values, every root of g between them, every value where g or g′ vanishes, and the ends of `b`, each with its foot
/// on the line or circle ([`Signed::foot`]). Only the groups of spans of `b` near it are scanned, as in [`scan`]; `way`
/// is [`Scan::Covered`] but in the tests.
///
/// Every root of g, and every extremum within the tolerance, lies where |g| ≤ tol, so in a window: the windows lose
/// none of them, for the reasons [`scan`] gives for the distance of two curves (|g| is 1-Lipschitz in B(s) as well).
///
/// The ends of a line or an arc need no candidates of their own: where `b` comes within the tolerance of an end, it
/// crosses or touches the line or circle there (a root or an extremum of g), or ends there. A candidate whose foot lies
/// at an end without `b` meeting the arc there is dropped by the general way, which keeps only the candidates within
/// the tolerance.
///
/// # Errors
/// [`IntersectionError::NotConverged`] if a root search fails (only for values that are not numbers).
///
/// # Cost
/// Per group the evaluations of [`windows`] and those of [`line_values`] in the windows, each an evaluation of `b`
/// with two derivatives.
fn signed_scan(
    (from, (t0, t1), near): (Signed<'_>, (f64, f64), &Reach),
    normal: Vec3,
    b: &SpanBoxes,
    (tol, way): (f64, Scan),
    mut candidate: impl FnMut(f64, f64),
) -> Result<Vec<(f64, f64)>, IntersectionError> {
    let (curve, (s0, s1)) = (b.curve(), b.range());
    let foot = |s: f64| from.foot(curve.eval(s), (t0, t1));
    // g, g′ and g″ at s.
    let signed = |s: f64| from.signed(&curve.derivatives(s, 2), normal);
    let groups = near_groups(b, near, tol, None);
    for s in group_ends(&groups, s0, s1) {
        candidate(foot(s), s);
    }
    let mut scanned = Vec::new();
    for group in groups {
        let mut known = Known::default();
        let windows = match way {
            Scan::Covered => windows(curve, (&group, group_boxes(b, &group)), (near, tol), |s| {
                let g = signed(s);
                known.keep(s, g);
                g[0].abs() - tol
            }),
            #[cfg(test)]
            Scan::Sampled => vec![(group[0], group[group.len() - 1])],
        };
        let known = known.sorted();
        let samples = known.snapped(distance_samples(&group));
        let evaluate = |s: f64| known.get(s).unwrap_or_else(|| signed(s));
        for &w in &windows {
            let values: Vec<f64> = window_values(w, &samples).into_iter().map(|(s, _)| s).collect();
            line_values(curve, &values, (&evaluate, &signed, &foot), tol, &mut candidate)?;
        }
        scanned.extend(windows);
    }
    Ok(scanned)
}

/// The candidates of [`signed_scan`] among `values`, ascending parameters of the curve `b`, with `signed` g, g′ and g″ at
/// s, `evaluate` the same where they are known already (for the values themselves), and `foot` the foot of B(s) on the
/// line: every extremum of g within the tolerance between neighbouring values where g′ changes its side beyond its
/// tolerance, every root of g where it changes its side over a monotone piece between neighbouring values (the interval
/// between two, split at such an extremum), every value where g lies on the line within the target of the searches, and
/// every value within the tolerance that is a nearest approach of g to the line by its slope ([`nearest_approaches`]:
/// |g′| · gap ≤ the target over the shorter of its gaps, between a slope towards the line and one away from it). Each
/// decision is three-valued by the rule of [`Lipschitz::isolate`]: a value within its target has no side. Split at the
/// extremum, a root on a value does not hide a second root in the interval beside it, as where a line runs through the
/// vertex of a sinusoid and crosses it again.
///
/// The target is that of the projections ([`PROJECTION_TARGET`]), or `tol` where that is finer: a value farther than
/// `tol` from the line is no meeting, and taken for the root beside it, it would lose that one. g is known to the
/// rounding of its numbers, so that a finer target holds.
///
/// # Errors
/// [`IntersectionError::NotConverged`] if a root search fails (only for values that are not numbers).
///
/// # Cost
/// An evaluation of g per value that is not known yet, a root search per extremum and per root; three allocations (the
/// values of g, their sides and the approaches).
fn line_values(
    b: &Curve,
    values: &[f64],
    (evaluate, signed, foot): (
        &impl Fn(f64) -> [f64; 3],
        &impl Fn(f64) -> [f64; 3],
        &impl Fn(f64) -> f64,
    ),
    tol: f64,
    candidate: &mut impl FnMut(f64, f64),
) -> Result<(), IntersectionError> {
    let failed = |s: f64| IntersectionError::NotConverged(b.eval(s));
    let gs: Vec<[f64; 3]> = values.iter().map(|&s| evaluate(s)).collect();
    // Where g lies within the tolerance of the line (a signed distance), an extremum of it is a candidate.
    let near = |g: f64| classify(g, tol) == Comparison::Within;
    let target = smaller_exact(
        PROJECTION_TARGET,
        tol,
        "two targets as given, the finer of which serves both; a tie changes nothing",
    );
    // g on the line within the target, and g′ by the change it makes over a gap: within the target, g runs flat across
    // it (see [`Separation::slope_side`]).
    let side = |g: f64| classify(g, target);
    let slope_side = |slope: f64, lever: f64| classify(slope * lever, target);
    let n = values.len();
    let gap = |i: usize, j: usize| values[j] - values[i];
    let sides: Vec<Comparison> = gs.iter().map(|g| side(g[0])).collect();
    let approaches = nearest_approaches(values, &sides, |i, lever| slope_side(gs[i][1], lever));
    for i in 0..n {
        let [g, slope, _] = gs[i];
        let takes = match sides[i] {
            Comparison::Within => true,
            Comparison::Less | Comparison::Greater => approaches[i] && near(g),
        };
        if takes {
            candidate(foot(values[i]), values[i]);
        }
        let Some(&[h, next_slope, _]) = gs.get(i + 1) else {
            continue;
        };
        // The interval as monotone pieces: split at the extremum of g where g′ changes its side beyond its tolerance.
        let mut pieces = [(values[i], g), (values[i + 1], h), (values[i + 1], h)];
        let lever = gap(i, i + 1);
        // Where a slope lies within its tolerance, the extremum lies at that value, a candidate there.
        if slope_side(slope, lever).is_opposite(slope_side(next_slope, lever)) {
            let m = Roots::find_in(
                |x| {
                    let [_, d, dd] = signed(x);
                    (d, dd)
                },
                values[i],
                values[i + 1],
                0.0,
            )
            .map_err(|_| failed(values[i]))?;
            let at = signed(m)[0];
            if near(at) {
                candidate(foot(m), m);
            }
            pieces[1] = (m, at);
        }
        for w in pieces.windows(2) {
            let ((x, gx), (y, gy)) = (w[0], w[1]);
            // The third piece is empty where there is no extremum: its ends are the same value.
            let ascending =
                compare_exact(x, y, "the ends of the pieces of an interval, ordered by the split") == Ordering::Less;
            // A root between ends on opposite sides of the line; an end on it is a candidate already.
            if ascending && side(gx).is_opposite(side(gy)) {
                let s = Roots::find_in(
                    |x| {
                        let [v, d, _] = signed(x);
                        (v, d)
                    },
                    x,
                    y,
                    0.0,
                )
                .map_err(|_| failed(x))?;
                candidate(foot(s), s);
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;
    use std::sync::Arc;

    use pm_geometry::{
        Cylinder, Ellipse, KnotVector, Line2, Nurbs, NurbsCurve, NurbsCurve2, ParameterAxis, Sphere, Surface,
        SurfaceEval,
    };
    use pm_numerics::{LINEAR_RESOLUTION, acos, cos, sin, sin_cos};
    use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};

    use super::*;
    use crate::surface_test_support::{frame as support_frame, region, rim_blend};
    use crate::surface_traced::traced;
    use crate::{GeometricAlgorithmsCurve, Hints};

    const TOL: f64 = LINEAR_RESOLUTION;

    fn frame() -> Frame {
        Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel")
    }

    /// A point of the plane of `frame()` at (a, b).
    fn at(a: f64, b: f64) -> Vec3 {
        frame().global(Vec3::new(a, b, 0.0))
    }

    /// A unit direction in the plane of `frame()`.
    fn dir(a: f64, b: f64) -> Vec3 {
        (frame().x() * a + frame().y() * b).normalized().expect("not zero")
    }

    fn line(origin: Vec3, direction: Vec3) -> Curve {
        Curve::Line(Line::new(origin, direction))
    }

    fn circle(a: f64, b: f64, radius: f64) -> Curve {
        let f = frame();
        Curve::Circle(Circle::new(Frame::from_axes(at(a, b), f.x(), f.y(), f.z()), radius))
    }

    fn ellipse(a: f64, b: f64, major: f64, minor: f64) -> Curve {
        let f = frame();
        Curve::Ellipse(Ellipse::new(
            Frame::from_axes(at(a, b), f.x(), f.y(), f.z()),
            major,
            minor,
        ))
    }

    fn intersect(a: &Curve, b: &Curve, (t0, t1): (f64, f64), (s0, s1): (f64, f64)) -> CurveIntersection {
        intersect_curve(a, b, t0, t1, s0, s1, TOL).expect("converges")
    }

    fn general(a: &Curve, b: &Curve, (t0, t1): (f64, f64), (s0, s1): (f64, f64)) -> CurveIntersection {
        general_with(a, b, (t0, t1), (s0, s1), None)
    }

    /// The general way, the curves in a common plane with the unit normal `plane` if given.
    fn general_with(
        a: &Curve,
        b: &Curve,
        (t0, t1): (f64, f64),
        (s0, s1): (f64, f64),
        plane: Option<Vec3>,
    ) -> CurveIntersection {
        Pair {
            a,
            b,
            t0,
            t1,
            s0,
            s1,
            tol: TOL,
            plane,
            beyond: [&nothing_beyond; 2],
            zones: &[],
        }
        .general()
        .expect("converges")
    }

    /// The general way in the plane of `frame()` (a line by the signed distance) and in space agree; returns the first.
    fn agree_in_plane(a: &Curve, b: &Curve, ta: (f64, f64), sb: (f64, f64)) -> CurveIntersection {
        let in_plane = general_with(a, b, ta, sb, Some(frame().z()));
        same_within_tolerance(a, &general(a, b, ta, sb), &in_plane);
        in_plane
    }

    /// The closed form and the general way agree: the same points within the tolerance with the same contact, and
    /// the same overlaps within the tolerance. Both orders give the swapped result.
    fn agree(a: &Curve, b: &Curve, ta: (f64, f64), sb: (f64, f64)) -> CurveIntersection {
        let closed = intersect(a, b, ta, sb);
        let other = general(a, b, ta, sb);
        same_within_tolerance(a, &closed, &other);
        let reverse = intersect(b, a, sb, ta);
        if std::mem::discriminant(a) == std::mem::discriminant(b) {
            same_within_tolerance(b, &reverse, &closed.swapped());
        } else {
            assert_eq!(reverse, closed.swapped());
        }
        closed
    }

    /// The same points and overlaps within the tolerance, on the first curve `a` of both.
    fn same_within_tolerance(a: &Curve, x: &CurveIntersection, y: &CurveIntersection) {
        assert_eq!(x.points.len(), y.points.len(), "{x:?} against {y:?}");
        for (p, q) in x.points.iter().zip(&y.points) {
            assert!(
                p.position.dist(q.position) <= 2.0 * TOL && p.contact == q.contact,
                "{p:?} against {q:?}"
            );
        }
        assert_eq!(x.overlaps.len(), y.overlaps.len(), "{x:?} against {y:?}");
        for (o, g) in x.overlaps.iter().zip(&y.overlaps) {
            let ends = a.eval(o.t0).dist(a.eval(g.t0)).max(a.eval(o.t1).dist(a.eval(g.t1)));
            assert!(
                ends <= 2.0 * TOL && o.same_direction == g.same_direction,
                "{o:?} against {g:?}"
            );
        }
    }

    #[test]
    fn short_arcs_of_offset_circles_can_overlap_within_the_tolerance() {
        let a = circle(0.0, 0.0, 2.5);
        let b = circle(0.0, 0.0005, 2.5);
        let short = (-0.00008, 0.00008);
        let result = agree(&a, &b, short, (0.0, TAU));
        assert!(result.points.is_empty());
        assert_eq!(result.overlaps.len(), 1);
        assert_eq!((result.overlaps[0].t0, result.overlaps[0].t1), short);
        let partial = agree(&a, &b, (-0.00012, 0.00004), (-0.00024, -0.00008));
        assert!(partial.points.is_empty());
        assert_eq!(partial.overlaps.len(), 1);
        assert!(partial.overlaps[0].t0 > -0.00012);
        assert!(partial.overlaps[0].t1 < 0.00012);
    }

    #[test]
    fn an_overlap_bounded_by_one_end_of_each_long_arc_is_kept() {
        let a = Curve::Circle(Circle::new(
            Frame::from_axes(
                Vec3::new(7.758293353838892, -14.562241731127086, 0.0),
                Vec3::new(0.9994192698257811, 0.03407525643194308, 0.0),
                Vec3::new(-0.03407525643194308, 0.9994192698257811, 0.0),
                Vec3::Z,
            ),
            2.499999999999998,
        ));
        let b = Curve::Circle(Circle::new(
            Frame::from_axes(
                Vec3::new(7.758277403385726, -14.561773713062596, 0.0),
                Vec3::new(-0.09342892499470169, -0.9956259518385077, 0.0),
                Vec3::new(0.9956259518385077, -0.09342892499470169, 0.0),
                Vec3::Z,
            ),
            2.5000000000000013,
        ));
        let result = agree(&a, &b, (0.0, 3.635998623505826), (0.0, 1.6984151843862663));
        assert!(result.points.is_empty(), "{result:?}");
        assert_eq!(result.overlaps.len(), 1, "{result:?}");
    }

    /// The pair of an ellipse `a` that ends just past the place where a line `b` starting 4 · 10⁻⁷ before it crosses
    /// it at a right angle, with a tolerance of 3.115 · 10⁻⁴: the shape of a vertex where an edge on a cylinder (a line
    /// along it) leaves the end of the edge across it.
    fn crossing_at_the_end_of_the_range_of_an_ellipse() -> (Curve, Curve, f64, (f64, f64), (f64, f64)) {
        let (major, minor, tol) = (70.7, 50.0, 3.115e-4);
        let line = line(at(0.0, 0.0), dir(0.0, -1.0));
        let ellipse = ellipse(0.0, -4.0e-7 + minor, major, minor);
        let range = (-FRAC_PI_2 - 0.2, -FRAC_PI_2 + 2.0e-7);
        (ellipse, line, tol, range, (0.0, 100.0))
    }

    #[test]
    fn a_run_within_the_tolerance_of_a_point_of_the_other_curve_is_no_overlap() {
        let (ellipse, line, tol, (t0, t1), (s0, s1)) = crossing_at_the_end_of_the_range_of_an_ellipse();
        let pair = Pair {
            a: &ellipse,
            b: &line,
            t0,
            t1,
            s0,
            s1,
            tol,
            plane: None,
            beyond: [&nothing_beyond; 2],
            zones: &[],
        };
        // The run of the ellipse within the tolerance of the line: from where the ellipse is a tolerance short of the
        // line, along it, to the end of its range. Longer than the tolerance on the ellipse, but both ends lie at the
        // foot of the crossing on the line: a point of it.
        let (start, end) = (-FRAC_PI_2 - 4.4e-6, t1);
        assert!(
            is_longer_than(&ellipse, start, end, tol),
            "the run is longer than the tolerance"
        );
        assert_eq!(pair.overlap(start, end), None);
        // The crossing is what the intersection reports, in either order.
        for x in [
            intersect_curve(&ellipse, &line, t0, t1, s0, s1, tol).expect("converges"),
            intersect_curve(&line, &ellipse, s0, s1, t0, t1, tol).expect("converges"),
        ] {
            assert!(x.overlaps.is_empty() && x.points.len() == 1, "{x:?}");
            assert_eq!(x.points[0].contact, Contact::Transversal);
        }
    }

    #[test]
    fn parameter_lines_split_crossings_touches_and_overlaps_in_the_original_coordinate() {
        use crate::GeometricAlgorithmsPCurve;
        use pm_geometry::{Singularity, SingularityKind};
        use pm_numerics::{Vec2, same_parameter};
        let guide = |heights: [f64; 4]| {
            // The first coordinate is t. The height has zero first
            // and second derivatives at the joins.
            let spans = [0, 1, 2].map(|i| {
                let t = i as f64;
                let controls = [0, 1, 2, 3, 4, 5].map(|j| Vec2::new(t + j as f64 / 5.0, heights[i + j / 3]));
                pm_geometry::Segment::polynomial(t, t + 1.0, &controls)
            });
            PCurve::Nurbs2(Arc::new(NurbsCurve2::from_joined_pieces(&spans, 3).unwrap()))
        };
        let joint = |axis, at| Singularity::new(axis, at, SingularityKind::Joint(3));
        for (heights, expected) in [
            ([-1.0, 1.0, 1.0, 1.0], vec![0.5]),
            ([1.0, 0.0, 1.0, 1.0], vec![1.0]),
            ([1.0, 0.0, 0.0, 1.0], vec![1.0, 2.0]),
            ([0.0; 4], vec![]),
        ] {
            let path = guide(heights);
            let cuts = |shift, lines: &[Singularity]| path.parameter_crossings((0.0, 3.0), shift, lines).unwrap();
            assert!(cuts(Vec2::ZERO, &[]).is_empty());
            for offset in [0.0, 2.0] {
                let got = cuts(Vec2::Y * offset, &[joint(ParameterAxis::U, offset)]);
                assert_eq!(got.len(), expected.len(), "{got:?} for {heights:?}");
                assert!(got.iter().zip(&expected).all(|(&a, &b)| same_parameter(a, b)));
            }
            let ends = [0.0, 3.0].map(|u| joint(ParameterAxis::V, u));
            assert!(cuts(Vec2::ZERO, &ends).is_empty());
        }
    }

    #[test]
    fn two_lines_cross_once() {
        let a = line(at(0.0, 0.0), dir(1.0, 0.0));
        let b = line(at(2.0, -1.0), dir(0.0, 1.0));
        let x = agree(&a, &b, (-5.0, 5.0), (-5.0, 5.0));
        assert_eq!(x.points.len(), 1);
        let p = x.points[0];
        assert!((p.t - 2.0).abs() < 1e-12 && (p.s - 1.0).abs() < 1e-12);
        assert_eq!(p.contact, Contact::Transversal);
        assert!(intersect(&a, &b, (-5.0, 1.0), (-5.0, 5.0)).points.is_empty());
    }

    #[test]
    fn lines_meeting_at_the_end_of_a_range_are_found() {
        let a = line(at(0.0, 0.0), dir(1.0, 0.0));
        let b = line(at(2.0, 0.0), dir(0.0, 1.0));
        let x = intersect(&a, &b, (-5.0, 2.0 - 1e-7), (0.0, 5.0));
        assert_eq!(x.points.len(), 1);
        assert!((x.points[0].t - (2.0 - 1e-7)).abs() < 1e-12 && x.points[0].s.abs() < 1e-12);
    }

    #[test]
    fn skew_lines_meet_only_within_the_tolerance() {
        let a = line(at(0.0, 0.0), dir(1.0, 0.0));
        let up = frame().z();
        let near = line(at(2.0, -1.0) + up * (0.5 * TOL), dir(0.0, 1.0));
        let far = line(at(2.0, -1.0) + up * (2.0 * TOL), dir(0.0, 1.0));
        assert_eq!(agree(&a, &near, (-5.0, 5.0), (-5.0, 5.0)).points.len(), 1);
        assert!(agree(&a, &far, (-5.0, 5.0), (-5.0, 5.0)).points.is_empty());
    }

    /// A line over a range no longer than the tolerance is parallel to every other by the rule of the tolerance model;
    /// perpendicular to the other, it has one foot on it for all of its points. Where that foot lies in the range of
    /// the other, at its end too, they meet; where it lies beyond, they do not.
    #[test]
    fn a_short_perpendicular_line_meets_another_where_its_foot_lies_in_the_range() {
        // Along the axes, so that the product of the directions is exactly zero.
        let a = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let b = Curve::Line(Line::new(Vec3::new(2.0, 0.0, 0.0), Vec3::Y));
        for (s0, s1) in [(0.0, 0.5 * TOL), (-0.5 * TOL, 0.0), (-0.25 * TOL, 0.25 * TOL)] {
            // The foot inside the range of the other, and at either end of it.
            for range in [(-5.0, 5.0), (2.0, 5.0), (-5.0, 2.0)] {
                let x = intersect(&b, &a, (s0, s1), range);
                assert_eq!(x.points.len(), 1, "[{s0}, {s1}] against {range:?}");
                assert!((x.points[0].s - 2.0).abs() <= TOL, "{:?}", x.points[0]);
            }
        }
        assert!(intersect(&b, &a, (0.0, 0.5 * TOL), (-5.0, 1.0)).points.is_empty());
    }

    #[test]
    fn parallel_lines_overlap_or_meet_end_to_end() {
        let a = line(at(0.0, 0.0), dir(1.0, 0.0));
        let same = line(at(3.0, 0.5 * TOL), dir(1.0, 0.0));
        let x = agree(&a, &same, (0.0, 5.0), (-1.0, 4.0));
        assert_eq!(x.overlaps.len(), 1);
        let o = x.overlaps[0];
        assert!((o.t0 - 2.0).abs() < 1e-9 && (o.t1 - 5.0).abs() < 1e-9);
        assert!((o.s0 + 1.0).abs() < 1e-9 && (o.s1 - 2.0).abs() < 1e-9);
        assert!(o.same_direction);
        let opposite = line(at(3.0, 0.0), dir(-1.0, 0.0));
        let x = agree(&a, &opposite, (0.0, 5.0), (0.0, 2.0));
        assert_eq!(x.overlaps.len(), 1);
        assert!(!x.overlaps[0].same_direction);
        assert!((x.overlaps[0].s0 - 2.0).abs() < 1e-9);
        let chained = intersect(&a, &line(at(5.0, 0.0), dir(1.0, 0.0)), (0.0, 5.0), (0.0, 3.0));
        assert!(chained.overlaps.is_empty());
        assert_eq!(chained.points.len(), 1);
        assert_eq!(chained.points[0].contact, Contact::Tangential);
        assert!(
            intersect(&a, &line(at(0.0, 1.0), dir(1.0, 0.0)), (0.0, 5.0), (0.0, 5.0))
                .points
                .is_empty()
        );
    }

    #[test]
    fn lines_that_part_inside_both_ranges_touch_where_they_come_closest() {
        // Drifting together, parallel by the rule for directions: 1.2 tolerances apart at t = 0, one at t = 4/3, 0.45
        // at the end at t = 5.
        let a = line(at(0.0, 0.0), dir(1.0, 0.0));
        let drifting = line(at(0.0, 1.2 * TOL), dir(1.0, -0.15 * TOL));
        let x = intersect(&a, &drifting, (0.0, 5.0), (0.0, 5.0));
        assert!(x.overlaps.is_empty(), "{x:?}");
        assert_eq!(x.points.len(), 1, "{x:?}");
        assert_eq!(x.points[0].contact, Contact::Tangential);
        assert!(
            (x.points[0].t - 5.0).abs() < 1e-9,
            "the end where they come closest, {x:?}"
        );
        // Within the tolerance over the whole range they overlap, tilted or not.
        let lying = line(at(0.0, 0.9 * TOL), dir(1.0, -0.1 * TOL));
        assert_eq!(intersect(&a, &lying, (0.0, 5.0), (0.0, 5.0)).overlaps.len(), 1);
        // Where a range starts only after the lines come within the tolerance, the overlap ends where ranges end.
        let x = intersect(&a, &drifting, (0.0, 5.0), (2.0, 5.0));
        assert_eq!(x.overlaps.len(), 1, "{x:?}");
    }

    #[test]
    fn a_piece_shorter_than_the_tolerance_across_a_line_is_one_point_whichever_comes_first() {
        // Across each other: a piece of half a tolerance is parallel to everything over its range, and the other piece
        // is a little longer than the tolerance.
        let long = line(at(0.0, 0.0), dir(1.0, 0.0));
        let short = line(at(0.75 * TOL, 0.0), dir(0.0, 1.0));
        let (over_long, over_short) = ((0.0, 1.5 * TOL), (0.0, 0.5 * TOL));
        let first = intersect(&long, &short, over_long, over_short);
        let second = intersect(&short, &long, over_short, over_long);
        for x in [&first, &second] {
            assert!(x.overlaps.is_empty(), "{x:?}");
            assert_eq!(x.points.len(), 1, "{x:?}");
        }
    }

    #[test]
    fn a_line_crosses_touches_or_misses_a_circle() {
        let c = circle(1.0, 2.0, 2.0);
        let full = (0.0, TAU);
        let crossing = agree(&line(at(-5.0, 2.5), dir(1.0, 0.0)), &c, (0.0, 12.0), full);
        assert_eq!(crossing.points.len(), 2);
        assert!(crossing.points.iter().all(|p| p.contact == Contact::Transversal));
        let touching = agree(&line(at(-5.0, 4.0 + 0.5 * TOL), dir(1.0, 0.0)), &c, (0.0, 12.0), full);
        assert_eq!(touching.points.len(), 1);
        assert_eq!(touching.points[0].contact, Contact::Tangential);
        assert!((touching.points[0].s - FRAC_PI_2).abs() < 1e-6);
        let shallow = agree(&line(at(-5.0, 4.0 - 0.5 * TOL), dir(1.0, 0.0)), &c, (0.0, 12.0), full);
        assert_eq!(shallow.points.len(), 1);
        assert_eq!(shallow.points[0].contact, Contact::Tangential);
        assert!(
            agree(&line(at(-5.0, 4.1), dir(1.0, 0.0)), &c, (0.0, 12.0), full)
                .points
                .is_empty()
        );
        let oblique = agree(&line(at(-5.0, -3.0), dir(3.0, 2.0)), &c, (0.0, 12.0), (0.1, 4.0));
        assert_eq!(oblique.points.len(), 1);
    }

    /// A line and circles (in the plane of the first one and out of it) that cross a circle and end 1.5 tolerances past
    /// the crossing, still within the tolerance of it: the second crossing of the whole curves lies far beyond the
    /// range, and the end nearest to it is a place where the curves meet. The closed forms find one crossing, in both
    /// orders. Not [`agree`]: the general way joins the crossing with the end so close to it into one touch.
    #[test]
    fn a_crossing_far_beyond_the_ranges_is_not_counted_at_the_other_one() {
        const PAST: f64 = 1.5 * TOL;
        const RADIUS: f64 = 3.0;
        let c = circle(0.0, 0.0, 2.0);
        let once = |other: &Curve, range: (f64, f64), around: (f64, f64), crossing: Vec3| {
            for x in [intersect(other, &c, range, around), intersect(&c, other, around, range)] {
                assert_eq!(x.points.len(), 1, "{other:?}: {x:?}");
                assert!(x.overlaps.is_empty(), "{other:?}: {x:?}");
                assert_eq!(x.points[0].contact, Contact::Transversal);
                assert!(x.points[0].position.dist(crossing) < 1e-9, "{x:?}");
            }
        };
        for angle in [0.5, 1.0, 2.5, 4.0, 5.5] {
            let crossing = c.eval(angle);
            let around = (angle - 0.1, angle + 0.1);
            for turn in [0.5, 0.8, 1.1] {
                let (s, k) = sin_cos(angle + FRAC_PI_2 + turn);
                let (along, left) = (dir(k, s), dir(-s, k));
                let straight = line(crossing, along);
                once(&straight, (-0.1, PAST), around, crossing);
                once(&straight, (0.0, PAST), around, crossing);
                // In the plane it begins before the crossing: from there on it would lie on the circle within the
                // tolerance. Out of the plane, where its second pass is half a turn on, it begins at the crossing,
                // so that its end is the nearer one to that pass.
                for (tilt, start) in [(0.0, -0.1), (0.3, 0.0)] {
                    let (sin, cos) = sin_cos(tilt);
                    let tangent = along * cos + frame().z() * sin;
                    let bent = Curve::Circle(Circle::new(
                        Frame::from_axes(crossing + left * RADIUS, -left, tangent, tangent.cross(left)),
                        RADIUS,
                    ));
                    once(&bent, (start, PAST / RADIUS), around, crossing);
                }
            }
        }
    }

    #[test]
    fn a_circle_ending_tangentially_on_a_line_touches_it_however_dense_its_start_values() {
        // The arc of a circle of radius 2 up to its top, where the line y = 4 touches it, over a range so short that
        // several start values lie within the tolerance of the line: the curves part inside both ranges, a touch at the
        // end of the arc, as the closed form decides.
        let c = circle(1.0, 2.0, 2.0);
        let top = line(at(-5.0, 4.0), dir(1.0, 0.0));
        let arc = (FRAC_PI_2 - 0.005, FRAC_PI_2);
        let near = distance_samples(&c.spans(arc.0, arc.1))
            .into_iter()
            .filter(|&t| project(&top, c.eval(t), 0.0, 12.0).1 <= TOL)
            .count();
        assert!(near >= 2, "a run of {near} start values within the tolerance");
        let x = agree(&c, &top, arc, (0.0, 12.0));
        assert!(x.overlaps.is_empty(), "{x:?}");
        assert_eq!(x.points.len(), 1, "{x:?}");
        assert_eq!(x.points[0].contact, Contact::Tangential);
    }

    /// An ellipse that dips 0.15 across a line, over 7 of the 100 of the line: two crossings between which the
    /// distance reaches 0.15 and comes back. Wherever the start values of the line and of the ellipse lie, also on that
    /// largest distance and beside it, where the slopes tell of one crossing only, both are found, in both orders.
    #[test]
    fn a_shallow_dip_of_an_ellipse_across_a_line_crosses_it_twice_wherever_the_start_values_lie() {
        const RADII: [f64; 2] = [20.2, 9.15];
        const DEPTH: f64 = 0.15;
        const LENGTH: f64 = 100.0;
        const PLACES: i32 = 40;
        // Half the way between the crossings, from the equation of the ellipse at the height of the line.
        let height = RADII[1] - DEPTH;
        let half = RADII[0] * sqrt(1.0 - (height / RADII[1]) * (height / RADII[1]));
        for turn in [0.0, 1.4e-4] {
            let f = frame();
            let (s, c) = sin_cos(turn);
            let turned = Frame::from_axes(at(0.0, 0.0), f.x() * c + f.y() * s, f.y() * c - f.x() * s, f.z());
            let e = Curve::Ellipse(Ellipse::new(turned, RADII[0], RADII[1]));
            for place in 0..PLACES {
                let start = -20.0 - 10.0 * f64::from(place) / f64::from(PLACES);
                let l = line(at(start, -height), dir(1.0, 0.0));
                let x = intersect(&l, &e, (0.0, LENGTH), (0.0, TAU));
                let y = intersect(&e, &l, (0.0, TAU), (0.0, LENGTH));
                for found in [&x, &y.swapped()] {
                    assert_eq!(found.points.len(), 2, "from {start}, turned by {turn}: {found:?}");
                    for (p, expected) in found.points.iter().zip([-half, half]) {
                        assert_eq!(p.contact, Contact::Transversal);
                        // The turn moves the crossings by up to the turn times the axis over their slope.
                        let off = (p.t + start - expected).abs();
                        assert!(off < 0.05, "from {start}, turned by {turn}: {off} off at {p:?}");
                        assert!(l.eval(p.t).coincides(e.eval(p.s), TOL), "{p:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn an_overlap_of_the_general_way_ends_where_a_range_ends() {
        // The same ellipse over two ranges that overlap in [1, 2]: the run ends at the start of the range of one and at
        // the end of the other, an overlap.
        let e = ellipse(0.5, -1.0, 3.0, 1.5);
        let x = general(&e, &e, (0.0, 2.0), (1.0, 3.0));
        assert!(x.points.is_empty(), "{x:?}");
        assert_eq!(x.overlaps.len(), 1, "{x:?}");
        let o = x.overlaps[0];
        assert!((o.t0 - 1.0).abs() < 1e-4 && (o.t1 - 2.0).abs() < 1e-9, "{o:?}");
        assert!(o.same_direction);
    }

    #[test]
    fn a_line_through_the_plane_of_a_circle_crosses_on_it() {
        let c = circle(0.0, 0.0, 2.0);
        let slanted = (frame().z() + frame().y() * 0.3).normalized().expect("not zero");
        let through = line(at(2.0, 0.0) - slanted * 3.0, slanted);
        let x = agree(&through, &c, (0.0, 6.0), (-PI, PI));
        assert_eq!(x.points.len(), 1);
        assert_eq!(x.points[0].contact, Contact::Transversal);
        assert!(x.points[0].s.abs() < 1e-12);
        let beside = line(at(2.1, 0.0) - frame().z() * 3.0, frame().z());
        assert!(agree(&beside, &c, (0.0, 6.0), (-PI, PI)).points.is_empty());
    }

    #[test]
    fn coplanar_circles_cross_touch_or_overlap() {
        let a = circle(0.0, 0.0, 2.0);
        let full = (0.0, TAU);
        let crossing = agree(&a, &circle(3.0, 0.0, 2.0), full, full);
        assert_eq!(crossing.points.len(), 2);
        let outside = agree(&a, &circle(3.0, 0.0, 1.0), full, full);
        assert_eq!(outside.points.len(), 1);
        assert_eq!(outside.points[0].contact, Contact::Tangential);
        assert!(outside.points[0].position.dist(at(2.0, 0.0)) < 1e-9);
        let inside = agree(&a, &circle(0.5, 0.0, 1.5), full, full);
        assert_eq!(inside.points.len(), 1);
        assert_eq!(inside.points[0].contact, Contact::Tangential);
        let around = agree(&circle(0.5, 0.0, 1.5), &a, full, full);
        assert_eq!(around.points.len(), 1);
        assert!(agree(&a, &circle(5.0, 0.0, 1.0), full, full).points.is_empty());
        let same = agree(&a, &circle(0.0, 0.0, 2.0), (0.5, 3.0), (2.0, 5.0));
        assert_eq!(same.overlaps.len(), 1);
        assert!((same.overlaps[0].t0 - 2.0).abs() < 1e-9 && (same.overlaps[0].t1 - 3.0).abs() < 1e-9);
        assert!(same.overlaps[0].same_direction);
    }

    #[test]
    fn nearly_concentric_circles_touch_where_the_gap_between_them_is_within_the_tolerance() {
        let full = (0.0, TAU);
        let a = circle(0.0, 0.0, 10.0);
        // The gap at the angle φ is Δ + D · cos φ: least at π, and beyond the tolerance on the other side, so that the
        // whole circles do not lie on each other.
        for (distance, difference) in [(0.9, 0.9), (0.9, 1.5), (0.6, 1.0), (0.9, 0.5), (0.2, 1.1)] {
            let b = circle(distance * TOL, 0.0, 10.0 + difference * TOL);
            let x = agree_at_positions(&a, &b, full, full);
            assert!(x.overlaps.is_empty(), "{distance} {difference}: {x:?}");
            assert_eq!(x.points.len(), 1, "{distance} {difference}: {x:?}");
            assert_eq!(x.points[0].contact, Contact::Tangential);
            assert!(
                x.points[0].position.dist(at(-10.0, 0.0)) <= TOL,
                "{distance} {difference}: {x:?}"
            );
        }
        // A gap beyond the tolerance all around is none.
        let apart = agree(&a, &circle(0.9 * TOL, 0.0, 10.0 + 2.5 * TOL), full, full);
        assert!(apart.points.is_empty() && apart.overlaps.is_empty());
    }

    #[test]
    fn arcs_of_nearly_concentric_circles_overlap_where_the_gap_between_them_is_within_the_tolerance() {
        let a = circle(0.0, 0.0, 10.0);
        let b = circle(0.9 * TOL, 0.0, 10.0 + 1.5 * TOL);
        let x = agree(&a, &b, (PI - 0.5, PI + 0.5), (PI - 0.4, PI + 0.6));
        assert!(x.points.is_empty(), "{x:?}");
        assert_eq!(x.overlaps.len(), 1);
        assert!((x.overlaps[0].t0 - (PI - 0.4)).abs() < 1e-6 && (x.overlaps[0].t1 - (PI + 0.5)).abs() < 1e-6);
    }

    #[test]
    fn concentric_circles_running_oppositely_overlap_against_each_other() {
        let a = circle(0.0, 0.0, 2.0);
        let f = frame();
        let reversed = Curve::Circle(Circle::new(Frame::from_axes(at(0.0, 0.0), f.x(), -f.y(), -f.z()), 2.0));
        let x = intersect(&a, &reversed, (0.0, 1.0), (-2.0, 0.5));
        assert_eq!(x.overlaps.len(), 1);
        let o = x.overlaps[0];
        assert!(!o.same_direction);
        assert!(o.t0.abs() < 1e-9 && (o.t1 - 1.0).abs() < 1e-9);
        assert!(o.s0.abs() < 1e-9 && (o.s1 + 1.0).abs() < 1e-9);
        same_within_tolerance(
            &reversed,
            &intersect(&reversed, &a, (-2.0, 0.5), (0.0, 1.0)),
            &x.swapped(),
        );
    }

    /// The circle of radius 2 around the origin of `frame()` that starts at the angle `start` of `circle(0.0, 0.0, 2.0)`
    /// and runs at φ(s) = `start` + `sign` · s.
    fn turned_circle(start: f64, sign: f64) -> Curve {
        let f = frame();
        let x = f.x() * cos(start) + f.y() * sin(start);
        let y = (f.y() * cos(start) - f.x() * sin(start)) * sign;
        Curve::Circle(Circle::new(Frame::from_axes(at(0.0, 0.0), x, y, f.z() * sign), 2.0))
    }

    /// The range of the arc of `turned_circle(start, sign)` that covers the angles [lo, hi] of the first circle, `turns`
    /// whole turns along, with the ends computed so that they round.
    fn arc_over(start: f64, sign: f64, (lo, hi): (f64, f64), turns: i32) -> (f64, f64) {
        let turn = TAU * f64::from(turns);
        let (a, b) = (sign * (lo - start) + turn, sign * (hi - start) + turn);
        (a.min(b), a.max(b))
    }

    /// The closed form of two concentric circles in both orders, with the points and overlaps of the general way. Not
    /// [`agree`]: an end where two curves that lie on each other stop has no contact to measure, the probe runs along
    /// them without parting and the general way calls that crossing, so the contact is left out here.
    fn agree_at_positions(a: &Curve, b: &Curve, ta: (f64, f64), sb: (f64, f64)) -> CurveIntersection {
        let closed = intersect(a, b, ta, sb);
        let other = general(a, b, ta, sb);
        assert_eq!(closed.points.len(), other.points.len(), "{closed:?} against {other:?}");
        assert_eq!(
            closed.overlaps.len(),
            other.overlaps.len(),
            "{closed:?} against {other:?}"
        );
        for (p, q) in closed.points.iter().zip(&other.points) {
            assert!(p.position.dist(q.position) <= 2.0 * TOL, "{p:?} against {q:?}");
        }
        same_within_tolerance(b, &intersect(b, a, sb, ta), &closed.swapped());
        closed
    }

    #[test]
    fn arcs_of_concentric_circles_touch_at_an_end_whole_turns_away() {
        // The ends of the second arc are the ends of the first plus whole turns, by computation: they fall on either
        // side of each other by a rounding, and the touch holds on all of them.
        let a = circle(0.0, 0.0, 2.0);
        for i in 0..40 {
            let t0 = -9.0 + 0.47 * f64::from(i);
            let t1 = t0 + 0.7;
            for turns in -6..=6 {
                for (start, sign) in [(0.0, 1.0), (0.83, 1.0), (0.83, -1.0)] {
                    let b = turned_circle(start, sign);
                    for (angles, touch) in [((t0 - 0.3, t0), t0), ((t1, t1 + 2.1), t1)] {
                        let x = agree_at_positions(&a, &b, (t0, t1), arc_over(start, sign, angles, turns));
                        assert_eq!(x.points.len(), 1, "{t0} {turns} {start} {sign}: {x:?}");
                        assert!(x.overlaps.is_empty(), "{x:?}");
                        assert_eq!(x.points[0].contact, Contact::Tangential);
                        assert!(x.points[0].position.dist(a.eval(touch)) <= TOL, "{x:?}");
                    }
                }
            }
        }
    }

    #[test]
    fn arcs_that_divide_a_concentric_circle_touch_at_both_ends() {
        let a = circle(0.0, 0.0, 2.0);
        for i in 0..40 {
            let t0 = -9.0 + 0.47 * f64::from(i);
            let t1 = t0 + 2.3;
            for turns in -6..=6 {
                let b = turned_circle(0.83, -1.0);
                let x = agree_at_positions(&a, &b, (t0, t1), arc_over(0.83, -1.0, (t1, t0 + TAU), turns));
                assert_eq!(x.points.len(), 2, "{t0} {turns}: {x:?}");
                assert!(x.overlaps.is_empty(), "{x:?}");
            }
        }
    }

    #[test]
    fn a_gap_between_arcs_of_concentric_circles_is_a_touch_within_the_tolerance() {
        // On a circle of radius 2 a gap of an angle covers twice that length: as the general way, a touch over every
        // scale up to the tolerance, and nothing beyond it.
        let a = circle(0.0, 0.0, 2.0);
        let reach = TOL / 2.0;
        for gap in [1e-15, 1e-13, 1e-12, 1e-11, 1e-9, 1e-7, 0.9 * reach] {
            for shift in [gap, -gap] {
                let x = agree_at_positions(&a, &a, (1.0, 2.0), (2.0 + shift, 3.0));
                assert_eq!(x.points.len(), 1, "{shift}: {x:?}");
                assert_eq!(x.points[0].contact, Contact::Tangential);
                assert!(x.overlaps.is_empty(), "{x:?}");
            }
        }
        let apart = agree_at_positions(&a, &a, (1.0, 2.0), (2.0 + 1.5 * reach, 3.0));
        assert!(apart.points.is_empty(), "{apart:?}");
        let overlap = intersect(&a, &a, (1.0, 2.0), (2.0 - 1.5 * reach, 3.0));
        assert!(overlap.points.is_empty(), "{overlap:?}");
        assert_eq!(overlap.overlaps.len(), 1, "{overlap:?}");
    }

    #[test]
    fn circles_in_crossing_planes_meet_on_the_line_of_the_planes() {
        let a = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            1.0,
        ));
        let b = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("not parallel"),
            1.0,
        ));
        let x = agree(&a, &b, (-1.0, 4.0), (-1.0, 4.0));
        assert_eq!(x.points.len(), 2);
        assert!(x.points.iter().all(|p| p.contact == Contact::Transversal));
        let lifted = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 1.0, 1.0), Vec3::Y, Vec3::X).expect("not parallel"),
            1.0,
        ));
        // The lifted circle touches the plane of the first at (0, 1, 0), tangent to it there.
        let touch = agree(&a, &lifted, (0.0, TAU), (-PI, PI));
        assert_eq!(touch.points.len(), 1, "{touch:?}");
        assert_eq!(touch.points[0].contact, Contact::Tangential);
        // The plane of the second moved into the first by less than the tolerance: the first circle reaches through it
        // only that far, and its two crossings are one touch, on both sides of the plane.
        for depth in [0.5 * TOL, -0.5 * TOL] {
            let dipped = Curve::Circle(Circle::new(
                Frame::new(Vec3::new(0.0, 1.0 - depth, 1.0), Vec3::Y, Vec3::X).expect("not parallel"),
                1.0,
            ));
            let touch = intersect(&a, &dipped, (0.0, TAU), (-PI, PI));
            assert_eq!(touch.points.len(), 1, "{touch:?}");
            assert_eq!(touch.points[0].contact, Contact::Tangential);
        }
    }

    #[test]
    fn in_their_plane_a_line_meets_an_ellipse_as_in_space() {
        let e = ellipse(1.0, 2.0, 3.0, 1.0);
        let full = (0.0, TAU);
        let along = |y: f64| line(at(-50.0, y), dir(1.0, 0.0));
        let crossing = agree_in_plane(&along(2.5), &e, (0.0, 100.0), full);
        assert_eq!(crossing.points.len(), 2);
        assert!(crossing.points.iter().all(|p| p.contact == Contact::Transversal));
        let touching = agree_in_plane(&along(3.0 + 0.5 * TOL), &e, (0.0, 100.0), full);
        assert_eq!(touching.points.len(), 1);
        assert_eq!(touching.points[0].contact, Contact::Tangential);
        assert!(agree_in_plane(&along(3.1), &e, (0.0, 100.0), full).points.is_empty());
        // Ending inside the ellipse, the line crosses it once; through the ellipse's own end, it meets it there.
        assert_eq!(agree_in_plane(&along(2.5), &e, (0.0, 51.0), full).points.len(), 1);
        let oblique = line(at(-5.0, -3.0), dir(3.0, 2.0));
        assert_eq!(agree_in_plane(&oblique, &e, (0.0, 12.0), (0.1, 4.0)).points.len(), 1);
    }

    /// The cubic from `from` to `to` in the plane of `frame()` with the end derivatives `d0` and `d1` there (coordinates
    /// of the plane), over [0, 1].
    fn cubic(from: (f64, f64), to: (f64, f64), d0: (f64, f64), d1: (f64, f64)) -> Curve {
        let f = frame();
        let vector = |(a, b): (f64, f64)| f.x() * a + f.y() * b;
        let ends = pm_geometry::CubicEnds::Open([Some(vector(d0)), Some(vector(d1))]);
        let points = [at(from.0, from.1), at(to.0, to.1)];
        Curve::Nurbs(Arc::new(
            pm_geometry::NurbsCurve::interpolating(&[0.0, 1.0], &points, ends).expect("regular"),
        ))
    }

    #[test]
    fn in_their_plane_a_circle_meets_a_spline_as_in_space() {
        let c = circle(1.0, 2.0, 3.0);
        let full = (0.0, TAU);
        // Across the circle: two crossings; above it: none; through its top within the tolerance: one touch.
        let across = cubic((-5.0, 1.0), (7.0, 3.0), (10.0, 4.0), (10.0, -4.0));
        assert_eq!(agree_in_plane(&c, &across, full, (0.0, 1.0)).points.len(), 2);
        let above = cubic((-5.0, 6.0), (7.0, 6.0), (12.0, 0.0), (12.0, 0.0));
        assert!(agree_in_plane(&c, &above, full, (0.0, 1.0)).points.is_empty());
        let touching = cubic(
            (-5.0, 5.0 + 0.5 * TOL),
            (7.0, 5.0 + 0.5 * TOL),
            (12.0, 0.0),
            (12.0, 0.0),
        );
        let touch = agree_in_plane(&c, &touching, full, (0.0, 1.0));
        assert_eq!(touch.points.len(), 1);
        assert_eq!(touch.points[0].contact, Contact::Tangential);
    }

    #[test]
    fn in_their_plane_a_spline_crossing_an_arc_flatly_beside_their_common_end_crosses_it_twice() {
        // An arc of radius 34.9252 about (57.15, 27) to its top, and a cubic ending there at 0.34° to its tangent: it
        // runs inside the arc over the last 0.8 of its length, at most 1.1·10⁻³ from it, and crosses it on the way in.
        // Without the sign of the distance, the general way sees one minimum near the common end.
        let arc = circle(57.15, 27.0, 34.9252);
        let quarter = (FRAC_PI_2, PI);
        let spline = cubic(
            (-41.275, 9.525),
            (57.15, 61.9252),
            (2.3946141421795075, 85.4497620642185),
            (103.26984174426232, 0.6149693634032449),
        );
        let x = general_with(&arc, &spline, quarter, (0.0, 1.0), Some(frame().z()));
        assert_eq!(x.points.len(), 2, "{x:?}");
        let mut s: Vec<f64> = x.points.iter().map(|p| p.s).collect();
        s.sort_by(f64::total_cmp);
        assert!((0.99..0.997).contains(&s[0]), "the flat crossing at {}", s[0]);
        assert_eq!(s[1], 1.0, "the common end");
        let swapped =
            intersect_curve_in_plane(&spline, &arc, (0.0, 1.0), quarter, TOL, frame().z()).expect("converges");
        assert_eq!(swapped.points.len(), 2);
    }

    #[test]
    fn in_their_plane_a_line_through_a_start_value_finds_the_crossing_beside_it() {
        // The line runs exactly through the point of the ellipse at t = 0, a start value, and crosses it again at t ≈
        // 0.11, before the next start value at π/16: the root on the start value does not hide the second one.
        let e = ellipse(1.0, 2.0, 3.0, 1.0);
        let steep = line(at(4.0, 2.0), dir(-1.0, 6.0));
        let x = general_with(&steep, &e, (-1.0, 1.0), (-1.0, 1.0), Some(frame().z()));
        assert_eq!(x.points.len(), 2, "{x:?}");
        for p in &x.points {
            assert_eq!(p.contact, Contact::Transversal);
            assert!(steep.eval(p.t).dist(e.eval(p.s)) <= TOL);
        }
        // The second crossing: (1 − d/3)² + 36 d² = 1 for the move d in x, so d = (2/3) / (1/9 + 36) and cos s = 1 − d/3.
        let d = (2.0 / 3.0) / (1.0 / 9.0 + 36.0);
        assert!((x.points[1].s - acos(1.0 - d / 3.0)).abs() < 1e-9, "{x:?}");
    }

    #[test]
    fn in_their_plane_a_line_finds_a_shallow_cut_where_the_curves_come_closest() {
        // Below the top of the circle by half the tolerance, the line crosses it twice closer together than two start
        // values of the circle: by the signed distance one touch at the top, as the closed form says.
        let c = circle(1.0, 2.0, 2.0);
        let full = (0.0, TAU);
        for y in [2.5, 4.0 + 0.5 * TOL, 4.0 - 0.5 * TOL, 4.1] {
            let l = line(at(-5.0, y), dir(1.0, 0.0));
            let closed = intersect(&l, &c, (0.0, 12.0), full);
            let in_plane = general_with(&l, &c, (0.0, 12.0), full, Some(frame().z()));
            same_within_tolerance(&l, &closed, &in_plane);
        }
    }

    #[test]
    fn a_crossing_at_a_flat_angle_at_an_end_lies_at_that_end() {
        // A curve over the x axis that crosses it at x = 0 and at x = 3 at an angle of 7·10⁻⁴, and begins or ends up to
        // 10⁻⁶ mm beside the second place, where the axis is no farther than the accuracy of a projection: the crossing
        // is at that end, although the curves come closer beside it. The same against a circle through both places.
        const RATE: f64 = 7e-4 / 3.0;
        const RADIUS: f64 = 1e4;
        let points = [(0.0, 0.0), (2.5, 2.5 * 3.0 * RATE), (5.0, -2.0 * 5.0 * RATE)];
        let points = points.map(|(x, y)| Vec3::new(x, y, 0.0)).to_vec();
        let knots = KnotVector::new(2, [[0.0; 3], [5.0; 3]].concat(), false).expect("one span");
        let curve = NurbsCurve::new(Arc::new(knots), points, vec![1.0; 3]).expect("regular");
        let curve = Curve::Nurbs(Arc::new(curve));
        let axis = Curve::Line(Line::new(Vec3::X * -1.0, Vec3::X));
        let center = Vec3::new(1.5, sqrt(RADIUS * RADIUS - 1.5 * 1.5), 0.0);
        let circle = Curve::Circle(Circle::new(
            Frame::new(center, Vec3::Z, Vec3::X).expect("not parallel"),
            RADIUS,
        ));
        let others = [
            (&axis, (0.0, 6.0)),
            (&axis, (0.5, 4.5)),
            (&circle, (-PI / 2.0 - 0.1, -PI / 2.0 + 0.1)),
        ];
        for k in -40..=40 {
            let end = 3.0 + f64::from(k) * 2.5e-8;
            for whole in [(0.0, end), (1e-7, end), (0.5, end), (end, 5.0)] {
                for (other, range) in others {
                    let one = intersect(&curve, other, whole, range);
                    let swapped = intersect(other, &curve, range, whole);
                    let of_one = one.points.iter().map(|p| p.t);
                    let of_swapped = swapped.points.iter().map(|p| p.s);
                    for t in of_one.chain(of_swapped).filter(|t| (t - end).abs() < 0.1) {
                        assert!(same_parameter(t, end), "{k}, {whole:?}, {range:?}: {t}");
                    }
                    assert!(!one.points.is_empty() && one.points.len() == swapped.points.len());
                }
            }
        }
    }

    #[test]
    fn curves_that_leave_a_common_end_along_each_other_meet_at_that_end() {
        // A conic with its own tangents at its ends, as the legs of a conic of a sketch are, and with its mirror image
        // across such a tangent: the curves stay within the tolerance over a stretch beside the end, far longer than
        // the tolerance where the conic is large or nearly straight there.
        let (start, apex, end) = (
            Vec3::new(964.4, -1092.6, 0.0),
            Vec3::ZERO,
            Vec3::new(-1200.0, 300.0, 0.0),
        );
        for size in [1e-3, 0.1, 1.0, 30.0] {
            for weight in [0.05, 1.0, 9.0, 49.0, 999.0] {
                let conic = |start: Vec3, apex: Vec3, end: Vec3| {
                    let [start, apex, end] = [start, apex, end].map(|p| p * size);
                    Curve::Nurbs(Arc::new(NurbsCurve::conic(start, apex, end, weight).expect("regular")))
                };
                let whole = (0.0, 1.0);
                let arc = conic(start, apex, end);
                let axis = end.normalized().expect("a direction");
                let image = conic(axis * (2.0 * start.dot(axis)) - start, apex, end);
                let mut pairs = vec![(image, whole, end)];
                for joint in [start, end] {
                    let along = (apex - joint).normalized().expect("a direction");
                    let leg = Curve::Line(Line::new(joint * size, along));
                    pairs.push((leg, (0.0, joint.length() * size), joint));
                }
                for (other, range, joint) in pairs {
                    for plane in [None, Some(Vec3::Z)] {
                        for (x, y, of_x, of_y) in [(&arc, &other, whole, range), (&other, &arc, range, whole)] {
                            let found = match plane {
                                None => intersect_curve(x, y, of_x.0, of_x.1, of_y.0, of_y.1, TOL),
                                Some(normal) => intersect_curve_in_plane(x, y, of_x, of_y, TOL, normal),
                            };
                            let found = found.expect("they meet");
                            let what = format!("{size}, {weight}, {joint:?}, {plane:?}: {found:?}");
                            assert!(found.overlaps.is_empty(), "{what}");
                            assert_eq!(found.points.len(), 1, "{what}");
                            assert!(found.points[0].position.coincides(joint * size, TOL), "{what}");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_line_crosses_or_touches_an_ellipse() {
        let e = ellipse(1.0, 2.0, 3.0, 1.0);
        let full = (0.0, TAU);
        let crossing = intersect(&line(at(-50.0, 2.5), dir(1.0, 0.0)), &e, (0.0, 100.0), full);
        assert_eq!(crossing.points.len(), 2, "{crossing:?}");
        assert!(crossing.points.iter().all(|p| p.contact == Contact::Transversal));
        let touching = intersect(&line(at(-50.0, 3.0), dir(1.0, 0.0)), &e, (0.0, 100.0), full);
        assert_eq!(touching.points.len(), 1, "{touching:?}");
        assert_eq!(touching.points[0].contact, Contact::Tangential);
        assert!((touching.points[0].t - 51.0).abs() < 1e-2);
        let missing = intersect(&line(at(-50.0, 3.1), dir(1.0, 0.0)), &e, (0.0, 100.0), full);
        assert!(missing.points.is_empty());
        let swapped = intersect(&e, &line(at(-50.0, 2.5), dir(1.0, 0.0)), full, (0.0, 100.0));
        assert_eq!(swapped, crossing.swapped());
    }

    #[test]
    fn known_zones_remove_only_the_named_meeting_in_the_closed_forms() {
        let horizontal = line(at(-2.0, 0.5), dir(1.0, 0.0));
        let vertical = line(at(0.0, -2.0), dir(0.0, 1.0));
        let ring = circle(0.0, 0.0, 1.0);
        let other = circle(1.0, 0.0, 1.0);
        let span = (0.0, 4.0);
        let turn = (0.0, TAU);
        for (a, ra, b, rb, n) in [
            (&horizontal, span, &vertical, span, 1),
            (&horizontal, span, &ring, turn, 2),
            (&ring, turn, &horizontal, span, 2),
            (&ring, turn, &other, turn, 2),
            (&horizontal, span, &ellipse(0.0, 0.0, 1.0, 1.0), turn, 2),
        ] {
            let all = intersect(a, b, ra, rb);
            assert_eq!(all.points.len(), n);
            let zone = Zone::new(all.points[0].position, TOL);
            let rest =
                intersect_curve_knowing(a, b, ra, rb, TOL, [&nothing_beyond; 2], &[zone]).expect("regular crossing");
            assert_eq!(rest.points, all.points[1..]);
        }
    }

    #[test]
    fn a_meeting_in_a_zone_is_neither_classified_nor_reported() {
        let e = ellipse(1.0, 2.0, 3.0, 1.0);
        let l = line(at(-50.0, 2.5), dir(1.0, 0.0));
        let ask = |zones: &[Zone]| {
            let (x, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
                intersect_curve_knowing(&l, &e, (0.0, 100.0), (0.0, TAU), TOL, [&nothing_beyond; 2], zones)
                    .expect("converges")
            });
            (x, record.expect("recorded").counters.get(Counter::Projections))
        };
        let (all, projected) = ask(&[]);
        assert_eq!(all.points.len(), 2, "{all:?}");
        let [first, second] = [all.points[0], all.points[1]];
        // The zone of one meeting leaves the other as it is, and the work of its probe out.
        let (rest, projected_rest) = ask(&[Zone::new(first.position, 3.0 * TOL)]);
        assert_eq!(rest.points, vec![second]);
        assert!(
            projected_rest < projected,
            "{projected_rest} projections of {projected}"
        );
        let (rest, _) = ask(&[Zone::new(second.position, 3.0 * TOL)]);
        assert_eq!(rest.points, vec![first]);
        // A zone far from both meetings and one of radius 0 beside them hold neither.
        let beside = first.position + Vec3::new(10.0 * TOL, 0.0, 0.0);
        let (kept, projected_kept) = ask(&[Zone::new(at(1.0, 10.0), 1.0), Zone::new(beside, 0.0)]);
        assert_eq!(kept.points.len(), 2, "{kept:?}");
        assert_eq!(projected_kept, projected);
        let (none, _) = ask(&[Zone::new(first.position, TOL), Zone::new(second.position, TOL)]);
        assert!(none.points.is_empty() && none.overlaps.is_empty(), "{none:?}");
    }

    #[test]
    fn a_zone_takes_the_candidates_within_the_tolerance_of_its_meeting_with_it() {
        // Two ellipses touching at one point from outside: every candidate near the touch lies within the tolerance of
        // it, and a zone about the touch leaves none of them as a point.
        let a = ellipse(0.0, 0.0, 3.0, 1.0);
        let b = ellipse(0.0, 2.0, 3.0, 1.0);
        let ask = |zones: &[Zone]| {
            intersect_curve_knowing(&a, &b, (0.0, TAU), (0.0, TAU), TOL, [&nothing_beyond; 2], zones)
                .expect("converges")
        };
        let all = ask(&[]);
        assert_eq!(all.points.len(), 1, "{all:?}");
        let none = ask(&[Zone::new(all.points[0].position, 2.0 * TOL)]);
        assert!(none.points.is_empty(), "{none:?}");
    }

    #[test]
    fn a_circle_and_an_ellipse_cross_or_touch() {
        let e = ellipse(0.0, 0.0, 3.0, 1.0);
        let c = circle(0.0, 0.0, 2.0);
        let x = intersect(&c, &e, (0.0, TAU), (0.0, TAU));
        assert_eq!(x.points.len(), 4, "{x:?}");
        for p in &x.points {
            assert!(c.eval(p.t).dist(e.eval(p.s)) <= TOL);
            assert_eq!(p.contact, Contact::Transversal);
        }
        let inner = intersect(&circle(0.0, 0.0, 1.0), &e, (0.0, TAU), (0.0, TAU));
        assert_eq!(inner.points.len(), 2, "{inner:?}");
        assert!(inner.points.iter().all(|p| p.contact == Contact::Tangential));
    }

    #[test]
    fn an_ellipse_overlaps_itself() {
        let e = ellipse(0.0, 0.0, 3.0, 1.0);
        let x = intersect(&e, &e, (0.0, 2.0), (1.0, 4.0));
        assert!(x.points.is_empty(), "{x:?}");
        assert_eq!(x.overlaps.len(), 1);
        let o = x.overlaps[0];
        let ends = e.eval(o.t0).dist(e.eval(1.0)).max(e.eval(o.t1).dist(e.eval(2.0)));
        assert!(ends <= 2.0 * TOL, "{o:?}");
        assert!(o.same_direction);
    }

    #[test]
    fn two_ellipses_cross() {
        let a = ellipse(0.0, 0.0, 3.0, 1.0);
        let f = frame();
        let turned = Curve::Ellipse(Ellipse::new(
            Frame::from_axes(at(0.0, 0.0), f.y(), -f.x(), f.z()),
            3.0,
            1.0,
        ));
        let x = intersect(&a, &turned, (0.0, TAU), (0.0, TAU));
        assert_eq!(x.points.len(), 4, "{x:?}");
    }

    #[test]
    fn two_whole_equal_circles_overlap_over_their_whole_range() {
        let a = circle(1.0, 2.0, 1.5);
        let x = intersect(&a, &a, (0.0, TAU), (0.0, TAU));
        assert!(x.points.is_empty(), "{x:?}");
        assert_eq!(x.overlaps.len(), 1);
        let o = x.overlaps[0];
        assert_eq!((o.t0, o.t1), (0.0, TAU));
        assert!(o.s0.abs() < 1e-12 && (o.s1 - TAU).abs() < 1e-12);
        assert!(o.same_direction);
    }

    /// A cubic NURBS with the control points `points` on uniform clamped knots over [0, points − 3]: one span per
    /// control point beyond the fourth.
    fn cubic_through(points: Vec<Vec3>) -> Curve {
        let last = (points.len() - 3) as f64;
        let mut knots = vec![0.0; 4];
        knots.extend((1..points.len() - 3).map(|k| k as f64));
        knots.extend([last; 4]);
        let knots = KnotVector::new(3, knots, false).expect("uniform clamped knots");
        Curve::Nurbs(Arc::new(
            Nurbs::new(Arc::new(knots), points, Vec::new()).expect("a cubic"),
        ))
    }

    /// The circle `c` over one turn as a periodic cubic NURBS fitted through its points, with the parameter of the
    /// circle: the same closed curve without a closed form.
    fn fitted_turn(c: &Curve) -> Curve {
        let breaks: Vec<f64> = (0..=16).map(|k| TAU * k as f64 / 16.0).collect();
        let (fit, _) = Nurbs::fit_closed(breaks, Vec3::ZERO, |t| Ok(c.eval(t)), |_, p: Vec3, q: Vec3| p.dist(q))
            .expect("a circle fits");
        Curve::Nurbs(Arc::new(fit))
    }

    /// The circle `circle(0, 0, 2)` turned by `start` about its axis and run in the direction of `sign` (±1).
    fn seamed_circle(start: f64, sign: f64) -> Curve {
        let f = frame();
        let (c, s) = (cos(start), sin(start));
        let x = f.x() * c + f.y() * s;
        let y = (f.y() * c - f.x() * s) * sign;
        Curve::Circle(Circle::new(Frame::from_axes(at(0.0, 0.0), x, y, f.z() * sign), 2.0))
    }

    /// One overlap over the whole range `ta` of the first curve, a whole turn on the closed second curve, no point.
    fn whole_turn(x: &CurveIntersection, ta: (f64, f64), b: &Curve) {
        assert!(x.points.is_empty() && x.overlaps.len() == 1, "{x:?}");
        let o = x.overlaps[0];
        assert_eq!((o.t0, o.t1), ta, "{o:?}");
        let period = b.period().expect("closed");
        let (lo, hi) = o.second_range(Some(period));
        assert!(((hi - lo) - period).abs() < 1e-9, "{o:?}");
    }

    #[test]
    fn two_closed_curves_on_each_other_over_whole_turns_overlap_once_wherever_their_seams_lie() {
        let fitted = fitted_turn(&circle(0.0, 0.0, 2.0));
        for (start, sign) in [(0.0, 1.0), (1.0, 1.0), (2.5, -1.0)] {
            let c = seamed_circle(start, sign);
            for ta in [(0.0, TAU), (1.0, 1.0 + TAU)] {
                whole_turn(&intersect(&c, &fitted, ta, (0.0, TAU)), ta, &fitted);
                whole_turn(&intersect(&fitted, &c, (0.0, TAU), ta), (0.0, TAU), &c);
            }
        }
    }

    #[test]
    fn coincident_circles_with_their_seams_apart_overlap_in_the_general_way_as_in_the_closed_form() {
        let a = circle(0.0, 0.0, 2.0);
        for (start, sign) in [(1.0, 1.0), (2.5, -1.0)] {
            let b = seamed_circle(start, sign);
            let closed = intersect(&a, &b, (0.0, TAU), (0.0, TAU));
            whole_turn(&closed, (0.0, TAU), &b);
            let other = general(&a, &b, (0.0, TAU), (0.0, TAU));
            same_within_tolerance(&a, &closed, &other);
            whole_turn(&other, (0.0, TAU), &b);
        }
    }

    #[test]
    fn a_section_across_the_seam_of_the_first_curve_is_split_there_and_across_that_of_the_second_is_one() {
        let c = circle(0.0, 0.0, 2.0);
        let fitted = fitted_turn(&c);
        // The circle over [5, 7.5] runs across the seam of the fitted turn at 2π.
        let across_first = intersect(&fitted, &c, (0.0, TAU), (5.0, 7.5));
        assert!(across_first.points.is_empty(), "{across_first:?}");
        let parts: Vec<(f64, f64)> = across_first.overlaps.iter().map(|o| (o.t0, o.t1)).collect();
        assert_eq!(parts.len(), 2, "{across_first:?}");
        assert!(
            parts[0].0 == 0.0 && (parts[0].1 - (7.5 - TAU)).abs() <= TOL,
            "{parts:?}"
        );
        assert!((parts[1].0 - 5.0).abs() <= TOL && parts[1].1 == TAU, "{parts:?}");
        let across_second = intersect(&c, &fitted, (5.0, 7.5), (0.0, TAU));
        assert!(
            across_second.points.is_empty() && across_second.overlaps.len() == 1,
            "{across_second:?}"
        );
        let o = across_second.overlaps[0];
        assert_eq!((o.t0, o.t1), (5.0, 7.5));
        let (lo, hi) = o.second_range(fitted.period());
        assert!((lo - 5.0).abs() <= TOL && (hi - 7.5).abs() <= TOL, "{o:?}");
    }

    #[test]
    fn a_run_of_the_second_curve_across_the_seam_of_a_closed_first_one_is_carried_as_its_two_parts() {
        // Both curves without a closed form, so that neither is swapped: the runs of the second are carried onto
        // the first.
        let fitted = fitted_turn(&circle(0.0, 0.0, 2.0));
        let x = intersect(&fitted, &fitted, (0.0, TAU), (5.0, 7.5));
        let parts: Vec<(f64, f64)> = x.overlaps.iter().map(|o| (o.t0, o.t1)).collect();
        assert!(x.points.is_empty() && parts.len() == 2, "{x:?}");
        assert!(
            parts[0].0 == 0.0 && (parts[0].1 - (7.5 - TAU)).abs() <= TOL,
            "{parts:?}"
        );
        assert!((parts[1].0 - 5.0).abs() <= TOL && parts[1].1 == TAU, "{parts:?}");
    }

    /// A cubic NURBS in the parameter plane with the control points `points`, as [`cubic_through`] in space.
    fn cubic2_through(points: Vec<Vec2>) -> PCurve {
        let last = (points.len() - 3) as f64;
        let mut knots = vec![0.0; 4];
        knots.extend((1..points.len() - 3).map(|k| k as f64));
        knots.extend([last; 4]);
        let knots = KnotVector::new(3, knots, false).expect("uniform clamped knots");
        PCurve::Nurbs2(Arc::new(
            NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("a cubic"),
        ))
    }

    /// A wave of 37 spans in the parameter plane along u from 0 to 37, between v ≈ −1 and v ≈ 1, two spans a period.
    fn wave2() -> PCurve {
        cubic2_through(
            (0..40)
                .map(|i| Vec2::new(i as f64, if i % 2 == 0 { 1.5 } else { -1.5 }))
                .collect(),
        )
    }

    /// The general way in the parameter plane over the whole ranges, of which the cut to the hulls of
    /// [`intersect_pcurve`] is an optimization; with the first curve carried onto the plane.
    fn uncut(a: &PCurve, b: &PCurve, ta: (f64, f64), sb: (f64, f64)) -> (Curve, CurveIntersection) {
        let plane = Plane::new(Frame::from_axes(Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z));
        let (ca, cb) = (create::on(a, &plane), create::on(b, &plane));
        let x = super::intersect(
            &ca,
            &cb,
            ta,
            sb,
            TOL,
            Asked {
                plane: Some(Vec3::Z),
                ..Asked::default()
            },
        )
        .expect("converges");
        (ca, x)
    }

    /// [`intersect_pcurve`] and [`uncut`] agree within the tolerance; returns the first.
    fn cut_agrees(a: &PCurve, b: &PCurve, ta: (f64, f64), sb: (f64, f64)) -> CurveIntersection {
        let cut = intersect_pcurve(a, b, ta, sb, TOL).expect("converges");
        let (ca, whole) = uncut(a, b, ta, sb);
        same_within_tolerance(&ca, &cut, &whole);
        cut
    }

    #[test]
    fn a_path_across_a_long_curve_in_the_parameter_plane_finds_what_the_whole_ranges_find() {
        let wave = wave2();
        let across = |from: Vec2, to: Vec2| {
            let d = to - from;
            (PCurve::Line2(Line2::new(from, d * (1.0 / d.length()))), d.length())
        };
        // Short and steep through one span, long and flat through many, and one beside the wave that meets nothing.
        for (from, to, crossings) in [
            (Vec2::new(10.3, -3.0), Vec2::new(10.3, 3.0), 1),
            (Vec2::new(2.2, -0.2), Vec2::new(30.7, 0.3), 29),
            (Vec2::new(3.0, 2.0), Vec2::new(20.0, 2.5), 0),
        ] {
            let (path, length) = across(from, to);
            let x = cut_agrees(&path, &wave, (0.0, length), (0.0, 37.0));
            assert_eq!(x.points.len(), crossings, "{x:?}");
            let swapped = cut_agrees(&wave, &path, (0.0, 37.0), (0.0, length));
            assert_eq!(swapped.points.len(), crossings, "{swapped:?}");
        }
    }

    #[test]
    fn a_piece_of_a_long_curve_in_the_parameter_plane_overlaps_it_as_over_the_whole_ranges() {
        let wave = wave2();
        let x = cut_agrees(&wave, &wave, (0.0, 37.0), (12.4, 16.9));
        assert_eq!(x.overlaps.len(), 1, "{x:?}");
        let o = x.overlaps[0];
        assert!((o.t0 - 12.4).abs() <= TOL && (o.t1 - 16.9).abs() <= TOL, "{o:?}");
        assert!(o.same_direction);
    }

    #[test]
    fn the_hull_holds_the_spans_a_path_reaches_and_one_beyond_at_each_end() {
        let wave = wave2();
        let path = PCurve::Line2(Line2::new(Vec2::new(10.3, -3.0), Vec2::Y));
        let whole = |c: &PCurve, t1: f64| PreparedPCurve::new(c.clone(), 0.0, t1);
        let (lo, hi) = near_hull(&whole(&wave, 37.0), reach_of(&path, (0.0, 6.0), TOL)).expect("the path crosses");
        assert!(lo < 10.3 && 10.3 < hi && hi - lo < 37.0, "[{lo}, {hi}]");
        assert_eq!((lo.fract(), hi.fract()), (0.0, 0.0), "bounds of spans");
        let reaches = reach_of(&path, (0.0, 6.0), TOL);
        assert!(!reaches(wave.bounding_box(lo, lo + 1.0)) && !reaches(wave.bounding_box(hi - 1.0, hi)));
        let beside = PCurve::Line2(Line2::new(Vec2::new(3.0, 5.0), Vec2::X));
        assert_eq!(
            near_hull(&whole(&wave, 37.0), reach_of(&beside, (0.0, 20.0), TOL)),
            None
        );
        // A single span: the whole range where it is reached.
        assert_eq!(
            near_hull(&whole(&path, 6.0), reach_of(&wave, (0.0, 37.0), TOL)),
            Some((0.0, 6.0))
        );
    }

    #[test]
    fn the_place_of_a_prepared_curve_beside_a_point_is_where_the_curve_comes_nearest_to_it() {
        // Beside the wave the nearest place, as the smallest of many distances along it shows.
        let wave = PreparedPCurve::new(wave2(), 0.0, 37.0);
        for p in [
            Vec2::new(10.3, 0.4),
            Vec2::new(4.2, 1.7),
            Vec2::new(30.9, -1.2),
            Vec2::new(17.45, 0.1),
        ] {
            let place = wave.place_beside(p);
            let distance = |t: f64| (wave.curve().eval(t) - p).length();
            let least = (0..=37_000)
                .map(|k| distance(k as f64 / 1000.0))
                .fold(f64::INFINITY, f64::min);
            assert!(
                distance(place) < least + 1e-9,
                "{p:?}: {} against {least}",
                distance(place)
            );
        }
        // Straight on past an end of its range the end, though the curve goes on beyond it.
        for (end, on) in [(0.0, -0.1), (37.0, 0.1)] {
            let past = wave.curve().eval(end) + wave.curve().derivatives(end, 1).at(1) * on;
            assert_eq!(wave.place_beside(past), end);
        }
        // Of closed forms the same.
        let frame = pm_geometry::Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y);
        let circle = PCurve::Circle2(pm_geometry::Circle2::new(frame, 2.0));
        let arc = PreparedPCurve::new(circle, 0.0, 3.0);
        assert!((arc.place_beside(Vec2::new(0.0, 5.0)) - FRAC_PI_2).abs() < 1e-12);
        assert_eq!(arc.place_beside(Vec2::new(3.0, -0.1)), 0.0);
    }

    #[test]
    fn a_prepared_curve_is_intersected_as_the_curve_itself_and_keeps_what_it_builds() {
        let wave = wave2();
        let prepared = PreparedPCurve::new(wave.clone(), 0.0, 37.0);
        assert_eq!((prepared.curve(), prepared.range()), (&wave, (0.0, 37.0)));
        assert!(prepared.spans.get().is_none() && prepared.image.get().is_none());
        // Paths across the wave, one beside it and one of two closed forms, each twice: the same results.
        let path = |from: Vec2, to: Vec2| PCurve::Line2(Line2::new(from, (to - from) * (1.0 / (to - from).length())));
        for (from, to) in [
            (Vec2::new(10.3, -3.0), Vec2::new(10.3, 3.0)),
            (Vec2::new(2.2, -0.2), Vec2::new(30.7, 0.3)),
            (Vec2::new(3.0, 2.0), Vec2::new(20.0, 2.5)),
        ] {
            let (segment, length) = (path(from, to), (to - from).length());
            let general = intersect_pcurve(&segment, &wave, (0.0, length), (0.0, 37.0), TOL).expect("converges");
            for _ in 0..2 {
                let x = intersect_prepared(&segment, (0.0, length), &prepared, TOL).expect("converges");
                assert_eq!(x, general);
            }
        }
        assert!(
            prepared.spans.get().is_some(),
            "the spans near a path are those of the prepared curve"
        );
        assert!(
            prepared.image.get().is_none(),
            "clean crossings need no image of the curve in space"
        );
        let (segment, length) = (path(Vec2::new(10.3, -3.0), Vec2::new(10.3, 3.0)), 6.0);
        let whole = intersect_prepared_general(&segment, (0.0, length), &prepared, TOL).expect("converges");
        assert!(prepared.image.get().is_some(), "the general way builds it, once");
        assert_eq!(whole.points.len(), 1, "{whole:?}");
        let line = PreparedPCurve::new(path(Vec2::ZERO, Vec2::new(1.0, 1.0)), 0.0, 2.0);
        let across = path(Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0));
        let x = intersect_prepared(&across, (0.0, 2.0), &line, TOL).expect("converges");
        assert_eq!(x.points.len(), 1, "{x:?}");
        assert!(line.spans.get().is_none(), "two closed forms need no boxes");
    }

    #[test]
    fn a_line_reaches_the_boxes_its_segment_passes_within_the_tolerance() {
        let path = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(0.6, 0.8)));
        let reaches = reach_of(&path, (0.0, 10.0), TOL);
        let square = |x: f64, y: f64| Box2::new(Vec2::new(x, y), Vec2::new(x + 1.0, y + 1.0));
        assert!(reaches(square(2.5, 3.5)), "on the segment");
        assert!(!reaches(square(5.0, 0.0)), "in the box of the segment, beside it");
        assert!(!reaches(square(6.5, 8.5)), "on the line beyond the end of the segment");
        // A box that ends within the tolerance of the segment.
        let below = 3.0 * 0.8 / 0.6 - 0.5 * TOL;
        assert!(reaches(Box2::new(
            Vec2::new(3.0 + 0.5 * TOL, below - 1.0),
            Vec2::new(4.0, below)
        )));
        let wave = wave2();
        let boxed = reach_of(&wave, (0.0, 37.0), TOL);
        assert!(boxed(square(5.0, 0.0)) && !boxed(square(5.0, 2.0 + 2.0 * TOL)));
    }

    /// The x axis from 0 to 17 as a NURBS of 17 spans.
    fn long_axis() -> Curve {
        cubic_through((0..20).map(|i| Vec3::new(i as f64, 0.0, 0.0)).collect())
    }

    /// A NURBS of 17 spans at y ≈ 4 above the x axis that dips across it twice, around x = 5 and x = 14: it comes
    /// near the axis in a few spans only, while its box holds the whole axis.
    fn dipping() -> Curve {
        cubic_through(
            (0..20)
                .map(|i| Vec3::new(i as f64, if i == 5 || i == 14 { -4.0 } else { 4.0 }, 0.0))
                .collect(),
        )
    }

    /// Where the curve of `spans` lies near `other` by the box of its whole range instead of the boxes of its spans:
    /// the choice before the boxes of the spans, for comparing with it.
    fn reach_of_the_whole(spans: &SpanBoxes, other: &SpanBoxes) -> Reach {
        match Reach::near(spans, other, TOL) {
            Reach::Boxes(_) => Reach::Boxes(vec![*spans.whole()]),
            segment @ Reach::Segment(..) => segment,
        }
    }

    /// The spans of `a` over `ta` that the scan against `b` over `sb` visits: by the boxes of the spans of `b`, and by
    /// the box of the whole of `b`.
    fn visited(a: &Curve, ta: (f64, f64), b: &Curve, sb: (f64, f64)) -> [Vec<(f64, f64)>; 2] {
        let (spans_a, spans_b) = (SpanBoxes::new(a, ta.0, ta.1), SpanBoxes::new(b, sb.0, sb.1));
        let spans = |near: &Reach| -> Vec<(f64, f64)> {
            near_groups(&spans_a, near, TOL, None)
                .iter()
                .flat_map(|g| g.windows(2).map(|w| (w[0], w[1])).collect::<Vec<_>>())
                .collect()
        };
        [
            spans(&Reach::near(&spans_b, &spans_a, TOL)),
            spans(&reach_of_the_whole(&spans_b, &spans_a)),
        ]
    }

    /// The general way with each curve near the other by the box of its whole range.
    fn general_by_the_whole(
        a: &Curve,
        b: &Curve,
        (t0, t1): (f64, f64),
        (s0, s1): (f64, f64),
        plane: Option<Vec3>,
    ) -> CurveIntersection {
        let pair = Pair {
            a,
            b,
            t0,
            t1,
            s0,
            s1,
            tol: TOL,
            plane,
            beyond: [&nothing_beyond; 2],
            zones: &[],
        };
        let (onto_a, onto_b) = (PreparedCurve::new(a, t0, t1), PreparedCurve::new(b, s0, s1));
        let (spans_a, spans_b) = (onto_a.span_boxes(), onto_b.span_boxes());
        let near = [
            reach_of_the_whole(spans_a, spans_b),
            reach_of_the_whole(spans_b, spans_a),
        ];
        pair.general_near((&onto_a, spans_a), (&onto_b, spans_b), &near, Scan::Covered)
            .expect("converges")
    }

    /// The spans visited by the boxes of the spans of the other curve are among those visited by the box of the whole
    /// other curve and hold every point of the intersection, `points` of them; the intersection is the same either
    /// way. Those of `a` against `b`, whose box holds `a`, are fewer, unless `a` is a line of a single span.
    fn visits_fewer_spans_and_finds_the_same(a: &Curve, ta: (f64, f64), b: &Curve, sb: (f64, f64), points: usize) {
        for plane in [None, Some(Vec3::Z)] {
            let x = general_with(a, b, ta, sb, plane);
            assert_eq!(x.points.len(), points, "{x:?}");
            assert_eq!(x, general_by_the_whole(a, b, ta, sb, plane));
        }
        let x = general(a, b, ta, sb);
        for (first, (curve, range, other, other_range, at)) in [
            (a, ta, b, sb, x.points.iter().map(|p| p.t).collect::<Vec<_>>()),
            (b, sb, a, ta, x.points.iter().map(|p| p.s).collect()),
        ]
        .into_iter()
        .enumerate()
        .map(|(i, x)| (i == 0, x))
        {
            let [by_spans, by_whole] = visited(curve, range, other, other_range);
            assert!(
                by_spans.iter().all(|s| by_whole.contains(s)),
                "{by_spans:?} against {by_whole:?}"
            );
            if first && !matches!(curve, Curve::Line(_)) {
                assert!(by_spans.len() < by_whole.len(), "{by_spans:?} against {by_whole:?}");
            }
            for t in at {
                assert!(
                    by_spans.iter().any(|&(lo, hi)| lo <= t && t <= hi),
                    "{t} in none of {by_spans:?}"
                );
            }
        }
    }

    #[test]
    fn two_curves_near_in_a_few_spans_visit_only_those_and_find_the_same_points() {
        visits_fewer_spans_and_finds_the_same(&long_axis(), (0.0, 17.0), &dipping(), (0.0, 17.0), 4);
    }

    #[test]
    fn a_line_across_a_long_curve_visits_only_the_spans_near_it_and_finds_the_same_points() {
        let axis = line(Vec3::ZERO, Vec3::X);
        visits_fewer_spans_and_finds_the_same(&axis, (0.0, 17.0), &dipping(), (0.0, 17.0), 4);
    }

    /// The general way with the scan `way`, the curves in a common plane with the unit normal `plane` if given, and
    /// the projections and the evaluations of curves it counted.
    fn counted(
        a: &Curve,
        b: &Curve,
        (t0, t1): (f64, f64),
        (s0, s1): (f64, f64),
        plane: Option<Vec3>,
        way: Scan,
    ) -> (CurveIntersection, [u64; 2]) {
        let pair = Pair {
            a,
            b,
            t0,
            t1,
            s0,
            s1,
            tol: TOL,
            plane,
            beyond: [&nothing_beyond; 2],
            zones: &[],
        };
        let (x, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            let (onto_a, onto_b) = (PreparedCurve::new(a, t0, t1), PreparedCurve::new(b, s0, s1));
            let (spans_a, spans_b) = (onto_a.span_boxes(), onto_b.span_boxes());
            let near = [Reach::near(spans_a, spans_b, TOL), Reach::near(spans_b, spans_a, TOL)];
            pair.general_near((&onto_a, spans_a), (&onto_b, spans_b), &near, way)
                .expect("converges")
        });
        let counters = record.expect("recorded").counters;
        (
            x,
            [
                counters.get(Counter::Projections),
                counters.get(Counter::CurveEvaluations),
            ],
        )
    }

    /// The windows against the sampled scan they replace (see [`scan`]): the same points within the target of the
    /// root searches, with the same contact, the same overlaps, and never more projections or evaluations of curves;
    /// returns the intersection and the counts of both ([`counted`]), the windows first.
    fn covered_as_sampled(
        a: &Curve,
        b: &Curve,
        ta: (f64, f64),
        sb: (f64, f64),
        plane: Option<Vec3>,
    ) -> (CurveIntersection, [[u64; 2]; 2]) {
        let (covered, by_windows) = counted(a, b, ta, sb, plane, Scan::Covered);
        let (sampled, by_samples) = counted(a, b, ta, sb, plane, Scan::Sampled);
        assert_eq!(
            covered.points.len(),
            sampled.points.len(),
            "{covered:?} against {sampled:?}"
        );
        for (p, q) in covered.points.iter().zip(&sampled.points) {
            assert!(
                p.position.dist(q.position) <= PROJECTION_TARGET && p.contact == q.contact,
                "{p:?} against {q:?}"
            );
        }
        assert_eq!(
            covered.overlaps.len(),
            sampled.overlaps.len(),
            "{covered:?} against {sampled:?}"
        );
        for (o, g) in covered.overlaps.iter().zip(&sampled.overlaps) {
            let ends = a.eval(o.t0).dist(a.eval(g.t0)).max(a.eval(o.t1).dist(a.eval(g.t1)));
            assert!(
                ends <= PROJECTION_TARGET && o.same_direction == g.same_direction,
                "{o:?} against {g:?}"
            );
        }
        assert!(
            by_windows[0] <= by_samples[0] && by_windows[1] <= by_samples[1],
            "{by_windows:?} against {by_samples:?}"
        );
        (covered, [by_windows, by_samples])
    }

    /// What a scan found: the candidates (t, s) within the tolerance (those the general way keeps), ascending, and
    /// the runs (lo, hi).
    #[derive(Debug)]
    struct Scanned {
        candidates: Vec<(f64, f64)>,
        runs: Vec<(f64, f64)>,
    }

    /// The scan of `a` over `ta` against `b` over `sb` the way `way`, and the projections it counted.
    fn scanned(a: &Curve, ta: (f64, f64), b: &Curve, sb: (f64, f64), way: Scan) -> (Scanned, u64) {
        let (onto_a, onto_b) = (PreparedCurve::new(a, ta.0, ta.1), PreparedCurve::new(b, sb.0, sb.1));
        let (spans_a, spans_b) = (onto_a.span_boxes(), onto_b.span_boxes());
        let near = Reach::near(spans_b, spans_a, TOL);
        let mut found = Scanned {
            candidates: Vec::new(),
            runs: Vec::new(),
        };
        let (_, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            scan(
                spans_a,
                (&onto_b, &near, None),
                (TOL, way),
                |t, s| found.candidates.push((t, s)),
                |lo, hi| found.runs.push((lo, hi)),
                |_| {},
            )
            .expect("converges")
        });
        found.candidates.retain(|&(t, s)| a.eval(t).dist(b.eval(s)) <= TOL);
        found.candidates.sort_by(|x, y| x.0.total_cmp(&y.0));
        (found, record.expect("recorded").counters.get(Counter::Projections))
    }

    /// The scan by windows against the sampled scan: the same candidates within the tolerance and the same runs,
    /// within the target of their root searches, and never more projections, since every evaluation of the cover is
    /// one at a start value of the sampled scan ([`windows`]); returns the projections of both, the windows first.
    fn scans_alike(a: &Curve, ta: (f64, f64), b: &Curve, sb: (f64, f64)) -> [u64; 2] {
        let (covered, by_windows) = scanned(a, ta, b, sb, Scan::Covered);
        let (sampled, by_samples) = scanned(a, ta, b, sb, Scan::Sampled);
        assert_eq!(
            covered.candidates.len(),
            sampled.candidates.len(),
            "{covered:?} against {sampled:?}"
        );
        for (x, y) in covered.candidates.iter().zip(&sampled.candidates) {
            assert!(
                a.eval(x.0).dist(a.eval(y.0)) <= PROJECTION_TARGET,
                "{x:?} against {y:?}"
            );
        }
        assert_eq!(
            covered.runs.len(),
            sampled.runs.len(),
            "{covered:?} against {sampled:?}"
        );
        for (x, y) in covered.runs.iter().zip(&sampled.runs) {
            let ends = a.eval(x.0).dist(a.eval(y.0)).max(a.eval(x.1).dist(a.eval(y.1)));
            assert!(ends <= PROJECTION_TARGET, "{x:?} against {y:?}");
        }
        assert!(
            by_windows <= by_samples,
            "{by_windows} projections against {by_samples}"
        );
        [by_windows, by_samples]
    }

    /// The second scan of the general way, of `b` against `a`, restricted by the windows of the first (the spans of
    /// `a` holding a window of the scan of `a`, or in a common plane with the line `a` the spans of `b` holding a
    /// window of the scan of `b` against the line), against the general case, the scan against the reach of `a`
    /// alone: the same candidates within the tolerance and the same runs, with no more projections. Returns the
    /// projections of the restricted scan and of the general one.
    fn second_scans_alike(a: &Curve, ta: (f64, f64), b: &Curve, sb: (f64, f64), plane: Option<Vec3>) -> [u64; 2] {
        let (onto_a, onto_b) = (PreparedCurve::new(a, ta.0, ta.1), PreparedCurve::new(b, sb.0, sb.1));
        let (spans_a, spans_b) = (onto_a.span_boxes(), onto_b.span_boxes());
        let (near_a, near_b) = (Reach::near(spans_a, spans_b, TOL), Reach::near(spans_b, spans_a, TOL));
        let first = match (a, plane) {
            (Curve::Line(line), Some(normal)) => signed_scan(
                (Signed::Line(line), ta, &near_a),
                normal,
                spans_b,
                (TOL, Scan::Covered),
                |_, _| (),
            ),
            _ => scan(
                spans_a,
                (&onto_b, &near_b, None),
                (TOL, Scan::Covered),
                |_, _| (),
                |_, _| (),
                |_| (),
            ),
        }
        .expect("converges");
        let within_a = Reach::within(spans_a, &first);
        let restricted = match plane {
            Some(_) => (&near_a, Some(&first[..])),
            None => (&within_a, None),
        };
        let second = |(near, within): (&Reach, Option<&[(f64, f64)]>)| {
            let mut found = Scanned {
                candidates: Vec::new(),
                runs: Vec::new(),
            };
            let (_, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
                scan(
                    spans_b,
                    (&onto_a, near, within),
                    (TOL, Scan::Covered),
                    |s, t| found.candidates.push((s, t)),
                    |lo, hi| found.runs.push((lo, hi)),
                    |_| {},
                )
                .expect("converges")
            });
            found.candidates.retain(|&(s, t)| b.eval(s).dist(a.eval(t)) <= TOL);
            found.candidates.sort_by(|x, y| x.0.total_cmp(&y.0));
            (found, record.expect("recorded").counters.get(Counter::Projections))
        };
        let (narrow, by_windows) = second(restricted);
        let (wide, by_reach) = second((&near_a, None));
        assert_eq!(narrow.candidates, wide.candidates, "{narrow:?} against {wide:?}");
        assert_eq!(narrow.runs, wide.runs, "{narrow:?} against {wide:?}");
        assert!(by_windows <= by_reach, "{by_windows} projections against {by_reach}");
        [by_windows, by_reach]
    }

    #[test]
    fn the_second_scan_restricted_by_the_windows_of_the_first_finds_what_the_scan_against_the_reach_finds() {
        // Crossings, touches and overlaps of lines, circles, ellipses and long NURBS, in space and in a common plane.
        let full = (0.0, TAU);
        let axis = line(Vec3::ZERO, Vec3::X);
        let cases = [
            (long_axis(), (0.0, 17.0), dipping(), (0.0, 17.0)),
            (dipping(), (0.0, 17.0), long_axis(), (0.0, 17.0)),
            (axis.clone(), (0.0, 17.0), dipping(), (0.0, 17.0)),
            (axis.clone(), (2.0, 9.0), long_axis(), (5.0, 15.0)),
            (circle(0.0, 0.0, 2.0), (-1.0, 5.0), ellipse(0.0, 0.0, 3.0, 1.0), full),
            (ellipse(0.0, 0.0, 3.0, 1.0), full, circle(3.0, 0.0, 1.0), full),
            (circle(0.0, 0.0, 2.0), (-1.0, 5.0), circle(0.0, 0.0, 2.0), (2.0, 5.0)),
            (
                diagonal(|_| 0.0),
                (0.0, 17.0),
                diagonal(|i| if i == 9 { -0.7 } else { 0.7 }),
                (0.0, 17.0),
            ),
        ];
        for (a, ta, b, sb) in &cases {
            second_scans_alike(a, *ta, b, *sb, None);
            if matches!(a, Curve::Line(_)) {
                second_scans_alike(a, *ta, b, *sb, Some(Vec3::Z));
            }
        }
    }

    #[test]
    fn a_curve_beside_another_that_it_never_comes_near_takes_no_second_scan() {
        // The axis of the diagonal and a curve 1.5 beside it all along: the scan of the first proves them apart with
        // no window, and the second, against the reach alone a projection per span at least, takes none.
        let axis = diagonal(|_| 0.0);
        let beside = diagonal(|_| 1.5);
        let [by_windows, by_reach] = second_scans_alike(&axis, (0.0, 17.0), &beside, (0.0, 17.0), None);
        assert_eq!(by_windows, 0);
        assert!(by_reach >= 17, "{by_reach}");
        assert!(general(&axis, &beside, (0.0, 17.0), (0.0, 17.0)).points.is_empty());
    }

    #[test]
    fn the_parts_of_a_long_span_beside_a_curve_of_short_spans_fall_away_by_their_boxes() {
        // A circle of radius 10, quarters of 15.7, and a cubic of 77 spans about 1 inside it: the box of a quarter
        // meets the boxes of the cubic all along, but its sixteenths miss them, so that no part of the quarter is
        // left for the cover. The scan finds what the sampled scan finds, with fewer projections.
        let ring = circle(0.0, 0.0, 10.0);
        let inside = cubic_through(
            (0..80)
                .map(|i| {
                    let angle = TAU * f64::from(i) / 80.0;
                    at(9.0 * cos(angle), 9.0 * sin(angle))
                })
                .collect(),
        );
        let (spans_a, spans_b) = (SpanBoxes::new(&ring, 0.0, TAU), SpanBoxes::new(&inside, 0.0, 77.0));
        let near = Reach::near(&spans_b, &spans_a, TOL);
        let (w, quarter) = (&spans_a.bounds()[..2], &spans_a.boxes()[0]);
        assert!(
            near.meets(&quarter.expanded(TOL)),
            "the box of the quarter meets the cubic"
        );
        assert!(near_parts(&ring, (w[0], w[1]), quarter, (&near, TOL)).is_empty());
        let [by_windows, by_samples] = scans_alike(&ring, (0.0, TAU), &inside, (0.0, 77.0));
        assert!(by_windows < by_samples, "{by_windows} against {by_samples}");
    }

    /// A cubic NURBS of 17 spans along the diagonal (1, 1, 1) with control points 2 apart, each moved across it by
    /// `offset(i)` along (1, −1, 0): the boxes of its spans are cubes about as wide as a span is long, so that those
    /// of two such curves meet wherever they run closer than that.
    fn diagonal(offset: impl Fn(usize) -> f64) -> Curve {
        let along = Vec3::new(1.0, 1.0, 1.0).normalized().expect("not zero");
        let across = Vec3::new(1.0, -1.0, 0.0).normalized().expect("not zero");
        cubic_through((0..20).map(|i| along * (2.0 * i as f64) + across * offset(i)).collect())
    }

    #[test]
    fn curves_near_each_other_over_many_spans_find_the_same_points_with_a_fraction_of_the_projections() {
        // The axis of the diagonal and a curve 0.7 beside it that dips across it once: their boxes meet along the
        // whole length, so the sampled scan takes every start value of every span.
        let axis = diagonal(|_| 0.0);
        let beside = diagonal(|i| if i == 9 { -0.7 } else { 0.7 });
        let (x, [covered, sampled]) = covered_as_sampled(&axis, &beside, (0.0, 17.0), (0.0, 17.0), None);
        assert_eq!(x.points.len(), 2, "{x:?}");
        // A span 0.7 from the other curve falls away by the middles of its halves, whose reach of half a unit of
        // length (a quarter of the parameter at the speed 2) lies below 0.7: three projections instead of eight, but
        // where the other curve dips across. The projections of the root searches are the same either way.
        for [by_windows, by_samples] in [
            scans_alike(&axis, (0.0, 17.0), &beside, (0.0, 17.0)),
            scans_alike(&beside, (0.0, 17.0), &axis, (0.0, 17.0)),
        ] {
            assert!(3 * by_windows < 2 * by_samples, "{by_windows} against {by_samples}");
        }
        // Over the whole intersection, with the classification of the points: at most three fifths of the sampled
        // way, and no more than the windowed way took before its decisions on the rounding of zero became
        // three-valued.
        assert!(
            WHOLE_SHARE_DENOMINATOR * covered[0] <= WHOLE_SHARE_NUMERATOR * sampled[0],
            "{covered:?} against {sampled:?}"
        );
        assert!(covered[0] <= COVERED_BEFORE, "{covered:?}");
    }

    /// The share of the projections of the sampled way that the windowed way takes at most over the whole
    /// intersection of the curves near each other: three fifths. The windowed way takes 167 there and the sampled way
    /// 330; the sampled way took 1073 while a slope within the rounding of zero still started a search of a minimum
    /// at every value of its scan where the curves run near, and both ways became cheaper when that search fell away,
    /// the sampled way more, as it takes every value.
    const WHOLE_SHARE_NUMERATOR: u64 = 3;
    /// See [`WHOLE_SHARE_NUMERATOR`].
    const WHOLE_SHARE_DENOMINATOR: u64 = 5;
    /// The projections the windowed way took over the whole intersection of the curves near each other before the
    /// decisions of its scans on the rounding of zero became three-valued: it takes no more since.
    const COVERED_BEFORE: u64 = 221;

    #[test]
    fn a_candidate_is_the_same_as_an_earlier_one_where_both_its_parameters_lie_within_their_resolution() {
        let r = parameter_resolution_at(1.0);
        let candidates = [
            (1.0, 2.0),
            (1.0, 3.0),
            (1.0 + r / 2.0, 2.0 + r / 2.0),
            (1.0 + 4.0 * r, 2.0),
        ];
        assert!(!repeats_earlier(&candidates, 0));
        assert!(!repeats_earlier(&candidates, 1), "the same t with another s");
        assert!(
            repeats_earlier(&candidates, 2),
            "both within the resolution of the first"
        );
        assert!(!repeats_earlier(&candidates, 3), "t beyond the resolution");
    }

    #[test]
    fn a_crossing_beside_the_start_of_the_range_is_where_the_curves_meet_not_the_start() {
        // An ellipse in the plane of `frame()` and a line through the point of the ellipse at CROSSING, along the
        // normal of the plane tilted by TILT towards the tangent there; the range of the ellipse begins LEAD
        // tolerances before that point along the ellipse, where the ellipse still lies within the tolerance of the
        // line. The start with its foot on the line and the crossing are candidates of one point, the start the
        // first by both parameters (the tilt puts its foot before the crossing on the line). The point is the
        // crossing, where the distance has its minimum, not the start at the rim of the zone within the tolerance.
        const CROSSING: f64 = 1.0;
        const LEAD: f64 = 0.8;
        const TILT: f64 = 0.1;
        let a = ellipse(0.0, 0.0, 3.0, 2.0);
        let tangent = a.derivative(CROSSING).normalized().expect("an ellipse has a tangent");
        let direction = (frame().z() + tangent * TILT).normalized().expect("not zero");
        let b = line(a.eval(CROSSING) - direction, direction);
        let start = CROSSING - LEAD * TOL / a.derivative(CROSSING).length();
        for x in [
            intersect(&a, &b, (start, CROSSING + 1.0), (0.0, 2.0)),
            intersect(&b, &a, (0.0, 2.0), (start, CROSSING + 1.0)).swapped(),
        ] {
            assert!(x.overlaps.is_empty(), "{x:?}");
            let [p] = x.points[..] else {
                panic!("one point, got {x:?}");
            };
            assert!(a.eval(p.t).dist(b.eval(p.s)) < PROJECTION_TARGET, "{p:?}");
            assert!(
                p.position.dist(a.eval(CROSSING)) < PROJECTION_TARGET,
                "the crossing, not the start: {p:?}"
            );
        }
    }

    #[test]
    fn a_crossing_right_beside_a_value_of_the_scan_is_found_at_every_tolerance() {
        // A curve that comes down across the x axis at about half a right angle, some 10⁻⁹ after its start or after the
        // fourth of its start values: that value lies nearer to the axis than a projection is accurate, and farther
        // from it than a fine tolerance.
        let axis = line(Vec3::ZERO, Vec3::X);
        for start_value in [0.0, 3.0 / DISTANCE_SAMPLES as f64] {
            for beyond in [2e-9, 8e-9] {
                let falling = |height: f64| {
                    let points = [0.0, 0.3, 0.7, 1.0].map(|x| Vec3::new(x, height - x * (0.9 + 0.1 * x), 0.0));
                    Curve::Nurbs(Arc::new(NurbsCurve::bezier(points.to_vec()).expect("regular")))
                };
                let b = falling(-falling(0.0).eval(start_value + beyond).y);
                for tol in [1e-12, 1e-11, 1e-9, PROJECTION_TARGET, TOL] {
                    let x = Pair {
                        a: &axis,
                        b: &b,
                        t0: -1.0,
                        t1: 2.0,
                        s0: 0.0,
                        s1: 1.0,
                        tol,
                        plane: Some(Vec3::Z),
                        beyond: [&nothing_beyond; 2],
                        zones: &[],
                    }
                    .general()
                    .expect("converges");
                    let context = format!("{beyond} after {start_value} at {tol}: {x:?}");
                    assert!(x.overlaps.is_empty(), "{context}");
                    let [p] = x.points[..] else {
                        panic!("one crossing {context}");
                    };
                    assert!(
                        p.contact == Contact::Transversal && b.eval(p.s).y.abs() <= tol,
                        "{context}"
                    );
                    assert!((p.t - b.eval(p.s).x).abs() <= tol, "{context}");
                }
            }
        }
    }

    #[test]
    fn of_points_within_the_tolerance_of_each_other_the_closest_stays() {
        // A line in the plane of `frame()` and a line along its normal crossing it at the origin, and points of them:
        // the first by t LEAD tolerances before the crossing on the first line, with the foot of the crossing on the
        // second, where the lines lie LEAD tolerances apart; the crossing; and a point APART along both. The first two
        // lie within the tolerance of each other: the crossing stays, the other goes; the point apart stays as well.
        const LEAD: f64 = 0.8;
        const APART: f64 = 1.0;
        let a = line(at(0.0, 0.0), dir(1.0, 0.0));
        let b = line(at(0.0, 0.0), frame().z());
        let pair = Pair {
            a: &a,
            b: &b,
            t0: -2.0,
            t1: 2.0,
            s0: -2.0,
            s1: 2.0,
            tol: TOL,
            plane: None,
            beyond: [&nothing_beyond; 2],
            zones: &[],
        };
        let points = vec![
            pair.point((APART, APART), Contact::Transversal),
            pair.point((-LEAD * TOL, 0.0), Contact::Transversal),
            pair.point((0.0, 0.0), Contact::Transversal),
        ];
        let x = pair.finish(points, Vec::new());
        let kept: Vec<f64> = x.points.iter().map(|p| p.t).collect();
        assert_eq!(kept, vec![0.0, APART], "the crossing and the point apart, sorted by t");
    }

    #[test]
    fn a_repeated_candidate_is_probed_once_and_one_beyond_the_resolution_again() {
        // A line tangent to a circle at the origin, which they touch: the candidate (0, 0) twice gives one point and the
        // cost of one probe; a second candidate three tolerances along, where they still meet within the tolerance but
        // not at the first point, is probed as well, at the cost of its own probe. (Curves that cross at an angle are
        // not probed: their tangents decide, see [`Pair::parts_by_first_order`].)
        let a = line(at(0.0, 0.0), dir(1.0, 0.0));
        let b = circle(0.0, 2.0, 2.0);
        let touch = -FRAC_PI_2;
        let pair = Pair {
            a: &a,
            b: &b,
            t0: -1.0,
            t1: 1.0,
            s0: touch - 1.0,
            s1: touch + 1.0,
            tol: TOL,
            plane: None,
            beyond: [&nothing_beyond; 2],
            zones: &[],
        };
        let along = 3.0 * TOL;
        let beside = (along, touch + along / 2.0);
        let cost = |candidates: &[(f64, f64)]| {
            let (points, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
                pair.candidate_points(candidates, &[])
            });
            (
                points.len(),
                record.expect("recorded").counters.get(Counter::Projections),
            )
        };
        let (one, single) = cost(&[(0.0, touch)]);
        let (other, alone) = cost(&[beside]);
        assert_eq!((one, other), (1, 1));
        assert!(single > 0, "a probe projects");
        assert_eq!(
            cost(&[(0.0, touch), (0.0, touch)]),
            (1, single),
            "the repeated candidate is not probed again"
        );
        assert_eq!(
            cost(&[(0.0, touch), beside]),
            (2, single + alone),
            "a candidate beyond the resolution is"
        );
    }

    /// How many units in the last place the tests of the three-valued decisions of the scans move a curve to each
    /// side: enough to flip the sign of a slope that lies within the rounding of zero.
    const ULP_SHIFTS: i32 = 6;

    /// A cubic along x in the plane of `frame()` through five points, with a bend, over [0, 2] (two spans; the
    /// values of its scans are the eighths of each span).
    fn bent_cubic(shift: Vec3) -> Curve {
        cubic_through(
            [(0.0, 0.0), (1.0, 0.3), (2.0, 0.0), (3.0, -0.4), (4.0, 0.0)]
                .iter()
                .map(|&(a, b)| at(a, b) + shift)
                .collect(),
        )
    }

    /// The points (parameters) of the general way of `a` against `b`, in the common plane `plane` if given, with its
    /// root steps.
    fn points_and_root_steps(
        a: &Curve,
        b: &Curve,
        ranges: ((f64, f64), (f64, f64)),
        plane: Option<Vec3>,
    ) -> (Vec<(f64, f64)>, u64) {
        let (x, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            general_with(a, b, ranges.0, ranges.1, plane)
        });
        let steps = record.expect("recorded").counters.get(Counter::RootSteps);
        (x.points.iter().map(|p| (p.t, p.s)).collect(), steps)
    }

    #[test]
    fn curves_that_cross_on_a_value_of_both_scans_take_it_as_the_candidate_whatever_the_sign_of_the_slope() {
        // A line across the cubic through its point at t = 1, a value of its scan, and through the middle of its own
        // range, a value of its own: both curves meet there within the rounding as they move by units in the last
        // place, the slope of the separation is the rounding of zero of either sign, and the values are candidates
        // with no search of a minimum beside them; in space and in the common plane of the curves.
        let crossing = bent_cubic(Vec3::ZERO).eval(1.0);
        let across = dir(-0.3, 1.0);
        for plane in [None, Some(frame().z())] {
            let mut first = None;
            for k in -ULP_SHIFTS..=ULP_SHIFTS {
                let shift = frame().x() * (k as f64 * 2.0 * f64::EPSILON);
                let cubic = bent_cubic(shift);
                let line = line(crossing - across, across);
                let (points, steps) = points_and_root_steps(&line, &cubic, ((0.0, 2.0), (0.0, 2.0)), plane);
                assert_eq!(points.len(), 1, "{plane:?}, shift {k}: {points:?}");
                assert!(
                    (points[0].0 - 1.0).abs() < 1e-12 && (points[0].1 - 1.0).abs() < 1e-12,
                    "{points:?}"
                );
                match first {
                    None => first = Some(steps),
                    Some(f) => assert_eq!(steps, f, "{plane:?}, shift {k}"),
                }
            }
        }
    }

    #[test]
    fn the_largest_distance_of_a_curve_from_itself_moved_by_units_in_the_last_place_takes_no_search_of_a_maximum() {
        // The slope of the distance of two curves on each other is the rounding of zero at every start value, of
        // either sign: every start value lies within the target, so no maximum is sought between them.
        let a = bent_cubic(Vec3::ZERO);
        for k in -ULP_SHIFTS..=ULP_SHIFTS {
            let b = bent_cubic(frame().y() * (k as f64 * 3.0 * f64::EPSILON));
            let onto = PreparedCurve::new(&b, 0.0, 2.0);
            let (check, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
                max_distance_between(&a, &onto, 0.0, 2.0, Some(TOL))
            });
            let DistanceCheck::Within(largest) = check else {
                panic!("the curves lie on each other at shift {k}: {check:?}")
            };
            assert!(largest < 1e-12, "{largest} at shift {k}");
            assert_eq!(
                record.expect("recorded").counters.get(Counter::RootSteps),
                0,
                "shift {k}"
            );
        }
    }

    #[test]
    fn two_long_curves_crossing_steeply_in_a_few_places_find_the_same_points() {
        // The boxes of the spans leave only those near the crossings, which come within a leaf of the other curve.
        for plane in [None, Some(Vec3::Z)] {
            let (x, _) = covered_as_sampled(&long_axis(), &dipping(), (0.0, 17.0), (0.0, 17.0), plane);
            assert_eq!(x.points.len(), 4, "{x:?}");
        }
        scans_alike(&long_axis(), (0.0, 17.0), &dipping(), (0.0, 17.0));
        scans_alike(&dipping(), (0.0, 17.0), &long_axis(), (0.0, 17.0));
    }

    #[test]
    fn a_line_across_a_long_curve_finds_the_same_points_by_the_distance_and_by_the_signed_distance() {
        let axis = line(Vec3::ZERO, Vec3::X);
        for plane in [None, Some(Vec3::Z)] {
            let (x, _) = covered_as_sampled(&axis, &dipping(), (0.0, 17.0), (0.0, 17.0), plane);
            assert_eq!(x.points.len(), 4, "{x:?}");
        }
        scans_alike(&dipping(), (0.0, 17.0), &axis, (0.0, 17.0));
    }

    #[test]
    fn circles_and_ellipses_find_the_same_points_and_overlaps() {
        let full = (0.0, TAU);
        let a = circle(0.0, 0.0, 2.0);
        let ta = (-1.0, 5.0);
        for (b, sb, points, overlaps) in [
            (circle(3.0, 0.0, 2.0), full, 2, 0),
            (circle(3.0, 0.0, 1.0), full, 1, 0),
            (circle(5.0, 0.0, 1.0), full, 0, 0),
            (circle(0.0, 0.0, 2.0), (2.0, 5.0), 0, 1),
            (ellipse(0.0, 0.0, 3.0, 1.0), full, 4, 0),
        ] {
            let (x, _) = covered_as_sampled(&a, &b, ta, sb, None);
            assert_eq!((x.points.len(), x.overlaps.len()), (points, overlaps), "{x:?}");
            scans_alike(&a, ta, &b, sb);
            scans_alike(&b, sb, &a, ta);
        }
        let e = ellipse(0.5, -1.0, 3.0, 1.5);
        let (x, _) = covered_as_sampled(&e, &e, (0.0, 2.0), (1.0, 3.0), None);
        assert_eq!(x.overlaps.len(), 1, "{x:?}");
    }

    #[test]
    fn curves_on_each_other_over_a_stretch_find_the_same_overlap() {
        // The axis as a line over [2, 9] and as a NURBS over [5, 15]: they lie on each other from the start of the
        // NURBS to the end of the line, where the windows hold the start values of the whole stretch.
        let (axis, nurbs) = (line(Vec3::ZERO, Vec3::X), long_axis());
        let (x, _) = covered_as_sampled(&axis, &nurbs, (2.0, 9.0), (5.0, 15.0), None);
        assert_eq!(x.overlaps.len(), 1, "{x:?}");
        let o = x.overlaps[0];
        assert!(axis.eval(o.t0).dist(nurbs.eval(5.0)) <= TOL && o.t1 == 9.0, "{o:?}");
        scans_alike(&nurbs, (5.0, 15.0), &axis, (2.0, 9.0));
    }

    #[test]
    fn a_contact_curve_on_a_cylinder_and_an_intersection_curve_across_it_find_the_same_points() {
        // The middle of a round along the rim of a cylinder (the parameter line v = 0 of the blend, a curve on a
        // surface), which runs around the axis of the cylinder at a constant distance, and the closed intersection
        // of the cylinder about that axis through it with a sphere about one of its points (a traced curve): they
        // cross twice, as the edge of a round crosses an edge of its support.
        let blend = rim_blend();
        let contact = blend
            .parameter_line(ParameterAxis::U, 0.0)
            .expect("a curve on the blend");
        let centre = contact.eval(1.2);
        let mantle = Surface::Cylinder(Cylinder::new(support_frame(Vec3::ZERO, Vec3::Z), centre.xy().length()));
        let ball = Surface::Sphere(Sphere::new(support_frame(centre, Vec3::Z), 0.4));
        let traced = traced(&mantle, &ball, &region(&mantle, &ball), &Hints::default(), TOL).expect("traced");
        let mut crossings = Vec::new();
        for branch in &traced.branches {
            assert!(matches!(branch.curve, Curve::Nurbs(_)));
            let range = (branch.t0, branch.t1);
            let (x, _) = covered_as_sampled(&contact, &branch.curve, (0.5, 2.0), range, None);
            assert!(x.points.iter().all(|p| p.contact == Contact::Transversal), "{x:?}");
            crossings.extend(x.points.iter().map(|p| p.t));
            scans_alike(&contact, (0.5, 2.0), &branch.curve, range);
            scans_alike(&branch.curve, range, &contact, (0.5, 2.0));
        }
        // The loop is traced as two branches that each cross the line once, on the sphere on either side of its
        // centre.
        assert_eq!(crossings.len(), 2, "{crossings:?}");
        for t in &crossings {
            assert!((contact.eval(*t).dist(centre) - 0.4).abs() <= TOL, "{t}");
        }
        assert!(crossings[0] < 1.2 && crossings[1] > 1.2, "{crossings:?}");
    }

    /// A line down a cone of radius 1 and half angle 30° from v = 3, v = 3 − t, ending at the apex at t = 5.
    fn down_a_cone() -> Curve {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cone = Surface::Cone(pm_geometry::Cone::new(frame, 1.0, std::f64::consts::FRAC_PI_6));
        let line = pm_geometry::PCurve::Line2(pm_geometry::Line2::new(Vec2::new(0.5, 3.0), Vec2::new(0.0, -1.0)));
        Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(cone, line)))
    }

    /// The pair of `a` and `b` over [0, 4] in the plane, with the tolerance of the tests.
    fn pair<'c>(a: &'c Curve, b: &'c Curve) -> Pair<'c> {
        Pair {
            a,
            b,
            t0: 0.0,
            t1: 4.0,
            s0: 0.0,
            s1: 4.0,
            tol: TOL,
            plane: None,
            beyond: [&nothing_beyond; 2],
            zones: &[],
        }
    }

    /// The control points of `bent_cubic` turned about the point of the curve at t by `angle` in the plane of `frame()`.
    fn bent_cubic_turned(t: f64, angle: f64) -> (Curve, Curve) {
        let a = bent_cubic(Vec3::ZERO);
        let (centre, normal) = (a.eval(t), frame().z());
        let turn = |p: Vec3| {
            let d = p - centre;
            centre + d * cos(angle) + normal.cross(d) * sin(angle) + normal * (normal.dot(d) * (1.0 - cos(angle)))
        };
        let turned = cubic_through(
            [(0.0, 0.0), (1.0, 0.3), (2.0, 0.0), (3.0, -0.4), (4.0, 0.0)]
                .iter()
                .map(|&(x, y)| turn(at(x, y)))
                .collect(),
        );
        (a, turned)
    }

    #[test]
    fn where_the_tangents_part_beyond_the_curvatures_the_walk_of_the_probe_finds_a_crossing() {
        let mut certified = 0;
        for t in [0.7, 1.9, 2.5, 3.3] {
            for angle in [3e-7, 1e-5, 1e-4, 1e-3, 1e-2, 0.1, 0.5, 1.5] {
                let (a, b) = bent_cubic_turned(t, angle);
                let pair = pair(&a, &b);
                if pair.parts_by_first_order(t, t) {
                    certified += 1;
                    assert_eq!(pair.walk(t, t).contact, Contact::Transversal, "t {t}, angle {angle}");
                }
            }
        }
        // The angles from a thousandth on are far beyond what the curvatures of the curves leave open.
        assert!(certified >= 4 * 5, "{certified} of 32 certified");
    }

    #[test]
    fn curves_that_touch_or_part_within_their_curvatures_are_left_to_the_walk() {
        // Two equal bends touching at their points: the angle zero.
        let (a, b) = bent_cubic_turned(1.9, 0.0);
        assert!(!pair(&a, &b).parts_by_first_order(1.9, 1.9));
        // A circle and a line tangent to it: the curvature is that of the circle, the angle zero.
        let (c, l) = (circle(0.0, 0.0, 2.0), line(at(2.0, 0.0), dir(0.0, 1.0)));
        assert!(!pair(&c, &l).parts_by_first_order(0.0, 0.0));
        // The same line across the circle at a right angle: certified.
        let across = line(at(2.0, 0.0), dir(1.0, 0.0));
        assert!(pair(&c, &across).parts_by_first_order(0.0, 0.0));
    }

    #[test]
    fn a_probe_stops_where_the_curve_ends_and_follows_it_up_to_its_reach_otherwise() {
        let c = down_a_cone();
        let near = local_range(&c, 1.0, 2.0);
        assert!(
            near.holds(3.0) && near.holds(-1.0),
            "the reach ends the window, included: {near:?}"
        );
        let far = local_range(&c, 4.0, 3.0);
        assert!(
            far.holds(4.9) && !far.holds(5.0) && !far.holds(6.0),
            "the apex ends the curve: {far:?}"
        );
        assert!(far.holds(1.0), "{far:?}");
    }

    #[test]
    fn a_probe_on_a_closed_curve_stops_short_of_half_its_period() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let c = Curve::Circle(Circle::new(frame, 2.0));
        let half = std::f64::consts::PI;
        let wide = local_range(&c, 1.0, 10.0);
        assert!(!wide.holds(1.0 + half) && wide.holds(1.0 + half - 1e-9), "{wide:?}");
        let narrow = local_range(&c, 1.0, 0.5);
        assert!(narrow.holds(1.5) && !narrow.holds(1.6), "{narrow:?}");
    }

    /// The number of samples of the dense scan against which [`closest_approach`] is tested: fine enough that the
    /// nearest sample lies within 10⁻⁶ of the closest approach of the curves of the tests (a few units long).
    const DENSE_SAMPLES: u32 = 20_000;

    /// The smallest distance of `a` over `ta` from `b` over `sb` by a projection of every one of [`DENSE_SAMPLES`]
    /// points of `a`: the general case of which the scan is the optimization.
    fn densely_closest(a: &Curve, (t0, t1): (f64, f64), b: &Curve, (s0, s1): (f64, f64)) -> f64 {
        (0..=DENSE_SAMPLES)
            .map(|k| t0 + (t1 - t0) * f64::from(k) / f64::from(DENSE_SAMPLES))
            .map(|t| project(b, a.eval(t), s0, s1).1)
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn of_several_meetings_the_one_next_to_where_the_curves_come_from_is_taken() {
        // A line through a circle of radius 2 along x: they meet at x = −2 and x = 2. From either side the one there,
        // where the closest approach takes whichever is the more exact.
        let ring = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            2.0,
        ));
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        for (from, turn) in [(-2.4, 3.0), (2.4, 0.2), (1.0, 0.9)] {
            let (t, s, d) = meeting_near(&line, (-3.0, 3.0), &ring, (-0.5, 5.5), 1e-6, (from, turn))
                .expect("values")
                .expect("they meet");
            let expected = if from < 0.0 { -2.0 } else { 2.0 };
            assert!(
                (t - expected).abs() < 1e-6 && d < 1e-6,
                "from {from}: {t} at the distance {d}"
            );
            assert!(line.eval(t).dist(ring.eval(s)) < 1e-6);
        }
        let beside = Curve::Line(Line::new(Vec3::new(0.0, 3.0, 0.0), Vec3::X));
        assert_eq!(
            meeting_near(&beside, (-3.0, 3.0), &ring, (0.0, TAU), 0.5, (0.0, 1.5)),
            Ok(None)
        );
    }

    #[test]
    fn a_line_beside_a_circle_comes_closest_where_the_radius_is_perpendicular_to_it() {
        let ring = circle(0.0, 0.0, 1.0);
        let beside = line(at(0.0, 1.5), dir(1.0, 0.0));
        let (t, s, d) = closest_approach(&beside, (-3.0, 3.0), &ring, (0.0, TAU), 1.0)
            .expect("no failure")
            .expect("half a unit apart");
        assert!(
            t.abs() < 1e-9 && (s - FRAC_PI_2).abs() < 1e-9 && (d - 0.5).abs() < 1e-12,
            "{t}, {s}, {d}"
        );
        assert_eq!(
            closest_approach(&beside, (-3.0, 3.0), &ring, (0.0, TAU), 0.4),
            Ok(None),
            "farther apart than the reach"
        );
        let dense = densely_closest(&beside, (-3.0, 3.0), &ring, (0.0, TAU));
        assert!(d <= dense && dense - d < 1e-6, "{d} against {dense}");
    }

    #[test]
    fn a_line_through_a_circle_comes_closest_where_it_crosses_it() {
        let ring = circle(0.0, 0.0, 1.0);
        let through = line(at(-3.0, 0.5), dir(1.0, 0.0));
        let (t, _, d) = closest_approach(&through, (0.0, 6.0), &ring, (0.0, TAU), 1.0)
            .expect("no failure")
            .expect("they cross");
        assert!(d < 1e-9, "{d}");
        let x = sqrt(1.0 - 0.25);
        assert!(
            (t - (3.0 - x)).abs() < 1e-6 || (t - (3.0 + x)).abs() < 1e-6,
            "at a crossing: {t}"
        );
    }

    #[test]
    fn of_two_local_minima_the_closest_approach_is_the_smaller() {
        // An ellipse of semi-axes 3 and 1 inside a circle of radius 3.5 about (0.1, 0): the distance has a minimum
        // at each end of the major axis, 0.6 at (3, 0) and 0.4 at (−3, 0).
        let oval = ellipse(0.0, 0.0, 3.0, 1.0);
        let ring = circle(0.1, 0.0, 3.5);
        let (t, _, d) = closest_approach(&oval, (0.0, TAU), &ring, (0.0, TAU), 1.0)
            .expect("no failure")
            .expect("within the reach");
        assert!((t - PI).abs() < 1e-6 && (d - 0.4).abs() < 1e-9, "{t}, {d}");
        let dense = densely_closest(&oval, (0.0, TAU), &ring, (0.0, TAU));
        assert!(d <= dense && dense - d < 1e-6, "{d} against {dense}");
    }

    /// What continues the data of a straight curve in the plane of `frame()` beyond its end at the parameter `at`:
    /// straight on from the point `from` in the direction `along`, as data that end where each piece was asked to.
    #[derive(Debug)]
    struct StraightOn {
        at: f64,
        from: Vec3,
        along: Vec3,
    }

    impl Continuation for StraightOn {
        fn beyond(
            &self,
            from: Option<&CurveContinuation>,
            end: usize,
            target: f64,
        ) -> Result<CurveContinuation, DomainLimit> {
            assert_eq!(end, 1, "the data end at their end");
            let start = from.map_or(self.at, |piece| data_range(&piece.curve).1);
            let origin = self.from - self.along * self.at;
            let limits = [DomainLimit::EndOfData; 2];
            let curve = pm_geometry::test_support::straight_data(origin, self.along, (start, target), limits);
            // A contact follows the curve in space; its curves on surfaces are not asked for.
            let unused = PCurve::Line2(pm_geometry::Line2::new(Vec2::ZERO, Vec2::X));
            Ok(CurveContinuation {
                curve: Curve::Nurbs(Arc::new(curve)),
                pcurves: [unused.clone(), unused],
            })
        }

        fn extended(&self, _: &CurveContinuation, _: usize, _: f64) -> Result<CurveContinuation, DomainLimit> {
            unreachable!("a contact asks for the pieces beyond the data")
        }
    }

    #[test]
    fn the_contact_of_two_curves_at_the_end_of_the_data_of_one_follows_what_continues_it() {
        // Data along the first axis that end at the origin, and a line through the origin that rises slowly: before
        // the origin the line runs below the data. Alone the data end there, and the point counts as a crossing.
        // Continued straight on, the data are crossed by the line; continued at 45° upwards, they stay above the
        // line beyond the origin as well, and the line touches them. The same with the curves in the other order.
        let length = 2.0;
        let limits = [DomainLimit::EndOfData; 2];
        let along = dir(1.0, 0.0);
        let data = pm_geometry::test_support::straight_data(at(-length, 0.0), along, (0.0, length), limits);
        let data = Curve::Nurbs(Arc::new(data));
        let rising = line(at(0.0, 0.0), dir(1.0, 0.3));
        let continued = |along: Vec3| -> Arc<dyn Continuation> {
            Arc::new(StraightOn {
                at: length,
                from: at(0.0, 0.0),
                along,
            })
        };
        let contact = |beyond: Beyond<'_>| {
            let x = intersect_curve_knowing(
                &rising,
                &data,
                (-1.0, 1.0),
                (0.0, length),
                TOL,
                [&nothing_beyond, beyond],
                &[],
            )
            .expect("converges");
            assert_eq!(x.points.len(), 1, "the end of the data on the line");
            let reverse = intersect_curve_knowing(
                &data,
                &rising,
                (0.0, length),
                (-1.0, 1.0),
                TOL,
                [beyond, &nothing_beyond],
                &[],
            )
            .expect("converges");
            assert_eq!(reverse.points.len(), 1, "the end of the data on the line");
            assert_eq!(reverse.points[0].contact, x.points[0].contact, "in either order");
            x.points[0].contact
        };
        assert_eq!(contact(&nothing_beyond), Contact::Transversal);
        let on = continued(along);
        assert_eq!(contact(&|| Some(on.clone())), Contact::Transversal);
        let upwards = continued(dir(1.0, 1.0));
        assert_eq!(contact(&|| Some(upwards.clone())), Contact::Tangential);
    }

    #[test]
    fn the_check_across_the_seam_takes_the_first_point_a_period_later_in_either_order() {
        // A closed spline through five points over [0.25, 1.75] periods and the secant through its points at 0.3 and
        // 0.6 periods. With the first crossing at 0.3 and the last at 1.6 periods, the first a period later (1.3) lies
        // before the last: they are two crossings, the curves part between them, and both stay.
        let points = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(4.0, 1.0, 0.0),
            Vec3::new(6.0, 5.0, 0.0),
            Vec3::new(2.0, 7.0, 0.0),
            Vec3::new(-1.0, 3.0, 0.0),
        ];
        let mut chain = points.to_vec();
        chain.push(points[0]);
        let nodes = pm_geometry::centripetal_nodes(&chain);
        let spline = Curve::Nurbs(Arc::new(
            pm_geometry::NurbsCurve::interpolating(&nodes, &points, pm_geometry::CubicEnds::Closed).expect("regular"),
        ));
        let period = spline.period().expect("a closed spline");
        let (p, q) = (spline.eval(0.3 * period), spline.eval(0.6 * period));
        let length = p.dist(q);
        let line = Curve::Line(Line::new(p, (q - p).normalized().expect("apart")));
        let pair = Pair {
            a: &spline,
            b: &line,
            t0: 0.25 * period,
            t1: 1.75 * period,
            s0: -1.0,
            s1: length + 1.0,
            tol: TOL,
            plane: None,
            beyond: [&nothing_beyond; 2],
            zones: &[],
        };
        let found = vec![
            pair.point((0.3 * period, 0.0), Contact::Transversal),
            pair.point((1.6 * period, length), Contact::Transversal),
        ];
        let joined = pair.join_shallow(found);
        let at: Vec<f64> = joined.iter().map(|point| point.t / period).collect();
        assert_eq!(at, [0.3, 1.6]);
    }

    /// A cubic in the plane of `frame()` through the control points (a, b) given.
    fn cubic_in_plane(points: [(f64, f64); 4]) -> Curve {
        let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
        let points = points.iter().map(|&(a, b)| at(a, b)).collect();
        Curve::Nurbs(Arc::new(Nurbs::new(knots, points, vec![1.0; 4]).expect("a curve")))
    }

    #[test]
    fn a_curve_crosses_itself_where_its_loop_closes_and_nowhere_else() {
        // A loop: the control points cross over, the curve is symmetric to t = 1/2 in its height.
        let looped = cubic_in_plane([(0.0, 0.0), (4.0, 2.0), (-1.0, 2.0), (3.0, 0.0)]);
        for normal in [Some(frame().z()), None] {
            let x = looped
                .self_crossings((0.0, 1.0), false, TOL, normal)
                .expect("converges");
            assert_eq!(x.points.len(), 1, "{normal:?}");
            assert!(x.overlaps.is_empty());
            let p = x.points[0];
            assert!(p.t < p.s);
            assert!((p.t + p.s - 1.0).abs() < 1e-9, "symmetric: {p:?}");
            assert_eq!(p.contact, Contact::Transversal);
            assert!(looped.eval(p.t).dist(looped.eval(p.s)) < TOL);
            // The same over a range that ends before the loop closes: nothing.
            let open = looped
                .self_crossings((0.0, p.s - 0.05), false, TOL, normal)
                .expect("converges");
            assert!(open.points.is_empty());
        }
        // A bow without a loop meets itself nowhere.
        let bow = cubic_in_plane([(0.0, 0.0), (1.0, 2.0), (2.0, 2.0), (3.0, 0.0)]);
        assert!(
            bow.self_crossings((0.0, 1.0), false, TOL, Some(frame().z()))
                .expect("converges")
                .points
                .is_empty()
        );
    }

    #[test]
    fn two_neighbours_run_forward_together_where_their_cones_fit_into_one_that_runs_forward() {
        // Cones of 0.4 about axes 1 apart lie within 0.9 of their middle, below 80° (1.40); axes 2.5 apart reach 1.65.
        let x = NormalCone::new(Vec3::X, 0.4);
        let turned =
            |angle: f64| NormalCone::new(Vec3::new(pm_numerics::cos(angle), pm_numerics::sin(angle), 0.0), 0.4);
        assert!(run_forward_together(&x, &turned(1.0)));
        assert!(!run_forward_together(&x, &turned(2.5)));
        // A piece that turns by a right angle on its own runs forward with nothing.
        assert!(!run_forward_together(&NormalCone::new(Vec3::X, PI / 2.0), &x));
        // Against the general way: wherever two neighbouring pieces of a bow, a loop or a closed curve run forward
        // together, their intersection is their joint alone; across the turn of the loop they do not.
        let curves = [
            cubic_in_plane([(0.0, 0.0), (1.0, 2.0), (2.0, 2.0), (3.0, 0.0)]),
            cubic_in_plane([(0.0, 0.0), (4.0, 2.0), (-1.0, 2.0), (3.0, 0.0)]),
            cubic_in_plane([(0.0, 0.0), (4.0, 3.0), (-4.0, 3.0), (0.0, 0.0)]),
        ];
        let mut forward = 0;
        let mut not = 0;
        for (curve, pieces) in curves.iter().flat_map(|c| [2, 4, 8].map(|n| (c, n))) {
            for k in 0..pieces - 1 {
                let at = |i: usize| i as f64 / pieces as f64;
                let (first, second) = ((at(k), at(k + 1)), (at(k + 1), at(k + 2)));
                let cones = (
                    curve.tangent_cone(first.0, first.1),
                    curve.tangent_cone(second.0, second.1),
                );
                if !run_forward_together(&cones.0, &cones.1) {
                    not += 1;
                    continue;
                }
                forward += 1;
                let x = super::intersect(curve, curve, first, second, TOL, super::Asked::default()).expect("converges");
                assert!(x.overlaps.is_empty(), "{x:?}");
                for point in &x.points {
                    assert!(
                        (point.t - first.1).abs() < 1e-9 && (point.s - second.0).abs() < 1e-9,
                        "{point:?}"
                    );
                }
            }
        }
        assert!(forward > 0 && not > 0, "both cases occur: {forward} forward, {not} not");
    }

    #[test]
    fn a_closed_curve_meets_itself_at_its_ends_only_as_its_joint() {
        // A closed cubic: first and last control point the same.
        let closed = cubic_in_plane([(0.0, 0.0), (4.0, 3.0), (-4.0, 3.0), (0.0, 0.0)]);
        let x = closed
            .self_crossings((0.0, 1.0), true, TOL, Some(frame().z()))
            .expect("converges");
        assert!(x.points.is_empty(), "{x:?}");
        // Not known as closed, its ends are a point where it meets itself.
        let x = closed
            .self_crossings((0.0, 1.0), false, TOL, Some(frame().z()))
            .expect("converges");
        assert_eq!(x.points.len(), 1);
        assert!(x.points[0].t < 1e-9 && x.points[0].s > 1.0 - 1e-9, "{x:?}");
    }

    /// The quadratic from (0, 2) down and back up to (0, 71) in the plane z = 0, whose apex lies `aside` of the line
    /// between them: it turns at t = 2/7 and comes back to its start at t = 4/7.
    fn fold(aside: f64) -> Curve {
        let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots of one span"));
        let points = [(0.0, 2.0), (aside, -44.0), (0.0, 71.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
        Curve::Nurbs(Arc::new(
            Nurbs::new(knots, points.to_vec(), Vec::new()).expect("regular while the apex lies aside"),
        ))
    }

    #[test]
    fn a_line_across_a_sharp_turn_crosses_both_of_its_sides_however_close_they_lie() {
        // The turn at t = 2/7 lies at y = −78/7; the sides across a height above it are 1.7 · aside · |t − 2/7| apart.
        for (aside, above) in [4e-5, 1e-4, 1e-3]
            .into_iter()
            .flat_map(|w| [1e-3, 0.1, 5.0, 13.0].map(|h| (w, h)))
        {
            let line = Curve::Line(Line::new(Vec3::new(-1.0, above - 78.0 / 7.0, 0.0), Vec3::X));
            let curve = fold(aside);
            let ranges = [(0.0, 10.0), (0.0, 1.0)];
            for normal in [Some(Vec3::Z), None] {
                let x = match normal {
                    Some(n) => line.intersect_curve_in_plane(&curve, ranges[0], ranges[1], TOL, n),
                    None => line.intersect_curve(&curve, 0.0, 10.0, 0.0, 1.0, TOL),
                }
                .expect("converges");
                assert_eq!(x.points.len(), 2, "{aside} {above} {normal:?}: {x:?}");
                let turn_between = (x.points[0].s - 2.0 / 7.0) * (x.points[1].s - 2.0 / 7.0) < 0.0;
                assert!(
                    turn_between && x.overlaps.is_empty(),
                    "{aside} {above} {normal:?}: {x:?}"
                );
                assert!(x.points.iter().all(|p| p.contact == Contact::Transversal), "{x:?}");
            }
        }
    }

    #[test]
    fn a_helix_meets_itself_nowhere_and_neither_does_the_curve_fitted_to_it() {
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        // On a cylinder and on a cone that narrows; the closed form against the general case, a curve without one.
        for taper in [0.0, -0.1] {
            let helix = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::helix(
                &axis, 20.0, 6.0, 3.0, false, taper,
            )));
            let (fitted, _) = pm_geometry::NurbsCurve::fit(
                vec![0.0, 0.5, 1.0],
                |t| Ok(helix.eval(t)),
                |_, fitted, exact| fitted.dist(exact),
            )
            .expect("a helix fits");
            for curve in [helix, Curve::Nurbs(Arc::new(fitted))] {
                let found = curve.self_crossings((0.0, 1.0), false, TOL, None);
                assert_eq!(found, Ok(CurveIntersection::default()), "{taper}: {curve}");
            }
        }
    }

    #[test]
    fn a_curve_that_runs_back_along_itself_within_the_tolerance_lies_on_itself_as_far_as_its_end() {
        // The sides of the turn are at most 0.49 times as far apart as the apex lies aside.
        for aside in [4e-11, 1e-9, 1e-6, 1e-5, 2e-5] {
            for normal in [Some(Vec3::Z), None] {
                let x = fold(aside)
                    .self_crossings((0.0, 1.0), false, TOL, normal)
                    .expect("converges");
                assert!(x.points.is_empty(), "{aside}: {x:?}");
                assert_eq!(x.overlaps.len(), 1, "{aside}: {x:?}");
                let CurveOverlap {
                    t0,
                    t1,
                    s0,
                    s1,
                    same_direction,
                    ..
                } = x.overlaps[0];
                assert!(!same_direction);
                for (found, expected) in [(t0, 0.0), (s0, 4.0 / 7.0)] {
                    assert!((found - expected).abs() < 1e-6, "{aside}: {x:?}");
                }
                // The curve nearly stands in the turn, where a length below the tolerance is a long way in the
                // parameter.
                let turn = fold(aside).eval(2.0 / 7.0);
                for found in [t1, s1] {
                    assert!(fold(aside).eval(found).dist(turn) < TOL, "{aside}: {x:?}");
                }
            }
        }
    }

    #[test]
    fn the_sides_of_a_turn_sharper_than_the_tolerance_are_no_place_where_a_curve_meets_itself() {
        // From the turn on the sides part, and are apart by more than the tolerance where the curve comes back to its
        // start.
        for aside in [3e-5, 1e-4, 1e-3, 1e-2, 1.0] {
            let x = fold(aside).self_crossings((0.0, 1.0), false, TOL, Some(Vec3::Z));
            assert_eq!(x, Ok(CurveIntersection::default()), "{aside}");
        }
        // The arc of a pointed conic, which turns about a radius of 7·10⁻⁷ mm.
        let pointed = conic(
            [(0.0, 0.0), (5.0, 80.0), (0.1, 0.0)].map(|(x, y)| Vec2::new(x, y)),
            0.98,
        );
        let x = pointed.self_crossings((0.0, 1.0), false, TOL, Some(Vec3::Z));
        assert_eq!(x, Ok(CurveIntersection::default()));
        // Closed curves of 20 mm by a few thousandths, with a turn at both ends, one of them in the joint or not.
        let around = [(-10.0, 0.0), (0.0, 1.0), (10.0, 0.0), (0.0, -1.0)];
        for (first, height) in (0..4).flat_map(|first| [2e-3, 1e-2].map(|height| (first, height))) {
            let points: Vec<Vec3> = (0..4)
                .map(|i| around[(first + i) % 4])
                .map(|(x, y)| Vec3::new(x, y * height, 0.0))
                .collect();
            let chain: Vec<Vec3> = points.iter().chain(&points[..1]).copied().collect();
            let nodes = pm_geometry::centripetal_nodes(&chain);
            let closed = pm_geometry::NurbsCurve::interpolating(&nodes, &points, pm_geometry::CubicEnds::Closed);
            let closed = Curve::Nurbs(Arc::new(closed.expect("regular")));
            let period = closed.period().expect("a closed spline");
            let x = closed.self_crossings((0.0, period), true, TOL, Some(Vec3::Z));
            assert_eq!(x, Ok(CurveIntersection::default()), "{first} {height}");
        }
    }

    /// The arc of a conic with the control points `points`, the ends and the apex between them, whose middle point lies
    /// at the share `rho` of the way from the chord to the apex.
    fn conic(points: [Vec2; 3], rho: f64) -> Curve {
        let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots of one span"));
        let points = points.map(|p| p.with_z(0.0)).to_vec();
        Curve::Nurbs(Arc::new(
            Nurbs::new(knots, points, vec![1.0, rho / (1.0 - rho), 1.0]).expect("a conic"),
        ))
    }

    /// How often the arc of the conic of `points` and `rho` is crossed by `other` over [0, 1], from the changes of the
    /// sign of its equation b² − 4ω²·a·c between places that follow each other closely, with a, b and c the shares of
    /// the start, the apex and the end in a point, all positive on the arc alone. None where the count is not sure: a
    /// crossing at an end of one of them, or a touch.
    fn crossings_by_equation(points: [Vec2; 3], rho: f64, other: &Curve) -> Option<usize> {
        const STEPS: usize = 20_000;
        let [start, apex, end] = points;
        let whole = (apex - start).cross(end - start);
        let weight = 2.0 * rho / (1.0 - rho);
        let shares = |s: f64| {
            let p = other.eval(s).xy();
            let of = |u: Vec2, v: Vec2| (u - p).cross(v - p) / whole;
            [of(apex, end), of(end, start), of(start, apex)]
        };
        let value = |s: f64| {
            let [a, b, c] = shares(s);
            b * b - weight * weight * a * c
        };
        let at = |i: usize| i as f64 / STEPS as f64;
        let values: Vec<f64> = (0..=STEPS).map(|i| value(at(i))).collect();
        let mut count = 0;
        for i in 0..STEPS {
            if values[i] * values[i + 1] > 0.0 {
                // A least size of the equation next to zero between places of one side: a touch or two crossings.
                let is_least = i > 0 && values[i].abs() < values[i - 1].abs().min(values[i + 1].abs());
                if is_least && values[i].abs() < 1e-4 {
                    return None;
                }
                continue;
            }
            let (mut lo, mut hi) = (at(i), at(i + 1));
            for _ in 0..50 {
                let middle = (lo + hi) / 2.0;
                if value(middle) * values[i] > 0.0 {
                    lo = middle;
                } else {
                    hi = middle;
                }
            }
            let [a, b, c] = shares(lo);
            let is_at_an_end = a.min(c).abs() < 1e-9 || !(1e-6..1.0 - 1e-6).contains(&lo);
            if is_at_an_end {
                return None;
            }
            count += usize::from(a > 0.0 && b > 0.0 && c > 0.0);
        }
        Some(count)
    }

    #[test]
    fn two_conics_in_a_plane_meet_in_every_crossing_however_sharp_they_are() {
        // Every second pair is a conic and its image at a line through it, which meet twice on the line, close to the
        // other two crossings at a sharp tip.
        const PAIRS: usize = 4000;
        // Twice the area of a triangle, in mm², below which the pair is left out: the equation the crossings are
        // counted by divides by it.
        const FLAT: f64 = 0.5;
        let mut random = pm_numerics::SplitMix64::new(3);
        let (mut counted, mut wrong) = ([0; 5], Vec::new());
        for pair in 0..PAIRS {
            let mut place = || Vec2::new(random.between(-20.0, 20.0), random.between(-20.0, 20.0));
            let mut points = [place(), place(), place()];
            let mut others = [place(), place(), place()];
            let mut rho = random.between(0.05, 0.98);
            let mut other_rho = random.between(0.05, 0.98);
            if pair % 2 == 1 {
                let x = random.between(-10.0, 10.0);
                (others, other_rho) = (points.map(|p| Vec2::new(2.0 * x - p.x, p.y)), rho);
            }
            if pair % 4 == 3 {
                (points, others, rho, other_rho) = (others, points, other_rho, rho);
            }
            let is_flat = |[start, apex, end]: [Vec2; 3]| (apex - start).cross(end - start).abs() < FLAT;
            if is_flat(points) || is_flat(others) {
                continue;
            }
            let (a, b) = (conic(points, rho), conic(others, other_rho));
            let Some(count) = crossings_by_equation(points, rho, &b) else {
                continue;
            };
            counted[count] += 1;
            let x = a
                .intersect_curve_in_plane(&b, (0.0, 1.0), (0.0, 1.0), TOL, Vec3::Z)
                .expect("converges");
            if x.points.len() != count {
                wrong.push((pair, rho, other_rho, count, x.points.len()));
            }
        }
        assert!(
            counted.iter().all(|&n| n > 10),
            "every number of crossings occurs: {counted:?}"
        );
        assert!(
            wrong.is_empty(),
            "{} of {counted:?}: {:?}",
            wrong.len(),
            &wrong[..wrong.len().min(12)]
        );
    }

    #[test]
    fn a_line_across_a_needle_ends_on_the_side_it_began_on_wherever_it_meets_it() {
        // Conics 5 mm long whose legs begin from 0.1 µm to 0.1 mm apart, and lines across them near their tips: both
        // ends of a line lie outside of the needle, so that crossings alone come in pairs. Where both legs lie within
        // the tolerance of each other, it meets them once and touches them.
        const NEEDLES: usize = 2000;
        const LENGTH: f64 = 5.0;
        const REACH: f64 = 1.0;
        let mut random = pm_numerics::SplitMix64::new(11);
        let (mut found, mut wrong) = ([0; 3], Vec::new());
        for needle in 0..NEEDLES {
            let decades =
                |random: &mut pm_numerics::SplitMix64, from, to| pm_numerics::pow(10.0, random.between(from, to));
            let width = decades(&mut random, -7.0, -1.0);
            let tip = Vec2::new(0.0, LENGTH);
            let rho = random.between(0.3, 0.9);
            let skew = random.between(-3.0, 3.0) * width;
            let points = [Vec2::new(-width / 2.0, skew), tip, Vec2::new(width / 2.0, -skew)];
            let b = conic(points, rho);
            // The farthest place of the curve along the needle, and a place behind it.
            let height = |s: f64| b.eval(s).y;
            let s = (0..=1000)
                .map(|k| k as f64 / 1000.0)
                .max_by(|&x, &y| height(x).total_cmp(&height(y)));
            let top = b.eval(s.expect("places")).xy();
            let at = top - Vec2::new(0.0, decades(&mut random, -7.0, -2.0));
            let angle = random.between(-0.7, 0.7);
            let along = Vec2::new(pm_numerics::cos(angle), pm_numerics::sin(angle));
            let a = Curve::Line(Line::new((at - along * REACH).with_z(0.0), along.with_z(0.0)));
            let x = a
                .intersect_curve_in_plane(&b, (0.0, 2.0 * REACH), (0.0, 1.0), TOL, Vec3::Z)
                .expect("converges");
            found[x.points.len().min(2)] += 1;
            let is_crossed = x.points.iter().all(|p| p.contact == Contact::Transversal);
            if is_crossed && x.points.len() % 2 == 1 || !x.overlaps.is_empty() {
                wrong.push((needle, width, top.y - at.y, x));
            }
        }
        assert!(
            found[0] == 0 && found[1] > 10 && found[2] > 10,
            "never, once and twice: {found:?}"
        );
        assert!(
            wrong.is_empty(),
            "{} of {found:?}: {:?}",
            wrong.len(),
            &wrong[..wrong.len().min(6)]
        );
    }

    #[test]
    fn lines_circles_and_ellipses_never_meet_themselves_within_a_period() {
        let line = Curve::Line(Line::new(at(0.0, 0.0), dir(1.0, 0.5)));
        let circle = Curve::Circle(Circle::new(frame(), 2.0));
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        for (curve, range) in [(line, (-5.0, 5.0)), (circle, (0.0, TAU)), (ellipse, (0.5, 0.5 + TAU))] {
            let x = curve
                .self_crossings(range, false, TOL, Some(frame().z()))
                .expect("closed form");
            assert_eq!(x, CurveIntersection::default());
        }
    }

    #[test]
    fn a_range_longer_than_the_period_lies_on_itself_over_what_it_runs_through_again() {
        let circle = Curve::Circle(Circle::new(frame(), 2.0));
        let whole = circle.self_crossings((0.5, 0.5 + TAU), true, TOL, Some(frame().z()));
        assert_eq!(whole, Ok(CurveIntersection::default()));
        let x = circle
            .self_crossings((0.5, TAU + 1.0), false, TOL, Some(frame().z()))
            .expect("known without a search");
        assert!(x.points.is_empty());
        let [again] = x.overlaps[..] else {
            panic!("{x:?}");
        };
        assert!((again.t0, again.s1) == (0.5, TAU + 1.0) && again.same_direction);
        assert!((again.t1 - 1.0).abs() < 1e-12 && (again.s0 - 0.5 - TAU).abs() < 1e-12);
    }
}
