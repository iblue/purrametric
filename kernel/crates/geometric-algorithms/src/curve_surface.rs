//! The intersection of a curve with a surface: points where the curve pierces or touches the surface and sections
//! where it lies on it, decided with a tolerance.
//!
//! Closed forms: a line or a conic against a plane (the height of the curve is linear or a sinusoid of its
//! parameter), a line against a cylinder (a quadratic), a circle against a cylinder or a curve against an extrusion
//! when it lies in a plane perpendicular to their direction, or a line along it: then the curve meets the cross
//! section of the surface in that plane, a curve × curve problem; a circle about the axis of a cylinder, a cone, a
//! sphere or a torus, which keeps its distance from the surface; an ellipse that is an oblique plane section of a cylinder, which lies on
//! it; and a line or a conic against a cone, a sphere or a torus when it lies
//! in a plane through the axis: then it meets the surface where it meets the profiles of the surface in that plane,
//! again curve × curve. Every other position of a line or a conic against a cylinder, a cone, a sphere or a torus with
//! R > r by the monotone pieces of the signed distance along the curve, between the roots of a polynomial in its
//! parameter (see [`monotone`]): the closed form of the general position, against which the special ones above are
//! tested as well. The closed forms
//! decide by depth as the closed forms of two curves: a curve that cuts the surface less deeply than the tolerance
//! touches it once where it comes closest, deeper it pierces it. Every other pair by the general way: the signed distance of the curve from the surface at the start
//! values of the curve, made denser where the normal at the foot turns ([`FOOT_TURN`]); a sign change is a piercing point (the root refined by the safeguarded root search); an
//! extremum of the signed distance towards the surface between two start values of the same sign is a touch where it
//! lies within the tolerance and two piercings, one on each side of it, where it lies beyond the surface (so that two
//! piercings closer together than the start values are not lost); and points between which the curve stays within
//! the tolerance are joined into one touch. The closed forms are optimizations that give the same within the
//! tolerance and are tested against the general way.
//!
//! **Sections** have their curve in the parameter plane exactly where a closed form has it: a curve in a plane on the
//! plane, a line along a cylinder or an extrusion as a line of constant u, the cross section itself and a circle about
//! the axis of a surface of revolution as a line of constant v, a profile (a circle of the tube, half a meridian, a
//! generator) as a line of constant u, an oblique plane section of a cylinder as its sinusoid. Every other section
//! (one the general way finds, a conic within the tolerance of a plane but not within the linear resolution, which the
//! exact conversion needs, an overlap of a curve with a cross section of another type) gets its curve in the parameter
//! plane fitted with the same parameter ([`crate::GeometricAlgorithmsCurve::pcurve_on`]), and its deviation is the
//! largest distance of the curve from the image of the fit, so that the fit counts against the tolerance; on a surface
//! without an inverse in closed form the fit follows the feet of the points, sought by Newton from the foot before
//! (also on an extrusion and a blend surface, see [`crate::create::Inverse::at`]).
//!
//! **The band** ([`band`]): a curve with Taylor pieces against a surface with a signed distance d (plane, cylinder,
//! cone, sphere, torus with R > r) takes, where no closed form applies, the band {|d ∘ C| ≤ τ} in one dimension,
//! decided by enclosures of d ∘ C over the pieces of the curve: a crossing of the band is a point `Transversal`, a part
//! with borders of one sign over which the second derivative is proven not to vanish a point `Tangential` at the
//! extremum, and any other part (also one that does not reach over the whole range) a section. The probes below are the
//! general way of every other pair: a curve without Taylor pieces (an intersection curve) and a surface without a
//! signed distance (a NURBS, procedural or blend surface, on its patches where they apply).
//!
//! **A section of the probes** is where the curve lies on the surface. Over the whole range: the curve comes within the
//! tolerance of the whole surface (unbounded by `uv`, as sections are not clipped) at every start value. Over a part
//! of it: the band, where the curve is within the tolerance of the surface over `uv`, falls into parts, and a part is
//! decided by what the curve does against the surface inside it, not by how it ends ([`Job::parts_of_touches`]). It
//! crosses the surface (the borders of the part, where the distance reaches the tolerance, lie on opposite sides), it
//! runs through (the distance leads one way at every place where the curve faces the surface), it bends against the
//! surface (the normal curvatures differ with one sign at every such place), or it lies on it: the first is points as
//! a piercing, a shallow cut of a conic that is not parallel to a plane a touch where the curve comes closest, as the
//! closed forms decide it, the second the points as found, the third one touch, the last a section from border to
//! border. A border lies on a side of the surface or beyond the rim of its range, where the foot of the point is held
//! on the rim and the distance is that from the rim; there the section ends where the curve has left the rim by the
//! tolerance, and a part whose every place is held on the rim keeps its point, the touch of the rim of a curve that
//! passes it. The range of a closed curve has no end: a part reaching its seam goes on beyond it, a section on each
//! side. A part that reaches the end of the range of an open curve keeps its point: the rule at an end of the range is
//! that of the band, which the closed forms follow ([`Job::with_ends`]), still open for the probes.
//!
//! **Not clipped:** points whose foot lies outside the parameter range `uv` are dropped, but sections are not clipped
//! to it. Their curve in the parameter plane is exact over the whole section, and every caller trims them with the
//! loops of its face.

use std::cell::OnceCell;
use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, SQRT_2, TAU};
use std::sync::Arc;

use pm_geometry::{
    Approach, Carrier, Circle, Continuation, Curve, CurveApproximation, CurveContinuation, CurveEval, Cylinder,
    DomainLimit, ExtrusionSurface, Frame, Line, Line2, OrientedNormal, PCurve, PCurveEval, ParameterAxis, Plane,
    Surface, SurfaceDerivatives, SurfaceEval, Wave, WaveZeros, representative_from, representative_in,
};
use pm_numerics::{
    Box2, Box3, Comparison, LINEAR_RESOLUTION, Lipschitz, MIN_FEATURE_FACTOR, MODEL_EXTENT, OrientedBox, Placement,
    Range, Roots, SolveError, Transform, UpperBound, Vec2, Vec3, classify, compare_exact, compare_parameters,
    equal_exact, is_finite_range, is_sliver, larger_exact, largest_exact, nearest_approaches, part_bound,
    same_parameter, second_order_reach, smaller_exact, sqrt,
};

use crate::create::{Inverse, distance_along, in_plane, on_cylinder, pcurve_on_with};
use crate::curve_curve::{Beyond, PROBE_GROWTH, data_range, nothing_beyond};
use crate::curve_distance::{foot_accuracy, foot_motion, is_longer_than, project, samples, with_moving_foot};
use crate::enclosed_surface::EnclosedSurface;
use crate::patch_tree::{NODE_APPROXIMATION_SHARE, RIM_PLACE_SHARE, Tree};
use crate::plane_crossing::{Height, is_parallel};
use crate::surface_axial::Turn;
use crate::surface_distance::{self, OntoSurface};
use crate::{
    CONTACT_PROBE_FACTOR, Contact, CurveSurfaceIntersection, CurveSurfacePoint, CurveSurfaceSection, DISTANCE_SAMPLES,
    DistanceCheck, GeometricAlgorithmsCurve, IntersectionError, Origin, PROJECTION_TARGET,
};

mod band;
mod monotone;
#[cfg(test)]
mod parts_tests;
#[cfg(test)]
mod place_tests;

/// See [`crate::GeometricAlgorithmsCurve::intersect_surface`]: the closed form of the pair ([`Job::closed_form`]),
/// otherwise the general way.
pub(crate) fn intersect_surface(
    curve: &Curve,
    surface: &Surface,
    t0: f64,
    t1: f64,
    uv: Box2,
    tol: f64,
) -> Result<CurveSurfaceIntersection, IntersectionError> {
    intersect_surface_knowing(curve, surface, (t0, t1), uv, tol, &[], &nothing_beyond)
}

/// See [`crate::GeometricAlgorithmsCurve::intersect_surface_knowing`]: [`intersect_surface`] with the carriers
/// `known` besides those of the curve ([`Job::carried`]) and with what continues the curve beyond the ends of its
/// data ([`Job::contact`]).
pub(crate) fn intersect_surface_knowing(
    curve: &Curve,
    surface: &Surface,
    (t0, t1): (f64, f64),
    uv: Box2,
    tol: f64,
    known: &[Carrier<'_>],
    beyond: Beyond<'_>,
) -> Result<CurveSurfaceIntersection, IntersectionError> {
    pm_trace::Trace::count(pm_trace::Counter::CurveSurfaceIntersections, 1);
    let job = Job {
        known,
        beyond,
        ..Job::new(curve, surface, t0, t1, uv, tol)
    };
    job.traced()
}

/// [`intersect_surface`] of `curve` with the surface of `onto` over `uv`, the probes of the general way measuring the
/// distance from the surface over the range of `onto`, prepared by the caller, which holds `uv`: several curves
/// against pieces of one surface share its preparation (the start values of the general projection, evaluated as they
/// are first asked for), e.g. the rims of the leaves of the subdivision of an intersection of two surfaces, each
/// against the piece of a node of the other surface. As on an analytic surface, whose probes measure the whole surface
/// ([`Job::probed`]), the points are those whose foot lies in `uv` ([`Job::located`]); the distance from the larger
/// range is smooth across the rims of `uv`. A section is decided by the distance from the range of `onto`.
///
/// # Preconditions
/// As for [`intersect_surface`] with the surface of `onto`; `uv` lies in the range of `onto`.
///
/// # Errors
/// As for [`intersect_surface`].
///
/// # Cost
/// As for [`intersect_surface`], without preparing the surface where `onto` serves.
pub(crate) fn intersect_prepared(
    curve: &Curve,
    onto: &OntoSurface<'_>,
    t0: f64,
    t1: f64,
    uv: Box2,
    tol: f64,
) -> Result<CurveSurfaceIntersection, IntersectionError> {
    pm_trace::Trace::count(pm_trace::Counter::CurveSurfaceIntersections, 1);
    let job = Job {
        prepared: Some(onto),
        ..Job::new(curve, onto.surface(), t0, t1, uv, tol)
    };
    job.traced()
}

/// [`crate::GeometricAlgorithmsCurve::intersect_surface`] where the pair has a closed form in its position, the same
/// result; empty where it would take the general way. For a caller with a general way of its own, e.g. the zeros of
/// the signed distance of a surface along a parameter line of another isolated by a Lipschitz constant, which the
/// closed form replaces where it exists.
///
/// The closed form of the general position, the monotone pieces ([`Job::monotone`]), does not count here: where only
/// it applies, the result is empty.
///
/// # Preconditions
/// As for [`intersect_surface`].
///
/// # Errors
/// As for [`intersect_surface`], from the closed form.
///
/// # Cost
/// That of the closed form. Where there is none, the tests of the position and the bounds of a candidate section.
pub(crate) fn closed_form(curve: &Curve, surface: &Surface, t0: f64, t1: f64, uv: Box2, tol: f64) -> Closed {
    let job = Job {
        general_position: false,
        ..Job::new(curve, surface, t0, t1, uv, tol)
    };
    let closed = job.closed_form();
    if closed.is_some() {
        pm_trace::Trace::count(pm_trace::Counter::CurveSurfaceIntersections, 1);
    }
    closed.map(|x| x.map(|x| job.with_origins(x)))
}

/// The result of a closed form of a curve against a surface; empty where the position of the pair has none, which
/// the general way then decides.
pub(crate) type Closed = Option<Result<CurveSurfaceIntersection, IntersectionError>>;

/// The largest angle between the normals at the feet of two neighbouring start values of the general way (see
/// [`Job::start_values`]). An eighth of a turn: an extremum of the signed distance is where the normal at the foot is
/// perpendicular to the curve, and two of them between neighbours need the normal to turn across the curve and back,
/// while within an eighth of a turn the tangent of a span of the curve itself turns little ([`crate::DISTANCE_SAMPLES`] start
/// values on a quarter of a circle). Depends on nothing else.
const FOOT_TURN: f64 = PI / 4.0;

/// A curve over its range against a surface over its range, with the tolerance, and the surface over the range of its
/// probes prepared for them on first use.
struct Job<'g> {
    curve: &'g Curve,
    surface: &'g Surface,
    t0: f64,
    t1: f64,
    uv: Box2,
    tol: f64,
    probing: OnceCell<OntoSurface<'g>>,
    /// The surface prepared by the caller over a range that holds `uv`, shared with other jobs (see
    /// [`intersect_prepared`]): the probes measure the distance from it, unless they measure the whole surface.
    prepared: Option<&'g OntoSurface<'g>>,
    /// Whether the closed form of the general position, the monotone pieces, applies (the intersection), or the
    /// position is left to the general way of the caller (see [`closed_form`]).
    general_position: bool,
    /// The ranges of the curve where it comes within the reach of the patches of the surface over `uv`, once the way
    /// on patches found them ([`Job::on_patches`]): beyond them the curve stays farther than the tolerance from the
    /// surface over `uv` ([`Job::beyond_places`]).
    near: OnceCell<Vec<(f64, f64)>>,
    /// Surfaces the curve lies on with its curves there, given by the caller besides the carriers of the curve itself
    /// ([`Job::carried`]).
    known: &'g [Carrier<'g>],
    /// What continues the curve beyond the ends of its data by its definition, as the caller knows it
    /// ([`intersect_surface_knowing`]); asked on first use, where a contact is followed across such an end
    /// ([`Job::contact`]).
    beyond: Beyond<'g>,
    /// The answer of `beyond`, once asked.
    continuation: OnceCell<Option<Arc<dyn Continuation>>>,
}

/// The distance along a rim to which the projections of the probes place a foot held on it: the target of the
/// projection, `PROJECTION_TARGET`. The general projection seeks a foot on a rim by Newton along the rim to that
/// target times the speed of the rim on the slope of the squared distance (`side_foot`), and the projection onto a
/// blend surface the root of that slope over its stations to its accuracy, the same target, times the speed; either
/// leaves the tangential part of the offset within the target.
const HELD_FOOT_TARGET: f64 = PROJECTION_TARGET;

/// A side of the surface: that of its normal (above) or the opposite one (below).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Side {
    Below,
    Above,
}

impl Side {
    /// The sign of a signed distance on this side: −1 below, +1 above.
    fn sign(self) -> f64 {
        match self {
            Side::Below => -1.0,
            Side::Above => 1.0,
        }
    }
}

/// Where the point of the curve lies against the surface at a probe ([`Job::probe`]).
///
/// Invariant: `On` exactly where the distance lies within [`PROJECTION_TARGET`], the accuracy of the probe; `Beside`
/// only where the foot is held on the rim of the range of the probes ([`Held::of`]). Established by [`Job::probe`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Place {
    /// Farther than the target, on the side opposite to the normal.
    Below,
    /// Within the target of the surface: a root as the searches return it, no side of a bracket. `continued` is the
    /// side the offset along the normal points to, a sign within the target that no decision rests on: it only
    /// continues the signed distance through the probe for the root searches, where either sign is the same value up to
    /// their target.
    On { continued: Side },
    /// Farther than the target, on the side of the normal.
    Above,
    /// Farther than the target and on neither side: the foot is held on the rim of the range and the point lies in
    /// the tangent plane there, beyond the rim (the offset along the normal within the target). The sign of the
    /// distance is the rounding of zero there and is no side; its value is the distance from the rim all the same.
    Beside,
}

/// The distance of the curve at t from the surface over the range of the probes with the place of the point against
/// it and its foot, the offset along the normal, and the derivatives the root searches need.
///
/// Two functions along the curve, each continuous where the foot is: the distance, whose extrema are the touches and
/// the extrema between piercings, and the offset along the normal `across`, whose roots are the crossings. At a foot
/// of the surface the offset lies along the normal, and the two are one signed distance. Where the foot is held on the
/// rim of the range they part: the distance is that from the rim and has no side (the curve cannot cross the surface
/// beyond its rim), while the offset along the normal changes its sign where the curve passes the tangent plane at the
/// rim, which is no crossing. Every search follows a function that is continuous there: the root search of a crossing
/// the offset along the normal, which beyond the rim goes through zero; the search of an extremum the distance counted
/// on the side of its gap, which both its ends lie on.
#[derive(Clone, Copy, Debug)]
struct Probe {
    /// The distance of the point from its foot, not negative.
    distance: f64,
    /// Where the point lies against the surface, which gives the distance its sign.
    place: Place,
    /// At a foot of the surface d/dt of the signed distance, n · C′; at a foot held on the rim of the range of the
    /// distance itself, û · C′ with û = (C − S) / distance. Each the derivative of the measured distance along the
    /// curve (the envelope theorem: the foot is the nearest point of the range of the probes, so its motion does not
    /// count to first order). Where the foot is held (the nearest point of the surface lies outside the range), the
    /// offset is no multiple of n, and n · C′ is no derivative of the distance. Which of the two is decided by
    /// [`Held::of`].
    rate: f64,
    /// A slope of `rate` for the safeguarded search of an extremum, which needs no more than a usable one. At a foot
    /// of the surface n · C″, which leaves out the turn of the normal and the motion of the foot (d(rate)/dt against
    /// a plane, an approximation elsewhere). At a held foot d(rate)/dt itself, (C′ · C′ + (C − S) · C″ − rate²) /
    /// distance with the motion of the foot along the rim it is held on in the first term ([`with_moving_foot`]; none
    /// at a corner, where the foot stays).
    bend: f64,
    /// The offset along the normal, (C − S) · n: at a foot of the surface the signed distance (±`distance` by the
    /// place); at a held foot the component across the tangent plane at the rim.
    across: f64,
    /// d(across)/dt: n · C′ at a foot of the surface and at a corner; along the rim n · C′ + (C − S) · n_w · w′, with
    /// the motion w′ of the foot along the rim and the turn n_w of the normal with it. Continuous where the foot leaves
    /// the rim into the range, where the offset lies along the normal and (C − S) · n_w vanishes.
    across_rate: f64,
    /// How accurate `rate` is where that is coarser than its rounding: at a foot held along a rim |C′| times the
    /// accuracy of the foot along the rim ([`foot_accuracy`] of [`HELD_FOOT_TARGET`]) over the distance, the error of
    /// the direction of the offset whose rate it is. Empty at a foot of the surface, whose rate n · C′ does not divide
    /// by the distance, at a corner, where the foot is exact, and where the nearest point of the rim is no minimum of
    /// the distance along it that the accuracy of the foot could hold.
    rate_accuracy: Option<f64>,
    /// The normal of the surface at the foot.
    normal: Vec3,
    /// (u, v) of the foot.
    foot: Vec2,
    /// Whether the foot is held on the rim of the range of the probes ([`Held::of`]).
    held: bool,
}

impl Probe {
    /// The side of the point, empty on the surface and beside the range.
    ///
    /// # Cost
    /// O(1).
    fn side(&self) -> Option<Side> {
        match self.place {
            Place::Below => Some(Side::Below),
            Place::Above => Some(Side::Above),
            Place::On { .. } | Place::Beside => None,
        }
    }

    /// How the curve leaves the surface at the probe, for its contact ([`contact_of`]): on its side, or beside the
    /// range.
    ///
    /// # Preconditions
    /// The point does not lie on the surface.
    ///
    /// # Cost
    /// O(1).
    fn leaving(&self) -> Leaving {
        match self.place {
            Place::Below => Leaving::Side(Side::Below),
            Place::Above => Leaving::Side(Side::Above),
            Place::Beside => Leaving::Beside,
            Place::On { .. } => panic!("a point leaves the surface only off it, at {self:?}"),
        }
    }

    /// The distance at the probe signed for a search of an extremum on the side `side` of the surface, with its rate
    /// and bend: at a foot of the surface the signed distance (positive on the side of the normal); at a held foot the
    /// distance counted on `side`, whatever its place. Both ends of the gap of such a search lie on `side` or beside
    /// the range, and beyond the rim the curve does not cross the surface: counted so, the function is continuous
    /// across a stretch of held feet, where the offset along the normal may change its sign or lie at the bound of
    /// the target. It joins the signed distance where the foot leaves the rim on `side`. It jumps where the curve
    /// enters the range on the side opposite to `side` within the gap, from the distance counted on `side` to the
    /// signed distance of the other sign: a geometric event (the curve passes the rim and comes onto the other side
    /// of the surface between two start values that lie on `side` or beside the range), rare, where the search of the
    /// extremum may close in on the jump instead of an extremum.
    ///
    /// # Cost
    /// O(1).
    fn counted_on(&self, side: Side) -> (f64, f64, f64) {
        if self.held {
            return (
                side.sign() * self.distance,
                side.sign() * self.rate,
                side.sign() * self.bend,
            );
        }
        match self.place {
            Place::Below => (-self.distance, self.rate, self.bend),
            Place::Above => (self.distance, self.rate, self.bend),
            Place::On { continued } => (continued.sign() * self.distance, self.rate, self.bend),
            Place::Beside => unreachable!("a point lies beside the range only where its foot is held, at {self:?}"),
        }
    }

    /// The distance from the surface over the range of the probes (not negative) and its rate along the curve: where
    /// the foot lies on the surface the signed distance counted on the side of the point (where the point lies on the
    /// surface, on the side the offset points to), at a foot held on the rim the distance from the rim.
    ///
    /// # Cost
    /// O(1).
    fn unsigned(&self) -> (f64, f64) {
        let rate = match (self.held, self.place) {
            (true, _) | (false, Place::Above) => self.rate,
            (false, Place::Below) => -self.rate,
            (false, Place::On { continued }) => continued.sign() * self.rate,
            (false, Place::Beside) => {
                unreachable!("a point lies beside the range only where its foot is held, at {self:?}")
            }
        };
        (self.distance, rate)
    }

    /// The side of the rate of the distance itself (falling: `Less`, towards the surface) by the change it makes over
    /// `lever`, a length of the parameter (the gap to a neighbour), against [`PROJECTION_TARGET`]: the angle between
    /// the curve and the surface times the lever of the gap along the curve. `Within` where the distance runs flat over
    /// the gap to the accuracy of the probe, so that an extremum of the gap lies at the probe within that accuracy.
    ///
    /// # Preconditions
    /// `lever` ≥ 0; the point does not lie on the surface (where the distance has no rate).
    ///
    /// # Cost
    /// O(1).
    fn approach_rate_side(&self, lever: f64) -> Comparison {
        let rate = match (self.held, self.place) {
            (true, _) | (false, Place::Above) => self.rate,
            (false, Place::Below) => -self.rate,
            (false, Place::On { .. } | Place::Beside) => {
                panic!("the distance has a rate off the surface only, at {self:?}")
            }
        };
        classify(rate * lever, PROJECTION_TARGET)
    }
}

impl<'g> Job<'g> {
    /// The job of `curve` over [t0, t1] against `surface` over `uv` with the tolerance `tol`.
    ///
    /// # Preconditions
    /// As for [`intersect_surface`].
    fn new(curve: &'g Curve, surface: &'g Surface, t0: f64, t1: f64, uv: Box2, tol: f64) -> Job<'g> {
        assert!(
            is_finite_range(t0, t1),
            "an intersection of a curve with a surface needs a finite range, got [{t0}, {t1}]"
        );
        assert!(
            !uv.is_empty(),
            "an intersection with a surface needs a parameter range, got the empty box"
        );
        assert!(
            compare_exact(tol, 0.0, "a tolerance, whose sign is a precondition checked as given") == Ordering::Greater,
            "a tolerance is positive, got {tol}"
        );
        Job {
            curve,
            surface,
            t0,
            t1,
            uv,
            tol,
            probing: OnceCell::new(),
            prepared: None,
            general_position: true,
            near: OnceCell::new(),
            known: &[],
            beyond: &nothing_beyond,
            continuation: OnceCell::new(),
        }
    }

    /// The intersection of the job: its closed form, otherwise the general way, each call in its span of the trace
    /// with the kinds of curve and surface, the way of the general way (the band or the probes) in a span of its own
    /// inside it ([`Job::general`]).
    ///
    /// # Errors
    /// As for [`intersect_surface`].
    fn traced(&self) -> Result<CurveSurfaceIntersection, IntersectionError> {
        use pm_trace::{Module, Span, Trace};
        Trace::span(
            Span::CurveSurfaceIntersection(self.curve.variant_name(), self.surface.variant_name()),
            Module::GeometricAlgorithms,
            || match self.closed_form() {
                Some(closed) => closed.map(|x| self.with_origins(x)),
                None => self.general(),
            },
        )
    }

    /// The result `x` of a closed form with the origin of each point and section ([`Origin`]): `Constructed` for a
    /// transversal point inside the range, a simple root of the closed form that follows from the positions of the
    /// curve and the surface; `Within` for what the closed form decides against the tolerance: a tangential point (a
    /// distance classified against τ), a transversal point at an end of the range (a curve that ends within τ of the
    /// surface) and a section (a curve that lies within τ of the surface). Its gap is an enclosure of the signed
    /// distance: at a point its value where the surface has a signed distance
    /// ([`pm_geometry::Implicit::signed_distance`]), otherwise the distance of its projection, over a section its
    /// deviation; each widened by the target of the projection, the accuracy to which the closed forms place their
    /// results.
    ///
    /// # Cost
    /// A signed distance, or a projection where the surface has none, per tangential point and per point at an end.
    fn with_origins(&self, mut x: CurveSurfaceIntersection) -> CurveSurfaceIntersection {
        let around = |distance: f64| {
            Range::around(
                0.0,
                (UpperBound::new(distance) + UpperBound::new(PROJECTION_TARGET)).value(),
            )
        };
        let implicit = self.surface.implicit();
        let gap = |position: Vec3| match &implicit {
            Some(implicit) => Range::around(implicit.signed_distance(position).0, PROJECTION_TARGET),
            None => around(self.projected(position).1),
        };
        for p in &mut x.points {
            let at_end = same_parameter(p.t, self.t0) || same_parameter(p.t, self.t1);
            p.origin = match p.contact {
                Contact::Transversal if !at_end => Origin::Constructed,
                Contact::Transversal | Contact::Tangential => Origin::Within(gap(p.position)),
            };
        }
        for s in &mut x.sections {
            s.origin = Origin::Within(around(s.deviation));
        }
        x
    }

    /// The closed form of the pair in its position, see the module, with the ends of the range decided by the rule of
    /// the band ([`Job::with_ends`]); empty where the general way decides.
    fn closed_form(&self) -> Closed {
        self.closed_form_in_range()
            .map(|closed| closed.map(|x| self.with_ends(x)))
    }

    /// The closed form of the pair in its position over the range, see the module; empty where the general way
    /// decides. Every pair of types written out.
    fn closed_form_in_range(&self) -> Closed {
        match (self.curve, self.surface) {
            (Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_), Surface::Plane(plane)) => self.plane(plane),
            (Curve::Line(line), Surface::Cylinder(cylinder)) => self.line_cylinder(line, cylinder),
            (Curve::Circle(_) | Curve::Ellipse(_), Surface::Cylinder(cylinder)) => self.conic_cylinder(cylinder),
            (Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_), Surface::Extrusion(extrusion)) => {
                self.extrusion(extrusion)
            }
            (
                Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_),
                Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_),
            ) => self.revolution(),
            (
                Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_),
                Surface::Nurbs(_)
                | Surface::Subd(_)
                | Surface::Blend(_)
                | Surface::Sweep(_)
                | Surface::Loft(_)
                | Surface::GuidedLoft(_)
                | Surface::Offset(_),
            )
            | (Curve::Nurbs(_) | Curve::Surface(_), _) => None,
        }
    }

    /// The range of the surface over which the general way measures the signed distance: the whole domain of an
    /// analytic surface, whose projection is in closed form; the range `uv` of the face on a NURBS or a procedural
    /// surface, whose general projection samples a finite range, or there the range of the surface the caller prepared
    /// ([`intersect_prepared`]). Points whose foot lies outside `uv` are dropped all the same ([`Job::located`]).
    fn probed(&self) -> Box2 {
        if self.probes_whole_surface() {
            self.surface.domain(Box2::unbounded()).range
        } else if let Some(onto) = self.prepared {
            onto.uv()
        } else {
            self.uv
        }
    }

    /// True if the general way measures the distance from the whole surface ([`Job::probed`]): on an analytic one.
    fn probes_whole_surface(&self) -> bool {
        match self.surface {
            Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => {
                true
            }
            Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => false,
        }
    }

    /// True if the probes at the start values alone decide the general way: on an analytic surface, which they
    /// measure whole, and on one the probes take over the whole curve (an extrusion, a blend surface,
    /// [`Job::probes_whole_curve`]), where whether the curve lies on it is asked of the probes only
    /// ([`Job::check_whole`]). On a NURBS, a sweep or a loft surface whether the curve lies on it is measured once more
    /// along the start values themselves, without the range of the face ([`Job::lying_on`]), so their places matter
    /// beyond the probes.
    fn probes_decide(&self) -> bool {
        self.probes_whole_surface() || self.probes_whole_curve()
    }

    /// True if the general way takes the probes over the whole curve, thinned by the boxes of its spans, and not the
    /// way on patches ([`Job::on_patches`]): on an extrusion and a blend surface, whose projections are those of a
    /// profile and of the spans of a fit, not a general projection.
    fn probes_whole_curve(&self) -> bool {
        match self.surface {
            Surface::Extrusion(_) | Surface::Blend(_) => true,
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_) => false,
        }
    }

    /// The surface over the range of the probes ([`Job::probed`]), prepared for them: the one of the caller where it
    /// serves, otherwise the job's own, prepared on first use.
    fn onto(&self) -> &OntoSurface<'g> {
        match self.prepared {
            Some(onto) if !self.probes_whole_surface() => onto,
            _ => self
                .probing
                .get_or_init(|| OntoSurface::new(self.surface, self.probed())),
        }
    }

    /// The distance at t with the place of the point against the surface ([`Place`]).
    ///
    /// The place: within [`PROJECTION_TARGET`] of the surface on it. Farther, at a foot of the surface (not held on
    /// the rim, [`Held::of`]) the offset lies along the normal, its component along it is ±distance beyond the target,
    /// and its sign is the side. At a foot held on the rim the component along the normal is measured on its own
    /// against the same target, the accuracy of the probe: it is a length across the tangent plane at the foot, which
    /// the foot places to that accuracy, so within it the point lies in that plane beyond the rim, beside the range
    /// with no side. Not the tolerance: a point half a tolerance above the extension of the surface beyond its rim is
    /// above it all the same, and the side decides only which way the root searches follow the distance, not whether a
    /// point lies within the tolerance (the distance does).
    ///
    /// # Cost
    /// A projection onto the surface and its normal at the foot; at a foot held along a rim also its derivatives up to
    /// the second order, for the motion of the foot (in `bend` and `across_rate`) and the turn of the normal with it.
    fn probe(&self, t: f64) -> Probe {
        self.probe_on(self.curve, t)
    }

    /// [`Job::probe`] at t on `curve`: the curve of the job, or more of it beyond the end of its data
    /// ([`Job::contact`]).
    fn probe_on(&self, curve: &Curve, t: f64) -> Probe {
        let d = curve.derivatives(t, 2);
        let (uv, distance) = self.onto().project(d.at(0));
        let foot = self.surface.eval(uv.x, uv.y);
        let normal = self.surface.normal(uv.x, uv.y);
        let offset = d.at(0) - foot;
        let across = offset.dot(normal);
        let pointing = || match compare_exact(
            across,
            0.0,
            "the offset along the normal at a foot of the surface, ±distance: beyond the target its sign is the side, \
             within it either sign is the same value up to the target",
        ) {
            Ordering::Less => Side::Below,
            Ordering::Equal | Ordering::Greater => Side::Above,
        };
        // A point within the target of its foot lies on the surface, and its foot is one of the surface wherever it
        // lies: an offset no longer than the target leaves the line of the normal by no more than it ([`Held::of`]).
        let near = classify(distance, PROJECTION_TARGET);
        let held = match near {
            Comparison::Less | Comparison::Within => None,
            Comparison::Greater => Held::of(uv, self.onto().uv(), offset, normal),
        };
        let place = match (near, held) {
            (Comparison::Less | Comparison::Within, _) => Place::On { continued: pointing() },
            (Comparison::Greater, None) => match pointing() {
                Side::Below => Place::Below,
                Side::Above => Place::Above,
            },
            (Comparison::Greater, Some(_)) => match classify(across, PROJECTION_TARGET) {
                Comparison::Less => Place::Below,
                Comparison::Greater => Place::Above,
                Comparison::Within => Place::Beside,
            },
        };
        let (rate, bend, across, across_rate, rate_accuracy) = match held {
            None => {
                let rate = normal.dot(d.at(1));
                let signed = match place {
                    Place::Below => -distance,
                    Place::Above => distance,
                    Place::On { continued } => continued.sign() * distance,
                    Place::Beside => unreachable!("a point lies beside the range only where its foot is held"),
                };
                (rate, normal.dot(d.at(2)), signed, rate, None)
            }
            Some(held) => {
                // The distance from the held foot, whose motion does not count to first order: d′ = û · C′; and
                // d″ = (D″ − d′²) / d from D″ of D = ½·d², with the motion of the foot along the rim it is held on
                // (none at a corner). The offset is longer than the target of the projection, so d is no zero.
                let rate = offset.dot(d.at(1)) / distance;
                let fixed = d.at(1).dot(d.at(1)) + offset.dot(d.at(2));
                // Along the rim the foot moves by w′ and the normal turns by n_w · w′ with it, which the offset along
                // the normal follows; empty where the normal has no direction (a pole), where the turn is left out.
                //
                // The projection places a foot held along a rim to `PROJECTION_TARGET` along it ([`HELD_FOOT_TARGET`]),
                // so the foot lies within [`foot_accuracy`] of the nearest point of the rim in space, and the direction
                // of the offset, whose rate is û · C′, within that over the distance: the rate is no more accurate than
                // |C′| times the accuracy of the foot over the distance. At a corner the foot is exact.
                let along = |rim: fn(&SurfaceDerivatives) -> (Vec3, Vec3), turned: fn(&OrientedNormal) -> Vec3| {
                    let s = self.surface.derivatives(uv.x, uv.y, 2);
                    let turn = s
                        .oriented_normal(normal)
                        .map_or(0.0, |o| offset.dot(turned(&o)) * foot_motion(d.at(1), offset, rim(&s)));
                    let accuracy = foot_accuracy(offset, rim(&s), HELD_FOOT_TARGET)
                        .map(|along| along * d.at(1).length() / distance);
                    (with_moving_foot(fixed, d.at(1), offset, rim(&s)), turn, accuracy)
                };
                let (second, turn, accuracy) = match held {
                    Held::Corner => (fixed, 0.0, None),
                    Held::AlongU => along(|s| (s.at(1, 0), s.at(2, 0)), |o| o.nu),
                    Held::AlongV => along(|s| (s.at(0, 1), s.at(0, 2)), |o| o.nv),
                };
                let bend = (second - rate * rate) / distance;
                (rate, bend, across, normal.dot(d.at(1)) + turn, accuracy)
            }
        };
        Probe {
            distance,
            place,
            rate,
            bend,
            across,
            across_rate,
            rate_accuracy,
            normal,
            foot: uv,
            held: held.is_some(),
        }
    }

    /// The runs of neighbouring spans of the curve over [t0, t1] on which the general way probes, each as its span
    /// boundaries: on a surface with a signed distance ([`Surface::implicit`]) a span whose box lies farther than the
    /// tolerance (and the target of the projection) from the whole surface ([`pm_geometry::Implicit::excludes`]) is
    /// left out; on a surface the probes take over the whole curve (an extrusion, a blend surface,
    /// [`Job::probes_whole_curve`]) a span whose box lies that far from
    /// every box of the span areas of the surface over `uv`; on any other surface (a NURBS, a sweep or a loft surface,
    /// a spindle torus) none. With none left out all spans are one run, the boundaries of the curve's spans over the
    /// range: so is the single place of a range of no width, which has no span to leave out. Every point the general way finds lies within that distance of the surface over `uv`
    /// ([`Job::located`]), and every point it finds in a span comes from the start values of that span (the brackets
    /// between neighbouring start values lie in one span, the one that begins at the left of them), so leaving out such
    /// a span changes no point. The second value is true if a span was left out: then some start value lay beyond the
    /// tolerance, and the curve does not lie on the surface over the whole range ([`Job::lying_on`],
    /// [`Job::check_whole`]).
    ///
    /// # Cost
    /// The spans of the curve with their boxes; on a surface with a signed distance one distance per span; on a
    /// surface without an inverse a box per span area of the surface and a test of every span against every area.
    fn probed_runs(&self) -> (Vec<Vec<f64>>, bool) {
        let implicit = self.surface.implicit();
        if implicit.is_none() && !self.probes_whole_curve() {
            return (vec![self.curve.spans(self.t0, self.t1)], false);
        }
        let (spans, boxes) = self.curve.span_boxes(self.t0, self.t1);
        let reach = self.tol + PROJECTION_TARGET;
        let areas: Vec<Box3> = match implicit {
            Some(_) => Vec::new(),
            None => self
                .surface
                .span_boxes(self.uv)
                .into_iter()
                .filter(|b| !b.is_empty())
                .map(|b| b.expanded(reach))
                .collect(),
        };
        let near = |piece: &Box3| match implicit {
            Some(s) => !s.excludes(piece, reach),
            None => areas.iter().any(|a| a.intersects(piece)),
        };
        let mut runs: Vec<Vec<f64>> = Vec::new();
        let mut open = false;
        for (w, piece) in spans.windows(2).zip(&boxes) {
            if !near(piece) {
                open = false;
                continue;
            }
            match runs.last_mut() {
                Some(run) if open => run.push(w[1]),
                _ => runs.push(vec![w[0], w[1]]),
            }
            open = true;
        }
        let kept: usize = runs.iter().map(|r| r.len() - 1).sum();
        if kept + 1 < spans.len() {
            (runs, true)
        } else {
            (vec![spans], false)
        }
    }

    /// The start values of the general way on the spans `spans` (neighbouring boundaries of the spans of the curve) and
    /// their probes: [`crate::curve_distance::distance_samples`] of the spans, with the gap between two neighbours
    /// halved while the normals at their feet differ by more than [`FOOT_TURN`] and the curve between them is longer
    /// than the tolerance.
    ///
    /// The start values of the curve know nothing of the surface: a line through a torus dips into its tube and rises
    /// to the middle of its hole between two of them, two extrema of the signed distance whose rates at the start
    /// values have the same sign, and both piercings would be lost. Between two extrema the normal at the foot turns
    /// across the curve and back; with gaps across which it turns by at most [`FOOT_TURN`] every extremum lies alone
    /// between its neighbours. Where the foot jumps (the curve crosses a point with two feet, e.g. the axis of a
    /// torus) the normal turns at once, and the halving stops at the tolerance. A gap across which the curve stays
    /// away from the surface ([`Job::stays_away`]) is not halved where the probes alone decide
    /// ([`Job::probes_decide`]) or the way on patches found where the curve comes near ([`Job::on_patches`]): no point
    /// lies in it, which is all the halving is for.
    ///
    /// # Cost
    /// [`crate::curve_distance::distance_samples`] probes, and two more per halving: about log₂(gap / tolerance) where
    /// the foot jumps near the surface; a bound of the speed of the curve per gap across which the normal turns. Where
    /// a gap away from the surface is kept whole, a span whose ends stay away by the bound of the speed over it
    /// ([`Job::stays_away`]) is probed at its ends only.
    fn start_values(&self, spans: &[f64]) -> (Vec<f64>, Vec<Probe>) {
        // Where the patches found the places, the start values serve the points only (a section is no question then,
        // see [`Job::on_patches`]), and a gap away from the surface needs no halving whatever the surface.
        let decide = self.probes_decide() || self.near.get().is_some();
        let bounds: Vec<Probe> = spans.iter().map(|&t| self.probe(t)).collect();
        let mut ts = vec![spans[0]];
        let mut probes = vec![bounds[0]];
        // A probe of an analytic surface is a closed form, cheaper than the bound of the speed a whole span asks.
        let whole_spans = decide && !self.probes_whole_surface();
        let mut base = Vec::with_capacity(DISTANCE_SAMPLES);
        for (k, w) in spans.windows(2).enumerate() {
            // The start values of the span after its start, as the general way has them, none inside a span that stays
            // away.
            base.clear();
            if !(whole_spans && self.stays_away((w[0], &bounds[k]), (w[1], &bounds[k + 1]))) {
                base.extend((1..DISTANCE_SAMPLES).map(|j| {
                    let t = part_bound(w[0], w[1], DISTANCE_SAMPLES, j);
                    (t, self.probe(t))
                }));
            }
            base.push((w[1], bounds[k + 1]));
            self.halved_onto(&base, decide, &mut ts, &mut probes);
        }
        (ts, probes)
    }

    /// The start values `base` (each with its probe) appended to `ts` and their probes to `probes`, each gap from
    /// the last start value to the next halved as [`Job::start_values`] describes; `decide` if a gap away from the
    /// surface is kept whole.
    fn halved_onto(&self, base: &[(f64, Probe)], decide: bool, ts: &mut Vec<f64>, probes: &mut Vec<Probe>) {
        for &b in base {
            let mut pending = vec![b];
            while let Some(&(t, p)) = pending.last() {
                let (s, q) = (ts[ts.len() - 1], probes[probes.len() - 1]);
                let turns = compare_exact(
                    q.normal.angle(p.normal),
                    FOOT_TURN,
                    "the turn of the normal between start values against its bound, which is the decision of the \
                     refinement",
                ) == Ordering::Greater;
                if turns && is_longer_than(self.curve, s, t, self.tol) && !(decide && self.stays_away((s, &q), (t, &p)))
                {
                    let m = (s + t) / 2.0;
                    pending.push((m, self.probe(m)));
                } else {
                    pending.pop();
                    ts.push(t);
                    probes.push(p);
                }
            }
        }
    }

    /// The size of the piece of the curve: the diagonal of its box.
    fn size(&self) -> f64 {
        self.curve.bounding_box(self.t0, self.t1).diagonal()
    }

    /// The point at t with `contact` if t lies in the range and the foot of the point inside `uv`, within the
    /// tolerance of the surface; its origin the distance as measured, either sign (a closed form makes it
    /// [`Origin::Constructed`], see [`constructed`]).
    fn located(&self, t: f64, contact: Contact) -> Option<CurveSurfacePoint> {
        let t = representative_in(t, self.t0, self.t1, self.curve.period())?;
        let position = self.curve.eval(t);
        let (uv, distance) = self.projected(position);
        // A distance against the tolerance and the target of the projection: within it the point lies on the surface.
        let on = match classify(distance, self.tol + PROJECTION_TARGET) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        on.then_some(CurveSurfacePoint {
            t,
            uv,
            position,
            contact,
            zone: Range::point(t),
            origin: Origin::Within(Range::new(-distance, distance)),
        })
    }

    /// The projection of `position` onto the surface over `uv` ([`surface_distance::project`]): through the prepared
    /// projection of the probes ([`Job::onto`]) where that is the same, the general projection over the same range (a
    /// NURBS or a loft surface, guided or not, that no caller prepared), which builds its spans and boxes once per job.
    ///
    /// # Cost
    /// One projection; the preparation of the probes on first use where it serves.
    fn projected(&self, position: Vec3) -> (Vec2, f64) {
        let general = matches!(
            self.surface,
            Surface::Nurbs(_) | Surface::Subd(_) | Surface::Loft(_) | Surface::GuidedLoft(_)
        );
        if general && self.prepared.is_none() {
            self.onto().project(position)
        } else {
            surface_distance::project(self.surface, position, self.uv)
        }
    }

    /// The point at t with (u, v) given by a closed form, if t, moved by periods, lies in the range and (u, v), moved
    /// by periods, in `uv`.
    fn lifted(&self, t: f64, uv: Vec2, contact: Contact) -> Option<CurveSurfacePoint> {
        let t = representative_in(t, self.t0, self.t1, self.curve.period())?;
        let (pu, pv) = self.surface.periods();
        let u = representative_in(uv.x, self.uv.min.x, self.uv.max.x, pu)?;
        let v = representative_in(uv.y, self.uv.min.y, self.uv.max.y, pv)?;
        Some(CurveSurfacePoint {
            t,
            uv: Vec2::new(u, v),
            position: self.curve.eval(t),
            contact,
            zone: Range::point(t),
            origin: Origin::Constructed,
        })
    }

    /// Drops the points in a section (its ends included), sorts by t and keeps of points within the tolerance of each
    /// other the first.
    fn finish(
        &self,
        mut points: Vec<CurveSurfacePoint>,
        mut sections: Vec<CurveSurfaceSection>,
    ) -> CurveSurfaceIntersection {
        sections.sort_by(|x, y| {
            compare_exact(
                x.t0,
                y.t0,
                "starts of sections, sorted exactly: a tolerance would not be transitive",
            )
        });
        // A point at a parameter in a section, its ends included within the parameter resolution, is the section's.
        points.retain(|p| {
            !sections.iter().any(|s| match Range::new(s.t0, s.t1).holds(p.t) {
                Placement::Within => true,
                Placement::Before | Placement::Beyond => false,
            })
        });
        points.sort_by(|x, y| {
            compare_exact(
                x.t,
                y.t,
                "parameters of points, sorted exactly: a tolerance would not be transitive",
            )
        });
        let mut kept: Vec<CurveSurfacePoint> = Vec::with_capacity(points.len());
        for p in points {
            if kept.iter().all(|k| !k.position.coincides(p.position, self.tol)) {
                kept.push(p);
            }
        }
        CurveSurfaceIntersection { points: kept, sections }
    }

    /// The whole range as a section with `pcurve` and the largest distance `deviation`.
    fn whole(&self, pcurve: PCurve, deviation: f64) -> CurveSurfaceSection {
        section(self.t0, self.t1, pcurve, deviation)
    }

    /// A line or a conic against a plane, by the height of the curve above it. The whole requested range is a section
    /// if its height stays within the tolerance, also for a short arc of a circle or ellipse whose plane is not
    /// parallel: the section concerns the arc, not the rest of its curve. Its curve on the plane is exact where every
    /// point of the curve lies within the linear resolution of the plane, a tilt counted by its lever
    /// ([`crate::create::in_plane`]), fitted otherwise.
    ///
    /// Otherwise, parallel by the rule for directions: a touch where it comes closest if only that is within,
    /// otherwise nothing. A line otherwise pierces once. A conic h₀ + R·cos(t − φ) reaches the plane
    /// by the depth R − |h₀|: two piercing points where it is above the tolerance, a touch at the extremum nearer to
    /// the plane where its size is within it.
    /// A caller asking only for closed forms gets no result where the section needs a fit, just as for the monotone
    /// intersection: it supplies its own general search and must not pay for a fitted section it discards.
    fn plane(&self, plane: &Plane) -> Closed {
        let frame = plane.frame();
        let height = Height::of(self.curve, frame).expect("a line or a conic has its height in closed form");
        let highest = height.range(self.t0, self.t1).largest_magnitude();
        match classify(highest, self.tol) {
            Comparison::Less | Comparison::Within => {
                // A line is projected: it may lie within the tolerance of the plane but not within the resolution
                // the exact conversion of a conic needs.
                let section = match self.curve {
                    Curve::Line(line) => {
                        // A perpendicular segment shorter than the tolerance can lie wholly in the band, but its
                        // projection is one point. No regular curve in the parameter plane represents that section.
                        if frame.local_vector(line.direction()).xy().normalized().is_none() {
                            return Some(Err(IntersectionError::Unsupported(
                                self.curve.eval((self.t0 + self.t1) / 2.0),
                            )));
                        }
                        self.whole(plane.line_on_plane(line), highest)
                    }
                    _ => match in_plane(self.curve, plane, self.t0, self.t1) {
                        // The height measured over the range in closed form, which the decision above needs too:
                        // the distance the conversion moves the points, at most the bound it returns.
                        Some((pcurve, _shift)) => self.whole(pcurve, highest),
                        None if !self.general_position => return None,
                        None => {
                            return Some(
                                self.fitted(self.t0, self.t1, highest)
                                    .map(|section| self.finish(Vec::new(), vec![section])),
                            );
                        }
                    },
                };
                return Some(Ok(self.finish(Vec::new(), vec![section])));
            }
            Comparison::Greater => {}
        }
        let mut candidates: Vec<(f64, Contact)> = Vec::new();
        if is_parallel(self.curve, frame, self.size(), self.tol) {
            let lowest = self.nearest_height(&height);
            match classify(lowest.1, self.tol) {
                Comparison::Within => candidates.push((lowest.0, Contact::Tangential)),
                Comparison::Less | Comparison::Greater => {}
            }
        } else {
            candidates.extend(height.zeros(self.tol));
        }
        let points = candidates
            .into_iter()
            .filter_map(|(t, contact)| self.located(t, contact))
            .collect();
        Some(Ok(self.finish(points, Vec::new())))
    }

    /// Where the absolute height over the range is smallest (t, |h|): at the ends,
    /// and for a sinusoid also at its extremes and roots inside the range.
    fn nearest_height(&self, height: &Height) -> (f64, f64) {
        let mut candidates = vec![self.t0, self.t1];
        if let Height::Conic(wave) = *height {
            let phase = wave.phase();
            candidates.push(phase);
            candidates.push(phase + PI);
            // A touch is an extreme, a candidate already.
            match wave.zeros(self.tol) {
                WaveZeros::Two(a, b) => {
                    candidates.push(a);
                    candidates.push(b);
                }
                WaveZeros::None | WaveZeros::Touch(_) => {}
            }
        }
        let inside: Vec<f64> = candidates
            .into_iter()
            .filter_map(|t| representative_in(t, self.t0, self.t1, self.curve.period()))
            .collect();
        inside
            .iter()
            .map(|&t| (t, height.at(t).abs()))
            .fold((self.t0, f64::INFINITY), |a, b| {
                let lower = compare_exact(
                    b.1,
                    a.1,
                    "heights at the candidates, the lowest of which wins; a tie keeps the first",
                ) == Ordering::Less;
                if lower { b } else { a }
            })
    }

    /// True if the gap at one parameter exceeds the tolerance even after the greatest possible approach over the
    /// range. The distance to a Surface changes by at most the motion of the point modulo a symmetry of the Surface.
    ///
    /// # Preconditions
    /// `gap` is the distance to the Surface, `travel` bounds that motion from the measured place.
    fn stays_apart(&self, gap: f64, travel: f64) -> bool {
        match classify(gap, self.tol + travel) {
            Comparison::Less | Comparison::Within => false,
            Comparison::Greater => true,
        }
    }

    /// A line against a cylinder. Along the axis by the rule for directions, the generator through the foot of the
    /// middle is a candidate section ([`Job::along_generator`]). Otherwise with ρ the smallest distance of the line
    /// from the axis, the depth r − ρ decides as for a conic and a plane. The crossings lie symmetric about the
    /// closest point.
    fn line_cylinder(&self, line: &Line, cylinder: &Cylinder) -> Closed {
        let f = cylinder.frame();
        let r = cylinder.radius();
        let o = f.local(line.origin());
        let d = f.local_vector(line.direction());
        let (o2, d2) = (o.xy(), d.xy());
        if line.direction().is_parallel_within(f.z(), self.size(), self.tol) {
            let middle = o2 + d2 * ((self.t0 + self.t1) / 2.0);
            // Translation along the axis leaves the cylinder unchanged. Only the transverse travel counts.
            if self.stays_apart((middle.length() - r).abs(), d2.length() * ((self.t1 - self.t0) / 2.0)) {
                return Some(Ok(CurveSurfaceIntersection::default()));
            }
            return self.along_generator(self.u_in_range(middle.azimuth()), o.z, d.z);
        }
        let a = d2.dot(d2);
        let closest = -o2.dot(d2) / a;
        let rho = (o2 + d2 * closest).length();
        let depth = r - rho;
        // The depth by which the line reaches into the cylinder, against the tolerance, as for a conic and a plane.
        let candidates: Vec<(f64, Contact)> = match classify(depth, self.tol) {
            Comparison::Less => Vec::new(),
            Comparison::Within => vec![(closest, Contact::Tangential)],
            Comparison::Greater => {
                let half = sqrt(r * r - rho * rho) / sqrt(a);
                vec![
                    (closest - half, Contact::Transversal),
                    (closest + half, Contact::Transversal),
                ]
            }
        };
        let points = candidates
            .into_iter()
            .filter_map(|(t, contact)| {
                let l = o + d * t;
                self.lifted(t, Vec2::new(l.azimuth(), l.z), contact)
            })
            .collect();
        Some(Ok(self.finish(points, Vec::new())))
    }

    /// A circle or an ellipse against a cylinder. A circle about the axis gives a section wherever its line of
    /// constant v represents the whole arc, as on a cone, a sphere or a torus ([`Job::revolution`]).
    /// An ellipse that is an oblique plane section of the cylinder (within the linear resolution, see
    /// [`crate::create::on_cylinder`]) lies on it: the whole range a section on its exact sinusoid. Every other circle
    /// in a plane perpendicular to the axis (rule for directions) against the circle the cylinder cuts out of that
    /// plane, at the height v of the plane ([`Job::cross_section`]); otherwise, and for every other ellipse, the
    /// monotone pieces ([`Job::monotone`]).
    ///
    /// Sections concern the whole surface, including a full turn around the axis. They are
    /// trimmed by the loops of the caller's face, while isolated points are filtered by their feet in [`Job::lifted`].
    /// An overlap carries the parameter of the second curve across its seam, so a section stays one piece there.
    fn conic_cylinder(&self, cylinder: &Cylinder) -> Closed {
        let f = cylinder.frame();
        if let Curve::Circle(circle) = self.curve
            && let Some(found) = self.about_axis(circle, f)
        {
            return Some(Ok(found));
        }
        if let Some(pcurve) = on_cylinder(self.curve, cylinder) {
            return Some(Ok(self.finish(Vec::new(), vec![self.whole(pcurve, LINEAR_RESOLUTION)])));
        }
        self.cross_section(cylinder).or_else(|| self.monotone())
    }

    /// A circle against a cylinder by the whole circle the cylinder cuts out of the plane of the circle, if the plane
    /// is perpendicular to the axis (rule for directions); otherwise the general way. The general case of
    /// [`Job::conic_cylinder`]. Empty for an ellipse, which the monotone pieces decide in every position.
    fn cross_section(&self, cylinder: &Cylinder) -> Closed {
        if matches!(self.curve, Curve::Ellipse(_)) {
            return None;
        }
        let f = cylinder.frame();
        let plane = conic_frame(self.curve)?;
        if !plane.z().is_parallel_within(f.z(), self.size(), self.tol) {
            return None;
        }
        let v = f.local(plane.origin()).z;
        let section = Circle::new(
            Frame::from_axes(f.origin() + f.z() * v, f.x(), f.y(), f.z()),
            cylinder.radius(),
        );
        Some(self.along_line(&Curve::Circle(section), (0.0, TAU), ParameterAxis::U, v))
    }

    /// A curve against an extrusion whose profile lies in a plane perpendicular to its direction (as every extrusion
    /// of a sketch does): a line along the direction by the foot of the line in the plane of the profile; a curve in a
    /// plane perpendicular to the direction against the profile moved into that plane. Every other position by the
    /// general way.
    fn extrusion(&self, extrusion: &ExtrusionSurface) -> Closed {
        let d = extrusion.direction();
        let profile = extrusion.profile();
        let size = self.size();
        let profile_size = profile.bounding_box(self.uv.min.x, self.uv.max.x).diagonal();
        let perpendicular = |c: &Curve, size: f64| match c {
            Curve::Line(l) => l.direction().is_perpendicular_within(d, size, self.tol),
            Curve::Circle(_) | Curve::Ellipse(_) => {
                conic_frame(c).is_some_and(|f| f.z().is_parallel_within(d, size, self.tol))
            }
            Curve::Nurbs(_) | Curve::Surface(_) => false,
        };
        if !self.uv.min.x.is_finite() || !self.uv.max.x.is_finite() || !perpendicular(profile, profile_size) {
            return None;
        }
        let base = profile.eval(self.uv.min.x);
        if let Curve::Line(line) = self.curve
            && line.direction().is_parallel_within(d, size, self.tol)
        {
            let middle = line.eval((self.t0 + self.t1) / 2.0);
            let across = middle - d * (middle - base).dot(d);
            let (u, _) = project(profile, across, self.uv.min.x, self.uv.max.x);
            return self.along_generator(u, (line.origin() - profile.eval(u)).dot(d), line.direction().dot(d));
        }
        if !perpendicular(self.curve, size) {
            return None;
        }
        let v = (self.curve.eval(self.t0) - base).dot(d);
        let section = profile.transformed(&Transform::from_translation(d * v));
        Some(self.along_line(&section, (self.uv.min.x, self.uv.max.x), ParameterAxis::U, v))
    }

    /// The section of a line along a cylinder or extrusion on the generator at `u`, with v = v₀ + speed · t.
    /// Both the line and the image of this PCurve are affine in t. The norm of their difference is convex, so its
    /// maximum is at an end. The general intersection decides where that bound exceeds the tolerance or the
    /// projection along the generator is a point.
    ///
    /// # Preconditions
    /// The curve is a line and the surface is affine in v at `u`.
    fn along_generator(&self, u: f64, v0: f64, speed: f64) -> Closed {
        let direction = Vec2::new(0.0, speed);
        direction.normalized()?;
        let pcurve = PCurve::Line2(Line2::new(Vec2::new(u, v0), direction));
        let (deviation, _) = crate::check::worst_on_surface(self.curve, self.surface, &pcurve, &[self.t0, self.t1]);
        self.section_within(pcurve, deviation).map(Ok)
    }

    /// A closed form for the whole range only where the image of the PCurve stays within the tolerance.
    ///
    /// # Preconditions
    /// `deviation` bounds the distance at equal parameters over the requested range.
    fn section_within(&self, pcurve: PCurve, deviation: f64) -> Option<CurveSurfaceIntersection> {
        match classify(deviation, self.tol) {
            Comparison::Less | Comparison::Within => Some(self.finish(Vec::new(), vec![self.whole(pcurve, deviation)])),
            Comparison::Greater => None,
        }
    }

    /// The curve against `line`, a parameter line of the surface along `axis` at the value `at` of the other parameter
    /// over [s0, s1], whose parameter is that of `axis` (e.g. the cross section of a cylinder or an extrusion at the
    /// height v = `at`, parametrized by u): every point (t, s) lies at s along `axis` and `at` across it, every overlap
    /// of curves of the same type is a section on the line where the map s = ±t + c preserves the curve within the
    /// tolerance. Its deviation is measured at the same parameter, since even two circles can overlap only over
    /// short arcs with a nonlinear parameter map. Otherwise, and for different types, the section is fitted
    /// ([`Job::fitted`]).
    fn along_line(
        &self,
        line: &Curve,
        (s0, s1): (f64, f64),
        axis: ParameterAxis,
        at: f64,
    ) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let x = self.curve.intersect_curve(line, self.t0, self.t1, s0, s1, self.tol)?;
        let uv = |s: f64| {
            Vec2::ZERO
                .with_component(axis.index(), s)
                .with_component(axis.other().index(), at)
        };
        let points = x
            .points
            .iter()
            .filter_map(|p| self.lifted(p.t, uv(p.s), p.contact))
            .collect();
        let mut sections = Vec::with_capacity(x.overlaps.len());
        for o in &x.overlaps {
            if std::mem::discriminant(self.curve) != std::mem::discriminant(line) {
                sections.push(self.fitted(o.t0, o.t1, o.deviation)?);
                continue;
            }
            let rate = if o.same_direction { 1.0 } else { -1.0 };
            let direction = Vec2::ZERO.with_component(axis.index(), rate);
            let pcurve = PCurve::Line2(Line2::new(uv(o.s0 - rate * o.t0), direction));
            let deviation = crate::check::deviation_on_surface(self.curve, self.surface, &pcurve, o.t0, o.t1);
            match classify(deviation, self.tol) {
                Comparison::Less | Comparison::Within => sections.push(section(
                    o.t0,
                    o.t1,
                    pcurve,
                    larger_exact(
                        deviation,
                        o.deviation,
                        "the distances of the overlap and its parameter map",
                    ),
                )),
                Comparison::Greater => sections.push(self.fitted(o.t0, o.t1, o.deviation)?),
            }
        }
        Ok(self.finish(points, sections))
    }

    /// A line or a conic against a cone, a sphere or a torus, where it is a parameter line or lies in a plane through
    /// the axis; every other position by the monotone pieces ([`Job::monotone`]), on a spindle torus by the general
    /// way.
    ///
    /// - **A circle about the axis** (its axis along that of the surface by the rule for directions, its centre on it
    ///   within the tolerance) gives a section on the line of constant v through the foot of its middle,
    ///   u = φ + s · t, where the image of that line stays within tolerance over the range ([`Job::about_axis`]).
    /// - **A curve in a plane through the axis** (a conic whose normal is perpendicular to the axis by the rule for
    ///   directions and whose plane passes the origin of the surface within the tolerance; a line coplanar with the
    ///   axis within the tolerance, not on it): the nearest point of the surface to a point of that plane lies on the
    ///   profile of the surface in the plane, in one of its two half planes, so the curve meets the surface where it
    ///   meets the two profiles, the parameter lines of constant u in both halves (the circles of the tube of a torus,
    ///   the halves of the meridian of a sphere, the generators of a cone), each over its range on the surface. A
    ///   curve of the same type as a profile that lies on it is a section on its line of constant u.
    fn revolution(&self) -> Closed {
        let frame = match self.surface {
            Surface::Cone(c) => c.frame(),
            Surface::Sphere(s) => s.frame(),
            Surface::Torus(t) => t.frame(),
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Blend(_)
            | Surface::Offset(_) => {
                unreachable!("only a cone, a sphere and a torus are taken about their axis here")
            }
        };
        if let Curve::Circle(circle) = self.curve
            && let Some(found) = self.about_axis(circle, frame)
        {
            return Some(Ok(found));
        }
        self.meridian(frame)
            .map(|u| self.meridians(u))
            .or_else(|| self.monotone())
    }

    /// A circle about the axis of the surface of revolution (a cylinder, a cone, a sphere or a torus) with the frame
    /// `frame`, see [`Job::revolution`]. Decide separation by motion in the meridian plane and a section by its
    /// distance at equal parameters. Empty where neither bound decides.
    ///
    /// # Cost
    /// One inverse at the middle and two sinusoid ranges for the squared distance, no sampling.
    fn about_axis(&self, circle: &Circle, frame: &Frame) -> Option<CurveSurfaceIntersection> {
        let c = circle.frame();
        let off_axis = (c.origin() - frame.origin()).perpendicular_to(frame.z()).length();
        // The axis of the circle along that of the surface, and its centre within the tolerance of it.
        let near_axis = match classify(off_axis, self.tol) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        if !c.z().is_parallel_within(frame.z(), self.size(), self.tol) || !near_axis {
            return None;
        }
        let middle = (self.t0 + self.t1) / 2.0;
        let p = self.curve.eval(middle);
        let uv = self.surface.uv_of(p, Vec2::ZERO)?;
        // In the meridian plane every point is within `motion` of the parallel at the centre height with the
        // given radius. The tilt changes the height by at most r sin α and the radius by r (1 − |cos α|) ≤ r sin α.
        // Both the middle and any other point lie within this distance of the same place in that plane.
        let motion = off_axis + SQRT_2 * circle.radius() * c.z().cross(frame.z()).length();
        if self.stays_apart(p.dist(self.surface.eval(uv.x, uv.y)), 2.0 * motion) {
            return Some(CurveSurfaceIntersection::default());
        }
        let v = uv.y;
        let v = representative_in(v, self.uv.min.y, self.uv.max.y, self.surface.periods().1).unwrap_or(v);
        let turn = Turn::of(frame, c.x(), c.y());
        // u = φ + s · t, with φ moved by turns so that the middle of the section lies in the range of u.
        let phi = self.u_in_range(turn.phi + turn.sign * middle) - turn.sign * middle;
        let pcurve = Turn { phi, ..turn }.line(v);
        let (Curve::Circle(image), sign, phase) = pcurve.analytic_on(self.surface)? else {
            return None;
        };
        // At equal t the displacement is a + b cos t + d sin t. Its squared length is the sum of two waves, at t
        // and 2t. The sum of their upper bounds holds over the whole arc, also when the extrema differ.
        let a = c.origin() - image.frame().origin();
        let b = c.x() * circle.radius() - image.frame().radial(phase) * image.radius();
        let d = c.y() * circle.radius() - image.frame().radial_derivative(phase, 1) * (sign * image.radius());
        let constant = a.dot(a) + (b.dot(b) + d.dot(d)) / 2.0;
        let first = Wave::new(constant, 2.0 * a.dot(b), 2.0 * a.dot(d)).range(self.t0, self.t1);
        let second = Wave::new(0.0, (b.dot(b) - d.dot(d)) / 2.0, b.dot(d)).range(2.0 * self.t0, 2.0 * self.t1);
        let deviation = sqrt(first.plus(second).largest_magnitude());
        self.section_within(pcurve, deviation)
    }

    /// The angle u of a half plane through the axis of the surface with the frame `frame` in whose plane the curve
    /// lies, see [`Job::revolution`]; empty if it lies in none, or on the axis.
    fn meridian(&self, frame: &Frame) -> Option<f64> {
        let (o, z) = (frame.origin(), frame.z());
        let across = match self.curve {
            Curve::Circle(_) | Curve::Ellipse(_) => {
                let plane = conic_frame(self.curve).expect("a conic has a frame");
                let n = plane.z();
                let through = classify((plane.origin() - o).dot(n), self.tol) == Comparison::Within;
                if !through || !n.is_perpendicular_within(z, self.size(), self.tol) {
                    return None;
                }
                n.cross(z)
            }
            Curve::Line(line) => {
                let offset = line.origin() - o;
                if line.direction().is_parallel_within(z, self.size(), self.tol) {
                    offset.perpendicular_to(z)
                } else {
                    let n = line.direction().cross(z).normalized()?;
                    // The distance of the line from the plane through the axis against the tolerance.
                    match classify(offset.dot(n), self.tol) {
                        Comparison::Within => {}
                        Comparison::Less | Comparison::Greater => return None,
                    }
                    n.cross(z)
                }
            }
            Curve::Nurbs(_) | Curve::Surface(_) => return None,
        };
        // A curve within the tolerance of the axis lies in no half plane of its own.
        match classify(across.length(), self.tol) {
            Comparison::Greater => Some(frame.local_vector(across).xy().azimuth()),
            Comparison::Less | Comparison::Within => None,
        }
    }

    /// The curve in the plane through the axis at the angle `u` against the profiles of the surface in both half
    /// planes, see [`Job::revolution`].
    fn meridians(&self, u: f64) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let range = match self.surface {
            Surface::Torus(t) if t.is_spindle() => (-t.spindle_end(), t.spindle_end()),
            Surface::Torus(_) => (-PI, PI),
            Surface::Sphere(_) => (-FRAC_PI_2, FRAC_PI_2),
            // The generator from the apex outwards, as far as the farthest point of the curve from the apex.
            Surface::Cone(c) => {
                let apex = c.apex();
                let reach = self.curve.bounding_box(self.t0, self.t1);
                let far = largest_exact(
                    reach.corners().iter().map(|p| p.dist(apex)),
                    0.0,
                    "distances of the corners from the apex, the largest of which bounds the reach",
                );
                (c.apex_v(), c.apex_v() + far + self.tol)
            }
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Extrusion(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Blend(_)
            | Surface::Offset(_) => {
                unreachable!("only a cone, a sphere and a torus are taken about their axis here")
            }
        };
        let mut points = Vec::new();
        let mut sections = Vec::new();
        for half in [u, u + PI] {
            let at = self.u_in_range(half);
            let profile = self
                .surface
                .parameter_line(ParameterAxis::V, at)
                .expect("a line of constant u on a cone, a sphere or a torus exists everywhere");
            let x = self.along_line(&profile, range, ParameterAxis::V, at)?;
            points.extend(x.points);
            sections.extend(x.sections);
        }
        Ok(self.finish(points, sections))
    }

    /// An angle u moved by periods into the range of `uv` if a representative lies there, otherwise unchanged.
    fn u_in_range(&self, u: f64) -> f64 {
        if self.uv.min.x.is_finite() {
            representative_in(u, self.uv.min.x, self.uv.max.x, Some(TAU))
                .unwrap_or_else(|| representative_from(u, self.uv.min.x, TAU))
        } else {
            u
        }
    }

    /// The section over [t0, t1] with its curve in the parameter plane fitted with the same parameter
    /// ([`crate::GeometricAlgorithmsCurve::pcurve_on`]), where no closed form has it. Its deviation is the largest of
    /// `deviation` (the distance of the curve from the surface, as the caller measured it) and the distance of the
    /// curve from the image of the fit at the start values of the section, so that the error of the fit counts
    /// against the tolerance as the parametrization of a curve in the parameter plane asks.
    ///
    /// # Preconditions
    /// The curve lies on the surface within the tolerance over [t0, t1].
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] if the fit does not reach its accuracy.
    ///
    /// # Cost
    /// The fit, and one evaluation of curve, curve in the parameter plane and surface per start value.
    fn fitted(&self, t0: f64, t1: f64, deviation: f64) -> Result<CurveSurfaceSection, IntersectionError> {
        let closed = self.curve.period().is_some_and(|p| same_parameter(t1 - t0, p));
        let inverse = Inverse::new(self.surface);
        let start = self.fit_start(&inverse, t0, t1);
        let (pcurve, _) = pcurve_on_with(self.curve, &inverse, (t0, t1), closed, start)?;
        let off_fit = self.distance_from(&pcurve, t0, t1);
        let deviation = larger_exact(
            off_fit,
            deviation,
            "distances from the fit and of the curve, the larger of which is the deviation",
        );
        Ok(section(t0, t1, pcurve, deviation))
    }

    /// The section over [t0, t1] where the curve lies within the tolerance of the surface ([`Job::fitted`]), with the
    /// distances up to `largest`, the largest of the curve from the surface there, on either side as its origin.
    ///
    /// # Preconditions
    /// As for [`Job::fitted`]; `largest` ≥ 0.
    ///
    /// # Errors
    /// As for [`Job::fitted`].
    ///
    /// # Cost
    /// That of [`Job::fitted`].
    fn lying(&self, t0: f64, t1: f64, largest: f64) -> Result<CurveSurfaceSection, IntersectionError> {
        self.fitted(t0, t1, largest).map(|section| CurveSurfaceSection {
            origin: Origin::Within(Range::new(-largest, largest)),
            ..section
        })
    }

    /// The place on the surface where the fit of a section over [t0, t1] starts: the inverse of the surface at the point
    /// at t0 ([`Inverse::at`]), sought from its foot over `uv` ([`Job::projected`]), unrolled to the representative
    /// nearest 0 in a periodic direction, where the point lies within the tolerance of that foot. Where the surface
    /// reaches the point from more than one place (a blend along a half circle mirrored at the plane of its ends,
    /// whose continuation reaches the end of its own range through the other half), this is the place in `uv`, on
    /// which the points of the job lie ([`Job::located`]). A point farther from `uv`, the end of a section that runs
    /// on beyond it, takes the inverse over the region the surface is defined on.
    ///
    /// # Cost
    /// One projection over `uv` and one inverse.
    fn fit_start(&self, inverse: &Inverse<'_>, t0: f64, t1: f64) -> Vec2 {
        let (foot, distance) = self.projected(self.curve.eval(t0));
        let near = match classify(distance, self.tol) {
            Comparison::Less | Comparison::Within => Some(self.surface.unrolled(foot, Vec2::ZERO)),
            Comparison::Greater => None,
        };
        inverse.at(self.curve, t0, (t0, t1), near)
    }

    /// The largest distance of the curve from the image of `pcurve` on the surface at the same parameter, at the
    /// start values of [t0, t1] ([`samples`]): the deviation of a section with that curve in the parameter plane.
    ///
    /// # Cost
    /// One evaluation of the curve, of `pcurve` and of the surface per start value.
    fn distance_from(&self, pcurve: &PCurve, t0: f64, t1: f64) -> f64 {
        crate::check::worst_on_surface(self.curve, self.surface, pcurve, &samples(self.curve, t0, t1)).0
    }

    /// The whole range as a section with the curve of a carrier, where the general way would decide: the first of the
    /// carriers of the curve ([`Curve::carriers`]) and those the caller knows whose surface is the surface of the job
    /// with its parameters moved ([`Surface::parameter_shift_onto`]) and whose curve, moved with it, stays within
    /// the available data of the Surface over the requested range and lies within the
    /// tolerance of the curve at its start values ([`Job::distance_from`]). The curve moved by whole periods of the
    /// surface to where the fit of the general way starts, the inverse of the surface at t0 ([`Job::fitted`]); empty
    /// where no carrier serves.
    ///
    /// Within the tolerance it is the section of the general way: the curve lies on the surface over the whole range,
    /// and the curve of the carrier is a curve of it in the parameter plane with its deviation measured as that of a
    /// fit ([`Job::fitted`]).
    ///
    /// # Cost
    /// Per carrier a comparison of the surfaces; for one whose surface shifts onto that of the job, the held ranges
    /// of both, one PCurve box where the target covers less than the source, an evaluation of
    /// the curve, of the curve of the carrier and of the surface per start value, and on a periodic surface one inverse
    /// of the surface.
    fn carried(&self) -> Option<CurveSurfaceSection> {
        let mut carriers = self.curve.carriers().chain(self.known.iter().cloned());
        carriers.find_map(|carrier| {
            let shift = carrier.surface.parameter_shift_onto(self.surface)?;
            let pcurve = self.unrolled_as_fitted(carrier.pcurve.shifted(shift));
            // Equal Surface definitions can have data over different ranges. A Curve held on one copy is
            // reusable on the other where it too holds the PCurve, possibly only over this request.
            let held = self.surface.held_at_ends(Box2::unbounded());
            if !held.contains_box(&carrier.surface.held_at_ends(Box2::unbounded()).translated(shift))
                && !held.contains_box(&pcurve.bounding_box(self.t0, self.t1))
            {
                return None;
            }
            // Where a procedural Surface meets itself, a section in one window can pierce a disjoint
            // window. Measure against the requested piece when the known section misses it.
            if !self.surface.is_analytic() && self.uv.is_finite() {
                let region = pcurve.bounding_box(self.t0, self.t1);
                let (pu, pv) = self.surface.periods();
                let meets = |k: usize, period| {
                    let along = |b: Box2| Range::new(b.min.component(k), b.max.component(k));
                    !pm_geometry::periods_meeting(along(region), along(self.uv), period).is_empty()
                };
                // A budget comparable to refining a span on the way on patches. Each level can split either partner. A
                // crossing or a loose enclosure must fall back to the full search.
                if region.is_finite()
                    && (!meets(0, pu) || !meets(1, pv))
                    && !EnclosedSurface::new(self.surface, self.uv).is_apart_from_part(
                        self.curve,
                        (self.t0, self.t1),
                        self.tol,
                        [CURVE_PIECE_MAX_HALVINGS, PATCH_WAY_MAX_PAIRS],
                    )
                {
                    return None;
                }
            }
            let deviation = self.distance_from(&pcurve, self.t0, self.t1);
            match classify(deviation, self.tol) {
                Comparison::Less | Comparison::Within => Some(self.whole(pcurve, deviation)),
                Comparison::Greater => None,
            }
        })
    }

    /// `pcurve` moved by whole periods of a periodic surface so that it starts where the fit of the general way starts:
    /// at the representative of the section start ([`Job::fit_start`]).
    /// Unmoved on a surface without a period.
    ///
    /// # Cost
    /// On a periodic surface the start of the fit and one evaluation of `pcurve`.
    fn unrolled_as_fitted(&self, pcurve: PCurve) -> PCurve {
        let (pu, pv) = self.surface.periods();
        if pu.is_none() && pv.is_none() {
            return pcurve;
        }
        let start = self.fit_start(&Inverse::new(self.surface), self.t0, self.t1);
        self.surface.unrolled_pcurve(&pcurve, self.t0, start)
    }

    /// The general way (see the module): the signed distance at the start values; the whole range a section with a
    /// fitted curve in the parameter plane if the curve lies on the surface ([`Job::lying_on`]); otherwise sign
    /// changes are piercing points, extrema towards the surface touches within the tolerance and two piercings beyond
    /// it; points between which the curve stays within the tolerance are joined. On a surface the probes take over the
    /// whole curve (an extrusion, a blend surface), whether the curve lies on it over the whole range is asked of the
    /// probes ([`Job::check_whole`]).
    ///
    /// A start value on the surface (within [`PROJECTION_TARGET`], where the root search is done) is a point of its
    /// own, with its contact; the gaps beside it are searched from where the curve has left the surface
    /// ([`Job::off_surface`]). Taken as an end of a bracket, it would itself be the root the search returns, and a
    /// piercing inside the gap would be lost: e.g. a segment ending on a torus whose tube it enters a little before,
    /// the segment of the classification of a point towards the inner point of a face of a fillet.
    ///
    /// The start values lie on the spans of [`Job::probed_runs`] only.
    ///
    /// Where a carrier of the curve lies on the surface ([`Job::carried`]), its curve is the section, without probes.
    /// On a surface with a signed distance, for a curve with Taylor pieces, the band decides instead
    /// ([`Job::banded`]).
    ///
    /// The band and the probes each in a span of the trace of their way (`Band`, `General`).
    fn general(&self) -> Result<CurveSurfaceIntersection, IntersectionError> {
        use pm_trace::{Module, Span, Trace};
        if let Some(section) = self.carried() {
            return Ok(self.finish(Vec::new(), vec![section]));
        }
        if let Some(gap) = self.band_gap() {
            return Trace::span(Span::IntersectionWay("Band"), Module::GeometricAlgorithms, || {
                self.banded(&gap)
            });
        }
        Trace::span(Span::IntersectionWay("General"), Module::GeometricAlgorithms, || {
            if let Some(x) = self.on_patches() {
                return x;
            }
            let (runs, pruned) = self.probed_runs();
            self.general_over(&runs, pruned)
        })
    }

    /// [`Job::general`] with the start values on the runs of spans `runs`, `pruned` if they leave out a span of the
    /// curve.
    ///
    /// # Preconditions
    /// Every span left out lies farther than the tolerance from the surface over `uv`, on a surface with an inverse
    /// from the whole surface (see [`Job::probed_runs`]).
    fn general_over(&self, runs: &[Vec<f64>], pruned: bool) -> Result<CurveSurfaceIntersection, IntersectionError> {
        let runs: Vec<(Vec<f64>, Vec<Probe>)> = runs.iter().map(|spans| self.start_values(spans)).collect();
        self.decided(&runs, pruned)
    }

    /// [`Job::general_over`] from the runs of start values `runs`, each with its probes.
    ///
    /// # Preconditions
    /// As for [`Job::general_over`], for the parts of the range between the runs.
    fn decided(
        &self,
        runs: &[(Vec<f64>, Vec<Probe>)],
        pruned: bool,
    ) -> Result<CurveSurfaceIntersection, IntersectionError> {
        // A span left out lies beyond the tolerance of the surface, so the curve does not lie on it; with nothing left
        // out the spans are one run. A range no longer than the tolerance is no section whatever the curve does over
        // it: a curve that lies on the surface over less is a point of its crossing or touch, as in a part of the band
        // ([`Job::stretch_is_longer_than_tolerance`]).
        if !pruned && is_longer_than(self.curve, self.t0, self.t1, self.tol) {
            let whole = if self.probes_whole_curve() {
                self.check_whole(&runs[0].1)?
            } else {
                self.lying_on(&runs[0].0, &runs[0].1)?
            };
            if let Some(section) = whole {
                return Ok(self.finish(Vec::new(), vec![section]));
            }
        }
        let mut points: Vec<Found> = Vec::new();
        for (ts, probes) in runs {
            self.run_points(ts, probes, &mut points)?;
        }
        let points = self
            .join_shallow(points)
            .into_iter()
            .map(|found| {
                let contact = found
                    .contact
                    .unwrap_or_else(|| self.contact(found.point.t, found.point.uv));
                CurveSurfacePoint { contact, ..found.point }
            })
            .collect();
        let (points, sections) = self.parts_of_touches(points, runs)?;
        Ok(self.finish(points, sections))
    }

    /// The touches among `points` decided as the part of the band they lie in is decided (see the module): the curve
    /// lies on the surface over the part, a section with its curve in the parameter plane fitted, or the touch keeps
    /// its point. It keeps it where the part is curved (the curve bends against the surface with one sign at every
    /// place where it faces the surface and by more than the accuracy of the distance over the part,
    /// [`Job::curved_at`]), where the distance runs through the part ([`Job::runs_through`]), where the stretch on
    /// which the curve faces the surface is no longer than the tolerance ([`Job::stretch_is_longer_than_tolerance`]),
    /// and where there is no part to decide ([`Job::bracket_about`]).
    ///
    /// The curvature is asked first at the touch and at the start values from the last beyond the tolerance before it
    /// to the first after it, over the zone a touch of the curvature at the touch has: where the distance is curved
    /// there, the part, which lies in that bracket, is a touch without its borders. Otherwise the borders are sought
    /// ([`Job::part_about`]) and all asked at the touch, at the borders and at the start values between, over the
    /// longer half of the part.
    ///
    /// What the band proves by enclosures, this measures by probes, at the start values and at the borders: it serves
    /// the curves and surfaces the enclosures of the band do not reach (a curve on a surface, and a surface without a
    /// signed distance).
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] where the root search of a border fails (only for values that are not
    /// numbers); those of [`Job::fitted`] for a section.
    ///
    /// # Cost
    /// Per touch the second derivatives of the curve and the surface at the touch and at the start values of its
    /// bracket; where they do not decide, two root searches on the probes, a probe at each border and the derivatives
    /// there; per section its fit.
    fn parts_of_touches(
        &self,
        points: Vec<CurveSurfacePoint>,
        runs: &[(Vec<f64>, Vec<Probe>)],
    ) -> Result<(Vec<CurveSurfacePoint>, Vec<CurveSurfaceSection>), IntersectionError> {
        let mut kept = Vec::with_capacity(points.len());
        let mut sections = Vec::new();
        for p in points {
            // A touch in the section made from another touch of the same part is that section's ([`Job::finish`]).
            let in_section = sections
                .iter()
                .any(|s: &CurveSurfaceSection| Range::new(s.t0, s.t1).holds(p.t) == Placement::Within);
            let bracket = match p.contact {
                Contact::Tangential if !in_section => self.bracket_about(p.t, runs),
                Contact::Tangential | Contact::Transversal => None,
            };
            let Some(bracket) = bracket else {
                kept.push(p);
                continue;
            };
            let at_touch = (p.t, p.uv);
            // The zone of a touch of that curvature: where the distance stays within the tolerance on either side of
            // the surface, the depth of the touch counted with the tolerance.
            let depth = p.position.dist(self.surface.eval(p.uv.x, p.uv.y));
            let zone = self
                .surface
                .derivatives(p.uv.x, p.uv.y, 2)
                .normal_curvature_gap(&self.curve.derivatives(p.t, 2))
                .map(|gap| second_order_reach(gap, self.tol + depth));
            // The places where the curve faces the surface: those whose foot is not held on the rim of the range, where
            // the distance is that from the rim and the curve bends against nothing.
            let places = || {
                bracket
                    .ts
                    .iter()
                    .zip(bracket.probes)
                    .filter(|(_, q)| !q.held)
                    .map(|(&s, q)| (s, q.foot))
            };
            if zone.is_some_and(|reach| reach.is_finite() && self.curved_at(places().chain([at_touch]), reach)) {
                kept.push(p);
                continue;
            }
            let part = self.part_about(p.t, &bracket)?;
            let reach = larger_exact(
                p.position.dist(self.curve.eval(part.t0)),
                p.position.dist(self.curve.eval(part.t1)),
                "the halves of a part in space, the longer of which the curvature acts over; a tie changes nothing",
            );
            let faced = self.faced(&bracket, &part);
            let lies = !is_sliver(part.t0, part.t1)
                && self.stretch_is_longer_than_tolerance(&faced)
                && !self.curved_at(faced.iter().map(|&(s, q)| (s, q.foot)).chain([at_touch]), reach)
                && !self.runs_through(faced.iter().map(|&(_, q)| q.rate), reach);
            if !lies {
                kept.push(p);
                continue;
            }
            sections.push(self.lying(part.t0, part.t1, part.largest)?);
        }
        Ok((kept, sections))
    }

    /// The start values about the touch at t in `runs`, from the last beyond the tolerance before it to the first
    /// beyond it after it, with their probes: the part of the band the touch lies in ([`Part`]) and its borders.
    ///
    /// A border is a start value beyond the tolerance, on a side of the surface or beyond the rim of the range (its
    /// foot held there, [`Probe::side`] empty). Without one the part runs to the end of its run, which is no end of
    /// the part only at the seam of a closed curve ([`Job::is_closed`]), where the curve goes on at its other end; at
    /// the end of the range of an open curve and where the way on patches left out the curve beyond its places the
    /// bracket is empty and the touch keeps its point.
    ///
    /// Empty as well where t lies in no run, where the borders that have a side lie on different sides (the curve
    /// crosses the surface between them), and where every start value of the part within the tolerance has its foot
    /// held on the rim: the curve passes the rim of the range without facing the surface, a touch of the rim, which the
    /// question of the boundary of the face answers.
    ///
    /// # Cost
    /// A pass over the start values within the tolerance about t; no allocation.
    fn bracket_about<'r>(&self, t: f64, runs: &'r [(Vec<f64>, Vec<Probe>)]) -> Option<Bracket<'r>> {
        let not_after = |a: f64, b: f64| {
            compare_exact(a, b, "a parameter against a start value, both parameters of the curve") != Ordering::Greater
        };
        let (ts, probes) = runs.iter().find(|(ts, _)| {
            ts.first().is_some_and(|&a| not_after(a, t)) && ts.last().is_some_and(|&b| not_after(t, b))
        })?;
        let within = |p: &Probe| classify(p.distance, self.tol) != Comparison::Greater;
        let after = ts.partition_point(|&s| not_after(s, t));
        let before = (0..after).rev().find(|&i| !within(&probes[i]));
        let beyond = (after..ts.len()).find(|&j| !within(&probes[j]));
        let last = ts.len() - 1;
        // Without a border, a part runs to the end of its run. Where that is the end of the range, it is no end of the
        // part at the seam of a closed curve, and at the end of the range of an open curve the part keeps its point.
        // Elsewhere the way on patches left out the curve beyond its places, farther than the tolerance from the
        // surface: the end of the run is the border.
        let open_end = |at: f64, end: f64| same_parameter(at, end) && !self.is_closed();
        if (before.is_none() && open_end(ts[0], self.t0)) || (beyond.is_none() && open_end(ts[last], self.t1)) {
            return None;
        }
        if before.is_none() && beyond.is_none() && same_parameter(ts[0], self.t0) && same_parameter(ts[last], self.t1) {
            // The whole range lies within the tolerance at the start values: whether the curve lies on the surface over
            // it is the question of the whole range ([`Job::lying_on`]).
            return None;
        }
        let (i, j) = (before.unwrap_or(0), beyond.unwrap_or(last));
        let sides = [
            before.and_then(|i| probes[i].side()),
            beyond.and_then(|j| probes[j].side()),
        ];
        if let [Some(a), Some(b)] = sides
            && a != b
        {
            return None;
        }
        let bordered = [before.is_some(), beyond.is_some()];
        let inside = i + usize::from(bordered[0])..=j - usize::from(bordered[1]);
        if probes[inside].iter().all(|p| p.held) {
            return None;
        }
        Some(Bracket {
            ts: &ts[i..=j],
            probes: &probes[i..=j],
            bordered,
            after: after - i,
        })
    }

    /// The part of the band about the touch at t in `bracket`: from the border before it to the border after it, each
    /// the root of the distance against the tolerance between the end of the bracket and the nearest start value within
    /// the tolerance, or t where none lies between ([`Roots::find_in`] on the probes, to [`PROJECTION_TARGET`]); the
    /// distance is that from the surface over the range of the probes, from the rim of the range where the foot is held
    /// there ([`Probe::unsigned`]). Where the bracket has no border at an end the part ends at that start value. With the
    /// largest distance at the start values within it and at its borders.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] where a root search fails (only for values that are not numbers).
    ///
    /// # Cost
    /// Two root searches on the probes.
    fn part_about(&self, t: f64, bracket: &Bracket<'_>) -> Result<Part, IntersectionError> {
        let (ts, probes) = (bracket.ts, bracket.probes);
        let last = ts.len() - 1;
        // The distance less the tolerance: positive beyond the band, at most zero in it. The borders lie on the sides of
        // the surface or beyond its rim, and the distance is the same function there.
        let over = |s: f64| {
            let (distance, rate) = self.probe(s).unsigned();
            (distance - self.tol, rate)
        };
        let fail = |s: f64| IntersectionError::NotConverged(self.curve.eval(s));
        // The nearest start value within the band to each border, or the touch itself where none lies between.
        let [first, end] = [
            usize::from(bracket.bordered[0]),
            last - usize::from(bracket.bordered[1]),
        ];
        let first_in = if bracket.after > first { ts[first] } else { t };
        let last_in = if bracket.after <= end { ts[end] } else { t };
        let t0 = if bracket.bordered[0] {
            Roots::find_in(over, ts[0], first_in, PROJECTION_TARGET).map_err(|_| fail(ts[0]))?
        } else {
            ts[0]
        };
        let t1 = if bracket.bordered[1] {
            Roots::find_in(over, last_in, ts[last], PROJECTION_TARGET).map_err(|_| fail(ts[last]))?
        } else {
            ts[last]
        };
        let largest = largest_exact(
            probes[first..=end].iter().map(|p| p.distance).chain([self.tol]),
            0.0,
            "distances in the part of the band and the tolerance at its borders, the largest of which bounds them",
        );
        Ok(Part { t0, t1, largest })
    }

    /// The places of `part` where the curve faces the surface, ascending, with their probes: the start values of
    /// `bracket` between its borders whose foot is not held on the rim of the range, and the two borders of the part
    /// where theirs is not. At a place held on the rim the distance is that from the rim and the curve bends against
    /// nothing.
    ///
    /// # Cost
    /// Two probes at the borders; one allocation.
    fn faced(&self, bracket: &Bracket<'_>, part: &Part) -> Vec<(f64, Probe)> {
        let between = |s: f64| {
            compare_exact(s, part.t0, "a start value against a border, both parameters") == Ordering::Greater
                && compare_exact(s, part.t1, "a start value against a border, both parameters") == Ordering::Less
        };
        let inner = bracket
            .ts
            .iter()
            .zip(bracket.probes)
            .filter(|&(&s, q)| between(s) && !q.held)
            .map(|(&s, &q)| (s, q));
        let [first, last] = [part.t0, part.t1].map(|s| (s, self.probe(s)));
        let mut faced = Vec::with_capacity(bracket.ts.len());
        faced.extend([first].into_iter().filter(|(_, q)| !q.held));
        faced.extend(inner);
        faced.extend([last].into_iter().filter(|(_, q)| !q.held));
        faced
    }

    /// True if the places `faced` of a part ([`Job::faced`]) span a stretch of the curve longer than the tolerance
    /// ([`is_longer_than`], as for the section of a whole range): a curve that lies on the surface over less is a point
    /// of its crossing or touch, with the zone of the band about it. False where no place faces the surface.
    ///
    /// # Cost
    /// Three evaluations of the curve.
    fn stretch_is_longer_than_tolerance(&self, faced: &[(f64, Probe)]) -> bool {
        match (faced.first(), faced.last()) {
            (Some(&(a, _)), Some(&(b, _))) => is_longer_than(self.curve, a, b, self.tol),
            _ => false,
        }
    }

    /// True if the curve repeats after its range: the range of a closed curve (a ring edge) is a circle, its ends one
    /// place.
    fn is_closed(&self) -> bool {
        self.curve
            .period()
            .is_some_and(|p| same_parameter(self.t1 - self.t0, p))
    }

    /// True if the signed distance from the surface runs through a part of the band instead of lying in it: at every
    /// place the rate of the distance (`rates`, the signed distance along the curve at the places of the part where
    /// the curve faces the surface) leads one way by more than the accuracy of the distance over `reach`, a length in
    /// space. Where the rate vanishes at a place within that accuracy the curve runs along the surface there, and where
    /// it changes its sign the distance has an extremum in the part; neither is a monotone part.
    ///
    /// # Cost
    /// One classification per rate, up to the first that decides; no allocation.
    fn runs_through(&self, rates: impl Iterator<Item = f64>, reach: f64) -> bool {
        let mut way: Option<Comparison> = None;
        let mut rates = rates;
        rates.all(|rate| match classify(rate * reach, PROJECTION_TARGET) {
            Comparison::Within => false,
            side => *way.get_or_insert(side) == side,
        })
    }

    /// True if the distance from the surface is curved at `places` (each a parameter of the curve with its foot), as
    /// the band proves a touch ([`pm_numerics::Verdict::Curved`]): at every place the curve bends against the surface
    /// ([`pm_geometry::SurfaceDerivatives::normal_curvature_gap`] at the foot) with one sign, and by more than the
    /// accuracy of the distance over `reach`, a length in space: half the gap times its square beyond
    /// [`PROJECTION_TARGET`]. Otherwise the distance runs flat at a place (where the curve lies on the surface, or
    /// leaves it where the curvatures part), and a part about it is the band of a curve lying on the surface, as the
    /// band takes a part whose curvature it does not prove.
    ///
    /// # Cost
    /// The second derivatives of the curve and of the surface per place, up to the first that decides; no allocation.
    fn curved_at(&self, places: impl Iterator<Item = (f64, Vec2)>, reach: f64) -> bool {
        let mut sign: Option<Comparison> = None;
        let mut places = places;
        places.all(|(s, foot)| {
            let gap = self
                .surface
                .derivatives(foot.x, foot.y, 2)
                .normal_curvature_gap(&self.curve.derivatives(s, 2));
            let Some(gap) = gap else {
                return false;
            };
            match classify(gap * reach * reach / 2.0, PROJECTION_TARGET) {
                Comparison::Within => false,
                side => *sign.get_or_insert(side) == side,
            }
        })
    }

    /// The points of the general way on one run of start values `ts` with their probes `probes` (see
    /// [`Job::general`]), added to `points`; a start value on the surface or beside the range between neighbours on
    /// opposite sides without its contact yet ([`Found`]).
    ///
    /// Every decision is three-valued, by the rule of [`Lipschitz::isolate`]: a value within the target of its root
    /// search has no side. The place of a start value ([`Place`]) is judged against [`PROJECTION_TARGET`], the accuracy
    /// of the probe and the target of the search of a crossing: on the surface within it, a point (as the search would
    /// return it at once), and no side of a bracket; beside the range where the foot is held on its rim and the point
    /// lies in the tangent plane there, with no side either. The rate of the distance is judged by the change it makes
    /// over the gap to the neighbour against the same target, the angle between the curve and the surface times the
    /// lever of the gap ([`Probe::approach_rate_side`]): within it the distance is flat across the gap at that end, so
    /// an extremum of the gap lies at the end, within the target, and no search runs. The end takes it where it is a
    /// nearest approach to the surface ([`nearest_approaches`]: a stretch of such start values, each judged over the
    /// shorter of its gaps so that what a gap leaves to it it takes, between a rate towards the surface and one away
    /// from it; a start value beside the range counted on the side of its neighbours, [`approach_sides`], and none
    /// between neighbours on opposite sides): a touch on the start value where it lies within the tolerance. A start
    /// value beside the range between neighbours on opposite sides is no approach but the root of the offset along the
    /// normal, where the curve passes from one side to the other beyond the rim (the zero that
    /// [`nearest_approaches`] leaves it): a point where its distance from the rim lies within the tolerance, as a
    /// crossing found between start values, its contact decided by [`Job::contact`].
    /// Between two start values:
    ///
    /// - on opposite sides: a crossing, refined by the root search, unless the curve stays away
    ///   ([`Job::stays_away`]);
    /// - one of them on the surface (after [`Job::off_surface`] has moved it off where it could): nothing more; the
    ///   start value is a point, and the part of the gap where the curve still lies on the surface is its zone;
    /// - otherwise on one side, or beside the range at one end or both, with rates of the distance of opposite sides
    ///   beyond their tolerance: an extremum, found by the root search on the rate of the distance on that side (beside
    ///   the range at both ends on the distance itself); towards the surface (the distance falls from the first start
    ///   value) a touch within the tolerance, two piercings where it lies beyond the surface, and a touch where it lies
    ///   on it; nothing where the curve stays away;
    /// - otherwise nothing.
    ///
    /// A start value beside the range is no end of a bracket of a crossing and gives no side to a gap: its distance is
    /// that from the rim, and its sign the rounding of zero.
    ///
    /// Known limit: the start values assume one extremum per gap ([`Job::start_values`]). Where the rate at one end of
    /// a gap lies within its tolerance and the other end's beyond it, the extremum is taken at that end; a deeper one
    /// inside the gap, where the distance runs flat at the end and turns back before the other, would need a second
    /// extremum in the gap, and is not sought.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] where a root search fails.
    fn run_points(&self, ts: &[f64], probes: &[Probe], points: &mut Vec<Found>) -> Result<(), IntersectionError> {
        let n = ts.len();
        let fail = |t: f64| IntersectionError::NotConverged(self.curve.eval(t));
        // The contact of a start value on the surface is decided after the joining, as `None` here.
        let mut add = |t: f64, contact: Option<Contact>| {
            if let Some(point) = self.located(t, Contact::Transversal) {
                points.push(Found { point, contact });
            }
        };
        // The approaches of the signed distance, a start value beside the range counted on the side of its
        // neighbours ([`approach_sides`]); none where they lie on opposite sides.
        let counted = approach_sides(probes);
        let sides: Vec<Comparison> = probes
            .iter()
            .zip(&counted)
            .map(|(p, side)| match (p.place, side) {
                (Place::On { .. }, _) | (_, None) => Comparison::Within,
                (Place::Below | Place::Above | Place::Beside, Some(Side::Below)) => Comparison::Less,
                (Place::Below | Place::Above | Place::Beside, Some(Side::Above)) => Comparison::Greater,
            })
            .collect();
        let takes = nearest_approaches(ts, &sides, |i, lever| {
            let side = counted[i].expect("a start value off the surface with no side to count on is within the target");
            classify(probes[i].counted_on(side).1 * lever, PROJECTION_TARGET)
        });
        for i in 0..n {
            match (probes[i].place, counted[i]) {
                (Place::On { .. }, _) => add(ts[i], None),
                // Beside the range between neighbours on opposite sides: the curve passes from one side to the other
                // beyond the rim, and the start value, whose offset along the normal lies within the target, is the
                // root of that offset as the search of a crossing would return it at once ([`Job::crossing`]); a point
                // where its distance from the rim lies within the tolerance ([`Job::located`]), its contact open.
                (Place::Beside, None) => add(ts[i], None),
                (Place::Below | Place::Above | Place::Beside, _) => {
                    if takes[i] && classify(probes[i].distance, self.tol) == Comparison::Within {
                        // The extremum on the start value itself; one beside it is found by the search in its gap.
                        // Its contact by the rule of [`contact_of`] at the neighbouring start values, the shortcut of
                        // following the curve from it ([`Job::contact`]): they lie off the surface (a neighbour on it
                        // takes the approach itself), and at an end of the run the start value stands for its side.
                        let leaving = |h: Option<usize>| h.map_or_else(|| probes[i].leaving(), |h| probes[h].leaving());
                        let contact = contact_of([leaving(i.checked_sub(1)), leaving((i + 1 < n).then_some(i + 1))]);
                        add(ts[i], Some(contact));
                    }
                }
            }
            if i + 1 == n {
                continue;
            }
            let (ta, a) = match probes[i].place {
                Place::On { .. } => self.off_surface(ts[i], probes[i].foot, ts[i + 1]),
                Place::Below | Place::Above | Place::Beside => (ts[i], probes[i]),
            };
            let (tb, b) = match probes[i + 1].place {
                Place::On { .. } => self.off_surface(ts[i + 1], probes[i + 1].foot, ts[i]),
                Place::Below | Place::Above | Place::Beside => (ts[i + 1], probes[i + 1]),
            };
            // The side of the gap: that of its ends, of the one that has one where the other lies beside the range.
            let gap = match (a.place, b.place) {
                // An end still on the surface: its start value is a point, and the gap up to here its zone.
                (Place::On { .. }, _) | (_, Place::On { .. }) => continue,
                (Place::Below, Place::Above) | (Place::Above, Place::Below) => {
                    // A change of side away from the surface is no piercing: the foot of a probe over the range of a
                    // procedural surface jumps across the rim of the range, and the side with it.
                    if !self.stays_away((ta, &a), (tb, &b)) {
                        let t = self.crossing((ta, &a), (tb, &b)).map_err(|_| fail(ta))?;
                        add(t, Some(Contact::Transversal));
                    }
                    continue;
                }
                (Place::Below, Place::Below | Place::Beside) | (Place::Beside, Place::Below) => Some(Side::Below),
                (Place::Above, Place::Above | Place::Beside) | (Place::Beside, Place::Above) => Some(Side::Above),
                (Place::Beside, Place::Beside) => None,
            };
            let lever = (tb - ta).abs();
            let (ra, rb) = (a.approach_rate_side(lever), b.approach_rate_side(lever));
            // Where a rate lies within its tolerance, the extremum of the gap lies at that end, which takes it.
            if ra.is_opposite(rb) && !self.stays_away((ta, &a), (tb, &b)) {
                // Towards the surface: the distance falls from the first start value, a minimum of it (a maximum lies
                // above both ends).
                let towards = ra == Comparison::Less;
                self.extremum_points(((ta, a), (tb, b)), gap, towards, &mut add)?;
            }
        }
        Ok(())
    }

    /// The crossing of the surface between `a` and `b` (each a parameter with its probe), on opposite sides of it, or
    /// one of them on a side and the other beside the range ([`Job::extremum_points`]): the root of the offset along
    /// the normal ([`Probe`]) by the root search to [`PROJECTION_TARGET`], continuous across held feet, where the
    /// signed distance jumps between ±distance. An end whose offset along the normal lies within the target (beside
    /// the range) is the root itself, as the root search would return it. A root at a held foot lies in the tangent
    /// plane beyond the rim, at the distance from the rim, which the caller's [`Job::located`] judges.
    ///
    /// # Preconditions
    /// `ta` < `tb`. Neither lies on the surface; where neither lies beside the range, their offsets along the normal
    /// have opposite signs (their sides).
    ///
    /// # Errors
    /// Those of [`Roots::find_in_from`].
    fn crossing(&self, (ta, a): (f64, &Probe), (tb, b): (f64, &Probe)) -> Result<f64, SolveError> {
        assert!(
            compare_exact(
                ta,
                tb,
                "the ends of a bracket of the root search, ordered by the caller"
            ) == Ordering::Less,
            "a crossing is sought between ascending parameters, got {ta} and {tb}"
        );
        for (t, p) in [(ta, a), (tb, b)] {
            match classify(p.across, PROJECTION_TARGET) {
                Comparison::Within => return Ok(t),
                Comparison::Less | Comparison::Greater => {}
            }
        }
        let across = |x: f64| {
            let p = self.probe(x);
            (p.across, p.across_rate)
        };
        Roots::find_in_from(
            across,
            (ta, (a.across, a.across_rate)),
            (tb, (b.across, b.across_rate)),
            PROJECTION_TARGET,
        )
    }

    /// The points about the extremum of the distance between the start values `a` and `b` (each with its probe), on
    /// the side `gap` of the surface (empty where both lie beside the range) with rates of the distance of opposite
    /// sides ([`Job::run_points`]), added by `add`: the extremum by the root search on the rate of the distance
    /// counted on that side ([`Probe::counted_on`], on the distance itself without one); towards the surface
    /// (`towards`) a touch where it lies on the surface or within the tolerance, two piercings, one on each side of it,
    /// where it lies beyond the surface at a foot of the surface, each sought only where the curve does not stay away
    /// between the extremum and the start value ([`Job::stays_away`]). An extremum at a held foot has not crossed (the
    /// curve does not cross the surface beyond its rim), nor one on a side where the gap has none: a touch where it
    /// lies within the tolerance. The contact of a touch follows the rule of [`contact_of`]: at the ends of a gap with
    /// a side, which the curve leaves the extremum towards; by [`Job::contact`] where the gap has none, whose
    /// neighbours beyond it may lie on opposite sides. Where the search meets a rate within its accuracy
    /// ([`Probe::rate_accuracy`], at a foot held along a rim), the distance is flat there as far as the probes know
    /// it, and the search ends: the extremum is the best probe of the search (the nearest towards the surface, the
    /// farthest away from it), a touch where its distance lies within the tolerance.
    ///
    /// # Preconditions
    /// Neither `a` nor `b` lies on the surface, and neither has the side opposite to `gap`.
    ///
    /// # Errors
    /// [`IntersectionError::NotConverged`] where a root search fails.
    fn extremum_points(
        &self,
        ((ta, a), (tb, b)): ((f64, Probe), (f64, Probe)),
        gap: Option<Side>,
        towards: bool,
        add: &mut impl FnMut(f64, Option<Contact>),
    ) -> Result<(), IntersectionError> {
        let off = |p: &Probe| match p.place {
            Place::On { .. } => false,
            Place::Below | Place::Above | Place::Beside => p.side().is_none() || p.side() == gap,
        };
        assert!(
            off(&a) && off(&b),
            "an extremum is sought between start values off the surface on the side {gap:?}, got {a:?} and {b:?}"
        );
        let fail = |t: f64| IntersectionError::NotConverged(self.curve.eval(t));
        // Without a side of the gap the distance itself, as the side above counts it.
        let counted = gap.unwrap_or(Side::Above);
        // The best probe of the search (nearest towards the surface, farthest away from it) and the parameter where
        // the rate was flat within its accuracy, at which the search ends.
        let mut best: Option<(f64, Probe)> = None;
        let mut flat_at: Option<f64> = None;
        let rate = |x: f64| {
            let p = self.probe(x);
            let better = best.is_none_or(|(_, q)| {
                let order = compare_exact(
                    p.distance,
                    q.distance,
                    "distances of the probes of one search, the best of which is kept; on a tie the earlier",
                );
                order == if towards { Ordering::Less } else { Ordering::Greater }
            });
            if better {
                best = Some((x, p));
            }
            let (_, rate, bend) = p.counted_on(counted);
            // Where the rate is no more accurate than its accuracy (at a foot held along a rim), within it it is zero
            // as far as it is known: the distance runs flat there, and the search ends.
            match p.rate_accuracy.map(|accuracy| classify(rate, accuracy)) {
                Some(Comparison::Within) => {
                    flat_at = Some(x);
                    (0.0, bend)
                }
                Some(Comparison::Less | Comparison::Greater) | None => (rate, bend),
            }
        };
        let ends = [a, b].map(|p| {
            let (_, rate, bend) = p.counted_on(counted);
            (rate, bend)
        });
        let m = Roots::find_in_from(rate, (ta, ends[0]), (tb, ends[1]), 0.0).map_err(|_| fail(ta))?;
        // Flat within the accuracy of the rate: the extremum is known no closer than that stretch, and the best probe
        // of the search stands for it; whether it is a touch is decided by its distance. Otherwise the root of the
        // rate.
        let (m, extremum) = match (flat_at, best) {
            (Some(flat), Some(kept))
                if equal_exact(&flat, &m, "the parameter the search ends at is one it evaluated") =>
            {
                kept
            }
            (Some(_) | None, _) => (m, self.probe(m)),
        };
        // The contact of a touch at the extremum. With a side of the gap, the curve leaves the extremum towards ends
        // on that side or beside the range without crossing between: the rule of [`contact_of`] at the ends of the
        // gap, the shortcut of following the curve from the extremum ([`Job::contact`]), a touch. Without a side both
        // ends lie beside the range, and the start values beyond them may lie on opposite sides: followed.
        let touch = gap.map(|_| contact_of([a.leaving(), b.leaving()]));
        let crossed = match (extremum.place, gap) {
            // On the surface within the target: the curve touches it there.
            (Place::On { .. }, _) => {
                if towards {
                    add(m, touch);
                }
                return Ok(());
            }
            // Beyond the rim the curve has not crossed the surface, whatever its side there.
            (Place::Beside, _) | (Place::Below | Place::Above, None) => false,
            (Place::Below | Place::Above, Some(side)) => !extremum.held && extremum.side() != Some(side),
        };
        if !crossed {
            if towards && classify(extremum.distance, self.tol) == Comparison::Within {
                add(m, touch);
            }
            return Ok(());
        }
        for ((lo, p), (hi, q)) in [((ta, a), (m, extremum)), ((m, extremum), (tb, b))] {
            // As between start values, a change of side away from the surface is no piercing (the foot held on the
            // rim of the range jumps, and the side with it).
            if self.stays_away((lo, &p), (hi, &q)) {
                continue;
            }
            let t = self.crossing((lo, &p), (hi, &q)).map_err(|_| fail(lo))?;
            add(t, Some(Contact::Transversal));
        }
        Ok(())
    }

    /// Where the curve, from the start value t on the surface (its foot at `foot`) towards the start value `toward`,
    /// has left the surface: the first point at least [`CONTACT_PROBE_FACTOR`] tolerances from it, stepping as
    /// [`Job::contact`] does, with its probe; the middle of the gap if the curve stays nearer up to there. Between t
    /// and that point the curve lies in the zone of the point at t, where a piercing would be the same point. A step
    /// where a point of the surface near the last foot lies nearer than that ([`Job::nearer_than`]) has not left, and
    /// needs no probe.
    ///
    /// # Cost
    /// About log₂(gap / tolerance) steps at most, usually a few: per step a few evaluations of the surface where the
    /// curve stays near it, otherwise a probe.
    fn off_surface(&self, t: f64, foot: Vec2, toward: f64) -> (f64, Probe) {
        let probe = CONTACT_PROBE_FACTOR * self.tol;
        let half = (toward - t) / 2.0;
        let speed = self.curve.derivative(t).length();
        if compare_exact(speed, 0.0, "a speed, divided by where it is not zero") == Ordering::Greater {
            let direction = match compare_exact(
                half,
                0.0,
                "the direction of a step in the parameter, which is the sign of its length",
            ) {
                Ordering::Less => -1.0,
                Ordering::Equal | Ordering::Greater => 1.0,
            };
            let mut step = self.tol / speed;
            let mut near = foot;
            while compare_exact(
                step,
                half.abs(),
                "a step against the half gap, the bound of the stepping",
            ) == Ordering::Less
            {
                let x = t + step * direction;
                step *= PROBE_GROWTH;
                if let Some(uv) = self.nearer_than(x, near, probe) {
                    near = uv;
                    continue;
                }
                let p = self.probe(x);
                if has_left(p.distance, probe) {
                    return (x, p);
                }
                near = p.foot;
            }
        }
        let middle = t + half;
        (middle, self.probe(middle))
    }

    /// True if the curve stays farther than the tolerance (and the target of the projection) from the surface over
    /// `uv` between the start values `ta` and `tb` with their probes `a` and `b`, by the bound L of its speed there
    /// ([`CurveEval::derivative_bound`]): the distance from the surface changes by at most L per unit of t, so it
    /// stays above (|d(ta)| + |d(tb)| − L · (tb − ta)) / 2 in between ([`Lipschitz::excludes`]). Then a change of sign
    /// between them is no piercing and an extremum of the signed distance is neither a touch within the tolerance nor
    /// beside two piercings, and the general way need not seek them. False where the curve has no finite bound.
    ///
    /// Also where the way on patches found where the curve comes near the surface and the gap meets none of those
    /// places ([`Job::beyond_places`]): the patches certify the distance there.
    ///
    /// # Cost
    /// A bound of the speed of the curve: O(1) for the analytic curves, a pass over the pieces of the range otherwise.
    fn stays_away(&self, (ta, a): (f64, &Probe), (tb, b): (f64, &Probe)) -> bool {
        if self.beyond_places(ta, tb) {
            return true;
        }
        let Some(speed) = self.curve.derivative_bound(ta, tb).filter(|s| s.is_finite()) else {
            return false;
        };
        Lipschitz::excludes(
            (a.distance + b.distance) / 2.0,
            speed,
            (tb - ta).abs() / 2.0,
            self.tol + PROJECTION_TARGET,
        )
    }

    /// True if the way on patches found the places where the curve comes within their reach of the surface over `uv`
    /// ([`Job::on_patches`]) and [ta, tb] (in either order) meets none of them: there the curve stays farther than the
    /// tolerance from the surface over `uv`, as the reach of the places holds the deviations of the pieces and of the
    /// patches and the tolerance.
    ///
    /// # Cost
    /// O(places).
    fn beyond_places(&self, ta: f64, tb: f64) -> bool {
        let Some(places) = self.near.get() else {
            return false;
        };
        let gap = Range::spanning(ta, tb);
        !places.iter().any(|&(lo, hi)| {
            compare_exact(gap.lo(), hi, "a gap against a place, ends of pieces and start values") != Ordering::Greater
                && compare_exact(lo, gap.hi(), "a gap against a place, ends of pieces and start values")
                    != Ordering::Greater
        })
    }

    /// The contact at a point t of the curve on the surface (its foot at `foot`): the curve followed from it to each
    /// side until it lies [`CONTACT_PROBE_FACTOR`] tolerances from the surface, along its whole extension, and how it
    /// left there judged by [`contact_of`]: on a side of the surface, beside the range of the probes with no side
    /// ([`Place::Beside`]), or not at all, where it never leaves within the model space or the curve ends first (e.g. a
    /// line of a surface at the pole it starts from, with no point before it), or where it stands still at t. A step
    /// where a point of the surface near the last foot lies nearer than that ([`Job::nearer_than`]) has not left, and
    /// needs no probe.
    ///
    /// The whole extension of a curve whose data end ([`DomainLimit::EndOfData`]) is that of the object the data
    /// describe: beyond that end the curve is followed along what its definition has there, piece by piece as far as
    /// the steps go ([`Continuation::beyond`], from the continuation the caller knows). A curve ends there only where
    /// nothing continues it or its definition ends as well.
    ///
    /// # Cost
    /// About log₂(model space / tolerance) steps to each side at most, usually a few: per step a few evaluations of the
    /// surface where the curve stays near it, otherwise a probe. Beyond an end of the data, a piece of the
    /// continuation per step.
    fn contact(&self, t: f64, foot: Vec2) -> Contact {
        let probe = CONTACT_PROBE_FACTOR * self.tol;
        let speed = self.curve.derivative(t).length();
        if compare_exact(speed, 0.0, "a speed, divided by where it is not zero") == Ordering::Equal {
            return contact_of([Leaving::Stays, Leaving::Stays]);
        }
        let mut sides = [Leaving::Stays; 2];
        for (side, ahead) in sides.iter_mut().zip([false, true]) {
            let direction = if ahead { 1.0 } else { -1.0 };
            let mut step = self.tol / speed;
            let mut near = foot;
            // The piece of the curve beyond the end of its data on this side that the steps have reached.
            let mut more: Option<CurveContinuation> = None;
            while compare_exact(
                step * speed,
                2.0 * MODEL_EXTENT,
                "a way along the curve against the model space, the bound of the stepping",
            ) != Ordering::Greater
            {
                let x = t + direction * step;
                // Why what is followed ends before x, if it does: the curve itself, or the piece beyond its data,
                // which ends with its own data.
                let ends = match &more {
                    None if ahead => self.curve.domain(t, x).end,
                    None => self.curve.domain(x, t).start,
                    Some(piece) => {
                        let (lo, hi) = data_range(&piece.curve);
                        let past = if ahead {
                            compare_parameters(x, hi) == Comparison::Greater
                        } else {
                            compare_parameters(x, lo) == Comparison::Less
                        };
                        past.then_some(DomainLimit::EndOfData)
                    }
                };
                if let Some(limit) = ends {
                    let piece = (limit == DomainLimit::EndOfData)
                        .then(|| self.continuation())
                        .flatten()
                        .and_then(|continuation| continuation.beyond(more.as_ref(), usize::from(ahead), x).ok());
                    let Some(piece) = piece else {
                        break;
                    };
                    more = Some(piece);
                }
                let curve = more.as_ref().map_or(self.curve, |piece| &piece.curve);
                if let Some(uv) = self.nearer_than_on(curve, x, near, probe) {
                    near = uv;
                    step *= PROBE_GROWTH;
                    continue;
                }
                let p = self.probe_on(curve, x);
                near = p.foot;
                if has_left(p.distance, probe) {
                    *side = p.leaving();
                    break;
                }
                step *= PROBE_GROWTH;
            }
        }
        contact_of(sides)
    }

    /// What continues the curve beyond the ends of its data, as the caller knows it; asked once.
    fn continuation(&self) -> Option<Arc<dyn Continuation>> {
        self.continuation.get_or_init(|| (self.beyond)()).clone()
    }

    /// The whole range as a section of the general way, if the curve lies on the surface (see the module): within
    /// the tolerance of the whole surface at every start value; its curve in the parameter plane fitted. Empty where
    /// it does not. The probes measure the distance from the whole domain of an analytic surface ([`Job::probed`]),
    /// and from the range `uv` otherwise, which is at least the distance from the whole surface: where they are all
    /// within the tolerance the curve lies on the surface, where none is it does not come near the face; in between
    /// a NURBS, a sweep or a loft surface measures again without the range ([`crate::create::distance_along`]), from
    /// the foot of the first start value.
    ///
    /// # Preconditions
    /// The probes do not take the whole curve on the surface ([`Job::probes_whole_curve`]), which decides by them
    /// alone ([`Job::check_whole`]); the range is longer than the tolerance ([`is_longer_than`]).
    ///
    /// # Errors
    /// As for [`Job::fitted`].
    ///
    /// # Cost
    /// Nothing beyond the probes where no start value or every one comes within the tolerance, and on an analytic
    /// surface. On a NURBS, a sweep or a loft surface between, a Newton solve per start value up to the first beyond
    /// the tolerance. For a curve that lies on the surface, the fit.
    fn lying_on(&self, ts: &[f64], probes: &[Probe]) -> Result<Option<CurveSurfaceSection>, IntersectionError> {
        let within = |p: &Probe| classify(p.distance, self.tol) == Comparison::Within;
        if !probes.iter().any(within) {
            return Ok(None);
        }
        let largest = if probes.iter().all(within) {
            largest_exact(
                probes.iter().map(|p| p.distance),
                0.0,
                "distances at the start values, the largest of which is the deviation",
            )
        } else if !self.probes_whole_surface() {
            match distance_along(
                self.curve,
                self.surface,
                ts,
                (self.t0, self.t1),
                self.tol,
                probes[0].foot,
            ) {
                DistanceCheck::Exceeds(..) => return Ok(None),
                DistanceCheck::Within(largest) => largest,
            }
        } else {
            return Ok(None);
        };
        self.lying(self.t0, self.t1, largest).map(Some)
    }

    /// The whole range as a section on a surface the probes take over the whole curve ([`Job::probes_whole_curve`]):
    /// where the curve lies within the tolerance of the surface at every start value `probes` and at the denser start
    /// values of the range ([`Job::stays_within`]), its curve in the parameter plane fitted ([`Job::fitted`]), with the
    /// largest distance at the start values as the deviation the fit adds to; empty otherwise.
    ///
    /// # Preconditions
    /// The range is longer than the tolerance ([`is_longer_than`]).
    ///
    /// # Errors
    /// As for [`Job::fitted`].
    ///
    /// # Cost
    /// Nothing beyond the probes where one lies beyond the tolerance; otherwise the probes of [`Job::stays_within`] and
    /// the fit.
    fn check_whole(&self, probes: &[Probe]) -> Result<Option<CurveSurfaceSection>, IntersectionError> {
        let within = probes
            .iter()
            .all(|p| classify(p.distance, self.tol) == Comparison::Within);
        if !(within && self.stays_within(self.t0, self.t1)) {
            return Ok(None);
        }
        let largest = largest_exact(
            probes.iter().map(|p| p.distance),
            0.0,
            "distances at the start values, the largest of which is the deviation",
        );
        self.lying(self.t0, self.t1, largest).map(Some)
    }

    /// True if the curve stays within the tolerance of the surface at the start values of [lo, hi]. A start value
    /// where a point of the surface near the foot of the one before lies nearer than that ([`Job::nearer_than`]) needs
    /// no probe.
    fn stays_within(&self, lo: f64, hi: f64) -> bool {
        let reach = self.tol + PROJECTION_TARGET;
        let mut near: Option<Vec2> = None;
        samples(self.curve, lo, hi).into_iter().all(|t| {
            if let Some(uv) = near.and_then(|from| self.nearer_than(t, from, reach)) {
                near = Some(uv);
                return true;
            }
            let p = self.probe(t);
            near = Some(p.foot);
            classify(p.distance, reach) == Comparison::Within
        })
    }

    /// The (u, v) of a point of the surface over the range of the probes ([`Job::probed`]) that lies nearer than
    /// `reach` to the point of the curve at t, sought from `from` (the foot of a probe nearby) by up to
    /// [`NEARER_STEPS`] Gauss–Newton steps on the distance in the tangent plane
    /// ([`pm_geometry::SurfaceDerivatives::parameters_of`]), each kept in that range; empty where none comes that near,
    /// and on an analytic surface, whose probe is a closed form. Every point of the surface over that range bounds the
    /// distance of the probe from above, so where one lies nearer than `reach`, the probe at t would not reach it
    /// either.
    ///
    /// The walks along the curve where it runs on the surface ([`Job::off_surface`], [`Job::contact`],
    /// [`Job::stays_within`]) bound the distance with it and probe only where the bound does not decide; their
    /// decisions are those of the probes: a step has left the surface, or a start value lies beyond the tolerance, only
    /// where the probe says so.
    ///
    /// # Cost
    /// One evaluation of the curve; per point of the surface tried one evaluation of the surface, and of its first
    /// derivatives where a step follows: usually the derivatives at the start and the point after one step.
    fn nearer_than(&self, t: f64, from: Vec2, reach: f64) -> Option<Vec2> {
        self.nearer_than_on(self.curve, t, from, reach)
    }

    /// [`Job::nearer_than`] for the point at t of `curve`: the curve of the job, or more of it beyond the end of its
    /// data ([`Job::contact`]).
    fn nearer_than_on(&self, curve: &Curve, t: f64, from: Vec2, reach: f64) -> Option<Vec2> {
        if self.probes_whole_surface() {
            return None;
        }
        let range = self.probed();
        let point = curve.eval(t);
        let nearer = |at: Vec3| {
            compare_exact(
                point.dist(at),
                reach,
                "a distance from a point of the surface, a bound of the probe, against the bound of the walk",
            ) == Ordering::Less
        };
        let mut uv = range.held(from);
        let mut d = self.surface.derivatives(uv.x, uv.y, 1);
        if nearer(d.at(0, 0)) {
            return Some(uv);
        }
        // Each step is checked by the point alone; the derivatives for the next step only where it fails.
        for k in 1..NEARER_STEPS {
            uv = range.held(uv + d.parameters_of(point - d.at(0, 0))?);
            if nearer(self.surface.eval(uv.x, uv.y)) {
                return Some(uv);
            }
            if k + 1 < NEARER_STEPS {
                d = self.surface.derivatives(uv.x, uv.y, 1);
            }
        }
        None
    }

    /// Joins points between which the curve stays within the tolerance into one touch in the middle of the chain: the
    /// curve cuts the surface less deeply than the tolerance there, the case the closed forms report as one touch.
    /// A start value on the surface comes with its contact still open ([`Found`]); it is decided after the joining for
    /// the points that stay, and a joined chain is a touch whatever its points were.
    fn join_shallow(&self, mut points: Vec<Found>) -> Vec<Found> {
        points.sort_by(|x, y| {
            compare_exact(
                x.point.t,
                y.point.t,
                "parameters of points, sorted exactly: a tolerance would not be transitive",
            )
        });
        let mut joined: Vec<Found> = Vec::with_capacity(points.len());
        let mut chain_start = self.t0;
        for p in points {
            let close = joined
                .last()
                .is_some_and(|last| self.stays_within(last.point.t, p.point.t));
            if !close {
                chain_start = p.point.t;
                joined.push(p);
                continue;
            }
            let middle = (chain_start + p.point.t) / 2.0;
            if let (Some(last), Some(touch)) = (joined.last_mut(), self.located(middle, Contact::Tangential)) {
                *last = Found {
                    point: touch,
                    contact: Some(Contact::Tangential),
                };
            }
        }
        joined
    }
}

/// How many points of the surface [`Job::nearer_than`] tries from the foot of a nearby probe before it leaves the
/// distance to the probe: 3, the start and two Gauss–Newton steps. From the foot of a point a step of a walk away the
/// first step leaves an error of the second order in the step, the second one of the fourth; a point that still lies
/// beyond the reach then has left it or lies near another sheet, which the probe decides.
const NEARER_STEPS: usize = 3;

/// The start values about a touch of the general way, from the last beyond the tolerance before it to the first beyond
/// it after it ([`Job::bracket_about`]): the part of the band the touch lies in and its borders.
///
/// Invariant: `ts` and `probes` have the same length, at least 2; the first probe lies beyond the tolerance exactly
/// where `bordered[0]` says so, otherwise it is the first start value of a run, at the seam of a closed curve or where
/// the way on patches began its places, and the last probe likewise with `bordered[1]`; every other probe lies within
/// the tolerance; at least one of them within it faces the surface (its foot is not held on the rim of the range); the
/// borders that have a side lie on one side; `after` is the index of the first start value after the touch, in
/// [1, len − 1]. Established by [`Job::bracket_about`].
struct Bracket<'r> {
    ts: &'r [f64],
    probes: &'r [Probe],
    /// Whether the part has a border at its start and at its end.
    bordered: [bool; 2],
    after: usize,
}

/// The part of the band about a touch of the general way ([`Job::part_about`]).
///
/// Invariant: `t0` ≤ `t1`, the roots of the distance against the tolerance on both sides of the touch; `largest` ≥
/// the tolerance. Established by [`Job::part_about`].
struct Part {
    t0: f64,
    t1: f64,
    /// The largest distance at the start values of the part and at its borders.
    largest: f64,
}

/// A point of the general way with its contact, or without it yet where it is a start value on the surface or one
/// beside the range between neighbours on opposite sides ([`Job::run_points`]), whose contact [`Job::contact`] decides
/// once [`Job::join_shallow`] has kept it (see there).
struct Found {
    /// The point; its contact is that of `contact` where that is given.
    point: CurveSurfacePoint,
    /// The contact, empty while it is open.
    contact: Option<Contact>,
}

/// The most pairs of a piece of the curve and a node of the surface the way on patches lays out ([`Job::on_patches`])
/// before it leaves the job to the probes: 4,096. A curve that crosses a surface needs about log₂(size / piece) levels
/// of nodes per crossing, a few pairs per level; more pairs mean a curve that runs near the surface for a long way (a
/// touch along it, a section), which the probes decide as a whole. The same order as the places of one clip
/// ([`pm_geometry::APPROACH_MAX_PAIRS`]).
pub(crate) const PATCH_WAY_MAX_PAIRS: usize = 4096;

/// The most halvings of a span of the curve until its Taylor piece is fine enough ([`Job::curve_pieces`]): 16, a
/// piece 65,536 times shorter than its span. The deviation of a cubic Taylor piece falls with the fourth power of its
/// length, its ratio to the length with the third, about eightfold per halving, so from a deviation as large as the
/// span the share [`NODE_APPROXIMATION_SHARE`] is reached within a few halvings; more mean bounds that do not fall,
/// and the job takes the probes.
pub(crate) const CURVE_PIECE_MAX_HALVINGS: usize = 16;

/// A piece of the curve with its polynomial approximation ([`Curve::approximate`]).
struct CurvePiece {
    approximation: CurveApproximation,
    /// The diagonal of the box of the points of the piece.
    size: f64,
    /// The box along the chord of the piece that holds its points grown by its deviation and the tolerance
    /// ([`oriented_piece`]): what holds every point within the tolerance of the curve over the piece.
    oriented: OrientedBox,
}

/// The box along the chord from the first to the last of `points` (any frame about it, the axes of space where the
/// chord vanishes) that holds `points`, grown by `reach`: for a polynomial piece of a curve its control points, which
/// hold it, so that the box holds every point within `reach` of the piece. A piece oblique to the axes of space parts
/// from the oriented boxes of the nodes of a surface ([`pm_geometry::FirstOrderEnclosures`]) long before its box along
/// the axes does.
///
/// # Preconditions
/// `points` is not empty; `reach` ≥ 0.
///
/// # Cost
/// Three scalar products per point.
fn oriented_piece(points: &[Vec3], reach: f64) -> OrientedBox {
    let chord = points[points.len() - 1] - points[0];
    let axes = chord.normalized().map_or([Vec3::X, Vec3::Y, Vec3::Z], |e1| {
        let e2 = e1.any_perpendicular();
        [e1, e2, e1.cross(e2)]
    });
    let ranges = axes.map(|a| {
        let hull = Range::hull(points.iter().map(|&q| a.dot(q))).expect("a piece has a point");
        Range::new(hull.lo() - reach, hull.hi() + reach)
    });
    OrientedBox::new(axes, ranges)
}

impl Job<'_> {
    /// The pieces of the curve over [t0, t1] for the way on patches: per span that is no sliver ([`is_sliver`]) its
    /// Taylor piece, halved while its deviation exceeds [`NODE_APPROXIMATION_SHARE`] of its size. Empty where the
    /// pieces would not cover the range: where it has no span but slivers (a range of no width, or one within the
    /// parameter resolution), where the curve has no approximation or a piece stays coarse after
    /// [`CURVE_PIECE_MAX_HALVINGS`] halvings.
    ///
    /// # Cost
    /// An approximation per piece; one allocation.
    fn curve_pieces(&self) -> Option<Vec<CurvePiece>> {
        let mut pending: Vec<(f64, f64, usize)> = self
            .curve
            .spans(self.t0, self.t1)
            .windows(2)
            .rev()
            .filter(|w| !is_sliver(w[0], w[1]))
            .map(|w| (w[0], w[1], 0))
            .collect();
        if pending.is_empty() {
            return None;
        }
        let mut pieces = Vec::new();
        while let Some((lo, hi, depth)) = pending.pop() {
            let approximation = self.curve.approximate(lo, hi)?;
            let size = Box3::from_points(approximation.segment.hull()).diagonal();
            let coarse = compare_exact(
                approximation.deviation,
                NODE_APPROXIMATION_SHARE * size,
                "a certified bound against a share of the size of the piece, a choice of the search",
            ) == Ordering::Greater;
            if !coarse {
                let points: Vec<Vec3> = approximation.segment.hull().collect();
                let oriented = oriented_piece(&points, approximation.deviation + self.tol);
                pieces.push(CurvePiece {
                    approximation,
                    size,
                    oriented,
                });
                continue;
            }
            if depth == CURVE_PIECE_MAX_HALVINGS {
                return None;
            }
            let middle = (lo + hi) / 2.0;
            pending.push((middle, hi, depth + 1));
            pending.push((lo, middle, depth + 1));
        }
        Some(pieces)
    }

    /// The general way on the patches of the surface, where it applies: on a surface whose probes are general
    /// projections (a NURBS, a sweep or a loft surface, guided or not: not analytic, with an inverse), with a curve
    /// that has polynomial pieces ([`Curve::approximate`]), a curve on a surface among them. Runs of neighbouring
    /// pieces of the curve are paired with the nodes of the tree of the surface over `uv` ([`Tree`]) from the whole
    /// curve and its root, the larger of the two halved (a run in the middle, a node into its children), a run always
    /// where its node is a leaf or at the bottom: a pair falls away where the box of the run, grown by the deviations
    /// and the tolerance, misses the box of the node or parts from its oriented box (for a single piece the box along
    /// its chord, [`oriented_piece`], also from the oriented box of the patch grown by its deviation); a node with a
    /// patch that is not coarse is clipped against a single piece with the reach of both deviations and the tolerance
    /// ([`pm_geometry::Patch::approaches`]); any other node is split. The places found, sorted by t, form runs where
    /// they meet, and the probes of the general way decide the runs only, on the ranges of the places themselves
    /// ([`Job::start_values_about`], [`Job::general_over`]): outside them the curve stays farther than the tolerance from the
    /// surface over `uv`, where the probes find no point. No place at all: no point, and no section either, as the
    /// probes find a section only where one of them comes within the tolerance of the surface over `uv`.
    ///
    /// Empty (the probes decide the whole job) where the way does not apply, where the places cover the whole range
    /// (the curve may lie on the surface, a section, which the probes decide with the whole surface), where a node at
    /// the bottom has no patch, and beyond [`PATCH_WAY_MAX_PAIRS`]. A node with a coarse patch cut from its parent
    /// ([`Tree::of`]) takes its own before it is split where that is predicted to be fine ([`Tree::fine_on_refresh`])
    /// or the deviation exceeds the node, and a piece is clipped against the node's own patch only.
    ///
    /// # Errors
    /// Those of [`Job::general_over`] on the spans it decides.
    ///
    /// # Cost
    /// The pieces of the curve; per pair two boxes and up to two tests of oriented boxes, per node visited its
    /// enclosures and, where a single piece reaches it, its patch ([`Tree`]); per clip
    /// [`pm_geometry::Patch::approaches`]; the probes on the spans about the runs (see [`Job::beyond_places`]), with
    /// the preparation of the projection where there is one; one allocation for the boxes of the pieces.
    fn on_patches(&self) -> Option<Result<CurveSurfaceIntersection, IntersectionError>> {
        if self.probes_whole_surface() || self.probes_whole_curve() {
            return None;
        }
        let pieces = self.curve_pieces()?;
        let mut tree = Tree::of(self.surface, self.uv);
        let mut places: Vec<Approach> = Vec::new();
        let mut pairs = 0;
        let min_size = MIN_FEATURE_FACTOR * self.tol;
        let boxes: Vec<Box3> = pieces
            .iter()
            .map(|p| Box3::from_points(p.approximation.segment.hull()).expanded(p.approximation.deviation + self.tol))
            .collect();
        let union = |lo: usize, hi: usize| boxes[lo..hi].iter().fold(Box3::empty(), |b, x| b.union(x));
        let smaller = |a: &Box3, b: &Box3| {
            compare_exact(
                a.diagonal(),
                b.diagonal(),
                "the sizes of a run of pieces and of a node, the larger of which is split: a choice of the search",
            ) == Ordering::Less
        };
        // Pairs of a run of neighbouring pieces [lo, hi) with its box and a node.
        let mut stack = vec![(0, pieces.len(), union(0, pieces.len()), Tree::ROOT)];
        while let Some((lo, hi, curve_box, node)) = stack.pop() {
            pairs += 1;
            if pairs > PATCH_WAY_MAX_PAIRS {
                return None;
            }
            let exact = *tree.bounds(node);
            if !curve_box.intersects(&exact.space) {
                continue;
            }
            let oriented = if hi - lo > 1 {
                OrientedBox::from_box(&curve_box)
            } else {
                pieces[lo].oriented
            };
            if exact.exact.parts_from(&oriented, 0.0) {
                continue;
            }
            if tree.refresh_if_worth(node) {
                stack.push((lo, hi, curve_box, node));
                continue;
            }
            if hi - lo > 1 {
                // A run: halved where its node is a leaf, is at the bottom or is the smaller of the two, else the node.
                let leaf = tree.approximation(node).is_some() && !exact.is_coarse();
                let bottom = compare_exact(
                    exact.space.diagonal(),
                    min_size,
                    "the size of a node against the bound at which the subdivision stops, a bound of the search",
                ) == Ordering::Less;
                if leaf || bottom || smaller(&exact.space, &curve_box) {
                    let middle = (lo + hi) / 2;
                    stack.push((middle, hi, union(middle, hi), node));
                    stack.push((lo, middle, union(lo, middle), node));
                } else {
                    stack.extend(tree.children(node).map(|child| (lo, hi, curve_box, child)));
                }
                continue;
            }
            let piece = &pieces[lo];
            let bounds = *tree.with_patch(node);
            if !curve_box.intersects(&bounds.space)
                || (bounds.patched && bounds.oriented.parts_from(&piece.oriented, bounds.deviation))
            {
                continue;
            }
            // A piece is clipped against the node's own patch: the reach holds the deviation, and what it is wider by
            // becomes probes.
            if !bounds.is_coarse() && tree.refresh(node) {
                stack.push((lo, hi, curve_box, node));
                continue;
            }
            if let (Some(patch), false) = (tree.approximation(node), bounds.is_coarse()) {
                let reach = piece.approximation.deviation + bounds.deviation + self.tol;
                let size = larger_exact(
                    RIM_PLACE_SHARE * piece.size,
                    reach,
                    "a size of the places and the reach, the larger of which bounds them; a tie changes nothing",
                );
                places.extend(
                    patch
                        .approximation()
                        .patch
                        .approaches(&piece.approximation.segment, reach, size),
                );
                continue;
            }
            if compare_exact(
                bounds.space.diagonal(),
                min_size,
                "the size of a node against the bound at which the subdivision stops, a bound of the search",
            ) == Ordering::Less
            {
                // A node at the bottom without a patch: the probes decide.
                return None;
            }
            stack.extend(tree.children(node).map(|child| (lo, hi, curve_box, child)));
        }
        places.sort_by(|x, y| {
            compare_exact(
                x.t0,
                y.t0,
                "starts of places, ends of pieces of subdivisions, sorted exactly",
            )
            .then(compare_exact(
                x.t1,
                y.t1,
                "ends of places, ends of pieces of subdivisions, sorted exactly",
            ))
        });
        let runs = Approach::runs(&places);
        if let [run] = runs.as_slice()
            && compare_exact(run[0].t0, self.t0, "the start of a place against that of the range") != Ordering::Greater
            && compare_exact(
                run.iter()
                    .map(|p| p.t1)
                    .fold(self.t0, |a, b| larger_exact(a, b, "ends of places; a tie the same")),
                self.t1,
                "the end of the places against that of the range",
            ) != Ordering::Less
        {
            return None;
        }
        let ranges: Vec<(f64, f64)> = runs
            .iter()
            .map(|run| {
                let end = run.iter().map(|p| p.t1).fold(run[0].t1, |a, b| {
                    larger_exact(a, b, "ends of the places of a run, the last of which ends it")
                });
                (run[0].t0, end)
            })
            .collect();
        if ranges.is_empty() {
            return Some(Ok(self.finish(Vec::new(), Vec::new())));
        }
        self.near.set(ranges).expect("the places are found once per job");
        let runs = self.start_values_about(self.near.get().expect("set just now"));
        Some(self.decided(&runs, true))
    }

    /// The start values of the probes on the ranges `ranges` of the curve where the way on patches found its places,
    /// one run per range, each start value with its probe: the ends of the range and the start values of the general
    /// way that lie inside it ([`crate::curve_distance::distance_samples`] of the spans of the curve over the range of
    /// the job), each gap halved as [`Job::start_values`] halves it. The root searches between them run in brackets
    /// within the range.
    ///
    /// Outside the places the curve stays farther than the tolerance from the surface over `uv` (the reach of the
    /// places holds the deviations of the pieces and of the patches and the tolerance), so the signed distance has no
    /// root and no extremum within the tolerance there. The points are those of the general way on the whole spans
    /// within the tolerance; their last bits follow the brackets.
    ///
    /// # Cost
    /// The spans of the curve; per range a probe per start value in it and per halving; one allocation per range.
    fn start_values_about(&self, ranges: &[(f64, f64)]) -> Vec<(Vec<f64>, Vec<Probe>)> {
        let spans = self.curve.spans(self.t0, self.t1);
        let general = crate::curve_distance::distance_samples(&spans);
        ranges
            .iter()
            .map(|&(lo, hi)| {
                let lo = larger_exact(lo, self.t0, "a place against the start of the range, ends of pieces");
                let hi = smaller_exact(hi, self.t1, "a place against the end of the range, ends of pieces");
                let inside = general.iter().copied().filter(|&t| {
                    compare_exact(t, lo, "a start value against the start of a place, ends of pieces")
                        == Ordering::Greater
                        && compare_exact(t, hi, "a start value against the end of a place, ends of pieces")
                            == Ordering::Less
                });
                let base: Vec<(f64, Probe)> = inside.chain([hi]).map(|t| (t, self.probe(t))).collect();
                let (mut ts, mut probes) = (vec![lo], vec![self.probe(lo)]);
                self.halved_onto(&base, true, &mut ts, &mut probes);
                (ts, probes)
            })
            .collect()
    }
}

/// A section over [t0, t1] with its curve in the parameter plane and the deviation `deviation` as the construction
/// measures it (0 where the curve lies on the surface exactly); its tolerance, at least the linear resolution, is
/// [`CurveSurfaceSection::tolerance`].
fn section(t0: f64, t1: f64, pcurve: PCurve, deviation: f64) -> CurveSurfaceSection {
    CurveSurfaceSection {
        t0,
        t1,
        pcurve,
        deviation,
        origin: Origin::Constructed,
    }
}

/// The side each probe of a run counts on for the nearest approaches of the signed distance ([`Job::run_points`]):
/// its own where it has one; beside the range that of the probes with a side next to its stretch of probes beside
/// the range, on the side the stretch begins and ends on, as the side of a gap; empty where they lie on opposite
/// sides (the curve passes from one side to the other beyond the rim, no approach: the stretch holds the root of the
/// offset along the normal, which [`Job::run_points`] takes); above where neither has one (the distance itself). On
/// the surface the side does not count (its zero is the approach), and it is given as above.
///
/// # Cost
/// O(n) for n probes, one allocation.
fn approach_sides(probes: &[Probe]) -> Vec<Option<Side>> {
    let n = probes.len();
    let mut sides: Vec<Option<Side>> = probes.iter().map(|p| p.side().or(Some(Side::Above))).collect();
    let mut i = 0;
    while i < n {
        if probes[i].place != Place::Beside {
            i += 1;
            continue;
        }
        let mut j = i;
        while j + 1 < n && probes[j + 1].place == Place::Beside {
            j += 1;
        }
        let before = i.checked_sub(1).and_then(|h| probes[h].side());
        let after = (j + 1 < n).then(|| probes[j + 1].side()).flatten();
        let side = match (before, after) {
            (Some(x), Some(y)) if x != y => None,
            (Some(x), _) | (None, Some(x)) => Some(x),
            (None, None) => Some(Side::Above),
        };
        sides[i..=j].fill(side);
        i = j + 1;
    }
    sides
}

/// How the curve leaves the surface to one side of a point on it, as [`Job::contact`] follows it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Leaving {
    /// On a side of the surface.
    Side(Side),
    /// Beside the range of the probes, in the tangent plane beyond its rim, with no side ([`Place::Beside`]).
    Beside,
    /// Not at all: the curve never leaves within the model space, ends first, or stands still at the point.
    Stays,
}

/// The contact of a point of the curve on the surface from how the curve leaves it before and after the point
/// (`[before, after]`): piercing where it leaves on opposite sides, touching where it leaves on the same side or beside
/// the range on one side or both, and piercing where it does not leave to one side (the convention for a curve that
/// ends on the surface or lies on it to the end of the model space).
///
/// Beside the range is no side the curve passes to: a curve that leaves beside the rim, in the tangent plane beyond
/// it, has not gone over to the other side of the surface (the rim belongs to an edge, and the face beyond it counts a
/// passage there). So the rule gives at the rim what it gives for the same curve inside the range, where it leaves on
/// the side it came from.
///
/// # Cost
/// O(1).
fn contact_of(leaving: [Leaving; 2]) -> Contact {
    match leaving {
        [Leaving::Side(before), Leaving::Side(after)] if before != after => Contact::Transversal,
        [Leaving::Side(_) | Leaving::Beside, Leaving::Side(_) | Leaving::Beside] => Contact::Tangential,
        [Leaving::Stays, _] | [_, Leaving::Stays] => Contact::Transversal,
    }
}

/// True if the curve has left the surface at a point at the distance `distance`: at least `probe` from it, the
/// distance the stepping of the contact uses as its bound. The bound is the decision of the stepping, not a measured
/// tolerance: a point at it has left.
fn has_left(distance: f64, probe: f64) -> bool {
    compare_exact(
        distance,
        probe,
        "a distance against the probe distance, the bound of the stepping, which a point at it has reached",
    ) != Ordering::Less
}

/// How the foot of a probe is held on the rim of the range of the probes, because the nearest point of the surface lies
/// beyond it ([`Held::of`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Held {
    /// Held on a rim of constant v, along which it moves in u.
    AlongU,
    /// Held on a rim of constant u, along which it moves in v.
    AlongV,
    /// Held at a corner of the range, where it stays.
    Corner,
}

impl Held {
    /// How the foot `foot` of a probe over the range `range` is held, with `offset` the offset of the point of the
    /// curve from it and `normal` the normal of the surface there; empty for a foot of the surface. Held where the foot
    /// lies on the rim of the range (on an end of it in u or v, exactly: the projection holds the foot on the end
    /// itself) and the offset leaves the line of the normal by more than [`PROJECTION_TARGET`], |offset × n| > the
    /// target; along the rim it lies on, at a corner where it lies on both. A projection to a foot of the surface
    /// leaves the offset along the normal up to its target (its residual along the surface is below it), so within the
    /// target it is a foot of the surface, on the rim or not; so too where the offset itself is no longer than the
    /// target and its direction is not defined (the point lies on the surface at the rim), where the normal is the
    /// direction of the signed distance.
    ///
    /// # Preconditions
    /// `normal` has length 1.
    ///
    /// # Cost
    /// Four comparisons; a cross product and a length on the rim.
    fn of(foot: Vec2, range: Box2, offset: Vec3, normal: Vec3) -> Option<Held> {
        let on_end = |x: f64, lo: f64, hi: f64| {
            equal_exact(
                &x,
                &lo,
                "a foot on the end of its range, which the projection holds it on itself",
            ) || equal_exact(
                &x,
                &hi,
                "a foot on the end of its range, which the projection holds it on itself",
            )
        };
        let rim = match (
            on_end(foot.x, range.min.x, range.max.x),
            on_end(foot.y, range.min.y, range.max.y),
        ) {
            (true, true) => Held::Corner,
            (true, false) => Held::AlongV,
            (false, true) => Held::AlongU,
            (false, false) => return None,
        };
        match classify(offset.cross(normal).length(), PROJECTION_TARGET) {
            Comparison::Less | Comparison::Within => None,
            Comparison::Greater => Some(rim),
        }
    }
}

/// The frame of a conic, empty for every other curve.
fn conic_frame(curve: &Curve) -> Option<&Frame> {
    match curve {
        Curve::Line(_) | Curve::Nurbs(_) | Curve::Surface(_) => None,
        Curve::Circle(c) => Some(c.frame()),
        Curve::Ellipse(e) => Some(e.frame()),
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};
    use std::sync::Arc;

    use pm_geometry::{
        Cone, CurveChain, Ellipse, GuidedLoftSurface, LoftAnchor, LoftBlend, LoftGuidance, LoftGuide, LoftSection,
        LoftSurface, PCurveEval, SectionMap, Sphere, StretchMap, SurfaceCurve, Torus,
    };
    use pm_numerics::LINEAR_RESOLUTION;

    use super::*;
    use crate::curve_distance::distance_samples;
    use crate::surface_test_support::{frame, growing_blend};

    const TOL: f64 = LINEAR_RESOLUTION;

    fn ground() -> Surface {
        Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)))
    }

    fn cylinder() -> Surface {
        Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0))
    }

    fn line(origin: Vec3, direction: Vec3) -> Curve {
        Curve::Line(Line::new(origin, direction.normalized().expect("not zero")))
    }

    fn circle(centre: Vec3, axis: Vec3, radius: f64) -> Curve {
        Curve::Circle(Circle::new(frame(centre, axis), radius))
    }

    fn region() -> Box2 {
        Box2::new(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0))
    }

    fn around() -> Box2 {
        Box2::new(Vec2::new(0.0, -10.0), Vec2::new(TAU, 10.0))
    }

    fn intersect(c: &Curve, s: &Surface, (t0, t1): (f64, f64), uv: Box2) -> CurveSurfaceIntersection {
        intersect_surface(c, s, t0, t1, uv, TOL).expect("closed form")
    }

    fn general(c: &Curve, s: &Surface, (t0, t1): (f64, f64), uv: Box2) -> CurveSurfaceIntersection {
        Job::new(c, s, t0, t1, uv, TOL).general().expect("converges")
    }

    /// The entire curve lies within tolerance. Both ways must find a section, and the distance at equal parameters
    /// must stay within its reported deviation to the accuracy of projection.
    fn check_section(job: &Job<'_>) {
        let found = job.traced().expect("the intersection");
        let other = job.general().expect("the general intersection");
        for x in [found, other] {
            let [section] = x.sections.as_slice() else {
                panic!("expected one section, got {x:?}");
            };
            assert_eq!((section.t0, section.t1), (job.t0, job.t1));
            let at = distance_samples(&[job.t0, job.t1]);
            let (measured, t) = crate::check::worst_on_surface(job.curve, job.surface, &section.pcurve, &at);
            assert!(
                measured <= section.deviation + PROJECTION_TARGET,
                "{measured} at {t} for {section:?}"
            );
            assert!(section.deviation <= job.tol, "{section:?}");
        }
    }

    #[test]
    fn generator_sections_bound_the_distance_at_equal_parameters_on_both_representations() {
        let radius = 1.0;
        let surfaces = [
            Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), radius)),
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(
                circle(Vec3::ZERO, Vec3::Z, radius),
                Vec3::Z,
            ))),
        ];
        // Three resolutions for the curve and its supports. At either end a transverse step of one resolution
        // puts the generator beyond this tolerance at the larger offset, while the nearest foot stays within.
        let tol = 3.0 * TOL;
        for surface in surfaces {
            for offset in [2.0 * TOL, tol - TOL / 10.0] {
                let origin = Vec3::new(radius - offset, 0.0, 0.0);
                let axial = line(origin, Vec3::Z);
                check_section(&Job::new(&axial, &surface, -radius, radius, around(), tol));
                // Two slopes with the same transverse step, one short segment and one a thousand times longer.
                for speed in [0.5, 0.0005] {
                    let c = line(origin, Vec3::new(0.0, speed, sqrt(1.0 - speed * speed)));
                    let half = TOL / speed;
                    check_section(&Job::new(&c, &surface, -half, half, around(), tol));
                }
                // A perpendicular line segment shorter than the tolerance projects to one point along the
                // generator. The general intersection decides whether the contact is a touch or a section.
                let across = line(origin, Vec3::Y);
                let job = Job::new(&across, &surface, -TOL, TOL, around(), tol);
                assert!(job.closed_form().is_none());
                let contact = job.general().expect("a short contact");
                assert_eq!(contact.sections.len() + contact.points.len(), 1);
                assert_eq!(job.traced(), Ok(contact));
            }
        }
    }

    #[test]
    fn separation_along_a_symmetry_agrees_with_the_general_intersection() {
        // A generator and a parallel both two resolutions away from the cylinder. Neither needs subdivision.
        let s = cylinder();
        let radius = 2.0 + 2.0 * TOL;
        let generator = line(Vec3::X * radius, Vec3::Z);
        let parallel = circle(Vec3::ZERO, Vec3::Z, radius);
        for curve in [&generator, &parallel] {
            let job = Job::new(curve, &s, 0.0, TAU, around(), TOL);
            let x = job.closed_form().expect("a closed form").expect("separated");
            assert!(x.points.is_empty() && x.sections.is_empty());
            assert_eq!(job.general(), Ok(x));
        }
    }

    #[test]
    fn a_circle_in_a_tangent_plane_of_a_cylinder_touches_it_whatever_the_rounding_at_the_seam_of_its_period() {
        // The circle lies in a tangent plane of the cylinder and runs along the generator a quarter turn from its
        // start: a touch of fourth order, where the derivative of the squared distance from the axis has two roots a
        // rounding apart, the first stops of the closed form. The signed distance there is zero but for the rounding,
        // whose sign at the parameter and one period on differs for some of the positions, about one in two hundred.
        const POSITIONS: u32 = 1000;
        let (tube, radius) = (0.5, 2.0);
        for k in 0..POSITIONS {
            let (s, c) = pm_numerics::sin_cos(f64::from(k) * 0.031);
            let axis = Vec3::new(c, s, 0.4).normalized().expect("not zero");
            let f = frame(Vec3::new(4.3 * c, -10.5 * s, 0.7), axis);
            let surface = Surface::Cylinder(Cylinder::new(f, tube));
            let touch = f.origin() + f.x() * tube;
            let plane = Frame::from_axes(touch + f.y() * radius, f.z(), -f.y(), f.x());
            let x = intersect(
                &Curve::Circle(Circle::new(plane, radius)),
                &surface,
                (0.0, TAU),
                around(),
            );
            let [point] = x.points.as_slice() else {
                panic!("expected one touch at position {k}, got {x:?}");
            };
            assert_eq!(point.contact, Contact::Tangential, "position {k}: {x:?}");
            // At the arc length s from the touch the circle is s² / (2 · radius) from the generator in the plane, so
            // s⁴ / (8 · radius² · tube) from the cylinder: the touch is somewhere where that is within the tolerance.
            let zone = pm_numerics::sqrt(pm_numerics::sqrt(8.0 * radius * radius * tube * TOL));
            assert!(point.position.coincides(touch, zone), "position {k}: {x:?}");
        }
    }

    #[test]
    fn a_circle_offset_from_the_axis_needs_the_error_of_its_actual_latitude() {
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 1.0));
        // At latitude π/3, the foot at the middle of the arc shifts the parallel toward that end. Its opposite
        // point can miss the circle by more than the tolerance even when every nearest foot is well within it.
        for offset in [TOL / 3.0, 2.0 * TOL / 3.0] {
            for axis in [Vec3::Z, -Vec3::Z] {
                let c = circle(Vec3::new(offset, 0.0, sqrt(3.0) / 2.0), axis, 0.5);
                check_section(&Job::new(&c, &sphere, 0.0, TAU, around(), TOL));
            }
        }
    }

    /// How far two touches of the same place may lie apart along the curves: where a curve touches a surface whose
    /// curvature differs from its own by about 1/mm, they stay within the tolerance over about √(2 · tol) ≈ 5·10⁻³ mm
    /// to each side, and anywhere in that zone is the same touch.
    const TOUCH_ZONE: f64 = 1e-2;

    /// The closed form and the general way give the same points with the same contact (crossings within the
    /// tolerance, touches within their zone), and every point lies on both within the tolerance.
    fn agree(c: &Curve, s: &Surface, range: (f64, f64), uv: Box2) -> CurveSurfaceIntersection {
        let closed = intersect(c, s, range, uv);
        let other = general(c, s, range, uv);
        assert_eq!(closed.points.len(), other.points.len(), "{closed:?} against {other:?}");
        for (p, q) in closed.points.iter().zip(&other.points) {
            let apart = match p.contact {
                Contact::Transversal => 2.0 * TOL,
                Contact::Tangential => TOUCH_ZONE,
            };
            assert!(
                p.position.dist(q.position) <= apart && p.contact == q.contact,
                "{p:?} against {q:?}"
            );
            assert!(
                s.eval(p.uv.x, p.uv.y).dist(p.position) <= TOL,
                "{p:?} lies on the surface"
            );
            assert!(c.eval(p.t).dist(p.position) == 0.0);
        }
        closed
    }

    /// Asserts that the section lies on the curve and on the surface at the same parameter.
    fn on_both(c: &Curve, s: &Surface, section: &CurveSurfaceSection) {
        for k in 0..=4 {
            let t = section.t0 + (section.t1 - section.t0) * (k as f64 / 4.0);
            let uv = section.pcurve.eval(t);
            assert!(s.eval(uv.x, uv.y).dist(c.eval(t)) <= 1e-9, "at {t}");
        }
    }

    #[test]
    fn a_line_within_the_tolerance_but_beyond_the_resolution_of_a_plane_lies_in_it() {
        // 1.5 resolutions above the ground, with the tolerance of an edge and a face, two resolutions.
        let tol = 2.0 * TOL;
        let above = line(Vec3::new(1.0, 0.0, 1.5 * TOL), Vec3::Y);
        let x = intersect_surface(&above, &ground(), 0.0, 5.0, region(), tol).expect("closed form");
        assert!(x.points.is_empty());
        assert_eq!(x.sections.len(), 1);
        let section = &x.sections[0];
        assert!((section.deviation - 1.5 * TOL).abs() < 1e-12, "{}", section.deviation);
        for t in [0.0, 2.5, 5.0] {
            let uv = section.pcurve.eval(t);
            assert!(ground().eval(uv.x, uv.y).dist(above.eval(t)) <= tol, "at {t}");
        }
    }

    #[test]
    fn a_perpendicular_segment_wholly_inside_the_plane_band_has_no_regular_section() {
        let curve = line(Vec3::ZERO, Vec3::Z);
        let result = intersect_surface(&curve, &ground(), -TOL / 2.0, TOL / 2.0, region(), TOL);
        assert!(matches!(result, Err(IntersectionError::Unsupported(_))));
    }

    #[test]
    fn a_line_pierces_a_plane_once_or_lies_in_it() {
        let slanted = line(Vec3::new(1.0, 2.0, -3.0), Vec3::new(0.0, 0.6, 0.8));
        let x = agree(&slanted, &ground(), (0.0, 10.0), region());
        assert_eq!(x.points.len(), 1);
        assert!((x.points[0].t - 3.75).abs() < 1e-12);
        assert_eq!(x.points[0].contact, Contact::Transversal);
        assert!(agree(&slanted, &ground(), (0.0, 3.0), region()).points.is_empty());
        let flat = line(Vec3::new(1.0, 0.0, 0.0), Vec3::Y);
        let x = intersect(&flat, &ground(), (0.0, 5.0), region());
        assert!(x.points.is_empty());
        assert_eq!(x.sections.len(), 1);
        on_both(&flat, &ground(), &x.sections[0]);
        assert!(
            intersect(&line(Vec3::Z, Vec3::Y), &ground(), (0.0, 5.0), region())
                .sections
                .is_empty()
        );
    }

    #[test]
    fn the_foot_outside_the_range_drops_a_point() {
        let slanted = line(Vec3::new(1.0, 2.0, -3.0), Vec3::new(0.0, 0.6, 0.8));
        let small = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(0.5, 0.5));
        assert!(intersect(&slanted, &ground(), (0.0, 10.0), small).points.is_empty());
    }

    #[test]
    fn a_tilted_circle_pierces_twice_touches_or_misses_a_plane() {
        let through = circle(Vec3::new(0.0, 0.0, 1.0), Vec3::Y, 2.0);
        let x = agree(&through, &ground(), (0.0, TAU), region());
        assert_eq!(x.points.len(), 2);
        assert!(
            x.points
                .iter()
                .all(|p| p.contact == Contact::Transversal && p.position.z.abs() < 1e-12)
        );
        let touching = circle(Vec3::new(0.0, 0.0, 2.0 + 0.5 * TOL), Vec3::Y, 2.0);
        let x = agree(&touching, &ground(), (0.0, TAU), region());
        assert_eq!(x.points.len(), 1);
        assert_eq!(x.points[0].contact, Contact::Tangential);
        let above = circle(Vec3::new(0.0, 0.0, 3.0), Vec3::Y, 2.0);
        assert!(agree(&above, &ground(), (0.0, TAU), region()).points.is_empty());
        let flat = circle(Vec3::new(1.0, 1.0, 0.0), Vec3::Z, 2.0);
        let x = intersect(&flat, &ground(), (0.0, TAU), region());
        assert_eq!(x.sections.len(), 1);
        on_both(&flat, &ground(), &x.sections[0]);
    }

    /// Asserts that a fitted section lies on the curve and on the surface at the same parameter within its tolerance
    /// (its deviation as measured at the start values, at least the linear resolution), and that the deviation is
    /// within the tolerance of the intersection.
    fn fitted_on_both(c: &Curve, s: &Surface, section: &CurveSurfaceSection) {
        assert!(section.deviation <= TOL, "{section:?}");
        for k in 0..=64 {
            let t = section.t0 + (section.t1 - section.t0) * (k as f64 / 64.0);
            let uv = section.pcurve.eval(t);
            let d = s.eval(uv.x, uv.y).dist(c.eval(t));
            assert!(d <= section.tolerance(), "at {t}: {d} beyond {}", section.tolerance());
        }
    }

    /// The general way on the job of `c` against `s`.
    fn job<'g>(c: &'g Curve, s: &'g Surface, (t0, t1): (f64, f64), uv: Box2) -> Job<'g> {
        Job {
            curve: c,
            surface: s,
            t0,
            t1,
            uv,
            tol: TOL,
            probing: OnceCell::new(),
            prepared: None,
            general_position: true,
            near: OnceCell::new(),
            known: &[],
            beyond: &nothing_beyond,
            continuation: OnceCell::new(),
        }
    }

    /// The section of the closed form and the fitted one of the general way cover the same range, and their curves in
    /// the parameter plane give the same points within the tolerance.
    fn sections_agree(c: &Curve, s: &Surface, range: (f64, f64), uv: Box2) -> CurveSurfaceSection {
        let closed = intersect(c, s, range, uv);
        let fitted = job(c, s, range, uv).general().expect("the fit converges");
        assert!(
            closed.points.is_empty() && fitted.points.is_empty(),
            "{closed:?} {fitted:?}"
        );
        assert_eq!((closed.sections.len(), fitted.sections.len()), (1, 1));
        let (exact, general) = (&closed.sections[0], &fitted.sections[0]);
        assert!(matches!(general.pcurve, PCurve::Nurbs2(_)), "the general way fits");
        assert_eq!((exact.t0, exact.t1), (general.t0, general.t1));
        fitted_on_both(c, s, general);
        for k in 0..=16 {
            let t = exact.t0 + (exact.t1 - exact.t0) * (k as f64 / 16.0);
            let (a, b) = (exact.pcurve.eval(t), general.pcurve.eval(t));
            assert!(s.eval(a.x, a.y).dist(s.eval(b.x, b.y)) <= TOL, "at {t}");
        }
        general.clone()
    }

    #[test]
    fn a_section_of_the_general_way_is_the_whole_range_with_a_fitted_curve_as_the_closed_forms_have_it() {
        // A circle in the plane, about the axis of a sphere, and an oblique section of a cylinder, each against the
        // exact curve of its closed form.
        let flat = circle(Vec3::new(1.0, 1.0, 0.0), Vec3::Z, 2.0);
        sections_agree(&flat, &ground(), (0.0, TAU), region());
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::new(1.0, 0.0, -1.0), Vec3::Z), 3.0));
        let range = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
        let (s, c) = pm_numerics::sin_cos(0.4);
        let latitude = circle(Vec3::new(1.0, 0.0, -1.0 + 3.0 * s), -Vec3::Z, 3.0 * c);
        sections_agree(&latitude, &sphere, (0.5, 2.5), range);
        let (s, c) = pm_numerics::sin_cos(0.7);
        let normal = Vec3::new(s, 0.0, c);
        let major = Vec3::new(c, 0.0, -s);
        let oblique = Curve::Ellipse(Ellipse::new(
            Frame::from_axes(Vec3::new(0.0, 0.0, 1.0), major, Vec3::Y, normal),
            2.0 / c,
            2.0,
        ));
        let section = sections_agree(&oblique, &cylinder(), (0.0, TAU), around());
        assert_eq!(section.pcurve.period(), None, "it winds once around the cylinder");
    }

    #[test]
    fn a_curve_on_a_surface_without_a_closed_form_gets_a_fitted_section() {
        // A great circle tilted against the axis of the sphere is no parameter line.
        let tilted = circle(Vec3::ZERO, Vec3::new(1.0, 0.0, 1.0), 3.0);
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 3.0));
        let range = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
        let x = intersect(&tilted, &sphere, (0.0, TAU), range);
        assert!(x.points.is_empty() && x.sections.len() == 1, "{x:?}");
        assert_eq!((x.sections[0].t0, x.sections[0].t1), (0.0, TAU));
        fitted_on_both(&tilted, &sphere, &x.sections[0]);
        // The same circle lifted off the sphere by more than the tolerance only touches it nowhere.
        let lifted = circle(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 1.0), 3.0 + 10.0 * TOL);
        assert!(intersect(&lifted, &sphere, (0.0, TAU), range).sections.is_empty());
    }

    #[test]
    fn a_section_reaches_beyond_the_range_of_the_face_on_the_whole_surface() {
        // An oblique section of the cylinder of which only the lowest part lies in the range of the face (v up to
        // 0.5): the whole range lies on the surface, and the section is not clipped. In the general way the curve
        // comes within the tolerance of the face at one start value only.
        let (s, c) = pm_numerics::sin_cos(0.7);
        let oblique = Curve::Ellipse(Ellipse::new(
            Frame::from_axes(
                Vec3::new(0.0, 0.0, 2.0),
                Vec3::new(c, 0.0, -s),
                Vec3::Y,
                Vec3::new(s, 0.0, c),
            ),
            2.0 / c,
            2.0,
        ));
        let low = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU, 0.5));
        let x = job(&oblique, &cylinder(), (0.0, FRAC_PI_2), low)
            .general()
            .expect("the fit converges");
        assert_eq!(x.sections.len(), 1, "{x:?}");
        assert_eq!((x.sections[0].t0, x.sections[0].t1), (0.0, FRAC_PI_2));
        fitted_on_both(&oblique, &cylinder(), &x.sections[0]);
    }

    #[test]
    fn a_curve_ending_tangentially_on_a_surface_touches_it_however_dense_its_start_values() {
        // A circle of radius 3 standing on the plane, over a short range ending where it touches the plane: the start
        // values lie dense, several of them within the tolerance, but the circle leaves the plane within its range. A
        // touch at its end, as the closed form decides.
        let standing = circle(Vec3::new(0.0, 0.0, 3.0), Vec3::Y, 3.0);
        let touch = (0..4)
            .map(|k| FRAC_PI_2 * k as f64)
            .find(|&t| standing.eval(t).z.abs() < 1e-12)
            .expect("the circle reaches the plane at a quarter");
        let range = (touch - 0.005, touch);
        let (ts, probes) = job(&standing, &ground(), range, region()).start_values(&standing.spans(range.0, range.1));
        let near = ts.iter().zip(&probes).filter(|(_, p)| p.distance <= TOL).count();
        assert!(
            near >= 2 && near < ts.len(),
            "a run of {near} start values within the tolerance"
        );
        let general = job(&standing, &ground(), range, region()).general().expect("converges");
        let closed = intersect(&standing, &ground(), range, region());
        for x in [&general, &closed] {
            assert!(x.sections.is_empty(), "{x:?}");
            assert_eq!(x.points.len(), 1, "{x:?}");
            assert_eq!(x.points[0].contact, Contact::Tangential);
            assert!(x.points[0].position.dist(standing.eval(touch)) <= TOUCH_ZONE);
        }
    }

    #[test]
    fn a_short_arc_wholly_inside_the_plane_tolerance_is_a_section() {
        // The circle and ellipse stand perpendicular to the plane. Only the requested arc lies on it: its sag
        // r * angle² / 2 is at most half the tolerance. The closed form must agree with the general intersection,
        // including arcs ending or beginning at the touch, rather than reporting one isolated tangential point.
        let radius = 2.5;
        let half_width = sqrt(TOL / radius);
        let standing = frame(Vec3::new(0.0, 0.0, radius), Vec3::Y);
        for curve in [
            Curve::Circle(Circle::new(standing, radius)),
            Curve::Ellipse(Ellipse::new(standing, 4.0, radius)),
        ] {
            for range in [
                (FRAC_PI_2 - half_width, FRAC_PI_2 + half_width),
                (FRAC_PI_2 - half_width, FRAC_PI_2),
                (FRAC_PI_2, FRAC_PI_2 + half_width),
            ] {
                let section = sections_agree(&curve, &ground(), range, region());
                assert_eq!((section.t0, section.t1), range);
                fitted_on_both(&curve, &ground(), &section);
                assert!(
                    closed_form(&curve, &ground(), range.0, range.1, region(), TOL).is_none(),
                    "a caller with its own general search must not fit a section it discards"
                );
            }
            // The whole curve leaves the plane and touches it at one isolated point instead.
            let whole = agree(&curve, &ground(), (0.0, TAU), region());
            assert!(whole.sections.is_empty());
            assert_eq!(whole.points.len(), 1);
            assert_eq!(whole.points[0].contact, Contact::Tangential);
        }
    }

    #[test]
    fn a_conic_within_the_tolerance_of_a_plane_but_not_its_resolution_gets_a_fitted_section() {
        // A tolerance of ten times the resolution, and a circle of radius 1.5 tilted so that its rim rises by half,
        // three times and twenty times the resolution: exact in the plane, within the tolerance but beyond the
        // resolution of the exact conversion (fitted), beside the plane (two crossings).
        let tol = 10.0 * LINEAR_RESOLUTION;
        let tilted = |rise: f64| {
            let axis = Vec3::new(rise * LINEAR_RESOLUTION / 1.5, 0.0, 1.0);
            Curve::Circle(Circle::new(
                Frame::new(Vec3::new(1.0, 2.0, 0.0), axis, Vec3::X).expect("not parallel"),
                1.5,
            ))
        };
        let x = |c: &Curve| intersect_surface(c, &ground(), 0.0, TAU, region(), tol).expect("closed form");
        let exact = x(&tilted(0.5));
        assert_eq!(exact.sections.len(), 1, "{exact:?}");
        assert!(matches!(exact.sections[0].pcurve, PCurve::Circle2(_)), "{exact:?}");
        let curve = tilted(3.0);
        let fitted = x(&curve);
        assert_eq!(fitted.sections.len(), 1, "{fitted:?}");
        let section = &fitted.sections[0];
        assert!(matches!(section.pcurve, PCurve::Nurbs2(_)), "{fitted:?}");
        // The fit holds the curve within the deviation of the section, which lies within the tolerance.
        assert!(section.deviation <= tol, "{section:?}");
        for k in 0..=64 {
            let t = section.t0 + (section.t1 - section.t0) * (k as f64 / 64.0);
            let uv = section.pcurve.eval(t);
            let d = ground().eval(uv.x, uv.y).dist(curve.eval(t));
            assert!(d <= section.tolerance(), "at {t}: {d} beyond {}", section.tolerance());
        }
        let beside = x(&tilted(20.0));
        assert!(beside.sections.is_empty() && beside.points.len() == 2, "{beside:?}");
    }

    #[test]
    fn an_ellipse_within_the_tolerance_of_the_cross_section_of_a_cylinder_gets_a_fitted_section() {
        // Round within the tolerance but an ellipse: it overlaps the circle of the cross section, a curve of another
        // type.
        let round = Curve::Ellipse(Ellipse::new(
            frame(Vec3::new(0.0, 0.0, 1.5), Vec3::Z),
            2.0 + 0.4 * TOL,
            2.0,
        ));
        let x = intersect(&round, &cylinder(), (0.0, TAU), around());
        assert_eq!(x.sections.len(), 1, "{x:?}");
        fitted_on_both(&round, &cylinder(), &x.sections[0]);
    }

    #[test]
    fn a_section_on_an_extrusion_without_a_closed_form_is_fitted_as_the_curve_it_carries() {
        // An oblique line in the parameter plane of an extruded ellipse: a curve on the surface no closed form has.
        // The curve lies on the extrusion of the same ellipse turned by a half turn, the same point set with other
        // parameters, which carries it in no way the job can use: the general way fits its curve in the parameter
        // plane. The same curve as a curve on the extrusion itself carries the section exactly, the special case the
        // fit is tested against.
        let profile = |x: Vec3| {
            let f = Frame::new(Vec3::ZERO, Vec3::Z, x).expect("not parallel");
            Curve::Ellipse(Ellipse::new(f, 3.0, 1.5))
        };
        let surface = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile(Vec3::X), Vec3::Z)));
        let turned = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile(-Vec3::X), Vec3::Z)));
        let oblique = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(
            turned,
            PCurve::Line2(Line2::new(Vec2::new(PI, 0.0), Vec2::new(1.0, 0.5))),
        )));
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.5)));
        let carried = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(surface.clone(), line.clone())));
        let x = intersect_surface(&oblique, &surface, 0.0, 2.0, around(), TOL).expect("a fitted section");
        let y = intersect_surface(&carried, &surface, 0.0, 2.0, around(), TOL).expect("its own curve");
        for z in [&x, &y] {
            assert!(z.points.is_empty() && z.sections.len() == 1, "{z:?}");
            assert_eq!((z.sections[0].t0, z.sections[0].t1), (0.0, 2.0));
        }
        fitted_on_both(&oblique, &surface, &x.sections[0]);
        for k in 0..=8 {
            let t = 2.0 * f64::from(k) / 8.0;
            let (a, b) = (x.sections[0].pcurve.eval(t), y.sections[0].pcurve.eval(t));
            assert!(surface.eval(a.x, a.y).dist(surface.eval(b.x, b.y)) <= TOL, "at {t}");
        }
    }

    #[test]
    fn a_section_starting_where_a_closed_surface_meets_itself_starts_at_the_place_in_the_region() {
        // The extrusion of a closed cubic B-spline with clamped knots, symmetric about the plane y = 0: not periodic,
        // closed, the same line at u = 0 and u = 4. The same profile mirrored at the plane y = 0 is the same
        // point set run the other way, whose extrusion carries in no way the job can use oblique lines from that line:
        // one into u = 0..1 of the surface, one into u = 4..3. Over the region on its side each section starts at the
        // place of the line there, whichever the inverse of the surface at the start would give, and lies on both over
        // its range: from the other place the curve in the parameter plane would have to jump across the surface.
        use pm_geometry::{KnotVector, NurbsCurve};
        let profile = |y: f64| {
            let corners = [
                (3.0, 0.0),
                (3.0, 3.0),
                (-3.0, 3.0),
                (-3.0, 0.0),
                (-3.0, -3.0),
                (3.0, -3.0),
                (3.0, 0.0),
            ];
            let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0, 4.0, 4.0];
            let points = corners.iter().map(|&(a, b)| Vec3::new(a, y * b, 0.0)).collect();
            let knots = Arc::new(KnotVector::new(3, knots, false).expect("clamped"));
            let nurbs = NurbsCurve::new(knots, points, Vec::new()).expect("a rounded square");
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(Curve::Nurbs(Arc::new(nurbs)), Vec3::Z)))
        };
        let (surface, mirrored) = (profile(1.0), profile(-1.0));
        assert_eq!(surface.periods(), (None, None), "closed, not periodic");
        for (start, side) in [
            (
                Vec2::new(4.0, 0.0),
                Box2::new(Vec2::new(0.0, -6.0), Vec2::new(1.5, 6.0)),
            ),
            (
                Vec2::new(0.0, 0.0),
                Box2::new(Vec2::new(2.5, -6.0), Vec2::new(4.0, 6.0)),
            ),
        ] {
            let along = if start.x > 2.0 { -1.0 } else { 1.0 };
            let oblique = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(
                mirrored.clone(),
                PCurve::Line2(Line2::new(start, Vec2::new(along, 0.5))),
            )));
            let x = intersect_surface(&oblique, &surface, 0.0, 1.0, side, TOL).expect("a fitted section");
            assert!(x.sections.len() == 1, "{x:?}");
            let s = &x.sections[0];
            assert_eq!((s.t0, s.t1), (0.0, 1.0));
            for t in [0.0, 0.5, 1.0] {
                let uv = s.pcurve.eval(t);
                assert!(side.expanded(TOL).contains(uv), "at {t}: {uv:?} beyond {side:?}");
            }
            fitted_on_both(&oblique, &surface, s);
        }
    }

    #[test]
    fn reusing_a_curve_on_a_blend_requires_the_target_to_hold_the_requested_range() {
        use crate::GeometricAlgorithmsBlendSurface;

        let short = growing_blend();
        let Surface::Blend(band) = &short else { unreachable!() };
        let (lo, hi) = band.data_range();
        let past = hi + (hi - lo) / 2.0;
        let long = Surface::Blend(Arc::new(band.extended(lo, past)));
        assert_eq!(short, long);
        let on = |s: &Surface| {
            Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(
                s.clone(),
                PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
            )))
        };
        let uv = |end: f64| Box2 {
            min: Vec2::new(lo, -1.0),
            max: Vec2::new(end, 1.0),
        };
        let (here, there) = (on(&short), on(&long));
        assert!(job(&here, &long, (lo, hi), uv(past)).carried().is_some());
        assert!(job(&there, &short, (lo, hi), uv(hi)).carried().is_some());
        assert!(job(&there, &long, (lo, past), uv(past)).carried().is_some());
        assert!(job(&there, &short, (lo, past), uv(hi)).carried().is_none());
    }

    #[test]
    fn a_curve_on_a_surface_against_that_surface_is_the_section_of_its_own_curve() {
        // The same oblique line on the extrusion itself: the curve knows the surface it lies on, and its curve in the
        // parameter plane is the section the fit lacks, exact.
        let profile = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.5));
        let surface = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
        let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.5)));
        let oblique = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(surface.clone(), line.clone())));
        let x = intersect_surface(&oblique, &surface, 0.0, 2.0, around(), TOL).expect("its own curve");
        assert!(x.points.is_empty());
        assert_eq!(x.sections.len(), 1);
        let s = &x.sections[0];
        assert_eq!((s.t0, s.t1, &s.pcurve), (0.0, 2.0, &line));
        assert_eq!(s.deviation, 0.0, "exactly on its own surface");
    }

    #[test]
    fn an_edge_on_a_cylinder_against_the_cylinder_moved_along_its_axis_is_the_section_of_its_lane() {
        // A wave on a cylinder (a curve on it no closed form has), given as a curve on the same cylinder with its axis
        // reversed (S'(u, v) = S(-u, -v), whose parameters no shift maps), as an edge whose lane on the cylinder is
        // known; against the cylinder with its origin moved by 70 along the axis and turned by 0.4 about it. The lane
        // carries the section over, moved by the shift of the parameters; the general way fits one through the same
        // points.
        let axis = frame(Vec3::ZERO, Vec3::X);
        let support = Surface::Cylinder(Cylinder::new(axis, 6.0));
        let reversed = Frame::from_axes(axis.origin(), axis.x(), -axis.y(), -axis.z());
        let wave = Line2::new(Vec2::new(0.3, -2.0), Vec2::new(0.2, 1.0));
        let negated = Line2::new(Vec2::new(-0.3, 2.0), Vec2::new(-0.2, -1.0));
        let curve = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(
            Surface::Cylinder(Cylinder::new(reversed, 6.0)),
            PCurve::Line2(negated),
        )));
        let lane = Carrier {
            surface: &support,
            pcurve: PCurve::Line2(wave),
        };
        let moved = axis.transformed(
            &Transform::from_rotation(Vec3::X, 0.4).then(&Transform::from_translation(Vec3::new(70.0, 0.0, 0.0))),
        );
        let target = Surface::Cylinder(Cylinder::new(moved, 6.0));
        let (t0, t1) = (0.0, 3.0);
        let known = intersect_surface_knowing(&curve, &target, (t0, t1), around(), TOL, &[lane], &nothing_beyond)
            .expect("carried");
        assert!(known.points.is_empty());
        assert_eq!(known.sections.len(), 1);
        let s = &known.sections[0];
        assert!(matches!(s.pcurve, PCurve::Line2(_)), "the line of the lane, moved");
        assert!(
            s.deviation < 1e-9,
            "the lane moved onto the cylinder is exact: {}",
            s.deviation
        );
        on_both(&curve, &target, s);
        let general = intersect_surface(&curve, &target, t0, t1, around(), TOL).expect("fitted");
        assert_eq!(general.sections.len(), 1);
        let fitted = &general.sections[0];
        assert!(matches!(fitted.pcurve, PCurve::Nurbs2(_)), "the general way fits");
        assert_eq!((fitted.t0, fitted.t1), (s.t0, s.t1));
        for k in 0..=10 {
            let t = t0 + (t1 - t0) * f64::from(k) / 10.0;
            let (a, b) = (s.pcurve.eval(t), fitted.pcurve.eval(t));
            assert!(target.eval(a.x, a.y).dist(target.eval(b.x, b.y)) < TOL, "at {t}");
        }
    }

    #[test]
    fn a_curve_lying_in_a_sweep_surface_is_a_section_fitted_on_it() {
        // An edge of a twisted sweep against a face on the same surface: the rail (the path of a point of the profile,
        // a helix) and an oblique line in the parameter plane. The sweep has an inverse, so the section is fitted.
        use pm_geometry::{SweepSurface, Twist};
        let profile = line(Vec3::new(1.0, 0.0, -1.0), Vec3::Z);
        let spine = line(Vec3::ZERO, Vec3::Y);
        let sweep = SweepSurface::new(profile, spine, Vec3::Z, 0.0, Twist::Rate(0.3));
        let surface = Surface::Sweep(Arc::new(sweep));
        let Surface::Sweep(s) = &surface else {
            unreachable!("a sweep")
        };
        let rail = s.parameter_line(ParameterAxis::V, 0.5).expect("a rail");
        let oblique = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(
            surface.clone(),
            PCurve::Line2(Line2::new(Vec2::new(0.2, 0.0), Vec2::new(0.1, 1.0))),
        )));
        let face = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 10.0));
        for (curve, t0, t1) in [(rail, 1.0, 8.0), (oblique, 0.5, 7.0)] {
            let x = intersect_surface(&curve, &surface, t0, t1, face, TOL).expect("a section");
            assert_eq!(x.sections.len(), 1, "{curve}: {x:?}");
            fitted_on_both(&curve, &surface, &x.sections[0]);
        }
    }

    /// A loft through a segment along x at y = −1 in z = 0, the lower arc of a circle of radius 1.4 in z = 1 and that
    /// of an ellipse in z = 2.5 under a cubic map: no section is a translate or a coaxial circle of another, so it is a
    /// loft surface, cubic in v. With the circle, its piece [−3π/4, −π/4] and its node 1.
    fn loft_of_three() -> (Surface, Curve, (f64, f64), f64) {
        use pm_geometry::{LoftBlend, LoftSection, LoftSurface, SectionMap};
        let segment = LoftSection::new(
            line(Vec3::new(-1.0, -1.0, 0.0), Vec3::X),
            SectionMap::Affine {
                t_start: 0.0,
                t_end: 2.0,
            },
        );
        let arc = circle(Vec3::new(0.0, 0.0, 1.0), Vec3::Z, 1.4);
        let piece = (-3.0 * FRAC_PI_4, -FRAC_PI_4);
        let middle = LoftSection::new(
            arc.clone(),
            SectionMap::Affine {
                t_start: piece.0,
                t_end: piece.1,
            },
        );
        let ellipse = Curve::Ellipse(Ellipse::new(frame(Vec3::new(0.0, 0.2, 2.5), Vec3::Z), 1.8, 1.2));
        let (t_start, t_end) = (-5.0 * PI / 6.0, -PI / 6.0);
        let top = LoftSection::new(
            ellipse,
            SectionMap::Hermite {
                t_start,
                t_end,
                slope_start: 0.8 * (t_end - t_start),
                slope_end: 1.3 * (t_end - t_start),
            },
        );
        let loft = LoftSurface::new(vec![segment, middle, top], LoftBlend::new(&[0.0, 1.1, 2.4]));
        (Surface::Loft(Arc::new(loft)), arc, piece, 1.1)
    }

    #[test]
    fn a_curve_lying_in_a_loft_surface_is_a_section_fitted_on_it() {
        // The edges of other bodies that lie in a loft face: a rail (the v line at u = 0, where an edge of a block
        // runs along the side of a loft added onto it), the circle of the middle section over its piece (the rim of a
        // cylinder the loft begins at), a v line inside the face and an oblique line in the parameter plane. The loft
        // surface has an inverse, so each is a section with a fitted curve in the parameter plane.
        let (surface, arc, piece, node) = loft_of_three();
        let Surface::Loft(s) = &surface else {
            unreachable!("a loft")
        };
        let face = s.defined_range();
        let rail = s.parameter_line(ParameterAxis::V, 0.0).expect("a rail");
        let inner = s.parameter_line(ParameterAxis::V, 0.4).expect("a v line");
        let oblique = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(
            surface.clone(),
            PCurve::Line2(Line2::new(Vec2::new(0.1, 0.2), Vec2::new(0.3, 0.9))),
        )));
        for (curve, t0, t1) in [
            (rail, 0.0, 2.4),
            (arc, piece.0, piece.1),
            (inner, 0.3, 2.0),
            (oblique, 0.0, 2.0),
        ] {
            let x = intersect_surface(&curve, &surface, t0, t1, face, TOL).expect("a section");
            assert_eq!(x.sections.len(), 1, "{curve}: {x:?}");
            assert!(x.points.is_empty(), "{curve}: {x:?}");
            fitted_on_both(&curve, &surface, &x.sections[0]);
        }
        // The circle runs along the node of its section: its curve in the parameter plane is the line v = 1.1, from
        // u = 0 to u = 1 with the affine map of the piece.
        let arc = circle(Vec3::new(0.0, 0.0, 1.0), Vec3::Z, 1.4);
        let x = intersect_surface(&arc, &surface, piece.0, piece.1, face, TOL).expect("a section");
        for k in 0..=8 {
            let t = piece.0 + (piece.1 - piece.0) * f64::from(k) / 8.0;
            let uv = x.sections[0].pcurve.eval(t);
            let exact = Vec2::new((t - piece.0) / (piece.1 - piece.0), node);
            assert!((uv - exact).length() < 1e-6, "at {t}: {uv:?} against {exact:?}");
        }
    }

    #[test]
    fn the_section_of_a_loft_under_a_cubic_map_lies_on_the_loft_as_a_section() {
        use pm_geometry::{Circle, Frame, LoftBlend, LoftSection, LoftSurface, SectionMap};
        // The loft of library part 00897109, from a segment of 17.78 to a quarter of a circle beside it, the segment
        // under a cubic map that runs at 0.37 of its mean rate at both ends: u = φ⁻¹(t) along it, far from linear.
        // The segment is the rim v = 0 of the loft, where an edge of another body lies that the loft begins at. From
        // its start a step of a quarter of the segment leaves the squared distance of the next point concave in u,
        // and Newton ran from there to a stationary point 4.8 off the segment beside an end of the domain: the foot
        // is followed in shorter steps there. The numbers are those of the part; a segment of 18 at a third of its
        // mean rate under an arc above it does not run there.
        let segment = line(Vec3::new(-31.75, 24.13, 40.85431272285151), -Vec3::Y);
        let (length, slope) = (17.78, 6.517191081323351);
        let first = LoftSection::new(
            segment.clone(),
            SectionMap::Hermite {
                t_start: 0.0,
                t_end: length,
                slope_start: slope,
                slope_end: slope,
            },
        );
        let arc = Curve::Circle(Circle::new(
            Frame::from_axes(
                Vec3::new(-44.79679610644459, 18.2245, 42.124312722851506),
                -Vec3::Y,
                Vec3::Z,
                -Vec3::X,
            ),
            5.55625,
        ));
        let second = LoftSection::new(
            arc,
            SectionMap::Hermite {
                t_start: 3.248139504488907,
                t_end: 4.818935831283804,
                slope_start: FRAC_PI_2,
                slope_end: FRAC_PI_2,
            },
        );
        let loft = LoftSurface::new(vec![first, second], LoftBlend::new(&[0.0, 13.383800988252089]));
        let face = loft.defined_range();
        let surface = Surface::Loft(Arc::new(loft));
        let x = intersect_surface(&segment, &surface, 0.0, length, face, TOL).expect("a section");
        assert_eq!(x.sections.len(), 1, "{x:?}");
        assert!(x.points.is_empty(), "{x:?}");
        fitted_on_both(&segment, &surface, &x.sections[0]);
        // Its curve in the parameter plane: along v = 0, at the u the map takes to t.
        let map = |u: f64| {
            let (u2, u3) = (u * u, u * u * u);
            length * (3.0 * u2 - 2.0 * u3) + slope * (u3 - 2.0 * u2 + u) + slope * (u3 - u2)
        };
        for k in 0..=16 {
            let t = length * f64::from(k) / 16.0;
            let uv = x.sections[0].pcurve.eval(t);
            assert!((map(uv.x) - t).abs() < 1e-5 && uv.y.abs() < 1e-6, "at {t}: {uv:?}");
        }
    }

    #[test]
    fn the_way_on_patches_finds_the_points_of_the_probes_with_fewer_projections() {
        // Lines and a circle through points of the loft at several angles, a line that passes it, and one that
        // crosses it twice: the way on patches gives the points of the probes, which it runs on the spans about the
        // places where the curve comes near only.
        let (surface, ..) = loft_of_three();
        let Surface::Loft(s) = &surface else {
            unreachable!("a loft")
        };
        let face = s.defined_range();
        let at = |u: f64, v: f64| surface.eval(u, v);
        let normal = |u: f64, v: f64| surface.normal(u, v);
        let twice = {
            let (p, q) = (at(0.3, 0.4), at(0.7, 0.6));
            line(p - (q - p), q - p)
        };
        let cases = [
            (line(at(0.5, 0.7) - Vec3::Z * 0.5, Vec3::Z), 0.0, 1.0),
            (line(at(0.2, 1.5) - normal(0.2, 1.5), normal(0.2, 1.5)), 0.0, 2.0),
            (
                line(
                    at(0.8, 0.3) - (normal(0.8, 0.3) + Vec3::X) * 0.5,
                    normal(0.8, 0.3) + Vec3::X,
                ),
                0.0,
                1.5,
            ),
            (line(at(0.5, 1.0) + normal(0.5, 1.0) * 0.3, Vec3::X), -1.0, 1.0),
            (twice, 0.0, 3.0),
            (circle(Vec3::new(0.0, 0.0, 1.6), Vec3::Z, 1.2), 0.0, TAU),
        ];
        patches_agree_with_probes(&surface, face, &cases);
    }

    /// The curve along v at u = ½ of the bilinear patch whose sides along v run from `origin` + t0 · `direction` to
    /// `origin` + t1 · `direction` one unit to each side across it, and that curve as the same line, both over v in [0,
    /// 1]: a curve on a surface that is the line, and the line over [0, length] with that length.
    fn on_strip(origin: Vec3, direction: Vec3, (t0, t1): (f64, f64)) -> (Curve, Curve, f64) {
        use pm_geometry::{KnotVector, NurbsSurface, SurfaceCurve};
        let across = direction
            .cross(Vec3::new(0.3, 0.5, 0.8))
            .normalized()
            .expect("not parallel");
        let (a, b) = (origin + direction * t0, origin + direction * t1);
        let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        let strip = NurbsSurface::new(
            Arc::clone(&linear),
            linear,
            vec![a - across, b - across, a + across, b + across],
            Vec::new(),
        )
        .expect("a strip");
        let along = PCurve::Line2(Line2::new(Vec2::new(0.5, 0.0), Vec2::Y));
        let on = Curve::Surface(Arc::new(SurfaceCurve::new(Surface::Nurbs(Arc::new(strip)), along)));
        (on, line(a, b - a), a.dist(b))
    }

    #[test]
    fn the_way_on_patches_takes_curves_on_surfaces_and_finds_the_points_of_the_probes() {
        // The lines of the test above as curves on strips: their pieces are the Taylor pieces from the bounds of the
        // strip and of the line in its parameter plane, and the points are those of the lines.
        let (surface, ..) = loft_of_three();
        let Surface::Loft(s) = &surface else {
            unreachable!("a loft")
        };
        let face = s.defined_range();
        let at = |u: f64, v: f64| surface.eval(u, v);
        let normal = |u: f64, v: f64| surface.normal(u, v);
        let strips = [
            on_strip(at(0.5, 0.7) - Vec3::Z * 0.5, Vec3::Z, (0.0, 1.0)),
            on_strip(at(0.2, 1.5) - normal(0.2, 1.5), normal(0.2, 1.5), (0.0, 2.0)),
            on_strip(at(0.5, 1.0) + normal(0.5, 1.0) * 0.3, Vec3::X, (-1.0, 1.0)),
        ];
        for (on, line, length) in &strips {
            assert!(on.approximate(0.0, 1.0).is_some(), "{on} has a piece");
            let x = intersect_surface(on, &surface, 0.0, 1.0, face, TOL).expect("converges");
            let y = intersect_surface(line, &surface, 0.0, *length, face, TOL).expect("converges");
            assert_eq!(x.points.len(), y.points.len(), "{on}: {x:?} against {y:?}");
            for (p, q) in x.points.iter().zip(&y.points) {
                assert!(p.position.dist(q.position) < 1e-6, "{on}: {p:?} against {q:?}");
            }
        }
        let cases = strips.map(|(on, ..)| (on, 0.0, 1.0));
        patches_agree_with_probes(&surface, face, &cases);
    }

    /// The way on patches gives the points of the probes for each of `cases` (a curve over a range) against `surface`
    /// over `face`, with no more projections, and fewer over all.
    fn patches_agree_with_probes(surface: &Surface, face: Box2, cases: &[(Curve, f64, f64)]) {
        let mut totals = (0, 0);
        for (curve, t0, t1) in cases {
            let (curve, t0, t1) = (curve, *t0, *t1);
            let job = Job::new(curve, surface, t0, t1, face, TOL);
            let record = |f: &dyn Fn()| {
                let ((), r) = pm_trace::Trace::record(
                    pm_trace::TraceLevel::Spans,
                    "Test".to_string(),
                    pm_trace::monotonic_clock,
                    f,
                );
                r.expect("recorded").counters.get(pm_trace::Counter::Projections)
            };
            let probes = std::cell::RefCell::new(None);
            let probed = record(&|| {
                let (runs, pruned) = job.probed_runs();
                *probes.borrow_mut() = Some(job.general_over(&runs, pruned).expect("the probes"));
            });
            let probes = probes.into_inner().expect("set");
            let patched = Job::new(curve, surface, t0, t1, face, TOL);
            let projected = record(&|| {
                let x = patched.on_patches().expect("a way on patches").expect("no failure");
                assert_eq!(x.points.len(), probes.points.len(), "{curve}: {x:?} against {probes:?}");
                for (p, q) in x.points.iter().zip(&probes.points) {
                    assert!(p.position.dist(q.position) < 1e-6, "{curve}: {p:?} against {q:?}");
                    assert_eq!(p.contact, q.contact, "{curve}");
                }
                assert!(x.sections.is_empty());
            });
            assert!(projected <= probed, "{curve}: {projected} projections against {probed}");
            totals = (totals.0 + projected, totals.1 + probed);
        }
        // The probes run on the spans about the places only.
        assert!(totals.0 < totals.1, "{totals:?}");
    }

    #[test]
    fn a_curve_through_a_loft_surface_pierces_it_and_one_beside_it_does_not_meet_it() {
        // The vertical line through the point of the loft at (0.5, 0.7) crosses the face there once; moved off the
        // surface along its normal by a hundred tolerances, a short line along S_u at the same point stays beside it
        // (its distance from the surface changes by the curvature of the surface times its half length squared over
        // two, about 10⁻⁶ of the offset).
        let (surface, ..) = loft_of_three();
        let Surface::Loft(s) = &surface else {
            unreachable!("a loft")
        };
        let face = s.defined_range();
        let p = surface.eval(0.5, 0.7);
        let through = line(p - Vec3::Z * 0.5, Vec3::Z);
        let x = intersect_surface(&through, &surface, 0.0, 1.0, face, TOL).expect("a piercing");
        assert!(x.sections.is_empty(), "{x:?}");
        assert_eq!(x.points.len(), 1, "{x:?}");
        assert!(x.points[0].position.dist(p) < 1e-9, "{x:?}");
        let along = surface.derivatives(0.5, 0.7, 1).at(1, 0).normalized().expect("regular");
        let beside = line(p + surface.normal(0.5, 0.7) * (100.0 * TOL), along);
        let x = intersect_surface(&beside, &surface, -1e-3, 1e-3, face, TOL).expect("nothing");
        assert!(x.sections.is_empty() && x.points.is_empty(), "{x:?}");
    }

    #[test]
    fn a_curve_against_a_piece_of_a_prepared_surface_meets_it_where_the_whole_range_has_its_points_in_the_piece() {
        // A curve that pierces the loft twice, at (0.3, 0.4) and at (0.7, 0.6): against the surface prepared over its
        // whole range, each piece keeps the points whose foot lies in it, as the intersection over the piece does.
        let (surface, ..) = loft_of_three();
        let Surface::Loft(s) = &surface else {
            unreachable!("a loft")
        };
        let face = s.defined_range();
        let (p, q) = (surface.eval(0.3, 0.4), surface.eval(0.7, 0.6));
        let below = |x: Vec3, uv: (f64, f64)| x - surface.normal(uv.0, uv.1) * 0.2;
        let (from, to) = (below(p, (0.3, 0.4)), below(q, (0.7, 0.6)));
        let middle = (p + q) * 0.5 + surface.normal(0.5, 0.5) * 0.3;
        let chord = |a: Vec3, b: Vec3| line(a, b - a);
        let pieces = [chord(from, middle), chord(middle, to)];
        let onto = OntoSurface::new(&surface, face);
        let halves = [
            Box2::new(face.min, Vec2::new(0.5, face.max.y)),
            Box2::new(Vec2::new(0.5, face.min.y), face.max),
        ];
        for c in &pieces {
            let whole = intersect_prepared(c, &onto, 0.0, 1.0, face, TOL).expect("converges");
            assert_eq!(whole.points.len(), 1, "{whole:?}");
            for half in halves {
                let local = intersect_prepared(c, &onto, 0.0, 1.0, half, TOL).expect("converges");
                let own = intersect_surface(c, &surface, 0.0, 1.0, half, TOL).expect("converges");
                let inside = whole.points.iter().filter(|x| half.contains(x.uv)).count();
                assert_eq!(local.points.len(), inside, "{local:?}");
                assert_eq!(own.points.len(), inside, "{own:?}");
                for (x, y) in local.points.iter().zip(&own.points) {
                    assert!(x.position.dist(y.position) < TOL, "{x:?} against {y:?}");
                }
            }
        }
    }

    #[test]
    fn a_curve_grazing_a_procedural_surface_over_a_part_of_its_range_touches_it() {
        // The tangent x = 3 of an extruded ellipse with the semi-axes 3 and 1.5 at its vertex, whose radius of
        // curvature is 1.5² / 3 = 0.75: it stays within the tolerance of the surface for 2 · √(2 · 0.75 · tol), about
        // 0.008, a run of start values over a part of the range only. A touch, as on every other surface, not a
        // section that the procedural surface could not represent.
        let profile = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.5));
        let surface = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
        let tangent = line(Vec3::new(3.0, 0.0, 1.0), Vec3::Y);
        let x = intersect_surface(&tangent, &surface, -0.01, 0.01, around(), TOL).expect("a touch");
        assert!(x.sections.is_empty(), "{x:?}");
        assert_eq!(x.points.len(), 1, "{x:?}");
        assert_eq!(x.points[0].contact, Contact::Tangential);
        assert!(x.points[0].position.dist(Vec3::new(3.0, 0.0, 1.0)) < 1e-3, "{x:?}");
    }

    #[test]
    fn a_circle_crossing_the_tangent_line_of_a_fillet_touches_it_on_the_line() {
        // The quarter of the cylinder of radius 4 about z through (16, 16) between the planes x = 20 and y = 20 (a
        // fillet), and a circle of radius 6 in the plane x = 20 about (20, 19, 10), which crosses the tangent line
        // y = 16 of the fillet at z = 10 ± √27. Measured from the face only, the distance beside the line is the
        // distance from the line, flat in the direction of the normal, and the touch strayed from the line.
        let fillet = Surface::Cylinder(Cylinder::new(frame(Vec3::new(16.0, 16.0, 0.0), Vec3::Z), 4.0));
        let quarter = {
            let at = |p: Vec3| fillet.uv_of(p, Vec2::ZERO).expect("a cylinder is analytic");
            let (a, b) = (at(Vec3::new(20.0, 16.0, 0.0)), at(Vec3::new(16.0, 20.0, 20.0)));
            Box2::new(Vec2::new(a.x.min(b.x), 0.0), Vec2::new(a.x.max(b.x), 20.0))
        };
        let rim = circle(Vec3::new(20.0, 19.0, 10.0), Vec3::X, 6.0);
        let x = intersect(&rim, &fillet, (0.0, TAU), quarter);
        let root = 27.0_f64;
        let expected = [10.0 - sqrt(root), 10.0 + sqrt(root)].map(|z| Vec3::new(20.0, 16.0, z));
        assert_eq!(x.points.len(), 2, "{x:?}");
        for p in &x.points {
            assert_eq!(p.contact, Contact::Tangential);
            let off = expected
                .iter()
                .map(|e| e.dist(p.position))
                .fold(f64::INFINITY, f64::min);
            assert!(off <= 1e-7, "{p:?} lies {off} from the crossing");
        }
    }

    #[test]
    fn two_piercings_between_two_start_values_are_both_found() {
        // A line along x at the height 1.9 through a sphere of radius 2: it pierces at x = ±√(4 − 1.9²) ≈ ±0.62,
        // both between the start values −9.5 and 3 of the range [−47, 53], where the line lies outside.
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let range = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
        let chord = line(Vec3::new(0.0, 0.0, 1.9), Vec3::X);
        let x = general(&chord, &sphere, (-47.0, 53.0), range);
        assert_eq!(x.points.len(), 2, "{x:?}");
        let half = sqrt(4.0 - 1.9 * 1.9);
        for (p, expected) in x.points.iter().zip([-half, half]) {
            assert_eq!(p.contact, Contact::Transversal);
            assert!((p.t - expected).abs() < 1e-7, "{p:?}");
        }
    }

    #[test]
    fn the_closed_form_alone_is_the_intersection_where_the_pair_has_one() {
        let closed = |c: &Curve, s: &Surface, uv: Box2| closed_form(c, s, 0.0, 10.0, uv, TOL);
        // A line across a cylinder, a circle about its axis, a circle across a plane, a line in a plane through the
        // axis of a torus: the same as the intersection.
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.0));
        let whole_torus = Box2::new(Vec2::new(0.0, -PI), Vec2::new(TAU, PI));
        let cases = [
            (
                line(Vec3::new(-5.0, 1.0, 0.5), Vec3::new(1.0, 0.0, 0.2)),
                cylinder(),
                around(),
            ),
            (circle(Vec3::new(0.0, 0.0, 1.0), Vec3::Z, 2.0), cylinder(), around()),
            (circle(Vec3::new(0.0, 0.0, 0.5), Vec3::X, 2.0), ground(), region()),
            (line(Vec3::new(-5.0, 0.0, 0.5), Vec3::X), torus.clone(), whole_torus),
        ];
        for (c, s, uv) in cases {
            let x = closed(&c, &s, uv).expect("a closed form").expect("converges");
            assert_eq!(x, intersect(&c, &s, (0.0, 10.0), uv), "{c:?} on {s:?}");
        }
        // A circle tilted against the axis of a cylinder, and a line off every plane through the axis of a torus: only
        // the closed form of the general position (the monotone pieces), which this caller leaves to its own general
        // way; the intersection takes it.
        let tilted = circle(Vec3::new(2.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 1.0), 1.0);
        assert!(closed(&tilted, &cylinder(), around()).is_none());
        let skew = line(Vec3::new(-5.0, 0.5, 0.5), Vec3::X);
        assert!(closed(&skew, &torus, whole_torus).is_none());
        let monotone = |c: &Curve, s: &Surface, uv: Box2| job(c, s, (0.0, 10.0), uv).closed_form();
        for (c, s, uv) in [(&tilted, &cylinder(), around()), (&skew, &torus, whole_torus)] {
            let x =
                job(c, s, (0.0, 10.0), uv).with_origins(monotone(c, s, uv).expect("a closed form").expect("converges"));
            assert_eq!(x, intersect(c, s, (0.0, 10.0), uv), "{c:?} on {s:?}");
        }
        // Against a spindle torus, which has no signed distance, not even that: the general way decides.
        let apple = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 1.0, 2.0));
        assert!(monotone(&tilted, &apple, whole_torus).is_none());
    }

    #[test]
    fn a_short_arc_can_lie_on_a_cylinder_with_an_offset_axis() {
        let curve = circle(Vec3::ZERO, Vec3::Z, 2.5);
        let surface = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 0.0005, 0.0), Vec3::Z), 2.5));
        let range = (-0.00008, 0.00008);
        let section = sections_agree(&curve, &surface, range, around());
        assert_eq!((section.t0, section.t1), range);
        fitted_on_both(&curve, &surface, &section);
        // The face range reaches only half the arc. It filters isolated points, but cannot trim a section.
        let half = Box2::new(Vec2::new(PI, -10.0), Vec2::new(TAU - 0.0002, 10.0));
        let section = sections_agree(&curve, &surface, range, half);
        assert_eq!((section.t0, section.t1), range);
        fitted_on_both(&curve, &surface, &section);
    }

    #[test]
    fn overlapping_circular_arcs_can_have_different_angular_rates() {
        // The two circles touch at (2, 0). The short arc of the larger one remains within the tolerance, while its
        // angle changes fifty times more slowly than the longitude of its foot on the cylinder.
        let curve = circle(Vec3::new(-98.0, 0.0, 0.0), Vec3::Z, 100.0);
        let surface = cylinder();
        let range = (-0.00004, 0.00004);
        let section = sections_agree(&curve, &surface, range, around());
        fitted_on_both(&curve, &surface, &section);
    }

    #[test]
    fn a_line_pierces_touches_or_runs_along_a_cylinder() {
        let across = line(Vec3::new(-5.0, 1.0, 0.5), Vec3::new(1.0, 0.0, 0.2));
        let x = agree(&across, &cylinder(), (0.0, 10.0), around());
        assert_eq!(x.points.len(), 2);
        let touching = line(Vec3::new(-5.0, 2.0 - 0.5 * TOL, 0.5), Vec3::X);
        let x = agree(&touching, &cylinder(), (0.0, 10.0), around());
        assert_eq!(x.points.len(), 1);
        assert_eq!(x.points[0].contact, Contact::Tangential);
        assert!(
            agree(
                &line(Vec3::new(-5.0, 3.0, 0.5), Vec3::X),
                &cylinder(),
                (0.0, 10.0),
                around()
            )
            .points
            .is_empty()
        );
        let along = line(Vec3::new(0.0, -2.0, -1.0), Vec3::Z);
        let x = intersect(&along, &cylinder(), (0.0, 3.0), around());
        assert_eq!(x.sections.len(), 1);
        on_both(&along, &cylinder(), &x.sections[0]);
        let u = x.sections[0].pcurve.eval(0.0).x;
        assert!((0.0..=TAU).contains(&u), "the line of constant u lies in the range");
    }

    #[test]
    fn a_circle_across_a_cylinder_meets_its_cross_section() {
        let crossing = circle(Vec3::new(2.0, 0.0, 1.0), Vec3::Z, 1.0);
        let x = agree(&crossing, &cylinder(), (0.0, TAU), around());
        assert_eq!(x.points.len(), 2);
        assert!(x.points.iter().all(|p| (p.uv.y - 1.0).abs() < 1e-12));
        let rim = circle(Vec3::new(0.0, 0.0, 1.5), Vec3::Z, 2.0);
        let x = intersect(&rim, &cylinder(), (0.0, TAU), around());
        assert_eq!(x.sections.len(), 1);
        on_both(&rim, &cylinder(), &x.sections[0]);
        let backwards = circle(Vec3::new(0.0, 0.0, 1.5), -Vec3::Z, 2.0);
        let x = intersect(&backwards, &cylinder(), (0.0, TAU), around());
        assert_eq!(x.sections.len(), 1);
        on_both(&backwards, &cylinder(), &x.sections[0]);
        let tilted = circle(Vec3::new(2.0, 0.0, 1.0), Vec3::new(0.0, 1.0, 1.0), 1.0);
        assert_eq!(agree(&tilted, &cylinder(), (0.0, TAU), around()).points.len(), 2);
    }

    #[test]
    fn a_circle_about_the_axis_of_a_cylinder_lies_on_it_beyond_the_range_of_the_face() {
        // The rim of a face on the far half of the cylinder, asked against the near half: the whole arc a section,
        // although it lies outside the range of u of the near half, as the arc of the cross section over that range
        // would meet it only at its ends.
        let rim = circle(Vec3::new(0.0, 0.0, 1.5), Vec3::Z, 2.0);
        let near = Box2::new(Vec2::new(0.0, -10.0), Vec2::new(PI, 10.0));
        let far = (PI, TAU);
        let x = intersect(&rim, &cylinder(), far, near);
        assert!(x.points.is_empty());
        assert_eq!(x.sections.len(), 1);
        assert_eq!((x.sections[0].t0, x.sections[0].t1), far);
        on_both(&rim, &cylinder(), &x.sections[0]);
        let beside = circle(Vec3::new(0.0, 0.0, 1.5), Vec3::Z, 2.5);
        assert_eq!(
            intersect(&beside, &cylinder(), far, near),
            CurveSurfaceIntersection::default()
        );
        // The special case against the cross section over the whole turn, which it does not clip.
        let surface = cylinder();
        let job = |range: (f64, f64)| Job {
            curve: &rim,
            surface: &surface,
            t0: range.0,
            t1: range.1,
            uv: around(),
            tol: TOL,
            probing: OnceCell::new(),
            prepared: None,
            general_position: true,
            near: OnceCell::new(),
            known: &[],
            beyond: &nothing_beyond,
            continuation: OnceCell::new(),
        };
        let Surface::Cylinder(c) = &surface else {
            unreachable!("a cylinder")
        };
        for range in [far, (0.5, 2.5)] {
            let special = job(range).conic_cylinder(c).expect("closed form").expect("converges");
            let general = job(range).cross_section(c).expect("closed form").expect("converges");
            assert_eq!(special.sections.len(), 1);
            assert_eq!(general.sections.len(), 1);
            let (s, g) = (&special.sections[0], &general.sections[0]);
            assert_eq!((s.t0, s.t1), (g.t0, g.t1));
            for t in [s.t0, (s.t0 + s.t1) / 2.0, s.t1] {
                assert!((s.pcurve.eval(t) - g.pcurve.eval(t)).length() < 1e-12, "at {t}");
            }
        }
    }

    #[test]
    fn a_curve_against_an_extruded_ellipse() {
        let profile = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.5));
        let surface = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile.clone(), Vec3::Z)));
        let across = line(Vec3::new(-5.0, 0.5, 2.0), Vec3::X);
        let x = agree(&across, &surface, (0.0, 10.0), around());
        assert_eq!(x.points.len(), 2);
        assert!(x.points.iter().all(|p| (p.uv.y - 2.0).abs() < 1e-12));
        let along = line(Vec3::new(3.0, 0.0, -1.0), Vec3::Z);
        let x = intersect(&along, &surface, (0.0, 4.0), around());
        assert_eq!(x.sections.len(), 1);
        on_both(&along, &surface, &x.sections[0]);
        let copy = profile.transformed(&Transform::from_translation(Vec3::new(0.0, 0.0, 2.5)));
        let x = intersect(&copy, &surface, (0.0, TAU), around());
        assert_eq!(x.sections.len(), 1);
        on_both(&copy, &surface, &x.sections[0]);
        let round = circle(Vec3::new(0.0, 0.0, 2.5), Vec3::Z, 3.0);
        assert!(matches!(
            intersect_surface(&circle(Vec3::new(0.0, 0.0, 2.5), Vec3::Z, 1.5), &surface, 0.0, TAU, around(), TOL),
            Ok(x) if x.points.len() == 2
        ));
        assert_eq!(agree(&round, &surface, (0.0, TAU), around()).points.len(), 2);
    }

    #[test]
    fn a_long_line_across_a_torus_pierces_both_sides_of_its_tube() {
        // The torus of the report this test comes from (R = 72.906, r = 28.254) and a line 11.29 beside its axis, 999
        // long: it pierces the tube four times, at |x| = 43.20 and 100.53. Its start values lie 125 apart, and between
        // two of them the signed distance dips into the tube and rises to the middle of the hole.
        let (major, minor, beside) = (72.90564643012152, 28.253904287094297, 11.292165955379199);
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), major, minor));
        let across = line(Vec3::new(-499.5, beside, 0.0), Vec3::X);
        let uv = Box2::new(Vec2::ZERO, Vec2::new(TAU, TAU));
        let x = intersect(&across, &torus, (0.0, 999.0), uv);
        let xs: Vec<f64> = x.points.iter().map(|p| p.position.x).collect();
        let at = |rho: f64| sqrt(rho * rho - beside * beside);
        let (inner, outer) = (at(major - minor), at(major + minor));
        let expected = [-outer, -inner, inner, outer];
        assert_eq!(xs.len(), 4, "{xs:?}");
        for (x, e) in xs.iter().zip(expected) {
            assert!((x - e).abs() < TOL, "{xs:?} against {expected:?}");
        }
        assert!(x.points.iter().all(|p| p.contact == Contact::Transversal));
    }

    /// A ring torus about z through (1, 2, 3) with R = 5 and r = 2, its frame turned so that u = 0 does not lie along
    /// x.
    fn ring() -> Torus {
        let f = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::new(1.0, 1.0, 0.0)).expect("not parallel");
        Torus::new(f, 5.0, 2.0)
    }

    /// The range of a whole surface of revolution: u and v over a turn.
    fn turn_around() -> Box2 {
        Box2::new(Vec2::new(0.0, -PI), Vec2::new(TAU, PI))
    }

    /// The circle of the tube of `torus` at `u`, running the way of v or against it.
    fn tube(torus: &Torus, u: f64, forwards: bool) -> Curve {
        let line = torus.parameter_line(ParameterAxis::V, u).expect("a circle of the tube");
        let Curve::Circle(c) = line else {
            unreachable!("the line of constant u on a torus is a circle")
        };
        let f = c.frame();
        let z = if forwards { f.z() } else { -f.z() };
        Curve::Circle(Circle::new(
            Frame::from_axes(f.origin(), f.x(), z.cross(f.x()), z),
            c.radius(),
        ))
    }

    /// Asserts that the section has a line of constant u (`along_v`) or of constant v as its curve in the parameter
    /// plane.
    fn on_line(section: &CurveSurfaceSection, along_v: bool) {
        let (a, b) = (section.pcurve.eval(section.t0), section.pcurve.eval(section.t1));
        let fixed = if along_v { (a.x, b.x) } else { (a.y, b.y) };
        assert!(
            (fixed.0 - fixed.1).abs() < 1e-12,
            "{section:?} lies on a parameter line"
        );
    }

    #[test]
    fn a_circle_of_the_tube_lies_on_a_torus_along_a_line_of_constant_u() {
        let torus = ring();
        let surface = Surface::Torus(torus);
        for (u, forwards) in [(1.0, true), (1.0, false), (4.5, true), (4.5 - PI, false)] {
            let circle = tube(&torus, u, forwards);
            let x = intersect(&circle, &surface, (0.0, TAU), turn_around());
            assert!(x.points.is_empty(), "{x:?}");
            assert_eq!(x.sections.len(), 1, "{x:?}");
            let s = &x.sections[0];
            assert_eq!((s.t0, s.t1), (0.0, TAU));
            on_both(&circle, &surface, s);
            on_line(s, true);
        }
        // The arc of the tube that lies in the range of a face, against the face over its range.
        let arc = tube(&torus, 1.0, true);
        let face = Box2::new(Vec2::new(1.0, -0.5), Vec2::new(2.0, 0.6));
        let x = intersect(&arc, &surface, (-0.5, 0.6), face);
        assert_eq!(x.sections.len(), 1);
        on_both(&arc, &surface, &x.sections[0]);
        let u = x.sections[0].pcurve.eval(0.0).x;
        assert!(
            (u - 1.0).abs() < 1e-12,
            "the line of constant u lies in the range, got {u}"
        );
    }

    #[test]
    fn a_circle_about_the_axis_lies_on_a_torus_along_a_line_of_constant_v() {
        let torus = ring();
        let surface = Surface::Torus(torus);
        let f = *torus.frame();
        for v in [0.0, 0.7, FRAC_PI_2, 2.5, -PI] {
            for axis in [f.z(), -f.z()] {
                let (s, c) = pm_numerics::sin_cos(v);
                let about = circle(f.origin() + f.z() * (2.0 * s), axis, 5.0 + 2.0 * c);
                let x = intersect(&about, &surface, (0.0, TAU), turn_around());
                assert_eq!(x.sections.len(), 1, "at v = {v}: {x:?}");
                on_both(&about, &surface, &x.sections[0]);
                on_line(&x.sections[0], false);
            }
        }
        // Outside the outer equator by twice the tolerance the circle keeps that distance: nothing, as the general way
        // finds.
        let off = circle(f.origin(), f.z(), 7.0 + 2.0 * TOL);
        assert!(agree(&off, &surface, (0.0, TAU), turn_around()).points.is_empty());
        assert!(intersect(&off, &surface, (0.0, TAU), turn_around()).sections.is_empty());
    }

    #[test]
    fn a_curve_in_a_plane_through_the_axis_meets_a_torus_where_it_meets_the_circles_of_its_tube() {
        let torus = ring();
        let surface = Surface::Torus(torus);
        let f = *torus.frame();
        let (r, n) = (f.radial(0.8), f.radial(0.8 + FRAC_PI_2));
        let c = f.origin() + r * 5.0;
        // A circle about a point of the tube crosses it twice; one beside it touches it from outside.
        let crossing = Curve::Circle(Circle::new(Frame::from_axes(c + r * 2.0, r, f.z(), n), 1.0));
        let x = agree(&crossing, &surface, (0.0, TAU), turn_around());
        assert_eq!(x.points.len(), 2);
        assert!(x.points.iter().all(|p| p.contact == Contact::Transversal));
        let touching = Curve::Circle(Circle::new(Frame::from_axes(c + r * 3.0, r, f.z(), n), 1.0));
        let x = agree(&touching, &surface, (0.0, TAU), turn_around());
        assert_eq!(x.points.len(), 1);
        assert_eq!(x.points[0].contact, Contact::Tangential);
        // A line through the axis pierces both tubes twice, a line along the axis through the tube twice.
        let through = line(f.origin() + f.z() * 0.5, r);
        assert_eq!(agree(&through, &surface, (-10.0, 10.0), turn_around()).points.len(), 4);
        let along = line(c + r * 0.5, f.z());
        assert_eq!(agree(&along, &surface, (-10.0, 10.0), turn_around()).points.len(), 2);
        // An ellipse across the tube in both halves.
        let wide = Curve::Ellipse(Ellipse::new(Frame::from_axes(f.origin(), r, f.z(), n), 6.0, 1.0));
        assert_eq!(agree(&wide, &surface, (0.0, TAU), turn_around()).points.len(), 4);
    }

    #[test]
    fn a_circle_of_the_tube_of_an_apple_lies_on_it_only_where_it_is_the_surface() {
        // R = 1 < r = 2: the circle of the tube crosses the axis, and only its arc |v| ≤ v_end is the surface.
        let apple = Torus::new(frame(Vec3::ZERO, Vec3::Z), 1.0, 2.0);
        let surface = Surface::Torus(apple);
        let end = apple.spindle_end();
        let circle = tube(&apple, 0.3, true);
        let range = Box2::new(Vec2::new(0.0, -end), Vec2::new(TAU, end));
        let x = intersect(&circle, &surface, (-PI, PI), range);
        assert_eq!(x.sections.len(), 1, "{x:?}");
        let s = &x.sections[0];
        assert!((s.t0 + end).abs() < 1e-9 && (s.t1 - end).abs() < 1e-9, "{s:?}");
        on_both(&circle, &surface, s);
    }

    #[test]
    fn circles_about_the_axis_and_halves_of_meridians_lie_on_a_sphere() {
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::new(1.0, 0.0, -1.0), Vec3::Z), 3.0));
        let range = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
        let (s, c) = pm_numerics::sin_cos(0.4);
        let latitude = circle(Vec3::new(1.0, 0.0, -1.0 + 3.0 * s), -Vec3::Z, 3.0 * c);
        let x = intersect(&latitude, &sphere, (0.0, TAU), range);
        assert_eq!(x.sections.len(), 1);
        on_both(&latitude, &sphere, &x.sections[0]);
        on_line(&x.sections[0], false);
        // A great circle through both poles is two halves of a meridian, each a line of constant u (one of them split
        // where the range of the circle begins).
        let meridian = circle(Vec3::new(1.0, 0.0, -1.0), Vec3::new(1.0, 1.0, 0.0), 3.0);
        let x = intersect(&meridian, &sphere, (0.0, TAU), range);
        let covered: f64 = x.sections.iter().map(|s| s.t1 - s.t0).sum();
        assert!(x.sections.len() >= 2 && (covered - TAU).abs() < 1e-12, "{x:?}");
        for section in &x.sections {
            on_both(&meridian, &sphere, section);
            on_line(section, true);
        }
        // A smaller circle in a plane through the axis crosses the meridian twice.
        let crossing = circle(Vec3::new(4.0, 0.0, -1.0), Vec3::Y, 1.0);
        assert_eq!(agree(&crossing, &sphere, (0.0, TAU), range).points.len(), 2);
    }

    #[test]
    fn circles_about_the_axis_and_generators_lie_on_a_cone() {
        let half_angle = 0.5;
        let cone = Cone::new(frame(Vec3::ZERO, Vec3::Z), 1.0, half_angle);
        let surface = Surface::Cone(cone);
        let range = Box2::new(Vec2::new(0.0, cone.apex_v()), Vec2::new(TAU, 10.0));
        let (s, c) = pm_numerics::sin_cos(half_angle);
        let about = circle(Vec3::new(0.0, 0.0, 2.0 * c), Vec3::Z, 1.0 + 2.0 * s);
        let x = intersect(&about, &surface, (0.0, TAU), range);
        assert_eq!(x.sections.len(), 1);
        on_both(&about, &surface, &x.sections[0]);
        on_line(&x.sections[0], false);
        let generator = cone.parameter_line(ParameterAxis::V, 2.0).expect("a generator");
        let x = intersect(&generator, &surface, (-1.0, 3.0), range);
        assert_eq!(x.sections.len(), 1);
        on_both(&generator, &surface, &x.sections[0]);
        on_line(&x.sections[0], true);
        // A line through the axis pierces both generators of its plane, above the apex.
        let across = line(Vec3::new(-5.0, 0.0, 3.0), Vec3::X);
        assert_eq!(agree(&across, &surface, (0.0, 10.0), range).points.len(), 2);
    }

    #[test]
    fn a_line_ending_on_a_torus_also_pierces_it_shortly_before() {
        // From the classification of a point against a filleted ring: the segment towards the inner point of the
        // fillet (a torus of radii 26.5 and 5) enters the tube 2.53 before its end, where it leaves the tube again.
        // Its last start value lies on the surface; the root search between it and the start value before, which lies
        // outside, would return it and lose the piercing inside the gap. Both piercings, as a polynomial of the
        // distance along the line confirms (238.0787).
        let torus = Surface::Torus(Torus::new(
            frame(Vec3::new(0.0, -5.0, 0.0), Vec3::new(0.0, -1.0, 0.0)),
            26.5,
            5.0,
        ));
        let p = Vec3::new(136.73407464861037, 105.23407464861036, 136.73407464861037);
        let q = torus.eval(PI, -FRAC_PI_4);
        let length = p.dist(q);
        let segment = line(p, (q - p) * (1.0 / length));
        let quarter = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, 0.0));
        let x = intersect(&segment, &torus, (0.0, length), quarter);
        assert_eq!(x.points.len(), 2, "{x:?}");
        assert!((x.points[0].t - 238.0787).abs() < 1e-3, "{x:?}");
        assert!((x.points[1].t - length).abs() < TOL);
        assert!(x.points.iter().all(|p| p.contact == Contact::Transversal));
    }

    #[test]
    fn spans_far_from_a_procedural_surface_are_left_out_and_the_points_stay_the_same() {
        let blend = growing_blend();
        let uv = Box2::new(Vec2::new(0.0, -PI), Vec2::new(10.0, PI));
        // A circle of radius 30 across the edge through the centre of the ball at x = 5, (5, 2, 8): it pierces the tube
        // of the blend twice there, and only one of its four spans comes near.
        let c = circle(Vec3::new(5.0, 32.0, 8.0), Vec3::X, 30.0);
        let job = job(&c, &blend, (0.0, TAU), uv);
        let (runs, pruned) = job.probed_runs();
        assert!(pruned, "{runs:?}");
        let left_out = job.general_over(&runs, pruned).expect("converges");
        let all = job.general_over(&[c.spans(0.0, TAU)], false).expect("converges");
        assert!(all.points.len() == 2 && all.sections.is_empty(), "{all:?}");
        assert_eq!(left_out.points.len(), all.points.len());
        for (p, q) in left_out.points.iter().zip(&all.points) {
            assert!(same_parameter(p.t, q.t), "{p:?} against {q:?}");
            assert!(
                same_parameter(p.uv.x, q.uv.x) && same_parameter(p.uv.y, q.uv.y),
                "{p:?} against {q:?}"
            );
            assert_eq!(p.contact, q.contact);
        }
        // A curve that comes near nowhere probes nowhere and meets nothing.
        let far = circle(Vec3::new(5.0, -30.0, -50.0), Vec3::Z, 10.0);
        let x = intersect(&far, &blend, (0.0, TAU), uv);
        assert!(x.points.is_empty() && x.sections.is_empty());
    }

    #[test]
    fn spans_far_from_an_analytic_surface_are_left_out_and_the_points_stay_the_same() {
        // A circle of radius 30 about z, whose four quarters are its spans: the plane x = 20 meets it at ±48°, the
        // sphere of radius 1 about (30, 0, 0) at about ±1.9°, both in the quarters beside the angle 0; the boxes of the
        // other two quarters lie beyond both.
        let c = circle(Vec3::ZERO, Vec3::Z, 30.0);
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(20.0, 0.0, 0.0), Vec3::X)));
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::new(30.0, 0.0, 0.0), Vec3::Z), 1.0));
        let wide = Box2::new(Vec2::new(-50.0, -50.0), Vec2::new(50.0, 50.0));
        for (surface, count) in [(&plane, 2), (&sphere, 2)] {
            let job = job(&c, surface, (0.0, TAU), wide);
            let (runs, pruned) = job.probed_runs();
            assert!(pruned, "{runs:?} on {surface}");
            let left_out = job.general_over(&runs, pruned).expect("converges");
            let all = job.general_over(&[c.spans(0.0, TAU)], false).expect("converges");
            assert!(all.points.len() == count && all.sections.is_empty(), "{all:?}");
            assert!(left_out.sections.is_empty(), "{left_out:?}");
            assert_eq!(left_out.points.len(), all.points.len());
            for (p, q) in left_out.points.iter().zip(&all.points) {
                assert!(same_parameter(p.t, q.t), "{p:?} against {q:?}");
                assert!(
                    same_parameter(p.uv.x, q.uv.x) && same_parameter(p.uv.y, q.uv.y),
                    "{p:?} against {q:?}"
                );
                assert_eq!(p.contact, q.contact);
            }
        }
        // A curve that lies on the surface keeps all its spans: a line in the plane, none of whose spans lies beyond
        // the tolerance.
        let top = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 10.0), Vec3::Z)));
        let on_top = Curve::Line(Line::new(Vec3::new(0.0, 1.0, 10.0), Vec3::X));
        let (runs, pruned) = job(&on_top, &top, (0.0, 10.0), region()).probed_runs();
        assert!(!pruned && runs.len() == 1, "{runs:?}");
    }

    /// The step of the central differences against which the rates of probes are checked: the error of the
    /// difference falls with the square of the step (h² · d‴ / 6) and the rounding rises with 1/h (ε · d / h), both
    /// below 10⁻⁸ for distances of a few millimetres at this step.
    const RATE_STEP: f64 = 1e-5;
    /// How far a central difference over [`RATE_STEP`] may lie from the rate of a probe: ten times the larger of the
    /// two errors of the difference, which are below 10⁻⁸.
    const RATE_AGREEMENT: f64 = 1e-7;

    /// The flat bilinear patch S(u, v) = (u, v, 0) over [0, 1]², a surface the probes measure over the range of the
    /// face, where a foot is held on its rim.
    fn flat_patch() -> Surface {
        use pm_geometry::{KnotVector, NurbsSurface};
        let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        let corner = |u: f64, v: f64| Vec3::new(u, v, 0.0);
        let corners = vec![corner(0.0, 0.0), corner(0.0, 1.0), corner(1.0, 0.0), corner(1.0, 1.0)];
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(Arc::clone(&knots), knots, corners, Vec::new()).expect("a patch"),
        ))
    }

    /// How many units in the last place the tests of the three-valued decisions of the general way move a position to
    /// each side: enough to flip the sign of a rate or a distance that lies within the rounding of zero.
    const ULP_SHIFTS: i32 = 6;

    /// The points (parameter and contact) of the general way of `curve` against `surface` over [t0, t1] and `uv`, with
    /// the root steps and the projections of the call.
    fn points_and_cost(
        curve: &Curve,
        surface: &Surface,
        range: (f64, f64),
        uv: Box2,
    ) -> (Vec<(f64, Contact)>, [u64; 2]) {
        use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};
        let (x, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            job(curve, surface, range, uv).general().expect("converges")
        });
        let counters = record.expect("recorded").counters;
        assert!(x.sections.is_empty(), "{x:?}");
        (
            x.points.iter().map(|p| (p.t, p.contact)).collect(),
            [counters.get(Counter::RootSteps), counters.get(Counter::Projections)],
        )
    }

    /// The circle of radius 2 about the axis `tilt` through `base`, as a curve on a cylinder (a u line of it), so that
    /// the general way decides it by probes against any surface; its parameter is the angle u.
    fn circle_on_a_cylinder(base: Vec3, tilt: Vec3) -> Curve {
        use pm_geometry::SurfaceCurve;
        let cylinder = Surface::Cylinder(Cylinder::new(frame(base, tilt), 2.0));
        let along = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        Curve::Surface(Arc::new(SurfaceCurve::new(cylinder, along)))
    }

    #[test]
    fn a_touch_on_a_start_value_whose_rate_lies_within_the_rounding_is_taken_there_whichever_its_sign() {
        // A circle touching a sphere from outside at u = π, a start value (the quarters of the period and their
        // eighths), 0.3 tolerances apart: the rate of the distance there is zero up to the rounding, of either sign as
        // the sphere moves by units in the last place. Within the target over the gaps beside it, so the start value
        // takes the touch, and no search of an extremum runs on either side of it, whatever the sign.
        let base = Vec3::new(0.1, 0.2, 0.3);
        let tilt = Vec3::new(0.3, 0.5, 0.8).normalized().expect("not zero");
        let circle = circle_on_a_cylinder(base, tilt);
        let top = circle.eval(PI);
        let out = (top - base).normalized().expect("not zero");
        let side = out.cross(tilt);
        let uv = Box2::new(Vec2::new(-PI, -FRAC_PI_2), Vec2::new(PI, FRAC_PI_2));
        let mut signs = (false, false);
        let mut first = None;
        for k in -ULP_SHIFTS..=ULP_SHIFTS {
            let shift = k as f64 * f64::EPSILON;
            let centre = top + out * (3.0 + 0.3 * TOL) + side * (4.0 * shift) + tilt * (3.0 * shift);
            let sphere = Surface::Sphere(Sphere::new(frame(centre, tilt), 3.0));
            let rate = job(&circle, &sphere, (0.0, TAU), uv).probe(PI).rate;
            signs = (signs.0 || rate < 0.0, signs.1 || rate > 0.0);
            let (points, cost) = points_and_cost(&circle, &sphere, (0.0, TAU), uv);
            assert_eq!(points, vec![(PI, Contact::Tangential)], "shift {k}");
            assert_eq!(cost[0], 0, "no root search at shift {k}");
            match first {
                None => first = Some(cost),
                Some(c) => assert_eq!(cost, c, "shift {k}"),
            }
        }
        assert_eq!(signs, (true, true), "the rate at the touch takes both signs");
    }

    #[test]
    fn a_line_at_its_closest_approach_on_a_start_value_is_decided_there_without_a_bisection_on_the_rounding() {
        // A line as a curve on a flat strip, passing a sphere at a start value half a tolerance away from it: its rate
        // there is the rounding of zero and its bend vanishes (a line), so a search of the extremum from it on either
        // side would bisect down to the parameter resolution. Within the target, the start value takes the touch.
        let sphere_at = |shift: f64| {
            let centre = Vec3::new(5.0 + shift, 3.0 + 0.5 * TOL, 0.2);
            Surface::Sphere(Sphere::new(frame(centre, Vec3::Z), 3.0))
        };
        let (on, ..) = on_strip(Vec3::new(0.0, 0.0, 0.2), Vec3::X, (0.0, 10.0));
        let uv = Box2::new(Vec2::new(-PI, -FRAC_PI_2), Vec2::new(PI, FRAC_PI_2));
        let mut first = None;
        for k in -ULP_SHIFTS..=ULP_SHIFTS {
            let sphere = sphere_at(k as f64 * 5.0 * f64::EPSILON);
            let (points, cost) = points_and_cost(&on, &sphere, (0.0, 1.0), uv);
            assert_eq!(points, vec![(0.5, Contact::Tangential)], "shift {k}");
            match first {
                None => first = Some(cost),
                Some(c) => assert_eq!(cost, c, "shift {k}"),
            }
        }
    }

    #[test]
    fn a_curve_on_a_plane_over_part_of_its_range_has_its_start_values_there_as_points_whatever_their_signs() {
        // A cubic in the parameter plane of a flat strip in z = 0 that runs along v = ½ (y = 0) over its first span and
        // leaves it over the second, against the plane y = 0 moved by units in the last place: the start values of the
        // first span lie on the plane within the rounding, of either sign, and are points with no crossing between
        // them; the moved ends of the gaps beside them lie on the plane as well.
        use pm_geometry::{KnotVector, NurbsCurve2, NurbsSurface, SurfaceCurve};
        let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        let corner = |u: f64, v: f64| Vec3::new(4.0 * u, 4.0 * v - 2.0, 0.0);
        let strip = NurbsSurface::new(
            Arc::clone(&linear),
            linear,
            vec![corner(0.0, 0.0), corner(0.0, 1.0), corner(1.0, 0.0), corner(1.0, 1.0)],
            Vec::new(),
        )
        .expect("a strip");
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false).expect("knots");
        let plane_points: Vec<Vec2> = [0.0, 0.15, 0.3, 0.45, 0.6]
            .iter()
            .enumerate()
            .map(|(i, &u)| Vec2::new(u, if i < 4 { 0.5 } else { 0.8 }))
            .collect();
        let pcurve = PCurve::Nurbs2(Arc::new(
            NurbsCurve2::new(Arc::new(knots), plane_points, Vec::new()).expect("a cubic"),
        ));
        let on = Curve::Surface(Arc::new(SurfaceCurve::new(Surface::Nurbs(Arc::new(strip)), pcurve)));
        let mut first = None;
        for k in -ULP_SHIFTS..=ULP_SHIFTS {
            let plane = Surface::Plane(Plane::new(frame(Vec3::new(0.0, k as f64 * f64::EPSILON, 0.0), Vec3::Y)));
            let (points, cost) = points_and_cost(&on, &plane, (0.0, 2.0), region());
            match &first {
                None => first = Some((points, cost)),
                Some((p, c)) => {
                    assert_eq!(points.len(), p.len(), "shift {k}: {points:?} against {p:?}");
                    for (x, y) in points.iter().zip(p) {
                        assert!(
                            (x.0 - y.0).abs() < 1e-12 && x.1 == y.1,
                            "shift {k}: {points:?} against {p:?}"
                        );
                    }
                    assert_eq!(cost, *c, "shift {k}");
                }
            }
        }
        let (points, _) = first.expect("run");
        assert_eq!(
            points.len(),
            1,
            "one point where the curve lies on the plane over its first span: {points:?}"
        );
    }

    #[test]
    fn an_extremum_on_the_surface_between_start_values_is_a_touch_whatever_its_sign() {
        // The circle of the test above touching the sphere exactly, at u = π + 0.05 between two start values: the
        // extremum that the search on the rate finds lies on the sphere within the target, of either sign as the sphere
        // moves by units in the last place, and is a touch there.
        let base = Vec3::new(0.1, 0.2, 0.3);
        let tilt = Vec3::new(0.3, 0.5, 0.8).normalized().expect("not zero");
        let circle = circle_on_a_cylinder(base, tilt);
        let at = PI + 0.05;
        let top = circle.eval(at);
        let out = (top - base).normalized().expect("not zero");
        let uv = Box2::new(Vec2::new(-PI, -FRAC_PI_2), Vec2::new(PI, FRAC_PI_2));
        for k in -ULP_SHIFTS..=ULP_SHIFTS {
            let centre = top + out * (3.0 + k as f64 * 4.0 * f64::EPSILON);
            let sphere = Surface::Sphere(Sphere::new(frame(centre, tilt), 3.0));
            let (points, _) = points_and_cost(&circle, &sphere, (0.0, TAU), uv);
            assert_eq!(points.len(), 1, "shift {k}: {points:?}");
            assert_eq!(points[0].1, Contact::Tangential, "shift {k}: {points:?}");
            assert!((points[0].0 - at).abs() < 1e-6, "shift {k}: {points:?}");
        }
    }

    #[test]
    fn the_rate_of_a_probe_is_the_derivative_of_its_distance_also_where_its_foot_is_held_on_the_rim() {
        let patch = flat_patch();
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let difference = |job: &Job<'_>, t: f64| {
            let (before, after) = (job.probe(t - RATE_STEP), job.probe(t + RATE_STEP));
            (
                (after.distance - before.distance) / (2.0 * RATE_STEP),
                (after.rate - before.rate) / (2.0 * RATE_STEP),
            )
        };
        // Above the patch the foot lies inside: the rate is n · C′, and the distance its height.
        let over = line(Vec3::new(0.3, 0.5, 1.0), Vec3::new(0.6, 0.0, 0.8));
        let inside = job(&over, &patch, (0.0, 0.5), unit);
        let p = inside.probe(0.25);
        assert_eq!(p.rate, p.normal.dot(over.derivative(0.25)));
        assert_eq!(
            Held::of(p.foot, unit, over.eval(0.25) - patch.eval(p.foot.x, p.foot.y), p.normal),
            None
        );
        // Beside it, past the rim u = 1, the foot is held there and moves along it in v: the distance is that from the
        // rim, its rate û · C′, which the central difference of the distance agrees with, and n · C′ = 0.64 does not;
        // its bend counts the motion of the foot along the rim (without it, it would be off by 0.48² / d).
        let beside = line(Vec3::new(1.5, 0.2, 0.2), Vec3::new(0.6, 0.48, 0.64));
        let held = job(&beside, &patch, (0.0, 2.0), unit);
        for t in [0.3, 0.6, 0.9] {
            let q = held.probe(t);
            assert_eq!(q.foot.x, 1.0, "the foot is held on the rim at {t}");
            assert_eq!(
                Held::of(q.foot, unit, beside.eval(t) - patch.eval(q.foot.x, q.foot.y), q.normal),
                Some(Held::AlongV)
            );
            let (slope, curvature) = difference(&held, t);
            assert!((q.rate - slope).abs() < RATE_AGREEMENT, "{q:?} against {slope} at {t}");
            assert!(
                (q.normal.dot(beside.derivative(t)) - slope).abs() > 0.1,
                "n · C′ is no derivative at {t}"
            );
            assert!(
                (q.bend - curvature).abs() < RATE_AGREEMENT,
                "{q:?} against {curvature} at {t}"
            );
        }
        // Beyond a corner the foot stays at the corner: the bend is the second derivative of the distance from it.
        let past = line(Vec3::new(1.5, 1.4, 0.2), Vec3::new(0.6, 0.48, 0.64));
        let cornered = job(&past, &patch, (0.0, 2.0), unit);
        let q = cornered.probe(1.0);
        assert_eq!((q.foot.x, q.foot.y), (1.0, 1.0));
        assert_eq!(
            Held::of(q.foot, unit, past.eval(1.0) - patch.eval(1.0, 1.0), q.normal),
            Some(Held::Corner)
        );
        let (slope, curvature) = difference(&cornered, 1.0);
        assert!(
            (q.rate - slope).abs() < RATE_AGREEMENT && (q.bend - curvature).abs() < RATE_AGREEMENT,
            "{q:?}"
        );
    }

    /// The biquadratic patch S(u, v) = (u, v, u² + v²) over [0, 1]², a bowl whose normal turns along its rims.
    fn bowl() -> Surface {
        use pm_geometry::{KnotVector, NurbsSurface};
        let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots"));
        // The Bernstein coefficients of t (0, ½, 1) and of t² (0, 0, 1).
        let (line, square) = ([0.0, 0.5, 1.0], [0.0, 0.0, 1.0]);
        let mut points = Vec::new();
        for i in 0..3 {
            for j in 0..3 {
                points.push(Vec3::new(line[i], line[j], square[i] + square[j]));
            }
        }
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(Arc::clone(&knots), knots, points, Vec::new()).expect("a patch"),
        ))
    }

    #[test]
    fn the_offset_along_the_normal_has_its_derivative_also_where_the_foot_is_held_on_a_rim_of_a_bowl() {
        // Against the bowl S = (u, v, u² + v²) over [0, 1]², whose normal turns along its rims: inside, the offset
        // along the normal is the signed distance and its rate n · C′; past the rim u = 1 (the foot moving
        // in v), past v = 1 (moving in u) and beyond the corner the central difference of the offset along the normal
        // agrees with its rate, n · C′ + (C − S) · n_w · w′, and along a rim n · C′ alone does not.
        let surface = bowl();
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let difference = |job: &Job<'_>, t: f64| {
            let (before, after) = (job.probe(t - RATE_STEP), job.probe(t + RATE_STEP));
            (after.across - before.across) / (2.0 * RATE_STEP)
        };
        let over = line(Vec3::new(0.3, 0.4, 1.5), Vec3::new(0.6, 0.0, 0.8));
        let inside = job(&over, &surface, (0.0, 0.5), unit);
        let p = inside.probe(0.25);
        assert!(!p.held, "{p:?}");
        assert_eq!((p.across, p.across_rate), (p.counted_on(Side::Above).0, p.rate));
        let cases = [
            (line(Vec3::new(1.45, 0.1, 1.3), Vec3::new(0.1, 0.4, 0.3)), Held::AlongV),
            (line(Vec3::new(0.1, 1.45, 1.3), Vec3::new(0.4, 0.1, 0.3)), Held::AlongU),
            (line(Vec3::new(1.6, 1.7, 2.5), Vec3::new(0.1, 0.1, 0.3)), Held::Corner),
        ];
        for (curve, how) in cases {
            let held = job(&curve, &surface, (0.0, 1.0), unit);
            for t in [0.3, 0.5, 0.7] {
                let q = held.probe(t);
                let offset = curve.eval(t) - surface.eval(q.foot.x, q.foot.y);
                assert_eq!(
                    Held::of(q.foot, unit, offset, q.normal),
                    Some(how),
                    "{how:?} at {t}: {q:?}"
                );
                let slope = difference(&held, t);
                assert!(
                    (q.across_rate - slope).abs() < RATE_AGREEMENT,
                    "{how:?} at {t}: {q:?} against {slope}"
                );
                let fixed = q.normal.dot(curve.derivative(t));
                match how {
                    Held::AlongU | Held::AlongV => {
                        assert!((fixed - slope).abs() > RATE_AGREEMENT, "{how:?}: n · C′ alone at {t}")
                    }
                    Held::Corner => assert_eq!(q.across_rate, fixed, "at a corner the foot stays"),
                }
            }
        }
    }

    #[test]
    fn a_circle_touching_the_tangent_plane_beside_the_rim_within_the_tolerance_touches_there_from_either_side() {
        // A circle of radius 0.2 in the plane x = −tol/2, half a tolerance beside the rim u = 0 of the flat patch, with
        // its top at t = 0 in z = 0, from below and from above: the point of the curve lies beside the range, the
        // offset along the normal there is the rounding of zero, and the distance from the rim is tol/2, so the curve
        // touches the patch at t = 0 from either side. So it does with the circle moved by half a tolerance towards
        // the patch or away from it, and not with the circle a quarter tolerance beyond the tolerance beside the rim,
        // or moved away from the patch by a tolerance (√1.25 tolerances from the rim).
        let patch = flat_patch();
        let uv = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        // The circle whose point at t = 0 lies at (x · tol, ½, z · tol), with the centre beyond it to the side `away`
        // of the patch (−1 below it, +1 above it).
        let circle = |x: f64, z: f64, away: f64| {
            let centre = Vec3::new(x * TOL, 0.5, z * TOL + away * 0.2);
            Curve::Circle(Circle::new(
                Frame::new(centre, Vec3::X, -Vec3::Z * away).expect("a frame"),
                0.2,
            ))
        };
        for away in [-1.0, 1.0] {
            // The top is a start value beside the range, the nearest approach of its run: taken without a search.
            let top = circle(-0.5, 0.0, away);
            assert_eq!(job(&top, &patch, (-PI, PI), uv).probe(0.0).place, Place::Beside);
            assert_eq!(
                points_and_cost(&top, &patch, (-PI, PI), uv).1[0],
                0,
                "no root search from {away}"
            );
            for z in [0.0, -0.5, 0.5] {
                let c = circle(-0.5, z, away);
                let (points, _) = points_and_cost(&c, &patch, (-PI, PI), uv);
                assert_eq!(points.len(), 1, "{away} {z}: {points:?}");
                let (t, contact) = points[0];
                assert_eq!(contact, Contact::Tangential, "{away} {z}: {points:?}");
                assert!(t.abs() < TOUCH_ZONE, "{away} {z}: {points:?}");
                // The shortcut against the general case: followed from the touch, the curve leaves on the side of its
                // centre both times.
                let j = job(&c, &patch, (-PI, PI), uv);
                assert_eq!(j.contact(t, j.probe(t).foot), contact, "{away} {z}");
            }
            for (x, z) in [(-1.25, 0.0), (-0.5, away)] {
                let (points, _) = points_and_cost(&circle(x, z, away), &patch, (-PI, PI), uv);
                assert!(points.is_empty(), "{away} {x} {z}: {points:?}");
            }
        }
    }

    /// The cubic (x + t, ½, h(t)) over [−1, 1] with h = |t|³ for t ≥ 0, and for t < 0 where `lifted_before`, h = 0
    /// elsewhere: in the plane of the flat patch at t = 0, above it for t > 0 and, for t < 0, above it too or in its
    /// plane. B-splines of degree 3 on the knots −1, 0, 1 reproduce t at their Greville abscissae (−1, −⅔, 0, ⅔, 1)
    /// and give |t|³ on each piece from the one end coefficient of that piece.
    fn lifted_cubic(x: f64, lifted_before: bool) -> Curve {
        use pm_geometry::{KnotVector, NurbsCurve};
        let knots = KnotVector::new(3, vec![-1.0, -1.0, -1.0, -1.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots");
        let before = if lifted_before { 1.0 } else { 0.0 };
        let points = vec![
            Vec3::new(x - 1.0, 0.5, before),
            Vec3::new(x - 2.0 / 3.0, 0.5, 0.0),
            Vec3::new(x, 0.5, 0.0),
            Vec3::new(x + 2.0 / 3.0, 0.5, 0.0),
            Vec3::new(x + 1.0, 0.5, 1.0),
        ];
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("a cubic"),
        ))
    }

    #[test]
    fn a_curve_that_leaves_a_point_on_the_rim_beside_the_range_touches_there_as_it_does_inside() {
        // The special case against the general one: inside the flat patch, at x = ½, a curve that leaves its plane
        // above it on both sides touches it. On the rim u = 0 the same curve leaves above for t > 0 but beside the
        // range for t < 0, where it runs on in the plane of the patch (or rises from it by |t|³, far less than its
        // distance |t| from the rim): no side there, and it has not gone over to the other side: a touch, as inside.
        let patch = flat_patch();
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let inside = lifted_cubic(0.5, true);
        let job_inside = job(&inside, &patch, (-1.0, 1.0), unit);
        let general = job_inside.contact(0.0, Vec2::new(0.5, 0.5));
        assert_eq!(general, Contact::Tangential);
        for lifted in [false, true] {
            let on_rim = lifted_cubic(0.0, lifted);
            let job_rim = job(&on_rim, &patch, (-1.0, 1.0), unit);
            // Where it has left by the probe distance of the contact.
            let left = -CONTACT_PROBE_FACTOR * TOL;
            assert_eq!(job_rim.probe(left).place, Place::Beside, "{lifted}");
            assert_eq!(job_rim.contact(0.0, Vec2::new(0.0, 0.5)), general, "{lifted}");
        }
    }

    #[test]
    fn the_contact_pierces_only_where_the_curve_leaves_on_opposite_sides_or_does_not_leave() {
        // Every arm of the rule: opposite sides pierce; the same side, a side and beside the range, or beside it on
        // both sides touch (beside the rim the curve has not gone over to the other side); not leaving to one side
        // pierces, whatever the other.
        use Contact::{Tangential, Transversal};
        let (below, above) = (Leaving::Side(Side::Below), Leaving::Side(Side::Above));
        let (beside, stays) = (Leaving::Beside, Leaving::Stays);
        let rule = [
            ([below, above], Transversal),
            ([above, below], Transversal),
            ([below, below], Tangential),
            ([above, above], Tangential),
            ([below, beside], Tangential),
            ([beside, above], Tangential),
            ([beside, beside], Tangential),
            ([stays, above], Transversal),
            ([below, stays], Transversal),
            ([beside, stays], Transversal),
            ([stays, stays], Transversal),
        ];
        for (leaving, contact) in rule {
            assert_eq!(contact_of(leaving), contact, "{leaving:?}");
        }
    }

    #[test]
    fn a_curve_in_the_tangent_plane_passing_a_corner_within_the_tolerance_touches_whether_on_the_surface_or_beside() {
        // A parabola in the tangent plane of the flat patch at its corner (0, 0), z = t² over [−1, 1] (its eighths
        // the start values), its vertex at t = 0 at the distance `gap` from the corner, beyond the range: within the
        // target of the projection the probe there lies on the surface and its contact is followed, which leaves
        // beside the range on both sides; beyond the target and within the tolerance it lies beside the range, the
        // nearest approach of its run, a touch on the start value by the rule at its neighbours above the patch, the
        // shortcut of following the curve, which gives the same. Either way one touch.
        use pm_geometry::{KnotVector, NurbsCurve};
        use std::f64::consts::FRAC_1_SQRT_2;
        let patch = flat_patch();
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let along = Vec3::new(FRAC_1_SQRT_2, -FRAC_1_SQRT_2, 0.0);
        let vertex = |gap: f64| Vec3::new(-gap * FRAC_1_SQRT_2, -gap * FRAC_1_SQRT_2, 0.0);
        let parabola = |gap: f64| {
            let knots = KnotVector::new(2, vec![-1.0, -1.0, -1.0, 1.0, 1.0, 1.0], false).expect("knots");
            let points = vec![
                vertex(gap) - along + Vec3::Z,
                vertex(gap) - Vec3::Z,
                vertex(gap) + along + Vec3::Z,
            ];
            Curve::Nurbs(Arc::new(
                NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("a parabola"),
            ))
        };
        for (gap, on) in [(0.5 * PROJECTION_TARGET, true), (0.5 * TOL, false), (0.9 * TOL, false)] {
            let c = parabola(gap);
            let job = job(&c, &patch, (-1.0, 1.0), unit);
            let probe = job.probe(0.0);
            assert_eq!(matches!(probe.place, Place::On { .. }), on, "{gap}: {probe:?}");
            assert!(on || probe.place == Place::Beside, "{gap}: {probe:?}");
            let (runs, pruned) = job.probed_runs();
            let x = job.general_over(&runs, pruned).expect("converges");
            let points: Vec<(f64, Contact)> = x.points.iter().map(|p| (p.t, p.contact)).collect();
            assert_eq!(points, vec![(0.0, Contact::Tangential)], "{gap}: {x:?}");
            assert_eq!(job.contact(0.0, probe.foot), Contact::Tangential, "{gap}");
        }
    }

    #[test]
    fn an_extremum_between_start_values_beside_the_range_with_no_side_is_followed_for_its_contact() {
        // A line in the plane of the flat patch past its corner (0, 0), half a tolerance from it at t = 0 of the
        // range [−1, 1.2]. No start value comes within the tolerance (t = 0 is none), so it is no section; all lie
        // beside the range with no side, and the nearest approach lies inside a gap between two of them, whose
        // neighbours beyond the gap it does not know. The search of the extremum finds it, and its contact is left
        // open, to be followed: beside the range on both sides, a touch.
        use std::f64::consts::FRAC_1_SQRT_2;
        let patch = flat_patch();
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let off = -0.5 * TOL * FRAC_1_SQRT_2;
        let c = line(Vec3::new(off, off, 0.0), Vec3::new(1.0, -1.0, 0.0));
        let range = (-1.0, 1.2);
        let job = job(&c, &patch, range, unit);
        let (runs, pruned) = job.probed_runs();
        let x = job.general_over(&runs, pruned).expect("converges");
        assert!(x.sections.is_empty() && x.points.len() == 1, "{x:?}");
        assert_eq!(x.points[0].contact, Contact::Tangential, "{x:?}");
        let (ts, probes) = job.start_values(&runs[0]);
        assert!(!ts.contains(&0.0), "{ts:?}");
        assert!(probes.iter().all(|p| p.place == Place::Beside), "{probes:?}");
        let mut found = Vec::new();
        job.run_points(&ts, &probes, &mut found).expect("converges");
        assert_eq!(found.len(), 1);
        let (point, contact) = (found[0].point, found[0].contact);
        assert!(point.t.abs() < TOUCH_ZONE, "{point:?}");
        assert_eq!(contact, None, "{point:?}");
        assert_eq!(job.contact(point.t, point.uv), Contact::Tangential);
    }

    #[test]
    fn a_curve_running_along_the_rim_beside_the_range_within_the_tolerance_touches_once() {
        // A cubic spline at x = −tol/2, half a tolerance beside the rim u = 0 of the flat patch, in its plane for y
        // from ¼ to ¾ and rising above it towards both ends (by its first and last B-spline, which vanish there with
        // their first two derivatives; y is linear, its control points at the Greville abscissae): a run of start
        // values beside the range, each the nearest approach of the stretch between start values above the patch
        // coming down to it and leaving it, each a touch, and the curve stays within the tolerance between them: one
        // touch, joined in the middle of the chain. No section: the curve leaves the tolerance of the surface
        // continued beyond its rim.
        use pm_geometry::{KnotVector, NurbsCurve};
        let patch = flat_patch();
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.25, 0.75, 1.0, 1.0, 1.0, 1.0], false).expect("knots");
        let beside = -0.5 * TOL;
        let points = [
            (0.0, 0.1),
            (0.25 / 3.0, 0.0),
            (1.0 / 3.0, 0.0),
            (2.0 / 3.0, 0.0),
            (2.75 / 3.0, 0.0),
            (1.0, 0.1),
        ]
        .map(|(y, z)| Vec3::new(beside, y, z))
        .to_vec();
        let along = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("a spline"),
        ));
        let job = job(&along, &patch, (0.0, 1.0), unit);
        assert_eq!(job.probe(0.5).place, Place::Beside);
        let (runs, pruned) = job.probed_runs();
        let x = job.general_over(&runs, pruned).expect("converges");
        assert!(x.sections.is_empty(), "{x:?}");
        let points: Vec<(f64, Contact)> = x.points.iter().map(|p| (p.t, p.contact)).collect();
        assert_eq!(points.len(), 1, "{x:?}");
        assert_eq!(points[0].1, Contact::Tangential, "{x:?}");
        assert!((points[0].0 - 0.5).abs() < TOUCH_ZONE, "{x:?}");
    }

    #[test]
    fn the_projection_onto_a_blend_places_a_foot_held_along_its_rim_to_the_held_foot_target() {
        // Points beyond the rim v = −½ of the rim blend over its range, at distances from 10⁻⁶ to 0.1 beyond it and
        // off its tangent plane: the probe holds the foot on the rim, and the part of the offset along the rim, the
        // residual of the projection along it, lies within the target that the accuracy of the rate at a held foot is
        // derived from (`HELD_FOOT_TARGET`).
        let blend = crate::surface_test_support::rim_blend();
        let rim = -0.5;
        let uv = Box2::new(Vec2::new(0.5, rim), Vec2::new(2.0, PI));
        for u in [0.6, 0.9, 1.25, 1.6, 1.9] {
            let d = blend.derivatives(u, rim, 1);
            let normal = blend.normal(u, rim);
            let beyond = -d.at(0, 1).normalized().expect("a speed in v");
            for reach in [1e-6, 1e-4, 1e-2, 1e-1] {
                for lift in [-0.01, 0.0, 0.01] {
                    let p = blend.eval(u, rim) + beyond * reach + normal * lift;
                    let through = line(p, Vec3::new(0.3, 0.4, 0.5));
                    let probe = job(&through, &blend, (-1.0, 1.0), uv).probe(0.0);
                    assert!(probe.held, "{u} {reach} {lift}: {probe:?}");
                    let foot = blend.derivatives(probe.foot.x, probe.foot.y, 1);
                    let rim_direction = foot.at(1, 0).normalized().expect("a speed in u");
                    let along = (p - foot.at(0, 0)).dot(rim_direction);
                    assert!(
                        along.abs() <= HELD_FOOT_TARGET,
                        "{u} {reach} {lift}: {along:e} along the rim at {:?}",
                        probe.foot
                    );
                }
            }
        }
    }

    #[test]
    fn a_crossing_from_a_point_beside_the_range_is_that_point_and_one_beyond_the_rim_lies_in_the_tangent_plane() {
        // Against the flat patch over [0, 1]²: a line from the plane of the patch beyond the rim u = 0 down through
        // the range, and one up from below the range into that plane: the offset along the normal is zero at the end
        // beside the range, which is the root. A line beyond the rim from above the plane to below it, all its feet
        // held on the rim: the root of the offset along the normal is where it passes the plane, z = 0.
        let patch = flat_patch();
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let down = line(Vec3::new(-0.5, 0.5, 0.0), Vec3::new(1.0, 0.0, -1.0));
        let job_down = job(&down, &patch, (0.0, 1.0), unit);
        let (a, b) = (job_down.probe(0.0), job_down.probe(1.0));
        assert_eq!((a.place, b.place), (Place::Beside, Place::Below));
        assert_eq!(job_down.crossing((0.0, &a), (1.0, &b)).expect("the end"), 0.0);
        let up = line(Vec3::new(0.2, 0.5, -0.7), Vec3::new(-1.0, 0.0, 1.0));
        let reach = Vec3::new(-0.7, 0.0, 0.7).length();
        let job_up = job(&up, &patch, (0.0, 1.0), unit);
        let (a, b) = (job_up.probe(0.0), job_up.probe(reach));
        assert_eq!((a.place, b.place), (Place::Below, Place::Beside));
        assert_eq!(job_up.crossing((0.0, &a), (reach, &b)).expect("the end"), reach);
        let past = line(Vec3::new(-0.5, 0.2, 0.3), Vec3::new(0.0, 0.6, -0.8));
        let job_past = job(&past, &patch, (0.0, 1.0), unit);
        let (a, b) = (job_past.probe(0.0), job_past.probe(1.0));
        assert!(
            a.held && b.held && a.place == Place::Above && b.place == Place::Below,
            "{a:?} {b:?}"
        );
        let t = job_past.crossing((0.0, &a), (1.0, &b)).expect("converges");
        assert!(past.eval(t).z.abs() <= PROJECTION_TARGET, "at {t}: {:?}", past.eval(t));
    }

    #[test]
    fn a_stretch_beside_the_range_counts_on_the_side_of_its_neighbours_and_on_none_between_opposite_sides() {
        // The probes of lines against the flat patch over [0, 1]²: beside the range between two probes below it the
        // stretch counts below; between a probe above and one below it counts on neither; a run beside the range
        // alone counts above, as the distance itself; on the surface a probe counts above, its side not asked.
        let patch = flat_patch();
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        // The probe at a point, of a line through it; its place depends on the point only.
        let at = |x: f64, z: f64| job(&line(Vec3::new(x, 0.5, z), Vec3::Y), &patch, (-1.0, 1.0), unit).probe(0.0);
        let (below, beside, further, above, on) =
            (at(0.5, -0.5), at(-0.3, 0.0), at(-0.5, 0.0), at(0.5, 0.5), at(0.5, 0.0));
        let places = [below.place, beside.place, further.place, above.place];
        assert_eq!(places, [Place::Below, Place::Beside, Place::Beside, Place::Above]);
        assert_eq!(
            approach_sides(&[below, beside, further, below]),
            vec![Some(Side::Below); 4]
        );
        assert_eq!(
            approach_sides(&[above, beside, further, below]),
            vec![Some(Side::Above), None, None, Some(Side::Below)]
        );
        assert_eq!(approach_sides(&[beside, further]), vec![Some(Side::Above); 2]);
        assert_eq!(approach_sides(&[beside, below]), vec![Some(Side::Below); 2]);
        assert!(matches!(on.place, Place::On { .. }), "{on:?}");
        assert_eq!(approach_sides(&[on, beside]), vec![Some(Side::Above); 2]);
    }

    #[test]
    fn a_start_value_beside_the_range_between_opposite_sides_is_the_crossing_beyond_the_rim_within_the_tolerance() {
        // Lines along the normal of the flat patch over [0, 1]² over the range [0, 2], whose eighths are the start
        // values, passing z = 0 at the start value t = 1: half a tolerance beside the rim u = 0 upwards and downwards,
        // and half a tolerance beside the corner (0, 0). The probe there lies beside the range with no side, its
        // neighbours at 0.75 and 1.25 on opposite sides, and the rate of the distance there is zero: no gap beside it
        // is searched. The start value is the root of the offset along the normal, where the line passes from one
        // side to the other within the tolerance of the rim: one point, piercing, as the curve followed from it
        // leaves below and above, each with a side ([`contact_of`]). A quarter tolerance beyond the tolerance of the
        // rim, none.
        use std::f64::consts::SQRT_2;
        let patch = flat_patch();
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let range = (0.0, 2.0);
        let corner = 0.5 * TOL / SQRT_2;
        let cases = [
            (Vec3::new(-0.5 * TOL, 0.5, -1.0), Vec3::Z),
            (Vec3::new(-0.5 * TOL, 0.5, 1.0), -Vec3::Z),
            (Vec3::new(-corner, -corner, -1.0), Vec3::Z),
        ];
        for (origin, direction) in cases {
            let passing = line(origin, direction);
            assert!(distance_samples(&passing.spans(range.0, range.1)).contains(&1.0));
            let job = job(&passing, &patch, range, unit);
            let places = [0.75, 1.0, 1.25].map(|t| job.probe(t).place);
            assert_eq!(places[1], Place::Beside, "{origin:?}");
            assert!(
                matches!(
                    (places[0], places[2]),
                    (Place::Below, Place::Above) | (Place::Above, Place::Below)
                ),
                "{origin:?}: {places:?}"
            );
            let (runs, pruned) = job.probed_runs();
            let x = job.general_over(&runs, pruned).expect("converges");
            assert!(x.sections.is_empty(), "{origin:?}: {x:?}");
            let points: Vec<(f64, Contact)> = x.points.iter().map(|p| (p.t, p.contact)).collect();
            assert_eq!(points, vec![(1.0, Contact::Transversal)], "{origin:?}");
            assert_eq!(job.contact(1.0, x.points[0].uv), Contact::Transversal, "{origin:?}");
        }
        let far = line(Vec3::new(-1.25 * TOL, 0.5, -1.0), Vec3::Z);
        let job_far = job(&far, &patch, range, unit);
        assert_eq!(job_far.probe(1.0).place, Place::Beside);
        let (runs, pruned) = job_far.probed_runs();
        let x = job_far.general_over(&runs, pruned).expect("converges");
        assert!(x.points.is_empty() && x.sections.is_empty(), "{x:?}");
    }

    #[test]
    fn a_line_passing_the_rim_of_a_blend_within_the_tolerance_touches_it_without_bisecting_the_noise_of_its_rate() {
        // The rim blend over v ≥ −0.5, and a line along u in its tangent plane at (1.25, −0.5), 3·10⁻⁶ beyond the rim
        // v = −0.5, nearest to it between two start values: there the foot is held on the rim, placed along it by the
        // stations of the blend to the target of the projection, and the rate of the distance is known only to |C′|
        // times that over the distance, 3.3·10⁻³. A search of its root to the parameter resolution (the search with
        // the target zero, as before) bisects onto that noise; the general way ends where the rate is flat within its
        // accuracy and takes the best probe: the same touch (within its zone, within the tolerance) for fewer
        // projections in the whole intersection than that search alone takes.
        use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};
        const BESIDE: f64 = 3e-6;
        const NEAREST: f64 = 0.5123;
        let blend = crate::surface_test_support::rim_blend();
        let (u, rim) = (1.25, -0.5);
        let uv = Box2::new(Vec2::new(0.5, rim), Vec2::new(2.0, PI));
        let d = blend.derivatives(u, rim, 1);
        let along = d.at(1, 0).normalized().expect("a speed in u");
        let beyond = -d.at(0, 1).normalized().expect("a speed in v");
        let passing = line(blend.eval(u, rim) + beyond * BESIDE - along * NEAREST, along);
        let (points, cost) = points_and_cost(&passing, &blend, (0.0, 1.0), uv);
        // The search with the target zero over the gap of start values about the nearest place.
        let job = job(&passing, &blend, (0.0, 1.0), uv);
        let ts = distance_samples(&passing.spans(0.0, 1.0));
        let k = ts.iter().position(|&t| t > NEAREST).expect("a start value beyond");
        let (ta, tb) = (ts[k - 1], ts[k]);
        let (a, b) = (job.probe(ta), job.probe(tb));
        assert_eq!((a.place, b.place), (Place::Above, Place::Above));
        let rate = |p: &Probe| {
            let (_, rate, bend) = p.counted_on(Side::Above);
            (rate, bend)
        };
        let (zero, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            Roots::find_in_from(|x| rate(&job.probe(x)), (ta, rate(&a)), (tb, rate(&b)), 0.0).expect("converges")
        });
        let bisected = record.expect("recorded").counters.get(Counter::Projections);
        let at_zero = job.probe(zero);
        let accuracy = at_zero.rate_accuracy.expect("held along the rim");
        assert!(at_zero.held && accuracy > 1e-3, "{at_zero:?}");
        assert_eq!(points.len(), 1, "{points:?}");
        let (t, contact) = points[0];
        assert_eq!(contact, Contact::Tangential);
        assert!((t - zero).abs() < TOUCH_ZONE, "{t} against {zero}");
        assert!(job.probe(t).distance <= TOL, "{:?}", job.probe(t));
        assert!(
            cost[1] < bisected,
            "{cost:?} against {bisected} projections of the search alone"
        );
    }

    #[test]
    fn a_curve_coming_over_the_rim_of_the_range_towards_a_touch_inside_it_finds_the_touch() {
        // A quartic in the plane y = ½ over x from −1.05 to 0.95 against the flat patch over [0, 1]², with the height
        // z = 0.3·tol + (x − 0.05)²·((x + 0.1)² + 0.001): it touches the patch 0.3 tolerances above it at x = 0.05,
        // inside the range. The start values lie at the eighths of x from −1.05; at x = −0.05, past the rim u = 0, the
        // foot is held on the rim and the distance is that from the rim, falling as the curve comes nearer, while the
        // height still rises there (z′ > 0 on the small hump at x ≈ −0.03). At the next start value, x = 0.075, the
        // height rises: the rate of the distance turns between them, and the search finds the touch. With n · C′, the
        // rate of the height, as the rate at the held foot, both rates rise and the touch is lost.
        const FROM: f64 = -1.05;
        const TO: f64 = 0.95;
        const TOUCH: f64 = 0.05;
        const HELD: f64 = -0.05;
        let times = |p: &[f64], q: &[f64]| {
            let mut r = vec![0.0; p.len() + q.len() - 1];
            for (i, a) in p.iter().enumerate() {
                for (j, b) in q.iter().enumerate() {
                    r[i + j] += a * b;
                }
            }
            r
        };
        let near = times(&[-TOUCH, 1.0], &[-TOUCH, 1.0]);
        let hump = times(&[0.1, 1.0], &[0.1, 1.0]);
        let mut height = times(&near, &[hump[0] + 0.001, hump[1], hump[2]]);
        height[0] += 0.3 * TOL;
        let along = pm_numerics::Polynomial::new(&[0.0, 1.0, 0.0, 0.0, 0.0], FROM, TO);
        let up = pm_numerics::Polynomial::new(&height, FROM, TO);
        let points = along
            .coefficients()
            .iter()
            .zip(up.coefficients())
            .map(|(&x, &z)| Vec3::new(x, 0.5, z))
            .collect();
        let knots = pm_geometry::KnotVector::new(4, vec![0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 1.0], false)
            .expect("knots");
        let curve = Curve::Nurbs(Arc::new(
            pm_geometry::NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("a quartic"),
        ));
        let patch = flat_patch();
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let job = job(&curve, &patch, (0.0, 1.0), unit);
        let rim = (HELD - FROM) / (TO - FROM);
        let ts = distance_samples(&curve.spans(0.0, 1.0));
        assert!(ts.contains(&rim), "{ts:?}");
        let held = job.probe(rim);
        assert_eq!(held.foot.x, 0.0, "the foot at x = −0.05 is held on the rim u = 0");
        assert!(
            held.rate < 0.0 && held.normal.dot(curve.derivative(rim)) > 0.0,
            "{held:?}"
        );
        let (runs, pruned) = job.probed_runs();
        let x = job.general_over(&runs, pruned).expect("converges");
        let at = (TOUCH - FROM) / (TO - FROM);
        assert_eq!(x.points.len(), 1, "{x:?}");
        assert_eq!(x.points[0].contact, Contact::Tangential, "{x:?}");
        assert!((x.points[0].t - at).abs() < 1e-6, "{x:?}");
    }

    #[test]
    fn a_line_in_the_tangent_plane_beyond_the_rim_has_no_side_and_the_same_points_and_cost_however_it_is_rounded() {
        // A flat patch O + u·E1 + v·E2 over [0, 1]², tilted so that the component of an offset along its normal is
        // rounded, and a line in its plane beyond the rim u = 0: u from −0.3 to −0.1, v from −0.5 to 1.5, past the
        // corners and along the rim, with a nearest approach of about 0.14 to it. The feet are held on the rim and at
        // the corners, the offset along the normal is the rounding of zero, of either sign along the line and as the
        // line moves by units in the last place across the plane: the probes lie beside the range with no side. No
        // point, and the same root searches and projections at every shift, with no bisection onto a jump of a sign.
        use pm_geometry::{KnotVector, NurbsSurface};
        use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};
        let origin = Vec3::new(0.1, 0.2, 0.3);
        let (e1, e2) = (Vec3::new(0.6, 0.0, 0.8), Vec3::new(0.48, 0.6, -0.36));
        let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        let corner = |u: f64, v: f64| origin + e1 * u + e2 * v;
        let corners = vec![corner(0.0, 0.0), corner(0.0, 1.0), corner(1.0, 0.0), corner(1.0, 1.0)];
        let patch = Surface::Nurbs(Arc::new(
            NurbsSurface::new(Arc::clone(&knots), knots, corners, Vec::new()).expect("a patch"),
        ));
        let normal = e1.cross(e2).normalized().expect("not zero");
        let unit = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
        let (from, to) = (corner(-0.003, -0.5), corner(-0.001, 1.5));
        let mut first = None;
        for k in -ULP_SHIFTS..=ULP_SHIFTS {
            let shift = normal * (k as f64 * f64::EPSILON);
            let beside = line(from + shift, to - from);
            let length = (to - from).length();
            // A job of its own for the place, so that the job measured starts with no foot of a probe before.
            let place = job(&beside, &patch, (0.0, length), unit).probe(length / 2.0).place;
            assert_eq!(place, Place::Beside, "shift {k}");
            let job = job(&beside, &patch, (0.0, length), unit);
            let (x, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
                let (runs, pruned) = job.probed_runs();
                job.general_over(&runs, pruned).expect("converges")
            });
            assert!(x.points.is_empty() && x.sections.is_empty(), "shift {k}: {x:?}");
            let counters = record.expect("recorded").counters;
            let cost = [counters.get(Counter::RootSteps), counters.get(Counter::Projections)];
            match first {
                None => first = Some(cost),
                Some(c) => assert_eq!(cost, c, "shift {k}"),
            }
        }
    }

    #[test]
    fn a_gap_that_stays_away_from_the_surface_holds_no_point_within_the_tolerance() {
        // The special case against the general one: where the bound of the speed says that the curve stays away from
        // the surface between two start values, the distance sampled densely between them stays beyond the
        // tolerance, and no gap across a piercing is away.
        const GAPS: usize = 48;
        const SAMPLES: usize = 16;
        let blend = growing_blend();
        let uv = Box2::new(Vec2::new(0.0, -PI), Vec2::new(10.0, PI));
        // Along y through the centre of the ball at x = 5, (5, 2, 8), of radius 2: it pierces the tube twice.
        let across = line(Vec3::new(5.0, 0.0, 8.0), Vec3::Y);
        let (t0, t1) = (-10.0, 14.0);
        let piercings: Vec<f64> = intersect(&across, &blend, (t0, t1), uv)
            .points
            .iter()
            .map(|p| p.t)
            .collect();
        assert_eq!(piercings.len(), 2, "{piercings:?}");
        let job = job(&across, &blend, (t0, t1), uv);
        let mut away = 0;
        for k in 0..GAPS {
            let ta = t0 + (t1 - t0) * k as f64 / GAPS as f64;
            let tb = t0 + (t1 - t0) * (k + 1) as f64 / GAPS as f64;
            if !job.stays_away((ta, &job.probe(ta)), (tb, &job.probe(tb))) {
                continue;
            }
            away += 1;
            assert!(
                piercings.iter().all(|t| !(ta..=tb).contains(t)),
                "[{ta}, {tb}] holds a piercing"
            );
            for j in 0..=SAMPLES {
                let t = ta + (tb - ta) * j as f64 / SAMPLES as f64;
                let apart = surface_distance::project(&blend, across.eval(t), uv).1;
                assert!(apart > TOL, "{apart} at {t} in [{ta}, {tb}]");
            }
        }
        assert!(away > GAPS / 2, "{away} of {GAPS} gaps away");
    }

    #[test]
    fn a_gap_away_from_the_surface_is_not_halved_however_far_the_normal_turns() {
        // A line along x over [0, 8], one span, so nine start values a unit apart. A small sphere 0.6 beside the middle
        // of the gap [4, 5]: the normals at the feet of 4 and 5 turn by 2 · atan(0.5 / 0.6) ≈ 1.39, beyond the foot
        // turn, but the line keeps about 0.77 from it, beyond its speed times half the gap, so the gap stays whole. A
        // probe of a sphere is a closed form: the span keeps its start values though it stays away as a whole.
        let l = line(Vec3::ZERO, Vec3::X);
        let small = Surface::Sphere(Sphere::new(frame(Vec3::new(4.5, 0.6, 0.0), Vec3::Z), 0.01));
        // The gaps of the nine start values are kept whole.
        let spans = l.spans(0.0, 8.0);
        let halved = |surface: &Surface| {
            let j = job(&l, surface, (0.0, 8.0), region());
            let base: Vec<(f64, Probe)> = distance_samples(&spans).into_iter().map(|t| (t, j.probe(t))).collect();
            let (mut ts, mut probes) = (vec![base[0].0], vec![base[0].1]);
            j.halved_onto(&base[1..], true, &mut ts, &mut probes);
            (ts, probes)
        };
        let (ts, probes) = halved(&small);
        assert_eq!(ts.len(), distance_samples(&spans).len(), "{ts:?}");
        assert!(probes[4].normal.angle(probes[5].normal) > FOOT_TURN);
        // A sphere of radius 0.3 there comes within half the gap of the line, which is halved where the normal turns.
        let near = Surface::Sphere(Sphere::new(frame(Vec3::new(4.5, 0.6, 0.0), Vec3::Z), 0.3));
        let (ts, _) = halved(&near);
        assert!(ts.len() > distance_samples(&spans).len(), "{ts:?}");
        for surface in [&small, &near] {
            assert!(intersect(&l, surface, (0.0, 8.0), region()).points.is_empty());
        }
        let (ts, _) = job(&l, &small, (0.0, 8.0), region()).start_values(&spans);
        assert_eq!(ts.len(), distance_samples(&spans).len(), "{ts:?}");
    }

    #[test]
    fn a_span_away_from_a_blend_surface_is_probed_at_its_ends_only() {
        // A line beside the blend along x at height 10, 3 to 8 away from it over its spans: probed at the ends of each
        // span, and the same points (none) as with every start value; across the blend it pierces it as before.
        let blend = growing_blend();
        let uv = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(10.0, 3.0));
        let beside = line(Vec3::new(0.0, 8.0, 15.0), Vec3::X);
        let spans = beside.spans(0.0, 10.0);
        let (ts, _) = job(&beside, &blend, (0.0, 10.0), uv).start_values(&spans);
        assert_eq!(ts, spans, "the ends of the spans only");
        assert!(general(&beside, &blend, (0.0, 10.0), uv).points.is_empty());
        let across = line(Vec3::new(5.0, 6.0, 4.0), Vec3::new(0.0, -1.0, 1.0));
        let x = general(&across, &blend, (0.0, 20.0), uv);
        assert_eq!(x.points.len(), 1, "{x:?}");
    }

    #[test]
    fn a_curve_that_ends_on_a_surface_at_a_pole_meets_it_there_and_is_not_followed_beyond() {
        use pm_geometry::{KnotVector, NurbsSurface};

        // A bilinear patch with a pole at u = 0: its parameter line in the continuation beyond v = 0 starts at the pole
        // and has no point before it, and the plane y = 0 runs through the pole.
        let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![Vec3::ZERO, Vec3::ZERO, Vec3::X, Vec3::Y];
        let patch = NurbsSurface::new(linear.clone(), linear, points, Vec::new()).expect("regular");
        let line = Surface::Nurbs(Arc::new(patch))
            .parameter_line(ParameterAxis::U, -0.5)
            .expect("no pole");
        let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Y)));
        let x = intersect(&line, &plane, (0.0, 1.0), region());
        assert_eq!(x.points.len(), 1, "{x:?}");
        assert!(x.points[0].t.abs() < TOL, "{x:?}");
        assert_eq!(x.points[0].contact, Contact::Transversal);
    }

    /// The special case against the general one: the cross section of a blend surface as a circle (its parameter line
    /// in v) meets a plane and a torus in closed form at the points where the curve of the surface along the same line
    /// meets them on the general way.
    #[test]
    fn the_cross_section_of_a_blend_as_a_circle_meets_as_the_curve_on_the_surface() {
        let blend = growing_blend();
        let u = 5.0;
        let circle = blend.parameter_line(ParameterAxis::V, u).expect("a cross section");
        assert!(matches!(circle, Curve::Circle(_)), "{circle}");
        let line = PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0)));
        let on_surface = Curve::Surface(Arc::new(pm_geometry::SurfaceCurve::new(blend.clone(), line)));
        // The cross section at u = 5 is the great circle of radius 2 of the ball about (5, 2, 8) in the plane x = 5
        // across the edge: the plane z = 9 cuts it twice. The circle of the tube of the torus about the axis x through
        // (5, 3.5, 8) with the radii 1.5 and 0.5 lies in the same plane and crosses the cross section twice, so the
        // cross section passes through the tube there, in and out: four points.
        let plane = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 9.0), Vec3::Z)));
        let torus = Surface::Torus(Torus::new(frame(Vec3::new(5.0, 3.5, 8.0), Vec3::X), 1.5, 0.5));
        let tube = Box2::new(Vec2::new(0.0, -PI), Vec2::new(TAU, PI));
        for (surface, uv, count) in [(&plane, region(), 2), (&torus, tube, 4)] {
            let closed = intersect(&circle, surface, (-PI, PI), uv);
            let general = intersect(&on_surface, surface, (-PI, PI), uv);
            assert_eq!(closed.points.len(), count, "{closed:?}");
            assert_eq!(general.points.len(), count, "{general:?}");
            for (p, q) in closed.points.iter().zip(&general.points) {
                assert!(p.position.dist(q.position) <= 2.0 * TOL, "{p:?} against {q:?}");
                assert!((p.t - q.t).abs() <= 2.0 * TOL, "{p:?} against {q:?}");
                assert_eq!(p.contact, q.contact);
            }
        }
    }

    /// The closed form of the monotone pieces alone ([`Job::monotone`]), the general closed form of a line or a conic
    /// against a surface with a signed distance.
    fn monotone(c: &Curve, s: &Surface, range: (f64, f64), uv: Box2) -> CurveSurfaceIntersection {
        job(c, s, range, uv)
            .monotone()
            .expect("a line or a conic against a surface with a signed distance")
            .expect("converges")
    }

    /// Two results give the same points with the same contact (crossings within the tolerance, touches within their
    /// zone) and sections over the same ranges.
    fn same_points(x: &CurveSurfaceIntersection, y: &CurveSurfaceIntersection) {
        assert_eq!(x.points.len(), y.points.len(), "{x:?} against {y:?}");
        for (p, q) in x.points.iter().zip(&y.points) {
            let apart = match p.contact {
                Contact::Transversal => 2.0 * TOL,
                Contact::Tangential => TOUCH_ZONE,
            };
            assert!(
                p.position.dist(q.position) <= apart && p.contact == q.contact,
                "{p:?} against {q:?}"
            );
        }
        assert_eq!(x.sections.len(), y.sections.len(), "{x:?} against {y:?}");
        for (a, b) in x.sections.iter().zip(&y.sections) {
            assert_eq!((a.t0, a.t1), (b.t0, b.t1));
        }
    }

    /// The closed form of the monotone pieces gives what the special closed forms give where they apply: a line
    /// across, along or beside a cylinder; a circle in a plane across a cylinder and about its axis; a line in a plane
    /// through the axis of a torus; a circle about the axis of a sphere; a line and circles against a plane.
    #[test]
    fn the_monotone_pieces_give_what_the_special_closed_forms_give() {
        let torus = Surface::Torus(ring());
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::new(1.0, 0.5, -1.0), Vec3::Z), 3.0));
        let tilted = Vec3::new(0.3, 0.2, 1.0);
        let cases = [
            (
                line(Vec3::new(-5.0, 1.0, 0.5), Vec3::new(1.0, 0.0, 0.2)),
                cylinder(),
                (0.0, 10.0),
                around(),
            ),
            (
                line(Vec3::new(-5.0, 2.0 - 0.5 * TOL, 0.5), Vec3::X),
                cylinder(),
                (0.0, 10.0),
                around(),
            ),
            (
                line(Vec3::new(-5.0, 2.0 + 3.0 * TOL, 0.5), Vec3::X),
                cylinder(),
                (0.0, 10.0),
                around(),
            ),
            (
                line(Vec3::new(0.0, -2.0, -1.0), Vec3::Z),
                cylinder(),
                (0.0, 3.0),
                around(),
            ),
            (
                circle(Vec3::new(2.0, 0.0, 1.0), Vec3::Z, 1.0),
                cylinder(),
                (0.0, TAU),
                around(),
            ),
            (
                circle(Vec3::new(0.0, 0.0, 1.5), Vec3::Z, 2.0),
                cylinder(),
                (0.0, TAU),
                around(),
            ),
            (
                line(Vec3::new(-10.0, 2.0, 3.5), Vec3::X),
                torus.clone(),
                (0.0, 20.0),
                turn_around(),
            ),
            (
                circle(Vec3::new(1.0, 2.0, 4.0), Vec3::Z, 5.0 + sqrt(3.0)),
                torus,
                (0.0, TAU),
                turn_around(),
            ),
            (
                circle(Vec3::new(1.0, 0.5, 0.5), Vec3::Z, sqrt(9.0 - 2.25)),
                sphere,
                (0.0, TAU),
                turn_around(),
            ),
            (
                line(Vec3::new(-5.0, 0.0, -1.0), Vec3::new(1.0, 0.0, 0.3)),
                ground(),
                (0.0, 10.0),
                region(),
            ),
            (
                circle(Vec3::new(0.0, 0.0, 0.5), tilted, 2.0),
                ground(),
                (0.0, TAU),
                region(),
            ),
            (
                circle(Vec3::new(0.0, 0.0, 2.0 + 0.5 * TOL), Vec3::X, 2.0),
                ground(),
                (0.0, TAU),
                region(),
            ),
        ];
        for (c, s, range, uv) in cases {
            let special = job(&c, &s, range, uv)
                .closed_form()
                .expect("a special closed form")
                .expect("converges");
            same_points(&special, &monotone(&c, &s, range, uv));
        }
    }

    #[test]
    fn a_circle_tilted_against_a_cylinder_pierces_or_touches_it_as_the_general_way_finds_it() {
        let tilted = circle(Vec3::new(2.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 1.0), 1.0);
        assert_eq!(agree(&tilted, &cylinder(), (0.0, TAU), around()).points.len(), 2);
        // A circle upright beside the cylinder (from outside) and in it (from inside), its nearest point `gap` from
        // the wall: a touch within the tolerance, a cut deeper than it two piercings, nothing beyond it. Over a range
        // whose ends lie far from the wall, which the general way, bounded by the range, does not join across.
        for (gap, expected) in [(0.5 * TOL, 1), (-0.5 * TOL, 1), (-3.0 * TOL, 2), (3.0 * TOL, 0)] {
            for (centre, range) in [
                (Vec3::new(3.0 + gap, 0.0, 0.5), (0.0, TAU)),
                (Vec3::new(1.0 - gap, 0.0, 0.5), (-PI, PI)),
            ] {
                let upright = circle(centre, Vec3::Y, 1.0);
                let x = agree(&upright, &cylinder(), range, around());
                assert_eq!(x.points.len(), expected, "gap {gap} at {centre:?}: {x:?}");
                let touch = if expected == 1 {
                    Contact::Tangential
                } else {
                    Contact::Transversal
                };
                assert!(x.points.iter().all(|p| p.contact == touch), "{x:?}");
            }
        }
        // An ellipse tilted against the axis.
        let ellipse = Curve::Ellipse(Ellipse::new(
            frame(Vec3::new(1.0, 0.5, 0.0), Vec3::new(0.2, 1.0, 0.4)),
            2.5,
            1.0,
        ));
        agree(&ellipse, &cylinder(), (0.0, TAU), around());
    }

    #[test]
    fn an_ellipse_in_a_plane_square_to_a_cylinder_crosses_it_also_just_after_the_ellipse_turned_away() {
        // The section of a cylinder of r = 10.795 by an oblique plane, and a cylinder of r = 10.668 square to that plane
        // that nearly runs along it: between two start values of the general way of two curves the distance has a
        // maximum and then the zero at t = 3.285.
        let (axis, along) = (
            Vec3::new(-0.0476, -0.939692, 0.338691).normalized().expect("not zero"),
            Vec3::new(0.998719, -0.05059, 0.0),
        );
        let centre = Vec3::new(-58.131554, 10.795, 121.964055);
        let major = Vec3::new(0.017134, 0.338257, 0.940897);
        let ellipse = Curve::Ellipse(Ellipse::new(
            Frame::new(centre, -axis, major).expect("not parallel"),
            31.87265,
            10.795,
        ));
        let hole = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::new(-59.19555, -20.20434, 110.726995), axis, along).expect("not parallel"),
            10.668,
        ));
        let range = (3.090981, 4.881115);
        let x = agree(
            &ellipse,
            &hole,
            range,
            Box2::new(Vec2::new(-TAU, -50.0), Vec2::new(TAU, 50.0)),
        );
        let places: Vec<f64> = x.points.iter().map(|p| p.t).collect();
        assert_eq!(places.len(), 2, "{x:?}");
        assert!(
            (places[0] - 3.285).abs() < 0.005 && (places[1] - 4.1625).abs() < 0.005,
            "{places:?}"
        );
        assert!(x.points.iter().all(|p| p.contact == Contact::Transversal), "{x:?}");
    }

    #[test]
    fn a_line_skew_to_a_torus_pierces_it_up_to_four_times_or_touches_it_on_top_as_the_general_way_finds_it() {
        let torus = Surface::Torus(ring());
        let skew = line(Vec3::new(-10.0, 2.5, 3.7), Vec3::new(1.0, 0.1, 0.05));
        assert_eq!(agree(&skew, &torus, (0.0, 25.0), turn_around()).points.len(), 4);
        // Along x over the top of the tube (z = 5 at ρ = 5), 0.3 beside the axis: the line passes the top circle twice
        // at the height `gap` above it.
        for (gap, expected, contact) in [
            (0.5 * TOL, 2, Contact::Tangential),
            (-0.5 * TOL, 2, Contact::Tangential),
            (-3.0 * TOL, 4, Contact::Transversal),
            (3.0 * TOL, 0, Contact::Transversal),
        ] {
            let over = line(Vec3::new(-10.0, 2.3, 5.0 + gap), Vec3::X);
            let x = agree(&over, &torus, (0.0, 22.0), turn_around());
            assert_eq!(x.points.len(), expected, "gap {gap}: {x:?}");
            assert!(x.points.iter().all(|p| p.contact == contact), "{x:?}");
        }
    }

    #[test]
    fn a_circle_against_a_torus_in_general_position_as_the_general_way_finds_it() {
        let torus = Surface::Torus(ring());
        let circles = [
            circle(Vec3::new(4.0, 3.0, 3.5), Vec3::new(0.3, 1.0, 0.2), 2.5),
            circle(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 0.2, 0.1), 6.0),
            circle(Vec3::new(-2.0, 5.0, 2.0), Vec3::new(0.5, -0.5, 1.0), 4.0),
        ];
        for c in &circles {
            agree(c, &torus, (0.0, TAU), turn_around());
        }
        // A circle through the centre of the torus, on its axis, where the signed distance is not smooth: in a plane
        // through the centre whose normal is perpendicular to the offset of the circle's centre.
        let centre = Vec3::new(4.0, 0.0, 1.0);
        let normal = Vec3::new(-1.0, 0.3, 4.0);
        let around_origin = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.0));
        let through = circle(centre, normal, centre.length());
        agree(&through, &around_origin, (0.0, TAU), turn_around());
        // An ellipse.
        let ellipse = Curve::Ellipse(Ellipse::new(
            frame(Vec3::new(2.0, 2.0, 3.5), Vec3::new(0.1, 0.4, 1.0)),
            6.0,
            3.0,
        ));
        agree(&ellipse, &torus, (0.0, TAU), turn_around());
    }

    #[test]
    fn a_villarceau_circle_lies_on_its_torus() {
        // The circles of radius R about (0, ±r, 0) in the plane through the y-axis tilted by asin(r / R).
        let (major, minor) = (3.0, 1.0);
        let torus = Surface::Torus(Torus::new(frame(Vec3::ZERO, Vec3::Z), major, minor));
        let (sin, cos) = (minor / major, sqrt(1.0 - minor * minor / (major * major)));
        let tilt = Vec3::new(cos, 0.0, sin);
        let villarceau = Curve::Circle(Circle::new(
            Frame::from_axes(Vec3::new(0.0, minor, 0.0), tilt, Vec3::Y, tilt.cross(Vec3::Y)),
            major,
        ));
        let implicit = torus.implicit().expect("a ring torus");
        for k in 0..8 {
            let p = villarceau.eval(TAU * k as f64 / 8.0);
            assert!(
                implicit.signed_distance(p).0.abs() < 1e-12,
                "the circle lies on the torus"
            );
        }
        let section = sections_agree(&villarceau, &torus, (0.0, TAU), turn_around());
        fitted_on_both(&villarceau, &torus, &section);
    }

    #[test]
    fn a_line_pierces_touches_or_misses_a_sphere_as_the_general_way_finds_it() {
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::new(1.0, 0.5, -1.0), Vec3::Z), 3.0));
        let range = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
        // Along x, skew to the axis, at the distance 3 + `gap` from the centre.
        let (sin, cos) = pm_numerics::sin_cos(0.6);
        for (gap, expected, contact) in [
            (-1.0, 2, Contact::Transversal),
            (-3.0 * TOL, 2, Contact::Transversal),
            (0.5 * TOL, 1, Contact::Tangential),
            (-0.5 * TOL, 1, Contact::Tangential),
            (3.0 * TOL, 0, Contact::Transversal),
        ] {
            let at = Vec3::new(-10.0, 0.5 + (3.0 + gap) * cos, -1.0 + (3.0 + gap) * sin);
            let x = agree(&line(at, Vec3::X), &sphere, (0.0, 22.0), range);
            assert_eq!(x.points.len(), expected, "gap {gap}: {x:?}");
            assert!(x.points.iter().all(|p| p.contact == contact), "{x:?}");
        }
    }

    #[test]
    fn a_circle_off_the_axis_of_a_sphere_pierces_it_or_lies_on_it() {
        let centre = Vec3::new(1.0, 0.5, -1.0);
        let sphere = Surface::Sphere(Sphere::new(frame(centre, Vec3::Z), 3.0));
        let range = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
        let oblique = circle(Vec3::new(1.0, 0.5, 1.0), Vec3::new(1.0, 2.0, 0.5), 2.5);
        assert_eq!(agree(&oblique, &sphere, (0.0, TAU), range).points.len(), 2);
        let ellipse = Curve::Ellipse(Ellipse::new(
            frame(Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.4, 1.0, 0.3)),
            4.0,
            1.5,
        ));
        agree(&ellipse, &sphere, (0.0, TAU), range);
        // The section of the sphere by a tilted plane 1.2 from its centre.
        let n = Vec3::new(0.3, 0.2, 1.0).normalized().expect("not zero");
        let on = circle(centre + n * 1.2, n, sqrt(9.0 - 1.44));
        let section = sections_agree(&on, &sphere, (0.0, TAU), range);
        fitted_on_both(&on, &sphere, &section);
    }

    #[test]
    fn a_line_and_a_circle_against_a_cone_in_general_position_as_the_general_way_finds_it() {
        let cone = Surface::Cone(Cone::new(frame(Vec3::ZERO, Vec3::Z), 1.0, 0.4));
        let Surface::Cone(k) = &cone else {
            unreachable!("a cone")
        };
        let range = Box2::new(Vec2::new(0.0, k.apex_v()), Vec2::new(TAU, 20.0));
        let skew = line(Vec3::new(-6.0, 0.7, 0.2), Vec3::new(1.0, 0.1, 0.4));
        assert_eq!(agree(&skew, &cone, (0.0, 14.0), range).points.len(), 2);
        let tilted = circle(Vec3::new(1.5, 0.0, 1.0), Vec3::new(1.0, 0.3, 0.5), 1.2);
        assert_eq!(agree(&tilted, &cone, (0.0, TAU), range).points.len(), 2);
        let upright = circle(Vec3::new(0.0, 0.5, 2.0), Vec3::new(0.0, 1.0, 0.1), 3.0);
        agree(&upright, &cone, (0.0, TAU), range);
    }

    /// The data of the parabola (2 + `bend` · t², t, 0) over [lo, hi], which touches the cylinder of radius 2 about z
    /// at t = 0, from outside for a bend above −1/4 and from inside below it: a fit that ends where its data end.
    fn parabola(bend: f64, (lo, hi): (f64, f64)) -> Curve {
        let (fit, _) = pm_geometry::NurbsCurve::fit(
            vec![lo, hi],
            |t| Ok(Vec3::new(2.0 + bend * t * t, t, 0.0)),
            |_, fitted: Vec3, exact: Vec3| fitted.dist(exact),
        )
        .expect("a parabola is fitted");
        Curve::Nurbs(Arc::new(fit.bounded([DomainLimit::EndOfData; 2])))
    }

    /// What continues the data of a parabola that end at t = 0 beyond that end: the parabola of the bend `bend`
    /// there, as data that end where each piece was asked to.
    #[derive(Debug)]
    struct Bent {
        bend: f64,
    }

    impl Continuation for Bent {
        fn beyond(
            &self,
            from: Option<&CurveContinuation>,
            end: usize,
            target: f64,
        ) -> Result<CurveContinuation, DomainLimit> {
            assert_eq!(end, 1, "the data end at their end");
            let start = from.map_or(0.0, |piece| data_range(&piece.curve).1);
            // A contact follows the curve in space; its curves on surfaces are not asked for.
            let unused = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
            Ok(CurveContinuation {
                curve: parabola(self.bend, (start, target)),
                pcurves: [unused.clone(), unused],
            })
        }

        fn extended(&self, _: &CurveContinuation, _: usize, _: f64) -> Result<CurveContinuation, DomainLimit> {
            unreachable!("a contact asks for the pieces beyond the data")
        }
    }

    #[test]
    fn the_contact_at_the_end_of_the_data_of_a_curve_follows_what_continues_it() {
        // The data of a parabola come up to the cylinder from outside and end where they touch it. Alone the curve
        // ends there, and the point counts as piercing. Continued as the same parabola it leaves the cylinder to the
        // outside again and touches it; continued with a bend into the cylinder it goes on inside and pierces it.
        let (curve, surface) = (parabola(1.0, (-1.0, 0.0)), cylinder());
        let contact = |beyond: Beyond<'_>| {
            let job = Job {
                beyond,
                ..Job::new(&curve, &surface, -1.0, 0.0, region(), TOL)
            };
            job.contact(0.0, job.probe(0.0).foot)
        };
        let continued = |bend: f64| -> Arc<dyn Continuation> { Arc::new(Bent { bend }) };
        assert_eq!(contact(&nothing_beyond), Contact::Transversal);
        let outside = continued(1.0);
        assert_eq!(contact(&|| Some(outside.clone())), Contact::Tangential);
        let inside = continued(-1.0);
        assert_eq!(contact(&|| Some(inside.clone())), Contact::Transversal);
    }

    /// The loft of the segments of length 2 along x at z = 0 and z = 2, its start guided along the data of a vertical
    /// line that end with the loft, its end kept: v is z, and there is no surface beyond z = 0 and z = 2.
    fn loft_guided_by_data() -> Surface {
        let points: [Vec3; 6] = std::array::from_fn(|k| Vec3::Z * (2.0 * k as f64 / 5.0));
        let data = pm_geometry::NurbsCurve::from_c2_quintics(&[0.0, 2.0], &[points], None)
            .expect("regular")
            .bounded([DomainLimit::EndOfData; 2]);
        let section = |z: f64| {
            LoftSection::new(
                line(Vec3::Z * z, Vec3::X),
                SectionMap::Affine {
                    t_start: 0.0,
                    t_end: 2.0,
                },
            )
        };
        let guide = LoftGuide {
            chain: CurveChain::single(Curve::Nurbs(Arc::new(data)), 0.0, 2.0),
            parameters: vec![0.0, 2.0],
            alone: None,
        };
        let kept = LoftAnchor::Kept([0.0, 2.0].map(|z| Vec3::new(2.0, 0.0, z)).to_vec());
        Surface::GuidedLoft(Arc::new(GuidedLoftSurface::new(
            LoftSurface::new(vec![section(0.0), section(2.0)], LoftBlend::new(&[0.0, 2.0])),
            LoftGuidance::Span {
                anchors: vec![LoftAnchor::Guide(guide), kept],
                normals: vec![Vec3::Z; 2],
                between: [0, 1],
                fractions: [0.0, 1.0],
                map: StretchMap::Affine,
            },
        )))
    }

    #[test]
    fn a_curve_on_a_loft_along_data_is_followed_to_their_end_and_not_beyond() {
        // The line u = 1/2 of the loft, over the whole of its data, against the planes of its two ends: the hit lies
        // at the end of the curve, and its contact is asked of the side the curve has.
        let rising = PCurve::Line2(Line2::new(Vec2::new(0.5, 0.0), Vec2::Y));
        let curve = Curve::Surface(Arc::new(SurfaceCurve::new(loft_guided_by_data(), rising)));
        for z in [0.0, 2.0] {
            let plane = Surface::Plane(Plane::new(frame(Vec3::Z * z, Vec3::Z)));
            let hits = intersect(&curve, &plane, (0.0, 2.0), region());
            assert_eq!(hits.points.len(), 1, "at z = {z}");
            assert!((hits.points[0].t - z).abs() < TOL);
            assert_eq!(hits.points[0].contact, Contact::Transversal);
        }
    }
}
