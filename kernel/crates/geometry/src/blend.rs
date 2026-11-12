//! The surface of a blend between two supports: the cross section of a rolling ball or the chord of a chamfer along an
//! edge, folded to an analytic type where the edge and both supports keep the same shape under a motion along the edge,
//! otherwise the procedural [`BlendSurface`], with its contact curves and cross curves.
//!
//! Deviation: the cross sections `Conic` and `Curvature` and the smooth course join with the blends that need them, and
//! a chamfer with offsets that vary fails with [`BlendSurfaceError::Unsupported`].

use std::cmp::Ordering;
use std::f64::consts::{PI, TAU};
use std::hash::Hasher;
use std::sync::Arc;

use pm_numerics::{
    ANGULAR_RESOLUTION, BitHash, Box2, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Newton, Range, SolveError,
    Transform, Vec2, Vec3, atan2, clamp_exact, classify, compare_exact, compare_with_tolerance, cos, floored_tolerance,
    larger_exact, largest_exact, sin, smaller_exact, smallest_exact,
};
use pm_trace::{Module, Trace, TraceValue};

use crate::blend_surface::{BlendStart, BlendSurface, BlendSurfaceError, CHORD_PLACE_REACH};
use crate::blend_trace::{DRAWN_CHORDS, DRAWN_STATIONS, arc_line, curve_line, line, points, stations};
use crate::circle::Circle;
use crate::circle2::Circle2;
use crate::cone::Cone;
use crate::curve::{Continuation, Curve};
use crate::curve_support::CurveSupport;
use crate::cylinder::Cylinder;
use crate::derivatives::CurveDerivatives;
use crate::domain::DomainLimit;
use crate::eval::{CurveEval, PCurveEval, SurfaceEval};
use crate::frame::{Frame, Frame2};
use crate::line::Line;
use crate::line2::Line2;
use crate::pcurve::PCurve;
use crate::periodic::unroll;
use crate::plane::Plane;
use crate::sphere::Sphere;
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;
use crate::torus::Torus;
use crate::wave::{Wave, WaveZeros};
use pm_numerics::CORRECTOR_TARGET;

/// How near the axis of a folded blend the centre of its ball or a contact point lies on it: half the linear
/// resolution. On the axis the torus is taken for a sphere and its circle of contact for a pole, one object for what
/// is a circle of up to this radius: the blends next to it end on that circle, and the sphere and the pole have to
/// hold all of it within the linear resolution, the tolerance of a vertex there. So it is its diameter, not its radius,
/// that meets the resolution. Rejected: the linear resolution itself, which left the contact curves of the neighbours
/// up to twice their tolerance from the pole and the surface a full resolution from them: rounding an arc of radius 10
/// with 9.99999 gave a body the check rejected. A wider circle stays a curve, whose edges the check measures.
const ON_AXIS: f64 = LINEAR_RESOLUTION / 2.0;

/// How far the range of a chord reaches beyond each contact point, in widths of the band ([`Blended::section_range`]):
/// one width, twice the half width that a cut of the band asks for around it, so that a region of a cut always lies in
/// the range. A chord is a straight line, and nothing but such a region asks for it beyond the band. Depends on nothing
/// else.
const CHORD_RANGE_MARGIN: f64 = 1.0;

/// The narrowest band of a chord that is built: the minimum size of a feature at the linear resolution, the tolerance
/// of an exact curve. Its contact curves lie closer than that and are not two edges of a face; below it the blend fails
/// with [`BlendSurfaceError::TooNarrow`]. Rejected: the parameter resolution ([`pm_numerics::is_sliver`]), which judges
/// a range of a parameter and passes bands thinner than any edge can resolve by six orders of magnitude.
pub(crate) const MIN_CHORD_WIDTH: f64 = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;

/// A support point of a course: a value at a fraction of the arc length of the edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// The fraction of the arc length, from 0 to 1.
    pub at: f64,
    /// The value there.
    pub value: f64,
}

/// The course of a parameter of a cross section along its edge, over the fraction of the arc length from 0 to 1 and
/// continued beyond it.
///
/// Invariant: the samples of `Linear` ascend strictly in `at`, at least two; `Part` has f0 < f1. Established by
/// [`Law::linear`] and [`Law::restricted`].
///
/// Deviation: the smooth course (a C² cubic spline through the samples) is missing; it joins with a feature that
/// offers it. The piecewise linear course has a kink in its derivative at every inner sample, so its blend surface is
/// only G1 across the cross sections there, which the documentation accepts for this course.
#[derive(Clone, Debug, PartialEq)]
pub enum Law {
    /// The same value everywhere.
    Constant(f64),
    /// Piecewise linear between the samples, the first and the last piece continued as lines.
    Linear(Vec<Sample>),
    /// The fraction [f0, f1] of a course over a chain, with the fraction counted anew from 0 to 1 (see
    /// [`Law::restricted`]).
    Part(Arc<Law>, f64, f64),
}

impl Law {
    /// The piecewise linear course through `samples`.
    ///
    /// # Preconditions
    /// At least two samples, strictly ascending in `at`.
    pub fn linear(samples: Vec<Sample>) -> Law {
        assert!(
            samples.len() >= 2
                && samples.windows(2).all(|w| compare_exact(
                    w[0].at,
                    w[1].at,
                    "fractions of the samples as given, whose strict order is the precondition, checked as given"
                ) == Ordering::Less),
            "a linear course has at least two samples ascending strictly, got {samples:?}"
        );
        Law::Linear(samples)
    }

    /// The value at `fraction` of the arc length of the edge, continued beyond [0, 1].
    pub fn at(&self, fraction: f64) -> f64 {
        match self {
            Law::Constant(value) => *value,
            Law::Linear(samples) => {
                let (a, b) = Law::piece(samples, fraction);
                a.value + (b.value - a.value) * (fraction - a.at) / (b.at - a.at)
            }
            Law::Part(whole, f0, f1) => whole.at(f0 + fraction * (f1 - f0)),
        }
    }

    /// The derivative of the value by the fraction at `fraction`; on a sample of a linear course that of the piece
    /// after it.
    ///
    /// Addition: the rate at which the radius changes, which tilts the cross section of a blend.
    pub fn derivative(&self, fraction: f64) -> f64 {
        match self {
            Law::Constant(_) => 0.0,
            Law::Linear(samples) => {
                let (a, b) = Law::piece(samples, fraction);
                (b.value - a.value) / (b.at - a.at)
            }
            Law::Part(whole, f0, f1) => whole.derivative(f0 + fraction * (f1 - f0)) * (f1 - f0),
        }
    }

    /// Whether the course has the same value everywhere.
    ///
    /// Addition: a constant course lets a blend fold and skips the arc length of its edge.
    pub fn is_constant(&self) -> bool {
        match self {
            Law::Constant(_) => true,
            Law::Linear(samples) => samples.windows(2).all(|w| {
                compare_exact(
                    w[0].value,
                    w[1].value,
                    "values of the samples as given by the definition, which a constant course repeats exactly",
                ) == Ordering::Equal
            }),
            Law::Part(whole, ..) => whole.is_constant(),
        }
    }

    /// The two samples of the piece of a linear course that holds `fraction`, the first or the last piece beyond them.
    fn piece(samples: &[Sample], fraction: f64) -> (Sample, Sample) {
        let i = samples[1..samples.len() - 1].partition_point(|s| {
            compare_exact(
                s.at,
                fraction,
                "a fraction against the samples, the knots of the course: on a sample the piece after it, where both \
                 pieces have the same value",
            ) != Ordering::Greater
        });
        (samples[i], samples[i + 1])
    }

    /// A lower bound of the course over [0, 1], never above its true minimum: the value of a constant course, the
    /// smallest sample of a linear one (its values on [0, 1] lie between the samples, and beyond the first or last
    /// sample at most to the value at 0 or 1), the bound of the whole over the fraction of a part.
    pub fn min(&self) -> f64 {
        match self {
            Law::Constant(value) => *value,
            Law::Linear(samples) => smallest_exact(
                samples.iter().map(|s| s.value).chain([self.at(0.0), self.at(1.0)]),
                f64::INFINITY,
                "values of the course, of which the smallest bounds it; a tie changes nothing",
            ),
            Law::Part(whole, ..) => whole.min(),
        }
    }

    /// The largest value of the course over [0, 1], the counterpart of [`Law::min`].
    ///
    /// Addition: the size of a cross section that bounds the width of its strip.
    pub fn max(&self) -> f64 {
        match self {
            Law::Constant(value) => *value,
            Law::Linear(samples) => largest_exact(
                samples.iter().map(|s| s.value).chain([self.at(0.0), self.at(1.0)]),
                f64::NEG_INFINITY,
                "values of the course, of which the largest bounds it; a tie changes nothing",
            ),
            Law::Part(whole, ..) => whole.max(),
        }
    }

    /// The same course on the fraction [f0, f1] of a chain, with the fraction counted anew from 0 to 1: a constant
    /// course stays itself, every other becomes a part that refers to the whole, so that it stays exactly the same.
    ///
    /// # Preconditions
    /// f0 < f1.
    pub fn restricted(&self, f0: f64, f1: f64) -> Law {
        assert!(
            compare_exact(f0, f1, "the ends of a part as given, whose order is the precondition") == Ordering::Less,
            "a part of a course has f0 < f1, got {f0} and {f1}"
        );
        match self {
            Law::Constant(value) => Law::Constant(*value),
            Law::Part(whole, g0, g1) => Law::Part(whole.clone(), g0 + f0 * (g1 - g0), g0 + f1 * (g1 - g0)),
            Law::Linear(_) => Law::Part(Arc::new(self.clone()), f0, f1),
        }
    }
}

impl BitHash for Law {
    /// The number of the variant in the order of declaration, then its values.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        match self {
            Law::Constant(value) => {
                0u32.bit_hash(state);
                value.bit_hash(state);
            }
            Law::Linear(samples) => {
                1u32.bit_hash(state);
                (samples.len() as u64).bit_hash(state);
                for s in samples {
                    s.at.bit_hash(state);
                    s.value.bit_hash(state);
                }
            }
            Law::Part(whole, f0, f1) => {
                2u32.bit_hash(state);
                whole.bit_hash(state);
                f0.bit_hash(state);
                f1.bit_hash(state);
            }
        }
    }
}

/// The cross section of a blend: its kind and the courses of its parameters along the edge.
///
/// Deviation: the conic and the curvature-continuous cross section join with their features.
#[derive(Clone, Debug, PartialEq)]
pub enum BlendSection {
    /// Rolling ball: an arc of a circle of the radius, tangent to both supports.
    Circular(Law),
    /// Chamfer: a straight chord across the edge. Its centre C lies at the distance `left` from the left support and
    /// `right` from the right one, each on the side of its normal the support names; the contact points are the feet of
    /// C on the supports, and the cross section is the line through both, crossing its supports at an angle.
    ///
    /// Decision: `left` and `right` are offsets of the supports, not lengths along them. With `left` = `right` = w the
    /// contact curves are those of the ball of radius w, which on two planes with normals at the angle a lie w ·
    /// tan(a/2) from the edge. This is what parts from other systems show: of 100 edges that tell the readings apart,
    /// all follow the offset. Rejected: a length along the surface and a length perpendicular to the edge in the plane
    /// of the cross section (the same on a plane), both refuted by those edges.
    ///
    /// Decision: an offset may be below 0, a centre beyond its support, so that every chord between two contact points
    /// has a section. A narrow wedge with one long and one short length has it, and parts from other systems show such
    /// chords at their lengths (6 of 6 parts with such an edge that build through). The contacts are still the feet of C and the system of
    /// the section is the same. Rejected: a section of the contacts themselves, which would take a second system for the
    /// same chord and for no other gain.
    ///
    /// Invariant: both courses are positive along the edge, or one is below 0 and both feet lie on their supports. The
    /// caller establishes it (two positive lengths along the supports always give that; a feature checks its measures,
    /// the operation the minimum size). Only the fold knows a centre beyond a support: between supports without a
    /// symmetry the procedural surface finds no first cross section and the blend reports that.
    Chamfer(Law, Law),
}

impl BlendSection {
    /// The fraction [f0, f1] of the chain as a cross section of its own: the same kind, every course restricted to the
    /// fraction.
    pub fn restricted(&self, f0: f64, f1: f64) -> Arc<BlendSection> {
        match self {
            BlendSection::Circular(radius) => Arc::new(BlendSection::Circular(radius.restricted(f0, f1))),
            BlendSection::Chamfer(left, right) => {
                Arc::new(BlendSection::Chamfer(left.restricted(f0, f1), right.restricted(f0, f1)))
            }
        }
    }

    /// A lower bound of the size of the cross section along the edge: the smallest radius, the smallest offset of both
    /// courses of a chamfer whose centre lies inside the wedge, and the largest offset where it lies beyond a support: the
    /// other then says nothing about the chord, which it can leave wide at an offset of nearly 0.
    ///
    /// Addition: what the operation compares with the minimum size, one question instead of a match on every kind.
    pub fn min_size(&self) -> f64 {
        match self {
            BlendSection::Circular(radius) => radius.min(),
            BlendSection::Chamfer(left, right) => {
                let (smaller, larger) = (
                    smaller_exact(
                        left.min(),
                        right.min(),
                        "bounds of two courses, of which the smaller bounds both; a tie changes nothing",
                    ),
                    larger_exact(
                        left.min(),
                        right.min(),
                        "bounds of two courses, of which the larger bounds the chord beyond a support; a tie changes \
                         nothing",
                    ),
                );
                match classify(smaller, LINEAR_RESOLUTION) {
                    Comparison::Greater => smaller,
                    Comparison::Less | Comparison::Within => larger,
                }
            }
        }
    }

    /// The radius where it is the same along the whole edge: of a constant course; empty for a chamfer, whose two
    /// offsets are no radius ([`BlendSection::constant_offsets`]).
    ///
    /// Addition: what decides whether two rounds meeting at a vertex fit each other.
    pub fn constant_size(&self) -> Option<f64> {
        match self {
            BlendSection::Circular(radius) => radius.is_constant().then(|| radius.at(0.0)),
            BlendSection::Chamfer(..) => None,
        }
    }

    /// The distances of the centre of the cross section from the left and the right support, where they are the same
    /// along the whole edge: twice the radius of a constant course, the two offsets of a chamfer whose courses are both
    /// constant.
    ///
    /// Addition: what decides whether a blend folds, and where its centre lies.
    ///
    /// # Returns
    /// The distances [left, right]; empty where a course varies.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// let chamfer = BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0));
    /// assert_eq!(chamfer.constant_offsets(), Some([1.0, 2.0]));
    /// assert_eq!(BlendSection::Circular(Law::Constant(3.0)).constant_offsets(), Some([3.0, 3.0]));
    /// ```
    pub fn constant_offsets(&self) -> Option<[f64; 2]> {
        match self {
            BlendSection::Circular(radius) => radius.is_constant().then(|| [radius.at(0.0); 2]),
            BlendSection::Chamfer(left, right) => {
                (left.is_constant() && right.is_constant()).then(|| [left.at(0.0), right.at(0.0)])
            }
        }
    }

    /// The same cross section with its two sides exchanged, for the supports in the other order: a circle is symmetric
    /// and stays as it is, the offsets of a chamfer change places.
    ///
    /// Addition: the one conversion from the side of a chain, seen from outside, to the side of the edge of a blend.
    ///
    /// # Returns
    /// The cross section with `left` and `right` exchanged.
    ///
    /// # Cost
    /// O(1) for a circle; a clone of the courses of a chamfer.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// let chamfer = Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0)));
    /// assert_eq!(BlendSection::swapped(&chamfer).constant_offsets(), Some([2.0, 1.0]));
    /// ```
    pub fn swapped(section: &Arc<BlendSection>) -> Arc<BlendSection> {
        match section.as_ref() {
            BlendSection::Circular(_) => section.clone(),
            BlendSection::Chamfer(left, right) => Arc::new(BlendSection::Chamfer(right.clone(), left.clone())),
        }
    }

    /// Whether the cross section is that of a ball that rolls along the edge: a chamfer has no ball, so nothing of it
    /// rolls along a cliff edge, runs out where its supports become tangent, or forms a sphere at a corner.
    ///
    /// Addition: what the operation asks before each of those, one question instead of a match on every kind.
    ///
    /// # Returns
    /// True for a circular section, false for a chamfer.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// assert!(BlendSection::Circular(Law::Constant(1.0)).rolls_a_ball());
    /// assert!(!BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)).rolls_a_ball());
    /// ```
    pub fn rolls_a_ball(&self) -> bool {
        matches!(self, BlendSection::Circular(_))
    }

    /// An upper bound of the size of the cross section along the edge: the largest radius, or the largest offset of
    /// both courses of a chamfer.
    ///
    /// Addition: what bounds the width of the strip of a blend, the measure of its extension.
    pub fn max_size(&self) -> f64 {
        match self {
            BlendSection::Circular(radius) => radius.max(),
            BlendSection::Chamfer(left, right) => larger_exact(
                left.max(),
                right.max(),
                "bounds of two courses, of which the larger bounds both; a tie changes nothing",
            ),
        }
    }
}

impl BitHash for BlendSection {
    /// The number of the variant in the order of declaration, then its courses.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        match self {
            BlendSection::Circular(radius) => {
                0u32.bit_hash(state);
                radius.bit_hash(state);
            }
            BlendSection::Chamfer(left, right) => {
                1u32.bit_hash(state);
                left.bit_hash(state);
                right.bit_hash(state);
            }
        }
    }
}

/// The side of a surface on which the centre of the cross section lies, relative to the normal of the surface (not
/// to the facing of a face).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum NormalSide {
    /// The centre lies on the side the normal points to.
    Positive,
    /// The centre lies on the other side.
    Negative,
}

impl NormalSide {
    /// σ of the offset: 1 for `Positive`, −1 for `Negative`.
    pub fn sign(self) -> f64 {
        match self {
            NormalSide::Positive => 1.0,
            NormalSide::Negative => -1.0,
        }
    }
}

/// Which support of a blend is meant. With T the tangent of the edge (increasing u) and e the direction from the centre
/// of the cross section to its shoulder point (the point nearest to the edge), v grows in the direction e × T;
/// `Right` is the support on that side, `Left` the other.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SupportSide {
    /// The support at negative v.
    Left,
    /// The support at positive v.
    Right,
}

impl SupportSide {
    /// The index of the side in pairs ordered left, right.
    pub fn index(self) -> usize {
        match self {
            SupportSide::Left => 0,
            SupportSide::Right => 1,
        }
    }
}

/// Where a point lies relative to a support of a blend ([`BlendSupport::distance`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SupportFoot {
    /// The distance of the point from the support, positive on the side of the centre.
    pub distance: f64,
    /// The gradient of the distance: the unit normal of the support at the foot, towards the side of the centre.
    pub towards_centre: Vec3,
    /// The foot of the point on the support: where a ball about the point touches it.
    pub point: Vec3,
    /// The parameters of the foot.
    pub uv: Vec2,
}

impl CurveSupport {
    /// Whether the motion of `symmetry` moves the curve along itself all along a blend: a whole circle about the axis
    /// of the rotation. An arc of it ends along the blend, whose ball leaves it there: the procedural surface says
    /// where.
    fn keeps_distance_under(&self, symmetry: &Symmetry) -> bool {
        match (self.curve(), symmetry) {
            (Curve::Circle(circle), Symmetry::Rotation(frame)) if self.is_whole_turn() => {
                let (f, off) = (circle.frame(), circle.frame().origin() - frame.origin());
                f.z().is_parallel_within(frame.z(), circle.radius(), LINEAR_RESOLUTION)
                    && classify(off.perpendicular_to(frame.z()).length(), LINEAR_RESOLUTION) != Comparison::Greater
            }
            _ => false,
        }
    }

    /// The point of the curve in the plane of the cross section of `symmetry` at `t`, for a curve that keeps its
    /// distance from the edge ([`CurveSupport::keeps_distance_under`]); empty for another.
    fn point_in_plane_of(&self, symmetry: &Symmetry, t: f64) -> Option<Vec3> {
        match (self.curve(), symmetry) {
            (Curve::Circle(circle), Symmetry::Rotation(frame)) => {
                let along = (circle.frame().origin() - frame.origin()).dot(frame.z());
                Some(frame.origin() + frame.z() * along + frame.radial(t) * circle.radius())
            }
            _ => None,
        }
    }
}

impl BlendSupport {
    /// The surface of the support: its own, or that of the face whose edge a curve is.
    pub fn surface(&self) -> &Surface {
        match self {
            BlendSupport::Surface(surface, _) => surface,
            BlendSupport::Curve(curve) => curve.surface(),
        }
    }

    /// The distance of `p` from the support, measured towards the side of the centre, with its foot: in closed form on
    /// a surface whose signed distance is a distance ([`Surface::implicit`]), otherwise from the foot by Newton
    /// ([`Surface::foot`]) from `near` within `region`, to [`CORRECTOR_TARGET`].
    ///
    /// Addition: the offset of a support, on which the centre of every ball that touches it lies.
    ///
    /// # Preconditions
    /// `region` is not empty; the support is a surface: a corner of balls has no cliff edge.
    ///
    /// # Errors
    /// Those of [`Surface::foot`].
    ///
    /// # Cost
    /// O(1) on an implicit surface; otherwise a few evaluations of the second derivatives.
    pub fn distance(&self, p: Vec3, near: Vec2, region: Box2) -> Result<SupportFoot, SolveError> {
        let BlendSupport::Surface(surface, side) = self else {
            panic!("the distance from a support is asked of a surface, the precondition");
        };
        let sign = side.sign();
        if let Some(implicit) = surface.implicit() {
            let (d, gradient) = implicit.signed_distance(p);
            return Ok(SupportFoot {
                distance: sign * d,
                towards_centre: gradient * sign,
                point: p - gradient * d,
                uv: implicit.uv_of(p, near),
            });
        }
        let uv = surface.foot(p, near, region, CORRECTOR_TARGET)?;
        let point = surface.eval(uv.x, uv.y);
        let towards_centre = surface.normal(uv.x, uv.y) * sign;
        Ok(SupportFoot {
            distance: (p - point).dot(towards_centre),
            towards_centre,
            point,
            uv,
        })
    }

    /// The centre of the ball of radius `radius` that touches the three supports, each on the side of its centre: the
    /// point at distance `radius` from all three ([`BlendSupport::distance`]), by Newton from `start` (three equations
    /// in three unknowns, the Jacobian the gradients of the distances), each foot sought from its `near` within its
    /// `region`, to [`CORRECTOR_TARGET`]. E.g. the centre of the sphere at a corner where three blends of one radius
    /// meet.
    ///
    /// # Preconditions
    /// `radius` > 0; every region is not empty.
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the normals of the supports at the feet are linearly dependent (two supports
    /// parallel, or three through one line); [`SolveError::NotConverged`] if Newton does not converge from `start`,
    /// e.g. where no such ball exists near it.
    ///
    /// # Cost
    /// Per step of Newton one distance per support; quadratic convergence, a single step for three planes.
    pub fn centre_touching(
        supports: [(&BlendSupport, Vec2, Box2); 3],
        radius: f64,
        start: Vec3,
    ) -> Result<Vec3, SolveError> {
        assert!(
            compare_exact(radius, 0.0, "a radius as given, whose sign is the precondition") == Ordering::Greater,
            "the radius of a ball is positive, got {radius}"
        );
        let x = Newton::solve(
            |x: &[f64; 3]| {
                let p = Vec3::new(x[0], x[1], x[2]);
                let mut value = [0.0; 3];
                let mut jacobian = [[0.0; 3]; 3];
                for (i, (support, near, region)) in supports.iter().enumerate() {
                    match support.distance(p, *near, *region) {
                        Ok(foot) => {
                            value[i] = foot.distance - radius;
                            jacobian[i] = [foot.towards_centre.x, foot.towards_centre.y, foot.towards_centre.z];
                        }
                        Err(_) => value[i] = f64::NAN,
                    }
                }
                (value, jacobian)
            },
            [start.x, start.y, start.z],
            [f64::NEG_INFINITY; 3],
            [f64::INFINITY; 3],
            CORRECTOR_TARGET,
        )?;
        Ok(Vec3::new(x[0], x[1], x[2]))
    }
}

/// What the cross section of a blend touches.
///
/// Invariant: `centre` stays the same along the whole blend. Established by the operation, which splits an edge where
/// its opening changes sign.
///
#[derive(Clone, Debug, PartialEq)]
pub enum BlendSupport {
    /// The cross section touches the surface tangentially, the centre on the side `centre` of its normal.
    Surface(Surface, NormalSide),
    /// The cross section touches the curve: a cliff edge, along which the ball rolls.
    ///
    /// Deviation: no sense of turning of the centre about the curve. The parameters of a blend on this support start at
    /// a cross section ([`BlendStart::Section`]), whose angle about the curve fixes the side, and the march keeps it.
    Curve(Arc<CurveSupport>),
}

/// Why a blend has no cross section through a point ([`Blended::section_through`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SectionThroughError {
    /// Newton found no foot of the point on the edge: the edge has no tangent at an iterate, or Newton did not
    /// converge to a foot.
    Solve(SolveError),
    /// The foot lies beyond an end of the course of the edge within the grown range of the search, which ends there for
    /// this reason: the end of its data where the surface holds no continuation, or why the continuation ends.
    Ends(DomainLimit),
}

/// The foot of `q` on an edge given by its derivatives `edge` up to the second, by Newton from `near_u` (clamped into
/// `reach`) to [`CORRECTOR_TARGET`] over `reach`: a minimum of the distance, not the farthest point.
///
/// # Preconditions
/// `edge` is defined over `reach`.
///
/// # Errors
/// [`SolveError::Singular`] where the edge has no tangent at the start; [`SolveError::NotConverged`] if Newton does not
/// converge or converges to a point that is no minimum of the distance.
///
/// # Cost
/// A few evaluations of `edge`.
fn foot_on_edge(edge: impl Fn(f64) -> CurveDerivatives, q: Vec3, near_u: f64, reach: Range) -> Result<f64, SolveError> {
    let start = clamp_exact(
        near_u,
        reach.lo(),
        reach.hi(),
        "the start of Newton into the range it searches, whose ends are the bounds of the search",
    );
    let speed = edge(start).at(1).length();
    // Only a speed of exactly zero leaves the target of Newton, scaled by it, empty; any other speed scales a target,
    // and whether Newton meets it decides the convergence.
    if compare_exact(speed, 0.0, "a length, not negative, whose zero alone leaves no target") == Ordering::Equal {
        return Err(SolveError::Singular);
    }
    let x = Newton::solve(
        |x: &[f64; 1]| {
            let d = edge(x[0]);
            let off = q - d.at(0);
            ([off.dot(d.at(1))], [[off.dot(d.at(2)) - d.at(1).dot(d.at(1))]])
        },
        [start],
        [reach.lo()],
        [reach.hi()],
        CORRECTOR_TARGET * speed,
    )?;
    if is_minimum_of_distance(&edge(x[0]), q) {
        Ok(x[0])
    } else {
        Err(SolveError::NotConverged)
    }
}

/// Whether the distance of `q` from an edge with the derivatives `d` up to the second at a stationary point has a
/// minimum there, a foot, not the farthest point: its second derivative by the parameter |C′|² − (q − C) · C″ is
/// positive. It vanishes where q lies at the centre of curvature; an offset of q by the linear resolution moves
/// (q − C) · C″ by that times |C″|, and within it the foot is not decided.
///
/// # Cost
/// O(1).
fn is_minimum_of_distance(d: &CurveDerivatives, q: Vec3) -> bool {
    match compare_with_tolerance(
        (q - d.at(0)).dot(d.at(2)),
        d.at(1).dot(d.at(1)),
        LINEAR_RESOLUTION * d.at(2).length(),
    ) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    }
}

/// A motion that keeps the edge of a blend the same and carries the cross section at t to the one at t + dt.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Symmetry {
    /// Edge a line: its direction, a unit vector; the parameter of a line is its arc length.
    Translation(Vec3),
    /// Edge a circle: the right-handed frame (o, x, y, x × y) of its frame; its parameter is the angle about the axis
    /// from x to y.
    Rotation(Frame),
}

impl Symmetry {
    /// Translation for a line, rotation for a circle, empty for every other curve.
    pub fn of(edge: &Curve) -> Option<Symmetry> {
        match edge {
            Curve::Line(line) => Some(Symmetry::Translation(line.direction())),
            Curve::Circle(circle) => {
                let f = circle.frame();
                Some(Symmetry::Rotation(Frame::from_axes(
                    f.origin(),
                    f.x(),
                    f.y(),
                    f.x().cross(f.y()),
                )))
            }
            Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => None,
        }
    }

    /// The motion by dt: the translation by dt · direction, or the turn about the axis by the angle dt.
    pub fn motion(&self, dt: f64) -> Transform {
        match self {
            Symmetry::Translation(d) => Transform::from_translation(*d * dt),
            Symmetry::Rotation(frame) => Transform::from_rotation_about(frame.origin(), frame.z(), dt),
        }
    }

    /// The dt whose motion carries the cross section through `from` into the one through `to`: the distance along
    /// the direction for a translation, the angle about the axis for a rotation, in (−π, π].
    ///
    /// Addition: where along a folded blend a point lies, e.g. whether a point of a support lies in the strip of a
    /// blend.
    ///
    /// # Preconditions
    /// For a rotation neither point lies on the axis.
    pub fn shift(&self, from: Vec3, to: Vec3) -> f64 {
        match self {
            Symmetry::Translation(d) => (to - from).dot(*d),
            Symmetry::Rotation(frame) => {
                let angle = |p: Vec3| {
                    let q = p - frame.origin();
                    atan2(q.dot(frame.y()), q.dot(frame.x()))
                };
                unroll(angle(to) - angle(from), 0.0, TAU)
            }
        }
    }
}

/// A point where the cross section touches a support.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactPoint {
    /// The point.
    pub position: Vec3,
    /// Its parameters on the support.
    pub uv: Vec2,
    /// Its place on the cross section, growing towards e × T: on a circle the angle about the centre from the shoulder
    /// point, on a chord the distance from its middle.
    pub v: f64,
}

/// Where the band of a blend folded about an axis crosses that axis once ([`Blended::apex`]): every cross section
/// meets the axis there, in the pole of the spindle torus (or of the sphere) the blend folds to, and beyond it, towards
/// the contact point of `side`, the band lies on the far side of the axis and folds over itself.
///
/// Invariant: `v` lies strictly between the contact places of the blend; `position` lies on the axis, the point of the
/// surface at `v` for every u. Established by [`Blended::apex`].
///
/// # Cost
/// 40 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BandApex {
    /// The side whose contact point lies beyond the axis.
    pub side: SupportSide,
    /// The place on the cross section where the band meets the axis.
    pub v: f64,
    /// The point on the axis.
    pub position: Vec3,
}

/// The curve along which a blend touches a support, with its curves on both surfaces, all in the parameter of the
/// edge.
#[derive(Clone, Debug, PartialEq)]
pub struct ContactCurve {
    /// In space: a line or a circle.
    pub curve: Curve,
    /// On the surface of the blend: a line of constant place on the cross section.
    pub on_blend: PCurve,
    /// On the support: a line of constant parameter, on a plane its line or circle in the coordinates of its frame, on
    /// a sphere about another axis the fit through the parameters of its points.
    pub on_support: PCurve,
    /// The largest deviation between the three curves: 0 where all are exact, otherwise that of the fits.
    pub deviation: f64,
}

impl ContactCurve {
    /// The tolerance of the contact curve: its stored deviation, at least the linear resolution, the lower bound of
    /// every tolerance. The one place of this rule for every question asked of a contact curve with a tolerance (its
    /// crossings with the boundary of its support, a point on it, the curves of a sheet made from it).
    ///
    /// # Cost
    /// O(1).
    pub fn tolerance(&self) -> f64 {
        floored_tolerance(self.deviation)
    }
}

/// The surface of a piece of a blend with everything the operation needs of it: its contact curves and cross curves,
/// exact because whoever builds the surface knows them, where a later projection would be slower and approximate.
///
/// Invariant: folded (`symmetry` set), `surface` is the analytic type of the cross section at `t_ref` moved by the
/// symmetry; otherwise it is a [`Surface::Blend`], and the cross section is circular. The contact points at `t_ref` lie
/// on their supports at the distance of the section from the centre (its radius, or its offset of that side), the left
/// one at negative, the right one at positive place on the cross section. Established by [`Surface::blend`] and
/// [`Blended::new`].
///
/// # Cost
/// About 700 bytes: the surface, both supports, two contact points and the cross section at `t_ref`. A chord costs
/// no more than a circle per evaluation, and its place v is linear.
#[derive(Clone, Debug, PartialEq)]
pub struct Blended {
    /// Folded a cylinder, torus or sphere for a circle, a plane, cone or cylinder for a chord; otherwise a blend
    /// surface.
    pub surface: Surface,
    /// The normal of `surface` points against the normal of the blend (away from the centre of the cross section).
    pub normal_reversed: bool,
    /// Folded: the motion along the edge; empty for a blend surface.
    pub symmetry: Option<Symmetry>,
    /// The parameter of the edge of the cross section the surface was folded from.
    pub t_ref: f64,
    /// The contact points left and right at `t_ref`.
    pub contact_ref: [ContactPoint; 2],
    supports: [Surface; 2],
    centre: Vec3,
    shoulder: Vec3,
    shape: CrossShape,
    map: PlaceMap,
    beta: f64,
}

/// The curve of the cross section of a [`Blended`] at its reference.
#[derive(Clone, Copy, Debug, PartialEq)]
enum CrossShape {
    /// A circle about the centre; v is the angle from the shoulder point, periodic.
    Arc { radius: f64 },
    /// The line through both contact points; v is the distance from `middle` towards the right contact point.
    Chord {
        /// The distances of the centre from the left and the right support.
        offsets: [f64; 2],
        /// The middle of the contact points, at v = 0.
        middle: Vec3,
        /// The unit direction from the left to the right contact point.
        along: Vec3,
        /// The range of v that [`Blended::section_range`] gives.
        range: (f64, f64),
    },
}

/// How the place (u, v) of a [`Blended`] lies in the parameters of its surface.
#[derive(Clone, Copy, Debug, PartialEq)]
enum PlaceMap {
    /// (u, v): a blend surface, and the plane of a chord along a translation.
    Same,
    /// (v, −u): the cylinder of a circle along a translation.
    Swapped,
    /// (along · u, across · v + shift), `along` and `across` ±1: the torus and the sphere of a circle with the shift β;
    /// the cone and the cylinder of a chord about an axis.
    Scaled { along: f64, across: f64, shift: f64 },
    /// (rho + across · v) · (cos u, sin u), `across` ±1: the plane of a chord about an axis, a ring in the coordinates
    /// of the plane, with the radius `rho` of the middle of the chord. This map alone is not affine.
    Polar { rho: f64, across: f64 },
}

/// A support in the plane of the cross section: a line n · q = c with n the normal of the surface, or a circle with
/// the sign of the normal of the surface relative to the direction away from the centre.
#[derive(Clone, Copy, Debug)]
enum Section2 {
    Line { n: Vec2, c: f64 },
    Circle { centre: Vec2, radius: f64, outward: f64 },
}

impl Section2 {
    /// The support moved by `distance` along its normal; empty where a circle shrinks to nothing, to a radius within
    /// the linear resolution: a point, about which every direction is a normal and no foot is decided.
    fn offset(self, distance: f64) -> Option<Section2> {
        match self {
            Section2::Line { n, c } => Some(Section2::Line { n, c: c + distance }),
            Section2::Circle {
                centre,
                radius,
                outward,
            } => {
                let moved = radius + outward * distance;
                match classify(moved, LINEAR_RESOLUTION) {
                    Comparison::Greater => Some(Section2::Circle {
                        centre,
                        radius: moved,
                        outward,
                    }),
                    Comparison::Less | Comparison::Within => None,
                }
            }
        }
    }

    /// The points where two supports meet: none, one or two.
    fn meet(self, other: Section2) -> Vec<Vec2> {
        match (self, other) {
            (Section2::Line { n: n1, c: c1 }, Section2::Line { n: n2, c: c2 }) => {
                Vec2::lines_meet(n1, c1, n2, c2).into_iter().collect()
            }
            (Section2::Line { n, c }, Section2::Circle { centre, radius, .. })
            | (Section2::Circle { centre, radius, .. }, Section2::Line { n, c }) => {
                Vec2::line_meets_circle(n, c, centre, radius).map_or(Vec::new(), Vec::from)
            }
            (
                Section2::Circle {
                    centre: c1, radius: r1, ..
                },
                Section2::Circle {
                    centre: c2, radius: r2, ..
                },
            ) => Vec2::circles_meet(c1, r1, c2, r2).map_or(Vec::new(), Vec::from),
        }
    }

    /// The support near `q` as points of the plane of the cross section: a line to `reach` on both sides of the foot
    /// of `q`, a circle whole.
    fn drawn(self, plane: &CrossPlane, q: Vec2, reach: f64) -> Vec<Vec3> {
        match self {
            Section2::Line { n, c } => {
                let foot = q - n * (n.dot(q) - c);
                let along = Vec2::new(-n.y, n.x) * reach;
                vec![plane.point(foot - along), plane.point(foot + along)]
            }
            Section2::Circle { centre, radius, .. } => {
                let around = |i: usize| {
                    let turn = TAU * i as f64 / DRAWN_CHORDS as f64;
                    plane.point(centre + Vec2::new(cos(turn), sin(turn)) * radius)
                };
                (0..=DRAWN_CHORDS).map(around).collect()
            }
        }
    }

    /// The point of the support nearest to `q`; empty at the centre of a circle, where every point is.
    fn foot(self, q: Vec2) -> Option<Vec2> {
        match self {
            Section2::Line { n, c } => Some(q - n * (n.dot(q) - c)),
            Section2::Circle { centre, radius, .. } => (q - centre).normalized().map(|d| centre + d * radius),
        }
    }
}

/// The cross section of a chamfer at t0, as far as it does not depend on the kind: where the offsets of its supports
/// meet and the feet of that point, in the coordinates of the plane of the cross section.
struct ChordSection<'a> {
    symmetry: Symmetry,
    plane: &'a CrossPlane,
    /// The centre C.
    centre: Vec2,
    /// The point of the edge.
    edge_point: Vec2,
    /// The feet of C on the left and the right support.
    feet: [Vec2; 2],
    /// The distances of C from the left and the right support.
    offsets: [f64; 2],
    /// The unit tangent of the edge at t0.
    tangent: Vec3,
}

/// Why a blend does not fold: it is then the procedural surface, which reports its own failure.
#[derive(Clone, Copy, Debug, PartialEq)]
enum NotFolded {
    /// Only the caller knows whether the edge lies on the supports, and it does not say so.
    EdgeNotOnSupports,
    /// The edge is neither a line nor a circle.
    EdgeWithoutSymmetry,
    /// The size of the cross section changes along the edge.
    CourseNotConstant,
    /// A support changes its shape under the motion along the edge.
    SupportChangesShape,
    /// A support has no line or circle in the plane of the cross section.
    SupportWithoutSection,
    /// The edge has no direction at t0.
    EdgeWithoutTangent,
    /// A contact point lies on the far side of the axis, or on it where the surface is not the sphere.
    ContactOffItsSide,
    /// A chord along a curve: a chamfer has no ball that rolls along a cliff edge.
    ChordOnACurve,
}

/// How far a support is drawn to each side of the edge in the plane of the cross section, in radii of the blend: far
/// enough to pass the ball, near enough to stay at the size of the blend.
const DRAWN_SUPPORT_REACH: f64 = 3.0;

/// The plane of the cross section at t0: an origin and two axes, perpendicular to the edge (for a translation) or the
/// half plane through the axis (for a rotation).
struct CrossPlane {
    origin: Vec3,
    a: Vec3,
    b: Vec3,
}

impl CrossPlane {
    fn coordinates(&self, p: Vec3) -> Vec2 {
        let d = p - self.origin;
        Vec2::new(d.dot(self.a), d.dot(self.b))
    }

    fn point(&self, q: Vec2) -> Vec3 {
        self.origin + self.a * q.x + self.b * q.y
    }

    fn direction(&self, d: Vec3) -> Vec2 {
        Vec2::new(d.dot(self.a), d.dot(self.b))
    }

    /// The direction in space of `d` in the plane.
    fn vector(&self, d: Vec2) -> Vec3 {
        self.a * d.x + self.b * d.y
    }

    /// What the step of the cross section draws: both supports, the same moved by the distances of the centre, the
    /// points where those meet, the centre M and its contact points, with the ball about it (of the radius `ball`) or
    /// without one the chord between them. `size` is the larger distance.
    #[allow(
        clippy::too_many_arguments,
        reason = "the pieces of one drawing, each computed apart before the cross section is decided"
    )]
    fn drawn(
        &self,
        supports: [Section2; 2],
        offsets: [Option<Section2>; 2],
        met: &[Vec2],
        centre: Option<Vec2>,
        size: f64,
        ball: Option<f64>,
        near: Vec2,
    ) -> Vec<Arc<dyn TraceValue>> {
        let reach = DRAWN_SUPPORT_REACH * size;
        let mut values: Vec<Arc<dyn TraceValue>> = Vec::new();
        for support in supports {
            values.push(line("section.support", support.drawn(self, near, reach)));
        }
        for offset in offsets.into_iter().flatten() {
            values.push(line("section.offset", offset.drawn(self, near, reach)));
        }
        values.push(points(
            "section.candidate",
            met.iter().map(|q| self.point(*q)).collect(),
        ));
        if let Some(m) = centre {
            let feet: Vec<Vec3> = supports
                .iter()
                .filter_map(|s| s.foot(m))
                .map(|q| self.point(q))
                .collect();
            values.push(points("contact.point", feet.clone()));
            values.push(points("centre", vec![self.point(m)]));
            match ball {
                Some(radius) => {
                    let (x, y) = (self.a * radius, self.b * radius);
                    values.push(arc_line("ball", self.point(m), x, y, 0.0, TAU));
                }
                None => values.push(line("chord", feet)),
            }
        }
        values
    }
}

impl Surface {
    /// The surface of a piece of a blend between `left` and `right` along `edge` over [t0, t1], with its contact and
    /// cross curves: folded where the types allow it, otherwise the procedural [`BlendSurface`] through
    /// [`Blended::new`], its first cross section found at `start` (see [`BlendSurface::new`]).
    ///
    /// Folding:
    ///
    /// 1. **Symmetry** of the edge (a line or a circle); folded only if `on_supports`, both supports keep their shape
    ///    under it ([`Surface::invariant_under`]) and the courses of the section are constant.
    /// 2. **Cross section at t0**, in the plane perpendicular to the edge at E = edge(t0) (for a rotation the half
    ///    plane through the axis): every support is a line or a circle there, moved by r to the side `centre` of its
    ///    normal; the centre M is where both meet, of two such points the one nearer to E. Every contact point is the
    ///    foot of M on its support.
    /// 3. **Surface:** for a translation the cylinder about the path of M with radius r, for a rotation the torus about
    ///    the axis with the major radius ρ(M) and the minor radius r, or the sphere about M where M lies on the axis
    ///    within the linear resolution (then taken onto it); where M lies beyond the axis by less than r, the lemon
    ///    torus with ρ(M) < 0, whose band folds beyond the axis ([`Blended::apex`]). A rotation with a contact point on
    ///    the far side of the axis does not fold unless M lies there too, nor one with a contact point on the axis
    ///    unless the surface is the sphere: such a blend is procedural. The frames are chosen so that u is the
    ///    parameter of the edge and the contact and cross curves are lines of constant parameter: the cylinder with the
    ///    frame (M − t0·d, −d, e) and the parameters (v, −u), the torus and the sphere with the frame (o + h(M)·z, z,
    ///    x) and (u, v + β), β the angle of e in the half plane.
    /// 4. **Facing of the normal:** the normal of the surface at the shoulder point against e.
    ///
    /// A chamfer follows steps 1 and 2 with one offset per support; its surface and map are those of the line through
    /// its contact points ([`Surface::fold_chord`]). A chamfer that does not fold fails.
    ///
    /// # Parameters
    /// - `left`: the support at negative place on the cross section, with the side of its normal the centre lies on.
    /// - `right`: the support at positive place, likewise.
    /// - `section`: the shape of the cross section and the courses of its sizes along the edge, in model units.
    /// - `edge`: the curve the ball rolls along; its parameter becomes u of the blend.
    /// - `t0`: the start of the piece on `edge`; a folded blend takes its cross section here.
    /// - `t1`: the end of the piece. Only the procedural surface uses it, a folded one reaches along the whole edge.
    /// - `on_supports`: `edge` lies on both supports. Only the caller knows this from the topology; without it nothing
    ///   folds.
    /// - `start`: where the first cross section of a procedural surface is found. A folded blend ignores it.
    ///
    /// # Returns
    /// The blend. Folded, `surface` is a cylinder, torus or sphere (a chamfer: a plane, cone or cylinder) and
    /// `symmetry` is set; otherwise `surface` is a [`BlendSurface`] and `symmetry` is empty. With `normal_reversed` the
    /// normal of `surface` points towards the centre of the cross section instead of away from it.
    ///
    /// # Preconditions
    /// With `on_supports` the edge lies on both supports over its range; the left support lies at negative place on
    /// the cross section (see [`SupportSide`]), otherwise a bug of the caller. A blend that does not fold also has
    /// t0 < t1 and a start at a cross section at t0 or t1.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] with the place that has no cross section. Folded this is always t0: no ball of
    /// the radius touches both supports on their sides, or its centre lies beyond the axis of the edge by the radius or
    /// more, where its tube no longer crosses the axis, or a contact point of the lemon lies beyond the axis by no more
    /// than the minimum size, where its swallowtail is a detail below it; for a chamfer also where its centre is not
    /// decided (supports nearly parallel) or a contact point lies beyond the axis. Otherwise it is the first t without
    /// a cross section. [`BlendSurfaceError::TooNarrow`] for a chamfer whose contact points lie closer than the minimum
    /// size. [`BlendSurfaceError::Unsupported`] for a chamfer whose offsets vary,
    /// or that lies on a curve or runs out.
    ///
    /// # Cost
    /// Folded O(1): the cross sections of the supports, the meeting of two lines or circles, a few evaluations; one
    /// small allocation for the points of the meeting besides the result. Otherwise that of [`BlendSurface::new`] and
    /// two contact curves.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |origin, normal| Surface::Plane(Plane::new(Frame::new(origin, normal, Vec3::X).expect("a frame")));
    /// let front = plane(Vec3::ZERO, -Vec3::Y);
    /// let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    /// let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    ///
    /// // A line between two planes keeps its shape along itself: the blend is a cylinder, and the ball of radius 2
    /// // sits at distance 2 behind both planes.
    /// let blended = Surface::blend(
    ///     &BlendSupport::Surface(front, NormalSide::Negative),
    ///     &BlendSupport::Surface(top, NormalSide::Negative),
    ///     &Arc::new(BlendSection::Circular(Law::Constant(2.0))),
    ///     &edge,
    ///     0.0,
    ///     5.0,
    ///     true,
    ///     BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    /// )
    /// .expect("a ball of radius 2 fits between two perpendicular planes");
    /// assert!(matches!(blended.surface, Surface::Cylinder(_)));
    /// assert!(blended.centre_at(3.0).dist(Vec3::new(3.0, 2.0, 8.0)) < 1e-12);
    /// ```
    #[allow(
        clippy::too_many_arguments,
        reason = "the parameters of a blend surface, as the geometry names them, and the start of its Newton"
    )]
    pub fn blend(
        left: &BlendSupport,
        right: &BlendSupport,
        section: &Arc<BlendSection>,
        edge: &Curve,
        t0: f64,
        t1: f64,
        on_supports: bool,
        start: BlendStart,
    ) -> Result<Blended, BlendSurfaceError> {
        Surface::blend_opening(left, right, section, edge, (t0, t1), on_supports, start, None, None)
    }

    /// [`Surface::blend`] of an edge that opens towards `opening` at t0: the direction from the edge between its two
    /// faces, which of two balls that touch both supports equally near the edge lie on that side. Where the supports
    /// are tangent along the edge (a blade of material between a plane and a cylinder), the surfaces go on beyond the
    /// edge, and the ball beside the faces lies as near as the one between them; only the faces tell them apart. A
    /// blend surface along an edge that `continuation` continues beyond the ends of the data of its curve lies along
    /// its pieces there ([`BlendSurface::new_continued`]).
    ///
    /// # Preconditions
    /// As for [`Surface::blend`]; `continuation` continues `edge`.
    ///
    /// # Errors
    /// As for [`Surface::blend`].
    ///
    /// # Cost
    /// As for [`Surface::blend`].
    #[allow(
        clippy::too_many_arguments,
        reason = "the parameters of a blend surface, as the geometry names them, and the start of its Newton"
    )]
    pub fn blend_opening(
        left: &BlendSupport,
        right: &BlendSupport,
        section: &Arc<BlendSection>,
        edge: &Curve,
        (t0, t1): (f64, f64),
        on_supports: bool,
        start: BlendStart,
        opening: Option<Vec3>,
        continuation: Option<Arc<dyn Continuation>>,
    ) -> Result<Blended, BlendSurfaceError> {
        // A ball rolling along a curve that keeps its distance from the edge (the rim of a bore beside the outer rim of
        // a ring) folds as well: the curve is a point in the plane of the cross section. Which of the two balls through
        // that point touches the other support the start tells.
        let on_a_curve = matches!(left, BlendSupport::Curve(_)) || matches!(right, BlendSupport::Curve(_));
        // A blend that folds keeps the opening of its edge along it, so the supports do not become tangent at its end.
        let runs_out = matches!(start, BlendStart::RunOuts(_));
        let declined = if (on_supports || on_a_curve) && !runs_out {
            let near = match start {
                BlendStart::Section(at, seeds) if on_a_curve => Some((at, seeds)),
                BlendStart::Section(..) | BlendStart::Edge(_) | BlendStart::RunOuts(_) => None,
            };
            if on_a_curve && near.is_none() {
                NotFolded::EdgeNotOnSupports
            } else {
                match Surface::fold(left, right, section, edge, t0, t1, opening, near) {
                    Ok(folded) => return folded,
                    Err(why) => why,
                }
            }
        } else {
            NotFolded::EdgeNotOnSupports
        };
        Trace::step(Module::Geometry, "fold.declined", || {
            (format!("{declined:?}"), vec![curve_line("blended-edge", edge, t0, t1)])
        });
        let surface = BlendSurface::new_continued(
            left.clone(),
            right.clone(),
            section.clone(),
            edge.clone(),
            (t0, t1),
            start,
            continuation,
        )?;
        Blended::new(surface)
    }

    /// The folded blend, see [`Surface::blend`], or why it does not fold; `t1` only bounds what its steps draw. `near`,
    /// for a support by a curve: the parameter of a cross section known and the places on both supports there, of
    /// which the one on the other support tells the balls through the curve apart.
    #[allow(
        clippy::too_many_arguments,
        reason = "the parameters of a blend surface, as the geometry names them, and what tells its candidates apart"
    )]
    fn fold(
        left: &BlendSupport,
        right: &BlendSupport,
        section: &Arc<BlendSection>,
        edge: &Curve,
        t0: f64,
        t1: f64,
        opening: Option<Vec3>,
        near: Option<(f64, [Vec2; 2])>,
    ) -> Result<Result<Blended, BlendSurfaceError>, NotFolded> {
        let symmetry = Symmetry::of(edge).ok_or(NotFolded::EdgeWithoutSymmetry)?;
        let (left_surface, right_surface) = (left.surface(), right.surface());
        let distances = section.constant_offsets().ok_or(NotFolded::CourseNotConstant)?;
        // A circle has one radius: both distances are it.
        let ball = section.constant_size();
        if ball.is_none() && near.is_some() {
            return Err(NotFolded::ChordOnACurve);
        }
        let size = larger_exact(
            distances[0],
            distances[1],
            "stored sizes of the cross section, the larger of which is its lever; a tie changes nothing",
        );
        let keeps_shape = |support: &BlendSupport| match support {
            BlendSupport::Surface(surface, _) => surface.invariant_under(&symmetry),
            BlendSupport::Curve(curve) => curve.keeps_distance_under(&symmetry),
        };
        if !keeps_shape(left) || !keeps_shape(right) {
            return Err(NotFolded::SupportChangesShape);
        }
        Trace::step(Module::Geometry, "fold.symmetry", || {
            let shape = match ball {
                Some(radius) => format!("r = {radius}"),
                None => format!("offsets {}, {}", distances[0], distances[1]),
            };
            (
                format!("{symmetry:?}, both supports keep their shape: {left_surface}, {right_surface}; {shape}"),
                vec![curve_line("blended-edge", edge, t0, t1)],
            )
        });
        let e_point = edge.eval(t0);
        let plane = match &symmetry {
            Symmetry::Translation(d) => {
                let a = d
                    .any_perpendicular()
                    .normalized()
                    .ok_or(NotFolded::EdgeWithoutTangent)?;
                CrossPlane {
                    origin: e_point,
                    a,
                    b: d.cross(a),
                }
            }
            Symmetry::Rotation(frame) => CrossPlane {
                origin: frame.origin(),
                a: frame.radial(t0),
                b: frame.z(),
            },
        };
        // A surface beside a curve holds the edge, since only then its section through the edge is its section: the
        // ball rolled off the other support stands on the one it keeps.
        let section_of = |support: &BlendSupport| match support {
            BlendSupport::Surface(surface, side) => {
                let holds_edge = near.is_none()
                    || surface.uv_of(e_point, Vec2::ZERO).is_some_and(|uv| {
                        let foot = surface.eval(uv.x, uv.y);
                        classify(foot.dist(e_point), LINEAR_RESOLUTION) != Comparison::Greater
                    });
                holds_edge
                    .then(|| cross_section(surface, &symmetry, &plane, e_point))
                    .flatten()
                    .map(|cut| (cut, side.sign()))
            }
            BlendSupport::Curve(curve) => Some((
                Section2::Circle {
                    centre: plane.coordinates(curve.point_in_plane_of(&symmetry, t0)?),
                    radius: 0.0,
                    outward: 1.0,
                },
                1.0,
            )),
        };
        let (sl, left_sign) = section_of(left).ok_or(NotFolded::SupportWithoutSection)?;
        let (sr, right_sign) = section_of(right).ok_or(NotFolded::SupportWithoutSection)?;
        let no_section = Ok(Err(BlendSurfaceError::NoSection(t0)));
        let offsets = [
            sl.offset(left_sign * distances[0]),
            sr.offset(right_sign * distances[1]),
        ];
        let met = match offsets {
            [Some(ol), Some(or)] => ol.meet(or),
            _ => Vec::new(),
        };
        let e2 = plane.coordinates(e_point);
        // A candidate on the side the edge opens to comes first; a length along that direction within the linear
        // resolution lies on no side.
        let beside = |p: Vec2| {
            opening.is_some_and(
                |d| match classify((plane.point(p) - e_point).dot(d), LINEAR_RESOLUTION) {
                    Comparison::Greater => false,
                    Comparison::Less | Comparison::Within => true,
                },
            )
        };
        // By a curve: the ball whose foot on the other support lies nearest to the place known there, turned into the
        // plane of the cross section.
        let known_foot: Option<(Section2, Vec2)> = near.and_then(|(at, seeds)| {
            let (k, kept, cut) = match (left, right) {
                (BlendSupport::Curve(_), BlendSupport::Surface(s, _)) => (1, s, sr),
                (BlendSupport::Surface(s, _), BlendSupport::Curve(_)) => (0, s, sl),
                _ => return None,
            };
            let place = kept.eval(seeds[k].x, seeds[k].y);
            Some((cut, plane.coordinates(symmetry.motion(t0 - at).apply_point(place))))
        });
        let measure = |p: Vec2| match known_foot {
            Some((cut, known)) => cut.foot(p).map_or(f64::INFINITY, |foot| (foot - known).length()),
            None => (p - e2).length(),
        };
        let nearest = met.iter().copied().min_by(|p, q| {
            beside(*p).cmp(&beside(*q)).then(compare_exact(
                measure(*p),
                measure(*q),
                "distances of the candidates for the centre, the nearer of which is it; on a tie the first stays",
            ))
        });
        Trace::step(Module::Geometry, "fold.section", || {
            (
                format!("{} candidates for the centre, the nearest {nearest:?}", met.len()),
                plane.drawn([sl, sr], offsets, &met, nearest, size, ball, e2),
            )
        });
        let Some(m2) = nearest else {
            return no_section;
        };
        let (Some(cl), Some(cr)) = (sl.foot(m2), sr.foot(m2)) else {
            return no_section;
        };
        let Some(radius) = ball else {
            let cross = ChordSection {
                symmetry,
                plane: &plane,
                centre: m2,
                edge_point: e2,
                feet: [cl, cr],
                offsets: distances,
                tangent: edge.derivative(t0).normalized().ok_or(NotFolded::EdgeWithoutTangent)?,
            };
            return Ok(Surface::fold_chord(
                &cross,
                [left_surface, right_surface],
                e_point,
                t0,
                t1,
            ));
        };
        // About an axis, a centre within `ON_AXIS` of it lies on it: the edge is a circle of the radius of the blend (a
        // designer rounds an arc of radius r with r), and the torus would be a sphere within the resolution, with a
        // major radius of rounding noise and parameters that degenerate. A centre beyond the axis lies there because
        // the edge is more tightly curved than the radius: within the radius of the axis the tube of the ball still
        // crosses the axis, a lemon torus whose band folds beyond the axis ([`Blended::band_folds`], trimmed there by
        // the operation, [`Blended::apex`]); farther off, or with the axis on its rim, the tube does not reach across,
        // and there is no section.
        //
        // Decision: the lemon folds, instead of failing here. Its band from the contact point on the near side up to
        // the axis is the round of the support there, and the operation decides about the fold, as about every fold
        // of a band. Rejected: the procedural blend surface, whose cross sections run backwards along the same
        // circle.
        let (on_axis, beyond_axis) = match symmetry {
            Symmetry::Translation(_) => (false, false),
            Symmetry::Rotation(_) => match classify(m2.x, ON_AXIS) {
                Comparison::Less => match compare_with_tolerance(-m2.x, radius, LINEAR_RESOLUTION) {
                    Comparison::Less => (false, true),
                    Comparison::Within | Comparison::Greater => return no_section,
                },
                Comparison::Within => (true, false),
                Comparison::Greater => (false, false),
            },
        };
        let m2 = if on_axis { Vec2::new(0.0, m2.y) } else { m2 };
        let centre = plane.point(m2);
        let Some(shoulder) = (e_point - centre).normalized() else {
            return no_section;
        };
        let tangent = edge.derivative(t0).normalized().ok_or(NotFolded::EdgeWithoutTangent)?;
        let across = shoulder.cross(tangent);
        let place = |c: Vec3| {
            let d = c - centre;
            atan2(d.dot(across), d.dot(shoulder))
        };
        let (left_point, right_point) = (plane.point(cl), plane.point(cr));
        let (v_left, v_right) = (place(left_point), place(right_point));
        let in_their_order = compare_exact(
            v_left,
            0.0,
            "a place of a contact point, whose sign is the precondition, checked as given",
        ) == Ordering::Less
            && compare_exact(
                v_right,
                0.0,
                "a place of a contact point, whose sign is the precondition, as given",
            ) == Ordering::Greater;
        // The edge need not lie between the contact points of a ball off one support: the procedural surface takes it.
        if near.is_some() && !in_their_order {
            return Err(NotFolded::ContactOffItsSide);
        }
        assert!(
            in_their_order,
            "the left support of a blend lies at negative place on the cross section, the right one at positive, got \
             {v_left} and {v_right}"
        );
        let (surface, beta) = match &symmetry {
            Symmetry::Translation(d) => {
                let frame = Frame::new(centre - *d * t0, -*d, shoulder)
                    .expect("the shoulder direction is perpendicular to the edge");
                (Surface::Cylinder(Cylinder::new(frame, radius)), 0.0)
            }
            Symmetry::Rotation(frame) => {
                let (rho, h) = (m2.x, m2.y);
                // A contact point on the axis is a pole of the sphere (the rim of a rod rounded with its own radius),
                // otherwise it lies off the axis on the side of the edge, or beyond it on a lemon.
                // Within `ON_AXIS` of the axis a contact point lies on it, a pole only of the sphere; about the circle
                // of a torus it would be a pole of a torus that touches its axis, which does not fold. Beyond the axis
                // only on a lemon, whose contact curve there runs backwards: its band folds.
                let off_axis = |p: Vec3| match classify(plane.direction(p - frame.origin()).x, ON_AXIS) {
                    Comparison::Greater => true,
                    Comparison::Within => on_axis,
                    Comparison::Less => beyond_axis,
                };
                if !off_axis(left_point) || !off_axis(right_point) {
                    return Err(NotFolded::ContactOffItsSide);
                }
                // On a lemon a contact point beyond the axis by no more than the minimum size runs backwards on a
                // circle below it: the swallowtail of the band, from its apex to where the blends beside it cross,
                // lies within that circle, a detail below the minimum size that no trim resolves (the corners of the
                // trim fall into one). No section, as for every centre beyond the axis before the lemon folded.
                let barely_beyond = |p: Vec3| {
                    classify(
                        plane.direction(p - frame.origin()).x,
                        MIN_FEATURE_FACTOR * LINEAR_RESOLUTION,
                    ) == Comparison::Within
                };
                if beyond_axis && (barely_beyond(left_point) || barely_beyond(right_point)) {
                    return no_section;
                }
                let s2 = plane.direction(shoulder);
                let beta = atan2(s2.y, s2.x);
                let axis_frame = Frame::new(frame.origin() + frame.z() * h, frame.z(), frame.x())
                    .expect("x of the frame of the edge is perpendicular to its axis");
                // A centre off the axis lies beyond the linear resolution of it (decided above), so the major radius
                // of the torus is not rounding noise.
                let surface = if on_axis {
                    Surface::Sphere(Sphere::new(
                        Frame::new(centre, frame.z(), frame.x())
                            .expect("x of the frame of the edge is perpendicular to its axis"),
                        radius,
                    ))
                } else {
                    Surface::Torus(Torus::new(axis_frame, rho, radius))
                };
                (surface, beta)
            }
        };
        let blended = Blended {
            surface,
            normal_reversed: false,
            symmetry: Some(symmetry),
            t_ref: t0,
            contact_ref: [
                contact_point(left_surface, left_point, e_point, v_left),
                contact_point(right_surface, right_point, e_point, v_right),
            ],
            supports: [left_surface.clone(), right_surface.clone()],
            centre,
            shoulder,
            shape: CrossShape::Arc { radius },
            map: match symmetry {
                Symmetry::Translation(_) => PlaceMap::Swapped,
                Symmetry::Rotation(_) => PlaceMap::Scaled {
                    along: 1.0,
                    across: 1.0,
                    shift: beta,
                },
            },
            beta,
        };
        Ok(Ok(blended.facing_decided(t0, t1)))
    }

    /// The folded chord of a chamfer, from its cross section at t0 ([`ChordSection`]), between the surfaces of its
    /// supports. M is the middle of the contact points and X the unit direction from the left to the right one, so that
    /// the cross section is S = M + v · X with v_left = −ℓ/2 and v_right = ℓ/2 for the distance ℓ of the contact
    /// points; e is the unit normal of the chord away from the centre, which is not M − C for different offsets.
    ///
    /// | Symmetry | Chord | Surface | (u, v) on the surface |
    /// |---|---|---|---|
    /// | Translation | | plane, frame (M − t0·d, d × X, d) | (u, v) |
    /// | Rotation | X_ρ ≠ 0, X_h ≠ 0 | cone, frame (o + h(M)·z, η·z, x), radius ρ(M), half angle α | (η·u, ε·v) |
    /// | Rotation | X_ρ = 0 | cylinder, frame (o + h(M)·z, z, x), radius ρ(M) | (u, X_h·v) |
    /// | Rotation | X_h = 0 | plane, frame (o + h(M)·z, z, x) | (ρ(M) + X_ρ·v) · (cos u, sin u) |
    ///
    /// with ε the sign of X_ρ, η that of ε·X_h and α = atan2(\|X_ρ\|, \|X_h\|).
    ///
    /// Deviation: v = 0 lies in the middle of the contact points, not at the point nearest to the edge. For different
    /// offsets the two differ, and the middle keeps the place of the contact points symmetric and independent of how
    /// the supports open.
    ///
    /// Deviation: whether X_ρ or X_h is zero is decided with a tolerance, not exactly. An exact comparison leaves noise
    /// to choose a cone of half angle π/2 minus rounding with an apex a thousand kilometres off for what is a plane
    /// (two cones of half angle π/4 as supports, turned anywhere in space). Zero is: over the band of length ℓ it
    /// departs from the axis or the radial direction by at most the linear resolution, the rule for directions. The
    /// contact points then lie within half the linear resolution of the surface, below the tolerance of every contact
    /// curve.
    ///
    /// Decision: a contact point within [`ON_AXIS`] of the axis lies on it: the cone has its apex there, the pole of
    /// the contact curve, and a contact point beyond the axis has no section. A chord does not fold over the axis as a
    /// lemon does: the part of a straight line beyond the axis is a second nappe, no continuation of the surface.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at t0 where the centre is not decided: moving a direction of a support by the
    /// angular resolution would move the centre by more than the linear resolution (a blade of material, where the
    /// offsets run almost parallel and meet far off), the chord runs through the centre, or a contact point lies beyond
    /// the axis. [`BlendSurfaceError::TooNarrow`] where the contact points lie closer than [`MIN_CHORD_WIDTH`], also
    /// exactly on each other.
    ///
    /// # Cost
    /// O(1), a few dozen floating-point operations and the surface, no fit.
    fn fold_chord(
        cross: &ChordSection<'_>,
        supports: [&Surface; 2],
        e_point: Vec3,
        t0: f64,
        t1: f64,
    ) -> Result<Blended, BlendSurfaceError> {
        let no_section = Err(BlendSurfaceError::NoSection(t0));
        let [mut cl, mut cr] = cross.feet;
        // About an axis a contact point on it is a pole, and beyond it there is no section.
        if let Symmetry::Rotation(_) = cross.symmetry {
            for foot in [&mut cl, &mut cr] {
                match classify(foot.x, ON_AXIS) {
                    Comparison::Less => return no_section,
                    Comparison::Within => foot.x = 0.0,
                    Comparison::Greater => {}
                }
            }
        }
        let width = (cr - cl).length();
        match classify(width, MIN_CHORD_WIDTH) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Err(BlendSurfaceError::TooNarrow(t0)),
        }
        // The centre moves by reach · δ / sin θ when a direction turns by δ, with θ the angle between the supports at
        // the feet. A centre that moves by more than the linear resolution under the angular resolution is noise.
        let (Some(to_left), Some(to_right)) = ((cross.centre - cl).normalized(), (cross.centre - cr).normalized())
        else {
            return no_section;
        };
        let reach = (cross.centre - cross.edge_point).length();
        let leverage = reach * ANGULAR_RESOLUTION;
        if classify(leverage, LINEAR_RESOLUTION * to_left.cross(to_right).abs()) == Comparison::Greater {
            return no_section;
        }
        let middle = (cl + cr) * 0.5;
        let x = (cr - cl) * (1.0 / width);
        // The side of the chord away from the centre; with the centre on the chord there is none. Beyond a support the
        // centre crosses the chord (edge, feet and centre lie on a circle with the diameter from the edge to the centre,
        // and the centre passes a foot on it), so there the side towards the edge says the same: the feet then lie on
        // their supports ([`BlendSection::Chamfer`]).
        let normal = x.perpendicular();
        let inside = cross
            .offsets
            .iter()
            .all(|&offset| classify(offset, LINEAR_RESOLUTION) == Comparison::Greater);
        let side = if inside {
            middle - cross.centre
        } else {
            cross.edge_point - middle
        };
        let away = match classify(normal.dot(side), LINEAR_RESOLUTION) {
            Comparison::Greater => normal,
            Comparison::Less => -normal,
            Comparison::Within => return no_section,
        };
        let half = width / 2.0;
        let plane = cross.plane;
        let (mut along, mut shoulder) = (plane.vector(x), plane.vector(away));
        let (mid, centre) = (plane.point(middle), plane.point(cross.centre));
        assert!(
            compare_exact(
                along.dot(shoulder.cross(cross.tangent)),
                0.0,
                "the direction of the chord is parallel to e × T: the product is ±1, far from zero",
            ) == Ordering::Greater,
            "the left support of a blend lies at negative place on the cross section, the right one at positive: the \
             chord runs from {cl:?} to {cr:?} in the plane of the cross section"
        );
        let mut range = (
            -half * (1.0 + 2.0 * CHORD_RANGE_MARGIN),
            half * (1.0 + 2.0 * CHORD_RANGE_MARGIN),
        );
        let (surface, map) = match cross.symmetry {
            Symmetry::Translation(d) => {
                let frame = Frame::new(mid - d * t0, d.cross(along), d)
                    .expect("the chord lies in the plane perpendicular to the edge");
                (Surface::Plane(Plane::new(frame)), PlaceMap::Same)
            }
            Symmetry::Rotation(frame) => {
                let (rho, h) = (middle.x, middle.y);
                // Both contact points on the axis: a chord along it, no surface.
                if classify(rho, ON_AXIS) != Comparison::Greater {
                    return no_section;
                }
                let at_height = frame.origin() + frame.z() * h;
                let axis_frame = |z: Vec3| {
                    Frame::new(at_height, z, frame.x())
                        .expect("x of the frame of the edge is perpendicular to its axis")
                };
                // The sign of a component of a unit vector decided not to be zero.
                let sign = |c: f64| match compare_exact(c, 0.0, "a component of a direction, decided not to be zero") {
                    Ordering::Greater => 1.0,
                    Ordering::Less | Ordering::Equal => -1.0,
                };
                // The place where the radius ρ(M) + X_ρ · v reaches the axis bounds the range of v on that side.
                let mut stop_at = |v: f64, x_rho: f64| {
                    range = match compare_exact(x_rho, 0.0, "the sign of a component decided not to be zero") {
                        Ordering::Greater => (
                            larger_exact(range.0, v, "an end of the range and the apex, which bounds it"),
                            range.1,
                        ),
                        Ordering::Less | Ordering::Equal => (
                            range.0,
                            smaller_exact(range.1, v, "an end of the range and the apex, which bounds it"),
                        ),
                    };
                };
                if x.is_parallel_within(Vec2::X, width, LINEAR_RESOLUTION) {
                    let across = sign(x.x);
                    along = frame.radial(t0) * across;
                    shoulder = frame.z() * sign(away.y);
                    stop_at(-rho / across, across);
                    (
                        Surface::Plane(Plane::new(axis_frame(frame.z()))),
                        PlaceMap::Polar { rho, across },
                    )
                } else if x.is_parallel_within(Vec2::Y, width, LINEAR_RESOLUTION) {
                    let across = sign(x.y);
                    along = frame.z() * across;
                    shoulder = frame.radial(t0) * sign(away.x);
                    let map = PlaceMap::Scaled {
                        along: 1.0,
                        across,
                        shift: 0.0,
                    };
                    (Surface::Cylinder(Cylinder::new(axis_frame(frame.z()), rho)), map)
                } else {
                    let epsilon = sign(x.x);
                    let eta = sign(epsilon * x.y);
                    let cone = Cone::new(axis_frame(frame.z() * eta), rho, atan2(x.x.abs(), x.y.abs()));
                    stop_at(epsilon * cone.apex_v(), x.x);
                    let map = PlaceMap::Scaled {
                        along: eta,
                        across: epsilon,
                        shift: 0.0,
                    };
                    (Surface::Cone(cone), map)
                }
            }
        };
        let blended = Blended {
            surface,
            normal_reversed: false,
            symmetry: Some(cross.symmetry),
            t_ref: t0,
            contact_ref: [
                contact_point(supports[0], plane.point(cl), e_point, -half),
                contact_point(supports[1], plane.point(cr), e_point, half),
            ],
            supports: [supports[0].clone(), supports[1].clone()],
            centre,
            shoulder,
            shape: CrossShape::Chord {
                offsets: cross.offsets,
                middle: mid,
                along,
                range,
            },
            map,
            beta: 0.0,
        };
        Ok(blended.facing_decided(t0, t1))
    }

    /// Whether the surface keeps its shape under the motion of `symmetry`. A plane and a cylinder keep it under a
    /// translation along a line on them (a line in a plane, a generator of a cylinder); a plane, a cylinder, a cone and
    /// a sphere under a rotation about the axis of a circle on them (a circle on a plane lies perpendicular to its
    /// normal, on the others it is a circle of latitude); a torus if the centre of the circle lies nearer to the axis
    /// of the torus than min(r, |R|), so that it is a circle of latitude and not a meridian or a circle of Villarceau.
    ///
    /// Deviation: an extrusion along a generator keeps its shape too, but the cross section on it needs the Newton of
    /// the procedural blend surface, so it counts as not keeping it until that exists.
    ///
    /// # Preconditions
    /// The edge the symmetry comes from lies on the surface.
    pub fn invariant_under(&self, symmetry: &Symmetry) -> bool {
        match (self, symmetry) {
            (Surface::Plane(_) | Surface::Cylinder(_), Symmetry::Translation(_)) => true,
            (
                Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_),
                Symmetry::Rotation(_),
            ) => true,
            (Surface::Torus(torus), Symmetry::Rotation(frame)) => {
                let d = frame.origin() - torus.frame().origin();
                let off_axis = d.perpendicular_to(torus.frame().z()).length();
                let bound = smaller_exact(
                    torus.minor(),
                    torus.major().abs(),
                    "stored radii of the torus, the smaller of which bounds; a tie changes nothing",
                );
                // Where the measurement does not decide, the surface counts as not keeping its shape: the blend then
                // does not fold, and the procedural blend surface holds for every support.
                match compare_with_tolerance(off_axis, bound - off_axis, LINEAR_RESOLUTION) {
                    Comparison::Less => true,
                    Comparison::Within | Comparison::Greater => false,
                }
            }
            (Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_), Symmetry::Translation(_))
            | (
                Surface::Nurbs(_)
                | Surface::Extrusion(_)
                | Surface::Blend(_)
                | Surface::Sweep(_)
                | Surface::Loft(_)
                | Surface::GuidedLoft(_),
                _,
            ) => false,
        }
    }
}

/// The support in the plane of the cross section: a line from its normal at E for a plane, a cylinder about the axis
/// of a rotation and a cone; a circle for a cylinder along a translation, a sphere and a torus. Empty for a pair the
/// folding does not take.
fn cross_section(surface: &Surface, symmetry: &Symmetry, plane: &CrossPlane, e: Vec3) -> Option<Section2> {
    let line_at_e = || {
        let uv = surface.uv_of(e, Vec2::ZERO)?;
        let n = plane.direction(surface.normal(uv.x, uv.y)).normalized()?;
        Some(Section2::Line {
            n,
            c: n.dot(plane.coordinates(e)),
        })
    };
    match (surface, symmetry) {
        (Surface::Plane(_), _) | (Surface::Cylinder(_) | Surface::Cone(_), Symmetry::Rotation(_)) => line_at_e(),
        (Surface::Cylinder(c), Symmetry::Translation(_)) => Some(Section2::Circle {
            centre: plane.coordinates(c.frame().origin()),
            radius: c.radius(),
            outward: c.frame().sigma(),
        }),
        (Surface::Sphere(s), Symmetry::Rotation(_)) => Some(Section2::Circle {
            centre: plane.coordinates(s.frame().origin()),
            radius: s.radius(),
            outward: s.frame().sigma(),
        }),
        (Surface::Torus(t), Symmetry::Rotation(_)) => {
            let off = (e - t.frame().origin()).perpendicular_to(t.frame().z()).normalized()?;
            Some(Section2::Circle {
                centre: plane.coordinates(t.frame().origin() + off * t.major()),
                radius: t.minor(),
                outward: t.frame().sigma(),
            })
        }
        _ => None,
    }
}

/// The contact point at `position` on `support`, its parameters unrolled next to those of the edge point `e`.
fn contact_point(support: &Surface, position: Vec3, e: Vec3, v: f64) -> ContactPoint {
    let near = support.uv_of(e, Vec2::ZERO).unwrap_or(Vec2::ZERO);
    ContactPoint {
        position,
        uv: support
            .uv_of(position, near)
            .expect("a folded blend has analytic supports"),
        v,
    }
}

impl Blended {
    /// The length of the blended edge `edge` over [t0, t1] as the blend reads it: for a blend surface along its course,
    /// continued beyond the data of the curve of the edge ([`BlendSurface::edge_length`]); for a folded one, whose
    /// edge goes on as it is, along the curve.
    ///
    /// # Preconditions
    /// `edge` is the edge the blend was built along; [t0, t1] lies in its domain as the blend reads it.
    ///
    /// # Errors
    /// As for [`CurveEval::length`].
    ///
    /// # Cost
    /// That of [`CurveEval::length`].
    pub fn edge_length(&self, edge: &Curve, t0: f64, t1: f64) -> Result<f64, SolveError> {
        match &self.surface {
            Surface::Blend(b) => b.edge_length(t0, t1),
            _ => edge.length(t0, t1),
        }
    }

    /// The point of the blended edge `edge` at u as the blend reads it: for a blend surface on its course, continued
    /// beyond the data of the curve of the edge ([`BlendSurface::edge_derivatives`]), placed as the surface is; for a
    /// folded one, whose edge goes on as it is, on the curve.
    ///
    /// Addition: where a parameter comes from the blend (e.g. its cross section through a point, which may lie on the
    /// continuation of the edge), the edge is read where the blend reads it; the curve of the edge ends with its data.
    ///
    /// # Preconditions
    /// `edge` is the edge the blend was built along; u lies in its domain as the blend reads it.
    ///
    /// # Cost
    /// One evaluation of the curve or of the piece of the continuation that holds u.
    pub fn edge_point(&self, edge: &Curve, u: f64) -> Vec3 {
        match &self.surface {
            Surface::Blend(b) => b.placement().apply_point(b.edge_derivatives(u, 0).at(0)),
            _ => edge.eval(u),
        }
    }

    /// The first derivative of the blended edge `edge` at u as the blend reads it, as for [`Blended::edge_point`]: for
    /// a blend surface on its course, continued beyond the data of the curve of the edge, turned as the surface is; for
    /// a folded one, whose edge goes on as it is, of the curve.
    ///
    /// # Preconditions
    /// `edge` is the edge the blend was built along; u lies in its domain as the blend reads it.
    ///
    /// # Cost
    /// One evaluation of the curve or of the piece of the continuation that holds u.
    pub fn edge_derivative(&self, edge: &Curve, u: f64) -> Vec3 {
        match &self.surface {
            Surface::Blend(b) => b.placement().apply_vector(b.edge_derivatives(u, 1).at(1)),
            _ => edge.derivative(u),
        }
    }

    /// The blend with `normal_reversed` decided from the normal of its surface at the shoulder point against e, its
    /// steps drawn over [t0, t1].
    fn facing_decided(mut self, t0: f64, t1: f64) -> Blended {
        Trace::step(Module::Geometry, "fold.surface", || {
            (self.surface.to_string(), self.drawn_band(t0, t1))
        });
        let s = self.on_surface(t0, 0.0);
        self.normal_reversed = compare_exact(
            self.surface.normal(s.x, s.y).dot(self.shoulder),
            0.0,
            "the normal of the surface at the shoulder point is parallel to the shoulder direction: the product is ±1, \
             far from zero",
        ) == Ordering::Less;
        Trace::step(Module::Geometry, "fold.facing", || {
            let point = match self.shape {
                CrossShape::Arc { radius } => self.centre + self.shoulder * radius,
                CrossShape::Chord { middle, .. } => middle,
            };
            let normal = self.surface.normal(s.x, s.y);
            (
                format!(
                    "normal {normal:?}, away from the centre {:?}: reversed {}",
                    self.shoulder, self.normal_reversed
                ),
                vec![
                    line("shoulder", vec![self.centre, point]),
                    line("normal", vec![point, point + normal * self.size()]),
                ],
            )
        });
        self
    }

    /// What a step draws of the blend over [t0, t1]: the path of the centre, the contact curves and the cross section
    /// at stations along it.
    fn drawn_band(&self, t0: f64, t1: f64) -> Vec<Arc<dyn TraceValue>> {
        let (v0, v1) = self.contact_places();
        let along = || stations(t0, t1, DRAWN_CHORDS);
        let mut values = vec![line("centre.path", along().map(|u| self.centre_at(u)).collect())];
        for side in [SupportSide::Left, SupportSide::Right] {
            let contact = along().filter_map(|u| self.contact_at(side, u).ok()).collect();
            values.push(line("contact", contact));
        }
        for u in stations(t0, t1, DRAWN_STATIONS) {
            values.push(curve_line("ball", &self.cross_curve(u), v0, v1));
        }
        values
    }

    /// The blend that does not fold, on `surface`: not reversed, without symmetry, its reference the cross section at
    /// the start of the edge.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] if there is no cross section at the start of the edge.
    pub fn new(surface: BlendSurface) -> Result<Blended, BlendSurfaceError> {
        let (t0, _) = surface.range();
        let c = surface.section_at(t0)?;
        let supports = [SupportSide::Left, SupportSide::Right].map(|side| {
            let s = surface.support(side).surface();
            s.clone()
        });
        let radius = (c.contacts[0].position - c.ball).length();
        let shape = if surface.is_chord() {
            let offsets = [SupportSide::Left, SupportSide::Right]
                .map(|side| (c.contacts[side.index()].position - c.ball).length());
            CrossShape::Chord {
                offsets,
                middle: c.centre,
                along: c.x,
                range: (-CHORD_PLACE_REACH, CHORD_PLACE_REACH),
            }
        } else {
            CrossShape::Arc { radius }
        };
        let shoulder = if surface.is_chord() {
            c.y
        } else {
            c.x.normalized().expect("the circle of a cross section has a radius")
        };
        Ok(Blended {
            surface: Surface::Blend(Arc::new(surface)),
            normal_reversed: false,
            symmetry: None,
            t_ref: t0,
            contact_ref: c.contacts,
            supports,
            centre: c.ball,
            shoulder,
            shape,
            map: PlaceMap::Same,
            beta: 0.0,
        })
    }

    /// The blend over the window [w0, w1] of u: a blend surface extended to it ([`BlendSurface::extended`]), as far as
    /// its cross sections reach, the same surface with the same bits wherever it had data before; a folded blend as it
    /// is, whose analytic surface reaches along the whole edge. Everything else stays: the reference and the contact
    /// points there lie on the core of the fit, which the extension keeps.
    ///
    /// # Preconditions
    /// Those of [`BlendSurface::extended`]: w0 ≤ w1, both finite.
    ///
    /// # Cost
    /// That of [`BlendSurface::extended`]; O(1) folded.
    pub fn extended(&self, w0: f64, w1: f64) -> Blended {
        match &self.surface {
            Surface::Blend(b) => Blended {
                surface: Surface::Blend(Arc::new(b.extended(w0, w1))),
                ..self.clone()
            },
            _ => self.clone(),
        }
    }

    /// The blend surface of a blend that does not fold.
    fn procedural(&self) -> Option<&BlendSurface> {
        match &self.surface {
            Surface::Blend(b) => Some(b),
            _ => None,
        }
    }

    /// The symmetry of a folded blend.
    ///
    /// # Preconditions
    /// The blend is folded; the methods that call it serve the operations that resolve folded blends in closed form.
    fn folded(&self) -> Symmetry {
        self.symmetry
            .expect("only a folded blend has a symmetry, a closed form along the edge")
    }

    /// The radius of the circle of the cross section at the reference; empty for a chord, which has none
    /// ([`Blended::size`]).
    ///
    /// # Returns
    /// The radius; on a blend surface the one at the reference. Empty for a chord.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |normal| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, normal, Vec3::X).expect("a frame")));
    /// let (front, top) = (plane(-Vec3::Y), plane(Vec3::Z));
    /// let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let fold = |section: BlendSection| {
    ///     Surface::blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         0.0,
    ///         5.0,
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///     )
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// let round = fold(BlendSection::Circular(Law::Constant(1.0)));
    /// assert_eq!(round.radius(), Some(1.0));
    /// assert_eq!(chord.radius(), None);
    /// ```
    pub fn radius(&self) -> Option<f64> {
        match self.shape {
            CrossShape::Arc { radius } => Some(radius),
            CrossShape::Chord { .. } => None,
        }
    }

    /// The size of the cross section at the reference, the lever of a deviation of its direction: the radius, or the
    /// larger offset of a chamfer.
    ///
    /// Addition: what the questions of the operation about the reach of a cross section measure with, for every kind.
    ///
    /// # Returns
    /// A length, positive.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |normal| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, normal, Vec3::X).expect("a frame")));
    /// let (front, top) = (plane(-Vec3::Y), plane(Vec3::Z));
    /// let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let fold = |section: BlendSection| {
    ///     Surface::blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         0.0,
    ///         5.0,
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///     )
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// assert_eq!(chord.size(), 1.0);
    /// ```
    pub fn size(&self) -> f64 {
        match self.shape {
            CrossShape::Arc { radius } => radius,
            CrossShape::Chord { offsets, .. } => larger_exact(
                offsets[0],
                offsets[1],
                "stored sizes of the cross section, the larger of which is its lever; a tie changes nothing",
            ),
        }
    }

    /// The places on the cross section of the contact points left and right, v_left < 0 < v_right; the face of the
    /// blend is the strip between them.
    ///
    /// Addition: the same along the whole folded blend.
    pub fn contact_places(&self) -> (f64, f64) {
        (self.contact_ref[0].v, self.contact_ref[1].v)
    }

    /// The range of the place v that surely holds the band, whatever the question about the cross section: a whole turn
    /// (−π, π) on a circle; on a chord the band and [`CHORD_RANGE_MARGIN`] of its width on each side, ended where the
    /// radius reaches the axis of a rotation, the apex of a cone or the centre of a ring, beyond which the surface does
    /// not go.
    ///
    /// Addition: what a caller passes for the range of v without knowing the kind of the cross section.
    ///
    /// # Returns
    /// The range (lo, hi) of v, holding [`Blended::contact_places`].
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |normal| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, normal, Vec3::X).expect("a frame")));
    /// let (front, top) = (plane(-Vec3::Y), plane(Vec3::Z));
    /// let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let fold = |section: BlendSection| {
    ///     Surface::blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         0.0,
    ///         5.0,
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///     )
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// let round = fold(BlendSection::Circular(Law::Constant(1.0)));
    /// assert_eq!(round.section_range(), (-std::f64::consts::PI, std::f64::consts::PI));
    /// let (lo, hi) = chord.section_range();
    /// let (v_left, v_right) = chord.contact_places();
    /// assert!(lo < v_left && v_right < hi);
    /// ```
    pub fn section_range(&self) -> (f64, f64) {
        match self.shape {
            CrossShape::Arc { .. } => (-PI, PI),
            CrossShape::Chord { range, .. } => range,
        }
    }

    /// The signed distance of `x` beyond the cross section at u, away from the centre: on a circle the distance from
    /// the centre less the radius, on a chord the distance from the line of the chord along its normal away from the
    /// centre. Positive where `x` lies beyond the sheet, seen from the centre, negative on the side of the centre. On a
    /// blend surface the cross section of the exact solve at u, without one the one at the reference.
    ///
    /// Addition: which side of the sheet a point lies on, in the cross section, for every kind.
    ///
    /// # Parameters
    /// - `x`: the point, anywhere in space.
    /// - `u`: the parameter of the cross section, usually [`Blended::section_through`] `x`.
    /// - `centre`: [`Blended::centre_at`] at u, which the caller of a sector of the cross section holds anyway.
    /// - `left`: the contact point on the left at u ([`Blended::contact_at`]), likewise.
    ///
    /// # Returns
    /// The signed distance, in model units.
    ///
    /// # Cost
    /// O(1): no evaluation of a surface; a chord one motion.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{
    ///     BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide, Plane, SupportSide, Surface,
    /// };
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |normal| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, normal, Vec3::X).expect("a frame")));
    /// let (front, top) = (plane(-Vec3::Y), plane(Vec3::Z));
    /// let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let fold = |section: BlendSection| {
    ///     Surface::blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         0.0,
    ///         5.0,
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///     )
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// // The edge itself lies beyond the chord, on the corner the chamfer takes off.
    /// let (centre, left) = (chord.centre_at(2.0), chord.contact_at(SupportSide::Left, 2.0).expect("a plane"));
    /// assert!(chord.beyond_section(Vec3::new(2.0, 0.0, 0.0), 2.0, centre, left) > 0.0);
    /// assert!(chord.beyond_section(centre, 2.0, centre, left) < 0.0);
    /// ```
    pub fn beyond_section(&self, x: Vec3, u: f64, centre: Vec3, left: Vec3) -> f64 {
        match self.shape {
            CrossShape::Arc { .. } => (x - centre).length() - (left - centre).length(),
            CrossShape::Chord { middle, .. } => match self.procedural() {
                Some(b) => {
                    let line = b.circle(u);
                    (x - line.centre).dot(line.y)
                }
                None => {
                    let motion = self.folded().motion(u - self.t_ref);
                    (x - motion.apply_point(middle)).dot(motion.apply_vector(self.shoulder))
                }
            },
        }
    }

    /// By how much the place v on this cross section grows per place on the cross section of `other` where the two
    /// share one: 1 on circles, whose place is an angle; on a chord the width between the contact places over that of
    /// `other`, since a chord that folds measures its place as a length and a procedural one from −1 to 1.
    ///
    /// Addition: what a cross curve shared by two pieces of a chain needs to be a line of both surfaces.
    ///
    /// # Parameters
    /// - `other`: the blend the shared curve was made from, whose place is the parameter of that curve.
    ///
    /// # Returns
    /// The factor, positive.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |n: Vec3| {
    ///     Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, n, n.any_perpendicular()).expect("frame")))
    /// };
    /// let (front, top) = (plane(-Vec3::Y), plane(Vec3::Z));
    /// let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let blend = |section: BlendSection, folds: bool| {
    ///     Surface::blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         0.0,
    ///         5.0,
    ///         folds,
    ///         BlendStart::Edge([
    ///             front.uv_of(Vec3::ZERO, Vec2::ZERO).expect("a plane"),
    ///             top.uv_of(Vec3::ZERO, Vec2::ZERO).expect("a plane"),
    ///         ]),
    ///     )
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chamfer = || BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0));
    /// let (folded, procedural) = (blend(chamfer(), true), blend(chamfer(), false));
    /// assert!((folded.place_scale_from(&procedural) - 2f64.sqrt() / 2.0).abs() < 1e-12);
    /// let round = blend(BlendSection::Circular(Law::Constant(1.0)), true);
    /// assert_eq!(round.place_scale_from(&round), 1.0);
    /// ```
    pub fn place_scale_from(&self, other: &Blended) -> f64 {
        match (self.shape, other.shape) {
            (CrossShape::Chord { .. }, CrossShape::Chord { .. }) => {
                let (own, theirs) = (self.contact_places(), other.contact_places());
                (own.1 - own.0) / (theirs.1 - theirs.0)
            }
            _ => 1.0,
        }
    }

    /// Whether the cross section touches its supports tangentially at the contact points: true for a circle; a chord
    /// crosses them at an angle, so the sheet cuts a support transversally along the contact curve.
    ///
    /// Addition: the answer of the cross section instead of the assumption that a blend touches its supports.
    ///
    /// # Returns
    /// True for a circle, false for a chord.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |normal| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, normal, Vec3::X).expect("a frame")));
    /// let (front, top) = (plane(-Vec3::Y), plane(Vec3::Z));
    /// let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let fold = |section: BlendSection| {
    ///     Surface::blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         0.0,
    ///         5.0,
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///     )
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// let round = fold(BlendSection::Circular(Law::Constant(1.0)));
    /// assert!(round.contacts_tangential());
    /// assert!(!chord.contacts_tangential());
    /// ```
    pub fn contacts_tangential(&self) -> bool {
        matches!(self.shape, CrossShape::Arc { .. })
    }

    /// Whether the contact curves become smooth edges of the result: they are where the cross section touches its
    /// supports ([`Blended::contacts_tangential`]), and sharp where it crosses them.
    ///
    /// Addition: the flag of the edges that follow from the cross section, which a later round reads.
    ///
    /// # Returns
    /// True for a circle, false for a chord.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |normal| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, normal, Vec3::X).expect("a frame")));
    /// let (front, top) = (plane(-Vec3::Y), plane(Vec3::Z));
    /// let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let fold = |section: BlendSection| {
    ///     Surface::blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         0.0,
    ///         5.0,
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///     )
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// let round = fold(BlendSection::Circular(Law::Constant(1.0)));
    /// assert!(round.edges_smooth());
    /// assert!(!chord.edges_smooth());
    /// ```
    pub fn edges_smooth(&self) -> bool {
        self.contacts_tangential()
    }

    /// The parameters on `surface` of the place (u, v) of the blend: (v, −u) on the cylinder of a circle, (u, v + β) on
    /// its torus and sphere; for a chord (u, v) on the plane of a translation, (η·u, ε·v) on a cone, (u, ±v) on a
    /// cylinder, and on the plane of a ring (ρ(M) ± v) · (cos u, sin u).
    ///
    /// Addition: the map the curves on the blend are built from, for callers that place points on it.
    pub fn on_surface(&self, u: f64, v: f64) -> Vec2 {
        match self.map {
            PlaceMap::Same => Vec2::new(u, v),
            PlaceMap::Swapped => Vec2::new(v, -u),
            PlaceMap::Scaled { along, across, shift } => Vec2::new(along * u, across * v + shift),
            PlaceMap::Polar { rho, across } => Vec2::new(cos(u), sin(u)) * (rho + across * v),
        }
    }

    /// The box in the parameters of `surface` that holds the places over `us` and `vs`: of the four corners under
    /// [`Blended::on_surface`], and on the ring of a chord about an axis, whose map is not affine, also of its outer
    /// arc.
    ///
    /// Addition: the region of a search on the blend, one place for what its corners do not show.
    ///
    /// # Parameters
    /// - `us`: the range of u.
    /// - `vs`: the range of the place v on the cross section.
    ///
    /// # Returns
    /// The box of the surface parameters.
    ///
    /// # Preconditions
    /// `us` and `vs` ascend.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |normal| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, normal, Vec3::X).expect("a frame")));
    /// let (front, top) = (plane(-Vec3::Y), plane(Vec3::Z));
    /// let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let fold = |section: BlendSection| {
    ///     Surface::blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         0.0,
    ///         5.0,
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///     )
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// let region = chord.surface_region((1.0, 2.0), (-0.5, 0.5));
    /// assert_eq!((region.min, region.max), (Vec2::new(1.0, -0.5), Vec2::new(2.0, 0.5)));
    /// ```
    pub fn surface_region(&self, us: (f64, f64), vs: (f64, f64)) -> Box2 {
        let ((u0, u1), (v0, v1)) = (us, vs);
        let corners = Box2::from_points([
            self.on_surface(u0, v0),
            self.on_surface(u0, v1),
            self.on_surface(u1, v0),
            self.on_surface(u1, v1),
        ]);
        let PlaceMap::Polar { rho, across } = self.map else {
            return corners;
        };
        // On the inner arc the extremes along an axis lie at its ends, the corners; on the outer arc they may lie
        // inside.
        let outer = larger_exact(
            rho + across * v0,
            rho + across * v1,
            "radii of the two arcs, the larger of which is the outer one; a tie changes nothing",
        );
        match classify(outer, ON_AXIS) {
            Comparison::Greater => {
                let arc = Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), outer);
                corners.union(&arc.bounding_box(u0, u1))
            }
            Comparison::Less | Comparison::Within => corners,
        }
    }

    /// The place (u, v) of the blend of the point `p` on its surface, the inverse of [`Blended::on_surface`]: u
    /// unrolled next to `near_u` where the surface is periodic along the edge; v in (−π, π] about the shoulder point on
    /// a circle, the distance from the middle along a chord, which does not roll over.
    ///
    /// Addition: whether a point of an intersection with the blend lies between its contact curves, v_left < v <
    /// v_right.
    ///
    /// # Preconditions
    /// `p` lies on the surface.
    pub fn place(&self, p: Vec3, near_u: f64) -> Vec2 {
        let near = self.on_surface(near_u, 0.0);
        let s = self
            .surface
            .uv_of(p, near)
            .expect("a folded blend has an analytic surface");
        let (u, v) = match self.map {
            PlaceMap::Same => (s.x, s.y),
            PlaceMap::Swapped => (-s.y, s.x),
            PlaceMap::Scaled { along, across, shift } => (along * s.x, across * (s.y - shift)),
            PlaceMap::Polar { .. } => self.place_on_ring(s, near_u),
        };
        Vec2::new(u, self.rolled(v))
    }

    /// The place (u, v) of the blend at the parameters `s` of its surface, the inverse of [`Blended::on_surface`]: u
    /// unrolled next to `near_u` where the surface is periodic along the edge; v in (−π, π] about the shoulder point on
    /// a circle, the distance from the middle along a chord, which does not roll over.
    ///
    /// Addition: where a point of an intersection with the blend lies relative to its contact and cross curves, without
    /// inverting the surface.
    pub fn place_of(&self, s: Vec2, near_u: f64) -> Vec2 {
        let (u, v) = match self.map {
            PlaceMap::Same => match self.surface.periods().0 {
                Some(p) => (unroll(s.x, near_u, p), s.y),
                None => (s.x, s.y),
            },
            PlaceMap::Swapped => (-s.y, s.x),
            PlaceMap::Scaled { along, across, shift } => (unroll(along * s.x, near_u, TAU), across * (s.y - shift)),
            PlaceMap::Polar { .. } => self.place_on_ring(s, near_u),
        };
        Vec2::new(u, self.rolled(v))
    }

    /// The place (u, v) of the point at `s` in the coordinates of the plane of a ring ([`PlaceMap::Polar`]), u unrolled
    /// next to `near_u`.
    ///
    /// # Preconditions
    /// The blend is such a ring, and `s` is not its centre, where every u is the same point.
    fn place_on_ring(&self, s: Vec2, near_u: f64) -> (f64, f64) {
        let PlaceMap::Polar { rho, across } = self.map else {
            unreachable!(
                "only the plane of a chord about an axis has polar places, got {:?}",
                self.map
            )
        };
        (unroll(atan2(s.y, s.x), near_u, TAU), across * (s.length() - rho))
    }

    /// The range of the place v over the box `region` in the parameters of the surface, unrolled next to `near_u`: the
    /// hull of its corners under [`Blended::place_of`]; on the plane of a ring, whose place v is the radius, the
    /// nearest and the farthest point of the box from its centre, which its corners do not show where the box holds the
    /// centre or reaches around it.
    ///
    /// Addition: how wide a box of curves on the blend is across it, for the region of a cut.
    ///
    /// # Returns
    /// The range (lo, hi) of v.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, BlendStart, BlendSupport, Curve, Frame, Law, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let plane = |normal| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, normal, Vec3::X).expect("a frame")));
    /// let chord = Surface::blend(
    ///     &BlendSupport::Surface(plane(-Vec3::Y), NormalSide::Negative),
    ///     &BlendSupport::Surface(plane(Vec3::Z), NormalSide::Negative),
    ///     &Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0))),
    ///     &Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
    ///     0.0,
    ///     5.0,
    ///     true,
    ///     BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    /// )
    /// .expect("fits");
    /// let region = Box2::new(Vec2::new(0.0, -0.5), Vec2::new(1.0, 0.25));
    /// assert_eq!(chord.places_across(region, 0.5), (-0.5, 0.25));
    /// ```
    pub fn places_across(&self, region: Box2, near_u: f64) -> (f64, f64) {
        if let PlaceMap::Polar { rho, across } = self.map {
            let nearest = Vec2::new(
                clamp_exact(
                    0.0,
                    region.min.x,
                    region.max.x,
                    "the centre of a ring into a box of its curves",
                ),
                clamp_exact(
                    0.0,
                    region.min.y,
                    region.max.y,
                    "the centre of a ring into a box of its curves",
                ),
            );
            let farthest = largest_exact(
                [
                    region.min,
                    region.max,
                    Vec2::new(region.min.x, region.max.y),
                    Vec2::new(region.max.x, region.min.y),
                ]
                .map(|s| s.length()),
                0.0,
                "distances of the corners of a box from a point, of which the largest bounds it",
            );
            let ends = [across * (nearest.length() - rho), across * (farthest - rho)];
            return Range::hull(ends).expect("two ends").ends();
        }
        let across = [
            region.min,
            region.max,
            Vec2::new(region.min.x, region.max.y),
            Vec2::new(region.max.x, region.min.y),
        ]
        .map(|s| self.place_of(s, near_u).y);
        Range::hull(across).expect("a box has corners").ends()
    }

    /// The place v as a place of the cross section: on a circle rolled into (−π, π] about the shoulder point; a chord
    /// is not periodic.
    fn rolled(&self, v: f64) -> f64 {
        match self.shape {
            CrossShape::Arc { .. } => unroll(v, 0.0, TAU),
            CrossShape::Chord { .. } => v,
        }
    }

    /// The first u in [u0, u1] at which the band between the contact curves folds over itself (a swallowtail): a point
    /// of its cross section moves backwards against the motion of the cross section, 1 − r · κ · cos θ ≤ 0 for a
    /// constant radius r, κ the curvature of the path of the centre and θ the angle of the point from its principal
    /// normal. At a contact point it is a contact curve that runs backwards and forms a loop on its support; between
    /// them the shoulder of a full round of a tightly curved wall. A blend surface is checked at the knots of its fit
    /// ([`BlendSurface::band_folds`]); a cylinder never folds; a torus or a sphere folds along its whole length where
    /// the band crosses the axis, R + r · cos w < 0 over its arc (R the radius of the path of the centre, w the place
    /// on the circle of the torus), and touches it in a pole where that is 0 within the linear resolution, no fold. A
    /// folded chord never folds: its contact points lie on one side of the axis, and a line between them stays there.
    ///
    /// Addition: the check of the operation for the second self-intersection over the whole band, not only at its
    /// contact curves.
    ///
    /// # Cost
    /// A blend surface: an exact cross section and the first derivatives of its fit per knot. Folded: O(1).
    pub fn band_folds(&self, u0: f64, u1: f64) -> Option<f64> {
        if let Surface::Blend(b) = &self.surface {
            return b.band_folds(u0, u1);
        }
        if let CrossShape::Chord { .. } = self.shape {
            return None;
        }
        let (major, minor) = match (&self.surface, self.symmetry) {
            (_, Some(Symmetry::Translation(_)) | None) => return None,
            (Surface::Torus(t), Some(Symmetry::Rotation(_))) => (t.major(), t.minor()),
            (Surface::Sphere(s), Some(Symmetry::Rotation(_))) => (0.0, s.radius()),
            (other, Some(Symmetry::Rotation(_))) => {
                unreachable!("a blend folded about an axis is a torus or a sphere, got {other:?}")
            }
        };
        let (v_left, v_right) = self.contact_places();
        let reach = Wave::new(major, minor, 0.0).range(v_left + self.beta, v_right + self.beta);
        // Within the linear resolution of the axis the band touches it in a pole, no fold.
        match classify(reach.lo(), LINEAR_RESOLUTION) {
            Comparison::Less => Some(u0),
            Comparison::Within | Comparison::Greater => None,
        }
    }

    /// Where the band of a blend folded about an axis crosses the axis once, between a contact point on the near side
    /// of the axis and one on the far side: the round of a convex arc of radius ρ with a ball of radius r > ρ, whose
    /// centre lies r − ρ beyond the axis, so that the contact curve on the support across the arc runs backwards (a
    /// lemon torus about the axis, or a sphere about a point on it). The band from the near contact point up to the
    /// axis is the part that does not fold; there every cross section meets the axis in one point, the pole of the
    /// surface, which bounds its domain. Empty where the band does not cross the axis, touches it only in a pole
    /// ([`Blended::pole`]), or lies beyond it at both contact points.
    ///
    /// Addition: the place where the operation trims a band that folds ([`Blended::band_folds`]) so that the blends
    /// beside it in its chain meet each other.
    ///
    /// # Returns
    /// The side beyond the axis, the place v of the crossing and the point on the axis.
    ///
    /// # Cost
    /// O(1): two evaluations of the radius along the cross section and one arc cosine.
    pub fn apex(&self) -> Option<BandApex> {
        let (major, minor) = match (&self.surface, self.symmetry) {
            (Surface::Torus(t), Some(Symmetry::Rotation(_))) => (t.major(), t.minor()),
            (Surface::Sphere(s), Some(Symmetry::Rotation(_))) => (0.0, s.radius()),
            _ => return None,
        };
        // The distance from the axis along the cross section, signed: negative beyond it.
        let radial = Wave::new(major, minor, 0.0);
        let (v_left, v_right) = self.contact_places();
        let beyond = [v_left, v_right].map(|v| classify(radial.at(v + self.beta), LINEAR_RESOLUTION));
        let side = match beyond {
            [Comparison::Less, Comparison::Greater] => SupportSide::Left,
            [Comparison::Greater, Comparison::Less] => SupportSide::Right,
            _ => return None,
        };
        // One contact place beyond the linear resolution on either side of the axis: the radius crosses zero twice per
        // turn, once inside the band, whose arc is shorter than a turn.
        let WaveZeros::Two(first, second) = radial.zeros(LINEAR_RESOLUTION) else {
            return None;
        };
        let middle = (v_left + v_right) / 2.0;
        let v = [first, second]
            .map(|w| unroll(w - self.beta, middle, TAU))
            .into_iter()
            .find(|&v| {
                compare_exact(
                    v_left,
                    v,
                    "a zero of the radius against the contact places, which lie off the axis by more than the linear \
                     resolution",
                ) == Ordering::Less
                    && compare_exact(
                        v,
                        v_right,
                        "a zero of the radius against the contact places, which lie off the axis by more than the \
                         linear resolution",
                    ) == Ordering::Less
            })?;
        let s = self.on_surface(self.t_ref, v);
        Some(BandApex {
            side,
            v,
            position: self.surface.eval(s.x, s.y),
        })
    }

    /// The parameter u of the cross section through `p`, a point anywhere off the axis of a rotation: the plane
    /// perpendicular to the edge, or the half plane through the axis; unrolled next to `near_u` for a rotation.
    ///
    /// Addition: where a point lies relative to the ball of the blend, e.g. whether a point of another sheet lies in
    /// it, and where the blend ends at the sphere of a corner.
    ///
    /// For a blend surface the cross section lies in the plane perpendicular to the edge at u: the foot of `p` on the
    /// edge, by Newton from `near_u` to [`CORRECTOR_TARGET`] along the edge, within the range of the blend grown by its
    /// length on both sides, on the course of the edge as the cross sections read it: its curve, and beyond the end of
    /// its data the continuation the surface holds ([`BlendSurface::edge_domain`]), as far as it goes. In closed form
    /// for a folded blend, where that plane is the plane or half plane of the symmetry.
    ///
    /// Decision: the continuation is asked only on a side across whose end of the data the distance of `p` from the
    /// edge still falls, where the foot may lie beyond the data; one Newton searches the data and the course on those
    /// sides, from the same start as over the whole grown range. The data of an intersection end at the end of its
    /// edge, and searching only them failed for every foot beyond (a round along a swept triangle: 125 of 218 searches
    /// against 71 where the curve of the edge went on by itself), which the sewing reads as another answer than a foot
    /// outside the range of the piece. Rejected: the course over the whole grown range for every point, which traces
    /// the continuation at both ends also where the foot lies on the data; the data first and the course after a
    /// failure, a second Newton where the first fails (NotConverged rose further, to 2 078 against 1 303 on main over
    /// the searches that rose); and a range of the data alone with a failure of its own beyond them, another answer
    /// than the one the sewing was built on.
    ///
    /// Where the distance is stationary at an end of the data within the linear resolution, the foot lies up to the
    /// resolution beyond it and the end is that foot, if the distance has a minimum there. Newton, bounded at the end,
    /// cannot converge to it: where it fails, the end is the answer. Before, such a foot 2.25·10⁻⁸ beyond the data of
    /// an edge failed where main, whose curve went on, found it.
    ///
    /// # Errors
    /// For a blend surface [`SectionThroughError::Solve`] with [`SolveError::Singular`] where the edge has no tangent
    /// at `near_u` or at an iterate, and with [`SolveError::NotConverged`] if Newton does not converge from `near_u` to
    /// a foot, e.g. at a point nearer to the centre of curvature of the edge than to the edge, or from a start so far
    /// off that it finds the farthest point of a closed edge; [`SectionThroughError::Ends`] with the reason where the
    /// foot lies beyond an end of the course of the edge within the grown range (beyond the end of its data where the
    /// surface holds no continuation, or where the continuation ends).
    ///
    /// # Cost
    /// Folded O(1); otherwise a few evaluations of the second derivatives of the edge, and where the foot lies beyond
    /// the data the pieces of the continuation up to that end of the grown range, on first use.
    pub fn section_through(&self, p: Vec3, near_u: f64) -> Result<f64, SectionThroughError> {
        if let Some(b) = self.procedural() {
            let q = b.placement().inverse().apply_point(p);
            let (t0, t1) = b.range();
            let grown = (t0 - (t1 - t0), t1 + (t1 - t0));
            let data = b
                .edge()
                .domain(grown.0, grown.1)
                .range
                .expect("the range of a blend surface lies in the domain of its edge");
            // How the distance runs across each end of the data that lies inside the grown range: the derivative of
            // |q − C|² / 2 by the parameter is −(q − C) · C′, so the distance still falls beyond the upper end where
            // (q − C) · C′ is positive there, beyond the lower one where it is negative (Greater: the foot may lie
            // beyond), rises (Less: it lies on this side), or is stationary within the linear resolution times the
            // speed (Within: the end itself is the foot where the distance has a minimum there, which the data hold).
            // None where the end of the data lies at the grown range: nothing beyond it is searched.
            let across = |end: f64, wanted: f64, ahead: bool| {
                let inside = compare_exact(
                    end,
                    wanted,
                    "an end of the data cut to the grown range, the end itself where it lies within",
                ) != Ordering::Equal;
                inside.then(|| {
                    let d = b.edge().derivatives(end, 1);
                    let slope = (q - d.at(0)).dot(d.at(1));
                    classify(if ahead { slope } else { -slope }, LINEAR_RESOLUTION * d.at(1).length())
                })
            };
            let ends = [data.lo(), data.hi()];
            let slopes = [across(data.lo(), grown.0, false), across(data.hi(), grown.1, true)];
            let beyond = slopes.map(|s| s == Some(Comparison::Greater));
            // An end at which the distance is stationary and has a minimum is a foot. Newton, bounded there, cannot
            // reach a root that lies up to the resolution beyond it, where the slope is not yet within its target:
            // where it does not converge, that end is the foot (the one nearer to the start where both are).
            let foot_at_end = || {
                let feet = (0..2).filter(|&k| {
                    slopes[k] == Some(Comparison::Within)
                        && is_minimum_of_distance(&b.edge().derivatives(ends[k], 2), q)
                });
                feet.min_by(|&i, &j| {
                    compare_exact(
                        (ends[i] - near_u).abs(),
                        (ends[j] - near_u).abs(),
                        "distances in the parameter from the same start to two ends; a tie keeps the lower end",
                    )
                })
                .map(|k| ends[k])
            };
            if beyond == [false, false] {
                return foot_on_edge(|t| b.edge().derivatives(t, 2), q, near_u, data).or_else(|e| {
                    match foot_at_end() {
                        Some(end) => Ok(end),
                        None => Err(SectionThroughError::Solve(e)),
                    }
                });
            }
            // The course up to the grown range on each side across whose end of the data the distance falls: the
            // continuation, as far as it goes; the data where the surface holds none.
            let course = b.edge_domain(
                if beyond[0] { grown.0 } else { data.lo() },
                if beyond[1] { grown.1 } else { data.hi() },
            );
            let reach = course.range.expect("the course holds the data of the edge");
            let why = [course.start, course.end];
            return foot_on_edge(|t| b.edge_derivatives(t, 2), q, near_u, reach).or_else(|e| {
                // Where the course ends before the grown range on a side across which the distance falls, the foot
                // may lie beyond that end: the reason, not a failure of Newton.
                match ((0..2).find_map(|k| why[k].filter(|_| beyond[k])), foot_at_end()) {
                    (Some(limit), _) => Err(SectionThroughError::Ends(limit)),
                    (None, Some(end)) => Ok(end),
                    (None, None) => Err(SectionThroughError::Solve(e)),
                }
            });
        }
        // A contact point on the axis of a rotation has no angle about it (the pole where the ball of a sphere touches
        // the end of a rod): the other contact point tells where the cross section lies. From the pole, the place on an
        // arc of a rim came out off by the angle of its reference, and a point beside the arc counted as inside its
        // range.
        let reference = if self.pole(SupportSide::Left).is_some() {
            SupportSide::Right
        } else {
            SupportSide::Left
        };
        let u = self.t_ref + self.folded().shift(self.contact_ref[reference.index()].position, p);
        Ok(match self.folded() {
            Symmetry::Translation(_) => u,
            Symmetry::Rotation(_) => unroll(u, near_u, TAU),
        })
    }

    /// The centre of the cross section at u.
    ///
    /// Addition: where the ball is, e.g. for the centre of a sphere at a corner where three blends meet. A chord has it
    /// too: the point at the offsets from both supports, not on the surface.
    pub fn centre_at(&self, u: f64) -> Vec3 {
        match self.procedural() {
            Some(b) => b
                .section_at(u)
                .map_or(self.centre, |c| b.placement().apply_point(c.ball)),
            None => self.folded().motion(u - self.t_ref).apply_point(self.centre),
        }
    }

    /// The parameters of both contact points of a blend at u on the surfaces of its supports, from which another blend
    /// can start ([`BlendStart::Section`]). Empty where there is no cross section, or on a folded blend whose support
    /// holds no such parameters.
    pub fn start_places(&self, u: f64) -> Option<[Vec2; 2]> {
        match self.procedural() {
            Some(b) => {
                let c = b.section_at(u).ok()?;
                Some(c.contacts.map(|contact| contact.uv))
            }
            None => {
                let at = |side: SupportSide| {
                    let reference = &self.contact_ref[side.index()];
                    self.supports[side.index()].uv_of(self.contact_at(side, u).ok()?, reference.uv)
                };
                Some([at(SupportSide::Left)?, at(SupportSide::Right)?])
            }
        }
    }

    /// The contact point with the support `side` at u: of the exact cross section of a blend surface, or the contact
    /// point of the reference moved by the symmetry.
    ///
    /// Addition: the width of the strip at a place, without fitting a contact curve over a range.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] where a blend surface has no cross section at u.
    pub fn contact_at(&self, side: SupportSide, u: f64) -> Result<Vec3, BlendSurfaceError> {
        match self.procedural() {
            Some(b) => Ok(b
                .placement()
                .apply_point(b.section_at(u)?.contacts[side.index()].position)),
            None => Ok(self
                .folded()
                .motion(u - self.t_ref)
                .apply_point(self.contact_ref[side.index()].position)),
        }
    }

    /// The path of the centre of the cross section, in the parameter of the edge: a line for a translation, a circle
    /// about the axis for a rotation; empty where it is a point (the sphere) or the blend is procedural, whose centre
    /// has no closed form along the edge.
    ///
    /// Addition: the spine, on which the corner of three blends of equal radius finds the centre of its sphere.
    pub fn spine(&self) -> Option<Curve> {
        match self.symmetry.as_ref()? {
            Symmetry::Translation(d) => Some(Curve::Line(Line::new(self.centre - *d * self.t_ref, *d))),
            Symmetry::Rotation(frame) => self.around_axis(frame, self.centre),
        }
    }

    /// The pole where the contact curve with the support `side` collapses to a point: the contact point of a blend
    /// folded about an axis that lies on the axis, within [`ON_AXIS`] (the sphere that rounds the rim of a rod with the
    /// radius of the rod touches its end in the point on the axis); empty otherwise.
    ///
    /// Addition: the contact curve of such a side is no curve, and the callers leave it out.
    pub fn pole(&self, side: SupportSide) -> Option<Vec3> {
        let Some(Symmetry::Rotation(frame)) = self.symmetry else {
            return None;
        };
        let p = self.contact_ref[side.index()].position;
        let rho = (p - frame.origin()).perpendicular_to(frame.z()).length();
        // A distance is not negative.
        match classify(rho, ON_AXIS) {
            Comparison::Less | Comparison::Within => Some(p),
            Comparison::Greater => None,
        }
    }

    /// The contact curve with the support `side` over [u0, u1], in the parameter of the edge.
    ///
    /// Folded: the path of the contact point under the symmetry, a line or a circle about the axis; on the blend the
    /// line of constant v of the contact point; on the support the line of constant parameter through its (u, v), on a
    /// plane the line or circle in the coordinates of its frame. Exact and defined beyond [u0, u1]. On a sphere whose
    /// axis is not that of the symmetry, the fit through the parameters of the points of the circle over the turn from
    /// u0 ([`Surface::fit_pcurve`]), periodic and so defined beyond [u0, u1] as well, its deviation that of the fit.
    ///
    /// Decision: the circle of latitude is the special case of the sphere about the axis of the symmetry, where the
    /// isoline is exact; about another axis it is no line of constant parameter. A sphere keeps its shape under the
    /// rotation about every axis through its centre, so the blend folds whatever its axis, and the circle where two
    /// spheres of a spindle meet runs about the line through their centres, not about the axes they were revolved
    /// about: the isoline through the contact point lay up to 148 from the contact curve. Whether the axes agree is
    /// the rule for directions: the angle times the radius of the sphere within the linear resolution. Rejected: not
    /// folding there, which trades the exact torus for the procedural blend surface of a closed edge; on that spindle
    /// it built only up to r = 2.
    ///
    /// Otherwise: the curve on the blend surface along its contact curve in its parameter plane
    /// ([`BlendSurface::contact_pcurves`]), on the support the parameters of the contact points; both over [u0, u1],
    /// their deviation that of the curves from the exact contact points.
    ///
    /// # Preconditions
    /// The side has no pole ([`Blended::pole`]).
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] where a blend surface has no cross section in [u0, u1].
    pub fn contact(&self, side: SupportSide, u0: f64, u1: f64) -> Result<ContactCurve, BlendSurfaceError> {
        assert!(
            self.pole(side).is_none(),
            "the contact curve of a side whose contact point is a pole is a point, which the callers leave out"
        );
        if let Some(b) = self.procedural() {
            let (on_blend, on_support, deviation) = b.contact_pcurves(side, u0, u1)?;
            return Ok(ContactCurve {
                curve: Curve::Surface(Arc::new(SurfaceCurve::new(self.surface.clone(), on_blend.clone()))),
                on_blend,
                on_support,
                deviation,
            });
        }
        let point = self.contact_ref[side.index()];
        let support = &self.supports[side.index()];
        let curve = match self.folded() {
            Symmetry::Translation(d) => Curve::Line(Line::new(point.position - d * self.t_ref, d)),
            Symmetry::Rotation(frame) => self
                .around_axis(&frame, point.position)
                .expect("a contact point lies off the axis of a folded blend"),
        };
        let on_blend = self.along(point.v);
        let mut deviation = 0.0;
        let on_support = match (support, self.folded()) {
            // The contact curve lies on the plane within the tolerance of the edge, not within the linear
            // resolution: a circle of an imported edge may be tilted against it.
            (Surface::Plane(p), Symmetry::Translation(_)) => {
                let Curve::Line(line) = &curve else {
                    unreachable!("a contact curve along a translation is a line")
                };
                p.line_on_plane(line)
            }
            (Surface::Plane(p), Symmetry::Rotation(_)) => {
                let Curve::Circle(circle) = &curve else {
                    unreachable!("a contact curve about an axis is a circle")
                };
                PCurve::Circle2(Circle2::new(circle.frame().frame2_in(p.frame()), circle.radius()))
            }
            (_, Symmetry::Translation(d)) => {
                let along = support.derivatives(point.uv.x, point.uv.y, 1).at(0, 1).dot(d);
                PCurve::Line2(Line2::new(
                    Vec2::new(point.uv.x, point.uv.y - along * self.t_ref),
                    Vec2::new(0.0, along),
                ))
            }
            (Surface::Sphere(sphere), Symmetry::Rotation(frame))
                if !sphere
                    .frame()
                    .z()
                    .is_parallel_within(frame.z(), sphere.radius(), LINEAR_RESOLUTION) =>
            {
                let Curve::Circle(circle) = &curve else {
                    unreachable!("a contact curve about an axis is a circle")
                };
                // u runs about the axis of the sphere: from the contact point on, by the winding per turn.
                let winding = sphere.winding_of(circle);
                let near = |t: f64| Vec2::new(point.uv.x + winding * (t - self.t_ref) / TAU, point.uv.y);
                let exact = |t: f64| support.uv_of(circle.eval(t), near(t)).ok_or(SolveError::NotConverged);
                let (pcurve, error) = support
                    .fit_pcurve(vec![u0, u0 + TAU], Some(Vec2::new(winding, 0.0)), exact)
                    .map_err(|_| BlendSurfaceError::NoSection(u0))?;
                deviation = error;
                pcurve
            }
            (_, Symmetry::Rotation(frame)) => {
                let turn = support.derivatives(point.uv.x, point.uv.y, 1).at(1, 0);
                let k = match compare_exact(
                    turn.dot(frame.z().cross(point.position - frame.origin())),
                    0.0,
                    "the turn of the support along the circle of a contact point off the axis is parallel to the \
                     tangent of the rotation: the product is ± their lengths, far from zero",
                ) {
                    Ordering::Greater => 1.0,
                    Ordering::Less | Ordering::Equal => -1.0,
                };
                PCurve::Line2(Line2::new(
                    Vec2::new(point.uv.x - k * self.t_ref, point.uv.y),
                    Vec2::new(k, 0.0),
                ))
            }
        };
        Ok(ContactCurve {
            curve,
            on_blend,
            on_support,
            deviation,
        })
    }

    /// The cross curve at u on the surface, with the place v on the cross section as its parameter: the line u = const
    /// of the blend in the parameters of the surface, on the plane of a ring the radial line at the angle u.
    pub fn cross(&self, u: f64) -> PCurve {
        let start = self.on_surface(u, 0.0);
        let direction = self.on_surface(u, 1.0) - start;
        PCurve::Line2(Line2::new(start, direction))
    }

    /// The cross curve at u in space, with the place v as its parameter: the circle about the centre at u through
    /// the shoulder point at v = 0, turning towards e × T; the line of a chord through its middle at v = 0, along X.
    ///
    /// Addition: the curve to the cross curve on the surface, which the geometry has no general way to build. For a
    /// blend surface the curve on it along the line u = const, exactly on the surface.
    pub fn cross_curve(&self, u: f64) -> Curve {
        if self.procedural().is_some() {
            return Curve::Surface(Arc::new(SurfaceCurve::new(self.surface.clone(), self.cross(u))));
        }
        match self.shape {
            CrossShape::Arc { radius } => Curve::Circle(self.folded_cross_circle(u, radius)),
            CrossShape::Chord { middle, along, .. } => {
                let motion = self.folded().motion(u - self.t_ref);
                Curve::Line(Line::new(motion.apply_point(middle), motion.apply_vector(along)))
            }
        }
    }

    /// The cross curve at u as a circle, with the place v as its parameter, as [`Blended::cross_curve`] turns it:
    /// for a folded blend that very circle; for a blend surface the circle of its fitted cross section at u
    /// ([`crate::SectionCircle::to_circle`]), which lies on the line u = const of the surface within the accuracy of
    /// the fit. Empty where that circle contracts to a point, and for a chord, whose cross curve is a line.
    ///
    /// Addition: a cross curve whose parameter another circle maps onto affinely, for a caller that relates the cross
    /// sections of two blends (two blends that end on one circle); the curve on a blend surface along the line
    /// u = const runs exactly on that surface but evaluates through it, and its projection takes the general way.
    ///
    /// # Cost
    /// Folded O(1); a blend surface one evaluation of its fit.
    pub fn cross_circle(&self, u: f64) -> Option<Circle> {
        let CrossShape::Arc { radius } = self.shape else {
            return None;
        };
        match self.procedural() {
            Some(b) => b.circle(u).to_circle(),
            None => Some(self.folded_cross_circle(u, radius)),
        }
    }

    /// The circle of `radius` about the centre at u of a folded blend through the shoulder point at v = 0, turning
    /// towards e × T, with the place v as its parameter.
    ///
    /// # Preconditions
    /// The blend is folded.
    fn folded_cross_circle(&self, u: f64, radius: f64) -> Circle {
        let motion = self.folded().motion(u - self.t_ref);
        let centre = motion.apply_point(self.centre);
        let shoulder = motion.apply_vector(self.shoulder);
        let tangent = match self.folded() {
            Symmetry::Translation(d) => d,
            Symmetry::Rotation(frame) => frame.z().cross(frame.radial(u)),
        };
        let across = shoulder
            .cross(tangent)
            .normalized()
            .expect("the shoulder direction is perpendicular to the edge");
        Circle::new(
            Frame::from_axes(centre, shoulder, across, shoulder.cross(across)),
            radius,
        )
    }

    /// The curve of constant place v on the blend, in the parameter u, in the parameters of the surface: a line, on the
    /// plane of a ring the circle about its centre.
    fn along(&self, v: f64) -> PCurve {
        if let PlaceMap::Polar { rho, across } = self.map {
            let frame = Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y);
            return PCurve::Circle2(Circle2::new(frame, rho + across * v));
        }
        let start = self.on_surface(0.0, v);
        PCurve::Line2(Line2::new(start, self.on_surface(1.0, v) - start))
    }

    /// The circle that `point` describes about the axis of `frame`, with the angle about the axis from the x of the
    /// frame as its parameter; empty for a point on the axis, within [`ON_AXIS`] of it as the folding and
    /// [`Blended::pole`] decide.
    fn around_axis(&self, frame: &Frame, point: Vec3) -> Option<Curve> {
        let d = point - frame.origin();
        let h = d.dot(frame.z());
        let rho = d.perpendicular_to(frame.z()).length();
        let off_axis = match classify(rho, ON_AXIS) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        };
        off_axis.then(|| {
            Curve::Circle(Circle::new(
                Frame::from_axes(frame.origin() + frame.z() * h, frame.x(), frame.y(), frame.z()),
                rho,
            ))
        })
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use pm_numerics::{cos, sin, sqrt};

    use super::*;

    /// [`Blended::beyond_section`] with the centre and the contact point of its cross section.
    fn beyond(blended: &Blended, x: Vec3, u: f64) -> f64 {
        let left = blended
            .contact_at(SupportSide::Left, u)
            .expect("a contact point on the left");
        blended.beyond_section(x, u, blended.centre_at(u), left)
    }
    use crate::cone::Cone;
    use crate::eval::PCurveEval;
    use crate::test_support::plane;
    use pm_numerics::FIT_ACCURACY;

    const R: f64 = 2.0;

    /// The start of a blend that folds, which it does not use.
    const SEEDS: BlendStart = BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]);

    fn contact_with_deviation(deviation: f64) -> ContactCurve {
        let line = Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0));
        ContactCurve {
            curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0))),
            on_blend: PCurve::Line2(line),
            on_support: PCurve::Line2(line),
            deviation,
        }
    }

    #[test]
    fn the_tolerance_of_a_contact_curve_is_its_deviation_at_least_the_linear_resolution() {
        assert_eq!(
            contact_with_deviation(0.0).tolerance(),
            LINEAR_RESOLUTION,
            "an exact curve"
        );
        assert_eq!(
            contact_with_deviation(0.5 * LINEAR_RESOLUTION).tolerance(),
            LINEAR_RESOLUTION
        );
        assert_eq!(
            contact_with_deviation(LINEAR_RESOLUTION).tolerance(),
            LINEAR_RESOLUTION,
            "the bound"
        );
        assert_eq!(contact_with_deviation(3e-4).tolerance(), 3e-4, "a fit");
    }

    fn section(radius: f64) -> Arc<BlendSection> {
        Arc::new(BlendSection::Circular(Law::Constant(radius)))
    }

    fn support(surface: &Surface, side: NormalSide) -> BlendSupport {
        BlendSupport::Surface(surface.clone(), side)
    }

    /// The general definition every folded blend is tested against: at every u the cross section is a circle of the
    /// radius about the centre whose contact points lie on their supports, the centre at distance r from both, and the
    /// contact and cross curves of the blend run through them on every surface.
    fn check_against_definition(b: &Blended, supports: [&Surface; 2], us: &[f64]) {
        let (vl, vr) = b.contact_places();
        let tol = 1e-12;
        for &u in us {
            let m = b.centre_at(u);
            for (i, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
                let contact = b.contact(side, u, u).expect("folded");
                let p = contact.curve.eval(u);
                assert!(
                    (p.dist(m) - b.radius().expect("a circle")).abs() < tol,
                    "the contact point lies on the ball"
                );
                let on = contact.on_support.eval(u);
                assert!(supports[i].eval(on.x, on.y).dist(p) < tol, "the curve on the support");
                let s = contact.on_blend.eval(u);
                assert!(b.surface.eval(s.x, s.y).dist(p) < tol, "the curve on the blend");
                let n = supports[i].normal(on.x, on.y);
                assert!(
                    n.cross(m - p).length() < tol,
                    "the centre lies along the normal of the support"
                );
                let v = if i == 0 { vl } else { vr };
                assert!(
                    b.cross_curve(u).eval(v).dist(p) < tol,
                    "the cross curve ends at the contact point"
                );
                let c = b.cross(u).eval(v);
                assert!(b.surface.eval(c.x, c.y).dist(p) < tol, "the cross curve on the blend");
            }
            if let Some(spine) = b.spine() {
                assert!(spine.eval(u).dist(m) < tol, "the spine runs through the centre");
            }
            for v in [vl, 0.0, vr] {
                let s = b.on_surface(u, v);
                let place = b.place(b.surface.eval(s.x, s.y), u);
                assert!(
                    (place - Vec2::new(u, v)).length() < tol,
                    "the place inverts the map onto the surface"
                );
            }
            let s = b.on_surface(u, 0.0);
            let n = b.surface.normal(s.x, s.y) * if b.normal_reversed { -1.0 } else { 1.0 };
            let shoulder = b.surface.eval(s.x, s.y);
            assert!(
                (shoulder - m).normalized().expect("off the centre").dist(n) < tol,
                "the normal leaves the centre"
            );
            for p in [shoulder, shoulder + (shoulder - m) * 2.0] {
                let section = b.section_through(p, u).expect("folded in closed form");
                assert!(
                    (section - u).abs() < tol,
                    "the cross section through a point of it: {section} for {u}"
                );
            }
        }
    }

    #[test]
    fn the_edge_of_a_box_folds_to_a_cylinder_with_its_axis_at_the_radius_from_both_faces() {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        let b = Surface::blend(
            &support(&front, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(R),
            &edge,
            0.0,
            5.0,
            true,
            SEEDS,
        )
        .expect("folds");
        let Surface::Cylinder(c) = b.surface else {
            panic!("a cylinder, got {:?}", b.surface)
        };
        assert_eq!(c.radius(), R);
        assert!(b.centre_at(3.0).dist(Vec3::new(3.0, R, 10.0 - R)) < 1e-14);
        let (vl, vr) = b.contact_places();
        assert!((vl + FRAC_PI_2 / 2.0).abs() < 1e-14 && (vr - FRAC_PI_2 / 2.0).abs() < 1e-14);
        assert!(!b.normal_reversed);
        check_against_definition(&b, [&front, &top], &[-3.0, 0.0, 2.5, 7.0]);
    }

    #[test]
    fn a_concave_edge_puts_the_ball_into_the_air() {
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let wall = plane(Vec3::ZERO, Vec3::X);
        let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
        let b = Surface::blend(
            &support(&wall, NormalSide::Positive),
            &support(&floor, NormalSide::Positive),
            &section(R),
            &edge,
            0.0,
            5.0,
            true,
            SEEDS,
        )
        .expect("folds");
        assert!(b.centre_at(1.0).dist(Vec3::new(R, 1.0, R)) < 1e-14);
        check_against_definition(&b, [&wall, &floor], &[0.0, 1.0, 4.0]);
    }

    /// The ring between two spheres where they meet, as a spindle unites them: radii 5 about the origin and 4 about
    /// 6 along `axis`, each parametrized about `pole`, their circle about `axis`; with the blend of radius 1 there.
    fn spindle_ring(axis: Vec3, pole: Vec3) -> (Blended, [Surface; 2]) {
        let (ra, rb, d) = (5.0, 4.0, 6.0);
        let sphere = |centre: Vec3, radius: f64| {
            Surface::Sphere(Sphere::new(
                Frame::new(centre, pole, pole.any_perpendicular()).expect("a frame"),
                radius,
            ))
        };
        let (a, b) = (sphere(Vec3::ZERO, ra), sphere(axis * d, rb));
        // The circle where the spheres meet: at h along the axis, of radius √(ra² − h²).
        let h = (d * d + ra * ra - rb * rb) / (2.0 * d);
        let x = axis.any_perpendicular().normalized().expect("a unit vector");
        let edge = Curve::Circle(Circle::new(
            Frame::from_axes(axis * h, x, axis.cross(x), axis),
            sqrt(ra * ra - h * h),
        ));
        let blended = Surface::blend(
            &support(&b, NormalSide::Positive),
            &support(&a, NormalSide::Positive),
            &section(1.0),
            &edge,
            0.0,
            TAU,
            true,
            SEEDS,
        )
        .expect("folds");
        (blended, [b, a])
    }

    #[test]
    fn the_ring_between_two_spheres_folds_to_a_torus_with_its_contact_curves_on_spheres_about_another_axis() {
        let axis = Vec3::new(0.0, -0.9, 0.3).normalized().expect("a direction");
        let (b, supports) = spindle_ring(axis, Vec3::Z);
        assert!(matches!(b.surface, Surface::Torus(_)), "a torus, got {:?}", b.surface);
        for (i, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
            let contact = b.contact(side, 0.0, TAU).expect("fits");
            assert!(matches!(contact.on_support, PCurve::Nurbs2(_)), "a fit, not an isoline");
            assert!(contact.deviation <= pm_numerics::FIT_ACCURACY, "{}", contact.deviation);
            for k in 0..=64 {
                let u = TAU * f64::from(k) / 64.0 - 1.0;
                let p = contact.curve.eval(u);
                let on = contact.on_support.eval(u);
                assert!(
                    supports[i].eval(on.x, on.y).dist(p) <= pm_numerics::FIT_ACCURACY,
                    "the curve on the support at {u}"
                );
                let s = contact.on_blend.eval(u);
                assert!(b.surface.eval(s.x, s.y).dist(p) < 1e-12, "the curve on the blend");
            }
        }
    }

    #[test]
    fn the_isoline_on_a_sphere_about_the_axis_of_the_ring_is_its_fit() {
        // The special case against the general one: about the axis of the ring the contact curve is a circle of
        // latitude, exact; the fit through the parameters of its points lies on it within the accuracy of fits.
        let axis = Vec3::new(0.0, -0.9, 0.3).normalized().expect("a direction");
        let (b, supports) = spindle_ring(axis, axis);
        for (i, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
            let contact = b.contact(side, 0.0, TAU).expect("folded");
            assert!(matches!(contact.on_support, PCurve::Line2(_)), "the isoline");
            assert_eq!(contact.deviation, 0.0);
            let Surface::Sphere(sphere) = &supports[i] else {
                unreachable!("the supports are spheres")
            };
            let Curve::Circle(circle) = &contact.curve else {
                unreachable!("a contact curve about an axis is a circle")
            };
            let start = contact.on_support.eval(0.0);
            let winding = sphere.winding_of(circle);
            let (fit, error) = supports[i]
                .fit_pcurve(vec![0.0, TAU], Some(Vec2::new(winding, 0.0)), |t| {
                    let near = Vec2::new(start.x + winding * t / TAU, start.y);
                    supports[i]
                        .uv_of(contact.curve.eval(t), near)
                        .ok_or(SolveError::NotConverged)
                })
                .expect("fits");
            assert!(error <= pm_numerics::FIT_ACCURACY, "{error}");
            for k in 0..=64 {
                let u = TAU * f64::from(k) / 64.0;
                let (a, f) = (contact.on_support.eval(u), fit.eval(u));
                let gap = supports[i].eval(a.x, a.y).dist(supports[i].eval(f.x, f.y));
                assert!(gap <= pm_numerics::FIT_ACCURACY, "{gap} at {u}");
            }
        }
    }

    #[test]
    fn the_rim_of_a_boss_folds_to_a_torus_and_with_its_own_radius_to_a_sphere_with_a_pole() {
        let (radius, height) = (5.0, 3.0);
        let top = plane(Vec3::new(0.0, 0.0, height), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        let b = Surface::blend(
            &support(&mantle, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(R),
            &rim,
            0.0,
            2.0 * PI,
            true,
            SEEDS,
        )
        .expect("folds");
        let Surface::Torus(t) = b.surface else {
            panic!("a torus, got {:?}", b.surface)
        };
        assert!((t.major() - (radius - R)).abs() < 1e-14 && t.minor() == R);
        check_against_definition(&b, [&mantle, &top], &[0.0, 1.0, 4.0]);
        // With the radius of the boss the ball touches the top on the axis: its centre lies on the axis, the blend
        // is the sphere about it, and the contact curve on the top is a pole.
        let ball = Surface::blend(
            &support(&mantle, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(radius),
            &rim,
            0.0,
            2.0 * PI,
            true,
            SEEDS,
        )
        .expect("folds");
        let Surface::Sphere(sphere) = &ball.surface else {
            panic!("a sphere, got {:?}", ball.surface)
        };
        assert!(sphere.frame().origin().dist(Vec3::new(0.0, 0.0, height - radius)) < 1e-12);
        assert_eq!(
            ball.pole(SupportSide::Left),
            None,
            "the contact curve on the mantle is its circle at the centre"
        );
        let pole = ball.pole(SupportSide::Right).expect("the contact on the top is a pole");
        assert!(pole.dist(Vec3::new(0.0, 0.0, height)) < 1e-12, "{pole:?}");
        // The sphere and the pole stand for a circle of contact whose diameter meets the linear resolution, no wider.
        let with = |r: f64| {
            Surface::blend(
                &support(&mantle, NormalSide::Negative),
                &support(&top, NormalSide::Negative),
                &section(r),
                &rim,
                0.0,
                2.0 * PI,
                true,
                SEEDS,
            )
            .expect("folds")
        };
        let narrow = with(radius - 0.9 * ON_AXIS);
        assert!(matches!(narrow.surface, Surface::Sphere(_)) && narrow.pole(SupportSide::Right).is_some());
        let wide = with(radius - 1.1 * ON_AXIS);
        assert!(matches!(wide.surface, Surface::Torus(_)) && wide.pole(SupportSide::Right).is_none());
        wide.contact(SupportSide::Right, 0.0, 1.0)
            .expect("a circle that small is a contact curve");
        assert!(
            b.pole(SupportSide::Left).is_none() && b.pole(SupportSide::Right).is_none(),
            "the torus has none"
        );
        let wall = ball.contact(SupportSide::Left, 0.0, 2.0 * PI).expect("exact");
        assert!((wall.curve.eval(1.0).z - (height - radius)).abs() < 1e-12);
    }

    #[test]
    fn a_ball_wider_than_the_boss_crosses_the_axis_at_the_apex_of_its_band() {
        let (radius, height) = (5.0, 3.0);
        let top = plane(Vec3::new(0.0, 0.0, height), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        let blend = |r: f64| {
            Surface::blend(
                &support(&mantle, NormalSide::Negative),
                &support(&top, NormalSide::Negative),
                &section(r),
                &rim,
                0.0,
                2.0 * PI,
                true,
                SEEDS,
            )
        };
        let with = |r: f64| blend(r).expect("folds");
        // r = 6: the centre lies 1 beyond the axis, 6 below the top; the circle of the tube meets the axis √35 above
        // the centre, and the contact on the top runs backwards beyond it.
        let lemon = with(6.0);
        assert!(lemon.band_folds(0.0, 1.0).is_some(), "the band folds");
        let apex = lemon.apex().expect("the band crosses the axis once");
        assert_eq!(
            apex.side,
            SupportSide::Right,
            "the contact on the top lies beyond the axis"
        );
        let want = Vec3::new(0.0, 0.0, height - 6.0 + sqrt(35.0));
        assert!(apex.position.dist(want) < 1e-12, "{:?}", apex.position);
        let (v_left, v_right) = lemon.contact_places();
        assert!(
            v_left < apex.v && apex.v < v_right,
            "{} in ({v_left}, {v_right})",
            apex.v
        );
        for u in [0.0, 1.0, 4.0] {
            let s = lemon.on_surface(u, apex.v);
            assert!(
                lemon.surface.eval(s.x, s.y).dist(want) < 1e-12,
                "every cross section meets the axis at {u}"
            );
            assert!(
                lemon.surface.is_pole(s, LINEAR_RESOLUTION),
                "the apex is the pole of the lemon at {u}"
            );
        }
        // A band that does not fold has none, nor one that touches the axis in a pole.
        assert_eq!(with(4.0).apex(), None);
        let ball = with(radius);
        assert!(ball.pole(SupportSide::Right).is_some() && ball.apex().is_none());
        // Beyond the axis by less than the minimum size, the contact circle on the top runs backwards below it: no
        // section, while just beyond it the lemon folds.
        let minimum = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;
        assert_eq!(blend(radius + 0.5 * minimum), Err(BlendSurfaceError::NoSection(0.0)));
        assert!(with(radius + 2.0 * minimum).apex().is_some());
    }

    /// The blend of radius `radius` between a cylinder of radius `mantle` up to z = 10 and a cone at 45° above it
    /// with its apex at z = 10 + `mantle`: a pencil.
    fn pencil(mantle: f64, radius: f64) -> (Blended, [Surface; 2]) {
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            mantle,
        ));
        let tip = Surface::Cone(Cone::new(
            Frame::new(Vec3::new(0.0, 0.0, 10.0), -Vec3::Z, Vec3::X).expect("frame"),
            mantle,
            PI / 4.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 10.0), Vec3::Z, Vec3::X).expect("frame"),
            mantle,
        ));
        let ball = Surface::blend(
            &support(&cylinder, NormalSide::Negative),
            &support(&tip, NormalSide::Negative),
            &section(radius),
            &rim,
            0.0,
            2.0 * PI,
            true,
            SEEDS,
        )
        .expect("folds");
        (ball, [cylinder, tip])
    }

    #[test]
    fn a_ball_of_the_radius_of_a_cylinder_under_a_cone_folds_to_a_sphere() {
        let radius = 5.0;
        let (ball, [mantle, tip]) = pencil(radius, radius);
        assert!(matches!(ball.surface, Surface::Sphere(_)), "got {:?}", ball.surface);
        assert_eq!(ball.spine(), None);
        let h = 15.0 - radius * sqrt(2.0);
        assert!(ball.centre_at(1.0).dist(Vec3::new(0.0, 0.0, h)) < 1e-13);
        check_against_definition(&ball, [&mantle, &tip], &[0.0, 2.0]);
    }

    /// The tilt of the contact points of [`channel`] from the vertical towards the axis, in rad: enough that the cones
    /// through them are no planes, small enough that the cones of a path of 2 at the radius 5 keep a positive radius.
    const CHANNEL_TILT: f64 = 0.35;

    /// The procedural blend of radius `radius` whose ball runs on the circle of radius `path` about z at z = 0 between
    /// two cones about z that touch it above and below, tilted by [`CHANNEL_TILT`] towards the axis, along a quarter of
    /// the circle of radius `path` / 2 inside it as its edge: the band runs from the upper cone over the side towards
    /// the axis to the lower one, a channel about the circle of the centres.
    fn channel(path: f64, radius: f64) -> Blended {
        let (s, c) = (sin(CHANNEL_TILT), cos(CHANNEL_TILT));
        let centre = Vec3::new(path, 0.0, 0.0);
        // The cone through the contact point centre + r · d, perpendicular to d, about z: its radius grows by cot γ per
        // unit along its axis, away from the side of the ball.
        let cone = |up: f64| {
            let contact = centre + Vec3::new(-s, 0.0, up * c) * radius;
            let frame = Frame::new(Vec3::new(0.0, 0.0, contact.z), Vec3::Z * up, Vec3::X).expect("frame");
            let surface = Surface::Cone(Cone::new(frame, contact.x, FRAC_PI_2 - CHANNEL_TILT));
            let uv = surface.uv_of(contact, Vec2::ZERO).expect("a cone has a closed form");
            let side = if surface.normal(uv.x, uv.y).dot(centre - contact) > 0.0 {
                NormalSide::Positive
            } else {
                NormalSide::Negative
            };
            (surface, side, uv)
        };
        let ((upper, upper_side, upper_uv), (lower, lower_side, lower_uv)) = (cone(1.0), cone(-1.0));
        let edge = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            path / 2.0,
        ));
        Surface::blend(
            &support(&upper, upper_side),
            &support(&lower, lower_side),
            &section(radius),
            &edge,
            0.0,
            FRAC_PI_2,
            false,
            BlendStart::Section(0.0, [upper_uv, lower_uv]),
        )
        .expect("the ball fits between the cones")
    }

    #[test]
    fn a_band_folds_where_the_path_of_its_centre_is_curved_more_tightly_than_its_radius_towards_it() {
        // At the side towards the axis, θ = 0, the band moves forward by 1 − r · κ = 1 − r / path: the tipping point
        // is a path as wide as the radius, while both contact curves run forward on their planes either way.
        let radius = 5.0;
        for (path, folds) in [(4.9, true), (5.1, false), (2.0, true), (8.0, false)] {
            let b = channel(path, radius);
            assert!(matches!(b.surface, Surface::Blend(_)), "procedural");
            assert_eq!(b.band_folds(0.0, FRAC_PI_2).is_some(), folds, "path {path}");
        }
        // Folded blends: a cylinder never folds, a torus and a sphere whose band reaches the axis only in a pole
        // neither.
        let (rim, sphere) = (pencil(5.0, 2.0).0, pencil(5.0, 5.0).0);
        assert!(matches!(rim.surface, Surface::Torus(_)) && matches!(sphere.surface, Surface::Sphere(_)));
        assert_eq!(rim.band_folds(0.0, 1.0), None);
        assert_eq!(sphere.band_folds(0.0, 1.0), None);
        let top = plane(Vec3::ZERO, Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let cylinder = Surface::blend(
            &support(&front, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(R),
            &line,
            0.0,
            1.0,
            true,
            SEEDS,
        )
        .expect("folds");
        assert_eq!(cylinder.band_folds(0.0, 1.0), None);
    }

    #[test]
    fn a_centre_within_the_resolution_of_the_axis_folds_to_the_same_sphere() {
        // The mantle a hundredth of the linear resolution wider or narrower than the ball: the centre lies that far
        // from the axis, on either side, and the blend is the sphere of the exact case, not a torus whose major radius
        // is rounding noise nor a failure beyond the axis.
        let radius = 5.0;
        let (exact, _) = pencil(radius, radius);
        let Surface::Sphere(exact) = exact.surface else {
            panic!("the exact case is a sphere");
        };
        for mantle in [radius + LINEAR_RESOLUTION / 100.0, radius - LINEAR_RESOLUTION / 100.0] {
            let (ball, _) = pencil(mantle, radius);
            let Surface::Sphere(s) = ball.surface else {
                panic!("a sphere for the mantle {mantle}, got {:?}", ball.surface);
            };
            assert!(s.frame().origin().dist(exact.frame().origin()) < LINEAR_RESOLUTION);
            assert_eq!(s.frame().origin().x, 0.0, "the centre lies on the axis");
        }
    }

    /// The rim of radius 19 of a bore in the plane z = 0, as a support of a blend.
    fn rim_of_a_bore() -> CurveSupport {
        rim_of_a_bore_over(0.0..2.0 * PI)
    }

    /// [`rim_of_a_bore`] for a blend over `range`.
    fn rim_of_a_bore_over(range: std::ops::Range<f64>) -> CurveSupport {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame");
        CurveSupport::new(
            Curve::Circle(Circle::new(frame, 19.0)),
            Surface::Plane(crate::Plane::new(frame)),
            PCurve::Circle2(Circle2::new(crate::Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 19.0)),
            range,
        )
    }

    #[test]
    fn a_ball_along_the_rim_of_a_bore_beside_a_ring_folds_to_a_torus() {
        // Checked by hand: the ball of radius 2 inside the wall of radius 20 has its centre at radius 18; through the
        // rim of radius 19 in z = 0 it stands at z = -sqrt(2^2 - 1^2).
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame");
        let wall = Surface::Cylinder(Cylinder::new(frame, 20.0));
        let edge = Curve::Circle(Circle::new(frame, 20.0));
        let blended = Surface::blend(
            &support(&wall, NormalSide::Negative),
            &BlendSupport::Curve(Arc::new(rim_of_a_bore())),
            &section(R),
            &edge,
            0.0,
            2.0 * PI,
            true,
            BlendStart::Section(0.0, [Vec2::new(0.0, -1.0), Vec2::ZERO]),
        )
        .expect("folds");
        let Surface::Torus(t) = &blended.surface else {
            panic!("a torus")
        };
        assert!((t.major() - 18.0).abs() < 1e-12);
        assert!((t.minor() - R).abs() < 1e-12);
        let height = -sqrt(R * R - 1.0);
        assert!(
            blended
                .centre_at(0.7)
                .dist(Vec3::new(18.0 * cos(0.7), 18.0 * sin(0.7), height))
                < 1e-12
        );
        let places = blended.start_places(0.7).expect("the places on both supports");
        let on_wall = wall.eval(places[0].x, places[0].y);
        assert!(on_wall.dist(Vec3::new(20.0 * cos(0.7), 20.0 * sin(0.7), height)) < 1e-12);
    }

    #[test]
    fn a_whole_circle_keeps_its_distance_from_a_circle_about_its_own_axis_only() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame");
        let keeps = |rim: &CurveSupport, edge: Curve| {
            Symmetry::of(&edge).is_some_and(|symmetry| rim.keeps_distance_under(&symmetry))
        };
        let rim = rim_of_a_bore();
        assert!(keeps(&rim, Curve::Circle(Circle::new(frame, 20.0))));
        let lifted = Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame");
        assert!(
            keeps(&rim, Curve::Circle(Circle::new(lifted, 7.0))),
            "at another height"
        );
        let beside = Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("frame");
        assert!(!keeps(&rim, Curve::Circle(Circle::new(beside, 20.0))), "another axis");
        let arc = rim_of_a_bore_over(0.0..PI);
        assert!(
            !keeps(&arc, Curve::Circle(Circle::new(frame, 20.0))),
            "an arc ends along the blend"
        );
    }

    #[test]
    fn the_rim_of_a_hole_and_the_foot_of_a_boss_fold_to_tori_around_the_edge() {
        let (radius, height) = (5.0, 3.0);
        let top = plane(Vec3::new(0.0, 0.0, height), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        // The rim of a hole: the material lies outside the cylinder and below the top, the ball in the material.
        let hole = Surface::blend(
            &support(&top, NormalSide::Negative),
            &support(&mantle, NormalSide::Positive),
            &section(R),
            &circle,
            0.0,
            2.0 * PI,
            true,
            SEEDS,
        )
        .expect("folds");
        let Surface::Torus(t) = hole.surface else {
            panic!("a torus")
        };
        assert!((t.major() - (radius + R)).abs() < 1e-14);
        check_against_definition(&hole, [&top, &mantle], &[0.5, 3.0]);
        // The foot of a boss standing on the plane: the ball in the air outside the cylinder and above the plane.
        let foot = Surface::blend(
            &support(&mantle, NormalSide::Positive),
            &support(&top, NormalSide::Positive),
            &section(R),
            &circle,
            0.0,
            2.0 * PI,
            true,
            SEEDS,
        )
        .expect("folds");
        assert!(foot.centre_at(0.0).dist(Vec3::new(radius + R, 0.0, height + R)) < 1e-14);
        check_against_definition(&foot, [&mantle, &top], &[0.5, 3.0]);
    }

    /// An edge tilted by 1e-5 against its plane, as the tolerance 1e-4 of an imported circle of radius 10 allows.
    #[test]
    fn the_contact_curve_on_a_plane_of_a_circle_tilted_within_the_tolerance_of_its_edge_is_a_circle_in_the_plane() {
        let (radius, height, tilt) = (5.0, 3.0, 1e-5);
        let top = plane(Vec3::new(0.0, 0.0, height), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, height), Vec3::new(tilt, 0.0, 1.0), Vec3::X).expect("frame"),
            radius,
        ));
        let hole = Surface::blend(
            &support(&top, NormalSide::Negative),
            &support(&mantle, NormalSide::Positive),
            &section(R),
            &circle,
            0.0,
            2.0 * PI,
            true,
            SEEDS,
        )
        .expect("folds");
        let contact = hole.contact(SupportSide::Left, 0.0, 2.0 * PI).expect("a contact curve");
        let PCurve::Circle2(on_plane) = &contact.on_support else {
            panic!("a circle")
        };
        assert!(on_plane.frame().x().is_unit() && on_plane.frame().y().is_unit());
        assert!(!on_plane.frame().is_mirrored());
        // The shortening of the projection, s²·r/2 with s the tilt, is far below the tolerance of the edge.
        let Surface::Plane(p) = &top else { panic!("a plane") };
        for t in [0.0, 1.0, 2.5, 4.0] {
            let projected = p.frame().local(contact.curve.eval(t)).xy();
            assert!((projected - on_plane.eval(t)).length() < tilt * tilt * (radius + R));
        }
    }

    #[test]
    fn a_cone_and_a_plane_fold_along_their_circle() {
        let cone = Surface::Cone(Cone::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            6.0,
            PI / 6.0,
        ));
        let base = plane(Vec3::ZERO, -Vec3::Z);
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            6.0,
        ));
        let b = Surface::blend(
            &support(&base, NormalSide::Negative),
            &support(&cone, NormalSide::Negative),
            &section(1.0),
            &circle,
            0.0,
            2.0 * PI,
            true,
            SEEDS,
        )
        .expect("folds");
        assert!(matches!(b.surface, Surface::Torus(_)));
        check_against_definition(&b, [&base, &cone], &[0.0, 1.5]);
    }

    #[test]
    fn two_cylinders_along_a_line_fold_to_a_cylinder() {
        // Two arcs of an extruded profile meeting at a sharp corner on the x axis: circles of radius 5 about
        // (0, ±3), crossing at (±4, 0).
        let frame = |y: f64| Frame::new(Vec3::new(0.0, y, 0.0), Vec3::Z, Vec3::X).expect("frame");
        let a = Surface::Cylinder(Cylinder::new(frame(3.0), 5.0));
        let b = Surface::Cylinder(Cylinder::new(frame(-3.0), 5.0));
        let edge = Curve::Line(Line::new(Vec3::new(4.0, 0.0, 0.0), Vec3::Z));
        // The lens between them is the material: inside both, the ball inside both.
        let blended = Surface::blend(
            &support(&b, NormalSide::Negative),
            &support(&a, NormalSide::Negative),
            &section(0.5),
            &edge,
            0.0,
            1.0,
            true,
            SEEDS,
        )
        .expect("folds");
        assert!(matches!(blended.surface, Surface::Cylinder(_)));
        let m = blended.centre_at(0.0);
        assert!(
            m.x < 4.0 && m.y.abs() < 1e-12,
            "the centre lies inside the lens on its axis: {m:?}"
        );
        assert!((m.dist(Vec3::new(0.0, 3.0, 0.0)) - 4.5).abs() < 1e-12);
        check_against_definition(&blended, [&b, &a], &[0.0, 2.0]);
    }

    #[test]
    fn a_radius_too_large_for_the_edge_folds_its_band_beyond_the_axis() {
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            2.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
            2.0,
        ));
        let result = Surface::blend(
            &support(&mantle, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(3.0),
            &rim,
            0.0,
            2.0 * PI,
            true,
            SEEDS,
        )
        .expect("the tube of the ball crosses the axis");
        // The centre lies 1 beyond the axis: a lemon, whose contact on the top runs backwards, so its band folds over
        // its whole length; it crosses the axis at the apex.
        let Surface::Torus(t) = result.surface else {
            panic!("a torus, got {:?}", result.surface)
        };
        assert!((t.major() + 1.0).abs() < 1e-14 && t.minor() == 3.0, "{t:?}");
        assert_eq!(result.band_folds(0.0, 1.0), Some(0.0));
        let apex = result.apex().expect("the band crosses the axis once");
        assert_eq!(apex.side, SupportSide::Right);
        assert!(
            apex.position.dist(Vec3::new(0.0, 0.0, sqrt(8.0))) < 1e-12,
            "{:?}",
            apex.position
        );
    }

    #[test]
    fn a_blend_says_why_it_does_not_fold() {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let (left, right) = (
            support(&front, NormalSide::Negative),
            support(&top, NormalSide::Negative),
        );
        let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        let course = Arc::new(BlendSection::Circular(Law::linear(vec![
            Sample { at: 0.0, value: 1.0 },
            Sample { at: 1.0, value: 2.0 },
        ])));
        let not_folded = |section: &Arc<BlendSection>, edge: &Curve| {
            Surface::fold(&left, &right, section, edge, 0.0, 5.0, None, None).err()
        };
        assert_eq!(not_folded(&course, &line), Some(NotFolded::CourseNotConstant));
        assert_eq!(not_folded(&section(R), &line), None);
    }

    #[test]
    fn a_blend_whose_edge_is_not_known_on_its_supports_is_procedural() {
        let top = plane(Vec3::ZERO, Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let result = Surface::blend(
            &support(&front, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(R),
            &edge,
            0.0,
            1.0,
            false,
            BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
        )
        .expect("builds");
        assert!(result.symmetry.is_none() && matches!(result.surface, Surface::Blend(_)));
        assert!(result.spine().is_none(), "no closed form for the path of the centre");
        let Surface::Blend(procedural) = &result.surface else {
            unreachable!("matched above")
        };
        let c = procedural.section_at(0.5).expect("a cross section");
        assert!(
            c.ball.dist(Vec3::new(0.5, R, -R)) < 1e-9,
            "the ball between the front and the top"
        );
    }

    #[test]
    fn a_procedural_blend_extends_its_surface_and_a_folded_one_stays() {
        let top = plane(Vec3::ZERO, Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let blend = |on_supports: bool| {
            Surface::blend(
                &support(&front, NormalSide::Negative),
                &support(&top, NormalSide::Negative),
                &section(R),
                &edge,
                0.0,
                1.0,
                on_supports,
                BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
            )
            .expect("builds")
        };
        let procedural = blend(false);
        let extended = procedural.extended(-1.0, 3.0);
        let window = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(3.0, 1.0));
        assert_eq!(
            procedural
                .surface
                .domain(window)
                .limit(crate::domain::SurfaceSide::UMax),
            Some(DomainLimit::EndOfData)
        );
        let domain = extended.surface.domain(window);
        assert_eq!(domain.limits, [None; 4], "the extension holds the window");
        assert_eq!(extended.contact_ref, procedural.contact_ref);
        assert_eq!(extended.surface.eval(0.5, 0.2), procedural.surface.eval(0.5, 0.2));
        let folded = blend(true);
        assert!(folded.symmetry.is_some());
        assert_eq!(folded.extended(-1.0, 3.0), folded);
    }

    #[test]
    fn a_ball_between_tangent_supports_lies_on_the_side_the_edge_opens_to() {
        let rod = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            2.6,
        ));
        let wall = plane(Vec3::new(2.6, 0.0, 0.0), Vec3::X);
        let edge = Curve::Line(Line::new(Vec3::new(2.6, 0.0, 0.0), Vec3::Z));
        let (rim, side) = (
            support(&rod, NormalSide::Positive),
            support(&wall, NormalSide::Negative),
        );
        let cases = [(&rim, &side, -Vec3::Y, -1.0), (&side, &rim, Vec3::Y, 1.0)];
        for (left, right, opening, sign) in cases {
            let b = Surface::blend_opening(
                left,
                right,
                &section(0.3),
                &edge,
                (0.0, 1.0),
                true,
                SEEDS,
                Some(opening),
                None,
            )
            .expect("builds");
            let height = sqrt(2.9 * 2.9 - 2.3 * 2.3);
            assert!(b.centre_at(0.0).dist(Vec3::new(2.3, sign * height, 0.0)) < 1e-12);
        }
    }

    #[test]
    fn the_contact_points_of_the_procedural_blend_match_the_folded_one() {
        let top = plane(Vec3::ZERO, Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let blend = |on_supports: bool| {
            Surface::blend(
                &support(&front, NormalSide::Negative),
                &support(&top, NormalSide::Negative),
                &section(R),
                &edge,
                0.0,
                1.0,
                on_supports,
                BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
            )
            .expect("builds")
        };
        let (folded, procedural) = (blend(true), blend(false));
        assert!(folded.symmetry.is_some() && procedural.symmetry.is_none());
        for side in [SupportSide::Left, SupportSide::Right] {
            let a = folded.contact_at(side, 0.25).expect("a cross section");
            let b = procedural.contact_at(side, 0.25).expect("a cross section");
            assert!(a.dist(b) < 1e-9, "{side:?}: {a:?} against {b:?}");
            assert!((a.x - 0.25).abs() < 1e-12, "in the plane of the cross section");
        }
        // The cross section through a point, the special case of the folded blend against the general one, also
        // beyond the edge (within the range grown by its length) and off the ball.
        for p in [
            Vec3::new(0.25, 1.0, -0.5),
            Vec3::new(-0.8, 5.0, 3.0),
            Vec3::new(1.5, R, -R),
        ] {
            let a = folded.section_through(p, 0.5).expect("folded in closed form");
            let b = procedural.section_through(p, 0.5).expect("Newton converges");
            assert!((a - p.x).abs() < 1e-12 && (b - p.x).abs() < 1e-12, "{p:?}: {a} and {b}");
        }
    }

    #[test]
    fn the_cross_circle_runs_along_the_cross_curve_of_a_folded_and_a_procedural_blend_alike() {
        let top = plane(Vec3::ZERO, Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let blend = |on_supports: bool| {
            Surface::blend(
                &support(&front, NormalSide::Negative),
                &support(&top, NormalSide::Negative),
                &section(R),
                &edge,
                0.0,
                1.0,
                on_supports,
                BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
            )
            .expect("builds")
        };
        let (folded, procedural) = (blend(true), blend(false));
        assert!(folded.symmetry.is_some() && procedural.symmetry.is_none());
        let (vl, vr) = folded.contact_places();
        for u in [0.0, 0.25, 0.7] {
            let special = folded.cross_circle(u).expect("a circle");
            let general = procedural.cross_circle(u).expect("a circle");
            assert!((special.radius() - R).abs() < 1e-12 && (general.radius() - R).abs() < 1e-9);
            for v in [vl, 0.0, 0.5, vr, 2.5] {
                // The folded circle is its cross curve; the circle of the fit lies on the line u = const of its
                // surface within the accuracy of the fit, at the same place v; both are one circle.
                let p = special.eval(v);
                assert!(folded.cross_curve(u).eval(v).dist(p) < 1e-12, "u = {u}, v = {v}");
                let on = procedural.cross_curve(u).eval(v);
                assert!(general.eval(v).dist(on) < FIT_ACCURACY, "u = {u}, v = {v}");
                assert!(general.eval(v).dist(p) < 1e-9, "u = {u}, v = {v}");
            }
        }
    }

    #[test]
    fn the_cross_section_through_a_point_of_a_sphere_whose_first_contact_is_a_pole_lies_at_the_angle_of_the_point() {
        // The rim of a boss with its own radius, the top first: the contact point there lies on the axis and has no
        // angle about it, so the cross section takes its angle from the contact point on the mantle.
        let (radius, height) = (5.0, 3.0);
        let top = plane(Vec3::new(0.0, 0.0, height), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, height), -Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        let ball = Surface::blend(
            &support(&top, NormalSide::Negative),
            &support(&mantle, NormalSide::Negative),
            &section(radius),
            &rim,
            0.7,
            0.7 + 2.0 * PI,
            true,
            SEEDS,
        )
        .expect("folds");
        assert!(
            ball.pole(SupportSide::Left).is_some(),
            "the contact on the top is a pole"
        );
        for angle in [-1.0, -2.0, -3.5] {
            let p = Vec3::new(3.0 * cos(angle), 3.0 * sin(angle), 1.0);
            let u = ball.section_through(p, -angle).expect("folded in closed form");
            let contact = ball.contact_at(SupportSide::Right, u).expect("a contact point");
            let at = Vec3::new(radius * cos(angle), radius * sin(angle), height - radius);
            assert!(contact.dist(at) < 1e-9, "{angle}: {contact:?}");
        }
    }

    /// The edge of the box (front y = 0, top z = 10) along x, as data over [0, 10] continued along the line, and the
    /// line itself, each with its blend of radius `R` over [0, 10]: (the data, their blend, the continuation of the
    /// data, which counts the pieces asked, the line, its blend).
    fn blends_along_the_edge_of_a_box() -> (
        Curve,
        Blended,
        Arc<crate::test_support::StraightContinuation>,
        Curve,
        Blended,
    ) {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let origin = Vec3::new(0.0, 0.0, 10.0);
        let data = Curve::Nurbs(Arc::new(crate::test_support::straight_data(
            origin,
            Vec3::X,
            (0.0, 10.0),
            [DomainLimit::EndOfData; 2],
        )));
        let seeds = [&front, &top].map(|s| s.uv_of(origin, Vec2::ZERO).expect("a plane"));
        let along = |edge: &Curve, continuation: Option<Arc<dyn Continuation>>| {
            Surface::blend_opening(
                &support(&front, NormalSide::Negative),
                &support(&top, NormalSide::Negative),
                &section(R),
                edge,
                (0.0, 10.0),
                true,
                BlendStart::Edge(seeds),
                None,
                continuation,
            )
            .expect("builds")
        };
        let continuation = Arc::new(crate::test_support::StraightContinuation::new(
            origin,
            Vec3::X,
            [&front, &top],
            (0.0, 10.0),
            (-100.0, 100.0),
        ));
        let continued = along(&data, Some(continuation.clone()));
        let line = Curve::Line(Line::new(origin, Vec3::X));
        let folded = along(&line, None);
        (data, continued, continuation, line, folded)
    }

    #[test]
    fn the_length_of_a_blended_edge_runs_along_its_continuation_beyond_its_data_and_along_a_curve_that_goes_on() {
        // The procedural blend along the data reads the length beyond them along the continuation (the general case,
        // the line's length), within them the length of the data; the blend along the line folds and reads the line.
        let (data, continued, _, line, folded) = blends_along_the_edge_of_a_box();
        assert!(continued.procedural().is_some(), "a NURBS edge has no symmetry");
        let beyond = continued.edge_length(&data, -5.0, 15.0).expect("a line");
        assert!((beyond - 20.0).abs() < 1e-12, "{beyond}");
        let within = continued.edge_length(&data, 2.0, 7.0).expect("a line");
        assert_eq!(within, data.length(2.0, 7.0).expect("a line"));
        assert!(folded.procedural().is_none(), "a line between two planes folds");
        assert_eq!(
            folded.edge_length(&line, -5.0, 15.0),
            line.length(-5.0, 15.0),
            "the line goes on as it is"
        );
    }

    #[test]
    fn the_tangent_of_a_blended_edge_runs_along_its_continuation_beyond_its_data_and_along_a_curve_that_goes_on() {
        // The procedural blend along the data reads the tangent within them from the data, beyond them from the
        // continuation (the general case, the direction of the line at speed 1); the blend along the line folds and
        // reads the line.
        let (data, continued, continuation, line, folded) = blends_along_the_edge_of_a_box();
        let continued = continued.extended(-5.0, 15.0);
        assert!(continued.procedural().is_some(), "a NURBS edge has no symmetry");
        assert_eq!(continued.edge_derivative(&data, 3.0), data.derivative(3.0));
        for u in [-4.0, 12.5] {
            let d = continued.edge_derivative(&data, u);
            assert!(d.dist(Vec3::X) < 1e-12, "at {u}: {d:?}");
        }
        assert!(
            continuation.asked(0) > 0 && continuation.asked(1) > 0,
            "beyond both ends the pieces of the continuation"
        );
        assert!(folded.procedural().is_none(), "a line between two planes folds");
        assert_eq!(folded.edge_derivative(&line, 12.5), line.derivative(12.5));
    }

    #[test]
    fn the_cross_section_through_a_point_of_a_procedural_blend_along_an_arc_lies_in_its_radial_plane() {
        // The rim of a disc of radius 5 at the height 3 with its procedural blend: the cross section through a point
        // lies in the half plane through the axis, at its angle about the axis.
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            5.0,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
            5.0,
        ));
        let b = Surface::blend(
            &support(&mantle, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(1.0),
            &rim,
            0.0,
            PI,
            false,
            BlendStart::Edge([Vec2::new(0.0, 3.0), Vec2::new(5.0, 0.0)]),
        )
        .expect("builds");
        assert!(b.symmetry.is_none());
        for angle in [0.3, 1.2, 2.9] {
            let p = Vec3::new(4.0 * cos(angle), 4.0 * sin(angle), 2.5);
            let u = b.section_through(p, angle + 0.2).expect("Newton converges");
            assert!((u - angle).abs() < 1e-9, "{angle}: {u}");
        }
        // From the far side of the circle Newton finds the farthest point of the edge, which is no foot.
        let p = Vec3::new(4.0, 0.0, 2.5);
        assert_eq!(
            b.section_through(p, PI - 1e-3),
            Err(SectionThroughError::Solve(SolveError::NotConverged))
        );
    }

    #[test]
    fn the_ball_at_the_corner_of_a_box_touches_its_three_faces() {
        // Three planes of the corner (0, 0, 10) of a box: the special case of three planes in one step against the
        // general one, the faces at their offsets.
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let left = plane(Vec3::ZERO, -Vec3::X);
        let supports = [&top, &front, &left].map(|s| support(s, NormalSide::Negative));
        let region = Box2::unbounded();
        let centre = BlendSupport::centre_touching(
            [
                (&supports[0], Vec2::ZERO, region),
                (&supports[1], Vec2::ZERO, region),
                (&supports[2], Vec2::ZERO, region),
            ],
            R,
            Vec3::new(1.0, 3.0, 9.0),
        )
        .expect("Newton converges");
        assert!(centre.dist(Vec3::new(R, R, 10.0 - R)) < 1e-12, "{centre:?}");
        let foot = supports[0].distance(centre, Vec2::ZERO, region).expect("closed form");
        assert!((foot.distance - R).abs() < 1e-12);
        assert!(
            foot.point.dist(Vec3::new(R, R, 10.0)) < 1e-12,
            "the touch point on the top"
        );
        assert!(foot.towards_centre.dist(-Vec3::Z) < 1e-12);
    }

    #[test]
    fn the_ball_between_a_cylinder_and_two_planes_touches_all_three() {
        // A rod of radius 5 standing on the floor, cut by the plane y = 0: the ball of radius 1 in the corner of the
        // rod, the floor and the cut, inside the material; a fourth support, a cylinder given as a NURBS-free
        // surface only by its foot, would give the same point, which the distance checks.
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            5.0,
        ));
        let floor = plane(Vec3::ZERO, -Vec3::Z);
        let cut = plane(Vec3::ZERO, -Vec3::Y);
        let supports = [&mantle, &floor, &cut].map(|s| support(s, NormalSide::Negative));
        let region = Box2::unbounded();
        let centre = BlendSupport::centre_touching(
            [
                (&supports[0], Vec2::ZERO, region),
                (&supports[1], Vec2::ZERO, region),
                (&supports[2], Vec2::ZERO, region),
            ],
            1.0,
            Vec3::new(3.0, 0.5, 0.5),
        )
        .expect("Newton converges");
        let expected = Vec3::new(sqrt(16.0 - 1.0), 1.0, 1.0);
        assert!(centre.dist(expected) < 1e-12, "{centre:?} against {expected:?}");
        for s in &supports {
            let foot = s.distance(centre, Vec2::ZERO, region).expect("closed form");
            assert!((foot.distance - 1.0).abs() < 1e-12, "at the radius from every support");
        }
    }

    #[test]
    fn no_ball_touches_three_parallel_planes() {
        let supports = [0.0, 1.0, 2.0].map(|z| support(&plane(Vec3::new(0.0, 0.0, z), Vec3::Z), NormalSide::Negative));
        let region = Box2::unbounded();
        let result = BlendSupport::centre_touching(
            [
                (&supports[0], Vec2::ZERO, region),
                (&supports[1], Vec2::ZERO, region),
                (&supports[2], Vec2::ZERO, region),
            ],
            1.0,
            Vec3::ZERO,
        );
        assert_eq!(result, Err(SolveError::Singular));
    }

    #[test]
    fn the_symmetries_move_along_the_edge() {
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
        let t = Symmetry::of(&line).expect("a line");
        assert!(t.motion(2.0).apply_point(Vec3::X).dist(Vec3::new(1.0, 2.0, 0.0)) < 1e-15);
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            1.0,
        ));
        let r = Symmetry::of(&circle).expect("a circle");
        assert!(r.motion(FRAC_PI_2).apply_point(Vec3::X).dist(Vec3::Y) < 1e-15);
        assert!(
            circle
                .eval(FRAC_PI_2)
                .dist(r.motion(FRAC_PI_2).apply_point(circle.eval(0.0)))
                < 1e-15
        );
        let s = sqrt(0.5);
        let tilted = Torus::new(
            Frame::new(Vec3::ZERO, Vec3::new(0.0, s, s), Vec3::X).expect("frame"),
            5.0,
            1.0,
        );
        assert!(!Surface::Torus(tilted).invariant_under(&Symmetry::Rotation(
            Frame::new(Vec3::new(0.0, 5.0, 0.0), Vec3::X, Vec3::Y).expect("frame")
        )));
        assert_eq!(t.shift(Vec3::X, Vec3::new(5.0, 3.0, 1.0)), 3.0);
        assert!((r.shift(Vec3::X, Vec3::new(0.0, -2.0, 7.0)) + FRAC_PI_2).abs() < 1e-15);
        assert!((r.shift(Vec3::new(-1.0, 1e-9, 0.0), Vec3::new(-1.0, -1e-9, 0.0)) - 2e-9).abs() < 1e-15);
    }
    // ---- The chord of a chamfer ----

    fn chamfer(left: f64, right: f64) -> Arc<BlendSection> {
        Arc::new(BlendSection::Chamfer(Law::Constant(left), Law::Constant(right)))
    }

    /// The tolerance of a chord whose direction was not taken as an axis or a radial line: rounding.
    const CHORD_EXACT: f64 = 1e-11;

    /// The general definition every folded chord is tested against: at every u the centre lies at its offset from each
    /// support, along the normal there; the contact points are its feet; the cross section is the straight line through
    /// them with the middle at v = 0; and all curves of the blend run through them on every surface. `tol` holds
    /// everything that lies on a surface, the contact points of a chord taken as an axis or a radial line within half
    /// the linear resolution.
    fn check_chord(b: &Blended, supports: [&Surface; 2], offsets: [f64; 2], us: &[f64], tol: f64) {
        let (vl, vr) = b.contact_places();
        assert!(
            vl < 0.0 && vr > 0.0 && (vl + vr).abs() < CHORD_EXACT,
            "the middle is at v = 0: {vl} and {vr}"
        );
        assert!(b.radius().is_none(), "a chord has no radius");
        assert_eq!(b.size(), offsets[0].max(offsets[1]));
        assert!(!b.contacts_tangential() && !b.edges_smooth());
        for &u in us {
            let m = b.centre_at(u);
            let mut feet = [Vec3::ZERO; 2];
            let sides = [SupportSide::Left, SupportSide::Right];
            for (i, side) in sides.into_iter().enumerate() {
                let contact = b.contact(side, u, u).expect("folded");
                let p = contact.curve.eval(u);
                feet[i] = p;
                assert!(
                    (p.dist(m) - offsets[i]).abs() < tol,
                    "the contact point at the offset: {}",
                    p.dist(m)
                );
                let on = contact.on_support.eval(u);
                assert!(supports[i].eval(on.x, on.y).dist(p) < tol, "the curve on the support");
                let s = contact.on_blend.eval(u);
                assert!(b.surface.eval(s.x, s.y).dist(p) < tol, "the curve on the blend at {u}");
                assert!(b.contact_at(side, u).expect("folded").dist(p) < tol);
                let n = supports[i].normal(on.x, on.y);
                assert!(
                    n.cross(m - p).length() < tol,
                    "the centre lies along the normal of the support"
                );
                let v = if i == 0 { vl } else { vr };
                assert!(
                    b.cross_curve(u).eval(v).dist(p) < tol,
                    "the cross curve ends at the contact point"
                );
                let c = b.cross(u).eval(v);
                assert!(b.surface.eval(c.x, c.y).dist(p) < tol, "the cross curve on the blend");
                assert!(beyond(b, p, u).abs() < tol, "the contact point lies on the chord");
            }
            let curve = b.cross_curve(u);
            assert!(matches!(curve, Curve::Line(_)), "a chord is a line, got {curve:?}");
            assert!(b.cross_circle(u).is_none());
            let (middle, x) = (curve.eval(0.0), curve.derivative(0.0));
            assert!(((feet[0] + feet[1]) * 0.5).dist(middle) < tol, "v = 0 is the middle");
            assert!(
                (feet[1] - feet[0]).normalized().expect("apart").dist(x) < tol,
                "X runs from left to right"
            );
            let (lo, hi) = b.section_range();
            assert!(lo <= vl && vr <= hi, "the range holds the band: {lo}, {hi}");
            for v in [vl, 0.0, vr, 0.25 * vl + 0.75 * vr, 0.5 * (vr + hi)] {
                let s = b.on_surface(u, v);
                let point = b.surface.eval(s.x, s.y);
                assert!(point.dist(curve.eval(v)) < tol, "the surface is the line at v = {v}");
                let place = b.place(point, u);
                assert!((place - Vec2::new(u, v)).length() < tol, "the place at {v}: {place:?}");
                let place = b.place_of(s, u);
                assert!(
                    (place - Vec2::new(u, v)).length() < tol,
                    "the place of parameters at {v}: {place:?}"
                );
            }
            let s = b.on_surface(u, 0.0);
            let n = b.surface.normal(s.x, s.y) * if b.normal_reversed { -1.0 } else { 1.0 };
            assert!(
                n.is_perpendicular_within(x, 1.0, tol),
                "the normal is perpendicular to the chord"
            );
            assert!(n.dot(middle - m) > 0.0, "the normal leaves the centre");
            assert!(
                (beyond(b, middle + n, u) - 1.0).abs() < tol,
                "beyond the chord, positive"
            );
            assert!(beyond(b, m, u) < 0.0, "the centre lies on its own side");
            let section = b.section_through(middle + n, u).expect("folded in closed form");
            assert!(
                (section - u).abs() < tol,
                "the cross section through a point of it: {section} for {u}"
            );
            assert!(
                b.band_folds(u, u + 1.0).is_none() && b.apex().is_none(),
                "a chord does not fold"
            );
            assert_eq!(b.start_places(u).map(|p| p.len()), Some(2));
        }
    }

    /// The contact curves of the chamfer with both offsets r lie on those of the round of radius r: the definition of
    /// the chamfer, and the general case of its contact curves. Each of its surfaces has the same contact curves as a
    /// space curve on every support.
    fn check_contacts_of_round(chord: &Blended, round: &Blended, us: &[f64]) {
        for side in [SupportSide::Left, SupportSide::Right] {
            assert_eq!(chord.pole(side).is_some(), round.pole(side).is_some());
            for &u in us {
                let (a, b) = (
                    chord.contact_at(side, u).expect("folded"),
                    round.contact_at(side, u).expect("folded"),
                );
                assert!(a.dist(b) < 1e-11, "contact point {side:?} at {u}: {a:?} and {b:?}");
                assert!(chord.centre_at(u).dist(round.centre_at(u)) < 1e-11, "the centre at {u}");
            }
        }
    }

    /// A line along +x through the origin between two planes with normals at the angle `a`, their bisector at (0, −1,
    /// 1)/√2. At a = π/2 the normals are −y and z: the edge of a box.
    fn opened_planes(a: f64) -> (Surface, Surface, Curve) {
        let normal = |psi: f64| Vec3::new(0.0, sin(psi), cos(psi));
        let middle = -FRAC_PI_2 / 2.0;
        let left = plane(Vec3::ZERO, normal(middle - a / 2.0));
        let right = plane(Vec3::ZERO, normal(middle + a / 2.0));
        (left, right, Curve::Line(Line::new(Vec3::ZERO, Vec3::X)))
    }

    fn fold_convex(
        left: &Surface,
        right: &Surface,
        edge: &Curve,
        offsets: [f64; 2],
    ) -> Result<Blended, BlendSurfaceError> {
        Surface::blend(
            &support(left, NormalSide::Negative),
            &support(right, NormalSide::Negative),
            &chamfer(offsets[0], offsets[1]),
            edge,
            0.0,
            5.0,
            true,
            SEEDS,
        )
    }

    /// A rod of `radius` about z with its top at z = 3, and the circle of its rim.
    fn rod(radius: f64) -> (Surface, Surface, Curve) {
        let height = 3.0;
        let top = plane(Vec3::new(0.0, 0.0, height), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        let rim = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        (mantle, top, rim)
    }

    const AROUND: [f64; 4] = [0.0, 1.0, 4.0, 7.5];

    #[test]
    fn a_section_knows_its_sizes_over_both_courses_and_a_chamfer_has_no_radius() {
        let round = BlendSection::Circular(Law::Constant(2.0));
        assert_eq!(round.constant_size(), Some(2.0));
        assert_eq!(round.constant_offsets(), Some([2.0, 2.0]));
        let growing = Law::linear(vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 4.0 }]);
        let round_growing = BlendSection::Circular(growing.clone());
        assert_eq!(round_growing.constant_offsets(), None);
        let chord = BlendSection::Chamfer(Law::Constant(2.0), Law::Constant(3.0));
        assert_eq!(chord.constant_size(), None, "two offsets are no radius");
        assert_eq!(chord.constant_offsets(), Some([2.0, 3.0]));
        let same = BlendSection::Chamfer(Law::Constant(2.0), Law::Constant(2.0));
        assert_eq!(same.constant_size(), None, "not even where they are equal");
        assert_eq!((chord.min_size(), chord.max_size()), (2.0, 3.0));
        let beyond = BlendSection::Chamfer(Law::Constant(-0.5), Law::Constant(3.0));
        assert_eq!(
            (beyond.min_size(), beyond.max_size()),
            (3.0, 3.0),
            "the centre beyond a support"
        );
        let mixed = BlendSection::Chamfer(Law::Constant(2.0), growing.clone());
        assert_eq!(mixed.constant_offsets(), None, "one course varies");
        assert_eq!((mixed.min_size(), mixed.max_size()), (1.0, 4.0));
        let swapped = BlendSection::Chamfer(growing, Law::Constant(0.5));
        assert_eq!((swapped.min_size(), swapped.max_size()), (0.5, 4.0));
    }

    #[test]
    fn a_swapped_section_exchanges_the_offsets_of_a_chamfer_and_keeps_a_circle() {
        let round = Arc::new(BlendSection::Circular(Law::Constant(2.0)));
        assert!(Arc::ptr_eq(&BlendSection::swapped(&round), &round));
        let chord = chamfer(1.0, 2.0);
        assert_eq!(BlendSection::swapped(&chord).constant_offsets(), Some([2.0, 1.0]));
        assert!(round.rolls_a_ball() && !chord.rolls_a_ball());
    }

    #[test]
    fn a_part_of_a_chamfer_is_a_chamfer_with_both_courses_restricted() {
        let whole = Law::linear(vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 }]);
        let section = BlendSection::Chamfer(whole.clone(), Law::Constant(2.0));
        let part = section.restricted(0.5, 1.0);
        let BlendSection::Chamfer(left, right) = part.as_ref() else {
            panic!("a chamfer, got {part:?}")
        };
        assert_eq!(left.at(0.0), whole.at(0.5));
        assert_eq!(left.at(1.0), whole.at(1.0));
        assert_eq!(*right, Law::Constant(2.0));
    }

    #[test]
    fn the_hash_of_a_section_tells_its_kind_and_the_order_of_its_offsets() {
        let hash = |s: &BlendSection| {
            let mut state = pm_numerics::StableHasher::new();
            s.bit_hash(&mut state);
            state.finish()
        };
        let chord = BlendSection::Chamfer(Law::Constant(2.0), Law::Constant(3.0));
        let flipped = BlendSection::Chamfer(Law::Constant(3.0), Law::Constant(2.0));
        assert_eq!(hash(&chord), hash(&chord.clone()));
        assert_ne!(hash(&chord), hash(&flipped));
        let round = BlendSection::Circular(Law::Constant(2.0));
        let equal = BlendSection::Chamfer(Law::Constant(2.0), Law::Constant(2.0));
        assert_ne!(hash(&round), hash(&equal));
    }

    #[test]
    fn the_edge_of_a_box_chamfers_to_a_plane_through_the_feet_of_the_centre() {
        let (left, right, edge) = opened_planes(FRAC_PI_2);
        let b = fold_convex(&left, &right, &edge, [R, R]).expect("folds");
        assert!(matches!(b.surface, Surface::Plane(_)), "a plane, got {:?}", b.surface);
        assert!(b.centre_at(3.0).dist(Vec3::new(3.0, R, -R)) < 1e-14);
        // Left the plane of normal −y at (y, z) = (0, −R), right the one of normal z at (R, 0).
        assert!(
            b.contact_at(SupportSide::Left, 3.0)
                .expect("folded")
                .dist(Vec3::new(3.0, 0.0, -R))
                < 1e-14
        );
        assert!(
            b.contact_at(SupportSide::Right, 3.0)
                .expect("folded")
                .dist(Vec3::new(3.0, R, 0.0))
                < 1e-14
        );
        let (vl, vr) = b.contact_places();
        assert!((vr - vl - R * sqrt(2.0)).abs() < 1e-13, "the width of the band is w√2");
        check_chord(&b, [&left, &right], [R, R], &[-3.0, 0.0, 2.5, 7.0], CHORD_EXACT);
    }

    #[test]
    fn a_chord_answers_its_range_and_side_where_a_circle_answers_its_own() {
        let (left, right, edge) = opened_planes(FRAC_PI_2);
        let round = Surface::blend(
            &support(&left, NormalSide::Negative),
            &support(&right, NormalSide::Negative),
            &section(R),
            &edge,
            0.0,
            5.0,
            true,
            SEEDS,
        )
        .expect("folds");
        assert_eq!(round.radius(), Some(R));
        assert_eq!(round.size(), R);
        assert_eq!(round.section_range(), (-PI, PI));
        assert!(round.contacts_tangential() && round.edges_smooth());
        assert!(round.cross_circle(1.0).is_some());
        // The edge lies r(√2 − 1) beyond the ball.
        let beyond_ball = beyond(&round, Vec3::new(2.0, 0.0, 0.0), 2.0);
        assert!((beyond_ball - R * (sqrt(2.0) - 1.0)).abs() < 1e-13, "{beyond_ball}");
        let b = fold_convex(&left, &right, &edge, [R, R]).expect("folds");
        let width = R * sqrt(2.0);
        let (lo, hi) = b.section_range();
        assert!((lo + width * (0.5 + CHORD_RANGE_MARGIN)).abs() < 1e-13);
        assert!((hi - width * (0.5 + CHORD_RANGE_MARGIN)).abs() < 1e-13);
        // The edge lies r/√2 beyond the chord: the corner a chamfer takes off, half the diagonal of the square.
        let beyond_chord = beyond(&b, Vec3::new(2.0, 0.0, 0.0), 2.0);
        assert!((beyond_chord - R / sqrt(2.0)).abs() < 1e-13, "{beyond_chord}");
        let region = b.surface_region((1.0, 2.0), (lo, hi));
        assert!(
            (region.min - Vec2::new(1.0, lo)).length() < 1e-13 && (region.max - Vec2::new(2.0, hi)).length() < 1e-13
        );
    }

    #[test]
    fn a_chamfer_with_equal_offsets_has_the_contact_curves_of_the_round_of_that_radius() {
        let us = [-1.0, 0.0, 2.0, 4.5];
        for a in [0.4, FRAC_PI_2, 2.2] {
            let (left, right, edge) = opened_planes(a);
            let chord = fold_convex(&left, &right, &edge, [R, R]).expect("folds");
            let round = Surface::blend(
                &support(&left, NormalSide::Negative),
                &support(&right, NormalSide::Negative),
                &section(R),
                &edge,
                0.0,
                5.0,
                true,
                SEEDS,
            )
            .expect("folds");
            check_contacts_of_round(&chord, &round, &us);
        }
        let (mantle, top, rim) = rod(5.0);
        for w in [0.5, 2.0, 5.0] {
            let chord = fold_convex(&mantle, &top, &rim, [w, w]).expect("folds");
            let round = Surface::blend(
                &support(&mantle, NormalSide::Negative),
                &support(&top, NormalSide::Negative),
                &section(w),
                &rim,
                0.0,
                TAU,
                true,
                SEEDS,
            )
            .expect("folds");
            check_contacts_of_round(&chord, &round, &us);
        }
    }

    #[test]
    fn edge_case_1_a_nearly_flat_edge_gives_a_narrow_chord_and_below_the_minimum_size_fails() {
        // The contact points lie w·tan(a/2) from the edge: 5e-4 at a = 1e-3 and w = 1, valid and narrow.
        let (left, right, edge) = opened_planes(1e-3);
        let b = fold_convex(&left, &right, &edge, [1.0, 1.0]).expect("a narrow band");
        assert!(matches!(b.surface, Surface::Plane(_)));
        let reach = 1.0 * pm_numerics::tan(0.5e-3);
        let at = b.contact_at(SupportSide::Right, 0.0).expect("folded");
        assert!((at.length() - reach).abs() < 1e-12, "{}", at.length());
        check_chord(&b, [&left, &right], [1.0, 1.0], &[0.0, 2.0], CHORD_EXACT);
        // A band below the minimum size fails as too small, not with noise: 5e-5 wide.
        let (left, right, edge) = opened_planes(5e-5);
        assert_eq!(
            fold_convex(&left, &right, &edge, [1.0, 1.0]),
            Err(BlendSurfaceError::TooNarrow(0.0))
        );
        // Flat: the offsets are one line, no section at all.
        let (left, right, edge) = opened_planes(0.0);
        assert_eq!(
            fold_convex(&left, &right, &edge, [1.0, 1.0]),
            Err(BlendSurfaceError::NoSection(0.0))
        );
    }

    #[test]
    fn edge_case_2_a_blade_has_no_section_instead_of_a_huge_centre_of_noise() {
        // At an angle of 0.1 between the faces the contact points lie about 20 w from the edge, decided.
        let (left, right, edge) = opened_planes(PI - 0.1);
        let b = fold_convex(&left, &right, &edge, [1.0, 1.0]).expect("a decided blade");
        let reach = pm_numerics::tan((PI - 0.1) / 2.0);
        assert!((b.contact_at(SupportSide::Left, 0.0).expect("folded").length() - reach).abs() < 1e-9);
        // At 1e-4 the centre lies 2 · 10⁴ w off and moves by more than the linear resolution with the direction of a
        // support at the angular resolution.
        let (left, right, edge) = opened_planes(PI - 1e-4);
        assert_eq!(
            fold_convex(&left, &right, &edge, [1.0, 1.0]),
            Err(BlendSurfaceError::NoSection(0.0))
        );
        // Exactly antiparallel: the offsets never meet.
        let (left, right, edge) = (
            plane(Vec3::ZERO, Vec3::Z),
            plane(Vec3::ZERO, -Vec3::Z),
            Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
        );
        assert_eq!(
            fold_convex(&left, &right, &edge, [1.0, 1.0]),
            Err(BlendSurfaceError::NoSection(0.0))
        );
    }

    #[test]
    fn edge_case_3_a_concave_edge_fills_the_throat_with_the_same_formula() {
        let floor = plane(Vec3::ZERO, Vec3::Z);
        let wall = plane(Vec3::ZERO, Vec3::X);
        let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
        let b = Surface::blend(
            &support(&wall, NormalSide::Positive),
            &support(&floor, NormalSide::Positive),
            &chamfer(R, 3.0),
            &edge,
            0.0,
            5.0,
            true,
            SEEDS,
        )
        .expect("folds");
        assert!(matches!(b.surface, Surface::Plane(_)));
        // The centre in the air, at the offsets from wall and floor.
        assert!(b.centre_at(1.0).dist(Vec3::new(R, 1.0, 3.0)) < 1e-14);
        assert!(
            b.contact_at(SupportSide::Left, 1.0)
                .expect("folded")
                .dist(Vec3::new(0.0, 1.0, 3.0))
                < 1e-14
        );
        assert!(
            b.contact_at(SupportSide::Right, 1.0)
                .expect("folded")
                .dist(Vec3::new(R, 1.0, 0.0))
                < 1e-14
        );
        // The edge lies beyond the chord, seen from the centre: the throat it fills.
        assert!(beyond(&b, Vec3::new(0.0, 1.0, 0.0), 1.0) > 0.0);
        check_chord(&b, [&wall, &floor], [R, 3.0], &[0.0, 1.0, 4.0], CHORD_EXACT);
    }

    #[test]
    #[should_panic(expected = "the left support of a blend lies at negative place")]
    fn supports_given_in_the_wrong_order_are_a_bug_of_the_caller() {
        let (left, right, edge) = opened_planes(FRAC_PI_2);
        let _ = fold_convex(&right, &left, &edge, [R, R]);
    }

    #[test]
    fn edge_case_4_an_offset_of_the_radius_of_a_rod_ends_in_an_apex_and_more_has_no_section() {
        let radius = 5.0;
        let (mantle, top, rim) = rod(radius);
        let tip = Vec3::new(0.0, 0.0, 3.0);
        for w in [radius, radius - 0.9 * ON_AXIS, radius + 0.9 * ON_AXIS] {
            let b = fold_convex(&mantle, &top, &rim, [w, w]).expect("a cone to its apex");
            let Surface::Cone(cone) = &b.surface else {
                panic!("a cone, got {:?}", b.surface)
            };
            assert!(b.pole(SupportSide::Left).is_none());
            let pole = b
                .pole(SupportSide::Right)
                .expect("the contact curve on the top is a point");
            assert!(pole.dist(tip) < 1e-12, "exactly on the axis: {pole:?}");
            assert!(
                cone.apex().dist(tip) < 1e-12,
                "the apex of the cone is the pole: {:?}",
                cone.apex()
            );
            // The contact curve on the wall stays a curve; the other side has none to ask for.
            let wall = b.contact(SupportSide::Left, 0.0, 1.0).expect("exact");
            assert!((wall.curve.eval(1.0).z - (3.0 - w)).abs() < 1e-12);
            let s = b.on_surface(2.0, b.contact_places().1);
            assert!(b.surface.eval(s.x, s.y).dist(tip) < 1e-11, "the band ends in the apex");
        }
        // Just above the axis a tiny circle: a contact curve on the top, whose edge the check of the body measures.
        let b = fold_convex(&mantle, &top, &rim, [radius - 2.0 * ON_AXIS; 2]).expect("a tiny circle");
        assert!(b.pole(SupportSide::Right).is_none());
        let small = b.contact(SupportSide::Right, 0.0, TAU).expect("exact");
        let Curve::Circle(circle) = &small.curve else {
            panic!("a circle, got {:?}", small.curve)
        };
        assert!((circle.radius() - 2.0 * ON_AXIS).abs() < 1e-11);
        check_chord(&b, [&mantle, &top], [radius - 2.0 * ON_AXIS; 2], &AROUND, 1e-10);
        // Beyond the axis: no second nappe, no lemon.
        for w in [radius + 1.1 * ON_AXIS, radius + 0.1, 2.0 * radius] {
            assert_eq!(
                fold_convex(&mantle, &top, &rim, [w, w]),
                Err(BlendSurfaceError::NoSection(0.0)),
                "w = {w}"
            );
        }
    }

    #[test]
    fn edge_case_5_an_offset_past_the_radius_of_a_bore_has_no_section() {
        let radius = 4.0;
        let bore = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        let cut = plane(Vec3::ZERO, Vec3::Y);
        let generator = Curve::Line(Line::new(Vec3::new(radius, 0.0, 0.0), Vec3::Z));
        let fold = |w: f64| {
            Surface::blend(
                &support(&bore, NormalSide::Negative),
                &support(&cut, NormalSide::Positive),
                &chamfer(w, w),
                &generator,
                0.0,
                5.0,
                true,
                SEEDS,
            )
        };
        let b = fold(1.0).expect("fits");
        assert!(matches!(b.surface, Surface::Plane(_)));
        check_chord(&b, [&bore, &cut], [1.0, 1.0], &[0.0, 3.0], CHORD_EXACT);
        // The offset of the wall inward has the radius 4 − w: it misses the offset of the plane from w = 2 on, and
        // from w = 4 on it is no circle.
        for w in [2.1, radius, 6.0] {
            assert_eq!(fold(w), Err(BlendSurfaceError::NoSection(0.0)), "w = {w}");
        }
    }

    /// The two cones of half angle π/4 through a circle of radius 6 about `axis`: one widens along the axis, the other
    /// against it. Their generators stand at a right angle, with the bisector along the axis or the radial direction.
    fn two_cones(axis: Vec3) -> (Surface, Surface, Curve) {
        let x = axis.any_perpendicular().normalized().expect("a unit vector");
        let origin = Vec3::new(1.0, -2.0, 0.5);
        let cone = |z: Vec3, half_angle: f64| {
            Surface::Cone(Cone::new(Frame::new(origin, z, x).expect("frame"), 6.0, half_angle))
        };
        let circle = Curve::Circle(Circle::new(Frame::new(origin, axis, x).expect("frame"), 6.0));
        (cone(axis, FRAC_PI_2 / 2.0), cone(-axis, FRAC_PI_2 / 2.0), circle)
    }

    /// Axes in general position, whose components carry rounding into every product.
    fn turned_axes() -> Vec<Vec3> {
        [
            Vec3::Z,
            Vec3::new(1.0, 1.0, 1.0),
            Vec3::new(-0.3, 0.7, 0.2),
            Vec3::new(0.91, -0.13, -0.47),
            Vec3::new(1e-3, 2.0, -3.0),
        ]
        .map(|a| a.normalized().expect("not zero"))
        .to_vec()
    }

    #[test]
    fn edge_case_6_a_chord_along_the_axis_within_rounding_is_a_cylinder_not_a_huge_cone() {
        for axis in turned_axes() {
            let (up, down, circle) = two_cones(axis);
            // The centre beside the waist of the two cones, out in the radial direction: the chord runs along the axis.
            let b = Surface::blend(
                &support(&up, NormalSide::Positive),
                &support(&down, NormalSide::Positive),
                &chamfer(1.0, 1.0),
                &circle,
                0.3,
                1.3,
                true,
                SEEDS,
            )
            .expect("folds");
            let Surface::Cylinder(c) = &b.surface else {
                panic!("a cylinder about {axis:?}, got {:?}", b.surface)
            };
            assert!((c.radius() - (6.0 + 1.0 / sqrt(2.0))).abs() < 1e-12);
            check_chord(&b, [&up, &down], [1.0, 1.0], &AROUND, LINEAR_RESOLUTION);
        }
    }

    #[test]
    fn edge_case_6_a_chord_slightly_off_the_axis_stays_a_true_cone() {
        let origin = Vec3::new(0.0, 0.0, 0.0);
        let cone = |z: Vec3, half_angle: f64| {
            Surface::Cone(Cone::new(
                Frame::new(origin, z, Vec3::X).expect("frame"),
                6.0,
                half_angle,
            ))
        };
        // Tilting one support by an angle turns the chord by half of it; over a band of about √2 that departs by far
        // more than the linear resolution, and the cone is real.
        let (up, down) = (cone(Vec3::Z, FRAC_PI_2 / 2.0 + 1e-2), cone(-Vec3::Z, FRAC_PI_2 / 2.0));
        let circle = Curve::Circle(Circle::new(Frame::new(origin, Vec3::Z, Vec3::X).expect("frame"), 6.0));
        let b = Surface::blend(
            &support(&up, NormalSide::Positive),
            &support(&down, NormalSide::Positive),
            &chamfer(1.0, 1.0),
            &circle,
            0.0,
            1.0,
            true,
            SEEDS,
        )
        .expect("folds");
        assert!(matches!(b.surface, Surface::Cone(_)), "a cone, got {:?}", b.surface);
        check_chord(&b, [&up, &down], [1.0, 1.0], &AROUND, CHORD_EXACT);
    }

    #[test]
    fn edge_case_7_the_range_of_a_chord_ends_at_the_apex_of_its_cone() {
        let radius = 5.0;
        let (mantle, top, rim) = rod(radius);
        for w in [radius, radius - 1e-3, 4.0] {
            let b = fold_convex(&mantle, &top, &rim, [w, w]).expect("a cone");
            let Surface::Cone(cone) = &b.surface else {
                panic!("a cone, got {:?}", b.surface)
            };
            let (lo, hi) = b.section_range();
            let (vl, vr) = b.contact_places();
            assert!(
                lo < vl && vr <= hi,
                "the band lies in the range: {lo}, {vl}, {vr}, {hi}"
            );
            // The contact point on the top has the smaller radius: the range stops at the apex beyond it, which lies
            // nearer than the margin.
            let (a, z) = (b.on_surface(0.0, lo), b.on_surface(0.0, hi));
            let (lowest, highest) = (a.y.min(z.y), a.y.max(z.y));
            assert!(
                lowest >= cone.apex_v(),
                "{lowest} is beyond the apex at {}",
                cone.apex_v()
            );
            assert!(
                (lowest - cone.apex_v()).abs() < 1e-12,
                "the range reaches the apex: {lowest}"
            );
            assert!(highest > cone.apex_v());
            let region = Box2::from_points([a, z]);
            let domain = b.surface.domain(region);
            assert_eq!(domain.range, region, "the domain of the surface does not cut the range");
        }
        // At the rim of a bore the chord widens towards the top: the apex lies far off, and both margins stand. The
        // centre lies in the material, outside the wall, so left and right exchange against the rod.
        let wall = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        let b = Surface::blend(
            &support(&top, NormalSide::Negative),
            &support(&wall, NormalSide::Positive),
            &chamfer(1.0, 1.0),
            &rim,
            0.0,
            TAU,
            true,
            SEEDS,
        )
        .expect("a cone");
        let (lo, hi) = b.section_range();
        let width = b.contact_places().1 - b.contact_places().0;
        assert!(
            (hi - lo - width * (1.0 + 2.0 * CHORD_RANGE_MARGIN)).abs() < 1e-12,
            "both margins stand"
        );
    }

    #[test]
    fn edge_case_8_a_radial_chord_is_a_ring_in_a_plane_with_circles_about_its_centre() {
        for axis in turned_axes() {
            let (up, down, circle) = two_cones(axis);
            // The centre above the bottom of the groove of the two cones: the chord runs radially.
            let b = Surface::blend(
                &support(&down, NormalSide::Positive),
                &support(&up, NormalSide::Negative),
                &chamfer(1.0, 1.0),
                &circle,
                0.3,
                1.3,
                true,
                SEEDS,
            )
            .expect("folds");
            let Surface::Plane(p) = &b.surface else {
                panic!("a plane about {axis:?}, got {:?}", b.surface)
            };
            check_chord(&b, [&down, &up], [1.0, 1.0], &AROUND, LINEAR_RESOLUTION);
            // No seam and no apex: the plane is not periodic, the symmetry says it is a ring.
            assert_eq!(b.surface.periods(), (None, None));
            assert!(matches!(b.symmetry, Some(Symmetry::Rotation(_))));
            assert!(b.pole(SupportSide::Left).is_none() && b.pole(SupportSide::Right).is_none());
            let inner = sqrt(2.0) / 2.0;
            for (side, radius) in [(SupportSide::Left, 6.0 - inner), (SupportSide::Right, 6.0 + inner)] {
                let c = b.contact(side, 0.0, TAU).expect("exact");
                let PCurve::Circle2(on_blend) = &c.on_blend else {
                    panic!("a circle about the centre, got {:?}", c.on_blend)
                };
                assert!((on_blend.radius() - radius).abs() < LINEAR_RESOLUTION);
                assert_eq!(on_blend.frame().origin(), Vec2::ZERO);
                assert!((c.on_blend.eval(0.0) - c.on_blend.eval(TAU)).length() < 1e-13, "closed");
                for u in [0.0, 2.0, 5.0] {
                    assert!(
                        p.eval(c.on_blend.eval(u).x, c.on_blend.eval(u).y).dist(c.curve.eval(u)) < LINEAR_RESOLUTION
                    );
                }
                let PCurve::Line2(_) = b.cross(1.0) else {
                    panic!("a radial line, got {:?}", b.cross(1.0))
                };
            }
            // Beyond a turn the place unrolls next to the u asked about.
            let s = b.on_surface(7.0, 0.1);
            assert!((b.place_of(s, 7.0) - Vec2::new(7.0, 0.1)).length() < 1e-12);
            assert!((b.place_of(s, 7.0 - TAU) - Vec2::new(7.0 - TAU, 0.1)).length() < 1e-12);
            // The corners of a quarter of the ring do not show its outer arc; the region holds it.
            let (lo, hi) = b.section_range();
            let (a, z) = (0.1, 0.1 + FRAC_PI_2 + 0.5);
            let region = b.surface_region((a, z), (lo, hi));
            for k in 0..=32 {
                let u = a + (z - a) * f64::from(k) / 32.0;
                for v in [lo, 0.0, hi] {
                    assert!(region.expanded(1e-12).contains(b.on_surface(u, v)), "at ({u}, {v})");
                }
            }
            // Its range ends at the centre of the ring only where the margin reaches it.
            assert!(lo > -6.0 && hi > 0.0);
            // The box of a whole contact circle has corners far beyond it and holds the centre: the places across it
            // reach from the centre to the corners, and hold the band.
            let (vl, vr) = b.contact_places();
            let rim = b.contact(SupportSide::Right, 0.0, TAU).expect("exact").on_blend;
            let (near, far) = b.places_across(rim.bounding_box(0.0, TAU), 0.0);
            assert!(near <= vl && vr <= far, "{near}, {far} around {vl}, {vr}");
        }
    }

    #[test]
    fn the_range_of_a_ring_ends_at_its_centre() {
        // A narrow ring with a band wider than its inner radius: the margin would reach beyond the centre.
        let origin = Vec3::ZERO;
        let cone = |z: Vec3| {
            Surface::Cone(Cone::new(
                Frame::new(origin, z, Vec3::X).expect("frame"),
                2.0,
                FRAC_PI_2 / 2.0,
            ))
        };
        let (up, down) = (cone(Vec3::Z), cone(-Vec3::Z));
        let circle = Curve::Circle(Circle::new(Frame::new(origin, Vec3::Z, Vec3::X).expect("frame"), 2.0));
        let b = Surface::blend(
            &support(&down, NormalSide::Positive),
            &support(&up, NormalSide::Negative),
            &chamfer(1.5, 1.5),
            &circle,
            0.0,
            TAU,
            true,
            SEEDS,
        )
        .expect("folds");
        assert!(matches!(b.surface, Surface::Plane(_)), "a plane, got {:?}", b.surface);
        // ρ(M) = 2: the range stops at v = −2, inside the margin of the band of width 3 / √2 · √2 = 2.12...
        let (lo, _) = b.section_range();
        assert!((lo + 2.0).abs() < LINEAR_RESOLUTION, "{lo}");
    }

    #[test]
    fn a_centre_beyond_a_support_keeps_the_feet_at_their_lengths_and_the_chord_its_sides() {
        // The wedge θ = π − a is narrow: the lengths 1 and 5 along the supports put the centre beyond one of them.
        let a = 2.0 * PI / 3.0;
        let (left, right, edge) = opened_planes(a);
        let wedge = PI - a;
        let (c, s) = (cos(wedge), sin(wedge));
        for [on_right, on_left] in [[1.0, 5.0], [5.0, 1.0]] {
            // With the wedge: l = (c_R − c_L cos θ) / sin θ and r = (c_L − c_R cos θ) / sin θ.
            let offsets = [(on_right - on_left * c) / s, (on_left - on_right * c) / s];
            assert!(offsets[0] < 0.0 || offsets[1] < 0.0, "{offsets:?}");
            let b = fold_convex(&left, &right, &edge, offsets).expect("folds");
            assert!(matches!(b.surface, Surface::Plane(_)));
            let (vl, vr) = b.contact_places();
            assert!(
                vl < 0.0 && vr > 0.0,
                "the left support at negative place: {vl} and {vr}"
            );
            for u in [0.0, 1.0, 4.0] {
                let length = |side: SupportSide| b.contact_at(side, u).expect("folded").dist(edge.eval(u));
                assert!((length(SupportSide::Right) - on_right).abs() < CHORD_EXACT, "{u}");
                assert!((length(SupportSide::Left) - on_left).abs() < CHORD_EXACT, "{u}");
            }
        }
    }

    #[test]
    fn edge_case_9_different_offsets_keep_the_feet_and_the_chord_on_any_supports() {
        // At an oblique edge: the centre at the distances 1 and 2.5, the contact points the feet.
        for a in [0.7, FRAC_PI_2, 2.4] {
            let (left, right, edge) = opened_planes(a);
            let b = fold_convex(&left, &right, &edge, [1.0, 2.5]).expect("folds");
            assert!(matches!(b.surface, Surface::Plane(_)));
            check_chord(&b, [&left, &right], [1.0, 2.5], &[0.0, 1.0, 4.0], CHORD_EXACT);
            let flipped = fold_convex(&left, &right, &edge, [2.5, 1.0]).expect("folds");
            check_chord(&flipped, [&left, &right], [2.5, 1.0], &[0.0, 3.0], CHORD_EXACT);
            let (at, other) = (
                b.contact_at(SupportSide::Left, 1.0).expect("folded"),
                flipped.contact_at(SupportSide::Left, 1.0).expect("folded"),
            );
            assert!(at.dist(other) > 0.1, "the sides are not exchangeable");
        }
        // On a curved support about an axis: the rim of a rod; the chord is the generator of a cone.
        let (mantle, top, rim) = rod(5.0);
        let b = fold_convex(&mantle, &top, &rim, [1.0, 2.5]).expect("folds");
        assert!(matches!(b.surface, Surface::Cone(_)), "a cone, got {:?}", b.surface);
        // Offset 1 from the wall and 2.5 from the top: the centre at (4, 0.5), the feet (5, 0.5) and (4, 3).
        assert!(
            b.contact_at(SupportSide::Left, 0.0)
                .expect("folded")
                .dist(Vec3::new(5.0, 0.0, 0.5))
                < 1e-12
        );
        assert!(
            b.contact_at(SupportSide::Right, 0.0)
                .expect("folded")
                .dist(Vec3::new(4.0, 0.0, 3.0))
                < 1e-12
        );
        check_chord(&b, [&mantle, &top], [1.0, 2.5], &AROUND, CHORD_EXACT);
        // On a cylinder along a translation: two generators on a cylinder and a plane.
        let radius = 4.0;
        let bore = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            radius,
        ));
        let cut = plane(Vec3::ZERO, Vec3::Y);
        let generator = Curve::Line(Line::new(Vec3::new(radius, 0.0, 0.0), Vec3::Z));
        let b = Surface::blend(
            &support(&bore, NormalSide::Negative),
            &support(&cut, NormalSide::Positive),
            &chamfer(0.5, 1.0),
            &generator,
            0.0,
            5.0,
            true,
            SEEDS,
        )
        .expect("folds");
        assert!(matches!(b.surface, Surface::Plane(_)));
        check_chord(&b, [&bore, &cut], [0.5, 1.0], &[0.0, 3.0], CHORD_EXACT);
        // The chord is not perpendicular to the direction from the centre to its middle.
        let curve = b.cross_curve(0.0);
        let (middle, x) = (curve.eval(0.0), curve.derivative(0.0));
        assert!(
            (middle - b.centre_at(0.0)).dot(x).abs() > 0.1,
            "the shoulder is the normal of the chord, not M − C"
        );
    }

    /// The chamfer of the circle `rim` against the round of the same radius: the nearer of the two meetings of the
    /// offsets, the same in both.
    fn check_rotation_support(support_a: &Surface, top: &Surface, rim: &Curve, w: f64) {
        let chord = fold_convex(support_a, top, rim, [w, w]).expect("folds");
        check_chord(&chord, [support_a, top], [w, w], &AROUND, 1e-10);
        let round = Surface::blend(
            &support(support_a, NormalSide::Negative),
            &support(top, NormalSide::Negative),
            &section(w),
            rim,
            0.0,
            TAU,
            true,
            SEEDS,
        )
        .expect("folds");
        check_contacts_of_round(&chord, &round, &AROUND);
        let unequal = fold_convex(support_a, top, rim, [w, 1.5 * w]).expect("folds");
        check_chord(&unequal, [support_a, top], [w, 1.5 * w], &AROUND, 1e-10);
    }

    #[test]
    fn edge_case_10_supports_about_the_axis_take_the_nearer_of_two_meetings_as_a_round_does() {
        // The cap of a sphere of radius 8 about the origin cut by the plane z = 3.
        let h: f64 = 3.0;
        let (big, top_at) = (8.0, Vec3::new(0.0, 0.0, h));
        let ball = Surface::Sphere(Sphere::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            big,
        ));
        let top = plane(top_at, Vec3::Z);
        let rim = Curve::Circle(Circle::new(
            Frame::new(top_at, Vec3::Z, Vec3::X).expect("frame"),
            sqrt(big * big - h * h),
        ));
        check_rotation_support(&ball, &top, &rim, 0.5);
        // A torus cut at a latitude of its outside.
        let (major, minor, latitude): (f64, f64, f64) = (10.0, 3.0, 0.6);
        let z = minor * sin(latitude);
        let torus = Surface::Torus(Torus::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            major,
            minor,
        ));
        let top_at = Vec3::new(0.0, 0.0, z);
        let top = plane(top_at, Vec3::Z);
        let rim = Curve::Circle(Circle::new(
            Frame::new(top_at, Vec3::Z, Vec3::X).expect("frame"),
            major + minor * cos(latitude),
        ));
        check_rotation_support(&torus, &top, &rim, 0.5);
        // A cone narrowing towards its flat top, with the normal outward.
        let top_at = Vec3::new(0.0, 0.0, 4.0);
        let cone = Surface::Cone(Cone::new(
            Frame::new(top_at, -Vec3::Z, Vec3::X).expect("frame"),
            6.0,
            0.4,
        ));
        let top = plane(top_at, Vec3::Z);
        let rim = Curve::Circle(Circle::new(Frame::new(top_at, Vec3::Z, Vec3::X).expect("frame"), 6.0));
        check_rotation_support(&cone, &top, &rim, 0.5);
    }

    #[test]
    fn edge_case_11_contact_points_on_each_other_fail_cleanly() {
        // A cylinder of radius 4 touching a plane along a generator: the offsets touch where the feet fall into the
        // edge. There is no chord, and no direction to normalize.
        let radius = 4.0;
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::new(0.0, 0.0, radius), Vec3::X, Vec3::Y).expect("frame"),
            radius,
        ));
        let touching = plane(Vec3::ZERO, Vec3::Z);
        let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let b = Surface::blend(
            &support(&cylinder, NormalSide::Negative),
            &support(&touching, NormalSide::Positive),
            &chamfer(1.0, 1.0),
            &edge,
            0.0,
            5.0,
            true,
            SEEDS,
        );
        assert_eq!(b, Err(BlendSurfaceError::TooNarrow(0.0)));
    }

    #[test]
    fn a_chamfer_that_does_not_fold_is_procedural_and_with_a_varying_course_refused_visibly() {
        let (left, right, line) = opened_planes(FRAC_PI_2);
        let refused = Err(BlendSurfaceError::Unsupported);
        // The caller does not say the edge lies on the supports.
        let not_on = Surface::blend(
            &support(&left, NormalSide::Negative),
            &support(&right, NormalSide::Negative),
            &chamfer(1.0, 1.0),
            &line,
            0.0,
            5.0,
            false,
            SEEDS,
        )
        .expect("a chord between two planes");
        assert!(matches!(&not_on.surface, Surface::Blend(b) if b.is_chord()));
        assert_eq!(not_on.radius(), None);
        // A course that varies.
        let growing = Law::linear(vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 }]);
        let varying = Surface::blend(
            &support(&left, NormalSide::Negative),
            &support(&right, NormalSide::Negative),
            &Arc::new(BlendSection::Chamfer(growing, Law::Constant(1.0))),
            &line,
            0.0,
            5.0,
            true,
            SEEDS,
        );
        assert_eq!(varying, refused);
        // The constructor of the procedural surface itself.
        let direct = BlendSurface::new(
            support(&left, NormalSide::Negative),
            support(&right, NormalSide::Negative),
            Arc::new(BlendSection::Chamfer(
                Law::linear(vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 }]),
                Law::Constant(1.0),
            )),
            line,
            0.0,
            5.0,
            SEEDS,
        );
        assert_eq!(direct.err(), Some(BlendSurfaceError::Unsupported));
    }
}
