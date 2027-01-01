//! The surface of a blend between two supports: the cross section of a rolling ball, the chord of a chamfer or the
//! conic arc between the contact points of a ball along an edge, folded to an analytic type (for a conic the extrusion
//! or the sweep of its arc) where the edge and both supports keep the same shape under a motion along the edge, the
//! sphere of a ball that stands still on a closed edge turned about its own axis where the path of its centres is a
//! point ([`Blended::standing`]), otherwise a fitted [`BlendSurface`] or a curvature strip with its two spring PCurves.

use crate::{BlendDefinition, CurvatureStrip, SectionRejection, SectionStop};
use std::cmp::Ordering;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, CORRECTOR_TARGET, Comparison, JetScalar, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR,
    MODEL_EXTENT, Newton, Range, Roots, SolveError, TracedPoints, TracedPolyline, Transform, Vec2, Vec3, atan2,
    clamp_exact, classify, compare_exact, compare_with_tolerance, cos, equal_exact, floored_tolerance, larger_exact,
    largest_exact, part_bounds, second_order_reach, sin, sinc, smaller_exact, smallest_exact,
};
use pm_trace::{Module, Tagged, Trace, TraceValue};

use crate::blend_ball::{
    Standing, StandingBall, Touch, WINDING_STEPS, crossed_once, edge_in_half_plane, meridian_crossing,
};
use crate::blend_conic::ConicArc;
use crate::blend_curvature::{CurvatureArc, SpringJet};
use crate::blend_surface::{
    BlendGuide, BlendStart, BlendSurface, BlendSurfaceError, CHORD_PLACE_REACH, CrossSection, SectionProfile,
};
use crate::blend_trace::{DRAWN_CHORDS, DRAWN_STATIONS, drawn_curve};
use crate::circle::Circle;
use crate::circle2::Circle2;
use crate::cone::Cone;
use crate::curve::Curve;
use crate::curve_support::CurveSupport;
use crate::cylinder::Cylinder;
use crate::derivatives::CurveDerivatives;
use crate::domain::{DomainLimit, SurfaceSide};
use crate::eval::{CurveEval, PCurveEval, SurfaceEval};
use crate::extrusion::ExtrusionSurface;
use crate::frame::{Frame, Frame2};
use crate::line::Line;
use crate::line2::Line2;
use crate::pcurve::PCurve;
use crate::periodic::unroll;
use crate::plane::Plane;
use crate::run_course::RunCourse;
use crate::sphere::Sphere;
use crate::surface::Surface;
use crate::surface_curve::SurfaceCurve;
use crate::sweep_surface::{SweepSurface, Twist};
use crate::torus::Torus;
use crate::wave::{Wave, WaveZeros};

/// How near the axis of a folded blend the centre of its ball or a contact point lies on it: half the linear
/// resolution. On the axis the torus is taken for a sphere and its circle of contact for a pole, one object for what
/// is a circle of up to this radius: the blends next to it end on that circle, and the sphere and the pole have to
/// hold all of it within the linear resolution, the tolerance of a vertex there. So it is its diameter, not its radius,
/// that meets the resolution.
pub const ON_AXIS: f64 = LINEAR_RESOLUTION / 2.0;

/// How far the range of a chord reaches beyond each contact point, in widths of the band ([`Blended::section_range`]):
/// one width, twice the half width that a cut of the band asks for around it, so that a region of a cut always lies in
/// the range. A chord is a straight line, and nothing but such a region asks for it beyond the band. Depends on nothing
/// else.
pub const CHORD_RANGE_MARGIN: f64 = 1.0;

/// The narrowest band of a chord that is built: the minimum size of a feature at the linear resolution, the tolerance
/// of an exact curve. Its contact curves lie closer than that and are not two edges of a face; below it the blend fails
/// with [`BlendSurfaceError::TooNarrow`].
pub const MIN_CHORD_WIDTH: f64 = MIN_FEATURE_FACTOR * LINEAR_RESOLUTION;

/// A support point of a course: a value at a fraction of the arc length of the edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    /// The fraction of the arc length, from 0 to 1.
    pub at: f64,
    /// The value there.
    pub value: f64,
}

/// The course of a parameter of a cross section along its edge, over the fraction of the arc length from 0 to 1 and
/// continued beyond it. Every course is one polynomial in the fraction: a blend surface is fitted in pieces joined C3
/// along its edge, so it holds a course only as far as the course is smooth, and a course with a kink or a jump of its
/// curvature is two courses on two edges, split at that place.
///
/// Invariant: the samples of `Linear` and `Smooth` lie in [0, 1], the first strictly before the second (exactly, as
/// given); `Part` has f0 ≠ f1 and a whole that is neither constant nor a part; `Stretch` has the shares f0 ≠ f1 of a
/// part of its course as [`RunCourse::part`] takes them (in [0, 1] on an open run, an arc of at most one run on a closed
/// one), with no control place of its course strictly between them, so that it is one polynomial, that of its stretch;
/// a part of such a part keeps that, and one continued beyond its edge ([`Law::restricted`] over fractions beyond
/// [0, 1]) reaches as far beyond its shares. Established by [`Law::linear`], [`Law::smooth`], [`Law::restricted`] and
/// [`RunCourse::part`].
#[derive(Clone, Debug, PartialEq)]
pub enum Law {
    /// The same value everywhere.
    Constant(f64),
    /// The line through the two samples, continued beyond them.
    Linear(Sample, Sample),
    /// v₀ + (v₁ − v₀)·(3t² − 2t³) over the share t of the way from the first sample to the second: the cubic with the
    /// values of the samples and the slope 0 at both, monotone between them, continued beyond them as the same cubic.
    Smooth(Sample, Sample),
    /// The fraction [f0, f1] of a course, with the fraction counted anew from 0 at f0 to 1 at f1; f0 > f1 reads the
    /// course backwards (see [`Law::restricted`]).
    Part(Arc<Law>, f64, f64),
    /// The part [f0, f1] of the course of a run, the shares of the arc length of the run at the start and the end of
    /// an edge, with the fraction of the edge counted from 0 at f0 to 1 at f1 ([`RunCourse::part`]; on a closed run an
    /// arc that may end a run further): the polynomial of the stretch of the course that holds it
    /// ([`Law::polynomial`]). What the face of a blend records of a course, so that the course of its run and the place
    /// of its edge on it can be read back.
    Stretch(Arc<RunCourse>, f64, f64),
}

impl Law {
    /// The line through `a` and `b`, continued beyond them.
    ///
    /// # Preconditions
    /// Both fractions lie in [0, 1], `a` strictly before `b`.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Law, Sample};
    ///
    /// let law = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 });
    /// assert_eq!(law.at(0.5), 2.0);
    /// assert_eq!(law.at(1.5), 4.0);
    /// ```
    pub fn linear(a: Sample, b: Sample) -> Law {
        Law::assert_samples(a, b);
        Law::Linear(a, b)
    }

    /// The smooth transition from `a` to `b`: v₀ + (v₁ − v₀)·(3t² − 2t³) over the share t of the way from `a` to `b`,
    /// with the slope 0 at both and monotone between them, continued beyond them as the same cubic.
    ///
    /// # Preconditions
    /// Both fractions lie in [0, 1], `a` strictly before `b`.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Law, Sample};
    ///
    /// let law = Law::smooth(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 });
    /// assert_eq!((law.at(0.0), law.at(0.5), law.at(1.0)), (1.0, 2.0, 3.0));
    /// assert_eq!((law.derivative(0.0), law.derivative(1.0)), (0.0, 0.0));
    /// ```
    pub fn smooth(a: Sample, b: Sample) -> Law {
        Law::assert_samples(a, b);
        Law::Smooth(a, b)
    }

    /// The precondition of [`Law::linear`] and [`Law::smooth`].
    fn assert_samples(a: Sample, b: Sample) {
        let within = |f: f64| {
            !f.is_nan()
                && compare_exact(f, 0.0, "a fraction of a sample as given, checked against its range") != Ordering::Less
                && compare_exact(f, 1.0, "a fraction of a sample as given, checked against its range")
                    != Ordering::Greater
        };
        assert!(
            within(a.at)
                && within(b.at)
                && compare_exact(
                    a.at,
                    b.at,
                    "fractions of the samples as given, whose strict order is the precondition, checked as given"
                ) == Ordering::Less,
            "a course has two samples in [0, 1], the first strictly before the second, got {a:?} and {b:?}"
        );
    }

    /// The same course with every value multiplied by `factor`, the fractions of the arc length kept: e.g. a radius
    /// along an edge that a scaling lengthens, whose fractions stay.
    ///
    /// # Cost
    /// O(1) for a constant and a course of two samples; a copy of the whole of a part.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Law, Sample};
    ///
    /// let law = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 });
    /// assert_eq!(law.scaled(2.0).at(0.5), 4.0);
    /// assert_eq!(Law::Constant(1.5).scaled(2.0), Law::Constant(3.0));
    /// ```
    pub fn scaled(&self, factor: f64) -> Law {
        let sample = |s: &Sample| Sample {
            at: s.at,
            value: s.value * factor,
        };
        match self {
            Law::Constant(value) => Law::Constant(value * factor),
            Law::Linear(a, b) => Law::Linear(sample(a), sample(b)),
            Law::Smooth(a, b) => Law::Smooth(sample(a), sample(b)),
            Law::Part(law, f0, f1) => Law::Part(Arc::new(law.scaled(factor)), *f0, *f1),
            Law::Stretch(course, f0, f1) => Law::Stretch(Arc::new(course.scaled(factor)), *f0, *f1),
        }
    }

    /// The share of the way from `a` to `b` at `fraction`: 0 at `a`, 1 at `b`.
    fn share<T: JetScalar>(a: &Sample, b: &Sample, fraction: T) -> T {
        let start = T::constant(a.at);
        fraction.minus(start).over(T::constant(b.at).minus(start))
    }

    /// The number at the share `t` of the way from `a` to `b`, measured from the nearer end: exactly `a` at 0, exactly
    /// `b` at 1, and exactly `a` everywhere where both are equal. So two courses that meet at a sample, and two parts of
    /// one whole that meet at a fraction of it, give the same value there, to the last bit, and a course between equal
    /// values is the constant.
    fn between(a: f64, b: f64, t: f64) -> f64 {
        match compare_exact(
            t,
            0.5,
            "a share, measured from the nearer of its ends; the middle from the start",
        ) {
            Ordering::Less | Ordering::Equal => a + (b - a) * t,
            Ordering::Greater => b - (b - a) * (1.0 - t),
        }
    }

    /// The fraction of the whole of a part [f0, f1] at `fraction` of the part: exactly f0 at 0 and exactly f1 at 1
    /// ([`Law::between`]).
    fn of_whole(f0: f64, f1: f64, fraction: f64) -> f64 {
        Law::between(f0, f1, fraction)
    }

    /// The value at `fraction` of the arc length of the edge, continued beyond [0, 1]. Exactly the value of a sample at
    /// its fraction.
    ///
    /// # Cost
    /// O(1); one more evaluation for a part.
    pub fn at(&self, fraction: f64) -> f64 {
        self.value_at(fraction, Self::between)
    }

    /// The polynomial of the course in the arithmetic of the fraction.
    /// The caller supplies affine interpolation between two stored samples.
    pub(crate) fn value_at<T: JetScalar>(&self, fraction: T, between: impl Copy + Fn(f64, f64, T) -> T) -> T {
        match self {
            Law::Constant(value) => T::constant(*value),
            Law::Linear(a, b) => between(a.value, b.value, Law::share(a, b, fraction)),
            Law::Smooth(a, b) => {
                let t = Law::share(a, b, fraction);
                between(
                    a.value,
                    b.value,
                    t.times(t).times(T::constant(3.0).minus(t.scaled(2.0))),
                )
            }
            Law::Part(whole, f0, f1) => whole.value_at(between(*f0, *f1, fraction), between),
            Law::Stretch(course, f0, f1) => {
                let (polynomial, t0, t1) = course.stretch(*f0, *f1);
                polynomial.value_at(between(t0, t1, fraction), between)
            }
        }
    }

    /// The derivative of the value by the fraction at `fraction`.
    ///
    /// The rate at which the radius changes along the edge, which the fit of a blend surface takes with its cross
    /// sections.
    pub fn derivative(&self, fraction: f64) -> f64 {
        match self {
            Law::Constant(_) => 0.0,
            Law::Linear(a, b) => (b.value - a.value) / (b.at - a.at),
            Law::Smooth(a, b) => {
                let t = Law::share(a, b, fraction);
                (b.value - a.value) * (6.0 * t * (1.0 - t)) / (b.at - a.at)
            }
            Law::Part(whole, f0, f1) => whole.derivative(Law::of_whole(*f0, *f1, fraction)) * (f1 - f0),
            Law::Stretch(course, f0, f1) => {
                let (polynomial, t0, t1) = course.stretch(*f0, *f1);
                polynomial.derivative(Law::of_whole(t0, t1, fraction)) * (t1 - t0)
            }
        }
    }

    /// The second derivative of the value by the fraction at `fraction`: 0 for a constant and a line.
    ///
    /// The change of the rate at which the radius changes along the edge, which the fit of a blend surface takes with
    /// its cross sections.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Law, Sample};
    ///
    /// let law = Law::smooth(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 });
    /// assert_eq!((law.second_derivative(0.0), law.second_derivative(0.5)), (12.0, 0.0));
    /// ```
    pub fn second_derivative(&self, fraction: f64) -> f64 {
        match self {
            Law::Constant(_) | Law::Linear(..) => 0.0,
            Law::Smooth(a, b) => {
                let (t, span) = (Law::share(a, b, fraction), b.at - a.at);
                (b.value - a.value) * (6.0 - 12.0 * t) / (span * span)
            }
            Law::Part(whole, f0, f1) => {
                let span = f1 - f0;
                whole.second_derivative(Law::of_whole(*f0, *f1, fraction)) * (span * span)
            }
            Law::Stretch(course, f0, f1) => {
                let (polynomial, t0, t1) = course.stretch(*f0, *f1);
                let span = t1 - t0;
                polynomial.second_derivative(Law::of_whole(t0, t1, fraction)) * (span * span)
            }
        }
    }

    /// Whether the course has the same value everywhere: a constant, a course whose two samples have the same value
    /// as given, a part of such a course, a part of the course of a run whose stretch is constant. A part of any other
    /// course is not constant, since its whole is one polynomial that is not.
    ///
    /// A constant course lets a blend fold and skips the arc length of its edge.
    pub fn is_constant(&self) -> bool {
        match self {
            Law::Constant(_) => true,
            Law::Linear(a, b) | Law::Smooth(a, b) => {
                compare_exact(
                    a.value,
                    b.value,
                    "values of the samples as given by the definition, which a constant course repeats exactly",
                ) == Ordering::Equal
            }
            Law::Part(whole, ..) => whole.is_constant(),
            Law::Stretch(course, f0, f1) => course.stretch(*f0, *f1).0.is_constant(),
        }
    }

    /// The smallest and the largest value of the course over the fractions between `lo` and `hi`, in either order: the
    /// values there and, for a smooth course, the values at its samples between them, where it turns.
    fn bounds_between(&self, lo: f64, hi: f64) -> (f64, f64) {
        let (a, b) = match self {
            Law::Constant(value) => return (*value, *value),
            Law::Part(whole, f0, f1) => {
                return whole.bounds_between(Law::of_whole(*f0, *f1, lo), Law::of_whole(*f0, *f1, hi));
            }
            Law::Stretch(course, f0, f1) => {
                let (polynomial, t0, t1) = course.stretch(*f0, *f1);
                return polynomial.bounds_between(Law::of_whole(t0, t1, lo), Law::of_whole(t0, t1, hi));
            }
            Law::Linear(a, b) | Law::Smooth(a, b) => (a, b),
        };
        let (lo, hi) = (
            smaller_exact(lo, hi, "the ends of a range of fractions; a tie is one place"),
            larger_exact(lo, hi, "the ends of a range of fractions; a tie is one place"),
        );
        let inside = |s: &Sample| {
            matches!(self, Law::Smooth(..))
                && compare_exact(s.at, lo, "a sample against a range of fractions, both given") == Ordering::Greater
                && compare_exact(s.at, hi, "a sample against a range of fractions, both given") == Ordering::Less
        };
        let values = [self.at(lo), self.at(hi)]
            .into_iter()
            .chain([a, b].into_iter().filter(|s| inside(s)).map(|s| s.value));
        (
            smallest_exact(
                values.clone(),
                f64::INFINITY,
                "values of the course, of which the smallest bounds it; a tie changes nothing",
            ),
            largest_exact(
                values,
                f64::NEG_INFINITY,
                "values of the course, of which the largest bounds it; a tie changes nothing",
            ),
        )
    }

    /// The smallest value of the course over [0, 1]: of a part over the part, not over its whole.
    ///
    /// # Cost
    /// O(1).
    pub fn min(&self) -> f64 {
        self.bounds_between(0.0, 1.0).0
    }

    /// The largest value of the course over [0, 1], the counterpart of [`Law::min`].
    ///
    /// The size of a cross section that bounds the width of its strip.
    ///
    /// # Cost
    /// O(1).
    pub fn max(&self) -> f64 {
        self.bounds_between(0.0, 1.0).1
    }

    /// The same course on the fraction [f0, f1], with the fraction counted anew from 0 at f0 to 1 at f1; for f0 > f1
    /// the part read backwards, e.g. the course over an edge that runs against the run of its course. A constant
    /// course stays itself, and so does the part [0, 1]; every other part refers to the whole, so that it stays
    /// exactly the same: the value of the part at 0 is that of the whole at f0 and at 1 that at f1, to the last bit,
    /// and at f, also beyond [0, 1], that of the whole at f0 + f · (f1 − f0), up to the rounding of that fraction. A
    /// part of the course of a run stays one, over the shares of the run at the ends of the new part, so that the
    /// course of its run can still be read back, also where its stretch is constant.
    ///
    /// # Preconditions
    /// f0 ≠ f1.
    ///
    /// # Cost
    /// O(1): a shared reference to the whole.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Law, Sample};
    ///
    /// let law = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 });
    /// let backwards = law.restricted(0.75, 0.25);
    /// assert_eq!((backwards.at(0.0), backwards.at(1.0)), (law.at(0.75), law.at(0.25)));
    /// assert_eq!((backwards.min(), backwards.max()), (1.5, 2.5));
    /// ```
    pub fn restricted(&self, f0: f64, f1: f64) -> Law {
        assert!(
            compare_exact(f0, f1, "the ends of a part as given, which differ by the precondition") != Ordering::Equal,
            "a part of a course has f0 ≠ f1, got {f0} and {f1}"
        );
        let whole = compare_exact(f0, 0.0, "the start of a part as given, exactly 0 for the whole") == Ordering::Equal
            && compare_exact(f1, 1.0, "the end of a part as given, exactly 1 for the whole") == Ordering::Equal;
        match self {
            Law::Constant(value) => Law::Constant(*value),
            _ if whole => self.clone(),
            Law::Part(whole, g0, g1) => {
                Law::Part(whole.clone(), Law::of_whole(*g0, *g1, f0), Law::of_whole(*g0, *g1, f1))
            }
            Law::Stretch(course, g0, g1) => {
                Law::Stretch(course.clone(), Law::of_whole(*g0, *g1, f0), Law::of_whole(*g0, *g1, f1))
            }
            Law::Linear(..) | Law::Smooth(..) => Law::Part(Arc::new(self.clone()), f0, f1),
        }
    }

    /// The course of the run this law is a part of, with the shares of the run at the start and the end of its edge
    /// ([`Law::Stretch`]); none for every other law.
    ///
    /// # Cost
    /// O(1).
    pub fn of_run(&self) -> Option<(&Arc<RunCourse>, f64, f64)> {
        match self {
            Law::Stretch(course, f0, f1) => Some((course, *f0, *f1)),
            Law::Constant(_) | Law::Linear(..) | Law::Smooth(..) | Law::Part(..) => None,
        }
    }

    /// The law as a blend builds with it: the part of the course of a run as the polynomial of its stretch, the
    /// constant where that is constant and otherwise the part of that polynomial ([`Law::Part`]), with the same values
    /// and derivatives to the last bit; every other law as it is.
    ///
    /// # Cost
    /// O(control places of the course) and one allocation for a part of the course of a run; a clone otherwise.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{Law, RunCourse, Sample, Transition};
    ///
    /// let course = Arc::new(RunCourse::new(
    ///     vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 0.5, value: 3.0 }],
    ///     Transition::Smooth,
    ///     false,
    /// ));
    /// let recorded = RunCourse::part(&course, 0.1, 0.4);
    /// let built = recorded.polynomial();
    /// assert!(built.of_run().is_none());
    /// assert_eq!((built.at(0.0), built.at(0.7)), (recorded.at(0.0), recorded.at(0.7)));
    /// assert_eq!(RunCourse::part(&course, 0.5, 1.0).polynomial(), Law::Constant(3.0));
    /// ```
    pub fn polynomial(&self) -> Law {
        let Law::Stretch(course, f0, f1) = self else {
            return self.clone();
        };
        let (polynomial, t0, t1) = course.stretch(*f0, *f1);
        if polynomial.is_constant() {
            return polynomial;
        }
        Law::Part(Arc::new(polynomial), t0, t1)
    }
}

/// What fixes the ball of a cross section at a place of the edge: the first of the two choices of a section of a ball
/// ([`BlendSection::Ball`]), independent of the curve between its contact points.
#[derive(Clone, Debug, PartialEq)]
pub enum BallSize {
    /// The ball has the radius of the course.
    ///
    /// Invariant: the course is positive along the edge. Established by the caller (a feature checks its measures).
    Radius(Law),
    /// The ball whose contact points lie the course apart, the chord width of the band: its radius is solved per place,
    /// on two planes whose normals turn by θ it is w / (2 · sin(θ / 2)). Where the supports become tangent the radius
    /// grows without bound and the band keeps its width, so the section does not close there.
    ///
    /// Invariant: the course is positive along the edge. Established by the caller (a feature checks its measures).
    Width(Law),
}

impl BallSize {
    /// The course of the size: the radius, or the width.
    ///
    /// # Cost
    /// O(1).
    pub fn law(&self) -> &Law {
        match self {
            BallSize::Radius(law) | BallSize::Width(law) => law,
        }
    }

    /// The radius of the ball whose contact points lie `width` apart on two planes whose normals turn by `turn`:
    /// w / (2 · sin(turn / 2)); w / √2 at a right angle; infinite where the normals do not turn, the supports tangent.
    ///
    /// The ball of a place of a width ([`BallSize::Width`]) where the supports are planes, and a measure of it
    /// elsewhere from the opening of the edge.
    ///
    /// # Preconditions
    /// 0 ≤ `turn` ≤ π.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::BallSize;
    ///
    /// let r = BallSize::radius_of_width(2.0, std::f64::consts::FRAC_PI_2);
    /// assert!((r - std::f64::consts::SQRT_2).abs() < 1e-15);
    /// ```
    pub fn radius_of_width(width: f64, turn: f64) -> f64 {
        width / (2.0 * sin(turn / 2.0))
    }

    /// The arc between the contact points of the ball whose contact points lie `width` apart on two planes whose
    /// normals turn by `turn`: the turn times [`BallSize::radius_of_width`], w · (turn / 2) / sin(turn / 2). It tends
    /// to w where the normals do not turn: the radius grows without bound there, but the arc does not, and it is w at
    /// a turn of 0.
    ///
    /// # Preconditions
    /// 0 ≤ `turn` ≤ π.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::BallSize;
    ///
    /// // A right angle: the quarter of the circle of radius w / √2.
    /// let arc = BallSize::arc_of_width(2.0, std::f64::consts::FRAC_PI_2);
    /// assert!((arc - std::f64::consts::FRAC_PI_2 * std::f64::consts::SQRT_2).abs() < 1e-15);
    /// // Tangent planes: the arc is the width.
    /// assert_eq!(BallSize::arc_of_width(2.0, 0.0), 2.0);
    /// ```
    pub fn arc_of_width(width: f64, turn: f64) -> f64 {
        width / sinc(turn / 2.0)
    }

    /// The same kind of size with the course `course`: a radius, or a width.
    ///
    /// # Cost
    /// O(1).
    pub fn with_course(&self, course: Law) -> BallSize {
        match self {
            BallSize::Radius(_) => BallSize::Radius(course),
            BallSize::Width(_) => BallSize::Width(course),
        }
    }

    /// The same kind of size with its course replaced by `f` of it.
    ///
    /// # Cost
    /// That of `f`.
    fn mapped(&self, f: impl Fn(&Law) -> Law) -> BallSize {
        match self {
            BallSize::Radius(radius) => BallSize::Radius(f(radius)),
            BallSize::Width(width) => BallSize::Width(f(width)),
        }
    }
}

/// The curve of a cross section between the contact points of its ball: the second of the two choices of a section of
/// a ball ([`BlendSection::Ball`]), independent of what fixes the ball.
#[derive(Clone, Debug, PartialEq)]
pub enum BallCurve {
    /// The arc of the ball itself between its contact points.
    Arc,
    /// The rational quadratic arc tangent to both supports at the contact points whose shoulder lies at the fraction
    /// `rho` from the middle of the contact points towards the apex where the tangents meet ([`crate::ConicArc`]): an
    /// ellipse below 1/2, a parabola at 1/2, a hyperbola above.
    ///
    /// Invariant: the course of `rho` lies in (0, 1). Established by the caller (a feature checks its parameters).
    Conic {
        /// Where the shoulder lies between the middle of the contact points (0) and the apex (1).
        rho: Law,
    },
    /// Two transitions and a middle arc between the springs, the contact points of the ball, meeting each support
    /// there with the curvature of its trace in the plane of the section, with `g3` also with the rate of that
    /// curvature ([`crate::CurvatureArc`]). The transitions take the share `shape` of the turn of the section. The ball
    /// is the spring ball: for a radius r of the middle at a right angle that of r · q(shape)
    /// ([`crate::curvature_spring_ratio`]).
    ///
    /// Invariant: 0 < `shape` ≤ 1. Established by the caller (a feature checks its parameters).
    Curvature {
        /// The share of the turn of the section that the transitions take together.
        shape: f64,
        /// Whether the rate of the curvature is continuous too.
        g3: bool,
    },
}

impl BallCurve {
    /// Whether every course of the curve is constant; the arc and the curvature-continuous curve have none.
    ///
    /// # Cost
    /// O(1).
    fn is_constant(&self) -> bool {
        match self {
            BallCurve::Arc | BallCurve::Curvature { .. } => true,
            BallCurve::Conic { rho } => rho.is_constant(),
        }
    }

    /// The same curve with every course replaced by `f` of it.
    ///
    /// # Cost
    /// That of `f` per course.
    fn mapped(&self, f: impl Fn(&Law) -> Law) -> BallCurve {
        match self {
            BallCurve::Arc | BallCurve::Curvature { .. } => self.clone(),
            BallCurve::Conic { rho } => BallCurve::Conic { rho: f(rho) },
        }
    }
}

/// What fixes the two contact points of a chamfer that is measured from its edge ([`BlendSection::EdgeChord`]), in the
/// plane across the edge at each of its points.
///
/// A length is the straight distance of a contact point from the point of the edge there: on a plane the length along
/// it. A contact point of a given length depends on its own support alone, so it exists wherever that support reaches
/// so far from the edge, however the edge opens.
///
/// Invariant: every length is positive, and the angle lies between 0 and π. Established by the caller (a feature checks
/// its measures).
///
/// # Cost
/// 24 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EdgeChord {
    /// The lengths of both contact points, [left, right].
    Lengths([f64; 2]),
    /// The length of one contact point and the angle in it between the chord and the line to the point of the edge.
    /// The other contact point is the first point in which the chord at this angle meets the other support, on the way
    /// over it from the edge. Where the supports turn by more than the angle there is one for every short length, and it
    /// comes to the edge as the length gets shorter. Where they turn by no more, the chord starts along the other
    /// support or away from it and meets it only if it bends back to the chord, as a ball does.
    LengthAngle {
        /// The support with the contact point of the given length.
        side: SupportSide,
        /// The length of that contact point.
        length: f64,
        /// The angle of the triangle of the edge point and both contact points in that contact point.
        angle: f64,
    },
}

impl EdgeChord {
    /// The length given for the contact point on `side`; empty beside an angle, where the chord from the other contact
    /// point tells how far this one lies from the edge.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{EdgeChord, SupportSide};
    ///
    /// assert_eq!(EdgeChord::Lengths([1.0, 2.0]).given_length(SupportSide::Right), Some(2.0));
    /// let chord = EdgeChord::LengthAngle { side: SupportSide::Left, length: 1.0, angle: 0.5 };
    /// assert_eq!(chord.given_length(SupportSide::Left), Some(1.0));
    /// assert_eq!(chord.given_length(SupportSide::Right), None);
    /// ```
    pub fn given_length(self, side: SupportSide) -> Option<f64> {
        match self {
            EdgeChord::Lengths(lengths) => Some(lengths[side.index()]),
            EdgeChord::LengthAngle {
                side: given, length, ..
            } => (given == side).then_some(length),
        }
    }

    /// The lengths of both contact points where both supports are planes whose normals turn by `opening` across the
    /// edge, so that the angle of the wedge at the edge is π − `opening`.
    ///
    /// The other length of a length ℓ with the angle α follows from the triangle of the edge point and both contact
    /// points, whose angles are π − `opening`, α and `opening` − α: ℓ · sin α / sin(`opening` − α).
    ///
    /// # Returns
    /// The lengths [left, right]; empty where the chord at the angle runs along the other plane or away from it, since
    /// the angle is that of the opening or a larger one within the angular resolution.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};
    ///
    /// use pm_geometry::{EdgeChord, SupportSide};
    ///
    /// let chord = EdgeChord::LengthAngle { side: SupportSide::Right, length: 2.0, angle: FRAC_PI_4 };
    /// // At a right angle a chord at 45° makes both lengths equal, and it never meets a plane that opens by 45°.
    /// let [left, right] = chord.lengths_at(FRAC_PI_2).expect("the chord meets the left plane");
    /// assert!((left - 2.0).abs() < 1e-12 && right == 2.0);
    /// assert_eq!(chord.lengths_at(FRAC_PI_4), None);
    /// ```
    pub fn lengths_at(self, opening: f64) -> Option<[f64; 2]> {
        match self {
            EdgeChord::Lengths(lengths) => Some(lengths),
            EdgeChord::LengthAngle { side, length, angle } => {
                match compare_with_tolerance(opening, angle, ANGULAR_RESOLUTION) {
                    Comparison::Greater => {}
                    Comparison::Less | Comparison::Within => return None,
                }
                let other = length * sin(angle) / sin(opening - angle);
                Some(match side {
                    SupportSide::Left => [length, other],
                    SupportSide::Right => [other, length],
                })
            }
        }
    }

    /// The width of the chord, the distance of its two contact points, where both supports are planes whose normals
    /// turn by `opening` across the edge ([`EdgeChord::lengths_at`]).
    ///
    /// # Returns
    /// The width; empty where the chord at an angle does not meet the other plane.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_geometry::EdgeChord;
    ///
    /// let width = EdgeChord::Lengths([3.0, 4.0]).width_at(FRAC_PI_2).expect("two lengths have a chord");
    /// assert!((width - 5.0).abs() < 1e-12);
    /// ```
    pub fn width_at(self, opening: f64) -> Option<f64> {
        let [left, right] = self.lengths_at(opening)?;
        // The way from the one contact point to the other, along the first support and across it.
        Some(Vec2::new(left + right * cos(opening), right * sin(opening)).length())
    }

    /// Whether the chord between the contact points `left` and `right` cuts the edge off at its point `on_edge`, with
    /// `along` the direction of the edge there, of any length: the left one, the right one and the point of the edge
    /// turn about that direction in the sense of x × y = `along`, with x along the chord and y towards the edge, and
    /// the edge lies beyond the chord by more than the linear resolution.
    ///
    /// Not where the contact points have passed each other, as on a support that bends round the edge and rises beyond
    /// it, nor where the chord runs through the edge: neither is a cross section.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::EdgeChord;
    /// use pm_numerics::Vec3;
    ///
    /// // The upper front edge of a box along x, its centre inside: the front runs down, the top runs back.
    /// let edge = (Vec3::ZERO, Vec3::X);
    /// assert!(EdgeChord::cuts_off([-Vec3::Z, Vec3::Y], edge));
    /// assert!(!EdgeChord::cuts_off([Vec3::Y, -Vec3::Z], edge));
    /// assert!(!EdgeChord::cuts_off([-Vec3::Y, Vec3::Y], edge));
    /// ```
    pub fn cuts_off([left, right]: [Vec3; 2], (on_edge, along): (Vec3, Vec3)) -> bool {
        let (Some(chord), Some(tangent)) = ((right - left).normalized(), along.normalized()) else {
            return false;
        };
        let middle = (left + right) * 0.5;
        match classify((on_edge - middle).dot(tangent.cross(chord)), LINEAR_RESOLUTION) {
            Comparison::Greater => true,
            Comparison::Less | Comparison::Within => false,
        }
    }

    /// The largest given length, the lever of the cross section: the larger of two lengths, or the one beside an angle,
    /// where the other depends on how the edge opens ([`EdgeChord::lengths_at`]).
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::EdgeChord;
    ///
    /// assert_eq!(EdgeChord::Lengths([1.0, 2.5]).lever(), 2.5);
    /// ```
    pub fn lever(self) -> f64 {
        match self {
            EdgeChord::Lengths([left, right]) => larger_exact(
                left,
                right,
                "given lengths, the larger of which is the lever; a tie changes nothing",
            ),
            EdgeChord::LengthAngle { length, .. } => length,
        }
    }

    /// A lower bound of both lengths, however the edge opens: the smaller of two lengths; beside an angle α the given
    /// length ℓ times sin α, because the other length ℓ · sin α / sin(opening − α) is at least that.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_6;
    ///
    /// use pm_geometry::{EdgeChord, SupportSide};
    ///
    /// let chord = EdgeChord::LengthAngle { side: SupportSide::Left, length: 2.0, angle: FRAC_PI_6 };
    /// assert!((chord.least_length() - 1.0).abs() < 1e-12);
    /// ```
    pub fn least_length(self) -> f64 {
        match self {
            EdgeChord::Lengths([left, right]) => smaller_exact(
                left,
                right,
                "given lengths, of which the smaller bounds both; a tie changes nothing",
            ),
            EdgeChord::LengthAngle { length, angle, .. } => length * sin(angle),
        }
    }

    /// The same chord with every length multiplied by `factor` and with `mirrored` its sides exchanged: that of the
    /// image of the edge and its supports under a similarity.
    ///
    /// # Preconditions
    /// `factor` > 0.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::EdgeChord;
    ///
    /// assert_eq!(EdgeChord::Lengths([1.0, 2.0]).similar(3.0, true), EdgeChord::Lengths([6.0, 3.0]));
    /// ```
    pub fn similar(self, factor: f64, mirrored: bool) -> EdgeChord {
        match self {
            EdgeChord::Lengths([left, right]) => {
                let (left, right) = (left * factor, right * factor);
                EdgeChord::Lengths(if mirrored { [right, left] } else { [left, right] })
            }
            EdgeChord::LengthAngle { side, length, angle } => EdgeChord::LengthAngle {
                side: if mirrored { side.other() } else { side },
                length: length * factor,
                angle,
            },
        }
    }
}

/// The cross section of a blend: a ball between the supports and a curve between its contact points, or the chord of
/// a chamfer, with the courses of their parameters along the edge.
///
/// A chamfer comes in two kinds, by what its size is measured from: the offsets of its supports
/// ([`BlendSection::Chamfer`]) or the point of the edge ([`BlendSection::EdgeChord`]).
///
/// A section of a ball is two independent choices ([`BallSize`], [`BallCurve`]): what fixes the ball at a place, and
/// what curve joins its contact points. What the operation asks of a section follows from these two
/// ([`BlendSection::is_ball_arc`], [`BlendSection::shrinks_where_tangent`], [`BlendSection::contacts_tangential`]).
#[derive(Clone, Debug, PartialEq)]
pub enum BlendSection {
    /// The ball that touches both supports, fixed by `size`, and the curve `curve` between its contact points.
    Ball {
        /// What fixes the ball at a place of the edge.
        size: BallSize,
        /// The curve between the contact points of the ball.
        curve: BallCurve,
    },
    /// Chamfer: a straight chord across the edge. Its centre C lies at the distance `left` from the left support and
    /// `right` from the right one, each on the side of its normal the support names; the contact points are the feet of
    /// C on the supports, and the cross section is the line through both, crossing its supports at an angle.
    ///
    /// `left` and `right` are offsets of the supports, not lengths along them: with `left` = `right` = w the contact
    /// curves are those of the ball of radius w, which on two planes with normals at the angle a lie w · tan(a/2) from
    /// the edge. An offset may be below 0, a centre beyond its support, so that every chord between two contact points
    /// has a section; the contacts are still the feet of C.
    ///
    /// Invariant: one course at least is positive along the edge. The caller establishes it (two positive lengths along
    /// the supports always give that; a feature checks its measures, the operation the minimum size). A foot lies
    /// beyond the edge, off its support, where the edge opens too far for how unlike the offsets are: with the normals
    /// at the angle a, where the smaller offset is at most cos a times the larger one. Such offsets have no cross
    /// section there. Only the fold knows a centre beyond a support: between supports without a
    /// symmetry the procedural surface finds no first cross section and the blend reports that.
    Chamfer(Law, Law),
    /// Chamfer: a straight chord across the edge whose contact points are measured from the point of the edge, in the
    /// plane across the edge there ([`EdgeChord`]). No ball fixes it: the point of the edge takes the place of the
    /// centre, from which the contact points have their distances, and a support that bends towards the edge or away
    /// from it changes nothing of the given lengths.
    ///
    /// The chord has no cross section where a support does not reach the length, where the chord at a given angle does
    /// not meet the other support, or where the edge no longer opens the way it did. Its size is constant along the
    /// edge; where the edge opens differently from place to place, so do its angles with the supports.
    EdgeChord(EdgeChord),
}

impl BlendSection {
    /// The rolling ball of the radius `radius`: the arc of the ball between its contact points.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BallCurve, BallSize, BlendSection, Law};
    ///
    /// let round = BlendSection::circular(Law::Constant(2.0));
    /// assert_eq!(round, BlendSection::Ball { size: BallSize::Radius(Law::Constant(2.0)), curve: BallCurve::Arc });
    /// ```
    pub fn circular(radius: Law) -> BlendSection {
        BlendSection::Ball {
            size: BallSize::Radius(radius),
            curve: BallCurve::Arc,
        }
    }

    /// The conic between the contact points of the rolling ball of the radius `radius`, with the shoulder at `rho`
    /// ([`BallCurve::Conic`]).
    ///
    /// # Cost
    /// O(1).
    pub fn conic(radius: Law, rho: Law) -> BlendSection {
        BlendSection::Ball {
            size: BallSize::Radius(radius),
            curve: BallCurve::Conic { rho },
        }
    }

    /// The section of the ball of the radius `radius` with the same curve: the ball of a place where the size of this
    /// one is solved there (a width, [`BallSize::Width`]); a chamfer stays as it is.
    ///
    /// # Preconditions
    /// `radius` > 0.
    ///
    /// # Cost
    /// O(1); a clone of the curve.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BallSize, BlendSection, Law, BallCurve};
    ///
    /// let width = BlendSection::Ball { size: BallSize::Width(Law::Constant(2.0)), curve: BallCurve::Arc };
    /// assert_eq!(width.with_ball_radius(1.5), BlendSection::circular(Law::Constant(1.5)));
    /// ```
    pub fn with_ball_radius(&self, radius: f64) -> BlendSection {
        assert!(
            compare_exact(radius, 0.0, "a radius as solved, positive by the precondition") == Ordering::Greater,
            "the ball of a place has a positive radius, got {radius}"
        );
        match self {
            BlendSection::Ball { curve, .. } => BlendSection::Ball {
                size: BallSize::Radius(Law::Constant(radius)),
                curve: curve.clone(),
            },
            BlendSection::Chamfer(..) | BlendSection::EdgeChord(_) => self.clone(),
        }
    }

    /// The fraction [f0, f1] of the edge as a cross section of its own: the same kind, every course restricted to the
    /// fraction ([`Law::restricted`]); f0 > f1 reads it backwards. A section whose courses are all constant and none a
    /// part of the course of a run stays the shared section it is.
    ///
    /// # Preconditions
    /// f0 ≠ f1.
    ///
    /// # Cost
    /// O(1) for a constant section; one allocation otherwise.
    pub fn restricted(section: &Arc<BlendSection>, f0: f64, f1: f64) -> Arc<BlendSection> {
        if section.is_constant() && !section.records_a_run() {
            return section.clone();
        }
        Arc::new(section.mapped(|law| law.restricted(f0, f1), |law| law.restricted(f0, f1)))
    }

    /// The courses of the section: the size of a ball and the rho of a conic, or the two offsets of a chamfer; none of
    /// a chamfer measured from its edge, whose size is constant.
    ///
    /// # Cost
    /// O(1).
    pub fn laws(&self) -> [Option<&Law>; 2] {
        match self {
            BlendSection::Ball { size, curve } => [
                Some(size.law()),
                match curve {
                    BallCurve::Conic { rho } => Some(rho),
                    BallCurve::Arc | BallCurve::Curvature { .. } => None,
                },
            ],
            BlendSection::Chamfer(left, right) => [Some(left), Some(right)],
            BlendSection::EdgeChord(_) => [None, None],
        }
    }

    /// Whether a course of the section is a part of the course of a run ([`Law::of_run`]): what the face of a blend
    /// records of a course.
    ///
    /// # Cost
    /// O(1).
    pub fn records_a_run(&self) -> bool {
        self.laws().into_iter().flatten().any(|law| law.of_run().is_some())
    }

    /// The section as a blend builds with it from what a face records: every part of the course of a run as the
    /// polynomial of its stretch ([`Law::polynomial`]). A section without such a part stays the shared section it is.
    ///
    /// # Cost
    /// O(1) without a part of a run; O(control places) and one allocation per course otherwise.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, Law, RunCourse, Sample, Transition};
    ///
    /// let course = Arc::new(RunCourse::new(
    ///     vec![Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 }],
    ///     Transition::Straight,
    ///     false,
    /// ));
    /// let recorded = Arc::new(BlendSection::circular(RunCourse::part(&course, 0.0, 0.5)));
    /// let built = BlendSection::polynomial(&recorded);
    /// assert!(!built.records_a_run());
    /// assert_eq!(built.at(1.0), recorded.at(1.0));
    /// ```
    pub fn polynomial(section: &Arc<BlendSection>) -> Arc<BlendSection> {
        if !section.records_a_run() {
            return section.clone();
        }
        Arc::new(section.mapped(Law::polynomial, Law::polynomial))
    }

    /// The section with every part of the course of a run held at the largest value of that course
    /// ([`RunCourse::largest`]), every other course as it is: the section a blend of the whole run is given with its
    /// control places, whose largest size is the lever of its decisions.
    ///
    /// # Cost
    /// O(control places) and one clone of the section.
    pub fn with_runs_held(&self) -> BlendSection {
        let held = |law: &Law| match law.of_run() {
            Some((course, ..)) => Law::Constant(course.largest()),
            None => law.clone(),
        };
        self.mapped(held, held)
    }

    /// The same kind of section with every course of a length (the size of the ball, the offsets of a chamfer) replaced
    /// by `length` of it and every course of a shape (the rho of a conic) by `shape` of it, the sides kept.
    ///
    /// # Cost
    /// That of the closures per course.
    fn mapped(&self, length: impl Fn(&Law) -> Law, shape: impl Fn(&Law) -> Law) -> BlendSection {
        match self {
            BlendSection::Ball { size, curve } => BlendSection::Ball {
                size: size.mapped(length),
                curve: curve.mapped(shape),
            },
            BlendSection::Chamfer(left, right) => BlendSection::Chamfer(length(left), length(right)),
            BlendSection::EdgeChord(_) => self.clone(),
        }
    }

    /// The cross section with every course constant at its value at `fraction` of the edge: the cross section of the
    /// constant blend with the values there, e.g. the ball at a vertex of the edge.
    ///
    /// # Cost
    /// O(1); one allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law, Sample};
    ///
    /// let course = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 });
    /// let section = BlendSection::conic(course, Law::Constant(0.5));
    /// assert_eq!(section.at(0.5), BlendSection::conic(Law::Constant(2.0), Law::Constant(0.5)));
    /// ```
    pub fn at(&self, fraction: f64) -> BlendSection {
        let constant = |law: &Law| Law::Constant(law.at(fraction));
        self.mapped(constant, constant)
    }

    /// Whether every course of the cross section is constant ([`Law::is_constant`]): the section is the same all along
    /// its edge, which is what lets a blend fold.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law, Sample};
    ///
    /// let rho = Law::linear(Sample { at: 0.0, value: 0.3 }, Sample { at: 1.0, value: 0.6 });
    /// assert!(!BlendSection::conic(Law::Constant(2.0), rho).is_constant());
    /// assert!(BlendSection::circular(Law::Constant(2.0)).is_constant());
    /// ```
    pub fn is_constant(&self) -> bool {
        match self {
            BlendSection::Ball { size, curve } => size.law().is_constant() && curve.is_constant(),
            BlendSection::Chamfer(left, right) => left.is_constant() && right.is_constant(),
            BlendSection::EdgeChord(_) => true,
        }
    }

    /// A lower bound of the size of the cross section along the edge: the smallest size of the ball, the smallest
    /// offset of both courses of a chamfer whose centre lies inside the wedge, and the largest offset where it lies
    /// beyond a support: the other then says nothing about the chord, which it can leave wide at an offset of nearly 0;
    /// the least length of a chamfer measured from its edge ([`EdgeChord::least_length`]).
    ///
    /// What the operation compares with the minimum size, one question instead of a match on every kind.
    ///
    /// # Cost
    /// O(1).
    pub fn min_size(&self) -> f64 {
        match self {
            BlendSection::Ball { size, .. } => size.law().min(),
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
            BlendSection::EdgeChord(chord) => chord.least_length(),
        }
    }

    /// What fixes the contact points of a chamfer measured from its edge; empty for every other section.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, EdgeChord, Law};
    ///
    /// let chord = EdgeChord::Lengths([1.0, 2.0]);
    /// assert_eq!(BlendSection::EdgeChord(chord).edge_chord(), Some(chord));
    /// assert_eq!(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0)).edge_chord(), None);
    /// ```
    pub fn edge_chord(&self) -> Option<EdgeChord> {
        match self {
            BlendSection::EdgeChord(chord) => Some(*chord),
            BlendSection::Ball { .. } | BlendSection::Chamfer(..) => None,
        }
    }

    /// What fixes the ball of the section; empty for a chamfer, which has no ball.
    ///
    /// # Cost
    /// O(1).
    pub fn ball_size(&self) -> Option<&BallSize> {
        match self {
            BlendSection::Ball { size, .. } => Some(size),
            BlendSection::Chamfer(..) | BlendSection::EdgeChord(_) => None,
        }
    }

    /// The curve of the section between the contact points of its ball; empty for a chamfer, which has no ball.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BallCurve, BlendSection, Law};
    ///
    /// let conic = BlendSection::conic(Law::Constant(2.0), Law::Constant(0.4));
    /// assert_eq!(conic.ball_curve(), Some(&BallCurve::Conic { rho: Law::Constant(0.4) }));
    /// assert_eq!(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)).ball_curve(), None);
    /// ```
    pub fn ball_curve(&self) -> Option<&BallCurve> {
        match self {
            BlendSection::Ball { curve, .. } => Some(curve),
            BlendSection::Chamfer(..) | BlendSection::EdgeChord(_) => None,
        }
    }

    /// The course of the radius of the ball where the size gives it ([`BallSize::Radius`]), whatever the curve; empty
    /// for a width, whose radius is solved per place ([`BlendSection::with_ball_radius`]), and for a chamfer, which has
    /// no ball.
    ///
    /// What asks the ball at a place of the edge ([`Law::at`]).
    ///
    /// # Cost
    /// O(1).
    pub fn ball_radius(&self) -> Option<&Law> {
        match self {
            BlendSection::Ball {
                size: BallSize::Radius(radius),
                ..
            } => Some(radius),
            BlendSection::Ball {
                size: BallSize::Width(_),
                ..
            }
            | BlendSection::Chamfer(..)
            | BlendSection::EdgeChord(_) => None,
        }
    }

    /// The course of the radius of the ball where it varies along the edge; empty for a constant one, whose ball is the
    /// same everywhere, and for a chamfer, which has no ball.
    ///
    /// What asks the ball at a place of the edge ([`Law::at`]).
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law, Sample};
    ///
    /// let growing = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 });
    /// let section = BlendSection::circular(growing.clone());
    /// assert_eq!(section.varying_ball(), Some(&growing));
    /// assert_eq!(BlendSection::circular(Law::Constant(2.0)).varying_ball(), None);
    /// ```
    pub fn varying_ball(&self) -> Option<&Law> {
        self.ball_radius().filter(|radius| !radius.is_constant())
    }

    /// The constant radius driving the two support offsets, independent
    /// of the Curve joining the contacts. A varying radius, a chord width
    /// or a chamfer specifies no constant ball radius.
    ///
    /// # Preconditions
    /// None.
    ///
    /// # Errors
    /// None. Returns `None` if no constant radius was prescribed.
    ///
    /// # Cost
    /// Constant time and storage.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law};
    /// let section = BlendSection::conic(Law::Constant(2.0), Law::Constant(0.5));
    /// assert_eq!(section.constant_ball_radius(), Some(2.0));
    /// assert_eq!(section.constant_size(), None);
    /// ```
    pub fn constant_ball_radius(&self) -> Option<f64> {
        let radius = self.ball_radius()?;
        radius.is_constant().then(|| radius.at(0.0))
    }

    /// The radius of the ball where the section is its arc ([`BlendSection::is_ball_arc`]) and the radius is the same
    /// along the whole edge; empty for a chamfer, whose two offsets are no radius ([`BlendSection::constant_offsets`]),
    /// and for a curve other than the arc, which is no circle.
    ///
    /// What decides whether two rounds meeting at a vertex fit each other and a sphere closes their corner.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// assert_eq!(BlendSection::circular(Law::Constant(2.0)).constant_size(), Some(2.0));
    /// assert_eq!(BlendSection::conic(Law::Constant(2.0), Law::Constant(0.5)).constant_size(), None);
    /// ```
    pub fn constant_size(&self) -> Option<f64> {
        self.constant_ball_radius().filter(|_| self.is_ball_arc())
    }

    /// The distances of the centre of the cross section from the left and the right support, where they are the same
    /// along the whole edge: twice the radius of a constant ball (whatever its curve), the two offsets of a chamfer
    /// whose courses are both constant.
    ///
    /// Where the centre of a blend lies; whether it folds asks [`BlendSection::is_constant`] as well.
    ///
    /// # Returns
    /// The distances [left, right]; empty where a course varies, and for a chamfer measured from its edge, whose
    /// contact points are no feet of a centre.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// let chamfer = BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0));
    /// assert_eq!(chamfer.constant_offsets(), Some([1.0, 2.0]));
    /// assert_eq!(BlendSection::circular(Law::Constant(3.0)).constant_offsets(), Some([3.0, 3.0]));
    /// ```
    pub fn constant_offsets(&self) -> Option<[f64; 2]> {
        match self {
            BlendSection::Ball { .. } => self.constant_ball_radius().map(|r| [r; 2]),
            BlendSection::Chamfer(left, right) => {
                (left.is_constant() && right.is_constant()).then(|| [left.at(0.0), right.at(0.0)])
            }
            BlendSection::EdgeChord(_) => None,
        }
    }

    /// Whether the contact points are those of one ball: its own section, or a chamfer with the same offset from both
    /// supports. Such a section stands on whatever Faces its ball touches. Two different offsets describe a chord at a
    /// fixed angle between two given supports, and on a Face at another angle the same offsets are another chord.
    ///
    /// Two constant offsets are the same within the linear resolution, varying ones where their courses are equal. The
    /// contact points of a chamfer measured from its edge are those of no ball, whatever its lengths.
    ///
    /// # Cost
    /// O(1); a comparison of two courses for a varying chamfer.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// let chamfer = |left, right| BlendSection::Chamfer(Law::Constant(left), Law::Constant(right));
    /// assert!(BlendSection::circular(Law::Constant(1.0)).has_contacts_of_a_ball());
    /// assert!(chamfer(2.0, 2.0).has_contacts_of_a_ball());
    /// assert!(!chamfer(1.0, 2.0).has_contacts_of_a_ball());
    /// ```
    pub fn has_contacts_of_a_ball(&self) -> bool {
        match (self, self.constant_offsets()) {
            (BlendSection::Ball { .. }, _) => true,
            (BlendSection::Chamfer(..), Some([left, right])) => {
                compare_with_tolerance(left, right, LINEAR_RESOLUTION) == Comparison::Within
            }
            (BlendSection::Chamfer(left, right), None) => left == right,
            (BlendSection::EdgeChord(_), _) => false,
        }
    }

    /// The same cross section with its two sides exchanged, for the supports in the other order: a ball and its curve
    /// are symmetric and stay as they are, the offsets or the lengths of a chamfer change places.
    ///
    /// The one conversion from the side of a chain, seen from outside, to the side of the edge of a blend.
    ///
    /// # Returns
    /// The cross section with `left` and `right` exchanged.
    ///
    /// # Cost
    /// O(1) for a ball; a clone of the courses of a chamfer.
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
        BlendSection::similar(section, 1.0, true)
    }

    /// The cross section of the image of a blend under a similarity: every course of a length (the size of the ball,
    /// the offsets) multiplied by `factor`, every course of a shape (the rho of a conic) kept, and with `mirrored` its
    /// sides exchanged ([`BlendSection::swapped`]). A ball under a factor of exactly 1, and a chamfer under it without a
    /// mirror, stay the shared section they are.
    ///
    /// # Cost
    /// O(1) for a ball under the factor 1; a clone of the courses otherwise.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// let chamfer = Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0)));
    /// assert_eq!(BlendSection::similar(&chamfer, 3.0, true).constant_offsets(), Some([6.0, 3.0]));
    /// ```
    pub fn similar(section: &Arc<BlendSection>, factor: f64, mirrored: bool) -> Arc<BlendSection> {
        let unit = compare_exact(factor, 1.0, "a length factor, exactly 1 for a rigid motion") == Ordering::Equal;
        match section.as_ref() {
            BlendSection::Ball { .. } if unit => section.clone(),
            BlendSection::Chamfer(..) | BlendSection::EdgeChord(_) if unit && !mirrored => section.clone(),
            BlendSection::Ball { .. } => Arc::new(section.mapped(|law| law.scaled(factor), Law::clone)),
            BlendSection::Chamfer(left, right) => {
                let (left, right) = (left.scaled(factor), right.scaled(factor));
                Arc::new(if mirrored {
                    BlendSection::Chamfer(right, left)
                } else {
                    BlendSection::Chamfer(left, right)
                })
            }
            BlendSection::EdgeChord(chord) => Arc::new(BlendSection::EdgeChord(chord.similar(factor, mirrored))),
        }
    }

    /// Whether the cross section is the arc of its ball: the ball itself is the section, so it can roll along a cliff
    /// edge with a contact on the edge, and three such sections of one radius meet in a sphere at a corner. A chamfer
    /// has no ball; a conic has one, but its arc needs the tangents of both supports, which a cliff edge does not give,
    /// and no sphere is a conic.
    ///
    /// What the cliff edge and the sphere corner ask, from the curve of the section alone.
    ///
    /// # Returns
    /// True for a ball with the arc as its curve, false for any other curve and for a chamfer.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// assert!(BlendSection::circular(Law::Constant(1.0)).is_ball_arc());
    /// assert!(!BlendSection::conic(Law::Constant(1.0), Law::Constant(0.5)).is_ball_arc());
    /// assert!(!BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)).is_ball_arc());
    /// ```
    pub fn is_ball_arc(&self) -> bool {
        matches!(
            self,
            BlendSection::Ball {
                curve: BallCurve::Arc,
                ..
            }
        )
    }

    /// Whether the band of the section is built up to the point where its supports become tangent. The arc keeps its
    /// full circle there with both contacts at the shoulder. A curvature-continuous band and that of a conic with one ρ
    /// along the Edge close with one row in a pole ([`crate::CurvatureStrip::closed_at`]). A conic of a varying ρ
    /// shrinks as well ([`Self::shrinks_where_tangent`]), but has no such band. A width and a chamfer do not shrink.
    ///
    /// # Returns
    /// True for a ball given by its radius with the arc, a curvature-continuous curve or a conic of a constant ρ.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// assert!(BlendSection::circular(Law::Constant(1.0)).closes_in_a_point());
    /// assert!(BlendSection::conic(Law::Constant(1.0), Law::Constant(0.5)).closes_in_a_point());
    /// ```
    pub fn closes_in_a_point(&self) -> bool {
        match self {
            BlendSection::Ball {
                size: BallSize::Radius(_),
                curve,
            } => match curve {
                BallCurve::Arc | BallCurve::Curvature { .. } => true,
                BallCurve::Conic { rho } => rho.is_constant(),
            },
            BlendSection::Ball {
                size: BallSize::Width(_),
                ..
            }
            | BlendSection::Chamfer(..)
            | BlendSection::EdgeChord(_) => false,
        }
    }

    /// Whether the cross section closes in a point where the supports become tangent, so that the blend can run out
    /// there: the section of a ball whose size is its radius, whose contacts come together as the wedge closes. The
    /// arc of the ball lies between them, a conic in the triangle of the two tangents, which closes with them, and the
    /// transitions of a curvature-continuous section shrink with their distance. A width keeps the contacts apart, and
    /// a chamfer has no ball.
    ///
    /// What the run-out asks, from what fixes the ball alone.
    ///
    /// # Returns
    /// True for a ball of a radius, whatever its curve, false otherwise.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BallCurve, BallSize, BlendSection, Law};
    ///
    /// assert!(BlendSection::circular(Law::Constant(1.0)).shrinks_where_tangent());
    /// assert!(BlendSection::conic(Law::Constant(1.0), Law::Constant(0.5)).shrinks_where_tangent());
    /// let width = BlendSection::Ball {
    ///     size: BallSize::Width(Law::Constant(1.0)),
    ///     curve: BallCurve::Arc,
    /// };
    /// assert!(!width.shrinks_where_tangent());
    /// ```
    pub fn shrinks_where_tangent(&self) -> bool {
        matches!(
            self,
            BlendSection::Ball {
                size: BallSize::Radius(_),
                ..
            }
        )
    }

    /// Whether the cross section is the straight chord of a chamfer, which crosses its supports at an angle and whose
    /// corners are cut flat.
    ///
    /// What decides whether the corners of chamfers apply, one question instead of a match on every kind.
    ///
    /// # Returns
    /// True for a chamfer, false for a ball.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// assert!(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)).is_chord());
    /// assert!(!BlendSection::conic(Law::Constant(1.0), Law::Constant(0.5)).is_chord());
    /// ```
    pub fn is_chord(&self) -> bool {
        matches!(self, BlendSection::Chamfer(..) | BlendSection::EdgeChord(_))
    }

    /// Whether the cross section meets both supports tangentially at its contact points: every curve between the
    /// contact points of a ball leaves them along the supports; the chord of a chamfer crosses them at an angle.
    ///
    /// What decides whether the edges between a blend and its supports are smooth.
    ///
    /// # Returns
    /// True for a ball, false for a chamfer.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSection, Law};
    ///
    /// assert!(BlendSection::conic(Law::Constant(1.0), Law::Constant(0.5)).contacts_tangential());
    /// assert!(!BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)).contacts_tangential());
    /// ```
    pub fn contacts_tangential(&self) -> bool {
        matches!(self, BlendSection::Ball { .. })
    }

    /// An upper bound of the size of the cross section along the edge: the largest size of the ball, or the largest
    /// offset of both courses of a chamfer; of a chamfer measured from its edge the lever of its lengths
    /// ([`EdgeChord::lever`]), beside an angle the given one alone.
    ///
    /// What bounds the width of the strip of a blend, the measure of its extension.
    ///
    /// # Cost
    /// O(1).
    pub fn max_size(&self) -> f64 {
        match self {
            BlendSection::Ball { size, .. } => size.law().max(),
            BlendSection::Chamfer(left, right) => larger_exact(
                left.max(),
                right.max(),
                "bounds of two courses, of which the larger bounds both; a tie changes nothing",
            ),
            BlendSection::EdgeChord(chord) => chord.lever(),
        }
    }
}

/// A side of a surface relative to its normal (not to the facing of a face): the side on which the centre of the cross
/// section of a blend lies, the side out of the material of a face that is drafted.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum NormalSide {
    /// The side the normal points to.
    Positive,
    /// The other side.
    Negative,
}

impl NormalSide {
    /// The side a signed distance along the normal leads to; `Positive` for 0, which leads to none.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::NormalSide;
    ///
    /// assert_eq!([2.5, -2.5].map(NormalSide::of), [NormalSide::Positive, NormalSide::Negative]);
    /// ```
    pub fn of(distance: f64) -> NormalSide {
        match compare_exact(distance, 0.0, "a signed distance as given: its sign names the side") {
            Ordering::Less => NormalSide::Negative,
            Ordering::Equal | Ordering::Greater => NormalSide::Positive,
        }
    }

    /// σ of the side: 1 for `Positive`, −1 for `Negative`, e.g. the sign of an offset towards it.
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

    /// The other side.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SupportSide;
    ///
    /// assert_eq!(SupportSide::Left.other(), SupportSide::Right);
    /// ```
    pub fn other(self) -> SupportSide {
        match self {
            SupportSide::Left => SupportSide::Right,
            SupportSide::Right => SupportSide::Left,
        }
    }

    /// `v` turned by a right angle about the unit tangent `tangent` of the edge, in the sense of this side: from the
    /// normal of its support, towards the side of the centre, to the direction in which the support runs from the edge,
    /// `v` × `tangent` on the left and `tangent` × `v` on the right, however the supports open. The way from a contact
    /// point back to the edge turns by it into that normal. As long as `v` is, where `v` is perpendicular to the
    /// tangent.
    ///
    /// # Cost
    /// O(1), one cross product.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::SupportSide;
    /// use pm_numerics::Vec3;
    ///
    /// // The upper front edge of a box along x, its centre inside: the front runs down, the top runs back.
    /// assert_eq!(SupportSide::Left.quarter_turn(Vec3::Y, Vec3::X), -Vec3::Z);
    /// assert_eq!(SupportSide::Right.quarter_turn(-Vec3::Z, Vec3::X), Vec3::Y);
    /// ```
    pub fn quarter_turn(self, v: Vec3, tangent: Vec3) -> Vec3 {
        match self {
            SupportSide::Left => v.cross(tangent),
            SupportSide::Right => tangent.cross(v),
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

    /// The boundaries of the spans of the support over `region` in its two parameters, ascending, with the edges of
    /// `region`: those of the surface ([`SurfaceEval::spans`]); on a curve those of the curve along it
    /// ([`CurveSupport::spans`]) and none in the angle about it, in which the support turns evenly.
    ///
    /// # Preconditions
    /// `region` is bounded, and lies where the support is evaluated.
    ///
    /// # Cost
    /// Those of the surface or the curve; two allocations.
    pub fn spans(&self, region: Box2) -> (Vec<f64>, Vec<f64>) {
        match self {
            BlendSupport::Surface(surface, _) => surface.spans(region),
            BlendSupport::Curve(curve) => (
                curve.spans(region.min.x, region.max.x),
                vec![region.min.y, region.max.y],
            ),
        }
    }

    /// The distance of `p` from the support, measured towards the side of the centre, with its foot: in closed form on
    /// a surface whose signed distance is a distance ([`Surface::implicit`]), otherwise from the foot by Newton
    /// ([`Surface::foot`]) from `near` within `region`, to [`CORRECTOR_TARGET`].
    ///
    /// The offset of a support, on which the centre of every ball that touches it lies.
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
#[derive(Clone, Debug, PartialEq)]
pub enum BlendSupport {
    /// The cross section touches the surface tangentially, the centre on the side `centre` of its normal.
    Surface(Surface, NormalSide),
    /// The cross section touches the curve: a cliff edge, along which the ball rolls. It has no sense of turning of
    /// the centre about the curve: the parameters of a blend on this support start at a cross section
    /// ([`BlendStart::Section`]), whose angle about the curve fixes the side, and the march keeps it.
    Curve(Arc<CurveSupport>),
}

/// Why a blend has no cross section through a point ([`Blended::section_through`]), or no ball centred at it
/// ([`Blended::ball_through`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SectionThroughError {
    /// Newton found no plane through the point: it did not converge, converged to a plane that holds the point from
    /// its back, or (the plane of the edge) the edge has no tangent at an iterate.
    Solve(SolveError),
    /// The plane through the point lies beyond an end within the grown range of the search, which ends there for this
    /// reason: of the data of the surface (a cross section), or of the course of the edge (a ball: the end of its data
    /// where the surface holds no continuation, or why the continuation ends).
    Ends(DomainLimit),
}

/// The foot of `q` on an edge given by its derivatives `edge` up to the second, by Newton from `near_u` (clamped into
/// `reach`) to [`CORRECTOR_TARGET`] over `reach`: a minimum of the distance, not the farthest point.
///
/// # Preconditions
/// `edge` is defined over `reach`.
///
/// # Errors
/// [`SolveError::Singular`] where the edge has no tangent at the start; [`SolveError::Beyond`] where Newton ends held
/// on an end of `reach` beyond which the distance falls further ([`Newton::minimize`]); [`SolveError::NotConverged`] if
/// Newton does not converge otherwise or converges to a point that is no minimum of the distance.
///
/// # Cost
/// A few evaluations of `edge`.
pub(crate) fn foot_on_edge(
    edge: impl Fn(f64) -> CurveDerivatives,
    q: Vec3,
    near_u: f64,
    reach: Range,
) -> Result<f64, SolveError> {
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
    // The gradient of half the squared distance, (C − q) · C′, with its derivative: the negation of the residual and
    // the Jacobian (q − C) · C′, (q − C) · C″ − C′ · C′ taken before, exact, so that the iterates are the same.
    let x = Newton::minimize(
        |x: &[f64; 1]| {
            let (slope, curvature) = edge(x[0]).squared_distance_derivatives(q);
            ([slope], [[curvature]])
        },
        [start],
        [reach.lo()],
        [reach.hi()],
        CORRECTOR_TARGET * speed,
    )?;
    if edge(x[0]).is_minimum_of_distance(q) {
        Ok(x[0])
    } else {
        Err(SolveError::NotConverged)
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

    /// The velocity of the point `p` under the motion, its change per unit of dt: the direction of a translation, and
    /// z × (p − o) for a rotation about the axis z through o, as long as `p` is far from the axis. At the point of the
    /// edge at t it is the derivative of the edge there.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle, Curve, CurveEval, Frame, Symmetry};
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let rim = Curve::Circle(Circle::new(frame, 2.0));
    /// let turn = Symmetry::of(&rim).expect("a circle turns into itself");
    /// assert_eq!(turn.velocity_at(rim.eval(0.0)), rim.derivative(0.0));
    /// ```
    pub fn velocity_at(&self, p: Vec3) -> Vec3 {
        match self {
            Symmetry::Translation(d) => *d,
            Symmetry::Rotation(frame) => frame.z().cross(p - frame.origin()),
        }
    }

    /// The dt whose motion carries the cross section through `from` into the one through `to`: the distance along
    /// the direction for a translation, the angle about the axis for a rotation, in (−π, π].
    ///
    /// Where along a folded blend a point lies, e.g. whether a point of a support lies in the strip of a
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
/// surface at `v` for every u; `beyond` is greater than [`ON_AXIS`]. Established by [`Blended::apex`].
///
/// # Cost
/// 48 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BandApex {
    /// The side whose contact point lies beyond the axis.
    pub side: SupportSide,
    /// The place on the cross section where the band meets the axis.
    pub v: f64,
    /// The point on the axis.
    pub position: Vec3,
    /// How far that contact point lies from the axis: the radius of the circle on which it runs backwards.
    pub beyond: f64,
}

/// The curve along which a blend touches a support, with its curves on both surfaces, all in the parameter of the
/// edge.
#[derive(Clone, Debug, PartialEq)]
pub struct ContactCurve {
    /// The contact Curve in space at the same parameter as both PCurves.
    pub curve: Curve,
    /// On the Surface of the blend. The place across a procedural band can vary along the contact.
    /// [`Blended::place_of`] converts these parameters to the coordinates of the cross section.
    pub on_blend: PCurve,
    /// The corresponding PCurve in the original frame of the support.
    pub on_support: PCurve,
    /// The deviation allowance between the three Curves, zero when all three are exact.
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
/// symmetry; otherwise it is a [`Surface::Blend`] as the build made it, which nothing has moved yet (its placement the
/// identity), and the cross section a circle, a chord or a conic, the profiles of
/// such a surface ([`SectionProfile`]). The contact points at `t_ref` lie
/// on their supports at the distance of the section from the centre (its radius, or its offset of that side), the left
/// one at negative, the right one at positive place on the cross section. Established by `Surface::blend` and
/// `Blended::new`.
///
/// # Cost
/// About 700 bytes: the surface, both supports, two contact points and the cross section at `t_ref`. A chord costs
/// no more than a circle per evaluation, and its place v is linear.
#[derive(Clone, Debug, PartialEq)]
pub struct Blended {
    /// Folded a cylinder, torus or sphere for a circle, a plane, cone or cylinder for a chord, the extrusion or sweep of
    /// its arc for a conic. A fitted band uses a blend surface or the NURBS of a curvature strip.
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
    /// A ball that stands still ([`Blended::standing_ball`]): its touches; empty for every other blend.
    standing: Option<Box<Standing>>,
}

/// The curve of the cross section of a [`Blended`] at its reference.
///
/// # Cost
/// The size of its largest small variant, the conic; the curvature-continuous curve is boxed, so that the circle,
/// which every rolling ball has, keeps the size of a [`Blended`].
#[derive(Clone, Debug, PartialEq)]
enum CrossShape {
    /// A circle about the centre; v is the angle from the shoulder point, periodic.
    Arc { radius: f64 },
    /// The conic arc between the contact points ([`ConicArc`]); v is linear in its parameter, folded ±half the
    /// distance of the contact points at them, on a blend surface ±1 ([`SectionProfile::Conic`]).
    Conic {
        /// The arc at the reference.
        arc: ConicArc,
        /// The spring solve and its fitted data where the band is a strip, which closes where its supports touch.
        fit: Option<Arc<(BlendDefinition, CurvatureStrip)>>,
        /// The radius of the ball whose feet are the contact points.
        radius: f64,
        /// The range of v that [`Blended::section_range`] gives, the arc with its reach.
        range: (f64, f64),
    },
    /// The curvature-continuous curve between the contact points ([`CurvatureArc`]).
    /// Folded v measures the piece lengths. Fitted v is normalized to ±1 at the springs.
    Curvature {
        /// The curve at the reference.
        arc: Box<CurvatureArc>,
        /// The spring solve and its fitted data when no symmetry carries the section.
        fit: Option<Arc<(BlendDefinition, CurvatureStrip)>>,
        /// The radius of the ball whose feet are the contact points, the springs.
        radius: f64,
        /// The range of v that [`Blended::section_range`] gives, the band with its reach.
        range: (f64, f64),
    },
    /// The line through both contact points; v is the distance from `middle` towards the right contact point.
    Chord {
        /// What the contact points hang on, and with them the centre and the offsets.
        origin: ChordOrigin,
        /// The distances of the contact points from the centre: the offsets of both supports from it, or the lengths
        /// from the point of the edge.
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
    /// (along · u, across · v + shift), `across` ±1, `along` ±1 or, on the sphere of a ball that stands still off a
    /// common axis, its turn rate ([`Blended::standing`]): the torus and the sphere of a circle with the shift β; the
    /// cone and the cylinder of a chord about an axis.
    Scaled { along: f64, across: f64, shift: f64 },
    /// (rho + across · v) · (cos u, sin u), `across` ±1: the plane of a chord about an axis, a ring in the coordinates
    /// of the plane, with the radius `rho` of the middle of the chord. This map alone is not affine.
    Polar { rho: f64, across: f64 },
    /// (v, u): the extrusion and the sweep of a conic, whose profile is the arc over v and whose u runs along the edge.
    Transposed,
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

    /// The curvature of the support at its point `foot` in the plane, positive where it bends towards the point
    /// `towards`: 0 on a line; ±1 / radius on a circle, + where its centre lies on the side of `towards`.
    ///
    /// # Preconditions
    /// `foot` lies on the support; a circle has a radius above 0.
    fn curvature_at(self, foot: Vec2, towards: Vec2) -> f64 {
        match self {
            Section2::Line { .. } => 0.0,
            Section2::Circle { centre, radius, .. } => {
                // (centre − foot) is ±radius along the normal at the foot; its side of the normal towards `towards`
                // is the sign, a product of lengths far from zero.
                let side = (centre - foot).dot(towards - foot);
                match compare_exact(
                    side,
                    0.0,
                    "the side of the centre of a circle, a product of two lengths along one normal",
                ) {
                    Ordering::Greater => 1.0 / radius,
                    Ordering::Less | Ordering::Equal => -1.0 / radius,
                }
            }
        }
    }

    /// The unit normal of the support at its point nearest to `q`, that of its surface; empty at the centre of a
    /// circle.
    fn normal_at(self, q: Vec2) -> Option<Vec2> {
        match self {
            Section2::Line { n, .. } => Some(n),
            Section2::Circle { centre, outward, .. } => (q - centre).normalized().map(|d| d * outward),
        }
    }

    /// How long the way along the support from its point `from` in the direction `along` to its point `to` is, a
    /// measure that orders the points of one support: a length on a line, below 0 where `to` lies behind; on a circle
    /// the angle up to a full turn.
    ///
    /// # Preconditions
    /// Both points lie on the support, and `along` is its direction at `from`.
    fn way(self, from: Vec2, along: Vec2, to: Vec2) -> f64 {
        match self {
            Section2::Line { .. } => (to - from).dot(along),
            Section2::Circle { centre, .. } => {
                let (start, end) = (from - centre, to - centre);
                let turn = atan2(start.cross(end), start.dot(end));
                let turn = match compare_exact(
                    start.cross(along),
                    0.0,
                    "the sense in which a circle is followed: the radius times ±1, far from zero",
                ) {
                    Ordering::Greater => turn,
                    Ordering::Less | Ordering::Equal => -turn,
                };
                unroll(turn, PI, TAU)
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

/// What the contact points of a chord hang on in its cross section ([`ChordSection`]).
#[derive(Clone, Copy, Debug, PartialEq)]
enum ChordOrigin {
    /// They are the feet of the centre in which the offsets of the supports meet ([`BlendSection::Chamfer`]).
    Offsets,
    /// They are measured from the point of the edge ([`BlendSection::EdgeChord`]).
    Edge(EdgeChord),
}

impl ChordOrigin {
    /// The stop at t0 where the surfaces of two supports, which keep their shape along the edge, hold no chord. A
    /// centre belongs to the two surfaces, so for one it is a limit. Contact points measured from the edge lie on the
    /// body, which can go on from a support into another face: what the two surfaces hold leaves the chord open.
    ///
    /// # Parameters
    /// - `ends_at_axis`: the support that ends at the axis of the edge before its contact point, where one does.
    fn missing(self, t0: f64, ends_at_axis: Option<SupportSide>) -> SectionStop {
        match self {
            ChordOrigin::Offsets => SectionStop::limit(t0),
            ChordOrigin::Edge(_) => SectionStop::unresolved(t0, SectionRejection::Supports { ends_at_axis }),
        }
    }
}

/// The cross section of a chamfer at t0, as far as it does not depend on the motion along the edge: its contact points
/// and what they hang on, in the coordinates of the plane of the cross section.
struct ChordSection<'a> {
    symmetry: Symmetry,
    plane: &'a CrossPlane,
    origin: ChordOrigin,
    /// The point the contact points have their distances from: the centre C in which the offsets of the supports meet,
    /// or the point of the edge itself.
    centre: Vec2,
    /// The point of the edge.
    edge_point: Vec2,
    /// The contact points on the left and the right support.
    feet: [Vec2; 2],
    /// Along the normal of each support at its contact point, towards the side of the centre, of any length.
    normals: [Vec2; 2],
    /// The distances of the contact points from `centre`, those of a centre signed along `normals`.
    offsets: [f64; 2],
    /// The unit tangent of the edge at t0.
    tangent: Vec3,
}

impl ChordSection<'_> {
    /// How far each foot lies from the edge on its support, along the support at the foot, against the linear
    /// resolution: `Greater` on the side of the edge where the support lies ([`SupportSide::quarter_turn`]), `Within`
    /// at the edge, `Less` beyond it.
    ///
    /// # Cost
    /// O(1), two cross products.
    fn feet_beside_the_edge(&self) -> [Comparison; 2] {
        [SupportSide::Left, SupportSide::Right].map(|side| {
            let k = side.index();
            let along = side.quarter_turn(self.plane.vector(self.normals[k]), self.tangent);
            let from_edge = self.plane.vector(self.feet[k] - self.edge_point);
            match along.normalized() {
                Some(direction) => classify(from_edge.dot(direction), LINEAR_RESOLUTION),
                None => Comparison::Within,
            }
        })
    }
}

/// The cross section at t0 of a ball whose curve between the contact points is not its arc (a conic, a
/// curvature-continuous curve), as far as it does not depend on the motion: the centre of the ball, the feet of that
/// centre, in the coordinates of the plane of the cross section, and the curve.
struct ProfileSection<'a> {
    symmetry: Symmetry,
    plane: &'a CrossPlane,
    /// The edge, along which the curve is swept about an axis.
    edge: &'a Curve,
    /// The centre C of the ball.
    centre: Vec2,
    /// The feet of C on the left and the right support.
    feet: [Vec2; 2],
    /// The radius of the ball.
    radius: f64,
    /// The curve between the feet.
    curve: ProfileCurve,
}

/// The curve of a [`ProfileSection`] at t0, with its parameters there.
#[derive(Clone, Copy, Debug)]
enum ProfileCurve {
    /// The conic whose shoulder lies at `rho` between the middle of the contact points and the apex.
    Conic { rho: f64 },
    /// The curvature-continuous curve with the share `shape` of the turn in its transitions, and the traces of the
    /// supports at the contact points.
    Curvature { shape: f64, g3: bool, jets: [SpringJet; 2] },
}

/// Why a blend does not fold: it is then the procedural surface, which reports its own failure.
#[derive(Clone, Copy, Debug, PartialEq)]
enum NotFolded {
    /// Only the caller knows whether the edge lies on the supports, and it does not say so.
    EdgeNotOnSupports,
    /// The edge is neither a line nor a circle.
    EdgeWithoutSymmetry,
    /// A course of the cross section (its size, or the rho of a conic) changes along the edge.
    CourseNotConstant,
    /// A support changes its shape under the motion along the edge.
    SupportChangesShape,
    /// A support has no line or circle in the plane of the cross section.
    SupportWithoutSection,
    /// The edge has no direction at t0.
    EdgeWithoutTangent,
    /// A contact point lies on the far side of the axis, or on it where the surface is not the sphere.
    ContactOffItsSide,
    /// A chord, or a curve between the contacts of a ball other than its arc, along a curve: none rolls a ball along a
    /// cliff edge.
    ChordOnACurve,
    /// The band of a conic or of a curvature-continuous section comes within [`ON_AXIS`] of the axis of the rotation or
    /// crosses it: its surface of revolution is not regular there.
    ProfileReachesAxis,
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
            values.push(Tagged::value(
                "section.support",
                TracedPolyline::new(support.drawn(self, near, reach)),
            ));
        }
        for offset in offsets.into_iter().flatten() {
            values.push(Tagged::value(
                "section.offset",
                TracedPolyline::new(offset.drawn(self, near, reach)),
            ));
        }
        values.push(Tagged::value(
            "section.candidate",
            TracedPoints::new(met.iter().map(|q| self.point(*q)).collect()),
        ));
        if let Some(m) = centre {
            let feet: Vec<Vec3> = supports
                .iter()
                .filter_map(|s| s.foot(m))
                .map(|q| self.point(q))
                .collect();
            values.push(Tagged::value("contact.point", TracedPoints::new(feet.clone())));
            values.push(Tagged::value("centre", TracedPoints::new(vec![self.point(m)])));
            match ball {
                Some(radius) => {
                    let (x, y) = (self.a * radius, self.b * radius);
                    values.push(Tagged::value(
                        "ball",
                        TracedPolyline::arc(self.point(m), x, y, (0.0, TAU), DRAWN_CHORDS),
                    ));
                }
                None => values.push(Tagged::value("chord", TracedPolyline::new(feet))),
            }
        }
        values
    }
}

/// The cut of a fold at t0: the symmetry of the edge, the plane of the cross section, both supports in it with the
/// sign of the side the ball takes on each, and what tells the candidates for the centre apart: the direction the edge
/// opens to, and beside a support by a curve the foot known on the other support.
///
/// Invariant: both supports keep their shape under the symmetry, so that the cut is the same at every place of the
/// edge moved by the motion. Established by [`FoldCut::of`].
struct FoldCut {
    symmetry: Symmetry,
    plane: CrossPlane,
    supports: [(Section2, f64); 2],
    e_point: Vec3,
    opening: Option<Vec3>,
    known_foot: Option<(Section2, Vec2)>,
}

impl FoldCut {
    /// The cut of the blend between `left` and `right` along `edge` at t0. `near`, for a support by a curve: the
    /// parameter of a cross section known and the places on both supports there.
    ///
    /// # Errors
    /// [`NotFolded::EdgeWithoutSymmetry`], [`NotFolded::SupportChangesShape`], [`NotFolded::EdgeWithoutTangent`],
    /// [`NotFolded::SupportWithoutSection`].
    ///
    /// # Cost
    /// O(1): a projection of the edge point per support.
    fn of(
        left: &BlendSupport,
        right: &BlendSupport,
        edge: &Curve,
        t0: f64,
        opening: Option<Vec3>,
        near: Option<(f64, [Vec2; 2])>,
    ) -> Result<FoldCut, NotFolded> {
        let symmetry = Symmetry::of(edge).ok_or(NotFolded::EdgeWithoutSymmetry)?;
        let keeps_shape = |support: &BlendSupport| match support {
            BlendSupport::Surface(surface, _) => surface.invariant_under(&symmetry),
            BlendSupport::Curve(curve) => curve.keeps_distance_under(&symmetry),
        };
        if !keeps_shape(left) || !keeps_shape(right) {
            return Err(NotFolded::SupportChangesShape);
        }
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
        let sl = section_of(left).ok_or(NotFolded::SupportWithoutSection)?;
        let sr = section_of(right).ok_or(NotFolded::SupportWithoutSection)?;
        // By a curve: the ball whose foot on the other support lies nearest to the place known there, turned into the
        // plane of the cross section.
        let known_foot: Option<(Section2, Vec2)> = near.and_then(|(at, seeds)| {
            let (k, kept, cut) = match (left, right) {
                (BlendSupport::Curve(_), BlendSupport::Surface(s, _)) => (1, s, sr.0),
                (BlendSupport::Surface(s, _), BlendSupport::Curve(_)) => (0, s, sl.0),
                _ => return None,
            };
            let place = kept.eval(seeds[k].x, seeds[k].y);
            Some((cut, plane.coordinates(symmetry.motion(t0 - at).apply_point(place))))
        });
        Ok(FoldCut {
            symmetry,
            plane,
            supports: [sl, sr],
            e_point,
            opening,
            known_foot,
        })
    }

    /// The centre of the cross section whose distances from the left and the right support are `distances`: both
    /// supports moved by them, the points where those meet, and the nearest of these, a candidate on the side the edge
    /// opens to first; nearest to the edge point, or beside a curve the one whose foot on the other support lies
    /// nearest to the foot known there.
    ///
    /// # Returns
    /// The moved supports, the candidates and the centre; empty where none meet.
    ///
    /// # Cost
    /// O(1).
    fn centre(&self, distances: [f64; 2]) -> ([Option<Section2>; 2], Vec<Vec2>, Option<Vec2>) {
        let [(sl, left_sign), (sr, right_sign)] = self.supports;
        let offsets = [
            sl.offset(left_sign * distances[0]),
            sr.offset(right_sign * distances[1]),
        ];
        let met = match offsets {
            [Some(ol), Some(or)] => ol.meet(or),
            _ => Vec::new(),
        };
        let e2 = self.plane.coordinates(self.e_point);
        // A candidate on the side the edge opens to comes first; a length along that direction within the linear
        // resolution lies on no side.
        let beside = |p: Vec2| {
            self.opening.is_some_and(|d| {
                match classify((self.plane.point(p) - self.e_point).dot(d), LINEAR_RESOLUTION) {
                    Comparison::Greater => false,
                    Comparison::Less | Comparison::Within => true,
                }
            })
        };
        let measure = |p: Vec2| match self.known_foot {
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
        (offsets, met, nearest)
    }

    /// The cross section of a chamfer measured from the edge ([`EdgeChord`]), whose unit tangent at t0 is `tangent`.
    /// The contact point of a given length is the point of its support at that length from the point of the edge, on
    /// the side to which the support runs from it; the contact point beside an angle is the first point on the way over
    /// its support from the edge in which the chord from the other one at that angle meets it. A chord from beyond the
    /// far end of a round face meets the circle there before it comes to that point.
    ///
    /// # Returns
    /// Empty where a support does not reach its length, where the chord does not meet the other support, or where it
    /// meets it so flat that turning it by the angular resolution would move the contact point by more than the linear
    /// resolution.
    ///
    /// # Cost
    /// O(1).
    fn edge_chord(&self, chord: EdgeChord, tangent: Vec3) -> Option<ChordSection<'_>> {
        let edge_point = self.plane.coordinates(self.e_point);
        let normal = |side: SupportSide, q: Vec2| {
            let (support, sign) = self.supports[side.index()];
            support.normal_at(q).map(|n| n * sign)
        };
        // The direction in which a support runs from the edge.
        let runs = |side: SupportSide| {
            let along = side.quarter_turn(self.plane.vector(normal(side, edge_point)?), tangent);
            Some(self.plane.direction(along))
        };
        let at_length = |side: SupportSide, length: f64| {
            let along = runs(side)?;
            let around = Section2::Circle {
                centre: edge_point,
                radius: length,
                outward: 1.0,
            };
            let (support, _) = self.supports[side.index()];
            support.meet(around).into_iter().max_by(|p, q| {
                compare_exact(
                    (*p - edge_point).dot(along),
                    (*q - edge_point).dot(along),
                    "the two points of a support at one length from the edge, on opposite sides of it; on a tie, where \
                     the support ends its reach, either is it",
                )
            })
        };
        let feet = match chord {
            EdgeChord::Lengths([left, right]) => [
                at_length(SupportSide::Left, left)?,
                at_length(SupportSide::Right, right)?,
            ],
            EdgeChord::LengthAngle { side, length, angle } => {
                let given = at_length(side, length)?;
                let to_edge = (edge_point - given).normalized()?;
                // Across the line to the edge, to the side on which the other support runs: that line is the reverse of
                // the way of the given support from the edge.
                let across = self
                    .plane
                    .direction(side.quarter_turn(self.plane.vector(to_edge), tangent));
                let along = to_edge * cos(angle) + across * sin(angle);
                let normal_of_chord = along.perpendicular();
                let line = Section2::Line {
                    n: normal_of_chord,
                    c: normal_of_chord.dot(given),
                };
                let (support, _) = self.supports[side.other().index()];
                let from_the_edge = runs(side.other())?;
                let ahead = |p: Vec2| (p - given).dot(along);
                let other = support
                    .meet(line)
                    .into_iter()
                    .filter(|&p| classify(ahead(p), LINEAR_RESOLUTION) == Comparison::Greater)
                    .min_by(|&p, &q| {
                        compare_exact(
                            support.way(edge_point, from_the_edge, p),
                            support.way(edge_point, from_the_edge, q),
                            "the points in which a chord meets a support, the first of which on the way from the edge \
                             is its contact point; on a tie, where it touches the support, either is it",
                        )
                    })?;
                let steepness = support.normal_at(other)?.dot(along).abs();
                match classify(ahead(other) * ANGULAR_RESOLUTION, LINEAR_RESOLUTION * steepness) {
                    Comparison::Greater => return None,
                    Comparison::Less | Comparison::Within => {}
                }
                match side {
                    SupportSide::Left => [given, other],
                    SupportSide::Right => [other, given],
                }
            }
        };
        Some(ChordSection {
            symmetry: self.symmetry,
            plane: &self.plane,
            origin: ChordOrigin::Edge(chord),
            centre: edge_point,
            edge_point,
            feet,
            normals: [
                normal(SupportSide::Left, feet[0])?,
                normal(SupportSide::Right, feet[1])?,
            ],
            offsets: feet.map(|foot| (foot - edge_point).length()),
            tangent,
        })
    }

    /// The distance of the two contact points of the ball of radius `radius`: the feet of its centre ([`FoldCut::centre`])
    /// on both supports; empty where the ball has no centre or a foot.
    ///
    /// # Cost
    /// O(1).
    fn chord_of(&self, radius: f64) -> Option<f64> {
        let centre = self.centre([radius; 2]).2?;
        let [(sl, _), (sr, _)] = self.supports;
        Some((sl.foot(centre)? - sr.foot(centre)?).length())
    }

    /// The radius of the ball whose contact points lie `width` apart in the plane of the cross section: on two lines
    /// whose normals turn by θ, w / (2 · sin(θ / 2)), which the first step meets, since the distance of the contact
    /// points is proportional to the radius there; on circles a root search ([`Roots::find_in`]) on that distance less
    /// the width, over a bracket from that first step doubled or halved until the distance changes its side of the
    /// width, with the slope of the proportional distance as its derivative. The width is met to the target of a
    /// corrector ([`CORRECTOR_TARGET`]).
    ///
    /// # Returns
    /// The radius; empty where no ball between the linear resolution and the extent of the model space has contact
    /// points that far apart, or where a ball on the way has no centre.
    ///
    /// # Cost
    /// O(1) on two lines; otherwise a doubling per factor of 2 between the first step and the bracket, and the steps of
    /// the root search, each O(1).
    fn radius_of_width(&self, width: f64) -> Option<f64> {
        let miss = |r: f64| self.chord_of(r).map(|chord| (chord - width, chord));
        let (first_miss, first_chord) = miss(width)?;
        if classify(first_miss, CORRECTOR_TARGET) == Comparison::Within {
            return Some(width);
        }
        // The proportional distance: on two lines the first step meets the width.
        let start = width * width / first_chord;
        let (start_miss, start_chord) = miss(start)?;
        let slope = |chord: f64, r: f64| chord / r;
        let mut near = (start, (start_miss, slope(start_chord, start)));
        let side = classify(start_miss, CORRECTOR_TARGET);
        let factor = match side {
            Comparison::Within => return Some(start),
            Comparison::Less => 2.0,
            Comparison::Greater => 0.5,
        };
        let mut far = near;
        loop {
            let r = far.0 * factor;
            let inside = compare_exact(r, MODEL_EXTENT, "a radius against the extent of the model space")
                != Ordering::Greater
                && compare_exact(r, LINEAR_RESOLUTION, "a radius against the linear resolution") != Ordering::Less;
            if !inside {
                return None;
            }
            let (m, chord) = miss(r)?;
            near = far;
            far = (r, (m, slope(chord, r)));
            let here = classify(m, CORRECTOR_TARGET);
            if here == Comparison::Within {
                return Some(r);
            }
            if here != side {
                break;
            }
        }
        let (a, b) = match side {
            Comparison::Less => (near, far),
            Comparison::Greater | Comparison::Within => (far, near),
        };
        Roots::find_in_from(
            |r| miss(r).map_or((f64::NAN, 0.0), |(m, chord)| (m, slope(chord, r))),
            a,
            b,
            CORRECTOR_TARGET,
        )
        .ok()
    }
}

impl Surface {
    /// The radius of the ball whose contact points lie `width` apart across the blend between `left` and `right`
    /// along `edge` (a chord width, [`BallSize::Width`]), where that blend folds: the edge and both supports share a
    /// symmetry, so that the radius is the same along the whole edge; solved in the plane of the cross section at t0
    /// as the fold solves it. `opening` tells the balls apart as for `Surface::blend_opening`.
    ///
    /// # Returns
    /// Empty where the blend does not fold, so that the radius may vary along the edge; inside, the radius.
    ///
    /// # Errors
    /// Inside the result: [`BlendSurfaceError::NoSection`] at t0 where no ball between the linear resolution and the
    /// extent of the model space has contact points that far apart.
    ///
    /// # Cost
    /// O(1) between planes; a root search of O(1) steps otherwise.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{BlendSupport, Curve, Frame, Line, NormalSide, Plane, Surface};
    /// use pm_numerics::Vec3;
    ///
    /// let plane = |normal| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, normal, Vec3::X).expect("a frame")));
    /// let (front, top) = (plane(-Vec3::Y), plane(Vec3::Z));
    /// let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let radius = Surface::folded_ball_of_width(
    ///     &BlendSupport::Surface(front, NormalSide::Negative),
    ///     &BlendSupport::Surface(top, NormalSide::Negative),
    ///     &edge,
    ///     0.0,
    ///     2.0,
    ///     None,
    /// )
    /// .expect("a line between two planes folds")
    /// .expect("a ball fits");
    /// // At a right angle the contact points of the ball of radius r lie r · √2 apart.
    /// assert!((radius - std::f64::consts::SQRT_2).abs() < 1e-9);
    /// ```
    pub fn folded_ball_of_width(
        left: &BlendSupport,
        right: &BlendSupport,
        edge: &Curve,
        t0: f64,
        width: f64,
        opening: Option<Vec3>,
    ) -> Option<Result<f64, BlendSurfaceError>> {
        let cut = FoldCut::of(left, right, edge, t0, opening, None).ok()?;
        Some(
            cut.radius_of_width(width)
                .ok_or(BlendSurfaceError::NoSection(SectionStop::limit(t0))),
        )
    }

    /// The folded blend of `Surface::blend`, or empty where it does not fold (why is drawn as the step
    /// `fold.declined`): the folding of `Surface::blend_opening` of the build, which builds
    /// the blend surface where this declines. Where no common axis folds the blend, the ball that stands still on a
    /// closed run off a common axis ([`Blended::standing`]), whose sphere turns about an axis of its own.
    ///
    /// # Preconditions
    /// As for `Surface::blend_opening`.
    ///
    /// # Errors
    /// Inside the result: as for `Surface::blend` folded.
    ///
    /// # Cost
    /// As for `Surface::blend` folded: O(1).
    #[allow(
        clippy::too_many_arguments,
        reason = "the parameters of a blend surface, as the geometry names them, and what tells its candidates apart"
    )]
    pub fn folded_blend(
        left: &BlendSupport,
        right: &BlendSupport,
        section: &Arc<BlendSection>,
        edge: &Curve,
        (t0, t1): (f64, f64),
        on_supports: bool,
        start: BlendStart,
        opening: Option<Vec3>,
    ) -> Option<Result<Blended, BlendSurfaceError>> {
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
                    Ok(folded) => return Some(folded),
                    Err(why) if on_a_curve => why,
                    // Off a common axis the ball may still stand still on a closed run: the same sphere, turned about
                    // its own axis.
                    Err(why) => match Surface::standing_blend(left, right, section, edge, (t0, t1), start) {
                        Some(standing) => return Some(Ok(standing)),
                        None => why,
                    },
                }
            }
        } else {
            NotFolded::EdgeNotOnSupports
        };
        Trace::step(Module::Geometry, "fold.declined", || {
            (format!("{declined:?}"), vec![drawn_curve("blended-edge", edge, t0, t1)])
        });
        None
    }

    /// The folded blend, see `Surface::blend`, or why it does not fold; `t1` only bounds what its steps draw. `near`,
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
        let cut = FoldCut::of(left, right, edge, t0, opening, near)?;
        if !section.is_constant() {
            return Err(NotFolded::CourseNotConstant);
        }
        let (left_surface, right_surface) = (left.surface(), right.surface());
        let no_section = Ok(Err(BlendSurfaceError::NoSection(SectionStop::limit(t0))));
        // The ball of a width is the ball of the radius solved in the plane of the cross section, the same along the
        // whole edge, since the motion keeps the supports.
        let resolved;
        let section = match section.as_ref() {
            BlendSection::Ball {
                size: BallSize::Width(width),
                ..
            } => {
                let Some(radius) = cut.radius_of_width(width.at(0.0)) else {
                    return no_section;
                };
                resolved = Arc::new(section.with_ball_radius(radius));
                &resolved
            }
            BlendSection::Ball { .. } | BlendSection::Chamfer(..) | BlendSection::EdgeChord(_) => section,
        };
        // A circle has one radius: both distances from the centre are it.
        let ball = section.constant_size();
        if ball.is_none() && near.is_some() {
            return Err(NotFolded::ChordOnACurve);
        }
        let symmetry = cut.symmetry;
        Trace::step(Module::Geometry, "fold.symmetry", || {
            let shape = match (ball, section.constant_offsets()) {
                (Some(radius), _) => format!("r = {radius}"),
                (None, Some([left, right])) => format!("offsets {left}, {right}"),
                (None, None) => format!("{section:?}"),
            };
            (
                format!("{symmetry:?}, both supports keep their shape: {left_surface}, {right_surface}; {shape}"),
                vec![drawn_curve("blended-edge", edge, t0, t1)],
            )
        });
        if let Some(chord) = section.edge_chord() {
            let tangent = edge.derivative(t0).normalized().ok_or(NotFolded::EdgeWithoutTangent)?;
            let cross = cut.edge_chord(chord, tangent);
            Trace::step(Module::Geometry, "fold.chord", || {
                let (plane, near_edge) = (&cut.plane, cut.plane.coordinates(cut.e_point));
                let supports = cut.supports.map(|(support, _)| support);
                let mut values = plane.drawn(supports, [None, None], &[], None, chord.lever(), None, near_edge);
                if let Some(cross) = &cross {
                    let feet: Vec<Vec3> = cross.feet.iter().map(|&q| plane.point(q)).collect();
                    values.push(Tagged::value("contact.point", TracedPoints::new(feet.clone())));
                    values.push(Tagged::value("chord", TracedPolyline::new(feet)));
                }
                let text = match &cross {
                    Some(_) => "a contact point on each support, measured from the edge",
                    None => "a support without its contact point",
                };
                (text.to_string(), values)
            });
            let Some(cross) = cross else {
                return Ok(Err(BlendSurfaceError::NoSection(
                    ChordOrigin::Edge(chord).missing(t0, None),
                )));
            };
            let supports = [left_surface, right_surface];
            return Ok(Surface::fold_chord(&cross, supports, cut.e_point, t0, t1));
        }
        let distances = section
            .constant_offsets()
            .expect("the courses of the section are constant and its ball has a radius");
        let size = larger_exact(
            distances[0],
            distances[1],
            "stored sizes of the cross section, the larger of which is its lever; a tie changes nothing",
        );
        let (e_point, plane) = (cut.e_point, &cut.plane);
        let [(sl, _), (sr, _)] = cut.supports;
        let e2 = plane.coordinates(e_point);
        let (offsets, met, nearest) = cut.centre(distances);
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
        // A curve between the contacts other than the arc of the ball: the traces of the supports in the plane are
        // lines and circles, whose curvature is constant along them.
        let profile = match section.as_ref() {
            BlendSection::Ball {
                curve: BallCurve::Conic { rho },
                ..
            } => Some(ProfileCurve::Conic { rho: rho.at(0.0) }),
            BlendSection::Ball {
                curve: BallCurve::Curvature { shape, g3 },
                ..
            } => Some(ProfileCurve::Curvature {
                shape: *shape,
                g3: *g3,
                jets: [(sl, cl), (sr, cr)].map(|(support, foot)| SpringJet {
                    curvature: support.curvature_at(foot, m2),
                    rate: 0.0,
                }),
            }),
            BlendSection::Ball {
                curve: BallCurve::Arc, ..
            }
            | BlendSection::Chamfer(..)
            | BlendSection::EdgeChord(_) => None,
        };
        if let Some(curve) = profile {
            let cross = ProfileSection {
                symmetry,
                plane,
                edge,
                centre: m2,
                feet: [cl, cr],
                radius: distances[0],
                curve,
            };
            return Surface::fold_profile(&cross, [left_surface, right_surface], e_point, t0, t1);
        }
        let Some(radius) = ball else {
            let cross = ChordSection {
                symmetry,
                plane,
                origin: ChordOrigin::Offsets,
                centre: m2,
                edge_point: e2,
                feet: [cl, cr],
                // An offset is the signed length of the way from the foot to the centre along the normal, so their
                // product points along the normal.
                normals: [(m2 - cl) * distances[0], (m2 - cr) * distances[1]],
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
        // crosses the axis, a lemon torus whose band folds beyond the axis (`Blended::band_folds`, trimmed there by
        // the operation, [`Blended::apex`]); farther off, or with the axis on its rim, the tube does not reach across,
        // and there is no section.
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
        let mut blended = Blended {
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
            standing: None,
        };
        // The sphere of a centre on the axis is the ball that stands still with a common axis: it touches a support in
        // its pole where the contact point lies on the axis, otherwise along the circle of the contact point about it.
        if let (true, Symmetry::Rotation(frame)) = (on_axis, symmetry) {
            let touch = |p: Vec3| match blended.around_axis(&frame, p) {
                Some(Curve::Circle(circle)) => Touch::Circle(circle),
                Some(_) | None => Touch::Point(p),
            };
            let touches = [touch(left_point), touch(right_point)];
            blended.standing = Some(Box::new(Standing {
                touches,
                turn_rate: None,
            }));
        }
        Ok(Ok(blended.facing_decided(t0, t1)))
    }

    /// The folded chord of a chamfer, from its cross section at t0 ([`ChordSection`]), between the surfaces of its
    /// supports. M is the middle of the contact points and X the unit direction from the left to the right one, so that
    /// the cross section is S = M + v · X with v_left = −ℓ/2 and v_right = ℓ/2 for the distance ℓ of the contact
    /// points; e is the unit normal of the chord away from the centre, which is not M − C for different offsets, and
    /// towards the edge where the contact points are measured from it.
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
    /// v = 0 lies in the middle of the contact points, not at the point nearest to the edge, so that the place of the
    /// contact points is symmetric and independent of how the supports open. Whether X_ρ or X_h is zero is decided by
    /// the rule for directions: over the band of length ℓ it departs from the axis or the radial direction by at most
    /// the linear resolution; the contact points then lie within half the linear resolution of the surface. A contact
    /// point within [`ON_AXIS`] of the axis lies on it: the cone has its apex there, the pole of the contact curve.
    ///
    /// Where the edge is more tightly curved than a contact point is far, that point lies beyond the axis, on a plane
    /// across it or on a sphere, whose traces go on there. The chord crosses the axis in the apex of its cone, and the
    /// band folds beyond it ([`Blended::apex`]). M may then lie on the axis or beyond it, so the frame of the cone lies
    /// at the height of the other contact point Q in place of M, with ρ(Q) as the radius, and v on the surface counts
    /// from there: ε·(v − v_Q). The range of v ends at the apex.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at t0 where the centre of two offsets is not decided: moving a direction of a
    /// support by the angular resolution would move the centre by more than the linear resolution (a blade of material,
    /// where the offsets run almost parallel and meet far off), the chord runs through the centre or, measured from the
    /// edge, through the edge, a contact point lies beyond the edge, off its support, or beyond the axis on a support
    /// that ends there: a limit for two offsets, unresolved for a chord measured from the edge
    /// ([`ChordOrigin::missing`]). [`BlendSurfaceError::TooNarrow`] where the contact points lie closer than
    /// [`MIN_CHORD_WIDTH`], also exactly on each other. [`BlendSurfaceError::Unsupported`] where a chord beyond the
    /// axis has no apex: both contact points lie there, or the chord crosses the axis at a right angle.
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
        let no_section = Err(BlendSurfaceError::NoSection(cross.origin.missing(t0, None)));
        let [mut cl, mut cr] = cross.feet;
        // About an axis a contact point on it is a pole. A contact point lies beyond it where the edge is more tightly
        // curved than that point is far: the plane of the cross section goes on there, and with it the line or the
        // circle in which it cuts a plane or a sphere; every other support ends at the axis.
        let mut beyond = [false; 2];
        if let Symmetry::Rotation(_) = cross.symmetry {
            for (side, foot) in [(SupportSide::Left, &mut cl), (SupportSide::Right, &mut cr)] {
                let k = side.index();
                match classify(foot.x, ON_AXIS) {
                    Comparison::Less if matches!(supports[k], Surface::Plane(_) | Surface::Sphere(_)) => {
                        beyond[k] = true;
                    }
                    Comparison::Less => {
                        return Err(BlendSurfaceError::NoSection(cross.origin.missing(t0, Some(side))));
                    }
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
        if cross.origin == ChordOrigin::Offsets {
            // The centre moves by reach · δ / sin θ when a direction turns by δ, with θ the angle between the supports
            // at the feet. A centre that moves by more than the linear resolution under the angular resolution is
            // noise.
            let (Some(to_left), Some(to_right)) = ((cross.centre - cl).normalized(), (cross.centre - cr).normalized())
            else {
                return no_section;
            };
            let reach = (cross.centre - cross.edge_point).length();
            let leverage = reach * ANGULAR_RESOLUTION;
            if classify(leverage, LINEAR_RESOLUTION * to_left.cross(to_right).abs()) == Comparison::Greater {
                return no_section;
            }
        }
        // A foot beyond the edge lies off its support, and no chord joins the supports. Both feet lie beyond it only
        // for supports given in the wrong order.
        let plane = cross.plane;
        let on_supports = cross.feet_beside_the_edge();
        assert!(
            on_supports.iter().any(|&place| place != Comparison::Less),
            "the left support of a blend lies at negative place on the cross section, the right one at positive: both \
             feet {cl:?} and {cr:?} lie beyond the edge {:?} in the plane of the cross section",
            cross.edge_point
        );
        if on_supports.iter().any(|&place| place != Comparison::Greater) {
            return no_section;
        }
        let middle = (cl + cr) * 0.5;
        let x = (cr - cl) * (1.0 / width);
        // The side of the chord away from the centre; with the centre on the chord there is none. Beyond a support the
        // centre crosses the chord (edge, feet and centre lie on a circle with the diameter from the edge to the
        // centre, and the centre passes a foot on it), so there the side towards the edge says the same: the feet then
        // lie on their supports ([`BlendSection::Chamfer`]). Contact points measured from the edge have that side
        // alone.
        let normal = x.perpendicular();
        let inside = cross.origin == ChordOrigin::Offsets
            && cross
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
        let (mut along, mut shoulder) = (plane.vector(x), plane.vector(away));
        let (mid, centre) = (plane.point(middle), plane.point(cross.centre));
        let in_order = compare_exact(
            along.dot(shoulder.cross(cross.tangent)),
            0.0,
            "the direction of the chord is parallel to e × T: the product is ±1, far from zero",
        ) == Ordering::Greater;
        match cross.origin {
            ChordOrigin::Offsets => assert!(
                in_order,
                "the feet lie on their supports, so the chord runs from the left one to the right one: from {cl:?} to \
                 {cr:?} in the plane of the cross section"
            ),
            // A support that bends round the edge crosses the other one before its length: the contact points have
            // passed each other, and nothing lies between the supports there.
            ChordOrigin::Edge(_) if !in_order => return no_section,
            ChordOrigin::Edge(_) => {}
        }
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
                // The point of the chord whose circle the surface is given by, and its place v: the middle, or, since
                // the middle may lie beyond the axis with one contact point, the other contact point. A chord wholly
                // beyond the axis has no part that turns about it on the side of the edge.
                let (at, place) = match beyond {
                    [false, false] => (middle, 0.0),
                    [false, true] => (cl, -half),
                    [true, false] => (cr, half),
                    [true, true] => return Err(BlendSurfaceError::Unsupported),
                };
                let (rho, h) = (at.x, at.y);
                // The chord lies on the axis: no surface.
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
                    // A flat band crosses the axis in its own plane, without an apex.
                    if beyond.contains(&true) {
                        return Err(BlendSurfaceError::Unsupported);
                    }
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
                    stop_at(place + epsilon * cone.apex_v(), x.x);
                    let map = PlaceMap::Scaled {
                        along: eta,
                        across: epsilon,
                        shift: -epsilon * place,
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
                origin: cross.origin,
                offsets: cross.offsets,
                middle: mid,
                along,
                range,
            },
            map,
            beta: 0.0,
            standing: None,
        };
        Ok(blended.facing_decided(t0, t1))
    }

    /// The folded blend of a curve between the contacts of a ball other than its arc, from its cross section at t0
    /// ([`ProfileSection`]), between the surfaces of its supports: the curve between the feet of the ball, a conic
    /// ([`ConicArc::of_ball`]) or the curvature-continuous curve ([`CurvatureArc::layout`]), moved along the edge.
    ///
    /// | Symmetry | Surface | (u, v) on the surface |
    /// |---|---|---|
    /// | Translation | extrusion of the curve at u = 0 along the edge | (v, u) |
    /// | Rotation | sweep of the curve along the circle of the edge, a surface of revolution | (v, u) |
    ///
    /// v is the parameter of the curve ([`ConicArc::curve`], [`CurvatureArc::curve`]); u is the parameter of the edge,
    /// which moves the curve by the symmetry. About an axis the curve with its reach stays off the axis: every control
    /// point of it, whose hull holds the curve, lies farther than [`ON_AXIS`] from the axis on the side of the edge, the
    /// reach narrowed until it does ([`ConicArc::within`], [`CurvatureArc::within`]).
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] at t0 where the apex of a conic is not decided (a blade whose tangents run
    /// almost parallel) or a curvature-continuous curve has no layout; [`BlendSurfaceError::TooNarrow`] where the
    /// contact points lie closer than [`MIN_CHORD_WIDTH`]; not folded ([`NotFolded::ProfileReachesAxis`]) where the band
    /// itself reaches the axis of a rotation.
    ///
    /// # Cost
    /// The curve (O(1) for a conic, a layout for the curvature-continuous curve) and the surface, no fit.
    fn fold_profile(
        cross: &ProfileSection<'_>,
        supports: [&Surface; 2],
        e_point: Vec3,
        t0: f64,
        t1: f64,
    ) -> Result<Result<Blended, BlendSurfaceError>, NotFolded> {
        let plane = cross.plane;
        let [cl, cr] = cross.feet;
        let width = (cr - cl).length();
        match classify(width, MIN_CHORD_WIDTH) {
            Comparison::Greater => {}
            Comparison::Less | Comparison::Within => return Ok(Err(BlendSurfaceError::TooNarrow(t0))),
        }
        let (centre, left, right) = (plane.point(cross.centre), plane.point(cl), plane.point(cr));
        // About an axis the reach ends before the curve comes near the axis; where the band itself does, it does not
        // fold.
        let rotation = matches!(cross.symmetry, Symmetry::Rotation(_));
        let off_axis = |p: Vec3| classify(plane.coordinates(p).x, ON_AXIS) == Comparison::Greater;
        let no_section = Ok(Err(BlendSurfaceError::NoSection(SectionStop::limit(t0))));
        let (shape, curve, toward, places) = match cross.curve {
            ProfileCurve::Conic { rho } => {
                let Some(arc) = ConicArc::of_ball(centre, left, right, rho) else {
                    return no_section;
                };
                let arc = if rotation {
                    arc.within(off_axis).ok_or(NotFolded::ProfileReachesAxis)?
                } else {
                    arc
                };
                let shape = CrossShape::Conic {
                    arc,
                    fit: None,
                    radius: cross.radius,
                    range: arc.place_range(),
                };
                (shape, arc.curve(), arc.apex, (-width / 2.0, width / 2.0))
            }
            ProfileCurve::Curvature { shape, g3, jets } => {
                let Ok(arc) = CurvatureArc::layout(centre, [left, right], jets, shape, g3) else {
                    return no_section;
                };
                let arc = if rotation {
                    arc.within(off_axis).ok_or(NotFolded::ProfileReachesAxis)?
                } else {
                    arc
                };
                let shape = CrossShape::Curvature {
                    arc: Box::new(arc),
                    fit: None,
                    radius: cross.radius,
                    range: arc.place_range(),
                };
                (shape, arc.curve(), arc.shoulder(), arc.contact_places())
            }
        };
        let Some(shoulder) = (toward - centre).normalized() else {
            return no_section;
        };
        let surface = match cross.symmetry {
            Symmetry::Translation(d) => Surface::Extrusion(Arc::new(ExtrusionSurface::new(
                curve.transformed(&Transform::from_translation(-d * t0)),
                d,
            ))),
            Symmetry::Rotation(frame) => Surface::Sweep(Arc::new(SweepSurface::new(
                curve,
                cross.edge.clone(),
                frame.z(),
                t0,
                Twist::Rate(0.0),
            ))),
        };
        let blended = Blended {
            surface,
            normal_reversed: false,
            symmetry: Some(cross.symmetry),
            t_ref: t0,
            contact_ref: [
                contact_point(supports[0], left, e_point, places.0),
                contact_point(supports[1], right, e_point, places.1),
            ],
            supports: [supports[0].clone(), supports[1].clone()],
            centre,
            shoulder,
            shape,
            map: PlaceMap::Transposed,
            beta: 0.0,
            standing: None,
        };
        Ok(Ok(blended.facing_decided(t0, t1)))
    }

    /// Whether the surface keeps its shape under the motion of `symmetry`. A plane and a cylinder keep it under a
    /// translation along a line on them (a line in a plane, a generator of a cylinder); a plane, a cylinder, a cone and
    /// a sphere under a rotation about the axis of a circle on them (a circle on a plane lies perpendicular to its
    /// normal, on the others it is a circle of latitude); a torus if the centre of the circle lies nearer to the axis
    /// of the torus than min(r, |R|), so that it is a circle of latitude and not a meridian or a circle of Villarceau.
    /// Not covered: an extrusion along a generator, which keeps its shape too but counts as not keeping it, since the
    /// cross section on it needs the Newton of the procedural blend surface.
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
                | Surface::Subd(_)
                | Surface::Extrusion(_)
                | Surface::Blend(_)
                | Surface::Sweep(_)
                | Surface::Loft(_)
                | Surface::GuidedLoft(_)
                | Surface::Offset(_),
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
    /// Distance travelled by the centre of the section over the part of its path in `span`.
    /// A translation has unit speed. A rotation carries the centre on its own circle.
    ///
    /// # Parameters
    /// - `span` selects the interval of the blend parameter.
    ///
    /// # Returns
    /// The nonnegative length of the corresponding centre path in world coordinates.
    ///
    /// # Preconditions
    /// The span is finite and lies in the domain of the blend.
    ///
    /// # Errors
    /// [`SolveError::NotConverged`] when the quadrature on a fitted path fails.
    ///
    /// # Cost
    /// O(1) on a folded blend, otherwise a quadrature over the spans of the fit.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::Blended;
    /// # use pm_numerics::Range;
    /// # fn measure(blend: &Blended, a: f64, b: f64) {
    /// let length = blend.centre_length(Range::spanning(a, b)).expect("a regular path");
    /// assert!(length >= 0.0);
    /// # }
    /// ```
    pub fn centre_length(&self, span: Range) -> Result<f64, SolveError> {
        if let Some(surface) = self.procedural() {
            return surface.centre_length(span.lo(), span.hi());
        }
        if let Some((_, strip)) = self.fitted() {
            let region = Box2::new(Vec2::new(span.lo(), -1.0), Vec2::new(span.hi(), 1.0));
            let (spans, _) = strip.net.spans(region);
            return crate::eval::length_over_spans(&spans, |u| {
                strip.centres.derivatives_at(strip.net.u_knots().reduce(u), 1)[1].length()
            });
        }
        let speed = match self.folded() {
            Symmetry::Translation(_) => 1.0,
            Symmetry::Rotation(frame) => frame.local(self.centre).radial_distance() * self.turn_rate(),
        };
        Ok((span.hi() - span.lo()) * speed)
    }

    /// The length of the blended edge `edge` over [t0, t1] as the blend reads it: for a blend surface along its course,
    /// continued beyond the data of the curve of the edge ([`BlendSurface::edge_length`]); for a folded one, whose
    /// edge goes on as it is, along the curve; for a ball that stands still off a common axis, whose u turns its cross
    /// section about the axis of its sphere ([`Blended::standing`]), along the curve between the points of the edge in
    /// the half planes at t0 and t1.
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
        if let Some(frame) = self.off_axis_frame() {
            let rate = self.turn_rate();
            let a = edge_in_half_plane(edge, &frame, rate * t0, t0);
            let b = edge_in_half_plane(edge, &frame, rate * t1, a + (t1 - t0));
            return edge.length(a, b);
        }
        match &self.surface {
            Surface::Blend(b) => b.edge_length(t0, t1),
            _ => edge.length(t0, t1),
        }
    }

    /// The frame of the axis of a ball that stands still off a common axis, about which its cross sections turn with u
    /// from x towards y, the one at u in the half plane at the angle [`Blended::turn_rate`] · u; empty for every other
    /// blend, whose edge passes through each of its cross sections.
    ///
    /// # Cost
    /// O(1).
    fn off_axis_frame(&self) -> Option<Frame> {
        match (self.standing.as_ref()?.turn_rate, self.symmetry?) {
            (Some(_), Symmetry::Rotation(frame)) => Some(frame),
            (None, _) | (Some(_), Symmetry::Translation(_)) => None,
        }
    }

    /// The angle by which the cross section of a folded blend turns about its axis per unit of u, or the distance by
    /// which it moves along a translation: 1, u the parameter of the edge the symmetry carries; on a ball that stands
    /// still off a common axis a whole turn over the period of its closed edge, whose parameter u is
    /// ([`Blended::standing`]).
    ///
    /// # Cost
    /// O(1).
    fn turn_rate(&self) -> f64 {
        self.standing
            .as_ref()
            .and_then(|standing| standing.turn_rate)
            .unwrap_or(1.0)
    }

    /// The motion of a folded blend from its reference to u: its symmetry by [`Blended::turn_rate`] · (u − t_ref).
    ///
    /// # Preconditions
    /// The blend is folded.
    ///
    /// # Cost
    /// O(1).
    fn motion_to(&self, u: f64) -> Transform {
        self.folded().motion(self.turn_rate() * (u - self.t_ref))
    }

    /// Whether the symmetry of a folded blend carries its cross section at the reference onto every other, so that what
    /// holds of one holds of all where the motion keeps it: every folded blend but a ball that stands still off a
    /// common axis, whose cross sections cross the circles it touches at places of their own and whose axis is no
    /// symmetry of its supports. False for a blend surface, which has no symmetry.
    ///
    /// # Cost
    /// O(1).
    pub fn carried_by_symmetry(&self) -> bool {
        self.symmetry.is_some() && self.off_axis_frame().is_none()
    }

    /// The period along u of a blend that closes on itself along its edge: about an axis the u of a whole turn, 2π
    /// where u is the angle of a circle and the period of the edge of a ball that stands still off a common axis
    /// ([`Blended::standing`]); on a blend surface the period of the surface along u. Empty along a translation and
    /// where the surface does not close.
    ///
    /// Whether a piece over a range of the edge closes on itself, a ring.
    ///
    /// # Cost
    /// O(1).
    pub fn u_period(&self) -> Option<f64> {
        match self.symmetry {
            Some(Symmetry::Translation(_)) => None,
            Some(Symmetry::Rotation(_)) => Some(TAU / self.turn_rate()),
            None => self.surface.periods().0,
        }
    }

    /// The point of the blended edge `edge` at u as the blend reads it: for a blend surface on its course, continued
    /// beyond the data of the curve of the edge ([`BlendSurface::edge_derivatives`]), placed as the surface is; for a
    /// folded one, whose edge goes on as it is, on the curve; for a ball that stands still off a common axis, whose u
    /// turns its cross section about the axis of its sphere, the point of the curve in the half plane of the cross
    /// section at u.
    ///
    /// Where a parameter comes from the blend (e.g. its cross section through a point, which may lie on the
    /// continuation of the edge), the edge is read where the blend reads it; the curve of the edge ends with its data.
    ///
    /// # Preconditions
    /// `edge` is the edge the blend was built along; u lies in its domain as the blend reads it.
    ///
    /// # Cost
    /// One evaluation of the curve or of the piece of the continuation that holds u.
    pub fn edge_point(&self, edge: &Curve, u: f64) -> Vec3 {
        if let Some(frame) = self.off_axis_frame() {
            return edge.eval(edge_in_half_plane(edge, &frame, self.turn_rate() * u, u));
        }
        match &self.surface {
            Surface::Blend(b) => b.placement().apply_point(b.edge_derivatives(u, 0).at(0)),
            _ => edge.eval(u),
        }
    }

    /// The first derivative of the blended edge `edge` at u as the blend reads it, as for [`Blended::edge_point`]: for
    /// a blend surface on its course, continued beyond the data of the curve of the edge, turned as the surface is; for
    /// a folded one, whose edge goes on as it is, of the curve; for a ball that stands still off a common axis, by u,
    /// which turns its cross section about the axis of its sphere, at the point of the curve in the half plane at u.
    ///
    /// # Preconditions
    /// `edge` is the edge the blend was built along; u lies in its domain as the blend reads it.
    ///
    /// # Cost
    /// One evaluation of the curve or of the piece of the continuation that holds u.
    pub fn edge_derivative(&self, edge: &Curve, u: f64) -> Vec3 {
        if let Some(frame) = self.off_axis_frame() {
            // By u, which turns the half plane at the rate of the blend: the derivative by the parameter of the edge
            // times that rate over the one at which the angle of the edge point grows along the edge.
            let rate = self.turn_rate();
            let t = edge_in_half_plane(edge, &frame, rate * u, u);
            let (q, d) = (edge.eval(t) - frame.origin(), edge.derivative(t));
            let across = q.perpendicular_to(frame.z());
            return d * (rate * across.dot(across) / q.cross(d).dot(frame.z()));
        }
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
        // The middle of a chord whose band crosses its axis may lie beyond it, where its cone ends.
        let at = match (&self.shape, self.apex()) {
            (CrossShape::Chord { .. }, Some(apex)) => self.contact_ref[apex.side.other().index()].v,
            _ => 0.0,
        };
        let s = self.on_surface(t0, at);
        self.normal_reversed = compare_exact(
            self.surface.normal(s.x, s.y).dot(self.shoulder),
            0.0,
            "the normal of the surface at the shoulder point is parallel to the shoulder direction: the product is ±1, \
             far from zero",
        ) == Ordering::Less;
        Trace::step(Module::Geometry, "fold.facing", || {
            let point = match &self.shape {
                CrossShape::Arc { radius } => self.centre + self.shoulder * *radius,
                CrossShape::Conic { arc, .. } => arc.point(0.5),
                CrossShape::Curvature { arc, .. } => arc.shoulder(),
                CrossShape::Chord { middle, .. } => *middle,
            };
            let normal = self.surface.normal(s.x, s.y);
            let outward = if self.edge_chord().is_some() {
                "towards the edge"
            } else {
                "away from the centre"
            };
            (
                format!(
                    "normal {normal:?}, {outward} {:?}: reversed {}",
                    self.shoulder, self.normal_reversed
                ),
                vec![
                    Tagged::value("shoulder", TracedPolyline::new(vec![self.centre, point])),
                    Tagged::value("normal", TracedPolyline::new(vec![point, point + normal * self.size()])),
                ],
            )
        });
        self
    }

    /// What a step draws of the folded blend over [t0, t1]: the path of the centre, the contact curves and the cross
    /// section at stations along it. Only the folding draws it ([`Blended::facing_decided`]), so in closed form.
    fn drawn_band(&self, t0: f64, t1: f64) -> Vec<Arc<dyn TraceValue>> {
        let (v0, v1) = self.contact_places();
        let along = || part_bounds(t0, t1, DRAWN_CHORDS);
        let mut values = vec![Tagged::value(
            "centre.path",
            TracedPolyline::new(along().map(|u| self.folded_centre_at(u)).collect()),
        )];
        for side in [SupportSide::Left, SupportSide::Right] {
            let contact = along().map(|u| self.folded_contact_at(side, u)).collect();
            values.push(Tagged::value("contact", TracedPolyline::new(contact)));
        }
        for u in part_bounds(t0, t1, DRAWN_STATIONS) {
            values.push(drawn_curve("ball", &self.cross_curve(u), v0, v1));
        }
        values
    }

    /// The fitted ball course, its curvature strip and the profile
    /// at the lower end of the selection, when present.
    /// The strip uses the solver frames in the definition. Its net
    /// shares storage with the Surface of the blend.
    ///
    /// # Cost
    /// O(1), without copying any geometry.
    ///
    /// # Examples
    /// ```
    /// # fn inspect(b: &pm_geometry::Blended) {
    /// if let Some((d, strip, _)) = b.curvature() {
    ///     assert!(strip.check_station(d.t0()).is_ok());
    ///     assert!(strip.check_station(d.t1()).is_ok());
    /// }
    /// # }
    /// ```
    pub fn curvature(&self) -> Option<(&BlendDefinition, &CurvatureStrip, &CurvatureArc)> {
        if let CrossShape::Curvature { arc, .. } = &self.shape {
            let (definition, strip) = self.fitted()?;
            return Some((definition, strip, arc));
        }
        None
    }

    /// The solver definition and the strip of a band that is one, whatever its section: a curvature-continuous band
    /// ([`Self::curvature`]) or a conic that closes where its supports touch. None for every other blend.
    ///
    /// # Cost
    /// O(1), without copying any geometry.
    ///
    /// # Examples
    /// ```
    /// # fn inspect(b: &pm_geometry::Blended) {
    /// // Every curvature band that does not fold is a strip.
    /// assert!(b.curvature().is_none() || b.fitted().is_some());
    /// # }
    /// ```
    pub fn fitted(&self) -> Option<(&BlendDefinition, &CurvatureStrip)> {
        match &self.shape {
            CrossShape::Curvature { fit, .. } | CrossShape::Conic { fit, .. } => {
                fit.as_deref().map(|(definition, strip)| (definition, strip))
            }
            CrossShape::Arc { .. } | CrossShape::Chord { .. } => None,
        }
    }

    /// Assemble a curvature band from the fitted net and its spring solve.
    /// Both reference contacts use the support frames supplied by the caller.
    ///
    /// # Parameters
    /// - `definition` supplies the rolling ball, Edge and solver frames.
    /// - `strip` is the accepted fit over the selected interval.
    /// - `arc` is the reference profile at the first prescribed section
    ///   ([`CurvatureStrip::prescribed`]).
    ///
    /// # Preconditions
    /// The strip covers the entire selection. The moving section,
    /// centre and spring images have been checked over the selection,
    /// the inverse over the whole net. The rows beyond the selection
    /// may owe their proof ([`CurvatureStrip::proven`]). The net
    /// is limited to the verified reach. Its two regular supports
    /// and the Edge use the coordinates of the definition.
    ///
    /// # Errors
    /// [`SolveError::Singular`] when the radial direction at the left
    /// spring does not resolve the orientation of the band.
    ///
    /// # Cost
    /// Two net evaluations and one normal. One allocation for the
    /// shared data and one for the reference section.
    ///
    /// # Examples
    /// ```
    /// # use pm_geometry::{Blended, BlendDefinition, CurvatureArc, CurvatureStrip};
    /// # fn band(d: BlendDefinition, strip: CurvatureStrip, arc: CurvatureArc) {
    /// let b = Blended::with_curvature(d, strip, arc).unwrap();
    /// assert_eq!(b.contact_places(), (-1.0, 1.0));
    /// assert!(b.symmetry.is_none());
    /// # }
    /// ```
    pub fn with_curvature(
        definition: BlendDefinition,
        strip: CurvatureStrip,
        arc: CurvatureArc,
    ) -> Result<Self, SolveError> {
        let shoulder = arc.shoulder();
        Self::on_strip(definition, strip, shoulder, |fit, radius, range| {
            CrossShape::Curvature {
                arc: Box::new(arc),
                fit: Some(fit),
                radius,
                range,
            }
        })
    }

    /// The band of a conic section on the strip `strip`, which closes in a pole where its supports touch
    /// ([`CurvatureStrip::of_conic`], [`CurvatureStrip::closed_at`]).
    ///
    /// # Parameters
    /// - `definition` supplies the rolling ball, Edge and solver frames.
    /// - `strip` covers the selected interval.
    /// - `arc` is the reference conic at the lower end of [`CurvatureStrip::prescribed`].
    ///
    /// # Preconditions
    /// The strip belongs to the definition and spans [t0, t1].
    ///
    /// # Errors
    /// [`SolveError::Singular`] where the centre of the ball, the contact and the normal at the start give no side.
    ///
    /// # Cost
    /// As for [`Self::with_curvature`].
    pub fn with_conic(definition: BlendDefinition, strip: CurvatureStrip, arc: ConicArc) -> Result<Self, SolveError> {
        let shoulder = arc.point(0.5);
        Self::on_strip(definition, strip, shoulder, |fit, radius, range| CrossShape::Conic {
            arc,
            fit: Some(fit),
            radius,
            range,
        })
    }

    /// The band on `strip` with the shoulder point `shoulder` of its reference section, whose shape `shape` makes from
    /// the shared fit, the radius of the ball and the range of v.
    fn on_strip(
        definition: BlendDefinition,
        strip: CurvatureStrip,
        shoulder: Vec3,
        shape: impl FnOnce(Arc<(BlendDefinition, CurvatureStrip)>, f64, (f64, f64)) -> CrossShape,
    ) -> Result<Self, SolveError> {
        let t_ref = strip.prescribed().lo();
        let selected = Range::new(definition.t0(), definition.t1());
        let (a, b) = strip.net.u_knots().range();
        assert!(
            pm_numerics::equal_exact(
                &Range::new(a, b).meet_exact(selected),
                &Some(selected),
                "the selection must be contained in the fit"
            ),
            "the curvature strip spans the selected interval"
        );
        let surface = Surface::Nurbs(strip.net.clone());
        let domain = surface.domain(strip.net.knot_range()).range;
        let range = (domain.min.y, domain.max.y);
        let supports = [0, 1].map(|i| definition.given_support(i).surface().clone());
        let centre = strip.centre(t_ref);
        let contact_ref = [0, 1].map(|i| {
            let v = [-1.0, 1.0][i];
            let uv = definition.given_place(i, strip.springs[i].eval(t_ref));
            ContactPoint {
                position: surface.eval(t_ref, v),
                uv,
                v,
            }
        });
        let ray = contact_ref[0].position - centre;
        let radius = ray.length();
        let outward = ray.normalized().ok_or(SolveError::Singular)?;
        let normal_reversed = match surface
            .normal(t_ref, -1.0)
            .side_within(outward, radius, LINEAR_RESOLUTION)
        {
            Comparison::Less => true,
            Comparison::Greater => false,
            Comparison::Within => return Err(SolveError::Singular),
        };
        let shoulder = (shoulder - centre).normalized().ok_or(SolveError::Singular)?;
        Ok(Self {
            surface,
            normal_reversed,
            symmetry: None,
            t_ref,
            contact_ref,
            supports,
            centre,
            shoulder,
            shape: shape(Arc::new((definition, strip)), radius, range),
            map: PlaceMap::Same,
            beta: 0.0,
            standing: None,
        })
    }

    /// The procedural Surface of a circle, chord or conic. A fitted
    /// curvature band exposes its own data through [`Self::curvature`].
    ///
    /// # Cost
    /// O(1).
    pub fn procedural(&self) -> Option<&BlendSurface> {
        match &self.surface {
            Surface::Blend(b) => Some(b),
            _ => None,
        }
    }

    /// The blend that does not fold on `surface`, with `c` as its reference: not reversed, without symmetry, its
    /// reference the cross section at the start of the edge, its contact points on the supports as their callers gave
    /// them ([`BlendDefinition::given_place`](crate::BlendDefinition::given_place)).
    ///
    /// # Preconditions
    /// `c` is the exact cross section of `surface` at the start t0 of its range, in the parameters of its solver (the
    /// build of the surface solves it; `Blended::new` of the build is the general way). `surface` is as the build made
    /// it: its placement is the identity.
    ///
    /// # Cost
    /// O(1), and a copy of both support surfaces.
    pub fn with_reference(surface: BlendSurface, mut c: CrossSection) -> Blended {
        assert!(
            equal_exact(
                surface.placement(),
                &Transform::IDENTITY,
                "a placement as built: the identity exactly where none moved the blend",
            ),
            "a blend keeps its reference in the space of its definition, which is the world until something moves its \
             surface"
        );
        for (side, contact) in c.contacts.iter_mut().enumerate() {
            contact.uv = surface.definition().given_place(side, contact.uv);
        }
        let (t0, _) = surface.range();
        let supports = [SupportSide::Left, SupportSide::Right].map(|side| {
            let s = surface.support(side).surface();
            s.clone()
        });
        let radius = (c.contacts[0].position - c.ball).length();
        let (shape, shoulder) = match surface.profile() {
            SectionProfile::Chord => {
                let offsets = [SupportSide::Left, SupportSide::Right]
                    .map(|side| (c.contacts[side.index()].position - c.ball).length());
                let shape = CrossShape::Chord {
                    origin: surface
                        .section()
                        .edge_chord()
                        .map_or(ChordOrigin::Offsets, ChordOrigin::Edge),
                    offsets,
                    middle: c.centre,
                    along: c.x,
                    range: (-CHORD_PLACE_REACH, CHORD_PLACE_REACH),
                };
                (shape, c.y)
            }
            SectionProfile::Circle => (
                CrossShape::Arc { radius },
                c.x.normalized().expect("the circle of a cross section has a radius"),
            ),
            SectionProfile::Conic { weight, .. } => {
                let range = surface
                    .profile()
                    .place_range()
                    .expect("the profile of a conic has a range");
                let arc = ConicArc::of_ball_weighted(c.ball, c.centre - c.x, c.centre + c.x, weight)
                    .expect("the build solved the cross section of a conic where its apex is decided");
                let shape = CrossShape::Conic {
                    arc,
                    fit: None,
                    radius,
                    range,
                };
                (
                    shape,
                    c.y.normalized()
                        .expect("the apex of a conic lies off the middle of its contact points"),
                )
            }
        };
        Blended {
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
            standing: None,
        }
    }

    /// This blend on `surface`, an extension of its blend surface (`BlendSurface::extended`): everything else stays,
    /// the reference and the contact points there lie on the core of the fit, which the extension keeps.
    ///
    /// # Preconditions
    /// The blend does not fold, and `surface` is its blend surface extended (the same surface, checked).
    ///
    /// # Cost
    /// A comparison of the definitions and a clone of the blend.
    pub fn with_extension(&self, surface: BlendSurface) -> Blended {
        assert!(
            matches!(&self.surface, Surface::Blend(b) if **b == surface),
            "a blend takes the extension of its own blend surface"
        );
        Blended {
            surface: Surface::Blend(Arc::new(surface)),
            ..self.clone()
        }
    }

    /// The blend of a ball that stands still off a common axis on the closed `edge`: the sphere of `ball`, turned about
    /// the axis through its centre and its touch in a point (both circles: the axis of the left one). u is the
    /// parameter of the edge, its period read as a whole turn about that axis: the cross section at u lies in the half
    /// plane at the angle u · 2π / period, oriented along the edge and counted so that the half plane at `t0` holds the
    /// point of the edge at `t0`, whatever the edge is (a conic, an intersection curve). The cross section at u is the
    /// meridian in that half plane, from the touch on the left to the one on the right through the shoulder point, the
    /// direction of the edge point at the reference; a touch in a point is its pole, a circle is crossed where the
    /// meridian meets it ([`Blended::contact_places_at`]). With a common axis the same sphere comes from the folding
    /// ([`Surface::folded_blend`]), whose u is the angle of the circle of the edge.
    ///
    /// # Parameters
    /// - `ball`: the ball with its touches, off a common axis: its supports do not keep their shape under the turns.
    /// - `supports`: the surfaces of the supports left and right.
    /// - `place`: the parameters on the support of a side of a point of it, for the contact points at `t0`.
    /// - `edge`: the closed edge; `(t0, t1)`: its reference and the end of what the steps draw.
    ///
    /// # Returns
    /// The blend, or empty where no such sphere carries the ball: both touches are points (nothing bounds the ball),
    /// a half plane about the axis meets a circle other than once, the edge is not closed or does not turn about the
    /// axis, a place on a support is not found, or the contact points do not lie left and right of the shoulder point
    /// (v_left < 0 < v_right). Beyond `t0` the edge is taken to wind once about the axis over its period, the angle of
    /// its point growing along it, as a rim around the circle in which the ball touches a support does; the edge is
    /// read in the half planes by that.
    ///
    /// # Cost
    /// O(1) and two calls of `place`.
    pub fn standing(
        ball: &StandingBall,
        supports: [&Surface; 2],
        place: impl Fn(usize, Vec3) -> Option<Vec2>,
        edge: &Curve,
        (t0, t1): (f64, f64),
    ) -> Option<Blended> {
        let (centre, radius) = (ball.centre, ball.radius);
        let axis = match ball.touches {
            [Touch::Point(p), _] | [_, Touch::Point(p)] => (p - centre).normalized()?,
            [Touch::Circle(left), Touch::Circle(_)] => left.frame().z(),
        };
        let all_crossed = ball.touches.iter().all(|touch| match touch {
            Touch::Circle(circle) => crossed_once(circle, centre, axis, radius),
            Touch::Point(_) => true,
        });
        if matches!(ball.touches, [Touch::Point(_), Touch::Point(_)]) || !all_crossed {
            return None;
        }
        let turn_rate = TAU / edge.period()?;
        let e_point = edge.eval(t0);
        let radial = (e_point - centre).perpendicular_to(axis).normalized()?;
        // The edge turns about the axis where its tangent points about it, over the distance of the edge point from
        // the axis as the lever.
        let tangent = edge.derivative(t0).normalized()?;
        let lever = (e_point - centre).perpendicular_to(axis).length();
        let z = match tangent.side_within(axis.cross(radial), lever, LINEAR_RESOLUTION) {
            Comparison::Greater => axis,
            Comparison::Less => -axis,
            Comparison::Within => return None,
        };
        let ahead = z.cross(radial);
        let angle = turn_rate * t0;
        let x = radial * cos(angle) - ahead * sin(angle);
        let frame = Frame::from_axes(centre, x, z.cross(x), z);
        let shoulder = (e_point - centre).normalized()?;
        let across = shoulder.cross(ahead);
        let on_section = |c: Vec3| {
            let d = c - centre;
            atan2(d.dot(across), d.dot(shoulder))
        };
        let mut contact_ref = [ContactPoint {
            position: centre,
            uv: Vec2::ZERO,
            v: 0.0,
        }; 2];
        for (side, touch) in ball.touches.iter().enumerate() {
            let position = match touch {
                Touch::Point(p) => *p,
                Touch::Circle(circle) => meridian_crossing(circle, centre, z, radial, radius),
            };
            contact_ref[side] = ContactPoint {
                position,
                uv: place(side, position)?,
                v: on_section(position),
            };
        }
        // A place is an angle on the sphere: its resolution is the linear one over the radius.
        let side_of = |v: f64| classify(v, LINEAR_RESOLUTION / radius);
        match (side_of(contact_ref[0].v), side_of(contact_ref[1].v)) {
            (Comparison::Less, Comparison::Greater) => {}
            // On the far side of the shoulder point, or at it: no strip between the contact points.
            (Comparison::Within | Comparison::Greater, _) | (_, Comparison::Less | Comparison::Within) => return None,
        }
        let beta = atan2(shoulder.dot(z), shoulder.dot(radial));
        let blended = Blended {
            surface: Surface::Sphere(Sphere::new(
                Frame::new(centre, z, x).expect("x is perpendicular to the axis"),
                radius,
            )),
            normal_reversed: false,
            symmetry: Some(Symmetry::Rotation(frame)),
            t_ref: t0,
            contact_ref,
            supports: supports.map(Surface::clone),
            centre,
            shoulder,
            shape: CrossShape::Arc { radius },
            map: PlaceMap::Scaled {
                along: turn_rate,
                across: 1.0,
                shift: beta,
            },
            beta,
            standing: Some(Box::new(Standing {
                touches: ball.touches,
                turn_rate: Some(turn_rate),
            })),
        };
        Some(blended.facing_decided(t0, t1))
    }

    /// The centre of the cross section at the reference; of a chamfer measured from its edge the point of the edge
    /// ([`Blended::edge_chord`]).
    ///
    /// # Cost
    /// O(1).
    pub fn reference_centre(&self) -> Vec3 {
        self.centre
    }

    /// The lengths, or the length and the angle, by which the contact points are measured from the point of the edge at
    /// each place ([`BlendSection::EdgeChord`]), their sides those of the supports; empty for every other section. The
    /// point of the edge is then what every question about the centre of a cross section gives. It lies on the side of
    /// the chord on which a blend takes material away or adds it, where the centre of a ball, or of the offsets of a
    /// chamfer, lies on the other side of the section.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{
    ///     BlendSection, BlendStart, BlendSupport, Curve, EdgeChord, Frame, Law, Line, NormalSide, Plane, Surface,
    /// };
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// let plane = |normal| Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, normal, Vec3::X).expect("a frame")));
    /// let (front, top) = (plane(-Vec3::Y), plane(Vec3::Z));
    /// let chamfer = |section: BlendSection| {
    ///     Surface::folded_blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
    ///         (0.0, 5.0),
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///         None,
    ///     )
    ///     .expect("a line between two planes folds")
    ///     .expect("both chords fit between two perpendicular planes")
    /// };
    /// let chord = EdgeChord::Lengths([1.0, 2.0]);
    /// let lengths = chamfer(BlendSection::EdgeChord(chord));
    /// assert_eq!(lengths.edge_chord(), Some(chord));
    /// assert_eq!(lengths.reference_centre(), Vec3::ZERO);
    /// assert_eq!(chamfer(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0))).edge_chord(), None);
    /// ```
    pub fn edge_chord(&self) -> Option<EdgeChord> {
        match self.shape {
            CrossShape::Chord {
                origin: ChordOrigin::Edge(chord),
                ..
            } => Some(chord),
            CrossShape::Chord { .. }
            | CrossShape::Arc { .. }
            | CrossShape::Conic { .. }
            | CrossShape::Curvature { .. } => None,
        }
    }

    /// The surface of the support `side`, as the caller of the blend gave it: that in whose parameters
    /// [`Blended::folded_start_places`] and the contact curves give their places.
    ///
    /// # Cost
    /// O(1).
    pub fn support_surface(&self, side: SupportSide) -> &Surface {
        &self.supports[side.index()]
    }

    /// The first u from u0 in either direction at which the band of a folded blend folds over itself, in closed form:
    /// u0 where it folds along its whole length, empty where it never does. The closed form of `band_folds` of the
    /// build, which is the general way and answers a blend surface too (see there).
    ///
    /// # Preconditions
    /// The blend is folded.
    ///
    /// # Cost
    /// O(1).
    pub fn folded_band_folds(&self, u0: f64) -> Option<f64> {
        assert!(self.symmetry.is_some(), "the closed form of a folded blend");
        let (major, minor) = match (&self.surface, self.symmetry) {
            (_, Some(Symmetry::Translation(_)) | None) => return None,
            // A chord crosses the axis in one point or stays off it.
            _ if matches!(self.shape, CrossShape::Chord { .. }) => return self.apex().map(|_| u0),
            // A conic and a curvature-continuous curve fold only where they stay off the axis.
            _ if !matches!(self.shape, CrossShape::Arc { .. }) => return None,
            (Surface::Torus(t), Some(Symmetry::Rotation(_))) => (t.major(), t.minor()),
            (Surface::Sphere(s), Some(Symmetry::Rotation(_))) => (0.0, s.radius()),
            (other, Some(Symmetry::Rotation(_))) => {
                unreachable!("a blend folded about an axis is a torus or a sphere, got {other:?}")
            }
        };
        // Off a common axis the cross sections cross the circles of the ball at places of their own, but each such
        // circle goes once around the axis of the sphere ([`Blended::standing`]): no cross section between them reaches
        // the axis but at a touch in a point, its pole, so that the one at the reference tells for every u.
        let (v_left, v_right) = self.contact_places();
        let reach = Wave::new(major, minor, 0.0).range(v_left + self.beta, v_right + self.beta);
        // On the axis the band touches it in a pole, no fold.
        match classify(reach.lo(), ON_AXIS) {
            Comparison::Less => Some(u0),
            Comparison::Within | Comparison::Greater => None,
        }
    }

    /// The centre of the cross section of a folded blend at u, the reference moved by the symmetry: the closed form of
    /// `centre_at` of the build, which is the general way.
    ///
    /// # Preconditions
    /// The blend is folded.
    ///
    /// # Cost
    /// O(1).
    pub fn folded_centre_at(&self, u: f64) -> Vec3 {
        assert!(self.symmetry.is_some(), "the closed form of a folded blend");
        self.motion_to(u).apply_point(self.centre)
    }

    /// The parameters of both contact points of a folded blend at u on the surfaces of its supports; empty where a
    /// support holds no such parameters: the closed form of `start_places` of the build,
    /// which is the general way.
    ///
    /// # Preconditions
    /// The blend is folded.
    ///
    /// # Cost
    /// An inversion of each support at the moved contact point.
    pub fn folded_start_places(&self, u: f64) -> Option<[Vec2; 2]> {
        assert!(self.symmetry.is_some(), "the closed form of a folded blend");
        let at = |side: SupportSide| {
            let reference = &self.contact_ref[side.index()];
            self.supports[side.index()].uv_of(self.folded_contact_at(side, u), reference.uv)
        };
        Some([at(SupportSide::Left)?, at(SupportSide::Right)?])
    }

    /// The contact point of a folded blend with the support `side` at u, that of the reference moved by the symmetry;
    /// on a ball that stands still off a common axis, where the half plane about its axis at u crosses the circle it
    /// touches the support in: the closed form of `contact_at` of the build, which is the general way.
    ///
    /// # Preconditions
    /// The blend is folded.
    ///
    /// # Cost
    /// O(1).
    pub fn folded_contact_at(&self, side: SupportSide, u: f64) -> Vec3 {
        assert!(self.symmetry.is_some(), "the closed form of a folded blend");
        if let (Some(Touch::Circle(circle)), Symmetry::Rotation(frame), Some(radius)) =
            (self.off_axis_touch(side), self.folded(), self.radius())
        {
            return meridian_crossing(
                &circle,
                self.centre,
                frame.z(),
                frame.radial(self.turn_rate() * u),
                radius,
            );
        }
        self.motion_to(u).apply_point(self.contact_ref[side.index()].position)
    }

    /// The touch of the side `side` of a ball that stands still off a common axis, whose supports do not keep their
    /// shape under the turns about the axis of its sphere; empty for every other blend, which the symmetry carries.
    ///
    /// # Cost
    /// O(1).
    fn off_axis_touch(&self, side: SupportSide) -> Option<Touch> {
        let standing = self.standing.as_ref()?;
        standing.turn_rate.map(|_| standing.touches[side.index()])
    }

    /// The contact curve of a folded blend with the support `side`, in closed form and defined along the whole edge, a
    /// fit on a sphere about another axis over the turn from u0, or on a ball that stands still off a common axis the
    /// fit along the circle it touches the support in: the closed form of `contact` of the build, which is the general
    /// way (see there for the curves).
    ///
    /// # Preconditions
    /// The blend is folded, and the side has no pole ([`Blended::touch`] in a point).
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] where the fit on a sphere about another axis does not converge, or the contact
    /// circle runs through a pole of that sphere, where no curve of its parameter plane follows it
    /// ([`Sphere::winding_of`]); on a ball off a common axis where a fit or a foot on the support fails.
    ///
    /// # Cost
    /// O(1), or the fit on a sphere about another axis, or the fits along the circle of a ball off a common axis.
    pub fn folded_contact(&self, side: SupportSide, u0: f64) -> Result<ContactCurve, BlendSurfaceError> {
        assert!(
            self.symmetry.is_some() && !matches!(self.touch(side), Some(Touch::Point(_))),
            "the closed form of a folded blend, of a side without a pole"
        );
        if let Some(Touch::Circle(_)) = self.off_axis_touch(side) {
            return self.standing_contact(side, u0);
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
                let winding = sphere.winding_of(circle).ok_or_else(|| {
                    let rejected = crate::SectionRejection::Contact(circle.eval(u0));
                    BlendSurfaceError::NoSection(SectionStop::unresolved(u0, rejected))
                })?;
                let near = |t: f64| Vec2::new(point.uv.x + winding * (t - self.t_ref) / TAU, point.uv.y);
                let exact = |t: f64| support.uv_of(circle.eval(t), near(t)).ok_or(SolveError::NotConverged);
                let (pcurve, error) = support
                    .fit_pcurve(vec![u0, u0 + TAU], Some(Vec2::new(winding, 0.0)), exact)
                    .map_err(|error| BlendSurfaceError::contact_fit((u0, u0 + TAU), error))?;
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

    /// The contact curve with the support `side` of a ball that stands still off a common axis, along the circle it
    /// touches that support in, over the turn from u0, a period of the edge: u turns the half plane about the axis of
    /// its sphere, which crosses the circle ([`Blended::folded_contact_at`]), and is not the angle of the circle about
    /// its own centre, so that both curves of it in parameters are fitted, on the sphere through the latitude of the
    /// crossing and on the support through its feet ([`Surface::fit_pcurve`]), with the winding of each over the turn;
    /// the curve in space is the one on the sphere.
    ///
    /// # Preconditions
    /// The blend is a ball that stands still off a common axis and touches the side in a circle.
    ///
    /// # Errors
    /// [`BlendSurfaceError::NoSection`] where a fit does not converge or a foot on the support is not found.
    ///
    /// # Cost
    /// Two fits over the turn, with a foot on the support per point of the fit there, and [`WINDING_STEPS`] feet for
    /// the winding.
    fn standing_contact(&self, side: SupportSide, u0: f64) -> Result<ContactCurve, BlendSurfaceError> {
        let Symmetry::Rotation(frame) = self.folded() else {
            unreachable!("a ball that stands still is a sphere turned about its axis")
        };
        let rate = self.turn_rate();
        let period = TAU / rate;
        let turn = (u0, u0 + period);
        let unfound = |at: f64| {
            let rejected = crate::SectionRejection::Contact(self.folded_contact_at(side, at));
            BlendSurfaceError::NoSection(SectionStop::unresolved(at, rejected))
        };
        // On the sphere: the angle about its axis that of the half plane at u, and its latitude that of the crossing.
        let latitude = |t: f64| {
            let p = self.folded_contact_at(side, t);
            atan2(
                (p - self.centre).dot(frame.z()),
                (p - self.centre).perpendicular_to(frame.z()).length(),
            )
        };
        let (on_blend, on_sphere) = self
            .surface
            .fit_pcurve(vec![turn.0, turn.1], Some(Vec2::new(TAU, 0.0)), |t| {
                Ok(Vec2::new(rate * t, latitude(t)))
            })
            .map_err(|error| BlendSurfaceError::contact_fit(turn, error))?;
        let support = &self.supports[side.index()];
        let region = support.held_at_ends(Box2::unbounded());
        let reference = self.contact_ref[side.index()];
        let foot = |t: f64, near: Vec2| support.foot(self.folded_contact_at(side, t), near, region, CORRECTOR_TARGET);
        // The winding of the curve on the support over the turn: its feet followed in steps around the circle, the
        // change of a periodic parameter a whole number of its periods, of every other none.
        let mut near = reference.uv;
        for t in part_bounds(self.t_ref, self.t_ref + period, WINDING_STEPS).skip(1) {
            near = foot(t, near).map_err(|_| unfound(t))?;
        }
        let (u_period, v_period) = support.periods();
        let whole = |change: f64, period: Option<f64>| period.map_or(0.0, |p| (change / p).round() * p);
        let winding = Vec2::new(
            whole(near.x - reference.uv.x, u_period),
            whole(near.y - reference.uv.y, v_period),
        );
        let along = |t: f64| reference.uv + winding * ((t - self.t_ref) / period);
        let (on_support, on_face) = support
            .fit_pcurve(vec![turn.0, turn.1], Some(winding), |t| foot(t, along(t)))
            .map_err(|error| BlendSurfaceError::contact_fit(turn, error))?;
        Ok(ContactCurve {
            curve: Curve::Surface(Arc::new(SurfaceCurve::new(self.surface.clone(), on_blend.clone()))),
            on_blend,
            on_support,
            deviation: larger_exact(
                on_sphere,
                on_face,
                "the deviations of two fits, the larger of which bounds the contact curve; a tie changes nothing",
            ),
        })
    }

    /// The symmetry of a folded blend.
    ///
    /// # Preconditions
    /// The blend is folded; the methods that call it serve the operations that resolve folded blends in closed form.
    fn folded(&self) -> Symmetry {
        self.symmetry
            .expect("only a folded blend has a symmetry, a closed form along the edge")
    }

    /// The radius of the circle of the cross section at the reference; empty for a chord and a conic, which have none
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
    ///     Surface::folded_blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         (0.0, 5.0),
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///         None,
    ///     )
    ///     .expect("a line between two planes folds")
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// let round = fold(BlendSection::circular(Law::Constant(1.0)));
    /// assert_eq!(round.radius(), Some(1.0));
    /// assert_eq!(chord.radius(), None);
    /// ```
    pub fn radius(&self) -> Option<f64> {
        match self.shape {
            CrossShape::Arc { radius } => Some(radius),
            CrossShape::Chord { .. } | CrossShape::Conic { .. } | CrossShape::Curvature { .. } => None,
        }
    }

    /// The size of the cross section at the reference, the lever of a deviation of its direction: the radius (of the
    /// ball of a conic too), or the larger offset of a chamfer.
    ///
    /// What the questions of the operation about the reach of a cross section measure with, for every kind.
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
    ///     Surface::folded_blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         (0.0, 5.0),
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///         None,
    ///     )
    ///     .expect("a line between two planes folds")
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// assert_eq!(chord.size(), 1.0);
    /// ```
    pub fn size(&self) -> f64 {
        match self.shape {
            CrossShape::Arc { radius } | CrossShape::Conic { radius, .. } | CrossShape::Curvature { radius, .. } => {
                radius
            }
            CrossShape::Chord { offsets, .. } => larger_exact(
                offsets[0],
                offsets[1],
                "stored sizes of the cross section, the larger of which is its lever; a tie changes nothing",
            ),
        }
    }

    /// The places on the cross section of the contact points left and right at the reference, v_left < 0 < v_right;
    /// the face of the blend is the strip between them.
    ///
    /// The same along the whole folded blend, except on a ball that stands still off a common axis, where the cross
    /// sections cross a circle it touches at places of their own ([`Blended::contact_places_at`]).
    pub fn contact_places(&self) -> (f64, f64) {
        (self.contact_ref[0].v, self.contact_ref[1].v)
    }

    /// The left and right places of a folded band at u. They equal the reference places except on a ball
    /// that stands still off a common axis. There the half plane of the cross section cuts each contact
    /// circle at its own place. A procedural band returns the reference places here. Its actual contacts
    /// at u come from [`ContactCurve::on_blend`] and [`Blended::place_of`].
    ///
    /// # Cost
    /// O(1); on a ball off a common axis an inversion of its sphere per touch in a circle.
    pub fn contact_places_at(&self, u: f64) -> (f64, f64) {
        let place = |side: SupportSide| match self.off_axis_touch(side) {
            Some(Touch::Circle(_)) => self.place(self.folded_contact_at(side, u), u).y,
            Some(Touch::Point(_)) | None => self.contact_ref[side.index()].v,
        };
        (place(SupportSide::Left), place(SupportSide::Right))
    }

    /// The range of the place v that surely holds the band, whatever the question about the cross section: a whole turn
    /// (−π, π) on a circle; on a chord the band and [`CHORD_RANGE_MARGIN`] of its width on each side, ended where the
    /// radius reaches the axis of a rotation, the apex of a cone or the centre of a ring, beyond which the surface does
    /// not go; on a conic the arc with its reach ([`ConicArc::place_range`]).
    ///
    /// What a caller passes for the range of v without knowing the kind of the cross section.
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
    ///     Surface::folded_blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         (0.0, 5.0),
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///         None,
    ///     )
    ///     .expect("a line between two planes folds")
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// let round = fold(BlendSection::circular(Law::Constant(1.0)));
    /// assert_eq!(round.section_range(), (-std::f64::consts::PI, std::f64::consts::PI));
    /// let (lo, hi) = chord.section_range();
    /// let (v_left, v_right) = chord.contact_places();
    /// assert!(lo < v_left && v_right < hi);
    /// ```
    pub fn section_range(&self) -> (f64, f64) {
        match self.shape {
            CrossShape::Arc { .. } => (-PI, PI),
            CrossShape::Chord { range, .. } | CrossShape::Conic { range, .. } | CrossShape::Curvature { range, .. } => {
                range
            }
        }
    }

    /// The signed distance of `x` beyond the cross section at u, away from the centre: on a circle the distance from
    /// the centre less the radius, on a chord the distance from the line of the chord along its normal away from the
    /// centre, on a conic the distance from the arc along the ray from the centre ([`ConicArc::beyond`]). Positive
    /// where `x` lies beyond the sheet, seen from the centre, negative on the side of the centre. On a blend surface
    /// the cross section of the fit at u (the line and the conic) or the radius of the exact ball; folded the cross
    /// section at the reference moved along the edge.
    ///
    /// # Preconditions
    /// The section is planar. For a fitted curvature strip
    /// [`CurvatureStrip::radial_place`] gives the distance together
    /// with the station.
    ///
    /// # Parameters
    /// - `x`: the point, anywhere in space.
    /// - `u`: the parameter of the cross section, usually [`Blended::section_through`] `x`.
    /// - `centre`: `Blended::centre_at` at u, which the caller of a sector of the cross section holds anyway.
    /// - `left`: the contact point on the left at u (`Blended::contact_at`), likewise.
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
    ///     Surface::folded_blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         (0.0, 5.0),
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///         None,
    ///     )
    ///     .expect("a line between two planes folds")
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// // The edge itself lies beyond the chord, on the corner the chamfer takes off.
    /// let (centre, left) = (chord.folded_centre_at(2.0), chord.folded_contact_at(SupportSide::Left, 2.0));
    /// assert!(chord.beyond_section(Vec3::new(2.0, 0.0, 0.0), 2.0, centre, left) > 0.0);
    /// assert!(chord.beyond_section(centre, 2.0, centre, left) < 0.0);
    /// ```
    pub fn beyond_section(&self, x: Vec3, u: f64, centre: Vec3, left: Vec3) -> f64 {
        assert!(
            self.fitted().is_none(),
            "a planar section has a distance at a given station"
        );
        match &self.shape {
            CrossShape::Arc { .. } => (x - centre).length() - (left - centre).length(),
            CrossShape::Chord { middle, .. } => match self.procedural() {
                Some(b) => {
                    let line = b.circle(u);
                    (x - line.centre).dot(line.y)
                }
                None => {
                    let motion = self.motion_to(u);
                    (x - motion.apply_point(*middle)).dot(motion.apply_vector(self.shoulder))
                }
            },
            // On a blend surface the conic of the fitted cross section at u; folded the arc moved along the edge.
            CrossShape::Conic { arc, .. } => match self.procedural() {
                Some(b) => {
                    let line = b.circle(u);
                    arc.on_triangle(line.centre - line.x, line.centre + line.y, line.centre + line.x)
                        .beyond(x, centre)
                }
                None => {
                    let motion = self.motion_to(u);
                    arc.transformed(&motion).beyond(x, centre)
                }
            },
            CrossShape::Curvature { arc, .. } => {
                let motion = self.motion_to(u);
                arc.transformed(&motion).beyond(x)
            }
        }
    }

    /// By how much the place v on this cross section grows per place on the cross section of `other` where the two
    /// share one: 1 on circles, whose place is an angle; on a chord the width between the contact places over that of
    /// `other`, since a chord that folds measures its place as a length and a procedural one from −1 to 1; the same on
    /// a conic, whose place is linear in the parameter of its arc, folded scaled to the distance of its contact points
    /// and procedural from −1 to 1.
    ///
    /// What a cross curve shared by two pieces of a chain needs to be a line of both surfaces.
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
    /// let fold = |section: BlendSection| {
    ///     Surface::folded_blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         (0.0, 5.0),
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///         None,
    ///     )
    ///     .expect("a line between two planes folds")
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chamfer = |offset: f64| BlendSection::Chamfer(Law::Constant(offset), Law::Constant(offset));
    /// // Two chords that fold measure their places as lengths: the narrower one, half as wide, grows half as fast.
    /// let (narrow, wide) = (fold(chamfer(1.0)), fold(chamfer(2.0)));
    /// assert!((narrow.place_scale_from(&wide) - 0.5).abs() < 1e-12);
    /// // A circle measures its place as an angle, whatever the radius.
    /// let round = fold(BlendSection::circular(Law::Constant(1.0)));
    /// assert_eq!(round.place_scale_from(&round), 1.0);
    /// ```
    pub fn place_scale_from(&self, other: &Blended) -> f64 {
        match (&self.shape, &other.shape) {
            (CrossShape::Chord { .. }, CrossShape::Chord { .. })
            | (CrossShape::Conic { .. }, CrossShape::Conic { .. })
            | (CrossShape::Curvature { .. }, CrossShape::Curvature { .. }) => {
                let (own, theirs) = (self.contact_places(), other.contact_places());
                (own.1 - own.0) / (theirs.1 - theirs.0)
            }
            _ => 1.0,
        }
    }

    /// Whether the cross section touches its supports tangentially at the contact points: true for every curve between
    /// the contact points of a ball, which leaves them along the supports; a chord crosses them at an angle, so the
    /// sheet cuts a support transversally along the contact curve. The same answer as
    /// [`BlendSection::contacts_tangential`] of the section the blend was built from, read from the shape it folded to.
    ///
    /// The answer of the cross section instead of the assumption that a blend touches its supports.
    ///
    /// # Returns
    /// False for a chord, true otherwise.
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
    ///     Surface::folded_blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         (0.0, 5.0),
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///         None,
    ///     )
    ///     .expect("a line between two planes folds")
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// let round = fold(BlendSection::circular(Law::Constant(1.0)));
    /// assert!(round.contacts_tangential());
    /// assert!(!chord.contacts_tangential());
    /// ```
    pub fn contacts_tangential(&self) -> bool {
        !matches!(self.shape, CrossShape::Chord { .. })
    }

    /// How far from a contact curve the cross section at the reference stays within `tol` of the surface of its
    /// support, the support taken as its trace in the plane of the section: the reach of the touch. A circle and a
    /// conic touch at the second order, with the radius of curvature at their contact points (that of the ball, that
    /// of the arc of the conic, [`ConicArc::contact_radius`]) against a flat support ([`second_order_reach`]); a
    /// curvature-continuous curve shares the curvature of the trace and leaves it at a higher order
    /// ([`CurvatureArc::touch_reach`]). Empty for a chord, which crosses its supports.
    ///
    /// What the touch of the blend with a smooth neighbour of a support is measured with.
    ///
    /// # Preconditions
    /// `tol` ≥ 0.
    ///
    /// # Returns
    /// The reach; empty for a chord.
    ///
    /// # Cost
    /// O(1); for a curvature-continuous curve the derivatives of its end pieces.
    pub fn touch_reach(&self, tol: f64) -> Option<f64> {
        match &self.shape {
            CrossShape::Arc { radius } => Some(second_order_reach(1.0 / *radius, tol)),
            CrossShape::Conic { arc, .. } => Some(second_order_reach(1.0 / arc.contact_radius(), tol)),
            CrossShape::Curvature { arc, .. } => Some(arc.touch_reach(tol)),
            CrossShape::Chord { .. } => None,
        }
    }

    /// Whether the contact curves become smooth edges of the result: they are where the cross section touches its
    /// supports ([`Blended::contacts_tangential`]), and sharp where it crosses them.
    ///
    /// The flag of the edges that follow from the cross section, which a later round reads.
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
    ///     Surface::folded_blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         (0.0, 5.0),
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///         None,
    ///     )
    ///     .expect("a line between two planes folds")
    ///     .expect("both fit between two perpendicular planes")
    /// };
    /// let chord = fold(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0)));
    /// let round = fold(BlendSection::circular(Law::Constant(1.0)));
    /// assert!(round.edges_smooth());
    /// assert!(!chord.edges_smooth());
    /// ```
    pub fn edges_smooth(&self) -> bool {
        self.contacts_tangential()
    }

    /// The parameters on `surface` of the place (u, v) of the blend: (v, −u) on the cylinder of a circle, (u, v + β) on
    /// its torus and sphere; for a chord (u, v) on the plane of a translation, (η·u, ε·v) on a cone, (u, ±v) on a
    /// cylinder, and on the plane of a ring (ρ(M) ± v) · (cos u, sin u); for a conic (v, u) on its extrusion and its
    /// sweep.
    ///
    /// The map the curves on the blend are built from, for callers that place points on it.
    pub fn on_surface(&self, u: f64, v: f64) -> Vec2 {
        match self.map {
            PlaceMap::Same => Vec2::new(u, v),
            PlaceMap::Swapped => Vec2::new(v, -u),
            PlaceMap::Scaled { along, across, shift } => Vec2::new(along * u, across * v + shift),
            PlaceMap::Polar { rho, across } => Vec2::new(cos(u), sin(u)) * (rho + across * v),
            PlaceMap::Transposed => Vec2::new(v, u),
        }
    }

    /// The box in the parameters of `surface` that holds the places over `us` and `vs`: of the four corners under
    /// [`Blended::on_surface`], and on the ring of a chord about an axis, whose map is not affine, also of its outer
    /// arc.
    ///
    /// The region of a search on the blend, one place for what its corners do not show.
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
    ///     Surface::folded_blend(
    ///         &BlendSupport::Surface(front.clone(), NormalSide::Negative),
    ///         &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///         &Arc::new(section),
    ///         &edge,
    ///         (0.0, 5.0),
    ///         true,
    ///         BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///         None,
    ///     )
    ///     .expect("a line between two planes folds")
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

    /// Where the surface of the blend ends along the edge within the range (u0, u1) of u, over the whole range of its
    /// cross section ([`Blended::section_range`]): per end of the range, the lower and the upper one, why the surface
    /// ends before it and the u at which it ends; empty where it reaches that end. The sides of the surface that lie
    /// along the edge follow from the map of the places ([`Blended::on_surface`]): u on a blend surface, the torus and
    /// the sphere, v on the cylinder of a circle and on the extrusion and the sweep of a conic; the sides across the
    /// edge, where the cross section ends, are no end along it.
    ///
    /// What the operation asks before it extends a piece of the blend over a range of its edge.
    ///
    /// # Preconditions
    /// u0 ≤ u1.
    ///
    /// # Cost
    /// The domain of the surface over the region.
    pub fn ends_within(&self, (u0, u1): (f64, f64)) -> [Option<(DomainLimit, f64)>; 2] {
        let domain = self.surface.domain(self.surface_region((u0, u1), self.section_range()));
        let r = domain.range;
        let at = |side: SurfaceSide, u: f64| domain.limit(side).map(|limit| (limit, u));
        match self.map {
            PlaceMap::Same | PlaceMap::Polar { .. } => [at(SurfaceSide::UMin, r.min.x), at(SurfaceSide::UMax, r.max.x)],
            PlaceMap::Scaled { along, .. } => match compare_exact(
                along,
                0.0,
                "a scale of the map, ±1 or a turn over the period of an edge, far from zero",
            ) {
                Ordering::Greater => [
                    at(SurfaceSide::UMin, r.min.x / along),
                    at(SurfaceSide::UMax, r.max.x / along),
                ],
                Ordering::Less | Ordering::Equal => [
                    at(SurfaceSide::UMax, r.max.x / along),
                    at(SurfaceSide::UMin, r.min.x / along),
                ],
            },
            PlaceMap::Swapped => [at(SurfaceSide::VMax, -r.max.y), at(SurfaceSide::VMin, -r.min.y)],
            PlaceMap::Transposed => [at(SurfaceSide::VMin, r.min.y), at(SurfaceSide::VMax, r.max.y)],
        }
    }

    /// The place (u, v) of the blend of the point `p` on its surface, the inverse of [`Blended::on_surface`]: u
    /// unrolled next to `near_u` where the surface is periodic along the edge; v in (−π, π] about the shoulder point on
    /// a circle, the distance from the middle along a chord and the parameter of the arc of a conic, which do not roll
    /// over.
    ///
    /// Whether a point of an intersection with the blend lies between its contact curves, v_left < v <
    /// v_right.
    ///
    /// # Preconditions
    /// This blend folds and `p` lies on its Surface. For a fitted
    /// Surface use its parameter pair directly in [`Self::place_of`].
    pub fn place(&self, p: Vec3, near_u: f64) -> Vec2 {
        assert!(self.symmetry.is_some(), "a closed form place requires a folded blend");
        // The extrusion and the sweep of a conic or a curvature-continuous curve have no inversion in closed form of
        // their own: the cross section through p by the motion, and the place on the curve of p moved back into the
        // reference.
        let through = || {
            let u = self.folded_section_through(p, near_u);
            (
                u,
                self.folded().motion(self.turn_rate() * (self.t_ref - u)).apply_point(p),
            )
        };
        match &self.shape {
            CrossShape::Conic { arc, .. } if self.symmetry.is_some() => {
                let (u, back) = through();
                return Vec2::new(u, arc.place_of(back));
            }
            CrossShape::Curvature { arc, .. } => {
                let (u, back) = through();
                return Vec2::new(u, arc.place_of(back));
            }
            CrossShape::Arc { .. } | CrossShape::Chord { .. } | CrossShape::Conic { .. } => {}
        }
        let near = self.on_surface(near_u, 0.0);
        let s = self
            .surface
            .uv_of(p, near)
            .expect("a folded blend has an analytic surface");
        let (u, v) = match self.map {
            PlaceMap::Same => (s.x, s.y),
            PlaceMap::Swapped => (-s.y, s.x),
            PlaceMap::Scaled { along, across, shift } => (s.x / along, across * (s.y - shift)),
            PlaceMap::Polar { .. } => self.place_on_ring(s, near_u),
            PlaceMap::Transposed => (s.y, s.x),
        };
        Vec2::new(u, self.rolled(v))
    }

    /// The place (u, v) of the blend at the parameters `s` of its surface, the inverse of [`Blended::on_surface`]: u
    /// unrolled next to `near_u` where the surface is periodic along the edge; v in (−π, π] about the shoulder point on
    /// a circle, the distance from the middle along a chord and the parameter of the arc of a conic, which do not roll
    /// over.
    ///
    /// Where a point of an intersection with the blend lies relative to its contact and cross curves, without
    /// inverting the surface.
    pub fn place_of(&self, s: Vec2, near_u: f64) -> Vec2 {
        let (u, v) = match self.map {
            PlaceMap::Same => match self.surface.periods().0 {
                Some(p) => (unroll(s.x, near_u, p), s.y),
                None => (s.x, s.y),
            },
            PlaceMap::Swapped => (-s.y, s.x),
            PlaceMap::Scaled { along, across, shift } => {
                (unroll(s.x / along, near_u, TAU / along.abs()), across * (s.y - shift))
            }
            PlaceMap::Polar { .. } => self.place_on_ring(s, near_u),
            PlaceMap::Transposed => match self.surface.periods().1 {
                Some(p) => (unroll(s.y, near_u, p), s.x),
                None => (s.y, s.x),
            },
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
    /// How wide a box of curves on the blend is across it, for the region of a cut.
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
    /// let chord = Surface::folded_blend(
    ///     &BlendSupport::Surface(plane(-Vec3::Y), NormalSide::Negative),
    ///     &BlendSupport::Surface(plane(Vec3::Z), NormalSide::Negative),
    ///     &Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0))),
    ///     &Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
    ///     (0.0, 5.0),
    ///     true,
    ///     BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    ///     None,
    /// )
    /// .expect("a line between two planes folds")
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
            CrossShape::Chord { .. } | CrossShape::Conic { .. } | CrossShape::Curvature { .. } => v,
        }
    }

    /// Where the band of a blend folded about an axis crosses the axis once, between a contact point on the near side
    /// of the axis and one on the far side: the blend of an arc of radius ρ whose contact on the support across the arc
    /// lies farther from it than ρ, so that its contact curve there runs backwards. A round with a ball of radius r > ρ,
    /// whose centre lies r − ρ beyond the axis, is a lemon torus about it, or a sphere about a point on it; a chamfer
    /// is a cone. The band from the near contact point up to the axis is the part that does not fold; there every
    /// cross section meets the axis in one point, the pole of the surface, which bounds its domain. Empty where the
    /// band does not cross the axis, touches it only in a pole ([`Blended::touch`] in a point), or lies beyond it at
    /// both contact points.
    ///
    /// The place where the operation trims a band that folds (`Blended::band_folds`) so that the blends
    /// beside it in its chain meet each other.
    ///
    /// # Returns
    /// The side beyond the axis, the place v of the crossing, the point on the axis, and how far beyond it the contact
    /// point of that side lies.
    ///
    /// # Cost
    /// O(1): two evaluations of the radius along the cross section and one arc cosine.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{
    ///     BlendSection, BlendStart, BlendSupport, Circle, Curve, Cylinder, EdgeChord, Frame, NormalSide, Plane, Surface,
    /// };
    /// use pm_numerics::Vec3;
    ///
    /// // The rim at the top of a rod of radius 3, chamfered 1 down its wall and 4 far on its top.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let wall = Surface::Cylinder(Cylinder::new(frame, 3.0));
    /// let top = Surface::Plane(Plane::new(frame));
    /// let rim = Curve::Circle(Circle::new(frame, 3.0));
    /// let on = |s: &Surface| s.uv_of(Vec3::X * 3.0, pm_numerics::Vec2::ZERO).expect("the rim lies on both");
    /// let cone = Surface::folded_blend(
    ///     &BlendSupport::Surface(wall.clone(), NormalSide::Negative),
    ///     &BlendSupport::Surface(top.clone(), NormalSide::Negative),
    ///     &Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 4.0]))),
    ///     &rim,
    ///     (0.0, 1.0),
    ///     true,
    ///     BlendStart::Edge([on(&wall), on(&top)]),
    ///     None,
    /// )
    /// .expect("a circle about the axis of both folds")
    /// .expect("both supports reach");
    /// // The chord falls by 1 over 4, so 3 from the edge it meets the axis at 3/4 of its fall.
    /// let apex = cone.apex().expect("the top contact lies 1 beyond the axis");
    /// assert!(apex.position.dist(Vec3::Z * -0.25) < 1e-12);
    /// assert!((apex.beyond - 1.0).abs() < 1e-12);
    /// ```
    pub fn apex(&self) -> Option<BandApex> {
        let Some(Symmetry::Rotation(_)) = self.symmetry else {
            return None;
        };
        // The distance from the axis along the cross section, signed: negative beyond it. The cross section at the
        // reference tells for every u, also off a common axis ([`Blended::folded_band_folds`]).
        let (v_left, v_right) = self.contact_places();
        let wave = match &self.surface {
            Surface::Torus(t) => Wave::new(t.major(), t.minor(), 0.0),
            Surface::Sphere(s) => Wave::new(0.0, s.radius(), 0.0),
            Surface::Cone(cone) => {
                let radii = [v_left, v_right].map(|v| cone.radius_at(self.on_surface(self.t_ref, v).y));
                let (side, beyond) = Self::side_beyond_axis(radii)?;
                let PlaceMap::Scaled { across, shift, .. } = self.map else {
                    unreachable!("a chord about an axis lies on its cone scaled, got {:?}", self.map)
                };
                return Some(BandApex {
                    side,
                    v: across * (cone.apex_v() - shift),
                    position: cone.apex(),
                    beyond,
                });
            }
            _ => return None,
        };
        let (side, beyond) = Self::side_beyond_axis([v_left, v_right].map(|v| wave.at(v + self.beta)))?;
        // One contact place on either side of the axis: the radius crosses zero twice per turn, once inside the band,
        // whose arc is shorter than a turn.
        let WaveZeros::Two(first, second) = wave.zeros(ON_AXIS) else {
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
                    "a zero of the radius against the contact places, which lie off the axis",
                ) == Ordering::Less
                    && compare_exact(
                        v,
                        v_right,
                        "a zero of the radius against the contact places, which lie off the axis",
                    ) == Ordering::Less
            })?;
        let s = self.on_surface(self.t_ref, v);
        Some(BandApex {
            side,
            v,
            position: self.surface.eval(s.x, s.y),
            beyond,
        })
    }

    /// The side whose contact point lies beyond the axis while the other lies on the side of the edge, and how far
    /// beyond, for the signed distances `radii` of the left and the right one from the axis. Empty where none or both
    /// lie beyond it, or one lies on it.
    ///
    /// # Cost
    /// O(1).
    fn side_beyond_axis(radii: [f64; 2]) -> Option<(SupportSide, f64)> {
        // A contact point on the axis lies there to the rounding, every other one farther off than [`ON_AXIS`], as the
        // folding decides: half of it tells them apart.
        match radii.map(|radius| classify(radius, ON_AXIS / 2.0)) {
            [Comparison::Less, Comparison::Greater] => Some((SupportSide::Left, -radii[0])),
            [Comparison::Greater, Comparison::Less] => Some((SupportSide::Right, -radii[1])),
            _ => None,
        }
    }

    /// The parameter u of the cross section through `p`, the inverse of the blend along u: the plane of the cross
    /// section at u, in which the cross curve at u lies, through `p`; next to `near_u` along a closed edge. Every
    /// point of the cross curve at u gives u back. For a folded blend the plane perpendicular to the edge or the half
    /// plane through the axis, in closed form, for any point off the axis of a rotation; for a blend surface the plane
    /// of its fitted cross section ([`BlendSurface::section_through`]), which is perpendicular to the motion of the
    /// ball, and to the edge only where the ball moves along it.
    ///
    /// Where a point lies relative to the ball of the blend, e.g. whether a point of another sheet lies in
    /// it, and at which u a point of the blend or of a support lies, by the cross sections the surface is made of. The
    /// centre of a ball is asked with [`Blended::ball_through`].
    ///
    /// # Errors
    /// For a blend surface those of [`BlendSurface::section_through`]; none for a folded blend.
    ///
    /// # Cost
    /// Folded O(1). A fitted strip solves [`CurvatureStrip::radial_place`],
    /// returning the station of the ray through the point. Other profiles
    /// use [`BlendSurface::section_through`].
    pub fn section_through(&self, p: Vec3, near_u: f64) -> Result<f64, SectionThroughError> {
        if let Some((_, strip)) = self.fitted() {
            let (start, end) = strip.net.u_knots().range();
            let (lo, hi) = self.section_range();
            let region = self.surface_region((start, end), (lo, hi));
            let u = clamp_exact(
                strip.net.u_knots().reduce(near_u),
                start,
                end,
                "clip the seed to the search",
            );
            let (uv, _) = strip
                .radial_place(p, Vec2::new(u, 0.0), region)
                .map_err(SectionThroughError::Solve)?;
            return Ok(self.place_of(uv, near_u).x);
        }
        match self.procedural() {
            Some(b) => b.section_through(p, near_u),
            None => Ok(self.folded_section_through(p, near_u)),
        }
    }

    /// The signed distance of `p` from the plane of the cross section at u, positive on the side towards which the
    /// cross section moves as u grows. Empty for a folded blend, whose cross sections do not come closer together
    /// along the edge, and where the cross section spans no plane.
    ///
    /// Its sign on both sides of a place encloses the cross section through `p` where an end of the blend is near, from
    /// which [`Blended::section_through`] would have to start beyond it. On a fitted strip the plane is that of the
    /// centre and the tangent at the middle of the section ([`CurvatureStrip::section_motion`]).
    ///
    /// # Parameters
    /// - `p`: the point, anywhere in space.
    /// - `u`: the parameter of the cross section.
    ///
    /// # Returns
    /// The signed distance, in model units.
    ///
    /// # Preconditions
    /// The blend has a cross section at u.
    ///
    /// # Cost
    /// One evaluation of the fit of the blend surface or of the strip.
    ///
    /// # Examples
    /// ```
    /// # fn look(blended: &pm_geometry::Blended, u: f64, p: pm_numerics::Vec3) {
    /// use pm_geometry::Blended;
    /// if let Some(ahead) = blended.ahead_of_section(p, u) {
    ///     // The cross section through p lies at a larger u where p lies ahead of this one.
    ///     let _further = ahead > 0.0;
    /// }
    /// # }
    /// ```
    pub fn ahead_of_section(&self, p: Vec3, u: f64) -> Option<f64> {
        let (centre, motion) = match self.fitted() {
            Some((_, strip)) => (strip.centre(u), strip.section_motion(u)),
            None => {
                let circle = self.procedural()?.circle(u);
                (circle.centre, circle.motion())
            }
        };
        motion.map(|along| (p - centre).dot(along))
    }

    /// The parameter u of the ball whose centre is `centre`: the plane perpendicular to the edge at u through it, in
    /// which the centre of the ball at u lies by the definition of the blend (see [`BlendSurface`]); unrolled next to
    /// `near_u` for a rotation. Whether the ball there has that centre is the question of the caller.
    ///
    /// Where a ball that another blend or a corner holds lies along this blend. It is not the cross section
    /// through the centre ([`Blended::section_through`]) where the radius varies: the circle in which neighbouring
    /// balls meet lies off their centre then, by r · r′ over the speed of the ball, along its motion, and its plane does
    /// not hold the centre. For a constant radius both give the same u, on the exact cross sections, and on the fit
    /// within its accuracy.
    ///
    /// For a blend surface guided by its spine ([`BlendGuide::Spine`]) the foot of `centre` on the spine, whose normal
    /// planes hold the centres, within the range of the blend grown by its length on both sides; the spine is defined
    /// there and has no data that end.
    ///
    /// For a blend surface along its edge the foot of `centre` on the edge, by Newton from `near_u` to
    /// [`CORRECTOR_TARGET`] along the edge, within the range of the blend grown by its length on both sides, on the
    /// course of the edge as the
    /// cross sections read it: its curve, and beyond the end of its data the continuation the surface holds
    /// ([`BlendSurface::edge_domain`]), as far as it goes. In closed form for a folded blend, where that plane is the
    /// plane or half plane of the symmetry, which is the plane of the cross section as well.
    ///
    /// The continuation is asked only on a side across whose end of the data the distance of the point from the edge
    /// still falls, where the foot may lie beyond the data; one Newton searches the data and the course on those sides.
    /// A surface whose grown range the data of its edge do not reach is searched over the course alone.
    ///
    /// Where the distance is stationary at an end of the data within the linear resolution, the foot lies up to the
    /// resolution beyond it and the end is that foot, if the distance has a minimum there. Newton, bounded at the end,
    /// cannot converge to it: where it fails, the end is the answer.
    ///
    /// # Errors
    /// For a blend surface [`SectionThroughError::Solve`] with [`SolveError::Singular`] where the edge has no tangent
    /// at `near_u` or at an iterate, and with [`SolveError::NotConverged`] if Newton does not converge from `near_u` to
    /// a foot, e.g. at a point nearer to the centre of curvature of the edge than to the edge, or from a start so far
    /// off that it finds the farthest point of a closed edge, and with [`SolveError::Beyond`] where Newton ends held on
    /// an end of the course, beyond which the foot lies (a point beyond the grown range); [`SectionThroughError::Ends`]
    /// with the reason where the foot lies beyond an end of the course of the edge within the grown range (beyond the
    /// end of its data where the surface holds no continuation, or where the continuation ends).
    ///
    /// # Cost
    /// Folded O(1); otherwise a few evaluations of the second derivatives of the edge, and where the foot lies beyond
    /// the data the pieces of the continuation up to that end of the grown range, on first use.
    pub fn ball_through(&self, centre: Vec3, near_u: f64) -> Result<f64, SectionThroughError> {
        if let Some((definition, strip)) = self.fitted() {
            let edge = definition.edge();
            let (a, b) = strip.net.u_knots().range();
            let range = Range::new(a, b);
            let seed = strip.net.u_knots().reduce(near_u);
            let u =
                foot_on_edge(|t| edge.derivatives(t, 2), centre, seed, range).map_err(SectionThroughError::Solve)?;
            return Ok(self.place_of(Vec2::new(u, 0.0), near_u).x);
        }
        if let Some(b) = self.procedural() {
            let q = b.placement().inverse().apply_point(centre);
            let (t0, t1) = b.range();
            let grown = (t0 - (t1 - t0), t1 + (t1 - t0));
            if let BlendGuide::Spine(spine) = b.definition().guide() {
                return foot_on_edge(|t| spine.derivatives(t, 2), q, near_u, Range::new(grown.0, grown.1))
                    .map_err(SectionThroughError::Solve);
            }
            let Some(data) = b.edge().domain(grown.0, grown.1).range else {
                // The data of the edge do not reach the grown range: the surface lies on the continuation of its edge
                // alone, a piece that runs on along the continued edge, and the course over the grown range is all
                // there is to search.
                let course = b.edge_domain(grown.0, grown.1);
                let reach = course
                    .range
                    .expect("the course of the edge holds the range of its blend surface");
                // Whether the distance still falls across an end of the course, as across an end of the data below.
                let falls_beyond = |end: f64, ahead: bool| {
                    let d = b.edge_derivatives(end, 1);
                    let slope = (q - d.at(0)).dot(d.at(1));
                    classify(if ahead { slope } else { -slope }, LINEAR_RESOLUTION * d.at(1).length())
                        == Comparison::Greater
                };
                return foot_on_edge(|t| b.edge_derivatives(t, 2), q, near_u, reach).map_err(|e| {
                    let ended = [(course.start, reach.lo(), false), (course.end, reach.hi(), true)]
                        .into_iter()
                        .find_map(|(limit, end, ahead)| limit.filter(|_| falls_beyond(end, ahead)));
                    match ended {
                        Some(limit) => SectionThroughError::Ends(limit),
                        None => SectionThroughError::Solve(e),
                    }
                });
            };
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
                    slopes[k] == Some(Comparison::Within) && b.edge().derivatives(ends[k], 2).is_minimum_of_distance(q)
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
        Ok(self.folded_section_through(centre, near_u))
    }

    /// The parameter u of the cross section of a folded blend through `p`, a point off the axis of a rotation: the
    /// plane perpendicular to the edge or the half plane through the axis, where the symmetry carries the reference
    /// contact point to; unrolled next to `near_u` for a rotation.
    ///
    /// # Preconditions
    /// The blend is folded.
    ///
    /// # Cost
    /// O(1).
    fn folded_section_through(&self, p: Vec3, near_u: f64) -> f64 {
        // A contact point on the axis of a rotation has no angle about it (the pole where the ball of a sphere touches
        // the end of a rod): the other contact point tells where the cross section lies. From the pole, the place on an
        // arc of a rim came out off by the angle of its reference, and a point beside the arc counted as inside its
        // range.
        let reference = if matches!(self.touch(SupportSide::Left), Some(Touch::Point(_))) {
            SupportSide::Right
        } else {
            SupportSide::Left
        };
        let rate = self.turn_rate();
        let u = self.t_ref + self.folded().shift(self.contact_ref[reference.index()].position, p) / rate;
        match self.folded() {
            Symmetry::Translation(_) => u,
            Symmetry::Rotation(_) => unroll(u, near_u, TAU / rate),
        }
    }

    /// The path of the centre of the cross section, in the parameter of the edge: a line for a translation, a circle
    /// about the axis for a rotation; empty where it is a point (the sphere) or the blend is procedural, whose centre
    /// has no closed form along the edge.
    ///
    /// The spine, on which the corner of three blends of equal radius finds the centre of its sphere.
    pub fn spine(&self) -> Option<Curve> {
        match self.symmetry.as_ref()? {
            Symmetry::Translation(d) => Some(Curve::Line(Line::new(self.centre - *d * self.t_ref, *d))),
            Symmetry::Rotation(frame) => self.around_axis(frame, self.centre),
        }
    }

    /// How the blend touches the support `side` as a whole, where it does not trace a contact curve along it: in a
    /// point where the contact point of a blend folded about an axis lies on that axis, within [`ON_AXIS`], so that its
    /// contact curve collapses to that pole (the sphere that rounds the rim of a rod with the radius of the rod touches
    /// its end there, a chamfer of a rod to its apex as well); in its circle where a ball that stands still
    /// ([`Blended::standing_ball`]) touches the support off its axis. Empty for every other side, which has a contact
    /// curve. The callers leave the contact curve of a touch in a point out, and the support lies whole in the strip.
    ///
    /// # Cost
    /// O(1).
    pub fn touch(&self, side: SupportSide) -> Option<Touch> {
        let Some(Symmetry::Rotation(frame)) = self.symmetry else {
            return None;
        };
        let p = self.contact_ref[side.index()].position;
        let rho = (p - frame.origin()).perpendicular_to(frame.z()).length();
        // A distance is not negative.
        match classify(rho, ON_AXIS) {
            Comparison::Less | Comparison::Within => Some(Touch::Point(p)),
            Comparison::Greater => Some(self.standing.as_ref()?.touches[side.index()]),
        }
    }

    /// The ball of a blend whose path of centres is a point, with how it touches its supports: the sphere of a centre
    /// on the axis of a folded circle (within [`ON_AXIS`], the sphere that rounds the rim of a rod with the radius of
    /// the rod touches its end in the pole), and the ball off a common axis ([`Blended::standing`]). Empty for every
    /// other blend.
    ///
    /// # Cost
    /// O(1).
    pub fn standing_ball(&self) -> Option<StandingBall> {
        let standing = self.standing.as_ref()?;
        Some(StandingBall {
            centre: self.centre,
            radius: self.radius()?,
            touches: standing.touches,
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
    /// The curve to the cross curve on the surface, which the geometry has no general way to build. For a
    /// blend surface the curve on it along the line u = const, exactly on the surface.
    pub fn cross_curve(&self, u: f64) -> Curve {
        if self.symmetry.is_none() {
            return Curve::Surface(Arc::new(SurfaceCurve::new(self.surface.clone(), self.cross(u))));
        }
        match &self.shape {
            CrossShape::Arc { radius } => Curve::Circle(self.folded_cross_circle(u, *radius)),
            CrossShape::Chord { middle, along, .. } => {
                let motion = self.motion_to(u);
                Curve::Line(Line::new(motion.apply_point(*middle), motion.apply_vector(*along)))
            }
            CrossShape::Conic { arc, .. } => arc.transformed(&self.motion_to(u)).curve(),
            CrossShape::Curvature { arc, .. } => arc.transformed(&self.motion_to(u)).curve(),
        }
    }

    /// The cross curve at u as a circle, with the place v as its parameter, as [`Blended::cross_curve`] turns it:
    /// for a folded blend that very circle; for a blend surface the circle of its fitted cross section at u
    /// ([`crate::SectionCircle::to_circle`]), which lies on the line u = const of the surface within the accuracy of
    /// the fit. Empty where that circle contracts to a point, and for a chord, whose cross curve is a line.
    ///
    /// A cross curve whose parameter another circle maps onto affinely, for a caller that relates the cross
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
        let motion = self.motion_to(u);
        let centre = motion.apply_point(self.centre);
        let shoulder = motion.apply_vector(self.shoulder);
        let tangent = match self.folded() {
            Symmetry::Translation(d) => d,
            Symmetry::Rotation(frame) => frame.z().cross(frame.radial(self.turn_rate() * u)),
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
    /// frame as its parameter; empty for a point on the axis, within [`ON_AXIS`] of it as the folding decides,
    /// which makes it a touch in a point ([`Blended::touch`]).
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

    use pm_numerics::sqrt;

    use super::*;

    use crate::test_support::blend_fixtures::{R, chamfer, rim_of_a_bore, rim_of_a_bore_over, rod, section, support};
    use crate::test_support::plane;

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

    #[test]
    fn the_spans_of_a_support_are_those_of_its_surface_or_of_its_curve_along_it() {
        let region = Box2::new(Vec2::new(-1.0, 0.25), Vec2::new(4.0, 2.0));
        let (_, mantle, _) = rod(5.0);
        assert_eq!(
            support(&mantle, NormalSide::Positive).spans(region),
            mantle.spans(region)
        );
        // On a curve those along it; in the angle about it the support turns evenly, and has no boundary there.
        let rim = rim_of_a_bore();
        let along = rim.curve().spans(-1.0, 4.0);
        assert_eq!(
            BlendSupport::Curve(Arc::new(rim)).spans(region),
            (along, vec![0.25, 2.0])
        );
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
    fn a_blend_says_why_it_does_not_fold() {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let (left, right) = (
            support(&front, NormalSide::Negative),
            support(&top, NormalSide::Negative),
        );
        let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        let course = Arc::new(BlendSection::circular(Law::linear(
            Sample { at: 0.0, value: 1.0 },
            Sample { at: 1.0, value: 2.0 },
        )));
        let not_folded = |section: &Arc<BlendSection>, edge: &Curve| {
            Surface::fold(&left, &right, section, edge, 0.0, 5.0, None, None).err()
        };
        assert_eq!(not_folded(&course, &line), Some(NotFolded::CourseNotConstant));
        assert_eq!(not_folded(&section(R), &line), None);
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

    #[test]
    fn the_velocity_under_a_symmetry_is_the_derivative_of_its_motion() {
        let axis = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 2.0, 2.0), Vec3::X).expect("frame");
        let half = 1e-4;
        for symmetry in [
            Symmetry::Translation(Vec3::new(0.6, 0.0, 0.8)),
            Symmetry::Rotation(axis),
        ] {
            for p in [Vec3::ZERO, Vec3::new(3.0, 1.0, -4.0), Vec3::new(-20.0, 7.0, 2.0)] {
                let [before, after] = [-half, half].map(|dt| symmetry.motion(dt).apply_point(p));
                let difference = (after - before) * (0.5 / half);
                assert!(symmetry.velocity_at(p).dist(difference) < 1e-6, "{symmetry:?} at {p:?}");
            }
        }
        // A point of the axis rests.
        let on_the_axis = axis.origin() + axis.z() * 3.0;
        assert!(Symmetry::Rotation(axis).velocity_at(on_the_axis).length() < 1e-12);
    }
    // ---- The chord of a chamfer ----

    #[test]
    fn a_section_knows_its_sizes_over_both_courses_and_a_chamfer_has_no_radius() {
        let round = BlendSection::circular(Law::Constant(2.0));
        assert_eq!(round.constant_size(), Some(2.0));
        let conic = BlendSection::conic(Law::Constant(2.0), Law::Constant(0.5));
        assert_eq!(conic.constant_ball_radius(), round.constant_ball_radius());
        assert_eq!(conic.constant_ball_radius(), Some(2.0));
        assert_eq!(conic.constant_size(), None);
        assert_eq!(conic.constant_offsets(), round.constant_offsets());
        assert_eq!(round.constant_offsets(), Some([2.0, 2.0]));
        let growing = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 4.0 });
        let round_growing = BlendSection::circular(growing.clone());
        assert_eq!(round_growing.constant_offsets(), None);
        assert_eq!(round_growing.constant_ball_radius(), None);
        let chord = BlendSection::Chamfer(Law::Constant(2.0), Law::Constant(3.0));
        assert_eq!(chord.constant_size(), None, "two offsets are no radius");
        assert_eq!(chord.constant_offsets(), Some([2.0, 3.0]));
        let same = BlendSection::Chamfer(Law::Constant(2.0), Law::Constant(2.0));
        assert_eq!(same.constant_ball_radius(), None);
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
        let round = Arc::new(BlendSection::circular(Law::Constant(2.0)));
        assert!(Arc::ptr_eq(&BlendSection::swapped(&round), &round));
        let chord = chamfer(1.0, 2.0);
        assert_eq!(BlendSection::swapped(&chord).constant_offsets(), Some([2.0, 1.0]));
        assert!(round.is_ball_arc() && !chord.is_ball_arc());
    }

    #[test]
    fn a_part_of_a_chamfer_is_a_chamfer_with_both_courses_restricted() {
        let whole = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 });
        let section = Arc::new(BlendSection::Chamfer(whole.clone(), Law::Constant(2.0)));
        let part = BlendSection::restricted(&section, 0.5, 1.0);
        let BlendSection::Chamfer(left, right) = part.as_ref() else {
            panic!("a chamfer, got {part:?}")
        };
        assert_eq!(left.at(0.0), whole.at(0.5));
        assert_eq!(left.at(1.0), whole.at(1.0));
        assert_eq!(*right, Law::Constant(2.0));
        let constant = Arc::new(BlendSection::circular(Law::Constant(2.0)));
        assert!(
            Arc::ptr_eq(&BlendSection::restricted(&constant, 0.25, 0.75), &constant),
            "a constant section stays the shared one"
        );
    }

    // ---- Courses ----

    /// The samples of the courses of the tests: 1 at a fifth of the edge, 3 at four fifths.
    const FROM: Sample = Sample { at: 0.2, value: 1.0 };
    const TO: Sample = Sample { at: 0.8, value: 3.0 };

    /// The difference quotient of `f` at x over the step h, both sides.
    fn slope(f: impl Fn(f64) -> f64, x: f64, h: f64) -> f64 {
        (f(x + h) - f(x - h)) / (2.0 * h)
    }

    #[test]
    fn a_smooth_course_takes_its_sample_values_with_slope_zero_and_is_monotone_between_them() {
        let law = Law::smooth(FROM, TO);
        assert_eq!((law.at(FROM.at), law.at(TO.at)), (FROM.value, TO.value));
        assert_eq!((law.derivative(FROM.at), law.derivative(TO.at)), (0.0, 0.0));
        let samples: Vec<f64> = part_bounds(FROM.at, TO.at, 200).map(|f| law.at(f)).collect();
        assert!(samples.windows(2).all(|w| w[1] >= w[0]), "monotone between the samples");
        assert!((law.at(0.5) - 2.0).abs() < 1e-15, "the middle value halfway");
        // Beyond the samples the same cubic, which turns back.
        assert!(law.at(1.0) < TO.value && law.at(0.0) > FROM.value);
    }

    #[test]
    fn the_derivatives_of_a_course_are_those_of_its_values() {
        let h = 1e-5;
        for law in [
            Law::smooth(FROM, TO),
            Law::linear(FROM, TO),
            Law::smooth(FROM, TO).restricted(0.9, 0.1),
        ] {
            for f in [0.0, 0.3, 0.5, 0.77, 1.1] {
                let first = slope(|x| law.at(x), f, h);
                assert!((law.derivative(f) - first).abs() < 1e-8, "{law:?} at {f}");
                let second = slope(|x| law.derivative(x), f, h);
                assert!((law.second_derivative(f) - second).abs() < 1e-7, "{law:?} at {f}");
            }
        }
        assert_eq!(Law::linear(FROM, TO).second_derivative(0.5), 0.0);
    }

    #[test]
    fn a_part_reads_its_whole_also_backwards_and_beyond_its_ends() {
        for whole in [Law::smooth(FROM, TO), Law::linear(FROM, TO)] {
            for (f0, f1) in [(0.1, 0.6), (0.6, 0.1), (0.3, 0.9)] {
                let part = whole.restricted(f0, f1);
                assert_eq!(part.at(0.0), whole.at(f0), "exactly at its start");
                assert_eq!(part.at(1.0), whole.at(f1), "exactly at its end");
                for f in [-0.5, 0.25, 0.5, 1.5] {
                    let at = f0 + f * (f1 - f0);
                    assert!(
                        (part.at(f) - whole.at(at)).abs() < 1e-14,
                        "{whole:?} on [{f0}, {f1}] at {f}"
                    );
                }
                // A part of a part is a part of the whole.
                let inner = part.restricted(0.25, 0.75);
                assert!((inner.at(0.0) - part.at(0.25)).abs() < 1e-15);
                assert!(matches!(inner, Law::Part(ref w, ..) if **w == whole));
            }
            assert_eq!(whole.restricted(0.0, 1.0), whole, "the whole is no part");
        }
        assert_eq!(Law::Constant(2.0).restricted(0.3, 0.1), Law::Constant(2.0));
    }

    #[test]
    fn two_parts_of_one_course_meet_with_the_same_value_to_the_last_bit() {
        let whole = Law::smooth(FROM, TO);
        let at = 0.3718;
        let (before, after) = (whole.restricted(0.11, at), whole.restricted(at, 0.93));
        assert_eq!(before.at(1.0), after.at(0.0));
        let against = whole.restricted(0.93, at);
        assert_eq!(against.at(1.0), after.at(0.0), "also read backwards");
    }

    #[test]
    fn the_bounds_and_the_constancy_of_a_part_are_over_the_part() {
        let line = Law::linear(FROM, TO);
        let part = line.restricted(0.5, 0.8);
        assert_eq!((part.min(), part.max()), (line.at(0.5), 3.0));
        assert!(!part.is_constant());
        let smooth = Law::smooth(FROM, TO);
        // Over [0, 1] the cubic turns at both samples, where it takes their values.
        assert_eq!((smooth.min(), smooth.max()), (FROM.value, TO.value));
        let inside = smooth.restricted(0.3, 0.7);
        assert_eq!((inside.min(), inside.max()), (smooth.at(0.3), smooth.at(0.7)));
        let backwards = smooth.restricted(0.7, 0.3);
        assert_eq!((backwards.min(), backwards.max()), (smooth.at(0.3), smooth.at(0.7)));
        let flat = Law::linear(Sample { at: 0.0, value: 2.0 }, Sample { at: 1.0, value: 2.0 });
        assert!(
            flat.restricted(0.2, 0.4).is_constant(),
            "a part of a line between equal values"
        );
    }

    #[test]
    fn a_smooth_course_between_equal_values_is_the_constant() {
        let equal = Law::smooth(Sample { at: 0.2, value: 2.5 }, Sample { at: 0.6, value: 2.5 });
        assert!(equal.is_constant());
        for f in part_bounds(-0.5, 1.5, 40) {
            assert_eq!(equal.at(f), Law::Constant(2.5).at(f));
        }
        assert_eq!((equal.min(), equal.max()), (2.5, 2.5));
    }

    #[test]
    #[should_panic(expected = "the first strictly before the second")]
    fn a_course_takes_its_samples_in_order() {
        let _ = Law::smooth(TO, FROM);
    }

    #[test]
    fn a_course_takes_the_values_of_its_samples_to_the_last_bit() {
        // 0.1 + (0.7 − 0.1) is not 0.7 in floating point; a course measures from the nearer sample, so two courses
        // that meet at a control value give the same value there.
        for (a, b) in [(0.1, 0.7), (1.3, 0.2), (3.0, 7.1)] {
            let from = Sample { at: 0.2, value: a };
            let to = Sample { at: 0.9, value: b };
            for law in [Law::linear(from, to), Law::smooth(from, to)] {
                assert_eq!(law.at(0.2), a, "{law:?}");
                assert_eq!(law.at(0.9), b, "{law:?}");
            }
        }
    }

    #[test]
    fn a_section_at_a_fraction_is_constant_with_the_values_there() {
        let line = Law::linear(FROM, TO);
        let circle = BlendSection::circular(line.clone());
        assert_eq!(circle.at(0.5), BlendSection::circular(Law::Constant(line.at(0.5))));
        let chamfer = BlendSection::Chamfer(line.clone(), Law::Constant(4.0));
        assert_eq!(
            chamfer.at(0.2),
            BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(4.0))
        );
        let rho = Law::smooth(Sample { at: 0.0, value: 0.3 }, Sample { at: 1.0, value: 0.6 });
        let conic = BlendSection::conic(line.clone(), rho.clone());
        let at = conic.at(0.8);
        assert_eq!(at, BlendSection::conic(Law::Constant(3.0), Law::Constant(rho.at(0.8))));
        assert!(at.is_constant() && !conic.is_constant());
        for section in [circle, chamfer, conic] {
            assert!(section.at(0.37).is_constant(), "{section:?}");
        }
    }

    /// The section of the chord width `width` with the arc of its ball.
    fn chord_width(width: f64) -> BlendSection {
        BlendSection::Ball {
            size: BallSize::Width(Law::Constant(width)),
            curve: BallCurve::Arc,
        }
    }

    #[test]
    fn only_a_ball_and_equal_offsets_have_the_contacts_of_a_ball() {
        let varying = |to: f64| Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: to });
        let constant = Law::Constant;
        let rows = [
            (BlendSection::circular(varying(2.0)), true),
            (BlendSection::conic(constant(1.0), constant(0.5)), true),
            (chord_width(1.0), true),
            (BlendSection::Chamfer(constant(1.0), constant(1.0)), true),
            // Two offsets that differ by the rounding of their calculation are the same.
            (
                BlendSection::Chamfer(constant(1.0), constant(1.0 + LINEAR_RESOLUTION / 2.0)),
                true,
            ),
            (
                BlendSection::Chamfer(constant(1.0), constant(1.0 + 2.0 * LINEAR_RESOLUTION)),
                false,
            ),
            (BlendSection::Chamfer(varying(2.0), varying(2.0)), true),
            (BlendSection::Chamfer(varying(2.0), varying(3.0)), false),
            // Equal at one end only.
            (BlendSection::Chamfer(constant(1.0), varying(2.0)), false),
        ];
        for (section, expected) in rows {
            assert_eq!(section.has_contacts_of_a_ball(), expected, "{section:?}");
        }
    }

    #[test]
    fn the_predicates_of_a_section_follow_from_its_ball_and_its_curve() {
        let one = || Law::Constant(1.0);
        // The section, then is_ball_arc, shrinks_where_tangent, closes_in_a_point, is_chord, contacts_tangential.
        let rows = [
            (BlendSection::circular(one()), [true, true, true, false, true]),
            (
                BlendSection::conic(one(), Law::Constant(0.5)),
                [false, true, true, false, true],
            ),
            (
                BlendSection::conic(
                    one(),
                    Law::linear(Sample { at: 0.0, value: 0.3 }, Sample { at: 1.0, value: 0.6 }),
                ),
                [false, true, false, false, true],
            ),
            (
                BlendSection::Ball {
                    size: BallSize::Radius(one()),
                    curve: BallCurve::Curvature { shape: 0.5, g3: false },
                },
                [false, true, true, false, true],
            ),
            (chord_width(1.0), [true, false, false, false, true]),
            (
                BlendSection::Ball {
                    size: BallSize::Width(one()),
                    curve: BallCurve::Conic {
                        rho: Law::Constant(0.5),
                    },
                },
                [false, false, false, false, true],
            ),
            (BlendSection::Chamfer(one(), one()), [false, false, false, true, false]),
        ];
        for (section, expected) in rows {
            let answers = [
                section.is_ball_arc(),
                section.shrinks_where_tangent(),
                section.closes_in_a_point(),
                section.is_chord(),
                section.contacts_tangential(),
            ];
            assert_eq!(answers, expected, "{section:?}");
        }
    }

    #[test]
    fn a_width_has_no_radius_of_its_own_until_its_ball_is_solved() {
        let width = chord_width(2.0);
        assert_eq!(
            (
                width.ball_radius(),
                width.constant_ball_radius(),
                width.constant_size(),
                width.constant_offsets()
            ),
            (None, None, None, None)
        );
        assert_eq!((width.min_size(), width.max_size()), (2.0, 2.0));
        let solved = width.with_ball_radius(3.0);
        assert_eq!(solved, BlendSection::circular(Law::Constant(3.0)));
        assert_eq!(solved.constant_offsets(), Some([3.0, 3.0]));
    }

    #[test]
    fn the_ball_of_a_chord_width_between_two_planes_is_the_ball_of_the_closed_form() {
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let top = plane(Vec3::ZERO, Vec3::Z);
        for turn in [FRAC_PI_2, PI / 3.0, 2.0 * PI / 3.0] {
            // A plane through the edge whose normal turns by `turn` from that of the top, about the edge.
            let side = plane(Vec3::ZERO, Vec3::new(0.0, sin(turn), cos(turn)));
            let radius = Surface::folded_ball_of_width(
                &support(&side, NormalSide::Negative),
                &support(&top, NormalSide::Negative),
                &line,
                0.0,
                3.0,
                None,
            )
            .expect("a line between two planes folds")
            .expect("a ball fits");
            let closed = BallSize::radius_of_width(3.0, turn);
            assert!((radius - closed).abs() < 1e-9, "{turn}: {radius} against {closed}");
        }
        assert!((BallSize::radius_of_width(3.0, FRAC_PI_2) - 3.0 / sqrt(2.0)).abs() < 1e-15);
        assert!((BallSize::radius_of_width(3.0, PI / 3.0) - 3.0).abs() < 1e-14);
    }

    #[test]
    fn the_arc_of_a_ball_of_a_width_is_its_turn_times_its_radius_and_the_width_where_the_planes_are_tangent() {
        for turn in [FRAC_PI_2, PI / 3.0, 1e-3, 1e-9] {
            let arc = BallSize::arc_of_width(3.0, turn);
            let general = turn * BallSize::radius_of_width(3.0, turn);
            assert!((arc - general).abs() < 1e-12, "{turn}: {arc} against {general}");
        }
        // The tangent planes, where the radius is infinite, against the limit of the general case.
        assert!(BallSize::radius_of_width(3.0, 0.0).is_infinite());
        assert_eq!(BallSize::arc_of_width(3.0, 0.0), 3.0);
        assert!((BallSize::arc_of_width(3.0, 1e-9) - 3.0).abs() < 1e-12);
    }

    #[test]
    fn a_chord_width_at_a_right_angle_folds_to_the_cylinder_of_the_ball_of_its_width_over_root_two() {
        let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let (left, right) = (
            support(&front, NormalSide::Negative),
            support(&top, NormalSide::Negative),
        );
        let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
        let fold = |section: Arc<BlendSection>| {
            Surface::fold(&left, &right, &section, &line, 0.0, 5.0, None, None)
                .expect("a line between two planes folds")
                .expect("the ball fits")
        };
        let width = fold(Arc::new(chord_width(2.0)));
        let circle = fold(section(sqrt(2.0)));
        let (Surface::Cylinder(a), Surface::Cylinder(b)) = (&width.surface, &circle.surface) else {
            panic!("both fold to a cylinder");
        };
        assert!((a.radius() - b.radius()).abs() < 1e-12 && a.frame().origin().dist(b.frame().origin()) < 1e-12);
        let [l, r] = width.contact_ref;
        assert!((l.position.dist(r.position) - 2.0).abs() < 1e-9);
    }

    #[test]
    fn the_ball_of_a_chord_width_on_a_cylinder_has_its_contact_points_that_far_apart() {
        // A cylinder of radius 10 about the x axis cut by the plane z = 6, the material below it and inside: the edge
        // runs along x through (0, 8, 6), where the normals turn by acos(0.6).
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"),
            10.0,
        ));
        let top = plane(Vec3::new(0.0, 0.0, 6.0), Vec3::Z);
        let line = Curve::Line(Line::new(Vec3::new(0.0, 8.0, 6.0), Vec3::X));
        let width = 3.0;
        let radius = Surface::folded_ball_of_width(
            &support(&cylinder, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &line,
            0.0,
            width,
            None,
        )
        .expect("a line on a plane and a cylinder about it folds")
        .expect("a ball fits");
        // The centre lies r below the plane and r inside the cylinder; the contact points are its feet.
        let height = 6.0 - radius;
        let across = sqrt((10.0 - radius) * (10.0 - radius) - height * height);
        let on_plane = Vec2::new(across, 6.0);
        let on_cylinder = Vec2::new(across, height) * (10.0 / (10.0 - radius));
        // The width is met to the target of the corrector.
        assert!(
            ((on_plane - on_cylinder).length() - width).abs() <= pm_numerics::CORRECTOR_TARGET,
            "{radius}"
        );
        // The circle of the opening at the edge is only a measure of it on curved supports.
        assert!((radius - BallSize::radius_of_width(width, pm_numerics::acos(0.6))).abs() > 1e-3);
    }

    /// The two planes through the x axis whose normals turn by `opening`, with the centre in the material between them,
    /// and the edge along x: the front with the normal −y on the left, the right one turned from it towards z.
    fn wedge(opening: f64) -> ([BlendSupport; 2], Curve) {
        let front = plane(Vec3::ZERO, -Vec3::Y);
        let other = plane(Vec3::ZERO, Vec3::new(0.0, -cos(opening), sin(opening)));
        let supports = [front, other].map(|surface| support(&surface, NormalSide::Negative));
        (supports, Curve::Line(Line::new(Vec3::ZERO, Vec3::X)))
    }

    fn fold_from_edge(
        [left, right]: &[BlendSupport; 2],
        edge: &Curve,
        chord: EdgeChord,
    ) -> Result<Blended, BlendSurfaceError> {
        let section = Arc::new(BlendSection::EdgeChord(chord));
        Surface::fold(left, right, &section, edge, 0.0, 1.0, None, None).expect("the edge and its supports fold")
    }

    /// The failure of [`fold_from_edge`] where the supports hold no such chord: it leaves the chord open, which other
    /// faces of the body may hold.
    fn missing(ends_at_axis: Option<SupportSide>) -> Result<Blended, BlendSurfaceError> {
        let rejection = SectionRejection::Supports { ends_at_axis };
        Err(BlendSurfaceError::NoSection(SectionStop::unresolved(0.0, rejection)))
    }

    /// What a chamfer measured from its edge promises, asked of the contact points at places along the edge: each lies
    /// on its support and in the plane across the edge. Returns their distances from the point of the edge and the
    /// angles of the triangle of the three points in them, those of the last place; every place gives the same.
    fn measured_from_edge(chord: &Blended, supports: &[BlendSupport; 2], edge: &Curve) -> ([f64; 2], [f64; 2]) {
        let mut found: Option<([f64; 2], [f64; 2])> = None;
        for u in [0.0, 0.3, 1.0] {
            let (at, tangent) = (
                edge.eval(u),
                edge.derivative(u).normalized().expect("an edge with a direction"),
            );
            let contacts = [SupportSide::Left, SupportSide::Right].map(|side| chord.folded_contact_at(side, u));
            for (k, contact) in contacts.into_iter().enumerate() {
                let surface = supports[k].surface();
                let uv = surface
                    .uv_of(contact, Vec2::ZERO)
                    .expect("a place on an analytic surface");
                assert!(
                    surface.eval(uv.x, uv.y).dist(contact) < 1e-9,
                    "the contact point {k} off its support"
                );
                assert!(
                    (contact - at).dot(tangent).abs() < 1e-9,
                    "off the plane across the edge"
                );
            }
            let angle = |k: usize| {
                let (to_edge, to_other) = (at - contacts[k], contacts[1 - k] - contacts[k]);
                pm_numerics::atan2(to_edge.cross(to_other).length(), to_edge.dot(to_other))
            };
            let here = (contacts.map(|c| c.dist(at)), [angle(0), angle(1)]);
            if let Some(before) = found {
                assert!((before.0[0] - here.0[0]).abs() < 1e-9 && (before.0[1] - here.0[1]).abs() < 1e-9);
            }
            found = Some(here);
        }
        found.expect("measured at three places")
    }

    #[test]
    fn a_chord_from_the_edge_keeps_its_lengths_however_two_planes_open() {
        for degrees in [5.0, 35.0, 64.0, 90.0, 142.0, 165.0, 179.0f64] {
            let (supports, edge) = wedge(degrees.to_radians());
            // Also lengths so unlike that the feet of a centre would lie beyond the edge.
            for lengths in [[0.1, 0.07], [0.04, 0.1], [3.0, 2.1], [0.05, 5.0]] {
                let chord = fold_from_edge(&supports, &edge, EdgeChord::Lengths(lengths)).expect("both planes reach");
                assert!(matches!(chord.surface, Surface::Plane(_)));
                let (found, _) = measured_from_edge(&chord, &supports, &edge);
                assert!(
                    (found[0] - lengths[0]).abs() < 1e-9 && (found[1] - lengths[1]).abs() < 1e-9,
                    "{lengths:?} at {degrees}: {found:?}"
                );
                assert!((chord.size() - EdgeChord::Lengths(lengths).lever()).abs() < 1e-9);
                assert!(
                    chord.folded_centre_at(0.3).dist(edge.eval(0.3)) < 1e-12,
                    "measured from the edge"
                );
            }
        }
    }

    #[test]
    fn the_width_of_a_chord_between_two_planes_is_the_distance_of_its_contact_points() {
        let angle = 0.35;
        let chords = [
            EdgeChord::Lengths([0.7, 0.7]),
            EdgeChord::Lengths([0.1, 2.0]),
            EdgeChord::LengthAngle {
                side: SupportSide::Left,
                length: 1.5,
                angle,
            },
            EdgeChord::LengthAngle {
                side: SupportSide::Right,
                length: 0.2,
                angle,
            },
        ];
        for chord in chords {
            for degrees in [25.0, 90.0, 155.0f64] {
                let opening = degrees.to_radians();
                let (supports, edge) = wedge(opening);
                let folded = fold_from_edge(&supports, &edge, chord).expect("both contact points exist");
                let [left, right] =
                    [SupportSide::Left, SupportSide::Right].map(|side| folded.folded_contact_at(side, 0.5));
                let width = chord.width_at(opening).expect("both contact points exist");
                assert!(
                    (width - left.dist(right)).abs() < 1e-9,
                    "{chord:?} at {degrees}: {width}"
                );
            }
        }
        // Where the chord meets the other plane nowhere, it has no width.
        assert_eq!(chords[2].width_at(angle), None);
        assert_eq!(chords[3].width_at(0.5 * angle), None);
    }

    #[test]
    fn a_blend_knows_whether_it_is_measured_from_its_edge_and_its_supports_as_given() {
        let (supports, edge) = wedge(PI / 3.0);
        let [left, right] = &supports;
        let of = |section: BlendSection| {
            Surface::fold(left, right, &Arc::new(section), &edge, 0.0, 1.0, None, None)
                .expect("a line between two planes folds")
                .expect("every section fits between two planes")
        };
        let offsets = |a: f64, b: f64| BlendSection::Chamfer(Law::Constant(a), Law::Constant(b));
        let from_edge = of(BlendSection::EdgeChord(EdgeChord::Lengths([1.0, 2.0])));
        assert_eq!(from_edge.edge_chord(), Some(EdgeChord::Lengths([1.0, 2.0])));
        for section in [
            offsets(1.0, 1.0),
            offsets(1.0, 1.5),
            BlendSection::circular(Law::Constant(1.0)),
        ] {
            let blend = of(section);
            assert_eq!(blend.edge_chord(), None);
            for (side, given) in [(SupportSide::Left, left), (SupportSide::Right, right)] {
                assert_eq!(blend.support_surface(side), given.surface());
                assert_eq!(from_edge.support_surface(side), given.surface());
            }
        }
    }

    #[test]
    fn a_chord_from_the_edge_is_the_chamfer_of_the_offsets_that_its_lengths_give_at_one_opening() {
        for degrees in [40.0, 90.0, 120.0f64] {
            let opening = degrees.to_radians();
            let ([left, right], edge) = wedge(opening);
            let (lengths, turned) = ([1.0, 1.4], cos(opening));
            // The centre over two contact points at the lengths a and b of two planes: (b + a · cos θ) / sin θ above
            // the first of them.
            let offsets =
                [lengths[1] + lengths[0] * turned, lengths[0] + lengths[1] * turned].map(|x| x / sin(opening));
            let by_offsets = Surface::fold(
                &left,
                &right,
                &chamfer(offsets[0], offsets[1]),
                &edge,
                0.0,
                1.0,
                None,
                None,
            )
            .expect("a line between two planes folds")
            .expect("both offsets are positive");
            let from_edge = fold_from_edge(&[left, right], &edge, EdgeChord::Lengths(lengths)).expect("it folds");
            for (a, b) in from_edge.contact_ref.iter().zip(&by_offsets.contact_ref) {
                assert!(a.position.dist(b.position) < 1e-9 && (a.v - b.v).abs() < 1e-9);
            }
            // The outer side of both is the same, away from a centre and towards the edge.
            assert_eq!(from_edge.normal_reversed, by_offsets.normal_reversed);
            assert!(from_edge.beyond_section(Vec3::ZERO, 0.0, from_edge.folded_centre_at(0.0), Vec3::ZERO) > 0.0);
        }
    }

    #[test]
    fn a_length_and_an_angle_keep_both_however_two_planes_open_until_the_chord_misses_the_other() {
        let angle = 20.0f64.to_radians();
        for side in [SupportSide::Left, SupportSide::Right] {
            let chord = EdgeChord::LengthAngle {
                side,
                length: 0.3,
                angle,
            };
            for degrees in [25.0, 60.0, 90.0, 130.0, 170.0f64] {
                let (supports, edge) = wedge(degrees.to_radians());
                let folded = fold_from_edge(&supports, &edge, chord).expect("the chord meets the other plane");
                let (lengths, angles) = measured_from_edge(&folded, &supports, &edge);
                let k = side.index();
                assert!(
                    (lengths[k] - 0.3).abs() < 1e-9 && (angles[k] - angle).abs() < 1e-9,
                    "{degrees}"
                );
                let expected = chord.lengths_at(degrees.to_radians()).expect("as the fold");
                assert!(
                    (lengths[1 - k] - expected[1 - k]).abs() < 1e-9,
                    "{degrees}: {lengths:?}"
                );
            }
            // At an opening of the angle the chord runs along the other plane, below it away from it.
            for degrees in [20.0, 12.0f64] {
                let (supports, edge) = wedge(degrees.to_radians());
                assert!(chord.lengths_at(degrees.to_radians()).is_none());
                assert_eq!(fold_from_edge(&supports, &edge, chord), missing(None));
            }
        }
    }

    #[test]
    fn a_chord_cuts_its_edge_off_only_where_the_edge_lies_beyond_it_by_more_than_the_resolution() {
        // The upper front edge of a block along x: the front runs down from it, the top runs back.
        let edge = (Vec3::new(1.0, 2.0, 3.0), Vec3::X * 4.0);
        let at = |back: f64, up: f64| edge.0 + Vec3::new(0.0, back, up);
        assert!(EdgeChord::cuts_off([at(0.0, -1.0), at(2.0, 0.0)], edge));
        // The contact points have passed each other.
        assert!(!EdgeChord::cuts_off([at(2.0, 0.0), at(0.0, -1.0)], edge));
        // Through the edge, within half the resolution of it, and below it by twice the resolution.
        for (below, off) in [(0.0, false), (0.5, false), (2.0, true)] {
            let below = -below * LINEAR_RESOLUTION;
            assert_eq!(EdgeChord::cuts_off([at(-1.0, below), at(1.0, below)], edge), off);
        }
        // Over it.
        assert!(!EdgeChord::cuts_off([at(-1.0, 1.0), at(1.0, 1.0)], edge));
        // One contact point, or an edge without a direction.
        assert!(!EdgeChord::cuts_off([at(0.0, -1.0), at(0.0, -1.0)], edge));
        assert!(!EdgeChord::cuts_off(
            [at(0.0, -1.0), at(2.0, 0.0)],
            (edge.0, Vec3::ZERO)
        ));
    }

    #[test]
    fn a_chord_from_the_edge_reaches_its_lengths_on_curved_supports_as_far_as_they_go() {
        // A cylinder of radius 10 about the x axis cut by the plane z = 6, the material below it and inside: the edge
        // runs along x through (0, 8, 6).
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"),
            10.0,
        ));
        let top = plane(Vec3::new(0.0, 0.0, 6.0), Vec3::Z);
        let supports = [top, cylinder].map(|surface| support(&surface, NormalSide::Negative));
        let edge = Curve::Line(Line::new(Vec3::new(0.0, 8.0, 6.0), Vec3::X));
        for lengths in [[0.2, 0.5], [3.0, 6.0], [1.0, 19.0]] {
            let chord = fold_from_edge(&supports, &edge, EdgeChord::Lengths(lengths)).expect("both supports reach");
            let (found, _) = measured_from_edge(&chord, &supports, &edge);
            assert!((found[0] - lengths[0]).abs() < 1e-9 && (found[1] - lengths[1]).abs() < 1e-9);
        }
        let angle = 0.4;
        for side in [SupportSide::Left, SupportSide::Right] {
            let chord = EdgeChord::LengthAngle {
                side,
                length: 2.5,
                angle,
            };
            let folded = fold_from_edge(&supports, &edge, chord).expect("the chord meets the other support");
            let (lengths, angles) = measured_from_edge(&folded, &supports, &edge);
            let k = side.index();
            assert!(
                (lengths[k] - 2.5).abs() < 1e-9 && (angles[k] - angle).abs() < 1e-9,
                "{side:?}"
            );
        }
        // No point of the cylinder lies farther from the edge than its diameter.
        assert_eq!(
            fold_from_edge(&supports, &edge, EdgeChord::Lengths([1.0, 20.5])),
            missing(None)
        );
    }

    #[test]
    fn a_chord_from_beyond_a_round_face_meets_it_where_the_way_from_the_edge_comes_first() {
        // A rod of radius 4 about z out of which a bore of radius 6.5 about a parallel axis takes a bite. Their circles
        // meet in two edges, 4.11 apart, so a contact point 4.5 from the one on the bore lies beyond the other, outside
        // the rod: a chord from there passes the rod next to that other edge first and leaves it again on the way from
        // the edge, at the contact point.
        let (rod, bore) = (Vec3::ZERO, Vec3::new(-9.6, 0.0, 0.0));
        let cylinder = |axis: Vec3, radius: f64| {
            let frame = Frame::new(axis, Vec3::Z, Vec3::X).expect("a frame");
            Surface::Cylinder(Cylinder::new(frame, radius))
        };
        let x = (4.0 * 4.0 - 6.5 * 6.5 + 9.6 * 9.6) / (2.0 * -9.6);
        let upper = Vec3::new(x, sqrt(16.0 - x * x), 0.0);
        assert!((2.0 * upper.y - 4.11).abs() < 0.01);
        // Along the edge, seen from within the rod, the bore lies on the left and the wall of the rod on the right.
        let supports = [
            support(&cylinder(bore, 6.5), NormalSide::Positive),
            support(&cylinder(rod, 4.0), NormalSide::Negative),
        ];
        let edge = Curve::Line(Line::new(upper, Vec3::Z));
        for (length, degrees) in [(4.5, 30.0f64), (4.5, 10.0), (3.0, 30.0)] {
            let chord = EdgeChord::LengthAngle {
                side: SupportSide::Left,
                length,
                angle: degrees.to_radians(),
            };
            let folded = fold_from_edge(&supports, &edge, chord).expect("the chord meets the wall of the rod");
            let (lengths, angles) = measured_from_edge(&folded, &supports, &edge);
            assert!((lengths[0] - length).abs() < 1e-9 && (angles[0] - degrees.to_radians()).abs() < 1e-9);
            // The other contact point lies above the edge, on the side to which the wall of the rod runs from it.
            let contact = folded.folded_contact_at(SupportSide::Right, 0.0);
            assert!(contact.y > upper.y, "{length} at {degrees}: {contact:?}");
        }
    }

    #[test]
    fn a_support_that_bends_across_the_other_before_its_length_leaves_no_chord() {
        // A rod of radius 1 about the x axis with the edge on its top, and a wall that enters it there at 60° to the
        // rod: it leaves the rod again 2 · sin 60° = 1.73 from the edge.
        let rod = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"),
            1.0,
        ));
        let inner = PI / 3.0;
        let wall = plane(Vec3::Z, -Vec3::new(0.0, sin(inner), cos(inner)));
        let supports = [wall, rod].map(|surface| support(&surface, NormalSide::Negative));
        let edge = Curve::Line(Line::new(Vec3::Z, Vec3::X));
        let of = |on_rod| fold_from_edge(&supports, &edge, EdgeChord::Lengths([0.5, on_rod]));
        assert!(of(1.5).is_ok());
        assert_eq!(of(1.9), missing(None));
    }

    #[test]
    fn a_chord_from_the_rim_of_a_rod_is_the_cone_through_both_lengths() {
        let (mantle, top, rim) = rod(5.0);
        // Along the circle the mantle, below the rim, lies on the left and the top on the right.
        let supports = [mantle, top].map(|surface| support(&surface, NormalSide::Negative));
        let chord = fold_from_edge(&supports, &rim, EdgeChord::Lengths([1.0, 2.0])).expect("a rim folds");
        assert!(matches!(chord.surface, Surface::Cone(_)));
        let (found, _) = measured_from_edge(&chord, &supports, &rim);
        assert!((found[0] - 1.0).abs() < 1e-9 && (found[1] - 2.0).abs() < 1e-9);
        // As far as the axis on the top: the cone has its apex there, and the band ends in it without a fold.
        let to_axis = fold_from_edge(&supports, &rim, EdgeChord::Lengths([1.0, 5.0])).expect("the pole of a cone");
        assert_eq!(
            to_axis.touch(SupportSide::Right),
            Some(Touch::Point(Vec3::new(0.0, 0.0, 3.0)))
        );
        assert_eq!((to_axis.apex(), to_axis.folded_band_folds(0.0)), (None, None));
    }

    #[test]
    fn a_chord_beyond_the_axis_of_its_rim_is_a_cone_whose_band_folds_from_its_apex_on() {
        // The rim of a rod of radius 5, 1 down its mantle and farther than 5 on its top: the contact point there lies
        // beyond the axis, the middle of the chord on this side of it (5.5), on it (10) and beyond it (14). Along the
        // circle the top lies on the right, against it on the left.
        let radius = 5.0;
        let (mantle, top, rim) = rod(radius);
        let back = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 3.0), -Vec3::Z, Vec3::X).expect("a frame"),
            radius,
        ));
        for on_top in [5.5, 10.0, 14.0] {
            for (edge, side) in [(&rim, SupportSide::Right), (&back, SupportSide::Left)] {
                let (surfaces, lengths) = match side {
                    SupportSide::Right => ([&mantle, &top], [1.0, on_top]),
                    SupportSide::Left => ([&top, &mantle], [on_top, 1.0]),
                };
                let supports = surfaces.map(|surface| support(surface, NormalSide::Negative));
                let chord = fold_from_edge(&supports, edge, EdgeChord::Lengths(lengths)).expect("the top goes on");
                assert!(matches!(chord.surface, Surface::Cone(_)));
                let (found, _) = measured_from_edge(&chord, &supports, edge);
                assert!((found[0] - lengths[0]).abs() < 1e-9 && (found[1] - lengths[1]).abs() < 1e-9);
                // The chord rises by 1 over `on_top`, by 5 / `on_top` of it as far as the axis.
                let apex = chord.apex().expect("the chord crosses the axis once");
                let tip = Vec3::new(0.0, 0.0, 2.0 + radius / on_top);
                assert_eq!(apex.side, side);
                assert!(apex.position.dist(tip) < 1e-12, "{:?}", apex.position);
                assert!((apex.beyond - (on_top - radius)).abs() < 1e-12);
                assert_eq!(chord.folded_band_folds(0.7), Some(0.7));
                // The places on the surface are those of the chord from the contact point on the mantle to the apex,
                // with one normal along it, away from the material left.
                let near = side.other();
                let v_near = chord.contact_ref[near.index()].v;
                let (lo, hi) = chord.section_range();
                assert!(lo <= v_near && v_near <= hi && lo <= apex.v && apex.v <= hi);
                for u in [0.0, 1.0, 4.0] {
                    let from = chord.folded_contact_at(near, u);
                    let facing = chord.on_surface(u, v_near);
                    let normal = chord.surface.normal(facing.x, facing.y);
                    for share in [0.0, 0.25, 0.9, 1.0] {
                        let at = chord.on_surface(u, v_near + (apex.v - v_near) * share);
                        let p = chord.surface.eval(at.x, at.y);
                        assert!(
                            p.dist(from + (tip - from) * share) < 1e-12,
                            "{share} of the way at {u}: {p:?}"
                        );
                        assert!(chord.surface.normal(at.x, at.y).dist(normal) < 1e-12);
                    }
                    let outward = if chord.normal_reversed { -normal } else { normal };
                    assert!(outward.dot(edge.eval(u) - from) > 0.0, "towards the edge");
                }
            }
        }
    }

    #[test]
    fn a_chord_wholly_beyond_the_axis_and_one_across_it_have_no_apex_and_are_not_supported() {
        // A cap of a sphere of radius 5 around its pole, the edge at half a radian from it.
        let (radius, at_edge) = (5.0, 0.5);
        let sphere = Surface::Sphere(Sphere::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            radius,
        ));
        let on_sphere = |angle: f64| Vec3::new(sin(angle), 0.0, cos(angle)) * radius;
        let edge_point = on_sphere(at_edge);
        let edge = Curve::Circle(Circle::new(
            Frame::new(Vec3::Z * edge_point.z, Vec3::Z, Vec3::X).expect("a frame"),
            edge_point.x,
        ));
        // The disk that closes the cap below, on the left along the circle, the cap on the right: both contact points
        // lie 0.1 beyond the axis and more.
        let disk = plane(Vec3::Z * edge_point.z, -Vec3::Z);
        let below = [&disk, &sphere].map(|surface| support(surface, NormalSide::Negative));
        let far = edge_point.x + 0.1;
        assert_eq!(
            fold_from_edge(&below, &edge, EdgeChord::Lengths([far, far])),
            Err(BlendSurfaceError::Unsupported)
        );
        // The rod that stands on the cap within the circle: a contact point on its wall as high as the one on the cap
        // 0.2 beyond the pole.
        let rod = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            edge_point.x,
        ));
        let above = [
            support(&sphere, NormalSide::Positive),
            support(&rod, NormalSide::Negative),
        ];
        let beyond = on_sphere(-0.2);
        let lengths = [beyond.dist(edge_point), beyond.z - edge_point.z];
        assert_eq!(
            fold_from_edge(&above, &edge, EdgeChord::Lengths(lengths)),
            Err(BlendSurfaceError::Unsupported)
        );
        // A little higher on the wall the chord is a cone, whose apex lies on the axis within the rod.
        let higher = [lengths[0], lengths[1] + 0.3];
        let chord = fold_from_edge(&above, &edge, EdgeChord::Lengths(higher)).expect("the cap goes on over its pole");
        let apex = chord.apex().expect("the chord crosses the axis once");
        assert_eq!(apex.side, SupportSide::Left);
        assert!((apex.beyond - radius * sin(0.2)).abs() < 1e-12);
    }

    #[test]
    fn a_support_that_ends_at_the_axis_before_its_length_leaves_no_chord() {
        // The rim of a cone of radius 3 and height 4 on a rod: 5 from the rim to the tip.
        let (mantle, _, rim) = rod(3.0);
        let cone = Surface::Cone(Cone::new(
            Frame::new(Vec3::Z * 3.0, -Vec3::Z, Vec3::X).expect("a frame"),
            3.0,
            pm_numerics::atan2(3.0, 4.0),
        ));
        let supports = [&mantle, &cone].map(|surface| support(surface, NormalSide::Negative));
        let of = |on_cone: f64| fold_from_edge(&supports, &rim, EdgeChord::Lengths([1.0, on_cone]));
        assert!(of(4.5).is_ok());
        assert_eq!(of(5.5), missing(Some(SupportSide::Right)));
    }

    #[test]
    fn a_section_measured_from_the_edge_is_a_constant_chord_without_a_ball() {
        let lengths = BlendSection::EdgeChord(EdgeChord::Lengths([2.0, 0.5]));
        let angle = BlendSection::EdgeChord(EdgeChord::LengthAngle {
            side: SupportSide::Right,
            length: 2.0,
            angle: PI / 6.0,
        });
        for section in [&lengths, &angle] {
            assert!(section.is_chord() && section.is_constant() && !section.contacts_tangential());
            assert!(!section.is_ball_arc() && !section.shrinks_where_tangent() && !section.has_contacts_of_a_ball());
            assert_eq!(section.laws(), [None, None]);
            assert!(section.ball_size().is_none() && section.ball_curve().is_none() && section.ball_radius().is_none());
            assert_eq!((section.constant_offsets(), section.constant_size()), (None, None));
            assert_eq!((&section.at(0.3), section.max_size()), (section, 2.0));
            assert_eq!(&section.with_ball_radius(1.0), section);
        }
        assert_eq!(lengths.min_size(), 0.5);
        assert!((angle.min_size() - 1.0).abs() < 1e-12);
        let shared = Arc::new(angle);
        assert!(Arc::ptr_eq(&BlendSection::similar(&shared, 1.0, false), &shared));
        assert!(Arc::ptr_eq(&BlendSection::restricted(&shared, 0.2, 0.7), &shared));
        let mirrored = BlendSection::similar(&shared, 3.0, true);
        assert_eq!(
            mirrored.edge_chord(),
            Some(EdgeChord::LengthAngle {
                side: SupportSide::Left,
                length: 6.0,
                angle: PI / 6.0,
            })
        );
        assert_eq!(
            BlendSection::swapped(&Arc::new(lengths)).edge_chord(),
            Some(EdgeChord::Lengths([0.5, 2.0]))
        );
    }

    /// The course of a run 1 at the start, 4 at the middle and 2 at the end, smooth.
    fn run_course() -> Arc<crate::RunCourse> {
        Arc::new(crate::RunCourse::new(
            vec![
                Sample { at: 0.0, value: 1.0 },
                Sample { at: 0.5, value: 4.0 },
                Sample { at: 1.0, value: 2.0 },
            ],
            crate::Transition::Smooth,
            false,
        ))
    }

    #[test]
    fn the_polynomial_of_a_part_of_a_run_is_the_part_at_every_place() {
        // The part from a quarter to the middle and the same part read backwards: the polynomial of the stretch over
        // its share of the stretch gives the value of the record at every place and is no part of a run.
        let course = run_course();
        for (f0, f1) in [(0.25, 0.5), (0.5, 0.25), (0.5, 0.9)] {
            let recorded = crate::RunCourse::part(&course, f0, f1);
            let built = recorded.polynomial();
            assert!(built.of_run().is_none() && recorded.of_run().is_some());
            for t in [0.0, 0.3, 0.7, 1.0] {
                assert!((built.at(t) - recorded.at(t)).abs() < 1e-12, "{f0} {f1} at {t}");
                assert!(
                    (built.derivative(t) - recorded.derivative(t)).abs() < 1e-9,
                    "{f0} {f1} at {t}"
                );
            }
        }
        // Any other law is its own polynomial.
        let linear = Law::Linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 });
        assert_eq!(linear.polynomial(), linear);
        assert!(linear.of_run().is_none());
    }

    #[test]
    fn a_section_records_a_run_where_a_course_is_part_of_one() {
        let course = run_course();
        let part = crate::RunCourse::part(&course, 0.0, 0.5);
        let circle = Arc::new(BlendSection::circular(part.clone()));
        assert!(matches!(circle.laws(), [Some(size), None] if *size == part));
        assert!(circle.records_a_run());
        let conic = BlendSection::conic(Law::Constant(3.0), part.clone());
        assert!(matches!(conic.laws(), [Some(Law::Constant(_)), Some(rho)] if *rho == part));
        assert!(conic.records_a_run());
        let chamfer = BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(2.0));
        assert!(!chamfer.records_a_run());

        // Built: the polynomial of the part, the same values; held: the largest value of the course, 4.
        let built = BlendSection::polynomial(&circle);
        assert!(!built.records_a_run());
        assert!((built.max_size() - circle.max_size()).abs() < 1e-12);
        let held = circle.with_runs_held();
        assert!(held.is_constant());
        assert_eq!(held.max_size(), 4.0);
        // A section without a run is shared as it is, and held as it is.
        let plain = Arc::new(BlendSection::circular(Law::Constant(2.0)));
        assert!(Arc::ptr_eq(&BlendSection::polynomial(&plain), &plain));
        assert_eq!(plain.with_runs_held(), *plain);
        // The record is restricted as a part of a run, not shared as constant even where its stretch is constant.
        let flat = Arc::new(crate::RunCourse::new(
            vec![Sample { at: 0.0, value: 2.0 }, Sample { at: 1.0, value: 2.0 }],
            crate::Transition::Straight,
            false,
        ));
        let constant_part = Arc::new(BlendSection::circular(crate::RunCourse::part(&flat, 0.0, 1.0)));
        assert!(constant_part.is_constant());
        assert!(!Arc::ptr_eq(
            &BlendSection::restricted(&constant_part, 0.0, 0.5),
            &constant_part
        ));
    }
}
