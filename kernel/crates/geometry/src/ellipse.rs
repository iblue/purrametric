//! The ellipse in space: C(t) = o + a·cos t·x + b·sin t·y.

use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_numerics::{
    Box3, InnerProductSpace, Range, SolveError, Transform, UpperBound, Vec3, atan2, compare_exact, cos_sin_derivative,
    larger_exact, sin_cos, smaller_exact, sqrt,
};

use crate::analytic_box::{box3, conic_box};
use crate::curve::Curve;
use crate::derivatives::CurveDerivatives;
use crate::domain::CurveDomain;
use crate::eval::CurveEval;
use crate::frame::Frame;
use crate::normal_cone::NormalCone;
use crate::periodic::{angle_span_at, angle_spans, representative_up_to};
use crate::wave::Wave;

/// The tangent cone of the conic o + a·cos t·x + b·sin t·y over [t0, t1], for ellipse and circle. The angle ψ(t) =
/// atan2(b·cos t, −a·sin t) of the tangent in the plane of the frame grows monotonically with t and by exactly π over
/// half a period; the cone has the tangent at the middle angle as axis and half the turn as half angle. From a width of
/// π on, the axis z with the half angle π/2, because every tangent lies in the plane. Grown by the angular resolution.
pub(crate) fn conic_tangent_cone(frame: &Frame, a: f64, b: f64, t0: f64, t1: f64) -> NormalCone {
    if compare_exact(
        t1 - t0,
        PI,
        "a width of a range of angles as computed: the wide cone holds for every width, the narrow one below half a \
         period, so the threshold decides only which bound is taken",
    ) != Ordering::Less
    {
        return NormalCone::rounded(frame.z(), FRAC_PI_2);
    }
    let psi = |t: f64| {
        let (s, c) = sin_cos(t);
        atan2(b * c, -a * s)
    };
    let psi0 = psi(t0);
    let turn = representative_up_to(psi(t1) - psi0, PI, TAU);
    // The turn over less than half a period lies in [0, π); a negative value is rounding of a tiny range.
    let turn = larger_exact(turn, 0.0, "a turn of rounding below 0 is none; a tie changes nothing");
    NormalCone::rounded(frame.radial(psi0 + turn / 2.0), turn / 2.0)
}

/// The largest speed |C′| of the conic o + a·cos t·x + b·sin t·y over [t0, t1], for ellipse and circle: with x ⊥ y
/// unit vectors |C′|² = a²·sin² t + b²·cos² t = b² + (a² − b²)·sin² t, largest where |sin t| is, at an end of the range
/// or at a quarter period inside it ([`Wave::range`] of sin t). Exact up to rounding; a circle (a = b) gives its radius
/// for every range.
///
/// # Preconditions
/// a ≥ b > 0; t0 ≤ t1.
///
/// # Cost
/// O(1): two evaluations of sine and cosine.
pub(crate) fn conic_speed(a: f64, b: f64, t0: f64, t1: f64) -> f64 {
    let s = Wave::new(0.0, 0.0, 1.0).range(t0, t1).largest_magnitude();
    sqrt(b * b + (a * a - b * b) * (s * s))
}

/// [`conic_speed`] rounded up: √(b² + (a² − b²) · s²) on ranges rounded outward, with s the largest |sin t| of the
/// enclosure of the range ([`Wave::range`]).
///
/// # Preconditions
/// a ≥ b > 0; t0 ≤ t1.
///
/// # Cost
/// O(1): two evaluations of sine and cosine.
pub(crate) fn conic_speed_bound(a: f64, b: f64, t0: f64, t1: f64) -> UpperBound {
    let s = Range::point(Wave::new(0.0, 0.0, 1.0).enclosure(t0, t1).largest_magnitude());
    let (a, b) = (Range::point(a), Range::point(b));
    let square = b.times(b).plus(a.times(a).minus(b.times(b)).times(s.times(s)));
    UpperBound::new(square.root().hi())
}

/// The ellipse around the origin of `frame` with the semi-axis `major` a along x and `minor` b along y. Periodic with
/// 2π.
///
/// Invariant: a ≥ b > 0, both finite; the frame is right-handed, so the ellipse runs counterclockwise about its z axis.
/// Established by [`Ellipse::new`].
///
/// # Cost
/// 120 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse {
    frame: Frame,
    major: f64,
    minor: f64,
}

impl Ellipse {
    /// The ellipse about the origin of `frame` in the plane of its x and y axes with the semi-axes `major` along x
    /// and `minor` along y, C(t) = o + a·cos t·x + b·sin t·y. A mirrored frame is taken right-handed
    /// ([`Frame::right_handed`]): the same points at the same parameters.
    ///
    /// # Parameters
    /// - `frame`: the centre and the directions x and y of the semi-axes; its z axis is the axis the ellipse runs
    ///   counterclockwise about, or that axis turned around if the frame is mirrored.
    /// - `major`: the semi-axis a along x, in model units.
    /// - `minor`: the semi-axis b along y, in model units.
    ///
    /// # Returns
    /// The ellipse, with a right-handed frame.
    ///
    /// # Preconditions
    /// `major` ≥ `minor` > 0, both finite.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurveEval, Ellipse, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// let ellipse = Ellipse::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 3.0, 1.0);
    /// assert_eq!(ellipse.eval(0.0), Vec3::new(3.0, 0.0, 0.0));
    /// assert!(ellipse.eval(std::f64::consts::FRAC_PI_2).dist(Vec3::new(0.0, 1.0, 0.0)) < 1e-12);
    /// ```
    pub fn new(frame: Frame, major: f64, minor: f64) -> Ellipse {
        assert!(
            compare_exact(major, minor, "semi-axes as given, checked as the invariant of the type") != Ordering::Less
                && compare_exact(minor, 0.0, "a semi-axis as given, checked as the invariant of the type")
                    == Ordering::Greater
                && major.is_finite(),
            "the semi-axes of an ellipse satisfy major >= minor > 0, got {major} and {minor}"
        );
        Ellipse {
            frame: frame.right_handed(),
            major,
            minor,
        }
    }

    /// The frame: origin in the centre, x along the major axis, z the normal of the plane.
    pub fn frame(&self) -> &Frame {
        &self.frame
    }

    /// The semi-axis a along x.
    pub fn major(&self) -> f64 {
        self.major
    }

    /// The semi-axis b along y.
    pub fn minor(&self) -> f64 {
        self.minor
    }

    /// The ellipse C(t) = `centre` + p · cos t + r · sin t of the two conjugate semi-diameters p and r, e.g. the image
    /// of a circle under an affine map. Its major axis lies at the angle t₀ with tan 2t₀ = 2 p · r / (|p|² − |r|²),
    /// where |C − centre| is largest, so C(t) is the point of the ellipse at t − t₀.
    ///
    /// # Returns
    /// The ellipse and the shift −t₀ of the parameter: the point at t above is the point of the ellipse at t − t₀.
    ///
    /// # Preconditions
    /// p and r are not parallel (p × r ≠ 0).
    ///
    /// # Cost
    /// O(1): an arc tangent, a sine and a cosine, two square roots.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CurveEval, Ellipse};
    /// use pm_numerics::{Vec3, sin_cos};
    ///
    /// // Conjugate semi-diameters of the ellipse with a = 2 along x and b = 1 along y, at the angles 0.3 and
    /// // 0.3 + π/2.
    /// let (s, c) = sin_cos(0.3);
    /// let (p, r) = (Vec3::new(2.0 * c, s, 0.0), Vec3::new(-2.0 * s, c, 0.0));
    /// let (ellipse, shift) = Ellipse::from_conjugate_diameters(Vec3::ZERO, p, r);
    /// assert!((ellipse.major() - 2.0).abs() < 1e-12 && (ellipse.minor() - 1.0).abs() < 1e-12);
    /// let (st, ct) = sin_cos(1.1);
    /// assert!(ellipse.eval(1.1 + shift).dist(p * ct + r * st) < 1e-12);
    /// ```
    pub fn from_conjugate_diameters(centre: Vec3, p: Vec3, r: Vec3) -> (Ellipse, f64) {
        let normal = p.cross(r);
        assert!(
            normal.normalized().is_some(),
            "the conjugate semi-diameters of an ellipse are not parallel, got {p:?} and {r:?}"
        );
        let axes = PrincipalAxes::of(p, r);
        let frame = Frame::new(centre, normal, axes.major).expect("the major axis lies in the plane of the ellipse");
        (Ellipse::new(frame, axes.a, axes.b), axes.shift)
    }
}

/// The principal axes of the ellipse C(t) = centre + p · cos t + r · sin t of two conjugate semi-diameters p and r, in
/// the plane or in space: the major axis at the angle t₀ with tan 2t₀ = 2 p · r / (|p|² − |r|²), where |C − centre| is
/// largest, and the minor axis a quarter turn on, so that C(t) is the point at t − t₀ of the ellipse along them.
///
/// Invariant: `major` and `minor` are perpendicular, of the lengths `a` ≥ `b`, and C(t) = centre + major · cos(t +
/// shift) + minor · sin(t + shift). Established by [`PrincipalAxes::of`].
pub(crate) struct PrincipalAxes<V> {
    /// The semi-axis at the largest distance, as a vector.
    pub(crate) major: V,
    /// The semi-axis a quarter turn on, as a vector.
    pub(crate) minor: V,
    /// The semi-axis a = |major|.
    pub(crate) a: f64,
    /// The semi-axis b = |minor|.
    pub(crate) b: f64,
    /// The shift −t₀ of the parameter.
    pub(crate) shift: f64,
}

impl<V: InnerProductSpace> PrincipalAxes<V> {
    /// The principal axes of the conjugate semi-diameters `p` and `r`.
    ///
    /// # Preconditions
    /// p and r are not parallel.
    pub(crate) fn of(p: V, r: V) -> PrincipalAxes<V> {
        let t0 = atan2(2.0 * p.dot(r), p.dot(p) - r.dot(r)) / 2.0;
        let (s, c) = sin_cos(t0);
        let (major, minor) = (p * c + r * s, r * c - p * s);
        let (a, b) = (sqrt(major.dot(major)), sqrt(minor.dot(minor)));
        PrincipalAxes {
            major,
            minor,
            a: larger_exact(
                a,
                b,
                "the semi-axes at the extremes of the distance, apart unless the ellipse is round, where a tie of \
                      rounding changes nothing",
            ),
            b: smaller_exact(
                a,
                b,
                "the semi-axes at the extremes of the distance, apart unless the ellipse is round, where a tie of \
                      rounding changes nothing",
            ),
            shift: -t0,
        }
    }
}

impl CurveEval for Ellipse {
    fn eval(&self, t: f64) -> Vec3 {
        let (s, c) = sin_cos(t);
        self.frame.origin() + self.frame.x() * (self.major * c) + self.frame.y() * (self.minor * s)
    }

    /// C^(k) = a·cos^(k)(t)·x + b·sin^(k)(t)·y.
    fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        let mut d = CurveDerivatives::new(order);
        d.set(0, self.eval(t));
        for k in 1..=order {
            let (c, s) = cos_sin_derivative(t, k);
            d.set(k, self.frame.x() * (self.major * c) + self.frame.y() * (self.minor * s));
        }
        d
    }

    fn period(&self) -> Option<f64> {
        Some(TAU)
    }

    fn tangent_cone(&self, t0: f64, t1: f64) -> NormalCone {
        conic_tangent_cone(&self.frame, self.major, self.minor, t0, t1)
    }

    /// The tangent cone, a closed form.
    fn hull_tangent_cone(&self, t0: f64, t1: f64) -> NormalCone {
        self.tangent_cone(t0, t1)
    }

    /// √(b² + (a² − b²)·max sin² t) over the range ([`conic_speed`]).
    fn derivative_bound(&self, t0: f64, t1: f64) -> Option<f64> {
        Some(conic_speed(self.major, self.minor, t0, t1))
    }

    /// The speed bound rounded up ([`conic_speed_bound`]), then the major semi-axis: C⁽ᵏ⁾ = a · cos⁽ᵏ⁾ t · x + b ·
    /// sin⁽ᵏ⁾ t · y, whose length √(a² cos² + b² sin²) of a shifted angle is at most a.
    fn derivative_bounds_to_fourth(&self, t0: f64, t1: f64) -> Option<[UpperBound; 4]> {
        let a = UpperBound::new(self.major);
        Some([conic_speed_bound(self.major, self.minor, t0, t1), a, a, a])
    }

    /// C′ = −a · sin t · x + b · cos t · y, the arc cos t · by + sin t · (−ax) about the origin: exact ranges per
    /// coordinate.
    fn derivative_box(&self, t0: f64, t1: f64) -> Box3 {
        let f = &self.frame;
        box3(conic_box(Vec3::ZERO, f.y() * self.minor, f.x() * -self.major, t0, t1))
    }

    /// Periodic.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        CurveDomain::unlimited(t0, t1)
    }

    /// Exact from the extremes per axis k of space at t = atan2(b·y_k, a·x_k) and t + π.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box3 {
        let f = &self.frame;
        box3(conic_box(f.origin(), f.x() * self.major, f.y() * self.minor, t0, t1))
    }

    /// Exact from the extremes of the arc along d: d · C(t) = d · c + a (d · x) cos t + b (d · y) sin t.
    fn extent_along(&self, t0: f64, t1: f64, d: Vec3) -> (f64, f64) {
        let f = &self.frame;
        conic_box(
            [f.origin().dot(d)],
            [f.x().dot(d) * self.major],
            [f.y().dot(d) * self.minor],
            t0,
            t1,
        )[0]
        .ends()
    }

    /// Quarters of the period.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        angle_spans(t0, t1)
    }

    /// A quarter period.
    fn span_at(&self, t: f64) -> (f64, f64) {
        angle_span_at(t)
    }

    /// The quadrature of √(a²·sin² t + b²·cos² t) per span.
    ///
    /// # Cost
    /// 15 evaluations per subinterval of the quadrature, a few subintervals per span.
    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        self.quadrature_length(t0, t1)
    }

    /// The angle.
    fn parameter_is_length(&self) -> bool {
        false
    }

    /// The frame moved, the semi-axes times the factor of `t`.
    fn similar(&self, t: &Transform) -> Option<Curve> {
        let k = t.length_factor();
        Some(Curve::Ellipse(Ellipse::new(
            self.frame.transformed(t),
            self.major * k,
            self.minor * k,
        )))
    }

    /// Unbounded: an ellipse is evaluated everywhere.
    fn held_range(&self) -> Option<Range> {
        Some(Range::new(f64::NEG_INFINITY, f64::INFINITY))
    }

    /// Always: the curve is evaluated everywhere.
    fn evaluated_at(&self, _t: f64) -> bool {
        true
    }
}

/// The circumference of an ellipse after Ramanujan's second approximation, for the test of the quadrature.
#[cfg(test)]
fn ramanujan(a: f64, b: f64) -> f64 {
    use pm_numerics::sqrt;
    let h = (a - b) * (a - b) / ((a + b) * (a + b));
    PI * (a + b) * (1.0 + 3.0 * h / (10.0 + sqrt(4.0 - 3.0 * h)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::*;

    fn ellipse() -> Ellipse {
        Ellipse::new(
            Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel"),
            3.0,
            1.2,
        )
    }

    #[test]
    fn derivatives_box_and_cone() {
        check_curve_derivatives(&ellipse(), 0.7);
        check_curve_derivatives(&ellipse(), 4.0);
        for (t0, t1) in [(0.1, 0.4), (-1.0, 2.0), (2.5, 2.5 + PI - 1e-3), (0.0, 7.0)] {
            check_curve_bounds(&ellipse(), t0, t1);
        }
    }

    #[test]
    fn the_derivative_box_holds_the_derivatives_and_is_that_of_the_circle_with_equal_axes() {
        for (t0, t1) in [(0.1, 0.4), (-1.0, 2.0), (2.5, 2.5 + PI - 1e-3), (0.0, 7.0)] {
            check_curve_derivative_box(&ellipse(), t0, t1);
            // The special case against the general one: a circle is the ellipse with a = b.
            let circle = crate::Circle::new(*ellipse().frame(), 1.2);
            let round = Ellipse::new(*ellipse().frame(), 1.2, 1.2);
            assert_eq!(round.derivative_box(t0, t1), circle.derivative_box(t0, t1));
        }
    }

    #[test]
    fn the_length_matches_ramanujan() {
        let full = ellipse().length(0.0, TAU).expect("the quadrature converges");
        assert!((full - ramanujan(3.0, 1.2)).abs() < 1e-4 * full);
        let half = ellipse().length(0.3, 0.3 + PI).expect("the quadrature converges");
        assert!((2.0 * half - full).abs() < 1e-9);
    }

    #[test]
    fn transformed_keeps_the_parameter() {
        check_curve_transform(&ellipse(), &motion(), 1.5);
        check_curve_transform(&ellipse(), &reflection(), -0.5);
    }

    #[test]
    #[should_panic(expected = "major >= minor")]
    fn the_major_axis_is_the_longer() {
        Ellipse::new(*ellipse().frame(), 1.0, 2.0);
    }

    #[test]
    fn the_derivative_bound_is_the_largest_speed_over_the_range() {
        let e = ellipse();
        // Near the vertex of the major axis the speed is about b and grows towards the end of the range; over a
        // quarter period it reaches a at t = π/2; over a range around 0 it is largest at the end farther from 0.
        for (t0, t1) in [(0.0, 0.4), (-0.3, 0.5), (0.0, FRAC_PI_2), (1.0, 2.0)] {
            check_curve_derivative_bound(&e, t0, t1, exact_bound());
        }
        assert_eq!(e.derivative_bound(0.0, PI), Some(3.0));
        assert_eq!(e.derivative_bound(-0.0, 0.0), Some(1.2));
    }
}
