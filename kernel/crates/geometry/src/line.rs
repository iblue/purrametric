//! The line in space: C(t) = origin + t·direction, t the arc length.

use pm_numerics::{Box3, Range, SolveError, Transform, UpperBound, Vec3};

use crate::analytic_box::{box3, segment};
use crate::curve::Curve;
use crate::derivatives::CurveDerivatives;
use crate::domain::CurveDomain;
use crate::eval::CurveEval;
use crate::normal_cone::NormalCone;
use crate::periodic::{WHOLE_SPAN, single_span};

/// The whole line through `origin` along the unit vector `direction`. Its parameter is free, so it is the arc length;
/// a curve in the parameter plane, whose parameter is that of its edge, has a direction of any length instead.
///
/// Invariant: `direction` is a unit vector within [`ANGULAR_RESOLUTION`](pm_numerics::ANGULAR_RESOLUTION). Established
/// by [`Line::new`].
///
/// # Cost
/// 48 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    origin: Vec3,
    direction: Vec3,
}

impl Line {
    /// The line through `origin` along `direction`.
    ///
    /// # Preconditions
    /// `direction` is a unit vector within [`ANGULAR_RESOLUTION`](pm_numerics::ANGULAR_RESOLUTION).
    pub fn new(origin: Vec3, direction: Vec3) -> Line {
        assert!(
            direction.is_unit(),
            "the direction of a line is a unit vector, got {direction:?}"
        );
        Line { origin, direction }
    }

    /// The point at t = 0.
    pub fn origin(&self) -> Vec3 {
        self.origin
    }

    /// The unit direction.
    pub fn direction(&self) -> Vec3 {
        self.direction
    }
}

impl CurveEval for Line {
    fn eval(&self, t: f64) -> Vec3 {
        self.origin + self.direction * t
    }

    /// C′ = direction; every higher derivative is zero.
    fn derivatives(&self, t: f64, order: usize) -> CurveDerivatives {
        let mut d = CurveDerivatives::new(order);
        d.set(0, self.eval(t));
        if order >= 1 {
            d.set(1, self.direction);
        }
        d
    }

    fn period(&self) -> Option<f64> {
        None
    }

    /// The direction, grown by the angular resolution.
    fn tangent_cone(&self, _t0: f64, _t1: f64) -> NormalCone {
        NormalCone::rounded(self.direction, 0.0)
    }

    /// The tangent cone, a closed form.
    fn hull_tangent_cone(&self, t0: f64, t1: f64) -> NormalCone {
        self.tangent_cone(t0, t1)
    }

    /// |direction|, constant; 1 within the rounding of a unit vector.
    fn derivative_bound(&self, _t0: f64, _t1: f64) -> Option<f64> {
        Some(self.direction.length())
    }

    /// (|d|, 0, 0, 0) with |d| rounded up: C′ = d is constant.
    fn derivative_bounds_to_fourth(&self, _t0: f64, _t1: f64) -> Option<[UpperBound; 4]> {
        Some([
            UpperBound::length(self.direction),
            UpperBound::ZERO,
            UpperBound::ZERO,
            UpperBound::ZERO,
        ])
    }

    /// The direction, constant.
    fn derivative_box(&self, _t0: f64, _t1: f64) -> Box3 {
        Box3::from_point(self.direction)
    }

    /// Unbounded.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        CurveDomain::unlimited(t0, t1)
    }

    /// The box of the two ends, exact; also for an unbounded range.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box3 {
        box3(segment(self.origin, self.direction, t0, t1))
    }

    /// The range of the two ends along d, exact; also for an unbounded range.
    fn extent_along(&self, t0: f64, t1: f64, d: Vec3) -> (f64, f64) {
        segment([self.origin.dot(d)], [self.direction.dot(d)], t0, t1)[0].ends()
    }

    /// One span.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        single_span(t0, t1)
    }

    /// A single span.
    fn span_at(&self, _t: f64) -> (f64, f64) {
        WHOLE_SPAN
    }

    /// t1 − t0.
    fn length(&self, t0: f64, t1: f64) -> Result<f64, SolveError> {
        Ok(t1 - t0)
    }

    /// The arc length.
    fn parameter_is_length(&self) -> bool {
        true
    }

    /// The origin moved, the unit direction turned; the arc length grows with the factor of `t`.
    fn similar(&self, t: &Transform) -> Option<Curve> {
        Some(Curve::Line(Line::new(
            t.apply_point(self.origin),
            t.apply_direction(self.direction),
        )))
    }

    /// Unbounded: a line is evaluated everywhere.
    fn held_range(&self) -> Option<Range> {
        Some(Range::new(f64::NEG_INFINITY, f64::INFINITY))
    }

    /// Always: the curve is evaluated everywhere.
    fn evaluated_at(&self, _t: f64) -> bool {
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::*;

    fn line() -> Line {
        Line::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, -2.0, 2.0) * (1.0 / 3.0))
    }

    #[test]
    fn derivatives_box_and_cone() {
        check_curve_derivatives(&line(), 0.7);
        check_curve_bounds(&line(), -2.0, 5.0);
        assert_eq!(line().length(-2.0, 5.0), Ok(7.0));
        assert_eq!(line().spans(-2.0, 5.0), vec![-2.0, 5.0]);
        assert_eq!(line().period(), None);
    }

    #[test]
    fn an_unbounded_range_has_no_nan_in_its_box() {
        let l = Line::new(Vec3::new(0.0, 1.0, 2.0), Vec3::X);
        let b = l.bounding_box(f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(b.min, Vec3::new(f64::NEG_INFINITY, 1.0, 2.0));
        assert_eq!(b.max, Vec3::new(f64::INFINITY, 1.0, 2.0));
        // Across the line its extent is a point, along it unbounded.
        assert_eq!(l.extent_along(f64::NEG_INFINITY, f64::INFINITY, Vec3::Y), (1.0, 1.0));
        assert_eq!(
            l.extent_along(f64::NEG_INFINITY, f64::INFINITY, Vec3::X),
            (f64::NEG_INFINITY, f64::INFINITY)
        );
    }

    #[test]
    fn transformed_keeps_the_parameter() {
        check_curve_transform(&line(), &motion(), 1.5);
        check_curve_transform(&line(), &reflection(), -0.5);
    }

    #[test]
    #[should_panic(expected = "unit vector")]
    fn a_direction_must_be_a_unit_vector() {
        Line::new(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0));
    }

    #[test]
    fn the_derivative_bound_is_the_unit_speed() {
        let bound = check_curve_derivative_bound(&line(), -3.0, 5.0, exact_bound());
        assert!((bound - 1.0).abs() < 1e-15);
        assert_eq!(line().derivative_bound(f64::NEG_INFINITY, f64::INFINITY), Some(bound));
    }

    #[test]
    fn the_derivative_box_is_the_direction() {
        check_curve_derivative_box(&line(), -3.0, 5.0);
        assert_eq!(line().derivative_box(-3.0, 5.0), Box3::from_point(line().direction()));
    }
}
