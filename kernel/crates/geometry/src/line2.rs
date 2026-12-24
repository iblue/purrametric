//! The line in the parameter plane: c(t) = origin + t·direction, with a direction of any length.

use std::cmp::Ordering;

use pm_numerics::{Box2, Range, Vec2, compare_exact, equal_exact};

use crate::analytic_box::{box2, segment};
use crate::derivatives::PCurveDerivatives;
use crate::domain::CurveDomain;
use crate::eval::PCurveEval;
use crate::pcurve::PCurve;
use crate::periodic::{WHOLE_SPAN, single_span};

/// The whole line through `origin` along `direction`. The direction may have any length, because a curve in the
/// parameter plane takes over the parameter of its edge: e.g. the line of a helix on a cylinder, whose speed in u and
/// in v follows from the pitch.
///
/// Invariant: `direction` is not zero and finite. Established by [`Line2::new`].
///
/// # Cost
/// 32 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line2 {
    origin: Vec2,
    direction: Vec2,
}

impl Line2 {
    /// The line through `origin` along `direction`.
    ///
    /// # Preconditions
    /// `direction` is not zero and finite.
    pub fn new(origin: Vec2, direction: Vec2) -> Line2 {
        assert!(
            !equal_exact(&direction, &Vec2::ZERO, "a direction as given, checked as given") && direction.is_finite(),
            "the direction of a line in the plane is finite and not zero, got {direction:?}"
        );
        Line2 { origin, direction }
    }

    /// The line that is at `from` at the start of the range `(t0, t1)` and has gone by `way` at its end: the curve in the
    /// parameter plane of an edge that runs evenly between two places there.
    ///
    /// # Returns
    /// None where it does not move: `way` is zero, as between the ends of a closed curve, or its part per unit of the
    /// parameter is.
    ///
    /// # Preconditions
    /// t0 ≠ t1; all numbers are finite.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Line2, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// let line = Line2::over(Vec2::new(1.0, 5.0), Vec2::new(4.0, 0.0), (2.0, 4.0)).expect("it moves");
    /// assert_eq!((line.eval(2.0), line.eval(4.0)), (Vec2::new(1.0, 5.0), Vec2::new(5.0, 5.0)));
    /// assert_eq!(line.direction(), Vec2::new(2.0, 0.0));
    /// assert!(Line2::over(Vec2::ZERO, Vec2::ZERO, (2.0, 4.0)).is_none());
    /// ```
    pub fn over(from: Vec2, way: Vec2, (t0, t1): (f64, f64)) -> Option<Line2> {
        let rate = way * (1.0 / (t1 - t0));
        (!equal_exact(
            &rate,
            &Vec2::ZERO,
            "a speed as computed, of which only zero gives no line",
        ))
        .then(|| Line2::new(from - rate * t0, rate))
    }

    /// The point at t = 0.
    pub fn origin(&self) -> Vec2 {
        self.origin
    }

    /// The direction, the derivative by t.
    pub fn direction(&self) -> Vec2 {
        self.direction
    }

    /// The same line in the parameter s with t = a·s + b: the point at s is the point of this line at a·s + b.
    ///
    /// # Preconditions
    /// `a` is not zero; both are finite.
    pub fn reparametrized(&self, a: f64, b: f64) -> Line2 {
        Line2::new(self.origin + self.direction * b, self.direction * a)
    }

    /// The parameter length after which the line comes back to the same point of a surface whose periods in u and v
    /// are `periods`: on a parameter line of a periodic direction (the direction has exactly no component across it),
    /// one period along it divided by the speed along it, the line staying on the one parameter line, which closes
    /// on the surface after one period. Empty for every other line: an oblique one moves across as it runs along, and
    /// a winding that comes out of a slope over a length is a whole number of periods only up to rounding. Where both
    /// directions are periodic and the line runs along u, the period in u.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Line2;
    /// use pm_numerics::Vec2;
    /// use std::f64::consts::TAU;
    ///
    /// // Along v at a speed of 2 on a surface closed in v: around once over the length π.
    /// let along_v = Line2::new(Vec2::new(0.5, 1.0), Vec2::new(0.0, 2.0));
    /// assert_eq!(along_v.closes_after((None, Some(TAU))), Some(TAU / 2.0));
    /// assert_eq!(along_v.closes_after((Some(TAU), None)), None);
    /// ```
    pub fn closes_after(&self, periods: (Option<f64>, Option<f64>)) -> Option<f64> {
        let d = self.direction;
        let none_across = |across: f64| {
            compare_exact(
                across,
                0.0,
                "a component of a direction as constructed: a parameter line has exactly none across",
            ) == Ordering::Equal
        };
        match periods {
            (Some(pu), _) if none_across(d.y) => Some(pu / d.x.abs()),
            (_, Some(pv)) if none_across(d.x) => Some(pv / d.y.abs()),
            _ => None,
        }
    }
}

impl PCurveEval for Line2 {
    fn eval(&self, t: f64) -> Vec2 {
        self.origin + self.direction * t
    }

    /// c′ = direction; every higher derivative is zero.
    fn derivatives(&self, t: f64, order: usize) -> PCurveDerivatives {
        let mut d = PCurveDerivatives::new(order);
        d.set(0, self.eval(t));
        if order >= 1 {
            d.set(1, self.direction);
        }
        d
    }

    fn period(&self) -> Option<f64> {
        None
    }

    /// |direction| per coordinate, constant.
    fn derivative_bound(&self, _t0: f64, _t1: f64) -> Option<Vec2> {
        Some(Vec2::new(self.direction.x.abs(), self.direction.y.abs()))
    }

    fn second_derivative_bound(&self) -> Option<Vec2> {
        Some(Vec2::ZERO)
    }

    /// |direction| per coordinate in the first, nothing above.
    fn derivative_bounds_to_fourth(&self, t0: f64, t1: f64) -> Option<[Vec2; 4]> {
        let first = self.derivative_bound(t0, t1)?;
        Some([first, Vec2::ZERO, Vec2::ZERO, Vec2::ZERO])
    }

    /// Unbounded.
    fn domain(&self, t0: f64, t1: f64) -> CurveDomain {
        CurveDomain::unlimited(t0, t1)
    }

    /// The box of the two ends, exact; also for an unbounded range.
    fn bounding_box(&self, t0: f64, t1: f64) -> Box2 {
        box2(segment(self.origin, self.direction, t0, t1))
    }

    /// One span.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        single_span(t0, t1)
    }

    /// A single span.
    fn span_at(&self, _t: f64) -> (f64, f64) {
        WHOLE_SPAN
    }

    fn shifted(&self, d: Vec2) -> PCurve {
        PCurve::Line2(Line2::new(self.origin + d, self.direction))
    }

    /// Unbounded: a line is evaluated everywhere.
    fn held_range(&self) -> Range {
        Range::new(f64::NEG_INFINITY, f64::INFINITY)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{check_pcurve, check_pcurve_derivative_bound, exact_bound};

    #[test]
    fn derivatives_and_box() {
        let l = Line2::new(Vec2::new(1.0, -2.0), Vec2::new(0.0, 3.0));
        check_pcurve(&l, -1.0, 2.0);
        assert_eq!(l.spans(-1.0, 2.0), vec![-1.0, 2.0]);
        let b = l.bounding_box(f64::NEG_INFINITY, 0.0);
        assert_eq!(b.min, Vec2::new(1.0, f64::NEG_INFINITY));
        assert_eq!(b.max, Vec2::new(1.0, -2.0));
    }

    #[test]
    fn a_line_over_a_range_joins_two_places_in_either_direction_and_none_where_they_are_one() {
        let (from, way) = (Vec2::new(3.0, -1.0), Vec2::new(-6.0, 1.5));
        for range in [(2.0, 5.0), (5.0, 2.0), (-1.0, 0.0)] {
            let line = Line2::over(from, way, range).expect("it moves");
            assert!(line.eval(range.0).coincides(from, 1e-15), "{range:?}");
            assert!(line.eval(range.1).coincides(from + way, 1e-15), "{range:?}");
        }
        assert_eq!(Line2::over(from, Vec2::ZERO, (2.0, 5.0)), None);
        // A way so short that its part per unit of the parameter is no number apart from zero.
        assert_eq!(Line2::over(from, Vec2::new(5e-324, 0.0), (0.0, 1e10)), None);
    }

    #[test]
    fn a_parameter_line_of_a_periodic_direction_closes_after_one_period_over_its_speed() {
        use std::f64::consts::TAU;
        let along_u = Line2::new(Vec2::new(0.5, 1.0), Vec2::new(-4.0, 0.0));
        let along_v = Line2::new(Vec2::new(0.5, 1.0), Vec2::new(0.0, 2.0));
        let oblique = Line2::new(Vec2::new(0.5, 1.0), Vec2::new(1e-300, 2.0));
        assert_eq!(along_u.closes_after((Some(TAU), None)), Some(TAU / 4.0));
        assert_eq!(along_v.closes_after((None, Some(TAU))), Some(TAU / 2.0));
        // Closed in both directions: each line closes by the period along it.
        assert_eq!(along_u.closes_after((Some(TAU), Some(1.0))), Some(TAU / 4.0));
        assert_eq!(along_v.closes_after((Some(1.0), Some(TAU))), Some(TAU / 2.0));
        // Across the periodic direction only, oblique by however little, or on a surface without a period: none.
        assert_eq!(along_u.closes_after((None, Some(TAU))), None);
        assert_eq!(along_v.closes_after((Some(TAU), None)), None);
        assert_eq!(oblique.closes_after((Some(TAU), Some(TAU))), None);
        assert_eq!(along_v.closes_after((None, None)), None);
        // The general case: after that length the line has moved by exactly one period along its direction.
        let t = along_v.closes_after((None, Some(TAU))).expect("closes");
        assert_eq!(along_v.eval(0.3 + t) - along_v.eval(0.3), Vec2::new(0.0, TAU));
    }

    #[test]
    fn a_reparametrized_line_has_the_point_of_the_mapped_parameter() {
        let line = Line2::new(Vec2::new(1.0, 2.0), Vec2::new(3.0, -1.0));
        let other = line.reparametrized(-0.5, 2.0);
        for s in [-1.0, 0.0, 0.5, 3.0] {
            assert!((other.eval(s) - line.eval(-0.5 * s + 2.0)).length() < 1e-14, "{s}");
        }
    }

    #[test]
    fn shifted_moves_the_origin() {
        let l = Line2::new(Vec2::new(1.0, -2.0), Vec2::new(0.5, 3.0));
        let PCurve::Line2(m) = l.shifted(Vec2::new(2.0, 0.0)) else {
            panic!("a shifted line stays a line");
        };
        assert_eq!(m.origin(), Vec2::new(3.0, -2.0));
        assert_eq!(m.direction(), l.direction());
    }

    #[test]
    fn the_derivative_bound_is_the_direction_per_coordinate() {
        let line = Line2::new(Vec2::new(1.0, -2.0), Vec2::new(-3.0, 0.5));
        let bound = check_pcurve_derivative_bound(&line, -1.0, 4.0, exact_bound());
        assert_eq!(bound, Vec2::new(3.0, 0.5));
        let along_u = Line2::new(Vec2::ZERO, Vec2::new(2.0, 0.0));
        assert_eq!(along_u.derivative_bound(0.0, 1.0), Some(Vec2::new(2.0, 0.0)));
    }
}
