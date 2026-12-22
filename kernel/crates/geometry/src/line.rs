//! The line in space: C(t) = origin + t·direction, t the arc length.

use std::cmp::Ordering;

use pm_numerics::{
    Box3, Comparison, Range, SolveError, Transform, UpperBound, Vec3, compare_exact, compare_with_tolerance,
};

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

    /// The line from `from` towards `to`, and the distance of the two points: the line at 0 is `from`, at that distance
    /// `to`.
    ///
    /// # Parameters
    /// - `from`: the point at t = 0.
    /// - `to`: the point the line runs towards.
    ///
    /// # Returns
    /// The line and |to − from|, the parameter of `to` on it. None where the two are the same point, which gives no
    /// direction; points that lie closer than a tolerance but apart give one.
    ///
    /// # Preconditions
    /// Both points are finite.
    ///
    /// # Cost
    /// O(1), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Line;
    /// use pm_numerics::Vec3;
    ///
    /// let (line, length) = Line::from_to(Vec3::X, Vec3::new(1.0, 4.0, 0.0)).expect("two points apart");
    /// assert_eq!((line.origin(), line.direction(), length), (Vec3::X, Vec3::Y, 4.0));
    /// assert!(Line::from_to(Vec3::X, Vec3::X).is_none());
    /// ```
    pub fn from_to(from: Vec3, to: Vec3) -> Option<(Line, f64)> {
        let along = to - from;
        Some((Line::new(from, along.normalized()?), along.length()))
    }

    /// The line laid through `points`: through the first, towards the point farthest from it, the first of equally far
    /// ones. Whether every point lies on it is the caller's to check ([`Plane::through_points`](crate::Plane) checks
    /// whether they span a plane).
    ///
    /// # Returns
    /// None where every point lies within `tol` of the first: they span no line.
    ///
    /// # Preconditions
    /// `points` is not empty; `tol` is a length.
    ///
    /// # Cost
    /// One pass over the points, no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Line;
    /// use pm_numerics::Vec3;
    ///
    /// let points = [Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), Vec3::new(3.0, 0.0, 0.0)];
    /// let line = Line::through_points(&points, 1e-6).expect("two points apart");
    /// assert_eq!(line.direction(), Vec3::X);
    /// assert!(Line::through_points(&points[..1], 1e-6).is_none());
    /// ```
    pub fn through_points(points: &[Vec3], tol: f64) -> Option<Line> {
        let origin = points[0];
        let (length, along) = farthest(points, |p| p.dist(origin));
        match compare_with_tolerance(length, 0.0, tol) {
            Comparison::Greater => Some(Line::new(origin, (along - origin) * (1.0 / length))),
            Comparison::Less | Comparison::Within => None,
        }
    }

    /// The parameters (t, s) of the points where this line and `other` come closest: this line at t, `other` at s.
    /// Where the lines cross, both are the same point; whether they do is the caller's to check, as whether they are
    /// too close to parallel for the points to mean anything (two lines that deviate by less than a tolerance over the
    /// lengths in question have no defined meeting).
    ///
    /// # Returns
    /// None where the directions are exactly parallel: every point of one line is then as close as any other.
    ///
    /// # Cost
    /// O(1), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Line;
    /// use pm_numerics::Vec3;
    ///
    /// let x = Line::new(Vec3::ZERO, Vec3::X);
    /// let y = Line::new(Vec3::new(2.0, -1.0, 3.0), Vec3::Y);
    /// assert_eq!(x.closest_parameters(&y), Some((2.0, 1.0)));
    /// assert_eq!(x.closest_parameters(&Line::new(Vec3::Y, Vec3::X)), None);
    /// ```
    pub fn closest_parameters(&self, other: &Line) -> Option<(f64, f64)> {
        let (u, w) = (self.direction, other.direction);
        let n = u.cross(w);
        let nn = n.dot(n);
        if compare_exact(nn, 0.0, "a divisor, undefined only at zero") == Ordering::Equal {
            return None;
        }
        let r = other.origin - self.origin;
        Some((r.cross(w).dot(n) / nn, r.cross(u).dot(n) / nn))
    }
}

/// The point of `points` at which `measure` is largest, with that value: the first of equally large ones, so that the
/// choice does not depend on rounding beyond it; (0, the first point) where no measure exceeds 0.
///
/// # Preconditions
/// `points` is not empty; `measure` is not negative.
pub(crate) fn farthest(points: &[Vec3], measure: impl Fn(Vec3) -> f64) -> (f64, Vec3) {
    points
        .iter()
        .map(|&p| (measure(p), p))
        .fold((0.0, points[0]), |best, next| {
            if compare_exact(next.0, best.0, "distances of points, the largest of which is taken") == Ordering::Greater
            {
                next
            } else {
                best
            }
        })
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
    fn the_line_from_a_point_to_another_has_the_second_at_their_distance() {
        let (p, q) = (Vec3::new(1.0, -2.0, 0.5), Vec3::new(-3.0, 1.0, 12.5));
        let (l, length) = Line::from_to(p, q).expect("apart");
        assert_eq!((l.origin(), length), (p, 13.0));
        assert!(l.eval(length).dist(q) < 1e-14, "{:?}", l.eval(length));
        // The other way round the same length to the bit, the direction turned about.
        let (back, same) = Line::from_to(q, p).expect("apart");
        assert_eq!((back.direction(), same.to_bits()), (-l.direction(), length.to_bits()));
        // Points far closer than any tolerance still give a direction, the same point gives none.
        let (near, short) = Line::from_to(Vec3::ZERO, Vec3::Z * 1e-30).expect("apart");
        assert_eq!((near.direction(), short), (Vec3::Z, 1e-30));
        assert_eq!(Line::from_to(p, p), None);
    }

    #[test]
    fn two_crossing_lines_come_closest_where_they_cross_and_skew_ones_across_their_common_normal() {
        let x = line();
        let w = Vec3::new(2.0, 1.0, 0.0).normalized().expect("not zero");
        let crossing = Line::new(x.eval(1.5) - w * 4.0, w);
        let (t, s) = x.closest_parameters(&crossing).expect("not parallel");
        assert!((t - 1.5).abs() < 1e-12 && (s - 4.0).abs() < 1e-12, "{t} {s}");
        // Lifted along the common normal, the lines are skew and come closest at the same parameters.
        let normal = x.direction().cross(w).normalized().expect("not parallel");
        let skew = Line::new(crossing.origin() + normal * 2.0, w);
        let (t, s) = x.closest_parameters(&skew).expect("not parallel");
        assert!((t - 1.5).abs() < 1e-12 && (s - 4.0).abs() < 1e-12, "{t} {s}");
        assert!((x.eval(t).dist(skew.eval(s)) - 2.0).abs() < 1e-12);
        let parallel = Line::new(Vec3::ZERO, x.direction() * -1.0);
        assert_eq!(
            x.closest_parameters(&parallel),
            None,
            "every point is as close as any other"
        );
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
