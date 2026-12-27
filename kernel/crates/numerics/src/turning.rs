//! How much a run of directions turns: the measure by which a row of control points that runs to and fro is told from
//! one that follows a bend.

use std::cmp::Ordering;

use crate::compare::compare_exact;
use crate::vector::Vec3;

/// The whole turning of `directions`, in rad: the sum of the angles between neighbours.
///
/// Of the legs of a polyline or the tangents of a curve in their order: one that bends one way in a plane turns by the
/// angle between its first and its last direction, one that runs to and fro by more. The control polygon of a Bézier
/// or B-spline curve never turns by less than the curve; what it turns beyond is how disorderly the control points
/// lie. The tangents at places of a curve turn by its whole curvature where it bends one way in a plane between two
/// places, and by less otherwise.
///
/// # Parameters
/// - `directions`: the directions in their order, of any length; a zero vector has none and is passed over.
///
/// # Returns
/// The sum, at least 0; 0 for fewer than two directions.
///
/// # Cost
/// One angle per direction, no allocation.
///
/// # Examples
/// ```
/// use pm_numerics::{Vec3, turning};
///
/// // Around a corner of a square and back: a quarter turn each way, though it ends as it began.
/// assert!((turning([Vec3::X, Vec3::Y, Vec3::X]) - std::f64::consts::PI).abs() < 1e-12);
/// // Straight on turns by nothing.
/// assert_eq!(turning([Vec3::X, Vec3::X * 3.0]), 0.0);
/// ```
pub fn turning(directions: impl IntoIterator<Item = Vec3>) -> f64 {
    let mut before = None::<Vec3>;
    let mut sum = 0.0;
    for direction in directions {
        let Some(direction) = direction.normalized() else {
            continue;
        };
        if let Some(before) = before {
            sum += before.angle(direction);
        }
        before = Some(direction);
    }
    sum
}

/// The whole turning of the polyline through `points`, in rad: that of its legs ([`turning`]). A leg not longer than
/// `resolution` has no direction that means anything and is passed over.
///
/// # Parameters
/// - `points`: the points in their order, of any number.
/// - `resolution`: the length up to which two neighbouring points count as one, at least 0.
///
/// # Returns
/// The sum, at least 0; 0 for fewer than three points.
///
/// # Cost
/// One angle per point, no allocation.
///
/// # Examples
/// ```
/// use pm_numerics::{Vec3, polyline_turning};
///
/// let corner = [Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y];
/// assert!((polyline_turning(&corner, 1e-6) - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
/// ```
pub fn polyline_turning(points: &[Vec3], resolution: f64) -> f64 {
    let long = "the length of a leg against the least one that counts; a tie counts for nothing";
    turning(
        points
            .windows(2)
            .map(|leg| leg[1] - leg[0])
            .filter(|leg| compare_exact(leg.length(), resolution, long) == Ordering::Greater),
    )
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use super::*;
    use crate::{cos, sin};

    #[test]
    fn the_tangents_of_an_arc_turn_by_its_angle_however_many_they_are() {
        for n in [1_i32, 4, 400] {
            let tangents = (0..=n)
                .map(|k| FRAC_PI_2 * f64::from(k) / f64::from(n))
                .map(|a| Vec3::new(-5.0 * sin(a), 5.0 * cos(a), 0.0));
            assert!((turning(tangents) - FRAC_PI_2).abs() < 1e-9, "{n} parts");
        }
    }

    #[test]
    fn what_has_no_two_directions_does_not_turn() {
        assert_eq!(turning([]), 0.0);
        assert_eq!(turning([Vec3::X]), 0.0);
        assert_eq!(turning([Vec3::ZERO; 3]), 0.0);
    }

    #[test]
    fn to_and_fro_adds_up_and_a_zero_vector_is_passed_over() {
        let back = turning([Vec3::X, Vec3::ZERO, -Vec3::X, Vec3::ZERO, Vec3::X]);
        assert!((back - 2.0 * PI).abs() < 1e-12);
    }

    #[test]
    fn a_polyline_turns_by_its_legs_and_a_leg_too_short_to_count_by_nothing() {
        // A quarter turn, with a point moved by a nanometre beside a corner: its short legs point anywhere.
        let bend = [Vec3::ZERO, Vec3::X, Vec3::X + Vec3::Y * 1e-9, Vec3::X + Vec3::Y];
        let square = polyline_turning(&bend, 1e-6);
        assert!((square - FRAC_PI_2).abs() < 1e-8, "{square}");
        let astray = [Vec3::ZERO, Vec3::X, Vec3::X - Vec3::X * 1e-9, Vec3::X * 2.0];
        assert!(polyline_turning(&astray, 1e-6) < 1e-8);
        assert!(polyline_turning(&astray, 0.0) > PI);
        assert_eq!(polyline_turning(&bend[..2], 1e-6), 0.0);
    }
}
