//! The order of the curves that leave a point: counterclockwise by the angle of their tangent from the x axis, and
//! where two leave in the same direction (curves that touch there), by their signed curvature. Used at the nodes of
//! the regions and at the corners of profiles, so both decide alike.

use std::f64::consts::TAU;

use pm_geometry::{Curve, CurveEval, representative_from};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, compare_exact, compare_with_tolerance, is_tangent_within,
};

use crate::CURVATURE_RESOLUTION;

/// How a curve leaves a point: the angle of its tangent and its signed curvature (positive: it bends to the left).
///
/// # Cost
/// 16 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Departure {
    angle: f64,
    curvature: f64,
}

/// How `curve` leaves the point at `t`: along its direction if `forward`, otherwise against it (the reversed curve,
/// whose curvature has the opposite sign).
///
/// # Preconditions
/// The curve is regular at `t` and lies in the plane z = 0.
pub(crate) fn departure(curve: &Curve, t: f64, forward: bool) -> Departure {
    let d = curve.derivatives(t, 2);
    let sign = if forward { 1.0 } else { -1.0 };
    let angle = representative_from((d.at(1) * sign).azimuth(), 0.0, TAU);
    // An angle within the angular resolution of a full turn is the x axis; the representative lies below the turn.
    let angle = match compare_with_tolerance(angle, TAU, ANGULAR_RESOLUTION) {
        Comparison::Within | Comparison::Greater => 0.0,
        Comparison::Less => angle,
    };
    let curvature = sign
        * d.curvature_about(Vec3::Z)
            .expect("the curve is regular at t, a precondition");
    Departure { angle, curvature }
}

/// The indices of `departures` in counterclockwise order, starting at the x axis, or before it at a group of
/// departures in one direction that spans it (the order at a node is cyclic). Departures whose angles agree are ordered
/// by curvature: the one that bends more to the left lies further counterclockwise.
///
/// Two angles agree within [`is_tangent_within`] at the linear resolution, the resolution of the decisions about the
/// position of the regions, not merely within the angular resolution: a point of contact of two curves is only found
/// to within the linear resolution, so its parameters are good to about the square root of that (a circle touching an
/// ellipse: 4·10⁻⁹ in the parameter, 10² times the angular resolution), and the angles there are noise. Within that
/// opening the curves cross back within the zone of the touch, closer to each other than the resolution, so only the
/// curvatures tell which lies where. Two neighbours in the sorted order form a group, so a chain joins.
///
/// # Errors
/// The indices of two departures that agree in angle and in curvature (within [`CURVATURE_RESOLUTION`]): the curves
/// touch there to second order and cannot be ordered.
///
/// # Cost
/// O(k log k) for k departures, two allocations.
pub(crate) fn counterclockwise(departures: &[Departure]) -> Result<Vec<usize>, (usize, usize)> {
    let mut order: Vec<usize> = (0..departures.len()).collect();
    order.sort_by(|&i, &j| {
        compare_exact(
            departures[i].angle,
            departures[j].angle,
            "angles sorted exactly, an order with a tolerance would not be transitive; equal ones are grouped next",
        )
        .then(i.cmp(&j))
    });
    let mut angles: Vec<f64> = departures.iter().map(|d| d.angle).collect();
    let same_direction = |angles: &[f64], i: usize, j: usize, turn: f64| {
        is_tangent_within(
            angles[j] + turn - angles[i],
            departures[j].curvature - departures[i].curvature,
            LINEAR_RESOLUTION,
        )
    };
    // A group across the x axis: the departures just above it join those just below, a full turn on.
    if let (Some(&first), Some(&last)) = (order.first(), order.last())
        && first != last
        && same_direction(&angles, last, first, TAU)
        && let Some(split) = (1..order.len()).find(|&k| !same_direction(&angles, order[k - 1], order[k], 0.0))
    {
        for &i in &order[..split] {
            angles[i] += TAU;
        }
        order.rotate_left(split);
    }
    let mut start = 0;
    while start < order.len() {
        let mut end = start + 1;
        // Tangency to each member, not to the last one: it is no transitive relation, a strongly curved departure is
        // tangent to two that are not to each other, and only tangent departures are ordered by curvature.
        while end < order.len()
            && order[start..end]
                .iter()
                .all(|&i| same_direction(&angles, i, order[end], 0.0))
        {
            end += 1;
        }
        let group = &mut order[start..end];
        group.sort_by(|&i, &j| {
            compare_exact(
                departures[i].curvature,
                departures[j].curvature,
                "curvatures sorted exactly, an order with a tolerance would not be transitive; equal ones fail next",
            )
            .then(i.cmp(&j))
        });
        for pair in group.windows(2) {
            match compare_with_tolerance(
                departures[pair[1]].curvature,
                departures[pair[0]].curvature,
                CURVATURE_RESOLUTION,
            ) {
                Comparison::Within => return Err((pair[0], pair[1])),
                Comparison::Less | Comparison::Greater => {}
            }
        }
        start = end;
    }
    Ok(order)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_geometry::{Circle, Frame, Line};

    use super::*;

    fn circle(center: Vec3, radius: f64) -> Curve {
        Curve::Circle(Circle::new(
            Frame::new(center, Vec3::Z, Vec3::X).expect("not parallel"),
            radius,
        ))
    }

    #[test]
    fn departures_measure_angle_and_curvature() {
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert_eq!(
            departure(&line, 0.0, true),
            Departure {
                angle: 0.0,
                curvature: 0.0
            }
        );
        let back = departure(&line, 1.0, false);
        assert!((back.angle - PI).abs() < 1e-15 && back.curvature == 0.0);
        let c = circle(Vec3::new(0.0, 2.0, 0.0), 2.0);
        let up = departure(&c, -PI / 2.0, true);
        assert!(up.angle.abs() < 1e-15 && (up.curvature - 0.5).abs() < 1e-15);
        let down = departure(&c, -PI / 2.0, false);
        assert!((down.angle - PI).abs() < 1e-15 && (down.curvature + 0.5).abs() < 1e-15);
    }

    #[test]
    fn touching_curves_are_ordered_by_curvature() {
        // A line along +x and two circles above it touching it at the origin: the smaller bends more to the left.
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let big = circle(Vec3::new(0.0, 2.0, 0.0), 2.0);
        let small = circle(Vec3::new(0.0, 1.0, 0.0), 1.0);
        let d = [
            departure(&small, -PI / 2.0, true),
            departure(&line, 0.0, true),
            departure(&big, -PI / 2.0, true),
            departure(&line, 0.0, false),
        ];
        assert_eq!(counterclockwise(&d), Ok(vec![1, 2, 0, 3]));
        let twice = [d[0], d[0]];
        assert_eq!(counterclockwise(&twice), Err((0, 1)));
    }

    #[test]
    fn a_strongly_curved_departure_between_two_lines_does_not_join_them() {
        // The arc of r = 1 is tangent to each line within its opening of about 2.2e-3, the lines 0.004 apart are not
        // tangent to each other. In one group they would count as equal in curvature and fail.
        let d = [at(0.0, 0.0), at(0.002, 1.0), at(0.004, 0.0)];
        assert_eq!(counterclockwise(&d), Ok(vec![0, 1, 2]));
    }

    /// A departure at this angle, with this curvature.
    fn at(angle: f64, curvature: f64) -> Departure {
        Departure { angle, curvature }
    }

    #[test]
    fn a_touch_is_ordered_by_curvature_when_its_angles_are_noise() {
        // Two circles touching from opposite sides, as found by an intersection: the angles differ by much more than
        // the angular resolution and by far less than the opening of the zone of the touch.
        let noise = 5e-9;
        let d = [at(PI / 2.0 + noise, 0.02), at(PI / 2.0, -0.01)];
        assert_eq!(counterclockwise(&d), Ok(vec![1, 0]));
        let d = [at(PI / 2.0 - noise, 0.02), at(PI / 2.0, -0.01)];
        assert_eq!(counterclockwise(&d), Ok(vec![1, 0]), "the noise can have either sign");
    }

    #[test]
    fn a_crossing_is_ordered_by_angle_against_the_curvature() {
        // The same curvatures with an angle far beyond the opening: they surely part in the order of their angles.
        let d = [at(PI / 2.0 + 0.1, -0.01), at(PI / 2.0, 0.02)];
        assert_eq!(counterclockwise(&d), Ok(vec![1, 0]));
    }

    #[test]
    fn a_touch_across_the_x_axis_stays_one_group_in_cyclic_order() {
        let noise = 5e-9;
        let d = [at(noise, -0.01), at(1.0, 0.0), at(TAU - noise, 0.02), at(3.0, 0.0)];
        // From the group across the axis on: first the one that bends less, then the other, then the rest by angle.
        let order = counterclockwise(&d).expect("orderable");
        assert_eq!(order, vec![1, 3, 0, 2]);
    }
}
