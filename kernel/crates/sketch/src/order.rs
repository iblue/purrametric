//! The order of the curves that leave a point: counterclockwise by the angle of their tangent from the x axis, and
//! where two leave in the same direction (curves that touch there), by their signed curvature. Used at the nodes of
//! the regions and at the corners of profiles, so both decide alike.

use std::f64::consts::TAU;

use pm_geometry::{Curve, CurveEval};
use pm_numerics::{ANGULAR_RESOLUTION, atan2, sqrt};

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
    let (d1, d2) = (d.at(1), d.at(2));
    let sign = if forward { 1.0 } else { -1.0 };
    let speed = sqrt(d1.x * d1.x + d1.y * d1.y);
    let mut angle = atan2(sign * d1.y, sign * d1.x);
    if angle < 0.0 {
        angle += TAU;
    }
    if angle >= TAU - ANGULAR_RESOLUTION {
        angle = 0.0;
    }
    let curvature = sign * (d1.x * d2.y - d1.y * d2.x) / (speed * speed * speed);
    Departure { angle, curvature }
}

/// The indices of `departures` in counterclockwise order from the x axis. Departures whose angles agree within the
/// angular resolution are ordered by curvature: the one that bends more to the left lies further counterclockwise.
///
/// # Errors
/// The indices of two departures that agree in angle and in curvature (within [`CURVATURE_RESOLUTION`]): the curves
/// touch there to second order and cannot be ordered.
///
/// # Cost
/// O(k log k) for k departures, one allocation.
pub(crate) fn counterclockwise(departures: &[Departure]) -> Result<Vec<usize>, (usize, usize)> {
    let mut order: Vec<usize> = (0..departures.len()).collect();
    order.sort_by(|&i, &j| departures[i].angle.total_cmp(&departures[j].angle).then(i.cmp(&j)));
    let mut start = 0;
    while start < order.len() {
        let mut end = start + 1;
        while end < order.len() && departures[order[end]].angle - departures[order[end - 1]].angle <= ANGULAR_RESOLUTION
        {
            end += 1;
        }
        let group = &mut order[start..end];
        group.sort_by(|&i, &j| {
            departures[i]
                .curvature
                .total_cmp(&departures[j].curvature)
                .then(i.cmp(&j))
        });
        for pair in group.windows(2) {
            if (departures[pair[1]].curvature - departures[pair[0]].curvature).abs() <= CURVATURE_RESOLUTION {
                return Err((pair[0], pair[1]));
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
    use pm_numerics::Vec3;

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
}
