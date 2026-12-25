//! The order of the curves that leave a point: counterclockwise by the angle of their tangent from the x axis, and
//! where two leave in the same direction (curves that touch there), by their signed curvature. Used at the nodes of
//! the regions and at the corners of profiles, so both decide alike.

use std::f64::consts::TAU;

use pm_geometry::{Curve, CurveEval, representative_from};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, compare_exact, compare_with_tolerance, is_tangent_within,
    largest_exact, smallest_exact,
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

/// The indices of `departures` in counterclockwise order, starting at the x axis, or before it at departures in one
/// direction that span it (the order at a node is cyclic). Of two departures in the same direction the one that bends
/// more to the left lies further counterclockwise, of any other two the one with the larger angle.
///
/// Two directions are the same within [`is_tangent_within`] at the linear resolution, the resolution of the decisions
/// about the position of the regions, not merely within the angular resolution: a point of contact of two curves is
/// only found to within the linear resolution, so its parameters are good to about the square root of that (a circle
/// touching an ellipse: 4·10⁻⁹ in the parameter, 10² times the angular resolution), and the angles there are noise.
/// Within that opening the curves cross back within the zone of the touch, closer to each other than the resolution,
/// so only the curvatures tell which lies where.
///
/// To leave in the same direction is no transitive relation: a strongly curved departure does so with two that do not
/// with each other. The order agrees with the rule for every pair wherever one does ([`settle`]), so the noise of an
/// angle does not decide.
///
/// # Errors
/// The indices of two departures that agree in direction and in curvature (within [`CURVATURE_RESOLUTION`]): the
/// curves touch there to second order and cannot be ordered.
///
/// # Cost
/// O(k log k) for k departures and O(c²) for every c of them that follow each other as closely as the most and the
/// least curved one may to leave in the same direction (mostly c = 1); two allocations, and one per such run.
pub(crate) fn counterclockwise(departures: &[Departure]) -> Result<Vec<usize>, (usize, usize)> {
    let mut order: Vec<usize> = (0..departures.len()).collect();
    order.sort_by(|&i, &j| {
        compare_exact(
            departures[i].angle,
            departures[j].angle,
            "angles sorted exactly, an order with a tolerance would not be transitive; equal ones are settled next",
        )
        .then(i.cmp(&j))
    });
    let mut turned = departures.to_vec();
    let curvatures = || departures.iter().map(|d| d.curvature);
    let spread = largest_exact(
        curvatures(),
        f64::NEG_INFINITY,
        "the end of a range, a bound for every pair",
    ) - smallest_exact(
        curvatures(),
        f64::INFINITY,
        "the end of a range, a bound for every pair",
    );
    // Whether two neighbours by angle may leave in the same direction, or two on either side of them.
    let may_touch = |before: f64, after: f64| is_tangent_within(after - before, spread, LINEAR_RESOLUTION);
    // A run across the x axis: the departures just above it join those just below, a full turn on.
    if let (Some(&first), Some(&last)) = (order.first(), order.last())
        && first != last
        && may_touch(turned[last].angle, turned[first].angle + TAU)
        && let Some(split) = (1..order.len()).find(|&k| !may_touch(turned[order[k - 1]].angle, turned[order[k]].angle))
    {
        for &i in &order[..split] {
            turned[i].angle += TAU;
        }
        order.rotate_left(split);
    }
    for run in order.chunk_by_mut(|&i, &j| may_touch(turned[i].angle, turned[j].angle)) {
        settle(run, &turned)?;
    }
    Ok(order)
}

/// Orders `run`, indices of `departures` sorted by angle, by the rule of [`counterclockwise`]: one after the other the
/// least curved of those that no other one left surely precedes, that is with a smaller angle in another direction.
///
/// If there is an order that agrees with the rule for every pair, this is the one: its first departure is preceded by
/// none, and every other one that is preceded by none leaves in the same direction and is more curved. There is none
/// only where of three departures the one in the middle leaves in the same direction as each of the others, these two
/// do not, and the curvature falls as the angle rises; then those in different directions are ordered by angle.
///
/// # Errors
/// The indices of two departures that agree in direction and in curvature.
///
/// # Cost
/// O(c²) for c departures, one allocation where there is more than one.
fn settle(run: &mut [usize], departures: &[Departure]) -> Result<(), (usize, usize)> {
    if run.len() < 2 {
        return Ok(());
    }
    let is_same_direction = |i: usize, j: usize| {
        is_tangent_within(
            departures[j].angle - departures[i].angle,
            departures[j].curvature - departures[i].curvature,
            LINEAR_RESOLUTION,
        )
    };
    // How many of those left surely precede each.
    let mut preceding = vec![0_usize; run.len()];
    for (k, &j) in run.iter().enumerate() {
        for &i in &run[..k] {
            if !is_same_direction(i, j) {
                preceding[k] += 1;
                continue;
            }
            match compare_with_tolerance(departures[j].curvature, departures[i].curvature, CURVATURE_RESOLUTION) {
                Comparison::Within => return Err((i, j)),
                Comparison::Less | Comparison::Greater => {}
            }
        }
    }
    for placed in 0..run.len() {
        let next = (placed..run.len())
            .filter(|&k| preceding[k] == 0)
            .min_by(|&k, &l| {
                compare_exact(
                    departures[run[k]].curvature,
                    departures[run[l]].curvature,
                    "two that none precedes leave in the same direction, and such are not equally curved",
                )
            })
            .expect("nothing precedes the one with the smallest angle of those left");
        for k in next + 1..run.len() {
            if !is_same_direction(run[next], run[k]) {
                preceding[k] -= 1;
            }
        }
        // Those left stay sorted by angle.
        run[placed..=next].rotate_right(1);
        preceding[placed..=next].rotate_right(1);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_geometry::{Circle, Frame, Line};
    use pm_numerics::SplitMix64;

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
        // tangent to each other: they are not equal in curvature. The arc lies beside both, on the side it bends to:
        // it crosses the line there 0.004 on, and is nowhere further than 2e-6 from it before.
        let d = [at(0.0, 0.0), at(0.002, 1.0), at(0.004, 0.0)];
        assert_eq!(counterclockwise(&d), Ok(vec![0, 2, 1]));
        let d = [at(0.0, 0.0), at(0.002, -1.0), at(0.004, 0.0)];
        assert_eq!(counterclockwise(&d), Ok(vec![1, 0, 2]));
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
    fn the_noise_of_an_angle_does_not_decide_between_touches_that_are_no_group() {
        // Two circles bend to the right 3e-5 apart in angle, a third one bends to the left and touches both. Whichever
        // of the last two has the larger angle by noise, the one that bends to the left lies beside the other two.
        for noise in [-1e-10, -1e-16, 0.0, 1e-16, 1e-10] {
            // Beside the x axis and across it.
            for (first, second) in [(1.0, 1.0 + 3e-5), (TAU - 1e-5, 2e-5)] {
                let d = [at(first, -0.02), at(second, -0.02), at(second + noise, 0.02)];
                assert_eq!(counterclockwise(&d), Ok(vec![0, 1, 2]), "noise {noise} at {first}");
            }
        }
    }

    #[test]
    fn the_order_agrees_with_the_rule_for_every_pair_wherever_one_does() {
        let mut random = SplitMix64::new(1);
        let (mut agreed, mut chains) = (0, 0);
        for _ in 0..20_000 {
            // Angles around the opening of the curvatures, √(κ·tol/2) ≤ 3.2e-3.
            let d: Vec<Departure> = (0..5)
                .map(|_| at(1.0 + random.between(0.0, 6e-3), random.between(-1.0, 1.0)))
                .collect();
            let precedes = |i: usize, j: usize| {
                let (a, b) = (d[i], d[j]);
                match is_tangent_within(b.angle - a.angle, b.curvature - a.curvature, LINEAR_RESOLUTION) {
                    true => a.curvature < b.curvature,
                    false => a.angle < b.angle,
                }
            };
            // An order that agrees with every pair has as many before each as the pairs say, each number once.
            let mut wins: Vec<usize> = (0..5)
                .map(|j| (0..5).filter(|&i| i != j && precedes(i, j)).count())
                .collect();
            let order = counterclockwise(&d).expect("none are equally curved");
            wins.sort_unstable();
            let is_agreed = (0..5).all(|k| (0..k).all(|l| precedes(order[l], order[k])));
            assert_eq!(is_agreed, wins == [0, 1, 2, 3, 4], "{d:?}");
            // In any case those in different directions keep the order of their angles.
            for (k, &j) in order.iter().enumerate() {
                for &i in &order[..k] {
                    let is_same = is_tangent_within(
                        d[j].angle - d[i].angle,
                        d[j].curvature - d[i].curvature,
                        LINEAR_RESOLUTION,
                    );
                    assert!(is_same || d[i].angle < d[j].angle, "{d:?}");
                }
            }
            *(if is_agreed { &mut agreed } else { &mut chains }) += 1;
        }
        assert!(agreed > 10_000 && chains > 0, "{agreed} agree, {chains} do not");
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
