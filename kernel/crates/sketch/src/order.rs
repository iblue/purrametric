//! The order of the curves that leave a point: counterclockwise by the angle of their tangent from the x axis, and
//! where two leave in the same direction (curves that touch there, or cross at a flat angle), by the side of each
//! other they run on beyond it. Used at the nodes of the regions and at the corners of profiles, so both decide alike.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, representative_from, unroll};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Range, Vec3, classify, compare_exact, compare_with_tolerance,
    is_tangent_within, largest_exact, part_bound, second_order_step, smallest_exact,
};

use crate::area_sense;

/// The angle, in radians, from which on it alone tells the order of two curves that leave one point. At a flatter one
/// they may be on other sides of each other than their angle says: each passes the point within the linear resolution
/// only, and one that is not of a constant curvature may cross the other once more nearby. At this angle they part by
/// [`PARTED`] within 0.002 mm, which only a curve of a radius of a tenth of a millimetre could undo; for sharper ones
/// [`is_tangent_within`] has the angle. A choice between what is noise and what costs a few projections.
const FLAT: f64 = 1e-2;

/// How far apart two curves that leave one point are for sure on the side they are seen on: twice the linear
/// resolution, as each of them passes the point within that.
const PARTED: f64 = 2.0 * LINEAR_RESOLUTION;

/// Into how many parts a piece is divided to measure the area between it and another one within [`PARTED`] of it: 32, a
/// few for every bend of a spline between two of its points, of which a piece between two nodes has few.
const AREA_PARTS: usize = 32;

/// How a piece of a curve leaves a point: the angle of its tangent, its signed curvature (positive: it bends to the
/// left) and the way it goes on.
///
/// Invariant: `from` and `to` differ and the curve is regular at `from`. Established by [`departure`].
///
/// # Cost
/// 40 bytes, `Copy`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Departure<'c> {
    curve: &'c Curve,
    /// The parameter at the point it leaves.
    from: f64,
    /// The parameter at the other end of the piece.
    to: f64,
    angle: f64,
    curvature: f64,
}

/// 1 if a piece that runs from the parameter `from` to `to` runs along its curve, −1 if it runs against it.
fn sense(from: f64, to: f64) -> f64 {
    match compare_exact(from, to, "the ends of a piece of a curve, which has a length") {
        Ordering::Less => 1.0,
        Ordering::Equal | Ordering::Greater => -1.0,
    }
}

/// How the piece of `curve` between the parameters `from` and `to` leaves the point at `from`: along the direction of
/// the curve or against it (then the curvature has the opposite sign).
///
/// # Preconditions
/// The curve is regular at `from` and lies in the plane z = 0; `from` ≠ `to`.
pub(crate) fn departure(curve: &Curve, from: f64, to: f64) -> Departure<'_> {
    let d = curve.derivatives(from, 2);
    let sign = sense(from, to);
    let angle = representative_from((d.at(1) * sign).azimuth(), 0.0, TAU);
    // An angle within the angular resolution of a full turn is the x axis; the representative lies below the turn.
    let angle = match compare_with_tolerance(angle, TAU, ANGULAR_RESOLUTION) {
        Comparison::Within | Comparison::Greater => 0.0,
        Comparison::Less => angle,
    };
    let curvature = sign
        * d.curvature_about(Vec3::Z)
            .expect("the curve is regular at the point it leaves, a precondition");
    Departure {
        curve,
        from,
        to,
        angle,
        curvature,
    }
}

impl Departure<'_> {
    /// The sense of the curve in which the piece runs, 1 or −1.
    fn sense(&self) -> f64 {
        sense(self.from, self.to)
    }

    /// About how long the piece is: its range of parameters times the speed at its start.
    fn length(&self) -> f64 {
        (self.to - self.from).abs() * self.curve.derivative(self.from).length()
    }

    /// Whether this piece is the one that is followed beside `other`: the shorter one by [`Departure::length`].
    fn is_shorter_than(&self, other: &Departure) -> bool {
        compare_exact(
            self.length(),
            other.length(),
            "two estimates of a length: the shorter piece is followed, and of two about as long either would do",
        ) != Ordering::Greater
    }

    /// On which side of `other`, which leaves the same point in the same direction, this piece runs: `Greater` to the
    /// left of it, seen along both, `Less` to the right, `Within` if the two lie on each other within the constraint
    /// resolution as far as the shorter one goes.
    ///
    /// The shorter piece is followed away from the point in steps that double, from half the way on at which the angle
    /// and the curvatures part the two, or from the linear resolution on where these do not over its length, until they
    /// have parted ([`PARTED`]); the side they have parted to tells. Closer to the point the side is noise: where
    /// two curves touch or cross at a flat angle, the point is only as sure as the resolution over that angle. Farther
    /// away they may bend back and tell of something else. Where they part nowhere, the area between them does, over
    /// the length of the shorter one ([`area_sense`]): curves that close may change sides without a crossing that is
    /// told apart from a touch, and the area has the same sense from either end of both.
    ///
    /// # Cost
    /// Per step an evaluation of the one and a projection onto the other: mostly two steps, log₂(length / resolution)
    /// at most (20 for 10 m), and [`AREA_PARTS`] more where they part nowhere.
    fn side_of(&self, other: &Departure) -> Comparison {
        let is_shorter = self.is_shorter_than(other);
        let (followed, beside) = if is_shorter { (self, other) } else { (other, self) };
        // The side as seen from the piece `self`.
        let seen = |side: Comparison| if is_shorter { side } else { side.reverse() };
        // Half the way at which the angle and the curvatures part them.
        let angle = (unroll(other.angle, self.angle, TAU) - self.angle).abs();
        let told = second_order_step(PARTED, -angle, (other.curvature - self.curvature).abs()) / 2.0;
        let length = followed.length();
        let start = match compare_exact(
            told,
            length,
            "where a search starts: past the end of the piece the two orders tell nothing",
        ) {
            Ordering::Less => told,
            Ordering::Equal | Ordering::Greater => LINEAR_RESOLUTION,
        };
        let mut halvings = 0;
        let mut share = 1.0;
        while classify(length * share, start) == Comparison::Greater {
            halvings += 1;
            share /= 2.0;
        }
        for _ in 0..=halvings {
            match classify(followed.across(share, beside).0, PARTED) {
                Comparison::Within => share *= 2.0,
                side => return seen(side),
            }
        }
        // By the trapezoids, whose ends lie on the other piece.
        let (mut area, mut length) = (0.0, 0.0);
        for k in 1..AREA_PARTS {
            let (across, speed) = followed.across(part_bound(0.0, 1.0, AREA_PARTS, k), beside);
            area += across * speed;
            length += speed;
        }
        seen(area_sense(area, length))
    }

    /// How far to the left of `beside`, seen along that, this piece lies at the share `share` of it, and how fast it
    /// runs there per share. No distance (0) at a cusp of `beside`, which has no sides there.
    ///
    /// # Cost
    /// An evaluation of the one and a projection onto the other.
    fn across(&self, share: f64, beside: &Departure) -> (f64, f64) {
        let at = self.curve.derivatives(self.from + (self.to - self.from) * share, 1);
        let (low, high) = Range::spanning(beside.from, beside.to).ends();
        let (foot, _) = beside.curve.project(at.at(0), low, high);
        let there = beside.curve.derivatives(foot, 1);
        let along = (there.at(1) * beside.sense()).normalized();
        let across = along.map_or(0.0, |along| along.cross(at.at(0) - there.at(0)).z);
        (across, at.at(1).length() * (self.to - self.from).abs())
    }
}

/// The indices of `departures` in counterclockwise order, starting at the x axis, or before it at departures in one
/// direction that span it (the order at a node is cyclic). Of two departures in the same direction the one that runs on
/// to the left of the other lies further counterclockwise ([`Departure::side_of`]), of any other two the one with the
/// larger angle.
///
/// Two directions are the same where the angle between them is flat ([`FLAT`]) or within [`is_tangent_within`] at the
/// linear resolution, the resolution of the decisions about the position of the regions: a point of contact of two
/// curves is only found to within that, so its parameters are good to about the square root of it (a circle touching an
/// ellipse: 4·10⁻⁹ in the parameter, 10² times the angular resolution), and the angles there are noise. Neither the
/// angle nor the curvature tells there which lies where: a curve may cross another one at a flat angle where it changes
/// the side it bends to. Where the two run on does.
///
/// To leave in the same direction is no transitive relation: a strongly curved departure does so with two that do not
/// with each other. The order agrees with the rule for every pair wherever one does ([`settle`]), so the noise of an
/// angle does not decide.
///
/// # Errors
/// The indices of two departures in one direction that lie on each other as far as the shorter one goes.
///
/// # Cost
/// O(k log k) for k departures and O(c²) for every c of them that follow each other as closely as the most and the
/// least curved one may to leave in the same direction (mostly c = 1), with the side of each other for the pairs that
/// do; one allocation, and two per such run.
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
    let mut turned: Vec<f64> = departures.iter().map(|d| d.angle).collect();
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
    let may_touch = |before: f64, after: f64| is_same_direction(after - before, spread);
    // A run across the x axis: the departures just above it join those just below, a full turn on.
    if let (Some(&first), Some(&last)) = (order.first(), order.last())
        && first != last
        && may_touch(turned[last], turned[first] + TAU)
        && let Some(split) = (1..order.len()).find(|&k| !may_touch(turned[order[k - 1]], turned[order[k]]))
    {
        for &i in &order[..split] {
            turned[i] += TAU;
        }
        order.rotate_left(split);
    }
    for run in order.chunk_by_mut(|&i, &j| may_touch(turned[i], turned[j])) {
        settle(run, departures, &turned)?;
    }
    Ok(order)
}

/// The two of `departures` that run most closely along each other, of those that leave in the same direction (see
/// [`counterclockwise`]): how far apart they come over the length of the shorter one, and their indices. None where no
/// two leave in the same direction.
///
/// # Cost
/// O(k²) for k departures, and [`AREA_PARTS`] projections for each pair that leaves in the same direction.
pub(crate) fn closest(departures: &[Departure]) -> Option<(f64, (usize, usize))> {
    let pairs = (1..departures.len()).flat_map(|j| (0..j).map(move |i| (i, j)));
    pairs
        .filter_map(|(i, j)| {
            let (a, b) = (&departures[i], &departures[j]);
            let angle = unroll(b.angle, a.angle, TAU) - a.angle;
            is_same_direction(angle.abs(), (b.curvature - a.curvature).abs()).then(|| {
                let (followed, beside) = if a.is_shorter_than(b) { (a, b) } else { (b, a) };
                let apart =
                    (1..=AREA_PARTS).map(|k| followed.across(part_bound(0.0, 1.0, AREA_PARTS, k), beside).0.abs());
                (
                    largest_exact(apart, 0.0, "how far two pieces come apart, a measure to choose by"),
                    (i, j),
                )
            })
        })
        .min_by(|x, y| compare_exact(x.0, y.0, "the closest of a few pairs: of equal ones either would do"))
}

/// Whether two curves that leave one point at the angle `angle` to each other with curvatures that differ by
/// `curvature_difference` leave it in the same direction ([`counterclockwise`]).
fn is_same_direction(angle: f64, curvature_difference: f64) -> bool {
    classify(angle, FLAT) == Comparison::Within || is_tangent_within(angle, curvature_difference, LINEAR_RESOLUTION)
}

/// Orders `run`, indices of `departures` sorted by their angles `turned`, by the rule of [`counterclockwise`]: one
/// after the other that of those that no other one left surely precedes, by a smaller angle in another direction, which
/// has the fewest others of these to its right.
///
/// If there is an order that agrees with the rule for every pair, this is the one: its first departure is preceded by
/// none. There is none only where of three departures the one in the middle leaves in the same direction as each of the
/// others and these two do not, or where the sides of three go around by noise; then those in different directions are
/// ordered by angle.
///
/// # Errors
/// The indices of two departures in one direction that lie on each other.
///
/// # Cost
/// O(c³) for c departures, with the side of each other for the pairs in one direction; two allocations where there is
/// more than one.
fn settle(run: &mut [usize], departures: &[Departure], turned: &[f64]) -> Result<(), (usize, usize)> {
    if run.len() < 2 {
        return Ok(());
    }
    let count = run.len();
    // How many of those left surely precede each, and per pair whether the first lies to the right of the second.
    let mut preceding = vec![0_usize; count];
    let mut is_right = vec![false; count * count];
    let are_beside = |i: usize, j: usize| {
        is_same_direction(turned[j] - turned[i], departures[j].curvature - departures[i].curvature)
    };
    for (l, &j) in run.iter().enumerate() {
        for (k, &i) in run[..l].iter().enumerate() {
            if !are_beside(i, j) {
                preceding[l] += 1;
                continue;
            }
            match departures[i].side_of(&departures[j]) {
                Comparison::Within => return Err((i, j)),
                Comparison::Less => is_right[k * count + l] = true,
                Comparison::Greater => is_right[l * count + k] = true,
            }
        }
    }
    let sorted = run.to_vec();
    // The places in `sorted` of those left, by angle.
    let mut left: Vec<usize> = (0..count).collect();
    for placed in run.iter_mut() {
        let first = left.iter().copied().filter(|&k| preceding[k] == 0);
        let next = first
            .clone()
            .min_by_key(|&k| first.clone().filter(|&l| is_right[l * count + k]).count())
            .expect("nothing precedes the one with the smallest angle of those left");
        left.retain(|&k| k != next);
        for &k in left.iter().filter(|&&k| k > next) {
            if !are_beside(sorted[next], sorted[k]) {
                preceding[k] -= 1;
            }
        }
        *placed = sorted[next];
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;
    use std::sync::Arc;

    use pm_geometry::{Circle, Frame, KnotVector, Line, NurbsCurve};
    use pm_numerics::{SplitMix64, cos, sin};

    use super::*;

    /// A piece of a curve that leaves the origin: the curve, the parameter there and that at its other end.
    type Piece = (Curve, f64, f64);

    fn circle(center: Vec3, radius: f64) -> Curve {
        Curve::Circle(Circle::new(
            Frame::new(center, Vec3::Z, Vec3::X).expect("not parallel"),
            radius,
        ))
    }

    /// A piece of 1 mm that leaves the origin at this angle with this curvature: of a line or a circle.
    fn at(angle: f64, curvature: f64) -> Piece {
        let along = Vec3::new(cos(angle), sin(angle), 0.0);
        if curvature == 0.0 {
            return (Curve::Line(Line::new(Vec3::ZERO, along)), 0.0, 1.0);
        }
        // To the left of the way lies the centre of a curve that bends to the left; the other one runs clockwise.
        let left = Vec3::new(-along.y, along.x, 0.0);
        let frame = Frame::new(left * (1.0 / curvature), Vec3::Z, left * -curvature).expect("not parallel");
        let circle = Circle::new(frame, 1.0 / curvature.abs());
        (Curve::Circle(circle), 0.0, curvature)
    }

    fn departures(pieces: &[Piece]) -> Vec<Departure<'_>> {
        pieces
            .iter()
            .map(|(curve, from, to)| departure(curve, *from, *to))
            .collect()
    }

    fn order(pieces: &[Piece]) -> Result<Vec<usize>, (usize, usize)> {
        counterclockwise(&departures(pieces))
    }

    #[test]
    fn departures_measure_angle_and_curvature() {
        let measured = |curve: &Curve, from: f64, to: f64| {
            let d = departure(curve, from, to);
            (d.angle, d.curvature)
        };
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert_eq!(measured(&line, 0.0, 1.0), (0.0, 0.0));
        let (angle, curvature) = measured(&line, 1.0, 0.0);
        assert!((angle - PI).abs() < 1e-15 && curvature == 0.0);
        let c = circle(Vec3::new(0.0, 2.0, 0.0), 2.0);
        let (angle, curvature) = measured(&c, -PI / 2.0, 0.0);
        assert!(angle.abs() < 1e-15 && (curvature - 0.5).abs() < 1e-15);
        let (angle, curvature) = measured(&c, -PI / 2.0, -PI);
        assert!((angle - PI).abs() < 1e-15 && (curvature + 0.5).abs() < 1e-15);
        for (angle, curvature) in [(1.0, 0.0), (2.0, 0.3), (5.0, -0.7)] {
            let (curve, from, to) = at(angle, curvature);
            let (is, bends) = measured(&curve, from, to);
            assert!((is - angle).abs() < 1e-14 && (bends - curvature).abs() < 1e-14);
            assert!(curve.eval(from).length() < 1e-14);
        }
    }

    #[test]
    fn touching_curves_are_ordered_by_the_side_they_run_on() {
        // A line along +x and two circles above it touching it at the origin: the smaller bends more to the left.
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let big = circle(Vec3::new(0.0, 2.0, 0.0), 2.0);
        let small = circle(Vec3::new(0.0, 1.0, 0.0), 1.0);
        let pieces = [
            (small.clone(), -PI / 2.0, 0.0),
            (line.clone(), 0.0, 5.0),
            (big, -PI / 2.0, 0.0),
            (line, 0.0, -1.0),
        ];
        assert_eq!(order(&pieces), Ok(vec![1, 2, 0, 3]));
        let twice = [(small.clone(), -PI / 2.0, 0.0), (small, -PI / 2.0, 1.0)];
        assert_eq!(
            order(&twice),
            Err((0, 1)),
            "they lie on each other as far as the shorter one goes"
        );
    }

    #[test]
    fn a_curve_that_crosses_a_line_at_a_flat_angle_is_ordered_by_where_it_runs() {
        // y = a·x + b·x² + c·x³ for x from −5 to 5. At the origin it is as good as tangent to the x axis for its
        // curvature 2b, and with that it would come back to it 0.05 on. It does not, as c·x² outweighs b·x.
        let (a, b, c) = (5e-5, 1e-3, 0.02);
        assert!(is_tangent_within(a, 2.0 * b, LINEAR_RESOLUTION) && b * b < 4.0 * a * c);
        for turned in [1.0, -1.0] {
            let ends = [-5.0, 5.0];
            let points = [[0, 0, 0], [0, 0, 1], [0, 1, 1], [1, 1, 1]].map(|at| {
                let [x, y, z] = at.map(|k: usize| ends[k]);
                let height = a * (x + y + z) / 3.0 + b * (x * y + y * z + z * x) / 3.0 + c * x * y * z;
                Vec3::new((x + y + z) / 3.0, turned * height, 0.0)
            });
            let knots = KnotVector::new(3, [[0.0; 4], [1.0; 4]].concat(), false).expect("one span");
            let cubic = NurbsCurve::new(Arc::new(knots), points.to_vec(), vec![1.0; 4]).expect("regular");
            let cubic = Curve::Nurbs(cubic.into());
            let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
            let pieces = [
                (line.clone(), 0.0, 5.0),
                (cubic.clone(), 0.5, 1.0),
                (line, 0.0, -5.0),
                (cubic, 0.5, 0.0),
            ];
            let found = order(&pieces).expect("they part");
            let first = found.iter().position(|&k| k == 0).expect("all are ordered");
            let from_the_line: Vec<usize> = (0..4).map(|k| found[(first + k) % 4]).collect();
            let expected = if turned == 1.0 { [0, 1, 2, 3] } else { [0, 3, 2, 1] };
            assert_eq!(from_the_line, expected);
        }
    }

    #[test]
    fn a_strongly_curved_departure_between_two_lines_does_not_join_them() {
        // The arc of r = 1 is tangent to each line within its opening of about 2.2e-3, the lines 0.004 apart are not
        // tangent to each other: they are not equal in curvature. The arc lies beside both, on the side it bends to:
        // it crosses the line there 0.004 on, and is nowhere further than 2e-6 from it before.
        let d = [at(0.0, 0.0), at(0.002, 1.0), at(0.004, 0.0)];
        assert_eq!(order(&d), Ok(vec![0, 2, 1]));
        let d = [at(0.0, 0.0), at(0.002, -1.0), at(0.004, 0.0)];
        assert_eq!(order(&d), Ok(vec![1, 0, 2]));
    }

    #[test]
    fn a_touch_is_ordered_by_its_sides_when_its_angles_are_noise() {
        // Two circles touching from opposite sides, as found by an intersection: the angles differ by much more than
        // the angular resolution and by far less than the opening of the zone of the touch.
        let noise = 5e-9;
        let d = [at(PI / 2.0 + noise, 0.02), at(PI / 2.0, -0.01)];
        assert_eq!(order(&d), Ok(vec![1, 0]));
        let d = [at(PI / 2.0 - noise, 0.02), at(PI / 2.0, -0.01)];
        assert_eq!(order(&d), Ok(vec![1, 0]), "the noise can have either sign");
    }

    #[test]
    fn the_noise_of_an_angle_does_not_decide_between_touches_that_are_no_group() {
        // Two circles bend to the right 3e-5 apart in angle, a third one bends to the left and touches both. Whichever
        // of the last two has the larger angle by noise, the one that bends to the left lies beside the other two.
        for noise in [-1e-10, -1e-16, 0.0, 1e-16, 1e-10] {
            // Beside the x axis and across it.
            for (first, second) in [(1.0, 1.0 + 3e-5), (TAU - 1e-5, 2e-5)] {
                let d = [at(first, -0.02), at(second, -0.02), at(second + noise, 0.02)];
                assert_eq!(order(&d), Ok(vec![0, 1, 2]), "noise {noise} at {first}");
            }
        }
    }

    #[test]
    fn the_order_agrees_with_the_rule_for_every_pair_wherever_one_does() {
        let mut random = SplitMix64::new(1);
        let (mut agreed, mut chains) = (0, 0);
        for _ in 0..20_000 {
            // Angles around the opening of the curvatures, √(κ·tol/2) ≤ 3.2e-3.
            let pieces: Vec<Piece> = (0..5)
                .map(|_| at(1.0 + random.between(0.0, 6e-3), random.between(-1.0, 1.0)))
                .collect();
            let d = departures(&pieces);
            let precedes = |i: usize, j: usize| {
                let (a, b) = (d[i], d[j]);
                match is_same_direction(b.angle - a.angle, b.curvature - a.curvature) {
                    true => a.side_of(&b) == Comparison::Less,
                    false => a.angle < b.angle,
                }
            };
            // An order that agrees with every pair has as many before each as the pairs say, each number once.
            let mut wins: Vec<usize> = (0..5)
                .map(|j| (0..5).filter(|&i| i != j && precedes(i, j)).count())
                .collect();
            let order = counterclockwise(&d).expect("none lie on each other");
            wins.sort_unstable();
            let is_agreed = (0..5).all(|k| (0..k).all(|l| precedes(order[l], order[k])));
            assert_eq!(is_agreed, wins == [0, 1, 2, 3, 4], "{d:?}");
            // In any case those in different directions keep the order of their angles.
            for (k, &j) in order.iter().enumerate() {
                for &i in &order[..k] {
                    let is_same = is_same_direction(d[j].angle - d[i].angle, d[j].curvature - d[i].curvature);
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
        assert_eq!(order(&d), Ok(vec![1, 0]));
    }

    #[test]
    fn a_touch_across_the_x_axis_stays_one_group_in_cyclic_order() {
        let noise = 5e-9;
        let d = [at(noise, -0.01), at(1.0, 0.0), at(TAU - noise, 0.02), at(3.0, 0.0)];
        // From the group across the axis on: first the one that bends less, then the other, then the rest by angle.
        assert_eq!(order(&d), Ok(vec![1, 3, 0, 2]));
    }
}
