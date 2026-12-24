//! Tests of the projection onto random curves of every kind the general way searches, against a dense search of the
//! whole curve: that the foot it finds is the nearest place, whatever the curve does between two start values.

use std::sync::Arc;

use pm_geometry::{
    CubicEnds, Curve, CurveEval, Cylinder, Frame, KnotVector, NurbsCurve, NurbsCurve2, PCurve, Surface, SurfaceCurve,
};
use pm_numerics::{SplitMix64, Vec2, Vec3};

use super::{PreparedCurve, lowest_between};
use crate::NEARER_FOOT_MARGIN;

/// The kinds of curves without a closed form.
#[derive(Clone, Copy, Debug)]
enum Kind {
    Interpolated,
    Polynomial,
    Rational,
    OnCylinder,
}

/// Places of a curve the dense search takes before it refines: 2,000, a few hundred per span.
const DENSE_PLACES: usize = 2000;

/// How far the foot on a NURBS curve may lie beyond the nearest place, in mm: the margin of the proof and what the
/// dense search leaves.
const PROVEN: f64 = 2.0 * NEARER_FOOT_MARGIN;

/// How far the foot on a curve of a cylinder may lie beyond the nearest place, in mm: what the cubic pieces stray from
/// curves of this size, some hundredths; the basins between two start values are up to a few millimetres deep.
const BY_PIECES: f64 = 2e-2;

fn vector(random: &mut SplitMix64, size: Vec3) -> Vec3 {
    Vec3::new(
        random.between(-size.x, size.x),
        random.between(-size.y, size.y),
        random.between(-size.z, size.z),
    )
}

/// A random curve with its range. Its points lie far apart in no order, half of them in a flat strip, so that it turns
/// sharply; a draw that gives no regular curve is drawn again.
fn random_curve(random: &mut SplitMix64, kind: Kind) -> (Curve, (f64, f64)) {
    let size = if random.below(2) == 0 {
        Vec3::new(50.0, 12.0, 0.0)
    } else {
        Vec3::new(50.0, 50.0, 50.0)
    };
    loop {
        let nurbs = match kind {
            Kind::Interpolated => {
                let mut nodes = vec![0.0];
                for i in 0..2 + random.below(5) as usize {
                    nodes.push(nodes[i] + random.between(0.1, 0.5));
                }
                let values: Vec<Vec3> = nodes.iter().map(|_| vector(random, size)).collect();
                NurbsCurve::interpolating(&nodes, &values, CubicEnds::Open([None, None])).ok()
            }
            Kind::Polynomial | Kind::Rational => {
                let (degree, spans) = (3 + random.below(4) as usize, 1 + random.below(4) as usize);
                let knots = KnotVector::clamped_uniform(degree, spans).expect("valid knots");
                let points: Vec<Vec3> = (0..degree + spans).map(|_| vector(random, size)).collect();
                let weights = match kind {
                    Kind::Rational => points.iter().map(|_| random.between(0.3, 3.0)).collect(),
                    _ => Vec::new(),
                };
                NurbsCurve::new(knots.into(), points, weights).ok()
            }
            Kind::OnCylinder => {
                let knots = KnotVector::clamped_uniform(3, 3).expect("valid knots");
                let points = (0..6)
                    .map(|_| Vec2::new(random.between(0.0, 5.0), random.between(-30.0, 30.0)))
                    .collect();
                let Ok(path) = NurbsCurve2::new(knots.into(), points, Vec::new()) else {
                    continue;
                };
                let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
                let on = Surface::Cylinder(Cylinder::new(frame, 20.0));
                let curve = SurfaceCurve::new(on, PCurve::Nurbs2(Arc::new(path)));
                return (Curve::Surface(Arc::new(curve)), (0.0, 1.0));
            }
        };
        if let Some(nurbs) = nurbs {
            let range = nurbs.knots().range();
            return (Curve::Nurbs(Arc::new(nurbs)), range);
        }
    }
}

/// The distance of `point` from `curve`, whose points at even places are `places`: every place that is a local minimum
/// among them and not farther than the nearest by more than a unit is refined by thirds.
fn distance_by_search(curve: &Curve, places: &[(f64, Vec3)], point: Vec3) -> f64 {
    let distances: Vec<f64> = places.iter().map(|(_, at)| point.dist(*at)).collect();
    let nearest = distances.iter().copied().fold(f64::INFINITY, f64::min);
    let last = places.len() - 1;
    (0..=last)
        .filter(|&i| {
            distances[i] <= nearest + 1.0
                && (i == 0 || distances[i] <= distances[i - 1])
                && (i == last || distances[i] <= distances[i + 1])
        })
        .map(|i| {
            let (mut a, mut b) = (places[i.saturating_sub(1)].0, places[(i + 1).min(last)].0);
            for _ in 0..80 {
                let (x, y) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
                if point.dist(curve.eval(x)) < point.dist(curve.eval(y)) {
                    b = y;
                } else {
                    a = x;
                }
            }
            point.dist(curve.eval((a + b) / 2.0)).min(distances[i])
        })
        .fold(f64::INFINITY, f64::min)
}

/// Projects points on, near and far from 150 random curves of a kind, by the general way and continued from a place
/// anywhere on the curve, and compares each distance with the dense search, from which it may be `off`.
fn projections_are_nearest(kind: Kind, seed: u64, off: f64) {
    let mut random = SplitMix64::new(seed);
    let mut wrong = Vec::new();
    for _ in 0..150 {
        let (curve, (t0, t1)) = random_curve(&mut random, kind);
        let places: Vec<(f64, Vec3)> = (0..=DENSE_PLACES)
            .map(|i| t0 + (t1 - t0) * i as f64 / DENSE_PLACES as f64)
            .map(|t| (t, curve.eval(t)))
            .collect();
        let onto = PreparedCurve::new(&curve, t0, t1);
        for i in 0..30 {
            let on = curve.eval(random.between(t0, t1));
            let (point, known) = match i % 3 {
                0 => (on, Some(0.0)),
                1 => (on + vector(&mut random, Vec3::new(3.0, 3.0, 3.0)), None),
                _ => (vector(&mut random, Vec3::new(80.0, 80.0, 80.0)), None),
            };
            let nearest = known.unwrap_or_else(|| distance_by_search(&curve, &places, point));
            let continued = onto.project_near(point, random.between(t0, t1));
            for (t, distance) in [Some(onto.project(point)), continued].into_iter().flatten() {
                assert!(
                    (point.dist(curve.eval(t)) - distance).abs() < 1e-9,
                    "the distance of the foot"
                );
                if distance > nearest + off {
                    wrong.push((point, t, distance, nearest));
                }
            }
        }
    }
    assert!(
        wrong.is_empty(),
        "{} not the nearest, first {:?}",
        wrong.len(),
        wrong[0]
    );
}

#[test]
fn the_foot_on_an_interpolated_spline_is_the_nearest_place() {
    projections_are_nearest(Kind::Interpolated, 1, PROVEN);
}

#[test]
fn the_foot_on_a_polynomial_spline_is_the_nearest_place() {
    projections_are_nearest(Kind::Polynomial, 2, PROVEN);
}

#[test]
fn the_foot_on_a_rational_spline_is_the_nearest_place() {
    projections_are_nearest(Kind::Rational, 3, PROVEN);
}

#[test]
fn the_foot_on_a_curve_of_a_cylinder_is_the_nearest_place() {
    projections_are_nearest(Kind::OnCylinder, 4, BY_PIECES);
}

/// A spline of three spans that turns sharply in the first.
fn sharp_spline() -> Curve {
    let points = [(43.094, -0.987), (-12.65, 10.406), (50.482, -6.151), (-38.186, 4.521)];
    let points = points.map(|(x, y)| Vec3::new(x, y, 0.0));
    let nurbs = NurbsCurve::interpolating(&[0.0, 0.3, 0.7, 1.0], &points, CubicEnds::Open([None, None]));
    Curve::Nurbs(Arc::new(nurbs.expect("regular")))
}

#[test]
fn a_point_of_a_sharply_turning_spline_is_its_own_foot() {
    // The start value nearest to it lies where the distance is concave, from where Newton runs away from the foot.
    let curve = sharp_spline();
    let (t, distance) = PreparedCurve::new(&curve, 0.0, 1.0).project(curve.eval(0.24));
    assert!((t - 0.24).abs() < 1e-9 && distance < 1e-9, "at {t}, {distance} off");
}

#[test]
fn the_lowest_place_is_found_from_both_sides_and_lies_not_farther_than_the_start() {
    let curve = sharp_spline();
    let point = curve.eval(0.24);
    for (from, other) in [(0.2625, 0.225), (0.225, 0.2625)] {
        let foot = lowest_between(&curve, point, (from, curve.derivatives(from, 2)), other);
        assert!((foot.t - 0.24).abs() < 1e-9 && foot.d < 1e-9, "from {from}: {foot:?}");
    }
    // Beyond the turn the distance rises again and falls towards the end: the minimum beside the start is found, or
    // one lower, never one farther than the start.
    let mut random = SplitMix64::new(5);
    let mut tried = 0;
    for _ in 0..2000 {
        let point = vector(&mut random, Vec3::new(60.0, 20.0, 5.0));
        let (from, other) = (random.between(0.0, 1.0), random.between(0.0, 1.0));
        let at = curve.derivatives(from, 2);
        let slope = at.squared_distance_derivatives(point).0;
        let distance = point.dist(at.at(0));
        if slope * (other - from) < 0.0 && point.dist(curve.eval(other)) >= distance {
            tried += 1;
            let foot = lowest_between(&curve, point, (from, at), other);
            assert!(foot.d <= distance, "{point:?} from {from} to {other}: {foot:?}");
            assert!((foot.t - from) * (foot.t - other) <= 0.0, "beyond the part: {foot:?}");
        }
    }
    assert!(tried > 100, "only {tried} parts");
}
