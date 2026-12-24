//! Tests of the projection onto random surfaces that turn sharply, against the points of the surface themselves and a
//! dense grid: that the foot is the nearest place, whatever the surface does between two start values.

use std::sync::Arc;

use pm_geometry::{Curve, CurveEval, ExtrusionSurface, KnotVector, NurbsCurve, NurbsSurface, Surface, SurfaceEval};
use pm_numerics::{Box2, SplitMix64, Vec2, Vec3, cos, sin};

use super::{General, is_minimum_at, lowest_about, project_general};
use crate::NEARER_FOOT_MARGIN;

/// Places of a surface in each direction the dense grid takes.
const DENSE_ROWS: usize = 60;

/// How far the foot may lie beyond the nearest place, in mm: the margin of the proof.
const PROVEN: f64 = 2.0 * NEARER_FOOT_MARGIN;

/// The kinds of surfaces, each made of a random spline that turns sharply.
#[derive(Clone, Copy, Debug)]
enum Kind {
    /// The spline extruded along z.
    Extruded,
    /// Copies of the spline over each other, each turned further, as the rows of points of a NURBS surface.
    Twisted,
    /// The same with random weights.
    Rational,
}

fn vector(random: &mut SplitMix64, size: Vec3) -> Vec3 {
    Vec3::new(
        random.between(-size.x, size.x),
        random.between(-size.y, size.y),
        random.between(-size.z, size.z),
    )
}

/// A random spline whose points lie in a flat strip in no order, so that it turns sharply.
fn random_profile(random: &mut SplitMix64) -> NurbsCurve {
    let (degree, spans) = (3 + random.below(3) as usize, 1 + random.below(3) as usize);
    let knots = KnotVector::clamped_uniform(degree, spans).expect("valid knots");
    loop {
        let points = (0..degree + spans)
            .map(|_| vector(random, Vec3::new(50.0, 12.0, 4.0)))
            .collect();
        if let Ok(profile) = NurbsCurve::new(knots.clone().into(), points, Vec::new()) {
            return profile;
        }
    }
}

/// A random surface with its range; a draw that gives no regular surface is drawn again.
fn random_surface(random: &mut SplitMix64, kind: Kind) -> (Surface, Box2) {
    loop {
        let profile = random_profile(random);
        let (t0, t1) = profile.knots().range();
        if matches!(kind, Kind::Extruded) {
            let surface = ExtrusionSurface::new(Curve::Nurbs(Arc::new(profile)), Vec3::Z);
            let range = Box2::new(Vec2::new(t0, 0.0), Vec2::new(t1, 20.0));
            return (Surface::Extrusion(Arc::new(surface)), range);
        }
        let mut points = Vec::new();
        for p in profile.points() {
            for row in 0..4 {
                let (turn, height) = (0.15 * f64::from(row), 7.0 * f64::from(row));
                let (x, y) = (p.x * cos(turn) - p.y * sin(turn), p.x * sin(turn) + p.y * cos(turn));
                points.push(Vec3::new(x, y, p.z + height));
            }
        }
        let weights = match kind {
            Kind::Rational => points.iter().map(|_| random.between(0.5, 2.0)).collect(),
            Kind::Extruded | Kind::Twisted => Vec::new(),
        };
        let rows = KnotVector::clamped_uniform(3, 1).expect("valid knots");
        if let Ok(surface) = NurbsSurface::new(profile.knots().clone(), rows.into(), points, weights) {
            let range = Box2::new(Vec2::new(t0, 0.0), Vec2::new(t1, 1.0));
            return (Surface::Nurbs(Arc::new(surface)), range);
        }
    }
}

/// Projects points on, near and far from 60 random surfaces of a kind. A point of the surface is its own foot; no foot
/// is farther than a place of the dense grid.
fn projections_are_nearest(kind: Kind, seed: u64) {
    let mut random = SplitMix64::new(seed);
    let mut wrong = Vec::new();
    for _ in 0..60 {
        let (surface, range) = random_surface(&mut random, kind);
        let size = range.max - range.min;
        let place = |x: f64, y: f64| range.min + Vec2::new(size.x * x, size.y * y);
        let grid: Vec<Vec3> = (0..=DENSE_ROWS)
            .flat_map(|i| (0..=DENSE_ROWS).map(move |j| (i, j)))
            .map(|(i, j)| place(i as f64 / DENSE_ROWS as f64, j as f64 / DENSE_ROWS as f64))
            .map(|at| surface.eval(at.x, at.y))
            .collect();
        let onto = General::new(&surface, range);
        for i in 0..40 {
            let at = place(random.unit(), random.unit());
            let on = surface.eval(at.x, at.y);
            let (point, known) = match i % 4 {
                0 | 1 => (on, 0.0),
                2 => (on + vector(&mut random, Vec3::new(3.0, 3.0, 3.0)), f64::INFINITY),
                _ => (vector(&mut random, Vec3::new(60.0, 30.0, 30.0)), f64::INFINITY),
            };
            let nearest = grid.iter().map(|p| p.dist(point)).fold(known, f64::min);
            let (foot, distance) = onto.project(&surface, point, range);
            assert!(range.contains(foot), "{foot:?} in the range");
            assert!((point.dist(surface.eval(foot.x, foot.y)) - distance).abs() < 1e-9);
            if distance > nearest + PROVEN {
                wrong.push((point, foot, distance, nearest));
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
fn the_foot_on_an_extruded_spline_is_the_nearest_place() {
    projections_are_nearest(Kind::Extruded, 1);
}

#[test]
fn the_foot_on_a_twisted_spline_surface_is_the_nearest_place() {
    projections_are_nearest(Kind::Twisted, 2);
}

#[test]
fn the_foot_on_a_rational_spline_surface_is_the_nearest_place() {
    projections_are_nearest(Kind::Rational, 3);
}

/// A trough along y over [0, 1] × [0, 10], its profile with a valley on either side of a ridge, the right one deeper.
fn trough() -> (Surface, Box2) {
    let profile = [(-3.0, 4.0), (-2.0, -6.0), (0.0, 9.0), (2.0, -8.0), (3.0, 4.0)];
    let points = profile.map(|(x, z)| Vec3::new(x, 0.0, z)).to_vec();
    let curve = Curve::Nurbs(NurbsCurve::bezier(points).expect("regular").into());
    let range = Box2::new(Vec2::ZERO, Vec2::new(1.0, 10.0));
    (Surface::Extrusion(ExtrusionSurface::new(curve, Vec3::Y).into()), range)
}

#[test]
fn the_lowest_place_about_a_start_on_a_ridge_is_a_minimum_not_farther_than_the_start() {
    let (surface, range) = trough();
    let (below, cell) = (Vec3::new(0.0, 4.0, -30.0), Vec2::new(0.125, 1.25));
    for (x, y) in [
        (0.5, 4.0),
        (0.48, 0.0),
        (0.55, 9.0),
        (0.0, 10.0),
        (1.0, 0.0),
        (0.2, 4.0),
    ] {
        let distance = below.dist(surface.eval(x, y));
        let (at, lowest) = lowest_about(&surface, below, (Vec2::new(x, y), distance), cell, range);
        assert!(lowest <= distance && range.contains(at), "from ({x}, {y}): {at:?}");
        assert!(is_minimum_at(&surface, below, at, range), "from ({x}, {y}): {at:?}");
        assert!((at.y - 4.0).abs() < 1e-6, "from ({x}, {y}): {at:?}");
    }
}

#[test]
fn a_minimum_is_told_from_a_ridge_a_slope_and_a_side() {
    let (surface, range) = trough();
    let below = Vec3::new(0.0, 4.0, -30.0);
    // The feet in the valleys and the one on the ridge between them, where the distance along the profile is largest.
    let start = |x: f64| (Vec2::new(x, 4.0), below.dist(surface.eval(x, 4.0)));
    let cell = Vec2::new(0.02, 0.2);
    let valley = lowest_about(&surface, below, start(0.2), cell, range).0;
    assert!(is_minimum_at(&surface, below, valley, range));
    let ridge = surface
        .foot(below, Vec2::new(0.5, 4.0), range, crate::PROJECTION_TARGET)
        .expect("the ridge is a stationary place");
    assert!((ridge.x - 0.5).abs() < 0.1, "{ridge:?}");
    assert!(!is_minimum_at(&surface, below, ridge, range), "the ridge");
    assert!(!is_minimum_at(&surface, below, Vec2::new(0.3, 4.0), range), "a slope");
    // On the side y = 10 of the range the distance of a point beyond it falls further only beyond the side.
    let beyond = Vec3::new(0.0, 14.0, -30.0);
    let on_the_side = Vec2::new(valley.x, 10.0);
    assert!(is_minimum_at(&surface, beyond, on_the_side, range));
    assert!(
        !is_minimum_at(&surface, below, on_the_side, range),
        "it falls into the range"
    );
}

#[test]
fn a_point_equally_far_from_a_whole_tube_is_projected() {
    // A fitted tube, whose distance from its axis ripples by less than the margin: no place is nearer, at any size.
    let nodes: Vec<f64> = (0..=16).map(f64::from).collect();
    let ring: Vec<Vec3> = nodes
        .iter()
        .map(|t| t * std::f64::consts::TAU / 16.0)
        .map(|angle| Vec3::new(10.0 * cos(angle), 10.0 * sin(angle), 0.0))
        .collect();
    let ends = pm_geometry::CubicEnds::Open([None, None]);
    let ring = Curve::Nurbs(NurbsCurve::interpolating(&nodes, &ring, ends).expect("regular").into());
    let least = (0..=2000).map(|i| ring.eval(f64::from(i) * 16.0 / 2000.0).length());
    let least = least.fold(f64::INFINITY, f64::min);
    let tube = Surface::Extrusion(ExtrusionSurface::new(ring, Vec3::Z).into());
    let range = Box2::new(Vec2::ZERO, Vec2::new(16.0, 5.0));
    let (_, distance) = project_general(&tube, Vec3::Z * 2.0, range);
    assert!((distance - least).abs() < PROVEN, "{distance} against {least}");
}
