//! The tests of the tube of the balls of the blend surfaces the build makes: where a surface lies on its tube, its
//! distance, its gradients and its place, and which blends roll one ball.

use std::f64::consts::{PI, TAU};

use pm_geometry::test_support::blend_fixtures::{circular, seeds, tubes_of};
use pm_geometry::test_support::{motion, plane, reflection, same_value, same_vector, same_vector2};
use pm_geometry::*;
use pm_numerics::*;

use super::tests::{box_round, closed_rim, folding, growing, rim_round};
use crate::prelude::*;

/// How close the tube distance comes to zero on the surface and to the distance from the surface near it: the
/// accuracy of the fit, twice for the error between the places of measurement.
const FIT_MATCH: f64 = 2.0 * pm_numerics::FIT_ACCURACY;

/// The target of a projection, for the reference distances from the surface.
const ACCURACY: f64 = CORRECTOR_TARGET;

/// The blends of [`tubes_of`] as the build makes them.
fn tubes() -> Vec<(BlendSurface, Range, Vec<f64>)> {
    tubes_of([box_round(), rim_round(), closed_rim(), folding().extended(0.0, 3.5)])
}

/// The round of radius `r` of the rim of radius 5 of a cylinder about z with its top plane at height 3, over the
/// whole turn: its centres run on the circle of radius 5 − r at height 3 − r, and for r beyond 2.5 the inner side
/// of its circles reaches past the axis, into the balls on the far side of the rim.
fn wide_rim(r: f64) -> BlendSurface {
    let frame = |origin: Vec3| Frame::new(origin, Vec3::Z, Vec3::X).expect("a frame");
    let top = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 3.0))));
    let mantle = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO), 5.0));
    let rim = Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, 3.0)), 5.0));
    BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(r)),
        rim.clone(),
        0.0,
        2.0 * PI,
        BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
    )
    .expect("a cross section everywhere")
}

/// A space that holds every surface of the tests.
fn everywhere() -> Box3 {
    Box3::new(Vec3::new(-100.0, -100.0, -100.0), Vec3::new(100.0, 100.0, 100.0))
}

/// The arc of the circles of `s` between its contact points at the middle of `us`, a range of v.
fn arc(s: &BlendSurface, us: Range) -> (f64, f64) {
    let section = s.section_at((us.lo() + us.hi()) / 2.0).expect("a cross section");
    let (a, b) = (section.contacts[0].v, section.contacts[1].v);
    (a.min(b), a.max(b))
}

/// The largest depth of the surface over `range` inside the balls of its tube over its range of u: the least tube
/// distance, times σ, at a grid of points, which is 0 on the boundary of the union and negative inside it.
fn deepest(s: &BlendSurface, range: Box2) -> f64 {
    let us = Range::new(range.min.x, range.max.x);
    let steps = 48;
    let mut least = f64::INFINITY;
    for i in 0..=steps {
        for j in 0..=steps {
            let u = range.min.x + (range.max.x - range.min.x) * f64::from(i) / f64::from(steps);
            let v = range.min.y + (range.max.y - range.min.y) * f64::from(j) / f64::from(steps);
            least = least.min(s.tube_distance(s.eval(u, v), us).0 * s.tube_side());
        }
    }
    least
}

#[test]
fn a_surface_whose_tube_does_not_overlap_itself_lies_on_it_and_its_tube_distance_vanishes_there() {
    // The general case against the special one: where the proof holds, the tube distance vanishes on a grid over
    // the surface.
    for (s, us, _) in tubes() {
        let (v0, v1) = arc(&s, us);
        for (lo, hi) in [(v0, v1), (-PI, PI)] {
            let range = Box2::new(Vec2::new(us.lo(), lo), Vec2::new(us.hi(), hi));
            assert!(
                s.on_its_tube(range, &everywhere(), TUBE_PROOF_HALVINGS),
                "{us:?} over [{lo}, {hi}]"
            );
            assert!(deepest(&s, range) > -FIT_MATCH, "{us:?} over [{lo}, {hi}]");
        }
    }
    // A round wider than half the rim: its centres curve more tightly than its radius, but its arc lies on the side
    // away from their centre of curvature, where no ball reaches.
    let wide = wide_rim(3.0);
    let us = Range::new(0.0, 2.0 * PI);
    let (v0, v1) = arc(&wide, us);
    let range = Box2::new(Vec2::new(0.0, v0), Vec2::new(2.0 * PI, v1));
    assert!(wide.on_its_tube(range, &everywhere(), TUBE_PROOF_HALVINGS));
    assert!(deepest(&wide, range) > -FIT_MATCH);
}

#[test]
fn a_surface_inside_the_balls_of_its_own_tube_is_not_proven() {
    // The whole circles of the wide round: their inner side passes the axis, inside the balls of the far side.
    let wide = wide_rim(3.0);
    let range = Box2::new(Vec2::new(0.0, -PI), Vec2::new(2.0 * PI, PI));
    assert!(deepest(&wide, range) < -0.5, "the tube overlaps itself");
    assert!(!wide.on_its_tube(range, &everywhere(), TUBE_PROOF_HALVINGS));
    // Within a space beside the rim, which the inner sides of the circles do not reach, it is proven: the overlap
    // lies beyond it.
    let beside = Box3::new(Vec3::new(4.0, -10.0, -10.0), Vec3::new(10.0, 10.0, 10.0));
    assert!(wide.on_its_tube(range, &beside, TUBE_PROOF_HALVINGS));
    // A part of the turn far from the overlap is proven again.
    let (v0, v1) = arc(&wide, Range::new(0.0, 1.0));
    assert!(wide.on_its_tube(
        Box2::new(Vec2::new(0.0, v0), Vec2::new(1.0, v1)),
        &everywhere(),
        TUBE_PROOF_HALVINGS,
    ));
}

#[test]
fn a_tube_proven_with_fewer_halvings_is_proven_with_more() {
    for (s, us, _) in tubes() {
        let (v0, v1) = arc(&s, us);
        for (lo, hi) in [(v0, v1), (-PI, PI)] {
            let range = Box2::new(Vec2::new(us.lo(), lo), Vec2::new(us.hi(), hi));
            let proven: Vec<bool> = (0..=TUBE_PROOF_HALVINGS)
                .map(|h| s.on_its_tube(range, &everywhere(), h))
                .collect();
            for w in proven.windows(2) {
                assert!(!w[0] || w[1], "{us:?} over [{lo}, {hi}]: {proven:?}");
            }
        }
    }
    // The whole turn of the band towards its fold needs finer cells than those of the spans.
    let (s, us) = (folding().extended(0.0, 3.5), Range::new(0.0, 3.5));
    let range = Box2::new(Vec2::new(us.lo(), -PI), Vec2::new(us.hi(), PI));
    assert!(!s.on_its_tube(range, &everywhere(), 0));
    assert!(s.on_its_tube(range, &everywhere(), TUBE_PROOF_HALVINGS));
    // A tube that overlaps itself is proven with no number of halvings.
    let wide = wide_rim(3.0);
    let range = Box2::new(Vec2::new(0.0, -PI), Vec2::new(2.0 * PI, PI));
    assert!((0..=TUBE_PROOF_HALVINGS).all(|h| !wide.on_its_tube(range, &everywhere(), h)));
}

#[test]
fn a_varying_radius_has_no_tube() {
    assert_eq!(growing().tube_radius(), None);
    assert_eq!(rim_round().tube_radius(), Some(1.0));
}

#[test]
fn the_tube_distance_vanishes_on_the_surface_and_is_its_signed_distance_near_it() {
    // On the surface zero, the gradient the normal there; off it along the normal by less than the radius, the
    // distance from the surface over the whole turn with the sign of the side of the normal.
    for (s, us, places) in tubes() {
        let r = s.tube_radius().expect("a constant radius");
        for &u in &places {
            for v in [-2.8, -1.0, 0.0, 0.6, 2.0, 3.0] {
                let on = s.eval(u, v);
                let n = s.normal(u, v);
                let (d, gradient) = s.tube_distance(on, us);
                assert!(d.abs() < FIT_MATCH, "{d} at ({u}, {v})");
                assert!(
                    gradient.dot(n) > 1.0 - 1e-6,
                    "the gradient {gradient:?} is the normal {n:?}"
                );
                for offset in [0.3 * r, -0.4 * r, 0.05 * r] {
                    let p = on + n * offset;
                    let (d, _) = s.tube_distance(p, us);
                    let region = Box2::new(Vec2::new(us.lo(), -PI), Vec2::new(us.hi(), PI));
                    let (_, distance) = s.nearest(p, region, ACCURACY);
                    assert!((d - offset).abs() < FIT_MATCH, "{d} at {offset} off ({u}, {v})");
                    assert!((d.abs() - distance).abs() < FIT_MATCH, "{d} against {distance}");
                }
            }
        }
    }
}

#[test]
fn the_tube_distance_is_one_lipschitz_with_a_unit_gradient_of_its_slope() {
    for (s, us, places) in tubes() {
        let mut points = Vec::new();
        for &u in &places {
            let centre = s.circle(u).centre;
            for (i, step) in [
                Vec3::new(0.7, -0.2, 0.4),
                Vec3::new(-0.3, 1.1, 0.5),
                Vec3::new(2.0, 0.5, -3.0),
            ]
            .into_iter()
            .enumerate()
            {
                points.push(centre + step * (i as f64 + 0.5));
            }
        }
        for &p in &points {
            let (d, gradient) = s.tube_distance(p, us);
            assert!((gradient.length() - 1.0).abs() < 1e-12, "a unit gradient at {p:?}");
            let h = 1e-6;
            let (ahead, _) = s.tube_distance(p + gradient * h, us);
            assert!(
                ((ahead - d) / h - 1.0).abs() < 1e-3,
                "the slope along the gradient at {p:?}"
            );
            for &q in &points {
                let (e, _) = s.tube_distance(q, us);
                assert!((d - e).abs() <= p.dist(q) + 1e-9, "Lipschitz between {p:?} and {q:?}");
            }
        }
    }
}

#[test]
fn the_foot_on_the_centres_is_that_of_a_dense_walk() {
    for (s, us, places) in tubes() {
        for &u in &places {
            for p in [
                s.eval(u, 0.4) + Vec3::new(0.5, 2.0, -1.0),
                s.circle(u).centre,
                Vec3::new(9.0, -4.0, 2.0),
            ] {
                let (foot, distance) = s.spine_foot(p, us, ACCURACY);
                assert!(us.lo() <= foot && foot <= us.hi(), "{foot} in {us:?}");
                let walk = 20_000;
                let least = (0..=walk)
                    .map(|k| p.dist(s.circle(us.lo() + (us.hi() - us.lo()) * k as f64 / walk as f64).centre))
                    .fold(f64::INFINITY, f64::min);
                assert!(distance <= least + 1e-9, "{p:?}: {distance} against {least}");
            }
        }
    }
}

#[test]
fn the_cone_of_gradients_holds_the_gradients_over_its_box() {
    // Boxes about points off the surface on both sides, near and far, and one about a centre, which has no
    // statement: every gradient of a grid over the box lies in the cone.
    for (s, us, places) in tubes() {
        let r = s.tube_radius().expect("a constant radius");
        for &u in &places {
            let on = s.eval(u, 0.5);
            let n = s.normal(u, 0.5);
            for (offset, size) in [(0.5 * r, 0.1 * r), (-0.5 * r, 0.2 * r), (3.0 * r, r), (0.0, 0.05 * r)] {
                let centre = on + n * offset;
                let bounds = Box3::new(
                    centre - Vec3::new(size, size, size),
                    centre + Vec3::new(size, size, size),
                );
                let cone = s.tube_gradient_cone(&bounds, us);
                assert!(
                    offset == 0.0 || !cone.is_all(),
                    "a box off the centres has a statement at {u}, {offset}"
                );
                let steps = 4;
                for i in 0..=steps {
                    for j in 0..=steps {
                        for k in 0..=steps {
                            let t = Vec3::new(i as f64, j as f64, k as f64) * (1.0 / steps as f64);
                            let span = bounds.max - bounds.min;
                            let p = bounds.min + Vec3::new(span.x * t.x, span.y * t.y, span.z * t.z);
                            let (_, gradient) = s.tube_distance(p, us);
                            assert!(cone.contains(gradient), "{gradient:?} at {p:?} in {cone:?}");
                        }
                    }
                }
            }
            let at_centre = Box3::new(s.circle(u).centre - Vec3::X * 0.01, s.circle(u).centre + Vec3::X * 0.01);
            assert!(
                s.tube_gradient_cone(&at_centre, us).is_all(),
                "a box on the centres has no statement"
            );
        }
    }
}

#[test]
fn the_place_on_the_tube_is_that_of_the_nearest_point_of_the_surface() {
    // The special case against the general one: off the surface along its normal the place is the place of the
    // point, and |d| the distance from the surface found by its projection; beyond the ends of the range there is
    // none.
    for (s, us, places) in tubes() {
        let r = s.tube_radius().expect("a constant radius");
        for &u in &places {
            for v in [-1.0, 0.0, 0.6, 2.0] {
                for offset in [0.3 * r, -0.4 * r, 2.0 * r] {
                    let p = s.eval(u, v) + s.normal(u, v) * offset;
                    let place = s.tube_place(p, us).expect("a foot inside the range");
                    // The normal of the fit is off the radius of the exact ball by up to the accuracy of the fit
                    // over the radius, and the offset moves the point by that angle times its lever, which the
                    // place carries along the centres (of speed at least 1 here) and around the circle.
                    let tolerance = (1.0 + offset.abs() / r) * FIT_MATCH;
                    // The closed tube goes around once per turn of u.
                    let shift = (place.x - u).rem_euclid(TAU);
                    assert!(shift.min(TAU - shift) < tolerance, "u {} against {u}", place.x);
                    let turn = (place.y - v).rem_euclid(TAU);
                    assert!(turn.min(TAU - turn) < tolerance, "v {} against {v}", place.y);
                    let region = Box2::new(Vec2::new(us.lo(), v - 0.5), Vec2::new(us.hi(), v + 0.5));
                    let (_, distance) = s.nearest(p, region, ACCURACY);
                    assert!((s.tube_distance(p, us).0.abs() - distance).abs() < FIT_MATCH);
                    // Both from one foot are the same values within the accuracy of a measurement.
                    let ((d, g), at) = s.tube_distance_and_place(p, us);
                    let (alone, gradient) = s.tube_distance(p, us);
                    let at = at.expect("a foot inside the range");
                    assert!(
                        same_value(d, alone) && same_vector(g, gradient) && same_vector2(at, place),
                        "{:?} against {:?}",
                        ((d, g), at),
                        ((alone, gradient), place)
                    );
                }
            }
        }
        // Beyond the end along the centres, where the ball at the end is nearest; a closed tube over more than a
        // turn has no end there.
        if !s.is_closed() {
            let (_, end) = us.ends();
            let beyond = s.circle(end).centre * 2.0 - s.circle(end - 0.01).centre;
            assert_eq!(s.tube_place(beyond, us), None, "beyond the end of the range");
            assert_eq!(
                s.tube_distance_and_place(beyond, us),
                (s.tube_distance(beyond, us), None)
            );
        }
    }
}

#[test]
fn two_curves_of_centres_come_within_a_gap_where_their_samples_do() {
    // The rim round and a copy of it moved along its axis by 0.5 and across it, so that the curves of centres,
    // circles of radius 4, cross where the copy dips through the plane of the first: the general case of a dense
    // walk over both curves gives the least distance, against which the test is checked.
    let a = rim_round();
    let us = Range::new(0.0, 2.0);
    let least = |b: &BlendSurface| {
        let walk = 400;
        let at = |s: &BlendSurface, k: usize| s.circle(us.lo() + (us.hi() - us.lo()) * k as f64 / walk as f64).centre;
        (0..=walk)
            .flat_map(|i| (0..=walk).map(move |j| (i, j)))
            .map(|(i, j)| at(&a, i).dist(at(b, j)))
            .fold(f64::INFINITY, f64::min)
    };
    let moved = |t: Transform| match a.transformed(&t) {
        Surface::Blend(b) => (*b).clone(),
        _ => unreachable!("a transformed blend stays a blend"),
    };
    let lifted = moved(Transform::from_translation(Vec3::new(0.0, 0.0, 0.5)));
    let tilted = moved(Transform::from_rotation(
        Vec3::new(1.0, 1.0, 0.0).normalized().expect("not zero"),
        0.3,
    ));
    for b in [lifted, tilted] {
        let d = least(&b);
        // Within the spacing of the walk, a few hundredths, of its least distance.
        let spacing = 0.05;
        assert!(
            a.centres_within(us, &b, us, d + spacing, 1e-5),
            "within {d} + {spacing}"
        );
        if d > spacing {
            assert!(
                !a.centres_within(us, &b, us, d - spacing, 1e-5),
                "beyond {d} − {spacing}"
            );
        }
    }
    // A curve meets itself.
    assert!(a.centres_within(us, &a, us, 0.0, 1e-5));
}

/// The round of radius `r` of the edge of `box_round` built the other way: along the edge from x = 10 towards
/// x = 0, the supports swapped (the same surfaces), over `range`.
fn box_round_against(r: f64, range: (f64, f64)) -> BlendSurface {
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let edge = Curve::Line(Line::new(Vec3::new(10.0, 0.0, 10.0), -Vec3::X));
    BlendSurface::new(
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        BlendSupport::Surface(front.clone(), NormalSide::Negative),
        circular(Law::Constant(r)),
        edge.clone(),
        range.0,
        range.1,
        BlendStart::Edge(seeds(&top, &front, &edge, range.0)),
    )
    .expect("a cross section everywhere")
}

#[test]
fn blends_of_one_ball_between_the_same_supports_lie_on_one_tube() {
    let along = box_round();
    let against = box_round_against(2.0, (1.0, 7.0));
    assert!(along != against, "two definitions");
    assert!(along.rolls_same_ball(&against) && against.rolls_same_ball(&along));
    assert!(along.rolls_same_ball(&along), "a blend rolls its own ball");
    // The special case against the general one: every point of the one lies on the tube of the other, over the
    // range of the edge they share (x from 3 to 9).
    let us = Range::new(1.0, 7.0);
    for u in [3.5, 5.0, 8.5] {
        for v in [-2.0, -0.7, 0.0, 0.7, 2.5] {
            let (d, _) = against.tube_distance(along.eval(u, v), us);
            assert!(d.abs() < FIT_MATCH, "{d} at ({u}, {v})");
        }
    }
}

#[test]
fn another_radius_other_supports_a_varying_radius_or_another_placement_roll_another_ball() {
    let along = box_round();
    assert!(!along.rolls_same_ball(&box_round_against(3.0, (0.0, 10.0))));
    assert!(!along.rolls_same_ball(&rim_round()));
    assert!(!growing().rolls_same_ball(&growing()), "a varying radius has no tube");
    let Surface::Blend(moved) = along.transformed(&motion()) else {
        unreachable!("a transformed blend stays a blend")
    };
    assert!(!along.rolls_same_ball(&moved));
}

#[test]
fn a_placed_tube_is_the_tube_placed() {
    let s = rim_round();
    let us = Range::new(0.0, 2.0);
    for t in [motion(), reflection()] {
        let placed = s.transformed(&t);
        let Surface::Blend(b) = &placed else {
            unreachable!("a transformed blend stays a blend")
        };
        for p in [s.eval(1.1, 0.3) + Vec3::new(0.2, 0.1, 0.3), s.eval(0.4, -1.0) * 1.05] {
            let (d, gradient) = s.tube_distance(p, us);
            let (e, moved) = b.tube_distance(t.apply_point(p), us);
            assert!((d.abs() - e.abs()).abs() < 1e-9, "{d} against {e}");
            assert!(
                (moved * e.signum()).dist(t.apply_vector(gradient) * d.signum()) < 1e-6,
                "the gradient placed at {p:?}"
            );
        }
    }
}
