//! Tests of the bends of a rim that no smooth surface follows.

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometry::{KnotVector, NurbsCurve};
use pm_numerics::{cos, sin, swings_above, tan};

use super::bends::{Bends, taken_out};
use super::spanned_tests::{edge, filled, in_position, segment};
use super::*;

/// The radius of the round rims, and how many arcs they have.
const RADIUS: f64 = 50.0;
const ARCS: usize = 5;

/// How high the middle of every arc stands over its ends: a hundredth of the radius. The rim bends by 0.06 at each joint.
const WAVE: f64 = 0.5;

/// Points each way of the net a fill is looked at.
const NET: usize = 100;

/// A rim round the origin of [`ARCS`] arcs, each risen by `wave` in its middle, which turns by `turn` degrees at every
/// joint: at 0 a circle seen from above.
fn waved(turn: f64, wave: f64) -> (MeowSource, Vec<FillEdge>) {
    let corner = |i: usize| {
        let angle = TAU * i as f64 / ARCS as f64;
        Vec3::new(RADIUS * cos(angle), RADIUS * sin(angle), 0.0)
    };
    // (an arc as a rational parabola: its middle control point where the tangents of its ends meet, its weight the
    // cosine of half its angle)
    let half = 0.5 * (TAU / ARCS as f64 - turn.to_radians());
    let weight = cos(half);
    let knots = Arc::new(KnotVector::new(2, [[0.0; 3], [1.0; 3]].concat(), false).expect("knots"));
    let arcs = (0..ARCS).map(|i| {
        let (a, b) = (corner(i), corner(i + 1));
        let middle = (a + b) * 0.5;
        let apex = middle + middle.normalize() * (0.5 * (b - a).len() * tan(half));
        let risen = apex + Vec3::Z * (wave * (1.0 + weight) / weight);
        let curve = NurbsCurve::new(knots.clone(), vec![a, risen, b], vec![1.0, weight, 1.0]).expect("an arc");
        (edge(Curve::Nurbs(Arc::new(curve)), 0.0, 1.0), true)
    });
    in_position(arcs.collect())
}

/// The least and the largest height of a fill over the plane z = 0 inside its rim.
fn heights(rim: &(MeowSource, Vec<FillEdge>), fill: &MeowFill) -> (f64, f64) {
    let loops = [rim.1.clone()];
    let s = Setup::new(&rim.0, &loops).expect("a rim over the plane");
    let share = |i: usize| i as f64 / NET as f64;
    (0..=NET)
        .flat_map(|i| (0..=NET).map(move |j| (share(i), share(j))))
        .map(|(a, b)| v2(s.lo.x + (s.hi.x - s.lo.x) * a, s.lo.y + (s.hi.y - s.lo.y) * b))
        .filter(|&q| s.poly.contains(q))
        .map(|q| fill.surface.eval(q.x, q.y).z)
        .fold((f64::MAX, f64::MIN), |(lo, hi), z| (lo.min(z), hi.max(z)))
}

#[test]
fn a_wave_on_a_round_rim_makes_no_bulge() {
    // how many times the height of the wave the fill may stand high: the rim itself once, and where it turns by 3° the
    // slope a smooth surface needs to follow the little of the bends that is left to it once more
    const TIMES: f64 = 2.5;
    let flat = waved(0.0, 0.0);
    let (lo, hi) = heights(&flat, &filled(&flat));
    assert!(
        lo.abs() < LINEAR_RESOLUTION && hi.abs() < LINEAR_RESOLUTION,
        "a flat rim: {lo} to {hi}"
    );
    for turn in [0.0, 0.5, 3.0] {
        let rim = waved(turn, WAVE);
        let (lo, hi) = heights(&rim, &filled(&rim));
        assert!(
            lo > -WAVE && hi < TIMES * WAVE,
            "turning by {turn}°, a rim 0 to {WAVE} high: {lo} to {hi}"
        );
    }
}

#[test]
fn the_fill_is_the_same_on_both_sides_of_the_turn_from_which_it_follows_a_bend() {
    // |out − into| is a half at a turn of 28.955°
    let [below, above] = [28.9, 29.0].map(|turn| {
        let rim = waved(turn, WAVE);
        heights(&rim, &filled(&rim)).1
    });
    assert!((below - above).abs() < 0.01 * WAVE, "{below} against {above}");
}

#[test]
fn a_notched_rim_that_is_filled_as_a_height_field_keeps_to_its_heights() {
    // one side of a square with a notch in the opposite one, risen in its middle, where it turns by a degree
    let corners = [
        Vec3::ZERO,
        Vec3::new(50.0, -0.436, 1.0),
        Vec3::new(100.0, 0.0, 0.0),
        Vec3::new(100.0, 100.0, 0.0),
        Vec3::new(50.0, 50.0, 0.0),
        Vec3::new(0.0, 100.0, 0.0),
    ];
    let n = corners.len();
    let rim = in_position(
        (0..n)
            .map(|i| (segment(corners[i], corners[(i + 1) % n]), true))
            .collect(),
    );
    let loops = [rim.1.clone()];
    assert!(
        Setup::new(&rim.0, &loops)
            .expect("a rim over the plane")
            .turns_outward()
    );
    let (lo, hi) = heights(&rim, &filled(&rim));
    assert!(lo > -0.05 && hi < 1.05, "a rim 0 to 1 high: {lo} to {hi}");
}

#[test]
fn a_bend_fades_into_the_fill_without_a_line_of_swings() {
    // a plate 5 wide and 2 deep with a gable at one end: one long side rises to 0.04 in its middle and falls again, so
    // that it bends by 0.032 where it runs straight on
    let corners = [
        Vec3::ZERO,
        Vec3::new(5.0, 0.0, 0.0),
        Vec3::new(5.0, 2.0, 0.0),
        Vec3::new(2.6, 2.0, 0.04),
        Vec3::new(0.0, 2.0, 0.0),
        Vec3::new(-1.0, 1.0, 0.0),
    ];
    let n = corners.len();
    let rim = in_position(
        (0..n)
            .map(|i| (segment(corners[i], corners[(i + 1) % n]), true))
            .collect(),
    );
    let fill = filled(&rim);
    let loops = [rim.1.clone()];
    let s = Setup::new(&rim.0, &loops).expect("a rim over the plane");
    // how the fill curves the way the side runs, on the line from 0.2 inside of the joint to the side opposite
    let curved: Vec<f64> = (0..=200)
        .map(|i| {
            let q = s.dm.at(Vec3::new(2.6, 1.8 * (1.0 - f64::from(i) / 200.0), 0.0));
            let d = fill.surface.derivatives(q.x, q.y, 2);
            let along = s.dm.direction(Vec3::X);
            (d.at(2, 0) * (along.x * along.x)
                + d.at(1, 1) * (2.0 * along.x * along.y)
                + d.at(0, 2) * (along.y * along.y))
                .z
        })
        .collect();
    let swings = swings_above(&curved, 0.1);
    assert!(
        swings.is_empty(),
        "the curvature swings back and forth by {swings:?}: {curved:?}"
    );
}

#[test]
fn a_bend_is_taken_out_whole_where_the_rim_runs_straight_on_and_not_at_all_from_a_turn_of_29_degrees_on() {
    let at = |turn: f64| taken_out(Vec2::X, v2(cos(turn.to_radians()), sin(turn.to_radians())));
    assert_eq!(at(0.0), 1.0);
    let shares: Vec<f64> = (0..=30).map(|turn| at(f64::from(turn))).collect();
    assert!(
        shares.windows(2).all(|w| w[1] <= w[0] && w[0] - w[1] < 0.08),
        "{shares:?}"
    );
    assert!(shares[28] > 0.0 && shares[28] < 0.07, "{shares:?}");
    for turn in [29.0, 45.0, 90.0, 180.0, 270.0] {
        assert_eq!(at(turn), 0.0, "{turn}");
    }
}

/// The bends of a rim over the plane z = 0.
fn bends_of((src, chain): &(MeowSource, Vec<FillEdge>)) -> Bends {
    let next: Vec<usize> = (1..=chain.len()).map(|i| i % chain.len()).collect();
    let ground = Domain {
        o: Vec3::ZERO,
        e1: Vec3::X,
        e2: Vec3::Y,
    };
    Bends::new(src, chain, &next, &ground)
}

#[test]
fn a_rim_less_its_bends_runs_through_its_joints_with_one_slope() {
    // a ten-thousandth of an arc: the rim curves over that by far less than it bends at its joints
    const STEP: f64 = 1e-4;
    let rim = waved(0.0, WAVE);
    let (src, chain) = &rim;
    let bends = bends_of(&rim);
    assert!(!bends.are_none());
    let at = |piece: usize, t: f64| {
        let p = src.curve(piece).eval(t);
        (p, p.z - bends.height(src, chain, piece, t))
    };
    for piece in 0..ARCS {
        let next = (piece + 1) % ARCS;
        let [before, end] = [1.0 - STEP, 1.0].map(|t| at(piece, t));
        let [start, after] = [0.0, STEP].map(|t| at(next, t));
        assert!(
            (end.1 - start.1).abs() < 1e-12,
            "no step: {} against {}",
            end.1,
            start.1
        );
        let slope = |a: (Vec3, f64), b: (Vec3, f64), z: fn((Vec3, f64)) -> f64| (z(b) - z(a)) / (b.0 - a.0).len();
        let (rim_of, laid): (fn((Vec3, f64)) -> f64, fn((Vec3, f64)) -> f64) = (|p| p.0.z, |p| p.1);
        let bend = |z| slope(start, after, z) - slope(before, end, z);
        assert!(bend(rim_of) > 0.05, "the rim bends by {}", bend(rim_of));
        assert!(bend(laid).abs() < 1e-4, "without its bends by {}", bend(laid));
    }
}

#[test]
fn a_rim_has_no_bends_to_take_out_where_it_is_flat_or_turns_at_its_corners() {
    assert!(bends_of(&waved(0.0, 0.0)).are_none(), "flat");
    assert!(bends_of(&waved(40.0, WAVE)).are_none(), "corners");
    // a side that stands square to the plane has no height over it
    let corners = [
        Vec3::ZERO,
        Vec3::X * 10.0,
        Vec3::new(10.0, 0.0, 5.0),
        Vec3::new(0.0, 0.0, 5.0),
    ];
    let wall = in_position(
        (0..4)
            .map(|i| (segment(corners[i], corners[(i + 1) % 4]), true))
            .collect(),
    );
    assert!(bends_of(&wall).are_none(), "a wall");
}
