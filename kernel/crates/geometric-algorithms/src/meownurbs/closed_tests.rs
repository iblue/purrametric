//! Tests of a fill over a chain whose joints ask for narrow intervals and whose curves end within a tolerance of each
//! other.

use pm_geometry::{Circle, Frame, SurfaceEval};
use pm_numerics::sqrt;
use std::f64::consts::FRAC_PI_2;

use super::closed::{Closed, Lengths};
use super::domain::length_table;
use super::spanned_tests::{edge, filled, in_position, segment};
use super::*;

/// The size of the rectangle the chains run round.
const WIDTH: f64 = 100.0;
const HEIGHT: f64 = 60.0;

/// The radius of its corners: the curvature jumps by 2 per mm where a side runs into one, which asks for intervals of a
/// fifth of a millimetre there.
const ROUND: f64 = 0.5;

/// A step between two curves: half of what the vertex that joins them may have as a tolerance.
pub(super) const STEP: f64 = 5e-4;

/// A flat rectangle with round corners, its side at the height y = 0 raised by `step` out of the plane.
pub(super) fn rounded(step: f64) -> (MeowSource, Vec<FillEdge>) {
    let corners = [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0)];
    let mut edges = Vec::new();
    for (i, (x, y)) in corners.into_iter().enumerate() {
        let inward = |share: f64, size: f64| ROUND + share * (size - 2.0 * ROUND);
        let centre = Vec3::new(inward(x, WIDTH), inward(y, HEIGHT), 0.0);
        // the side before the corner runs along x, y, −x, −y
        let along = [Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y][i];
        let outward = Vec3::Z.cross(along) * -1.0;
        let length = [WIDTH, HEIGHT][i % 2] - 2.0 * ROUND;
        let end = centre + outward * ROUND + if i == 0 { Vec3::Z * step } else { Vec3::ZERO };
        edges.push((segment(end - along * length, end), true));
        let frame = Frame::new(centre, Vec3::Z, outward).expect("a frame");
        edges.push((edge(Curve::Circle(Circle::new(frame, ROUND)), 0.0, FRAC_PI_2), true));
    }
    in_position(edges)
}

/// Steps each way of the net a fill is looked at.
const NET: usize = 200;

/// The first derivatives of the fill over a net of the points of its domain that lie in the rectangle, half a
/// millimetre from its border at the least.
fn slopes(fill: &MeowFill) -> Vec<(Vec3, Vec3)> {
    let r = fill.surface.knot_range();
    let share = |i: usize| i as f64 / NET as f64;
    let inside = |p: Vec3| {
        let off = |x: f64, size: f64| ROUND <= x && x <= size - ROUND;
        off(p.x, WIDTH) && off(p.y, HEIGHT)
    };
    (0..=NET)
        .flat_map(|i| (0..=NET).map(move |j| (share(i), share(j))))
        .map(|(a, b)| {
            let (u, v) = (r.min.x + (r.max.x - r.min.x) * a, r.min.y + (r.max.y - r.min.y) * b);
            fill.surface.derivatives(u, v, 1)
        })
        .filter(|d| inside(d.at(0, 0)))
        .map(|d| (d.at(1, 0), d.at(0, 1)))
        .collect()
}

/// The chain `chain` of `src` closed, as a function of a piece and a parameter of its edge.
fn closing<'a>(src: &'a MeowSource, chain: &'a [FillEdge]) -> impl Fn(usize, f64) -> Vec3 + 'a {
    let next: Vec<usize> = (0..chain.len()).map(|i| (i + 1) % chain.len()).collect();
    let closed = Closed::new(src, chain, &next);
    move |piece, t| closed.point(src, chain, piece, t)
}

#[test]
fn a_closed_chain_has_no_steps_and_moves_its_points_by_half_of_them_at_most() {
    let (src, chain) = rounded(STEP);
    let point = closing(&src, &chain);
    for (piece, fe) in chain.iter().enumerate() {
        let ((a, b), after) = (range(&src, fe), (piece + 1) % chain.len());
        let start = range(&src, &chain[after]).0;
        assert!(point(piece, b).dist3(point(after, start)) < 1e-12);
        for i in 0..=8 {
            let t = a + (b - a) * f64::from(i) / 8.0;
            let moved = point(piece, t).dist3(src.curve(fe.edge).eval(t));
            // (the raised side has two steps, one at each end: what they move by adds up there)
            assert!(moved <= 0.5 * STEP * if piece == 0 { 2.0 } else { 1.0 }, "{moved:e}");
        }
    }
    // a chain without steps is left as it is
    let (src, chain) = rounded(0.0);
    let point = closing(&src, &chain);
    assert!(point(1, 0.3).dist3(src.curve(1).eval(0.3)) < 1e-12);
}

#[test]
fn a_chain_is_bent_by_its_closing_by_no_more_than_the_bound_of_its_length() {
    // (the raised side is straight, so all its bend is that of the closing; it has a step at each end)
    let (src, chain) = rounded(STEP);
    let point = closing(&src, &chain);
    let length: f64 = chain.iter().map(|fe| length_table(&src, fe).1).sum();
    let (a, b) = range(&src, &chain[0]);
    let h = (b - a) / 200.0;
    let bend = |i: i32| {
        let t = a + h * f64::from(i);
        (point(0, t - h) + point(0, t + h) - point(0, t) * 2.0).length() / (h * h)
    };
    let most = (1..200).map(bend).fold(0.0, f64::max);
    let bound = 2.0 * 32.0 * STEP / (length * length);
    assert!(most <= bound && most > 0.1 * bound, "{most:e} of {bound:e}");
}

#[test]
fn a_chain_is_closed_the_same_however_its_sides_are_split() {
    let (src, chain) = rounded(STEP);
    let whole = closing(&src, &chain);
    // the raised side in two pieces, the second 0.2 long
    let (mut split, mut pieces) = (src.clone(), chain.clone());
    let end = split.edges[0].t1;
    let middle = end - 0.2;
    split.edges.push(split.edges[0].clone());
    split.edges[0].t1 = middle;
    split.edges.last_mut().expect("just added").t0 = middle;
    pieces.insert(
        1,
        FillEdge {
            edge: split.edges.len() - 1,
            ..chain[0]
        },
    );
    let parts = closing(&split, &pieces);
    for t in [0.0, 1.0, 50.0, middle] {
        assert!(whole(0, t).dist3(parts(0, t)) < 1e-9, "{t}");
    }
    for t in [middle, middle + 0.1, end] {
        assert!(whole(0, t).dist3(parts(1, t)) < 1e-9, "{t}");
    }
}

#[test]
fn narrow_intervals_at_the_joints_do_not_draw_the_middle_of_a_fill_together() {
    // the fill of a flat chain is its plane with the plane's own parameters, whatever the intervals are
    let fill = filled(&rounded(0.0));
    let knots = fill.surface.u_knots().knots();
    let narrowest = knots
        .windows(2)
        .map(|w| w[1] - w[0])
        .filter(|&w| w > 0.0)
        .fold(f64::MAX, f64::min);
    assert!(narrowest < 0.5, "the joints ask for narrow intervals: {narrowest}");
    for (su, sv) in slopes(&fill) {
        assert!(
            (su.len() - 1.0).abs() < 1e-6 && (sv.len() - 1.0).abs() < 1e-6,
            "{su:?} {sv:?}"
        );
        assert!(su.dot(sv).abs() < 1e-6, "{su:?} {sv:?}");
    }
}

#[test]
fn a_fill_does_not_climb_the_step_between_two_curves_that_meet_within_a_tolerance() {
    let fill = filled(&rounded(STEP));
    // it passes between the ends of the curves
    let tol = tol_of(sqrt(WIDTH * WIDTH + HEIGHT * HEIGHT));
    assert!(fill.deviation < 0.5 * STEP + tol, "{:e}", fill.deviation);
    // what it is moved by it gives way over the length of a side, not over that of a corner
    let slope = |(su, sv): &(Vec3, Vec3)| {
        let n = su.cross(*sv).normalize();
        v2(n.x, n.y).length()
    };
    let steepest = slopes(&fill).iter().map(slope).fold(0.0, f64::max);
    assert!(steepest < 4.0 * STEP / HEIGHT, "{steepest:e}");
}

#[test]
fn a_point_lies_behind_a_joint_by_the_length_of_the_chain_from_it_on() {
    // pieces of 1, 2 and 5 from the fourth piece of the fill on: joints at 1/8, 3/8 and 1
    let lengths = Lengths::new(3, &[1.0, 2.0, 5.0]);
    assert_eq!(lengths.whole, 8.0);
    assert_eq!(
        [2, 3, 5, 6].map(|piece| lengths.place(piece)),
        [None, Some(0), Some(2), None]
    );
    // the middle of the second piece, at 2/8
    let middle = [0, 1, 2].map(|joint| lengths.behind(joint, 1, 0.5));
    assert_eq!(middle, [0.125, 0.875, 0.25]);
    // right behind a joint, and right before it
    assert_eq!(lengths.behind(0, 1, 0.0), 0.0);
    assert_eq!(lengths.behind(1, 1, 1.0), 1.0);
}
