//! Tests of a fill over a chain whose joints ask for narrow intervals.

use pm_geometry::{Circle, Frame, SurfaceEval};
use std::f64::consts::FRAC_PI_2;

use super::spanned_tests::{edge, filled, in_position, segment};
use super::*;

/// The size of the rectangle the chains run round.
const WIDTH: f64 = 100.0;
const HEIGHT: f64 = 60.0;

/// The radius of its corners: the curvature jumps by 2 per mm where a side runs into one, which asks for intervals of a
/// fifth of a millimetre there.
const ROUND: f64 = 0.5;

/// A flat rectangle with round corners.
fn rounded() -> (MeowSource, Vec<FillEdge>) {
    let corners = [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0)];
    let mut edges = Vec::new();
    for (i, (x, y)) in corners.into_iter().enumerate() {
        let inward = |share: f64, size: f64| ROUND + share * (size - 2.0 * ROUND);
        let centre = Vec3::new(inward(x, WIDTH), inward(y, HEIGHT), 0.0);
        // the side before the corner runs along x, y, −x, −y
        let along = [Vec3::X, Vec3::Y, -Vec3::X, -Vec3::Y][i];
        let outward = Vec3::Z.cross(along) * -1.0;
        let length = [WIDTH, HEIGHT][i % 2] - 2.0 * ROUND;
        let end = centre + outward * ROUND;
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

#[test]
fn narrow_intervals_at_the_joints_do_not_draw_the_middle_of_a_fill_together() {
    // the fill of a flat chain is its plane with the plane's own parameters, whatever the intervals are
    let fill = filled(&rounded());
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
