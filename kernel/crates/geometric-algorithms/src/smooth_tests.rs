use std::f64::consts::{FRAC_PI_2, TAU};

use pm_geometry::{Circle, Frame, Line};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, cos, sin, sin_cos, sqrt};

use super::*;
use crate::GeometricAlgorithmsChain;

/// The point and the derivative by the parameter of a curve.
type Jet = (Vec3, Vec3);

/// How much faster and slower than the curve the cubics of a fitted chain run at every other joint: about what a file
/// with such a chain has, a jump of the second derivative a hundred times that of the curvature.
const UNEVEN: f64 = 4e-4;

/// `curve` fitted between the `breaks` by a cubic each, with its points and directions there and a speed that is not
/// even ([`UNEVEN`]): the form in which a file gives a smooth curve with a joint at every break.
fn fitted(breaks: &[f64], curve: impl Fn(f64) -> Jet) -> Vec<ChainPiece> {
    let uneven = |i: usize| {
        if i.is_multiple_of(2) {
            1.0 + UNEVEN
        } else {
            1.0 - UNEVEN
        }
    };
    breaks
        .windows(2)
        .enumerate()
        .map(|(i, w)| {
            let h = (w[1] - w[0]) / 3.0;
            let ((p, d), (q, e)) = (curve(w[0]), curve(w[1]));
            let points = vec![p, p + d * (h * uneven(i)), q - e * (h * uneven(i + 1)), q];
            let cubic = NurbsCurve::bezier(points).expect("regular");
            ChainPiece::new(Curve::Nurbs(Arc::new(cubic)), 0.0, 1.0, false)
        })
        .collect()
}

fn even(a: f64, b: f64, parts: usize) -> Vec<f64> {
    part_bounds(a, b, parts).collect()
}

/// The crossing of a cylinder of radius 6 along x with one of radius 10 along z, by the angle around the smaller one.
fn crossing(a: f64) -> Jet {
    let (s, c) = sin_cos(a);
    let x = sqrt(100.0 - 36.0 * c * c);
    (
        Vec3::new(x, 6.0 * c, 6.0 * s),
        Vec3::new(36.0 * s * c / x, -6.0 * s, 6.0 * c),
    )
}

/// A line of length 10 along x, a quarter of a circle of radius 5 tangent to it and a line of length 10 along y.
fn rounded_corner() -> [ChainPiece; 3] {
    let line = |from, along| ChainPiece::new(Curve::Line(Line::new(from, along)), 0.0, 10.0, false);
    let frame = Frame::new(Vec3::new(10.0, 5.0, 0.0), Vec3::Z, -Vec3::Y).expect("not parallel");
    [
        line(Vec3::ZERO, Vec3::X),
        ChainPiece::new(Curve::Circle(Circle::new(frame, 5.0)), 0.0, FRAC_PI_2, false),
        line(Vec3::new(15.0, 5.0, 0.0), Vec3::Y),
    ]
}

/// `piece` fitted over `parts` even parts of its range ([`fitted`]).
fn fitted_piece(piece: &ChainPiece, parts: usize) -> Vec<ChainPiece> {
    fitted(&even(piece.t0, piece.t1, parts), |t| {
        (piece.curve.eval(t), piece.curve.derivative(t))
    })
}

/// The chain of `pieces` smoothed within the linear resolution, after the check of what holds for every result: it
/// starts and ends where the chain does, its pieces follow each other, and every point of either lies within the
/// tolerance of the other. The places of the measurement miss the largest distance by a factor of 1.5 at most.
fn checked(pieces: Vec<ChainPiece>, closed: bool) -> CurveChain {
    let chain = CurveChain::new(pieces, closed);
    let smooth = chain.smoothed(LINEAR_RESOLUTION);
    let (first, last) = (&smooth.pieces()[0], &smooth.pieces()[smooth.pieces().len() - 1]);
    assert!(first.start().coincides(chain.pieces()[0].start(), 1e-12));
    assert!(
        last.end()
            .coincides(chain.pieces()[chain.pieces().len() - 1].end(), 1e-12)
    );
    for w in smooth.pieces().windows(2) {
        assert!(w[0].end().coincides(w[1].start(), 1e-12));
    }
    for (a, b) in [(&chain, &smooth), (&smooth, &chain)] {
        for piece in a.pieces() {
            for t in piece
                .curve
                .spans(piece.t0, piece.t1)
                .windows(2)
                .flat_map(|w| even(w[0], w[1], 7))
            {
                let p = piece.curve.eval(t);
                let near = b
                    .pieces()
                    .iter()
                    .any(|q| q.curve.project(p, q.t0, q.t1).1 <= 1.5 * LINEAR_RESOLUTION);
                assert!(near, "{p:?} lies off the other chain");
            }
        }
    }
    smooth
}

#[test]
fn a_fitted_crossing_is_one_closed_curve_and_an_arc_of_it_one_open_curve() {
    let ring = checked(fitted(&even(0.0, TAU, 76), crossing), true);
    assert_eq!(ring.pieces().len(), 1);
    assert!(ring.is_closed() && ring.pieces()[0].curve.period().is_some());
    let part = checked(fitted(&even(0.3, 4.0, 44), crossing), false);
    assert_eq!(part.pieces().len(), 1);
    // The directions at the ends of the arc are those of the crossing.
    let piece = &part.pieces()[0];
    for (t, a) in [(piece.t0, 0.3), (piece.t1, 4.0)] {
        assert!(piece.tangent_at(t).angle(crossing(a).1) < 1e-9);
    }
}

#[test]
fn the_direction_of_travel_of_the_pieces_does_not_matter() {
    let chain = CurveChain::new(fitted(&even(0.3, 4.0, 44), crossing), false);
    let turned = CurveChain::new(chain.reversed().pieces().to_vec(), false);
    assert!(turned.pieces().iter().all(|p| p.reversed));
    let (one, other) = (chain.smoothed(LINEAR_RESOLUTION), turned.smoothed(LINEAR_RESOLUTION));
    assert_eq!((one.pieces().len(), other.pieces().len()), (1, 1));
    let (s0, s1) = one.range();
    for s in even(s0, s1, 50) {
        assert!(one.eval(s).coincides(other.eval(s1 - (s - s0)), 1e-9), "at {s}");
    }
}

#[test]
fn lines_and_an_arc_keep_their_two_joints_however_finely_they_are_divided() {
    for parts in [8, 64] {
        let pieces = rounded_corner().iter().flat_map(|p| fitted_piece(p, parts)).collect();
        let smooth = checked(pieces, false);
        assert_eq!(smooth.pieces().len(), 3, "{parts} parts");
        for (got, want) in smooth.pieces().iter().zip(rounded_corner()) {
            assert!(got.start().coincides(want.start(), 1e-9) && got.end().coincides(want.end(), 1e-9));
        }
    }
}

#[test]
fn curves_whose_joints_are_those_of_their_shape_stay_as_they_are() {
    let chain = CurveChain::new(rounded_corner().to_vec(), false);
    assert_eq!(chain.smoothed(LINEAR_RESOLUTION), chain);
}

#[test]
fn a_corner_stays_and_a_joint_on_a_straight_leg_goes() {
    let at =
        [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (2.0, 2.0), (3.0, 2.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let legs = at
        .windows(2)
        .map(|w| ChainPiece::new(Curve::Line(Line::new(w[0], w[1] - w[0])), 0.0, 1.0, false))
        .collect();
    let smooth = checked(legs, false);
    let starts: Vec<Vec3> = smooth.pieces().iter().map(ChainPiece::start).collect();
    assert_eq!(starts, [at[0], at[2], at[4]]);
}

#[test]
fn a_ring_with_one_corner_opens_there_and_one_with_its_corner_elsewhere_keeps_its_first_joint() {
    // A drop, round but for its corner at the parameter 0. Where its curvature changes fastest, cubics of 1/64 of the
    // turn would lie 2e-5 from the C2 cubic.
    let drop = |a: f64| {
        (
            Vec3::new(10.0 * sin(a / 2.0), 6.0 * sin(a), 0.0),
            Vec3::new(5.0 * cos(a / 2.0), 6.0 * cos(a), 0.0),
        )
    };
    let pieces = fitted(&even(0.0, TAU, 128), drop);
    let open = checked(pieces.clone(), true);
    assert_eq!((open.pieces().len(), open.is_closed()), (1, false));
    let turned = CurveChain::new(pieces, true).starting_at(32);
    let two = checked(turned.pieces().to_vec(), true);
    assert_eq!((two.pieces().len(), two.is_closed()), (2, true));
    assert!(two.pieces()[1].start().coincides(Vec3::ZERO, 1e-12));
}

#[test]
fn pieces_that_do_not_meet_are_not_joined() {
    let mut pieces = fitted(&even(0.0, 1.0, 10), crossing);
    let beside = |a: f64| (crossing(a).0 + Vec3::Z * (10.0 * LINEAR_RESOLUTION), crossing(a).1);
    pieces.extend(fitted(&even(1.0, 2.0, 10), beside));
    let smooth = CurveChain::new(pieces, false).smoothed(LINEAR_RESOLUTION);
    assert_eq!(smooth.pieces().len(), 2);
    assert!(smooth.pieces()[1].start().coincides(beside(1.0).0, 1e-12));
}

#[test]
fn the_joint_with_the_largest_departure_among_its_neighbours_is_to_blame() {
    // One jump at the second joint, whose departure dies away: the first joint shares the span before it.
    assert_eq!(blamed(&[(0.3, 1.0), (1.0, 1.0), (1.0, 0.3), (0.3, 0.1)], 0.2), [2]);
    // Two jumps apart, and a joint whose departure is within the tolerance.
    assert_eq!(blamed(&[(1.0, 1.1), (1.1, 0.1), (0.1, 0.9), (0.9, 0.8)], 0.2), [1, 4]);
    // Equal all along: the first.
    assert_eq!(blamed(&[(1.0, 1.0), (1.0, 1.0)], 0.2), [1]);
    assert!(blamed(&[(0.1, 0.1)], 0.2).is_empty());
}
