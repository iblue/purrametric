//! Tests of the measured chain and of the place at an arc length.

use std::f64::consts::{FRAC_PI_2, PI};

use pm_numerics::{Range, Vec3};

use crate::circle::Circle;
use crate::curve::Curve;
use crate::curve_chain::{ChainPiece, CurveChain};
use crate::eval::CurveEval;
use crate::frame::Frame;
use crate::line::Line;
use crate::measured_chain::MeasuredChain;

fn circle(radius: f64) -> Curve {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    Curve::Circle(Circle::new(frame, radius))
}

fn line(from: Vec3, direction: Vec3) -> Curve {
    Curve::Line(Line::new(from, direction))
}

#[test]
fn an_arc_length_belongs_to_the_piece_that_holds_it_and_at_a_joint_to_the_piece_before() {
    let pieces = vec![
        ChainPiece::new(line(Vec3::ZERO, Vec3::X), 0.0, 2.0, false),
        ChainPiece::new(line(Vec3::new(2.0, 0.0, 0.0), Vec3::Y), 0.0, 4.0, false),
    ];
    let measured = MeasuredChain::new(&CurveChain::new(pieces, false)).expect("lines");
    assert_eq!(measured.place_at_arc(0.0), Ok((0, 0.0)));
    assert_eq!(measured.place_at_arc(1.0), Ok((0, 1.0)));
    assert_eq!(measured.place_at_arc(2.0), Ok((0, 2.0)), "the joint");
    assert_eq!(measured.place_at_arc(3.0), Ok((1, 1.0)));
    assert_eq!(measured.place_at_arc(6.0), Ok((1, 4.0)), "the end");
    // A little beyond either end is the end.
    assert_eq!(measured.place_at_arc(6.0 + 1e-13), Ok((1, 4.0)));
    assert_eq!(measured.place_at_arc(-1e-13), Ok((0, 0.0)));
}

#[test]
fn a_piece_run_against_its_curve_is_measured_from_its_other_end() {
    // The half circle of radius 2 from angle 0 to π, run from (−2, 0, 0) to (2, 0, 0): a quarter of its length from its
    // start is at the angle 3π/4 of the curve.
    let piece = ChainPiece::new(circle(2.0), 0.0, PI, true);
    let measured = MeasuredChain::new(&CurveChain::new(vec![piece], false)).expect("a circle");
    let (_, t) = measured.place_at_arc(measured.length() / 4.0).expect("a circle");
    assert!((t - 3.0 * PI / 4.0).abs() < 1e-12, "{t}");
}

#[test]
fn the_point_at_a_share_of_the_length_follows_the_chain() {
    // A line of length 4 along x and a half circle of radius 2 up from its end: the share 2/(4 + 2π) is the middle of
    // the line, the share (4 + π) / (4 + 2π) the top of the half circle.
    let chain = CurveChain::new(
        vec![
            ChainPiece::new(line(Vec3::ZERO, Vec3::X), 0.0, 4.0, false),
            ChainPiece::new(
                Curve::Circle(Circle::new(
                    Frame::new(Vec3::new(4.0, 2.0, 0.0), Vec3::Z, -Vec3::Y).expect("a frame"),
                    2.0,
                )),
                0.0,
                PI,
                true,
            ),
        ],
        false,
    );
    let measured = MeasuredChain::new(&chain).expect("lengths");
    assert!((measured.length() - (4.0 + 2.0 * PI)).abs() < 1e-12);
    let total = 4.0 + 2.0 * PI;
    let middle = measured.at_share(2.0 / total).expect("a point");
    assert!(middle.dist(Vec3::new(2.0, 0.0, 0.0)) < 1e-12);
    let end = measured.at_share(1.0).expect("a point");
    assert!(end.dist(chain.pieces()[1].end()) < 1e-12);
    assert!(
        measured.at_share(1.0 + 1e-14).expect("a point").dist(end) < 1e-12,
        "a little beyond the end"
    );
}

#[test]
fn the_box_and_the_tangent_over_a_range_of_arc_length_hold_every_point_and_direction_in_it() {
    let chain = CurveChain::new(
        vec![
            ChainPiece::new(line(Vec3::ZERO, Vec3::X), 0.0, 3.0, false),
            ChainPiece::new(circle(2.0), 0.0, PI, false),
        ],
        false,
    );
    let measured = MeasuredChain::new(&chain).expect("lengths");
    // A range of the line alone: the box of its part and the direction +x.
    let (b, tangent) = measured.over(Range::new(1.0, 2.0)).expect("a line");
    assert!((b.min.x - 1.0).abs() < 1e-12 && (b.max.x - 2.0).abs() < 1e-12);
    assert!(tangent[0].lo() > 0.999 && tangent[1].hi() < 1e-6 && tangent[2].hi() < 1e-6);
    // A range across the joint and into the circle: every sampled point and direction lies in the box and the cone.
    let range = Range::new(2.0, 3.0 + FRAC_PI_2 * 2.0);
    let (b, tangent) = measured.over(range).expect("a circle");
    for step in 0..=20 {
        let arc = range.at_fraction(f64::from(step) / 20.0);
        let (piece, t) = measured.place_at_arc(arc).expect("a place");
        let point = chain.pieces()[piece].curve.eval(t);
        assert!(b.contains(point), "arc {arc}");
        let direction = chain.pieces()[piece].tangent_at(t).normalized().expect("regular");
        for (k, range) in tangent.iter().enumerate() {
            let (lo, hi) = range.ends();
            assert!(
                lo <= direction.component(k) && direction.component(k) <= hi,
                "arc {arc}, coordinate {k}"
            );
        }
    }
}

#[test]
fn a_piece_run_against_its_curve_has_the_tangent_of_the_direction_of_travel() {
    // The line along +x run from x = 4 back to x = 0: it runs along −x.
    let piece = ChainPiece::new(line(Vec3::ZERO, Vec3::X), 0.0, 4.0, true);
    let measured = MeasuredChain::new(&CurveChain::new(vec![piece], false)).expect("a line");
    let (b, tangent) = measured.over(Range::new(1.0, 3.0)).expect("a line");
    assert!(tangent[0].hi() < -0.999);
    assert!((b.min.x - 1.0).abs() < 1e-12 && (b.max.x - 3.0).abs() < 1e-12);
}

#[test]
fn a_range_beyond_the_end_is_cut_to_it() {
    let chain = CurveChain::new(vec![ChainPiece::new(line(Vec3::ZERO, Vec3::X), 0.0, 4.0, false)], false);
    let measured = MeasuredChain::new(&chain).expect("a line");
    let (b, _) = measured.over(Range::new(3.0, 5.0)).expect("a line");
    assert!((b.min.x - 3.0).abs() < 1e-12 && (b.max.x - 4.0).abs() < 1e-12);
    let (b, _) = measured.over(Range::new(4.0 + 1e-12, 4.0 + 2e-12)).expect("a line");
    assert!((b.min.x - 4.0).abs() < 1e-12 && (b.max.x - 4.0).abs() < 1e-12);
}
