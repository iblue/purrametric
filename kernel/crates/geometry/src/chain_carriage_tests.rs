//! Tests of the carriage of a chain of curves.

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use pm_numerics::Vec3;

use crate::chain_carriage::{CarriageError, ChainCarriage};
use crate::curve::Curve;
use crate::curve_chain::{ChainPiece, CurveChain};
use crate::eval::CurveEval;
use crate::frame::Frame;
use crate::knots::KnotVector;
use crate::line::Line;
use crate::nurbs::NurbsCurve;
use crate::surface_curve::SurfaceCurve;
use crate::{Circle, Curve as C};

fn circle_in_z(radius: f64) -> Curve {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    Curve::Circle(Circle::new(frame, radius))
}

fn helix() -> Curve {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    Curve::Surface(Arc::new(SurfaceCurve::helix(&frame, 1.5, 3.0, 2.5, false, 0.0)))
}

#[test]
fn along_a_line_the_carriage_is_the_translation() {
    let line = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Y));
    let chain = CurveChain::new(vec![ChainPiece::new(line, 0.0, 4.0, false)], false);
    let carriage = ChainCarriage::new(&chain).expect("a line is carried");
    let moved = carriage.at(0, 3.0).apply_point(Vec3::new(0.0, 1.0, 2.0));
    assert!(moved.dist(Vec3::new(0.0, 4.0, 2.0)) < 1e-12);
    assert!(
        carriage
            .at(0, 0.0)
            .apply_point(Vec3::new(5.0, 6.0, 7.0))
            .dist(Vec3::new(5.0, 6.0, 7.0))
            < 1e-12
    );
    assert!(carriage.end().apply_point(Vec3::ZERO).dist(Vec3::new(0.0, 4.0, 0.0)) < 1e-12);
}

#[test]
fn along_an_arc_in_a_plane_the_carriage_is_the_turn_about_its_axis() {
    let chain = CurveChain::new(vec![ChainPiece::new(circle_in_z(2.0), 0.0, PI, false)], false);
    let carriage = ChainCarriage::new(&chain).expect("an arc is carried");
    // A point above the start of the arc is carried above the point of the arc, whatever the turn of the tangent.
    let above = Vec3::new(2.0, 0.0, 1.0);
    let moved = carriage.at(0, FRAC_PI_2).apply_point(above);
    assert!(moved.dist(Vec3::new(0.0, 2.0, 1.0)) < 1e-9);
    let end = carriage.at(0, PI).apply_point(above);
    assert!(end.dist(Vec3::new(-2.0, 0.0, 1.0)) < 1e-9);
}

#[test]
fn a_piece_run_against_its_curve_is_carried_from_its_other_end() {
    let chain = CurveChain::new(vec![ChainPiece::new(circle_in_z(2.0), 0.0, PI, true)], false);
    let carriage = ChainCarriage::new(&chain).expect("an arc is carried");
    // The chain starts at (−2, 0, 0) and runs back along the arc: a point above its start stays above the arc.
    let above = Vec3::new(-2.0, 0.0, 1.0);
    let moved = carriage.at(0, FRAC_PI_2).apply_point(above);
    assert!(moved.dist(Vec3::new(0.0, 2.0, 1.0)) < 1e-9);
    assert!(carriage.at(0, 0.0).apply_point(above).dist(Vec3::new(2.0, 0.0, 1.0)) < 1e-9);
}

#[test]
fn the_pieces_follow_each_other_without_a_jump() {
    // A line along x into a quarter circle that leaves it tangentially, then a line along y.
    let line = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 3.0, false);
    let frame = Frame::new(Vec3::new(3.0, 2.0, 0.0), Vec3::Z, -Vec3::Y).expect("a frame");
    let arc = ChainPiece::new(Curve::Circle(Circle::new(frame, 2.0)), 0.0, FRAC_PI_2, false);
    let up = ChainPiece::new(
        Curve::Line(Line::new(Vec3::new(5.0, 2.0, 0.0), Vec3::Y)),
        0.0,
        2.0,
        false,
    );
    let chain = CurveChain::new(vec![line, arc, up], false);
    let carriage = ChainCarriage::new(&chain).expect("lines and an arc are carried");
    let probe = Vec3::new(0.0, 0.0, 1.0);
    let before = carriage.at(0, 3.0).apply_point(probe);
    let after = carriage.at(1, 0.0).apply_point(probe);
    assert!(
        before.dist(after) < 1e-9,
        "the end of one piece is the start of the next"
    );
    let end = carriage.at(1, FRAC_PI_2).apply_point(probe);
    let beyond = carriage.at(2, 0.0).apply_point(probe);
    assert!(end.dist(beyond) < 1e-9);
    assert!(carriage.end().apply_point(probe).dist(Vec3::new(5.0, 4.0, 1.0)) < 1e-9);
    // The tangent of the start is carried to the tangent of the path.
    let carried = carriage.at(1, FRAC_PI_2 / 2.0).apply_vector(Vec3::X);
    assert!(
        carried.dist(Vec3::new(
            std::f64::consts::FRAC_1_SQRT_2,
            std::f64::consts::FRAC_1_SQRT_2,
            0.0
        )) < 1e-8
    );
}

#[test]
fn a_helix_that_turns_more_than_a_right_angle_is_carried_in_parts_by_one_frame() {
    // The whole helix in one piece and in two halves carry the same: the frame that does not turn about the tangent is
    // unique up to its start.
    let whole = CurveChain::new(vec![ChainPiece::new(helix(), 0.0, 1.0, false)], false);
    let halves = CurveChain::new(
        vec![
            ChainPiece::new(helix(), 0.0, 0.4, false),
            ChainPiece::new(helix(), 0.4, 1.0, false),
        ],
        false,
    );
    let one = ChainCarriage::new(&whole).expect("a helix is carried");
    let two = ChainCarriage::new(&halves).expect("a helix is carried");
    let probe = Vec3::new(1.5, 0.3, 0.4);
    let a = one.at(0, 0.9).apply_point(probe);
    let b = two.at(1, 0.9).apply_point(probe);
    assert!(a.dist(b) < 1e-7, "{a:?} against {b:?}");
    assert!(one.end().is_rigid());
    // The tangent at the start is carried to the tangent of the helix.
    let start = helix().derivative(0.0).normalized().expect("a tangent");
    let end = helix().derivative(1.0).normalized().expect("a tangent");
    assert!(one.end().apply_vector(start).dist(end) < 1e-7);
    // The carriage has no turn about the tangent: a normal of the start stays across it and keeps its length.
    let n = Vec3::Z.cross(start).normalized().expect("across the tangent");
    let carried = one.end().apply_vector(n);
    assert!(carried.dot(end).abs() < 1e-7 && (carried.length() - 1.0).abs() < 1e-9);
}

#[test]
fn a_piece_without_higher_derivatives_is_refused() {
    // A quarter circle as a rational quadratic: its fourth derivative has no closed form.
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    ];
    let rational = C::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, vec![1.0, w, 1.0]).expect("regular"),
    ));
    let line = ChainPiece::new(
        Curve::Line(Line::new(Vec3::new(1.0, -2.0, 0.0), Vec3::Y)),
        0.0,
        2.0,
        false,
    );
    let chain = CurveChain::new(vec![line, ChainPiece::new(rational, 0.0, 1.0, false)], false);
    assert_eq!(
        ChainCarriage::new(&chain).err(),
        Some(CarriageError::Unsupported { piece: 1 })
    );
}

#[test]
fn a_carriage_that_turns_at_corners_keeps_what_lies_across_the_path_across_it() {
    // Along x, then along y, then along z: the ring across the first leg is across each leg after its corner.
    let leg = |from: Vec3, direction: Vec3| ChainPiece::new(Curve::Line(Line::new(from, direction)), 0.0, 2.0, false);
    let chain = CurveChain::new(
        vec![
            leg(Vec3::ZERO, Vec3::X),
            leg(Vec3::new(2.0, 0.0, 0.0), Vec3::Y),
            leg(Vec3::new(2.0, 2.0, 0.0), Vec3::Z),
        ],
        false,
    );
    let carriage = ChainCarriage::turning_at_corners(&chain).expect("lines are carried");
    for (piece, direction) in [(0, Vec3::X), (1, Vec3::Y), (2, Vec3::Z)] {
        let moved = carriage.at(piece, 1.0);
        assert!(
            moved.apply_vector(Vec3::X).dist(direction) < 1e-12,
            "the tangent follows the path"
        );
        let across = moved.apply_vector(Vec3::Y);
        assert!(across.dot(direction).abs() < 1e-12 && moved.is_rigid());
    }
    // Without the turns, a corner leaves what is carried as it is: the tangent stays x.
    let plain = ChainCarriage::new(&chain).expect("lines are carried");
    assert!(plain.at(2, 1.0).apply_vector(Vec3::X).dist(Vec3::X) < 1e-12);
}

#[test]
fn the_closing_turn_of_a_closed_chain_is_part_of_its_end() {
    // A square of side 2 in the plane z = 0: after four corners the start tangent returns to itself.
    let side = |from: Vec3, direction: Vec3| ChainPiece::new(Curve::Line(Line::new(from, direction)), 0.0, 2.0, false);
    let chain = CurveChain::new(
        vec![
            side(Vec3::ZERO, Vec3::X),
            side(Vec3::new(2.0, 0.0, 0.0), Vec3::Y),
            side(Vec3::new(2.0, 2.0, 0.0), -Vec3::X),
            side(Vec3::new(0.0, 2.0, 0.0), -Vec3::Y),
        ],
        true,
    );
    let carriage = ChainCarriage::turning_at_corners(&chain).expect("lines are carried");
    assert!(carriage.end().apply_vector(Vec3::X).dist(Vec3::X) < 1e-12);
    assert!(carriage.end().apply_point(Vec3::ZERO).dist(Vec3::ZERO) < 1e-12);
    // A ring across the start goes round and returns to itself.
    assert!(
        carriage
            .end()
            .apply_point(Vec3::new(0.0, 0.7, 0.4))
            .dist(Vec3::new(0.0, 0.7, 0.4))
            < 1e-12
    );
}
