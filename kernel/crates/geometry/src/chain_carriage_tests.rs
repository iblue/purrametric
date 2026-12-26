//! Tests of the carriage of a chain of curves.

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec2, Vec3, atan2, part_bounds};

use crate::chain_carriage::{CarriageError, ChainCarriage};
use crate::curve::Curve;
use crate::curve_chain::{ChainPiece, CurveChain};
use crate::eval::CurveEval;
use crate::frame::Frame;
use crate::knots::KnotVector;
use crate::line::Line;
use crate::nurbs::NurbsCurve;
use crate::surface_curve::SurfaceCurve;
use crate::sweep_surface::{CarriedCurve, PlaneCrossing, SweepMotion, Twist};
use crate::test_support::{rounded_skew_quadrilateral, two_half_circles_and_a_line};
use crate::{Circle, Curve as C, Line2, PCurve, Sphere, Surface};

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
    // The equator of the unit sphere from (1, 0, 0) on, tangent to the line before it: a curve on a surface whose
    // fourth derivative has no closed form, a sphere having no partial derivatives of the fifth order.
    let sphere = Surface::Sphere(Sphere::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        1.0,
    ));
    let equator = C::Surface(Arc::new(SurfaceCurve::new(
        sphere,
        PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
    )));
    assert!(!equator.has_higher_derivatives());
    let line = ChainPiece::new(
        Curve::Line(Line::new(Vec3::new(1.0, -2.0, 0.0), Vec3::Y)),
        0.0,
        2.0,
        false,
    );
    let chain = CurveChain::new(vec![line, ChainPiece::new(equator, 0.0, 1.0, false)], false);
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

/// The angle by which `transform` turns a vector across `tangent` about it, right-handed.
fn turn_about(transform: &Transform, tangent: Vec3) -> f64 {
    let across = tangent.any_perpendicular();
    let carried = transform.apply_direction(across);
    atan2(tangent.dot(across.cross(carried)), across.dot(carried))
}

/// The arc length of the chain from its start to the parameter `t` of its piece `piece`.
fn arc_to(chain: &CurveChain, piece: usize, t: f64) -> f64 {
    let before: f64 = chain.pieces()[..piece]
        .iter()
        .map(|p| p.length().expect("a length"))
        .sum();
    let p = &chain.pieces()[piece];
    before + p.curve.length(p.t0, t).expect("a length")
}

#[test]
fn a_closed_chain_whose_frame_comes_back_turned_is_closed_by_a_twist_spread_evenly() {
    let chain = rounded_skew_quadrilateral();
    let open = ChainCarriage::new(&chain).expect("lines and arcs are carried");
    let first = &chain.pieces()[0];
    let (start, tangent) = (first.start(), first.tangent_at(0.0).normalized().expect("a tangent"));
    let holonomy = turn_about(&open.end(), tangent);
    assert!(holonomy.abs() > 0.1, "the frame comes back turned by {holonomy}");
    let closed = open.closed_by_twist().expect("a closed chain with tangent joints");
    // The twist is of the constant rate that takes the turn away over the length of the chain.
    let length = chain.length().expect("lengths");
    assert!((closed.length() - length).abs() < 1e-9 * length);
    assert!(
        (closed.rate() + holonomy / length).abs() < 1e-12,
        "{} against {}",
        closed.rate(),
        -holonomy / length
    );
    // It comes back as it started.
    assert!(closed.end().apply_point(start).dist(start) < 1e-9);
    assert!(turn_about(&closed.end(), tangent).abs() < 1e-9);
    // At every place the motion is the untwisted one followed by the turn about the carried tangent, which is the tangent
    // of the chain there, through the point, by −holonomy times the share of the arc length run.
    let probes = [Vec3::new(0.3, -0.4, 0.2), Vec3::new(-1.0, 0.5, 0.0), Vec3::ZERO];
    for (piece, share) in [
        (0, 0.6),
        (1, 0.5),
        (2, 0.9),
        (3, 0.5),
        (4, 0.2),
        (5, 0.7),
        (6, 0.5),
        (7, 1.0),
    ] {
        let p = &chain.pieces()[piece];
        let t = p.t0 + share * (p.t1 - p.t0);
        let plain = open.at(piece, t);
        let along = plain.apply_direction(tangent);
        assert!(
            along.dist(p.tangent_at(t).normalized().expect("a tangent")) < 1e-8,
            "piece {piece}"
        );
        let twist =
            Transform::from_rotation_about(p.curve.eval(t), along, -holonomy * arc_to(&chain, piece, t) / length);
        let expected = plain.then(&twist);
        for probe in probes {
            let (a, b) = (closed.at(piece, t).apply_point(probe), expected.apply_point(probe));
            assert!(a.dist(b) < 1e-8, "piece {piece}, share {share}: {a:?} against {b:?}");
        }
    }
}

#[test]
fn a_closed_chain_in_a_plane_has_no_twist_and_one_that_does_not_come_back_has_none_to_take_away() {
    let ring = CurveChain::new(vec![ChainPiece::new(circle_in_z(2.0), 0.0, 2.0 * PI, false)], true);
    let carriage = ChainCarriage::new(&ring).expect("a circle is carried");
    let closed = carriage.closed_by_twist().expect("a circle closes");
    assert_eq!(closed.rate().to_bits(), 0.0_f64.to_bits());
    assert!(
        closed
            .end()
            .apply_point(Vec3::new(2.0, 0.0, 1.0))
            .dist(Vec3::new(2.0, 0.0, 1.0))
            < 1e-9
    );
    // Two half circles in planes across each other: the tangent at the start does not come back.
    let upright = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("a frame");
    let across = CurveChain::new(
        vec![
            ChainPiece::new(circle_in_z(2.0), 0.0, PI, false),
            ChainPiece::new(Curve::Circle(Circle::new(upright, 2.0)), PI, 2.0 * PI, false),
        ],
        true,
    );
    let carriage = ChainCarriage::new(&across).expect("arcs are carried");
    assert_eq!(carriage.closed_by_twist().err(), Some(CarriageError::NotClosed));
}

#[test]
fn a_corner_the_carriage_does_not_turn_at_leaves_the_twist_open_and_one_it_turns_at_does_not() {
    let chain = two_half_circles_and_a_line();
    let tangent = Vec3::Y;
    let plain = ChainCarriage::new(&chain).expect("arcs and a line are carried");
    let turn = turn_about(&plain.end(), tangent);
    assert!(
        (turn.abs() - PI).abs() < 1e-9,
        "half a turn about the start tangent, got {turn}"
    );
    // The carried tangent at the start of the line is along y, the line runs along (4, 0, −2): the twist about the line
    // is about another axis than the turn it is to take away.
    assert_eq!(plain.closed_by_twist().err(), Some(CarriageError::TwistOpen));
    // Where the carriage turns at the corners the carried tangent is that of the chain everywhere and the twist closes it.
    let turning = ChainCarriage::turning_at_corners(&chain).expect("arcs and a line are carried");
    let closed = turning.closed_by_twist().expect("a twist about the tangent closes it");
    let start = chain.pieces()[0].start();
    assert!(closed.end().apply_point(start).dist(start) < 1e-9);
    assert!(turn_about(&closed.end(), tangent).abs() < 1e-9);
}

/// The segment from the start of the closed chain `rounded_skew_quadrilateral` of the length `length` along `direction`,
/// across the tangent there.
fn from_the_start(direction: Vec3, length: f64) -> [CarriedCurve; 1] {
    [CarriedCurve {
        curve: Curve::Line(Line::new(Vec3::ZERO, direction)),
        t0: 0.0,
        t1: length,
        analytic: false,
    }]
}

/// The largest part, over the arcs of `chain`, of the unit vector `direction` of the start of the chain carried by
/// `carriage` that lies along the radius towards the centre of the arc, at 21 places of each arc. A point of a segment
/// along `direction` at the offset u from the path moves along the tangent of an arc of the radius r by the factor
/// 1 − part · u / r, which vanishes where u reaches r / part: a segment of the length ℓ passes the centre of curvature
/// of an arc where ℓ · part reaches r.
fn largest_part_along_a_radius(chain: &CurveChain, carriage: &ChainCarriage, direction: Vec3) -> f64 {
    let mut largest = 0.0_f64;
    for (piece, p) in chain.pieces().iter().enumerate() {
        let Curve::Circle(circle) = &p.curve else { continue };
        for k in 0..=20 {
            let t = p.t0 + (p.t1 - p.t0) * f64::from(k) / 20.0;
            let towards_centre = (circle.frame().origin() - p.curve.eval(t))
                .normalized()
                .expect("off the centre");
            let part = carriage.at(piece, t).apply_vector(direction).dot(towards_centre);
            if part > largest {
                largest = part;
            }
        }
    }
    largest
}

#[test]
fn the_twist_that_closes_a_chain_is_part_of_the_motion_whose_side_of_a_plane_is_decided() {
    let chain = rounded_skew_quadrilateral();
    let open = ChainCarriage::new(&chain).expect("lines and arcs are carried");
    let closed = open.closed_by_twist().expect("closes");
    let tol = LINEAR_RESOLUTION;
    // A segment of the length 1.5 from the start along a unit vector across z: its point at the offset u moves along the
    // tangent of an arc by 1 − part · u / r with r = 1 and part the part of the carried vector along the radius, so the
    // surface folds where 1.5 · part reaches 1 at some place of an arc (the segment passes the centre of curvature),
    // and runs forward everywhere else. The vector turned from −y by −120° about z is carried by the twisted carriage
    // to a part of 0.73 along the radius of some arc and by the one without twist to at most 0.26; the vector turned by
    // 60° to at most 0.53 and 1.00: the twist makes up the difference, and is judged.
    let ell = 1.5;
    for (degrees, twisted, untwisted) in [(-120.0, 0.73, 0.26), (60.0, 0.53, 1.0)] {
        let direction =
            Transform::from_rotation_about(Vec3::ZERO, Vec3::Z, degrees * PI / 180.0).apply_vector(-Vec3::Y);
        let (with, without) = (
            largest_part_along_a_radius(&chain, &closed, direction),
            largest_part_along_a_radius(&chain, &open, direction),
        );
        assert!(
            (with - twisted).abs() < 0.01 && (without - untwisted).abs() < 0.01,
            "{degrees}°: {with}, {without}"
        );
        let side =
            |carriage: &ChainCarriage| carriage.plane_crossing(&from_the_start(direction, ell), Vec3::Z, None, tol);
        let expected = |part: f64| {
            if ell * part > 1.0 {
                PlaneCrossing::Folds
            } else {
                PlaneCrossing::Forward
            }
        };
        assert_eq!(side(&closed), expected(with), "{degrees}° with the twist");
        assert_eq!(side(&open), expected(without), "{degrees}° without the twist");
    }
    // A segment short of the centre of every arc is forward, whatever the part.
    assert_eq!(
        closed.plane_crossing(&from_the_start(-Vec3::Y, 0.9), Vec3::Z, None, tol),
        PlaneCrossing::Forward
    );
}

/// Checks the carriage along `curve` over [0, 1]: it takes the tangent along, run from the other end it undoes itself,
/// and one motion along the whole curve carries alike, each to within `off`; false where none of them exists.
fn is_carried_there_and_back(curve: &Curve, off: f64, case: &str) -> bool {
    let run = |reversed: bool| {
        let chain = CurveChain::new(vec![ChainPiece::new(curve.clone(), 0.0, 1.0, reversed)], false);
        ChainCarriage::new(&chain)
    };
    let motion = SweepMotion::minimizing(curve.clone(), (0.0, 1.0), 0.0, Twist::Rate(0.0));
    let (there, back) = match (run(false), run(true)) {
        (Ok(there), Ok(back)) => (there, back),
        (there, back) => {
            let refused = [there, back].map(|carriage| carriage.err());
            assert_eq!(refused, [Some(CarriageError::Turnaround { piece: 0 }); 2], "{case}");
            assert!(motion.is_none(), "{case}");
            return false;
        }
    };
    let tangent = |t: f64| curve.derivative(t).normalized().expect("a tangent");
    let whole = there.end().then(&back.end());
    for v in [Vec3::X, Vec3::Y, Vec3::Z] {
        let left = whole.apply_vector(v).dist(v);
        assert!(left < off, "{case}: {left} there and back");
    }
    let motion = motion.expect("the whole curve has a motion where its parts have one");
    for t in part_bounds(0.0, 1.0, 200) {
        let turned = there.at(0, t).apply_vector(tangent(0.0)).dist(tangent(t));
        assert!(turned < off, "{case} at {t}: {turned} off the tangent");
        for v in [Vec3::X, Vec3::Y, Vec3::Z] {
            let apart = there.at(0, t).apply_vector(v).dist(motion.transform(t).apply_vector(v));
            assert!(apart < off, "{case} at {t}: {apart} off the one motion");
        }
    }
    true
}

#[test]
fn a_spline_in_space_that_turns_round_on_a_short_way_carries_its_frame() {
    let spline = |points: [[f64; 3]; 4]| NurbsCurve::bezier(points.map(Vec3::from).to_vec());
    // The frame of the part behind the turn is kept up to where it begins, at 800 radians per parameter.
    let turned = spline([
        [-6.32050184342264, -30.258503254258216, 17.512408495234283],
        [-9.986894679372664, 40.48212939956997, 42.620872038517575],
        [-61.26382703667509, -120.62588049198551, 234.65779233848303],
        [77.48871470850293, 124.19876505923928, -256.48328849359757],
    ]);
    let turned = Curve::Nurbs(Arc::new(turned.expect("regular")));
    assert!(is_carried_there_and_back(&turned, 1e-9, "the turn"));
}

#[test]
fn a_spline_whose_last_span_is_a_ten_thousandth_of_a_millimetre_long_carries_its_frame() {
    // The spline turns back into its last span, where its tangent is the difference of coordinates that agree in all
    // but their last ten digits.
    let inner = [0.32255267580577685, 0.6257345803414374, 0.9992708230433749];
    let knots = [&[0.0; 4][..], &inner, &[1.0; 4]].concat();
    let points = [
        [0.0, 0.0, 0.0],
        [14.11238154687743, -2.632261203057805, -10.393054315723846],
        [41.489631240415896, -7.738704220867907, -30.555012248542553],
        [36.34398951331076, 43.05663078618548, 36.893625752897336],
        [15.360233157906496, 4.82045756122343, -33.26512945054312],
        [15.38551807982796, 4.849874625605308, -33.217572187235874],
        [15.38556734214675, 4.84993193852911, -33.21747953197385],
    ];
    let knots = KnotVector::new(3, knots, false).expect("ascending knots");
    let spline = NurbsCurve::new(Arc::new(knots), points.map(Vec3::from).to_vec(), Vec::new());
    let spline = Curve::Nurbs(Arc::new(spline.expect("regular")));
    // The angle the rounding of the coordinates stands for over the last span.
    assert!(is_carried_there_and_back(&spline, 1e-8, "the short span"));
}

#[test]
fn a_straight_spline_carries_its_frame_unless_it_runs_back_on_itself() {
    let spline = |ys: &[f64], aside: f64| {
        // As far aside as the linear resolution does not tell from a straight line.
        let points = ys.iter().enumerate().map(|(i, &y)| Vec3::new(aside * i as f64, y, 3.0));
        Curve::Nurbs(Arc::new(NurbsCurve::bezier(points.collect()).expect("regular")))
    };
    // The handles overlap, but the curve goes one way.
    assert!(is_carried_there_and_back(
        &spline(&[0.0, 10.0, 5.0, 15.0], 0.0),
        1e-12,
        "one way"
    ));
    // Ten out and forty back: no plane says about which axis the tangent turns round.
    let back = spline(&[0.0, 10.0, -30.0], 1e-9);
    assert!(!is_carried_there_and_back(&back, 1e-12, "there and back"));
}

#[test]
fn a_spline_on_its_way_to_a_cusp_carries_its_frame_until_it_is_refused() {
    // The curve in the plane has a cusp in its middle; the nearer its height brings it to that, the shorter the turn.
    let heights = std::iter::successors(Some(100.0), |height| Some(height * 0.6));
    let mut last = 0.0;
    for height in heights.take(60) {
        let cusp = NurbsCurve::bezier(vec![
            Vec3::ZERO,
            Vec3::new(100.0, 100.0, height),
            Vec3::new(0.0, 100.0, -height),
            Vec3::new(100.0, 0.0, 0.0),
        ]);
        // How well a tangent is known where the spine is as slow as in the middle.
        let known = 1e-12 * (1.0 + 100.0 / height);
        if let Ok(curve) = cusp
            && is_carried_there_and_back(
                &Curve::Nurbs(Arc::new(curve)),
                1e-9 + known,
                &format!("height {height}"),
            )
        {
            last = height;
        }
    }
    assert!(last < 0.01, "carried down to the height {last}");
}
