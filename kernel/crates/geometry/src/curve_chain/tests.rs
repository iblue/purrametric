use std::f64::consts::{FRAC_PI_2, PI};

use super::*;
use crate::circle::Circle;
use crate::ellipse::Ellipse;
use crate::frame::Frame;
use crate::line::Line;
use crate::test_support::motion;
use pm_numerics::{LINEAR_RESOLUTION, UpperBound};

/// Step of the central difference quotients.
const STEP: f64 = 1e-5;

/// Accepted error of a central difference against a derivative of the chain, relative to the size of the values.
const DIFFERENCE_TOLERANCE: f64 = 1e-5;

/// Rounding of an evaluation of the chains of the tests, whose coordinates are of the order of 1.
const ROUNDING: f64 = 1e-12;

/// The piece of the line through `origin` along the unit `direction` over [0, `length`].
fn line(origin: Vec3, direction: Vec3, length: f64) -> ChainPiece {
    ChainPiece::new(Curve::Line(Line::new(origin, direction)), 0.0, length, false)
}

/// A line of length 2 along x to the origin, a quarter of the circle of radius 3 about (0, 3, 0) to (3, 3, 0), and a
/// line of length 2 along y from there: tangent at both joints, of constant speed.
fn line_arc_line() -> CurveChain {
    let frame = Frame::new(Vec3::new(0.0, 3.0, 0.0), Vec3::Z, -Vec3::Y).expect("a frame");
    let arc = ChainPiece::new(Curve::Circle(Circle::new(frame, 3.0)), 0.0, FRAC_PI_2, false);
    CurveChain::new(
        vec![
            line(Vec3::new(-2.0, 0.0, 0.0), Vec3::X, 2.0),
            arc,
            line(Vec3::new(3.0, 3.0, 0.0), Vec3::Y, 2.0),
        ],
        false,
    )
}

/// A line of length 2 along y to (3, 0, 0), a quarter of the ellipse with the axes 3 along x and 1 along y about the
/// origin to (0, 1, 0), and a line of length 2 along −x from there: tangent at both joints, the ellipse running three
/// times as fast at its end as at its start.
fn line_ellipse_line() -> CurveChain {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let quarter = ChainPiece::new(Curve::Ellipse(Ellipse::new(frame, 3.0, 1.0)), 0.0, FRAC_PI_2, false);
    CurveChain::new(
        vec![
            line(Vec3::new(3.0, -2.0, 0.0), Vec3::Y, 2.0),
            quarter,
            line(Vec3::new(0.0, 1.0, 0.0), -Vec3::X, 2.0),
        ],
        false,
    )
}

/// The square with corners at (0, 0), (2, 0), (2, 2) and (0, 2), counterclockwise, closed.
fn square() -> CurveChain {
    let corners = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let pieces = (0..4)
        .map(|i| {
            let (a, b) = (corners[i], corners[(i + 1) % 4]);
            line(a, (b - a).normalized().expect("apart"), 2.0)
        })
        .collect();
    CurveChain::new(pieces, true)
}

/// Samples of the range of `chain`, beyond its ends by `beyond` on both sides.
fn samples(chain: &CurveChain, beyond: f64) -> Vec<f64> {
    let (start, end) = chain.range();
    let (lo, hi) = (start - beyond, end + beyond);
    (0..=40).map(|k| lo + (hi - lo) * k as f64 / 40.0).collect()
}

/// Checks the derivatives of `chain` at `s` against central differences of the order below.
fn check_derivatives(chain: &CurveChain, s: f64) {
    let jet = chain
        .jet::<{ crate::derivatives::NEXT_DERIVATIVE_ORDER + 1 }>(s)
        .expect("closed forms");
    assert!(jet[0].dist(chain.eval(s)) < ROUNDING, "the point at {s}");
    let d = chain.derivatives(s, MAX_DERIVATIVE_ORDER);
    for (k, &value) in jet.iter().enumerate().take(MAX_DERIVATIVE_ORDER + 1) {
        assert_eq!(d.at(k), value);
    }
    for (k, &value) in jet.iter().enumerate().skip(1) {
        let (before, after) = (
            chain.derivatives(s - STEP, k - 1).at(k - 1),
            chain.derivatives(s + STEP, k - 1).at(k - 1),
        );
        let quotient = (after - before) * (0.5 / STEP);
        let scale = 1.0 + value.length();
        assert!(
            (quotient - value).length() < DIFFERENCE_TOLERANCE * scale,
            "derivative {k} at {s}: {value:?} against {quotient:?}"
        );
    }
}

#[test]
fn the_only_piece_along_its_curve_keeps_its_parameter() {
    let circle = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        2.0,
    ));
    let chain = CurveChain::single(circle.clone(), 0.5, 2.0);
    assert_eq!(chain.range(), (0.5, 2.0));
    assert_eq!(chain.affine_curve(), Some(&circle));
    for s in [-1.0, 0.5, 1.3, 2.0, 4.0] {
        assert!(
            crate::test_support::same_vector(chain.eval(s), circle.eval(s)),
            "the parameter of the curve at {s}"
        );
        assert_eq!(chain.piece_parameter(s), (0, s));
        assert_eq!(chain.chain_parameter(0, s), s);
    }
    let reversed = chain.reversed();
    assert!(reversed.eval(reversed.range().0).dist(circle.eval(2.0)) < ROUNDING);
}

#[test]
fn lines_and_arcs_run_by_arc_length_and_are_c1_at_their_joints() {
    let chain = line_arc_line();
    let (start, end) = chain.range();
    assert_eq!(start, 0.0, "from the start of the first piece");
    assert!((end - start - (4.0 + 3.0 * FRAC_PI_2)).abs() < ROUNDING);
    for s in samples(&chain, 1.0) {
        let speed = chain.derivatives(s, 1).at(1).length();
        assert!((speed - 1.0).abs() < ROUNDING, "unit speed at {s}, got {speed}");
        check_derivatives(&chain, s);
    }
    assert!(
        chain.eval(2.0).dist(Vec3::ZERO) < ROUNDING,
        "the first joint after the length of the line"
    );
    assert!(chain.eval(end).dist(Vec3::new(3.0, 5.0, 0.0)) < ROUNDING);
    assert_eq!(chain.corner(1e-9), None);
}

#[test]
fn an_ellipse_between_two_joints_runs_at_unit_speed_at_both() {
    let chain = line_ellipse_line();
    let maps = &chain.maps;
    assert!(
        (maps[1].ratio - sqrt(1.0 / 3.0)).abs() < ROUNDING,
        "the speeds 1 and 3 at its ends"
    );
    assert!(
        maps[0].ratio == 1.0 && maps[2].ratio == 1.0,
        "affine where a piece has one joint"
    );
    for joint in [maps[1].from, maps[2].from] {
        let before = chain.derivatives(joint - 1e-9, 1).at(1);
        let after = chain.derivatives(joint, 1).at(1);
        assert!(
            (after.length() - 1.0).abs() < ROUNDING,
            "unit speed after the joint at {joint}"
        );
        assert!((before - after).length() < 1e-8, "C1 at the joint {joint}");
    }
    for s in samples(&chain, 0.5) {
        check_derivatives(&chain, s);
    }
    assert!(chain.eval(maps[2].from).dist(Vec3::new(0.0, 1.0, 0.0)) < ROUNDING);
}

#[test]
fn the_parameter_of_a_piece_and_of_the_chain_invert_each_other() {
    let mut pieces = line_ellipse_line().pieces().to_vec();
    pieces.reverse();
    for p in &mut pieces {
        p.reversed = !p.reversed;
    }
    let chain = CurveChain::new(pieces, false);
    assert!(chain.eval(chain.range().0).dist(Vec3::new(-2.0, 1.0, 0.0)) < ROUNDING);
    for s in samples(&chain, 0.5) {
        let (i, t) = chain.piece_parameter(s);
        assert!(chain.pieces()[i].curve.eval(t).dist(chain.eval(s)) < ROUNDING);
        assert!((chain.chain_parameter(i, t) - s).abs() < ROUNDING, "back at {s}");
    }
    assert_eq!(chain.reversed(), line_ellipse_line(), "reversed twice, the same chain");
}

#[test]
fn the_boxes_hold_the_chain_and_its_derivative_also_beyond_its_ends() {
    let chain = line_ellipse_line();
    let (start, end) = chain.range();
    for (s0, s1) in [
        (start, end),
        (start - 1.0, start + 0.3),
        (start + 1.5, end - 1.0),
        (end - 0.1, end + 2.0),
    ] {
        let (b, d) = (chain.bounding_box(s0, s1), chain.derivative_box(s0, s1));
        for k in 0..=50 {
            let s = s0 + (s1 - s0) * f64::from(k) / 50.0;
            let x = chain.derivatives(s, 1);
            assert!(
                b.expanded(ROUNDING).contains(x.at(0)),
                "the point at {s} in [{s0}, {s1}]"
            );
            assert!(
                d.expanded(ROUNDING).contains(x.at(1)),
                "the derivative at {s} in [{s0}, {s1}]"
            );
        }
    }
}

#[test]
fn the_spans_end_at_the_joints_and_a_joint_begins_the_span_after_it() {
    let chain = line_arc_line();
    let (start, end) = chain.range();
    let spans = chain.spans(start, end);
    assert_eq!((spans[0], spans[spans.len() - 1]), (start, end));
    assert!(spans.windows(2).all(|w| w[0] < w[1]), "ascending: {spans:?}");
    for joint in [chain.maps[1].from, chain.maps[2].from] {
        assert!(spans.contains(&joint), "the joint {joint} in {spans:?}");
        assert_eq!(
            chain.span_at(joint).0,
            joint,
            "the span that begins at the joint {joint}"
        );
    }
    let (lo, hi) = chain.span_at(chain.maps[2].from - 0.5);
    assert!(
        lo >= chain.maps[1].from && hi == chain.maps[2].from,
        "a span of the arc, cut at the joint"
    );
    assert_eq!(
        chain.spans(chain.maps[1].from, chain.maps[1].from),
        vec![chain.maps[1].from],
        "no width, one span"
    );
    assert_eq!(
        chain.span_at(start - 5.0).0,
        f64::NEG_INFINITY,
        "the line goes on before the chain"
    );
    assert_eq!(chain.span_at(end + 5.0).1, f64::INFINITY, "and after it");
}

#[test]
fn the_joints_lie_where_the_pieces_meet_and_close_a_closed_chain() {
    let chain = line_arc_line();
    let joints = chain.joints();
    assert_eq!(joints.len(), 2);
    assert_eq!(joints[0], 2.0);
    assert!((joints[1] - (2.0 + 3.0 * FRAC_PI_2)).abs() < ROUNDING);
    assert!(chain.eval(joints[1]).dist(Vec3::new(3.0, 3.0, 0.0)) < ROUNDING);
    assert_eq!(square().joints(), vec![0.0, 2.0, 4.0, 6.0]);
    let alone = CurveChain::new(vec![line(Vec3::ZERO, Vec3::X, 1.0)], false);
    assert!(alone.joints().is_empty());
}

#[test]
fn the_curvature_jumps_from_a_line_into_an_arc_but_not_between_arcs_of_one_circle() {
    let chain = line_arc_line();
    assert_eq!(chain.curvature_jumps(LINEAR_RESOLUTION), chain.joints());
    // The jump of 1/3 over the shorter piece of length 2 moves a curve by 2/3: within a tolerance above, none.
    assert!(chain.curvature_jumps(0.7).is_empty());
    assert_eq!(chain.curvature_jumps(0.6).len(), 2);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let circle = Curve::Circle(Circle::new(frame, 2.0));
    let arcs = CurveChain::new(
        vec![
            ChainPiece::new(circle.clone(), 0.0, 1.0, false),
            ChainPiece::new(circle, 1.0, 2.5, false),
        ],
        false,
    );
    assert!(arcs.curvature_jumps(LINEAR_RESOLUTION).is_empty(), "one circle");
    let lines = CurveChain::new(vec![line(Vec3::ZERO, Vec3::X, 1.0), line(Vec3::X, Vec3::X, 2.0)], false);
    assert!(lines.curvature_jumps(LINEAR_RESOLUTION).is_empty(), "one line");
}

#[test]
fn the_curvature_jump_at_a_joint_is_the_difference_of_the_curvature_vectors() {
    // A line into an arc of radius 3 and out of it.
    let chain = line_arc_line();
    for joint in [1, 2] {
        assert!((chain.curvature_jump(joint) - 1.0 / 3.0).abs() < ROUNDING, "{joint}");
    }
    // Arcs of the radii 2 and 5 on the same side of their tangent, then on opposite sides.
    let arc = |centre: f64, radius: f64, from: f64, against: bool| {
        let frame = Frame::new(Vec3::new(0.0, centre, 0.0), Vec3::Z, -Vec3::Y * centre.signum()).expect("a frame");
        ChainPiece::new(Curve::Circle(Circle::new(frame, radius)), from, from + 1.0, against)
    };
    let same = CurveChain::new(vec![arc(2.0, 2.0, -1.0, false), arc(5.0, 5.0, 0.0, false)], false);
    assert!((same.curvature_jump(1) - 0.3).abs() < ROUNDING, "1/2 - 1/5");
    let opposite = CurveChain::new(vec![arc(2.0, 2.0, -1.0, false), arc(-5.0, 5.0, -1.0, true)], false);
    assert!((opposite.curvature_jump(1) - 0.7).abs() < ROUNDING, "1/2 + 1/5");
    // The joint 0 of a closed chain lies between its last piece and its first.
    let ring = CurveChain::new(vec![arc(2.0, 2.0, 0.0, false), arc(2.0, 2.0, 1.0, false)], false);
    assert!(ring.curvature_jump(1) < ROUNDING, "one circle");
    assert!(square().curvature_jump(0) < ROUNDING, "two lines");
}

#[test]
#[should_panic(expected = "lies between two of them")]
fn an_open_chain_has_no_curvature_jump_at_its_start() {
    let _ = line_arc_line().curvature_jump(0);
}

#[test]
fn a_piece_alone_is_the_chain_over_its_range_and_its_curve_beyond() {
    for chain in [line_arc_line(), line_ellipse_line()] {
        let joints = chain.joints();
        let alone = chain.piece_alone(1);
        let (lo, hi) = (joints[0], joints[1]);
        for k in 0..=10 {
            let s = lo + (hi - lo) * f64::from(k) / 10.0;
            assert!(alone.eval(s).dist(chain.eval(s)) < ROUNDING, "the same point at {s}");
            check_derivatives(&alone, s);
        }
        // Beyond the piece the chain turns into the lines, the piece alone runs on along its curve, smoothly.
        let (beyond, before) = (hi + 0.5, lo - 0.3);
        assert!(
            alone.eval(beyond).dist(chain.eval(beyond)) > 1e-3,
            "not the line after it"
        );
        check_derivatives(&alone, beyond);
        check_derivatives(&alone, before);
    }
    let arc = line_arc_line().piece_alone(1);
    for s in [-1.0, 0.5, 9.0] {
        assert!(
            (arc.eval(s).dist(Vec3::new(0.0, 3.0, 0.0)) - 3.0).abs() < ROUNDING,
            "on the circle at {s}"
        );
    }
    assert!(!square().piece_alone(2).is_closed());
}

#[test]
fn a_piece_alone_on_a_line_or_an_arc_maps_affinely_to_its_curve() {
    let chain = line_arc_line();
    assert!(chain.affine_curve().is_none(), "three pieces");
    for k in 0..3 {
        let alone = chain.piece_alone(k);
        let curve = alone.affine_curve().expect("a line or an arc");
        let joints = chain.joints();
        let s = if k == 0 { 1.0 } else { joints[k - 1] + 0.5 };
        assert!(curve.eval(alone.piece_parameter(s).1).dist(chain.eval(s)) < ROUNDING);
    }
    assert!(
        line_ellipse_line().piece_alone(1).affine_curve().is_none(),
        "the ellipse maps rationally"
    );
}

#[test]
fn a_piece_alone_with_a_rational_map_is_regular_up_to_its_pole() {
    assert_eq!(line_ellipse_line().regular_range(), (f64::NEG_INFINITY, f64::INFINITY));
    assert_eq!(square().regular_range(), (f64::NEG_INFINITY, f64::INFINITY));
    // The quarter ellipse runs three times as fast at its end: its map has ρ ≠ 1, and alone its pole bounds one side.
    let chain = line_ellipse_line();
    let alone = chain.piece_alone(1);
    let (lo, hi) = alone.regular_range();
    let m = chain.maps[1];
    let pole = m.from - m.width * m.ratio / (1.0 - m.ratio);
    assert!(lo.is_finite() != hi.is_finite(), "one side bounded: ({lo}, {hi})");
    let bound = if lo.is_finite() { lo } else { hi };
    assert_eq!(bound, pole);
    // Towards it the parameter of the curve runs off.
    let towards = |d: f64| alone.derivatives(bound + (pole_side(lo) * d), 1).at(1).length();
    assert!(towards(1e-3) > 10.0 * towards(1.0), "the speed grows towards the pole");
}

/// Data along x from `x` over [0, 5], which end there at both ends.
fn data_along_x(x: f64) -> Curve {
    let points: [Vec3; 6] = std::array::from_fn(|k| Vec3::X * (x + k as f64));
    let data = crate::NurbsCurve::from_c2_quintics(&[0.0, 5.0], &[points], None).expect("regular");
    Curve::Nurbs(std::sync::Arc::new(data.bounded([DomainLimit::EndOfData; 2])))
}

#[test]
fn a_chain_ends_where_the_data_of_its_end_pieces_do() {
    let unlimited = CurveDomain::unlimited(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!(line_ellipse_line().domain(), unlimited);
    assert_eq!(square().domain(), unlimited, "a closed chain repeats itself");
    // Data over [1, 4] of [0, 5] alone, along the curve and against it: one more unit at each end.
    let ends = |chain: &CurveChain| {
        let d = chain.domain();
        assert_eq!(d.range, Some(chain.held_range()), "the domain is what is held");
        (d.range.expect("never empty"), [d.start, d.end])
    };
    for reversed in [false, true] {
        let chain = CurveChain::new(vec![ChainPiece::new(data_along_x(0.0), 1.0, 4.0, reversed)], false);
        let (range, limits) = ends(&chain);
        let (lo, hi) = chain.range();
        assert!((range.lo() - (lo - 1.0)).abs() < ROUNDING && (range.hi() - (hi + 1.0)).abs() < ROUNDING);
        assert_eq!(limits, [Some(DomainLimit::EndOfData); 2]);
        let x = if reversed { [5.0, 0.0] } else { [0.0, 5.0] };
        assert!(chain.eval(range.lo()).dist(Vec3::X * x[0]) < LINEAR_RESOLUTION);
        assert!(chain.eval(range.hi()).dist(Vec3::X * x[1]) < LINEAR_RESOLUTION);
    }
    // Before a line only the start ends; data the chain runs up to the end of end with the chain.
    let before = CurveChain::new(
        vec![
            ChainPiece::new(data_along_x(-5.0), 0.0, 5.0, false),
            line(Vec3::ZERO, Vec3::X, 2.0),
        ],
        false,
    );
    let (range, limits) = ends(&before);
    assert!((range.lo() - before.range().0).abs() < ROUNDING);
    assert_eq!(range.hi(), f64::INFINITY);
    assert_eq!(limits, [Some(DomainLimit::EndOfData), None]);
}

#[test]
fn a_piece_alone_ends_at_the_pole_of_its_map() {
    let alone = line_ellipse_line().piece_alone(1);
    let (lo, hi) = alone.regular_range();
    let d = alone.domain();
    assert_eq!(d.range, Some(Range::new(lo, hi)));
    let limit = |end: f64| end.is_finite().then_some(DomainLimit::Singular);
    assert_eq!((d.start, d.end), (limit(lo), limit(hi)));
}

/// +1 where the regular range is bounded below (the pole lies before the piece), −1 where above.
fn pole_side(lo: f64) -> f64 {
    if lo.is_finite() { 1.0 } else { -1.0 }
}

#[test]
fn a_joint_is_tangent_a_corner_or_a_reversal_by_its_angle_times_the_shorter_piece() {
    let turned = |direction: Vec3| {
        CurveChain::new(
            vec![line(Vec3::ZERO, Vec3::X, 1.0), line(Vec3::X, direction, 2.0)],
            false,
        )
    };
    assert_eq!(turned(Vec3::X).joint(1, 1e-9), JointKind::Tangent);
    assert_eq!(turned(Vec3::Y).joint(1, 1e-9), JointKind::Corner);
    assert_eq!(turned(-Vec3::X).joint(1, 1e-9), JointKind::Reversal);
    // An angle of 10⁻¹⁰ times the shorter length 1 lies within 10⁻⁹ of either end, 10⁻⁸ does not.
    let slightly = |angle: f64| {
        let (s, c) = pm_numerics::sin_cos(angle);
        Vec3::new(c, s, 0.0)
    };
    assert_eq!(turned(slightly(1e-10)).joint(1, 1e-9), JointKind::Tangent);
    assert_eq!(turned(slightly(1e-8)).joint(1, 1e-9), JointKind::Corner);
    assert_eq!(turned(slightly(PI - 1e-10)).joint(1, 1e-9), JointKind::Reversal);
    assert_eq!(turned(slightly(PI - 1e-8)).joint(1, 1e-9), JointKind::Corner);
    // A closed chain has a joint at its start too.
    assert_eq!(square().joint(0, 1e-9), JointKind::Corner);
}

#[test]
fn a_corner_is_the_joint_where_the_tangents_turn() {
    let corner = CurveChain::new(vec![line(Vec3::ZERO, Vec3::X, 1.0), line(Vec3::X, Vec3::Y, 1.0)], false);
    assert_eq!(corner.corner(1e-9), Some(1));
    assert_eq!(square().corner(1e-9), Some(1), "the first from joint 1 on");
    let slight = CurveChain::new(
        vec![
            line(Vec3::ZERO, Vec3::X, 1.0),
            line(Vec3::X, Vec3::new(1.0, 1e-12, 0.0).normalized().expect("not zero"), 1.0),
        ],
        false,
    );
    assert_eq!(
        slight.corner(1e-9),
        None,
        "an angle times the shorter length within the tolerance"
    );
}

#[test]
fn a_closed_chain_repeats_with_its_period_and_turns_round() {
    let chain = square();
    assert_eq!(chain.period(), Some(8.0));
    for s in [0.3, 2.0, 5.5] {
        assert!(chain.eval(s + 8.0).dist(chain.eval(s)) < ROUNDING);
        assert!(chain.eval(s - 16.0).dist(chain.eval(s)) < ROUNDING);
    }
    let b = chain.bounding_box(-3.0, 20.0);
    assert!(b.contains(Vec3::ZERO) && b.contains(Vec3::new(2.0, 2.0, 0.0)));
    let spans = chain.spans(7.0, 11.0);
    assert_eq!(spans, vec![7.0, 8.0, 10.0, 11.0], "the joints one period on");
    let turned = chain.starting_at(2);
    assert!(turned.eval(turned.range().0).dist(Vec3::new(2.0, 2.0, 0.0)) < ROUNDING);
    let (opened, origin) = chain.opened(Some((1, 1.0)));
    assert!(!opened.is_closed());
    assert_eq!(
        origin,
        vec![1, 2, 3, 0, 1],
        "the cut piece after the cut first, before it last"
    );
    assert!(opened.eval(opened.range().0).dist(Vec3::new(2.0, 1.0, 0.0)) < ROUNDING);
    let (between, origin) = chain.opened(Some((1, 2.0)));
    assert_eq!(
        (between.pieces().len(), origin),
        (4, vec![2, 3, 0, 1]),
        "at the end of a piece, between two"
    );
}

#[test]
fn a_lone_closed_piece_is_cut_open_once_around() {
    let circle = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        1.0,
    ));
    let ring = CurveChain::new(vec![ChainPiece::new(circle, 0.0, 2.0 * PI, false)], true);
    assert_eq!(ring.corner(1e-9), None, "no joint");
    let (opened, origin) = ring.opened(Some((0, 1.0)));
    assert_eq!(origin, vec![0]);
    assert_eq!((opened.pieces()[0].t0, opened.pieces()[0].t1), (1.0, 1.0 + 2.0 * PI));
}

#[test]
fn a_transformed_chain_is_the_chain_transformed() {
    let circle = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        2.0,
    ));
    let ring = CurveChain::new(vec![ChainPiece::new(circle, 0.0, 2.0 * PI, false)], true);
    for chain in [line_ellipse_line(), ring] {
        for t in [motion(), motion().then(&crate::test_support::scaling())] {
            let moved = chain.similar(&t).expect("lines, arcs and ellipses have images");
            let k = chain.parameter_factor(&t);
            // The chain of the images of the pieces, linked anew, has the same parameter.
            let pieces: Vec<ChainPiece> = chain
                .pieces()
                .iter()
                .map(|p| p.similar(&t).expect("an image"))
                .collect();
            let linked = CurveChain::new(pieces, chain.is_closed());
            for s in samples(&chain, 0.5) {
                let p = t.apply_point(chain.eval(s));
                assert!(moved.eval(k * s).dist(p) < 1e-9, "{s}");
                assert!(linked.eval(k * s).dist(p) < 1e-9, "{s}");
            }
        }
    }
}

#[test]
fn pieces_split_halve_and_order_in_their_direction_of_travel() {
    let piece = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 2.0, true);
    assert_eq!((piece.start_parameter(), piece.end_parameter()), (2.0, 0.0));
    assert_eq!(piece.ordered(1, 2), (2, 1));
    let (first, second) = piece.halves();
    assert_eq!((first.t0, first.t1, second.t0, second.t1), (1.0, 2.0, 0.0, 1.0));
    assert_eq!(piece.tangent_at(0.5), -Vec3::X);
    assert_eq!(piece.around_from(0.5).t0, -1.5);
    assert_eq!(piece.length(), Ok(2.0));
}

#[test]
fn items_that_share_ends_link_into_chains_in_the_order_given() {
    // 0: 1 → 2, 1: 3 → 2, 2: 7 → 8, 3: none, 4: 3 → 4.
    let chains = link_chains(&[Some((1, 2)), Some((3, 2)), Some((7, 8)), None, Some((3, 4))]).expect("no branch");
    assert_eq!(chains.len(), 3);
    assert_eq!(chains[0].items, vec![(0, false), (1, true), (4, false)]);
    assert!(!chains[0].closed);
    assert_eq!(
        chains[1],
        ChainLinks {
            items: vec![(2, false)],
            closed: false
        }
    );
    assert_eq!(
        chains[2],
        ChainLinks {
            items: vec![(3, false)],
            closed: true
        }
    );
    // The free end of the first item begins the chain, its end if its start is joined.
    let from_end = link_chains(&[Some((2, 1)), Some((2, 3))]).expect("no branch");
    assert_eq!(from_end[0].items, vec![(0, true), (1, false)]);
    let ring = link_chains(&[Some((1, 2)), Some((3, 1)), Some((2, 3))]).expect("no branch");
    assert_eq!(ring[0].items, vec![(0, false), (2, false), (1, false)]);
    assert!(ring[0].closed);
    assert_eq!(
        link_chains(&[Some((1, 2)), Some((2, 3)), Some((4, 2))]),
        Err(ChainBranch { items: vec![0, 1, 2] })
    );
}

#[test]
fn the_signed_derivatives_follow_the_fractional_parameter_in_both_orientations() {
    let ellipse = line_ellipse_line();
    for chain in [&ellipse, &ellipse.reversed()] {
        let joints = chain.joints();
        let middle = (joints[0] + joints[1]) / 2.0;
        let half = (joints[1] - joints[0]) / 64.0;
        let (lo, hi) = (middle - half, middle + half);
        let enclosure = chain.enclosed_jet(lo, hi).expect("one regular piece");
        for s in pm_numerics::part_bounds(lo, hi, 16) {
            let at = chain.jet::<5>(s).unwrap();
            for (k, derivative) in at.iter().enumerate() {
                for (i, range) in enclosure.ranges(k).into_iter().enumerate() {
                    let x = derivative.component(i);
                    assert!(
                        range.lo() - ROUNDING <= x && x <= range.hi() + ROUNDING,
                        "{s} {k} {i} {x} {range:?}"
                    );
                }
            }
        }
        assert!(chain.enclosed_jet(joints[0] - half, joints[0] + half).is_none());
    }
}

/// The bounds of the derivatives of `chain` over [s0, s1] hold at samples: the first three against the evaluated
/// derivatives, the fourth against central differences of the third.
fn check_bounds_to_fourth(chain: &CurveChain, s0: f64, s1: f64) {
    let b = chain
        .derivative_bounds_to_fourth(s0, s1)
        .expect("bounds")
        .map(UpperBound::value);
    for k in 1..40 {
        let s = s0 + (s1 - s0) * f64::from(k) / 40.0;
        let d = chain.derivatives(s, 3);
        for order in 1..=3 {
            assert!(
                d.at(order).length() <= b[order - 1] * (1.0 + ROUNDING) + ROUNDING,
                "|C^({order})| = {} exceeds {} at {s}",
                d.at(order).length(),
                b[order - 1]
            );
        }
        let fourth =
            ((chain.derivatives(s + STEP, 3).at(3) - chain.derivatives(s - STEP, 3).at(3)) * (0.5 / STEP)).length();
        assert!(
            fourth <= b[3] * (1.0 + DIFFERENCE_TOLERANCE) + DIFFERENCE_TOLERANCE,
            "|C⁗| ≈ {fourth} exceeds {} at {s}",
            b[3]
        );
    }
}

#[test]
fn the_bounds_to_the_fourth_hold_within_a_piece_and_none_cross_a_joint() {
    // The ellipse under its rational map, alone also up to near its pole, and the lines beyond the ends.
    let chain = line_ellipse_line();
    let (start, end) = chain.range();
    let joints = chain.joints();
    check_bounds_to_fourth(&chain, joints[0] + 0.1, joints[1] - 0.1);
    check_bounds_to_fourth(&chain, start - 1.0, joints[0]);
    check_bounds_to_fourth(&chain, joints[1], end + 1.0);
    let alone = chain.piece_alone(1);
    let (lo, hi) = alone.regular_range();
    let near_pole = if lo.is_finite() {
        (lo + 0.3, joints[0])
    } else {
        (joints[1], hi - 0.3)
    };
    check_bounds_to_fourth(&alone, near_pole.0, near_pole.1);
    assert!(
        chain
            .derivative_bounds_to_fourth(joints[0] - 0.1, joints[0] + 0.1)
            .is_none()
    );
    // A range that ends a rounding past a joint ends at it: a sliver is no part of its own.
    let past = f64::from_bits(joints[0].to_bits() + 1);
    assert_eq!(
        chain.derivative_bounds_to_fourth(joints[0] - 0.1, past),
        chain.derivative_bounds_to_fourth(joints[0] - 0.1, joints[0])
    );
    assert!(chain.derivative_bounds_to_fourth(joints[0] - 0.1, past).is_some());
    // A closed chain over its closing joint, and over a range of one side: a line has no curvature.
    let s = square();
    assert!(s.derivative_bounds_to_fourth(-0.5, 0.5).is_none());
    let [speed, bend, turn, fourth] = s
        .derivative_bounds_to_fourth(8.5, 9.5)
        .expect("bounds")
        .map(UpperBound::value);
    assert!(
        speed >= 1.0 && speed - 1.0 < 1e-15,
        "the unit speed rounded up: {speed}"
    );
    assert_eq!((bend, turn, fourth), (0.0, 0.0, 0.0));
    // An arc at unit speed: the curvature 1/3 and its powers.
    let arc = line_arc_line();
    let b = arc
        .derivative_bounds_to_fourth(2.5, 3.5)
        .expect("bounds")
        .map(UpperBound::value);
    for (x, expected) in b.iter().zip([1.0, 1.0 / 3.0, 1.0 / 9.0, 1.0 / 27.0]) {
        assert!((x - expected).abs() < 1e-12, "{x} against {expected}");
    }
}

#[test]
fn a_chain_takes_taylor_pieces_where_the_curve_of_its_bounds_takes_them() {
    use crate::{Cylinder, Line2, PCurve, Surface, SurfaceCurve};
    use pm_numerics::Vec2;
    use std::sync::Arc;
    // A line of length 2 along x to (2, 0, 0), then a helix on the cylinder of radius 2 about the line x = 2, y = −2
    // from there.
    let frame = Frame::new(Vec3::new(2.0, -2.0, 0.0), Vec3::Z, Vec3::Y).expect("a frame");
    let pcurve = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.6, 0.8)));
    let helix = Curve::Surface(Arc::new(SurfaceCurve::new(
        Surface::Cylinder(Cylinder::new(frame, 2.0)),
        pcurve,
    )));
    let chain = CurveChain::new(
        vec![line(Vec3::ZERO, Vec3::X, 2.0), ChainPiece::new(helix, 0.0, 1.0, false)],
        false,
    );
    let joint = chain.joints()[0];
    let end = chain.range().1;
    assert!(chain.has_taylor_pieces(0.5, 1.5));
    assert!(!chain.has_taylor_pieces(joint + 0.1, end - 0.1));
    // The bounds are there all the same; across the joint there are none, and nothing to decide.
    assert!(chain.derivative_bounds_to_fourth(joint + 0.1, end - 0.1).is_some());
    assert!(chain.derivative_bounds_to_fourth(joint - 0.1, joint + 0.1).is_none());
    assert!(chain.has_taylor_pieces(joint - 0.1, joint + 0.1));
    // A range that starts a rounding before the joint is the part after it, the helix: a sliver counted as a part
    // would make two and give true.
    let before = f64::from_bits(joint.to_bits() - 1);
    assert!(!chain.has_taylor_pieces(before, end - 0.1));
    // A range that ends a rounding past the joint is the part before it: with the helix first, false likewise.
    let helix = chain.pieces()[1].curve.clone();
    let helix_end = helix.eval(1.0);
    let helix_first = CurveChain::new(
        vec![ChainPiece::new(helix, 0.0, 1.0, false), line(helix_end, Vec3::X, 2.0)],
        false,
    );
    let joint = helix_first.joints()[0];
    let past = f64::from_bits(joint.to_bits() + 1);
    assert!(!helix_first.has_taylor_pieces(0.1, past));
    assert!(helix_first.has_taylor_pieces(joint + 0.1, joint + 1.5));
    // A chain of curves with their own bounds takes them over every range without its parts; the general way says the
    // same for a chain whose second piece is a curve on a torus, which takes Taylor pieces with borrowed bounds: an arc
    // of length 2 of the outer equator of the torus, the circle of radius 4 about (−2, 0, 0) in the plane z = 0, from
    // where the second line starts and tangent to it.
    let lines = CurveChain::new(
        vec![
            line(Vec3::ZERO, Vec3::X, 2.0),
            line(Vec3::new(2.0, 0.0, 0.0), Vec3::Y, 2.0),
        ],
        false,
    );
    let torus = Surface::Torus(crate::Torus::new(
        Frame::new(Vec3::new(-2.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("a frame"),
        3.0,
        1.0,
    ));
    let around = Curve::Surface(Arc::new(SurfaceCurve::new(
        torus,
        PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.25, 0.0))),
    )));
    let on_torus = CurveChain::new(
        vec![line(Vec3::ZERO, Vec3::X, 2.0), ChainPiece::new(around, 0.0, 2.0, false)],
        false,
    );
    for (s0, s1) in [(0.5, 1.5), (0.5, 3.5), (2.5, 3.5)] {
        assert!(lines.has_taylor_pieces(s0, s1));
        assert_eq!(
            on_torus.has_taylor_pieces(s0, s1),
            lines.has_taylor_pieces(s0, s1),
            "[{s0}, {s1}]"
        );
    }
}

#[test]
fn a_continued_chain_that_runs_into_itself_ends_there_and_one_without_a_way_on_is_its_first_item() {
    // A lasso: 0 → 1 → 2 → 3 → 1 again ahead; behind 0 nothing goes on. The chain ends where it meets 1 again.
    let lasso = |item: usize, reversed: bool| match (item, reversed) {
        (3, false) => Some((1, false)),
        (_, false) => Some((item + 1, false)),
        (_, true) => None,
    };
    assert_eq!(continued_chain(0, lasso), vec![0, 1, 2, 3]);
    // Nothing continues the item at either end.
    assert_eq!(continued_chain(7, |_: usize, _| None), vec![7]);
}

#[test]
fn a_portion_runs_from_one_place_to_another_in_the_direction_of_travel() {
    let chain = line_arc_line();
    // From the middle of the first line (1 of 2) to the middle of the arc (π/4 of π/2): 1 + 3 π/4.
    let part = chain
        .portion((0, 1.0), (1, FRAC_PI_2 / 2.0))
        .expect("the second place is after the first");
    assert_eq!(part.pieces().len(), 2);
    assert!((part.length().expect("a length") - (1.0 + 3.0 * FRAC_PI_2 / 2.0)).abs() < 1e-12);
    assert!(part.eval(part.range().0).dist(Vec3::new(-1.0, 0.0, 0.0)) < 1e-12);
    // Within one piece, and across the whole chain.
    let inside = chain.portion((2, 0.5), (2, 1.5)).expect("a part of the last line");
    assert!((inside.length().expect("a length") - 1.0).abs() < 1e-12);
    let all = chain.portion((0, 0.0), (2, 2.0)).expect("the whole chain");
    assert!((all.length().expect("a length") - chain.length().expect("a length")).abs() < 1e-12);
}

#[test]
fn a_portion_of_a_reversed_piece_is_cut_in_the_direction_of_travel() {
    let chain = line_arc_line().reversed();
    // The reversed chain starts at the end of the last line (parameter 2 of the piece 0 of the reversed chain).
    let part = chain
        .portion((0, 1.0), (0, 0.5))
        .expect("the second place is after the first");
    assert!((part.length().expect("a length") - 0.5).abs() < 1e-12);
    assert!(part.eval(part.range().0).dist(Vec3::new(3.0, 4.0, 0.0)) < 1e-12);
    assert!(
        chain.portion((0, 0.5), (0, 1.0)).is_none(),
        "against the direction of travel"
    );
}

#[test]
fn a_portion_between_places_that_coincide_or_run_backwards_is_empty() {
    let chain = line_arc_line();
    assert!(chain.portion((1, 0.3), (1, 0.3)).is_none());
    assert!(chain.portion((1, 0.5), (0, 1.0)).is_none());
    // The end of a piece and the start of the next are one place: nothing lies between them.
    assert!(chain.portion((0, 2.0), (1, 0.0)).is_none());
}
