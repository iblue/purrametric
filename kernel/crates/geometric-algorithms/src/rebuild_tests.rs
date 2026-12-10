use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use pm_geometry::FIT_TRUE_ACCURACY;
use pm_geometry::{Circle, Curve, Frame, KnotVector, Line, Nurbs};
use pm_numerics::{cos, sin};

use super::*;
use crate::{GeometricAlgorithmsChain, GeometricAlgorithmsCurve};

/// The rebuild of `degree` with `method`, ends held, tangents not.
fn rebuild(degree: u32, method: RebuildMethod) -> Rebuild {
    Rebuild {
        degree,
        method,
        hold_ends: true,
        hold_tangents: false,
        keep_corners: false,
    }
}

/// A line from `from` along `along` over [0, `length`].
fn line(from: Vec3, along: Vec3, length: f64) -> ChainPiece {
    ChainPiece::new(Curve::Line(Line::new(from, along)), 0.0, length, false)
}

/// The circle of radius `r` about z through the origin's x axis.
fn circle(r: f64) -> Curve {
    Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        r,
    ))
}

/// A wavy cubic in space over [0, 1] whose control points are no fit of a lower degree.
fn wave() -> CurveChain {
    let points: Vec<Vec3> = (0..8)
        .map(|i| {
            let x = i as f64 * 3.0;
            Vec3::new(x, 2.0 * sin(x / 3.0), 0.5 * cos(x / 2.0))
        })
        .collect();
    let knots = KnotVector::new(
        3,
        [vec![0.0; 4], vec![0.2, 0.4, 0.6, 0.8], vec![1.0; 4]].concat(),
        false,
    )
    .expect("valid knots");
    let curve = Curve::Nurbs(Arc::new(
        Nurbs::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ));
    CurveChain::new(vec![ChainPiece::new(curve, 0.0, 1.0, false)], false)
}

/// The largest distance of the data of `rebuilt` from `chain`, at 400 places of the data, each projected onto the
/// nearest piece.
fn distance_to_chain(rebuilt: &Rebuilt, chain: &CurveChain) -> f64 {
    (0..=400)
        .map(|i| {
            let point = rebuilt.data().eval(i as f64 / 400.0);
            chain
                .pieces()
                .iter()
                .map(|p| {
                    let (start, _) = p.curve.project(point, p.t0, p.t1);
                    foot_near(&p.curve, point, p.t0, p.t1, start).at.dist(point)
                })
                .fold(f64::INFINITY, f64::min)
        })
        .fold(0.0, f64::max)
}

#[test]
fn the_correction_brings_a_curve_of_the_degree_and_count_of_the_rebuild_close_to_itself() {
    // A cubic Bézier span is data of 4 points of degree 3: the rebuild with them starts at the share of the arc length,
    // and the correction moves the parameters towards those of the span. The rounds converge linearly and end when one
    // gains less than the accuracy of a fit: close to the span, not on it.
    let points = vec![
        Vec3::ZERO,
        Vec3::new(1.0, 3.0, 0.0),
        Vec3::new(5.0, -1.0, 2.0),
        Vec3::new(6.0, 2.0, 1.0),
    ];
    let knots = KnotVector::new(3, [vec![0.0; 4], vec![1.0; 4]].concat(), false).expect("valid knots");
    let curve = Curve::Nurbs(Arc::new(
        Nurbs::new(Arc::new(knots), points.clone(), Vec::new()).expect("regular"),
    ));
    let chain = CurveChain::new(vec![ChainPiece::new(curve, 0.0, 1.0, false)], false);
    let rebuilding = Rebuilding::new(&chain, &[], &rebuild(3, RebuildMethod::Count(4))).expect("measured");
    let rebuilt = chain.rebuilt(&[], &rebuild(3, RebuildMethod::Count(4))).expect("a fit");
    assert_eq!(rebuilt.count(), 4);
    assert!(rebuilt.rounds() > 1, "the parameters were corrected");
    // The first round alone, at the shares of the arc length, against the corrected fit.
    let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let places = rebuilding.places(&knots).expect("places");
    let shares: Vec<f64> = places.iter().map(|p| p.share).collect();
    let layings = rebuilding.layings(4, &[]);
    let exact: Vec<Vec3> = places.iter().map(|p| p.point).collect();
    let (first, _) = SplineData::least_squares(3, knots, false, &layings, &shares, &exact).expect("a fit");
    let (_, first_deviation) = rebuilding.measured_fit(&first, &places, &shares).expect("measured");
    assert!(
        rebuilt.deviation() < first_deviation / 10.0,
        "{} against {first_deviation}",
        rebuilt.deviation()
    );
    assert!(rebuilt.deviation() < 1e-3, "{}", rebuilt.deviation());
}

#[test]
fn the_deviation_measured_both_ways_bounds_the_distance_of_the_fit() {
    // Measured at the places and halfway between their feet, the deviation lies below the true one between them, by
    // at most the factor of every fit of the kernel measured at its places.
    let chain = wave();
    for count in [4, 6, 10] {
        let rebuilt = chain
            .rebuilt(&[], &rebuild(3, RebuildMethod::Count(count)))
            .expect("a fit");
        let measured = distance_to_chain(&rebuilt, &chain);
        assert!(
            measured <= FIT_TRUE_ACCURACY / FIT_ACCURACY * rebuilt.deviation(),
            "{count}: {measured} against {}",
            rebuilt.deviation()
        );
    }
}

#[test]
fn a_tolerance_finds_the_fewest_points_within_it() {
    let chain = wave();
    let tolerance = 0.01;
    let rebuilt = chain
        .rebuilt(&[], &rebuild(3, RebuildMethod::Tolerance(tolerance)))
        .expect("a fit");
    assert!(rebuilt.reached());
    assert!(
        rebuilt.deviation() <= tolerance + LINEAR_RESOLUTION,
        "{}",
        rebuilt.deviation()
    );
    // One point less misses it: the count found is the fewest.
    let fewer = rebuild(3, RebuildMethod::Count(rebuilt.count() as u32 - 1));
    let below = chain.rebuilt(&[], &fewer).expect("a fit");
    assert!(
        below.deviation() > tolerance + LINEAR_RESOLUTION,
        "{}",
        below.deviation()
    );
}

#[test]
fn a_tolerance_the_most_points_miss_gives_the_closest_fit_found() {
    // A quarter circle of radius 20 by quadratics of at most 12 points: none lies within 20 microns, and the search
    // gives the closest of the counts it tried (3, 4, 6, 10, 12: the spans doubled, the last bounded by the most).
    let arc = CurveChain::new(vec![ChainPiece::new(circle(20.0), 0.0, FRAC_PI_2, false)], false);
    let tolerance = 2.0 * LINEAR_RESOLUTION;
    let rebuilding = Rebuilding::new(&arc, &[], &rebuild(2, RebuildMethod::Tolerance(tolerance))).expect("measured");
    let (fit, reached) = rebuilding.search(tolerance, 3, 12).expect("fits");
    assert!(!reached);
    let tried: Vec<f64> = [3, 4, 6, 10, 12]
        .iter()
        .map(|&c| rebuilding.fit(c).expect("a fit").deviation)
        .collect();
    let smallest = tried.iter().copied().fold(f64::INFINITY, f64::min);
    assert!(smallest > tolerance + LINEAR_RESOLUTION, "{tried:?}");
    assert_eq!(fit.deviation, smallest, "{tried:?}");
    assert_eq!(fit.data.points().len(), 12);
}

#[test]
fn a_kept_corner_is_a_control_point_on_it_and_cuts_the_data_into_stretches() {
    // An L of two lines, the corner kept, cubic: two straight stretches, the fit on the chain.
    let chain = CurveChain::new(
        vec![
            line(Vec3::ZERO, Vec3::X, 4.0),
            line(Vec3::new(4.0, 0.0, 0.0), Vec3::Y, 2.0),
        ],
        false,
    );
    let r = Rebuild {
        keep_corners: true,
        ..rebuild(3, RebuildMethod::Count(9))
    };
    let rebuilt = chain.rebuilt(&[1], &r).expect("a fit");
    let corner = rebuilt.corners()[0];
    assert_eq!(corner.joint, 1);
    assert!(rebuilt.data().points()[corner.point].dist(Vec3::new(4.0, 0.0, 0.0)) < 1e-12);
    assert!(rebuilt.deviation() < 1e-9, "{}", rebuilt.deviation());
    // The corner lies at its share of the arc length, 4 of 6, a knot of multiplicity 3.
    let at_corner = rebuilt
        .data()
        .knots()
        .iter()
        .filter(|&&k| (k - 4.0 / 6.0).abs() < 1e-15)
        .count();
    assert_eq!(at_corner, 3);
    // The 9 points leave 9 − 4 − 3 = 2 simple knots, spread by length: both on the longer leg... or one each by the
    // largest remainder (2 · 4/6 = 1.33, 2 · 2/6 = 0.67: one each, the second by its remainder).
    let simple: Vec<f64> = rebuilt.data().knots()[4..rebuilt.data().knots().len() - 4]
        .iter()
        .copied()
        .filter(|k| (k - 4.0 / 6.0).abs() > 1e-15)
        .collect();
    assert_eq!(simple.len(), 2);
    assert!(simple[0] < 4.0 / 6.0 && simple[1] > 4.0 / 6.0, "{simple:?}");
    let chained = rebuilt.data().chain().expect("regular");
    assert_eq!(chained.pieces().len(), 2);
}

#[test]
fn without_the_corner_kept_the_fit_runs_smoothly_past_it_and_its_deviation_says_how_far() {
    let chain = CurveChain::new(
        vec![
            line(Vec3::ZERO, Vec3::X, 4.0),
            line(Vec3::new(4.0, 0.0, 0.0), Vec3::Y, 4.0),
        ],
        false,
    );
    let rebuilt = chain.rebuilt(&[], &rebuild(3, RebuildMethod::Count(6))).expect("a fit");
    assert!(rebuilt.corners().is_empty());
    assert_eq!(rebuilt.data().chain().expect("regular").pieces().len(), 1);
    assert!(rebuilt.deviation() > 0.01, "{}", rebuilt.deviation());
    assert!(distance_to_chain(&rebuilt, &chain) <= 1.05 * rebuilt.deviation());
}

#[test]
fn a_quadratic_is_one_piece_per_span_and_three_points_are_one_bezier_span() {
    let chain = wave();
    let three = chain.rebuilt(&[], &rebuild(2, RebuildMethod::Count(3))).expect("a fit");
    assert_eq!(three.data().chain().expect("regular").pieces().len(), 1);
    let six = chain.rebuilt(&[], &rebuild(2, RebuildMethod::Count(6))).expect("a fit");
    let pieces = six.data().chain().expect("regular");
    assert_eq!(pieces.pieces().len(), 4);
    for j in 1..4 {
        assert_eq!(pieces.joint(j, LINEAR_RESOLUTION), pm_geometry::JointKind::Tangent);
    }
    assert!(six.deviation() < three.deviation());
}

#[test]
fn held_tangents_lie_on_the_tangents_of_the_chain_at_its_ends() {
    let chain = wave();
    let r = Rebuild {
        hold_tangents: true,
        ..rebuild(5, RebuildMethod::Count(8))
    };
    let rebuilt = chain.rebuilt(&[], &r).expect("a fit");
    let points = rebuilt.data().points();
    let pieces = chain.pieces();
    let start = pieces[0].tangent_at(0.0).normalized().expect("regular");
    let end = pieces[0].tangent_at(1.0).normalized().expect("regular");
    assert!((points[1] - points[0]).cross(start).length() < 1e-9 && (points[1] - points[0]).dot(start) > 0.0);
    assert!((points[7] - points[6]).cross(end).length() < 1e-9 && (points[7] - points[6]).dot(end) > 0.0);
}

#[test]
fn a_held_tangent_that_would_leave_its_end_backwards_is_refused() {
    // A hook: a half circle of radius 0.1 that leaves the start along −x and turns, then 10 along +x. A cubic span
    // follows the long line, so its second control point lies along +x from the start: against the tangent held.
    let turn = Frame::new(Vec3::new(0.0, 0.1, 0.0), -Vec3::Z, -Vec3::Y).expect("not parallel");
    let chain = CurveChain::new(
        vec![
            ChainPiece::new(Curve::Circle(Circle::new(turn, 0.1)), 0.0, std::f64::consts::PI, false),
            line(Vec3::new(0.0, 0.2, 0.0), Vec3::X, 10.0),
        ],
        false,
    );
    let r = Rebuild {
        hold_tangents: true,
        ..rebuild(3, RebuildMethod::Count(4))
    };
    assert_eq!(
        chain.rebuilt(&[], &r).map(|r| r.count()),
        Err(RebuildError::TangentNotHeld { end: 0 })
    );
}

#[test]
fn a_closed_chain_gives_periodic_data_and_with_a_kept_corner_begins_there() {
    // A full circle: periodic data, smooth where it closes, no corner.
    let round = CurveChain::new(vec![ChainPiece::new(circle(5.0), 0.0, TAU, false)], true);
    let rebuilt = round.rebuilt(&[], &rebuild(3, RebuildMethod::Count(8))).expect("a fit");
    assert!(rebuilt.data().is_periodic());
    assert_eq!(rebuilt.count(), 8);
    assert!(rebuilt.deviation() < 0.01, "{}", rebuilt.deviation());
    assert!(distance_to_chain(&rebuilt, &round) <= 1.05 * rebuilt.deviation());
    // A half disc: the arc and its diameter, both joints kept: the data begin at the first kept corner (joint 0, the
    // start of the arc), whose control point is the last; the other is a knot of multiplicity 3.
    let r = 5.0;
    let disc = CurveChain::new(
        vec![
            ChainPiece::new(circle(r), 0.0, std::f64::consts::PI, false),
            line(Vec3::new(-r, 0.0, 0.0), Vec3::X, 2.0 * r),
        ],
        true,
    );
    let kept = Rebuild {
        keep_corners: true,
        ..rebuild(3, RebuildMethod::Count(12))
    };
    let rebuilt = disc.rebuilt(&[0, 1], &kept).expect("a fit");
    assert!(rebuilt.data().is_periodic());
    assert_eq!(rebuilt.start_piece(), 0);
    let corners = rebuilt.corners();
    assert_eq!((corners[0].point, corners[0].joint), (11, 0));
    assert_eq!(corners[1].joint, 1);
    assert!(rebuilt.data().points()[11].dist(Vec3::new(r, 0.0, 0.0)) < 1e-12);
    assert!(rebuilt.data().points()[corners[1].point].dist(Vec3::new(-r, 0.0, 0.0)) < 1e-12);
    let pieces = rebuilt.data().chain().expect("regular");
    assert!(pieces.is_closed() && pieces.pieces().len() == 2);
    // Begun at the second joint: the base starts at the diameter.
    let later = disc.rebuilt(&[1], &kept).expect("a fit");
    assert_eq!(later.start_piece(), 1);
    assert!(later.data().eval(0.0).dist(Vec3::new(-r, 0.0, 0.0)) < 1e-12);
}

#[test]
fn the_fewest_and_the_most_points_follow_from_what_is_held() {
    let r = rebuild(5, RebuildMethod::Count(6));
    assert_eq!(
        (
            r.fewest(0, false),
            r.fewest(2, false),
            r.fewest(0, true),
            r.fewest(3, true)
        ),
        (6, 16, 6, 15)
    );
    assert_eq!(r.most(), FIT_MAX_SPANS as u32 + 5);
}

#[test]
fn a_quarter_circle_rebuilt_with_a_tolerance_lies_within_it_and_the_rounds_end() {
    let arc = CurveChain::new(vec![ChainPiece::new(circle(20.0), 0.0, FRAC_PI_2, false)], false);
    let rebuilt = arc
        .rebuilt(&[], &rebuild(3, RebuildMethod::Tolerance(1e-4)))
        .expect("a fit");
    assert!(rebuilt.reached());
    assert!(distance_to_chain(&rebuilt, &arc) <= 1e-4 + 2.0 * LINEAR_RESOLUTION);
}

#[test]
#[should_panic(expected = "a rebuild has a degree from 2")]
fn a_degree_below_two_is_a_violated_precondition() {
    let _ = wave().rebuilt(&[], &rebuild(1, RebuildMethod::Count(4)));
}

#[test]
#[should_panic(expected = "control points, got 3")]
fn a_count_below_the_fewest_is_a_violated_precondition() {
    let _ = wave().rebuilt(&[], &rebuild(3, RebuildMethod::Count(3)));
}

#[test]
fn a_closed_chain_with_one_kept_corner_takes_a_simple_knot_more_than_one_span() {
    // A D: a half circle of radius 2 and its diameter, one corner kept: one stretch from the corner round to it. One
    // span would be p points, fewer than any B-spline data of degree p have: the fewest are p + 1.
    let half = ChainPiece::new(circle(2.0), 0.0, std::f64::consts::PI, false);
    let diameter = line(Vec3::new(-2.0, 0.0, 0.0), Vec3::X, 4.0);
    let chain = CurveChain::new(vec![half, diameter], true);
    let r = rebuild(3, RebuildMethod::Count(4));
    assert_eq!(r.fewest(1, true), 4);
    let rebuilt = chain.rebuilt(&[1], &r).expect("a fit");
    assert_eq!(rebuilt.count(), 4);
    assert!(rebuilt.data().is_periodic());
    let corner = rebuilt.corners()[0];
    assert_eq!((corner.joint, corner.point, corner.share), (1, 3, 0.0));
    assert_eq!(rebuilt.data().points()[3], Vec3::new(-2.0, 0.0, 0.0));
    assert_eq!(rebuilt.start_piece(), 1);
}

#[test]
fn a_straight_input_gives_a_straight_base_for_every_degree_and_count() {
    // Two lines along one direction, joined: the special case of a chain whose every fit is the line, against the
    // general fit. Every control point lies on the line, and the deviation is that of a fit.
    let start = Vec3::new(1.0, -1.0, 3.0);
    let along = Vec3::new(1.0, 2.0, 2.0) * (1.0 / 3.0);
    let chain = CurveChain::new(
        vec![line(start, along, 4.0), line(start + along * 4.0, along, 8.0)],
        false,
    );
    for degree in REBUILD_MIN_DEGREE..=5 {
        for count in degree + 1..=degree + 6 {
            let rebuilt = chain
                .rebuilt(&[], &rebuild(degree, RebuildMethod::Count(count)))
                .expect("a fit");
            assert!(
                rebuilt.deviation() <= FIT_ACCURACY,
                "{degree}, {count}: {}",
                rebuilt.deviation()
            );
            for &point in rebuilt.data().points() {
                let off = (point - start).cross(along).length();
                assert!(
                    off <= FIT_ACCURACY,
                    "{degree}, {count}: {point:?} lies {off} off the line"
                );
            }
        }
    }
}
