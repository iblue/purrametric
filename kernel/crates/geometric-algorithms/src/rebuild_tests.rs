use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use pm_geometry::{Circle, Curve, Frame, KnotVector, Line, Nurbs};
use pm_numerics::{cos, sin};

use super::*;
use crate::{GeometricAlgorithmsChain, GeometricAlgorithmsCurve, PROJECTION_TARGET};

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

/// The control points of [`wave`].
fn wave_points() -> Vec<Vec3> {
    (0..8)
        .map(|i| {
            let x = i as f64 * 3.0;
            Vec3::new(x, 2.0 * sin(x / 3.0), 0.5 * cos(x / 2.0))
        })
        .collect()
}

/// The chain of one B-spline of `degree` over [0, 1] with uniform simple knots through the control points `points`.
fn spline(degree: usize, points: Vec<Vec3>) -> CurveChain {
    let spans = points.len() - degree;
    let inner = (1..spans).map(|i| i as f64 / spans as f64);
    let knots: Vec<f64> = std::iter::repeat_n(0.0, degree + 1)
        .chain(inner)
        .chain(std::iter::repeat_n(1.0, degree + 1))
        .collect();
    let knots = KnotVector::new(degree, knots, false).expect("valid knots");
    let curve = Curve::Nurbs(Arc::new(
        Nurbs::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ));
    CurveChain::new(vec![ChainPiece::new(curve, 0.0, 1.0, false)], false)
}

/// A wavy cubic in space over [0, 1] whose control points are no fit of a lower degree.
fn wave() -> CurveChain {
    spline(3, wave_points())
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

/// The fit of `count` control points of `rebuilding` round by round: its places, and the least squares at the shares
/// and after each of `rounds` rounds of the parameter correction.
fn rounds_of(rebuilding: &Rebuilding, count: usize, rounds: usize) -> (Vec<Place>, Vec<Fitted>) {
    let (knots, corner_points) = rebuilding.knots(count);
    let layings = rebuilding.layings(count, &corner_points);
    let places = rebuilding.places(&knots).expect("places");
    let shares = places.iter().map(|p| p.share).collect();
    let mut fits = vec![rebuilding.fitted(&knots, &layings, &places, shares).expect("a fit")];
    for _ in 0..rounds {
        let next = rebuilding
            .corrected(&knots, &layings, &places, fits.last().expect("a fit"))
            .expect("a fit");
        fits.push(next);
    }
    (places, fits)
}

/// The sum of the squared distances between the places and the points of `fitted` that stand for them.
fn sum_of(places: &[Place], fitted: &Fitted) -> f64 {
    places
        .iter()
        .zip(&fitted.ts)
        .map(|(p, &t)| {
            let d = fitted.data.eval(t).dist(p.point);
            d * d
        })
        .sum()
}

/// The deviation of `fitted`, a fit of the chain of `rebuilding` without kept corners.
fn deviation_of(rebuilding: &Rebuilding, fitted: &Fitted) -> f64 {
    largest_distance(rebuilding.chain, &[], &fitted.data.chain().expect("regular"))
}

#[test]
fn a_b_spline_whose_parameter_is_its_share_of_the_length_gives_itself_back() {
    // The base at s stands for the chain at the share s of its length. A B-spline whose parameter is that share, here
    // a straight one with its control points at their Greville abscissae along a line, is its own first fit: the
    // rebuild with its degree and count gives back its control points. A curve of the kernel is C2 within, so the
    // degrees from 3.
    let start = Vec3::new(1.0, -1.0, 3.0);
    let along = Vec3::new(2.0, 1.0, -2.0) * (1.0 / 3.0);
    for degree in [3, 4, 5] {
        let count = degree + 4;
        let spans = count - degree;
        let mut knots = vec![0.0; degree + 1];
        knots.extend((1..spans).map(|i| i as f64 / spans as f64));
        knots.extend(vec![1.0; degree + 1]);
        let points: Vec<Vec3> = pm_geometry::greville_abscissae(degree, &knots, false)
            .iter()
            .map(|&g| start + along * (10.0 * g))
            .collect();
        let chain = spline(degree, points.clone());
        let rebuilt = chain
            .rebuilt(&[], &rebuild(degree as u32, RebuildMethod::Count(count as u32)))
            .expect("a fit");
        for (p, q) in rebuilt.data().points().iter().zip(&points) {
            assert!(p.dist(*q) <= FIT_ACCURACY, "{degree}: {p:?} against {q:?}");
        }
    }
}

#[test]
fn a_curved_b_spline_rebuilt_with_its_degree_and_count_comes_closer_than_the_first_fit() {
    // A cubic Bézier span and the wave, B-splines with uniform knots whose parameter is not their share of the
    // length: the base with their degree and count is not the input. The rounds bring it closer than the first fit
    // at the shares, and the deviation says how far it stays.
    let span = vec![
        Vec3::ZERO,
        Vec3::new(1.0, 3.0, 0.0),
        Vec3::new(5.0, -1.0, 2.0),
        Vec3::new(6.0, 2.0, 1.0),
    ];
    for points in [span, wave_points()] {
        let chain = spline(3, points.clone());
        let r = rebuild(3, RebuildMethod::Count(points.len() as u32));
        let rebuilding = Rebuilding::new(&chain, &[], &r).expect("measured");
        let (_, fits) = rounds_of(&rebuilding, points.len(), REBUILD_CORRECTIONS);
        let (first, last) = (
            deviation_of(&rebuilding, &fits[0]),
            deviation_of(&rebuilding, &fits[REBUILD_CORRECTIONS]),
        );
        assert!(last < first, "{last} against {first}");
        let rebuilt = chain.rebuilt(&[], &r).expect("a fit");
        assert_eq!(rebuilt.deviation(), last);
        assert!(distance_to_chain(&rebuilt, &chain) <= last + PROJECTION_TARGET);
    }
}

#[test]
fn the_deviation_is_the_largest_distance_both_ways() {
    // The deviation against the distances of the fit from the chain and of the chain from the fit at 400 places each:
    // not below them, and above them by no more than the maxima between the places.
    let chain = wave();
    for count in [4, 6, 10] {
        let rebuilt = chain
            .rebuilt(&[], &rebuild(3, RebuildMethod::Count(count)))
            .expect("a fit");
        let base = rebuilt.data().chain().expect("regular");
        let sampled = distance_to_chain(&rebuilt, &chain).max(
            (0..=400)
                .map(|i| {
                    let point = chain.pieces()[0].curve.eval(i as f64 / 400.0);
                    let piece = &base.pieces()[0];
                    piece.curve.project(point, piece.t0, piece.t1).1
                })
                .fold(0.0, f64::max),
        );
        let deviation = rebuilt.deviation();
        assert!(
            sampled <= deviation + PROJECTION_TARGET,
            "{count}: {sampled} against {deviation}"
        );
        assert!(deviation <= 1.01 * sampled, "{count}: {deviation} against {sampled}");
        assert_eq!(rebuilt.deviation_of(&chain, &base), deviation);
    }
}

#[test]
fn the_deviation_of_another_curve_of_the_knots_measures_it_as_the_fit() {
    // The fit of a planar arc with its control points lifted by 0.5 out of the plane: every point of the lifted curve
    // lies 0.5 above one of the fit, so its deviation lies within that of the fit of 0.5.
    let arc = CurveChain::new(vec![ChainPiece::new(circle(20.0), 0.0, FRAC_PI_2, false)], false);
    let rebuilt = arc.rebuilt(&[], &rebuild(3, RebuildMethod::Count(6))).expect("a fit");
    let lifted = rebuilt
        .data()
        .with_points(
            rebuilt.data().points().iter().map(|&p| p + Vec3::Z * 0.5).collect(),
            Vec::new(),
        )
        .expect("no weights");
    let deviation = rebuilt.deviation_of(&arc, &lifted.chain().expect("regular"));
    assert!(
        (deviation - 0.5).abs() <= rebuilt.deviation() + PROJECTION_TARGET,
        "{deviation}"
    );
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
fn a_quarter_circle_rebuilt_with_a_tolerance_takes_a_count_within_it_whose_predecessor_is_not() {
    let arc = CurveChain::new(vec![ChainPiece::new(circle(20.0), 0.0, FRAC_PI_2, false)], false);
    let rebuilt = arc
        .rebuilt(&[], &rebuild(3, RebuildMethod::Tolerance(1e-4)))
        .expect("a fit");
    assert!(rebuilt.reached());
    assert!(rebuilt.deviation() <= 1e-4);
    assert!(distance_to_chain(&rebuilt, &arc) <= 1e-4 + 2.0 * LINEAR_RESOLUTION);
    let fewer = arc
        .rebuilt(&[], &rebuild(3, RebuildMethod::Count(rebuilt.count() as u32 - 1)))
        .expect("a fit");
    assert!(fewer.deviation() > 1e-4, "{}", fewer.deviation());
}

#[test]
fn on_a_quarter_circle_the_deviation_falls_with_the_count() {
    // The count method with 4, 6 and 10 cubic points. On a chain whose windings the spans do not resolve it need not
    // fall; on the quarter circle it does.
    let arc = CurveChain::new(vec![ChainPiece::new(circle(20.0), 0.0, FRAC_PI_2, false)], false);
    let deviations = [4, 6, 10].map(|count| {
        arc.rebuilt(&[], &rebuild(3, RebuildMethod::Count(count)))
            .expect("a fit")
            .deviation()
    });
    assert!(
        deviations[0] > deviations[1] && deviations[1] > deviations[2],
        "{deviations:?}"
    );
}

#[test]
fn every_round_lowers_the_sum_and_the_ends_of_the_stretches_keep_their_parameters() {
    // Moving to the foot lengthens no distance, and the least squares at fixed parameters are the least for them. The
    // places at the ends of the chain and at a kept corner keep their parameters, whether their points are held or not.
    let arc = CurveChain::new(vec![ChainPiece::new(circle(20.0), 0.0, FRAC_PI_2, false)], false);
    // A line into a quarter circle at a right angle, the corner kept.
    let ell = CurveChain::new(
        vec![
            line(Vec3::new(6.0, 0.0, 0.0), -Vec3::X, 4.0),
            ChainPiece::new(circle(2.0), 0.0, FRAC_PI_2, false),
        ],
        false,
    );
    let cases = [
        (&arc, vec![], true),
        (&arc, vec![], false),
        (&wave(), vec![], false),
        (&ell, vec![1], true),
    ];
    for (chain, kept, hold_ends) in cases {
        for count in [8, 10] {
            let r = Rebuild {
                hold_ends,
                keep_corners: !kept.is_empty(),
                ..rebuild(3, RebuildMethod::Count(count as u32))
            };
            let rebuilding = Rebuilding::new(chain, &kept, &r).expect("measured");
            let (places, fits) = rounds_of(&rebuilding, count, REBUILD_CORRECTIONS);
            for w in fits.windows(2) {
                let (before, after) = (sum_of(&places, &w[0]), sum_of(&places, &w[1]));
                assert!(after <= before, "{count}: {after} against {before}");
            }
            for (place, &t) in places.iter().zip(&fits[REBUILD_CORRECTIONS].ts) {
                if place.end {
                    assert_eq!(t, place.share);
                }
            }
            let ends = places.iter().filter(|p| p.end).count();
            assert_eq!(ends, 2 + kept.len(), "the ends of the chain and the kept corners");
        }
    }
}

#[test]
fn one_span_of_the_highest_degree_is_fitted_with_its_ends_held_and_with_its_tangents_held() {
    // A Bézier span of the highest degree in space, rebuilt with its own degree and count: its places determine the
    // span, ends held and tangents held, and the deviation is the largest distance of the base from it.
    let degree = MAX_NURBS_DEGREE;
    let points: Vec<Vec3> = (0..=degree)
        .map(|i| {
            let a = i as f64 * 0.35;
            Vec3::new(4.0 * a, 3.0 * sin(a), 2.0 * cos(1.3 * a))
        })
        .collect();
    let chain = spline(degree, points);
    for hold_tangents in [false, true] {
        let r = Rebuild {
            hold_tangents,
            ..rebuild(degree as u32, RebuildMethod::Count(degree as u32 + 1))
        };
        let rebuilt = chain.rebuilt(&[], &r).expect("a fit");
        assert_eq!(rebuilt.count(), degree + 1);
        let deviation = rebuilt.deviation();
        assert!(
            distance_to_chain(&rebuilt, &chain) <= deviation + PROJECTION_TARGET,
            "{hold_tangents}: {deviation}"
        );
    }
}

#[test]
fn with_its_ends_not_held_the_distances_at_the_ends_lie_within_the_deviation() {
    // The places at the ends of the chain keep the parameters 0 and 1: the chain stands for the whole base, and a free
    // end does not run where no place sees it. Measured apart from the rebuild, the ends of the chain lie within the
    // deviation of the base, and every point of the base, its ends among them, within the deviation of the chain.
    let arc = CurveChain::new(vec![ChainPiece::new(circle(20.0), 0.0, FRAC_PI_2, false)], false);
    for (chain, degree, count) in [(&arc, 3, 4), (&arc, 3, 6), (&wave(), 3, 6), (&wave(), 5, 9)] {
        let r = Rebuild {
            hold_ends: false,
            ..rebuild(degree, RebuildMethod::Count(count))
        };
        let rebuilt = chain.rebuilt(&[], &r).expect("a fit");
        let deviation = rebuilt.deviation();
        let base = rebuilt.data().chain().expect("regular");
        let pieces = chain.pieces();
        for end in [pieces[0].start(), pieces[pieces.len() - 1].end()] {
            let distance = base
                .pieces()
                .iter()
                .map(|p| p.curve.project(end, p.t0, p.t1).1)
                .fold(f64::INFINITY, f64::min);
            assert!(
                distance <= deviation + PROJECTION_TARGET,
                "{count}: {distance} against {deviation}"
            );
        }
        assert!(distance_to_chain(&rebuilt, chain) <= deviation + PROJECTION_TARGET);
    }
}

#[test]
fn the_same_curve_cut_into_pieces_gives_the_same_base() {
    // A quarter circle as one piece and as five, and the wave as one piece and cut at four parameters: the places lie
    // by the share of the length alone, so the bases agree within the linear resolution.
    let whole = CurveChain::new(vec![ChainPiece::new(circle(20.0), 0.0, FRAC_PI_2, false)], false);
    let cuts = [0.0, 0.2, 0.5, 0.9, 1.3, FRAC_PI_2];
    let cut = CurveChain::new(
        cuts.windows(2)
            .map(|w| ChainPiece::new(circle(20.0), w[0], w[1], false))
            .collect(),
        false,
    );
    let wave = wave();
    let curve = wave.pieces()[0].curve.clone();
    let at = [0.0, 0.13, 0.4, 0.55, 0.81, 1.0];
    let wave_cut = CurveChain::new(
        at.windows(2)
            .map(|w| ChainPiece::new(curve.clone(), w[0], w[1], false))
            .collect(),
        false,
    );
    for (one, many) in [(&whole, &cut), (&wave, &wave_cut)] {
        for count in [4, 7, 12] {
            let r = rebuild(3, RebuildMethod::Count(count));
            let (a, b) = (
                one.rebuilt(&[], &r).expect("a fit"),
                many.rebuilt(&[], &r).expect("a fit"),
            );
            for (p, q) in a.data().points().iter().zip(b.data().points()) {
                assert!(p.dist(*q) <= LINEAR_RESOLUTION, "{count}: {p:?} against {q:?}");
            }
        }
    }
}

#[test]
fn a_planar_input_gives_a_base_in_its_plane_for_every_degree() {
    // The wave laid into a tilted plane: every control point of every rebuild lies in it.
    let normal = Vec3::new(1.0, -2.0, 2.0) * (1.0 / 3.0);
    let u = normal.any_perpendicular();
    let v = normal.cross(u);
    let origin = Vec3::new(3.0, 1.0, -2.0);
    let points: Vec<Vec3> = wave_points()
        .iter()
        .map(|p| origin + u * p.x + v * (p.y + p.z))
        .collect();
    let chain = spline(3, points);
    for degree in REBUILD_MIN_DEGREE..=MAX_NURBS_DEGREE as u32 {
        let rebuilt = chain
            .rebuilt(&[], &rebuild(degree, RebuildMethod::Count(degree + 3)))
            .expect("a fit");
        for &point in rebuilt.data().points() {
            let off = (point - origin).dot(normal).abs();
            assert!(off <= FIT_ACCURACY, "{degree}: {point:?} lies {off} off the plane");
        }
    }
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
    for degree in REBUILD_MIN_DEGREE..=MAX_NURBS_DEGREE as u32 {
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
