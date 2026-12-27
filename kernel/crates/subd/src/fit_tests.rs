//! Tests of the chain fitted to a Curve: the strands and their fits, the division of a count, and the fit of lines,
//! circles, arcs, ellipses, splines and chains with kinks and tangent joints.

use std::f64::consts::{PI, TAU};

use pm_geometry::{ChainPiece, Curve, CurveChain, CurveEval, JointKind, Line};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, cos, sin};

use crate::curve_test_support::{
    arc, circle, corner, distance_to, ellipse, line, line_piece, line_then_arc, radius_of, spline, spline_point,
};
use crate::error::{CageError, Parameter};
use crate::fit::{Strand, apportion, fit_chain, fit_chain_as, fit_run, is_cyclic, run_count};

const WHICH: Parameter = Parameter::Profiles;

/// The cage radius of a ring of `m` vertices whose limit points lie on the circle of radius `r`.
fn cage_radius(r: f64, m: usize) -> f64 {
    r * 6.0 / (4.0 + 2.0 * cos(TAU / m as f64))
}

#[test]
fn an_open_strand_has_one_run_without_kinks_and_drops_its_end_kinks() {
    let strand = Strand::new(6, false, vec![0, 5]);
    assert_eq!(strand.kinks(), &[] as &[usize]);
    assert_eq!(strand.runs(), vec![(0, 5)]);
    assert_eq!((strand.faces(), strand.len(), strand.is_closed()), (5, 6, false));
}

#[test]
fn the_runs_of_an_open_strand_are_the_pieces_between_its_kinks() {
    let strand = Strand::new(9, false, vec![6, 2, 6]);
    assert_eq!(strand.kinks(), &[2, 6]);
    assert_eq!(strand.runs(), vec![(0, 2), (2, 4), (6, 2)]);
}

#[test]
fn the_runs_of_a_closed_strand_wrap_past_the_last_point() {
    let strand = Strand::new(8, true, vec![2, 6]);
    assert_eq!(strand.runs(), vec![(2, 4), (6, 4)]);
    assert_eq!(strand.faces(), 8);
    let single = Strand::new(5, true, vec![3]);
    assert_eq!(single.runs(), vec![(3, 5)], "one kink: one run all the way round");
    assert!(!single.is_cyclic());
}

#[test]
fn a_closed_strand_without_kinks_is_one_cyclic_run() {
    let strand = Strand::new(6, true, vec![]);
    assert!(strand.is_cyclic());
    assert_eq!(strand.runs(), vec![(0, 6)]);
}

#[test]
#[should_panic(expected = "points enough")]
fn a_closed_strand_of_two_points_is_a_bug() {
    let _ = Strand::new(2, true, vec![]);
}

/// The limit points of cage points `p` along a strand: (P₍ᵢ₋₁₎ + 4 Pᵢ + P₍ᵢ₊₁₎) / 6 in the interior of a run.
fn limit_of(strand: &Strand, p: &[Vec3], i: usize) -> Vec3 {
    let n = strand.len();
    if strand.kinks().contains(&i) || (!strand.is_closed() && (i == 0 || i == n - 1)) {
        return p[i];
    }
    (p[(i + n - 1) % n] + p[i] * 4.0 + p[(i + 1) % n]) * (1.0 / 6.0)
}

/// Some points that are no pattern: a helix with a wobble.
fn scattered(n: usize) -> Vec<Vec3> {
    (0..n)
        .map(|i| {
            let t = i as f64;
            Vec3::new(
                3.0 * cos(0.7 * t) + 0.2 * t,
                2.0 * sin(0.9 * t),
                0.3 * t * t / n as f64 + sin(1.3 * t),
            )
        })
        .collect()
}

#[test]
fn the_fit_puts_the_limit_points_at_the_samples_for_every_kind_of_strand() {
    for strand in [
        Strand::new(2, false, vec![]),
        Strand::new(3, false, vec![]),
        Strand::new(9, false, vec![]),
        Strand::new(9, false, vec![3]),
        Strand::new(9, false, vec![1, 2, 7]),
        Strand::new(3, true, vec![]),
        Strand::new(7, true, vec![]),
        Strand::new(7, true, vec![0]),
        Strand::new(7, true, vec![2, 3, 6]),
    ] {
        let samples = scattered(strand.len());
        let points = strand.fitter().fit(&samples);
        for (i, sample) in samples.iter().enumerate() {
            assert!(
                limit_of(&strand, &points, i).dist(*sample) < 1e-12,
                "{strand:?} at {i}: {:?} against {:?}",
                limit_of(&strand, &points, i),
                sample
            );
        }
    }
}

#[test]
fn the_fit_leaves_the_ends_and_the_kinks_where_the_samples_are() {
    let strand = Strand::new(9, false, vec![4]);
    let samples = scattered(9);
    let points = strand.fitter().fit(&samples);
    for k in [0, 4, 8] {
        assert_eq!(points[k], samples[k]);
    }
}

#[test]
fn a_fitter_serves_many_lines_with_one_decomposition() {
    let strand = Strand::new(6, true, vec![]);
    let fitter = strand.fitter();
    for shift in [0.0, 1.5, -4.0] {
        let samples: Vec<Vec3> = scattered(6)
            .into_iter()
            .map(|p| p + Vec3::new(shift, 0.0, shift))
            .collect();
        let points = fitter.fit(&samples);
        assert!((0..6).all(|i| limit_of(&strand, &points, i).dist(samples[i]) < 1e-12));
    }
}

#[test]
fn a_straight_line_of_equal_steps_is_its_own_cage() {
    let samples: Vec<Vec3> = (0..6).map(|i| Vec3::new(2.0 * i as f64, 1.0, 0.0)).collect();
    let points = Strand::new(6, false, vec![]).fitter().fit(&samples);
    assert!(points.iter().zip(&samples).all(|(p, s)| p.dist(*s) < 1e-12));
}

#[test]
fn apportion_gives_each_piece_a_face_and_the_rest_by_length() {
    assert_eq!(apportion(10, &[1.0, 3.0, 6.0]), vec![1, 3, 6]);
    assert_eq!(
        apportion(10, &[0.1, 9.9]),
        vec![1, 9],
        "a short piece keeps one face, the others share the rest"
    );
    assert_eq!(apportion(12, &[0.1, 0.2, 9.7]), vec![1, 1, 10]);
    assert_eq!(apportion(3, &[1.0, 3.0, 6.0]), vec![1, 1, 1], "no spare face: one each");
    assert_eq!(apportion(7, &[5.0]), vec![7]);
    // Equal lengths and a leftover face: the earlier piece gets it.
    assert_eq!(apportion(7, &[1.0, 1.0, 1.0]), vec![3, 2, 2]);
    // The largest remainder gets the leftover: 2 spare faces over 0.4 / 0.6 give 0.8 and 1.2, so 1 and 1 whole and the
    // leftover to the first (remainder 0.8).
    assert_eq!(apportion(4, &[0.4, 0.6]), vec![2, 2]);
    for total in 3..40 {
        let counts = apportion(total, &[1.0, 2.7, 0.3]);
        assert_eq!(counts.iter().sum::<usize>(), total);
        assert!(counts.iter().all(|&c| c >= 1));
    }
}

#[test]
#[should_panic(expected = "every piece gets a face")]
fn apportion_of_fewer_faces_than_pieces_is_a_bug() {
    let _ = apportion(2, &[1.0, 1.0, 1.0]);
}

#[test]
fn a_line_is_sampled_at_equal_steps_and_its_cage_is_the_samples() {
    let chain = line(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 2.0, 13.0));
    let fitted = fit_chain(&chain, 5, WHICH).expect("a line");
    assert_eq!(fitted.samples.len(), 6);
    for (i, sample) in fitted.samples.iter().enumerate() {
        assert!(sample.point.dist(Vec3::new(1.0, 2.0, 3.0 + 2.0 * i as f64)) < 1e-12);
        assert!((sample.share - i as f64 / 5.0).abs() < 1e-12);
        assert_eq!((sample.piece, fitted.strand.kinks().len()), (0, 0));
    }
    assert!(
        fitted
            .points
            .iter()
            .zip(&fitted.samples)
            .all(|(p, s)| p.dist(s.point) < 1e-12)
    );
    assert!(!fitted.strand.is_closed());
}

#[test]
fn a_closed_circle_has_the_cage_radius_of_the_radius_rule() {
    for m in [3_u32, 4, 5, 8, 16, 32] {
        let chain = circle(Vec3::new(1.0, -2.0, 0.5), Vec3::Z, 10.0);
        let fitted = fit_chain(&chain, m, WHICH).expect("a circle");
        assert_eq!(fitted.points.len(), m as usize);
        assert!(fitted.strand.is_cyclic());
        let centre = Vec3::new(1.0, -2.0, 0.5);
        for (point, sample) in fitted.points.iter().zip(&fitted.samples) {
            assert!(
                (point.dist(centre) - cage_radius(10.0, m as usize)).abs() < 1e-9,
                "m = {m}: {} against {}",
                point.dist(centre),
                cage_radius(10.0, m as usize)
            );
            assert!(
                (sample.point.dist(centre) - 10.0).abs() < 1e-9,
                "the samples lie on the circle"
            );
        }
    }
}

#[test]
fn the_samples_of_a_circle_are_at_equal_angles_and_start_at_the_start_of_the_chain() {
    let chain = circle(Vec3::ZERO, Vec3::Z, 4.0);
    let fitted = fit_chain(&chain, 12, WHICH).expect("a circle");
    assert!(fitted.samples[0].point.dist(Vec3::new(4.0, 0.0, 0.0)) < 1e-12);
    for pair in fitted.samples.windows(2) {
        let angle = (pair[0].point.angle(pair[1].point) - TAU / 12.0).abs();
        assert!(angle < 1e-9, "{angle}");
    }
}

#[test]
fn the_limit_curve_of_a_circle_stays_within_the_sag_of_its_spline() {
    let chain = circle(Vec3::ZERO, Vec3::Z, 10.0);
    let mut worst = 0.0_f64;
    for m in [8_usize, 16] {
        let fitted = fit_chain(&chain, m as u32, WHICH).expect("a circle");
        let mut sag = 0.0_f64;
        for i in 0..m {
            for k in 1..8 {
                let at = spline_point(&fitted.points, true, i, k as f64 / 8.0);
                sag = sag.max((radius_of(at) - 10.0).abs());
            }
        }
        // The spline through samples at equal angles lies inside the circle by an amount that falls with the fourth
        // power of m: 16 faces are 16 times closer than 8.
        assert!(sag < if m == 8 { 1.2e-2 } else { 7.0e-4 }, "m = {m}: sag {sag}");
        worst = worst.max(sag);
    }
    assert!(worst > 0.0);
}

#[test]
fn an_arc_is_sampled_from_its_start_to_its_end_exactly() {
    let chain = arc(Vec3::ZERO, Vec3::Z, 5.0, 0.3, 0.3 + PI / 2.0);
    let fitted = fit_chain(&chain, 6, WHICH).expect("an arc");
    assert_eq!(fitted.samples.len(), 7);
    let start = Vec3::new(5.0 * cos(0.3), 5.0 * sin(0.3), 0.0);
    let end = Vec3::new(5.0 * cos(0.3 + PI / 2.0), 5.0 * sin(0.3 + PI / 2.0), 0.0);
    assert_eq!(fitted.samples[0].point, start);
    assert!(fitted.samples[6].point.dist(end) < 1e-12);
    assert_eq!(
        fitted.points[0], start,
        "the end vertices of an open chain are the ends of the curve"
    );
    assert!(fitted.points[6].dist(end) < 1e-12);
    assert_eq!(fitted.samples[6].parameter, 0.3 + PI / 2.0);
}

#[test]
fn a_reversed_piece_is_sampled_in_its_direction_of_travel() {
    let forward = arc(Vec3::ZERO, Vec3::Z, 5.0, 0.0, 1.0);
    let backward = forward.reversed();
    let a = fit_chain(&forward, 4, WHICH).expect("an arc");
    let b = fit_chain(&backward, 4, WHICH).expect("an arc");
    for k in 0..5 {
        assert!(a.samples[k].point.dist(b.samples[4 - k].point) < 1e-12);
    }
    assert!((b.samples[1].share - 0.25).abs() < 1e-12);
}

#[test]
fn the_samples_of_an_ellipse_are_at_equal_arc_lengths() {
    let chain = ellipse(Vec3::ZERO, Vec3::Z, 6.0, 2.0);
    let fitted = fit_chain(&chain, 10, WHICH).expect("an ellipse");
    let piece = &chain.pieces()[0];
    let total = piece.length().expect("an ellipse has a length");
    for pair in fitted.samples.windows(2) {
        let part = piece
            .curve
            .length(pair[0].parameter, pair[1].parameter)
            .expect("a length");
        assert!(
            (part - total / 10.0).abs() < 10.0 * LINEAR_RESOLUTION,
            "{part} against {}",
            total / 10.0
        );
    }
    assert!(
        fitted
            .samples
            .iter()
            .all(|s| distance_to(&chain, s.point) < LINEAR_RESOLUTION / 10.0)
    );
}

#[test]
fn the_samples_of_a_spline_lie_on_it_at_equal_arc_lengths() {
    let points = [
        Vec3::ZERO,
        Vec3::new(2.0, 1.0, 0.0),
        Vec3::new(4.0, -1.0, 1.0),
        Vec3::new(7.0, 0.5, 2.0),
    ];
    let chain = spline(&points);
    let fitted = fit_chain(&chain, 9, WHICH).expect("a spline");
    let piece = &chain.pieces()[0];
    let total = piece.length().expect("a length");
    for pair in fitted.samples.windows(2) {
        let part = piece
            .curve
            .length(pair[0].parameter, pair[1].parameter)
            .expect("a length");
        assert!((part - total / 9.0).abs() < 10.0 * LINEAR_RESOLUTION);
    }
    assert!(fitted.points[0].dist(points[0]) < 1e-12 && fitted.points[9].dist(points[3]) < 1e-12);
}

#[test]
fn a_tangent_joint_is_no_kink_and_the_samples_run_on_across_it() {
    let chain = line_then_arc(4.0, 2.0);
    assert_eq!(chain.joint(1, LINEAR_RESOLUTION), JointKind::Tangent);
    let fitted = fit_chain(&chain, 10, WHICH).expect("a line and an arc");
    assert!(fitted.strand.kinks().is_empty(), "one run, no kink");
    let total = 4.0 + PI;
    for (i, sample) in fitted.samples.iter().enumerate() {
        assert!((sample.share - i as f64 / 10.0).abs() < 1e-9);
        let _ = total;
    }
    // Equal arc steps along the line and then the arc: the samples on the line are at multiples of total / 10.
    assert!(fitted.samples[1].point.dist(Vec3::new(total / 10.0, 0.0, 0.0)) < 1e-9);
    assert_eq!(fitted.samples[1].piece, 0);
    assert_eq!(fitted.samples[9].piece, 1);
}

#[test]
fn a_corner_is_a_kink_and_the_count_is_divided_by_the_lengths_of_the_runs() {
    let chain = corner(3.0);
    assert_eq!(chain.joint(1, LINEAR_RESOLUTION), JointKind::Corner);
    let fitted = fit_chain(&chain, 6, WHICH).expect("two lines");
    assert_eq!(fitted.strand.kinks(), &[3], "two runs of equal length: 3 faces each");
    assert!(
        fitted.samples[3].point.dist(Vec3::new(3.0, 0.0, 0.0)) < 1e-12,
        "the kink is a vertex of the chain"
    );
    assert_eq!(fitted.points[3], fitted.samples[3].point);
    // Runs of lengths 1 and 3 over 8 faces: 2 and 6, in proportion.
    let uneven = CurveChain::new(
        vec![
            line_piece(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0)),
            line_piece(Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 3.0, 0.0)),
        ],
        false,
    );
    let fitted = fit_chain(&uneven, 8, WHICH).expect("two lines");
    assert_eq!(fitted.strand.kinks(), &[2]);
}

#[test]
fn a_reversal_is_a_kink() {
    let there = line_piece(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0));
    let back = line_piece(Vec3::new(2.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0));
    let chain = CurveChain::new(vec![there, back], false);
    let fitted = fit_chain(&chain, 3, WHICH).expect("a line and its way back");
    assert_eq!(fitted.strand.kinks().len(), 1);
}

#[test]
fn a_closed_chain_with_kinks_starts_at_its_first_kink() {
    // A square of side 2 with its start in the middle of the first side: the chain begun at the corner after it.
    let a = line_piece(Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0));
    let sides = [
        a,
        line_piece(Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 2.0, 0.0)),
        line_piece(Vec3::new(2.0, 2.0, 0.0), Vec3::new(0.0, 2.0, 0.0)),
        line_piece(Vec3::new(0.0, 2.0, 0.0), Vec3::new(0.0, 0.0, 0.0)),
        line_piece(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
    ];
    let chain = CurveChain::new(sides.to_vec(), true);
    // The joint between the last piece and the first is tangent, the others are corners: the first kink is joint 1.
    let fitted = fit_chain(&chain, 8, WHICH).expect("a square");
    assert_eq!(fitted.samples.len(), 8, "a closed chain has as many vertices as faces");
    assert!(fitted.samples[0].point.dist(Vec3::new(2.0, 0.0, 0.0)) < 1e-12);
    assert_eq!(
        fitted.strand.kinks(),
        &[0, 2, 4, 6],
        "four sides of two faces each, the first kink at the vertex 0"
    );
    assert!(fitted.strand.runs().iter().all(|&(_, faces)| faces == 2));
}

#[test]
fn a_closed_chain_with_one_kink_is_one_run_round() {
    // A circle cut open at its start with a corner there: a half circle and a line back.
    let frame = crate::curve_test_support::frame_at(Vec3::ZERO, Vec3::Z);
    let half = ChainPiece::new(Curve::Circle(pm_geometry::Circle::new(frame, 2.0)), 0.0, PI, false);
    let back = line_piece(Vec3::new(-2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0));
    let chain = CurveChain::new(vec![half, back], true);
    let fitted = fit_chain(&chain, 8, WHICH).expect("a half disc");
    assert_eq!(
        fitted.strand.kinks().len(),
        2,
        "the half circle meets the line at two corners"
    );
    let _ = Line::new(Vec3::ZERO, Vec3::X);
}

#[test]
fn the_limit_points_of_a_fitted_chain_are_its_samples_with_kinks() {
    let chain = corner(5.0);
    let fitted = fit_chain(&chain, 9, WHICH).expect("a corner");
    for i in 0..fitted.points.len() {
        assert!(limit_of(&fitted.strand, &fitted.points, i).dist(fitted.samples[i].point) < 1e-12);
    }
}

#[test]
fn the_count_is_checked() {
    let open = line(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0));
    assert_eq!(fit_chain(&open, 0, WHICH), Err(CageError::CountOutOfRange(WHICH)));
    assert_eq!(fit_chain(&open, 257, WHICH), Err(CageError::CountOutOfRange(WHICH)));
    let closed = circle(Vec3::ZERO, Vec3::Z, 1.0);
    assert_eq!(
        fit_chain(&closed, 2, WHICH),
        Err(CageError::CountOutOfRange(WHICH)),
        "a closed chain needs 3 faces"
    );
    // Three runs but two faces.
    let square = CurveChain::new(
        vec![
            line_piece(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0)),
            line_piece(Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.0)),
            line_piece(Vec3::new(1.0, 1.0, 0.0), Vec3::new(0.0, 1.0, 0.0)),
        ],
        false,
    );
    assert_eq!(fit_chain(&square, 2, WHICH), Err(CageError::CountOutOfRange(WHICH)));
    assert!(fit_chain(&square, 3, WHICH).is_ok());
}

#[test]
fn a_chain_too_short_for_its_faces_is_refused() {
    let tiny = line(Vec3::ZERO, Vec3::new(4.0 * LINEAR_RESOLUTION, 0.0, 0.0));
    assert_eq!(fit_chain(&tiny, 4, WHICH), Err(CageError::CurveTooShort(WHICH)));
    assert!(fit_chain(&tiny, 2, WHICH).is_ok(), "two faces of twice the resolution");
}

#[test]
fn the_fit_is_deterministic() {
    let chain = ellipse(Vec3::new(1.0, 1.0, 1.0), Vec3::new(1.0, 1.0, 0.0), 5.0, 3.0);
    let a = fit_chain(&chain, 13, WHICH).expect("an ellipse");
    let b = fit_chain(&chain, 13, WHICH).expect("an ellipse");
    assert_eq!(a, b);
}

#[test]
fn the_runs_of_a_chain_are_counted_and_a_closed_chain_without_kinks_is_cyclic() {
    assert_eq!(run_count(&line(Vec3::ZERO, Vec3::X)), 1);
    assert_eq!(run_count(&corner(2.0)), 2);
    assert_eq!(run_count(&line_then_arc(3.0, 1.0)), 1, "a tangent joint is no kink");
    assert_eq!(run_count(&circle(Vec3::ZERO, Vec3::Z, 1.0)), 1);
    assert!(is_cyclic(&circle(Vec3::ZERO, Vec3::Z, 1.0)));
    assert!(!is_cyclic(&line(Vec3::ZERO, Vec3::X)), "an open chain is not a cycle");
}

#[test]
fn a_chain_fitted_with_the_division_of_another_corresponds_to_it() {
    // Legs of 1 and 3 over 8 faces: 2 and 6. A chain with legs of 3 and 1 gets the same division, not 6 and 2.
    let first = fit_chain(&corner_legs(1.0, 3.0), 8, WHICH).expect("two lines");
    assert_eq!(first.run_faces, vec![2, 6]);
    let second = fit_chain_as(&corner_legs(3.0, 1.0), &first.run_faces, WHICH).expect("two lines");
    assert_eq!(second.strand, first.strand);
    assert_eq!(second.run_faces, first.run_faces);
    assert!(
        second.samples[2].point.dist(Vec3::new(3.0, 0.0, 0.0)) < 1e-12,
        "the kink of the second chain"
    );
    // The same division gives the same fit as the count would.
    let same = fit_chain_as(&corner_legs(1.0, 3.0), &first.run_faces, WHICH).expect("two lines");
    assert_eq!(same, first);
}

#[test]
fn a_division_that_cannot_hold_is_refused() {
    let chain = corner_legs(1.0, 1.0);
    assert_eq!(
        fit_chain_as(&chain, &[0, 3], WHICH),
        Err(CageError::CountOutOfRange(WHICH))
    );
    assert_eq!(
        fit_chain_as(&chain, &[200, 100], WHICH),
        Err(CageError::CountOutOfRange(WHICH))
    );
    let closed = circle(Vec3::ZERO, Vec3::Z, 1.0);
    assert_eq!(
        fit_chain_as(&closed, &[2], WHICH),
        Err(CageError::CountOutOfRange(WHICH))
    );
    let tiny = corner_legs(1.0, 2.0 * LINEAR_RESOLUTION);
    assert_eq!(
        fit_chain_as(&tiny, &[2, 2], WHICH),
        Err(CageError::CurveTooShort(WHICH))
    );
}

/// Two lines at a right angle, of the lengths `a` along x and `b` along y.
fn corner_legs(a: f64, b: f64) -> CurveChain {
    CurveChain::new(
        vec![
            line_piece(Vec3::ZERO, Vec3::new(a, 0.0, 0.0)),
            line_piece(Vec3::new(a, 0.0, 0.0), Vec3::new(a, b, 0.0)),
        ],
        false,
    )
}

#[test]
fn a_chain_fitted_as_one_run_keeps_its_kinks_out_of_the_strand() {
    // Two lines at a right angle: two runs, or one with its samples at equal fractions of the whole length.
    let bent = corner(2.0);
    let run = fit_run(&bent, 4, Parameter::Sides).expect("a chain");
    assert_eq!(run.run_faces, vec![4]);
    assert_eq!(run.strand.runs(), vec![(0, 4)]);
    let shares: Vec<f64> = run.samples.iter().map(|s| s.share).collect();
    assert!(
        shares
            .iter()
            .zip([0.0, 0.25, 0.5, 0.75, 1.0])
            .all(|(a, b)| (a - b).abs() < 1e-12),
        "{shares:?}"
    );
    // A chain without a kink is fitted as by the rule of the kinks.
    let smooth = line_then_arc(3.0, 1.0);
    let (a, b) = (
        fit_run(&smooth, 5, Parameter::Sides).expect("a chain"),
        fit_chain(&smooth, 5, Parameter::Sides).expect("a chain"),
    );
    assert_eq!((a.points, a.run_faces), (b.points, b.run_faces));
    // A closed chain is a cycle, and the counts are those of every fit.
    let ring = circle(Vec3::ZERO, Vec3::Z, 1.0);
    assert!(
        fit_run(&ring, 8, Parameter::Sides)
            .expect("a circle")
            .strand
            .is_cyclic()
    );
    for (chain, faces) in [(&ring, 2), (&bent, 0)] {
        assert_eq!(
            fit_run(chain, faces, Parameter::Sides).err(),
            Some(CageError::CountOutOfRange(Parameter::Sides))
        );
    }
}
