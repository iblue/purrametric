use std::f64::consts::TAU;

use pm_numerics::{cos, part_bound, sin};

use super::*;
use crate::eval::CurveEval;
use crate::nurbs::Nurbs;
use crate::test_support::{same_value, same_vector};

/// Points along x that alternate in y: no three in a line.
fn zigzag(count: usize) -> Vec<Vec3> {
    (0..count)
        .map(|i| Vec3::new(i as f64, (i % 2) as f64, 0.1 * (i * i) as f64))
        .collect()
}

/// `count` points of an ellipse around the origin, lifted by a wave.
fn ring(count: usize) -> Vec<Vec3> {
    (0..count)
        .map(|i| {
            let a = TAU * i as f64 / count as f64;
            Vec3::new(10.0 * cos(a), 6.0 * sin(a), sin(3.0 * a))
        })
        .collect()
}

/// The homogeneous line of `points` without weights.
fn line_of(points: &[Vec3]) -> HomogeneousNet {
    vec![points.iter().map(|&p| (p, 1.0)).collect()]
}

/// Checks that the pieces of `data` evaluate as the data over their ranges, at 9 places each.
fn check_pieces_are_the_data(data: &SplineData) -> CurveChain {
    let chain = data.chain().expect("regular pieces");
    for piece in chain.pieces() {
        for k in 0..=8 {
            let t = part_bound(piece.t0, piece.t1, 8, k);
            let (got, want) = (piece.curve.eval(t), data.eval(t));
            assert!(got.coincides(want, 1e-12), "{t}: {got:?} against {want:?}");
        }
    }
    chain
}

#[test]
fn a_spline_is_cut_at_its_kinks_and_not_at_simple_knots() {
    let points = zigzag(6);
    let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
    let cut = SplineCut::new(3, false, &knots, line_of(&points)).expect("a kink at 1");
    assert!(!cut.is_ring());
    assert_eq!(cut.starts(), [0.0, 1.0]);
    let pieces = cut.pieces();
    assert_eq!(
        pieces.iter().map(|p| p.range).collect::<Vec<_>>(),
        [(0.0, 1.0), (1.0, 2.0)]
    );
    // The joint is the middle of the two points around the double knot: the end of the first piece and the start of
    // the second.
    let joint = (points[2] + points[3]) * 0.5;
    assert!(pieces[0].lines[0][3].0.coincides(joint, 1e-12));
    assert!(pieces[1].lines[0][0].0.coincides(joint, 1e-12));
    let simple = [0.0, 0.0, 0.0, 0.0, 1.0, 1.5, 2.0, 2.0, 2.0, 2.0];
    assert!(SplineCut::new(3, false, &simple, line_of(&points)).is_none());
    // Without a kink, one piece over the range.
    let whole = SplineCut::whole(3, &simple, line_of(&points)).expect("the knots fit");
    assert_eq!(whole.ranges().collect::<Vec<_>>(), [(0.0, 2.0)]);
    // Knots that do not fit the points.
    assert!(SplineCut::whole(3, &simple[1..], line_of(&points)).is_none());
}

#[test]
fn a_closed_spline_whose_ends_meet_is_a_ring_cut_at_its_seam() {
    // A cubic with a double knot whose first and last point are one: called closed, it is a ring.
    let mut points = zigzag(6);
    points[5] = points[0];
    let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0];
    assert!(
        SplineCut::new(3, true, &knots, line_of(&points))
            .expect("a kink")
            .is_ring()
    );
    assert!(
        !SplineCut::new(3, false, &knots, line_of(&points))
            .expect("a kink")
            .is_ring()
    );
}

#[test]
fn the_greville_abscissae_of_periodic_knots_lie_in_the_period() {
    // A uniform periodic cubic of 5 points over [0, 5]: point i acts most at i + 2, reduced into the period.
    let g = greville_abscissae(3, &[0.0, 1.0, 2.0, 3.0, 4.0, 5.0], true);
    let expected = [2.0, 3.0, 4.0, 0.0, 1.0];
    assert!(g.iter().zip(expected).all(|(&a, b)| same_value(a, b)), "{g:?}");
    // Of a quadratic: the middle of the two knots after the first.
    let g = greville_abscissae(2, &[0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0], false);
    assert!(
        g.iter().zip([0.0, 0.25, 0.75, 1.0]).all(|(&a, b)| same_value(a, b)),
        "{g:?}"
    );
}

#[test]
fn data_the_kernel_holds_as_one_nurbs_evaluate_as_that_nurbs() {
    // The general case (the basis of the data) against the special one (a knot vector of the kernel), open and
    // periodic, rational.
    let open = SplineData::new(
        3,
        vec![0.0, 0.0, 0.0, 0.0, 0.3, 0.7, 1.0, 1.0, 1.0, 1.0],
        false,
        zigzag(6),
        vec![1.0, 2.0, 0.5, 1.0, 3.0, 1.0],
    );
    let periodic = SplineData::new(3, vec![0.0, 1.0, 2.5, 3.0, 4.0, 5.0, 6.0], true, ring(6), Vec::new());
    for data in [open, periodic] {
        let knots = KnotVector::new(data.degree(), data.knots().to_vec(), data.is_periodic()).expect("C2 knots");
        let nurbs = Nurbs::new(Arc::new(knots), data.points().to_vec(), data.weights().to_vec()).expect("regular");
        let (lo, hi) = data.range();
        for k in 0..=40 {
            let t = part_bound(lo, hi, 40, k);
            assert!(same_vector(data.eval(t), nurbs.eval(t)), "{t}");
        }
        let chain = check_pieces_are_the_data(&data);
        assert_eq!((chain.pieces().len(), chain.is_closed()), (1, data.is_periodic()));
    }
}

#[test]
fn a_quadratic_with_inner_knots_is_a_piece_per_span() {
    let data = SplineData::new(
        2,
        vec![0.0, 0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0],
        false,
        zigzag(6),
        Vec::new(),
    );
    let chain = check_pieces_are_the_data(&data);
    let ranges: Vec<(f64, f64)> = chain.pieces().iter().map(|p| (p.t0, p.t1)).collect();
    assert_eq!(ranges, [(0.0, 0.25), (0.25, 0.5), (0.5, 0.75), (0.75, 1.0)]);
}

#[test]
fn a_corner_of_open_data_is_a_control_point_where_two_pieces_meet() {
    // A cubic with a knot of multiplicity 3 at 0.5: the curve passes through the point of index 3 there.
    let points = zigzag(7);
    let data = SplineData::new(
        3,
        vec![0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5, 1.0, 1.0, 1.0, 1.0],
        false,
        points.clone(),
        Vec::new(),
    );
    assert!(data.eval(0.5).coincides(points[3], 1e-12));
    let chain = check_pieces_are_the_data(&data);
    assert_eq!(chain.pieces().len(), 2);
    assert!(chain.pieces()[0].end().coincides(points[3], 1e-12));
    assert!(chain.pieces()[1].start().coincides(points[3], 1e-12));
}

#[test]
fn periodic_data_with_corners_are_a_closed_chain_cut_at_the_corners_and_the_seam() {
    // A periodic cubic of 8 points with a corner at 2 (multiplicity 3) and a smooth seam at 0: cut at the corner and
    // at the seam, the last piece ends where the first begins.
    let knots = vec![0.0, 1.0, 2.0, 2.0, 2.0, 3.0, 4.0, 5.0, 6.0];
    let data = SplineData::new(3, knots, true, ring(8), Vec::new());
    let chain = check_pieces_are_the_data(&data);
    assert!(chain.is_closed());
    let ranges: Vec<(f64, f64)> = chain.pieces().iter().map(|p| (p.t0, p.t1)).collect();
    assert_eq!(ranges, [(0.0, 2.0), (2.0, 6.0)]);
    let pieces = chain.pieces();
    assert!(pieces[1].end().coincides(pieces[0].start(), 1e-12));
    // A corner at the seam itself (multiplicity 3 at 0, two copies at the start and one at the end): one piece around.
    let seam = SplineData::new(
        3,
        vec![0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 6.0],
        true,
        ring(8),
        Vec::new(),
    );
    let chain = check_pieces_are_the_data(&seam);
    assert!(chain.is_closed());
    assert_eq!(chain.pieces().len(), 1);
    assert!(chain.pieces()[0].start().coincides(chain.pieces()[0].end(), 1e-12));
}

#[test]
fn other_points_keep_the_knots_and_are_checked_like_every_nurbs() {
    let data = SplineData::new(2, vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0], false, zigzag(4), Vec::new());
    let moved = data
        .with_points(ring(4), vec![1.0, 2.0, 2.0, 1.0])
        .expect("positive weights");
    assert_eq!((moved.knots(), moved.weights().len()), (data.knots(), 4));
    check_pieces_are_the_data(&moved);
    assert_eq!(
        data.with_points(ring(4), vec![1.0, 2.0]),
        Err(NurbsError::WeightCount(4, 2))
    );
}

#[test]
fn a_piece_that_stands_still_is_refused_as_singular() {
    // Three equal points of a quadratic: the curve stands still on the span between them.
    let mut points = zigzag(4);
    points[1] = points[0];
    points[2] = points[0];
    let data = SplineData::new(2, vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0], false, points, Vec::new());
    assert!(matches!(data.chain(), Err(NurbsError::Singular(_))));
}

/// A cubic of nine points in space on even knots, open or periodic.
fn wavy(periodic: bool) -> SplineData {
    let n = 9;
    let points = (0..n).map(|i| {
        let (y, x) = pm_numerics::sin_cos(f64::from(i) * 0.7);
        Vec3::new(f64::from(i) + x, 2.0 * y, 0.3 * x * y)
    });
    let spans = if periodic { n } else { n - 3 };
    let inner = (0..=spans).map(|i| f64::from(i) / f64::from(spans));
    let knots: Vec<f64> = match periodic {
        true => inner.collect(),
        false => [0.0; 3].into_iter().chain(inner).chain([1.0; 3]).collect(),
    };
    SplineData::new(3, knots, periodic, points.collect(), Vec::new())
}

#[test]
fn data_pass_through_places_by_the_least_move_of_their_control_points() {
    for periodic in [false, true] {
        let data = wavy(periodic);
        let places = [
            (0.31, Vec3::new(0.1, -0.2, 0.05)),
            (0.36, Vec3::new(0.0, 0.1, 0.0)),
            (0.8, Vec3::ZERO),
        ]
        .map(|(t, by)| (t, data.eval(t) + by));
        let through = data.through(&places, 2).expect("points enough");
        for (t, place) in places {
            assert!(through.eval(t).dist(place) < 1e-14, "periodic {periodic}, at {t}");
        }
        let moves = |other: &SplineData| -> Vec<Vec3> {
            data.points().iter().zip(other.points()).map(|(&a, &b)| b - a).collect()
        };
        let least = moves(&through);
        let held = least.iter().filter(|m| **m == Vec3::ZERO).count();
        assert!(periodic || (held >= 4 && [0, 1, 7, 8].iter().all(|&i| least[i] == Vec3::ZERO)));
        // The curve moves by no more than the farthest control point.
        let farthest = least.iter().map(|m| m.length()).fold(0.0, f64::max);
        for k in 0..=200 {
            let t = f64::from(k) / 200.0;
            assert!(data.eval(t).dist(through.eval(t)) <= farthest + 1e-14);
        }
        // Any other way there is longer: the least one is perpendicular to every move that leaves the places alone.
        let other = data.points().iter().enumerate();
        let other = other.map(|(i, &p)| {
            if periodic || (2..7).contains(&i) {
                p + Vec3::new(0.01, 0.02, 0.0)
            } else {
                p
            }
        });
        let other = data.with_points(other.collect(), Vec::new()).expect("weights");
        let other = moves(&other.through(&places, 2).expect("points enough"));
        let along: f64 = least.iter().zip(&other).map(|(&m, &o)| m.dot(o - m)).sum();
        assert!(along.abs() < 1e-14, "periodic {periodic}: {along}");
    }
}

#[test]
fn data_pass_through_no_places_as_they_are_and_not_through_too_many() {
    let data = wavy(false);
    assert_eq!(data.through(&[], 2), Ok(data.clone()));
    let at = |t: f64| (t, data.eval(t));
    // Two places at one parameter, one at a held end, and six where five points may move.
    let refused: [Vec<(f64, Vec3)>; 3] = [
        vec![at(0.5), at(0.5)],
        vec![at(0.0)],
        (1..=6).map(|k| at(f64::from(k) / 7.0)).collect(),
    ];
    for places in refused {
        assert!(data.through(&places, 2).is_err(), "{places:?}");
    }
}
