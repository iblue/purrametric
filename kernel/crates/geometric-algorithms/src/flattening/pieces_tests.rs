//! Tests of the pieces of a curve of the flat on the patches.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_geometry::{Circle2, Curve, Frame2, Line2, PCurve, PCurveEval, SurfaceEval};
use pm_numerics::{FIT_ACCURACY, LINEAR_RESOLUTION, Vec2, atan2, sin};

use super::tests::{cone_band, cylinder_band, extrusion_and_plane, oblique_cone, rectangle, strip};
use super::*;

/// The line from `from` along the unit direction `direction`.
fn line(from: Vec2, direction: Vec2) -> PCurve {
    PCurve::Line2(Line2::new(from, direction))
}

/// Checks the invariant of every piece: the point of `curve` at s, moved back by its turn, is Φ of its curve in the
/// parameter plane, within `tol`; the pieces follow each other along the curve.
fn check(flat: &Flattening, curve: &PCurve, pieces: &[FlatPiece], tol: f64) {
    for piece in pieces {
        let (s0, s1) = piece.range;
        assert!(s0 < s1, "{piece:?}");
        for i in 0..=16 {
            let s = s0 + (s1 - s0) * f64::from(i) / 16.0;
            let on = flat.point(piece.patch, piece.pcurve.eval(piece.scale * s + piece.shift));
            let want = flat.turns().power(-piece.turn).apply(curve.eval(s));
            assert!(
                on.coincides(want, tol),
                "at {s} on {}: {on:?} against {want:?}",
                piece.patch
            );
        }
    }
    for w in pieces.windows(2) {
        assert!(w[0].range.1 <= w[1].range.0, "in the order of the curve");
    }
}

/// Checks that every end of a piece on an edge lies on that edge in space within the linear resolution: the point of
/// the piece's curve on its surface against the point of the lane at its parameter.
fn ends_on_edges(flat: &Flattening, pieces: &[FlatPiece]) {
    for piece in pieces {
        let surface = &flat.patches()[piece.patch].surface;
        for (end, s) in piece.ends.iter().zip([piece.range.0, piece.range.1]) {
            let Some(crossing) = end else { continue };
            assert_eq!(crossing.lane.0, piece.patch, "the lane of the piece's own patch");
            let (f, l, i) = crossing.lane;
            let lane = &flat.patches()[f].loops[l][i];
            let at = |uv: Vec2| surface.eval(uv.x, uv.y);
            let on_edge = at(lane.pcurve.eval(crossing.t));
            let at_end = at(piece.pcurve.eval(piece.scale * s + piece.shift));
            assert!(
                on_edge.coincides(at_end, LINEAR_RESOLUTION),
                "{} from the edge",
                on_edge.dist(at_end)
            );
        }
    }
}

#[test]
fn a_curve_is_cut_where_it_leaves_its_patch_and_lies_on_none_beyond() {
    let flat = Flattening::new(
        vec![rectangle(0.0, 0.0, 2.0, 1.0, [None; 4])],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(1.0, 0.5),
        },
    )
    .expect("a flattening");
    let curve = line(Vec2::new(-3.0, 0.0), Vec2::X);
    let pieces = flat.pieces(&curve, (0.0, 6.0)).expect("pieces");
    assert_eq!(pieces.len(), 1);
    let piece = &pieces[0];
    assert!(
        (piece.range.0 - 2.0).abs() < 1e-12 && (piece.range.1 - 4.0).abs() < 1e-12,
        "{piece:?}"
    );
    assert!(piece.exact && matches!(piece.pcurve, PCurve::Line2(_)));
    assert_eq!((piece.turn, piece.lies_on), (0, None));
    let [start, end] = piece.ends.map(|e| e.expect("on an edge"));
    assert_eq!((start.lane, end.lane), ((0, 0, 3), (0, 0, 1)));
    assert!((start.t - 0.5).abs() < 1e-12 && (end.t - 0.5).abs() < 1e-12);
    check(&flat, &curve, &pieces, 1e-12);
    ends_on_edges(&flat, &pieces);
    // Wholly inside: one piece without crossings; wholly beyond: none.
    let inside = flat.pieces(&curve, (2.5, 3.5)).expect("pieces");
    assert_eq!(inside.len(), 1);
    assert_eq!(inside[0].ends, [None, None]);
    // Ending on an edge, from inside or from beyond: the end is the crossing, also where the edge lies at the end of
    // the range itself.
    for range in [(2.5, 4.0), (2.0, 3.5), (2.0, 4.0)] {
        let ending = flat.pieces(&curve, range).expect("pieces");
        assert_eq!(ending.len(), 1, "{range:?}");
        let at_edge = |s: f64| [2.0, 4.0].iter().any(|&e| (s - e).abs() < 1e-12);
        let ends = ending[0].ends;
        assert_eq!(
            ends.map(|e| e.is_some()),
            [at_edge(range.0), at_edge(range.1)],
            "{range:?}: {ends:?}"
        );
        ends_on_edges(&flat, &ending);
    }
    assert!(
        flat.pieces(&line(Vec2::new(-3.0, 2.0), Vec2::X), (0.0, 6.0))
            .expect("pieces")
            .is_empty()
    );
    // A curve along the boundary lies on its edge: one piece on the patch.
    let along = flat
        .pieces(&line(Vec2::new(-3.0, -0.5), Vec2::X), (0.0, 6.0))
        .expect("pieces");
    assert_eq!(along.len(), 1);
    assert_eq!((along[0].patch, along[0].lies_on), (0, Some((0, 0, 0))));
    check(&flat, &line(Vec2::new(-3.0, -0.5), Vec2::X), &along, 1e-12);
}

#[test]
fn a_curve_across_smooth_edges_is_a_chain_of_pieces_that_meet_on_the_edges() {
    let flat = strip();
    let curve = line(Vec2::new(-2.0, 0.0), Vec2::X);
    let pieces = flat.pieces(&curve, (0.0, 8.0)).expect("pieces");
    assert_eq!(pieces.iter().map(|p| p.patch).collect::<Vec<_>>(), [0, 1, 2]);
    let bounds = [1.0, 3.0, 3.0 + FRAC_PI_2, 5.0 + FRAC_PI_2];
    for (k, piece) in pieces.iter().enumerate() {
        assert!((piece.range.0 - bounds[k]).abs() < 1e-9 && (piece.range.1 - bounds[k + 1]).abs() < 1e-9);
        assert!(piece.exact);
        for end in piece.ends {
            assert!((end.expect("on an edge").t - 0.5).abs() < 1e-9);
        }
    }
    // The ends meet on the joins: the lanes are the two sides of each.
    assert_eq!(pieces[0].ends[1].expect("a join").lane, (0, 0, 1));
    assert_eq!(pieces[1].ends[0].expect("a join").lane, (1, 0, 3));
    assert_eq!(pieces[1].ends[1].expect("a join").lane, (1, 0, 1));
    assert_eq!(pieces[2].ends[0].expect("a join").lane, (2, 0, 3));
    check(&flat, &curve, &pieces, 1e-9);
    ends_on_edges(&flat, &pieces);
    // Across the axis of the fillet the image is an arc of its circle.
    let fillet = &flat.patches()[1].surface;
    let (arc, _, _) = pieces[1].pcurve.analytic_on(fillet).expect("analytic");
    assert!(matches!(arc, Curve::Circle(_)));
    // Along the join of the plane and the fillet: one piece on the join's edge, on the side of the plane, from one
    // boundary to the other.
    let seam = line(Vec2::new(1.0, -1.0), Vec2::Y);
    let along = flat.pieces(&seam, (0.0, 3.0)).expect("pieces");
    assert_eq!(along.len(), 1);
    assert_eq!((along[0].patch, along[0].lies_on), (0, Some((0, 0, 1))));
    // Both ends are corners of the plane, where the join meets the boundary: crossings of either lane there.
    assert!(along[0].ends.iter().all(Option::is_some), "{:?}", along[0].ends);
    check(&flat, &seam, &along, 1e-9);
    ends_on_edges(&flat, &along);
}

#[test]
fn a_curve_on_a_band_continues_across_the_seam_and_lies_on_the_turn_of_its_middle() {
    let flat = cylinder_band(0.3);
    let circumference = TAU * 2.0;
    // Across the band, on the main turn and two turns on: the same piece, from ring to ring.
    for k in [0, 2] {
        let x = 1.0 + circumference * f64::from(k);
        let curve = line(Vec2::new(x, -3.0), Vec2::Y);
        let pieces = flat.pieces(&curve, (0.0, 7.0)).expect("pieces");
        assert_eq!(pieces.len(), 1);
        let piece = &pieces[0];
        assert_eq!(piece.turn, k);
        assert!((piece.range.0 - 2.0).abs() < 1e-9 && (piece.range.1 - 5.0).abs() < 1e-9);
        let [start, end] = piece.ends.map(|e| e.expect("on a ring"));
        assert_eq!((start.lane, end.lane), ((0, 0, 0), (0, 1, 0)));
        assert!(
            (start.t - 0.8).abs() < 1e-9 && (end.t - 0.8).abs() < 1e-9,
            "{start:?} {end:?}"
        );
        check(&flat, &curve, &pieces, 1e-9);
        ends_on_edges(&flat, &pieces);
    }
    // Along the band, more than once around: one piece, crossing no edge.
    let around = line(Vec2::new(-1.0, 0.5), Vec2::X);
    let pieces = flat.pieces(&around, (0.0, 31.0)).expect("pieces");
    assert_eq!(pieces.len(), 1);
    assert_eq!(pieces[0].ends, [None, None]);
    check(&flat, &around, &pieces, 1e-9);
}

#[test]
fn a_curve_about_the_apex_of_a_cone_is_a_parallel_and_is_cut_at_the_cut() {
    let flat = cone_band(0.0);
    let Turns::About { center, angle, .. } = flat.turns() else {
        panic!("turns about a point")
    };
    assert!((angle.abs() - TAU * sin(0.4)).abs() < 1e-9);
    let toward_origin = atan2(-center.y, -center.x);
    let radius = 1.0 / sin(0.4) + 0.5;
    let arc = PCurve::Circle2(Circle2::new(Frame2::new(center, Vec2::X, Vec2::Y), radius));
    // A short arc through the origin's side: the parallel v = 0.5, exact.
    let short = flat
        .pieces(&arc, (toward_origin - 0.2, toward_origin + 0.2))
        .expect("pieces");
    assert_eq!(short.len(), 1);
    assert!(short[0].exact);
    let v = short[0].pcurve.eval(short[0].shift).y;
    assert!((v - 0.5).abs() < 1e-9, "{v}");
    check(&flat, &arc, &short, 1e-9);
    // Almost a whole revolution, across the cut: cut there into two pieces, on either side of the reach.
    let range = (toward_origin - PI - 0.5, toward_origin + PI - 0.5);
    let pieces = flat.pieces(&arc, range).expect("pieces");
    assert_eq!(pieces.len(), 2, "{pieces:?}");
    assert!((pieces[0].range.1 - (toward_origin - PI)).abs() < 1e-9);
    assert_eq!(
        (pieces[0].ends[1], pieces[1].ends[0]),
        (None, None),
        "the cut is no edge"
    );
    assert_ne!(
        pieces[0].turn, pieces[1].turn,
        "the two sides of the cut lie on different turns"
    );
    check(&flat, &arc, &pieces, 1e-9);
}

#[test]
fn a_curve_across_a_computed_join_ends_on_the_edge_on_both_sides() {
    let flat = extrusion_and_plane();
    let curve = line(Vec2::new(0.5, 0.2), -Vec2::X);
    let pieces = flat.pieces(&curve, (0.0, 3.5)).expect("pieces");
    assert_eq!(pieces.iter().map(|p| p.patch).collect::<Vec<_>>(), [1, 0]);
    assert!(
        pieces[0].exact && !pieces[1].exact,
        "the plane exact, the computed development fitted"
    );
    let (a, b) = (
        pieces[0].ends[1].expect("the join"),
        pieces[1].ends[0].expect("the join"),
    );
    assert_eq!((a.lane, b.lane), ((1, 0, 3), (0, 0, 1)));
    assert!((a.t - 0.7).abs() < LINEAR_RESOLUTION && (b.t - a.t).abs() < 1e-12);
    check(&flat, &curve, &pieces, FIT_ACCURACY);
    ends_on_edges(&flat, &pieces);
}

#[test]
fn a_curve_across_a_fitted_boundary_on_a_cone_ends_on_the_edge() {
    let flat = oblique_cone();
    // From the origin out across the oblique side from (1, 0) to (0.5, 1.5).
    let beyond = flat.point(0, Vec2::new(1.2, 1.0));
    let direction = beyond.normalized().expect("away from the origin");
    let curve = line(Vec2::ZERO, direction);
    let pieces = flat.pieces(&curve, (0.0, beyond.length())).expect("pieces");
    assert_eq!(pieces.len(), 1);
    let piece = &pieces[0];
    assert!(!piece.exact, "an oblique line on a cone is fitted");
    assert_eq!(piece.ends[0], None);
    assert_eq!(piece.ends[1].expect("the oblique side").lane, (0, 0, 1));
    check(&flat, &curve, &pieces, FIT_ACCURACY);
    ends_on_edges(&flat, &pieces);
}
