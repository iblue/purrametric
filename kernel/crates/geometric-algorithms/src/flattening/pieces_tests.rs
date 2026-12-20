//! Tests of the pieces of a curve of the flat on the patches.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_geometry::{Circle2, Curve, Ellipse2, Frame2, Line2, NurbsCurve2, PCurve, PCurveEval, SurfaceEval};
use pm_numerics::{FIT_ACCURACY, LINEAR_RESOLUTION, Vec2, atan2, sin};

use super::strain_tests::sphere_patch;
use super::tests::{
    cap_over_its_pole, cone_band, cylinder_band, extrusion_and_plane, oblique_cone, quad, rectangle, sphere_band, strip,
};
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
fn the_preimage_of_an_arc_is_fitted_however_near_a_quarter_of_its_circle_it_ends() {
    // On a patch of least strain the parameters under a point come from Newton. Over a piece between a quarter and an
    // end of the arc beside it that is as short as Newton is accurate they do not advance by more than they may miss.
    let flat = strained_patch();
    for (center, r) in [
        (Vec2::ZERO, 1.8),
        (Vec2::new(-0.8, 1.0), 0.26),
        (Vec2::new(0.3, -0.2), 1.0),
    ] {
        let frame = Frame2::new(center, Vec2::X, Vec2::Y);
        let arc = PCurve::Circle2(Circle2::new(frame, r));
        for beside in [
            0.0, 1e-13, 1e-11, 1e-9, 3e-9, 1e-8, 3e-8, 1e-7, 3e-7, 1e-6, 3e-6, 1e-5, 1e-4, 1e-2,
        ] {
            // An end beyond a quarter, one before it, and a start before one.
            for range in [(0.0, PI + beside), (0.0, PI - beside), (-beside, FRAC_PI_2)] {
                let pieces = flat
                    .pieces(&arc, range)
                    .unwrap_or_else(|e| panic!("{e:?} for {r} over {range:?}"));
                assert_eq!(pieces.len(), 1);
                assert_eq!((pieces[0].range, pieces[0].exact), (range, false));
                check(&flat, &arc, &pieces, LINEAR_RESOLUTION);
            }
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
fn a_closed_curve_taken_from_an_edge_over_its_period_ends_on_the_edge_at_both_ends() {
    // A circle of the flat of the strip that crosses the join of the plane and the fillet at x = 1, the start of its
    // parameter on the join. Over one period its first and its last piece meet at the start, on the join: both end at
    // the one crossing there, as the two pieces that meet there do where the circle is taken from its opposite point.
    let flat = strip();
    let r = 0.3;
    let start = Vec2::new(1.0, 0.1);
    let toward = Vec2::new(1.0, 1.0).normalized().expect("a direction");
    let center = start - toward * r;
    let circle_from = |x: Vec2| PCurve::Circle2(Circle2::new(Frame2::new(center, x, Vec2::new(-x.y, x.x)), r));
    let on_join = circle_from(toward);
    let pieces = flat.pieces(&on_join, (0.0, TAU)).expect("pieces");
    assert_eq!(pieces.iter().map(|p| p.patch).collect::<Vec<_>>(), [0, 1], "{pieces:?}");
    let (first, last) = (
        pieces[0].ends[0].expect("the start on the join"),
        pieces[1].ends[1].expect("the end on the join"),
    );
    assert_eq!((first.lane, last.lane), ((0, 0, 1), (1, 0, 3)));
    check(&flat, &on_join, &pieces, 1e-9);
    ends_on_edges(&flat, &pieces);
    // The general case: the same circle from its opposite point, where the start of the first is an inner crossing.
    let opposite = circle_from(-toward);
    let inner = flat.pieces(&opposite, (0.0, TAU)).expect("pieces");
    let meeting = inner
        .windows(2)
        .find(|w| (w[0].range.1 - PI).abs() < 1e-9)
        .expect("two pieces meet at the start of the first circle");
    let (on_plane, on_fillet) = (
        meeting[1].ends[0].expect("on the join"),
        meeting[0].ends[1].expect("on the join"),
    );
    assert_eq!((on_plane.lane, on_fillet.lane), (first.lane, last.lane));
    assert!(
        (on_plane.t - first.t).abs() < 1e-12 && (on_fillet.t - last.t).abs() < 1e-12,
        "{first:?} {last:?} against {on_plane:?} {on_fillet:?}"
    );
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

/// The frame of the plane at `center` with its axes along x and y.
fn frame_at(center: Vec2) -> Frame2 {
    Frame2::new(center, Vec2::X, Vec2::Y)
}

/// The circle of radius `r` about `center`.
fn circle(center: Vec2, r: f64) -> PCurve {
    PCurve::Circle2(Circle2::new(frame_at(center), r))
}

/// The patch of the sphere of radius 10 over a half by a half radian north of its equator, laid flat from its middle by
/// the map of least strain.
fn strained_patch() -> Flattening {
    let (sphere, _) = sphere_patch();
    Flattening::new(
        vec![quad(sphere, 0.0, 0.5, 0.5, [None; 4])],
        Vec::new(),
        FlatOrigin {
            patch: 0,
            uv: Vec2::new(0.25, 0.25),
        },
    )
    .expect("a patch of a sphere lies flat strained")
}

#[test]
fn the_preimage_of_a_closed_curve_inside_a_strained_patch_is_closed_wherever_it_lies_and_however_large_it_is() {
    let flat = strained_patch();
    let closed_spline = NurbsCurve2::fit_closed(
        vec![0.0, 1.0, 2.0, 3.0],
        Vec2::ZERO,
        |t| {
            let angle = t * TAU / 3.0;
            let r = 1.0 + 0.2 * sin(2.0 * angle);
            Ok(Vec2::new(r * pm_numerics::cos(angle), r * sin(angle)))
        },
        |_, p, q| (p - q).length(),
    )
    .expect("a smooth closed curve")
    .0;
    let mut curves = vec![
        (
            PCurve::Ellipse2(Ellipse2::new(frame_at(Vec2::new(0.2, 0.1)), 1.5, 0.5)),
            TAU,
        ),
        (PCurve::Nurbs2(std::sync::Arc::new(closed_spline)), 3.0),
    ];
    // The two ends of a preimage agree only within the accuracy of Newton, by a distance that changes with the size and
    // the place of the circle: the preimage is closed whatever it is.
    for r in [0.01, 0.1, 0.5, 1.0, 1.8] {
        for center in [Vec2::ZERO, Vec2::new(0.3, -0.2), Vec2::new(-0.25, 0.35)] {
            curves.push((circle(center, r), TAU));
        }
    }
    for (curve, period) in curves {
        // From any start, as a closed curve cut once is taken over one period from its cut.
        for start in [0.0, 0.7] {
            let pieces = flat.pieces(&curve, (start, start + period)).expect("pieces");
            let [piece] = &pieces[..] else {
                panic!("one piece: {pieces:?}")
            };
            assert_eq!((piece.ends, piece.lies_on, piece.exact), ([None, None], None, false));
            let repeats = piece.pcurve.period().is_some_and(|p| same_parameter(p, period));
            assert!(repeats, "{curve} from {start}: {:?}", piece.pcurve.period());
            check(&flat, &curve, &pieces, LINEAR_RESOLUTION);
        }
    }
}

#[test]
fn the_preimage_of_a_loop_with_a_corner_is_open() {
    // A cubic from a corner around to it: it ends where it starts, but does not go on there as it began.
    let flat = strained_patch();
    let corners = vec![Vec2::ZERO, Vec2::new(2.0, 0.0), Vec2::new(0.0, 2.0), Vec2::ZERO];
    let curve = PCurve::Nurbs2(std::sync::Arc::new(NurbsCurve2::bezier(corners).expect("a cubic")));
    let pieces = flat.pieces(&curve, (0.0, 1.0)).expect("pieces");
    assert_eq!(pieces.len(), 1);
    assert_eq!(pieces[0].pcurve.repeat(), None);
    check(&flat, &curve, &pieces, LINEAR_RESOLUTION);
}

#[test]
fn the_preimage_of_a_circle_around_a_pole_repeats_moved_by_exactly_the_period_of_the_surface() {
    let (flat, _) = cap_over_its_pole();
    let pole = flat.point(0, Vec2::new(0.0, FRAC_PI_2));
    let around = circle(pole, 1.0);
    let pieces = flat.pieces(&around, (0.0, TAU)).expect("pieces");
    assert_eq!(pieces.len(), 1);
    let pcurve = &pieces[0].pcurve;
    assert!(pcurve.repeat().is_some_and(|p| same_parameter(p, TAU)));
    let shift = pcurve.repeat_shift().expect("it repeats");
    assert_eq!((shift.x.abs(), shift.y), (TAU, 0.0), "exactly one period of the sphere");
    check(&flat, &around, &pieces, LINEAR_RESOLUTION);
}

#[test]
fn the_preimage_of_a_closed_curve_around_the_centre_of_turns_about_a_point_is_open() {
    // The band of the sphere from 40° to 60° north lies flat as a sector about a point, a turn wider than half a
    // revolution. A circle about that point, taken from the cut around to it, runs around the band once and about a
    // third: its two ends are one point of the flat on two turns, two places of the sphere.
    let (lo, hi) = (40f64.to_radians(), 60f64.to_radians());
    let origin = FlatOrigin {
        patch: 0,
        uv: Vec2::new(1.0, (lo + hi) / 2.0),
    };
    let flat = Flattening::new(vec![sphere_band(lo, hi)], Vec::new(), origin).expect("the band lies flat");
    let Turns::About {
        center, angle, middle, ..
    } = flat.turns()
    else {
        panic!("turns about a point: {:?}", flat.turns())
    };
    assert!(angle.abs() > PI && angle.abs() < TAU, "{angle}");
    let around = circle(center, (flat.point(0, origin.uv) - center).length());
    let pieces = flat.pieces(&around, (middle - PI, middle + PI)).expect("pieces");
    let [piece] = &pieces[..] else {
        panic!("one piece: {pieces:?}")
    };
    assert_eq!((piece.ends, piece.pcurve.repeat()), ([None, None], None));
    let surface = &flat.patches()[0].surface;
    let at = |s: f64| {
        let uv = piece.pcurve.eval(piece.scale * s + piece.shift);
        surface.eval(uv.x, uv.y)
    };
    let gap = at(piece.range.0).dist(at(piece.range.1));
    assert!(gap > 1.0, "two places of the sphere, {gap} apart");
    check(&flat, &around, &pieces, LINEAR_RESOLUTION);
}

#[test]
fn the_preimage_of_a_closed_curve_through_a_pole_is_cut_there_and_open_from_it() {
    // An ellipse of the flat of the cap with the end of its minor axis on the image of the pole, smooth through it: the
    // pole cuts it, and taken from the pole over one period it is one piece whose parameters jump at both ends along
    // the pole line, so its preimage is open, though both its ends are the pole on the sphere.
    let (flat, _) = cap_over_its_pole();
    let surface = &flat.patches()[0].surface;
    let pole = flat.point(0, Vec2::new(0.0, FRAC_PI_2));
    let ellipse = PCurve::Ellipse2(Ellipse2::new(frame_at(pole + Vec2::new(0.0, 0.5)), 1.5, 0.5));
    // The end of the minor axis below the centre.
    let through = -FRAC_PI_2;
    assert!(ellipse.eval(through).coincides(pole, LINEAR_RESOLUTION));
    let at = |piece: &FlatPiece, s: f64| {
        let uv = piece.pcurve.eval(piece.scale * s + piece.shift);
        surface.eval(uv.x, uv.y)
    };
    let pole_in_space = surface.eval(0.0, FRAC_PI_2);
    let around = flat.pieces(&ellipse, (0.0, TAU)).expect("pieces");
    assert_eq!(around.len(), 2, "cut at the pole: {around:?}");
    assert!(at(&around[0], around[0].range.1).coincides(pole_in_space, LINEAR_RESOLUTION));
    check(&flat, &ellipse, &around, LINEAR_RESOLUTION);
    let from_pole = flat.pieces(&ellipse, (through, through + TAU)).expect("pieces");
    let [piece] = &from_pole[..] else {
        panic!("one piece: {from_pole:?}")
    };
    assert_eq!((piece.ends, piece.lies_on, piece.exact), ([None, None], None, false));
    assert_eq!(piece.pcurve.repeat(), None, "open");
    for s in [piece.range.0, piece.range.1] {
        assert!(
            at(piece, s).coincides(pole_in_space, LINEAR_RESOLUTION),
            "{:?}",
            at(piece, s)
        );
    }
    check(&flat, &ellipse, &from_pole, LINEAR_RESOLUTION);
}
