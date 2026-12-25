//! Tests of the decision on the side of the plane of a profile whose rows are scaled and turned to a second rail.

use std::f64::consts::FRAC_PI_8;

use pm_cache::KeyedCache;
use pm_numerics::{Box3, LINEAR_RESOLUTION, Range, Transform, Vec3};

use super::Fitted;
use crate::chain_carriage::ChainCarriage;
use crate::circle::Circle;
use crate::curve::Curve;
use crate::curve_chain::{ChainPiece, CurveChain};
use crate::eval::CurveEval;
use crate::frame::Frame;
use crate::line::Line;
use crate::measured_chain::MeasuredChain;
use crate::row_fit::{FitRun, RowFit};
use crate::surface_curve::SurfaceCurve;
use crate::sweep_surface::{CarriedCurve, CellMotion, PlaneCrossing, SweepMotion, Twist};

/// A rail along the straight legs between `points`, in order.
fn legs_through(points: &[Vec3]) -> CurveChain {
    let pieces = points
        .windows(2)
        .map(|leg| {
            let along = leg[1] - leg[0];
            let line = Curve::Line(Line::new(leg[0], along.normalized().expect("two points")));
            ChainPiece::new(line, 0.0, along.length(), false)
        })
        .collect();
    CurveChain::new(pieces, false)
}

/// The fit to the rail `rail` by the marked point `mark`.
fn fit_to(rail: &CurveChain, mark: Vec3) -> RowFit {
    RowFit::new(MeasuredChain::new(rail).expect("lengths"), mark)
}

/// The motion along the line z from the origin, a translation.
fn along_z() -> SweepMotion {
    let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    SweepMotion::new(spine, Vec3::Y, 0.0, Twist::Rate(0.0))
}

/// The segment along x at the height `height`, from x = `from` to x = `to`.
fn along_x(height: f64, from: f64, to: f64) -> [CarriedCurve; 1] {
    [CarriedCurve {
        curve: Curve::Line(Line::new(Vec3::new(from, 0.0, height), Vec3::X)),
        t0: 0.0,
        t1: to - from,
        analytic: false,
    }]
}

/// The side to which the motion `motion`, run up to `to` along its parameter, carries the points of `curves` through the
/// plane with the normal `normal`, its rows fitted to the rail by `fit`, over a path of the length `to` from the start.
fn fitted_crossing(
    motion: &SweepMotion,
    curves: &[CarriedCurve],
    normal: Vec3,
    to: f64,
    fit: &RowFit,
) -> PlaneCrossing {
    let run = FitRun {
        fit,
        mark: fit.mark(),
        start: 0.0,
        path_length: to,
    };
    motion.plane_crossing(curves, normal, (to, 1.0), Some(&run), LINEAR_RESOLUTION)
}

#[test]
fn a_profile_that_widens_with_the_rail_moves_forward_as_the_rigid_profile_does() {
    // The profile from x = 0.5 to 1.5 in the plane z = 0, carried along z for 4; its marked point (1, 0, 0) follows the
    // rail from (1, 0, 0) to (3, 0, 4): at the arc length s the rail point is (1 + s/2, 0, s) = P(s) + σ(s) (1, 0, 0) with
    // P(s) = (0, 0, s) and σ = 1 + s/2, no turn, a scale. A point at x moves to (σ x, 0, s): along the normal z at the
    // speed 1.
    let rail = legs_through(&[Vec3::new(1.0, 0.0, 0.0), Vec3::new(3.0, 0.0, 4.0)]);
    let fit = fit_to(&rail, Vec3::new(1.0, 0.0, 0.0));
    let side = fitted_crossing(&along_z(), &along_x(0.0, 0.5, 1.5), Vec3::Z, 4.0, &fit);
    assert_eq!(side, PlaneCrossing::Forward);
}

#[test]
fn a_profile_that_shrinks_fast_enough_runs_backwards_and_one_that_stops_folds() {
    // The profile from x = 1 to 2 at the height 2 in the plane z = 2, carried along z for 1; its marked point (1, 0, 2)
    // follows a rail along (1, 0, 2) + s (r + ..): with the direction z + r (1, 0, 2) per length the rail point at s is
    // P(s) + σ(s) (1, 0, 2) with σ = 1 + r s, again no turn. A point at x moves to (σ x, 0, s + 2 σ): along the normal z
    // at the speed 1 + 2 r. For r = −0.9 that is −0.8, backwards everywhere: the whole profile runs through its plane the
    // other way and the surface does not fold. For r = −0.5 the speed is 0: the points move along the plane, along the
    // segment itself, and the surface folds.
    let mark = Vec3::new(1.0, 0.0, 2.0);
    let rail_for = |r: f64| legs_through(&[mark, mark + (Vec3::Z + mark * r)]);
    let side = |r: f64| {
        fitted_crossing(
            &along_z(),
            &along_x(2.0, 1.0, 2.0),
            Vec3::Z,
            1.0,
            &fit_to(&rail_for(r), mark),
        )
    };
    assert_eq!(side(-0.9), PlaneCrossing::Backward);
    assert_eq!(side(0.1), PlaneCrossing::Forward, "σ = 1 + 0.1 s: the speed 1.2");
    assert_eq!(side(-0.5), PlaneCrossing::Folds);
}

#[test]
fn a_rail_that_runs_forward_and_then_backward_through_the_plane_folds_the_surface() {
    // As above for the speed 1 + 2 r: along the first half of a path of length 2 the rail takes r = 0.1 (the speed 1.2),
    // along the second r = −0.9 (the speed −0.8), the two legs of the same length |z + r (1, 0, 2)| = √1.45 per length of
    // the path, so that the share of the path is the share of the rail. The points run forward and then backward through
    // the plane: the surface folds where they turn.
    let mark = Vec3::new(1.0, 0.0, 2.0);
    let leg = |r: f64| Vec3::Z + mark * r;
    let first = mark + leg(0.1);
    let rail = legs_through(&[mark, first, first + leg(-0.9)]);
    let side = fitted_crossing(&along_z(), &along_x(2.0, 1.0, 2.0), Vec3::Z, 2.0, &fit_to(&rail, mark));
    assert_eq!(side, PlaneCrossing::Folds);
}

/// The helix of radius 1 about the z axis from (1, 0, 0), rising by 4 over a quarter turn, as a rail: at the share t of its
/// length its point is (cos (π t / 2), sin (π t / 2), 4 t), P(s) + (cos ωs, sin ωs, 0) for the path along z of length 4,
/// ω = π / 8, a turn of a quarter (the smallest rotation that takes the marked point to the rail point turns about the path
/// up to a half turn).
fn helix_rail() -> CurveChain {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let helix = Curve::Surface(std::sync::Arc::new(SurfaceCurve::helix(
        &frame, 1.0, 4.0, 0.25, false, 0.0,
    )));
    CurveChain::new(vec![ChainPiece::new(helix, 0.0, 1.0, false)], false)
}

/// The segment along x at the height 0 from x = `from` to x = `to`: in the plane y = 0.
fn through_the_axis(from: f64, to: f64) -> [CarriedCurve; 1] {
    along_x(0.0, from, to)
}

#[test]
fn a_rail_that_turns_the_profile_about_the_path_is_judged_like_the_twist_that_does_the_same() {
    // The rail point P(s) + (cos ωs, sin ωs, 0) turns the profile about the path by ωs with the scale 1: the motion of
    // the twist of the rate ω about the path along z. A point at x of the profile in the plane y = 0 moves to
    // (x cos ωs, x sin ωs, s) and the normal of the plane, y, turns to (−sin ωs, cos ωs, 0), so that its speed through
    // the plane is x ω: forward for x above 0, backward below it, and the surface folds where the segment crosses the
    // axis.
    let fit = fit_to(&helix_rail(), Vec3::X);
    let omega = FRAC_PI_8;
    let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    let twisted = SweepMotion::new(spine, Vec3::Y, 0.0, Twist::Rate(omega));
    for (from, to, expected) in [
        (0.5, 1.5, PlaneCrossing::Forward),
        (-1.5, -0.5, PlaneCrossing::Backward),
        (-1.0, 1.0, PlaneCrossing::Folds),
    ] {
        let curves = through_the_axis(from, to);
        assert_eq!(
            fitted_crossing(&along_z(), &curves, Vec3::Y, 4.0, &fit),
            expected,
            "fitted, from {from} to {to}"
        );
        assert_eq!(
            twisted.plane_crossing(&curves, Vec3::Y, (4.0, 1.0), None, LINEAR_RESOLUTION),
            expected,
            "twisted, from {from} to {to}"
        );
    }
    // A segment that ends on the axis, from x = 0, is regular there (its point on the axis moves along the path, across the
    // segment): the twist, whose enclosure of the speed x ω is exact in x, decides forward. The enclosure of the rows of a
    // rail is a first-order one in the cell, and does not tell a speed within the tolerance times the rate of the turn,
    // 4·10⁻⁶ for the rate ω = π / 8, from one a little past it before the halvings end: it folds.
    let curves = through_the_axis(0.0, 1.0);
    assert_eq!(
        twisted.plane_crossing(&curves, Vec3::Y, (4.0, 1.0), None, LINEAR_RESOLUTION),
        PlaneCrossing::Forward
    );
    assert_eq!(
        fitted_crossing(&along_z(), &curves, Vec3::Y, 4.0, &fit),
        PlaneCrossing::Folds
    );
}

#[test]
fn a_rail_that_keeps_the_carried_marked_point_where_it_is_decides_as_no_rail() {
    // The circle of radius 2 about the origin in z = 0 from (2, 0, 0) along y, run for 1: the marked point (1, 0, 0), 1
    // from the centre of curvature, is carried along the circle of radius 1 about the origin, which as a rail of
    // the length 1 over the path of the length 2 is the rail point of every row: the rows are neither scaled nor turned.
    let spine = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        2.0,
    ));
    let motion = SweepMotion::new(spine, Vec3::Z, 0.0, Twist::Rate(0.0));
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let inner = CurveChain::new(
        vec![ChainPiece::new(Curve::Circle(Circle::new(frame, 1.0)), 0.0, 1.0, false)],
        false,
    );
    let fit = fit_to(&inner, Vec3::X);
    let run = FitRun {
        fit: &fit,
        mark: Vec3::X,
        start: 0.0,
        path_length: 2.0,
    };
    let segment = |from: f64, to: f64| {
        let line = Curve::Line(Line::new(Vec3::new(from, 0.0, 0.0), Vec3::X));
        [CarriedCurve {
            curve: line,
            t0: 0.0,
            t1: to - from,
            analytic: false,
        }]
    };
    // The points of the plane y = 0 at x move by x / 2 along the tangent per length of the path: forward above the
    // centre of curvature, backward below it, the surface folds where the segment crosses it.
    for (from, to) in [(0.5, 1.5), (1.0, 3.0), (-2.0, -1.0), (-1.0, 1.0), (0.0, 1.0)] {
        let curves = segment(from, to);
        assert_eq!(
            motion.plane_crossing(&curves, Vec3::Y, (1.0, 1.0), Some(&run), LINEAR_RESOLUTION),
            motion.plane_crossing(&curves, Vec3::Y, (1.0, 1.0), None, LINEAR_RESOLUTION),
            "from {from} to {to}"
        );
    }
}

#[test]
fn a_rail_on_the_other_side_of_the_path_or_through_it_has_no_bounded_motion_and_folds() {
    // The marked point (1, 0, 0) and a rail at (−2, 0, s) at every arc length: against the carried point, so that no
    // smallest rotation takes it there, and a rail along the path itself, whose offset vanishes.
    let against = legs_through(&[Vec3::new(-2.0, 0.0, 0.0), Vec3::new(-2.0, 0.0, 4.0)]);
    let through = legs_through(&[Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0)]);
    for (rail, name) in [(against, "against"), (through, "through the path")] {
        let side = fitted_crossing(
            &along_z(),
            &along_x(0.0, 0.5, 1.5),
            Vec3::Z,
            4.0,
            &fit_to(&rail, Vec3::new(1.0, 0.0, 0.0)),
        );
        assert_eq!(side, PlaneCrossing::Folds, "{name}");
    }
}

/// The exact point to which the motion `motion` with the rows fitted by `fit` carries the point `q` at the arc length `v`
/// of its spine (a line or a circle, so that its parameter is a length up to a factor `radius`): the rigid motion, then
/// the smallest rotation about the point of the spine that takes the carried marked point to the rail point, then the
/// scale that does.
fn exact_row(motion: &SweepMotion, fit: &RowFit, path_length: f64, v: f64, q: Vec3) -> (Transform, Vec3) {
    let along = motion.spine_length(v);
    let at = motion.spine().eval(v);
    let carried = motion.transform(v);
    let wanted = fit.rail().at_share(along / path_length).expect("a point") - at;
    let marked = carried.apply_point(fit.mark()) - at;
    let row = carried
        .then(&Transform::from_turn_between(
            at,
            marked.normalized().expect("off the path"),
            wanted.normalized().expect("off the path"),
            None,
        ))
        .then(&Transform::from_scale_about(at, wanted.length() / marked.length()));
    (row, row.apply_point(q))
}

/// The cells of `cells` (a part of the spine and a box of the profile) of the motion `motion` fitted by `fit`: every speed of
/// a point of a cell through the plane with the normal `normal` at a place of its part of the spine, by central differences
/// of the rows built from their definition ([`exact_row`]), lies in the enclosure of the cell. Returns how many speeds
/// were checked.
fn check_enclosures(
    motion: &SweepMotion,
    fit: &RowFit,
    path_length: f64,
    normal: Vec3,
    cells: &[((f64, f64), Vec3)],
) -> usize {
    let run = FitRun {
        fit,
        mark: fit.mark(),
        start: 0.0,
        path_length,
    };
    let local = motion.start().to_world().inverse();
    let to = cells.iter().map(|&((_, b), _)| b).fold(motion.at(), f64::max);
    let fitted = Fitted::new(
        motion,
        &run,
        local.apply_point(fit.mark()),
        (to, 1.0),
        LINEAR_RESOLUTION,
    );
    let h = 1e-6;
    let mut checked = 0;
    for &((a, b), q) in cells {
        let reach = Vec3::new(0.02, 0.02, 0.02);
        let cell = Box3::new(local.apply_point(q) - reach, local.apply_point(q) + reach);
        let (speed, rate) = fitted
            .speed(&[cell], local.apply_vector(normal), a, b)
            .expect("a bounded motion");
        assert!(rate.is_finite() && rate > 0.0);
        for step in 0..=6 {
            let v = a + (b - a) * f64::from(step) / 6.0;
            let (row, x) = exact_row(motion, fit, path_length, v, q);
            let (_, ahead) = exact_row(motion, fit, path_length, v + h, q);
            let (_, behind) = exact_row(motion, fit, path_length, v - h, q);
            let length = motion.spine_length(v + h) - motion.spine_length(v - h);
            let velocity = (ahead - behind) * (1.0 / length);
            let exact = row.apply_vector(normal).normalized().expect("a normal").dot(velocity);
            assert!(
                speed.lo() <= exact && exact <= speed.hi(),
                "cell [{a}, {b}] at {x:?}: {exact} in {speed:?}"
            );
            checked += 1;
        }
    }
    checked
}

#[test]
fn the_enclosure_of_the_speed_holds_the_speed_of_the_exact_rows_of_a_scaling_and_turning_rail() {
    // The motion along the circle of radius 3 about the origin from (3, 0, 0), a rail that winds up from the marked point
    // (1.4, 0.2, 0.1), and points of a plane near it: the speed of each along the normal of the plane as the rows turn
    // it lies in the enclosure of every cell that holds the point and the place.
    let spine = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        3.0,
    ));
    let motion = SweepMotion::new(spine, Vec3::Z, 0.0, Twist::Rate(0.0));
    let mark = Vec3::new(1.4, 0.2, 0.1);
    let rail = legs_through(&[mark, Vec3::new(0.9, 1.4, 0.7), Vec3::new(-0.5, 1.9, 1.3)]);
    let normal = Vec3::new(0.3, 0.2, 0.9).normalized().expect("not zero");
    let cells: Vec<((f64, f64), Vec3)> = [(0.0, 0.3), (0.3, 0.6), (0.6, 0.9), (0.9, 1.2), (0.2, 0.3)]
        .into_iter()
        .flat_map(|run| {
            [mark, Vec3::new(1.6, 0.0, 0.3), Vec3::new(1.2, -0.2, 0.0)]
                .into_iter()
                .map(move |q| (run, q))
        })
        .collect();
    let checked = check_enclosures(&motion, &fit_to(&rail, mark), 3.6, normal, &cells);
    assert_eq!(checked, 5 * 3 * 7);
}

#[test]
fn the_enclosure_holds_the_speed_along_a_curve_in_space_with_a_twist_as_well() {
    // The frame that does not turn about the tangent along an eighth of a turn of a helix of radius 2 and height 6 over 2.5
    // turns, twisted at 0.3 per length, the rail a polyline from the marked point (2.3, 0.4, 0.2): the same check.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let helix = Curve::Surface(std::sync::Arc::new(SurfaceCurve::helix(
        &frame, 2.0, 6.0, 2.5, false, 0.0,
    )));
    let motion = SweepMotion::minimizing(helix, (0.0, 0.05), 0.0, Twist::Rate(0.3)).expect("no cusp");
    let path_length = motion.spine_length(0.05);
    let mark = Vec3::new(2.3, 0.4, 0.2);
    let rail = legs_through(&[mark, Vec3::new(2.0, 0.9, 0.9), Vec3::new(1.5, 1.4, 1.7)]);
    let normal = Vec3::new(0.1, 0.3, 0.95).normalized().expect("not zero");
    let cells: Vec<((f64, f64), Vec3)> = [(0.0, 0.002), (0.014, 0.016), (0.029, 0.031), (0.048, 0.05)]
        .into_iter()
        .flat_map(|run| {
            [mark, Vec3::new(2.5, 0.1, 0.4), Vec3::new(2.1, 0.6, 0.0)]
                .into_iter()
                .map(move |q| (run, q))
        })
        .collect();
    let checked = check_enclosures(&motion, &fit_to(&rail, mark), path_length, normal, &cells);
    assert_eq!(checked, 4 * 3 * 7);
}

#[test]
fn the_decision_on_a_carriage_places_the_rail_along_every_stage_of_the_chain() {
    // The path along z in two pieces of the length 1, the profile of the tests above (from x = 1 to 2 at the height 2,
    // marked point (1, 0, 2)). The rail turns from the speed 1.2 through the plane to −0.8 (the legs z + 0.1 (1, 0, 2)
    // for 1.5 of the length 2 and z − 0.9 (1, 0, 2) for the rest) at the share 3/4 of its length: along the first
    // piece, the shares up to 1/2, the speed is 1.2, along the second, the shares from 1/2 on, it changes at 3/4 and the
    // surface folds. Where the second piece took the shares from 0 on, as the first, it would see the speed 1.2 alone.
    let leg = |from: Vec3| ChainPiece::new(Curve::Line(Line::new(from, Vec3::Z)), 0.0, 1.0, false);
    let path = CurveChain::new(vec![leg(Vec3::ZERO), leg(Vec3::new(0.0, 0.0, 1.0))], false);
    let carriage = ChainCarriage::new(&path).expect("lines are carried");
    let mark = Vec3::new(1.0, 0.0, 2.0);
    let direction = |r: f64| Vec3::Z + mark * r;
    let corner = mark + direction(0.1) * 1.5;
    let rail = legs_through(&[mark, corner, corner + direction(-0.9) * 0.5]);
    let side = |rail: &CurveChain| {
        carriage.plane_crossing(
            &along_x(2.0, 1.0, 2.0),
            Vec3::Z,
            Some(&fit_to(rail, mark)),
            LINEAR_RESOLUTION,
        )
    };
    assert_eq!(side(&rail), PlaneCrossing::Folds);
    // A rail that keeps the speed 1.2 on both pieces is forward on both.
    assert_eq!(
        side(&legs_through(&[mark, mark + direction(0.1) * 2.0])),
        PlaneCrossing::Forward
    );
}

/// The motion along the circle of radius 10 about the origin in z = 0 from (10, 0, 0), and the line from (6, 1, 0) to
/// (4, 3, 0) as a rail for the marked point (14, 0, 0): the offset of the carried marked point from the spine,
/// 4 (cos t, sin t, 0), and that of the rail point from it turn about z, and the angle from the first to the second
/// grows from 2.90 to 3.46 and passes π at t = 0.13. The profile from x = 10 to 14 in the plane y = 0 moves backward
/// through it everywhere (speeds −1.0 to −0.15 per length of the path, by central differences of the exact rows over
/// the whole path, which the test repeats).
fn half_turn_in_the_plane() -> (SweepMotion, RowFit, [CarriedCurve; 1], f64) {
    let spine = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        10.0,
    ));
    let motion = SweepMotion::new(spine, Vec3::Z, 0.0, Twist::Rate(0.0));
    let rail = legs_through(&[Vec3::new(6.0, 1.0, 0.0), Vec3::new(4.0, 3.0, 0.0)]);
    let fit = fit_to(&rail, Vec3::new(14.0, 0.0, 0.0));
    (motion, fit, along_x(0.0, 10.0, 14.0), 10.0)
}

#[test]
fn a_rail_in_the_plane_of_the_path_that_takes_the_offsets_through_a_half_turn_is_decided_by_the_turn_about_its_normal()
{
    let (motion, fit, curves, path_length) = half_turn_in_the_plane();
    let run = FitRun {
        fit: &fit,
        mark: fit.mark(),
        start: 0.0,
        path_length,
    };
    // The oracle: the speeds of the points of the profile through its plane, from the exact rows, all below 0.
    let h = 1e-6;
    for step in 0..=20 {
        let v = f64::from(step) / 20.0 * 0.998 + 0.001;
        for x in [10.0, 12.0, 14.0] {
            let q = Vec3::new(x, 0.0, 0.0);
            let (row, _) = exact_row(&motion, &fit, path_length, v, q);
            let (_, ahead) = exact_row(&motion, &fit, path_length, v + h, q);
            let (_, behind) = exact_row(&motion, &fit, path_length, v - h, q);
            let velocity = (ahead - behind) * (1.0 / (motion.spine_length(v + h) - motion.spine_length(v - h)));
            let speed = row.apply_vector(Vec3::Y).normalized().expect("a normal").dot(velocity);
            assert!(speed < -0.1, "at {v}, x = {x}: {speed}");
        }
    }
    assert_eq!(
        motion.plane_crossing(&curves, Vec3::Y, (1.0, 1.0), Some(&run), LINEAR_RESOLUTION),
        PlaneCrossing::Backward
    );
    // The same motion as the rotation in space judges it: the cells that hold the half turn have no bound, and fold.
    let local = motion.start().to_world().inverse();
    let fitted = Fitted {
        motion: &motion,
        run: &run,
        mark: local.apply_point(fit.mark()),
        forward: 1.0,
        axis: None,
        rails: KeyedCache::new(),
    };
    let placed: Vec<Curve> = curves.iter().map(|c| c.curve.transformed(&local)).collect();
    let in_space = crate::sweep_surface::decide(
        &fitted,
        &curves,
        &placed,
        local.apply_vector(Vec3::Y),
        (Range::spanning(0.0, 1.0), 1.0),
        LINEAR_RESOLUTION,
    );
    assert_eq!(in_space, PlaneCrossing::Folds);
}

#[test]
fn the_plane_of_the_motion_is_that_of_the_spine_where_the_rail_and_the_marked_point_lie_in_it_as_well() {
    let (motion, fit, _, path_length) = half_turn_in_the_plane();
    let normal = |motion: &SweepMotion, fit: &RowFit| {
        let run = FitRun {
            fit,
            mark: fit.mark(),
            start: 0.0,
            path_length,
        };
        motion.fit_plane(&run, 1.0, LINEAR_RESOLUTION)
    };
    let is_z = |n: Option<Vec3>| n.is_some_and(|n| (n.dot(Vec3::Z).abs() - 1.0).abs() < 1e-12);
    assert!(is_z(normal(&motion, &fit)));
    // A rail that rises above the plane by more than the tolerance, and by less, a marked point that does, and a twist.
    let lifted = |z: f64| legs_through(&[Vec3::new(6.0, 1.0, z), Vec3::new(4.0, 3.0, z)]);
    assert!(is_z(normal(
        &motion,
        &fit_to(&lifted(0.1 * LINEAR_RESOLUTION), fit.mark())
    )));
    assert_eq!(
        normal(&motion, &fit_to(&lifted(10.0 * LINEAR_RESOLUTION), fit.mark())),
        None
    );
    let high = Vec3::new(14.0, 0.0, 10.0 * LINEAR_RESOLUTION);
    assert_eq!(normal(&motion, &fit_to(&lifted(0.0), high)), None);
    let twisted = SweepMotion::new(motion.spine().clone(), Vec3::Z, 0.0, Twist::Rate(0.1));
    assert_eq!(normal(&twisted, &fit), None);
    // A frame that does not turn about the normal of the plane of the spine: the direction across it.
    let about_x = SweepMotion::new(motion.spine().clone(), Vec3::X, 0.0, Twist::Rate(0.0));
    assert_eq!(normal(&about_x, &fit), None);
    // A straight spine takes the plane of the rail: the line along x through the origin and a rail of an arc in z = 0
    // and a leg, but not a rail out of the plane through the line, nor one of straight pieces only.
    let line = SweepMotion::new(
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
        Vec3::Z,
        0.0,
        Twist::Rate(0.0),
    );
    let bent = |points: &[Vec3]| {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let arc = ChainPiece::new(Curve::Circle(Circle::new(frame, 10.0)), 0.0, 1.0, false);
        let rest = legs_through(points).pieces().to_vec();
        CurveChain::new([vec![arc], rest].concat(), false)
    };
    let mark = Vec3::new(1.0, 1.0, 0.0);
    let leg = |z: f64| [Vec3::new(5.0, 5.0, z), Vec3::new(5.0, 7.0, z)];
    assert!(is_z(normal(&line, &fit_to(&bent(&leg(0.0)), mark))));
    assert_eq!(normal(&line, &fit_to(&bent(&leg(5.0)), mark)), None);
    assert_eq!(normal(&line, &fit_to(&lifted(0.0), mark)), None);
}
