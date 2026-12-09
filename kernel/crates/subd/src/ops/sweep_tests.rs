//! Tests of the tool Sweep.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
use std::sync::Arc;

use pm_geometry::test_support::{rounded_skew_quadrilateral, two_half_circles_and_a_line};
use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, CurveEval, Frame, Line, SurfaceCurve};
use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec3};

use crate::curve_test_support::{
    arc, assert_same_cage_within, built, circle, corner, distance_to, frame_at, limits, line, line_piece,
    quarter_rational_and_circle, radius_of,
};
use crate::error::{CageError, Parameter};
use crate::ops_test_support::{fails, snapshot};
use crate::sharpness::Sharpness;
use crate::{Cage, CageOp, SweepParameters, SweepRail, SymmetryClass};

fn sweep(profiles: Vec<CurveChain>, path: CurveChain, faces: [u32; 2]) -> CageOp {
    CageOp::Sweep(SweepParameters {
        profiles,
        path,
        rail: None,
        faces,
    })
}

/// The Euler characteristic of the cage: V − E + F.
fn characteristic(cage: &Cage) -> i64 {
    cage.vertex_count() as i64 - cage.edge_count() as i64 + cage.face_count() as i64
}

fn creases(cage: &Cage) -> usize {
    cage.edges().filter(|(_, e)| e.sharpness() == Sharpness::Crease).count()
}

fn helix_path() -> CurveChain {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let helix = Curve::Surface(Arc::new(SurfaceCurve::helix(&frame, 4.0, 6.0, 2.5, false, 0.0)));
    CurveChain::new(vec![ChainPiece::new(helix, 0.0, 1.0, false)], false)
}

#[test]
fn a_line_swept_along_a_line_is_a_plane() {
    let profile = line(Vec3::ZERO, Vec3::new(0.0, 2.0, 0.0));
    let path = line(Vec3::ZERO, Vec3::new(0.0, 0.0, 6.0));
    let applied = built(&Cage::new(), sweep(vec![profile], path, [2, 3]));
    let cage = &applied.cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (3 * 4, 6));
    for row in 0..4 {
        for column in 0..3 {
            let want = Vec3::new(0.0, column as f64, 2.0 * row as f64);
            let position = cage
                .vertex(cage.vertex_by_number((row * 3 + column + 1) as u32).expect("a vertex"))
                .position();
            assert!(position.dist(want) < 1e-9);
        }
    }
    assert_eq!(applied.selection.faces.len(), 6);
}

#[test]
fn a_circle_swept_along_a_line_is_a_tube_on_the_cylinder() {
    let profile = circle(Vec3::ZERO, Vec3::Z, 3.0);
    let path = line(Vec3::ZERO, Vec3::new(0.0, 0.0, 6.0));
    let cage = built(&Cage::new(), sweep(vec![profile], path, [12, 3])).cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (12 * 4, 12 * 3));
    for limit in limits(&cage) {
        assert!((radius_of(limit) - 3.0).abs() < LINEAR_RESOLUTION);
    }
}

#[test]
fn a_profile_swept_along_an_arc_in_a_plane_stays_across_the_path() {
    // A circle of radius 1 across the start of a quarter circle of radius 5 about the origin.
    let path = arc(Vec3::ZERO, Vec3::Z, 5.0, 0.0, FRAC_PI_2);
    let profile = circle(Vec3::new(5.0, 0.0, 0.0), Vec3::Y, 1.0);
    let applied = built(&Cage::new(), sweep(vec![profile], path.clone(), [8, 6]));
    let cage = &applied.cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (8 * 7, 8 * 6));
    for limit in limits(cage) {
        assert!((distance_to(&path, limit) - 1.0).abs() < LINEAR_RESOLUTION, "{limit:?}");
    }
}

#[test]
fn a_closed_profile_swept_along_a_closed_path_is_a_torus_that_faces_outward() {
    let path = circle(Vec3::ZERO, Vec3::Z, 6.0);
    let profile = circle(Vec3::new(6.0, 0.0, 0.0), Vec3::Y, 1.5);
    let cage = built(&Cage::new(), sweep(vec![profile], path.clone(), [8, 12])).cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (8 * 12, 8 * 12));
    assert_eq!(characteristic(&cage), 0, "a torus");
    assert!(cage.signed_volume() > 0.0);
    for limit in limits(&cage) {
        assert!((distance_to(&path, limit) - 1.5).abs() < LINEAR_RESOLUTION);
    }
}

#[test]
fn a_profile_swept_along_a_helix_stays_across_it() {
    // The frame that does not turn about the tangent along a helix of 2.5 turns: the profile keeps its distance from it.
    let path = helix_path();
    let start = path.pieces()[0].start();
    let tangent = path.pieces()[0].tangent_at(0.0).normalized().expect("a tangent");
    let profile = circle(start, tangent, 0.5);
    let cage = built(&Cage::new(), sweep(vec![profile], path.clone(), [8, 40])).cage;
    for limit in limits(&cage) {
        assert!((distance_to(&path, limit) - 0.5).abs() < LINEAR_RESOLUTION, "{limit:?}");
    }
}

#[test]
fn a_kink_of_the_path_is_creased_along_the_profile_and_a_kink_of_the_profile_along_the_path() {
    let path = corner(4.0);
    // A profile along z is across both legs of the path, which run along x and along y.
    let profile = line(Vec3::ZERO, Vec3::new(0.0, 0.0, 3.0));
    let cage = built(&Cage::new(), sweep(vec![profile], path, [3, 4])).cage;
    assert_eq!(
        creases(&cage),
        3,
        "the row at the kink: one crease per face along the profile"
    );
    let bent = corner(1.0);
    let straight = line(Vec3::ZERO, Vec3::new(0.0, 0.0, 6.0));
    let cage = built(&Cage::new(), sweep(vec![bent], straight, [4, 3])).cage;
    assert_eq!(creases(&cage), 3, "the vertex at the kink, along the path");
}

#[test]
fn a_second_rail_scales_the_profile_so_that_the_marked_point_stays_on_it() {
    // A profile along x from the origin to (2, 0, 0), carried along z, and a rail from (1, 0, 0) to (3, 0, 4): the marked
    // point (1, 0, 0) follows it, the profile widening from 2 to 6.
    let profile = line(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0));
    let path = line(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0));
    let rail = line(Vec3::new(1.0, 0.0, 0.0), Vec3::new(3.0, 0.0, 4.0));
    let op = CageOp::Sweep(SweepParameters {
        profiles: vec![profile],
        path,
        rail: Some(SweepRail {
            chain: rail.clone(),
            mark: Vec3::new(1.0, 0.0, 0.0),
        }),
        faces: [2, 4],
    });
    let cage = built(&Cage::new(), op).cage;
    let limit = limits(&cage);
    for row in 0..5 {
        let share = row as f64 / 4.0;
        assert!(
            distance_to(&rail, limit[row * 3 + 1]) < LINEAR_RESOLUTION,
            "the marked point of row {row}"
        );
        let width = limit[row * 3 + 2].x - limit[row * 3].x;
        assert!(
            (width - 2.0 * (1.0 + 2.0 * share)).abs() < LINEAR_RESOLUTION,
            "the width of row {row}"
        );
    }
}

#[test]
fn a_rail_off_the_plane_turns_the_profile_about_the_path_point() {
    // The rail leaves the plane y = 0: the profile turns so that its mark follows, by the smallest rotation.
    let profile = line(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0));
    let path = line(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0));
    let rail = line(Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 4.0));
    let op = CageOp::Sweep(SweepParameters {
        profiles: vec![profile],
        path,
        rail: Some(SweepRail {
            chain: rail.clone(),
            mark: Vec3::new(1.0, 0.0, 0.0),
        }),
        faces: [2, 2],
    });
    let limit = limits(&built(&Cage::new(), op).cage);
    for row in 0..3 {
        assert!(distance_to(&rail, limit[row * 3 + 1]) < LINEAR_RESOLUTION);
    }
    // At the end the mark is at (0, 1, 4): the profile lies along y there.
    assert!(limit[2 * 3 + 2].dist(Vec3::new(0.0, 2.0, 4.0)) < LINEAR_RESOLUTION);
}

#[test]
fn it_adds_components_and_names_no_element_for_a_symmetry() {
    let op = sweep(vec![line(Vec3::ZERO, Vec3::X)], line(Vec3::ZERO, Vec3::Z), [1, 1]);
    assert_eq!(op.symmetry_class(), SymmetryClass::Carried);
    assert!(op.elements().is_empty());
    let profiles = vec![circle(Vec3::ZERO, Vec3::Z, 1.0), circle(Vec3::ZERO, Vec3::Z, 2.0)];
    let a = built(
        &Cage::new(),
        sweep(profiles.clone(), line(Vec3::ZERO, Vec3::new(0.0, 0.0, 3.0)), [6, 2]),
    );
    let b = built(
        &Cage::new(),
        sweep(profiles, line(Vec3::ZERO, Vec3::new(0.0, 0.0, 3.0)), [6, 2]),
    );
    assert_eq!(a.cage.topology().component_count(), 2);
    assert_eq!(snapshot(&a.cage), snapshot(&b.cage), "deterministic");
}

#[test]
fn a_rational_path_carries_the_profile_as_the_circle_it_is() {
    // The quarter circle as a rational quadratic, which has its higher derivatives in closed form, against the same
    // quarter as a circle: the same cage, its rows at the same shares of the length, on the rational curve found by a
    // search within the linear resolution.
    let (rational, circle) = quarter_rational_and_circle();
    let profile = line(Vec3::new(-0.5, -1.0, 0.0), Vec3::new(-0.5, 1.0, 0.0));
    let along_rational = built(&Cage::new(), sweep(vec![profile.clone()], rational, [2, 3]));
    let along_circle = built(&Cage::new(), sweep(vec![profile], circle, [2, 3]));
    assert_same_cage_within(&along_rational.cage, &along_circle.cage, LINEAR_RESOLUTION);
}

#[test]
fn what_cannot_be_built_is_refused_with_its_parameter() {
    let base = Cage::new();
    let profile = line(Vec3::ZERO, Vec3::new(0.0, 2.0, 0.0));
    let path = line(Vec3::ZERO, Vec3::new(0.0, 0.0, 6.0));
    assert_eq!(
        fails(&base, sweep(Vec::new(), path.clone(), [2, 2])),
        CageError::EmptySelection
    );
    assert_eq!(
        fails(&base, sweep(vec![profile.clone()], path.clone(), [0, 2])),
        CageError::CountOutOfRange(Parameter::Profiles)
    );
    assert_eq!(
        fails(&base, sweep(vec![profile.clone()], path.clone(), [2, 0])),
        CageError::CountOutOfRange(Parameter::Path)
    );
    let tiny = line(Vec3::ZERO, Vec3::new(0.0, 0.0, 3.0 * LINEAR_RESOLUTION));
    assert_eq!(
        fails(&base, sweep(vec![profile.clone()], tiny, [2, 3])),
        CageError::CurveTooShort(Parameter::Path)
    );
    // The marked point on the path, and a rail through the path.
    let on_path = |rail: CurveChain, mark: Vec3| {
        CageOp::Sweep(SweepParameters {
            profiles: vec![profile.clone()],
            path: path.clone(),
            rail: Some(SweepRail { chain: rail, mark }),
            faces: [2, 2],
        })
    };
    let rail = line(Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 6.0));
    assert_eq!(
        fails(&base, on_path(rail.clone(), Vec3::new(0.0, 0.0, 0.0))),
        CageError::RailDegenerate
    );
    let through = line(Vec3::ZERO, Vec3::new(0.0, 0.0, 6.0));
    assert_eq!(
        fails(&base, on_path(through, Vec3::new(1.0, 0.0, 0.0))),
        CageError::RailDegenerate
    );
    assert_eq!(
        fails(&base, on_path(rail, Vec3::new(f64::NAN, 0.0, 0.0))),
        CageError::NotFinite(Parameter::Mark)
    );
    // A closed path of two half circles in planes across each other: the carriage does not return with its tangent.
    let flat = Circle::new(frame_at(Vec3::ZERO, Vec3::Z), 5.0);
    let upright = Circle::new(Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("a frame"), 5.0);
    let twisted = CurveChain::new(
        vec![
            ChainPiece::new(Curve::Circle(flat), 0.0, PI, false),
            ChainPiece::new(Curve::Circle(upright), PI, 2.0 * PI, false),
        ],
        true,
    );
    let small = circle(Vec3::new(5.0, 0.0, 0.0), Vec3::Y, 0.5);
    assert_eq!(
        fails(&base, sweep(vec![small], twisted, [4, 12])),
        CageError::PathUnsupported(Parameter::Path)
    );
    let _ = (
        line_piece(Vec3::ZERO, Vec3::X),
        Line::new(Vec3::ZERO, Vec3::X),
        Circle::new(frame_at(Vec3::ZERO, Vec3::Z), 1.0).eval(0.0),
    );
}

#[test]
fn a_profile_that_reaches_the_centre_of_curvature_of_the_path_is_refused_before_any_row_is_sampled() {
    // A quarter of the circle of radius 5 about the origin from (5, 0, 0) along +y: the centre of curvature is the origin.
    // A segment across the path in the plane y = 0 from x = 5 to x = 7 lies outside the circle and moves faster than the
    // path; one from x = 1 to x = 5 is short of the centre and moves slower; one from x = 5 to x = −1 passes the centre,
    // where the points do not move at all, and the surface folds; one wholly beyond the centre, from x = −1 to x = −2,
    // runs backwards throughout and does not fold.
    let path = arc(Vec3::ZERO, Vec3::Z, 5.0, 0.0, FRAC_PI_2);
    let across = |from: f64, to: f64| line(Vec3::new(from, 0.0, 0.0), Vec3::new(to, 0.0, 0.0));
    let base = Cage::new();
    for (from, to) in [(5.0, 7.0), (5.0, 1.0), (-1.0, -2.0)] {
        built(&base, sweep(vec![across(from, to)], path.clone(), [3, 6]));
    }
    for (from, to) in [(5.0, -1.0), (5.0, 0.0), (6.0, -2.0)] {
        assert_eq!(
            fails(&base, sweep(vec![across(from, to)], path.clone(), [3, 6])),
            CageError::SweepFolds,
            "from {from} to {to}"
        );
    }
    // A segment along z stays at the same distance from the centre in the plane across the path: a cylinder, no fold.
    let along_axis = line(Vec3::new(5.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 2.0));
    built(&base, sweep(vec![along_axis], path, [3, 6]));
}

#[test]
fn a_profile_of_a_plane_the_path_runs_in_is_a_flat_ribbon_and_is_not_refused() {
    // The arc of radius 1 about the start of a path in the plane z = 0, from 45° to 135°, lies in that plane and nowhere
    // along the direction the path carries its points: the path moves it along the plane, across itself, and the surface
    // it sweeps is the flat ribbon between the arcs.
    let path = arc(Vec3::ZERO, Vec3::Z, 10.0, 0.0, FRAC_PI_2);
    let profile = arc(Vec3::new(10.0, 0.0, 0.0), Vec3::Z, 1.0, FRAC_PI_4, 3.0 * FRAC_PI_4);
    built(&Cage::new(), sweep(vec![profile], path, [3, 6]));
}

/// The unit vector across z that is −y turned about z by `degrees`.
fn across_z(degrees: f64) -> Vec3 {
    Transform::from_rotation_about(Vec3::ZERO, Vec3::Z, degrees * PI / 180.0).apply_vector(-Vec3::Y)
}

/// A strip along the closed path of lines and arcs of radius 1 whose frame comes back turned by 60°
/// ([`rounded_skew_quadrilateral`]), of a segment of the length `length` from its start along the unit vector `direction`
/// across the path there.
fn strip_along_the_skew_loop(direction: Vec3, length: f64) -> CageOp {
    sweep(
        vec![line(Vec3::ZERO, direction * length)],
        rounded_skew_quadrilateral(),
        [2, 200],
    )
}

#[test]
fn a_closed_path_whose_frame_comes_back_turned_closes_by_a_twist_that_is_judged_with_it() {
    let base = Cage::new();
    // A segment of 0.9 across the path, short of the centre of every arc of radius 1, builds a closed strip: the twist
    // takes the turn of the frame away along the path, so that the last row meets the first. Every row has its far end
    // within 2.5 spacings of the rows along the path of the far end of the row before it, the last of them to the
    // first as well; without the twist the last row would stand turned by 60° about the path, its far end 0.9 away
    // from where the first expects it, against a spacing of 0.27.
    let cage = built(&base, strip_along_the_skew_loop(-Vec3::Y, 0.9)).cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (3 * 200, 2 * 200));
    assert_eq!(characteristic(&cage), 0, "a closed strip: a ring");
    let limit = limits(&cage);
    let spacing = rounded_skew_quadrilateral().length().expect("a length") / 200.0;
    for row in 0..200 {
        let next = (row + 1) % 200;
        let step = limit[row * 3 + 2].dist(limit[next * 3 + 2]);
        assert!(
            step < 2.5 * spacing,
            "row {row} to {next}: {step} against the spacing {spacing}"
        );
    }
    // A segment of 1.5 along the vector turned from −y by −120° about z: carried along the path by the frame with the
    // twist, a part of 0.73 of it lies along the radius of some arc, so that it passes the centre of curvature
    // (1.5 · 0.73 above the radius 1) and the surface folds; without the twist that part would be 0.26 and it would not
    // ([`ChainCarriage::closed_by_twist`], tested there). The refusal comes before the rows: with 7 or 2000 of them alike.
    for rows in [7, 200] {
        let op = sweep(
            vec![line(Vec3::ZERO, across_z(-120.0) * 1.5)],
            rounded_skew_quadrilateral(),
            [2, rows],
        );
        assert_eq!(fails(&base, op), CageError::SweepFolds, "{rows} rows");
    }
    // Turned by 60° it lies along the radius by at most 0.53 with the twist, 1.00 without it: a segment of 1.0 builds, which
    // the judgement of the carriage without its twist would have refused (1.0 · 1.00 reaches the radius).
    built(&base, strip_along_the_skew_loop(across_z(60.0), 1.0));
}

#[test]
fn a_corner_the_frame_is_not_turned_at_leaves_a_twist_that_closes_the_path_unsupported() {
    // Two half circles and a line back, the frame returned turned by half a turn about the tangent at the start, the corners
    // of the line at which the frame does not turn: the twist about the tangent of the line is no turn about the tangent
    // at the start, and the path is refused as no frame carries it along.
    let path = two_half_circles_and_a_line();
    let profile = line(Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.5));
    assert_eq!(
        fails(&Cage::new(), sweep(vec![profile], path, [2, 24])),
        CageError::PathUnsupported(Parameter::Path)
    );
}

#[test]
fn a_second_rail_that_takes_the_profile_through_its_plane_one_way_builds_and_both_ways_is_refused() {
    // A profile along x from (1, 0, 2) to (2, 0, 2), in the plane z = 2, carried along z for 2, with the marked point (1, 0, 2)
    // at its start. Where the rail point is P(s) + σ(s) (1, 0, 2), a scale about the path point P(s) = (0, 0, s) with no
    // turn, a point of the profile at x moves to (σ x, 0, s + 2 σ): along the normal z at the speed 1 + 2 σ′, the same
    // for all of them. The rail along z + r (1, 0, 2) per length of the path has σ′ = r: for r = 0.1 the speed is 1.2,
    // forward everywhere, and the sweep builds with the marked point on the rail.
    let profile = line(Vec3::new(1.0, 0.0, 2.0), Vec3::new(2.0, 0.0, 2.0));
    let path = line(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0));
    let mark = Vec3::new(1.0, 0.0, 2.0);
    let direction = |r: f64| Vec3::Z + mark * r;
    let with_rail = |rail: CurveChain, rows: u32| {
        CageOp::Sweep(SweepParameters {
            profiles: vec![profile.clone()],
            path: path.clone(),
            rail: Some(SweepRail { chain: rail, mark }),
            faces: [2, rows],
        })
    };
    let steady = line(mark, mark + direction(0.1) * 2.0);
    let cage = built(&Cage::new(), with_rail(steady.clone(), 4)).cage;
    let limit = limits(&cage);
    for row in 0..5 {
        assert!(
            distance_to(&steady, limit[row * 3]) < LINEAR_RESOLUTION,
            "the marked point of row {row}"
        );
    }
    // A rail that runs z + 0.1 (1, 0, 2) for the first half of the path and z − 0.9 (1, 0, 2) for the second: the speed 1.2
    // and then −0.8, forward and then backward through the plane, so that the surface folds at the middle of the
    // path. The two legs have the length of √1.45 per length of the path each, so the share of the path is the share of
    // the rail; σ = 1 + 0.1 s then 1.1 − 0.9 (s − 1), 0.2 at the end, above 0. The decision is on the motion, not on the
    // rows: with rows on both sides of the fold (4), with one at it (2) and with none between its sides (3).
    let corner = mark + direction(0.1);
    let folding = CurveChain::new(
        [(mark, corner), (corner, corner + direction(-0.9))]
            .map(|(from, to)| line_piece(from, to))
            .to_vec(),
        false,
    );
    for rows in [2, 3, 4] {
        assert_eq!(
            fails(&Cage::new(), with_rail(folding.clone(), rows)),
            CageError::SweepFolds,
            "{rows} rows"
        );
    }
    // Both ways at once, the speed −0.8 along the whole of a path of 1: the profile runs backwards through its plane and
    // the surface does not fold.
    let short = line(Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0));
    let backwards = CageOp::Sweep(SweepParameters {
        profiles: vec![profile.clone()],
        path: short,
        rail: Some(SweepRail {
            chain: line(mark, mark + direction(-0.9)),
            mark,
        }),
        faces: [2, 3],
    });
    built(&Cage::new(), backwards);
}

#[test]
fn a_second_rail_that_takes_the_marked_point_through_a_half_turn_in_the_plane_of_the_path_builds_with_it_on_the_rail() {
    // The path is the arc of radius 10 about the origin in z = 0 from (10, 0, 0) through 1.0 rad, the profile the segment
    // from (10, 0, 0) to (14, 0, 0) with its end as the marked point, and the rail the line from (6, 1, 0) to (4, 3, 0):
    // the offset of the carried marked point from the path point, 4 (cos t, sin t, 0), and that of the rail point from it
    // turn about z, and the angle from the first to the second grows from 2.90 to 3.46 and passes π at t = 0.13, so
    // that the smallest rotation in space has no axis there. The speed of the profile through its plane is below −0.15
    // along the whole path (by central differences of the exact rows), so that the surface does not fold, and the sweep
    // builds with the marked point on the rail at every row.
    let path = arc(Vec3::ZERO, Vec3::Z, 10.0, 0.0, 1.0);
    let profile = line(Vec3::new(10.0, 0.0, 0.0), Vec3::new(14.0, 0.0, 0.0));
    let rail = line(Vec3::new(6.0, 1.0, 0.0), Vec3::new(4.0, 3.0, 0.0));
    let op = CageOp::Sweep(SweepParameters {
        profiles: vec![profile],
        path,
        rail: Some(SweepRail {
            chain: rail.clone(),
            mark: Vec3::new(14.0, 0.0, 0.0),
        }),
        faces: [2, 8],
    });
    let limit = limits(&built(&Cage::new(), op).cage);
    for row in 0..9 {
        assert!(
            distance_to(&rail, limit[row * 3 + 2]) < LINEAR_RESOLUTION,
            "the marked point of row {row}"
        );
        assert!(
            limit[row * 3].z.abs() < LINEAR_RESOLUTION,
            "row {row} stays in the plane"
        );
    }
}

#[test]
fn rows_whose_marked_point_lies_exactly_against_the_rail_point_turn_by_a_half_turn_about_the_normal_of_the_plane() {
    // The path the arc of radius 10 about the origin from (10, 0, 0) through 1.2 rad and a rail the concentric arc of
    // radius 6: for the marked point (14, 0, 0) the offsets from the path point, 4 P̂ and −4 P̂ with P̂ the direction of the
    // path point, lie against each other at every row. In the plane z = 0 the turn is by π about z: a point q of the
    // profile goes to 2 P − q, turned with the path, so that the profile from (10, 0, 0) to (14, 3, 0) becomes the
    // segment from (10, 0, 0) to (6, −3, 0) at the start and turns about the origin with the path point. About an axis
    // across the offsets, as the turn between two directions against each other takes in space, it would lie at (6, 3, 0).
    let path = arc(Vec3::ZERO, Vec3::Z, 10.0, 0.0, 1.2);
    let rail = arc(Vec3::ZERO, Vec3::Z, 6.0, 0.0, 1.2);
    let profile = line(Vec3::new(10.0, 0.0, 0.0), Vec3::new(14.0, 3.0, 0.0));
    let op = CageOp::Sweep(SweepParameters {
        profiles: vec![profile],
        path,
        rail: Some(SweepRail {
            chain: rail,
            mark: Vec3::new(14.0, 0.0, 0.0),
        }),
        faces: [2, 4],
    });
    let limit = limits(&built(&Cage::new(), op).cage);
    for row in 0..5 {
        let turn = Transform::from_rotation(Vec3::Z, 1.2 * row as f64 / 4.0);
        for (j, u) in [0.0, 0.5, 1.0].into_iter().enumerate() {
            let q = Vec3::new(10.0 + 4.0 * u, 3.0 * u, 0.0);
            let expected = turn.apply_point(Vec3::new(20.0, 0.0, 0.0) - q);
            assert!(
                limit[row * 3 + j].dist(expected) < LINEAR_RESOLUTION,
                "row {row}, point {j}: {:?} against {expected:?}",
                limit[row * 3 + j]
            );
        }
    }
}
