//! Tests of the tool Sweep.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
use std::sync::Arc;

use pm_geometry::{
    ChainPiece, Circle, Curve, CurveChain, CurveEval, Frame, KnotVector, Line, NurbsCurve, SurfaceCurve,
};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};

use crate::curve_test_support::{
    arc, built, circle, corner, distance_to, frame_at, limits, line, line_piece, radius_of,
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
    // A rational NURBS curve has no frame to carry a profile.
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots");
    let points = vec![Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0), Vec3::new(2.0, 0.0, 2.0)];
    let rational = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, vec![1.0, w, 1.0]).expect("a curve"),
    ));
    let bent = CurveChain::new(vec![ChainPiece::new(rational, 0.0, 1.0, false)], false);
    assert_eq!(
        fails(&base, sweep(vec![profile.clone()], bent, [2, 3])),
        CageError::PathUnsupported(Parameter::Path)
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
