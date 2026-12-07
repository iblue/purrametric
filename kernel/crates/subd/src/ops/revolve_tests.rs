//! Tests of the tool Revolve.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_geometry::{CurveChain, Line};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, cos, sin};

use crate::curve_test_support::{
    arc, built, circle, farthest_from, limits, line, line_piece, radius_of, sharp_edge_points,
};
use crate::error::{CageError, Parameter};
use crate::ops_test_support::{fails, snapshot};
use crate::sharpness::Sharpness;
use crate::{Cage, CageOp, RevolveParameters, SymmetryClass};

fn axis() -> Line {
    Line::new(Vec3::ZERO, Vec3::Z)
}

fn revolve(curves: Vec<CurveChain>, angle: f64, faces: [u32; 2]) -> CageOp {
    CageOp::Revolve(RevolveParameters {
        curves,
        axis: axis(),
        angle,
        faces,
    })
}

/// The Euler characteristic of the cage: V − E + F.
fn characteristic(cage: &Cage) -> i64 {
    cage.vertex_count() as i64 - cage.edge_count() as i64 + cage.face_count() as i64
}

/// The half circle of radius `r` in the plane y = 0 from the south pole to the north pole through +x.
fn half_circle(r: f64) -> CurveChain {
    arc(Vec3::ZERO, -Vec3::Y, r, -FRAC_PI_2, FRAC_PI_2)
}

#[test]
fn a_half_circle_turned_a_full_turn_is_a_sphere_whose_limit_points_lie_on_it() {
    let (m, n) = (8_u32, 12_u32);
    let applied = built(&Cage::new(), revolve(vec![half_circle(5.0)], TAU, [m, n]));
    let cage = &applied.cage;
    // Two poles and 7 rings of 12 vertices; a fan of 12 triangles at each pole and 6 bands of 12 quads.
    assert_eq!(cage.vertex_count(), 2 + 7 * 12);
    assert_eq!(cage.face_count(), 2 * 12 + 6 * 12);
    assert_eq!(characteristic(cage), 2, "a sphere");
    assert!(cage.signed_volume() > 0.0, "a closed result faces outward");
    for limit in limits(cage) {
        assert!((limit.length() - 5.0).abs() < LINEAR_RESOLUTION, "{limit:?}");
    }
    let poles: Vec<_> = cage
        .vertices()
        .filter(|(_, v)| radius_of(v.position()) < 1e-9)
        .collect();
    assert_eq!(poles.len(), 2);
    assert!(
        poles.iter().all(|(_, v)| !v.is_corner()),
        "the chain meets the axis at a right angle: smooth poles"
    );
}

#[test]
fn the_rings_of_a_surface_of_revolution_are_circles_of_the_radius_rule() {
    // A straight chain parallel to the axis at radius 4: a cylinder.
    let wall = line(Vec3::new(4.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 6.0));
    let applied = built(&Cage::new(), revolve(vec![wall], TAU, [3, 10]));
    let cage = &applied.cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (10 * 4, 10 * 3));
    let ring_radius = 4.0 * 6.0 / (4.0 + 2.0 * cos(TAU / 10.0));
    for (_, v) in cage.vertices() {
        assert!((radius_of(v.position()) - ring_radius).abs() < 1e-8);
    }
    for (k, limit) in limits(cage).iter().enumerate() {
        assert!((radius_of(*limit) - 4.0).abs() < LINEAR_RESOLUTION);
        // Row 0 is the chain itself, then turned by one step each.
        let (row, column) = (k / 4, k % 4);
        assert!((limit.z - 2.0 * column as f64).abs() < LINEAR_RESOLUTION);
        let angle = TAU * row as f64 / 10.0;
        assert!(limit.dist(Vec3::new(4.0 * cos(angle), 4.0 * sin(angle), limit.z)) < LINEAR_RESOLUTION);
    }
}

#[test]
fn a_line_to_the_axis_is_a_cone_with_a_corner_tip() {
    let slant = line(Vec3::new(3.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 4.0));
    let applied = built(&Cage::new(), revolve(vec![slant], TAU, [2, 9]));
    let cage = &applied.cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (9 * 2 + 1, 9 * 2));
    let tip = cage
        .vertices()
        .find(|(_, v)| radius_of(v.position()) < 1e-9)
        .expect("the tip");
    assert!(tip.1.is_corner(), "the line meets the axis at a slant: a corner");
    assert!(tip.1.position().dist(Vec3::new(0.0, 0.0, 4.0)) < 1e-9);
    assert_eq!(characteristic(cage), 1, "a disc: the open base is a boundary");
}

#[test]
fn a_closed_circle_turned_is_a_torus_that_faces_outward() {
    let tube = circle(Vec3::new(10.0, 0.0, 0.0), Vec3::Y, 2.0);
    let applied = built(&Cage::new(), revolve(vec![tube], TAU, [8, 12]));
    let cage = &applied.cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (8 * 12, 8 * 12));
    assert_eq!(characteristic(cage), 0, "a torus");
    assert!(cage.signed_volume() > 0.0);
    for limit in limits(cage) {
        let to_core = Vec3::new(limit.x, limit.y, 0.0).normalized().expect("off the axis") * 10.0;
        assert!((limit.dist(to_core) - 2.0).abs() < LINEAR_RESOLUTION, "{limit:?}");
    }
}

#[test]
fn a_partial_turn_leaves_boundaries_and_its_rings_are_turned_in_equal_steps() {
    let wall = line(Vec3::new(4.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 2.0));
    let cage = built(&Cage::new(), revolve(vec![wall.clone()], FRAC_PI_2, [2, 3])).cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (4 * 3, 3 * 2));
    let limit = limits(&cage);
    for row in 0..4 {
        for column in 0..3 {
            let angle = FRAC_PI_2 * row as f64 / 3.0;
            let want = Vec3::new(4.0 * cos(angle), 4.0 * sin(angle), column as f64);
            assert!(limit[row * 3 + column].dist(want) < LINEAR_RESOLUTION);
        }
    }
    // A negative angle turns the other way.
    let backwards = built(&Cage::new(), revolve(vec![wall], -FRAC_PI_2, [2, 3])).cage;
    let last = limits(&backwards)[3 * 3];
    assert!(last.dist(Vec3::new(0.0, -4.0, 0.0)) < LINEAR_RESOLUTION);
}

#[test]
fn a_partial_turn_of_an_arc_to_the_axis_has_a_pole_with_an_open_fan() {
    let applied = built(&Cage::new(), revolve(vec![half_circle(5.0)], PI, [4, 6]));
    let cage = &applied.cage;
    assert_eq!(cage.vertex_count(), 2 + 3 * 7);
    for limit in limits(cage) {
        assert!((limit.length() - 5.0).abs() < LINEAR_RESOLUTION);
    }
    // The boundary of the half sphere is the two meridians; the surface passes through the equator at both ends.
    let points = sharp_edge_points(cage);
    assert!(!points.is_empty());
    let target = half_circle(5.0);
    let other = target.transformed(&pm_numerics::Transform::from_rotation(Vec3::Z, PI));
    let sag = farthest_from(&points, &[target, other]);
    // The spline through 5 samples of a half circle of radius 5 departs from it by a thousandth of the radius.
    assert!(sag < 7.0e-3 && sag > 1.0e-4, "{sag}");
}

#[test]
fn a_kink_of_the_chain_is_creased_along_the_ring() {
    // Out along the base to the radius 5, then up the wall: a corner in the half plane.
    let step = CurveChain::new(
        vec![
            line_piece(Vec3::new(3.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0)),
            line_piece(Vec3::new(5.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 2.0)),
        ],
        false,
    );
    let cage = built(&Cage::new(), revolve(vec![step], TAU, [4, 8])).cage;
    let creases = cage.edges().filter(|(_, e)| e.sharpness() == Sharpness::Crease).count();
    assert_eq!(creases, 8, "the ring at the kink: one crease per face around");
}

#[test]
fn several_chains_make_one_component_each_and_the_result_is_deterministic() {
    let chains = vec![
        line(Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 3.0)),
        line(Vec3::new(5.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 3.0)),
    ];
    let a = built(&Cage::new(), revolve(chains.clone(), TAU, [3, 6]));
    let b = built(&Cage::new(), revolve(chains, TAU, [3, 6]));
    assert_eq!(a.cage.topology().component_count(), 2);
    assert_eq!(snapshot(&a.cage), snapshot(&b.cage));
}

#[test]
fn it_adds_a_component_and_names_no_element_for_a_symmetry() {
    let op = revolve(
        vec![line(Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 1.0))],
        TAU,
        [1, 4],
    );
    assert_eq!(op.symmetry_class(), SymmetryClass::Carried);
    assert!(op.elements().is_empty());
}

#[test]
fn what_cannot_be_built_is_refused_with_its_parameter() {
    let base = Cage::new();
    let wall = line(Vec3::new(4.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 6.0));
    assert_eq!(
        fails(&base, revolve(Vec::new(), TAU, [2, 6])),
        CageError::EmptySelection
    );
    assert_eq!(
        fails(&base, revolve(vec![wall.clone()], f64::NAN, [2, 6])),
        CageError::NotFinite(Parameter::Angle)
    );
    assert_eq!(
        fails(&base, revolve(vec![wall.clone()], 0.0, [2, 6])),
        CageError::ValueOutOfRange(Parameter::Angle)
    );
    assert_eq!(
        fails(&base, revolve(vec![wall.clone()], TAU + 0.1, [2, 6])),
        CageError::ValueOutOfRange(Parameter::Angle)
    );
    assert_eq!(
        fails(&base, revolve(vec![wall.clone()], TAU, [2, 2])),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    assert_eq!(
        fails(&base, revolve(vec![wall.clone()], 1.0, [2, 0])),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    assert_eq!(
        fails(&base, revolve(vec![wall.clone()], TAU, [0, 6])),
        CageError::CountOutOfRange(Parameter::Profiles)
    );
    // A line through the axis crosses it.
    let crossing = line(Vec3::new(-3.0, 0.0, 0.0), Vec3::new(3.0, 0.0, 0.0));
    assert_eq!(
        fails(&base, revolve(vec![crossing], TAU, [4, 6])),
        CageError::CrossesAxis
    );
    // A line along the axis touches it everywhere.
    let along = line(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 3.0));
    assert_eq!(fails(&base, revolve(vec![along], TAU, [4, 6])), CageError::CrossesAxis);
    // A circle through the axis touches it at a sample inside the chain.
    let touching = circle(Vec3::new(2.0, 0.0, 0.0), Vec3::Y, 2.0);
    assert_eq!(
        fails(&base, revolve(vec![touching], TAU, [8, 6])),
        CageError::CrossesAxis
    );
    // The tip of a cone with more faces than a vertex can have.
    let cone = line(Vec3::new(3.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 4.0));
    assert_eq!(
        fails(&base, revolve(vec![cone], TAU, [2, 40])),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    let _ = line_piece(Vec3::ZERO, Vec3::X);
}
