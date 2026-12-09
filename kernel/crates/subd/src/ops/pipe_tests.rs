//! Tests of the tool Pipe.

use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use pm_geometry::{ChainPiece, Curve, CurveChain, Frame, SurfaceCurve};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};

use crate::curve_test_support::{
    arc, assert_same_cage_within, built, circle, corner, distance_to, limits, line, line_piece,
    quarter_rational_and_circle,
};
use crate::error::{CageError, Parameter};
use crate::ops_test_support::{fails, snapshot};
use crate::sharpness::Sharpness;
use crate::{Cage, CageOp, PipeEnd, PipeParameters, SymmetryClass};

fn pipe(path: CurveChain, radius: f64, faces: [u32; 2], ends: [PipeEnd; 2], cap_rings: u32) -> CageOp {
    CageOp::Pipe(PipeParameters {
        path,
        radius,
        faces,
        ends,
        cap_rings,
    })
}

const OPEN: [PipeEnd; 2] = [PipeEnd::Open, PipeEnd::Open];

/// The Euler characteristic of the cage: V − E + F.
fn characteristic(cage: &Cage) -> i64 {
    cage.vertex_count() as i64 - cage.edge_count() as i64 + cage.face_count() as i64
}

fn creases(cage: &Cage) -> usize {
    cage.edges().filter(|(_, e)| e.sharpness() == Sharpness::Crease).count()
}

fn straight() -> CurveChain {
    line(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 2.0, 13.0))
}

#[test]
fn a_straight_pipe_has_its_rings_at_the_radius_from_the_path() {
    let applied = built(&Cage::new(), pipe(straight(), 2.0, [8, 5], OPEN, 1));
    let cage = &applied.cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (6 * 8, 5 * 8));
    assert_eq!(applied.selection.faces.len(), 40);
    let path = straight();
    for (k, limit) in limits(cage).iter().enumerate() {
        assert!((distance_to(&path, *limit) - 2.0).abs() < LINEAR_RESOLUTION);
        assert!(
            (limit.z - (3.0 + 2.0 * (k / 8) as f64)).abs() < LINEAR_RESOLUTION,
            "the rings are across the path"
        );
    }
    for (_, face) in cage.faces() {
        let corners: Vec<Vec3> = face.corners().iter().map(|&v| cage.vertex(v).position()).collect();
        let middle = Vec3::centroid(corners.iter().copied());
        let outward = Vec3::new(middle.x - 1.0, middle.y - 2.0, 0.0);
        assert!(Vec3::area_vector(corners).dot(outward) > 0.0, "the faces face outward");
    }
}

#[test]
fn a_pipe_along_an_arc_in_a_plane_keeps_its_radius() {
    let path = arc(Vec3::ZERO, Vec3::Z, 8.0, 0.0, FRAC_PI_2 * 3.0);
    let cage = built(&Cage::new(), pipe(path.clone(), 1.5, [10, 12], OPEN, 1)).cage;
    for limit in limits(&cage) {
        assert!((distance_to(&path, limit) - 1.5).abs() < LINEAR_RESOLUTION, "{limit:?}");
    }
}

#[test]
fn a_pipe_along_a_helix_keeps_its_radius() {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let helix = Curve::Surface(Arc::new(SurfaceCurve::helix(&frame, 4.0, 6.0, 2.5, true, 0.0)));
    let path = CurveChain::new(vec![ChainPiece::new(helix, 0.0, 1.0, false)], false);
    let cage = built(&Cage::new(), pipe(path.clone(), 0.5, [6, 50], OPEN, 1)).cage;
    for limit in limits(&cage) {
        assert!((distance_to(&path, limit) - 0.5).abs() < LINEAR_RESOLUTION, "{limit:?}");
    }
}

#[test]
fn flat_ends_close_the_pipe_with_discs_in_the_planes_of_the_end_rings() {
    let both = [PipeEnd::Flat, PipeEnd::Flat];
    let cage = built(&Cage::new(), pipe(straight(), 2.0, [8, 5], both, 1)).cage;
    // The tube of 6 rings of 8, and at each end a grid of 2 × 2 with a ring of 8 faces around it.
    assert_eq!(cage.face_count(), 5 * 8 + 2 * (4 + 8));
    assert_eq!(characteristic(&cage), 2, "a ball");
    assert!(cage.signed_volume() > 0.0);
    assert_eq!(creases(&cage), 16, "the two rims");
    let limit = limits(&cage);
    for point in limit.iter().skip(6 * 8) {
        let on_start = (point.z - 3.0).abs() < LINEAR_RESOLUTION;
        let on_end = (point.z - 13.0).abs() < LINEAR_RESOLUTION;
        assert!(
            on_start || on_end,
            "a vertex of a cap lies in the plane of an end ring: {:?}",
            point
        );
    }
}

#[test]
fn flat_and_round_ends_close_a_pipe_of_an_odd_count_of_faces_around() {
    // A pipe of 7 faces around: a grid of 1 × 2 and two rings of 7 at each end, the one triangle of the first ring
    // included; the rim of every end is a ring of the tube.
    let cap_faces = 2 + 2 * 7;
    for (end, rims) in [(PipeEnd::Flat, 14), (PipeEnd::Round, 0)] {
        let cage = built(&Cage::new(), pipe(straight(), 2.0, [7, 4], [end, end], 2)).cage;
        assert_eq!(cage.face_count(), 4 * 7 + 2 * cap_faces, "{end:?}");
        assert_eq!(characteristic(&cage), 2, "{end:?}: a ball");
        assert!(cage.signed_volume() > 0.0, "{end:?}: faces outward");
        assert_eq!(creases(&cage), rims, "{end:?}");
    }
    // The smallest ring has a triangle for its middle.
    let cage = built(
        &Cage::new(),
        pipe(straight(), 2.0, [3, 2], [PipeEnd::Flat, PipeEnd::Open], 1),
    )
    .cage;
    assert_eq!(cage.face_count(), 2 * 3 + (1 + 3));
    assert_eq!(characteristic(&cage), 1, "a disc: one end is open");
}

#[test]
fn round_ends_close_the_pipe_with_hemispheres() {
    let both = [PipeEnd::Round, PipeEnd::Round];
    let cage = built(&Cage::new(), pipe(straight(), 2.0, [8, 4], both, 2)).cage;
    assert_eq!(characteristic(&cage), 2);
    assert!(cage.signed_volume() > 0.0);
    assert_eq!(creases(&cage), 0, "a round end is smooth against the tube");
    let limit = limits(&cage);
    for point in limit.iter().skip(5 * 8) {
        let from_start = point.dist(Vec3::new(1.0, 2.0, 3.0));
        let from_end = point.dist(Vec3::new(1.0, 2.0, 13.0));
        assert!(
            (from_start - 2.0).abs() < LINEAR_RESOLUTION || (from_end - 2.0).abs() < LINEAR_RESOLUTION,
            "a vertex of a cap lies on a sphere of the radius about its end: {:?}",
            point
        );
    }
}

#[test]
fn the_ends_are_closed_independently() {
    let cage = built(
        &Cage::new(),
        pipe(straight(), 2.0, [8, 3], [PipeEnd::Open, PipeEnd::Round], 1),
    )
    .cage;
    assert_eq!(characteristic(&cage), 1, "a disc: one open end");
    assert_eq!(cage.topology().boundary_chains().len(), 1);
}

#[test]
fn a_closed_path_makes_a_torus_and_ignores_its_ends() {
    let path = circle(Vec3::ZERO, Vec3::Z, 7.0);
    let ends = [PipeEnd::Flat, PipeEnd::Round];
    let cage = built(&Cage::new(), pipe(path.clone(), 1.0, [6, 16], ends, 1)).cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (6 * 16, 6 * 16));
    assert_eq!(characteristic(&cage), 0);
    assert!(cage.signed_volume() > 0.0);
    for limit in limits(&cage) {
        assert!((distance_to(&path, limit) - 1.0).abs() < LINEAR_RESOLUTION);
    }
}

#[test]
fn a_corner_of_the_path_is_a_mitred_ring_on_both_cylinders_with_a_crease() {
    // Along x for 5, then along y for 5: the ring at the corner lies in the plane that bisects the legs, on both cylinders.
    let cage = built(&Cage::new(), pipe(corner(5.0), 1.0, [8, 6], OPEN, 1)).cage;
    assert_eq!(creases(&cage), 8, "the ring at the corner is creased");
    let limit = limits(&cage);
    let (first, second) = (
        line(Vec3::new(-50.0, 0.0, 0.0), Vec3::new(50.0, 0.0, 0.0)),
        line(Vec3::new(5.0, -50.0, 0.0), Vec3::new(5.0, 50.0, 0.0)),
    );
    for (k, point) in limit.iter().enumerate() {
        let row = k / 8;
        if row == 3 {
            assert!(
                distance_to(&first, *point) - 1.0 < LINEAR_RESOLUTION
                    && (distance_to(&first, *point) - 1.0).abs() < LINEAR_RESOLUTION
            );
            assert!(
                (distance_to(&second, *point) - 1.0).abs() < LINEAR_RESOLUTION,
                "the corner ring is on both cylinders"
            );
            assert!(
                (point.x + point.y - 5.0).abs() < LINEAR_RESOLUTION,
                "in the plane that bisects the legs"
            );
        } else if row < 3 {
            assert!((distance_to(&first, *point) - 1.0).abs() < LINEAR_RESOLUTION);
        } else {
            assert!((distance_to(&second, *point) - 1.0).abs() < LINEAR_RESOLUTION);
        }
    }
}

#[test]
fn a_closed_path_with_corners_makes_a_closed_mitred_pipe() {
    let square = CurveChain::new(
        vec![
            line_piece(Vec3::ZERO, Vec3::new(6.0, 0.0, 0.0)),
            line_piece(Vec3::new(6.0, 0.0, 0.0), Vec3::new(6.0, 6.0, 0.0)),
            line_piece(Vec3::new(6.0, 6.0, 0.0), Vec3::new(0.0, 6.0, 0.0)),
            line_piece(Vec3::new(0.0, 6.0, 0.0), Vec3::ZERO),
        ],
        true,
    );
    let cage = built(&Cage::new(), pipe(square, 1.0, [8, 12], OPEN, 1)).cage;
    assert_eq!(characteristic(&cage), 0, "a torus");
    assert!(cage.signed_volume() > 0.0);
    assert_eq!(creases(&cage), 4 * 8, "four corner rings");
}

#[test]
fn a_path_that_runs_back_at_a_corner_cannot_be_mitred() {
    let back = CurveChain::new(
        vec![
            line_piece(Vec3::ZERO, Vec3::new(4.0, 0.0, 0.0)),
            line_piece(Vec3::new(4.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
        ],
        false,
    );
    assert_eq!(
        fails(&Cage::new(), pipe(back, 0.5, [6, 4], OPEN, 1)),
        CageError::PathUnsupported(Parameter::Path)
    );
}

#[test]
fn it_adds_a_component_and_names_no_element_for_a_symmetry() {
    let op = pipe(straight(), 1.0, [4, 2], OPEN, 1);
    assert_eq!(op.symmetry_class(), SymmetryClass::Carried);
    assert!(op.elements().is_empty());
    let a = built(&Cage::new(), op.clone());
    let b = built(&Cage::new(), op);
    assert_eq!(snapshot(&a.cage), snapshot(&b.cage), "deterministic");
}

#[test]
fn what_cannot_be_built_is_refused_with_its_parameter() {
    let base = Cage::new();
    let flat = [PipeEnd::Flat, PipeEnd::Open];
    for radius in [0.0, -1.0, f64::NAN, LINEAR_RESOLUTION / 2.0] {
        assert_eq!(
            fails(&base, pipe(straight(), radius, [8, 3], OPEN, 1)),
            CageError::SizeNotPositive(Parameter::Radius)
        );
    }
    assert_eq!(
        fails(&base, pipe(straight(), 1.0, [2, 3], OPEN, 1)),
        CageError::CountOutOfRange(Parameter::FacesAround)
    );
    assert_eq!(
        fails(&base, pipe(straight(), 1.0, [8, 0], OPEN, 1)),
        CageError::CountOutOfRange(Parameter::Path)
    );
    assert_eq!(
        fails(&base, pipe(straight(), 1.0, [8, 3], flat, 0)),
        CageError::CountOutOfRange(Parameter::Rings)
    );
    let tiny = line(Vec3::ZERO, Vec3::new(0.0, 0.0, 3.0 * LINEAR_RESOLUTION));
    assert_eq!(
        fails(&base, pipe(tiny, 1.0, [8, 3], OPEN, 1)),
        CageError::CurveTooShort(Parameter::Path)
    );
}

#[test]
fn a_rational_path_carries_the_ring_as_the_circle_it_is() {
    // The quarter circle as a rational quadratic, which has its higher derivatives in closed form, against the same
    // quarter as a circle: the same cage, its rings at the same shares of the length, on the rational curve found by a
    // search within the linear resolution.
    let (rational, circle) = quarter_rational_and_circle();
    let along_rational = built(&Cage::new(), pipe(rational, 0.5, [8, 3], OPEN, 1));
    let along_circle = built(&Cage::new(), pipe(circle, 0.5, [8, 3], OPEN, 1));
    assert_same_cage_within(&along_rational.cage, &along_circle.cage, LINEAR_RESOLUTION);
}
