//! Tests of the tool Extrude Curves.

use std::f64::consts::TAU;

use pm_geometry::CurveChain;
use pm_numerics::{LINEAR_RESOLUTION, Vec3, cos};

use crate::curve_test_support::{
    arc, built, circle, corner, ellipse, farthest_from, limits, line, line_piece, line_then_arc, sharp_edge_points,
    spline,
};
use crate::error::{CageError, Parameter};
use crate::fit::fit_chain;
use crate::ops_test_support::{fails, snapshot};
use crate::sharpness::Sharpness;
use crate::{Cage, CageOp, ExtrudeCurvesParameters, NoGeometry, SymmetryClass};

fn extrude(curves: Vec<CurveChain>, direction: Vec3, distance: f64, faces: [u32; 2]) -> CageOp {
    CageOp::ExtrudeCurves(ExtrudeCurvesParameters {
        curves,
        direction,
        distance,
        faces,
    })
}

/// The position of the vertex of row `row` and column `column` of the first strip of a cage made by one operation.
fn at(cage: &Cage, columns: usize, row: usize, column: usize) -> Vec3 {
    let number = (row * columns + column + 1) as u32;
    cage.vertex(cage.vertex_by_number(number).expect("a vertex")).position()
}

/// The number of edges of a cage that are creases.
fn creases(cage: &Cage) -> usize {
    cage.edges().filter(|(_, e)| e.sharpness() == Sharpness::Crease).count()
}

#[test]
fn a_line_extruded_is_a_plane_of_equal_rows() {
    let chain = line(Vec3::new(1.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0));
    let applied = built(&Cage::new(), extrude(vec![chain], Vec3::Z, 3.0, [4, 3]));
    let cage = &applied.cage;
    assert_eq!(
        (cage.vertex_count(), cage.face_count(), cage.edge_count()),
        (5 * 4, 12, 4 * 4 + 5 * 3)
    );
    assert_eq!(applied.created.faces.len(), 12);
    assert_eq!(applied.selection.faces.len(), 12, "the faces are selected");
    assert_eq!(creases(cage), 0, "no kink, no crease: the boundary is a boundary");
    for row in 0..4 {
        for column in 0..5 {
            let want = Vec3::new(1.0 + column as f64, 0.0, row as f64);
            assert!(at(cage, 5, row, column).dist(want) < 1e-9, "{row} {column}");
        }
    }
    assert!(
        limits(cage)
            .iter()
            .zip(&cage.positions())
            .all(|(l, p)| l.dist(*p) < 1e-9),
        "a plane is its own limit"
    );
}

#[test]
fn the_faces_face_along_the_curve_crossed_with_the_direction() {
    // Along x, extruded along z: x × z = −y.
    let chain = line(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0));
    let cage = built(&Cage::new(), extrude(vec![chain.clone()], Vec3::Z, 1.0, [2, 1])).cage;
    let (_, face) = cage.faces().next().expect("a face");
    let corners: Vec<Vec3> = face.corners().iter().map(|&v| cage.vertex(v).position()).collect();
    assert!(Vec3::area_vector(corners).dot(-Vec3::Y) > 0.0);
    // A negative distance runs the other way and reverses the faces.
    let cage = built(&Cage::new(), extrude(vec![chain], Vec3::Z, -1.0, [2, 1])).cage;
    let (_, face) = cage.faces().next().expect("a face");
    let corners: Vec<Vec3> = face.corners().iter().map(|&v| cage.vertex(v).position()).collect();
    assert!(Vec3::area_vector(corners).dot(Vec3::Y) > 0.0);
}

#[test]
fn a_circle_extruded_is_a_tube_whose_limit_points_lie_on_the_cylinder() {
    let (m, n) = (16_u32, 3_u32);
    let applied = built(
        &Cage::new(),
        extrude(vec![circle(Vec3::ZERO, Vec3::Z, 10.0)], Vec3::Z, 6.0, [m, n]),
    );
    let cage = &applied.cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (16 * 4, 16 * 3));
    let limit = limits(cage);
    for row in 0..=3 {
        for column in 0..16 {
            let index = row * 16 + column;
            let l = limit[index];
            assert!(
                (Vec3::new(l.x, l.y, 0.0).length() - 10.0).abs() < LINEAR_RESOLUTION,
                "radius at {row} {column}"
            );
            assert!(
                (l.z - 2.0 * row as f64).abs() < LINEAR_RESOLUTION,
                "height at {row} {column}"
            );
        }
    }
    let radius = 10.0 * 6.0 / (4.0 + 2.0 * cos(TAU / 16.0));
    for column in 0..16 {
        let p = at(cage, 16, 0, column);
        assert!(
            (Vec3::new(p.x, p.y, 0.0).length() - radius).abs() < 1e-7,
            "the radius rule"
        );
    }
    // Faces point outward for a circle counter-clockwise about the direction of the extrusion.
    for (_, face) in cage.faces() {
        let corners: Vec<Vec3> = face.corners().iter().map(|&v| cage.vertex(v).position()).collect();
        let middle = Vec3::centroid(corners.iter().copied());
        assert!(Vec3::area_vector(corners).dot(Vec3::new(middle.x, middle.y, 0.0)) > 0.0);
    }
}

#[test]
fn the_boundary_curves_of_a_tube_pass_close_to_the_circle_and_its_copy() {
    let chain = circle(Vec3::ZERO, Vec3::Z, 10.0);
    let top = circle(Vec3::new(0.0, 0.0, 6.0), Vec3::Z, 10.0);
    let cage = built(&Cage::new(), extrude(vec![chain.clone()], Vec3::Z, 6.0, [16, 3])).cage;
    let points = sharp_edge_points(&cage);
    assert!(points.len() >= 2 * 100, "the two rings are sharp edges");
    let sag = farthest_from(&points, &[chain, top]);
    // The cubic spline through 16 samples of a circle of radius 10 lies inside it by at most 7 · 10⁻⁴.
    assert!(sag < 7.0e-4, "{sag}");
    assert!(sag > 1.0e-5, "the spline is not the circle: {sag}");
}

#[test]
fn an_ellipse_and_a_spline_are_passed_through_at_their_samples() {
    let ellipse = ellipse(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 1.0, 1.0), 6.0, 2.0);
    let curve = spline(&[
        Vec3::ZERO,
        Vec3::new(2.0, 1.0, 0.0),
        Vec3::new(4.0, -1.0, 1.0),
        Vec3::new(7.0, 0.5, 2.0),
    ]);
    for (chain, m) in [(ellipse, 12_u32), (curve, 9)] {
        let fitted = fit_chain(&chain, m, Parameter::Profiles).expect("fit");
        let direction = Vec3::new(0.0, 1.0, 1.0);
        let cage = built(&Cage::new(), extrude(vec![chain], direction, 2.0, [m, 2])).cage;
        let limit = limits(&cage);
        let columns = fitted.samples.len();
        for (column, sample) in fitted.samples.iter().enumerate() {
            let unit = direction.normalized().expect("a direction");
            assert!(limit[column].dist(sample.point) < LINEAR_RESOLUTION);
            assert!(limit[2 * columns + column].dist(sample.point + unit * 2.0) < LINEAR_RESOLUTION);
        }
    }
}

#[test]
fn a_kink_is_a_vertex_with_creased_edges_along_the_extrusion() {
    let chain = corner(3.0);
    let applied = built(&Cage::new(), extrude(vec![chain.clone()], Vec3::Z, 2.0, [6, 2]));
    let cage = &applied.cage;
    // 2 runs of 3 faces: a kink at column 3, whose 2 edges along the extrusion are creases.
    assert_eq!(creases(cage), 2);
    let kink = cage.vertex_by_number(4).expect("the kink in row 0");
    assert!(
        cage.vertex(kink).position().dist(Vec3::new(3.0, 0.0, 0.0)) < 1e-12,
        "the kink is a cage vertex"
    );
    let top = corner(3.0).transformed(&pm_numerics::Transform::from_translation(Vec3::new(0.0, 0.0, 2.0)));
    let side = |x: f64, y: f64| line(Vec3::new(x, y, 0.0), Vec3::new(x, y, 2.0));
    let targets = [chain, top, side(0.0, 0.0), side(3.0, 0.0), side(3.0, 3.0)];
    let points = sharp_edge_points(cage);
    assert!(
        farthest_from(&points, &targets) < LINEAR_RESOLUTION,
        "straight runs are passed through exactly"
    );
}

#[test]
fn a_tangent_joint_is_no_crease() {
    let cage = built(
        &Cage::new(),
        extrude(vec![line_then_arc(4.0, 2.0)], Vec3::Z, 1.0, [10, 2]),
    )
    .cage;
    assert_eq!(creases(&cage), 0);
}

#[test]
fn a_closed_chain_with_corners_has_a_crease_per_corner_and_row() {
    let square = CurveChain::new(
        vec![
            line_piece(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0)),
            line_piece(Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 2.0, 0.0)),
            line_piece(Vec3::new(2.0, 2.0, 0.0), Vec3::new(0.0, 2.0, 0.0)),
            line_piece(Vec3::new(0.0, 2.0, 0.0), Vec3::ZERO),
        ],
        true,
    );
    let applied = built(&Cage::new(), extrude(vec![square], Vec3::Z, 1.0, [8, 3]));
    assert_eq!(creases(&applied.cage), 4 * 3, "four corners, three rows of faces");
    assert_eq!(applied.cage.vertex_count(), 8 * 4);
}

#[test]
fn several_chains_make_one_component_each() {
    let a = arc(Vec3::ZERO, Vec3::Z, 2.0, 0.0, 1.5);
    let b = line(Vec3::new(10.0, 0.0, 0.0), Vec3::new(14.0, 0.0, 0.0));
    let applied = built(&Cage::new(), extrude(vec![a, b], Vec3::Z, 1.0, [4, 2]));
    assert_eq!(applied.cage.topology().component_count(), 2);
    assert_eq!(applied.cage.face_count(), 16);
}

#[test]
fn the_strips_are_added_to_a_cage_that_has_components() {
    let first = built(
        &Cage::new(),
        extrude(vec![line(Vec3::ZERO, Vec3::X)], Vec3::Z, 1.0, [1, 1]),
    )
    .cage;
    let second = built(
        &first,
        extrude(
            vec![line(Vec3::new(5.0, 0.0, 0.0), Vec3::new(6.0, 0.0, 0.0))],
            Vec3::Z,
            1.0,
            [1, 1],
        ),
    );
    assert_eq!(second.cage.face_count(), 2);
    assert_eq!(second.created.faces.len(), 1);
    assert_eq!(second.cage.topology().component_count(), 2);
}

#[test]
fn the_operation_is_deterministic_and_leaves_its_input_alone() {
    let base = Cage::new();
    let before = snapshot(&base);
    let op = extrude(
        vec![ellipse(Vec3::ZERO, Vec3::Z, 5.0, 3.0)],
        Vec3::new(1.0, 0.0, 1.0),
        2.0,
        [11, 2],
    );
    let a = built(&base, op.clone());
    let b = built(&base, op);
    assert_eq!(snapshot(&a.cage), snapshot(&b.cage));
    assert_eq!(snapshot(&base), before);
}

#[test]
fn it_adds_a_component_and_names_no_element_for_a_symmetry() {
    let op = extrude(vec![line(Vec3::ZERO, Vec3::X)], Vec3::Z, 1.0, [1, 1]);
    assert_eq!(op.symmetry_class(), SymmetryClass::Carried);
    assert!(op.elements().is_empty());
}

#[test]
fn what_cannot_be_built_is_refused_with_its_parameter() {
    let chain = line(Vec3::ZERO, Vec3::new(4.0, 0.0, 0.0));
    let base = Cage::new();
    let with =
        |direction: Vec3, distance: f64, faces: [u32; 2]| extrude(vec![chain.clone()], direction, distance, faces);
    assert_eq!(
        fails(&base, extrude(Vec::new(), Vec3::Z, 1.0, [2, 2])),
        CageError::EmptySelection
    );
    assert_eq!(fails(&base, with(Vec3::ZERO, 1.0, [2, 2])), CageError::ZeroDirection);
    assert_eq!(
        fails(&base, with(Vec3::new(f64::NAN, 0.0, 1.0), 1.0, [2, 2])),
        CageError::NotFinite(Parameter::Direction)
    );
    assert_eq!(
        fails(&base, with(Vec3::Z, f64::INFINITY, [2, 2])),
        CageError::NotFinite(Parameter::Extent)
    );
    assert_eq!(
        fails(&base, with(Vec3::Z, 0.0, [2, 2])),
        CageError::SizeNotPositive(Parameter::Extent)
    );
    assert_eq!(
        fails(&base, with(Vec3::Z, 1.0, [0, 2])),
        CageError::CountOutOfRange(Parameter::Profiles)
    );
    assert_eq!(
        fails(&base, with(Vec3::Z, 1.0, [2, 0])),
        CageError::CountOutOfRange(Parameter::FacesAlong)
    );
    assert_eq!(
        fails(&base, with(Vec3::Z, 1.0, [2, 257])),
        CageError::CountOutOfRange(Parameter::FacesAlong)
    );
    let closed = extrude(vec![circle(Vec3::ZERO, Vec3::Z, 1.0)], Vec3::Z, 1.0, [2, 1]);
    assert_eq!(fails(&base, closed), CageError::CountOutOfRange(Parameter::Profiles));
    let short = extrude(
        vec![line(Vec3::ZERO, Vec3::new(1.0e-5, 0.0, 0.0))],
        Vec3::Z,
        1.0,
        [4, 1],
    );
    assert_eq!(fails(&base, short), CageError::CurveTooShort(Parameter::Profiles));
    let outside = extrude(vec![chain.clone()], Vec3::Z, 1.0e12, [2, 1]);
    assert_eq!(fails(&base, outside), CageError::ShapeOutsideModel);
    // A strip a little beyond the model space is placed, and the check of the positions names a vertex.
    let beyond = extrude(vec![chain], Vec3::Z, 1.0e6, [2, 1]);
    assert!(matches!(
        base.apply(&beyond, &NoGeometry),
        Err(CageError::PositionOutsideModel(_))
    ));
}
