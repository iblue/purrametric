//! Tests of the tool Loft.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, cos, sin};

use crate::curve_test_support::{built, circle, distance_to, frame_at, limits, line, line_piece, radius_of};
use crate::error::{CageError, Parameter};
use crate::ops_test_support::{fails, snapshot};
use crate::sharpness::Sharpness;
use crate::{Cage, CageOp, LoftParameters, SymmetryClass};

fn loft(sections: Vec<CurveChain>, faces: [u32; 2], closed: bool) -> CageOp {
    CageOp::Loft(LoftParameters {
        sections,
        faces,
        closed,
    })
}

/// The Euler characteristic of the cage: V − E + F.
fn characteristic(cage: &Cage) -> i64 {
    cage.vertex_count() as i64 - cage.edge_count() as i64 + cage.face_count() as i64
}

fn creases(cage: &Cage) -> usize {
    cage.edges().filter(|(_, e)| e.sharpness() == Sharpness::Crease).count()
}

/// A section of two lines of lengths `a` and `b` at the height `z`: along x, then along y, a corner between them.
fn bent(a: f64, b: f64, z: f64) -> CurveChain {
    CurveChain::new(
        vec![
            line_piece(Vec3::new(0.0, 0.0, z), Vec3::new(a, 0.0, z)),
            line_piece(Vec3::new(a, 0.0, z), Vec3::new(a, b, z)),
        ],
        false,
    )
}

#[test]
fn two_parallel_lines_make_a_plane_with_equal_rows() {
    let sections = vec![
        line(Vec3::new(0.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 0.0)),
        line(Vec3::new(0.0, 0.0, 3.0), Vec3::new(4.0, 0.0, 3.0)),
    ];
    let applied = built(&Cage::new(), loft(sections, [4, 3], false));
    let cage = &applied.cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (5 * 4, 4 * 3));
    for (k, limit) in limits(cage).iter().enumerate() {
        assert!(limit.dist(Vec3::new((k % 5) as f64, 0.0, (k / 5) as f64)) < LINEAR_RESOLUTION);
    }
    assert_eq!(applied.selection.faces.len(), 12);
}

#[test]
fn circles_of_one_radius_make_a_cylinder_whose_rows_between_are_straight() {
    let sections: Vec<CurveChain> = [0.0, 3.0, 6.0]
        .iter()
        .map(|&z| circle(Vec3::new(0.0, 0.0, z), Vec3::Z, 2.0))
        .collect();
    let cage = built(&Cage::new(), loft(sections, [8, 2], false)).cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (8 * 5, 8 * 4));
    for (k, limit) in limits(&cage).iter().enumerate() {
        assert!((radius_of(*limit) - 2.0).abs() < LINEAR_RESOLUTION);
        assert!(
            (limit.z - 1.5 * (k / 8) as f64).abs() < LINEAR_RESOLUTION,
            "equal steps along the straight spline"
        );
    }
}

#[test]
fn the_surface_passes_through_the_samples_of_every_section() {
    let radii = [1.0, 3.0, 2.0, 4.0];
    let sections: Vec<CurveChain> = radii
        .iter()
        .enumerate()
        .map(|(k, &r)| circle(Vec3::new(0.0, 0.0, 4.0 * k as f64), Vec3::Z, r))
        .collect();
    let cage = built(&Cage::new(), loft(sections.clone(), [12, 3], false)).cage;
    let limit = limits(&cage);
    for (k, section) in sections.iter().enumerate() {
        for column in 0..12 {
            let point = limit[(k * 3) * 12 + column];
            assert!(
                distance_to(section, point) < LINEAR_RESOLUTION,
                "section {k}, vertex {column}"
            );
        }
    }
}

#[test]
fn a_closed_section_starts_at_the_point_nearest_to_the_start_of_the_one_before() {
    // The second circle is drawn from the y axis: its chain starts at (0, 2, 3), and the loft restarts it at (2, 0, 3).
    let first = circle(Vec3::ZERO, Vec3::Z, 2.0);
    let frame = Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::Y).expect("a frame");
    let second = CurveChain::new(
        vec![ChainPiece::new(Curve::Circle(Circle::new(frame, 2.0)), 0.0, TAU, false)],
        true,
    );
    let cage = built(&Cage::new(), loft(vec![first, second], [8, 1], false)).cage;
    let limit = limits(&cage);
    assert!(
        limit[8].dist(Vec3::new(2.0, 0.0, 3.0)) < LINEAR_RESOLUTION,
        "the vertex 0 of the second section"
    );
    for column in 0..8 {
        // Columns are straight lines: the vertices of the two sections correspond.
        assert!(Vec3::new(limit[8 + column].x, limit[8 + column].y, 0.0).dist(limit[column]) < LINEAR_RESOLUTION);
    }
}

#[test]
fn an_open_section_starts_at_its_first_point_as_given() {
    // The second line starts further along x: the vertices correspond by their order along the chains, not by position.
    let sections = vec![
        line(Vec3::new(0.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 0.0)),
        line(Vec3::new(1.0, 5.0, 3.0), Vec3::new(5.0, 5.0, 3.0)),
    ];
    let cage = built(&Cage::new(), loft(sections, [2, 1], false)).cage;
    let limit = limits(&cage);
    assert!(limit[3].dist(Vec3::new(1.0, 5.0, 3.0)) < LINEAR_RESOLUTION);
    assert!(limit[5].dist(Vec3::new(5.0, 5.0, 3.0)) < LINEAR_RESOLUTION);
}

#[test]
fn closed_sections_in_a_closed_loft_make_a_torus_that_faces_outward() {
    // Three circles of radius 1 across a ring of radius 6, at 120 degrees to each other.
    let sections: Vec<CurveChain> = (0..3)
        .map(|k| {
            let angle = TAU * k as f64 / 3.0;
            let centre = Vec3::new(6.0 * cos(angle), 6.0 * sin(angle), 0.0);
            let along = Vec3::new(-sin(angle), cos(angle), 0.0);
            // Every circle starts at its top, so the sections correspond all the way round the ring.
            let frame = Frame::new(centre, along, Vec3::Z).expect("a frame");
            CurveChain::new(
                vec![ChainPiece::new(Curve::Circle(Circle::new(frame, 1.0)), 0.0, TAU, false)],
                true,
            )
        })
        .collect();
    let cage = built(&Cage::new(), loft(sections, [8, 4], true)).cage;
    assert_eq!((cage.vertex_count(), cage.face_count()), (8 * 12, 8 * 12));
    assert_eq!(characteristic(&cage), 0, "a torus");
    assert!(cage.signed_volume() > 0.0);
}

#[test]
fn kinks_correspond_and_every_section_has_the_division_of_the_first() {
    // Legs 1 and 3 in the first section, 3 and 1 in the second: the kink is at the same vertex of both.
    let cage = built(
        &Cage::new(),
        loft(vec![bent(1.0, 3.0, 0.0), bent(3.0, 1.0, 2.0)], [8, 2], false),
    )
    .cage;
    assert_eq!(cage.vertex_count(), 9 * 3);
    // 8 faces over legs of 1 and 3 give 2 and 6: the kink is the vertex 2 of every row.
    assert_eq!(creases(&cage), 2, "the edges between the three rows at the kink");
    let limit = limits(&cage);
    assert!(limit[2].dist(Vec3::new(1.0, 0.0, 0.0)) < LINEAR_RESOLUTION);
    assert!(
        limit[9 * 2 + 2].dist(Vec3::new(3.0, 0.0, 2.0)) < LINEAR_RESOLUTION,
        "the corner of the second section"
    );
}

#[test]
fn it_adds_a_component_and_names_no_element_for_a_symmetry() {
    let sections = vec![
        line(Vec3::ZERO, Vec3::X),
        line(Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 1.0)),
    ];
    let op = loft(sections, [1, 1], false);
    assert_eq!(op.symmetry_class(), SymmetryClass::Carried);
    assert!(op.elements().is_empty());
    let (a, b) = (built(&Cage::new(), op.clone()), built(&Cage::new(), op));
    assert_eq!(snapshot(&a.cage), snapshot(&b.cage), "deterministic");
}

#[test]
fn what_cannot_be_built_is_refused_with_its_parameter() {
    let base = Cage::new();
    let a = line(Vec3::ZERO, Vec3::new(4.0, 0.0, 0.0));
    let b = line(Vec3::new(0.0, 0.0, 3.0), Vec3::new(4.0, 0.0, 3.0));
    let c = circle(Vec3::ZERO, Vec3::Z, 1.0);
    assert_eq!(
        fails(&base, loft(vec![a.clone()], [2, 1], false)),
        CageError::TooFewElements { needed: 2 }
    );
    assert_eq!(
        fails(&base, loft(vec![], [2, 1], false)),
        CageError::TooFewElements { needed: 2 }
    );
    assert_eq!(
        fails(&base, loft(vec![c.clone(), c.clone()], [6, 1], true)),
        CageError::TooFewElements { needed: 3 }
    );
    assert_eq!(
        fails(&base, loft(vec![a.clone(), b.clone()], [2, 0], false)),
        CageError::CountOutOfRange(Parameter::FacesBetween)
    );
    assert_eq!(
        fails(&base, loft(vec![a.clone(), b.clone()], [2, 257], false)),
        CageError::CountOutOfRange(Parameter::FacesBetween)
    );
    assert_eq!(
        fails(&base, loft(vec![a.clone(), b.clone()], [0, 1], false)),
        CageError::CountOutOfRange(Parameter::Sections)
    );
    // An open section against a closed one; a section of another structure of kinks.
    assert_eq!(
        fails(&base, loft(vec![a.clone(), c.clone()], [6, 1], false)),
        CageError::SectionMismatch(1)
    );
    assert_eq!(
        fails(&base, loft(vec![bent(2.0, 2.0, 0.0), b.clone()], [4, 1], false)),
        CageError::SectionMismatch(1)
    );
    // Two sections that touch along the whole of a column.
    assert_eq!(
        fails(&base, loft(vec![a.clone(), a.clone()], [2, 1], false)),
        CageError::SectionsTouch(0)
    );
    let tiny = line(
        Vec3::new(0.0, 0.0, 3.0),
        Vec3::new(0.0, 0.0, 3.0 + 2.0 * LINEAR_RESOLUTION),
    );
    assert_eq!(
        fails(&base, loft(vec![tiny, b], [4, 1], false)),
        CageError::CurveTooShort(Parameter::Sections)
    );
    let _ = (PI, FRAC_PI_2, frame_at(Vec3::ZERO, Vec3::Z));
}
