//! Tests of the tool Extrude, for faces and for boundary edges.

use pm_arena::Id;
use pm_numerics::Vec3;

use super::mean_direction;
use crate::test_support::{cube, grid, grid_with};
use crate::topology_test_support::{
    apply, assert_untouched_kept, corners, counts, edge_between, euler, face, fingerprint, position, tag_between,
    vertex,
};
use crate::{
    Cage, CageBuilder, CageError, CageFaceId, CageOp, EdgeDirection, Element, ExtrudeDirection, ExtrudeEdgesParameters,
    ExtrudeFacesParameters, Grouping, Parameter, Sharpness,
};

fn extrude(faces: &[CageFaceId], grouping: Grouping, direction: ExtrudeDirection, distance: f64) -> CageOp {
    CageOp::ExtrudeFaces(ExtrudeFacesParameters {
        faces: faces.to_vec(),
        grouping,
        direction,
        distance,
    })
}

/// The faces of a cage whose corners all satisfy a condition on their positions.
fn faces_where(cage: &Cage, condition: impl Fn(Vec3) -> bool) -> Vec<CageFaceId> {
    cage.faces()
        .filter(|(_, f)| f.corners().iter().all(|&v| condition(cage.vertex(v).position())))
        .map(|(id, _)| id)
        .collect()
}

#[test]
fn one_face_pushed_out_along_its_normal_has_a_wall_of_four_quads() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let middle = face(&sheet, 5);
    let applied = apply(
        &sheet,
        &extrude(&[middle], Grouping::Region, ExtrudeDirection::Normal, 1.0),
    )
    .expect("extrude");
    let cage = &applied.cage;
    assert_eq!(counts(cage), (20, 32, 13));
    assert_eq!(euler(cage), 1, "still a disc");
    assert_eq!(
        (
            applied.created.vertices.len(),
            applied.created.faces.len(),
            applied.created.edges.len()
        ),
        (4, 4, 8)
    );
    assert_eq!(
        applied.selection.faces,
        vec![middle],
        "the extruded face stays selected"
    );
    // The face keeps its number and moves onto the copies of its corners, which are numbered in the order of the
    // vertices they copy.
    assert_eq!(corners(cage, 5), vec![17, 18, 20, 19]);
    for (copy, original) in [(17, 6), (18, 7), (19, 10), (20, 11)] {
        let moved = position(cage, copy);
        assert_eq!(moved, position(&sheet, original) + Vec3::Z);
    }
    assert_untouched_kept(&sheet, cage, &[]);
    // The faces point the way they did: up on the top and the sheet, outward on the wall.
    let top = cage
        .face_normal(cage.topology().face_index(middle).expect("a face"))
        .expect("a normal");
    assert_eq!(top, Vec3::Z);
}

#[test]
fn faces_move_as_one_region_or_each_alone() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let pair = [face(&sheet, 4), face(&sheet, 5)];
    let region = apply(&sheet, &extrude(&pair, Grouping::Region, ExtrudeDirection::Normal, 1.0)).expect("a region");
    // Six vertices on the boundary of the pair, six walls.
    // The edge between the two faces has no face left, and goes: 24 + 7 images + 6 vertical − 1.
    assert_eq!(counts(&region.cage), (22, 36, 15));
    assert_eq!(euler(&region.cage), 1);
    let each = apply(
        &sheet,
        &extrude(&pair, Grouping::PerFace, ExtrudeDirection::Normal, 1.0),
    )
    .expect("each alone");
    // Eight copies and eight walls: the edge between the two faces has a wall on each side.
    assert_eq!(counts(&each.cage).0, 16 + 8);
    assert_eq!(counts(&each.cage).2, 9 + 8);
    assert_eq!(euler(&each.cage), 1);
    // Regions that touch at a vertex only are regions of their own and do not pinch.
    let diagonal = [face(&sheet, 1), face(&sheet, 5)];
    let touching = apply(
        &sheet,
        &extrude(&diagonal, Grouping::Region, ExtrudeDirection::Normal, 1.0),
    )
    .expect("two regions");
    assert_eq!(counts(&touching.cage).0, 16 + 8);
}

#[test]
fn a_vertex_inside_a_region_moves_with_it_and_is_not_copied() {
    let sheet = grid(4, 4, |_, _| 0.0);
    let block: Vec<_> = [6, 7, 10, 11].iter().map(|&n| face(&sheet, n)).collect();
    let applied = apply(
        &sheet,
        &extrude(&block, Grouping::Region, ExtrudeDirection::Normal, 2.0),
    )
    .expect("extrude");
    let cage = &applied.cage;
    // Eight vertices on the boundary of the block, one inside.
    assert_eq!(counts(cage), (25 + 8, 40 + 8 + 8, 16 + 8));
    assert_eq!(
        position(cage, 13),
        position(&sheet, 13) + Vec3::Z * 2.0,
        "the vertex inside moves"
    );
    assert_eq!(euler(cage), 1);
    assert_untouched_kept(&sheet, cage, &[13]);
}

#[test]
fn extruding_the_top_of_a_cube_grows_its_volume_by_the_prism() {
    let cube = cube();
    let top = faces_where(&cube, |p| p.z == 1.0);
    assert_eq!(top.len(), 1);
    let out = apply(&cube, &extrude(&top, Grouping::Region, ExtrudeDirection::Normal, 1.0)).expect("extrude");
    assert!((out.cage.signed_volume() - (8.0 + 4.0)).abs() < 1e-12);
    assert_eq!(counts(&out.cage), (12, 20, 10));
    assert!(out.cage.topology().is_component_closed(0));
    let against = apply(&cube, &extrude(&top, Grouping::Region, ExtrudeDirection::Normal, -0.5)).expect("extrude");
    assert!((against.cage.signed_volume() - (8.0 - 2.0)).abs() < 1e-12);
}

#[test]
fn a_whole_closed_component_has_no_boundary_and_its_vertices_move_along_their_normals() {
    let cube = cube();
    let all: Vec<_> = cube.faces().map(|(id, _)| id).collect();
    let out = apply(&cube, &extrude(&all, Grouping::Region, ExtrudeDirection::Normal, 1.0)).expect("extrude");
    assert_eq!(counts(&out.cage), counts(&cube));
    assert!(out.created.is_empty());
    let step = 1.0 / pm_numerics::sqrt(3.0);
    for (id, v) in cube.vertices() {
        let p = v.position();
        let expected = p + Vec3::new(p.x * step, p.y * step, p.z * step);
        assert!((out.cage.vertex(id).position() - expected).length() < 1e-12);
    }
}

#[test]
fn the_direction_at_a_vertex_is_the_mean_normal_of_the_faces_of_the_region() {
    let cube = cube();
    let on_top = |cube: &Cage, f: CageFaceId| {
        cube.face(f)
            .corners()
            .iter()
            .all(|&v| cube.vertex(v).position().z == 1.0)
    };
    let on_front = |cube: &Cage, f: CageFaceId| {
        cube.face(f)
            .corners()
            .iter()
            .all(|&v| cube.vertex(v).position().y == -1.0)
    };
    let region: Vec<_> = cube
        .faces()
        .map(|(id, _)| id)
        .filter(|&f| on_top(&cube, f) || on_front(&cube, f))
        .collect();
    assert_eq!(region.len(), 2);
    let out = apply(
        &cube,
        &extrude(&region, Grouping::Region, ExtrudeDirection::Normal, 1.0),
    )
    .expect("extrude");
    // The vertex at (1, -1, 1) is on both faces and on the one to the right, which is not in the region: its copy moves
    // along the mean of the two normals of the region, up and towards the front.
    let expected = Vec3::new(1.0, -1.0, 1.0) + Vec3::new(0.0, -1.0, 1.0) * (1.0 / pm_numerics::sqrt(2.0));
    let copy = out
        .created
        .vertices
        .iter()
        .find(|&&v| (out.cage.vertex(v).position() - expected).length() < 1e-12);
    assert!(
        copy.is_some(),
        "a copy lies along the mean of the normals at the vertex"
    );
}

#[test]
fn a_fixed_direction_moves_every_vertex_by_the_distance_along_it() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let out = apply(
        &sheet,
        &extrude(
            &[face(&sheet, 5)],
            Grouping::Region,
            ExtrudeDirection::Fixed(Vec3::new(0.0, 3.0, 4.0)),
            10.0,
        ),
    )
    .expect("extrude");
    for (copy, original) in [(17, 6), (18, 7), (19, 10), (20, 11)] {
        let want = position(&sheet, original) + Vec3::new(0.0, 6.0, 8.0);
        assert!((position(&out.cage, copy) - want).length() < 1e-12);
    }
    // A distance of zero adds the walls and leaves everything where it is.
    let flat = apply(
        &sheet,
        &extrude(&[face(&sheet, 5)], Grouping::Region, ExtrudeDirection::Normal, 0.0),
    )
    .expect("flat");
    assert_eq!(counts(&flat.cage), (20, 32, 13));
    assert_eq!(position(&flat.cage, 17), position(&sheet, 6));
}

#[test]
fn the_image_of_a_side_has_its_tag_and_the_edges_across_the_wall_are_smooth() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let mut builder = CageBuilder::new(&sheet);
    for (a, b, tag) in [
        (6, 7, Sharpness::Crease),
        (7, 11, Sharpness::Semi(1.5)),
        (5, 6, Sharpness::Crease),
    ] {
        builder.set_sharpness(edge_between(&sheet, a, b).expect("an edge"), tag);
    }
    let tagged = builder.finish().cage;
    let out = apply(
        &tagged,
        &extrude(&[face(&tagged, 5)], Grouping::Region, ExtrudeDirection::Normal, 1.0),
    )
    .expect("extrude");
    let cage = out.cage;
    assert_eq!(
        tag_between(&cage, 17, 18),
        Sharpness::Crease,
        "the copy of the creased side"
    );
    assert_eq!(tag_between(&cage, 18, 20), Sharpness::Semi(1.5));
    assert_eq!(
        tag_between(&cage, 6, 7),
        Sharpness::Crease,
        "the old side keeps its tag"
    );
    assert_eq!(tag_between(&cage, 6, 17), Sharpness::Smooth);
    // A side that is not a side of the region has no image; the crease at (5, 6) outside stays alone.
    assert_eq!(tag_between(&cage, 5, 6), Sharpness::Crease);
    assert_eq!(tag_between(&cage, 19, 20), Sharpness::Smooth);
}

#[test]
fn frozen_vertices_stay_where_they_are() {
    let sheet = grid(4, 4, |_, _| 0.0);
    let mut builder = CageBuilder::new(&sheet);
    // A vertex on the boundary of the block and the one inside it.
    builder.set_frozen(vertex(&sheet, 7), true);
    builder.set_frozen(vertex(&sheet, 13), true);
    let frozen = builder.finish().cage;
    let block: Vec<_> = [6, 7, 10, 11].iter().map(|&n| face(&frozen, n)).collect();
    let out = apply(
        &frozen,
        &extrude(&block, Grouping::Region, ExtrudeDirection::Normal, 1.0),
    )
    .expect("extrude");
    assert_eq!(position(&out.cage, 7), position(&sheet, 7), "the old vertex stays");
    assert_eq!(
        position(&out.cage, 13),
        position(&sheet, 13),
        "a frozen vertex inside the region does not move"
    );
    assert_eq!(out.cage.check(), Ok(()));
}

#[test]
fn extruding_nothing_to_nowhere_or_by_nothing_finite_is_refused() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let middle = face(&sheet, 5);
    assert_eq!(
        apply(&sheet, &extrude(&[], Grouping::Region, ExtrudeDirection::Normal, 1.0)).err(),
        Some(CageError::EmptySelection)
    );
    let stranger = CageFaceId::from_index(900);
    assert_eq!(
        apply(
            &sheet,
            &extrude(&[stranger], Grouping::Region, ExtrudeDirection::Normal, 1.0)
        )
        .err(),
        Some(CageError::UnknownElement(Element::Face(stranger)))
    );
    assert_eq!(
        apply(
            &sheet,
            &extrude(&[middle], Grouping::Region, ExtrudeDirection::Normal, f64::NAN)
        )
        .err(),
        Some(CageError::NotFinite(Parameter::Distance))
    );
    assert_eq!(
        apply(
            &sheet,
            &extrude(&[middle], Grouping::Region, ExtrudeDirection::Fixed(Vec3::ZERO), 1.0)
        )
        .err(),
        Some(CageError::ZeroDirection)
    );
    assert_eq!(
        apply(
            &sheet,
            &extrude(
                &[middle],
                Grouping::Region,
                ExtrudeDirection::Fixed(Vec3::new(f64::NAN, 0.0, 1.0)),
                1.0
            )
        )
        .err(),
        Some(CageError::NotFinite(Parameter::Direction))
    );
    let far = apply(
        &sheet,
        &extrude(&[middle], Grouping::Region, ExtrudeDirection::Normal, 1e9),
    )
    .err();
    assert!(matches!(far, Some(CageError::PositionOutsideModel(_))), "{far:?}");
}

#[test]
fn faces_without_a_normal_and_vertices_where_the_normals_cancel_have_no_direction() {
    // A face of no area: its three corners lie on a line.
    let flat = grid_with(1, 1, |i, j| Vec3::new(i as f64 + j as f64, 0.0, 0.0));
    let only = face(&flat, 1);
    let error = apply(
        &flat,
        &extrude(&[only], Grouping::Region, ExtrudeDirection::Normal, 1.0),
    )
    .err();
    assert_eq!(error, Some(CageError::FaceWithoutNormal(only)));
    // Two faces folded onto each other: the vertices on the fold have normals that cancel.
    let folded = grid_with(2, 1, |i, j| {
        Vec3::new(if i == 2 { 0.0 } else { i as f64 }, j as f64, 0.0)
    });
    let both = [face(&folded, 1), face(&folded, 2)];
    let error = apply(
        &folded,
        &extrude(&both, Grouping::Region, ExtrudeDirection::Normal, 1.0),
    )
    .err();
    let Some(CageError::NoNormal(at)) = error else {
        panic!("{error:?}");
    };
    assert_eq!(folded.vertex(at).position().x, 1.0, "on the fold");
}

#[test]
fn a_region_that_touches_itself_at_a_vertex_pinches() {
    let sheet = grid(4, 4, |_, _| 0.0);
    // Faces (1,1) and (2,2) meet at the vertex (2,2) without sharing an edge there, and a path of faces round the other
    // side joins them into one region.
    let around: Vec<_> = [6, 5, 9, 13, 14, 15, 11].iter().map(|&n| face(&sheet, n)).collect();
    let error = apply(
        &sheet,
        &extrude(&around, Grouping::Region, ExtrudeDirection::Normal, 1.0),
    )
    .err();
    let pinch = vertex(&sheet, 13);
    assert_eq!(error, Some(CageError::NotManifold(Element::Vertex(pinch))));
    // Face by face the same faces do not pinch.
    assert!(
        apply(
            &sheet,
            &extrude(&around, Grouping::PerFace, ExtrudeDirection::Normal, 1.0)
        )
        .is_ok()
    );
}

#[test]
fn boundary_edges_are_pushed_out_of_the_surface_with_a_quad_each() {
    let sheet = grid(2, 2, |_, _| 0.0);
    let edges = [
        edge_between(&sheet, 1, 2).expect("an edge"),
        edge_between(&sheet, 2, 3).expect("an edge"),
    ];
    let out = apply(
        &sheet,
        &CageOp::ExtrudeEdges(ExtrudeEdgesParameters {
            edges: edges.to_vec(),
            direction: EdgeDirection::Outward,
            distance: 1.0,
        }),
    )
    .expect("extrude edges");
    let cage = &out.cage;
    assert_eq!(counts(cage), (9 + 3, 12 + 5, 4 + 2));
    assert_eq!(euler(cage), 1);
    assert_eq!(position(cage, 10), Vec3::new(0.0, -1.0, 0.0));
    assert_eq!(position(cage, 11), Vec3::new(1.0, -1.0, 0.0));
    assert_eq!(position(cage, 12), Vec3::new(2.0, -1.0, 0.0));
    assert_eq!(
        (
            out.created.vertices.len(),
            out.created.faces.len(),
            out.selection.edges.len()
        ),
        (3, 2, 2)
    );
    // The selection is the new boundary.
    for &edge in &out.selection.edges {
        let ends = cage.edge(edge).vertices().map(|v| cage.vertex(v).number());
        assert!(ends.iter().all(|&n| n >= 10));
    }
    assert_untouched_kept(&sheet, cage, &[]);
    // The faces of the wall face the way the sheet does.
    for &quad in &out.created.faces {
        let normal = cage
            .face_normal(cage.topology().face_index(quad).expect("a face"))
            .expect("a normal");
        assert!(normal.dot(Vec3::Z) > 0.99);
    }
}

#[test]
fn at_a_corner_of_two_chosen_edges_the_copy_goes_along_the_mean_of_their_outward_directions() {
    let sheet = grid(2, 2, |_, _| 0.0);
    // The edges (1,0)-(2,0) and (2,0)-(2,1): the corner (2,0).
    let edges = [
        edge_between(&sheet, 2, 3).expect("an edge"),
        edge_between(&sheet, 3, 6).expect("an edge"),
    ];
    let out = apply(
        &sheet,
        &CageOp::ExtrudeEdges(ExtrudeEdgesParameters {
            edges: edges.to_vec(),
            direction: EdgeDirection::Outward,
            distance: pm_numerics::sqrt(2.0),
        }),
    )
    .expect("extrude edges");
    // Copies in the order of the vertices 2, 3, 6: the corner 3 is the second.
    let corner = position(&out.cage, 11);
    assert!((corner - Vec3::new(3.0, -1.0, 0.0)).length() < 1e-12, "{corner:?}");
    assert!((position(&out.cage, 10) - Vec3::new(1.0, -pm_numerics::sqrt(2.0), 0.0)).length() < 1e-12);
}

#[test]
fn a_loop_of_boundary_edges_gets_a_ring_and_a_fixed_direction_lifts_the_copy() {
    let sheet = grid(2, 2, |_, _| 0.0);
    let boundary: Vec<_> = sheet
        .edges()
        .filter(|&(id, _)| {
            sheet
                .topology()
                .is_boundary_edge(sheet.topology().edge_index(id).expect("an edge"))
        })
        .map(|(id, _)| id)
        .collect();
    assert_eq!(boundary.len(), 8);
    let out = apply(
        &sheet,
        &CageOp::ExtrudeEdges(ExtrudeEdgesParameters {
            edges: boundary,
            direction: EdgeDirection::Fixed(Vec3::new(0.0, 0.0, 2.0)),
            distance: 0.5,
        }),
    )
    .expect("extrude edges");
    assert_eq!(counts(&out.cage), (9 + 8, 12 + 16, 4 + 8));
    assert_eq!(position(&out.cage, 10), position(&sheet, 1) + Vec3::Z * 0.5);
    assert_eq!(out.cage.topology().boundary_chains().len(), 1);
    assert_eq!(euler(&out.cage), 1);
}

#[test]
fn the_copy_of_a_side_keeps_its_tag_when_edges_are_extruded() {
    let sheet = grid(2, 2, |_, _| 0.0);
    let mut builder = CageBuilder::new(&sheet);
    builder.set_sharpness(edge_between(&sheet, 1, 2).expect("an edge"), Sharpness::Crease);
    let tagged = builder.finish().cage;
    let out = apply(
        &tagged,
        &CageOp::ExtrudeEdges(ExtrudeEdgesParameters {
            edges: vec![edge_between(&tagged, 1, 2).expect("an edge")],
            direction: EdgeDirection::Outward,
            distance: 1.0,
        }),
    )
    .expect("extrude edges");
    assert_eq!(tag_between(&out.cage, 10, 11), Sharpness::Crease);
    assert_eq!(tag_between(&out.cage, 1, 2), Sharpness::Crease);
    assert_eq!(tag_between(&out.cage, 1, 10), Sharpness::Smooth);
}

#[test]
fn only_boundary_edges_are_extruded_and_the_parameters_are_checked() {
    let sheet = grid(2, 2, |_, _| 0.0);
    let inner = edge_between(&sheet, 5, 6).expect("an edge");
    let boundary = edge_between(&sheet, 1, 2).expect("an edge");
    let parameters = |edges: Vec<crate::CageEdgeId>, direction, distance| {
        CageOp::ExtrudeEdges(ExtrudeEdgesParameters {
            edges,
            direction,
            distance,
        })
    };
    assert_eq!(
        apply(&sheet, &parameters(vec![boundary, inner], EdgeDirection::Outward, 1.0)).err(),
        Some(CageError::NotBoundary(inner))
    );
    assert_eq!(
        apply(&sheet, &parameters(vec![], EdgeDirection::Outward, 1.0)).err(),
        Some(CageError::EmptySelection)
    );
    let stranger = crate::CageEdgeId::from_index(900);
    assert_eq!(
        apply(&sheet, &parameters(vec![stranger], EdgeDirection::Outward, 1.0)).err(),
        Some(CageError::UnknownElement(Element::Edge(stranger)))
    );
    assert_eq!(
        apply(
            &sheet,
            &parameters(vec![boundary], EdgeDirection::Outward, f64::INFINITY)
        )
        .err(),
        Some(CageError::NotFinite(Parameter::Distance))
    );
    assert_eq!(
        apply(
            &sheet,
            &parameters(vec![boundary], EdgeDirection::Fixed(Vec3::ZERO), 1.0)
        )
        .err(),
        Some(CageError::ZeroDirection)
    );
    // A boundary edge of a face of no area has no outward direction.
    let flat = grid_with(1, 1, |i, j| Vec3::new(i as f64 + j as f64, 0.0, 0.0));
    let side = edge_between(&flat, 1, 2).expect("an edge");
    assert!(matches!(
        apply(&flat, &parameters(vec![side], EdgeDirection::Outward, 1.0)).err(),
        Some(CageError::FaceWithoutNormal(_))
    ));
    // The same twice is the same once.
    let once = apply(&sheet, &parameters(vec![boundary], EdgeDirection::Outward, 1.0)).expect("one");
    let twice = apply(
        &sheet,
        &parameters(vec![boundary, boundary], EdgeDirection::Outward, 1.0),
    )
    .expect("two");
    assert_eq!(fingerprint(&once.cage), fingerprint(&twice.cage));
}

#[test]
fn directions_that_cancel_have_no_mean() {
    assert_eq!(
        mean_direction(Vec3::X + Vec3::Y, 2),
        Some((Vec3::X + Vec3::Y).normalized().expect("a direction"))
    );
    assert_eq!(mean_direction(Vec3::X, 1), Some(Vec3::X));
    assert_eq!(mean_direction(Vec3::X - Vec3::X, 2), None);
    assert_eq!(mean_direction(Vec3::ZERO, 1), None);
}

#[test]
fn the_same_extrusion_gives_the_same_cage_and_the_input_stays() {
    let sheet = grid(3, 3, |i, j| (i * j) as f64 * 0.1);
    let before = fingerprint(&sheet);
    let op = extrude(
        &[face(&sheet, 5), face(&sheet, 6)],
        Grouping::Region,
        ExtrudeDirection::Normal,
        0.7,
    );
    let (a, b) = (
        apply(&sheet, &op).expect("extrude"),
        apply(&sheet, &op).expect("extrude"),
    );
    assert_eq!(fingerprint(&a.cage), fingerprint(&b.cage));
    assert_eq!(fingerprint(&sheet), before);
}
