//! Tests of the rules of the images: an operation never moves an image, and the two copies of a vertex on the half-planes
//! of a radial symmetry are one vertex.

use pm_numerics::Vec3;

use crate::ops_test_support::{apply, counts, fails, snapshot};
use crate::symmetry_tests::{centred_box, expanded, first_face, mirrored, plane, signature, tube, turned};
use crate::test_support::grid;
use crate::{
    Cage, CageBuilder, CageError, CageFaceId, CageOp, CageVertexId, CreaseParameters, DeleteParameters,
    DuplicateParameters, EdgeDirection, Element, Elements, ExtrudeDirection, ExtrudeEdgesParameters,
    ExtrudeFacesParameters, Grouping, MirrorParameters, MirrorSymmetryParameters, Motion, NoGeometry, Site,
    SymmetryClass, TransformParameters, TransformSpace,
};

/// The operation that moves the vertices of `elements` by `motion`.
fn transform(vertices: &[CageVertexId], motion: Motion) -> CageOp {
    CageOp::Transform(TransformParameters {
        elements: Elements {
            vertices: vertices.to_vec(),
            ..Elements::default()
        },
        motion,
        soft: None,
        space: TransformSpace::World,
    })
}

fn translate(offset: Vec3) -> Motion {
    Motion::Translation { offset }
}

/// The cage an operation with a displacement gives when its two parts are run one after the other.
fn in_two_parts(cage: &Cage, op: &CageOp) -> Cage {
    let (build, motion) = op
        .displacement_parts()
        .expect("the parts are usable")
        .expect("the operation has two parts");
    let built = apply(cage, build);
    let vertices = built.cage.vertices_of(&built.selection);
    apply(&built.cage, transform(&vertices, motion)).cage
}

#[test]
fn the_two_parts_of_an_operation_give_the_cage_of_the_operation_on_a_cage_without_symmetry() {
    let sheet = grid(4, 3, |i, j| 0.1 * (i * j) as f64);
    let faces: Vec<CageFaceId> = sheet.faces().map(|(id, _)| id).take(5).collect();
    let extrude = CageOp::ExtrudeFaces(ExtrudeFacesParameters {
        faces: faces.clone(),
        grouping: Grouping::Region,
        direction: ExtrudeDirection::Fixed(Vec3::new(1.0, 2.0, 3.0)),
        distance: 0.7,
    });
    assert_eq!(
        snapshot(&apply(&sheet, extrude.clone()).cage),
        snapshot(&in_two_parts(&sheet, &extrude))
    );
    let boundary: Vec<_> = sheet
        .edges()
        .filter(|(id, _)| {
            sheet
                .topology()
                .is_boundary_edge(sheet.topology().edge_index(*id).expect("an edge"))
        })
        .map(|(id, _)| id)
        .take(4)
        .collect();
    let edges = CageOp::ExtrudeEdges(ExtrudeEdgesParameters {
        edges: boundary,
        direction: EdgeDirection::Fixed(Vec3::new(-1.0, 0.5, 2.0)),
        distance: -0.3,
    });
    assert_eq!(
        snapshot(&apply(&sheet, edges.clone()).cage),
        snapshot(&in_two_parts(&sheet, &edges))
    );
    let duplicate = CageOp::Duplicate(DuplicateParameters {
        faces,
        motion: Motion::Rotation {
            pivot: Vec3::new(1.0, 1.0, 0.0),
            axis: Vec3::new(0.0, 1.0, 1.0),
            angle: 0.6,
        },
    });
    assert_eq!(
        snapshot(&apply(&sheet, duplicate.clone()).cage),
        snapshot(&in_two_parts(&sheet, &duplicate))
    );
}

#[test]
fn an_extrusion_along_the_normals_and_the_other_operations_have_no_parts() {
    let sheet = grid(2, 2, |_, _| 0.0);
    let face = first_face(&sheet);
    let normal = CageOp::ExtrudeFaces(ExtrudeFacesParameters {
        faces: vec![face],
        grouping: Grouping::Region,
        direction: ExtrudeDirection::Normal,
        distance: 1.0,
    });
    assert_eq!(normal.displacement_parts(), Ok(None));
    assert_eq!(normal.symmetry_class(), SymmetryClass::BuildsAndMoves);
    let mirror = CageOp::Mirror(MirrorParameters {
        faces: vec![face],
        plane: plane(Vec3::ZERO, Vec3::X),
    });
    assert_eq!(mirror.symmetry_class(), SymmetryClass::Refused);
    assert_eq!(mirror.displacement_parts(), Ok(None));
}

/// A face of the domain with an edge on a bounding plane, and the sites of its corners.
fn face_at_the_seam(cage: &Cage) -> CageFaceId {
    let group = cage.symmetries()[0].kind().group();
    cage.faces()
        .map(|(id, _)| id)
        .find(|&face| {
            let on = cage
                .face(face)
                .corners()
                .iter()
                .filter(|&&c| !matches!(group.site(cage.vertex(c).position()), Site::Interior))
                .count();
            on == 2
        })
        .expect("a face with an edge on a bounding plane")
}

fn fixtures() -> Vec<(&'static str, Cage)> {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    let wheel = tube(12, 3);
    vec![
        ("one plane", mirrored(&whole, 1)),
        ("two planes", mirrored(&whole, 2)),
        ("three planes", mirrored(&whole, 3)),
        ("four sectors", turned(&wheel, 4)),
    ]
}

#[test]
fn an_extrude_across_the_seam_along_an_oblique_direction_moves_the_domain_and_the_images_follow() {
    for (name, domain) in fixtures() {
        let face = face_at_the_seam(&domain);
        let group = domain.symmetries()[0].kind().group();
        let before: Vec<(CageVertexId, Site)> = domain
            .vertices()
            .map(|(id, v)| (id, group.site(v.position())))
            .collect();
        let oblique = CageOp::ExtrudeFaces(ExtrudeFacesParameters {
            faces: vec![face],
            grouping: Grouping::Region,
            direction: ExtrudeDirection::Fixed(Vec3::new(0.3, 0.5, 1.0)),
            distance: 0.4,
        });
        let result = apply(&domain, oblique).cage;
        let expansion = domain.expansion().expect("expandable");
        // The same extrusion along the normals, which has no seam either, gives the faces and walls to compare with.
        let orbit: Vec<CageFaceId> = expansion
            .orbit(Element::Face(face))
            .into_iter()
            .map(|e| match e {
                Element::Face(f) => f,
                other => panic!("a face, got {other:?}"),
            })
            .collect();
        let along_normals = apply(
            expansion.cage(),
            CageOp::ExtrudeFaces(ExtrudeFacesParameters {
                faces: orbit,
                grouping: Grouping::Region,
                direction: ExtrudeDirection::Normal,
                distance: 0.4,
            }),
        )
        .cage;
        let whole = expanded(&result);
        assert_eq!(whole.check(), Ok(()), "{name}");
        // No wall along the seam: the walls are those of the boundary of the whole region.
        assert_eq!(counts(&whole), counts(&along_normals), "{name}");
        // Every vertex of the domain lies inside it, and a vertex that lay on a plane lies on it.
        let group = result.symmetries()[0].kind().group();
        for (id, vertex) in result.vertices() {
            assert_ne!(group.site(vertex.position()), Site::Outside, "{name}");
            let on_a_plane = before
                .iter()
                .find(|&&(v, site)| v == id && !matches!(site, Site::Interior));
            if let Some(&(_, site)) = on_a_plane {
                assert_eq!(
                    group.site(vertex.position()),
                    site,
                    "{name}: a vertex on a plane stays on it"
                );
                assert!(group.is_exact(site, vertex.position()), "{name}");
            }
        }
        assert_eq!(result.check(), Ok(()), "{name}");
    }
}

#[test]
fn the_results_of_an_oblique_extrude_across_the_planes_are_exactly_mirrored() {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    for planes in 1..=3 {
        let domain = mirrored(&whole, planes);
        let face = face_at_the_seam(&domain);
        let result = apply(
            &domain,
            CageOp::ExtrudeFaces(ExtrudeFacesParameters {
                faces: vec![face],
                grouping: Grouping::Region,
                direction: ExtrudeDirection::Fixed(Vec3::new(0.2, 0.7, 0.9)),
                distance: 0.5,
            }),
        )
        .cage;
        let expansion = result.expansion().expect("expandable");
        for (id, vertex) in result.vertices() {
            let p = vertex.position();
            // The vertices on the planes have the coordinate of the plane exactly.
            if planes >= 1
                && matches!(result.symmetries()[0].kind().group().site(p), Site::Planes(mask) if mask & 1 == 1)
            {
                assert_eq!(p.x, 0.0);
            }
            let image = |g: u32| match expansion.image(Element::Vertex(id), g) {
                Some(Element::Vertex(v)) => expansion.cage().vertex(v).position(),
                other => panic!("no image {g}: {other:?}"),
            };
            assert_eq!(image(1), Vec3::new(-p.x, p.y, p.z), "{planes} planes");
            if planes >= 2 {
                assert_eq!(image(2), Vec3::new(p.x, -p.y, p.z));
            }
            if planes == 3 {
                assert_eq!(image(4), Vec3::new(p.x, p.y, 2.0 - p.z));
            }
        }
    }
}

#[test]
fn an_extrude_along_the_direction_of_the_normals_is_the_extrude_along_the_normals() {
    let domain = mirrored(&centred_box([4.0, 4.0, 2.0], [4, 4, 2]), 1);
    let group = domain.symmetries()[0].kind().group();
    // A face of the top with an edge on the plane: its normal is +z, like the normal of every face of the region.
    let face = domain
        .faces()
        .map(|(id, _)| id)
        .find(|&f| {
            let corners = domain.face(f).corners();
            corners.iter().all(|&c| domain.vertex(c).position().z == 2.0)
                && corners
                    .iter()
                    .filter(|&&c| !matches!(group.site(domain.vertex(c).position()), Site::Interior))
                    .count()
                    == 2
        })
        .expect("a face of the top at the seam");
    let extrude = |direction: ExtrudeDirection| {
        CageOp::ExtrudeFaces(ExtrudeFacesParameters {
            faces: vec![face],
            grouping: Grouping::Region,
            direction,
            distance: 0.6,
        })
    };
    let fixed = apply(&domain, extrude(ExtrudeDirection::Fixed(Vec3::Z))).cage;
    let normal = apply(&domain, extrude(ExtrudeDirection::Normal)).cage;
    assert_eq!(snapshot(&fixed), snapshot(&normal));
}

#[test]
fn an_extrude_of_edges_along_a_fixed_direction_moves_the_domain_and_the_images_follow() {
    let sheet = {
        let plain = grid(4, 2, |_, _| 0.0);
        let shift = |cage: &Cage| {
            let mut builder = CageBuilder::new(cage);
            for (id, v) in cage.vertices() {
                builder.set_position(id, v.position() - Vec3::new(2.0, 1.0, 0.0));
            }
            builder.finish().cage
        };
        shift(&plain)
    };
    let domain = mirrored(&sheet, 1);
    let group = domain.symmetries()[0].kind().group();
    // A boundary edge on the plane has its two faces in the domain and its image; take the boundary edge that touches it.
    let topology = domain.topology();
    let edge = domain
        .edges()
        .map(|(id, _)| id)
        .find(|&e| {
            let index = topology.edge_index(e).expect("an edge");
            topology.is_boundary_edge(index)
                && domain
                    .edge(e)
                    .vertices()
                    .iter()
                    .any(|&v| matches!(group.site(domain.vertex(v).position()), Site::Planes(_)))
                && domain
                    .edge(e)
                    .vertices()
                    .iter()
                    .any(|&v| matches!(group.site(domain.vertex(v).position()), Site::Interior))
        })
        .expect("a boundary edge that ends on the plane");
    let result = apply(
        &domain,
        CageOp::ExtrudeEdges(ExtrudeEdgesParameters {
            edges: vec![edge],
            direction: EdgeDirection::Fixed(Vec3::new(0.4, -0.8, 1.0)),
            distance: 0.5,
        }),
    )
    .cage;
    assert_eq!(expanded(&result).check(), Ok(()));
    let on_plane = result
        .vertices()
        .filter(|(_, v)| matches!(group_site(&result, v.position()), Site::Planes(_)))
        .all(|(_, v)| v.position().x == 0.0);
    assert!(on_plane);
}

fn group_site(cage: &Cage, point: Vec3) -> Site {
    cage.symmetries()[0].kind().group().site(point)
}

#[test]
fn a_duplicate_with_a_motion_copies_the_images_with_the_faces_and_moves_the_copy() {
    let domain = mirrored(&centred_box([4.0, 4.0, 2.0], [4, 4, 2]), 1);
    let face = face_at_the_seam(&domain);
    let lift = translate(Vec3::new(0.0, 0.0, 5.0));
    let applied = apply(
        &domain,
        CageOp::Duplicate(DuplicateParameters {
            faces: vec![face],
            motion: lift,
        }),
    );
    // The copy is a component of its own with the face and its mirror image, five above.
    assert_eq!(applied.created.faces.len(), 2);
    assert_eq!(applied.cage.symmetries(), domain.symmetries());
    for &copy in &applied.created.faces {
        for &corner in applied.cage.face(copy).corners() {
            assert!(applied.cage.vertex(corner).position().z >= 5.0);
        }
    }
    assert_eq!(applied.cage.check(), Ok(()));
    // Given on the image, the motion is the mirrored one on the source.
    let image = domain
        .apply_images(
            &CageOp::Duplicate(DuplicateParameters {
                faces: vec![face],
                motion: translate(Vec3::new(1.0, 2.0, 3.0)),
            }),
            &[1],
            &NoGeometry,
        )
        .expect("a duplicate");
    let source = apply(
        &domain,
        CageOp::Duplicate(DuplicateParameters {
            faces: vec![face],
            motion: translate(Vec3::new(-1.0, 2.0, 3.0)),
        }),
    );
    assert_eq!(snapshot(&image.cage), snapshot(&source.cage));
}

#[test]
fn an_extrude_given_on_an_image_is_the_mirrored_extrude_on_the_source() {
    let domain = mirrored(&centred_box([4.0, 4.0, 2.0], [4, 4, 2]), 1);
    let face = face_at_the_seam(&domain);
    let extrude = |direction: Vec3| {
        CageOp::ExtrudeFaces(ExtrudeFacesParameters {
            faces: vec![face],
            grouping: Grouping::Region,
            direction: ExtrudeDirection::Fixed(direction),
            distance: 0.5,
        })
    };
    let on_image = domain
        .apply_images(&extrude(Vec3::new(0.3, 0.5, 1.0)), &[1], &NoGeometry)
        .expect("an extrude");
    let on_source = apply(&domain, extrude(Vec3::new(-0.3, 0.5, 1.0)));
    assert_eq!(snapshot(&on_image.cage), snapshot(&on_source.cage));
}

#[test]
fn a_vertex_on_a_plane_dragged_off_it_slides_along_it() {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    for planes in 1..=3 {
        let domain = mirrored(&whole, planes);
        let group = domain.symmetries()[0].kind().group();
        let (vertex, site) = domain
            .vertices()
            .map(|(id, v)| (id, group.site(v.position())))
            .find(|&(_, site)| matches!(site, Site::Planes(mask) if mask.count_ones() == (planes as u32).min(2) && mask & 1 == 1))
            .expect("a vertex on every plane");
        let moved = apply(&domain, transform(&[vertex], translate(Vec3::new(0.3, 0.2, 0.1)))).cage;
        let at = moved.vertex(vertex).position();
        assert_eq!(group.site(at), site, "{planes} planes");
        assert_eq!(at.x, 0.0);
        assert_eq!(expanded(&moved).check(), Ok(()));
    }
}

/// A tube of twelve vertices around, three rings, symmetric with three sectors, and a pair of copies of a vertex on the
/// two half-planes (the first at the angle 0, the second at 120°) in the middle ring.
fn wheel() -> (Cage, CageVertexId, CageVertexId) {
    let domain = turned(&tube(12, 2), 3);
    let first = domain
        .vertices()
        .find(|(_, v)| v.position().z == 1.0 && v.position().x > 1.9 && v.position().y.abs() < 1e-9)
        .map(|(id, _)| id)
        .expect("a vertex on the first half-plane");
    let second = domain
        .vertices()
        .find(|(_, v)| v.position().z == 1.0 && v.position().x < -0.9 && v.position().y > 1.7)
        .map(|(id, _)| id)
        .expect("a vertex on the second half-plane");
    (domain, first, second)
}

/// The two copies of a vertex are the exact turn of each other and the expansion welds them.
fn assert_one_vertex(cage: &Cage, first: CageVertexId, second: CageVertexId, whole: usize) {
    assert_eq!(cage.check(), Ok(()));
    let group = cage.symmetries()[0].kind().group();
    assert_eq!(
        group.transform(1).apply_point(cage.vertex(first).position()),
        cage.vertex(second).position(),
        "the second copy is the exact turn of the first"
    );
    assert_eq!(
        expanded(cage).vertex_count(),
        whole,
        "the expansion is welded along the seam"
    );
}

#[test]
fn a_move_of_the_first_copy_of_a_seam_vertex_moves_the_second_to_its_turn() {
    let (domain, first, second) = wheel();
    let whole = expanded(&domain).vertex_count();
    let moved = apply(&domain, transform(&[first], translate(Vec3::new(0.1, 0.3, 0.2)))).cage;
    assert_eq!(
        moved.vertex(first).position(),
        Vec3::new(2.1, 0.0, 1.2),
        "the angle does not change"
    );
    assert_one_vertex(&moved, first, second, whole);
}

#[test]
fn a_move_of_the_second_copy_moves_the_first_and_both_stay_on_their_half_planes() {
    let (domain, first, second) = wheel();
    let whole = expanded(&domain).vertex_count();
    let before = domain.vertex(second).position();
    let moved = apply(&domain, transform(&[second], translate(Vec3::new(0.1, 0.3, 0.2)))).cage;
    assert_one_vertex(&moved, first, second, whole);
    // The first copy is on the plane of its half-plane (y = 0), the second on that of its own.
    assert_eq!(moved.vertex(first).position().y, 0.0);
    let group = moved.symmetries()[0].kind().group();
    assert_eq!(group.site(moved.vertex(second).position()), Site::Second);
    // The vertex moved: its height changed by the height of the move.
    assert!((moved.vertex(second).position().z - (before.z + 0.2)).abs() < 1e-12);
    assert!(moved.vertex(second).position().dist(before) > 0.1);
}

#[test]
fn a_move_of_both_copies_is_decided_by_the_first() {
    let (domain, first, second) = wheel();
    let whole = expanded(&domain).vertex_count();
    let moved = apply(
        &domain,
        transform(&[first, second], translate(Vec3::new(0.1, 0.3, 0.2))),
    )
    .cage;
    assert_one_vertex(&moved, first, second, whole);
    assert_eq!(moved.vertex(first).position(), Vec3::new(2.1, 0.0, 1.2));
}

#[test]
fn a_corner_tag_on_one_copy_is_on_both_and_a_pair_that_disagrees_is_broken() {
    let (domain, first, second) = wheel();
    let creased = apply(
        &domain,
        CageOp::Crease(CreaseParameters {
            edges: Vec::new(),
            vertices: vec![second],
        }),
    )
    .cage;
    assert!(creased.vertex(first).is_corner());
    assert!(creased.vertex(second).is_corner());
    assert_eq!(creased.check(), Ok(()));
    // A cage whose copies disagree is not valid.
    let mut builder = CageBuilder::new(&domain);
    builder.set_corner(second, true);
    assert_eq!(builder.finish().cage.check(), Err(CageError::SymmetryBroken(second)));
    let mut builder = CageBuilder::new(&domain);
    builder.set_frozen(first, true);
    assert_eq!(builder.finish().cage.check(), Err(CageError::SymmetryBroken(second)));
}

#[test]
fn a_delete_beside_one_copy_leaves_the_other_an_ordinary_vertex_on_its_half_plane() {
    let (domain, first, second) = wheel();
    // The face beside the first copy, inside the domain.
    let face = domain
        .faces()
        .map(|(id, _)| id)
        .find(|&f| domain.face(f).corners().contains(&first))
        .expect("a face at the first copy");
    let result = apply(
        &domain,
        CageOp::Delete(DeleteParameters {
            elements: Elements {
                faces: vec![face],
                ..Elements::default()
            },
        }),
    )
    .cage;
    assert_eq!(result.check(), Ok(()));
    assert!(result.try_vertex(second).is_some());
    assert_eq!(
        result.symmetries()[0]
            .kind()
            .group()
            .site(result.vertex(second).position()),
        Site::Second
    );
    // The expansion has the hole in every sector and is a valid cage.
    assert_eq!(expanded(&result).check(), Ok(()));
    assert!(expanded(&result).face_count() < expanded(&domain).face_count());
}

#[test]
fn a_frozen_vertex_the_snap_onto_a_plane_would_have_to_move_fails_the_symmetry() {
    // A strip of two quads whose middle column lies 5 · 10⁻⁶ from the plane x = 0: on it, within the linear resolution.
    let strip = crate::test_support::grid_with(2, 1, |i, j| {
        Vec3::new(
            f64::from(i as u32) - 1.0 + 5e-6 * f64::from(u32::from(i == 1)),
            j as f64,
            0.0,
        )
    });
    let (frozen, _) = strip
        .vertices()
        .find(|(_, v)| v.position().x > 0.0 && v.position().x < 1e-5)
        .expect("a vertex near the plane");
    let mut builder = CageBuilder::new(&strip);
    builder.set_frozen(frozen, true);
    let strip = builder.finish().cage;
    let op = CageOp::MirrorSymmetry(MirrorSymmetryParameters {
        faces: vec![first_face(&strip)],
        planes: vec![plane(Vec3::ZERO, Vec3::X)],
    });
    assert_eq!(fails(&strip, op), CageError::Frozen(frozen));
}

#[test]
fn mirroring_a_symmetric_component_is_refused_and_a_free_one_is_mirrored() {
    let domain = mirrored(&centred_box([4.0, 4.0, 2.0], [4, 4, 2]), 1);
    let face = first_face(&domain);
    let op = CageOp::Mirror(MirrorParameters {
        faces: vec![face],
        plane: plane(Vec3::new(10.0, 0.0, 0.0), Vec3::X),
    });
    assert_eq!(fails(&domain, op.clone()), CageError::SymmetricComponent(face));
    let both = apply(
        &domain,
        crate::ops_test_support::plane_op(Vec3::new(10.0, 10.0, 0.0), 2.0, 2.0, [1, 1]),
    )
    .cage;
    let free = both
        .faces()
        .map(|(id, _)| id)
        .find(|&f| {
            both.face(f)
                .corners()
                .iter()
                .all(|&c| both.vertex(c).position().x >= 10.0)
        })
        .expect("a face of the free sheet");
    let mirrored_free = apply(
        &both,
        CageOp::Mirror(MirrorParameters {
            faces: vec![free],
            plane: plane(Vec3::new(10.0, 0.0, 0.0), Vec3::X),
        }),
    )
    .cage;
    assert_eq!(mirrored_free.symmetries(), domain.symmetries());
    assert_eq!(signature(&expanded(&mirrored_free)).0, signature(&expanded(&both)).0);
}

#[test]
fn a_slice_of_a_symmetric_cage_cuts_the_domain_and_the_result_is_a_valid_symmetric_cage() {
    let domain = mirrored(&centred_box([4.0, 4.0, 2.0], [4, 4, 2]), 1);
    let cut = apply(
        &domain,
        CageOp::Slice(crate::SliceParameters {
            plane: plane(Vec3::new(0.0, 0.5, 0.0), Vec3::Y),
            keep: crate::SliceKeep::Both,
        }),
    )
    .cage;
    assert!(cut.face_count() > domain.face_count());
    assert_eq!(cut.check(), Ok(()));
    assert!(cut.vertices().all(|(_, v)| v.position().x >= 0.0));
}
