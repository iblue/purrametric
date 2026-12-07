//! Tests of the fast path, of the invariant of the symmetry, of the errors of the symmetry tools and of the naming of
//! symmetric components.

use pm_geometry::{Frame, Line, Plane};
use pm_numerics::Vec3;

use crate::ops_test_support::{apply, fails, sheet, snapshot};
use crate::symmetry_tests::{centred_box, expanded, first_face, mirrored, plane, planes, signature, tube, turned};
use crate::{
    BridgeParameters, BridgeSide, Cage, CageBuilder, CageError, CageOp, CageVertexId, Coordinate, DeleteParameters,
    Element, Elements, ExtrudeDirection, ExtrudeFacesParameters, Grouping, InsertLoopParameters, Invariant,
    LoopSpacing, MirrorSymmetryParameters, Motion, NoGeometry, Parameter, RadialSymmetryParameters,
    SetPositionParameters, Site, StraightenParameters, Symmetry, SymmetryKind, TransformParameters, TransformSpace,
};

fn move_vertex(vertex: CageVertexId, offset: Vec3) -> CageOp {
    CageOp::Transform(TransformParameters {
        elements: Elements {
            vertices: vec![vertex],
            ..Elements::default()
        },
        motion: Motion::Translation { offset },
        soft: None,
        space: TransformSpace::World,
    })
}

/// A vertex of the domain strictly inside it, not near a bounding plane.
fn inner_vertex(cage: &Cage) -> CageVertexId {
    let group = cage.symmetries()[0].kind().group();
    cage.vertices()
        .find(|(_, v)| {
            matches!(group.site(v.position()), Site::Interior)
                && v.position().dist(Vec3::new(v.position().x, v.position().y, 0.0)) > 0.0
        })
        .map(|(id, _)| id)
        .expect("a vertex inside the domain")
}

fn fixtures() -> Vec<(&'static str, Cage)> {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    let wheel = tube(12, 3);
    vec![
        ("one plane", mirrored(&whole, 1)),
        ("three planes", mirrored(&whole, 3)),
        ("three sectors", turned(&wheel, 3)),
        ("six sectors", turned(&wheel, 6)),
    ]
}

#[test]
fn an_operation_that_only_moves_vertices_gives_the_same_cage_on_the_domain_and_on_the_expanded_cage() {
    for (name, domain) in fixtures() {
        let vertex = inner_vertex(&domain);
        let op = move_vertex(vertex, Vec3::new(0.0, 0.0, 0.0625));
        let fast = domain.apply(&op, &NoGeometry).expect("a move");
        let expansion = domain.expansion().expect("expandable");
        let general = domain
            .apply_on_expansion(&op, &[], &expansion, &NoGeometry)
            .expect("a move on the expanded cage");
        assert_eq!(snapshot(&fast.cage), snapshot(&general.cage), "{name}");
        assert_eq!(fast.cage.symmetries(), general.cage.symmetries(), "{name}");
    }
}

#[test]
fn symmetric_results_are_bitwise_mirrored() {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    let domain = mirrored(&whole, 3);
    let face = domain
        .faces()
        .map(|(id, _)| id)
        .find(|&face| {
            let group = domain.symmetries()[0].kind().group();
            domain
                .face(face)
                .corners()
                .iter()
                .filter(|&&c| !matches!(group.site(domain.vertex(c).position()), Site::Interior))
                .count()
                == 2
        })
        .expect("a face at the seam");
    let result = apply(
        &domain,
        CageOp::ExtrudeFaces(ExtrudeFacesParameters {
            faces: vec![face],
            grouping: Grouping::Region,
            direction: ExtrudeDirection::Normal,
            distance: 0.3,
        }),
    )
    .cage;
    let expansion = result.expansion().expect("expandable");
    let position = |element: Option<Element>| match element {
        Some(Element::Vertex(v)) => expansion.cage().vertex(v).position(),
        other => panic!("a vertex, got {other:?}"),
    };
    for (id, vertex) in result.vertices() {
        let p = vertex.position();
        let source = Element::Vertex(id);
        assert_eq!(position(expansion.image(source, 1)), Vec3::new(-p.x, p.y, p.z));
        assert_eq!(position(expansion.image(source, 2)), Vec3::new(p.x, -p.y, p.z));
        assert_eq!(position(expansion.image(source, 4)), Vec3::new(p.x, p.y, 2.0 - p.z));
    }
}

#[test]
fn the_check_finds_a_domain_vertex_outside_its_domain_and_one_off_its_plane() {
    let whole = centred_box([4.0, 2.0, 2.0], [4, 2, 2]);
    let domain = mirrored(&whole, 1);
    assert_eq!(domain.check(), Ok(()));
    let outside = inner_vertex(&domain);
    let mut builder = CageBuilder::new(&domain);
    builder.set_position(outside, Vec3::new(-1.0, 0.5, 0.5));
    let broken = builder.finish().cage;
    assert_eq!(broken.check(), Err(CageError::SymmetryVertexOutside(outside)));
    assert_eq!(
        broken.check().expect_err("a violation").invariant(),
        Some(Invariant::Symmetry)
    );
    // A vertex within the linear resolution of the plane but not on it.
    let on_plane = domain
        .vertices()
        .find(|(_, v)| v.position().x == 0.0)
        .map(|(id, v)| (id, v.position()))
        .expect("a vertex on the plane");
    let mut builder = CageBuilder::new(&domain);
    builder.set_position(on_plane.0, on_plane.1 + Vec3::new(3e-6, 0.0, 0.0));
    assert_eq!(
        builder.finish().cage.check(),
        Err(CageError::SymmetryVertexOffPlane(on_plane.0))
    );
}

#[test]
fn the_check_finds_a_partner_that_is_not_the_exact_turn_of_its_vertex() {
    let domain = turned(&tube(12, 2), 3);
    let group = domain.symmetries()[0].kind().group();
    let second = domain
        .vertices()
        .find(|(_, v)| matches!(group.site(v.position()), Site::Second))
        .map(|(id, v)| (id, v.position()))
        .expect("a vertex on the second half-plane");
    let mut builder = CageBuilder::new(&domain);
    builder.set_position(second.0, second.1 + Vec3::new(0.0, 0.0, 1e-9));
    assert_eq!(builder.finish().cage.check(), Err(CageError::SymmetryBroken(second.0)));
}

#[test]
fn a_cage_whose_symmetry_is_malformed_is_refused_by_the_check() {
    let whole = centred_box([4.0, 2.0, 2.0], [4, 2, 2]);
    let kind = SymmetryKind::mirror(&planes(1)).expect("one plane");
    // An anchor that is no face.
    let missing = mirrored(&whole, 1).with_symmetries(vec![Symmetry::new(9999, kind.clone())]);
    assert_eq!(missing.check(), Err(CageError::SymmetryAnchorMissing(9999)));
    // Two symmetries in one component.
    let domain = mirrored(&whole, 1);
    let anchor = domain.symmetries()[0].component();
    let twice = domain.clone().with_symmetries(vec![
        Symmetry::new(anchor, kind.clone()),
        Symmetry::new(anchor, kind.clone()),
    ]);
    assert!(matches!(twice.check(), Err(CageError::SymmetryOverlap(_))));
    // A face in the plane coincides with its image.
    let mut builder = CageBuilder::new(&Cage::new());
    let corners = [Vec3::ZERO, Vec3::Y, Vec3::new(0.0, 1.0, 1.0), Vec3::Z].map(|p| builder.add_vertex(p));
    builder.add_face(&corners);
    let flat = builder
        .finish()
        .cage
        .with_symmetries(vec![Symmetry::new(1, kind.clone())]);
    assert!(matches!(flat.check(), Err(CageError::SymmetryFaceInPlane(_))));
    // Two faces of the domain on one edge of the plane: the expanded edge would have four faces.
    let mut builder = CageBuilder::new(&Cage::new());
    let [a, b, c, d] =
        [Vec3::ZERO, Vec3::Y, Vec3::new(1.0, 0.0, 0.5), Vec3::new(1.0, 1.0, -0.5)].map(|p| builder.add_vertex(p));
    builder.add_face(&[a, c, b]);
    builder.add_face(&[a, b, d]);
    let fin = builder.finish().cage.with_symmetries(vec![Symmetry::new(1, kind)]);
    assert!(fin.check_symmetries().is_err());
    assert!(matches!(fin.check(), Err(CageError::SymmetryNotExpandable(_))));
}

#[test]
fn the_tools_refuse_what_cannot_be_a_symmetry() {
    let whole = centred_box([4.0, 2.0, 2.0], [4, 2, 2]);
    let face = first_face(&whole);
    let mirror = |planes: Vec<Plane>| {
        CageOp::MirrorSymmetry(MirrorSymmetryParameters {
            faces: vec![face],
            planes,
        })
    };
    let oblique = plane(Vec3::ZERO, Vec3::new(1.0, 1.0, 0.0));
    assert_eq!(
        fails(&whole, mirror(vec![plane(Vec3::ZERO, Vec3::X), oblique])),
        CageError::PlanesNotPerpendicular
    );
    assert_eq!(
        fails(&whole, mirror(Vec::new())),
        CageError::CountOutOfRange(Parameter::Planes)
    );
    let four = vec![
        plane(Vec3::ZERO, Vec3::X),
        plane(Vec3::ZERO, Vec3::Y),
        plane(Vec3::ZERO, Vec3::Z),
        plane(Vec3::ZERO, Vec3::X),
    ];
    assert_eq!(
        fails(&whole, mirror(four)),
        CageError::CountOutOfRange(Parameter::Planes)
    );
    assert_eq!(
        fails(
            &whole,
            CageOp::MirrorSymmetry(MirrorSymmetryParameters {
                faces: Vec::new(),
                planes: planes(1)
            })
        ),
        CageError::TooFewElements { needed: 1 }
    );
    // Nothing of the box lies on the side the normal points to.
    let beyond = plane(Vec3::new(5.0, 0.0, 0.0), Vec3::X);
    assert_eq!(fails(&whole, mirror(vec![beyond])), CageError::NothingKept(face));
    let radial = |count: u32| {
        CageOp::RadialSymmetry(RadialSymmetryParameters {
            faces: vec![face],
            axis: Frame::WORLD,
            count,
        })
    };
    assert_eq!(fails(&whole, radial(1)), CageError::CountOutOfRange(Parameter::Count));
    assert_eq!(fails(&whole, radial(65)), CageError::CountOutOfRange(Parameter::Count));
}

#[test]
fn a_radial_symmetry_of_a_cage_that_is_not_symmetric_fails_with_the_vertex_without_a_partner() {
    let regular = tube(12, 2);
    // A vertex on the second half-plane (120° for three sectors) lifted: its turn back meets no vertex of the first.
    let (lifted, position) = regular
        .vertices()
        .find(|(_, v)| v.position().z == 1.0 && v.position().y > 1.0 && v.position().x < -0.9)
        .map(|(id, v)| (id, v.position()))
        .expect("a vertex on the second half-plane");
    let mut builder = CageBuilder::new(&regular);
    builder.set_position(lifted, position + Vec3::new(0.0, 0.0, 0.01));
    let irregular = builder.finish().cage;
    let op = CageOp::RadialSymmetry(RadialSymmetryParameters {
        faces: vec![first_face(&irregular)],
        axis: Frame::WORLD,
        count: 3,
    });
    assert!(matches!(fails(&irregular, op), CageError::SymmetryBroken(_)));
}

#[test]
fn an_image_an_element_does_not_have_is_refused() {
    let domain = mirrored(&centred_box([4.0, 2.0, 2.0], [4, 2, 2]), 1);
    let vertex = inner_vertex(&domain);
    let op = move_vertex(vertex, Vec3::ZERO);
    assert_eq!(
        domain.apply_images(&op, &[2], &NoGeometry).err(),
        Some(CageError::NoSuchImage(Element::Vertex(vertex)))
    );
    // A cage without symmetry has no image beyond the first.
    let plain = centred_box([4.0, 2.0, 2.0], [4, 2, 2]);
    let plain_vertex = plain.vertices().next().expect("a vertex").0;
    assert_eq!(
        plain
            .apply_images(&move_vertex(plain_vertex, Vec3::ZERO), &[1], &NoGeometry)
            .err(),
        Some(CageError::NoSuchImage(Element::Vertex(plain_vertex)))
    );
}

#[test]
fn a_coordinate_set_on_an_image_is_carried_by_the_axes_or_refused() {
    let domain = mirrored(&centred_box([4.0, 4.0, 2.0], [4, 4, 2]), 1);
    let vertex = inner_vertex(&domain);
    let set_x = |value: f64| {
        CageOp::SetPosition(SetPositionParameters {
            vertices: vec![vertex],
            coordinates: [Some(Coordinate::Value(value)), None, None],
        })
    };
    // The image is at x = −1: the source is at x = 1.
    let on_image = domain.apply_images(&set_x(-1.5), &[1], &NoGeometry).expect("carried");
    let on_source = apply(&domain, set_x(1.5));
    assert_eq!(snapshot(&on_image.cage), snapshot(&on_source.cage));
    // Three sectors turn the x axis into no axis.
    let wheel = turned(&tube(12, 2), 3);
    let vertex = inner_vertex(&wheel);
    let op = CageOp::SetPosition(SetPositionParameters {
        vertices: vec![vertex],
        coordinates: [Some(Coordinate::Value(1.0)), None, None],
    });
    assert_eq!(
        wheel.apply_images(&op, &[1], &NoGeometry).err(),
        Some(CageError::NotMappable(Parameter::Coordinate))
    );
}

#[test]
fn the_anchor_of_a_component_follows_its_smallest_face() {
    let whole = centred_box([4.0, 2.0, 2.0], [4, 2, 2]);
    let domain = mirrored(&whole, 1);
    let anchor = domain.symmetries()[0].component();
    let anchor_face = domain.face_by_number(anchor).expect("the anchor face");
    assert_eq!(anchor, domain.faces().map(|(_, f)| f.number()).min().expect("a face"));
    let result = apply(
        &domain,
        CageOp::Delete(DeleteParameters {
            elements: Elements {
                faces: vec![anchor_face],
                ..Elements::default()
            },
        }),
    )
    .cage;
    assert!(result.face_by_number(anchor).is_none());
    assert_eq!(result.symmetries().len(), 1);
    assert_eq!(
        result.symmetries()[0].component(),
        result.faces().map(|(_, f)| f.number()).min().expect("a face")
    );
    assert_eq!(result.check(), Ok(()));
}

#[test]
fn new_elements_are_numbered_as_if_the_operation_had_run_on_the_domain_alone() {
    let domain = mirrored(&centred_box([4.0, 4.0, 2.0], [4, 1, 2]), 1);
    let group = domain.symmetries()[0].kind().group();
    let (edge, _) = domain
        .edges()
        .find(|(_, e)| {
            let [a, b] = e.vertices().map(|v| domain.vertex(v).position());
            (b - a).cross(Vec3::Y).length() < 1e-9
                && e.vertices()
                    .iter()
                    .all(|&v| matches!(group.site(domain.vertex(v).position()), Site::Interior))
        })
        .expect("an edge");
    let applied = apply(
        &domain,
        CageOp::InsertLoop(InsertLoopParameters {
            edge,
            count: 1,
            spacing: LoopSpacing::Equal,
        }),
    );
    let first_new = domain.next_number(crate::ElementKind::Vertex);
    let mut numbers: Vec<u32> = applied
        .created
        .vertices
        .iter()
        .map(|&v| applied.cage.vertex(v).number())
        .collect();
    numbers.sort_unstable();
    assert!(!numbers.is_empty());
    assert_eq!(
        numbers,
        (first_new..first_new + numbers.len() as u32).collect::<Vec<_>>()
    );
    assert_eq!(
        applied.cage.next_number(crate::ElementKind::Vertex),
        first_new + numbers.len() as u32
    );
}

#[test]
fn a_cage_beside_the_symmetric_component_is_not_touched() {
    let domain = mirrored(&centred_box([4.0, 2.0, 2.0], [4, 2, 2]), 1);
    let both = apply(
        &domain,
        crate::ops_test_support::plane_op(Vec3::new(10.0, 10.0, 0.0), 2.0, 2.0, [2, 2]),
    )
    .cage;
    assert_eq!(both.symmetries(), domain.symmetries());
    let sheet_vertex = both
        .vertices()
        .find(|(_, v)| v.position().x > 9.0)
        .map(|(id, _)| id)
        .expect("a vertex of the sheet");
    let moved = apply(&both, move_vertex(sheet_vertex, Vec3::new(0.0, 0.0, 1.0))).cage;
    assert_eq!(moved.symmetries(), domain.symmetries());
    assert_eq!(moved.check(), Ok(()));
    // Everything of the symmetric component is as it was.
    let before = snapshot(&both);
    let after = snapshot(&moved);
    assert_eq!(before.faces, after.faces);
    let unchanged = before
        .vertices
        .iter()
        .filter(|vertex| vertex.1.x < 9.0)
        .all(|vertex| after.vertices.contains(vertex));
    assert!(unchanged);
}

#[test]
fn joining_components_with_different_symmetries_is_a_conflict() {
    // A sheet symmetric about x = 0 and a sheet symmetric about y = 0, joined by a bridge.
    let a = sheet(2.0, 2.0, [2, 2]);
    let b = sheet(2.0, 2.0, [2, 2]);
    let _ = (a, b);
    let mut builder = CageBuilder::new(&Cage::new());
    let [a0, a1, a2, a3] = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    ]
    .map(|p| builder.add_vertex(p));
    builder.add_face(&[a0, a1, a2, a3]);
    let [b0, b1, b2, b3] = [
        Vec3::new(0.0, 0.0, 3.0),
        Vec3::new(1.0, 0.0, 3.0),
        Vec3::new(1.0, 1.0, 3.0),
        Vec3::new(0.0, 1.0, 3.0),
    ]
    .map(|p| builder.add_vertex(p));
    builder.add_face(&[b3, b2, b1, b0]);
    let cage = builder.finish().cage;
    let face_a = cage.face_by_number(1).expect("the first face");
    let face_b = cage.face_by_number(2).expect("the second face");
    let by_x = apply(
        &cage,
        CageOp::MirrorSymmetry(MirrorSymmetryParameters {
            faces: vec![face_a],
            planes: vec![plane(Vec3::ZERO, Vec3::X)],
        }),
    )
    .cage;
    let both = apply(
        &by_x,
        CageOp::MirrorSymmetry(MirrorSymmetryParameters {
            faces: vec![face_b],
            planes: vec![plane(Vec3::ZERO, Vec3::Y)],
        }),
    )
    .cage;
    assert_eq!(both.symmetries().len(), 2);
    // The two sheets face each other; a bridge between a boundary chain of each joins them.
    let chain = |positions: [Vec3; 2]| {
        positions
            .map(|p| {
                both.vertices()
                    .find(|(_, v)| v.position() == p)
                    .map(|(id, _)| id)
                    .expect("a vertex")
            })
            .to_vec()
    };
    let op = CageOp::Bridge(BridgeParameters {
        first: BridgeSide::Chain(chain([Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.0)])),
        second: BridgeSide::Chain(chain([Vec3::new(1.0, 1.0, 3.0), Vec3::new(1.0, 0.0, 3.0)])),
        segments: 1,
        twist: 0,
    });
    let error = both.apply(&op, &NoGeometry).err();
    assert!(matches!(error, Some(CageError::SymmetryConflict(_))), "{error:?}");
}

#[test]
fn a_straighten_on_an_image_carries_the_line_with_it() {
    let domain = mirrored(&centred_box([4.0, 4.0, 2.0], [4, 4, 2]), 1);
    let vertex = inner_vertex(&domain);
    let line = |origin: Vec3| Line::new(origin, Vec3::Z);
    let op = |origin: Vec3| {
        CageOp::Straighten(StraightenParameters {
            vertices: vec![vertex],
            line: Some(line(origin)),
        })
    };
    let on_image = domain
        .apply_images(&op(Vec3::new(-1.0, 1.0, 0.0)), &[1], &NoGeometry)
        .expect("carried");
    let on_source = apply(&domain, op(Vec3::new(1.0, 1.0, 0.0)));
    assert_eq!(snapshot(&on_image.cage), snapshot(&on_source.cage));
    let _ = expanded(&on_image.cage);
    let _ = signature(&on_image.cage);
}
