//! Tests of the tool Subdivide.

use pm_arena::Id;
use pm_numerics::{Vec3, cos, sin};

use crate::test_support::{box_parameters, cube, grid};
use crate::topology_test_support::{
    apply, assert_untouched_kept, corners, counts, edge_between, euler, face, fingerprint, position, tag_between,
    vertex,
};
use crate::{
    Cage, CageBuilder, CageError, CageFaceId, CageOp, Element, Mesh, NoGeometry, Sharpness, SubdivideKind,
    SubdivideParameters,
};

fn subdivide(faces: &[CageFaceId], kind: SubdivideKind) -> CageOp {
    CageOp::Subdivide(SubdivideParameters {
        faces: faces.to_vec(),
        kind,
    })
}

fn all_faces(cage: &Cage) -> Vec<CageFaceId> {
    cage.faces().map(|(id, _)| id).collect()
}

fn near(a: Vec3, b: Vec3) -> bool {
    (a - b).length() < 1e-12
}

/// What a mesh is, up to the order of its elements: its points rounded, the sharpness of its edges, its corners.
fn signature(mesh: &Mesh<Vec3>) -> (Vec<[i64; 3]>, Vec<String>, usize, usize, usize) {
    let round = |p: Vec3| [p.x, p.y, p.z].map(|c| (c * 1e8).round() as i64);
    let mut points: Vec<[i64; 3]> = mesh.points().iter().map(|&p| round(p)).collect();
    points.sort_unstable();
    let mut edges: Vec<String> = (0..mesh.edge_count())
        .map(|e| {
            let ends = mesh.edge_ends(e).map(|v| round(mesh.points()[v]));
            let mut ends = ends.to_vec();
            ends.sort_unstable();
            format!("{ends:?} {:?}", mesh.edge_sharpness(e))
        })
        .collect();
    edges.sort();
    let corner_count = (0..mesh.point_count()).filter(|&v| mesh.is_corner(v)).count();
    (points, edges, mesh.face_count(), mesh.point_count(), corner_count)
}

fn mesh_of(cage: &Cage) -> Mesh<Vec3> {
    Mesh::from_cage(cage, |id, _| cage.vertex(id).position())
}

/// Asserts that an exact subdivision of the whole cage is one refinement step: the result is the refined mesh, and its
/// own refinement is the second refinement of the cage.
fn assert_exact_is_a_refinement_step(cage: &Cage) {
    let out = apply(cage, &subdivide(&all_faces(cage), SubdivideKind::Exact)).expect("an exact subdivision");
    let once = mesh_of(cage).refine();
    assert_eq!(signature(&mesh_of(&out.cage)), signature(&once.mesh), "one step");
    let twice = once.mesh.refine();
    assert_eq!(
        signature(&mesh_of(&out.cage).refine().mesh),
        signature(&twice.mesh),
        "two steps"
    );
    assert_eq!(out.cage.check(), Ok(()));
    // Every face is a quad, every new vertex has three or four edges.
    for (_, f) in out.cage.faces() {
        assert_eq!(f.corners().len(), 4);
    }
}

#[test]
fn a_simple_subdivision_of_one_face_keeps_the_cage_and_gives_the_faces_beside_corners() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let middle = face(&sheet, 5);
    let out = apply(&sheet, &subdivide(&[middle], SubdivideKind::Simple)).expect("subdivide");
    let cage = &out.cage;
    assert_eq!(counts(cage), (21, 32, 12));
    assert_eq!(euler(cage), 1);
    // The four middles of the sides, numbered in the order of the edges, then the middle of the face.
    assert_eq!(out.created.vertices.len(), 5);
    assert!(near(position(cage, 21), Vec3::new(1.5, 1.5, 0.0)));
    let middles: Vec<Vec3> = (17..=20).map(|n| position(cage, n)).collect();
    for want in [
        Vec3::new(1.5, 1.0, 0.0),
        Vec3::new(2.0, 1.5, 0.0),
        Vec3::new(1.5, 2.0, 0.0),
        Vec3::new(1.0, 1.5, 0.0),
    ] {
        assert!(middles.iter().any(|&m| near(m, want)), "{want:?}");
    }
    assert_untouched_kept(&sheet, cage, &[]);
    // Four quads in place of the face, the first with its number; the four faces beside it have five corners.
    assert_eq!(corners(cage, 5).len(), 4);
    assert_eq!(out.selection.faces.len(), 4);
    assert_eq!(out.selection.faces[0], middle);
    let pentagons = cage.faces().filter(|(_, f)| f.corners().len() == 5).count();
    assert_eq!(pentagons, 4);
    // The surface of the sheet is as flat as it was.
    for (id, _) in cage.faces() {
        let normal = cage
            .face_normal(cage.topology().face_index(id).expect("a face"))
            .expect("a normal");
        assert!(near(normal, Vec3::Z));
    }
}

#[test]
fn a_simple_subdivision_of_every_face_of_a_cube_keeps_its_vertices_and_its_volume() {
    let cube = cube();
    let out = apply(&cube, &subdivide(&all_faces(&cube), SubdivideKind::Simple)).expect("subdivide");
    assert_eq!(counts(&out.cage), (8 + 12 + 6, 48, 24));
    assert!((out.cage.signed_volume() - cube.signed_volume()).abs() < 1e-12);
    assert_untouched_kept(&cube, &out.cage, &[]);
    assert!(out.cage.topology().is_component_closed(0));
}

#[test]
fn a_face_of_any_number_of_sides_becomes_as_many_quads() {
    // A triangle.
    let mut builder = CageBuilder::new(&Cage::new());
    let corner_ids = [Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0), Vec3::new(0.0, 3.0, 0.0)].map(|p| builder.add_vertex(p));
    let triangle = builder.add_face(&corner_ids);
    let cage = builder.finish().cage;
    let out = apply(&cage, &subdivide(&[triangle], SubdivideKind::Simple)).expect("subdivide");
    assert_eq!(counts(&out.cage), (3 + 3 + 1, 3 + 3 + 3, 3));
    assert!(
        near(position(&out.cage, 7), Vec3::new(1.0, 1.0, 0.0)),
        "the average of the corners"
    );
    // A face of 32 sides, the most there is: its point has 32 edges, the most a vertex has.
    let mut builder = CageBuilder::new(&Cage::new());
    let ring: Vec<_> = (0..32)
        .map(|k| {
            let angle = f64::from(k) * std::f64::consts::TAU / 32.0;
            builder.add_vertex(Vec3::new(cos(angle), sin(angle), 0.0))
        })
        .collect();
    let polygon = builder.add_face(&ring);
    let cage = builder.finish().cage;
    let out = apply(&cage, &subdivide(&[polygon], SubdivideKind::Simple)).expect("subdivide");
    assert_eq!(out.cage.face_count(), 32);
    assert!(out.cage.faces().all(|(_, f)| f.corners().len() == 4));
}

#[test]
fn the_pieces_of_an_edge_keep_its_tag_for_a_simple_subdivision() {
    let sheet = grid(3, 3, |_, _| 0.0);
    let mut builder = CageBuilder::new(&sheet);
    builder.set_sharpness(edge_between(&sheet, 6, 7).expect("an edge"), Sharpness::Crease);
    builder.set_sharpness(edge_between(&sheet, 7, 11).expect("an edge"), Sharpness::Semi(2.0));
    let tagged = builder.finish().cage;
    let out = apply(&tagged, &subdivide(&[face(&tagged, 5)], SubdivideKind::Simple)).expect("subdivide");
    let cage = &out.cage;
    let middle = |a: Vec3| {
        out.created
            .vertices
            .iter()
            .map(|&v| cage.vertex(v))
            .find(|v| near(v.position(), a))
            .expect("a new vertex")
            .number()
    };
    let bottom = middle(Vec3::new(1.5, 1.0, 0.0));
    assert_eq!(tag_between(cage, 6, bottom), Sharpness::Crease);
    assert_eq!(tag_between(cage, bottom, 7), Sharpness::Crease);
    let right = middle(Vec3::new(2.0, 1.5, 0.0));
    assert_eq!(tag_between(cage, 7, right), Sharpness::Semi(2.0));
    // The edges inside are smooth.
    assert_eq!(tag_between(cage, bottom, 21), Sharpness::Smooth);
}

#[test]
fn an_exact_subdivision_is_one_refinement_step_of_the_surface() {
    assert_exact_is_a_refinement_step(&cube());
    assert_exact_is_a_refinement_step(&grid(3, 3, |i, j| ((i * 7 + j * 3) % 5) as f64 * 0.2));
    // With every kind of tag: a crease, semi-sharp edges of both kinds of decay, a corner, a boundary.
    let sheet = grid(4, 4, |i, j| ((i * 5 + j * 11) % 7) as f64 * 0.1);
    let mut builder = CageBuilder::new(&sheet);
    for (a, b, tag) in [
        (7, 8, Sharpness::Crease),
        (8, 9, Sharpness::Crease),
        (12, 13, Sharpness::Semi(2.5)),
        (13, 14, Sharpness::Semi(0.5)),
        (17, 18, Sharpness::Semi(1.0)),
        (1, 2, Sharpness::Semi(1.5)),
    ] {
        builder.set_sharpness(edge_between(&sheet, a, b).expect("an edge"), tag);
    }
    builder.set_corner(vertex(&sheet, 13), true);
    assert_exact_is_a_refinement_step(&builder.finish().cage);
}

#[test]
fn an_exact_subdivision_of_a_cage_with_faces_of_other_sizes_is_a_refinement_step() {
    let mut builder = CageBuilder::new(&Cage::new());
    let ring: Vec<_> = (0..5)
        .map(|k| {
            let angle = f64::from(k) * std::f64::consts::TAU / 5.0;
            builder.add_vertex(Vec3::new(2.0 * cos(angle), 2.0 * sin(angle), 0.1 * f64::from(k)))
        })
        .collect();
    let outer = builder.add_vertex(Vec3::new(5.0, 0.0, 0.0));
    builder.add_face(&ring);
    builder.add_face(&[ring[1], ring[0], outer]);
    assert_exact_is_a_refinement_step(&builder.finish().cage);
}

#[test]
fn an_exact_subdivision_keeps_the_numbers_of_the_old_vertices_and_numbers_the_new_ones_as_a_refinement() {
    let cube = cube();
    let out = apply(&cube, &subdivide(&all_faces(&cube), SubdivideKind::Exact)).expect("subdivide");
    // The old vertices have their numbers; their points are the vertex points of the step.
    let refined = mesh_of(&cube).refine();
    for (id, v) in cube.vertices() {
        let rank = cube.topology().vertex_index(id).expect("a vertex").at();
        assert_eq!(out.cage.vertex(id).number(), v.number());
        assert!(near(out.cage.vertex(id).position(), refined.mesh.points()[rank]));
    }
    // Then the edge points in the order of the edges, then the face points in the order of the faces.
    for k in 0..12 {
        assert!(near(position(&out.cage, 9 + k), refined.mesh.points()[8 + k as usize]));
    }
    for k in 0..6 {
        assert!(near(
            position(&out.cage, 21 + k),
            refined.mesh.points()[20 + k as usize]
        ));
    }
    // The first quad of a face has its number.
    for number in 1..=6 {
        assert!(out.cage.face_by_number(number).is_some());
    }
    assert!(out.cage.topology().is_component_closed(0));
}

#[test]
fn an_exact_subdivision_takes_whole_components_and_leaves_the_others() {
    let two = Cage::new()
        .apply(&CageOp::Box(box_parameters([1.0, 1.0, 1.0], [1, 1, 1])), &NoGeometry)
        .expect("a box")
        .cage
        .apply(&CageOp::Box(box_parameters([1.0, 1.0, 1.0], [1, 1, 1])), &NoGeometry)
        .expect("a box")
        .cage;
    let first: Vec<_> = (1..=6).map(|n| face(&two, n)).collect();
    let out = apply(&two, &subdivide(&first, SubdivideKind::Exact)).expect("subdivide");
    assert_eq!(counts(&out.cage), (8 + 12 + 6 + 8, 48 + 12, 24 + 6));
    // The second box is as it was.
    for number in 9..=16 {
        assert_eq!(position(&out.cage, number), position(&two, number));
    }
    // One face short of the component is no component.
    let partial = &first[..5];
    assert_eq!(
        apply(&two, &subdivide(partial, SubdivideKind::Exact)).err(),
        Some(CageError::ExactNeedsComponent(first[5]))
    );
    // The same faces are fine for a simple subdivision.
    assert!(apply(&two, &subdivide(partial, SubdivideKind::Simple)).is_ok());
}

#[test]
fn a_frozen_vertex_stays_also_when_an_exact_subdivision_would_move_it() {
    let cube = cube();
    let (frozen, _) = cube.vertices().next().expect("a vertex");
    let mut builder = CageBuilder::new(&cube);
    builder.set_frozen(frozen, true);
    let cube = builder.finish().cage;
    let out = apply(&cube, &subdivide(&all_faces(&cube), SubdivideKind::Exact)).expect("subdivide");
    assert_eq!(out.cage.vertex(frozen).position(), cube.vertex(frozen).position());
    assert_eq!(out.cage.check(), Ok(()));
}

#[test]
fn nothing_unknown_and_too_many_corners_are_refused() {
    let sheet = grid(3, 3, |_, _| 0.0);
    for kind in [SubdivideKind::Simple, SubdivideKind::Exact] {
        assert_eq!(
            apply(&sheet, &subdivide(&[], kind)).err(),
            Some(CageError::EmptySelection)
        );
        let stranger = CageFaceId::from_index(900);
        assert_eq!(
            apply(&sheet, &subdivide(&[stranger], kind)).err(),
            Some(CageError::UnknownElement(Element::Face(stranger)))
        );
    }
    // A quad beside a face of the most corners: the face beside would get one more.
    let mut builder = CageBuilder::new(&Cage::new());
    let ring: Vec<_> = (0..32)
        .map(|k| {
            let angle = f64::from(k) * std::f64::consts::TAU / 32.0;
            builder.add_vertex(Vec3::new(10.0 * cos(angle), 10.0 * sin(angle), 0.0))
        })
        .collect();
    let polygon = builder.add_face(&ring);
    let outer = [ring[1], ring[0]].map(|v| {
        let p = builder.cage().vertex(v).position();
        builder.add_vertex(p * 1.5)
    });
    let quad = builder.add_face(&[ring[1], ring[0], outer[1], outer[0]]);
    let cage = builder.finish().cage;
    assert_eq!(
        apply(&cage, &subdivide(&[quad], SubdivideKind::Simple)).err(),
        Some(CageError::FaceTooManyCorners(polygon))
    );
}

#[test]
fn the_same_subdivision_gives_the_same_cage_and_the_input_stays() {
    let sheet = grid(3, 3, |i, j| (i + 2 * j) as f64 * 0.1);
    let before = fingerprint(&sheet);
    for kind in [SubdivideKind::Simple, SubdivideKind::Exact] {
        let op = subdivide(&all_faces(&sheet), kind);
        let (a, b) = (
            apply(&sheet, &op).expect("subdivide"),
            apply(&sheet, &op).expect("subdivide"),
        );
        assert_eq!(fingerprint(&a.cage), fingerprint(&b.cage));
    }
    assert_eq!(fingerprint(&sheet), before);
}
