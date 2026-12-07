//! Tests of the tools Box and Plane and of `Cage::apply`.

use pm_arena::Id;
use pm_geometry::Frame;
use pm_numerics::{Box3, Vec3};

use crate::test_support::{box_parameters, cube};
use crate::{
    Anchor, Cage, CageError, CageOp, ElementKind, FACES_PER_DIRECTION_MAX, NoGeometry, Parameter, Placement,
    PlaneParameters,
};

fn apply(cage: &Cage, op: &CageOp) -> Result<crate::Applied, CageError> {
    cage.apply(op, &NoGeometry)
}

fn plane_parameters(size: [f64; 2], faces: [u32; 2]) -> PlaneParameters {
    PlaneParameters {
        placement: Placement {
            frame: Frame::WORLD,
            anchor: Anchor::Corner,
        },
        length: size[0],
        width: size[1],
        faces,
    }
}

/// A frame at `origin` with the axes turned a quarter about z and then reflected in z: left-handed.
fn mirrored_frame() -> Frame {
    Frame::from_axes(Vec3::new(1.0, 2.0, 3.0), Vec3::Y, Vec3::X, Vec3::Z)
}

#[test]
fn a_box_has_the_counts_of_its_lattice_and_is_one_closed_component() {
    for (faces, vertices, edges, quads) in [([1, 1, 1], 8, 12, 6), ([2, 3, 4], 54, 104, 52), ([1, 2, 1], 12, 20, 10)] {
        let applied = apply(&Cage::new(), &CageOp::Box(box_parameters([2.0, 3.0, 4.0], faces))).expect("a box");
        let cage = applied.cage;
        assert_eq!(
            (cage.vertex_count(), cage.edge_count(), cage.face_count()),
            (vertices, edges, quads),
            "{faces:?}"
        );
        assert_eq!(cage.check(), Ok(()));
        let topology = cage.topology();
        assert_eq!((topology.component_count(), topology.is_component_closed(0)), (1, true));
        // Euler: a sphere.
        assert_eq!(vertices + quads, edges + 2);
        assert_eq!(applied.created.vertices.len(), vertices);
        assert_eq!(applied.created.edges.len(), edges);
        assert_eq!(applied.created.faces.len(), quads);
        assert_eq!(applied.selection.faces, applied.created.faces);
    }
}

#[test]
fn the_faces_of_a_box_point_outward() {
    let cage = apply(&Cage::new(), &CageOp::Box(box_parameters([2.0, 3.0, 4.0], [2, 3, 1])))
        .expect("a box")
        .cage;
    assert!((cage.signed_volume() - 24.0).abs() < 1e-9);
    // Every face normal points away from the centre of the box.
    let centre = Vec3::new(1.0, 1.5, 2.0);
    for (_, face) in cage.faces() {
        let [a, b, c, d] = [0, 1, 2, 3].map(|k| cage.vertex(face.corners()[k]).position());
        let normal = (c - a).cross(d - b);
        let middle = (a + b + c + d) * 0.25;
        assert!(normal.dot(middle - centre) > 0.0, "{face:?}");
    }
}

#[test]
fn a_box_fills_the_extent_its_anchor_and_frame_say() {
    let corner = apply(&Cage::new(), &CageOp::Box(box_parameters([2.0, 3.0, 4.0], [2, 2, 2])))
        .expect("a box")
        .cage;
    let extent = |cage: &Cage| Box3::from_points(cage.vertices().map(|(_, v)| v.position()));
    assert_eq!(extent(&corner), Box3::new(Vec3::ZERO, Vec3::new(2.0, 3.0, 4.0)));

    let mut parameters = box_parameters([2.0, 3.0, 4.0], [2, 2, 2]);
    parameters.placement.anchor = Anchor::Centre;
    let centred = apply(&Cage::new(), &CageOp::Box(parameters)).expect("a box").cage;
    assert_eq!(
        extent(&centred),
        Box3::new(Vec3::new(-1.0, -1.5, 0.0), Vec3::new(1.0, 1.5, 4.0))
    );

    // The frame turns the box: its length runs along the world y axis, its width against the x axis.
    let frame = Frame::new(Vec3::new(10.0, 0.0, 0.0), Vec3::Z, Vec3::Y).expect("a frame");
    parameters.placement = Placement {
        frame,
        anchor: Anchor::Corner,
    };
    let placed = apply(&Cage::new(), &CageOp::Box(parameters)).expect("a box").cage;
    let b = extent(&placed);
    assert!((b.max - b.min - Vec3::new(3.0, 2.0, 4.0)).length() < 1e-12, "{b:?}");
    assert!((b.min - Vec3::new(7.0, 0.0, 0.0)).length() < 1e-12, "{b:?}");
    assert!((placed.signed_volume() - 24.0).abs() < 1e-9);
}

#[test]
fn a_box_in_a_left_handed_frame_still_points_outward() {
    let mut parameters = box_parameters([2.0, 3.0, 4.0], [1, 2, 1]);
    parameters.placement.frame = mirrored_frame();
    assert!(parameters.placement.reverses_faces());
    let cage = apply(&Cage::new(), &CageOp::Box(parameters)).expect("a box").cage;
    assert_eq!(cage.check(), Ok(()));
    assert!(cage.signed_volume() > 0.0);
    assert!((cage.signed_volume() - 24.0).abs() < 1e-9);
}

#[test]
fn the_numbers_of_a_box_depend_on_its_counts_and_not_on_its_size() {
    let a = apply(&Cage::new(), &CageOp::Box(box_parameters([2.0, 3.0, 4.0], [2, 2, 2])))
        .expect("a box")
        .cage;
    let b = apply(&Cage::new(), &CageOp::Box(box_parameters([5.0, 1.0, 9.0], [2, 2, 2])))
        .expect("a box")
        .cage;
    let numbers = |cage: &Cage| {
        (
            cage.vertices().map(|(_, v)| v.number()).collect::<Vec<_>>(),
            cage.edges()
                .map(|(_, e)| (e.number(), e.vertices().map(|v| cage.vertex(v).number())))
                .collect::<Vec<_>>(),
            cage.faces()
                .map(|(_, f)| {
                    (
                        f.number(),
                        f.corners().iter().map(|&v| cage.vertex(v).number()).collect::<Vec<_>>(),
                    )
                })
                .collect::<Vec<_>>(),
        )
    };
    assert_eq!(numbers(&a), numbers(&b));
    // The numbers run without gaps from the first.
    let (vertices, _, faces) = numbers(&a);
    assert_eq!(vertices, (1..=vertices.len() as u32).collect::<Vec<_>>());
    assert_eq!(
        faces.iter().map(|f| f.0).collect::<Vec<_>>(),
        (1..=faces.len() as u32).collect::<Vec<_>>()
    );
}

#[test]
fn a_second_box_is_a_second_component_and_leaves_the_first_alone() {
    let first = apply(&Cage::new(), &CageOp::Box(box_parameters([1.0, 1.0, 1.0], [1, 1, 1])))
        .expect("a box")
        .cage;
    let applied = apply(&first, &CageOp::Box(box_parameters([1.0, 1.0, 1.0], [2, 1, 1]))).expect("a box");
    let cage = &applied.cage;
    assert_eq!(cage.topology().component_count(), 2);
    assert_eq!(cage.vertex_count(), 8 + 12);
    // The elements of the first box keep their handles, numbers and positions.
    for (id, vertex) in first.vertices() {
        assert_eq!(cage.vertex(id), vertex);
    }
    for (id, face) in first.faces() {
        assert_eq!(cage.face(id), face);
    }
    // The numbers of the second box continue those of the first.
    let smallest = applied
        .created
        .vertices
        .iter()
        .map(|&v| cage.vertex(v).number())
        .min()
        .expect("vertices");
    assert_eq!(smallest, first.next_number(ElementKind::Vertex));
    assert_eq!(applied.created.vertices.len(), 12);
    // The input is untouched.
    assert_eq!(first.vertex_count(), 8);
    assert_eq!(first.next_number(ElementKind::Vertex), 9);
}

#[test]
fn a_plane_is_an_open_grid_of_quads() {
    for (faces, vertices, edges, quads) in [([1, 1], 4, 4, 1), ([3, 2], 12, 17, 6)] {
        let applied = apply(&Cage::new(), &CageOp::Plane(plane_parameters([6.0, 4.0], faces))).expect("a plane");
        let cage = applied.cage;
        assert_eq!(
            (cage.vertex_count(), cage.edge_count(), cage.face_count()),
            (vertices, edges, quads)
        );
        assert_eq!(cage.check(), Ok(()));
        let topology = cage.topology();
        assert_eq!(
            (topology.component_count(), topology.is_component_closed(0)),
            (1, false)
        );
        let boundary = (0..topology.edge_count())
            .filter(|&e| topology.is_boundary_edge(crate::EdgeIndex::from_at(e)))
            .count();
        assert_eq!(boundary, 2 * (faces[0] + faces[1]) as usize);
        for (_, face) in cage.faces() {
            let [a, b, _, d] = [0, 1, 2, 3].map(|k| cage.vertex(face.corners()[k]).position());
            assert!((b - a).cross(d - a).z > 0.0, "the faces face the z axis");
        }
        assert_eq!(applied.selection.faces.len(), quads);
    }
}

#[test]
fn a_plane_is_placed_by_its_anchor_and_frame() {
    let mut parameters = plane_parameters([6.0, 4.0], [3, 2]);
    parameters.placement.anchor = Anchor::Centre;
    parameters.placement.frame = Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::X).expect("a frame");
    let cage = apply(&Cage::new(), &CageOp::Plane(parameters)).expect("a plane").cage;
    let b = Box3::from_points(cage.vertices().map(|(_, v)| v.position()));
    assert_eq!((b.min, b.max), (Vec3::new(-3.0, -2.0, 5.0), Vec3::new(3.0, 2.0, 5.0)));
    // In a left-handed frame the faces are reversed and keep facing the z axis of the frame.
    parameters.placement.frame = mirrored_frame();
    let mirrored = apply(&Cage::new(), &CageOp::Plane(parameters)).expect("a plane").cage;
    assert_eq!(mirrored.check(), Ok(()));
    let (_, face) = mirrored.faces().next().expect("a face");
    let [a, b, _, d] = [0, 1, 2, 3].map(|k| mirrored.vertex(face.corners()[k]).position());
    let z = mirrored_frame().z();
    assert!(
        (b - a).cross(d - a).dot(z) > 0.0,
        "the faces face the z axis of the frame"
    );
}

#[test]
fn a_box_or_plane_with_a_wrong_parameter_fails_and_names_it() {
    let sizes = [
        (Parameter::Length, [0.0, 1.0, 1.0]),
        (Parameter::Width, [1.0, -2.0, 1.0]),
        (Parameter::Height, [1.0, 1.0, f64::NAN]),
        (Parameter::Length, [f64::INFINITY, 1.0, 1.0]),
        // Below the linear resolution a size is no size.
        (Parameter::Width, [1.0, 1e-9, 1.0]),
    ];
    for (parameter, size) in sizes {
        assert_eq!(
            apply(&Cage::new(), &CageOp::Box(box_parameters(size, [1, 1, 1]))).err(),
            Some(CageError::SizeNotPositive(parameter)),
            "{size:?}"
        );
    }
    let counts = [
        (Parameter::LengthFaces, [0, 1, 1]),
        (Parameter::WidthFaces, [1, FACES_PER_DIRECTION_MAX + 1, 1]),
        (Parameter::HeightFaces, [1, 1, 0]),
    ];
    for (parameter, faces) in counts {
        assert_eq!(
            apply(&Cage::new(), &CageOp::Box(box_parameters([1.0; 3], faces))).err(),
            Some(CageError::CountOutOfRange(parameter)),
            "{faces:?}"
        );
    }
    assert_eq!(
        apply(&Cage::new(), &CageOp::Plane(plane_parameters([1.0, 0.0], [1, 1]))).err(),
        Some(CageError::SizeNotPositive(Parameter::Width))
    );
    assert_eq!(
        apply(&Cage::new(), &CageOp::Plane(plane_parameters([1.0, 1.0], [0, 1]))).err(),
        Some(CageError::CountOutOfRange(Parameter::LengthFaces))
    );
    // The largest count is accepted.
    assert!(
        apply(
            &Cage::new(),
            &CageOp::Plane(plane_parameters([1.0, 1.0], [FACES_PER_DIRECTION_MAX, 1]))
        )
        .is_ok()
    );
}

#[test]
fn an_operation_never_changes_its_input_also_when_it_fails() {
    let cage = cube();
    let before = (cage.vertex_count(), cage.next_number(ElementKind::Face));
    assert!(apply(&cage, &CageOp::Box(box_parameters([0.0, 1.0, 1.0], [1, 1, 1]))).is_err());
    assert!(apply(&cage, &CageOp::Plane(plane_parameters([1.0, 1.0], [1, 1]))).is_ok());
    assert_eq!((cage.vertex_count(), cage.next_number(ElementKind::Face)), before);
    assert_eq!(cage.check(), Ok(()));
}

#[test]
fn the_invariants_hold_after_every_operation() {
    let mut cage = Cage::new();
    let ops = [
        CageOp::Box(box_parameters([1.0, 2.0, 3.0], [3, 2, 1])),
        CageOp::Plane(plane_parameters([5.0, 5.0], [4, 4])),
        CageOp::Box(box_parameters([1.0, 1.0, 1.0], [1, 1, 4])),
        CageOp::Plane(plane_parameters([1.0, 2.0], [1, 7])),
    ];
    for op in &ops {
        cage = apply(&cage, op).expect("an operation").cage;
        assert_eq!(cage.check(), Ok(()), "{op:?}");
    }
    assert_eq!(cage.topology().component_count(), 4);
    let _ = Id::index(cage.faces().next().expect("a face").0);
}

#[test]
fn a_frozen_vertex_the_operation_left_alone_stays_and_the_others_are_added() {
    let cage = cube();
    let (frozen, _) = cage.vertices().next().expect("a vertex");
    let mut builder = crate::CageBuilder::new(&cage);
    builder.set_frozen(frozen, true);
    let cage = builder.finish().cage;
    let applied = apply(&cage, &CageOp::Plane(plane_parameters([1.0, 1.0], [1, 1]))).expect("a plane");
    assert!(applied.cage.vertex(frozen).is_frozen());
    assert_eq!(applied.cage.vertex(frozen).position(), cage.vertex(frozen).position());
}
