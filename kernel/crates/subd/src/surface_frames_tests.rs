//! Tests of the frames of the surface at vertices and at selections, and of the space Normal of the tool Transform,
//! which moves every vertex in the axes of its own frame.

use pm_geometry::Frame;
use pm_numerics::{Vec3, sqrt};

use crate::ops_test_support::{apply, edge_between};
use crate::symmetry_tests::{centred_box, mirrored};
use crate::test_support::{grid, grid_vertex, grid_with};
use crate::{
    Cage, CageEdgeId, CageError, CageOp, CageVertexId, Elements, Falloff, Motion, Reach, SoftSelection,
    TransformParameters, TransformSpace,
};

fn near(a: Vec3, b: Vec3) -> bool {
    a.dist(b) < 1e-9
}

/// A grid of 4 × 4 quads in the plane z = y, whose faces face along (0, −1, 1) / √2.
fn tilted() -> Cage {
    grid_with(4, 4, |i, j| Vec3::new(i as f64, j as f64, j as f64))
}

fn tilt() -> Vec3 {
    Vec3::new(0.0, -1.0, 1.0) * (1.0 / sqrt(2.0))
}

fn centre_vertex(cage: &Cage) -> CageVertexId {
    grid_vertex(cage, 4, 2, 2)
}

fn transform(elements: Elements, motion: Motion, soft: Option<SoftSelection>, space: TransformSpace) -> CageOp {
    CageOp::Transform(TransformParameters {
        elements,
        motion,
        soft,
        space,
    })
}

fn of_vertices(vertices: &[CageVertexId]) -> Elements {
    Elements {
        vertices: vertices.to_vec(),
        ..Elements::default()
    }
}

/// The vertex of a cage at a position.
fn vertex_at(cage: &Cage, position: Vec3) -> CageVertexId {
    cage.vertices()
        .find(|(_, v)| v.position().coincides(position, 1e-9))
        .expect("a vertex at the position")
        .0
}

#[test]
fn the_frame_of_a_vertex_sits_on_the_surface_and_faces_along_its_normal() {
    let cage = tilted();
    let vertex = centre_vertex(&cage);
    let frames = cage.vertex_frames(&[vertex]).expect("frames");
    let frame = frames[0];
    // The surface of a plane of the cage is the plane: the limit point of an inner vertex is the vertex.
    assert!(near(frame.origin(), cage.vertex(vertex).position()));
    assert!(near(frame.z(), tilt()), "{:?}", frame.z());
    assert!(near(frame.x().cross(frame.y()), frame.z()), "the frame is right-handed");
    // The x axis is the first edge of the vertex in the normal plane: the edges of the grid lie in it.
    assert!(frame.x().dot(frame.z()).abs() < 1e-12);
}

#[test]
fn the_frames_come_in_the_order_of_the_vertices_asked() {
    let cage = tilted();
    let [a, b] = [grid_vertex(&cage, 4, 1, 1), grid_vertex(&cage, 4, 3, 2)];
    let forward = cage.vertex_frames(&[a, b]).expect("frames");
    let backward = cage.vertex_frames(&[b, a]).expect("frames");
    assert!(near(forward[0].origin(), backward[1].origin()));
    assert!(near(forward[1].origin(), backward[0].origin()));
    assert!(near(forward[0].origin(), cage.vertex(a).position()));
}

#[test]
fn the_frame_of_a_selection_is_at_the_centre_of_its_limit_points_along_the_mean_normal() {
    let cage = tilted();
    let face = cage.face_by_number(1).expect("a face");
    let frame = cage
        .selection_frame(&Elements {
            faces: vec![face],
            ..Elements::default()
        })
        .expect("a frame");
    assert!(near(frame.z(), tilt()));
    // The first face has the corners (0, 0), (1, 0), (1, 1), (0, 1) of the grid, which lie on the plane z = y; the limit
    // points of the corners of the boundary stay within a face of them.
    assert!(
        frame.origin().dist(Vec3::new(0.5, 0.5, 0.5)) < 0.3,
        "{:?}",
        frame.origin()
    );
    // No edge is selected: the x axis is the x axis of the world.
    assert!(near(frame.x(), Vec3::X));
}

#[test]
fn the_x_axis_of_a_selection_follows_the_first_selected_edge() {
    let cage = tilted();
    let along_y = edge_between(&cage, grid_vertex(&cage, 4, 2, 1), grid_vertex(&cage, 4, 2, 2));
    let along_x = edge_between(&cage, grid_vertex(&cage, 4, 1, 2), grid_vertex(&cage, 4, 2, 2));
    let by = |edges: Vec<CageEdgeId>| {
        cage.selection_frame(&Elements {
            edges,
            ..Elements::default()
        })
        .expect("a frame")
    };
    let first = by(vec![along_y, along_x]);
    let second = by(vec![along_x, along_y]);
    // The edge along y lies in the plane z = y: its direction is (0, 1, 1) / √2, from its first end to its second.
    let [from, to] = cage.edge(along_y).vertices();
    let direction = (cage.vertex(to).position() - cage.vertex(from).position())
        .normalized()
        .expect("an edge has a direction");
    assert!(near(first.x(), direction), "{:?} against {direction:?}", first.x());
    assert!(!near(first.x(), second.x()), "another first edge gives another x axis");
    assert!(near(first.z(), tilt()) && near(second.z(), tilt()));
}

#[test]
fn normals_that_cancel_leave_the_axes_of_the_world() {
    // The normals at the corners of a box point away from each other: their mean is zero.
    let cage = centred_box([2.0, 2.0, 2.0], [1, 1, 1]);
    let all = Elements {
        vertices: cage.vertices().map(|(id, _)| id).collect(),
        ..Elements::default()
    };
    let frame = cage.selection_frame(&all).expect("a frame");
    assert!(near(frame.z(), Vec3::Z) && near(frame.x(), Vec3::X));
    // The limit points are as symmetric as the cage: their centre is the centre of the box.
    assert!(
        frame.origin().dist(Vec3::new(0.0, 0.0, 1.0)) < 1e-9,
        "{:?}",
        frame.origin()
    );
}

#[test]
fn a_selection_without_a_vertex_has_no_frame() {
    let cage = tilted();
    assert_eq!(
        cage.selection_frame(&Elements::default()),
        Err(CageError::EmptySelection)
    );
}

#[test]
fn the_frame_of_a_vertex_of_a_symmetric_cage_is_that_of_the_whole_surface() {
    let whole = centred_box([2.0, 2.0, 2.0], [2, 2, 2]);
    let half = mirrored(&whole, 1);
    // The corner (1, 1, 2) of the box: its frame lies on the surface of the whole box, whose normal there points away
    // from the box, diagonally.
    let corner = Vec3::new(1.0, 1.0, 2.0);
    let frame = half.vertex_frames(&[vertex_at(&half, corner)]).expect("frames")[0];
    let outward = Vec3::new(1.0, 1.0, 1.0) * (1.0 / sqrt(3.0));
    assert!(near(frame.z(), outward), "{:?}", frame.z());
    let reference = whole.vertex_frames(&[vertex_at(&whole, corner)]).expect("frames")[0];
    assert!(near(frame.origin(), reference.origin()) && near(frame.z(), reference.z()));
}

#[test]
fn in_the_space_normal_a_translation_along_z_moves_each_vertex_along_its_own_normal() {
    let cage = centred_box([2.0, 2.0, 2.0], [1, 1, 1]);
    let corners: Vec<CageVertexId> = cage.vertices().map(|(id, _)| id).collect();
    let up = Motion::Translation { offset: Vec3::Z };
    let moved = apply(
        &cage,
        transform(of_vertices(&corners), up, None, TransformSpace::Normal),
    )
    .cage;
    let centre = Vec3::new(0.0, 0.0, 1.0);
    for &corner in &corners {
        let before = cage.vertex(corner).position();
        let step = moved.vertex(corner).position() - before;
        // A corner of the box moves away from the centre of the box, along the diagonal, by one.
        let away = (before - centre).normalized().expect("a direction");
        assert!(near(step, away), "{step:?} against {away:?}");
    }
    // The same motion in the world moves every vertex alike.
    let world = apply(&cage, transform(of_vertices(&corners), up, None, TransformSpace::World)).cage;
    assert!(near(
        world.vertex(corners[0]).position() - cage.vertex(corners[0]).position(),
        Vec3::Z
    ));
}

#[test]
fn in_the_space_normal_of_a_flat_surface_a_motion_is_the_motion_in_the_world() {
    let cage = grid(4, 4, |_, _| 0.0);
    let selected = of_vertices(&[centre_vertex(&cage), grid_vertex(&cage, 4, 1, 2)]);
    let motions = [
        Motion::Translation {
            offset: Vec3::new(0.0, 0.0, 2.0),
        },
        Motion::Rotation {
            pivot: Vec3::new(2.0, 2.0, 0.0),
            axis: Vec3::Z,
            angle: 0.7,
        },
        Motion::Scaling {
            frame: Frame::new(Vec3::new(2.0, 2.0, 0.0), Vec3::Z, Vec3::X).expect("a frame"),
            factors: [1.0, 1.0, 3.0],
        },
    ];
    for motion in motions {
        let normal = apply(&cage, transform(selected.clone(), motion, None, TransformSpace::Normal)).cage;
        let world = apply(&cage, transform(selected.clone(), motion, None, TransformSpace::World)).cage;
        for (id, _) in cage.vertices() {
            assert!(
                near(normal.vertex(id).position(), world.vertex(id).position()),
                "{motion:?}"
            );
        }
    }
}

#[test]
fn in_the_space_normal_a_rotation_turns_about_the_axis_through_the_pivot_along_the_normal_of_each_vertex() {
    // On the tilted plane the normal is the same everywhere: a rotation about z in the space Normal is the rotation about
    // the normal through the pivot in the world.
    let cage = tilted();
    let vertex = grid_vertex(&cage, 4, 3, 2);
    let pivot = cage.vertex(centre_vertex(&cage)).position();
    let turn = Motion::Rotation {
        pivot,
        axis: Vec3::Z,
        angle: 0.9,
    };
    let normal = apply(
        &cage,
        transform(of_vertices(&[vertex]), turn, None, TransformSpace::Normal),
    )
    .cage;
    let about_the_normal = Motion::Rotation {
        pivot,
        axis: tilt(),
        angle: 0.9,
    };
    let world = apply(
        &cage,
        transform(of_vertices(&[vertex]), about_the_normal, None, TransformSpace::World),
    )
    .cage;
    assert!(near(normal.vertex(vertex).position(), world.vertex(vertex).position()));
    assert!(!near(normal.vertex(vertex).position(), cage.vertex(vertex).position()));
}

#[test]
fn in_the_space_normal_the_vertices_that_follow_softly_move_in_their_own_frames() {
    let cage = tilted();
    let soft = SoftSelection {
        reach: Reach::Rings(2),
        falloff: Falloff::Linear,
    };
    let selected = of_vertices(&[centre_vertex(&cage)]);
    let up = Motion::Translation { offset: Vec3::Z };
    let normal = apply(
        &cage,
        transform(selected.clone(), up, Some(soft), TransformSpace::Normal),
    )
    .cage;
    let along_the_normal = Motion::Translation { offset: tilt() };
    let world = apply(
        &cage,
        transform(selected, along_the_normal, Some(soft), TransformSpace::World),
    )
    .cage;
    let mut followers = 0;
    for (id, _) in cage.vertices() {
        assert!(near(normal.vertex(id).position(), world.vertex(id).position()));
        if !near(normal.vertex(id).position(), cage.vertex(id).position()) {
            followers += 1;
        }
    }
    assert!(followers > 1, "the neighbours follow");
}

#[test]
fn a_vertex_of_a_symmetric_cage_moves_in_the_space_normal_as_the_same_vertex_of_the_whole_cage() {
    let whole = centred_box([2.0, 2.0, 2.0], [2, 2, 2]);
    let half = mirrored(&whole, 1);
    let corner = Vec3::new(1.0, 1.0, 2.0);
    let beyond = corner + Vec3::new(1.0, 1.0, 1.0) * (1.0 / sqrt(3.0));
    let up = Motion::Translation { offset: Vec3::Z };
    for cage in [&half, &whole] {
        let selected = of_vertices(&[vertex_at(cage, corner)]);
        let moved = apply(cage, transform(selected, up, None, TransformSpace::Normal)).cage;
        // The corner moves along its diagonal normal by one, in the cage with the symmetry as in the whole one.
        assert!(
            moved.vertices().any(|(_, v)| v.position().coincides(beyond, 1e-9)),
            "{:?}",
            moved.vertices().map(|(_, v)| v.position()).collect::<Vec<_>>()
        );
    }
}

#[test]
fn the_space_world_is_what_transform_always_did() {
    let cage = tilted();
    let vertex = centre_vertex(&cage);
    let up = Motion::Translation { offset: Vec3::Z };
    let moved = apply(
        &cage,
        transform(of_vertices(&[vertex]), up, None, TransformSpace::World),
    )
    .cage;
    assert!(near(
        moved.vertex(vertex).position(),
        cage.vertex(vertex).position() + Vec3::Z
    ));
}
