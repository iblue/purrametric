//! Tests of the tool Fill Hole.

use pm_arena::Id;
use pm_numerics::{Vec3, cos, sin};

use crate::test_support::{cube, grid_edge, grid_with};
use crate::topology_test_support::{apply, counts, euler, fingerprint, position};
use crate::{Cage, CageBuilder, CageEdgeId, CageError, CageOp, FaceIndex, FillHoleParameters, HoleFill, Parameter};

fn fill(edge: CageEdgeId, fill: HoleFill) -> CageOp {
    CageOp::FillHole(FillHoleParameters { edge, fill })
}

fn near(a: Vec3, b: Vec3) -> bool {
    (a - b).length() < 1e-12
}

/// A grid of nx × ny faces on the surface z = height(x, y) without the faces with x in `holes_x` and y in `holes_y`.
fn grid_with_hole(
    nx: usize,
    ny: usize,
    holes_x: std::ops::Range<usize>,
    holes_y: std::ops::Range<usize>,
    height: impl Fn(f64, f64) -> f64,
) -> Cage {
    let cage = grid_with(nx, ny, |i, j| {
        let (x, y) = (i as f64, j as f64);
        Vec3::new(x, y, height(x, y))
    });
    let mut builder = CageBuilder::new(&cage);
    for j in holes_y {
        for i in holes_x.clone() {
            builder.remove_face(cage.face_by_number((j * nx + i + 1) as u32).expect("a face"));
        }
    }
    builder.finish().cage
}

/// A boundary edge of the hole in a grid made by `grid_with_hole`: the side of its lower left corner at (x, y).
fn hole_edge(cage: &Cage, nx: usize, from: (usize, usize), to: (usize, usize)) -> CageEdgeId {
    grid_edge(cage, nx, from, to)
}

/// The total area of the faces that point along +z.
fn upward_area(cage: &Cage) -> f64 {
    (0..cage.face_count())
        .map(|k| cage.face_area_vector(FaceIndex::from_at(k)).z)
        .sum()
}

#[test]
fn a_hole_is_closed_by_one_face_a_fan_or_a_grid() {
    let flat = |_: f64, _: f64| 0.0;
    let sheet = grid_with_hole(5, 5, 1..4, 1..4, flat);
    let full = 25.0;
    assert!((upward_area(&sheet) - (full - 9.0)).abs() < 1e-12);
    let edge = hole_edge(&sheet, 5, (1, 1), (2, 1));

    let one = apply(&sheet, &fill(edge, HoleFill::Face)).expect("a face");
    // The sheet has lost the faces of the hole, the edges between them and the four vertices inside it.
    assert_eq!(counts(&sheet), (32, 48, 16));
    assert_eq!(counts(&one.cage), (32, 48, 17));
    assert_eq!(one.created.faces.len(), 1);
    assert_eq!(one.selection.faces, one.created.faces);
    assert!(
        (upward_area(&one.cage) - full).abs() < 1e-12,
        "the face runs the right way and covers the hole"
    );
    assert_eq!(one.cage.topology().boundary_chains().len(), 1);

    let fan = apply(&sheet, &fill(edge, HoleFill::Fan)).expect("a fan");
    assert_eq!(fan.cage.face_count(), 16 + 12);
    assert_eq!(fan.cage.vertex_count(), 32 + 1);
    assert!(
        near(position(&fan.cage, 37), Vec3::new(2.5, 2.5, 0.0)),
        "the average of the loop"
    );
    assert!((upward_area(&fan.cage) - full).abs() < 1e-12);
    assert_eq!(euler(&fan.cage), 1);

    let hole = apply(&sheet, &fill(edge, HoleFill::Grid { a: 3, corner: 1 })).expect("a grid");
    assert_eq!(hole.cage.face_count(), 16 + 9);
    assert_eq!(hole.cage.vertex_count(), 32 + 4);
    assert!((upward_area(&hole.cage) - full).abs() < 1e-12);
    assert_eq!(euler(&hole.cage), 1);
    // The four vertices inside are where the grid of the sheet has them.
    let mut inside: Vec<_> = (37..=40).map(|n| position(&hole.cage, n)).collect();
    inside.sort_by(|a, b| a.total_cmp(b));
    let want = [(2.0, 2.0), (2.0, 3.0), (3.0, 2.0), (3.0, 3.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    for (found, want) in inside.iter().zip(want) {
        assert!(near(*found, want), "{found:?}");
    }
}

#[test]
fn a_grid_over_a_loop_of_ten_has_two_by_three_quads_whichever_corner_it_starts_at() {
    let flat = |_: f64, _: f64| 0.0;
    // A hole of 3 × 2 faces: its loop has ten vertices.
    let sheet = grid_with_hole(5, 4, 1..4, 1..3, flat);
    let edge = hole_edge(&sheet, 5, (1, 1), (2, 1));
    let topology = sheet.topology();
    let chain = topology
        .boundary_chain(topology.edge_index(edge).expect("an edge"))
        .expect("a boundary edge");
    assert_eq!(chain.vertices.len(), 10);
    // The corner of the hole at (1, 1), and the side that runs from it along the shorter way first.
    let at = chain
        .vertices
        .iter()
        .position(|&v| near(sheet.position_at(v), Vec3::new(1.0, 1.0, 0.0)))
        .expect("a vertex of the loop");
    let first = chain.vertices[(at + 2) % 10];
    let a = if near(sheet.position_at(first), Vec3::new(1.0, 3.0, 0.0)) {
        2
    } else {
        3
    };
    let out = apply(&sheet, &fill(edge, HoleFill::Grid { a, corner: at as u32 })).expect("a grid");
    assert_eq!(out.cage.face_count(), sheet.face_count() + 6);
    assert_eq!(out.cage.vertex_count(), sheet.vertex_count() + 2);
    assert!((upward_area(&out.cage) - 20.0).abs() < 1e-12);
    // Whichever corner it starts at, the grid has as many quads.
    for corner in 0..10 {
        let any = apply(&sheet, &fill(edge, HoleFill::Grid { a: 2, corner })).expect("a grid");
        assert_eq!(any.cage.face_count(), sheet.face_count() + 6, "{corner}");
        assert_eq!(any.cage.check(), Ok(()));
    }
}

#[test]
fn the_inner_vertices_of_a_grid_lie_on_the_bilinear_surface_through_the_sides() {
    // A saddle, which is bilinear: z = x y / 10.
    let saddle = |x: f64, y: f64| x * y / 10.0;
    let sheet = grid_with_hole(5, 5, 1..4, 1..4, saddle);
    let edge = hole_edge(&sheet, 5, (1, 1), (2, 1));
    let out = apply(&sheet, &fill(edge, HoleFill::Grid { a: 3, corner: 1 })).expect("a grid");
    for n in 37..=40 {
        let p = position(&out.cage, n);
        assert!((p.z - saddle(p.x, p.y)).abs() < 1e-12, "{p:?}");
    }
}

#[test]
fn filling_the_missing_face_of_a_cube_closes_it_with_the_volume_it_had() {
    let cube = cube();
    let top = cube
        .faces()
        .find(|(_, f)| f.corners().iter().all(|&v| cube.vertex(v).position().z == 1.0))
        .expect("a face")
        .0;
    let mut builder = CageBuilder::new(&cube);
    builder.remove_face(top);
    let open = builder.finish().cage;
    let boundary = open
        .edges()
        .find(|&(id, _)| {
            open.topology()
                .is_boundary_edge(open.topology().edge_index(id).expect("an edge"))
        })
        .expect("a boundary edge")
        .0;
    for kind in [HoleFill::Face, HoleFill::Fan, HoleFill::Grid { a: 1, corner: 2 }] {
        let out = apply(&open, &fill(boundary, kind)).expect("a fill");
        assert!(out.cage.topology().is_component_closed(0), "{kind:?}");
        assert!(
            (out.cage.signed_volume() - cube.signed_volume()).abs() < 1e-12,
            "{kind:?}"
        );
    }
}

#[test]
fn the_loop_is_the_boundary_of_the_cage_and_every_new_edge_is_smooth() {
    // A single pentagon: its two sides are the same loop, and a second pentagon behind it makes a pillow.
    let mut builder = CageBuilder::new(&Cage::new());
    let ring: Vec<_> = (0..5)
        .map(|k| {
            let angle = f64::from(k) * std::f64::consts::TAU / 5.0;
            builder.add_vertex(Vec3::new(cos(angle), sin(angle), 0.0))
        })
        .collect();
    builder.add_face(&ring);
    let edge = builder.edge_between(ring[0], ring[1]).expect("an edge");
    let pentagon = builder.finish().cage;
    let pillow = apply(&pentagon, &fill(edge, HoleFill::Face)).expect("a face");
    assert_eq!(counts(&pillow.cage), (5, 5, 2));
    assert!(pillow.cage.topology().is_component_closed(0));
    let fan = apply(&pentagon, &fill(edge, HoleFill::Fan)).expect("a fan");
    assert_eq!(counts(&fan.cage), (6, 10, 6));
    assert!(fan.cage.topology().is_component_closed(0));
    for &created in &fan.created.edges {
        assert_eq!(fan.cage.edge(created).sharpness(), crate::Sharpness::Smooth);
    }
    // Five vertices cannot be the loop of a grid.
    assert_eq!(
        apply(&pentagon, &fill(edge, HoleFill::Grid { a: 1, corner: 0 })).err(),
        Some(CageError::GridCount(edge))
    );
}

#[test]
fn only_a_boundary_edge_is_on_a_loop_and_the_loop_must_fit_the_fill() {
    let sheet = grid_with_hole(5, 5, 1..4, 1..4, |_, _| 0.0);
    let interior = grid_edge(&sheet, 5, (0, 1), (1, 1));
    assert_eq!(
        apply(&sheet, &fill(interior, HoleFill::Face)).err(),
        Some(CageError::NotALoop(interior))
    );
    let stranger = CageEdgeId::from_index(900);
    assert_eq!(
        apply(&sheet, &fill(stranger, HoleFill::Face)).err(),
        Some(CageError::UnknownElement(crate::Element::Edge(stranger)))
    );
    let edge = hole_edge(&sheet, 5, (1, 1), (2, 1));
    // The loop has twelve vertices.
    for a in [0, 6, 7, 100] {
        assert_eq!(
            apply(&sheet, &fill(edge, HoleFill::Grid { a, corner: 0 })).err(),
            Some(CageError::GridCount(edge)),
            "{a}"
        );
    }
    assert_eq!(
        apply(&sheet, &fill(edge, HoleFill::Grid { a: 3, corner: 12 })).err(),
        Some(CageError::CountOutOfRange(Parameter::Corner))
    );
    assert!(apply(&sheet, &fill(edge, HoleFill::Grid { a: 3, corner: 11 })).is_ok());
    assert!(apply(&sheet, &fill(edge, HoleFill::Grid { a: 1, corner: 0 })).is_ok());
    assert!(apply(&sheet, &fill(edge, HoleFill::Grid { a: 5, corner: 0 })).is_ok());
}

#[test]
fn a_loop_longer_than_a_face_or_a_vertex_can_have_is_filled_by_a_grid_only() {
    // A hole of 8 × 8: the loop has 32 vertices, the most a face and a fan can have.
    let sheet = grid_with_hole(10, 10, 1..9, 1..9, |_, _| 0.0);
    let edge = hole_edge(&sheet, 10, (1, 1), (2, 1));
    assert!(apply(&sheet, &fill(edge, HoleFill::Face)).is_ok());
    assert!(apply(&sheet, &fill(edge, HoleFill::Fan)).is_ok());
    // 10 × 10: forty.
    let wide = grid_with_hole(12, 12, 1..11, 1..11, |_, _| 0.0);
    let edge = hole_edge(&wide, 12, (1, 1), (2, 1));
    for kind in [HoleFill::Face, HoleFill::Fan] {
        assert_eq!(
            apply(&wide, &fill(edge, kind)).err(),
            Some(CageError::CountOutOfRange(Parameter::LoopLength)),
            "{kind:?}"
        );
    }
    let grid = apply(&wide, &fill(edge, HoleFill::Grid { a: 10, corner: 0 })).expect("a grid");
    assert_eq!(grid.cage.face_count(), wide.face_count() + 100);
}

#[test]
fn the_same_fill_gives_the_same_cage_and_the_input_stays() {
    let sheet = grid_with_hole(5, 5, 1..4, 1..4, |x, y| x * y / 10.0);
    let before = fingerprint(&sheet);
    let op = fill(hole_edge(&sheet, 5, (1, 1), (2, 1)), HoleFill::Grid { a: 2, corner: 3 });
    let (a, b) = (apply(&sheet, &op), apply(&sheet, &op));
    assert_eq!(
        fingerprint(&a.expect("a fill").cage),
        fingerprint(&b.expect("a fill").cage)
    );
    assert_eq!(fingerprint(&sheet), before);
}
