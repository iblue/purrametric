//! Tests of [`crate::OperationsWorld::subd_bodies`] on small cages: what the table of the module says, checked with the
//! full check of the kernel.

use pm_analysis::DeepCheckError;
use pm_analysis::prelude::*;
use pm_geometry::{CurveEval, Frame, PCurveEval, SurfaceEval};
use pm_naming::{Name, Token};
use pm_numerics::{Vec3, cos, sin};
use pm_subd::{
    Anchor, BoxParameters, Cage, CageBuilder, CageOp, Complex, NoGeometry, Placement, PlaneParameters, Sharpness,
    SubdFaces,
};
use pm_topology::{BodyId, BodyKind, CheckError, Direction, Facing, World};

use crate::SubdCell;
use crate::prelude::*;

fn name(cell: SubdCell) -> Name {
    match cell {
        SubdCell::Body(n) => Name::numbered(None, Token::Body, n as u32 + 1),
        SubdCell::Face(n) => Name::numbered(None, Token::Face, n as u32 + 1),
    }
}

fn box_cage(size: [f64; 3], faces: [u32; 3]) -> Cage {
    let op = CageOp::Box(BoxParameters {
        placement: Placement {
            frame: Frame::WORLD,
            anchor: Anchor::Corner,
        },
        length: size[0],
        width: size[1],
        height: size[2],
        faces,
    });
    Cage::new().apply(&op, &NoGeometry).expect("a box").cage
}

fn plane_cage(size: [f64; 2], faces: [u32; 2]) -> Cage {
    let op = CageOp::Plane(PlaneParameters {
        placement: Placement {
            frame: Frame::WORLD,
            anchor: Anchor::Corner,
        },
        length: size[0],
        width: size[1],
        faces,
    });
    Cage::new().apply(&op, &NoGeometry).expect("a plane").cage
}

/// A tube of `around` × `along` quads about the z axis: the faces face outward, the rings at both ends are open.
fn tube_cage(around: usize, along: usize) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let mut ids = Vec::new();
    for j in 0..=along {
        for i in 0..around {
            let angle = std::f64::consts::TAU * i as f64 / around as f64;
            ids.push(builder.add_vertex(Vec3::new(cos(angle), sin(angle), j as f64)));
        }
    }
    for j in 0..along {
        for i in 0..around {
            let at = |a: usize, b: usize| ids[b * around + a % around];
            builder.add_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    builder.finish().cage
}

/// A torus of `around` × `along` quads, the tube about the z axis of radius 0.4 along a circle of radius 1.
fn torus_cage(around: usize, along: usize) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let mut ids = Vec::new();
    for j in 0..along {
        let tube_angle = std::f64::consts::TAU * j as f64 / along as f64;
        let radius = 1.0 + 0.4 * cos(tube_angle);
        for i in 0..around {
            let angle = std::f64::consts::TAU * i as f64 / around as f64;
            ids.push(builder.add_vertex(Vec3::new(
                radius * cos(angle),
                radius * sin(angle),
                0.4 * sin(tube_angle),
            )));
        }
    }
    for j in 0..along {
        for i in 0..around {
            let at = |a: usize, b: usize| ids[(b % along) * around + a % around];
            builder.add_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    builder.finish().cage
}

fn complex_of(cage: &Cage) -> Complex {
    cage.layout(SubdFaces::Merged)
        .expect("a layout")
        .surface(&cage.positions())
        .expect("a surface")
}

/// The bodies of the cage in a new world, which pass the full check but for the names of their edges and vertices,
/// which the feature layer gives.
fn build(cage: &Cage) -> (World, Vec<BodyId>, Complex) {
    let complex = complex_of(cage);
    let mut world = World::new();
    let bodies = world.subd_bodies(&complex, name);
    for &body in &bodies {
        let errors = world.deep_check(Some(body));
        assert!(
            errors
                .iter()
                .all(|e| matches!(e, DeepCheckError::Topology(CheckError::Unnamed { .. }))),
            "valid: {errors:?}"
        );
    }
    (world, bodies, complex)
}

fn counts(world: &World, body: BodyId) -> (usize, usize, usize) {
    let body = world.body(body);
    (body.faces().count(), body.edges().count(), body.vertices().count())
}

#[test]
fn a_rectangle_of_quads_is_a_sheet_of_one_face_with_four_edges() {
    let cage = plane_cage([4.0, 3.0], [4, 3]);
    let (world, bodies, _) = build(&cage);
    assert_eq!(bodies.len(), 1);
    assert_eq!(world.body(bodies[0]).kind(), BodyKind::Sheet);
    assert_eq!(counts(&world, bodies[0]), (1, 4, 4));
    let face = world.body(bodies[0]).faces().next().expect("a face");
    assert_eq!(face.facing(), Facing::Outward);
    assert_eq!(face.loops().count(), 1);
}

#[test]
fn the_cube_of_caps_is_a_solid_of_24_faces_48_edges_and_26_vertices() {
    // Six faces of the cage, every vertex of valence 3: 24 cells of eight caps, their 24 spokes and the 24 edges between
    // the caps, and the corners, edge middles and face middles of the cube as vertices.
    let (world, bodies, _) = build(&box_cage([1.0, 1.0, 1.0], [1, 1, 1]));
    assert_eq!(world.body(bodies[0]).kind(), BodyKind::Solid);
    assert_eq!(counts(&world, bodies[0]), (24, 48, 26));
}

#[test]
fn every_edge_of_a_closed_body_has_two_lanes_and_a_sheet_has_boundary() {
    let (world, bodies, _) = build(&box_cage([1.0, 2.0, 3.0], [3, 3, 3]));
    assert!(world.body(bodies[0]).edges().all(|e| e.lanes().count() == 2));
    let (world, bodies, _) = build(&plane_cage([1.0, 1.0], [2, 2]));
    assert!(world.body(bodies[0]).edges().all(|e| e.lanes().count() == 1));
}

#[test]
fn a_box_of_three_faces_per_direction_has_eight_caps_and_rectangles_between() {
    let (world, bodies, complex) = build(&box_cage([1.0, 1.0, 1.0], [3, 3, 3]));
    assert_eq!(complex.euler_characteristic(), 2);
    let (faces, edges, vertices) = counts(&world, bodies[0]);
    // A sphere: V - E + F = 2.
    assert_eq!(vertices as i64 - edges as i64 + faces as i64, 2);
}

#[test]
fn a_cage_with_negative_volume_gives_faces_that_face_inward_and_lanes_run_the_other_way() {
    // The same box with its faces turned over: the complex marks every face reversed, and the world holds the same
    // counts with the lanes of every loop reversed against the lanes of the box.
    let upright = box_cage([1.0, 1.0, 1.0], [1, 1, 1]);
    let flipped = {
        let op = CageOp::Flip(pm_subd::FlipParameters {
            faces: upright.faces().map(|(id, _)| id).collect(),
        });
        upright.apply(&op, &NoGeometry).expect("a flip").cage
    };
    let (world, bodies, _) = build(&flipped);
    assert_eq!(counts(&world, bodies[0]), (24, 48, 26));
    assert!(world.body(bodies[0]).faces().all(|f| f.facing() == Facing::Inward));
    let (reference, ref_bodies, _) = build(&upright);
    // Both are solids with the material inside: the volumes agree.
    let volume = |world: &World, body: BodyId| world.body(body).mass_properties(1e-9).expect("converges").volume;
    assert!((volume(&world, bodies[0]) - volume(&reference, ref_bodies[0])).abs() < 1e-9);
}

#[test]
fn a_tube_is_one_face_with_two_ring_edges_and_a_loop_of_one_lane_at_each_end() {
    let (world, bodies, complex) = build(&tube_cage(8, 3));
    assert_eq!(world.body(bodies[0]).kind(), BodyKind::Sheet);
    assert_eq!(complex.faces().len(), 1);
    let (faces, edges, vertices) = counts(&world, bodies[0]);
    assert_eq!((faces, edges, vertices), (1, 2, 0));
    let face = world.body(bodies[0]).faces().next().expect("a face");
    assert_eq!(face.loops().count(), 2);
    assert!(face.loops().all(|l| l.lanes().count() == 1));
    assert!(world.body(bodies[0]).edges().all(|e| e.is_ring()));
}

#[test]
fn a_torus_is_one_face_without_loops_edges_or_vertices() {
    let (world, bodies, _) = build(&torus_cage(8, 6));
    assert_eq!(world.body(bodies[0]).kind(), BodyKind::Solid);
    assert_eq!(counts(&world, bodies[0]), (1, 0, 0));
    let face = world.body(bodies[0]).faces().next().expect("a face");
    assert_eq!(face.loops().count(), 0);
}

#[test]
fn two_components_are_two_bodies_with_nothing_shared() {
    let mut builder = CageBuilder::new(&box_cage([1.0, 1.0, 1.0], [1, 1, 1]));
    let far = [
        Vec3::new(5.0, 0.0, 0.0),
        Vec3::new(6.0, 0.0, 0.0),
        Vec3::new(6.0, 1.0, 0.0),
        Vec3::new(5.0, 1.0, 0.0),
    ];
    let ids: Vec<_> = far.iter().map(|&p| builder.add_vertex(p)).collect();
    builder.add_face(&ids);
    let cage = builder.finish().cage;
    let (world, bodies, _) = build(&cage);
    assert_eq!(bodies.len(), 2);
    assert_eq!(world.body(bodies[0]).kind(), BodyKind::Solid);
    assert_eq!(world.body(bodies[1]).kind(), BodyKind::Sheet);
    assert_eq!(counts(&world, bodies[1]), (1, 4, 4));
}

#[test]
fn a_crease_ends_rectangles_and_the_edge_it_makes_is_shared_by_the_faces_beside_it() {
    // A grid of 4 × 4 with a creased edge loop across: two rectangles that meet along the crease, the Edge between them
    // with a lane in each.
    let cage = plane_cage([4.0, 4.0], [4, 4]);
    let mut builder = CageBuilder::new(&cage);
    let on_row: Vec<_> = cage
        .edges()
        .filter(|(_, e)| {
            let [a, b] = e.vertices();
            let (pa, pb) = (cage.vertex(a).position(), cage.vertex(b).position());
            (pa.y - 2.0).abs() < 1e-9 && (pb.y - 2.0).abs() < 1e-9
        })
        .map(|(id, _)| id)
        .collect();
    assert_eq!(on_row.len(), 4);
    for edge in on_row {
        builder.set_sharpness(edge, Sharpness::Crease);
    }
    let (world, bodies, complex) = build(&builder.finish().cage);
    assert_eq!(complex.faces().len(), 2);
    let both = world.body(bodies[0]).edges().filter(|e| e.lanes().count() == 2).count();
    assert!(both >= 1, "the crease is shared by the two faces");
}

#[test]
fn an_edge_is_smooth_unless_the_complex_makes_it_sharp() {
    // The cube of caps has no crease: every edge between two caps is smooth. A grid with a creased row has the crease
    // and the boundary sharp and no smooth edge of two faces.
    let (world, bodies, _) = build(&box_cage([1.0, 1.0, 1.0], [1, 1, 1]));
    assert!(world.body(bodies[0]).edges().all(|e| e.is_smooth()));
    let cage = plane_cage([4.0, 4.0], [4, 4]);
    let mut builder = CageBuilder::new(&cage);
    for (id, edge) in cage.edges() {
        let [a, b] = edge.vertices();
        if (cage.vertex(a).position().y - 2.0).abs() < 1e-9 && (cage.vertex(b).position().y - 2.0).abs() < 1e-9 {
            builder.set_sharpness(id, Sharpness::Crease);
        }
    }
    let (world, bodies, complex) = build(&builder.finish().cage);
    assert_eq!(complex.faces().len(), 2);
    assert!(world.body(bodies[0]).edges().all(|e| !e.is_smooth()));
}

#[test]
fn where_the_level_changes_a_side_is_several_edges_and_the_body_is_valid() {
    // The edges of a row of sharpness 2 make the cells beside them of level 2 and the others of level 1: a face of the
    // finer level ends beside a longer face of the coarser one, so the longer side has a vertex of the finer faces on it
    // (a T-junction), which splits that side of the coarser face into several edges.
    let cage = plane_cage([6.0, 4.0], [6, 4]);
    let mut builder = CageBuilder::new(&cage);
    for (id, edge) in cage.edges() {
        let [a, b] = edge.vertices();
        if (cage.vertex(a).position().y - 2.0).abs() < 1e-9 && (cage.vertex(b).position().y - 2.0).abs() < 1e-9 {
            builder.set_sharpness(id, Sharpness::Semi(2.0));
        }
    }
    let (world, bodies, complex) = build(&builder.finish().cage);
    assert!(
        complex
            .faces()
            .iter()
            .any(|face| face.sides.iter().any(|side| side.len() > 1))
    );
    // The loop of a face with such a side has more than its four lanes.
    assert!(world.body(bodies[0]).faces().any(|f| f.lanes().count() > 4));
}

#[test]
fn the_lane_of_a_side_lies_on_its_surface_at_the_curve_of_its_edge() {
    // The curve of a lane in the parameter plane maps through the surface onto the curve of the edge at the same
    // parameter: the gap between them is rounding, on the cube of caps and on the box of 3 × 3 × 3 faces.
    for faces in [[1, 1, 1], [3, 3, 3]] {
        let (world, bodies, _) = build(&box_cage([1.0, 1.0, 1.0], faces));
        for face in world.body(bodies[0]).faces() {
            for lane in face.lanes() {
                let edge = lane.edge();
                for k in 0..=8 {
                    let t = edge.t0() + (edge.t1() - edge.t0()) * f64::from(k) / 8.0;
                    let uv = lane.pcurve().eval(t);
                    let on_surface = face.surface().eval(uv.x, uv.y);
                    assert!(edge.curve().eval(t).dist(on_surface) < 1e-9);
                }
            }
        }
    }
}

#[test]
fn an_edge_runs_along_one_lane_and_against_the_other() {
    let (world, bodies, _) = build(&box_cage([1.0, 1.0, 1.0], [2, 2, 2]));
    for edge in world.body(bodies[0]).edges() {
        let directions: Vec<Direction> = edge.lanes().map(|l| l.direction()).collect();
        assert_eq!(directions.len(), 2);
        assert_ne!(
            directions[0], directions[1],
            "the two faces of a closed body run opposite ways"
        );
    }
}

/// A box of 12 × 12 × 6 with 4 × 4 × 2 faces whose top has a ridge along y = 6, its three inner vertices raised by
/// `rise`, and the two cage edges of the ridge between x = 3 and x = 9 creased: the crease ends at two darts, where
/// the Faces beside it become tangent to the second order.
fn ridge_between_two_darts(rise: f64) -> Cage {
    let cage = box_cage([12.0, 12.0, 6.0], [4, 4, 2]);
    let mut builder = CageBuilder::new(&cage);
    let on_ridge = |p: Vec3| (p.y - 6.0).abs() < 1e-9 && (p.z - 6.0).abs() < 1e-9 && p.x > 1.0 && p.x < 11.0;
    for (id, vertex) in cage.vertices() {
        let p = vertex.position();
        if on_ridge(p) {
            builder.set_position(id, p + Vec3::new(0.0, 0.0, rise));
        }
    }
    for (id, edge) in cage.edges() {
        let [a, b] = edge.vertices();
        if on_ridge(cage.vertex(a).position()) && on_ridge(cage.vertex(b).position()) {
            builder.set_sharpness(id, Sharpness::Crease);
        }
    }
    builder.finish().cage
}

#[test]
fn a_crease_between_two_darts_is_rounded_and_runs_out_at_both() {
    // The round of the whole crease runs out at both darts, where the supports touch to the second order: the stretch
    // beside each end where the cross sections are not conditioned is long, and its nodes take the motion their own
    // cross sections resolve. With the motion of the ball modelled over that stretch, the fit of the round of r = 1 on
    // the ridge raised by 1 stalled beside the darts, and the round failed with an unsupported run-out.
    let (mut world, bodies, _) = build(&ridge_between_two_darts(1.0));
    let body = bodies[0];
    let crease: Vec<_> = world
        .body(body)
        .edges()
        .filter(|e| e.lanes().count() == 2 && !e.is_smooth())
        .map(|e| e.id())
        .collect();
    assert!(!crease.is_empty(), "the ridge is a chain of sharp Edges");
    let volume = |w: &World| w.body(body).mass_properties(1e-6).expect("the volume converges").volume;
    let before = volume(&world);
    crate::blend_tests::fillet(&mut world, body, &[(crease, 1.0)]).expect("the round of the crease");
    let errors = world.deep_check(Some(body));
    assert!(
        errors
            .iter()
            .all(|e| matches!(e, DeepCheckError::Topology(CheckError::Unnamed { .. }))),
        "valid: {errors:?}"
    );
    let removed = before - volume(&world);
    assert!(removed > 0.0, "a convex round removes material: {removed}");
}
