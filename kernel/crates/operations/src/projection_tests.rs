//! Tests of the projection of a contour onto Faces: lines over a box and a cylinder, open and closed, with the order of
//! the chains, several of them and their misses.

use std::f64::consts::{FRAC_PI_2, TAU};

use pm_analysis::prelude::*;
use pm_geometry::{Circle, Curve, CurveEval, Frame, Plane};
use pm_naming::{Name, Token};
use pm_numerics::{Transform, Vec3};
use pm_topology::{BodyId, Direction, FaceId, World};

use crate::boolean_tests::{block, column_on};
use crate::prelude::*;
use crate::tests::{name_edges_and_vertices, segment};
use crate::{ProfileContour, ProfileSegment, Projection, ProjectionError};

/// The plane z = 20 looking down: the projection runs along −z.
fn above() -> Plane {
    Plane::new(Frame::new(Vec3::new(0.0, 0.0, 20.0), -Vec3::Z, Vec3::X).expect("not parallel"))
}

/// The open contour of the line from `a` to `b`.
fn line(a: Vec3, b: Vec3) -> ProfileContour {
    ProfileContour {
        segments: vec![segment(a, b, 1)],
        corners: vec![a, b],
        ends: Some([
            Name::numbered(None, Token::SketchPoint, 1),
            Name::numbered(None, Token::SketchPoint, 2),
        ]),
    }
}

/// The box of edge 10 at the origin, its Edges named, and its Faces.
fn cube() -> (World, BodyId, Vec<FaceId>) {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    name_edges_and_vertices(&mut world);
    let faces = world.body(body).faces().map(|f| f.id()).collect();
    (world, body, faces)
}

/// The Face of `body` that lies wholly at the height `z`.
fn face_at(world: &World, body: BodyId, z: f64) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| {
            let b = f.bounding_box(&Transform::IDENTITY);
            (b.min.z - z).abs() < 1e-9 && (b.max.z - z).abs() < 1e-9
        })
        .map(|f| f.id())
        .expect("a Face at that height")
}

/// The one chain of a projection that has no other.
fn only(chains: Vec<Projection>) -> Projection {
    let [chain] = <[Projection; 1]>::try_from(chains).unwrap_or_else(|all| panic!("one chain, got {}", all.len()));
    chain
}

/// The length of a piece.
fn length(projection: &Projection, k: usize) -> f64 {
    let piece = &projection.pieces[k];
    piece.curve.eval(piece.t0).dist(piece.curve.eval(piece.t1))
}

#[test]
fn a_line_inside_the_top_of_a_box_projects_onto_it_as_the_same_line() {
    let (world, body, _) = cube();
    let top = face_at(&world, body, 10.0);
    let contour = line(Vec3::new(2.0, 5.0, 20.0), Vec3::new(8.0, 5.0, 20.0));
    let projection = only(
        world
            .projection(&above(), &contour, (5.0, 25.0), &[top])
            .expect("one piece"),
    );
    assert_eq!((projection.pieces.len(), projection.closed), (1, false));
    let piece = &projection.pieces[0];
    assert!(matches!(piece.curve, Curve::Line(_)) && piece.face == top && piece.source == 0);
    assert!((length(&projection, 0) - 6.0).abs() < 1e-9);
    assert!(piece.ends[0].at.dist(Vec3::new(2.0, 5.0, 10.0)) < 1e-9);
    assert!(piece.ends[1].at.dist(Vec3::new(8.0, 5.0, 10.0)) < 1e-9);
}

#[test]
fn a_line_inside_the_top_onto_every_face_is_a_curve_on_the_top_and_one_on_the_bottom() {
    let (world, body, faces) = cube();
    let contour = line(Vec3::new(2.0, 5.0, 20.0), Vec3::new(8.0, 5.0, 20.0));
    let chains = world
        .projection(&above(), &contour, (5.0, 25.0), &faces)
        .expect("two chains");
    // In the order of their starts, over the same place the lesser height first: the top, then the bottom.
    assert_eq!(chains.len(), 2);
    for (chain, z) in chains.iter().zip([10.0, 0.0]) {
        assert_eq!((chain.pieces.len(), chain.closed), (1, false));
        let piece = &chain.pieces[0];
        assert_eq!(piece.face, face_at(&world, body, z));
        assert!(piece.ends[0].at.dist(Vec3::new(2.0, 5.0, z)) < 1e-9, "{piece:?}");
        assert!(piece.ends[1].at.dist(Vec3::new(8.0, 5.0, z)) < 1e-9, "{piece:?}");
    }
}

#[test]
fn a_circle_inside_the_top_onto_every_face_is_a_closed_curve_on_the_top_and_one_on_the_bottom() {
    let (world, _, faces) = cube();
    let circle = Circle::new(
        Frame::new(Vec3::new(5.0, 5.0, 20.0), -Vec3::Z, Vec3::X).expect("a frame"),
        2.0,
    );
    let contour = ProfileContour {
        segments: vec![ProfileSegment {
            curve: Curve::Circle(circle),
            t0: 0.0,
            t1: TAU,
            direction: Direction::Along,
            name: Name::numbered(None, Token::Circle, 1),
        }],
        corners: Vec::new(),
        ends: None,
    };
    let chains = world
        .projection(&above(), &contour, (5.0, 25.0), &faces)
        .expect("two chains");
    assert_eq!(chains.len(), 2);
    for (chain, z) in chains.iter().zip([10.0, 0.0]) {
        assert_eq!((chain.pieces.len(), chain.closed), (1, true));
        // Each starts under the start of the circle.
        let start = chain.pieces[0].ends[0].at;
        assert!(start.dist(Vec3::new(7.0, 5.0, z)) < 1e-6, "{start:?}");
    }
}

#[test]
fn a_line_over_two_boxes_apart_is_a_curve_on_each_in_the_order_of_the_line() {
    // Two boxes beside each other, a gap between them from x = 10 to 14, the line over both from the right to the left.
    let mut world = World::new();
    let left = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    let right = block(&mut world, 2, Vec3::new(14.0, 0.0, 0.0), Vec3::new(24.0, 10.0, 10.0));
    name_edges_and_vertices(&mut world);
    let tops = [face_at(&world, left, 10.0), face_at(&world, right, 10.0)];
    let contour = line(Vec3::new(22.0, 5.0, 20.0), Vec3::new(2.0, 5.0, 20.0));
    let chains = world
        .projection(&above(), &contour, (5.0, 25.0), &tops)
        .expect("two chains");
    let spans: Vec<[f64; 2]> = chains
        .iter()
        .map(|chain| [0, 1].map(|end| chain.pieces[0].ends[end].at.x))
        .collect();
    assert_eq!(chains.len(), 2);
    for (span, expected) in spans.iter().zip([[22.0, 14.0], [10.0, 2.0]]) {
        assert!(
            (span[0] - expected[0]).abs() < 1e-9 && (span[1] - expected[1]).abs() < 1e-9,
            "{spans:?}"
        );
    }
}

#[test]
fn a_line_across_a_box_onto_every_face_is_one_closed_curve_from_its_first_joint() {
    let (world, _, faces) = cube();
    let contour = line(Vec3::new(-5.0, 5.0, 20.0), Vec3::new(15.0, 5.0, 20.0));
    let projection = only(
        world
            .projection(&above(), &contour, (5.0, 25.0), &faces)
            .expect("one chain"),
    );
    assert_eq!((projection.pieces.len(), projection.closed), (4, true));
    // The start: over x = 0 (the least s), at the top (the least h); first along the top, where s grows.
    let ends: Vec<Vec3> = projection.pieces.iter().map(|p| p.ends[0].at).collect();
    let expected = [
        Vec3::new(0.0, 5.0, 10.0),
        Vec3::new(10.0, 5.0, 10.0),
        Vec3::new(10.0, 5.0, 0.0),
        Vec3::new(0.0, 5.0, 0.0),
    ];
    for (end, expected) in ends.iter().zip(expected) {
        assert!(end.dist(expected) < 1e-9, "{ends:?}");
    }
    for k in 0..4 {
        let next = &projection.pieces[(k + 1) % 4];
        assert!(projection.pieces[k].ends[1].at.dist(next.ends[0].at) < 1e-9);
        assert!((length(&projection, k) - 10.0).abs() < 1e-9);
    }
    // The pieces on the walls lie over the corners of the line, its start and its end.
    assert!(projection.pieces[1].ends[0].bounds.len() + projection.pieces[1].ends[1].bounds.len() > 0);
}

#[test]
fn a_line_drawn_backwards_starts_where_its_own_parameter_starts() {
    let (world, body, _) = cube();
    let top = face_at(&world, body, 10.0);
    let contour = line(Vec3::new(15.0, 5.0, 20.0), Vec3::new(-5.0, 5.0, 20.0));
    let projection = only(
        world
            .projection(&above(), &contour, (5.0, 25.0), &[top])
            .expect("one piece"),
    );
    let piece = &projection.pieces[0];
    assert!(piece.ends[0].at.dist(Vec3::new(10.0, 5.0, 10.0)) < 1e-9);
    assert!(piece.ends[1].at.dist(Vec3::new(0.0, 5.0, 10.0)) < 1e-9);
    assert!(piece.curve.eval(piece.t0).dist(piece.ends[0].at) < 1e-9);
}

#[test]
fn a_line_beside_the_faces_misses() {
    let (world, _, faces) = cube();
    let contour = line(Vec3::new(20.0, 5.0, 20.0), Vec3::new(30.0, 5.0, 20.0));
    assert_eq!(
        world.projection(&above(), &contour, (5.0, 25.0), &faces),
        Err(ProjectionError::Misses)
    );
}

#[test]
fn a_projection_leaves_the_world_as_it_was() {
    let (world, _, faces) = cube();
    let before = (
        world.bodies().live(),
        world.faces().live(),
        world.edges().live(),
        world.vertices().live(),
    );
    let contour = line(Vec3::new(-5.0, 5.0, 20.0), Vec3::new(15.0, 5.0, 20.0));
    world
        .projection(&above(), &contour, (5.0, 25.0), &faces)
        .expect("one chain");
    let after = (
        world.bodies().live(),
        world.faces().live(),
        world.edges().live(),
        world.vertices().live(),
    );
    assert_eq!(before, after);
}

#[test]
fn a_line_across_a_full_cylinder_is_one_closed_curve_over_both_sides() {
    // A cylinder of radius 3 about the x axis, from x = 0 to 10: its side is one Face that closes around −z.
    let mut world = World::new();
    let frame = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
    let body = column_on(&mut world, 1, frame, 3.0, 10.0);
    name_edges_and_vertices(&mut world);
    let side = world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
        .map(|f| f.id())
        .expect("a side");
    // A line across the axis at x = 5, skew: its sheet cuts the cylinder in an ellipse.
    let contour = line(Vec3::new(2.0, -8.0, 20.0), Vec3::new(8.0, 8.0, 20.0));
    let projection = only(
        world
            .projection(&above(), &contour, (5.0, 30.0), &[side])
            .expect("one closed curve"),
    );
    assert!(projection.closed && projection.pieces.len() == 1);
    // One closed piece without a joint starts at its first point: its least s, over y = −3, where its tangent lies
    // along d; from there it runs the way along which h grows, away from the plane (d is −z).
    let piece = &projection.pieces[0];
    let start = piece.curve.eval(piece.t0);
    assert!((start - Vec3::new(3.875, -3.0, 0.0)).length() < 1e-6, "{start:?}");
    assert!((piece.ends[0].at - start).length() < 1e-9 && (piece.ends[1].at - start).length() < 1e-6);
    let shortly = piece.curve.eval(piece.t0 + (piece.t1 - piece.t0) / 16.0);
    assert!(shortly.z < 0.0, "{shortly:?}");
    for piece in &projection.pieces {
        for k in 0..=8 {
            let t = piece.t0 + (piece.t1 - piece.t0) * f64::from(k) / 8.0;
            let p = piece.curve.eval(t);
            assert!(Vec3::new(0.0, p.y, p.z).length() - 3.0 < 1e-6, "on the cylinder");
        }
    }
}

#[test]
fn a_circle_onto_the_near_side_of_a_cylinder_is_one_closed_piece() {
    // A cylinder of radius 10 about the x axis, of length 20; the circle of radius 2 above its top line.
    let mut world = World::new();
    let frame = Frame::new(Vec3::new(-10.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let body = column_on(&mut world, 1, frame, 10.0, 20.0);
    name_edges_and_vertices(&mut world);
    let side = world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
        .map(|f| f.id())
        .expect("a side");
    let circle = Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 20.0), -Vec3::Z, Vec3::X).expect("a frame"),
        2.0,
    );
    let contour = ProfileContour {
        segments: vec![ProfileSegment {
            curve: Curve::Circle(circle),
            t0: 0.0,
            t1: TAU,
            direction: Direction::Along,
            name: Name::numbered(None, Token::Circle, 1),
        }],
        corners: Vec::new(),
        ends: None,
    };
    // Only the near side counts: the heights from the plane down to the axis.
    let projection = only(
        world
            .projection(&above(), &contour, (5.0, 20.0), &[side])
            .expect("one closed piece"),
    );
    assert_eq!((projection.pieces.len(), projection.closed), (1, true));
    let piece = &projection.pieces[0];
    for k in 0..=8 {
        let t = piece.t0 + (piece.t1 - piece.t0) * f64::from(k) / 8.0;
        let p = piece.curve.eval(t);
        assert!(
            (Vec3::new(0.0, p.y, p.z).length() - 10.0).abs() < 1e-6,
            "on the cylinder"
        );
        assert!(
            (Vec3::new(p.x, p.y, 0.0).length() - 2.0).abs() < 1e-6,
            "over the circle"
        );
    }
    // It runs as the circle runs, seen from above: from its start a quarter turn on lies at the angle π/2 of it.
    let quarter = piece.curve.eval(piece.t0 + (piece.t1 - piece.t0) / 4.0);
    let expected = circle.eval(FRAC_PI_2);
    assert!(
        quarter.x * expected.x + quarter.y * expected.y > 0.0,
        "{quarter:?} against {expected:?}"
    );
}

/// The open contour of the polyline through `points`.
fn polyline(points: &[Vec3]) -> ProfileContour {
    let n = u32::try_from(points.len()).expect("a few points");
    ProfileContour {
        segments: points
            .windows(2)
            .zip(1..)
            .map(|(w, k)| segment(w[0], w[1], k))
            .collect(),
        corners: points.to_vec(),
        ends: Some([
            Name::numbered(None, Token::SketchPoint, 1),
            Name::numbered(None, Token::SketchPoint, n),
        ]),
    }
}

/// The closed contour of the polygon through `points`.
fn polygon(points: &[Vec3]) -> ProfileContour {
    let n = points.len();
    ProfileContour {
        segments: (0..n)
            .zip(1..)
            .map(|(k, m)| segment(points[k], points[(k + 1) % n], m))
            .collect(),
        corners: points.to_vec(),
        ends: None,
    }
}

/// The Face of `body` that lies wholly at x = `x`.
fn wall_at(world: &World, body: BodyId, x: f64) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| {
            let b = f.bounding_box(&Transform::IDENTITY);
            (b.min.x - x).abs() < 1e-9 && (b.max.x - x).abs() < 1e-9
        })
        .map(|f| f.id())
        .expect("a wall at that x")
}

#[test]
fn a_line_ending_over_a_wall_runs_down_the_wall_from_the_side_edge_of_the_sheet() {
    let (world, body, _) = cube();
    let (top, wall) = (face_at(&world, body, 10.0), wall_at(&world, body, 10.0));
    let contour = line(Vec3::new(2.0, 5.0, 20.0), Vec3::new(10.0, 5.0, 20.0));
    let projection = only(
        world
            .projection(&above(), &contour, (5.0, 25.0), &[top, wall])
            .expect("one chain"),
    );
    assert_eq!((projection.pieces.len(), projection.closed), (2, false));
    assert_eq!((projection.pieces[0].face, projection.pieces[1].face), (top, wall));
    assert!((length(&projection, 1) - 10.0).abs() < 1e-9);
    assert!(projection.pieces[1].ends[1].at.dist(Vec3::new(10.0, 5.0, 0.0)) < 1e-9);
    // The piece down the wall lies over the end of the line, corner 1.
    assert_eq!(projection.pieces[1].ends[1].corner, Some(1));
}

#[test]
fn a_wall_under_the_line_lies_on_the_projection() {
    let (world, _, faces) = cube();
    let contour = line(Vec3::new(10.0, -5.0, 20.0), Vec3::new(10.0, 15.0, 20.0));
    assert!(matches!(
        world.projection(&above(), &contour, (5.0, 25.0), &faces),
        Err(ProjectionError::FaceOnSheet { source: 0, .. })
    ));
}

#[test]
fn a_line_over_an_edge_of_the_top_runs_along_that_edge_once() {
    let (world, body, _) = cube();
    let top = face_at(&world, body, 10.0);
    let contour = line(Vec3::new(10.0, -5.0, 20.0), Vec3::new(10.0, 15.0, 20.0));
    let projection = only(
        world
            .projection(&above(), &contour, (5.0, 25.0), &[top])
            .expect("one piece"),
    );
    assert_eq!(projection.pieces.len(), 1);
    assert_eq!(projection.pieces[0].face, top);
    assert!((length(&projection, 0) - 10.0).abs() < 1e-9);
    assert!(projection.pieces[0].pcurve.is_some());
}

#[test]
fn a_figure_of_eight_over_the_top_branches_at_its_crossing() {
    let (world, body, _) = cube();
    let top = face_at(&world, body, 10.0);
    let at = |x: f64, y: f64| Vec3::new(x, y, 20.0);
    let contour = polygon(&[at(2.0, 2.0), at(8.0, 8.0), at(8.0, 2.0), at(2.0, 8.0)]);
    match world.projection(&above(), &contour, (5.0, 25.0), &[top]) {
        Err(ProjectionError::Branches { at, .. }) => assert!(at.dist(Vec3::new(5.0, 5.0, 10.0)) < 1e-9, "{at:?}"),
        other => panic!("a branch, got {other:?}"),
    }
}

#[test]
fn a_figure_of_eight_whose_crossing_lies_beside_the_faces_projects() {
    // The crossing over (5, 5) lies beside a block that covers only x from 6 to 10.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::new(6.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 10.0));
    name_edges_and_vertices(&mut world);
    let top = face_at(&world, body, 10.0);
    let at = |x: f64, y: f64| Vec3::new(x, y, 20.0);
    let contour = polyline(&[at(2.0, 2.0), at(8.0, 8.0), at(8.0, 2.0), at(2.0, 8.0)]);
    let projection = only(
        world
            .projection(&above(), &contour, (5.0, 25.0), &[top])
            .expect("one chain"),
    );
    assert_eq!((projection.pieces.len(), projection.closed), (3, false));
    assert_eq!(
        projection.pieces.iter().map(|p| p.source).collect::<Vec<_>>(),
        vec![0, 1, 2]
    );
}

#[test]
fn a_contour_that_runs_back_over_itself_overlaps() {
    let (world, body, _) = cube();
    let top = face_at(&world, body, 10.0);
    let at = |x: f64, y: f64| Vec3::new(x, y, 20.0);
    let contour = polyline(&[
        at(2.0, 5.0),
        at(8.0, 5.0),
        at(8.0, 7.0),
        at(4.0, 7.0),
        at(4.0, 5.0),
        at(9.0, 5.0),
    ]);
    let result = world.projection(&above(), &contour, (5.0, 25.0), &[top]);
    assert!(
        matches!(result, Err(ProjectionError::SourceOverlaps { sources: [0, 4] })),
        "{result:?}"
    );
}

#[test]
fn the_start_of_a_closed_piece_follows_the_face_as_it_changes_a_little() {
    // The circle onto the near side of a cylinder, with the cylinder moved by a hundredth along y: where the closed
    // piece starts moves with it, by about as much.
    let start = |shift: f64| {
        let mut world = World::new();
        let frame = Frame::new(Vec3::new(-10.0, shift, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
        let body = column_on(&mut world, 1, frame, 10.0, 20.0);
        name_edges_and_vertices(&mut world);
        let side = world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
            .map(|f| f.id())
            .expect("a side");
        let circle = Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 20.0), -Vec3::Z, Vec3::X).expect("a frame"),
            2.0,
        );
        let contour = ProfileContour {
            segments: vec![ProfileSegment {
                curve: Curve::Circle(circle),
                t0: 0.0,
                t1: TAU,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Circle, 1),
            }],
            corners: Vec::new(),
            ends: None,
        };
        let projection = only(
            world
                .projection(&above(), &contour, (5.0, 20.0), &[side])
                .expect("one closed piece"),
        );
        projection.pieces[0].ends[0].at
    };
    let (a, b) = (start(0.0), start(0.01));
    assert!(a.dist(b) < 0.1, "{a:?} and {b:?}");
}

#[test]
fn the_first_point_of_a_closed_piece_that_does_not_go_around_follows_the_face() {
    // The line across a full cylinder, with the cylinder moved by a hundredth along y: the ellipse starts at its least
    // s, over y = −3 + shift, so its start moves by 6/16 of the shift along x and by the shift along y.
    let start = |shift: f64| {
        let mut world = World::new();
        let frame = Frame::new(Vec3::new(0.0, shift, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
        let body = column_on(&mut world, 1, frame, 3.0, 10.0);
        name_edges_and_vertices(&mut world);
        let side = world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
            .map(|f| f.id())
            .expect("a side");
        let contour = line(Vec3::new(2.0, -8.0, 20.0), Vec3::new(8.0, 8.0, 20.0));
        let projection = only(
            world
                .projection(&above(), &contour, (5.0, 30.0), &[side])
                .expect("one closed curve"),
        );
        projection.pieces[0].ends[0].at
    };
    let moved = start(0.01) - start(0.0);
    assert!(moved.dist(Vec3::new(0.01 * 6.0 / 16.0, 0.01, 0.0)) < 1e-6, "{moved:?}");
}
