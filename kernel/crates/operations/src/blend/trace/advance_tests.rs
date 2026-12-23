//! Tests of the corner whose ball stands beyond the faces at its vertex, on boxes with a wall in two faces of one
//! plane: rounded past the edge between them, the box is the one with the wall in one face, and its volume that of the
//! hand calculation.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_numerics::Vec3;
use pm_topology::{BlendKind, BodyId, EdgeId, World};

use crate::blend_tests::{edge_between, fillet_with};
use crate::boolean_tests::{name_all, prism_at};
use crate::{BlendError, BlendOptions, BlendResult, Propagation};

/// The sides of the box along x, y and z.
const BOX: [f64; 3] = [20.0, 10.0, 5.0];

/// How far the edges between the faces of one wall stand from the corner at the origin.
const NARROW: f64 = 0.5;

/// The relative target of the volumes.
const VOLUME_TARGET: f64 = 1e-9;

/// The box from the origin with its wall y = 0 in two faces that meet at x = [`NARROW`], and with `both` its wall
/// x = 0 in two that meet at y = [`NARROW`]; and its edges at the corner (0, 0, 5): the upright one, that along x and
/// that along y, each as far as the face of its wall at the corner reaches.
fn split_box(both: bool) -> (World, BodyId, [EdgeId; 3]) {
    let [a, b, c] = BOX;
    let mut corners = vec![(0.0, 0.0), (NARROW, 0.0), (a, 0.0), (a, b), (0.0, b)];
    if both {
        corners.push((0.0, NARROW));
    }
    let mut world = World::new();
    let body = prism_at(&mut world, 1, &corners, 0.0, c);
    name_all(&mut world);
    let corner = Vec3::new(0.0, 0.0, c);
    let along_y = if both { NARROW } else { b };
    let edges = [Vec3::ZERO, Vec3::new(NARROW, 0.0, c), Vec3::new(0.0, along_y, c)]
        .map(|far| edge_between(&world, body, corner, far));
    (world, body, edges)
}

/// Rounds `edges` with the radius `r`, along the edges that go on tangentially or without them.
fn rounded(
    (world, body, edges): &mut (World, BodyId, [EdgeId; 3]),
    r: f64,
    propagation: Propagation,
) -> Result<BlendResult, BlendError> {
    let options = BlendOptions {
        propagation,
        ..BlendOptions::default()
    };
    let result = fillet_with(world, *body, &[(edges.to_vec(), r)], options)?;
    name_all(world);
    Ok(result)
}

/// Checks that `body` is valid, holds the box less `removed`, and has one corner and `ends` flat end faces.
fn assert_rounded(world: &World, body: BodyId, removed: f64, ends: usize) {
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let volume = world
        .body(body)
        .mass_properties(VOLUME_TARGET)
        .expect("converges")
        .volume;
    let expected = BOX.iter().product::<f64>() - removed;
    assert!(
        (volume - expected).abs() < VOLUME_TARGET * expected,
        "{volume} for {expected}"
    );
    let count = |kind: fn(&BlendKind) -> bool| {
        let faces = world.body(body).faces();
        faces.filter(|f| f.blend().is_some_and(kind)).count()
    };
    assert_eq!(count(|k| matches!(k, BlendKind::Corner)), 1, "one corner");
    assert_eq!(count(|k| matches!(k, BlendKind::End)), ends, "flat end faces");
}

/// What rounds of the radius `r` take away along edges of the length `length` in all, beyond the ball of their corner,
/// and at that corner: the square of the side r less its quarter disc, and the cube less its eighth of a ball.
fn removed(r: f64, length: f64) -> f64 {
    (1.0 - PI / 4.0) * r * r * length + (1.0 - PI / 6.0) * r * r * r
}

#[test]
fn a_ball_wider_than_a_wall_stands_on_the_face_that_continues_it() {
    // The ball touches the first face of the wall below the radius 0.5, the edge between the two at it, and the second
    // face above it. The upright round changes its face, that along x begins on the edge beyond.
    for r in [0.4, NARROW, 0.6, 2.0] {
        let mut part = split_box(false);
        rounded(&mut part, r, Propagation::BodyAsRounded).unwrap_or_else(|e| panic!("r = {r}: {e:?}"));
        let [a, b, c] = BOX;
        assert_rounded(&part.0, part.1, removed(r, a + b + c - 3.0 * r), 0);
    }
}

#[test]
fn a_ball_wider_than_two_walls_moves_over_both_edges() {
    for r in [0.4, NARROW, 0.6, 2.0] {
        let mut part = split_box(true);
        rounded(&mut part, r, Propagation::BodyAsRounded).unwrap_or_else(|e| panic!("r = {r}: {e:?}"));
        let [a, b, c] = BOX;
        assert_rounded(&part.0, part.1, removed(r, a + b + c - 3.0 * r), 0);
    }
}

#[test]
fn a_corner_that_takes_the_last_edge_of_a_chain_ends_flat_across_the_edge_that_goes_on() {
    // Without the edge beyond, the round along x is as long as the ball is short of the first face. From the radius
    // 0.5 on nothing of it is left, and the flat face stands beside the ball.
    for (r, along_x) in [(0.4, NARROW - 0.4), (NARROW, 0.0), (0.6, 0.0), (2.0, 0.0)] {
        let mut part = split_box(false);
        rounded(&mut part, r, Propagation::None).unwrap_or_else(|e| panic!("r = {r}: {e:?}"));
        let [_, b, c] = BOX;
        assert_rounded(&part.0, part.1, removed(r, along_x + b + c - 2.0 * r), 1);
    }
}

#[test]
fn a_corner_does_not_end_flat_on_two_sides() {
    let mut part = split_box(true);
    let before = part.0.clone();
    let result = rounded(&mut part, 0.6, Propagation::None);
    assert!(matches!(result, Err(BlendError::CornerFailed(_))), "{result:?}");
    assert_eq!(part.0.deep_check(None), before.deep_check(None), "the body as it was");
}
