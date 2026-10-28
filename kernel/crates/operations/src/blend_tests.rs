//! Tests of the blend on extruded boxes and cylinders: single edges, convex and concave, chains along tangential
//! edges, caps that shrink and grow, mitres, corners of three blends, and the failures; each result checked for valid
//! topology and geometry and for its volume against the hand calculation.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometry::{BlendSection, Circle, Curve, CurveEval, Frame, Law, Line, Surface};
use pm_naming::{Name, Token};
use pm_numerics::{Vec3, acos, atan2, sin, sqrt, tan};
use pm_topology::{BodyId, Direction, EdgeId, World};

use crate::boolean_tests::{block, column, column_on, extruded, name_all};
use crate::prelude::*;
use crate::tests::{segment, sheet};
use crate::{
    BlendCell, BlendChainSpec, BlendError, BlendOptions, BlendResult, BlendUnsupported, BoolOp, ProfileLoop,
    ProfileSegment, SweepCell,
};

/// The relative target of the volumes.
const VOLUME_TARGET: f64 = 1e-9;

/// The edge of `body` from `a` to `b` (in either direction), by the points of its vertices.
fn edge_between(world: &World, body: BodyId, a: Vec3, b: Vec3) -> EdgeId {
    let at = |p: Option<pm_topology::VertexRef<'_>>, q: Vec3| p.is_some_and(|v| v.point().dist(q) < 1e-9);
    world
        .body(body)
        .edges()
        .find(|e| (at(e.start(), a) && at(e.end(), b)) || (at(e.start(), b) && at(e.end(), a)))
        .map(|e| e.id())
        .expect("an edge between the two points")
}

/// The section of constant radius `r`.
fn radius(r: f64) -> Arc<BlendSection> {
    Arc::new(BlendSection::Circular(Law::Constant(r)))
}

/// Blends the chains of `r` on `body`, naming every face after its edge or vertex as the feature does.
fn fillet(world: &mut World, body: BodyId, chains: &[(Vec<EdgeId>, f64)]) -> Result<BlendResult, BlendError> {
    let feature = Name::numbered(None, Token::Fillet, 1);
    let specs: Vec<BlendChainSpec> = chains
        .iter()
        .map(|(edges, r)| BlendChainSpec {
            edges: edges.clone(),
            section: radius(*r),
            skip_unblendable: false,
        })
        .collect();
    world.blend(body, &specs, BlendOptions::default(), |w, cell| {
        let source = match cell {
            BlendCell::Blend(e) => w.edge(e).name().cloned(),
            BlendCell::Corner(v) => w.vertex(v).name().cloned(),
        };
        let token = match cell {
            BlendCell::Blend(_) => Token::Blend,
            BlendCell::Corner(_) => Token::Corner,
        };
        Some(Name::created(feature.clone(), token, source.into_iter().collect()))
    })
}

/// Checks the body after a blend: valid topology and geometry, and its volume against `volume`.
fn assert_valid_with_volume(world: &mut World, body: BodyId, volume: f64) {
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    let got = world
        .body(body)
        .mass_properties(VOLUME_TARGET * 1000.0)
        .expect("converges")
        .volume;
    assert!((got - volume).abs() <= 1e-6 * volume, "volume {got} against {volume}");
}

/// The cube of edge 10 at the origin, its edges and vertices named.
fn cube(world: &mut World) -> BodyId {
    let body = block(world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    name_all(world);
    body
}

#[test]
fn a_convex_edge_of_a_cube_loses_the_corner_of_its_quarter_cylinder() {
    // The top edge along x at y = 0 with r = 2: the cube loses the area (1 − π/4)·r² of its cross section over the
    // whole length 10, 1000 − (1 − π/4)·4·10 = 991.4159.
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(world.body(body).faces().count(), 7);
    assert_valid_with_volume(&mut world, body, 1000.0 - (1.0 - PI / 4.0) * 4.0 * 10.0);
}

/// The area (1 − π/4)·r² a blend of radius `r` takes from or adds to the cross section of a right-angled edge.
fn spandrel(r: f64) -> f64 {
    (1.0 - PI / 4.0) * r * r
}

/// The distance of the centroid of the spandrel of radius `r` from the lines through the centre of its arc:
/// (r³/2 − (πr²/4)·4r/(3π)) / ((1 − π/4)·r²) = r / (6·(1 − π/4)).
fn spandrel_centroid(r: f64) -> f64 {
    r / (6.0 * (1.0 - PI / 4.0))
}

/// The polygon of `corners` (counterclockwise in the xy-plane) extruded 10 up from z = 0, its objects named.
fn prism(world: &mut World, corners: &[(f64, f64)]) -> BodyId {
    let points: Vec<Vec3> = corners.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
    let count = points.len();
    let loops = [ProfileLoop {
        segments: (0..count)
            .map(|i| segment(points[i], points[(i + 1) % count], i as u32 + 1))
            .collect(),
        corners: points,
    }];
    let body = extruded(world, 1, 0.0, &loops, 10.0);
    name_all(world);
    body
}

/// An L-shaped prism, 10 high from z = 0: the square of 10 without the square from (4, 4) to (10, 10).
fn l_block(world: &mut World) -> BodyId {
    prism(
        world,
        &[
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 4.0),
            (4.0, 4.0),
            (4.0, 10.0),
            (0.0, 10.0),
        ],
    )
}

#[test]
fn a_concave_edge_gains_the_spandrel_of_its_quarter_cylinder() {
    // The inner vertical edge of the L at (4, 4), r = 2: the L of 64·10 = 640 gains (1 − π/4)·4 over the height 10.
    let mut world = World::new();
    let body = l_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(4.0, 4.0, 0.0), Vec3::new(4.0, 4.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_valid_with_volume(&mut world, body, 640.0 + spandrel(2.0) * 10.0);
}

#[test]
fn a_cap_grows_where_the_contact_curve_meets_the_continuation_of_its_edge() {
    // The top edge of the L along y = 4 from x = 4 to 10, r = 2. At (4, 4, 10) the contact curve on the top face
    // (y = 2) meets the top edge of the face x = 4 behind the vertex: that face grows by the spandrel. The L loses the
    // spandrel over the length 6: 640 − (1 − π/4)·4·6.
    let mut world = World::new();
    let body = l_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(4.0, 4.0, 10.0), Vec3::new(10.0, 4.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_valid_with_volume(&mut world, body, 640.0 - spandrel(2.0) * 6.0);
}

#[test]
fn the_four_top_edges_of_a_cube_meet_in_mitres() {
    // r = 2: every edge loses the spandrel over its length 10, and at each of the four corners the regions of both
    // edges overlap where both cylinders cut: at the height w above their axes the square of side r − √(r² − w²), so
    // ∫₀^r (r − √(r² − w²))² dw = r³·(5/3 − π/2) is counted twice. 1000 − 4·(1 − π/4)·4·10 + 4·8·(5/3 − π/2).
    let mut world = World::new();
    let body = cube(&mut world);
    let p = |x: f64, y: f64| Vec3::new(x, y, 10.0);
    let edges = vec![
        edge_between(&world, body, p(0.0, 0.0), p(10.0, 0.0)),
        edge_between(&world, body, p(10.0, 0.0), p(10.0, 10.0)),
        edge_between(&world, body, p(10.0, 10.0), p(0.0, 10.0)),
        edge_between(&world, body, p(0.0, 10.0), p(0.0, 0.0)),
    ];
    let result = fillet(&mut world, body, &[(edges, 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 4);
    let r: f64 = 2.0;
    let overlap = r * r * r * (5.0 / 3.0 - PI / 2.0);
    assert_valid_with_volume(&mut world, body, 1000.0 - 4.0 * spandrel(r) * 10.0 + 4.0 * overlap);
}

#[test]
fn three_edges_at_a_corner_of_a_cube_meet_in_a_sphere() {
    // r = 2 on the three edges at (0, 0, 10): each loses the spandrel over 10 − r beyond the box of side r at the
    // corner, and that box keeps only the eighth of the ball, r³·(1 − π/6). 1000 − 3·(1 − π/4)·4·8 − 8·(1 − π/6).
    let mut world = World::new();
    let body = cube(&mut world);
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let edges = vec![
        edge_between(&world, body, corner, Vec3::new(10.0, 0.0, 10.0)),
        edge_between(&world, body, corner, Vec3::new(0.0, 10.0, 10.0)),
        edge_between(&world, body, corner, Vec3::new(0.0, 0.0, 0.0)),
    ];
    let result = fillet(&mut world, body, &[(edges, 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 4, "three blends and the corner");
    let r: f64 = 2.0;
    let removed = 3.0 * spandrel(r) * (10.0 - r) + r * r * r * (1.0 - PI / 6.0);
    assert_valid_with_volume(&mut world, body, 1000.0 - removed);
}

#[test]
fn the_rim_of_a_cylinder_becomes_a_torus() {
    // The top circle of the cylinder R = 10, H = 10 with r = 2 (Pappus): the spandrel turns about the axis at the
    // distance R − r + r/(6·(1 − π/4)) of its centroid. π·100·10 − 2π·(8 + 1.5533)·(1 − π/4)·4.
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && e.curve().eval(0.0).z > 5.0)
        .map(|e| e.id())
        .expect("the top rim");
    let result = fillet(&mut world, body, &[(vec![rim], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    let r = 2.0;
    let removed = 2.0 * PI * (10.0 - r + spandrel_centroid(r)) * spandrel(r);
    assert_valid_with_volume(&mut world, body, PI * 100.0 * 10.0 - removed);
}

#[test]
fn the_rim_of_a_hole_becomes_a_torus() {
    // A hole of radius 3 through the cube, its top rim with r = 1: the spandrel turns at R + r − r/(6·(1 − π/4)).
    let mut world = World::new();
    let body = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 5.0, 3.0, -1.0, 12.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(&mut world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && e.curve().eval(0.0).z > 5.0)
        .map(|e| e.id())
        .expect("the top rim of the hole");
    let result = fillet(&mut world, body, &[(vec![rim], 1.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    let r = 1.0;
    let removed = 2.0 * PI * (3.0 + r - spandrel_centroid(r)) * spandrel(r);
    assert_valid_with_volume(&mut world, body, 1000.0 - PI * 9.0 * 10.0 - removed);
}

#[test]
fn the_foot_of_a_boss_gains_a_concave_torus() {
    // A cylinder R = 3, 5 high, united onto the top of the cube; its foot with r = 1 gains the spandrel turning at
    // R + r − r/(6·(1 − π/4)).
    let mut world = World::new();
    let body = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 5.0, 3.0, 10.0, 5.0);
    world.boolean(body, &[tool], BoolOp::Unite).expect("the boss");
    name_all(&mut world);
    let foot = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && (e.curve().eval(0.0).z - 10.0).abs() < 1e-9)
        .map(|e| e.id())
        .expect("the foot of the boss");
    let result = fillet(&mut world, body, &[(vec![foot], 1.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    let r = 1.0;
    let added = 2.0 * PI * (3.0 + r - spandrel_centroid(r)) * spandrel(r);
    assert_valid_with_volume(&mut world, body, 1000.0 + PI * 9.0 * 5.0 + added);
}

/// A rectangle from (0, 0) to (20, 10) with corners rounded by 3, extruded 10 up from z = 0.
fn rounded_block(world: &mut World) -> BodyId {
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let arc = |cx: f64, cy: f64, t0: f64, n: u32| ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(p(cx, cy), Vec3::Z, Vec3::X).expect("not parallel"),
            3.0,
        )),
        t0,
        t1: t0 + PI / 2.0,
        direction: Direction::Along,
        name: Name::numbered(None, Token::Circle, n),
    };
    let loops = [ProfileLoop {
        segments: vec![
            segment(p(3.0, 0.0), p(17.0, 0.0), 1),
            arc(17.0, 3.0, -PI / 2.0, 2),
            segment(p(20.0, 3.0), p(20.0, 7.0), 3),
            arc(17.0, 7.0, 0.0, 4),
            segment(p(17.0, 10.0), p(3.0, 10.0), 5),
            arc(3.0, 7.0, PI / 2.0, 6),
            segment(p(0.0, 7.0), p(0.0, 3.0), 7),
            arc(3.0, 3.0, PI, 8),
        ],
        corners: vec![
            p(3.0, 0.0),
            p(17.0, 0.0),
            p(20.0, 3.0),
            p(20.0, 7.0),
            p(17.0, 10.0),
            p(3.0, 10.0),
            p(0.0, 7.0),
            p(0.0, 3.0),
        ],
    }];
    let body = extruded(world, 1, 0.0, &loops, 10.0);
    name_all(world);
    body
}

/// The volume of the rounded block: (20·10 − (4 − π)·9)·10.
fn rounded_block_volume() -> f64 {
    (200.0 - (4.0 - PI) * 9.0) * 10.0
}

#[test]
fn one_edge_of_a_rounded_rim_propagates_around_it() {
    // One straight top edge with r = 1 propagates over the tangential arcs around the whole rim: the spandrel along
    // the straight pieces 2·14 + 2·4 = 36, and around the arcs (a whole turn together) at the distance
    // 3 − r + r/(6·(1 − π/4)) of its centroid from their centres (Pappus).
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 1.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 8, "one piece per edge of the rim");
    let shell = world.body(body).outer_shell().expect("a shell");
    assert_eq!(shell.genus(), Ok(0), "the pieces of tori at the arcs are discs");
    let r = 1.0;
    let removed = spandrel(r) * 36.0 + 2.0 * PI * (3.0 - r + spandrel_centroid(r)) * spandrel(r);
    assert_valid_with_volume(&mut world, body, rounded_block_volume() - removed);
}

#[test]
fn a_chain_ending_where_its_support_continues_tangentially_is_not_resolved_yet() {
    // The same edge without propagation: at its ends the side face continues tangentially into the faces of the arcs,
    // which would cap the blend along a tangency; a blend that carries on over the next support resolves it.
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let edge = edge_between(&world, body, Vec3::new(3.0, 0.0, 10.0), Vec3::new(17.0, 0.0, 10.0));
    let spec = BlendChainSpec {
        edges: vec![edge],
        section: radius(1.0),
        skip_unblendable: false,
    };
    let options = BlendOptions { propagate: false };
    let error = world
        .blend(body, &[spec], options, |_, _| None)
        .expect_err("not resolved");
    assert!(
        matches!(error, BlendError::Unsupported(BlendUnsupported::Vertex(_))),
        "{error:?}"
    );
}

#[test]
fn a_smooth_edge_is_refused_and_skipped_where_asked() {
    let mut world = World::new();
    let body = rounded_block(&mut world);
    let smooth = edge_between(&world, body, Vec3::new(3.0, 0.0, 0.0), Vec3::new(3.0, 0.0, 10.0));
    assert_eq!(
        fillet(&mut world, body, &[(vec![smooth], 1.0)]),
        Err(BlendError::SmoothEdge(smooth))
    );
    let spec = BlendChainSpec {
        edges: vec![smooth],
        section: radius(1.0),
        skip_unblendable: true,
    };
    let result = world.blend(body, &[spec], BlendOptions::default(), |_, _| None);
    assert_eq!(
        result,
        Ok(BlendResult { faces: Vec::new() }),
        "nothing to do, the body unchanged"
    );
    assert_eq!(world.body(body).faces().count(), 10);
}

#[test]
fn a_radius_below_the_minimum_size_is_too_small() {
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    assert_eq!(
        fillet(&mut world, body, &[(vec![edge], 1e-7)]),
        Err(BlendError::TooSmall(edge))
    );
}

#[test]
fn a_blend_wider_than_its_faces_overflows() {
    // r = 12 on a cube of 10: the contact curves lie beyond the faces.
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let faces = world.body(body).faces().count();
    let error = fillet(&mut world, body, &[(vec![edge], 12.0)]).expect_err("the blend does not fit");
    assert!(
        matches!(error, BlendError::NoCap(_)),
        "the contact curves do not reach the edges of the caps near the vertices: {error:?}"
    );
    assert_eq!(world.body(body).faces().count(), faces, "the body is unchanged");
}

#[test]
fn a_hole_in_the_strip_is_not_removed_with_it() {
    // A hole of radius 0.5 at (5, 1) through the cube lies in the strip of the top face that r = 2 removes.
    let mut world = World::new();
    let body = cube(&mut world);
    let tool = column(&mut world, 2, 5.0, 1.0, 0.5, -1.0, 12.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let error = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect_err("the hole is in the way");
    assert!(
        matches!(error, BlendError::Unsupported(BlendUnsupported::Strip(_))),
        "{error:?}"
    );
}

#[test]
fn chains_of_different_radii_at_a_vertex_are_not_resolved_yet() {
    let mut world = World::new();
    let body = cube(&mut world);
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let a = edge_between(&world, body, corner, Vec3::new(10.0, 0.0, 10.0));
    let b = edge_between(&world, body, corner, Vec3::new(0.0, 10.0, 10.0));
    let error = fillet(&mut world, body, &[(vec![a], 2.0), (vec![b], 1.0)]).expect_err("two rounds");
    assert!(
        matches!(error, BlendError::Unsupported(BlendUnsupported::Vertex(_))),
        "{error:?}"
    );
}

#[test]
fn an_elliptic_edge_needs_the_procedural_blend_surface() {
    // A hole drilled at 30° through the top face meets it in an ellipse.
    let mut world = World::new();
    let body = cube(&mut world);
    let axis = Vec3::new(0.0, 0.5, 1.0).normalized().expect("not zero");
    let frame = Frame::new(Vec3::new(5.0, 5.0, 5.0) - axis * 10.0, axis, Vec3::X).expect("not parallel");
    let tool = column_on(&mut world, 2, frame, 2.0, 20.0);
    world.boolean(body, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(&mut world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && e.curve().eval(0.0).z > 9.0)
        .map(|e| e.id())
        .expect("the top rim of the hole");
    assert_eq!(
        fillet(&mut world, body, &[(vec![rim], 1.0)]),
        Err(BlendError::Unsupported(BlendUnsupported::Surface(rim)))
    );
}

#[test]
fn all_edges_of_a_cube_end_in_spheres_at_every_corner() {
    // r = 2 on all twelve edges: each loses the spandrel over 10 − 2r between the corner boxes, and each of the eight
    // corner boxes keeps the eighth of the ball. 1000 − 12·(1 − π/4)·4·6 − 8·8·(1 − π/6).
    let mut world = World::new();
    let body = cube(&mut world);
    let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    assert_eq!(edges.len(), 12);
    let result = fillet(&mut world, body, &[(edges, 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 20, "twelve blends and eight corners");
    let r: f64 = 2.0;
    let removed = 12.0 * spandrel(r) * (10.0 - 2.0 * r) + 8.0 * r * r * r * (1.0 - PI / 6.0);
    assert_valid_with_volume(&mut world, body, 1000.0 - removed);
}

#[test]
fn two_separate_chains_in_one_call_get_their_faces_in_order() {
    // Two opposite top edges with r = 1 and r = 2, each capped at both ends.
    let mut world = World::new();
    let body = cube(&mut world);
    let a = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let b = edge_between(&world, body, Vec3::new(0.0, 10.0, 10.0), Vec3::new(10.0, 10.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![a], 1.0), (vec![b], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 2);
    let radius_of = |face| match world.face(face).surface() {
        Surface::Cylinder(c) => c.radius(),
        other => panic!("a blend of a line is a cylinder, not {other:?}"),
    };
    assert_eq!([radius_of(result.faces[0]), radius_of(result.faces[1])], [1.0, 2.0]);
    assert_valid_with_volume(&mut world, body, 1000.0 - (spandrel(1.0) + spandrel(2.0)) * 10.0);
}

/// The spandrel of radius `r` at the corner `p` of a cross section between the sides along the unit directions `a`
/// and `b` (in the plane (x, y)), and its centroid: the kite of the corner, the two tangent points and the centre
/// of the circle less the sector of the circle between the tangent points.
fn spandrel_at(p: Vec3, a: Vec3, b: Vec3, r: f64) -> (f64, Vec3) {
    let opening = acos(a.dot(b));
    let half = opening / 2.0;
    let bisector = (a + b).normalized().expect("an opening below π");
    let centre = p + bisector * (r / sin(half));
    let (ta, tb) = (p + a * (r / tan(half)), p + b * (r / tan(half)));
    let triangle = r * r / tan(half) / 2.0;
    let kite_centroid = ((p + ta + centre) * (1.0 / 3.0) + (p + tb + centre) * (1.0 / 3.0)) * 0.5;
    let theta = PI - opening;
    let sector = r * r * theta / 2.0;
    let sector_centroid = centre - bisector * (4.0 * r * sin(theta / 2.0) / (3.0 * theta));
    let area = 2.0 * triangle - sector;
    let centroid = (kite_centroid * (2.0 * triangle) - sector_centroid * sector) * (1.0 / area);
    (area, centroid)
}

#[test]
fn the_spandrel_of_a_right_corner_is_that_of_the_quarter_cylinder() {
    // The general corner against the right-angled special case.
    let (area, centroid) = spandrel_at(Vec3::ZERO, Vec3::X, Vec3::Y, 2.0);
    assert!((area - spandrel(2.0)).abs() < 1e-12);
    let c = 2.0 - spandrel_centroid(2.0);
    assert!(centroid.dist(Vec3::new(c, c, 0.0)) < 1e-12, "{centroid:?}");
}

#[test]
fn the_rims_of_a_frustum_become_tori_between_cone_and_planes() {
    // The frustum from radius 10 at y = 0 to 6 at y = 10 about the y axis, its two rims with r = 1: each removes its
    // spandrel turned about the axis at the distance of its centroid (Pappus). The volume of the frustum is
    // π·10/3·(100 + 60 + 36).
    let mut world = World::new();
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let corners = [p(0.0, 0.0), p(10.0, 0.0), p(6.0, 10.0), p(0.0, 10.0)];
    let loops = [ProfileLoop {
        segments: (0..4)
            .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners: corners.to_vec(),
    }];
    let profile = sheet(&mut world, &loops);
    let body = world
        .revolve(
            profile,
            &Line::new(Vec3::ZERO, Vec3::Y),
            2.0 * PI,
            Name::numbered(None, Token::Body, 2),
            |w, cell| {
                let feature = Name::numbered(None, Token::Revolve, 1);
                match cell {
                    SweepCell::Side(e, _) => Some(Name::created(
                        feature,
                        Token::Side,
                        w.edge(e).name().into_iter().cloned().collect(),
                    )),
                    _ => None,
                }
            },
        )
        .expect("a solid of revolution");
    world.remove_body(profile);
    name_all(&mut world);
    let rim = |world: &World, y: f64| {
        world
            .body(body)
            .edges()
            .find(|e| e.is_ring() && (e.curve().eval(0.0).y - y).abs() < 1e-9)
            .map(|e| e.id())
            .expect("a rim")
    };
    let (bottom, top) = (rim(&world, 0.0), rim(&world, 10.0));
    let result = fillet(&mut world, body, &[(vec![bottom, top], 1.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 2);
    let side = (p(6.0, 10.0) - p(10.0, 0.0)).normalized().expect("not zero");
    let (a0, c0) = spandrel_at(p(10.0, 0.0), -Vec3::X, side, 1.0);
    let (a1, c1) = spandrel_at(p(6.0, 10.0), -Vec3::X, -side, 1.0);
    let removed = 2.0 * PI * (a0 * c0.x + a1 * c1.x);
    let frustum = PI * 10.0 / 3.0 * (100.0 + 60.0 + 36.0);
    assert_valid_with_volume(&mut world, body, frustum - removed);
}

#[test]
fn the_edges_between_two_cylinders_become_cylinders() {
    // The lens of the circles of radius 10 about (±6, 0), extruded 10 up; its two vertical edges at (0, ±8) with
    // r = 1. The circle of the blend touches both circles from inside, its centre on x = 0 at 10 − r from both
    // centres. Each corner loses the region between both arcs and the circle of the blend: the triangle of the
    // corner and the tangent points, plus the segments of both arcs, less the segment of the blend.
    let mut world = World::new();
    let arc = |cx: f64, t0: f64, t1: f64, n: u32| ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::new(cx, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel"),
            10.0,
        )),
        t0,
        t1,
        direction: Direction::Along,
        name: Name::numbered(None, Token::Circle, n),
    };
    let phi = atan2(8.0, -6.0);
    let (top, bottom) = (Vec3::new(0.0, 8.0, 0.0), Vec3::new(0.0, -8.0, 0.0));
    let loops = [ProfileLoop {
        segments: vec![arc(6.0, phi, 2.0 * PI - phi, 1), arc(-6.0, phi - PI, PI - phi, 2)],
        corners: vec![top, bottom],
    }];
    let body = extruded(&mut world, 1, 0.0, &loops, 10.0);
    name_all(&mut world);
    let edges = vec![
        edge_between(&world, body, top, top + Vec3::Z * 10.0),
        edge_between(&world, body, bottom, bottom + Vec3::Z * 10.0),
    ];
    let result = fillet(&mut world, body, &[(edges, 1.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 2);
    let segment_area = |radius: f64, angle: f64| radius * radius * (angle - sin(angle)) / 2.0;
    let lens = 2.0 * segment_area(10.0, 2.0 * acos(0.6));
    let r: f64 = 1.0;
    let centre = Vec3::new(0.0, sqrt((10.0 - r) * (10.0 - r) - 36.0), 0.0);
    let o1 = Vec3::new(6.0, 0.0, 0.0);
    let o2 = Vec3::new(-6.0, 0.0, 0.0);
    let t1 = o1 + (centre - o1) * (10.0 / (10.0 - r));
    let t2 = o2 + (centre - o2) * (10.0 / (10.0 - r));
    let triangle = ((t1 - top).cross(t2 - top)).length() / 2.0;
    let arc_angle =
        |o: Vec3, a: Vec3, b: Vec3| acos((a - o).normalized().expect("").dot((b - o).normalized().expect("")));
    let corner =
        triangle + 2.0 * segment_area(10.0, arc_angle(o1, t1, top)) - segment_area(r, arc_angle(centre, t1, t2));
    assert_valid_with_volume(&mut world, body, (lens - 2.0 * corner) * 10.0);
}

#[test]
fn two_rounds_on_a_face_too_narrow_for_both_are_not_resolved_yet() {
    // The face y = 0 of a block 6 wide between its two vertical edges: rounds of 2.9 fit beside each other, and of 4
    // each overlaps the strip of the other, which would consume the face and cut the rounds against each other.
    for (r, fits) in [(2.9, true), (4.0, false)] {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(6.0, 10.0, 10.0));
        name_all(&mut world);
        let edges = vec![
            edge_between(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0)),
            edge_between(&world, body, Vec3::new(6.0, 0.0, 0.0), Vec3::new(6.0, 0.0, 10.0)),
        ];
        let result = fillet(&mut world, body, &[(edges, r)]);
        if fits {
            assert_eq!(result.expect("the rounds fit").faces.len(), 2);
            assert_valid_with_volume(&mut world, body, 600.0 - 2.0 * spandrel(r) * 10.0);
        } else {
            let error = result.expect_err("the rounds overlap");
            assert!(
                matches!(error, BlendError::Unsupported(BlendUnsupported::Strip(_))),
                "r = {r}: {error:?}"
            );
        }
    }
}

#[test]
fn two_rounds_that_meet_in_the_middle_of_a_face_make_a_full_round() {
    // The same face with r = 3, half its width: both contact curves lie on the line x = 3 and share it; the face
    // vanishes in the two strips, and the caps of both blends on the top and bottom faces meet at (3, 0). The block
    // loses two spandrels over its height, 600 − 2·(1 − π/4)·9·10. Faces: six without the face y = 0 plus the two
    // quarter cylinders; edges: the two vertical edges at y = 10, the three contact lines and five on each of the
    // top and bottom faces (two sides, the back and the two arcs); vertices: five on each of them.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(6.0, 10.0, 10.0));
    name_all(&mut world);
    let edges = vec![
        edge_between(&world, body, Vec3::ZERO, Vec3::new(0.0, 0.0, 10.0)),
        edge_between(&world, body, Vec3::new(6.0, 0.0, 0.0), Vec3::new(6.0, 0.0, 10.0)),
    ];
    let result = fillet(&mut world, body, &[(edges, 3.0)]).expect("the full round succeeds");
    assert_eq!(result.faces.len(), 2);
    let b = world.body(body);
    assert_eq!(
        (b.faces().count(), b.edges().count(), b.vertices().count()),
        (7, 15, 10)
    );
    let shared = b
        .edges()
        .find(|e| e.lanes().all(|l| l.face().blend().is_some()))
        .expect("an edge between the two blends");
    assert!(shared.is_smooth(), "the rounds meet tangentially");
    assert_valid_with_volume(&mut world, body, 600.0 - 2.0 * spandrel(3.0) * 10.0);
}

#[test]
fn a_round_as_wide_as_its_face_takes_the_face_and_ends_on_its_other_edge() {
    // A bar 10 long, 2 deep and 10 high; the top edge along x at y = 0 with r = 2, the depth of the top face: the
    // contact curve on the top face lies on its back edge (y = 2, z = 10), which becomes the edge between the blend
    // and the back face, and the cap edges of the top face at x = 0 and x = 10 end where the contact curve does, in
    // their far vertices. The top face vanishes without a sliver; the bar loses the spandrel over its length:
    // 200 − (1 − π/4)·4·10. Faces: six without the top face plus the blend.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 2.0, 10.0));
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let back = edge_between(&world, body, Vec3::new(0.0, 2.0, 10.0), Vec3::new(10.0, 2.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(world.body(body).faces().count(), 6);
    let lanes: Vec<bool> = world.edge(back).lanes().map(|l| l.face().blend().is_some()).collect();
    assert_eq!(lanes.len(), 2, "the back edge stays");
    assert!(lanes.contains(&true), "the back edge borders the blend");
    assert!(
        !world.edge(back).is_smooth(),
        "the blend meets the back face at a right angle"
    );
    assert_valid_with_volume(&mut world, body, 200.0 - spandrel(2.0) * 10.0);
}

#[test]
fn a_contact_curve_that_reaches_the_far_vertex_of_a_cap_edge_ends_there() {
    // The prism of the rectangle (0, 0)–(10, 6) with the step (10, 2)–(14, 6) added; its top edge along x at y = 0
    // with r = 2. At x = 10 the cap face x = 10 is only 2 deep: the contact curve on the top face (y = 2) reaches its
    // top edge in its far vertex (10, 2, 10), where the step continues the contact line. The whole edge lies in the
    // strip; the cap face keeps its quarter circle. The prism of area 60 + 16 loses the spandrel over the length 10:
    // 760 − (1 − π/4)·4·10. Faces: eight and the blend.
    let mut world = World::new();
    let body = prism(
        &mut world,
        &[
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 2.0),
            (14.0, 2.0),
            (14.0, 6.0),
            (0.0, 6.0),
        ],
    );
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let result = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    assert_eq!(result.faces.len(), 1);
    assert_eq!(world.body(body).faces().count(), 9);
    assert!(
        world
            .body(body)
            .vertices()
            .any(|v| v.point().dist(Vec3::new(10.0, 2.0, 10.0)) < 1e-12),
        "the vertex the contact curve reaches stays"
    );
    assert_valid_with_volume(&mut world, body, 760.0 - spandrel(2.0) * 10.0);
}

#[test]
fn an_edge_cut_back_at_one_end_grows_at_the_other() {
    // A step: the profile 30 wide, 7.5 high for x ≤ 22 and 3 high beyond, extruded 10. With r = 5 the top edge of
    // the end face x = 30 cuts the top edge of the low face y = 3 back to x = 25, and the top edge of the riser x = 22
    // lets the same edge grow beyond (22, 3, 10) to x = 17: one edge of the body, split at one end (the piece that
    // keeps its ID goes with the strip) and continued at the other. The profile of area 225 − 36 loses the spandrel
    // of 5 over the lengths 3 and 4.5: 1890 − (1 − π/4)·25·7.5.
    let mut world = World::new();
    let body = prism(
        &mut world,
        &[
            (0.0, 0.0),
            (30.0, 0.0),
            (30.0, 3.0),
            (22.0, 3.0),
            (22.0, 7.5),
            (0.0, 7.5),
        ],
    );
    let end = edge_between(&world, body, Vec3::new(30.0, 0.0, 10.0), Vec3::new(30.0, 3.0, 10.0));
    let riser = edge_between(&world, body, Vec3::new(22.0, 3.0, 10.0), Vec3::new(22.0, 7.5, 10.0));
    let result = fillet(&mut world, body, &[(vec![end], 5.0), (vec![riser], 5.0)]).expect("the blends succeed");
    assert_eq!(result.faces.len(), 2);
    // The rest of the edge and its continuation are one edge again.
    edge_between(&world, body, Vec3::new(25.0, 3.0, 10.0), Vec3::new(17.0, 3.0, 10.0));
    assert_valid_with_volume(&mut world, body, 1890.0 - spandrel(5.0) * 7.5);
}
