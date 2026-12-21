//! Tests of deleting faces and patching what they leave: fillets and chamfers give their sharp edges back, holes and
//! pockets close, faces with corners meet in points and new edges; each result checked for valid topology and geometry
//! and for its volume against the hand calculation, with the names of what stays. And the failures, which leave the
//! world as it was.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_geometric_algorithms::{AtDistance, MeetingPoint};
use pm_geometry::{Circle, Curve, CurveEval, Frame, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{Box2, LINEAR_RESOLUTION, SolveError, Vec2, Vec3, sqrt};
use pm_topology::{BodyId, BodyKind, CheckScope, Direction, EdgeId, FaceId, VertexId, World};

use crate::blend_tests::{chamfer, chamfered_hole, edge_between, fillet, ring_at};
use crate::boolean_tests::{block, column, cube, extruded_from, name_all, prism_at};
use crate::prelude::*;
use crate::tests::{faces_only, name, rectangle, segment, sheet};
use crate::{BoolOp, PatchError, ProfileLoop, ProfileSegment};

/// The relative target of the volumes.
const VOLUME_TARGET: f64 = 1e-9;

/// The faces, edges and vertices of `body`.
fn counts(world: &World, body: BodyId) -> (usize, usize, usize) {
    let b = world.body(body);
    (b.faces().count(), b.edges().count(), b.vertices().count())
}

/// The names of the faces of `body`, ascending.
fn face_names(world: &World, body: BodyId) -> Vec<Name> {
    let mut names: Vec<Name> = world.body(body).faces().map(|f| f.name().clone()).collect();
    names.sort();
    names
}

/// Asserts that `body` is valid by the full check, of the kind `kind`, and encloses `volume` if it is a solid. Names
/// the new edges and vertices first, as the feature layer does at the end of a feature.
fn assert_valid(world: &mut World, body: BodyId, kind: BodyKind, volume: Option<f64>) {
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check of the body");
    assert_eq!(world.body(body).kind(), kind);
    if let Some(volume) = volume {
        let got = world
            .body(body)
            .mass_properties(VOLUME_TARGET * volume)
            .expect("converges")
            .volume;
        assert!((got - volume).abs() <= 1e-6 * volume, "volume {got} against {volume}");
    }
}

/// Asserts that `world` has the bodies, faces, edges and vertices of `before`, unchanged.
fn assert_unchanged(world: &World, before: &World) {
    assert!(
        world.bodies().diff(before.bodies()).is_empty(),
        "the bodies are unchanged"
    );
    assert!(world.faces().diff(before.faces()).is_empty(), "the faces are unchanged");
    assert!(world.edges().diff(before.edges()).is_empty(), "the edges are unchanged");
    assert!(
        world.vertices().diff(before.vertices()).is_empty(),
        "the vertices are unchanged"
    );
}

/// The faces of `body` on a surface for which `on` holds.
fn faces_on(world: &World, body: BodyId, on: impl Fn(&Surface) -> bool) -> Vec<FaceId> {
    world
        .body(body)
        .faces()
        .filter(|f| on(f.surface()))
        .map(|f| f.id())
        .collect()
}

/// The face of `body` whose points all have the coordinate `axis` (0 x, 1 y, 2 z) at `at`.
fn face_at(world: &World, body: BodyId, axis: usize, at: f64) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| {
            f.lanes()
                .flat_map(|l| l.edge().vertices())
                .all(|v| ([v.point().x, v.point().y, v.point().z][axis] - at).abs() < 1e-9)
        })
        .map(|f| f.id())
        .expect("a face at that coordinate")
}

#[test]
fn a_fillet_on_a_convex_edge_gives_the_sharp_edge_back() {
    let mut world = World::new();
    let body = cube(&mut world);
    name_all(&mut world);
    let names = face_names(&world, body);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let blend = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    // The edges of the cube that the fillet left alone keep their names; the edge where top and front meet again is
    // new and has none until the end of the feature.
    let kept: Vec<Name> = world.body(body).edges().filter_map(|e| e.name().cloned()).collect();

    let patched = world
        .delete_and_patch_faces(&blend.faces)
        .expect("top and front meet again");
    assert_eq!(patched.len(), 1);
    let cube = patched[0];
    assert!(
        world.bodies().try_get(body).is_none(),
        "the patched body takes the place of the old one"
    );
    assert_eq!(counts(&world, cube), (6, 12, 8));
    assert_eq!(face_names(&world, cube), names);
    assert_eq!(world.body(cube).name(), &name(pm_naming::Token::Body, 1));
    let unnamed = world.body(cube).edges().filter(|e| e.name().is_none()).count();
    assert_eq!(unnamed, 1);
    assert!(
        world
            .body(cube)
            .edges()
            .filter_map(|e| e.name().cloned())
            .all(|n| kept.contains(&n))
    );
    assert_valid(&mut world, cube, BodyKind::Solid, Some(1000.0));
}

#[test]
fn a_chamfer_gives_the_sharp_edge_back() {
    for (left, right) in [(2.0, 2.0), (1.0, 3.0)] {
        let mut world = World::new();
        let body = cube(&mut world);
        let edge = edge_between(&world, body, Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 10.0));
        let blend = chamfer(&mut world, body, vec![edge], left, right).expect("the chamfer succeeds");
        let patched = world
            .delete_and_patch_faces(&blend.faces)
            .expect("the sides meet again");
        assert_eq!(counts(&world, patched[0]), (6, 12, 8));
        assert_valid(&mut world, patched[0], BodyKind::Solid, Some(1000.0));
    }
}

#[test]
fn a_fillet_on_a_concave_edge_gives_the_inner_corner_back() {
    // An L of 10 × 10 less 6 × 6, 5 high: its inner edge at (4, 4) is concave. Without the fillet the L is whole.
    let mut world = World::new();
    let corners = [
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0, 4.0),
        (4.0, 4.0),
        (4.0, 10.0),
        (0.0, 10.0),
    ];
    let body = prism_at(&mut world, 1, &corners, 0.0, 5.0);
    name_all(&mut world);
    let edge = edge_between(&world, body, Vec3::new(4.0, 4.0, 0.0), Vec3::new(4.0, 4.0, 5.0));
    let blend = fillet(&mut world, body, &[(vec![edge], 1.5)]).expect("the blend succeeds");
    let patched = world
        .delete_and_patch_faces(&blend.faces)
        .expect("the walls meet again");
    assert_eq!(counts(&world, patched[0]), (8, 18, 12));
    assert_valid(&mut world, patched[0], BodyKind::Solid, Some(64.0 * 5.0));
}

/// The edge of the cube of the tests of the vertex blend, in mm.
const CUBE_EDGE: f64 = 10.0;

/// The cube of [`CUBE_EDGE`] with the fillets of `radius` on the three edges at its corner `corner`, each of whose
/// coordinates is 0 or the edge: the body and the faces of the blend, three cylinders about the lines along the axes
/// that lie `radius` inside the faces at the corner, and the sphere of the corner.
fn cube_with_a_vertex_blend_at(world: &mut World, corner: Vec3, radius: f64) -> (BodyId, Vec<FaceId>) {
    let body = cube(world);
    let ends = [
        Vec3::new(CUBE_EDGE - corner.x, corner.y, corner.z),
        Vec3::new(corner.x, CUBE_EDGE - corner.y, corner.z),
        Vec3::new(corner.x, corner.y, CUBE_EDGE - corner.z),
    ];
    let edges = ends.iter().map(|&end| edge_between(world, body, corner, end)).collect();
    let blend = fillet(world, body, &[(edges, radius)]).expect("the blend succeeds");
    assert_eq!(blend.faces.len(), 4);
    (body, blend.faces)
}

/// The cube of 10 with the fillets of 2 on the three edges at its corner (10, 0, 10).
fn cube_with_a_vertex_blend(world: &mut World) -> (BodyId, Vec<FaceId>) {
    cube_with_a_vertex_blend_at(world, Vec3::new(CUBE_EDGE, 0.0, CUBE_EDGE), 2.0)
}

/// x³, multiplied out: the power function of the platform is not deterministic.
fn cubed(x: f64) -> f64 {
    x * x * x
}

/// The volume of the cube of [`CUBE_EDGE`] whose three rounds of `radius` at one corner are grown until they meet, in
/// mm³, from closed forms that do not use the kernel.
///
/// Measured from the corner along the three edges, a round on the edge along a removes from the cube the prism, as long
/// as the edge, of the spandrel S = {(u, v): u < r, v < r, (u − r)² + (v − r)² > r²} in (b, c), and likewise for the
/// other two. The body that the three grown rounds enclose is the cube less the union of the three prisms, by inclusion
/// and exclusion: three prisms of the area (1 − π/4) r² and the length of the edge; less three pairs, each the integral
/// of the squared width r − √(2 r c − c²) of S at c, r³ (5/3 − π/2); plus the triple, which lies in the cube of side r
/// where each two of the three distances from the axes have a squared sum above r²: either all three are at least
/// m r, m = 1/√2, or exactly one is below, and then the other two are above √(r² − x²), whence
/// r³ ((1 − m)³ + 3 ∫₀ᵐ (1 − √(1 − x²))² dx) = r³ ((1 − m)³ + 6 m − m³ − 3/2 − 3π/4).
fn cube_with_its_rounds_grown_to_their_meeting(radius: f64) -> f64 {
    let m = 1.0 / sqrt(2.0);
    let prism = (1.0 - PI / 4.0) * radius * radius * CUBE_EDGE;
    let pair = cubed(radius) * (5.0 / 3.0 - PI / 2.0);
    let triple = cubed(radius) * (cubed(1.0 - m) + 6.0 * m - cubed(m) - 1.5 - 3.0 * PI / 4.0);
    cubed(CUBE_EDGE) - (3.0 * prism - 3.0 * pair + triple)
}

#[test]
fn the_volume_of_the_rounds_grown_to_their_meeting_agrees_with_a_quadrature_of_their_spandrels() {
    // The union of the three prisms by a midpoint rule over the cube of side r at the corner, the prisms beyond it being
    // prisms of the spandrel alone: the cells that straddle the boundary of S limit the rule to some 10⁻³ mm³ at 100³.
    let (radius, cells) = (2.0, 100);
    let width = radius / cells as f64;
    let outside = |u: f64, v: f64| (u - radius) * (u - radius) + (v - radius) * (v - radius) > radius * radius;
    let mut inside_the_union = 0_usize;
    for i in 0..cells {
        for j in 0..cells {
            for k in 0..cells {
                let (a, b, c) = (
                    (i as f64 + 0.5) * width,
                    (j as f64 + 0.5) * width,
                    (k as f64 + 0.5) * width,
                );
                inside_the_union += usize::from(outside(b, c) || outside(a, c) || outside(a, b));
            }
        }
    }
    let corner = inside_the_union as f64 * cubed(width);
    let spandrel = (1.0 - PI / 4.0) * radius * radius;
    let union = corner + 3.0 * (CUBE_EDGE - radius) * spandrel;
    let volume = cube_with_its_rounds_grown_to_their_meeting(radius);
    assert!(
        (cubed(CUBE_EDGE) - union - volume).abs() < 5e-3,
        "{volume} against {}",
        cubed(CUBE_EDGE) - union
    );
}

#[test]
fn the_three_fillets_of_a_vertex_blend_meet_in_one_point_from_the_middle_of_their_gap() {
    // The cylinders (y − 2)² + (z − 8)² = 4, (x − 8)² + (z − 8)² = 4 and (x − 8)² + (y − 2)² = 4 meet where all three
    // squares are 2: (8 + √2, 2 − √2, 8 + √2) on the side of the corner. Their normals there are pairwise at 60° (the
    // dot products of the unit normals have the absolute value ½), their triple product has the absolute value 1/√2:
    // the three distances have a well-conditioned point, and Newton finds it from the middle of the gap, the centroid of
    // the vertices of the sphere, though not from any of those vertices, where two of the three surfaces are tangent.
    let mut world = World::new();
    let (body, _) = cube_with_a_vertex_blend(&mut world);
    let fillets = faces_on(&world, body, |s| matches!(s, Surface::Cylinder(_)));
    assert_eq!(fillets.len(), 3);
    let surfaces: Vec<&Surface> = fillets.iter().map(|&f| world.face(f).surface()).collect();
    let sphere = faces_on(&world, body, |s| matches!(s, Surface::Sphere(_)));
    let mut vertices: Vec<(VertexId, Vec3)> = world
        .face(sphere[0])
        .lanes()
        .flat_map(|lane| lane.edge().vertices())
        .map(|vertex| (vertex.id(), vertex.point()))
        .collect();
    vertices.sort_by_key(|&(id, _)| id);
    vertices.dedup_by_key(|&mut (id, _)| id);
    assert_eq!(vertices.len(), 3);
    let middle = Vec3::centroid(vertices.iter().map(|&(_, point)| point));
    assert!(
        middle.coincides(Vec3::new(26.0 / 3.0, 4.0 / 3.0, 26.0 / 3.0), 1e-12),
        "{middle:?}"
    );
    // The three surfaces at the distance 0, with the foot of `point` on each as the place their feet are sought from.
    let feet_of = |point: Vec3| {
        [0, 1, 2].map(|k| {
            surfaces[k]
                .foot(point, Vec2::ZERO, Box2::unbounded(), LINEAR_RESOLUTION)
                .expect("an analytic surface has a foot")
        })
    };
    let sides_at = |point: Vec3| {
        let feet = feet_of(point);
        [0, 1, 2].map(|k| AtDistance {
            surface: surfaces[k],
            distance: 0.0,
            near: feet[k],
        })
    };
    let expected = Vec3::new(8.0 + sqrt(2.0), 2.0 - sqrt(2.0), 8.0 + sqrt(2.0));
    // The first step of Newton from the middle is the common point of the three tangent planes at its feet, and here it
    // is the point itself: the point lies on the line from each axis through the middle, so in each tangent plane.
    for (surface, foot) in surfaces.iter().zip(feet_of(middle)) {
        let at = surface.derivatives(foot.x, foot.y, 1);
        let normal = at.normal().expect("a cylinder has a normal");
        assert!(normal.dot(expected - at.at(0, 0)).abs() < 1e-9);
    }
    let found = MeetingPoint::at_distances(sides_at(middle), middle).expect("the three fillets cross each other");
    assert!(found.position.coincides(expected, 1e-9), "{:?}", found.position);
    // Two of the three surfaces touch at each vertex of the sphere: the normals are not independent there.
    for &(_, vertex) in &vertices {
        assert_eq!(
            MeetingPoint::at_distances(sides_at(vertex), vertex).map(|met| met.position),
            Err(SolveError::Singular),
            "{vertex:?}"
        );
    }
    let normals = [0, 1, 2].map(|k| surfaces[k].normal(found.feet[k].x, found.feet[k].y));
    for (a, b) in [(0, 1), (0, 2), (1, 2)] {
        assert!((normals[a].dot(normals[b]).abs() - 0.5).abs() < 1e-9, "{a} and {b}");
    }
    assert!((normals[0].dot(normals[1].cross(normals[2])).abs() - 1.0 / sqrt(2.0)).abs() < 1e-9);
}

#[test]
fn the_corner_of_a_vertex_blend_is_patched_by_its_three_fillets_grown_to_their_meeting_point() {
    // The fillets meet in one point across each other and touch the planes beside them at the three vertices of the
    // sphere: the point, three new edges from it to those vertices, and the sphere gone. At every corner of the cube,
    // that is, at every orientation of the three edges, and at the radii 1, 2 and 4.
    let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let side = CUBE_EDGE;
    let mut cases: Vec<(Vec3, f64)> = [0.0, side]
        .into_iter()
        .flat_map(|x| {
            [0.0, side]
                .into_iter()
                .flat_map(move |y| [0.0, side].map(|z| (at(x, y, z), 2.0)))
        })
        .collect();
    cases.extend([1.0, 4.0].map(|radius| (at(side, 0.0, side), radius)));
    assert_eq!(cases.len(), 10);
    for (corner, radius) in cases {
        let mut world = World::new();
        let (body, _) = cube_with_a_vertex_blend_at(&mut world, corner, radius);
        let sphere = faces_on(&world, body, |s| matches!(s, Surface::Sphere(_)));
        assert_eq!(sphere.len(), 1, "{corner:?}");
        let mut names = face_names(&world, body);
        names.retain(|n| n != world.face(sphere[0]).name());
        let patched = world
            .delete_and_patch_faces(&sphere)
            .unwrap_or_else(|error| panic!("the corner {corner:?} at the radius {radius}: {error:?}"));
        assert_eq!(patched.len(), 1);
        let solid = patched[0];
        // The faces stay, less the sphere: three fillets grown, no face made. 10 faces, 21 edges and 13 vertices before.
        assert_eq!(counts(&world, solid), (9, 21, 14), "{corner:?} at the radius {radius}");
        assert_eq!(face_names(&world, solid), names);
        // The point where the cylinders meet lies, from the corner, r (1 − 1/√2) along each edge into the cube.
        let inward = |c: f64| if c < side / 2.0 { 1.0 } else { -1.0 };
        let reach = radius * (1.0 - 1.0 / sqrt(2.0));
        let meeting = corner + at(inward(corner.x), inward(corner.y), inward(corner.z)) * reach;
        let there: Vec<_> = world
            .body(solid)
            .vertices()
            .filter(|vertex| vertex.point().coincides(meeting, 1e-6))
            .collect();
        assert_eq!(
            there.len(),
            1,
            "{corner:?} at the radius {radius}: one vertex at {meeting:?}"
        );
        assert_eq!(there[0].edges().count(), 3);
        assert_valid(
            &mut world,
            solid,
            BodyKind::Solid,
            Some(cube_with_its_rounds_grown_to_their_meeting(radius)),
        );
    }
}

#[test]
fn the_three_fillets_and_the_corner_of_a_vertex_blend_do_not_close() {
    // With the fillets, the faces around the gap meet at the corner of the cube, but also, with the ends of the fillets,
    // at the far corners, beyond the reach of the faces around the gap. The patch fails, and the world stays as it was.
    let mut world = World::new();
    let (_, blend) = cube_with_a_vertex_blend(&mut world);
    let before = world.clone();
    let result = world.delete_and_patch_faces(&blend);
    assert!(
        matches!(result, Err(PatchError::DoesNotClose(face)) if blend.contains(&face)),
        "{result:?}"
    );
    assert_unchanged(&world, &before);
}

/// A prism 10 high over the trapezoid (0, 0), (1, 0), (6, 10), (0, 10) with the edge between its bottom and its
/// slanted wall rounded with the radius 2: the body and the faces of the round. The front, y = 0, is 1 wide at the
/// bottom, less than the round is wide there, so the end of the round runs over the corner at the origin: the front
/// and the side x = 0 both cap it, and the edge between the bottom and the front is gone.
fn prism_with_a_round_over_a_corner(world: &mut World) -> (BodyId, Vec<FaceId>) {
    let body = prism_at(world, 1, &[(0.0, 0.0), (1.0, 0.0), (6.0, 10.0), (0.0, 10.0)], 0.0, 10.0);
    name_all(world);
    let edge = edge_between(world, body, Vec3::new(1.0, 0.0, 0.0), Vec3::new(6.0, 10.0, 0.0));
    let blend = fillet(world, body, &[(vec![edge], 2.0)]).expect("the round runs over the corner");
    (body, blend.faces)
}

#[test]
fn a_round_whose_end_ran_over_a_corner_gives_the_edge_it_swallowed_back() {
    // Five faces lie around the round: the bottom, the side, the front, the wall and the back. They close in three
    // points with two edges between them: the sharp edge of the round, from the back to the front, and the edge between
    // the bottom and the front, from there to the corner at the origin. The point at the front is that of the bottom,
    // the front and the wall, which do not follow each other around the round: it lies where the edge between the
    // front and the wall, which keeps its place, reaches the bottom. The bottom has its two edges at the round from one
    // other vertex, (0, 10, 0), where they meet without crossing.
    let mut world = World::new();
    let (body, round) = prism_with_a_round_over_a_corner(&mut world);
    assert_eq!(
        counts(&world, body).0,
        7,
        "one face of the round, capped by the front and the side"
    );
    let front = face_at(&world, body, 1, 0.0);
    let side = face_at(&world, body, 0, 0.0);
    for cap in [front, side] {
        assert!(
            world.face(round[0]).edges().any(|e| e.faces().any(|f| f.id() == cap)),
            "the front and the side both cap the round"
        );
    }
    let names = face_names(&world, body);
    let patched = world
        .delete_and_patch_faces(&round)
        .expect("the faces around the round close");
    let prism = patched[0];
    assert_eq!(counts(&world, prism), (6, 12, 8));
    for corner in [Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), Vec3::new(6.0, 10.0, 0.0)] {
        assert_eq!(
            world
                .body(prism)
                .vertices()
                .filter(|v| v.point().coincides(corner, 1e-9))
                .count(),
            1,
            "{corner:?}"
        );
    }
    let kept: Vec<Name> = names
        .into_iter()
        .filter(|n| face_names(&world, prism).contains(n))
        .collect();
    assert_eq!(kept.len(), 6, "every face but the round keeps its name");
    // The trapezoid of the parallel sides 1 and 6, 10 apart, 10 high.
    assert_valid(&mut world, prism, BodyKind::Solid, Some(350.0));
}

#[test]
fn a_through_hole_closes_over_both_ends() {
    // A plate of 10 × 10 × 2 less a cylinder of radius 2 through it: top and bottom cover the discs of their inner
    // loops, and nothing new is made.
    let mut world = World::new();
    let plate = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 2.0));
    let tool = column(&mut world, 2, 5.0, 5.0, 2.0, -1.0, 4.0);
    world.boolean(plate, &[tool], BoolOp::Subtract).expect("the hole");
    name_all(&mut world);
    let edges: Vec<Name> = world.body(plate).edges().filter_map(|e| e.name().cloned()).collect();
    let wall = faces_on(&world, plate, |s| matches!(s, Surface::Cylinder(_)));
    let patched = world.delete_and_patch_faces(&wall).expect("the hole closes");
    let body = patched[0];
    assert_eq!(counts(&world, body), (6, 12, 8));
    assert!(
        world
            .body(body)
            .edges()
            .all(|e| e.name().is_some_and(|n| edges.contains(n)))
    );
    assert_valid(&mut world, body, BodyKind::Solid, Some(200.0));
}

#[test]
fn a_blind_hole_closes_with_its_floor_and_without_it() {
    // A block of 10 × 10 × 4 with a hole of radius 2 and depth 3 from the top.
    let mut world = World::new();
    let solid = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 4.0));
    let tool = column(&mut world, 2, 5.0, 5.0, 2.0, 1.0, 4.0);
    world.boolean(solid, &[tool], BoolOp::Subtract).expect("the hole");
    let wall = faces_on(&world, solid, |s| matches!(s, Surface::Cylinder(_)));
    // The wall alone leaves a band between the rim at the top and the floor, whose planes do not meet: each closes its
    // ring. The top covers the disc of the hole; the floor, which lies inside its ring on its plane, keeps no region
    // and goes. The same block as with the floor deleted too.
    let patched = world
        .delete_and_patch_faces(&wall)
        .expect("the top closes over the hole");
    assert_eq!(counts(&world, patched[0]), (6, 12, 8));
    assert_valid(&mut world, patched[0], BodyKind::Solid, Some(400.0));

    let mut world = World::new();
    let solid = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 4.0));
    let tool = column(&mut world, 2, 5.0, 5.0, 2.0, 1.0, 4.0);
    world.boolean(solid, &[tool], BoolOp::Subtract).expect("the hole");
    let wall = faces_on(&world, solid, |s| matches!(s, Surface::Cylinder(_)));
    let floor = face_at(&world, solid, 2, 1.0);
    let patched = world
        .delete_and_patch_faces(&[wall[0], floor])
        .expect("the top closes over the hole");
    assert_eq!(counts(&world, patched[0]), (6, 12, 8));
    assert_valid(&mut world, patched[0], BodyKind::Solid, Some(400.0));
}

#[test]
fn a_band_between_two_rings_gives_the_sharp_ring_edge_back() {
    // The chamfer 1 × 1 on the rim of the through hole of radius 5 in the block 40 × 40 × 20: the top and the wall meet
    // again in the sharp ring at z = 20. Seven faces, the four sides, the top and the bottom with the wall between two
    // rings: 14 edges, 8 vertices, and 32000 − 25π · 20.
    let mut world = World::new();
    let (_, band) = chamfered_hole(&mut world, 1.0);
    let patched = world
        .delete_and_patch_faces(&[band])
        .expect("the top and the wall meet");
    assert_eq!(counts(&world, patched[0]), (7, 14, 8));
    assert_valid(&mut world, patched[0], BodyKind::Solid, Some(32000.0 - 500.0 * PI));

    // The concave round of radius 1 at the foot of a boss of radius 2 and height 3 on the block 10 × 10 × 4: the top of
    // the block and the wall of the boss meet again in the sharp ring at z = 4: 8 faces, 14 edges, 8 vertices.
    let mut world = World::new();
    let solid = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 4.0));
    let boss = column(&mut world, 2, 5.0, 5.0, 2.0, 4.0, 3.0);
    world.boolean(solid, &[boss], BoolOp::Unite).expect("the boss");
    let foot = ring_at(&world, solid, 4.0);
    let round = fillet(&mut world, solid, &[(vec![foot], 1.0)]).expect("the round at the foot");
    let patched = world
        .delete_and_patch_faces(&round.faces)
        .expect("the top and the wall of the boss meet");
    assert_eq!(counts(&world, patched[0]), (8, 14, 8));
    // The round met the top and the wall tangentially; the two meet in a sharp edge.
    assert!(world.body(patched[0]).edges().all(|e| !e.is_smooth()));
    assert_valid(&mut world, patched[0], BodyKind::Solid, Some(400.0 + 12.0 * PI));
}

#[test]
fn a_lens_between_two_faces_gives_their_edge_back_and_its_vertices_go() {
    // The column of radius 18 about the axis through (3, 0, 0) along −y, from y = 0 to −60, less the ball of radius 30
    // about (−30, 0, 0): the ball cuts a cap out of the column beside its start, a disk on the sphere between the side
    // and the start bounded by two edges that share their two vertices. Patched, the side and the start meet again
    // across it along the circle of the start: the whole column, three faces, two ring edges, no vertex, π · 18² · 60.
    let (radius, offset, length, ball) = (18.0, 3.0, 60.0, 30.0);
    let mut world = World::new();
    let frame = pm_geometry::Frame::new(Vec3::new(offset, 0.0, 0.0), -Vec3::Y, Vec3::X).expect("not parallel");
    let solid = crate::boolean_tests::column_on(&mut world, 1, frame, radius, length);
    let tool = crate::boolean_tests::ball(&mut world, 2, Vec3::new(-ball, 0.0, 0.0), ball);
    let cut = world
        .boolean(solid, &[tool], BoolOp::Subtract)
        .expect("the column less the ball")
        .bodies[0];
    let caps = faces_on(&world, cut, |s| matches!(s, Surface::Sphere(_)));
    let [cap] = caps[..] else {
        panic!("one cap on the sphere, got {caps:?}");
    };
    let lens: Vec<_> = world.face(cap).loops().map(|l| l.lanes().count()).collect();
    assert_eq!(lens, vec![2], "one loop of two edges");
    assert_eq!(counts(&world, cut), (4, 4, 2));
    let patched = world
        .delete_and_patch_faces(&[cap])
        .expect("the side and the start meet");
    assert_eq!(counts(&world, patched[0]), (3, 2, 0));
    assert!(world.body(patched[0]).edges().all(|e| e.is_ring() && !e.is_smooth()));
    assert_valid(
        &mut world,
        patched[0],
        BodyKind::Solid,
        Some(PI * radius * radius * length),
    );
}

/// The radius of the columns of the tests of an annulus, in mm.
const COLUMN_RADIUS: f64 = 10.0;

/// The height of the columns of the tests of an annulus, in mm.
const COLUMN_HEIGHT: f64 = 20.0;

/// The radius of the round on the rim of their ends, in mm: well inside the end and the side.
const RIM_ROUND: f64 = 1.5;

/// The column of [`COLUMN_RADIUS`] and [`COLUMN_HEIGHT`] about the z axis from z = 0, its side one face, or two halves
/// joined along the lines x = ±10, y = 0 (`halves`), each ring of the side then two arcs.
fn standing_column(world: &mut World, halves: bool) -> BodyId {
    if !halves {
        return column(world, 1, 0.0, 0.0, COLUMN_RADIUS, 0.0, COLUMN_HEIGHT);
    }
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let circle = Curve::Circle(Circle::new(frame, COLUMN_RADIUS));
    let half = |t0: f64, n: u32| ProfileSegment {
        curve: circle.clone(),
        t0,
        t1: t0 + PI,
        direction: Direction::Along,
        name: Name::numbered(None, pm_naming::Token::Circle, n),
    };
    let loops = [ProfileLoop {
        segments: vec![half(0.0, 1), half(PI, 2)],
        corners: vec![Vec3::new(COLUMN_RADIUS, 0.0, 0.0), Vec3::new(-COLUMN_RADIUS, 0.0, 0.0)],
    }];
    extruded_from(world, 1, frame, &loops, COLUMN_HEIGHT)
}

/// `body`, a column of [`standing_column`], less the prism of the triangle (4, 21), (14, 21), (14, 11) in the plane
/// y = 0 along y: the plane z = 25 − x cuts its end, which keeps the part x ≤ 5, and meets its side in an arc of an
/// ellipse from the end down to z = 15 at x = 10.
fn cut_by_a_plane(world: &mut World, body: BodyId) -> BodyId {
    let reach = 2.0 * COLUMN_RADIUS;
    let frame = Frame::new(Vec3::new(0.0, -reach, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
    let corners: Vec<Vec3> = [(4.0, 21.0), (14.0, 21.0), (14.0, 11.0)]
        .iter()
        .map(|&(x, z)| Vec3::new(x, -reach, z))
        .collect();
    let loops = [ProfileLoop {
        segments: (0..3)
            .map(|i| segment(corners[i], corners[(i + 1) % 3], i as u32 + 1))
            .collect(),
        corners: corners.clone(),
    }];
    let prism = extruded_from(world, 2, frame, &loops, 2.0 * reach);
    world
        .boolean(body, &[prism], BoolOp::Subtract)
        .expect("the column less the prism")
        .bodies[0]
}

/// The edges of the rim of the end of `body`, a column of [`standing_column`], maybe cut by a plane: those between a
/// face of its side and a face of its end, above half its height.
fn rim_of(world: &World, body: BodyId) -> Vec<EdgeId> {
    let on_side = |lane: pm_topology::LaneRef<'_>| matches!(lane.face().surface(), Surface::Cylinder(_));
    world
        .body(body)
        .edges()
        .filter(|e| e.lanes().filter(|lane| on_side(*lane)).count() == 1)
        .filter(|e| e.curve().eval((e.t0() + e.t1()) / 2.0).z > COLUMN_HEIGHT / 2.0)
        .map(|e| e.id())
        .collect()
}

/// Asserts that `patched` is the solid `built` of `reference`, built directly: the same faces, edges and vertices,
/// the volume within 1e-6 of it relatively, and the full check empty.
fn assert_same_solid(world: &mut World, patched: BodyId, reference: &World, built: BodyId) {
    assert_eq!(counts(world, patched), counts(reference, built));
    let volume = reference
        .body(built)
        .mass_properties(VOLUME_TARGET * COLUMN_RADIUS * COLUMN_RADIUS * COLUMN_HEIGHT)
        .expect("converges")
        .volume;
    assert_valid(world, patched, BodyKind::Solid, Some(volume));
}

/// Rounds the rim of `body` by [`RIM_ROUND`], deletes the round and patches it: the patched body.
fn rim_rounded_and_patched(world: &mut World, body: BodyId) -> Result<BodyId, PatchError> {
    let rim = rim_of(world, body);
    let round = fillet(world, body, &[(rim, RIM_ROUND)]).expect("the round of the rim");
    assert!(
        round.faces.len() > 1,
        "the round is a ring of bands, got {:?}",
        round.faces
    );
    Ok(world.delete_and_patch_faces(&round.faces)?[0])
}

#[test]
fn a_round_on_the_rim_of_a_column_whose_end_is_cut_gives_the_sharp_rim_back() {
    // The rim runs over the end and the plane that cuts it: two edges, joined where the edge between the end and the
    // plane arrives. The round is two bands around it; deleted, it leaves an annulus between the ring on the side, one
    // face without corners, and the ring on the end and the plane, a cycle of two faces with a corner at each end of
    // their edge. That edge runs on into the gap until it meets the side, at each end a point of three faces, and the
    // side meets the end and the plane along new edges between those points: the column cut by the plane.
    let mut reference = World::new();
    let column = standing_column(&mut reference, false);
    let built = cut_by_a_plane(&mut reference, column);
    assert_eq!(counts(&reference, built), (4, 4, 2));
    let mut world = World::new();
    let column = standing_column(&mut world, false);
    let cut = cut_by_a_plane(&mut world, column);
    let patched = rim_rounded_and_patched(&mut world, cut).expect("the side meets the end and the plane again");
    assert_same_solid(&mut world, patched, &reference, built);
}

#[test]
fn a_band_between_two_rings_with_vertices_gives_the_sharp_rim_back() {
    // The column whose side is two halves: each ring of the side is two arcs between the lines where the halves meet,
    // and the round of the rim is two bands, one beside each half. Deleted, it leaves an annulus between the ring on
    // the end, one face without corners, and the ring on the two halves, a cycle with a corner at each line. Each line
    // runs on up to the end, and the end meets each half along a new edge between those points: the column, its side
    // still two halves.
    let mut reference = World::new();
    let built = standing_column(&mut reference, true);
    assert_eq!(counts(&reference, built), (4, 6, 4));
    let mut world = World::new();
    let column = standing_column(&mut world, true);
    let patched = rim_rounded_and_patched(&mut world, column).expect("the end meets the halves again");
    assert_same_solid(&mut world, patched, &reference, built);
}

#[test]
fn a_ring_of_bands_between_rings_without_corners_is_the_band_between_two_rings() {
    // The column whose rim is split into two arcs at two vertices that carry no shape: its round is two bands with an
    // edge across at each vertex. Deleted, they leave an annulus around which the end and the side are each one face
    // without corners: the band between two rings, drawn together to one ring edge between them, as the round of one
    // band on the whole rim is (the case built before). Both give the column.
    let mut reference = World::new();
    let built = standing_column(&mut reference, false);
    assert_eq!(counts(&reference, built), (3, 2, 0));
    // The round of one band on the whole rim.
    let mut world = World::new();
    let column = standing_column(&mut world, false);
    let rim = ring_at(&world, column, COLUMN_HEIGHT);
    let round = fillet(&mut world, column, &[(vec![rim], RIM_ROUND)]).expect("the round of the rim");
    assert_eq!(round.faces.len(), 1);
    let patched = world
        .delete_and_patch_faces(&round.faces)
        .expect("the band between two rings")[0];
    assert_same_solid(&mut world, patched, &reference, built);
    // The rim split at x = ±10: two arcs between the end and the side, the round two bands.
    let mut world = World::new();
    let column = standing_column(&mut world, false);
    let rim = ring_at(&world, column, COLUMN_HEIGHT);
    for (x, t) in [(COLUMN_RADIUS, 0.0), (-COLUMN_RADIUS, PI)] {
        let vertex = world.add_vertex(Vec3::new(x, 0.0, COLUMN_HEIGHT), None, None);
        world.split_edge(rim, t, vertex);
    }
    assert_eq!(counts(&world, column), (3, 3, 2));
    let patched = rim_rounded_and_patched(&mut world, column).expect("the band between two rings");
    assert_same_solid(&mut world, patched, &reference, built);
}

#[test]
fn two_cycles_with_corners_close_by_the_triangulation_between_them() {
    // The column of two halves cut by the plane: the ring on the side runs over both halves, with a corner where each
    // line between them arrives, the one at x = 10 on the plane and the one at x = −10 on the end; the ring on the end
    // runs over the end and the plane, with a corner at each end of their edge. Of the interleavings of the four
    // corners one turns no face over: the column of two halves cut by the plane.
    let mut reference = World::new();
    let column = standing_column(&mut reference, true);
    let built = cut_by_a_plane(&mut reference, column);
    let mut world = World::new();
    let column = standing_column(&mut world, true);
    let cut = cut_by_a_plane(&mut world, column);
    let patched = rim_rounded_and_patched(&mut world, cut).expect("both cycles close");
    assert_same_solid(&mut world, patched, &reference, built);
}

#[test]
fn a_notch_at_an_edge_closes_along_the_edge() {
    // A block of 10 × 10 × 4 with a notch of 2 × 2 × 2 cut out of the middle of the edge between its top and its side
    // at y = 0: a floor, a back and two walls. Deleted, only the top and the side lie around the gap, a closed fan of
    // two faces: they meet along their edge, whose two pieces are one edge again. The block.
    let mut world = World::new();
    let solid = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 4.0));
    let tool = block(&mut world, 2, Vec3::new(4.0, -1.0, 2.0), Vec3::new(6.0, 2.0, 5.0));
    world.boolean(solid, &[tool], BoolOp::Subtract).expect("the notch");
    assert_eq!(counts(&world, solid), (10, 24, 16));
    let notch = [
        face_at(&world, solid, 2, 2.0),
        face_at(&world, solid, 1, 2.0),
        face_at(&world, solid, 0, 4.0),
        face_at(&world, solid, 0, 6.0),
    ];
    let patched = world
        .delete_and_patch_faces(&notch)
        .expect("the top and the side meet along their edge");
    assert_eq!(counts(&world, patched[0]), (6, 12, 8));
    assert_valid(&mut world, patched[0], BodyKind::Solid, Some(400.0));
}

/// A square pocket and its partition. Return the World with the partition, the original
/// World without it, their common Body ID, the three Faces and the centre of the base.
fn partitioned_pocket() -> (World, World, BodyId, [FaceId; 3], Vec3) {
    pocket_with_partition(false)
}

/// As for the full partition, optionally ending in the middle of the pocket.
fn pocket_with_partition(stop_halfway: bool) -> (World, World, BodyId, [FaceId; 3], Vec3) {
    // A square blank with a pocket inset a tenth of its width. The partition stands halfway up the pocket.
    const WIDTH: f64 = 10.0;
    const WALL: f64 = WIDTH / 10.0;
    const HEIGHT: f64 = WIDTH / 2.0;
    const TOP: f64 = (HEIGHT + WALL) / 2.0;
    const NEAR: f64 = WIDTH / 2.0 - WALL;
    const FAR: f64 = WIDTH - NEAR;
    // Separate primitive names keep the two tools distinct from the blank.
    const BLANK: u32 = 1;
    const POCKET: u32 = BLANK + 1;
    const PARTITION: u32 = POCKET + 1;
    let mut world = World::new();
    let solid = block(&mut world, BLANK, Vec3::ZERO, Vec3::new(WIDTH, WIDTH, HEIGHT));
    let tool = block(
        &mut world,
        POCKET,
        Vec3::new(WALL, WALL, WALL),
        Vec3::new(WIDTH - WALL, WIDTH - WALL, HEIGHT + WALL),
    );
    world.boolean(solid, &[tool], BoolOp::Subtract).expect("an open pocket");
    let empty = world.clone();
    let end = if stop_halfway { WIDTH / 2.0 } else { WIDTH - WALL / 2.0 };
    let partition = block(
        &mut world,
        PARTITION,
        Vec3::new(WALL / 2.0, NEAR, WALL / 2.0),
        Vec3::new(end, FAR, TOP),
    );
    let joined = world
        .boolean(solid, &[partition], BoolOp::Unite)
        .expect("the partition spans the pocket");
    world.merge_faces_along(&joined.edges);
    let faces = [
        face_at(&world, solid, 1, NEAR),
        face_at(&world, solid, 2, TOP),
        face_at(&world, solid, 1, FAR),
    ];
    (world, empty, solid, faces, Vec3::new(WIDTH / 2.0, WIDTH / 2.0, WALL))
}

#[test]
fn growing_a_partition_into_the_opposite_wall_stops_its_exposed_faces_at_the_wall() {
    use crate::FaceImage;
    let (mut world, _, solid, _, centre) = pocket_with_partition(true);
    let end = face_at(&world, solid, 0, centre.x);
    // Reach half a wall thickness into the opposite wall, as for the original full partition.
    let reach = centre.x - centre.z / 2.0;
    assert!(crate::sides::grow_end(&mut world, end, &FaceImage::offset(-reach)).is_none());
    let result = crate::sides::grow_end(&mut world, end, &FaceImage::offset(reach))
        .expect("the partition reaches the opposite wall");
    let (whole, _, reference, _, _) = partitioned_pocket();
    assert_same_solid(&mut world, result, &whole, reference);
}

#[test]
fn a_partition_turns_to_run_between_the_other_two_walls_of_the_pocket() {
    use crate::SkinCell;
    use pm_numerics::Transform;
    let (mut world, _, solid, faces, centre) = partitioned_pocket();
    let before = world.clone();
    let keep = |cell: SkinCell<'_>| match cell {
        SkinCell::Body => before.body(solid).name().clone(),
        SkinCell::Face(_, source) => source.clone(),
        SkinCell::Step(..) => panic!("a partition turns without steps"),
    };
    let turn = Transform::from_rotation_about(centre, Vec3::Z, PI / 2.0);
    let made = world
        .move_faces(solid, &faces, &turn, 0.0, keep)
        .expect("the partition reaches two new walls")
        .expect("it changes direction");
    let [one] = made[..] else {
        panic!("one solid with a partition")
    };
    assert_same_solid(&mut world, one, &before, solid);
    for id in [faces[0], faces[2]] {
        let old = before.face(id);
        let new = world
            .body(one)
            .faces()
            .find(|f| f.name() == old.name())
            .expect("the wall keeps its name");
        let Surface::Plane(plane) = old.surface() else {
            panic!("a flat side")
        };
        let turned = plane.frame().transformed(&turn);
        assert!(
            new.lanes()
                .flat_map(|l| l.edge().vertices())
                .all(|v| pm_geometry::Plane::new(turned).holds(v.point(), v.tolerance()))
        );
    }
}

#[test]
fn the_two_sides_and_top_of_a_partition_leave_one_pocket() {
    let (mut world, empty, solid, faces, _) = partitioned_pocket();
    let before = world.clone();
    let mut reversed = world.clone();
    let [a, b, c] = faces;
    let patched = world
        .delete_and_patch_faces(&faces)
        .expect("the walls continue across the gap");
    let other = reversed
        .delete_and_patch_faces(&[c, b, a])
        .expect("the order of selection is immaterial");
    assert_same_solid(&mut world, patched[0], &empty, solid);
    assert_same_solid(&mut reversed, other[0], &empty, solid);
    assert_eq!(face_names(&world, patched[0]), face_names(&reversed, other[0]));
    let mut incomplete = before.clone();
    assert!(incomplete.delete_and_patch_faces(&[a, c]).is_err());
    assert_unchanged(&incomplete, &before);
}

#[test]
fn a_groove_across_a_face_closes_and_the_two_parts_of_the_face_are_one() {
    // The same block with a groove 2 wide and 2 deep across its top from the side at y = 0 to the side at y = 10: a
    // floor and two walls, which part the top in two. Deleted, the two parts of the top lie around the gap with the two
    // sides between them: faces on one surface are one face across the gap, and each side meets it along its edge.
    let mut world = World::new();
    let solid = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 4.0));
    let tool = block(&mut world, 2, Vec3::new(4.0, -1.0, 2.0), Vec3::new(6.0, 11.0, 5.0));
    world.boolean(solid, &[tool], BoolOp::Subtract).expect("the groove");
    assert_eq!(counts(&world, solid), (10, 24, 16));
    let groove = [
        face_at(&world, solid, 2, 2.0),
        face_at(&world, solid, 0, 4.0),
        face_at(&world, solid, 0, 6.0),
    ];
    let patched = world
        .delete_and_patch_faces(&groove)
        .expect("the top closes across the groove");
    assert_eq!(counts(&world, patched[0]), (6, 12, 8));
    assert_valid(&mut world, patched[0], BodyKind::Solid, Some(400.0));
}

/// The block and the column of [`block_with_a_column_through_its_bottom`], apart.
pub(crate) fn block_and_column_through_its_bottom(world: &mut World) -> (BodyId, BodyId) {
    let solid = block(world, 1, Vec3::ZERO, Vec3::new(40.0, 80.0, 60.0));
    let frame = pm_geometry::Frame::new(Vec3::new(0.0, 40.0, 14.5), Vec3::X, Vec3::Y).expect("not parallel");
    (solid, crate::boolean_tests::column_on(world, 2, frame, 15.0, 70.0))
}

/// A block of 40 × 80 × 60 united with a column of radius 15 and length 70 along x from its side at x = 0, whose axis
/// lies 14.5 above the bottom: the column pokes 0.5 out of the bottom and 30 out of the side at x = 40, and its start
/// is one face with the side of the block at x = 0. The body, the side of the column and its end.
pub(crate) fn block_with_a_column_through_its_bottom(world: &mut World) -> (BodyId, FaceId, FaceId) {
    let (solid, tool) = block_and_column_through_its_bottom(world);
    let done = world
        .boolean(solid, &[tool], BoolOp::Unite)
        .expect("the block with the column");
    world.merge_faces_along(&done.edges);
    let body = done.bodies[0];
    let side = faces_on(world, body, |s| matches!(s, Surface::Cylinder(_)));
    let [side] = side[..] else {
        panic!("one side of the column, got {side:?}");
    };
    (body, side, face_at(world, body, 0, 70.0))
}

#[test]
fn a_column_through_the_bottom_of_a_block_deleted_leaves_the_block() {
    // The ring between the column and the block runs over the two parts of the bottom, the side at x = 40 and the side
    // at x = 0, which the block shares with the start of the column. Without the column the two parts of the bottom
    // are one face, and the sides meet it along their edges.
    let mut world = World::new();
    let (body, side, end) = block_with_a_column_through_its_bottom(&mut world);
    assert_eq!(counts(&world, body), (9, 19, 12));
    let patched = world
        .delete_and_patch_faces(&[side, end])
        .expect("the bottom closes across the column");
    assert_eq!(counts(&world, patched[0]), (6, 12, 8));
    assert_valid(&mut world, patched[0], BodyKind::Solid, Some(40.0 * 80.0 * 60.0));
}

#[test]
fn a_block_around_a_column_deleted_leaves_the_column() {
    // The same body without every face of the block but the one it shares with the start of the column: only the side
    // of the column and that face lie around the gap, and they meet along the circle of the start, of which the body
    // had an arc. The arc closes to the ring: the whole column.
    let mut world = World::new();
    let (body, side, end) = block_with_a_column_through_its_bottom(&mut world);
    let start = face_at(&world, body, 0, 0.0);
    let rest: Vec<FaceId> = world
        .body(body)
        .faces()
        .map(|face| face.id())
        .filter(|face| ![side, end, start].contains(face))
        .collect();
    let patched = world
        .delete_and_patch_faces(&rest)
        .expect("the side and the start meet along the circle");
    assert_eq!(counts(&world, patched[0]), (3, 2, 0));
    assert_valid(&mut world, patched[0], BodyKind::Solid, Some(PI * 15.0 * 15.0 * 70.0));
}

#[test]
fn a_bar_through_the_side_of_a_column_deleted_outside_it_leaves_the_column() {
    // A column of radius 10 and height 4 united with a bar from x = 5 to x = 15, 6 wide and as high: the top and the
    // bottom of the bar are one face with those of the column, and the bar pokes out of the side. Its end and its two
    // sides outside the column deleted, the top, the side of the column, the bottom and the side again lie around the
    // gap: the side lies around it twice and is one face with itself across it, and the arcs of the top and the bottom,
    // each the one edge of its face there, run on into themselves. The column: 3 faces, 2 ring edges, no vertex.
    let mut world = World::new();
    let solid = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 4.0);
    let bar = block(&mut world, 2, Vec3::new(5.0, -3.0, 0.0), Vec3::new(15.0, 3.0, 4.0));
    let done = world
        .boolean(solid, &[bar], BoolOp::Unite)
        .expect("the column with the bar");
    world.merge_faces_along(&done.edges);
    let body = done.bodies[0];
    assert_eq!(counts(&world, body), (6, 12, 8));
    let outside = [
        face_at(&world, body, 0, 15.0),
        face_at(&world, body, 1, 3.0),
        face_at(&world, body, 1, -3.0),
    ];
    let patched = world
        .delete_and_patch_faces(&outside)
        .expect("the side closes on itself across the bar");
    assert_eq!(counts(&world, patched[0]), (3, 2, 0));
    assert_valid(&mut world, patched[0], BodyKind::Solid, Some(PI * 10.0 * 10.0 * 4.0));
}

#[test]
fn a_column_standing_in_a_ball_deleted_leaves_the_whole_ball() {
    // The side, the start and the end of the column stand on the one loop of the sphere, which reaches beyond it: the
    // loop bounds a disc of the sphere away from it, and the sphere covers it. One face without edges, 4/3 · π · 30³.
    let mut world = World::new();
    let (body, _) = crate::blend_tests::ball_and_column(&mut world);
    let column = faces_on(&world, body, |s| !matches!(s, Surface::Sphere(_)));
    assert_eq!(column.len(), 3);
    let patched = world
        .delete_and_patch_faces(&column)
        .expect("the sphere covers the disc of its loop");
    assert_eq!(counts(&world, patched[0]), (1, 0, 0));
    assert_valid(&mut world, patched[0], BodyKind::Solid, Some(4.0 / 3.0 * PI * 27000.0));
}

#[test]
fn the_top_of_a_box_does_not_close() {
    // The four sides are parallel in pairs: no three of them meet in a point.
    let mut world = World::new();
    let body = cube(&mut world);
    let top = face_at(&world, body, 2, 10.0);
    let before = world.clone();
    assert_eq!(world.delete_and_patch_faces(&[top]), Err(PatchError::DoesNotClose(top)));
    assert_unchanged(&world, &before);
}

/// The frustum of the rectangle `w` × `h` at the origin whose sides lean inward by 1 in 3, 3 high.
fn frustum(world: &mut World, w: f64, h: f64) -> BodyId {
    let profile = sheet(world, &[rectangle(w, h)]);
    let solid = world
        .extrude_drafted(
            profile,
            Vec3::new(0.0, 0.0, 3.0),
            -1.0 / 3.0,
            name(pm_naming::Token::Body, 2),
            faces_only,
        )
        .expect("the frustum");
    world.remove_body(profile);
    solid
}

#[test]
fn the_sides_of_a_frustum_meet_beyond_the_reach_of_their_faces_and_do_not_close() {
    // The sides rise 3 per 1 inward: over a square of 10 they meet in the apex 15 high, over a rectangle of 10 × 6 in
    // a ridge 9 high. A point around a gap counts only within the box of each of its faces with the gap beside it,
    // and these lie far above both: the top is not closed, and the world stays as it was.
    for (w, h) in [(10.0, 10.0), (10.0, 6.0)] {
        let mut world = World::new();
        let body = frustum(&mut world, w, h);
        let top = face_at(&world, body, 2, 3.0);
        let before = world.clone();
        assert_eq!(
            world.delete_and_patch_faces(&[top]),
            Err(PatchError::DoesNotClose(top)),
            "{w} × {h}"
        );
        assert_unchanged(&world, &before);
    }
}

#[test]
fn a_fillet_inside_a_sheet_is_patched_and_the_sheet_keeps_its_boundary() {
    // The filleted cube without its bottom is an open box; its fillet lies inside it.
    let mut world = World::new();
    let body = cube(&mut world);
    let edge = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let blend = fillet(&mut world, body, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    let bottom = face_at(&world, body, 2, 0.0);
    world.delete_faces(&[bottom]);
    let patched = world
        .delete_and_patch_faces(&blend.faces)
        .expect("top and front meet again");
    let open = patched[0];
    assert_eq!(counts(&world, open), (5, 12, 8));
    let boundary = world.body(open).edges().filter(|e| e.data().lane_count() == 1).count();
    assert_eq!(boundary, 4);
    assert_valid(&mut world, open, BodyKind::Sheet, None);
}

#[test]
fn a_face_at_the_boundary_of_a_sheet_leaves_an_open_wound() {
    let mut world = World::new();
    let body = cube(&mut world);
    let top = face_at(&world, body, 2, 10.0);
    world.delete_faces(&[top]);
    let side = face_at(&world, body, 0, 10.0);
    let before = world.clone();
    assert_eq!(world.delete_and_patch_faces(&[side]), Err(PatchError::OpenWound(side)));
    assert_unchanged(&world, &before);
}

#[test]
fn deleting_every_face_closes_nothing() {
    let mut world = World::new();
    let body = cube(&mut world);
    let all: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let result = world.delete_and_patch_faces(&all);
    assert!(
        matches!(result, Err(PatchError::DoesNotClose(face)) if all.contains(&face)),
        "{result:?}"
    );
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(world.body(body).faces().count(), 6);
}

#[test]
fn faces_of_two_bodies_are_patched_body_by_body() {
    let mut world = World::new();
    let first = cube(&mut world);
    let second = block(&mut world, 2, Vec3::new(20.0, 0.0, 0.0), Vec3::new(30.0, 10.0, 10.0));
    let mut faces = Vec::new();
    for (body, x) in [(first, 0.0), (second, 20.0)] {
        let edge = edge_between(&world, body, Vec3::new(x, 0.0, 10.0), Vec3::new(x + 10.0, 0.0, 10.0));
        faces.extend(
            fillet(&mut world, body, &[(vec![edge], 2.0)])
                .expect("the blend succeeds")
                .faces,
        );
    }
    let patched = world.delete_and_patch_faces(&faces).expect("both close");
    assert_eq!(patched.len(), 2);
    for body in patched {
        assert_valid(&mut world, body, BodyKind::Solid, Some(1000.0));
    }
    // A failure in one body leaves the other as it was too.
    let mut world = World::new();
    let solid = cube(&mut world);
    let other = block(&mut world, 2, Vec3::new(20.0, 0.0, 0.0), Vec3::new(30.0, 10.0, 10.0));
    let edge = edge_between(&world, solid, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let blend = fillet(&mut world, solid, &[(vec![edge], 2.0)]).expect("the blend succeeds");
    let top = face_at(&world, other, 2, 10.0);
    let before = world.clone();
    let mut both = blend.faces.clone();
    both.push(top);
    assert_eq!(world.delete_and_patch_faces(&both), Err(PatchError::DoesNotClose(top)));
    assert_unchanged(&world, &before);
}
