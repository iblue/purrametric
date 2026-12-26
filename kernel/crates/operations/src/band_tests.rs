//! Tests of the band of faces along a chain of their edges: each row of the table of new vertices on a planar rim
//! (a mitre at a reflex and at a convex corner, an edge not chosen at a reflex and at a convex corner, a smooth chosen
//! continuation, a square end, a closed chain and a ring edge), each relation of the band to the rest of the faces
//! (apart, on whole edges, crossing, an edge between two faces of one surface crossed, an edge to a face on another
//! surface reached, a hole inside the band), the union of the bands of two chains (passing each other, crossing, a
//! ring offset through a mitre, coinciding), the exact offset of a circle, the boundary followed beyond an edge shorter
//! than the band is wide (over one and several edges, to a vertex, back to a chain), and the failures; then the
//! band moved as a lip or a groove moves it against the extrusion of the band and a boolean, at each vertex of the
//! table of the skin (a closed band, an end on the boundary of the rim, an end inside it at a vertex of four faces), a
//! round between the rim and the wall built again on the moved band, a band across a cylinder, and a step that runs
//! into another part of the solid.

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{Circle, Curve, Frame, Line, Line2, PCurve, Surface, SurfaceEval};
use std::f64::consts::PI;

use pm_numerics::{Vec2, Vec3, cos, sin, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, CheckScope, Direction, EdgeId, FaceId, World};

use crate::boolean_tests::{block, column, extruded};
use crate::prelude::*;
use crate::tests::{circle, entity, rectangle, segment, sheet};
use pm_naming::{Name, Token};

use crate::{
    Band, BandEdge, BandError, BoolOp, EdgeSplit, FaceImage, ImprintEdge, LocalOperationError, ProfileLoop,
    ProfileSegment, SkinCell, SkinError, SkinFace, SolidOffsetError,
};

/// The tray of 60 × 40 × 20 hollowed with walls and a floor of 2, open at the top: its rim is the ring of 60 × 40
/// outside and 56 × 36 inside at z = 20.
fn tray(world: &mut World) -> BodyId {
    let body = block(world, 1, Vec3::ZERO, Vec3::new(60.0, 40.0, 20.0));
    let inside = block(world, 2, Vec3::new(2.0, 2.0, 2.0), Vec3::new(58.0, 38.0, 21.0));
    world.boolean(body, &[inside], BoolOp::Subtract).expect("the tray");
    body
}

/// The face of `body` whose normal at its inner point is `normal`, at the height `z` where given.
fn face_facing(world: &World, body: BodyId, normal: Vec3, z: f64) -> FaceId {
    world
        .body(body)
        .faces()
        .find(|f| {
            let uv = f.inner_point();
            f.normal(uv).coincides(normal, 1e-9) && (f.surface().eval(uv.x, uv.y).z - z).abs() < 1e-9
        })
        .expect("a face of that normal and height")
        .id()
}

/// The edge of `body` between the points `a` and `b`, by its vertices.
fn edge_between(world: &World, body: BodyId, a: Vec3, b: Vec3) -> EdgeId {
    let at = |v: Option<pm_topology::VertexRef<'_>>, q: Vec3| v.is_some_and(|v| v.point().coincides(q, 1e-9));
    world
        .body(body)
        .edges()
        .find(|e| (at(e.start(), a) && at(e.end(), b)) || (at(e.start(), b) && at(e.end(), a)))
        .map(|e| e.id())
        .expect("an edge between the two points")
}

/// The area of the faces of a band.
fn band_area(world: &World, band: &Band) -> f64 {
    band.faces
        .iter()
        .map(|&f| world.face(f).area().expect("converges"))
        .sum()
}

/// The rim of the tray at z = 20 and its four inner edges, the long ones first.
fn rim_and_inner(world: &World, body: BodyId) -> (FaceId, [EdgeId; 4]) {
    let rim = face_facing(world, body, Vec3::Z, 20.0);
    let p = |x: f64, y: f64| Vec3::new(x, y, 20.0);
    let edges = [
        edge_between(world, body, p(2.0, 2.0), p(58.0, 2.0)),
        edge_between(world, body, p(2.0, 38.0), p(58.0, 38.0)),
        edge_between(world, body, p(2.0, 2.0), p(2.0, 38.0)),
        edge_between(world, body, p(58.0, 2.0), p(58.0, 38.0)),
    ];
    (rim, edges)
}

/// Whether a vertex of `body` lies at `point`.
fn has_vertex(world: &World, body: BodyId, point: Vec3) -> bool {
    world.body(body).vertices().any(|v| v.point().coincides(point, 1e-9))
}

#[test]
fn a_closed_chain_around_the_inner_loop_mitres_its_reflex_corners() {
    // The four inner edges of the rim, width 1: the band is the ring between 56 × 36 and 58 × 38, its corners at the
    // points 1 from both edges of each corner of the hole, (1, 1, 20) and so on.
    let mut world = World::new();
    let body = tray(&mut world);
    let (rim, inner) = rim_and_inner(&world, body);
    let band = world.split_band(&[rim], &inner, false, 1.0).expect("the band");
    assert_eq!(band.faces.len(), 1);
    assert!((band_area(&world, &band) - (58.0 * 38.0 - 56.0 * 36.0)).abs() < 1e-9);
    for (x, y) in [(1.0, 1.0), (59.0, 1.0), (59.0, 39.0), (1.0, 39.0)] {
        assert!(
            has_vertex(&world, body, Vec3::new(x, y, 20.0)),
            "the mitre at ({x}, {y})"
        );
    }
    let mut chain = inner.to_vec();
    chain.sort_unstable();
    assert_eq!(band.chain, chain);
    assert_eq!(band.sources.len(), 4, "the four offsets");
    assert!(
        band.sources
            .iter()
            .all(|(_, source)| matches!(source, BandEdge::Offset(_)))
    );
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn an_edge_not_chosen_at_a_reflex_corner_ends_the_band_on_its_continuation() {
    // The inner long edge y = 2 alone: its neighbours x = 2 and x = 58 meet it at reflex corners of the rim, and the
    // band ends on their lines continued into the rim: from (2, 2) to (2, 1) and from (58, 2) to (58, 1). A strip of
    // 56 × 1; each end edge comes from its neighbour.
    let mut world = World::new();
    let body = tray(&mut world);
    let (rim, inner) = rim_and_inner(&world, body);
    let band = world.split_band(&[rim], &inner[..1], false, 1.0).expect("the band");
    assert!((band_area(&world, &band) - 56.0).abs() < 1e-9);
    let ends: Vec<EdgeId> = band
        .sources
        .iter()
        .filter_map(|&(_, source)| match source {
            BandEdge::End(neighbour) => Some(neighbour),
            BandEdge::Offset(_) => None,
        })
        .collect();
    assert_eq!(ends.len(), 2);
    assert!(ends.contains(&inner[2]) && ends.contains(&inner[3]));
    for (x, y) in [(2.0, 1.0), (58.0, 1.0)] {
        assert!(has_vertex(&world, body, Vec3::new(x, y, 20.0)));
    }
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn an_edge_not_chosen_at_a_convex_corner_ends_the_band_on_itself() {
    // The outer edge y = 0 of the rim: its neighbours x = 0 and x = 60 meet it at convex corners, and the band ends on
    // them at (0, 1) and (60, 1), which split them. A strip of 60 × 1 without an end edge of its own.
    let mut world = World::new();
    let body = tray(&mut world);
    let (rim, _) = rim_and_inner(&world, body);
    let outer = edge_between(&world, body, Vec3::new(0.0, 0.0, 20.0), Vec3::new(60.0, 0.0, 20.0));
    let edges_before = world.body(body).edges().count();
    let band = world.split_band(&[rim], &[outer], false, 1.0).expect("the band");
    assert!((band_area(&world, &band) - 60.0).abs() < 1e-9);
    assert_eq!(band.sources.len(), 1, "the offset only");
    // The two neighbours split, and the offset.
    assert_eq!(world.body(body).edges().count(), edges_before + 3);
    for (x, y) in [(0.0, 1.0), (60.0, 1.0)] {
        assert!(has_vertex(&world, body, Vec3::new(x, y, 20.0)));
    }
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn a_band_as_wide_as_the_rim_is_the_rim_bounded_by_its_outer_edges() {
    // Width 2 around the inner loop: the offsets lie on the four outer edges, which bound the band; nothing is
    // imprinted, and the band is the whole rim.
    let mut world = World::new();
    let body = tray(&mut world);
    let (rim, inner) = rim_and_inner(&world, body);
    let faces_before = world.body(body).faces().count();
    let band = world.split_band(&[rim], &inner, false, 2.0).expect("the band");
    assert_eq!(band.faces, vec![rim]);
    assert_eq!(world.body(body).faces().count(), faces_before);
    assert_eq!(
        band.sources.len(),
        4,
        "the outer edges, each the offset of its inner edge"
    );
    for &(edge, _) in &band.sources {
        assert!(world.edge(edge).lanes().count() == 2 && !inner.contains(&edge));
    }
}

#[test]
fn a_band_wider_than_the_rim_is_too_wide_and_changes_nothing() {
    let mut world = World::new();
    let body = tray(&mut world);
    let (rim, inner) = rim_and_inner(&world, body);
    let before = world.clone();
    let failure = world.split_band(&[rim], &inner, false, 2.5).expect_err("too wide");
    assert!(
        matches!(failure, BandError::TooWide(edge, _) if inner.contains(&edge)),
        "{failure:?}"
    );
    assert_eq!(world.body(body).faces().count(), before.body(body).faces().count());
    assert_eq!(world.body(body).edges().count(), before.body(body).edges().count());
}

/// The square of 10 at the origin as a sheet with its bottom edge split at x = 5 into two edges on one line; with the
/// two pieces of the bottom, left first.
fn split_square(world: &mut World) -> (BodyId, FaceId, [EdgeId; 2]) {
    let body = sheet(world, &[rectangle(10.0, 10.0)]);
    let face = world.body(body).faces().next().expect("one face").id();
    let bottom = edge_between(world, body, Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0));
    let middle = world.add_vertex(Vec3::new(5.0, 0.0, 0.0), None, None);
    world.split_edges(&[EdgeSplit {
        edge: bottom,
        t: 5.0,
        vertex: middle,
    }]);
    let pieces = [
        edge_between(world, body, Vec3::ZERO, Vec3::new(5.0, 0.0, 0.0)),
        edge_between(world, body, Vec3::new(5.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0)),
    ];
    (body, face, pieces)
}

#[test]
fn a_smooth_continuation_not_chosen_gives_a_square_end_and_a_chosen_one_joins_the_offsets() {
    // The left piece of the split bottom alone, width 2: the right piece continues it smoothly and is not chosen,
    // so the band ends square on the perpendicular from (5, 0) to (5, 2): 5 × 2. With propagation the right piece
    // joins, and the offsets of both meet at (5, 2): 10 × 2.
    let mut world = World::new();
    let (body, face, [left, right]) = split_square(&mut world);
    let mut alone = world.clone();
    let band = alone.split_band(&[face], &[left], false, 2.0).expect("the band");
    assert!((band_area(&alone, &band) - 10.0).abs() < 1e-9);
    assert!(
        band.sources.iter().any(|&(_, s)| s == BandEdge::End(right)),
        "a square end at the right piece"
    );
    assert!(has_vertex(&alone, body, Vec3::new(5.0, 2.0, 0.0)));

    let band = world.split_band(&[face], &[left], true, 2.0).expect("the band");
    assert_eq!(band.chain.len(), 2, "propagated over the smooth vertex");
    assert!((band_area(&world, &band) - 20.0).abs() < 1e-9);
    assert!(has_vertex(&world, body, Vec3::new(5.0, 2.0, 0.0)));
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

/// A polygon of the plane z = 0 through `corners`, in their order.
fn polygon(corners: &[(f64, f64)]) -> ProfileLoop {
    let corners: Vec<Vec3> = corners.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
    let n = corners.len();
    let segments = (0..n)
        .map(|i| segment(corners[i], corners[(i + 1) % n], 20 + i as u32))
        .collect();
    ProfileLoop { segments, corners }
}

#[test]
fn a_hole_inside_the_band_stays_in_it_and_one_the_offset_crosses_is_too_wide() {
    // The square of 10 with a hole of 2 × 1 at (4, 1); the band of width 4 along the bottom holds it: 10 × 4 − 2.
    // A hole of 2 × 4 at (4, 1) reaches beyond the offset y = 4, which crosses it.
    let hole = |top: f64| polygon(&[(4.0, 1.0), (4.0, top), (6.0, top), (6.0, 1.0)]);
    let mut world = World::new();
    let body = sheet(&mut world, &[rectangle(10.0, 10.0), hole(2.0)]);
    let face = world.body(body).faces().next().expect("one face").id();
    let bottom = edge_between(&world, body, Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0));
    let band = world.split_band(&[face], &[bottom], false, 4.0).expect("the band");
    assert!((band_area(&world, &band) - 38.0).abs() < 1e-9);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);

    let mut world = World::new();
    let body = sheet(&mut world, &[rectangle(10.0, 10.0), hole(5.0)]);
    let face = world.body(body).faces().next().expect("one face").id();
    let bottom = edge_between(&world, body, Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0));
    let failure = world
        .split_band(&[face], &[bottom], false, 4.0)
        .expect_err("crosses the hole");
    assert!(
        matches!(failure, BandError::TooWide(edge, Some(_)) if edge == bottom),
        "{failure:?}"
    );
}

/// The single face of the sheet `body`.
fn only_face(world: &World, body: BodyId) -> FaceId {
    world.body(body).faces().next().expect("one face").id()
}

/// The numbers of faces, edges and vertices of `body`.
fn counts(world: &World, body: BodyId) -> (usize, usize, usize) {
    let body = world.body(body);
    (body.faces().count(), body.edges().count(), body.vertices().count())
}

#[test]
fn the_bands_of_two_chains_that_pass_each_other_are_one_band_of_the_whole_strip() {
    // The strip of 10 × 3: the bands of width 2 along its two long edges overlap between y = 1 and y = 2, and each
    // offset lies inside the other band. Their union is the whole strip: one face, its four edges, and no new edge
    // bounds it.
    let mut world = World::new();
    let body = sheet(&mut world, &[rectangle(10.0, 3.0)]);
    let face = only_face(&world, body);
    let bottom = edge_between(&world, body, Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0));
    let top = edge_between(&world, body, Vec3::new(0.0, 3.0, 0.0), Vec3::new(10.0, 3.0, 0.0));
    let band = world
        .split_band(&[face], &[bottom, top], false, 2.0)
        .expect("the union");
    assert!((band_area(&world, &band) - 30.0).abs() < 1e-9);
    assert_eq!(band.faces.len(), 1);
    assert_eq!(band.sources, vec![]);
    assert_eq!(band.chain, {
        let mut chain = vec![bottom, top];
        chain.sort_unstable();
        chain
    });
    assert_eq!(counts(&world, body), (1, 4, 4));
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn the_offsets_of_two_chains_that_cross_are_cut_and_bound_the_union_where_they_lie_outside_the_other_band() {
    // The quadrilateral (0, 0), (10, 0), (10, 3), (0, 5), the bands of width 2 along its bottom and its top. The
    // offset of the bottom, y = 2, and that of the top, y = 5 − x / 5 − 2·√1.04, cross at x = 5·c with
    // c = 3 − 2·√1.04. Left of the crossing the triangle between them, of area 2.5·c², is in neither band; the
    // rest of the face, 40 − 2.5·c², is the union, one face bounded by the two pieces of the offsets left of the
    // crossing.
    let mut world = World::new();
    let body = sheet(
        &mut world,
        &[polygon(&[(0.0, 0.0), (10.0, 0.0), (10.0, 3.0), (0.0, 5.0)])],
    );
    let face = only_face(&world, body);
    let bottom = edge_between(&world, body, Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0));
    let top = edge_between(&world, body, Vec3::new(10.0, 3.0, 0.0), Vec3::new(0.0, 5.0, 0.0));
    let band = world
        .split_band(&[face], &[bottom, top], false, 2.0)
        .expect("the union");
    let c = 3.0 - 2.0 * sqrt(1.04);
    assert!((band_area(&world, &band) - (40.0 - 2.5 * c * c)).abs() < 1e-9);
    assert_eq!(band.faces.len(), 1);
    let sources: Vec<BandEdge> = band.sources.iter().map(|&(_, source)| source).collect();
    assert!(
        sources.len() == 2 && sources.contains(&BandEdge::Offset(bottom)) && sources.contains(&BandEdge::Offset(top)),
        "{sources:?}"
    );
    assert!(has_vertex(&world, body, Vec3::new(5.0 * c, 2.0, 0.0)), "the crossing");
    assert!(
        !has_vertex(&world, body, Vec3::new(10.0, 2.0, 0.0)),
        "the right side merged again"
    );
    // The four sides, the left one in three pieces, and the two pieces of the offsets.
    assert_eq!(counts(&world, body), (2, 8, 7));
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn a_ring_offset_of_another_chain_through_a_mitre_is_cut_there_and_the_bands_are_united() {
    // The square of 10 with a hole of radius r = 3·√2 − 2 around (5, 5). The band of width 2 along the bottom and
    // the right side is the L of 100 − 8 · 8 = 36 with its mitre at (8, 2); the band along the hole is the annulus
    // up to the radius 3·√2, which passes through the mitre and crosses the offsets at (2, 2) and (8, 8). The
    // annulus holds the segments of the disc below y = 2 and right of x = 8, 2 · (18 · π / 4 − 9), in the L. The
    // union: 36 + π · (18 − r²) − (9 · π − 18) = 54 + π · (12·√2 − 13), one face around the hole, and the face
    // outside it.
    let r = 3.0 * sqrt(2.0) - 2.0;
    let mut world = World::new();
    let hole = circle(Vec3::new(5.0, 5.0, 0.0), r, Direction::Against);
    let body = sheet(&mut world, &[rectangle(10.0, 10.0), hole]);
    let face = only_face(&world, body);
    let bottom = edge_between(&world, body, Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0));
    let right = edge_between(&world, body, Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 0.0));
    let ring = world
        .face(face)
        .edges()
        .find(|e| e.start().is_none())
        .expect("the hole")
        .id();
    let band = world
        .split_band(&[face], &[bottom, right, ring], false, 2.0)
        .expect("the union");
    let expected = 54.0 + PI * (12.0 * sqrt(2.0) - 13.0);
    assert!(
        (band_area(&world, &band) - expected).abs() < 1e-6,
        "{} against {expected}",
        band_area(&world, &band)
    );
    assert_eq!(band.faces.len(), 1);
    assert_eq!(world.body(body).faces().count(), 2);
    assert!(
        !has_vertex(&world, body, Vec3::new(8.0, 2.0, 0.0)),
        "the mitre lies inside the union"
    );
    for crossing in [Vec3::new(2.0, 2.0, 0.0), Vec3::new(8.0, 8.0, 0.0)] {
        assert!(has_vertex(&world, body, crossing), "{crossing:?}");
    }
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn the_offsets_of_two_chains_that_coincide_are_too_wide() {
    // The strip of 10 × 4: the offsets of the bands of width 2 along its two long edges coincide at y = 2.
    let mut world = World::new();
    let body = sheet(&mut world, &[rectangle(10.0, 4.0)]);
    let face = only_face(&world, body);
    let bottom = edge_between(&world, body, Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0));
    let top = edge_between(&world, body, Vec3::new(0.0, 4.0, 0.0), Vec3::new(10.0, 4.0, 0.0));
    let failure = world
        .split_band(&[face], &[bottom, top], false, 2.0)
        .expect_err("they coincide");
    assert!(matches!(failure, BandError::TooWide(_, Some(_))), "{failure:?}");
    assert_eq!(counts(&world, body), (1, 4, 4), "unchanged");
}

#[test]
fn an_edge_between_two_faces_of_one_surface_is_crossed_and_split() {
    // The square of 10 split along x = 5 into two faces on one plane; the band of width 2 along the whole bottom
    // crosses the edge between them at (5, 2), which splits it, and both pieces of the band are faces of it.
    let mut world = World::new();
    let (body, face, _) = split_square(&mut world);
    let top = edge_between(&world, body, Vec3::new(0.0, 10.0, 0.0), Vec3::new(10.0, 10.0, 0.0));
    let up = world.add_vertex(Vec3::new(5.0, 10.0, 0.0), None, None);
    world.split_edges(&[EdgeSplit {
        edge: top,
        t: 5.0,
        vertex: up,
    }]);
    let down = world
        .body(body)
        .vertices()
        .find(|v| v.point().coincides(Vec3::new(5.0, 0.0, 0.0), 1e-9))
        .expect("the vertex at (5, 0)")
        .id();
    let line = Curve::Line(Line::new(Vec3::new(5.0, 0.0, 0.0), Vec3::Y));
    let across = world.add_edge(line, 0.0, 10.0, Some(down), Some(up), None, None);
    // The plane of the sheet has the axes of the world: (u, v) = (x, y).
    let pcurve = PCurve::Line2(Line2::new(Vec2::new(5.0, 0.0), Vec2::new(0.0, 1.0)));
    let halves = world.imprint_face(face, &[ImprintEdge { edge: across, pcurve }]);
    assert_eq!(halves.len(), 2);
    let bottoms: Vec<EdgeId> = [(0.0, 5.0), (5.0, 10.0)]
        .map(|(a, b)| edge_between(&world, body, Vec3::new(a, 0.0, 0.0), Vec3::new(b, 0.0, 0.0)))
        .to_vec();
    let band = world.split_band(&halves, &bottoms, false, 2.0).expect("the band");
    assert_eq!(band.faces.len(), 2);
    assert!((band_area(&world, &band) - 20.0).abs() < 1e-9);
    assert!(has_vertex(&world, body, Vec3::new(5.0, 2.0, 0.0)));
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn a_band_that_reaches_a_face_on_another_surface_leaves_its_surface() {
    // The top and the front of a block of 10, both given: the band of width 10 along the back edge of the top reaches
    // the edge between the top and the front.
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    let top = face_facing(&world, body, Vec3::Z, 10.0);
    let front = world
        .body(body)
        .faces()
        .find(|f| f.normal(f.inner_point()).coincides(-Vec3::Y, 1e-9))
        .expect("the front")
        .id();
    let back = edge_between(&world, body, Vec3::new(0.0, 10.0, 10.0), Vec3::new(10.0, 10.0, 10.0));
    let between = edge_between(&world, body, Vec3::new(0.0, 0.0, 10.0), Vec3::new(10.0, 0.0, 10.0));
    let failure = world
        .split_band(&[top, front], &[back], false, 10.0)
        .expect_err("leaves the plane");
    assert_eq!(failure, BandError::LeavesSurface(between));
}

#[test]
fn a_ring_edge_gets_a_concentric_ring_as_its_band() {
    // The top of a cylinder of radius 10 along its rim, width 2: the annulus between the radii 8 and 10, bounded by
    // the circle of radius 8, which has no vertex.
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 20.0);
    let top = face_facing(&world, body, Vec3::Z, 20.0);
    let rim = world.face(top).edges().next().expect("the rim").id();
    let band = world.split_band(&[top], &[rim], false, 2.0).expect("the band");
    assert!((band_area(&world, &band) - PI * (100.0 - 64.0)).abs() < 1e-6);
    let [(inner, BandEdge::Offset(of))] = band.sources[..] else {
        panic!("one offset, got {:?}", band.sources);
    };
    assert_eq!(of, rim);
    let Curve::Circle(circle) = world.edge(inner).curve() else {
        panic!("a circle");
    };
    assert!((circle.radius() - 8.0).abs() < 1e-12, "the exact offset");
    assert!(world.edge(inner).start().is_none(), "a ring");
}

#[test]
fn an_edge_on_none_of_the_faces_or_on_two_is_refused() {
    let mut world = World::new();
    let body = tray(&mut world);
    let (rim, _) = rim_and_inner(&world, body);
    let floor_edge = edge_between(&world, body, Vec3::new(2.0, 2.0, 2.0), Vec3::new(58.0, 2.0, 2.0));
    assert_eq!(
        world.split_band(&[rim], &[floor_edge], false, 1.0),
        Err(BandError::EdgeNotOnFaces(floor_edge))
    );
    let wall = face_facing(&world, body, Vec3::Y, 11.0);
    let between = edge_between(&world, body, Vec3::new(2.0, 2.0, 20.0), Vec3::new(58.0, 2.0, 20.0));
    assert_eq!(
        world.split_band(&[rim, wall], &[between], false, 1.0),
        Err(BandError::EdgeNotOnFaces(between))
    );
}

/// The band moved along its normal by `distance` on steps with every other face at rest, as the lip moves it
/// ([`OperationsWorld::local_operation`], [`FaceImage::on_steps`]): the result, or the error.
fn moved_band(world: &mut World, body: BodyId, band: &Band, distance: f64) -> Result<Vec<BodyId>, LocalOperationError> {
    let name = |cell: SkinCell<'_>| match cell {
        SkinCell::Body => Name::numbered(None, Token::Body, 1),
        SkinCell::Face(_, source) => source.clone(),
        SkinCell::Step(..) => Name::numbered(None, Token::Side, 1),
    };
    world.local_operation(body, &band.faces, |_| FaceImage::offset(distance).on_steps(), name)
}

/// The volume of a solid.
fn volume(world: &World, body: BodyId) -> f64 {
    world.body(body).mass_properties(1e-9).expect("converges").volume
}

/// Asserts that the band of width 1 along the chain `pick` takes on the rim of the tray, moved by `distance`, is the
/// tray with the solid `tool` builds united (a lip, `distance` above 0) or subtracted (a groove), its faces side by
/// side on one surface merged: the volume changed by `change` in both, the same numbers of faces, edges and vertices,
/// no two faces of the moved band side by side on one surface, and a vertex of both at each of `corners`.
fn assert_moves_as_boolean(
    pick: impl Fn(&World, BodyId) -> (FaceId, Vec<EdgeId>),
    distance: f64,
    tool: impl Fn(&mut World) -> BodyId,
    change: f64,
    corners: &[Vec3],
) {
    let mut world = World::new();
    let body = tray(&mut world);
    let before = volume(&world, body);
    let (rim, chain) = pick(&world, body);
    let band = world.split_band(&[rim], &chain, false, 1.0).expect("the band");
    let moved = moved_band(&mut world, body, &band, distance).expect("the band moves");
    assert_eq!(moved.len(), 1);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let lip = moved[0];
    assert!(
        (volume(&world, lip) - (before + change)).abs() < 1e-6,
        "{distance}: {}",
        volume(&world, lip)
    );

    let mut built = World::new();
    let plain = tray(&mut built);
    let tool = tool(&mut built);
    let op = if distance > 0.0 {
        BoolOp::Unite
    } else {
        BoolOp::Subtract
    };
    let done = built.boolean(plain, &[tool], op).expect("the boolean");
    built.merge_faces_along(&done.edges);
    let boolean = done.bodies[0];
    assert!(
        (volume(&built, boolean) - (before + change)).abs() < 1e-6,
        "{distance}: the boolean"
    );
    let counts = |world: &World, body: BodyId| {
        let body = world.body(body);
        (body.faces().count(), body.edges().count(), body.vertices().count())
    };
    assert_eq!(
        counts(&world, lip),
        counts(&built, boolean),
        "{distance}: the faces, edges and vertices"
    );
    assert!(
        !crate::boolean_tests::has_faces_side_by_side(&world, lip),
        "{distance}: faces side by side on one surface"
    );
    for &corner in corners {
        assert!(has_vertex(&world, lip, corner), "{distance}: the vertex at {corner:?}");
        assert!(
            has_vertex(&built, boolean, corner),
            "{distance}: {corner:?} of the boolean"
        );
    }
}

/// The corners of the rectangle (x0, y0) to (x1, y1) at each height of `zs`.
fn corners(x0: f64, y0: f64, x1: f64, y1: f64, zs: &[f64]) -> Vec<Vec3> {
    zs.iter()
        .flat_map(|&z| [(x0, y0), (x1, y0), (x1, y1), (x0, y1)].map(|(x, y)| Vec3::new(x, y, z)))
        .collect()
}

#[test]
fn a_closed_band_moves_to_the_solid_of_an_extrusion_of_the_band_and_a_boolean() {
    // The four inner edges, width 1: the band is the ring between 56 × 36 and 58 × 38. Moved up by 1.5, the inner walls
    // grow up to the top (a corner of the chain: the band and two walls) and the step at the offset mitres at its
    // corners (two step edges): the tray with the ring 1.5 high added, + (58 · 38 − 56 · 36) · 1.5 = + 282. Moved down,
    // the inner walls are cut down to the floor of the groove: the tray with the box (1, 1, 18.5) to (59, 39, 21)
    // taken away, whose part inside the walls is empty, − 282.
    let pick = |world: &World, body: BodyId| {
        let (rim, inner) = rim_and_inner(world, body);
        (rim, inner.to_vec())
    };
    let ring = |world: &mut World| {
        let outer = block(world, 3, Vec3::new(1.0, 1.0, 20.0), Vec3::new(59.0, 39.0, 21.5));
        let hole = block(world, 4, Vec3::new(2.0, 2.0, 19.0), Vec3::new(58.0, 38.0, 22.0));
        world.boolean(outer, &[hole], BoolOp::Subtract).expect("the ring");
        outer
    };
    let lip = [
        corners(1.0, 1.0, 59.0, 39.0, &[20.0, 21.5]),
        corners(2.0, 2.0, 58.0, 38.0, &[21.5]),
    ]
    .concat();
    assert_moves_as_boolean(pick, 1.5, ring, 282.0, &lip);
    let groove_box = |world: &mut World| block(world, 3, Vec3::new(1.0, 1.0, 18.5), Vec3::new(59.0, 39.0, 21.0));
    let groove = [
        corners(1.0, 1.0, 59.0, 39.0, &[18.5, 20.0]),
        corners(2.0, 2.0, 58.0, 38.0, &[18.5]),
    ]
    .concat();
    assert_moves_as_boolean(pick, -1.5, groove_box, -282.0, &groove);
}

#[test]
fn a_band_ending_on_the_boundary_of_the_rim_moves_with_the_walls_beside_its_ends() {
    // The outer long edge y = 0, width 1: the band (0, 0) to (60, 1) ends on the outer edges x = 0 and x = 60, at convex
    // corners of the rim. Moved up by 1.5, the walls y = 0, x = 0 and x = 60 grow up to it, and the step at y = 1 ends
    // on the walls beside the ends (the vertex of a step, a wall and a floor): + 60 · 1 · 1.5 = + 90. Moved down, those
    // walls are cut down: − 90.
    let pick = |world: &World, body: BodyId| {
        let rim = face_facing(world, body, Vec3::Z, 20.0);
        let outer = edge_between(world, body, Vec3::new(0.0, 0.0, 20.0), Vec3::new(60.0, 0.0, 20.0));
        (rim, vec![outer])
    };
    let raised = |world: &mut World| block(world, 3, Vec3::new(0.0, 0.0, 20.0), Vec3::new(60.0, 1.0, 21.5));
    let lip = corners(0.0, 0.0, 60.0, 1.0, &[21.5]);
    assert_moves_as_boolean(
        pick,
        1.5,
        raised,
        90.0,
        &[lip, vec![Vec3::new(0.0, 1.0, 20.0)]].concat(),
    );
    let sunk = |world: &mut World| block(world, 3, Vec3::new(-1.0, -1.0, 18.5), Vec3::new(61.0, 1.0, 21.0));
    let groove = corners(0.0, 0.0, 60.0, 1.0, &[18.5]);
    assert_moves_as_boolean(
        pick,
        -1.5,
        sunk,
        -90.0,
        &[groove, vec![Vec3::new(60.0, 1.0, 20.0)]].concat(),
    );
}

#[test]
fn a_band_ending_inside_the_rim_moves_to_the_solid_of_an_extrusion_of_the_band_and_a_boolean() {
    // The inner long edge y = 2 alone, width 1: the band ends on the lines of the short inner walls x = 2 and x = 58
    // continued across the rim, where four faces meet at the vertex of the chain (the band, the long and the short
    // inner wall, the rest of the rim). Moved up by 1.5 it is the tray with the box (2, 1, 20) to (58, 2, 21.5) added,
    // + 84: the long wall grows to the top, the edge between the two walls ends at (2, 2, 20) and the line up to
    // (2, 2, 21.5) is an edge of the end step and the long wall. Moved down, the tray with the box less 1.5 down taken
    // away, − 84: the long wall is cut down, the edge between the walls ends at (2, 2, 18.5), and the end step lies in
    // the plane of the short wall, facing as it does: they are one face, the short wall continued down to the floor.
    let pick = |world: &World, body: BodyId| {
        let (rim, inner) = rim_and_inner(world, body);
        (rim, vec![inner[0]])
    };
    for (distance, z) in [(1.5, 21.5), (-1.5, 18.5)] {
        let (bottom, top) = if distance > 0.0 { (20.0, z) } else { (z, 20.0) };
        let tool = |world: &mut World| block(world, 3, Vec3::new(2.0, 1.0, bottom), Vec3::new(58.0, 2.0, top));
        // At the rim the step ends at (2, 1, 20) and (58, 1, 20); the walls meet at (2, 2, 20) under a lip, while
        // under a groove the short walls run on through it.
        let mut ends = corners(2.0, 1.0, 58.0, 2.0, &[z]);
        ends.extend([Vec3::new(2.0, 1.0, 20.0), Vec3::new(58.0, 1.0, 20.0)]);
        if distance > 0.0 {
            ends.extend([Vec3::new(2.0, 2.0, 20.0), Vec3::new(58.0, 2.0, 20.0)]);
        }
        assert_moves_as_boolean(pick, distance, tool, 56.0 * distance, &ends);
    }
}

#[test]
fn a_round_between_the_rim_and_the_wall_beside_the_chain_is_built_again_on_the_moved_band() {
    // The four inner edges of the rim rounded with radius 0.5: the rim ends at the contact edges, the rectangle 57 × 37.
    // The band of width 1 along them reaches 59 × 39. Moved by ±1.5 the rounds, whose support on the rim is the band,
    // are taken out, the inner walls continue up to the top of the lip or are cut down to the floor of the groove, and
    // the rounds are built again there, the same rounds 1.5 higher or lower: ± (59 · 39 − 56 · 36) · 1.5 = ± 427.5.
    for distance in [1.5, -1.5] {
        let mut world = World::new();
        let body = tray(&mut world);
        let (_, inner) = rim_and_inner(&world, body);
        let rounds = crate::blend_tests::fillet(&mut world, body, &[(inner.to_vec(), 0.5)]).expect("the rounds");
        let before = volume(&world, body);
        let rim = face_facing(&world, body, Vec3::Z, 20.0);
        let contacts: Vec<EdgeId> = world
            .face(rim)
            .lanes()
            .filter(|l| l.partner().is_some_and(|p| rounds.faces.contains(&p.face().id())))
            .map(|l| l.edge().id())
            .collect();
        assert_eq!(contacts.len(), 4, "the rim ends at the four contact edges");
        let band = world.split_band(&[rim], &contacts, false, 1.0).expect("the band");
        let moved = moved_band(&mut world, body, &band, distance).expect("the band moves with its rounds");
        assert_eq!(moved.len(), 1);
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        let change = (59.0 * 39.0 - 56.0 * 36.0) * distance;
        let after = volume(&world, moved[0]);
        assert!(
            (after - (before + change)).abs() < 1e-6,
            "{distance}: {after} against {}",
            before + change
        );
        let rebuilt = world.body(moved[0]).faces().filter(|f| f.blend().is_some()).count();
        assert_eq!(rebuilt, rounds.faces.len(), "{distance}: every round built again");
    }
}

#[test]
fn a_step_that_runs_into_an_overhang_fails_with_the_edge_of_the_step() {
    // An arm (20, 0.5, 20.5) to (30, 1.5, 21) hangs over the offset y = 1 of the band along the inner edge y = 2, held
    // by a post on the rim (20, 0, 20) to (30, 0.5, 21). Raised by 1.5 the step on the offset, from z = 20 up to 21.5,
    // cuts the arm apart: the skin fails and names the step by its edge.
    let mut world = World::new();
    let body = tray(&mut world);
    let post = block(&mut world, 3, Vec3::new(20.0, 0.0, 20.0), Vec3::new(30.0, 0.5, 21.0));
    let arm = block(&mut world, 4, Vec3::new(20.0, 0.5, 20.5), Vec3::new(30.0, 1.5, 21.0));
    world.boolean(body, &[post, arm], BoolOp::Unite).expect("the overhang");
    let rim = face_facing(&world, body, Vec3::Z, 20.0);
    let inner = edge_between(&world, body, Vec3::new(2.0, 2.0, 20.0), Vec3::new(58.0, 2.0, 20.0));
    let band = world.split_band(&[rim], &[inner], false, 1.0).expect("the band");
    let failure = moved_band(&mut world, body, &band, 1.5).expect_err("the step runs into the arm");
    let LocalOperationError::Offset(SolidOffsetError::Skin(SkinError::Crosses(a, b))) = failure else {
        panic!("{failure:?}");
    };
    let offsets: Vec<EdgeId> = band.sources.iter().map(|&(edge, _)| edge).collect();
    assert!(
        [a, b]
            .iter()
            .any(|f| matches!(f, SkinFace::Step(edge) if offsets.contains(edge))),
        "{a:?} {b:?}"
    );
}

#[test]
fn a_band_across_a_cylinder_ends_on_the_arcs_beside_its_ruling_and_lifts_by_the_ring_sector() {
    // The quarter of a disc of radius 20 extruded by 30: the band of width 2 across its cylinder along the ruling at
    // (20, 0) is the sector of 2 / 20 rad, area 30 · 2. It ends on the arcs of the two caps, convex corners of the
    // cylinder, at the angle 0.1 (the points of a closed curve on the edge itself). Lifted by 1, the solid gains the
    // ring sector between the radii 20 and 21 over that angle: 30 · 0.1 · (21² − 20²) / 2 = 61.5.
    let mut world = World::new();
    let corners = [Vec3::ZERO, Vec3::new(20.0, 0.0, 0.0), Vec3::new(0.0, 20.0, 0.0)];
    let arc = ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            20.0,
        )),
        t0: 0.0,
        t1: PI / 2.0,
        direction: Direction::Along,
        name: entity(2),
    };
    let profile = ProfileLoop {
        segments: vec![
            segment(corners[0], corners[1], 1),
            arc,
            segment(corners[2], corners[0], 3),
        ],
        corners: corners.to_vec(),
    };
    let body = extruded(&mut world, 1, 0.0, &[profile], 30.0);
    let cylinder = world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("the cylinder")
        .id();
    let ruling = edge_between(&world, body, Vec3::new(20.0, 0.0, 0.0), Vec3::new(20.0, 0.0, 30.0));
    let before = volume(&world, body);
    let band = world.split_band(&[cylinder], &[ruling], false, 2.0).expect("the band");
    assert!(
        (band_area(&world, &band) - 60.0).abs() < 1e-6,
        "{}",
        band_area(&world, &band)
    );
    let end = Vec3::new(20.0 * cos(0.1), 20.0 * sin(0.1), 0.0);
    assert!(has_vertex(&world, body, end), "the end on the arc of the bottom");
    let moved = moved_band(&mut world, body, &band, 1.0).expect("the band lifts");
    assert_eq!(moved.len(), 1);
    let after = volume(&world, moved[0]);
    assert!(
        (after - (before + 61.5)).abs() < 1e-6,
        "{after} against {}",
        before + 61.5
    );
}

/// The polygon with the corners `corners` as a sheet, its face and its edge from the corner `k` to the one after it.
fn polygon_sheet(world: &mut World, corners: &[(f64, f64)], k: usize) -> (BodyId, FaceId, EdgeId) {
    let body = sheet(world, &[polygon(corners)]);
    let face = only_face(world, body);
    let at = |(x, y): (f64, f64)| Vec3::new(x, y, 0.0);
    let edge = edge_between(world, body, at(corners[k]), at(corners[(k + 1) % corners.len()]));
    (body, face, edge)
}

#[test]
fn a_band_wider_than_the_edge_that_joins_its_chain_ends_on_the_edge_beyond_it() {
    // A square of 10 whose corner at (10, 0) is cut: from the end (9, 0) of the chain, the edge y = 0, the boundary
    // rises by 0.4 to (9.8, 0.4) and then goes straight up to (9.8, 10). The band of width 1 passes the short edge and
    // ends on the long one at (9.8, 1); at its start on x = 0. Its area is that of the trapezium up to y = 0.4, with
    // the sides 9 and 9.8, and of the strip of 9.8 × 0.6 above it.
    let mut world = World::new();
    let (body, face, chain) = polygon_sheet(
        &mut world,
        &[(0.0, 0.0), (9.0, 0.0), (9.8, 0.4), (9.8, 10.0), (0.0, 10.0)],
        0,
    );
    let band = world.split_band(&[face], &[chain], false, 1.0).expect("the band");
    assert!((band_area(&world, &band) - (9.4 * 0.4 + 9.8 * 0.6)).abs() < 1e-9);
    assert_eq!(band.sources.len(), 1, "the offset only");
    assert!(has_vertex(&world, body, Vec3::new(9.8, 1.0, 0.0)));
    assert!(has_vertex(&world, body, Vec3::new(0.0, 1.0, 0.0)));
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    // Nothing else is split: the band with five edges and one between, the rest with four.
    assert_eq!(world.body(body).edges().count(), 8);
}

#[test]
fn a_band_follows_the_boundary_at_the_start_of_its_chain_over_several_edges_and_past_a_dent() {
    // The chain is y = 0 from (1, 0). Followed from its start, the boundary rises to (0.6, 0.6), falls to (0.4, 0.3),
    // rises to (0, 0.8) and goes up x = 0 from there: its corners stay below the width 1, which it reaches on x = 0.
    let mut world = World::new();
    let (body, face, chain) = polygon_sheet(
        &mut world,
        &[
            (1.0, 0.0),
            (10.0, 0.0),
            (10.0, 10.0),
            (0.0, 10.0),
            (0.0, 0.8),
            (0.4, 0.3),
            (0.6, 0.6),
        ],
        0,
    );
    let band = world.split_band(&[face], &[chain], false, 1.0).expect("the band");
    // The rectangle of 10 × 1 without the corner under the boundary: the polygon (0, 0), (1, 0), (0.6, 0.6), (0.4,
    // 0.3), (0, 0.8), whose doubled area is 0.6 + (0.18 − 0.24) + 0.32.
    assert!(
        (band_area(&world, &band) - (10.0 - 0.43)).abs() < 1e-9,
        "{}",
        band_area(&world, &band)
    );
    assert!(has_vertex(&world, body, Vec3::new(0.0, 1.0, 0.0)));
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn a_band_that_reaches_its_width_at_a_vertex_beyond_the_short_edge_ends_there() {
    // From (9, 0) up to (9.5, 0.5) and on to (9.8, 1): the second edge ends at the width.
    let mut world = World::new();
    let (body, face, chain) = polygon_sheet(
        &mut world,
        &[(0.0, 0.0), (9.0, 0.0), (9.5, 0.5), (9.8, 1.0), (9.8, 10.0), (0.0, 10.0)],
        0,
    );
    let vertices = world.body(body).vertices().count();
    let band = world.split_band(&[face], &[chain], false, 1.0).expect("the band");
    assert!((band_area(&world, &band) - (9.25 * 0.5 + 9.65 * 0.5)).abs() < 1e-9);
    assert_eq!(
        world.body(body).vertices().count(),
        vertices + 1,
        "only the one on x = 0 is new"
    );
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn a_band_passes_a_short_arc_that_never_reaches_its_width() {
    // The corner of the square at (10, 0) replaced by an arc about (9.6, 0) of radius 0.4 from (9.2, 0), over the
    // boundary: the arc leaves the chain at a right angle and its circle stays below the width 1. The band ends on
    // x = 10 beyond it, and its area is that of the strip less the half disc.
    let mut world = World::new();
    let p = |x: f64, y: f64| Vec3::new(x, y, 0.0);
    let circle = Circle::new(Frame::new(p(9.6, 0.0), Vec3::Z, Vec3::X).expect("not parallel"), 0.4);
    let arc = ProfileSegment {
        curve: Curve::Circle(circle),
        t0: 0.0,
        t1: PI,
        direction: Direction::Against,
        name: entity(2),
    };
    let corners = vec![p(0.0, 0.0), p(9.2, 0.0), p(10.0, 0.0), p(10.0, 10.0), p(0.0, 10.0)];
    let segments = vec![
        segment(corners[0], corners[1], 1),
        arc,
        segment(corners[2], corners[3], 3),
        segment(corners[3], corners[4], 4),
        segment(corners[4], corners[0], 5),
    ];
    let body = sheet(&mut world, &[ProfileLoop { segments, corners }]);
    let face = only_face(&world, body);
    let chain = edge_between(&world, body, Vec3::ZERO, Vec3::new(9.2, 0.0, 0.0));
    let band = world.split_band(&[face], &[chain], false, 1.0).expect("the band");
    assert!((band_area(&world, &band) - (10.0 - PI * 0.4 * 0.4 / 2.0)).abs() < 1e-9);
    assert!(has_vertex(&world, body, Vec3::new(10.0, 1.0, 0.0)));
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn a_band_whose_boundary_comes_back_to_the_chain_below_its_width_is_too_wide() {
    // A strip of 10 × 2 with the width 3 along its long edge: the boundary beyond both ends stays at the distance 2 at
    // most and comes back to the chain.
    let mut world = World::new();
    let (body, face, chain) = polygon_sheet(&mut world, &[(0.0, 0.0), (10.0, 0.0), (10.0, 2.0), (0.0, 2.0)], 0);
    let edges = world.body(body).edges().count();
    let failure = world.split_band(&[face], &[chain], false, 3.0).expect_err("too wide");
    let beside = [((10.0, 0.0), (10.0, 2.0)), ((0.0, 0.0), (0.0, 2.0))]
        .map(|(a, b)| edge_between(&world, body, Vec3::new(a.0, a.1, 0.0), Vec3::new(b.0, b.1, 0.0)));
    assert!(
        matches!(failure, BandError::TooWide(a, Some(b)) if a == chain && beside.contains(&b)),
        "{failure:?}"
    );
    assert_eq!(world.body(body).edges().count(), edges);
}

#[test]
fn a_band_that_would_end_on_a_chosen_edge_of_another_chain_is_too_wide() {
    // The cut corner again, with the long edge beyond the short one chosen as well: the band of the first chain comes
    // to it below its width.
    let mut world = World::new();
    let (body, face, chain) = polygon_sheet(
        &mut world,
        &[(0.0, 0.0), (9.0, 0.0), (9.8, 0.4), (9.8, 10.0), (0.0, 10.0)],
        0,
    );
    let other = edge_between(&world, body, Vec3::new(9.8, 0.4, 0.0), Vec3::new(9.8, 10.0, 0.0));
    let failure = world
        .split_band(&[face], &[chain, other], false, 1.0)
        .expect_err("too wide");
    assert!(
        matches!(failure, BandError::TooWide(a, Some(b)) if [(chain, other), (other, chain)].contains(&(a, b))),
        "{failure:?}"
    );
}

#[test]
fn a_band_ends_where_the_boundary_first_reaches_its_width() {
    // Beyond the short edge the boundary rises over the width and comes down below it again before it goes up for good:
    // the end is the first point at the distance, on the way up. What lies below the width further on is more than the
    // width away from the end of the chain.
    let mut world = World::new();
    let (body, face, chain) = polygon_sheet(
        &mut world,
        &[
            (0.0, 0.0),
            (8.0, 0.0),
            (8.4, 0.4),
            (8.4, 1.5),
            (9.0, 1.5),
            (9.0, 0.5),
            (10.0, 0.5),
            (10.0, 10.0),
            (0.0, 10.0),
        ],
        0,
    );
    let band = world.split_band(&[face], &[chain], false, 1.0).expect("the band");
    assert!((band_area(&world, &band) - (8.2 * 0.4 + 8.4 * 0.6)).abs() < 1e-9);
    assert!(has_vertex(&world, body, Vec3::new(8.4, 1.0, 0.0)));
}
