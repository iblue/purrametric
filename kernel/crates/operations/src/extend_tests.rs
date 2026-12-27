//! Tests of extending a sheet at boundary edges: what joins a moved edge at its ends (a side that grows, another
//! moved edge, an edge between two faces, a smooth neighbour), faces extended one after the other, curved surfaces,
//! where the distance is measured along the surface, edges without a closed form, and the failures.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, SQRT_2, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::test_support::{ROUND_RANGE, on_top, top_and_round};
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    Circle, Curve, CurveEval, Cylinder, DomainLimit, Frame, KnotVector, Line, Line2, NurbsCurve, NurbsSurface, PCurve,
    PCurveEval, Plane, Sphere, SupportSide, Surface, SurfaceCurve, SurfaceEval,
};
use pm_naming::{Name, Token};
use pm_numerics::{
    FIT_ACCURACY, LINEAR_RESOLUTION, MAX_IMPORT_TOL, MAX_LOCAL_TOL, Vec2, Vec3, asin, atan2, cos,
    exceeds_local_tolerance, part_bounds, sin, sqrt,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, Direction, EdgeId, FaceId, Facing, LaneSpec, LoopSpec, World};

use crate::boolean_tests::{block, extruded_from, name_all, sheet_in, tube};
use crate::extend::{RunOn, run_around, run_on};
use crate::prelude::*;
use crate::tests::{segment, sheet};
use crate::{BoolOp, ExtendError, ProfileLoop, ProfileSegment};

fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

/// The arc about `centre` of radius `r` from the angle `from` to `to`, counterclockwise seen from +z.
pub(crate) fn arc(centre: (f64, f64), r: f64, from: f64, to: f64, n: u32) -> ProfileSegment {
    let frame = Frame::new(Vec3::new(centre.0, centre.1, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    ProfileSegment {
        curve: Curve::Circle(Circle::new(frame, r)),
        t0: from,
        t1: to,
        direction: Direction::Along,
        name: name(Token::Arc, n),
    }
}

pub(crate) fn at(x: f64, y: f64) -> Vec3 {
    Vec3::new(x, y, 0.0)
}

/// The flat sheet in the ground plane bounded by the lines through `corners`, counterclockwise.
pub(crate) fn polygon(world: &mut World, corners: &[(f64, f64)]) -> BodyId {
    let points: Vec<Vec3> = corners.iter().map(|&(x, y)| at(x, y)).collect();
    let n = points.len();
    let segments = (0..n)
        .map(|i| segment(points[i], points[(i + 1) % n], i as u32 + 1))
        .collect();
    sheet(
        world,
        &[ProfileLoop {
            segments,
            corners: points,
        }],
    )
}

/// The edge of `body` whose middle lies nearest to `point`.
pub(crate) fn edge_near(world: &World, body: BodyId, point: Vec3) -> EdgeId {
    world
        .body(body)
        .edges()
        .min_by(|a, b| a.middle().dist(point).total_cmp(&b.middle().dist(point)))
        .map(|e| e.id())
        .expect("a body has edges")
}

pub(crate) fn area(world: &World, body: BodyId) -> f64 {
    world.body(body).area(1e-9).expect("converges")
}

/// Extends `body` at the edges nearest to `points` by `distance` and checks the topology and the geometry of the
/// result and that every moved edge has the name of the one it replaces.
fn extended(world: &mut World, body: BodyId, points: &[Vec3], distance: f64) -> Vec<EdgeId> {
    name_all(world);
    let edges: Vec<EdgeId> = points.iter().map(|&p| edge_near(world, body, p)).collect();
    let names: Vec<Option<Name>> = edges.iter().map(|&e| world.edge(e).name().cloned()).collect();
    let moved = world.extend_edges(&edges, distance).expect("the sheet extends").moved;
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    for (edge, name) in moved.iter().zip(&names) {
        assert_eq!(world.edge(*edge).name(), name.as_ref(), "a moved edge keeps its name");
    }
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check");
    moved
}

/// The ends of an edge, the one with the smaller x first.
fn ends(world: &World, edge: EdgeId) -> [Vec3; 2] {
    let mut points: Vec<Vec3> = world.edge(edge).vertices().map(|v| v.point()).collect();
    points.sort_by(|a, b| a.x.total_cmp(&b.x));
    [points[0], points[1]]
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

const TRAPEZOID: [(f64, f64); 4] = [(0.0, 0.0), (40.0, 0.0), (30.0, 20.0), (10.0, 20.0)];

#[test]
fn a_moved_edge_of_a_trapezoid_takes_its_slanted_sides_along() {
    // The top from (10, 20) to (30, 20) moves to y = 30, and the sides run on as the lines they are: the trapezoid
    // with the bases 40 and 10 and the height 30.
    let mut world = World::new();
    let body = polygon(&mut world, &TRAPEZOID);
    let edges_before = world.body(body).edges().count();
    let moved = extended(&mut world, body, &[at(20.0, 20.0)], 10.0);
    assert!(near(area(&world, body), 750.0), "{}", area(&world, body));
    let [left, right] = ends(&world, moved[0]);
    assert!(
        left.coincides(at(15.0, 30.0), 1e-9) && right.coincides(at(25.0, 30.0), 1e-9),
        "{left:?} {right:?}"
    );
    assert_eq!(
        world.body(body).edges().count(),
        edges_before,
        "the sides are the edges they were"
    );
    assert!(
        world.body(body).edges().all(|e| matches!(e.curve(), Curve::Line(_))),
        "lines stay lines"
    );
}

#[test]
fn sides_that_run_together_meet_the_moved_edge_or_fail_before_it() {
    // The sides of this trapezoid meet 2.22 above its top: 1 above it the top is 2.2 wide, 10 above it nothing of it
    // is left.
    let narrow = [(0.0, 0.0), (40.0, 0.0), (22.0, 20.0), (18.0, 20.0)];
    let mut world = World::new();
    let body = polygon(&mut world, &narrow);
    extended(&mut world, body, &[at(20.0, 20.0)], 1.0);
    assert!(near(area(&world, body), 443.1), "{}", area(&world, body));

    let mut world = World::new();
    let body = polygon(&mut world, &narrow);
    let top = edge_near(&world, body, at(20.0, 20.0));
    assert!(matches!(
        world.extend_edges(&[top], 10.0),
        Err(ExtendError::SidesDoNotMeet(_))
    ));
    assert!(near(area(&world, body), 440.0), "nothing changed");
}

#[test]
fn two_moved_edges_meet_where_their_offsets_cross() {
    // The top and the right side of the trapezoid, both by 5: a mitre at their corner, and the bottom runs on to the
    // offset of the side.
    let mut world = World::new();
    let body = polygon(&mut world, &TRAPEZOID);
    let moved = extended(&mut world, body, &[at(20.0, 20.0), at(35.0, 10.0)], 5.0);
    assert!(near(area(&world, body), 827.254249), "{}", area(&world, body));
    let [left, right] = ends(&world, moved[0]);
    assert!(near(left.x, 12.5) && near(left.y, 25.0) && near(right.x, 33.0901699) && near(right.y, 25.0));
}

/// The rectangle 40 × 20 with its corners rounded by 5.
fn rounded_rectangle(world: &mut World) -> BodyId {
    let corners = vec![
        at(5.0, 0.0),
        at(35.0, 0.0),
        at(40.0, 5.0),
        at(40.0, 15.0),
        at(35.0, 20.0),
        at(5.0, 20.0),
        at(0.0, 15.0),
        at(0.0, 5.0),
    ];
    let segments = vec![
        segment(corners[0], corners[1], 1),
        arc((35.0, 5.0), 5.0, 3.0 * FRAC_PI_2, TAU, 2),
        segment(corners[2], corners[3], 3),
        arc((35.0, 15.0), 5.0, 0.0, FRAC_PI_2, 4),
        segment(corners[4], corners[5], 5),
        arc((5.0, 15.0), 5.0, FRAC_PI_2, PI, 6),
        segment(corners[6], corners[7], 7),
        arc((5.0, 5.0), 5.0, PI, 3.0 * FRAC_PI_2, 8),
    ];
    sheet(world, &[ProfileLoop { segments, corners }])
}

#[test]
fn a_smooth_neighbour_stays_and_the_end_of_the_moved_edge_takes_its_own_path() {
    // The straight top of the rounded rectangle, by 3: its ends go straight up, the arcs beside it stay as they are.
    let mut world = World::new();
    let body = rounded_rectangle(&mut world);
    let moved = extended(&mut world, body, &[at(20.0, 20.0)], 3.0);
    let rectangle = 40.0 * 20.0 - (4.0 - PI) * 25.0;
    assert!(
        near(area(&world, body), rectangle + 30.0 * 3.0),
        "{}",
        area(&world, body)
    );
    assert!(near(area(&world, body), 868.539816));
    assert_eq!(world.body(body).edges().count(), 10, "two new edges at its ends");
    let [left, right] = ends(&world, moved[0]);
    assert!(left.coincides(at(5.0, 23.0), 1e-9) && right.coincides(at(35.0, 23.0), 1e-9));

    // With the arc of the corner beside it: the arc grows about its centre and joins the top smoothly; at its other
    // end, where the right side continues it smoothly, a new edge leads out.
    let mut world = World::new();
    let body = rounded_rectangle(&mut world);
    let on_arc = at(35.0 + 5.0 * FRAC_1_SQRT_2, 15.0 + 5.0 * FRAC_1_SQRT_2);
    let moved = extended(&mut world, body, &[at(20.0, 20.0), on_arc], 3.0);
    assert!(near(area(&world, body), 899.170345), "{}", area(&world, body));
    let Curve::Circle(circle) = world.edge(moved[1]).curve() else {
        panic!("the offset of an arc on a plane is an arc");
    };
    assert!(near(circle.radius(), 8.0));
}

#[test]
fn an_arc_moves_to_the_arc_about_its_centre() {
    // A rectangle 40 × 20 under an arc through (40, 20), (20, 26) and (0, 20), of the radius 109 / 3: moved by 5, the
    // arc has the radius 124 / 3, and the sides run up to it.
    let radius = 109.0 / 3.0;
    let centre = (20.0, 26.0 - radius);
    let angle = atan2(20.0 - centre.1, 20.0);
    let corners = vec![at(0.0, 0.0), at(40.0, 0.0), at(40.0, 20.0), at(0.0, 20.0)];
    let segments = vec![
        segment(corners[0], corners[1], 1),
        segment(corners[1], corners[2], 2),
        arc(centre, radius, angle, PI - angle, 3),
        segment(corners[3], corners[0], 4),
    ];
    let mut world = World::new();
    let body = sheet(&mut world, &[ProfileLoop { segments, corners }]);
    let moved = extended(&mut world, body, &[at(20.0, 26.0)], 5.0);
    assert!(near(area(&world, body), 1173.003658), "{}", area(&world, body));
    let Curve::Circle(circle) = world.edge(moved[0]).curve() else {
        panic!("the offset of an arc on a plane is an arc");
    };
    assert!(near(circle.radius(), radius + 5.0));
    assert_eq!(world.body(body).edges().count(), 4);
}

#[test]
fn an_arc_at_a_reflex_corner_shrinks_to_the_moved_edge() {
    // The rectangle 10 × 5 with the quarter disc of radius 5 about (0, 5) on it: its top edge (10, 5) to (5, 5) meets
    // the arc at a reflex corner. Moved up by 1, the top meets the arc on the arc itself at (√24, 6): the arc shrinks
    // to begin there, the right side grows to (10, 6). The face gains the strip 5 ≤ y ≤ 6 between the arc and x = 10,
    // 10 − ∫₀¹ √(25 − s²) ds = 10 − (√24 / 2 + 12.5 · asin(0.2)).
    let corners = vec![at(0.0, 0.0), at(10.0, 0.0), at(10.0, 5.0), at(5.0, 5.0), at(0.0, 10.0)];
    let segments = vec![
        segment(corners[0], corners[1], 1),
        segment(corners[1], corners[2], 2),
        segment(corners[2], corners[3], 3),
        arc((0.0, 5.0), 5.0, 0.0, FRAC_PI_2, 4),
        segment(corners[4], corners[0], 5),
    ];
    let mut world = World::new();
    let body = sheet(&mut world, &[ProfileLoop { segments, corners }]);
    let before = 50.0 + 25.0 * PI / 4.0;
    assert!(near(area(&world, body), before));
    let moved = extended(&mut world, body, &[at(7.5, 5.0)], 1.0);
    let gained = 10.0 - (sqrt(24.0) / 2.0 + 12.5 * asin(0.2));
    assert!(near(area(&world, body), before + gained), "{}", area(&world, body));
    let [left, right] = ends(&world, moved[0]);
    assert!(left.coincides(at(sqrt(24.0), 6.0), 1e-9), "{left:?}");
    assert!(right.coincides(at(10.0, 6.0), 1e-9), "{right:?}");
    assert_eq!(
        world.body(body).edges().count(),
        5,
        "the arc keeps its place in the loop"
    );
}

/// A quarter of a cylinder of radius 20 about z, 30 high, as a sheet.
fn quarter_cylinder(world: &mut World) -> BodyId {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let corners = [(0.0, 0.0), (FRAC_PI_2, 0.0), (FRAC_PI_2, 30.0), (0.0, 30.0)].map(|(u, v)| Vec2::new(u, v));
    world
        .surface_sheet(
            Surface::Cylinder(Cylinder::new(frame, 20.0)),
            &[corners.to_vec()],
            Facing::Outward,
            name(Token::Face, 1),
            name(Token::Body, 1),
        )
        .expect("corners apart")
}

#[test]
fn on_a_cylinder_the_distance_is_measured_around_it() {
    // A ruling moved by 10 around a cylinder of radius 20 turns by half a radian, by 40 by two.
    for distance in [10.0, 40.0] {
        let mut world = World::new();
        let body = quarter_cylinder(&mut world);
        let moved = extended(&mut world, body, &[Vec3::new(20.0, 0.0, 15.0)], distance);
        let expected = 20.0 * (FRAC_PI_2 + distance / 20.0) * 30.0;
        assert!(
            near(area(&world, body), expected),
            "{} for {distance}",
            area(&world, body)
        );
        assert!(
            matches!(world.edge(moved[0]).curve(), Curve::Line(_)),
            "a ruling stays a line"
        );
        let point = world.edge(moved[0]).vertices().next().expect("an end").point();
        assert!(near(atan2(-point.y, point.x), distance / 20.0), "{point:?}");
    }
    // Three quarters of the circumference, 94.2, are left of the turn: by 100 the face would lie on itself.
    let mut world = World::new();
    let body = quarter_cylinder(&mut world);
    let face = world.body(body).faces().next().expect("a face").id();
    let ruling = edge_near(&world, body, Vec3::new(20.0, 0.0, 15.0));
    assert_eq!(
        world.extend_edges(&[ruling], 100.0),
        Err(ExtendError::CrossesItself(face))
    );
    // The arc at the top, by 10 along the axis: the same arc, higher.
    let mut world = World::new();
    let body = quarter_cylinder(&mut world);
    let moved = extended(
        &mut world,
        body,
        &[Vec3::new(20.0 * FRAC_1_SQRT_2, 20.0 * FRAC_1_SQRT_2, 30.0)],
        10.0,
    );
    assert!(near(area(&world, body), 20.0 * FRAC_PI_2 * 40.0));
    assert!(
        matches!(world.edge(moved[0]).curve(), Curve::Circle(_)),
        "an arc stays an arc"
    );
    assert_eq!(world.body(body).edges().count(), 4);
}

#[test]
fn a_ring_edge_moves_as_a_ring() {
    // The upper rim of a tube of radius 5 and height 10, by 3.
    let mut world = World::new();
    let body = tube(&mut world, 1, 5.0, 0.0, 10.0);
    let moved = extended(&mut world, body, &[Vec3::new(0.0, 0.0, 10.0)], 3.0);
    assert!(near(area(&world, body), TAU * 5.0 * 13.0), "{}", area(&world, body));
    assert!(world.edge(moved[0]).is_ring());
    assert!(matches!(world.edge(moved[0]).curve(), Curve::Circle(_)));
}

/// Two sides of a box over [0, 20] × [0, 10] × [0, 30] that share an edge, as one sheet: the side in the plane y = 0
/// and the side in the plane x = 20; the faces in this order.
fn two_sides(world: &mut World) -> (BodyId, [FaceId; 2]) {
    let body = block(world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 30.0));
    let outward = |f: pm_topology::FaceRef<'_>| f.normal(f.inner_point());
    let keep = [-Vec3::Y, Vec3::X];
    let faces: Vec<(FaceId, Vec3)> = world.body(body).faces().map(|f| (f.id(), outward(f))).collect();
    let gone: Vec<FaceId> = faces
        .iter()
        .filter(|(_, n)| !keep.iter().any(|k| n.coincides(*k, 1e-9)))
        .map(|&(f, _)| f)
        .collect();
    assert_eq!(world.delete_faces(&gone), vec![body]);
    let of = |normal: Vec3| faces.iter().find(|(_, n)| n.coincides(normal, 1e-9)).expect("a side").0;
    (body, [of(keep[0]), of(keep[1])])
}

#[test]
fn an_edge_between_two_faces_runs_on_as_a_new_edge_of_the_face_that_grows() {
    // The top of the side in y = 0 alone, by 10: that side is 40 high, the other as it was, and the edge between them
    // has a new edge above it that only the first has.
    let mut world = World::new();
    let (body, [front, right]) = two_sides(&mut world);
    extended(&mut world, body, &[Vec3::new(10.0, 0.0, 30.0)], 10.0);
    let face_area = |world: &World, f: FaceId| world.face(f).area().expect("converges");
    assert!(near(face_area(&world, front), 20.0 * 40.0) && near(face_area(&world, right), 10.0 * 30.0));
    let boundary = world.body(body).edges().filter(|e| e.lanes().count() == 1).count();
    assert_eq!((world.body(body).edges().count(), boundary), (8, 7));
}

#[test]
fn an_edge_between_two_faces_that_both_grow_stays_between_them() {
    // Both tops by 10: the edge between the sides runs on between them, and the sheet is as if it had been 40 high.
    let mut world = World::new();
    let (body, _) = two_sides(&mut world);
    extended(
        &mut world,
        body,
        &[Vec3::new(10.0, 0.0, 30.0), Vec3::new(20.0, 5.0, 30.0)],
        10.0,
    );
    assert!(near(area(&world, body), (20.0 + 10.0) * 40.0), "{}", area(&world, body));
    let between = |world: &World| -> Vec<f64> {
        let edges = world.body(body).edges().filter(|e| e.lanes().count() == 2);
        edges.map(|e| e.length()).collect()
    };
    let parts = between(&world);
    assert_eq!(parts.len(), 2, "the edge and its new part: {parts:?}");
    assert!(near(parts.iter().sum::<f64>(), 40.0));
    // Merged along the new boundaries, the two are one edge again, 40 long.
    let all: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    world.merge_faces_along(&all);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    let merged = between(&world);
    assert!(merged.len() == 1 && near(merged[0], 40.0), "{merged:?}");
}

#[test]
fn only_a_boundary_edge_moves_and_only_as_far_as_its_surface_goes() {
    // The edge between the two sides is no boundary.
    let mut world = World::new();
    let (body, _) = two_sides(&mut world);
    let between = edge_near(&world, body, Vec3::new(20.0, 0.0, 15.0));
    assert_eq!(
        world.extend_edges(&[between], 1.0),
        Err(ExtendError::NotBoundary(between))
    );

    // A band of the unit sphere up to the latitude 1.2: its upper edge lies 0.37 from the pole.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let corners = [(0.0, 0.5), (1.0, 0.5), (1.0, 1.2), (0.0, 1.2)].map(|(u, v)| Vec2::new(u, v));
    let mut world = World::new();
    let band = world
        .surface_sheet(
            Surface::Sphere(Sphere::new(frame, 1.0)),
            &[corners.to_vec()],
            Facing::Outward,
            name(Token::Face, 1),
            name(Token::Body, 1),
        )
        .expect("corners apart");
    let face = world.body(band).faces().next().expect("a face").id();
    let top = world
        .body(band)
        .edges()
        .max_by(|a, b| a.middle().z.total_cmp(&b.middle().z))
        .map(|e| e.id())
        .expect("an edge");
    assert_eq!(
        world.extend_edges(&[top], 1.0),
        Err(ExtendError::SurfaceEnds(face, DomainLimit::Pole))
    );
    // Short of the pole it moves.
    let on_top = world.edge(top).middle();
    extended(&mut world, band, &[on_top], 0.2);
}

#[test]
fn sides_that_spread_grow_to_a_moved_edge_longer_than_the_old_one() {
    // The top from (0, 20) to (40, 20) moves to y = 25, and the sides, which spread, grow to it as the lines they
    // are: the moved edge reaches 2.5 beyond each end of the old one.
    let mut world = World::new();
    let body = polygon(&mut world, &[(10.0, 0.0), (30.0, 0.0), (40.0, 20.0), (0.0, 20.0)]);
    let moved = extended(&mut world, body, &[at(20.0, 20.0)], 5.0);
    assert!(near(area(&world, body), 812.5), "{}", area(&world, body));
    let [left, right] = ends(&world, moved[0]);
    assert!(
        left.coincides(at(-2.5, 25.0), 1e-9) && right.coincides(at(42.5, 25.0), 1e-9),
        "{left:?} {right:?}"
    );
    assert_eq!(world.body(body).edges().count(), 4);
    assert!(world.body(body).edges().all(|e| matches!(e.curve(), Curve::Line(_))));
}

/// A sheet of 40 by 20 over the ground plane on `surface`, whose parameters are x and y there, with `line` as the curve
/// of its side from (40, 0) to (40, 20) and the tolerance `tol` at it: a side that lies beside its face, as the edge of
/// another body does that the face was fitted to. Its lane stays the line x = 40 of the parameter plane, and its
/// vertices hold both. The body with its side and its top.
fn sheet_beside_its_side(world: &mut World, surface: Surface, line: Line, tol: f64) -> (BodyId, [EdgeId; 2]) {
    let corners = [(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (0.0, 20.0)].map(|(x, y)| Vec2::new(x, y));
    let named = (name(Token::Face, 1), name(Token::Body, 1));
    let body = world
        .surface_sheet(surface, &[corners.to_vec()], Facing::Outward, named.0, named.1)
        .expect("corners apart");
    let [side, top] = [at(40.0, 10.0), at(20.0, 20.0)].map(|p| edge_near(world, body, p));
    let edge = world.edge(side);
    assert!(
        edge.curve().eval(0.0).dist(at(40.0, 0.0)) < 1e-9 && edge.curve().eval(20.0).dist(at(40.0, 20.0)) < 1e-9,
        "the parameter of the side is y"
    );
    let ends: Vec<_> = edge.vertices().map(|v| v.id()).collect();
    world.edge_mut(side).set_curve(Curve::Line(line));
    world.edge_mut(side).set_tol(tol);
    for end in ends {
        let deviation = world.vertex(end).deviation();
        world.vertex_mut(end).raise_tol(deviation);
    }
    (body, [side, top])
}

/// The line from (40, 0) along y that has left x = 40 by `apart` where it passes y = 25.
fn leaving(apart: Vec3) -> Line {
    let direction = (Vec3::Y * 25.0 + apart).normalized().expect("not zero");
    Line::new(at(40.0, 0.0), direction)
}

fn ground() -> Surface {
    Surface::Plane(Plane::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
    ))
}

#[test]
fn a_side_beside_its_face_ends_at_a_vertex_that_holds_its_curve_and_its_lane() {
    // The side leaves its lane upwards and to either side, within the tolerance of its edge: where the top moved by 5
    // reaches it, by 0.85 of the linear resolution each way. The new corner is the end of the side. The moved top ends
    // within the linear resolution of it, the lane √2 · 0.85 as far.
    let apart = 0.85 * LINEAR_RESOLUTION;
    for sideways in [apart, -apart] {
        let line = leaving(Vec3::new(sideways, 0.0, apart));
        let mut world = World::new();
        let (body, _) = sheet_beside_its_side(&mut world, ground(), line, 2.0 * LINEAR_RESOLUTION);
        let moved = extended(&mut world, body, &[at(20.0, 20.0)], 5.0);
        let corner = |x: f64| {
            let mut ends = world.edge(moved[0]).vertices();
            ends.find(|v| (v.point().x - x).abs() < 1.0).expect("an end there")
        };
        assert_eq!(corner(0.0).tolerance(), LINEAR_RESOLUTION, "a side on its face");
        assert!(
            corner(40.0).point().coincides(line.eval(25.0), 1e-9),
            "the end of the side"
        );
        let tol = corner(40.0).tolerance();
        assert!((tol - SQRT_2 * apart).abs() < 1e-9, "{tol}");
    }
}

#[test]
fn a_side_that_ends_farther_from_its_face_than_a_vertex_may_lie_is_refused() {
    // A sheet of a file, whose side lies twice the largest local tolerance beside its lane at the new corner. The edge
    // keeps what the file says of it; a new vertex takes no more than that largest tolerance.
    let line = leaving(Vec3::X * (2.0 * MAX_LOCAL_TOL));
    let mut world = World::new();
    world.raise_tolerance_bound(MAX_IMPORT_TOL);
    let (body, [_, top]) = sheet_beside_its_side(&mut world, ground(), line, MAX_IMPORT_TOL);
    let before = area(&world, body);
    assert_eq!(world.extend_edges(&[top], 5.0), Err(ExtendError::SidesDoNotMeet(top)));
    assert_eq!(area(&world, body), before, "an error leaves the sheet as it was");
}

#[test]
fn a_side_that_leaves_its_surface_on_the_way_to_its_new_end_is_refused() {
    // The ground plane with a ridge along x, from y = 20 to y = 25 and ten times the largest local tolerance high: one
    // cubic basis function, two thirds high in its middle. The side runs straight on below the ridge and is back on the
    // surface where the moved top reaches it.
    let v_knots = [
        0.0, 0.0, 0.0, 0.0, 20.0, 21.25, 22.5, 23.75, 25.0, 40.0, 40.0, 40.0, 40.0,
    ];
    let row = |x: f64| {
        (0..9).map(move |i| {
            let y = (v_knots[i + 1] + v_knots[i + 2] + v_knots[i + 3]) / 3.0;
            let height = if i == 4 { 1.5 * 10.0 * MAX_LOCAL_TOL } else { 0.0 };
            Vec3::new(x, y, height)
        })
    };
    let across = KnotVector::new(1, vec![-20.0, -20.0, 60.0, 60.0], false).expect("knots");
    let along = KnotVector::new(3, v_knots.to_vec(), false).expect("knots");
    let points = row(-20.0).chain(row(60.0)).collect();
    let ridge = NurbsSurface::new(Arc::new(across), Arc::new(along), points, Vec::new()).expect("regular");
    let line = Line::new(at(40.0, 0.0), Vec3::Y);
    let mut world = World::new();
    let ridge = Surface::Nurbs(Arc::new(ridge));
    let (_, [side, top]) = sheet_beside_its_side(&mut world, ridge, line, LINEAR_RESOLUTION);
    assert_eq!(world.extend_edges(&[top], 5.0), Err(ExtendError::SidesDoNotMeet(side)));
}

/// A planar sheet capped by y = 20 − x²/20, with the spline bounded at x = ±5.
pub(crate) fn capped_sheet(world: &mut World, limit: DomainLimit) -> BodyId {
    let top = |x: f64| at(x, 20.0 - x * x / 20.0);
    let (cap, _) = NurbsCurve::fit(vec![-5.0, 5.0], |x| Ok(top(x)), |_, a, b| a.dist(b)).expect("parabola");
    let corners = vec![at(-5.0, 0.0), at(5.0, 0.0), top(5.0), top(-5.0)];
    let segments = vec![
        segment(corners[0], corners[1], 1),
        segment(corners[1], corners[2], 2),
        ProfileSegment {
            curve: Curve::Nurbs(Arc::new(cap.bounded([limit; 2]))),
            t0: -5.0,
            t1: 5.0,
            direction: Direction::Against,
            name: name(Token::Line, 3),
        },
        segment(corners[3], corners[0], 4),
    ];
    sheet(world, &[ProfileLoop { segments, corners }])
}

#[test]
fn the_two_ends_of_a_free_spline_continue_along_their_osculating_circles() {
    let mut world = World::new();
    let body = capped_sheet(&mut world, DomainLimit::EndOfData);
    let cap = edge_near(&world, body, at(0.0, 20.0));
    let moved = extended(&mut world, body, &[at(-5.0, 10.0), at(5.0, 10.0)], 1.0);
    // At x = 5 the centre is (5, 18.75) + (0.5, 1) (1 + 0.5²) / (−0.1) = (−1.25, 6.25).
    let radius_squared = 6.25 * 6.25 + 12.5 * 12.5;
    let height = 6.25 + sqrt(radius_squared - 7.25 * 7.25);
    for (edge, x) in moved.into_iter().zip([-6.0, 6.0]) {
        assert!(
            world
                .edge(edge)
                .vertices()
                .any(|v| v.point().coincides(at(x, height), LINEAR_RESOLUTION))
        );
    }
    assert!(world.body(body).edges().any(|edge| edge.id() == cap));
    assert_eq!(world.body(body).edges().count(), 6);
}

#[test]
fn a_geometric_limit_of_a_free_spline_still_stops_the_extension() {
    let mut world = World::new();
    let body = capped_sheet(&mut world, DomainLimit::Folds);
    let cap = edge_near(&world, body, at(0.0, 20.0));
    let side = edge_near(&world, body, at(5.0, 10.0));
    assert!(matches!(world.extend_edges(&[side], 1.0), Err(ExtendError::EdgeEnds(edge)) if edge == cap));
    assert_eq!(world.body(body).edges().count(), 4);
}

#[test]
fn an_edge_without_a_closed_form_moves_to_a_fit_at_its_distance_and_goes_on_beyond_its_ends() {
    // A wave from (40, 20) to (0, 20) between sides that spread. Within its range every point of the moved edge lies
    // 5 from the point of the wave with its parameter, perpendicular to it; beyond its ends the wave goes on with the
    // curvature of its ends, up to the sides.
    let wave = |t: f64| at(t, 20.0 + 2.0 * sin(t * PI / 20.0));
    let breaks: Vec<f64> = part_bounds(0.0, 40.0, 8).collect();
    let (top, _) = NurbsCurve::fit(breaks, |t| Ok(wave(t)), |_, fitted, exact| fitted.dist(exact)).expect("smooth");
    let top = Curve::Nurbs(std::sync::Arc::new(top));
    let corners = vec![at(10.0, 0.0), at(30.0, 0.0), at(40.0, 20.0), at(0.0, 20.0)];
    let mut segments: Vec<ProfileSegment> = (0..2)
        .map(|i| segment(corners[i], corners[i + 1], i as u32 + 1))
        .collect();
    segments.push(ProfileSegment {
        curve: top.clone(),
        t0: 0.0,
        t1: 40.0,
        direction: Direction::Against,
        name: name(Token::Line, 3),
    });
    segments.push(segment(corners[3], corners[0], 4));
    let mut world = World::new();
    let body = sheet(&mut world, &[ProfileLoop { segments, corners }]);
    let before = area(&world, body);
    let moved = extended(&mut world, body, &[wave(20.0)], 5.0);
    let edge = world.edge(moved[0]);
    assert!(
        edge.t0() < -0.1 && edge.t1() > 40.1,
        "beyond both ends: [{}, {}]",
        edge.t0(),
        edge.t1()
    );
    for t in part_bounds(0.0, 40.0, 11) {
        let d = top.derivatives(t, 1);
        let across = Vec3::Z.cross(d.at(1)).normalized().expect("regular");
        let gap = edge.curve().eval(t) - d.at(0);
        assert!(
            (gap.length() - 5.0).abs() < 1e-5 && gap.cross(across).length() < 1e-5,
            "at {t}: {gap:?}"
        );
    }
    // The ends lie on the lines of the sides, beyond the old corners.
    let [left, right] = ends(&world, moved[0]);
    assert!(left.x < 0.0 && (left.y - 20.0 + 2.0 * left.x).abs() < 1e-5, "{left:?}");
    assert!(
        right.x > 40.0 && (right.y - 20.0 - 2.0 * (right.x - 40.0)).abs() < 1e-5,
        "{right:?}"
    );
    assert!(area(&world, body) > before + 5.0 * 40.0, "{}", area(&world, body));
}

/// Two walls at a right angle, the planes y = 0 over x from 0 to 20 and x = 20 over y from 0 to 10, cut off at the top
/// by a slanted plane: the first wall is 10 high at x = 0 and 20 at the fold, the second 23 at y = 10. Their upper
/// edges stand at different angles to the fold between them.
fn slanted_walls(world: &mut World) -> BodyId {
    let (body, _) = two_sides(world);
    let frame = Frame::new(Vec3::new(20.0, 0.0, 20.0), Vec3::new(-0.5, -0.3, 1.0), Vec3::X).expect("not parallel");
    let cut = sheet_in(world, 7, frame, 200.0);
    let below = world
        .boolean(body, &[cut], BoolOp::Intersect)
        .expect("the plane cuts both walls");
    assert_eq!(below.bodies, vec![body]);
    name_all(world);
    body
}

/// What the edge at the top of the fold of [`slanted_walls`] gives per unit of the distance it is extended by.
const FOLD: Vec3 = Vec3::new(20.0, 0.0, 1.0);

/// The middles of the upper edges of the two walls of [`slanted_walls`].
const TOPS: [Vec3; 2] = [Vec3::new(10.0, 0.0, 15.0), Vec3::new(20.0, 5.0, 21.5)];

/// The areas of the walls of [`slanted_walls`] with the upper edge of the first extended by `first` and that of the
/// second by `second` (0: not extended): each wall from the fold, grown by its distance from its height 20, to its
/// far side, grown until it lies at the distance from the upper edge.
fn walls_area(first: f64, second: f64) -> f64 {
    // A wall of a width whose far side is `far` high and whose upper edge rises by `rise` per unit of the width: its
    // far side grows by the distance over the cosine of the slope of the upper edge.
    let wall =
        |width: f64, far: f64, rise: f64, by: f64| width * (20.0 + by + far + by * sqrt(1.0 + rise * rise)) / 2.0;
    wall(20.0, 10.0, 0.5, first) + wall(10.0, 23.0, 0.3, second)
}

/// The edges of `body` between two faces, and those of its boundary.
fn counts(world: &World, body: BodyId) -> (usize, usize) {
    let between = world.body(body).edges().filter(|e| e.lanes().count() == 2).count();
    (between, world.body(body).edges().count() - between)
}

/// Extends [`slanted_walls`] at the upper edges `tops` by `distance`, merges what continues along the new boundaries
/// as a feature does, and checks the result.
fn walls_extended(world: &mut World, body: BodyId, tops: &[Vec3], distance: f64) {
    let edges: Vec<EdgeId> = tops.iter().map(|&p| edge_near(world, body, p)).collect();
    let done = world.extend_edges(&edges, distance).expect("the walls extend");
    world.merge_faces_along(&done.edges);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check");
}

/// The vertex of `body` nearest to `point`.
fn vertex_near(world: &World, body: BodyId, point: Vec3) -> Vec3 {
    world
        .body(body)
        .vertices()
        .map(|v| v.point())
        .min_by(|a, b| a.dist(point).total_cmp(&b.dist(point)))
        .expect("a body has vertices")
}

#[test]
fn an_edge_between_two_faces_grows_by_the_distance_and_both_faces_end_at_its_new_end() {
    // Both upper edges by 5: the fold grows from z = 20 to 25, exactly, though each upper edge alone would reach it
    // elsewhere (at 25.59 and 25.22); the far sides grow until they lie 5 from the upper edges.
    let mut world = World::new();
    let body = slanted_walls(&mut world);
    assert_eq!(counts(&world, body), (1, 6));
    assert!(near(area(&world, body), walls_area(0.0, 0.0)), "{}", area(&world, body));
    walls_extended(&mut world, body, &TOPS, 5.0);
    assert!(near(area(&world, body), walls_area(5.0, 5.0)), "{}", area(&world, body));
    assert_eq!(counts(&world, body), (1, 6), "the fold is one edge, and no edge is new");
    assert!(
        world.body(body).edges().all(|e| matches!(e.curve(), Curve::Line(_))),
        "lines stay lines, also between two distances"
    );
    let top = FOLD + Vec3::Z * (19.0 + 5.0);
    assert!(vertex_near(&world, body, top).coincides(top, 1e-7));
    let far = Vec3::new(0.0, 0.0, 10.0 + 5.0 * sqrt(1.25));
    assert!(vertex_near(&world, body, far).coincides(far, 1e-7));
}

#[test]
fn faces_extended_one_after_the_other_are_joined_as_if_extended_at_once() {
    // The first wall alone: the fold grows by 5 as a boundary of that wall.
    let mut world = World::new();
    let body = slanted_walls(&mut world);
    walls_extended(&mut world, body, &TOPS[..1], 5.0);
    assert!(near(area(&world, body), walls_area(5.0, 0.0)), "{}", area(&world, body));
    assert_eq!(
        counts(&world, body),
        (1, 7),
        "the new part of the fold is a boundary edge"
    );
    // Then the second by the same distance: it is joined to that part, and the sheet is the one of both at once.
    let second = Vec3::new(20.0, 5.0, 21.5);
    walls_extended(&mut world, body, &[second], 5.0);
    assert!(near(area(&world, body), walls_area(5.0, 5.0)), "{}", area(&world, body));
    assert_eq!(counts(&world, body), (1, 6));

    // The second by more: joined along the whole part, and the fold goes on as its boundary for the rest.
    let mut world = World::new();
    let body = slanted_walls(&mut world);
    walls_extended(&mut world, body, &TOPS[..1], 5.0);
    walls_extended(&mut world, body, &[second], 8.0);
    assert!(near(area(&world, body), walls_area(5.0, 8.0)), "{}", area(&world, body));
    assert_eq!(counts(&world, body), (1, 7));
    let step = FOLD + Vec3::Z * (19.0 + 5.0);
    assert!(
        vertex_near(&world, body, step).coincides(step, 1e-7),
        "the first wall ends where it did"
    );

    // The second by less: joined along the part it reaches, the rest stays a boundary of the first.
    let mut world = World::new();
    let body = slanted_walls(&mut world);
    walls_extended(&mut world, body, &TOPS[..1], 8.0);
    walls_extended(&mut world, body, &[second], 5.0);
    assert!(near(area(&world, body), walls_area(8.0, 5.0)), "{}", area(&world, body));
    assert_eq!(counts(&world, body), (1, 7));
}

#[test]
fn a_ring_without_a_closed_form_moves_as_a_closed_fit() {
    // A tube of radius 5 cut off by a slanted plane: its upper edge is an ellipse, a wave in the parameter plane of
    // the cylinder. Around a cylinder a closed curve turns as much to one side as to the other, so the strip between
    // it and its offset is as large as the edge is long times the distance.
    let mut world = World::new();
    let body = tube(&mut world, 1, 5.0, 0.0, 20.0);
    let frame = Frame::new(Vec3::new(0.0, 0.0, 12.0), Vec3::new(0.3, 0.0, 1.0), Vec3::X).expect("not parallel");
    let cut = sheet_in(&mut world, 7, frame, 200.0);
    let below = world
        .boolean(body, &[cut], BoolOp::Intersect)
        .expect("the plane cuts the tube");
    assert_eq!(below.bodies, vec![body]);
    name_all(&mut world);
    let top = edge_near(&world, body, Vec3::new(0.0, 5.0, 12.0));
    assert!(world.edge(top).start().is_none(), "a ring");
    let (before, length) = (area(&world, body), world.edge(top).length());
    let moved = world.extend_edges(&[top], 3.0).expect("the cylinder goes on").moved;
    assert_eq!(
        world.check_topology(CheckScope::Operation),
        vec![],
        "the new ring closes"
    );
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check");
    assert!(world.edge(moved[0]).start().is_none());
    assert!(
        near(area(&world, body), before + 3.0 * length),
        "{} for {before} + 3 · {length}",
        area(&world, body)
    );
}

/// The half disc of radius `r` in the plane of `frame` on the side of its y axis: the arc about its origin from its
/// x axis over its y axis, and the diameter back.
fn half_disc(frame: Frame, r: f64, n: u32) -> ProfileLoop {
    let (from, to) = (frame.origin() + frame.x() * r, frame.origin() - frame.x() * r);
    let arc = ProfileSegment {
        curve: Curve::Circle(Circle::new(frame, r)),
        t0: 0.0,
        t1: PI,
        direction: Direction::Along,
        name: name(Token::Arc, n),
    };
    ProfileLoop {
        segments: vec![arc, segment(to, from, n)],
        corners: vec![from, to],
    }
}

/// The radii of the two cylinders of [`crossed_halves`], the wide one about z and the narrow one about x.
const CROSSED: [f64; 2] = [10.0, 6.0];

/// Where the wide cylinder of [`crossed_halves`] ends above, and below at the opposite z.
const CROSSED_TOP: f64 = 20.0;

/// The halves on the side y ≥ 0 of two crossing cylinders, united, as one sheet of their two curved sides: the wide
/// one about z between −[`CROSSED_TOP`] and [`CROSSED_TOP`], the narrow one about x from x = 0 to 30, which leaves
/// the wide one where x is positive. The sides meet along half of the closed curve in which the cylinders
/// intersect, an edge without a closed form whose data end with it, at the rim of the sheet in the plane y = 0. The
/// body, the face on the wide cylinder and the face on the narrow one.
fn crossed_halves(world: &mut World) -> (BodyId, [FaceId; 2]) {
    let [wide, narrow] = CROSSED;
    let about_z = Frame::new(Vec3::new(0.0, 0.0, -CROSSED_TOP), Vec3::Z, Vec3::X).expect("not parallel");
    let about_x = Frame::new(Vec3::ZERO, Vec3::X, -Vec3::Z).expect("not parallel");
    let body = extruded_from(world, 1, about_z, &[half_disc(about_z, wide, 1)], 2.0 * CROSSED_TOP);
    let tool = extruded_from(world, 2, about_x, &[half_disc(about_x, narrow, 2)], 30.0);
    let united = world.boolean(body, &[tool], BoolOp::Unite).expect("the halves unite");
    assert_eq!(united.bodies, vec![body]);
    let radius = |f: pm_topology::FaceRef<'_>| match f.surface() {
        Surface::Cylinder(c) => Some(c.radius()),
        _ => None,
    };
    let gone: Vec<FaceId> = world
        .body(body)
        .faces()
        .filter(|f| radius(*f).is_none())
        .map(|f| f.id())
        .collect();
    assert_eq!(world.delete_faces(&gone), vec![body]);
    let of = |r: f64| {
        let mut found = world
            .body(body)
            .faces()
            .filter(|f| radius(*f).is_some_and(|x| near(x, r)));
        let face = found.next().expect("a side").id();
        assert!(found.next().is_none(), "one face per cylinder");
        face
    };
    let faces = [of(wide), of(narrow)];
    name_all(world);
    (body, faces)
}

/// The edge between the two faces of [`crossed_halves`] that ends at the rim where z is positive, at (10, 0, 6).
fn crossing(world: &World, body: BodyId) -> EdgeId {
    let mut between = world.body(body).edges().filter(|e| e.lanes().count() == 2);
    let edge = between.next().expect("the sides meet along an edge").id();
    assert!(between.next().is_none(), "the sides meet along one edge");
    edge
}

/// The middles of the straight edges of the rim of [`crossed_halves`] that end at (10, 0, 6): on the wide cylinder
/// and on the narrow one.
const CROSSED_RIMS: [Vec3; 2] = [Vec3::new(10.0, 0.0, 13.0), Vec3::new(20.0, 0.0, 6.0)];

/// The height z at which the curve of [`crossed_halves`] lies above the place of the wide cylinder that is the arc
/// `s` around it away from the rim in the plane y = 0.
fn crossing_height(s: f64) -> f64 {
    let [wide, narrow] = CROSSED;
    let y = wide * sin(s / wide);
    sqrt(narrow * narrow - y * y)
}

#[test]
fn an_edge_whose_data_end_grows_along_the_intersection_of_its_faces() {
    // The straight edge of the rim of the wide cylinder above the narrow one, by 3 around the wide one. The edge
    // between the cylinders ends at that rim with its data: it grows by 3 along the curve in which the cylinders
    // intersect, traced on beyond its data, as a new edge that only the wide side has.
    let mut world = World::new();
    let (body, [wide, _]) = crossed_halves(&mut world);
    let between = crossing(&world, body);
    let (before, t0, t1) = {
        let e = world.edge(between);
        (e.length(), e.t0(), e.t1())
    };
    let data = world.edge(between).curve().domain(t0 - 1.0, t1 + 1.0);
    let range = data.range.expect("the edge has data");
    assert!(
        near(range.lo(), t0) && near(range.hi(), t1) && data.end == Some(DomainLimit::EndOfData),
        "the data of the edge end with it: {data:?} against [{t0}, {t1}]"
    );
    let grown_by = 3.0;
    let face_area = |world: &World, f: FaceId| world.face(f).area().expect("converges");
    let old = face_area(&world, wide);
    extended(&mut world, body, &[CROSSED_RIMS[0]], grown_by);
    // The new edge: the only one of the rim that lies on both cylinders beyond the plane y = 0.
    let [r_wide, r_narrow] = CROSSED;
    let on_both =
        |p: Vec3| near(p.x * p.x + p.y * p.y, r_wide * r_wide) && near(p.y * p.y + p.z * p.z, r_narrow * r_narrow);
    let new: Vec<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| e.lanes().count() == 1 && e.middle().y < -1e-3 && on_both(e.middle()))
        .map(|e| e.id())
        .collect();
    assert_eq!(new.len(), 1, "one new edge along the curve of the cylinders");
    let piece = world.edge(new[0]);
    assert!(near(piece.length(), grown_by), "{}", piece.length());
    assert!(
        part_bounds(piece.t0(), piece.t1(), 9).all(|t| on_both(piece.curve().eval(t))),
        "the new edge lies on both cylinders along its whole length"
    );
    assert!(
        near(world.edge(between).length(), before),
        "the edge between the faces is as it was"
    );
    // What the wide side gains, on the cylinder unrolled about the old rim: the strip between the curve of the
    // cylinders, as far as it grew, and the top, and beyond the end of that curve the triangle below the top up to
    // the moved edge, which runs straight from that end to the place 3 around at the top.
    let steps = 1 << 16;
    let h = 1.0 / f64::from(steps);
    let (mut around, mut along, mut strip) = (0.0, 0.0, 0.0);
    while along < grown_by {
        let rise = (crossing_height(around + h) - crossing_height(around)) / h;
        strip += (CROSSED_TOP - crossing_height(around + h / 2.0)) * h;
        along += sqrt(1.0 + rise * rise) * h;
        around += h;
    }
    let triangle = (grown_by - around) * (CROSSED_TOP - crossing_height(around)) / 2.0;
    let gained = face_area(&world, wide) - old;
    assert!(
        (gained - (strip + triangle)).abs() < 1e-3,
        "{gained} against {}",
        strip + triangle
    );
}

#[test]
fn faces_extended_one_after_the_other_along_an_intersection_are_joined_by_it() {
    // First the rim of the wide cylinder by 3, then the rim of the narrow one by 3: the new edge along the curve of
    // the cylinders, which the wide side got alone, is then between both; at once the same.
    let mut world = World::new();
    let (body, _) = crossed_halves(&mut world);
    let between = crossing(&world, body);
    let before = world.edge(between).length();
    let mut at_once = world.clone();
    for rim in CROSSED_RIMS {
        extended(&mut world, body, &[rim], 3.0);
    }
    extended(&mut at_once, body, &CROSSED_RIMS, 3.0);
    for world in [&mut world, &mut at_once] {
        let lengths: Vec<f64> = {
            let edges = world.body(body).edges().filter(|e| e.lanes().count() == 2);
            edges.map(|e| e.length()).collect()
        };
        assert_eq!(lengths.len(), 2, "the edge and its new part: {lengths:?}");
        assert!(near(lengths.iter().sum::<f64>(), before + 3.0), "{lengths:?}");
        // Merged along the new boundaries, the two are one edge again.
        let all: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
        world.merge_faces_along(&all);
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        assert_eq!(counts(world, body).0, 1);
    }
    assert!(near(area(&world, body), area(&at_once, body)));
}

#[test]
fn a_face_that_follows_further_along_an_intersection_goes_on_beyond_the_boundary_of_the_first() {
    // The rim of the wide cylinder by 3, then the rim of the narrow one by 6, further than the curve of the cylinders
    // was traced for the first: the new edge of the first is between both, and 3 more of the curve are the rim of
    // the narrow side alone. All of it is one curve: merged, the edge between the faces is one edge again.
    let mut world = World::new();
    let (body, _) = crossed_halves(&mut world);
    let before = world.edge(crossing(&world, body)).length();
    extended(&mut world, body, &[CROSSED_RIMS[0]], 3.0);
    extended(&mut world, body, &[CROSSED_RIMS[1]], 6.0);
    let [r_wide, r_narrow] = CROSSED;
    let on_both =
        |p: Vec3| near(p.x * p.x + p.y * p.y, r_wide * r_wide) && near(p.y * p.y + p.z * p.z, r_narrow * r_narrow);
    // The edge between the faces, the piece of the first extension and the piece beyond it carry one curve.
    let pieces: Vec<EdgeId> = {
        let edges = world
            .body(body)
            .edges()
            .filter(|e| on_both(e.middle()) && !near(e.middle().y, 0.0));
        edges.map(|e| e.id()).collect()
    };
    assert_eq!(pieces.len(), 3, "the edge and two pieces beyond its end");
    let curve = world.edge(pieces[0]).curve().clone();
    assert!(
        pieces.iter().all(|&e| world.edge(e).curve() == &curve),
        "one curve for all pieces"
    );
    let all: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    world.merge_faces_along(&all);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check");
    let between = world.edge(crossing(&world, body));
    assert!(near(between.length(), before + 3.0), "{}", between.length());
    let beyond: Vec<f64> = {
        let rim = world.body(body).edges().filter(|e| e.lanes().count() == 1);
        rim.filter(|e| e.middle().y < -1e-3 && on_both(e.middle()))
            .map(|e| e.length())
            .collect()
    };
    assert!(beyond.len() == 1 && near(beyond[0], 3.0), "{beyond:?}");
}

/// The sheet of the top and the round of a rim ([`top_and_round`]) with the mantle below the round as a third face,
/// down to z = 0: the round between both of its supports. Returns the body, and the edge across the round at the end
/// of its range, with the middle of that edge.
fn top_round_and_mantle(world: &mut World) -> (BodyId, EdgeId, FaceId) {
    let (_, low) = top_and_round(world);
    let (u0, u1) = ROUND_RANGE;
    let round = world.edge(low).lanes().next().expect("the lane on the round").face();
    let (round_id, shell, body) = (round.id(), round.shell().id(), round.shell().body().id());
    let Surface::Blend(blend) = round.surface().clone() else {
        panic!("the round is a blend surface");
    };
    let (_, mantle_at_round, _) = blend.contact_pcurves(SupportSide::Left, u0, u1).expect("fits");
    let mantle = blend.definition().support_at(0).surface().clone();
    let [low0, low1] = world.edge(low).vertices().map(|v| v.id()).collect::<Vec<_>>()[..] else {
        panic!("the contact edge with the mantle has two ends");
    };
    let at = |u: f64, z: f64| Vec3::new(5.0 * cos(u), 5.0 * sin(u), z);
    let [foot0, foot1] = [u0, u1].map(|u| world.add_vertex(at(u, 0.0), None, None));
    let down = |u: f64| Curve::Line(Line::new(at(u, 2.0), -Vec3::Z));
    let side0 = world.add_edge(down(u0), 0.0, 2.0, Some(low0), Some(foot0), None, None);
    let side1 = world.add_edge(down(u1), 0.0, 2.0, Some(low1), Some(foot1), None, None);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let bottom = world.add_edge(
        Curve::Circle(Circle::new(frame, 5.0)),
        u0,
        u1,
        Some(foot0),
        Some(foot1),
        None,
        None,
    );
    // In the parameter plane of the mantle (the angle, the height): a ruling runs down, the bottom along the angle.
    let ruling = |u: f64| PCurve::Line2(Line2::new(Vec2::new(u, 2.0), Vec2::new(0.0, -1.0)));
    let lane = |edge: EdgeId, direction: Direction, pcurve: PCurve| LaneSpec {
        edge,
        direction,
        pcurve,
    };
    // Counterclockwise seen from outside: back along the round, down, along the bottom, up.
    let lanes = vec![
        lane(low, Direction::Against, mantle_at_round),
        lane(side0, Direction::Along, ruling(u0)),
        lane(
            bottom,
            Direction::Along,
            PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
        ),
        lane(side1, Direction::Against, ruling(u1)),
    ];
    world.add_face(
        shell,
        mantle,
        Facing::Outward,
        name(Token::Face, 3),
        None,
        vec![LoopSpec { lanes }],
    );
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the sheet of three faces");
    let across = world
        .face(round_id)
        .lanes()
        .map(|l| l.edge())
        .find(|e| e.lanes().count() == 1 && e.vertices().any(|v| v.id() == low1))
        .expect("the edge across the round at its end")
        .id();
    (body, across, round_id)
}

/// The round of [`top_and_round`] alone, cut across in its middle: two faces of one radian each around the axis on one
/// blend surface, with a quarter of a circle of radius 1 between them. Returns the body, that edge, and the second face
/// with its edge along the top, which that one follows in the loop of the face.
fn round_in_halves(world: &mut World) -> (BodyId, EdgeId, FaceId, EdgeId) {
    let mut whole = World::new();
    let (_, low) = top_and_round(&mut whole);
    let round = whole.edge(low).lanes().next().expect("the lane on the round").face();
    let surface = round.surface().clone();
    let Surface::Blend(blend) = &surface else {
        panic!("the round is a blend surface");
    };
    let (u0, u1) = ROUND_RANGE;
    let [at_top, at_mantle] =
        [SupportSide::Right, SupportSide::Left].map(|side| blend.contact_pcurves(side, u0, u1).expect("fits").0);
    let on_round = |pcurve: &PCurve| Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), pcurve.clone())));
    let places = [u0, 0.5 * (u0 + u1), u1];
    let [tops, lows] = [&at_top, &at_mantle].map(|rim| {
        let curve = on_round(rim);
        places.map(|u| world.add_vertex(curve.eval(u), None, None))
    });
    let [along_top, along_mantle] = [(&at_top, tops), (&at_mantle, lows)].map(|(rim, ends)| {
        [0, 1].map(|k| {
            let (from, to) = (Some(ends[k]), Some(ends[k + 1]));
            world.add_edge(on_round(rim), places[k], places[k + 1], from, to, None, None)
        })
    });
    // From the top to the mantle, in the length along the parameter plane.
    let across = [0, 1, 2].map(|k| {
        let way = at_mantle.eval(places[k]) - at_top.eval(places[k]);
        let line = Line2::new(at_top.eval(places[k]), way.normalized().expect("a band of a width"));
        let pcurve = PCurve::Line2(line);
        let (from, to) = (Some(tops[k]), Some(lows[k]));
        let edge = world.add_edge(on_round(&pcurve), 0.0, way.length(), from, to, None, None);
        (edge, pcurve)
    });
    let body = world.add_body(BodyKind::Sheet, name(Token::Body, 1));
    let shell = world.add_shell(body);
    let faces = [0, 1].map(|k| {
        let lane = |(edge, pcurve): (EdgeId, &PCurve), direction: Direction| LaneSpec {
            edge,
            direction,
            pcurve: pcurve.clone(),
        };
        let [start, end] = [k, k + 1].map(|k| (across[k].0, &across[k].1));
        let lanes = vec![
            lane((along_top[k], &at_top), Direction::Against),
            lane(start, Direction::Along),
            lane((along_mantle[k], &at_mantle), Direction::Along),
            lane(end, Direction::Against),
        ];
        let name = name(Token::Face, k as u32 + 1);
        let loops = vec![LoopSpec { lanes }];
        world.add_face(shell, surface.clone(), round.facing(), name, None, loops)
    });
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the round in two faces");
    (body, across[1].0, faces[1], along_top[1])
}

#[test]
fn an_edge_on_a_closed_curve_grows_by_less_than_the_rest_of_its_turn() {
    // The edge along the top moves over the tube of the round, and the quarter of a circle between the two faces grows
    // around the tube by the distance: after another 3π/2 = 4.71 it comes to its own other end.
    let mut world = World::new();
    let (body, between, face, top) = round_in_halves(&mut world);
    assert!(near(world.edge(between).length(), FRAC_PI_2));
    let failures = [
        (4.72, ExtendError::CrossesItself(face)),
        (1e6, ExtendError::CrossesItself(face)),
        (1e9, ExtendError::EdgeEnds(between)),
    ];
    for (distance, failure) in failures {
        let failed = world
            .extend_edges(&[top], distance)
            .expect_err("more than the rest of the turn");
        assert_eq!(failed, failure, "by {distance}");
    }
    // By 1 the tube is covered over an angle of 1 from its top inwards, at the radius 4 − sin φ around the axis.
    let before = area(&world, body);
    world.extend_edges(&[top], 1.0).expect("less than the rest of the turn");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![]);
    let grown = area(&world, body) - before;
    assert!(near(grown, 3.0 + cos(1.0)), "{grown}");
}

/// The window of the data of the blend surface of a face.
fn data_of(world: &World, face: FaceId) -> (f64, f64) {
    let Surface::Blend(blend) = world.face(face).surface() else {
        panic!("a blend surface");
    };
    blend.data_range()
}

#[test]
fn a_round_grows_beyond_the_data_of_its_blend_on_the_surface_over_a_larger_window() {
    // The round of radius 1 of the rim of radius 5 at the height 3, over two radians, between its top and its mantle:
    // its end moves by 3, less than the 3.51 = π/2 · √5 after which the geodesics along the mantle side of the round,
    // where its Gaussian curvature is 1/5, have run together. The contact curves grow by that length along themselves,
    // the one with the top (radius 4) by 0.75 radians, the one with the mantle (radius 5) by 0.6. The blend surface
    // has data over its edge only; the face gets it over the window its growth needs, and the contact curves the
    // pieces over it.
    let mut world = World::new();
    let (body, across, round) = top_round_and_mantle(&mut world);
    let (_, u1) = ROUND_RANGE;
    let before = data_of(&world, round);
    assert!(near(before.1, u1), "the data end with the edge: {before:?}");
    let area_before = area(&world, body);
    world.extend_edges(&[across], 3.0).expect("the blend goes on");
    name_all(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![]);
    let after = data_of(&world, round);
    assert!(after.1 >= u1 + 0.75, "the data reach the new end: {after:?}");
    // The new ends of the contact curves: on the circle of radius 4 at the height 3, and of radius 5 at the height 2.
    let reached = |point: Vec3| {
        world
            .body(body)
            .vertices()
            .any(|v| v.point().dist(point) < 2.0 * FIT_ACCURACY + LINEAR_RESOLUTION)
    };
    assert!(reached(on_top(4.0, u1 + 3.0 / 4.0)), "the contact with the top");
    let with_mantle = u1 + 3.0 / 5.0;
    assert!(
        reached(Vec3::new(5.0 * cos(with_mantle), 5.0 * sin(with_mantle), 2.0)),
        "the contact with the mantle"
    );
    // The round is a quarter of a torus about z (the centres at the radius 4, the cross section of radius 1 from the
    // top outwards to the mantle): per radian around the axis its area is 4 · π/2 + 1. It grew by between 0.6 and
    // 0.75 radians of that.
    let per_radian = 4.0 * FRAC_PI_2 + 1.0;
    let grown = area(&world, body) - area_before;
    assert!(
        0.6 * per_radian < grown && grown < 0.75 * per_radian,
        "{grown} of {per_radian} per radian"
    );
}

/// Asserts that `edge` runs on by `by` on a curve that keeps to both of its faces and has the length of the edge and
/// of what it runs on by.
fn runs_on(world: &World, edge: EdgeId, by: [f64; 2]) -> RunOn {
    let edge = world.edge(edge);
    let on = run_on(edge, by).expect("the edge runs on");
    let length = on.curve.length(on.ends[0], on.ends[1]).expect("converges");
    assert!(near(length, edge.length() + by[0] + by[1]), "{length} for {by:?}");
    for (end, (stays, own)) in by.iter().zip([edge.t0(), edge.t1()]).enumerate() {
        assert!((on.ends[end] == own) == (*stays == 0.0), "{:?} for {by:?}", on.ends);
    }
    assert!(!exceeds_local_tolerance(on.deviation), "{}", on.deviation);
    for (lane, pcurve) in edge.lanes().zip(&on.pcurves) {
        let surface = lane.face().surface();
        let larger = surface.with_data_over(pcurve.bounding_box(on.ends[0], on.ends[1]));
        let surface = larger.as_ref().unwrap_or(surface);
        for t in part_bounds(on.ends[0], on.ends[1], 16) {
            let uv = pcurve.eval(t);
            let off = surface.eval(uv.x, uv.y).dist(on.curve.eval(t));
            assert!(off <= on.deviation + 1e-9, "{off} at {t}");
        }
    }
    on
}

#[test]
fn an_edge_between_two_faces_runs_on_along_both_by_the_length_asked_at_each_end() {
    // Between two planes.
    let mut world = World::new();
    let (body, _) = two_sides(&mut world);
    let between = edge_near(&world, body, Vec3::new(20.0, 0.0, 15.0));
    let on = runs_on(&world, between, [2.0, 3.0]);
    let mut ends = on.ends.map(|t| on.curve.eval(t));
    ends.sort_by(|a, b| a.z.total_cmp(&b.z));
    let first = world.edge(between).point(world.edge(between).t0()).z;
    let wanted = if near(first, 0.0) { [-2.0, 33.0] } else { [-3.0, 32.0] };
    assert!(ends[0].coincides(Vec3::new(20.0, 0.0, wanted[0]), 1e-9));
    assert!(ends[1].coincides(Vec3::new(20.0, 0.0, wanted[1]), 1e-9));
    runs_on(&world, between, [0.0, 3.0]);
    runs_on(&world, between, [2.0, 0.0]);
    // Between a plane and a blend surface whose data end with the edge.
    let mut world = World::new();
    let (body, _, _) = top_round_and_mantle(&mut world);
    let (u0, u1) = ROUND_RANGE;
    let with_top = edge_near(&world, body, on_top(4.0, 0.5 * (u0 + u1)));
    runs_on(&world, with_top, [1.0, 2.0]);
    // Around the tube of a round, up to three quarters of a turn.
    let mut world = World::new();
    let (_, between, ..) = round_in_halves(&mut world);
    runs_on(&world, between, [1.0, 2.0]);
    for by in [[0.0, 4.72], [1e5, 0.0]] {
        let failed = run_on(world.edge(between), by).expect_err("more than the rest of the turn");
        assert!(matches!(failed, ExtendError::CrossesItself(_)), "{failed:?} for {by:?}");
    }
}

#[test]
fn an_edge_on_a_closed_curve_runs_around_up_to_its_own_other_end() {
    let mut world = World::new();
    let (_, between, ..) = round_in_halves(&mut world);
    let edge = world.edge(between);
    for end in 0..2 {
        let on = run_around(edge, end).expect("the curve is closed");
        let own = [edge.t0(), edge.t1()];
        assert_eq!(on.ends[1 - end], own[1 - end], "the other end stays");
        let length = on.curve.length(on.ends[0], on.ends[1]).expect("converges");
        assert!(near(length, TAU), "a whole turn around the tube of radius 1: {length}");
        assert!(on.curve.eval(on.ends[0]).coincides(on.curve.eval(on.ends[1]), 1e-9));
        assert!(!exceeds_local_tolerance(on.deviation), "{}", on.deviation);
    }
    // A straight edge comes around nowhere.
    let mut world = World::new();
    let (body, _) = two_sides(&mut world);
    let straight = edge_near(&world, body, Vec3::new(20.0, 0.0, 15.0));
    let failed = run_around(world.edge(straight), 1).expect_err("a line is not closed");
    assert_eq!(failed, ExtendError::EdgeEnds(straight));
}

#[test]
fn an_edge_runs_on_beyond_its_data_but_not_beyond_the_limit_of_its_curve() {
    // The edge between two crossing cylinders ends with its data, which the intersection of the two carries on; where
    // its curve would fold there it stays.
    let mut world = World::new();
    let (body, _) = crossed_halves(&mut world);
    let between = crossing(&world, body);
    runs_on(&world, between, [2.0, 3.0]);
    let Curve::Nurbs(data) = world.edge(between).curve().clone() else {
        panic!("two cylinders that cross askew meet in a curve without a closed form");
    };
    let folds = Arc::unwrap_or_clone(data).bounded([DomainLimit::Folds; 2]);
    world.edge_mut(between).set_curve(Curve::Nurbs(Arc::new(folds)));
    let failed = run_on(world.edge(between), [2.0, 3.0]).expect_err("the curve ends");
    assert_eq!(failed, ExtendError::EdgeEnds(between));
}

#[test]
fn a_round_that_cannot_grow_leaves_its_face_with_the_surface_it_had() {
    // By 30 the contact curve with the top would run 7.5 radians on, more than once around the rim: the operation
    // fails, and the face of the round has the data it had, whatever was computed on the way.
    let mut world = World::new();
    let (body, across, round) = top_round_and_mantle(&mut world);
    let before = data_of(&world, round);
    let edges = world.body(body).edges().count();
    assert!(world.extend_edges(&[across], 30.0).is_err());
    assert_eq!(data_of(&world, round), before);
    assert_eq!(world.body(body).edges().count(), edges);
    assert_eq!(world.deep_check(Some(body)), vec![]);
}
