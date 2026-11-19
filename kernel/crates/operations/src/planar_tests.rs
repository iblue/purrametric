//! Tests of planar faces from curves: chains given in any order and direction, loops inside and beside each other,
//! loops known as such, the plane through the edges of a body and the side the face turns to, curves without a closed
//! form in the plane, tolerances at the ends, and the failures.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{Circle, Curve, CurveEval, Cylinder, Frame, Line, Line2, PCurve, Plane, Surface, SurfaceCurve};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, Direction, EdgeId, FaceId, World};

use crate::boolean_tests::{block, name_all};
use crate::prelude::*;
use crate::tests::{circle, rectangle};
use crate::{BoundaryCurve, PlanarCell, PlanarError, PlanarSide};

fn named(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

/// The names a feature would give: the sheet, the face after the sources of its outer contour, an edge after its
/// source.
fn cell(cell: PlanarCell<'_>) -> Name {
    let feature = named(Token::Fill, 1);
    match cell {
        PlanarCell::Body => Name::created(feature, Token::Body, Vec::new()),
        PlanarCell::Face(sources) => Name::created(feature, Token::Face, sources.to_vec()),
        PlanarCell::Edge(source) => Name::created(feature, Token::Copy, vec![source.clone()]),
    }
}

/// The line from `a` to `b` as a loose curve named `Line n`, exact.
fn line(a: Vec3, b: Vec3, n: u32) -> BoundaryCurve {
    let d = b - a;
    BoundaryCurve {
        curve: Curve::Line(Line::new(a, d * (1.0 / d.length()))),
        t0: 0.0,
        t1: d.length(),
        tol: LINEAR_RESOLUTION,
        source: named(Token::Line, n),
    }
}

/// The sides of the polygon through `corners` (x, y) at the height `z`, in order, named `Line first`, `Line first +
/// 1`, …
fn polygon(corners: &[(f64, f64)], z: f64, first: u32) -> Vec<BoundaryCurve> {
    let points: Vec<Vec3> = corners.iter().map(|&(x, y)| Vec3::new(x, y, z)).collect();
    let n = points.len();
    (0..n)
        .map(|i| line(points[i], points[(i + 1) % n], first + i as u32))
        .collect()
}

/// The whole circle about (x, y) at the height `z` as a loose curve named `Circle n`.
fn round(x: f64, y: f64, z: f64, r: f64, n: u32) -> BoundaryCurve {
    let frame = Frame::new(Vec3::new(x, y, z), Vec3::Z, Vec3::X).expect("not parallel");
    BoundaryCurve {
        curve: Curve::Circle(Circle::new(frame, r)),
        t0: 0.0,
        t1: TAU,
        tol: LINEAR_RESOLUTION,
        source: named(Token::Circle, n),
    }
}

/// The plane z = `z` facing +z.
fn level(z: f64) -> PlanarSide {
    let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    PlanarSide::Plane(Plane::new(frame))
}

/// Names the vertices of `world` after the faces around them, as a feature does at its end; the edges keep the names
/// the operation gave them.
fn name_vertices(world: &mut World) {
    let vertices: Vec<pm_topology::VertexId> = world.vertices().iter().map(|(v, _)| v).collect();
    for v in vertices {
        let around: Vec<Name> = world
            .vertex(v)
            .edges()
            .flat_map(|e| e.lanes().map(|l| l.face().name().clone()).collect::<Vec<_>>())
            .collect();
        world.vertex_mut(v).set_name(Name::vertex(around));
    }
}

/// The planar faces of `curves` on `side`, checked: every sheet has one face and passes the full check.
fn faces(world: &mut World, side: PlanarSide, curves: &[BoundaryCurve]) -> Vec<BodyId> {
    let sheets = world
        .planar_faces(side, &[], curves, cell)
        .expect("the curves bound faces");
    name_vertices(world);
    for &sheet in &sheets {
        assert_eq!(world.body(sheet).faces().count(), 1, "a sheet of one face");
        assert_eq!(world.deep_check(Some(sheet)), vec![], "the full check");
    }
    sheets
}

fn area(world: &World, body: BodyId) -> f64 {
    world.body(body).area(1e-9).expect("converges")
}

fn face_of(world: &World, body: BodyId) -> FaceId {
    world.body(body).faces().next().expect("a face").id()
}

fn normal_of(world: &World, body: BodyId) -> Vec3 {
    let face = world.face(face_of(world, body));
    face.normal(face.inner_point())
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

const RECTANGLE: [(f64, f64); 4] = [(0.0, 0.0), (40.0, 0.0), (40.0, 20.0), (0.0, 20.0)];

#[test]
fn a_closed_chain_given_in_any_order_and_direction_bounds_one_face() {
    // The sides of a rectangle of 40 by 20 at the height 5: shuffled, and two of them run the other way.
    let mut sides = polygon(&RECTANGLE, 5.0, 1);
    sides.swap(0, 2);
    sides.swap(1, 3);
    for side in sides.iter_mut().take(2) {
        // The same range of the same line, from its other end.
        let (from, to) = (side.curve.eval(side.t0), side.curve.eval(side.t1));
        *side = BoundaryCurve {
            source: side.source.clone(),
            ..line(to, from, 0)
        };
    }
    let mut world = World::new();
    let sheets = faces(&mut world, level(5.0), &sides);
    assert_eq!(sheets.len(), 1);
    assert!(near(area(&world, sheets[0]), 800.0));
    assert!(normal_of(&world, sheets[0]).coincides(Vec3::Z, 1e-12));
    let body = world.body(sheets[0]);
    assert_eq!((body.edges().count(), body.vertices().count()), (4, 4));
    // The face is named after the sources of its contour, each edge after its own.
    let sources: Vec<Name> = (1..=4).map(|n| named(Token::Line, n)).collect();
    assert_eq!(
        *world.face(face_of(&world, sheets[0])).name(),
        cell(PlanarCell::Face(&sources))
    );
    for source in &sources {
        let copy = cell(PlanarCell::Edge(source));
        assert!(
            body.edges().any(|e| e.name() == Some(&copy)),
            "an edge after {source:?}"
        );
    }
    // Seen from the other side the same curves bound the same face, facing the other way.
    let down = PlanarSide::Plane(Plane::new(
        Frame::new(Vec3::new(0.0, 0.0, 5.0), -Vec3::Z, Vec3::X).expect("not parallel"),
    ));
    let mut world = World::new();
    let sheets = faces(&mut world, down, &sides);
    assert!(near(area(&world, sheets[0]), 800.0));
    assert!(normal_of(&world, sheets[0]).coincides(-Vec3::Z, 1e-12));
}

#[test]
fn a_chain_inside_another_is_its_hole_and_a_chain_inside_the_hole_a_face_again() {
    // A rectangle, a circle of radius 6 inside it and a square of side 4 inside the circle.
    let mut curves = polygon(&RECTANGLE, 0.0, 1);
    curves.push(round(20.0, 10.0, 0.0, 6.0, 1));
    curves.extend(polygon(&[(18.0, 8.0), (22.0, 8.0), (22.0, 12.0), (18.0, 12.0)], 0.0, 5));
    let mut world = World::new();
    let sheets = faces(&mut world, level(0.0), &curves);
    assert_eq!(sheets.len(), 2, "the rectangle with its hole, and the square");
    assert!(
        near(area(&world, sheets[0]), 800.0 - 36.0 * PI),
        "{}",
        area(&world, sheets[0])
    );
    assert!(near(area(&world, sheets[1]), 16.0));
    assert_eq!(world.face(face_of(&world, sheets[0])).loops().count(), 2);
    assert_eq!(world.face(face_of(&world, sheets[1])).loops().count(), 1);
    assert!(sheets.iter().all(|&s| normal_of(&world, s).coincides(Vec3::Z, 1e-12)));
    // The face with the hole is named after its outer contour alone.
    let outer: Vec<Name> = (1..=4).map(|n| named(Token::Line, n)).collect();
    assert_eq!(
        *world.face(face_of(&world, sheets[0])).name(),
        cell(PlanarCell::Face(&outer))
    );
}

#[test]
fn chains_beside_each_other_are_a_sheet_each() {
    let mut curves = polygon(&RECTANGLE, 0.0, 1);
    curves.extend(polygon(&[(60.0, 0.0), (80.0, 0.0), (80.0, 20.0), (60.0, 20.0)], 0.0, 5));
    curves.push(round(100.0, 10.0, 0.0, 5.0, 1));
    let mut world = World::new();
    let sheets = faces(&mut world, level(0.0), &curves);
    let areas: Vec<f64> = sheets.iter().map(|&s| area(&world, s)).collect();
    assert_eq!(areas.len(), 3);
    assert!(
        near(areas[0], 800.0) && near(areas[1], 400.0) && near(areas[2], 25.0 * PI),
        "{areas:?}"
    );
    // A whole circle is a ring: one edge without a vertex.
    let disc = world.body(sheets[2]);
    assert_eq!((disc.edges().count(), disc.vertices().count()), (1, 0));
}

#[test]
fn loops_known_as_such_bound_faces_with_the_corners_they_bring() {
    // The loop of a rectangle of 30 by 20 and a circle in it, both counterclockwise as a sketch gives its regions:
    // the circle is turned into a hole.
    let hole = circle(Vec3::new(10.0, 10.0, 0.0), 4.0, Direction::Along);
    let mut world = World::new();
    let sheets = world
        .planar_faces(level(0.0), &[rectangle(30.0, 20.0), hole], &[], cell)
        .expect("the loops bound a face");
    name_vertices(&mut world);
    assert_eq!(sheets.len(), 1);
    assert_eq!(world.deep_check(Some(sheets[0])), vec![], "the full check");
    assert!(near(area(&world, sheets[0]), 600.0 - 16.0 * PI));
    // A loose curve around both makes the rectangle a hole of a larger face and the circle a face of its own.
    let around = polygon(&[(-5.0, -5.0), (35.0, -5.0), (35.0, 25.0), (-5.0, 25.0)], 0.0, 11);
    let hole = circle(Vec3::new(10.0, 10.0, 0.0), 4.0, Direction::Along);
    let mut world = World::new();
    let sheets = world
        .planar_faces(level(0.0), &[rectangle(30.0, 20.0), hole], &around, cell)
        .expect("the loops and the chain bound faces");
    let mut areas: Vec<f64> = sheets.iter().map(|&s| area(&world, s)).collect();
    areas.sort_by(f64::total_cmp);
    assert_eq!(areas.len(), 2);
    assert!(
        near(areas[0], 16.0 * PI) && near(areas[1], 40.0 * 30.0 - 600.0),
        "{areas:?}"
    );
}

/// The box over [0, 20] × [0, 10] × [0, 30] without its top, as a sheet, and the four edges of its rim.
fn open_box(world: &mut World) -> (BodyId, Vec<EdgeId>) {
    let body = block(world, 1, Vec3::ZERO, Vec3::new(20.0, 10.0, 30.0));
    let top: Vec<FaceId> = world
        .body(body)
        .faces()
        .filter(|f| f.normal(f.inner_point()).coincides(Vec3::Z, 1e-9))
        .map(|f| f.id())
        .collect();
    assert_eq!(world.delete_faces(&top), vec![body]);
    name_all(world);
    let rim = world
        .body(body)
        .edges()
        .filter(|e| e.lanes().count() == 1)
        .map(|e| e.id())
        .collect();
    (body, rim)
}

/// The edge `edge` of `world` as a loose curve: its curve over its range, with its tolerance and its name.
fn of_edge(world: &World, edge: EdgeId) -> BoundaryCurve {
    let e = world.edge(edge);
    BoundaryCurve {
        curve: e.curve().clone(),
        t0: e.t0(),
        t1: e.t1(),
        tol: e.tolerance(),
        source: e.name().cloned().expect("named"),
    }
}

#[test]
fn the_plane_through_the_edges_of_a_rim_is_found_and_the_face_continues_the_face_of_a_lane() {
    let mut world = World::new();
    let (_, rim) = open_box(&mut world);
    assert_eq!(rim.len(), 4);
    let curves: Vec<BoundaryCurve> = rim.iter().map(|&e| of_edge(&world, e)).collect();
    let lane = world.edge(rim[0]).lanes().next().expect("a lane").direction();
    // Against the lane of the wall at the first edge: the lid faces up, as the top the box lost did.
    let sheets = faces(
        &mut world,
        PlanarSide::Against {
            curve: 0,
            direction: lane,
        },
        &curves,
    );
    assert_eq!(sheets.len(), 1);
    assert!(near(area(&world, sheets[0]), 200.0));
    assert!(normal_of(&world, sheets[0]).coincides(Vec3::Z, 1e-9));
    // Its edges copy the edges of the rim, each under a name of its own.
    for curve in &curves {
        let copy = cell(PlanarCell::Edge(&curve.source));
        assert!(world.body(sheets[0]).edges().any(|e| e.name() == Some(&copy)));
    }
    // With the lane, it faces into the box.
    let with = match lane {
        Direction::Along => Direction::Against,
        Direction::Against => Direction::Along,
    };
    let mut world = World::new();
    let (_, rim) = open_box(&mut world);
    let curves: Vec<BoundaryCurve> = rim.iter().map(|&e| of_edge(&world, e)).collect();
    let sheets = faces(
        &mut world,
        PlanarSide::Against {
            curve: 0,
            direction: with,
        },
        &curves,
    );
    assert!(normal_of(&world, sheets[0]).coincides(-Vec3::Z, 1e-9));
}

#[test]
fn a_curve_without_a_closed_form_in_the_plane_gets_a_fitted_curve_there() {
    // The circle at the height 7 of a cylinder of radius 5, as a curve on the cylinder: it lies in the plane z = 7,
    // which its type does not tell.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let cylinder = Surface::Cylinder(Cylinder::new(frame, 5.0));
    let on_cylinder = PCurve::Line2(Line2::new(Vec2::new(0.0, 7.0), Vec2::new(1.0, 0.0)));
    let rim = BoundaryCurve {
        curve: Curve::Surface(Arc::new(SurfaceCurve::new(cylinder, on_cylinder))),
        t0: 0.0,
        t1: TAU,
        tol: LINEAR_RESOLUTION,
        source: named(Token::Circle, 1),
    };
    let mut world = World::new();
    let sheets = faces(&mut world, level(7.0), &[rim]);
    assert_eq!(sheets.len(), 1);
    assert!(
        (area(&world, sheets[0]) - 25.0 * PI).abs() < 1e-6,
        "{}",
        area(&world, sheets[0])
    );
}

#[test]
fn ends_join_within_the_tolerances_of_their_curves_and_the_vertex_holds_the_gap() {
    // A rectangle whose last side starts 4·10⁻⁵ beside the end of the side before it.
    let gap = 4.0 * LINEAR_RESOLUTION;
    let sides = |tol: f64| {
        let mut sides = polygon(&RECTANGLE, 0.0, 1);
        sides[3] = BoundaryCurve {
            source: named(Token::Line, 4),
            ..line(Vec3::new(gap, 20.0, 0.0), Vec3::new(0.0, 0.0, 0.0), 0)
        };
        for side in &mut sides {
            side.tol = tol;
        }
        sides
    };
    // With curves that are exact, the ends are apart.
    let mut world = World::new();
    let apart = world.planar_faces(level(0.0), &[], &sides(LINEAR_RESOLUTION), cell);
    assert!(matches!(apart, Err(PlanarError::NotClosed(_))), "{apart:?}");
    assert_eq!(world.bodies().live(), 0, "nothing is built after an error");
    // With curves of that tolerance they are one corner, whose vertex holds the gap.
    let mut world = World::new();
    let sheets = faces(&mut world, level(0.0), &sides(gap));
    assert_eq!(sheets.len(), 1);
    let widest = world
        .body(sheets[0])
        .vertices()
        .map(|v| v.tolerance())
        .fold(0.0, f64::max);
    assert!(widest >= gap && widest < 2.0 * gap, "{widest}");
}

#[test]
fn an_open_chain_more_than_two_curves_at_a_point_and_crossing_curves_fail() {
    let mut world = World::new();
    let mut fails = |curves: &[BoundaryCurve]| {
        let result = world.planar_faces(level(0.0), &[], curves, cell);
        assert_eq!(world.bodies().live(), 0, "nothing is built after an error");
        result.expect_err("the curves bound no faces")
    };
    // Three sides of a rectangle: the first of them has a loose end.
    let open = &polygon(&RECTANGLE, 0.0, 1)[..3];
    assert_eq!(fails(open), PlanarError::NotClosed(named(Token::Line, 1)));
    // A rectangle and its diagonal: three curves at a corner.
    let mut branched = polygon(&RECTANGLE, 0.0, 1);
    branched.push(line(Vec3::ZERO, Vec3::new(40.0, 20.0, 0.0), 5));
    let at_corner = vec![named(Token::Line, 1), named(Token::Line, 4), named(Token::Line, 5)];
    assert_eq!(fails(&branched), PlanarError::NotAChain(at_corner));
    // Two rectangles across each other.
    let mut crossed = polygon(&RECTANGLE, 0.0, 1);
    crossed.extend(polygon(
        &[(30.0, 10.0), (60.0, 10.0), (60.0, 30.0), (30.0, 30.0)],
        0.0,
        5,
    ));
    assert!(matches!(fails(&crossed), PlanarError::Crosses(..)));
    // A chain that crosses itself: a bow tie.
    let bow = polygon(&[(0.0, 0.0), (40.0, 20.0), (40.0, 0.0), (0.0, 20.0)], 0.0, 1);
    assert_eq!(
        fails(&bow),
        PlanarError::Crosses(named(Token::Line, 1), named(Token::Line, 3))
    );
    // A circle that touches a side of the rectangle from inside.
    let mut touching = polygon(&RECTANGLE, 0.0, 1);
    touching.push(round(20.0, 5.0, 0.0, 5.0, 1));
    assert_eq!(
        fails(&touching),
        PlanarError::Crosses(named(Token::Line, 1), named(Token::Circle, 1))
    );
}

#[test]
fn curves_off_the_plane_or_on_one_line_fail() {
    let mut world = World::new();
    // A rectangle at the height 6 against the plane z = 5.
    let lifted = polygon(&RECTANGLE, 6.0, 1);
    let off = world.planar_faces(level(5.0), &[], &lifted, cell);
    assert_eq!(off, Err(PlanarError::NotPlanar(Some(named(Token::Line, 1)))));
    // A closed chain of four lines with one corner lifted lies in no plane; the plane through three of its corners
    // misses a line to the fourth.
    let corners = [
        Vec3::ZERO,
        Vec3::new(40.0, 0.0, 0.0),
        Vec3::new(40.0, 20.0, 3.0),
        Vec3::new(0.0, 20.0, 0.0),
    ];
    let twisted: Vec<BoundaryCurve> = (0..4)
        .map(|i| line(corners[i], corners[(i + 1) % 4], i as u32 + 1))
        .collect();
    let against = PlanarSide::Against {
        curve: 0,
        direction: Direction::Along,
    };
    let result = world.planar_faces(against, &[], &twisted, cell);
    assert!(matches!(result, Err(PlanarError::NotPlanar(Some(_)))), "{result:?}");
    // A line there and back spans no plane.
    let there = line(Vec3::ZERO, Vec3::new(40.0, 0.0, 0.0), 1);
    let back = line(Vec3::new(40.0, 0.0, 0.0), Vec3::ZERO, 2);
    assert_eq!(
        world.planar_faces(against, &[], &[there, back], cell),
        Err(PlanarError::NotPlanar(None))
    );
    assert_eq!(world.bodies().live(), 0, "nothing is built after an error");
}
