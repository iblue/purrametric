//! Tests of planar faces from curves: chains given in any order and direction, loops inside and beside each other,
//! loops known as such, the plane through the curves and who tells the side the face turns to (a known plane, a lane,
//! the curves alone), curves without a closed form in the plane, tolerances at the ends, and the failures.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{
    Circle, Curve, CurveEval, Cylinder, Frame, KnotVector, Line, Line2, NurbsCurve, NurbsSurface, PCurve, Plane,
    Surface, SurfaceCurve,
};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Vec2, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, Direction, EdgeId, FaceId, World};

use crate::boolean_tests::{block, name_all};
use crate::planar::{CurveSpan, SpanJoint, first_meeting};
use crate::prelude::*;
use crate::tests::{circle, rectangle};
use crate::{AgainstCurve, BesideEnd, BoundaryCurve, OpenEnd, PlanarCell, PlanarError, PlanarSide};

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

/// The plane through `origin` facing along `normal`.
fn plane(origin: Vec3, normal: Vec3) -> Plane {
    let x = if normal.cross(Vec3::X).length() > 0.5 {
        Vec3::X
    } else {
        Vec3::Y
    };
    Plane::new(Frame::new(origin, normal, x).expect("not parallel"))
}

/// The known plane z = `z` facing +z.
fn level(z: f64) -> PlanarSide {
    PlanarSide {
        planes: vec![plane(Vec3::new(0.0, 0.0, z), Vec3::Z)],
        against: None,
    }
}

/// The side told by the loop through the loose curve `curve` running against `direction` along it.
fn against(curve: usize, direction: Direction) -> PlanarSide {
    PlanarSide {
        planes: Vec::new(),
        against: Some(AgainstCurve { curve, direction }),
    }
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
fn a_flat_edge_of_a_curved_net_bounds_a_planar_face_with_lines() {
    // The Edge of a rebuilt Face is the row y = 0 of its net, an arc in that plane, as a curve on the net, which rises
    // out of the plane. Three lines close it at the tolerance of the Edge, the linear resolution.
    let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("a parabola"));
    let points = [(0.0, 0.0), (20.0, 12.0), (40.0, 0.0)]
        .into_iter()
        .flat_map(|(x, z)| [(0.0, 0.0), (4.0, 1.0), (8.0, 4.0)].map(|(y, up)| Vec3::new(x, y, z + up)))
        .collect();
    let net = NurbsSurface::new(knots.clone(), knots, points, vec![1.0; 9]).expect("a net");
    let row = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
    let edge = BoundaryCurve {
        curve: Curve::Surface(Arc::new(SurfaceCurve::new(Surface::Nurbs(Arc::new(net)), row))),
        t0: 0.0,
        t1: 1.0,
        tol: LINEAR_RESOLUTION,
        source: named(Token::Line, 1),
    };
    let corner = |x: f64, z: f64| Vec3::new(x, 0.0, z);
    let curves = [
        edge,
        line(corner(40.0, 0.0), corner(40.0, 30.0), 1),
        line(corner(40.0, 30.0), corner(0.0, 30.0), 2),
        line(corner(0.0, 30.0), corner(0.0, 0.0), 3),
    ];
    let mut world = World::new();
    let sheets = faces(&mut world, PlanarSide::default(), &curves);
    assert_eq!(sheets.len(), 1);
    // 40 · 30 less the area below the arc, two thirds of its width times its height of 6.
    assert!((area(&world, sheets[0]) - (1200.0 - 160.0)).abs() < 1e-3);
}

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
    let down = PlanarSide {
        planes: vec![plane(Vec3::new(0.0, 0.0, 5.0), -Vec3::Z)],
        against: None,
    };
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
    let sheets = faces(&mut world, against(0, lane), &curves);
    assert_eq!(sheets.len(), 1);
    assert!(near(area(&world, sheets[0]), 200.0));
    assert!(normal_of(&world, sheets[0]).coincides(Vec3::Z, 1e-9));
    // Its edges copy the edges of the rim, each under a name of its own.
    for curve in &curves {
        let copy = cell(PlanarCell::Edge(&curve.source));
        assert!(world.body(sheets[0]).edges().any(|e| e.name() == Some(&copy)));
    }
    // With the lane, it faces into the box.
    let with = lane.reversed();
    let mut world = World::new();
    let (_, rim) = open_box(&mut world);
    let curves: Vec<BoundaryCurve> = rim.iter().map(|&e| of_edge(&world, e)).collect();
    let sheets = faces(&mut world, against(0, with), &curves);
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
    // Three sides of a rectangle: the first of them has a loose end, as far from the third as the missing side is long.
    let open = &polygon(&RECTANGLE, 0.0, 1)[..3];
    let (start, end) = (open[0].curve.eval(open[0].t0), open[2].curve.eval(open[2].t1));
    let missing = OpenEnd {
        source: named(Token::Line, 1),
        at: start,
        beside: BesideEnd::Apart {
            source: named(Token::Line, 3),
            distance: start.dist(end),
        },
    };
    assert_eq!(fails(open), PlanarError::NotClosed(Box::new(missing)));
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

/// The twisted chain: a closed chain of four lines with one corner lifted, which lies in no plane.
fn twisted() -> Vec<BoundaryCurve> {
    let corners = [
        Vec3::ZERO,
        Vec3::new(40.0, 0.0, 0.0),
        Vec3::new(40.0, 20.0, 3.0),
        Vec3::new(0.0, 20.0, 0.0),
    ];
    (0..4)
        .map(|i| line(corners[i], corners[(i + 1) % 4], i as u32 + 1))
        .collect()
}

#[test]
fn curves_in_no_common_plane_or_on_one_line_fail() {
    let mut world = World::new();
    // The plane through three corners of the twisted chain misses a line to the fourth, whoever tells the side: a
    // lane, a known plane that holds two of the lines, or nobody.
    for side in [against(0, Direction::Along), level(0.0), PlanarSide::default()] {
        let result = world.planar_faces(side, &[], &twisted(), cell);
        assert!(matches!(result, Err(PlanarError::NotPlanar(Some(_)))), "{result:?}");
    }
    // The plane comes first: three of these lines are an open chain, but before that they lie in no plane.
    let open = world.planar_faces(PlanarSide::default(), &[], &twisted()[..3], cell);
    assert!(matches!(open, Err(PlanarError::NotPlanar(Some(_)))), "{open:?}");
    // A line there and back spans no plane.
    let there = line(Vec3::ZERO, Vec3::new(40.0, 0.0, 0.0), 1);
    let back = line(Vec3::new(40.0, 0.0, 0.0), Vec3::ZERO, 2);
    assert_eq!(
        world.planar_faces(against(0, Direction::Along), &[], &[there.clone(), back.clone()], cell),
        Err(PlanarError::NotPlanar(None))
    );
    // In a known plane that holds them they have a plane, and lie on each other.
    let known = world.planar_faces(level(0.0), &[], &[there, back], cell);
    assert!(matches!(known, Err(PlanarError::Crosses(..))), "{known:?}");
    assert_eq!(world.bodies().live(), 0, "nothing is built after an error");
}

#[test]
fn a_loop_whose_area_is_below_the_resolution_fails() {
    // A circle of a tenth of the linear resolution as its radius: its area is less than what the resolution sweeps
    // along its size.
    let dot = round(20.0, 10.0, 0.0, 0.1 * LINEAR_RESOLUTION, 1);
    let mut world = World::new();
    assert_eq!(
        world.planar_faces(level(0.0), &[], &[dot], cell),
        Err(PlanarError::NoArea(named(Token::Circle, 1)))
    );
    assert_eq!(world.bodies().live(), 0, "nothing is built after an error");
}

#[test]
fn the_first_known_plane_that_holds_the_curves_is_their_plane_and_tells_the_side() {
    // A rectangle at the height 6. Of the known planes z = 5 facing up, z = 6 facing down and z = 6 facing up, the
    // second is the first that holds it: the face lies on exactly that plane and faces down, whichever way a loop
    // would have to run against a curve.
    let sides = polygon(&RECTANGLE, 6.0, 1);
    let down = plane(Vec3::new(0.0, 0.0, 6.0), -Vec3::Z);
    for direction in [Direction::Along, Direction::Against] {
        let side = PlanarSide {
            planes: vec![
                plane(Vec3::new(0.0, 0.0, 5.0), Vec3::Z),
                down,
                plane(Vec3::new(0.0, 0.0, 6.0), Vec3::Z),
            ],
            against: Some(AgainstCurve { curve: 0, direction }),
        };
        let mut world = World::new();
        let sheets = faces(&mut world, side, &sides);
        assert_eq!(sheets.len(), 1);
        assert!(near(area(&world, sheets[0]), 800.0));
        assert_eq!(*world.face(face_of(&world, sheets[0])).surface(), Surface::Plane(down));
        assert!(normal_of(&world, sheets[0]).coincides(-Vec3::Z, 1e-12));
    }
}

/// The radius of the arc of [`arc_and_chord`].
const ARC_RADIUS: f64 = 10.0;

/// How far the arc of [`arc_and_chord`] reaches below the diameter of its circle at each end, as an angle.
const ARC_BELOW: f64 = 0.4;

/// An arc of a circle in the upright plane y = 3, which runs counterclockwise seen against +y from below the
/// diameter of its circle over its top to below the diameter again, and the chord between its ends, a level line.
fn arc_and_chord() -> [BoundaryCurve; 2] {
    let frame = Frame::new(Vec3::new(0.0, 3.0, 0.0), -Vec3::Y, Vec3::X).expect("not parallel");
    let circle = Curve::Circle(Circle::new(frame, ARC_RADIUS));
    let (t0, t1) = (-ARC_BELOW, PI + ARC_BELOW);
    let chord = line(circle.eval(t1), circle.eval(t0), 1);
    let arc = BoundaryCurve {
        curve: circle,
        t0,
        t1,
        tol: LINEAR_RESOLUTION,
        source: named(Token::Arc, 1),
    };
    [arc, chord]
}

#[test]
fn curves_in_no_known_plane_lie_in_the_plane_through_them_and_a_lane_tells_the_side() {
    // The level plane of the chord is known, as that of a sketch the chord is drawn in. It does not hold the arc: the
    // face lies in the upright plane of the arc and its chord.
    let curves = arc_and_chord();
    let chord_level = curves[1].curve.eval(0.0).z;
    let angle = PI + 2.0 * ARC_BELOW;
    let segment = 0.5 * ARC_RADIUS * ARC_RADIUS * (angle - pm_numerics::sin(angle));
    // The arc runs counterclockwise about −y. A loop against it runs counterclockwise about +y, where the face faces
    // then; a loop along it faces −y.
    for (direction, normal) in [(Direction::Along, Vec3::Y), (Direction::Against, -Vec3::Y)] {
        let lane = Some(AgainstCurve { curve: 0, direction });
        let known = PlanarSide {
            planes: vec![plane(Vec3::new(0.0, 0.0, chord_level), Vec3::Z)],
            against: lane,
        };
        let mut world = World::new();
        let sheets = faces(&mut world, known, &curves);
        assert_eq!(sheets.len(), 1);
        assert!(near(area(&world, sheets[0]), segment), "{}", area(&world, sheets[0]));
        assert!(normal_of(&world, sheets[0]).coincides(normal, 1e-9));
        // A known plane that does not hold the curves changes nothing: the same face as without it.
        let mut general = World::new();
        let unknown = PlanarSide {
            planes: Vec::new(),
            against: lane,
        };
        let same = faces(&mut general, unknown, &curves);
        assert_eq!(
            world.face(face_of(&world, sheets[0])).surface(),
            general.face(face_of(&general, same[0])).surface()
        );
        assert!(near(area(&general, same[0]), segment));
    }
}

#[test]
fn without_a_known_plane_and_a_lane_the_faces_face_as_the_plane_through_the_curves() {
    // A rectangle at the height 6, counterclockwise seen from above, against the known plane z = 5. The plane through
    // it has its x axis along the diagonal from the first corner, and of the two corners equally far beside the
    // diagonal the first, (40, 0), tells where its y axis points: the normal points down.
    let sides = polygon(&RECTANGLE, 6.0, 1);
    for side in [level(5.0), PlanarSide::default()] {
        let mut world = World::new();
        let sheets = faces(&mut world, side, &sides);
        assert_eq!(sheets.len(), 1);
        assert!(near(area(&world, sheets[0]), 800.0));
        assert!(normal_of(&world, sheets[0]).coincides(-Vec3::Z, 1e-9));
    }
}

/// Whether the two spans of `a` and `b`, which follow each other at `corner`, meet beside it.
fn meet_beside(a: &BoundaryCurve, b: &BoundaryCurve, corner: Vec3) -> bool {
    let spans = [a, b].map(|c| CurveSpan {
        curve: &c.curve,
        t0: c.t0,
        t1: c.t1,
        tol: c.tol,
    });
    let joint = SpanJoint {
        first: 0,
        second: 1,
        point: corner,
        tol: 0.0,
    };
    first_meeting(&spans, &[joint], Vec3::Z, &|_, _, _| true).is_some()
}

#[test]
fn a_crossing_beside_a_corner_belongs_to_it_only_where_a_short_stretch_is_held_by_the_distance_of_the_ends() {
    let along = line(Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0), 1);
    // A line that crosses the first one at (cross, 0) and ends below its start.
    let through = |cross: f64, slope: f64| {
        let end = Vec3::new(0.0, -slope * cross, 0.0);
        line(Vec3::new(10.0, slope * (10.0 - cross), 0.0), end, 2)
    };
    for cross in [0.002, 0.02, 1.0] {
        assert!(!meet_beside(&along, &through(cross, 0.2), Vec3::ZERO), "{cross}");
    }
    // The ends meet within the linear resolution: the crossing counts.
    // It lies ten times the resolution beside the corner, outside the tolerances of the two lines around it.
    let beside = 10.0 * LINEAR_RESOLUTION;
    assert!(meet_beside(&along, &through(beside, 0.05), Vec3::ZERO));
    // The slope at which the line runs from the crossing to its end as long as `part` of the shortest Edge of the
    // tolerance the distance of the ends needs.
    let slope_for = |part: f64| {
        let ratio = part * MIN_FEATURE_FACTOR;
        1.0 / pm_numerics::sqrt(ratio * ratio - 1.0)
    };
    for cross in [0.002, 0.005] {
        assert!(
            !meet_beside(&along, &through(cross, slope_for(0.98)), Vec3::ZERO),
            "{cross}"
        );
        assert!(
            meet_beside(&along, &through(cross, slope_for(1.0)), Vec3::ZERO),
            "{cross}"
        );
        assert!(
            meet_beside(&along, &through(cross, slope_for(1.02)), Vec3::ZERO),
            "{cross}"
        );
    }
    // A sharp corner: the pieces cross 5 mm before it and stay within the distance of their ends all the way.
    assert!(meet_beside(&along, &through(5.0, 2e-4 / 5.0), Vec3::ZERO));
    // The ends lie 2e-4 mm apart, and an arc swings out by twice as much between the crossing and its end.
    let (cross, below, swing) = (1.5e-3, 2e-4, 4e-4);
    let (from, to) = (Vec3::new(cross, 0.0, 0.0), Vec3::new(0.0, -below, 0.0));
    let radius = (cross * cross / 4.0 + swing * swing) / (2.0 * swing);
    let chord = (to - from).normalized().expect("apart");
    let center = (from + to) * 0.5 + chord.cross(Vec3::Z) * (radius - swing);
    let frame = Frame::new(center, Vec3::Z, from - center).expect("not parallel");
    let turn = pm_numerics::atan2(frame.x().cross(to - center).z, frame.x().dot(to - center));
    let (t0, t1) = if turn > 0.0 { (-0.1, turn) } else { (turn, 0.1) };
    let swung = BoundaryCurve {
        curve: Curve::Circle(Circle::new(frame, radius)),
        t0,
        t1,
        tol: LINEAR_RESOLUTION,
        source: named(Token::Arc, 2),
    };
    assert!(meet_beside(&along, &swung, Vec3::ZERO));
}

#[test]
fn of_two_pieces_with_a_common_corner_every_crossing_beside_it_counts() {
    // Conics of every fullness and lines that leave their end a little inside the tangent and cross them again.
    let mut state = 0x2545_f491_4f6c_dd1d_u64;
    let mut random = |lo: f64, hi: f64| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        lo + (hi - lo) * (state >> 11) as f64 / (1_u64 << 53) as f64
    };
    let pairs = 2000;
    for pair in 0..pairs {
        let [a, b, c] = [(); 3].map(|()| Vec3::new(random(-50.0, 50.0), random(-50.0, 50.0), 0.0));
        let (first, second) = (b - a, c - b);
        if first.cross(second).length() < 0.1 * first.length() * second.length() {
            continue;
        }
        let conic = NurbsCurve::conic(a, b, c, random(0.2, 4.0)).expect("a triangle");
        let conic = BoundaryCurve {
            curve: Curve::Nurbs(Arc::new(conic)),
            t0: 0.0,
            t1: 1.0,
            tol: LINEAR_RESOLUTION,
            source: named(Token::Arc, 1),
        };
        let through = conic.curve.eval(random(0.003, 0.5));
        let beyond = through + (through - a).normalized().expect("beside the corner") * 11.0;
        let other = line(a, beyond, 2);
        assert!(
            meet_beside(&conic, &other, a),
            "pair {pair}: {a:?} {b:?} {c:?} {through:?}"
        );
    }
}
