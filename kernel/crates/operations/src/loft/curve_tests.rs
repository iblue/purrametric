//! Tests of the loft through open contours ([`crate::OperationsWorld::loft_surface`]): every result checked (topology,
//! names, the deep check, an open sheet of one shell) and measured; the open loft against the loft of the loops it is
//! cut from, the front of the sheet, which end of a contour is its start, unequal counts, connections, a guide through
//! the ends, the cells with their names, the side edges an application shows, and every failure of its own.

use pm_analysis::prelude::*;
use pm_geometry::{Circle, Curve, CurveChain, CurveEval, Frame, Plane, SurfaceEval};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, asin, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, Closedness, World};

use super::operation_tests::{line_and_arc_from, namer, square_of};
use super::tests::sheet;
use super::{
    GuideInfluence, LoftCell, LoftEnds, LoftError, LoftProfile, LoftRail, SectionPoint, SheetConnection, SheetGuide,
};
use crate::prelude::*;
use crate::tests::{name, name_edges_and_vertices, segment};
use crate::{CurveProfile, ProfileContour, SweepEnd};

/// The name of point `n` of the sketches of the sections.
fn point(n: u32) -> Name {
    Name::numbered(Some(name(Token::Sketch, 1)), Token::SketchPoint, n)
}

/// The open polyline through `corners` at the height `z` as the profile of section `k`: its lines numbered from
/// 10 · k + 1 in the direction of travel, its ends named after the points 10 · k + 1 and 10 · k + 2.
fn chain(world: &mut World, k: u32, corners: &[(f64, f64)], z: f64) -> CurveProfile {
    let corners: Vec<Vec3> = corners.iter().map(|&(x, y)| Vec3::new(x, y, z)).collect();
    let segments = (0..corners.len() - 1)
        .map(|i| segment(corners[i], corners[i + 1], 10 * k + i as u32 + 1))
        .collect();
    let contour = ProfileContour {
        segments,
        corners,
        ends: Some([point(10 * k + 1), point(10 * k + 2)]),
    };
    let plane = Plane::new(Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel"));
    world.curve_profile(plane, &[contour]).expect("a valid profile")
}

/// Lofts the open contours `sections` into one sheet ([`crate::OperationsWorld::loft_surface`]) and puts the
/// contours back as the loft leaves them, split and directed, also where it fails.
fn loft_curves(
    world: &mut World,
    sections: &mut [CurveProfile],
    connections: &[SheetConnection],
    guides: &[SheetGuide],
    body: Name,
    name: impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
) -> Result<BodyId, LoftError> {
    loft_curves_under(
        world,
        sections,
        connections,
        guides,
        GuideInfluence::ToNextSharp,
        body,
        name,
    )
}

/// As [`loft_curves`], with the guides acting under `influence`.
fn loft_curves_under(
    world: &mut World,
    sections: &mut [CurveProfile],
    connections: &[SheetConnection],
    guides: &[SheetGuide],
    influence: GuideInfluence,
    body: Name,
    name: impl FnMut(&World, LoftCell<'_>) -> Option<Name>,
) -> Result<BodyId, LoftError> {
    let mut of_curves: Vec<LoftProfile> = sections.iter().cloned().map(LoftProfile::Curves).collect();
    let lofted = world.loft_surface(
        &mut of_curves,
        LoftEnds::NONE,
        None,
        connections,
        guides,
        influence,
        body,
        name,
    );
    for (section, lofted) in sections.iter_mut().zip(of_curves) {
        let LoftProfile::Curves(curves) = lofted else {
            unreachable!("the sections stay curves");
        };
        *section = curves;
    }
    lofted.map(|bodies| {
        assert_eq!(bodies.len(), 1, "a loft of open contours is one sheet");
        bodies[0]
    })
}

/// The side edges of the loft through the open contours `sections` ([`crate::OperationsWorld::loft_rails`]).
fn curve_rails(
    world: &World,
    sections: &[CurveProfile],
    connections: &[SheetConnection],
    guides: &[SheetGuide],
) -> Result<Vec<LoftRail>, LoftError> {
    let of_curves: Vec<LoftProfile> = sections.iter().cloned().map(LoftProfile::Curves).collect();
    world.loft_rails(&of_curves, LoftEnds::NONE, None, connections, guides)
}

/// Removes the sections, checks the topology, names and deep-checks the world and asserts that `body` is an open
/// sheet of one shell.
fn checked(world: &mut World, sections: Vec<CurveProfile>, body: BodyId) {
    for section in sections {
        world.remove_curve_profile(section);
    }
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_edges_and_vertices(world);
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
    assert_eq!(world.deep_check(None), vec![]);
    let sheet = world.body(body);
    assert_eq!((sheet.kind(), sheet.data().shells().len()), (BodyKind::Sheet, 1));
    assert_eq!(sheet.outer_shell().expect("a shell").closedness(), Closedness::Open);
}

/// Lofts the sections through `connections` along `guides`, checks the result ([`checked`]) and returns it.
fn lofted_along(
    world: &mut World,
    mut sections: Vec<CurveProfile>,
    connections: &[SheetConnection],
    guides: &[SheetGuide],
) -> BodyId {
    let body = loft_curves(world, &mut sections, connections, guides, name(Token::Body, 2), namer())
        .expect("a loft of curves");
    checked(world, sections, body);
    body
}

/// Lofts the sections without connections and guides ([`lofted_along`]).
fn lofted(world: &mut World, sections: Vec<CurveProfile>) -> BodyId {
    lofted_along(world, sections, &[], &[])
}

/// The faces, edges, vertices and boundary edges (those with one lane) of `body`.
fn counts(world: &World, body: BodyId) -> (usize, usize, usize, usize) {
    let b = world.body(body);
    let boundary = b.edges().filter(|e| e.data().lane_count() == 1).count();
    (b.faces().count(), b.edges().count(), b.vertices().count(), boundary)
}

fn area(world: &World, body: BodyId) -> f64 {
    world.body(body).area(1e-10).expect("converges")
}

/// The point of `section` on its edge number `edge` in the direction of travel at the parameter `t`.
fn on(section: &CurveProfile, edge: usize, t: f64) -> SectionPoint {
    SectionPoint {
        edge: section.edges().nth(edge).expect("an edge of the section"),
        t,
    }
}

#[test]
fn two_lines_loft_into_a_trapezium_between_four_boundary_edges() {
    let mut world = World::new();
    let below = chain(&mut world, 0, &[(0.0, 0.0), (4.0, 0.0)], 0.0);
    let above = chain(&mut world, 1, &[(1.0, 0.0), (3.0, 0.0)], 3.0);
    let body = lofted(&mut world, vec![below, above]);
    assert_eq!(counts(&world, body), (1, 4, 4, 4));
    assert!((area(&world, body) - (4.0 + 2.0) / 2.0 * 3.0).abs() < 1e-9);
}

#[test]
fn an_open_loft_is_the_loft_of_the_loops_it_is_cut_from_without_the_face_of_the_missing_edge() {
    // The squares of side 4 and 2 as loops, lofted into the four walls of a frustum.
    let mut of_loops = World::new();
    let sheets = [
        sheet(&mut of_loops, &[square_of(4.0, 0.0)], 0.0, false),
        sheet(&mut of_loops, &[square_of(2.0, 3.0)], 3.0, false),
    ];
    let walls = of_loops
        .loft_surface(
            &mut super::tests::sheets(&sheets),
            LoftEnds::NONE,
            None,
            &[],
            &[],
            GuideInfluence::ToNextSharp,
            name(Token::Body, 2),
            namer(),
        )
        .expect("the walls of a frustum");
    // Three sides of each square as an open chain, from the lower left corner counterclockwise.
    let open = |side: f64| {
        let h = side / 2.0;
        [(-h, -h), (h, -h), (h, h), (-h, h)]
    };
    let mut world = World::new();
    let below = chain(&mut world, 0, &open(4.0), 0.0);
    let above = chain(&mut world, 1, &open(2.0), 3.0);
    let body = lofted(&mut world, vec![below, above]);
    assert_eq!(
        counts(&world, body),
        (3, 10, 8, 8),
        "two side edges lie between two faces"
    );
    // Each face is a wall of the frustum: the same area, the same normal at its middle.
    let trapezium = (4.0 + 2.0) / 2.0 * sqrt(10.0);
    assert!((area(&world, body) - 3.0 * trapezium).abs() < 1e-8);
    let middles = |world: &World, body: BodyId| -> Vec<(Vec3, Vec3)> {
        let faces = world.body(body).faces();
        faces
            .map(|f| {
                let uv = f.uv_box().center();
                (f.surface().eval(uv.x, uv.y), f.normal(uv))
            })
            .collect()
    };
    let of_walls = middles(&of_loops, walls[0]);
    for (at, normal) in middles(&world, body) {
        let wall = of_walls.iter().find(|(p, _)| p.dist(at) < 1e-9);
        let (_, outward) = wall.expect("every face of the open loft is a wall of the frustum");
        assert!(normal.dot(*outward) > 1.0 - 1e-12, "it faces as the wall does");
    }
}

#[test]
fn the_front_of_the_sheet_lies_right_of_the_first_contour_whichever_way_the_loft_goes() {
    // An L from (2, 0) to the origin and on to (0, 3): right of it, seen from +z, lie +y and then +x.
    let corners = [(2.0, 0.0), (0.0, 0.0), (0.0, 3.0)];
    let backwards = [(0.0, 3.0), (0.0, 0.0), (2.0, 0.0)];
    for (height, second) in [(1.5, corners), (-1.5, corners), (1.5, backwards), (-1.5, backwards)] {
        let mut world = World::new();
        let first = chain(&mut world, 0, &corners, 0.0);
        let other = chain(&mut world, 1, &second, height);
        let body = lofted(&mut world, vec![first, other]);
        assert_eq!(counts(&world, body), (2, 7, 6, 6));
        assert!((area(&world, body) - 5.0 * 1.5).abs() < 1e-9);
        for face in world.body(body).faces() {
            let uv = face.uv_box().center();
            let at = face.surface().eval(uv.x, uv.y);
            let front = if at.y.abs() < 1e-9 { Vec3::Y } else { Vec3::X };
            assert!(
                face.normal(uv).dot(front) > 0.99,
                "the loft to {height}, the second contour {second:?}"
            );
        }
    }
}

#[test]
fn a_contour_of_fewer_pieces_is_split_by_the_arc_length_of_the_richer_one() {
    // An L of two lines of length 2 against one line of length 4: split in its middle, at (2, 0, 3).
    let mut world = World::new();
    let below = chain(&mut world, 0, &[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)], 0.0);
    let above = chain(&mut world, 1, &[(0.0, 0.0), (4.0, 0.0)], 3.0);
    let body = lofted(&mut world, vec![below, above]);
    assert_eq!(counts(&world, body), (2, 7, 6, 6));
    assert!(
        world
            .body(body)
            .vertices()
            .any(|v| v.point().dist(Vec3::new(2.0, 0.0, 3.0)) < 1e-12),
        "the line above is split at half its length"
    );
    // The rectangle of 2 by 3 on y = 0, and the ruled face from (2, 2 u, 0) to (2 + 2 u, 0, 3): the cross product of
    // its derivatives is (6 (1 − v), −6 v, −4 u), integrated by the midpoint rule.
    let n = 400;
    let cell = 1.0 / n as f64;
    let ruled: f64 = (0..n * n)
        .map(|i| {
            let (u, v) = (((i % n) as f64 + 0.5) * cell, ((i / n) as f64 + 0.5) * cell);
            Vec3::new(6.0 * (1.0 - v), -6.0 * v, -4.0 * u).length() * cell * cell
        })
        .sum();
    let measured = area(&world, body);
    assert!(
        (measured - (6.0 + ruled)).abs() < 1e-5,
        "{measured} against {}",
        6.0 + ruled
    );
}

#[test]
fn three_sections_run_the_way_of_the_first_whichever_way_each_is_drawn() {
    // The middle section is drawn from its other end and is read backwards; the result is the roof of three lines.
    let roof = |middle: [(f64, f64); 2]| {
        let mut world = World::new();
        let sections = vec![
            chain(&mut world, 0, &[(0.0, 0.0), (4.0, 0.0)], 0.0),
            chain(&mut world, 1, &middle, 2.0),
            chain(&mut world, 2, &[(0.0, 2.0), (4.0, 2.0)], 4.0),
        ];
        let body = lofted(&mut world, sections);
        assert_eq!(counts(&world, body), (1, 4, 4, 4));
        area(&world, body)
    };
    let forwards = roof([(0.0, 1.0), (4.0, 1.0)]);
    let backwards = roof([(4.0, 1.0), (0.0, 1.0)]);
    // The plane through the three parallel lines: 4 wide, √(4² + 2²) long.
    assert!((forwards - 4.0 * sqrt(20.0)).abs() < 1e-8, "{forwards}");
    assert!((backwards - forwards).abs() < 1e-9);
}

#[test]
fn a_connection_cuts_the_contours_and_its_side_edge_runs_through_its_points() {
    let mut world = World::new();
    let below = chain(&mut world, 0, &[(0.0, 0.0), (4.0, 0.0)], 0.0);
    let above = chain(&mut world, 1, &[(1.0, 0.0), (3.0, 0.0)], 3.0);
    // From (1, 0, 0) to (2.5, 0, 3): not where the lengths of the lines would put a side edge.
    let connection = SheetConnection {
        points: vec![on(&below, 0, 1.0), on(&above, 0, 1.5)],
    };
    let rails = curve_rails(
        &world,
        &[below.clone(), above.clone()],
        std::slice::from_ref(&connection),
        &[],
    )
    .expect("the side edges");
    let through: Vec<(Option<usize>, bool)> = rails.iter().map(|r| (r.connection, r.fixed)).collect();
    assert_eq!(through, vec![(None, true), (Some(0), false), (None, true)]);
    let body = lofted_along(&mut world, vec![below, above], &[connection], &[]);
    assert_eq!(counts(&world, body), (2, 7, 6, 6));
    // Both faces lie on y = 0: together the trapezium, cut along the side edge of the connection.
    assert!((area(&world, body) - 9.0).abs() < 1e-9);
    let (a, b) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.5, 0.0, 3.0));
    let inner = world.body(body).edges().find(|e| e.data().lane_count() == 2);
    let ends: Vec<Vec3> = inner
        .expect("one edge between the two faces")
        .vertices()
        .map(|v| v.point())
        .collect();
    assert!(ends.iter().any(|p| p.dist(a) < 1e-12) && ends.iter().any(|p| p.dist(b) < 1e-12));
}

/// Two lines of length 2 that cross at right angles seen along the loft: about the z axis along x at the height 0 and
/// along y at the height 3. Either end of the second is as far from each end of the first.
fn crossed(world: &mut World) -> Vec<CurveProfile> {
    vec![
        chain(world, 0, &[(-1.0, 0.0), (1.0, 0.0)], 0.0),
        chain(world, 1, &[(0.0, -1.0), (0.0, 1.0)], 3.0),
    ]
}

#[test]
fn ends_as_far_either_way_are_ambiguous_and_a_connection_through_ends_decides() {
    let mut world = World::new();
    let mut sections = crossed(&mut world);
    let ambiguous = loft_curves(&mut world, &mut sections, &[], &[], name(Token::Body, 2), namer());
    assert_eq!(ambiguous, Err(LoftError::EndsAmbiguous(1)));
    // The end (1, 0, 0) of the first line to either end of the second: the second runs as drawn, or backwards.
    for (t, to) in [(2.0, Vec3::new(0.0, 1.0, 3.0)), (0.0, Vec3::new(0.0, -1.0, 3.0))] {
        let mut world = World::new();
        let sections = crossed(&mut world);
        let connection = SheetConnection {
            points: vec![on(&sections[0], 0, 2.0), on(&sections[1], 0, t)],
        };
        let rails = curve_rails(&world, &sections, std::slice::from_ref(&connection), &[]).expect("the side edges");
        assert_eq!(
            rails.len(),
            2,
            "the connection runs through the ends: no further side edge"
        );
        assert_eq!((rails[1].connection, rails[1].fixed), (Some(0), true));
        let end = rails[1].points[1];
        assert!(world.edge(end.edge).curve().eval(end.t).dist(to) < 1e-12);
        let body = lofted_along(&mut world, sections, &[connection], &[]);
        assert_eq!(counts(&world, body), (1, 4, 4, 4));
        let rail = world.body(body).edges().find(|e| {
            let ends: Vec<Vec3> = e.vertices().map(|v| v.point()).collect();
            ends.iter().any(|p| p.dist(Vec3::new(1.0, 0.0, 0.0)) < 1e-12) && ends.iter().any(|p| p.dist(to) < 1e-12)
        });
        assert!(rail.is_some(), "a boundary edge from (1, 0, 0) to {to:?}");
    }
}

#[test]
fn connections_that_neither_direction_of_a_contour_admits_cross() {
    let mut world = World::new();
    let mut sections = vec![
        chain(&mut world, 0, &[(0.0, 0.0), (4.0, 0.0)], 0.0),
        chain(&mut world, 1, &[(1.0, 0.0), (3.0, 0.0)], 3.0),
    ];
    let edges = world.edges().live();
    let at_an_end = SheetConnection {
        points: vec![on(&sections[0], 0, 0.0), on(&sections[1], 0, 1.0)],
    };
    assert_eq!(
        loft_curves(
            &mut world,
            &mut sections,
            &[at_an_end],
            &[],
            name(Token::Body, 2),
            namer()
        ),
        Err(LoftError::ConnectionsCross {
            section: 1,
            at: Vec3::new(2.0, 0.0, 3.0)
        })
    );
    // Three connections along the second contour in an order that is neither that of the first nor its reverse: at
    // the first one out of order as the second contour runs, the third.
    let through = |t: f64, u: f64| SheetConnection {
        points: vec![on(&sections[0], 0, t), on(&sections[1], 0, u)],
    };
    let connections = [through(1.0, 0.5), through(2.0, 1.5), through(3.0, 1.0)];
    assert_eq!(
        loft_curves(
            &mut world,
            &mut sections,
            &connections,
            &[],
            name(Token::Body, 2),
            namer()
        ),
        Err(LoftError::ConnectionsCross {
            section: 1,
            at: Vec3::new(2.0, 0.0, 3.0)
        })
    );
    assert_eq!(
        world.edges().live(),
        edges,
        "nothing is split before the matching is decided"
    );
}

/// The guide along the arc of radius 2 in the plane y = 0 from the origin to (0, 0, 2), bulging to −x: through
/// (√3 − 2, 0, 1) at its middle.
fn bulge() -> SheetGuide {
    let centre = Vec3::new(sqrt(3.0), 0.0, 1.0);
    let frame = Frame::new(centre, Vec3::Y, -Vec3::X).expect("not parallel");
    let at = |z: f64| asin((z - centre.z) / 2.0);
    SheetGuide {
        chain: CurveChain::single(Curve::Circle(Circle::new(frame, 2.0)), at(0.0), at(2.0)),
        tol: LINEAR_RESOLUTION,
    }
}

#[test]
fn a_guide_through_the_ends_of_the_sections_leads_the_boundary_edge() {
    let mut world = World::new();
    let sections = vec![
        chain(&mut world, 0, &[(0.0, 0.0), (2.0, 0.0)], 0.0),
        chain(&mut world, 1, &[(0.0, 0.0), (2.0, 0.0)], 2.0),
    ];
    let guide = bulge();
    let rails = curve_rails(&world, &sections, &[], std::slice::from_ref(&guide)).expect("the side edges");
    let along: Vec<(Option<usize>, bool)> = rails.iter().map(|r| (r.guide, r.fixed)).collect();
    assert_eq!(along, vec![(Some(0), true), (None, true)]);
    let body = lofted_along(&mut world, sections, &[], &[guide]);
    assert_eq!(counts(&world, body), (1, 4, 4, 4));
    // The boundary edge from the origin up runs along the arc, the one from (2, 0, 0) stays straight.
    let middle_of = |from: Vec3, to: Vec3| {
        let edge = world.body(body).edges().find(|e| {
            let ends: Vec<Vec3> = e.vertices().map(|v| v.point()).collect();
            ends.iter().any(|p| p.dist(from) < 1e-9) && ends.iter().any(|p| p.dist(to) < 1e-9)
        });
        let edge = edge.expect("a boundary edge between the ends of the sections");
        edge.curve().eval((edge.t0() + edge.t1()) / 2.0)
    };
    let led = middle_of(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0));
    assert!(led.dist(Vec3::new(sqrt(3.0) - 2.0, 0.0, 1.0)) < 1e-9, "{led:?}");
    let kept = middle_of(Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 2.0));
    assert!(kept.dist(Vec3::new(2.0, 0.0, 1.0)) < 1e-9, "{kept:?}");
    // The square of 2 by 2 and the segment of the circle the arc cuts off beside it: r² (θ − sin θ) / 2 with the
    // angle θ = 2 asin(1 / 2) of its chord.
    let theta = 2.0 * asin(0.5);
    let segment = 2.0 * (theta - pm_numerics::sin(theta));
    let measured = area(&world, body);
    assert!(
        (measured - (4.0 + segment)).abs() < 1e-6,
        "{measured} against {}",
        4.0 + segment
    );
}

#[test]
fn a_guide_through_an_end_reaches_to_the_sharp_corner_or_past_it_to_the_other_end() {
    // The polyline from the origin to (2, 0) and on to (2, 2), its start guided along the arc that bulges to x = √3 − 2
    // at z = 1. To the next sharp side edge the corner stays where the loft puts it; to the next guide the move reaches
    // past it to the kept end, and the corner, halfway, moves by half the move of the guide.
    let bulge_at_middle = sqrt(3.0) - 2.0;
    for (influence, corner_x) in [
        (GuideInfluence::ToNextSharp, 2.0),
        (GuideInfluence::ToNextGuide, 2.0 + bulge_at_middle / 2.0),
    ] {
        let mut world = World::new();
        let corners = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)];
        let mut sections = vec![chain(&mut world, 0, &corners, 0.0), chain(&mut world, 1, &corners, 2.0)];
        let body = loft_curves_under(
            &mut world,
            &mut sections,
            &[],
            &[bulge()],
            influence,
            name(Token::Body, 2),
            namer(),
        )
        .expect("a loft of curves");
        checked(&mut world, sections, body);
        let middle_of = |from: Vec3, to: Vec3| {
            let edge = world.body(body).edges().find(|e| {
                let ends: Vec<Vec3> = e.vertices().map(|v| v.point()).collect();
                ends.iter().any(|p| p.dist(from) < 1e-9) && ends.iter().any(|p| p.dist(to) < 1e-9)
            });
            let edge = edge.expect("a side edge between points of the sections");
            edge.curve().eval((edge.t0() + edge.t1()) / 2.0)
        };
        let corner = middle_of(Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 2.0));
        assert!(
            corner.dist(Vec3::new(corner_x, 0.0, 1.0)) < 1e-9,
            "{influence:?}: {corner:?}"
        );
        let end = middle_of(Vec3::new(2.0, 2.0, 0.0), Vec3::new(2.0, 2.0, 2.0));
        assert!(end.dist(Vec3::new(2.0, 2.0, 1.0)) < 1e-9, "{influence:?}: {end:?}");
    }
}

#[test]
fn the_joint_of_a_guide_through_the_ends_cuts_the_face_and_both_boundary_edges() {
    // A line up from the origin to the height 1 and on along an arc of radius 2 that bends to −x, to
    // (√3 − 2, 0, 2): the guide through the starts of two lines along x, 2 apart.
    let guide = line_and_arc_from(Vec3::ZERO, -Vec3::X);
    let mut world = World::new();
    let mut sections = vec![
        chain(&mut world, 0, &[(0.0, 0.0), (2.0, 0.0)], 0.0),
        chain(&mut world, 1, &[(sqrt(3.0) - 2.0, 0.0), (2.0, 0.0)], 2.0),
    ];
    // Per edge of a side edge its place along it and the pieces of the guide beside it.
    let mut rails: Vec<(u32, Vec<(u32, u32)>)> = Vec::new();
    let mut named = namer();
    let body = loft_curves(
        &mut world,
        &mut sections,
        &[],
        &[guide],
        name(Token::Body, 2),
        |w, cell| {
            if let LoftCell::Rail(_, place, pieces) = cell {
                rails.push((place, pieces.to_vec()));
            }
            named(w, cell)
        },
    )
    .expect("a loft of curves along a guide of two pieces");
    checked(&mut world, sections, body);
    // The part beside the line and the part beside the arc: two faces, an edge across between them, and each
    // boundary edge beside the contours cut where the pieces of the guide join.
    assert_eq!(counts(&world, body), (2, 7, 6, 6));
    let beside = |piece: u32| vec![(0, piece)];
    assert_eq!(
        rails,
        vec![(0, beside(0)), (1, beside(1)), (0, beside(0)), (1, beside(1))],
        "the side edge along the guide, then the one at the other end, each in two edges"
    );
    // On y = 0 between the guide and x = 2: the rectangle of 2 by 1 beside the line, and beside the arc
    // ∫ (4 − √(4 − s²)) ds over [0, 1] = 4 − √3/2 − 2 asin(1/2).
    let exact = 2.0 + 4.0 - sqrt(3.0) / 2.0 - 2.0 * asin(0.5);
    let measured = area(&world, body);
    assert!((measured - exact).abs() < 1e-6, "{measured} against {exact}");
}

#[test]
fn every_cell_of_an_open_loft_is_named_once_and_its_side_edges_know_their_ends() {
    let mut world = World::new();
    let mut sections = vec![
        chain(&mut world, 0, &[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)], 0.0),
        chain(&mut world, 1, &[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0)], 3.0),
    ];
    let mut cells = Vec::new();
    // The names of the vertices a side edge runs through, where every one carries a name.
    let mut ends: Vec<Vec<Name>> = Vec::new();
    loft_curves(&mut world, &mut sections, &[], &[], name(Token::Body, 2), |w, cell| {
        cells.push(format!("{cell:?}"));
        match cell {
            LoftCell::Side(edges, pieces) => {
                assert!(pieces.is_empty() && edges.len() == 2);
                Some(name(Token::Side, cells.len() as u32))
            }
            LoftCell::Cap(..) => panic!("a sheet has no caps"),
            LoftCell::Rail(vertices, part, pieces) => {
                assert!(part == 0 && pieces.is_empty(), "no guides, no joints");
                let names: Option<Vec<Name>> = vertices.iter().map(|&v| w.vertex(v).name().cloned()).collect();
                ends.extend(names);
                None
            }
            LoftCell::JointVertex(..) | LoftCell::Joint(..) => panic!("no guides, no joints"),
            LoftCell::EdgeCopy(_, end) => {
                let role = if end == SweepEnd::Start {
                    Token::StartEdge
                } else {
                    Token::EndEdge
                };
                Some(name(role, cells.len() as u32))
            }
            LoftCell::VertexCopy(..) | LoftCell::Apex(_) => None,
        }
    })
    .expect("a loft");
    let count = |kind: &str| cells.iter().filter(|c| c.starts_with(kind)).count();
    assert_eq!(
        (count("Side"), count("Rail"), count("EdgeCopy"), count("VertexCopy")),
        (2, 3, 4, 6)
    );
    assert_eq!(cells.len(), 15, "every cell once");
    // The side edges at the ends of the contours run through the named points of the sections, the one at the corner
    // through vertices without a name.
    assert_eq!(
        ends,
        vec![vec![point(1), point(11)], vec![point(2), point(12)]],
        "from the start of the contours, then from their end"
    );
    for section in sections {
        world.remove_curve_profile(section);
    }
}

#[test]
fn a_failed_loft_leaves_its_sections_to_remove_also_after_the_split() {
    // Two contours in one plane: too short, decided before anything is split.
    let mut world = World::new();
    let mut flat = vec![
        chain(&mut world, 0, &[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)], 0.0),
        chain(&mut world, 1, &[(0.0, 5.0), (4.0, 5.0)], 0.0),
    ];
    assert_eq!(
        loft_curves(&mut world, &mut flat, &[], &[], name(Token::Body, 2), namer()),
        Err(LoftError::TooShort(1))
    );
    assert_eq!(flat[1].edges().count(), 1, "nothing is split");
    for section in flat {
        world.remove_curve_profile(section);
    }
    assert_eq!((world.edges().live(), world.vertices().live()), (0, 0));
    // A line above the first that a connection makes run the other way: every ruling crosses the z axis at half the
    // height, where the face folds. The loft fails after the line above is split against the two lines below.
    let mut folded = vec![
        chain(&mut world, 0, &[(-1.0, 0.0), (0.0, 0.0), (1.0, 0.0)], 0.0),
        chain(&mut world, 1, &[(1.0, 0.0), (-1.0, 0.0)], 3.0),
    ];
    let end_to_end = SheetConnection {
        points: vec![on(&folded[0], 1, 1.0), on(&folded[1], 0, 2.0)],
    };
    let result = loft_curves(
        &mut world,
        &mut folded,
        &[end_to_end],
        &[],
        name(Token::Body, 2),
        namer(),
    );
    let Err(LoftError::Folds { piece: 0, at }) = result else {
        panic!("{result:?}")
    };
    // Found in a cell of a thousandth of the face beside the point where the rulings meet.
    assert!(at.dist(Vec3::new(0.0, 0.0, 1.5)) < 0.01, "{at:?}");
    assert_eq!(
        folded[1].edges().count(),
        2,
        "the profile holds the pieces of its split line"
    );
    for section in folded {
        world.remove_curve_profile(section);
    }
    assert_eq!((world.edges().live(), world.vertices().live()), (0, 0));
}
