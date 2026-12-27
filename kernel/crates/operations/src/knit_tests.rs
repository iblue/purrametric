//! Tests of knitting: sheets that share whole edges and parts of edges, sheets that face different ways, a closed
//! result as a sheet and as a solid, the groups of sheets that hang together, and the failures: a sheet apart, sheets
//! that cross, also across a corner, more than two on an edge, a band that cannot be oriented, an open shell asked to
//! be a solid.

use std::f64::consts::TAU;

use pm_analysis::DeepCheckError;
use pm_analysis::prelude::*;
use pm_face_algorithms::SelfContact;
use pm_face_algorithms::prelude::*;
use pm_geometry::{Curve, Frame, Line, Plane};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, cos, sin};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, Closedness, Direction, FaceId, World};

use crate::boolean_tests::name_all;
use crate::prelude::*;
use crate::{KnitError, KnitSurvey, ProfileLoop, ProfileSegment};

fn named(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

/// The planar sheet bounded by the polygon through `corners`, facing the side from which they run counterclockwise,
/// named after `n`.
pub(crate) fn polygon(world: &mut World, corners: &[Vec3], n: u32) -> BodyId {
    let count = corners.len();
    let segments = (0..count)
        .map(|i| {
            let d = corners[(i + 1) % count] - corners[i];
            ProfileSegment {
                curve: Curve::Line(Line::new(corners[i], d * (1.0 / d.length()))),
                t0: 0.0,
                t1: d.length(),
                direction: Direction::Along,
                name: named(Token::Line, 10 * n + i as u32),
            }
        })
        .collect();
    let normal = (corners[1] - corners[0]).cross(corners[2] - corners[0]);
    let frame = Frame::new(corners[0], normal, corners[1] - corners[0]).expect("not parallel");
    let loops = [ProfileLoop {
        segments,
        corners: corners.to_vec(),
    }];
    world
        .planar_sheet(Plane::new(frame), &loops, named(Token::Face, n), named(Token::Body, n))
        .expect("the corners match")
}

pub(crate) fn p(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

/// The size of the box of [`box_sides`] along x, y and z.
const BOX: Vec3 = Vec3::new(20.0, 10.0, 10.0);

/// The six sides of the box from the origin to [`BOX`] as sheets of their own: the bottom, the top and the four
/// walls. Every second one faces into the box, the others out of it.
fn box_sides(world: &mut World) -> Vec<BodyId> {
    let (x, y, z) = (BOX.x, BOX.y, BOX.z);
    // Counterclockwise seen from outside.
    let sides = [
        [p(0.0, 0.0, 0.0), p(0.0, y, 0.0), p(x, y, 0.0), p(x, 0.0, 0.0)],
        [p(0.0, 0.0, z), p(x, 0.0, z), p(x, y, z), p(0.0, y, z)],
        [p(0.0, 0.0, 0.0), p(x, 0.0, 0.0), p(x, 0.0, z), p(0.0, 0.0, z)],
        [p(x, 0.0, 0.0), p(x, y, 0.0), p(x, y, z), p(x, 0.0, z)],
        [p(x, y, 0.0), p(0.0, y, 0.0), p(0.0, y, z), p(x, y, z)],
        [p(0.0, y, 0.0), p(0.0, 0.0, 0.0), p(0.0, 0.0, z), p(0.0, y, z)],
    ];
    sides
        .iter()
        .enumerate()
        .map(|(n, corners)| {
            let mut corners = corners.to_vec();
            if n % 2 == 1 {
                corners.reverse();
            }
            polygon(world, &corners, n as u32 + 1)
        })
        .collect()
}

/// The topology and the geometry of `body` hold.
pub(crate) fn checked(world: &mut World, body: BodyId) {
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check");
}

pub(crate) fn counts(world: &World, body: BodyId) -> (usize, usize, usize) {
    let b = world.body(body);
    (b.faces().count(), b.edges().count(), b.vertices().count())
}

#[test]
fn the_sides_of_a_box_become_a_solid_that_faces_outward_however_they_faced() {
    let mut world = World::new();
    let sides = box_sides(&mut world);
    let name = world.body(sides[0]).name().clone();
    let knitted = world.knit(&sides, true, None).expect("the sides close");
    assert_eq!(knitted.body, sides[0]);
    assert_eq!(world.bodies().live(), 1, "the other bodies go");
    let body = world.body(knitted.body);
    assert_eq!(body.kind(), BodyKind::Solid);
    assert_eq!(body.name(), &name, "the result has the name of the first sheet");
    assert_eq!(counts(&world, knitted.body), (6, 12, 8));
    assert_eq!(knitted.joined.len(), 12);
    let volume = body.mass_properties(1e-9).expect("converges").volume;
    assert!((volume - BOX.x * BOX.y * BOX.z).abs() < 1e-6, "{volume}");
    // Every face faces away from the middle of the box.
    let middle = BOX * 0.5;
    for face in body.faces() {
        let at = face.point(face.inner_point());
        assert!(
            face.normal(face.inner_point()).dot(at - middle) > 0.0,
            "{:?} faces outward",
            face.name()
        );
    }
    checked(&mut world, knitted.body);
}

#[test]
fn a_closed_result_stays_a_sheet_unless_a_solid_is_asked_for_and_the_first_sheet_keeps_its_side() {
    let mut world = World::new();
    let sides = box_sides(&mut world);
    // The second side, the top, faces into the box; chosen first, it keeps that.
    let order: Vec<BodyId> = [1, 0, 2, 3, 4, 5].iter().map(|&k| sides[k]).collect();
    let knitted = world.knit(&order, false, None).expect("the sides close");
    assert_eq!(knitted.body, sides[1]);
    let body = world.body(knitted.body);
    assert_eq!(body.kind(), BodyKind::Sheet);
    assert_eq!(body.shells().next().expect("a shell").closedness(), Closedness::Closed);
    let top = body
        .faces()
        .find(|f| *f.name() == named(Token::Face, 2))
        .expect("the top");
    assert!(
        top.normal(top.inner_point()).coincides(-Vec3::Z, 1e-12),
        "the first sheet is not turned"
    );
    // The faces at every edge face the same way: one lane runs along it, the other against it.
    for edge in body.edges() {
        let directions: Vec<Direction> = edge.lanes().map(|lane| lane.direction()).collect();
        assert!(
            directions.len() == 2 && directions[0] != directions[1],
            "{directions:?}"
        );
    }
    // That sheet alone, asked to be a solid, is turned outward.
    let alone = world.knit(&[knitted.body], true, None).expect("a closed sheet");
    assert_eq!(world.body(alone.body).kind(), BodyKind::Solid);
    assert!(alone.joined.is_empty());
    let top = world
        .body(alone.body)
        .faces()
        .find(|f| *f.name() == named(Token::Face, 2))
        .expect("the top");
    assert!(top.normal(top.inner_point()).coincides(Vec3::Z, 1e-12));
    checked(&mut world, alone.body);
}

#[test]
fn an_open_result_is_a_sheet_and_no_solid() {
    // The box without its top.
    let mut world = World::new();
    let sides = box_sides(&mut world);
    let open: Vec<BodyId> = sides.iter().copied().filter(|&s| s != sides[1]).collect();
    let mut as_solid = world.clone();
    let knitted = world.knit(&open, false, None).expect("five sides hang together");
    assert_eq!(counts(&world, knitted.body), (5, 12, 8));
    assert_eq!(knitted.joined.len(), 8);
    assert_eq!(world.body(knitted.body).kind(), BodyKind::Sheet);
    checked(&mut world, knitted.body);
    // Asked to be a solid, the four edges of the rim are named.
    let Err(KnitError::NotClosed(rim)) = as_solid.knit(&open, true, None) else {
        panic!("an open shell is no solid");
    };
    assert_eq!(rim.len(), 4);
    assert!(
        rim.iter()
            .all(|&e| as_solid.edge(e).vertices().all(|v| (v.point().z - BOX.z).abs() < 1e-12))
    );
}

#[test]
fn an_edge_that_ends_in_the_middle_of_another_splits_it_and_the_common_part_is_joined() {
    // A floor of 10 by 10 and a wall that stands on half of one of its edges.
    let mut world = World::new();
    let floor = polygon(
        &mut world,
        &[
            p(0.0, 0.0, 0.0),
            p(10.0, 0.0, 0.0),
            p(10.0, 10.0, 0.0),
            p(0.0, 10.0, 0.0),
        ],
        1,
    );
    let wall = polygon(
        &mut world,
        &[
            p(10.0, 0.0, 0.0),
            p(10.0, 0.0, 6.0),
            p(10.0, 5.0, 6.0),
            p(10.0, 5.0, 0.0),
        ],
        2,
    );
    let knitted = world
        .knit(&[floor, wall], false, None)
        .expect("the wall stands on the floor");
    // Four edges each, one of the floor split in two, the common part once.
    assert_eq!(counts(&world, knitted.body), (2, 8, 7));
    assert_eq!(knitted.joined.len(), 1);
    let common = world.edge(knitted.joined[0]);
    assert!((common.length() - 5.0).abs() < 1e-12 && common.lanes().count() == 2);
    assert!((world.body(knitted.body).area(1e-9).expect("converges") - 130.0).abs() < 1e-9);
    checked(&mut world, knitted.body);
}

#[test]
fn a_join_along_a_copy_of_an_edge_knits_as_one_along_an_edge_built_apart() {
    let floor = [
        p(0.0, 0.0, 0.0),
        p(10.0, 0.0, 0.0),
        p(10.0, 10.0, 0.0),
        p(0.0, 10.0, 0.0),
    ];
    // The wall's first edge is the floor's second as a copy: the same line from (10, 0, 0) over the same range. Built
    // from the other end, it is another line over the same points, which the general way joins.
    let copied = [
        p(10.0, 0.0, 0.0),
        p(10.0, 10.0, 0.0),
        p(10.0, 10.0, 6.0),
        p(10.0, 0.0, 6.0),
    ];
    let apart = [
        p(10.0, 10.0, 0.0),
        p(10.0, 0.0, 0.0),
        p(10.0, 0.0, 6.0),
        p(10.0, 10.0, 6.0),
    ];
    let mut results = Vec::new();
    for wall in [copied, apart] {
        let mut world = World::new();
        let sheets = [polygon(&mut world, &floor, 1), polygon(&mut world, &wall, 2)];
        let shared = world
            .body(sheets[0])
            .edges()
            .find(|e| e.middle().coincides(p(10.0, 5.0, 0.0), 1e-12));
        let shared = shared.expect("the floor's edge at x = 10").id();
        let copy = world
            .body(sheets[1])
            .edges()
            .any(|e| e.is_same_edge_as(world.edge(shared)));
        let knitted = world.knit(&sheets, false, None).expect("the sheets share an edge");
        assert_eq!(knitted.joined.len(), 1);
        let area = world.body(knitted.body).area(1e-9).expect("converges");
        results.push((copy, counts(&world, knitted.body), area));
        checked(&mut world, knitted.body);
    }
    assert!(results[0].0 && !results[1].0, "a copy, then an edge built apart");
    assert_eq!(results[0].1, results[1].1);
    assert!((results[0].2 - results[1].2).abs() < 1e-9 && (results[0].2 - 160.0).abs() < 1e-9);
    // A copy of the floor lies on it, every edge a copy: its faces leave the joins on the same side as the floor's, and
    // they are intersected as any pair, which finds them on each other.
    let mut world = World::new();
    let sheets = [polygon(&mut world, &floor, 1), polygon(&mut world, &floor, 2)];
    assert!(matches!(world.knit(&sheets, false, None), Err(KnitError::Crosses(..))));
}

#[test]
fn a_sheet_apart_and_sheets_that_cross_fail_and_change_nothing() {
    let floor = [
        p(0.0, 0.0, 0.0),
        p(10.0, 0.0, 0.0),
        p(10.0, 10.0, 0.0),
        p(0.0, 10.0, 0.0),
    ];
    let wall = [
        p(10.0, 0.0, 0.0),
        p(10.0, 0.0, 6.0),
        p(10.0, 10.0, 6.0),
        p(10.0, 10.0, 0.0),
    ];
    // A third sheet far from the two that share an edge.
    let mut world = World::new();
    let sheets = [
        polygon(&mut world, &floor, 1),
        polygon(&mut world, &wall, 2),
        polygon(&mut world, &floor.map(|c| c + p(0.0, 0.0, 50.0)), 3),
    ];
    let before = (world.bodies().live(), world.edges().live(), world.vertices().live());
    assert_eq!(world.knit(&sheets, false, None), Err(KnitError::Apart(sheets[2])));
    assert_eq!(
        (world.bodies().live(), world.edges().live(), world.vertices().live()),
        before
    );
    // Sheets that only touch in a corner share no edge either.
    let mut world = World::new();
    let corner = [
        p(10.0, 10.0, 0.0),
        p(20.0, 10.0, 0.0),
        p(20.0, 20.0, 0.0),
        p(10.0, 20.0, 0.0),
    ];
    let sheets = [polygon(&mut world, &floor, 1), polygon(&mut world, &corner, 2)];
    assert_eq!(world.knit(&sheets, false, None), Err(KnitError::Apart(sheets[1])));
    // A wall through the middle of the floor: its lower edge lies in the floor.
    let mut world = World::new();
    let through = [p(5.0, 2.0, 0.0), p(5.0, 2.0, 6.0), p(5.0, 8.0, 6.0), p(5.0, 8.0, 0.0)];
    let sheets = [polygon(&mut world, &floor, 1), polygon(&mut world, &through, 2)];
    let before = (world.bodies().live(), world.edges().live(), world.vertices().live());
    assert!(matches!(world.knit(&sheets, false, None), Err(KnitError::Crosses(..))));
    assert_eq!(
        (world.bodies().live(), world.edges().live(), world.vertices().live()),
        before
    );
    // A wall that passes through the floor.
    let mut world = World::new();
    let across = [p(5.0, 2.0, -3.0), p(5.0, 2.0, 3.0), p(5.0, 8.0, 3.0), p(5.0, 8.0, -3.0)];
    let sheets = [polygon(&mut world, &floor, 1), polygon(&mut world, &across, 2)];
    assert!(matches!(world.knit(&sheets, false, None), Err(KnitError::Crosses(..))));
    // A second floor on half of the first.
    let mut world = World::new();
    let on = [p(0.0, 0.0, 0.0), p(5.0, 0.0, 0.0), p(5.0, 10.0, 0.0), p(0.0, 10.0, 0.0)];
    let sheets = [polygon(&mut world, &floor, 1), polygon(&mut world, &on, 2)];
    assert!(matches!(world.knit(&sheets, false, None), Err(KnitError::Crosses(..))));
}

#[test]
fn a_sheet_that_crosses_one_across_a_corner_is_refused_though_joins_link_them() {
    // The floor, a wall on its front edge, and a sheet on the slanted edge of the wall that dips through the floor
    // from their common corner on: they cross along a line from that corner to an edge of the dipping sheet.
    let mut world = World::new();
    let (corner, right, up) = (p(0.0, 0.0, 0.0), p(10.0, 0.0, 0.0), p(10.0, 0.0, 10.0));
    let floor = polygon(&mut world, &[corner, right, p(10.0, 10.0, 0.0), p(0.0, 10.0, 0.0)], 1);
    let wall = polygon(&mut world, &[corner, right, up], 2);
    let dipping = polygon(&mut world, &[corner, up, p(5.0, 8.0, -5.0)], 3);
    let face = |world: &World, body: BodyId| world.body(body).faces().next().expect("one Face").id();
    let (on_floor, on_dipping) = (face(&world, floor), face(&world, dipping));
    let refused = world
        .knit(&[floor, wall, dipping], false, None)
        .map(|knitted| knitted.body);
    assert!(
        matches!(refused, Err(KnitError::Crosses(a, b)) if [a, b] == [on_floor, on_dipping]),
        "{refused:?}"
    );
}

#[test]
fn the_groups_of_sheets_are_those_that_share_edges_and_each_knits_where_all_together_lie_apart() {
    let floor = [
        p(0.0, 0.0, 0.0),
        p(10.0, 0.0, 0.0),
        p(10.0, 10.0, 0.0),
        p(0.0, 10.0, 0.0),
    ];
    let wall = [
        p(10.0, 0.0, 0.0),
        p(10.0, 0.0, 6.0),
        p(10.0, 10.0, 6.0),
        p(10.0, 10.0, 0.0),
    ];
    // All sides of a box hang together: one group, which knits as all of them do.
    let mut world = World::new();
    let sides = box_sides(&mut world);
    let survey = world.knit_survey(&sides, None).expect("the table is built");
    assert_eq!(survey.groups, vec![sides.clone()]);
    assert!(survey.crossings.is_empty());
    assert!(world.knit(&sides, true, None).is_ok());
    // A sheet far from two that share an edge, chosen first: a group of its own, first; the world unchanged.
    let mut world = World::new();
    let far = polygon(&mut world, &floor.map(|c| c + p(0.0, 0.0, 50.0)), 3);
    let (a, b) = (polygon(&mut world, &floor, 1), polygon(&mut world, &wall, 2));
    let before = (world.bodies().live(), world.edges().live(), world.vertices().live());
    let groups = world
        .knit_survey(&[far, a, b], None)
        .expect("the table is built")
        .groups;
    assert_eq!(groups, vec![vec![far], vec![a, b]]);
    assert_eq!(
        (world.bodies().live(), world.edges().live(), world.vertices().live()),
        before
    );
    // Knitting all fails as apart; knitting each group does not.
    assert_eq!(world.knit(&[far, a, b], false, None), Err(KnitError::Apart(a)));
    for group in &groups {
        assert!(world.knit(group, false, None).is_ok(), "{group:?}");
    }
    // Sheets that only touch in a corner, and sheets that cross, share no edge: a group each.
    let corner = [
        p(10.0, 10.0, 0.0),
        p(20.0, 10.0, 0.0),
        p(20.0, 20.0, 0.0),
        p(10.0, 20.0, 0.0),
    ];
    let across = [p(5.0, 2.0, -3.0), p(5.0, 2.0, 3.0), p(5.0, 8.0, 3.0), p(5.0, 8.0, -3.0)];
    for (other, crosses) in [(corner, false), (across, true)] {
        let mut world = World::new();
        let sheets = [polygon(&mut world, &floor, 1), polygon(&mut world, &other, 2)];
        let survey = world.knit_survey(&sheets, None).expect("the table is built");
        assert_eq!(survey.groups, vec![vec![sheets[0]], vec![sheets[1]]]);
        assert_eq!(
            !survey.crossings.is_empty(),
            crosses,
            "the knit refuses them as crossing"
        );
    }
    // A single sheet is its own group.
    let mut world = World::new();
    let one = polygon(&mut world, &floor, 1);
    assert_eq!(
        world.knit_survey(&[one], None),
        Ok(KnitSurvey {
            groups: vec![vec![one]],
            crossings: Vec::new()
        })
    );
    // Sheets that hang together and also cross: the floor, the wall on its edge, and a slab hanging from the top of
    // the wall down through the floor. One group, with the crossing of floor and slab, which the knit refuses.
    let mut world = World::new();
    let (a, b) = (polygon(&mut world, &floor, 1), polygon(&mut world, &wall, 2));
    let slab = [
        p(10.0, 0.0, 6.0),
        p(5.0, 0.0, -3.0),
        p(5.0, 10.0, -3.0),
        p(10.0, 10.0, 6.0),
    ];
    let c = polygon(&mut world, &slab, 3);
    let survey = world.knit_survey(&[a, b, c], None).expect("the table is built");
    assert_eq!(survey.groups, vec![vec![a, b, c]]);
    let face = |sheet: BodyId| world.body(sheet).faces().next().expect("a polygon has a face").id();
    let unordered = |(x, y): (FaceId, FaceId)| (x.min(y), x.max(y));
    let found: Vec<(FaceId, FaceId)> = survey.crossings.iter().map(|&pair| unordered(pair)).collect();
    assert_eq!(found, vec![unordered((face(a), face(c)))]);
    let (x, y) = survey.crossings[0];
    assert_eq!(world.knit(&[a, b, c], false, None), Err(KnitError::Crosses(x, y)));
}

#[test]
fn three_sheets_on_one_edge_are_refused() {
    // A floor and two walls on the same edge of it, one up and one down.
    let mut world = World::new();
    let sheets = [
        polygon(
            &mut world,
            &[
                p(0.0, 0.0, 0.0),
                p(10.0, 0.0, 0.0),
                p(10.0, 10.0, 0.0),
                p(0.0, 10.0, 0.0),
            ],
            1,
        ),
        polygon(
            &mut world,
            &[
                p(10.0, 0.0, 0.0),
                p(10.0, 0.0, 6.0),
                p(10.0, 10.0, 6.0),
                p(10.0, 10.0, 0.0),
            ],
            2,
        ),
        polygon(
            &mut world,
            &[
                p(10.0, 0.0, 0.0),
                p(10.0, 10.0, 0.0),
                p(10.0, 10.0, -6.0),
                p(10.0, 0.0, -6.0),
            ],
            3,
        ),
    ];
    let result = world.knit(&sheets, false, None);
    assert!(matches!(result, Err(KnitError::NonManifold(_))), "{result:?}");
}

#[test]
fn a_band_with_a_half_twist_cannot_be_oriented() {
    // Five triangles over five points around a circle at different heights, each through three points in a row: every
    // triangle shares an edge with the next, and the last with the first, turned over: a Möbius band.
    let heights = [0.0, 3.0, -2.0, 4.0, -3.0];
    let point = |k: usize| {
        let angle = TAU * (k % 5) as f64 / 5.0;
        p(10.0 * cos(angle), 10.0 * sin(angle), heights[k % 5])
    };
    let mut world = World::new();
    let band: Vec<BodyId> = (0..5)
        .map(|k| polygon(&mut world, &[point(k), point(k + 1), point(k + 2)], k as u32 + 1))
        .collect();
    let result = world.knit(&band, false, None);
    assert!(matches!(result, Err(KnitError::NotOrientable(_))), "{result:?}");
    // Without the last triangle the band is open at both ends and can be oriented. Its ends come together in the first
    // point, where nothing joins them.
    let mut world = World::new();
    let strip: Vec<BodyId> = (0..4)
        .map(|k| polygon(&mut world, &[point(k), point(k + 1), point(k + 2)], k as u32 + 1))
        .collect();
    let knitted = world.knit(&strip, false, None).expect("a strip of four triangles");
    assert_eq!(counts(&world, knitted.body), (4, 9, 6));
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_all(&mut world);
    let problems = world.deep_check(Some(knitted.body));
    let [DeepCheckError::MeetsItself(SelfContact::Vertices(ends))] = problems[..] else {
        panic!("the ends of the strip meet in one point, got {problems:?}");
    };
    for end in ends {
        assert!(world.vertex(end).point().coincides(point(0), LINEAR_RESOLUTION));
    }
}
