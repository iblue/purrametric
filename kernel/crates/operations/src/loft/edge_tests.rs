//! Tests of the loft through edges of bodies ([`crate::OperationsWorld::edge_profile`] as sections of
//! [`crate::OperationsWorld::loft_surface`]): the edges of a sheet loft as the sheet does and stay as they are, a
//! contour that runs clockwise, a contour in no plane read over its projection, straight edges whose plane the course
//! decides, and the failures of a plane read from the curves.

use pm_numerics::Transform;
use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_geometry::{Curve, Line};
use pm_naming::Token;
use pm_numerics::{Vec3, sqrt};
use pm_topology::{BodyId, CheckScope, Direction, EdgeId, VertexId, World};

use super::operation_tests::{namer, square_of};
use super::tests::{circle, sheet, sheets};
use super::{GuideInfluence, LoftEnds, LoftError, LoftProfile, courses, read_curves};
use crate::prelude::*;
use crate::tests::{name, name_edges_and_vertices};

/// The profile of the edges `edges`, joined into one chain.
fn profile_of(world: &mut World, edges: &[EdgeId]) -> LoftProfile {
    let chains = world.edge_chains(edges).expect("no branch");
    assert_eq!(chains.len(), 1, "one chain");
    LoftProfile::Curves(world.edge_profile(&chains, &Transform::IDENTITY))
}

/// The edges of the sheet `body` as one section.
fn edges_of(world: &mut World, body: BodyId) -> LoftProfile {
    let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    profile_of(world, &edges)
}

/// Loose edges along the polyline through `corners`, closed if `closed`, named from 100 · `k` + 1: edges as of a body,
/// in none.
fn polyline(world: &mut World, k: u32, corners: &[Vec3], closed: bool) -> Vec<EdgeId> {
    let vertices: Vec<VertexId> = corners.iter().map(|&p| world.add_vertex(p, None, None)).collect();
    let n = corners.len();
    let pieces = if closed { n } else { n - 1 };
    (0..pieces)
        .map(|i| {
            let (a, b) = (corners[i], corners[(i + 1) % n]);
            let d = b - a;
            let length = d.length();
            let line = Curve::Line(Line::new(a, d * (1.0 / length)));
            let (start, end) = (Some(vertices[i]), Some(vertices[(i + 1) % n]));
            world.add_edge(
                line,
                0.0,
                length,
                start,
                end,
                None,
                Some(name(Token::Line, 100 * k + i as u32 + 1)),
            )
        })
        .collect()
}

/// Lofts `sections` into sheets, removes the profiles of curves among them and checks the world.
fn lofted(world: &mut World, mut sections: Vec<LoftProfile>) -> Vec<BodyId> {
    let bodies = world
        .loft_surface(
            &mut sections,
            LoftEnds::NONE,
            None,
            &[],
            &[],
            GuideInfluence::ToNextSharp,
            name(Token::Body, 2),
            namer(),
        )
        .expect("a loft");
    for section in sections {
        if let LoftProfile::Curves(curves) = section {
            world.remove_curve_profile(curves);
        }
    }
    bodies
}

/// Removes the loose edges `edges` with their vertices.
fn remove_loose(world: &mut World, edges: &[EdgeId]) {
    for &edge in edges {
        world.remove_edge(edge);
    }
}

/// Checks the topology, names the edges and vertices as a feature does and deep-checks the world.
fn checked(world: &mut World) {
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_edges_and_vertices(world);
    assert_eq!(world.deep_check(None), vec![]);
}

fn area(world: &World, bodies: &[BodyId]) -> f64 {
    bodies
        .iter()
        .map(|&b| world.body(b).area(1e-10).expect("converges"))
        .sum()
}

#[test]
fn the_edges_of_sheets_loft_as_the_sheets_do_and_stay_as_they_are() {
    // The frustum between the squares of side 4 and 2, 3 apart, through the sheets and through their edges.
    let mut of_sheets = World::new();
    let bodies = [
        sheet(&mut of_sheets, &[square_of(4.0, 0.0)], 0.0, false),
        sheet(&mut of_sheets, &[square_of(2.0, 3.0)], 3.0, false),
    ];
    let walls = lofted(&mut of_sheets, sheets(&bodies));
    let mut world = World::new();
    let bodies = [
        sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false),
        sheet(&mut world, &[square_of(2.0, 3.0)], 3.0, false),
    ];
    let before: Vec<usize> = bodies.iter().map(|&b| world.body(b).edges().count()).collect();
    let sections = bodies.iter().map(|&b| edges_of(&mut world, b)).collect();
    let through_edges = lofted(&mut world, sections);
    // The sheets keep their four edges: the loft split and used the copies.
    let after: Vec<usize> = bodies.iter().map(|&b| world.body(b).edges().count()).collect();
    assert_eq!((before, after), (vec![4, 4], vec![4, 4]));
    assert_eq!(through_edges.len(), 1);
    assert_eq!(world.body(through_edges[0]).faces().count(), 4);
    // Four trapezia of the sides 4 and 2 with the slant height √(1 + 9).
    let expected = 4.0 * (4.0 + 2.0) / 2.0 * sqrt(10.0);
    assert!((area(&of_sheets, &walls) - expected).abs() < 1e-9);
    assert!((area(&world, &through_edges) - expected).abs() < 1e-9);
    checked(&mut world);
}

#[test]
fn a_contour_that_runs_clockwise_lofts_as_one_that_runs_counterclockwise() {
    // The sheet above faces down, so its loop runs clockwise seen from above: through its edges, alone and beside the
    // sheet below, the walls of the frustum as through the sheets.
    let expected = 4.0 * (4.0 + 2.0) / 2.0 * sqrt(10.0);
    for both_edges in [true, false] {
        let mut world = World::new();
        let below = sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false);
        let above = sheet(&mut world, &[square_of(2.0, 3.0)], 3.0, true);
        let below = match both_edges {
            true => edges_of(&mut world, below),
            false => LoftProfile::Sheet(below),
        };
        let above = edges_of(&mut world, above);
        let walls = lofted(&mut world, vec![below, above]);
        assert!((area(&world, &walls) - expected).abs() < 1e-9);
        checked(&mut world);
    }
}

#[test]
fn a_ring_edge_is_a_closed_contour_of_itself() {
    // The circles of radius 2 and 1, 3 apart on one axis: the frustum of a cone, π · (2 + 1) · √(1 + 9).
    let mut world = World::new();
    let below = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
    let above = sheet(
        &mut world,
        &[circle(Vec3::new(0.0, 0.0, 3.0), 1.0, Direction::Along)],
        3.0,
        false,
    );
    let sections = vec![edges_of(&mut world, below), edges_of(&mut world, above)];
    let cone = lofted(&mut world, sections);
    assert!((area(&world, &cone) - PI * 3.0 * sqrt(10.0)).abs() < 1e-9);
    checked(&mut world);
}

#[test]
fn a_contour_in_no_plane_is_read_over_its_projection() {
    // The square [-1, 1]² at the height 3 with its corners up and down by 0.5 in turn: its best plane is z = 3, its
    // projection the square about (0, 0, 3).
    let mut world = World::new();
    let saddle: Vec<Vec3> = [(-1.0, -1.0, 0.5), (1.0, -1.0, -0.5), (1.0, 1.0, 0.5), (-1.0, 1.0, -0.5)]
        .iter()
        .map(|&(x, y, dz)| Vec3::new(x, y, 3.0 + dz))
        .collect();
    let edges = polyline(&mut world, 1, &saddle, true);
    let LoftProfile::Curves(curves) = profile_of(&mut world, &edges) else {
        unreachable!("a profile of edges");
    };
    let section = read_curves(&world, &curves).expect("an area");
    assert!(
        section.centroid.dist(Vec3::new(0.0, 0.0, 3.0)) < 1e-9,
        "{:?}",
        section.centroid
    );
    assert!(
        section.profile.normal.dist(Vec3::Z) < 1e-9,
        "counterclockwise seen from +z"
    );
    // Lofted from the square of side 4 below it.
    let below = sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false);
    let bodies = lofted(&mut world, vec![LoftProfile::Sheet(below), LoftProfile::Curves(curves)]);
    assert_eq!(world.body(bodies[0]).faces().count(), 4);
    remove_loose(&mut world, &edges);
    checked(&mut world);
}

#[test]
fn straight_edges_take_the_plane_the_course_leaves_most_steeply() {
    // A line edge along x below, a line edge along x above and set off along y: the trapezium of the lines of 4 and
    // 2, 3 above each other and 1 apart across, whichever plane through each line the loft would take.
    let mut world = World::new();
    let below = polyline(&mut world, 1, &[Vec3::ZERO, Vec3::new(4.0, 0.0, 0.0)], false);
    let above = polyline(
        &mut world,
        2,
        &[Vec3::new(1.0, 1.0, 3.0), Vec3::new(3.0, 1.0, 3.0)],
        false,
    );
    let sections = vec![profile_of(&mut world, &below), profile_of(&mut world, &above)];
    let bodies = lofted(&mut world, sections);
    assert_eq!(world.body(bodies[0]).faces().count(), 1);
    assert!((area(&world, &bodies) - (4.0 + 2.0) / 2.0 * sqrt(10.0)).abs() < 1e-9);
    // The plane of each line is normal to the course without its part along x: (0, 1, 3) / √10.
    let LoftProfile::Curves(curves) = profile_of(&mut world, &below) else {
        unreachable!("a profile of edges");
    };
    let LoftProfile::Curves(other) = profile_of(&mut world, &above) else {
        unreachable!("a profile of edges");
    };
    let mut read: Vec<_> = [&curves, &other]
        .iter()
        .map(|c| read_curves(&world, c).expect("open"))
        .collect();
    courses(&mut read, LoftEnds::NONE).expect("a course");
    let normal = Vec3::new(0.0, 1.0, 3.0) * (1.0 / sqrt(10.0));
    assert!(read.iter().all(|s| s.profile.normal.dist(normal) < 1e-9));
    world.remove_curve_profile(curves);
    world.remove_curve_profile(other);
    remove_loose(&mut world, &below);
    remove_loose(&mut world, &above);
    checked(&mut world);
}

#[test]
fn a_straight_section_along_the_loft_has_no_plane() {
    // A line up the z axis, the next section straight above it: the course runs along the line.
    let mut world = World::new();
    let up = polyline(&mut world, 1, &[Vec3::ZERO, Vec3::new(0.0, 0.0, 1.0)], false);
    let above = polyline(
        &mut world,
        2,
        &[Vec3::new(-1.0, 0.0, 5.0), Vec3::new(1.0, 0.0, 5.0)],
        false,
    );
    let mut sections = vec![profile_of(&mut world, &up), profile_of(&mut world, &above)];
    let failed = world.loft_surface(
        &mut sections,
        LoftEnds::NONE,
        None,
        &[],
        &[],
        GuideInfluence::ToNextSharp,
        name(Token::Body, 2),
        namer(),
    );
    assert_eq!(failed.err(), Some(LoftError::SectionAlongLoft(0)));
}

#[test]
fn a_closed_contour_without_area_over_its_plane_folds() {
    // A bowtie: its two triangles enclose opposite areas, which cancel. And a chain that runs along a line and back.
    let mut world = World::new();
    let below = sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false);
    let bowtie = [(0.0, 0.0), (2.0, 2.0), (2.0, 0.0), (0.0, 2.0)].map(|(x, y)| Vec3::new(x, y, 3.0));
    let bowtie = polyline(&mut world, 1, &bowtie, true);
    let mut sections = vec![LoftProfile::Sheet(below), profile_of(&mut world, &bowtie)];
    let failed = world.loft_surface(
        &mut sections,
        LoftEnds::NONE,
        None,
        &[],
        &[],
        GuideInfluence::ToNextSharp,
        name(Token::Body, 2),
        namer(),
    );
    assert_eq!(failed.err(), Some(LoftError::SectionFolds(1)));
    let back = polyline(
        &mut world,
        2,
        &[Vec3::new(0.0, 0.0, 3.0), Vec3::new(2.0, 0.0, 3.0)],
        false,
    );
    let forth = {
        let [a, b] = [0, 1].map(|i| {
            let e = world.edge(back[0]);
            [e.end(), e.start()][i].expect("a vertex").id()
        });
        let line = Curve::Line(Line::new(Vec3::new(2.0, 0.0, 3.0), -Vec3::X));
        world.add_edge(line, 0.0, 2.0, Some(a), Some(b), None, Some(name(Token::Line, 203)))
    };
    let mut sections = vec![LoftProfile::Sheet(below), profile_of(&mut world, &[back[0], forth])];
    let failed = world.loft_surface(
        &mut sections,
        LoftEnds::NONE,
        None,
        &[],
        &[],
        GuideInfluence::ToNextSharp,
        name(Token::Body, 2),
        namer(),
    );
    assert_eq!(failed.err(), Some(LoftError::SectionFolds(1)));
}
