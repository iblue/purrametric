//! Tests of the pipe cut: the cells of the zone (tubes about lines, circles and curves in no plane, the sphere cells
//! of the joints), the folds, the selection of the pieces by their distance, the rims and the Bodies that are cut.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_geometry::{Frame, Plane, Surface};
use pm_naming::{Name, Token};
use pm_numerics::{Vec2, Vec3, acos, sqrt};
use pm_topology::{BodyId, CheckScope, EdgeId, Facing, World};

use crate::boolean_tests::{block, column, cube, name_all};
use crate::pipe_cut::zone_cells;
use crate::prelude::*;
use crate::{PipeCutError, PipeCutRim, PipeCutSource};

/// The rim name of a test: `Boundary` numbered by the source, so that rims of different cells differ.
fn rim_name(_: &World, rim: PipeCutRim) -> Name {
    let n = match rim.source {
        PipeCutSource::Edge(_) => 1,
        PipeCutSource::Vertex(_) => 2,
    };
    Name::numbered(None, Token::Boundary, n)
}

/// The Edges of `body` whose both ends satisfy `on`, sorted.
fn edges_where(world: &World, body: BodyId, on: impl Fn(Vec3) -> bool) -> Vec<EdgeId> {
    let mut edges: Vec<EdgeId> = world
        .body(body)
        .edges()
        .filter(|e| e.vertices().all(|v| on(v.point())) && on(e.middle()))
        .map(|e| e.id())
        .collect();
    edges.sort_unstable();
    edges
}

/// The total area of the Faces of `bodies`.
fn area(world: &World, bodies: &[BodyId]) -> f64 {
    bodies
        .iter()
        .flat_map(|&b| {
            world
                .body(b)
                .faces()
                .map(|f| f.area().expect("converges"))
                .collect::<Vec<_>>()
        })
        .sum()
}

/// Cuts `edges` with `radius` and checks the result: valid sheets of the Bodies, the total area `expected`.
fn cut(world: &mut World, edges: &[EdgeId], radius: f64, expected: f64) -> Vec<(BodyId, Vec<BodyId>)> {
    let result = world.pipe_cut(edges, radius, rim_name).expect("a cut");
    let sheets: Vec<BodyId> = result.iter().flat_map(|(_, s)| s.iter().copied()).collect();
    name_all(world);
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
    for &s in &sheets {
        assert_eq!(world.deep_check(Some(s)), vec![], "the full check of {s:?}");
    }
    let total = area(world, &sheets);
    assert!((total - expected).abs() < 1e-5, "area {total}, expected {expected}");
    result
}

#[test]
fn a_boundary_edge_of_a_planar_sheet_cuts_a_strip_of_the_radius() {
    let mut world = World::new();
    let plane = Surface::Plane(Plane::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
    ));
    let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(u, v)| Vec2::new(u, v));
    let sheet = world
        .surface_sheet(
            plane,
            &[corners.to_vec()],
            Facing::Outward,
            Name::numbered(None, Token::Face, 1),
            Name::numbered(None, Token::Body, 1),
        )
        .expect("corners apart");
    let edge = edges_where(&world, sheet, |p| p.y.abs() < 1e-9);
    let result = cut(&mut world, &edge, 2.0, 80.0);
    assert_eq!(result, vec![(sheet, vec![sheet])]);
}

#[test]
fn a_top_edge_of_a_cube_leaves_one_sheet_with_quarter_discs_cut_from_the_ends() {
    let mut world = World::new();
    let body = cube(&mut world);
    name_all(&mut world);
    let edge = edges_where(&world, body, |p| (p.y - 10.0).abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9);
    let result = cut(&mut world, &edge, 2.0, 560.0 - 2.0 * PI);
    assert_eq!(result.len(), 1);
    assert_eq!(result[0].1.len(), 1);
}

#[test]
fn the_rim_of_a_cylinder_cuts_its_top_and_its_side() {
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = edges_where(&world, body, |p| (p.z - 10.0).abs() < 1e-9);
    cut(&mut world, &rim, 2.0, 64.0 * PI + 160.0 * PI + 100.0 * PI);
}

#[test]
fn a_circle_folds_from_its_radius() {
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = edges_where(&world, body, |p| (p.z - 10.0).abs() < 1e-9);
    for r in [10.0, 12.0] {
        match world.pipe_cut(&rim, r, rim_name) {
            Err(PipeCutError::Folds(edge, radius)) => {
                assert_eq!(edge, rim[0]);
                assert!((radius - 10.0).abs() < 1e-9, "{radius}");
            }
            other => panic!("a fold at r = {r}, got {other:?}"),
        }
    }
}

#[test]
fn a_corner_of_two_edges_of_a_cube_cuts_the_third_face_along_the_lune() {
    let mut world = World::new();
    let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    name_all(&mut world);
    // The top Edge along x at y = 10 and the vertical Edge at x = 10, y = 10.
    let mut edges = edges_where(&world, body, |p| (p.y - 10.0).abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9);
    edges.extend(edges_where(&world, body, |p| {
        (p.y - 10.0).abs() < 1e-9 && (p.x - 10.0).abs() < 1e-9
    }));
    edges.sort_unstable();
    // The Face y = 10 loses an L of width 2: 100 − 2·10 − 2·8 = 64; the top and the side x = 10 lose a strip of 20
    // each; the bottom and the Face x = 0 lose a quarter disc each; the Face y = 0 stays.
    let expected = 64.0 + 2.0 * 80.0 + 2.0 * (100.0 - PI) + 100.0;
    cut(&mut world, &edges, 2.0, expected);
}

/// The areas of the cells of the zone of `edges` and `radius`, by kind of source: the tubes, then the sphere cells,
/// each sorted.
fn cell_areas(world: &mut World, edges: &[EdgeId], radius: f64) -> (Vec<f64>, Vec<f64>) {
    let (_, sources) = zone_cells(world, edges, radius).expect("a zone");
    let (mut tubes, mut spheres) = (Vec::new(), Vec::new());
    for (&face, source) in &sources {
        let area = world.face(face).area().expect("converges");
        match source {
            PipeCutSource::Edge(_) => tubes.push(area),
            PipeCutSource::Vertex(_) => spheres.push(area),
        }
    }
    tubes.sort_by(f64::total_cmp);
    spheres.sort_by(f64::total_cmp);
    (tubes, spheres)
}

/// Asserts that `got` are the areas `expected`, in order.
fn assert_areas(got: &[f64], expected: &[f64]) {
    assert_eq!(got.len(), expected.len(), "{got:?} instead of {expected:?}");
    for (g, e) in got.iter().zip(expected) {
        assert!((g - e).abs() < 1e-6, "{got:?} instead of {expected:?}");
    }
}

#[test]
fn three_edges_at_a_cube_corner_give_three_tubes_an_octant_and_three_hemispheres() {
    let mut world = World::new();
    let body = cube(&mut world);
    name_all(&mut world);
    let corner = Vec3::new(10.0, 10.0, 10.0);
    let mut edges = edges_where(&world, body, |p| {
        [p.x - corner.x, p.y - corner.y, p.z - corner.z]
            .iter()
            .filter(|d| d.abs() < 1e-9)
            .count()
            >= 2
    });
    edges.sort_unstable();
    assert_eq!(edges.len(), 3);
    let (tubes, spheres) = cell_areas(&mut world, &edges, 2.0);
    // A Cylinder of radius 2 and length 10 per Edge; the octant behind all three at the corner, a hemisphere at each
    // free end.
    assert_areas(&tubes, &[40.0 * PI; 3]);
    assert_areas(&spheres, &[2.0 * PI, 8.0 * PI, 8.0 * PI, 8.0 * PI]);
}

#[test]
fn a_closed_circle_is_one_tube_without_a_sphere_cell() {
    let mut world = World::new();
    let body = column(&mut world, 1, 0.0, 0.0, 10.0, 0.0, 10.0);
    name_all(&mut world);
    let rim = edges_where(&world, body, |p| (p.z - 10.0).abs() < 1e-9);
    let (tubes, spheres) = cell_areas(&mut world, &rim, 2.0);
    // The ring Torus of R = 10 and r = 2.
    assert_areas(&tubes, &[4.0 * PI * PI * 10.0 * 2.0]);
    assert!(spheres.is_empty());
}

#[test]
fn a_face_narrower_than_twice_the_radius_between_chosen_edges_is_removed() {
    let mut world = World::new();
    let body = cube(&mut world);
    name_all(&mut world);
    let top = edges_where(&world, body, |p| (p.z - 10.0).abs() < 1e-9);
    // Every point of the top lies within 6 of one of its Edges; each side loses the strip of height 6 along it.
    cut(&mut world, &top, 6.0, 100.0 + 4.0 * 40.0);
}

#[test]
fn every_body_with_a_chosen_edge_is_cut_by_the_zone_of_all_of_them_and_no_other() {
    let mut world = World::new();
    let a = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
    let b = block(&mut world, 2, Vec3::new(12.0, 0.0, 0.0), Vec3::new(22.0, 10.0, 10.0));
    let c = block(&mut world, 3, Vec3::new(0.0, 11.0, 0.0), Vec3::new(10.0, 21.0, 10.0));
    name_all(&mut world);
    let along_y_at = |x: f64| move |p: Vec3| (p.x - x).abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9;
    let mut edges = edges_where(&world, a, along_y_at(10.0));
    edges.extend(edges_where(&world, b, along_y_at(22.0)));
    edges.sort_unstable();
    let r = 3.0;
    // a: a strip of 3 off the top and off the side x = 10, a quarter disc off each end.
    let of_a = 600.0 - 60.0 - 2.0 * (PI * r * r / 4.0);
    // b, by its own Edge: likewise at x = 22. By the Edge of a at the distance 2 from its side x = 12: the strip of
    // height √5 off that side, the strip of 1 off the top, and off each end the half of the segment of the circle of 3
    // beyond its chord at 2.
    let segment = r * r * acos(2.0 / r) - 2.0 * sqrt(r * r - 4.0);
    let of_b = 600.0 - 60.0 - 2.0 * (PI * r * r / 4.0) - 10.0 * sqrt(5.0) - 10.0 - segment;
    let result = cut(&mut world, &edges, r, of_a + of_b);
    assert_eq!(result.iter().map(|(body, _)| *body).collect::<Vec<_>>(), vec![a, b]);
    // c lies within 1 of the end of the Edge of a and is not touched.
    assert_eq!(world.body(c).faces().count(), 6);
    assert!((area(&world, &[c]) - 600.0).abs() < 1e-9);
}
