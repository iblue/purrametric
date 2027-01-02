//! Tests of the revolution and the sweep along a path: every surface a turn sweeps, profiles that touch the axis
//! in a vertex or an edge, full and partial turns, paths of lines and arcs, open and closed, and the failures; each
//! result checked, tessellated and measured against its volume by the theorem of Pappus.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_analysis::prelude::*;
use pm_face_algorithms::Convexity;
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::Hints;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, CurveEval, Frame, Line, PCurveEval, Surface};
use pm_naming::{Name, Token};
use pm_numerics::{Transform, Vec3, sin, tan};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, CheckScope, Closedness, Direction, EdgeId, FaceId, World};

use crate::boolean_tests::name_all;
use crate::local_sweep_tests::keep;
use crate::prelude::*;
use crate::tests::{assert_mesh_encloses, circle, entity, name, name_edges_and_vertices, segment, sheet};
use crate::{FaceImage, ProfileLoop, ProfileSegment, SweepCell, SweepEnd, SweepError, SweepOrientation, SweepPath};

/// The axis of the revolutions: the y axis, in the ground plane of the profiles.
pub(crate) fn y_axis() -> Line {
    Line::new(Vec3::ZERO, Vec3::Y)
}

/// The closed polygon through `corners` in the ground plane, counterclockwise seen from +z.
pub(crate) fn polygon(corners: &[Vec3]) -> ProfileLoop {
    let n = corners.len();
    let segments = (0..n)
        .map(|i| segment(corners[i], corners[(i + 1) % n], i as u32 + 1))
        .collect();
    ProfileLoop {
        segments,
        corners: corners.to_vec(),
    }
}

/// The half disc of radius `r` about the origin on the side x ≥ 0: the arc counterclockwise from (0, −r) to (0, r),
/// then the diameter down the axis.
pub(crate) fn half_disc(r: f64) -> ProfileLoop {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let (bottom, top) = (Vec3::new(0.0, -r, 0.0), Vec3::new(0.0, r, 0.0));
    ProfileLoop {
        segments: vec![
            ProfileSegment {
                curve: Curve::Circle(Circle::new(frame, r)),
                t0: -FRAC_PI_2,
                t1: FRAC_PI_2,
                direction: Direction::Along,
                name: entity(1),
            },
            segment(top, bottom, 2),
        ],
        corners: vec![bottom, top],
    }
}

/// Names the faces after their cell: a side face after the edge of the profile and the segment of the path, the caps
/// by their end; edges and vertices implicit.
pub(crate) fn by_cell(world: &World, cell: SweepCell) -> Option<Name> {
    let feature = name(Token::Sweep, 1);
    match cell {
        SweepCell::Side(e, k) => {
            let source = world.edge(e).name().cloned().expect("the edges of a profile are named");
            let segment = name(Token::Arc, k + 1);
            Some(Name::created(feature, Token::Side, vec![source, segment]))
        }
        SweepCell::Cap(_, SweepEnd::Start) => Some(Name::created(feature, Token::Start, vec![])),
        SweepCell::Cap(_, SweepEnd::End) => Some(Name::created(feature, Token::End, vec![])),
        _ => None,
    }
}

/// Removes the profile, checks the topology, names and deep-checks the result, tessellates it (see
/// [`assert_mesh_encloses`]) and returns its exact volume and the number of its faces.
pub(crate) fn checked(world: &mut World, profile: BodyId, solid: BodyId) -> (f64, usize) {
    world.remove_body(profile);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_edges_and_vertices(world);
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
    assert_eq!(world.deep_check(None), vec![]);
    let body = world.body(solid);
    assert_eq!(body.outer_shell().expect("a shell").closedness(), Closedness::Closed);
    let volume = body.mass_properties(1e-10).expect("converges").volume;
    assert_mesh_encloses(world, solid, volume);
    (volume, body.faces().count())
}

/// Revolves `profile` about the y axis by `angle` and returns the volume and the number of faces of the checked
/// result.
fn revolved(profile: &[ProfileLoop], angle: f64) -> (f64, usize) {
    let mut world = World::new();
    let sheet = sheet(&mut world, profile);
    let solid = world
        .revolve(sheet, &y_axis(), angle, name(Token::Body, 2), by_cell)
        .expect("a solid of revolution");
    checked(&mut world, sheet, solid)
}

pub(crate) fn assert_volume(volume: f64, exact: f64) {
    assert!(
        (volume - exact).abs() <= 1e-8 * exact,
        "volume {volume} against {exact}"
    );
}

#[test]
fn a_rectangle_off_the_axis_becomes_a_tube_or_a_piece_of_it() {
    let profile = polygon(&[
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(3.0, 0.0, 0.0),
        Vec3::new(3.0, 2.0, 0.0),
        Vec3::new(1.0, 2.0, 0.0),
    ]);
    let tube = PI * (9.0 - 1.0) * 2.0;
    let (volume, faces) = revolved(std::slice::from_ref(&profile), TAU);
    assert_volume(volume, tube);
    assert_eq!(faces, 4, "two cylinders and two rings, no caps");
    for angle in [FRAC_PI_2, PI, 5.0] {
        let (volume, faces) = revolved(std::slice::from_ref(&profile), angle);
        assert_volume(volume, tube * angle / TAU);
        assert_eq!(faces, 6);
    }
}

#[test]
fn a_rectangle_on_the_axis_becomes_a_cylinder_and_its_edge_on_the_axis_no_face() {
    let profile = polygon(&[
        Vec3::ZERO,
        Vec3::new(2.0, 0.0, 0.0),
        Vec3::new(2.0, 1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    ]);
    let cylinder = PI * 4.0;
    let (volume, faces) = revolved(std::slice::from_ref(&profile), TAU);
    assert_volume(volume, cylinder);
    assert_eq!(faces, 3);
    let (volume, faces) = revolved(&[profile], 2.0);
    assert_volume(volume, cylinder * 2.0 / TAU);
    assert_eq!(faces, 5, "the caps share the edge on the axis");
}

#[test]
fn a_half_disc_becomes_a_sphere_or_a_wedge_with_vertices_at_the_poles() {
    let sphere = 4.0 / 3.0 * PI * 8.0;
    for (angle, count) in [(TAU, 1), (2.0, 3), (4.0, 3)] {
        let mut world = World::new();
        let profile = sheet(&mut world, &[half_disc(2.0)]);
        let solid = world
            .revolve(profile, &y_axis(), angle, name(Token::Body, 2), by_cell)
            .expect("a sphere");
        let (volume, faces) = checked(&mut world, profile, solid);
        assert_volume(volume, sphere * angle / TAU);
        assert_eq!(faces, count);
        let spheres = world
            .body(solid)
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Sphere(_)))
            .count();
        assert_eq!(spheres, 1);
        assert_eq!(world.vertices().live(), if angle == TAU { 0 } else { 2 });
    }
}

/// The half annulus between the radii `inner` < `outer` about the origin on the side x ≥ 0: the outer arc
/// counterclockwise from (0, −outer) to (0, outer), down the axis, the inner arc clockwise back to (0, −inner), down
/// the axis. Its loop touches the axis in two edges with a piece on either side.
fn half_annulus(inner: f64, outer: f64) -> ProfileLoop {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let at = |y: f64| Vec3::new(0.0, y, 0.0);
    let arc = |r: f64, direction: Direction, n: u32| ProfileSegment {
        curve: Curve::Circle(Circle::new(frame, r)),
        t0: -FRAC_PI_2,
        t1: FRAC_PI_2,
        direction,
        name: entity(n),
    };
    ProfileLoop {
        segments: vec![
            arc(outer, Direction::Along, 1),
            segment(at(outer), at(inner), 2),
            arc(inner, Direction::Against, 3),
            segment(at(-inner), at(-outer), 4),
        ],
        corners: vec![at(-outer), at(outer), at(inner), at(-inner)],
    }
}

/// Revolves `profile` about the y axis by `angle` and returns the checked result's volume and per shell, outer
/// first, the number of its faces.
fn revolved_shells(profile: &[ProfileLoop], angle: f64) -> (f64, Vec<usize>) {
    let mut world = World::new();
    let sheet = sheet(&mut world, profile);
    let solid = world
        .revolve(sheet, &y_axis(), angle, name(Token::Body, 2), by_cell)
        .expect("a solid of revolution");
    let (volume, _) = checked(&mut world, sheet, solid);
    let body = world.body(solid);
    for (i, shell) in body.shells().enumerate() {
        assert_eq!(shell.closedness(), Closedness::Closed);
        assert_eq!(
            shell.points_outward(None),
            i == 0,
            "only the outer shell points outwards"
        );
    }
    (volume, body.shells().map(|s| s.faces().count()).collect())
}

#[test]
fn a_half_annulus_turned_about_its_diameter_becomes_a_sphere_around_a_spherical_cavity() {
    let shell = 4.0 / 3.0 * PI * (27.0 - 8.0);
    let (volume, shells) = revolved_shells(&[half_annulus(2.0, 3.0)], TAU);
    assert_volume(volume, shell);
    assert_eq!(shells, vec![1, 1], "the outer sphere, then the cavity");
    // A part of a turn: the caps join both spheres into one shell.
    let (volume, shells) = revolved_shells(&[half_annulus(2.0, 3.0)], PI);
    assert_volume(volume, shell / 2.0);
    assert_eq!(shells, vec![4]);
}

#[test]
fn a_full_turn_of_a_rectangle_with_a_hole_has_a_ring_shaped_cavity() {
    let rectangle = polygon(&[
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(4.0, 3.0, 0.0),
        Vec3::new(1.0, 3.0, 0.0),
    ]);
    let hole = circle(Vec3::new(2.5, 1.5, 0.0), 0.5, Direction::Against);
    let tube = PI * (16.0 - 1.0) * 3.0;
    let torus = 2.0 * PI * PI * 2.5 * 0.25;
    let (volume, shells) = revolved_shells(&[rectangle.clone(), hole.clone()], TAU);
    assert_volume(volume, tube - torus);
    assert_eq!(shells, vec![4, 1], "two cylinders and two rings around a torus");
    let (volume, shells) = revolved_shells(&[rectangle, hole], 2.0);
    assert_volume(volume, (tube - torus) * 2.0 / TAU);
    assert_eq!(shells, vec![7]);
}

#[test]
fn a_triangle_on_the_axis_becomes_a_cone() {
    let profile = polygon(&[Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 3.0, 0.0)]);
    let cone = PI * 4.0 * 3.0 / 3.0;
    for (angle, count) in [(TAU, 2), (1.0, 4)] {
        let (volume, faces) = revolved(std::slice::from_ref(&profile), angle);
        assert_volume(volume, cone * angle / TAU);
        assert_eq!(faces, count);
    }
}

#[test]
fn a_circle_becomes_a_torus_without_any_edge() {
    let profile = circle(Vec3::new(3.0, 0.0, 0.0), 1.0, Direction::Along);
    let torus = 2.0 * PI * PI * 3.0;
    let mut world = World::new();
    let sheet = sheet(&mut world, std::slice::from_ref(&profile));
    let solid = world
        .revolve(sheet, &y_axis(), TAU, name(Token::Body, 2), by_cell)
        .expect("a torus");
    let (volume, faces) = checked(&mut world, sheet, solid);
    assert_volume(volume, torus);
    assert_eq!((faces, world.edges().live()), (1, 0));
    let (volume, faces) = revolved(&[profile], 3.0);
    assert_volume(volume, torus * 3.0 / TAU);
    assert_eq!(faces, 3);
}

#[test]
fn turning_the_other_way_mirrors_the_result() {
    let profile = polygon(&[
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(2.0, 0.0, 0.0),
        Vec3::new(2.0, 1.0, 0.0),
    ]);
    for axis in [y_axis(), Line::new(Vec3::ZERO, -Vec3::Y)] {
        let mut world = World::new();
        let sheet = sheet(&mut world, std::slice::from_ref(&profile));
        let solid = world
            .revolve(sheet, &axis, 1.5, name(Token::Body, 2), by_cell)
            .expect("a wedge");
        let (volume, faces) = checked(&mut world, sheet, solid);
        // The centroid of the triangle lies at x = 5/3, its area is 1/2.
        assert_volume(volume, 0.5 * 5.0 / 3.0 * 1.5);
        assert_eq!(faces, 5);
    }
}

#[test]
fn a_turn_short_of_a_full_one_by_less_than_the_minimum_size_is_a_full_turn() {
    // At the corner farthest from the axis, x = 3, the gap of the angle ε is 3 ε against the minimum size 10⁻⁴.
    let profile = polygon(&[
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(3.0, 0.0, 0.0),
        Vec3::new(3.0, 2.0, 0.0),
        Vec3::new(1.0, 2.0, 0.0),
    ]);
    let tube = PI * (9.0 - 1.0) * 2.0;
    let (full, faces) = revolved(std::slice::from_ref(&profile), TAU);
    assert_eq!(faces, 4);
    let (closed, faces) = revolved(std::slice::from_ref(&profile), TAU - 1e-5);
    assert_eq!((closed, faces), (full, 4), "the same as the full turn");
    // Wider at the far corner than the minimum size, though narrower at the near one: the ends stay.
    let (volume, faces) = revolved(std::slice::from_ref(&profile), TAU - 5e-5);
    assert_eq!(faces, 6);
    assert_volume(volume, tube * (TAU - 5e-5) / TAU);
}

#[test]
fn failures_of_the_revolution() {
    let mut world = World::new();
    let across = sheet(
        &mut world,
        &[polygon(&[
            Vec3::new(-1.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(1.0, 1.0, 0.0),
        ])],
    );
    let crossing = world.revolve(across, &y_axis(), 1.0, name(Token::Body, 2), by_cell);
    assert_eq!(crossing, Err(SweepError::CrossesAxis(0)));
    // An axis off the plane moves the points of the profile along its plane on the line x = 0, across the triangle.
    let tilted = Line::new(Vec3::ZERO, Vec3::new(0.0, 0.6, 0.8));
    let off = world.revolve(across, &tilted, 1.0, name(Token::Body, 2), by_cell);
    assert_eq!(off, Err(SweepError::CrossesAxis(0)));
    let ring = sheet(&mut world, &[circle(Vec3::new(3.0, 0.0, 0.0), 1.0, Direction::Along)]);
    let short = world.revolve(ring, &y_axis(), 1e-6, name(Token::Body, 2), by_cell);
    assert!(matches!(short, Err(SweepError::TooShort(_))), "{short:?}");
    assert_eq!(world.bodies().live(), 2, "a failure leaves nothing behind");
}

/// The unit square about the origin in the ground plane.
fn square() -> ProfileLoop {
    polygon(&[
        Vec3::new(-0.5, -0.5, 0.0),
        Vec3::new(0.5, -0.5, 0.0),
        Vec3::new(0.5, 0.5, 0.0),
        Vec3::new(-0.5, 0.5, 0.0),
    ])
}

/// The segment of a line from `a` to `b`.
pub(crate) fn straight(a: Vec3, b: Vec3) -> ChainPiece {
    let d = b - a;
    ChainPiece::new(
        Curve::Line(Line::new(a, d * (1.0 / d.length()))),
        0.0,
        d.length(),
        false,
    )
}

/// The arc about `centre` with the axis `axis` from `from` by `angle`, counterclockwise about the axis.
pub(crate) fn arc(centre: Vec3, axis: Vec3, from: Vec3, angle: f64) -> ChainPiece {
    let frame = Frame::new(centre, axis, from - centre).expect("not parallel");
    ChainPiece::new(
        Curve::Circle(Circle::new(frame, (from - centre).length())),
        0.0,
        angle,
        false,
    )
}

/// Sweeps the unit square along `path` and returns the volume and the number of faces of the checked result.
fn swept(path: &SweepPath) -> (f64, usize) {
    let mut world = World::new();
    let profile = sheet(&mut world, &[square()]);
    let solid = world
        .sweep(profile, path, name(Token::Body, 2), by_cell)
        .expect("a swept solid");
    let smooth = world.edges().iter().filter(|(_, e)| e.is_smooth()).count();
    let joints = match (path.chain.is_closed(), path.chain.pieces().len()) {
        (true, 1) => 0,
        (true, n) => n,
        (false, n) => n - 1,
    };
    assert_eq!(smooth, 4 * joints, "the copies between two segments are smooth");
    checked(&mut world, profile, solid)
}

#[test]
fn a_square_along_a_line_a_bend_and_a_line_keeps_its_area_along_the_path() {
    // Up from the profile, a quarter turn about the axis through (3, 0, 2) along y towards +x, then along +x.
    let path = SweepPath::planar(
        CurveChain::new(
            vec![
                straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)),
                arc(Vec3::new(3.0, 0.0, 2.0), Vec3::Y, Vec3::new(0.0, 0.0, 2.0), FRAC_PI_2),
                straight(Vec3::new(3.0, 0.0, 5.0), Vec3::new(5.0, 0.0, 5.0)),
            ],
            false,
        ),
        Vec3::Y,
        0.0,
    )
    .expect("a path of curves with their spines");
    let (volume, faces) = swept(&path);
    assert_volume(volume, 2.0 + 3.0 * FRAC_PI_2 + 2.0);
    assert_eq!(faces, 4 * 3 + 2);
}

#[test]
fn the_place_along_a_path_carries_its_start_to_the_point_with_the_tangent_of_the_path() {
    let path = SweepPath::planar(
        CurveChain::new(
            vec![
                straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)),
                arc(Vec3::new(3.0, 0.0, 2.0), Vec3::Y, Vec3::new(0.0, 0.0, 2.0), FRAC_PI_2),
            ],
            false,
        ),
        Vec3::Y,
        0.0,
    )
    .expect("a path of curves with their spines");
    let (start, up) = (Vec3::ZERO, Vec3::Z);
    // At the start nothing moves, half way up the line only a translation.
    assert_eq!(path.place_at(0, 0.0).expect("a line").apply_point(start), start);
    let on_line = path.place_at(0, 1.0).expect("a line");
    assert!(on_line.apply_point(start).dist(Vec3::new(0.0, 0.0, 1.0)) < 1e-12);
    // In the arc the turn up to the point, also for a segment run against its curve.
    let on_arc = path.place_at(1, FRAC_PI_2 / 2.0).expect("a circle");
    let segment = &path.chain.pieces()[1];
    let point = segment.curve.eval(FRAC_PI_2 / 2.0);
    assert!(on_arc.apply_point(start).dist(point) < 1e-12);
    assert!(
        on_arc
            .apply_vector(up)
            .dist(segment.curve.derivative(FRAC_PI_2 / 2.0) * (1.0 / 3.0))
            < 1e-12
    );
    let against = ChainPiece {
        reversed: true,
        ..segment.clone()
    };
    let back = SweepPath::planar(CurveChain::new(vec![against], false), Vec3::Y, 0.0)
        .expect("a path of curves with their spines");
    let from = segment.curve.eval(FRAC_PI_2);
    let halfway = back.place_at(0, FRAC_PI_2 / 2.0).expect("a circle");
    assert!(halfway.apply_point(from).dist(point) < 1e-12);
}

#[test]
fn the_pieces_of_a_path_add_up_to_the_sweep_along_it() {
    let path = SweepPath::planar(
        CurveChain::new(
            vec![
                straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)),
                arc(Vec3::new(3.0, 0.0, 2.0), Vec3::Y, Vec3::new(0.0, 0.0, 2.0), FRAC_PI_2),
                straight(Vec3::new(3.0, 0.0, 5.0), Vec3::new(5.0, 0.0, 5.0)),
            ],
            false,
        ),
        Vec3::Y,
        0.0,
    )
    .expect("a path of curves with their spines");
    let (whole, _) = swept(&path);
    let pieces = path.pieces().expect("lines and arcs");
    assert_eq!(pieces.len(), 4);
    assert_eq!(
        pieces.iter().map(|p| p.segments.clone()).collect::<Vec<_>>(),
        vec![vec![0], vec![0, 1], vec![1, 2], vec![2]]
    );
    let length = |p: &SweepPath| p.chain.length().expect("finite");
    let total: f64 = pieces.iter().map(|p| length(&p.path)).sum();
    assert_volume(total, whole);
    // Each piece starts where the whole path passes the middle of the segment before it.
    let middle = path.place_at(1, FRAC_PI_2 / 2.0).expect("a circle");
    assert_eq!(pieces[2].place, middle);
    // A closed path of n segments has n pieces, the last around the joint at its start.
    let ring = SweepPath::planar(
        CurveChain::new(
            vec![
                arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, PI),
                arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::new(6.0, 0.0, 0.0), PI),
            ],
            true,
        ),
        Vec3::Y,
        0.0,
    )
    .expect("a path of curves with their spines");
    let around = ring.pieces().expect("arcs");
    assert_eq!(
        around.iter().map(|p| p.segments.clone()).collect::<Vec<_>>(),
        vec![vec![0, 1], vec![1, 0]]
    );
}

#[test]
fn a_closed_path_has_no_caps() {
    let ring = SweepPath::planar(
        CurveChain::new(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true),
        Vec3::Y,
        0.0,
    )
    .expect("a path of curves with their spines");
    let (volume, faces) = swept(&ring);
    assert_volume(volume, TAU * 3.0);
    assert_eq!(faces, 4);
    // A stadium: up, a half turn over to x = 2, down, a half turn back.
    let stadium = SweepPath::planar(
        CurveChain::new(
            vec![
                straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)),
                arc(Vec3::new(1.0, 0.0, 2.0), Vec3::Y, Vec3::new(0.0, 0.0, 2.0), PI),
                straight(Vec3::new(2.0, 0.0, 2.0), Vec3::new(2.0, 0.0, 0.0)),
                arc(Vec3::new(1.0, 0.0, 0.0), Vec3::Y, Vec3::new(2.0, 0.0, 0.0), PI),
            ],
            true,
        ),
        Vec3::Y,
        0.0,
    )
    .expect("a path of curves with their spines");
    let (volume, faces) = swept(&stadium);
    assert_volume(volume, 4.0 + TAU);
    assert_eq!(faces, 16);
}

/// The path through `points` in the plane y = 0, open or closed, its segments the lines between them.
fn polyline(points: &[Vec3], closed: bool) -> SweepPath {
    let n = points.len();
    let ends = if closed { n } else { n - 1 };
    in_xz(
        (0..ends).map(|i| straight(points[i], points[(i + 1) % n])).collect(),
        closed,
    )
}

/// The copies on the plane through `corner` with the normal along `normal` in `world`: the edges all of whose points
/// lie on it, by the kind of their curve.
fn copies_on_plane(world: &World, solid: BodyId, corner: Vec3, normal: Vec3) -> Vec<&'static str> {
    let m = normal * (1.0 / normal.length());
    let body = world.body(solid);
    let mut kinds: Vec<&'static str> = body
        .edges()
        .filter(|e| {
            (0..=8).all(|k| {
                let t = e.t0() + (e.t1() - e.t0()) * f64::from(k) / 8.0;
                (e.curve().eval(t) - corner).dot(m).abs() < 1e-9
            })
        })
        .map(|e| e.curve().variant_name())
        .collect();
    kinds.sort_unstable();
    kinds
}

#[test]
fn a_profile_around_a_corner_meets_itself_on_the_plane_that_halves_the_angle() {
    // Up 2 along z and on 2 along x: the mitre lies on the plane through (0, 0, 2) with the normal (1, 0, 1). A
    // profile about the path loses as much inside the corner as it gains outside: the area times the length.
    let elbow = polyline(&[Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0), Vec3::new(2.0, 0.0, 2.0)], false);
    let corner = Vec3::new(0.0, 0.0, 2.0);
    let mitre = Vec3::new(1.0, 0.0, 1.0);
    let mut world = World::new();
    let profile = sheet(&mut world, &[square()]);
    let solid = world
        .sweep(profile, &elbow, name(Token::Body, 2), by_cell)
        .expect("a mitred elbow");
    assert_eq!(copies_on_plane(&world, solid, corner, mitre), vec!["Line"; 4]);
    assert_eq!(
        world.edges().iter().filter(|(_, e)| e.is_smooth()).count(),
        0,
        "a corner is no smooth joint"
    );
    let (volume, faces) = checked(&mut world, profile, solid);
    assert_volume(volume, 4.0);
    assert_eq!(faces, 10, "four sides per segment and two caps");
    // A circle meets itself in an ellipse with the semi-axes r · √2 and r.
    let mut world = World::new();
    let profile = sheet(&mut world, &[circle(Vec3::ZERO, 0.5, Direction::Along)]);
    let solid = world
        .sweep(profile, &elbow, name(Token::Body, 2), by_cell)
        .expect("a mitred pipe");
    assert_eq!(copies_on_plane(&world, solid, corner, mitre), vec!["Ellipse"]);
    let (volume, faces) = checked(&mut world, profile, solid);
    assert_volume(volume, PI * 0.25 * 4.0);
    assert_eq!(faces, 4, "a cylinder per segment and two caps");
}

#[test]
fn a_profile_off_the_path_around_a_corner_keeps_its_place_in_the_frame() {
    // The square moved by 0.3 along x lies inside the corner: each segment holds the prism of the area times the
    // travel of its centroid, from its plane where the path starts to the mitre and on to the end.
    let elbow = polyline(&[Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0), Vec3::new(2.0, 0.0, 2.0)], false);
    let (volume, faces, smooth, _) = sweep_checked(&[square_at(0.3)], &elbow).expect("a mitred elbow off the path");
    assert_volume(volume, (2.0 - 0.3) + (2.0 - 0.3));
    assert_eq!((faces, smooth), (10, 0));
}

#[test]
fn a_profile_around_a_closed_polygon_is_mitred_at_every_corner_also_at_its_start() {
    // A square path of side 4 in the plane y = 0, started at a corner: a picture frame of 16 sides and no caps.
    let frame = polyline(
        &[
            Vec3::ZERO,
            Vec3::new(0.0, 0.0, 4.0),
            Vec3::new(4.0, 0.0, 4.0),
            Vec3::new(4.0, 0.0, 0.0),
        ],
        true,
    );
    let (volume, faces, smooth, _) = sweep_checked(&[square()], &frame).expect("a picture frame");
    assert_volume(volume, 16.0);
    assert_eq!((faces, smooth), (16, 0));
}

#[test]
fn mitres_that_cross_within_the_profile_or_a_path_that_runs_back_fail() {
    // A turn back by two right angles 0.2 apart: the two mitres cross inside the square of side 1.
    let hairpin = polyline(
        &[
            Vec3::ZERO,
            Vec3::new(0.0, 0.0, 2.0),
            Vec3::new(0.2, 0.0, 2.0),
            Vec3::new(0.2, 0.0, 0.0),
        ],
        false,
    );
    assert!(matches!(
        sweep_checked(&[square()], &hairpin).err(),
        Some(SweepError::TooShort(_))
    ));
    // Two right angles the other way, an offset step: the mitres are parallel and every point travels 0.2.
    let step = polyline(
        &[
            Vec3::ZERO,
            Vec3::new(0.0, 0.0, 2.0),
            Vec3::new(0.2, 0.0, 2.0),
            Vec3::new(0.2, 0.0, 4.0),
        ],
        false,
    );
    let (volume, ..) = sweep_checked(&[square()], &step).expect("an offset step");
    assert_volume(volume, 4.2);
    let back = polyline(&[Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0), Vec3::new(0.0, 0.0, 1.0)], false);
    assert_eq!(sweep_checked(&[square()], &back).err(), Some(SweepError::PathCorner(1)));
    // A corner next to a bend has no mitre on the surfaces the segments already have.
    let bent = in_xz(
        vec![
            straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)),
            arc(Vec3::new(0.0, 0.0, 5.0), Vec3::Y, Vec3::new(0.0, 0.0, 2.0), FRAC_PI_2),
        ],
        false,
    );
    assert_eq!(sweep_checked(&[square()], &bent).err(), Some(SweepError::PathCorner(1)));
}

#[test]
fn the_place_after_a_corner_is_turned_by_its_angle() {
    let elbow = polyline(&[Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0), Vec3::new(2.0, 0.0, 2.0)], false);
    let place = elbow.place_at(1, 1.0).expect("a line after a corner");
    assert!(place.apply_point(Vec3::ZERO).dist(Vec3::new(1.0, 0.0, 2.0)) < 1e-12);
    assert!(
        place.apply_vector(Vec3::Z).dist(Vec3::X) < 1e-12,
        "the normal of the profile turns with the path"
    );
}

#[test]
fn failures_of_the_sweep_along_a_path() {
    let mut world = World::new();
    let profile = sheet(&mut world, &[square()]);
    // A bend whose axis runs through the square.
    let tight = SweepPath::planar(
        CurveChain::new(
            vec![
                straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)),
                arc(Vec3::new(0.3, 0.0, 2.0), Vec3::Y, Vec3::new(0.0, 0.0, 2.0), FRAC_PI_2),
            ],
            false,
        ),
        Vec3::Y,
        0.0,
    )
    .expect("a path of curves with their spines");
    let result = world.sweep(profile, &tight, name(Token::Body, 2), by_cell);
    assert_eq!(result, Err(SweepError::CrossesAxis(1)));
    assert_eq!(world.bodies().live(), 1, "a failure leaves nothing behind");
}

/// `path` with the twist `rate` in radians per length.
pub(crate) fn with_twist(path: &SweepPath, rate: f64) -> SweepPath {
    SweepPath {
        twist: rate,
        ..path.clone()
    }
}

/// The path of `segments` in the plane y = 0.
pub(crate) fn in_xz(segments: Vec<ChainPiece>, closed: bool) -> SweepPath {
    SweepPath::planar(CurveChain::new(segments, closed), Vec3::Y, 0.0).expect("a path of curves with their spines")
}

/// The length of the path.
fn path_length(path: &SweepPath) -> f64 {
    path.chain
        .pieces()
        .iter()
        .map(|s| s.curve.length(s.t0, s.t1).expect("converges"))
        .sum()
}

/// The checked volume, the number of faces and of smooth edges, and the surfaces of the faces of a sweep.
type Checked = (f64, usize, usize, Vec<Surface>);

/// Sweeps `profile` along `path`: the checked result ([`Checked`]), or the failure.
fn sweep_checked(profile: &[ProfileLoop], path: &SweepPath) -> Result<Checked, SweepError> {
    let mut world = World::new();
    let sheet = sheet(&mut world, profile);
    let solid = world.sweep(sheet, path, name(Token::Body, 2), by_cell)?;
    let smooth = world.edges().iter().filter(|(_, e)| e.is_smooth()).count();
    let surfaces = world.body(solid).faces().map(|f| f.surface().clone()).collect();
    let (volume, faces) = checked(&mut world, sheet, solid);
    Ok((volume, faces, smooth, surfaces))
}

/// The unit square about (x, 0, 0) in the ground plane.
fn square_at(x: f64) -> ProfileLoop {
    polygon(&[
        Vec3::new(x - 0.5, -0.5, 0.0),
        Vec3::new(x + 0.5, -0.5, 0.0),
        Vec3::new(x + 0.5, 0.5, 0.0),
        Vec3::new(x - 0.5, 0.5, 0.0),
    ])
}

#[test]
fn a_square_twisted_along_a_line_keeps_the_volume_of_cavalieri() {
    let path = in_xz(vec![straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 3.0))], false);
    for angle in [FRAC_PI_2, 4.0 * PI] {
        let (volume, faces, _, surfaces) =
            sweep_checked(&[square()], &with_twist(&path, angle / 3.0)).expect("a twisted prism");
        assert_volume(volume, 3.0);
        assert_eq!(faces, 6);
        assert_eq!(surfaces.iter().filter(|s| matches!(s, Surface::Sweep(_))).count(), 4);
    }
}

#[test]
fn a_circle_about_a_twisted_path_sweeps_a_cylinder() {
    let path = in_xz(vec![straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 3.0))], false);
    let ring = circle(Vec3::ZERO, 0.5, Direction::Along);
    let (volume, _, _, surfaces) = sweep_checked(&[ring], &with_twist(&path, 0.7)).expect("a cylinder");
    assert_volume(volume, PI * 0.25 * 3.0);
    assert!(surfaces.iter().any(|s| matches!(s, Surface::Cylinder(_))));
}

#[test]
fn an_arc_with_twist_has_the_volume_of_the_turned_centroid() {
    // About the axis through (3, 0, 0) along y, up from the origin: N = B × T points at the centre, κ = 1/3.
    let path = in_xz(
        vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, FRAC_PI_2)],
        false,
    );
    let (length, kappa, centroid, rate) = (3.0 * FRAC_PI_2, 1.0 / 3.0, 0.3, 0.5);
    let (volume, ..) = sweep_checked(&[square_at(centroid)], &with_twist(&path, rate)).expect("a twisted bend");
    // V = ∫ A·(1 − κ·x̄(s)) ds with x̄(s) = x̄0 · cos(rate · s).
    let exact = length - kappa * centroid * pm_numerics::sin(rate * length) / rate;
    assert_volume(volume, exact);
}

#[test]
fn the_edges_of_an_oblique_profile_can_meet_the_same_bend_with_different_continuity() {
    // The line reaches the bend at slope two in the XZ plane. Rotating about Y leaves
    // both walls of constant Y planar. The other two walls turn at the joint.
    let joint = Vec3::new(1.0, 0.0, 2.0);
    let centre = Vec3::new(5.0, 0.0, 0.0);
    let path = in_xz(
        vec![straight(Vec3::ZERO, joint), arc(centre, Vec3::Y, joint, FRAC_PI_2)],
        false,
    );
    let (_, _, smooth, _) = sweep_checked(&[square()], &path).expect("a line tangent to the circular bend");
    assert_eq!(smooth, 2, "only the two walls of constant Y are tangent at the joint");
}

#[test]
fn a_line_a_bend_and_a_line_with_twist_are_not_smooth_at_the_joints() {
    let path = in_xz(
        vec![
            straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)),
            arc(Vec3::new(3.0, 0.0, 2.0), Vec3::Y, Vec3::new(0.0, 0.0, 2.0), FRAC_PI_2),
            straight(Vec3::new(3.0, 0.0, 5.0), Vec3::new(5.0, 0.0, 5.0)),
        ],
        false,
    );
    let (volume, faces, smooth, _) = sweep_checked(&[square()], &with_twist(&path, 0.4)).expect("a twisted path");
    assert_volume(volume, path_length(&path));
    assert_eq!(faces, 4 * 3 + 2);
    assert_eq!(
        smooth, 0,
        "the side faces kink where the curvature of a twisted path jumps"
    );
    let (_, _, smooth, _) = sweep_checked(&[square()], &path).expect("a path without twist");
    assert_eq!(smooth, 8, "without twist the copies between two segments are smooth");
}

#[test]
fn a_wall_of_a_twisted_strip_moves_where_its_faces_are_nearly_tangent_at_the_joint_of_the_path() {
    // A strip 2 thick and 72 high whose edge runs along the path, a line and a bend: there the two faces of its wall are
    // tangent at the joint, and away from it they kink by the twist times the curvature. The moved faces cross at so
    // small an angle that their new edge ends on the strip a good way beside the joint, and the vertex becomes two.
    const THICKNESS: f64 = 2.0;
    const HEIGHT: f64 = 72.0;
    // How much the area of the wall exceeds the height times the length at most, as it leans along the path by the
    // twist times the distance from it: less than a hundredth.
    const LEANS: f64 = 0.01;
    let joint = Vec3::new(0.0, 0.0, 144.0);
    let bend = arc(Vec3::new(86.75, 0.0, 144.0), Vec3::Y, joint, 1.0);
    let path = with_twist(&in_xz(vec![straight(Vec3::ZERO, joint), bend], false), -0.00238);
    let strip = |from: f64| {
        polygon(&[
            Vec3::new(from, 0.0, 0.0),
            Vec3::new(THICKNESS, 0.0, 0.0),
            Vec3::new(THICKNESS, HEIGHT, 0.0),
            Vec3::new(from, HEIGHT, 0.0),
        ])
    };
    let volume = |world: &World, body: BodyId| world.body(body).mass_properties(1e-5).expect("converges").volume;
    let swept = |world: &mut World, from: f64| {
        let profile = sheet(world, &[strip(from)]);
        let solid = world
            .sweep(profile, &path, name(Token::Body, 2), by_cell)
            .expect("a twisted strip");
        world.remove_body(profile);
        solid
    };
    for distance in [-1.0, 1.0, 2.0, 3.0, 4.0, 6.0] {
        let mut world = World::new();
        let solid = swept(&mut world, 0.0);
        let still = volume(&world, solid);
        name_all(&mut world);
        // The corners of the wall where the path starts, at its joint and where it ends.
        let corners: Vec<Vec3> = [(0, 0), (1, 0), (1, 1)]
            .into_iter()
            .flat_map(|(segment, end)| {
                let piece = &path.chain.pieces()[segment];
                let place = path
                    .place_at(segment, [piece.t0, piece.t1][end])
                    .expect("a place on the path");
                [Vec3::ZERO, Vec3::new(0.0, HEIGHT, 0.0)].map(|p| place.apply_point(p))
            })
            .collect();
        let on_wall = |face: FaceId| {
            let mut ends = world
                .face(face)
                .edges()
                .flat_map(|edge| [edge.start(), edge.end()])
                .flatten();
            ends.all(|vertex| corners.iter().any(|c| c.dist(vertex.point()) < 1e-6))
        };
        let wall: Vec<FaceId> = world
            .body(solid)
            .faces()
            .map(|f| f.id())
            .filter(|&f| on_wall(f))
            .collect();
        assert_eq!(wall.len(), 2, "the wall has a face per segment");
        let moved = world
            .offset_solid(
                solid,
                |face| FaceImage::offset(if wall.contains(&face) { distance } else { 0.0 }),
                keep,
            )
            .unwrap_or_else(|error| panic!("moved by {distance}: {error:?}"));
        let [moved] = moved[..] else {
            panic!("one solid, got {moved:?}");
        };
        name_all(&mut world);
        assert_eq!(world.deep_check(Some(moved)), vec![], "moved by {distance}");
        let mut other = World::new();
        let thicker = swept(&mut other, -distance);
        let (found, expected) = (volume(&world, moved) - still, volume(&other, thicker) - still);
        assert!(
            (found - expected).abs() < LEANS * expected.abs(),
            "moved by {distance}: {found} against {expected}"
        );
    }
}

#[test]
fn a_closed_path_turns_by_whole_turns_or_fails() {
    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    let length = path_length(&ring);
    let (volume, ..) = sweep_checked(&[square()], &with_twist(&ring, TAU / length)).expect("a twisted ring");
    assert_volume(volume, TAU * 3.0);
    let stadium = in_xz(
        vec![
            straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)),
            arc(Vec3::new(1.5, 0.0, 2.0), Vec3::Y, Vec3::new(0.0, 0.0, 2.0), PI),
            straight(Vec3::new(3.0, 0.0, 2.0), Vec3::new(3.0, 0.0, 0.0)),
            arc(Vec3::new(1.5, 0.0, 0.0), Vec3::Y, Vec3::new(3.0, 0.0, 0.0), PI),
        ],
        true,
    );
    let length = path_length(&stadium);
    let (volume, faces, ..) = sweep_checked(&[square()], &with_twist(&stadium, -TAU / length)).expect("a stadium");
    assert_volume(volume, length);
    assert_eq!(faces, 16);
    let quarter = sweep_checked(&[square()], &with_twist(&stadium, FRAC_PI_2 / length));
    assert_eq!(quarter.err(), Some(SweepError::TwistDoesNotClose));
}

/// The quarter of the ellipse with the half axes 3 and 2 about (3, 0, 0) in the plane y = 0, up from the origin.
fn ellipse_quarter() -> ChainPiece {
    let frame = Frame::new(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, -Vec3::X).expect("not parallel");
    ChainPiece::new(
        Curve::Ellipse(pm_geometry::Ellipse::new(frame, 3.0, 2.0)),
        0.0,
        FRAC_PI_2,
        false,
    )
}

#[test]
fn an_elliptic_arc_carries_the_profile_with_and_without_twist_also_against_its_parameter() {
    let along = in_xz(vec![ellipse_quarter()], false);
    let length = path_length(&along);
    for rate in [0.0, 0.8] {
        let (volume, faces, ..) = sweep_checked(&[square()], &with_twist(&along, rate)).expect("along an ellipse");
        assert_volume(volume, length);
        assert_eq!(faces, 6);
    }
    // Down from the origin: the lower quarter, run against its parameter from 0 to −π/2.
    let against = in_xz(
        vec![ChainPiece {
            t0: -FRAC_PI_2,
            t1: 0.0,
            reversed: true,
            ..ellipse_quarter()
        }],
        false,
    );
    for rate in [0.0, -0.6] {
        let (volume, ..) = sweep_checked(&[square()], &with_twist(&against, rate)).expect("against an ellipse");
        assert_volume(volume, length);
    }
    // A whole ellipse closes with whole turns.
    let whole = in_xz(
        vec![ChainPiece {
            t1: TAU,
            ..ellipse_quarter()
        }],
        true,
    );
    let length = path_length(&whole);
    for rate in [0.0, TAU / length] {
        let (volume, ..) = sweep_checked(&[square()], &with_twist(&whole, rate)).expect("around an ellipse");
        assert_volume(volume, length);
    }
}

#[test]
fn a_nurbs_path_carries_the_profile() {
    let knots = pm_geometry::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid");
    let points = vec![
        Vec3::ZERO,
        Vec3::new(0.0, 0.0, 1.5),
        Vec3::new(1.5, 0.0, 3.0),
        Vec3::new(3.0, 0.0, 3.5),
    ];
    let curve = pm_geometry::NurbsCurve::new(std::sync::Arc::new(knots), points, Vec::new()).expect("regular");
    let path = in_xz(
        vec![ChainPiece::new(
            Curve::Nurbs(std::sync::Arc::new(curve)),
            0.0,
            1.0,
            false,
        )],
        false,
    );
    let length = path_length(&path);
    for rate in [0.0, 0.5] {
        let (volume, ..) = sweep_checked(&[square()], &with_twist(&path, rate)).expect("along a NURBS curve");
        assert_volume(volume, length);
    }
}

/// The quarter of the conic about `centre` in the plane y = 0 from the origin, which it leaves along +z, to the far
/// corner of its box (`width` along x, `height` along z): as a rational quadratic NURBS curve, the affine image of the
/// quarter circle, and as the conic itself, a circle where both are equal, else an ellipse.
fn quarter_conic(width: f64, height: f64) -> (ChainPiece, ChainPiece) {
    let knots = pm_geometry::KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid");
    let points = vec![Vec3::ZERO, Vec3::new(0.0, 0.0, height), Vec3::new(width, 0.0, height)];
    let weights = vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0];
    let rational = pm_geometry::NurbsCurve::new(std::sync::Arc::new(knots), points, weights).expect("regular");
    let frame = Frame::new(Vec3::new(width, 0.0, 0.0), Vec3::Y, -Vec3::X).expect("not parallel");
    let conic = if width == height {
        Curve::Circle(Circle::new(frame, width))
    } else {
        Curve::Ellipse(pm_geometry::Ellipse::new(frame, width, height))
    };
    (
        ChainPiece::new(Curve::Nurbs(std::sync::Arc::new(rational)), 0.0, 1.0, false),
        ChainPiece::new(conic, 0.0, FRAC_PI_2, false),
    )
}

#[test]
fn a_conic_arc_held_as_a_rational_nurbs_curve_carries_the_profile_as_the_conic_does() {
    // The quarter of an ellipse and of a circle as rational quadratics, whose higher derivatives the quotient rule
    // gives, against the same quarters as an ellipse and a circle: the same volume, the area 1 of the square times the
    // length of the path, its centroid on the path, with or without twist.
    for (width, height) in [(3.0, 2.0), (2.0, 2.0)] {
        let (rational, conic) = quarter_conic(width, height);
        let along_rational = in_xz(vec![rational], false);
        let along_conic = in_xz(vec![conic], false);
        let length = path_length(&along_conic);
        assert!((path_length(&along_rational) - length).abs() < 1e-9 * length);
        for rate in [0.0, 0.5] {
            let (volume, faces, ..) =
                sweep_checked(&[square()], &with_twist(&along_rational, rate)).expect("along a rational curve");
            let (exact, exact_faces, ..) =
                sweep_checked(&[square()], &with_twist(&along_conic, rate)).expect("along a conic");
            assert_volume(volume, length);
            assert_volume(exact, length);
            assert_eq!(faces, exact_faces, "{width} × {height} at the rate {rate}");
        }
    }
}

/// A helix about x of the radius `radius` over [0, 1.2] of the angle, rising 0.4 along x per radian, as a curve on
/// `surface`, which is parametrized by the angle from +y and the height along x.
fn helix_on(surface: Surface) -> ChainPiece {
    let line = pm_geometry::PCurve::Line2(pm_geometry::Line2::new(
        pm_numerics::Vec2::ZERO,
        pm_numerics::Vec2::new(1.0, 0.4),
    ));
    let curve = Curve::Surface(std::sync::Arc::new(pm_geometry::SurfaceCurve::new(surface, line)));
    ChainPiece::new(curve, 0.0, 1.2, false)
}

#[test]
fn a_curve_on_a_surface_is_swept_along_its_fit_and_within_it_of_the_exact_tube_where_it_is_a_helix() {
    // The helix on the offset by 0.5 of the extruded circle of radius 2 about x, a procedural surface: the sweep takes
    // it by its fit with held ends, the same as along that fit given as the path, and within the deviation of the fit
    // of the sweep along the same helix on a cylinder, which is the screw about x: the area of the wire times its
    // distance from the axis times the angle, as by Pappus.
    let frame = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
    let base = Surface::Extrusion(std::sync::Arc::new(pm_geometry::ExtrusionSurface::new(
        Curve::Circle(Circle::new(frame, 2.0)),
        Vec3::X,
    )));
    let offset = Surface::Offset(std::sync::Arc::new(
        pm_geometry::OffsetSurface::on(base, 0.5).expect("an extruded circle carries an offset"),
    ));
    let on_offset = helix_on(offset);
    let radius = on_offset.start().y;
    assert!((radius - 2.5).abs() < 1e-12 || (radius - 1.5).abs() < 1e-12, "{radius}");
    let exact = helix_on(Surface::Cylinder(pm_geometry::Cylinder::new(frame, radius)));
    let (spine, deviation) = on_offset.curve.spine(0.0, 1.2, false).expect("a smooth curve");
    assert!(deviation <= pm_numerics::FIT_ACCURACY && matches!(spine, Curve::Nurbs(_)));
    let path = |piece: ChainPiece| {
        SweepPath::new(CurveChain::new(vec![piece], false), vec![Some(Vec3::X)], 0.0).expect("a spine")
    };
    let along_curve = path(on_offset);
    assert_eq!(
        along_curve.chain.pieces()[0].curve,
        spine,
        "the path holds the spine of the curve"
    );
    let wire = 0.3;
    let profile = [circle(Vec3::new(0.0, radius, 0.0), wire, Direction::Along)];
    let (volume, faces) = spring(&profile, &along_curve).expect("along the fit of the helix");
    let (fitted, fitted_faces) =
        spring(&profile, &path(ChainPiece::new(spine, 0.0, 1.2, false))).expect("along the fit given");
    let (tube, tube_faces) = spring(&profile, &path(exact)).expect("along the helix");
    assert_eq!((volume, faces), (fitted, fitted_faces));
    assert_volume(tube, PI * wire * wire * radius * 1.2);
    assert_eq!(faces, tube_faces);
    assert!((volume - tube).abs() < 1e-5 * tube, "{volume} against the tube {tube}");
}

#[test]
fn a_nurbs_path_in_space_is_carried_by_the_frame_that_does_not_turn_or_by_a_direction_chosen() {
    // A cubic that leaves every plane, from the centre of the square obliquely through its plane: the centroid stays on
    // the path, so the volume is the area 1 times the length times the cosine of the tangent at the start against the
    // normal z of the square, with or without twist.
    let knots = pm_geometry::KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid");
    let points = vec![
        Vec3::ZERO,
        Vec3::new(0.5, 1.0, 3.0),
        Vec3::new(2.0, -1.0, 6.0),
        Vec3::new(3.0, 1.0, 9.0),
    ];
    let curve = pm_geometry::NurbsCurve::new(std::sync::Arc::new(knots), points, Vec::new()).expect("regular");
    let path = SweepPath {
        chain: CurveChain::new(
            vec![ChainPiece::new(
                Curve::Nurbs(std::sync::Arc::new(curve)),
                0.0,
                1.0,
                false,
            )],
            false,
        ),
        directions: vec![None],
        twist: 0.0,
        orientation: SweepOrientation::FollowsPath,
    };
    let length = path_length(&path);
    let lean = Vec3::new(0.5, 1.0, 3.0).normalized().expect("not zero").z;
    for rate in [0.0, 0.4] {
        let (volume, _, _, surfaces) =
            sweep_checked(&[square()], &with_twist(&path, rate)).expect("along a curve in space");
        assert_volume(volume, length * lean);
        for s in surfaces {
            if let Surface::Sweep(s) = s {
                assert!(
                    !s.motion().lies_across(),
                    "the frame turns with the tangent, not about a plane"
                );
            }
        }
    }
    // With a direction chosen, the frame by it: B is z made perpendicular to the tangent, which never runs along z
    // here. The centroid stays on the path, so the volume is the same.
    let mut along_z = path.clone();
    along_z.directions = vec![Some(Vec3::Z)];
    let (volume, _, _, surfaces) = sweep_checked(&[square()], &along_z).expect("by the frame of z");
    assert_volume(volume, length * lean);
    for s in surfaces {
        if let Surface::Sweep(s) = s {
            assert_eq!(s.motion().direction(), Vec3::Z, "the frame by the direction chosen");
        }
    }
    // A direction along which the tangent runs somewhere gives no frame there.
    let middle = path.chain.pieces()[0]
        .curve
        .derivative(0.5)
        .normalized()
        .expect("regular");
    let mut along_tangent = path.clone();
    along_tangent.directions = vec![Some(middle)];
    assert_eq!(
        sweep_checked(&[square()], &along_tangent).err(),
        Some(SweepError::TangentAlongDirection(0))
    );
}

/// The closed path of lines along z, w = −(1, 1, 1) / √3, x and y, of the lengths 10, 10√3, 10 and 10 (so that it
/// closes), its corners rounded by arcs of radius 1, each in the plane of its two lines: every joint tangent, the
/// segments in four planes. It starts at the origin, up the line along z. With the angle by which a vector across z
/// comes back turned about z when carried around the corners, each turning it as it turns the tangent, about the
/// cross product of the two directions.
fn rounded_skew_quadrilateral() -> (SweepPath, f64) {
    let w = Vec3::new(-1.0, -1.0, -1.0).normalized().expect("not zero");
    let directions = [Vec3::Z, w, Vec3::X, Vec3::Y];
    let lengths = [10.0, 10.0 * pm_numerics::sqrt(3.0), 10.0, 10.0];
    let radius = 1.0;
    // The trim of a corner from a to b along each of its lines: the radius times the tangent of half its angle.
    let trim = |a: Vec3, b: Vec3| radius * tan(a.angle(b) / 2.0);
    let n = directions.len();
    // The corner before the line along z lies one trim below the origin.
    let mut corner = Vec3::Z * -trim(directions[n - 1], directions[0]);
    let mut pieces = Vec::new();
    let mut carried = Vec3::X;
    for k in 0..n {
        let (d, next) = (directions[k], directions[(k + 1) % n]);
        let start = corner + d * trim(directions[(k + n - 1) % n], d);
        corner = corner + d * lengths[k];
        let end = corner - d * trim(d, next);
        pieces.push((straight(start, end), d.any_perpendicular()));
        let axis = d.cross(next).normalized().expect("no two lines parallel");
        let centre = end + axis.cross(d) * radius;
        pieces.push((arc(centre, axis, end, d.angle(next)), axis));
        // Rodrigues: the vector turned about the axis by the angle of the corner.
        let angle = d.angle(next);
        let (sine, cosine) = (sin(angle), pm_numerics::cos(angle));
        carried = carried * cosine + axis.cross(carried) * sine + axis * (axis.dot(carried) * (1.0 - cosine));
    }
    let holonomy = pm_numerics::atan2(carried.dot(Vec3::Z.cross(Vec3::X)), carried.dot(Vec3::X));
    let path = SweepPath {
        chain: CurveChain::new(pieces.iter().map(|(p, _)| p.clone()).collect(), true),
        directions: pieces.iter().map(|&(_, d)| Some(d)).collect(),
        twist: 0.0,
        orientation: SweepOrientation::FollowsPath,
    };
    (path, holonomy)
}

#[test]
fn a_closed_path_in_space_closes_where_the_twist_makes_up_for_the_turn_of_its_frames() {
    let (path, holonomy) = rounded_skew_quadrilateral();
    assert!(holonomy.abs() > 0.1, "the frames come back turned by {holonomy}");
    // Without twist the square comes back turned: no product.
    assert_eq!(
        sweep_checked(&[square()], &path).err(),
        Some(SweepError::TwistDoesNotClose)
    );
    // Twisted back by that angle, or by a whole turn more, over the length: closed, the square across the path at its
    // start and the centroid on it, of the volume of its area 1 times the length.
    let length = path_length(&path);
    for turns in [0.0, 1.0] {
        let rate = (TAU * turns - holonomy) / length;
        let (volume, faces, ..) = sweep_checked(&[square()], &with_twist(&path, rate)).expect("a closed twisted loop");
        assert_volume(volume, length);
        assert_eq!(faces, 4 * 8, "no caps");
    }
}

#[test]
fn a_closed_path_in_space_without_corners_closes_by_the_least_twist_and_one_with_corners_takes_none() {
    // The rounded loop: the least twist that makes up for the turn of its frames, spread evenly, closes it; a twist of
    // a whole turn on top closes it as well.
    let (path, holonomy) = rounded_skew_quadrilateral();
    let length = path_length(&path);
    let closed = path.frames_closed().expect("the loop has motions");
    assert!(
        (closed.twist + holonomy / length).abs() < 1e-15,
        "{} against {}",
        closed.twist,
        -holonomy / length
    );
    let (volume, faces, ..) = sweep_checked(&[square()], &closed).expect("closed by its frames");
    assert_volume(volume, length);
    assert_eq!(faces, 4 * 8, "no caps");
    let turned = SweepPath {
        twist: TAU / length,
        ..path.clone()
    };
    let more = turned.frames_closed().expect("the loop has motions");
    assert!(sweep_checked(&[square()], &more).is_ok(), "a whole turn on top");
    // A skew quadrilateral of lines: its corners turn the frames, but a twist would leave them unmitred.
    let corners = [
        Vec3::ZERO,
        Vec3::new(0.0, 0.0, 10.0),
        Vec3::new(5.0, 6.0, 10.0),
        Vec3::new(8.0, 3.0, -2.0),
    ];
    let skew = SweepPath {
        chain: CurveChain::new(
            (0..4).map(|k| straight(corners[k], corners[(k + 1) % 4])).collect(),
            true,
        ),
        directions: vec![None; 4],
        twist: 0.0,
        orientation: SweepOrientation::FollowsPath,
    };
    assert_eq!(skew.frames_closed().expect("lines have motions"), skew);
    // An open path and one in a plane are left as they are.
    let open = polyline(&[Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0), Vec3::new(2.0, 0.0, 2.0)], false);
    assert_eq!(open.frames_closed().expect("lines have motions"), open);
    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    assert_eq!(ring.frames_closed().expect("a circle has a motion"), ring);
}

#[test]
fn a_twisted_bend_tighter_than_the_profile_folds() {
    // The square turned by the twist reaches 0.71 from the path, beyond the radius 0.6 of the bend.
    let path = in_xz(
        vec![arc(Vec3::new(0.6, 0.0, 0.0), Vec3::Y, Vec3::ZERO, FRAC_PI_2)],
        false,
    );
    assert_eq!(
        sweep_checked(&[square()], &with_twist(&path, 1.0)).err(),
        Some(SweepError::Folds(0))
    );
}

#[test]
fn an_oblique_profile_is_carried_along_a_bend_with_and_without_twist() {
    // The tangent at the origin leans by atan(1/3) against the normal of the profile. The speed of a point through
    // the plane of the profile is affine in the point, so the volume is the area times the length times that speed at
    // the centroid, which lies on the path: cos φ = 3 / √10 over the length √10 / 2 of the arc.
    let path = in_xz(vec![arc(Vec3::new(3.0, 0.0, 1.0), Vec3::Y, Vec3::ZERO, 0.5)], false);
    for rate in [0.0, 0.5] {
        let (volume, faces, ..) = sweep_checked(&[square()], &with_twist(&path, rate)).expect("an oblique bend");
        assert_volume(volume, 1.5);
        assert_eq!(faces, 6);
    }
}

/// The ellipse about `centre` in the ground plane with the semi-axis `a` along x and `b` along y, counterclockwise.
fn ellipse_at(centre: Vec3, a: f64, b: f64) -> ProfileLoop {
    let frame = Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel");
    ProfileLoop {
        segments: vec![ProfileSegment {
            curve: Curve::Ellipse(pm_geometry::Ellipse::new(frame, a, b)),
            t0: 0.0,
            t1: TAU,
            direction: Direction::Along,
            name: entity(1),
        }],
        corners: vec![],
    }
}

#[test]
fn an_ellipse_turns_on_the_sweep_surface_about_the_axis_where_it_keeps_off_it() {
    // An ellipse revolved has no analytic surface: the sweep surface along a circle about the axis, by Pappus the
    // angle times the distance 3 of its centre times its area.
    let area = PI * 1.0 * 0.5;
    for angle in [FRAC_PI_2, TAU] {
        let (volume, faces) = revolved(&[ellipse_at(Vec3::new(3.0, 0.0, 0.0), 1.0, 0.5)], angle);
        assert_volume(volume, angle * 3.0 * area);
        assert_eq!(faces, if angle == TAU { 1 } else { 3 });
    }
    // Touching the axis it would have a pole there, where the sweep surface is not regular.
    let mut world = World::new();
    let touching = sheet(&mut world, &[ellipse_at(Vec3::new(1.0, 0.0, 0.0), 1.0, 0.5)]);
    let result = world.revolve(touching, &y_axis(), FRAC_PI_2, name(Token::Body, 2), by_cell);
    assert!(matches!(result, Err(SweepError::Unsupported(_, 0))), "{result:?}");
}

#[test]
fn a_turn_about_an_axis_off_the_plane_of_the_profile_has_the_volume_of_its_speed_at_the_centroid() {
    // The square [1, 2] × [0, 1] turned about the axis through the origin along (0, 0.6, 0.8): every point moves
    // through the plane at n · (a × r) = −0.6 · x per radian, one sign over the square; the volume is the angle times
    // the area times that speed at the centroid (1.5, 0.5), Pappus for an axis off the plane.
    let profile = polygon(&[
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(2.0, 0.0, 0.0),
        Vec3::new(2.0, 1.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
    ]);
    let tilted = Line::new(Vec3::ZERO, Vec3::new(0.0, 0.6, 0.8));
    for angle in [FRAC_PI_2, TAU] {
        let mut world = World::new();
        let sheet = sheet(&mut world, std::slice::from_ref(&profile));
        let solid = world
            .revolve(sheet, &tilted, angle, name(Token::Body, 2), by_cell)
            .expect("a turn about an axis off the plane");
        let (volume, faces) = checked(&mut world, sheet, solid);
        assert_volume(volume, angle * 0.9);
        assert_eq!(faces, if angle == TAU { 4 } else { 6 });
    }
    // The unit square [0, 1]² about the axis along y through (0, 0, −1), parallel to its plane: its edge at x = 0
    // lies on the line where the turn moves points along the plane, and sweeps a cylinder of radius 1 that the
    // plane touches. The speed is −x per radian, of one sign: the volume is the angle times 1/2.
    let unit = polygon(&[
        Vec3::ZERO,
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    ]);
    let below = Line::new(Vec3::new(0.0, 0.0, -1.0), Vec3::Y);
    for angle in [FRAC_PI_2, TAU] {
        let mut world = World::new();
        let sheet = sheet(&mut world, std::slice::from_ref(&unit));
        let solid = world
            .revolve(sheet, &below, angle, name(Token::Body, 2), by_cell)
            .expect("a turn about an axis parallel to the plane");
        let (volume, _) = checked(&mut world, sheet, solid);
        assert_volume(volume, angle * 0.5);
    }
}

#[test]
fn an_oblique_profile_on_a_twisted_line_holds_up_to_where_its_screw_lines_cross_it() {
    // tan φ = 1/3, the profile reaches about 0.75 from the line: the limit lies at a rate of about 4.
    let d = Vec3::new(1.0, 0.0, 3.0);
    let path = in_xz(vec![straight(Vec3::ZERO, d)], false);
    let (volume, ..) = sweep_checked(&[square()], &with_twist(&path, 1.0)).expect("a slow screw");
    // Every plane parallel to the profile cuts it in the square turned and moved: the area times the height.
    assert_volume(volume, d.z);
    assert_eq!(
        sweep_checked(&[square()], &with_twist(&path, 6.0)).err(),
        Some(SweepError::Folds(0))
    );
}

#[test]
fn a_twist_below_the_tolerance_is_none_at_all() {
    let path = in_xz(
        vec![
            straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)),
            arc(Vec3::new(3.0, 0.0, 2.0), Vec3::Y, Vec3::new(0.0, 0.0, 2.0), FRAC_PI_2),
        ],
        false,
    );
    let plain = sweep_checked(&[square()], &path).expect("without twist");
    let tiny = sweep_checked(&[square()], &with_twist(&path, 1e-9)).expect("with a twist below the tolerance");
    // The same volume within the accuracy of a measurement, the same surfaces.
    assert!(
        pm_geometry::test_support::same_value(plain.0, tiny.0),
        "{} against {}",
        plain.0,
        tiny.0
    );
    assert_eq!(plain.3, tiny.3);
}

/// The ring of radius 3 about (−3, 0, 0) as two half circles from (−3, 0, ±3), through the origin in the middle of the
/// first, twisted by the rate.
fn ring_of_two_arcs(rate: f64) -> SweepPath {
    let centre = Vec3::new(-3.0, 0.0, 0.0);
    let from = |z: f64| arc(centre, Vec3::Y, Vec3::new(-3.0, 0.0, z), PI);
    with_twist(&in_xz(vec![from(3.0), from(-3.0)], true), rate)
}

#[test]
fn a_closed_path_is_opened_at_a_point_of_a_segment_at_its_ends_or_at_its_start() {
    let ring = ring_of_two_arcs(0.1);
    let ranges = |path: &SweepPath| path.chain.pieces().iter().map(|s| (s.t0, s.t1)).collect::<Vec<_>>();
    let (from_start, origin) = ring.opened(None);
    assert!(!from_start.chain.is_closed());
    assert_eq!(origin, vec![0, 1]);
    assert_eq!(from_start.chain.pieces(), ring.chain.pieces());
    assert_eq!(from_start.twist, ring.twist);
    let (inside, origin) = ring.opened(Some((0, FRAC_PI_2)));
    assert_eq!(origin, vec![0, 1, 0]);
    assert_eq!(ranges(&inside), vec![(FRAC_PI_2, PI), (0.0, PI), (0.0, FRAC_PI_2)]);
    assert!(inside.chain.pieces()[0].curve.eval(FRAC_PI_2).dist(Vec3::ZERO) < 1e-12);
    let (at_start, origin) = ring.opened(Some((1, 0.0)));
    assert_eq!(origin, vec![1, 0]);
    assert_eq!(at_start.chain.pieces()[0], ring.chain.pieces()[1]);
    let (at_end, origin) = ring.opened(Some((1, PI)));
    assert_eq!(origin, vec![0, 1]);
    assert_eq!(at_end.chain.pieces()[0], ring.chain.pieces()[0]);
    // Against the direction of the curve the part after t is the one below it.
    let mut back = ring.chain.pieces()[0].clone();
    back.reversed = true;
    let against = SweepPath {
        chain: CurveChain::new(vec![back, ring.chain.pieces()[1].clone()], true),
        ..ring.clone()
    };
    assert_eq!(ranges(&against.opened(Some((0, 1.0))).0)[0], (0.0, 1.0));
}

#[test]
fn a_lone_closed_segment_is_opened_by_shifting_its_range() {
    let circle = arc(Vec3::ZERO, Vec3::Y, Vec3::new(3.0, 0.0, 0.0), TAU);
    let ring = in_xz(vec![circle.clone()], true);
    let (along, origin) = ring.opened(Some((0, 1.0)));
    assert_eq!(origin, vec![0]);
    assert_eq!(
        (along.chain.pieces()[0].t0, along.chain.pieces()[0].t1),
        (1.0, 1.0 + TAU)
    );
    let against = in_xz(
        vec![ChainPiece {
            reversed: true,
            ..circle
        }],
        true,
    );
    let (opened, _) = against.opened(Some((0, 1.0)));
    assert_eq!(
        (opened.chain.pieces()[0].t0, opened.chain.pieces()[0].t1),
        (1.0 - TAU, 1.0)
    );
}

#[test]
fn the_halves_of_an_open_path_join_at_the_middle_of_its_middle_segment() {
    let (open, _) = ring_of_two_arcs(0.1).opened(Some((0, FRAC_PI_2)));
    let [first, second] = open.halves().expect("arcs");
    assert_eq!(first.segments, vec![0, 1]);
    assert_eq!(second.segments, vec![1, 2]);
    assert_eq!(first.place, Transform::IDENTITY);
    assert_eq!(second.place, open.place_at(1, PI / 2.0).expect("an arc"));
    let length = |p: &SweepPath| path_length(p);
    assert_volume(length(&first.path) + length(&second.path), length(&open));
    // One segment gives its two halves.
    let line = in_xz(vec![straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0))], false);
    let [a, b] = line.halves().expect("a line");
    assert_eq!((a.segments.clone(), b.segments.clone()), (vec![0], vec![0]));
    assert_eq!(a.path.chain.pieces()[0].t1, b.path.chain.pieces()[0].t0);
}

/// What a sweep of `profile` asks names for: the sides of the edges of the profile, its side edges, and its copies of
/// the profile.
fn named_cells(profile: ProfileLoop, path: &SweepPath) -> (usize, usize, usize) {
    let (mut sides, mut rails, mut copies) = (0, 0, 0);
    let mut world = World::new();
    let profile = sheet(&mut world, &[profile]);
    world
        .sweep(profile, path, name(Token::Body, 2), |world, cell| {
            match cell {
                SweepCell::Side(_, k) => {
                    assert_eq!(k, 0, "one segment");
                    sides += 1;
                }
                SweepCell::Rail(_, k) => {
                    assert_eq!(k, 0, "one segment");
                    rails += 1;
                }
                SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => copies += 1,
                SweepCell::Cap(..) => panic!("a closed path has no caps"),
            }
            by_cell(world, cell)
        })
        .expect("a twisted ring");
    (sides, rails, copies)
}

/// A rectangle of 2 by 1 about the origin in the ground plane, which half a turn maps onto itself.
pub(crate) fn rectangle_about_the_origin() -> ProfileLoop {
    polygon(&[
        Vec3::new(-1.0, -0.5, 0.0),
        Vec3::new(1.0, -0.5, 0.0),
        Vec3::new(1.0, 0.5, 0.0),
        Vec3::new(-1.0, 0.5, 0.0),
    ])
}

#[test]
fn a_closed_segment_twisted_by_whole_turns_has_one_side_face_and_side_edge_per_edge_and_vertex_and_no_copy() {
    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    assert_eq!(
        named_cells(rectangle_about_the_origin(), &with_twist(&ring, 1.0 / 3.0)),
        (4, 4, 0)
    );
}

#[test]
fn a_closed_segment_twisted_by_half_a_turn_makes_a_band_of_moebius_if_the_profile_goes_onto_itself() {
    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    let length = path_length(&ring);
    let half = with_twist(&ring, PI / length);
    assert_eq!(
        named_cells(rectangle_about_the_origin(), &half),
        (4, 2, 0),
        "half a turn swaps opposite sides and corners"
    );
    let (volume, faces, _, surfaces) = sweep_checked(&[rectangle_about_the_origin()], &half).expect("a band");
    assert_volume(volume, 2.0 * length);
    assert_eq!(faces, 2);
    assert!(surfaces.iter().all(|s| matches!(s, Surface::Sweep(_))));
    // Three half turns close the same way and the other way around too, the side faces then once more around.
    for turns in [3.0, -1.0] {
        let (volume, faces, ..) =
            sweep_checked(&[rectangle_about_the_origin()], &with_twist(&ring, turns * PI / length)).expect("a band");
        assert_volume(volume, 2.0 * length);
        assert_eq!(faces, 2);
    }
}

/// The regular polygon of `n` corners on the circle of radius `r` about the origin in the ground plane, the first on
/// the x axis.
fn regular(n: u32, r: f64) -> ProfileLoop {
    let corners: Vec<Vec3> = (0..n)
        .map(|i| {
            let (sin, cos) = pm_numerics::sin_cos(TAU * f64::from(i) / f64::from(n));
            Vec3::new(r * cos, r * sin, 0.0)
        })
        .collect();
    polygon(&corners)
}

#[test]
fn a_closed_segment_twisted_so_that_an_edge_goes_onto_its_neighbour_has_one_side_face_on_both_rims_of_one_side_edge() {
    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    let length = path_length(&ring);
    assert_eq!(
        named_cells(square(), &with_twist(&ring, FRAC_PI_2 / length)),
        (4, 1, 0),
        "a quarter turn takes each side and corner onto the next: one side edge runs through all four corners"
    );
    // The area of a regular polygon of n corners on the circle of radius r is n / 2 · r² · sin(2π / n).
    let area = |n: u32, r: f64| f64::from(n) / 2.0 * r * r * pm_numerics::sin_cos(TAU / f64::from(n)).0;
    let cases = [
        (square(), FRAC_PI_2, 1.0),
        (square(), 3.0 * FRAC_PI_2, 1.0),
        (square(), -FRAC_PI_2, 1.0),
        (regular(3, 0.6), TAU / 3.0, area(3, 0.6)),
        (regular(6, 0.6), TAU / 6.0, area(6, 0.6)),
    ];
    for (profile, angle, area) in cases {
        let mut world = World::new();
        let sheet = sheet(&mut world, &[profile]);
        let solid = world
            .sweep(sheet, &with_twist(&ring, angle / length), name(Token::Body, 2), by_cell)
            .expect("a twisted ring");
        let edges: Vec<_> = world.body(solid).edges().map(|e| e.id()).collect();
        let [edge] = edges[..] else {
            panic!("one side edge by {angle}, got {edges:?}")
        };
        let e = world.edge(edge);
        let faces: Vec<_> = e.lanes().map(|l| l.face().id()).collect();
        assert_eq!(faces.len(), 2);
        assert_eq!(faces[0], faces[1], "both rims of the one side face by {angle}");
        assert!(!e.is_slit(), "its lanes lie in two loops");
        let (volume, faces) = checked(&mut world, sheet, solid);
        assert_volume(volume, area * length);
        assert_eq!(faces, 1);
    }
}

#[test]
fn the_side_face_of_a_square_twisted_by_a_quarter_turn_meets_a_plane_across_the_ring_on_each_of_its_runs() {
    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    let mut world = World::new();
    let sheet = sheet(&mut world, &[square()]);
    let solid = world
        .sweep(
            sheet,
            &with_twist(&ring, FRAC_PI_2 / path_length(&ring)),
            name(Token::Body, 2),
            by_cell,
        )
        .expect("a twisted ring");
    let side = world.body(solid).faces().next().expect("one side face").id();
    let rail = world.body(solid).edges().next().expect("one side edge").id();
    // The face x = 2.8 of a block across the ring at three quarters, where every corner of the square passes through
    // it once: the four sides of the square there are four runs of the side face, each from one rim to the other.
    let block = crate::boolean_tests::block(&mut world, 9, Vec3::new(2.8, -3.0, -5.0), Vec3::new(3.2, 3.0, -1.0));
    let plane = world
        .body(block)
        .faces()
        .find(|&f| {
            let b = f.space_box();
            (b.min.x - 2.8).abs() < 1e-12 && (b.max.x - 2.8).abs() < 1e-12
        })
        .expect("the face x = 2.8")
        .id();
    let corners: Vec<Vec3> = world
        .edge(rail)
        .intersect_face(world.face(plane))
        .expect("converges")
        .points
        .iter()
        .map(|p| p.position)
        .collect();
    assert_eq!(corners.len(), 4);
    for through in [Vec::new(), corners] {
        let count = through.len();
        let x = world
            .face(side)
            .intersect(
                world.face(plane),
                &Hints {
                    through,
                    ..Hints::default()
                },
            )
            .expect("converges");
        assert_eq!(x.pieces.len(), 4, "with {count} points through: {:?}", x.pieces);
        for piece in &x.pieces {
            let (a, b) = (piece.pcurve_a.eval(piece.t0), piece.pcurve_a.eval(piece.t1));
            assert!((a.x - b.x).abs() > 0.99, "from one rim to the other: {a:?} to {b:?}");
        }
    }
}

/// Cuts the sweep of `profile` around the ring of radius 3 with the twist `rate` by each block of `cuts` (its corners
/// and the bounds of the volume it takes away) and checks the result: one body, a valid topology without slits, the
/// volume lost between the bounds, and a mesh that encloses that volume.
fn cut_by_blocks(profile: fn() -> ProfileLoop, rate: f64, cuts: &[(Vec3, Vec3, f64, f64)]) {
    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    for &(min, max, least, most) in cuts {
        let mut world = World::new();
        let sheet = sheet(&mut world, &[profile()]);
        let solid = world
            .sweep(sheet, &with_twist(&ring, rate), name(Token::Body, 2), by_cell)
            .expect("a twisted ring");
        let tube = world.body(solid).mass_properties(1e-6).expect("converges").volume;
        let block = crate::boolean_tests::block(&mut world, 9, min, max);
        let result = world
            .boolean(solid, &[block], crate::BoolOp::Subtract)
            .expect("the boolean");
        assert_eq!(result.bodies.len(), 1);
        assert!(world.check_topology(CheckScope::Operation).is_empty());
        name_edges_and_vertices(&mut world);
        assert_eq!(world.deep_check(Some(result.bodies[0])), vec![]);
        let volume = world
            .body(result.bodies[0])
            .mass_properties(1e-6)
            .expect("converges")
            .volume;
        let lost = tube - volume;
        assert!(lost > least && lost < most, "{min:?}: {lost}");
        assert!(
            world.body(result.bodies[0]).edges().all(|e| !e.is_slit()),
            "{min:?}: no slit is left"
        );
        assert_mesh_encloses(&world, result.bodies[0], volume);
    }
}

#[test]
fn a_block_cuts_a_band_of_moebius_on_both_of_its_runs() {
    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    // Across the band at a quarter of the ring, a notch into one corner there, and a slice along it near the start.
    let cuts = [
        (Vec3::new(2.8, -3.0, -5.0), Vec3::new(3.2, 3.0, -1.0), 0.75, 0.85),
        (Vec3::new(2.8, 0.2, -5.0), Vec3::new(3.2, 3.0, -1.0), 0.25, 0.35),
        (Vec3::new(-0.2, -3.0, -0.3), Vec3::new(0.2, 3.0, 0.3), 0.2, 0.3),
    ];
    cut_by_blocks(rectangle_about_the_origin, PI / path_length(&ring), &cuts);
}

#[test]
fn a_block_cuts_a_square_twisted_by_a_quarter_turn_on_each_run_of_its_one_side_face() {
    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    // Across the ring at three quarters, where the square stands turned by 67.5° and the block takes 0.4 of its length
    // with the whole square of area 1; across the start of the path; a notch y ≥ 0.2 there, 0.284 of the turned square
    // over the same length; a slice of 0.4 by 0.6 along the ring at its start through the whole square.
    let cuts = [
        (Vec3::new(2.8, -3.0, -5.0), Vec3::new(3.2, 3.0, -1.0), 0.35, 0.45),
        (Vec3::new(-3.0, -3.0, -0.2), Vec3::new(3.0, 3.0, 0.2), 0.35, 0.45),
        (Vec3::new(2.8, 0.2, -5.0), Vec3::new(3.2, 3.0, -1.0), 0.09, 0.14),
        (Vec3::new(-0.2, -3.0, -0.3), Vec3::new(0.2, 3.0, 0.3), 0.2, 0.3),
    ];
    cut_by_blocks(square, FRAC_PI_2 / path_length(&ring), &cuts);
}

#[test]
fn a_closed_segment_twisted_so_that_the_profile_does_not_go_onto_itself_does_not_close() {
    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    let length = path_length(&ring);
    let quarter = with_twist(&ring, FRAC_PI_2 / length);
    assert_eq!(
        sweep_checked(&[rectangle_about_the_origin()], &quarter).err(),
        Some(SweepError::TwistDoesNotClose)
    );
    let off_centre = polygon(&[
        Vec3::new(-1.0, -0.2, 0.0),
        Vec3::new(1.0, -0.2, 0.0),
        Vec3::new(1.0, 0.8, 0.0),
        Vec3::new(-1.0, 0.8, 0.0),
    ]);
    assert_eq!(
        sweep_checked(&[off_centre], &with_twist(&ring, PI / length)).err(),
        Some(SweepError::TwistDoesNotClose)
    );
}

#[test]
fn a_failure_on_a_closed_segment_names_it() {
    let ring = in_xz(vec![arc(Vec3::new(0.6, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    let length = path_length(&ring);
    assert_eq!(
        sweep_checked(&[square()], &with_twist(&ring, TAU / length)).err(),
        Some(SweepError::Folds(0))
    );
}

/// `profile` in the ground plane swept once around the closed path `piece` in the plane y = 0, which starts at the
/// origin running along +z, turned by the angle `twist` over its length.
pub(crate) fn swept_around(world: &mut World, profile: &[ProfileLoop], piece: ChainPiece, twist: f64) -> BodyId {
    let ring = in_xz(vec![piece], true);
    let sheet = sheet(world, profile);
    let solid = world
        .sweep(
            sheet,
            &with_twist(&ring, twist / path_length(&ring)),
            name(Token::Body, 2),
            by_cell,
        )
        .expect("a ring");
    world.remove_body(sheet);
    solid
}

/// The square swept around the ring of radius 3 with a quarter turn, less the block from `min` to `max`, its edges
/// named as a feature names them, with the body and the convex edges between a side face and a face of the block.
pub(crate) fn square_ring_cut_by(world: &mut World, min: Vec3, max: Vec3) -> (BodyId, Vec<EdgeId>) {
    let circle = arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU);
    let solid = swept_around(world, &[square()], circle, FRAC_PI_2);
    let block = crate::boolean_tests::block(world, 9, min, max);
    let result = world
        .boolean(solid, &[block], crate::BoolOp::Subtract)
        .expect("the boolean");
    let body = result.bodies[0];
    name_edges_and_vertices(world);
    let cut = world
        .body(body)
        .edges()
        .filter(|e| e.lanes().any(|l| matches!(l.face().surface(), Surface::Plane(_))))
        .filter(|e| e.lanes().any(|l| matches!(l.face().surface(), Surface::Sweep(_))))
        .filter(|e| e.middle_convexity().is_convex())
        .map(|e| e.id())
        .collect();
    (body, cut)
}

#[test]
fn a_round_of_an_edge_of_a_cut_across_the_square_ring_ends_at_its_side_edge_on_the_next_run() {
    // Across the ring at three quarters: each run of the side face is cut once on each face of the block, and each
    // edge of the cut ends at the side edge, beyond which the next run of the same surface caps the round.
    let (min, max) = (Vec3::new(2.8, -3.0, -5.0), Vec3::new(3.2, 3.0, -1.0));
    let mut world = World::new();
    let (_, cut) = square_ring_cut_by(&mut world, min, max);
    assert_eq!(cut.len(), 8, "four sides of the square on each face of the block");
    for edge in cut {
        let mut world = World::new();
        let (body, _) = square_ring_cut_by(&mut world, min, max);
        let before = world.body(body).mass_properties(1e-6).expect("converges").volume;
        let estimate = lost_by_cross_section(&world, edge, 0.05);
        crate::blend_tests::fillet(&mut world, body, &[(vec![edge], 0.05)]).expect("the round");
        assert!(world.check_topology(CheckScope::Operation).is_empty());
        name_edges_and_vertices(&mut world);
        assert_eq!(world.deep_check(Some(body)), vec![]);
        // About (1 − π/4) · r² along the side of 1 of a corner of about a right angle, 0.000537; the ends add or take
        // a few percent.
        let lost = before - world.body(body).mass_properties(1e-6).expect("converges").volume;
        assert!(
            (lost / estimate - 1.0).abs() < 0.05,
            "{edge:?}: {lost} against {estimate}"
        );
    }
}

/// The volume a blend takes from the convex edge `edge` by its cross section, whose area is `area` of φ, the angle
/// between the normals of the faces: integrated along the edge at the middles of [`LOST_SAMPLES`] parts. Without the
/// ends, where the sheet meets its caps.
fn lost_along(world: &World, edge: EdgeId, area: impl Fn(f64) -> f64) -> f64 {
    let e = world.edge(edge);
    let step = (e.t1() - e.t0()) / LOST_SAMPLES as f64;
    (0..LOST_SAMPLES)
        .map(|k| {
            let t = e.t0() + (k as f64 + 0.5) * step;
            let Convexity::Convex(phi) = e.convexity(t, 1.0) else {
                panic!("{edge:?} is convex at {t}");
            };
            area(phi) * e.curve().derivative(t).length() * step
        })
        .sum()
}

/// [`lost_along`] for a round of radius `r`: r² · (tan(φ/2) − φ/2) per unit of length, the corner between the faces
/// and the arc.
fn lost_by_cross_section(world: &World, edge: EdgeId, r: f64) -> f64 {
    lost_along(world, edge, |phi| r * r * (tan(phi / 2.0) - phi / 2.0))
}

/// [`lost_along`] for a chamfer of the distance `d` on both sides: its centre lies d from both faces, its contact
/// points at d · tan(φ/2) from the edge, and the triangle between them and the edge has ½ · d² · tan²(φ/2) · sin φ.
fn lost_by_chamfer(world: &World, edge: EdgeId, d: f64) -> f64 {
    lost_along(world, edge, |phi| {
        let t = tan(phi / 2.0);
        0.5 * d * d * t * t * sin(phi)
    })
}

/// The parts of an edge at whose middles [`lost_by_cross_section`] samples the cross section: the angle of the faces
/// changes slowly along an edge of a cut into a twisted ring, by the twist over the length of the edge.
const LOST_SAMPLES: usize = 16;

#[test]
fn a_round_of_an_edge_of_a_notch_into_the_square_ring_ends_where_its_side_face_meets_itself() {
    // The notch y ≥ 0.2 at three quarters cuts one run of the side face across and the runs beside it in part: the
    // side face stays one face, and the pieces of the side edge at the notch have both lanes in it. The edges of the
    // faces x = 2.8 and x = 3.2 of the block end at such pieces, where the side face is the support of the round at
    // one place and its cap at the other: the sewing cuts the side face there, along the contact curve as a known
    // branch, and keeps the strip of the round from spreading across the side edge.
    let (min, max) = (Vec3::new(2.8, 0.2, -5.0), Vec3::new(3.2, 3.0, -1.0));
    let mut world = World::new();
    let (body, cut) = square_ring_cut_by(&mut world, min, max);
    let across: Vec<EdgeId> = cut
        .into_iter()
        .filter(|&e| {
            world.edge(e).lanes().any(|l| {
                let b = l.face().space_box();
                (b.max.x - b.min.x).abs() < 1e-9
            })
        })
        .collect();
    assert_eq!(
        across.len(),
        6,
        "the run cut across on both faces of the block, the runs beside it in part"
    );
    let before = world.body(body).mass_properties(1e-6).expect("converges").volume;
    for edge in across {
        let mut copy = world.clone();
        crate::blend_tests::fillet(&mut copy, body, &[(vec![edge], 0.05)]).expect("the round");
        assert!(copy.check_topology(CheckScope::Operation).is_empty());
        name_edges_and_vertices(&mut copy);
        assert_eq!(copy.deep_check(Some(body)), vec![]);
        let lost = before - copy.body(body).mass_properties(1e-6).expect("converges").volume;
        // The ends add or take up to 3 % at r = 0.05 against edges of 0.06 to 1.
        let estimate = lost_by_cross_section(&world, edge, 0.05);
        assert!(
            (lost / estimate - 1.0).abs() < 0.05,
            "{edge:?}: {lost} against {estimate}"
        );
    }
}

#[test]
fn the_pieces_of_the_side_face_of_the_square_ring_cut_across_meet_at_its_side_edge_and_are_not_merged() {
    // A block across the start of the path leaves four runs of the side face: pieces on one surface, each meeting the
    // next at a piece of the side edge, at two places of it.
    let mut world = World::new();
    let (body, _) = square_ring_cut_by(&mut world, Vec3::new(-0.2, -3.0, -3.0), Vec3::new(0.2, 3.0, 3.0));
    let edges: Vec<EdgeId> = world.edges().iter().map(|(e, _)| e).collect();
    let rails: Vec<EdgeId> = edges
        .iter()
        .copied()
        .filter(|&e| world.edge(e).lies_at_two_places())
        .collect();
    assert_eq!(rails.len(), 4, "one piece of the side edge between each two runs");
    let faces = |world: &World| {
        world
            .bodies()
            .iter()
            .map(|(b, _)| world.body(b).faces().count())
            .sum::<usize>()
    };
    let before = faces(&world);
    world.merge_faces_along(&edges);
    assert_eq!(
        faces(&world),
        before,
        "the pieces meet at an angle where their surface meets itself"
    );
    assert!(rails.iter().all(|&e| world.edges().try_get(e).is_some()));
    assert_eq!(world.deep_check(Some(body)), vec![]);
}

#[test]
fn a_chamfer_of_an_edge_of_a_cut_into_the_square_ring_ends_at_its_side_edge() {
    // Across the ring and a notch into it, as for the rounds: each edge of the cut ends at a piece of the side edge,
    // beyond which the side face caps the chamfer at another place, in another face across the ring and in the same
    // face at the notch. The straight cross section meets its supports across them, and the contact curves are
    // known branches of its cut with the side face as well.
    let cuts = [
        (Vec3::new(2.8, -3.0, -5.0), Vec3::new(3.2, 3.0, -1.0), 8),
        (Vec3::new(2.8, 0.2, -5.0), Vec3::new(3.2, 3.0, -1.0), 8),
    ];
    for (min, max, count) in cuts {
        let mut world = World::new();
        let (body, cut) = square_ring_cut_by(&mut world, min, max);
        assert_eq!(cut.len(), count, "{min:?}");
        let before = world.body(body).mass_properties(1e-6).expect("converges").volume;
        for edge in cut {
            let mut copy = world.clone();
            crate::blend_tests::chamfer(&mut copy, body, vec![edge], 0.05, 0.05).expect("the chamfer");
            assert!(copy.check_topology(CheckScope::Operation).is_empty());
            name_edges_and_vertices(&mut copy);
            assert_eq!(copy.deep_check(Some(body)), vec![]);
            // The ends add or take up to 6 % on the shortest edge, 0.06 long, little more than the strip is wide.
            let lost = before - copy.body(body).mass_properties(1e-6).expect("converges").volume;
            let estimate = lost_by_chamfer(&world, edge, 0.05);
            assert!(
                (lost / estimate - 1.0).abs() < 0.1,
                "{edge:?}: {lost} against {estimate}"
            );
        }
    }
}

#[test]
fn a_chamfer_of_the_side_edge_of_a_square_twisted_by_a_quarter_turn_runs_on_both_rims_of_its_side_face() {
    // The one side edge runs four times around the ring, and both supports of its chamfer are the one side face, at
    // its two places along the edge: about ½ · d² along a length of about 4 · 2π · 3.
    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    let mut world = World::new();
    let sheet = sheet(&mut world, &[square()]);
    let body = world
        .sweep(
            sheet,
            &with_twist(&ring, FRAC_PI_2 / path_length(&ring)),
            name(Token::Body, 2),
            by_cell,
        )
        .expect("a twisted ring");
    world.remove_body(sheet);
    let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
    assert_eq!(edges.len(), 1, "one side edge");
    let before = world.body(body).mass_properties(1e-6).expect("converges").volume;
    let estimate = lost_by_chamfer(&world, edges[0], 0.05);
    crate::blend_tests::chamfer(&mut world, body, edges, 0.05, 0.05).expect("the chamfer");
    assert!(world.check_topology(CheckScope::Operation).is_empty());
    name_edges_and_vertices(&mut world);
    assert_eq!(world.deep_check(Some(body)), vec![]);
    let lost = before - world.body(body).mass_properties(1e-6).expect("converges").volume;
    assert!((lost / estimate - 1.0).abs() < 0.01, "{lost} against {estimate}");
}

/// The radius, rise per turn and turns of the helix of the tests of a sweep along a helix, about the x axis from
/// (0, 2, 0): its tangent there crosses the ground plane, in which the profiles lie, and so does its axis.
const SPRING: (f64, f64, f64) = (2.0, 1.0, 1.25);

/// The helix of [`SPRING`], left-handed if `left`, tapered by `taper`, as a path of one segment about the x axis.
fn spring_path(left: bool, taper: f64) -> SweepPath {
    let (radius, pitch, turns) = SPRING;
    let frame = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
    let helix = pm_geometry::SurfaceCurve::helix(&frame, radius, pitch * turns, turns, left, taper);
    let piece = ChainPiece::new(Curve::Surface(std::sync::Arc::new(helix)), 0.0, 1.0, false);
    SweepPath {
        chain: CurveChain::new(vec![piece], false),
        directions: vec![Some(Vec3::X)],
        twist: 0.0,
        orientation: SweepOrientation::FollowsPath,
    }
}

/// Sweeps `profile` along `path`: the checked volume and number of faces, or the failure.
fn spring(profile: &[ProfileLoop], path: &SweepPath) -> Result<(f64, usize), SweepError> {
    let mut world = World::new();
    let sheet = sheet(&mut world, profile);
    let solid = world.sweep(sheet, path, name(Token::Body, 2), by_cell)?;
    assert!(!world.body(solid).crosses_itself());
    Ok(checked(&mut world, sheet, solid))
}

#[test]
fn a_round_wire_along_a_helix_is_a_spring_of_the_volume_of_its_screw() {
    let (radius, _, turns) = SPRING;
    let wire = 0.3;
    for left in [false, true] {
        let (volume, faces) = spring(
            &[circle(Vec3::new(0.0, radius, 0.0), wire, Direction::Along)],
            &spring_path(left, 0.0),
        )
        .expect("a spring");
        // The screw about x moves the profile in the plane z = 0 across it at the speed y per radian: the volume is the
        // area times its distance from the axis times the angle, as by Pappus, the rise along the plane adding nothing.
        assert_volume(volume, PI * wire * wire * radius * TAU * turns);
        assert_eq!(faces, 1 + 2, "one side face and two caps");
    }
}

#[test]
fn a_thread_profile_narrower_than_the_pitch_sweeps_along_a_helix() {
    let (radius, pitch, turns) = SPRING;
    // A triangle in the plane of the axis, 0.9 of the pitch wide along it, its tip towards the axis.
    let (base, tip) = (radius + 0.5, radius - 0.2);
    let triangle = polygon(&[
        Vec3::new(-0.45 * pitch, base, 0.0),
        Vec3::new(0.0, tip, 0.0),
        Vec3::new(0.45 * pitch, base, 0.0),
    ]);
    let (volume, faces) = spring(&[triangle], &spring_path(false, 0.0)).expect("a thread");
    let area = 0.5 * 0.9 * pitch * (base - tip);
    let centroid = (2.0 * base + tip) / 3.0;
    assert_volume(volume, area * centroid * TAU * turns);
    assert_eq!(faces, 3 + 2);
}

#[test]
fn a_profile_whose_turns_overlap_or_touch_is_refused() {
    let (radius, pitch, _) = SPRING;
    for wire in [0.6 * pitch, 0.5 * pitch] {
        let refused = spring(
            &[circle(Vec3::new(0.0, radius, 0.0), wire, Direction::Along)],
            &spring_path(false, 0.0),
        );
        assert_eq!(refused.err(), Some(SweepError::TurnsOverlap(0)), "a wire of {wire}");
    }
    let apart = spring(
        &[circle(Vec3::new(0.0, radius, 0.0), 0.49 * pitch, Direction::Along)],
        &spring_path(false, 0.0),
    );
    assert!(apart.is_ok(), "{apart:?}");
}

#[test]
fn a_helix_is_swept_only_about_its_axis() {
    let wire = [circle(Vec3::new(0.0, SPRING.0, 0.0), 0.3, Direction::Along)];
    let mut askew = spring_path(false, 0.0);
    askew.directions = vec![Some(Vec3::Z)];
    assert_eq!(
        spring(&wire, &askew).err(),
        Some(SweepError::UnsupportedPath(0)),
        "a direction off the axis"
    );
}

#[test]
fn a_tapered_spring_sweeps_and_one_whose_turns_overlap_along_the_cone_is_refused() {
    let (radius, pitch, _) = SPRING;
    for taper in [0.1, -0.1] {
        // The turns lie pitch / cos α apart along the generator; a wire of 0.9 of the pitch stays clear of the next.
        let thin = [circle(Vec3::new(0.0, radius, 0.0), 0.45 * pitch, Direction::Along)];
        let (volume, faces) = spring(&thin, &spring_path(false, taper)).expect("a tapered spring");
        assert!(volume > 0.0 && faces == 3, "taper {taper}: {volume}, {faces}");
        let thick = [circle(Vec3::new(0.0, radius, 0.0), 0.55 * pitch, Direction::Along)];
        assert_eq!(
            spring(&thick, &spring_path(false, taper)).err(),
            Some(SweepError::TurnsOverlap(0)),
            "taper {taper}"
        );
    }
}
