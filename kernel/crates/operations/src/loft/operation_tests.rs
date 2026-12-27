//! Tests of the loft as an operation: every result checked (topology, names, the deep check, a closed shell), measured
//! against its volume (by the prismatoid rule for ruled surfaces between parallel planes, h/6 · (A₀ + 4 A_m + A₁) with
//! A_m the area of the midpoints of the rulings) and tessellated; the shapes of the matching, the smooth side edges,
//! three sections, holes, the names of all cells, the loft against the extrusion, and every failure.

use std::f64::consts::{FRAC_PI_2, PI, SQRT_2};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    ChainPiece, Circle, Curve, CurveChain, CurveEval, Cylinder, Ellipse, Frame, Line, Line2, PCurve, PCurveEval,
    Surface, SurfaceCurve, SurfaceEval,
};
use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3, asin, cos, sin, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, Closedness, Direction, Facing, World};

use super::tests::{angle_of, circle, connection, polygon, regular, ring, sheet, sheets, square, vertex_at};
use super::{GuideInfluence, LoftCell, LoftEnds, LoftError, LoftPoint, SheetConnection, SheetGuide};
use crate::prelude::*;
use crate::tests::{assert_mesh_encloses, entity, name, name_edges_and_vertices, segment};
use crate::{ProfileLoop, ProfileSegment, SweepCell, SweepEnd};

/// Names the faces after their cell, as the feature does, a side face after the edges of its piece and its place
/// among the side faces; edges and vertices implicit.
pub(crate) fn namer() -> impl FnMut(&World, LoftCell<'_>) -> Option<Name> {
    let feature = name(Token::Loft, 1);
    let mut sides = 0;
    move |world, cell| match cell {
        LoftCell::Side(edges, _) => {
            sides += 1;
            let mut sources: Vec<Name> = edges
                .iter()
                .map(|&e| world.edge(e).name().cloned().expect("the edges of a section are named"))
                .collect();
            sources.push(name(Token::Arc, sides));
            Some(Name::created(feature.clone(), Token::Side, sources))
        }
        LoftCell::Cap(_, SweepEnd::Start) => Some(Name::created(feature.clone(), Token::Start, vec![])),
        LoftCell::Cap(_, SweepEnd::End) => Some(Name::created(feature.clone(), Token::End, vec![])),
        LoftCell::Rail(..)
        | LoftCell::JointVertex(..)
        | LoftCell::Joint(..)
        | LoftCell::EdgeCopy(..)
        | LoftCell::VertexCopy(..)
        | LoftCell::Apex(_) => None,
    }
}

/// Lofts `sections`, removes them, checks the topology, names and deep-checks the result, tessellates it and returns
/// its world, the solid, its exact volume and the number of its faces.
fn lofted(world: &mut World, sections: &[BodyId], start: Option<pm_topology::VertexId>) -> (BodyId, f64, usize) {
    lofted_through(world, sections, start, &[])
}

/// As [`lofted`], through the connections `connections`.
fn lofted_through(
    world: &mut World,
    sections: &[BodyId],
    start: Option<pm_topology::VertexId>,
    connections: &[SheetConnection],
) -> (BodyId, f64, usize) {
    lofted_along(world, sections, start, connections, &[])
}

/// As [`lofted`], through the connections `connections` and along the guides `guides`.
fn lofted_along(
    world: &mut World,
    sections: &[BodyId],
    start: Option<pm_topology::VertexId>,
    connections: &[SheetConnection],
    guides: &[SheetGuide],
) -> (BodyId, f64, usize) {
    lofted_under(world, sections, start, connections, guides, GuideInfluence::ToNextSharp)
}

/// As [`lofted_along`], with the guides acting under `influence`.
fn lofted_under(
    world: &mut World,
    sections: &[BodyId],
    start: Option<pm_topology::VertexId>,
    connections: &[SheetConnection],
    guides: &[SheetGuide],
    influence: GuideInfluence,
) -> (BodyId, f64, usize) {
    let solid = world
        .loft(
            sections,
            LoftEnds::NONE,
            start,
            connections,
            guides,
            influence,
            name(Token::Body, 2),
            namer(),
        )
        .expect("a loft");
    for &s in sections {
        world.remove_body(s);
    }
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_edges_and_vertices(world);
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
    assert_eq!(world.deep_check(None), vec![]);
    let body = world.body(solid);
    assert_eq!(body.outer_shell().expect("a shell").closedness(), Closedness::Closed);
    let volume = body.mass_properties(1e-10).expect("converges").volume;
    assert_mesh_encloses(world, solid, volume);
    (solid, volume, body.faces().count())
}

fn assert_volume(volume: f64, exact: f64) {
    assert!(
        (volume - exact).abs() <= 1e-7 * exact,
        "volume {volume} against {exact}"
    );
}

/// The area of the polygon through `points` in the xy plane, counterclockwise positive.
fn area_of(points: &[Vec3]) -> f64 {
    let n = points.len();
    (0..n)
        .map(|i| {
            let (a, b) = (points[i], points[(i + 1) % n]);
            a.x * b.y - b.x * a.y
        })
        .sum::<f64>()
        / 2.0
}

/// The square of side `side` about the origin at the height `z`, counterclockwise from its lower left corner.
pub(crate) fn square_of(side: f64, z: f64) -> ProfileLoop {
    let h = side / 2.0;
    polygon(&[(-h, -h), (h, -h), (h, h), (-h, h)], z)
}

#[test]
fn two_squares_make_a_frustum_of_a_pyramid() {
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false);
    let b = sheet(&mut world, &[square_of(2.0, 3.0)], 3.0, false);
    let (_, volume, faces) = lofted(&mut world, &[a, b], None);
    let (a1, a2, h) = (16.0, 4.0, 3.0);
    assert_volume(volume, h / 3.0 * (a1 + a2 + sqrt(a1 * a2)));
    assert_eq!(faces, 6);
}

#[test]
fn a_square_upside_down_makes_the_same_frustum() {
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false);
    // Counterclockwise seen from below, its normal down.
    let b = sheet(
        &mut world,
        &[polygon(&[(-1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (1.0, -1.0)], 3.0)],
        3.0,
        true,
    );
    let (_, volume, faces) = lofted(&mut world, &[a, b], None);
    assert_volume(volume, 28.0);
    assert_eq!(faces, 6);
}

#[test]
fn two_coaxial_circles_make_a_frustum_of_a_cone() {
    let mut world = World::new();
    let a = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
    let b = sheet(
        &mut world,
        &[circle(Vec3::new(0.0, 0.0, 3.0), 1.0, Direction::Along)],
        3.0,
        false,
    );
    let (solid, volume, faces) = lofted(&mut world, &[a, b], None);
    let (r1, r2, h) = (2.0, 1.0, 3.0);
    assert_volume(volume, PI * h * (r1 * r1 + r1 * r2 + r2 * r2) / 3.0);
    assert_eq!(faces, 3, "two caps and one side face of two rings");
    let cones = world
        .body(solid)
        .faces()
        .filter(|f| matches!(f.surface(), Surface::Cone(_)))
        .count();
    assert_eq!(cones, 1);
}

#[test]
fn a_circle_against_a_square_has_four_arcs_and_the_volume_of_its_rulings() {
    let mut world = World::new();
    let a = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
    let b = sheet(&mut world, &[square(4.0)], 4.0, false);
    let (_, volume, faces) = lofted(&mut world, &[a, b], None);
    assert_eq!(faces, 6, "two caps and four side faces");
    assert_eq!(
        world.edges().live(),
        4 + 4 + 4,
        "four arcs, four sides, four side edges"
    );
    // The rulings run from the arc of the circle between the polar directions of two corners to the side between
    // them, in proportion to the parameters.
    let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
    let samples = 2000;
    let mut middle = Vec::new();
    for k in 0..4 {
        let (a, b) = (corners[k], corners[(k + 1) % 4]);
        for i in 0..samples {
            let u = f64::from(i) / f64::from(samples);
            let angle = 5.0 * PI / 4.0 + FRAC_PI_2 * (k as f64 + u);
            let below = Vec3::new(2.0 * cos(angle), 2.0 * sin(angle), 0.0);
            let above = Vec3::new(a.0 + (b.0 - a.0) * u, a.1 + (b.1 - a.1) * u, 0.0);
            middle.push((below + above) * 0.5);
        }
    }
    let h = 4.0;
    assert!((volume - h / 6.0 * (4.0 * PI + 4.0 * area_of(&middle) + 4.0)).abs() < 1e-5);
}

/// The rectangle of `w` by `h` about the origin with its corners rounded by `r`, counterclockwise from the start of its
/// bottom side: four lines and four quarter arcs, each tangent to the next.
fn rounded(w: f64, h: f64, r: f64, z: f64) -> ProfileLoop {
    let (x, y) = (w / 2.0, h / 2.0);
    let p = |a: f64, b: f64| Vec3::new(a, b, z);
    let arc = |cx: f64, cy: f64, from: f64, n: u32| ProfileSegment {
        curve: Curve::Circle(Circle::new(
            Frame::new(p(cx, cy), Vec3::Z, Vec3::X).expect("not parallel"),
            r,
        )),
        t0: from,
        t1: from + FRAC_PI_2,
        direction: Direction::Along,
        name: entity(n),
    };
    let corners = vec![
        p(-x + r, -y),
        p(x - r, -y),
        p(x, -y + r),
        p(x, y - r),
        p(x - r, y),
        p(-x + r, y),
        p(-x, y - r),
        p(-x, -y + r),
    ];
    let segments = vec![
        segment(corners[0], corners[1], 1),
        arc(x - r, -y + r, -FRAC_PI_2, 2),
        segment(corners[2], corners[3], 3),
        arc(x - r, y - r, 0.0, 4),
        segment(corners[4], corners[5], 5),
        arc(-x + r, y - r, FRAC_PI_2, 6),
        segment(corners[6], corners[7], 7),
        arc(-x + r, -y + r, PI, 8),
    ];
    ProfileLoop { segments, corners }
}

/// Asserts that the faces on both sides of every smooth edge of `solid` have the same normal at its middle, and returns
/// the number of smooth edges.
fn assert_smooth_edges_are_tangent(world: &World, solid: BodyId) -> usize {
    let mut smooth = 0;
    for edge in world.body(solid).edges().filter(|e| e.is_smooth()) {
        smooth += 1;
        let t = (edge.t0() + edge.t1()) / 2.0;
        let normals: Vec<Vec3> = edge
            .lanes()
            .map(|lane| lane.face().normal(lane.pcurve().eval(t)))
            .collect();
        assert_eq!(normals.len(), 2);
        assert!(
            normals[0].angle(normals[1]) < 1e-8,
            "the faces at a smooth edge are tangent, at an angle of {}",
            normals[0].angle(normals[1])
        );
    }
    smooth
}

#[test]
fn a_circle_against_a_rounded_rectangle_has_eight_arcs_and_smooth_side_edges() {
    let mut world = World::new();
    let a = sheet(&mut world, &[circle(Vec3::ZERO, 3.0, Direction::Along)], 0.0, false);
    let b = sheet(&mut world, &[rounded(4.0, 2.0, 0.5, 5.0)], 5.0, false);
    let (solid, _, faces) = lofted(&mut world, &[a, b], None);
    assert_eq!(faces, 10, "two caps and eight side faces");
    assert_eq!(
        assert_smooth_edges_are_tangent(&world, solid),
        8,
        "every side edge is smooth"
    );
}

#[test]
fn two_rounded_rectangles_of_different_proportion_join_tangentially() {
    let mut world = World::new();
    let a = sheet(&mut world, &[rounded(6.0, 2.0, 0.8, 0.0)], 0.0, false);
    let b = sheet(&mut world, &[rounded(3.0, 4.0, 0.4, 4.0)], 4.0, false);
    let (solid, _, faces) = lofted(&mut world, &[a, b], None);
    assert_eq!(faces, 10);
    assert_eq!(assert_smooth_edges_are_tangent(&world, solid), 8);
}

#[test]
fn three_sections_are_interpolated_twice_continuously_across_the_middle() {
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false);
    let b = sheet(
        &mut world,
        &[circle(Vec3::new(0.0, 0.0, 2.0), 1.5, Direction::Along)],
        2.0,
        false,
    );
    let c = sheet(&mut world, &[square_of(2.0, 5.0)], 5.0, false);
    let (solid, volume, faces) = lofted(&mut world, &[a, b, c], None);
    assert_eq!(faces, 6, "no edges at the middle section");
    assert!(volume > 0.0);
    for face in world.body(solid).faces() {
        let Surface::Loft(loft) = face.surface() else {
            continue;
        };
        let nodes = loft.blend().nodes();
        assert_eq!(nodes.len(), 3);
        let (v, eps) = (nodes[1], 1e-6);
        for u in [0.1, 0.5, 0.9] {
            let below = face.surface().derivatives(u, v - eps, 2).at(0, 2);
            let above = face.surface().derivatives(u, v + eps, 2).at(0, 2);
            assert!(
                below.dist(above) < 1e-3,
                "S_vv jumps at the middle section: {below:?} {above:?}"
            );
        }
    }
}

#[test]
fn a_tube_with_a_hole_lofts_its_hole_too() {
    let mut world = World::new();
    let hole = |z: f64, r: f64| circle(Vec3::new(0.0, 0.0, z), r, Direction::Against);
    let a = sheet(&mut world, &[square_of(4.0, 0.0), hole(0.0, 1.0)], 0.0, false);
    let b = sheet(&mut world, &[square_of(2.0, 3.0), hole(3.0, 0.5)], 3.0, false);
    let (_, volume, faces) = lofted(&mut world, &[a, b], None);
    assert_volume(volume, 28.0 - PI * 3.0 * (1.0 + 0.5 + 0.25) / 3.0);
    assert_eq!(faces, 7);
}

/// The side faces of `bodies`, every face but the caps the namer names: each by its name, its surface and its facing,
/// sorted by name.
fn side_faces(world: &World, bodies: &[BodyId]) -> Vec<(Name, Surface, Facing)> {
    let feature = name(Token::Loft, 1);
    let caps = [Token::Start, Token::End].map(|role| Name::created(feature.clone(), role, vec![]));
    let mut sides: Vec<(Name, Surface, Facing)> = bodies
        .iter()
        .flat_map(|&b| world.body(b).faces())
        .filter(|f| !caps.contains(f.name()))
        .map(|f| (f.name().clone(), f.surface().clone(), f.facing()))
        .collect();
    sides.sort_by(|a, b| a.0.cmp(&b.0));
    sides
}

/// Lofts the sections `sections` makes in a world into a solid and, in another world, into sheets, and asserts that
/// the faces of the sheets are the side faces of the solid: the same names, surfaces and facings. Returns the world of
/// the sheets and the sheets, checked as sheets of one shell each.
fn sheets_against_solid(sections: impl Fn(&mut World) -> Vec<BodyId>) -> (World, Vec<BodyId>) {
    let mut of_solid = World::new();
    let bodies = sections(&mut of_solid);
    let (solid, ..) = lofted(&mut of_solid, &bodies, None);
    let expected = side_faces(&of_solid, &[solid]);

    let mut world = World::new();
    let bodies = sections(&mut world);
    let sheets = world
        .loft_surface(
            &mut sheets(&bodies),
            LoftEnds::NONE,
            None,
            &[],
            &[],
            GuideInfluence::ToNextSharp,
            name(Token::Body, 2),
            namer(),
        )
        .expect("the sheets of the sections");
    for &b in &bodies {
        world.remove_body(b);
    }
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_edges_and_vertices(&mut world);
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
    assert_eq!(world.deep_check(None), vec![]);
    assert_eq!(side_faces(&world, &sheets), expected);
    for &sheet in &sheets {
        let body = world.body(sheet);
        assert_eq!((body.kind(), body.data().shells().len()), (BodyKind::Sheet, 1));
    }
    (world, sheets)
}

#[test]
fn the_sheets_of_a_loft_are_the_side_faces_of_its_solid_without_caps() {
    let (world, sheets) = sheets_against_solid(|world| {
        vec![
            sheet(world, &[square_of(4.0, 0.0)], 0.0, false),
            sheet(world, &[square_of(2.0, 3.0)], 3.0, false),
        ]
    });
    assert_eq!(sheets.len(), 1);
    let body = world.body(sheets[0]);
    assert_eq!(
        (body.faces().count(), body.edges().count(), body.vertices().count()),
        (4, 12, 8)
    );
    assert_eq!(body.outer_shell().expect("a shell").closedness(), Closedness::Open);
    let boundary = body.edges().filter(|e| e.data().lane_count() == 1).count();
    assert_eq!(boundary, 8, "the copies of both squares");
    // Four trapezia between the sides 4 and 2, their slant height √(3² + 1²).
    let area = body.area(1e-10).expect("converges");
    assert!((area - 4.0 * 3.0 * sqrt(10.0)).abs() < 1e-8, "{area}");
    // A section read upside down and one of another shape are the solid's as well.
    sheets_against_solid(|world| {
        let upside_down = polygon(&[(-1.0, -1.0), (-1.0, 1.0), (1.0, 1.0), (1.0, -1.0)], 3.0);
        vec![
            sheet(world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false),
            sheet(world, &[upside_down], 3.0, true),
        ]
    });
}

#[test]
fn the_contours_of_a_section_with_a_hole_loft_into_a_sheet_each() {
    let (world, sheets) = sheets_against_solid(|world| {
        let hole = |z: f64, r: f64| circle(Vec3::new(0.0, 0.0, z), r, Direction::Against);
        vec![
            sheet(world, &[square_of(4.0, 0.0), hole(0.0, 1.0)], 0.0, false),
            sheet(world, &[square_of(2.0, 3.0), hole(3.0, 0.5)], 3.0, false),
        ]
    });
    assert_eq!(sheets.len(), 2, "the walls and the wall of the hole share no edge");
    let faces: Vec<usize> = sheets.iter().map(|&s| world.body(s).faces().count()).collect();
    assert_eq!(faces, vec![4, 1]);
    assert_eq!(world.body(sheets[0]).name(), world.body(sheets[1]).name());
    // The cone of the hole between the radii 1 and 0.5 over the height 3 faces its axis, away from the area.
    let cone = world.body(sheets[1]).faces().next().expect("a face");
    let uv = cone.uv_box().center();
    let at = cone.surface().eval(uv.x, uv.y);
    assert!(cone.normal(uv).dot(Vec3::new(-at.x, -at.y, 0.0)) > 0.0);
}

#[test]
fn a_sheet_may_leave_its_sections_to_both_sides_and_faces_as_without() {
    // A circle of radius 2 and one of radius 1 above it, tilted about x: tilted by 10° the side arrives at its plane
    // from one side, by 70° from both.
    for degrees in [10.0, 70.0] {
        let tilt = degrees * PI / 180.0;
        let normal = Vec3::new(0.0, -sin(tilt), cos(tilt));
        let frame = Frame::new(Vec3::new(0.0, 0.0, 1.0), normal, Vec3::X).expect("not parallel");
        for tilted_first in [false, true] {
            let mut world = World::new();
            let flat = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
            let ring = ring(Curve::Circle(Circle::new(frame, 1.0)), Direction::Along);
            let plane = pm_geometry::Plane::new(frame);
            let tilted = world
                .planar_sheet(plane, &[ring], name(Token::Region, 2), name(Token::Body, 3))
                .expect("a valid profile");
            let sections = if tilted_first { [tilted, flat] } else { [flat, tilted] };
            let solid = world.loft(
                &sections,
                LoftEnds::NONE,
                None,
                &[],
                &[],
                GuideInfluence::ToNextSharp,
                name(Token::Body, 4),
                namer(),
            );
            let end = if tilted_first { SweepEnd::Start } else { SweepEnd::End };
            let refused_at = match solid {
                Ok(solid) => {
                    world.remove_body(solid);
                    None
                }
                Err(LoftError::Reverses { end: there, at }) if there == end => Some(at),
                Err(other) => panic!("{other:?}"),
            };
            assert_eq!(
                refused_at.is_some(),
                degrees > 60.0,
                "caps close the solid only at the small tilt"
            );
            let made = world
                .loft_surface(
                    &mut sheets(&sections),
                    LoftEnds::NONE,
                    None,
                    &[],
                    &[],
                    GuideInfluence::ToNextSharp,
                    name(Token::Body, 2),
                    namer(),
                )
                .expect("a sheet has no cap");
            for section in sections {
                world.remove_body(section);
            }
            assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
            name_edges_and_vertices(&mut world);
            assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
            assert_eq!(world.deep_check(None), vec![]);
            let [made] = made[..] else { panic!("one sheet") };
            for face in world.body(made).faces() {
                let uv = face.uv_box().center();
                let at = face.surface().eval(uv.x, uv.y);
                let outward = Vec3::new(at.x, at.y, 0.0);
                assert!(
                    face.normal(uv).dot(outward) > 0.0,
                    "tilted by {degrees}°, first: {tilted_first}"
                );
                // The ruling through the place where the solid is refused lies in the plane of the tilted circle.
                if let Some(at) = refused_at {
                    let ((there, off), bounds) = (face.surface().project(at, face.uv_box()), face.uv_box());
                    assert!(off < 1e-9, "on the side face: {off}");
                    let ends = [bounds.min.y, bounds.max.y].map(|v| face.surface().eval(there.x, v));
                    assert!((ends[1] - ends[0]).dot(normal).abs() < 0.02, "{at:?}");
                }
            }
        }
    }
}

#[test]
fn a_sheet_that_folds_is_refused_at_the_place() {
    // A square below, a C-shape above: a side of the square running along −x is matched to the inner side of the C
    // running along +x.
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false);
    let c = [
        (-2.0, -2.0),
        (2.0, -2.0),
        (2.0, -1.0),
        (-1.0, -1.0),
        (-1.0, 1.0),
        (2.0, 1.0),
        (2.0, 2.0),
        (-2.0, 2.0),
    ];
    let b = sheet(&mut world, &[polygon(&c, 3.0)], 3.0, false);
    let result = world.loft_surface(
        &mut sheets(&[a, b]),
        LoftEnds::NONE,
        None,
        &[],
        &[],
        GuideInfluence::ToNextSharp,
        name(Token::Body, 2),
        namer(),
    );
    let Err(LoftError::Folds { at, .. }) = result else {
        panic!("{result:?}")
    };
    assert!(at.z > 0.0 && at.z < 3.0, "between the sections: {at:?}");
}

#[test]
fn a_loft_of_sheets_is_never_asked_for_a_cap_and_fails_as_the_solid() {
    let mut world = World::new();
    let a = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
    let b = sheet(&mut world, &[square(4.0)], 4.0, false);
    let mut cells = Vec::new();
    world
        .loft_surface(
            &mut sheets(&[a, b]),
            LoftEnds::NONE,
            None,
            &[],
            &[],
            GuideInfluence::ToNextSharp,
            name(Token::Body, 2),
            |_, cell| {
                cells.push(format!("{cell:?}"));
                match cell {
                    LoftCell::Side(..) => Some(name(Token::Side, cells.len() as u32)),
                    LoftCell::Cap(..) => panic!("sheets have no caps"),
                    _ => None,
                }
            },
        )
        .expect("a loft");
    let count = |kind: &str| cells.iter().filter(|c| c.starts_with(kind)).count();
    assert_eq!(
        (count("Side"), count("Rail"), count("EdgeCopy"), count("VertexCopy")),
        (4, 4, 8, 8)
    );
    assert_eq!(cells.len(), 24, "every cell of the solid but its two caps");
    // Two sections in one plane are too short for sheets as for a solid.
    let c = sheet(&mut world, &[square(4.0)], 4.0, false);
    assert_eq!(
        world.loft_surface(
            &mut sheets(&[b, c]),
            LoftEnds::NONE,
            None,
            &[],
            &[],
            GuideInfluence::ToNextSharp,
            name(Token::Body, 3),
            namer()
        ),
        Err(LoftError::TooShort(1))
    );
}

#[test]
fn an_ellipse_against_an_ellipse_is_matched_in_the_parameter() {
    let mut world = World::new();
    let ellipse = |c: Vec3, a: f64, b: f64| {
        let frame = Frame::new(c, Vec3::Z, Vec3::X).expect("not parallel");
        ring(Curve::Ellipse(Ellipse::new(frame, a, b)), Direction::Along)
    };
    let a = sheet(&mut world, &[ellipse(Vec3::ZERO, 3.0, 1.0)], 0.0, false);
    // On one axis, so that the point of the upper ellipse nearest to the seam (3, 0) of the lower one is its own seam.
    let b = sheet(&mut world, &[ellipse(Vec3::new(0.0, 0.0, 3.0), 2.0, 1.5)], 3.0, false);
    let (_, volume, faces) = lofted(&mut world, &[a, b], None);
    assert_eq!(faces, 3);
    // The midpoints of the rulings at the same parameter form the ellipse of the mean axes, 2.5 by 1.25; affine in the
    // arc length they would not.
    assert_volume(volume, 3.0 / 6.0 * (3.0 * PI + 4.0 * PI * 2.5 * 1.25 + 3.0 * PI));
}

#[test]
fn offset_ellipses_with_opposite_major_axes_loft_without_a_twist() {
    // Library part 00883094 scaled down, which failed as folded while the rings were matched seam on seam: the upper
    // ellipse begins at its point nearest to the seam of the lower one instead.
    let mut world = World::new();
    let lower = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let lower = Curve::Ellipse(Ellipse::new(lower, 5.08, 1.27));
    let upper = Frame::new(Vec3::new(0.0, -5.08, 12.7), Vec3::Z, -Vec3::X).expect("not parallel");
    let upper = Curve::Ellipse(Ellipse::new(upper, 1.5875, 0.635));
    let a = sheet(&mut world, &[ring(lower.clone(), Direction::Along)], 0.0, false);
    let b = sheet(&mut world, &[ring(upper.clone(), Direction::Along)], 12.7, false);
    let (_, volume, faces) = lofted(&mut world, &[a, b], None);
    assert_eq!(faces, 3);
    // The rulings join the points at the same u, the upper ellipse turned by the parameter of its point nearest to the
    // seam (5.08, 0, 0); the prismatoid rule with the area of their midpoints, summed over a fine polygon.
    let (shift, _) = upper.project(Vec3::new(5.08, 0.0, 0.0), 0.0, 2.0 * PI);
    let samples = 20_000;
    let at = |c: &Curve, t: f64| {
        let p = c.eval(t);
        Vec3::new(p.x, p.y, 0.0)
    };
    let ring_of = |f: &dyn Fn(f64) -> Vec3| -> Vec<Vec3> {
        (0..samples)
            .map(|i| f(2.0 * PI * f64::from(i) / f64::from(samples)))
            .collect()
    };
    let bottom = area_of(&ring_of(&|t| at(&lower, t)));
    let top = area_of(&ring_of(&|t| at(&upper, t + shift)));
    let middle = area_of(&ring_of(&|t| (at(&lower, t) + at(&upper, t + shift)) * 0.5));
    assert_volume(volume, 12.7 / 6.0 * (bottom + 4.0 * middle + top));
}

#[test]
fn a_profile_lofted_to_its_translate_is_its_extrusion() {
    let vector = Vec3::new(0.5, 0.3, 4.0);
    let profile = |z: f64| rounded(4.0, 2.0, 0.5, z);
    let mut world = World::new();
    let a = sheet(&mut world, &[profile(0.0)], 0.0, false);
    let moved = {
        let p = profile(0.0);
        let t = pm_numerics::Transform::from_translation(vector);
        ProfileLoop {
            segments: p
                .segments
                .iter()
                .map(|s| ProfileSegment {
                    curve: s.curve.transformed(&t),
                    ..s.clone()
                })
                .collect(),
            corners: p.corners.iter().map(|&c| c + vector).collect(),
        }
    };
    let b = sheet(&mut world, &[moved], 4.0, false);
    let (solid, volume, faces) = lofted(&mut world, &[a, b], None);
    let mut other = World::new();
    let c = sheet(&mut other, &[profile(0.0)], 0.0, false);
    let extruded = other
        .extrude(c, vector, name(Token::Body, 3), |w, cell| match cell {
            SweepCell::Side(e, _) => Some(Name::created(
                name(Token::Extrude, 1),
                Token::Side,
                vec![w.edge(e).name().cloned().expect("named")],
            )),
            SweepCell::Cap(_, SweepEnd::Start) => Some(Name::created(name(Token::Extrude, 1), Token::Start, vec![])),
            SweepCell::Cap(_, SweepEnd::End) => Some(Name::created(name(Token::Extrude, 1), Token::End, vec![])),
            SweepCell::Rail(..) | SweepCell::EdgeCopy(..) | SweepCell::VertexCopy(..) => None,
        })
        .expect("an extrusion");
    let expected = other.body(extruded).mass_properties(1e-10).expect("converges").volume;
    assert_volume(volume, expected);
    assert_eq!(faces, other.body(extruded).faces().count());
    let kinds = |w: &World, b: BodyId| {
        let mut kinds: Vec<String> = w
            .body(b)
            .faces()
            .map(|f| format!("{:?}", std::mem::discriminant(f.surface())))
            .collect();
        kinds.sort();
        kinds
    };
    assert_eq!(
        kinds(&world, solid),
        kinds(&other, extruded),
        "the same kinds of surfaces"
    );
}

#[test]
fn a_circle_against_a_rectangle_from_two_corners_gives_two_shapes() {
    let corners = [(-2.0, -1.0), (2.0, -1.0), (2.0, 1.0), (-2.0, 1.0)];
    let mut first = Vec::new();
    for (x, y) in [(-2.0, -1.0), (2.0, -1.0)] {
        let mut world = World::new();
        let a = sheet(&mut world, &[polygon(&corners, 0.0)], 0.0, false);
        let b = sheet(
            &mut world,
            &[circle(Vec3::new(0.0, 0.0, 4.0), 3.0, Direction::Along)],
            4.0,
            false,
        );
        let start = vertex_at(&world, Vec3::new(x, y, 0.0));
        let (solid, _, faces) = lofted(&mut world, &[a, b], Some(start));
        assert_eq!(faces, 6);
        // The vertices of the circle above, after splitting: the first in the polar direction of the start corner.
        let top: Vec<Vec3> = world
            .body(solid)
            .vertices()
            .map(|v| v.point())
            .filter(|p| (p.z - 4.0).abs() < 1e-9)
            .collect();
        let polar = angle_of(Vec3::new(x, y, 0.0));
        let expected = Vec3::new(3.0 * cos(polar), 3.0 * sin(polar), 4.0);
        assert!(top.iter().any(|p| p.dist(expected) < 1e-9));
        first.push(expected);
    }
    assert!(first[0].dist(first[1]) > 1.0, "the arcs of the circle lie elsewhere");
}

#[test]
fn every_cell_is_named_once_by_what_it_arises_from() {
    let mut world = World::new();
    let a = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
    let b = sheet(&mut world, &[square(4.0)], 4.0, false);
    let mut cells = Vec::new();
    world
        .loft(
            &[a, b],
            LoftEnds::NONE,
            None,
            &[],
            &[],
            GuideInfluence::ToNextSharp,
            name(Token::Body, 2),
            |w, cell| {
                cells.push(format!("{cell:?}"));
                match cell {
                    LoftCell::Side(edges, pieces) => {
                        assert!(pieces.is_empty(), "no guides, no parts");
                        assert_eq!(edges.len(), 2, "one edge per section");
                        assert!(
                            w.body(a).edges().any(|e| e.id() == edges[0]),
                            "the arc of the circle below"
                        );
                        assert!(
                            w.body(b).edges().any(|e| e.id() == edges[1]),
                            "the side of the square above"
                        );
                        Some(name(Token::Side, cells.len() as u32))
                    }
                    LoftCell::Cap(face, end) => {
                        let sheet = if end == SweepEnd::Start { a } else { b };
                        assert_eq!(w.body(sheet).faces().next().map(|f| f.id()), Some(face));
                        Some(name(Token::Start, cells.len() as u32))
                    }
                    LoftCell::Rail(vertices, part, _) => {
                        assert_eq!(vertices.len(), 2, "one vertex per section");
                        assert_eq!(part, 0, "no joints, one edge per side edge");
                        None
                    }
                    LoftCell::JointVertex(..) | LoftCell::Joint(..) => panic!("no guides, no joints"),
                    LoftCell::EdgeCopy(..) | LoftCell::VertexCopy(..) | LoftCell::Apex(_) => None,
                }
            },
        )
        .expect("a loft");
    let count = |kind: &str| cells.iter().filter(|c| c.starts_with(kind)).count();
    assert_eq!(count("Side"), 4);
    assert_eq!(count("Cap"), 2);
    assert_eq!(count("Rail"), 4);
    assert_eq!(count("EdgeCopy"), 8, "four arcs below, four sides above");
    assert_eq!(count("VertexCopy"), 8);
    assert_eq!(cells.len(), 26, "every cell once");
}

#[test]
fn failures_of_the_loft() {
    // Of the matching, through the operation.
    let mut world = World::new();
    let a = sheet(&mut world, &[square(0.0)], 0.0, false);
    let b = sheet(&mut world, &[square(1e-4)], 1e-4, false);
    let result = world.loft(
        &[a, b],
        LoftEnds::NONE,
        None,
        &[],
        &[],
        GuideInfluence::ToNextSharp,
        name(Token::Body, 2),
        namer(),
    );
    assert_eq!(result.err(), Some(LoftError::TooShort(1)));

    // A square below, a C-shape above: a piece of the square running along −x is matched to the inner side of the C
    // running along +x, and the ruled surface between them has no normal where its rulings meet.
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false);
    let c = [
        (-2.0, -2.0),
        (2.0, -2.0),
        (2.0, -1.0),
        (-1.0, -1.0),
        (-1.0, 1.0),
        (2.0, 1.0),
        (2.0, 2.0),
        (-2.0, 2.0),
    ];
    let b = sheet(&mut world, &[polygon(&c, 3.0)], 3.0, false);
    let result = world.loft(
        &[a, b],
        LoftEnds::NONE,
        None,
        &[],
        &[],
        GuideInfluence::ToNextSharp,
        name(Token::Body, 2),
        namer(),
    );
    assert!(matches!(result, Err(LoftError::Folds { .. })), "{result:?}");

    // A square above tilted by 70° about x: its side along y folds where the side faces turn from leaving it upwards
    // to leaving it downwards.
    let tilted = |world: &mut World, top: &[ProfileLoop], frame: Frame| {
        world
            .planar_sheet(
                pm_geometry::Plane::new(frame),
                top,
                name(Token::Region, 2),
                name(Token::Body, 3),
            )
            .expect("a valid profile")
    };
    let tilt = 70.0 * PI / 180.0;
    let (normal, along) = (
        Vec3::new(0.0, -sin(tilt), cos(tilt)),
        Vec3::new(0.0, cos(tilt), sin(tilt)),
    );
    let centre = Vec3::new(0.0, 0.0, 1.0);
    let frame = Frame::new(centre, normal, Vec3::X).expect("not parallel");
    let mut world = World::new();
    let a = sheet(&mut world, &[square(0.0)], 0.0, false);
    let corners: Vec<Vec3> = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        .iter()
        .map(|&(x, y)| centre + Vec3::X * x + along * y)
        .collect();
    let top = ProfileLoop {
        segments: (0..4)
            .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners,
    };
    let b = tilted(&mut world, &[top], frame);
    let result = world.loft(
        &[a, b],
        LoftEnds::NONE,
        None,
        &[],
        &[],
        GuideInfluence::ToNextSharp,
        name(Token::Body, 2),
        namer(),
    );
    assert!(matches!(result, Err(LoftError::Folds { piece: 1, .. })), "{result:?}");

    // A circle of radius 2 below a circle of radius 1 tilted the same way: the side face leaves the tilted circle
    // upwards on one side and downwards on the other, without folding.
    let mut world = World::new();
    let a = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
    let top = ring(Curve::Circle(Circle::new(frame, 1.0)), Direction::Along);
    let b = tilted(&mut world, &[top], frame);
    let result = world.loft(
        &[a, b],
        LoftEnds::NONE,
        None,
        &[],
        &[],
        GuideInfluence::ToNextSharp,
        name(Token::Body, 2),
        namer(),
    );
    let Err(LoftError::Reverses { end: SweepEnd::End, at }) = result else {
        panic!("{result:?}")
    };
    let (x, y) = ((at - centre).dot(Vec3::X), (at - centre).dot(along));
    assert!((sqrt(x * x + y * y) - 1.0).abs() < 1e-9, "on the tilted circle: {at:?}");

    // A hole that stays a cylinder of radius 1.45 inside a square of side 3 turned by 45° along the loft: the twisted
    // side faces of the square come closer than that to the axis halfway up, and cut the cylinder.
    let mut world = World::new();
    let hole = |z: f64| circle(Vec3::new(0.0, 0.0, z), 1.45, Direction::Against);
    let a = sheet(&mut world, &[square_of(3.0, 0.0), hole(0.0)], 0.0, false);
    let turned = regular(4, 1.5 * sqrt(2.0), FRAC_PI_2, (0.0, 0.0));
    let b = sheet(&mut world, &[polygon(&turned, 3.0), hole(3.0)], 3.0, false);
    let bodies = world.bodies().live();
    let result = world.loft(
        &[a, b],
        LoftEnds::NONE,
        None,
        &[],
        &[],
        GuideInfluence::ToNextSharp,
        name(Token::Body, 2),
        namer(),
    );
    assert_eq!(result.err(), Some(LoftError::CrossesItself));
    assert_eq!(world.bodies().live(), bodies, "the result is removed");
}

#[test]
fn a_connection_a_corner_on_twists_two_squares_into_ruled_sides() {
    let (h, side) = (3.0, 2.0);
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(side, 0.0)], 0.0, false);
    let b = sheet(&mut world, &[square_of(side, h)], h, false);
    let twist = connection(&world, &[a, b], &[Vec3::new(-1.0, -1.0, 0.0), Vec3::new(1.0, -1.0, h)]);
    let (_, volume, faces) = lofted_through(&mut world, &[a, b], None, &[twist]);
    assert_eq!(faces, 6);
    // The rulings from each corner to the next one above: the midpoints of the rulings make the square of the
    // midpoints of the sides, of area 2; h/6 · (4 + 4 · 2 + 4), against 4 h untwisted.
    assert_volume(volume, h / 6.0 * (4.0 + 4.0 * 2.0 + 4.0));
}

#[test]
fn a_connection_a_quarter_turn_on_twists_two_circles_into_a_hyperboloid() {
    let (h, r) = (3.0, 2.0);
    let mut world = World::new();
    let a = sheet(&mut world, &[circle(Vec3::ZERO, r, Direction::Along)], 0.0, false);
    let b = sheet(
        &mut world,
        &[circle(Vec3::new(0.0, 0.0, h), r, Direction::Along)],
        h,
        false,
    );
    let twist = connection(&world, &[a, b], &[Vec3::new(r, 0.0, 0.0), Vec3::new(0.0, r, h)]);
    let (_, volume, faces) = lofted_through(&mut world, &[a, b], None, &[twist]);
    assert_eq!(faces, 3, "two caps and one side face of two rings");
    // The midpoints of the rulings lie on the circle of radius r/√2: h/6 · (π r² + 4 · π r²/2 + π r²) = 2/3 π r² h,
    // against π r² h untwisted.
    assert_volume(volume, 2.0 / 3.0 * PI * r * r * h);
}

#[test]
fn a_connection_inside_the_sides_where_the_rules_match_keeps_the_shape() {
    let (h, side) = (3.0, 2.0);
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(side, 0.0)], 0.0, false);
    let b = sheet(&mut world, &[square_of(side, h)], h, false);
    let middle = connection(&world, &[a, b], &[Vec3::new(0.0, -1.0, 0.0), Vec3::new(0.0, -1.0, h)]);
    let (_, volume, faces) = lofted_through(&mut world, &[a, b], None, &[middle]);
    assert_eq!(faces, 7, "the side through the connection in two halves");
    assert_volume(volume, side * side * h);
}

#[test]
fn connections_that_cross_fail() {
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(2.0, 0.0)], 0.0, false);
    let b = sheet(&mut world, &[square_of(2.0, 3.0)], 3.0, false);
    let first = connection(
        &world,
        &[a, b],
        &[Vec3::new(-1.0, -1.0, 0.0), Vec3::new(-1.0, -1.0, 3.0)],
    );
    let second = connection(&world, &[a, b], &[Vec3::new(1.0, -1.0, 0.0), Vec3::new(-1.0, 1.0, 3.0)]);
    let third = connection(&world, &[a, b], &[Vec3::new(1.0, 1.0, 0.0), Vec3::new(1.0, -1.0, 3.0)]);
    let result = world.loft(
        &[a, b],
        LoftEnds::NONE,
        None,
        &[first, second, third],
        &[],
        GuideInfluence::ToNextSharp,
        name(Token::Body, 2),
        namer(),
    );
    // At the third connection, which comes before the second around the second section.
    let Some(LoftError::ConnectionsCross { section: 1, at }) = result.err() else {
        panic!("connections that cross at the second section");
    };
    assert!(at.dist(Vec3::new(1.0, -1.0, 3.0)) < 1e-12, "{at:?}");
}

/// The arc of the circle about `centre` of radius `r` in the vertical plane through `centre` along the horizontal
/// direction `out`, from where it meets the height `z0` to where it meets `z1` on the side of `out`, as a guide: its
/// parameter rises from z0 to z1.
fn arc_guide(centre: Vec3, r: f64, out: Vec3, (z0, z1): (f64, f64)) -> SheetGuide {
    let frame = Frame::new(centre, out.cross(Vec3::Z), out).expect("a horizontal direction");
    let at = |z: f64| asin((z - centre.z) / r);
    single(Curve::Circle(Circle::new(frame, r)), at(z0), at(z1))
}

/// The guide along the one curve `curve` over [t0, t1], of the tolerance of a sketch.
fn single(curve: Curve, t0: f64, t1: f64) -> SheetGuide {
    SheetGuide {
        chain: CurveChain::single(curve, t0, t1),
        tol: LINEAR_RESOLUTION,
    }
}

/// The radius of the circle of the centres of the tube of the torus whose belt the guided lofts make: the tube of
/// radius 2 about the height 1 meets the planes z = 0 and 2 in circles of radius 3, so 3 − √3.
fn torus_axis_radius() -> f64 {
    3.0 - sqrt(3.0)
}

/// The circle of radius `r` about the z axis at the height `z` as a sheet.
fn disc(world: &mut World, r: f64, z: f64) -> BodyId {
    sheet(world, &[circle(Vec3::new(0.0, 0.0, z), r, Direction::Along)], z, false)
}

/// The meridian of that torus on the side of `out`, from z = 0 to 2: it leaves the circles of radius 3 there at 60° to
/// their planes and bulges out to 3 − √3 + 2 halfway.
fn meridian(out: Vec3) -> SheetGuide {
    arc_guide(
        Vec3::new(0.0, 0.0, 1.0) + out * torus_axis_radius(),
        2.0,
        out,
        (0.0, 2.0),
    )
}

/// The volume of the solid between z = 0 and 2 inside the torus about the z axis with the radii R = 3 − √3 and 2 about
/// the height 1: π ∫ (R + √(4 − w²))² dw over [−1, 1] = π (2 R² + 2 R (√3 + 2π/3) + 22/3).
fn torus_belt_volume() -> f64 {
    let r = torus_axis_radius();
    PI * (2.0 * r * r + 2.0 * r * (sqrt(3.0) + 2.0 * PI / 3.0) + 22.0 / 3.0)
}

/// The volume of the solid between z = 0 and 2 whose section at the height z is the ellipse with the half axis out to
/// the meridians, a(z) = R + √(4 − (z − 1)²) with R = 3 − √3, and the radius 3 of the circles across them:
/// π ∫ 3 a dz = 3π (2 R + √3 + 2π/3).
fn stretched_belt_volume() -> f64 {
    3.0 * PI * (2.0 * torus_axis_radius() + sqrt(3.0) + 2.0 * PI / 3.0)
}

#[test]
fn two_meridians_stretch_two_circles_along_them_and_keep_them_across() {
    // As CADFS: every section is an ellipse out to the guides, as wide across them as the circles.
    let mut world = World::new();
    let (a, b) = (disc(&mut world, 3.0, 0.0), disc(&mut world, 3.0, 2.0));
    let guides = [meridian(Vec3::X), meridian(-Vec3::X)];
    let (solid, volume, faces) = lofted_along(&mut world, &[a, b], None, &[], &guides);
    assert_eq!(faces, 4, "two caps and a side face on each side of the guides");
    assert_eq!(assert_smooth_edges_are_tangent(&world, solid), 2, "both meridians");
    assert_volume(volume, stretched_belt_volume());
    let guided = world
        .body(solid)
        .faces()
        .filter(|f| matches!(f.surface(), Surface::GuidedLoft(_)))
        .count();
    assert_eq!(guided, 2);
}

#[test]
fn one_meridian_scales_a_ring_about_its_centre_into_a_belt_of_a_torus() {
    // As CADFS: the ring is scaled about its centre onto the guide, a surface of revolution of the
    // meridian.
    let mut world = World::new();
    let (a, b) = (disc(&mut world, 3.0, 0.0), disc(&mut world, 3.0, 2.0));
    let (_, volume, faces) = lofted_along(&mut world, &[a, b], None, &[], &[meridian(Vec3::X)]);
    assert_eq!(faces, 3, "two caps and one side face, closed about the guide");
    assert_volume(volume, torus_belt_volume());
}

#[test]
fn one_guide_moves_a_ring_off_its_axis_without_scaling_it() {
    // As CADFS: the circle of radius 3 on z = 0 about the z axis and the one on z = 2 about (1, 0), the
    // guide the arc about (0, 0, 11/4) in the plane y = 0 through their points (3, 0, 0) and (4, 0, 2). The circles lie
    // about no one axis, so the guide moves the circle along unscaled: every horizontal section of the solid is a disc
    // of radius 3, π · 9 · 2 in all.
    let mut world = World::new();
    let a = disc(&mut world, 3.0, 0.0);
    let b = sheet(
        &mut world,
        &[circle(Vec3::new(1.0, 0.0, 2.0), 3.0, Direction::Along)],
        2.0,
        false,
    );
    let guide = arc_guide(Vec3::new(0.0, 0.0, 2.75), sqrt(9.0 + 2.75 * 2.75), Vec3::X, (0.0, 2.0));
    let (_, volume, faces) = lofted_along(&mut world, &[a, b], None, &[], &[guide]);
    assert_eq!(faces, 3);
    assert_volume(volume, 18.0 * PI);
}

#[test]
fn a_guide_that_is_a_curve_on_a_surface_moves_a_ring_as_the_arc_it_is() {
    // The circle of radius 3 on z = 0 and the one on z = 2 about (1, 0), the guide the arc about (0, 0, 11/4) through
    // their points (3, 0, 0) and (4, 0, 2), given as a curve on the cylinder about its axis, as the Edge of a round is.
    // The loft leaves each section to one side, which is decided from the enclosure of the guide at that very section:
    // the solid is the one along the arc, discs of radius 3 over the height 2.
    let mut world = World::new();
    let a = disc(&mut world, 3.0, 0.0);
    let ring = circle(Vec3::new(1.0, 0.0, 2.0), 3.0, Direction::Along);
    let b = sheet(&mut world, &[ring], 2.0, false);
    let (centre, r) = (Vec3::new(0.0, 0.0, 2.75), sqrt(9.0 + 2.75 * 2.75));
    let frame = Frame::new(centre, Vec3::X.cross(Vec3::Z), Vec3::X).expect("a horizontal direction");
    let around = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
    let curve = SurfaceCurve::new(Surface::Cylinder(Cylinder::new(frame, r)), around);
    let at = |z: f64| asin((z - centre.z) / r);
    let guide = single(Curve::Surface(Arc::new(curve)), at(0.0), at(2.0));
    let (_, volume, faces) = lofted_along(&mut world, &[a, b], None, &[], &[guide]);
    assert_eq!(faces, 3);
    assert_volume(volume, 18.0 * PI);
}

#[test]
fn one_guide_beside_the_axis_moves_a_ring_without_scaling_it() {
    // As CADFS: the coaxial circles of radius 3, the guide the arc in the plane x = 3 that touches them,
    // bulging out to y = 2 − √3 halfway. It lies in no plane through their axis and makes no surface of revolution: the
    // circle moves along unscaled, π · 9 · 2 in all.
    let mut world = World::new();
    let (a, b) = (disc(&mut world, 3.0, 0.0), disc(&mut world, 3.0, 2.0));
    let guide = arc_guide(Vec3::new(3.0, -sqrt(3.0), 1.0), 2.0, Vec3::Y, (0.0, 2.0));
    let (_, volume, _) = lofted_along(&mut world, &[a, b], None, &[], &[guide]);
    assert_volume(volume, 18.0 * PI);
}

#[test]
fn four_meridians_keep_two_circles_round_in_a_belt_of_a_torus() {
    // As CADFS: four guides around that bulge alike keep every section a circle through them.
    let mut world = World::new();
    let (a, b) = (disc(&mut world, 3.0, 0.0), disc(&mut world, 3.0, 2.0));
    let guides = [
        meridian(Vec3::X),
        meridian(Vec3::Y),
        meridian(-Vec3::X),
        meridian(-Vec3::Y),
    ];
    let (_, volume, faces) = lofted_along(&mut world, &[a, b], None, &[], &guides);
    assert_eq!(faces, 6, "two caps and a side face between each two guides");
    assert_volume(volume, torus_belt_volume());
}

#[test]
fn two_meridians_guide_three_circles_through_the_middle_one() {
    // The middle circle on the torus: the sections reach out to the meridians, across them as wide as the loft through
    // the three circles, between the radius 3 at the ends and R + 2 in the middle. So the solid lies between the one
    // with the width 3 across and the one with R + 2.
    let mut world = World::new();
    let middle = torus_axis_radius() + 2.0;
    let sections = [
        disc(&mut world, 3.0, 0.0),
        disc(&mut world, middle, 1.0),
        disc(&mut world, 3.0, 2.0),
    ];
    let guides = [meridian(Vec3::X), meridian(-Vec3::X)];
    let (_, volume, _) = lofted_along(&mut world, &sections, None, &[], &guides);
    let narrow = stretched_belt_volume();
    assert!(
        volume > narrow && volume < narrow * middle / 3.0,
        "{volume} between {narrow} and more"
    );
}

#[test]
fn a_straight_guide_between_two_sections_is_a_connection() {
    let (h, side) = (3.0, 2.0);
    let ends = [Vec3::new(-1.0, -1.0, 0.0), Vec3::new(1.0, -1.0, h)];
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(side, 0.0)], 0.0, false);
    let b = sheet(&mut world, &[square_of(side, h)], h, false);
    let twist = connection(&world, &[a, b], &ends);
    let (_, through, faces_through) = lofted_through(&mut world, &[a, b], None, &[twist]);
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(side, 0.0)], 0.0, false);
    let b = sheet(&mut world, &[square_of(side, h)], h, false);
    let length = ends[0].dist(ends[1]);
    let straight = single(
        Curve::Line(pm_geometry::Line::new(ends[0], (ends[1] - ends[0]) * (1.0 / length))),
        0.0,
        length,
    );
    let (solid, along, faces) = lofted_along(&mut world, &[a, b], None, &[], &[straight]);
    assert_eq!(faces, faces_through);
    assert_volume(along, through);
    let guided = world
        .body(solid)
        .faces()
        .filter(|f| matches!(f.surface(), Surface::GuidedLoft(_)))
        .count();
    assert_eq!(guided, 0, "the ruled sides of the loft, without a similarity");
}

#[test]
fn a_guide_at_a_corner_moves_the_two_sides_beside_it_and_runs_along_their_edge() {
    // A square of side 2 from z = 0 to 2, its corner (1, 1) guided along an arc that bulges out along the diagonal by s
    // = √2 / 2: as in CADFS, the two sides at that corner tilt about the kept corners at their other
    // ends out to the arc, the others stay planar.
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(2.0, 0.0)], 0.0, false);
    let b = sheet(&mut world, &[square_of(2.0, 2.0)], 2.0, false);
    let out = Vec3::new(1.0, 1.0, 0.0) * (1.0 / sqrt(2.0));
    let s = sqrt(2.0) / 2.0;
    let r = (1.0 + s * s) / (2.0 * s);
    let guide = arc_guide(Vec3::new(1.0, 1.0, 1.0) - out * (r - s), r, out, (0.0, 2.0));
    let curve = guide.chain.pieces()[0].curve.clone();
    let (solid, volume, faces) = lofted_along(&mut world, &[a, b], None, &[], &[guide]);
    assert_eq!(faces, 6);
    // The square plus a triangle on each of the two sides, ½ · 2 · |δ| / √2 for a move |δ| ≤ s of the corner across
    // the diagonal: at most 8 + √2 · s · 2 over the height.
    assert!(volume > 8.0 && volume < 8.0 + SQRT_2 * s * 2.0, "{volume}");
    let along = world.body(solid).edges().filter(|e| e.curve() == &curve).count();
    assert_eq!(along, 1, "the side edge at the corner is the guide");
    let guided = world
        .body(solid)
        .faces()
        .filter(|f| matches!(f.surface(), Surface::GuidedLoft(_)))
        .count();
    assert_eq!(guided, 2);
}

/// The volume of the solid between z = 0 and 2 whose section at the height z is the circle of radius 3 about the z
/// axis with every point moved along x by the blend of the moves of the two meridians on ±x, b(z) and −b(z) with b(z)
/// = R + √(4 − (z − 1)²) − 3, in proportion to the angle between them: x = 3 cos θ + b (1 − 2θ/π) on the half from +x,
/// y = 3 sin θ. Its area is 9π + 3b ∮ g cos θ dθ = 9π + 24b/π, the volume 18π + 24/π ∫ b dz = 18π + 24/π (2R + √3 +
/// 2π/3 − 6).
fn blended_belt_volume() -> f64 {
    18.0 * PI + 24.0 / PI * (2.0 * torus_axis_radius() + sqrt(3.0) + 2.0 * PI / 3.0 - 6.0)
}

#[test]
fn to_the_next_guide_two_meridians_move_two_circles_by_the_blend_of_their_moves() {
    // Without the affine map every point of the circles moves by the moves of the two guides beside it, blended by the
    // fraction of the way between them: the circle shifts along x, by less than the ellipse of the affine map widens.
    let mut world = World::new();
    let (a, b) = (disc(&mut world, 3.0, 0.0), disc(&mut world, 3.0, 2.0));
    let guides = [meridian(Vec3::X), meridian(-Vec3::X)];
    let (solid, volume, faces) = lofted_under(&mut world, &[a, b], None, &[], &guides, GuideInfluence::ToNextGuide);
    assert_eq!(faces, 4, "two caps and a side face on each side of the guides");
    assert_eq!(
        assert_smooth_edges_are_tangent(&world, solid),
        0,
        "the blend turns at both meridians"
    );
    assert_volume(volume, blended_belt_volume());
    assert!(blended_belt_volume() < stretched_belt_volume());
}

#[test]
fn to_the_next_guide_one_guide_at_a_corner_moves_the_whole_square_along() {
    // The square of side 2 from z = 0 to 2, its corner (1, 1) guided along an arc out along the diagonal: the guide
    // reaches past the sharp corners round to itself, so every horizontal section is the square moved, 4 · 2 in all.
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(2.0, 0.0)], 0.0, false);
    let b = sheet(&mut world, &[square_of(2.0, 2.0)], 2.0, false);
    let out = Vec3::new(1.0, 1.0, 0.0) * (1.0 / sqrt(2.0));
    let s = sqrt(2.0) / 2.0;
    let r = (1.0 + s * s) / (2.0 * s);
    let guide = arc_guide(Vec3::new(1.0, 1.0, 1.0) - out * (r - s), r, out, (0.0, 2.0));
    let (_, volume, faces) = lofted_under(&mut world, &[a, b], None, &[], &[guide], GuideInfluence::ToNextGuide);
    assert_eq!(faces, 6);
    assert_volume(volume, 8.0);
}

#[test]
fn failures_of_guides() {
    let piece = |from: Vec3, to: Vec3| {
        let line = Curve::Line(pm_geometry::Line::new(from, (to - from) * (1.0 / from.dist(to))));
        ChainPiece::new(line, 0.0, from.dist(to), false)
    };
    let line = |from: Vec3, to: Vec3| SheetGuide {
        chain: CurveChain::new(vec![piece(from, to)], false),
        tol: LINEAR_RESOLUTION,
    };
    let squares = |world: &mut World, heights: &[f64]| -> Vec<BodyId> {
        heights
            .iter()
            .map(|&z| sheet(world, &[square_of(2.0, z)], z, false))
            .collect()
    };
    let loft = |world: &mut World, bodies: &[BodyId], guide: SheetGuide| {
        world
            .loft(
                bodies,
                LoftEnds::NONE,
                None,
                &[],
                &[guide],
                GuideInfluence::ToNextSharp,
                name(Token::Body, 2),
                namer(),
            )
            .err()
    };

    // A guide off both squares.
    let mut world = World::new();
    let bodies = squares(&mut world, &[0.0, 3.0]);
    let off = line(Vec3::new(5.0, 5.0, 0.0), Vec3::new(5.0, 5.0, 3.0));
    assert_eq!(
        loft(&mut world, &bodies, off),
        Some(LoftError::GuideMissesSection { guide: 0, section: 0 })
    );

    // A guide across the first square, through two of its sides.
    let mut world = World::new();
    let bodies = squares(&mut world, &[0.0, 3.0]);
    let across = line(Vec3::new(-2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 0.0));
    assert_eq!(
        loft(&mut world, &bodies, across),
        Some(LoftError::GuideMeetsSectionTwice { guide: 0, section: 0 })
    );

    // Sections at z = 0, 3 and 1.5 in this order, the guide up their corners: it meets them at 0, 3 and 1.5 along it.
    let mut world = World::new();
    let bodies = squares(&mut world, &[0.0, 3.0, 1.5]);
    let up = line(Vec3::new(-1.0, -1.0, 0.0), Vec3::new(-1.0, -1.0, 3.0));
    let failure = Some(LoftError::GuideReverses {
        guide: 0,
        section: 2,
        at: Vec3::new(-1.0, -1.0, 1.5),
    });
    assert_eq!(loft(&mut world, &bodies, up), failure);

    // A guide up a corner of the squares that bends at half the height: a corner at its joint 1.
    let mut world = World::new();
    let bodies = squares(&mut world, &[0.0, 3.0]);
    let (low, middle, high) = (
        Vec3::new(-1.0, -1.0, 0.0),
        Vec3::new(-1.5, -1.5, 1.5),
        Vec3::new(-1.0, -1.0, 3.0),
    );
    let bent = SheetGuide {
        chain: CurveChain::new(vec![piece(low, middle), piece(middle, high)], false),
        tol: LINEAR_RESOLUTION,
    };
    assert_eq!(
        loft(&mut world, &bodies, bent),
        Some(LoftError::GuideCorner { guide: 0, joint: 1 })
    );
}

#[test]
fn a_guide_of_two_tangent_arcs_is_the_guide_of_one_and_meets_each_section_once() {
    // The guide of the corner (1, 1) of the squares at z = 0 and 2 as two arcs that meet at the height 1: the same
    // surface and volume as the one arc, and the side edge along it the v line of the surface, which no curve is.
    let out = Vec3::new(1.0, 1.0, 0.0) * (1.0 / sqrt(2.0));
    let s = sqrt(2.0) / 2.0;
    let r = (1.0 + s * s) / (2.0 * s);
    let whole = arc_guide(Vec3::new(1.0, 1.0, 1.0) - out * (r - s), r, out, (0.0, 2.0));
    let one = &whole.chain.pieces()[0];
    let middle = (one.t0 + one.t1) / 2.0;
    let halves = SheetGuide {
        chain: CurveChain::new(
            vec![
                ChainPiece::new(one.curve.clone(), one.t0, middle, false),
                ChainPiece::new(one.curve.clone(), middle, one.t1, false),
            ],
            false,
        ),
        tol: LINEAR_RESOLUTION,
    };
    let loft = |guide: SheetGuide| {
        let mut world = World::new();
        let a = sheet(&mut world, &[square_of(2.0, 0.0)], 0.0, false);
        let b = sheet(&mut world, &[square_of(2.0, 2.0)], 2.0, false);
        let (_, volume, faces) = lofted_along(&mut world, &[a, b], None, &[], &[guide]);
        (volume, faces)
    };
    let (volume, faces) = loft(whole);
    let (chained, chained_faces) = loft(halves);
    assert_eq!(chained_faces, faces);
    assert_volume(chained, volume);
}

#[test]
fn the_side_edge_along_a_guide_is_planned_as_the_guide() {
    let mut world = World::new();
    let (a, b) = (disc(&mut world, 3.0, 0.0), disc(&mut world, 3.0, 2.0));
    let guides = [meridian(Vec3::X), meridian(-Vec3::X)];
    let rails = world
        .loft_rails(&sheets(&[a, b]), LoftEnds::NONE, None, &[], &guides)
        .expect("matches");
    assert_eq!(rails.len(), 2);
    let mut by_guide: Vec<(Option<usize>, Option<usize>)> = rails.iter().map(|r| (r.connection, r.guide)).collect();
    by_guide.sort();
    assert_eq!(by_guide, vec![(None, Some(0)), (None, Some(1))]);
}

/// The guide on the side of `out` (a horizontal unit vector) of two circles about the z axis, the lower of radius 3
/// at z = 0: up the line from radius 3 to the height 1, on along the arc of radius 2 tangent to it that bends outward,
/// up to the height 2, 3 + 2 − √3 out: a curvature jump from 0 to 1/2 at the height 1.
fn line_and_arc(out: Vec3) -> SheetGuide {
    line_and_arc_from(out * 3.0, out)
}

/// The guide from `start` at z = 0 up a line to the height 1, then along the arc of radius 2 tangent to it that bends
/// toward the horizontal unit `out`, up to the height 2, 2 − √3 further out than `start`.
pub(crate) fn line_and_arc_from(start: Vec3, out: Vec3) -> SheetGuide {
    let up = ChainPiece::new(Curve::Line(Line::new(start, Vec3::Z)), 0.0, 1.0, false);
    // The circle about the point 2 further out at the height 1 in the vertical plane of `out`, from its point nearest
    // `start` upward: the angle π from x = out about the normal out × z.
    let frame = Frame::new(start + out * 2.0 + Vec3::Z, out.cross(Vec3::Z), out).expect("a horizontal direction");
    let turn = asin(0.5);
    let arc = ChainPiece::new(Curve::Circle(Circle::new(frame, 2.0)), PI - turn, PI, true);
    SheetGuide {
        chain: CurveChain::new(vec![up, arc], false),
        tol: LINEAR_RESOLUTION,
    }
}

#[test]
fn a_curvature_jump_of_the_guides_ends_the_side_faces_at_a_smooth_edge() {
    // Two guides opposite each other, each a line into an arc: the side faces end where the guides leave their lines,
    // at a smooth edge across each piece, and the parts on both sides are smooth surfaces of their own.
    let mut world = World::new();
    let top = 5.0 - sqrt(3.0);
    let (a, b) = (disc(&mut world, 3.0, 0.0), disc(&mut world, top, 2.0));
    let guides = [line_and_arc(Vec3::X), line_and_arc(-Vec3::X)];
    let check = guides[0].chain.clone();
    let (solid, volume, faces) = lofted_along(&mut world, &[a, b], None, &[], &guides);
    assert_eq!(faces, 6, "two caps and two parts on each side of the guides");
    let smooth: Vec<_> = world
        .body(solid)
        .edges()
        .filter(|e| e.is_smooth() && e.vertices().all(|v| (v.point().z - 1.0).abs() < 1e-9))
        .collect();
    assert_eq!(smooth.len(), 2, "an edge across each piece at the height 1");
    // Every horizontal section is the ellipse out to the guides, as wide across them as the circles at that place of
    // the loft, which runs in proportion to the arc length s of the guide: π · x(s) · ρ(s) dz.
    let (_, length) = check.range();
    let n = 4000;
    let mut exact = 0.0;
    for k in 0..n {
        let (s0, s1) = (length * k as f64 / n as f64, length * (k + 1) as f64 / n as f64);
        let (p0, p1) = (check.eval(s0), check.eval(s1));
        let s = (s0 + s1) / 2.0;
        let x = check.eval(s).x;
        let rho = 3.0 + (top - 3.0) * s / length;
        exact += PI * x * rho * (p1.z - p0.z);
    }
    assert!((volume - exact).abs() < 1e-5 * exact, "volume {volume} against {exact}");
}

#[test]
fn a_curvature_jump_of_the_one_guide_of_a_ring_ends_its_band_at_a_smooth_ring_edge() {
    // Coaxial circles with one guide in a plane through their axis, a line into an arc: the surface of revolution of
    // the guide, cut into two bands where the guide leaves its line, at a smooth edge around without vertices.
    let mut world = World::new();
    let top = 5.0 - sqrt(3.0);
    let (a, b) = (disc(&mut world, 3.0, 0.0), disc(&mut world, top, 2.0));
    let guide = line_and_arc(Vec3::X);
    let check = guide.chain.clone();
    let (solid, volume, faces) = lofted_along(&mut world, &[a, b], None, &[], &[guide]);
    assert_eq!(faces, 4, "two caps and two bands");
    let rings: Vec<_> = world
        .body(solid)
        .edges()
        .filter(|e| e.is_smooth() && e.vertices().count() == 0)
        .collect();
    assert_eq!(rings.len(), 1, "one ring edge across at the height 1");
    // π ∫ x² dz along the guide.
    let (_, length) = check.range();
    let n = 4000;
    let mut exact = 0.0;
    for k in 0..n {
        let (s0, s1) = (length * k as f64 / n as f64, length * (k + 1) as f64 / n as f64);
        let x = check.eval((s0 + s1) / 2.0).x;
        exact += PI * x * x * (check.eval(s1).z - check.eval(s0).z);
    }
    assert!((volume - exact).abs() < 1e-5 * exact, "volume {volume} against {exact}");
}

#[test]
fn a_face_beside_a_cut_stretch_runs_along_both_edges_of_its_side_edge() {
    // A square of side 2 below, its corner (1, 1) guided by a line into an arc outward along the diagonal: the two
    // sides at that corner are cut where the guide leaves its line, the other two not, and their side faces run along
    // the two edges into which the cut splits the side edges at the corners beside it.
    let mut world = World::new();
    let out = Vec3::new(1.0, 1.0, 0.0) * (1.0 / sqrt(2.0));
    let half = 1.0 + (2.0 - sqrt(3.0)) / sqrt(2.0);
    let a = sheet(&mut world, &[square_of(2.0, 0.0)], 0.0, false);
    let b = sheet(&mut world, &[square_of(2.0 * half, 2.0)], 2.0, false);
    let guide = line_and_arc_from(Vec3::new(1.0, 1.0, 0.0), out);
    let (solid, volume, faces) = lofted_along(&mut world, &[a, b], None, &[], &[guide]);
    assert_eq!(
        faces, 8,
        "two caps, the two guided sides in two parts each, the other two whole"
    );
    let smooth = world.body(solid).edges().filter(|e| e.is_smooth()).count();
    assert_eq!(smooth, 2, "an edge across each guided side");
    // The loft without the guide moves the corner straight to the upper corner; the guide rises first and bends out
    // later, so it runs inside that frustum and outside the prism over the lower square.
    let plain = {
        let mut w = World::new();
        let a = sheet(&mut w, &[square_of(2.0, 0.0)], 0.0, false);
        let b = sheet(&mut w, &[square_of(2.0 * half, 2.0)], 2.0, false);
        lofted(&mut w, &[a, b], None).1
    };
    assert!(
        volume > 8.0 && volume < plain,
        "{volume} between the prism 8 and the plain loft {plain}"
    );
}

/// The point `p` of a sketch as an end of a loft.
fn point(p: Vec3) -> LoftPoint {
    LoftPoint { point: p, tol: None }
}

/// As [`lofted`], beginning or ending in the points `ends`; also the number of apexes the namer was asked for.
fn lofted_to(world: &mut World, sections: &[BodyId], ends: LoftEnds) -> (BodyId, f64, usize, usize) {
    let mut apexes = 0;
    let mut names = namer();
    let solid = world
        .loft(
            sections,
            ends,
            None,
            &[],
            &[],
            GuideInfluence::ToNextSharp,
            name(Token::Body, 2),
            |world, cell| {
                if matches!(cell, LoftCell::Apex(_)) {
                    apexes += 1;
                }
                names(world, cell)
            },
        )
        .expect("a loft");
    for &s in sections {
        world.remove_body(s);
    }
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_edges_and_vertices(world);
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
    assert_eq!(world.deep_check(None), vec![]);
    let body = world.body(solid);
    assert_eq!(body.outer_shell().expect("a shell").closedness(), Closedness::Closed);
    let volume = body.mass_properties(1e-10).expect("converges").volume;
    assert_mesh_encloses(world, solid, volume);
    (solid, volume, body.faces().count(), apexes)
}

/// The surfaces of the faces of `solid`, as the count of planes, cones and lofts.
fn surface_kinds(world: &World, solid: BodyId) -> (usize, usize, usize) {
    let faces: Vec<Surface> = world.body(solid).faces().map(|f| f.surface().clone()).collect();
    let count = |f: fn(&Surface) -> bool| faces.iter().filter(|s| f(s)).count();
    (
        count(|s| matches!(s, Surface::Plane(_))),
        count(|s| matches!(s, Surface::Cone(_))),
        count(|s| matches!(s, Surface::Loft(_))),
    )
}

#[test]
fn a_square_lofted_to_a_point_above_is_a_pyramid() {
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false);
    let top = LoftEnds {
        start: None,
        end: Some(point(Vec3::new(0.5, -0.3, 3.0))),
    };
    let (solid, volume, faces, apexes) = lofted_to(&mut world, &[a], top);
    assert_volume(volume, 16.0 * 3.0 / 3.0);
    assert_eq!((faces, apexes), (5, 1), "a cap and four triangles meeting in one apex");
    assert_eq!(surface_kinds(&world, solid), (5, 0, 0));
}

#[test]
fn a_point_lofted_to_a_square_is_the_same_pyramid_either_way_up() {
    for reversed in [false, true] {
        let mut world = World::new();
        let corners = [(-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)];
        let mut ordered = corners.to_vec();
        if reversed {
            ordered.reverse();
        }
        let a = sheet(&mut world, &[polygon(&ordered, 3.0)], 3.0, reversed);
        let below = LoftEnds {
            start: Some(point(Vec3::new(0.0, 0.0, 0.0))),
            end: None,
        };
        let (solid, volume, faces, apexes) = lofted_to(&mut world, &[a], below);
        assert_volume(volume, 16.0);
        assert_eq!((faces, apexes), (5, 1));
        assert_eq!(surface_kinds(&world, solid), (5, 0, 0));
    }
}

#[test]
fn a_circle_lofted_to_a_point_on_its_axis_is_a_cone_and_off_it_an_oblique_one() {
    for (apex, cone) in [(Vec3::new(0.0, 0.0, 3.0), true), (Vec3::new(0.6, 0.2, 3.0), false)] {
        let mut world = World::new();
        let a = sheet(&mut world, &[circle(Vec3::ZERO, 2.0, Direction::Along)], 0.0, false);
        let ends = LoftEnds {
            start: None,
            end: Some(point(apex)),
        };
        let (solid, volume, faces, apexes) = lofted_to(&mut world, &[a], ends);
        // Cavalieri: every cone over the disc has a third of the cylinder.
        assert_volume(volume, PI * 4.0 * 3.0 / 3.0);
        assert_eq!(
            (faces, apexes),
            (2, 0),
            "a cap and the side of one ring, which closes in a pole without a vertex"
        );
        let expected = if cone { (1, 1, 0) } else { (1, 0, 1) };
        assert_eq!(surface_kinds(&world, solid), expected);
    }
}

#[test]
fn a_point_before_two_circles_is_the_smooth_tip_of_a_loft() {
    let mut world = World::new();
    let a = sheet(
        &mut world,
        &[circle(Vec3::new(0.0, 0.0, 1.0), 1.5, Direction::Along)],
        1.0,
        false,
    );
    let b = sheet(
        &mut world,
        &[circle(Vec3::new(0.0, 0.0, 3.0), 1.0, Direction::Along)],
        3.0,
        false,
    );
    let ends = LoftEnds {
        start: Some(point(Vec3::ZERO)),
        end: None,
    };
    let (solid, volume, faces, apexes) = lofted_to(&mut world, &[a, b], ends);
    assert!(volume > 0.0);
    assert_eq!((faces, apexes), (2, 0));
    assert_eq!(surface_kinds(&world, solid), (1, 0, 1));
}

#[test]
fn a_square_between_two_points_is_a_spindle_without_caps() {
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(2.0, 0.0)], 0.0, false);
    let ends = LoftEnds {
        start: Some(point(Vec3::new(0.0, 0.0, -2.0))),
        end: Some(point(Vec3::new(0.0, 0.0, 2.0))),
    };
    let (_, volume, faces, apexes) = lofted_to(&mut world, &[a], ends);
    assert!(volume > 0.0);
    assert_eq!((faces, apexes), (4, 2), "four side faces from apex to apex");
}

#[test]
fn the_sheets_of_a_loft_to_a_point_are_its_side_faces() {
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false);
    let top = LoftEnds {
        start: None,
        end: Some(point(Vec3::new(0.0, 0.0, 3.0))),
    };
    let sheets = world
        .loft_surface(
            &mut sheets(&[a]),
            top,
            None,
            &[],
            &[],
            GuideInfluence::ToNextSharp,
            name(Token::Body, 2),
            namer(),
        )
        .expect("a loft");
    world.remove_body(a);
    name_edges_and_vertices(&mut world);
    assert_eq!(world.deep_check(None), vec![]);
    let walls = world.body(sheets[0]);
    assert_eq!((sheets.len(), walls.faces().count()), (1, 4));
    // Four triangles of base 4 and height √(3² + 2²).
    let area = walls.area(1e-9).expect("converges");
    assert!((area - 4.0 * 2.0 * sqrt(13.0)).abs() < 1e-7, "area {area}");
}

#[test]
fn a_point_in_the_plane_beside_it_or_beside_holes_fails() {
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false);
    let flat = LoftEnds {
        start: None,
        end: Some(point(Vec3::new(5.0, 0.0, 0.0))),
    };
    let error = world
        .loft(
            &[a],
            flat,
            None,
            &[],
            &[],
            GuideInfluence::ToNextSharp,
            name(Token::Body, 2),
            namer(),
        )
        .err();
    assert_eq!(error, Some(LoftError::PointTooNear(SweepEnd::End)));
    let hole = circle(Vec3::ZERO, 1.0, Direction::Against);
    let b = sheet(&mut world, &[square_of(4.0, 0.0), hole], 0.0, false);
    let above = LoftEnds {
        start: Some(point(Vec3::new(0.0, 0.0, -3.0))),
        end: None,
    };
    let error = world
        .loft(
            &[b],
            above,
            None,
            &[],
            &[],
            GuideInfluence::ToNextSharp,
            name(Token::Body, 3),
            namer(),
        )
        .err();
    assert_eq!(error, Some(LoftError::HolesToPoint(SweepEnd::Start)));
}

#[test]
fn the_rails_of_a_loft_to_a_point_run_through_the_corners_of_its_sheet() {
    let mut world = World::new();
    let a = sheet(&mut world, &[square_of(4.0, 0.0)], 0.0, false);
    let top = LoftEnds {
        start: None,
        end: Some(point(Vec3::new(0.0, 0.0, 3.0))),
    };
    let rails = world.loft_rails(&sheets(&[a]), top, None, &[], &[]).expect("matches");
    assert_eq!(rails.len(), 4, "a side edge per corner");
    assert!(rails.iter().all(|r| r.points.len() == 1), "a point per sheet");
}
