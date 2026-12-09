//! Tests of the sweeps of curves into sheets: a closed contour against the solid of its loop (the same side faces,
//! without caps), open contours with their boundary, contours at the axis of a turn, paths of several segments, and
//! the failures; every result checked, named and tessellated.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_analysis::prelude::*;
use pm_analysis::{MeshQuality, Tessellation};
use pm_geometry::{Circle, Curve, CurveChain, Frame, Line, Plane, Surface, SurfaceEval};
use pm_naming::{Name, Token};
use pm_numerics::{Vec2, Vec3, sqrt};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, Closedness, Direction, Facing, World};

use crate::prelude::*;
use crate::sweep_tests::{
    arc, by_cell, half_disc, in_xz, polygon, rectangle_about_the_origin, straight, with_twist, y_axis,
};
use crate::tests::{circle, entity, ground, name, name_edges_and_vertices, segment, sheet};
use crate::{
    CurveProfile, ProfileContour, ProfileError, ProfileLoop, ProfileSegment, SweepCell, SweepError, SweepPath,
};

/// The name of point `n` of the sketch of the profiles.
fn point(n: u32) -> Name {
    Name::numbered(Some(Name::numbered(None, Token::Sketch, 1)), Token::SketchPoint, n)
}

/// The closed contour of a loop: the same segments and corners.
fn closed(lp: &ProfileLoop) -> ProfileContour {
    ProfileContour {
        segments: lp.segments.clone(),
        corners: lp.corners.clone(),
        ends: None,
    }
}

/// The open polyline through `corners` in the ground plane, its ends named after the points 1 and 2.
fn polyline(corners: &[Vec3]) -> ProfileContour {
    let segments = (0..corners.len() - 1)
        .map(|i| segment(corners[i], corners[i + 1], i as u32 + 1))
        .collect();
    ProfileContour {
        segments,
        corners: corners.to_vec(),
        ends: Some([point(1), point(2)]),
    }
}

/// The curves of `contours` on the ground plane.
fn curves(world: &mut World, contours: &[ProfileContour]) -> CurveProfile {
    world.curve_profile(ground(), contours).expect("a valid profile")
}

/// What is counted of a sheet: its faces, edges, vertices and the edges of its boundary, those with one lane.
type Counts = (usize, usize, usize, usize);

/// The sheets of a sweep of curves, checked.
struct Sheets {
    world: World,
    bodies: Vec<BodyId>,
}

impl Sheets {
    /// Removes the profile, checks the topology, names and deep-checks the result, and tessellates every sheet: each
    /// is a sheet of one shell whose mesh has its area within a percent.
    fn checked(mut world: World, profile: CurveProfile, bodies: Vec<BodyId>) -> Sheets {
        world.remove_curve_profile(profile);
        assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
        name_edges_and_vertices(&mut world);
        assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
        assert_eq!(world.deep_check(None), vec![]);
        let tessellation = Tessellation::new(&world, MeshQuality::new(0.002, 0.1));
        for &b in &bodies {
            let body = world.body(b);
            assert_eq!((body.kind(), body.data().shells().len()), (BodyKind::Sheet, 1));
            let mut meshed = 0.0;
            for face in body.faces() {
                let mesh = tessellation.face(face.id()).expect("a mesh per face");
                assert!(mesh.complete, "{:?} meets the quality", face.name());
                for t in mesh.triangles.chunks(3) {
                    let [p, q, r] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
                    meshed += (q - p).cross(r - p).length() / 2.0;
                }
            }
            let area = body.area(1e-9).expect("converges");
            assert!(
                (meshed - area).abs() < 0.01 * area,
                "the mesh covers {meshed} of {area}"
            );
        }
        Sheets { world, bodies }
    }

    /// The counts of sheet `i`.
    fn counts(&self, i: usize) -> Counts {
        let body = self.world.body(self.bodies[i]);
        let boundary = body.edges().filter(|e| e.data().lane_count() == 1).count();
        (
            body.faces().count(),
            body.edges().count(),
            body.vertices().count(),
            boundary,
        )
    }

    /// The area of sheet `i`.
    fn area(&self, i: usize) -> f64 {
        self.world.body(self.bodies[i]).area(1e-10).expect("converges")
    }

    /// Whether sheet `i` is closed.
    fn closedness(&self, i: usize) -> Closedness {
        let body = self.world.body(self.bodies[i]);
        body.outer_shell().expect("a shell").closedness()
    }
}

/// What tells a side face: its name, its surface, its facing and its area.
type Side = (Name, Surface, Facing, f64);

/// The faces of `bodies` but the caps `by_cell` names, sorted by name.
fn sides(world: &World, bodies: &[BodyId]) -> Vec<Side> {
    let feature = name(Token::Sweep, 1);
    let caps = [Token::Start, Token::End].map(|role| Name::created(feature.clone(), role, vec![]));
    let mut sides: Vec<Side> = bodies
        .iter()
        .flat_map(|&b| world.body(b).faces())
        .filter(|f| !caps.contains(f.name()))
        .map(|f| {
            (
                f.name().clone(),
                f.surface().clone(),
                f.facing(),
                f.area().expect("converges"),
            )
        })
        .collect();
    sides.sort_by(|a, b| a.0.cmp(&b.0));
    sides
}

/// Sweeps `loops` as the sheet of a profile into a solid with `solid` and as contours into sheets with `sheets`, and
/// asserts that the faces of the sheets are the side faces of the solid: the same names, surfaces, facings and areas.
/// Returns the checked sheets.
fn sheets_against_solid(
    loops: &[ProfileLoop],
    solid: impl Fn(&mut World, BodyId) -> Result<BodyId, SweepError>,
    sheets: impl Fn(&mut World, &CurveProfile) -> Result<Vec<BodyId>, SweepError>,
) -> Sheets {
    let mut of_solid = World::new();
    let profile = sheet(&mut of_solid, loops);
    let body = solid(&mut of_solid, profile).expect("the solid of the loops");
    let expected = sides(&of_solid, &[body]);

    let mut world = World::new();
    let contours: Vec<ProfileContour> = loops.iter().map(closed).collect();
    let profile = curves(&mut world, &contours);
    let bodies = sheets(&mut world, &profile).expect("the sheets of the contours");
    let found = sides(&world, &bodies);
    assert_eq!(found.len(), expected.len(), "a face per side face of the solid");
    for ((name, surface, facing, area), (solid_name, solid_surface, solid_facing, solid_area)) in
        found.iter().zip(&expected)
    {
        assert_eq!(name, solid_name);
        assert_eq!(surface, solid_surface, "{name:?} lies on the surface of the solid");
        assert_eq!(facing, solid_facing, "{name:?} faces as the solid does");
        assert!((area - solid_area).abs() < 1e-9 * solid_area, "{name:?} has the area");
    }
    Sheets::checked(world, profile, bodies)
}

/// A rectangle of 4 by 2 at the origin, counterclockwise seen from +z.
fn rectangle() -> ProfileLoop {
    polygon(&[
        Vec3::ZERO,
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(4.0, 2.0, 0.0),
        Vec3::new(0.0, 2.0, 0.0),
    ])
}

#[test]
fn the_sheet_of_a_closed_contour_is_the_solid_of_its_loop_without_caps() {
    for height in [3.0, -3.0] {
        let vector = Vec3::new(0.0, 0.0, height);
        let sheets = sheets_against_solid(
            &[rectangle()],
            |world, profile| world.extrude(profile, vector, name(Token::Body, 2), by_cell),
            |world, profile| world.extrude_curves(profile, vector, name(Token::Body, 2), by_cell),
        );
        assert_eq!(sheets.bodies.len(), 1);
        assert_eq!(
            sheets.counts(0),
            (4, 12, 8, 8),
            "four sides, the copies at both ends on the boundary"
        );
        assert_eq!(sheets.closedness(0), Closedness::Open);
        assert!((sheets.area(0) - 12.0 * 3.0).abs() < 1e-9);
    }
}

#[test]
fn every_contour_is_a_sheet_of_its_own_that_faces_as_the_side_faces_of_the_solid() {
    let hole = circle(Vec3::new(2.0, 1.0, 0.0), 0.5, Direction::Against);
    let vector = Vec3::new(0.0, 0.0, 3.0);
    let sheets = sheets_against_solid(
        &[rectangle(), hole],
        |world, profile| world.extrude(profile, vector, name(Token::Body, 2), by_cell),
        |world, profile| world.extrude_curves(profile, vector, name(Token::Body, 2), by_cell),
    );
    assert_eq!(sheets.bodies.len(), 2, "the rectangle and the circle share no edge");
    assert_eq!(sheets.counts(0), (4, 12, 8, 8));
    assert_eq!(sheets.counts(1), (1, 2, 0, 2), "a cylinder between two rings");
    assert!((sheets.area(1) - TAU * 0.5 * 3.0).abs() < 1e-9);
    let names: Vec<&Name> = sheets.bodies.iter().map(|&b| sheets.world.body(b).name()).collect();
    assert_eq!(names[0], names[1], "both carry the name given");
    // The wall of the hole faces the axis of the hole, away from the area between the contours.
    let wall = sheets.world.body(sheets.bodies[1]).faces().next().expect("a face");
    let uv = wall.uv_box().center();
    let at = wall.surface().eval(uv.x, uv.y);
    let to_axis = Vec3::new(2.0 - at.x, 1.0 - at.y, 0.0);
    assert!(wall.normal(uv).dot(to_axis) > 0.0);
}

#[test]
fn an_open_contour_sweeps_a_sheet_whose_front_lies_right_of_it() {
    // An L from (2, 0) to the origin and on to (0, 3): right of it, seen from +z, lie +y and then +x.
    let corners = [Vec3::new(2.0, 0.0, 0.0), Vec3::ZERO, Vec3::new(0.0, 3.0, 0.0)];
    for height in [1.5, -1.5] {
        let mut world = World::new();
        let profile = curves(&mut world, &[polyline(&corners)]);
        let bodies = world
            .extrude_curves(&profile, Vec3::new(0.0, 0.0, height), name(Token::Body, 2), by_cell)
            .expect("an L");
        let sheets = Sheets::checked(world, profile, bodies);
        assert_eq!(sheets.bodies.len(), 1);
        assert_eq!(
            sheets.counts(0),
            (2, 7, 6, 6),
            "only the side edge at the corner lies between two faces"
        );
        assert!((sheets.area(0) - 5.0 * 1.5).abs() < 1e-9);
        let body = sheets.world.body(sheets.bodies[0]);
        for face in body.faces() {
            let uv = face.uv_box().center();
            let at = face.surface().eval(uv.x, uv.y);
            let front = if at.y.abs() < 1e-9 { Vec3::Y } else { Vec3::X };
            assert!(
                face.normal(uv).dot(front) > 0.99,
                "whichever way the sweep goes, the front lies right of the contour"
            );
        }
    }
}

#[test]
fn the_side_edge_between_tangent_edges_is_smooth_and_the_edges_of_the_boundary_are_not() {
    // A line along x to (2, 0), then a quarter of the circle about (2, 1) up to (3, 1), tangent at the joint.
    let frame = Frame::new(Vec3::new(2.0, 1.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    let (start, joint, end) = (Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0), Vec3::new(3.0, 1.0, 0.0));
    let contour = ProfileContour {
        segments: vec![
            segment(start, joint, 1),
            ProfileSegment {
                curve: Curve::Circle(Circle::new(frame, 1.0)),
                t0: -FRAC_PI_2,
                t1: 0.0,
                direction: Direction::Along,
                name: entity(2),
            },
        ],
        corners: vec![start, joint, end],
        ends: Some([point(1), point(2)]),
    };
    let mut world = World::new();
    let profile = curves(&mut world, &[contour]);
    let bodies = world
        .extrude_curves(&profile, Vec3::new(0.0, 0.0, 1.0), name(Token::Body, 2), by_cell)
        .expect("a line and an arc");
    let sheets = Sheets::checked(world, profile, bodies);
    let body = sheets.world.body(sheets.bodies[0]);
    let smooth: Vec<usize> = body
        .edges()
        .filter(|e| e.data().is_smooth())
        .map(|e| e.data().lane_count())
        .collect();
    assert_eq!(smooth, vec![2], "the one edge between the plane and the cylinder");
}

#[test]
fn the_cells_of_a_profile_of_curves_are_those_of_the_solid_without_caps_and_its_ends_carry_their_names() {
    let corners = [Vec3::new(2.0, 0.0, 0.0), Vec3::ZERO, Vec3::new(0.0, 3.0, 0.0)];
    let mut world = World::new();
    let profile = curves(&mut world, &[polyline(&corners)]);
    let (mut sides, mut copies, mut vertex_copies) = (0, Vec::new(), 0);
    let mut rails: Vec<Option<Name>> = Vec::new();
    world
        .extrude_curves(
            &profile,
            Vec3::new(0.0, 0.0, 1.0),
            name(Token::Body, 2),
            |world, cell| {
                match cell {
                    SweepCell::Side(_, k) => {
                        assert_eq!(k, 0, "one segment");
                        sides += 1;
                    }
                    SweepCell::Rail(v, _) => rails.push(world.vertex(v).name().cloned()),
                    SweepCell::EdgeCopy(e, joint) => {
                        copies.push((world.edge(e).name().cloned().expect("named"), joint));
                    }
                    SweepCell::VertexCopy(..) => vertex_copies += 1,
                    SweepCell::Cap(..) => panic!("a profile of curves has no caps"),
                }
                by_cell(world, cell)
            },
        )
        .expect("an L");
    assert_eq!((sides, vertex_copies), (2, 6));
    assert_eq!(
        rails,
        vec![Some(point(1)), None, Some(point(2))],
        "the ends by their names"
    );
    copies.sort();
    assert_eq!(
        copies,
        vec![(entity(1), 0), (entity(1), 1), (entity(2), 0), (entity(2), 1)],
        "each edge at the start and at the end"
    );
}

#[test]
fn a_half_circle_closed_by_a_line_on_the_axis_sweeps_the_sphere_alone() {
    for (angle, counts, closedness) in [
        (TAU, (1, 0, 0, 0), Closedness::Closed),
        (2.0, (1, 2, 2, 2), Closedness::Open),
    ] {
        let sheets = sheets_against_solid(
            &[half_disc(2.0)],
            |world, profile| world.revolve(profile, &y_axis(), angle, name(Token::Body, 2), by_cell),
            |world, profile| world.revolve_curves(profile, &y_axis(), angle, name(Token::Body, 2), by_cell),
        );
        assert_eq!(sheets.bodies.len(), 1);
        assert_eq!(sheets.counts(0), counts, "the line on the axis leaves nothing");
        assert_eq!(sheets.closedness(0), closedness);
        assert!((sheets.area(0) - 16.0 * PI * angle / TAU).abs() < 1e-7);
    }
}

#[test]
fn a_contour_falls_into_the_sheets_beside_an_edge_on_the_axis() {
    // In to the axis at the origin, up the axis to (0, 2), and out again: two discs of radius 1, the line between
    // them on the axis sweeps nothing.
    let corners = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::ZERO,
        Vec3::new(0.0, 2.0, 0.0),
        Vec3::new(1.0, 2.0, 0.0),
    ];
    for (angle, counts) in [(TAU, (1, 1, 0, 1)), (2.0, (1, 3, 3, 3))] {
        let mut world = World::new();
        let profile = curves(&mut world, &[polyline(&corners)]);
        let bodies = world
            .revolve_curves(&profile, &y_axis(), angle, name(Token::Body, 2), by_cell)
            .expect("two discs");
        let sheets = Sheets::checked(world, profile, bodies);
        assert_eq!(sheets.bodies.len(), 2, "the discs share no edge");
        for i in 0..2 {
            assert_eq!(sheets.counts(i), counts);
            assert!((sheets.area(i) - PI * angle / TAU).abs() < 1e-9);
        }
    }
}

#[test]
fn an_open_contour_that_ends_on_the_axis_sweeps_a_cone_up_to_its_apex() {
    let corners = [Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, 3.0, 0.0)];
    let slant = sqrt(13.0);
    for (angle, counts) in [(TAU, (1, 1, 0, 1)), (4.0, (1, 3, 3, 3))] {
        let mut world = World::new();
        let profile = curves(&mut world, &[polyline(&corners)]);
        let bodies = world
            .revolve_curves(&profile, &y_axis(), angle, name(Token::Body, 2), by_cell)
            .expect("a cone");
        let sheets = Sheets::checked(world, profile, bodies);
        assert_eq!(
            sheets.counts(0),
            counts,
            "the end on the axis is the apex, without a side edge"
        );
        assert!((sheets.area(0) - PI * 2.0 * slant * angle / TAU).abs() < 1e-8);
        let cone = sheets.world.body(sheets.bodies[0]).faces().next().expect("a face");
        assert!(matches!(cone.surface(), Surface::Cone(_)));
    }
}

#[test]
fn a_vertex_on_the_axis_between_two_edges_off_it_touches_the_axis_where_the_solid_holds() {
    let corners = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(1.0, 2.0, 0.0),
    ];
    for angle in [TAU, 2.0] {
        let mut world = World::new();
        let profile = curves(&mut world, &[polyline(&corners)]);
        let edges: Vec<_> = profile.edges().collect();
        assert_eq!(
            world.revolve_curves(&profile, &y_axis(), angle, name(Token::Body, 2), by_cell),
            Err(SweepError::TouchesAxis(edges[0], edges[1]))
        );
        assert_eq!(world.bodies().live(), 0, "nothing is created");
    }
    // The triangle of the same corners turns into a solid: its caps close it around the point on the axis.
    let mut world = World::new();
    let triangle = sheet(&mut world, &[polygon(&corners)]);
    let solid = world
        .revolve(triangle, &y_axis(), 2.0, name(Token::Body, 2), by_cell)
        .expect("a solid about the point");
    world.remove_body(triangle);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    assert_eq!(world.body(solid).faces().count(), 5);
}

#[test]
fn failures_of_the_revolution_of_curves() {
    let mut world = World::new();
    let across = curves(
        &mut world,
        &[polyline(&[Vec3::new(-1.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.0)])],
    );
    assert_eq!(
        world.revolve_curves(&across, &y_axis(), TAU, name(Token::Body, 2), by_cell),
        Err(SweepError::CrossesAxis(0))
    );
    let on_axis = curves(&mut world, &[polyline(&[Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0)])]);
    assert!(matches!(
        world.revolve_curves(&on_axis, &y_axis(), TAU, name(Token::Body, 2), by_cell),
        Err(SweepError::TooShort(_))
    ));
    let flat = curves(&mut world, &[polyline(&[Vec3::ZERO, Vec3::X])]);
    assert!(matches!(
        world.extrude_curves(&flat, Vec3::X, name(Token::Body, 2), by_cell),
        Err(SweepError::TooShort(_))
    ));
    assert_eq!(world.bodies().live(), 0, "nothing is created");
}

/// The front of the one face of a sheet of one face lying in the ground plane: the sign of the z of its normal.
fn front_of_the_flat_sheet(sheets: &Sheets) -> f64 {
    let face = sheets
        .world
        .body(sheets.bodies[0])
        .faces()
        .next()
        .expect("a sheet has a face");
    let uv = face.uv_box().center();
    face.normal(uv).z
}

#[test]
fn a_contour_moves_across_itself_within_its_plane_into_a_sheet_in_it_whose_front_is_its_product_with_the_motion() {
    // The line from (0, 0) to (2, 0) swept by (1, 3, 0): the parallelogram of the area 2 · 3 in the ground plane. The
    // front is the contour × the motion = x × y, +z; against the motion, or along the contour reversed, it is −z.
    let (to_the_right, to_the_left) = (Vec3::new(2.0, 0.0, 0.0), Vec3::ZERO);
    for (from, to, by, front) in [
        (to_the_left, to_the_right, Vec3::new(1.0, 3.0, 0.0), 1.0),
        (to_the_left, to_the_right, Vec3::new(1.0, -3.0, 0.0), -1.0),
        (to_the_right, to_the_left, Vec3::new(1.0, 3.0, 0.0), -1.0),
    ] {
        let mut world = World::new();
        let profile = curves(&mut world, &[polyline(&[from, to])]);
        let bodies = world
            .extrude_curves(&profile, by, name(Token::Body, 2), by_cell)
            .expect("a line moved across itself within its plane");
        let sheets = Sheets::checked(world, profile, bodies);
        assert_eq!(sheets.bodies.len(), 1);
        assert_eq!(sheets.counts(0), (1, 4, 4, 4), "one face between four boundary edges");
        assert!((sheets.area(0) - 6.0).abs() < 1e-9);
        assert_eq!(
            front_of_the_flat_sheet(&sheets).signum(),
            front,
            "{from:?} {to:?} {by:?}"
        );
    }
}

#[test]
fn a_straight_piece_of_a_path_in_the_plane_of_the_contour_sweeps_the_same_sheet_as_the_extrusion() {
    let motion = Vec3::new(1.0, 3.0, 0.0);
    let corners = [Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0)];
    let mut extruded = World::new();
    let profile = curves(&mut extruded, &[polyline(&corners)]);
    let bodies = extruded
        .extrude_curves(&profile, motion, name(Token::Body, 2), by_cell)
        .expect("extruded");
    let extruded = Sheets::checked(extruded, profile, bodies);
    let mut swept = World::new();
    let profile = curves(&mut swept, &[polyline(&corners)]);
    let path = SweepPath::planar(CurveChain::new(vec![straight(Vec3::ZERO, motion)], false), Vec3::Z, 0.0)
        .expect("a path of curves with their spines");
    let bodies = swept
        .sweep_curves(&profile, &path, name(Token::Body, 2), by_cell)
        .expect("swept along a piece in its plane");
    let swept = Sheets::checked(swept, profile, bodies);
    assert_eq!(swept.counts(0), extruded.counts(0));
    assert!((swept.area(0) - extruded.area(0)).abs() < 1e-9);
    assert_eq!(
        front_of_the_flat_sheet(&swept),
        front_of_the_flat_sheet(&extruded),
        "the same front"
    );
}

#[test]
fn a_contour_that_runs_across_the_motion_to_one_side_only_sweeps_in_its_plane_and_one_that_turns_back_does_not() {
    let motion = Vec3::new(0.0, 3.0, 0.0);
    // An L from (2, 0) to the origin and on to (0, 3) runs across the motion along its first edge and along it on its
    // second: that edge has no strip.
    let mut world = World::new();
    let l = curves(
        &mut world,
        &[polyline(&[
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::ZERO,
            Vec3::new(0.0, 3.0, 0.0),
        ])],
    );
    assert!(matches!(
        world.extrude_curves(&l, motion, name(Token::Body, 2), by_cell),
        Err(SweepError::TooShort(_))
    ));
    // A hook from (0, 0) over (2, 1) to (1, 2): both edges run across the motion, the second back to where the first
    // came from.
    let v = curves(
        &mut world,
        &[polyline(&[
            Vec3::ZERO,
            Vec3::new(2.0, 1.0, 0.0),
            Vec3::new(1.0, 2.0, 0.0),
        ])],
    );
    assert_eq!(
        world.extrude_curves(&v, motion, name(Token::Body, 2), by_cell),
        Err(SweepError::Folds(0)),
        "the strips of the two edges lie on each other"
    );
    // A circle crosses the motion to both sides, and runs along it at two places.
    let ring = curves(&mut world, &[closed(&circle(Vec3::ZERO, 1.0, Direction::Along))]);
    assert!(matches!(
        world.extrude_curves(&ring, motion, name(Token::Body, 2), by_cell),
        Err(SweepError::Folds(0))
    ));
    // Three edges that all run to the right of the motion are clear.
    let rising = curves(
        &mut world,
        &[polyline(&[
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(3.0, 1.5, 0.0),
            Vec3::new(4.0, 4.0, 0.0),
        ])],
    );
    assert!(
        world
            .extrude_curves(&rising, motion, name(Token::Body, 2), by_cell)
            .is_ok()
    );
}

#[test]
fn a_face_does_not_move_within_its_plane_and_a_corner_cuts_no_strip_in_it() {
    // A face sweeps no volume in its plane; a path with a corner needs the mitre, whose plane the sheet lies in.
    let mut world = World::new();
    let profile = sheet(&mut world, &[rectangle()]);
    assert!(matches!(
        world.extrude(profile, Vec3::new(0.0, 3.0, 0.0), name(Token::Body, 2), by_cell),
        Err(SweepError::TooShort(_))
    ));
    let line = curves(&mut world, &[polyline(&[Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0)])]);
    let path = SweepPath::planar(
        CurveChain::new(
            vec![
                straight(Vec3::ZERO, Vec3::new(0.0, 3.0, 0.0)),
                straight(Vec3::new(0.0, 3.0, 0.0), Vec3::new(2.0, 6.0, 0.0)),
            ],
            false,
        ),
        Vec3::Z,
        0.0,
    )
    .expect("a path of curves with their spines");
    assert_eq!(
        world.sweep_curves(&line, &path, name(Token::Body, 2), by_cell),
        Err(SweepError::PathCorner(1))
    );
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

/// Up from the ground plane, a quarter turn about the axis through (3, 0, 2) along y towards +x, then along +x.
fn line_bend_line() -> SweepPath {
    in_xz(
        vec![
            straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)),
            arc(Vec3::new(3.0, 0.0, 2.0), Vec3::Y, Vec3::new(0.0, 0.0, 2.0), FRAC_PI_2),
            straight(Vec3::new(3.0, 0.0, 5.0), Vec3::new(5.0, 0.0, 5.0)),
        ],
        false,
    )
}

#[test]
fn a_closed_contour_along_a_path_is_the_solid_without_caps_also_around_a_closed_path() {
    let path = line_bend_line();
    let sheets = sheets_against_solid(
        &[square()],
        |world, profile| world.sweep(profile, &path, name(Token::Body, 2), by_cell),
        |world, profile| world.sweep_curves(profile, &path, name(Token::Body, 2), by_cell),
    );
    assert_eq!(sheets.bodies.len(), 1);
    assert_eq!(
        sheets.counts(0),
        (12, 28, 16, 8),
        "four sides per segment, open at both ends"
    );
    assert!((sheets.area(0) - 4.0 * (2.0 + 3.0 * FRAC_PI_2 + 2.0)).abs() < 1e-8);

    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    let sheets = sheets_against_solid(
        &[square()],
        |world, profile| world.sweep(profile, &ring, name(Token::Body, 2), by_cell),
        |world, profile| world.sweep_curves(profile, &ring, name(Token::Body, 2), by_cell),
    );
    assert_eq!(sheets.counts(0), (4, 4, 0, 0), "a closed sheet of four faces");
    assert_eq!(sheets.closedness(0), Closedness::Closed);
}

#[test]
fn an_open_contour_along_a_path_has_its_side_edges_and_both_ends_on_its_boundary() {
    // A line of length 1 along y through the path: a band, a plane, a quarter of a cylinder and a plane.
    let line = polyline(&[Vec3::new(0.0, -0.5, 0.0), Vec3::new(0.0, 0.5, 0.0)]);
    let mut world = World::new();
    let profile = curves(&mut world, &[line]);
    let bodies = world
        .sweep_curves(&profile, &line_bend_line(), name(Token::Body, 2), by_cell)
        .expect("a band");
    let sheets = Sheets::checked(world, profile, bodies);
    assert_eq!(
        sheets.counts(0),
        (3, 10, 8, 8),
        "only the copies at the joints lie between faces"
    );
    assert!((sheets.area(0) - (2.0 + 3.0 * FRAC_PI_2 + 2.0)).abs() < 1e-8);
    let body = sheets.world.body(sheets.bodies[0]);
    let smooth = body.edges().filter(|e| e.data().is_smooth()).count();
    assert_eq!(smooth, 2, "the copies at the two joints of a tangent path");
}

#[test]
fn a_twist_closes_a_contour_that_arrives_run_the_same_way_and_no_band_of_moebius() {
    let ring = in_xz(vec![arc(Vec3::new(3.0, 0.0, 0.0), Vec3::Y, Vec3::ZERO, TAU)], true);
    let half = with_twist(&ring, PI / (TAU * 3.0));
    // Half a turn maps the rectangle onto itself, every edge onto the opposite one run the same way: the band of the
    // solid, without anything else.
    let sheets = sheets_against_solid(
        &[rectangle_about_the_origin()],
        |world, profile| world.sweep(profile, &half, name(Token::Body, 2), by_cell),
        |world, profile| world.sweep_curves(profile, &half, name(Token::Body, 2), by_cell),
    );
    assert_eq!(
        sheets.counts(0),
        (2, 2, 0, 0),
        "two side faces between two side edges, twice around"
    );
    assert_eq!(sheets.closedness(0), Closedness::Closed);
    // A line through the path arrives on itself turned over: the band has one side only.
    let mut world = World::new();
    let line = curves(
        &mut world,
        &[polyline(&[Vec3::new(-1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)])],
    );
    assert_eq!(
        world.sweep_curves(&line, &half, name(Token::Body, 2), by_cell),
        Err(SweepError::TwistDoesNotClose)
    );
    // Whole turns close it: the two rims are its side edges.
    let whole = with_twist(&ring, TAU / (TAU * 3.0));
    let bodies = world
        .sweep_curves(&line, &whole, name(Token::Body, 2), by_cell)
        .expect("a band that closes");
    let sheets = Sheets::checked(world, line, bodies);
    assert_eq!(sheets.counts(0), (1, 2, 0, 2));
}

#[test]
fn the_curves_of_a_profile_match_their_corners_and_leave_nothing_behind() {
    let mut world = World::new();
    let mut gap = polyline(&[Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0)]);
    gap.corners[2] = Vec3::new(1.0, 1.5, 0.0);
    assert_eq!(
        world.curve_profile(ground(), &[closed(&rectangle()), gap]),
        Err(ProfileError::GapAtCorner { r#loop: 1, corner: 2 })
    );
    assert_eq!(
        (world.edges().live(), world.vertices().live()),
        (0, 0),
        "nothing is created"
    );
    let ring = closed(&circle(Vec3::ZERO, 1.0, Direction::Along));
    let profile = curves(
        &mut world,
        &[closed(&rectangle()), polyline(&[Vec3::ZERO, Vec3::X]), ring],
    );
    assert_eq!(profile.edges().count(), 6);
    assert_eq!((world.edges().live(), world.vertices().live()), (6, 6));
    let named: Vec<Option<Name>> = world.vertices().iter().map(|(_, v)| v.name().cloned()).collect();
    assert_eq!(named.iter().flatten().count(), 2, "only the ends of the open contour");
    world.remove_curve_profile(profile);
    assert_eq!(
        (world.edges().live(), world.vertices().live(), world.bodies().live()),
        (0, 0, 0)
    );
}

#[test]
fn a_plane_of_curves_tilted_against_the_ground_carries_its_normal() {
    // A line along +z in the plane x = 0, whose normal is +x, swept along +x.
    let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel"));
    let line = ProfileContour {
        segments: vec![ProfileSegment {
            curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)),
            t0: 0.0,
            t1: 2.0,
            direction: Direction::Along,
            name: entity(1),
        }],
        corners: vec![Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)],
        ends: Some([point(1), point(2)]),
    };
    let mut world = World::new();
    let profile = world.curve_profile(plane, &[line]).expect("a valid profile");
    let bodies = world
        .extrude_curves(&profile, Vec3::new(1.0, 0.0, 0.0), name(Token::Body, 2), by_cell)
        .expect("a rectangle");
    let sheets = Sheets::checked(world, profile, bodies);
    let face = sheets.world.body(sheets.bodies[0]).faces().next().expect("a face");
    // Travel +z, normal of the plane +x: right of the travel seen from +x is z × x = +y.
    assert!(face.normal(Vec2::ZERO).dot(Vec3::Y) > 0.99);
}
