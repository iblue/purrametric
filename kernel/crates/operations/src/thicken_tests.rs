//! Tests of thickening a sheet: a flat face to either side and to both, walls at a right angle, whose sides merge
//! where they lie in one plane, a tube, a disc and a patch of a sphere, whose sides are planes, a cylinder and cones,
//! arcs whose sides lean at the end of a fold, a drop whose rim has no side while it starts and ends at its corner, and
//! the failure of a skin.

use std::f64::consts::{FRAC_PI_2, PI};

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{Curve, Cylinder, Frame, Plane, Sphere, Surface};
use pm_naming::{Name, Token};
use pm_numerics::{Vec2, Vec3, sin};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, Direction, FaceId, Facing, World};

use crate::boolean_tests::{block, name_all, tube};
use crate::prelude::*;
use crate::skin_tests::{round_on_a_tilted_floor, strip};
use crate::tests::{circle, faces_only, sheet, slot};
use crate::{SkinError, SkinFace, ThickenCell, ThickenError};

fn name(token: Token, n: u32) -> Name {
    Name::numbered(None, token, n)
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

fn volume(world: &World, body: BodyId) -> f64 {
    world.body(body).mass_properties(1e-9).expect("converges").volume
}

/// The numbers of faces, edges and vertices of a body.
fn counts(world: &World, body: BodyId) -> (usize, usize, usize) {
    let b = world.body(body);
    (b.faces().count(), b.edges().count(), b.vertices().count())
}

/// The names of the cells of a thickened sheet: the faces in front `Front(source)`, those behind `Back(source)`, the
/// sides `Side(source)` or `Side()`.
fn cell(cell: ThickenCell<'_>) -> Name {
    let feature = name(Token::Thicken, 1);
    match cell {
        ThickenCell::Front(source) => Name::created(feature, Token::Front, vec![source.clone()]),
        ThickenCell::Behind(source) => Name::created(feature, Token::Back, vec![source.clone()]),
        ThickenCell::Side { name, .. } => Name::created(feature, Token::Side, name.into_iter().cloned().collect()),
    }
}

/// Thickens `sheet` by `front` and `behind`, merges the sides that lie on one surface, and checks the solid: valid,
/// under the name of the sheet, which is gone.
fn thickened(world: &mut World, sheet: BodyId, front: f64, behind: f64) -> BodyId {
    name_all(world);
    let sheet_name = world.body(sheet).name().clone();
    let bodies = world.bodies().iter().count();
    let rim: Vec<_> = world
        .body(sheet)
        .edges()
        .filter(|e| e.lanes().count() == 1)
        .map(|e| (e.id(), e.name().cloned()))
        .collect();
    let done = world
        .thicken(sheet, front, behind, |source| {
            if let ThickenCell::Side { edge: Some(id), name } = source {
                assert!(
                    rim.contains(&(id, name.cloned())),
                    "a side names the original boundary Edge"
                );
            }
            cell(source)
        })
        .expect("the sheet thickens");
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    world.merge_faces_along(&done.edges);
    assert_eq!(
        world.bodies().iter().count(),
        bodies,
        "the solid takes the place of the sheet"
    );
    let solid = world.body(done.body);
    assert_eq!(solid.kind(), BodyKind::Solid);
    assert_eq!(solid.name(), &sheet_name);
    name_all(world);
    assert_eq!(world.deep_check(Some(done.body)), vec![], "the full check");
    done.body
}

#[test]
fn a_round_on_an_open_sheet_shrinks_to_the_sharp_corner_and_the_walls_continue() {
    // Two perpendicular walls 35 long, joined by a quarter circle of radius 5, all 20 high.
    // Beyond the centre the straight strips overlap in a square. At the centre the sector has no inner arc.
    let mut source = World::new();
    let (body, round, _) = crate::local::tests::rounded_block(&mut source);
    let remove: Vec<_> = source
        .body(body)
        .faces()
        .filter(|f| f.id() != round && ![Vec3::X, Vec3::Y].contains(&f.normal(f.inner_point())))
        .map(|f| f.id())
        .collect();
    let sheet = source.delete_faces(&remove)[0];
    for (front, behind) in [(0.0, 4.0), (0.0, 5.0), (0.0, 6.0), (1.0, 5.0), (2.0, 6.0)] {
        let inner = f64::max(5.0 - behind, 0.0);
        let extra = f64::max(behind - 5.0, 0.0);
        let outer = 5.0 + front;
        let area = 70.0 * (front + behind) + PI / 4.0 * (outer * outer - inner * inner) - extra * extra;
        for reverse in [false, true] {
            let mut world = source.clone();
            let (f, b) = if reverse {
                let shell = world.body(sheet).shells().next().expect("a sheet").id();
                world.reverse_shell(shell);
                (behind, front)
            } else {
                (front, behind)
            };
            let result = thickened(&mut world, sheet, f, b);
            assert!(
                near(volume(&world, result), area * 20.0),
                "{front}, {behind}, {reverse}"
            );
            let cylinders = world
                .body(result)
                .faces()
                .filter(|f| matches!(f.surface(), Surface::Cylinder(_)))
                .count();
            assert_eq!(cylinders, if behind < 5.0 { 2 } else { 1 });
        }
    }
}

/// A square of 10 in the ground plane that faces up, as a sheet.
fn square(world: &mut World) -> BodyId {
    let ground = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(u, v)| Vec2::new(u, v));
    world
        .surface_sheet(
            Surface::Plane(ground),
            &[corners.to_vec()],
            Facing::Outward,
            name(Token::Face, 1),
            name(Token::Body, 1),
        )
        .expect("corners apart")
}

#[test]
fn a_flat_face_becomes_a_plate_to_either_side_and_to_both() {
    // 10 × 10, by 2 in front and 1 behind: a plate from z = −1 to z = 2; to one side only, the face of the sheet is
    // one side of the plate, under its name.
    for (front, behind, (low, high)) in [(2.0, 1.0, (-1.0, 2.0)), (3.0, 0.0, (0.0, 3.0)), (0.0, 3.0, (-3.0, 0.0))] {
        let mut world = World::new();
        let sheet = square(&mut world);
        let face = world.body(sheet).faces().next().expect("a face").name().clone();
        let solid = thickened(&mut world, sheet, front, behind);
        assert_eq!(counts(&world, solid), (6, 12, 8));
        assert!(near(volume(&world, solid), 300.0), "{}", volume(&world, solid));
        let heights: Vec<f64> = world.body(solid).vertices().map(|v| v.point().z).collect();
        assert!(heights.iter().all(|z| near(*z, low) || near(*z, high)), "{heights:?}");
        let kept = world.body(solid).faces().filter(|f| f.name() == &face).count();
        let one_sided = front == 0.0 || behind == 0.0;
        assert_eq!(
            kept,
            usize::from(one_sided),
            "the face of the sheet stays where a skin lies at 0"
        );
    }
}

/// The box over [0, 20] × [0, 20] × [0, 30] reduced to its sides with the outward normals `keep`, as one sheet.
fn sides(world: &mut World, keep: &[Vec3]) -> BodyId {
    let body = block(world, 1, Vec3::ZERO, Vec3::new(20.0, 20.0, 30.0));
    let gone: Vec<FaceId> = world
        .body(body)
        .faces()
        .filter(|f| !keep.iter().any(|k| f.normal(f.inner_point()).coincides(*k, 1e-9)))
        .map(|f| f.id())
        .collect();
    assert_eq!(world.delete_faces(&gone), vec![body]);
    body
}

#[test]
fn walls_at_a_right_angle_thicken_to_the_convex_side_the_concave_one_and_both() {
    // Two walls of 20 × 30 that face outwards. By 3 to the convex side the solid holds the two slabs and the square
    // column between them: 2 · 1800 + 270 = 3870; to the concave side the slabs overlap in that column: 3330; to
    // both sides 7200. Eight faces: two per skin and four sides, the two at each end of the fold in one plane.
    for (front, behind, expected) in [(3.0, 0.0, 3870.0), (0.0, 3.0, 3330.0), (3.0, 3.0, 7200.0)] {
        let mut world = World::new();
        let sheet = sides(&mut world, &[-Vec3::Y, Vec3::X]);
        let solid = thickened(&mut world, sheet, front, behind);
        assert!(near(volume(&world, solid), expected), "{}", volume(&world, solid));
        assert_eq!(world.body(solid).faces().count(), 8);
    }
}

#[test]
fn a_tube_thickens_between_two_cylinders_and_two_flat_rings() {
    // A tube of radius 5 and height 10 that faces outwards, by 2 in front: between the radii 5 and 7.
    let mut world = World::new();
    let sheet = tube(&mut world, 1, 5.0, 0.0, 10.0);
    let solid = thickened(&mut world, sheet, 2.0, 0.0);
    assert!(
        near(volume(&world, solid), PI * (49.0 - 25.0) * 10.0),
        "{}",
        volume(&world, solid)
    );
    let flat = world
        .body(solid)
        .faces()
        .filter(|f| matches!(f.surface(), Surface::Plane(_)))
        .count();
    assert_eq!((world.body(solid).faces().count(), flat), (4, 2));
}

#[test]
fn a_disc_thickens_into_a_cylinder() {
    // A disc of radius 5 in the ground plane, by 2 in front and 1 behind: its side is the cylinder about its axis.
    let mut world = World::new();
    let disc = sheet(&mut world, &[circle(Vec3::ZERO, 5.0, Direction::Along)]);
    let solid = thickened(&mut world, disc, 2.0, 1.0);
    assert!(
        near(volume(&world, solid), PI * 25.0 * 3.0),
        "{}",
        volume(&world, solid)
    );
    let round = world
        .body(solid)
        .faces()
        .filter(|f| matches!(f.surface(), Surface::Cylinder(c) if near(c.radius(), 5.0)))
        .count();
    assert_eq!((world.body(solid).faces().count(), round), (3, 1));
}

#[test]
fn a_disc_whose_rim_starts_and_ends_at_one_vertex_thickens_as_the_disc_with_a_ring() {
    // The disc of radius 5, its rim split at one point: an edge that starts and ends at one vertex, which no other edge
    // of the boundary passes. The vertex lies inside the one side face, a band, as on a ring.
    let mut world = World::new();
    let disc = sheet(&mut world, &[circle(Vec3::ZERO, 5.0, Direction::Along)]);
    let rim = world
        .body(disc)
        .faces()
        .next()
        .expect("a face")
        .lanes()
        .next()
        .expect("a lane")
        .edge();
    let (edge, at) = (rim.id(), (rim.t0() + rim.t1()) / 3.0);
    let vertex = world.add_vertex(pm_geometry::CurveEval::eval(rim.curve(), at), None, None);
    world.split_edges(&[crate::EdgeSplit { edge, t: at, vertex }]);
    let rim = world
        .body(disc)
        .faces()
        .next()
        .expect("a face")
        .lanes()
        .next()
        .expect("a lane")
        .edge();
    let ends = (rim.start().map(|v| v.id()), rim.end().map(|v| v.id()));
    assert!(ends.0.is_some() && ends.0 == ends.1, "{ends:?}");
    let solid = thickened(&mut world, disc, 2.0, 1.0);
    assert!(
        near(volume(&world, solid), PI * 25.0 * 3.0),
        "{}",
        volume(&world, solid)
    );
    assert_eq!(world.body(solid).faces().count(), 3, "the caps and one band");
    assert_eq!(world.check_topology(CheckScope::Feature), vec![]);
}

#[test]
fn a_drop_whose_rim_starts_and_ends_at_its_corner_has_no_side_until_the_rim_is_split() {
    // A clamped cubic of two spans from the origin back to it, with a corner there, counterclockwise seen from +z: the
    // rim of the drop is one edge that starts and ends at one vertex, which no other edge of the boundary passes. But
    // the edge does not run on across it, so the vertex marks a place of it, and its side would be closed at both ends
    // by the one line between the images of the vertex.
    let points = [(0.0, 0.0), (10.0, -8.0), (14.0, 0.0), (10.0, 8.0), (0.0, 0.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let knots = vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0];
    let knots = pm_geometry::KnotVector::new(3, knots, false).expect("a cubic");
    let cubic = pm_geometry::NurbsCurve::new(std::sync::Arc::new(knots), points.to_vec(), Vec::new()).expect("a cubic");
    let drop = loop_of_one_segment(Curve::Nurbs(std::sync::Arc::new(cubic)));
    let mut world = World::new();
    let sheet = sheet(&mut world, &[drop]);
    let face = world.body(sheet).faces().next().expect("a face").id();
    let rim = world.face(face).lanes().next().expect("a lane").edge();
    let (edge, start) = (rim.id(), rim.start().map(|v| v.id()));
    assert!(start.is_some() && start == rim.end().map(|v| v.id()) && !rim.repeats_over_range());
    let area = world.body(sheet).face_areas(1e-9).expect("converges")[0].1;
    name_all(&mut world);
    assert_eq!(
        world.thicken(sheet, 2.0, 1.0, cell).err(),
        Some(ThickenError::SideFails(edge))
    );
    assert_eq!(
        world.body(sheet).kind(),
        BodyKind::Sheet,
        "the failure leaves the sheet as it was"
    );

    // Split at the inner knot of the cubic, the rim is two edges with two vertices: each side is closed by the lines
    // between the images of its vertices, and the drop thickens to its area times the thickness.
    let rim = world.edge(edge);
    let at = (rim.t0() + rim.t1()) / 2.0;
    let vertex = world.add_vertex(pm_geometry::CurveEval::eval(rim.curve(), at), None, None);
    world.split_edges(&[crate::EdgeSplit { edge, t: at, vertex }]);
    let solid = thickened(&mut world, sheet, 2.0, 1.0);
    assert!(
        near(volume(&world, solid), 3.0 * area),
        "{} against {}",
        volume(&world, solid),
        3.0 * area
    );
    assert_eq!(counts(&world, solid), (4, 6, 4), "the caps and two sides");
}

/// The loop of one segment over the whole of `curve` from t = 0 to 1, a curve that ends where it starts, with its
/// corner there.
fn loop_of_one_segment(curve: Curve) -> crate::ProfileLoop {
    let corner = pm_geometry::CurveEval::eval(&curve, 0.0);
    crate::ProfileLoop {
        segments: vec![crate::ProfileSegment {
            curve,
            t0: 0.0,
            t1: 1.0,
            direction: Direction::Along,
            name: crate::tests::entity(10),
        }],
        corners: vec![corner],
    }
}

#[test]
fn a_patch_of_a_sphere_thickens_between_cones_and_planes() {
    // A patch of a sphere of radius 10 over a quarter turn between the latitudes 0.2 and 0.8, by 1 outwards: the
    // part of the shell between the radii 10 and 11 over it. Its sides along the latitudes are cones about the axis,
    // those along the meridians planes through it.
    let about = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let corners = [(0.0, 0.2), (FRAC_PI_2, 0.2), (FRAC_PI_2, 0.8), (0.0, 0.8)].map(|(u, v)| Vec2::new(u, v));
    let mut world = World::new();
    let patch = world
        .surface_sheet(
            Surface::Sphere(Sphere::new(about, 10.0)),
            &[corners.to_vec()],
            Facing::Outward,
            name(Token::Face, 1),
            name(Token::Body, 1),
        )
        .expect("corners apart");
    let solid = thickened(&mut world, patch, 1.0, 0.0);
    let expected = (1331.0 - 1000.0) / 3.0 * FRAC_PI_2 * (sin(0.8) - sin(0.2));
    assert!(near(volume(&world, solid), expected), "{}", volume(&world, solid));
    let kinds = |pick: fn(&Surface) -> bool| world.body(solid).faces().filter(|f| pick(f.surface())).count();
    assert_eq!(kinds(|s| matches!(s, Surface::Cone(_))), 2);
    assert_eq!(kinds(|s| matches!(s, Surface::Plane(_))), 2);
    assert_eq!(kinds(|s| matches!(s, Surface::Sphere(_))), 2);
}

#[test]
fn sides_about_an_axis_close_across_the_seam_of_their_surface() {
    // The same patch turned so that it lies across the place where the angle about the axis starts anew: the cones
    // along its latitudes have their seam inside the patch, and the curves of each side still close around it.
    let about = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let corners = [(-0.6, 0.2), (0.9, 0.2), (0.9, 0.8), (-0.6, 0.8)].map(|(u, v)| Vec2::new(u, v));
    let mut world = World::new();
    let patch = world
        .surface_sheet(
            Surface::Sphere(Sphere::new(about, 10.0)),
            &[corners.to_vec()],
            Facing::Outward,
            name(Token::Face, 1),
            name(Token::Body, 1),
        )
        .expect("corners apart");
    let solid = thickened(&mut world, patch, 1.0, 1.0);
    let expected = (1331.0 - 729.0) / 3.0 * 1.5 * (sin(0.8) - sin(0.2));
    assert!(near(volume(&world, solid), expected), "{}", volume(&world, solid));
    let cones = world
        .body(solid)
        .faces()
        .filter(|f| matches!(f.surface(), Surface::Cone(_)))
        .count();
    assert_eq!(cones, 2);
}

#[test]
fn a_round_whose_skin_folds_is_not_thickened() {
    // The round on a tilted floor of the tests of the skin: grown by 3 its balls stay below the radius of curvature of
    // the path of their centres and the face thickens; grown by 5 the skin folds inside the face, and the world stays
    // as it was.
    let (round, grows) = round_on_a_tilted_floor();
    let toward = |by: f64| {
        if grows > 0.0 { (by, 0.0) } else { (0.0, by) }
    };
    let mut world = World::new();
    let body = strip(&mut world, &round, (-1.0, 1.0), (-1.0, 1.0));
    let (front, behind) = toward(3.0);
    let solid = thickened(&mut world, body, front, behind);
    assert_eq!(world.body(solid).faces().count(), 6);
    let mut world = World::new();
    let body = strip(&mut world, &round, (-1.0, 1.0), (-1.0, 1.0));
    let face = world.body(body).faces().next().expect("a face").id();
    let before = [
        world.bodies().iter().count(),
        world.faces().iter().count(),
        world.edges().iter().count(),
        world.vertices().iter().count(),
    ];
    let (front, behind) = toward(5.0);
    let failed = world.thicken(body, front, behind, cell);
    assert_eq!(failed, Err(ThickenError::Skin(SkinError::SurfaceEnds(face))));
    let after = [
        world.bodies().iter().count(),
        world.faces().iter().count(),
        world.edges().iter().count(),
        world.vertices().iter().count(),
    ];
    assert_eq!(after, before, "a failure leaves the world as it was");
}

#[test]
fn a_sheet_whose_skin_fails_is_not_thickened() {
    // A quarter of a cylinder of radius 20 that faces away from its axis: behind it by 25 there is no skin, and the
    // world stays as it was.
    let about = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let corners = [(0.0, 0.0), (FRAC_PI_2, 0.0), (FRAC_PI_2, 30.0), (0.0, 30.0)].map(|(u, v)| Vec2::new(u, v));
    let mut world = World::new();
    let quarter = world
        .surface_sheet(
            Surface::Cylinder(Cylinder::new(about, 20.0)),
            &[corners.to_vec()],
            Facing::Outward,
            name(Token::Face, 1),
            name(Token::Body, 1),
        )
        .expect("corners apart");
    let face = world.body(quarter).faces().next().expect("a face").id();
    let before = [
        world.bodies().iter().count(),
        world.faces().iter().count(),
        world.edges().iter().count(),
        world.vertices().iter().count(),
    ];
    let failed = world.thicken(quarter, 0.0, 25.0, cell);
    assert_eq!(failed, Err(ThickenError::Skin(SkinError::SurfaceEnds(face))));
    let after = [
        world.bodies().iter().count(),
        world.faces().iter().count(),
        world.edges().iter().count(),
        world.vertices().iter().count(),
    ];
    assert_eq!(after, before, "a failure leaves the world as it was");
    // By 19 it is the shell between the radii 1 and 20.
    let solid = thickened(&mut world, quarter, 0.0, 19.0);
    assert!(
        near(volume(&world, solid), (400.0 - 1.0) * PI / 4.0 * 30.0),
        "{}",
        volume(&world, solid)
    );
}

/// A flat face with a corner at the origin where an arc that leaves it at a right angle to the y axis ends, in the
/// plane of `frame` (its x and y axes those of the profile): bounded by the y axis up to 10, two lines around
/// (−10, 10) and the arc of radius 20 about (0, −20) back to the origin.
fn face_with_an_arc(world: &mut World, frame: Frame, n: u32) -> BodyId {
    let at = |x: f64, y: f64| frame.global(Vec3::new(x, y, 0.0));
    // Where the arc starts: on its circle at x = −10.
    let from = -20.0 + pm_numerics::sqrt(300.0);
    let corners = vec![at(0.0, 0.0), at(0.0, 10.0), at(-10.0, 10.0), at(-10.0, from)];
    let circle = Frame::new(at(0.0, -20.0), frame.z(), frame.x()).expect("not parallel");
    let start = pm_numerics::atan2(from + 20.0, -10.0);
    let arc = crate::ProfileSegment {
        curve: pm_geometry::Curve::Circle(pm_geometry::Circle::new(circle, 20.0)),
        t0: FRAC_PI_2,
        t1: start,
        direction: Direction::Against,
        name: Name::numbered(None, Token::Arc, 10 * n + 4),
    };
    let segments = vec![
        crate::tests::segment(corners[0], corners[1], 10 * n + 1),
        crate::tests::segment(corners[1], corners[2], 10 * n + 2),
        crate::tests::segment(corners[2], corners[3], 10 * n + 3),
        arc,
    ];
    world
        .planar_sheet(
            Plane::new(frame),
            &[crate::ProfileLoop { segments, corners }],
            name(Token::Face, n),
            name(Token::Body, n),
        )
        .expect("a closed profile")
}

/// Two flat faces at a right angle along the y axis as one sheet, mirror images of each other ([`face_with_an_arc`]):
/// each has an arc of radius 20 that ends at the origin, the end of the fold, at a right angle to the fold. Convex on
/// the side they face.
fn folded_with_arcs(world: &mut World) -> BodyId {
    let flat = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let upright = Frame::new(Vec3::ZERO, -Vec3::X, Vec3::Z).expect("not parallel");
    let first = face_with_an_arc(world, flat, 1);
    let second = face_with_an_arc(world, upright, 2);
    let folded = world
        .knit(&[first, second], false, None)
        .expect("the faces share the fold")
        .body;
    assert_eq!(counts(world, folded), (2, 7, 6));
    folded
}

#[test]
fn sides_whose_images_end_off_the_normal_lean_and_close_with_the_straight_edge() {
    // The skin of the two faces has one vertex at the end of the fold, by the symmetry, which does not lie on the
    // normal of either face at the origin: the line from the origin to it leans along the fold. The side of each arc
    // is the ruled surface between the arc and its image by equal shares of their ranges, which ends with that line;
    // away from the fold its rulings stand upright on the face. By 0.5 the image of an arc is longer by 0.5, and the
    // line lies the sagitta 0.5² / (8 · 20) = 0.0016 beside the cylinder on which the rulings along the normal stand.
    // The solid is valid and closes there.
    let mut world = World::new();
    let folded = folded_with_arcs(&mut world);
    let area = world.body(folded).area(1e-9).expect("converges");
    let solid = thickened(&mut world, folded, 0.5, 0.0);
    // The fold is convex on this side: the area times the thickness and the square of the thickness along the fold of
    // length 10, where the skins run on to meet, and a little more where the sides lean towards the origin, less
    // than the cube of the thickness.
    let v = volume(&world, solid);
    let plain = area * 0.5 + 10.0 * 0.5 * 0.5;
    assert!(v > plain && v < plain + 0.5 * 0.5 * 0.5, "{v} against {plain}");
}

#[test]
fn a_curved_side_that_would_lean_far_off_the_normal_is_refused() {
    // By 3 the line that would close the side of each arc lies the sagitta 3² / (8 · 20) = 0.056 beside the cylinder on
    // which the rulings along the normal stand, on the side where the images run on as on the one where they end before
    // the arcs do. The world stays as it was.
    let mut world = World::new();
    let folded = folded_with_arcs(&mut world);
    let before = counts(&world, folded);
    for (front, behind) in [(3.0, 0.0), (0.0, 3.0)] {
        let failed = world
            .thicken(folded, front, behind, cell)
            .expect_err("a side that leans");
        let ThickenError::Skin(SkinError::SideLeans(edge)) = failed else {
            panic!("{failed:?} by {front} and {behind}");
        };
        let edge = world.edge(edge);
        assert!(matches!(edge.curve(), Curve::Circle(_)) && edge.lanes().count() == 1);
    }
    assert_eq!(counts(&world, folded), before);
    assert_eq!(world.bodies().iter().count(), 1);
}

/// A flat face on a plane with the frame `frame`, facing along its normal, with the corners `corners` in its
/// parameter plane, as a sheet.
fn flat(world: &mut World, frame: Frame, corners: &[(f64, f64)], n: u32) -> BodyId {
    let corners: Vec<Vec2> = corners.iter().map(|&(u, v)| Vec2::new(u, v)).collect();
    world
        .surface_sheet(
            Surface::Plane(Plane::new(frame)),
            &[corners],
            Facing::Outward,
            name(Token::Face, n),
            name(Token::Body, n),
        )
        .expect("corners apart")
}

#[test]
fn a_vertex_of_the_rim_that_splits_closes_with_a_triangle_between_its_images() {
    // Two flat faces along a fold at x = 20, z = 0, facing +z and +x: (0,0) (20,0) (20,20) (0,10) in z = 0 and
    // (20,0,0) (20,0,−15) (20,24,−15) (20,20,0) in x = 20. Their rims meet the fold obliquely at (20, 20, 0), so the
    // images of the two rims meet the image of the fold at two points, and the vertex splits in the skin. The side
    // along each rim runs to the point where its image ends, and the triangle between the vertex and the two points
    // closes the corner.
    for (front, behind, expected, between) in [
        (
            2.0,
            0.0,
            1340.311111,
            [Vec3::new(22.0, 19.466667, 2.0), Vec3::new(22.0, 21.0, 2.0)],
        ),
        (
            0.0,
            2.0,
            1180.311111,
            [Vec3::new(18.0, 19.0, -2.0), Vec3::new(18.0, 20.533333, -2.0)],
        ),
    ] {
        let mut world = World::new();
        let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let wall = Frame::new(Vec3::new(20.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
        let first = flat(
            &mut world,
            ground,
            &[(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 10.0)],
            1,
        );
        let second = flat(
            &mut world,
            wall,
            &[(0.0, 0.0), (0.0, -15.0), (24.0, -15.0), (20.0, 0.0)],
            2,
        );
        let folded = world
            .knit(&[first, second], false, None)
            .expect("the faces share the fold")
            .body;
        let solid = thickened(&mut world, folded, front, behind);
        let v = volume(&world, solid);
        assert!((v - expected).abs() < 1e-5, "{v}");
        assert_eq!(
            (world.body(solid).faces().count(), world.body(solid).edges().count()),
            (10, 21)
        );
        for point in between {
            let found = world.body(solid).vertices().any(|v| v.point().coincides(point, 1e-5));
            assert!(found, "a point of the split vertex at {point:?}");
        }
    }
}

#[test]
fn a_wall_whose_sides_lie_on_each_other_at_a_slot_across_a_bend_is_not_built() {
    // A wall in x = 0 facing +x, from z = 0 to 20, whose rim turns back at (0, 0, 8): below z = 8 it ends at y = 0,
    // above it runs on to y = -10. From y = 0 a second wall runs away from it behind, below z = 8, facing -y. Behind
    // them the images of the rims at z = 8 meet at (-d, d, 8): the side along the first rim faces down, the side along
    // the second up, and both cover the triangle between (0, 0), (-d, 0) and (-d, d) in z = 8.
    let sheet_of = |world: &mut World| {
        let bent = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
        let second = Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).expect("not parallel");
        let first = flat(
            world,
            bent,
            &[
                (0.0, 0.0),
                (10.0, 0.0),
                (10.0, 20.0),
                (-10.0, 20.0),
                (-10.0, 8.0),
                (0.0, 8.0),
            ],
            1,
        );
        let second = flat(world, second, &[(-10.0, 0.0), (0.0, 0.0), (0.0, 8.0), (-10.0, 8.0)], 2);
        world
            .knit(&[first, second], false, None)
            .expect("the faces share the bend")
            .body
    };
    // In front the images meet at (d, -d, 8), and the sides cover the triangle on the other side of the bend.
    for (front, behind) in [(0.0, 0.04), (0.0, 0.4), (0.0, 2.0), (0.4, 0.0)] {
        let mut world = World::new();
        let folded = sheet_of(&mut world);
        name_all(&mut world);
        let failed = world.thicken(folded, front, behind, cell).err();
        assert!(
            matches!(
                failed,
                Some(ThickenError::Skin(SkinError::Crosses(SkinFace::Step(a), SkinFace::Step(b)))) if a != b
            ),
            "{front}, {behind}: {failed:?}"
        );
        assert_eq!(world.body(folded).kind(), BodyKind::Sheet, "the sheet stays as it was");
    }
}

#[test]
fn the_sides_of_a_channel_join_its_faces_across_sharp_edges() {
    // A slot of height 3 without its caps and without one half cylinder: a channel of two flat walls and the other
    // half cylinder, tangent along its two rails. Its two free rails joined the walls and the deleted half cylinder
    // tangentially. Thickened by 0.2, the images of the rails inside the channel are smooth as the rails are; every
    // edge of a side face is sharp, the side standing along the normal of the face it borders.
    let mut world = World::new();
    let profile = sheet(&mut world, &[slot()]);
    let solid = world
        .extrude(profile, Vec3::new(0.0, 0.0, 3.0), name(Token::Body, 2), faces_only)
        .expect("a slot");
    world.remove_body(profile);
    let round = world
        .body(solid)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("a half cylinder")
        .id();
    let gone: Vec<FaceId> = world
        .body(solid)
        .faces()
        .filter(|f| f.id() == round || f.normal(f.inner_point()).cross(Vec3::Z).length() < 1e-9)
        .map(|f| f.id())
        .collect();
    assert_eq!(gone.len(), 3, "a half cylinder and the two caps");
    assert_eq!(world.delete_faces(&gone), vec![solid]);
    let body = thickened(&mut world, solid, 0.2, 0.0);
    // The sides the thickening made, apart from the walls, which the extrusion names sides as well.
    let thicken = name(Token::Thicken, 1);
    let side = |f: pm_topology::FaceRef<'_>| {
        matches!(
            f.name().body(),
            pm_naming::NameBody::Created { creator, role, .. } if *role == Token::Side && *creator == thicken
        )
    };
    let mut smooth = 0;
    for edge in world.body(body).edges() {
        assert_eq!(edge.lanes().count(), 2, "a solid");
        if edge.faces().any(side) {
            assert!(!edge.is_smooth(), "an edge of a side face");
        } else if edge.is_smooth() {
            assert!(matches!(edge.curve(), Curve::Line(l) if l.direction().cross(Vec3::Z).length() < 1e-9));
            smooth += 1;
        }
    }
    assert_eq!(smooth, 4, "the two rails inside the channel, in either layer");
}
