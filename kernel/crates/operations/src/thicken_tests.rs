//! Tests of thickening a sheet: a flat face to either side and to both, walls at a right angle, whose sides merge where
//! they lie in one plane, a tube, a disc and a patch of a sphere, whose sides are planes, a cylinder and cones, the end
//! of a fold between rims that lie in the plane across it, leave it in arcs or run obliquely, a drop whose rim has no
//! side while it starts and ends at its corner, and the failure of a skin.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{
    Curve, CurveEval, Cylinder, Ellipse, Frame, KnotVector, Line, NurbsSurface, Plane, Sphere, Surface, SurfaceEval,
};
use pm_naming::{Name, Token};
use pm_numerics::{
    LINEAR_RESOLUTION, MAX_LOCAL_TOL, Transform, Vec2, Vec3, acos, asin, atan, atan2, sin, sin_cos, sqrt, tan,
    tan_degrees,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, CheckScope, Direction, FaceId, FaceRef, Facing, VertexId, World};

use crate::blend_tests::fillet;
use crate::boolean_tests::{block, extruded, name_all, tube};
use crate::prelude::*;
use crate::skin_tests::{
    area, bent_back_at, fold_into_a_round, fold_with_a_divided_ground, fold_with_rim, leaning_walls,
    round_on_a_tilted_floor, strip,
};
use crate::tests::{circle, faces_only, sheet, slot};
use crate::{ProfileLoop, ProfileSegment, SkinError, SkinFace, ThickenCell, ThickenError};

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
pub(crate) fn cell(cell: ThickenCell<'_>) -> Name {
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

/// The perimeter of the ellipse with the semi-axes `a` and `b`: the sum over equal steps of its angle, which converges
/// faster than any power of the step for a periodic function without a kink.
fn perimeter((a, b): (f64, f64)) -> f64 {
    let steps = 256;
    let step = 2.0 * PI / f64::from(steps);
    (0..steps)
        .map(|i| {
            let (s, c) = sin_cos(f64::from(i) * step);
            sqrt(a * a * s * s + b * b * c * c) * step
        })
        .sum()
}

#[test]
fn a_round_over_several_edges_that_ends_square_shrinks_to_its_spine_and_the_walls_continue() {
    // The half y ≥ 0 of a cup of an elliptic wall 10 high on a flat ground, with a round of 1 between them, open at the
    // top and at y = 0. The wall is divided at the tip of its minor axis, and so is the round. The spine starts and ends
    // square to the plane y = 0: the sections of the round there have one centre, their sides are sectors.
    let axes = (6.0, 5.0);
    let height = 10.0;
    let level = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let arc = |t0: f64, n: u32| ProfileSegment {
        curve: Curve::Ellipse(Ellipse::new(level, axes.0, axes.1)),
        t0,
        t1: t0 + FRAC_PI_2,
        direction: Direction::Along,
        name: name(Token::Arc, n),
    };
    let chord = ProfileSegment {
        curve: Curve::Line(Line::new(Vec3::X * -axes.0, Vec3::X)),
        t0: 0.0,
        t1: 2.0 * axes.0,
        direction: Direction::Along,
        name: name(Token::Line, 1),
    };
    let outline = [ProfileLoop {
        segments: vec![arc(0.0, 1), arc(FRAC_PI_2, 2), chord],
        corners: vec![Vec3::X * axes.0, Vec3::Y * axes.1, Vec3::X * -axes.0],
    }];
    let mut source = World::new();
    let cup = extruded(&mut source, 1, 0.0, &outline, height);
    name_all(&mut source);
    let foot: Vec<_> = source
        .body(cup)
        .edges()
        .filter(|e| e.middle().z < 1.0 && matches!(e.curve(), Curve::Ellipse(_)))
        .map(|e| e.id())
        .collect();
    assert_eq!(foot.len(), 2);
    fillet(&mut source, cup, &[(foot, 1.0)]).expect("the foot is rounded");
    let open: Vec<_> = source
        .body(cup)
        .faces()
        .filter(|f| {
            let normal = f.normal(f.inner_point());
            matches!(f.surface(), Surface::Plane(_))
                && !normal.is_same_direction_within(-Vec3::Z, 1.0, LINEAR_RESOLUTION)
        })
        .map(|f| f.id())
        .collect();
    assert_eq!(open.len(), 2);
    let sheet = source.delete_faces(&open)[0];
    let bands = |world: &World, body: BodyId| {
        let faces = world.body(body).faces();
        faces.filter(|f| matches!(f.surface(), Surface::Blend(_))).count()
    };
    assert_eq!(bands(&source, sheet), 2);
    // The area within the curve at the distance `d` inside the ellipse.
    let around = perimeter(axes);
    let within = |d: f64| PI * axes.0 * axes.1 - around * d + PI * d * d;
    for (front, behind) in [(0.0, 0.5), (0.0, 1.0), (0.0, 1.5), (0.5, 1.0), (0.5, 1.5)] {
        // What a cup of the outer radius `r`, grown by `grown`, holds up to its rim: over the round the section at the
        // height z lies r - √(r² - (r - z)²) inside that of the wall.
        let held = |r: f64, grown: f64| {
            let (first, second) = (r * r * (1.0 - PI / 4.0), r * r * r * (5.0 / 3.0 - PI / 2.0));
            within(-grown) * (height + grown) - (around + 2.0 * PI * grown) * first + PI * second
        };
        let expected = (held(1.0 + front, front) - held(f64::max(1.0 - behind, 0.0), -behind)) / 2.0;
        for reverse in [false, true] {
            let mut world = source.clone();
            let (f, b) = if reverse {
                let shell = world.body(sheet).shells().next().expect("a sheet").id();
                world.reverse_shell(shell);
                (behind, front)
            } else {
                (front, behind)
            };
            let solid = thickened(&mut world, sheet, f, b);
            let v = volume(&world, solid);
            assert!(
                (v - expected).abs() < 1e-4,
                "{front}, {behind}, {reverse}: {v} instead of {expected}"
            );
            assert_eq!(
                bands(&world, solid),
                if behind < 1.0 { 4 } else { 2 },
                "{front}, {behind}, {reverse}"
            );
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
fn a_line_between_two_sides_lies_on_that_over_the_coarser_edge() {
    // A square with one edge above the plane of its face, within its tolerance: the side over it stands beside the
    // lines at its ends, which the sides over its finer neighbours share. Whichever edge it is, the lines and their
    // vertices hold it.
    let off = 0.3 * MAX_LOCAL_TOL;
    for coarse in 0..4 {
        for (front, behind) in [(2.0, 0.0), (0.0, 2.0), (2.0, 1.0)] {
            let mut world = World::new();
            let sheet = square(&mut world);
            let edge = world.body(sheet).edges().nth(coarse).expect("four edges").id();
            let lifted = world
                .edge(edge)
                .curve()
                .transformed(&Transform::from_translation(Vec3::Z * off));
            let ends: Vec<_> = world.edge(edge).vertices().map(|v| v.id()).collect();
            world.edge_mut(edge).set_curve(lifted);
            world.edge_mut(edge).raise_tol(1.1 * off);
            for v in ends {
                world.vertex_mut(v).raise_tol(1.1 * off);
            }
            name_all(&mut world);
            assert_eq!(world.deep_check(Some(sheet)), vec![], "a sheet within its tolerances");
            let solid = thickened(&mut world, sheet, front, behind);
            assert_eq!(counts(&world, solid), (6, 12, 8), "{coarse}, {front}, {behind}");
        }
    }
}

#[test]
fn a_side_closes_at_the_images_of_a_vertex_that_lies_beside_its_edges() {
    // A patch of a cylinder of radius 5, an angle of 1 wide and 4 high. One of its vertices lies beside the ends of its
    // two edges, along the arc, by the whole of its tolerance. The distance d in front takes the gap to (1 + d / 5)
    // times that, more than the vertex had: the side over the edge along the axis stands in the plane through the end
    // of the arc, and the line between the images of the vertex leaves that plane by as much.
    const RADIUS: f64 = 5.0;
    const HEIGHT: f64 = 4.0;
    let off = 0.3 * MAX_LOCAL_TOL;
    let about = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, HEIGHT), (0.0, HEIGHT)].map(|(u, v)| Vec2::new(u, v));
    for corner in 0..corners.len() {
        for beside in [off, -off] {
            for (front, behind) in [(2.0, 0.0), (0.0, 2.0), (2.0, 1.0)] {
                let mut world = World::new();
                let sheet = world
                    .surface_sheet(
                        Surface::Cylinder(Cylinder::new(about, RADIUS)),
                        &[corners.to_vec()],
                        Facing::Outward,
                        name(Token::Face, 1),
                        name(Token::Body, 1),
                    )
                    .expect("corners apart");
                let vertex = world.body(sheet).vertices().nth(corner).expect("four vertices");
                let (vertex, at) = (vertex.id(), vertex.point());
                let around = Vec3::Z.cross(at).normalized().expect("off the axis");
                world.vertex_mut(vertex).set_point(at + around * beside);
                let deviation = world.vertex(vertex).deviation();
                assert!((deviation - off).abs() < 1e-9 * off, "{deviation}");
                world.vertex_mut(vertex).raise_tol(deviation);
                name_all(&mut world);
                assert_eq!(world.deep_check(Some(sheet)), vec![], "a sheet within its tolerances");
                let solid = thickened(&mut world, sheet, front, behind);
                assert_eq!(
                    counts(&world, solid),
                    (6, 12, 8),
                    "{corner}, {beside}, {front}, {behind}"
                );
                let (outer, inner) = (RADIUS + front, RADIUS - behind);
                let expected = (outer * outer - inner * inner) / 2.0 * HEIGHT;
                let volume = volume(&world, solid);
                // The end of the wall moves by no more than the gap over its face.
                let room = off * (1.0 + front / RADIUS) * (front + behind) * HEIGHT;
                assert!((volume - expected).abs() < room, "{volume} against {expected}");
            }
        }
    }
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
    // between the images of its vertices, and the drop thickens to its area times the thickness. Both sides are pieces
    // of the one extrusion of the rim, so they become one Face, which the line over the corner bounds at both ends.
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
    assert_eq!(counts(&world, solid), (3, 3, 2), "the caps and one side");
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
    let from = -20.0 + sqrt(300.0);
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

/// Whether a vertex of `body` lies at `point`.
fn has_vertex(world: &World, body: BodyId, point: Vec3) -> bool {
    world
        .body(body)
        .vertices()
        .any(|v| v.point().coincides(point, LINEAR_RESOLUTION))
}

#[test]
fn an_edge_between_faces_that_part_ends_in_the_plane_across_it_and_no_curved_rim_runs_on() {
    // The arcs leave the fold at a right angle and turn away from the plane across it, so no arc run on beyond its end
    // would stay in the wall. Over the fold of length 10 the two skins go on to meet in the edge above it, which is as
    // long as the fold: the wall there is a prism over a square with the thickness for its side, and at the origin the
    // square is a face of its own in the plane y = 0, for a small thickness and for one of a seventh of the radius.
    for thickness in [0.5, 3.0] {
        let mut world = World::new();
        let folded = folded_with_arcs(&mut world);
        let area = world.body(folded).area(1e-9).expect("converges");
        let solid = thickened(&mut world, folded, thickness, 0.0);
        let expected = area * thickness + 10.0 * thickness * thickness;
        let v = volume(&world, solid);
        assert!((v - expected).abs() < 1e-6 * expected, "{v} against {expected}");
        // Per face of the sheet its two faces, a side per edge of the rim, two of them one in the plane y = 10, and the
        // square.
        assert_eq!(world.body(solid).faces().count(), 4 + 5 + 1);
        for corner in [
            Vec3::ZERO,
            Vec3::new(thickness, 0.0, 0.0),
            Vec3::new(thickness, 0.0, thickness),
            Vec3::new(0.0, 0.0, thickness),
        ] {
            assert!(has_vertex(&world, solid, corner), "{corner:?} by {thickness}");
        }
    }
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

/// Whether every edge of `face` starts in the plane y = `at`.
fn lies_in_y(face: FaceRef<'_>, at: f64) -> bool {
    face.lanes()
        .filter_map(|lane| lane.start_vertex())
        .all(|v| (v.point().y - at).abs() < LINEAR_RESOLUTION)
}

/// Two flat faces along a fold at x = 20, z = 0, facing +z and +x, whose rims meet the fold obliquely at (20, 20, 0):
/// (0,0) (20,0) (20,20) (0,10) in z = 0, of the area 300, and (20,0,0) (20,0,−15) (20,24,−15) (20,20,0) in x = 20, of
/// the area 330.
fn fold_with_oblique_rims(world: &mut World) -> BodyId {
    let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let wall = Frame::new(Vec3::new(20.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let first = flat(world, ground, &[(0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 10.0)], 1);
    let second = flat(world, wall, &[(0.0, 0.0), (0.0, -15.0), (24.0, -15.0), (20.0, 0.0)], 2);
    world
        .knit(&[first, second], false, None)
        .expect("the faces share the fold")
        .body
}

#[test]
fn an_edge_between_faces_that_part_at_oblique_rims_is_as_long_as_the_edge_below() {
    // By 2 to the convex side: the plates of both faces and over the fold, 20 long, a prism over the square of side 2.
    // At (20, 20, 0) the square closes it in y = 20, though the one rim runs back from there and the other ahead; at
    // the other end both rims lie in the plane y = 0 across the fold, and their sides are one face there.
    let mut world = World::new();
    let folded = fold_with_oblique_rims(&mut world);
    let solid = thickened(&mut world, folded, 2.0, 0.0);
    let v = volume(&world, solid);
    assert!((v - 1340.0).abs() < 1e-6, "{v}");
    assert_eq!(counts(&world, solid), (10, 22, 14));
    for corner in [
        Vec3::new(20.0, 20.0, 0.0),
        Vec3::new(20.0, 20.0, 2.0),
        Vec3::new(22.0, 20.0, 2.0),
        Vec3::new(22.0, 20.0, 0.0),
        Vec3::new(22.0, 0.0, 2.0),
    ] {
        assert!(has_vertex(&world, solid, corner), "{corner:?}");
    }
    assert!(
        !has_vertex(&world, solid, Vec3::new(20.0, 0.0, 2.0)),
        "the rims at y = 0 run through"
    );
    // The square faces out of the wall.
    let square = world
        .body(solid)
        .faces()
        .find(|&face| lies_in_y(face, 20.0))
        .expect("the mitre");
    assert!(square.normal(Vec2::ZERO).coincides(Vec3::Y, 1e-12));
}

/// Two flat faces along a fold at x = 10, z = 0 from y = 0 to 10, facing +z and +x: the ground (0,0) (10,0) (10,10)
/// (0,10 + ground) of the area 100 + 5 `ground`, and upright (10,0,0) (10,0,−8) (10,10 + wall,−8) (10,10,0) of the area
/// 80 + 4 `wall`. At (10, 10, 0) the rim of either leaves the plane y = 10 by what is given for it.
fn fold_whose_rims_part(world: &mut World, ground: f64, wall: f64) -> BodyId {
    let level = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let upright = Frame::new(Vec3::new(10.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let first = flat(
        world,
        level,
        &[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0 + ground)],
        1,
    );
    let second = flat(
        world,
        upright,
        &[(0.0, 0.0), (0.0, -8.0), (10.0 + wall, -8.0), (10.0, 0.0)],
        2,
    );
    world
        .knit(&[first, second], false, None)
        .expect("the faces share the fold")
        .body
}

#[test]
fn a_face_that_goes_on_beyond_its_neighbour_is_cut_in_the_plane_across_their_edge() {
    // By 1 to the concave side the plates of both faces overlap in the square bar of 10 along the fold. The upright
    // face ends in the plane y = 10, the ground goes on beyond it: the skin of the ground ends there at x = 9 up to
    // y = 10 and goes on beyond at the full width. The side at y = 10 ends at the line where that skin begins, and the
    // rim of the upright face is divided there: up to it that rim bounds the side of the ground.
    let mut world = World::new();
    let folded = fold_whose_rims_part(&mut world, 4.0, 0.0);
    let solid = thickened(&mut world, folded, 0.0, 1.0);
    let v = volume(&world, solid);
    assert!((v - (120.0 + 80.0 - 10.0)).abs() < 1e-6, "{v}");
    assert_eq!(counts(&world, solid), (9, 20, 13));
    for corner in [
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(10.0, 10.0, -1.0),
        Vec3::new(9.0, 10.0, -1.0),
        Vec3::new(0.0, 14.0, -1.0),
    ] {
        assert!(has_vertex(&world, solid, corner), "{corner:?}");
    }
    assert!(!has_vertex(&world, solid, Vec3::new(9.0, 10.0, 0.0)));

    // The same from the other face: the ground ends in the plane, the upright face goes on.
    let mut world = World::new();
    let folded = fold_whose_rims_part(&mut world, 0.0, 4.0);
    let solid = thickened(&mut world, folded, 0.0, 1.0);
    let v = volume(&world, solid);
    assert!((v - (100.0 + 96.0 - 10.0)).abs() < 1e-6, "{v}");
    assert_eq!(counts(&world, solid), (9, 20, 13));
    assert!(has_vertex(&world, solid, Vec3::new(9.0, 10.0, 0.0)));
    assert!(has_vertex(&world, solid, Vec3::new(9.0, 10.0, -1.0)));

    // To both sides: the bar of 1 × 1 over the fold in front as well, and one line through the vertex between the two.
    let mut world = World::new();
    let folded = fold_whose_rims_part(&mut world, 4.0, 0.0);
    let solid = thickened(&mut world, folded, 1.0, 1.0);
    let v = volume(&world, solid);
    assert!((v - (2.0 * (120.0 + 80.0) + 10.0 - 10.0)).abs() < 1e-6, "{v}");
    assert_eq!(counts(&world, solid), (9, 21, 14));
    assert!(!has_vertex(&world, solid, Vec3::new(10.0, 10.0, 0.0)));
    for corner in [
        Vec3::new(10.0, 10.0, 1.0),
        Vec3::new(11.0, 10.0, 1.0),
        Vec3::new(10.0, 10.0, -1.0),
        Vec3::new(9.0, 10.0, -1.0),
    ] {
        assert!(has_vertex(&world, solid, corner), "{corner:?}");
    }
}

#[test]
fn a_wall_goes_on_beyond_a_smooth_edge_in_the_plane_across_the_fold() {
    // The ground goes on beyond the plane y = 10 across an edge in that plane, as one face more in its own plane or in
    // a quarter of a cylinder of radius 3 downwards: the wall is the same as over an undivided ground, and beside the
    // round a quarter of a ring from 2 to 3 behind, from 3 to 4 in front. The fold in front takes a bar of 1 × 1 × 10
    // more, the one behind holds one twice.
    for (front, behind) in [(0.0, 1.0), (1.0, 0.0), (1.0, 1.0)] {
        let bars = 10.0 * (front - behind);
        let mut world = World::new();
        let fold = fold_with_a_divided_ground(&mut world, 10.0);
        let solid = thickened(&mut world, fold, front, behind);
        let expected = 200.0 * (front + behind) + bars;
        let v = volume(&world, solid);
        assert!(
            (v - expected).abs() < 1e-6,
            "{front}, {behind}: {v} instead of {expected}"
        );
        for at_start in [false, true] {
            let mut world = World::new();
            let fold = fold_into_a_round(&mut world, at_start);
            let solid = thickened(&mut world, fold, front, behind);
            let ring = PI / 4.0 * 10.0 * (front * (16.0 - 9.0) + behind * (9.0 - 4.0));
            let expected = 180.0 * (front + behind) + bars + ring;
            let v = volume(&world, solid);
            assert!(
                (v - expected).abs() < 1e-6,
                "{at_start}, {front}, {behind}: {v} instead of {expected}"
            );
        }
    }
}

/// The fold of [`fold_whose_rims_part`] with a round of the radius 2 between its faces, a quarter of a cylinder about
/// the line x = 8, z = −2 from y = 0 to 10: the ground (0,0) (8,0) (8,10) (0,10 + `ground`) of the area 80 + 4
/// `ground`, and upright (10,0,−2) (10,0,−8) (10,10 + `wall`,−8) (10,10,−2) of the area 60 + 3 `wall`.
fn round_whose_rims_part(world: &mut World, ground: f64, wall: f64) -> BodyId {
    let level = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let upright = Frame::new(Vec3::new(10.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let around = Frame::new(Vec3::new(8.0, 0.0, -2.0), Vec3::Y, Vec3::Z).expect("not parallel");
    let ends = [(0.0, 0.0), (8.0, 0.0), (8.0, 10.0), (0.0, 10.0 + ground)];
    let first = flat(world, level, &ends, 1);
    let ends = [(0.0, -2.0), (0.0, -8.0), (10.0 + wall, -8.0), (10.0, -2.0)];
    let second = flat(world, upright, &ends, 2);
    // From straight up (u = 0) to +x.
    let quarter = [(0.0, 0.0), (FRAC_PI_2, 0.0), (FRAC_PI_2, 10.0), (0.0, 10.0)].map(|(u, v)| Vec2::new(u, v));
    let round = world
        .surface_sheet(
            Surface::Cylinder(Cylinder::new(around, 2.0)),
            &[quarter.to_vec()],
            Facing::Outward,
            name(Token::Face, 3),
            name(Token::Body, 3),
        )
        .expect("corners apart");
    world
        .knit(&[first, round, second], false, None)
        .expect("the faces share the ends of the round")
        .body
}

#[test]
fn a_rim_that_bends_over_the_mitre_farther_on_is_refused_with_the_two_sides_that_cut() {
    // The wall over the fold ends at (10, 10, 0) in the plane y = 10, in the square from there to (11, 10, 1). The rim
    // of the ground leaves that corner away from the wall. Where it comes back to y = 10 at x = 11.5, the wall is the
    // ground, 1 thick, the wall below the fold and the square prism along the fold, whose end in y = 10 is one Face
    // with the side over the rim of the wall below the fold; at x = 10.8 the side over the rim of the ground cuts the
    // square.
    let mut world = World::new();
    let fold = fold_with_rim(&mut world, bent_back_at(11.5));
    let given = area(&world, fold);
    let body = thickened(&mut world, fold, 1.0, 0.0);
    assert_eq!(counts(&world, body), (11, 26, 17));
    assert!((volume(&world, body) - (given + 10.0)).abs() < 1e-6);

    let mut world = World::new();
    let fold = fold_with_rim(&mut world, bent_back_at(10.8));
    name_all(&mut world);
    let failed = world.thicken(fold, 1.0, 0.0, cell);
    assert!(
        matches!(failed, Err(ThickenError::Skin(SkinError::Crosses(..)))),
        "{failed:?}"
    );
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
}

#[test]
fn a_wall_beyond_the_centres_of_a_round_ends_as_one_at_a_sharp_edge() {
    // By 3 to the side of the centres, 1 beyond them. The upright face ends in the plane y = 10, the ground goes on
    // beyond it. Beyond the centres the plates of both overlap in the bar of 1 × 1 along the 10 of the round. The skin
    // of the ground ends at x = 7 up to y = 10 and goes on beyond at the full width.
    let whole = |ground: f64, wall: f64| 3.0 * (80.0 + 4.0 * ground + 60.0 + 3.0 * wall) + PI * 10.0 - 10.0;
    for (ground, wall) in [(0.0, 0.0), (4.0, 0.0), (0.0, 4.0)] {
        for (front, behind) in [(0.0, 3.0), (1.0, 3.0)] {
            let mut world = World::new();
            let sheet = round_whose_rims_part(&mut world, ground, wall);
            let solid = thickened(&mut world, sheet, front, behind);
            // In front the round grows to a quarter of a cylinder of the radius 3.
            let before = front * (80.0 + 4.0 * ground + 60.0 + 3.0 * wall) + PI * (9.0 - 4.0) / 4.0 * 10.0 * front;
            let v = volume(&world, solid);
            assert!(
                (v - whole(ground, wall) - before).abs() < 1e-6,
                "{ground}, {wall}, {front}: {v}"
            );
        }
    }
    // Both go on beyond the plane by slopes of their own, 1 / 2 and 1 / 3: the plates share more of the bar, by
    // b / 2 - b² / (6 · a) for the smaller slope b.
    let mut world = World::new();
    let sheet = round_whose_rims_part(&mut world, 4.0, 2.0);
    let solid = thickened(&mut world, sheet, 0.0, 3.0);
    let more = 1.0 / 6.0 - 1.0 / 27.0;
    let v = volume(&world, solid);
    assert!((v - (whole(4.0, 2.0) - more)).abs() < 1e-6, "{v}");
    // Where both rims run back over the round by one slope, the end is refused, at a vertex of the round.
    let mut world = World::new();
    let sheet = round_whose_rims_part(&mut world, -4.0, -3.0);
    name_all(&mut world);
    let failed = world.thicken(sheet, 0.0, 3.0, cell);
    let Err(ThickenError::Skin(SkinError::OverlapsAtRim(vertex))) = failed else {
        panic!("both rims lean: {failed:?}");
    };
    let at = world.vertex(vertex).point();
    let ends = [Vec3::new(8.0, 10.0, 0.0), Vec3::new(10.0, 10.0, -2.0)];
    assert!(ends.iter().any(|end| at.coincides(*end, LINEAR_RESOLUTION)), "{at:?}");
}

/// Two flat faces along a fold at x = 0, z = 0 from y = 0 to 10: the ground (0,0) (0,10) (−10,14) (−10,0) in z = 0,
/// facing +z, and a face down from the fold to the line x = −`out`, z = −`down` between the planes y = 0 and y = 10,
/// facing away from what lies below the ground.
fn fold_at_an_angle(world: &mut World, out: f64, down: f64) -> BodyId {
    let level = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let along = Vec3::new(-out, 0.0, -down);
    let slope = Frame::new(Vec3::ZERO, along.cross(Vec3::Y), Vec3::Y).expect("not parallel");
    let length = along.length();
    let first = flat(world, level, &[(0.0, 0.0), (0.0, 10.0), (-10.0, 14.0), (-10.0, 0.0)], 1);
    let ends = [(0.0, 0.0), (0.0, -length), (10.0, -length), (10.0, 0.0)];
    let second = flat(world, slope, &ends, 2);
    world
        .knit(&[first, second], false, None)
        .expect("the faces share the fold")
        .body
}

#[test]
fn the_normal_beside_a_cut_has_to_leave_the_edge_into_the_side() {
    // The ground goes on beyond the plane y = 10, the other face ends in it. At an obtuse angle between them the normal
    // of the ground at (0, 10, 0) lies inside the side at y = 10; at an acute angle it lies on the other side of the
    // face, where the wall over the ground passes it.
    for (out, down, builds) in [(-5.0, 8.0, true), (5.0, 8.0, false)] {
        let mut world = World::new();
        let folded = fold_at_an_angle(&mut world, out, down);
        name_all(&mut world);
        let result = world.thicken(folded, 0.0, 1.0, cell);
        if builds {
            assert!(result.is_ok(), "{out}: {result:?}");
        } else {
            assert!(
                matches!(result, Err(ThickenError::Skin(SkinError::OverlapsAtRim(_)))),
                "{out}: {result:?}"
            );
        }
    }
}

#[test]
fn rims_that_leave_the_fold_alike_close_the_wall_in_one_line() {
    // Both rims leave the plane y = 10 by the same slope of 0.4: their sides meet in the line from (10, 10, 0) to
    // (9, 10.4, −1). The plates overlap where both faces lie over the point: 10 + 0.4 · min(u, w) over the unit square.
    let mut world = World::new();
    let folded = fold_whose_rims_part(&mut world, 4.0, 3.2);
    let solid = thickened(&mut world, folded, 0.0, 1.0);
    let v = volume(&world, solid);
    assert!((v - (120.0 + 92.8 - 10.0 - 0.4 / 3.0)).abs() < 1e-6, "{v}");
    assert_eq!(counts(&world, solid), (9, 19, 12));
    assert!(has_vertex(&world, solid, Vec3::new(9.0, 10.4, -1.0)));
}

/// Thickens the sheet `sheet` by 1 behind it, or, where `turned`, by 1 in front of it turned around: the same wall.
fn thickened_behind(world: &mut World, sheet: BodyId, turned: bool) -> BodyId {
    if !turned {
        return thickened(world, sheet, 0.0, 1.0);
    }
    let shell = world.body(sheet).shells().next().expect("a sheet").id();
    world.reverse_shell(shell);
    thickened(world, sheet, 1.0, 0.0)
}

#[test]
fn a_wall_that_ends_before_its_neighbour_beside_a_side_that_leans_leaves_the_other_free() {
    // The plates of 1 below the ground and behind the upright face, each up to the side over its own rim. With the
    // distances u and w from the fold in either plate they share, over the unit square, what lies before
    // y = 10 + min(a · u, b · w), with the slopes a = ground / 10 and b = wall / 8 of the rims. The skin of the plate
    // that goes on is cut from A, the end of the new edge.
    let at = Vec3::new;
    let over_the_edge = (10, 22, 14);
    let in_the_stem = (9, 20, 13);
    let with_a_flap = (13, 28, 17);
    let cases = [
        // The ground runs back and ends first: the upright plate stands free up to (9, 10, 0), over the fold.
        (
            (-4.0, 0.0),
            -0.2,
            over_the_edge,
            [at(9.0, 9.6, -1.0), at(9.0, 9.6, 0.0), at(9.0, 10.0, 0.0)],
        ),
        (
            (-4.0, 3.0),
            -0.2,
            over_the_edge,
            [at(9.0, 9.6, -1.0), at(9.0, 9.6, 0.0), at(9.0, 10.0, 0.0)],
        ),
        // The upright face runs back and ends first.
        (
            (0.0, -4.0),
            -0.25,
            over_the_edge,
            [at(9.0, 9.5, -1.0), at(10.0, 9.5, -1.0), at(10.0, 10.0, -1.0)],
        ),
        (
            (3.0, -4.0),
            -0.25,
            over_the_edge,
            [at(9.0, 9.5, -1.0), at(10.0, 9.5, -1.0), at(10.0, 10.0, -1.0)],
        ),
        // Both run on, the upright face by less, then the ground: the two sides meet in the line from the vertex.
        // The part shared is b / 2 - b² / (6 · a) for the smaller slope b.
        (
            (4.0, 1.0),
            0.125 / 2.0 - 0.125 * 0.125 / (6.0 * 0.4),
            in_the_stem,
            [
                at(9.0, 10.125, -1.0),
                at(10.0 - 0.3125, 10.125, -1.0),
                at(10.0, 10.0, 0.0),
            ],
        ),
        (
            (1.0, 3.0),
            0.1 / 2.0 - 0.1 * 0.1 / (6.0 * 0.375),
            in_the_stem,
            [at(9.0, 10.1, -1.0), at(9.0, 10.1, -0.1 / 0.375), at(10.0, 10.0, 0.0)],
        ),
        // Both run back, the ground by more, then the upright face: a wedge of the plate that ends first stands free
        // too. They share less by a / 2 + b² / (6 · a) for the larger slope a.
        (
            (-4.0, -1.0),
            -(0.4 / 2.0 + 0.125 * 0.125 / (6.0 * 0.4)),
            with_a_flap,
            [
                at(9.0, 9.6, -1.0),
                at(10.0, 9.875, -1.0),
                at(10.0 - 0.3125, 9.875, -1.0),
            ],
        ),
        (
            (-1.0, -4.0),
            -(0.5 / 2.0 + 0.1 * 0.1 / (6.0 * 0.5)),
            with_a_flap,
            [at(9.0, 9.5, -1.0), at(9.0, 9.9, 0.0), at(9.0, 9.9, -0.2)],
        ),
    ];
    for ((ground, wall), shared, cells, corners) in cases {
        let plates = 100.0 + 5.0 * ground + 80.0 + 4.0 * wall;
        for turned in [false, true] {
            let case = format!("{ground}, {wall}, {turned}");
            let mut world = World::new();
            let folded = fold_whose_rims_part(&mut world, ground, wall);
            let solid = thickened_behind(&mut world, folded, turned);
            let v = volume(&world, solid);
            assert!((v - (plates - 10.0 - shared)).abs() < 1e-6, "{case}: {v}");
            assert_eq!(counts(&world, solid), cells, "{case}");
            for corner in corners {
                assert!(has_vertex(&world, solid, corner), "{case}: {corner:?}");
            }
            // The skins lie by the thickness behind the faces.
            for (out, from) in [(-Vec3::Z, 0.0), (-Vec3::X, 10.0)] {
                let behind: Vec<f64> = world
                    .body(solid)
                    .faces()
                    .filter(|face| face.normal(face.inner_point()).coincides(out, 1e-9))
                    .map(|face| {
                        let uv = face.inner_point();
                        face.surface().eval(uv.x, uv.y).dot(-out)
                    })
                    .collect();
                assert!(
                    behind.iter().any(|place| near(*place, from - 1.0)),
                    "{case}: {behind:?}"
                );
            }
        }
    }
}

#[test]
fn a_wall_that_ends_free_is_refused_where_both_rims_lean_back_or_beside_a_second_wall() {
    // Both rims run back over the fold by one slope: a part of each plate stands free of the other, and the two parts
    // meet in the end of the new edge.
    let v = Vec3::new(10.0, 10.0, 0.0);
    let at_the_vertex = |world: &World, vertex: VertexId| world.vertex(vertex).point().coincides(v, LINEAR_RESOLUTION);
    for (ground, wall) in [(-4.0, -3.2), (-1.0, -0.8)] {
        let mut world = World::new();
        let folded = fold_whose_rims_part(&mut world, ground, wall);
        name_all(&mut world);
        let bodies = world.bodies().iter().count();
        for (front, behind) in [(0.0, 1.0), (1.0, 1.0)] {
            let failed = world.thicken(folded, front, behind, cell);
            let Err(ThickenError::Skin(SkinError::OverlapsAtRim(vertex))) = failed else {
                panic!("{ground}, {wall}: {failed:?}");
            };
            assert!(at_the_vertex(&world, vertex));
        }
        assert_eq!(world.bodies().iter().count(), bodies);
        // To the convex side the same faces part, and the wall ends in the mitre.
        let solid = thickened(&mut world, folded, 1.0, 0.0);
        let whole = 100.0 + 5.0 * ground + 80.0 + 4.0 * wall + 10.0;
        assert!((volume(&world, solid) - whole).abs() < 1e-6, "{ground}, {wall}");
    }
    // One wall that ends free, and the mitre of the wall on the other side.
    for (ground, wall) in [(-4.0, 0.0), (0.0, -4.0), (-4.0, 3.0), (4.0, 1.0), (-4.0, -1.0)] {
        let mut world = World::new();
        let folded = fold_whose_rims_part(&mut world, ground, wall);
        name_all(&mut world);
        let failed = world.thicken(folded, 1.0, 1.0, cell);
        let Err(ThickenError::Skin(SkinError::VertexSplits(vertex))) = failed else {
            panic!("{ground}, {wall}: {failed:?}");
        };
        assert!(at_the_vertex(&world, vertex));
    }
}

#[test]
fn a_floor_that_ends_before_the_round_wall_on_it_leaves_the_wall_free() {
    // The floor ends at y = -5, the wall of the radius 5 to 6 goes on below it to (0, -6). The floor, 100 less a
    // quarter of the disc of radius 5, and the quarter of a ring 10 high share a height of 1 over the part of the ring
    // in front of y = -5; behind it lies half a segment of the disc of radius 6.
    let mut world = World::new();
    let sheet = crate::skin_tests::floor_with_a_round_wall(&mut world);
    let solid = thickened(&mut world, sheet, 1.0, 0.0);
    let behind = (36.0 * acos(5.0 / 6.0) - 5.0 * sqrt(11.0)) / 2.0;
    let ring = PI * 11.0 / 4.0;
    let whole = 100.0 - PI * 25.0 / 4.0 + 10.0 * ring - (ring - behind);
    let v = volume(&world, solid);
    assert!((v - whole).abs() < 400.0 * LINEAR_RESOLUTION, "{v} for {whole}");
    for corner in [
        Vec3::new(sqrt(11.0), -5.0, 1.0),
        Vec3::new(sqrt(11.0), -5.0, 0.0),
        Vec3::new(0.0, -6.0, 0.0),
    ] {
        assert!(has_vertex(&world, solid, corner), "{corner:?}");
    }
}

#[test]
fn a_side_in_the_plane_across_the_edge_takes_the_mitre_into_its_face() {
    // The fold of two faces at a right angle along y from 0 to 10: the ground is a square, whose rim at y = 10 lies in
    // the plane across the fold; the upright face goes on to y = 14 at its foot. By 1 to the convex side the face of
    // the side over the straight rim holds the square over the end of the fold as well: a rectangle 11 long and 1 high.
    let mut world = World::new();
    let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let wall = Frame::new(Vec3::new(10.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let first = flat(
        &mut world,
        ground,
        &[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)],
        1,
    );
    let second = flat(
        &mut world,
        wall,
        &[(0.0, 0.0), (0.0, -8.0), (14.0, -8.0), (10.0, 0.0)],
        2,
    );
    for order in [[first, second], [second, first]] {
        let mut world = world.clone();
        let folded = world.knit(&order, false, None).expect("the faces share the fold").body;
        let solid = thickened(&mut world, folded, 1.0, 0.0);
        let v = volume(&world, solid);
        assert!((v - (100.0 + 8.0 * 12.0 + 10.0)).abs() < 1e-6, "{v}");
        assert_eq!(world.body(solid).faces().count(), 4 + 5, "the sides at y = 0 are one");
        let side = world
            .body(solid)
            .faces()
            .find(|&face| lies_in_y(face, 10.0))
            .expect("the side at y = 10");
        assert!((side.area().expect("converges") - 11.0).abs() < 1e-6);
        assert!(
            !has_vertex(&world, solid, Vec3::new(10.0, 10.0, 1.0)),
            "the image of its rim runs through"
        );
    }
}

#[test]
fn a_wall_at_a_slot_across_a_bend_is_built_behind_it_and_not_in_front() {
    // A wall in x = 0 facing +x, from z = 0 to 20, whose rim turns back at (0, 0, 8): below z = 8 it ends at y = 0,
    // above it runs on to y = -10. From y = 0 a second wall runs away from it behind, below z = 8, facing -y.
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
    // Behind by d the plates overlap in the bar of d × d × 8 along the bend. The second wall ends in z = 8, the first
    // goes on above it: from the bar on, its side over the rim at z = 8 faces down for y < 0, and the side of the
    // second wall faces up for x < -d. The two touch at (-d, 0, 8), where the rim of the second wall is divided. The
    // sides at z = 0 are one face.
    for d in [0.04, 0.4, 2.0] {
        let mut world = World::new();
        let folded = sheet_of(&mut world);
        let solid = thickened(&mut world, folded, 0.0, d);
        let expected = (320.0 + 80.0) * d - 8.0 * d * d;
        let v = volume(&world, solid);
        assert!((v - expected).abs() < 1e-6, "{d}: {v} instead of {expected}");
        assert_eq!(world.body(solid).faces().count(), 4 + 5 + 3 - 1);
        for (x, y) in [(0.0, 0.0), (-d, 0.0), (-d, d)] {
            assert!(has_vertex(&world, solid, Vec3::new(x, y, 8.0)), "{d}: ({x}, {y})");
        }
    }
    // In front the square over the bend between (0, 0), (d, 0), (d, -d) and (0, -d) in z = 8 ends the wall over the
    // bend, and the side of the first wall above it stands on it, facing the other way.
    let mut world = World::new();
    let folded = sheet_of(&mut world);
    name_all(&mut world);
    let failed = world.thicken(folded, 0.4, 0.0, cell).err();
    assert!(
        matches!(
            failed,
            Some(ThickenError::Skin(SkinError::Crosses(SkinFace::Step(a), SkinFace::Step(b)))) if a != b
        ),
        "{failed:?}"
    );
    assert_eq!(world.body(folded).kind(), BodyKind::Sheet, "the sheet stays as it was");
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

#[test]
fn a_wall_over_a_crease_without_a_side_closes_beside_its_shared_vertices() {
    // Walls that turn by 3·10⁻⁴ about a crease that leans: over 2 the images of its ends part by 6·10⁻⁴, across the
    // sides at the top and at the bottom, and each vertex holds both from their middle. The lines from the ends of the
    // crease to these vertices lie off either side by up to half of that, within what the vertices are known to.
    let (angle, lean, thickness) = (3e-4, 0.5, 2.0);
    for angle in [angle, -angle] {
        let mut world = World::new();
        let sheet = leaning_walls(&mut world, angle, lean);
        let expected = area(&world, sheet) * thickness;
        let solid = thickened(&mut world, sheet, thickness, 0.0);
        assert_eq!(world.deep_check(Some(solid)), vec![], "{angle}");
        // Between the images the wall lacks or has twice a wedge of the angle over the thickness: 30 · 3·10⁻⁴ · 2² / 2.
        let volume = volume(&world, solid);
        assert!((volume - expected).abs() < 0.03, "{angle}: {volume} for {expected}");
    }
}

/// The width and the length of either face of [`ground_and_patch`].
const SIDE: f64 = 10.0;

/// Two faces that face up along a fold at x = 0, z = 0 from y = 0 to [`SIDE`]: the square ground to x = −[`SIDE`], and
/// to x = [`SIDE`] the patch z = x · (a + b · y) that rises there to `rise` at y = 0 and at y = [`SIDE`]. Along the
/// fold the tangent of the angle between the two is a + b · y.
pub(crate) fn ground_and_patch(world: &mut World, rise: [f64; 2]) -> BodyId {
    let level = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let ground = flat(world, level, &[(-SIDE, 0.0), (0.0, 0.0), (0.0, SIDE), (-SIDE, SIDE)], 1);
    let linear = std::sync::Arc::new(KnotVector::new(1, vec![0.0, 0.0, SIDE, SIDE], false).expect("valid knots"));
    let points = vec![
        Vec3::ZERO,
        Vec3::new(0.0, SIDE, 0.0),
        Vec3::new(SIDE, 0.0, rise[0]),
        Vec3::new(SIDE, SIDE, rise[1]),
    ];
    let patch = NurbsSurface::new(linear.clone(), linear, points, Vec::new()).expect("regular");
    let corners = [(0.0, 0.0), (SIDE, 0.0), (SIDE, SIDE), (0.0, SIDE)].map(|(u, v)| Vec2::new(u, v));
    let patch = world
        .surface_sheet(
            Surface::Nurbs(std::sync::Arc::new(patch)),
            &[corners.to_vec()],
            Facing::Outward,
            name(Token::Face, 2),
            name(Token::Body, 2),
        )
        .expect("corners apart");
    world.knit(&[ground, patch], false, None).expect("the fold").body
}

/// The volume of the wall of the thickness `d` over [`ground_and_patch`] with the same `rise`, in front of it for a
/// positive `side` and behind it for a negative one: over a face d · ∫ (1 − H · d + K · d² / 3) dA with its mean and
/// its Gaussian curvature towards that side, less, or behind plus, what the two walls share over the fold where the
/// patch rises, d² · tan(θ / 2) per length at the angle θ. By the rule of the midpoint, whose error is of the second
/// order.
fn wall_over_ground_and_patch(rise: [f64; 2], d: f64, side: f64) -> f64 {
    let (a, b) = (rise[0] / SIDE, (rise[1] - rise[0]) / (SIDE * SIDE));
    let parts = 400;
    let step = SIDE / f64::from(parts);
    let mut volume = SIDE * SIDE * d;
    for j in 0..parts {
        let slope = a + b * (f64::from(j) + 0.5) * step;
        volume -= side * d * d * tan(atan(slope) / 2.0) * step;
        for i in 0..parts {
            let x = (f64::from(i) + 0.5) * step;
            // z_x = a + b y, z_y = b x, z_xy = b: with w² = 1 + z_x² + z_y² and dA = w dx dy, 2 H = −2 z_x z_y b / w³
            // and K = −b² / w⁴.
            let w2 = 1.0 + slope * slope + b * b * x * x;
            let w = sqrt(w2);
            let mean = -slope * b * x * b / (w2 * w);
            let gauss = -b * b / (w2 * w2);
            volume += d * (1.0 - side * mean * d + gauss * d * d / 3.0) * w * step * step;
        }
    }
    volume
}

/// How far the volume of a wall over [`ground_and_patch`] may lie from the one computed: its two skins, of 200 mm²
/// each, lie within the linear resolution of where they should, and a vertex that holds two images moves the end of an
/// edge by up to the largest local tolerance, which cuts a sliver of a thousandth of a cubic millimetre at most.
const WALL_VOLUME: f64 = 400.0 * LINEAR_RESOLUTION;

#[test]
fn two_faces_at_a_small_constant_angle_thicken_to_either_side() {
    // 0.4° and 0.01°, either way, and none at all: from an angle at which the skins part at the fold by more than a
    // vertex holds to one at which they do not part at all.
    for degrees in [0.4, 0.01, 0.0, -0.01, -0.4] {
        let rise = [SIDE * tan_degrees(degrees).expect("far from a right angle"); 2];
        for d in [0.2, 1.0, 5.0] {
            for (front, behind, side) in [(d, 0.0, 1.0), (0.0, d, -1.0)] {
                let mut world = World::new();
                let sheet = ground_and_patch(&mut world, rise);
                let solid = thickened(&mut world, sheet, front, behind);
                let (found, expected) = (volume(&world, solid), wall_over_ground_and_patch(rise, d, side));
                assert!(
                    (found - expected).abs() < WALL_VOLUME,
                    "{degrees}° by {d} to {side}: {found} for {expected}"
                );
            }
        }
    }
}

#[test]
fn two_faces_whose_angle_passes_zero_along_their_edge_thicken_to_either_side() {
    // From −0.0005 rad to 0.0005 rad, once in the middle of the edge and once near an end of it.
    for rise in [[-0.005, 0.005], [-0.001, 0.005]] {
        for d in [0.2, 1.0, 2.0] {
            for (front, behind, side) in [(d, 0.0, 1.0), (0.0, d, -1.0)] {
                let mut world = World::new();
                let sheet = ground_and_patch(&mut world, rise);
                let solid = thickened(&mut world, sheet, front, behind);
                let (found, expected) = (volume(&world, solid), wall_over_ground_and_patch(rise, d, side));
                assert!(
                    (found - expected).abs() < WALL_VOLUME,
                    "{rise:?} by {d} to {side}: {found} for {expected}"
                );
            }
        }
    }
}

#[test]
fn two_faces_whose_angle_opens_from_nearly_none_along_their_edge_thicken_where_they_part() {
    // From 0.012 rad to 0.8 rad: the crossing is determined all along. Behind the sheet the walls part at both ends.
    let rise = [0.12, 10.0];
    for d in [0.2, 1.0] {
        let mut world = World::new();
        let sheet = ground_and_patch(&mut world, rise);
        let solid = thickened(&mut world, sheet, 0.0, d);
        let (found, expected) = (volume(&world, solid), wall_over_ground_and_patch(rise, d, -1.0));
        assert!((found - expected).abs() < WALL_VOLUME, "by {d}: {found} for {expected}");
    }
}

/// An upright face x = 0 from z = 3 to 13 that faces to +x, and on its lower edge a round of the radius 5 about the
/// line x = 4, z = 0 that faces away from it, from there over its top to (9, 0); both from y = 0 to 10.
fn plane_on_a_round(world: &mut World) -> BodyId {
    let upright = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
    let plane = flat(world, upright, &[(0.0, 3.0), (10.0, 3.0), (10.0, 13.0), (0.0, 13.0)], 1);
    // From straight up (u = 0) to +x.
    let around = Frame::new(Vec3::new(4.0, 0.0, 0.0), Vec3::Y, Vec3::Z).expect("not parallel");
    let start = -asin(4.0 / 5.0);
    let arc = [(start, 0.0), (FRAC_PI_2, 0.0), (FRAC_PI_2, 10.0), (start, 10.0)].map(|(u, v)| Vec2::new(u, v));
    let round = world
        .surface_sheet(
            Surface::Cylinder(Cylinder::new(around, 5.0)),
            &[arc.to_vec()],
            Facing::Outward,
            name(Token::Face, 2),
            name(Token::Body, 2),
        )
        .expect("corners apart");
    let sheet = world
        .knit(&[plane, round], false, None)
        .expect("they share an edge")
        .body;
    name_all(world);
    sheet
}

#[test]
fn an_edge_whose_offsets_part_is_refused_with_its_place_and_angle() {
    // Behind, the plane moves to x = -d and the round shrinks to 5 - d about x = 4: they meet up to d = 0.5.
    let d = 0.4;
    let mut world = World::new();
    let sheet = plane_on_a_round(&mut world);
    let solid = thickened(&mut world, sheet, 0.0, d);
    // The section about the axis of the round: the sector of 5 from +x to the edge (-4, 3), the triangles to the sides
    // of the wall over the plane, and less the sector of 5 - d up to where it meets the offset of the plane.
    let (r, x) = (5.0 - d, 4.0 + d);
    let z = sqrt(r * r - x * x);
    let sectors = (25.0 * atan2(3.0, -4.0) - r * r * atan2(z, -x)) / 2.0;
    let section = sectors - 4.0 * 10.0 / 2.0 + 13.0 * d / 2.0 + x * (13.0 - z) / 2.0;
    let v = volume(&world, solid);
    assert!((v - 10.0 * section).abs() < 1e-5, "{v} instead of {}", 10.0 * section);

    let mut world = World::new();
    let sheet = plane_on_a_round(&mut world);
    let failed = world.thicken(sheet, 0.0, 1.0, cell);
    let Err(ThickenError::FacesPart { edge, at, angle }) = failed else {
        panic!("{failed:?}");
    };
    // The plane runs down to the edge, the round goes on from there along (3, 4) / 5: a turn with the cosine -4 / 5.
    assert!((angle - acos(-0.8)).abs() < 1e-9, "{angle}");
    let edge = world.edge(edge);
    assert!((edge.t0()..=edge.t1()).contains(&at), "{at}");
    assert!(edge.point(at).x.abs() < 1e-9 && (edge.point(at).z - 3.0).abs() < 1e-9);
    assert_eq!(edge.lanes().count(), 2);
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);

    // Along a fold whose angle opens from 0 at y = 0 to the slope 1 at the other end the place is that end.
    let mut world = World::new();
    let sheet = ground_and_patch(&mut world, [0.0, SIDE]);
    let mut folds = world.body(sheet).edges().filter(|edge| edge.lanes().count() == 2);
    let fold = folds.next().expect("the fold");
    let (at, angle) = fold.sharpest_place(8).expect("two faces");
    let at = fold.point(at);
    assert!(at.dist(Vec3::new(0.0, SIDE, 0.0)) < 1e-9, "{at:?}");
    assert!((angle - FRAC_PI_4).abs() < 1e-9, "{angle}");
}
