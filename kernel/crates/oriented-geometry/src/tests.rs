//! Tests of the oriented quantities on the mantle of a cylinder, once `Outward` and once `Inward`, of planned loops
//! against created ones, and of the layout of faces on periodic surfaces.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};

use std::sync::Arc;

use pm_geometry::{
    Circle, Circle2, Curve, Cylinder, Frame, Frame2, KnotVector, Line, Line2, Nurbs, NurbsSurface, OffsetSurface,
    PCurve, PCurveEval, ParameterAxis, Plane, Sphere, Surface, SurfaceCurve, SurfaceEval, Torus,
};
use pm_naming::{Name, Token};
use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3, cos, sin};
use pm_topology::{BodyKind, Direction, EdgeId, FaceId, Facing, LaneSpec, LoopSpec, VertexId, World};
use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};

use crate::prelude::*;
use crate::{SmoothNeighbours, faces_box_in, faces_space_box};

const EPS: f64 = 1e-12;

fn frame(z: f64) -> Frame {
    Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel")
}

fn rim(v: f64) -> PCurve {
    PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)))
}

/// The mantle of a cylinder of radius 2 and height 1 with the given facing; the bottom ring is passed `bottom`, the
/// top ring the other direction.
fn mantle(world: &mut World, facing: Facing, bottom: Direction) -> (FaceId, Vec<LaneSpec>) {
    let body = world.add_body(BodyKind::Sheet, Name::numbered(None, Token::Extrude, 1));
    let shell = world.add_shell(body);
    let ring = |w: &mut World, z: f64| {
        w.add_edge(
            Curve::Circle(Circle::new(frame(z), 2.0)),
            0.0,
            TAU,
            None,
            None,
            None,
            None,
        )
    };
    let (low, high) = (ring(world, 0.0), ring(world, 1.0));
    let lanes = vec![
        LaneSpec {
            edge: low,
            direction: bottom,
            pcurve: rim(0.0),
        },
        LaneSpec {
            edge: high,
            direction: bottom.reversed(),
            pcurve: rim(1.0),
        },
    ];
    let loops = lanes.iter().map(|l| LoopSpec { lanes: vec![l.clone()] }).collect();
    let surface = Surface::Cylinder(Cylinder::new(frame(0.0), 2.0));
    let face = world.add_face(
        shell,
        surface,
        facing,
        Name::numbered(None, Token::Extrude, 2),
        None,
        loops,
    );
    (face, lanes)
}

#[test]
fn outward_along_follows_the_geometry() {
    let mut world = World::new();
    let (face, _) = mantle(&mut world, Facing::Outward, Direction::Along);
    let f = world.face(face);
    assert!((f.normal(Vec2::new(0.0, 0.5)) - Vec3::X).length() < EPS);
    assert!((f.point(Vec2::new(FRAC_PI_2, 0.5)) - Vec3::new(0.0, 2.0, 0.5)).length() < EPS);
    assert!(!f.is_uv_mirrored());
    let lane = f.lanes().next().expect("the bottom ring");
    assert!((lane.tangent(0.0) - Vec3::new(0.0, 2.0, 0.0)).length() < EPS);
    assert!((lane.uv_tangent(0.0) - Vec2::new(1.0, 0.0)).length() < EPS);
    assert_eq!(lane.uv_range(), (0.0, TAU));
    let inward = lane.inward(0.0).normalized().expect("not zero");
    assert!(
        (inward - Vec3::Z).length() < EPS,
        "the mantle lies above its bottom ring"
    );
    let k = lane.normal_curvature(0.0).expect("no pole");
    assert!(
        (k + 0.5).abs() < EPS,
        "bends away from the outward normal: −1/r, got {k}"
    );
    assert!((lane.start_point() - Vec3::new(2.0, 0.0, 0.0)).length() < EPS);
    assert!((lane.end_point() - lane.start_point()).length() < 1e-9);
    let top = f.lanes().nth(1).expect("the top ring");
    assert!((top.tangent(0.0) - Vec3::new(0.0, -2.0, 0.0)).length() < EPS);
    assert!((top.uv_tangent(0.0) - Vec2::new(-1.0, 0.0)).length() < EPS);
    assert_eq!(top.uv_range(), (TAU, 0.0));
    assert!((top.inward(0.0).normalized().expect("not zero") + Vec3::Z).length() < EPS);
    let edge = top.edge();
    assert!(
        (edge.tangent(0.0) - Vec3::new(0.0, 2.0, 0.0)).length() < EPS,
        "the edge has no orientation"
    );
    assert!(
        (edge.tangent_along(Direction::Along, 0.0) - edge.tangent(0.0)).length() < EPS,
        "along the edge its own tangent"
    );
    assert!(
        (edge.tangent_along(top.direction(), 0.0) - top.tangent(0.0)).length() < EPS,
        "run as its lane runs, the tangent of the lane"
    );
    assert!((edge.point(0.0) - Vec3::new(2.0, 0.0, 1.0)).length() < EPS);
    assert!((edge.length() - 2.0 * TAU).abs() < EPS, "a full circle of radius 2");
}

#[test]
fn a_side_piece_follows_the_lane_in_either_direction() {
    for (facing, bottom) in [
        (Facing::Outward, Direction::Along),
        (Facing::Inward, Direction::Against),
    ] {
        let mut world = World::new();
        let (face, _) = mantle(&mut world, facing, bottom);
        let lane = world.face(face).lanes().next().expect("the bottom ring");
        let piece = lane.side_piece();
        assert_eq!(piece.curve, *lane.pcurve());
        assert_eq!((piece.t0, piece.t1), (lane.edge().t0(), lane.edge().t1()));
        assert_eq!(piece.reversed, bottom == Direction::Against);
    }
}

#[test]
fn a_face_lies_left_of_its_curve_where_the_lane_runs_along_it_in_the_plane() {
    for facing in [Facing::Outward, Facing::Inward] {
        for bottom in [Direction::Along, Direction::Against] {
            let mut world = World::new();
            let (face, _) = mantle(&mut world, facing, bottom);
            for lane in world.face(face).lanes() {
                let same = lane.uv_tangent(1.0).dot(lane.pcurve().derivative(1.0)) > 0.0;
                assert_eq!(lane.lies_left_in_uv(), same, "{facing:?}, {:?}", lane.direction());
            }
        }
    }
}

#[test]
fn a_lane_on_the_end_of_a_surface_has_the_derivatives_of_its_face() {
    // The sheet (u, v, v³) over [0, 1]²: its third derivative along v is 6, beyond the end v = 0 that of the extension.
    let knots = |degree: usize| {
        let ends = [vec![0.0; degree + 1], vec![1.0; degree + 1]].concat();
        Arc::new(KnotVector::new(degree, ends, false).expect("knots"))
    };
    let column = |u: f64| {
        [0.0, 0.0, 0.0, 1.0]
            .iter()
            .zip(0..)
            .map(move |(&z, k)| Vec3::new(u, f64::from(k) / 3.0, z))
    };
    let points = column(0.0).chain(column(1.0)).collect();
    let sheet = NurbsSurface::new(knots(1), knots(3), points, Vec::new()).expect("a sheet");
    let sheet = Surface::Nurbs(Arc::new(sheet));
    // The lower side lies beyond the end by half the tolerance of its edge.
    let beyond = -0.5 * LINEAR_RESOLUTION;
    let raw = sheet.derivatives(0.5, beyond, 3).at(0, 3).z;
    assert!((raw - 6.0).abs() > 1.0, "beyond the end it is another one: {raw}");
    for (inside, third) in [(true, 6.0), (false, raw)] {
        let mut world = World::new();
        let at_v = |v: f64| Curve::Line(Line::new(sheet.eval(0.0, v), Vec3::X));
        let at_u = |u: f64| {
            let curve = Nurbs::new(knots(3), column(u).collect(), Vec::new()).expect("a curve");
            Curve::Nurbs(Arc::new(curve))
        };
        let lanes = rectangle(&mut world, &sheet, (0.0, 1.0), (beyond, 1.0), at_v, at_u, inside);
        let face = sheet_face(&mut world, sheet.clone(), vec![lanes]);
        let lane = world
            .face(face)
            .lanes()
            .find(|lane| lane.pcurve().eval(0.5) == Vec2::new(0.5, beyond))
            .expect("the lower side");
        assert_eq!(lane.lies_left_in_uv(), inside);
        let own = lane.own_derivatives(0.5, 3);
        assert!((own.at(0, 3).z - third).abs() < 1e-6, "{inside}: {}", own.at(0, 3).z);
        assert!((own.at(0, 0) - lane.edge().point(0.5)).length() < LINEAR_RESOLUTION);
    }
}

#[test]
fn the_normal_curvature_in_a_direction_is_that_of_the_lane_along_and_across_it() {
    // On the mantle of radius 2 the curvature around the axis is −1/2 for the outward normal and +1/2 for the inward
    // one, 0 along the axis, and between them it follows Euler: κ(θ) = κ₁ cos²θ for the angle θ from the circle.
    for (facing, bottom, sign) in [
        (Facing::Outward, Direction::Along, -1.0),
        (Facing::Inward, Direction::Against, 1.0),
    ] {
        let mut world = World::new();
        let (face, _) = mantle(&mut world, facing, bottom);
        let f = world.face(face);
        let lane = f.lanes().next().expect("the bottom ring");
        let uv = Vec2::new(0.0, 0.0);
        let along = f.normal_curvature_in(uv, lane.tangent(0.0)).expect("no pole");
        let across = f.normal_curvature_in(uv, lane.inward(0.0)).expect("no pole");
        assert!((along - lane.normal_curvature(0.0).expect("no pole")).abs() < EPS);
        assert!((across - lane.normal_curvature_across(0.0).expect("no pole")).abs() < EPS);
        assert!((along - sign * 0.5).abs() < EPS, "around the axis: {along}");
        assert!(across.abs() < EPS, "along the axis: {across}");
        let theta = PI / 3.0;
        let oblique = Vec3::new(0.0, cos(theta), sin(theta));
        let k = f.normal_curvature_in(uv, oblique * 3.0).expect("no pole");
        assert!(
            (k - sign * 0.5 * cos(theta) * cos(theta)).abs() < EPS,
            "Euler at 60°: {k}"
        );
        // Only the part in the tangent plane counts: a part along the normal changes nothing.
        let tilted = f.normal_curvature_in(uv, oblique + f.normal(uv)).expect("no pole");
        assert!((tilted - k).abs() < EPS);
    }
}

#[test]
fn inward_reverses_normal_curvature_and_the_tangent_in_the_plane() {
    let mut world = World::new();
    let (face, _) = mantle(&mut world, Facing::Inward, Direction::Against);
    let f = world.face(face);
    assert!((f.normal(Vec2::new(0.0, 0.5)) + Vec3::X).length() < EPS);
    assert!(f.is_uv_mirrored());
    let lane = f.lanes().next().expect("the bottom ring");
    assert!((lane.tangent(0.0) - Vec3::new(0.0, -2.0, 0.0)).length() < EPS);
    assert!(
        (lane.uv_tangent(0.0) - Vec2::new(1.0, 0.0)).length() < EPS,
        "Inward and Against cancel"
    );
    assert_eq!(lane.uv_range(), (0.0, TAU));
    let inward = lane.inward(0.0).normalized().expect("not zero");
    assert!(
        (inward - Vec3::Z).length() < EPS,
        "the same region as before: above the bottom ring"
    );
    let k = lane.normal_curvature(0.0).expect("no pole");
    assert!((k - 0.5).abs() < EPS, "bends towards the inward normal: +1/r, got {k}");
    let across = lane.normal_curvature_across(0.0).expect("no pole");
    assert!(across.abs() < EPS, "straight along the axis, across the ring: {across}");
    let top = f.lanes().nth(1).expect("the top ring");
    assert!(
        (top.uv_tangent(0.0) - Vec2::new(-1.0, 0.0)).length() < EPS,
        "Inward and Along: −pcurve′"
    );
}

#[test]
fn a_facing_gives_the_sign_of_the_normal() {
    assert_eq!(Facing::Outward.normal_sign(), 1.0);
    assert_eq!(Facing::Inward.normal_sign(), -1.0);
    let n = Vec3::new(0.0, 0.5, -1.0);
    assert_eq!(
        n * Facing::Inward.normal_sign(),
        -n,
        "the product with the sign is the negation, exactly"
    );
}

#[test]
fn the_material_angle_turns_from_the_face_against_its_normal() {
    // The bottom ring at t = 0 lies at (2, 0, 0): the face goes up (+z) from it, its normal points out (+x), so its
    // material lies towards −x.
    let mut world = World::new();
    let (face, _) = mantle(&mut world, Facing::Outward, Direction::Along);
    let lane = world.face(face).lanes().next().expect("the bottom ring");
    let cases = [
        (Vec3::Z, 0.0),
        (-Vec3::X, FRAC_PI_2),
        (-Vec3::Z, PI),
        (Vec3::X, 3.0 * FRAC_PI_2),
        (Vec3::new(-1.0, 5.0, 1.0), FRAC_PI_2 / 2.0),
    ];
    for (d, want) in cases {
        let got = lane.material_angle(0.0, d);
        assert!((got - want).abs() < EPS, "{d:?}: {got} against {want}");
    }
    // Reversed, the material lies towards +x and the turn runs the other way.
    let mut world = World::new();
    let (face, _) = mantle(&mut world, Facing::Inward, Direction::Against);
    let lane = world.face(face).lanes().next().expect("the bottom ring");
    assert!((lane.material_angle(0.0, Vec3::X) - FRAC_PI_2).abs() < EPS);
    assert!((lane.material_angle(0.0, -Vec3::X) - 3.0 * FRAC_PI_2).abs() < EPS);
}

#[test]
fn the_normal_of_a_lane_is_that_of_its_face_at_the_point_of_the_lane() {
    let mut world = World::new();
    for facing in [Facing::Outward, Facing::Inward] {
        let (face, _) = mantle(&mut world, facing, Direction::Against);
        let f = world.face(face);
        let lane = f.lanes().next().expect("the bottom ring");
        for t in [0.0, 1.0, 4.0] {
            let expected = f.normal(lane.pcurve().eval(t));
            assert!((lane.normal(t) - expected).length() < EPS, "{facing:?} at {t}");
        }
        let outside = if facing == Facing::Outward { Vec3::X } else { -Vec3::X };
        assert!(
            (lane.normal(0.0) - outside).length() < EPS,
            "out of the material, {facing:?}"
        );
    }
}

/// The whole sphere of radius 1 about the origin, a face without a loop.
fn ball(world: &mut World) -> FaceId {
    let body = world.add_body(BodyKind::Solid, Name::numbered(None, Token::Extrude, 3));
    let shell = world.add_shell(body);
    let sphere = Surface::Sphere(Sphere::new(frame(0.0), 1.0));
    let name = Name::numbered(None, Token::Extrude, 4);
    world.add_face(shell, sphere, Facing::Outward, name, None, vec![])
}

#[test]
fn the_box_in_the_parameter_plane() {
    let mut world = World::new();
    let (face, _) = mantle(&mut world, Facing::Outward, Direction::Along);
    let b = world.face(face).uv_box();
    assert!(b.min.x.abs() < EPS && (b.max.x - TAU).abs() < EPS);
    assert!(b.min.y.abs() < EPS && (b.max.y - 1.0).abs() < EPS);
    let ball = ball(&mut world);
    assert_eq!(
        world.face(ball).uv_box(),
        Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2)),
        "without a loop the domain, the periodic direction over one period"
    );
}

#[test]
fn the_box_in_space_is_the_box_of_the_surface_over_the_box_in_the_parameter_plane() {
    let mut world = World::new();
    // Each facing with the direction of the bottom rim that keeps the face between the rims.
    for (facing, bottom) in [
        (Facing::Outward, Direction::Along),
        (Facing::Inward, Direction::Against),
    ] {
        let (face, _) = mantle(&mut world, facing, bottom);
        let b = world.face(face).space_box();
        assert_eq!(b, world.face(face).surface().bounding_box(world.face(face).uv_box()));
        // The mantle of radius 2 from z = 0 to 1, whichever way it faces.
        assert!(b.min.dist(Vec3::new(-2.0, -2.0, 0.0)) < EPS && b.max.dist(Vec3::new(2.0, 2.0, 1.0)) < EPS);
    }
}

#[test]
fn a_face_reaches_along_a_direction_as_far_as_its_points_do() {
    let mut world = World::new();
    let (mantle, _) = mantle(&mut world, Facing::Outward, Direction::Along);
    let disc = disc(&mut world, Facing::Outward, Direction::Along);
    let oblique = Vec3::new(1.0, 1.0, 0.0) * FRAC_1_SQRT_2;
    let is = |(lo, hi): (f64, f64), low: f64, high: f64| (lo - low).abs() < EPS && (hi - high).abs() < EPS;
    // Across the axis both reach their radius (2 and 3) in every direction, where the corners of the box of the disc
    // reach 3 · √2.
    for d in [Vec3::X, Vec3::Y, oblique, -oblique] {
        assert!(is(world.face(mantle).extent_along(d), -2.0, 2.0), "{d:?}");
        assert!(is(world.face(disc).extent_along(d), -3.0, 3.0), "{d:?}");
    }
    assert!(world.face(disc).space_box().extent_along(oblique).1 > 4.2);
    // Along the axis the mantle reaches from rim to rim, and the disc nowhere.
    assert!(is(world.face(mantle).extent_along(Vec3::Z), 0.0, 1.0));
    let (lo, hi) = world.face(disc).extent_along(Vec3::Z);
    assert!((hi - lo).abs() < EPS);
    // Tilted by 45° the mantle reaches from the bottom rim to the top one.
    let tilted = (Vec3::X + Vec3::Z) * FRAC_1_SQRT_2;
    assert!(is(
        world.face(mantle).extent_along(tilted),
        -2.0 * FRAC_1_SQRT_2,
        3.0 * FRAC_1_SQRT_2
    ));
}

#[test]
fn a_face_without_a_loop_reaches_as_far_as_its_surface() {
    let mut world = World::new();
    let ball = ball(&mut world);
    let (lo, hi) = world.face(ball).extent_along(Vec3::new(0.6, 0.0, 0.8));
    assert!((lo + 1.0).abs() < EPS && (hi - 1.0).abs() < EPS, "{lo} {hi}");
}

#[test]
fn the_box_in_an_oblique_frame_uses_the_extent_of_the_disc() {
    let mut world = World::new();
    let (mantle, _) = mantle(&mut world, Facing::Outward, Direction::Along);
    let disc = disc(&mut world, Facing::Outward, Direction::Along);
    let origin = Vec3::Z * 5.0;
    let frame = Frame::new(origin, Vec3::Z, Vec3::X + Vec3::Y).unwrap();
    let bounds = faces_box_in([world.face(mantle), world.face(disc)], &frame);
    assert!(bounds.min.dist(Vec3::new(-3.0, -3.0, -5.0)) < EPS);
    assert!(bounds.max.dist(Vec3::new(3.0, 3.0, -4.0)) < EPS);
    assert!(faces_box_in([], &frame).is_empty());
}

#[test]
fn the_box_of_faces_and_of_a_shell_is_the_union_of_the_boxes_of_the_faces() {
    let mut world = World::new();
    let (mantle, _) = mantle(&mut world, Facing::Outward, Direction::Along);
    let disc = disc(&mut world, Facing::Outward, Direction::Along);
    let (mantle_box, disc_box) = (world.face(mantle).space_box(), world.face(disc).space_box());
    let both = mantle_box.union(&disc_box);
    assert_eq!(faces_space_box([world.face(mantle), world.face(disc)]), both);
    assert!(faces_space_box([]).is_empty());
    let shell = world.face(mantle).shell().id();
    assert_eq!(world.shell(shell).space_box(), mantle_box);
    world.move_face(disc, shell);
    assert_eq!(world.shell(shell).space_box(), both);
}

#[test]
fn the_boxes_of_loops_and_planned_loops_make_the_box_of_the_face() {
    let mut world = World::new();
    let (face, lanes) = mantle(&mut world, Facing::Outward, Direction::Along);
    let f = world.face(face);
    let boxes: Vec<Box2> = f.loops().map(|l| l.uv_box()).collect();
    assert_eq!(boxes.len(), 2);
    assert!(
        boxes[0].max.y.abs() < EPS && (boxes[1].min.y - 1.0).abs() < EPS,
        "the bottom and the top rim"
    );
    assert_eq!(boxes[0].union(&boxes[1]), f.uv_box());
    let planned: Vec<LoopSpec> = lanes.into_iter().map(|l| LoopSpec { lanes: vec![l] }).collect();
    assert_eq!(f.spec_uv_box(&planned), f.uv_box());
    assert_eq!(f.spec_uv_box(&planned[..1]), boxes[0]);
}

/// A disc of radius 3 on the plane z = 0, bounded by a circle, with the given facing and direction of its lane.
fn disc(world: &mut World, facing: Facing, direction: Direction) -> FaceId {
    let body = world.add_body(BodyKind::Sheet, Name::numbered(None, Token::Extrude, 1));
    let shell = world.add_shell(body);
    let circle = world.add_edge(
        Curve::Circle(Circle::new(frame(0.0), 3.0)),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let uv = Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
    let lanes = vec![LaneSpec {
        edge: circle,
        direction,
        pcurve: PCurve::Circle2(Circle2::new(uv, 3.0)),
    }];
    let plane = Surface::Plane(Plane::new(frame(0.0)));
    world.add_face(
        shell,
        plane,
        facing,
        Name::numbered(None, Token::Extrude, 2),
        None,
        vec![LoopSpec { lanes }],
    )
}

#[test]
fn a_lane_bends_towards_its_face_in_the_parameter_plane() {
    // The disc lies inside its circle: run with the disc on the left, the circle bends left, by 1/3; Inward and
    // Against describe the same disc and cancel.
    for (facing, direction) in [
        (Facing::Outward, Direction::Along),
        (Facing::Inward, Direction::Against),
    ] {
        let mut world = World::new();
        let face = disc(&mut world, facing, direction);
        let f = world.face(face);
        let lane = f.lanes().next().expect("the circle");
        let k = lane.uv_curvature(0.5).expect("a circle has a tangent");
        assert!((k - 1.0 / 3.0).abs() < EPS, "{facing:?} {direction:?}: {k}");
        let spec = LaneSpec {
            edge: lane.edge().id(),
            direction,
            pcurve: lane.pcurve().clone(),
        };
        assert_eq!(f.spec_uv_curvature(&spec, 0.5), Some(k));
    }
    // Run the other way on an outward face, the hole of a plate: the plate lies outside, the circle bends right.
    let mut world = World::new();
    let face = disc(&mut world, Facing::Outward, Direction::Against);
    let lane = world.face(face).lanes().next().expect("the circle");
    assert!((lane.uv_curvature(0.5).expect("a tangent") + 1.0 / 3.0).abs() < EPS);
}

/// A face of one sheet on `surface` with `loops`, facing outward.
fn sheet_face(world: &mut World, surface: Surface, loops: Vec<LoopSpec>) -> FaceId {
    let body = world.add_body(BodyKind::Sheet, Name::numbered(None, Token::Revolve, 1));
    let shell = world.add_shell(body);
    world.add_face(
        shell,
        surface,
        Facing::Outward,
        Name::numbered(None, Token::Revolve, 2),
        None,
        loops,
    )
}

/// The loop of a rectangle [u0, u1] × [v0, v1] on `surface`, counterclockwise in (u, v) (the face inside) or
/// clockwise (a hole). `at_v(v)` is the curve of the side at v, with u as its parameter; `at_u(u)` that of the side at
/// u, with v as its parameter.
fn rectangle(
    world: &mut World,
    surface: &Surface,
    (u0, u1): (f64, f64),
    (v0, v1): (f64, f64),
    at_v: impl Fn(f64) -> Curve,
    at_u: impl Fn(f64) -> Curve,
    inside: bool,
) -> LoopSpec {
    let corner = |w: &mut World, u: f64, v: f64| w.add_vertex(surface.eval(u, v), None, None);
    let (a, b, c, d) = (
        corner(world, u0, v0),
        corner(world, u1, v0),
        corner(world, u1, v1),
        corner(world, u0, v1),
    );
    let bottom = world.add_edge(at_v(v0), u0, u1, Some(a), Some(b), None, None);
    let right = world.add_edge(at_u(u1), v0, v1, Some(b), Some(c), None, None);
    let top = world.add_edge(at_v(v1), u0, u1, Some(d), Some(c), None, None);
    let left = world.add_edge(at_u(u0), v0, v1, Some(a), Some(d), None, None);
    let along_u = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)));
    let along_v = |u: f64| PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0)));
    let lane = |edge, direction, pcurve| LaneSpec {
        edge,
        direction,
        pcurve,
    };
    let lanes = if inside {
        vec![
            lane(bottom, Direction::Along, along_u(v0)),
            lane(right, Direction::Along, along_v(u1)),
            lane(top, Direction::Against, along_u(v1)),
            lane(left, Direction::Against, along_v(u0)),
        ]
    } else {
        vec![
            lane(left, Direction::Along, along_v(u0)),
            lane(top, Direction::Along, along_u(v1)),
            lane(right, Direction::Against, along_v(u1)),
            lane(bottom, Direction::Against, along_u(v0)),
        ]
    };
    LoopSpec { lanes }
}

/// The torus of major radius 3 and minor radius 1 about z, and the loop of the rectangle [π, 2π] × [π, 2π] on it.
fn torus_rectangle(world: &mut World, inside: bool) -> (Surface, LoopSpec) {
    let (major, minor) = (3.0, 1.0);
    let torus = Surface::Torus(Torus::new(frame(0.0), major, minor));
    // The circle about the axis at v, and the circle of the tube at u, in the plane through the axis.
    let at_v = |v: f64| Curve::Circle(Circle::new(frame(minor * sin(v)), major + minor * cos(v)));
    let at_u = |u: f64| {
        let radial = Vec3::new(cos(u), sin(u), 0.0);
        let around = Frame::new(radial * major, radial.cross(Vec3::Z), radial).expect("not parallel");
        Curve::Circle(Circle::new(around, minor))
    };
    let lp = rectangle(world, &torus, (PI, TAU), (PI, TAU), at_v, at_u, inside);
    (torus, lp)
}

/// The place of the loop that surrounds the face by the sign of every area, without the shortcut of
/// [`OrientedFaceRef::outer_loop`] for the last loop.
fn outer_by_area(world: &World, face: FaceId) -> Option<usize> {
    world.face(face).loops().position(|l| l.surrounds_face() == Some(true))
}

/// Whether `x` and `y` are the same modulo `p`, within [`EPS`].
fn same_angle(x: f64, y: f64, p: f64) -> bool {
    let d = (x - y).rem_euclid(p);
    d < EPS || p - d < EPS
}

#[test]
fn a_loop_surrounds_its_face_if_it_runs_counterclockwise_with_the_face_on_its_left() {
    for (facing, direction, surrounds) in [
        (Facing::Outward, Direction::Along, true),
        (Facing::Inward, Direction::Against, true),
        (Facing::Outward, Direction::Against, false),
        (Facing::Inward, Direction::Along, false),
    ] {
        let mut world = World::new();
        let face = disc(&mut world, facing, direction);
        let lp = world.face(face).loops().next().expect("the circle");
        assert_eq!(lp.surrounds_face(), Some(surrounds), "{facing:?} {direction:?}");
    }
    let mut world = World::new();
    let (face, _) = mantle(&mut world, Facing::Outward, Direction::Along);
    for lp in world.face(face).loops() {
        assert_eq!(lp.surrounds_face(), None, "a rim winds and encloses nothing");
        assert_eq!(lp.uv_winding(), lp.winding());
    }
    let mut world = World::new();
    let (face, _) = mantle(&mut world, Facing::Inward, Direction::Against);
    for lp in world.face(face).loops() {
        assert_eq!(lp.uv_winding(), (-lp.winding().0, -lp.winding().1), "seen mirrored");
    }
}

/// Shortening the vertical PCurve inside Vertex tolerance leaves the
/// same rectangle when the walk closes across its gap. The integral of
/// an open path, in contrast, changes with the parameter origin.
#[test]
fn a_gap_at_a_vertex_preserves_the_loop_orientation_and_moments() {
    const WIDTH: f64 = 100.0 * pm_numerics::LINEAR_RESOLUTION;
    const GAP: f64 = pm_numerics::LINEAR_RESOLUTION / 4.0;
    for origin in [-1.0, 0.0, 1.0] {
        for inside in [true, false] {
            let mut world = World::new();
            let plane = Surface::Plane(Plane::new(frame(0.0)));
            let right = origin + WIDTH;
            let mut outline = rectangle(
                &mut world,
                &plane,
                (origin, right),
                (0., WIDTH),
                |v| Curve::Line(Line::new(Vec3::Y * v, Vec3::X)),
                |u| Curve::Line(Line::new(Vec3::X * u, Vec3::Y)),
                inside,
            );
            let edge = if inside { 1 } else { 2 };
            outline.lanes[edge].pcurve = PCurve::Line2(Line2::new(Vec2::X * right, Vec2::Y * (1.0 - GAP / WIDTH)));
            let id = sheet_face(&mut world, plane, vec![outline]);
            let outline = world.face(id).loops().next().unwrap();
            assert_eq!(outline.surrounds_face(), Some(inside));
            let (area, centre) = outline.uv_area_centroid(EPS).unwrap();
            let sign = if inside { 1.0 } else { -1.0 };
            assert!((area - sign * WIDTH * WIDTH).abs() <= EPS * WIDTH);
            assert!((centre - Vec2::new(origin + WIDTH / 2.0, WIDTH / 2.0)).length() <= EPS);
        }
    }
}

#[test]
fn the_outer_loop_of_a_face_that_cannot_reach_beyond_its_loops_is_its_only_loop() {
    // The shortcut against the general case: on the plane and on the mantle of a cylinder the single loop is the
    // outer one without a test, and the sign of its area agrees.
    let mut world = World::new();
    let face = disc(&mut world, Facing::Outward, Direction::Along);
    assert_eq!(world.face(face).outer_loop(), Some(0));
    assert_eq!(outer_by_area(&world, face), Some(0));
    let cylinder = Surface::Cylinder(Cylinder::new(frame(0.0), 2.0));
    let at_v = |v: f64| Curve::Circle(Circle::new(frame(v), 2.0));
    let at_u = |u: f64| Curve::Line(Line::new(Vec3::new(2.0 * cos(u), 2.0 * sin(u), 0.0), Vec3::Z));
    let lp = rectangle(&mut world, &cylinder, (FRAC_PI_2, PI), (0.0, 1.0), at_v, at_u, true);
    let patch = sheet_face(&mut world, cylinder, vec![lp]);
    assert_eq!(world.face(patch).outer_loop(), Some(0));
    assert_eq!(outer_by_area(&world, patch), Some(0));
    let b = world.face(patch).uv_box();
    assert!(
        same_angle(b.min.x, FRAC_PI_2, TAU) && (b.max.x - b.min.x - FRAC_PI_2).abs() < EPS,
        "{b:?}"
    );
    assert!(b.min.y.abs() < EPS && (b.max.y - 1.0).abs() < EPS, "{b:?}");
}

#[test]
fn a_patch_of_a_blend_surface_lies_inside_its_loop_without_the_fits_up_to_the_extent_of_the_model() {
    // On the round of a box edge over [0, 10] the face [2, 8] × [−0.5, 0.5] lies inside its loop, which its area
    // says; the whole domain of the round, which ends only at the extent of the model, is not asked.
    let round = Surface::Blend(Arc::new(pm_geometry::test_support::blend_fixtures::box_round()));
    let line = |axis: ParameterAxis| {
        let round = round.clone();
        move |at: f64| round.parameter_line(axis, at).expect("a parameter line")
    };
    let mut world = World::new();
    let lp = rectangle(
        &mut world,
        &round,
        (2.0, 8.0),
        (-0.5, 0.5),
        line(ParameterAxis::U),
        line(ParameterAxis::V),
        true,
    );
    let face = sheet_face(&mut world, round, vec![lp]);
    let ((outer, range), record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
        let f = world.face(face);
        (f.outer_loop(), f.uv_layout().range)
    });
    assert_eq!(outer, Some(0));
    assert_eq!(range, world.face(face).loops().next().expect("the loop").uv_box());
    // No fit at all: the round is data, and its evaluation never builds, whatever window a search at the face asks.
    assert_eq!(record.expect("recorded").counters.get(Counter::Fits), 0);
}

#[test]
fn a_face_on_a_nurbs_surface_lies_in_the_same_loop_by_its_area_as_by_the_domain() {
    // A bicubic bowl over [0, 4]², which its extension continues.
    let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 4.0, 4.0, 4.0, 4.0], false).expect("valid"));
    let points = (0..16)
        .map(|k| (f64::from(k / 4) * 4.0 / 3.0, f64::from(k % 4) * 4.0 / 3.0))
        .map(|(x, y)| Vec3::new(x, y, 0.05 * ((x - 2.0) * (x - 2.0) + (y - 2.0) * (y - 2.0))))
        .collect();
    let bowl = Surface::Nurbs(Arc::new(
        NurbsSurface::new(knots.clone(), knots, points, Vec::new()).expect("regular"),
    ));
    assert!(bowl.proves_its_domain());
    let offset = OffsetSurface::on(bowl.clone(), 0.1).expect("the bowl carries an offset surface");
    assert!(Surface::Offset(Arc::new(offset)).proves_its_domain());
    let domain = bowl.domain(Box2::unbounded()).range;
    let (whole, part) = ((0.5, 3.5), (1.0, 2.0));
    for (rectangles, outer) in [
        (vec![(whole, true)], Some(0)),
        (vec![(whole, true), (part, false)], Some(0)),
        (vec![(part, false), (whole, true)], Some(1)),
        (vec![(part, false)], None),
    ] {
        let mut world = World::new();
        let loops = rectangles
            .iter()
            .map(|&(side, inside)| {
                let line = |axis| {
                    let bowl = bowl.clone();
                    move |at: f64| bowl.parameter_line(axis, at).expect("a parameter line")
                };
                let (at_v, at_u) = (line(ParameterAxis::U), line(ParameterAxis::V));
                rectangle(&mut world, &bowl, side, side, at_v, at_u, inside)
            })
            .collect();
        let face = sheet_face(&mut world, bowl.clone(), loops);
        let f = world.face(face);
        assert_eq!(outer_by_area(&world, face), outer);
        let layout = f.uv_layout();
        assert_eq!(layout.shifts, vec![Vec2::ZERO; rectangles.len()]);
        let boxes: Vec<Box2> = f.loops().map(|l| l.uv_box()).collect();
        if let Some(outer) = outer {
            assert_eq!(f.outer_loop(), Some(outer));
            assert_eq!(layout.range, boxes[outer]);
        } else {
            // Around a hole the domain decides: a face on a surface that goes on for ever lies inside its loop.
            let bounded = [domain.min, domain.max].iter().all(|p| p.is_finite());
            assert_eq!(f.outer_loop(), (!bounded).then_some(0));
            assert!(layout.range.contains_box(&boxes[0]));
        }
    }
}

#[test]
fn a_patch_of_a_torus_lies_inside_its_loop() {
    let mut world = World::new();
    let (torus, lp) = torus_rectangle(&mut world, true);
    let face = sheet_face(&mut world, torus, vec![lp]);
    let f = world.face(face);
    assert_eq!(f.outer_loop(), Some(0));
    let layout = f.uv_layout();
    assert_eq!(layout.shifts, vec![Vec2::ZERO]);
    let b = layout.range;
    assert_eq!(b, f.loops().next().expect("the loop").uv_box());
    for d in 0..2 {
        let (lo, hi) = (b.min.component(d), b.max.component(d));
        assert!(same_angle(lo, PI, TAU) && (hi - lo - PI).abs() < EPS, "{b:?}");
    }
}

#[test]
fn a_torus_with_a_hole_covers_a_period_in_both_directions() {
    let mut world = World::new();
    let (torus, lp) = torus_rectangle(&mut world, false);
    let face = sheet_face(&mut world, torus, vec![lp]);
    let f = world.face(face);
    assert!(f.windings_cancel(), "the loop does not wind");
    assert_eq!(f.outer_loop(), None, "the face lies outside its loop");
    assert_eq!(outer_by_area(&world, face), None);
    let b = f.uv_box();
    assert!(
        (b.max.x - b.min.x - TAU).abs() < EPS && (b.max.y - b.min.y - TAU).abs() < EPS,
        "{b:?}"
    );
    let hole = f.loops().next().expect("the loop").uv_box();
    assert!(
        b.min.x <= hole.min.x && b.min.y <= hole.min.y,
        "the hole lies in the range: {hole:?} in {b:?}"
    );
    assert_eq!(f.space_box(), f.surface().bounding_box(b), "the whole torus");
}

#[test]
fn a_single_loop_around_a_torus_cancels_with_nothing_and_one_around_a_cylinder_is_not_asked() {
    let one_ring = |surface: Surface, radius: f64| {
        let mut world = World::new();
        let circle = Curve::Circle(Circle::new(frame(0.0), radius));
        let edge = world.add_edge(circle, 0.0, TAU, None, None, None, None);
        let lane = LaneSpec {
            edge,
            direction: Direction::Along,
            pcurve: rim(0.0),
        };
        let face = sheet_face(&mut world, surface, vec![LoopSpec { lanes: vec![lane] }]);
        world.face(face).windings_cancel()
    };
    assert!(!one_ring(Surface::Torus(Torus::new(frame(0.0), 3.0, 1.0)), 4.0));
    assert!(one_ring(Surface::Cylinder(Cylinder::new(frame(0.0), 3.0)), 3.0));
}

#[test]
fn a_torus_cut_open_along_a_ring_covers_a_whole_period_from_the_ring_on() {
    let (major, minor, at) = (3.0, 1.0, 5.5);
    let mut world = World::new();
    let circle = Circle::new(frame(minor * sin(at)), major + minor * cos(at));
    let edge = world.add_edge(Curve::Circle(circle), 0.0, TAU, None, None, None, None);
    let side = |direction| LoopSpec {
        lanes: vec![LaneSpec {
            edge,
            direction,
            pcurve: rim(at),
        }],
    };
    let torus = Surface::Torus(Torus::new(frame(0.0), major, minor));
    let loops = vec![side(Direction::Along), side(Direction::Against)];
    let face = sheet_face(&mut world, torus, loops);
    let layout = world.face(face).uv_layout();
    assert_eq!(
        layout.shifts,
        vec![Vec2::ZERO, Vec2::new(0.0, TAU)],
        "the far side a period up"
    );
    let b = layout.range;
    assert!((b.min.y - at).abs() < EPS && (b.max.y - at - TAU).abs() < EPS, "{b:?}");
}

#[test]
fn a_band_around_a_torus_across_two_pi_reaches_from_its_lower_circle_over_the_period() {
    // A band from v = 5.5 over v = 2π up to v = 0.8: its circles, each in [0, 2π), enclose the complement.
    let (major, minor, low, high) = (3.0, 1.0, 5.5, 0.8);
    let mut world = World::new();
    let ring = |w: &mut World, v: f64, direction| {
        let circle = Circle::new(frame(minor * sin(v)), major + minor * cos(v));
        let edge = w.add_edge(Curve::Circle(circle), 0.0, TAU, None, None, None, None);
        LoopSpec {
            lanes: vec![LaneSpec {
                edge,
                direction,
                pcurve: rim(v),
            }],
        }
    };
    let loops = vec![
        ring(&mut world, low, Direction::Along),
        ring(&mut world, high, Direction::Against),
    ];
    let torus = Surface::Torus(Torus::new(frame(0.0), major, minor));
    let face = sheet_face(&mut world, torus, loops);
    let f = world.face(face);
    assert!(f.windings_cancel(), "around once each way");
    assert_eq!(f.outer_loop(), None, "a band has no outer loop");
    let layout = f.uv_layout();
    assert_eq!(
        layout.shifts,
        vec![Vec2::ZERO, Vec2::new(0.0, TAU)],
        "the upper circle a period up"
    );
    let b = layout.range;
    assert!(b.min.x.abs() < EPS && (b.max.x - TAU).abs() < EPS, "{b:?}");
    assert!(
        (b.min.y - low).abs() < EPS && (b.max.y - high - TAU).abs() < EPS,
        "{b:?}"
    );
}

#[test]
fn a_band_whose_loop_runs_along_a_pole_covers_a_whole_period() {
    // Up the meridian at u = 1 from the south pole to the latitude 0.5, along it half a turn, down the meridian at
    // 1 + π to the south pole, and along the pole with the face above on the left, on to 1 + 2π: once around, the
    // face above the loop a band up to the north pole. Its curves cover half a turn; the range covers the whole.
    let mut world = World::new();
    let sphere = Surface::Sphere(Sphere::new(frame(0.0), 1.0));
    let (a, v0) = (1.0, 0.5);
    let south = world.add_vertex(sphere.eval(0.0, -FRAC_PI_2), None, None);
    let corners = [a, a + PI].map(|u| world.add_vertex(sphere.eval(u, v0), None, None));
    let mut meridian = |u: f64, top: pm_topology::VertexId| {
        let out = sphere.eval(u, 0.0);
        let plane = Frame::new(Vec3::ZERO, out.cross(Vec3::Z), out).expect("not parallel");
        let edge = world.add_edge(
            Curve::Circle(Circle::new(plane, 1.0)),
            -FRAC_PI_2,
            v0,
            Some(south),
            Some(top),
            None,
            None,
        );
        (edge, PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0))))
    };
    let ((up, p_up), (down, p_down)) = (meridian(a, corners[0]), meridian(a + PI, corners[1]));
    let latitude = world.add_edge(
        Curve::Circle(Circle::new(frame(sin(v0)), cos(v0))),
        a,
        a + PI,
        Some(corners[0]),
        Some(corners[1]),
        None,
        None,
    );
    let lanes = vec![
        LaneSpec {
            edge: up,
            direction: Direction::Along,
            pcurve: p_up,
        },
        LaneSpec {
            edge: latitude,
            direction: Direction::Along,
            pcurve: rim(v0),
        },
        LaneSpec {
            edge: down,
            direction: Direction::Against,
            pcurve: p_down,
        },
    ];
    let face = sheet_face(&mut world, sphere, vec![LoopSpec { lanes }]);
    let l = world.face(face).loops().next().expect("a loop");
    assert!(l.is_aligned());
    assert_eq!(l.winding(), (1, 0), "once around by the move along the south pole");
    let b = world.face(face).uv_box();
    assert!(
        (b.min.x - a).abs() < EPS
            && (b.max.x - a - TAU).abs() < EPS
            && (b.min.y + FRAC_PI_2).abs() < EPS
            && (b.max.y - FRAC_PI_2).abs() < EPS,
        "{b:?}"
    );
}

#[test]
fn a_cap_of_a_sphere_reaches_from_its_circle_to_the_pole() {
    let (radius, v) = (1.0, 0.5);
    for (direction, lo, hi) in [(Direction::Along, v, FRAC_PI_2), (Direction::Against, -FRAC_PI_2, v)] {
        let mut world = World::new();
        let circle = Circle::new(frame(radius * sin(v)), radius * cos(v));
        let edge = world.add_edge(Curve::Circle(circle), 0.0, TAU, None, None, None, None);
        let loops = vec![LoopSpec {
            lanes: vec![LaneSpec {
                edge,
                direction,
                pcurve: rim(v),
            }],
        }];
        let sphere = Surface::Sphere(Sphere::new(frame(0.0), radius));
        let face = sheet_face(&mut world, sphere, loops);
        let b = world.face(face).uv_box();
        assert!(
            b.min.x.abs() < EPS && (b.max.x - TAU).abs() < EPS,
            "{direction:?}: {b:?}"
        );
        assert!(
            (b.min.y - lo).abs() < EPS && (b.max.y - hi).abs() < EPS,
            "{direction:?}: {b:?}"
        );
    }
}

/// The unit sphere about the origin, and per (u, v) its latitude circle at v (with u as its parameter) and its meridian
/// at u (with v as its parameter).
fn sphere_lines() -> (Surface, impl Fn(f64) -> Curve, impl Fn(f64) -> Curve) {
    let sphere = Surface::Sphere(Sphere::new(frame(0.0), 1.0));
    let at_v = |v: f64| Curve::Circle(Circle::new(frame(sin(v)), cos(v)));
    let at_u = |u: f64| {
        let out = Vec3::new(cos(u), sin(u), 0.0);
        Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, out.cross(Vec3::Z), out).expect("not parallel"),
            1.0,
        ))
    };
    (sphere, at_v, at_u)
}

#[test]
fn a_loop_bounds_a_disc_away_from_its_face_on_a_plane_only_where_the_face_lies_outside_it() {
    // A disc lies inside its circle, which bounds the rest of the plane; the plate around a hole lies outside it, and
    // the circle bounds the disc of radius 3 that the plate covers once the hole is gone.
    let mut world = World::new();
    let inside = disc(&mut world, Facing::Outward, Direction::Along);
    let outside = disc(&mut world, Facing::Outward, Direction::Against);
    assert_eq!(world.face(inside).disc_loops(), Vec::<usize>::new());
    assert_eq!(world.face(outside).disc_loops(), vec![0]);
    // Seen from the other side the same: the face of an inward disc lies inside its loop as well.
    let turned = disc(&mut world, Facing::Inward, Direction::Against);
    assert_eq!(world.face(turned).disc_loops(), Vec::<usize>::new());
}

#[test]
fn on_a_cylinder_and_a_torus_a_loop_bounds_a_disc_only_around_a_hole() {
    // The mantle between two rims: either rim bounds half of the infinite cylinder, no disc. A patch of the mantle lies
    // inside its loop, which bounds the rest of the cylinder; around a hole in the wall the loop bounds the hole.
    let mut world = World::new();
    let (band, _) = mantle(&mut world, Facing::Outward, Direction::Along);
    assert_eq!(world.face(band).disc_loops(), Vec::<usize>::new());
    let cylinder = Surface::Cylinder(Cylinder::new(frame(0.0), 2.0));
    let at_v = |v: f64| Curve::Circle(Circle::new(frame(v), 2.0));
    let at_u = |u: f64| Curve::Line(Line::new(Vec3::new(2.0 * cos(u), 2.0 * sin(u), 0.0), Vec3::Z));
    for (inside, discs) in [(true, vec![]), (false, vec![0])] {
        let lp = rectangle(&mut world, &cylinder, (FRAC_PI_2, PI), (0.0, 1.0), at_v, at_u, inside);
        let face = sheet_face(&mut world, cylinder.clone(), vec![lp]);
        assert_eq!(world.face(face).disc_loops(), discs, "inside {inside}");
    }
    // The torus is closed in both directions: the rest of it beside a patch is no disc, the hole is.
    for (inside, discs) in [(true, vec![]), (false, vec![0])] {
        let (torus, lp) = torus_rectangle(&mut world, inside);
        let face = sheet_face(&mut world, torus, vec![lp]);
        assert_eq!(world.face(face).disc_loops(), discs, "inside {inside}");
    }
}

#[test]
fn on_a_sphere_every_loop_bounds_a_disc_away_from_its_face() {
    // A sphere less a disc is a disc: a cap bounded by a latitude circle that winds, with the face on either side of
    // it, a patch inside a loop that does not wind, and the sphere around a hole all have their loop bound a disc.
    let v = 0.5;
    for direction in [Direction::Along, Direction::Against] {
        let mut world = World::new();
        let edge = world.add_edge(
            Curve::Circle(Circle::new(frame(sin(v)), cos(v))),
            0.0,
            TAU,
            None,
            None,
            None,
            None,
        );
        let lanes = vec![LaneSpec {
            edge,
            direction,
            pcurve: rim(v),
        }];
        let (sphere, ..) = sphere_lines();
        let face = sheet_face(&mut world, sphere, vec![LoopSpec { lanes }]);
        assert_ne!(world.face(face).loops().next().expect("a loop").winding(), (0, 0));
        assert_eq!(world.face(face).disc_loops(), vec![0], "{direction:?}");
    }
    for inside in [true, false] {
        let mut world = World::new();
        let (sphere, at_v, at_u) = sphere_lines();
        let lp = rectangle(&mut world, &sphere, (0.5, 1.5), (-0.5, 0.5), at_v, at_u, inside);
        let face = sheet_face(&mut world, sphere, vec![lp]);
        let l = world.face(face).loops().next().expect("a loop");
        assert_eq!((l.winding(), l.surrounds_face()), ((0, 0), Some(inside)));
        assert_eq!(world.face(face).disc_loops(), vec![0], "inside {inside}");
    }
}

#[test]
fn on_a_cone_the_rim_nearer_the_apex_bounds_the_disc_up_to_it() {
    // The mantle of the cone of half angle π/6 and radius 1 at v = 0 between its rims at v = 0 and v = 1, its apex at
    // v = −2: the face lies above the lower rim, which bounds the cone from there to the apex, a disc; the upper rim
    // bounds the cone beyond it to infinity.
    let mut world = World::new();
    let half = PI / 6.0;
    let cone = Surface::Cone(pm_geometry::Cone::new(frame(0.0), 1.0, half));
    let ring = |w: &mut World, v: f64| {
        let circle = Circle::new(frame(v * cos(half)), 1.0 + v * sin(half));
        w.add_edge(Curve::Circle(circle), 0.0, TAU, None, None, None, None)
    };
    let (low, high) = (ring(&mut world, 0.0), ring(&mut world, 1.0));
    let lane = |edge, direction, v| LoopSpec {
        lanes: vec![LaneSpec {
            edge,
            direction,
            pcurve: rim(v),
        }],
    };
    let loops = vec![lane(low, Direction::Along, 0.0), lane(high, Direction::Against, 1.0)];
    let face = sheet_face(&mut world, cone, loops);
    assert_eq!(world.face(face).disc_loops(), vec![0]);
}

#[test]
fn a_ring_on_a_whole_torus_surrounds_the_disc_it_cuts_out_and_the_shell_keeps_genus_one() {
    // A circle of radius 0.5 in the parameter plane about (1, 1): the face left of it is the disc, the rest the torus
    // with a hole; together the torus, of genus one.
    let mut world = World::new();
    let body = world.add_body(BodyKind::Solid, Name::numbered(None, Token::Extrude, 1));
    let shell = world.add_shell(body);
    let torus = Surface::Torus(Torus::new(frame(0.0), 3.0, 1.0));
    let face = world.add_face(
        shell,
        torus.clone(),
        Facing::Outward,
        Name::numbered(None, Token::Extrude, 2),
        None,
        vec![],
    );
    let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(1.0, 1.0), Vec2::X, Vec2::Y), 0.5));
    let curve = Curve::Surface(Arc::new(SurfaceCurve::new(torus, circle.clone())));
    let ring = world.add_edge(curve, 0.0, TAU, None, None, None, None);
    let spec = LoopSpec {
        lanes: vec![LaneSpec {
            edge: ring,
            direction: Direction::Along,
            pcurve: circle,
        }],
    };
    let disc = world.cut_ring(face, spec, &[]).expect("a new face left of the ring");
    let loop_of = |f: FaceId| world.face(f).loops().next().expect("a loop");
    assert_eq!(
        loop_of(disc).surrounds_face(),
        Some(true),
        "the disc lies inside its loop"
    );
    assert_eq!(
        loop_of(face).surrounds_face(),
        Some(false),
        "the rest lies outside its loop"
    );
    assert_eq!(world.shell(shell).genus(), Ok(1));
}

#[test]
fn a_borrowed_face_plan_reads_the_same_geometry_as_its_created_face() {
    for (facing, direction) in [
        (Facing::Outward, Direction::Along),
        (Facing::Inward, Direction::Against),
    ] {
        let mut world = World::new();
        let id = disc(&mut world, facing, direction);
        let face = world.face(id);
        let loops: Vec<LoopSpec> = face
            .loops()
            .map(|l| LoopSpec {
                lanes: l.lanes().map(|l| l.spec()).collect(),
            })
            .collect();
        let plan = crate::PlannedFace::new(&world, face.surface(), facing, &loops);
        assert!(std::ptr::eq(plan.world(), &world));
        assert!(std::ptr::eq(plan.surface(), face.surface()));
        assert!(std::ptr::eq(plan.loops(), loops.as_slice()));
        assert_eq!(plan.facing(), facing);
        assert_eq!(plan.uv_box(), face.spec_uv_box(&loops));
        for t in [0.0, 0.5, TAU] {
            let lane = face.lanes().next().expect("the circle");
            assert_eq!(plan.uv_tangent(&loops[0].lanes[0], t), lane.uv_tangent(t));
            assert_eq!(plan.uv_curvature(&loops[0].lanes[0], t), lane.uv_curvature(t));
        }
        let empty = crate::PlannedFace::new(&world, face.surface(), facing, &[]);
        assert_eq!(empty.uv_box(), face.spec_uv_box(&[]));
    }
    let mut world = World::new();
    let (id, lanes) = mantle(&mut world, Facing::Outward, Direction::Along);
    let face = world.face(id);
    let loops: Vec<LoopSpec> = lanes.into_iter().map(|l| LoopSpec { lanes: vec![l] }).collect();
    let plan = crate::PlannedFace::new(&world, face.surface(), face.facing(), &loops);
    assert_eq!(plan.uv_curvature(&loops[0].lanes[0], 0.5), Some(0.0));
}

/// Asserts that the area and the centroid of the only loop of `face` are `area` and `centroid`.
fn assert_area_centroid(world: &World, face: FaceId, area: f64, centroid: Vec2) {
    let lp = world.face(face).loops().next().expect("a loop");
    let (a, c) = lp.uv_area_centroid(1e-12).expect("converges");
    assert!((a - area).abs() < 1e-9 * area.abs(), "area {a} against {area}");
    assert!((c - centroid).length() < 1e-9, "centroid {c:?} against {centroid:?}");
}

#[test]
fn a_disc_encloses_its_area_about_its_centre_and_a_hole_the_negative() {
    // The sign as that of surrounds_face: the face inside the circle, or outside it.
    for (facing, direction, sign) in [
        (Facing::Outward, Direction::Along, 1.0),
        (Facing::Inward, Direction::Against, 1.0),
        (Facing::Outward, Direction::Against, -1.0),
        (Facing::Inward, Direction::Along, -1.0),
    ] {
        let mut world = World::new();
        let face = disc(&mut world, facing, direction);
        assert_area_centroid(&world, face, sign * 9.0 * PI, Vec2::ZERO);
    }
}

#[test]
fn a_rectangle_far_from_the_origin_has_its_centroid_in_its_middle() {
    for inside in [true, false] {
        let mut world = World::new();
        let plane = Surface::Plane(Plane::new(frame(0.0)));
        let at_v = |v: f64| Curve::Line(Line::new(Vec3::new(0.0, v, 0.0), Vec3::X));
        let at_u = |u: f64| Curve::Line(Line::new(Vec3::new(u, 0.0, 0.0), Vec3::Y));
        let (u, v) = ((1000.0, 1004.0), (-2000.0, -1997.0));
        let lp = rectangle(&mut world, &plane, u, v, at_v, at_u, inside);
        let face = sheet_face(&mut world, plane, vec![lp]);
        let area = if inside { 12.0 } else { -12.0 };
        assert_area_centroid(&world, face, area, Vec2::new(1002.0, -1998.5));
    }
}

#[test]
fn a_sector_of_a_sphere_closed_along_its_pole_counts_the_chord_there() {
    // Up the meridian at a + π/2 from the south pole to the latitude v0, back along it to a, down the meridian at a,
    // and along the pole: in (u, v) the rectangle [a, a + π/2] × [−π/2, v0], whose side at the pole has no lane.
    let mut world = World::new();
    let sphere = Surface::Sphere(Sphere::new(frame(0.0), 1.0));
    let (a, v0) = (1.0, 0.5);
    let south = world.add_vertex(sphere.eval(0.0, -FRAC_PI_2), None, None);
    let corners = [a, a + FRAC_PI_2].map(|u| world.add_vertex(sphere.eval(u, v0), None, None));
    let mut meridian = |u: f64, top: pm_topology::VertexId| {
        let out = sphere.eval(u, 0.0);
        let plane = Frame::new(Vec3::ZERO, out.cross(Vec3::Z), out).expect("not parallel");
        let edge = world.add_edge(
            Curve::Circle(Circle::new(plane, 1.0)),
            -FRAC_PI_2,
            v0,
            Some(south),
            Some(top),
            None,
            None,
        );
        (edge, PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0))))
    };
    let ((up, p_up), (down, p_down)) = (meridian(a + FRAC_PI_2, corners[1]), meridian(a, corners[0]));
    let latitude = world.add_edge(
        Curve::Circle(Circle::new(frame(sin(v0)), cos(v0))),
        a,
        a + FRAC_PI_2,
        Some(corners[0]),
        Some(corners[1]),
        None,
        None,
    );
    let lanes = vec![
        LaneSpec {
            edge: up,
            direction: Direction::Along,
            pcurve: p_up,
        },
        LaneSpec {
            edge: latitude,
            direction: Direction::Against,
            pcurve: rim(v0),
        },
        LaneSpec {
            edge: down,
            direction: Direction::Against,
            pcurve: p_down,
        },
    ];
    let face = sheet_face(&mut world, sphere, vec![LoopSpec { lanes }]);
    assert_eq!(world.face(face).loops().next().expect("a loop").winding(), (0, 0));
    let height = v0 + FRAC_PI_2;
    assert_area_centroid(
        &world,
        face,
        FRAC_PI_2 * height,
        Vec2::new(a + PI / 4.0, -FRAC_PI_2 + height / 2.0),
    );
}

#[test]
#[should_panic(expected = "a loop that winds encloses no area")]
fn a_loop_that_winds_has_no_centroid() {
    let mut world = World::new();
    let (face, _) = mantle(&mut world, Facing::Outward, Direction::Along);
    let lp = world.face(face).loops().next().expect("a rim");
    let _ = lp.uv_area_centroid(1e-12);
}

/// A sheet of planar quadrilaterals, each given by its four corners counterclockwise seen from its normal; corners that
/// are equal are one vertex, and two quadrilaterals with a side between the same two corners share its edge.
fn quads(world: &mut World, corners: &[[Vec3; 4]]) -> Vec<FaceId> {
    let body = world.add_body(BodyKind::Sheet, Name::numbered(None, Token::Extrude, 1));
    let shell = world.add_shell(body);
    let mut vertices: Vec<(Vec3, VertexId)> = Vec::new();
    let mut edges: Vec<((usize, usize), EdgeId)> = Vec::new();
    let mut faces = Vec::new();
    for quad in corners {
        let x = (quad[1] - quad[0]).normalized().expect("corners apart");
        let normal = x.cross(quad[3] - quad[0]).normalized().expect("a quadrilateral");
        let frame = Frame::new(quad[0], normal, x).expect("not parallel");
        let uv = |p: Vec3| Vec2::new((p - quad[0]).dot(frame.x()), (p - quad[0]).dot(frame.y()));
        let mut lanes = Vec::new();
        for k in 0..4 {
            let ends = [quad[k], quad[(k + 1) % 4]];
            let ids = ends.map(|p| match vertices.iter().position(|&(q, _)| q == p) {
                Some(i) => i,
                None => {
                    vertices.push((p, world.add_vertex(p, None, None)));
                    vertices.len() - 1
                }
            });
            let (from, to, direction) = if ids[0] < ids[1] {
                (ids[0], ids[1], Direction::Along)
            } else {
                (ids[1], ids[0], Direction::Against)
            };
            let (a, b) = (vertices[from].0, vertices[to].0);
            let edge = match edges.iter().find(|(key, _)| *key == (from, to)) {
                Some(&(_, edge)) => edge,
                None => {
                    let line = Line::new(a, (b - a).normalized().expect("corners apart"));
                    let ends = (Some(vertices[from].1), Some(vertices[to].1));
                    let edge = world.add_edge(Curve::Line(line), 0.0, a.dist(b), ends.0, ends.1, None, None);
                    edges.push(((from, to), edge));
                    edge
                }
            };
            let d = uv(b) - uv(a);
            lanes.push(LaneSpec {
                edge,
                direction,
                pcurve: PCurve::Line2(Line2::new(uv(a), d * (1.0 / d.length()))),
            });
        }
        let surface = Surface::Plane(Plane::new(frame));
        let name = Name::numbered(None, Token::Extrude, 2);
        faces.push(world.add_face(shell, surface, Facing::Outward, name, None, vec![LoopSpec { lanes }]));
    }
    faces
}

fn point(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

#[test]
fn the_smooth_closure_follows_chains_of_smooth_edges_nearest_first_and_stops_at_a_sharp_one() {
    // Three unit squares in a row on the ground plane, then one folded up at x = 3.
    let p = point;
    let flat = |x: f64| {
        [
            p(x, 0.0, 0.0),
            p(x + 1.0, 0.0, 0.0),
            p(x + 1.0, 1.0, 0.0),
            p(x, 1.0, 0.0),
        ]
    };
    let up = [p(3.0, 0.0, 0.0), p(3.0, 0.0, 1.0), p(3.0, 1.0, 1.0), p(3.0, 1.0, 0.0)];
    let mut world = World::new();
    let faces = quads(&mut world, &[flat(0.0), flat(1.0), flat(2.0), up]);
    let [a, b, c, folded] = faces[..] else {
        unreachable!("four faces")
    };
    let from_a = world.smooth_closure(&[a]);
    assert_eq!(from_a.adjacent, vec![b]);
    assert_eq!(from_a.reachable, vec![b, c]);
    // The set is never among its closure, and a face reached from two of the set comes once.
    let from_ends = world.smooth_closure(&[a, c]);
    assert_eq!((from_ends.adjacent, from_ends.reachable), (vec![b], vec![b]));
    // Across the fold nothing is smooth.
    assert_eq!(world.smooth_closure(&[folded]), SmoothNeighbours::default());
    assert_eq!(world.smooth_closure(&[]), SmoothNeighbours::default());
}

#[test]
fn an_edge_stored_as_smooth_joins_its_faces_whatever_their_normals() {
    // Two squares at a right angle along an edge marked smooth: the stored mark is taken as it is.
    let p = point;
    let mut world = World::new();
    let faces = quads(
        &mut world,
        &[
            [p(0.0, 0.0, 0.0), p(1.0, 0.0, 0.0), p(1.0, 1.0, 0.0), p(0.0, 1.0, 0.0)],
            [p(1.0, 0.0, 0.0), p(1.0, 0.0, 1.0), p(1.0, 1.0, 1.0), p(1.0, 1.0, 0.0)],
        ],
    );
    let [flat, wall] = faces[..] else {
        unreachable!("two faces")
    };
    assert!(world.smooth_closure(&[flat]).reachable.is_empty());
    let shared = world
        .face(flat)
        .lanes()
        .find(|lane| lane.partner().is_some())
        .expect("the edge between them")
        .edge()
        .id();
    world.edge_mut(shared).set_smooth(true);
    assert_eq!(world.smooth_closure(&[flat]).reachable, vec![wall]);
}
