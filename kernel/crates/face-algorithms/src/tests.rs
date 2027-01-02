//! Tests of the face algorithms on bodies built by hand: boxes with exact planes and lines, and a cylinder with ring
//! edges.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, SQRT_2, TAU};
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    BranchEnds, Contact, CurveOverlap, CurveSurfacePoint, Hints, IntersectionAnswers, IntersectionBranch,
    IntersectionError, IntersectionPoint, Lying, Orientation, PointKind, SurfaceIntersection, UncertainReason,
    UncertainRegion, Verify,
};
use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, Circle, Curve, CurveEval, Cylinder, Ellipse,
    ExtrusionSurface, Frame, KnotVector, Law, Line, Line2, NormalSide, NurbsCurve, NurbsCurve2, NurbsSurface,
    OffsetSurface, PCurve, PCurveEval, ParameterAxis, Plane, Sinusoid2, Sphere, Surface, SurfaceCurve, SurfaceEval,
    SweepSurface, Torus, Twist,
};
use pm_naming::{Name, Token};
use pm_numerics::{
    Box2, Box3, FIT_ACCURACY, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Range, Transform, Vec2, Vec3, atan, cos, part_bound,
    sin, sqrt,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{
    BodyId, BodyKind, Direction, EdgeId, FaceId, FaceRef, Facing, LanePos, LaneSpec, LoopSpec, ShellId, VertexId, World,
};

use crate::classify::{Way, classify, first_crossing};
use crate::face_face::{First, RingCurve, Side, beside_branch, coincidence_by, encloses_nothing, lying_on, tolerance};
use crate::lower::{crossing_at_end, touch_at_end, touch_at_end_on_face};
use crate::prelude::*;
use crate::test_support::{ROUND_RANGE, on_top, top_and_round};
use crate::{
    Containment, Containment3, Convexity, Cusp, EnclosedFace, FaceExtent, FaceIndex, FaceIntersection, FacePlace,
    LaneIndex, LineCrossingError, NearestFaces, NoSides, Passage, RangeEnds, SelfContact, Transition, settle_uncertain,
};

fn name(n: u32) -> Name {
    Name::numbered(None, Token::Extrude, n)
}

/// The corners of the six faces of a box, counterclockwise seen from outside, with the outward normal; corner i has
/// x from bit 0, y from bit 1, z from bit 2.
const BOX_FACES: [([usize; 4], [f64; 3]); 6] = [
    ([0, 2, 3, 1], [0.0, 0.0, -1.0]),
    ([4, 5, 7, 6], [0.0, 0.0, 1.0]),
    ([0, 1, 5, 4], [0.0, -1.0, 0.0]),
    ([2, 6, 7, 3], [0.0, 1.0, 0.0]),
    ([0, 4, 6, 2], [-1.0, 0.0, 0.0]),
    ([1, 3, 7, 5], [1.0, 0.0, 0.0]),
];

/// A box from `min` to `max` in `world`: 6 planar faces (in the order of [`BOX_FACES`]), 12 line edges, 8 vertices.
pub(crate) fn cuboid(world: &mut World, n: u32, min: Vec3, max: Vec3) -> BodyId {
    let corner = |i: usize| {
        Vec3::new(
            if i & 1 == 0 { min.x } else { max.x },
            if i & 2 == 0 { min.y } else { max.y },
            if i & 4 == 0 { min.z } else { max.z },
        )
    };
    let body = world.add_body(BodyKind::Solid, name(n));
    let shell = world.add_shell(body);
    let vertices: Vec<VertexId> = (0..8).map(|i| world.add_vertex(corner(i), None, None)).collect();
    let mut edges: Vec<(usize, usize, EdgeId)> = Vec::new();
    for a in 0..8 {
        for bit in [1, 2, 4] {
            if a & bit == 0 {
                let b = a | bit;
                let d = corner(b) - corner(a);
                let line = Curve::Line(Line::new(corner(a), d.normalized().expect("not zero")));
                let e = world.add_edge(line, 0.0, d.length(), Some(vertices[a]), Some(vertices[b]), None, None);
                edges.push((a, b, e));
            }
        }
    }
    for (k, (corners, normal)) in BOX_FACES.iter().enumerate() {
        let outward = Vec3::new(normal[0], normal[1], normal[2]);
        let plane = Plane::new(
            Frame::new(corner(corners[0]), outward, Vec3::X)
                .or_else(|| Frame::new(corner(corners[0]), outward, Vec3::Y))
                .expect("not parallel"),
        );
        let lanes = (0..4)
            .map(|i| {
                let (a, b) = (corners[i], corners[(i + 1) % 4]);
                let &(s, _, edge) = edges
                    .iter()
                    .find(|&&(s, e, _)| (s, e) == (a, b) || (s, e) == (b, a))
                    .expect("adjacent corners have an edge");
                LaneSpec {
                    edge,
                    direction: if s == a { Direction::Along } else { Direction::Against },
                    pcurve: {
                        let e = world.edge(edge);
                        e.curve().on_plane(&plane, e.t0(), e.t1()).0
                    },
                }
            })
            .collect();
        world.add_face(
            shell,
            Surface::Plane(plane),
            Facing::Outward,
            name(100 * n + k as u32),
            None,
            vec![LoopSpec { lanes }],
        );
    }
    body
}

/// The face of the body with the k-th entry of [`BOX_FACES`] (faces are created in that order).
fn box_face(world: &World, body: BodyId, k: usize) -> FaceId {
    let mut faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    faces.sort_unstable();
    faces[k]
}

/// The unit cube.
fn unit(world: &mut World) -> BodyId {
    cuboid(world, 1, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0))
}

/// A cylinder about z of radius 1 and height 2 from z = 0: a mantle with two ring edges and two planar caps.
fn cylinder(world: &mut World) -> BodyId {
    cylinder_at(world, 0.0, 1.0)
}

/// A cylinder about z of radius `r` and height 2 from z = `z0`, as [`cylinder`].
fn cylinder_at(world: &mut World, z0: f64, r: f64) -> BodyId {
    cylinder_from(world, Vec3::new(0.0, 0.0, z0), r)
}

/// A cylinder along z of radius `r` and height 2 whose bottom has its centre at `base`, as [`cylinder`].
fn cylinder_from(world: &mut World, base: Vec3, r: f64) -> BodyId {
    let body = world.add_body(BodyKind::Solid, name(5));
    let shell = world.add_shell(body);
    let frame = |z: f64| Frame::new(base + Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    let ring = |w: &mut World, z: f64| {
        w.add_edge(
            Curve::Circle(Circle::new(frame(z), r)),
            0.0,
            TAU,
            None,
            None,
            None,
            None,
        )
    };
    let (bottom, top) = (ring(world, 0.0), ring(world, 2.0));
    let rim = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)));
    let single = |edge, direction, pcurve| LoopSpec {
        lanes: vec![LaneSpec {
            edge,
            direction,
            pcurve,
        }],
    };
    world.add_face(
        shell,
        Surface::Cylinder(Cylinder::new(frame(0.0), r)),
        Facing::Outward,
        name(51),
        None,
        vec![
            single(bottom, Direction::Along, rim(0.0)),
            single(top, Direction::Against, rim(2.0)),
        ],
    );
    for (edge, z, facing, direction) in [
        (bottom, 0.0, Facing::Inward, Direction::Against),
        (top, 2.0, Facing::Outward, Direction::Along),
    ] {
        let plane = Plane::new(frame(z));
        let pcurve = {
            let e = world.edge(edge);
            e.curve().on_plane(&plane, e.t0(), e.t1()).0
        };
        world.add_face(
            shell,
            Surface::Plane(plane),
            facing,
            name(52),
            None,
            vec![single(edge, direction, pcurve)],
        );
    }
    body
}

/// The (u, v) of a point of the plane of a face.
fn uv_of(world: &World, face: FaceId, p: Vec3) -> Vec2 {
    let Surface::Plane(plane) = world.face(face).surface() else {
        panic!("a planar face");
    };
    let l = plane.frame().local(p);
    Vec2::new(l.x, l.y)
}

/// Where `uv` lies relative to `face`, asked of every lane and of those an index finds, which tell the same.
fn classified(face: FaceRef<'_>, uv: Vec2) -> Containment {
    let found = face.classify(uv);
    assert_eq!(
        face.classify_with(uv, &LaneIndex::new(face)),
        found,
        "with an index at {uv:?}"
    );
    found
}

#[test]
fn a_point_lies_inside_outside_or_on_the_boundary_of_a_square() {
    let mut world = World::new();
    let body = unit(&mut world);
    let top = box_face(&world, body, 1);
    let face = world.face(top);
    assert_eq!(
        face.classify(uv_of(&world, top, Vec3::new(0.3, 0.6, 1.0))),
        Containment::Inside
    );
    assert_eq!(
        face.classify(uv_of(&world, top, Vec3::new(1.3, 0.6, 1.0))),
        Containment::Outside
    );
    assert_eq!(
        face.classify(uv_of(&world, top, Vec3::new(-2.0, -2.0, 1.0))),
        Containment::Outside
    );
    let on = face.classify(uv_of(&world, top, Vec3::new(1.0 + 0.5 * LINEAR_RESOLUTION, 0.4, 1.0)));
    assert!(
        matches!(on, Containment::Boundary(_, t) if (t - 0.4).abs() < 1e-9),
        "{on:?}"
    );
    // The path from the middle of the first lane to a point straight across passes the far corner region: still clean.
    for i in 0..10 {
        for j in 0..10 {
            let p = Vec3::new(0.05 + 0.1 * i as f64, 0.05 + 0.1 * j as f64, 1.0);
            assert_eq!(face.classify(uv_of(&world, top, p)), Containment::Inside, "{p:?}");
        }
    }
}

/// Cuts a circle of radius 0.2 about (0.5, 0.5) into the top of the unit cube, clockwise from above so that the new
/// face is the rest; returns (top with the hole, disk).
fn holed(world: &mut World, body: BodyId) -> (FaceId, FaceId) {
    holed_at(world, body, Vec3::new(0.5, 0.5, 1.0), 0.2)
}

/// As [`holed`] for the top of a box, a circle of radius `r` about `centre` on it.
fn holed_at(world: &mut World, body: BodyId, centre: Vec3, r: f64) -> (FaceId, FaceId) {
    let top = box_face(world, body, 1);
    let frame = Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel");
    let circle = Curve::Circle(Circle::new(frame, r));
    let ring = world.add_edge(circle, 0.0, TAU, None, None, None, None);
    let Surface::Plane(plane) = world.face(top).surface().clone() else {
        panic!("a planar face");
    };
    let pcurve = {
        let e = world.edge(ring);
        e.curve().on_plane(&plane, e.t0(), e.t1()).0
    };
    let spec = LoopSpec {
        lanes: vec![LaneSpec {
            edge: ring,
            direction: Direction::Along,
            pcurve,
        }],
    };
    let disk = world.cut_ring(top, spec, &[]).expect("a ring in a plane separates");
    (top, disk)
}

/// The regular polygon of `corners` corners on the unit circle.
fn regular(corners: usize) -> Vec<(f64, f64)> {
    (0..corners)
        .map(|k| {
            let angle = TAU * k as f64 / corners as f64;
            (cos(angle), sin(angle))
        })
        .collect()
}

#[test]
fn the_two_trims_of_a_holed_face_are_separate_chains_unless_one_has_a_corner() {
    // A polygon of 120 corners turns by 3 degrees at each: kinks, no corners.
    let round = regular(120);
    let small = |scale: f64, points: &[(f64, f64)]| -> Vec<(f64, f64)> {
        points.iter().rev().map(|&(x, y)| (scale * x, scale * y)).collect()
    };
    let mut world = World::new();
    let band = polygon_sheet(&mut world, &[&round, &small(0.5, &round)]);
    let sides = world.face(band).sides().expect("two rims without a corner");
    assert_eq!(sides.iter().map(Vec::len).collect::<Vec<_>>(), [120, 120]);
    assert!(world.face(band).side_lanes().is_empty());
    let holed = polygon_sheet(&mut world, &[&round, &small(0.5, &regular(4))]);
    assert_eq!(world.face(holed).sides(), Err(NoSides::RimCorners(4)));
    // Just below, at and just above the bound of 5 degrees: 73, 72 and 71 corners turn by 4.93, 5 and 5.07.
    for (corners, expected) in [(73, Ok(73)), (72, Ok(72)), (71, Err(NoSides::RimCorners(71)))] {
        let holed = polygon_sheet(&mut world, &[&round, &small(0.5, &regular(corners))]);
        let hole = world.face(holed).sides().map(|sides| sides[1].len());
        assert_eq!(hole, expected, "{corners} corners");
    }
}

#[test]
fn a_loop_is_cut_at_its_four_clear_corners_and_its_kinks_stay_within_the_sides() {
    // A rectangle whose lower side has a kink of 1 degree in its middle and whose right one bends by 20, wherever the
    // loop starts.
    let kink = 0.5 * 1f64.to_radians();
    let bend = 0.5 * 20f64.to_radians();
    let outline = [
        (0.0, 0.0),
        (2.0, -2.0 * kink),
        (4.0, 0.0),
        (4.0 + bend, 1.0),
        (4.0, 2.0),
        (0.0, 2.0),
    ];
    for start in 0..outline.len() {
        let mut world = World::new();
        let mut turned = outline;
        turned.rotate_left(start);
        let face = polygon_sheet(&mut world, &[&turned]);
        let sides = world.face(face).sides().expect("four corners");
        let mut pieces: Vec<usize> = sides.iter().map(Vec::len).collect();
        assert_eq!(pieces.len(), 4, "from {start}");
        assert_eq!(
            world.face(face).side_lanes().iter().map(Vec::len).collect::<Vec<_>>(),
            pieces
        );
        pieces.sort_unstable();
        assert_eq!(pieces, [1, 1, 2, 2], "from {start}");
        // Every side begins at a corner of the rectangle.
        for lanes in world.face(face).side_lanes() {
            let point = world.lane(lanes[0]).start_vertex().expect("a vertex").point();
            assert!(
                [(0.0, 0.0), (4.0, 0.0), (4.0, 2.0), (0.0, 2.0)]
                    .iter()
                    .any(|&(x, y)| point.coincides(Vec3::new(x, y, 0.0), LINEAR_RESOLUTION)),
                "from {start}: {point:?}"
            );
        }
    }
}

#[test]
fn a_loop_that_turns_at_four_vertices_only_is_cut_there_and_a_fifth_kink_leaves_it_open() {
    // A triangle whose lower side has a kink of 2 degrees in its middle, then one with a second kink beside it.
    let depth = 2.0 * 1f64.to_radians();
    let mut world = World::new();
    let four = polygon_sheet(&mut world, &[&[(0.0, 0.0), (2.0, -depth), (4.0, 0.0), (2.0, 3.0)]]);
    let sides = world.face(four).sides().expect("four vertices at which it turns");
    assert_eq!(sides.iter().map(Vec::len).collect::<Vec<_>>(), [1; 4]);
    let five = polygon_sheet(
        &mut world,
        &[&[(0.0, 0.0), (1.0, -depth), (3.0, -depth), (4.0, 0.0), (2.0, 3.0)]],
    );
    assert_eq!(world.face(five).sides(), Err(NoSides::Corners(3)));
}

#[test]
fn a_face_without_sides_says_how_many_corners_and_loops_it_has() {
    let of = |loops: &[&[(f64, f64)]]| {
        let mut world = World::new();
        let face = polygon_sheet(&mut world, loops);
        assert!(world.face(face).side_lanes().is_empty());
        world.face(face).sides().expect_err("no four sides")
    };
    assert_eq!(of(&[&regular(3)]), NoSides::Corners(3));
    assert_eq!(of(&[&regular(5)]), NoSides::Corners(5));
    // A rectangle with a corner cut off.
    assert_eq!(
        of(&[&[(0.0, 0.0), (3.0, 0.0), (4.0, 1.0), (4.0, 4.0), (0.0, 4.0)]]),
        NoSides::Corners(5)
    );
    let hole = |x: f64| [(x, 0.4), (x, 0.6), (x + 0.2, 0.6), (x + 0.2, 0.4)];
    assert_eq!(
        of(&[
            &[(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)],
            &hole(0.2),
            &hole(0.6)
        ]),
        NoSides::Loops(3)
    );
    // The disk cut out of a square: one closed Edge without a Vertex.
    let mut world = World::new();
    let body = unit(&mut world);
    let (_, disk) = holed(&mut world, body);
    assert_eq!(world.face(disk).sides(), Err(NoSides::Corners(0)));
}

#[test]
fn a_face_is_cut_into_sides_at_four_picked_vertices_of_its_loop_in_any_order() {
    let mut world = World::new();
    let body = unit(&mut world);
    let (top, bottom) = (box_face(&world, body, 1), box_face(&world, body, 0));
    let corners = |face: FaceId| -> [VertexId; 4] {
        let around = world.face(face).loops().next().expect("a loop");
        let vertices: Vec<VertexId> = around
            .lanes()
            .filter_map(|lane| lane.end_vertex())
            .map(|vertex| vertex.id())
            .collect();
        vertices.try_into().expect("four corners")
    };
    let picked = corners(top);
    let sides = world.face(top).side_lanes_at(picked);
    assert_eq!(sides, world.face(top).side_lanes(), "the corners the loop has");
    let [a, b, c, d] = picked;
    assert_eq!(world.face(top).side_lanes_at([c, a, d, b]), sides);
    // Vertices of another face, and one named twice, cut no four sides.
    assert!(world.face(top).side_lanes_at(corners(bottom)).is_empty());
    assert!(world.face(top).side_lanes_at([a, b, c, a]).is_empty());
    // A loop of two chains has no four sides at all.
    let (holed, _) = holed(&mut world, body);
    assert!(world.face(holed).side_lanes_at(picked).is_empty());
}

#[test]
fn a_hole_is_outside_and_the_disk_cut_out_is_inside_itself() {
    let mut world = World::new();
    let body = unit(&mut world);
    let (top, disk) = holed(&mut world, body);
    let at = |p: Vec3| uv_of(&world, top, p);
    assert_eq!(
        classified(world.face(top), at(Vec3::new(0.5, 0.5, 1.0))),
        Containment::Outside
    );
    assert_eq!(
        classified(world.face(top), at(Vec3::new(0.1, 0.5, 1.0))),
        Containment::Inside
    );
    assert_eq!(
        classified(world.face(disk), at(Vec3::new(0.5, 0.55, 1.0))),
        Containment::Inside
    );
    assert_eq!(
        classified(world.face(disk), at(Vec3::new(0.9, 0.5, 1.0))),
        Containment::Outside
    );
    let inner = world.face(top).inner_point();
    assert_eq!(classified(world.face(top), inner), Containment::Inside);
    let middle = world.face(disk).inner_point();
    assert!((world.face(disk).point(middle) - Vec3::new(0.5, 0.5, 1.0)).length() < 0.2);
}

/// The unit square in the plane z = 0 as a sheet of one face that looks to `facing`, run around with the face on the left
/// seen from there. The side along y = 1 ends `past` beyond the corner (0, 1), before it if negative; the vertex there
/// holds both ends.
fn square_with_an_open_corner(world: &mut World, facing: Facing, past: f64) -> FaceId {
    let plane = Surface::Plane(Plane::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
    ));
    let body = world.add_body(BodyKind::Sheet, name(10));
    let shell = world.add_shell(body);
    let corners = [Vec2::ZERO, Vec2::X, Vec2::new(1.0, 1.0), Vec2::Y];
    let place = |uv: Vec2| Vec3::new(uv.x, uv.y, 0.0);
    let vertices = corners.map(|c| {
        let tol = c.coincides(Vec2::Y, LINEAR_RESOLUTION).then(|| 2.0 * past.abs());
        world.add_vertex(place(c), tol, None)
    });
    let direction = match facing {
        Facing::Outward => Direction::Along,
        Facing::Inward => Direction::Against,
    };
    let mut lanes: Vec<LaneSpec> = (0..corners.len())
        .map(|i| {
            let j = (i + 1) % corners.len();
            let along = corners[j] - corners[i];
            let length = if i == 2 { 1.0 + past } else { 1.0 };
            let edge = world.add_edge(
                Curve::Line(Line::new(place(corners[i]), place(along))),
                0.0,
                length,
                Some(vertices[i]),
                Some(vertices[j]),
                None,
                None,
            );
            LaneSpec {
                edge,
                direction,
                pcurve: PCurve::Line2(Line2::new(corners[i], along)),
            }
        })
        .collect();
    if facing == Facing::Inward {
        lanes.reverse();
    }
    world.add_face(shell, plane, facing, name(100), None, vec![LoopSpec { lanes }])
}

#[test]
fn a_path_through_the_open_corner_of_a_face_counts_alike_on_both_sides_of_its_surface() {
    // At the corner (0, 1) of the unit square the side along y = 1 ends 4·10⁻⁴ before the other side or runs as far
    // past it, within the tolerance of the vertex: a path from the middle of a side to a place beside the corner passes
    // between the ends of both, or crosses the end that runs past. The square divides the places around the corner,
    // whichever way the face looks.
    for facing in [Facing::Outward, Facing::Inward] {
        for past in [-4e-4, 4e-4] {
            let mut world = World::new();
            let id = square_with_an_open_corner(&mut world, facing, past);
            let face = world.face(id);
            let (index, loops) = (LaneIndex::new(face), own_loops(face));
            let offsets = [-6e-4, -3e-4, -1.5e-4, 1.5e-4, 3e-4, 6e-4];
            for (dx, dy) in offsets.iter().flat_map(|&x| offsets.map(|y| (x, y))) {
                let uv = Vec2::new(dx, 1.0 + dy);
                let side = if dx > 0.0 && dy < 0.0 {
                    Containment::Inside
                } else {
                    Containment::Outside
                };
                let case = format!("{facing:?}, {past} past the corner, at {uv:?}");
                assert_eq!(face.classify(uv), side, "{case}");
                assert_eq!(face.classify_with(uv, &index), side, "{case}, with the index");
                assert_eq!(face.try_classify_against(&loops, uv), Some(side), "{case}, planned");
            }
        }
    }
}

#[test]
fn a_path_leaving_a_sharp_tip_almost_along_it_is_retried() {
    // A thin ellipse cut into the top of the unit cube: semi-axes 0.4 and 0.004 about (0.5, 0.5), so its tips bend
    // with the curvature 0.4 / 0.004² = 25000, like the tip of the intersection of two cylinders of nearly equal radii
    // in the parameter plane. The middle of its ring edge, the start of the path, is the tip at (0.1, 0.5).
    let mut world = World::new();
    let body = unit(&mut world);
    let top = box_face(&world, body, 1);
    let frame = Frame::new(Vec3::new(0.5, 0.5, 1.0), Vec3::Z, Vec3::X).expect("not parallel");
    let ellipse = Curve::Ellipse(Ellipse::new(frame, 0.4, 0.004));
    let ring = world.add_edge(ellipse, 0.0, TAU, None, None, None, None);
    let Surface::Plane(plane) = world.face(top).surface().clone() else {
        panic!("a planar face");
    };
    let pcurve = {
        let e = world.edge(ring);
        e.curve().on_plane(&plane, e.t0(), e.t1()).0
    };
    let spec = LoopSpec {
        lanes: vec![LaneSpec {
            edge: ring,
            direction: Direction::Along,
            pcurve,
        }],
    };
    let sliver = world.cut_ring(top, spec, &[]).expect("a ring in a plane separates");
    let face = world.face(sliver);
    let tip = world.edge(ring).curve().eval(PI);
    assert!(tip.dist(Vec3::new(0.1, 0.5, 1.0)) < 1e-12);
    // Far below the sliver, the path from the tip leaves it at 3 · 10⁻⁴ rad from its tangent, towards the inside: by
    // that angle alone it would enter, while the tip bends away within a few 10⁻⁸.
    let below = Vec3::new(0.1 + 1e-4, 0.2, 1.0);
    assert_eq!(classified(face, uv_of(&world, sliver, below)), Containment::Outside);
    assert_eq!(
        classified(face, uv_of(&world, sliver, Vec3::new(0.3, 0.5, 1.0))),
        Containment::Inside
    );
}

#[test]
fn classifying_with_the_index_of_the_lanes_gives_the_same_answers() {
    // The special case (only the lanes the index finds near the point and the paths) against the general one (every
    // lane), in a face with a hole and on the periodic mantle of a cylinder, also outside its range in u.
    let mut world = World::new();
    let body = unit(&mut world);
    let (top, disk) = holed(&mut world, body);
    let round = cylinder(&mut world);
    let mantle = world.body(round).faces().next().expect("faces").id();
    for face in [top, disk, mantle] {
        let f = world.face(face);
        let index = LaneIndex::new(f);
        let range = f.uv_box();
        let (lo, hi) = if range.is_finite() {
            (range.min, range.max)
        } else {
            (Vec2::new(-1.0, -1.0), Vec2::new(8.0, 3.0))
        };
        let steps = 23;
        for i in 0..=steps {
            for j in 0..=steps {
                let uv = Vec2::new(
                    lo.x - 0.1 + (hi.x - lo.x + 0.2) * i as f64 / steps as f64,
                    lo.y - 0.1 + (hi.y - lo.y + 0.2) * j as f64 / steps as f64,
                );
                assert_eq!(f.classify_with(uv, &index), f.classify(uv), "at {uv:?} on {face:?}");
            }
        }
        let shifted = Vec2::new(3.0 + 2.0 * TAU, 1.0);
        assert_eq!(f.classify_with(shifted, &index), f.classify(shifted));
    }
}

/// A curve from `a` to `b` over [0, |b − a|] in `spans` pieces that rises and falls by `height` along y in each.
fn ripple(a: Vec3, b: Vec3, spans: usize, height: f64) -> Curve {
    let length = a.dist(b);
    let breaks: Vec<f64> = (0..=spans).map(|k| length * k as f64 / spans as f64).collect();
    let pieces: Vec<[Vec3; 6]> = (0..spans)
        .map(|k| {
            std::array::from_fn(|i| {
                let along = k as f64 + i as f64 / 5.0;
                a + (b - a) * (along / spans as f64) + Vec3::Y * (height * sin(TAU * along))
            })
        })
        .collect();
    let curve = NurbsCurve::from_c2_quintics(&breaks, &pieces, None).expect("regular");
    Curve::Nurbs(Arc::new(curve))
}

#[test]
fn a_point_just_beside_a_long_lane_is_classified_by_a_short_path_across_it() {
    // A side of forty pieces that ripples by a fifth of the resolution, and points 10⁻⁴ to both sides of it: a path
    // from its middle to one a quarter of its length away stays within the tolerance of the lane over a tenth of that
    // way. With an index the path starts beside the point, and nothing is searched for how near it runs to the lane: at
    // most the point is projected onto the edges beside it, to tell that it lies off them.
    use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};
    let mut world = World::new();
    let (sheet, _) = sheet_with_a_side(&mut world, |a, b| ripple(a, b, 40, 0.2 * LINEAR_RESOLUTION));
    let face = world.face(sheet);
    let index = LaneIndex::new(face);
    let counted = |uv: Vec2, index: Option<&LaneIndex>| {
        let (answer, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || match index {
            Some(index) => face.classify_with(uv, index),
            None => face.classify(uv),
        });
        (answer, record.expect("recorded").counters.get(Counter::Projections))
    };
    for x in [0.05, 1.0, 2.0, 3.03, 3.95] {
        // The nearer pair lies past the tolerance of the edge, but its paths are too short for the coarse one.
        for off in [1e-4, 1.5 * LINEAR_RESOLUTION] {
            for (y, expected) in [(off, Containment::Inside), (-off, Containment::Outside)] {
                let (nearby, few) = counted(Vec2::new(x, y), Some(&index));
                let (general, many) = counted(Vec2::new(x, y), None);
                assert_eq!((nearby, general), (expected, expected), "at ({x}, {y})");
                assert!(few <= 3, "at ({x}, {y}): {few}");
                assert!(
                    x == 2.0 || many > 50,
                    "at ({x}, {y}): {many} from the middle of the lane"
                );
            }
        }
    }
    // Beyond its corner at the origin every lane is nearest with an end, from which no path starts: the paths from the
    // middles of the lanes tell these points.
    for (x, y) in [
        (-1e-3, -1e-3),
        (-1e-3, 1e-4),
        (1e-4, -1e-3),
        (-4e-5, -4e-5),
        (-1e-5, -1e-5),
    ] {
        let uv = Vec2::new(x, y);
        assert_eq!(face.classify_with(uv, &index), Containment::Outside, "at {uv:?}");
        assert_eq!(face.classify(uv), Containment::Outside, "at {uv:?} without an index");
    }
}

/// A sheet in the ground plane whose one loop runs along straight sides through `corners`. The side from each to the
/// next is moved by what `moved` gives for its index and runs `over` past both corners, or ends as far short of them
/// where that is negative; the vertices lie at the corners with the tolerance `tol`. On an inward face the loop runs
/// the other way.
fn sheet_of_sides(
    world: &mut World,
    facing: Facing,
    corners: &[(f64, f64)],
    moved: impl Fn(usize) -> Vec3,
    (over, tol): (f64, f64),
) -> FaceId {
    let mut corners: Vec<Vec3> = corners.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
    // Seen from the other side of the plane the same loop runs the other way.
    if facing == Facing::Inward {
        corners.reverse();
    }
    let body = world.add_body(BodyKind::Sheet, name(8));
    let shell = world.add_shell(body);
    let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    let vertices: Vec<_> = corners.iter().map(|&p| world.add_vertex(p, Some(tol), None)).collect();
    let lanes = (0..corners.len())
        .map(|i| {
            let next = (i + 1) % corners.len();
            let along = (corners[next] - corners[i]).normalized().expect("not zero");
            let line = Curve::Line(Line::new(corners[i] + moved(i), along));
            let (t0, t1) = (-over, corners[i].dist(corners[next]) + over);
            let ends = [vertices[i], vertices[next]].map(Some);
            LaneSpec {
                pcurve: line.on_plane(&plane, t0, t1).0,
                edge: world.add_edge(line, t0, t1, ends[0], ends[1], None, None),
                direction: Direction::Along,
            }
        })
        .collect();
    world.add_face(
        shell,
        Surface::Plane(plane),
        facing,
        name(80),
        None,
        vec![LoopSpec { lanes }],
    )
}

#[test]
fn a_ring_whose_ends_lie_farther_apart_than_the_finest_tolerance_does_not_wind() {
    // A disk of radius 2 in a flat patch 4000 wide over [-1/2, 1/2]². Its one edge ends 2·10⁻⁸ farther out than it
    // starts: a ring closed far within the linear resolution, but in the parameters of the patch not within the finest
    // tolerance of a path, about 10⁻¹². A short path that starts less than that before its end meets it there; it goes
    // around no period, and there is no next copy that would report that. The last piece of the edge is short, so that
    // the place beside a point is found that near to the end, and the ends lie at the origin of the parameter plane,
    // where the numbers tell such places apart.
    const WIDE: f64 = 4000.0;
    const GAP: f64 = 2e-8;
    const PIECES: usize = 40;
    const LAST: f64 = 1.0 / 2000.0;
    let length = 2.0 * TAU;
    let breaks: Vec<f64> = (0..PIECES)
        .map(|k| length * k as f64 / PIECES as f64)
        .chain([length * (1.0 - LAST), length])
        .collect();
    let around = |size: f64| {
        // The place at t, and what it moves by per unit of t and per square of it.
        let at = |t: f64| {
            let (along, across) = (
                Vec3::new(cos(t / 2.0), sin(t / 2.0), 0.0),
                Vec3::new(-sin(t / 2.0), cos(t / 2.0), 0.0),
            );
            let (radius, growth) = (2.0 + GAP * t / length, GAP / length);
            let place = along * radius - Vec3::X * 2.0;
            let (speed, turn) = (
                along * growth + across * (radius / 2.0),
                across * growth - along * (radius / 4.0),
            );
            [place * size, speed * size, turn * size]
        };
        let piece = |ends: &[f64]| {
            let ([p, dp, ddp], [q, dq, ddq]) = (at(ends[0]), at(ends[1]));
            let h = ends[1] - ends[0];
            let (from, to) = (p + dp * (h / 5.0), q - dq * (h / 5.0));
            let beside = |near: Vec3, end: Vec3, bend: Vec3| near * 2.0 - end + bend * (h * h / 20.0);
            [p, from, beside(from, p, ddp), beside(to, q, ddq), to, q]
        };
        let pieces: Vec<[Vec3; 6]> = breaks.windows(2).map(piece).collect();
        Curve::Nurbs(Arc::new(
            NurbsCurve::from_c2_quintics(&breaks, &pieces, None).expect("regular"),
        ))
    };
    let rim = around(1.0);
    assert!(rim.eval(0.0).coincides(rim.eval(length), LINEAR_RESOLUTION));
    let knots = || Arc::new(KnotVector::new(1, vec![-0.5, -0.5, 0.5, 0.5], false).expect("knots"));
    let corners = [(-0.5, -0.5), (-0.5, 0.5), (0.5, -0.5), (0.5, 0.5)];
    let corners = corners.map(|(x, y)| Vec3::new(x, y, 0.0) * WIDE).to_vec();
    let patch = NurbsSurface::new(knots(), knots(), corners, Vec::new()).expect("regular");
    let mut world = World::new();
    let body = world.add_body(BodyKind::Sheet, name(8));
    let shell = world.add_shell(body);
    let lane = LaneSpec {
        pcurve: around(1.0 / WIDE).on_plane(&Plane::new(Frame::WORLD), 0.0, length).0,
        edge: world.add_edge(rim.clone(), 0.0, length, None, None, None, None),
        direction: Direction::Along,
    };
    let loops = vec![LoopSpec { lanes: vec![lane] }];
    let patch = Surface::Nurbs(Arc::new(patch));
    let disk = world.add_face(shell, patch, Facing::Outward, name(80), None, loops);
    let face = world.face(disk);
    let index = LaneIndex::new(face);
    for from_end in [0.0, 1e-9, 1e-3] {
        for at in [rim.eval(from_end), rim.eval(length - from_end)] {
            for off in [2e-5, 1e-3, 1e-2] {
                let place = |by: f64| (Vec2::new(at.x, at.y) + Vec2::new(at.x + 2.0, at.y) * (by / 2.0)) * (1.0 / WIDE);
                for (uv, expected) in [(place(off), Containment::Outside), (place(-off), Containment::Inside)] {
                    let context = format!("{off} beside the ring {from_end} from an end, at {uv:?}");
                    assert_eq!(face.classify_with(uv, &index), expected, "{context}");
                    assert_eq!(face.classify(uv), expected, "{context} without an index");
                }
            }
        }
    }
}

#[test]
fn a_point_beside_two_lanes_that_lie_on_each_other_is_told_by_another_lane() {
    // A slit from the lower side and one that sticks out of the right side as a spike: their two sides lie on each
    // other within the tolerance, the second beside the first or past it. A path that started on either would take the
    // noise between them for the slit.
    let slit = [
        (0.0, 0.0),
        (2.0, 0.0),
        (2.0, 2.0),
        (2.0, 0.0),
        (4.0, 0.0),
        (4.0, 4.0),
        (0.0, 4.0),
    ];
    let spike = [
        (0.0, 0.0),
        (4.0, 0.0),
        (4.0, 2.0),
        (6.0, 2.0),
        (4.0, 2.0),
        (4.0, 4.0),
        (0.0, 4.0),
    ];
    for (corners, second, way, expected) in [
        (slit, 2, Vec3::X, Containment::Inside),
        (spike, 3, Vec3::Y, Containment::Outside),
    ] {
        for beside in [-2e-8, 0.0, 2e-8] {
            let mut world = World::new();
            let moved = |side: usize| if side == second { way * beside } else { Vec3::ZERO };
            let sheet = sheet_of_sides(&mut world, Facing::Outward, &corners, moved, (0.0, LINEAR_RESOLUTION));
            let face = world.face(sheet);
            let index = LaneIndex::new(face);
            // Along the two sides and to both sides of them.
            let from = Vec2::new(corners[second].0, corners[second].1);
            let to = Vec2::new(corners[second + 1].0, corners[second + 1].1);
            for (share, off) in [0.1, 0.5, 0.9].into_iter().flat_map(|k| [-3e-5, 3e-5].map(|d| (k, d))) {
                let uv = from + (to - from) * share + Vec2::new(way.x, way.y) * off;
                let context = format!("{beside} beside the first, at {uv:?}");
                assert_eq!(face.classify_with(uv, &index), expected, "{context}");
                assert_eq!(face.classify(uv), expected, "{context} without an index");
            }
        }
    }
}

/// An L in the ground plane, [0, 4] × [0, 2] with [0, 2] × [2, 4], whose corner at (4, 0) is cut off by `cut` along
/// both sides. Its sides all run `over` past their corners, or end as far short of them where that is negative; the
/// vertices lie at the corners with the tolerance `tol`.
fn loose_l(world: &mut World, facing: Facing, over: f64, tol: f64, cut: f64) -> FaceId {
    let corners = [
        (0.0, 0.0),
        (4.0 - cut, 0.0),
        (4.0, cut),
        (4.0, 2.0),
        (2.0, 2.0),
        (2.0, 4.0),
        (0.0, 4.0),
    ];
    sheet_of_sides(world, facing, &corners, |_| Vec3::ZERO, (over, tol))
}

#[test]
fn a_point_near_a_vertex_is_told_though_the_lanes_run_past_each_other_there_or_end_apart() {
    // Beyond the corner that looks outwards the left of what runs past lies outside, and at the one that looks inwards
    // the two sides cover the face twice: a path that started there would tell a side wrong or count to neither. Where
    // the lanes end apart, a path passes between them. The side that cuts the corner off is too short to have a place
    // clear of both its vertices.
    let (tol, cut) = (1e-3, 1.4e-3);
    for (over, facing) in [6e-4, -6e-4]
        .into_iter()
        .flat_map(|over| [Facing::Outward, Facing::Inward].map(|f| (over, f)))
    {
        let mut world = World::new();
        let sheet = loose_l(&mut world, facing, over, tol, cut);
        let face = world.face(sheet);
        let index = LaneIndex::new(face);
        let assert_told = |uv: Vec2, is_inside: bool| {
            let expected = if is_inside {
                Containment::Inside
            } else {
                Containment::Outside
            };
            assert_eq!(
                face.classify_with(uv, &index),
                expected,
                "{over}, {facing:?}: at {uv:?}"
            );
            assert_eq!(
                face.classify(uv),
                expected,
                "{over}, {facing:?}: at {uv:?} without an index"
            );
        };
        let offsets = [-4e-3, -9e-4, -5e-4, -2e-4, -3e-5, 3e-5, 2e-4, 5e-4, 9e-4, 4e-3];
        for (dx, dy) in offsets.into_iter().flat_map(|dx| offsets.map(|dy| (dx, dy))) {
            // Between the ends of the two sides and the segment that closes the loop there neither is told.
            let beyond = -over.signum();
            if dx * beyond > 0.0 && dy * beyond > 0.0 && (dx + dy).abs() < over.abs() {
                continue;
            }
            let off = Vec2::new(dx, dy);
            assert_told(off, dx > 0.0 && dy > 0.0);
            assert_told(Vec2::new(2.0, 2.0) + off, dx < 0.0 || dy < 0.0);
        }
        let middle = Vec2::new(4.0 - cut / 2.0, cut / 2.0);
        for off in [3e-5, 2e-4, 1e-3] {
            assert_told(middle + Vec2::new(-off, off), true);
            assert_told(middle + Vec2::new(off, -off), false);
        }
    }
}

#[test]
fn planned_loops_classify_like_the_face_they_will_bound() {
    let mut world = World::new();
    let body = unit(&mut world);
    let (top, disk) = holed(&mut world, body);
    let ring: Vec<LoopSpec> = world
        .face(disk)
        .loops()
        .map(|l| LoopSpec {
            lanes: l.lanes().map(|lane| lane.spec()).collect(),
        })
        .collect();
    let at = |p: Vec3| uv_of(&world, top, p);
    let face = world.face(top);
    let plan = pm_oriented_geometry::PlannedFace::new(&world, face.surface(), face.facing(), &ring);
    for p in [
        Vec3::new(0.5, 0.6, 1.0),
        Vec3::new(0.1, 0.1, 1.0),
        Vec3::new(0.5, 0.7, 1.0),
    ] {
        assert_eq!(plan.try_classify(at(p)), face.try_classify_against(&ring, at(p)));
    }
    assert_eq!(
        face.try_classify_against(&ring, at(Vec3::new(0.5, 0.6, 1.0))),
        Some(Containment::Inside)
    );
    assert_eq!(
        face.try_classify_against(&ring, at(Vec3::new(0.1, 0.1, 1.0))),
        Some(Containment::Outside)
    );
    assert_eq!(
        face.try_classify_against(&[], at(Vec3::new(5.0, 5.0, 1.0))),
        Some(Containment::Inside)
    );
}

/// The loops of `face` as planned ones.
fn own_loops(face: FaceRef<'_>) -> Vec<LoopSpec> {
    face.loops()
        .map(|l| LoopSpec {
            lanes: l.lanes().map(|lane| lane.spec()).collect(),
        })
        .collect()
}

/// The place beyond the box `reach` of the loops of a face that decides whether the face lies within that box: as far
/// beyond its upper corner as the box is wide and high.
fn beyond(reach: Box2) -> Vec2 {
    reach.max + (reach.max - reach.min)
}

#[test]
fn a_face_lies_within_the_box_of_its_loops_unless_it_reaches_beyond_them_or_its_surface_has_a_period() {
    let mut world = World::new();
    let body = unit(&mut world);
    let (top, disk) = holed(&mut world, body);
    // The top around its hole lies inside its square, the disk inside its circle: as the place beyond the box says,
    // which is a point of a plane and outside both.
    for face in [top, disk] {
        let face = world.face(face);
        assert_eq!(
            face.try_lies_within_against(&own_loops(face), face.uv_box()),
            Some(true)
        );
        assert_eq!(face.classify(beyond(face.uv_box())), Containment::Outside);
    }
    let ring = own_loops(world.face(disk));
    let face = world.face(top);
    // The planned circle bounds the disk within its box; run the other way it bounds the plate around the hole, which
    // reaches beyond it. Both as the place beyond the box is classified.
    let around = [ring[0].reversed()];
    let reach = face.spec_uv_box(&ring);
    assert_eq!(face.try_lies_within_against(&ring, reach), Some(true));
    assert_eq!(face.try_lies_within_against(&around, reach), Some(false));
    let place = beyond(reach);
    assert_eq!(face.try_classify_against(&ring, place), Some(Containment::Outside));
    assert_eq!(face.try_classify_against(&around, place), Some(Containment::Inside));
    // Without loops the face covers its surface.
    assert_eq!(face.try_lies_within_against(&[], face.spec_uv_box(&[])), Some(false));
    // The mantle of a cylinder goes around: no box in the parameter plane bounds it.
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = world.body(body).faces().next().expect("faces");
    assert_eq!(
        mantle.try_lies_within_against(&own_loops(mantle), mantle.uv_box()),
        Some(false)
    );
}

/// A rectangle `range` of the parameter plane of `surface` as a sheet of one face: its sides lines in the parameter
/// plane, counter-clockwise from the lower corner, their edges the curves those lines describe on the surface.
fn uv_sheet(world: &mut World, surface: &Surface, range: Box2) -> FaceId {
    let body = world.add_body(BodyKind::Sheet, name(10));
    let shell = world.add_shell(body);
    let corners = [
        range.min,
        Vec2::new(range.max.x, range.min.y),
        range.max,
        Vec2::new(range.min.x, range.max.y),
    ];
    let vertices: Vec<VertexId> = corners
        .iter()
        .map(|c| world.add_vertex(surface.eval(c.x, c.y), None, None))
        .collect();
    let lanes = (0..corners.len())
        .map(|i| {
            let j = (i + 1) % corners.len();
            let side = corners[j] - corners[i];
            let pcurve = PCurve::Line2(Line2::new(corners[i], side.normalized().expect("a side with a length")));
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), pcurve.clone())));
            let edge = world.add_edge(
                curve,
                0.0,
                side.length(),
                Some(vertices[i]),
                Some(vertices[j]),
                None,
                None,
            );
            LaneSpec {
                edge,
                direction: Direction::Along,
                pcurve,
            }
        })
        .collect();
    world.add_face(
        shell,
        surface.clone(),
        Facing::Outward,
        name(100),
        None,
        vec![LoopSpec { lanes }],
    )
}

/// The faces of `parts`, each a rectangle of the parameter plane of its surface, and whether each two of them are proven
/// to meet nowhere: entry (i, j) asked from the face i, which keeps its enclosure from one to the next.
fn apart(parts: &[(Surface, Box2)]) -> Vec<Vec<bool>> {
    let mut world = World::new();
    let faces: Vec<FaceId> = parts.iter().map(|(s, range)| uv_sheet(&mut world, s, *range)).collect();
    let mut enclosed: Vec<EnclosedFace<'_>> = faces.iter().map(|&f| EnclosedFace::new(world.face(f))).collect();
    (0..faces.len())
        .map(|i| {
            (0..faces.len())
                .map(|j| enclosed[i].is_apart_from(&mut EnclosedFace::new(world.face(faces[j]))))
                .collect()
        })
        .collect()
}

#[test]
fn faces_whose_boxes_part_or_whose_surfaces_do_are_apart() {
    // A line at the distance 5 from the z axis swept along it and turned by 0.1 per mm, its offset by 0.5 and the plane
    // z = 10 across both, whose boxes all meet; and a plane above them all.
    let wall = Surface::Sweep(Arc::new(SweepSurface::new(
        Curve::Line(Line::new(Vec3::new(5.0, 0.0, 0.0), Vec3::Y)),
        Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)),
        Vec3::Y,
        0.0,
        Twist::Rate(0.1),
    )));
    let offset = Surface::Offset(Arc::new(
        OffsetSurface::on(wall.clone(), 0.5).expect("a sweep carries an offset"),
    ));
    let plane = |z: f64| {
        Surface::Plane(Plane::new(
            Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel"),
        ))
    };
    let along = Box2::new(Vec2::new(-3.0, 0.0), Vec2::new(3.0, 20.0));
    let across = Box2::new(Vec2::new(-9.0, -9.0), Vec2::new(9.0, 9.0));
    let found = apart(&[
        (wall, along),
        (offset, along),
        (plane(10.0), across),
        (plane(30.0), across),
    ]);
    assert_eq!(
        found,
        [
            [false, true, false, true],
            [true, false, false, true],
            [false, false, false, true],
            [true, true, true, false],
        ]
    );
}

#[test]
fn analytic_faces_whose_boxes_meet_are_left_to_their_closed_forms() {
    // Two planes 1 apart under one slope: their boxes meet.
    let slope = Vec3::new(1.0, 0.0, 1.0).normalized().expect("not zero");
    let plane = |origin: Vec3| Surface::Plane(Plane::new(Frame::new(origin, slope, Vec3::Y).expect("a frame")));
    let range = Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(5.0, 5.0));
    let found = apart(&[(plane(Vec3::ZERO), range), (plane(slope), range)]);
    assert_eq!(found, [[false, false], [false, false]]);
}

/// The chamfer of the offsets 2 of the edge x in [0, 10] of a box (front y = 0, top z = 10) as a procedural surface:
/// its data over [0, 10], the range of its edge.
fn box_chamfer() -> BlendSurface {
    let plane =
        |origin: Vec3, normal: Vec3| Surface::Plane(Plane::new(Frame::new(origin, normal, Vec3::X).expect("a frame")));
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let corner = Vec3::new(0.0, 0.0, 10.0);
    let seeds = [&front, &top].map(|s| s.uv_of(corner, Vec2::ZERO).expect("a point of a plane"));
    BlendSurface::new(
        BlendSupport::Surface(front, NormalSide::Negative),
        BlendSupport::Surface(top, NormalSide::Negative),
        Arc::new(BlendSection::Chamfer(Law::Constant(2.0), Law::Constant(2.0))),
        Curve::Line(Line::new(corner, Vec3::X)),
        0.0,
        10.0,
        BlendStart::Edge(seeds),
    )
    .expect("a chord between two perpendicular planes")
}

#[test]
fn a_face_lies_within_its_box_where_the_place_beyond_the_box_is_no_point_of_its_surface() {
    // A face over u in [2, 9] of a chamfer whose data end at u = 10 (bug report 2026-11-10-182044: a circle cut into
    // the face of a chamfer within its own width of the end of the data of the surface). The place beyond its box lies
    // at u = 16, where the surface has no point; the face lies within its box all the same, as on the surface extended
    // over that place, where the place is a point outside the face.
    let range = Box2::new(Vec2::new(2.0, -0.5), Vec2::new(9.0, 0.5));
    let chamfer = box_chamfer();
    let place = beyond(range);
    assert!(
        place.x > chamfer.data_range().1,
        "beyond the data {:?}",
        chamfer.data_range()
    );
    let extended = chamfer.extended(0.0, 20.0);
    for (surface, a_point) in [(chamfer, false), (extended, true)] {
        let surface = Surface::Blend(Arc::new(surface));
        let mut world = World::new();
        let sheet = uv_sheet(&mut world, &surface, range);
        let face = world.face(sheet);
        assert_eq!(
            face.try_lies_within_against(&own_loops(face), range),
            Some(true),
            "a point of the surface: {a_point}"
        );
        if a_point {
            assert_eq!(face.classify(place), Containment::Outside);
        }
        // A point of the face itself is classified on both surfaces alike.
        assert_eq!(face.classify(Vec2::new(5.0, 0.1)), Containment::Inside);
    }
}

#[test]
fn a_point_a_period_away_from_a_thin_face_is_classified_as_its_copy_beside_the_face() {
    // A strip 0.004 high and 0.5 round on the mantle of a cylinder of radius 1, periodic in u (bug report
    // 2026-11-15-231153: such a strip of a round, a point sampled one period away). From every lane the straight path
    // to a copy a period on runs along the long lanes of a shifted copy of the strip and past one of its corners
    // within the tolerance; to the copy beside the strip it crosses it at an angle. The copy a period on has the side
    // of the copy beside the strip, the general case.
    let mut world = World::new();
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let surface = Surface::Cylinder(Cylinder::new(frame, 1.0));
    let range = Box2::new(Vec2::ZERO, Vec2::new(0.5, 0.004));
    let sheet = uv_sheet(&mut world, &surface, range);
    let face = world.face(sheet);
    // Beyond the end of the strip on the line of its lower lane, 10⁻³ off its corner in space; and inside it.
    for (uv, side) in [
        (Vec2::new(0.501, 0.0), Containment::Outside),
        (Vec2::new(0.25, 0.002), Containment::Inside),
    ] {
        assert_eq!(classified(face, uv), side, "at {uv:?}");
        for k in [-1.0, 1.0, 2.0] {
            let copy = uv + Vec2::new(k * TAU, 0.0);
            assert_eq!(classified(face, copy), side, "at {copy:?}");
        }
    }
}

#[test]
#[should_panic(expected = "evaluated within its data")]
fn classifying_a_place_beyond_the_domain_of_the_surface_is_a_violated_precondition() {
    let range = Box2::new(Vec2::new(2.0, -0.5), Vec2::new(9.0, 0.5));
    let surface = Surface::Blend(Arc::new(box_chamfer()));
    let mut world = World::new();
    let sheet = uv_sheet(&mut world, &surface, range);
    world.face(sheet).classify(beyond(range));
}

#[test]
fn the_mantle_of_a_cylinder_is_periodic_in_u() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = world.body(body).faces().next().expect("faces");
    assert_eq!(mantle.classify(Vec2::new(3.0, 1.0)), Containment::Inside);
    assert_eq!(mantle.classify(Vec2::new(3.0 + TAU, 1.0)), Containment::Inside);
    assert_eq!(mantle.classify(Vec2::new(3.0, 4.0)), Containment::Outside);
    assert!(matches!(
        mantle.classify(Vec2::new(1.0, 2.0)),
        Containment::Boundary(..)
    ));
    let inner = mantle.inner_point();
    assert!((inner.y - 1.0).abs() < 1e-12, "the middle of the range of v: {inner:?}");
}

#[test]
fn the_edges_of_a_box_and_a_cylinder_are_convex() {
    let mut world = World::new();
    let body = unit(&mut world);
    for edge in world.body(body).edges() {
        let Convexity::Convex(angle) = edge.convexity((edge.t0() + edge.t1()) / 2.0, 1.0) else {
            panic!("a box is convex");
        };
        assert!((angle - FRAC_PI_2).abs() < 1e-12);
    }
    let round = cylinder(&mut world);
    for edge in world.body(round).edges() {
        assert!(matches!(edge.convexity(1.0, 1.0), Convexity::Convex(a) if (a - FRAC_PI_2).abs() < 1e-12));
        assert_eq!(
            edge.convexity(1.0, 0.0),
            Convexity::Smooth,
            "over no size nothing parts"
        );
    }
    let edge = world.body(round).edges().next().expect("edges").id();
    world.edge_mut(edge).set_smooth(true);
    assert_eq!(world.edge(edge).convexity(1.0, 1.0), Convexity::Smooth);
    assert_eq!(world.edge(edge).opening(1.0), 0.0);
}

#[test]
fn an_edge_has_a_side_from_the_size_on_over_which_its_faces_part_by_more_than_an_edge_may_be_off() {
    // Two faces that turn by 10⁻⁴ rad, either way: over 10 mm they part by the largest tolerance of an edge.
    for rise in [1e-4, -1e-4] {
        let mut world = World::new();
        let edge = two_faces_along_the_y_axis(&mut world, &strip_that_rises_by([rise; 3]), 1.0);
        let edge = world.edge(edge);
        let opening = edge.opening(0.5);
        assert!(
            (opening + rise).abs() < 1e-11,
            "a strip that rises makes a valley: {opening}"
        );
        for size in [0.0, 1.0, 9.9] {
            assert_eq!(edge.convexity(0.5, size), Convexity::Smooth, "over {size} mm");
            assert!(edge.joins_smoothly_at(0.5, size));
        }
        for size in [10.1, 1000.0] {
            let side = edge.convexity(0.5, size);
            assert_eq!(
                (side.is_convex(), side.is_concave()),
                (rise < 0.0, rise > 0.0),
                "over {size} mm"
            );
            assert!(!edge.joins_smoothly_at(0.5, size));
        }
        // Over its own extent of 1 mm it has none.
        assert!(edge.middle_convexity().is_smooth());
    }
}

/// A sheet of the plane y = 0 over x in [0, 5] and a quarter of the cylinder of radius 5 about x = 0, y = 5 that rises
/// from it, both over z in [0, 3], with the edge at x = 0 along which they are tangent. `outward` gives the plane the
/// normal −y and the quarter the one towards the axis, which leaves the material between the two; else both are turned.
fn tangent_walls(world: &mut World, outward: bool) -> EdgeId {
    let frame = |origin: Vec3, z: Vec3| Frame::new(origin, z, Vec3::X).expect("a frame");
    let axis = Vec3::new(0.0, 5.0, 0.0);
    let body = world.add_body(BodyKind::Sheet, name(1));
    let shell = world.add_shell(body);
    let feet = [Vec3::ZERO, Vec3::new(5.0, 0.0, 0.0), Vec3::new(5.0, 5.0, 0.0)];
    let lift = |z: f64| Vec3::new(0.0, 0.0, z);
    let vertices = feet.map(|p| [0.0, 3.0].map(|z| world.add_vertex(p + lift(z), None, None)));
    let upright: Vec<EdgeId> = (0..3)
        .map(|i| {
            let line = Curve::Line(Line::new(feet[i], Vec3::Z));
            world.add_edge(line, 0.0, 3.0, Some(vertices[i][0]), Some(vertices[i][1]), None, None)
        })
        .collect();
    let [bottom, top] = [0, 1].map(|k| {
        let line = Curve::Line(Line::new(lift(3.0 * k as f64), Vec3::X));
        world.add_edge(line, 0.0, 5.0, Some(vertices[0][k]), Some(vertices[1][k]), None, None)
    });
    let [low, high] = [0, 1].map(|k| {
        let arc = Curve::Circle(Circle::new(frame(axis + lift(3.0 * k as f64), Vec3::Z), 5.0));
        world.add_edge(
            arc,
            -FRAC_PI_2,
            0.0,
            Some(vertices[0][k]),
            Some(vertices[2][k]),
            None,
            None,
        )
    });
    let mut face = |surface: Surface, n: u32, facing: Facing, lanes: [(EdgeId, bool, Vec2, Vec2); 4]| {
        // Counterclockwise in (u, v) for the normal of the surface, the other way round for the opposite one.
        let turned = facing == Facing::Inward;
        let mut lanes: Vec<LaneSpec> = lanes
            .into_iter()
            .map(|(edge, along, from, to)| LaneSpec {
                edge,
                direction: if along != turned {
                    Direction::Along
                } else {
                    Direction::Against
                },
                pcurve: PCurve::Line2(Line2::new(from, to)),
            })
            .collect();
        if turned {
            lanes.reverse();
        }
        world.add_face(shell, surface, facing, name(n), None, vec![LoopSpec { lanes }]);
    };
    let (u, v) = (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0));
    let at = Vec2::new;
    face(
        Surface::Plane(Plane::new(frame(Vec3::ZERO, -Vec3::Y))),
        2,
        if outward { Facing::Outward } else { Facing::Inward },
        [
            (bottom, true, at(0.0, 0.0), u),
            (upright[1], true, at(5.0, 0.0), v),
            (top, false, at(0.0, 3.0), u),
            (upright[0], false, at(0.0, 0.0), v),
        ],
    );
    face(
        Surface::Cylinder(Cylinder::new(frame(axis, Vec3::Z), 5.0)),
        3,
        if outward { Facing::Inward } else { Facing::Outward },
        [
            (low, true, at(0.0, 0.0), u),
            (upright[2], true, at(0.0, 0.0), v),
            (high, false, at(0.0, 3.0), u),
            (upright[0], false, at(-FRAC_PI_2, 0.0), v),
        ],
    );
    upright[0]
}

#[test]
fn a_knife_is_convex_and_a_crack_concave_though_their_normals_are_opposite_alike() {
    for (outward, cusp, convexity) in [
        (true, Cusp::Knife, Convexity::Convex(PI)),
        (false, Cusp::Crack, Convexity::Concave(PI)),
    ] {
        let mut world = World::new();
        let edge = tangent_walls(&mut world, outward);
        let edge = world.edge(edge);
        assert_eq!(edge.cusp_at(1.0, LINEAR_RESOLUTION), Some(cusp));
        assert_eq!(edge.convexity(1.0, 1.0), convexity);
        assert_eq!(edge.opening(1.0), if outward { PI } else { -PI });
    }
}

#[test]
fn an_edge_has_a_cusp_only_where_its_faces_fold_onto_each_other_and_part() {
    let mut world = World::new();
    let body = unit(&mut world);
    for edge in world.body(body).edges() {
        assert_eq!(edge.cusp_at(0.5, LINEAR_RESOLUTION), None, "a square edge");
    }
    let edge = tangent_walls(&mut world, true);
    // Over the edge of 3 mm the quarter departs from the plane by 3² / (2 · 5) = 0.9 mm.
    assert_eq!(
        world.edge(edge).cusp_at(1.0, 1.0),
        None,
        "faces that do not part within the tolerance"
    );
}

/// The sheet of the squares [0, 1]² and [1, 2] × [0, 1] in the ground plane, both facing up, with the edge they share
/// at x = 1: their join is smooth by its geometry, and nothing marks it so.
fn two_squares(world: &mut World) -> EdgeId {
    let body = world.add_body(BodyKind::Sheet, name(9));
    let shell = world.add_shell(body);
    let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    let corners = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (2.0, 1.0), (1.0, 1.0), (0.0, 1.0)].map(|(x, y)| {
        let p = Vec3::new(x, y, 0.0);
        (p, world.add_vertex(p, None, None))
    });
    let edge = |world: &mut World, i: usize, j: usize| {
        let ((a, va), (b, vb)) = (corners[i], corners[j]);
        let line = Curve::Line(Line::new(a, (b - a).normalized().expect("not zero")));
        world.add_edge(line, 0.0, a.dist(b), Some(va), Some(vb), None, None)
    };
    let shared = edge(world, 1, 4);
    let left = [edge(world, 0, 1), shared, edge(world, 4, 5), edge(world, 5, 0)];
    let right = [edge(world, 1, 2), edge(world, 2, 3), edge(world, 3, 4), shared];
    for (k, edges) in [left, right].into_iter().enumerate() {
        let lanes = edges
            .iter()
            .map(|&e| {
                // Counterclockwise around each square: the shared edge runs up the left square and down the right one.
                let direction = if e == shared && k == 1 {
                    Direction::Against
                } else {
                    Direction::Along
                };
                let x = world.edge(e);
                LaneSpec {
                    edge: e,
                    direction,
                    pcurve: x.curve().on_plane(&plane, x.t0(), x.t1()).0,
                }
            })
            .collect();
        let n = u32::try_from(k).expect("two faces");
        world.add_face(
            shell,
            Surface::Plane(plane),
            Facing::Outward,
            name(90 + n),
            None,
            vec![LoopSpec { lanes }],
        );
    }
    shared
}

#[test]
fn an_edge_joins_smoothly_at_a_place_where_it_is_stored_so_or_its_faces_are_tangent() {
    // The edges of a box are sharp, unless stored as smooth; the edge between two squares in one plane is smooth by
    // its geometry alone; an edge of the rim of a sheet joins nothing.
    let mut world = World::new();
    let body = unit(&mut world);
    let edge = world.body(body).edges().next().expect("edges").id();
    let middle = |world: &World| {
        let e = world.edge(edge);
        (e.t0() + e.t1()) / 2.0
    };
    assert!(!world.edge(edge).joins_smoothly_at(middle(&world), 1.0));
    world.edge_mut(edge).set_smooth(true);
    assert!(world.edge(edge).joins_smoothly_at(middle(&world), 1.0));
    let shared = two_squares(&mut world);
    assert!(!world.edge(shared).is_smooth());
    for t in [0.0, 0.5, 1.0] {
        assert!(world.edge(shared).joins_smoothly_at(t, 1.0));
    }
    let rim = world
        .edge(shared)
        .start()
        .and_then(|v| v.edges().find(|e| e.lanes().count() == 1))
        .expect("an edge of the rim at the shared edge");
    assert!(!rim.joins_smoothly_at(rim.t0(), 1.0));
}

/// The tilt of the control points of the curve of [`two_faces_along_the_y_axis`] off the line of its edge: its end
/// tangents turn by five times this, 10⁻⁶ rad, the noise of the end tangent of a traced curve cut between its nodes,
/// while the curve stays within a tenth of the linear resolution of the line.
const TILT: f64 = 2e-7;

/// A sheet of two faces along the edge from the origin to (0, 1, 0), and that edge: the square [−1, 0] × [0, 1] of the
/// ground plane (u = x, v = y), and the rectangle [0, `width`] × [0, 1] of the parameter plane of `other`, whose line
/// u = 0 is that edge with v along it. The curve of the edge is one quintic along it whose second and fifth control
/// points stand [`TILT`] off the line along x, so that its tangent at both ends turns by 5 · [`TILT`] into the ground
/// plane; the lanes of the edge are the line u = 0 of both faces.
fn two_faces_along_the_y_axis(world: &mut World, other: &Surface, width: f64) -> EdgeId {
    let ground = Surface::Plane(Plane::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
    ));
    let body = world.add_body(BodyKind::Sheet, name(11));
    let shell = world.add_shell(body);
    let points: [Vec3; 6] = std::array::from_fn(|k| {
        let off = if k == 1 || k == 4 { Vec3::X * TILT } else { Vec3::ZERO };
        Vec3::Y * (k as f64 / 5.0) + off
    });
    let curve = pm_geometry::NurbsCurve::from_c2_quintics(&[0.0, 1.0], &[points], None).expect("regular");
    let ends = [Vec3::ZERO, Vec3::Y].map(|p| world.add_vertex(p, None, None));
    let shared = world.add_edge(
        Curve::Nurbs(Arc::new(curve)),
        0.0,
        1.0,
        Some(ends[0]),
        Some(ends[1]),
        None,
        None,
    );
    // Counterclockwise in the parameter plane of each face, with the side on the edge at `at`: up the edge in the
    // ground, down it in the other face.
    let mut face = |surface: &Surface, corners: [Vec2; 4], at: usize, n: u32| {
        let vertices: Vec<VertexId> = corners
            .iter()
            .map(|c| match (c.x == 0.0, c.y == 0.0) {
                (true, true) => ends[0],
                (true, false) => ends[1],
                _ => world.add_vertex(surface.eval(c.x, c.y), None, None),
            })
            .collect();
        let lanes = (0..corners.len())
            .map(|i| {
                let j = (i + 1) % corners.len();
                if i == at {
                    let up = corners[j].y > corners[i].y;
                    return LaneSpec {
                        edge: shared,
                        direction: if up { Direction::Along } else { Direction::Against },
                        pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(0.0, 1.0))),
                    };
                }
                let side = corners[j] - corners[i];
                let pcurve = PCurve::Line2(Line2::new(corners[i], side.normalized().expect("a side with a length")));
                let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), pcurve.clone())));
                let edge = world.add_edge(
                    curve,
                    0.0,
                    side.length(),
                    Some(vertices[i]),
                    Some(vertices[j]),
                    None,
                    None,
                );
                LaneSpec {
                    edge,
                    direction: Direction::Along,
                    pcurve,
                }
            })
            .collect();
        world.add_face(
            shell,
            surface.clone(),
            Facing::Outward,
            name(n),
            None,
            vec![LoopSpec { lanes }],
        );
    };
    let ground_corners = [(-1.0, 0.0), (0.0, 0.0), (0.0, 1.0), (-1.0, 1.0)].map(|(u, v)| Vec2::new(u, v));
    face(&ground, ground_corners, 1, 111);
    let other_corners = [(0.0, 0.0), (width, 0.0), (width, 1.0), (0.0, 1.0)].map(|(u, v)| Vec2::new(u, v));
    face(other, other_corners, 3, 112);
    shared
}

/// The plane through the y axis that leaves it along (cos φ, 0, −sin φ), at the angle φ to the ground: u along that
/// direction, v along y.
fn plane_at(phi: f64) -> Surface {
    plane_leaning_at(phi, 0.0)
}

/// The plane of [`plane_at`] turned about its line u by the angle `lean`: it leaves the origin alike across the y axis
/// and rises from it along the axis, by `lean` to first order after the length 1.
fn plane_leaning_at(phi: f64, lean: f64) -> Surface {
    let normal = Vec3::new(sin(phi), 0.0, cos(phi)) * cos(lean) - Vec3::Y * sin(lean);
    let across = Vec3::new(cos(phi), 0.0, -sin(phi));
    Surface::Plane(Plane::new(
        Frame::new(Vec3::ZERO, normal, across).expect("perpendicular"),
    ))
}

/// The cylinder of radius `radius` about an axis parallel to y that holds the y axis and leaves it along
/// (cos φ, 0, −sin φ), at the angle φ to the ground: u around it from the y axis, v along y.
fn cylinder_at_angle(phi: f64, radius: f64) -> Surface {
    let to_axis = Vec3::new(sin(phi), 0.0, cos(phi));
    let frame = Frame::new(to_axis * -radius, Vec3::Y, to_axis).expect("perpendicular");
    Surface::Cylinder(Cylinder::new(frame, radius))
}

/// The strip of straight lines that leave the y axis from y = 0 to y = 1 at right angles, each up to x = 1, where they
/// stand at the heights of the Bézier curve with the control values `heights` over y: u along the lines, v along y. At
/// the axis it turns up from the ground by the angle whose tangent is the height.
fn strip_that_rises_by(heights: [f64; 3]) -> Surface {
    let knots = |degree: usize| {
        let ends = [vec![0.0; degree + 1], vec![1.0; degree + 1]].concat();
        Arc::new(KnotVector::new(degree, ends, false).expect("knots"))
    };
    let points = [0.0, 1.0]
        .into_iter()
        .flat_map(|x| (0..3).map(move |k| Vec3::new(x, k as f64 / 2.0, x * heights[k])))
        .collect();
    let strip = NurbsSurface::new(knots(1), knots(2), points, Vec::new()).expect("regular");
    Surface::Nurbs(Arc::new(strip))
}

#[test]
fn the_opening_in_the_middle_of_an_edge_speaks_for_the_whole_only_where_the_edge_does_not_change() {
    let mut world = World::new();
    // The heights over y: (1 − y)² − 6 y (1 − y) + y², which is 1 at both ends and −1 in the middle.
    let edge = two_faces_along_the_y_axis(&mut world, &strip_that_rises_by([1.0, -3.0, 1.0]), 1.0);
    let edge = world.edge(edge);
    for t in [0.0, 1.0] {
        assert!(edge.convexity(t, 1.0).is_concave(), "{:?}", edge.convexity(t, 1.0));
    }
    let middle = edge.middle_convexity();
    assert_eq!(middle, edge.convexity(0.5, 1.0));
    assert!((edge.opening(0.5) - FRAC_PI_4).abs() < 1e-12, "{middle:?}");
    assert!(middle.is_convex() && !middle.is_concave() && !middle.is_smooth());
    // 1 − 2 y, which passes 0 in the middle.
    let edge = two_faces_along_the_y_axis(&mut world, &strip_that_rises_by([1.0, 0.0, -1.0]), 1.0);
    let middle = world.edge(edge).middle_convexity();
    assert!(
        middle.is_smooth() && !middle.is_convex() && !middle.is_concave(),
        "{middle:?}"
    );
    // The edges of a box and the rims of a cylinder open everywhere alike.
    for body in [unit(&mut world), cylinder(&mut world)] {
        for edge in world.body(body).edges() {
            assert!(edge.middle_convexity().is_convex());
        }
    }
}

#[test]
fn the_opening_of_an_edge_is_what_its_faces_turn_across_it_and_not_what_they_part_along_it() {
    // The faces part along the edge, which the edge holds by its tolerance, by six times what they turn across it.
    let (across, lean) = (6e-5, 3.6e-4);
    for phi in [across, 0.0, -across, 0.7, -0.7] {
        let mut world = World::new();
        let edge = two_faces_along_the_y_axis(&mut world, &plane_leaning_at(phi, lean), 1.0);
        world.edge_mut(edge).set_tol(lean);
        let edge = world.edge(edge);
        let turned = edge.opening(0.5);
        assert!(
            (turned - phi).abs() < 1e-15,
            "{turned:e} where the plane falls by {phi:e}"
        );
        // Over a size at which the lean alone would part the faces by more than an edge may be off, only what they
        // turn across it gives it a side.
        let side = edge.convexity(0.5, 2.0 * MAX_LOCAL_TOL / lean);
        assert_eq!(side.is_smooth(), phi.abs() < lean, "{side:?}");
        let normals: Vec<Vec3> = edge.lanes().map(|lane| OrientedLaneRef::normal(lane, 0.5)).collect();
        assert!(
            normals[0].angle(normals[1]) > 0.99 * lean,
            "the normals lean against each other"
        );
    }
}

#[test]
fn an_edge_whose_curve_stands_still_opens_there_by_the_angle_between_the_normals() {
    let mut world = World::new();
    let edge = two_faces_along_the_y_axis(&mut world, &plane_at(0.3), 1.0);
    // The curve of the points t² · (t, 1, 0): on a patch u · (v, 1, 0), which runs together in the origin, along
    // u = t², v = t. Its derivative is zero at the start.
    let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
    let corners = vec![Vec3::ZERO, Vec3::ZERO, Vec3::Y, Vec3::X + Vec3::Y];
    let patch = NurbsSurface::new(knots.clone(), knots, corners, Vec::new()).expect("a patch with a pole");
    let along = NurbsCurve2::bezier(vec![Vec2::ZERO, Vec2::new(0.0, 0.5), Vec2::new(1.0, 1.0)]).expect("regular");
    let curve = SurfaceCurve::new(Surface::Nurbs(Arc::new(patch)), PCurve::Nurbs2(Arc::new(along)));
    assert_eq!(curve.derivatives(0.0, 1).at(1), Vec3::ZERO);
    world.edge_mut(edge).set_curve(Curve::Surface(Arc::new(curve)));
    let opening = world.edge(edge).opening(0.0);
    assert!((opening - 0.3).abs() < 1e-15, "{opening}");
}

#[test]
fn the_faces_of_an_edge_turn_least_between_its_places_at_an_end_or_everywhere_alike() {
    let mut world = World::new();
    // The height (1 − y)² − 0.4 y (1 − y) + 0.6 y² is least at y = 0.6, between two of eight places, with 0.28.
    let edge = two_faces_along_the_y_axis(&mut world, &strip_that_rises_by([1.0, -0.2, 0.6]), 1.0);
    for samples in [2, 8, 11] {
        let (t, angle) = world.edge(edge).least_turn(samples);
        assert!(
            (t - 0.6).abs() < 1e-6 && (angle - atan(0.28)).abs() < 1e-10,
            "{t}, {angle}"
        );
    }
    // Heights that only grow along the edge, or only fall.
    let edge = two_faces_along_the_y_axis(&mut world, &strip_that_rises_by([0.2, 0.4, 0.9]), 1.0);
    let (t, angle) = world.edge(edge).least_turn(8);
    assert!(t == 0.0 && (angle - atan(0.2)).abs() < 1e-12, "{t}, {angle}");
    let edge = two_faces_along_the_y_axis(&mut world, &strip_that_rises_by([0.9, 0.4, 0.2]), 1.0);
    let (t, angle) = world.edge(edge).least_turn(8);
    assert!(t == 1.0 && (angle - atan(0.2)).abs() < 1e-12, "{t}, {angle}");
    // The edges of a box and the rims of a cylinder: at the first place, as everywhere.
    for body in [unit(&mut world), cylinder(&mut world)] {
        for edge in world.body(body).edges() {
            let (t, angle) = edge.least_turn(8);
            assert!(t == edge.t0() && (angle - FRAC_PI_2).abs() < 1e-12, "{t}, {angle}");
        }
    }
}

/// The rim of a rod of radius 1 about the z axis under a plane through the origin that falls along x by the angle
/// `phi`: an ellipse without a vertex, lowest at its parameter 0, whose range begins at `from`. The wall and the cut
/// are a sheet that is open at the foot of the rod.
fn rim_of_a_falling_cut(world: &mut World, phi: f64, from: f64) -> EdgeId {
    const FOOT: f64 = -3.0;
    let normal = Vec3::new(sin(phi), 0.0, cos(phi));
    let down = Vec3::new(cos(phi), 0.0, -sin(phi));
    let cut = Frame::new(Vec3::ZERO, normal, down).expect("perpendicular");
    let upright = |z: f64| Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    let body = world.add_body(BodyKind::Sheet, name(13));
    let shell = world.add_shell(body);
    let mut ring = |curve: Curve, t0: f64| world.add_edge(curve, t0, t0 + TAU, None, None, None, None);
    let rim = ring(Curve::Ellipse(Ellipse::new(cut, 1.0 / cos(phi), 1.0)), from);
    let foot = ring(Curve::Circle(Circle::new(upright(FOOT), 1.0)), 0.0);
    let single = |edge, direction, pcurve| LoopSpec {
        lanes: vec![LaneSpec {
            edge,
            direction,
            pcurve,
        }],
    };
    let around = PCurve::Line2(Line2::new(Vec2::new(0.0, FOOT), Vec2::new(1.0, 0.0)));
    let falling = PCurve::Sinusoid2(Sinusoid2::new(Vec2::ZERO, 1.0, -sin(phi) / cos(phi), 0.0));
    world.add_face(
        shell,
        Surface::Cylinder(Cylinder::new(upright(0.0), 1.0)),
        Facing::Outward,
        name(131),
        None,
        vec![
            single(foot, Direction::Along, around),
            single(rim, Direction::Against, falling),
        ],
    );
    let plane = Plane::new(cut);
    let e = world.edge(rim);
    let on_the_cut = e.curve().on_plane(&plane, e.t0(), e.t1()).0;
    world.add_face(
        shell,
        Surface::Plane(plane),
        Facing::Outward,
        name(132),
        None,
        vec![single(rim, Direction::Along, on_the_cut)],
    );
    rim
}

#[test]
fn the_faces_of_a_ring_turn_least_where_it_closes_or_just_beside() {
    let phi = 0.6;
    // The normals (cos t, sin t, 0) of the wall and (sin φ, 0, cos φ) of the cut are nearest at t = 0.
    for from in [0.0, 0.3, -0.3] {
        let mut world = World::new();
        let rim = rim_of_a_falling_cut(&mut world, phi, from);
        let (t, angle) = world.edge(rim).least_turn(8);
        assert!((sin(t / 2.0)).abs() < 1e-6, "from {from}: at {t}");
        assert!((angle - (FRAC_PI_2 - phi)).abs() < 1e-10, "from {from}: {angle}");
        assert!((from..=from + TAU).contains(&t), "from {from}: {t} lies in the range");
    }
}

/// The tangent of the curve of `edge` at `v`, away from `v`, normalized.
fn curve_tangent(world: &World, edge: EdgeId, v: VertexId) -> Vec3 {
    world.edge(edge).leaving(v).1.normalized().expect("a tangent")
}

#[test]
fn the_direction_of_an_edge_at_its_vertex_is_where_its_faces_cross_with_the_sense_of_its_curve() {
    // The edges of a box: lines, whose tangents are the crossings of their planes, away from each vertex.
    let mut world = World::new();
    let body = unit(&mut world);
    for edge in world.body(body).edges() {
        for v in edge.vertices() {
            let (t, direction) = edge.direction_at(v.id());
            assert_eq!(t, edge.leaving(v.id()).0);
            let direction = direction.expect("a direction");
            assert!(
                direction.dist(curve_tangent(&world, edge.id(), v.id())) < 1e-15,
                "{direction:?}"
            );
        }
    }
    // Two planes at 0.3 rad and a plane and a cylinder of radius 10 at that angle cross along the y axis, while the
    // tangent of the curve of the edge is 10⁻⁶ rad off it at both ends: the faces give the direction, the curve its
    // sense, away from each end.
    for other in [plane_at(0.3), cylinder_at_angle(0.3, 10.0)] {
        let edge = two_faces_along_the_y_axis(&mut world, &other, 1.0);
        let e = world.edge(edge);
        let (start, end) = (e.start().expect("a start").id(), e.end().expect("an end").id());
        for (v, away) in [(start, Vec3::Y), (end, -Vec3::Y)] {
            let curve = curve_tangent(&world, edge, v);
            assert!(
                (curve.angle(away) - 5.0 * TILT).abs() < 1e-9,
                "the curve is off: {curve:?}"
            );
            let direction = e.direction_at(v).1.expect("a direction");
            assert!(direction.dist(away) < 1e-14, "{other:?}: {direction:?}");
        }
    }
}

#[test]
fn the_direction_of_an_edge_at_an_end_is_that_at_the_vertex_there_and_tells_the_ends_of_a_closed_edge_apart() {
    // The edges of a box: at each end the direction at its vertex.
    let mut world = World::new();
    let body = unit(&mut world);
    for edge in world.body(body).edges() {
        let (start, end) = (edge.start().expect("a start").id(), edge.end().expect("an end").id());
        assert_eq!(edge.direction_at_end(false), edge.direction_at(start));
        assert_eq!(edge.direction_at_end(true), edge.direction_at(end));
    }
    // The top rim of a cylinder split at one place into a closed edge with one vertex: by the vertex the start counts,
    // and the end leaves it the other way, where the faces cross there.
    let body = cylinder(&mut world);
    let rim = world
        .body(body)
        .edges()
        .find(|e| e.is_ring() && e.middle().z > 1.0)
        .expect("the top rim")
        .id();
    let point = world.edge(rim).curve().eval(1.0);
    let v = world.add_vertex(point, None, None);
    world.split_edge(rim, 1.0, v);
    let edge = world.edge(rim);
    assert_eq!(edge.direction_at_end(false), edge.direction_at(v));
    let (t, end) = edge.direction_at_end(true);
    assert_eq!(t, edge.t1());
    let start = edge.direction_at(v).1.expect("a direction");
    assert!(
        end.expect("a direction").dist(-start) < 1e-15,
        "{end:?} against {start:?}"
    );
}

#[test]
fn the_direction_of_an_edge_is_the_tangent_of_its_curve_where_its_faces_give_none() {
    let mut world = World::new();
    // An edge of one lane, on the rim of a sheet.
    let (_, rim) = sheet_with_a_side_of_data(&mut world);
    let v = world.edge(rim).start().expect("a start").id();
    assert_eq!(world.edge(rim).direction_at(v).1, Some(curve_tangent(&world, rim, v)));
    // Two faces of one plane: their normals are parallel and cross in no direction.
    let shared = two_squares(&mut world);
    let v = world.edge(shared).end().expect("an end").id();
    assert_eq!(
        world.edge(shared).direction_at(v).1,
        Some(curve_tangent(&world, shared, v))
    );
    // An edge stored as smooth asks no normals: the tangent of its curve, which on the edge of a box is the direction
    // where its faces cross, the general case.
    let body = unit(&mut world);
    let edge = world.body(body).edges().next().expect("edges").id();
    let v = world.edge(edge).start().expect("a start").id();
    let crossing = world.edge(edge).direction_at(v).1.expect("a direction");
    world.edge_mut(edge).set_smooth(true);
    assert_eq!(world.edge(edge).direction_at(v).1, Some(curve_tangent(&world, edge, v)));
    assert!(crossing.dist(curve_tangent(&world, edge, v)) < 1e-15);
    // The same edge between faces at 0.3 rad, stored as smooth: the tangent of its curve, 10⁻⁶ rad off the crossing.
    let roof = two_faces_along_the_y_axis(&mut world, &plane_at(0.3), 1.0);
    world.edge_mut(roof).set_smooth(true);
    let v = world.edge(roof).start().expect("a start").id();
    assert_eq!(world.edge(roof).direction_at(v).1, Some(curve_tangent(&world, roof, v)));
}

#[test]
fn the_faces_give_the_direction_of_an_edge_where_their_normals_resolve_the_angle_between_them() {
    // A plane and a cylinder of radius 10 along an edge of the linear resolution as its tolerance τ: the points of its
    // lanes lie up to 2τ / s from where the surfaces cross, and the normal of the cylinder turns by a tenth of that.
    // That is below s where s² > 2τ / 10, above about 1.41e-3: the faces give the direction at 2e-3 and 0.3, the curve
    // at 1e-3 and 1e-4. Two planes do not turn: their crossing gives the direction at every angle above the rounding.
    let mut world = World::new();
    for (phi, by_faces) in [(0.3, true), (2e-3, true), (1e-3, false), (1e-4, false)] {
        let edge = two_faces_along_the_y_axis(&mut world, &cylinder_at_angle(phi, 10.0), 1.0);
        let v = world.edge(edge).start().expect("a start").id();
        let direction = world.edge(edge).direction_at(v).1.expect("a direction");
        let expected = if by_faces {
            Vec3::Y
        } else {
            curve_tangent(&world, edge, v)
        };
        assert!(direction.dist(expected) < 1e-14, "at {phi}: {direction:?}");
        let flat = two_faces_along_the_y_axis(&mut world, &plane_at(phi), 1.0);
        let v = world.edge(flat).start().expect("a start").id();
        let direction = world.edge(flat).direction_at(v).1.expect("a direction");
        assert!(direction.dist(Vec3::Y) < 1e-14, "two planes at {phi}: {direction:?}");
    }
}

/// A straight quintic from `a` to `b` over [0, |b − a|], bounded at both ends where its data end: the curve of an
/// edge that is the data of a branch of an intersection.
fn data_line(a: Vec3, b: Vec3) -> Curve {
    let points: [Vec3; 6] = std::array::from_fn(|k| a + (b - a) * (k as f64 / 5.0));
    let curve = pm_geometry::NurbsCurve::from_c2_quintics(&[0.0, a.dist(b)], &[points], None)
        .expect("regular")
        .bounded([pm_geometry::DomainLimit::EndOfData; 2]);
    Curve::Nurbs(Arc::new(curve))
}

/// The square sheet [0, 4]² in the ground plane whose side from the origin along x is the data of an intersection
/// ([`data_line`]), the other sides lines; with that side, an edge of the rim of the sheet with one lane.
fn sheet_with_a_side_of_data(world: &mut World) -> (FaceId, EdgeId) {
    sheet_with_a_side(world, data_line)
}

/// The square sheet [0, 4]² in the ground plane whose side from the origin along x is the curve `side` gives between
/// its two corners, over [0, 4], the other sides lines; with that side, an edge of the rim of the sheet with one lane.
fn sheet_with_a_side(world: &mut World, side: impl Fn(Vec3, Vec3) -> Curve) -> (FaceId, EdgeId) {
    let body = world.add_body(BodyKind::Sheet, name(8));
    let shell = world.add_shell(body);
    let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    let corners = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let vertices = corners.map(|p| world.add_vertex(p, None, None));
    let edges: Vec<EdgeId> = (0..4)
        .map(|i| {
            let (a, b) = (corners[i], corners[(i + 1) % 4]);
            let curve = if i == 0 {
                side(a, b)
            } else {
                Curve::Line(Line::new(a, (b - a).normalized().expect("not zero")))
            };
            world.add_edge(
                curve,
                0.0,
                a.dist(b),
                Some(vertices[i]),
                Some(vertices[(i + 1) % 4]),
                None,
                None,
            )
        })
        .collect();
    let lanes = edges
        .iter()
        .map(|&edge| LaneSpec {
            edge,
            direction: Direction::Along,
            pcurve: {
                let e = world.edge(edge);
                e.curve().on_plane(&plane, e.t0(), e.t1()).0
            },
        })
        .collect();
    let face = world.add_face(
        shell,
        Surface::Plane(plane),
        Facing::Outward,
        name(80),
        None,
        vec![LoopSpec { lanes }],
    );
    (face, edges[0])
}

#[test]
fn an_edge_whose_curve_is_not_where_two_faces_meet_has_no_continuation() {
    // The data of an intersection on the rim of a sheet (one lane) and in a slit (both lanes in one face): the curve
    // ends with its data, but is the intersection of no two surfaces of faces, so nothing continues it. The edges of a
    // box, lines, go on as they are.
    let mut world = World::new();
    let (_, rim) = sheet_with_a_side_of_data(&mut world);
    assert!(matches!(world.edge(rim).curve(), Curve::Nurbs(_)));
    assert_eq!(world.edge(rim).lanes().count(), 1);
    assert!(world.edge(rim).continuation().is_none());
    let face = polygon_sheet(&mut world, &[&[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]]);
    let inside = world.add_vertex(Vec3::new(2.0, 1.0, 0.0), None, None);
    let corner = world
        .face(face)
        .lanes()
        .find(|l| l.start_vertex().is_some_and(|v| v.point() == Vec3::ZERO))
        .expect("a lane starts at the origin");
    let at = corner.start_vertex().expect("the origin").id();
    let at_start = corner.id();
    let (from, to) = (Vec3::ZERO, Vec3::new(2.0, 1.0, 0.0));
    let slit = world.add_edge(
        data_line(from, to),
        0.0,
        from.dist(to),
        Some(at),
        Some(inside),
        None,
        None,
    );
    let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    let pcurve = {
        let e = world.edge(slit);
        e.curve().on_plane(&plane, e.t0(), e.t1()).0
    };
    world.insert_slit(
        face,
        at_start,
        vec![LaneSpec {
            edge: slit,
            direction: Direction::Along,
            pcurve,
        }],
    );
    assert!(world.edge(slit).is_slit());
    assert!(world.edge(slit).continuation().is_none());
    let body = unit(&mut world);
    assert!(world.body(body).edges().all(|e| e.continuation().is_none()));
}

#[test]
fn an_edge_is_intersected_with_a_surface_only_within_the_domain_of_its_curve() {
    // The side of data of the sheet against the plane x = 1 across it: within its data the hit at x = 1; a range
    // beyond the data is a violated precondition, whatever the curves would give there.
    let mut world = World::new();
    let (_, rim) = sheet_with_a_side_of_data(&mut world);
    let across = Surface::Plane(Plane::new(
        Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel"),
    ));
    let uv = Box2::new(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0));
    let e = world.edge(rim);
    let x = e
        .intersect_surface(&across, e.t0(), e.t1(), uv, LINEAR_RESOLUTION)
        .expect("the side crosses the plane");
    assert_eq!(x.points.len(), 1, "{x:?}");
    assert!(x.points[0].position.dist(Vec3::new(1.0, 0.0, 0.0)) < LINEAR_RESOLUTION);
    let beyond = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        e.intersect_surface(&across, e.t0(), e.t1() + 1.0, uv, LINEAR_RESOLUTION)
    }));
    let message = beyond.expect_err("a range beyond the data aborts");
    let message = message.downcast_ref::<String>().cloned().unwrap_or_default();
    assert!(
        message.contains("within their domains"),
        "the precondition, not the curve: {message}"
    );
}

#[test]
fn a_concave_edge_bends_into_the_material() {
    // The cut edge of a box from which another one is removed: the step of an L, built as one face meeting another at
    // a hollow edge. The faces of two unit cubes stacked with an offset are enough: the edge between the top of the
    // lower cube and the side of the upper one is concave once both are in one body; here its two faces are read as
    // the faces of the hollow edge directly.
    let mut world = World::new();
    let body = world.add_body(BodyKind::Sheet, name(9));
    let shell = world.add_shell(body);
    let v: Vec<VertexId> = [Vec3::ZERO, Vec3::Y, Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.0)]
        .iter()
        .chain([Vec3::Z, Vec3::new(0.0, 1.0, 1.0)].iter())
        .map(|&p| world.add_vertex(p, None, None))
        .collect();
    let line = |w: &mut World, a: usize, b: usize, pa: Vec3, pb: Vec3| {
        let d = pb - pa;
        w.add_edge(
            Curve::Line(Line::new(pa, d.normalized().expect("not zero"))),
            0.0,
            d.length(),
            Some(v[a]),
            Some(v[b]),
            None,
            None,
        )
    };
    let hollow = line(&mut world, 0, 1, Vec3::ZERO, Vec3::Y);
    let floor_far = line(&mut world, 2, 3, Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 0.0));
    let floor_a = line(&mut world, 0, 2, Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0));
    let floor_b = line(&mut world, 1, 3, Vec3::Y, Vec3::new(1.0, 1.0, 0.0));
    let wall_top = line(&mut world, 4, 5, Vec3::Z, Vec3::new(0.0, 1.0, 1.0));
    let wall_a = line(&mut world, 0, 4, Vec3::ZERO, Vec3::Z);
    let wall_b = line(&mut world, 1, 5, Vec3::Y, Vec3::new(0.0, 1.0, 1.0));
    let floor = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    let wall = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel"));
    let lane = |w: &World, edge, direction, plane: &Plane| LaneSpec {
        edge,
        direction,
        pcurve: {
            let e = w.edge(edge);
            e.curve().on_plane(plane, e.t0(), e.t1()).0
        },
    };
    let floor_loop = vec![
        lane(&world, floor_a, Direction::Along, &floor),
        lane(&world, floor_far, Direction::Along, &floor),
        lane(&world, floor_b, Direction::Against, &floor),
        lane(&world, hollow, Direction::Against, &floor),
    ];
    world.add_face(
        shell,
        Surface::Plane(floor),
        Facing::Outward,
        name(10),
        None,
        vec![LoopSpec { lanes: floor_loop }],
    );
    let wall_loop = vec![
        lane(&world, hollow, Direction::Along, &wall),
        lane(&world, wall_b, Direction::Along, &wall),
        lane(&world, wall_top, Direction::Against, &wall),
        lane(&world, wall_a, Direction::Against, &wall),
    ];
    world.add_face(
        shell,
        Surface::Plane(wall),
        Facing::Outward,
        name(11),
        None,
        vec![LoopSpec { lanes: wall_loop }],
    );
    assert!(matches!(world.edge(hollow).convexity(0.5, 1.0), Convexity::Concave(a) if (a - FRAC_PI_2).abs() < 1e-12));
}

#[test]
fn a_vertex_on_an_edge_or_a_face_only_in_their_interior() {
    let mut world = World::new();
    let body = unit(&mut world);
    let edge = world
        .body(body)
        .edges()
        .find(|e| e.vertices().all(|v| v.point().y == 0.0 && v.point().z == 0.0));
    let edge = edge.expect("the edge along x").id();
    let middle = world.add_vertex(Vec3::new(0.25, 0.5 * LINEAR_RESOLUTION, 0.0), None, None);
    let t = world.vertex(middle).on_edge(world.edge(edge)).expect("near the middle");
    assert!((t - 0.25).abs() < 1e-12);
    let end = world.add_vertex(Vec3::new(1.0, 0.0, 0.0), None, None);
    assert_eq!(
        world.vertex(end).on_edge(world.edge(edge)),
        None,
        "at the end the vertices meet"
    );
    let top = box_face(&world, body, 1);
    let inside = world.add_vertex(Vec3::new(0.5, 0.5, 1.0), None, None);
    assert!(world.vertex(inside).on_face(world.face(top)).is_some());
    let rim = world.add_vertex(Vec3::new(1.0, 0.5, 1.0), None, None);
    assert_eq!(
        world.vertex(rim).on_face(world.face(top)),
        None,
        "on the boundary the edge answers"
    );
    let above = world.add_vertex(Vec3::new(0.5, 0.5, 1.1), None, None);
    assert_eq!(world.vertex(above).on_face(world.face(top)), None);
    // At a corner, within the tolerances of both vertices: on the rim, as the projection and the loops say too.
    let corner = world.add_vertex(Vec3::new(1.0, 1.0, 1.0 + 0.5 * LINEAR_RESOLUTION), None, None);
    assert_eq!(
        world.vertex(corner).on_face(world.face(top)),
        None,
        "at the corner the vertices answer"
    );
    let (uv, _) = world
        .face(top)
        .surface()
        .project(world.vertex(corner).point(), world.face(top).uv_box());
    assert_ne!(
        classify(world.face(top), uv),
        Containment::Inside,
        "the general way says the same"
    );
}

#[test]
fn edges_of_two_boxes_cross_inside_and_not_at_their_ends() {
    let mut world = World::new();
    let a = unit(&mut world);
    let b = cuboid(&mut world, 2, Vec3::new(0.5, -0.5, 0.0), Vec3::new(1.5, 0.5, 1.0));
    let find = |world: &World, body: BodyId, on: &dyn Fn(Vec3) -> bool| {
        world
            .body(body)
            .edges()
            .find(|e| e.vertices().all(|v| on(v.point())))
            .expect("an edge")
            .id()
    };
    let along_x = find(&world, a, &|p| p.y == 0.0 && p.z == 0.0);
    let along_y = find(&world, b, &|p| p.x == 0.5 && p.z == 0.0);
    let x = world.edge(along_x).intersect_edge(world.edge(along_y)).expect("lines");
    assert_eq!(x.points.len(), 1);
    assert!(x.points[0].position.dist(Vec3::new(0.5, 0.0, 0.0)) < 1e-12);
    let up = find(&world, a, &|p| p.x == 0.0 && p.y == 0.0);
    let x = world.edge(along_x).intersect_edge(world.edge(up)).expect("lines");
    assert!(
        x.points.is_empty(),
        "edges meeting at their common vertex leave it to the vertex"
    );
}

#[test]
fn the_crossing_faces_of_some_faces_are_the_first_crossing_pair_that_holds_one_of_them() {
    // Two boxes in one body: the box (0, 2)³ and the bar (1, 3) × (0.5, 1.5)², whose four long faces cut the side
    // x = 2 of the box. Its ends x = 1 and x = 3 cut nothing.
    let mut world = World::new();
    let body = cuboid(&mut world, 1, Vec3::ZERO, Vec3::new(2.0, 2.0, 2.0));
    let bar = cuboid(&mut world, 2, Vec3::new(1.0, 0.5, 0.5), Vec3::new(3.0, 1.5, 1.5));
    let side = box_face(&world, body, 5);
    let [low, high, near_end, far_end] = [0, 1, 4, 5].map(|k| box_face(&world, bar, k));
    let shell = world.body(bar).shells().next().expect("a box has a shell").id();
    world.move_shell(shell, body);
    world.remove_body(bar);
    let all: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    let first = world.body(body).crossing_faces().expect("the bar cuts the side");
    assert!(first.0 == side || first.1 == side, "{first:?}");
    // The general case: asked of every face, or of a face every crossing pair holds, it is the first pair of all.
    assert_eq!(world.body(body).crossing_faces_of(&all), Some(first));
    assert_eq!(world.body(body).crossing_faces_of(&[side]), Some(first));
    // Asked of faces that cut nothing, or of none, there is none.
    assert_eq!(world.body(body).crossing_faces_of(&[near_end, far_end]), None);
    assert_eq!(world.body(body).crossing_faces_of(&[]), None);
    // Asked of one long face of the bar, the pair is that face and the side, in the order of the faces of the body.
    for long in [low, high] {
        assert_eq!(world.body(body).crossing_faces_of(&[long]), Some((side, long)));
    }
}

#[test]
fn an_edge_pierces_lies_in_or_runs_along_a_face() {
    let mut world = World::new();
    let body = unit(&mut world);
    let top = box_face(&world, body, 1);
    let edge_from = |w: &mut World, a: Vec3, b: Vec3| {
        let (va, vb) = (w.add_vertex(a, None, None), w.add_vertex(b, None, None));
        let d = b - a;
        w.add_edge(
            Curve::Line(Line::new(a, d.normalized().expect("not zero"))),
            0.0,
            d.length(),
            Some(va),
            Some(vb),
            None,
            None,
        )
    };
    let piercing = edge_from(&mut world, Vec3::new(0.5, 0.5, 0.5), Vec3::new(0.5, 0.5, 1.5));
    let x = world
        .edge(piercing)
        .intersect_face(world.face(top))
        .expect("a line and a plane");
    assert_eq!(x.points.len(), 1);
    assert_eq!(x.points[0].contact, Contact::Transversal);
    assert!((x.points[0].t - 0.5).abs() < 1e-12);
    let lying = edge_from(&mut world, Vec3::new(-0.5, 0.5, 1.0), Vec3::new(0.5, 0.5, 1.0));
    let x = world
        .edge(lying)
        .intersect_face(world.face(top))
        .expect("a line in a plane");
    assert_eq!(x.sections.len(), 1);
    assert!((x.sections[0].t0 - 0.5).abs() < 1e-9 && (x.sections[0].t1 - 1.0).abs() < 1e-9);
    assert_eq!(x.sections[0].along, None);
    let along = edge_from(&mut world, Vec3::new(-0.5, 0.0, 1.0), Vec3::new(0.5, 0.0, 1.0));
    let x = world
        .edge(along)
        .intersect_face(world.face(top))
        .expect("a line on an edge");
    assert_eq!(x.sections.len(), 1);
    assert!(x.sections[0].along.is_some());
    assert!((x.sections[0].t0 - 0.5).abs() < 1e-9 && (x.sections[0].t1 - 1.0).abs() < 1e-9);
}

#[test]
fn the_distance_to_a_face_is_that_to_its_foot_inside_and_to_its_boundary_outside() {
    let mut world = World::new();
    let body = unit(&mut world);
    let top = world.face(box_face(&world, body, 1));
    let distance = |p: Vec3| top.distance_below(p, f64::INFINITY).expect("below infinity");
    // Above the middle, the foot lies in the face.
    assert!((distance(Vec3::new(0.5, 0.5, 3.0)) - 2.0).abs() < 1e-12);
    // On the face.
    assert!(distance(Vec3::new(0.25, 0.75, 1.0)).abs() < 1e-12);
    // Beyond an edge and beyond a corner, not the distance to the plane.
    assert!((distance(Vec3::new(2.0, 0.5, 1.0)) - 1.0).abs() < 1e-12);
    assert!((distance(Vec3::new(2.0, 2.0, 1.0)) - SQRT_2).abs() < 1e-12);
    // A face is farther than the bound: no answer, and a distance at the bound does not improve on it either.
    assert_eq!(top.distance_below(Vec3::new(0.5, 0.5, 3.0), 2.0 - 1e-9), None);
    assert_eq!(top.distance_below(Vec3::new(0.5, 0.5, 3.0), 2.0), None);
    assert_eq!(top.distance_below(Vec3::new(2.0, 0.5, 1.0), 1.0), None);
}

#[test]
fn the_nearest_place_of_a_face_lies_inside_it_or_on_the_lane_it_is_nearest_to() {
    let mut world = World::new();
    let body = unit(&mut world);
    let top = world.face(box_face(&world, body, 1));
    let nearest = |p: Vec3| top.nearest_below(p, f64::INFINITY).expect("below infinity");
    // Over the middle the foot, whatever the height.
    let above = nearest(Vec3::new(0.5, 0.25, 3.0));
    assert!((above.distance - 2.0).abs() < 1e-12);
    let FacePlace::Inside(uv) = above.at else {
        panic!("over the interior: {above:?}")
    };
    assert!(top.point(uv).dist(Vec3::new(0.5, 0.25, 1.0)) < 1e-12);
    // Beyond an edge the foot on that edge, beyond a corner the corner, on the first of the two lanes that end there.
    let point = |place: FacePlace| match place {
        FacePlace::Boundary(lane, t) => (lane, top.lane_at(lane).edge().curve().eval(t)),
        FacePlace::Inside(uv) => panic!("beyond the face: {uv:?}"),
    };
    let beside = nearest(Vec3::new(2.0, 0.25, 1.5));
    assert!((beside.distance - sqrt(1.25)).abs() < 1e-12);
    assert!(point(beside.at).1.dist(Vec3::new(1.0, 0.25, 1.0)) < 1e-12);
    let corner = nearest(Vec3::new(2.0, 2.0, 1.0));
    let (lane, at) = point(corner.at);
    assert!(at.dist(Vec3::new(1.0, 1.0, 1.0)) < 1e-12);
    let first = (0..4)
        .find(|&index| {
            let edge = top.lane_at(LanePos { r#loop: 0, index }).edge();
            edge.vertices().any(|v| v.point().dist(at) < 1e-12)
        })
        .expect("a corner of the face");
    assert_eq!((lane.r#loop, lane.index), (0, first));
    // On an edge the lane of that edge, and the distance is that of `distance_below`, with the same bound.
    let on = nearest(Vec3::new(1.0, 0.25, 1.0));
    assert!(on.distance < 1e-12 && point(on.at).1.dist(Vec3::new(1.0, 0.25, 1.0)) < 1e-12);
    for p in [
        Vec3::new(0.5, 0.25, 3.0),
        Vec3::new(2.0, 0.25, 1.5),
        Vec3::new(2.0, 2.0, 1.0),
    ] {
        assert_eq!(Some(nearest(p).distance), top.distance_below(p, f64::INFINITY));
        assert_eq!(top.nearest_below(p, nearest(p).distance), None);
    }
}

#[test]
fn the_nearest_place_of_a_face_without_edges_lies_inside_it() {
    let mut world = World::new();
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let body = world.add_body(BodyKind::Solid, name(7));
    let shell = world.add_shell(body);
    let sphere = Surface::Sphere(Sphere::new(frame, 2.0));
    let ball = world.add_face(shell, sphere, Facing::Outward, name(54), None, vec![]);
    let nearest = world
        .face(ball)
        .nearest_below(Vec3::new(0.0, 3.0, 0.0), f64::INFINITY)
        .expect("below infinity");
    assert!((nearest.distance - 1.0).abs() < 1e-12);
    let FacePlace::Inside(uv) = nearest.at else {
        panic!("a sphere has no boundary: {nearest:?}")
    };
    assert!(world.face(ball).point(uv).dist(Vec3::new(0.0, 2.0, 0.0)) < 1e-12);
}

#[test]
fn the_depth_of_a_foot_is_its_distance_to_the_nearest_edge_inside_the_face_and_nothing_beside_it() {
    let mut world = World::new();
    let body = unit(&mut world);
    let top = world.face(box_face(&world, body, 1));
    // Above the face the foot lies inside: its depth is the distance to the nearest of the four edges, whatever the
    // height of the point.
    assert!((top.depth_of_foot(Vec3::new(0.5, 0.5, 3.0)) - 0.5).abs() < 1e-12);
    assert!((top.depth_of_foot(Vec3::new(0.25, 0.5, 1.0)) - 0.25).abs() < 1e-12);
    assert!((top.depth_of_foot(Vec3::new(0.25, 0.9, -4.0)) - 0.1).abs() < 1e-12);
    // Beside the face, and with the foot on an edge, the point is over none of its interior.
    assert_eq!(top.depth_of_foot(Vec3::new(2.0, 0.5, 1.0)), 0.0);
    assert_eq!(top.depth_of_foot(Vec3::new(1.0, 0.5, 2.0)), 0.0);
}

#[test]
fn the_depth_of_a_foot_on_a_curved_face_is_measured_in_space() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("a cylinder has a mantle");
    // A point outside the mantle and one inside it have their feet at the height of the point; the depth is the
    // distance in space from the foot to the nearer rim.
    assert!((mantle.depth_of_foot(Vec3::new(3.0, 0.0, 0.5)) - 0.5).abs() < 1e-9);
    assert!((mantle.depth_of_foot(Vec3::new(0.0, 0.3, 1.25)) - 0.75).abs() < 1e-9);
    // Beyond the rim the foot lies outside.
    assert_eq!(mantle.depth_of_foot(Vec3::new(1.0, 0.0, 5.0)), 0.0);
}

#[test]
fn the_depth_of_a_foot_on_a_face_without_edges_is_infinite() {
    let mut world = World::new();
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let body = world.add_body(BodyKind::Solid, name(7));
    let shell = world.add_shell(body);
    let ball = world.add_face(
        shell,
        Surface::Sphere(Sphere::new(frame, 2.0)),
        Facing::Outward,
        name(54),
        None,
        vec![],
    );
    assert_eq!(world.face(ball).depth_of_foot(Vec3::new(0.0, 3.0, 1.0)), f64::INFINITY);
}

#[test]
fn the_distance_to_a_face_on_a_curved_surface_respects_its_trim() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = world
        .body(body)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("a cylinder has a mantle");
    let distance = |p: Vec3| mantle.distance_below(p, f64::INFINITY).expect("below infinity");
    assert!((distance(Vec3::new(3.0, 0.0, 1.0)) - 2.0).abs() < 1e-9);
    // On the axis every point of the circle is nearest.
    assert!((distance(Vec3::new(0.0, 0.0, 1.0)) - 1.0).abs() < 1e-9);
    // Beyond the top of the mantle: the distance to its rim.
    assert!((distance(Vec3::new(1.0, 0.0, 5.0)) - 3.0).abs() < 1e-9);
}

#[test]
fn the_distance_to_a_body_is_the_least_over_its_faces_with_the_nearest_face() {
    let mut world = World::new();
    let body = unit(&mut world);
    let index = FaceIndex::new(world.body(body));
    let probes = [
        Vec3::new(0.5, 0.5, 3.0),
        Vec3::new(0.5, 0.5, 0.25),
        Vec3::new(-2.0, -2.0, -2.0),
        Vec3::new(2.0, 0.5, 2.0),
        Vec3::new(0.5, 0.5, 0.5),
        Vec3::new(1.0, 1.0, 1.0),
    ];
    for p in probes {
        let every = world
            .body(body)
            .faces()
            .map(|f| f.distance_below(p, f64::INFINITY).expect("below infinity"))
            .fold(f64::INFINITY, f64::min);
        let (distance, face) = index.distance(&world, p, 0.0);
        assert!((distance - every).abs() < 1e-12, "at {p:?}: {distance} against {every}");
        let on_face = world
            .face(face)
            .distance_below(p, f64::INFINITY)
            .expect("below infinity");
        assert!((on_face - distance).abs() < 1e-12);
    }
    let (above, top) = index.distance(&world, Vec3::new(0.5, 0.5, 3.0), 0.0);
    assert!((above - 2.0).abs() < 1e-12);
    assert_eq!(top, box_face(&world, body, 1));
    // A point on a corner lies on three faces: enough stops at the first, with the same distance.
    let (on_corner, _) = index.distance(&world, Vec3::new(1.0, 1.0, 1.0), 1e-9);
    assert!(on_corner < 1e-9);
    // Far from the body, what is enough is no reason to report a face that is not the nearest within it.
    let (coarse, _) = index.distance(&world, Vec3::new(0.5, 0.5, 3.0), 10.0);
    assert!((2.0 - 1e-12..=10.0).contains(&coarse));
}

#[test]
fn the_nearest_place_of_a_body_lies_inside_a_face_or_on_an_edge_of_it() {
    let mut world = World::new();
    let body = unit(&mut world);
    let index = FaceIndex::new(world.body(body));
    let (above, top) = index.nearest(&world, Vec3::new(0.5, 0.25, 3.0), 0.0);
    let FacePlace::Inside(uv) = above.at else {
        panic!("over the middle of the top: {above:?}");
    };
    assert_eq!(top, box_face(&world, body, 1));
    assert!((above.distance - 2.0).abs() < 1e-12);
    assert!(world.face(top).point(uv).dist(Vec3::new(0.5, 0.25, 1.0)) < 1e-12);
    let (beside, face) = index.nearest(&world, Vec3::new(2.0, 0.5, 2.0), 0.0);
    let FacePlace::Boundary(lane, t) = beside.at else {
        panic!("beyond an edge: {beside:?}");
    };
    assert!((beside.distance - sqrt(2.0)).abs() < 1e-12);
    let on_edge = world.face(face).lane_at(lane).edge().curve().eval(t);
    assert!(on_edge.dist(Vec3::new(1.0, 0.5, 1.0)) < 1e-12);
}

#[test]
fn faces_prepared_for_many_questions_answer_to_the_bit_as_the_index_and_the_faces() {
    let mut world = World::new();
    // A box, a rod, and a sheet with a face that twists: the strip z = 2xy.
    let edge = two_faces_along_the_y_axis(&mut world, &strip_that_rises_by([0.0, 1.0, 2.0]), 1.0);
    let twisted = world.edge(edge).lanes().next().expect("two faces").face().body().id();
    let bodies = [unit(&mut world), cylinder(&mut world), twisted];
    // Over a face, beside one, near an edge and a corner, on the boundary, inside and far away.
    let probes = [
        Vec3::new(0.5, 0.25, 3.0),
        Vec3::new(0.4, 0.6, 0.5),
        Vec3::new(2.0, 0.5, 1.5),
        Vec3::new(-0.5, -0.5, -0.5),
        Vec3::new(1.0, 1.0, 1.0),
        Vec3::new(0.3, 0.7, 0.42),
        Vec3::new(20.0, -30.0, 10.0),
    ];
    for body in bodies {
        let index = FaceIndex::new(world.body(body));
        let faces = NearestFaces::new(&world, index.clone());
        for p in probes {
            assert_eq!(faces.nearest(p, 0.0), index.nearest(&world, p, 0.0), "at {p:?}");
            let least = faces.nearest(p, 0.0).0.distance;
            assert!(
                !faces.come_near(p, least) && faces.come_near(p, 1.001 * least + 1e-9),
                "at {p:?}"
            );
            for face in world.body(body).faces() {
                let whole = face.nearest_below(p, f64::INFINITY).expect("below infinity");
                for bound in [whole.distance, 2.0 * whole.distance, f64::INFINITY] {
                    let on = faces.nearest_on(face.id(), p, bound);
                    assert_eq!(on, face.nearest_below(p, bound), "at {p:?} below {bound}");
                    assert_eq!(on, (whole.distance < bound).then_some(whole), "at {p:?} below {bound}");
                }
            }
        }
        assert_eq!(faces.index().faces(), index.faces());
    }
    let none = NearestFaces::new(&world, FaceIndex::of_faces(&world, Vec::new()));
    assert!(!none.come_near(Vec3::ZERO, f64::INFINITY));
}

#[test]
#[should_panic(expected = "a face of the index is asked")]
fn the_nearest_place_of_a_face_that_the_index_does_not_hold_is_a_bug() {
    let mut world = World::new();
    let (body, other) = (unit(&mut world), cylinder(&mut world));
    let faces = NearestFaces::new(&world, FaceIndex::new(world.body(body)));
    let beside = world.body(other).faces().next().expect("a face").id();
    faces.nearest_on(beside, Vec3::ZERO, f64::INFINITY);
}

#[test]
#[should_panic(expected = "a distance needs a face")]
fn a_distance_to_no_face_is_a_bug() {
    let world = World::new();
    FaceIndex::of_faces(&world, Vec::new()).distance(&world, Vec3::ZERO, 0.0);
}

#[test]
fn a_point_projects_onto_an_edge_within_its_range() {
    let mut world = World::new();
    let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let a = world.add_vertex(Vec3::ZERO, None, None);
    let b = world.add_vertex(Vec3::new(1.0, 0.0, 0.0), None, None);
    let edge = world.add_edge(line, 0.0, 1.0, Some(a), Some(b), None, None);
    let (t, distance) = world.edge(edge).project(Vec3::new(0.5, 0.0, 3.0));
    assert!(
        (t - 0.5).abs() < 1e-12 && (distance - 3.0).abs() < 1e-12,
        "beside the edge: {t}, {distance}"
    );
    let (t, distance) = world.edge(edge).project(Vec3::new(2.0, 1.0, 0.0));
    assert!(
        (t - 1.0).abs() < 1e-12 && (distance * distance - 2.0).abs() < 1e-12,
        "beyond its end the nearest point is the end: {t}, {distance}"
    );
}

#[test]
fn a_curve_lies_on_a_face_in_stretches() {
    let mut world = World::new();
    let body = unit(&mut world);
    let top = box_face(&world, body, 1);
    let Surface::Plane(plane) = world.face(top).surface().clone() else {
        panic!("a planar face");
    };
    let on_top = |origin: Vec3, direction: Vec3| -> Vec<(f64, f64, bool)> {
        let line = Curve::Line(Line::new(origin, direction.normalized().expect("not zero")));
        let (pcurve, _) = line.on_plane(&plane, 0.0, 3.0);
        let found = world.face(top).stretches(&line, &pcurve, 0.0, 3.0, LINEAR_RESOLUTION);
        let found = found.expect("lines").into_iter();
        found.map(|s| (s.t0, s.t1, s.is_along_boundary)).collect()
    };
    let is_from_1_to_2 = |found: &[(f64, f64, bool)], boundary: bool| match found {
        &[(t0, t1, along)] => (t0 - 1.0).abs() < 1e-12 && (t1 - 2.0).abs() < 1e-12 && along == boundary,
        _ => false,
    };
    let through = on_top(Vec3::new(-1.0, 0.5, 1.0), Vec3::X);
    assert!(is_from_1_to_2(&through, false), "through the middle: {through:?}");
    let along = on_top(Vec3::new(-1.0, 0.0, 1.0), Vec3::X);
    assert!(is_from_1_to_2(&along, true), "along an edge: {along:?}");
    assert_eq!(on_top(Vec3::new(-1.0, 2.0, 1.0), Vec3::X), vec![], "beside the face");
    let touching = on_top(Vec3::new(-1.0, 1.0, 1.0), Vec3::new(1.0, -1.0, 0.0));
    assert_eq!(touching, vec![], "a corner touched is no stretch");
}

#[test]
fn a_curve_crossing_a_face_enters_and_leaves() {
    let mut world = World::new();
    let body = unit(&mut world);
    let top = box_face(&world, body, 1);
    let Surface::Plane(plane) = world.face(top).surface().clone() else {
        panic!("a planar face");
    };
    let line = Curve::Line(Line::new(Vec3::new(-1.0, 0.5, 1.0), Vec3::X));
    let (pcurve, _) = line.on_plane(&plane, 0.0, 3.0);
    let places = world
        .face(top)
        .crossings(&line, &pcurve, 0.0, 3.0, LINEAR_RESOLUTION)
        .expect("lines");
    let kinds: Vec<Transition> = places.iter().map(|c| c.kind).collect();
    assert!(places.iter().all(|c| c.in_a_point()));
    assert_eq!(kinds, vec![Transition::Entering, Transition::Leaving]);
    assert!((places[0].t0 - 1.0).abs() < 1e-12 && (places[1].t0 - 2.0).abs() < 1e-12);
    let through_corner = Curve::Line(Line::new(
        Vec3::new(-1.0, -1.0, 1.0),
        Vec3::new(1.0, 1.0, 0.0).normalized().expect("not zero"),
    ));
    let (pcurve, _) = through_corner.on_plane(&plane, 0.0, 4.0);
    let places = world
        .face(top)
        .crossings(&through_corner, &pcurve, 0.0, 4.0, LINEAR_RESOLUTION)
        .expect("lines");
    assert_eq!(places.len(), 2, "each corner is one place with two lanes");
    assert!(places.iter().all(|c| c.lanes.len() == 2 && c.in_a_point()));
    assert!(places.iter().all(|c| c.runs().next().is_none()));
    assert_eq!(places[0].kind, Transition::Entering);
    for place in &places {
        for span in &place.lanes {
            assert!(
                (span.t0 - place.t0).abs() < 1e-12 && span.t1 == span.t0,
                "a hit in a point has the parameter of its place on the curve: {span:?} at {place:?}"
            );
        }
    }
}

#[test]
fn a_run_along_an_edge_meets_its_lanes_in_the_order_along_the_curve() {
    // Along every edge of the top of the unit cube in both directions, from vertex to vertex: the lane before the run in
    // its start, the edge, the lane behind it in its end, wherever the loop begins.
    let mut world = World::new();
    let body = unit(&mut world);
    let top = world.face(box_face(&world, body, 1));
    let Surface::Plane(plane) = top.surface() else {
        panic!("a planar face");
    };
    let ends: Vec<[Vec3; 2]> = top.lanes().map(|l| [l.start_point(), l.end_point()]).collect();
    for [a, b] in ends.iter().flat_map(|&[a, b]| [[a, b], [b, a]]) {
        let line = Curve::Line(Line::new(a, (b - a).normalized().expect("not zero")));
        let (pcurve, _) = line.on_plane(plane, 0.0, 1.0);
        let places = top
            .crossings(&line, &pcurve, 0.0, 1.0, LINEAR_RESOLUTION)
            .expect("lines");
        let [place] = &places[..] else {
            panic!("one place along the edge: {places:?}");
        };
        let spans: Vec<(f64, f64)> = place.lanes.iter().map(|s| (s.t0, s.t1)).collect();
        assert_eq!(spans.len(), 3, "from {a:?} to {b:?}: {spans:?}");
        for (span, expected) in spans.iter().zip([(0.0, 0.0), (0.0, 1.0), (1.0, 1.0)]) {
            assert!(
                (span.0 - expected.0).abs() < 1e-12 && (span.1 - expected.1).abs() < 1e-12,
                "from {a:?} to {b:?}: {spans:?}"
            );
        }
    }
}

#[test]
fn excluding_an_end_omits_only_an_isolated_hit_at_that_end() {
    let mut world = World::new();
    let body = unit(&mut world);
    let top = world.face(box_face(&world, body, 1));
    let Surface::Plane(plane) = top.surface() else {
        panic!("a planar Face");
    };
    let meets = |x: f64, y: f64, length: f64, except: [bool; 2]| {
        let line = Curve::Line(Line::new(Vec3::new(x, y, 1.0), Vec3::X));
        let (pcurve, _) = line.on_plane(plane, 0.0, length);
        top.meets_except_ends(&line, &pcurve, 0.0, length, LINEAR_RESOLUTION, except)
            .expect("lines")
    };
    assert!(!meets(1.0, 0.5, 1.0, [true, false]));
    assert!(meets(1.0, 0.5, 1.0, [false, true]));
    assert!(!meets(-1.0, 0.5, 1.0, [false, true]));
    assert!(!meets(1.0, 1.0, 1.0, [true, false]), "two Lanes at one Vertex");
    assert!(!meets(2.0, 0.5, 1.0, [true, true]));
    assert!(meets(0.0, 0.5, 1.0, [true, true]), "interior between two marked ends");
    assert!(
        meets(0.0, 0.5, 3.0, [true, true]),
        "another crossing after a marked end"
    );
    assert!(
        meets(0.0, 1.0, 3.0, [true, true]),
        "a run along a Lane starting at a marked end"
    );
}

#[test]
fn a_curve_meets_a_face_by_its_middle_by_a_crossing_or_by_an_end_on_its_boundary_and_else_not() {
    // The top of the unit cube, z = 1 over [0, 1]²: a line inside, a line across the boundary with its middle outside,
    // a line beside the face, and a line beside it that ends on its boundary.
    let mut world = World::new();
    let body = unit(&mut world);
    let top = box_face(&world, body, 1);
    let Surface::Plane(plane) = world.face(top).surface().clone() else {
        panic!("a planar face");
    };
    let meets = |origin: Vec3, direction: Vec3, length: f64| {
        let line = Curve::Line(Line::new(origin, direction));
        let (pcurve, _) = line.on_plane(&plane, 0.0, length);
        world
            .face(top)
            .meets(&line, &pcurve, 0.0, length, LINEAR_RESOLUTION)
            .expect("lines")
    };
    assert!(meets(Vec3::new(0.25, 0.5, 1.0), Vec3::X, 0.5), "inside the face");
    assert!(
        meets(Vec3::new(0.75, 0.5, 1.0), Vec3::X, 2.0),
        "its middle beyond the face, its start on it"
    );
    assert!(!meets(Vec3::new(2.0, 0.5, 1.0), Vec3::X, 1.0), "beside the face");
    assert!(
        meets(Vec3::new(1.0, 0.5, 1.0), Vec3::X, 1.0),
        "beside the face from a point of its boundary"
    );
    // The general case of a crossing: the curve meets the face exactly where the crossings find a place.
    let line = Curve::Line(Line::new(Vec3::new(0.75, 0.5, 1.0), Vec3::X));
    let (pcurve, _) = line.on_plane(&plane, 0.0, 2.0);
    let places = world
        .face(top)
        .crossings(&line, &pcurve, 0.0, 2.0, LINEAR_RESOLUTION)
        .expect("lines");
    assert_eq!(places.len(), 1, "{places:?}");
}

#[test]
fn a_curve_that_begins_on_a_lane_within_its_tolerance_crosses_it_from_its_start() {
    // The edge y = 0 of the top of the unit cube with a tolerance of 10⁻³, and a line beginning 2·10⁻⁴ outside it
    // that enters the face at 20°, as a piece of a round rolled on from a change of support begins on the smooth edge
    // it crossed: the hit lies 5.8·10⁻⁴ along the line, and the middle between its start and the hit lies on the
    // boundary within the tolerance of the edge. The curve lies on the boundary up to the hit: one place from its
    // start, entering the face.
    let mut world = World::new();
    let body = unit(&mut world);
    let top = box_face(&world, body, 1);
    let front = world
        .face(top)
        .edges()
        .find(|e| e.curve().eval(e.t0()).y == 0.0 && e.curve().eval(e.t1()).y == 0.0)
        .expect("the edge y = 0 of the top")
        .id();
    let ends: Vec<VertexId> = world.edge(front).vertices().map(|v| v.id()).collect();
    for v in ends {
        world.vertex_mut(v).set_tol(1e-3);
    }
    world.edge_mut(front).set_tol(1e-3);
    let Surface::Plane(plane) = world.face(top).surface().clone() else {
        panic!("a planar face");
    };
    let (sine, cosine) = pm_numerics::sin_cos(20f64.to_radians());
    let line = Curve::Line(Line::new(Vec3::new(0.5, -2e-4, 1.0), Vec3::new(cosine, sine, 0.0)));
    let (pcurve, _) = line.on_plane(&plane, 0.0, 0.5);
    let places = world
        .face(top)
        .crossings(&line, &pcurve, 0.0, 0.5, LINEAR_RESOLUTION)
        .expect("the middle on the boundary is no failure");
    assert_eq!(places.len(), 1, "{places:?}");
    assert_eq!(places[0].t0, 0.0, "the place reaches back to the start of the range");
    assert!(places[0].t1 > 0.0, "{:?}", places[0]);
    assert!(places[0].in_a_point());
    assert_eq!(places[0].kind, Transition::Entering);
}

#[test]
fn a_ring_on_the_rim_of_a_face_meets_its_lane_all_round() {
    // Two cylinders of radius 1 stacked: the top ring of the lower one lies on the bottom ring of the upper one, the
    // rim of its bottom cap and of its mantle. The curve and the lane are closed, so both ends of the common part are
    // one point; its range on the curve is that of the hit, the whole period.
    let mut world = World::new();
    let lower = cylinder_at(&mut world, 0.0, 1.0);
    let upper = cylinder_at(&mut world, 2.0, 1.0);
    let ring = world
        .body(lower)
        .edges()
        .find(|e| e.curve().eval(0.0).z == 2.0)
        .expect("the top ring of the lower cylinder")
        .id();
    let curve = world.edge(ring).curve().clone();
    let (mantle, bottom) = (box_face(&world, upper, 0), box_face(&world, upper, 1));
    let Surface::Plane(plane) = world.face(bottom).surface().clone() else {
        panic!("a planar cap");
    };
    let places = world
        .face(bottom)
        .crossings(&curve, &curve.on_plane(&plane, 0.0, TAU).0, 0.0, TAU, LINEAR_RESOLUTION)
        .expect("two circles");
    assert_eq!(places.len(), 1, "{places:?}");
    assert_eq!(places[0].lanes.len(), 1);
    assert!(!places[0].in_a_point());
    assert!(places[0].runs().eq(&places[0].lanes));
    let span = places[0].lanes[0];
    assert!(span.t0.abs() < 1e-12 && (span.t1 - TAU).abs() < 1e-12, "{span:?}");
    for face in [bottom, mantle] {
        let x = world
            .edge(ring)
            .intersect_face(world.face(face))
            .expect("a circle on the face");
        assert!(x.points.is_empty(), "{:?}", x.points);
        assert_eq!(x.sections.len(), 1, "one section along the rim of {face:?}");
        let s = &x.sections[0];
        assert!(s.along.is_some(), "the section runs along the lane of the bottom ring");
        assert!(s.t0.abs() < 1e-12 && (s.t1 - TAU).abs() < 1e-12, "[{}, {}]", s.t0, s.t1);
    }
}

#[test]
fn two_overlapping_boxes_cut_a_face_in_pieces_inside_both() {
    let mut world = World::new();
    let a = unit(&mut world);
    let b = cuboid(&mut world, 2, Vec3::new(0.5, 0.25, 0.5), Vec3::new(1.5, 0.75, 1.5));
    let top_a = box_face(&world, a, 1);
    let left_b = box_face(&world, b, 4);
    // The side x = 0.5 of b cuts the top z = 1 of a in the line x = 0.5, z = 1 for y in [0.25, 0.75]; its ends are
    // where the edges of the side of b pierce the top of a, at (0.5, 0.25, 1) and (0.5, 0.75, 1).
    let through = vec![Vec3::new(0.5, 0.25, 1.0), Vec3::new(0.5, 0.75, 1.0)];
    let x = world
        .face(top_a)
        .intersect(
            world.face(left_b),
            &Hints {
                through,
                ..Hints::default()
            },
        )
        .expect("two planes");
    assert_eq!(x.pieces.len(), 1);
    let piece = &x.pieces[0];
    let BranchEnds::Open(s, e) = piece.ends else {
        panic!("a piece between two points");
    };
    let ends = [x.points[s].hint, x.points[e].hint];
    assert!(ends.contains(&Some(0)) && ends.contains(&Some(1)), "{ends:?}");
    assert_eq!(piece.known, None);
}

#[test]
fn a_plane_cutting_a_cylinder_less_deeply_than_an_edge_question_touches_it_as_the_edge_does() {
    let mut world = World::new();
    let cyl = cylinder(&mut world);
    // The side x = c of a box cuts the mantle of radius 1 one and a half resolutions deep: deeper than the linear
    // resolution, but within the sum of the tolerances of an edge and a face, with which the top ring of the cylinder
    // is cut against it.
    let c = 1.0 - 1.5 * LINEAR_RESOLUTION;
    let b = cuboid(&mut world, 2, Vec3::new(c, -0.5, 1.0), Vec3::new(c + 1.0, 0.5, 3.0));
    let side = box_face(&world, b, 4);
    let mantle = world
        .body(cyl)
        .faces()
        .map(|f| f.id())
        .min()
        .expect("the mantle comes first");
    let top_ring = world
        .face(mantle)
        .edges()
        .map(|e| e.id())
        .find(|&e| world.edge(e).curve().eval(0.0).z == 2.0)
        .expect("the top ring");
    let ring = world
        .edge(top_ring)
        .intersect_face(world.face(side))
        .expect("a circle and a plane");
    assert_eq!(ring.points.len(), 1, "the ring touches the side once");
    let touch = ring.points[0].position;
    let x = world
        .face(mantle)
        .intersect(
            world.face(side),
            &Hints {
                through: vec![touch],
                ..Hints::default()
            },
        )
        .expect("a cylinder and a plane");
    assert_eq!(x.pieces.len(), 1, "one line where the side touches the mantle, not two");
    assert_eq!(x.pieces[0].contact, Contact::Tangential);
}

/// The ring of two faces as the boolean collects it: the sections of the edges of each face lying on the other, with
/// their curves on `a` and on `b`.
fn ring(world: &World, a: FaceId, b: FaceId) -> Vec<IntersectionBranch> {
    let mut branches = Vec::new();
    for (own, other) in [(a, b), (b, a)] {
        for lane in world.face(own).lanes() {
            let edge = lane.edge();
            let x = edge.intersect_face(world.face(other)).expect("an edge against a face");
            for s in x.sections {
                let (pcurve_a, pcurve_b) = if own == a {
                    (lane.pcurve().clone(), s.pcurve)
                } else {
                    (s.pcurve, lane.pcurve().clone())
                };
                branches.push(IntersectionBranch {
                    curve: edge.curve().clone(),
                    pcurve_a,
                    pcurve_b,
                    t0: s.t0,
                    t1: s.t1,
                    ends: BranchEnds::Closed,
                    contact: Contact::Tangential,
                    deviation: s.deviation,
                });
            }
        }
    }
    branches
}

#[test]
fn stacked_boxes_lie_on_each_other_oppositely() {
    let mut world = World::new();
    let a = unit(&mut world);
    let b = cuboid(&mut world, 2, Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 1.0, 2.0));
    let top_a = box_face(&world, a, 1);
    let bottom_b = box_face(&world, b, 0);
    let around = ring(&world, top_a, bottom_b);
    assert_eq!(
        world
            .face(top_a)
            .coincidence(world.face(bottom_b), &around, [None, None]),
        Some(Orientation::Opposite)
    );
    let c = cuboid(&mut world, 3, Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 1.0));
    let top_c = box_face(&world, c, 1);
    let around = ring(&world, top_a, top_c);
    assert_eq!(
        world.face(top_a).coincidence(world.face(top_c), &around, [None, None]),
        Some(Orientation::Same)
    );
    // The side of the upper box meets the top of the lower one only along their common edge.
    let side = box_face(&world, b, 4);
    let along = ring(&world, top_a, side);
    assert!(!along.is_empty(), "the edge lies on both faces");
    assert_eq!(
        world.face(top_a).coincidence(world.face(side), &along, [None, None]),
        None
    );
}

#[test]
fn a_small_face_lying_on_a_large_one_is_found_from_either() {
    // A small box standing on a large one: either order gives the same answer.
    let mut world = World::new();
    let large = cuboid(&mut world, 1, Vec3::new(0.0, 0.0, 0.0), Vec3::new(100.0, 100.0, 1.0));
    let small = cuboid(&mut world, 2, Vec3::new(37.3, 61.7, 1.0), Vec3::new(37.4, 61.8, 1.5));
    let (top, bottom) = (box_face(&world, large, 1), box_face(&world, small, 0));
    let indices = [LaneIndex::new(world.face(top)), LaneIndex::new(world.face(bottom))];
    for (a, b) in [(top, bottom), (bottom, top)] {
        let around = ring(&world, a, b);
        assert_eq!(
            world.face(a).coincidence(world.face(b), &around, [None, None]),
            Some(Orientation::Opposite)
        );
    }
    // With the indices of the faces the same.
    let around = ring(&world, top, bottom);
    assert_eq!(
        world
            .face(top)
            .coincidence(world.face(bottom), &around, [Some(&indices[0]), Some(&indices[1])]),
        Some(Orientation::Opposite)
    );
}

#[test]
fn discs_overlapping_in_a_thin_lens_lie_on_each_other() {
    // The tops of two cylinders of radius 10 whose axes lie 19.5 apart: they overlap in a lens 0.5 wide, which falls
    // between the samples over either disc (20 across, 9 samples per direction). The ring around the lens is the
    // arc of each rim inside the other disc; that of the left rim crosses the start of its circle, in two pieces.
    let mut world = World::new();
    let left = cylinder_from(&mut world, Vec3::ZERO, 10.0);
    let right = cylinder_from(&mut world, Vec3::new(19.5, 0.0, 0.0), 10.0);
    let top = |world: &World, body: BodyId| {
        world
            .body(body)
            .faces()
            .find(|f| matches!(f.surface(), Surface::Plane(_)) && f.point(f.inner_point()).z == 2.0)
            .expect("the top of a cylinder")
            .id()
    };
    let (a, b) = (top(&world, left), top(&world, right));
    for (from, onto) in [(a, b), (b, a)] {
        let around = ring(&world, from, onto);
        assert_eq!(around.len(), 3, "an arc of each rim, the left one in two pieces");
        assert_eq!(
            world.face(from).coincidence(world.face(onto), &around, [None, None]),
            Some(Orientation::Same)
        );
    }
}

#[test]
fn a_ring_enclosing_nothing_on_one_face_bounds_no_common_region_as_the_samples_find() {
    // A cylinder standing on a box: the bottom rim of its mantle lies on the top of the box, a circle there and a
    // line of constant v on the mantle. The special case answers without sampling; the samples over the box of the
    // ring on either face find no common point.
    let mut world = World::new();
    let plate = cuboid(&mut world, 1, Vec3::new(-2.0, -2.0, -1.0), Vec3::new(2.0, 2.0, 0.0));
    let column = cylinder_at(&mut world, 0.0, 1.0);
    let (top, mantle) = (box_face(&world, plate, 1), box_face(&world, column, 0));
    let around = ring(&world, top, mantle);
    assert_eq!(around.len(), 1, "the bottom rim of the mantle");
    let (circle, line) = (
        around[0].pcurve_a.bounding_box(around[0].t0, around[0].t1),
        around[0].pcurve_b.bounding_box(around[0].t0, around[0].t1),
    );
    let (a, b) = (world.face(top), world.face(mantle));
    let tol = tolerance(a, b);
    assert!(encloses_nothing(b.surface(), line, tol) && !encloses_nothing(a.surface(), circle, tol));
    // The rim of the mantle a little off its line, as the rim of a fitted surface follows a parameter line within the
    // accuracy of the fit: within the tolerance it still encloses nothing, by twice the tolerance a band.
    let across = |width: f64| Box2::new(line.min, line.max + Vec2::new(0.0, width));
    assert!(encloses_nothing(b.surface(), across(tol / 2.0), tol));
    assert!(!encloses_nothing(b.surface(), across(2.0 * tol), tol));
    assert_eq!(a.coincidence(b, &around, [None, None]), None);
    for (from, samples, onto) in [(a, circle, b), (b, line, a)] {
        assert!(matches!(
            lying_on((from, None, samples), (onto, None), tol, Verify::EveryPoint),
            Lying::NoCommonPoint
        ));
    }
}

/// A hemisphere of the sphere of radius 2 about the origin, bounded by its own ring edge on the equator: the upper
/// one (`upper`) reaching the pole z = 2, otherwise the lower one, facing `facing`, in a body of its own.
fn hemisphere(world: &mut World, upper: bool, facing: Facing) -> FaceId {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let body = world.add_body(BodyKind::Solid, name(7));
    let shell = world.add_shell(body);
    let equator = world.add_edge(Curve::Circle(Circle::new(frame, 2.0)), 0.0, TAU, None, None, None, None);
    // Along u at v = 0 the region of an outward face lies on the left, towards +v: the upper hemisphere.
    let direction = if upper == (facing == Facing::Outward) {
        Direction::Along
    } else {
        Direction::Against
    };
    world.add_face(
        shell,
        Surface::Sphere(Sphere::new(frame, 2.0)),
        facing,
        name(54),
        None,
        vec![LoopSpec {
            lanes: vec![LaneSpec {
                edge: equator,
                direction,
                pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
            }],
        }],
    )
}

#[test]
fn hemispheres_of_one_sphere_lie_on_each_other_in_the_cap_their_ring_on_the_equator_bounds() {
    // The ring is the equator, a line of constant v on both faces; the region the faces have in common is the cap up
    // to the pole, which no edge bounds. Hemispheres on the same side lie on each other, a lower and an upper one only
    // meet.
    let mut world = World::new();
    let up = hemisphere(&mut world, true, Facing::Outward);
    let cavity = hemisphere(&mut world, true, Facing::Inward);
    let down = hemisphere(&mut world, false, Facing::Outward);
    let also_down = hemisphere(&mut world, false, Facing::Outward);
    for (a, b, expected) in [
        (up, cavity, Some(Orientation::Opposite)),
        (cavity, up, Some(Orientation::Opposite)),
        (down, also_down, Some(Orientation::Same)),
        (up, down, None),
        (down, cavity, None),
    ] {
        let around = ring(&world, a, b);
        assert_eq!(around.len(), 2, "the equator of each");
        let line = around[0].pcurve_a.bounding_box(around[0].t0, around[0].t1);
        let (fa, fb) = (world.face(a), world.face(b));
        assert!(
            encloses_nothing(fa.surface(), line, tolerance(fa, fb)),
            "the box of the ring alone is the line of the equator"
        );
        assert_eq!(
            world.face(a).coincidence(world.face(b), &around, [None, None]),
            expected,
            "{a:?} on {b:?}"
        );
    }
}

/// A half of the tube of the torus of the major radius 3 and the minor radius 1 about the z axis, in a body of its own:
/// the outer one (`outer`, v from −π/2 to π/2) or the inner one (v from π/2 to 3π/2), bounded by the circles at the
/// top and the bottom of the tube, each its own edge.
fn tube_half(world: &mut World, outer: bool) -> FaceId {
    let (major, minor) = (3.0, 1.0);
    let body = world.add_body(BodyKind::Solid, name(9));
    let shell = world.add_shell(body);
    let mut rim = |z: f64| {
        let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
        world.add_edge(
            Curve::Circle(Circle::new(frame, major)),
            0.0,
            TAU,
            None,
            None,
            None,
            None,
        )
    };
    let (top, bottom) = (rim(minor), rim(-minor));
    let lane = |edge: EdgeId, v: f64, direction: Direction| LaneSpec {
        edge,
        direction,
        pcurve: PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0))),
    };
    // The face lies left of every lane, towards +v along u: the lane at the lower end of the range runs along u, the
    // one at the upper end against it.
    let (lower, upper) = if outer {
        (
            lane(bottom, -FRAC_PI_2, Direction::Along),
            lane(top, FRAC_PI_2, Direction::Against),
        )
    } else {
        (
            lane(top, FRAC_PI_2, Direction::Along),
            lane(bottom, 3.0 * FRAC_PI_2, Direction::Against),
        )
    };
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    world.add_face(
        shell,
        Surface::Torus(Torus::new(frame, major, minor)),
        Facing::Outward,
        name(55),
        None,
        vec![LoopSpec { lanes: vec![lower] }, LoopSpec { lanes: vec![upper] }],
    )
}

#[test]
fn the_halves_of_a_tube_meet_only_along_their_rings_and_the_ring_decides_it_without_samples() {
    // The ring of the outer and the inner half of one tube is its top and its bottom circle, each a line of constant v
    // that goes around u. On the torus, closed in v, the way from a circle along v goes around the tube and meets the
    // circles again: the points next to the ring are all there is to a region beside it, and none of them is a common
    // point (the middles of the ways lie in the face itself and in the other half, farther than the tolerance from
    // its surface). So the ring decides, in a few projections, what the samples would find in many.
    use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};
    let mut world = World::new();
    let (outer, inner) = (tube_half(&mut world, true), tube_half(&mut world, false));
    let around = ring(&world, outer, inner);
    assert_eq!(around.len(), 4, "the two circles of each half");
    let (a, b) = (world.face(outer), world.face(inner));
    let count = |first: First| {
        let (answer, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
            coincidence_by(a, b, &around, [None, None], first)
        });
        (answer, record.expect("recorded").counters.get(Counter::Projections))
    };
    let (by_ring, at_ring) = count(First::Ring);
    let (by_samples, over_samples) = count(First::Samples);
    assert_eq!((by_ring, by_samples), (None, None));
    assert!(
        at_ring <= 4 * around.len() as u64,
        "{at_ring} projections for {} branches",
        around.len()
    );
    assert!(
        over_samples > 10 * at_ring,
        "{over_samples} projections over the samples, {at_ring} at the ring"
    );
}

#[test]
fn the_ring_and_the_samples_come_to_the_same_answer_in_either_order() {
    // The special case of the ring before the samples, tested against the samples before the ring, on faces of every
    // kind of ring: stacked boxes, a small face on a large one, a thin lens, the cap of a hemisphere, a disk cut out of
    // its face, the halves of a tube, faces on one surface value.
    let mut world = World::new();
    let mut cases: Vec<(FaceId, FaceId, Option<Orientation>)> = Vec::new();
    let a = unit(&mut world);
    let b = cuboid(&mut world, 2, Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 1.0, 2.0));
    let c = cuboid(&mut world, 3, Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 1.0, 1.0));
    let (top_a, bottom_b, top_c, side_b) = (
        box_face(&world, a, 1),
        box_face(&world, b, 0),
        box_face(&world, c, 1),
        box_face(&world, b, 4),
    );
    cases.push((top_a, bottom_b, Some(Orientation::Opposite)));
    cases.push((top_a, top_c, Some(Orientation::Same)));
    cases.push((top_a, side_b, None));
    let large = cuboid(&mut world, 4, Vec3::ZERO, Vec3::new(100.0, 100.0, 1.0));
    let small = cuboid(&mut world, 5, Vec3::new(37.3, 61.7, 1.0), Vec3::new(37.4, 61.8, 1.5));
    let (large_top, small_bottom) = (box_face(&world, large, 1), box_face(&world, small, 0));
    cases.push((large_top, small_bottom, Some(Orientation::Opposite)));
    cases.push((small_bottom, large_top, Some(Orientation::Opposite)));
    let (up, cavity) = (
        hemisphere(&mut world, true, Facing::Outward),
        hemisphere(&mut world, true, Facing::Inward),
    );
    let down = hemisphere(&mut world, false, Facing::Outward);
    cases.push((up, cavity, Some(Orientation::Opposite)));
    cases.push((up, down, None));
    let (outer, inner) = (tube_half(&mut world, true), tube_half(&mut world, false));
    cases.push((outer, inner, None));
    // Two faces on one plane value, which then needs no measure of every point.
    let flush = cuboid(&mut world, 7, Vec3::new(0.0, 0.0, 0.5), Vec3::new(1.0, 1.0, 1.0));
    let (flush_top, flush_bottom) = (box_face(&world, flush, 1), box_face(&world, a, 1));
    assert_eq!(world.face(flush_top).surface(), world.face(flush_bottom).surface());
    cases.push((flush_top, flush_bottom, Some(Orientation::Same)));
    let (left, right) = (
        cylinder_from(&mut world, Vec3::new(0.0, 50.0, 0.0), 10.0),
        cylinder_from(&mut world, Vec3::new(19.5, 50.0, 0.0), 10.0),
    );
    let tops: Vec<FaceId> = [left, right]
        .iter()
        .map(|&body| {
            world
                .body(body)
                .faces()
                .find(|f| matches!(f.surface(), Surface::Plane(_)) && f.point(f.inner_point()).z == 2.0)
                .expect("the top of a cylinder")
                .id()
        })
        .collect();
    cases.push((tops[0], tops[1], Some(Orientation::Same)));
    let block = cuboid(&mut world, 6, Vec3::new(0.0, 200.0, 0.0), Vec3::new(10.0, 210.0, 1.0));
    let (plate, disk) = holed_at(&mut world, block, Vec3::new(5.0, 205.0, 1.0), 2.0);
    cases.push((plate, disk, None));
    for (a, b, expected) in cases {
        let around = ring(&world, a, b);
        for first in [First::Samples, First::Ring] {
            assert_eq!(
                coincidence_by(world.face(a), world.face(b), &around, [None, None], first),
                expected,
                "{a:?} on {b:?}, {first:?} first"
            );
        }
        // Faces on one surface value lie on each other at every common point: the first one found is the answer
        // that measuring every common point gives.
        let (fa, fb) = (world.face(a), world.face(b));
        if fa.surface() == fb.surface() && expected.is_some() {
            let tol = tolerance(fa, fb);
            let on_a: RingCurve = |branch| &branch.pcurve_a;
            let ring_box = around.iter().fold(Box2::empty(), |all, branch| {
                all.union(&branch.pcurve_a.bounding_box(branch.t0, branch.t1))
            });
            let samples = Side::new(fa, None, (on_a, ring_box), tol).region;
            let found = |verify| lying_on((fa, None, samples), (fb, None), tol, verify);
            assert!(matches!(found(Verify::EveryPoint), Lying::On(..)), "{a:?} on {b:?}");
            assert_eq!(found(Verify::FirstCounted), found(Verify::EveryPoint), "{a:?} on {b:?}");
        }
    }
}

#[test]
fn the_points_next_to_a_ring_are_decisive_where_every_way_meets_the_ring_or_leaves_its_box() {
    let mut world = World::new();
    let plate = cuboid(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 1.0));
    let block = cuboid(&mut world, 2, Vec3::new(2.0, 2.0, 1.0), Vec3::new(4.0, 5.0, 3.0));
    let (top, bottom) = (box_face(&world, plate, 1), box_face(&world, block, 0));
    let around = ring(&world, top, bottom);
    assert_eq!(around.len(), 4, "the four rim edges of the block on the plate");
    let (a, b) = (world.face(top), world.face(bottom));
    let tol = tolerance(a, b);
    let on_a: RingCurve = |branch| &branch.pcurve_a;
    let ring_box = around.iter().fold(Box2::empty(), |all, branch| {
        all.union(&branch.pcurve_a.bounding_box(branch.t0, branch.t1))
    });
    // On a plane the ways into the block meet its rim again, the ways out of it leave the box: decisive, and the
    // points are common points of the faces, which lie on each other there.
    let side = Side::new(a, None, (on_a, ring_box), tol);
    let beside: Vec<_> = around
        .iter()
        .map(|branch| beside_branch(&side, &around, branch))
        .collect();
    assert!(beside.iter().all(|b| b.decisive));
    assert_eq!(
        beside.iter().map(|b| b.points.len()).sum::<usize>(),
        4,
        "the way into the block from each rim edge"
    );
    let footprint = Box3::new(Vec3::new(2.0, 2.0, 1.0), Vec3::new(4.0, 5.0, 1.0)).expanded(LINEAR_RESOLUTION);
    assert!(
        beside
            .iter()
            .flat_map(|b| &b.points)
            .all(|&p| footprint.contains(a.point(p)) && classify(a, p) == Containment::Inside)
    );
    // Where the region reaches a pole beyond the ring nothing is decided by the ways: they lead to the pole.
    let (up, cavity) = (
        hemisphere(&mut world, true, Facing::Outward),
        hemisphere(&mut world, true, Facing::Inward),
    );
    let around = ring(&world, up, cavity);
    let (a, b) = (world.face(up), world.face(cavity));
    let equator = around[0].pcurve_a.bounding_box(around[0].t0, around[0].t1);
    let side = Side::new(a, None, (on_a, equator), tolerance(a, b));
    assert!(
        around
            .iter()
            .all(|branch| !beside_branch(&side, &around, branch).decisive)
    );
}

#[test]
fn the_region_of_a_ring_along_the_end_of_a_round_stays_on_the_data_of_the_round() {
    // A ring along the end of the data of a round: the box of its fitted curve reaches past that end, where the round
    // cannot be evaluated. The region of the side ends with the data, and everything the coincidence asks over it is
    // evaluated there.
    let mut world = World::new();
    let (contact, _) = top_and_round(&mut world);
    let round = world
        .edge(contact)
        .lanes()
        .map(|lane| lane.face())
        .find(|face| matches!(face.surface(), Surface::Blend(_)))
        .expect("the round borders the top");
    let data = round.surface().held_at_ends(Box2::unbounded());
    let (_, end) = ROUND_RANGE;
    let past = Box2::new(Vec2::new(end - 0.25, -0.5), Vec2::new(data.max.x + FIT_ACCURACY, 0.5));
    let on_a: RingCurve = |branch| &branch.pcurve_a;
    let side = Side::new(round, None, (on_a, past), LINEAR_RESOLUTION);
    assert_eq!(side.region, Box2::new(past.min, Vec2::new(data.max.x, past.max.y)));
    assert!(!encloses_nothing(round.surface(), side.region, LINEAR_RESOLUTION));
    assert!(
        round
            .surface()
            .sample_points(side.region)
            .iter()
            .all(|&p| data.contains(p))
    );
    // A region within the data is the box of the ring, with every bit.
    let within = Box2::new(past.min, Vec2::new(end, past.max.y));
    assert_eq!(Side::new(round, None, (on_a, within), LINEAR_RESOLUTION).region, within);
}

#[test]
fn a_thin_ring_between_the_samples_is_found_next_to_the_ring() {
    // A cylinder of radius 4.05 standing on a box whose top has a hole of radius 4 under it: the bottom of the
    // cylinder lies on the top of the box in a ring 0.05 wide, which falls between the samples over the box of the
    // ring on either face (8.1 across, 9 samples per direction). The points next to the ring find it, from either;
    // half of them lie on the far side of a rim, in the hole or beyond the cylinder, and are no common points.
    let mut world = World::new();
    let block = cuboid(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 1.0));
    let (top, _) = holed_at(&mut world, block, Vec3::new(5.0, 5.0, 1.0), 4.0);
    let column = cylinder_from(&mut world, Vec3::new(5.0, 5.0, 1.0), 4.05);
    let bottom = world
        .body(column)
        .faces()
        .find(|f| f.facing() == Facing::Inward)
        .expect("the bottom of the cylinder")
        .id();
    let (a, b) = (world.face(top), world.face(bottom));
    let tol = tolerance(a, b);
    for (from, onto) in [(top, bottom), (bottom, top)] {
        let around = ring(&world, from, onto);
        assert_eq!(around.len(), 2, "the rim of the hole and that of the cylinder");
        let (f, o) = (world.face(from), world.face(onto));
        let samples = around.iter().fold(Box2::empty(), |all, branch| {
            all.union(&branch.pcurve_a.bounding_box(branch.t0, branch.t1))
        });
        assert!(matches!(
            lying_on((f, None, samples), (o, None), tol, Verify::EveryPoint),
            Lying::NoCommonPoint
        ));
        assert_eq!(f.coincidence(o, &around, [None, None]), Some(Orientation::Opposite));
    }
}

#[test]
fn the_first_crossing_with_curves_is_found_across_a_period() {
    // A line of constant u = 0.5 on the mantle of a cylinder, given a period on: a segment from u = 0.2 along u meets
    // it after 0.3, and not the start curve itself at u = 0.2.
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = box_face(&world, body, 0);
    let surface = world.face(mantle).surface();
    let across = PCurve::Line2(Line2::new(Vec2::new(0.5 + TAU, 0.0), Vec2::new(0.0, 1.0)));
    let start = PCurve::Line2(Line2::new(Vec2::new(0.2, 0.0), Vec2::new(0.0, 1.0)));
    let curves = [(&start, 0.0, 2.0), (&across, 0.0, 2.0)];
    let first = first_crossing(surface, Vec2::new(0.2, 1.0), Vec2::X, 1.0, curves.into_iter());
    assert!(
        matches!(first, Way::Crossing(t) if (t - 0.3).abs() < 1e-12),
        "{first:?}"
    );
    let none = first_crossing(surface, Vec2::new(0.2, 1.0), -Vec2::X, 0.1, curves.into_iter());
    assert_eq!(none, Way::Free, "nothing within reach the other way");
}

/// A sheet of one planar face in z = 0 whose loops are the polygons `loops` (corners in (x, y), the outer one
/// counterclockwise, holes clockwise), with line edges.
fn polygon_sheet(world: &mut World, loops: &[&[(f64, f64)]]) -> FaceId {
    let body = world.add_body(BodyKind::Sheet, name(8));
    let shell = world.add_shell(body);
    let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    let specs = loops
        .iter()
        .map(|corners| {
            let points: Vec<Vec3> = corners.iter().map(|&(x, y)| Vec3::new(x, y, 0.0)).collect();
            let vertices: Vec<VertexId> = points.iter().map(|&p| world.add_vertex(p, None, None)).collect();
            let n = points.len();
            let lanes = (0..n)
                .map(|i| {
                    let (a, b) = (points[i], points[(i + 1) % n]);
                    let line = Curve::Line(Line::new(a, (b - a).normalized().expect("not zero")));
                    let edge = world.add_edge(
                        line,
                        0.0,
                        a.dist(b),
                        Some(vertices[i]),
                        Some(vertices[(i + 1) % n]),
                        None,
                        None,
                    );
                    LaneSpec {
                        edge,
                        direction: Direction::Along,
                        pcurve: {
                            let e = world.edge(edge);
                            e.curve().on_plane(&plane, e.t0(), e.t1()).0
                        },
                    }
                })
                .collect();
            LoopSpec { lanes }
        })
        .collect();
    world.add_face(shell, Surface::Plane(plane), Facing::Outward, name(80), None, specs)
}

/// A strip of the mantle of a cylinder of radius `r` about z, from u = 0 to `width` and z = `bottom` to `bottom` +
/// `height`, as a sheet: arcs at the bottom and the top, lines at u = 0 and u = `width`; its loop starts with the
/// bottom arc, or with the line at u = `width` if `side_first`.
fn mantle_strip(world: &mut World, r: f64, width: f64, (bottom, height): (f64, f64), side_first: bool) -> FaceId {
    let top = bottom + height;
    let body = world.add_body(BodyKind::Sheet, name(9));
    let shell = world.add_shell(body);
    let frame = |z: f64| Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
    let corner = |u: f64, z: f64| Vec3::new(r * pm_numerics::cos(u), r * pm_numerics::sin(u), z);
    let corners = [
        corner(0.0, bottom),
        corner(width, bottom),
        corner(width, top),
        corner(0.0, top),
    ];
    let v: Vec<VertexId> = corners.iter().map(|&p| world.add_vertex(p, None, None)).collect();
    let arc = |w: &mut World, z: f64, a: VertexId, b: VertexId| {
        w.add_edge(
            Curve::Circle(Circle::new(frame(z), r)),
            0.0,
            width,
            Some(a),
            Some(b),
            None,
            None,
        )
    };
    let side = |w: &mut World, u: f64, a: VertexId, b: VertexId| {
        w.add_edge(
            Curve::Line(Line::new(corner(u, bottom), Vec3::Z)),
            0.0,
            height,
            Some(a),
            Some(b),
            None,
            None,
        )
    };
    let (low, high) = (arc(world, bottom, v[0], v[1]), arc(world, top, v[3], v[2]));
    let (right, left) = (side(world, width, v[1], v[2]), side(world, 0.0, v[0], v[3]));
    let line = |at: Vec2, along: Vec2| PCurve::Line2(Line2::new(at, along));
    let mut lanes = vec![
        LaneSpec {
            edge: low,
            direction: Direction::Along,
            pcurve: line(Vec2::new(0.0, bottom), Vec2::X),
        },
        LaneSpec {
            edge: right,
            direction: Direction::Along,
            pcurve: line(Vec2::new(width, bottom), Vec2::Y),
        },
        LaneSpec {
            edge: high,
            direction: Direction::Against,
            pcurve: line(Vec2::new(0.0, top), Vec2::X),
        },
        LaneSpec {
            edge: left,
            direction: Direction::Against,
            pcurve: line(Vec2::new(0.0, bottom), Vec2::Y),
        },
    ];
    if side_first {
        lanes.rotate_left(1);
    }
    world.add_face(
        shell,
        Surface::Cylinder(Cylinder::new(frame(0.0), r)),
        Facing::Outward,
        name(90),
        None,
        vec![LoopSpec { lanes }],
    )
}

#[test]
fn a_point_near_a_lane_in_the_parameter_plane_but_off_its_edge_in_space_is_classified() {
    // On a cylinder of radius 2 a step of 6.6·10⁻⁶ in u is 1.3·10⁻⁵ in space: off the edge at u = π/2 by more than
    // its tolerance, but within the tolerance of the paths in (u, v) of its lane. Every path to the point ends at the
    // lane; the side of the point decides whether it crossed. From a library part, where an intersect found every
    // path degenerate.
    let mut world = World::new();
    let id = mantle_strip(&mut world, 2.0, FRAC_PI_2, (0.0, 10.0), false);
    let face = world.face(id);
    let off = 1.3e-5 / 2.0;
    assert_eq!(classified(face, Vec2::new(FRAC_PI_2 - off, 7.9)), Containment::Inside);
    assert_eq!(classified(face, Vec2::new(FRAC_PI_2 + off, 7.9)), Containment::Outside);
    // The general case: farther from the lane, the same answers.
    assert_eq!(classified(face, Vec2::new(FRAC_PI_2 - 0.1, 7.9)), Containment::Inside);
    assert_eq!(classified(face, Vec2::new(FRAC_PI_2 + 0.1, 7.9)), Containment::Outside);
    // Within the tolerance in space it lies on the boundary.
    assert!(matches!(
        classified(face, Vec2::new(FRAC_PI_2 - 0.4 * LINEAR_RESOLUTION, 7.9)),
        Containment::Boundary(..)
    ));
}

#[test]
fn a_point_beyond_a_face_narrower_in_the_parameter_plane_than_its_tolerance_is_outside() {
    // A strip 6·10⁻⁶ wide in u on a cylinder of radius 82, 4.9·10⁻⁴ wide in space, its loop starting with the side
    // at u = 6·10⁻⁶: the middle of that lane lies within the tolerance in (u, v) of the other side, and a path from
    // there away from the strip meets that side at its start. It does not cross it: points beyond the strip lie
    // outside, as they do beyond a wide one.
    let mut world = World::new();
    let narrow = mantle_strip(&mut world, 82.0, 6e-6, (0.0, 0.26), true);
    let wide = mantle_strip(&mut world, 82.0, 0.1, (0.0, 0.26), true);
    for far in [Vec2::new(-0.5, 0.13), Vec2::new(-0.5, 0.1), Vec2::new(0.5, 0.13)] {
        assert_eq!(
            classified(world.face(narrow), far),
            Containment::Outside,
            "beyond the strip at {far:?}"
        );
        assert_eq!(
            classified(world.face(wide), far),
            Containment::Outside,
            "beyond the wide strip at {far:?}"
        );
    }
}

#[test]
fn a_point_just_beyond_a_corner_has_the_same_class_in_every_periodic_copy() {
    // The step beyond u = 0.2 is 4.9e-4 in space on this cylinder, well outside the vertex tolerance, but only
    // 6e-6 in the parameter plane. A path a whole period long can graze the corner within its crossing tolerance;
    // resolving the crossings at the spatial resolution distinguishes that near miss from a touch.
    let mut world = World::new();
    for side_first in [false, true] {
        let id = mantle_strip(&mut world, 82.0, 0.2, (0.0, 0.26), side_first);
        let face = world.face(id);
        for turn in [-2.0, -1.0, 0.0, 1.0, 2.0] {
            for offset in [6e-6, 0.1] {
                let uv = Vec2::new(0.2 + offset + turn * TAU, 0.26);
                assert_eq!(face.classify(uv), Containment::Outside, "{uv:?}");
                let index = LaneIndex::new(face);
                assert_eq!(face.classify_with(uv, &index), Containment::Outside, "indexed {uv:?}");
            }
        }
    }
}

#[test]
fn a_point_just_beyond_a_sharp_corner_on_the_line_of_a_side_is_outside() {
    // A triangle with a corner of about 20° at the origin and a side along y below it. The point on the line of that
    // side 1.07·10⁻⁵ beyond the corner is clear of its vertex, but every path to it from the other sides passes the
    // vertex within a third of that, and a path from the side runs along it. The loops are closed exactly, so that at the
    // resolution of the parameters the paths pass the vertex clearly.
    let mut world = World::new();
    let id = polygon_sheet(&mut world, &[&[(0.0, 0.0), (-3.6, -10.0), (0.0, -10.0)]]);
    let face = world.face(id);
    let index = LaneIndex::new(face);
    let beyond = 1.07 * LINEAR_RESOLUTION;
    // The general case: farther beyond the corner a coarse path is clean.
    for y in [beyond, 1.0] {
        let uv = Vec2::new(0.0, y);
        assert_eq!(face.classify(uv), Containment::Outside, "{y}");
        assert_eq!(face.classify_with(uv, &index), Containment::Outside, "indexed {y}");
    }
    // Within the tolerance of the vertex the point lies on the boundary.
    assert!(matches!(
        face.classify(Vec2::new(0.0, 0.9 * LINEAR_RESOLUTION)),
        Containment::Boundary(..)
    ));
}

#[test]
fn two_faces_are_searched_over_their_ranges_and_the_common_part_of_their_boxes_with_their_tolerance() {
    let mut world = World::new();
    let square =
        |world: &mut World, lo: f64, hi: f64| polygon_sheet(world, &[&[(lo, lo), (hi, lo), (hi, hi), (lo, hi)]]);
    let (a, b, apart) = (
        square(&mut world, 0.0, 1.0),
        square(&mut world, 0.5, 2.0),
        square(&mut world, 3.0, 4.0),
    );
    let (fa, fb) = (world.face(a), world.face(b));
    // Edges without a tolerance of their own have the linear resolution; the pair adds it once more.
    let tol = fa.intersection_tolerance(fb);
    assert_eq!(tol, 2.0 * LINEAR_RESOLUTION);
    let region = fa.search_region(fb, &Hints::default()).expect("overlapping boxes");
    assert_eq!((region.uv_a, region.uv_b), (fa.uv_box(), fb.uv_box()));
    let common = Box3::new(Vec3::new(0.5, 0.5, 0.0), Vec3::new(1.0, 1.0, 0.0)).expanded(tol);
    assert!(region.space.min.dist(common.min) < 1e-15 && region.space.max.dist(common.max) < 1e-15);
    // Apart: nothing to search, unless a point of the hints gives the place.
    let fc = world.face(apart);
    assert!(fa.search_region(fc, &Hints::default()).is_none());
    let at = Vec3::new(2.0, 2.0, 0.0);
    let hinted = Hints {
        through: vec![at],
        ..Hints::default()
    };
    let region = fa.search_region(fc, &hinted).expect("a point of the hints");
    assert!(region.space.contains(at) && region.space.diagonal() < 4.0 * tol);
}

#[test]
fn a_piece_grazing_the_boundary_of_a_face_at_its_middle_lies_outside_by_its_other_points() {
    // A strip of a cylinder of radius 10 about z, 0.006 wide in u, crosses the plane z = 0 in an arc 0.06 long. A
    // square on the plane lies outside the cylinder, its side along the tangent at the middle of the arc: the arc
    // lies within the tolerance of that side over 0.028 around its middle, beyond it outside the square.
    let mut world = World::new();
    let (r, width) = (10.0, 0.006);
    let strip = mantle_strip(&mut world, r, width, (-0.5, 1.0), false);
    let (s, c) = (pm_numerics::sin(width / 2.0), pm_numerics::cos(width / 2.0));
    let (radial, tangent) = ((c, s), (-s, c));
    let at = |along: f64, out: f64| {
        (
            r * c + tangent.0 * along + radial.0 * out,
            r * s + tangent.1 * along + radial.1 * out,
        )
    };
    let square = polygon_sheet(
        &mut world,
        &[&[at(-1.0, 0.0), at(-1.0, 2.0), at(1.0, 2.0), at(1.0, 0.0)]],
    );
    let x = world
        .face(strip)
        .intersect(world.face(square), &Hints::default())
        .expect("the piece lies outside the square");
    assert!(x.pieces.is_empty(), "{:?}", x.pieces);
    // The general case: the square moved a millimetre off the cylinder, no tolerance involved, the same answer.
    let apart = polygon_sheet(
        &mut world,
        &[&[at(-1.0, 1.0), at(-1.0, 3.0), at(1.0, 3.0), at(1.0, 1.0)]],
    );
    let x = world
        .face(strip)
        .intersect(world.face(apart), &Hints::default())
        .expect("nothing to find");
    assert!(x.pieces.is_empty());
}

/// How far beyond an end of its data [`evaluating_beyond_the_range_is_a_violated_precondition`] evaluates a curve:
/// 10⁻⁶, far more than the parameter resolution within which a parameter is the end, far less than any piece.
const BEYOND_THE_DATA: f64 = 1e-6;

#[test]
fn evaluating_beyond_the_range_is_a_violated_precondition() {
    // A torus (R = 5, r = 1) of one face, its axis tilted from z about y, cut by a band of the plane z = 0, |x| ≤ 1,
    // across the two places where its tube crosses that plane at y = ±5: traced
    // (no closed form takes a plane oblique to the axis of a torus), the pieces end where the curves leave the band.
    // The curve of each piece is the data of its branch, bounded at both ends: evaluated at them it gives the ends of
    // the data, beyond them it aborts with its precondition and gives no point on a ray.
    let mut world = World::new();
    let axis = Vec3::new(0.3, 0.0, 1.0).normalized().expect("not zero");
    let body = one_face(
        &mut world,
        Torus::new(Frame::new(Vec3::ZERO, axis, Vec3::Y).expect("not parallel"), 5.0, 1.0),
    );
    let band = polygon_sheet(&mut world, &[&[(-1.0, -7.0), (1.0, -7.0), (1.0, 7.0), (-1.0, 7.0)]]);
    let torus = world.face(box_face(&world, body, 0));
    let x = torus
        .intersect(world.face(band), &Hints::default())
        .expect("traced pieces");
    assert!(!x.pieces.is_empty(), "{x:?}");
    for piece in &x.pieces {
        let Curve::Nurbs(curve) = &piece.curve else {
            panic!("traced, so the data of its branch: {:?}", piece.curve);
        };
        let domain = CurveEval::domain(curve.as_ref(), f64::NEG_INFINITY, f64::INFINITY);
        assert!(domain.start.is_some() && domain.end.is_some(), "bounded: {domain:?}");
        let (lo, hi) = domain.range.expect("the range of the data").ends();
        assert!(lo <= piece.t0 && piece.t1 <= hi, "the piece lies in the data");
        let _ = (piece.curve.eval(lo), piece.curve.eval(hi));
        for t in [lo - BEYOND_THE_DATA, hi + BEYOND_THE_DATA] {
            let beyond = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| piece.curve.eval(t)));
            assert!(beyond.is_err(), "{t} beyond [{lo}, {hi}] gave {beyond:?}");
        }
    }
}

#[test]
fn a_piece_along_the_boundary_of_a_face_from_a_point_of_the_hints_is_the_touch_there() {
    // A strip of a cylinder of radius 10 about z, 0.0015 wide in u, crosses the plane z = 0 in an arc from (10, 0, 0)
    // 0.015 long. A face on the plane outside the cylinder has its side x = 10 along the tangent at that end of the
    // arc: the arc leaves the side with the second order, 10 · (1 − cos 0.0015) ≈ 1.1·10⁻⁵ at its other end, within the
    // tolerance of the side all along. A tab of the face reaching to x = 9 above the arc puts the arc into the range of
    // the face in its parameter plane, so that the side is no rim of that range. The edge of the strip at u = 0
    // touches the face at (10, 0, 0), an event of the caller: the piece lies in the zone of that touch and is no piece
    // of the faces, the point stays.
    let mut world = World::new();
    let strip = mantle_strip(&mut world, 10.0, 0.0015, (-0.5, 1.0), false);
    let face = polygon_sheet(
        &mut world,
        &[&[
            (10.0, -1.0),
            (12.0, -1.0),
            (12.0, 3.0),
            (9.0, 3.0),
            (9.0, 2.0),
            (10.0, 2.0),
        ]],
    );
    let touch = Vec3::new(10.0, 0.0, 0.0);
    let x = world
        .face(strip)
        .intersect(
            world.face(face),
            &Hints {
                through: vec![touch],
                ..Hints::default()
            },
        )
        .expect("the piece lies in the zone of the touch");
    assert!(x.pieces.is_empty(), "{:?}", x.pieces);
    assert!(x.points.iter().any(|p| p.hint == Some(0)), "{:?}", x.points);
    // Without the point of the hints the edges found nothing there, and a piece along the boundary contradicts them.
    let unexplained = world.face(strip).intersect(world.face(face), &Hints::default());
    assert!(
        matches!(unexplained, Err(IntersectionError::NotConverged(_))),
        "{unexplained:?}"
    );
    // The general case: the face moved a millimetre off the cylinder, no tolerance involved, nothing in both faces.
    let apart = polygon_sheet(
        &mut world,
        &[&[
            (11.0, -1.0),
            (13.0, -1.0),
            (13.0, 3.0),
            (10.0, 3.0),
            (10.0, 2.0),
            (11.0, 2.0),
        ]],
    );
    let x = world
        .face(strip)
        .intersect(
            world.face(apart),
            &Hints {
                through: vec![touch],
                ..Hints::default()
            },
        )
        .expect("nothing to find");
    assert!(x.pieces.is_empty());
}

#[test]
fn a_touch_is_a_point_of_two_faces_only_where_it_lies_in_both() {
    // A torus about x (R = 5, r = 1) of one face without loops, whose tube touches the plane z = 0 from below at the
    // origin: a square about the origin has the touch as its one point, `Touching`; the same square with a hole about
    // the origin none, though the surfaces touch there all the same.
    let mut world = World::new();
    let frame = Frame::new(Vec3::new(0.0, 0.0, -6.0), Vec3::X, Vec3::Y).expect("not parallel");
    let body = one_face(&mut world, Torus::new(frame, 5.0, 1.0));
    let about = polygon_sheet(&mut world, &[&[(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]]);
    let holed = polygon_sheet(
        &mut world,
        &[
            &[(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)],
            &[(-0.5, -0.5), (-0.5, 0.5), (0.5, 0.5), (0.5, -0.5)],
        ],
    );
    let torus = world.face(box_face(&world, body, 0));
    let x = torus.intersect(world.face(about), &Hints::default()).expect("a touch");
    assert!(x.pieces.is_empty());
    assert_eq!(x.points.len(), 1, "{:?}", x.points);
    assert_eq!(x.points[0].kind, PointKind::Touching);
    // Within the ball of radius w₂ = √(2 · tol / 1) about the touch, the curvature of the tube against the flat plane,
    // in which the surfaces stay within the tolerance.
    let zone = pm_numerics::sqrt(2.0 * tolerance(torus, world.face(about)));
    assert!(x.points[0].position.length() <= zone, "{:?}", x.points[0]);
    let x = torus.intersect(world.face(holed), &Hints::default()).expect("nothing");
    assert_eq!(x, FaceIntersection::default());
}

#[test]
fn the_inner_point_lies_between_levels_that_all_run_along_lanes() {
    // A plate notched from the top down to the middle of its height, with a square hole whose top and bottom lie at
    // the middles of the sides of the notch and of the plate: every line through the middle of the range or of a
    // lane runs along a lane. The first level between them, v = 0.25, meets the plate inside across its width.
    let mut world = World::new();
    let outer = [
        (0.0, 0.0),
        (4.0, 0.0),
        (4.0, 2.0),
        (2.5, 2.0),
        (2.5, 1.0),
        (1.5, 1.0),
        (1.5, 2.0),
        (0.0, 2.0),
    ];
    let hole = [(0.5, 0.5), (0.5, 1.5), (1.0, 1.5), (1.0, 0.5)];
    let face = polygon_sheet(&mut world, &[&outer, &hole]);
    let inner = world.face(face).inner_point();
    assert_eq!(inner, Vec2::new(2.0, 0.25));
    assert_eq!(world.face(face).classify(inner), Containment::Inside);
}

#[test]
fn the_inner_points_begin_with_the_inner_point_and_all_lie_inside() {
    // The notched plate with a hole: the first point is the inner point; the points after it lie on the further lines
    // of constant v and then of constant u, each inside the face. A point may come again where two lines cross in it.
    let mut world = World::new();
    let outer = [
        (0.0, 0.0),
        (4.0, 0.0),
        (4.0, 2.0),
        (2.5, 2.0),
        (2.5, 1.0),
        (1.5, 1.0),
        (1.5, 2.0),
        (0.0, 2.0),
    ];
    let hole = [(0.5, 0.5), (0.5, 1.5), (1.0, 1.5), (1.0, 0.5)];
    let face = polygon_sheet(&mut world, &[&outer, &hole]);
    let face = world.face(face);
    let points: Vec<Vec2> = face.inner_points().collect();
    assert_eq!(points[0], face.inner_point());
    assert!(points.len() > 1, "more than the one point: {points:?}");
    for &p in &points {
        assert_eq!(face.classify(p), Containment::Inside, "{p:?}");
    }
    assert!(
        points[1..].iter().any(|&p| (p - points[0]).length() > 1e-9),
        "a point other than the first: {points:?}"
    );
    // Along one line the longest piece comes first: the line v = 0.75 through the hole meets the plate over [0, 0.5]
    // and over [1, 4], and the middle of the longer piece comes before that of the shorter one.
    let at = |x: f64, y: f64| points.iter().position(|p| (*p - Vec2::new(x, y)).length() < 1e-9);
    let (long, short) = (
        at(2.5, 0.75).expect("the long piece"),
        at(0.25, 0.75).expect("the short piece"),
    );
    assert_eq!(short, long + 1, "{points:?}");
}

#[test]
fn spread_points_lie_all_over_the_face_also_in_its_corners() {
    let mut world = World::new();
    // A rectangle of 4 by 2: four lines, on each of them four points.
    let rectangle = polygon_sheet(&mut world, &[&[(0.0, 0.0), (4.0, 0.0), (4.0, 2.0), (0.0, 2.0)]]);
    let points: Vec<Vec2> = world.face(rectangle).spread_points(4).collect();
    assert_eq!(points.len(), 16);
    for (k, p) in points.iter().enumerate() {
        let at = Vec2::new((k % 4) as f64 + 0.5, (k / 4) as f64 * 0.5 + 0.25);
        assert!((*p - at).length() < 1e-9, "point {k}: {p:?} instead of {at:?}");
    }
    // One line: the middle.
    let alone: Vec<Vec2> = world.face(rectangle).spread_points(1).collect();
    assert_eq!(alone.len(), 1);
    assert!((alone[0] - Vec2::new(2.0, 1.0)).length() < 1e-9);
    // With a notch and a hole: none in either, one at least on every piece of a line, all of them inside.
    let outer = [
        (0.0, 0.0),
        (4.0, 0.0),
        (4.0, 2.0),
        (2.5, 2.0),
        (2.5, 1.0),
        (1.5, 1.0),
        (1.5, 2.0),
        (0.0, 2.0),
    ];
    let hole = [(0.5, 0.5), (0.5, 1.5), (1.0, 1.5), (1.0, 0.5)];
    let face = polygon_sheet(&mut world, &[&outer, &hole]);
    let face = world.face(face);
    let points: Vec<Vec2> = face.spread_points(6).collect();
    for &p in &points {
        assert_eq!(face.classify(p), Containment::Inside, "{p:?}");
    }
    let on = |v: f64, from: f64, to: f64| {
        let is_on = |p: &&Vec2| (p.y - v).abs() < 1e-9 && p.x > from && p.x < to;
        points.iter().filter(is_on).count()
    };
    // The line at 7/6 meets three pieces, of half a unit, of half a unit and of one and a half.
    let v = 7.0 / 6.0;
    assert_eq!(
        [on(v, 0.0, 0.5), on(v, 1.0, 1.5), on(v, 2.5, 4.0)],
        [1, 1, 2],
        "{points:?}"
    );
}

#[test]
fn spread_points_of_a_face_without_loops_lie_all_over_its_range() {
    let mut world = World::new();
    let body = world.add_body(pm_topology::BodyKind::Solid, Name::numbered(None, Token::Body, 1));
    let shell = world.add_shell(body);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let sphere = Surface::Sphere(pm_geometry::Sphere::new(frame, 2.0));
    let facing = pm_topology::Facing::Outward;
    let face = world.add_face(
        shell,
        sphere,
        facing,
        Name::numbered(None, Token::Side, 1),
        None,
        vec![],
    );
    let points: Vec<Vec3> = world
        .face(face)
        .spread_points(4)
        .map(|uv| world.face(face).point(uv))
        .collect();
    assert_eq!(points.len(), 16);
    // Two of the lines run above the equator and two below, and on each the points look to all four sides.
    assert_eq!(points.iter().filter(|p| p.z > 0.0).count(), 8);
    for side in [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y] {
        assert_eq!(points.iter().filter(|p| p.dot(side) > 0.0).count(), 8);
    }
}

#[test]
fn a_face_without_loops_has_the_middle_of_its_range_and_of_its_quarters_as_inner_points() {
    // A whole sphere: the middle of its range lies on the equator, the middles of the four quarters of the range lie
    // off it, two on either side.
    let mut world = World::new();
    let body = world.add_body(pm_topology::BodyKind::Solid, Name::numbered(None, Token::Body, 1));
    let shell = world.add_shell(body);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let sphere = Surface::Sphere(pm_geometry::Sphere::new(frame, 2.0));
    let face = world.add_face(
        shell,
        sphere,
        pm_topology::Facing::Outward,
        Name::numbered(None, Token::Side, 1),
        None,
        vec![],
    );
    let face = world.face(face);
    let range = face.uv_box();
    let centre = (range.min + range.max) * 0.5;
    let points: Vec<Vec2> = face.inner_points().collect();
    assert_eq!(points.len(), 5);
    assert_eq!(points[0], centre);
    assert_eq!(points[0], face.inner_point());
    for (k, &p) in points[1..].iter().enumerate() {
        let corner = Vec2::new(
            if k < 2 { range.min.x } else { range.max.x },
            if k % 2 == 0 { range.min.y } else { range.max.y },
        );
        assert!((p - (corner + centre) * 0.5).length() < 1e-12, "{p:?}");
        assert!(face.point(p).z.abs() > 1.0, "off the equator: {:?}", face.point(p));
    }
}

#[test]
fn the_inner_point_of_a_face_narrow_along_u_lies_across_it() {
    // 6.4 long and about twice the tolerance of its edges wide: a line of constant v runs along a long side within the
    // tolerance in the parameter plane wherever it lies, a line of constant u crosses both.
    let mut world = World::new();
    let outer = [(0.0, 0.0), (6.4, 0.0), (6.4, 1.8e-5), (0.0, 2.4e-5)];
    let face = polygon_sheet(&mut world, &[&outer]);
    let inner = world.face(face).inner_point();
    assert_eq!(world.face(face).classify(inner), Containment::Inside);
    assert!((inner.x - 3.2).abs() < 1e-9, "the middle of its length: {inner:?}");
    assert!((inner.y - 1.05e-5).abs() < 1e-9, "the middle of its width: {inner:?}");
}

#[test]
fn a_path_leaving_a_ring_at_a_shallow_angle_crosses_nothing_where_the_copies_of_the_ring_join() {
    // A point 1.1 · 10⁻⁵ below the rim of a mantle, beyond the tolerance of its edge: a path to it from the middle of
    // the ring passes the place a period on where one copy of the ring ends and the next begins, within the tolerance.
    let mut world = World::new();
    let body = cylinder_at(&mut world, 0.0, 2.5);
    let mantle = world.body(body).faces().next().expect("faces");
    for u in [1.1, 2.2, 3.1] {
        for v in [1.125e-5, 2.0 - 1.125e-5] {
            assert_eq!(
                mantle.classify(Vec2::new(u + TAU, v)),
                Containment::Inside,
                "at ({u}, {v})"
            );
        }
    }
}

#[test]
fn a_face_lies_in_a_plane_along_or_against_its_normal_and_not_in_another() {
    let mut world = World::new();
    let a = unit(&mut world);
    let plane = |origin: Vec3, normal: Vec3| Plane::new(Frame::new(origin, normal, Vec3::X).expect("not parallel"));
    let (bottom, top) = (world.face(box_face(&world, a, 0)), world.face(box_face(&world, a, 1)));
    // The plane z = 1 with its normal up: the top lies in it along it, the bottom (z = 0) does not lie in it.
    let up = plane(Vec3::new(5.0, -3.0, 1.0), Vec3::Z);
    assert_eq!(top.lies_in_plane(&up), Some(Orientation::Same));
    assert_eq!(bottom.lies_in_plane(&up), None);
    // With its normal down the top lies in it against it.
    assert_eq!(
        top.lies_in_plane(&plane(Vec3::new(0.0, 0.0, 1.0), -Vec3::Z)),
        Some(Orientation::Opposite)
    );
    // Within the linear resolution it still lies in it; beyond the tolerance, or tilted, not.
    let within = plane(Vec3::new(0.0, 0.0, 1.0 + 0.5 * LINEAR_RESOLUTION), Vec3::Z);
    assert_eq!(top.lies_in_plane(&within), Some(Orientation::Same));
    assert_eq!(top.lies_in_plane(&plane(Vec3::new(0.0, 0.0, 1.001), Vec3::Z)), None);
    let tilted = Vec3::new(0.01, 0.0, 1.0).normalized().expect("not zero");
    assert_eq!(top.lies_in_plane(&plane(Vec3::new(0.5, 0.5, 1.0), tilted)), None);
    // A face on another surface lies in no plane.
    let c = cylinder(&mut world);
    let mantle = world
        .body(c)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("a mantle");
    assert_eq!(mantle.lies_in_plane(&up), None);
    // A face that faces inward lies in the plane against the normal of its surface.
    let shell = world.body(a).outer_shell().expect("a shell").id();
    world.reverse_shell(shell);
    assert_eq!(
        world.face(box_face(&world, a, 1)).lies_in_plane(&up),
        Some(Orientation::Opposite)
    );
}

#[test]
fn faces_side_by_side_on_one_plane_share_their_surface_if_they_face_the_same_way() {
    let mut world = World::new();
    let a = unit(&mut world);
    let b = cuboid(&mut world, 2, Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 1.0));
    let (top_a, top_b) = (box_face(&world, a, 1), box_face(&world, b, 1));
    assert_ne!(
        world.face(top_a).surface(),
        world.face(top_b).surface(),
        "planes of different frames"
    );
    assert_eq!(world.face(top_a).shares_surface(world.face(top_b)), Ok(true));
    assert_eq!(world.face(top_b).shares_surface(world.face(top_a)), Ok(true));
    let (front_a, side_b) = (box_face(&world, a, 2), box_face(&world, b, 4));
    assert_eq!(
        world.face(top_a).shares_surface(world.face(front_a)),
        Ok(false),
        "across an edge"
    );
    assert_eq!(
        world.face(top_a).shares_surface(world.face(side_b)),
        Ok(false),
        "another plane"
    );
    // The bottom of a box on top of a: the same plane, its normal pointing down.
    let c = cuboid(&mut world, 3, Vec3::new(0.0, 1.0, 1.0), Vec3::new(1.0, 2.0, 2.0));
    assert_eq!(
        world.face(top_a).shares_surface(world.face(box_face(&world, c, 0))),
        Ok(false)
    );
    // b reversed: its top faces inward.
    let shell = world.body(b).outer_shell().expect("a shell").id();
    world.reverse_shell(shell);
    assert_eq!(world.face(top_a).shares_surface(world.face(top_b)), Ok(false));
}

#[test]
fn planes_share_a_surface_within_the_tolerance_of_their_faces() {
    let mut world = World::new();
    let a = unit(&mut world);
    let near = cuboid(
        &mut world,
        2,
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(2.0, 1.0, 1.0 + 0.5 * LINEAR_RESOLUTION),
    );
    let far = cuboid(
        &mut world,
        3,
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(2.0, 1.0, 1.0 + 10.0 * LINEAR_RESOLUTION),
    );
    let top = world.face(box_face(&world, a, 1));
    assert_eq!(top.shares_surface(world.face(box_face(&world, near, 1))), Ok(true));
    assert_eq!(top.shares_surface(world.face(box_face(&world, far, 1))), Ok(false));
}

#[test]
fn equal_surfaces_are_shared_as_the_intersection_finds_them() {
    // The special case of equal surfaces against the general one: a box in the same place has equal planes, a box
    // beside it planes of other frames; the tops share their surface either way, the tops and bottoms neither way.
    let mut world = World::new();
    let a = unit(&mut world);
    let same = unit(&mut world);
    let beside = cuboid(&mut world, 2, Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 1.0));
    for k in [1, 0] {
        let face = world.face(box_face(&world, a, k));
        let equal = world.face(box_face(&world, same, k));
        assert_eq!(face.surface(), equal.surface());
        assert_eq!(
            face.shares_surface(equal),
            face.shares_surface(world.face(box_face(&world, beside, k)))
        );
        assert_eq!(face.shares_surface(equal), Ok(true));
    }
    let shell = world.body(same).outer_shell().expect("a shell").id();
    world.reverse_shell(shell);
    let top = world.face(box_face(&world, a, 1));
    assert_eq!(
        top.shares_surface(world.face(box_face(&world, same, 1))),
        Ok(false),
        "equal surfaces, facing apart"
    );
}

#[test]
fn coaxial_cylinders_of_equal_radius_share_their_surface() {
    let mut world = World::new();
    let lower = cylinder(&mut world);
    let upper = cylinder_at(&mut world, 2.0, 1.0);
    let thicker = cylinder_at(&mut world, 2.0, 1.5);
    let mantle = |world: &World, body: BodyId| box_face(world, body, 0);
    let face = world.face(mantle(&world, lower));
    assert_eq!(face.shares_surface(world.face(mantle(&world, upper))), Ok(true));
    assert_eq!(face.shares_surface(world.face(mantle(&world, thicker))), Ok(false));
    let cap = world.face(box_face(&world, upper, 1));
    assert_eq!(face.shares_surface(cap), Ok(false), "a plane is no cylinder");
}

#[test]
fn sharing_a_surface_with_extents_computed_before_gives_the_same_answers() {
    // The special case (extents computed once) against the general one (computed per pair).
    let mut world = World::new();
    let a = unit(&mut world);
    let b = cuboid(&mut world, 2, Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 1.0));
    let round = cylinder(&mut world);
    let faces: Vec<FaceRef<'_>> = [a, b, round]
        .iter()
        .flat_map(|&body| world.body(body).faces())
        .collect();
    let extents: Vec<FaceExtent<'_>> = faces.iter().map(|&f| FaceExtent::new(f)).collect();
    for (i, &f) in faces.iter().enumerate() {
        assert_eq!(extents[i].space(), f.space_box());
        assert_eq!(extents[i].uv(), f.uv_box());
        assert_eq!(extents[i].tolerance(), f.largest_edge_tolerance());
        for (j, &g) in faces.iter().enumerate() {
            assert_eq!(
                f.shares_surface_with(g, [&extents[i], &extents[j]]),
                f.shares_surface(g)
            );
        }
    }
}

#[test]
fn a_pair_the_definitions_tell_apart_costs_no_layout_of_its_faces() {
    let mut world = World::new();
    let thin = cylinder(&mut world);
    let thick = cylinder_at(&mut world, 0.0, 1.5);
    let low = unit(&mut world);
    let high = cuboid(&mut world, 2, Vec3::new(0.0, 0.0, 5.0), Vec3::new(1.0, 1.0, 6.0));
    // Other radii, another distance of parallel planes, a plane and a cylinder: no direction decides any of them.
    for (a, b) in [
        (box_face(&world, thin, 0), box_face(&world, thick, 0)),
        (box_face(&world, low, 1), box_face(&world, high, 1)),
        (box_face(&world, low, 1), box_face(&world, thin, 0)),
    ] {
        let (a, b) = (world.face(a), world.face(b));
        let (ea, eb) = (FaceExtent::new(a), FaceExtent::new(b));
        assert_eq!(a.shares_surface_with(b, [&ea, &eb]), Ok(false));
        assert!(ea.area.get().is_none() && eb.area.get().is_none());
    }
    // One distance from the origin: only the directions of the planes tell, over the extent of both faces.
    let side = cuboid(&mut world, 3, Vec3::new(1.0, 0.0, 0.0), Vec3::new(2.0, 1.0, 1.0));
    let (a, b) = (
        world.face(box_face(&world, low, 1)),
        world.face(box_face(&world, side, 1)),
    );
    let (ea, eb) = (FaceExtent::new(a), FaceExtent::new(b));
    assert_eq!(a.shares_surface_with(b, [&ea, &eb]), Ok(true));
    assert!(ea.area.get().is_some() && eb.area.get().is_some());
}

#[test]
fn an_index_over_given_faces_classifies_as_the_index_of_their_body() {
    let mut world = World::new();
    let body = unit(&mut world);
    let faces = world.faces_of_bodies(&[body]).remove(0);
    let (given, of_body) = (FaceIndex::of_faces(&world, faces), FaceIndex::new(world.body(body)));
    let b = world.body(body);
    for p in [
        Vec3::new(0.5, 0.5, 0.5),
        Vec3::new(1.5, 0.5, 0.5),
        Vec3::new(0.5, 0.5, 1.0),
    ] {
        assert_eq!(b.classify(p, Some(&given)), b.classify(p, Some(&of_body)));
    }
}

#[test]
fn the_index_of_the_lanes_keeps_the_curves_of_every_lane_over_the_range_of_its_edge() {
    let mut world = World::new();
    let body = unit(&mut world);
    let (top, disk) = holed(&mut world, body);
    for face in [top, disk] {
        let f = world.face(face);
        let index = LaneIndex::new(f);
        for (r#loop, lanes) in f.loops().enumerate() {
            for index_in_loop in 0..lanes.lanes().count() {
                let place = LanePos {
                    r#loop,
                    index: index_in_loop,
                };
                let (curve, lane) = (index.curve(place), f.lane_at(place));
                let edge = lane.edge();
                assert_eq!((curve.curve(), curve.range()), (lane.pcurve(), (edge.t0(), edge.t1())));
                // The projection onto the prepared edge is that onto its curve.
                let point = edge.curve().eval((edge.t0() + edge.t1()) / 2.0) + Vec3::new(0.1, 0.2, 0.3);
                assert_eq!(
                    index.edge_curve(place).project(point),
                    edge.curve().project(point, edge.t0(), edge.t1())
                );
            }
        }
    }
}

#[test]
fn the_index_of_the_lanes_keeps_the_range_of_its_face() {
    let mut world = World::new();
    let round = cylinder(&mut world);
    for face in world.body(round).faces() {
        assert_eq!(LaneIndex::new(face).face_range(), face.uv_box());
    }
}

#[test]
fn points_lie_in_on_or_outside_a_box_and_a_cylinder() {
    let mut world = World::new();
    let body = unit(&mut world);
    let index = FaceIndex::new(world.body(body));
    let b = world.body(body);
    assert_eq!(b.classify(Vec3::new(0.5, 0.5, 0.5), Some(&index)), Containment3::Inside);
    assert_eq!(b.classify(Vec3::new(0.9, 0.1, 0.2), Some(&index)), Containment3::Inside);
    assert_eq!(
        b.classify(Vec3::new(1.5, 0.5, 0.5), Some(&index)),
        Containment3::Outside
    );
    assert_eq!(b.classify(Vec3::new(5.0, 5.0, 5.0), None), Containment3::Outside);
    assert!(matches!(
        b.classify(Vec3::new(0.5, 0.5, 1.0), None),
        Containment3::OnFace(..)
    ));
    let round = cylinder(&mut world);
    let r = world.body(round);
    assert_eq!(r.classify(Vec3::new(0.2, 0.3, 1.0), None), Containment3::Inside);
    assert_eq!(r.classify(Vec3::new(0.9, 0.9, 1.0), None), Containment3::Outside);
    assert_eq!(r.classify(Vec3::new(0.0, 0.0, 2.5), None), Containment3::Outside);
    assert_eq!(r.classify(Vec3::new(-0.5, 0.0, 0.1), None), Containment3::Inside);
}

/// The passages and parameters of the crossings of the line from `origin` along `direction` over [0, `length`].
fn crossings_of(world: &World, body: BodyId, origin: Vec3, direction: Vec3, length: f64) -> Vec<(Passage, f64)> {
    let line = Line::new(origin, direction.normalized().expect("a direction"));
    world
        .body(body)
        .line_crossings(&line, Range::new(0.0, length), None)
        .expect("the line runs in no surface")
        .into_iter()
        .map(|c| (c.passage, c.t))
        .collect()
}

#[test]
fn a_line_enters_and_leaves_a_box_and_a_cylinder_where_their_faces_lie() {
    let mut world = World::new();
    let cube = unit(&mut world);
    let crossings = crossings_of(&world, cube, Vec3::new(-1.0, 0.5, 0.25), Vec3::X, 3.0);
    assert_eq!(crossings.len(), 2);
    assert_eq!(crossings[0].0, Passage::Enter);
    assert_eq!(crossings[1].0, Passage::Leave);
    assert!(
        (crossings[0].1 - 1.0).abs() < 1e-12 && (crossings[1].1 - 2.0).abs() < 1e-12,
        "{crossings:?}"
    );
    // From inside the box: only the exit.
    let crossings = crossings_of(&world, cube, Vec3::new(0.5, 0.5, 0.5), Vec3::Z, 2.0);
    assert_eq!(crossings.iter().map(|c| c.0).collect::<Vec<_>>(), vec![Passage::Leave]);
    // Across the cylinder of radius 1 about z at height 1, x = ±0.6 at y = 0.8.
    let round = cylinder(&mut world);
    let crossings = crossings_of(&world, round, Vec3::new(-3.0, 0.8, 1.0), Vec3::X, 6.0);
    assert_eq!(
        crossings.iter().map(|c| c.0).collect::<Vec<_>>(),
        vec![Passage::Enter, Passage::Leave]
    );
    assert!(
        (crossings[0].1 - 2.4).abs() < 1e-9 && (crossings[1].1 - 3.6).abs() < 1e-9,
        "{crossings:?}"
    );
    // Along the axis of the cylinder through both caps.
    let crossings = crossings_of(&world, round, Vec3::new(0.0, 0.0, 3.0), -Vec3::Z, 4.0);
    assert_eq!(
        crossings.iter().map(|c| c.0).collect::<Vec<_>>(),
        vec![Passage::Enter, Passage::Leave]
    );
    // Nothing beyond the range.
    assert!(crossings_of(&world, round, Vec3::new(0.0, 0.0, 3.0), Vec3::Z, 4.0).is_empty());
}

#[test]
fn crossings_at_an_edge_or_grazing_a_surface_are_undecided_and_the_others_still_decided() {
    let mut world = World::new();
    let cube = unit(&mut world);
    // Into the edge between the top and the side x = 0, out through the bottom at x = 0.5: two undecided hits at the
    // edge (one per face), then a decided exit.
    let crossings = crossings_of(&world, cube, Vec3::new(-0.5, 0.5, 2.0), Vec3::new(1.0, 0.0, -2.0), 3.0);
    let passages: Vec<Passage> = crossings.iter().map(|c| c.0).collect();
    assert_eq!(
        passages,
        vec![Passage::Undecided, Passage::Undecided, Passage::Leave],
        "{crossings:?}"
    );
    // Grazing the mantle of the cylinder at y = 1.
    let round = cylinder(&mut world);
    let crossings = crossings_of(&world, round, Vec3::new(-3.0, 1.0, 1.0), Vec3::X, 6.0);
    assert!(crossings.iter().all(|c| c.0 == Passage::Undecided), "{crossings:?}");
}

#[test]
fn a_line_in_the_plane_of_a_face_cannot_be_crossed() {
    let mut world = World::new();
    let cube = unit(&mut world);
    let line = Line::new(Vec3::new(-1.0, 0.5, 1.0), Vec3::X);
    let top = box_face(&world, cube, 1);
    assert_eq!(
        world.body(cube).line_crossings(&line, Range::new(0.0, 3.0), None),
        Err(LineCrossingError::InSurface(top))
    );
}

#[test]
fn the_material_between_an_entry_and_the_next_exit_is_inside_as_the_point_in_body_decides() {
    let mut world = World::new();
    let bodies = [unit(&mut world), cylinder(&mut world)];
    let lines = [
        (Vec3::new(-1.0, 0.3, 0.7), Vec3::new(1.0, 0.2, 0.1)),
        (Vec3::new(0.2, -2.0, 0.1), Vec3::new(0.1, 1.0, 0.25)),
        (Vec3::new(-2.0, -1.5, 3.0), Vec3::new(1.0, 0.7, -1.2)),
        (Vec3::new(0.3, 0.4, -1.0), Vec3::new(0.05, -0.02, 1.0)),
    ];
    for body in bodies {
        let index = FaceIndex::new(world.body(body));
        for (origin, direction) in lines {
            let d = direction.normalized().expect("a direction");
            let crossings = crossings_of(&world, body, origin, direction, 8.0);
            let at = |t: f64| origin + d * t;
            let mut previous = 0.0;
            let mut inside = world.body(body).classify(origin, Some(&index)) == Containment3::Inside;
            for (passage, t) in crossings {
                let middle = at((previous + t) / 2.0);
                let expected = if inside {
                    Containment3::Inside
                } else {
                    Containment3::Outside
                };
                assert_eq!(
                    world.body(body).classify(middle, Some(&index)),
                    expected,
                    "{origin:?} {direction:?}"
                );
                match passage {
                    Passage::Enter => inside = true,
                    Passage::Leave => inside = false,
                    Passage::Undecided => panic!("a general line crosses decided: {origin:?} {direction:?} at {t}"),
                }
                previous = t;
            }
            assert!(!inside, "a line leaves the body it entered");
        }
    }
}

/// A solid bounded by one face without loops on `torus`.
fn one_face(world: &mut World, torus: Torus) -> BodyId {
    let body = world.add_body(BodyKind::Solid, name(6));
    let shell = world.add_shell(body);
    world.add_face(
        shell,
        Surface::Torus(torus),
        Facing::Outward,
        name(53),
        None,
        Vec::new(),
    );
    body
}

#[test]
fn points_lie_in_or_outside_an_apple_of_one_face() {
    // A torus about z whose tube (65.65) is wider than its radius (52.47): an apple with dimples at its poles on the
    // axis, z = ±39.45, and one face without loops. A segment from a point to the inner point of the face meets no
    // other face; the hit at its end decides.
    let mut world = World::new();
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let body = one_face(&mut world, Torus::new(frame, 52.47, 65.65));
    let apple = world.body(body);
    for inside in [
        Vec3::new(19.17, 0.0, -22.62),
        Vec3::new(52.47, 0.0, -60.0),
        Vec3::new(0.0, 0.0, 0.0),
    ] {
        assert_eq!(apple.classify(inside, None), Containment3::Inside, "{inside:?}");
    }
    for outside in [Vec3::new(0.0, 0.0, -45.0), Vec3::new(130.0, 0.0, 0.0)] {
        assert_eq!(apple.classify(outside, None), Containment3::Outside, "{outside:?}");
    }
    // The apple of a revolve about a vertical line of the plane Right, and the inner point of a cone inside it: the
    // intersection of the segment to the inner point of the apple with its surface found no piercing at the end of
    // the segment, where the distance from the surface is rounding.
    let frame = Frame::new(
        Vec3::new(0.0, -4.67007309791588, 83.66920200377362),
        Vec3::new(0.0, -1.0242094695980065e-10, -1.0),
        Vec3::new(0.0, 1.0, -1.0242094695980065e-10),
    )
    .expect("not parallel");
    let body = one_face(&mut world, Torus::new(frame, 52.47585532386572, 65.64939653315098));
    let p = Vec3::new(-2.347897947497473e-15, 14.501968578496154, 61.05031363845055);
    assert_eq!(world.body(body).classify(p, None), Containment3::Inside);
}

#[test]
fn a_known_branch_comes_back_as_a_piece_marked_known() {
    let mut world = World::new();
    let a = unit(&mut world);
    let b = cuboid(&mut world, 2, Vec3::new(0.25, 0.25, 1.0), Vec3::new(0.75, 0.75, 2.0));
    let top_a = box_face(&world, a, 1);
    let side_b = box_face(&world, b, 2);
    // The bottom edge of the side y = 0.25 of b lies on the top of a: a known branch from the section of that edge.
    let edge = world
        .face(side_b)
        .lanes()
        .find(|l| l.edge().vertices().all(|v| v.point().z == 1.0))
        .expect("the bottom edge")
        .edge();
    let curve = edge.curve().clone();
    let (Surface::Plane(pa), Surface::Plane(pb)) = (
        world.face(top_a).surface().clone(),
        world.face(side_b).surface().clone(),
    ) else {
        panic!("planar faces");
    };
    let known = pm_geometric_algorithms::IntersectionBranch {
        pcurve_a: curve.on_plane(&pa, edge.t0(), edge.t1()).0,
        pcurve_b: curve.on_plane(&pb, edge.t0(), edge.t1()).0,
        curve: curve.clone(),
        t0: edge.t0(),
        t1: edge.t1(),
        ends: BranchEnds::Open(0, 1),
        contact: Contact::Tangential,
        deviation: LINEAR_RESOLUTION,
    };
    let through = vec![curve.eval(edge.t0()), curve.eval(edge.t1())];
    let x = world
        .face(top_a)
        .intersect(
            world.face(side_b),
            &Hints {
                through,
                known: vec![known],
                touching: Vec::new(),
                ..Hints::default()
            },
        )
        .expect("two planes");
    assert_eq!(
        x.pieces.len(),
        1,
        "the computed line along the edge is replaced by the known one"
    );
    assert_eq!(x.pieces[0].known, Some(0));
}

/// Two faces meeting in an edge whose boxes miss each other by rounding: the mantle of a cylinder that stands a few ulps
/// above the top of a box (far less than the tolerance) is searched with its known bottom circle and no point, and the
/// circle comes back as it does where the boxes touch exactly.
#[test]
fn faces_whose_boxes_miss_by_rounding_are_searched_along_their_known_edge() {
    /// How far the cylinder stands above the box: a few ulps of its height, as rounding leaves it.
    const GAP: f64 = 4e-15;
    /// The radius of the cylinder, inside the top of the unit cube.
    const RADIUS: f64 = 0.25;
    let mut world = World::new();
    let a = unit(&mut world);
    let b = cylinder_from(&mut world, Vec3::new(0.5, 0.5, 1.0 + GAP), RADIUS);
    let top_a = box_face(&world, a, 1);
    let mantle = world
        .body(b)
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("the mantle")
        .id();
    assert!(
        world
            .face(top_a)
            .space_box()
            .intersection(&world.face(mantle).space_box())
            .is_empty(),
        "the boxes miss each other"
    );
    let edge = world
        .face(mantle)
        .lanes()
        .find(|l| l.edge().curve().eval(0.0).z == 1.0 + GAP)
        .expect("the bottom circle")
        .edge();
    let curve = edge.curve().clone();
    let Surface::Plane(pa) = world.face(top_a).surface().clone() else {
        panic!("a planar top");
    };
    let known = pm_geometric_algorithms::IntersectionBranch {
        pcurve_a: curve.on_plane(&pa, edge.t0(), edge.t1()).0,
        pcurve_b: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.0))),
        curve: curve.clone(),
        t0: edge.t0(),
        t1: edge.t1(),
        ends: BranchEnds::Closed,
        contact: Contact::Transversal,
        deviation: LINEAR_RESOLUTION,
    };
    let x = world
        .face(top_a)
        .intersect(
            world.face(mantle),
            &Hints {
                known: vec![known],
                ..Hints::default()
            },
        )
        .expect("a plane across a cylinder");
    assert_eq!(x.pieces.len(), 1, "the known circle");
    assert_eq!(x.pieces[0].known, Some(0));
}

#[test]
fn planned_loops_that_count_a_place_twice_bound_no_region() {
    let mut world = World::new();
    let body = unit(&mut world);
    let (top, disk) = holed(&mut world, body);
    // The outer loop with the circle run counterclockwise as a hole: inside the circle the path enters twice.
    let planned = |face: FaceId, reversed: bool| -> LoopSpec {
        let mut lanes: Vec<LaneSpec> = world
            .face(face)
            .loops()
            .find(|l| l.lanes().count() == if face == top { 4 } else { 1 })
            .expect("the loop")
            .lanes()
            .map(|l| LaneSpec {
                edge: l.edge().id(),
                direction: if reversed {
                    l.direction().reversed()
                } else {
                    l.direction()
                },
                pcurve: l.pcurve().clone(),
            })
            .collect();
        if reversed {
            lanes.reverse();
        }
        LoopSpec { lanes }
    };
    let loops = vec![planned(top, false), planned(disk, false)];
    let probe = uv_of(&world, top, Vec3::new(0.5, 0.5, 1.0));
    let face = world.face(top);
    assert_eq!(
        face.try_classify_against(&loops, uv_of(&world, top, Vec3::new(0.1, 0.5, 1.0))),
        Some(Containment::Inside)
    );
    let unfinished = pm_oriented_geometry::PlannedFace::new(&world, face.surface(), face.facing(), &loops);
    assert_eq!(
        unfinished.try_classify(probe),
        None,
        "an unfinished boundary can be rejected before insertion"
    );
    assert_eq!(face.try_classify_against(&loops, probe), None, "counted twice");
    // Around the outer loop run twice every place counts twice, also the one beyond the box.
    let twice = [planned(top, true), planned(top, true)];
    assert_eq!(face.try_lies_within_against(&twice, face.uv_box()), None);
}

#[test]
fn an_outer_shell_points_outwards_and_a_reversed_one_inwards() {
    let mut world = World::new();
    let body = unit(&mut world);
    let shell = world.body(body).outer_shell().expect("a shell").id();
    assert!(world.shell(shell).points_outward(None));
    world.reverse_shell(shell);
    assert!(
        !world.shell(shell).points_outward(None),
        "a cavity points into the region it encloses"
    );
    let round = cylinder(&mut world);
    let shell = world.body(round).outer_shell().expect("a shell");
    assert!(shell.points_outward(Some(&FaceIndex::of_shell(shell))));
    assert_eq!(
        FaceAlgorithmsShellRef::classify(shell, Vec3::new(0.1, 0.1, 1.0), None),
        Containment3::Inside
    );
    assert_eq!(
        FaceAlgorithmsShellRef::classify(shell, Vec3::new(3.0, 0.1, 1.0), None),
        Containment3::Outside
    );
}

#[test]
fn a_segment_that_touches_its_target_face_does_not_decide_a_point() {
    // A point beside the mantle of a cylinder of radius 1, 0.5 from the inner point of the mantle along a line that
    // dips into the cylinder by an angle of 1e-5 (or 1e-7) before it reaches that point: the segment crosses the
    // mantle twice, 2e-5 apart and 5e-11 deep, which the intersection reports as one touch at the inner point. The
    // normal there points along the segment, as it does where a segment leaves a solid it started in, and the angle
    // is far above the angular resolution; the touch decides nothing, and the next face does: the point lies
    // outside. With a dip that the intersection tells apart (0.1) the mantle itself decides the same.
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = world
        .body(body)
        .faces()
        .find(|face| matches!(face.surface(), Surface::Cylinder(_)))
        .expect("the mantle");
    let uv = mantle.inner_point();
    let (q, normal) = (mantle.point(uv), mantle.normal(uv));
    let around = Vec3::Z.cross(normal);
    for dip in [1e-5_f64, 1e-7, 0.1] {
        let direction = around * cos(dip) + normal * sin(dip);
        let p = q - direction * 0.5;
        assert!(p.dist(Vec3::new(0.0, 0.0, p.z)) > 1.0, "{dip}: beside the cylinder");
        assert_eq!(world.body(body).classify(p, None), Containment3::Outside, "{dip}");
    }
    // The orientation of the shell is asked by such a segment as well: from far outside its box.
    assert!(world.body(body).outer_shell().expect("a shell").points_outward(None));
}

/// A sheet of one square face in the plane z = 0 from (0, 0) to (1, 1), its normal up (+z).
fn square_sheet(world: &mut World) -> BodyId {
    let body = world.add_body(BodyKind::Sheet, name(7));
    let shell = world.add_shell(body);
    let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let vertices: Vec<VertexId> = corners.iter().map(|&p| world.add_vertex(p, None, None)).collect();
    let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    let lanes = (0..4)
        .map(|i| {
            let (a, b) = (corners[i], corners[(i + 1) % 4]);
            let line = Curve::Line(Line::new(a, (b - a).normalized().expect("not zero")));
            let edge = world.add_edge(
                line,
                0.0,
                1.0,
                Some(vertices[i]),
                Some(vertices[(i + 1) % 4]),
                None,
                None,
            );
            LaneSpec {
                edge,
                direction: Direction::Along,
                pcurve: {
                    let e = world.edge(edge);
                    e.curve().on_plane(&plane, e.t0(), e.t1()).0
                },
            }
        })
        .collect();
    world.add_face(
        shell,
        Surface::Plane(plane),
        Facing::Outward,
        name(70),
        None,
        vec![LoopSpec { lanes }],
    );
    body
}

#[test]
fn a_point_lies_in_front_of_behind_or_on_a_sheet() {
    let mut world = World::new();
    let sheet = square_sheet(&mut world);
    let index = FaceIndex::new(world.body(sheet));
    let s = world.body(sheet);
    for index in [None, Some(&index)] {
        // In front: the side the normal points to.
        assert_eq!(s.side(Vec3::new(0.5, 0.5, 1.0), index), Some(Containment3::Outside));
        assert_eq!(s.side(Vec3::new(0.2, 0.7, -2.0), index), Some(Containment3::Inside));
        assert!(matches!(
            s.side(Vec3::new(0.5, 0.5, 0.0), index),
            Some(Containment3::OnFace(..))
        ));
        // Beyond the rim the side of the face it is tried against: a sheet has no box that would bound it.
        assert_eq!(s.side(Vec3::new(5.0, 5.0, -1.0), index), Some(Containment3::Inside));
        // In its plane beyond the rim the sheet has no side: every segment to it runs along it.
        assert_eq!(s.side(Vec3::new(5.0, 5.0, 0.0), index), None);
    }
}

#[test]
#[should_panic(expected = "only a sheet has sides")]
fn a_solid_has_no_sides() {
    let mut world = World::new();
    let body = unit(&mut world);
    world.body(body).side(Vec3::new(0.5, 0.5, 0.5), None);
}

/// An edge on the line through `at` along `along`, over [−`half`, `half`] about `at`.
fn line_edge(world: &mut World, at: Vec3, along: Vec3, half: f64) -> EdgeId {
    let line = Line::new(at, along.normalized().expect("not zero"));
    let ends = [-half, half].map(|t| Some(world.add_vertex(line.eval(t), None, None)));
    world.add_edge(Curve::Line(line), -half, half, ends[0], ends[1], None, None)
}

/// The mantle of `body`, a cylinder.
fn mantle_of(world: &World, body: BodyId) -> FaceId {
    let mut faces = world.body(body).faces();
    let mantle = faces.find(|face| matches!(face.surface(), Surface::Cylinder(_)));
    mantle.expect("the mantle").id()
}

#[test]
fn a_stretch_of_an_edge_is_a_section_where_it_lies_in_the_face_all_over() {
    let mut world = World::new();
    let body = unit(&mut world);
    let top = box_face(&world, body, 1);
    let over = |world: &World, edge: EdgeId, (t0, t1): (f64, f64)| {
        let section = world.edge(edge).section_over(world.face(top), t0, t1);
        section.expect("a line on a plane")
    };
    // In the top, through its middle: the stretch itself, with its curve in the parameter plane.
    let lying = line_edge(&mut world, Vec3::new(0.5, 0.5, 1.0), Vec3::X, 2.0);
    let section = over(&world, lying, (-0.25, 0.375)).expect("inside the top");
    assert_eq!((section.t0, section.t1, section.along), (-0.25, 0.375, None));
    for t in [-0.25, 0.0, 0.375] {
        let uv = section.pcurve.eval(t);
        assert!((uv - uv_of(&world, top, Vec3::new(0.5 + t, 0.5, 1.0))).length() < 1e-12);
    }
    assert!(over(&world, lying, (1.0, 1.5)).is_none(), "beyond the top");
    let along = line_edge(&mut world, Vec3::new(0.5, 0.0, 1.0), Vec3::X, 0.5);
    assert!(over(&world, along, (-0.25, 0.25)).is_none(), "along its boundary");
    let above = line_edge(&mut world, Vec3::new(0.5, 0.5, 1.1), Vec3::X, 0.25);
    assert!(over(&world, above, (-0.25, 0.25)).is_none(), "above it");
    // Across the top the edge keeps to it within the tolerance on both sides, in one place.
    let across = line_edge(&mut world, Vec3::new(0.5, 0.5, 1.0), Vec3::Z, 0.25);
    let near = world.edge(across).tolerance() + LINEAR_RESOLUTION;
    assert!(over(&world, across, (-near, near)).is_none(), "through it");
    assert!(over(&world, across, (0.0, near)).is_none(), "up from it");
}

#[test]
fn a_stretch_about_a_touch_is_a_section_as_far_as_it_stays_within_the_tolerance() {
    // A tangent of a cylinder of radius 1 leaves it by t²/2 at the distance t from the touch: within the tolerance up to
    // √(2 · tol), which the touch alone does not say.
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = mantle_of(&world, body);
    let tangent = line_edge(&mut world, Vec3::new(1.0, 0.0, 1.0), Vec3::Y, 1.0);
    let edge = world.edge(tangent);
    let reach = sqrt(2.0 * (edge.tolerance() + LINEAR_RESOLUTION));
    let over = |t: f64| {
        edge.section_over(world.face(mantle), -t, t)
            .expect("a line at a cylinder")
    };
    let section = over(0.9 * reach).expect("within the tolerance");
    assert!(section.deviation > 0.0 && section.deviation <= edge.tolerance() + LINEAR_RESOLUTION);
    assert!(over(1.1 * reach).is_none(), "beyond the tolerance at both ends");
}

#[test]
fn a_touch_whose_zone_reaches_the_boundary_of_the_face_is_a_place_of_the_boundary() {
    // A tangent of the mantle of a cylinder of radius 1 at half a right angle to its axis leaves it by t²/4 at the
    // distance t from the touch, so it stays within the tolerance of 10⁻⁵ up to 6.3 · 10⁻³ from there. With the touch
    // 0.05 below the upper rim it is a point of the mantle; 10⁻³ below it the edge crosses the rim within that stretch.
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = mantle_of(&world, body);
    for (below, points) in [(0.05, 1), (1e-3, 0)] {
        let touching = line_edge(
            &mut world,
            Vec3::new(1.0, 0.0, 2.0 - below),
            Vec3::new(0.0, 1.0, 1.0),
            0.5,
        );
        let met = world.edge(touching).intersect_face(world.face(mantle));
        let met = met.expect("a line and a cylinder");
        assert_eq!(met.points.len(), points, "{below}: {met:?}");
        assert!(met.sections.is_empty());
    }
}

#[test]
fn a_shell_that_encloses_nothing_has_no_orientation() {
    let mut world = World::new();
    let body = unit(&mut world);
    let shell = world.body(body).outer_shell().expect("a shell").id();
    assert_eq!(world.shell(shell).try_points_outward(None), Some(true));
    world.reverse_shell(shell);
    assert_eq!(world.shell(shell).try_points_outward(None), Some(false));
    // Two discs of one plane along one rim, their normals away from each other.
    let flat = world.add_body(BodyKind::Solid, name(9));
    let shell = world.add_shell(flat);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let plane = Plane::new(frame);
    let rim = world.add_edge(Curve::Circle(Circle::new(frame, 1.0)), 0.0, TAU, None, None, None, None);
    for (facing, direction) in [
        (Facing::Outward, Direction::Along),
        (Facing::Inward, Direction::Against),
    ] {
        let (pcurve, _) = world.edge(rim).curve().on_plane(&plane, 0.0, TAU);
        let lanes = vec![LaneSpec {
            edge: rim,
            direction,
            pcurve,
        }];
        world.add_face(
            shell,
            Surface::Plane(plane),
            facing,
            name(90),
            None,
            vec![LoopSpec { lanes }],
        );
    }
    assert_eq!(world.shell(shell).try_points_outward(None), None);
    // So it bounds no solid.
    let first = world.shell(shell).faces().next().expect("two discs").id();
    assert_eq!(world.body(flat).shells_by_solid(), Err(first));
}

/// A new shell of `body` that is a sphere about `centre` of radius `r`, facing `facing`.
fn round_shell(world: &mut World, body: BodyId, centre: Vec3, r: f64, facing: Facing) -> ShellId {
    let shell = world.add_shell(body);
    let frame = Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel");
    let sphere = Surface::Sphere(Sphere::new(frame, r));
    world.add_face(shell, sphere, facing, name(91), None, Vec::new());
    shell
}

#[test]
fn a_cavity_belongs_to_the_innermost_outer_shell_around_it() {
    // A ball of 10 with a cavity of 8, in which a ball of 6 stands that has a cavity of 2, whatever their order in the
    // body.
    for turned in [false, true] {
        let mut world = World::new();
        let body = world.add_body(BodyKind::Solid, name(9));
        let mut radii = [10.0, 8.0, 6.0, 2.0];
        if turned {
            radii.reverse();
        }
        let shells = radii.map(|r| {
            let facing = if r == 10.0 || r == 6.0 {
                Facing::Outward
            } else {
                Facing::Inward
            };
            round_shell(&mut world, body, Vec3::ZERO, r, facing)
        });
        let of = |r: f64| shells[radii.iter().position(|&other| other == r).expect("one of the four")];
        let mut solids = vec![(of(10.0), vec![of(8.0)]), (of(6.0), vec![of(2.0)])];
        if turned {
            solids.reverse();
        }
        assert_eq!(world.body(body).shells_by_solid(), Ok(solids), "turned {turned}");
    }
}

#[test]
fn a_cavity_that_touches_its_outer_shell_lies_in_it() {
    // A ball as wide and as high as the cylinder around it: along its equator, where the first point inside its face
    // lies, it touches the mantle.
    let mut world = World::new();
    let body = cylinder(&mut world);
    let outer = world.body(body).outer_shell().expect("a shell").id();
    let cavity = round_shell(&mut world, body, Vec3::new(0.0, 0.0, 1.0), 1.0, Facing::Inward);
    assert_eq!(world.body(body).shells_by_solid(), Ok(vec![(outer, vec![cavity])]));
}

#[test]
fn a_cavity_in_no_outer_shell_bounds_no_solid() {
    let mut world = World::new();
    let body = unit(&mut world);
    let beside = round_shell(&mut world, body, Vec3::new(5.0, 0.0, 0.0), 1.0, Facing::Inward);
    let face = world.shell(beside).faces().next().expect("a sphere").id();
    assert_eq!(world.body(body).shells_by_solid(), Err(face));
}

#[test]
fn a_touch_within_the_zone_of_a_touch_at_an_end_is_that_of_the_end() {
    // A circle of radius 5 inside the rim of radius 10, touching it at (10, 0, 0), where the arc ends at a vertex: the
    // curves stay within the width of the meeting at the vertex, tol and twice the tolerance of the vertex, 4 · 10⁻⁵,
    // for √(2 · 4 · 10⁻⁵ / (1/5 − 1/10)) ≈ 0.028 mm along the rim. A touch reported 10⁻⁴ mm from the vertex is the
    // vertex's; one 0.1 mm away is not.
    let mut world = World::new();
    let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let rim = world.add_edge(
        Curve::Circle(Circle::new(ground, 10.0)),
        0.0,
        TAU,
        None,
        None,
        None,
        None,
    );
    let inner = Frame::new(Vec3::new(5.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    let (start, end) = (
        world.add_vertex(Circle::new(inner, 5.0).eval(-1.0), None, None),
        world.add_vertex(Vec3::new(10.0, 0.0, 0.0), None, None),
    );
    let arc = world.add_edge(
        Curve::Circle(Circle::new(inner, 5.0)),
        -1.0,
        0.0,
        Some(start),
        Some(end),
        None,
        None,
    );
    let tol = 2.0 * LINEAR_RESOLUTION;
    let (a, r) = (world.edge(arc), world.edge(rim));
    for (s, at_end) in [(1e-5, true), (1e-2, false)] {
        let position = r.curve().eval(s);
        assert_eq!(touch_at_end(a, r, (-2.0 * s, s), position, tol), at_end, "{s}");
    }
    // A line tangent to the mantle of a cylinder of radius 1 along y, ending where it touches it, at (1, 0, 1): the
    // zone is √(2 · 4 · 10⁻⁵ / 1) ≈ 0.0089 mm wide.
    let column = cylinder_at(&mut world, 0.0, 1.0);
    let mantle = box_face(&world, column, 0);
    let (from, to) = (
        world.add_vertex(Vec3::new(1.0, -1.0, 1.0), None, None),
        world.add_vertex(Vec3::new(1.0, 0.0, 1.0), None, None),
    );
    let line = world.add_edge(
        Curve::Line(Line::new(Vec3::new(1.0, -1.0, 1.0), Vec3::Y)),
        0.0,
        1.0,
        Some(from),
        Some(to),
        None,
        None,
    );
    let (l, face) = (world.edge(line), world.face(mantle));
    for (off, at_end) in [(1e-4, true), (0.1, false)] {
        let position = Vec3::new(1.0, -off, 1.0);
        let (uv, _) = face.surface().project(position, face.uv_box());
        let point = CurveSurfacePoint {
            t: 1.0 - off,
            uv,
            position,
            contact: Contact::Tangential,
            zone: pm_numerics::Range::point(1.0 - off),
            origin: pm_geometric_algorithms::Origin::Constructed,
        };
        assert_eq!(touch_at_end_on_face(l, face, &point, tol), at_end, "{off}");
    }
}

#[test]
fn a_flat_crossing_within_the_zone_of_a_crossing_at_an_end_is_that_of_the_end() {
    // A line from the vertex at the origin along x, and a line through (0.01, 0, 0) at the angle β to it: they cross
    // 0.01 mm from the vertex, which lies 0.01 · sin β from the second line. At β = 10⁻³ the lines stay within the
    // width of the meeting at the vertex, the sum of their tolerances and twice that of the vertex, 4 · 10⁻⁵, for
    // 0.04 mm about the crossing: it holds the vertex, which lies on the second line within its tolerance and that of
    // the vertex, so the crossing is the vertex's and the question of the vertex on that line has it. At β = 10⁻² the
    // zone is 0.004 mm and the crossing stays. A crossing at a right angle 0.01 mm away is not the vertex's.
    let mut world = World::new();
    let (origin, far) = (
        world.add_vertex(Vec3::ZERO, None, None),
        world.add_vertex(Vec3::X, None, None),
    );
    let along_x = world.add_edge(
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
        0.0,
        1.0,
        Some(origin),
        Some(far),
        None,
        None,
    );
    let crossing = Vec3::new(0.01, 0.0, 0.0);
    let line_at = |world: &mut World, angle: f64| {
        let direction = Vec3::new(cos(angle), sin(angle), 0.0);
        let half = 0.5;
        let (from, to) = (
            world.add_vertex(crossing - direction * half, None, None),
            world.add_vertex(crossing + direction * half, None, None),
        );
        world.add_edge(
            Curve::Line(Line::new(crossing - direction * half, direction)),
            0.0,
            2.0 * half,
            Some(from),
            Some(to),
            None,
            None,
        )
    };
    let (flat, steeper, square) = (
        line_at(&mut world, 1e-3),
        line_at(&mut world, 1e-2),
        line_at(&mut world, FRAC_PI_2),
    );
    let tol = 2.0 * LINEAR_RESOLUTION;
    let x = world.edge(along_x);
    for (other, at_end) in [(flat, true), (steeper, false), (square, false)] {
        let o = world.edge(other);
        assert_eq!(crossing_at_end(x, o, (0.01, 0.5), crossing, tol), at_end, "{other:?}");
        let points = x.intersect_edge(o).expect("lines").points;
        assert_eq!(points.len(), usize::from(!at_end), "{other:?}");
        if let [p] = &points[..] {
            assert_eq!(p.contact, Contact::Transversal);
            assert!(p.position.dist(crossing) < 1e-12, "{p:?}");
        }
    }
    assert!(
        world.vertex(origin).on_edge(world.edge(flat)).is_some(),
        "the vertex lies on the flat line, which the question of the vertex answers"
    );
    // Two lines at a right angle that end at a vertex 5 · 10⁻⁴ off each, with a tolerance of 6 · 10⁻⁴: each runs
    // 5 · 10⁻⁴ past the other and they cross at the corner (0, 0), √2 · 5 · 10⁻⁴ ≈ 7.1 · 10⁻⁴ from the vertex, beyond
    // its tolerance and that of the other line. The ends of the two lie 7.1 · 10⁻⁴ apart, within twice the tolerance
    // of the vertex: the width of the meeting there is 2 · 10⁻⁵ + 1.2 · 10⁻³, and so is the zone of a crossing at a
    // right angle. The crossing is the vertex's.
    let off = 5e-4;
    let corner = world.add_vertex(Vec3::new(-off, -off, 0.0), Some(1.2 * off), None);
    let (x_far, y_far) = (
        world.add_vertex(Vec3::X, None, None),
        world.add_vertex(Vec3::Y, None, None),
    );
    let past_x = world.add_edge(
        Curve::Line(Line::new(Vec3::new(-off, 0.0, 0.0), Vec3::X)),
        0.0,
        1.0 + off,
        Some(corner),
        Some(x_far),
        None,
        None,
    );
    let past_y = world.add_edge(
        Curve::Line(Line::new(Vec3::new(0.0, -off, 0.0), Vec3::Y)),
        0.0,
        1.0 + off,
        Some(corner),
        Some(y_far),
        None,
        None,
    );
    let at_its_tolerance = world.add_vertex(Vec3::new(-off, -off, 0.0), Some(off), None);
    let short_x = world.add_edge(
        Curve::Line(Line::new(Vec3::new(-off, 0.0, 0.0), Vec3::X)),
        0.0,
        1.0 + off,
        Some(at_its_tolerance),
        Some(x_far),
        None,
        None,
    );
    let (a, b) = (world.edge(past_x), world.edge(past_y));
    assert!(crossing_at_end(a, b, (off, off), Vec3::ZERO, tol));
    assert_eq!(a.intersect_edge(b).expect("lines").points, vec![]);
    // The cones of the two lines bound the meetings to 5 · 10⁻⁴ + (2 · 10⁻⁶ + 7.1 · 10⁻⁴) ≈ 1.21 · 10⁻³ from the
    // vertex, beyond the zone: they do not decide what the intersection finds.
    assert!(!a.crosses_only_at_shared_vertex(b));
    // With a tolerance of 5 · 10⁻⁴ the zone, 2 · 10⁻⁵ + 10⁻³, still holds the corner; a crossing 2 · 10⁻³ along the
    // line from it does not.
    let s = world.edge(short_x);
    assert!(crossing_at_end(s, b, (off, off), Vec3::ZERO, tol));
    assert!(!crossing_at_end(
        s,
        b,
        (off + 2e-3, off),
        Vec3::new(2e-3, 0.0, 0.0),
        tol
    ));
}

#[test]
fn the_cones_at_a_shared_vertex_decide_only_pairs_whose_crossings_the_intersection_leaves_to_the_vertex() {
    // Edges that leave the vertex at the origin, of the default tolerances: the width of the meeting there is
    // 4 · 10⁻⁶, twice the tolerance of the meeting of two edges, so the cones decide where the sine of their least angle
    // is at least half that of the angle between them nearest π/2.
    let mut world = World::new();
    let origin = world.add_vertex(Vec3::ZERO, None, None);
    let edge_to = |world: &mut World, curve: Curve| {
        let end = world.add_vertex(curve.eval(1.0), None, None);
        world.add_edge(curve, 0.0, 1.0, Some(origin), Some(end), None, None)
    };
    let line = |angle: f64| Curve::Line(Line::new(Vec3::ZERO, Vec3::new(cos(angle), sin(angle), 0.0)));
    let bezier = |points: [(f64, f64); 4]| {
        let points = points.map(|(x, y)| Vec3::new(x, y, 0.0)).to_vec();
        Curve::Nurbs(Arc::new(NurbsCurve::bezier(points).expect("regular")))
    };
    let x = edge_to(&mut world, line(0.0));
    let square = edge_to(&mut world, line(FRAC_PI_2));
    let slant = edge_to(&mut world, line(FRAC_PI_2 / 3.0));
    let flat = edge_to(&mut world, line(1e-3));
    // Leaves at 59° and turns to 37°: a cone of about 12° about 48°.
    let bow = edge_to(&mut world, bezier([(0.0, 0.0), (0.3, 0.5), (0.6, 0.9), (1.0, 1.2)]));
    // Leaves along y, turns along x and back down across the x axis: its hull is wider than π/2.
    let hook = edge_to(&mut world, bezier([(0.0, 0.0), (0.0, 1.0), (1.0, 1.0), (0.5, -1.0)]));
    // Both ends shared with the line along x.
    let x_end = world.edge(x).end().expect("open").id();
    let arc = world.add_edge(
        bezier([(0.0, 0.0), (0.3, 0.3), (0.7, 0.3), (1.0, 0.0)]),
        0.0,
        1.0,
        Some(origin),
        Some(x_end),
        None,
        None,
    );
    let transversal = |a: EdgeId, b: EdgeId| {
        let points = world.edge(a).intersect_edge(world.edge(b)).expect("decided").points;
        points.iter().filter(|p| p.contact == Contact::Transversal).count()
    };
    // The pairs the cones decide: at a right angle, at 30°, at 10⁻³ rad, a line and a curve; and the pairs they do
    // not: a curve whose cone comes within 7° of a line at 30°, a curve that turns back across the line along x, two
    // edges with both vertices in common.
    for (a, b, decided, crossings) in [
        (x, square, true, 0),
        (x, slant, true, 0),
        (x, flat, true, 0),
        (x, bow, true, 0),
        (slant, bow, false, 0),
        (x, hook, false, 1),
        (x, arc, false, 0),
    ] {
        let (ea, eb) = (world.edge(a), world.edge(b));
        assert_eq!(ea.crosses_only_at_shared_vertex(eb), decided, "{a:?} {b:?}");
        assert_eq!(eb.crosses_only_at_shared_vertex(ea), decided, "{b:?} {a:?}");
        // The general case: where the cones decide, the intersection keeps no crossing either.
        assert_eq!(transversal(a, b), crossings, "{a:?} {b:?}");
        assert_eq!(transversal(b, a), crossings, "{b:?} {a:?}");
    }
}

#[test]
fn a_face_plan_classifies_a_periodic_band_in_either_loop_order() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let face = world.body(body).faces().next().expect("the mantle");
    let mut loops: Vec<LoopSpec> = face
        .loops()
        .map(|l| LoopSpec {
            lanes: l.lanes().map(|l| l.spec()).collect(),
        })
        .collect();
    for facing in [Facing::Outward, Facing::Inward] {
        if facing == Facing::Inward {
            for l in &mut loops {
                for lane in &mut l.lanes {
                    lane.direction = lane.direction.reversed();
                }
            }
        }
        for _ in 0..2 {
            let plan = pm_oriented_geometry::PlannedFace::new(&world, face.surface(), facing, &loops);
            for turns in -3..=3 {
                for height in [-1.0, 0.5, 1.0, 3.0] {
                    let uv = Vec2::new(0.7 + f64::from(turns) * TAU, height);
                    assert_eq!(plan.try_classify(uv), Some(face.classify(uv)), "{facing:?} at {uv:?}");
                }
                assert!(matches!(
                    plan.try_classify(Vec2::new(0.7 + f64::from(turns) * TAU, 2.0)),
                    Some(Containment::Boundary(..))
                ));
            }
            loops.reverse();
        }
    }
    let untrimmed = pm_oriented_geometry::PlannedFace::new(&world, face.surface(), Facing::Outward, &[]);
    assert_eq!(
        untrimmed.try_classify(Vec2::new(50.0, 100.0)),
        Some(Containment::Inside)
    );
}

/// An L in z = 0: the unit square at the origin with the square [0.5, 1] × [0.5, 1] cut away, and a hole about
/// (0.25, 0.25) of side 0.1.
fn l_with_a_hole(world: &mut World) -> FaceId {
    polygon_sheet(
        world,
        &[
            &[(0.0, 0.0), (1.0, 0.0), (1.0, 0.5), (0.5, 0.5), (0.5, 1.0), (0.0, 1.0)],
            &[(0.2, 0.2), (0.2, 0.3), (0.3, 0.3), (0.3, 0.2)],
        ],
    )
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Box2 {
    Box2::new(Vec2::new(x0, y0), Vec2::new(x1, y1))
}

#[test]
fn a_rectangle_lies_beside_a_face_where_no_loop_meets_it_and_it_lies_outside() {
    let mut world = World::new();
    let l = l_with_a_hole(&mut world);
    let face = world.face(l);
    let tol = LINEAR_RESOLUTION;
    // In the notch of the L, in the hole, and beyond the face: beside it.
    assert!(face.lies_beside(rect(0.6, 0.6, 0.9, 0.9), tol));
    assert!(face.lies_beside(rect(0.22, 0.22, 0.28, 0.28), tol));
    assert!(face.lies_beside(rect(2.0, 2.0, 3.0, 3.0), tol));
    // A line in the notch is a rectangle too.
    assert!(face.lies_beside(rect(0.6, 0.7, 0.9, 0.7), tol));
    // Inside the face, across a lane, holding the hole, holding the face: not beside it.
    assert!(!face.lies_beside(rect(0.05, 0.6, 0.4, 0.9), tol));
    assert!(!face.lies_beside(rect(0.4, 0.6, 0.6, 0.9), tol));
    assert!(!face.lies_beside(rect(0.1, 0.1, 0.4, 0.4), tol));
    assert!(!face.lies_beside(rect(-1.0, -1.0, 2.0, 2.0), tol));
    // Within the tolerance of a lane: grown by it, the rectangle meets the lane.
    let near = 0.5 + 0.5 * tol;
    assert!(!face.lies_beside(rect(near, 0.6, 0.9, 0.9), tol));
    assert!(face.lies_beside(rect(near + 4.0 * tol, 0.6, 0.9, 0.9), tol));
}

#[test]
fn an_undecided_region_falls_away_beside_a_face_unless_a_branch_in_use_ends_at_it() {
    let mut world = World::new();
    let l = l_with_a_hole(&mut world);
    let face = world.face(l);
    let tol = LINEAR_RESOLUTION;
    let region = |uv_a: Box2| UncertainRegion {
        uv_a,
        uv_b: rect(0.0, 0.0, 1.0, 1.0),
        space: Box3::new(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0)),
        reason: UncertainReason::PairLimit,
    };
    let point = |position: Vec3, kind: PointKind| IntersectionPoint {
        position,
        uv_a: position.xy(),
        uv_b: Vec2::ZERO,
        kind,
        hint: None,
    };
    let line = Line2::new(Vec2::new(0.0, 0.7), Vec2::new(1.0, 0.0));
    // A branch along y = 0.7 from inside the L into the region in its notch.
    let x = SurfaceIntersection {
        points: vec![
            point(Vec3::new(0.0, 0.7, 0.0), PointKind::Boundary(None)),
            point(Vec3::new(0.6, 0.7, 0.0), PointKind::Uncertain(0)),
        ],
        branches: vec![IntersectionBranch {
            curve: Curve::Line(Line::new(Vec3::new(0.0, 0.7, 0.0), Vec3::X)),
            pcurve_a: PCurve::Line2(line),
            pcurve_b: PCurve::Line2(line),
            t0: 0.0,
            t1: 0.6,
            ends: BranchEnds::Open(0, 1),
            contact: Contact::Transversal,
            deviation: 0.0,
        }],
        regions: Vec::new(),
        uncertain: vec![region(rect(0.6, 0.6, 0.9, 0.9))],
    };
    assert_eq!(settle_uncertain(&x, [Some(face), None], tol, |_| false), Ok(()));
    let at = Vec3::new(0.5, 0.5, 0.5);
    let failed = Err(IntersectionError::NotConverged(at));
    assert_eq!(settle_uncertain(&x, [Some(face), None], tol, |i| i == 0), failed);
    // Beside the face of b only counts against b, and without a face nothing falls away.
    assert_eq!(settle_uncertain(&x, [None, Some(face)], tol, |_| false), failed);
    assert_eq!(settle_uncertain(&x, [None, None], tol, |_| false), failed);
    // A region inside the face does not fall away.
    let inside = SurfaceIntersection {
        uncertain: vec![region(rect(0.05, 0.6, 0.4, 0.9))],
        ..x
    };
    assert_eq!(settle_uncertain(&inside, [Some(face), None], tol, |_| false), failed);
}

#[test]
fn faces_on_shared_surfaces_intersected_in_a_scope_answer_as_outside_it_and_keep_one_answer() {
    // The round of a sheet is a blend surface, a shared definition; the top of the sheet is a plane.
    let mut world = World::new();
    let (contact, _) = top_and_round(&mut world);
    let faces: Vec<FaceId> = world.edge(contact).faces().map(|f| f.id()).collect();
    let [a, b] = faces.as_slice() else {
        panic!("the contact curve of the round lies between two faces, got {faces:?}");
    };
    let hints = Hints::default();
    let outside = world.face(*a).intersect(world.face(*b), &hints);
    assert!(world.scope().is_none());
    world.begin_scope(None);
    let kept = || {
        world
            .scope()
            .map_or(0, |scope| scope.slot::<IntersectionAnswers>().kept())
    };
    let first = world.face(*a).intersect(world.face(*b), &hints);
    let again = world.face(*a).intersect(world.face(*b), &hints);
    assert_eq!((&first, &again), (&outside, &outside));
    assert_eq!(kept(), 1, "the surfaces were asked once");
    world.end_scope();
    assert!(world.scope().is_none());
}

#[test]
fn an_edge_meets_a_surface_in_a_scope_and_in_the_one_after_it_as_outside() {
    // The contact curve of a round lies on the round and pierces a plane across it.
    let mut world = World::new();
    let (contact, _) = top_and_round(&mut world);
    let across = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame")));
    let round = world.edge(contact).faces().find(|f| !f.surface().is_analytic());
    let round = round.expect("the round is a blend");
    let surfaces = [
        (across, rect(-10.0, -10.0, 10.0, 10.0)),
        (round.surface().clone(), round.uv_box()),
    ];
    let ask = |world: &World| {
        surfaces.each_ref().map(|(surface, uv)| {
            let edge = world.edge(contact);
            edge.intersect_surface(surface, edge.t0(), edge.t1(), *uv, edge.tolerance())
        })
    };
    let outside = ask(&world);
    assert!(outside.iter().all(Result::is_ok), "{outside:?}");
    world.begin_scope(None);
    assert_eq!((ask(&world), ask(&world)), (outside.clone(), outside.clone()));
    let ended = world.end_scope();
    world.begin_scope(ended.as_deref());
    assert_eq!(ask(&world), outside);
}

/// Checks that `found` is the contact curve of the round of [`top_and_round`] with its top over [lo, hi]: the circle
/// of radius 4 at the height 3, with the curve on the top (the first lane of the edge) and that on the round, the
/// surface the curve in space lies on.
fn check_contact_with_the_top(found: &pm_geometry::CurveContinuation, (lo, hi): (f64, f64)) {
    let top = Plane::new(Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"));
    let Curve::Surface(on) = &found.curve else {
        panic!("a contact curve is a curve on its blend");
    };
    let close = 2.0 * FIT_ACCURACY;
    for k in 0..=8 {
        let u = part_bound(lo, hi, 8, k);
        let exact = on_top(4.0, u);
        assert!(found.curve.eval(u).dist(exact) < close, "the curve at {u}");
        let p = found.pcurves[0].eval(u);
        assert!(top.eval(p.x, p.y).dist(exact) < close, "on the top at {u}");
        let q = found.pcurves[1].eval(u);
        assert!(on.surface().eval(q.x, q.y).dist(exact) < close, "on the round at {u}");
    }
}

#[test]
fn an_edge_on_the_contact_curve_of_a_blend_is_continued_by_the_blend() {
    // The data of the contact curve end with the range it was fitted over. Beyond either end the edge between the
    // top and the round is extended along the circle the round touches the top in, with the curves of both lanes; at
    // both ends, from the curves it got at the first. The rim of the round on its other contact curve borders one
    // face only: nothing continues it.
    let mut world = World::new();
    let (contact, low) = top_and_round(&mut world);
    assert!(world.edge(low).continuation().is_none());
    let e = world.edge(contact);
    let continuation = e.continuation().expect("the contact curve of the round with the top");
    let (u0, u1) = ROUND_RANGE;
    let ahead = e
        .extended_beyond(continuation.as_ref(), 1, u1 + 0.5, None)
        .expect("the round goes on");
    assert_eq!((ahead.end, ahead.reach), (1, u1 + 0.5));
    check_contact_with_the_top(&ahead.joined, (u0, u1 + 0.5));
    let before = e
        .extended_beyond(continuation.as_ref(), 0, u0 - 0.5, None)
        .expect("the round goes on");
    check_contact_with_the_top(&before.joined, (u0 - 0.5, u1));
    let both = e
        .extended_beyond(continuation.as_ref(), 0, u0 - 0.5, Some(&ahead.joined))
        .expect("the round goes on");
    check_contact_with_the_top(&both.joined, (u0 - 0.5, u1 + 0.5));
}

#[test]
fn the_contact_of_an_edge_at_the_end_of_its_data_is_that_of_its_continuation() {
    // The upright plane that touches the circle of the contact curve at its end. The data of the edge end there; the
    // contact curve goes on around its circle and stays on one side of the plane, so the edge touches the plane at
    // its end, as the circle does. Against the line in that plane through the point, along the top, likewise.
    let mut world = World::new();
    let (contact, _) = top_and_round(&mut world);
    let e = world.edge(contact);
    let (_, u1) = ROUND_RANGE;
    let end = on_top(4.0, u1);
    let outwards = Vec3::new(cos(u1), sin(u1), 0.0);
    let touching = Surface::Plane(Plane::new(Frame::new(end, outwards, Vec3::Z).expect("a frame")));
    let around = Box2::new(Vec2::new(-10.0, -10.0), Vec2::new(10.0, 10.0));
    let tol = e.tolerance() + LINEAR_RESOLUTION;
    let x = e
        .intersect_surface(&touching, e.t0(), e.t1(), around, tol)
        .expect("converges");
    assert!(x.sections.is_empty());
    assert_eq!(x.points.len(), 1, "{:?}", x.points);
    assert!(x.points[0].position.coincides(end, tol));
    assert_eq!(x.points[0].contact, Contact::Tangential);
    let tangent = Curve::Line(Line::new(end, Vec3::Z.cross(outwards)));
    let y = e
        .curve()
        .intersect_curve_knowing(
            &tangent,
            (e.t0(), e.t1()),
            (-1.0, 1.0),
            tol,
            [&|| e.continuation(), &|| None],
            &[],
        )
        .expect("converges");
    assert_eq!(y.points.len(), 1, "{:?}", y.points);
    assert_eq!(y.points[0].contact, Contact::Tangential);
}

/// The curves in which the face `face` of `world` meets the plane through `origin` with the normal `normal`.
fn section_with(world: &World, face: FaceId, origin: Vec3, normal: Vec3) -> Vec<crate::FaceSection> {
    let frame = Frame::new(origin, normal, Vec3::X).or_else(|| Frame::new(origin, normal, Vec3::Y));
    world
        .face(face)
        .section(&Plane::new(frame.expect("not parallel")))
        .expect("the intersection converges")
}

/// The face of `body` on a surface for which `of` holds, the first of them by ID.
fn face_on(world: &World, body: BodyId, of: impl Fn(&Surface) -> bool) -> FaceId {
    let mut faces: Vec<FaceId> = world
        .body(body)
        .faces()
        .filter(|f| of(f.surface()))
        .map(|f| f.id())
        .collect();
    faces.sort_unstable();
    faces[0]
}

#[test]
fn a_plane_across_a_planar_face_cuts_it_in_the_segment_it_covers() {
    let mut world = World::new();
    let cube = unit(&mut world);
    let top = box_face(&world, cube, 1);
    // x = 1/2 across the top (z = 1): the segment from (1/2, 0, 1) to (1/2, 1, 1), once.
    let pieces = section_with(&world, top, Vec3::new(0.5, 0.0, 0.0), Vec3::X);
    let [piece] = &pieces[..] else {
        panic!("one segment: {pieces:?}")
    };
    assert!(!piece.closed);
    let (a, b) = (piece.curve.eval(piece.t0), piece.curve.eval(piece.t1));
    let (low, high) = if a.y < b.y { (a, b) } else { (b, a) };
    assert!(low.coincides(Vec3::new(0.5, 0.0, 1.0), 1e-9) && high.coincides(Vec3::new(0.5, 1.0, 1.0), 1e-9));
    // A plane that misses the face, one parallel to it above it, and the plane it lies in cut nothing of it.
    assert!(section_with(&world, top, Vec3::new(5.0, 0.0, 0.0), Vec3::X).is_empty());
    assert!(section_with(&world, top, Vec3::new(0.0, 0.0, 0.5), Vec3::Z).is_empty());
    assert!(section_with(&world, top, Vec3::new(0.0, 0.0, 1.0), Vec3::Z).is_empty());
}

#[test]
fn a_plane_across_the_mantle_of_a_cylinder_cuts_it_in_a_circle_two_lines_or_an_ellipse() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = face_on(&world, body, |s| matches!(s, Surface::Cylinder(_)));
    // Across the axis at the height 1: the circle of radius 1, closed.
    let pieces = section_with(&world, mantle, Vec3::new(0.0, 0.0, 1.0), Vec3::Z);
    let [circle] = &pieces[..] else {
        panic!("one circle: {pieces:?}")
    };
    assert!(circle.closed);
    for k in 0..8 {
        let p = circle
            .curve
            .eval(circle.t0 + (circle.t1 - circle.t0) * f64::from(k) / 8.0);
        assert!(
            (p.x * p.x + p.y * p.y - 1.0).abs() < 1e-9 && (p.z - 1.0).abs() < 1e-9,
            "{p:?}"
        );
    }
    // Through the axis: the two generators, from the bottom to the top, one on each side.
    let pieces = section_with(&world, mantle, Vec3::ZERO, Vec3::X);
    assert_eq!(pieces.len(), 2, "{pieces:?}");
    let mut sides: Vec<f64> = pieces
        .iter()
        .map(|piece| {
            let (a, b) = (piece.curve.eval(piece.t0), piece.curve.eval(piece.t1));
            assert!(
                !piece.closed
                    && (a.z - b.z).abs() > 2.0 - 1e-9
                    && a.x.abs() < 1e-9
                    && a.coincides(Vec3::new(0.0, a.y, a.z), 1e-9)
            );
            a.y
        })
        .collect();
    sides.sort_by(f64::total_cmp);
    assert!(
        (sides[0] + 1.0).abs() < 1e-9 && (sides[1] - 1.0).abs() < 1e-9,
        "{sides:?}"
    );
    // Tilted, through (0, 0, 1): an ellipse on the cylinder, in the plane, closed.
    let tilted = Vec3::new(-0.5, 0.0, 1.0).normalized().expect("not zero");
    let pieces = section_with(&world, mantle, Vec3::new(0.0, 0.0, 1.0), tilted);
    let [ellipse] = &pieces[..] else {
        panic!("one ellipse: {pieces:?}")
    };
    assert!(ellipse.closed);
    for k in 0..8 {
        let p = ellipse
            .curve
            .eval(ellipse.t0 + (ellipse.t1 - ellipse.t0) * f64::from(k) / 8.0);
        assert!((p.x * p.x + p.y * p.y - 1.0).abs() < 1e-9, "on the cylinder: {p:?}");
        assert!(
            (p - Vec3::new(0.0, 0.0, 1.0)).dot(tilted).abs() < 1e-9,
            "in the plane: {p:?}"
        );
    }
    // Above the cylinder: nothing.
    assert!(section_with(&world, mantle, Vec3::new(0.0, 0.0, 2.5), Vec3::Z).is_empty());
}

#[test]
fn a_plane_across_a_cap_cuts_it_in_its_chord_and_one_along_its_rim_cuts_nothing_of_the_mantle() {
    let mut world = World::new();
    let body = cylinder(&mut world);
    let cap = face_on(&world, body, |s| matches!(s, Surface::Plane(_)));
    // Through the axis: the diameter of the disc.
    let pieces = section_with(&world, cap, Vec3::ZERO, Vec3::Y);
    let [diameter] = &pieces[..] else {
        panic!("one chord: {pieces:?}")
    };
    let (a, b) = (diameter.curve.eval(diameter.t0), diameter.curve.eval(diameter.t1));
    assert!((a.dist(b) - 2.0).abs() < 1e-9 && a.y.abs() < 1e-9 && b.y.abs() < 1e-9);
    // The plane of the bottom cap, where the mantle ends: the ring is an edge, the mantle is cut in nothing.
    let mantle = face_on(&world, body, |s| matches!(s, Surface::Cylinder(_)));
    assert!(section_with(&world, mantle, Vec3::ZERO, Vec3::Z).is_empty());
}

/// Moves the shell of `other` into `body`, whose topology then does not know that the two may meet.
fn put_into(world: &mut World, body: BodyId, other: BodyId) {
    let shell = world.body(other).shells().next().expect("a body has a shell").id();
    world.move_shell(shell, body);
    world.remove_body(other);
}

/// The contacts of `body` with itself, asked of all of its faces.
fn contacts(world: &World, body: BodyId) -> Vec<SelfContact> {
    let faces: Vec<FaceId> = world.body(body).faces().map(|f| f.id()).collect();
    world.body(body).self_contacts_of(&faces)
}

/// How many of `contacts` are of each kind: two vertices, vertex on edge, vertex in face, two edges, edge in face, two
/// faces, undecided, an edge with itself, a face with itself.
fn kinds(contacts: &[SelfContact]) -> [usize; 9] {
    let mut count = [0; 9];
    for contact in contacts {
        count[match contact {
            SelfContact::Vertices(_) => 0,
            SelfContact::VertexOnEdge(..) => 1,
            SelfContact::VertexInFace(..) => 2,
            SelfContact::Edges(..) => 3,
            SelfContact::EdgeInFace(..) => 4,
            SelfContact::Faces(_) => 5,
            SelfContact::EdgesUndecided(..)
            | SelfContact::EdgeInFaceUndecided(..)
            | SelfContact::FacesUndecided(..)
            | SelfContact::EdgeWithItselfUndecided(..)
            | SelfContact::FaceWithItselfUndecided(..) => 6,
            SelfContact::EdgeWithItself(..) => 7,
            SelfContact::FaceWithItself(..) => 8,
        }] += 1;
    }
    count
}

#[test]
fn a_body_whose_parts_are_joined_or_apart_does_not_meet_itself() {
    let mut world = World::new();
    let body = unit(&mut world);
    assert_eq!(contacts(&world, body), vec![]);
    let round = cylinder_at(&mut world, 5.0, 1.0);
    assert_eq!(contacts(&world, round), vec![]);
    // A second shell a tenth beside the first.
    let beside = cuboid(&mut world, 2, Vec3::new(1.1, 0.0, 0.0), Vec3::new(2.0, 1.0, 1.0));
    put_into(&mut world, body, beside);
    assert_eq!(contacts(&world, body), vec![]);
}

/// The closed cubic over [0, 13] in the plane z = 0 that starts and ends at (-9, 0) and is mirrored at y = 0: a
/// dumbbell whose waist at x = 0 is twice `half_waist` wide, and which crosses itself where that is negative.
fn dumbbell(half_waist: f64) -> Curve {
    let upper = [
        (-9.0, 3.0),
        (-6.0, 4.0),
        (-3.0, 1.0),
        (0.0, -0.5),
        (3.0, 1.0),
        (6.0, 4.0),
        (9.0, 3.0),
    ];
    let end = Vec3::new(-9.0, 0.0, 0.0);
    let mut points = vec![end];
    points.extend(upper.iter().map(|&(x, y)| Vec3::new(x, y + half_waist, 0.0)));
    points.extend(upper.iter().rev().map(|&(x, y)| Vec3::new(x, -y - half_waist, 0.0)));
    points.push(end);
    let mut knots = vec![0.0; 4];
    knots.extend((1..13).map(f64::from));
    knots.extend([13.0; 4]);
    let knots = Arc::new(KnotVector::new(3, knots, false).expect("knots of 13 pieces"));
    let weights = vec![1.0; points.len()];
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(knots, points, weights).expect("a regular curve"),
    ))
}

/// The wall of the height 3 over [`dumbbell`] as a sheet: its lower and its upper edge, each closed at one vertex, and
/// the seam between the two vertices, along which the face is joined to itself. The edges in this order.
fn wall(world: &mut World, half_waist: f64) -> (BodyId, [EdgeId; 3]) {
    let body = world.add_body(BodyKind::Sheet, Name::numbered(None, Token::Body, 1));
    let shell = world.add_shell(body);
    let profile = dumbbell(half_waist);
    let low = profile.eval(0.0);
    let high = low + Vec3::Z * 3.0;
    let raised = profile.transformed(&Transform::from_translation(Vec3::Z * 3.0));
    let (bottom, top) = (world.add_vertex(low, None, None), world.add_vertex(high, None, None));
    let edges = [
        world.add_edge(profile.clone(), 0.0, 13.0, Some(bottom), Some(bottom), None, None),
        world.add_edge(raised, 0.0, 13.0, Some(top), Some(top), None, None),
        world.add_edge(
            Curve::Line(Line::new(low, Vec3::Z)),
            0.0,
            3.0,
            Some(bottom),
            Some(top),
            None,
            None,
        ),
    ];
    let lane = |edge, direction, from: (f64, f64), along: (f64, f64)| LaneSpec {
        edge,
        direction,
        pcurve: PCurve::Line2(Line2::new(Vec2::new(from.0, from.1), Vec2::new(along.0, along.1))),
    };
    let lanes = vec![
        lane(edges[0], Direction::Along, (0.0, 0.0), (1.0, 0.0)),
        lane(edges[2], Direction::Along, (13.0, 0.0), (0.0, 1.0)),
        lane(edges[1], Direction::Against, (0.0, 3.0), (1.0, 0.0)),
        lane(edges[2], Direction::Against, (0.0, 0.0), (0.0, 1.0)),
    ];
    let surface = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
    let name = Name::numbered(None, Token::Face, 2);
    world.add_face(shell, surface, Facing::Outward, name, None, vec![LoopSpec { lanes }]);
    (body, edges)
}

#[test]
fn a_closed_wall_meets_itself_only_where_its_waist_closes() {
    let mut world = World::new();
    // Joined to itself at the seam and closed at its vertices, which is no contact.
    let (apart, _) = wall(&mut world, 0.1);
    assert_eq!(contacts(&world, apart), vec![]);
    // Touching itself at x = 0, and crossing itself.
    for half_waist in [0.0, -0.5] {
        let (body, edges) = wall(&mut world, half_waist);
        let found = contacts(&world, body);
        assert_eq!(kinds(&found), [0, 0, 0, 0, 0, 0, 0, 2, 0], "{found:?}");
        for contact in &found {
            if let SelfContact::EdgeWithItself(edge, at) = contact {
                assert!(edges[..2].contains(edge) && at.y.abs() < 1e-3, "{contact:?}");
            }
        }
    }
}

/// The wall of a tube of the radius `radius` about `spine` over its parameters from 0 to `to`, as a sheet between the
/// circles at its ends, with the frame about the direction `direction`.
fn tube_wall(world: &mut World, spine: Curve, direction: Vec3, to: f64, radius: f64) -> BodyId {
    let body = world.add_body(BodyKind::Sheet, Name::numbered(None, Token::Body, 1));
    let shell = world.add_shell(body);
    let along = spine.derivative(0.0).normalized().expect("a tangent");
    let ring = Frame::new(spine.eval(0.0), along, direction).expect("the direction is not the tangent");
    let circle = Curve::Circle(Circle::new(ring, radius));
    let sweep = SweepSurface::new(circle.clone(), spine, direction, 0.0, Twist::Rate(0.0));
    let loops = [(0.0, Direction::Along), (to, Direction::Against)].map(|(v, direction)| {
        let at_end = circle.transformed(&sweep.motion().transform(v));
        let edge = world.add_edge(at_end, 0.0, TAU, None, None, None, None);
        let pcurve = PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::X));
        LoopSpec {
            lanes: vec![LaneSpec {
                edge,
                direction,
                pcurve,
            }],
        }
    });
    let name = Name::numbered(None, Token::Face, 2);
    let surface = Surface::Sweep(Arc::new(sweep));
    world.add_face(shell, surface, Facing::Outward, name, None, loops.into());
    body
}

#[test]
fn the_wall_of_a_coil_meets_itself_where_its_turns_do() {
    // Three turns of the radius 30 and the pitch 20: the turns of a tube of the radius r are 20 · cos(lead) − 2 r
    // apart, 19.89 − 2 r with the lead atan(20 / (2π · 30)).
    let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let helix = Curve::Surface(Arc::new(SurfaceCurve::helix(&axis, 30.0, 60.0, 3.0, false, 0.0)));
    for (radius, meets) in [(5.0, 0), (9.9, 0), (10.0, 1), (12.0, 1)] {
        let mut world = World::new();
        let body = tube_wall(&mut world, helix.clone(), Vec3::Z, 1.0, radius);
        let found = contacts(&world, body);
        assert_eq!(kinds(&found), [0, 0, 0, 0, 0, 0, 0, 0, meets], "{radius}: {found:?}");
    }
    // Less than a turn has nothing beside it, whatever its radius.
    let mut world = World::new();
    let body = tube_wall(&mut world, helix, Vec3::Z, 0.25, 12.0);
    assert_eq!(contacts(&world, body), vec![]);
}

#[test]
fn an_edge_meets_itself_within_twice_its_tolerance_and_not_at_its_vertex() {
    let mut world = World::new();
    let mut places = |half_waist: f64| {
        let (_, [edge, _, _]) = wall(&mut world, half_waist);
        let met = world.edge(edge).self_crossings().expect("decided");
        met.points.iter().map(|p| p.position).collect::<Vec<Vec3>>()
    };
    assert_eq!(places(0.1), vec![]);
    // The touch lies at a knot of both halves, so that several pieces of the curve may tell it.
    let touch = places(0.0);
    assert!(!touch.is_empty());
    assert!(touch.iter().all(|p| p.dist(Vec3::ZERO) < 0.1), "{touch:?}");
    // The upper half below the lower one between two places.
    assert_eq!(places(-0.5).len(), 2);
}

#[test]
fn a_face_run_through_by_a_bar_is_met_by_the_edges_of_the_bar() {
    // The box (0, 2)³ and the bar (1, 3) × (0.5, 1.5)²: its four long edges pierce the side x = 2, one end of the bar
    // lies in the material, where it meets nothing.
    let mut world = World::new();
    let body = cuboid(&mut world, 1, Vec3::ZERO, Vec3::new(2.0, 2.0, 2.0));
    let bar = cuboid(&mut world, 2, Vec3::new(1.0, 0.5, 0.5), Vec3::new(3.0, 1.5, 1.5));
    let side = box_face(&world, body, 5);
    let far_end = box_face(&world, bar, 5);
    put_into(&mut world, body, bar);
    let found = contacts(&world, body);
    let pierced = found
        .iter()
        .filter(|c| matches!(c, SelfContact::EdgeInFace(_, f, at) if *f == side && (at.x - 2.0).abs() < 1e-9))
        .count();
    assert_eq!(pierced, 4, "{found:?}");
    // The four long faces of the bar cut the side as well; nothing else meets.
    assert_eq!(kinds(&found), [0, 0, 0, 0, 4, 4, 0, 0, 0], "{found:?}");
    // Asked of the end of the bar outside, which nothing meets, there is no contact but those of its edges.
    let of_the_end = world.body(body).self_contacts_of(&[far_end]);
    assert_eq!(of_the_end, vec![]);
}

#[test]
fn a_face_cut_in_a_closed_curve_meets_the_other_face() {
    // The plate at z = 1 cuts the mantle of the cylinder of radius 1 in a circle that no edge ends.
    let mut world = World::new();
    let body = cylinder(&mut world);
    let mantle = face_on(&world, body, |s| matches!(s, Surface::Cylinder(_)));
    let plate = cuboid(&mut world, 2, Vec3::new(-3.0, -3.0, 1.0), Vec3::new(3.0, 3.0, 1.5));
    let sides = [box_face(&world, plate, 0), box_face(&world, plate, 1)];
    put_into(&mut world, body, plate);
    let expected = sides.map(|side| SelfContact::Faces([mantle.min(side), mantle.max(side)]));
    assert_eq!(contacts(&world, body), expected.to_vec());
}

#[test]
fn a_wall_without_thickness_is_met_by_the_edges_and_vertices_on_it() {
    // The cavity (0.5, 1) × (0.25, 0.75)² reaches the side x = 1 of the box: its face there lies in the side.
    let mut world = World::new();
    let body = unit(&mut world);
    let side = box_face(&world, body, 5);
    let cavity = cuboid(&mut world, 2, Vec3::new(0.5, 0.25, 0.25), Vec3::new(1.0, 0.75, 0.75));
    put_into(&mut world, body, cavity);
    let found = contacts(&world, body);
    let vertices = found
        .iter()
        .filter(|c| matches!(c, SelfContact::VertexInFace(_, f) if *f == side))
        .count();
    let edges = found
        .iter()
        .filter(|c| matches!(c, SelfContact::EdgeInFace(_, f, _) if *f == side))
        .count();
    assert_eq!((vertices, edges), (4, 4), "{found:?}");
}

#[test]
fn two_boxes_that_meet_along_an_edge_or_at_a_corner_meet_at_their_vertices() {
    // The second box shares half the edge x = y = 1 of the first: a vertex of each lies on the edge of the other.
    let mut world = World::new();
    let body = unit(&mut world);
    let along = cuboid(&mut world, 2, Vec3::new(1.0, 1.0, 0.5), Vec3::new(2.0, 2.0, 1.5));
    put_into(&mut world, body, along);
    let found = contacts(&world, body);
    assert_eq!(kinds(&found)[1], 2, "{found:?}");
    assert_eq!(kinds(&found)[6], 0, "{found:?}");
    // The third touches the first at the corner (0, 0, 0) alone.
    let mut corner = World::new();
    let body = unit(&mut corner);
    let beyond = cuboid(&mut corner, 2, Vec3::new(-1.0, -1.0, -1.0), Vec3::ZERO);
    put_into(&mut corner, body, beyond);
    let found = contacts(&corner, body);
    assert_eq!(kinds(&found), [1, 0, 0, 0, 0, 0, 0, 0, 0], "{found:?}");
}

#[test]
fn a_loop_through_a_vertex_of_another_loop_crosses_it_and_one_that_only_touches_does_not() {
    // The square (0, 4)² with a triangle whose corner (0, 2) lies on the side x = 0. In the first the triangle goes on
    // to both sides of that side, in the second it stays inside.
    let square: &[(f64, f64)] = &[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)];
    let loops_of = |triangle: &[(f64, f64)]| {
        let mut world = World::new();
        let face = polygon_sheet(&mut world, &[square, triangle]);
        let body = world.face(face).shell().body().id();
        contacts(&world, body)
    };
    let across = loops_of(&[(0.0, 2.0), (-1.0, 1.0), (1.0, 1.0)]);
    assert_eq!(kinds(&across), [0, 1, 0, 0, 0, 0, 0, 0, 0], "{across:?}");
    assert_eq!(loops_of(&[(0.0, 2.0), (1.0, 3.0), (1.0, 1.0)]), vec![]);
}

#[test]
fn edges_that_part_at_a_shared_vertex_leave_their_common_stretch_to_it() {
    // Two circles of radii 1 and 2 that touch at the origin leave it along x and part by t²/4 there: they lie on each
    // other up to t = √(4 · 2 · 10⁻⁵), about 0.009, and nowhere else.
    let mut world = World::new();
    let origin = world.add_vertex(Vec3::ZERO, None, None);
    let mut arc = |radius: f64| {
        let frame = Frame::new(Vec3::new(0.0, radius, 0.0), Vec3::Z, Vec3::new(0.0, -1.0, 0.0)).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, radius));
        let end = world.add_vertex(circle.eval(1.0), None, None);
        world.add_edge(circle, 0.0, 1.0, Some(origin), Some(end), None, None)
    };
    let (small, large) = (arc(1.0), arc(2.0));
    let (small, large) = (world.edge(small), world.edge(large));
    let met = small.intersect_edge(large).expect("two circles");
    assert_eq!(met.points, vec![]);
    for stretch in &met.overlaps {
        assert!(small.leaves_shared_vertex_along(large, stretch), "{stretch:?}");
    }
    let far = CurveOverlap {
        t0: 0.5,
        t1: 0.6,
        s0: 0.25,
        s1: 0.3,
        same_direction: true,
        deviation: 0.0,
    };
    assert!(!small.leaves_shared_vertex_along(large, &far));
}

/// The curve from `from` that runs along the direction `along` for the length 1 and then turns off towards `up`, with
/// its curvature continuous: at the length 2 it is a fifth above the line.
fn turning_off(from: Vec3, along: Vec3, up: Vec3) -> Curve {
    let heights = [[0.0; 6], [0.0, 0.0, 0.0, 0.05, 0.1, 0.2]];
    let mut at = 0.0;
    let pieces = heights.map(|heights| {
        let points = std::array::from_fn(|k| from + along * (at + k as f64 / 5.0) + up * heights[k]);
        at += 1.0;
        points
    });
    let curve = NurbsCurve::from_c2_quintics(&[0.0, 1.0, 2.0], &pieces, None).expect("regular");
    Curve::Nurbs(Arc::new(curve))
}

#[test]
fn a_stretch_over_which_edges_lie_on_each_other_before_they_part_does_not_belong_to_their_vertex() {
    // A line and an edge that lies on it over the length 1 from the vertex they share, then turns off as the cube of
    // the length: its height over the line is u³ / 2 at the length 1 + u, for small u.
    let mut world = World::new();
    let origin = world.add_vertex(Vec3::ZERO, None, None);
    let mut edge = |curve: Curve, t1: f64| {
        let end = world.add_vertex(curve.eval(t1), None, None);
        world.add_edge(curve, 0.0, t1, Some(origin), Some(end), None, None)
    };
    let line = edge(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 3.0);
    let bent = edge(turning_off(Vec3::ZERO, Vec3::X, Vec3::Y), 2.0);
    let (line, bent) = (world.edge(line), world.edge(bent));
    let tol = line.tolerance() + bent.tolerance();
    let parted = 1.0 + pm_numerics::pow(2.0 * tol, 1.0 / 3.0);
    let stretch = CurveOverlap {
        t0: 0.0,
        t1: parted,
        s0: 0.0,
        s1: parted,
        same_direction: true,
        deviation: tol,
    };
    assert!(!line.leaves_shared_vertex_along(bent, &stretch));
    assert!(!bent.leaves_shared_vertex_along(line, &stretch));
}

#[test]
fn beyond_a_shared_vertex_an_edge_meets_a_face_only_where_it_comes_back_to_it() {
    // Edges from the corner (0, 0, 1) of the top of the unit cube, which is a vertex of theirs.
    let mut world = World::new();
    let body = unit(&mut world);
    let top = box_face(&world, body, 1);
    let corner = world
        .face(top)
        .lanes()
        .flat_map(|l| l.edge().vertices())
        .find(|v| v.point() == Vec3::Z)
        .expect("the top has that corner")
        .id();
    let edge_to = |world: &mut World, curve: Curve, t1: f64| {
        let end = world.add_vertex(curve.eval(t1), None, None);
        world.add_edge(curve, 0.0, t1, Some(corner), Some(end), None, None)
    };
    let rising = |z: f64| {
        Curve::Line(Line::new(
            Vec3::Z,
            Vec3::new(1.0, 1.0, z).normalized().expect("not zero"),
        ))
    };
    // One that rises over the top and one a tenth of a thousandth steep, which lies within a tolerance of the top over
    // more than the tolerance: neither comes back.
    for z in [1.0, 1e-4] {
        let leaving = edge_to(&mut world, rising(z), 1.0);
        let met = world
            .edge(leaving)
            .intersect_face_beyond_shared_vertices(&mut EnclosedFace::new(world.face(top)))
            .expect("a line and a plane");
        assert_eq!((met.points.len(), met.sections.len()), (0, 0), "slope {z}");
    }
    // One that leaves along the top and rises over it by its curvature: it stays within the tolerance of the top over
    // much more than what the vertex reaches, which still belongs to the vertex.
    let diagonal = Vec3::new(1.0, 1.0, 0.0).normalized().expect("not zero");
    let above = Frame::new(Vec3::new(0.0, 0.0, 2.0), diagonal.cross(Vec3::Z), -Vec3::Z).expect("not parallel");
    let tangential = edge_to(&mut world, Curve::Circle(Circle::new(above, 1.0)), 1.0);
    let whole = world
        .edge(tangential)
        .intersect_face(world.face(top))
        .expect("a circle and a plane");
    assert!(whole.points.len() + whole.sections.len() <= 1, "{whole:?}");
    let met = world
        .edge(tangential)
        .intersect_face_beyond_shared_vertices(&mut EnclosedFace::new(world.face(top)))
        .expect("a circle and a plane");
    assert_eq!((met.points.len(), met.sections.len()), (0, 0));
    // One that lies in the top over the length 1 before it turns off from it meets the top there.
    let lying = edge_to(&mut world, turning_off(Vec3::Z, diagonal, Vec3::Z), 1.4);
    let met = world
        .edge(lying)
        .intersect_face_beyond_shared_vertices(&mut EnclosedFace::new(world.face(top)))
        .expect("a curve and a plane");
    assert!(!met.sections.is_empty(), "{met:?}");
    // The arc over the diagonal of the top through (0, 0, 1) and (0.5, 0.5, 1) goes on below the second.
    let centre = Vec3::new(0.25, 0.25, 1.0);
    let frame = Frame::new(centre, Vec3::new(-1.0, 1.0, 0.0), Vec3::Z - centre).expect("not parallel");
    let circle = Curve::Circle(Circle::new(frame, (Vec3::Z - centre).length()));
    let over = circle.eval(FRAC_PI_2).z > 1.0;
    assert!(over, "the arc starts upwards");
    let returning = edge_to(&mut world, circle, PI + 0.5);
    let met = world
        .edge(returning)
        .intersect_face_beyond_shared_vertices(&mut EnclosedFace::new(world.face(top)))
        .expect("a circle and a plane");
    assert!(met.points.iter().any(|p| (p.t - PI).abs() < 1e-9), "{met:?}");
    // An edge no longer than what the vertex reaches has nothing beyond it.
    let short = edge_to(&mut world, rising(-1.0), LINEAR_RESOLUTION);
    let met = world
        .edge(short)
        .intersect_face_beyond_shared_vertices(&mut EnclosedFace::new(world.face(top)))
        .expect("nothing is asked");
    assert_eq!((met.points.len(), met.sections.len()), (0, 0));
}

/// The stretches of the straight line from `a` to `b` on the planar face `face`: per stretch its two ends as distances
/// from `a`, whether each is an end of the line and lies on an edge, and whether it runs along an edge.
fn cuts_of_a_line(world: &World, face: FaceId, a: Vec3, b: Vec3) -> Vec<([f64; 2], [Option<usize>; 2], bool)> {
    let line = Curve::Line(Line::new(a, (b - a).normalized().expect("apart")));
    let Surface::Plane(plane) = world.face(face).surface() else {
        panic!("a planar face");
    };
    let length = (b - a).length();
    let pcurve = line.on_plane(plane, 0.0, length).0;
    let face = world.face(face);
    let cuts = face
        .cuts(&line, &pcurve, (0.0, length), RangeEnds::Apart, LINEAR_RESOLUTION)
        .expect("a line and lines");
    for place in cuts.iter().flat_map(|cut| [cut.from, cut.to]) {
        if let Some((lane, t)) = place.on {
            let at = face.lane_at(lane).edge().curve().eval(t);
            assert!(at.dist(line.eval(place.t)) < 1e-9, "the lane passes the place");
        }
    }
    let told = |cut: &crate::FaceCut| ([cut.from.t, cut.to.t], [cut.from.end, cut.to.end], cut.along.is_some());
    cuts.iter().map(told).collect()
}

#[test]
fn a_curve_is_cut_where_it_enters_leaves_and_follows_the_boundary_of_a_face() {
    let mut world = World::new();
    let body = unit(&mut world);
    let top = box_face(&world, body, 1);
    let line =
        |a: (f64, f64), b: (f64, f64)| cuts_of_a_line(&world, top, Vec3::new(a.0, a.1, 1.0), Vec3::new(b.0, b.1, 1.0));
    // From beside the face to beside it.
    let [([from, to], ends, false)] = line((-1.0, 0.5), (3.0, 0.5))[..] else {
        panic!("one stretch");
    };
    assert!((from - 1.0).abs() < 1e-9 && (to - 2.0).abs() < 1e-9);
    assert_eq!(ends, [None, None]);
    // From edge to edge, and between two places inside.
    assert_eq!(line((0.0, 0.5), (1.0, 0.5))[0].1, [Some(0), Some(1)]);
    assert_eq!(
        line((0.25, 0.5), (0.75, 0.5)),
        [([0.0, 0.5], [Some(0), Some(1)], false)]
    );
    // Along an edge, past a corner only, and beside the face.
    let along = line((0.0, 0.0), (1.0, 0.0));
    assert!(along.len() == 1 && along[0].2, "{along:?}");
    assert_eq!(line((-1.0, 1.0), (1.0, -1.0)), []);
    assert_eq!(line((2.0, 0.0), (2.0, 1.0)), []);
}

#[test]
fn a_closed_curve_is_cut_at_its_start_only_where_that_is_a_place_of_it() {
    let mut world = World::new();
    let body = unit(&mut world);
    let top = box_face(&world, body, 1);
    let face = world.face(top);
    let Surface::Plane(plane) = face.surface() else {
        panic!("a planar face");
    };
    // About the middle of the side y = 1, starting inside: half of the circle lies on the face, across its start.
    let frame = Frame::new(Vec3::new(0.5, 1.0, 1.0), Vec3::Z, -Vec3::Y).expect("not parallel");
    let circle = Curve::Circle(Circle::new(frame, 0.25));
    let pcurve = circle.on_plane(plane, 0.0, TAU).0;
    let ranges = |ends: RangeEnds| -> Vec<[f64; 2]> {
        let cuts = face.cuts(&circle, &pcurve, (0.0, TAU), ends, LINEAR_RESOLUTION);
        cuts.expect("a circle and lines")
            .iter()
            .map(|c| [c.from.t, c.to.t])
            .collect()
    };
    let near = |found: &[[f64; 2]], expected: &[[f64; 2]]| {
        found.len() == expected.len()
            && found
                .iter()
                .flatten()
                .zip(expected.iter().flatten())
                .all(|(a, b)| (a - b).abs() < 1e-9)
    };
    let halves = [[0.0, FRAC_PI_2], [TAU - FRAC_PI_2, TAU]];
    assert!(
        near(&ranges(RangeEnds::OnePlace), &halves),
        "{:?}",
        ranges(RangeEnds::OnePlace)
    );
    let whole = [[TAU - FRAC_PI_2, TAU + FRAC_PI_2]];
    assert!(
        near(&ranges(RangeEnds::NoPlace), &whole),
        "{:?}",
        ranges(RangeEnds::NoPlace)
    );
    // Within the face it meets the boundary nowhere: one stretch over its range.
    let frame = Frame::new(Vec3::new(0.5, 0.5, 1.0), Vec3::Z, Vec3::X).expect("not parallel");
    let circle = Curve::Circle(Circle::new(frame, 0.25));
    let pcurve = circle.on_plane(plane, 0.0, TAU).0;
    let cuts = face.cuts(&circle, &pcurve, (0.0, TAU), RangeEnds::NoPlace, LINEAR_RESOLUTION);
    let [cut] = cuts.expect("a circle and lines")[..] else {
        panic!("one stretch");
    };
    assert_eq!((cut.from.t, cut.to.t, cut.from.on, cut.to.on), (0.0, TAU, None, None));
}

#[test]
fn a_face_cut_open_along_one_ring_only_holds_every_place_beside_the_ring() {
    // The mantle of a torus whose boundary is one ring from both sides, along either parameter: the rest of the
    // boundary cannot serve a path to the place, whose start lies on both lanes of the ring.
    let (major, minor, at) = (6.0, 2.0, FRAC_PI_2);
    let surface = Surface::Torus(Torus::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        major,
        minor,
    ));
    for held in ParameterAxis::ALL {
        let along = held.other();
        let mut world = World::new();
        let body = world.add_body(BodyKind::Sheet, name(1));
        let shell = world.add_shell(body);
        let curve = surface.parameter_line(along, at).expect("a circle");
        let ring = world.add_edge(curve, 0.0, TAU, None, None, None, None);
        // Every loop begins in the first turn of the surface, so that the lane against the ring runs in the turn before.
        let side = |direction, turn: f64| {
            let line = along.line_at(at);
            let origin = line.origin() + Vec2::ZERO.with_component(along.index(), turn);
            LoopSpec {
                lanes: vec![LaneSpec {
                    edge: ring,
                    direction,
                    pcurve: PCurve::Line2(Line2::new(origin, line.direction())),
                }],
            }
        };
        let loops = vec![side(Direction::Along, 0.0), side(Direction::Against, -TAU)];
        let face = world.add_face(shell, surface.clone(), Facing::Outward, name(1), None, loops);
        let face = world.face(face);
        for place in [0.0, 1.0, 2.0, PI, 1.5 * PI, 6.0] {
            for turn in [0.0, 1.0, PI, 5.0] {
                let uv = Vec2::ZERO
                    .with_component(held.index(), place)
                    .with_component(along.index(), turn);
                assert_eq!(classify(face, uv), Containment::Inside, "{held:?} at {uv:?}");
            }
        }
        let on = Vec2::ZERO
            .with_component(held.index(), at)
            .with_component(along.index(), 1.0);
        assert!(matches!(classify(face, on), Containment::Boundary(..)));
    }
}
