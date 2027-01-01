//! Tests of the continuity across edges on two squares hinged at a shared edge: flat, kinked a little, folded to a
//! corner, and the open edges of one square, and on two curved sheets that meet at the ends of their surfaces.

use std::sync::Arc;

use pm_geometry::{
    Continuity, ContinuityTolerances, Curve, Frame, KnotVector, Line, Line2, Nurbs, NurbsSurface, PCurve, PCurveEval,
    Plane, Surface, SurfaceEval,
};
use pm_naming::{Name, Token};
use pm_numerics::{Vec2, Vec3, cos, sin};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyKind, Direction, EdgeId, Facing, LaneSpec, LoopSpec, World};

use crate::prelude::*;
use crate::{ContinuityStatus, EdgeKind, MissedOrder};

fn name(n: u32) -> Name {
    Name::numbered(None, Token::Extrude, n)
}

/// The usual tolerances: 0.01 mm, 0.1°, 5 %, 10 %.
fn tolerances() -> ContinuityTolerances {
    ContinuityTolerances {
        gap: 0.01,
        angle: 0.1_f64.to_radians(),
        curvature: 0.05,
        rate: 0.1,
    }
}

/// Two squares of side 10 in one sheet sharing the edge from (0, 0, 0) to (0, 10, 0): one in z = 0 towards +x, the
/// other turned about the y axis by `fold` from z = 0 towards −x (0 for a flat sheet). Returns the world, the shared
/// edge and an open edge of the first square.
fn hinge(fold: f64) -> (World, EdgeId, EdgeId) {
    let mut world = World::new();
    let body = world.add_body(BodyKind::Sheet, name(1));
    let shell = world.add_shell(body);
    let across = Vec3::new(-cos(fold), 0.0, sin(fold));
    let corners = [
        Vec3::ZERO,
        Vec3::new(0.0, 10.0, 0.0),
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 10.0, 0.0),
        across * 10.0,
        across * 10.0 + Vec3::new(0.0, 10.0, 0.0),
    ];
    let v: Vec<_> = corners.iter().map(|&p| world.add_vertex(p, None, None)).collect();
    let edge = |world: &mut World, i: usize, j: usize| {
        let (a, b) = (corners[i], corners[j]);
        let d = (b - a) * 0.1;
        world.add_edge(
            Curve::Line(Line::new(a, d)),
            0.0,
            10.0,
            Some(v[i]),
            Some(v[j]),
            None,
            None,
        )
    };
    let shared = edge(&mut world, 0, 1);
    let first = [edge(&mut world, 0, 2), edge(&mut world, 2, 3), edge(&mut world, 1, 3)];
    let second = [edge(&mut world, 0, 4), edge(&mut world, 4, 5), edge(&mut world, 1, 5)];
    // A face on the plane of `frame` bounded by the loop of (edge, direction), each lane on the plane.
    let face = |world: &mut World, frame: Frame, lanes: &[(EdgeId, Direction)], n: u32| {
        let lanes = lanes
            .iter()
            .map(|&(edge, direction)| {
                let e = world.edge(edge);
                let (a, b) = (e.point(e.t0()), e.point(e.t1()));
                let (ua, ub) = (frame.local(a), frame.local(b));
                let d = (ub - ua) * 0.1;
                LaneSpec {
                    edge,
                    direction,
                    pcurve: PCurve::Line2(Line2::new(Vec2::new(ua.x, ua.y), Vec2::new(d.x, d.y))),
                }
            })
            .collect();
        let plane = Surface::Plane(Plane::new(frame));
        world.add_face(shell, plane, Facing::Outward, name(n), None, vec![LoopSpec { lanes }]);
    };
    use Direction::{Against, Along};
    let flat = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    // Counterclockwise about +z: (0,0) → (10,0) → (10,10) → (0,10) → back along the shared edge.
    face(
        &mut world,
        flat,
        &[
            (first[0], Along),
            (first[1], Along),
            (first[2], Against),
            (shared, Against),
        ],
        2,
    );
    // The second square: its normal is the turned +z, so that both normals agree for the flat sheet.
    let normal = Vec3::Y.cross(across);
    let turned = Frame::new(Vec3::ZERO, normal, across).expect("not parallel");
    face(
        &mut world,
        turned,
        &[
            (shared, Along),
            (second[2], Along),
            (second[1], Against),
            (second[0], Against),
        ],
        3,
    );
    (world, shared, first[1])
}

#[test]
fn a_flat_sheet_joins_continuously_at_every_level() {
    let (world, shared, _) = hinge(0.0);
    let result = world.continuity(&[shared], Continuity::G3, &tolerances(), 8);
    let edge = result[0].as_ref().expect("measured");
    assert_eq!(edge.kind, EdgeKind::Judged);
    assert_eq!(edge.status, Some(ContinuityStatus::Ok));
    assert_eq!(edge.samples.len(), 9);
    assert!((edge.length - 10.0).abs() < 1e-12);
    assert!((edge.samples[8].along - 10.0).abs() < 1e-9);
    for sample in &edge.samples {
        assert!(sample.gap < 1e-12 && sample.angle < 1e-12, "{sample:?}");
        assert_eq!(sample.g2, Some(0.0));
        assert_eq!(sample.status, Some(ContinuityStatus::Ok));
    }
    assert!(world.edge(shared).joins_near_smoothly());
}

#[test]
fn a_slight_kink_warns_or_fails_at_g1_by_its_angle() {
    // 0.2° is twice the tolerance: a warning; 1° is ten times: a failure. G0 holds either way.
    for (fold, status) in [(0.2_f64, ContinuityStatus::Warn), (1.0, ContinuityStatus::Fail)] {
        let (world, shared, _) = hinge(fold.to_radians());
        let result = world.continuity(&[shared], Continuity::G2, &tolerances(), 4);
        let edge = result[0].as_ref().expect("measured");
        assert_eq!(edge.kind, EdgeKind::Judged);
        assert_eq!(edge.status, Some(status));
        let worst = edge.worst.expect("judged");
        assert_eq!(worst.level, Continuity::G1);
        assert!((worst.value - fold.to_radians()).abs() < 1e-9);
        assert!((edge.max[1].expect("G0 holds") - fold.to_radians()).abs() < 1e-9);
        assert!(edge.max[0].expect("a gap") < 1e-12);
        // Judged only up to G0, the kink passes.
        let lenient = world.continuity(&[shared], Continuity::G0, &tolerances(), 4);
        assert_eq!(
            lenient[0].as_ref().expect("measured").status,
            Some(ContinuityStatus::Ok)
        );
        assert!(world.edge(shared).joins_near_smoothly());
    }
}

#[test]
fn a_fold_is_a_corner_and_a_single_face_leaves_its_edge_open() {
    let (world, shared, open) = hinge(std::f64::consts::FRAC_PI_2);
    let result = world.continuity(&[shared, open], Continuity::G1, &tolerances(), 4);
    let corner = result[0].as_ref().expect("measured");
    assert_eq!(
        (corner.kind, corner.status, corner.worst),
        (EdgeKind::Corner, None, None)
    );
    assert_eq!(corner.samples.len(), 5);
    let edge = result[1].as_ref().expect("measured");
    assert_eq!((edge.kind, edge.status), (EdgeKind::Open, None));
    assert!(edge.samples.is_empty() && edge.faces.len() == 1);
    assert!(!world.edge(shared).joins_near_smoothly() && !world.edge(open).joins_near_smoothly());
}

#[test]
fn an_edge_misses_the_kernels_continuity_where_its_mismatch_over_the_lever_exceeds_the_tolerance() {
    // The lever is the diagonal of two squares of 10 side by side, √500 mm; the tolerance of the edge the linear
    // resolution, 10⁻⁵ mm. A kink of 10⁻⁷ rad makes a gap of 2.2·10⁻⁶ mm over it: within; one of 10⁻⁶ rad, 2.2·10⁻⁵
    // mm: missed at G1.
    let lever = pm_numerics::sqrt(500.0);
    let (world, shared, _) = hinge(1e-7);
    assert_eq!(world.edge(shared).missed_continuity(Continuity::G3, 8), Vec::new());
    let (world, shared, open) = hinge(1e-6);
    // The two squares are flat: they miss the tangency and no higher order.
    let missed = world.edge(shared).missed_continuity(Continuity::G3, 8);
    let [
        MissedOrder {
            order,
            mismatch: measured,
            gap,
            value,
        },
    ] = missed[..]
    else {
        panic!("one order is missed, got {missed:?}");
    };
    assert_eq!((order, value), (Continuity::G1, measured));
    assert!((measured - 1e-6).abs() < 1e-12 && (gap - measured * lever).abs() < 1e-12);
    // Tolerances of an analysis may allow what the rule of the kernel does not.
    let lenient = |angle| ContinuityTolerances { angle, ..tolerances() };
    assert!(missed[0].is_within(&lenient(2e-6)) && !missed[0].is_within(&lenient(5e-7)));
    assert!(measured * lever > pm_numerics::LINEAR_RESOLUTION);
    // The gap is the least tolerance with which the edge would not miss it.
    assert!(missed[0].is_missed_with(gap * 0.999) && !missed[0].is_missed_with(gap));
    // Judged up to G1 or G2 only, the angle is the same.
    for required in [Continuity::G1, Continuity::G2] {
        assert_eq!(world.edge(shared).missed_continuity(required, 8), missed);
    }
    // Judged up to G0 only, nothing is missed; an open edge is never judged.
    assert_eq!(world.edge(shared).missed_continuity(Continuity::G0, 8), Vec::new());
    assert_eq!(world.edge(open).missed_continuity(Continuity::G3, 8), Vec::new());
    // The same measure as the analysis: the angle it reports at its samples.
    let edge = &world.continuity(&[shared], Continuity::G3, &tolerances(), 8)[0];
    assert!((edge.as_ref().expect("measured").samples[4].angle - measured).abs() < 1e-15);
}

#[test]
fn the_mismatch_of_a_joint_is_the_largest_per_level_and_is_judged_as_the_edge_itself() {
    let fold = 1e-3;
    let (world, shared, open) = hinge(fold);
    let joint = world.edge(shared).joint_mismatch(8).expect("two faces");
    assert!(joint.gap < 1e-12);
    assert!((joint.of(Continuity::G1) - fold).abs() < 1e-12);
    assert_eq!((joint.curvature, joint.rate), (0.0, 0.0));
    // The box of both squares: 10 to one side, 10·cos to the other, 10 along the edge, 10·sin up.
    let lever = Vec3::new(10.0 + 10.0 * cos(fold), 10.0, 10.0 * sin(fold)).length();
    assert!((joint.lever - lever).abs() < 1e-9, "{joint:?}");
    let tol = world.edge(shared).tolerance();
    assert_eq!(joint.missed(Continuity::G0, tol), Vec::new());
    assert_eq!(
        joint.missed(Continuity::G3, tol),
        world.edge(shared).missed_continuity(Continuity::G3, 8)
    );
    // The values an analysis judges: the angle as it is, the curvatures relative, none on planes.
    assert_eq!(joint.value(Continuity::G1), joint.angle);
    assert_eq!((joint.value(Continuity::G2), joint.value(Continuity::G3)), (0.0, 0.0));
    // An edge of one face has nothing to continue.
    assert!(world.edge(open).joint_mismatch(8).is_none());
}

#[test]
fn a_joint_between_two_edges_is_measured_between_their_faces_whichever_way_they_face() {
    // The far edges of the two squares, 20 mm apart with the sheet flat: the squares lie on opposite sides of them, and
    // each continues the other across the gap as well as the fold lets it.
    let fold = 1e-3;
    let (world, shared, open) = hinge(fold);
    let near = world.edge(open).lanes().next().expect("one face");
    let far = world
        .edge(shared)
        .lanes()
        .find(|lane| lane.face().id() != near.face().id())
        .map(|lane| lane.next().next())
        .expect("the second square");
    let apart = Vec3::new(10.0 + 10.0 * cos(fold), 0.0, 10.0 * sin(fold)).length();
    for (one, other) in [(near, far), (far, near)] {
        let joint = one.joint_mismatch_to(other, 4);
        assert!((joint.gap - apart).abs() < 1e-9, "{joint:?}");
        assert!((joint.angle - fold).abs() < 1e-12, "{joint:?}");
        assert_eq!((joint.curvature, joint.rate), (0.0, 0.0));
        let missed = joint.missed(Continuity::G1, pm_numerics::LINEAR_RESOLUTION);
        assert_eq!(missed.iter().map(|m| m.order).collect::<Vec<_>>(), [Continuity::G1]);
    }
}

/// Two sheets of one square each, side 10, the first in z = 0 from x = 0 towards −x, the second from x = `gap` towards
/// +x over the length `long` from y = 0, its normal along ±z as `up` says; the edges along the joint.
fn two_sheets(gap: f64, long: f64, up: bool) -> (World, [EdgeId; 2]) {
    let mut world = World::new();
    let joint = [(0.0, -10.0, 10.0, true), (gap, 10.0, long, up)].map(|(from, wide, long, up)| {
        let body = world.add_body(BodyKind::Sheet, name(u32::from(world.bodies().live() > 0) * 10 + 1));
        let shell = world.add_shell(body);
        let corners = [(0.0, 0.0), (0.0, long), (wide, long), (wide, 0.0)].map(|(x, y)| Vec3::new(from + x, y, 0.0));
        let vertices = corners.map(|p| world.add_vertex(p, None, None));
        let edges: Vec<EdgeId> = (0..4)
            .map(|k| {
                let (a, b) = (corners[k], corners[(k + 1) % 4]);
                let length = a.dist(b);
                let line = Curve::Line(Line::new(a, (b - a) * (1.0 / length)));
                world.add_edge(
                    line,
                    0.0,
                    length,
                    Some(vertices[k]),
                    Some(vertices[(k + 1) % 4]),
                    None,
                    None,
                )
            })
            .collect();
        let normal = if up { Vec3::Z } else { -Vec3::Z };
        let frame = Frame::new(Vec3::ZERO, normal, Vec3::X).expect("not parallel");
        // The corners run clockwise about +z for a square towards +x, and the other way about −z.
        let along = (wide < 0.0) == up;
        let lane = |k: usize| {
            let e = world.edge(edges[k]);
            let (ua, ub) = (frame.local(e.point(e.t0())), frame.local(e.point(e.t1())));
            let d = (ub - ua) * (1.0 / e.t1());
            LaneSpec {
                edge: edges[k],
                direction: if along { Direction::Along } else { Direction::Against },
                pcurve: PCurve::Line2(Line2::new(Vec2::new(ua.x, ua.y), Vec2::new(d.x, d.y))),
            }
        };
        let lanes = if along {
            (0..4).map(lane).collect()
        } else {
            (0..4).rev().map(lane).collect()
        };
        let plane = Surface::Plane(Plane::new(frame));
        let face = name(u32::from(from > 0.0) * 10 + 2);
        world.add_face(shell, plane, Facing::Outward, face, None, vec![LoopSpec { lanes }]);
        edges[0]
    });
    (world, joint)
}

/// The bodies of a world.
fn all_bodies(world: &World) -> Vec<pm_topology::BodyId> {
    world.bodies().iter().map(|(id, _)| id).collect()
}

#[test]
fn two_sheets_that_meet_are_judged_between_their_open_edges_whichever_way_they_face() {
    for up in [true, false] {
        // 0.02 mm apart: twice the tolerance of the gap, and far within a hundredth of the edge.
        let (world, [one, other]) = two_sheets(0.02, 10.0, up);
        let joints = world.open_joints(&all_bodies(&world));
        assert_eq!(
            joints
                .iter()
                .map(|j| (j.edge, j.beside, j.near_smooth))
                .collect::<Vec<_>>(),
            [(one, other, true), (other, one, true)]
        );
        for joint in joints {
            let measured = world.continuity_beside(&[joint], Continuity::G3, &tolerances(), 4);
            let edge = measured[0].as_ref().expect("measured");
            assert_eq!((edge.edge, edge.beside), (joint.edge, Some(joint.beside)));
            assert_eq!(
                (edge.kind, edge.status),
                (EdgeKind::Judged, Some(ContinuityStatus::Warn))
            );
            assert_eq!(edge.worst.expect("judged").level, Continuity::G0);
            assert!((edge.max[0].expect("a gap") - 0.02).abs() < 1e-12);
            assert!(edge.samples.iter().all(|s| s.angle < 1e-12), "{edge:?}");
            assert_eq!(edge.faces.len(), 2);
        }
    }
}

#[test]
fn the_shorter_open_edge_lies_along_the_longer_and_one_farther_than_a_hundredth_of_it_along_none() {
    let (world, [one, other]) = two_sheets(0.02, 15.0, true);
    let joints = world.open_joints(&all_bodies(&world));
    assert_eq!(joints.len(), 1);
    assert_eq!((joints[0].edge, joints[0].beside), (one, other));
    // A hundredth of 10 mm is 0.1 mm.
    let (world, _) = two_sheets(0.11, 10.0, true);
    assert!(world.open_joints(&all_bodies(&world)).is_empty());
    // The edges of one face are never joined with each other, and an edge of two faces is not open.
    let (world, ..) = hinge(0.0);
    assert!(world.open_joints(&all_bodies(&world)).is_empty());
}

/// The width of the sheets of [`cubic_sheets`] along x, and how far each reaches from their joint.
const SHEET: [f64; 2] = [20.0, 10.0];

/// How far the curve of the joint of [`cubic_sheets`] wanders to both sides of the end of a surface: within the
/// tolerance of the joint.
const WANDER: f64 = 1e-4;

/// Two faces of the sheet z = y³/500 + y²/100 over x in [0, 20], one over y in [−10, 0], one over y in [0, 10], each
/// on a surface of its own whose knots end at the joint y = 0. The curve of the joint on the first surface wanders
/// forty times to and fro across that end by nearly [`WANDER`], the tolerance of the joint. Returns the world and the
/// joint. Across it both faces have the curvature 1/50 and its rate 3/250 per mm along y.
fn cubic_sheets() -> (World, EdgeId) {
    let [width, depth] = SHEET;
    let point = |x: f64, y: f64| Vec3::new(x, y, y * y * y / 500.0 + y * y / 100.0);
    // The control points of the sheet at x over y in [a, b]: the polar form of its height at the ends.
    let column = |x: f64, a: f64, b: f64| {
        [[a, a, a], [a, a, b], [a, b, b], [b, b, b]]
            .map(|[p, q, r]| {
                let z = p * q * r / 500.0 + (p * q + q * r + r * p) / 300.0;
                Vec3::new(x, (p + q + r) / 3.0, z)
            })
            .to_vec()
    };
    let span = |degree: usize, a: f64, b: f64| {
        let knots = [vec![a; degree + 1], vec![b; degree + 1]].concat();
        Arc::new(KnotVector::new(degree, knots, false).expect("knots"))
    };
    let mut world = World::new();
    let body = world.add_body(BodyKind::Sheet, name(1));
    let shell = world.add_shell(body);
    let corner = |world: &mut World, x: f64, y: f64| (world.add_vertex(point(x, y), Some(WANDER), None), x, y);
    let middle = [corner(&mut world, 0.0, 0.0), corner(&mut world, width, 0.0)];
    let ends = [-depth, depth].map(|y| [corner(&mut world, 0.0, y), corner(&mut world, width, y)]);
    let straight = |world: &mut World, [a, b]: [(pm_topology::VertexId, f64, f64); 2], tol: Option<f64>| {
        let curve = Curve::Line(Line::new(point(a.1, a.2), Vec3::X));
        world.add_edge(curve, 0.0, width, Some(a.0), Some(b.0), tol, None)
    };
    let joint = straight(&mut world, middle, Some(WANDER));
    for (k, (a, b)) in [(-depth, 0.0), (0.0, depth)].into_iter().enumerate() {
        let far = straight(&mut world, ends[k], None);
        let sides = [0, 1].map(|j| {
            let x = middle[j].1;
            let curve = Nurbs::new(span(3, a, b), column(x, a, b), Vec::new()).expect("a curve");
            let (from, to) = if k == 0 {
                (ends[k][j], middle[j])
            } else {
                (middle[j], ends[k][j])
            };
            world.add_edge(
                Curve::Nurbs(Arc::new(curve)),
                a,
                b,
                Some(from.0),
                Some(to.0),
                None,
                None,
            )
        });
        let along = |y: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, y), Vec2::X));
        let across = |x: f64| PCurve::Line2(Line2::new(Vec2::new(x, 0.0), Vec2::Y));
        let wandering = || {
            // Of controls to either side in turn a cubic keeps a third at its knots, at its ends the whole.
            let turns = 80;
            let height = |i: usize| if (2..=turns).contains(&i) { 2.0 } else { 0.5 } * WANDER;
            let breaks = (0..=turns).map(|i| width * i as f64 / turns as f64);
            let knots: Vec<f64> = [0.0; 3].into_iter().chain(breaks).chain([width; 3]).collect();
            let feet = (0..turns + 3)
                .map(|i| {
                    let x = (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3.0;
                    Vec2::new(x, if i % 2 == 0 { height(i) } else { -height(i) })
                })
                .collect();
            let knots = Arc::new(KnotVector::new(3, knots, false).expect("knots"));
            PCurve::Nurbs2(Arc::new(Nurbs::new(knots, feet, Vec::new()).expect("a curve")))
        };
        let lane = |edge: EdgeId, direction: Direction, pcurve: PCurve| LaneSpec {
            edge,
            direction,
            pcurve,
        };
        // Counterclockwise in (x, y): along the edge of the least y, up at x = 20, back, down at x = 0.
        let (low, high) = if k == 0 {
            ((far, along(a)), (joint, wandering()))
        } else {
            ((joint, along(a)), (far, along(b)))
        };
        let lanes = vec![
            lane(low.0, Direction::Along, low.1),
            lane(sides[1], Direction::Along, across(width)),
            lane(high.0, Direction::Against, high.1),
            lane(sides[0], Direction::Against, across(0.0)),
        ];
        let points = [column(0.0, a, b), column(width, a, b)].concat();
        let sheet = NurbsSurface::new(span(1, 0.0, width), span(3, a, b), points, Vec::new()).expect("a sheet");
        let sheet = Surface::Nurbs(Arc::new(sheet));
        world.add_face(
            shell,
            sheet,
            Facing::Outward,
            name(2 + k as u32),
            None,
            vec![LoopSpec { lanes }],
        );
    }
    (world, joint)
}

#[test]
fn an_edge_on_the_end_of_a_surface_is_judged_by_the_derivatives_of_its_faces_not_by_those_beyond() {
    let (world, joint) = cubic_sheets();
    let places = 200;
    let result = world.continuity(&[joint], Continuity::G3, &tolerances(), places);
    let edge = result[0].as_ref().expect("measured");
    assert_eq!(edge.status, Some(ContinuityStatus::Ok), "{:?}", edge.worst);
    for sample in &edge.samples {
        // Stepping into the first face the curvature falls, into the second it rises.
        let [first, second] = sample.rates.expect("regular");
        let rate = 3.0 / 250.0;
        assert!(
            (first + rate).abs() < 1e-6 && (second - rate).abs() < 1e-6,
            "{sample:?}"
        );
    }
    // The curve does wander: beyond the end of the surface its continuation has another third derivative.
    let lane = world.edge(joint).lanes().next().expect("two lanes");
    let thirds = (0..=places).map(|k| {
        let uv = lane.pcurve().eval(SHEET[0] * k as f64 / places as f64);
        lane.face().surface().derivatives(uv.x, uv.y, 3).at(0, 3).z
    });
    let (lo, hi) = thirds.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), d| (lo.min(d), hi.max(d)));
    assert!(
        lo < 0.0 && 0.0 < hi,
        "the third derivative at the places of the curve runs from {lo} to {hi}"
    );
}

#[test]
fn the_sharpest_place_of_a_fold_is_on_it_with_its_angle_and_an_open_edge_has_none() {
    let fold = 0.5;
    let (world, shared, open) = hinge(fold);
    let (at, angle) = world.edge(shared).sharpest_place(4).expect("two faces");
    assert!((angle - fold).abs() < 1e-12);
    // The angle is the same all along: a place of the edge.
    let edge = world.edge(shared);
    assert!((edge.t0()..=edge.t1()).contains(&at), "{at}");
    assert_eq!(world.edge(open).sharpest_place(4), None);
}
