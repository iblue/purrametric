//! Tests of the continuity across edges on two squares hinged at a shared edge: flat, kinked a little, folded to a
//! corner, and the open edges of one square.

use pm_geometry::{Continuity, Curve, Frame, Line, Line2, PCurve, Plane, Surface};
use pm_naming::{Name, Token};
use pm_numerics::{Vec2, Vec3, cos, sin};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyKind, Direction, EdgeId, Facing, LaneSpec, LoopSpec, World};

use crate::prelude::*;
use crate::{ContinuityStatus, ContinuityTolerances, EdgeKind};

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
    assert_eq!(world.edge(shared).missed_continuity(Continuity::G3, 8), Ok(None));
    let (world, shared, open) = hinge(1e-6);
    let (level, measured) = world
        .edge(shared)
        .missed_continuity(Continuity::G3, 8)
        .expect("measured")
        .expect("missed");
    assert_eq!(level, Continuity::G1);
    assert!((measured - 1e-6).abs() < 1e-12);
    assert!(measured * lever > pm_numerics::LINEAR_RESOLUTION);
    // Judged up to G0 only, nothing is missed; an open edge is never judged.
    assert_eq!(world.edge(shared).missed_continuity(Continuity::G0, 8), Ok(None));
    assert_eq!(world.edge(open).missed_continuity(Continuity::G3, 8), Ok(None));
    // The same measure as the analysis: the angle it reports at its samples.
    let edge = &world.continuity(&[shared], Continuity::G3, &tolerances(), 8)[0];
    assert!((edge.as_ref().expect("measured").samples[4].angle - measured).abs() < 1e-15);
}

#[test]
fn the_mismatch_of_a_joint_is_the_largest_per_level_and_is_judged_as_the_edge_itself() {
    let fold = 1e-3;
    let (world, shared, open) = hinge(fold);
    let joint = world
        .edge(shared)
        .joint_mismatch(8)
        .expect("measured")
        .expect("two faces");
    assert!(joint.gap < 1e-12);
    assert!((joint.of(Continuity::G1) - fold).abs() < 1e-12);
    assert_eq!((joint.curvature, joint.rate), (0.0, 0.0));
    // The box of both squares: 10 to one side, 10·cos to the other, 10 along the edge, 10·sin up.
    let lever = Vec3::new(10.0 + 10.0 * cos(fold), 10.0, 10.0 * sin(fold)).length();
    assert!((joint.lever - lever).abs() < 1e-9, "{joint:?}");
    let tol = world.edge(shared).tolerance();
    assert_eq!(joint.missed(Continuity::G0, tol), None);
    assert_eq!(
        joint.missed(Continuity::G3, tol),
        world
            .edge(shared)
            .missed_continuity(Continuity::G3, 8)
            .expect("measured")
    );
    // An edge of one face has nothing to continue.
    assert!(world.edge(open).joint_mismatch(8).expect("measured").is_none());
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
        assert!(matches!(
            joint.missed(Continuity::G1, pm_numerics::LINEAR_RESOLUTION),
            Some((Continuity::G1, _))
        ));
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
