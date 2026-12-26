//! Tests of extending a sheet by faces beside its edges: the linear and the soft section, which agree on a flat face
//! and differ by the curvature across an edge of a curved one; a ring edge and its band; sections up to a plane; the
//! side two new faces share where their sections agree; and the failures.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI, TAU};

use pm_analysis::prelude::*;
use pm_geometry::{CurveEval, Cylinder, Frame, PCurveEval, Plane, Surface, SurfaceEval};
use pm_naming::{Name, Token};
use pm_numerics::{FIT_ACCURACY, LINEAR_RESOLUTION, Vec2, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, CheckScope, Direction, EdgeId, Facing, World};

use crate::boolean_tests::{name_all, tube};
use crate::extend_tests::{arc, area, at, edge_near, polygon};
use crate::prelude::*;
use crate::tests::{segment, sheet};
use crate::{BesideShape, ExtendError, ProfileLoop, ProfileSegment, SectionLength};

/// The rectangle of 20 by 10 in the ground plane, its upper side split at (10, 10) into two edges along one line.
const SPLIT_TOP: [(f64, f64); 5] = [(0.0, 0.0), (20.0, 0.0), (20.0, 10.0), (10.0, 10.0), (0.0, 10.0)];

/// The name of the new face beside an edge: one for all, which the tests compare with.
fn side_name(_: EdgeId) -> Name {
    Name::numbered(None, Token::Side, 1)
}

/// Extends `body` beside the edges nearest to `points`; the new faces, the topology and the full check of the body
/// checked.
fn beside(
    world: &mut World,
    body: BodyId,
    points: &[Vec3],
    shape: BesideShape,
    length: SectionLength,
) -> Result<Vec<pm_topology::FaceId>, ExtendError> {
    let edges: Vec<EdgeId> = points.iter().map(|&p| edge_near(world, body, p)).collect();
    let faces = world.extend_beside(&edges, shape, &length, side_name)?.faces;
    assert_eq!(world.check_topology(CheckScope::Operation), vec![]);
    name_all(world);
    assert_eq!(world.deep_check(Some(body)), vec![], "the full check");
    for (&face, &edge) in faces.iter().zip(&edges) {
        assert_eq!(world.face(face).name(), &side_name(edge));
        assert_eq!(world.face(face).body().id(), body);
        assert!(
            world.edge(edge).lane_in(face).is_some(),
            "the new face lies beside its edge"
        );
    }
    Ok(faces)
}

/// The quarter of a cylinder of radius 20 about z, 30 high, facing away from the axis, as a sheet of one face over the
/// rectangle (0, 0) to (π/2, 30) of its parameters.
fn quarter(world: &mut World) -> BodyId {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let corners = [(0.0, 0.0), (FRAC_PI_2, 0.0), (FRAC_PI_2, 30.0), (0.0, 30.0)].map(|(u, v)| Vec2::new(u, v));
    let named = |token, n| Name::numbered(None, token, n);
    world
        .surface_sheet(
            Surface::Cylinder(Cylinder::new(frame, 20.0)),
            &[corners.to_vec()],
            Facing::Outward,
            named(Token::Face, 1),
            named(Token::Body, 1),
        )
        .expect("corners apart")
}

/// The plane through `origin` with the normal `normal`.
fn plane(origin: Vec3, normal: Vec3) -> Plane {
    let x = if normal.cross(Vec3::X).length() > 0.5 {
        Vec3::X
    } else {
        Vec3::Y
    };
    Plane::new(Frame::new(origin, normal, x).expect("not parallel"))
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

#[test]
fn a_linear_face_runs_straight_on_beside_the_edge() {
    // The upper side of a 20 by 10 rectangle, extended by 5: a new face of 20 by 5 beside it, in the same plane.
    let mut world = World::new();
    let body = polygon(&mut world, &[(0.0, 0.0), (20.0, 0.0), (20.0, 10.0), (0.0, 10.0)]);
    let faces = beside(
        &mut world,
        body,
        &[at(10.0, 10.0)],
        BesideShape::Linear,
        SectionLength::Distance(5.0),
    )
    .expect("a flat face runs on");
    assert_eq!(faces.len(), 1);
    assert!(near(area(&world, body), 300.0), "{}", area(&world, body));
    let far = edge_near(&world, body, at(10.0, 15.0));
    assert!(world.edge(far).middle().coincides(at(10.0, 15.0), 1e-9));
    assert_eq!(world.body(body).faces().count(), 2);
}

#[test]
fn a_soft_face_beside_a_flat_face_is_the_linear_one() {
    // On a plane the curvature across the edge is 0, and the soft section is a straight one of the same length.
    let corners = [(0.0, 0.0), (20.0, 0.0), (20.0, 10.0), (0.0, 10.0)];
    let mut areas = Vec::new();
    for shape in [BesideShape::Linear, BesideShape::Soft] {
        let mut world = World::new();
        let body = polygon(&mut world, &corners);
        beside(&mut world, body, &[at(10.0, 10.0)], shape, SectionLength::Distance(5.0)).expect("runs on");
        areas.push(area(&world, body));
    }
    assert!(near(areas[0], areas[1]), "{areas:?}");
}

#[test]
fn a_soft_face_leaves_a_curved_face_with_its_curvature_across_the_edge() {
    // The straight edge of the quarter cylinder at the angle π/2, extended by 10: the soft section leaves the cylinder
    // tangent to it and with its curvature across the edge, −1/20 for the normal away from the axis; its length is 10
    // over the whole height 30, so the face adds 300. The linear one leaves it tangent and straight.
    for (shape, curvature) in [(BesideShape::Soft, -1.0 / 20.0), (BesideShape::Linear, 0.0)] {
        let mut world = World::new();
        let body = quarter(&mut world);
        let before = area(&world, body);
        let edge_at = Vec3::new(0.0, 20.0, 15.0);
        let faces = beside(&mut world, body, &[edge_at], shape, SectionLength::Distance(10.0)).expect("runs on");
        // The leg of the soft section is found where its length is 10 within the accuracy of the fit: over the height
        // of 30 the area may differ by 30 times that.
        let added = area(&world, body) - before;
        assert!((added - 300.0).abs() < 30.0 * FIT_ACCURACY + 1e-6, "{shape:?}: {added}");
        let face = world.face(faces[0]);
        let edge = edge_near(&world, body, edge_at);
        let lane = world
            .edge(edge)
            .lane_in(faces[0])
            .expect("the new face has a lane on the edge");
        let t = (world.edge(edge).t0() + world.edge(edge).t1()) / 2.0;
        let uv = lane.pcurve().eval(t);
        assert!(
            face.normal(uv).coincides(Vec3::new(0.0, 1.0, 0.0), 1e-9),
            "{:?}",
            face.normal(uv)
        );
        let d = face.surface().derivatives(uv.x, uv.y, 2);
        let across = d.parameters_of(Vec3::new(-1.0, 0.0, 0.0)).expect("regular");
        let forms = d.fundamental_forms().expect("regular");
        let got = face.facing().normal_sign() * forms.normal_curvature(across);
        assert!((got - curvature).abs() < 1e-6, "{shape:?}: {got}");
    }
}

#[test]
fn a_ring_edge_gets_a_band_around() {
    // The upper rim of a tube of radius 10, 20 high: the band beside it adds 2π · 10 · 5, for either shape: across the
    // rim the cylinder is straight.
    for shape in [BesideShape::Linear, BesideShape::Soft] {
        let mut world = World::new();
        let body = tube(&mut world, 1, 10.0, 0.0, 20.0);
        let before = area(&world, body);
        let faces = beside(
            &mut world,
            body,
            &[Vec3::new(10.0, 0.0, 20.0)],
            shape,
            SectionLength::Distance(5.0),
        )
        .expect("the band closes");
        assert_eq!(world.face(faces[0]).loops().count(), 2, "a band has two rims");
        assert!(
            near(area(&world, body) - before, TAU * 50.0),
            "{}",
            area(&world, body) - before
        );
    }
}

/// The rectangle of 20 by 10 in the ground plane without the quarter disc of radius 5 about its corner (0, 10), whose
/// arc begins at the angle `from`.
fn notched(world: &mut World, from: f64) -> BodyId {
    let corners = vec![at(0.0, 0.0), at(20.0, 0.0), at(20.0, 10.0), at(5.0, 10.0), at(0.0, 5.0)];
    let segments = vec![
        segment(corners[0], corners[1], 1),
        segment(corners[1], corners[2], 2),
        segment(corners[2], corners[3], 3),
        ProfileSegment {
            direction: Direction::Against,
            ..arc((0.0, 10.0), 5.0, from, 0.0, 4)
        },
        segment(corners[4], corners[0], 5),
    ];
    sheet(world, &[ProfileLoop { segments, corners }])
}

#[test]
fn a_face_beside_an_arc_runs_towards_its_centre_and_not_up_to_it() {
    // Beside the arc of a notch of radius 5, by 4: the quarter of the ring between the radii 1 and 5. Up to the centre
    // the far edge is a point, beyond it the face folds back.
    for shape in [BesideShape::Linear, BesideShape::Soft] {
        let on_arc = at(5.0 * FRAC_1_SQRT_2, 10.0 - 5.0 * FRAC_1_SQRT_2);
        let mut world = World::new();
        let body = notched(&mut world, -FRAC_PI_2);
        let before = area(&world, body);
        beside(&mut world, body, &[on_arc], shape, SectionLength::Distance(4.0)).expect("short of the centre");
        let added = area(&world, body) - before;
        assert!(near(added, 24.0 * PI / 4.0), "{shape:?}: {added}");
        for distance in [5.0, 7.0] {
            let mut world = World::new();
            let body = notched(&mut world, -FRAC_PI_2);
            let arc = edge_near(&world, body, on_arc);
            let face = world.body(body).faces().next().expect("one face").id();
            assert_eq!(
                world.extend_beside(&[arc], shape, &SectionLength::Distance(distance), side_name),
                Err(ExtendError::CrossesItself(face)),
                "{shape:?} by {distance}"
            );
        }
    }
}

#[test]
fn an_arc_that_begins_a_rounding_before_a_quarter_gets_its_face() {
    // The arc of the notch from 2e-9 before the angle −π/2, a boundary of the spans of its circle, on: the piece of
    // 1e-8 mm there is no span of the fit of the new face.
    let mut world = World::new();
    let body = notched(&mut world, -FRAC_PI_2 - 2e-9);
    let before = area(&world, body);
    let on_arc = at(5.0 * FRAC_1_SQRT_2, 10.0 - 5.0 * FRAC_1_SQRT_2);
    beside(
        &mut world,
        body,
        &[on_arc],
        BesideShape::Linear,
        SectionLength::Distance(1.0),
    )
    .expect("the ring");
    let added = area(&world, body) - before;
    assert!(near(added, 9.0 * PI / 4.0), "{added}");
}

#[test]
fn sections_up_to_a_plane_end_on_it() {
    // The upper arc of the quarter cylinder up to the plane z = 35, and the plane tilted about the x axis, 33 high
    // above y = 20: every far point on the plane.
    for normal in [Vec3::Z, Vec3::new(0.0, 0.1, 1.0).normalized().expect("not zero")] {
        for shape in [BesideShape::Linear, BesideShape::Soft] {
            let mut world = World::new();
            let body = quarter(&mut world);
            let target = plane(Vec3::new(0.0, 0.0, 35.0), normal);
            let edge_at = Vec3::new(14.142, 14.142, 30.0);
            let top = edge_near(&world, body, edge_at);
            let faces = beside(&mut world, body, &[edge_at], shape, SectionLength::UpToPlane(target))
                .expect("reaches the plane");
            let far = world
                .face(faces[0])
                .edges()
                .filter(|e| e.id() != top)
                .max_by(|a, b| a.middle().z.total_cmp(&b.middle().z))
                .expect("a far edge");
            for k in 0..=8 {
                let t = far.t0() + (far.t1() - far.t0()) * f64::from(k) / 8.0;
                assert!(target.holds(far.curve().eval(t), 1e-6), "{shape:?} {normal:?} {k}");
            }
        }
    }
}

#[test]
fn a_plane_a_section_cannot_reach_ahead_fails() {
    // The straight edge leaves the quarter cylinder horizontally: a plane z = 35 lies beside the linear sections, and
    // the plane of the upper arc holds the arc itself.
    let mut world = World::new();
    let body = quarter(&mut world);
    let side = edge_near(&world, body, Vec3::new(0.0, 20.0, 15.0));
    let along = plane(Vec3::new(0.0, 0.0, 35.0), Vec3::Z);
    assert_eq!(
        world.extend_beside(
            &[side],
            BesideShape::Linear,
            &SectionLength::UpToPlane(along),
            side_name
        ),
        Err(ExtendError::TargetNotReached(side))
    );
    let top = edge_near(&world, body, Vec3::new(14.142, 14.142, 30.0));
    let on = plane(Vec3::new(0.0, 0.0, 30.0), Vec3::Z);
    assert_eq!(
        world.extend_beside(&[top], BesideShape::Linear, &SectionLength::UpToPlane(on), side_name),
        Err(ExtendError::TargetNotReached(top))
    );
}

#[test]
fn two_edges_with_one_section_at_their_vertex_share_the_side_there() {
    // The two halves of the upper side of the rectangle, extended together: the faces share the side at (10, 10), and
    // the sheet is the rectangle of 20 by 15, split in three faces.
    let mut world = World::new();
    let body = polygon(&mut world, &SPLIT_TOP);
    let edges_before = world.body(body).edges().count();
    let faces = beside(
        &mut world,
        body,
        &[at(15.0, 10.0), at(5.0, 10.0)],
        BesideShape::Linear,
        SectionLength::Distance(5.0),
    )
    .expect("one side between them");
    assert_eq!(faces.len(), 2);
    assert!(near(area(&world, body), 300.0), "{}", area(&world, body));
    // Three sides and two far edges.
    assert_eq!(world.body(body).edges().count(), edges_before + 5);
    let shared = edge_near(&world, body, at(10.0, 12.5));
    assert_eq!(world.edge(shared).lanes().count(), 2);
}

#[test]
fn a_corner_between_two_new_faces_is_not_built() {
    // The right and the upper side of the rectangle leave their corner (20, 10) along x and along y.
    let mut world = World::new();
    let body = polygon(&mut world, &SPLIT_TOP);
    let edges = [
        edge_near(&world, body, at(20.0, 5.0)),
        edge_near(&world, body, at(15.0, 10.0)),
    ];
    let corner = world
        .edge(edges[0])
        .vertices()
        .find(|v| v.point().coincides(at(20.0, 10.0), LINEAR_RESOLUTION))
        .expect("the corner")
        .id();
    assert_eq!(
        world.extend_beside(&edges, BesideShape::Linear, &SectionLength::Distance(5.0), side_name),
        Err(ExtendError::CornerNotBuilt(corner))
    );
}

#[test]
fn an_edge_between_two_faces_is_no_boundary() {
    // After the upper side got its face, it lies between two faces.
    let mut world = World::new();
    let body = polygon(&mut world, &SPLIT_TOP);
    let top = edge_near(&world, body, at(15.0, 10.0));
    world
        .extend_beside(&[top], BesideShape::Linear, &SectionLength::Distance(5.0), side_name)
        .expect("runs on");
    assert_eq!(
        world.extend_beside(&[top], BesideShape::Soft, &SectionLength::Distance(5.0), side_name),
        Err(ExtendError::NotBoundary(top))
    );
}
