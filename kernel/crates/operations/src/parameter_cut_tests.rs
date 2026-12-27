//! Tests of the cut of a face along a line of constant u or v: its places on trimmed faces, the lines that close on
//! periodic surfaces, those that end in a pole, and the ones that cut nothing.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometry::{
    Curve, CurveEval, Frame, KnotVector, Line, NurbsSurface, PCurveEval, ParameterAxis, Surface, SurfaceEval,
};
use pm_naming::Token;
use pm_numerics::{Vec2, Vec3, cos, sin};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, Direction, EdgeId, FaceId, Facing, World};

use crate::boolean_tests::ball;
use crate::prelude::*;
use crate::tests::{circle, faces_only, name, name_edges_and_vertices, rectangle, segment, sheet};
use crate::{ParameterCutError, ProfileLoop};

/// The face `face` cut at `share` of `held`, after which every body of the world passes the full check and every new
/// edge lies on the surface to the last bits.
fn cut(world: &mut World, face: FaceId, held: ParameterAxis, share: f64) -> Vec<EdgeId> {
    let surface = world.face(face).surface().clone();
    let edges = world
        .cut_along_parameter(face, held, share)
        .expect("a line of the surface");
    name_edges_and_vertices(world);
    assert_eq!(world.deep_check(None), vec![], "{held:?} at {share}");
    for &edge in &edges {
        let edge = world.edge(edge);
        for k in 0..=8 {
            let t = edge.t0() + (edge.t1() - edge.t0()) * f64::from(k) / 8.0;
            let uv = edge.lanes().next().expect("a lane").pcurve().eval(t);
            assert!(surface.eval(uv.x, uv.y).dist(edge.curve().eval(t)) < 1e-12, "at {t}");
        }
    }
    edges
}

/// The areas of the faces of `body` on the surface of `face`, ascending.
fn areas(world: &World, body: BodyId, surface: &Surface) -> Vec<f64> {
    let mut areas: Vec<f64> = world
        .body(body)
        .faces()
        .filter(|f| f.surface() == surface)
        .map(|f| f.area().expect("converges"))
        .collect();
    areas.sort_by(f64::total_cmp);
    areas
}

fn only_face(world: &World, body: BodyId) -> FaceId {
    let mut faces = world.body(body).faces();
    let face = faces.next().expect("a face").id();
    assert!(faces.next().is_none(), "one face");
    face
}

/// The face of `body` that is not planar.
fn curved_face(world: &World, body: BodyId) -> FaceId {
    let curved = |f: &pm_topology::FaceRef<'_>| !matches!(f.surface(), Surface::Plane(_));
    world.body(body).faces().find(curved).expect("a curved face").id()
}

/// A cylinder of radius 2 and height 5 on the ground.
fn column(world: &mut World) -> BodyId {
    let profile = sheet(world, &[circle(Vec3::ZERO, 2.0, Direction::Along)]);
    world
        .extrude(profile, Vec3::new(0.0, 0.0, 5.0), name(Token::Body, 2), faces_only)
        .expect("a cylinder")
}

#[test]
fn a_line_across_a_hole_is_an_edge_on_either_side_of_it() {
    let mut world = World::new();
    let hole = circle(Vec3::new(5.0, 5.0, 0.0), 2.0, Direction::Against);
    let body = sheet(&mut world, &[rectangle(10.0, 10.0), hole]);
    let face = only_face(&world, body);
    let surface = world.face(face).surface().clone();
    let edges = cut(&mut world, face, ParameterAxis::U, 0.5);
    let lengths: Vec<f64> = edges.iter().map(|&e| world.edge(e).t1() - world.edge(e).t0()).collect();
    assert_eq!(lengths.len(), 2);
    assert!(lengths.iter().all(|l| (l - 3.0).abs() < 1e-9), "{lengths:?}");
    let half = 50.0 - 2.0 * PI;
    let found = areas(&world, body, &surface);
    assert!(
        found.len() == 2 && found.iter().all(|a| (a - half).abs() < 1e-9),
        "{found:?}"
    );
}

#[test]
fn a_line_that_runs_along_an_edge_cuts_only_where_it_leaves_it() {
    // An L of 10 × 10 without its corner beyond (4, 6): the line v = 6 runs along the edge of the notch and cuts the
    // leg beside it.
    let corners = [
        (0.0, 0.0),
        (10.0, 0.0),
        (10.0, 6.0),
        (4.0, 6.0),
        (4.0, 10.0),
        (0.0, 10.0),
    ]
    .map(|(x, y)| Vec3::new(x, y, 0.0))
    .to_vec();
    let segments = (0..6)
        .map(|i| segment(corners[i], corners[(i + 1) % 6], i as u32 + 1))
        .collect();
    let mut world = World::new();
    let body = sheet(&mut world, &[ProfileLoop { segments, corners }]);
    let face = only_face(&world, body);
    let surface = world.face(face).surface().clone();
    let edges = cut(&mut world, face, ParameterAxis::V, 0.6);
    let [edge] = edges[..] else {
        panic!("one stretch: {edges:?}")
    };
    assert!((world.edge(edge).t1() - world.edge(edge).t0() - 4.0).abs() < 1e-9);
    let found = areas(&world, body, &surface);
    assert!(
        (found[0] - 16.0).abs() < 1e-9 && (found[1] - 60.0).abs() < 1e-9,
        "{found:?}"
    );
}

#[test]
fn a_line_along_the_border_cuts_nothing() {
    for held in ParameterAxis::ALL {
        for share in [0.0, 1.0] {
            let mut world = World::new();
            let body = sheet(&mut world, &[rectangle(10.0, 4.0)]);
            let face = only_face(&world, body);
            let before = world.clone();
            assert_eq!(world.cut_along_parameter(face, held, share), Ok(Vec::new()));
            assert!(world.changed_bodies(&before).is_empty(), "{held:?} at {share}");
            assert_eq!(world.vertices().iter().count(), before.vertices().iter().count());
        }
    }
}

#[test]
fn a_ring_around_a_cylinder_divides_it_and_a_ruling_cuts_it_open() {
    let mut world = World::new();
    let body = column(&mut world);
    let mantle = curved_face(&world, body);
    let surface = world.face(mantle).surface().clone();
    let ring = cut(&mut world, mantle, ParameterAxis::V, 0.2);
    assert!(world.edge(ring[0]).is_ring());
    let found = areas(&world, body, &surface);
    assert_eq!(found.len(), 2);
    assert!(
        (found[0] - 4.0 * PI).abs() < 1e-9 && (found[1] - 16.0 * PI).abs() < 1e-9,
        "{found:?}"
    );

    let mut world = World::new();
    let body = column(&mut world);
    let mantle = curved_face(&world, body);
    assert_eq!(cut(&mut world, mantle, ParameterAxis::U, 0.25).len(), 1);
    assert_eq!(areas(&world, body, &surface).len(), 1, "cut open, not divided");
    // A second ruling divides the mantle that the first one cut open; its range now begins at the first.
    assert_eq!(cut(&mut world, mantle, ParameterAxis::U, 0.25).len(), 1);
    let found = areas(&world, body, &surface);
    assert!(
        (found[0] - 5.0 * PI).abs() < 1e-9 && (found[1] - 15.0 * PI).abs() < 1e-9,
        "{found:?}"
    );
}

#[test]
fn on_a_ball_a_parallel_is_a_ring_a_meridian_a_slit_and_a_pole_no_line() {
    let mut world = World::new();
    let body = ball(&mut world, 1, Vec3::ZERO, 3.0);
    let face = only_face(&world, body);
    for share in [0.0, 1.0] {
        assert_eq!(
            world.cut_along_parameter(face, ParameterAxis::V, share),
            Err(ParameterCutError::AtPole)
        );
    }
    let mut parallel = world.clone();
    let ring = cut(&mut parallel, face, ParameterAxis::V, 0.5);
    assert!(parallel.edge(ring[0]).is_ring());
    assert_eq!(parallel.body(body).faces().count(), 2);
    let meridian = cut(&mut world, face, ParameterAxis::U, 0.25);
    assert_eq!(meridian.len(), 1);
    assert!((world.edge(meridian[0]).t1() - world.edge(meridian[0]).t0() - PI).abs() < 1e-9);
    assert_eq!(world.body(body).faces().count(), 1);
}

#[test]
fn rings_of_a_torus_divide_it_from_the_second_on() {
    for held in ParameterAxis::ALL {
        let mut world = World::new();
        let profile = sheet(&mut world, &[circle(Vec3::new(6.0, 0.0, 0.0), 2.0, Direction::Along)]);
        let body = world
            .revolve(
                profile,
                &Line::new(Vec3::ZERO, Vec3::Y),
                TAU,
                name(Token::Body, 2),
                faces_only,
            )
            .expect("a torus");
        let face = only_face(&world, body);
        let first = cut(&mut world, face, held, 0.25);
        assert!(world.edge(first[0]).is_ring());
        assert_eq!(world.body(body).faces().count(), 1, "one ring leaves it whole");
        let second = cut(&mut world, face, held, 0.5);
        assert!(world.edge(second[0]).is_ring());
        assert_eq!(world.body(body).faces().count(), 2);
        let whole = TAU * 6.0 * TAU * 2.0;
        let sum: f64 = world.body(body).faces().map(|f| f.area().expect("converges")).sum();
        assert!((sum - whole).abs() < 1e-6, "{sum} of {whole}");
    }
}

#[test]
fn a_ring_across_a_ring_of_a_torus_lays_it_open_as_one_face_with_one_corner() {
    for held in ParameterAxis::ALL {
        let mut world = World::new();
        let profile = sheet(&mut world, &[circle(Vec3::new(6.0, 0.0, 0.0), 2.0, Direction::Along)]);
        let axis = Line::new(Vec3::ZERO, Vec3::Y);
        let body = world.revolve(profile, &axis, TAU, name(Token::Body, 2), faces_only);
        let body = body.expect("a torus");
        let face = only_face(&world, body);
        let start = |world: &World| world.face(face).uv_box().min.component(held.other().index());
        cut(&mut world, face, held, 0.25);
        // The place is a quarter of one turn from where the face begins, however its loops lie.
        let at = start(&world) + TAU / 4.0;
        let across = cut(&mut world, face, held.other(), 0.25);
        assert_eq!(across.len(), 1);
        let edge = world.edge(across[0]);
        let on = edge.lanes().next().expect("a lane").pcurve().eval(edge.t0());
        let turns = (on.component(held.other().index()) - at) / TAU;
        assert!((turns - turns.round()).abs() < 1e-12, "{turns} turns from the place");
        assert_eq!(edge.start().map(|v| v.id()), edge.end().map(|v| v.id()));
        let body = world.body(body);
        assert_eq!(
            (body.faces().count(), body.edges().count(), body.vertices().count()),
            (1, 2, 1)
        );
    }
}

#[test]
fn a_generator_of_a_cone_ends_in_its_apex() {
    // The profile (0, 0), (3, 0), (0, 4) about the y axis: a cone with its apex at y = 4.
    let corners = vec![Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0), Vec3::new(0.0, 4.0, 0.0)];
    let segments = (0..3)
        .map(|i| segment(corners[i], corners[(i + 1) % 3], i as u32 + 1))
        .collect();
    let mut world = World::new();
    let profile = sheet(&mut world, &[ProfileLoop { segments, corners }]);
    let body = world
        .revolve(
            profile,
            &Line::new(Vec3::ZERO, Vec3::Y),
            TAU,
            name(Token::Body, 2),
            faces_only,
        )
        .expect("a cone");
    let mantle = curved_face(&world, body);
    let surface = world.face(mantle).surface().clone();
    let edges = cut(&mut world, mantle, ParameterAxis::U, 0.25);
    let edge = world.edge(edges[0]);
    let apex = Vec3::new(0.0, 4.0, 0.0);
    assert!(
        edge.vertices().any(|v| v.point().dist(apex) < 1e-9),
        "one end is the apex"
    );
    assert!((edge.point(edge.t0()).dist(edge.point(edge.t1())) - 5.0).abs() < 1e-9);
    // The second generator ends at the vertex the first one made there, and the two divide the mantle.
    cut(&mut world, mantle, ParameterAxis::U, 0.5);
    let found = areas(&world, body, &surface);
    assert!(
        found.len() == 2 && (found.iter().sum::<f64>() - 15.0 * PI).abs() < 1e-9,
        "{found:?}"
    );
}

#[test]
fn the_edge_on_a_freeform_surface_is_its_parameter_line() {
    // A patch of degree 3 × 3 over [0, 1]², a wave of height 1.
    let points: Vec<Vec3> = (0..16)
        .map(|k| {
            let (i, j) = (f64::from(k / 4), f64::from(k % 4));
            Vec3::new(4.0 * i, 3.0 * j, sin(i) * cos(j))
        })
        .collect();
    let knots = Arc::new(KnotVector::clamped_uniform(3, 1).expect("knots"));
    let patch = NurbsSurface::new(Arc::clone(&knots), knots, points, Vec::new()).expect("a patch");
    let surface = Surface::Nurbs(Arc::new(patch));
    let mut world = World::new();
    let corners = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].map(|(u, v)| Vec2::new(u, v));
    let body = world
        .surface_sheet(
            surface.clone(),
            &[corners.to_vec()],
            Facing::Outward,
            name(Token::Face, 1),
            name(Token::Body, 1),
        )
        .expect("the whole patch");
    let face = only_face(&world, body);
    let edges = cut(&mut world, face, ParameterAxis::U, 0.3);
    let [edge] = edges[..] else { panic!("one stretch") };
    assert!(
        matches!(world.edge(edge).curve(), Curve::Nurbs(_)),
        "no fitted curve on the surface"
    );
    for face in world.body(body).faces() {
        let region = face.uv_box();
        let width = region.max.x - region.min.x;
        assert!((width - 0.3).abs() < 1e-12 || (width - 0.7).abs() < 1e-12, "{region:?}");
    }
}

#[test]
fn the_share_is_of_the_range_of_the_trimmed_face() {
    // A quarter of a sphere cap: longitudes 0 to 90°, latitudes 0 to 45°.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let sphere = Surface::Sphere(pm_geometry::Sphere::new(frame, 2.0));
    let quarter = PI / 4.0;
    let corners = [(0.0, 0.0), (FRAC_PI_2, 0.0), (FRAC_PI_2, quarter), (0.0, quarter)].map(|(u, v)| Vec2::new(u, v));
    let mut world = World::new();
    let body = world
        .surface_sheet(
            sphere,
            &[corners.to_vec()],
            Facing::Outward,
            name(Token::Face, 1),
            name(Token::Body, 1),
        )
        .expect("corners apart");
    let face = only_face(&world, body);
    let edge = cut(&mut world, face, ParameterAxis::V, 0.5)[0];
    let z = world.edge(edge).point(world.edge(edge).t0()).z;
    assert!((z - 2.0 * sin(quarter / 2.0)).abs() < 1e-12, "{z}");
}

#[test]
#[should_panic(expected = "a share lies in [0, 1]")]
fn a_share_beyond_the_face_is_a_bug() {
    let mut world = World::new();
    let body = sheet(&mut world, &[rectangle(10.0, 4.0)]);
    let face = only_face(&world, body);
    let _ = world.cut_along_parameter(face, ParameterAxis::U, 1.5);
}
