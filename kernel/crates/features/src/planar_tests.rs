//! Tests of the planar surface feature over the part: a region, the curves of a sketch, the edges of a body and a mix
//! of both as the boundary; the names of what it builds; the plane of the face and which way it turns, with sketches
//! in that plane and in others; and the failures a user can cause.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_naming::{Name, Reference, Token};
use pm_numerics::Vec3;
use pm_operations::{BesideEnd, PlanarError};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, EdgeRef};

use crate::surface_tests::polyline;
use crate::tests::{Collect, rectangle};
use crate::tool_tests::{reference, region, sketch_on};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, OperationError, Part,
    PlanarSurfaceFeature, ProfileResult, State,
};

pub(crate) fn new_part() -> Part {
    Part::new(Arc::new(Collect::default()))
}

/// The state after the last feature of the part.
pub(crate) fn last(part: &Part) -> &State {
    part.state_after(part.features().len() - 1).expect("computed")
}

/// Inserts a planar surface bounded by `boundary` and regenerates it; its index or the error.
pub(crate) fn planar(part: &mut Part, boundary: Vec<Reference>) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::PlanarSurface);
    let at = part.insert(Feature::PlanarSurface(PlanarSurfaceFeature::new(name, boundary)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// Inserts a surface extruded from the curves named `lines` by `height` along z and regenerates it.
pub(crate) fn walls(part: &mut Part, lines: &[Name], height: f64) {
    let lines = lines.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::Extrude);
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(height));
    let at = part.insert(Feature::Extrude(ExtrudeFeature::new(
        name,
        lines,
        extent,
        false,
        ProfileResult::Surface,
    )));
    part.regenerate(at).expect("the extrusion regenerates");
}

/// The names of the edges of every body of the state that `pick` picks, sorted.
pub(crate) fn edges_where(state: &State, pick: impl Fn(EdgeRef<'_>) -> bool) -> Vec<Name> {
    let world = state.world();
    let mut names: Vec<Name> = state
        .bodies()
        .iter()
        .flat_map(|&body| world.body(body).edges())
        .filter(|&e| pick(e))
        .map(|e| e.name().expect("named at the end of a feature").clone())
        .collect();
    names.sort();
    names
}

/// Whether both ends of the edge lie at the height `z`.
pub(crate) fn at_height(edge: EdgeRef<'_>, z: f64) -> bool {
    edge.vertices().all(|v| (v.point().z - z).abs() < 1e-9)
}

/// The bodies of `state` that `before` does not have.
fn new_bodies(state: &State, before: &State) -> Vec<BodyId> {
    state
        .bodies()
        .iter()
        .copied()
        .filter(|body| !before.bodies().contains(body))
        .collect()
}

fn area(state: &State, body: BodyId) -> f64 {
    state.world().body(body).area(1e-9).expect("converges")
}

/// The normal of the one face of `body`.
fn normal(state: &State, body: BodyId) -> Vec3 {
    let face = state.world().body(body).faces().next().expect("a face");
    face.normal(face.inner_point())
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-7
}

#[test]
fn a_region_becomes_a_sheet_of_one_face_named_after_its_contour() {
    // The rectangle of 20 by 10 on Top.
    let mut part = new_part();
    let names = sketch_on(&mut part, BasePlane::Top, &rectangle(0.0, 0.0, 20.0, 10.0));
    let lines: Vec<Name> = names[4..8].iter().map(|created| created[0].clone()).collect();
    let before = last(&part).clone();
    let boundary = vec![region(&part, 0)];
    let at = planar(&mut part, boundary).expect("a region bounds a face");
    let state = part.state_after(at).expect("computed");
    let [sheet] = new_bodies(state, &before)[..] else {
        panic!("one sheet");
    };
    let world = state.world();
    let body = world.body(sheet);
    assert_eq!(body.kind(), BodyKind::Sheet);
    assert!(near(area(state, sheet), 200.0));
    assert!(normal(state, sheet).coincides(Vec3::Z, 1e-9), "a face on Top faces up");
    let feature = part.features()[at].header().name().clone();
    assert_eq!(body.name(), &Name::created(feature.clone(), Token::Body, Vec::new()));
    let mut sources = lines.clone();
    sources.sort();
    let face = body.faces().next().expect("a face");
    assert_eq!(face.name(), &Name::created(feature.clone(), Token::Face, sources));
    for line in &lines {
        let copy = Name::created(feature.clone(), Token::Copy, vec![line.clone()]);
        assert!(body.edges().any(|e| e.name() == Some(&copy)), "the edge after {line:?}");
    }
    assert!(
        body.vertices().all(|v| v.name().is_some()),
        "the vertices are named at the end of the feature"
    );
    // The feature takes its sketch as its input.
    let sketch = part.features()[0].header().name().clone();
    assert_eq!(part.features()[at].consumes(), vec![sketch]);
}

#[test]
fn the_curves_of_a_sketch_close_to_the_same_face_as_its_region() {
    let mut part = new_part();
    let names = sketch_on(&mut part, BasePlane::Top, &rectangle(0.0, 0.0, 20.0, 10.0));
    let lines: Vec<Reference> = names[4..8]
        .iter()
        .map(|created| reference(&part, &created[0]))
        .collect();
    let before = last(&part).clone();
    let at = planar(&mut part, lines.clone()).expect("the lines close");
    let state = part.state_after(at).expect("computed");
    let [sheet] = new_bodies(state, &before)[..] else {
        panic!("one sheet");
    };
    assert!(near(area(state, sheet), 200.0));
    assert!(normal(state, sheet).coincides(Vec3::Z, 1e-9));
    // Three of the four lines stay open, and the feature names a line with a loose end.
    let mut part = new_part();
    let names = sketch_on(&mut part, BasePlane::Top, &rectangle(0.0, 0.0, 20.0, 10.0));
    let open: Vec<Reference> = names[4..7]
        .iter()
        .map(|created| reference(&part, &created[0]))
        .collect();
    let error = planar(&mut part, open).expect_err("an open chain bounds nothing");
    let FeatureError::Operation(failure) = error else {
        panic!("{error:?}");
    };
    assert!(
        matches!(failure.error, OperationError::Planar(PlanarError::NotClosed(_))),
        "{failure:?}"
    );
    // The first line and the last, whose loose ends lie as far apart as the missing side is long, at the first's.
    assert_eq!(failure.objects, vec![names[4][0].clone(), names[6][0].clone()]);
    assert_eq!(failure.position, Some(Vec3::ZERO));
}

/// A part with the walls over the closed rectangle of 20 by 10 on Top, 10 high: an open box without bottom and top.
pub(crate) fn box_walls() -> Part {
    let mut part = new_part();
    let names = sketch_on(&mut part, BasePlane::Top, &rectangle(0.0, 0.0, 20.0, 10.0));
    let lines: Vec<Name> = names[4..8].iter().map(|created| created[0].clone()).collect();
    walls(&mut part, &lines, 10.0);
    part
}

#[test]
fn the_edges_of_a_rim_bound_a_lid_that_continues_the_walls() {
    let mut part = box_walls();
    let before = last(&part).clone();
    let rim = edges_where(&before, |e| e.lanes().count() == 1 && at_height(e, 10.0));
    assert_eq!(rim.len(), 4);
    let boundary = rim.iter().map(|name| reference(&part, name)).collect();
    let at = planar(&mut part, boundary).expect("the rim closes");
    let state = part.state_after(at).expect("computed");
    let [lid] = new_bodies(state, &before)[..] else {
        panic!("one sheet");
    };
    assert!(near(area(state, lid), 200.0));
    assert_eq!(state.bodies().len(), 2, "the walls stay a body of their own");
    // The lid continues the walls: along each edge of the rim its lane runs against the lane of the wall there.
    let world = state.world();
    let feature = part.features()[at].header().name().clone();
    for name in &rim {
        let of_wall = world
            .body(state.bodies()[0])
            .edges()
            .find(|e| e.name() == Some(name))
            .expect("the edge of the rim");
        let copy = Name::created(feature.clone(), Token::Copy, vec![name.clone()]);
        let of_lid = world
            .body(lid)
            .edges()
            .find(|e| e.name() == Some(&copy))
            .expect("its copy");
        let (wall, cover) = (
            of_wall.lanes().next().expect("a lane"),
            of_lid.lanes().next().expect("a lane"),
        );
        let middle = (of_wall.t0() + of_wall.t1()) / 2.0;
        assert!(
            wall.tangent(middle).coincides(-cover.tangent(middle), 1e-9),
            "the lanes at {name:?} run against each other"
        );
    }
    // The walls of a counterclockwise contour face outward, so the lid faces up.
    assert!(normal(state, lid).coincides(Vec3::Z, 1e-9));
}

#[test]
fn a_line_of_a_sketch_and_the_edges_of_a_body_close_a_face_together() {
    // Three walls over a U on Top, and a second sketch on Top with the line that closes the U at the ground.
    let mut part = new_part();
    let corners = [(0.0, 10.0), (0.0, 0.0), (20.0, 0.0), (20.0, 10.0)];
    let names = sketch_on(&mut part, BasePlane::Top, &polyline(&corners));
    let lines: Vec<Name> = names[4..7].iter().map(|created| created[0].clone()).collect();
    walls(&mut part, &lines, 10.0);
    let closing = sketch_on(&mut part, BasePlane::Top, &polyline(&[(20.0, 10.0), (0.0, 10.0)]));
    let line = closing[2][0].clone();
    let before = last(&part).clone();
    let ground = edges_where(&before, |e| e.lanes().count() == 1 && at_height(e, 0.0));
    assert_eq!(ground.len(), 3);
    // The line alone closes nothing.
    let boundary = vec![reference(&part, &line)];
    let alone = planar(&mut part, boundary).expect_err("an open sketch bounds nothing");
    let FeatureError::Operation(failure) = alone else {
        panic!("{alone:?}");
    };
    let OperationError::Planar(PlanarError::NotClosed(open)) = &failure.error else {
        panic!("{failure:?}");
    };
    assert_eq!((&open.source, &open.beside), (&line, &BesideEnd::Nothing));
    assert_eq!(failure.objects, vec![line.clone()]);
    part.remove(part.features().len() - 1);
    // With the three edges at the ground it bounds the rectangle, facing as its sketch does.
    let mut boundary = vec![reference(&part, &line)];
    boundary.extend(ground.iter().map(|name| reference(&part, name)));
    let at = planar(&mut part, boundary).expect("the line closes the edges");
    let state = part.state_after(at).expect("computed");
    let [sheet] = new_bodies(state, &before)[..] else {
        panic!("one sheet");
    };
    assert!(near(area(state, sheet), 200.0));
    assert!(normal(state, sheet).coincides(Vec3::Z, 1e-9));
    // Its edges are named after the line and after the edges of the walls.
    let feature = part.features()[at].header().name().clone();
    let mut expected: Vec<Name> = ground
        .iter()
        .chain([&line])
        .map(|source| Name::created(feature.clone(), Token::Copy, vec![source.clone()]))
        .collect();
    expected.sort();
    let mut edges: Vec<Name> = state
        .world()
        .body(sheet)
        .edges()
        .map(|e| e.name().expect("named").clone())
        .collect();
    edges.sort();
    assert_eq!(edges, expected);
}

/// The lane of the edge named `name` of `body`, which has one.
fn lane_of<'a>(state: &'a State, body: BodyId, name: &Name) -> pm_topology::LaneRef<'a> {
    let edge = state
        .world()
        .body(body)
        .edges()
        .find(|e| e.name() == Some(name))
        .expect("the edge of that name");
    edge.lanes().next().expect("a lane")
}

#[test]
fn a_line_of_a_sketch_closes_edges_that_lie_in_another_plane_than_its_sketch() {
    // The wall over the side y = 0 of the box of walls: its top edge and its two upright edges, closed at the ground
    // by a line of a sketch on Top. The line lies in Top and in the upright plane of the wall, the three edges only
    // in the latter: that is the plane of the face.
    let mut part = box_walls();
    let closing = sketch_on(&mut part, BasePlane::Top, &polyline(&[(0.0, 0.0), (20.0, 0.0)]));
    let line = closing[2][0].clone();
    let before = last(&part).clone();
    let in_wall = |e: EdgeRef<'_>| e.vertices().all(|v| v.point().y.abs() < 1e-9);
    let top = edges_where(&before, |e| in_wall(e) && at_height(e, 10.0));
    let upright = edges_where(&before, |e| in_wall(e) && e.lanes().count() == 2);
    assert_eq!((top.len(), upright.len()), (1, 2));
    let mut boundary = vec![reference(&part, &line), reference(&part, &top[0])];
    boundary.extend(upright.iter().map(|name| reference(&part, name)));
    let at = planar(&mut part, boundary).expect("the line closes the edges in their plane");
    let state = part.state_after(at).expect("computed");
    let [sheet] = new_bodies(state, &before)[..] else {
        panic!("one sheet");
    };
    assert!(near(area(state, sheet), 200.0));
    assert!(
        normal(state, sheet).cross(Vec3::Y).length() < 1e-9,
        "the face is upright"
    );
    // No sketch knows that plane with a side: the loop of the face runs against the lane of the first chosen edge,
    // the top edge of the wall.
    let feature = part.features()[at].header().name().clone();
    let copy = Name::created(feature, Token::Copy, vec![top[0].clone()]);
    let (wall, cover) = (lane_of(state, state.bodies()[0], &top[0]), lane_of(state, sheet, &copy));
    let middle = (wall.edge().t0() + wall.edge().t1()) / 2.0;
    assert!(wall.tangent(middle).coincides(-cover.tangent(middle), 1e-9));
}

#[test]
fn the_first_sketch_whose_plane_holds_the_boundary_gives_the_plane_and_the_side() {
    // A line along x on Top, chosen first, and the U on Front that it closes: all four lie in the plane of Front and
    // not in that of Top. The face lies on Front and faces as Front does.
    let mut part = new_part();
    let ground = sketch_on(&mut part, BasePlane::Top, &polyline(&[(0.0, 0.0), (20.0, 0.0)]));
    let corners = [(0.0, 0.0), (0.0, 10.0), (20.0, 10.0), (20.0, 0.0)];
    let u = sketch_on(&mut part, BasePlane::Front, &polyline(&corners));
    let before = last(&part).clone();
    let mut boundary = vec![reference(&part, &ground[2][0])];
    boundary.extend(u[4..7].iter().map(|created| reference(&part, &created[0])));
    let at = planar(&mut part, boundary).expect("the line closes the U");
    let state = part.state_after(at).expect("computed");
    let [sheet] = new_bodies(state, &before)[..] else {
        panic!("one sheet");
    };
    assert!(near(area(state, sheet), 200.0));
    assert!(normal(state, sheet).coincides(BasePlane::Front.frame(false).z(), 1e-9));
}

#[test]
fn edges_that_lie_in_no_plane_or_branch_fail_with_the_edges_named() {
    let mut part = box_walls();
    let diagonal = sketch_on(&mut part, BasePlane::Top, &polyline(&[(0.0, 0.0), (20.0, 10.0)]));
    let state = last(&part).clone();
    let rim = edges_where(&state, |e| e.lanes().count() == 1 && at_height(e, 10.0));
    let ground = edges_where(&state, |e| e.lanes().count() == 1 && at_height(e, 0.0));
    let upright = edges_where(&state, |e| e.lanes().count() == 2);
    // The edges at the ground and their diagonal from a sketch on Top: three curves at a corner.
    let mut branched: Vec<Reference> = ground.iter().map(|name| reference(&part, name)).collect();
    branched.push(reference(&part, &diagonal[2][0]));
    let error = planar(&mut part, branched).expect_err("three curves at a point");
    let FeatureError::Operation(failure) = error else {
        panic!("{error:?}");
    };
    assert!(
        matches!(failure.error, OperationError::Planar(PlanarError::NotAChain(_))),
        "{failure:?}"
    );
    assert_eq!(failure.objects.len(), 3);
    part.remove(part.features().len() - 1);
    // The whole rim and an edge between two walls branch as well, but before that they lie in no plane.
    let mut upright_too: Vec<Reference> = rim.iter().map(|name| reference(&part, name)).collect();
    upright_too.push(reference(&part, &upright[0]));
    let error = planar(&mut part, upright_too).expect_err("no plane");
    let FeatureError::Operation(failure) = error else {
        panic!("{error:?}");
    };
    assert!(
        matches!(failure.error, OperationError::Planar(PlanarError::NotPlanar(Some(_)))),
        "{failure:?}"
    );
    assert_eq!(failure.objects.len(), 1);
    part.remove(part.features().len() - 1);
    // The rim and the edges at the ground: two loops in two planes.
    let both: Vec<Reference> = rim.iter().chain(&ground).map(|name| reference(&part, name)).collect();
    let error = planar(&mut part, both).expect_err("two planes");
    let FeatureError::Operation(failure) = error else {
        panic!("{error:?}");
    };
    assert!(
        matches!(failure.error, OperationError::Planar(PlanarError::NotPlanar(Some(_)))),
        "{failure:?}"
    );
    assert_eq!(failure.objects.len(), 1);
}
