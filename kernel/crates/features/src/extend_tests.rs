//! Tests of the extend surface feature over the part: a boundary edge of a sheet moved by a distance, with the names
//! that stay; an edge between two faces that runs on for one of them or for both; and the failures a user can cause.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{Name, Reference, Token};
use pm_operations::ExtendError;
use pm_topology::{BodyId, EdgeRef};

use crate::surface_tests::polyline;
use crate::tests::Collect;
use crate::tool_tests::{reference, sketch_on};
use crate::{
    BasePlane, EndCondition, ExtendSurfaceFeature, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError,
    OperationError, ParameterError, Part, ProfileResult, State,
};

/// A part with a sheet over the open polyline through `corners` on Top, `height` high along z.
fn sheet_over(corners: &[(f64, f64)], height: f64) -> Part {
    let mut part = Part::new(Arc::new(Collect::default()));
    let names = sketch_on(&mut part, BasePlane::Top, &polyline(corners));
    let lines: Vec<Reference> = names[corners.len()..]
        .iter()
        .map(|created| reference(&part, &created[0]))
        .collect();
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
    part
}

/// The state after the last feature of the part.
fn last(part: &Part) -> &State {
    part.state_after(part.features().len() - 1).expect("computed")
}

/// The one body of the state.
fn body(state: &State) -> BodyId {
    let [body] = state.bodies()[..] else {
        panic!("one body, got {:?}", state.bodies());
    };
    body
}

/// The names of the edges of the body of the state that `pick` picks, sorted.
fn edges_where(state: &State, pick: impl Fn(EdgeRef<'_>) -> bool) -> Vec<Name> {
    let mut names: Vec<Name> = state
        .world()
        .body(body(state))
        .edges()
        .filter(|&e| pick(e))
        .map(|e| e.name().expect("named at the end of a feature").clone())
        .collect();
    names.sort();
    names
}

/// Whether both ends of the edge lie at the height `z`.
fn at_height(edge: EdgeRef<'_>, z: f64) -> bool {
    edge.vertices().all(|v| (v.point().z - z).abs() < 1e-9)
}

/// Inserts an extend surface feature of the edges named `edges` by `distance` and regenerates it; its index or the
/// error.
fn extend(part: &mut Part, edges: &[Name], distance: f64) -> Result<usize, FeatureError> {
    let edges = edges.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::ExtendSurface);
    let at = part.insert(Feature::ExtendSurface(ExtendSurfaceFeature::new(name, edges, distance)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

fn area(state: &State) -> f64 {
    state.world().body(body(state)).area(1e-9).expect("converges")
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-7
}

#[test]
fn a_moved_edge_and_the_sides_that_run_on_keep_their_names() {
    // A wall 30 wide and 10 high: its top moved by 5.
    let mut part = sheet_over(&[(-15.0, 0.0), (15.0, 0.0)], 10.0);
    let before = last(&part).clone();
    let body_name = before.world().body(body(&before)).name().clone();
    let all = edges_where(&before, |_| true);
    let top = edges_where(&before, |e| at_height(e, 10.0));
    assert_eq!(top.len(), 1);
    let at = extend(&mut part, &top, 5.0).expect("the plane goes on");
    let state = part.state_after(at).expect("computed");
    assert!(near(area(state), 30.0 * 15.0), "{}", area(state));
    assert_eq!(state.world().body(body(state)).name(), &body_name);
    assert_eq!(
        edges_where(state, |_| true),
        all,
        "every edge is the edge it was, by its name"
    );
    assert_eq!(edges_where(state, |e| at_height(e, 15.0)), top, "the top lies 5 higher");
    let world = state.world();
    assert!(world.body(body(state)).vertices().all(|v| v.name().is_some()));
}

#[test]
fn an_edge_between_two_faces_runs_on_for_those_that_grow() {
    // Two walls at a right angle, 10 high. The top of the first alone: it is 15 high, and above the edge between the
    // walls it has an edge of its own, named at the end of the feature.
    let corners = [(0.0, 0.0), (20.0, 0.0), (20.0, 10.0)];
    let mut part = sheet_over(&corners, 10.0);
    let tops = edges_where(last(&part), |e| at_height(e, 10.0));
    assert_eq!(tops.len(), 2);
    let first: Vec<Name> = edges_where(last(&part), |e| {
        at_height(e, 10.0) && e.vertices().all(|v| v.point().y.abs() < 1e-9)
    });
    let at = extend(&mut part, &first, 5.0).expect("the plane goes on");
    let state = part.state_after(at).expect("computed");
    assert!(near(area(state), 20.0 * 15.0 + 10.0 * 10.0), "{}", area(state));
    let world = state.world();
    assert_eq!(world.body(body(state)).faces().count(), 2);
    assert_eq!(
        world.body(body(state)).edges().count(),
        8,
        "one new edge above the one between the walls"
    );
    assert!(
        world.body(body(state)).edges().all(|e| e.name().is_some()),
        "named at the end"
    );

    // Both tops: the sheet is 15 high, and the edge between the walls runs on between them.
    let mut part = sheet_over(&corners, 10.0);
    let at = extend(&mut part, &tops, 5.0).expect("the planes go on");
    let state = part.state_after(at).expect("computed");
    assert!(near(area(state), 30.0 * 15.0), "{}", area(state));
    let between = state
        .world()
        .body(body(state))
        .edges()
        .filter(|e| e.lanes().count() == 2)
        .count();
    assert!(between >= 1, "the walls stay joined");
}

#[test]
fn an_extension_names_what_it_cannot_do() {
    // No distance.
    let mut part = sheet_over(&[(-15.0, 0.0), (15.0, 0.0)], 10.0);
    let top = edges_where(last(&part), |e| at_height(e, 10.0));
    for distance in [0.0, -2.0] {
        match extend(&mut part, &top, distance) {
            Err(FeatureError::Parameter(ParameterError::LengthNotPositive { length })) => assert_eq!(length, distance),
            other => panic!("a distance not above zero, got {other:?}"),
        }
        let failed = part.features().len() - 1;
        part.remove(failed);
    }

    // The edge between two walls is no boundary.
    let mut part = sheet_over(&[(0.0, 0.0), (20.0, 0.0), (20.0, 10.0)], 10.0);
    let between = {
        let state = last(&part);
        let world = state.world();
        let edge = world
            .body(body(state))
            .edges()
            .find(|e| e.lanes().count() == 2)
            .expect("an edge between the walls");
        edge.name().expect("named").clone()
    };
    match extend(&mut part, std::slice::from_ref(&between), 5.0) {
        Err(FeatureError::Operation(failure)) => {
            assert!(matches!(
                failure.error,
                OperationError::Extend(ExtendError::NotBoundary(_))
            ));
            assert_eq!(failure.objects, vec![between]);
        }
        other => panic!("no boundary edge, got {other:?}"),
    }
}

#[test]
fn the_references_of_an_extension_are_its_edges() {
    let part = sheet_over(&[(-15.0, 0.0), (15.0, 0.0)], 10.0);
    let names = edges_where(last(&part), |_| true);
    let references: Vec<Reference> = names.iter().map(|name| reference(&part, name)).collect();
    let mut feature = ExtendSurfaceFeature::new(
        Name::numbered(None, Token::ExtendSurface, 1),
        references[..2].to_vec(),
        3.0,
    );
    assert_eq!(feature.references(), vec![&references[0], &references[1]]);
    feature.set_reference(1, references[2].clone());
    assert_eq!(feature.references(), vec![&references[0], &references[2]]);
    assert_eq!(feature.distance(), 3.0);
}
