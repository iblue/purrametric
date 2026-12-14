//! Tests of the pipe cut feature over the part: the block 20 × 10 × 5 cut along a top Edge and along the Edges of its
//! top Face, the names of the rims, and the failures a user can cause.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_naming::{EntityKind, Name, NameBody, Reference, Token};
use pm_numerics::Vec3;
use pm_oriented_geometry::prelude::*;
use pm_topology::BodyKind;

use crate::planar_tests::last;
use crate::tests::block;
use crate::tool_tests::reference;
use crate::{Feature, FeatureError, ParameterError, Part, PipeCutFeature, State};

/// The names of the Edges of the first Body of `state` whose ends and middle satisfy `on`, sorted.
fn edges_where(state: &State, on: impl Fn(Vec3) -> bool) -> Vec<Name> {
    let world = state.world();
    let mut names: Vec<Name> = world
        .body(state.bodies()[0])
        .edges()
        .filter(|e| e.vertices().all(|v| on(v.point())) && on(e.middle()))
        .map(|e| e.name().expect("named at the end of a feature").clone())
        .collect();
    names.sort();
    names
}

/// The name of the Face of the first Body of `state` at the height `z` facing up.
fn top_face(state: &State, z: f64) -> Name {
    let world = state.world();
    world
        .body(state.bodies()[0])
        .faces()
        .find(|f| {
            let uv = f.inner_point();
            f.normal(uv).coincides(Vec3::Z, 1e-9) && (f.point(uv).z - z).abs() < 1e-9
        })
        .expect("the top face")
        .name()
        .clone()
}

/// Inserts a pipe cut about the Edges `edges` and the Faces `faces` with `radius` and regenerates it; its index or the
/// error.
fn pipe_cut(part: &mut Part, edges: &[Name], faces: &[Name], radius: f64) -> Result<usize, FeatureError> {
    let edges: Vec<Reference> = edges.iter().map(|name| reference(part, name)).collect();
    let faces: Vec<Reference> = faces.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::PipeCut);
    let at = part.insert(Feature::PipeCut(PipeCutFeature::new(name, edges, faces, radius)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The total area of the Bodies of `state`.
fn area(state: &State) -> f64 {
    let world = state.world();
    state
        .bodies()
        .iter()
        .flat_map(|&b| {
            world
                .body(b)
                .faces()
                .map(|f| f.area().expect("converges"))
                .collect::<Vec<_>>()
        })
        .sum()
}

#[test]
fn a_top_edge_of_the_block_leaves_one_sheet_whose_rims_are_named_by_their_face_and_the_edge() {
    // The top loses a strip of 20 × 2, the side at the Edge one of 20 × 2, each end a quarter disc of radius 2.
    let mut part = block().part;
    let edge = edges_where(last(&part), |p| (p.y - 10.0).abs() < 1e-9 && (p.z - 5.0).abs() < 1e-9);
    assert_eq!(edge.len(), 1);
    let at = pipe_cut(&mut part, &edge, &[], 2.0).expect("the cut");
    let state = part.state_after(at).expect("computed");
    assert_eq!(state.bodies().len(), 1);
    let world = state.world();
    let body = world.body(state.bodies()[0]);
    assert_eq!(body.kind(), BodyKind::Sheet);
    assert!((area(state) - (620.0 - 2.0 * PI)).abs() < 1e-6, "{}", area(state));
    // Four rims: on the top, on the side and on both ends, where the circle at the end of the tube lies in the Face;
    // each `Boundary` of its Face and of the Edge.
    let rims: Vec<&Vec<Name>> = body
        .edges()
        .filter_map(|e| match e.name().map(Name::body) {
            Some(NameBody::Created {
                role: Token::Boundary,
                sources,
                ..
            }) => Some(sources),
            _ => None,
        })
        .collect();
    assert_eq!(rims.len(), 4, "{rims:?}");
    assert!(
        rims.iter()
            .all(|sources| sources.len() == 2 && sources.contains(&edge[0])),
        "{rims:?}"
    );
}

#[test]
fn the_edges_of_the_top_face_cut_a_frame_of_the_radius_from_the_top() {
    // The top keeps 16 × 6, each side loses the strip of height 2 along its top Edge.
    let mut part = block().part;
    let top = top_face(last(&part), 5.0);
    let at = pipe_cut(&mut part, &[], std::slice::from_ref(&top), 2.0).expect("the cut");
    let state = part.state_after(at).expect("computed");
    let expected = 16.0 * 6.0 + 200.0 + 2.0 * 20.0 * 3.0 + 2.0 * 10.0 * 3.0;
    assert!((area(state) - expected).abs() < 1e-6, "{}", area(state));
}

#[test]
fn nothing_chosen_a_radius_not_above_zero_and_nothing_left_are_refused() {
    let mut part = block().part;
    assert!(matches!(
        pipe_cut(&mut part, &[], &[], 2.0),
        Err(FeatureError::Parameter(ParameterError::NoEdges))
    ));
    for radius in [0.0, -1.0, f64::NAN] {
        let mut part = block().part;
        let edge = edges_where(last(&part), |p| (p.y - 10.0).abs() < 1e-9 && (p.z - 5.0).abs() < 1e-9);
        assert!(matches!(
            pipe_cut(&mut part, &edge, &[], radius),
            Err(FeatureError::Parameter(ParameterError::LengthNotPositive { .. }))
        ));
    }
    // Every point of the block lies within 20 of the Edges of its top.
    let mut part = block().part;
    let top = top_face(last(&part), 5.0);
    assert!(matches!(
        pipe_cut(&mut part, &[], &[top], 20.0),
        Err(FeatureError::Parameter(ParameterError::NothingLeft { .. }))
    ));
}

#[test]
fn the_feature_keeps_its_references_and_radius() {
    let name = Name::numbered(None, Token::PipeCut, 1);
    let edge = Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Face, 2));
    let face = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, 3));
    let mut cut = PipeCutFeature::new(name, vec![edge.clone()], vec![face.clone()], 1.5);
    assert_eq!(cut.references(), vec![&edge, &face]);
    let other = Reference::restore(EntityKind::Face, Name::numbered(None, Token::Face, 4));
    cut.set_reference(1, other.clone());
    assert_eq!((cut.faces(), cut.radius()), (&[other][..], 1.5));
}
