//! Tests of the loft feature through edges of bodies: the top edges of a block lofted as its top sketched would be,
//! the edges left as they are, the side faces named after the edges, a vertex as the start, a connection on an edge
//! and the connectors on it, and the failures of a chain of edges.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::Vec3;
use pm_topology::BodyKind;

use crate::loft_tests::{
    above_top, assert_close, connectors_of, faces_with_role, loft_as, profile_point, reference, sheet_areas, sketch_on,
};
use crate::tests::{Collect, block, rectangle, region_reference};
use crate::{
    Feature, FeatureError, LoftConnection, LoftFeature, LoftPoints, ParameterError, Part, ProfileResult,
    ReferenceError, ToolOperation,
};

/// The height of the block of [`block`], [0, 20] × [0, 10] × [0, 5].
const TOP: f64 = 5.0;

/// How far above the top of the block the sketch of the rectangle lies.
const RISE: f64 = 10.0;

/// The names of the edges of the state after the feature at `at` whose ends both satisfy `keep`, sorted.
fn edges_where(part: &Part, at: usize, keep: impl Fn(Vec3) -> bool) -> Vec<Name> {
    let world = part.state_after(at).expect("computed").world();
    let mut names: Vec<Name> = world
        .edges()
        .iter()
        .map(|(id, _)| world.edge(id))
        .filter(|e| [e.start(), e.end()].iter().all(|v| v.is_some_and(|v| keep(v.point()))))
        .map(|e| e.name().expect("the edges of the state are named").clone())
        .collect();
    names.sort();
    names
}

/// The block with the sketch of the rectangle [5, 15] × [2.5, 7.5] `RISE` above its top: the part, the index of the
/// sketch and the references to the edges of the top of the block, in no particular order.
fn block_and_rectangle() -> (Part, usize, Vec<Reference>) {
    let mut part = block().part;
    let placement = above_top(&mut part, TOP + RISE);
    let (sketch, _) = sketch_on(&mut part, placement, &rectangle(5.0, 2.5, 10.0, 5.0));
    let top = edges_where(&part, sketch, |p| (p.z - TOP).abs() < 1e-9);
    assert_eq!(top.len(), 4);
    let top = top.iter().map(|n| reference(&part, sketch, n)).collect();
    (part, sketch, top)
}

/// The area of the walls between the rectangles [0, 20] × [0, 10] and [5, 15] × [2.5, 7.5], `RISE` apart: the loft of
/// the two sketched.
fn walls_area() -> f64 {
    let mut part = Part::new(Arc::new(Collect::default()));
    let lower = above_top(&mut part, TOP);
    let (below, _) = sketch_on(&mut part, lower, &rectangle(0.0, 0.0, 20.0, 10.0));
    let upper = above_top(&mut part, TOP + RISE);
    let (above, _) = sketch_on(&mut part, upper, &rectangle(5.0, 2.5, 10.0, 5.0));
    let regions = vec![region_reference(&part, below, 0), region_reference(&part, above, 0)];
    let at = loft_as(&mut part, regions, None, ProfileResult::Surface).expect("the surface regenerates");
    sheet_areas(&part, at)[0]
}

/// The area of the sheets after the feature at `at`, beside the block.
fn walls(part: &Part, at: usize) -> f64 {
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let sheets = state
        .bodies()
        .iter()
        .filter(|&&b| world.body(b).kind() == BodyKind::Sheet);
    sheets.map(|&b| world.body(b).area(1e-9).expect("converges")).sum()
}

#[test]
fn the_top_edges_of_a_block_loft_as_its_top_sketched_would_and_stay_as_they_are() {
    let (mut part, sketch, mut profile) = block_and_rectangle();
    let edges_before = part.state_after(sketch).expect("computed").world().edges().live();
    profile.push(region_reference(&part, sketch, 0));
    let at = loft_as(&mut part, profile, None, ProfileResult::Surface).expect("the surface regenerates");
    assert_eq!(
        part.state_after(at).expect("computed").bodies().len(),
        2,
        "the block and the walls"
    );
    assert_close(walls(&part, at), walls_area());
    // The block keeps its edges; the walls add their own.
    let world = part.state_after(at).expect("computed").world();
    let block = part.state_after(at).expect("computed").bodies()[0];
    assert_eq!(world.body(block).edges().count(), 12);
    assert!(world.edges().live() > edges_before);
    // A side face per edge of the top, named after it.
    let top = edges_where(&part, sketch, |p| (p.z - TOP).abs() < 1e-9);
    let sides = faces_with_role(&part, at, Token::Side);
    assert_eq!(sides.len(), 4);
    for edge in &top {
        assert!(
            sides
                .iter()
                .any(|s| matches!(s.body(), NameBody::Created { sources, .. } if sources.contains(edge))),
            "a side face is named after {edge:?}"
        );
    }
}

/// The loft of `profile` from `start` through `connections` as a surface, inserted and regenerated.
fn surface(
    part: &mut Part,
    profile: Vec<Reference>,
    start: Option<Reference>,
    connections: Vec<LoftConnection>,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Loft);
    let feature = LoftFeature::new(
        name,
        profile,
        start,
        connections,
        Vec::new(),
        LoftPoints::NONE,
        ProfileResult::Surface,
    );
    let at = part.insert(Feature::Loft(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The name of the vertex of the state after the feature at `at` at `point`.
fn vertex_at(part: &Part, at: usize, point: Vec3) -> Name {
    let world = part.state_after(at).expect("computed").world();
    let vertex = world
        .vertices()
        .iter()
        .map(|(id, _)| world.vertex(id))
        .find(|v| v.point().dist(point) < 1e-9)
        .expect("a vertex there");
    vertex.name().expect("the vertices of the state are named").clone()
}

#[test]
fn a_vertex_at_a_corner_of_a_chain_of_edges_is_a_start_and_one_off_it_fails() {
    let (mut part, sketch, mut profile) = block_and_rectangle();
    profile.push(region_reference(&part, sketch, 0));
    let corner = vertex_at(&part, sketch, Vec3::new(20.0, 10.0, TOP));
    let start = reference(&part, sketch, &corner);
    surface(&mut part, profile.clone(), Some(start), Vec::new()).expect("the surface regenerates");

    let (mut part, sketch, mut profile) = block_and_rectangle();
    profile.push(region_reference(&part, sketch, 0));
    let below = vertex_at(&part, sketch, Vec3::new(20.0, 10.0, 0.0));
    let start = reference(&part, sketch, &below);
    let failed = surface(&mut part, profile, Some(start), Vec::new());
    assert!(matches!(
        failed,
        Err(FeatureError::Parameter(ParameterError::StartNotOnSection))
    ));
}

#[test]
fn the_connectors_on_a_section_of_edges_name_its_edges_and_taken_as_connections_keep_the_loft() {
    let (mut part, sketch, mut profile) = block_and_rectangle();
    let edges: Vec<Name> = profile.iter().map(|r| r.name().clone()).collect();
    profile.push(region_reference(&part, sketch, 0));
    let at = surface(&mut part, profile.clone(), None, Vec::new()).expect("the surface regenerates");
    let area = walls(&part, at);
    let connectors = connectors_of(&part, at);
    assert!(connectors.closed);
    assert!(
        connectors.outlines[0].iter().all(|p| edges.contains(&p.entity)),
        "the outline of the section of edges names its edges"
    );
    assert_eq!(connectors.connectors.len(), 4, "a side edge per corner");
    for connector in &connectors.connectors {
        assert!(
            edges.contains(&connector.points[0].entity),
            "a point on an edge of the top"
        );
        let points = connector
            .points
            .iter()
            .map(|p| profile_point(&part, sketch, &p.entity, p.at))
            .collect();
        let name = part.features()[at].name().clone();
        let feature = LoftFeature::new(
            name,
            profile.clone(),
            None,
            vec![LoftConnection { points }],
            Vec::new(),
            LoftPoints::NONE,
            ProfileResult::Surface,
        );
        part.replace(at, Feature::Loft(feature));
        part.regenerate(at)
            .expect("the surface regenerates with the connection");
        assert_close(walls(&part, at), area);
    }
}

#[test]
fn edges_that_branch_at_a_vertex_are_no_section() {
    let (mut part, sketch, _) = block_and_rectangle();
    // Two edges of the top and the vertical edge at the corner they share.
    let corner = Vec3::new(20.0, 10.0, TOP);
    let world = part.state_after(sketch).expect("computed").world();
    let chosen: Vec<Name> = world
        .edges()
        .iter()
        .map(|(id, _)| world.edge(id))
        .filter(|e| {
            [e.start(), e.end()]
                .iter()
                .any(|v| v.is_some_and(|v| v.point().dist(corner) < 1e-9))
        })
        .map(|e| e.name().expect("the edges of the state are named").clone())
        .collect();
    assert_eq!(chosen.len(), 3, "two edges of the top and the vertical one");
    let mut profile: Vec<Reference> = chosen.iter().map(|n| reference(&part, sketch, n)).collect();
    profile.push(region_reference(&part, sketch, 0));
    let failed = surface(&mut part, profile, None, Vec::new());
    assert!(
        matches!(&failed, Err(FeatureError::Parameter(ParameterError::SectionBranches(edges))) if edges.len() == 3),
        "{failed:?}"
    );
}

#[test]
fn an_edge_is_no_profile_of_a_solid() {
    let (mut part, sketch, mut profile) = block_and_rectangle();
    profile.push(region_reference(&part, sketch, 0));
    let failed = loft_as(&mut part, profile, None, ProfileResult::Solid(ToolOperation::NewBody));
    assert!(
        matches!(&failed, Err(FeatureError::Reference(0, ReferenceError::WrongKind))),
        "{failed:?}"
    );
}
