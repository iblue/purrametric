//! Tests of the loft feature over the part: sections on offset planes lofted with every result kind, the order of
//! the sections, the start of the matching, the names of the faces, and the failures a user can cause.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::{Vec3, sqrt};
use pm_operations::LoftError;
use pm_sketch::{Sketch, SketchEdit};

use crate::prelude::*;
use crate::tests::{Collect, circle, rectangle, region_reference};
use crate::{
    BasePlane, Feature, FeatureError, LoftConnection, LoftConnector, LoftConnectors, LoftFeature, OperationError,
    OperationKind, ParameterError, Part, PlaneChoice, PlaneDefinition, PlaneFeature, ProfilePoint, SketchFeature,
    ToolOperation,
};

/// Inserts a sketch on `placement` from `edits` and regenerates it; its index and the names each edit created.
fn sketch_on(part: &mut Part, placement: PlaneChoice, edits: &[SketchEdit]) -> (usize, Vec<Vec<Name>>) {
    sketch_of_batches(part, placement, &[edits.to_vec()])
}

/// Inserts a sketch on `placement` from the batches of edits `batches`, one after the other, and regenerates it; its
/// index and the names each edit created, through the batches.
fn sketch_of_batches(part: &mut Part, placement: PlaneChoice, batches: &[Vec<SketchEdit>]) -> (usize, Vec<Vec<Name>>) {
    let name = part.new_feature_name(Token::Sketch);
    let mut sketch = Sketch::new(name.clone(), BasePlane::Top.frame(false));
    let mut names = Vec::new();
    for batch in batches {
        let (edited, created) = sketch.edit(batch).expect("the sketch solves");
        sketch = edited;
        names.extend(created);
    }
    let at = part.insert(Feature::Sketch(SketchFeature::new(name, placement, false, sketch)));
    part.regenerate(at).expect("the sketch regenerates");
    (at, names)
}

/// Inserts a construction plane `distance` above Top and regenerates it; the choice of it for a sketch.
fn above_top(part: &mut Part, distance: f64) -> PlaneChoice {
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Top),
        distance,
        reverse: false,
    };
    let at = part.insert(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)));
    part.regenerate(at).expect("the plane regenerates");
    let state = part.state_after(at).expect("computed");
    PlaneChoice::On(Reference::new(state, name).expect("the plane exists"))
}

/// A sketch of the square [x, x + side]² `height` above Top (on Top itself for 0); its index and names.
fn square_at(part: &mut Part, x: f64, side: f64, height: f64) -> (usize, Vec<Vec<Name>>) {
    let placement = if height == 0.0 {
        PlaneChoice::Base(BasePlane::Top)
    } else {
        above_top(part, height)
    };
    sketch_on(part, placement, &rectangle(x, x, side, side))
}

/// Inserts the loft of `regions` from `start` with `operation` and regenerates from it; its index or the failure.
fn loft(
    part: &mut Part,
    regions: Vec<Reference>,
    start: Option<Reference>,
    operation: ToolOperation,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Loft);
    let at = part.insert(Feature::Loft(LoftFeature::new(
        name,
        regions,
        start,
        Vec::new(),
        operation,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// A reference to the object named `name` in the state after the feature at `at`.
fn reference(part: &Part, at: usize, name: &Name) -> Reference {
    let state = part.state_after(at).expect("computed");
    Reference::new(state, name.clone()).expect("the object exists")
}

/// The volumes of the bodies after the feature at `at`, in the order of the state.
fn volumes(part: &Part, at: usize) -> Vec<f64> {
    let state = part.state_after(at).expect("computed");
    state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b).mass_properties(1e-10).expect("converges").volume)
        .collect()
}

/// The names of the faces after the feature at `at` that it created in the role `role`.
fn faces_with_role(part: &Part, at: usize, role: Token) -> Vec<Name> {
    let state = part.state_after(at).expect("computed");
    let feature = part.features()[at].name();
    state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .filter(|n| matches!(n.body(), NameBody::Created { creator, role: r, .. } if creator == feature && *r == role))
        .collect()
}

/// The volume of the frustum of a pyramid of height `h` between the areas `a` and `b`.
fn frustum(h: f64, a: f64, b: f64) -> f64 {
    h / 3.0 * (a + b + sqrt(a * b))
}

fn assert_close(value: f64, exact: f64) {
    assert!((value - exact).abs() <= 1e-8 * exact, "{value} against {exact}");
}

/// A part with the square [0, 4]² on Top and [1, 3]² 10 above it; the indices of the two sketches.
fn two_squares() -> (Part, usize, usize) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, _) = square_at(&mut part, 0.0, 4.0, 0.0);
    let (top, _) = square_at(&mut part, 1.0, 2.0, 10.0);
    (part, bottom, top)
}

#[test]
fn two_squares_loft_into_a_frustum_named_after_the_sections() {
    let (mut part, bottom, top) = two_squares();
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let at = loft(&mut part, regions, None, ToolOperation::NewBody).expect("the loft regenerates");
    assert_eq!(volumes(&part, at).len(), 1);
    assert_close(volumes(&part, at)[0], frustum(10.0, 16.0, 4.0));
    let state = part.state_after(at).expect("computed");
    let feature = part.features()[at].name().clone();
    let region = |s: usize| state.sketch_at(s as u32).regions[0].name.clone();
    let (first, last) = (region(0), region(1));
    assert_eq!(
        faces_with_role(&part, at, Token::Start),
        vec![Name::created(feature.clone(), Token::Start, vec![first])]
    );
    assert_eq!(
        faces_with_role(&part, at, Token::End),
        vec![Name::created(feature.clone(), Token::End, vec![last])]
    );
    let sides = faces_with_role(&part, at, Token::Side);
    assert_eq!(sides.len(), 4, "a planar side face per line");
    for side in &sides {
        let NameBody::Created { sources, .. } = side.body() else {
            panic!("a side face is created");
        };
        assert_eq!(
            sources.len(),
            2,
            "a side face is named after a line of each square: {}",
            side.to_text()
        );
    }
}

#[test]
fn the_sections_follow_the_order_of_the_choice() {
    let (mut part, bottom, top) = two_squares();
    let regions = vec![region_reference(&part, top, 0), region_reference(&part, bottom, 0)];
    let at = loft(&mut part, regions, None, ToolOperation::NewBody).expect("the loft regenerates");
    assert_close(volumes(&part, at)[0], frustum(10.0, 16.0, 4.0));
    let state = part.state_after(at).expect("computed");
    let feature = part.features()[at].name().clone();
    let small = state.sketch_at(1).regions[0].name.clone();
    assert_eq!(
        faces_with_role(&part, at, Token::Start),
        vec![Name::created(feature, Token::Start, vec![small])],
        "the section chosen first is the start"
    );
}

/// A part with a block [0, 10]² × [0, 5] and a loft from the square [3, 7]² 2 above Top to the square [4, 6]² 12
/// above Top with the operation `operation` makes of the scope of the block; the part and the index of the loft or its
/// failure.
fn through_block(operation: impl Fn(Vec<Reference>) -> ToolOperation) -> (Part, Result<usize, FeatureError>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (block_sketch, _) = square_at(&mut part, 0.0, 10.0, 0.0);
    let name = part.new_feature_name(Token::Extrude);
    let block = crate::tests::extrude(name, vec![region_reference(&part, block_sketch, 0)], 5.0);
    let at_block = part.insert(block);
    part.regenerate(at_block).expect("the block regenerates");
    let state = part.state_after(at_block).expect("computed");
    let body = state.world().body(state.bodies()[0]).name().clone();
    let scope = vec![reference(&part, at_block, &body)];
    let (bottom, _) = square_at(&mut part, 3.0, 4.0, 2.0);
    let (top, _) = square_at(&mut part, 4.0, 2.0, 12.0);
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let result = loft(&mut part, regions, None, operation(scope));
    (part, result)
}

/// The volume of the loft of [`through_block`] and of its part inside the block: the side shrinks linearly from 4 at
/// z = 2 to 2 at z = 12, so 3.4 at z = 5.
fn loft_and_inside() -> (f64, f64) {
    let whole = frustum(10.0, 16.0, 4.0);
    let inside = frustum(3.0, 16.0, 3.4 * 3.4);
    (whole, inside)
}

#[test]
fn every_result_kind_applies_to_the_loft() {
    let (whole, inside) = loft_and_inside();
    let block = 500.0;
    let (part, at) = through_block(ToolOperation::Add);
    let at = at.expect("the union regenerates");
    assert_eq!(volumes(&part, at).len(), 1);
    assert_close(volumes(&part, at)[0], block + whole - inside);
    let (part, at) = through_block(ToolOperation::Remove);
    let at = at.expect("the subtraction regenerates");
    assert_close(volumes(&part, at)[0], block - inside);
    let (part, at) = through_block(ToolOperation::Intersect);
    let at = at.expect("the intersection regenerates");
    assert_close(volumes(&part, at)[0], inside);
    let (part, at) = through_block(|_| ToolOperation::NewBody);
    let at = at.expect("the new body regenerates");
    let mut found = volumes(&part, at);
    found.sort_by(f64::total_cmp);
    assert_close(found[0], whole);
    assert_close(found[1], block);
}

#[test]
fn a_reference_to_a_cap_survives_switching_the_result_kind() {
    let (mut part, at) = through_block(|_| ToolOperation::NewBody);
    let at = at.expect("the new body regenerates");
    let end = faces_with_role(&part, at, Token::End);
    assert_eq!(end.len(), 1);
    let Feature::Loft(new_body) = part.features()[at].clone() else {
        panic!("the loft");
    };
    let state = part.state_after(at - 1).expect("computed");
    let body = state.world().body(state.bodies()[0]).name().clone();
    let scope = vec![Reference::new(state, body).expect("the block exists")];
    let added = LoftFeature::new(
        new_body.header().name().clone(),
        new_body.regions().to_vec(),
        None,
        Vec::new(),
        ToolOperation::Add(scope),
    );
    part.replace(at, Feature::Loft(added));
    part.regenerate(at).expect("the union regenerates");
    assert_eq!(
        faces_with_role(&part, at, Token::End),
        end,
        "the top cap keeps its name"
    );
}

/// A part with the circle of radius 5 about the origin on Top and the rectangle [−4, 4] × [−2, 2] 10 above it, the
/// loft from the circle to the rectangle begun at corner `corner` of the rectangle (in the order of [`rectangle`]: lower
/// left, lower right, upper right, upper left), or at the default without one; the points on the circle where the
/// solid has a vertex.
fn circle_to_rectangle(corner: Option<usize>) -> Vec<Vec3> {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, _) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 5.0));
    let above = above_top(&mut part, 10.0);
    let (top, names) = sketch_on(&mut part, above, &rectangle(-4.0, -2.0, 8.0, 4.0));
    let start = corner.map(|c| reference(&part, top, &names[c][0]));
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let at = loft(&mut part, regions, start, ToolOperation::NewBody).expect("the loft regenerates");
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let solid = world.body(*state.bodies().last().expect("the loft"));
    assert_eq!(solid.faces().filter(|f| f.name().to_text().contains("Side")).count(), 4);
    solid
        .vertices()
        .map(|v| v.point())
        .filter(|p| p.z.abs() < 1e-9)
        .collect()
}

/// True if one of `points` lies on the circle of radius 5 in the direction of (x, y).
fn split_toward(points: &[Vec3], x: f64, y: f64) -> bool {
    let toward = Vec3::new(x, y, 0.0) * (5.0 / sqrt(x * x + y * y));
    points.iter().any(|p| p.dist(toward) < 1e-9)
}

#[test]
fn the_start_chooses_where_a_circle_is_split_against_a_rectangle() {
    let default = circle_to_rectangle(None);
    assert_eq!(default.len(), 4, "four arcs");
    assert!(
        split_toward(&default, -4.0, -2.0),
        "without a start the smallest corner: {default:?}"
    );
    let lower_left = circle_to_rectangle(Some(0));
    assert!(split_toward(&lower_left, -4.0, -2.0));
    assert!(!split_toward(&lower_left, 4.0, -2.0));
    let lower_right = circle_to_rectangle(Some(1));
    assert!(
        split_toward(&lower_right, 4.0, -2.0),
        "the circle is split toward the start: {lower_right:?}"
    );
    assert!(!split_toward(&lower_right, -4.0, -2.0));
}

#[test]
fn regions_of_one_sketch_are_too_few_sections() {
    let (mut part, bottom, _) = two_squares();
    let regions = vec![region_reference(&part, bottom, 0)];
    let error = loft(&mut part, regions, None, ToolOperation::NewBody).expect_err("one section");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::TooFewSections)),
        "{error:?}"
    );
}

#[test]
fn a_section_of_two_profiles_is_not_connected() {
    let (mut part, bottom, _) = two_squares();
    let above = above_top(&mut part, 10.0);
    let squares = [rectangle(0.0, 0.0, 1.0, 1.0), rectangle(3.0, 3.0, 1.0, 1.0)];
    let (top, _) = sketch_of_batches(&mut part, above, &squares);
    let sketch = part.features()[top].name().clone();
    let regions = vec![
        region_reference(&part, bottom, 0),
        region_reference(&part, top, 0),
        region_reference(&part, top, 1),
    ];
    let error = loft(&mut part, regions, None, ToolOperation::NewBody).expect_err("two profiles in one section");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::SectionNotConnected { sketch: s }) if *s == sketch),
        "{error:?}"
    );
}

#[test]
fn a_start_off_the_corners_of_a_section_fails() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, centre) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 5.0));
    let above = above_top(&mut part, 10.0);
    let (top, _) = sketch_on(&mut part, above, &rectangle(-4.0, -2.0, 8.0, 4.0));
    let start = Some(reference(&part, top, &centre[0][0]));
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let error = loft(&mut part, regions, start, ToolOperation::NewBody).expect_err("the centre is no corner");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::StartNotOnSection)),
        "{error:?}"
    );
}

#[test]
fn a_failed_loft_names_the_sketch_of_its_section() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, _) = square_at(&mut part, 0.0, 10.0, 0.0);
    let above = above_top(&mut part, 10.0);
    let square_with_hole = [rectangle(0.0, 0.0, 10.0, 10.0), circle(5.0, 5.0, 2.0)];
    let (top, _) = sketch_of_batches(&mut part, above, &square_with_hole);
    let sketch = part.features()[top].name().clone();
    let state = part.state_after(top).expect("computed");
    let ring = state
        .sketches()
        .last()
        .expect("the sketch")
        .regions
        .iter()
        .position(|r| r.loops.len() == 2);
    let ring = ring.expect("the square with the hole is a region of two loops");
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, ring)];
    let error = loft(&mut part, regions, None, ToolOperation::NewBody).expect_err("one loop against two");
    let FeatureError::Operation(failure) = error else {
        panic!("the loft fails: {error:?}");
    };
    assert_eq!(failure.operation, OperationKind::Loft);
    assert_eq!(failure.error, OperationError::Loft(LoftError::LoopCountMismatch(1)));
    assert_eq!(failure.objects, vec![sketch]);
}

/// The point of the entity named `entity` of the sketch at `sketch` at the fraction `at` of its range.
fn profile_point(part: &Part, sketch: usize, entity: &Name, at: f64) -> ProfilePoint {
    ProfilePoint {
        entity: reference(part, sketch, entity),
        at,
    }
}

/// A part with the square [0, 4]² on Top and the same 10 above it; the indices of the two sketches and the names of
/// the lines of each, from the lower one counterclockwise.
fn two_equal_squares() -> (Part, usize, usize, Vec<Name>, Vec<Name>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, below) = square_at(&mut part, 0.0, 4.0, 0.0);
    let (top, above) = square_at(&mut part, 0.0, 4.0, 10.0);
    let lines = |names: &[Vec<Name>]| names[4..8].iter().map(|n| n[0].clone()).collect();
    (part, bottom, top, lines(&below), lines(&above))
}

#[test]
fn a_connection_a_corner_on_twists_two_squares() {
    let (mut part, bottom, top, below, above) = two_equal_squares();
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    // The lower left corner below, the start of the lower line, to the lower right one above, the start of the right
    // line: every corner runs to the next one counterclockwise.
    let twist = LoftConnection {
        points: vec![
            profile_point(&part, bottom, &below[0], 0.0),
            profile_point(&part, top, &above[1], 0.0),
        ],
    };
    let name = part.new_feature_name(Token::Loft);
    let feature = LoftFeature::new(name, regions, None, vec![twist], ToolOperation::NewBody);
    let at = part.insert(Feature::Loft(feature));
    part.regenerate(at).expect("the loft regenerates");
    // The rulings from each corner to the next one above: their midpoints make a square of half the area, so
    // h/6 · (16 + 4 · 8 + 16) against 160 untwisted.
    assert_close(volumes(&part, at)[0], 10.0 / 6.0 * (16.0 + 4.0 * 8.0 + 16.0));
}

#[test]
fn a_connection_inside_the_lines_where_the_rules_match_keeps_the_shape() {
    let (mut part, bottom, top, below, above) = two_equal_squares();
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let middle = LoftConnection {
        points: vec![
            profile_point(&part, bottom, &below[0], 0.5),
            profile_point(&part, top, &above[0], 0.5),
        ],
    };
    let name = part.new_feature_name(Token::Loft);
    let at = part.insert(Feature::Loft(LoftFeature::new(
        name,
        regions,
        None,
        vec![middle],
        ToolOperation::NewBody,
    )));
    part.regenerate(at).expect("the loft regenerates");
    assert_close(volumes(&part, at)[0], 160.0);
}

#[test]
fn a_connection_off_the_outer_loop_of_its_section_fails() {
    let (mut part, bottom, top, below, above) = two_equal_squares();
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let not_on_section = |error: &FeatureError| {
        matches!(
            error,
            FeatureError::Parameter(ParameterError::ConnectionNotOnSection { connection: 1 })
        )
    };
    let fine = LoftConnection {
        points: vec![
            profile_point(&part, bottom, &below[0], 0.0),
            profile_point(&part, top, &above[0], 0.0),
        ],
    };
    let cases = [
        // The point of the first section on an entity of the second sketch.
        vec![
            profile_point(&part, top, &above[2], 0.0),
            profile_point(&part, top, &above[2], 0.0),
        ],
        // Beyond the end of a line.
        vec![
            profile_point(&part, bottom, &below[2], 1.5),
            profile_point(&part, top, &above[2], 0.0),
        ],
        // One point for two sections.
        vec![profile_point(&part, bottom, &below[2], 0.0)],
    ];
    for points in cases {
        let name = part.new_feature_name(Token::Loft);
        let connections = vec![fine.clone(), LoftConnection { points }];
        let feature = LoftFeature::new(name, regions.clone(), None, connections, ToolOperation::NewBody);
        let at = part.insert(Feature::Loft(feature));
        let error = part.regenerate(at).map_err(|f| f.error).expect_err("off its section");
        assert!(not_on_section(&error), "{error:?}");
        part.remove(at);
    }
}

#[test]
fn connections_that_cross_name_the_sketch_of_the_section() {
    let (mut part, bottom, top, below, above) = two_equal_squares();
    let sketch = part.features()[top].name().clone();
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let connect = |i: usize, j: usize| LoftConnection {
        points: vec![
            profile_point(&part, bottom, &below[i], 0.0),
            profile_point(&part, top, &above[j], 0.0),
        ],
    };
    let connections = vec![connect(0, 0), connect(1, 3), connect(2, 1)];
    let name = part.new_feature_name(Token::Loft);
    let feature = LoftFeature::new(name, regions, None, connections, ToolOperation::NewBody);
    let at = part.insert(Feature::Loft(feature));
    let error = part.regenerate(at).map_err(|f| f.error).expect_err("crossing");
    let FeatureError::Operation(failure) = error else {
        panic!("the loft fails: {error:?}");
    };
    assert_eq!(failure.error, OperationError::Loft(LoftError::ConnectionsCross(1)));
    assert_eq!(failure.objects, vec![sketch]);
}

/// The chord at which the tests sample the outlines of the sections, in mm.
const OUTLINE_CHORD: f64 = 0.01;
/// The angle at which the tests sample the outlines of the sections, in rad.
const OUTLINE_ANGLE: f64 = 0.2;

/// The connectors of the loft at `at` of `part`.
fn connectors_of(part: &Part, at: usize) -> LoftConnectors {
    let input = part.state_before(at).expect("computed");
    part.features()[at]
        .loft_connectors(input, OUTLINE_CHORD, OUTLINE_ANGLE)
        .expect("the connectors")
        .expect("a loft has connectors")
}

/// The point of the entity named `entity` at the fraction `at` of its range, in space, in the state before the
/// feature at `before`.
fn point_of(part: &Part, before: usize, entity: &Name, at: f64) -> Vec3 {
    let state = part.state_before(before).expect("computed");
    let (curve, place) = state
        .sketches()
        .find_map(|entry| {
            let Ok(pm_sketch::SketchObject::Entity(e)) = entry.sketch.object(entity) else {
                return None;
            };
            let curve = entry.sketch.entity_curve(e).expect("valid").expect("a curve");
            Some((curve, entry.sketch.frame().to_world()))
        })
        .expect("the entity lies in a sketch");
    place.apply_point(pm_geometry::CurveEval::eval(&curve.curve, curve.parameter_at(at)))
}

#[test]
fn the_connectors_run_where_the_loft_puts_its_side_edges_and_name_their_connections() {
    let (mut part, bottom, top, below, above) = two_equal_squares();
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let at = loft(&mut part, regions.clone(), None, ToolOperation::NewBody).expect("the loft regenerates");
    let connectors = connectors_of(&part, at);
    assert_eq!(connectors.connectors.len(), 4, "one per corner");
    for connector in &connectors.connectors {
        assert_eq!(connector.connection, None);
        let [lower, upper] = &connector.points[..] else {
            panic!("a point per section");
        };
        assert!(
            (upper.position - lower.position).dist(Vec3::new(0.0, 0.0, 10.0)) < 1e-9,
            "every corner up"
        );
        for p in [lower, upper] {
            assert!(point_of(&part, at, &p.entity, p.at).dist(p.position) < 1e-9);
        }
    }
    // Per section four lines from end to end: two points each, the fractions along the loop.
    assert_eq!(connectors.outlines.len(), 2);
    for (outline, lines) in connectors.outlines.iter().zip([&below, &above]) {
        assert_eq!(outline.len(), 8);
        for (i, p) in outline.iter().enumerate() {
            assert_eq!(p.entity, lines[i / 2]);
            assert_eq!(p.at, if i % 2 == 0 { 0.0 } else { 1.0 });
            assert!(point_of(&part, at, &p.entity, p.at).dist(p.position) < 1e-9);
        }
    }

    // A connection a corner on: its connector names it, the others follow it.
    let twist = LoftConnection {
        points: vec![
            profile_point(&part, bottom, &below[0], 0.0),
            profile_point(&part, top, &above[1], 0.0),
        ],
    };
    let name = part.features()[at].name().clone();
    let feature = LoftFeature::new(name, regions, None, vec![twist], ToolOperation::NewBody);
    part.replace(at, Feature::Loft(feature));
    part.regenerate(at).expect("the loft regenerates");
    let connectors = connectors_of(&part, at);
    let connected: Vec<&LoftConnector> = connectors
        .connectors
        .iter()
        .filter(|c| c.connection == Some(0))
        .collect();
    assert_eq!(connected.len(), 1);
    assert!(connected[0].points[0].position.dist(Vec3::ZERO) < 1e-9);
    assert!(connected[0].points[1].position.dist(Vec3::new(4.0, 0.0, 10.0)) < 1e-9);
}

#[test]
fn a_connector_taken_as_a_connection_keeps_the_loft() {
    // A circle against a rectangle: the connectors of the default matching, one of them set as a connection, give
    // the same solid.
    let mut part = Part::new(Arc::new(Collect::default()));
    let (bottom, _) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 5.0));
    let above = above_top(&mut part, 10.0);
    let (top, _) = sketch_on(&mut part, above, &rectangle(-4.0, -2.0, 8.0, 4.0));
    let regions = vec![region_reference(&part, bottom, 0), region_reference(&part, top, 0)];
    let at = loft(&mut part, regions.clone(), None, ToolOperation::NewBody).expect("the loft regenerates");
    let volume = volumes(&part, at)[0];
    let connectors = connectors_of(&part, at);
    assert_eq!(connectors.connectors.len(), 4, "the circle in four arcs");
    let sketches = [bottom, top];
    for connector in &connectors.connectors {
        let points = connector
            .points
            .iter()
            .zip(sketches)
            .map(|(p, s)| profile_point(&part, s, &p.entity, p.at))
            .collect();
        let name = part.features()[at].name().clone();
        let connection = LoftConnection { points };
        let feature = LoftFeature::new(name, regions.clone(), None, vec![connection], ToolOperation::NewBody);
        part.replace(at, Feature::Loft(feature));
        part.regenerate(at).expect("the loft regenerates");
        assert_close(volumes(&part, at)[0], volume);
    }
}
