//! Tests over the part: a sketch with a rectangle extruded into a block, its names by the rules of the naming,
//! changes of the length and of the sketch, the rollback marker, previews, failures and a bug at the boundary.

use std::f64::consts::TAU;
use std::sync::{Arc, Mutex};

use pm_errors::{BugId, BugKind};
use pm_expression::VariableTable;
use pm_naming::{EntityKind, LinkKind, Name, NameBody, NameCounters, Reference, Relation, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
use pm_sketch::{
    CircleEntity, Constraint, DerivationKind, Derived, EntityGeometry, GeometricConstraint, LineEntity, OffsetSides,
    Sketch, SketchEdit, SketchRef, SketchSpace, SplitPlace, ValueConstraint,
};
use pm_topology::BodyKind;
use pm_trace::{TraceLevel, TraceRecord, TraceSink, monotonic_clock};

use pm_geometric_algorithms::prelude::*;
use pm_oriented_geometry::prelude::*;

use crate::prelude::*;
use crate::{
    BasePlane, BooleanFeature, BooleanSpec, BugFile, BugSink, EndCondition, EndObject, ExtrudeExtent, ExtrudeFeature,
    Feature, FeatureError, FeatureParameter, Located, Need, ParameterError, ParameterGeometry, ParameterLocation, Part,
    PlaneChoice, ProfileResult, ReferenceError, ReorderError, RevolveExtent, RevolveFeature, SketchFeature, State,
    ToolOperation,
};
use pm_analysis::prelude::*;

/// Collects the reproduction files and numbers them from 1.
#[derive(Default)]
pub(crate) struct Collect(Mutex<Vec<BugFile>>);

impl BugSink for Collect {
    fn write(&self, file: BugFile) -> BugId {
        let mut files = self.0.lock().expect("not poisoned");
        files.push(file);
        BugId {
            number: files.len() as u64,
        }
    }
}

/// Collects the names of the recorded features.
#[derive(Default)]
struct Records(Vec<String>);

impl TraceSink for Records {
    fn write(&mut self, record: TraceRecord) {
        self.0.push(record.feature);
    }
}

pub(crate) fn created(edit: usize) -> SketchRef {
    SketchRef::Created { edit, index: 0 }
}

/// The edits of a rectangle with its lower left corner fixed at (x, y), its width and height dimensioned: four points
/// (edits 0–3), four lines (4–7: bottom, right, top, left), horizontal and vertical (8–11), the fix (12), the width
/// (13) and the height (14).
pub(crate) fn rectangle(x: f64, y: f64, width: f64, height: f64) -> Vec<SketchEdit> {
    let corners = [(x, y), (x + width, y), (x + width, y + height), (x, y + height)];
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for i in 0..4 {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created((i + 1) % 4),
            }),
            construction: false,
        });
    }
    for (line, horizontal) in [(4, true), (5, false), (6, true), (7, false)] {
        let line = created(line);
        let constraint = if horizontal {
            GeometricConstraint::HorizontalLine { line }
        } else {
            GeometricConstraint::VerticalLine { line }
        };
        edits.push(SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(constraint),
        });
    }
    edits.push(SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(GeometricConstraint::Fix { point: created(0) }),
    });
    for (b, horizontal, value) in [(1, true, width), (3, false, height)] {
        let (a, b) = (created(0), created(b));
        let constraint = if horizontal {
            ValueConstraint::HorizontalDistance { a, b, value }
        } else {
            ValueConstraint::VerticalDistance { a, b, value }
        };
        edits.push(SketchEdit::AddConstraint {
            constraint: Constraint::Value(constraint),
        });
    }
    edits
}

/// A part with the sketch of a 20 × 10 rectangle on Top, extruded blind by 5.
pub(crate) struct Block {
    pub(crate) part: Part,
    pub(crate) sink: Arc<Collect>,
    /// The edited sketch, the start of further edits.
    sketch: Sketch,
    /// Line 1 to Line 4.
    lines: Vec<Name>,
    /// The width dimension.
    pub(crate) width: Name,
}

pub(crate) fn sketch_feature(part: &mut Part, edits: &[SketchEdit]) -> (Feature, Sketch, Vec<Vec<Name>>) {
    let name = part.new_feature_name(Token::Sketch);
    let (sketch, names) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(edits)
        .expect("the sketch solves");
    let feature = SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, sketch.clone());
    (Feature::Sketch(feature), sketch, names)
}

/// The region of the sketch at `at` as a reference.
pub(crate) fn region_reference(part: &Part, at: usize, region: usize) -> Reference {
    let state = part.state_after(at).expect("computed");
    let entry = state.sketches().last().expect("a sketch");
    Reference::new(state, entry.regions[region].name.clone()).expect("the region exists")
}

pub(crate) fn extrude(name: Name, regions: Vec<Reference>, length: f64) -> Feature {
    Feature::Extrude(ExtrudeFeature::new(
        name,
        regions,
        ExtrudeExtent::OneSide(EndCondition::Blind(length)),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    ))
}

pub(crate) fn block() -> Block {
    let sink = Arc::new(Collect::default());
    let mut part = Part::new(sink.clone());
    let (feature, sketch, names) = sketch_feature(&mut part, &rectangle(0.0, 0.0, 20.0, 10.0));
    assert_eq!(part.insert(feature), 0);
    part.regenerate(0).expect("the sketch regenerates");
    let region = region_reference(&part, 0, 0);
    let name = part.new_feature_name(Token::Extrude);
    assert_eq!(part.insert(extrude(name, vec![region], 5.0)), 1);
    part.regenerate(1).expect("the extrusion regenerates");
    Block {
        part,
        sink,
        sketch,
        lines: (4..8).map(|i| names[i][0].clone()).collect(),
        width: names[13][0].clone(),
    }
}

/// Sorted, as a set.
fn sorted(mut names: Vec<Name>) -> Vec<Name> {
    names.sort();
    names
}

/// Every name of a face, edge and vertex of the state, each sorted.
fn names(state: &State) -> (Vec<Name>, Vec<Name>, Vec<Name>) {
    let world = state.world();
    let faces = world.faces().iter().map(|(_, f)| f.name().clone()).collect();
    let edges = world
        .edges()
        .iter()
        .map(|(_, e)| e.name().expect("named").clone())
        .collect();
    let vertices = world
        .vertices()
        .iter()
        .map(|(_, v)| v.name().expect("named").clone())
        .collect();
    (sorted(faces), sorted(edges), sorted(vertices))
}

/// The largest z of the vertices of the state.
pub(crate) fn top(state: &State) -> f64 {
    state
        .world()
        .vertices()
        .iter()
        .map(|(_, v)| v.point().z)
        .fold(f64::MIN, f64::max)
}

/// The largest x of the vertices of the state.
pub(crate) fn right(state: &State) -> f64 {
    state
        .world()
        .vertices()
        .iter()
        .map(|(_, v)| v.point().x)
        .fold(f64::MIN, f64::max)
}

pub(crate) fn failure(part: &mut Part, from: usize) -> (usize, FeatureError) {
    let failure = part.regenerate(from).expect_err("the regeneration fails");
    (failure.feature, failure.error)
}

#[test]
fn a_rectangle_extrudes_into_a_named_block() {
    let block = block();
    let state = block.part.state_after(1).expect("computed");
    let world = state.world();
    assert_eq!(state.bodies().len(), 1);
    let body = world.body(state.bodies()[0]);
    assert_eq!(body.kind(), BodyKind::Solid);
    assert_eq!(world.faces().live(), 6);
    assert_eq!(world.edges().live(), 12);
    assert_eq!(world.vertices().live(), 8);

    let extrude = Name::numbered(None, Token::Extrude, 1);
    let region = state.sketches().next().expect("the sketch").regions[0].name.clone();
    let side = |i: usize| Name::created(extrude.clone(), Token::Side, vec![block.lines[i].clone()]);
    let start = Name::created(extrude.clone(), Token::Start, vec![region.clone()]);
    let end = Name::created(extrude.clone(), Token::End, vec![region]);
    assert_eq!(*body.name(), Name::created(extrude.clone(), Token::Body, vec![]));

    let mut faces: Vec<Name> = (0..4).map(side).collect();
    faces.extend([start.clone(), end.clone()]);
    let mut edges = Vec::new();
    let mut vertices = Vec::new();
    for i in 0..4 {
        let next = side((i + 1) % 4);
        edges.push(Name::edge(vec![side(i), start.clone()]));
        edges.push(Name::edge(vec![side(i), end.clone()]));
        edges.push(Name::edge(vec![side(i), next.clone()]));
        vertices.push(Name::vertex(vec![side(i), next.clone(), start.clone()]));
        vertices.push(Name::vertex(vec![side(i), next, end.clone()]));
    }
    let (faces, edges, vertices) = (sorted(faces), sorted(edges), sorted(vertices));
    assert_eq!(
        vertices.windows(2).filter(|w| w[0] == w[1]).count(),
        0,
        "the expected names are distinct"
    );
    assert_eq!(names(state), (faces, edges, vertices));

    for (f, face) in world.faces().iter() {
        assert_eq!(state.candidates(face.name(), EntityKind::Face), vec![Located::Face(f)]);
    }
    assert!(block.sink.0.lock().expect("not poisoned").is_empty());
}

#[test]
fn a_new_length_keeps_every_name() {
    let mut block = block();
    let before = names(block.part.state_after(1).expect("computed"));
    let region = block.part.features()[1].references()[0].clone();
    let name = block.part.features()[1].name().clone();
    block.part.replace(1, extrude(name, vec![region], 8.0));
    assert!(
        block.part.state_after(1).is_none(),
        "replacing drops the cache from the feature on"
    );
    block.part.regenerate(1).expect("the extrusion regenerates");
    let state = block.part.state_after(1).expect("computed");
    assert_eq!(names(state), before);
    assert!((top(state) - 8.0).abs() <= LINEAR_RESOLUTION);
}

#[test]
fn a_reference_to_the_region_survives_a_new_dimension() {
    let mut block = block();
    let before = names(block.part.state_after(1).expect("computed"));
    let (sketch, _) = block
        .sketch
        .edit(&[SketchEdit::SetValue {
            constraint: SketchRef::Name(block.width.clone()),
            value: 30.0,
        }])
        .expect("the new width solves");
    let name = block.part.features()[0].name().clone();
    let feature = SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, sketch);
    block.part.replace(0, Feature::Sketch(feature));
    block.part.regenerate(0).expect("both features regenerate");
    let state = block.part.state_after(1).expect("computed");
    assert!((right(state) - 30.0).abs() <= LINEAR_RESOLUTION);
    assert_eq!(names(state), before);

    let region = &block
        .part
        .state_after(0)
        .expect("computed")
        .sketches()
        .next()
        .expect("a sketch")
        .regions[0];
    let reference = &block.part.features()[1].references()[0];
    assert!(
        reference.name().same_node(&region.name),
        "the reference was refreshed to the name of today"
    );
}

/// Draws a second square beside the rectangle of the block, not regenerated: the sketch gains a region, and the
/// rectangle keeps its bounds, so its region keeps its name; only the split group of the names of the regions grows.
fn add_a_second_region(block: &mut Block) {
    let (sketch, _) = block
        .sketch
        .edit(&rectangle(40.0, 0.0, 10.0, 10.0))
        .expect("the second square solves");
    let name = block.part.features()[0].name().clone();
    let feature = SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, sketch.clone());
    block.part.replace(0, Feature::Sketch(feature));
    block.sketch = sketch;
}

#[test]
fn a_reference_survives_new_regions_beside_its_own() {
    let mut block = block();
    add_a_second_region(&mut block);
    block.part.regenerate(0).expect("the extrusion still finds its region");
    let state = block.part.state_after(1).expect("computed");
    assert_eq!(state.sketches().next().expect("a sketch").regions.len(), 2);
    assert_eq!(state.bodies().len(), 1, "only the rectangle is extruded");
    assert!(
        (right(state) - 20.0).abs() <= LINEAR_RESOLUTION,
        "the rectangle, not the square"
    );
}

#[test]
fn a_reference_keeps_the_name_as_its_state_carries_it() {
    let mut block = block();
    let before = block
        .part
        .state_after(0)
        .expect("computed")
        .sketches()
        .next()
        .expect("a sketch")
        .regions[0]
        .name
        .clone();
    add_a_second_region(&mut block);
    block.part.regenerate(0).expect("both features regenerate");
    let state = block.part.state_after(0).expect("computed");
    let regions = &state.sketches().next().expect("a sketch").regions;
    let now = regions
        .iter()
        .find(|r| r.name == before)
        .expect("the rectangle keeps its name")
        .name
        .clone();
    assert!(
        !now.same_node(&before),
        "the name of today has the group of two regions"
    );
    let reference = Reference::new(state, before.clone()).expect("the region exists");
    assert!(
        reference.name().same_node(&now),
        "the reference takes the name of the state, with the evidence of its regions"
    );
}

#[test]
fn the_rollback_marker_hides_the_features_behind_it() {
    let mut block = block();
    block.part.set_rollback(1);
    assert!(block.part.state_after(1).is_none());
    assert!(block.part.current().bodies().is_empty());
    assert_eq!(block.part.current().sketches().count(), 1);
    assert_eq!(block.part.first_uncomputed(), None);

    block.part.set_rollback(2);
    assert_eq!(block.part.first_uncomputed(), Some(1));
    block.part.regenerate(1).expect("regenerates");
    assert_eq!(block.part.current().bodies().len(), 1);
}

#[test]
fn a_feature_is_inserted_at_the_marker() {
    let mut block = block();
    block.part.set_rollback(1);
    let (feature, _, _) = sketch_feature(&mut block.part, &rectangle(40.0, 0.0, 5.0, 5.0));
    assert_eq!(block.part.insert(feature), 1);
    assert_eq!(block.part.rollback(), 2);
    let order: Vec<String> = block.part.features().iter().map(|f| f.name().to_text()).collect();
    assert_eq!(order, ["Sketch 1", "Sketch 2", "Extrude 1"]);
}

#[test]
fn a_preview_leaves_the_cache_alone() {
    let block = block();
    let cached = block.part.state_after(1).expect("computed").world().faces().clone();

    let preview = block.part.preview(1).expect("the preview regenerates");
    assert_eq!(preview.world().faces().live(), 6);
    assert!(
        block
            .part
            .state_after(1)
            .expect("kept")
            .world()
            .faces()
            .same_version(&cached)
    );

    let mut draft = block.part.clone();
    let region = draft.features()[1].references()[0].clone();
    let name = draft.features()[1].name().clone();
    draft.replace(1, extrude(name, vec![region], 12.0));
    draft.regenerate(1).expect("the draft regenerates");
    assert!((top(draft.state_after(1).expect("computed")) - 12.0).abs() <= LINEAR_RESOLUTION);
    let original = block.part.state_after(1).expect("kept");
    assert!(original.world().faces().same_version(&cached));
    assert!((top(original) - 5.0).abs() <= LINEAR_RESOLUTION);
    assert_eq!(block.part.revision() + 1, draft.revision());
}

#[test]
fn a_length_not_above_zero_fails_and_keeps_the_state_before() {
    let mut block = block();
    let region = block.part.features()[1].references()[0].clone();
    let name = block.part.features()[1].name().clone();
    block.part.replace(1, extrude(name, vec![region], 0.0));
    let (at, error) = failure(&mut block.part, 1);
    assert_eq!(at, 1);
    assert!(matches!(
        error,
        FeatureError::Parameter(ParameterError::LengthNotPositive { length }) if length == 0.0
    ));
    assert!(block.part.state_after(1).is_none());
    assert!(block.part.state_after(0).is_some());
}

#[test]
fn regions_of_two_sketches_fail() {
    let mut block = block();
    block.part.set_rollback(1);
    let (feature, _, _) = sketch_feature(&mut block.part, &rectangle(40.0, 0.0, 5.0, 5.0));
    block.part.insert(feature);
    block.part.set_rollback(3);
    block.part.regenerate(1).expect("regenerates");
    let regions = vec![region_reference(&block.part, 0, 0), region_reference(&block.part, 1, 0)];
    block.part.set_rollback(3);
    let name = block.part.new_feature_name(Token::Extrude);
    let at = block.part.insert(extrude(name, regions, 5.0));
    let (failed, error) = failure(&mut block.part, at);
    assert_eq!(failed, at);
    let sketches: Vec<Name> = [1, 2].map(|n| Name::numbered(None, Token::Sketch, n)).to_vec();
    assert!(matches!(
        error,
        FeatureError::Parameter(ParameterError::ProfileFromDifferentSketches(s)) if s == sketches
    ));
}

#[test]
fn a_reference_is_lost_with_its_sketch() {
    let mut block = block();
    block.part.remove(0);
    assert_eq!(block.part.rollback(), 1);
    let (at, error) = failure(&mut block.part, 0);
    assert_eq!(at, 0);
    assert!(matches!(error, FeatureError::Reference(0, ReferenceError::Lost)));
}

#[test]
fn a_reference_of_the_wrong_kind_fails() {
    let mut block = block();
    let state = block.part.state_after(1).expect("computed");
    let face = state.world().faces().iter().next().expect("a face").1.name().clone();
    let face = Reference::new(state, face).expect("the face exists");
    assert_eq!(face.kind(), EntityKind::Face);
    let name = block.part.new_feature_name(Token::Extrude);
    let at = block.part.insert(extrude(name, vec![face], 5.0));
    let (_, error) = failure(&mut block.part, at);
    assert!(matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)));
}

#[test]
fn a_feature_does_not_move_before_what_it_refers_to() {
    let mut block = block();
    let sketch = block.part.features()[0].name().clone();
    assert_eq!(block.part.move_feature(1, 0), Err(ReorderError::DependsOn(sketch)));
    let extrude = block.part.features()[1].name().clone();
    assert_eq!(block.part.move_feature(0, 1), Err(ReorderError::DependsOn(extrude)));
    assert!(block.part.state_after(1).is_some(), "a refused move changes nothing");
}

#[test]
fn two_profiles_give_two_bodies_told_apart() {
    let sink = Arc::new(Collect::default());
    let mut part = Part::new(sink);
    let mut edits = rectangle(0.0, 0.0, 10.0, 10.0);
    let shift = |r: SketchRef| match r {
        SketchRef::Created { edit, index } => SketchRef::Created { edit: edit + 15, index },
        named => named,
    };
    for edit in rectangle(20.0, 0.0, 10.0, 10.0) {
        edits.push(match edit {
            SketchEdit::AddEntity { geometry, construction } => SketchEdit::AddEntity {
                geometry: geometry.map(|r| shift(r.clone())),
                construction,
            },
            SketchEdit::AddConstraint { constraint } => SketchEdit::AddConstraint {
                constraint: constraint.map(|r| shift(r.clone()), |r| shift(r.clone())),
            },
            other => other,
        });
    }
    let (feature, _, _) = sketch_feature(&mut part, &edits);
    part.insert(feature);
    part.regenerate(0).expect("the sketch regenerates");
    let regions = vec![region_reference(&part, 0, 0), region_reference(&part, 0, 1)];
    let name = part.new_feature_name(Token::Extrude);
    part.insert(extrude(name.clone(), regions, 5.0));
    part.regenerate(1).expect("the extrusion regenerates");

    let state = part.state_after(1).expect("computed");
    assert_eq!(state.bodies().len(), 2);
    let body = Name::created(name.clone(), Token::Body, vec![]);
    let bodies: Vec<Name> = state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b).name().clone())
        .collect();
    assert_ne!(bodies[0], bodies[1]);
    assert!(bodies[0] < bodies[1], "the bodies are ordered by name");
    for b in &bodies {
        assert_eq!(b.stem(), body);
        let links = b.links();
        assert_eq!(links.len(), 1);
        assert_eq!(links[0].kind(), LinkKind::Twin);
        assert_eq!(*links[0].feature(), name);
    }
    for b in &bodies {
        let reference = Reference::new(state, b.clone()).expect("the body exists");
        let resolution = reference.resolve(state, Need::Many).expect("resolves");
        assert_eq!(resolution.hits.len(), 1, "a twin hits only itself");
    }
    assert!(matches!(Reference::new(state, body.clone()), Err(ReferenceError::Lost)));
    assert_eq!(state.world().faces().live(), 12);
    assert!(matches!(body.body(), NameBody::Created { .. }));
}

#[test]
fn a_bug_in_a_feature_is_caught_at_the_boundary() {
    let mut block = block();
    let records = Arc::new(Mutex::new(Records::default()));
    block
        .part
        .set_trace(TraceLevel::Spans, Some(records.clone()), monotonic_clock);
    let region = block.part.features()[1].references()[0].clone();
    let name = block.part.features()[1].name().clone();
    block
        .part
        .replace(1, extrude(name.clone(), vec![region], f64::INFINITY));
    let (at, error) = failure(&mut block.part, 0);
    assert_eq!(at, 1);
    let FeatureError::Internal(report) = error else {
        panic!("a bug is reported as internal, got {error:?}");
    };
    assert_eq!(report.kind, BugKind::Unspecified);
    assert_eq!(report.feature, 1);
    assert_eq!(report.id, BugId { number: 1 });
    assert!(
        block.part.state_after(0).is_some(),
        "the state before the feature is intact"
    );
    assert!(block.part.state_after(1).is_none());

    let files = block.sink.0.lock().expect("not poisoned");
    assert_eq!(files.len(), 1);
    assert_eq!(files[0].feature, 1);
    assert_eq!(files[0].features.len(), 2);
    assert_eq!(files[0].input.sketches().count(), 1);
    assert!(files[0].payload.detail.contains("finite"));
    assert_eq!(records.lock().expect("not poisoned").0, ["Sketch 1", "Extrude 1"]);
}

#[test]
fn a_suppressed_feature_does_nothing() {
    let mut block = block();
    block.part.suppress(1, true);
    block.part.regenerate(1).expect("regenerates");
    assert!(block.part.current().bodies().is_empty());
    block.part.suppress(1, false);
    block.part.regenerate(1).expect("regenerates");
    assert_eq!(block.part.current().bodies().len(), 1);
}

#[test]
fn a_hidden_sketch_keeps_its_state_and_counts_a_revision() {
    let mut block = block();
    let before = names(block.part.current());
    let revision = block.part.revision();
    block.part.hide(0, true);
    assert_eq!(block.part.hidden(), [block.part.features()[0].name()]);
    assert_eq!(block.part.first_uncomputed(), None, "hiding drops no state");
    assert_eq!(names(block.part.current()), before);
    assert_eq!(block.part.revision(), revision + 1);
    block.part.hide(0, true);
    assert_eq!(
        block.part.revision(),
        revision + 1,
        "hiding a hidden sketch changes nothing"
    );
    block.part.hide(0, false);
    assert!(block.part.hidden().is_empty());
    assert_eq!(block.part.revision(), revision + 2);
}

#[test]
#[should_panic(expected = "is a sketch or a plane feature")]
fn only_a_sketch_or_a_plane_is_hidden() {
    block().part.hide(1, true);
}

#[test]
fn a_replacement_adopts_suppression_and_hiding() {
    let mut block = block();
    block.part.hide(0, true);
    block.part.suppress(0, true);
    let Feature::Sketch(old) = &block.part.features()[0] else {
        panic!("the block starts with its sketch");
    };
    let mut new = Feature::Sketch(SketchFeature::placed(
        old.header().name().clone(),
        old.placement().clone(),
        old.sketch().clone(),
    ));
    new.adopt_settings(&block.part.features()[0]);
    let Feature::Sketch(adopted) = &new else {
        panic!("built as a sketch feature");
    };
    assert!(adopted.header().is_hidden() && adopted.header().is_suppressed());

    let mut extrusion = block.part.features()[1].clone();
    extrusion.adopt_settings(&block.part.features()[0]);
    assert!(
        extrusion.is_suppressed(),
        "suppression goes across kinds; hiding is the sketch's alone"
    );
}

#[test]
fn a_rebuild_gives_the_same_names_in_a_new_family() {
    let mut block = block();
    let before = names(block.part.current());
    let old = block.part.current().world().faces().clone();
    assert!(!block.part.needs_rebuild());
    block.part.rebuild().expect("rebuilds");
    assert_eq!(names(block.part.current()), before);
    assert!(!block.part.current().world().faces().same_family(&old));
}

#[test]
fn a_restored_part_regenerates_the_same_model_and_draws_new_numbers() {
    let block = block();
    let features: Vec<Feature> = block
        .part
        .features()
        .iter()
        .map(|f| match f {
            Feature::Extrude(e) => {
                let regions = e
                    .profile()
                    .iter()
                    .map(|r| Reference::restore(r.kind(), r.name().clone()))
                    .collect();
                Feature::Extrude(ExtrudeFeature::new(
                    e.header().name().clone(),
                    regions,
                    e.extent().clone(),
                    e.flip(),
                    e.result().clone(),
                ))
            }
            other => other.clone(),
        })
        .collect();
    let mut part = Part::restore(
        block.sink.clone(),
        features,
        2,
        block.part.counters().clone(),
        VariableTable::default(),
    )
    .expect("an empty table");
    assert_eq!(part.first_uncomputed(), Some(0));
    part.regenerate(0).expect("regenerates");
    assert_eq!(names(part.current()), names(block.part.current()));
    assert_eq!(part.new_feature_name(Token::Extrude).to_text(), "Extrude 2");
}

#[test]
#[should_panic(expected = "was drawn from the counters")]
fn a_restored_part_needs_the_counters_of_its_features() {
    let block = block();
    let _ = Part::restore(
        block.sink.clone(),
        block.part.features().to_vec(),
        2,
        NameCounters::new(),
        VariableTable::default(),
    );
}

#[test]
fn a_part_can_move_between_threads() {
    fn send_sync<T: Send + Sync>() {}
    send_sync::<Part>();
}

/// The edits of a circle of radius `r` around (x, y): its centre (edit 0) and the circle (edit 1).
pub(crate) fn circle(x: f64, y: f64, r: f64) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Circle(CircleEntity {
                center: created(0),
                radius: r,
            }),
            construction: false,
        },
    ]
}

/// The edits of an ellipse about (x, y) with the semi-axis `a` along x and `b` along y: its centre and the ends of its
/// two semi-axes (edits 0–2) and the ellipse (3).
pub(crate) fn ellipse(x: f64, y: f64, a: f64, b: f64) -> Vec<SketchEdit> {
    ellipse_about(Vec2::new(x, y), Vec2::new(a, 0.0), Vec2::new(0.0, b))
}

/// The edits of the ellipse about `center` with the semi-axes `major` and `minor`, perpendicular, `major` the longer:
/// its centre and the ends of its two semi-axes (edits 0–2) and the ellipse (3), whose parameter starts at the end of
/// `major`.
pub(crate) fn ellipse_about(center: Vec2, major: Vec2, minor: Vec2) -> Vec<SketchEdit> {
    let point = |p: Vec2| SketchEdit::AddPoint {
        position: p.with_z(0.0),
    };
    vec![
        point(center),
        point(center + major),
        point(center + minor),
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Ellipse(pm_sketch::EllipseEntity {
                center: created(0),
                major: created(1),
                minor: created(2),
            }),
            construction: false,
        },
    ]
}

/// The reference to a face of the state at `at` whose name has the role `role`.
pub(crate) fn face_reference(part: &Part, at: usize, role: Token) -> Reference {
    let state = part.state_after(at).expect("computed");
    let face = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .find(|n| matches!(n.body(), NameBody::Created { role: r, .. } if *r == role))
        .expect("a face with the role");
    Reference::new(state, face).expect("the face exists")
}

/// Inserts a sketch on `placement` with `edits` at the marker and regenerates it; returns its index.
pub(crate) fn sketch_on(part: &mut Part, placement: PlaneChoice, edits: &[SketchEdit]) -> usize {
    let name = part.new_feature_name(Token::Sketch);
    let (sketch, _) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(edits)
        .expect("the sketch solves");
    let at = part.insert(Feature::Sketch(SketchFeature::new(name, placement, false, sketch)));
    part.regenerate(at).expect("the sketch regenerates");
    at
}

/// Inserts an extrusion of the first region of the sketch at `sketch` and regenerates it; returns its index.
pub(crate) fn extrude_with(
    part: &mut Part,
    sketch: usize,
    extent: ExtrudeExtent,
    flip: bool,
) -> Result<usize, FeatureError> {
    let region = region_reference(part, sketch, 0);
    let name = part.new_feature_name(Token::Extrude);
    let feature = ExtrudeFeature::new(
        name,
        vec![region],
        extent,
        flip,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    let at = part.insert(Feature::Extrude(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The smallest and the largest z of the vertices of the newest body of the state.
pub(crate) fn heights_of_last(state: &State) -> (f64, f64) {
    let body = *state.bodies().last().expect("a body");
    let world = state.world();
    world
        .body(body)
        .faces()
        .flat_map(|f| {
            f.lanes()
                .filter_map(|l| l.start_vertex())
                .map(|v| v.point().z)
                .collect::<Vec<_>>()
        })
        .fold((f64::MAX, f64::MIN), |(lo, hi), z| (lo.min(z), hi.max(z)))
}

pub(crate) fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= LINEAR_RESOLUTION
}

/// The distance of `point` from the nearest face of `state` that `feature` created in the role `role`, each face
/// within the range of its parameters, so that a point on the plane of a cap but outside of it does not count.
pub(crate) fn distance_to_role(state: &State, feature: &Name, role: Token, point: Vec3) -> f64 {
    let world = state.world();
    world
        .faces()
        .iter()
        .filter(|(_, f)| {
            matches!(f.name().body(), NameBody::Created { role: r, .. } if *r == role)
                && f.name().features().contains(feature)
        })
        .map(|(id, _)| {
            let face = world.face(id);
            face.surface().project(point, face.uv_box()).1
        })
        .fold(f64::INFINITY, f64::min)
}

/// The locations of the parameters of the feature at `at`, in the state before it.
pub(crate) fn locations_at(part: &Part, at: usize) -> Vec<ParameterLocation> {
    let input = part.state_before(at).expect("the input is computed");
    part.features()[at]
        .parameter_locations(input)
        .expect("the references resolve")
}

#[test]
fn the_point_at_each_length_lies_on_the_cap_where_its_side_ends() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 4.0, 4.0),
    );
    let one = ExtrudeExtent::OneSide(EndCondition::Blind(3.0));
    let two = ExtrudeExtent::TwoSides {
        first: EndCondition::Blind(3.0),
        second: EndCondition::Blind(2.0),
    };
    let cases = [
        (one, vec![(FeatureParameter::Extent, 3.0, Token::End)]),
        (
            two,
            vec![
                (FeatureParameter::First, 3.0, Token::End),
                (FeatureParameter::Second, 2.0, Token::Start),
            ],
        ),
        (
            ExtrudeExtent::Symmetric(6.0),
            vec![(FeatureParameter::Extent, 6.0, Token::End)],
        ),
    ];
    for (extent, expected) in cases {
        for flip in [false, true] {
            part.set_rollback(at + 1);
            let extruded = extrude_with(&mut part, at, extent.clone(), flip).expect("extrudes");
            let locations = locations_at(&part, extruded);
            let state = part.state_after(extruded).expect("computed");
            let feature = part.features()[extruded].name();
            assert_eq!(locations.len(), expected.len(), "{extent:?}");
            for (location, &(parameter, value, role)) in locations.iter().zip(&expected) {
                assert_eq!(location.parameter, parameter);
                let ParameterGeometry::Linear { frame, .. } = location.geometry else {
                    panic!("a length lies on a line");
                };
                assert!(
                    (frame.origin() - Vec3::new(2.0, 2.0, 0.0)).length() < LINEAR_RESOLUTION,
                    "the middle"
                );
                let point = location.geometry.point(value);
                let distance = distance_to_role(state, feature, role, point);
                assert!(distance < LINEAR_RESOLUTION, "{extent:?} flip {flip}: {distance}");
            }
        }
    }
}

#[test]
fn a_sketch_on_a_face_lies_in_its_plane() {
    let mut block = block();
    let top_face = face_reference(&block.part, 1, Token::End);
    let at = sketch_on(
        &mut block.part,
        PlaneChoice::On(top_face),
        &rectangle(2.0, 2.0, 4.0, 4.0),
    );
    let state = block.part.state_after(at).expect("computed");
    let frame = *state.sketches().last().expect("the sketch").sketch.frame();
    assert_eq!(frame.origin(), Vec3::new(0.0, 0.0, 5.0));
    assert_eq!((frame.x(), frame.z()), (Vec3::X, Vec3::Z));
    let extruded = extrude_with(
        &mut block.part,
        at,
        ExtrudeExtent::OneSide(EndCondition::Blind(3.0)),
        false,
    );
    let state = block.part.state_after(extruded.expect("extrudes")).expect("computed");
    assert_eq!(state.bodies().len(), 2);
    let (low, high) = heights_of_last(state);
    assert!(near(low, 5.0) && near(high, 8.0));
}

#[test]
fn a_sketch_on_a_curved_face_fails() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let at = extrude_with(&mut part, at, ExtrudeExtent::OneSide(EndCondition::Blind(4.0)), false).expect("extrudes");
    let mantle = face_reference(&part, at, Token::Side);
    let name = part.new_feature_name(Token::Sketch);
    let sketch = Sketch::new(name.clone(), BasePlane::Top.frame(false));
    let placement = PlaneChoice::On(mantle.clone());
    let at = part.insert(Feature::Sketch(SketchFeature::new(name, placement, false, sketch)));
    let (_, error) = failure(&mut part, at);
    assert!(matches!(
        error,
        FeatureError::Parameter(ParameterError::NotPlanarFace { face }) if face == *mantle.name()
    ));
}

#[test]
fn an_extrusion_ends_up_to_a_vertex() {
    let mut block = block();
    let state = block.part.state_after(1).expect("computed");
    let (_, corner) = state
        .world()
        .vertices()
        .iter()
        .find(|(_, v)| v.point().z > 1.0)
        .expect("a vertex on the top");
    let vertex = Reference::new(state, corner.name().expect("named").clone()).expect("the vertex exists");
    let at = sketch_on(
        &mut block.part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(40.0, 0.0, 5.0, 5.0),
    );
    let up = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Vertex(vertex.clone())));
    let extruded = extrude_with(&mut block.part, at, up.clone(), false).expect("extrudes");
    let (low, high) = heights_of_last(block.part.state_after(extruded).expect("computed"));
    assert!(near(low, 0.0) && near(high, 5.0));
    assert!(
        matches!(
            locations_at(&block.part, extruded).as_slice(),
            [crate::ParameterLocation {
                geometry: crate::ParameterGeometry::Direction { .. },
                ..
            }]
        ),
        "an end up to a vertex shows its direction alone"
    );

    block.part.set_rollback(extruded);
    let wrong = extrude_with(&mut block.part, at, up, true).expect_err("the vertex lies behind the sketch");
    assert!(matches!(
        wrong,
        FeatureError::Parameter(ParameterError::EndOnWrongSide { vertex: v, distance })
            if v == *vertex.name() && near(distance, -5.0)
    ));
}

#[test]
fn an_extrusion_up_to_a_vertex_in_the_plane_of_its_sketch_has_no_length() {
    let mut block = block();
    let state = block.part.state_after(1).expect("computed");
    let (_, floor) = state
        .world()
        .vertices()
        .iter()
        .find(|(_, v)| v.point().z.abs() < 1e-9)
        .expect("a vertex on the bottom");
    let in_plane = Reference::new(state, floor.name().expect("named").clone()).expect("the vertex exists");
    let at = sketch_on(
        &mut block.part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(40.0, 0.0, 5.0, 5.0),
    );
    let up = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Vertex(in_plane.clone())));
    let flat = extrude_with(&mut block.part, at, up, false).expect_err("no length to extrude");
    assert!(matches!(
        flat,
        FeatureError::Parameter(ParameterError::EndInSketchPlane { vertex: v }) if v == *in_plane.name()
    ));
}

#[test]
fn two_sides_and_symmetric_extents_reach_both_ways() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 4.0, 4.0),
    );
    let two = ExtrudeExtent::TwoSides {
        first: EndCondition::Blind(3.0),
        second: EndCondition::Blind(2.0),
    };
    let extruded = extrude_with(&mut part, at, two, false).expect("extrudes");
    let (low, high) = heights_of_last(part.state_after(extruded).expect("computed"));
    assert!(near(low, -2.0) && near(high, 3.0));

    let symmetric = extrude_with(&mut part, at, ExtrudeExtent::Symmetric(6.0), true).expect("extrudes");
    let (low, high) = heights_of_last(part.state_after(symmetric).expect("computed"));
    assert!(near(low, -3.0) && near(high, 3.0));

    let negative = extrude_with(&mut part, at, ExtrudeExtent::Symmetric(-1.0), false).expect_err("fails");
    assert!(matches!(
        negative,
        FeatureError::Parameter(ParameterError::LengthNotPositive { length }) if length == -1.0
    ));
}

#[test]
fn every_object_of_a_state_is_located_by_its_name() {
    let block = block();
    let state = block.part.state_after(1).expect("computed");
    let world = state.world();
    let body = state.bodies()[0];
    let mut objects = vec![Located::Body(body), Located::Sketch(0), Located::Region(0, 0)];
    objects.extend(world.faces().iter().map(|(f, _)| Located::Face(f)));
    objects.extend(world.edges().iter().map(|(e, _)| Located::Edge(e)));
    objects.extend(world.vertices().iter().map(|(v, _)| Located::Vertex(v)));
    let entry = state.sketches().next().expect("the sketch");
    objects.extend(entry.sketch.entities().map(|(e, _)| Located::SketchEntity(0, e)));
    for object in objects {
        let name = state.name_of(object);
        assert_eq!(state.locate(&name), Some(object));
        assert!(state.candidates(&name, object.kind()).contains(&object));
        let reference = Reference::new(state, name).expect("the object exists");
        assert_eq!(reference.kind(), object.kind());
        let resolution = reference.resolve(state, Need::One).expect("resolves");
        assert_eq!(resolution.hits, vec![object]);
        assert!(!resolution.matched);
        assert_eq!(
            reference.refreshed(state, &resolution),
            None,
            "the same name needs no refresh"
        );
    }
}

#[test]
fn the_geometry_is_the_same_only_for_shared_geometry() {
    let block = block();
    let state = block.part.state_after(1).expect("computed");
    let faces: Vec<Located> = state.world().faces().iter().map(|(f, _)| Located::Face(f)).collect();
    assert!(state.same_geometry(&faces[..1]));
    assert!(state.same_geometry(&[faces[0], faces[0]]));
    assert!(!state.same_geometry(&faces[..2]));
    assert!(!state.same_geometry(&[faces[0], Located::Body(state.bodies()[0])]));
}

#[test]
fn the_location_is_measured_in_the_frame_of_the_smallest_sketch() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &rectangle(0.0, 0.0, 4.0, 2.0),
    );
    let at = extrude_with(&mut part, at, ExtrudeExtent::OneSide(EndCondition::Blind(3.0)), false).expect("extrudes");
    let state = part.state_after(at).expect("computed");
    let body = state.name_of(Located::Body(state.bodies()[0]));
    assert_eq!(
        state.frame_of(&body),
        pm_numerics::Transform::IDENTITY,
        "the name of a body names no sketch"
    );
    let face = face_reference(&part, at, Token::Side).name().clone();
    let frame = state.frame_of(&face);
    let sketch_frame = BasePlane::Front.frame(false);
    let p = Vec3::new(1.0, 2.0, 3.0);
    assert!(frame.apply_point(p).dist(sketch_frame.local(p)) <= LINEAR_RESOLUTION);
    let bounds = state.bounding_box(&body, &face).expect("the body has a box");
    assert!(bounds.min.dist(Vec3::ZERO) <= LINEAR_RESOLUTION);
    assert!(bounds.max.dist(Vec3::new(4.0, 2.0, 3.0)) <= LINEAR_RESOLUTION);
    let none = Name::numbered(None, Token::Import, 1);
    assert_eq!(state.frame_of(&none), pm_numerics::Transform::IDENTITY);
    assert_eq!(state.bounding_box(&none, &none), None);
}

#[test]
fn the_neighbourhood_of_a_side_face_is_its_neighbours() {
    let block = block();
    let state = block.part.state_after(1).expect("computed");
    let world = state.world();
    let side = |i: usize| {
        let name = Name::created(
            Name::numbered(None, Token::Extrude, 1),
            Token::Side,
            vec![block.lines[i].clone()],
        );
        state.locate(&name).expect("the side face")
    };
    let caps: Vec<Name> = world
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .filter(|n| matches!(n.body(), NameBody::Created { role, .. } if *role != Token::Side))
        .collect();
    let mut expected = vec![state.name_of(side(1)), state.name_of(side(3))];
    expected.extend(caps);
    assert_eq!(crate::Namer::around_of(state, side(0)), sorted(expected));
    let around_body = crate::Namer::around_of(state, Located::Body(state.bodies()[0]));
    assert_eq!(around_body.len(), 6);
}

/// The edit that adds a derivation of kind `Convert` from `sources`, yielding nothing yet: the sketch feature brings
/// it up to date with the model when it regenerates.
pub(crate) fn convert(sources: Vec<Reference>, construction: bool) -> SketchEdit {
    SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources,
        construction,
        derived: Derived::default(),
    }
}

/// A conversion of `sources` into a sketch on Top with what it yields in the state after `at`, as a session adds it:
/// the sketch holds the yielded objects under their names, and a later regeneration brings them up to date.
pub(crate) fn convert_now(part: &Part, at: usize, sources: Vec<Reference>) -> SketchEdit {
    let state = part.state_after(at).expect("computed");
    let hits: Vec<Located> = sources
        .iter()
        .flat_map(|r| r.resolve(state, Need::Many).expect("resolves").hits)
        .collect();
    let frame = BasePlane::Top.frame(false);
    let derived = state
        .derived(DerivationKind::Convert, &hits, &frame, SketchSpace::Planar, None)
        .expect("the sources convert");
    SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources,
        construction: false,
        derived,
    }
}

/// The solved sketch of the sketch feature at `at`.
pub(crate) fn solved_sketch(part: &Part, at: usize) -> Sketch {
    let state = part.state_after(at).expect("computed");
    let name = part.features()[at].name();
    state.sketch(name).expect("the sketch").sketch.clone()
}

/// The name of the point of `sketch` at (x, y), other than the origin.
fn point_at(sketch: &Sketch, x: f64, y: f64) -> Name {
    sketch
        .points()
        .filter(|&(id, _)| id != sketch.origin())
        .find(|(_, p)| p.position.dist(Vec3::new(x, y, 0.0)) <= LINEAR_RESOLUTION)
        .map(|(_, p)| p.name.clone())
        .expect("a point there")
}

/// The name of the entity of `sketch` a derivation yielded whose middle lies at (x, y).
fn derived_at(sketch: &Sketch, x: f64, y: f64) -> Name {
    let middle = |name: &Name| {
        let curve = sketch.named_curve(name).expect("an entity").expect("a curve");
        pm_geometry::CurveEval::eval(&curve.curve, 0.5 * (curve.t0 + curve.t1))
    };
    sketch
        .entities()
        .filter(|(_, e)| e.is_taken())
        .map(|(_, e)| e.name.clone())
        .find(|name| middle(name).dist(Vec3::new(x, y, 0.0)) <= LINEAR_RESOLUTION)
        .expect("a derived entity there")
}

#[test]
fn the_images_of_the_pieces_of_an_entity_keep_their_ranks_when_a_line_of_an_earlier_name_is_drawn_onto_one() {
    // The rectangle [0, 20] × [0, 10] with its lower line split at x = 10, whose pieces' names sort after those of new
    // lines, and a line x = 15 across it: the right piece bounds both regions, its images of [10, 15] and [15, 20]
    // ranked along it. Both regions are converted into a second sketch.
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut edits = rectangle(0.0, 0.0, 20.0, 10.0);
    let split = edits.len();
    edits.push(SketchEdit::Split {
        entity: created(4),
        at: SplitPlace::Nearest(Vec3::new(10.0, 0.0, 0.0)),
    });
    let across = edits.len();
    edits.extend([
        SketchEdit::AddPoint {
            position: Vec3::new(15.0, 0.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(15.0, 10.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(across),
                end: created(across + 1),
            }),
            construction: false,
        },
    ]);
    let (feature, sketch, names) = sketch_feature(&mut part, &edits);
    let source = part.insert(feature);
    part.regenerate(source).expect("the sketch regenerates");
    let regions = (0..2).map(|r| region_reference(&part, source, r)).collect();
    let conversion = convert_now(&part, source, regions);
    let image = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &[conversion]);
    let before = solved_sketch(&part, image);
    let ranked = [(12.5, 0.0), (17.5, 0.0)].map(|(x, y)| derived_at(&before, x, y));
    assert_ne!(ranked[0], ranked[1]);
    // A line drawn onto the stretch [15, 20] of the right piece: its name sorts first, so the stretch is a piece of
    // the line before it is one of the right piece. It is a piece of both: the right piece keeps two pieces, and each
    // image keeps its name and its rank.
    let line = SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: SketchRef::Name(names[across][0].clone()),
            end: SketchRef::Name(names[1][0].clone()),
        }),
        construction: false,
    };
    let (drawn, created) = sketch.edit(&[line]).expect("the sketch solves");
    assert!(created[0][0] < names[split][1], "the line drawn sorts before the piece");
    let first = part.features()[source].name().clone();
    part.replace(
        source,
        Feature::Sketch(SketchFeature::new(
            first,
            PlaneChoice::Base(BasePlane::Top),
            false,
            drawn,
        )),
    );
    part.regenerate(source).expect("every feature regenerates");
    let after = solved_sketch(&part, image);
    assert_eq!(
        [(12.5, 0.0), (17.5, 0.0)].map(|(x, y)| derived_at(&after, x, y)),
        ranked
    );
}

#[test]
fn what_lies_beside_the_plane_of_a_sketch_is_measured_nearest_and_farthest_over_its_range() {
    // A block of height 5 on Top.
    let block = block();
    let state = block.part.state_after(1).expect("computed");
    let ground = BasePlane::Top.frame(false);
    let raised = |z: f64| pm_geometry::Frame::new(Vec3::Z * z, Vec3::Z, Vec3::X).expect("a frame");
    let world = state.world();
    let edges = || world.edges().iter().map(|(id, _)| id);
    let measured =
        |frame: &pm_geometry::Frame, edge| state.beside_plane(&[Located::Edge(edge)], frame).expect("an edge");
    let close = |found: Option<[f64; 2]>, expected: [f64; 2]| {
        let found = found.expect("beside the plane");
        found
            .iter()
            .zip(expected)
            .all(|(a, b)| (a - b).abs() <= LINEAR_RESOLUTION)
    };
    let mut counted = [0; 3];
    for edge in edges() {
        let [a, b] = [world.edge(edge).start(), world.edge(edge).end()].map(|v| v.expect("open").point().z);
        let from_ground = measured(&ground, edge);
        if near(a, 0.0) && near(b, 0.0) {
            counted[0] += 1;
            assert_eq!(from_ground, None, "it lies in the plane");
        } else if near(a, b) {
            counted[1] += 1;
            assert!(close(from_ground, [5.0, 5.0]) && close(measured(&raised(5.0 + 0.0373), edge), [0.0373; 2]));
        } else {
            counted[2] += 1;
            assert!(
                close(from_ground, [0.0, 5.0]) && close(measured(&raised(2.0), edge), [0.0, 3.0]),
                "crosses it"
            );
            assert!(close(measured(&raised(7.0), edge), [2.0, 7.0]), "all on one side");
        }
    }
    assert_eq!(counted, [4, 4, 4]);
    // Several objects together: the nearest and the farthest of all.
    let all: Vec<Located> = edges().map(Located::Edge).collect();
    assert!(close(
        state.beside_plane(&all, &raised(7.0)).expect("edges"),
        [2.0, 7.0]
    ));
    assert_eq!(state.beside_plane(&[], &ground).expect("nothing to measure"), None);
}

#[test]
fn converting_the_top_face_gives_its_outline_as_a_region_on_it() {
    let mut block = block();
    let top_face = face_reference(&block.part, 1, Token::End);
    let at = sketch_on(
        &mut block.part,
        PlaneChoice::On(top_face.clone()),
        &[convert(vec![top_face], false)],
    );
    let sketch = solved_sketch(&block.part, at);
    assert_eq!(sketch.entities().count(), 4);
    // The origin and the four corners, each shared by the two sides that meet there.
    assert_eq!(sketch.points().count(), 5);
    assert!(sketch.entities().all(|(_, e)| e.is_taken() && !e.construction));
    point_at(&sketch, 20.0, 10.0);
    let extruded = extrude_with(
        &mut block.part,
        at,
        ExtrudeExtent::OneSide(EndCondition::Blind(2.0)),
        false,
    );
    let state = block.part.state_after(extruded.expect("extrudes")).expect("computed");
    let (low, high) = heights_of_last(state);
    assert!(near(low, 5.0) && near(high, 7.0));
}

#[test]
fn a_dimension_to_converted_geometry_follows_the_model() {
    let mut block = block();
    let top_face = face_reference(&block.part, 1, Token::End);
    let at = sketch_on(
        &mut block.part,
        PlaneChoice::Base(BasePlane::Top),
        &[convert(vec![top_face], true)],
    );
    // A point 5 to the right of the corner (20, 0) of the block.
    let corner = point_at(&solved_sketch(&block.part, at), 20.0, 0.0);
    let (dimensioned, _) = solved_sketch(&block.part, at)
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(24.0, 3.0, 0.0),
            },
            SketchEdit::AddConstraint {
                constraint: Constraint::Value(ValueConstraint::HorizontalDistance {
                    a: SketchRef::Name(corner),
                    b: created(0),
                    value: 5.0,
                }),
            },
        ])
        .expect("solves");
    let name = block.part.features()[at].name().clone();
    let feature = SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, dimensioned);
    block.part.replace(at, Feature::Sketch(feature));
    block.part.regenerate(at).expect("the sketch regenerates");
    point_at(&solved_sketch(&block.part, at), 25.0, 3.0);
    // The block grows to 30 wide: the corner moves, and the point with it.
    let (wider, _) = block
        .sketch
        .edit(&[SketchEdit::SetValue {
            constraint: SketchRef::Name(block.width.clone()),
            value: 30.0,
        }])
        .expect("the new width solves");
    let first = block.part.features()[0].name().clone();
    let feature = SketchFeature::new(first, PlaneChoice::Base(BasePlane::Top), false, wider);
    block.part.replace(0, Feature::Sketch(feature));
    block.part.regenerate(0).expect("every feature regenerates");
    let sketch = solved_sketch(&block.part, at);
    point_at(&sketch, 30.0, 0.0);
    point_at(&sketch, 35.0, 3.0);
}

#[test]
fn a_derivation_whose_source_is_lost_fails_its_sketch() {
    let mut block = block();
    let top_face = face_reference(&block.part, 1, Token::End);
    let at = sketch_on(
        &mut block.part,
        PlaneChoice::Base(BasePlane::Top),
        &[convert(vec![top_face], true)],
    );
    block.part.suppress(1, true);
    let (failed, error) = failure(&mut block.part, 1);
    assert_eq!(failed, at);
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::Lost)),
        "{error:?}"
    );
}

#[test]
fn a_derivation_takes_only_objects_with_geometry() {
    let mut block = block();
    let state = block.part.state_after(1).expect("computed");
    let body = Reference::new(state, state.world().body(state.bodies()[0]).name().clone()).expect("the body exists");
    let name = block.part.new_feature_name(Token::Sketch);
    let (sketch, _) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(&[convert(vec![body], true)])
        .expect("the sketch solves");
    let at = block.part.insert(Feature::Sketch(SketchFeature::new(
        name,
        PlaneChoice::Base(BasePlane::Top),
        false,
        sketch,
    )));
    let (failed, error) = failure(&mut block.part, at);
    assert_eq!(failed, at);
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)),
        "{error:?}"
    );
}

/// The edits of the rectangle 20 × 10 of [`rectangle`] with a line from below its bottom side up into it, (10, −5) to
/// (10, 5) (edits 15–17): it bounds no region, but divides the bottom side at (10, 0).
fn rectangle_with_a_bridge() -> Vec<SketchEdit> {
    let mut edits = rectangle(0.0, 0.0, 20.0, 10.0);
    for (x, y) in [(10.0, -5.0), (10.0, 5.0)] {
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        });
    }
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(15),
            end: created(16),
        }),
        construction: false,
    });
    edits
}

#[test]
fn a_region_of_another_sketch_is_projected_as_the_pieces_of_its_loops() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let first = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &rectangle_with_a_bridge());
    let region = region_reference(&part, first, 0);
    let at = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &[convert(vec![region], false)],
    );
    let sketch = solved_sketch(&part, at);
    // The two pieces of the bottom side beside the node of the line, the right, top and left sides; not the line,
    // which bounds no region.
    assert_eq!(sketch.entities().count(), 5);
    assert!(sketch.entities().all(|(_, e)| e.is_taken()));
    // The origin, the four corners and the node on the bottom side, each once.
    assert_eq!(sketch.points().count(), 6);
    for (x, y) in [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (20.0, 10.0), (0.0, 10.0)] {
        point_at(&sketch, x, y);
    }
    // The pieces of one side are told apart by their rank along it, both from the side.
    let first_name = part.features()[first].name().clone();
    let bottom = Name::numbered(Some(first_name), Token::Line, 1);
    let bottom = std::slice::from_ref(&bottom);
    let from_bottom = |n: &Name| matches!(n.stem().body(), NameBody::Created { sources, .. } if sources == bottom);
    let from_bottom: Vec<Name> = sketch
        .entities()
        .map(|(_, e)| e.name.clone())
        .filter(|n| from_bottom(n))
        .collect();
    assert_eq!(from_bottom.len(), 2);
    assert_ne!(from_bottom[0], from_bottom[1]);
    // The region of the projection is the rectangle again.
    let regions = sketch.regions().expect("regions");
    assert_eq!(regions.len(), 1);
    assert!((regions[0].loops[0].signed_area().expect("converges") - 200.0).abs() < 1e-9);
}

#[test]
fn neighbouring_regions_projected_together_share_their_common_edge_and_corners() {
    // The rectangle halved by a line from (10, 0) to (10, 10): two regions.
    let mut edits = rectangle(0.0, 0.0, 20.0, 10.0);
    for (x, y) in [(10.0, 0.0), (10.0, 10.0)] {
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        });
    }
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(15),
            end: created(16),
        }),
        construction: false,
    });
    let mut part = Part::new(Arc::new(Collect::default()));
    let first = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let both = vec![region_reference(&part, first, 0), region_reference(&part, first, 1)];
    let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &[convert(both, false)]);
    let sketch = solved_sketch(&part, at);
    // The halves of the bottom and the top, the right and the left side and the middle line once.
    assert_eq!(sketch.entities().count(), 7);
    assert_eq!(sketch.points().count(), 7);
    assert_eq!(sketch.regions().expect("regions").len(), 2);
    // One half alone: its four sides and corners.
    let left = region_reference(&part, first, 0);
    let one = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &[convert(vec![left], false)],
    );
    let half = solved_sketch(&part, one);
    assert_eq!(half.entities().count(), 4);
    assert_eq!(half.points().count(), 5);
}

#[test]
fn an_entity_of_another_sketch_is_projected_with_its_points() {
    let mut block = block();
    let top_face = face_reference(&block.part, 1, Token::End);
    let state = block.part.state_after(1).expect("computed");
    let bottom = Reference::new(state, block.lines[0].clone()).expect("the line exists");
    assert_eq!(bottom.kind(), EntityKind::SketchEntity);
    let at = sketch_on(
        &mut block.part,
        PlaneChoice::On(top_face),
        &[convert(vec![bottom], true)],
    );
    let sketch = solved_sketch(&block.part, at);
    assert_eq!(sketch.entities().count(), 1);
    let start = point_at(&sketch, 0.0, 0.0);
    let NameBody::Created { role, sources, .. } = start.body() else {
        panic!("a yielded point");
    };
    assert_eq!(*role, Token::Projected);
    assert_eq!(sources[0].to_text(), "Sketch 1 / SketchPoint 1");
    point_at(&sketch, 20.0, 0.0);
}

#[test]
fn a_circular_edge_seen_edge_on_becomes_the_segment_it_covers() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let cylinder = extrude_with(
        &mut part,
        sketch,
        ExtrudeExtent::OneSide(EndCondition::Blind(4.0)),
        false,
    )
    .expect("extrudes");
    let top_face = face_reference(&part, cylinder, Token::End);
    let at = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &[convert(vec![top_face], true)],
    );
    let sketch = solved_sketch(&part, at);
    let (_, line) = sketch.entities().next().expect("the image of the rim");
    let l = line.geometry.line();
    let (a, b) = (sketch.point(l.start).position, sketch.point(l.end).position);
    // On Front, x is the x of the world and y its z: the rim at height 4 covers x from −3 to 3.
    assert!(near(a.x.min(b.x), -3.0) && near(a.x.max(b.x), 3.0) && near(a.y, 4.0) && near(b.y, 4.0));
}

#[test]
fn the_top_face_offset_outward_has_round_corners_and_bounds_a_region() {
    let mut block = block();
    let top_face = face_reference(&block.part, 1, Token::End);
    let at = sketch_on(
        &mut block.part,
        PlaneChoice::On(top_face.clone()),
        &[SketchEdit::AddDerivation {
            kind: DerivationKind::offset(2.0, OffsetSides::AwayFromAreas).expect("a distance"),
            sources: vec![top_face],
            construction: false,
            derived: Derived::default(),
        }],
    );
    let sketch = solved_sketch(&block.part, at);
    let arcs = sketch
        .entities()
        .filter(|(_, e)| matches!(e.geometry, EntityGeometry::Arc(_)))
        .count();
    assert_eq!((sketch.entities().count(), arcs), (8, 4));
    // The side along x lies 2 below the block, from (0, −2) to (20, −2), and the region extrudes.
    point_at(&sketch, 0.0, -2.0);
    point_at(&sketch, 20.0, -2.0);
    let state = block.part.state_after(at).expect("computed");
    assert_eq!(state.sketches().last().expect("the sketch").regions.len(), 1);
}

#[test]
fn the_region_under_the_block_offset_outward_is_the_offset_of_its_cap() {
    // The region of the sketch of the block stands for its edges as the cap of the block does: the same outline.
    let mut block = block();
    let region = region_reference(&block.part, 0, 0);
    let at = sketch_on(
        &mut block.part,
        PlaneChoice::Base(BasePlane::Top),
        &[SketchEdit::AddDerivation {
            kind: DerivationKind::offset(2.0, OffsetSides::AwayFromAreas).expect("a distance"),
            sources: vec![region],
            construction: false,
            derived: Derived::default(),
        }],
    );
    let sketch = solved_sketch(&block.part, at);
    let arcs = sketch
        .entities()
        .filter(|(_, e)| matches!(e.geometry, EntityGeometry::Arc(_)))
        .count();
    assert_eq!((sketch.entities().count(), arcs), (8, 4));
    point_at(&sketch, 0.0, -2.0);
    point_at(&sketch, 20.0, -2.0);
}

/// The middles of the lines a sketch at `placement` has of the offset of `sources` by 1, away from them.
fn middles_of_offset(part: &mut Part, placement: PlaneChoice, sources: Vec<Reference>) -> Vec<Vec3> {
    let edit = SketchEdit::AddDerivation {
        kind: DerivationKind::offset(1.0, OffsetSides::AwayFromAreas).expect("a distance"),
        sources,
        construction: false,
        derived: Derived::default(),
    };
    let at = sketch_on(part, placement, &[edit]);
    let sketch = solved_sketch(part, at);
    let lines = sketch.entities().filter_map(|(_, e)| match &e.geometry {
        EntityGeometry::Line(l) => Some((sketch.point(l.start).position + sketch.point(l.end).position) * 0.5),
        _ => None,
    });
    let middles = lines.collect();
    part.remove(at);
    middles
}

/// True if one of `middles` is (x, y).
fn has_middle(middles: &[Vec3], x: f64, y: f64) -> bool {
    middles
        .iter()
        .any(|m| m.dist(Vec3::new(x, y, 0.0)) <= LINEAR_RESOLUTION)
}

#[test]
fn the_offset_of_two_regions_goes_away_from_the_region_of_each_edge() {
    // Two rectangles side by side, 4 by 6 each, with the line between them at x = 4.
    let mut edits = rectangle(0.0, 0.0, 8.0, 6.0);
    let first = edits.len();
    for y in [0.0, 6.0] {
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(4.0, y, 0.0),
        });
    }
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(first),
            end: created(first + 1),
        }),
        construction: false,
    });
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let state = part.state_after(at).expect("computed");
    let regions = &state.sketches().last().expect("a sketch").regions;
    assert_eq!(regions.len(), 2);
    let left = usize::from(regions[0].bounding_box.min.x > 1.0);
    for (order, between) in [([left, 1 - left], 5.0), ([1 - left, left], 3.0)] {
        let sources = order.map(|region| region_reference(&part, at, region)).to_vec();
        let middles = middles_of_offset(&mut part, PlaneChoice::Base(BasePlane::Top), sources);
        // The outline outward, and the line between them away from the region taken first.
        for (x, y) in [
            (2.0, -1.0),
            (6.0, -1.0),
            (2.0, 7.0),
            (6.0, 7.0),
            (-1.0, 3.0),
            (9.0, 3.0),
            (between, 3.0),
        ] {
            assert!(has_middle(&middles, x, y), "({x}, {y}) of {order:?}: {middles:?}");
        }
        assert_eq!(middles.len(), 7);
    }
}

#[test]
fn a_face_seen_edge_on_does_not_decide_the_side_of_an_offset() {
    // The side of the block along x, which Top sees edge-on, and its lid, in either order: their common edge goes away
    // from the lid.
    let mut block = block();
    let lid = face_reference(&block.part, 1, Token::End);
    let state = block.part.state_after(1).expect("computed");
    let side = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .find(|name| {
            let Some(Located::Face(face)) = state.locate(name) else {
                panic!("a face")
            };
            state
                .world()
                .face(face)
                .lanes()
                .all(|lane| lane.start_vertex().is_some_and(|v| near(v.point().y, 0.0)))
        });
    let side = Reference::new(state, side.expect("the side along x")).expect("a face");
    for sources in [vec![side.clone(), lid.clone()], vec![lid, side]] {
        let middles = middles_of_offset(&mut block.part, PlaneChoice::Base(BasePlane::Top), sources);
        for (x, y) in [(10.0, -1.0), (10.0, 11.0), (-1.0, 5.0), (21.0, 5.0)] {
            assert!(has_middle(&middles, x, y), "({x}, {y}): {middles:?}");
        }
    }
}

#[test]
fn the_rims_of_a_mantle_seen_from_its_side_go_away_from_it() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(4.0));
    let at = extrude_with(&mut part, sketch, extent, false).expect("extrudes");
    let mantle = face_reference(&part, at, Token::Side);
    // On Front, x is the x of the world and y its z. The mantle lies on both sides of its seam, which it leaves to one.
    let middles = middles_of_offset(&mut part, PlaneChoice::Base(BasePlane::Front), vec![mantle]);
    assert!(
        has_middle(&middles, 0.0, 5.0) && has_middle(&middles, 0.0, -1.0),
        "{middles:?}"
    );
    let seam: Vec<&Vec3> = middles.iter().filter(|m| near(m.y, 2.0)).collect();
    assert!(
        seam.iter().all(|m| near(m.x.abs(), 2.0) || near(m.x.abs(), 4.0)),
        "{middles:?}"
    );
}

#[test]
fn the_rims_of_a_cylinder_pierce_the_front_plane_twice_each() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let cylinder = extrude_with(
        &mut part,
        sketch,
        ExtrudeExtent::OneSide(EndCondition::Blind(4.0)),
        false,
    )
    .expect("extrudes");
    let (top, bottom) = (
        face_reference(&part, cylinder, Token::End),
        face_reference(&part, cylinder, Token::Start),
    );
    let at = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &[SketchEdit::AddDerivation {
            kind: DerivationKind::Intersection,
            sources: vec![top, bottom],
            construction: true,
            derived: Derived::default(),
        }],
    );
    let sketch = solved_sketch(&part, at);
    assert_eq!(sketch.entities().count(), 0);
    // On Front, x is the x of the world and y its z; the seam of the side lies in the plane and crosses it nowhere.
    for (x, y) in [(-3.0, 0.0), (3.0, 0.0), (-3.0, 4.0), (3.0, 4.0)] {
        let pierce = point_at(&sketch, x, y);
        assert!(pierce.to_text().contains("Pierce("), "{}", pierce.to_text());
    }
    assert_eq!(sketch.points().count(), 5);
}

/// A prism over the triangle (0, 0), (10, 0), (0, 10) on Top, 5 high; returns its face over the slanted side, whose
/// normal is (1, 1, 0) / √2.
pub(crate) fn slanted_prism(part: &mut Part) -> Reference {
    let corners = [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0)];
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for i in 0..3 {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created((i + 1) % 3),
            }),
            construction: false,
        });
    }
    let sketch = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &edits);
    let prism = extrude_with(part, sketch, ExtrudeExtent::OneSide(EndCondition::Blind(5.0)), false).expect("extrudes");
    let slanted = Name::numbered(Some(part.features()[sketch].name().clone()), Token::Line, 2);
    let state = part.state_after(prism).expect("computed");
    let face = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .find(|n| matches!(n.body(), NameBody::Created { role: Token::Side, sources, .. } if sources[0] == slanted))
        .expect("the face over the slanted side");
    Reference::new(state, face).expect("the face exists")
}

#[test]
fn a_circle_in_a_tilted_plane_is_taken_as_an_ellipse() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let slanted = slanted_prism(&mut part);
    let on_slant = sketch_on(&mut part, PlaneChoice::On(slanted), &circle(0.0, 2.5, 2.0));
    let circle_name = solved_sketch(&part, on_slant)
        .entities()
        .next()
        .map(|(_, e)| e.name.clone())
        .expect("the circle");
    let state = part.state_after(on_slant).expect("computed");
    let source = Reference::new(state, circle_name).expect("the circle exists");
    let at = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &[convert(vec![source], true)],
    );
    let sketch = solved_sketch(&part, at);
    let (id, entity) = sketch.entities().next().expect("the image of the circle");
    let EntityGeometry::Ellipse(_) = &entity.geometry else {
        panic!("an ellipse, got {:?}", entity.geometry);
    };
    // Seen along −y, the circle of radius 2 in a plane at 45° keeps its height and shrinks across to 2 / √2.
    let curve = sketch.entity_curve(id).expect("valid").expect("a curve");
    let pm_geometry::Curve::Ellipse(ellipse) = curve.curve else {
        panic!("an ellipse");
    };
    assert!(near(ellipse.major(), 2.0) && near(ellipse.minor(), 2.0 * std::f64::consts::FRAC_1_SQRT_2));
}

/// A cone cut by a plane parallel to its axis, built in `part`: returns the face of the cut. It lies in the plane
/// x = 3, 3 from the axis (the y axis, the cone's apex at (0, 10, 0) over a disc of radius 10 in y = 0), and is bounded
/// by a branch of a hyperbola, a B-spline edge whose image is no line and no conic seen along x, and the line on the
/// base.
fn a_cone_cut_by_a_plane_parallel_to_its_axis(part: &mut Part) -> Reference {
    // The triangle (0, 0), (10, 0), (0, 10) on Top turned about its side on the y axis: a cone with its apex at
    // (0, 10, 0) over a disc of radius 10 in y = 0.
    let mut triangle: Vec<SketchEdit> = [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0)]
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for i in 0..3 {
        triangle.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created((i + 1) % 3),
            }),
            construction: false,
        });
    }
    let profile = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &triangle);
    let axis = Name::numbered(Some(part.features()[profile].name().clone()), Token::Line, 3);
    let state = part.state_after(profile).expect("computed");
    let axis = Reference::new(state, axis).expect("the side on the axis exists");
    let name = part.new_feature_name(Token::Revolve);
    let cone = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![region_reference(part, profile, 0)],
        axis,
        RevolveExtent::OneSide(TAU),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(cone).expect("the cone regenerates");
    // Everything at x < 3 cut away: the cut face lies in x = 3, parallel to the axis, 3 from it.
    let tool = sketch_on(
        part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(-20.0, -5.0, 23.0, 20.0),
    );
    let scope = vec![body_reference(part, cone)];
    let cut = extrude_into(
        part,
        tool,
        &[0],
        ExtrudeExtent::Symmetric(40.0),
        false,
        ToolOperation::Remove(scope),
    )
    .expect("the cut regenerates");
    let state = part.state_after(cut).expect("computed");
    let world = state.world();
    let cut_name = part.features()[cut].name().clone();
    let face = world
        .faces()
        .iter()
        .find(|(_, f)| matches!(f.name().body(), NameBody::Created { creator, role: Token::Side, .. } if *creator == cut_name))
        .map(|(id, _)| id)
        .expect("the cut face");
    let edges = world.edges_and_vertices(&[face]).0;
    let hyperbolas: Vec<Name> = edges
        .iter()
        // The data of the intersection of the plane of the cut and the cone, parallel to its axis: a hyperbola.
        .filter(|&&e| matches!(world.edge(e).curve(), pm_geometry::Curve::Nurbs(_)))
        .filter(|&&e| {
            world
                .edge(e)
                .faces()
                .any(|f| matches!(f.surface(), pm_geometry::Surface::Cone(_)))
        })
        .map(|&e| state.name_of(Located::Edge(e)))
        .collect();
    assert_eq!(hyperbolas.len(), 1, "the cut runs along one branch of a hyperbola");
    assert!(
        edges.len() > 1,
        "the cut face is bounded by the hyperbola and the line on the base"
    );
    Reference::new(state, world.face(face).name().clone()).expect("the cut face exists")
}

#[test]
fn a_face_with_a_hyperbola_among_its_edges_converts_it_into_a_fixed_curve() {
    // Convert of a face cut from a cone by a plane parallel to its axis. The cut runs along a hyperbola, a B-spline
    // edge whose image is no line and no conic: it becomes a fixed curve of its image, between the points of the
    // ends it shares with the line on the base.
    let mut part = Part::new(Arc::new(Collect::default()));
    let source = a_cone_cut_by_a_plane_parallel_to_its_axis(&mut part);
    let name = part.new_feature_name(Token::Sketch);
    let (sketch, _) = Sketch::new(name.clone(), BasePlane::Right.frame(false))
        .edit(&[convert(vec![source], false)])
        .expect("the sketch solves");
    let at = part.insert(Feature::Sketch(SketchFeature::new(
        name,
        PlaneChoice::Base(BasePlane::Right),
        false,
        sketch,
    )));
    part.regenerate(at).expect("the sketch takes the hyperbola");
    let state = part.state_after(at).expect("computed");
    let entry = state.sketches().last().expect("the sketch");
    let fixed: Vec<_> = entry
        .sketch
        .entities()
        .filter_map(|(_, e)| match &e.geometry {
            EntityGeometry::FixedCurve(f) => Some(f),
            _ => None,
        })
        .collect();
    assert_eq!(fixed.len(), 1, "the hyperbola, and only it, is a fixed curve");
    let [start, end] = fixed[0].ends.expect("an open branch");
    let curve = &fixed[0].curve;
    for (p, t) in [(start, fixed[0].t0), (end, fixed[0].t1)] {
        let at = entry.sketch.point(p).position;
        assert!(
            at.dist(pm_geometry::CurveEval::eval(&**curve, t)) < 1e-6,
            "an end of the image at the point of its vertex: {at:?}"
        );
        assert_eq!(at.z, 0.0, "in the plane of the sketch");
    }
}

#[test]
fn a_hyperbola_seen_edge_on_converts_into_the_line_it_covers() {
    // The same cut face seen along z, which its plane x = 3 contains: the hyperbola runs from the base at y = 0 out to
    // its vertex at y = 7 and back, so its image is the segment from (3, 0) to (3, 7), where a fixed curve would fold
    // at the vertex. The plane of the sketch cuts the face in the same segment, which the face gives besides its edges.
    let mut part = Part::new(Arc::new(Collect::default()));
    let source = a_cone_cut_by_a_plane_parallel_to_its_axis(&mut part);
    let at = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &[convert(vec![source], false)],
    );
    let sketch = solved_sketch(&part, at);
    assert!(
        sketch
            .entities()
            .all(|(_, e)| !matches!(e.geometry, EntityGeometry::FixedCurve(_))),
        "no entity of the image folds"
    );
    let lines: Vec<(bool, [Vec3; 2])> = sketch
        .entities()
        .filter_map(|(_, e)| match &e.geometry {
            EntityGeometry::Line(l) => Some((
                matches!(
                    e.name.body(),
                    NameBody::Created {
                        role: Token::Section,
                        ..
                    }
                ),
                [sketch.point(l.start).position, sketch.point(l.end).position],
            )),
            _ => None,
        })
        .collect();
    assert_eq!(lines.len(), 2, "the image of the hyperbola and the cut of the face");
    assert_eq!(
        lines.iter().filter(|(cut, _)| *cut).count(),
        1,
        "one of them is the cut"
    );
    for (_, [a, b]) in lines {
        let (low, high) = if a.y < b.y { (a, b) } else { (b, a) };
        assert!(
            near(low.x, 3.0) && near(low.y, 0.0) && near(high.x, 3.0) && near(high.y, 7.0),
            "{low:?} {high:?}"
        );
    }
}

/// The entities of the sketch at `at` whose name has the role `role`, with their geometry.
fn entities_with_role(sketch: &Sketch, role: Token) -> Vec<&EntityGeometry<pm_sketch::SketchPointId>> {
    sketch
        .entities()
        .filter(|(_, e)| matches!(e.name.body(), NameBody::Created { role: r, .. } if *r == role))
        .map(|(_, e)| &e.geometry)
        .collect()
}

#[test]
fn a_face_the_plane_cuts_gives_its_cut_besides_its_edges() {
    // A column of radius 3 from z = −5 to 5, its side converted onto the plane z = 0 through its middle: the circles of
    // its two ends, which are edges, and the circle in which the plane cuts it, which is no edge.
    let mut part = Part::new(Arc::new(Collect::default()));
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let column = extrude_with(&mut part, profile, ExtrudeExtent::Symmetric(10.0), false).expect("the column");
    let side = face_reference(&part, column, Token::Side);
    let at = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &[convert(vec![side], false)],
    );
    let sketch = solved_sketch(&part, at);
    let cut = entities_with_role(&sketch, Token::Section);
    let [EntityGeometry::Circle(circle)] = cut[..] else {
        panic!("the cut is one circle: {cut:?}")
    };
    assert!(near(circle.radius, 3.0));
    assert!(sketch.point(circle.center).position.dist(Vec3::ZERO) < 1e-9);
    let edges = entities_with_role(&sketch, Token::Projected);
    assert_eq!(edges.len(), 2, "the circles of the ends: {edges:?}");
}

#[test]
fn a_face_the_plane_meets_only_in_an_edge_or_lies_in_has_no_cut() {
    // The same column from z = 0 to 10: the plane z = 0 meets its side in the circle of its bottom end, an edge the
    // edges give already, and its bottom cap lies in the plane.
    let mut part = Part::new(Arc::new(Collect::default()));
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let column = extrude_with(
        &mut part,
        profile,
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
        false,
    )
    .expect("the column");
    let faces: Vec<Reference> = {
        let state = part.state_after(column).expect("computed");
        let world = state.world();
        world
            .faces()
            .iter()
            .filter(|(_, f)| match f.surface() {
                pm_geometry::Surface::Cylinder(_) => true,
                pm_geometry::Surface::Plane(plane) => plane.frame().origin().z.abs() < 1e-9,
                _ => false,
            })
            .map(|(_, f)| Reference::new(state, f.name().clone()).expect("the face exists"))
            .collect()
    };
    assert_eq!(faces.len(), 2, "the side and the bottom cap");
    for source in faces {
        let at = sketch_on(
            &mut part,
            PlaneChoice::Base(BasePlane::Top),
            &[convert(vec![source], false)],
        );
        let sketch = solved_sketch(&part, at);
        assert!(entities_with_role(&sketch, Token::Section).is_empty());
        assert!(sketch.entities().count() > 0, "its edges");
    }
}

#[test]
fn the_silhouette_of_a_cylinder_is_its_sides_from_the_side_and_its_circle_from_above() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let cylinder = extrude_with(
        &mut part,
        sketch,
        ExtrudeExtent::OneSide(EndCondition::Blind(4.0)),
        false,
    )
    .expect("extrudes");
    let faces: Vec<Reference> = {
        let state = part.state_after(cylinder).expect("computed");
        state
            .world()
            .faces()
            .iter()
            .map(|(_, f)| Reference::new(state, f.name().clone()).expect("the face exists"))
            .collect()
    };
    let silhouette = |faces: Vec<Reference>| SketchEdit::AddDerivation {
        kind: DerivationKind::Silhouette,
        sources: faces,
        construction: true,
        derived: Derived::default(),
    };
    let front = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &[silhouette(faces.clone())],
    );
    let sides = solved_sketch(&part, front);
    assert_eq!(
        sides.entities().count(),
        2,
        "the planar ends have no outline of their own"
    );
    for (x, y) in [(-3.0, 0.0), (-3.0, 4.0), (3.0, 0.0), (3.0, 4.0)] {
        point_at(&sides, x, y);
    }
    let top = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &[silhouette(faces)]);
    let outline = solved_sketch(&part, top);
    let (_, circle) = outline.entities().next().expect("the outline");
    assert!(matches!(circle.geometry, EntityGeometry::Circle(CircleEntity { radius, .. }) if near(radius, 3.0)));
}

/// The outline from the front of a cylinder of radius 3 about z, 4 high, of which an extrusion of a rectangle (x, y,
/// width, height) of `plane` to both sides took a part: the x and the lower and the upper end of its lines, by x.
fn outline_cut_by(plane: BasePlane, (x, y, width, height): (f64, f64, f64, f64)) -> Vec<(f64, f64, f64)> {
    let mut part = Part::new(Arc::new(Collect::default()));
    let round = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(4.0));
    let cylinder = extrude_with(&mut part, round, blind, false).expect("extrudes");
    let tool = sketch_on(&mut part, PlaneChoice::Base(plane), &rectangle(x, y, width, height));
    let operation = ToolOperation::Remove(vec![body_reference(&part, cylinder)]);
    let through = ExtrudeExtent::Symmetric(20.0);
    let cut = extrude_into(&mut part, tool, &[0], through, false, operation).expect("cuts");
    let mantle = {
        let state = part.state_after(cut).expect("computed");
        let mut faces = state.world().faces().iter().map(|(_, f)| f);
        let mantle = faces.find(|f| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)));
        Reference::new(state, mantle.expect("a mantle").name().clone()).expect("the face exists")
    };
    let silhouette = SketchEdit::AddDerivation {
        kind: DerivationKind::Silhouette,
        sources: vec![mantle],
        construction: true,
        derived: Derived::default(),
    };
    let front = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &[silhouette]);
    let sketch = solved_sketch(&part, front);
    let mut lines: Vec<(f64, f64, f64)> = sketch
        .entities()
        .map(|(_, entity)| match &entity.geometry {
            EntityGeometry::Line(line) => {
                let [a, b] = [line.start, line.end].map(|p| sketch.point(p).position);
                assert!(near(a.x, b.x), "{a:?} to {b:?} is upright");
                (a.x, a.y.min(b.y), a.y.max(b.y))
            }
            other => panic!("a line, not {other:?}"),
        })
        .collect();
    lines.sort_by(|a, b| a.0.total_cmp(&b.0));
    lines
}

/// Whether the lines are those of `expected`.
fn are_lines(found: &[(f64, f64, f64)], expected: &[(f64, f64, f64)]) -> bool {
    let is_same = |(a, b): (&(f64, f64, f64), &(f64, f64, f64))| near(a.0, b.0) && near(a.1, b.1) && near(a.2, b.2);
    found.len() == expected.len() && found.iter().zip(expected).all(is_same)
}

#[test]
fn the_silhouette_of_a_cylinder_ends_where_its_face_ends() {
    let step = outline_cut_by(BasePlane::Front, (-5.0, 3.0, 4.0, 3.0));
    assert!(
        are_lines(&step, &[(-3.0, 0.0, 3.0), (3.0, 0.0, 4.0)]),
        "a step on the left: {step:?}"
    );
    let notch = outline_cut_by(BasePlane::Front, (1.0, 1.0, 4.0, 1.0));
    assert!(
        are_lines(&notch, &[(-3.0, 0.0, 4.0), (3.0, 0.0, 4.0)]),
        "one line across a notch on the right: {notch:?}"
    );
    let gone = outline_cut_by(BasePlane::Top, (1.0, -5.0, 4.0, 10.0));
    assert!(are_lines(&gone, &[(-3.0, 0.0, 4.0)]), "the right is cut off: {gone:?}");
    let half = outline_cut_by(BasePlane::Top, (-5.0, 0.0, 10.0, 5.0));
    assert!(
        are_lines(&half, &[(-3.0, 0.0, 4.0), (3.0, 0.0, 4.0)]),
        "the edges of half a cylinder are its outline: {half:?}"
    );
}

/// Inserts an extrusion of the regions `regions` of the sketch at `sketch` with `operation` and regenerates it;
/// returns its index or the error of the feature.
pub(crate) fn extrude_into(
    part: &mut Part,
    sketch: usize,
    regions: &[usize],
    extent: ExtrudeExtent,
    flip: bool,
    operation: ToolOperation,
) -> Result<usize, FeatureError> {
    let regions = regions.iter().map(|&r| region_reference(part, sketch, r)).collect();
    let name = part.new_feature_name(Token::Extrude);
    let at = part.insert(Feature::Extrude(ExtrudeFeature::new(
        name,
        regions,
        extent,
        flip,
        ProfileResult::Solid(operation),
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The reference to the first body of the state after `at`.
pub(crate) fn body_reference(part: &Part, at: usize) -> Reference {
    let state = part.state_after(at).expect("computed");
    let body = state.bodies()[0];
    Reference::new(state, state.world().body(body).name().clone()).expect("the body exists")
}

/// The roles of the faces the feature `feature` created, each once, sorted.
pub(crate) fn roles_of(state: &State, feature: &Name) -> Vec<Token> {
    let mut roles: Vec<Token> = state
        .world()
        .faces()
        .iter()
        .filter_map(|(_, f)| match f.name().body() {
            NameBody::Created { creator, role, .. } if creator == feature => Some(*role),
            _ => None,
        })
        .collect();
    roles.sort();
    roles.dedup();
    roles
}

#[test]
fn a_pocket_removes_material_and_names_its_wall_and_floor() {
    let mut block = block();
    let top_face = face_reference(&block.part, 1, Token::End);
    let sketch = sketch_on(&mut block.part, PlaneChoice::On(top_face), &circle(5.0, 5.0, 2.0));
    let scope = vec![body_reference(&block.part, 1)];
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(2.0));
    let at = extrude_into(&mut block.part, sketch, &[0], blind, true, ToolOperation::Remove(scope))
        .expect("the pocket is cut");
    let state = block.part.state_after(at).expect("computed");
    assert_eq!(state.bodies().len(), 1, "the block, with a pocket");
    let feature = block.part.features()[at].name().clone();
    assert_eq!(
        roles_of(state, &feature),
        vec![Token::Side, Token::End],
        "the wall and the floor; the start lay on the top and fell away"
    );
    assert_eq!(state.world().body(state.bodies()[0]).faces().count(), 8);
}

#[test]
fn an_extrusion_without_effect_fails() {
    let blind = || ExtrudeExtent::OneSide(EndCondition::Blind(2.0));
    // A circle on the top of the block, or on Top far from it, extruded with `operation` (up, or into the block).
    let attempt = |on_top: bool, flip: bool, operation: fn(Vec<Reference>) -> ToolOperation, scoped: bool| {
        let mut block = block();
        let sketch = if on_top {
            let top_face = face_reference(&block.part, 1, Token::End);
            sketch_on(&mut block.part, PlaneChoice::On(top_face), &circle(5.0, 5.0, 2.0))
        } else {
            sketch_on(
                &mut block.part,
                PlaneChoice::Base(BasePlane::Top),
                &circle(50.0, 50.0, 2.0),
            )
        };
        let scope = if scoped {
            vec![body_reference(&block.part, 1)]
        } else {
            Vec::new()
        };
        extrude_into(&mut block.part, sketch, &[0], blind(), flip, operation(scope))
    };
    let away = attempt(true, false, ToolOperation::Remove, true);
    assert!(
        matches!(away, Err(FeatureError::Parameter(ParameterError::NothingRemoved))),
        "{away:?}"
    );
    let apart = attempt(false, false, ToolOperation::Add, true);
    assert!(
        matches!(apart, Err(FeatureError::Parameter(ParameterError::NoContact(ref r))) if r.len() == 1),
        "{apart:?}"
    );
    let none = attempt(false, false, ToolOperation::Intersect, true);
    assert!(
        matches!(none, Err(FeatureError::Parameter(ParameterError::NoOverlap(_)))),
        "{none:?}"
    );
    let empty = attempt(false, false, ToolOperation::Add, false);
    assert!(
        matches!(empty, Err(FeatureError::Parameter(ParameterError::EmptyScope))),
        "{empty:?}"
    );
}

#[test]
fn each_tool_of_an_add_joins_the_body_of_the_scope_it_overlaps_also_beside_the_first() {
    // The block A from (0, 0) to (20, 10), 5 high, and the block B from (20, 0) to (30, 10) in the plane of its top,
    // 5 high: B touches A only along the top edge of A at x = 20. A disc of radius 2 about (4, 5) and one about
    // (25, 5), extruded by 8 from Top: the first stands in A and 3 above it, the second 5 below B and in it. Each
    // joins the block it stands in, and no tool stays apart, whichever body the union of B with its disc carries the
    // name of.
    let mut block = block();
    let top_face = face_reference(&block.part, 1, Token::End);
    let beside = sketch_on(
        &mut block.part,
        PlaneChoice::On(top_face),
        &rectangle(20.0, 0.0, 10.0, 10.0),
    );
    let b = extrude_with(
        &mut block.part,
        beside,
        ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
        false,
    )
    .expect("the second block regenerates");
    let mut discs = circle(4.0, 5.0, 2.0);
    discs.push(SketchEdit::AddPoint {
        position: Vec3::new(25.0, 5.0, 0.0),
    });
    discs.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Circle(CircleEntity {
            center: created(2),
            radius: 2.0,
        }),
        construction: false,
    });
    let sketch = sketch_on(&mut block.part, PlaneChoice::Base(BasePlane::Top), &discs);
    let state = block.part.state_after(b).expect("computed");
    let scope: Vec<Reference> = state
        .bodies()
        .iter()
        .map(|&body| Reference::new(state, state.world().body(body).name().clone()).expect("the body exists"))
        .collect();
    assert_eq!(scope.len(), 2);
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(8.0));
    let at = extrude_into(
        &mut block.part,
        sketch,
        &[0, 1],
        blind,
        false,
        ToolOperation::Add(scope),
    )
    .expect("both bosses join a block");
    let state = block.part.state_after(at).expect("computed");
    let (above, below) = (std::f64::consts::PI * 4.0 * 3.0, std::f64::consts::PI * 4.0 * 5.0);
    let mut volumes: Vec<f64> = state
        .bodies()
        .iter()
        .map(|&body| {
            state
                .world()
                .body(body)
                .measure()
                .expect("measured")
                .mass
                .expect("a solid")
                .volume
        })
        .collect();
    volumes.sort_by(f64::total_cmp);
    assert_eq!(volumes.len(), 2, "{volumes:?}");
    assert!(
        near(volumes[0], 500.0 + below) && near(volumes[1], 1000.0 + above),
        "{volumes:?}"
    );
}

#[test]
fn a_boss_is_added_and_two_profiles_intersect_into_two_bodies() {
    let mut block = block();
    let top_face = face_reference(&block.part, 1, Token::End);
    let sketch = sketch_on(&mut block.part, PlaneChoice::On(top_face), &circle(5.0, 5.0, 2.0));
    let scope = vec![body_reference(&block.part, 1)];
    let blind = |l| ExtrudeExtent::OneSide(EndCondition::Blind(l));
    let at = extrude_into(
        &mut block.part,
        sketch,
        &[0],
        blind(3.0),
        false,
        ToolOperation::Add(scope),
    )
    .expect("the boss is added");
    let state = block.part.state_after(at).expect("computed");
    assert_eq!(state.bodies().len(), 1);
    assert_eq!(state.world().body(state.bodies()[0]).faces().count(), 8);
    let mut block = self::block();
    let two = [circle(5.0, 5.0, 2.0), circle(15.0, 5.0, 2.0)].concat();
    let two: Vec<SketchEdit> = two
        .into_iter()
        .enumerate()
        .map(|(i, e)| match e {
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Circle(CircleEntity { radius, .. }),
                construction,
            } if i == 3 => SketchEdit::AddEntity {
                geometry: EntityGeometry::Circle(CircleEntity {
                    center: created(2),
                    radius,
                }),
                construction,
            },
            other => other,
        })
        .collect();
    let sketch = sketch_on(&mut block.part, PlaneChoice::Base(BasePlane::Top), &two);
    let scope = vec![body_reference(&block.part, 1)];
    let at = extrude_into(
        &mut block.part,
        sketch,
        &[0, 1],
        blind(10.0),
        false,
        ToolOperation::Intersect(scope),
    )
    .expect("two cylinders of the block remain");
    let state = block.part.state_after(at).expect("computed");
    assert_eq!(state.bodies().len(), 2, "two pieces of the block, told apart");
}

/// A part with one box per rectangle (x, y, width, depth), each 5 high from a sketch of its own on Top, as new bodies;
/// the names of the bodies in their order.
pub(crate) fn boxes(rects: &[(f64, f64, f64, f64)]) -> (Part, Vec<Name>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut names = Vec::new();
    for &(x, y, w, d) in rects {
        let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &rectangle(x, y, w, d));
        let at = extrude_into(
            &mut part,
            sketch,
            &[0],
            ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
            false,
            ToolOperation::NewBody,
        )
        .expect("the box extrudes");
        let state = part.state_after(at).expect("computed");
        let body = *state.bodies().last().expect("a new body");
        names.push(state.world().body(body).name().clone());
    }
    (part, names)
}

/// Inserts a boolean with `spec` built from references to the bodies named in the current state, regenerates it and
/// returns the volumes of the bodies of the result, sorted, or the error.
pub(crate) fn boolean_of(
    part: &mut Part,
    spec: impl FnOnce(&dyn Fn(&Name) -> Reference) -> BooleanSpec,
) -> Result<Vec<f64>, FeatureError> {
    let state = part.current().clone();
    let reference = |n: &Name| Reference::new(&state, n.clone()).expect("the body exists");
    let spec = spec(&reference);
    let name = part.new_feature_name(Token::Boolean);
    let at = part.insert(Feature::Boolean(BooleanFeature::new(name, spec)));
    part.regenerate(at).map_err(|f| f.error)?;
    let state = part.current();
    let mut volumes: Vec<f64> = state
        .bodies()
        .iter()
        .map(|&b| {
            state
                .world()
                .body(b)
                .mass_properties(LINEAR_RESOLUTION)
                .expect("converges")
                .volume
        })
        .collect();
    volumes.sort_by(f64::total_cmp);
    Ok(volumes)
}

/// Asserts that the volumes match within the target of the mass properties.
fn assert_volumes(got: &[f64], want: &[f64]) {
    assert_eq!(got.len(), want.len(), "{got:?} against {want:?}");
    for (g, w) in got.iter().zip(want) {
        assert!((g - w).abs() < 1e-6 * w.max(1.0), "{got:?} against {want:?}");
    }
}

#[test]
fn a_boolean_unites_subtracts_and_intersects_overlapping_boxes() {
    // Two boxes 10 × 10 × 5 overlapping by half in x.
    let rects = [(0.0, 0.0, 10.0, 10.0), (5.0, 0.0, 10.0, 10.0)];
    let (mut part, names) = boxes(&rects);
    let united = boolean_of(&mut part, |r| BooleanSpec::Unite(vec![r(&names[1]), r(&names[0])])).expect("unites");
    assert_volumes(&united, &[750.0]);

    let (mut part, names) = boxes(&rects);
    let subtracted = boolean_of(&mut part, |r| BooleanSpec::Subtract {
        targets: vec![r(&names[0])],
        tools: vec![r(&names[1])],
        keep_tools: false,
    })
    .expect("subtracts");
    assert_volumes(&subtracted, &[250.0]);

    let (mut part, names) = boxes(&rects);
    let kept = boolean_of(&mut part, |r| BooleanSpec::Subtract {
        targets: vec![r(&names[0])],
        tools: vec![r(&names[1])],
        keep_tools: true,
    })
    .expect("subtracts a copy");
    assert_volumes(&kept, &[250.0, 500.0]);

    let (mut part, names) = boxes(&rects);
    let common = boolean_of(&mut part, |r| BooleanSpec::Intersect(vec![r(&names[0]), r(&names[1])])).expect("meets");
    assert_volumes(&common, &[250.0]);
}

#[test]
fn a_boolean_without_effect_or_with_too_few_bodies_fails() {
    let apart = [(0.0, 0.0, 10.0, 10.0), (20.0, 0.0, 10.0, 10.0)];
    let parameter = |result: Result<Vec<f64>, FeatureError>| match result {
        Err(FeatureError::Parameter(p)) => p,
        other => panic!("a parameter error, got {other:?}"),
    };
    let (mut part, names) = boxes(&apart);
    let one = parameter(boolean_of(&mut part, |r| BooleanSpec::Unite(vec![r(&names[0])])));
    assert_eq!(one, ParameterError::TooFewBodies { count: 1 });

    let (mut part, names) = boxes(&apart);
    let both = parameter(boolean_of(&mut part, |r| BooleanSpec::Subtract {
        targets: vec![r(&names[0])],
        tools: vec![r(&names[0]), r(&names[1])],
        keep_tools: false,
    }));
    assert_eq!(both, ParameterError::BodyInBothRoles { body: names[0].clone() });

    let (mut part, names) = boxes(&apart);
    let merged = parameter(boolean_of(&mut part, |r| {
        BooleanSpec::Unite(vec![r(&names[0]), r(&names[1])])
    }));
    assert_eq!(merged, ParameterError::NothingMerged(sorted(names.clone())));

    let (mut part, names) = boxes(&apart);
    let removed = parameter(boolean_of(&mut part, |r| BooleanSpec::Subtract {
        targets: vec![r(&names[0])],
        tools: vec![r(&names[1])],
        keep_tools: false,
    }));
    assert_eq!(removed, ParameterError::NothingRemoved);

    let (mut part, names) = boxes(&apart);
    let overlap = parameter(boolean_of(&mut part, |r| {
        BooleanSpec::Intersect(vec![r(&names[0]), r(&names[1])])
    }));
    assert_eq!(overlap, ParameterError::NoOverlap(sorted(names)));
}

/// The sketch feature at `at`.
fn sketch_at(part: &Part, at: usize) -> &SketchFeature {
    let Feature::Sketch(f) = &part.features()[at] else {
        panic!("a sketch feature at {at}");
    };
    f
}

#[test]
fn the_frame_of_a_sketch_is_the_one_its_regeneration_places_it_in() {
    let mut block = block();
    let top_face = face_reference(&block.part, 1, Token::End);
    for (placement, flip) in [
        (PlaneChoice::On(top_face.clone()), false),
        (PlaneChoice::On(top_face), true),
        (PlaneChoice::Base(BasePlane::Front), false),
        (PlaneChoice::Base(BasePlane::Right), true),
    ] {
        let name = block.part.new_feature_name(Token::Sketch);
        let sketch = Sketch::new(name.clone(), BasePlane::Top.frame(false));
        let at = block
            .part
            .insert(Feature::Sketch(SketchFeature::new(name, placement, flip, sketch)));
        block.part.regenerate(at).expect("the sketch regenerates");
        let state = block.part.state_after(at).expect("computed");
        let regenerated = *state.sketches().last().expect("the sketch").sketch.frame();
        let input = block.part.state_before(at).expect("computed");
        let frame = sketch_at(&block.part, at).frame(input).expect("the placement resolves");
        assert_eq!(frame, regenerated);
    }
}

#[test]
fn the_frame_of_a_sketch_fails_where_its_face_does() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 3.0));
    let at = extrude_with(&mut part, at, ExtrudeExtent::OneSide(EndCondition::Blind(4.0)), false).expect("extrudes");
    let input = part.state_after(at).expect("computed").clone();
    let sketch_of = |part: &mut Part, face: Reference| {
        let name = part.new_feature_name(Token::Sketch);
        let sketch = Sketch::new(name.clone(), BasePlane::Top.frame(false));
        SketchFeature::new(name, PlaneChoice::On(face), false, sketch)
    };
    let mantle = face_reference(&part, at, Token::Side);
    let curved = sketch_of(&mut part, mantle.clone());
    assert!(matches!(
        curved.frame(&input),
        Err(FeatureError::Parameter(ParameterError::NotPlanarFace { face })) if face == *mantle.name()
    ));
    // Before the extrusion the face does not exist yet.
    let end = face_reference(&part, at, Token::End);
    let end = sketch_of(&mut part, end);
    let before = part.state_before(at).expect("computed");
    assert!(matches!(
        end.frame(before),
        Err(FeatureError::Reference(0, ReferenceError::Lost))
    ));
    let body = input.world().body(input.bodies()[0]).name().clone();
    let body = sketch_of(&mut part, Reference::new(&input, body).expect("the body exists"));
    assert!(matches!(
        body.frame(&input),
        Err(FeatureError::Reference(0, ReferenceError::WrongKind))
    ));
}

#[test]
fn a_union_merges_the_faces_on_one_plane_into_one_that_references_to_either_find() {
    // Two boxes 10 × 10 × 5 overlapping by half in x unite into one box 15 × 10 × 5: the tops, the bottoms, the fronts
    // and the backs of both lie on one plane each and merge, and the edges along them merge at the corners where the
    // boxes met, the pieces of one edge and the edges of both boxes on one line.
    let rects = [(0.0, 0.0, 10.0, 10.0), (5.0, 0.0, 10.0, 10.0)];
    let (mut part, names) = boxes(&rects);
    let before = part.current().clone();
    let tops: Vec<Name> = before
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .filter(|n| matches!(n.body(), NameBody::Created { role: Token::End, .. }))
        .collect();
    assert_eq!(tops.len(), 2);
    let references: Vec<Reference> = tops
        .iter()
        .map(|n| Reference::new(&before, n.clone()).expect("the top exists"))
        .collect();
    let united = boolean_of(&mut part, |r| BooleanSpec::Unite(vec![r(&names[0]), r(&names[1])])).expect("unites");
    assert_volumes(&united, &[750.0]);
    let state = part.current().clone();
    let world = state.world();
    assert_eq!(
        (world.faces().live(), world.edges().live(), world.vertices().live()),
        (6, 12, 8),
        "one box"
    );
    let merged = Name::merged(tops.clone());
    let (top, _) = world
        .faces()
        .iter()
        .find(|(_, f)| f.name() == &merged)
        .expect("the tops merged into one face named after both");
    for reference in &references {
        let resolution = reference.resolve(&state, Need::One).expect("resolves");
        assert_eq!(resolution.hits, vec![Located::Face(top)]);
        assert_eq!(resolution.relations, vec![Relation::Contains]);
    }
    let along_x = world.edges().iter().filter(|(_, e)| e.t1() - e.t0() > 10.0).count();
    assert_eq!(along_x, 4, "the four edges along x run over the whole box");
    // The merged face is found again after the part regenerates from its first feature.
    let reference = Reference::new(&state, merged).expect("the merged top exists");
    part.regenerate(0).expect("regenerates");
    let again = reference.resolve(part.current(), Need::One).expect("resolves");
    assert_eq!(again.relations, vec![Relation::Same]);
    assert_eq!(again.hits.len(), 1);
}

#[test]
fn the_sides_of_two_lines_in_a_row_are_one_face_with_both_names() {
    // A rectangle of 20 × 10 whose bottom is drawn as two lines meeting at (10, 0): their sides lie on one plane and
    // are merged after the extrusion, as are the two edges of the bottom on each cap. The same box as from a
    // rectangle of four lines, with the same volume.
    let corners = [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (20.0, 10.0), (0.0, 10.0)];
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for i in 0..corners.len() {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created((i + 1) % corners.len()),
            }),
            construction: false,
        });
    }
    let mut part = Part::new(Arc::new(Collect::default()));
    let (feature, _, names) = sketch_feature(&mut part, &edits);
    part.insert(feature);
    part.regenerate(0).expect("the sketch regenerates");
    let region = region_reference(&part, 0, 0);
    let name = part.new_feature_name(Token::Extrude);
    part.insert(extrude(name.clone(), vec![region], 5.0));
    part.regenerate(1).expect("the extrusion regenerates");
    let state = part.state_after(1).expect("computed");
    let world = state.world();
    assert_eq!(world.faces().live(), 6, "a box");
    assert_eq!(world.edges().live(), 12);
    assert_eq!(world.vertices().live(), 8);
    let side = |line: usize| Name::created(name.clone(), Token::Side, vec![names[corners.len() + line][0].clone()]);
    let bottom = Name::merged(vec![side(0), side(1)]);
    assert!(
        world.faces().iter().any(|(_, f)| *f.name() == bottom),
        "the bottom is named after both lines"
    );
    let block = block();
    let volume = |state: &State| {
        let body = state.world().body(state.bodies()[0]);
        body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume
    };
    let expected = volume(block.part.state_after(1).expect("computed"));
    assert!((volume(state) - expected).abs() < 1e-9 * expected);
}

/// A part with one sketch on Right: a line from (−110, 6) to (0, 6) (edits 0–2), a construction line from (0, −6) to
/// (−110, 6) (edits 3–4) and a point entity at (−55, 6) (edits 5–6).
fn lines_on_right() -> Part {
    let mut part = Part::new(Arc::new(Collect::default()));
    let point = |x: f64, y: f64| SketchEdit::AddPoint {
        position: Vec3::new(x, y, 0.0),
    };
    let line = |start: usize, end: usize, construction: bool| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(start),
            end: created(end),
        }),
        construction,
    };
    let edits = [
        point(-110.0, 6.0),
        point(0.0, 6.0),
        line(0, 1, false),
        point(0.0, -6.0),
        line(3, 0, true),
        point(-55.0, 6.0),
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Point(pm_sketch::PointEntity { point: created(5) }),
            construction: false,
        },
    ];
    sketch_on(&mut part, PlaneChoice::Base(BasePlane::Right), &edits);
    part
}

#[test]
fn a_sketch_offers_its_drawn_curves_to_snap_to_in_another_plane() {
    let part = lines_on_right();
    let state = part.current();
    let entry = state.sketches().next().expect("the sketch on Right");
    let right = entry.sketch.frame();
    let top = BasePlane::Top.frame(false);
    let curves = state.snap_curves(&top, SketchSpace::Planar, &[]);
    let line = entry
        .sketch
        .entities()
        .find(|(_, e)| matches!(e.geometry, EntityGeometry::Line(_)) && !e.construction)
        .map(|(_, e)| e.name.clone())
        .expect("the line");
    assert_eq!(curves.len(), 1, "only the line: no construction line, no point entity");
    assert_eq!(curves[0].name, line);
    let EntityGeometry::Line(LineEntity { start, end }) = curves[0].geometry else {
        panic!("a line seen from another plane is a line");
    };
    let image = |x: f64, y: f64| {
        let local = top.local(right.global(Vec3::new(x, y, 0.0)));
        Vec3::new(local.x, local.y, 0.0)
    };
    assert!(start.dist(image(-110.0, 6.0)) <= LINEAR_RESOLUTION);
    assert!(end.dist(image(0.0, 6.0)) <= LINEAR_RESOLUTION);
    // The middle of the line lies 6 above the plane of the sketch on Top, where the line on Right has it.
    let [middle] = &curves[0].points[..] else {
        panic!("the middle, and no centre: {:?}", curves[0].points)
    };
    assert_eq!(middle.kind, pm_sketch::SnapKind::Midpoint { curve: line });
    assert!(middle.position.dist(image(-55.0, 6.0)) <= LINEAR_RESOLUTION);
    assert!(middle.seen.dist(top.local(right.global(Vec3::new(-55.0, 6.0, 0.0)))) <= LINEAR_RESOLUTION);
    assert!((middle.seen.z.abs() - 6.0).abs() <= LINEAR_RESOLUTION);
}

#[test]
fn a_circle_offers_its_centre_however_it_is_seen() {
    use pm_sketch::SnapKind;
    let mut part = Part::new(Arc::new(Collect::default()));
    sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(10.0, 20.0, 5.0));
    let state = part.current();
    let centre = Vec3::new(10.0, 20.0, 0.0);
    // From above a circle, from the front a line, whose middle and ends are offered as well, and at an angle an ellipse.
    let tilted =
        pm_geometry::Frame::new(Vec3::new(0.0, 0.0, 40.0), Vec3::new(0.6, 0.0, 0.8), Vec3::Y).expect("a frame");
    for (frame, is_line) in [
        (BasePlane::Top.frame(false), false),
        (BasePlane::Front.frame(false), true),
        (tilted, false),
    ] {
        let curves = state.snap_curves(&frame, SketchSpace::Planar, &[]);
        let points = pm_sketch::snap_points(&[], &curves, None, pm_geometric_algorithms::Turns::None, 0..=0);
        let points = points.expect("one projected circle");
        let offered: Vec<_> = points
            .iter()
            .filter(|p| !matches!(p.kind, SnapKind::Quadrant { .. } | SnapKind::Outermost { .. }))
            .collect();
        let ends = points.iter().filter(|p| matches!(p.kind, SnapKind::Outermost { .. }));
        assert_eq!(ends.count(), if is_line { 2 } else { 0 });
        let image = frame.local(centre).xy().with_z(0.0);
        assert!(offered.iter().all(|p| p.position.dist(image) <= LINEAR_RESOLUTION));
        let is_middle = |p: &&&pm_sketch::SnapPoint| matches!(p.kind, SnapKind::Midpoint { .. });
        assert_eq!(offered.iter().filter(is_middle).count(), usize::from(is_line));
        let [center] = offered.iter().filter(|p| !is_middle(p)).collect::<Vec<_>>()[..] else {
            panic!("the centre is offered once: {offered:?}")
        };
        assert!(matches!(center.kind, SnapKind::Center { .. }));
        assert!(
            center.seen.dist(frame.local(centre)) <= LINEAR_RESOLUTION,
            "seen where the circle has it"
        );
    }
}

#[test]
fn a_curve_seen_edge_on_offers_the_ends_of_the_line_it_covers_where_it_has_them() {
    use pm_sketch::{SegmentEnd, SnapKind};
    // On Top a circle about (10, 20) and an arc of 240° about (−30, 0) of radius 6, from the direction of −60° over that
    // of 60° to that of 180°; seen from the front the arc reaches from its end to its place in the direction of x.
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut edits = circle(10.0, 20.0, 5.0);
    let first = edits.len();
    let rim = |degrees: f64| {
        let angle = degrees.to_radians();
        Vec3::new(
            -30.0 + 6.0 * pm_numerics::cos(angle),
            6.0 * pm_numerics::sin(angle),
            0.0,
        )
    };
    let places = [Vec3::new(-30.0, 0.0, 0.0), rim(-60.0), rim(60.0), rim(180.0)];
    edits.extend(places.map(|position| SketchEdit::AddPoint { position }));
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(pm_sketch::ArcEntity {
            center: created(first),
            start: created(first + 1),
            mid: created(first + 2),
            end: created(first + 3),
        }),
        construction: false,
    });
    sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let state = part.current();
    // The front, and a frame that is turned about the axis both see the curves edge-on along.
    let turned =
        pm_geometry::Frame::new(Vec3::new(3.0, 0.0, 7.0), -Vec3::Y, Vec3::new(0.8, 0.0, 0.6)).expect("a frame");
    for frame in [BasePlane::Front.frame(false), turned] {
        let curves = state.snap_curves(&frame, SketchSpace::Planar, &[]);
        let expected = [
            [Vec3::new(5.0, 20.0, 0.0), Vec3::new(15.0, 20.0, 0.0)],
            [Vec3::new(-36.0, 0.0, 0.0), Vec3::new(-24.0, 0.0, 0.0)],
        ];
        assert_eq!(curves.len(), expected.len());
        for (curve, places) in curves.iter().zip(expected) {
            let ends: Vec<_> = curve
                .points
                .iter()
                .filter(|p| matches!(p.kind, SnapKind::Outermost { .. }))
                .collect();
            assert_eq!(ends.len(), 2, "{ends:?}");
            for place in places {
                let seen = frame.local(place);
                let end = ends.iter().find(|p| p.seen.dist(seen) <= LINEAR_RESOLUTION);
                let end = end.unwrap_or_else(|| panic!("offered where the curve has it, {seen:?}: {ends:?}"));
                assert!(end.position.dist(seen.xy().with_z(0.0)) <= LINEAR_RESOLUTION);
                // It is the point `Convert` of the curve yields in that role.
                let SnapKind::Outermost {
                    curve: name,
                    end: which,
                } = &end.kind
                else {
                    unreachable!("filtered")
                };
                let role = match which {
                    SegmentEnd::Start => Token::Start,
                    SegmentEnd::End => Token::End,
                };
                let object = state.locate(name).expect("a curve of the sketch");
                let derived = state
                    .derived(DerivationKind::Convert, &[object], &frame, SketchSpace::Planar, None)
                    .expect("a line");
                let taken = state.point_in_role(object, role, None, &derived).expect("an end");
                assert_eq!(derived.points[taken].position, end.position);
            }
        }
    }
}

#[test]
fn a_curve_offers_the_places_where_it_pierces_the_plane_of_the_sketch() {
    use pm_sketch::SnapKind;
    // On Top circles of radius 5 about (10, y): seen from the front at y = 0 through the centre, 3 beside it, touching
    // the plane, and beyond it; and one line across the plane and one along it.
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut edits: Vec<SketchEdit> = Vec::new();
    for y in [0.0, 3.0, 5.0, 8.0] {
        let first = edits.len();
        edits.extend([
            SketchEdit::AddPoint {
                position: Vec3::new(10.0, y, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Circle(pm_sketch::CircleEntity {
                    center: created(first),
                    radius: 5.0,
                }),
                construction: false,
            },
        ]);
    }
    for [a, b] in [[(-7.0, -4.0), (-5.0, 4.0)], [(-9.0, 1.0), (-3.0, 1.0)]] {
        let first = edits.len();
        edits.extend([a, b].map(|(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        }));
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(pm_sketch::LineEntity {
                start: created(first),
                end: created(first + 1),
            }),
            construction: false,
        });
    }
    sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let state = part.current();
    let pierced = |frame: &pm_geometry::Frame, space: SketchSpace| -> Vec<Vec<f64>> {
        state
            .snap_curves(frame, space, &[])
            .iter()
            .map(|curve| {
                let mut at: Vec<f64> = curve
                    .points
                    .iter()
                    .filter(|p| {
                        p.kind
                            == SnapKind::Pierce {
                                curve: curve.name.clone(),
                            }
                    })
                    .map(|p| {
                        assert!(p.position == p.seen && p.position.y.abs() < 1e-9 && p.position.z.abs() < 1e-9);
                        p.position.x
                    })
                    .collect();
                at.sort_by(f64::total_cmp);
                at
            })
            .collect()
    };
    let front = pierced(&BasePlane::Front.frame(false), SketchSpace::Planar);
    let expected: [&[f64]; 6] = [&[5.0, 15.0], &[6.0, 14.0], &[10.0], &[], &[-6.0], &[]];
    assert_eq!(front.len(), expected.len());
    for (found, expected) in front.iter().zip(expected) {
        assert_eq!(found.len(), expected.len(), "{front:?}");
        // A touch lies within the linear resolution of the plane, so its place within the width of the zone of a touch.
        let zone = pm_numerics::second_order_reach(1.0 / 5.0, LINEAR_RESOLUTION);
        assert!(
            found.iter().zip(expected).all(|(a, b)| (a - b).abs() <= zone),
            "{front:?}"
        );
    }
    // A curve in the plane pierces it nowhere, and a 3D sketch has no plane.
    assert!(
        pierced(&BasePlane::Top.frame(false), SketchSpace::Planar)
            .iter()
            .all(Vec::is_empty)
    );
    assert!(
        pierced(&BasePlane::Front.frame(false), SketchSpace::Spatial)
            .iter()
            .all(Vec::is_empty)
    );
}

#[test]
fn a_3d_sketch_is_offered_the_curves_where_they_are_with_the_points_it_takes_of_them() {
    use pm_sketch::{EllipseEntity, SnapKind};
    let mut part = lines_on_right();
    let mut round = circle(10.0, 20.0, 5.0);
    let mut oval = ellipse(-40.0, 0.0, 8.0, 3.0);
    // The points of the second batch come after the two edits of the first.
    for edit in &mut oval {
        if let SketchEdit::AddEntity {
            geometry: EntityGeometry::Ellipse(EllipseEntity { center, major, minor }),
            ..
        } = edit
        {
            (*center, *major, *minor) = (created(2), created(3), created(4));
        }
    }
    round.extend(oval);
    sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &round);
    let state = part.current();
    // The frame of a 3D sketch is that of Top. The line on Right lies off it and is offered where it is.
    let world = BasePlane::Top.frame(false);
    let right = BasePlane::Right.frame(false);
    let curves = state.snap_curves(&world, SketchSpace::Spatial, &[]);
    let points: Vec<_> = curves.iter().flat_map(|c| &c.points).collect();
    let [middle, of_circle, of_ellipse] = points[..] else {
        panic!("the middle of the line and the centres of the circle and the ellipse: {points:?}")
    };
    let expected = [
        (middle, world.local(right.global(Vec3::new(-55.0, 6.0, 0.0)))),
        (of_circle, Vec3::new(10.0, 20.0, 0.0)),
        (of_ellipse, Vec3::new(-40.0, 0.0, 0.0)),
    ];
    for (offered, at) in expected {
        assert!(offered.position.dist(at) <= LINEAR_RESOLUTION, "{offered:?} at {at:?}");
        assert_eq!(offered.seen, offered.position, "in space a point is where it is seen");
    }
    assert!(matches!(middle.kind, SnapKind::Midpoint { .. }));
    for center in [of_circle, of_ellipse] {
        let SnapKind::Center { curve } = &center.kind else {
            panic!("a centre: {center:?}")
        };
        // It is the point `Convert` of the curve yields as its centre.
        let object = state.locate(curve).expect("a curve of the sketch");
        let derived = state
            .derived(DerivationKind::Convert, &[object], &world, SketchSpace::Spatial, None)
            .expect("taken as it is");
        let taken = state
            .point_in_role(object, Token::Center, None, &derived)
            .expect("a centre");
        assert_eq!(derived.points[taken].position, center.position);
    }
}

#[test]
fn a_hidden_sketch_offers_nothing_to_snap_to() {
    let mut part = lines_on_right();
    part.hide(0, true);
    let top = BasePlane::Top.frame(false);
    assert!(
        part.current()
            .snap_curves(&top, SketchSpace::Planar, &part.hidden())
            .is_empty()
    );
}

#[test]
fn a_sketch_beside_a_model_offers_its_curves_after_the_edges() {
    let block = block();
    let state = block.part.current();
    let front = BasePlane::Front.frame(false);
    let curves = state.snap_curves(&front, SketchSpace::Planar, &[]);
    let edges = state.snap_curves(&front, SketchSpace::Planar, &[block.part.features()[0].name()]);
    assert!(!edges.is_empty(), "the edges of the block, seen from the front");
    assert_eq!(curves[..edges.len()], edges[..], "the edges come first");
    let lines: Vec<&Name> = curves[edges.len()..].iter().map(|c| &c.name).collect();
    // Seen from the front, the lines along y of the rectangle on Top stand along the normal: points, no curves.
    assert_eq!(lines, [&block.lines[0], &block.lines[2]]);
}

/// A pipe of radius 1.5 along y through a column of radius 5 along z, both through the origin plane, the axis of the
/// pipe at x = 2, built in `part`; returns the face of the pipe on the side of positive y. The pipe leaves the column
/// in a ring, a B-spline edge that runs over the column at x between 0.5 and 3.5 and turns at both ends of that range,
/// and ends in a circle at y = 15.
fn a_pipe_through_a_column(part: &mut Part) -> Reference {
    let column = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 5.0));
    let column = extrude_with(part, column, ExtrudeExtent::Symmetric(20.0), false).expect("the column");
    let pipe = sketch_on(part, PlaneChoice::Base(BasePlane::Front), &circle(2.0, 0.0, 1.5));
    let scope = vec![body_reference(part, column)];
    let pipe = extrude_into(
        part,
        pipe,
        &[0],
        ExtrudeExtent::Symmetric(30.0),
        false,
        ToolOperation::Add(scope),
    )
    .expect("the pipe");
    let state = part.state_after(pipe).expect("computed");
    let world = state.world();
    let face = world
        .faces()
        .iter()
        .find(|(face, f)| {
            let edges = world.edges_and_vertices(&[*face]).0;
            matches!(f.surface(), pm_geometry::Surface::Cylinder(_))
                && edges.len() == 2
                && edges
                    .iter()
                    .any(|&e| matches!(world.edge(e).curve(), pm_geometry::Curve::Nurbs(_)))
                && edges
                    .iter()
                    .any(|&e| pm_geometry::CurveEval::eval(world.edge(e).curve(), 0.0).y > 0.0)
        })
        .map(|(id, _)| id)
        .expect("the face of the pipe");
    Reference::new(state, world.face(face).name().clone()).expect("the face exists")
}

#[test]
fn a_ring_whose_image_runs_out_and_back_converts_into_the_arc_it_covers() {
    // Seen along z the ring of the pipe on the column runs along the circle x² + y² = 25 from x = 0.5 to x = 3.5 and
    // back, above and below the plane of the axis of the pipe: two arcs that lie on one another, which the sketch
    // holds once, from the one fold to the other. The circle at the end of the pipe is edge-on, a line.
    let mut part = Part::new(Arc::new(Collect::default()));
    let source = a_pipe_through_a_column(&mut part);
    let at = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &[convert(vec![source], false)],
    );
    let sketch = solved_sketch(&part, at);
    let fixed: Vec<_> = sketch
        .entities()
        .filter_map(|(_, e)| match &e.geometry {
            EntityGeometry::FixedCurve(f) => Some(f),
            _ => None,
        })
        .collect();
    assert_eq!(fixed.len(), 1, "the ring is one arc");
    // The arc, the line of the circle at the end, and the two generators of the pipe where the plane cuts it.
    assert_eq!(sketch.entities().count(), 4);
    let arc = fixed[0];
    let [start, end] = arc.ends.expect("the folds are its ends");
    let (start, end) = (sketch.point(start).position, sketch.point(end).position);
    let (near, far) = if start.x < end.x { (start, end) } else { (end, start) };
    assert!(near.dist(Vec3::new(0.5, 4.974_937_187_587_153, 0.0)) < 1e-4, "{near:?}");
    assert!(far.dist(Vec3::new(3.5, 3.570_714_214_271_426, 0.0)) < 1e-4, "{far:?}");
    // Every place of the arc lies on the circle of the column between its ends, within the accuracy of the edge.
    for k in 0..=40 {
        let p = pm_geometry::CurveEval::eval(&*arc.curve, arc.t0 + (arc.t1 - arc.t0) * f64::from(k) / 40.0);
        assert!((p.length() - 5.0).abs() < 1e-4, "{p:?} is off the circle of the column");
        assert!(p.x > 0.5 - 1e-4 && p.x < 3.5 + 1e-4, "{p:?} lies beyond the folds");
    }
}

#[test]
fn the_side_of_a_stretch_two_lines_share_is_named_after_each() {
    // The rectangle [0, 20] × [0, 10] drawn after a line a on its lower side, whose name sorts first: in the middle of
    // it, over all of it, over its first half. The sides on y = 0 lie on one plane and are one face, named after a and
    // after the lower side of the rectangle, merged, whichever stretch a covers.
    for (a0, a1) in [(5.0, 15.0), (0.0, 20.0), (0.0, 10.0)] {
        let mut edits: Vec<SketchEdit> = [(a0, 0.0), (a1, 0.0), (0.0, 0.0), (20.0, 0.0), (20.0, 10.0), (0.0, 10.0)]
            .iter()
            .map(|&(x, y)| SketchEdit::AddPoint {
                position: Vec3::new(x, y, 0.0),
            })
            .collect();
        for (start, end) in [(0, 1), (2, 3), (3, 4), (4, 5), (5, 2)] {
            edits.push(SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(start),
                    end: created(end),
                }),
                construction: false,
            });
        }
        let mut part = Part::new(Arc::new(Collect::default()));
        let (feature, _, names) = sketch_feature(&mut part, &edits);
        let (a, lower) = (names[6][0].clone(), names[7][0].clone());
        part.insert(feature);
        part.regenerate(0).expect("the sketch regenerates");
        let region = region_reference(&part, 0, 0);
        let name = part.new_feature_name(Token::Extrude);
        part.insert(extrude(name.clone(), vec![region], 5.0));
        part.regenerate(1).expect("the extrusion regenerates");
        let side = |entity: &Name| Name::created(name.clone(), Token::Side, vec![entity.clone()]);
        let state = part.state_after(1).expect("computed");
        let of_lower: Vec<Name> = state
            .world()
            .faces()
            .iter()
            .map(|(_, f)| f.name().clone())
            .filter(|n| n.parts().contains(&side(&lower)))
            .collect();
        assert_eq!(
            of_lower,
            vec![Name::merged(vec![side(&a), side(&lower)])],
            "a from {a0} to {a1}"
        );
    }
}
