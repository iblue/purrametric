//! Tests of the pieces of the curves of sketches in a state: finding them by name, their box and curve, resolving
//! references to them and to their entities, and the failure where they cannot be formed.

use pm_geometry::CurveEval;
use pm_naming::{EntityKind, Name, Reference, Relation, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_sketch::{EntityGeometry, LineEntity, PointEntity, Sketch, SketchEdit, SketchError};

use crate::planar_tests::{last, new_part};
use crate::prelude::*;
use crate::reference::{Located, Need};
use crate::regeneration::resolve_parameter;
use crate::tests::created;
use crate::tool_tests::sketch_on;
use crate::{BasePlane, Feature, FeatureError, MeowNurbsFeature, Part, PlaneChoice, SketchFeature};

/// The edits of the lines `[x0, y0, x1, y1]` from (x0, y0) to (x1, y1) in the plane of a sketch, in their order: per
/// line two points and the line, the line at edit 3·i + 2.
pub(crate) fn lines(ends: &[[f64; 4]]) -> Vec<SketchEdit> {
    let mut edits = Vec::new();
    for &[x0, y0, x1, y1] in ends {
        let first = edits.len();
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(x0, y0, 0.0),
        });
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(x1, y1, 0.0),
        });
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(first),
                end: created(first + 1),
            }),
            construction: false,
        });
    }
    edits
}

/// The sides of the square from (0, 0) to (20, 10), each running on by 5 beyond the corners: every side is cut at two
/// corners into three pieces, the middle one between the corners. Lines 1 to 4: bottom, right, top, left.
pub(crate) fn hash() -> Vec<SketchEdit> {
    lines(&[
        [-5.0, 0.0, 25.0, 0.0],
        [20.0, -5.0, 20.0, 15.0],
        [25.0, 10.0, -5.0, 10.0],
        [0.0, 15.0, 0.0, -5.0],
    ])
}

/// The middle pieces of the four sides of `hash` in the state after the last feature, side by side.
pub(crate) fn middles(part: &Part) -> Vec<Name> {
    let entry = last(part).sketches().last().expect("a sketch");
    let pieces = entry.pieces().expect("the pieces are formed");
    let mut found = Vec::new();
    for (entity, _) in entry.sketch.entities() {
        let of: Vec<_> = pieces.iter().filter(|p| p.entity == entity).collect();
        assert_eq!(of.len(), 3, "a side is cut at two corners");
        found.push(of[1].name.clone());
    }
    found
}

/// The line `line` of the sketch after the last feature.
fn line_name(part: &Part, line: u32) -> Name {
    let sketch = last(part).sketches().last().expect("a sketch").name.clone();
    Name::numbered(Some(sketch), Token::Line, line)
}

#[test]
fn a_piece_is_found_by_its_name_with_its_curve_and_box_in_the_world() {
    let mut part = new_part();
    sketch_on(&mut part, BasePlane::Top, &hash());
    let state = last(&part);
    let middle = middles(&part)[0].clone();
    let located = state.locate(&middle).expect("the piece is in the state");
    assert!(matches!(located, Located::SketchPiece(0, 1)), "{located:?}");
    assert_eq!(located.kind(), EntityKind::SketchPiece);
    assert_eq!(state.name_of(located), middle);
    // The bottom side from (0, 0) to (20, 0) of the sketch on Top, carried into the world.
    let (curve, t0, t1) = state.curve_of(located).expect("a curve").expect("a piece has one");
    let frame = state.sketch_at(0).sketch.frame();
    assert!(curve.eval(t0).coincides(frame.global(Vec3::ZERO), 1e-9));
    assert!(curve.eval(t1).coincides(frame.global(Vec3::new(20.0, 0.0, 0.0)), 1e-9));
    let bounds = state.bounding_box(&middle, &middle).expect("a box");
    assert!(bounds.min.coincides(Vec3::ZERO, 1e-9) && bounds.max.coincides(Vec3::new(20.0, 0.0, 0.0), 1e-9));
    // The candidates of a piece: the pieces of the entity, not the entity, which has pieces.
    let candidates = state.candidates(&middle, EntityKind::SketchPiece);
    assert_eq!(
        candidates,
        vec![
            Located::SketchPiece(0, 0),
            Located::SketchPiece(0, 1),
            Located::SketchPiece(0, 2)
        ]
    );
}

#[test]
fn a_reference_to_a_piece_resolves_to_it_and_one_to_the_entity_reaches_every_piece_where_pieces_are_taken() {
    let mut part = new_part();
    sketch_on(&mut part, BasePlane::Top, &hash());
    let state = last(&part);
    let middle = middles(&part)[0].clone();
    let piece = Reference::new(state, middle.clone()).expect("the piece exists");
    assert_eq!(piece.kind(), EntityKind::SketchPiece);
    let resolved = piece.resolve(state, Need::One).expect("resolves");
    assert_eq!(
        (resolved.hits, resolved.relations),
        (vec![Located::SketchPiece(0, 1)], vec![Relation::Same])
    );
    // The entity, taken whole as today.
    let bottom = line_name(&part, 1);
    let entity = Reference::new(state, bottom.clone()).expect("the entity exists");
    assert_eq!(entity.kind(), EntityKind::SketchEntity);
    let resolved = entity.resolve(state, Need::One).expect("resolves");
    assert!(matches!(resolved.hits[..], [Located::SketchEntity(0, _)]));
    // The name of the entity where pieces are taken: each of its pieces, as its whole.
    let whole = Reference::restore(EntityKind::SketchPiece, bottom);
    let resolved = whole.resolve(state, Need::Many).expect("resolves");
    assert_eq!(resolved.hits.len(), 3);
    assert!(
        resolved.relations.iter().all(|&r| r == Relation::Inside),
        "{resolved:?}"
    );
}

#[test]
fn a_reference_to_a_piece_whose_cuts_are_gone_takes_the_whole_entity() {
    let mut part = new_part();
    sketch_on(&mut part, BasePlane::Top, &hash());
    let middle = middles(&part)[0].clone();
    let piece = Reference::new(last(&part), middle).expect("the piece exists");
    // The same sketch with only its bottom side: Line 1 is not cut any more.
    replace_sketch(&mut part, &lines(&[[-5.0, 0.0, 25.0, 0.0]]));
    let state = last(&part);
    assert!(state.sketch_at(0).pieces().is_ok_and(|p| p.is_empty()));
    let resolved = piece.resolve(state, Need::One).expect("resolves");
    assert!(
        matches!(resolved.hits[..], [Located::SketchEntity(0, _)]),
        "{resolved:?}"
    );
    assert_eq!(resolved.relations, vec![Relation::Contains]);
}

#[test]
fn a_reference_to_a_piece_of_a_sketch_whose_pieces_cannot_be_formed_fails_with_the_reason() {
    let mut part = new_part();
    sketch_on(&mut part, BasePlane::Top, &hash());
    let middle = middles(&part)[0].clone();
    let piece = Reference::new(last(&part), middle.clone()).expect("the piece exists");
    // Two point entities on Line 1 beside its start, each within the linear resolution of the one before: a chain of
    // close points, which the regions do not see, as they take no point entities.
    let mut edits = hash();
    for step in [0.9, 1.8] {
        let first = edits.len();
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(-5.0 + step * LINEAR_RESOLUTION, 0.0, 0.0),
        });
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Point(PointEntity { point: created(first) }),
            construction: false,
        });
    }
    replace_sketch(&mut part, &edits);
    let state = last(&part);
    let entry = state.sketch_at(0);
    assert!(!entry.regions.is_empty());
    assert!(
        matches!(entry.pieces(), Err(SketchError::Crowded(_))),
        "{:?}",
        entry.pieces()
    );
    assert!(matches!(state.piece_failure(&middle), Some(SketchError::Crowded(_))));
    assert!(state.candidates(&middle, EntityKind::SketchPiece).is_empty());
    assert_eq!(state.locate(&middle), None);
    let error = resolve_parameter(&piece, 0, &MeowNurbsFeature::KINDS, state, Need::One).expect_err("no pieces");
    assert!(
        matches!(error, FeatureError::Sketch(SketchError::Crowded(_))),
        "{error:?}"
    );
}

/// Replaces the first feature of `part`, a sketch on Top, by the sketch of the same name drawn by `edits`, and
/// regenerates the part.
fn replace_sketch(part: &mut Part, edits: &[SketchEdit]) {
    let name = part.features()[0].header().name().clone();
    let (sketch, _) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(edits)
        .expect("the sketch solves");
    let feature = SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, sketch);
    part.replace(0, Feature::Sketch(feature));
    part.regenerate(0).expect("the sketch regenerates");
}
