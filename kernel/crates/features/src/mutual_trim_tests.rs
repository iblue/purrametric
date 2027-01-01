//! Tests of the mutual trim feature over the part: two walls that cross and a solid as a cutting body, trimmed at once;
//! what picking means; the join; how the picks follow the pieces when the sheets change; and the failures a user can
//! cause.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_expression::Number;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_topology::BodyKind;

use crate::planar_tests::last;
use crate::reference::ReferenceError;
use crate::seed_tests::{along_x, pattern};
use crate::surface_tests::polyline;
use crate::tests::{Collect, near, rectangle};
use crate::tool_tests::{reference, region, sketch_on};
use crate::trim_tests::{add_sheet, extruded, named};
use crate::{
    BasePlane, Feature, FeatureError, FeatureParameter, MutualTrimFeature, ParameterError, Part, PiecePick,
    ProfileResult, Seed, State, ToolOperation, TrimPiece,
};

/// The height of every wall.
const HEIGHT: f64 = 10.0;

/// A part with two walls that cross in the z axis: the one along x from −15 to 10, the one along y from −10 to 20; and
/// their names.
fn crossing_walls() -> (Part, Name, Name) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let x = add_sheet(&mut part, (-15.0, 0.0), (10.0, 0.0), HEIGHT);
    let y = add_sheet(&mut part, (0.0, -10.0), (0.0, 20.0), HEIGHT);
    (part, x, y)
}

/// The feature that trims `sheets` with each other, and with `solid`, with nothing picked.
fn mutual(part: &mut Part, sheets: &[&Name], solid: Option<&Name>) -> MutualTrimFeature {
    let sheets = sheets.iter().map(|name| reference(part, name)).collect();
    let solid = solid.map(|name| reference(part, name));
    MutualTrimFeature::new(part.new_feature_name(Token::MutualTrim), sheets, solid)
}

/// Inserts `trim` and regenerates it; its index or the error, with which the feature stays in the part.
fn insert(part: &mut Part, trim: MutualTrimFeature) -> Result<usize, FeatureError> {
    let at = part.insert(Feature::MutualTrim(trim));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The pieces of `trim` on the last state of `part`.
fn pieces(part: &Part, trim: &MutualTrimFeature) -> Vec<TrimPiece> {
    Feature::MutualTrim(trim.clone())
        .trim_pieces(last(part))
        .expect("the sheets are divided")
        .expect("a mutual trim has pieces")
}

/// References to those of `pieces` whose place `picked` accepts.
fn picks(pieces: &[TrimPiece], picked: impl Fn(&TrimPiece) -> bool) -> Vec<Reference> {
    pieces
        .iter()
        .filter(|piece| picked(piece))
        .map(|piece| Reference::restore(EntityKind::Body, piece.name.clone()))
        .collect()
}

/// Whether the piece lies on one of the short arms of the crossing walls: that along x > 0 and that along y < 0.
fn on_short_arm(piece: &TrimPiece) -> bool {
    piece.position.x > 1e-6 || piece.position.y < -1e-6
}

/// Per body of the state its area, in its order.
fn areas(state: &State) -> Vec<f64> {
    let bodies = state.bodies().iter();
    bodies
        .map(|&body| state.world().body(body).area(1e-9).expect("converges"))
        .collect()
}

#[test]
fn the_dropped_pieces_of_two_walls_go_and_the_others_are_one_corner() {
    let (mut part, x, y) = crossing_walls();
    let trim = mutual(&mut part, &[&x, &y], None);
    let found = pieces(&part, &trim);
    assert_eq!(found.len(), 4);
    assert!(found.iter().all(|piece| !piece.picked));
    let short = picks(&found, on_short_arm);
    assert_eq!(short.len(), 2);
    let trim = trim.with_picks(short, PiecePick::Drop);
    assert_eq!(pieces(&part, &trim).iter().filter(|piece| piece.picked).count(), 2);
    let at = insert(&mut part, trim).expect("a corner");
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    assert_eq!(state.bodies().len(), 1);
    let body = world.body(state.bodies()[0]);
    let first = if x < y { &x } else { &y };
    assert_eq!((body.kind(), body.name()), (BodyKind::Sheet, first));
    // The two walls of 15 and 20, which share the edge in the axis.
    assert_eq!(
        (body.faces().count(), body.edges().count(), body.vertices().count()),
        (2, 7, 6)
    );
    assert!(near(areas(state)[0], (15.0 + 20.0) * HEIGHT));
    assert_eq!(body.edges().filter(|edge| edge.lanes().count() == 2).count(), 1);
    assert!(body.edges().all(|e| e.name().is_some()) && body.vertices().all(|v| v.name().is_some()));
}

#[test]
fn keeping_the_other_pieces_is_the_same_and_without_the_join_the_sheets_stay_two() {
    let (mut part, x, y) = crossing_walls();
    let trim = mutual(&mut part, &[&x, &y], None);
    let long = picks(&pieces(&part, &trim), |piece| !on_short_arm(piece));
    let trim = trim.with_picks(long, PiecePick::Keep);
    let at = insert(&mut part, trim.clone()).expect("a corner");
    assert!(near(areas(last(&part))[0], (15.0 + 20.0) * HEIGHT));
    assert_eq!(last(&part).bodies().len(), 1);
    part.remove(at);
    insert(&mut part, trim.with_join(false)).expect("two walls that touch");
    let state = last(&part);
    let area_of = |name: &Name| state.world().body(named(state, name)[0]).area(1e-9).expect("converges");
    assert_eq!(state.bodies().len(), 2);
    assert!(near(area_of(&x), 15.0 * HEIGHT) && near(area_of(&y), 20.0 * HEIGHT));
}

#[test]
fn a_solid_cuts_the_sheets_and_stays_as_it_is() {
    // The block over x from −5 to 5 and y from 5 to 8, higher than the walls, across the long arm along y.
    let (mut part, x, y) = crossing_walls();
    sketch_on(&mut part, BasePlane::Top, &rectangle(-5.0, 5.0, 10.0, 3.0));
    let profile = vec![region(&part, 0)];
    let block = extruded(
        &mut part,
        profile,
        2.0 * HEIGHT,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    let before = last(&part).clone();
    let trim = mutual(&mut part, &[&x, &y], Some(&block));
    let found = pieces(&part, &trim);
    assert_eq!(
        found.len(),
        6,
        "the wall along y is cut at 0, 5 and 8, that along x at 0"
    );
    let within = |piece: &TrimPiece| piece.position.y > 5.0 && piece.position.y < 8.0;
    let dropped = picks(&found, |piece| on_short_arm(piece) || within(piece));
    assert_eq!(dropped.len(), 3);
    let at = insert(&mut part, trim.with_picks(dropped, PiecePick::Drop)).expect("the pieces outside stay");
    let state = part.state_after(at).expect("computed");
    let solid = named(state, &block);
    assert_eq!(solid.len(), 1);
    let (body, old) = (
        state.world().body(solid[0]),
        before.world().body(named(&before, &block)[0]),
    );
    assert_eq!(
        (body.faces().count(), body.edges().count(), body.vertices().count()),
        (old.faces().count(), old.edges().count(), old.vertices().count())
    );
    let mut sheets: Vec<f64> = state
        .bodies_of(BodyKind::Sheet)
        .map(|sheet| state.world().body(sheet).area(1e-9).expect("converges"))
        .collect();
    sheets.sort_by(f64::total_cmp);
    assert_eq!(sheets.len(), 2, "the corner up to the block, and what lies beyond it");
    assert!(near(sheets[0], 12.0 * HEIGHT) && near(sheets[1], (15.0 + 5.0) * HEIGHT));
}

#[test]
fn a_pick_follows_its_piece_when_the_walls_change_and_takes_what_it_is_cut_into() {
    let (mut part, x, y) = crossing_walls();
    let trim = mutual(&mut part, &[&x, &y], None);
    let short = picks(&pieces(&part, &trim), on_short_arm);
    let at = insert(&mut part, trim.with_picks(short, PiecePick::Drop)).expect("a corner");
    let Feature::MutualTrim(trim) = part.features()[at].clone() else {
        panic!("the mutual trim");
    };
    part.remove(at);
    // A third wall across the short arm along x cuts the dropped piece in two: both go.
    let third = add_sheet(&mut part, (5.0, -3.0), (5.0, 3.0), HEIGHT);
    let mut sheets = trim.sheets().to_vec();
    sheets.push(reference(&part, &third));
    let of_third = |piece: &TrimPiece| (piece.position.x - 5.0).abs() < 1e-6;
    let probe = MutualTrimFeature::new(trim.header().name().clone(), sheets, None)
        .with_picks(trim.picks().to_vec(), PiecePick::Drop);
    let found = pieces(&part, &probe);
    assert_eq!(found.len(), 2 + 3 + 2);
    for piece in found.iter().filter(|piece| !of_third(piece)) {
        assert_eq!(piece.picked, on_short_arm(piece), "{piece:?}");
    }
    assert!(found.iter().filter(|piece| of_third(piece)).all(|piece| !piece.picked));
}

#[test]
fn a_pick_whose_cut_no_longer_goes_through_is_lost() {
    // The arm x > 0 of the wall along x was cut off by a wall of the same height. That wall is lowered to half its height
    // since, and a shelf 4 above the ground cuts the arm: the piece below the shelf still borders on the wall, but what
    // lies above the shelf reaches over the wall to its other side.
    let (mut part, x, y) = crossing_walls();
    let names = sketch_on(&mut part, BasePlane::Right, &polyline(&[(-3.0, 4.0), (3.0, 4.0)]));
    let line = reference(&part, &names[2][0]);
    let shelf = extruded(&mut part, vec![line], 12.0, ProfileResult::Surface);
    let before = mutual(&mut part, &[&x, &y], None);
    let arm = picks(&pieces(&part, &before), |piece| piece.position.x > 1e-6);
    assert_eq!(arm.len(), 1);
    let wall = part
        .features()
        .iter()
        .position(|feature| y.owning_feature().as_ref() == Some(feature.name()))
        .expect("the wall along y");
    let lower = part.features()[wall].with_number(FeatureParameter::Extent, Number::Real(HEIGHT / 2.0));
    part.replace(wall, lower);
    part.regenerate(wall).expect("a lower wall");
    let trim = mutual(&mut part, &[&x, &y, &shelf], None).with_picks(arm, PiecePick::Drop);
    let found = pieces(&part, &trim);
    assert!(
        found.iter().filter(|piece| piece.sheet.as_ref() == Some(&x)).count() == 2,
        "{found:?}"
    );
    assert!(found.iter().all(|piece| !piece.picked));
    let error = insert(&mut part, trim).expect_err("the piece is part of a larger one");
    assert!(
        matches!(error, FeatureError::Reference(3, ReferenceError::Lost)),
        "{error:?}"
    );
}

#[test]
fn a_pick_whose_cut_is_gone_is_lost() {
    // Three walls, then the feature without the one that cut the picked piece off: the wall is one piece again.
    let (mut part, x, y) = crossing_walls();
    let far = add_sheet(&mut part, (5.0, -3.0), (5.0, 3.0), HEIGHT);
    let all = mutual(&mut part, &[&x, &y, &far], None);
    let end = picks(&pieces(&part, &all), |piece| piece.position.x > 5.0 + 1e-6);
    assert_eq!(end.len(), 1);
    let fewer = mutual(&mut part, &[&x, &y], None).with_picks(end, PiecePick::Drop);
    let picked = pieces(&part, &fewer);
    assert_eq!(picked.len(), 4, "the pieces are found although the pick is not");
    assert!(picked.iter().all(|piece| !piece.picked));
    let error = insert(&mut part, fewer).expect_err("the piece is part of a larger one");
    assert!(
        matches!(error, FeatureError::Reference(2, ReferenceError::Lost)),
        "{error:?}"
    );
}

#[test]
fn a_pattern_of_the_walls_and_their_trim_drops_the_pieces_of_every_copy() {
    // Three corners 40 apart along x, each of the walls of 15 and 20.
    let (mut part, x, y) = crossing_walls();
    let trim = mutual(&mut part, &[&x, &y], None);
    let short = picks(&pieces(&part, &trim), on_short_arm);
    insert(&mut part, trim.with_picks(short, PiecePick::Drop)).expect("a corner");
    let seed = part
        .features()
        .iter()
        .filter(|feature| !matches!(feature, Feature::Sketch(_)))
        .map(|feature| feature.name().clone())
        .collect();
    let at = pattern(&mut part, along_x(40.0, 3), Seed::Features(seed)).expect("three corners");
    let areas = areas(part.state_after(at).expect("computed"));
    assert_eq!(areas.len(), 3);
    assert!(
        areas.iter().all(|&area| near(area, (15.0 + 20.0) * HEIGHT)),
        "{areas:?}"
    );
}

#[test]
fn all_pieces_of_a_crossing_cannot_be_joined_but_stay_apart() {
    let (mut part, x, y) = crossing_walls();
    let trim = mutual(&mut part, &[&x, &y], None);
    let error = insert(&mut part, trim.clone()).expect_err("four pieces meet in one edge");
    part.remove(part.features().len() - 1);
    let faces: Vec<Name> = last(&part)
        .world()
        .faces()
        .iter()
        .map(|(_, face)| face.name().clone())
        .collect();
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::PiecesCrowded(named))
            if named.len() == 2 && named.iter().all(|name| faces.contains(name))),
        "{error:?}"
    );
    insert(&mut part, trim.with_join(false)).expect("two sheets that cross");
    assert_eq!(last(&part).bodies().len(), 2);
}

#[test]
fn what_cannot_be_trimmed_is_refused_by_name() {
    let (mut part, x, y) = crossing_walls();
    let far = add_sheet(&mut part, (50.0, 0.0), (60.0, 0.0), HEIGHT);
    sketch_on(&mut part, BasePlane::Top, &rectangle(-5.0, 5.0, 10.0, 3.0));
    let profile = vec![region(&part, 0)];
    let result = ProfileResult::Solid(ToolOperation::NewBody);
    let block = extruded(&mut part, profile, HEIGHT, result);
    let mut refused = |trim: MutualTrimFeature| {
        let error = insert(&mut part, trim).expect_err("refused");
        part.remove(part.features().len() - 1);
        match error {
            FeatureError::Parameter(error) => error,
            other => panic!("{other:?}"),
        }
    };
    let reference_to = |name: &Name| Reference::restore(EntityKind::Body, name.clone());
    let trim = |sheets: &[&Name], solid: Option<&Name>| {
        MutualTrimFeature::new(
            Name::numbered(None, Token::MutualTrim, 1),
            sheets.iter().map(|name| reference_to(name)).collect(),
            solid.map(reference_to),
        )
    };
    assert_eq!(refused(trim(&[&x], None)), ParameterError::TooFewBodies { count: 1 });
    assert_eq!(
        refused(trim(&[], Some(&block))),
        ParameterError::TooFewBodies { count: 1 }
    );
    assert_eq!(
        refused(trim(&[&x, &block], None)),
        ParameterError::NotSheet { body: block.clone() }
    );
    assert_eq!(
        refused(trim(&[&x], Some(&y))),
        ParameterError::NotSolid { body: y.clone() }
    );
    let mut apart = vec![x.clone(), far.clone()];
    apart.sort();
    assert_eq!(refused(trim(&[&x, &far], None)), ParameterError::NothingDivided(apart));
    let first = if x < y { x.clone() } else { y.clone() };
    assert_eq!(
        refused(trim(&[&x, &y], None).with_picks(Vec::new(), PiecePick::Keep)),
        ParameterError::NothingLeft { body: first }
    );
}
