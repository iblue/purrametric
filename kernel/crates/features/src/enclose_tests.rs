//! Tests of the enclose feature over the part: sheets that hang over around a box, a sheet that divides it, a solid as
//! its floor; which regions stay and how the picks follow them; the names; and the failures a user can cause.

use std::collections::BTreeSet;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_expression::Number;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_operations::KnitError;
use pm_topology::BodyKind;

use crate::planar_tests::last;
use crate::project_curve_tests::source_spline;
use crate::surface_tests::polyline;
use crate::tests::{Collect, near, rectangle};
use crate::tool_tests::{reference, region, sketch_on};
use crate::trim_tests::{add_sheet, extruded, named};
use crate::{
    BasePlane, EncloseFeature, Feature, FeatureError, FeatureParameter, OperationError, ParameterError, Part,
    PiecePick, ProfileResult, State, ToolOperation, TrimPiece,
};

/// The height of the walls, which stand on z = 0.
const HEIGHT: f64 = 10.0;

/// The side of y = 0 a sketch in the plane Front is extruded to.
fn side() -> f64 {
    BasePlane::Front.normal().y.signum()
}

/// Four walls around x from −6 to 6 and |y| from 10 to 20 on the side of [`side`], each longer than its side of the
/// box; their names.
fn four_walls(part: &mut Part) -> Vec<Name> {
    let s = side();
    let mut walls = Vec::new();
    for x in [-6.0, 6.0] {
        walls.push(add_sheet(part, (x, 7.0 * s), (x, 23.0 * s), HEIGHT));
    }
    for y in [10.0 * s, 20.0 * s] {
        walls.push(add_sheet(part, (-9.0, y), (9.0, y), HEIGHT));
    }
    walls
}

/// A flat sheet at the height `z` that reaches beyond the walls; its name.
fn deck(part: &mut Part, z: f64) -> Name {
    let names = sketch_on(part, BasePlane::Front, &polyline(&[(-15.0, z), (15.0, z)]));
    let line = reference(part, &names[2][0]);
    extruded(part, vec![line], 30.0, ProfileResult::Surface)
}

/// A part with the walls and decks at 2 and 8: around a box of 12 · 10 · 6.
fn six_sheets() -> (Part, Vec<Name>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut sheets = four_walls(&mut part);
    sheets.extend([2.0, 8.0].map(|z| deck(&mut part, z)));
    (part, sheets)
}

/// The feature that encloses with `sheets` and `solids`, with nothing picked.
fn enclose(part: &mut Part, sheets: &[Name], solids: &[Name]) -> EncloseFeature {
    let references = |part: &Part, names: &[Name]| names.iter().map(|name| reference(part, name)).collect();
    let (sheets, solids) = (references(part, sheets), references(part, solids));
    EncloseFeature::new(part.new_feature_name(Token::Enclose), sheets, solids)
}

/// Inserts `enclose` and regenerates it; its index or the error, with which the feature stays in the part.
fn insert(part: &mut Part, enclose: EncloseFeature) -> Result<usize, FeatureError> {
    let at = part.insert(Feature::Enclose(enclose));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The regions of `enclose` on the last state of `part`.
fn regions(part: &Part, enclose: &EncloseFeature) -> Vec<TrimPiece> {
    Feature::Enclose(enclose.clone())
        .trim_pieces(last(part))
        .expect("the regions are found")
        .expect("an enclose has regions")
}

/// References to those of `regions` with x of their marks above 1.
fn beyond_the_divider(regions: &[TrimPiece]) -> Vec<Reference> {
    regions
        .iter()
        .filter(|region| region.position.x > 1.0)
        .map(|region| Reference::restore(EntityKind::Body, region.name.clone()))
        .collect()
}

/// The volumes of the solids of `state`, ascending.
fn volumes(state: &State) -> Vec<f64> {
    let solids = state.bodies_of(BodyKind::Solid);
    let mut volumes: Vec<f64> = solids
        .map(|body| {
            state
                .world()
                .body(body)
                .measure()
                .expect("converges")
                .mass
                .expect("a solid")
                .volume
        })
        .collect();
    volumes.sort_by(f64::total_cmp);
    volumes
}

/// Whether no two objects of a kind have the same name in `state`, and every one has one.
fn names_are_unique(state: &State) -> bool {
    let world = state.world();
    let bodies: Vec<_> = state.bodies().iter().map(|&body| world.body(body)).collect();
    let unique = |names: Vec<Name>| names.iter().collect::<BTreeSet<_>>().len() == names.len();
    unique(bodies.iter().map(|b| b.name().clone()).collect())
        && unique(
            bodies
                .iter()
                .flat_map(|b| b.faces())
                .map(|f| f.name().clone())
                .collect(),
        )
        && unique(
            bodies
                .iter()
                .flat_map(|b| b.edges())
                .map(|e| e.name().expect("named").clone())
                .collect(),
        )
        && unique(
            bodies
                .iter()
                .flat_map(|b| b.vertices())
                .map(|v| v.name().expect("named").clone())
                .collect(),
        )
}

#[test]
fn sheets_that_hang_over_become_the_solid_between_them() {
    let (mut part, sheets) = six_sheets();
    let feature = enclose(&mut part, &sheets, &[]);
    let found = regions(&part, &feature);
    assert_eq!(found.len(), 1);
    let at = found[0].position;
    assert!(
        at.x.abs() < 6.0 && (10.0..20.0).contains(&at.y.abs()) && at.z > 2.0 && at.z < 8.0,
        "{at:?}"
    );
    assert!(found[0].sheet.is_none() && !found[0].picked);
    let faces: Vec<Name> = last(&part)
        .world()
        .faces()
        .iter()
        .map(|(_, face)| face.name().clone())
        .collect();
    insert(&mut part, feature).expect("a box");
    let state = last(&part);
    assert_eq!(state.bodies().len(), 1, "the sheets are used up");
    let body = state.world().body(state.bodies()[0]);
    assert!(near(volumes(state)[0], 12.0 * 10.0 * 6.0));
    assert_eq!((body.name(), body.faces().count()), (&found[0].name, 6));
    assert!(
        body.faces().all(|face| faces.contains(face.name())),
        "every face keeps the name of its sheet's"
    );
    assert!(names_are_unique(state));
}

#[test]
fn of_two_regions_the_picked_one_goes_or_stays() {
    let (mut part, mut sheets) = six_sheets();
    sheets.push(add_sheet(&mut part, (1.0, 7.0 * side()), (1.0, 23.0 * side()), HEIGHT));
    let feature = enclose(&mut part, &sheets, &[]);
    let found = regions(&part, &feature);
    assert_eq!(found.len(), 2);
    let at = insert(&mut part, feature.clone()).expect("two boxes");
    let both = volumes(last(&part));
    assert!(
        both.len() == 2 && near(both[0], 300.0) && near(both[1], 420.0),
        "{both:?}"
    );
    assert!(names_are_unique(last(&part)));
    let names: BTreeSet<Name> = last(&part)
        .bodies()
        .iter()
        .map(|&b| last(&part).world().body(b).name().clone())
        .collect();
    assert_eq!(names, found.iter().map(|region| region.name.clone()).collect());
    part.remove(at);
    for (meaning, expected) in [(PiecePick::Drop, 420.0), (PiecePick::Keep, 300.0)] {
        let picked = feature.clone().with_picks(beyond_the_divider(&found), meaning);
        assert_eq!(regions(&part, &picked).iter().filter(|region| region.picked).count(), 1);
        let at = insert(&mut part, picked).expect("one box");
        let left = volumes(last(&part));
        assert!(left.len() == 1 && near(left[0], expected), "{left:?}");
        part.remove(at);
    }
}

#[test]
fn a_pick_follows_its_region_when_the_sheets_change_and_when_it_is_divided() {
    let (mut part, mut sheets) = six_sheets();
    sheets.push(add_sheet(&mut part, (1.0, 7.0 * side()), (1.0, 23.0 * side()), HEIGHT));
    let feature = enclose(&mut part, &sheets, &[]);
    let name = feature.header().name().clone();
    let picks = beyond_the_divider(&regions(&part, &feature));
    let picked = feature.with_picks(picks.clone(), PiecePick::Drop);
    let at = insert(&mut part, picked).expect("one box");
    // The first wall becomes higher: the box is the same.
    let wall = part
        .features()
        .iter()
        .position(|f| matches!(f, Feature::Extrude(_)))
        .expect("an extrusion");
    let higher = part.features()[wall].with_number(FeatureParameter::Extent, Number::Real(1.5 * HEIGHT));
    part.replace(wall, higher);
    part.regenerate(wall).expect("one box");
    assert!(near(volumes(last(&part))[0], 420.0));
    // Another wall divides the region that was picked: both parts go.
    part.remove(at);
    sheets.push(add_sheet(&mut part, (4.0, 7.0 * side()), (4.0, 23.0 * side()), HEIGHT));
    let references = sheets.iter().map(|name| reference(&part, name)).collect();
    let feature = EncloseFeature::new(name, references, Vec::new()).with_picks(picks, PiecePick::Drop);
    assert_eq!(
        regions(&part, &feature).iter().filter(|region| region.picked).count(),
        2
    );
    insert(&mut part, feature).expect("one box");
    let left = volumes(last(&part));
    assert!(left.len() == 1 && near(left[0], 420.0), "{left:?}");
}

#[test]
fn a_solid_closes_a_region_and_stays_with_its_names() {
    // A block whose top at z = 2 is the floor.
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut sheets = four_walls(&mut part);
    sheets.push(deck(&mut part, 8.0));
    let low = if side() > 0.0 { 0.0 } else { -40.0 };
    sketch_on(&mut part, BasePlane::Top, &rectangle(-20.0, low, 40.0, 40.0));
    let profile = vec![region(&part, 0)];
    let block = extruded(&mut part, profile, 2.0, ProfileResult::Solid(ToolOperation::NewBody));
    let of_block = |state: &State| {
        let body = state.world().body(named(state, &block)[0]);
        let edges = body.edges().map(|edge| edge.name().expect("named").clone());
        body.faces()
            .map(|face| face.name().clone())
            .chain(edges)
            .collect::<BTreeSet<_>>()
    };
    let before = of_block(last(&part));
    let feature = enclose(&mut part, &sheets, std::slice::from_ref(&block));
    insert(&mut part, feature).expect("a box on the block");
    let state = last(&part);
    let found = volumes(state);
    assert!(
        found.len() == 2 && near(found[0], 720.0) && near(found[1], 40.0 * 40.0 * 2.0),
        "{found:?}"
    );
    assert_eq!(of_block(state), before, "the block keeps its names");
    assert!(names_are_unique(state));
}

#[test]
fn what_encloses_nothing_is_refused_by_name() {
    let (mut part, sheets) = six_sheets();
    let mut refused = |feature: EncloseFeature| {
        let error = insert(&mut part, feature).expect_err("refused");
        part.remove(part.features().len() - 1);
        match error {
            FeatureError::Parameter(error) => error,
            other => panic!("{other:?}"),
        }
    };
    let enclose = |sheets: &[Name], solids: &[Name]| {
        let references = |names: &[Name]| {
            let all = names
                .iter()
                .map(|name| Reference::restore(EntityKind::Body, name.clone()));
            all.collect()
        };
        EncloseFeature::new(
            Name::numbered(None, Token::Enclose, 1),
            references(sheets),
            references(solids),
        )
    };
    let mut open = sheets[..5].to_vec();
    let feature = enclose(&open, &[]);
    open.sort();
    assert_eq!(refused(feature), ParameterError::NothingEnclosed(open));
    assert_eq!(refused(enclose(&[], &[])), ParameterError::TooFewBodies { count: 0 });
    assert_eq!(
        refused(enclose(&sheets[..5], &sheets[5..])),
        ParameterError::NotSolid {
            body: sheets[5].clone()
        }
    );
    let first = sheets.iter().min().expect("six sheets").clone();
    assert_eq!(
        refused(enclose(&sheets, &[]).with_picks(Vec::new(), PiecePick::Keep)),
        ParameterError::NothingLeft { body: first }
    );
}

#[test]
fn a_region_that_touches_itself_is_refused_with_the_names_of_the_faces_that_meet_there() {
    // Two square columns in the box, which share the edge at x = 0 and |y| = 15, where the first two walls cross.
    let (mut part, mut sheets) = six_sheets();
    let s = side();
    let walls = [
        ((0.0, 12.0), (0.0, 18.0)),
        ((-3.0, 15.0), (3.0, 15.0)),
        ((-3.0, 12.0), (-3.0, 15.0)),
        ((-3.0, 12.0), (0.0, 12.0)),
        ((3.0, 15.0), (3.0, 18.0)),
        ((0.0, 18.0), (3.0, 18.0)),
    ];
    let walls = walls.map(|(a, b)| add_sheet(&mut part, (a.0, a.1 * s), (b.0, b.1 * s), HEIGHT));
    let world = last(&part).world();
    let mut crossing: Vec<Name> = walls[..2]
        .iter()
        .map(|wall| {
            let sheet = last(&part)
                .bodies()
                .iter()
                .find(|&&body| world.body(body).name() == wall);
            let body = world.body(*sheet.expect("the wall"));
            body.faces().next().expect("a face").name().clone()
        })
        .collect();
    crossing.sort();
    sheets.extend(walls);
    let feature = enclose(&mut part, &sheets, &[]);
    let error = insert(&mut part, feature).expect_err("no thickness at the edge");
    let FeatureError::Operation(failure) = &error else {
        panic!("{error:?}");
    };
    assert!(
        matches!(&failure.error, OperationError::Knit(error) if matches!(**error, KnitError::Pinched(_))),
        "{failure:?}"
    );
    assert_eq!(failure.objects, crossing);
}

#[test]
fn a_sheet_along_a_spline_divides_the_box_in_two_halves_with_its_curved_face_in_both() {
    // The box of 12 · 10 · 6 between z = 2 and 8, and a wave across it that is symmetric about the point x = 0, z = 5:
    // what lies above it is what lies below, turned.
    let (mut part, mut sheets) = six_sheets();
    let points = [(-15.0, 4.0), (-7.0, 6.5), (0.0, 5.0), (7.0, 3.5), (15.0, 6.0)];
    let wave = source_spline(&mut part, BasePlane::Front, &points);
    sheets.push(extruded(&mut part, wave, 30.0, ProfileResult::Surface));
    let feature = enclose(&mut part, &sheets, &[]);
    insert(&mut part, feature).expect("the wave crosses every wall");
    let state = last(&part);
    let found = volumes(state);
    assert_eq!(found.len(), 2);
    assert!(found.iter().all(|&volume| near(volume, 360.0)), "{found:?}");
    assert!(names_are_unique(state));
}
