//! Tests of the offset surface feature over the part: the walls of an open box offset to either side as a new sheet,
//! the names of its faces, and the failures a user can cause.

use pm_analysis::prelude::*;
use pm_naming::{Name, Reference, Token};
use pm_operations::OffsetFacesError;
use pm_topology::BodyKind;

use crate::planar_tests::{box_walls, last, new_part, walls};
use crate::tests::circle;
use crate::tool_tests::{reference, sketch_on};
use crate::{BasePlane, Feature, FeatureError, OffsetSurfaceFeature, OperationError, ParameterError, Part, State};

/// Inserts an offset surface feature of the faces named `faces` and regenerates it; its index or the error.
fn offset(part: &mut Part, faces: &[Name], distance: f64, flip: bool) -> Result<usize, FeatureError> {
    let faces: Vec<Reference> = faces.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::OffsetSurface);
    let at = part.insert(Feature::OffsetSurface(OffsetSurfaceFeature::new(
        name, faces, distance, flip,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The names of the faces of every body of the state, in the order of the bodies and of their faces.
fn faces(state: &State) -> Vec<Name> {
    let world = state.world();
    state
        .bodies()
        .iter()
        .flat_map(|&body| world.body(body).faces())
        .map(|f| f.name().clone())
        .collect()
}

/// The areas of the bodies of the state, in its order.
fn areas(state: &State) -> Vec<f64> {
    let world = state.world();
    state
        .bodies()
        .iter()
        .map(|&body| world.body(body).area(1e-9).expect("converges"))
        .collect()
}

#[test]
fn the_walls_of_a_box_are_offset_to_either_side_as_a_new_sheet() {
    // Four walls around 20 × 10, 10 high: 600 of area. Their offset by 2 is a box of walls around 24 × 14 on one
    // side (760) and around 16 × 6 on the other (440); flipping the feature gives the other one. The walls stay.
    let mut found = Vec::new();
    for flip in [false, true] {
        let mut part = box_walls();
        let walls = faces(last(&part));
        assert_eq!(walls.len(), 4);
        let at = offset(&mut part, &walls, 2.0, flip).expect("the walls have an offset");
        let state = part.state_after(at).expect("computed");
        assert_eq!(state.bodies().len(), 2, "the walls and their offset");
        let world = state.world();
        let sheet = world.body(state.bodies()[1]);
        assert_eq!(sheet.kind(), BodyKind::Sheet);
        assert_eq!(
            (sheet.faces().count(), sheet.edges().count(), sheet.vertices().count()),
            (4, 12, 8)
        );
        let feature = part.features()[at].header().name().clone();
        assert_eq!(sheet.name(), &Name::created(feature.clone(), Token::Body, Vec::new()));
        // Every face is named after the wall it is the offset of.
        let mut named: Vec<Name> = sheet.faces().map(|f| f.name().clone()).collect();
        let mut expected: Vec<Name> = walls
            .iter()
            .map(|wall| Name::created(feature.clone(), Token::Face, vec![wall.clone()]))
            .collect();
        named.sort();
        expected.sort();
        assert_eq!(named, expected);
        assert!(
            sheet.edges().all(|e| e.name().is_some()),
            "named at the end of the feature"
        );
        let area = areas(state);
        assert!((area[0] - 600.0).abs() < 1e-6, "the walls stay: {}", area[0]);
        found.push(area[1]);
    }
    found.sort_by(f64::total_cmp);
    assert!(
        (found[0] - 440.0).abs() < 1e-6 && (found[1] - 760.0).abs() < 1e-6,
        "{found:?}"
    );
}

#[test]
fn a_distance_below_0_or_not_finite_is_refused() {
    for distance in [-2.0, f64::INFINITY, f64::NAN] {
        let mut part = box_walls();
        let walls = faces(last(&part));
        let failed = offset(&mut part, &walls, distance, false);
        assert!(
            matches!(
                failed,
                Err(FeatureError::Parameter(ParameterError::DistanceNegative { .. }))
            ),
            "{distance}: {failed:?}"
        );
    }
}

#[test]
fn the_walls_offset_by_0_are_a_copy_of_them_on_either_side() {
    // The general case at the distance 0: a new sheet of four faces on the surfaces of the walls, 600 of area, named
    // as every offset is; the side changes nothing.
    for flip in [false, true] {
        let mut part = box_walls();
        let walls = faces(last(&part));
        let at = offset(&mut part, &walls, 0.0, flip).expect("the walls have a copy");
        let state = part.state_after(at).expect("computed");
        assert_eq!(state.bodies().len(), 2, "the walls and their copy");
        let world = state.world();
        let (original, copy) = (world.body(state.bodies()[0]), world.body(state.bodies()[1]));
        assert_eq!(copy.kind(), BodyKind::Sheet);
        assert_eq!(
            (copy.faces().count(), copy.edges().count(), copy.vertices().count()),
            (4, 12, 8)
        );
        for face in copy.faces() {
            assert!(
                original.faces().any(|wall| wall.surface() == face.surface()),
                "every face on the surface of a wall"
            );
        }
        let feature = part.features()[at].header().name().clone();
        assert!(copy.faces().all(|f| {
            walls
                .iter()
                .any(|wall| f.name() == &Name::created(feature.clone(), Token::Face, vec![wall.clone()]))
        }));
        let area = areas(state);
        assert!(
            (area[0] - 600.0).abs() < 1e-6 && (area[1] - 600.0).abs() < 1e-6,
            "{area:?}"
        );
    }
}

#[test]
fn a_tube_offset_beyond_its_axis_fails_with_its_face() {
    // A tube of radius 5: towards its axis by 6 nothing is left of it, and the failure names the face of the tube and
    // the distance from which on that is so.
    let tube = || {
        let mut part = new_part();
        let names = sketch_on(&mut part, BasePlane::Top, &circle(0.0, 0.0, 5.0));
        let ring = names.last().expect("the circle")[0].clone();
        walls(&mut part, &[ring], 10.0);
        part
    };
    let mut outcomes = Vec::new();
    for flip in [false, true] {
        let mut part = tube();
        let mantle = faces(last(&part));
        assert_eq!(mantle.len(), 1);
        outcomes.push((offset(&mut part, &mantle, 6.0, flip), mantle[0].clone()));
    }
    let failures: Vec<_> = outcomes.iter().filter(|(outcome, _)| outcome.is_err()).collect();
    assert_eq!(failures.len(), 1, "towards the axis only");
    let (Err(FeatureError::Operation(failure)), mantle) = failures[0] else {
        panic!("a failure of the operation, got {:?}", failures[0].0);
    };
    let OperationError::OffsetFaces(OffsetFacesError::NothingLeft { reach, .. }) = failure.error else {
        panic!("nothing is left, got {:?}", failure.error);
    };
    assert!((reach - 5.0).abs() < 1e-12, "{reach}");
    assert_eq!(failure.objects, vec![mantle.clone()]);
}
