//! Tests of the thicken feature over the part: the walls of an open box thickened to either side and to both, the
//! names of the faces, and the failures a user can cause.

use pm_analysis::prelude::*;
use pm_naming::{Name, Reference, Token};
use pm_operations::{SkinError, ThickenError};
use pm_topology::BodyKind;

use crate::planar_tests::{box_walls, last, new_part, walls};
use crate::tests::{block, circle};
use crate::thicken::thicken_failure;
use crate::tool_tests::{reference, sketch_on};
use crate::{
    BasePlane, Feature, FeatureError, OperationError, ParameterError, Part, State, ThickenFeature, ThickenSide,
};

/// Inserts a thicken feature of the bodies named `sheets` and regenerates it; its index or the error.
fn thicken(part: &mut Part, sheets: &[Name], thickness: f64, side: ThickenSide) -> Result<usize, FeatureError> {
    let sheets: Vec<Reference> = sheets.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::Thicken);
    let at = part.insert(Feature::Thicken(ThickenFeature::new(name, sheets, thickness, side)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The names of the bodies of the state, in its order.
fn bodies(state: &State) -> Vec<Name> {
    let world = state.world();
    state
        .bodies()
        .iter()
        .map(|&body| world.body(body).name().clone())
        .collect()
}

#[test]
fn the_walls_of_a_box_are_thickened_to_either_side_and_to_both() {
    // Four walls around 20 × 10, 10 high, that face outwards, by 2: in front the solid between the footprints
    // 20 × 10 and 24 × 14 (1360), behind between 16 × 6 and 20 × 10 (1040), on both sides between 16 × 6 and
    // 24 × 14 (2400). Ten faces: four per skin, and the sides at the top and at the bottom, each one ring.
    for (side, expected, kept) in [
        (ThickenSide::Front, 1360.0, 4),
        (ThickenSide::Behind, 1040.0, 4),
        (ThickenSide::Both, 2400.0, 0),
    ] {
        let mut part = box_walls();
        let sheets = bodies(last(&part));
        let walls: Vec<Name> = {
            let state = last(&part);
            let world = state.world();
            world
                .body(state.bodies()[0])
                .faces()
                .map(|f| f.name().clone())
                .collect()
        };
        let at = thicken(&mut part, &sheets, 2.0, side).expect("the walls thicken");
        let state = part.state_after(at).expect("computed");
        assert_eq!(bodies(state), sheets, "the solid has the name of its sheet");
        let world = state.world();
        let solid = world.body(state.bodies()[0]);
        assert_eq!(solid.kind(), BodyKind::Solid);
        let volume = solid.mass_properties(1e-9).expect("converges").volume;
        assert!((volume - expected).abs() < 1e-6, "{side:?}: {volume}");
        assert_eq!(solid.faces().count(), 10, "{side:?}");
        // Where a skin is the sheet itself, its faces keep their names; the others are named after them.
        let names: Vec<Name> = solid.faces().map(|f| f.name().clone()).collect();
        assert_eq!(
            names.iter().filter(|name| walls.contains(name)).count(),
            kept,
            "{side:?}"
        );
        let feature = part.features()[at].header().name().clone();
        for (token, expected) in [
            (Token::Front, side != ThickenSide::Behind),
            (Token::Back, side != ThickenSide::Front),
        ] {
            for wall in &walls {
                let image = Name::created(feature.clone(), token, vec![wall.clone()]);
                assert_eq!(names.contains(&image), expected, "{side:?} {token:?}");
            }
        }
        assert!(
            solid.edges().all(|e| e.name().is_some()),
            "named at the end of the feature"
        );
    }
}

#[test]
fn a_thickness_that_is_not_positive_and_a_solid_are_refused() {
    for thickness in [0.0, -2.0, f64::INFINITY] {
        let mut part = box_walls();
        let sheets = bodies(last(&part));
        let failed = thicken(&mut part, &sheets, thickness, ThickenSide::Front);
        assert!(
            matches!(
                failed,
                Err(FeatureError::Parameter(ParameterError::LengthNotPositive { .. }))
            ),
            "{thickness}: {failed:?}"
        );
    }
    let mut solid = block().part;
    let body = bodies(last(&solid));
    let failed = thicken(&mut solid, &body, 2.0, ThickenSide::Front);
    assert!(
        matches!(failed, Err(FeatureError::Parameter(ParameterError::NotSheet { .. }))),
        "{failed:?}"
    );
}

#[test]
fn a_tube_thickened_beyond_its_axis_fails_with_its_face() {
    // A tube of radius 5: towards its axis by 6 it has no skin, and the failure names the face of the tube; away
    // from the axis it thickens.
    let tube = || {
        let mut part = new_part();
        let names = sketch_on(&mut part, BasePlane::Top, &circle(0.0, 0.0, 5.0));
        let ring = names.last().expect("the circle")[0].clone();
        walls(&mut part, &[ring], 10.0);
        part
    };
    let mut failures = 0;
    for side in [ThickenSide::Front, ThickenSide::Behind] {
        let mut part = tube();
        let sheets = bodies(last(&part));
        let mantle: Vec<Name> = {
            let state = last(&part);
            let world = state.world();
            world
                .body(state.bodies()[0])
                .faces()
                .map(|f| f.name().clone())
                .collect()
        };
        match thicken(&mut part, &sheets, 6.0, side) {
            Ok(at) => {
                let state = part.state_after(at).expect("computed");
                let world = state.world();
                assert_eq!(world.body(state.bodies()[0]).kind(), BodyKind::Solid);
            }
            Err(FeatureError::Operation(failure)) => {
                failures += 1;
                assert!(matches!(
                    failure.error,
                    OperationError::Thicken(ThickenError::Skin(SkinError::SurfaceEnds(_)))
                ));
                assert_eq!(failure.objects, mantle);
            }
            Err(other) => panic!("{other:?}"),
        }
    }
    assert_eq!(failures, 1, "towards the axis only");
}

#[test]
fn a_failure_names_its_object_and_its_place() {
    let part = box_walls();
    let state = last(&part);
    let world = state.world();
    let body = world.body(state.bodies()[0]);
    let edge = body
        .edges()
        .find(|edge| edge.lanes().count() == 2)
        .expect("a corner of the walls");
    let vertex = edge.start().expect("no ring");
    let named = |error: ThickenError| {
        let FeatureError::Operation(failure) = thicken_failure(world, error) else {
            panic!("a failure of the operation");
        };
        (failure.objects, failure.position)
    };
    let at = vertex.point();
    let of_edge = vec![edge.name().expect("named").clone()];
    let apart = ThickenError::FacesPart {
        edge: edge.id(),
        at: edge.t0(),
        angle: 1.5,
    };
    assert_eq!(named(apart), (of_edge.clone(), Some(at)));
    assert_eq!(named(ThickenError::SideFails(edge.id())), (of_edge, None));
    let of_vertex = vec![vertex.name().expect("named").clone()];
    for error in [
        ThickenError::Skin(SkinError::VertexSplits(vertex.id())),
        ThickenError::Skin(SkinError::OverlapsAtRim(vertex.id())),
        ThickenError::SidesDoNotClose(vertex.id()),
    ] {
        assert_eq!(named(error), (of_vertex.clone(), Some(vertex.point())), "{error:?}");
    }
}
