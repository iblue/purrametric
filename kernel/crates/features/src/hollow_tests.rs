//! Tests of the hollow feature over the part: the block 20 × 10 × 5 hollowed open at its top with walls inside and
//! outside, hollowed closed around a cavity, the names of the walls, and the failures a user can cause.

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_naming::{Name, Reference, Token};
use pm_numerics::Vec3;
use pm_operations::SkinError;
use pm_oriented_geometry::prelude::*;
use pm_topology::BodyKind;

use crate::planar_tests::{box_walls, last};
use crate::tests::block;
use crate::tool_tests::reference;
use crate::{FeatureError, HollowFeature, HollowSide, OperationError, ParameterError, Part, State};

/// Inserts a hollow feature opening the faces named `faces` and hollowing the bodies named `bodies` closed, and
/// regenerates it; its index or the error.
fn hollow(
    part: &mut Part,
    faces: &[Name],
    bodies: &[Name],
    thickness: f64,
    side: HollowSide,
) -> Result<usize, FeatureError> {
    let faces: Vec<Reference> = faces.iter().map(|name| reference(part, name)).collect();
    let bodies: Vec<Reference> = bodies.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::Hollow);
    let at = part.insert(crate::Feature::Hollow(HollowFeature::new(
        name, faces, bodies, thickness, side,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The name of the face of the only body of `state` whose normal at its inner point is `normal`.
fn face_facing(state: &State, normal: Vec3) -> Name {
    let world = state.world();
    world
        .body(state.bodies()[0])
        .faces()
        .find(|f| f.normal(f.inner_point()).coincides(normal, 1e-9))
        .expect("a face of that normal")
        .name()
        .clone()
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

/// The volume of the only body of `state`.
fn volume(state: &State) -> f64 {
    let world = state.world();
    world
        .body(state.bodies()[0])
        .mass_properties(1e-9)
        .expect("converges")
        .volume
}

#[test]
fn a_block_open_at_its_top_has_walls_inside_or_outside() {
    // The block 20 × 10 × 5 open at its top, walls of 1: inside it keeps its size and loses the box 18 × 8 × 4
    // (1000 − 576), outside it grows to 22 × 12 × 6 around the block, open where its top was (1584 − 1000 + the
    // block's top that stays open, so 584). Eleven faces either way: five outer walls, five inner ones, the rim.
    for (side, expected) in [
        (HollowSide::Inside, 1000.0 - 576.0),
        (HollowSide::Outside, 22.0 * 12.0 * 6.0 - 1000.0),
    ] {
        let mut part = block().part;
        let before = bodies(last(&part));
        let top = face_facing(last(&part), Vec3::Z);
        let at = hollow(&mut part, std::slice::from_ref(&top), &[], 1.0, side).expect("the block hollows");
        let state = part.state_after(at).expect("computed");
        assert_eq!(bodies(state), before, "the walls have the name of the solid");
        let world = state.world();
        let walls = world.body(state.bodies()[0]);
        assert_eq!(walls.kind(), BodyKind::Solid);
        assert!((volume(state) - expected).abs() < 1e-6, "{side:?}: {}", volume(state));
        assert_eq!(walls.faces().count(), 11, "{side:?}");
        // Every face of the block but the top has a wall named after it.
        let feature = part.features()[at].header().name().clone();
        let names: Vec<Name> = walls.faces().map(|f| f.name().clone()).collect();
        let sources: Vec<Name> = {
            let input = part.state_after(at - 1).expect("computed");
            let world = input.world();
            world
                .body(input.bodies()[0])
                .faces()
                .map(|f| f.name().clone())
                .collect()
        };
        for source in &sources {
            let wall = Name::created(feature.clone(), Token::Offset, vec![source.clone()]);
            assert_eq!(names.contains(&wall), *source != top, "{side:?} {source:?}");
        }
        assert!(
            walls.edges().all(|e| e.name().is_some()),
            "named at the end of the feature"
        );
    }
}

#[test]
fn a_block_hollowed_closed_keeps_a_cavity() {
    // Closed, walls of 1 inside: the block keeps its faces and gets the cavity 18 × 8 × 3 as a second shell.
    let mut part = block().part;
    let solid = bodies(last(&part));
    let at = hollow(&mut part, &[], &solid, 1.0, HollowSide::Inside).expect("the block hollows");
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let walls = world.body(state.bodies()[0]);
    assert_eq!(walls.shells().count(), 2);
    assert_eq!(walls.faces().count(), 12);
    assert!(
        (volume(state) - (1000.0 - 18.0 * 8.0 * 3.0)).abs() < 1e-6,
        "{}",
        volume(state)
    );
}

#[test]
fn a_thickness_that_is_not_positive_a_sheet_no_face_left_and_walls_too_thick_are_refused() {
    for thickness in [0.0, -2.0, f64::INFINITY] {
        let mut part = block().part;
        let top = face_facing(last(&part), Vec3::Z);
        let failed = hollow(&mut part, &[top], &[], thickness, HollowSide::Inside);
        assert!(
            matches!(
                failed,
                Err(FeatureError::Parameter(ParameterError::LengthNotPositive { .. }))
            ),
            "{thickness}: {failed:?}"
        );
    }
    let mut sheets = box_walls();
    let walls = bodies(last(&sheets));
    let failed = hollow(&mut sheets, &[], &walls, 1.0, HollowSide::Inside);
    assert!(
        matches!(failed, Err(FeatureError::Parameter(ParameterError::NotSolid { .. }))),
        "{failed:?}"
    );
    // Every face of the block open: no face is left to become a wall.
    let mut part = block().part;
    let all: Vec<Name> = {
        let state = last(&part);
        let world = state.world();
        world
            .body(state.bodies()[0])
            .faces()
            .map(|face| face.name().clone())
            .collect()
    };
    let solid = bodies(last(&part));
    let failed = hollow(&mut part, &all, &[], 1.0, HollowSide::Inside);
    assert!(
        matches!(&failed, Err(FeatureError::Parameter(ParameterError::EveryFaceOpen { body })) if *body == solid[0]),
        "{failed:?}"
    );
    // Walls of 3 from both sides of the block 5 high: its top and its bottom would pass each other.
    let mut part = block().part;
    let solid = bodies(last(&part));
    let failed = hollow(&mut part, &[], &solid, 3.0, HollowSide::Inside);
    assert!(
        matches!(
            &failed,
            Err(FeatureError::Operation(failure)) if matches!(
                failure.error,
                OperationError::Skin(SkinError::Collapses(_) | SkinError::LoopsPass(_))
            ) && !failure.objects.is_empty()
        ),
        "{failed:?}"
    );
}
