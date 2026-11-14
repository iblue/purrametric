//! Tests of the appearance of a part: the precedence of the looks of a face, a feature and the part, setting and
//! clearing, the faces of a look after a regeneration, and that a look changes no state.

use pm_naming::Token;

use crate::tests::{block, extrude, face_reference};
use crate::{AppearanceTarget, Look, LookError};

#[test]
fn a_face_shows_its_own_look_before_that_of_its_feature_and_that_of_the_part() {
    let mut block = block();
    let part = &mut block.part;
    let revision = part.revision();
    let lid = face_reference(part, 1, Token::End);
    let extrusion = part.features()[1].name().clone();
    part.set_appearance(&AppearanceTarget::Part, Some(&Look::of("paint")))
        .expect("valid");
    part.set_appearance(
        &AppearanceTarget::Features(vec![extrusion.clone()]),
        Some(&Look::of("abs")),
    )
    .expect("valid");
    part.set_appearance(&AppearanceTarget::Faces(vec![lid.clone()]), Some(&Look::of("chrome")))
        .expect("valid");
    assert_eq!(part.revision(), revision + 3);
    assert_eq!(part.first_uncomputed(), None, "a look drops no state");
    let state = part.current();
    let looks = part.appearance().resolve(state);
    let faces = state.world().body(state.bodies()[0]).faces().count();
    assert_eq!(looks.len(), faces, "every face shows a look");
    let lid_face = state.locate(lid.name()).expect("the lid");
    for (face, look) in &looks {
        let want = if crate::Located::Face(*face) == lid_face {
            "chrome"
        } else {
            "abs"
        };
        assert_eq!(look.material, want);
    }
    // Without the look of the feature, the faces fall back to the part; cleared, the lid follows them.
    part.set_appearance(&AppearanceTarget::Features(vec![extrusion]), None)
        .expect("a clear");
    part.set_appearance(&AppearanceTarget::Faces(vec![lid]), None)
        .expect("a clear");
    let looks = part.appearance().resolve(part.current());
    assert!(looks.iter().all(|(_, look)| look.material == "paint"));
    part.set_appearance(&AppearanceTarget::Part, None).expect("a clear");
    assert!(part.appearance().is_empty());
    assert!(part.appearance().resolve(part.current()).is_empty());
}

#[test]
fn a_face_keeps_its_look_through_a_regeneration_and_a_removed_feature_takes_its_look_along() {
    let mut block = block();
    let lid = face_reference(&block.part, 1, Token::End);
    block
        .part
        .set_appearance(&AppearanceTarget::Faces(vec![lid.clone()]), Some(&Look::of("gold")))
        .expect("valid");
    let region = block.part.features()[1].references()[0].clone();
    let name = block.part.features()[1].name().clone();
    block.part.replace(1, extrude(name.clone(), vec![region], 9.0));
    block.part.regenerate(1).expect("regenerates");
    let state = block.part.current();
    let looks = block.part.appearance().resolve(state);
    assert_eq!(looks.len(), 1);
    assert_eq!(Some(crate::Located::Face(looks[0].0)), state.locate(lid.name()));
    block
        .part
        .set_appearance(&AppearanceTarget::Features(vec![name]), Some(&Look::of("abs")))
        .expect("valid");
    block.part.remove(1);
    assert!(block.part.appearance().features().is_empty());
}

#[test]
fn an_invalid_look_is_refused_and_changes_nothing() {
    let mut block = block();
    let revision = block.part.revision();
    let bad = Look {
        color: Some([0.2, 1.5, 0.0]),
        ..Look::of("abs")
    };
    assert_eq!(
        block.part.set_appearance(&AppearanceTarget::Part, Some(&bad)),
        Err(LookError::Color(1.5))
    );
    for (look, error) in [
        (
            Look {
                layer: Some(0.0),
                ..Look::of("pla")
            },
            LookError::Layer(0.0),
        ),
        (
            Look {
                tool_diameter: Some(-1.0),
                ..Look::of("aluMilled")
            },
            LookError::ToolDiameter(-1.0),
        ),
        (
            Look {
                scale: Some(f64::INFINITY),
                ..Look::of("wood")
            },
            LookError::Scale(f64::INFINITY),
        ),
    ] {
        assert_eq!(look.check(), Err(error));
    }
    assert_eq!(Look::of("").check(), Err(LookError::MaterialCode(String::new())));
    assert_eq!(block.part.revision(), revision);
    assert!(block.part.appearance().is_empty());
}
