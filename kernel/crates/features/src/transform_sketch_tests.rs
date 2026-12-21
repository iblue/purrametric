//! Tests of Transform Sketch: a move that the features after it follow and that its removal takes back, the origin and
//! the axes of the motion, a copy with the exact geometry of its source that goes its own way, a linked copy that
//! follows its source, the placements of a copy, what a copy cannot take over, where the handles stand, and Split Line
//! and Extrude on copies on Faces.

use std::f64::consts::FRAC_PI_2;
use std::sync::Arc;

use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Vec2, Vec3};
use pm_sketch::{CopyLoss, DerivationKind, Sketch};

use crate::surface_sketch_tests::{cylinder, line_edits, middle_of, sketch_on_cylinder, surface_sketch};
use crate::tests::{Collect, convert_now, extrude_with, face_reference, heights_of_last, rectangle, solved_sketch};
use crate::{
    BasePlane, Coordinate, EndCondition, ExtrudeExtent, Feature, FeatureError, FeatureParameter, MotionAxes,
    ParameterError, Part, PlaneChoice, PointChoice, ReferenceError, SketchFeature, SketchMotion, SketchPlacement,
    SketchResult, ToolOperation, TransformPlacement, TransformSketchFeature, copy_losses, copy_of,
};

/// The width dimension of [`rectangle`]: the edit that made it.
const WIDTH_EDIT: usize = 13;

/// How close frames and points of the tests lie to where the motions put them: their turns are by right angles in
/// floating point, whose cosines are not exactly 0.
const NEAR: f64 = 1e-12;

/// What a Transform Sketch of the tests is besides its source and result.
struct Transformed {
    placement: TransformPlacement,
    origin: Option<PointChoice>,
    axes: MotionAxes,
    motion: SketchMotion,
}

impl Transformed {
    /// Where the source lies, about the origin of the sketch along its axes, by `motion`.
    fn by(motion: SketchMotion) -> Transformed {
        Transformed {
            placement: TransformPlacement::Source,
            origin: None,
            axes: MotionAxes::Sketch,
            motion,
        }
    }

    /// On `placement`, not moved.
    fn on(placement: TransformPlacement) -> Transformed {
        Transformed {
            placement,
            ..Transformed::by(SketchMotion::NEUTRAL)
        }
    }
}

/// The shift by `shift`.
fn shift(shift: Vec3) -> SketchMotion {
    SketchMotion {
        shift,
        ..SketchMotion::NEUTRAL
    }
}

/// The plane `plane`, not flipped, as a placement.
fn on(plane: BasePlane) -> TransformPlacement {
    TransformPlacement::Plane {
        choice: PlaneChoice::Base(plane),
        flip: false,
    }
}

/// What a Transform Sketch makes, without the sketch of a copy, which [`transform`] takes over from the source.
#[derive(Clone, Copy, Debug)]
enum Making {
    Move,
    Copy,
    Link,
}

/// Inserts a Transform Sketch of the sketch at `source` at the marker and regenerates it: its index, or the error of
/// its regeneration.
fn transform(part: &mut Part, source: usize, making: Making, t: Transformed) -> Result<usize, FeatureError> {
    let source_name = part.features()[source].name().clone();
    let name = part.new_feature_name(Token::TransformSketch);
    let result = match making {
        Making::Move => SketchResult::Move,
        Making::Link => SketchResult::Link,
        Making::Copy => {
            let input = part.state_after(part.features().len() - 1).expect("computed");
            let entry = input.sketch(&source_name).expect("the source in the input");
            SketchResult::Copy(Arc::new(copy_of(entry, &name).expect("the copy builds")))
        }
    };
    let reference = Reference::restore(EntityKind::Sketch, source_name);
    let feature = TransformSketchFeature::new(name, reference, result, t.placement, t.origin, t.axes, t.motion);
    let at = part.insert(Feature::TransformSketch(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The Transform Sketch at `at`, which makes a copy, with its copy on `placement`, not moved.
fn transform_of_copy(part: &Part, at: usize, placement: TransformPlacement) -> Feature {
    let Feature::TransformSketch(f) = &part.features()[at] else {
        panic!("a Transform Sketch");
    };
    Feature::TransformSketch(TransformSketchFeature::new(
        f.header().name().clone(),
        f.source().clone(),
        f.result().clone(),
        placement,
        None,
        MotionAxes::Sketch,
        SketchMotion::NEUTRAL,
    ))
}

/// Inserts the sketch feature `name` with `sketch` on `placement` at the marker and regenerates it: its index.
fn insert_sketch(part: &mut Part, name: Name, placement: SketchPlacement, sketch: Sketch) -> usize {
    let at = part.insert(Feature::Sketch(SketchFeature::placed(name, placement, sketch)));
    part.regenerate(at).expect("the sketch regenerates");
    at
}

/// A part with the sketch of a 20 × 10 rectangle on Top: the part, the index of the sketch and the name of its width.
fn rectangle_on_top() -> (Part, usize, Name) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let name = part.new_feature_name(Token::Sketch);
    let (sketch, names) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(&rectangle(0.0, 0.0, 20.0, 10.0))
        .expect("the rectangle solves");
    let top = SketchPlacement::Plane {
        choice: PlaneChoice::Base(BasePlane::Top),
        flip: false,
    };
    let at = insert_sketch(&mut part, name, top, sketch);
    (part, at, names[WIDTH_EDIT][0].clone())
}

/// Sets the width of the sketch feature at `at` to `value` and regenerates from it.
fn set_width(part: &mut Part, at: usize, width: &Name, value: f64) {
    let Feature::Sketch(feature) = &part.features()[at] else {
        panic!("a sketch feature");
    };
    let sketch = feature.sketch().set_value(width, value).expect("the width solves");
    let changed = SketchFeature::placed(feature.header().name().clone(), feature.placement().clone(), sketch);
    part.replace(at, Feature::Sketch(changed));
    part.regenerate(at).expect("the part regenerates");
}

/// The solved sketch named `name` in the state after the feature at `at`.
fn sketch_after(part: &Part, at: usize, name: &Name) -> Sketch {
    let state = part.state_after(at).expect("computed");
    state.sketch(name).expect("the sketch").sketch.clone()
}

/// The points of the solved sketch at `at` but its origin, by name, with their positions in its own coordinates.
fn points(part: &Part, at: usize) -> Vec<(Name, Vec3)> {
    let sketch = solved_sketch(part, at);
    sketch
        .points()
        .filter(|&(id, _)| id != sketch.origin())
        .map(|(_, p)| (p.name.clone(), p.position))
        .collect()
}

/// The points of the sketch at `of` under the names of the sketch at `in_`, as a copy names them.
fn renamed_points(part: &Part, of: usize, in_: usize) -> Vec<(Name, Vec3)> {
    let (from, to) = (part.features()[of].name(), part.features()[in_].name());
    points(part, of)
        .into_iter()
        .map(|(name, p)| (name.renamed(from, to), p))
        .collect()
}

#[test]
fn a_move_moves_the_sketch_for_the_features_after_it_and_its_removal_takes_it_back() {
    let (mut part, sketch, _) = rectangle_on_top();
    let blind = || ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    let before = extrude_with(&mut part, sketch, blind(), false).expect("an extrusion before the move");
    let moved = transform(
        &mut part,
        sketch,
        Making::Move,
        Transformed::by(shift(Vec3::new(0.0, 0.0, 10.0))),
    )
    .expect("the move regenerates");
    let after = extrude_with(&mut part, moved, blind(), false).expect("an extrusion after the move");
    let name = part.features()[sketch].name().clone();
    // The sketch keeps its name; before the move it lies on Top, after it 10 above.
    assert_eq!(sketch_after(&part, before, &name).frame().origin(), Vec3::ZERO);
    assert!(
        sketch_after(&part, moved, &name)
            .frame()
            .origin()
            .dist(Vec3::new(0.0, 0.0, 10.0))
            < NEAR
    );
    let state = part.state_after(after).expect("computed");
    let (low, high) = heights_of_last(state);
    assert!((low - 10.0).abs() < NEAR && (high - 15.0).abs() < NEAR, "{low} {high}");
    assert!(!part.features()[moved].is_hideable(), "a move shows nothing of its own");
    // Removed, the move is taken back.
    part.remove(moved);
    part.regenerate(moved).expect("the part regenerates");
    let (low, _) = heights_of_last(part.state_after(part.features().len() - 1).expect("computed"));
    assert!(low.abs() < NEAR);
}

#[test]
fn a_turn_keeps_its_origin_and_runs_about_the_axes_the_motion_takes() {
    let (mut part, sketch, _) = rectangle_on_top();
    let name = part.features()[sketch].name().clone();
    let corner = solved_sketch(&part, sketch)
        .points()
        .find(|(_, p)| p.position == Vec3::new(20.0, 10.0, 0.0))
        .map(|(_, p)| p.name.clone())
        .expect("the far corner");
    // A quarter turn about z through the far corner: the corner stays, the origin turns about it.
    let turn = SketchMotion {
        angle: FRAC_PI_2,
        ..SketchMotion::NEUTRAL
    };
    let about_corner = Transformed {
        origin: Some(PointChoice::On(Reference::restore(EntityKind::SketchPoint, corner))),
        ..Transformed::by(turn)
    };
    let at = transform(&mut part, sketch, Making::Move, about_corner).expect("the turn");
    let frame = *sketch_after(&part, at, &name).frame();
    assert!(
        frame
            .global(Vec3::new(20.0, 10.0, 0.0))
            .dist(Vec3::new(20.0, 10.0, 0.0))
            < NEAR
    );
    assert!(frame.origin().dist(Vec3::new(30.0, -10.0, 0.0)) < NEAR);
    // A shift along z of a sketch on Front runs along its normal; along z of the world it runs up.
    let mut part = Part::new(Arc::new(Collect::default()));
    let front = crate::tests::sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &rectangle(0.0, 0.0, 2.0, 1.0),
    );
    let name = part.features()[front].name().clone();
    let normal = BasePlane::Front.frame(false).z();
    let along = transform(&mut part, front, Making::Move, Transformed::by(shift(Vec3::Z))).expect("along the normal");
    assert!(sketch_after(&part, along, &name).frame().origin().dist(normal) < NEAR);
    let world = Transformed {
        axes: MotionAxes::World,
        ..Transformed::by(shift(Vec3::Z))
    };
    let up = transform(&mut part, front, Making::Move, world).expect("up");
    assert!(sketch_after(&part, up, &name).frame().origin().dist(normal + Vec3::Z) < NEAR);
}

#[test]
fn the_handles_stand_at_the_origin_moved_by_the_shift_and_the_numbers_are_the_features() {
    let (mut part, sketch, _) = rectangle_on_top();
    let motion = shift(Vec3::new(1.0, 2.0, 3.0));
    let at = transform(&mut part, sketch, Making::Copy, Transformed::by(motion)).expect("a copy");
    let input = part.state_after(sketch).expect("computed");
    let frame = part.features()[at]
        .manipulator(input)
        .expect("resolves")
        .expect("a manipulator");
    assert!(frame.origin().dist(Vec3::new(1.0, 2.0, 3.0)) < NEAR);
    assert_eq!(frame.z(), Vec3::Z);
    let parameters: Vec<FeatureParameter> = part.features()[at]
        .parameters()
        .into_iter()
        .map(|(p, _, _)| p)
        .collect();
    assert_eq!(
        parameters,
        vec![
            FeatureParameter::Vector(Coordinate::X),
            FeatureParameter::Vector(Coordinate::Y),
            FeatureParameter::Vector(Coordinate::Z),
            FeatureParameter::Angle,
        ]
    );
    let Feature::TransformSketch(changed) =
        part.features()[at].with_number(FeatureParameter::Angle, pm_expression::Number::Real(1.0))
    else {
        panic!("a Transform Sketch");
    };
    assert_eq!(changed.motion().angle, 1.0);
    // A shift that is no number moves nothing determined.
    let undetermined = shift(Vec3::new(f64::NAN, 0.0, 0.0));
    let failed = transform(&mut part, sketch, Making::Copy, Transformed::by(undetermined));
    assert!(
        matches!(failed, Err(FeatureError::Parameter(ParameterError::MotionUndetermined))),
        "{failed:?}"
    );
}

#[test]
fn a_copy_has_the_geometry_of_its_source_under_its_own_names_and_goes_its_own_way() {
    let (mut part, sketch, width) = rectangle_on_top();
    let at = transform(
        &mut part,
        sketch,
        Making::Copy,
        Transformed::by(shift(Vec3::new(0.0, 30.0, 0.0))),
    )
    .expect("the copy");
    assert_eq!(part.features()[at].kind(), Token::TransformSketch);
    assert_eq!(points(&part, at), renamed_points(&part, sketch, at));
    assert!(
        solved_sketch(&part, at)
            .frame()
            .origin()
            .dist(Vec3::new(0.0, 30.0, 0.0))
            < NEAR
    );
    let copied = points(&part, at);
    // A wider source leaves the copy as it was.
    set_width(&mut part, sketch, &width, 30.0);
    assert_eq!(points(&part, at), copied);
    // The copy is a sketch of its own: edited, it keeps its edit.
    let copy_width = width.renamed(part.features()[sketch].name(), part.features()[at].name());
    let mut edited = part.features()[at].clone();
    let sketch = edited
        .edited_sketch()
        .expect("a copy")
        .set_value(&copy_width, 5.0)
        .expect("the width solves");
    edited.set_edited_sketch(Arc::new(sketch));
    part.replace(at, edited);
    part.regenerate(at).expect("regenerates");
    let widest = points(&part, at).iter().map(|(_, p)| p.x).fold(f64::MIN, f64::max);
    assert!((widest - 5.0).abs() < 1e-6, "{widest}");
    // Not computed, it opens in the sketcher where the motion lays it.
    let input = part.state_after(at - 1).expect("computed");
    let (placed, faces) = part.features()[at].edited_sketch_placed(input).expect("placed");
    assert!(faces.is_none());
    assert!(placed.frame().origin().dist(Vec3::new(0.0, 30.0, 0.0)) < NEAR);
    // A move and a linked copy edit no sketch of their own.
    let moved = transform(&mut part, 0, Making::Move, Transformed::by(shift(Vec3::Z))).expect("a move");
    assert!(part.features()[moved].edited_sketch().is_none());
}

#[test]
fn a_linked_copy_follows_its_source_and_what_is_built_on_it_follows_too() {
    let (mut part, sketch, width) = rectangle_on_top();
    let at = transform(&mut part, sketch, Making::Link, Transformed::on(on(BasePlane::Front))).expect("the link");
    assert_eq!(points(&part, at), renamed_points(&part, sketch, at));
    assert_eq!(*solved_sketch(&part, at).frame(), BasePlane::Front.frame(false));
    let extrusion = extrude_with(&mut part, at, ExtrudeExtent::OneSide(EndCondition::Blind(5.0)), false)
        .expect("the extrusion of the link");
    set_width(&mut part, sketch, &width, 30.0);
    assert_eq!(points(&part, at), renamed_points(&part, sketch, at));
    assert!(part.state_after(extrusion).is_some(), "the extrusion follows");
    // Without its source the link fails at the reference of the source.
    part.suppress(sketch, true);
    let failure = part.regenerate(sketch).expect_err("the source is gone");
    assert_eq!(failure.feature, at);
    assert!(
        matches!(failure.error, FeatureError::Reference(0, ReferenceError::Lost)),
        "{failure:?}"
    );
}

#[test]
fn a_copy_with_a_placement_of_its_own_needs_nothing_of_its_source() {
    let (mut part, sketch, _) = rectangle_on_top();
    let moved = || Transformed {
        motion: shift(Vec3::Z),
        ..Transformed::on(on(BasePlane::Front))
    };
    let own = transform(&mut part, sketch, Making::Copy, moved()).expect("a copy on Front");
    let expected = points(&part, own);
    let beside = transform(&mut part, sketch, Making::Copy, Transformed::by(shift(Vec3::X))).expect("a copy beside");
    let needs = |part: &Part, at: usize| match &part.features()[at] {
        Feature::TransformSketch(f) => f.needs_source(),
        other => panic!("{} is a Transform Sketch", other.name().to_text()),
    };
    assert_eq!([needs(&part, own), needs(&part, beside)], [false, true]);
    // Without the source the copy on Front stays as it is, with its handles; the one that lies where the source lies
    // has no place.
    part.suppress(sketch, true);
    let failure = part
        .regenerate(sketch)
        .expect_err("a copy that lies where its source lies");
    assert_eq!(failure.feature, beside);
    assert!(
        matches!(failure.error, FeatureError::Reference(0, ReferenceError::Lost)),
        "{failure:?}"
    );
    assert_eq!(points(&part, own), expected);
    let input = part.state_after(sketch).expect("computed");
    assert!(part.features()[own].manipulator(input).expect("resolves").is_some());
    // Its placement is checked against its own space.
    let lost = transform_of_copy(&part, own, TransformPlacement::Space);
    part.replace(own, lost);
    let failure = part.regenerate(own).expect_err("a planar copy in space");
    assert!(
        matches!(failure.error, FeatureError::Parameter(ParameterError::CopySpace { .. })),
        "{failure:?}"
    );
}

#[test]
fn a_copy_lies_in_the_space_of_its_source() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let name = part.new_feature_name(Token::SpatialSketch);
    let spatial = Sketch::new_spatial(name.clone(), BasePlane::Top.frame(false))
        .add_point(Vec3::new(1.0, 2.0, 3.0))
        .expect("a point")
        .0;
    let source = insert_sketch(&mut part, name.clone(), SketchPlacement::Space, spatial);
    let space = |result: Result<usize, FeatureError>| {
        matches!(
            result,
            Err(FeatureError::Parameter(ParameterError::CopySpace { sketch })) if sketch == name
        )
    };
    assert!(space(transform(
        &mut part,
        source,
        Making::Link,
        Transformed::on(on(BasePlane::Top))
    )));
    part.remove(part.features().len() - 1);
    // In space or where it lies, a 3D sketch is copied and linked.
    let up = Transformed::by(shift(Vec3::Z));
    let at = transform(&mut part, source, Making::Copy, up).expect("a copy");
    assert_eq!(points(&part, at), renamed_points(&part, source, at));
    let linked = transform(
        &mut part,
        source,
        Making::Link,
        Transformed::on(TransformPlacement::Space),
    )
    .expect("a link");
    assert_eq!(*solved_sketch(&part, linked).frame(), pm_geometry::Frame::WORLD);
    // A sketch in a plane does not lie in space.
    let (mut part, planar, _) = rectangle_on_top();
    let name = part.features()[planar].name().clone();
    let refused = transform(
        &mut part,
        planar,
        Making::Copy,
        Transformed::on(TransformPlacement::Space),
    );
    assert!(matches!(refused, Err(FeatureError::Parameter(ParameterError::CopySpace { sketch })) if sketch == name));
}

#[test]
fn a_copy_holds_what_its_source_takes_from_outside() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let block = crate::tests::sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 20.0, 10.0),
    );
    let block = extrude_with(
        &mut part,
        block,
        ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
        false,
    )
    .expect("a block");
    // A sketch on Top that converts the edges of the cap of the block.
    let cap = face_reference(&part, block, Token::End);
    let edits = [convert_now(&part, block, vec![cap.clone()])];
    let name = part.new_feature_name(Token::Sketch);
    let (sketch, names) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(&edits)
        .expect("the conversion");
    let top = SketchPlacement::Plane {
        choice: PlaneChoice::Base(BasePlane::Top),
        flip: false,
    };
    let source = insert_sketch(&mut part, name, top, sketch);
    let entry = part
        .state_after(source)
        .expect("computed")
        .sketch(part.features()[source].name())
        .expect("the sketch");
    let held = CopyLoss::Held {
        derivation: names[0][0].clone(),
        kind: DerivationKind::Convert,
        sources: vec![cap],
    };
    assert_eq!(copy_losses(entry, false), vec![held]);
    assert!(
        copy_losses(entry, true).is_empty(),
        "a link takes what the source derives"
    );
    let at = transform(&mut part, source, Making::Copy, Transformed::on(on(BasePlane::Right))).expect("the copy");
    let copied = solved_sketch(&part, at);
    let (_, derivation) = copied.derivations().next().expect("the held conversion");
    assert!(derivation.held && derivation.sources.is_empty());
    assert_eq!(
        part.features()[at].references().len(),
        1,
        "the copy takes only its source from the model"
    );
    assert_eq!(points(&part, at), renamed_points(&part, source, at));
}

#[test]
fn a_surface_sketch_is_copied_off_its_faces_and_lies_on_them_where_it_lies_unmoved() {
    let (mut part, extrusion) = cylinder();
    let side = face_reference(&part, extrusion, Token::Side);
    let origin = middle_of(&part, extrusion, &side, 0);
    let (source, names) = surface_sketch(
        &mut part,
        vec![side.clone()],
        origin,
        &line_edits(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0)),
    )
    .expect("the Surface Sketch");
    let at = transform(&mut part, source, Making::Copy, Transformed::on(on(BasePlane::Top))).expect("the flat on Top");
    let line = names[2][0].renamed(part.features()[source].name(), part.features()[at].name());
    assert!(solved_sketch(&part, at).object(&line).is_ok());
    assert!(solved_sketch(&part, at).boundary().is_none());
    // Where it lies, a link lies on the Faces of its source; moved, it would leave them.
    let in_place = transform(
        &mut part,
        source,
        Making::Link,
        Transformed::on(TransformPlacement::Source),
    )
    .expect("on the Faces");
    let state = part.state_after(in_place).expect("computed");
    assert!(
        state
            .sketch(part.features()[in_place].name())
            .expect("the link")
            .faces()
            .is_some()
    );
    let name = part.features()[source].name().clone();
    let moved = transform(&mut part, source, Making::Move, Transformed::by(shift(Vec3::X)));
    assert!(
        matches!(&moved, Err(FeatureError::Parameter(ParameterError::SketchOnFaces { sketch })) if *sketch == name),
        "{moved:?}"
    );
    // A copy on Faces is a sketch on them with their boundary, placed by the feature that made it.
    part.remove(part.features().len() - 1);
    let faces = TransformPlacement::Faces {
        faces: vec![side],
        origin,
    };
    let laid = transform(&mut part, source, Making::Copy, Transformed::on(faces)).expect("a copy on Faces");
    assert!(solved_sketch(&part, laid).boundary().is_some());
    let input = part.state_after(laid - 1).expect("computed");
    assert!(
        part.features()[laid].manipulator(input).expect("resolves").is_none(),
        "on Faces nothing moves"
    );
    let placed = crate::transform_sketch::faces_placing(part.features(), part.features()[laid].name());
    assert_eq!(placed.map(<[Reference]>::len), Some(1));
    let placed = crate::transform_sketch::faces_placing(part.features(), part.features()[in_place].name());
    assert_eq!(
        placed.map(<[Reference]>::len),
        Some(1),
        "a link where its source lies on the source's Faces"
    );
}

#[test]
fn a_copy_and_a_linked_copy_on_faces_split_them_and_are_raised_from_them_as_their_source_is() {
    use crate::split_line_tests::{faces_of_solid, split_edges, split_line};
    use crate::surface_extrude_tests::{DEPTH, blind, close, disc, extrude_with, shell, volumes};
    let (part, source, names) = sketch_on_cylinder();
    let Feature::Sketch(feature) = &part.features()[source] else {
        panic!("a Surface Sketch is a sketch feature");
    };
    let SketchPlacement::Faces { faces, origin } = feature.placement().clone() else {
        panic!("a Surface Sketch lies on Faces");
    };
    let placed_anew = TransformPlacement::Faces { faces, origin };
    for making in [Making::Copy, Making::Link] {
        for placement in [TransformPlacement::Source, placed_anew.clone()] {
            let case = format!("{making:?} on {placement:?}");
            let mut part = part.clone();
            let at = transform(&mut part, source, making, Transformed::on(placement)).expect(&case);
            let circle = names[1][0].renamed(part.features()[source].name(), part.features()[at].name());
            // Split Line splits the disc from the mantle; the new Edge is named after the circle of the copy.
            let mut split = part.clone();
            let before = faces_of_solid(&split, at);
            let line = split_line(&mut split, at).expect(&case);
            assert_eq!(faces_of_solid(&split, line), before + 1, "{case}");
            assert_eq!(split_edges(&split, line), vec![vec![circle]], "{case}");
            // Extrude raises the disc along the normals of the mantle.
            let region = disc(&part, at);
            let body = extrude_with(&mut part, region, blind(DEPTH), false, ToolOperation::NewBody, |f| f);
            let found = volumes(&part, body.expect(&case));
            assert!(
                close(found[0], shell(DEPTH)),
                "{case}: {found:?} against {}",
                shell(DEPTH)
            );
        }
    }
}
