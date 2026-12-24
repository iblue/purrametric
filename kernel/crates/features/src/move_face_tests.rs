//! Tests of the move face feature over the part: the block 20 × 10 × 5 with its top or a side moved out of the material
//! and into it, a side beside a round that follows it, a side tangent to a curved side with the step faces it gets,
//! faces of two solids, a solid of which nothing is left, the failures a user can cause, the distance as a number of
//! the feature that an expression can drive, and where it lies for a mark to drag; the motion of the faces (a shift, a
//! turn, a scaling in the frame of the first face or of the world), its numbers, and where its manipulator stands; the
//! corners of blends beside a moved face, which stay what the features that built them made of them.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_expression::{Expression, Number, NumberKind, Variable, VariableTable};
use pm_face_algorithms::prelude::*;
use pm_geometry::Surface;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::{Vec3, tan};
use pm_oriented_geometry::prelude::*;
use pm_sketch::{ArcEntity, EntityGeometry, LineEntity, SketchEdit, SketchRef};
use pm_topology::{BlendKind, BodyKind};

use crate::chamfer_tests::{block_on_a_plate, edges_between, notched_block};
use crate::planar_tests::{box_walls, last};
use crate::tests::{
    Collect, block, body_reference, circle, created, extrude, extrude_into, extrude_with, face_reference, locations_at,
    rectangle, region_reference, sketch_feature, sketch_on,
};
use crate::tool_tests::reference;
use crate::{
    BasePlane, ChamferCorner, ChamferFeature, ChamferMeasure, ChamferSet, Coordinate, EndCondition, ExtrudeExtent,
    FaceMotion, Feature, FeatureError, FeatureParameter, FilletFeature, FilletSet, MotionSpace, MoveFaceFeature,
    ParameterError, ParameterGeometry, Part, PlaneChoice, State, ToolOperation,
};

/// Inserts a move face feature moving the faces named `faces` by `distance` (into the material with `flip`) and
/// regenerates it; its index or the error.
pub(crate) fn move_faces(part: &mut Part, faces: &[Name], distance: f64, flip: bool) -> Result<usize, FeatureError> {
    let faces: Vec<Reference> = faces.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::MoveFace);
    let at = part.insert(Feature::MoveFace(MoveFaceFeature::new(name, faces, distance, flip)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// Inserts a move face feature moving the faces named `faces` by `motion` and then out of the material by `distance`,
/// and regenerates it; its index or the error.
pub(crate) fn edit_faces(
    part: &mut Part,
    faces: &[Name],
    distance: f64,
    motion: FaceMotion,
) -> Result<usize, FeatureError> {
    let faces: Vec<Reference> = faces.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::MoveFace);
    let feature = MoveFaceFeature::new(name, faces, distance, false).with_motion(motion);
    let at = part.insert(Feature::MoveFace(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The motion that shifts by `shift` along the axes of `space` and does nothing else.
fn shift_in(space: MotionSpace, shift: Vec3) -> FaceMotion {
    FaceMotion {
        space,
        shift,
        ..FaceMotion::NEUTRAL
    }
}

/// The lowest and the highest z of the vertices of the body `k` of `state`.
fn heights(state: &State, k: usize) -> (f64, f64) {
    let world = state.world();
    world
        .body(state.bodies()[k])
        .vertices()
        .map(|v| v.point().z)
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), z| {
            (low.min(z), high.max(z))
        })
}

/// The name of the face of the body `k` of `state` whose normal at its inner point is `normal`.
pub(crate) fn face_facing(state: &State, k: usize, normal: Vec3) -> Name {
    let world = state.world();
    world
        .body(state.bodies()[k])
        .faces()
        .find(|f| f.normal(f.inner_point()).coincides(normal, 1e-9))
        .expect("a face of that normal")
        .name()
        .clone()
}

/// The names of the faces of the body `k` of `state`, sorted.
fn face_names(state: &State, k: usize) -> Vec<Name> {
    let world = state.world();
    let mut names: Vec<Name> = world
        .body(state.bodies()[k])
        .faces()
        .map(|f| f.name().clone())
        .collect();
    names.sort();
    names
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

/// The volume of the body `k` of `state`.
fn volume(state: &State, k: usize) -> f64 {
    let world = state.world();
    world
        .body(state.bodies()[k])
        .mass_properties(1e-9)
        .expect("converges")
        .volume
}

#[test]
fn the_top_or_a_side_moves_out_of_the_material_or_into_it_and_every_face_keeps_its_name() {
    // The block 20 × 10 × 5: its top out by 5 is 20 × 10 × 10, into the material by 2 is 20 × 10 × 3, the side
    // x = 20 out by 2 is 22 × 10 × 5. The solid and every face keep their names, and the edges and vertices are named
    // at the end of the feature.
    for (normal, distance, flip, expected) in [
        (Vec3::Z, 5.0, false, 2000.0),
        (Vec3::Z, 2.0, true, 600.0),
        (Vec3::X, 2.0, false, 1100.0),
    ] {
        let mut part = block().part;
        let before = last(&part).clone();
        let face = face_facing(&before, 0, normal);
        let at = move_faces(&mut part, &[face], distance, flip).expect("the block moves its face");
        let state = part.state_after(at).expect("computed");
        assert_eq!(bodies(state), bodies(&before), "the solid keeps its name");
        assert_eq!(
            face_names(state, 0),
            face_names(&before, 0),
            "every face keeps its name"
        );
        let world = state.world();
        let moved = world.body(state.bodies()[0]);
        assert_eq!(moved.kind(), BodyKind::Solid);
        assert!(
            (volume(state, 0) - expected).abs() < 1e-6,
            "{normal:?}: {}",
            volume(state, 0)
        );
        assert!(
            moved.edges().all(|e| e.name().is_some()),
            "named at the end of the feature"
        );
        assert!(
            moved.vertices().all(|v| v.name().is_some()),
            "named at the end of the feature"
        );
    }
}

/// The block 20 × 10 × 5 with one vertical edge rounded by 2: the part, the index of the fillet, and the names of the
/// round and of a side beside it with the length of that side.
pub(crate) fn rounded_block() -> (Part, usize, Name, Name, f64) {
    let mut part = block().part;
    let state = last(&part).clone();
    let world = state.world();
    let vertical = world
        .body(state.bodies()[0])
        .edges()
        .filter(|e| e.lanes().all(|l| l.face().normal(l.face().inner_point()).z.abs() < 0.5))
        .map(|e| e.name().expect("named").clone())
        .min()
        .expect("a vertical edge");
    let name = part.new_feature_name(Token::Fillet);
    let set = FilletSet {
        targets: vec![reference(&part, &vertical)],
        size: 2.0,
        controls: Vec::new(),
    };
    let at = part.insert(Feature::Fillet(FilletFeature::new(name, vec![set], true)));
    part.regenerate(at).expect("the edge is rounded");
    let rounded = part.state_after(at).expect("computed");
    let world = rounded.world();
    let round = world
        .body(rounded.bodies()[0])
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
        .expect("the round");
    let side = round
        .edges()
        .flat_map(|e| e.faces().collect::<Vec<_>>())
        .filter(|f| f.id() != round.id() && f.normal(f.inner_point()).z.abs() < 0.5)
        .min_by_key(|f| f.name().clone())
        .expect("a side beside the round");
    let length = if side.normal(side.inner_point()).x.abs() > 0.5 {
        10.0
    } else {
        20.0
    };
    let (round, side) = (round.name().clone(), side.name().clone());
    (part, at, round, side, length)
}

#[test]
fn a_side_beside_a_round_moves_and_the_round_follows_it_under_its_name() {
    // The block 20 × 10 × 5 with a vertical edge rounded by 2; a side beside the round moved out by 1. The round is
    // taken out, the side moves on the sharp block and the round is built again on the edge it meets its neighbour
    // in: the block grows by the whole side, its length times 5 × 1, and keeps the round of 2. No step face; every
    // face keeps its name, the round as a blend.
    let (mut part, fillet, round, side, length) = rounded_block();
    let rounded = part.state_after(fillet).expect("computed").clone();
    let before = volume(&rounded, 0);
    assert!(
        (before - (1000.0 - (1.0 - PI / 4.0) * 4.0 * 5.0)).abs() < 1e-6,
        "{before}"
    );
    let at = move_faces(&mut part, &[side], 1.0, false).expect("the round follows");
    let state = part.state_after(at).expect("computed");
    assert!(
        (volume(state, 0) - (before + length * 5.0)).abs() < 1e-6,
        "{}",
        volume(state, 0)
    );
    assert_eq!(face_names(state, 0), face_names(&rounded, 0));
    let world = state.world();
    let again = world
        .body(state.bodies()[0])
        .faces()
        .find(|f| *f.name() == round)
        .expect("the round, under its name");
    assert!(matches!(again.blend(), Some(BlendKind::Section(..))));
}

#[test]
fn rounds_chosen_alone_are_refused_since_they_follow_their_faces() {
    let (mut part, _, round, _, _) = rounded_block();
    let failed = move_faces(&mut part, std::slice::from_ref(&round), 1.0, false);
    assert!(
        matches!(&failed, Err(FeatureError::Parameter(ParameterError::OnlyBlends { faces })) if *faces == [round]),
        "{failed:?}"
    );
}

/// The edits of the slot of two half circles of radius 5 about (0, 5) and (20, 5) joined by the lines y = 0 and
/// y = 10, which meet the half circles tangentially.
fn slot() -> Vec<SketchEdit> {
    let points = [
        (0.0, 0.0),
        (20.0, 0.0),
        (20.0, 10.0),
        (0.0, 10.0),
        (20.0, 5.0),
        (25.0, 5.0),
        (0.0, 5.0),
        (-5.0, 5.0),
    ];
    let mut edits: Vec<SketchEdit> = points
        .into_iter()
        .map(|(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    let line = |start, end| {
        EntityGeometry::Line(LineEntity {
            start: created(start),
            end: created(end),
        })
    };
    let arc = |center, start, mid, end| {
        EntityGeometry::Arc(ArcEntity {
            center: created(center),
            start: created(start),
            mid: created(mid),
            end: created(end),
        })
    };
    for geometry in [line(0, 1), arc(4, 1, 5, 2), line(2, 3), arc(6, 3, 7, 0)] {
        edits.push(SketchEdit::AddEntity {
            geometry,
            construction: false,
        });
    }
    edits
}

#[test]
fn a_side_tangent_to_a_curved_side_steps_with_faces_named_after_the_edges_it_stands_on() {
    // The slot extruded by 5, its side y = 0 moved out by 1: the half cylinders tangent to it stay, and a step face
    // joins each of them to the moved side, named Side of the edge between them. The slot, 5 · (200 + 25π), grows by
    // 20 × 1 × 5.
    let mut part = Part::new(Arc::new(Collect::default()));
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &slot());
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    let solid = extrude_with(&mut part, sketch, blind, false).expect("the slot");
    let before = part.state_after(solid).expect("computed").clone();
    let world = before.world();
    let side = face_facing(&before, 0, -Vec3::Y);
    let tangent: Vec<Name> = world
        .body(before.bodies()[0])
        .edges()
        .filter(|e| {
            e.faces().any(|f| *f.name() == side) && e.faces().any(|f| matches!(f.surface(), Surface::Cylinder(_)))
        })
        .map(|e| e.name().expect("named").clone())
        .collect();
    assert_eq!(tangent.len(), 2, "the side meets both half cylinders");
    let at = move_faces(&mut part, &[side], 1.0, false).expect("two steps");
    let state = part.state_after(at).expect("computed");
    let expected = 5.0 * (200.0 + 25.0 * PI) + 100.0;
    assert!((volume(state, 0) - expected).abs() < 1e-6, "{}", volume(state, 0));
    let feature = part.features()[at].header().name().clone();
    let names = face_names(state, 0);
    for edge in tangent {
        let step = Name::created(feature.clone(), Token::Side, vec![edge]);
        assert!(names.contains(&step), "{step:?} among {names:?}");
    }
    assert_eq!(names.len(), face_names(&before, 0).len() + 2);
}

#[test]
fn the_distance_lies_on_the_normal_of_the_first_face_from_a_point_inside_it() {
    // The top of the block 20 × 10 × 5 moved by 2: the distance lies on the line from a point inside the top along
    // +z, the point at 2 where that point of the top moves to; reversed, along -z.
    for (flip, direction) in [(false, Vec3::Z), (true, -Vec3::Z)] {
        let mut part = block().part;
        let top = face_facing(last(&part), 0, Vec3::Z);
        let at = move_faces(&mut part, &[top], 2.0, flip).expect("the top moves");
        let locations = locations_at(&part, at);
        assert_eq!(locations.len(), 1);
        assert_eq!(locations[0].parameter, FeatureParameter::Distance);
        let ParameterGeometry::Linear { frame, rate } = locations[0].geometry else {
            panic!("a length lies on a line");
        };
        assert_eq!(rate, 1.0);
        let origin = frame.origin();
        assert!(
            (origin.z - 5.0).abs() < 1e-9 && origin.x > 0.0 && origin.x < 20.0 && origin.y > 0.0 && origin.y < 10.0
        );
        let at_two = locations[0].geometry.point(2.0);
        assert!(at_two.coincides(origin + direction * 2.0, 1e-9), "{at_two:?}");
    }
}

#[test]
fn faces_of_two_solids_move_each_in_its_solid_under_its_name() {
    // Two blocks 10 × 10 × 5 side by side: the top and the side x = 10 of the first and the top of the second moved
    // out by 1. The first is 11 × 10 × 6, the second 10 × 10 × 6, each under its name.
    let mut part = Part::new(Arc::new(Collect::default()));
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
    part.insert(extrude(name, regions, 5.0));
    part.regenerate(1).expect("the extrusion regenerates");
    let before = last(&part).clone();
    let world = before.world();
    let first = (0..2)
        .find(|&k| world.body(before.bodies()[k]).vertices().any(|v| v.point().x < 1.0))
        .expect("the block at the origin");
    let second = 1 - first;
    let faces = [
        face_facing(&before, first, Vec3::Z),
        face_facing(&before, first, Vec3::X),
        face_facing(&before, second, Vec3::Z),
    ];
    let at = move_faces(&mut part, &faces, 1.0, false).expect("both move");
    let state = part.state_after(at).expect("computed");
    assert_eq!(bodies(state), bodies(&before), "both keep their names");
    let of = |name: &Name| {
        bodies(state)
            .iter()
            .position(|n| n == name)
            .expect("the solid is there")
    };
    let names = bodies(&before);
    assert!((volume(state, of(&names[first])) - 660.0).abs() < 1e-6);
    assert!((volume(state, of(&names[second])) - 600.0).abs() < 1e-6);
}

#[test]
fn a_ring_whose_outside_moves_into_its_hole_leaves_nothing() {
    // The disc of radius 10, 5 high, with a through hole of radius 5: its outside moved into the material by 6 would
    // have the radius 4, inside the hole. Of the disc moved and the hole subtracted from it nothing is left.
    let mut part = Part::new(Arc::new(Collect::default()));
    let disc = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 10.0));
    let solid =
        extrude_with(&mut part, disc, ExtrudeExtent::OneSide(EndCondition::Blind(5.0)), false).expect("the disc");
    let top = face_reference(&part, solid, Token::End);
    let hole = sketch_on(&mut part, PlaneChoice::On(top), &circle(0.0, 0.0, 5.0));
    let scope = vec![body_reference(&part, solid)];
    let through = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    extrude_into(&mut part, hole, &[0], through, true, ToolOperation::Remove(scope)).expect("the hole is cut");
    let ring = last(&part).clone();
    let world = ring.world();
    let outside = world
        .body(ring.bodies()[0])
        .faces()
        .find(|f| matches!(f.surface(), Surface::Cylinder(c) if (c.radius() - 10.0).abs() < 1e-9))
        .expect("the outside")
        .name()
        .clone();
    let failed = move_faces(&mut part, &[outside], 6.0, true);
    let solid = bodies(&ring)[0].clone();
    assert!(
        matches!(&failed, Err(FeatureError::Parameter(ParameterError::NothingLeft { body })) if *body == solid),
        "{failed:?}"
    );
}

#[test]
fn a_distance_below_0_or_not_finite_and_a_face_of_a_sheet_are_refused_and_a_distance_of_0_moves_nothing() {
    for distance in [-2.0, f64::INFINITY, f64::NAN] {
        let mut part = block().part;
        let top = face_facing(last(&part), 0, Vec3::Z);
        let failed = move_faces(&mut part, &[top], distance, false);
        assert!(
            matches!(
                failed,
                Err(FeatureError::Parameter(ParameterError::DistanceNegative { .. }))
            ),
            "{distance}: {failed:?}"
        );
    }
    // A distance of 0 without a motion moves nothing: the solid stays as it is, the same body.
    let mut part = block().part;
    let before = last(&part).clone();
    let top = face_facing(&before, 0, Vec3::Z);
    let at = move_faces(&mut part, &[top], 0.0, false).expect("nothing moves, and nothing fails");
    assert_eq!(part.state_after(at).expect("computed").bodies(), before.bodies());
    let mut sheets = box_walls();
    let state = last(&sheets).clone();
    let wall = state
        .world()
        .body(state.bodies()[0])
        .faces()
        .next()
        .expect("a wall")
        .name()
        .clone();
    let failed = move_faces(&mut sheets, &[wall], 1.0, false);
    assert!(
        matches!(failed, Err(FeatureError::Parameter(ParameterError::NotSolid { .. }))),
        "{failed:?}"
    );
}

#[test]
fn a_suppressed_move_leaves_the_block_and_its_names() {
    let mut part = block().part;
    let before = last(&part).clone();
    let top = face_facing(&before, 0, Vec3::Z);
    let at = move_faces(&mut part, &[top], 5.0, false).expect("the top moves");
    part.suppress(at, true);
    part.regenerate(at).expect("a suppressed feature does nothing");
    let state = part.state_after(at).expect("computed");
    assert!((volume(state, 0) - 1000.0).abs() < 1e-6);
    assert_eq!(face_names(state, 0), face_names(&before, 0));
    assert!(matches!(
        part.features()[at].header().name().body(),
        NameBody::Numbered {
            kind: Token::MoveFace,
            ..
        }
    ));
}

/// The table with the one variable `d` of the expression `expression`.
fn distance_table(expression: &str) -> VariableTable {
    VariableTable::new(vec![Variable {
        name: "d".into(),
        expression: expression.into(),
    }])
}

#[test]
fn the_distance_is_a_length_and_a_driven_distance_of_0_moves_nothing() {
    // The distance is the first number of the feature, a length, before those of the motion. Driven by `d`, it takes
    // the value of `d`; a table that makes it 0 is accepted, as a distance of 0 typed into the feature is, and the
    // feature then moves nothing.
    let mut part = block().part;
    let top = face_facing(last(&part), 0, Vec3::Z);
    let at = move_faces(&mut part, &[top], 5.0, false).expect("the top moves");
    let moved = &part.features()[at];
    assert_eq!(
        moved.parameters(),
        [
            (FeatureParameter::Distance, NumberKind::Length, Number::Real(5.0)),
            (
                FeatureParameter::Vector(Coordinate::X),
                NumberKind::Length,
                Number::Real(0.0)
            ),
            (
                FeatureParameter::Vector(Coordinate::Y),
                NumberKind::Length,
                Number::Real(0.0)
            ),
            (
                FeatureParameter::Vector(Coordinate::Z),
                NumberKind::Length,
                Number::Real(0.0)
            ),
            (FeatureParameter::Angle, NumberKind::Angle, Number::Real(0.0)),
            (FeatureParameter::Factor, NumberKind::Plain, Number::Real(1.0)),
        ]
    );
    let farther = moved.with_number(FeatureParameter::Distance, Number::Real(8.0));
    let Feature::MoveFace(farther) = farther else {
        panic!("a move face feature");
    };
    assert_eq!((farther.distance(), farther.flip()), (8.0, false));

    part.set_variables(distance_table("5"), &[]).expect("a valid table");
    let mut driven = part.features()[at].clone();
    driven.set_drivers(vec![(
        FeatureParameter::Distance,
        Expression::parse("d").expect("an expression"),
    )]);
    part.replace(at, driven);
    part.regenerate(0).expect("the top moves by d");
    part.set_variables(distance_table("3"), &[]).expect("a length of 3 mm");
    part.regenerate(0).expect("the top moves by the new d");
    let state = part.state_after(at).expect("computed");
    assert!((volume(state, 0) - 1600.0).abs() < 1e-6, "{}", volume(state, 0));

    part.set_variables(distance_table("0"), &[])
        .expect("a length of 0 is a value of the length");
    assert_eq!(
        part.features()[at].number(FeatureParameter::Distance),
        Some(Number::Real(0.0))
    );
    part.regenerate(0).expect("a distance of 0 moves nothing");
    let state = part.state_after(at).expect("computed");
    assert!((volume(state, 0) - 1000.0).abs() < 1e-6, "{}", volume(state, 0));
}

#[test]
fn a_shift_moves_a_face_by_its_part_along_the_normal_in_either_frame_and_with_the_distance() {
    // The block 20 × 10 × 5. In the frame of the face z is its normal out of the material: the top shifted by 2
    // along z rises by 2; shifted in its plane it lies where it lay, and the solid stays the same body; shifted by
    // (3, 4, 2) it rises by 2. In the frame of the world the side x = 20 shifted by 2 along x moves out by 2 and
    // shifted along z stays. The distance comes on top: the top shifted by 2 and moved by 1 rises by 3.
    for (normal, space, shift, distance, expected) in [
        (Vec3::Z, MotionSpace::Face, Vec3::new(0.0, 0.0, 2.0), 0.0, Some(1400.0)),
        (Vec3::Z, MotionSpace::Face, Vec3::new(3.0, 4.0, 0.0), 0.0, None),
        (Vec3::Z, MotionSpace::Face, Vec3::new(3.0, 4.0, 2.0), 0.0, Some(1400.0)),
        (Vec3::Z, MotionSpace::Face, Vec3::new(0.0, 0.0, -2.0), 0.0, Some(600.0)),
        (Vec3::X, MotionSpace::World, Vec3::new(2.0, 0.0, 0.0), 0.0, Some(1100.0)),
        (Vec3::X, MotionSpace::World, Vec3::new(0.0, 0.0, 3.0), 0.0, None),
        (Vec3::Z, MotionSpace::Face, Vec3::new(0.0, 0.0, 2.0), 1.0, Some(1600.0)),
        (Vec3::Z, MotionSpace::Face, Vec3::new(3.0, 4.0, 0.0), 1.0, Some(1200.0)),
    ] {
        let mut part = block().part;
        let before = last(&part).clone();
        let face = face_facing(&before, 0, normal);
        let at = edit_faces(&mut part, &[face], distance, shift_in(space, shift)).expect("the face moves or stays");
        let state = part.state_after(at).expect("computed");
        assert_eq!(
            face_names(state, 0),
            face_names(&before, 0),
            "every face keeps its name"
        );
        match expected {
            Some(expected) => assert!(
                (volume(state, 0) - expected).abs() < 1e-6,
                "{normal:?} {shift:?} {distance}: {}",
                volume(state, 0)
            ),
            None => assert_eq!(state.bodies(), before.bodies(), "{normal:?} {shift:?}: the solid stays"),
        }
    }
}

#[test]
fn a_turn_tilts_a_face_about_an_axis_through_its_middle_and_one_about_its_normal_leaves_it() {
    // The top of the block 20 × 10 × 5, whose middle is (10, 5, 5). Turned by 0.1 about the x axis of the world
    // through it, the top tilts along y: its corners lie 5 · tan 0.1 below and above 5, and the volume stays, as the
    // middle keeps its height. About y it tilts along x, 10 · tan 0.1. About z, its normal, the plane turns in
    // itself: the solid stays the same body. In the frame of the face z is the normal as well.
    let angle = 0.1;
    for (space, axis, reach) in [
        (MotionSpace::World, Coordinate::X, Some(5.0)),
        (MotionSpace::World, Coordinate::Y, Some(10.0)),
        (MotionSpace::World, Coordinate::Z, None),
        (MotionSpace::Face, Coordinate::Z, None),
    ] {
        let mut part = block().part;
        let before = last(&part).clone();
        let top = face_facing(&before, 0, Vec3::Z);
        let motion = FaceMotion {
            space,
            axis,
            angle,
            ..FaceMotion::NEUTRAL
        };
        let at = edit_faces(&mut part, &[top], 0.0, motion).expect("the top tilts or stays");
        let state = part.state_after(at).expect("computed");
        match reach {
            Some(reach) => {
                assert!(
                    (volume(state, 0) - 1000.0).abs() < 1e-6,
                    "{axis:?}: {}",
                    volume(state, 0)
                );
                let (_, high) = heights(state, 0);
                assert!((high - (5.0 + reach * tan(angle))).abs() < 1e-9, "{axis:?}: {high}");
            }
            None => assert_eq!(state.bodies(), before.bodies(), "{space:?} {axis:?}: the solid stays"),
        }
    }
    // In the frame of the face the x and the y axis lie in the top: a turn about either tilts it, the one along the
    // short side, the other along the long one.
    let mut reaches = Vec::new();
    for axis in [Coordinate::X, Coordinate::Y] {
        let mut part = block().part;
        let top = face_facing(last(&part), 0, Vec3::Z);
        let motion = FaceMotion {
            axis,
            angle,
            ..FaceMotion::NEUTRAL
        };
        let at = edit_faces(&mut part, &[top], 0.0, motion).expect("the top tilts");
        let state = part.state_after(at).expect("computed");
        assert!(
            (volume(state, 0) - 1000.0).abs() < 1e-6,
            "{axis:?}: {}",
            volume(state, 0)
        );
        reaches.push((heights(state, 0).1 - 5.0) / tan(angle));
    }
    reaches.sort_by(f64::total_cmp);
    assert!(
        (reaches[0] - 5.0).abs() < 1e-9 && (reaches[1] - 10.0).abs() < 1e-9,
        "{reaches:?}"
    );
}

#[test]
fn a_factor_scales_the_faces_about_their_common_middle_and_a_plane_through_it_stays() {
    // The four sides of the block 20 × 10 × 5, whose common middle is (10, 5, 2.5): scaled by 1.5 about it they lie
    // at x = −5 and 25, y = −2.5 and 12.5, a block 30 × 15 × 5. The top alone scaled about its own middle is its own
    // image: the solid stays the same body.
    let mut part = block().part;
    let before = last(&part).clone();
    let sides: Vec<Name> = [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y]
        .into_iter()
        .map(|normal| face_facing(&before, 0, normal))
        .collect();
    let grow = FaceMotion {
        factor: 1.5,
        ..FaceMotion::NEUTRAL
    };
    let at = edit_faces(&mut part, &sides, 0.0, grow).expect("the sides move apart");
    let state = part.state_after(at).expect("computed");
    assert!((volume(state, 0) - 2250.0).abs() < 1e-6, "{}", volume(state, 0));
    let mut part = block().part;
    let before = last(&part).clone();
    let top = face_facing(&before, 0, Vec3::Z);
    let at = edit_faces(&mut part, &[top], 0.0, grow).expect("the top stays");
    assert_eq!(part.state_after(at).expect("computed").bodies(), before.bodies());
}

#[test]
fn numbers_of_the_motion_that_give_none_are_refused() {
    let top = |part: &Part| face_facing(last(part), 0, Vec3::Z);
    for factor in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        let mut part = block().part;
        let face = top(&part);
        let motion = FaceMotion {
            factor,
            ..FaceMotion::NEUTRAL
        };
        let failed = edit_faces(&mut part, &[face], 1.0, motion);
        assert!(
            matches!(
                failed,
                Err(FeatureError::Parameter(ParameterError::ScaleNotPositive { .. }))
            ),
            "{factor}: {failed:?}"
        );
    }
    for motion in [
        shift_in(MotionSpace::Face, Vec3::new(0.0, f64::NAN, 0.0)),
        FaceMotion {
            angle: f64::INFINITY,
            ..FaceMotion::NEUTRAL
        },
    ] {
        let mut part = block().part;
        let face = top(&part);
        let failed = edit_faces(&mut part, &[face], 1.0, motion);
        assert!(
            matches!(failed, Err(FeatureError::Parameter(ParameterError::MotionUndetermined))),
            "{motion:?}: {failed:?}"
        );
    }
}

#[test]
fn the_numbers_of_the_motion_are_numbers_of_the_feature_and_an_expression_drives_them() {
    // The top shifted by 2 along its normal, with the angle 0 and the factor 1: each is read under its parameter,
    // and the shift along z driven by an expression follows it.
    let mut part = block().part;
    let top = face_facing(last(&part), 0, Vec3::Z);
    let at = edit_faces(
        &mut part,
        &[top],
        0.0,
        shift_in(MotionSpace::Face, Vec3::new(0.0, 0.0, 2.0)),
    )
    .expect("the top rises");
    let feature = &part.features()[at];
    for (parameter, value) in [
        (FeatureParameter::Distance, 0.0),
        (FeatureParameter::Vector(Coordinate::X), 0.0),
        (FeatureParameter::Vector(Coordinate::Y), 0.0),
        (FeatureParameter::Vector(Coordinate::Z), 2.0),
        (FeatureParameter::Angle, 0.0),
        (FeatureParameter::Factor, 1.0),
    ] {
        assert_eq!(feature.number(parameter), Some(Number::Real(value)), "{parameter:?}");
    }
    let mut driven = feature.clone();
    part.set_variables(distance_table("2"), &[]).expect("a valid table");
    driven.set_drivers(vec![(
        FeatureParameter::Vector(Coordinate::Z),
        Expression::parse("d").expect("an expression"),
    )]);
    part.replace(at, driven);
    part.regenerate(0).expect("the top rises by d");
    part.set_variables(distance_table("3"), &[]).expect("a length of 3 mm");
    part.regenerate(0).expect("the top rises by the new d");
    let state = part.state_after(at).expect("computed");
    assert!((volume(state, 0) - 1600.0).abs() < 1e-6, "{}", volume(state, 0));
}

#[test]
fn the_manipulator_stands_at_the_middle_of_the_faces_moved_by_the_shift_with_the_axes_of_the_frame() {
    // The top of the block 20 × 10 × 5, whose middle is (10, 5, 5). In the frame of the world, shifted by (1, 2, 3):
    // the manipulator stands at (11, 7, 8) with the axes of the world. In the frame of the face its z axis is the
    // normal of the top and its x and y axes lie in the top; a shift of 2 along z lifts it to (10, 5, 7). The top and
    // the bottom together have their middle in the middle of the block. A feature of another kind has none.
    let mut part = block().part;
    let before = last(&part).clone();
    let (top, bottom) = (face_facing(&before, 0, Vec3::Z), face_facing(&before, 0, -Vec3::Z));
    let frame_of = |part: &Part, at: usize| {
        let input = part.state_before(at).expect("the input is computed");
        part.features()[at]
            .manipulator(input)
            .expect("the references resolve")
            .expect("a move of faces has a manipulator")
    };
    let at = edit_faces(
        &mut part,
        std::slice::from_ref(&top),
        0.0,
        shift_in(MotionSpace::World, Vec3::new(1.0, 2.0, 3.0)),
    )
    .expect("the top rises");
    let frame = frame_of(&part, at);
    assert!(
        frame.origin().coincides(Vec3::new(11.0, 7.0, 8.0), 1e-9),
        "{:?}",
        frame.origin()
    );
    assert!(frame.x().coincides(Vec3::X, 1e-12) && frame.y().coincides(Vec3::Y, 1e-12));
    assert!(frame.z().coincides(Vec3::Z, 1e-12));
    let input = part.state_before(1).expect("the input is computed");
    assert_eq!(part.features()[1].manipulator(input).expect("no reference"), None);

    let mut part = block().part;
    let at = edit_faces(
        &mut part,
        std::slice::from_ref(&top),
        0.0,
        shift_in(MotionSpace::Face, Vec3::new(0.0, 0.0, 2.0)),
    )
    .expect("the top rises");
    let frame = frame_of(&part, at);
    assert!(
        frame.origin().coincides(Vec3::new(10.0, 5.0, 7.0), 1e-9),
        "{:?}",
        frame.origin()
    );
    assert!(frame.z().coincides(Vec3::Z, 1e-12));
    assert!(frame.x().dot(Vec3::Z).abs() < 1e-12 && frame.y().coincides(Vec3::Z.cross(frame.x()), 1e-12));

    let mut part = block().part;
    let at = edit_faces(&mut part, &[top, bottom], 1.0, FaceMotion::NEUTRAL).expect("both move out");
    let frame = frame_of(&part, at);
    assert!(
        frame.origin().coincides(Vec3::new(10.0, 5.0, 2.5), 1e-9),
        "{:?}",
        frame.origin()
    );
}

#[test]
fn the_distance_lies_on_the_normal_of_the_moved_face() {
    // The top of the block shifted by 2 along its normal and moved by 1: the distance lies on the line from a point
    // of the top where the shift takes it, at z = 7, along +z, and the point at 1 lies on the result, at z = 8.
    let mut part = block().part;
    let top = face_facing(last(&part), 0, Vec3::Z);
    let at = edit_faces(
        &mut part,
        &[top],
        1.0,
        shift_in(MotionSpace::Face, Vec3::new(0.0, 0.0, 2.0)),
    )
    .expect("the top rises");
    let locations = locations_at(&part, at);
    assert_eq!(locations.len(), 1);
    assert_eq!(locations[0].parameter, FeatureParameter::Distance);
    assert!((locations[0].geometry.point(0.0).z - 7.0).abs() < 1e-9);
    assert!((locations[0].geometry.point(1.0).z - 8.0).abs() < 1e-9);
}

/// A blend feature at a corner of three edges, by their indices: a chamfer with its corner style, or a fillet, with the
/// width or the radius of each set of edges.
#[derive(Clone, Copy, Debug)]
enum AtCorner {
    Chamfer(ChamferCorner, &'static [(&'static [usize], f64)]),
    Fillet(&'static [(&'static [usize], f64)]),
}

/// How far a face is moved to see whether the blends beside it stay what they are, in mm: next to nothing beside the
/// blends, ten times the linear resolution.
const NUDGE: f64 = 1e-4;

/// How far the volume may be from that of the solid with the volume a [`NUDGE`] of the face adds, in mm³: well above
/// what the edges of the face change on the way, well below the twelfth of a mm³ by which a flat corner of chamfers of
/// 1 mm differs from their mitres, the smallest difference of two arrangements.
const STEADY: f64 = 0.01;

/// `part` with the features `blends` on the edges `edges`, and what moving a face by [`NUDGE`] makes of it, the one
/// with the normal `normal` at the height `height` along it: the volume and the number of the faces before, with the
/// volume the move adds, and after.
fn nudged(
    (mut part, edges): (Part, Vec<Reference>),
    blends: &[AtCorner],
    (normal, height): (Vec3, f64),
) -> [(f64, usize); 2] {
    for blend in blends {
        let of = |indices: &[usize]| indices.iter().map(|&k| edges[k].clone()).collect::<Vec<_>>();
        let feature = match blend {
            AtCorner::Chamfer(corner, sets) => {
                let sets = sets.iter().map(|&(indices, width)| ChamferSet {
                    targets: of(indices),
                    measure: ChamferMeasure::Equal { width },
                });
                let name = part.new_feature_name(Token::Chamfer);
                Feature::Chamfer(ChamferFeature::new(name, sets.collect(), true).with_corner(*corner))
            }
            AtCorner::Fillet(sets) => {
                let sets = sets.iter().map(|&(indices, size)| FilletSet {
                    targets: of(indices),
                    size,
                    controls: Vec::new(),
                });
                let name = part.new_feature_name(Token::Fillet);
                Feature::Fillet(FilletFeature::new(name, sets.collect(), true))
            }
        };
        let at = part.insert(feature);
        part.regenerate(at)
            .unwrap_or_else(|f| panic!("{blends:?}: {:?}", f.error));
    }
    let measured = |part: &Part| {
        let state = part.current();
        (volume(state, 0), state.world().body(state.bodies()[0]).faces().count())
    };
    let before = measured(&part);
    let state = part.current();
    let at_height = |f: &pm_topology::FaceRef<'_>| {
        let vertex = f.lanes().find_map(|l| l.start_vertex()).expect("a face with corners");
        f.normal(f.inner_point()).coincides(normal, 1e-9) && (vertex.point().dot(normal) - height).abs() < 1e-9
    };
    let body = state.world().body(state.bodies()[0]);
    let face = body.faces().find(at_height).expect("the face");
    let added = face.area().expect("converges") * NUDGE;
    let moved = face.name().clone();
    move_faces(&mut part, &[moved], NUDGE, false).unwrap_or_else(|e| panic!("{blends:?}: {e:?}"));
    [(before.0 + added, before.1), measured(&part)]
}

/// Asserts that a [`NUDGE`] of a face leaves the blends beside it as they were ([`nudged`]).
fn assert_steady(solid: (Part, Vec<Reference>), blends: &[AtCorner], face: (Vec3, f64)) {
    let [expected, after] = nudged(solid, blends, face);
    assert_eq!(expected.1, after.1, "{blends:?}: another number of faces");
    assert!(
        (expected.0 - after.0).abs() < STEADY,
        "{blends:?}: {expected:?} {after:?}"
    );
}

/// The block 20 · 10 · 5 of the tests and its three edges at the corner (20, 10, 5), the upright one first.
fn block_corner() -> (Part, Vec<Reference>) {
    let part = block().part;
    let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let corner = at(20.0, 10.0, 5.0);
    let edges = edges_between(
        &part,
        &[
            (at(20.0, 10.0, 0.0), corner),
            (corner, at(0.0, 10.0, 5.0)),
            (corner, at(20.0, 0.0, 5.0)),
        ],
    );
    (part, edges)
}

#[test]
fn the_corner_of_three_blends_stays_what_the_features_that_built_it_made_of_it() {
    // Three blends at a corner of the lid, the first of them on the upright edge, and the lid moved by next to nothing.
    // Every arrangement of the three makes another solid: with a flat corner or mitres, the upright edge first or last,
    // in one feature or in two that know nothing of each other. The body has to tell them apart, where all edges have
    // one convexity and where the upright one is concave between convex ones or convex between concave ones.
    use AtCorner::{Chamfer, Fillet};
    use ChamferCorner::{Face, Mitre};
    let all: &[&[AtCorner]] = &[
        &[Chamfer(Face, &[(&[0, 1, 2], 1.0)])],
        &[Chamfer(Mitre, &[(&[0, 1, 2], 1.0)])],
        &[Chamfer(Face, &[(&[0], 1.0)]), Chamfer(Face, &[(&[1, 2], 1.0)])],
        &[Chamfer(Face, &[(&[1, 2], 1.0)]), Chamfer(Face, &[(&[0], 1.0)])],
        &[Chamfer(Face, &[(&[0], 2.0), (&[1, 2], 1.0)])],
        &[Chamfer(Mitre, &[(&[0], 2.0), (&[1, 2], 1.0)])],
        &[Chamfer(Face, &[(&[0], 1.0), (&[1, 2], 2.0)])],
        &[Chamfer(Mitre, &[(&[0], 1.0), (&[1, 2], 2.0)])],
        &[Fillet(&[(&[0, 1, 2], 1.0)])],
        &[Fillet(&[(&[1, 2], 1.0)]), Fillet(&[(&[0], 1.0)])],
        &[Fillet(&[(&[0], 2.0)]), Chamfer(Face, &[(&[1, 2], 1.0)])],
        &[Chamfer(Face, &[(&[0], 1.0)]), Fillet(&[(&[1, 2], 1.0)])],
    ];
    for blends in all {
        assert_steady(block_corner(), blends, (Vec3::Z, 5.0));
        assert_steady(notched_block(), blends, (Vec3::Z, 5.0));
        assert_steady(block_on_a_plate(), blends, (Vec3::Z, 3.0));
    }
}

#[test]
fn the_order_of_a_chamfer_at_one_corner_stays_where_another_corner_decided_it() {
    // One chamfer with mitres at two corners of both convexities: in the notch of the L the concave edge stands alone,
    // at the foot of a block on its lid the convex one. The corners disagree on which goes first, and the convex edges
    // do at both. Moving a wall of the notch takes out the blends at that corner alone, where the concave edge would go
    // first; the order is that of the chamfer all the same.
    let (mut part, mut edges) = notched_block();
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(1.0, 1.0, 5.0, 5.0),
    );
    let scope = vec![body_reference(&part, 1)];
    extrude_into(
        &mut part,
        sketch,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
        false,
        ToolOperation::Add(scope),
    )
    .expect("the block stands on the lid");
    let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let foot = at(6.0, 6.0, 5.0);
    edges.extend(edges_between(
        &part,
        &[
            (foot, at(6.0, 6.0, 10.0)),
            (at(6.0, 1.0, 5.0), foot),
            (at(1.0, 6.0, 5.0), foot),
        ],
    ));
    let chamfer = AtCorner::Chamfer(ChamferCorner::Mitre, &[(&[0, 1, 2, 3, 4, 5], 1.0)]);
    assert_steady((part, edges), &[chamfer], (Vec3::Y, 10.0));
}
