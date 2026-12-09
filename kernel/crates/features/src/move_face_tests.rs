//! Tests of the move face feature over the part: the block 20 × 10 × 5 with its top or a side moved out of the material
//! and into it, a side beside a round that follows it, a side tangent to a curved side with the step faces it gets,
//! faces of two solids, a solid of which nothing is left, the failures a user can cause, the distance as a number of
//! the feature that an expression can drive, and where it lies for a mark to drag.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_expression::{Expression, Number, NumberKind, Variable, VariableTable};
use pm_face_algorithms::prelude::*;
use pm_geometry::Surface;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::Vec3;
use pm_oriented_geometry::prelude::*;
use pm_sketch::{ArcEntity, EntityGeometry, LineEntity, SketchEdit, SketchRef};
use pm_topology::{BlendKind, BodyKind};

use crate::planar_tests::{box_walls, last};
use crate::tests::{
    Collect, block, body_reference, circle, created, extrude, extrude_into, extrude_with, face_reference, locations_at,
    rectangle, region_reference, sketch_feature, sketch_on,
};
use crate::tool_tests::reference;
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, Feature, FeatureError, FeatureParameter, FilletFeature, FilletSet,
    MoveFaceFeature, ParameterError, ParameterGeometry, Part, PlaneChoice, State, ToolOperation,
};

/// Inserts a move face feature moving the faces named `faces` by `distance` (into the material with `flip`) and
/// regenerates it; its index or the error.
fn move_faces(part: &mut Part, faces: &[Name], distance: f64, flip: bool) -> Result<usize, FeatureError> {
    let faces: Vec<Reference> = faces.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::MoveFace);
    let at = part.insert(Feature::MoveFace(MoveFaceFeature::new(name, faces, distance, flip)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The name of the face of the body `k` of `state` whose normal at its inner point is `normal`.
fn face_facing(state: &State, k: usize, normal: Vec3) -> Name {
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
fn rounded_block() -> (Part, usize, Name, Name, f64) {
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
        radius: 2.0,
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
    assert!(matches!(again.blend(), Some(BlendKind::Section(_))));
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
fn a_distance_that_is_not_positive_and_a_face_of_a_sheet_are_refused() {
    for distance in [0.0, -2.0, f64::INFINITY, f64::NAN] {
        let mut part = block().part;
        let top = face_facing(last(&part), 0, Vec3::Z);
        let failed = move_faces(&mut part, &[top], distance, false);
        assert!(
            matches!(
                failed,
                Err(FeatureError::Parameter(ParameterError::LengthNotPositive { .. }))
            ),
            "{distance}: {failed:?}"
        );
    }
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
fn the_distance_is_a_length_and_a_driven_distance_not_above_0_fails_at_regeneration() {
    // The distance is the one number of the feature, a length. Driven by `d`, it takes the value of `d`; a table that
    // makes it 0 is accepted, as a distance of 0 typed into the feature is, and the feature fails at regeneration
    // with the check of a length as given.
    let mut part = block().part;
    let top = face_facing(last(&part), 0, Vec3::Z);
    let at = move_faces(&mut part, &[top], 5.0, false).expect("the top moves");
    let moved = &part.features()[at];
    assert_eq!(
        moved.parameters(),
        [(FeatureParameter::Distance, NumberKind::Length, Number::Real(5.0))]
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
    let failure = part.regenerate(0).expect_err("a distance of 0");
    assert_eq!(failure.feature, at);
    assert!(matches!(
        failure.error,
        FeatureError::Parameter(ParameterError::LengthNotPositive { length }) if length == 0.0
    ));
}
