//! The tests of the assembly document against the parts it places.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_6, PI, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_analysis::{Element, Shape};
use pm_errors::BugId;
use pm_features::{
    AngularSpacing, AxisChoice, BaseAxis, BasePlane, BugFile, BugSink, CircularDirection, CopyOf, EndCondition,
    ExtrudeExtent, ExtrudeFeature, Feature, FeaturesReference, LinearDirection, Need, Part, PatternFeature,
    PatternLayout, PlaneChoice, PlaneDefinition, ProfileResult, SketchFeature, State, ToolOperation,
};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Transform, Vec3};
use pm_sketch::{CircleEntity, EllipseEntity, EntityGeometry, LineEntity, Sketch, SketchEdit, SketchRef};

use crate::*;

/// A sink for bugs that no test of assemblies may meet.
pub(crate) struct NoBugs;

impl BugSink for NoBugs {
    fn write(&self, _file: BugFile) -> BugId {
        panic!("a regeneration in an assembly test meets no bug")
    }
}

/// A part of rectangles in the plane Top, each extruded by `height` as a body of its own.
pub(crate) fn part_of(rectangles: &[(f64, f64, f64, f64)], height: f64) -> Part {
    let mut edits = Vec::new();
    for &(x, y, w, d) in rectangles {
        let first = edits.len();
        for (px, py) in [(x, y), (x + w, y), (x + w, y + d), (x, y + d)] {
            edits.push(SketchEdit::AddPoint {
                position: Vec3::new(px, py, 0.0),
            });
        }
        for i in 0..4 {
            let point = |k: usize| SketchRef::Created {
                edit: first + k,
                index: 0,
            };
            edits.push(SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: point(i),
                    end: point((i + 1) % 4),
                }),
                construction: false,
            });
        }
    }
    extruded(&edits, rectangles.len(), height)
}

/// A round bar: a circle of `radius` about the origin of the plane Top, extruded by `height`.
pub(crate) fn round(radius: f64, height: f64) -> Part {
    let edits = [
        SketchEdit::AddPoint { position: Vec3::ZERO },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Circle(CircleEntity {
                center: SketchRef::Created { edit: 0, index: 0 },
                radius,
            }),
            construction: false,
        },
    ];
    extruded(&edits, 1, height)
}

/// Two round bars of one part: circles of radii `first` about the origin and `second` about (`apart`, 0) in the plane
/// Top, each extruded by `height` as a body of its own; the ends of a slot.
pub(crate) fn two_rounds(first: f64, second: f64, apart: f64, height: f64) -> Part {
    let circle = |index: usize, radius: f64| SketchEdit::AddEntity {
        geometry: EntityGeometry::Circle(CircleEntity {
            center: SketchRef::Created { edit: index, index: 0 },
            radius,
        }),
        construction: false,
    };
    let edits = [
        SketchEdit::AddPoint { position: Vec3::ZERO },
        SketchEdit::AddPoint {
            position: Vec3::X * apart,
        },
        circle(0, first),
        circle(1, second),
    ];
    extruded(&edits, 2, height)
}

/// A bar of elliptic section about the z axis from z = 0 to `height`, its semi-axes `major` along x and `minor` along
/// y: its side is a face on a surface of no kind of its own, its rims curves of none.
pub(crate) fn elliptic(major: f64, minor: f64, height: f64) -> Part {
    let point = |edit: usize| SketchRef::Created { edit, index: 0 };
    let edits = [
        SketchEdit::AddPoint { position: Vec3::ZERO },
        SketchEdit::AddPoint {
            position: Vec3::X * major,
        },
        SketchEdit::AddPoint {
            position: Vec3::Y * minor,
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Ellipse(EllipseEntity {
                center: point(0),
                major: point(1),
                minor: point(2),
            }),
            construction: false,
        },
    ];
    extruded(&edits, 1, height)
}

/// A part of one sketch in the plane Top made by `edits`, whose first `regions` regions are each extruded by
/// `height` as a body of its own.
pub(crate) fn extruded(edits: &[SketchEdit], regions: usize, height: f64) -> Part {
    let mut part = Part::new(Arc::new(NoBugs));
    let name = part.new_feature_name(Token::Sketch);
    let (sketch, _) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(edits)
        .expect("the sketch solves");
    let feature = SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, sketch);
    part.insert(Feature::Sketch(feature));
    part.regenerate(0).expect("the sketch regenerates");
    for k in 0..regions {
        let state = part.state_after(0).expect("computed");
        let regions = &state.sketches().last().expect("a sketch").regions;
        let region = Reference::new(state, regions[k].name.clone()).expect("the region exists");
        let name = part.new_feature_name(Token::Extrude);
        let extrude = ExtrudeFeature::new(
            name,
            vec![region],
            ExtrudeExtent::OneSide(EndCondition::Blind(height)),
            false,
            ProfileResult::Solid(ToolOperation::NewBody),
        );
        let at = part.insert(Feature::Extrude(extrude));
        part.regenerate(at).expect("the extrusion regenerates");
    }
    part
}

/// A block from the origin to (w, d, h).
pub(crate) fn block(w: f64, d: f64, h: f64) -> Part {
    part_of(&[(0.0, 0.0, w, d)], h)
}

/// The canonical bytes of a content for the tests: what the features, the assembly or the original are.
pub(crate) fn canonical(content: &Content) -> Vec<u8> {
    match content {
        Content::Part(part) => format!("{:?}", part.features()),
        Content::Assembly(assembly) => format!("{assembly:?}"),
        Content::Mirror { of } => format!("{of:?}"),
    }
    .into_bytes()
}

/// Inserts a component of `part` into `document` at `pose`.
pub(crate) fn insert(document: &mut AssemblyDocument, part: Part, label: &str, pose: Pose) -> Name {
    let incoming = Incoming::Part {
        part: Box::new(part),
        label: label.into(),
        source: None,
    };
    document
        .insert_component(incoming, pose, &canonical)
        .expect("the component is inserted")
}

/// A rotation about z by `angle` through `origin`, then a shift to `at`.
pub(crate) fn turned(angle: f64, at: Vec3) -> Pose {
    Pose::new(Transform::from_rotation(Vec3::Z, angle).then(&Transform::from_translation(at)))
}

/// The name of the planar face of `state` whose normal is `normal`.
pub(crate) fn face(state: &State, normal: Vec3) -> Name {
    let world = state.world();
    world
        .faces()
        .iter()
        .find(|(id, _)| match world.shape(Element::Face(*id)) {
            Shape::Plane { normal: n, .. } => n.dist(normal) < 1e-9,
            _ => false,
        })
        .map(|(_, f)| f.name().clone())
        .expect("a face of that normal")
}

/// The reference to the face of `state` whose normal is `normal`.
pub(crate) fn face_reference(state: &State, normal: Vec3) -> Reference {
    Reference::new(state, face(state, normal)).expect("the face exists")
}

/// The points of the vertices of `state` placed by `pose`.
fn vertices(state: &State, pose: &Pose) -> Vec<Vec3> {
    state
        .world()
        .vertices()
        .iter()
        .map(|(_, v)| pose.apply_point(v.point()))
        .collect()
}

/// The member of the root named `name`.
fn member(document: &AssemblyDocument, name: &Name) -> Member {
    let (members, problems) = document.members(document.root());
    assert!(problems.is_empty(), "{problems:?}");
    members
        .into_iter()
        .find(|m| m.name == *name)
        .expect("a member of that name")
}

/// Two poses within rounding of each other, compared by their images of a few points.
pub(crate) fn assert_same_pose(a: &Pose, b: &Pose) {
    for p in [Vec3::ZERO, Vec3::X * 10.0, Vec3::new(3.0, -7.0, 11.0)] {
        assert!(a.apply_point(p).dist(b.apply_point(p)) < 1e-9, "{a:?} against {b:?}");
    }
}

/// A linear layout along X with `count` instances `spacing` apart.
pub(crate) fn along_x(count: u32, spacing: f64) -> PatternLayout {
    PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::X),
            flip: false,
            spacing,
            count,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    }
}

/// A circular layout of `count` instances over a full turn about `axis`.
fn around(axis: AxisChoice, count: u32) -> PatternLayout {
    PatternLayout::Circular {
        axis,
        flip: false,
        first: CircularDirection {
            spacing: AngularSpacing::Equal(TAU),
            count,
            increment: 0.0,
        },
        second: None,
    }
}

#[test]
fn a_new_content_is_a_new_definition_and_bytes_of_a_content_the_document_has_reuse_it() {
    let mut document = AssemblyDocument::new("Top".into());
    let first = insert(&mut document, block(20.0, 10.0, 5.0), "Block", Pose::IDENTITY);
    let second = insert(
        &mut document,
        block(20.0, 10.0, 5.0),
        "Block",
        Pose::translation(Vec3::X * 30.0),
    );
    let other = insert(&mut document, block(20.0, 10.0, 8.0), "Tall", Pose::IDENTITY);
    let (a, b, c) = (
        document.component(&first).expect("there").clone(),
        document.component(&second).expect("there").clone(),
        document.component(&other).expect("there").clone(),
    );
    assert_eq!(a.definition, b.definition, "the same content is one definition");
    assert_ne!(a.definition, c.definition);
    assert_eq!(
        (a.instance, b.instance, c.instance),
        (1, 2, 1),
        "instance numbers count per definition"
    );
    assert_eq!(document.definitions().count(), 3);
    assert_eq!(document.definition(c.definition).label, "Tall");
}

#[test]
fn instance_numbers_are_not_given_again_and_the_last_use_of_a_definition_takes_it_away() {
    let mut document = AssemblyDocument::new("Top".into());
    let first = insert(&mut document, block(20.0, 10.0, 5.0), "Block", Pose::IDENTITY);
    let second = insert(&mut document, block(20.0, 10.0, 5.0), "Block", Pose::IDENTITY);
    let definition = document.component(&first).expect("there").definition;
    document
        .delete_components(std::slice::from_ref(&first), false)
        .expect("deleted");
    let third = insert(&mut document, block(20.0, 10.0, 5.0), "Block", Pose::IDENTITY);
    assert_eq!(
        document.component(&third).expect("there").instance,
        3,
        "the number 1 is not given again"
    );
    assert_eq!(document.component(&second).expect("there").instance, 2, "no rename");
    let before = document.clone();
    document.delete_components(&[second, third], false).expect("deleted");
    assert!(
        document.find(definition).is_none(),
        "the last use took the definition with it"
    );
    assert!(
        before.find(definition).is_some(),
        "the step before, which undo returns to, still has it"
    );
    assert!(matches!(
        document.delete_components(&[first], false),
        Err(AssemblyError::UnknownName { .. })
    ));
}

#[test]
fn an_assembly_brings_its_definitions_and_a_part_the_document_has_stays_one_definition() {
    let sub = |second: Vec3| {
        let mut sub = AssemblyDocument::new("Sub".into());
        insert(&mut sub, block(20.0, 10.0, 5.0), "Block", Pose::IDENTITY);
        insert(&mut sub, block(20.0, 10.0, 5.0), "Block", Pose::translation(second));
        sub
    };
    let mut document = AssemblyDocument::new("Top".into());
    let own = insert(&mut document, block(20.0, 10.0, 5.0), "Block", Pose::IDENTITY);
    for at in [Vec3::X * 30.0, Vec3::Y * 30.0] {
        document
            .insert_component(Incoming::Document(sub(at)), Pose::IDENTITY, &canonical)
            .expect("inserted");
    }
    let block_definition = document.component(&own).expect("there").definition;
    let assemblies: Vec<DefinitionId> = document
        .definitions()
        .filter(|(id, d)| d.assembly().is_some() && *id != document.root())
        .map(|(id, _)| id)
        .collect();
    assert_eq!(assemblies.len(), 2, "two sub-assemblies of different contents");
    for sub in assemblies {
        let placed = document.definition(sub).assembly().expect("an assembly").components();
        assert!(
            placed.iter().all(|c| c.definition == block_definition),
            "one block at every level"
        );
    }
    assert_eq!(document.definitions().count(), 4);
    let again = document
        .insert_component(Incoming::Document(sub(Vec3::X * 30.0)), Pose::IDENTITY, &canonical)
        .expect("inserted");
    assert_eq!(document.definitions().count(), 4, "the same sub-assembly is reused");
    assert_eq!(
        document.component(&again).expect("there").instance,
        2,
        "the second component of that sub-assembly"
    );
}

#[test]
fn a_definition_that_reaches_the_root_is_refused_and_changes_nothing() {
    let mut document = AssemblyDocument::new("Top".into());
    insert(&mut document, block(20.0, 10.0, 5.0), "Block", Pose::IDENTITY);
    let itself = document.extract(document.root());
    let before = document.definitions().count();
    let refused = document.insert_component(Incoming::Document(itself), Pose::IDENTITY, &canonical);
    assert!(
        matches!(refused, Err(AssemblyError::DefinitionCycle { .. })),
        "{refused:?}"
    );
    assert_eq!(document.definitions().count(), before);
    assert_eq!(document.root_assembly().components().len(), 1);
    let outside = Pose::translation(Vec3::X * 1e7);
    let refused = document.insert_component(Incoming::Existing(DefinitionId(1)), outside, &canonical);
    assert!(matches!(refused, Err(AssemblyError::PoseOutside)));
}

#[test]
fn an_independent_component_goes_its_own_way_and_equal_contents_merge_nothing() {
    let mut document = AssemblyDocument::new("Top".into());
    let first = insert(&mut document, block(20.0, 10.0, 5.0), "Block", Pose::IDENTITY);
    let second = insert(
        &mut document,
        block(20.0, 10.0, 5.0),
        "Block",
        Pose::translation(Vec3::X * 30.0),
    );
    let shared = document.component(&first).expect("there").definition;
    let own = document.make_independent(&second).expect("made independent");
    assert_ne!(own, shared);
    assert_eq!(
        document.component(&second).expect("there").instance,
        2,
        "it keeps its number"
    );
    document.regenerate();
    let top = face_reference(document.state(own).expect("built"), Vec3::Z);
    let reference = OccurrenceReference {
        path: OccurrencePath::top(second.clone()),
        reference: Some(top.clone()),
    };
    assert!(
        document.resolve(&reference, Need::One).is_ok(),
        "its references still resolve"
    );
    document.set_part(own, block(20.0, 10.0, 9.0)).expect("a part");
    document.regenerate();
    let height = |id| {
        let state = document.state(id).expect("built");
        vertices(state, &Pose::IDENTITY).iter().map(|p| p.z).fold(0.0, f64::max)
    };
    assert_eq!(
        (height(shared), height(own)),
        (5.0, 9.0),
        "the other component keeps its definition"
    );
    document.set_part(shared, block(20.0, 10.0, 9.0)).expect("a part");
    assert_eq!(
        document.definitions().count(),
        3,
        "equal by editing, still two definitions"
    );
}

#[test]
fn a_reference_resolves_in_the_definition_and_its_pose_is_the_composition_outermost_last() {
    let inner = turned(FRAC_PI_6, Vec3::new(1.0, 2.0, 3.0));
    let outer = turned(FRAC_PI_2, Vec3::new(-40.0, 5.0, 0.0));
    let mut sub = AssemblyDocument::new("Sub".into());
    let placed = insert(&mut sub, block(20.0, 10.0, 5.0), "Block", inner);
    let mut document = AssemblyDocument::new("Top".into());
    let top_block = insert(&mut document, block(20.0, 10.0, 5.0), "Block", outer);
    let sub_component = document
        .insert_component(Incoming::Document(sub), outer, &canonical)
        .expect("inserted");
    document.regenerate();
    let definition = document.component(&top_block).expect("there").definition;
    let cap = face_reference(document.state(definition).expect("built"), Vec3::Z);
    let at = |path: OccurrencePath| OccurrenceReference {
        path,
        reference: Some(cap.clone()),
    };
    let resolved = document
        .resolve(&at(OccurrencePath::top(top_block.clone())), Need::One)
        .expect("resolves");
    assert_eq!(resolved.definition, definition);
    assert_same_pose(&resolved.pose, &outer);
    assert_eq!(resolved.resolution.expect("a reference").hits.len(), 1);
    let deep = OccurrencePath::top(sub_component.clone()).child(placed.clone());
    let resolved = document
        .resolve(&at(deep.clone()), Need::One)
        .expect("resolves two levels down");
    let p = Vec3::new(4.0, 5.0, 6.0);
    assert!(
        resolved
            .pose
            .apply_point(p)
            .dist(outer.apply_point(inner.apply_point(p)))
            < 1e-9
    );
    let lost = OccurrencePath::top(sub_component.clone()).child(sub_component.clone());
    assert!(matches!(
        document.resolve(&at(lost.clone()), Need::One),
        Err(AssemblyError::ComponentLost { path }) if path == lost
    ));
    let settings = ComponentSettings {
        suppressed: Some(true),
        ..ComponentSettings::default()
    };
    document.set_component(&sub_component, settings).expect("set");
    assert!(matches!(
        document.resolve(&at(deep), Need::One),
        Err(AssemblyError::Suppressed { path }) if path == OccurrencePath::top(sub_component.clone())
    ));
}

#[test]
fn the_box_of_an_occurrence_bounds_its_bodies_or_its_members_under_the_motion() {
    let mut sub = AssemblyDocument::new("Sub".into());
    let inner = turned(FRAC_PI_2, Vec3::new(1.0, 2.0, 3.0));
    insert(&mut sub, block(20.0, 10.0, 5.0), "Block", inner);
    let mut document = AssemblyDocument::new("Top".into());
    let part = insert(&mut document, block(20.0, 10.0, 5.0), "Block", Pose::IDENTITY);
    let nested = document
        .insert_component(Incoming::Document(sub), Pose::IDENTITY, &canonical)
        .expect("inserted");
    let empty = insert(&mut document, Part::new(Arc::new(NoBugs)), "Empty", Pose::IDENTITY);
    document.regenerate();
    let definition = |name: &Name| document.component(name).expect("there").definition;
    let near = |b: pm_numerics::Box3, min: Vec3, max: Vec3| {
        assert!(
            b.min.dist(min) < 1e-6 && b.max.dist(max) < 1e-6,
            "{b:?} against {min:?} to {max:?}"
        );
    };
    near(
        document.occurrence_box(definition(&part), &Transform::IDENTITY),
        Vec3::ZERO,
        Vec3::new(20.0, 10.0, 5.0),
    );
    let shift = Transform::from_translation(Vec3::new(100.0, 0.0, 0.0));
    near(
        document.occurrence_box(definition(&part), &shift),
        Vec3::new(100.0, 0.0, 0.0),
        Vec3::new(120.0, 10.0, 5.0),
    );
    // The block of the sub-assembly turned by a quarter about z and moved, as its member places it.
    near(
        document.occurrence_box(definition(&nested), &Transform::IDENTITY),
        Vec3::new(-9.0, 2.0, 3.0),
        Vec3::new(1.0, 22.0, 8.0),
    );
    assert!(
        document
            .occurrence_box(definition(&empty), &Transform::IDENTITY)
            .is_empty()
    );
    // The box kept with a part is the one computed, at the first call and after it; that of an assembly as well.
    for name in [&part, &nested, &empty] {
        let computed = document.occurrence_box(definition(name), &Transform::IDENTITY);
        for _ in 0..2 {
            assert_eq!(document.definition_box(definition(name)), computed);
        }
    }
}

#[test]
fn the_box_of_an_assembly_is_kept_until_something_it_places_changes() {
    let mut sub = AssemblyDocument::new("Sub".into());
    insert(&mut sub, block(20.0, 10.0, 5.0), "Block", Pose::IDENTITY);
    let mut document = AssemblyDocument::new("Top".into());
    let at = Pose::translation(Vec3::new(50.0, 0.0, 0.0));
    let nested = document
        .insert_component(Incoming::Document(sub), at, &canonical)
        .expect("inserted");
    document
        .add_mirror(vec![nested.clone()], MirrorPlane::Base(BasePlane::Right))
        .expect("a mirror");
    document.regenerate();
    let sub = document.component(&nested).expect("there").definition;
    let image = document
        .mirror_of(sub)
        .expect("the mirror needs the image of the sub-assembly");
    let max_z = |document: &AssemblyDocument, id| document.definition_box(id).max.z;
    assert!((max_z(&document, sub) - 5.0).abs() < 1e-6);
    // The box of the image from that of the original, against the union of the boxes of its members.
    let computed = document.occurrence_box(image, &Transform::IDENTITY);
    let kept = document.definition_box(image);
    assert!(kept.min.dist(computed.min) < 1e-9 && kept.max.dist(computed.max) < 1e-9);

    // A move in the root solves the root alone: the solution of the sub-assembly stays, and its box with it.
    let solved = |document: &AssemblyDocument| document.entry(sub).and_then(|e| e.solved.clone()).expect("solved");
    let before = solved(&document);
    document
        .move_by_mates(&nested, Pose::translation(Vec3::new(60.0, 0.0, 0.0)))
        .expect("moves");
    document.regenerate();
    assert!(Arc::ptr_eq(&before, &solved(&document)));

    // Another part in the sub-assembly: the box is that of the new one, of the original and of the image.
    let part = document.definition(sub).assembly().expect("an assembly").components()[0].definition;
    document.set_part(part, block(20.0, 10.0, 8.0)).expect("a part");
    document.regenerate();
    assert!((max_z(&document, sub) - 8.0).abs() < 1e-6);
    assert!((max_z(&document, image) - 8.0).abs() < 1e-6);
}

#[test]
fn instances_of_a_component_pattern_lie_at_the_instance_motions_after_their_seed() {
    let mut document = AssemblyDocument::new("Top".into());
    let seed_pose = turned(FRAC_PI_6, Vec3::new(0.0, 50.0, 0.0));
    let seed = insert(&mut document, block(20.0, 10.0, 5.0), "Block", seed_pose);
    let pattern = document
        .add_pattern(vec![seed.clone()], along_x(4, 30.0), vec![None], vec![(3, 1)])
        .expect("added");
    document.regenerate();
    let instance = |index| {
        let copy = CopyOf {
            owner: pattern.clone(),
            instance: Some(PatternFeature::instance_name(&pattern, index)),
        };
        copy.copied(&seed)
    };
    let members = document.members(document.root()).0;
    assert_eq!(members.len(), 3, "the seed and the instances 2 and 4; 3 is skipped");
    for k in [2u32, 4] {
        let shift = Pose::translation(Vec3::X * (30.0 * f64::from(k - 1)));
        assert_same_pose(&member(&document, &instance((k, 1))).pose, &seed_pose.then(&shift));
    }
    assert!(members.iter().all(|m| m.name != instance((3, 1))));
    let moved = Pose::translation(Vec3::new(0.0, 0.0, 7.0));
    document.move_component(&seed, moved).expect("moved");
    let shift = Pose::translation(Vec3::X * 30.0);
    assert_same_pose(&member(&document, &instance((2, 1))).pose, &moved.then(&shift));
    let reference = OccurrenceReference {
        path: OccurrencePath::top(instance((2, 1))),
        reference: None,
    };
    let resolved = document
        .resolve(&reference, Need::One)
        .expect("an instance is an occurrence");
    assert_same_pose(&resolved.pose, &moved.then(&shift));
}

#[test]
fn a_circular_pattern_turns_about_an_axis_of_another_component_and_follows_it() {
    let mut document = AssemblyDocument::new("Top".into());
    let seed = insert(
        &mut document,
        block(4.0, 4.0, 4.0),
        "Pin",
        Pose::translation(Vec3::X * 30.0),
    );
    let carrier = insert(&mut document, block(20.0, 10.0, 5.0), "Plate", Pose::IDENTITY);
    document.regenerate();
    let plate = document.component(&carrier).expect("there").definition;
    let normal = face_reference(document.state(plate).expect("built"), Vec3::Z);
    let pattern = document
        .add_pattern(
            vec![seed.clone()],
            around(AxisChoice::On(normal.clone()), 4),
            vec![Some(OccurrencePath::top(carrier.clone()))],
            vec![],
        )
        .expect("added");
    document.regenerate();
    // A normal gives no line: a circular pattern needs one.
    let (_, problems) = document.members(document.root());
    assert!(matches!(&problems[..], [AssemblyError::Pattern { pattern: p, .. }] if *p == pattern));
    // About the base axis Z.
    document
        .edit_pattern(
            &pattern,
            vec![seed.clone()],
            around(AxisChoice::Base(BaseAxis::Z), 4),
            vec![None],
            vec![],
        )
        .expect("edited");
    document.regenerate();
    let instance = |document: &AssemblyDocument, k: u32| {
        let copy = CopyOf {
            owner: pattern.clone(),
            instance: Some(PatternFeature::instance_name(&pattern, (k, 1))),
        };
        member(document, &copy.copied(&seed)).pose
    };
    for k in 2..=4u32 {
        let turn = Pose::new(Transform::from_rotation(Vec3::Z, FRAC_PI_2 * f64::from(k - 1)));
        assert_same_pose(&instance(&document, k), &Pose::translation(Vec3::X * 30.0).then(&turn));
    }
    // About the vertical edge of the plate at its corner, a half turn (the same whichever way the edge runs), which
    // follows the plate when it moves.
    let state = document.state(plate).expect("built");
    let corner = Name::edge(vec![face(state, -Vec3::X), face(state, -Vec3::Y)]);
    let edge = Reference::new(state, corner).expect("the edge exists");
    let carriers = vec![Some(OccurrencePath::top(carrier.clone()))];
    document
        .edit_pattern(
            &pattern,
            vec![seed.clone()],
            around(AxisChoice::On(edge), 2),
            carriers,
            vec![],
        )
        .expect("edited");
    for plate_pose in [Pose::IDENTITY, turned(FRAC_PI_6, Vec3::new(5.0, -8.0, 0.0))] {
        document.move_component(&carrier, plate_pose).expect("moved");
        document.regenerate();
        let half = Transform::from_rotation_about(plate_pose.origin(), plate_pose.apply_direction(Vec3::Z), PI);
        let expected = Pose::translation(Vec3::X * 30.0).then(&Pose::new(half));
        assert_same_pose(&instance(&document, 2), &expected);
    }
}

#[test]
fn a_mirrored_component_reflects_every_point_of_its_seed_and_two_mirrors_share_one_image() {
    let mut document = AssemblyDocument::new("Top".into());
    let seed_pose = turned(0.4, Vec3::new(12.0, -3.0, 2.0));
    let seed = insert(
        &mut document,
        part_of(&[(0.0, 0.0, 20.0, 10.0), (25.0, 0.0, 5.0, 5.0)], 5.0),
        "L",
        seed_pose,
    );
    let plate = insert(
        &mut document,
        block(20.0, 10.0, 5.0),
        "Plate",
        turned(FRAC_PI_6, Vec3::new(-50.0, 7.0, 0.0)),
    );
    document.regenerate();
    let plate_definition = document.component(&plate).expect("there").definition;
    let side = face_reference(document.state(plate_definition).expect("built"), Vec3::X);
    let planes = [
        MirrorPlane::Base(BasePlane::Right),
        MirrorPlane::Base(BasePlane::Front),
        MirrorPlane::On(OccurrenceReference {
            path: OccurrencePath::top(plate.clone()),
            reference: Some(side),
        }),
    ];
    let mut images = Vec::new();
    for plane in planes {
        let mirror = document.add_mirror(vec![seed.clone()], plane.clone()).expect("added");
        document.regenerate();
        let copy = CopyOf {
            owner: mirror.clone(),
            instance: None,
        };
        let mirrored = member(&document, &copy.copied(&seed));
        assert!(!mirrored.pose.motion().is_mirror(), "the pose is proper");
        let reflection = match &plane {
            MirrorPlane::Base(base) => {
                let chosen = base.chosen();
                Transform::from_reflection(chosen.origin, chosen.normal)
            }
            MirrorPlane::On(_) => {
                let plate = document.component(&plate).expect("there").pose;
                Transform::from_reflection(
                    plate.apply_point(Vec3::new(20.0, 0.0, 0.0)),
                    plate.apply_direction(Vec3::X),
                )
            }
        };
        let definition = document.component(&seed).expect("there").definition;
        let seed_points = vertices(document.state(definition).expect("built"), &seed_pose);
        let image_points = vertices(document.state(mirrored.definition).expect("built"), &mirrored.pose);
        assert_eq!(seed_points.len(), image_points.len());
        for p in seed_points {
            let reflected = reflection.apply_point(p);
            assert!(
                image_points.iter().any(|q| q.dist(reflected) < 1e-9),
                "{reflected:?} is a point of the image"
            );
        }
        images.push(mirrored.definition);
    }
    assert!(
        images.windows(2).all(|w| w[0] == w[1]),
        "one mirror image of one definition"
    );
    let image_state = document.state(images[0]).expect("built");
    let named = crate::mirrored_copy().copied(&face(document.state(DefinitionId(1)).expect("built"), Vec3::Z));
    let mirrored_name = CopyOf {
        owner: document.root_assembly().mirrors()[0].name.clone(),
        instance: None,
    }
    .copied(&seed);
    let reference = OccurrenceReference {
        path: OccurrencePath::top(mirrored_name),
        reference: Some(Reference::new(image_state, named).expect("the image names the face under its original")),
    };
    assert!(
        document.resolve(&reference, Need::One).is_ok(),
        "a reference into a mirrored component"
    );
}

#[test]
fn an_exploded_view_applies_its_steps_in_order_through_the_nesting_and_to_single_bodies() {
    let mut sub = AssemblyDocument::new("Sub".into());
    let inner = insert(
        &mut sub,
        block(10.0, 10.0, 10.0),
        "Cube",
        Pose::translation(Vec3::X * 10.0),
    );
    let mut document = AssemblyDocument::new("Top".into());
    let pair = insert(
        &mut document,
        part_of(&[(0.0, 0.0, 5.0, 5.0), (10.0, 0.0, 5.0, 5.0)], 5.0),
        "Pair",
        Pose::IDENTITY,
    );
    let sub_component = document
        .insert_component(Incoming::Document(sub), Pose::translation(Vec3::Y * 40.0), &canonical)
        .expect("inserted");
    document.regenerate();
    let view = document.add_exploded_view();
    let up = ExplodeMotion::Translate {
        direction: Vec3::Z,
        distance: 10.0,
    };
    let turn = ExplodeMotion::Rotate {
        origin: Vec3::ZERO,
        axis: Vec3::Z,
        angle: FRAC_PI_2,
    };
    let whole = |path: OccurrencePath| Moved { path, body: None };
    document
        .set_explode_step(&view, None, vec![whole(OccurrencePath::top(sub_component.clone()))], up)
        .expect("a step");
    document
        .set_explode_step(
            &view,
            None,
            vec![whole(OccurrencePath::top(sub_component.clone()))],
            turn,
        )
        .expect("a step");
    let pair_definition = document.component(&pair).expect("there").definition;
    let state = document.state(pair_definition).expect("built");
    let second_body = state.world().body(state.bodies()[1]).name().clone();
    let body = Moved {
        path: OccurrencePath::top(pair.clone()),
        body: Some(second_body.clone()),
    };
    document.set_explode_step(&view, None, vec![body], up).expect("a step");
    let Exploded { shown, missing } = document.shown(&view).expect("the view");
    assert!(missing.is_empty());
    let pose_of = |path: &OccurrencePath| shown.iter().find(|s| s.path == *path).expect("shown").clone();
    let deep = pose_of(&OccurrencePath::top(sub_component.clone()).child(inner.clone()));
    // Up by 10, then turned a quarter about Z: the order of the steps.
    let solved = Pose::translation(Vec3::X * 10.0).then(&Pose::translation(Vec3::Y * 40.0));
    let expected = solved
        .then(&Pose::translation(Vec3::Z * 10.0))
        .then(&Pose::new(Transform::from_rotation(Vec3::Z, FRAC_PI_2)));
    assert_same_pose(&deep.pose, &expected);
    let pair_shown = pose_of(&OccurrencePath::top(pair.clone()));
    assert_same_pose(&pair_shown.pose, &Pose::IDENTITY);
    assert_eq!(pair_shown.bodies.len(), 1, "one body moved on its own");
    assert_eq!(pair_shown.bodies[0].0, second_body);
    assert_same_pose(&pair_shown.bodies[0].1, &Pose::translation(Vec3::Z * 10.0));
}

#[test]
fn a_spread_moves_each_occurrence_by_the_factor_times_its_offset_from_the_common_centre() {
    let mut document = AssemblyDocument::new("Top".into());
    let a = insert(&mut document, block(10.0, 10.0, 10.0), "Cube", Pose::IDENTITY);
    let b = insert(
        &mut document,
        block(10.0, 10.0, 10.0),
        "Cube",
        Pose::translation(Vec3::X * 30.0),
    );
    document.regenerate();
    let view = document.add_exploded_view();
    let moved = [&a, &b]
        .iter()
        .map(|n| Moved {
            path: OccurrencePath::top((*n).clone()),
            body: None,
        })
        .collect();
    document
        .set_explode_step(&view, None, moved, ExplodeMotion::Spread { factor: 0.5 })
        .expect("a step");
    let shown = document.shown(&view).expect("the view").shown;
    // The centres 5 and 35 about the common centre 20: offsets ∓15, moved by ∓7.5.
    assert_same_pose(&shown[0].pose, &Pose::translation(Vec3::X * -7.5));
    assert_same_pose(&shown[1].pose, &Pose::translation(Vec3::X * 37.5));
    assert!(matches!(
        document.set_explode_step(&view, None, vec![], ExplodeMotion::Spread { factor: 0.5 }),
        Err(AssemblyError::ExplodeMotion)
    ));
}

#[test]
fn the_bill_of_materials_counts_occurrences_per_definition_in_the_three_structures() {
    let mut sub = AssemblyDocument::new("Sub".into());
    insert(&mut sub, block(10.0, 10.0, 10.0), "Cube", Pose::IDENTITY);
    insert(
        &mut sub,
        block(10.0, 10.0, 10.0),
        "Cube",
        Pose::translation(Vec3::X * 20.0),
    );
    insert(&mut sub, block(4.0, 4.0, 4.0), "Pin", Pose::translation(Vec3::Y * 20.0));
    let mut document = AssemblyDocument::new("Top".into());
    let cube = insert(&mut document, block(10.0, 10.0, 10.0), "Cube", Pose::IDENTITY);
    for y in [50.0, 100.0] {
        document
            .insert_component(
                Incoming::Document(sub.clone()),
                Pose::translation(Vec3::Y * y),
                &canonical,
            )
            .expect("inserted");
    }
    let pin = insert(&mut document, block(4.0, 4.0, 4.0), "Pin", Pose::IDENTITY);
    let settings = ComponentSettings {
        suppressed: Some(true),
        ..ComponentSettings::default()
    };
    document.set_component(&pin, settings).expect("set");
    document
        .add_mirror(vec![cube.clone()], MirrorPlane::Base(BasePlane::Right))
        .expect("added");
    document.regenerate();
    let cube_definition = document.component(&cube).expect("there").definition;
    let pin_definition = document.component(&pin).expect("there").definition;
    let sub_definition = document.root_assembly().components()[1].definition;
    let image = document.mirror_of(cube_definition).expect("an image");
    let rows = |structure| -> Vec<(u32, DefinitionId, u32)> {
        document
            .bom(structure)
            .iter()
            .map(|r| (r.level, r.definition, r.quantity))
            .collect()
    };
    assert_eq!(
        rows(BomStructure::TopLevel),
        vec![(0, cube_definition, 1), (0, sub_definition, 2), (0, image, 1)]
    );
    assert_eq!(
        rows(BomStructure::PartsOnly),
        vec![(0, cube_definition, 5), (0, pin_definition, 2), (0, image, 1)]
    );
    assert_eq!(
        rows(BomStructure::Indented),
        vec![
            (0, cube_definition, 1),
            (0, sub_definition, 2),
            (1, cube_definition, 2),
            (1, pin_definition, 1),
            (0, image, 1)
        ]
    );
    let volume = |r: &BomRow| r.volume.expect("measured");
    let top = document.bom(BomStructure::TopLevel);
    assert!((volume(&top[0]) - 1000.0).abs() < 1e-6);
    assert!(
        (volume(&top[1]) - 2064.0).abs() < 1e-6,
        "a sub-assembly's volume is that of its occurrences"
    );
    let mass = document.mass_properties().expect("measured").expect("solids");
    assert!(
        (mass.volume - (1000.0 * 6.0 + 64.0 * 2.0)).abs() < 1e-6,
        "all occurrences, the suppressed left out"
    );
}

#[test]
fn a_plane_taken_in_context_is_a_fixed_plane_that_updates_with_its_source() {
    let mut document = AssemblyDocument::new("Top".into());
    let base = insert(
        &mut document,
        block(20.0, 10.0, 5.0),
        "Base",
        turned(FRAC_PI_6, Vec3::new(3.0, 4.0, 2.0)),
    );
    let edited = insert(
        &mut document,
        block(4.0, 4.0, 4.0),
        "Pin",
        turned(-0.3, Vec3::new(-10.0, 0.0, 1.0)),
    );
    document.regenerate();
    let base_definition = document.component(&base).expect("there").definition;
    let source = OccurrenceReference {
        path: OccurrencePath::top(base.clone()),
        reference: Some(face_reference(document.state(base_definition).expect("built"), Vec3::Z)),
    };
    let path = OccurrencePath::top(edited.clone());
    let feature = document.add_in_context_plane(&path, &source).expect("added");
    document.regenerate();
    let (part, pose) = document.part_occurrence(&path).expect("a part");
    let plane = |document: &AssemblyDocument| {
        let state = document.state(part).expect("built");
        let entry = state.planes().find(|p| p.name == feature).expect("the plane").clone();
        (entry.frame.origin(), entry.frame.z())
    };
    let check = |document: &AssemblyDocument, base_pose: Pose| {
        let (origin, normal) = plane(document);
        // In the assembly, the plane is the top of the base: z = 5 in its frame.
        let normal_there = pose.apply_direction(normal);
        let origin_there = base_pose.inverse().apply_point(pose.apply_point(origin));
        assert!(normal_there.dist(base_pose.apply_direction(Vec3::Z)) < 1e-9);
        assert!((origin_there.z - 5.0).abs() < 1e-9);
    };
    check(&document, document.component(&base).expect("there").pose);
    let raised = turned(FRAC_PI_6, Vec3::new(3.0, 4.0, 12.0));
    document.move_component(&base, raised).expect("moved");
    let lost = document.update_in_context(part).expect("a part");
    assert!(lost.is_empty());
    document.regenerate();
    check(&document, raised);
    let Some(Feature::Plane(plane_feature)) = document
        .definition(part)
        .part()
        .and_then(|p| p.position(&feature).map(|at| p.features()[at].clone()))
    else {
        panic!("the plane feature is there");
    };
    assert!(matches!(plane_feature.definition(), PlaneDefinition::Fixed { .. }));
    let suppress = ComponentSettings {
        suppressed: Some(true),
        ..ComponentSettings::default()
    };
    document.set_component(&base, suppress).expect("set");
    let kept = plane(&document);
    let lost = document.update_in_context(part).expect("a part");
    assert!(matches!(&lost[..], [AssemblyError::InContextLost { feature: f, .. }] if *f == feature));
    document.regenerate();
    assert_eq!(plane(&document), kept, "a lost source keeps the value");
    assert!(matches!(
        document.add_in_context_plane(
            &path,
            &OccurrenceReference {
                path: path.clone(),
                reference: None
            }
        ),
        Err(AssemblyError::InContextItself)
    ));
}

#[test]
fn a_document_is_restored_only_when_its_definitions_meet_the_invariant() {
    let part = |label: &str| Definition::new(Content::Part(Box::new(block(1.0, 1.0, 1.0))), label.into());
    let component = |definition: u32| Component {
        name: Name::numbered(None, Token::Component, 1),
        definition: DefinitionId(definition),
        instance: 1,
        pose: Pose::IDENTITY,
        fixed: false,
        suppressed: false,
        hidden: false,
        appearance: None,
    };
    let assembly = |definition: u32| {
        let mut counters = pm_naming::NameCounters::new();
        counters.raise(Token::Component, 2);
        let assembly = Assembly::restore(AssemblyObjects {
            components: vec![component(definition)],
            counters,
            instances: vec![(DefinitionId(definition), 2)],
            ..AssemblyObjects::default()
        })
        .expect("valid");
        Definition::new(Content::Assembly(Box::new(assembly)), "A".into())
    };
    let restore = |definitions: Vec<(DefinitionId, Definition)>| {
        AssemblyDocument::restore(definitions, DefinitionId(9), DefinitionId(0))
    };
    assert!(restore(vec![(DefinitionId(0), assembly(1)), (DefinitionId(1), part("P"))]).is_ok());
    assert!(matches!(
        restore(vec![(DefinitionId(0), assembly(2)), (DefinitionId(1), part("P"))]),
        Err(AssemblyError::DefinitionMissing {
            definition: DefinitionId(2)
        })
    ));
    assert!(matches!(
        restore(vec![
            (DefinitionId(0), assembly(1)),
            (DefinitionId(1), part("P")),
            (DefinitionId(2), part("Q"))
        ]),
        Err(AssemblyError::DefinitionUnused {
            definition: DefinitionId(2)
        })
    ));
    assert!(matches!(
        restore(vec![(DefinitionId(0), assembly(1)), (DefinitionId(1), assembly(0))]),
        Err(AssemblyError::DefinitionCycle { .. })
    ));
    assert!(matches!(
        restore(vec![(DefinitionId(0), part("P"))]),
        Err(AssemblyError::Malformed(Malformed::RootNotAssembly))
    ));
}
