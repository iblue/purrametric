//! The tests of the assembly file: what is written is read back as it was, and a file that breaks the format or the
//! invariant of a document is refused with its code.

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_assembly::{
    Along, AssemblyDocument, AssemblyError, BaseGeometry, ComponentSettings, Content, ExplodeMotion, Incoming,
    MateKind, MateReference, MateSettings, MirrorPlane, Moved, OccurrencePath, OccurrenceReference, Pose,
};
use pm_errors::BugId;
use pm_features::{
    AxisChoice, BaseAxis, BasePlane, BugFile, BugSink, Feature, LinearDirection, Part, PatternLayout, PlaneDefinition,
    PlaneFeature,
};
use pm_font::NoFonts;
use pm_naming::{EntityKind, Reference, Token};
use pm_numerics::{Transform, Vec3, atan2, cos, sin};
use serde_json::Value;

use super::{AssemblyFileError, FILE_VERSION, canonical, read_assembly, write_assembly};
use crate::errors::Refusal;

/// A sink for bugs that no test of the file meets.
struct NoBugs;

impl BugSink for NoBugs {
    fn write(&self, _file: BugFile) -> BugId {
        panic!("a test of the assembly file meets no bug")
    }
}

/// A part of one construction plane, fixed at the height `z`: parts that differ by `z` differ in content.
fn plane_part(z: f64) -> Part {
    let mut part = Part::new(Arc::new(NoBugs));
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Fixed {
        point: Vec3::new(0.0, 0.0, z),
        normal: Vec3::Z,
    };
    part.insert(Feature::Plane(PlaneFeature::new(name, definition, false)));
    part
}

/// Inserts a component of `part` labelled `label` into `document` at `pose`.
fn insert(document: &mut AssemblyDocument, part: Part, label: &str, pose: Pose) -> pm_naming::Name {
    let incoming = Incoming::Part {
        part: Box::new(part),
        label: label.into(),
        source: None,
    };
    document.insert_component(incoming, pose, &canonical).expect("inserted")
}

/// Reads `content` as an assembly file.
fn read(content: &str) -> Result<AssemblyDocument, Refusal> {
    read_assembly(content, &NoFonts, Arc::new(NoBugs))
}

/// A document with a sub-assembly, a part placed at three levels, a pattern, a mirror, an exploded view and a link.
fn document() -> AssemblyDocument {
    let mut inner = AssemblyDocument::new("Inner".into());
    insert(&mut inner, plane_part(1.0), "Shared", Pose::translation(Vec3::X));
    let mut middle = AssemblyDocument::new("Middle".into());
    insert(&mut middle, plane_part(1.0), "Shared", Pose::IDENTITY);
    middle
        .insert_component(Incoming::Document(inner), Pose::translation(Vec3::Y * 5.0), &canonical)
        .expect("inserted");
    let mut document = AssemblyDocument::new("Top".into());
    let shared = insert(&mut document, plane_part(1.0), "Shared", Pose::IDENTITY);
    let turned = Pose::new(Transform::from_rotation(Vec3::new(0.0, 0.6, 0.8), 0.3));
    let sub = document
        .insert_component(Incoming::Document(middle), turned, &canonical)
        .expect("inserted");
    let other = insert(
        &mut document,
        plane_part(2.0),
        "Other",
        Pose::translation(Vec3::Z * 9.0),
    );
    let settings = ComponentSettings {
        fixed: Some(true),
        hidden: Some(true),
        ..ComponentSettings::default()
    };
    document.set_component(&shared, settings).expect("set");
    let layout = PatternLayout::Linear {
        first: LinearDirection {
            direction: AxisChoice::Base(BaseAxis::Y),
            flip: true,
            spacing: 12.5,
            count: 3,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    };
    document
        .add_pattern(vec![other.clone()], layout, vec![None], vec![(2, 1)])
        .expect("a pattern");
    let plane = Reference::restore(EntityKind::Plane, pm_naming::Name::numbered(None, Token::Plane, 1));
    let on = OccurrenceReference {
        path: OccurrencePath::top(other.clone()),
        reference: Some(plane),
    };
    document
        .add_mirror(vec![shared.clone()], MirrorPlane::On(on.clone()))
        .expect("a mirror");
    document
        .add_mirror(vec![other.clone()], MirrorPlane::Base(BasePlane::Front))
        .expect("a mirror");
    let view = document.add_exploded_view();
    let moved = vec![Moved {
        path: OccurrencePath::top(sub.clone()),
        body: None,
    }];
    let motion = ExplodeMotion::Rotate {
        origin: Vec3::new(1.0, 2.0, 3.0),
        axis: Vec3::Y,
        angle: 0.25,
    };
    document.set_explode_step(&view, None, moved, motion).expect("a step");
    document.regenerate();
    document
        .add_in_context_plane(&OccurrencePath::top(shared), &on)
        .expect("a plane in context");
    document
}

#[test]
fn an_assembly_file_is_read_as_it_was_written() {
    let document = document();
    let written = write_assembly(&document);
    let again = read(&written).expect("the file reads");
    assert_eq!(
        write_assembly(&again),
        written,
        "write, read, write gives the same bytes"
    );
    assert_eq!(again.root(), document.root());
    assert_eq!(again.next_id(), document.next_id());
    for ((a, x), (b, y)) in document.definitions().zip(again.definitions()) {
        assert_eq!((a, &x.label, &x.source), (b, &y.label, &y.source));
        assert_eq!(canonical(&x.content), canonical(&y.content));
    }
    // A pose is stored as its origin and x and y axes, its z axis read as x × y: equal to the rounding of a cross
    // product the first time, exactly from then on.
    let (written_root, read_root) = (document.root_assembly(), again.root_assembly());
    assert_eq!(written_root.patterns(), read_root.patterns());
    assert_eq!(written_root.mirrors(), read_root.mirrors());
    assert_eq!(written_root.explodes(), read_root.explodes());
    assert_eq!(written_root.links(), read_root.links());
    assert_eq!(written_root.counters(), read_root.counters());
    assert_eq!(written_root.instances(), read_root.instances());
    for (a, b) in written_root.components().iter().zip(read_root.components()) {
        assert_eq!((&a.name, a.definition, a.instance), (&b.name, b.definition, b.instance));
        assert_eq!(
            (a.fixed, a.suppressed, a.hidden, &a.appearance),
            (b.fixed, b.suppressed, b.hidden, &b.appearance)
        );
        let p = Vec3::new(3.0, -2.0, 7.0);
        assert!(a.pose.apply_point(p).dist(b.pose.apply_point(p)) < 1e-14);
    }
    let twice = read(&write_assembly(&again)).expect("the file reads");
    assert_eq!(twice.root_assembly(), again.root_assembly());
}

/// The file of [`document`] as a kernel with version 1 of the format wrote it.
const VERSION_1: &str = include_str!("version_1.json");

#[test]
fn an_assembly_file_of_version_1_is_the_document_it_was_written_from() {
    assert!(VERSION_1.contains(r#""version":1"#) && !VERSION_1.contains(r#""version":2"#));
    let read = read(VERSION_1).expect("a file of version 1 reads");
    assert_eq!(write_assembly(&read), write_assembly(&document()));
}

#[test]
fn a_part_placed_at_three_levels_is_stored_once_and_two_equal_contents_stay_two() {
    let mut document = document();
    let file: Value = serde_json::from_str(&write_assembly(&document)).expect("JSON");
    let shared = file["definitions"]
        .as_array()
        .expect("a table")
        .iter()
        .filter(|d| d["label"] == "Shared" && d.get("part").is_some())
        .count();
    assert_eq!(shared, 1, "the part of three levels is one definition");
    let component = document.root_assembly().components()[0].name.clone();
    let own = document.make_independent(&component).expect("independent");
    let again = read(&write_assembly(&document)).expect("the file reads");
    let parts = again
        .definitions()
        .filter(|(_, d)| matches!(d.content, Content::Part(_)) && d.label == "Shared")
        .count();
    assert_eq!(parts, 2, "the same content in two definitions stays two");
    assert!(again.find(own).is_some());
}

/// The file of the test's `document` as JSON, changed by `change`, read again.
fn changed(change: impl FnOnce(&mut Value)) -> Result<AssemblyDocument, Refusal> {
    changed_file(&document(), change)
}

/// The file of `document` as JSON, changed by `change`, read again.
fn changed_file(document: &AssemblyDocument, change: impl FnOnce(&mut Value)) -> Result<AssemblyDocument, Refusal> {
    let mut file: Value = serde_json::from_str(&write_assembly(document)).expect("JSON");
    change(&mut file);
    read(&file.to_string())
}

/// The definitions of a file, to change.
fn definitions(file: &mut Value) -> &mut Vec<Value> {
    file["definitions"].as_array_mut().expect("a table")
}

#[test]
fn a_pose_that_is_not_rigid_and_proper_is_refused() {
    for x in [[1.0, 0.01, 0.0], [2.0, 0.0, 0.0]] {
        let refused = changed(|file| {
            let root = definitions(file).iter_mut().find(|d| d["id"] == 0).expect("the root");
            root["assembly"]["components"][0]["pose"]["x"] = serde_json::json!(x);
        });
        assert!(
            matches!(
                &refused,
                Err(Refusal::AssemblyFile(AssemblyFileError::PoseNotRigid { .. }))
            ),
            "{refused:?}"
        );
    }
    let mirrored = changed(|file| {
        let root = definitions(file).iter_mut().find(|d| d["id"] == 0).expect("the root");
        root["assembly"]["components"][0]["pose"]["y"] = serde_json::json!([0.0, 0.0, 1.0]);
        root["assembly"]["components"][0]["pose"]["x"] = serde_json::json!([0.0, 1.0, 0.0]);
    });
    assert!(
        mirrored.is_ok(),
        "x and y perpendicular unit vectors always make a proper pose"
    );
}

#[test]
fn a_cycle_a_missing_and_an_unused_definition_are_refused() {
    let missing = changed(|file| {
        let root = definitions(file).iter_mut().find(|d| d["id"] == 0).expect("the root");
        root["assembly"]["components"][0]["definition"] = serde_json::json!(77);
        let instances = root["assembly"]["instances"].as_array_mut().expect("a table");
        instances.push(serde_json::json!({ "definition": 77, "next": 2 }));
    });
    assert!(matches!(
        missing,
        Err(Refusal::AssemblyFile(AssemblyFileError::Document(
            AssemblyError::DefinitionMissing { .. }
        )))
    ));
    let unused = changed(|file| {
        let next = file["next"].as_u64().expect("a number");
        let copy = definitions(file)
            .iter()
            .find(|d| d["label"] == "Other")
            .expect("a part")
            .clone();
        let mut copy = copy;
        copy["id"] = serde_json::json!(next);
        definitions(file).push(copy);
        file["next"] = serde_json::json!(next + 1);
    });
    assert!(matches!(
        unused,
        Err(Refusal::AssemblyFile(AssemblyFileError::Document(
            AssemblyError::DefinitionUnused { .. }
        )))
    ));
    let cycle = changed(|file| {
        let middle = definitions(file)
            .iter_mut()
            .find(|d| d["label"] == "Middle")
            .expect("the sub-assembly");
        let placed = middle["assembly"]["components"][0]["definition"].clone();
        middle["assembly"]["components"][0]["definition"] = serde_json::json!(0);
        let instances = middle["assembly"]["instances"].as_array_mut().expect("a table");
        let entry = instances
            .iter_mut()
            .find(|i| i["definition"] == placed)
            .expect("its instances");
        entry["definition"] = serde_json::json!(0);
    });
    assert!(matches!(
        cycle,
        Err(Refusal::AssemblyFile(AssemblyFileError::Document(
            AssemblyError::DefinitionCycle { .. }
        )))
    ));
}

#[test]
fn another_format_or_version_is_refused_with_its_code() {
    assert!(matches!(
        read("{}"),
        Err(Refusal::AssemblyFile(AssemblyFileError::Format))
    ));
    let part = super::super::write_part(&plane_part(0.0));
    assert!(matches!(
        read(&part),
        Err(Refusal::AssemblyFile(AssemblyFileError::Format))
    ));
    const LATER: u32 = FILE_VERSION + 1;
    let newer = changed(|file| file["version"] = serde_json::json!(LATER));
    assert!(matches!(
        newer,
        Err(Refusal::AssemblyFile(AssemblyFileError::Version { version: LATER }))
    ));
    let two = changed(|file| {
        let root = definitions(file).iter_mut().find(|d| d["id"] == 0).expect("the root");
        root["mirror"] = serde_json::json!({ "of": 1 });
    });
    assert!(
        matches!(two, Err(Refusal::BadRequest(_))),
        "a definition of two contents"
    );
}

#[test]
fn a_fixed_plane_of_a_part_file_is_read_as_it_was_written() {
    let part = plane_part(4.5);
    let written = super::super::write_part(&part);
    let opened = super::super::read_part(&written, &NoFonts).expect("the file reads");
    let Feature::Plane(plane) = &opened.features[0] else {
        panic!("a plane feature");
    };
    assert_eq!(
        plane.definition(),
        &PlaneDefinition::Fixed {
            point: Vec3::new(0.0, 0.0, 4.5),
            normal: Vec3::Z
        }
    );
}

/// A reference to the construction plane of a plane part placed as the component `component` of the root.
fn plane_of(component: &pm_naming::Name) -> MateReference {
    MateReference::On(OccurrenceReference {
        path: OccurrencePath::top(component.clone()),
        reference: Some(Reference::restore(
            EntityKind::Plane,
            pm_naming::Name::numbered(None, Token::Plane, 1),
        )),
    })
}

/// The component `component` of the root as a whole.
fn whole(component: &pm_naming::Name) -> MateReference {
    MateReference::On(OccurrenceReference {
        path: OccurrencePath::top(component.clone()),
        reference: None,
    })
}

/// Adds a mate of `kind` with `limits` to `document`, completed by the document.
fn mate(document: &mut AssemblyDocument, kind: MateKind, limits: Option<(f64, f64)>) -> pm_naming::Name {
    let settings = MateSettings {
        kind,
        alignment: None,
        side: None,
        limits,
    };
    document.add_mate(settings).expect("a mate")
}

/// Two plane parts, the first fixed, with a mate of every form a file holds: on an object of an occurrence, on a base
/// object of an occurrence and of the assembly, on an occurrence as a whole; a distance with limits, an angle, a lock;
/// a mate of each advanced and each mechanical kind with its further references and parameters; the mates that would
/// contradict the first are suppressed. A third, suppressed plane part holds the pieces of a path, the faces of a cam
/// and the ends of a slot, which a plane part has none of.
fn mated() -> AssemblyDocument {
    let mut document = AssemblyDocument::new("Mated".into());
    let base = insert(&mut document, plane_part(1.0), "Base", Pose::IDENTITY);
    let turned = Pose::new(Transform::from_rotation(Vec3::new(0.0, 0.6, 0.8), 0.3));
    let moving = insert(&mut document, plane_part(2.0), "Moving", turned);
    let away = insert(&mut document, plane_part(3.0), "Away", Pose::IDENTITY);
    let settings = ComponentSettings {
        fixed: Some(true),
        ..ComponentSettings::default()
    };
    document.set_component(&base, settings).expect("set");
    let suppressed = ComponentSettings {
        suppressed: Some(true),
        ..ComponentSettings::default()
    };
    document.set_component(&away, suppressed).expect("set");
    // A mate is completed on the built parts.
    document.regenerate();
    let assembly = |base: BaseGeometry| MateReference::Assembly(base);
    let moving_base = |base: BaseGeometry| MateReference::Base {
        path: OccurrencePath::top(moving.clone()),
        base,
    };
    mate(
        &mut document,
        MateKind::Coincident {
            a: plane_of(&base),
            b: plane_of(&moving),
        },
        None,
    );
    let kinds = [
        (
            MateKind::Distance {
                a: assembly(BaseGeometry::Plane(BasePlane::Top)),
                b: moving_base(BaseGeometry::Plane(BasePlane::Top)),
                distance: 4.0,
            },
            Some((1.0, 6.0)),
        ),
        (
            MateKind::Angle {
                a: assembly(BaseGeometry::Axis(BaseAxis::X)),
                b: moving_base(BaseGeometry::Axis(BaseAxis::Y)),
                angle: 0.5,
            },
            None,
        ),
        (
            MateKind::Perpendicular {
                a: assembly(BaseGeometry::Plane(BasePlane::Front)),
                b: moving_base(BaseGeometry::Plane(BasePlane::Top)),
            },
            None,
        ),
        (
            MateKind::Coincident {
                a: assembly(BaseGeometry::Origin),
                b: moving_base(BaseGeometry::Origin),
            },
            None,
        ),
        (
            MateKind::Lock {
                a: whole(&moving),
                b: whole(&base),
                relative: Pose::IDENTITY,
            },
            None,
        ),
        (
            MateKind::Symmetric {
                a: assembly(BaseGeometry::Plane(BasePlane::Top)),
                b: moving_base(BaseGeometry::Plane(BasePlane::Top)),
                plane: assembly(BaseGeometry::Plane(BasePlane::Front)),
            },
            None,
        ),
        (
            MateKind::Width {
                a: moving_base(BaseGeometry::Plane(BasePlane::Top)),
                a2: Some(moving_base(BaseGeometry::Plane(BasePlane::Front))),
                b: assembly(BaseGeometry::Plane(BasePlane::Top)),
                b2: assembly(BaseGeometry::Plane(BasePlane::Right)),
            },
            None,
        ),
        (
            MateKind::ProfileCentre {
                a: moving_base(BaseGeometry::Plane(BasePlane::Top)),
                b: assembly(BaseGeometry::Plane(BasePlane::Top)),
                offset: -2.5,
            },
            None,
        ),
        (
            MateKind::Path {
                a: moving_base(BaseGeometry::Origin),
                b: plane_of(&away),
                further: vec![plane_of(&away)],
                along: Along::Share(0.4),
            },
            None,
        ),
        (
            MateKind::LinearCoupler {
                a: assembly(BaseGeometry::Axis(BaseAxis::X)),
                b: moving_base(BaseGeometry::Axis(BaseAxis::Y)),
                a_reference: None,
                b_reference: Some(whole(&base)),
                ratio: -1.5,
            },
            None,
        ),
        (
            MateKind::Hinge {
                a: moving_base(BaseGeometry::Axis(BaseAxis::Z)),
                b: assembly(BaseGeometry::Axis(BaseAxis::Z)),
                a2: moving_base(BaseGeometry::Plane(BasePlane::Top)),
                b2: assembly(BaseGeometry::Plane(BasePlane::Top)),
                stops: Some([
                    moving_base(BaseGeometry::Plane(BasePlane::Front)),
                    assembly(BaseGeometry::Plane(BasePlane::Front)),
                ]),
                planes: None,
            },
            Some((0.1, 1.0)),
        ),
        (
            MateKind::Slot {
                a: moving_base(BaseGeometry::Axis(BaseAxis::Z)),
                b: plane_of(&away),
                b2: plane_of(&away),
                along: Along::Distance(2.0),
            },
            None,
        ),
        (
            MateKind::Cam {
                a: moving_base(BaseGeometry::Origin),
                b: plane_of(&away),
                further: vec![plane_of(&away)],
            },
            None,
        ),
        (
            MateKind::Gear {
                a: moving_base(BaseGeometry::Axis(BaseAxis::Z)),
                b: assembly(BaseGeometry::Axis(BaseAxis::Y)),
                ratio: 2.5,
                reverse: true,
            },
            None,
        ),
        (
            MateKind::RackPinion {
                a: moving_base(BaseGeometry::Axis(BaseAxis::Z)),
                b: assembly(BaseGeometry::Axis(BaseAxis::X)),
                per_revolution: 31.4,
                reverse: false,
            },
            None,
        ),
        (
            MateKind::Screw {
                a: moving_base(BaseGeometry::Axis(BaseAxis::Z)),
                b: assembly(BaseGeometry::Axis(BaseAxis::Z)),
                pitch: 1.25,
                reverse: true,
            },
            None,
        ),
        (
            MateKind::UniversalJoint {
                a: moving_base(BaseGeometry::Axis(BaseAxis::Z)),
                b: assembly(BaseGeometry::Axis(BaseAxis::X)),
                pins: [Vec3::X, Vec3::Y],
            },
            None,
        ),
    ];
    for (kind, limits) in kinds {
        let name = mate(&mut document, kind, limits);
        document.suppress_mate(&name, true).expect("suppressed");
    }
    document.regenerate();
    document
}

#[test]
fn the_mates_of_an_assembly_file_are_read_as_they_were_written() {
    let document = mated();
    let written = write_assembly(&document);
    let again = read(&written).expect("the file reads");
    assert_eq!(
        write_assembly(&again),
        written,
        "write, read, write gives the same bytes"
    );
    let (before, after) = (document.root_assembly().mates(), again.root_assembly().mates());
    assert_eq!(before.len(), 18);
    assert_eq!(before.len(), after.len());
    for (a, b) in before.iter().zip(after) {
        assert_eq!(
            (&a.name, a.alignment, a.side, a.limits, a.suppressed),
            (&b.name, b.alignment, b.side, b.limits, b.suppressed)
        );
        match (&a.kind, &b.kind) {
            // A pose is stored as its origin and x and y axes, its z axis read as x × y.
            (MateKind::Lock { relative: x, .. }, MateKind::Lock { relative: y, .. }) => {
                assert_eq!(a.kind.references(), b.kind.references());
                let p = Vec3::new(3.0, -2.0, 7.0);
                assert!(x.apply_point(p).dist(y.apply_point(p)) < 1e-14);
            }
            (x, y) => assert_eq!(x, y),
        }
    }
    let twice = read(&write_assembly(&again)).expect("the file reads");
    assert_eq!(
        twice.root_assembly().mates(),
        after,
        "the second reading gives the same mates bit for bit"
    );
}

/// The first mate of the kind `kind` of the root's file.
fn kind_of<'f>(file: &'f mut Value, kind: &str) -> &'f mut Value {
    let root = definitions(file).iter_mut().find(|d| d["id"] == 0).expect("the root");
    root["assembly"]["mates"]
        .as_array_mut()
        .expect("mates")
        .iter_mut()
        .find(|m| m["kind"] == kind)
        .expect("a mate of the kind")
}

/// The first mate of the root's file.
fn first_mate(file: &mut Value) -> &mut Value {
    let root = definitions(file).iter_mut().find(|d| d["id"] == 0).expect("the root");
    &mut root["assembly"]["mates"][0]
}

/// A case of a test that changes a file: what it is, and the change.
type FileCase = (&'static str, fn(&mut Value));

#[test]
fn a_mate_whose_parameters_or_sides_break_the_format_is_refused() {
    let document = mated();
    let cases: [FileCase; 9] = [
        ("a coincident mate with a distance", |file| {
            first_mate(file)["distance"] = serde_json::json!(1.0);
        }),
        ("a coincident mate with the plane of a symmetric one", |file| {
            let side = first_mate(file)["a"].clone();
            first_mate(file)["plane"] = side;
        }),
        ("a width without the second face of its groove", |file| {
            let width = kind_of(file, "width");
            width.as_object_mut().expect("a mate").remove("b2");
        }),
        ("a hinge with the stop of one side only", |file| {
            let hinge = kind_of(file, "hinge");
            hinge.as_object_mut().expect("a mate").remove("b3");
        }),
        ("a gear without its ratio", |file| {
            let gear = kind_of(file, "gear");
            gear.as_object_mut().expect("a mate").remove("ratio");
        }),
        ("a universal joint without its pins", |file| {
            let joint = kind_of(file, "universalJoint");
            joint.as_object_mut().expect("a mate").remove("pins");
        }),
        ("a screw with the distance per revolution of a rack", |file| {
            kind_of(file, "screw")["perRevolution"] = serde_json::json!(3.0);
        }),
        ("a side of neither path nor base", |file| {
            first_mate(file)["a"] = serde_json::json!({});
        }),
        ("a base object of the assembly with a reference", |file| {
            first_mate(file)["a"]["path"] = serde_json::json!([]);
            first_mate(file)["a"]["base"] = serde_json::json!({ "type": "origin" });
        }),
    ];
    for (case, change) in cases {
        let refused = changed_file(&document, change);
        assert!(matches!(refused, Err(Refusal::BadRequest(_))), "{case}: {refused:?}");
    }
    let unknown = changed_file(&document, |file| first_mate(file)["kind"] = serde_json::json!("weld"));
    assert!(matches!(unknown, Err(Refusal::AssemblyFile(AssemblyFileError::Format))));
    let negative = changed_file(&document, |file| {
        let root = definitions(file).iter_mut().find(|d| d["id"] == 0).expect("the root");
        root["assembly"]["mates"][1]["distance"] = serde_json::json!(-1.0);
    });
    assert!(
        matches!(negative, Err(Refusal::BadRequest(_))),
        "a mate that breaks its invariant breaks the assembly's: {negative:?}"
    );
}

#[test]
fn an_assembly_saved_after_a_drag_through_several_turns_opens_to_its_stored_poses() {
    // Two wheels turning about their z axes, B on a fixed pin, coupled by a gear: B dragged through two turns and a
    // tenth, A turns back by twice that; the file opened again solves to the poses and is written as it was read.
    let mut document = AssemblyDocument::new("Gears".into());
    let a = insert(&mut document, plane_part(0.0), "A", Pose::IDENTITY);
    let pin = insert(&mut document, plane_part(1.0), "Pin", Pose::translation(Vec3::X * 30.0));
    let b = insert(&mut document, plane_part(2.0), "B", Pose::translation(Vec3::X * 30.0));
    let fixed = ComponentSettings {
        fixed: Some(true),
        ..ComponentSettings::default()
    };
    document.set_component(&pin, fixed).expect("set");
    document.regenerate();
    let base = |component: &pm_naming::Name, base: BaseGeometry| MateReference::Base {
        path: OccurrencePath::top(component.clone()),
        base,
    };
    let (axis, top) = (BaseGeometry::Axis(BaseAxis::Z), BaseGeometry::Plane(BasePlane::Top));
    let carriers = [
        (&a, MateReference::Assembly(axis), MateReference::Assembly(top)),
        (&b, base(&pin, axis), base(&pin, top)),
    ];
    for (wheel, on_axis, on_plane) in carriers {
        let concentric = MateKind::Concentric {
            a: base(wheel, axis),
            b: on_axis,
        };
        mate(&mut document, concentric, None);
        let coincident = MateKind::Coincident {
            a: base(wheel, top),
            b: on_plane,
        };
        mate(&mut document, coincident, None);
    }
    let gear = MateKind::Gear {
        a: base(&a, axis),
        b: base(&b, axis),
        ratio: 2.0,
        reverse: false,
    };
    mate(&mut document, gear, None);
    document.regenerate();
    let (frames, turns) = (151, 2.1);
    for k in 1..=frames {
        let angle = turns * TAU * f64::from(k) / f64::from(frames);
        let target = Vec3::new(30.0 + 20.0 * cos(angle), 20.0 * sin(angle), 0.0);
        document.drag(&b, Vec3::X * 20.0, target).expect("dragged");
    }
    // The turn of a wheel about z, from its definition's x axis.
    let turn = |document: &AssemblyDocument, wheel: &pm_naming::Name| {
        let x = document
            .component(wheel)
            .expect("a component")
            .pose
            .apply_direction(Vec3::X);
        atan2(x.y, x.x)
    };
    let tenth = 0.1 * TAU;
    assert!((turn(&document, &b) - tenth).abs() < 1e-2, "{}", turn(&document, &b));
    assert!((turn(&document, &a) + 2.0 * turn(&document, &b)).abs() < 1e-9);
    let errors = |document: &AssemblyDocument| {
        let solution = document.mate_solution(document.root()).expect("solved");
        solution.errors.len()
    };
    assert_eq!(errors(&document), 0);
    let written = write_assembly(&document);
    let mut opened = read(&written).expect("the file reads");
    opened.regenerate();
    assert_eq!(errors(&opened), 0);
    assert_eq!(
        write_assembly(&opened),
        written,
        "the file opened solves to its stored poses"
    );
}
