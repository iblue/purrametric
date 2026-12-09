//! The tests of the assembly file: what is written is read back as it was, and a file that breaks the format or the
//! invariant of a document is refused with its code.

use std::sync::Arc;

use pm_assembly::{
    AssemblyDocument, AssemblyError, ComponentSettings, Content, ExplodeMotion, Incoming, MirrorPlane, Moved,
    OccurrencePath, OccurrenceReference, Pose,
};
use pm_errors::BugId;
use pm_features::{
    AxisChoice, BaseAxis, BasePlane, BugFile, BugSink, Feature, LinearDirection, Part, PatternLayout, PlaneDefinition,
    PlaneFeature,
};
use pm_font::NoFonts;
use pm_naming::{EntityKind, Reference, Token};
use pm_numerics::{Transform, Vec3};
use serde_json::Value;

use super::{AssemblyFileError, canonical, read_assembly, write_assembly};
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

/// The file of `document` as JSON, changed by `change`, read again.
fn changed(change: impl FnOnce(&mut Value)) -> Result<AssemblyDocument, Refusal> {
    let mut file: Value = serde_json::from_str(&write_assembly(&document())).expect("JSON");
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
    let newer = changed(|file| file["version"] = serde_json::json!(2));
    assert!(matches!(
        newer,
        Err(Refusal::AssemblyFile(AssemblyFileError::Version { version: 2 }))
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
