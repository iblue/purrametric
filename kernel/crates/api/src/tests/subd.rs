//! Tests of the Subd feature over the session and the file: the spec that keeps the cage, the file round trip of the
//! cage with its numbers, tags and counters, the code of the errors of the conversion, and a file that breaks an
//! invariant of the cage, refused with the element.

use std::sync::Arc;

use pm_features::{Feature, Part, SubdFeature};
use pm_geometry::Frame;
use pm_naming::Token;
use pm_numerics::Vec3;
use pm_protocol::feature::{FeatureSpec, SubdFaces as WireSubdFaces};
use pm_protocol::model::ViewKind;
use pm_subd::{
    Anchor, BoxParameters, Cage, CageBuilder, CageOp, NoGeometry, Placement, Sharpness, SubdFaces, SubdivideKind,
};

use super::*;
use crate::errors::Refusal;

/// A box of 3 × 3 × 3 faces with a crease, a semi-sharp edge and a frozen vertex.
fn tagged_box() -> Cage {
    let op = CageOp::Box(BoxParameters {
        placement: Placement {
            frame: Frame::WORLD,
            anchor: Anchor::Corner,
        },
        length: 3.0,
        width: 3.0,
        height: 3.0,
        faces: [3, 3, 3],
    });
    let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    let mut builder = CageBuilder::new(&cage);
    let mut edges = cage.edges().map(|(id, _)| id);
    builder.set_sharpness(edges.next().expect("an edge"), Sharpness::Crease);
    builder.set_sharpness(edges.nth(5).expect("an edge"), Sharpness::Semi(2.5));
    let mut vertices = cage.vertices().map(|(id, _)| id);
    builder.set_frozen(vertices.nth(3).expect("a vertex"), true);
    builder.finish().cage
}

fn part_of(cage: Cage, faces: SubdFaces) -> Part {
    let mut part = Part::new(Arc::new(Count::default()));
    let name = part.new_feature_name(Token::Subd);
    let at = part.insert(Feature::Subd(SubdFeature::new(name, Arc::new(cage), faces)));
    part.regenerate(at).expect("regenerates");
    part
}

fn saved(part: &Part) -> String {
    crate::file::write_part(part)
}

fn opened(content: &str) -> Result<crate::file::OpenedPart, Refusal> {
    crate::file::read_part(content, &pm_font::NoFonts)
}

fn open_in(ui: &mut Ui, content: String) -> (PartView, Vec<pm_protocol::model::ModelView>) {
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    part(ui.send(RequestBody::OpenPart { content, quality: None }))
}

#[test]
fn the_cage_of_a_feature_survives_the_file_with_its_numbers_tags_and_counters() {
    let cage = tagged_box();
    let content = saved(&part_of(cage.clone(), SubdFaces::PerCageFace));
    let read = opened(&content).expect("reads");
    let Feature::Subd(feature) = &read.features[0] else {
        panic!("a Subd feature")
    };
    assert_eq!(feature.cage().content(), cage.content());
    assert_eq!(feature.faces(), SubdFaces::PerCageFace);
    // A file read and written again is the same file.
    let again = crate::file::write_part(
        &Part::restore(
            Arc::new(Count::default()),
            read.features,
            read.rollback,
            read.counters,
            read.variables,
        )
        .expect("the variables apply"),
    );
    assert_eq!(again, content);
}

#[test]
fn the_option_of_the_faces_is_written_and_read() {
    let content = saved(&part_of(tagged_box(), SubdFaces::Merged));
    let json: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    assert_eq!(json["features"][0]["spec"]["faces"], "merged");
    let read = opened(&content).expect("reads");
    let Feature::Subd(feature) = &read.features[0] else {
        panic!("a Subd feature")
    };
    assert_eq!(feature.faces(), SubdFaces::Merged);
}

#[test]
fn a_part_with_a_cage_opens_with_its_body_and_the_spec_without_the_cage() {
    let mut ui = Ui::new();
    let (view, models) = open_in(&mut ui, saved(&part_of(tagged_box(), SubdFaces::Merged)));
    assert_eq!(
        view.features[0].spec,
        FeatureSpec::Subd {
            faces: WireSubdFaces::Merged
        }
    );
    assert_eq!(view.features[0].status, FeatureStatus::Ok);
    let main = models.iter().find(|m| m.kind == ViewKind::Main).expect("the main view");
    assert_eq!(main.bodies.len(), 1);
}

#[test]
fn inserting_the_spec_makes_an_empty_cage_and_replacing_it_keeps_the_cage() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (inserted, models) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Subd {
                faces: WireSubdFaces::Merged,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(inserted.features[0].status, FeatureStatus::Ok);
    assert!(
        models.iter().all(|m| m.bodies.is_empty()),
        "an empty cage makes no body"
    );
    // The cage of a part that was opened survives a change of the option.
    let (view, _) = open_in(&mut ui, saved(&part_of(tagged_box(), SubdFaces::Merged)));
    let before = ui.send(RequestBody::SavePart);
    let (replaced, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: view.features[0].name,
            spec: FeatureSpec::Subd {
                faces: WireSubdFaces::PerCageFace,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(replaced.features[0].status, FeatureStatus::Ok);
    let (ReplyBody::PartFile { content: before }, ReplyBody::PartFile { content: after }) =
        (before, ui.send(RequestBody::SavePart))
    else {
        panic!("files")
    };
    let cage = |content: &str| {
        let json: serde_json::Value = serde_json::from_str(content).expect("JSON");
        json["features"][0]["content"]["cage"].clone()
    };
    assert_eq!(cage(&before), cage(&after));
    assert_eq!(
        serde_json::from_str::<serde_json::Value>(&after).expect("JSON")["features"][0]["spec"]["faces"],
        "perCageFace"
    );
}

#[test]
fn a_cage_the_conversion_refuses_fails_the_feature_with_the_code_and_the_elements() {
    // A quad whose vertices coincide: the cell has no extent.
    let mut builder = CageBuilder::new(&Cage::new());
    let a = builder.add_vertex(Vec3::ZERO);
    let b = builder.add_vertex(Vec3::X);
    let c = builder.add_vertex(Vec3::new(1.0, 1.0, 0.0));
    let d = builder.add_vertex(Vec3::Y);
    builder.add_face(&[a, b, c, d]);
    builder.set_position(c, Vec3::X);
    let mut part = Part::new(Arc::new(Count::default()));
    let name = part.new_feature_name(Token::Subd);
    part.insert(Feature::Subd(SubdFeature::new(
        name,
        Arc::new(builder.finish().cage),
        SubdFaces::Merged,
    )));
    let mut ui = Ui::new();
    let (view, _) = open_in(&mut ui, saved(&part));
    let FeatureStatus::Failed { error } = &view.features[0].status else {
        panic!("the feature fails: {:?}", view.features[0].status)
    };
    assert_eq!(error.code, "Subd.Degenerate");
    assert_eq!(
        error.objects.iter().map(|&o| ui.text(o)).collect::<Vec<_>>(),
        vec!["Subd 1 / CageFace 1".to_string()]
    );
}

/// The file of a box part with `change` applied to the JSON of its cage, refused: the detail of the refusal.
fn refused_with(change: impl FnOnce(&mut serde_json::Value)) -> String {
    let cage = Cage::new()
        .apply(
            &CageOp::Box(BoxParameters {
                placement: Placement {
                    frame: Frame::WORLD,
                    anchor: Anchor::Corner,
                },
                length: 1.0,
                width: 1.0,
                height: 1.0,
                faces: [2, 2, 2],
            }),
            &NoGeometry,
        )
        .expect("a box")
        .cage;
    let mut json: serde_json::Value = serde_json::from_str(&saved(&part_of(cage, SubdFaces::Merged))).expect("JSON");
    change(&mut json["features"][0]["content"]["cage"]);
    match opened(&json.to_string()) {
        Err(Refusal::BadRequest(detail)) => detail,
        Err(other) => panic!("a bad request, not {other:?}"),
        Ok(_) => panic!("the file is refused"),
    }
}

#[test]
fn a_number_given_twice_is_refused_with_the_element() {
    let detail = refused_with(|cage| cage["vertices"][1]["number"] = cage["vertices"][0]["number"].clone());
    assert!(detail.contains("Subd 1 / CageVertex 1 twice"), "{detail}");
}

#[test]
fn a_number_not_below_the_next_is_refused_with_the_element() {
    let detail = refused_with(|cage| cage["nextFace"] = 3.into());
    assert!(detail.contains("CageFace"), "{detail}");
    assert!(detail.contains("not below the next number"), "{detail}");
}

#[test]
fn a_face_that_names_a_vertex_the_cage_lacks_is_refused_with_both() {
    let detail = refused_with(|cage| cage["faces"][0]["vertices"][2] = 9999.into());
    assert!(
        detail.contains("CageFace 1") && detail.contains("CageVertex 9999"),
        "{detail}"
    );
}

#[test]
fn a_face_with_two_corners_violates_the_shape_and_names_the_face() {
    let detail = refused_with(|cage| {
        cage["faces"][0]["vertices"].as_array_mut().expect("a list").truncate(2);
    });
    assert!(detail.contains("Shape") && detail.contains("CageFace 1"), "{detail}");
}

#[test]
fn a_face_that_visits_a_vertex_twice_violates_the_shape_and_names_the_face() {
    let detail = refused_with(|cage| cage["faces"][0]["vertices"][1] = cage["faces"][0]["vertices"][0].clone());
    assert!(detail.contains("Shape") && detail.contains("CageFace 1"), "{detail}");
}

#[test]
fn an_edge_whose_ends_are_one_vertex_violates_the_shape_and_names_the_edge() {
    let detail = refused_with(|cage| cage["edges"][0]["vertices"][1] = cage["edges"][0]["vertices"][0].clone());
    assert!(detail.contains("Shape") && detail.contains("CageEdge"), "{detail}");
}

#[test]
fn an_edge_no_face_has_violates_the_manifold_and_names_the_edge() {
    let detail = refused_with(|cage| {
        // A new edge between two vertices that no face joins directly.
        let edges = cage["edges"].as_array_mut().expect("a list");
        edges.push(serde_json::json!({"number": 1000, "vertices": [1, 26]}));
        cage["nextEdge"] = 1001.into();
    });
    assert!(detail.contains("Manifold") || detail.contains("Shape"), "{detail}");
    assert!(detail.contains("CageEdge"), "{detail}");
}

#[test]
fn a_vertex_without_an_edge_violates_the_manifold_and_names_the_vertex() {
    let detail = refused_with(|cage| {
        let vertices = cage["vertices"].as_array_mut().expect("a list");
        vertices.push(serde_json::json!({"number": 1000, "position": [5.0, 5.0, 5.0]}));
        cage["nextVertex"] = 1001.into();
    });
    assert!(
        detail.contains("Manifold") && detail.contains("CageVertex 1000"),
        "{detail}"
    );
}

#[test]
fn two_faces_that_run_through_an_edge_the_same_way_violate_the_orientation() {
    let detail = refused_with(|cage| {
        // Turn one face over: it then runs through its edges the way its neighbours do.
        cage["faces"][0]["vertices"].as_array_mut().expect("a list").reverse();
    });
    assert!(detail.contains("Oriented") && detail.contains("CageEdge"), "{detail}");
}

#[test]
fn a_position_outside_the_model_space_is_refused_with_the_vertex() {
    let detail = refused_with(|cage| cage["vertices"][0]["position"][0] = 1e300.into());
    assert!(detail.contains("Position") && detail.contains("CageVertex"), "{detail}");
}

#[test]
fn a_semi_sharp_tag_above_the_largest_sharpness_is_refused_with_the_edge() {
    let detail = refused_with(|cage| cage["edges"][0]["sharpness"] = serde_json::json!({"semi": 9.0}));
    assert!(detail.contains("Tags") && detail.contains("CageEdge"), "{detail}");
}

#[test]
fn a_vertex_with_too_many_edges_is_refused_with_the_vertex() {
    // A fan of 40 triangles around one vertex: more edges than the valence allows.
    let mut builder = CageBuilder::new(&Cage::new());
    let centre = builder.add_vertex(Vec3::ZERO);
    let ring: Vec<_> = (0..=40)
        .map(|k| {
            let angle = f64::from(k) * std::f64::consts::TAU / 40.0;
            builder.add_vertex(Vec3::new(pm_numerics::cos(angle), pm_numerics::sin(angle), 0.0))
        })
        .collect();
    for k in 0..40 {
        builder.add_face(&[centre, ring[k], ring[k + 1]]);
    }
    let cage = builder.finish().cage;
    assert!(cage.check().is_err(), "a cage with a vertex of valence 41 is invalid");
    let mut part = Part::new(Arc::new(Count::default()));
    let name = part.new_feature_name(Token::Subd);
    part.insert(Feature::Subd(SubdFeature::new(name, Arc::new(cage), SubdFaces::Merged)));
    match opened(&saved(&part)) {
        Err(Refusal::BadRequest(detail)) => {
            assert!(detail.contains("Valence") || detail.contains("Manifold"), "{detail}")
        }
        other => panic!("refused, got {:?}", other.map(|_| ())),
    }
}

#[test]
fn a_subdivided_cage_round_trips_with_the_numbers_its_faces_have_after_the_split() {
    // The numbers of a cage whose faces were all split once are not those of the order of its faces: the file keeps
    // them.
    let cage = Cage::new()
        .apply(
            &CageOp::Box(BoxParameters {
                placement: Placement {
                    frame: Frame::WORLD,
                    anchor: Anchor::Corner,
                },
                length: 1.0,
                width: 1.0,
                height: 1.0,
                faces: [1, 1, 1],
            }),
            &NoGeometry,
        )
        .expect("a box")
        .cage;
    let faces = cage.faces().map(|(id, _)| id).collect();
    let split = cage
        .apply(
            &CageOp::Subdivide(pm_subd::SubdivideParameters {
                faces,
                kind: SubdivideKind::Simple,
            }),
            &NoGeometry,
        )
        .expect("subdivides")
        .cage;
    let content = saved(&part_of(split.clone(), SubdFaces::Merged));
    let read = opened(&content).expect("reads");
    let Feature::Subd(feature) = &read.features[0] else {
        panic!("a Subd feature")
    };
    assert_eq!(feature.cage().content(), split.content());
}

/// A box of 4 × 2 × 2 faces centred on the origin, made symmetric at the plane x = 0.
fn mirrored_box() -> Cage {
    use pm_geometry::Plane;
    use pm_subd::MirrorSymmetryParameters;
    let op = CageOp::Box(BoxParameters {
        placement: Placement {
            frame: Frame::WORLD,
            anchor: Anchor::Centre,
        },
        length: 4.0,
        width: 4.0,
        height: 4.0,
        faces: [4, 2, 2],
    });
    let whole = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    let face = whole.faces().next().expect("a face").0;
    let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    let mirror = CageOp::MirrorSymmetry(MirrorSymmetryParameters {
        faces: vec![face],
        planes: vec![plane],
    });
    whole.apply(&mirror, &NoGeometry).expect("symmetric").cage
}

/// A plane of 4 × 4 faces centred on the origin, made symmetric about the z axis in four sectors.
fn turned_plane() -> Cage {
    use pm_subd::{PlaneParameters, RadialSymmetryParameters};
    let op = CageOp::Plane(PlaneParameters {
        placement: Placement {
            frame: Frame::WORLD,
            anchor: Anchor::Centre,
        },
        length: 4.0,
        width: 4.0,
        faces: [4, 4],
    });
    let whole = Cage::new().apply(&op, &NoGeometry).expect("a plane").cage;
    let face = whole.faces().next().expect("a face").0;
    let turn = CageOp::RadialSymmetry(RadialSymmetryParameters {
        faces: vec![face],
        axis: Frame::WORLD,
        count: 4,
    });
    whole.apply(&turn, &NoGeometry).expect("symmetric").cage
}

#[test]
fn the_symmetries_of_a_cage_survive_the_file_bit_for_bit_and_are_not_written_without_one() {
    for cage in [mirrored_box(), turned_plane()] {
        assert_eq!(cage.symmetries().len(), 1);
        let content = saved(&part_of(cage.clone(), SubdFaces::Merged));
        let read = opened(&content).expect("reads");
        let Feature::Subd(feature) = &read.features[0] else {
            panic!("a Subd feature")
        };
        assert_eq!(feature.cage().content(), cage.content(), "numbers, tags and symmetries");
        assert_eq!(feature.cage().check(), Ok(()));
        // The positions on the planes and the seam are exact after the file: the cage is valid and expands.
        assert!(feature.cage().expansion().is_ok());
        let again = crate::file::write_part(
            &Part::restore(
                Arc::new(Count::default()),
                read.features,
                read.rollback,
                read.counters,
                read.variables,
            )
            .expect("the variables apply"),
        );
        assert_eq!(again, content, "a file read and written again is the same file");
    }
    let json: serde_json::Value =
        serde_json::from_str(&saved(&part_of(tagged_box(), SubdFaces::Merged))).expect("JSON");
    assert!(json["features"][0]["content"]["cage"].get("symmetries").is_none());
    let json: serde_json::Value =
        serde_json::from_str(&saved(&part_of(mirrored_box(), SubdFaces::Merged))).expect("JSON");
    assert_eq!(
        json["features"][0]["content"]["cage"]["symmetries"][0]["kind"]["type"],
        "mirror"
    );
}

/// The file of a symmetric cage with `change` applied to the JSON of its cage, refused: the detail of the refusal.
fn refused_symmetry(change: impl FnOnce(&mut serde_json::Value)) -> String {
    let mut json: serde_json::Value =
        serde_json::from_str(&saved(&part_of(mirrored_box(), SubdFaces::Merged))).expect("JSON");
    change(&mut json["features"][0]["content"]["cage"]);
    match opened(&json.to_string()) {
        Err(Refusal::BadRequest(detail)) => detail,
        Err(other) => panic!("a bad request, not {other:?}"),
        Ok(_) => panic!("the file is refused"),
    }
}

#[test]
fn a_broken_symmetry_in_a_file_is_refused() {
    // A symmetry whose anchor is no face of the cage.
    let detail = refused_symmetry(|cage| cage["symmetries"][0]["component"] = 9999.into());
    assert!(detail.contains("Symmetry"), "{detail}");
    // A plane whose axes are no unit vectors at a right angle.
    let detail =
        refused_symmetry(|cage| cage["symmetries"][0]["kind"]["planes"][0]["z"] = serde_json::json!([2.0, 0.0, 0.0]));
    assert!(detail.contains("axes"), "{detail}");
    // More planes than three.
    let detail = refused_symmetry(|cage| {
        let plane = cage["symmetries"][0]["kind"]["planes"][0].clone();
        cage["symmetries"][0]["kind"]["planes"] = serde_json::json!([plane, plane, plane, plane]);
    });
    assert!(detail.contains("symmetry") && detail.contains("Planes"), "{detail}");
    // A vertex of the domain that lies outside it is named by its element.
    let detail = refused_symmetry(|cage| {
        let vertices = cage["vertices"].as_array_mut().expect("vertices");
        let vertex = vertices
            .iter_mut()
            .find(|v| v["position"][0].as_f64().is_some_and(|x| x > 0.5))
            .expect("a vertex of the domain");
        vertex["position"][0] = (-0.7).into();
    });
    assert!(
        detail.contains("Symmetry") && detail.contains("Subd 1 / CageVertex"),
        "{detail}"
    );
    // A key the format does not know.
    let detail = refused_symmetry(|cage| cage["symmetries"][0]["kind"]["type"] = "spiral".into());
    assert!(detail.contains("not a part file"), "{detail}");
}
