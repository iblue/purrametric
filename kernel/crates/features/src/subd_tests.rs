//! Tests of the Subd feature over the part: the bodies of a cage, the names of what it creates and how they hold under
//! edits of the cage, the failures of a cage, and the feature in the copies of a mirror and a pattern.

use std::collections::BTreeSet;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometry::Frame;
use pm_naming::{Name, NameBody, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_subd::{
    Anchor, BoxParameters, Cage, CageBuilder, CageOp, Element, NoGeometry, Placement, PlaneParameters, SubdFaces,
};
use pm_topology::BodyKind;

use crate::seed_tests::{along_x, mirror, pattern};
use crate::tests::Collect;
use crate::{Feature, FeatureError, Part, Seed, State, SubdFailure, SubdFeature};

fn new_part() -> Part {
    Part::new(Arc::new(Collect::default()))
}

fn box_cage(corner: Vec3, size: f64, faces: u32) -> Cage {
    let op = CageOp::Box(BoxParameters {
        placement: Placement {
            frame: Frame::new(corner, Vec3::Z, Vec3::X).expect("an axis and a direction"),
            anchor: Anchor::Corner,
        },
        length: size,
        width: size,
        height: size,
        faces: [faces; 3],
    });
    Cage::new().apply(&op, &NoGeometry).expect("a box").cage
}

fn plane_cage(corner: Vec3, size: f64, faces: u32) -> Cage {
    let op = CageOp::Plane(PlaneParameters {
        placement: Placement {
            frame: Frame::new(corner, Vec3::Z, Vec3::X).expect("an axis and a direction"),
            anchor: Anchor::Corner,
        },
        length: size,
        width: size,
        faces: [faces; 2],
    });
    Cage::new().apply(&op, &NoGeometry).expect("a plane").cage
}

/// Inserts a Subd feature with `cage` and regenerates it; its index or the error.
fn subd(part: &mut Part, cage: Cage) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Subd);
    let at = part.insert(Feature::Subd(SubdFeature::new(name, Arc::new(cage), SubdFaces::Merged)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// Replaces the cage of the Subd feature at `at` and regenerates.
fn edit(part: &mut Part, at: usize, cage: Cage) -> Result<(), FeatureError> {
    let Feature::Subd(feature) = part.features()[at].clone() else {
        panic!("a Subd feature");
    };
    part.replace(at, Feature::Subd(feature.with_cage(Arc::new(cage))));
    part.regenerate(at).map_err(|f| f.error)
}

fn last(part: &Part) -> &State {
    part.state_after(part.features().len() - 1).expect("computed")
}

/// The names of all faces, edges and vertices of the state, each list sorted.
fn names(state: &State) -> (Vec<Name>, Vec<Name>, Vec<Name>) {
    let world = state.world();
    let sorted = |mut names: Vec<Name>| {
        names.sort();
        names
    };
    (
        sorted(world.faces().iter().map(|(_, f)| f.name().clone()).collect()),
        sorted(
            world
                .edges()
                .iter()
                .map(|(_, e)| e.name().expect("named").clone())
                .collect(),
        ),
        sorted(
            world
                .vertices()
                .iter()
                .map(|(_, v)| v.name().expect("named").clone())
                .collect(),
        ),
    )
}

fn created_role(name: &Name) -> Option<Token> {
    match name.body() {
        NameBody::Created { role, .. } => Some(*role),
        _ => None,
    }
}

#[test]
fn a_box_is_a_solid_with_every_object_named_and_the_names_of_its_cage_as_sources() {
    let mut part = new_part();
    let at = subd(&mut part, box_cage(Vec3::ZERO, 3.0, 3)).expect("regenerates");
    let state = part.state_after(at).expect("computed");
    assert_eq!(state.bodies().len(), 1);
    let world = state.world();
    let body = world.body(state.bodies()[0]);
    assert_eq!(body.kind(), BodyKind::Solid);
    let mass = body.mass_properties(LINEAR_RESOLUTION).expect("converges");
    // The limit surface of a box lies inside its cage: the volume is that of the box less what the corners lose.
    assert!(mass.volume > 0.5 * 27.0 && mass.volume < 27.0, "volume {}", mass.volume);
    let (faces, edges, vertices) = names(state);
    // 8 caps of 3 cells each (the three faces of a corner of 3 × 3 × 3 faces) and the rectangles between them.
    let roles: BTreeSet<Token> = faces.iter().filter_map(created_role).collect();
    assert_eq!(roles, BTreeSet::from([Token::Patch, Token::VertexCap]));
    assert!(!edges.is_empty() && !vertices.is_empty());
    // The body is named after the face of its cage with the smallest number.
    let feature = part.features()[at].name().clone();
    let cage = box_cage(Vec3::ZERO, 3.0, 3);
    let first = cage.face_by_number(1).expect("a first face");
    let expected = Name::created(
        feature.clone(),
        Token::Body,
        vec![cage.name_of(&feature, Element::Face(first))],
    );
    assert_eq!(body.name(), &expected);
}

#[test]
fn an_empty_cage_creates_nothing_and_does_not_fail() {
    let mut part = new_part();
    let at = subd(&mut part, Cage::new()).expect("regenerates");
    assert!(part.state_after(at).expect("computed").bodies().is_empty());
}

#[test]
fn moving_the_vertices_of_the_cage_keeps_every_name() {
    let mut part = new_part();
    let cage = box_cage(Vec3::ZERO, 3.0, 3);
    let at = subd(&mut part, cage.clone()).expect("regenerates");
    let before = names(part.state_after(at).expect("computed"));
    let mut builder = CageBuilder::new(&cage);
    for (id, vertex) in cage.vertices() {
        let p = vertex.position();
        builder.set_position(id, Vec3::new(p.x * 1.3, p.y + 0.2 * p.x, p.z * 0.8));
    }
    edit(&mut part, at, builder.finish().cage).expect("regenerates");
    assert_eq!(names(last(&part)), before);
}

#[test]
fn an_edit_far_from_a_component_keeps_the_names_of_its_objects() {
    // Two components far apart: inserting a loop into the plane leaves every name of the box as it was.
    let mut builder = CageBuilder::new(&box_cage(Vec3::ZERO, 3.0, 3));
    let plane = plane_cage(Vec3::new(10.0, 0.0, 0.0), 4.0, 2);
    let mut ids = std::collections::BTreeMap::new();
    for (id, vertex) in plane.vertices() {
        ids.insert(id, builder.add_vertex(vertex.position()));
    }
    for (_, face) in plane.faces() {
        let corners: Vec<_> = face.corners().iter().map(|c| ids[c]).collect();
        builder.add_face(&corners);
    }
    let cage = builder.finish().cage;
    // The names of the faces, edges and vertices of the body of the box, the first of the part.
    let box_names = |state: &State| {
        let world = state.world();
        let body = world.body(state.bodies()[0]);
        assert_eq!(body.kind(), BodyKind::Solid);
        let mut faces: Vec<Name> = body.faces().map(|f| f.name().clone()).collect();
        let mut edges: Vec<Name> = body.edges().filter_map(|e| e.name().cloned()).collect();
        let mut vertices: Vec<Name> = body.vertices().filter_map(|v| v.name().cloned()).collect();
        faces.sort();
        edges.sort();
        vertices.sort();
        (faces, edges, vertices)
    };
    let mut part = new_part();
    let at = subd(&mut part, cage.clone()).expect("regenerates");
    let before = box_names(part.state_after(at).expect("computed"));
    assert_eq!(part.state_after(at).expect("computed").bodies().len(), 2);
    let edge = cage
        .edges()
        .find(|(_, e)| {
            let [a, b] = e.vertices();
            cage.vertex(a).position().x > 9.0 && cage.vertex(b).position().x > 9.0
        })
        .map(|(id, _)| id)
        .expect("an edge of the plane");
    let op = CageOp::InsertLoop(pm_subd::InsertLoopParameters {
        edge,
        count: 1,
        spacing: pm_subd::LoopSpacing::Equal,
    });
    let edited = cage.apply(&op, &NoGeometry).expect("a loop").cage;
    edit(&mut part, at, edited).expect("regenerates");
    assert_eq!(box_names(last(&part)), before);
}

#[test]
fn a_cage_whose_vertices_coincide_fails_naming_the_face() {
    let mut builder = CageBuilder::new(&Cage::new());
    let a = builder.add_vertex(Vec3::ZERO);
    let b = builder.add_vertex(Vec3::new(1.0, 0.0, 0.0));
    let c = builder.add_vertex(Vec3::new(1.0, 1.0, 0.0));
    let d = builder.add_vertex(Vec3::new(0.0, 1.0, 0.0));
    builder.add_face(&[a, b, c, d]);
    builder.set_position(c, Vec3::new(1.0, 0.0, 0.0));
    let cage = builder.finish().cage;
    let mut part = new_part();
    let error = subd(&mut part, cage.clone()).expect_err("fails");
    let feature = part.features()[0].name().clone();
    let face = cage.face_by_number(1).expect("a face");
    match error {
        FeatureError::Subd(SubdFailure::Degenerate { faces }) => {
            assert_eq!(faces, vec![cage.name_of(&feature, Element::Face(face))]);
        }
        other => panic!("expected Degenerate, got {other:?}"),
    }
}

#[test]
fn a_mirror_of_the_feature_is_its_image_with_positive_volume() {
    let mut part = new_part();
    let at = subd(&mut part, box_cage(Vec3::new(2.0, 0.0, 0.0), 3.0, 3)).expect("regenerates");
    let name = part.features()[at].name().clone();
    mirror(&mut part, Seed::Features(vec![name])).expect("mirrors");
    let state = last(&part);
    assert_eq!(state.bodies().len(), 2);
    let mut volumes = Vec::new();
    for &body in state.bodies() {
        let world = state.world();
        let mass = world.body(body).mass_properties(LINEAR_RESOLUTION).expect("converges");
        volumes.push((mass.volume, mass.centroid.x));
    }
    assert!((volumes[0].0 - volumes[1].0).abs() < 1e-6 * volumes[0].0);
    assert!((volumes[0].1 + volumes[1].1).abs() < 1e-6);
}

#[test]
fn a_pattern_of_the_feature_is_a_body_per_instance_moved_by_its_motion() {
    let mut part = new_part();
    let at = subd(&mut part, box_cage(Vec3::ZERO, 3.0, 3)).expect("regenerates");
    let name = part.features()[at].name().clone();
    pattern(&mut part, along_x(10.0, 3), Seed::Features(vec![name])).expect("patterns");
    let state = last(&part);
    assert_eq!(state.bodies().len(), 3);
    let world = state.world();
    let mut centres: Vec<f64> = state
        .bodies()
        .iter()
        .map(|&b| {
            world
                .body(b)
                .mass_properties(LINEAR_RESOLUTION)
                .expect("converges")
                .centroid
                .x
        })
        .collect();
    centres.sort_by(f64::total_cmp);
    assert!((centres[1] - centres[0] - 10.0).abs() < 1e-6);
    assert!((centres[2] - centres[1] - 10.0).abs() < 1e-6);
}
