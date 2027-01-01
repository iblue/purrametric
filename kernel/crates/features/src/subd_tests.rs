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

pub(crate) fn new_part() -> Part {
    Part::new(Arc::new(Collect::default()))
}

pub(crate) fn box_cage(corner: Vec3, size: f64, faces: u32) -> Cage {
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
pub(crate) fn subd(part: &mut Part, cage: Cage) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Subd);
    let at = part.insert(Feature::Subd(SubdFeature::new(name, Arc::new(cage), SubdFaces::Merged)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// Replaces the cage of the Subd feature at `at` and regenerates.
pub(crate) fn edit(part: &mut Part, at: usize, cage: Cage) -> Result<(), FeatureError> {
    let Feature::Subd(feature) = part.features()[at].clone() else {
        panic!("a Subd feature");
    };
    part.replace(at, Feature::Subd(feature.with_cage(Arc::new(cage))));
    part.regenerate(at).map_err(|f| f.error)
}

pub(crate) fn last(part: &Part) -> &State {
    part.state_after(part.features().len() - 1).expect("computed")
}

/// The names of all faces, edges and vertices of the state, each list sorted.
pub(crate) fn names(state: &State) -> (Vec<Name>, Vec<Name>, Vec<Name>) {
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

/// A box of 2 × 2 × 2 faces centred on the origin, made symmetric at the plane x = 0 (the half with x ≥ 0 is kept).
fn half_box_cage() -> (Cage, Cage) {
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
    let half = whole.apply(&mirror, &NoGeometry).expect("symmetric").cage;
    (whole, half)
}

#[test]
fn a_symmetric_cage_is_converted_whole_and_the_faces_of_its_images_are_named_as_copies_of_their_sources() {
    let (whole, half) = half_box_cage();
    assert!(half.face_count() < whole.face_count());
    let mut part = new_part();
    let at = subd(&mut part, half.clone()).expect("regenerates");
    let state = part.state_after(at).expect("computed");
    assert_eq!(state.bodies().len(), 1);
    let volume = |state: &State| {
        let body = state.world().body(state.bodies()[0]);
        body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume
    };
    // The surface of the half and its image is the surface of the whole cage (same limit surface of the same shape).
    let mut plain = new_part();
    let plain_at = subd(&mut plain, whole).expect("regenerates");
    let expected = volume(plain.state_after(plain_at).expect("computed"));
    assert!(
        (volume(state) - expected).abs() < 1e-6 * expected,
        "{} against {expected}",
        volume(state)
    );
    // The faces of the images are named by copy of their sources with the instance of the group element.
    let (faces, _, _) = names(state);
    let copies = faces
        .iter()
        .filter(|name| {
            matches!(name.body(), NameBody::Created { sources, .. }
            if sources.iter().any(|source| matches!(source.body(), NameBody::Created { role: Token::Copy, .. })))
        })
        .count();
    assert!(copies > 0, "some face lies on an image");
    // A cage that is not symmetric has no copy in its names.
    assert!(copies < faces.len());
}

#[test]
fn a_symmetric_feature_moved_by_a_motion_is_the_whole_shape_moved_and_keeps_its_names() {
    use pm_numerics::Transform;
    let (_, half) = half_box_cage();
    let feature = SubdFeature::new(
        Name::numbered(None, Token::Subd, 1),
        Arc::new(half.clone()),
        SubdFaces::Merged,
    );
    let mut moved = feature.clone();
    moved.moved(&Transform::from_translation(Vec3::new(10.0, 0.0, 0.0)));
    assert_eq!(moved.cage().check(), Ok(()));
    let before = half.expansion().expect("expands");
    let after = moved.cage().expansion().expect("expands");
    assert_eq!(before.cage().face_count(), after.cage().face_count());
    let shift = |cage: &Cage| cage.positions().iter().map(|p| p.x).fold(f64::MIN, f64::max);
    assert!((shift(after.cage()) - shift(before.cage()) - 10.0).abs() < 1e-9);
}

#[test]
fn one_native_face_retains_the_control_cage_and_resolves_all_its_trimmed_charts() {
    use crate::{FeaturesReference, Need, ReferenceError};
    use pm_geometry::{Surface, SurfaceEval};
    use pm_naming::Reference;
    use pm_numerics::Transform;

    let mut part = new_part();
    let cage = box_cage(Vec3::ZERO, 3.0, 3);
    subd(&mut part, cage.clone()).unwrap();
    let state = last(&part);
    let id = state.bodies()[0];
    let body = state.world().body(id);
    let regions: Vec<_> = body.model_faces().collect();
    assert_eq!(regions.len(), 1);
    let region = &regions[0];
    assert_eq!(region.boundary().count(), 0);
    let charts: Vec<_> = region.charts().collect();
    assert_eq!(charts.len(), body.faces().count());
    assert!(charts.len() > 1);
    let Surface::Subd(first) = charts[0].surface() else {
        panic!("native SubD")
    };
    let source = first.surface();
    assert_eq!(source.patches.len(), charts.len());
    assert_eq!(source.positions, cage.positions());
    assert_eq!(source.cage.face_numbers.len(), cage.face_count());
    assert_eq!(source.cage.corners.len(), cage.face_count() * 4);
    assert!(source.cage.tags.is_empty());
    assert!(source.cage.fixed.iter().all(|&fixed| !fixed));
    for chart in &charts {
        let Surface::Subd(local) = chart.surface() else {
            panic!("all domains are native")
        };
        assert!(Arc::ptr_eq(source, local.surface()));
        let uv = local.net().knot_range().center();
        let patch = &source.patches[local.index()];
        assert_eq!(chart.surface().eval(uv.x, uv.y), patch.surface.eval(uv.x, uv.y));
        assert_eq!(
            chart.surface().derivatives(uv.x, uv.y, 2),
            patch.surface.derivatives(uv.x, uv.y, 2)
        );
    }
    let pick = Reference::new(state, region.name()).unwrap();
    assert_eq!(pick.name().subd_seed(), Some(charts[0].name()));
    assert_eq!(pick.resolve(state, Need::Many).unwrap().hits.len(), charts.len());
    assert!(matches!(
        pick.resolve(state, Need::One),
        Err(ReferenceError::NotSingle(_))
    ));
    let legacy = Reference::new(state, charts[0].name().clone()).unwrap();
    assert_eq!(legacy.resolve(state, Need::One).unwrap().hits.len(), 1);

    let mut moved = state.world().clone();
    let copy = moved.copy_body(id);
    let t = Transform::from_reflection(Vec3::ZERO, Vec3::X);
    moved.transform_body(copy, &t).unwrap();
    let images: Vec<_> = moved.body(copy).model_faces().collect();
    assert_eq!(images.len(), 1);
    assert_eq!(images[0].charts().count(), charts.len());
    for chart in images[0].charts() {
        let Surface::Subd(local) = chart.surface() else {
            panic!("a reflection retains the Surface")
        };
        assert!(Arc::ptr_eq(source, local.surface()));
        let uv = local.net().knot_range().center();
        let original = source.chart(local.index()).eval(uv.x, uv.y);
        assert!(
            chart
                .surface()
                .eval(uv.x, uv.y)
                .coincides(t.apply_point(original), LINEAR_RESOLUTION)
        );
        assert_eq!(local.placement(), t);
        assert!(!local.continues(first));
    }
}

#[test]
fn per_polygon_partition_keeps_the_cage_boundaries_through_the_caps() {
    let mut part = new_part();
    let name = part.new_feature_name(Token::Subd);
    let cage = box_cage(Vec3::ZERO, 1.0, 1);
    let at = part.insert(Feature::Subd(SubdFeature::new(
        name,
        Arc::new(cage),
        SubdFaces::PerCageFace,
    )));
    part.regenerate(at).unwrap();
    let state = last(&part);
    let body = state.world().body(state.bodies()[0]);
    let regions: Vec<_> = body.model_faces().collect();
    assert_eq!(regions.len(), 6);
    for region in regions {
        assert_eq!(region.charts().count(), 4);
        assert_eq!(region.boundary().count(), 8);
        let loops = region.loops();
        assert_eq!(loops.len(), 1);
        assert_eq!(loops[0].len(), 8);
        for pair in loops[0].windows(2) {
            assert_eq!(pair[0].end_vertex().unwrap().id(), pair[1].start_vertex().unwrap().id());
        }
    }
}

#[test]
fn real_creases_bound_the_model_faces_and_remain_in_the_native_cage() {
    let cage = box_cage(Vec3::ZERO, 1.0, 1);
    let edges = cage.edges().map(|(id, _)| id).collect();
    let op = CageOp::Crease(pm_subd::CreaseParameters {
        edges,
        vertices: Vec::new(),
    });
    let mut part = new_part();
    subd(&mut part, cage.apply(&op, &NoGeometry).unwrap().cage).unwrap();
    let state = last(&part);
    let body = state.world().body(state.bodies()[0]);
    assert_eq!(body.model_faces().count(), 6);
    for region in body.model_faces() {
        assert!(region.boundary().all(|lane| !lane.edge().is_smooth()));
        let chart = region.charts().next().unwrap();
        let pm_geometry::Surface::Subd(local) = chart.surface() else {
            panic!("native SubD")
        };
        assert_eq!(local.surface().cage.tags.len(), 12);
    }
}

#[test]
fn a_pick_on_the_far_side_of_a_closed_face_finds_the_trimmed_domain_there() {
    use pm_analysis::Element as Measured;
    use pm_geometry::SurfaceEval;

    let mut part = new_part();
    subd(&mut part, box_cage(Vec3::ZERO, 3.0, 3)).unwrap();
    let state = last(&part);
    let mut world = state.world().clone();
    let body = state.bodies()[0];
    let region = world.body(body).model_faces().next().unwrap();
    let mut charts = region.charts();
    let first = charts.next().unwrap();
    let last = charts.last().unwrap();
    let uv = last.surface().spline_net().unwrap().knot_range().center();
    let p = last.surface().eval(uv.x, uv.y);
    let (near, _) = region.curvature_near(p).unwrap();
    assert!(near.coincides(p, LINEAR_RESOLUTION));
    let picked = Measured::Face(first.id());
    let probe = Measured::Vertex(world.add_vertex(p, None, None));
    for (a, b) in [(picked, probe), (probe, picked)] {
        let d = world.measure_pair(a, b).distance;
        assert!(d.is_certified());
        assert!(d.distance < LINEAR_RESOLUTION);
        assert!(d.feet.iter().all(|foot| foot.coincides(p, LINEAR_RESOLUTION)));
    }
}
