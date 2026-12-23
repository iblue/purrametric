//! Tests of the mirror feature on the block of the part tests: the image as a body of its own and united with its
//! original, in a base plane, a face and a construction plane, the names of an image, features on an image, and the
//! failures of the parameters.

use std::cell::Cell;
use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_analysis::{MeshQuality, Tessellation};
use pm_geometry::{Curve, CurveEval, Line, Plane};
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec3};
use pm_operations::prelude::*;
use pm_operations::{ProfileLoop, ProfileSegment};
use pm_topology::{BodyKind, Direction, Facing};

use crate::held_references::HoldsReferences;
use crate::prelude::*;
use crate::regeneration::Regeneration;
use crate::tests::{
    block, body_reference, circle, convert, extrude_into, face_reference, rectangle, sketch_on, solved_sketch,
};
use crate::{
    BasePlane, CopyOf, EndCondition, EndObject, ExtrudeExtent, Feature, FeatureError, FilletFeature, FilletSet,
    Located, MirrorFeature, Need, ParameterError, Part, PlaneChoice, PlaneDefinition, PlaneFeature, ReferenceError,
    State, ToolOperation,
};
use crate::{OperationKind, Seed};

/// Inserts a mirror of `bodies` in `plane` at the marker and regenerates it; returns its index.
fn mirror(part: &mut Part, plane: PlaneChoice, bodies: Vec<Reference>, merge: bool) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Mirror);
    let at = part.insert(Feature::Mirror(MirrorFeature::new(
        name,
        plane,
        if merge {
            Seed::merged(bodies)
        } else {
            Seed::bodies(bodies)
        },
        false,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The volume and the centroid of every body of the state, in the order of its bodies.
fn solids(state: &State) -> Vec<(f64, Vec3)> {
    state
        .bodies()
        .iter()
        .map(|&b| {
            let mass = state
                .world()
                .body(b)
                .mass_properties(LINEAR_RESOLUTION)
                .expect("converges");
            (mass.volume, mass.centroid)
        })
        .collect()
}

/// Asserts a volume and a centroid within the target of the mass properties.
fn assert_solid(got: (f64, Vec3), volume: f64, centroid: Vec3) {
    assert!(
        (got.0 - volume).abs() < 1e-6 * volume,
        "the volume {} for {volume}",
        got.0
    );
    assert!(got.1.dist(centroid) < 1e-6, "the centroid {:?} for {centroid:?}", got.1);
}

#[test]
fn a_block_mirrored_in_a_base_plane_is_a_second_body_named_after_it() {
    // The block 20 × 10 × 5 in the corner of the axes, mirrored in Right (x = 0): its image lies at x from −20 to 0.
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let at = mirror(&mut block.part, PlaneChoice::Base(BasePlane::Right), vec![body], false).expect("mirrors");
    let state = block.part.state_after(at).expect("computed");
    let world = state.world();
    let solids = solids(state);
    assert_eq!(solids.len(), 2);
    assert_solid(solids[0], 1000.0, Vec3::new(10.0, 5.0, 2.5));
    assert_solid(solids[1], 1000.0, Vec3::new(-10.0, 5.0, 2.5));
    assert_eq!(
        (world.faces().live(), world.edges().live(), world.vertices().live()),
        (12, 24, 16)
    );
    let feature = Name::numbered(None, Token::Mirror, 1);
    let (original, image) = (world.body(state.bodies()[0]), world.body(state.bodies()[1]));
    assert_eq!(
        image.name(),
        &Name::created(feature.clone(), Token::Copy, vec![original.name().clone()])
    );
    // Every face of the image is the copy of a face of the original, every edge lies between two such copies.
    let mut expected: Vec<Name> = original
        .faces()
        .map(|f| Name::created(feature.clone(), Token::Copy, vec![f.name().clone()]))
        .collect();
    expected.sort();
    let mut faces: Vec<Name> = image.faces().map(|f| f.name().clone()).collect();
    faces.sort();
    assert_eq!(faces, expected);
    for edge in image.edges() {
        let name = edge.name().expect("named");
        let between: Vec<Name> = edge.faces().map(|f| f.name().clone()).collect();
        assert_eq!(name, &Name::edge(between), "{}", name.to_text());
    }
    for vertex in image.vertices() {
        assert!(matches!(
            vertex.name().expect("named").body(),
            NameBody::Vertex { around } if around.iter().all(|n| faces.contains(n))
        ));
    }
}

#[test]
fn the_mirror_image_of_a_state_is_the_image_the_mirror_feature_makes_named_under_its_copy() {
    // The general case, the feature, against the image of the whole state: the same solid at x from −20 to 0.
    let mut block = block();
    let state = block.part.current().clone();
    let body = body_reference(&block.part, 1);
    let at = mirror(&mut block.part, PlaneChoice::Base(BasePlane::Right), vec![body], false).expect("mirrors");
    let by_feature = solids(block.part.state_after(at).expect("computed"))[1];
    let copy = CopyOf {
        owner: Name::numbered(None, Token::MirroredDefinition, 1),
        instance: None,
    };
    let image = state.mirror_image(&copy).expect("a block has an image");
    let mirrored = solids(&image);
    assert_eq!(mirrored.len(), 1);
    assert_solid(mirrored[0], by_feature.0, by_feature.1);
    // Every object is the copy of its original, found by that name; nothing else of the state is there.
    let world = image.world();
    let original = state.world().body(state.bodies()[0]);
    let copied = world.body(image.bodies()[0]);
    assert_eq!(copied.name(), &copy.copied(original.name()));
    assert_eq!(world.faces().live(), 6);
    for face in original.faces() {
        let name = copy.copied(face.name());
        assert!(
            matches!(image.locate(&name), Some(Located::Face(_))),
            "{}",
            name.to_text()
        );
    }
    for edge in original.edges() {
        let name = copy.copied(edge.name().expect("named"));
        assert!(
            matches!(image.locate(&name), Some(Located::Edge(_))),
            "{}",
            name.to_text()
        );
    }
    for vertex in original.vertices() {
        let name = copy.copied(vertex.name().expect("named"));
        assert!(
            matches!(image.locate(&name), Some(Located::Vertex(_))),
            "{}",
            name.to_text()
        );
    }
    assert_eq!(image.sketches().count(), 0);
    assert!(image.locate(original.faces().next().expect("faces").name()).is_none());
}

#[test]
fn a_block_united_with_its_image_is_one_block_twice_as_long() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let at = mirror(
        &mut block.part,
        PlaneChoice::Base(BasePlane::Right),
        vec![body.clone()],
        true,
    )
    .expect("mirrors");
    let state = block.part.state_after(at).expect("computed");
    let world = state.world();
    let solids = solids(state);
    assert_eq!(solids.len(), 1);
    assert_solid(solids[0], 2000.0, Vec3::new(0.0, 5.0, 2.5));
    assert_eq!(
        world.body(state.bodies()[0]).name(),
        body.name(),
        "the body keeps its name"
    );
    // The faces across the mirror plane lie on one plane each and merged; the two in the plane are gone.
    assert_eq!(
        (world.faces().live(), world.edges().live(), world.vertices().live()),
        (6, 12, 8)
    );
    let feature = Name::numbered(None, Token::Mirror, 1);
    let merged = world
        .faces()
        .iter()
        .filter(|(_, f)| matches!(f.name().body(), NameBody::Merged { .. }))
        .count();
    assert_eq!(merged, 4, "the top, the bottom, the front and the back");
    let copies = world
        .faces()
        .iter()
        .filter(|(_, f)| matches!(f.name().body(), NameBody::Created { creator, role: Token::Copy, .. } if *creator == feature))
        .count();
    assert_eq!(copies, 1, "the far end of the image");
}

#[test]
fn a_mirror_in_a_face_of_the_body_grows_the_body_beyond_it() {
    // The side of the block along its line at x = 20 (the second line of the rectangle): the united body reaches to
    // x = 40.
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let state = block.part.state_after(1).expect("computed");
    let side = state
        .world()
        .faces()
        .iter()
        .find(|&(id, _)| {
            let centre = state.world().face(id).bounding_box(&Transform::IDENTITY).center();
            (centre.x - 20.0).abs() < 1e-9
        })
        .map(|(_, f)| f.name().clone())
        .expect("the side at x = 20");
    let plane = PlaneChoice::On(Reference::new(state, side).expect("the face exists"));
    let at = mirror(&mut block.part, plane, vec![body], true).expect("mirrors");
    let solids = solids(block.part.state_after(at).expect("computed"));
    assert_eq!(solids.len(), 1);
    assert_solid(solids[0], 2000.0, Vec3::new(20.0, 5.0, 2.5));
}

/// The faces of the state whose names are copies made by `feature` of a face with the role `role`.
fn copies_of_role(state: &State, feature: &Name, role: Token) -> Vec<Name> {
    state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .filter(|name| match name.body() {
            NameBody::Created {
                creator,
                role: Token::Copy,
                sources,
            } => {
                creator == feature
                    && matches!(sources[0].stem().body(), NameBody::Created { role: r, .. } if *r == role)
            }
            _ => false,
        })
        .collect()
}

/// The reference to the edge of the state after `at` between the faces named `a` and `b`.
fn edge_between(part: &Part, at: usize, a: &Name, b: &Name) -> Reference {
    let state = part.state_after(at).expect("computed");
    let name = state
        .world()
        .edges()
        .iter()
        .find(|&(id, _)| {
            let faces: Vec<&Name> = state.world().edge(id).faces().map(|f| f.name()).collect();
            faces.contains(&a) && faces.contains(&b)
        })
        .map(|(_, e)| e.name().expect("named").clone())
        .expect("an edge between the two faces");
    Reference::new(state, name).expect("the edge exists")
}

#[test]
fn a_mirror_in_a_construction_plane_lies_as_far_behind_it_as_the_body_before_it() {
    // A plane 30 beyond Right: the block from x = 0 to 20 has its image from x = 40 to 60.
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let name = block.part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Right),
        distance: 30.0,
        reverse: false,
    };
    let plane = block
        .part
        .insert(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)));
    block.part.regenerate(plane).expect("the plane regenerates");
    let on = PlaneChoice::On(Reference::new(block.part.current(), name).expect("the plane exists"));
    let at = mirror(&mut block.part, on, vec![body], false).expect("mirrors");
    let solids = solids(block.part.state_after(at).expect("computed"));
    assert_solid(solids[1], 1000.0, Vec3::new(50.0, 5.0, 2.5));
    // The general case against the special one: the plane at the distance 0 is Right itself.
    let mut same = self::block();
    let body = body_reference(&same.part, 1);
    let name = same.part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Right),
        distance: 0.0,
        reverse: false,
    };
    let plane = same
        .part
        .insert(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)));
    same.part.regenerate(plane).expect("the plane regenerates");
    let on = PlaneChoice::On(Reference::new(same.part.current(), name).expect("the plane exists"));
    let at = mirror(&mut same.part, on, vec![body], false).expect("mirrors");
    let solids = self::solids(same.part.state_after(at).expect("computed"));
    assert_solid(solids[1], 1000.0, Vec3::new(-10.0, 5.0, 2.5));
}

#[test]
fn a_body_with_curved_faces_is_mirrored_with_them() {
    // The block with a pocket of radius 2 at (5, 5) from its top, 2 deep, mirrored in Front (y = 0): the image has the
    // pocket at (5, −5), and its wall is a cylinder in a left-handed frame that still passes the full check.
    let mut block = block();
    let top = face_reference(&block.part, 1, Token::End);
    let sketch = sketch_on(&mut block.part, PlaneChoice::On(top), &circle(5.0, 5.0, 2.0));
    let scope = vec![body_reference(&block.part, 1)];
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(2.0));
    let pocket = extrude_into(&mut block.part, sketch, &[0], blind, true, ToolOperation::Remove(scope))
        .expect("the pocket is cut");
    let body = body_reference(&block.part, pocket);
    let at = mirror(&mut block.part, PlaneChoice::Base(BasePlane::Front), vec![body], false).expect("mirrors");
    let state = block.part.state_after(at).expect("computed");
    let solids = solids(state);
    let volume = 1000.0 - 8.0 * PI;
    // The pocket takes 8π at the height 4 from the middle of the block at 2.5.
    let z = (1000.0 * 2.5 - 8.0 * PI * 4.0) / volume;
    let x = (1000.0 * 10.0 - 8.0 * PI * 5.0) / volume;
    assert_solid(solids[0], volume, Vec3::new(x, 5.0, z));
    assert_solid(solids[1], volume, Vec3::new(x, -5.0, z));
    let image = state.world().body(state.bodies()[1]);
    let walls: Vec<_> = image
        .faces()
        .filter_map(|f| match f.surface() {
            pm_geometry::Surface::Cylinder(c) => Some((c.frame().is_mirrored(), f.facing())),
            _ => None,
        })
        .collect();
    assert_eq!(
        walls,
        vec![(true, Facing::Outward)],
        "the wall of the pocket, seen from the other side of its surface"
    );
}

#[test]
fn the_meshes_of_an_image_enclose_it_with_their_normals_out_of_the_material() {
    // The block with the pocket and its image in Front, tessellated: the triangles of every face run counterclockwise
    // seen from outside, also on the faces of the image, which face the other side of their surfaces, so the meshes
    // of each body enclose its volume, and the normal at every corner points to the side its triangles face.
    let mut block = block();
    let top = face_reference(&block.part, 1, Token::End);
    let sketch = sketch_on(&mut block.part, PlaneChoice::On(top), &circle(5.0, 5.0, 2.0));
    let scope = vec![body_reference(&block.part, 1)];
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(2.0));
    let pocket = extrude_into(&mut block.part, sketch, &[0], blind, true, ToolOperation::Remove(scope))
        .expect("the pocket is cut");
    let body = body_reference(&block.part, pocket);
    let at = mirror(&mut block.part, PlaneChoice::Base(BasePlane::Front), vec![body], false).expect("mirrors");
    let state = block.part.state_after(at).expect("computed");
    let world = state.world();
    let chord = 0.002;
    let tessellation = Tessellation::new(world, MeshQuality::new(chord, 0.1));
    for &body in state.bodies() {
        let (mut enclosed, mut area) = (0.0, 0.0);
        for face in world.body(body).faces() {
            let mesh = tessellation.face(face.id()).expect("a mesh per face");
            assert!(mesh.complete);
            for t in mesh.triangles.chunks(3) {
                let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
                let twice = (b - a).cross(c - a);
                enclosed += a.dot(b.cross(c)) / 6.0;
                area += twice.length() / 2.0;
                for i in t {
                    assert!(
                        mesh.normals[*i as usize].dot(twice) > 0.0,
                        "a normal of {:?} against its triangle",
                        face.id()
                    );
                }
            }
        }
        let volume = 1000.0 - 8.0 * PI;
        assert!(
            (enclosed - volume).abs() < area * chord,
            "the meshes of {body:?} enclose {enclosed}"
        );
    }
}

#[test]
fn an_image_takes_features_like_any_body() {
    // The image of the block in Right: an edge of it rounded, a pocket cut into its top from a sketch on that face.
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let at = mirror(&mut block.part, PlaneChoice::Base(BasePlane::Right), vec![body], false).expect("mirrors");
    let feature = block.part.features()[at].name().clone();
    let state = block.part.state_after(at).expect("computed").clone();
    let [top] = &copies_of_role(&state, &feature, Token::End)[..] else {
        panic!("the image has one top");
    };
    let sides = copies_of_role(&state, &feature, Token::Side);
    assert_eq!(sides.len(), 4);
    let side = sides
        .iter()
        .find(|side| {
            state.world().edges().iter().any(|(id, _)| {
                let faces: Vec<&Name> = state.world().edge(id).faces().map(|f| f.name()).collect();
                faces.contains(side) && faces.contains(&top)
            })
        })
        .expect("a side at the top");
    let edge = edge_between(&block.part, at, top, side);
    let name = block.part.new_feature_name(Token::Fillet);
    let sets = vec![FilletSet {
        targets: vec![edge],
        size: 2.0,
        controls: Vec::new(),
    }];
    let fillet = block.part.insert(Feature::Fillet(FilletFeature::new(name, sets, true)));
    block.part.regenerate(fillet).expect("the edge of the image is rounded");
    let length = {
        let world = state.world();
        let (id, _) = world
            .edges()
            .iter()
            .find(|&(id, _)| {
                let faces: Vec<&Name> = world.edge(id).faces().map(|f| f.name()).collect();
                faces.contains(&side) && faces.contains(&top)
            })
            .expect("the edge");
        world.edge(id).t1() - world.edge(id).t0()
    };
    let spandrel = (1.0 - PI / 4.0) * 4.0;
    let rounded = solids(block.part.state_after(fillet).expect("computed"));
    assert!(
        (rounded[1].0 - (1000.0 - spandrel * length)).abs() < 1e-6 * 1000.0,
        "{rounded:?}"
    );
    assert!((rounded[0].0 - 1000.0).abs() < 1e-6 * 1000.0, "the original stays");

    // A sketch on the top of the image lies in its plane, and a pocket from it goes into the image.
    let on = PlaneChoice::On(Reference::new(block.part.current(), top.clone()).expect("the top exists"));
    let sketch = sketch_on(&mut block.part, on, &circle(-10.0, 5.0, 2.0));
    let image = {
        let state = block.part.current();
        let body = state.bodies()[1];
        Reference::new(state, state.world().body(body).name().clone()).expect("the image exists")
    };
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(2.0));
    let pocket = extrude_into(
        &mut block.part,
        sketch,
        &[0],
        blind,
        true,
        ToolOperation::Remove(vec![image]),
    )
    .expect("the pocket is cut into the image");
    let cut = solids(block.part.state_after(pocket).expect("computed"));
    assert!((cut[1].0 - (rounded[1].0 - 8.0 * PI)).abs() < 1e-6 * 1000.0, "{cut:?}");
}

#[test]
fn an_image_offers_its_faces_to_sketches_and_to_the_ends_of_extrusions() {
    // The block with the pocket of radius 2 at (5, 5), mirrored in Right: the image has its pocket at (−5, 5).
    let mut block = block();
    let top = face_reference(&block.part, 1, Token::End);
    let sketch = sketch_on(&mut block.part, PlaneChoice::On(top), &circle(5.0, 5.0, 2.0));
    let scope = vec![body_reference(&block.part, 1)];
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(2.0));
    let pocket = extrude_into(&mut block.part, sketch, &[0], blind, true, ToolOperation::Remove(scope))
        .expect("the pocket is cut");
    let body = body_reference(&block.part, pocket);
    let at = mirror(&mut block.part, PlaneChoice::Base(BasePlane::Right), vec![body], false).expect("mirrors");
    let feature = block.part.features()[at].name().clone();
    let state = block.part.state_after(at).expect("computed").clone();
    // The copies of the ends of both extrusions: the top of the block at z = 5 and the floor of the pocket at z = 3.
    let ends = copies_of_role(&state, &feature, Token::End);
    assert_eq!(ends.len(), 2);
    let top = ends
        .into_iter()
        .map(|name| Reference::new(&state, name).expect("the face exists"))
        .find(|reference| {
            let found = reference.resolve(&state, Need::One).expect("resolves");
            let [Located::Face(face)] = found.hits[..] else {
                panic!("one face, got {:?}", found.hits);
            };
            let centre = state.world().face(face).bounding_box(&Transform::IDENTITY).center();
            (centre.z - 5.0).abs() < 1e-9
        })
        .expect("the top of the image");

    // Its top converted into a sketch on it: the four sides and the rim of the pocket, a circle seen from the other
    // side of its plane, bound the region of the top, which extrudes by 2 into a plate with a hole.
    let converted = sketch_on(
        &mut block.part,
        PlaneChoice::On(top.clone()),
        &[convert(vec![top.clone()], false)],
    );
    let sketch = solved_sketch(&block.part, converted);
    assert_eq!(sketch.entities().count(), 5, "four lines and a circle");
    let plate = extrude_into(
        &mut block.part,
        converted,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(2.0)),
        false,
        ToolOperation::NewBody,
    )
    .expect("the outline of the top extrudes");
    let state = block.part.state_after(plate).expect("computed");
    let solids = solids(state);
    assert_solid(
        *solids.last().expect("the plate"),
        (200.0 - 4.0 * PI) * 2.0,
        Vec3::new((200.0 * -10.0 - 4.0 * PI * -5.0) / (200.0 - 4.0 * PI), 5.0, 6.0),
    );

    // A rectangle on Top beside the image, extruded up to the plane of the top of the image: 5 high.
    let beside = sketch_on(
        &mut block.part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(-30.0, 0.0, 5.0, 10.0),
    );
    let up_to = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Face(PlaneChoice::On(top))));
    let post = extrude_into(&mut block.part, beside, &[0], up_to, false, ToolOperation::NewBody)
        .expect("the extrusion ends at the plane of the top of the image");
    let solids = self::solids(block.part.state_after(post).expect("computed"));
    assert_solid(*solids.last().expect("the post"), 250.0, Vec3::new(-27.5, 5.0, 2.5));
}

#[test]
fn the_united_body_takes_a_round_across_the_mirror_plane() {
    // The block united with its image in Right is 40 long; its long top edge at the front, merged from the edge of
    // the block and that of its image, is rounded as one edge.
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let at = mirror(&mut block.part, PlaneChoice::Base(BasePlane::Right), vec![body], true).expect("mirrors");
    let state = block.part.state_after(at).expect("computed").clone();
    let world = state.world();
    let (edge, _) = world
        .edges()
        .iter()
        .find(|&(id, _)| {
            let e = world.edge(id);
            let (a, b) = (e.curve().eval(e.t0()), e.curve().eval(e.t1()));
            (a.x - b.x).abs() > 39.0 && a.y.abs() < 1e-9 && (a.z - 5.0).abs() < 1e-9
        })
        .expect("the long edge at the top of the front");
    let reference = Reference::new(&state, world.edge(edge).name().expect("named").clone()).expect("exists");
    let name = block.part.new_feature_name(Token::Fillet);
    let sets = vec![FilletSet {
        targets: vec![reference],
        size: 2.0,
        controls: Vec::new(),
    }];
    let fillet = block.part.insert(Feature::Fillet(FilletFeature::new(name, sets, true)));
    block.part.regenerate(fillet).expect("the merged edge is rounded");
    let rounded = solids(block.part.state_after(fillet).expect("computed"));
    let spandrel = (1.0 - PI / 4.0) * 4.0;
    assert_eq!(rounded.len(), 1);
    assert!(
        (rounded[0].0 - (2000.0 - spandrel * 40.0)).abs() < 1e-6 * 2000.0,
        "{rounded:?}"
    );
}

#[test]
fn the_names_of_an_image_do_not_depend_on_dimensions_or_on_regenerating() {
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let at = mirror(&mut block.part, PlaneChoice::Base(BasePlane::Right), vec![body], false).expect("mirrors");
    let names = |part: &Part| -> Vec<Name> {
        let state = part.state_after(at).expect("computed");
        let world = state.world();
        let mut names: Vec<Name> = world.faces().iter().map(|(_, f)| f.name().clone()).collect();
        names.extend(world.edges().iter().map(|(_, e)| e.name().expect("named").clone()));
        names.extend(world.vertices().iter().map(|(_, v)| v.name().expect("named").clone()));
        names.extend(state.bodies().iter().map(|&b| world.body(b).name().clone()));
        names.sort();
        names
    };
    let before = names(&block.part);
    let top = {
        let state = block.part.state_after(at).expect("computed");
        let feature = block.part.features()[at].name().clone();
        Reference::new(state, copies_of_role(state, &feature, Token::End)[0].clone()).expect("the top exists")
    };
    // The block twice as high: every name stays, and the reference to the top of the image finds it at its new height.
    let region = crate::tests::region_reference(&block.part, 0, 0);
    let extrude = block.part.features()[1].name().clone();
    block
        .part
        .replace(1, crate::tests::extrude(extrude, vec![region], 10.0));
    block.part.regenerate(1).expect("regenerates");
    assert_eq!(names(&block.part), before);
    let state = block.part.state_after(at).expect("computed");
    let found = top.resolve(state, Need::One).expect("resolves");
    let [Located::Face(face)] = found.hits[..] else {
        panic!("one face, got {:?}", found.hits);
    };
    let centre = state.world().face(face).bounding_box(&Transform::IDENTITY).center();
    assert!(centre.dist(Vec3::new(-10.0, 5.0, 10.0)) < 1e-9, "{centre:?}");
}

#[test]
fn two_bodies_are_mirrored_at_once_and_an_image_is_mirrored_again() {
    let (mut part, names) = crate::tests::boxes(&[(0.0, 0.0, 10.0, 10.0), (20.0, 0.0, 10.0, 10.0)]);
    let state = part.current().clone();
    let bodies: Vec<Reference> = names
        .iter()
        .map(|n| Reference::new(&state, n.clone()).expect("the body exists"))
        .collect();
    let at = mirror(&mut part, PlaneChoice::Base(BasePlane::Front), bodies, false).expect("mirrors");
    let state = part.state_after(at).expect("computed").clone();
    let solids = solids(&state);
    assert_eq!(solids.len(), 4);
    assert_solid(solids[2], 500.0, Vec3::new(5.0, -5.0, 2.5));
    assert_solid(solids[3], 500.0, Vec3::new(25.0, -5.0, 2.5));
    // The image of the first box mirrored again, in Right: a copy of a copy, right-handed once more.
    let image = state.world().body(state.bodies()[2]).name().clone();
    let again = mirror(
        &mut part,
        PlaneChoice::Base(BasePlane::Right),
        vec![Reference::new(&state, image.clone()).expect("the image exists")],
        false,
    )
    .expect("mirrors again");
    let state = part.state_after(again).expect("computed");
    let last = state.world().body(*state.bodies().last().expect("bodies"));
    assert_eq!(
        last.name(),
        &Name::created(part.features()[again].name().clone(), Token::Copy, vec![image])
    );
    assert_solid(self::solids(state)[4], 500.0, Vec3::new(-5.0, -5.0, 2.5));
    // Twice mirrored, every plane faces as in the original again: outward but for the bottom, which the extrusion
    // builds seen from inside.
    let inward = |body: pm_topology::BodyId| {
        state
            .world()
            .body(body)
            .faces()
            .filter(|f| f.facing() == Facing::Inward)
            .count()
    };
    assert_eq!(inward(state.bodies()[0]), 1);
    assert_eq!(
        inward(state.bodies()[2]),
        5,
        "once mirrored, every face is seen from the other side"
    );
    assert_eq!(inward(last.id()), 1);
}

#[test]
fn a_body_through_the_mirror_plane_unites_with_its_image_where_they_overlap() {
    // The block from x = 0 to 20 mirrored in a plane at x = 15: the image from x = 10 to 30 overlaps it by half, and
    // the union is 30 long. Mirrored in the plane through its middle, the image is the block itself.
    for (distance, length) in [(15.0, 30.0), (10.0, 20.0)] {
        let mut block = block();
        let body = body_reference(&block.part, 1);
        let name = block.part.new_feature_name(Token::Plane);
        let definition = PlaneDefinition::Offset {
            base: PlaneChoice::Base(BasePlane::Right),
            distance,
            reverse: false,
        };
        let plane = block
            .part
            .insert(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)));
        block.part.regenerate(plane).expect("the plane regenerates");
        let on = PlaneChoice::On(Reference::new(block.part.current(), name).expect("the plane exists"));
        let at = mirror(&mut block.part, on, vec![body], true).expect("mirrors");
        let state = block.part.state_after(at).expect("computed");
        let solids = solids(state);
        assert_eq!(solids.len(), 1);
        assert_solid(solids[0], length * 50.0, Vec3::new(length / 2.0, 5.0, 2.5));
        assert_eq!(state.world().faces().live(), 6, "a block again");
    }
}

#[test]
fn the_parameters_of_a_mirror_are_checked() {
    let parameter = |result: Result<usize, FeatureError>| match result {
        Err(FeatureError::Parameter(p)) => p,
        other => panic!("a parameter error, got {other:?}"),
    };
    let top = PlaneChoice::Base(BasePlane::Top);
    let mut block = block();
    let body = body_reference(&block.part, 1);
    let name = body.name().clone();
    let none = parameter(mirror(&mut block.part, top.clone(), Vec::new(), false));
    assert_eq!(none, ParameterError::TooFewBodies { count: 0 });

    // United with an image it does not meet: the plane 30 beyond Right leaves a gap of 20.
    let mut block = self::block();
    let plane_name = block.part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Right),
        distance: 30.0,
        reverse: false,
    };
    let plane = block
        .part
        .insert(Feature::Plane(PlaneFeature::new(plane_name.clone(), definition, false)));
    block.part.regenerate(plane).expect("the plane regenerates");
    let on = PlaneChoice::On(Reference::new(block.part.current(), plane_name).expect("the plane exists"));
    let apart = parameter(mirror(&mut block.part, on, vec![body.clone()], true));
    // The image is the copy that touches nothing.
    let image = CopyOf {
        owner: Name::numbered(None, Token::Mirror, 1),
        instance: None,
    }
    .copied(&name);
    assert_eq!(apart, ParameterError::NoContact(vec![image]));
    assert_eq!(
        block.part.current().bodies().len(),
        1,
        "the failed feature leaves the state before it"
    );

    // A face is no body, a body no mirror plane, and a curved face none either.
    let mut block = self::block();
    let face = face_reference(&block.part, 1, Token::End);
    match mirror(&mut block.part, top.clone(), vec![face.clone()], false) {
        Err(FeatureError::Reference(0, ReferenceError::WrongKind)) => {}
        other => panic!("a face is no body, got {other:?}"),
    }
    let mut block = self::block();
    let body = body_reference(&block.part, 1);
    match mirror(
        &mut block.part,
        PlaneChoice::On(body.clone()),
        vec![body.clone()],
        false,
    ) {
        Err(FeatureError::Reference(0, ReferenceError::WrongKind)) => {}
        other => panic!("a body is no plane, got {other:?}"),
    }
    let mut block = self::block();
    let top_face = face_reference(&block.part, 1, Token::End);
    let sketch = sketch_on(&mut block.part, PlaneChoice::On(top_face), &circle(5.0, 5.0, 2.0));
    let scope = vec![body_reference(&block.part, 1)];
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(2.0));
    let pocket = extrude_into(&mut block.part, sketch, &[0], blind, true, ToolOperation::Remove(scope))
        .expect("the pocket is cut");
    let state = block.part.state_after(pocket).expect("computed");
    let wall = state
        .world()
        .faces()
        .iter()
        .find(|(_, f)| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
        .map(|(_, f)| f.name().clone())
        .expect("the wall of the pocket");
    let on = PlaneChoice::On(Reference::new(state, wall.clone()).expect("the wall exists"));
    let body = body_reference(&block.part, pocket);
    let curved = parameter(mirror(&mut block.part, on, vec![body], false));
    assert_eq!(curved, ParameterError::NotPlanarFace { face: wall });
}

#[test]
fn a_mirror_tells_its_references_and_takes_refreshed_ones() {
    let block = block();
    let body = body_reference(&block.part, 1);
    let face = face_reference(&block.part, 1, Token::End);
    let name = Name::numbered(None, Token::Mirror, 1);
    let mut on_face = MirrorFeature::new(
        name.clone(),
        PlaneChoice::On(face.clone()),
        Seed::merged(vec![body.clone()]),
        false,
    );
    assert_eq!(
        on_face.references(),
        vec![&face, &body, &body],
        "the plane first, then the bodies and the scope"
    );
    let side = face_reference(&block.part, 1, Token::Side);
    on_face.set_reference(0, side.clone());
    on_face.set_reference(1, body.clone());
    assert_eq!(on_face.plane(), &PlaneChoice::On(side));
    assert_eq!(on_face.seed().references(), vec![&body, &body]);
    let mut on_base = MirrorFeature::new(
        name,
        PlaneChoice::Base(BasePlane::Top),
        Seed::bodies(vec![body.clone(), body.clone()]),
        false,
    );
    assert_eq!(on_base.references().len(), 2, "a base plane is no reference");
    on_base.set_reference(1, face.clone());
    assert_eq!(on_base.seed().references(), vec![&body, &face]);
    let feature = Feature::Mirror(on_base);
    assert_eq!(feature.kind(), Token::Mirror);
    assert!(!feature.is_hideable());
}

/// A state with one sheet body, a square of side 10 in the plane z = 0 with a corner at the origin, named and indexed
/// as a feature leaves it: built in the context of a feature on the empty state and finished there.
fn state_with_a_sheet() -> State {
    let maker = Feature::Mirror(MirrorFeature::new(
        Name::numbered(None, Token::Import, 1),
        PlaneChoice::Base(BasePlane::Top),
        Seed::bodies(Vec::new()),
        false,
    ));
    let empty = State::empty();
    let operation = Cell::new(None);
    let mut ctx = Regeneration::new(&maker, &empty, &[], &[], &operation);
    let corners = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let sketch = Name::numbered(None, Token::Sketch, 1);
    let segments = (0..4)
        .map(|i| {
            let (a, b) = (corners[i], corners[(i + 1) % 4]);
            ProfileSegment {
                curve: Curve::Line(Line::new(a, (b - a) * 0.1)),
                t0: 0.0,
                t1: 10.0,
                direction: Direction::Along,
                name: Name::numbered(Some(sketch.clone()), Token::Line, i as u32 + 1),
            }
        })
        .collect();
    let profile = [ProfileLoop {
        segments,
        corners: corners.to_vec(),
    }];
    let plane = Plane::new(BasePlane::Top.frame(false));
    let (face, body) = (
        ctx.created(Token::Face, Vec::new()),
        ctx.created(Token::Body, Vec::new()),
    );
    ctx.state_mut()
        .world_mut()
        .planar_sheet(plane, &profile, face, body)
        .expect("a valid profile");
    ctx.finish().expect("the sheet passes the check");
    ctx.into_parts().state
}

#[test]
fn a_sheet_is_mirrored_with_the_names_of_its_boundary_and_knit_to_its_image_where_added() {
    let input = state_with_a_sheet();
    let sheet = input.world().body(input.bodies()[0]);
    assert_eq!(sheet.kind(), BodyKind::Sheet);
    let body = Reference::new(&input, sheet.name().clone()).expect("the sheet exists");
    let name = Name::numbered(None, Token::Mirror, 1);
    let run_at = |plane: BasePlane, merge: bool| {
        let feature = Feature::Mirror(MirrorFeature::new(
            name.clone(),
            PlaneChoice::Base(plane),
            if merge {
                Seed::merged(vec![body.clone()])
            } else {
                Seed::bodies(vec![body.clone()])
            },
            false,
        ));
        let operation = Cell::new(None);
        let mut ctx = Regeneration::new(&feature, &input, &[], &[], &operation);
        feature.regenerate(&mut ctx)?;
        ctx.finish()?;
        Ok::<State, FeatureError>(ctx.into_parts().state)
    };
    let run = |merge: bool| run_at(BasePlane::Right, merge);
    // Added, the sheet is knit to its image along their common edge on the plane x = 0, and both squares, which lie
    // in one plane, merge into one face of 20 by 10.
    let added = run(true).expect("the sheet and its image share an edge");
    assert_eq!(added.bodies().len(), 1);
    let joined = added.world().body(added.bodies()[0]);
    assert_eq!((joined.kind(), joined.faces().count()), (BodyKind::Sheet, 1));
    assert!((joined.area(1e-9).expect("converges") - 200.0).abs() < 1e-9);
    // Mirrored at the plane of the sheet itself, the image lies on it: that is no knitting.
    match run_at(BasePlane::Top, true) {
        Err(FeatureError::Operation(failure)) => assert_eq!(failure.operation, OperationKind::Knit),
        other => panic!("an image on the sheet is not knit, got {other:?}"),
    }
    let state = run(false).expect("a sheet is mirrored");
    let world = state.world();
    assert_eq!(state.bodies().len(), 2);
    let image = world.body(state.bodies()[1]);
    assert_eq!(image.kind(), BodyKind::Sheet);
    // The boundary edges of a sheet carry the names their feature gave them, here those of the lines of the profile:
    // their images are copies of those names, and each vertex is named from the image of the face and of its edges.
    let copy = |original: &Name| Name::created(name.clone(), Token::Copy, vec![original.clone()]);
    let mut expected: Vec<Name> = sheet.edges().map(|e| copy(e.name().expect("named"))).collect();
    expected.sort();
    let mut edges: Vec<Name> = image.edges().map(|e| e.name().expect("named").clone()).collect();
    edges.sort();
    assert_eq!(edges, expected);
    let face = image.faces().next().expect("a face").name().clone();
    for vertex in image.vertices() {
        let NameBody::Vertex { around } = vertex.name().expect("named").body() else {
            panic!("a vertex of the image is named from what lies around it");
        };
        assert!(around.contains(&face) && around.iter().all(|n| *n == face || edges.contains(n)));
    }
    let middle = image.bounding_box(&Transform::IDENTITY).center();
    assert!(middle.dist(Vec3::new(-5.0, 5.0, 0.0)) < 1e-9, "{middle:?}");
}
