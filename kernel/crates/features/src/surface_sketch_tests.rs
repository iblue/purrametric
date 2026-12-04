//! Tests of the Surface Sketch in the features: its placement on Faces laid flat, the checks of the set of Faces, its
//! boundary, the images of its points and curves, and the features that refuse it.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_geometry::{Curve, CurveEval, Line, SurfaceEval};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
use pm_sketch::{DerivationKind, EntityGeometry, LineEntity, Sketch, SketchEdit, SketchError, SurfacePlace};
use pm_topology::FaceId;

use pm_oriented_geometry::prelude::*;

use crate::prelude::*;
use crate::seed_tests::{along_x, mirror, pattern};
use crate::tests::{Collect, circle, convert, created, extrude_with, face_reference, near, sketch_on};
use crate::tool::{ProfileResult, ToolOperation};
use crate::{
    BasePlane, EndCondition, EndObject, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, HelixFeature, HelixSize,
    Located, ParameterError, Part, PlaneChoice, ReferenceError, RevolveExtent, RevolveFeature, Seed, SketchFeature,
    SketchPlacement, SurfacePlacement, resolve_faces,
};

/// The radius of the cylinder of [`cylinder`].
const RADIUS: f64 = 3.0;
/// The height of the cylinder of [`cylinder`].
const HEIGHT: f64 = 4.0;
/// The accuracy of what the flat carries onto the Faces and back: the accuracy of a fitted development.
const CARRIED: f64 = 1e-6;

/// A cylinder of radius [`RADIUS`] about the normal of Top through the origin, [`HEIGHT`] high: the part and the index
/// of its extrusion.
fn cylinder() -> (Part, usize) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, RADIUS));
    let at = extrude_with(
        &mut part,
        at,
        ExtrudeExtent::OneSide(EndCondition::Blind(HEIGHT)),
        false,
    )
    .expect("extrudes");
    (part, at)
}

/// The place in the middle of the box of the parameters of the Face of `reference` in the state after `at`.
fn middle_of(part: &Part, at: usize, reference: &Reference, index: u32) -> SurfacePlace {
    let state = part.state_after(at).expect("computed");
    let Some(Located::Face(face)) = state.locate(reference.name()) else {
        panic!("a Face")
    };
    let uv = state.world().face(face).uv_box().center();
    SurfacePlace { face: index, uv }
}

/// Inserts a Surface Sketch on `faces` with its origin at `origin` and the edits `edits` at the marker, and
/// regenerates it: its index and the names of the edits, or the error of its placement or its regeneration.
fn surface_sketch(
    part: &mut Part,
    faces: Vec<Reference>,
    origin: SurfacePlace,
    edits: &[SketchEdit],
) -> Result<(usize, Vec<Vec<Name>>), FeatureError> {
    let input = part.state_after(part.features().len() - 1).expect("computed").clone();
    let placement = SurfacePlacement::new(&input, &resolve_faces(&faces, &input)?, &origin)?;
    let name = part.new_feature_name(Token::Sketch);
    let sketch = Sketch::new_on_faces(name.clone(), placement.frame(), placement.boundary()).expect("the boundary");
    let (sketch, names) = sketch.edit(edits).expect("the edits apply");
    let feature = SketchFeature::placed(name, SketchPlacement::Faces { faces, origin }, sketch);
    let at = part.insert(Feature::Sketch(feature));
    part.regenerate(at).map(|()| (at, names)).map_err(|f| f.error)
}

/// The edits of the points `a` and `b` of the flat and the line between them (edits 0, 1 and 2).
fn line_edits(a: Vec2, b: Vec2) -> Vec<SketchEdit> {
    line_edits_after(0, a, b)
}

/// The edits of [`line_edits`] after `first` edits of the same batch: its points are edits `first` and `first` + 1.
fn line_edits_after(first: usize, a: Vec2, b: Vec2) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint {
            position: Vec3::new(a.x, a.y, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(b.x, b.y, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(first),
                end: created(first + 1),
            }),
            construction: false,
        },
    ]
}

/// The distance of `p` from the axis of the cylinder of [`cylinder`].
fn from_axis(p: Vec3) -> f64 {
    let n = BasePlane::Top.frame(false).z();
    (p - n * p.dot(n)).length()
}

/// The length of the curve over [t0, t1].
fn length(curve: &Curve, t0: f64, t1: f64) -> f64 {
    curve.length(t0, t1).expect("a length")
}

#[test]
fn a_surface_sketch_lies_on_a_cylinder_and_goes_around_it() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let mut edits = line_edits(Vec2::new(0.0, -1.0), Vec2::new(0.0, 1.0));
    edits.extend(line_edits_after(edits.len(), Vec2::new(-1.5, 0.5), Vec2::new(1.5, 0.5)));
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("the mantle lies flat");
    let state = part.state_after(sketch).expect("computed");
    let entry = state
        .sketch(part.features()[sketch].name())
        .expect("the sketch is in the state");
    let faces = entry.faces().expect("a Surface Sketch lies on Faces");
    // The frame: the origin on the mantle, z out of the material, x and y in the tangent plane.
    let frame = faces.frame();
    assert!(near(from_axis(frame.origin()), RADIUS));
    assert!(
        near(from_axis(frame.origin() + frame.z()), RADIUS + 1.0),
        "z faces out of the cylinder"
    );
    assert!(
        near(frame.x().dot(BasePlane::Top.frame(false).z()), 0.0),
        "x runs around the cylinder"
    );
    // Its boundary: the two rings unrolled into lines of the length of the circumference, their ends named by the
    // start and the end of their Edges, as fixed curves of the implicit derivation.
    let boundary = faces.boundary();
    assert_eq!(boundary.entities.len(), 2);
    assert_eq!(boundary.points.len(), 4);
    for entity in &boundary.entities {
        let EntityGeometry::Line(line) = &entity.geometry else {
            panic!("a ring unrolls into a line")
        };
        let (a, b) = (boundary.points[line.start].position, boundary.points[line.end].position);
        assert!(near(a.dist(b), TAU * RADIUS), "{a:?} {b:?}");
        assert!(near((a.y - b.y).abs(), 0.0));
        assert_eq!(entity.key.role, Token::Projected);
        let sources = &entity.key.sources;
        let roles: Vec<Token> = [line.start, line.end]
            .iter()
            .map(|&p| boundary.points[p].key.role)
            .collect();
        assert_eq!(roles, [Token::Start, Token::End]);
        assert!(
            [line.start, line.end]
                .iter()
                .all(|&p| boundary.points[p].key.sources == *sources)
        );
    }
    let rings: Vec<f64> = boundary
        .entities
        .iter()
        .map(|e| {
            let EntityGeometry::Line(line) = &e.geometry else {
                unreachable!()
            };
            boundary.points[line.start].position.y
        })
        .collect();
    assert!(near((rings[0] - rings[1]).abs(), HEIGHT), "{rings:?}");
    let boundaries: Vec<_> = entry
        .sketch
        .derivations()
        .filter(|(_, d)| d.kind == DerivationKind::Boundary)
        .collect();
    assert_eq!(boundaries.len(), 1);
    assert_eq!(entry.sketch.boundary(), Some(boundaries[0].0));
    // Points: the origin on the mantle; half the circumference on, the opposite point; once around, the same point.
    let place = entry.place();
    let at = |x: f64, y: f64| place.point_in_space(Vec3::new(x, y, 0.0));
    let start = at(0.0, 0.0).expect("on the mantle");
    assert!(start.coincides(frame.origin(), CARRIED));
    assert!(near(
        at(PI * RADIUS, 0.0).expect("on the mantle").dist(start),
        2.0 * RADIUS
    ));
    for k in [-2.0, 1.0, 3.0] {
        let turned = at(TAU * RADIUS * k, 0.0).expect("on another turn");
        assert!(turned.coincides(start, CARRIED), "turn {k}: {turned:?}");
    }
    assert_eq!(at(0.0, HEIGHT), None, "beyond the rings");
    // Curves: along the axis a line of the same length; around it an arc of the cylinder of the same length.
    let curve_of = |edit: usize| {
        let Some(hit) = state.locate(&names[edit][0]) else {
            panic!("the entity is in the state")
        };
        state.curve_of(hit).expect("an image").expect("one Curve")
    };
    let (along, t0, t1) = curve_of(2);
    assert!(matches!(along, Curve::Line(_)));
    assert!(near(length(&along, t0, t1), 2.0));
    let (around, t0, t1) = curve_of(5);
    let Curve::Circle(arc) = &around else {
        panic!("an arc around the cylinder, got {around:?}")
    };
    assert!(near(arc.radius(), RADIUS));
    assert!(near(length(&around, t0, t1), 3.0));
}

#[test]
fn the_origin_near_a_point_is_the_foot_of_the_point_on_the_face() {
    let (part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let state = part.state_after(at).expect("computed");
    let faces = resolve_faces(&[mantle], state).expect("the mantle");
    // A point outside the cylinder, and one inside, at the height 1 in the direction (3, 4) from the axis.
    let n = BasePlane::Top.frame(false).z();
    let across = BasePlane::Top.frame(false).x() * 0.6 + BasePlane::Top.frame(false).y() * 0.8;
    for distance in [RADIUS + 2.0, RADIUS - 1.0] {
        let point = across * distance + n;
        let place = SurfacePlacement::place_near(state, &faces, 0, point);
        assert_eq!(place.face, 0);
        let face = state.world().face(faces[0][0]);
        let foot = face.surface().eval(place.uv.x, place.uv.y);
        assert!((foot - (across * RADIUS + n)).length() < CARRIED, "{foot:?}");
    }
}

#[test]
fn what_leaves_the_faces_is_refused_where_it_is_taken_whole() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let edits = line_edits(Vec2::new(0.0, 1.0), Vec2::new(0.0, HEIGHT));
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("the mantle lies flat");
    let state = part.state_after(sketch).expect("computed");
    let locate = |edit: usize| state.locate(&names[edit][0]).expect("in the state");
    // The point beyond the ring has no place in space; the line across the ring has an image only in part.
    assert!(matches!(state.point_of(locate(0)), Ok(Some(_))));
    assert!(matches!(
        state.point_of(locate(1)),
        Err(FeatureError::Sketch(SketchError::LeavesFaces(name))) if name == names[1][0]
    ));
    assert!(matches!(
        state.curve_of(locate(2)),
        Err(FeatureError::Sketch(SketchError::LeavesFaces(name))) if name == names[2][0]
    ));
    // In pieces, the part on the mantle.
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let line = Curve::Line(Line::new(Vec3::new(0.0, 1.0, 0.0), Vec3::Y));
    let pieces = entry
        .place()
        .curve_in_space(&line, 0.0, HEIGHT - 1.0)
        .expect("the image");
    assert_eq!(pieces.len(), 1);
    let (piece, t0, t1) = &pieces[0];
    assert!(near(length(piece, *t0, *t1), HEIGHT / 2.0 - 1.0), "up to the ring");
}

/// A block 20 × 10 × 5 with the Edge between its lid and a side rounded with `radius`: the part, the index of the
/// fillet and the lid, the round and the side, in this order.
fn rounded_block(radius: f64) -> (Part, usize, [Reference; 3]) {
    let mut block = crate::tests::block();
    let lid = face_reference(&block.part, 1, Token::End);
    let edge = {
        let state = block.part.state_after(1).expect("computed");
        let Some(Located::Face(lid)) = state.locate(lid.name()) else {
            panic!("the lid")
        };
        let edge = state.world().face(lid).lanes().next().expect("a lane").edge();
        Reference::new(state, edge.name().expect("named").clone()).expect("the edge exists")
    };
    let name = block.part.new_feature_name(Token::Fillet);
    let set = crate::FilletSet {
        targets: vec![edge],
        radius,
    };
    let at = block
        .part
        .insert(Feature::Fillet(crate::FilletFeature::new(name, vec![set], true)));
    block.part.regenerate(at).expect("the edge rounds");
    let state = block.part.state_after(at).expect("computed");
    let round = face_reference(&block.part, at, Token::Blend);
    let Some(Located::Face(blend)) = state.locate(round.name()) else {
        panic!("the round")
    };
    let Some(Located::Face(lid_now)) = state.locate(lid.name()) else {
        panic!("the lid")
    };
    // The side: the Face across the smooth Edge of the round that is not the lid.
    let side: FaceId = state
        .world()
        .face(blend)
        .lanes()
        .filter(|l| l.edge().is_smooth())
        .flat_map(|l| l.edge().lanes().map(|other| other.face().id()).collect::<Vec<_>>())
        .find(|&f| f != blend && f != lid_now)
        .expect("a side joins the round");
    let side = Reference::new(state, state.world().face(side).name().clone()).expect("the side exists");
    let lid = Reference::new(state, lid.name().clone()).expect("the lid exists");
    (block.part, at, [lid, round, side])
}

#[test]
fn a_line_across_a_round_is_a_chain_of_images_with_the_length_of_the_line() {
    let (mut part, at, faces) = rounded_block(1.0);
    let origin = middle_of(&part, at, &faces[0], 0);
    // The middle of the side in the flat, from the flattening of the Faces as the sketch will have them.
    let input = part.state_after(at).expect("computed").clone();
    let placement = SurfacePlacement::new(&input, &resolve_faces(&faces, &input).expect("resolved"), &origin)
        .expect("the three Faces lie flat");
    let side = middle_of(&part, at, &faces[2], 2);
    let target = placement.flattening().point(2, side.uv);
    let (sketch, names) =
        surface_sketch(&mut part, faces.to_vec(), origin, &line_edits(Vec2::ZERO, target)).expect("lies flat");
    let state = part.state_after(sketch).expect("computed");
    let hit = state.locate(&names[2][0]).expect("the line");
    assert!(matches!(state.curve_of(hit), Ok(None)), "a chain is no one Curve");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let line = Curve::Line(Line::new(
        Vec3::ZERO,
        target.with_z(0.0).normalized().expect("a direction"),
    ));
    let pieces = entry
        .place()
        .curve_in_space(&line, 0.0, target.length())
        .expect("the image");
    assert_eq!(pieces.len(), 3, "lid, round, side: {pieces:?}");
    assert!(matches!(pieces[1].0, Curve::Circle(_)), "across the round an arc");
    let total: f64 = pieces.iter().map(|(c, t0, t1)| length(c, *t0, *t1)).sum();
    assert!(near(total, target.length()), "{total} against {}", target.length());
    // The ends meet on the Edges.
    for w in pieces.windows(2) {
        let (a, b) = (w[0].0.eval(w[0].2), w[1].0.eval(w[1].1));
        assert!(a.coincides(b, LINEAR_RESOLUTION), "{a:?} {b:?}");
    }
    let end = entry.place().point_in_space(target.with_z(0.0)).expect("on the side");
    let surface = state.world().face(match state.locate(faces[2].name()) {
        Some(Located::Face(f)) => f,
        _ => panic!("the side"),
    });
    assert!(end.coincides(surface.surface().eval(side.uv.x, side.uv.y), CARRIED));
}

#[test]
fn a_face_not_joined_smoothly_to_the_origin_is_refused() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let lid = face_reference(&part, at, Token::End);
    let origin = middle_of(&part, at, &mantle, 0);
    let error = surface_sketch(&mut part, vec![mantle.clone(), lid.clone()], origin, &[]).expect_err("a sharp Edge");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::NotTangent { face }) if face == lid.name()),
        "{error:?}"
    );
    // From the lid, the mantle is the one not joined.
    let origin = middle_of(&part, at, &lid, 0);
    let error = surface_sketch(&mut part, vec![lid, mantle.clone()], origin, &[]).expect_err("a sharp Edge");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::NotTangent { face }) if face == mantle.name()),
        "{error:?}"
    );
}

/// A body revolved by `angle` from a circle of radius 1 around (5, 0) of Top about the y axis of Top: a torus, or a
/// piece of one with two plane caps. The part and the index of the revolution.
fn torus(angle: f64) -> (Part, usize) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut edits = circle(5.0, 0.0, 1.0);
    edits.extend(line_edits_after(edits.len(), Vec2::new(0.0, -2.0), Vec2::new(0.0, 2.0)));
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let sketch = part.features()[profile].name().clone();
    let state = part.state_after(profile).expect("computed");
    let axis = state
        .sketch(&sketch)
        .expect("the profile")
        .sketch
        .entities()
        .find(|(_, e)| matches!(e.geometry, EntityGeometry::Line(_)))
        .map(|(_, e)| e.name.clone())
        .expect("the axis");
    let axis = Reference::new(state, axis).expect("the axis exists");
    let name = part.new_feature_name(Token::Revolve);
    let at = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![crate::tests::region_reference(&part, profile, 0)],
        axis,
        RevolveExtent::OneSide(angle),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(at).expect("revolves");
    (part, at)
}

#[test]
fn faces_that_cannot_be_unrolled_are_refused() {
    // Half a torus: a band around the tube, of double curvature.
    let (mut part, at) = torus(PI);
    let tube = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &tube, 0);
    let error = surface_sketch(&mut part, vec![tube.clone()], origin, &[]).expect_err("not developable");
    assert!(
        matches!(
            &error,
            FeatureError::Parameter(ParameterError::NotDevelopable(faces)) if faces == &[tube.name().clone()]
        ),
        "{error:?}"
    );
    // A whole torus is closed in itself: no boundary, no flat.
    let (mut part, at) = torus(TAU);
    let tube = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &tube, 0);
    let error = surface_sketch(&mut part, vec![tube.clone()], origin, &[]).expect_err("closed in itself");
    assert!(
        matches!(
            &error,
            FeatureError::Parameter(ParameterError::NoFlattening(faces)) if faces == &[tube.name().clone()]
        ),
        "{error:?}"
    );
}

#[test]
fn a_cone_up_to_its_apex_has_no_smooth_cover() {
    // The triangle (0, 0), (10, 0), (0, 10) on Top turned about its side on the y axis: a cone with its apex at
    // (0, 10) of Top.
    let mut part = Part::new(Arc::new(Collect::default()));
    let corners = [Vec2::ZERO, Vec2::new(10.0, 0.0), Vec2::new(0.0, 10.0)];
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|c| SketchEdit::AddPoint {
            position: c.with_z(0.0),
        })
        .collect();
    for i in 0..3 {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created((i + 1) % 3),
            }),
            construction: false,
        });
    }
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let axis = Name::numbered(Some(part.features()[profile].name().clone()), Token::Line, 3);
    let state = part.state_after(profile).expect("computed");
    let axis = Reference::new(state, axis).expect("the side on the axis exists");
    let name = part.new_feature_name(Token::Revolve);
    let at = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![crate::tests::region_reference(&part, profile, 0)],
        axis,
        RevolveExtent::OneSide(TAU),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(at).expect("the cone regenerates");
    // The base and the mantle are both swept sides: the mantle is the one on a cone.
    let state = part.state_after(at).expect("computed");
    let cone = state
        .world()
        .faces()
        .iter()
        .find(|(_, f)| matches!(f.surface(), pm_geometry::Surface::Cone(_)))
        .map(|(_, f)| f.name().clone())
        .expect("a Face on a cone");
    let mantle = Reference::new(state, cone).expect("the mantle exists");
    let origin = middle_of(&part, at, &mantle, 0);
    let apex = BasePlane::Top.frame(false).global(Vec3::new(0.0, 10.0, 0.0));
    let error = surface_sketch(&mut part, vec![mantle.clone()], origin, &[]).expect_err("the apex");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::NoSmoothCover { face, point })
            if face == mantle.name() && point.coincides(apex, LINEAR_RESOLUTION)),
        "{error:?}"
    );
}

/// A cylinder with a Surface Sketch on its mantle holding a circle of radius 1 about (0, 0) of the flat: the part, the
/// index of the sketch and the names of the edits of the circle.
fn sketch_on_cylinder() -> (Part, usize, Vec<Vec<Name>>) {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, &circle(0.0, 0.0, 1.0)).expect("flat");
    (part, sketch, names)
}

#[test]
fn what_needs_a_plane_or_a_frame_refuses_a_surface_sketch() {
    // A Convert in a planar sketch from the circle.
    let (mut part, sketch, names) = sketch_on_cylinder();
    let state = part.state_after(sketch).expect("computed");
    let circle_ref = Reference::new(state, names[1][0].clone()).expect("the circle");
    let center_ref = Reference::new(state, names[0][0].clone()).expect("the center");
    let name = part.new_feature_name(Token::Sketch);
    let (planar, _) = Sketch::new(name.clone(), BasePlane::Front.frame(false))
        .edit(&[convert(vec![circle_ref.clone()], false)])
        .expect("the edit applies");
    let at = part.insert(Feature::Sketch(SketchFeature::new(
        name,
        PlaneChoice::Base(BasePlane::Front),
        false,
        planar,
    )));
    let error = part
        .regenerate(at)
        .expect_err("Convert takes no object of a Surface Sketch")
        .error;
    assert!(
        matches!(error, FeatureError::Reference(_, ReferenceError::WrongKind)),
        "{error:?}"
    );
    part.remove(at);
    // A helix on the circle: its base circle has no plane.
    let name = part.new_feature_name(Token::Helix);
    let size = HelixSize::PitchRevolutions {
        pitch: 1.0,
        revolutions: 2.0,
    };
    let helix = HelixFeature::new(name, circle_ref, size, 0.0, false, 0.0, false);
    let at = part.insert(Feature::Helix(helix));
    let error = part.regenerate(at).expect_err("no base circle").error;
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)),
        "{error:?}"
    );
    part.remove(at);
    // A hole at the centre: it goes along the normal of its sketch.
    let name = part.new_feature_name(Token::Hole);
    let body = crate::tests::body_reference(&part, 1);
    let hole = crate::hole_tests::through_at(name, vec![center_ref], vec![body]);
    let at = part.insert(Feature::Hole(hole));
    let error = part.regenerate(at).expect_err("no normal").error;
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)),
        "{error:?}"
    );
}

#[test]
fn a_profile_of_a_surface_sketch_is_refused_and_so_is_a_copy_of_a_feature_that_uses_one() {
    let (mut part, sketch, names) = sketch_on_cylinder();
    // The circle as the profile of a sheet, which no Extrude takes: it has no plane.
    let state = part.state_after(sketch).expect("computed");
    let circle_ref = Reference::new(state, names[1][0].clone()).expect("the circle");
    let name = part.new_feature_name(Token::Extrude);
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(1.0));
    let extrude = ExtrudeFeature::new(name, vec![circle_ref], extent, false, ProfileResult::Surface);
    let at = part.insert(Feature::Extrude(extrude));
    let error = part.regenerate(at).expect_err("a profile on Faces").error;
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)),
        "{error:?}"
    );
    part.remove(at);
    // A boss beside the cylinder up to the height of the centre of the circle, which lies on the mantle: it builds,
    // and a copy of it, which would need the sketch on the images of the Faces, is refused.
    let boss = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(10.0, 0.0, 1.0));
    let state = part.state_after(boss).expect("computed");
    let centre = Reference::new(state, names[0][0].clone()).expect("the centre");
    let extent = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Vertex(centre)));
    let boss = extrude_with(&mut part, boss, extent, false).expect("up to the centre");
    let bodies = part
        .state_after(boss)
        .expect("computed")
        .world()
        .bodies()
        .iter()
        .count();
    assert_eq!(bodies, 2, "the cylinder and the boss");
    let seed = Seed::Features(vec![part.features()[boss].name().clone()]);
    let surface = part.features()[sketch].name().clone();
    let refused = |result: Result<usize, FeatureError>| {
        assert!(
            matches!(
                &result,
                Err(FeatureError::Parameter(ParameterError::SketchOnFaces { sketch })) if *sketch == surface
            ),
            "{result:?}"
        );
    };
    refused(pattern(&mut part, along_x(5.0, 2), seed.clone()));
    part.remove(part.features().len() - 1);
    refused(mirror(&mut part, seed));
}

#[test]
fn a_derivation_in_a_surface_sketch_is_refused() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let lid = face_reference(&part, at, Token::End);
    let origin = middle_of(&part, at, &mantle, 0);
    let error = surface_sketch(&mut part, vec![mantle], origin, &[convert(vec![lid], false)])
        .expect_err("no derivation from sources yet");
    assert!(
        matches!(error, FeatureError::Sketch(SketchError::PlanarOnly(Some(_)))),
        "{error:?}"
    );
}

#[test]
fn the_boundary_follows_the_faces_and_its_points_stay_where_they_are_named() {
    let (mut part, sketch, _) = sketch_on_cylinder();
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let before = entry.faces().expect("on Faces").boundary().clone();
    // A taller cylinder: the rings move apart, the names of the boundary stay.
    let extrusion = 1;
    let taller = crate::ExtrudeFeature::new(
        part.features()[extrusion].name().clone(),
        vec![crate::tests::region_reference(&part, 0, 0)],
        ExtrudeExtent::OneSide(EndCondition::Blind(2.0 * HEIGHT)),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    part.replace(extrusion, Feature::Extrude(taller));
    part.regenerate(extrusion).expect("regenerates");
    let state = part.state_after(sketch).expect("computed");
    let after = state
        .sketch(part.features()[sketch].name())
        .expect("the sketch")
        .faces()
        .expect("on Faces")
        .boundary()
        .clone();
    let keys = |d: &pm_sketch::Derived| d.entities.iter().map(|e| e.key.clone()).collect::<Vec<_>>();
    assert_eq!(keys(&before), keys(&after));
    let spread = |d: &pm_sketch::Derived| {
        let ys: Vec<f64> = d.points.iter().map(|p| p.position.y).collect();
        ys.iter().copied().fold(f64::NEG_INFINITY, f64::max) - ys.iter().copied().fold(f64::INFINITY, f64::min)
    };
    assert!(near(spread(&before), HEIGHT) && near(spread(&after), 2.0 * HEIGHT));
}
