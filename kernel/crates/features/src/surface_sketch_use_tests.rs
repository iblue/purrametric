//! Tests of what other features take from a Surface Sketch: Convert and Pierce take the images of its curves and
//! points, a curve across Edges as a chain of pieces; a sweep follows the image of a path and a loft the image of a
//! guide; whatever leaves the Faces is refused where it is taken whole.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_geometry::{Curve, CurveEval, Frame, JointKind, SurfaceEval};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec2, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_sketch::{
    DerivationKind, Derived, EntityCurve, EntityGeometry, OffsetSides, Sketch, SketchEdit, SketchError, SketchObject,
    SketchPointId, SketchSpace, SurfacePlace,
};

use crate::loft_tests::above_top;
use crate::prelude::*;
use crate::surface_sketch_tests::{
    CARRIED, HEIGHT, RADIUS, SLOT_LENGTH, SLOT_RADIUS, cylinder, from_axis, is_curve_over, length, line_edits,
    middle_of, rounded_block, slot, surface_sketch,
};
use crate::tests::{circle, face_reference, near, sketch_on, solved_sketch};
use crate::tool::{ProfileResult, ToolOperation};
use crate::{
    BasePlane, Feature, FeatureError, Located, LoftFeature, LoftPoints, Part, PlaneChoice, SketchFeature,
    SketchPlacement, SurfacePlacement, SweepFeature, resolve_faces,
};

/// The cylinder of [`cylinder`] with a Surface Sketch on its mantle, its origin in the middle of the mantle, holding
/// `edits`: the part, the index of the sketch and the names of the edits.
fn on_mantle(edits: &[SketchEdit]) -> (Part, usize, Vec<Vec<Name>>) {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, edits).expect("the mantle lies flat");
    (part, sketch, names)
}

/// The rounded block of [`rounded_block`] with a Surface Sketch on its lid, its round and a side, its origin in the
/// middle of the lid, holding the line from the origin to the middle of the side, which crosses both Edges of the
/// round: the part, the index of the sketch, the names of the edits and the end of the line in the flat.
fn across_round() -> (Part, usize, Vec<Vec<Name>>, Vec2) {
    let mut target = Vec2::ZERO;
    let (part, sketch, names) = on_round(|middles| {
        target = middles[2];
        line_edits(Vec2::ZERO, target)
    });
    (part, sketch, names, target)
}

/// The rounded block of [`rounded_block`] with a Surface Sketch on its lid, its round and a side, its origin in the
/// middle of the lid, holding the edits `edits` makes of the middles of the three Faces in the flat: the part, the
/// index of the sketch and the names of the edits.
fn on_round(edits: impl FnOnce([Vec2; 3]) -> Vec<SketchEdit>) -> (Part, usize, Vec<Vec<Name>>) {
    let (mut part, at, faces) = rounded_block(1.0);
    let origin = middle_of(&part, at, &faces[0], 0);
    let input = part.state_after(at).expect("computed").clone();
    let placement = SurfacePlacement::new(&input, &resolve_faces(&faces, &input).expect("resolved"), &origin)
        .expect("the three Faces lie flat");
    let middles = [0, 1, 2].map(|f| {
        let place = middle_of(&part, at, &faces[f], f as u32);
        placement.flattening().point(f, place.parameters.uv)
    });
    let (sketch, names) = surface_sketch(&mut part, faces.to_vec(), origin, &edits(middles)).expect("lies flat");
    (part, sketch, names)
}

/// The sketch the 3D sketch inserted into `part` converts from `sources`, regenerated.
fn converted_in_space(part: &mut Part, sources: Vec<Reference>) -> Sketch {
    let name = part.new_feature_name(Token::SpatialSketch);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world");
    let derivation = SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources,
        construction: false,
        derived: Derived::in_space(SketchSpace::Spatial),
    };
    let (spatial, _) = Sketch::new_spatial(name.clone(), frame)
        .edit(&[derivation])
        .expect("the edit applies");
    let at = part.insert(Feature::Sketch(SketchFeature::spatial(name, spatial)));
    part.regenerate(at).expect("converts");
    solved_sketch(part, at)
}

/// The point `p` of the flat of the Surface Sketch at `sketch` on its Faces.
fn image_of(part: &Part, sketch: usize, p: Vec2) -> Vec3 {
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    entry.place().point_in_space(p.with_z(0.0)).expect("on the Faces")
}

/// The point `p` of the flat of the Surface Sketch at `sketch` on the Surface of the Face it lies at, also on the
/// boundary of the Faces, which [`image_of`] may leave beyond them.
fn on_surface(part: &Part, sketch: usize, p: Vec2) -> Vec3 {
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let flattening = entry.faces().expect("a Surface Sketch").flattening();
    let place = flattening.place_of(p, None).expect("within the reach");
    flattening.patches()[place.patch].surface.eval(place.uv.x, place.uv.y)
}

/// A reference to the object named `name` in the state after the feature at `at`.
fn reference_to(part: &Part, at: usize, name: &Name) -> Reference {
    Reference::new(part.state_after(at).expect("computed"), name.clone()).expect("in the state")
}

/// Inserts a sketch on `placement` with the derivation of kind `kind` from `sources` and regenerates it: its index,
/// or the error of its regeneration.
fn derived_on(
    part: &mut Part,
    placement: PlaneChoice,
    kind: DerivationKind,
    sources: Vec<Reference>,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Sketch);
    let derivation = SketchEdit::AddDerivation {
        kind,
        sources,
        construction: false,
        derived: Derived::default(),
    };
    let (sketch, _) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(&[derivation])
        .expect("the edit applies");
    let at = part.insert(Feature::Sketch(SketchFeature::new(name, placement, false, sketch)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// A reference to the circle of the sketch at `at`.
fn circle_in(part: &Part, at: usize) -> Reference {
    let sketch = solved_sketch(part, at);
    let (_, circle) = sketch
        .entities()
        .find(|(_, e)| matches!(e.geometry, EntityGeometry::Circle(_)))
        .expect("a circle");
    reference_to(part, at, &circle.name)
}

/// The point `p` in the coordinates of `frame`, laid into its plane z = 0.
fn seen_in(frame: &Frame, p: Vec3) -> Vec3 {
    let local = frame.local(p);
    Vec3::new(local.x, local.y, 0.0)
}

#[test]
fn convert_takes_the_image_of_a_curve_and_of_a_point_of_a_surface_sketch() {
    // A line along x of the flat, 1 off the origin along y: around the mantle at one height, an arc of the cylinder.
    let (a, b) = (Vec2::new(-1.0, 1.0), Vec2::new(1.0, 1.0));
    let (mut part, sketch, names) = on_mantle(&line_edits(a, b));
    let (start, end) = (image_of(&part, sketch, a), image_of(&part, sketch, b));
    let sources = vec![
        reference_to(&part, sketch, &names[2][0]),
        reference_to(&part, sketch, &names[0][0]),
    ];
    let top = PlaneChoice::Base(BasePlane::Top);
    let at = derived_on(&mut part, top, DerivationKind::Convert, sources).expect("converts");
    let converted = solved_sketch(&part, at);
    // Seen along the axis of the cylinder, the arc lies on its circle, from the image of one end of the line to that of
    // the other; the start of the line, converted too, is the same point.
    let arcs: Vec<_> = converted
        .entities()
        .filter(|(_, e)| matches!(e.geometry, EntityGeometry::Arc(_)))
        .map(|(id, _)| id)
        .collect();
    assert_eq!(arcs.len(), 1, "{:?}", converted.entities().collect::<Vec<_>>());
    let arc = converted.entity_curve(arcs[0]).expect("solved").expect("a curve");
    let Curve::Circle(c) = &arc.curve else {
        panic!("an arc lies on a circle: {:?}", arc.curve)
    };
    assert!(near(c.radius(), RADIUS), "{}", c.radius());
    assert!(
        c.frame().origin().length() < 1e-9,
        "about the axis: {:?}",
        c.frame().origin()
    );
    let frame = BasePlane::Top.frame(false);
    let ends = [arc.curve.eval(arc.t0), arc.curve.eval(arc.t1)];
    for p in [start, end] {
        let seen = seen_in(&frame, p);
        assert!(
            ends.iter().any(|e| e.coincides(seen, CARRIED)),
            "{seen:?} among {ends:?}"
        );
    }
    let at_start = converted
        .points()
        .filter(|(_, p)| p.position.coincides(seen_in(&frame, start), CARRIED))
        .count();
    assert_eq!(at_start, 1, "the start of the line once");
}

#[test]
fn pierce_finds_where_the_image_of_a_curve_crosses_the_plane() {
    // A line along y of the flat through the origin: a generator of the mantle from 1.5 below the height of the origin
    // to 1.5 above it, which crosses the plane through the origin parallel to Top at the image of the origin.
    let (mut part, sketch, names) = on_mantle(&line_edits(Vec2::new(0.0, -1.5), Vec2::new(0.0, 1.5)));
    let origin = image_of(&part, sketch, Vec2::ZERO);
    let line = reference_to(&part, sketch, &names[2][0]);
    let plane = above_top(&mut part, HEIGHT / 2.0);
    let at = derived_on(&mut part, plane, DerivationKind::Intersection, vec![line]).expect("pierces");
    let pierced = solved_sketch(&part, at);
    let seen = pierced.frame().local(origin);
    assert!(
        seen.z.abs() < CARRIED,
        "the origin lies halfway up the mantle: {seen:?}"
    );
    let pierces: Vec<Vec3> = pierced
        .points()
        .filter(|(_, p)| p.name.to_text().contains("Pierce("))
        .map(|(_, p)| p.position)
        .collect();
    assert_eq!(pierces.len(), 1, "{pierces:?}");
    assert!(
        pierces[0].coincides(Vec3::new(seen.x, seen.y, 0.0), CARRIED),
        "{pierces:?}"
    );
}

#[test]
fn a_curve_across_edges_converts_into_a_chain_of_pieces_joined_at_ranked_corners() {
    let (mut part, sketch, names, target) = across_round();
    let line = names[2][0].clone();
    // Into a 3D sketch, which takes the curves as they lie in space.
    let source = reference_to(&part, sketch, &line);
    let converted = converted_in_space(&mut part, vec![source]);
    // Lid, round, side: three pieces after the line, ranked along it, an arc across the round.
    let pieces: Vec<_> = converted.entities().filter(|(_, e)| e.is_taken()).collect();
    let kinds: Vec<&str> = pieces
        .iter()
        .map(|(_, e)| match e.geometry {
            EntityGeometry::Line(_) => "line",
            EntityGeometry::Arc(_) => "arc",
            _ => "other",
        })
        .collect();
    assert_eq!(kinds, ["line", "arc", "line"], "{pieces:?}");
    for (_, piece) in &pieces {
        assert!(
            piece.name.to_text().contains(&line.to_text()),
            "{}",
            piece.name.to_text()
        );
    }
    // They meet at the corners where the line crosses the Edges of the round, each named after the line; the ends are
    // the images of the points of the line.
    let curves: Vec<_> = pieces
        .iter()
        .map(|&(id, _)| converted.entity_curve(id).expect("solved").expect("a curve"))
        .collect();
    for w in curves.windows(2) {
        let (end, start) = (w[0].end.expect("an end"), w[1].start.expect("a start"));
        assert_eq!(end, start, "the pieces share the corner between them");
        let name = &converted.point(end).name;
        assert!(name.to_text().contains("Corner("), "{}", name.to_text());
    }
    let ends = [curves[0].start.expect("a start"), curves[2].end.expect("an end")];
    for (point, flat) in ends.into_iter().zip([Vec2::ZERO, target]) {
        let at = converted.point(point).position;
        assert!(at.coincides(image_of(&part, sketch, flat), CARRIED), "{at:?}");
    }
    let total: f64 = curves.iter().map(|c| length(&c.curve, c.t0, c.t1)).sum();
    assert!(near(total, target.length()), "{total} against {}", target.length());
}

#[test]
fn a_closed_curve_across_edges_converts_into_a_closed_chain_joined_at_corners() {
    // A circle about the middle of the round, wider than the round: it crosses each of its Edges twice.
    let (mut part, sketch, names) = on_round(|middles| circle(middles[1].x, middles[1].y, 1.2));
    let source = reference_to(&part, sketch, &names[1][0]);
    let converted = converted_in_space(&mut part, vec![source]);
    let curves: Vec<_> = converted
        .entities()
        .filter(|(_, e)| e.is_taken())
        .map(|(id, _)| converted.entity_curve(id).expect("solved").expect("a curve"))
        .collect();
    // Four crossings, and where the circle closes on the lid or the side, unless it closes on an Edge.
    assert!(matches!(curves.len(), 4 | 5), "{}", curves.len());
    for (i, curve) in curves.iter().enumerate() {
        let next = &curves[(i + 1) % curves.len()];
        let (end, start) = (curve.end.expect("an end"), next.start.expect("a start"));
        assert_eq!(end, start, "the chain closes through every corner");
        assert!(converted.point(end).name.to_text().contains("Corner("));
    }
    let total: f64 = curves.iter().map(|c| length(&c.curve, c.t0, c.t1)).sum();
    assert!(near(total, 2.0 * PI * 1.2), "{total}");
}

#[test]
fn convert_and_pierce_refuse_what_leaves_the_faces() {
    // From 1 above the origin to HEIGHT above it, beyond the ring 2 above it: the end and the line leave the mantle.
    let (mut part, sketch, names) = on_mantle(&line_edits(Vec2::new(0.0, 1.0), Vec2::new(0.0, HEIGHT)));
    for (edit, kind) in [
        (2, DerivationKind::Convert),
        (1, DerivationKind::Convert),
        (2, DerivationKind::Intersection),
    ] {
        let source = reference_to(&part, sketch, &names[edit][0]);
        let error = derived_on(&mut part, PlaneChoice::Base(BasePlane::Top), kind, vec![source])
            .expect_err("taken whole, it leaves the Faces");
        assert!(
            matches!(&error, FeatureError::Sketch(SketchError::LeavesFaces(name)) if *name == names[edit][0]),
            "{error:?}"
        );
        part.remove(part.features().len() - 1);
    }
    // The point that lies on the mantle converts.
    let source = reference_to(&part, sketch, &names[0][0]);
    derived_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        DerivationKind::Convert,
        vec![source],
    )
    .expect("the start lies on the mantle");
}

#[test]
fn a_path_across_edges_is_the_chain_of_its_images_joined_where_they_cross() {
    let (part, sketch, names, target) = across_round();
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let Ok(SketchObject::Entity(line)) = entry.sketch.object(&names[2][0]) else {
        panic!("the line")
    };
    let path = entry.sketch.path(&[line]).expect("a path");
    let image = entry.place().path_in_space(&path, &entry.sketch).expect("on the Faces");
    assert_eq!(image.chain.pieces().len(), 3);
    assert!(!image.chain.is_closed());
    assert!(image.entities.iter().all(|entity| *entity == names[2][0]));
    // A corner at the start of every piece and the end: the images of the ends of the line and where it crosses the
    // Edges of the round, which it crosses smoothly.
    assert_eq!(image.corners.len(), 4);
    let (start, end) = (image_of(&part, sketch, Vec2::ZERO), image_of(&part, sketch, target));
    assert!(image.corners[0].coincides(start, CARRIED) && image.corners[3].coincides(end, CARRIED));
    for (i, piece) in image.chain.pieces().iter().enumerate() {
        assert!(image.corners[i].coincides(piece.start(), LINEAR_RESOLUTION));
    }
    for joint in 1..3 {
        assert_eq!(image.chain.joint(joint, LINEAR_RESOLUTION), JointKind::Tangent);
    }
    // Across the round the frame of a sweep turns about the axis of the round.
    let Curve::Circle(round) = &image.chain.pieces()[1].curve else {
        panic!("an arc across the round")
    };
    assert_eq!(image.directions[1], Some(round.frame().z()));
    // Run backwards, the same pieces in the opposite order and direction.
    let back = entry
        .place()
        .path_in_space(&path.reversed(), &entry.sketch)
        .expect("on the Faces");
    assert!(back.corners[0].coincides(end, CARRIED) && back.corners[3].coincides(start, CARRIED));
    assert!(back.chain.pieces().iter().all(|piece| piece.reversed));
}

#[test]
fn a_sweep_follows_the_image_of_a_path_of_a_surface_sketch() {
    // A line of the flat at a slant from the bottom ring of the mantle: a helix about the axis of the cylinder.
    let (a, b) = (Vec2::new(0.0, -HEIGHT / 2.0), Vec2::new(4.0, 1.0));
    let (mut part, sketch, names) = on_mantle(&line_edits(a, b));
    let foot = seen_in(&BasePlane::Top.frame(false), image_of(&part, sketch, a));
    assert!(near(from_axis(image_of(&part, sketch, a)), RADIUS));
    // A small circle on Top about the foot of the helix, swept along it into a coil beside the cylinder.
    let profile = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &circle(foot.x, foot.y, 0.25),
    );
    let region = crate::tests::region_reference(&part, profile, 0);
    let path = reference_to(&part, sketch, &names[2][0]);
    let name = part.new_feature_name(Token::Sweep);
    let result = ProfileResult::Solid(ToolOperation::NewBody);
    let at = part.insert(Feature::Sweep(SweepFeature::new(
        name,
        vec![region],
        vec![path],
        0.0,
        result,
    )));
    part.regenerate(at).expect("the coil sweeps");
    let state = part.state_after(at).expect("computed");
    assert_eq!(state.bodies().len(), 2, "the cylinder and the coil");
    // The coil ends where the helix ends, about the image of its end.
    let coil = state.world().body(state.bodies()[1]);
    let end = image_of(&part, sketch, b);
    let reach = coil.bounding_box(&Transform::IDENTITY).distance_to(end);
    assert!(reach < 1e-9, "the end of the helix lies in the coil's box: {reach}");
}

#[test]
fn a_loft_follows_the_image_of_a_guide_of_a_surface_sketch() {
    // A generator of the mantle from its bottom ring to its top ring guides a loft between the two rings' circles: the
    // loft is the mantle again.
    let (mut part, sketch, names) = on_mantle(&line_edits(Vec2::new(0.0, -HEIGHT / 2.0), Vec2::new(0.0, HEIGHT / 2.0)));
    let bottom = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, RADIUS));
    let plane = above_top(&mut part, HEIGHT);
    let top = sketch_on(&mut part, plane, &circle(0.0, 0.0, RADIUS));
    let profile = vec![circle_in(&part, bottom), circle_in(&part, top)];
    let guide = reference_to(&part, sketch, &names[2][0]);
    let name = part.new_feature_name(Token::Loft);
    let feature = LoftFeature::new(
        name,
        profile,
        None,
        Vec::new(),
        vec![guide],
        LoftPoints::NONE,
        ProfileResult::Surface,
    );
    let at = part.insert(Feature::Loft(feature));
    part.regenerate(at).expect("the guided loft regenerates");
    let state = part.state_after(at).expect("computed");
    let sheet = state.world().body(*state.bodies().last().expect("the loft"));
    let area = sheet.area(1e-9).expect("converges");
    let mantle = 2.0 * PI * RADIUS * HEIGHT;
    assert!((area - mantle).abs() < 1e-6 * mantle, "{area} against {mantle}");
}

#[test]
fn a_sweep_and_a_loft_refuse_a_path_or_a_guide_that_leaves_the_faces() {
    let (mut part, sketch, names) = on_mantle(&line_edits(Vec2::new(0.0, 1.0), Vec2::new(0.0, HEIGHT)));
    let line = reference_to(&part, sketch, &names[2][0]);
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &circle(0.0, 0.0, 0.25));
    let region = crate::tests::region_reference(&part, profile, 0);
    let name = part.new_feature_name(Token::Sweep);
    let result = ProfileResult::Solid(ToolOperation::NewBody);
    let sweep = SweepFeature::new(name, vec![region], vec![line.clone()], 0.0, result);
    let at = part.insert(Feature::Sweep(sweep));
    let error = part.regenerate(at).expect_err("the path leaves the mantle").error;
    assert!(
        matches!(&error, FeatureError::Sketch(SketchError::LeavesFaces(name)) if *name == names[2][0]),
        "{error:?}"
    );
    part.remove(at);
    let bottom = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, RADIUS));
    let plane = above_top(&mut part, HEIGHT);
    let top = sketch_on(&mut part, plane, &circle(0.0, 0.0, RADIUS));
    let profile = vec![circle_in(&part, bottom), circle_in(&part, top)];
    let name = part.new_feature_name(Token::Loft);
    let loft = LoftFeature::new(
        name,
        profile,
        None,
        Vec::new(),
        vec![line],
        LoftPoints::NONE,
        ProfileResult::Surface,
    );
    let at = part.insert(Feature::Loft(loft));
    let error = part.regenerate(at).expect_err("the guide leaves the mantle").error;
    assert!(
        matches!(&error, FeatureError::Sketch(SketchError::LeavesFaces(name)) if *name == names[2][0]),
        "{error:?}"
    );
}

/// The place of the Face of `reference` in the state after `at` at the middle of the box of its parameters moved by
/// `offset`, as the origin of a Surface Sketch whose Face is reference `index`.
fn place_off_middle(part: &Part, at: usize, reference: &Reference, index: u32, offset: Vec2) -> SurfacePlace {
    let state = part.state_after(at).expect("computed");
    let Some(Located::Face(face)) = state.locate(reference.name()) else {
        panic!("a Face")
    };
    let f = state.world().face(face);
    SurfacePlace {
        face: index,
        parameters: f.surface().carried(f.uv_box().center() + offset),
    }
}

/// The derivation of kind `kind` from `sources`, as the edit that adds it.
fn derivation(kind: DerivationKind, sources: Vec<Reference>) -> SketchEdit {
    SketchEdit::AddDerivation {
        kind,
        sources,
        construction: false,
        derived: Derived::default(),
    }
}

/// An entity a derivation yields: its name, its geometry and its curve.
type YieldedEntity = (Name, EntityGeometry<SketchPointId>, EntityCurve);

/// What the derivation other than the boundary yields in the sketch at `at`: its entities with their curves, and its
/// points with their names and positions.
fn yielded(part: &Part, at: usize) -> (Vec<YieldedEntity>, Vec<(Name, Vec3)>) {
    let sketch = solved_sketch(part, at);
    let (id, _) = sketch
        .derivations()
        .find(|(_, d)| d.kind != DerivationKind::Boundary)
        .expect("a derivation");
    let entities = sketch
        .entities()
        .filter(|(_, e)| e.derivations.contains(&id))
        .map(|(e, entity)| {
            let curve = sketch.entity_curve(e).expect("solved").expect("a curve");
            (entity.name.clone(), entity.geometry.clone(), curve)
        })
        .collect();
    let points = sketch
        .points()
        .filter(|(_, p)| p.derivations.contains(&id))
        .map(|(_, p)| (p.name.clone(), p.position))
        .collect();
    (entities, points)
}

/// The Vertices of the Face of `reference` in the state after `at`, by name and point, in the order of its lanes.
fn corners_of(part: &Part, at: usize, reference: &Reference) -> Vec<(Name, Vec3)> {
    let state = part.state_after(at).expect("computed");
    let Some(Located::Face(face)) = state.locate(reference.name()) else {
        panic!("a Face")
    };
    state
        .world()
        .face(face)
        .lanes()
        .filter_map(|lane| lane.start_vertex())
        .map(|v| (v.name().expect("named").clone(), v.point()))
        .collect()
}

#[test]
fn convert_lays_an_edge_of_the_faces_into_the_flat_and_offset_offsets_it_there() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let lid = face_reference(&part, at, Token::End);
    let origin = middle_of(&part, at, &mantle, 0);
    // The lid stands for its ring, which bounds the mantle: a line once around at the height of the ring, its ends
    // the start and the end of the ring, a turn apart.
    let edits = [derivation(DerivationKind::Convert, vec![lid.clone()])];
    let (sketch, _) = surface_sketch(&mut part, vec![mantle.clone()], origin, &edits).expect("converts");
    let (entities, points) = yielded(&part, sketch);
    assert_eq!(entities.len(), 1, "{entities:?}");
    let (_, geometry, ring) = &entities[0];
    assert!(matches!(geometry, EntityGeometry::Line(_)), "{geometry:?}");
    let (start, end) = (ring.curve.eval(ring.t0), ring.curve.eval(ring.t1));
    assert!(
        near(start.y, HEIGHT / 2.0) && near(end.y, HEIGHT / 2.0),
        "{start:?} {end:?}"
    );
    assert!(near((end.x - start.x).abs(), 2.0 * PI * RADIUS));
    assert_eq!(points.len(), 2, "the ends of a ring lie a turn apart: {points:?}");
    let middle = on_surface(&part, sketch, ((start + end) * 0.5).xy());
    assert!(
        near(from_axis(middle), RADIUS) && near(middle.dot(Vec3::Z), HEIGHT),
        "{middle:?}"
    );
    // Offset away from the lid, into the mantle, in the flat: the same line, 0.5 nearer the origin.
    part.remove(sketch);
    let edits = [derivation(
        DerivationKind::offset(0.5, OffsetSides::AwayFromAreas).expect("an offset"),
        vec![lid],
    )];
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("offsets");
    let (entities, _) = yielded(&part, sketch);
    assert_eq!(entities.len(), 1);
    let (_, _, offset) = &entities[0];
    let at_offset = offset.curve.eval(offset.t0);
    assert!(near(at_offset.y, HEIGHT / 2.0 - 0.5), "{at_offset:?}");
}

#[test]
fn the_offset_of_two_faces_of_a_band_goes_away_from_them_in_the_flat() {
    // Two neighbouring walls of a slot, taken in either order: their common edge goes away from the first of them, and
    // the edges above and below go beyond the band.
    let (mut part, at, faces) = slot();
    let origin = middle_of(&part, at, &faces[0], 0);
    let mut across = Vec::new();
    for order in [[0, 1], [1, 0]] {
        let kind = DerivationKind::offset(0.5, OffsetSides::AwayFromAreas).expect("an offset");
        let sources = order.map(|k: usize| faces[k].clone()).to_vec();
        let (sketch, _) =
            surface_sketch(&mut part, faces.clone(), origin, &[derivation(kind, sources)]).expect("offsets");
        let (entities, _) = yielded(&part, sketch);
        let middles: Vec<Vec3> = entities
            .iter()
            .filter(|(_, geometry, _)| matches!(geometry, EntityGeometry::Line(_)))
            .map(|(_, _, c)| (c.curve.eval(c.t0) + c.curve.eval(c.t1)) * 0.5)
            .collect();
        assert_eq!(middles.len(), 7, "{middles:?}");
        let beyond = middles.iter().filter(|m| near(m.y.abs(), HEIGHT / 2.0 + 0.5)).count();
        assert_eq!(beyond, 4, "above and below both walls: {middles:?}");
        let mut upright: Vec<f64> = middles.iter().filter(|m| near(m.y, 0.0)).map(|m| m.x).collect();
        upright.sort_by(f64::total_cmp);
        across.push(upright);
        part.remove(sketch);
    }
    // The outer edges go outward either way, and the one between them to the one or to the other side.
    let [first, second] = [&across[0], &across[1]];
    assert!(near(first[0], second[0]) && near(first[2], second[2]), "{across:?}");
    assert!(near((first[1] - second[1]).abs(), 1.0), "{across:?}");
    assert!(
        near(first[2] - first[0], PI * SLOT_RADIUS + SLOT_LENGTH + 1.0),
        "{across:?}"
    );
}

#[test]
fn convert_lays_a_face_and_a_vertex_into_the_flat_sharing_the_points_of_the_vertices() {
    let (mut part, at, faces) = rounded_block(1.0);
    let lid = faces[0].clone();
    let corners = corners_of(&part, at, &lid);
    let origin = middle_of(&part, at, &lid, 0);
    let edits = [derivation(DerivationKind::Convert, vec![lid.clone()])];
    let (sketch, _) = surface_sketch(&mut part, faces.to_vec(), origin, &edits).expect("converts");
    let (entities, points) = yielded(&part, sketch);
    // The lid is planar and lies flat as it is: four lines around it, joined at its four corners.
    assert_eq!(entities.len(), 4, "{entities:?}");
    assert!(entities.iter().all(|(_, g, _)| matches!(g, EntityGeometry::Line(_))));
    assert_eq!(points.len(), 4, "{points:?}");
    for (name, at) in &points {
        let (_, corner) = corners
            .iter()
            .find(|(vertex, _)| name.to_text().contains(&vertex.to_text()))
            .expect("a point named after its Vertex");
        let image = on_surface(&part, sketch, at.xy());
        assert!(image.coincides(*corner, CARRIED), "{image:?} against {corner:?}");
    }
    // A Vertex alone: the point of its image.
    part.remove(sketch);
    let state = part.state_after(at).expect("computed");
    let (vertex, corner) = &corners[0];
    let source = Reference::new(state, vertex.clone()).expect("the Vertex");
    let origin = middle_of(&part, at, &lid, 0);
    let edits = [derivation(DerivationKind::Convert, vec![source])];
    let (sketch, _) = surface_sketch(&mut part, faces.to_vec(), origin, &edits).expect("converts");
    let (_, points) = yielded(&part, sketch);
    assert_eq!(points.len(), 1);
    assert!(on_surface(&part, sketch, points[0].1.xy()).coincides(*corner, CARRIED));
}

#[test]
fn convert_refuses_what_does_not_lie_on_the_faces() {
    let (mut part, at, faces) = rounded_block(1.0);
    let state = part.state_after(at).expect("computed").clone();
    // The bottom of the block, an Edge and a Vertex of it away from the side, and the rectangle the block was
    // extruded from and its region, which lie in a plane under the block.
    let bottom = face_reference(&part, at, Token::Start);
    let Some(Located::Face(floor)) = state.locate(bottom.name()) else {
        panic!("the bottom")
    };
    let Some(Located::Face(side)) = state.locate(faces[2].name()) else {
        panic!("the side")
    };
    let away = state
        .world()
        .face(floor)
        .lanes()
        .map(|lane| lane.edge())
        .find(|edge| edge.lanes().all(|lane| lane.face().id() != side))
        .expect("an Edge of the bottom away from the side");
    let corner = away
        .start()
        .into_iter()
        .chain(away.end())
        .find(|v| v.faces().all(|f| f.id() != side))
        .expect("a Vertex away from the side");
    let edge = Reference::new(&state, away.name().expect("named").clone()).expect("the Edge");
    let vertex = Reference::new(&state, corner.name().expect("named").clone()).expect("the Vertex");
    let rectangle = solved_sketch(&part, 0);
    let (_, line) = rectangle.entities().next().expect("a line of the rectangle");
    let line = reference_to(&part, 0, &line.name);
    let region = crate::tests::region_reference(&part, 0, 0);
    for source in [bottom, edge, vertex, line, region] {
        let origin = middle_of(&part, at, &faces[0], 0);
        let edits = [derivation(DerivationKind::Convert, vec![source.clone()])];
        let error = surface_sketch(&mut part, faces.to_vec(), origin, &edits).expect_err("not on the Faces");
        assert!(
            matches!(&error, FeatureError::Sketch(SketchError::NotOnFaces(name)) if name == source.name()),
            "{error:?} for {source:?}"
        );
        part.remove(part.features().len() - 1);
    }
}

#[test]
fn pierce_and_silhouette_need_a_plane_in_space() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let lid = face_reference(&part, at, Token::End);
    for kind in [DerivationKind::Intersection, DerivationKind::Silhouette] {
        let origin = middle_of(&part, at, &mantle, 0);
        let edits = [derivation(kind, vec![lid.clone()])];
        let error = surface_sketch(&mut part, vec![mantle.clone()], origin, &edits).expect_err("no plane");
        assert!(
            matches!(error, FeatureError::Sketch(SketchError::PlanarOnly(None))),
            "{error:?}"
        );
        part.remove(part.features().len() - 1);
    }
}

#[test]
fn convert_lays_a_curve_and_a_point_of_another_surface_sketch_on_the_same_faces_into_the_flat() {
    let (a, b) = (Vec2::new(-1.0, -1.0), Vec2::new(2.0, 1.0));
    let (mut part, first, names) = on_mantle(&line_edits(a, b));
    let at = first - 1;
    let mantle = face_reference(&part, at, Token::Side);
    let (start, end) = (image_of(&part, first, a), image_of(&part, first, b));
    // A second sketch with its origin elsewhere on the mantle: its flat is moved against the first.
    let origin = place_off_middle(&part, at, &mantle, 0, Vec2::new(0.7, 0.3));
    let sources = vec![
        reference_to(&part, first, &names[2][0]),
        reference_to(&part, first, &names[0][0]),
    ];
    let edits = [derivation(DerivationKind::Convert, sources)];
    let (second, _) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("converts");
    let (entities, points) = yielded(&part, second);
    assert_eq!(entities.len(), 1, "{entities:?}");
    let (_, geometry, line) = &entities[0];
    assert!(
        matches!(geometry, EntityGeometry::Line(_)),
        "a line of one flat is a line of the other"
    );
    assert!(near(length(&line.curve, line.t0, line.t1), (b - a).length()));
    let ends = [line.curve.eval(line.t0), line.curve.eval(line.t1)];
    for (flat, space) in ends.iter().zip([start, end]) {
        assert!(image_of(&part, second, flat.xy()).coincides(space, CARRIED));
    }
    // The start of the line and the point converted with it are one point.
    assert_eq!(points.len(), 2, "{points:?}");
}

#[test]
fn a_curve_of_another_surface_sketch_goes_on_across_the_turns_of_the_flat() {
    // A line nearly once around the wall of a slot, from the middle of one Face across the others: a piece on every
    // Face it crosses, which the second sketch, its origin on another Face, lays one after the other, the later ones a
    // turn on from the earlier.
    let (mut part, at, wall) = crate::surface_sketch_tests::slot();
    let around = 2.0 * crate::surface_sketch_tests::SLOT_LENGTH + 2.0 * PI * crate::surface_sketch_tests::SLOT_RADIUS;
    let origin = middle_of(&part, at, &wall[0], 0);
    let (a, b) = (Vec2::new(0.0, 0.5), Vec2::new(around - 1.0, 0.5));
    let (first, names) = surface_sketch(&mut part, wall.clone(), origin, &line_edits(a, b)).expect("lies flat");
    let (start, end) = (image_of(&part, first, a), image_of(&part, first, b));
    let origin = middle_of(&part, at, &wall[2], 2);
    let edits = [derivation(
        DerivationKind::Convert,
        vec![reference_to(&part, first, &names[2][0])],
    )];
    let (second, _) = surface_sketch(&mut part, wall, origin, &edits).expect("converts");
    let (entities, points) = yielded(&part, second);
    assert_eq!(entities.len(), 5, "across four Edges: {entities:?}");
    let total: f64 = entities.iter().map(|(_, _, c)| length(&c.curve, c.t0, c.t1)).sum();
    assert!(near(total, (b - a).length()), "{total}");
    // One line, its pieces joined where they cross the Edges of the wall.
    let corners = points
        .iter()
        .filter(|(name, _)| name.to_text().contains("Corner("))
        .count();
    assert_eq!(corners, 4, "{points:?}");
    let ends: Vec<Vec3> = entities
        .iter()
        .flat_map(|(_, _, c)| [c.curve.eval(c.t0), c.curve.eval(c.t1)])
        .collect();
    let (first_start, last_end) = (ends[0], ends[ends.len() - 1]);
    assert!(
        near((last_end - first_start).length(), (b - a).length()),
        "{first_start:?} {last_end:?}"
    );
    assert!(image_of(&part, second, first_start.xy()).coincides(start, CARRIED));
    assert!(image_of(&part, second, last_end.xy()).coincides(end, CARRIED));
}

#[test]
fn a_curve_of_another_surface_sketch_across_edges_comes_as_a_chain() {
    let (mut part, first, names, target) = across_round();
    let at = part.features().len() - 2;
    let (start, end) = (image_of(&part, first, Vec2::ZERO), image_of(&part, first, target));
    let state = part.state_after(first).expect("computed");
    let entry = state.sketch(part.features()[first].name()).expect("the sketch");
    let placement = match &part.features()[first] {
        Feature::Sketch(sketch) => sketch.placement().clone(),
        other => panic!("a sketch, got {other:?}"),
    };
    let SketchPlacement::Faces { faces, .. } = placement else {
        panic!("a Surface Sketch")
    };
    assert!(entry.faces().is_some());
    // The second sketch has its origin in the middle of the side.
    let origin = middle_of(&part, at, &faces[2], 2);
    let edits = [derivation(
        DerivationKind::Convert,
        vec![reference_to(&part, first, &names[2][0])],
    )];
    let (second, _) = surface_sketch(&mut part, faces.clone(), origin, &edits).expect("converts");
    let (entities, points) = yielded(&part, second);
    let kinds: Vec<bool> = entities
        .iter()
        .map(|(_, g, _)| matches!(g, EntityGeometry::Line(_)))
        .collect();
    assert_eq!(kinds.len(), 3, "{entities:?}");
    let total: f64 = entities.iter().map(|(_, _, c)| length(&c.curve, c.t0, c.t1)).sum();
    assert!(near(total, target.length()), "{total}");
    let corners = points
        .iter()
        .filter(|(name, _)| name.to_text().contains("Corner("))
        .count();
    assert_eq!(corners, 2, "{points:?}");
    let images: Vec<Vec3> = points.iter().map(|(_, p)| image_of(&part, second, p.xy())).collect();
    for space in [start, end] {
        assert!(
            images.iter().any(|p| p.coincides(space, CARRIED)),
            "{space:?} among {images:?}"
        );
    }
    // Onto the lid alone the line leaves the Faces of the second sketch: it is not on them.
    part.remove(second);
    let origin = middle_of(&part, at, &faces[0], 0);
    let edits = [derivation(
        DerivationKind::Convert,
        vec![reference_to(&part, first, &names[2][0])],
    )];
    let error = surface_sketch(&mut part, vec![faces[0].clone()], origin, &edits).expect_err("not on the lid alone");
    assert!(
        matches!(&error, FeatureError::Sketch(SketchError::NotOnFaces(name)) if *name == names[2][0]),
        "{error:?}"
    );
}

#[test]
fn convert_into_a_surface_sketch_refuses_a_curve_that_leaves_the_faces_of_its_own_sketch() {
    let (mut part, first, names) = on_mantle(&line_edits(Vec2::new(0.0, 1.0), Vec2::new(0.0, HEIGHT)));
    let at = first - 1;
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let edits = [derivation(
        DerivationKind::Convert,
        vec![reference_to(&part, first, &names[2][0])],
    )];
    let error = surface_sketch(&mut part, vec![mantle], origin, &edits).expect_err("leaves the mantle");
    assert!(
        matches!(&error, FeatureError::Sketch(SketchError::LeavesFaces(name)) if *name == names[2][0]),
        "{error:?}"
    );
}

/// The radius of the sphere of [`ogive`].
const OGIVE_RADIUS: f64 = 10.0;
/// The radius of the tube of the torus of [`ogive`], within [`OGIVE_RADIUS`] so that the torus bends more than the
/// sphere.
const OGIVE_TUBE: f64 = 8.0;
/// The angle of the profile of [`ogive`] from the equator up to the circle where the sphere passes into the torus, in
/// degrees.
const OGIVE_JOIN: f64 = 30.0;
/// The angle of the profile of [`ogive`] about the centre of the tube up to its top, in degrees.
const OGIVE_TOP: f64 = 50.0;
/// The angle [`ogive`] revolves its profile by: narrow, so that the two Faces lie flat with little strain and quickly.
const OGIVE_TURN: f64 = PI / 12.0;

/// A part of double curvature in two Faces: on Top, the arc of a circle of radius [`OGIVE_RADIUS`] about the origin
/// from the x axis up to [`OGIVE_JOIN`], going on tangentially into the arc of radius [`OGIVE_TUBE`] about the centre
/// on the same radius up to [`OGIVE_TOP`] about that centre, closed by lines to the y axis and back along it, revolved
/// by [`OGIVE_TURN`] about the y axis. A zone of a sphere and a zone of a torus, joined smoothly along an arc of a
/// circle: the part, the index of the revolution, the two curved Faces (the sphere first) and the Edge between them.
fn ogive() -> (Part, usize, [Reference; 2], Reference) {
    let polar = |center: Vec2, radius: f64, degrees: f64| {
        let (sin, cos) = pm_numerics::sin_cos(degrees * PI / 180.0);
        center + Vec2::new(radius * cos, radius * sin)
    };
    let tube = polar(Vec2::ZERO, OGIVE_RADIUS - OGIVE_TUBE, OGIVE_JOIN);
    let top = polar(tube, OGIVE_TUBE, OGIVE_TOP);
    let corners = [
        Vec2::ZERO,
        Vec2::new(OGIVE_RADIUS, 0.0),
        polar(Vec2::ZERO, OGIVE_RADIUS, OGIVE_JOIN / 2.0),
        polar(Vec2::ZERO, OGIVE_RADIUS, OGIVE_JOIN),
        tube,
        polar(tube, OGIVE_TUBE, (OGIVE_JOIN + OGIVE_TOP) / 2.0),
        top,
        Vec2::new(0.0, top.y),
    ];
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|c| SketchEdit::AddPoint {
            position: c.with_z(0.0),
        })
        .collect();
    let line = |start, end| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(pm_sketch::LineEntity {
            start: crate::tests::created(start),
            end: crate::tests::created(end),
        }),
        construction: false,
    };
    let arc = |center, start, mid, end| SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(pm_sketch::ArcEntity {
            center: crate::tests::created(center),
            start: crate::tests::created(start),
            mid: crate::tests::created(mid),
            end: crate::tests::created(end),
        }),
        construction: false,
    };
    edits.extend([line(0, 1), arc(0, 1, 2, 3), arc(4, 3, 5, 6), line(6, 7), line(7, 0)]);
    let mut part = Part::new(std::sync::Arc::new(crate::tests::Collect::default()));
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let axis = Name::numbered(Some(part.features()[profile].name().clone()), Token::Line, 3);
    let axis = reference_to(&part, profile, &axis);
    let name = part.new_feature_name(Token::Revolve);
    let at = part.insert(Feature::Revolve(crate::RevolveFeature::new(
        name,
        vec![crate::tests::region_reference(&part, profile, 0)],
        axis,
        crate::RevolveExtent::OneSide(OGIVE_TURN),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(at).expect("revolves");
    let state = part.state_after(at).expect("computed");
    let face_on = |sphere: bool| {
        state
            .world()
            .faces()
            .iter()
            .find(|(_, f)| match f.surface() {
                pm_geometry::Surface::Sphere(_) => sphere,
                pm_geometry::Surface::Torus(_) => !sphere,
                _ => false,
            })
            .map(|(id, _)| id)
            .expect("a Face on the sphere and one on the torus")
    };
    let (sphere, torus) = (face_on(true), face_on(false));
    let join = state
        .world()
        .face(sphere)
        .lanes()
        .find(|lane| lane.partner().is_some_and(|other| other.face().id() == torus))
        .map(|lane| lane.edge())
        .expect("the sphere and the torus share an Edge");
    let reference = |name: &Name| Reference::new(state, name.clone()).expect("in the state");
    let faces = [sphere, torus].map(|f| reference(state.world().face(f).name()));
    let join = reference(join.name().expect("named"));
    (part, at, faces, join)
}

/// The Edge of `reference` in the state after `at`.
fn edge_in(part: &Part, at: usize, reference: &Reference) -> pm_topology::EdgeId {
    match part.state_after(at).expect("computed").locate(reference.name()) {
        Some(Located::Edge(edge)) => edge,
        other => panic!("an Edge, found {other:?}"),
    }
}

#[test]
fn an_edge_converted_between_two_strained_faces_is_its_own_image_and_lies_on_its_edge() {
    let (mut part, at, faces, join) = ogive();
    let origin = middle_of(&part, at, &faces[0], 0);
    let edits = [derivation(DerivationKind::Convert, vec![join.clone()])];
    let (sketch, _) = surface_sketch(&mut part, faces.to_vec(), origin, &edits).expect("converts");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    assert!(
        entry.faces().expect("on Faces").flattening().largest_change().is_some(),
        "the sphere and the torus lie flat strained"
    );
    let edge = state.world().edge(edge_in(&part, sketch, &join));
    // The Edge comes into the flat as a fixed curve, fitted, that keeps the Edge: its image is the Curve of the Edge
    // over its range.
    let (entities, _) = yielded(&part, sketch);
    assert_eq!(entities.len(), 1, "{entities:?}");
    let (name, geometry, curve) = &entities[0];
    let kept = geometry.curve_on_faces().expect("the fixed curve keeps the Edge");
    assert_eq!(kept.edge.as_ref(), Some(join.name()));
    let image = entry
        .place()
        .whole_image(&curve.curve, Some(kept), curve.t0, curve.t1, name)
        .expect("on the Faces");
    assert_eq!(image.len(), 1);
    assert!(
        is_curve_over(&image[0], edge.curve(), (edge.t0(), edge.t1())),
        "{:?} against the Edge",
        image[0]
    );
    // The image of its curve in the flat, the general case, lies on the Edge within the accuracy of the flattening.
    for (piece, a, b) in entry
        .place()
        .whole_image(&curve.curve, None, curve.t0, curve.t1, name)
        .expect("on the Faces")
    {
        for k in 0..=8 {
            let p = piece.eval(a + (b - a) * f64::from(k) / 8.0);
            let (_, off) = edge.curve().project(p, edge.t0(), edge.t1());
            assert!(off < CARRIED, "{p:?} off the Edge by {off}");
        }
    }
    // It lies on the Edge between the two Faces: it bounds them as two regions, and splits nothing.
    assert_eq!(entry.regions_on_faces().expect("on Faces").regions().len(), 2);
    let error = crate::split_line_tests::split_line(&mut part, sketch).expect_err("lies on an Edge");
    assert!(
        matches!(
            error,
            FeatureError::Parameter(crate::ParameterError::NothingSplit { .. })
        ),
        "{error:?}"
    );
}

/// The image in space of the curve the Convert of the sketch at `sketch` yields, in one piece: with the Curve on the
/// Faces it keeps.
fn converted_image(part: &Part, sketch: usize) -> (Curve, f64, f64) {
    let solved = solved_sketch(part, sketch);
    let (derivation, _) = solved
        .derivations()
        .find(|(_, d)| d.kind == DerivationKind::Convert)
        .expect("the conversion");
    let (e, entity) = solved
        .entities()
        .find(|(_, e)| e.derivations.contains(&derivation))
        .expect("the converted curve");
    let curve = solved.entity_curve(e).expect("solved").expect("a curve");
    let state = part.state_after(sketch).expect("computed");
    let mut image = state
        .sketch(part.features()[sketch].name())
        .expect("the sketch")
        .place()
        .whole_image(
            &curve.curve,
            entity.geometry.curve_on_faces(),
            curve.t0,
            curve.t1,
            &entity.name,
        )
        .expect("on the Faces");
    assert_eq!(image.len(), 1, "{image:?}");
    image.pop().expect("one piece")
}

#[test]
fn a_converted_edge_of_a_strained_face_is_its_image_also_when_its_sketch_is_read_back_without_it() {
    // The rim of the dome, which lies flat strained, converted on the dome: the fixed curve keeps the rim, which is its
    // image. A file keeps the fixed curves of a sketch but not the Curves on the Faces they keep: read back so, the
    // sketch yields them again when it regenerates.
    let (mut part, at, dome) = crate::surface_sketch_tests::dome();
    let state = part.state_after(at).expect("computed");
    let Some(Located::Face(face)) = state.locate(dome.name()) else {
        panic!("the dome")
    };
    let rim = state
        .world()
        .face(face)
        .lanes()
        .map(|lane| lane.edge())
        .find(|edge| matches!(edge.curve(), Curve::Circle(_)))
        .expect("the rim");
    let (curve, range) = (rim.curve().clone(), (rim.t0(), rim.t1()));
    let rim = reference_to(&part, at, rim.name().expect("named"));
    let origin = middle_of(&part, at, &dome, 0);
    let edits = [derivation(DerivationKind::Convert, vec![rim])];
    let (sketch, _) = surface_sketch(&mut part, vec![dome], origin, &edits).expect("converts");
    let before = converted_image(&part, sketch);
    assert!(is_curve_over(&before, &curve, range), "{before:?}");
    // The sketch as a file reads it back: without a Curve on the Faces.
    let Feature::Sketch(feature) = &part.features()[sketch] else {
        panic!("a sketch")
    };
    let mut content = feature.sketch().content();
    for entity in &mut content.entities {
        if let EntityGeometry::FixedCurve(fixed) = &mut entity.geometry {
            fixed.on_faces = None;
        }
    }
    let read =
        Sketch::from_content(feature.sketch().name().clone(), *feature.sketch().frame(), content).expect("reads back");
    let read = SketchFeature::placed(feature.header().name().clone(), feature.placement().clone(), read);
    part.replace(sketch, Feature::Sketch(read));
    part.regenerate(sketch).expect("regenerates");
    assert_eq!(converted_image(&part, sketch), before);
    // It lies on the rim, an Edge of the dome: it splits nothing.
    let error = crate::split_line_tests::split_line(&mut part, sketch).expect_err("lies on an Edge");
    assert!(
        matches!(
            error,
            FeatureError::Parameter(crate::ParameterError::NothingSplit { .. })
        ),
        "{error:?}"
    );
}
