//! Tests of what other features take from a Surface Sketch: Convert and Pierce take the images of its curves and
//! points, a curve across Edges as a chain of pieces; a sweep follows the image of a path and a loft the image of a
//! guide; whatever leaves the Faces is refused where it is taken whole.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_geometry::{Curve, CurveEval, Frame, JointKind};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Transform, Vec2, Vec3};
use pm_sketch::{DerivationKind, Derived, EntityGeometry, Sketch, SketchEdit, SketchError, SketchObject, SketchSpace};

use crate::loft_tests::above_top;
use crate::prelude::*;
use crate::surface_sketch_tests::{
    CARRIED, HEIGHT, RADIUS, cylinder, from_axis, length, line_edits, middle_of, rounded_block, surface_sketch,
};
use crate::tests::{circle, face_reference, near, sketch_on, solved_sketch};
use crate::tool::{ProfileResult, ToolOperation};
use crate::{
    BasePlane, Feature, FeatureError, LoftFeature, LoftPoints, Part, PlaneChoice, SketchFeature, SurfacePlacement,
    SweepFeature, resolve_faces,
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
    let pieces: Vec<_> = converted.entities().filter(|(_, e)| e.derivation.is_some()).collect();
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
        .filter(|(_, e)| e.derivation.is_some())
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
    let image = entry.place().path_in_space(&path).expect("on the Faces");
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
    let back = entry.place().path_in_space(&path.reversed()).expect("on the Faces");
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
