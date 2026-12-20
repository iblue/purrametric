//! Tests of the Extrude of a Surface Sketch: the pieces of its Faces under its regions thickened along their normals,
//! raised, sunk, as a body of their own, and the options that need a plane and the region inside a closed curve through
//! a pole, which it refuses.

use pm_analysis::prelude::*;
use pm_naming::{NameBody, Reference, Token};
use pm_numerics::LINEAR_RESOLUTION;
use pm_operations::ThickenError;
use pm_sketch::SketchError;

use crate::surface_sketch_tests::{DOME_RADIUS, RADIUS, dome, pole_of_dome, sketch_on_cylinder, surface_sketch};
use crate::tool::{ProfileResult, ToolOperation};
use crate::{
    Draft, EndCondition, ExtrudeExtent, ExtrudeFeature, ExtrudeStart, Feature, FeatureError, FeaturesReference,
    OperationError, OperationKind, ParameterError, Part,
};

/// The depth of the extrusions, below the radius of the cylinder of [`sketch_on_cylinder`].
const DEPTH: f64 = 0.5;

/// The relative accuracy of a volume: the side faces of a thickened piece are fitted within the accuracy of the fits.
const VOLUME_ACCURACY: f64 = 1e-4;

/// The reference to the disc the circle of the Surface Sketch at `sketch` cuts from the mantle: of its two regions the
/// one with fewer bounds, the circle alone.
fn disc(part: &Part, sketch: usize) -> Reference {
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let regions = entry.regions_on_faces().expect("on Faces").regions();
    let disc = regions.iter().min_by_key(|r| r.bounds.len()).expect("two regions");
    Reference::new(state, disc.name.clone()).expect("the disc exists")
}

/// Inserts an Extrude of `region` with `extent`, reversed where `flip`, by `operation`, with `edit` applied to it, and
/// regenerates it: its index, or the error.
fn extrude_with(
    part: &mut Part,
    region: Reference,
    extent: ExtrudeExtent,
    flip: bool,
    operation: ToolOperation,
    edit: impl FnOnce(ExtrudeFeature) -> ExtrudeFeature,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Extrude);
    let feature = ExtrudeFeature::new(name, vec![region], extent, flip, ProfileResult::Solid(operation));
    let at = part.insert(Feature::Extrude(edit(feature)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The extent of one side `depth` long.
fn blind(depth: f64) -> ExtrudeExtent {
    ExtrudeExtent::OneSide(EndCondition::Blind(depth))
}

/// The volumes of the bodies of the state after `at`, ascending.
fn volumes(part: &Part, at: usize) -> Vec<f64> {
    let world = part.state_after(at).expect("computed").world();
    let mut found: Vec<f64> = world
        .bodies()
        .iter()
        .map(|(id, _)| {
            world
                .body(id)
                .mass_properties(LINEAR_RESOLUTION)
                .expect("converges")
                .volume
        })
        .collect();
    found.sort_by(f64::total_cmp);
    found
}

/// Whether `a` and `b` agree within [`VOLUME_ACCURACY`] of `b`.
fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= VOLUME_ACCURACY * b.abs()
}

/// The signed volume of the piece of the mantle under the disc of area π thickened by `d` outwards (d > 0) or inwards
/// (d < 0): the area grows with the distance s from the axis as (R + s) / R, so ∫ A (1 + s / R) ds = A (d + d² / 2R).
fn shell(d: f64) -> f64 {
    std::f64::consts::PI * (d + d * d / (2.0 * RADIUS))
}

#[test]
fn a_region_raised_sunk_or_made_a_body_is_the_piece_of_the_mantle_thickened() {
    let (part, sketch, names) = sketch_on_cylinder();
    let before = volumes(&part, sketch)[0];
    // Raised: the thickened disc united with the cylinder.
    let mut raised = part.clone();
    let region = disc(&raised, sketch);
    let at = extrude_with(&mut raised, region, blind(DEPTH), false, ToolOperation::NewBody, |f| f)
        .expect("a body of its own");
    let found = volumes(&raised, at);
    assert_eq!(found.len(), 2);
    assert!(close(found[0], shell(DEPTH)), "{found:?} against {}", shell(DEPTH));
    // Its faces: the end at the depth after the region, the start on the mantle, a side after the circle.
    let state = raised.state_after(at).expect("computed");
    let extrude = raised.features()[at].name();
    let circle = &names[1][0];
    let mut roles: Vec<(Token, bool)> = state
        .world()
        .faces()
        .iter()
        .filter_map(|(_, face)| match face.name().stem().body() {
            NameBody::Created { creator, role, sources } if creator == extrude => {
                Some((*role, sources.contains(circle)))
            }
            _ => None,
        })
        .collect();
    roles.sort();
    roles.dedup();
    assert_eq!(
        roles,
        vec![(Token::Side, true), (Token::Start, false), (Token::End, false)]
    );
    let cylinder = crate::tests::body_reference(&part, sketch);
    for (operation, flip, change) in [
        (ToolOperation::Add(vec![cylinder.clone()]), false, shell(DEPTH)),
        (ToolOperation::Remove(vec![cylinder.clone()]), true, shell(-DEPTH)),
    ] {
        let mut part = part.clone();
        let region = disc(&part, sketch);
        let at = extrude_with(&mut part, region, blind(DEPTH), flip, operation, |f| f).expect("extrudes");
        let found = volumes(&part, at);
        assert_eq!(found.len(), 1, "one body");
        assert!(
            close(found[0] - before, change),
            "{} against {change}",
            found[0] - before
        );
    }
}

#[test]
fn a_region_intersected_with_its_body_into_the_material_leaves_the_piece_of_the_mantle_thickened_inwards() {
    // Into the material the thickened disc lies inside the cylinder, so of the cylinder remains that piece.
    let (mut part, sketch, _) = sketch_on_cylinder();
    let cylinder = crate::tests::body_reference(&part, sketch);
    let region = disc(&part, sketch);
    let at = extrude_with(
        &mut part,
        region,
        blind(DEPTH),
        true,
        ToolOperation::Intersect(vec![cylinder]),
        |f| f,
    )
    .expect("intersects");
    let found = volumes(&part, at);
    assert_eq!(found.len(), 1, "one body");
    assert!(close(found[0], -shell(-DEPTH)), "{found:?} against {}", -shell(-DEPTH));
}

#[test]
fn the_options_that_need_a_plane_and_a_depth_that_is_no_length_are_refused() {
    let (mut part, sketch, _) = sketch_on_cylinder();
    let sketch_name = part.features()[sketch].name().clone();
    let planar_only = |error: FeatureError| matches!(error, FeatureError::Sketch(SketchError::PlanarOnly(Some(ref name))) if *name == sketch_name);
    let new = || ToolOperation::NewBody;
    let two_sides = ExtrudeExtent::TwoSides {
        first: EndCondition::Blind(DEPTH),
        second: EndCondition::Blind(DEPTH),
    };
    for (extent, edit) in [
        (
            two_sides,
            Box::new(|f| f) as Box<dyn FnOnce(ExtrudeFeature) -> ExtrudeFeature>,
        ),
        (ExtrudeExtent::Symmetric(DEPTH), Box::new(|f| f)),
        (
            blind(DEPTH),
            Box::new(|f: ExtrudeFeature| f.with_start(ExtrudeStart::Offset(1.0))),
        ),
        (
            blind(DEPTH),
            Box::new(|f: ExtrudeFeature| {
                f.with_drafts(
                    Some(Draft {
                        angle: 0.1,
                        outward: false,
                    }),
                    None,
                )
            }),
        ),
    ] {
        let region = disc(&part, sketch);
        let error = extrude_with(&mut part, region, extent, false, new(), edit).expect_err("needs a plane");
        assert!(planar_only(error.clone()), "{error:?}");
        part.remove(part.features().len() - 1);
    }
    let region = disc(&part, sketch);
    let error = extrude_with(&mut part, region, blind(-DEPTH), false, new(), |f| f).expect_err("no length");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::LengthNotPositive { .. })),
        "{error:?}"
    );
}

#[test]
fn a_depth_into_the_material_beyond_the_radius_collapses() {
    let (mut part, sketch, _) = sketch_on_cylinder();
    let region = disc(&part, sketch);
    let error = extrude_with(
        &mut part,
        region,
        blind(RADIUS + DEPTH),
        true,
        ToolOperation::NewBody,
        |f| f,
    )
    .expect_err("collapses");
    assert!(
        matches!(&error, FeatureError::Operation(failure) if failure.operation == OperationKind::Thicken),
        "{error:?}"
    );
}

/// The edits of the closed polygon through `corners` of the flat: its points, then the lines between them in order.
fn polygon(corners: &[(f64, f64)]) -> Vec<pm_sketch::SketchEdit> {
    let n = corners.len();
    let mut edits: Vec<pm_sketch::SketchEdit> = corners
        .iter()
        .map(|&(x, y)| pm_sketch::SketchEdit::AddPoint {
            position: pm_numerics::Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.extend((0..n).map(|i| pm_sketch::SketchEdit::AddEntity {
        geometry: pm_sketch::EntityGeometry::Line(pm_sketch::LineEntity {
            start: crate::tests::created(i),
            end: crate::tests::created((i + 1) % n),
        }),
        construction: false,
    }));
    edits
}

/// The reference to the region of the Surface Sketch at `sketch` bounded by the most entities.
fn most_bounded(part: &Part, sketch: usize) -> Reference {
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let regions = entry.regions_on_faces().expect("on Faces").regions();
    let region = regions.iter().max_by_key(|r| r.bounds.len()).expect("regions");
    Reference::new(state, region.name.clone()).expect("the region exists")
}

#[test]
fn a_polygon_is_raised_with_its_corners_and_a_region_across_a_join_is_one_tool() {
    use crate::surface_sketch_tests::{cylinder, middle_of, slot, surface_sketch};
    use crate::tests::face_reference;
    // A rectangle of 2 by 1 on the mantle: raised, it adds the thickened piece of area 2.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let corners = [(-1.0, -0.5), (1.0, -0.5), (1.0, 0.5), (-1.0, 0.5)];
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &polygon(&corners)).expect("lies flat");
    let before = volumes(&part, sketch)[0];
    let cylinder = crate::tests::body_reference(&part, sketch);
    // The rectangle, and the rest of the mantle around it, bounded by the rims as well: its rims are rings closed at
    // the point where their curves of the boundary start and end.
    let mantle_area = 2.0 * std::f64::consts::PI * RADIUS * crate::surface_sketch_tests::HEIGHT;
    for (region, area) in [
        (disc(&part, sketch), 2.0),
        (most_bounded(&part, sketch), mantle_area - 2.0),
    ] {
        let mut raised = part.clone();
        let add = ToolOperation::Add(vec![cylinder.clone()]);
        let at = extrude_with(&mut raised, region, blind(DEPTH), false, add, |f| f).expect("raised");
        let change = volumes(&raised, at)[0] - before;
        let expected = area / std::f64::consts::PI * shell(DEPTH);
        assert!(close(change, expected), "{change} against {expected}");
    }
    // A rectangle across an Edge of the wall of a slot, between a plane and a half cylinder: one region on two Faces,
    // one sheet, one tool of its own.
    let (mut part, at, wall) = slot();
    let origin = middle_of(&part, at, &wall[0], 0);
    let corners = [(-1.0, -1.0), (5.0, -1.0), (5.0, 1.0), (-1.0, 1.0)];
    let (sketch, _) = surface_sketch(&mut part, wall, origin, &polygon(&corners)).expect("lies flat");
    let region = most_bounded(&part, sketch);
    let at = extrude_with(&mut part, region, blind(DEPTH), false, ToolOperation::NewBody, |f| f).expect("a body");
    let found = volumes(&part, at);
    assert_eq!(found.len(), 2, "the slot and the tool");
    assert!(found[0] > 0.0 && found[0] < found[1], "{found:?}");
}

#[test]
fn the_depth_lies_on_the_region_along_the_normal_the_way_it_goes() {
    // The disc on the mantle: the depth starts on the mantle, at the distance R from the axis, and grows outwards; with
    // Reverse, inwards.
    let (mut part, sketch, _) = sketch_on_cylinder();
    for flip in [false, true] {
        let region = disc(&part, sketch);
        let at = extrude_with(&mut part, region, blind(DEPTH), flip, ToolOperation::NewBody, |f| f).expect("a body");
        let locations = crate::tests::locations_at(&part, at);
        let [location] = &locations[..] else {
            panic!("one depth: {locations:?}")
        };
        assert_eq!(location.parameter, crate::FeatureParameter::Extent);
        let crate::ParameterGeometry::Linear { frame, rate } = location.geometry else {
            panic!("a length")
        };
        let radial = |p: pm_numerics::Vec3| pm_numerics::Vec2::new(p.x, p.y);
        assert!((radial(frame.origin()).length() - RADIUS).abs() < 1e-9, "{frame:?}");
        let outwards = radial(frame.x()).dot(radial(frame.origin())) / RADIUS;
        assert!((outwards - if flip { -1.0 } else { 1.0 }).abs() < 1e-9, "{frame:?}");
        assert_eq!(rate, 1.0);
        part.remove(at);
    }
}

#[test]
fn a_closed_curve_through_the_pole_of_a_dome_runs_from_a_vertex_there_around_to_it_and_has_no_side() {
    // An ellipse of 1.5 by 0.5 whose flat side touches the pole of the dome, the origin of the Surface Sketch. Its one
    // piece starts and ends at the pole, where the parameters of the sphere jump: its curve in the parameter plane does
    // not repeat over its range, so its Edge is no ring but runs from a Vertex at the pole around to it.
    let (mut part, at, dome) = dome();
    let (pole, _) = pole_of_dome(&part, at, &dome);
    let (sketch, _) = surface_sketch(&mut part, vec![dome], pole, &crate::tests::ellipse(0.0, 0.5, 1.5, 0.5))
        .expect("the ellipse lies on the dome");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let regions = entry.regions_on_faces().expect("on Faces");
    assert_eq!(regions.regions().len(), 2);
    let world = regions.world();
    let inside = regions
        .regions()
        .iter()
        .min_by_key(|r| r.bounds.len())
        .expect("two regions");
    let [(face, _)] = inside.faces[..] else {
        panic!("one Face: {:?}", inside.faces)
    };
    let lanes: Vec<_> = world.face(face).lanes().map(|lane| lane.edge()).collect();
    let [edge] = lanes[..] else {
        panic!("one Lane: {}", lanes.len())
    };
    let vertex = edge.start().expect("a Vertex");
    assert_eq!(edge.end().map(|v| v.id()), Some(vertex.id()));
    let top = pm_numerics::Vec3::new(0.0, DOME_RADIUS, 0.0);
    assert!(vertex.point().coincides(top, LINEAR_RESOLUTION), "{:?}", vertex.point());
    assert!(!edge.repeats_over_range());
    // The Face inside closes at the pole by its move along it: with the Faces outside it is the hemisphere.
    let area: f64 = regions
        .regions()
        .iter()
        .flat_map(|r| &r.faces)
        .map(|&(f, _)| world.face(f).area().expect("converges"))
        .sum();
    let hemisphere = 2.0 * std::f64::consts::PI * DOME_RADIUS * DOME_RADIUS;
    assert!(close(area, hemisphere), "{area} against {hemisphere}");

    // The side of the Edge would be closed at both ends by the one line between the images of its Vertex: Thicken
    // refuses it, as a body of its own and added to the dome.
    let body = crate::tests::body_reference(&part, at);
    for operation in [ToolOperation::NewBody, ToolOperation::Add(vec![body])] {
        let mut part = part.clone();
        let region = disc(&part, sketch);
        let error = extrude_with(&mut part, region, blind(DEPTH), false, operation, |f| f).expect_err("no side");
        assert!(
            matches!(
                &error,
                FeatureError::Operation(failure)
                    if matches!(failure.error, OperationError::Thicken(ThickenError::SideFails(_)))
            ),
            "{error:?}"
        );
    }
}
