//! Tests of the Extrude of a Surface Sketch: the pieces of its Faces under its regions thickened along their normals,
//! raised, sunk, as a body of their own, and the options that need a plane and the region inside a closed curve through
//! a pole, which it refuses.

use pm_analysis::prelude::*;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::LINEAR_RESOLUTION;
use pm_operations::ThickenError;
use pm_sketch::SketchError;

use crate::surface_sketch_tests::{DOME_RADIUS, RADIUS, dome, pole_of_dome, sketch_on_cylinder, surface_sketch};
use crate::tool::{ProfileResult, ToolOperation};
use crate::{
    Draft, EndCondition, ExtrudeExtent, ExtrudeFeature, ExtrudeStart, Feature, FeatureError, FeaturesReference,
    MoveFaceFeature, OperationError, OperationKind, ParameterError, Part,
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

/// The edits of circles of radius `r` about the points `centres` of the flat: per circle its centre (edit 2k) and the
/// circle (edit 2k + 1).
fn circles(centres: &[(f64, f64)], r: f64) -> Vec<pm_sketch::SketchEdit> {
    centres
        .iter()
        .enumerate()
        .flat_map(|(k, &(x, y))| {
            let mut edits = crate::tests::circle(x, y, r);
            let pm_sketch::SketchEdit::AddEntity {
                geometry: pm_sketch::EntityGeometry::Circle(circle),
                ..
            } = &mut edits[1]
            else {
                panic!("a circle is its centre and the circle")
            };
            circle.center = crate::tests::created(2 * k);
            edits
        })
        .collect()
}

/// The reference to the region of the Surface Sketch at `sketch` that the entity `entity` alone bounds, on its left:
/// the inside of a closed curve that no other curve meets.
fn inside_of(part: &Part, sketch: usize, entity: &pm_naming::Name) -> Reference {
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let inside = [pm_naming::Bound {
        entity: entity.clone(),
        side: pm_naming::RegionSide::Left,
    }];
    let regions = entry.regions_on_faces().expect("on Faces").regions();
    let region = regions
        .iter()
        .find(|r| r.bounds == inside)
        .expect("the inside of the curve");
    Reference::new(state, region.name.clone()).expect("the region exists")
}

/// The centres of the two circles on the dome of [`circles_on_a_dome_are_raised_one_after_the_other_as_each_alone`],
/// apart by more than their diameters.
const DOME_CIRCLES: [(f64, f64); 2] = [(-2.5, 0.0), (2.5, 0.0)];

#[test]
fn a_hole_cut_since_the_sketch_leaves_each_region_its_piece_of_the_mantle_around_it() {
    use crate::surface_sketch_tests::{cylinder, hole_beside, middle_of, origin_of};
    use crate::tests::{body_reference, circle, face_reference};
    // A hole through the cylinder between the sketch and its Extrude, a quarter turn from the disc: the disc is raised
    // as before, and the rest of the mantle around the windows of the hole as the rest of a sketch made after the
    // hole. The windows bound the rest without bounding the region of its name: the sides along them are named after
    // their Edges.
    let (mut part, sketch, _) = sketch_on_cylinder();
    let toward = origin_of(&part, sketch);
    let hole = hole_beside(&mut part, toward);
    let before = volumes(&part, hole)[0];
    let body = body_reference(&part, hole);
    let raise = |part: &mut Part, region: Reference| {
        let add = ToolOperation::Add(vec![body.clone()]);
        extrude_with(part, region, blind(DEPTH), false, add, |f| f).expect("raised")
    };
    let mut raised = part.clone();
    let at = raise(&mut raised, disc(&part, sketch));
    let change = volumes(&raised, at)[0] - before;
    assert!(close(change, shell(DEPTH)), "{change} against {}", shell(DEPTH));
    let mut raised = part.clone();
    let at = raise(&mut raised, most_bounded(&part, sketch));
    let since = volumes(&raised, at)[0] - before;
    let (extrude, hole) = (raised.features()[at].name(), part.features()[hole].name());
    let along_windows = raised
        .state_after(at)
        .expect("computed")
        .world()
        .faces()
        .iter()
        .filter(|(_, face)| match face.name().stem().body() {
            NameBody::Created { creator, role, sources } => {
                creator == extrude && *role == Token::Side && sources.iter().any(|s| s.features().contains(hole))
            }
            _ => false,
        })
        .count();
    assert!(along_windows > 0, "sides along the windows, named after their Edges");
    // The circle sketched on the mantle after the hole: the rest of that sketch is the same piece of the mantle.
    let (mut after, at) = cylinder();
    let mantle = face_reference(&after, at, Token::Side);
    let origin = middle_of(&after, at, &mantle, 0);
    hole_beside(&mut after, toward);
    let (sketch, _) = surface_sketch(&mut after, vec![mantle], origin, &circle(0.0, 0.0, 1.0)).expect("lies flat");
    let before = volumes(&after, sketch)[0];
    let add = ToolOperation::Add(vec![body_reference(&after, sketch)]);
    let region = most_bounded(&after, sketch);
    let at = extrude_with(&mut after, region, blind(DEPTH), false, add, |f| f).expect("raised");
    let expected = volumes(&after, at)[0] - before;
    assert!(close(since, expected), "{since} against {expected}");
}

#[test]
fn circles_on_a_dome_are_raised_one_after_the_other_as_each_alone() {
    use crate::surface_sketch_tests::middle_of;
    // Two circles on the dome, which lies flat strained. The first raised cuts its disc from the dome, which changes
    // the flat of the dome as it is; the second raised after it, and the rest of the dome around both, add what each
    // adds raised alone: the images stay those the sketch drew with its own flat.
    let (mut part, at, dome) = dome();
    let origin = middle_of(&part, at, &dome, 0);
    let (sketch, names) = surface_sketch(&mut part, vec![dome], origin, &circles(&DOME_CIRCLES, 1.0)).expect("flat");
    let body = crate::tests::body_reference(&part, sketch);
    let raise = |part: &mut Part, region: Reference| {
        let add = ToolOperation::Add(vec![body.clone()]);
        let at = extrude_with(part, region, blind(DEPTH), false, add, |f| f).expect("raised");
        volumes(part, at)[0]
    };
    let before = volumes(&part, sketch)[0];
    let first = inside_of(&part, sketch, &names[1][0]);
    for region in [inside_of(&part, sketch, &names[3][0]), most_bounded(&part, sketch)] {
        let alone = raise(&mut part.clone(), region.clone()) - before;
        let mut after = part.clone();
        let raised = raise(&mut after, first.clone());
        let change = raise(&mut after, region) - raised;
        assert!(close(change, alone), "{change} against {alone}");
    }
}

#[test]
fn a_region_cut_in_two_since_the_sketch_is_raised_on_both_pieces() {
    use crate::split_line_tests::{ring_edits, split_line};
    use crate::surface_sketch_tests::{cylinder, middle_of};
    use crate::tests::{body_reference, circle, face_reference};
    // A ring split from the mantle after the sketch of the disc, across the disc: the disc lies on both bands, one
    // region, and is raised as before.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let (sketch, _) = surface_sketch(&mut part, vec![mantle.clone()], origin, &circle(0.0, 0.0, 1.0)).expect("flat");
    let edits = ring_edits(&part, at, &mantle, &origin);
    let (ring, _) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("flat");
    let split = split_line(&mut part, ring).expect("splits");
    let before = volumes(&part, split)[0];
    let add = ToolOperation::Add(vec![body_reference(&part, split)]);
    let region = disc(&part, sketch);
    let at = extrude_with(&mut part, region, blind(DEPTH), false, add, |f| f).expect("raised");
    let change = volumes(&part, at)[0] - before;
    assert!(close(change, shell(DEPTH)), "{change} against {}", shell(DEPTH));
}

/// Asserts that no piece of the Faces as they are after `at` lies under a region of the Surface Sketch at `sketch`
/// holding a circle: the disc is lost to an Extrude, and the circle splits nothing.
fn under_no_region(part: &Part, sketch: usize, at: usize) {
    use crate::tests::body_reference;
    let add = ToolOperation::Add(vec![body_reference(part, at)]);
    let region = disc(part, sketch);
    let error = extrude_with(&mut part.clone(), region, blind(DEPTH), false, add, |f| f).expect_err("lost");
    assert!(
        matches!(error, FeatureError::Reference(0, crate::ReferenceError::Lost)),
        "{error:?}"
    );
    let error = crate::split_line_tests::split_line(&mut part.clone(), sketch).expect_err("nothing split");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::NothingSplit { .. })),
        "{error:?}"
    );
}

#[test]
fn a_face_rebuilt_since_the_sketch_lies_under_no_region_of_it() {
    // The top of a block rebuilt on a Surface of its own after a Surface Sketch on it: the images the sketch drew lie
    // on the plane of the top, not on its new Surface, so no piece of the top lies under a region of the sketch.
    let (part, sketch, at) = crate::surface_sketch_tests::sketch_on_a_rebuilt_top();
    under_no_region(&part, sketch, at);
}

#[test]
fn a_face_moved_since_the_sketch_lies_under_no_region_of_it() {
    use crate::surface_sketch_tests::middle_of;
    use crate::tests::{circle, face_reference};
    // The top of a block moved out of the material after a Surface Sketch on it: it lies on another plane, which the
    // images the sketch drew do not lie on, so no piece of it lies under a region of the sketch, as for a Face rebuilt.
    let mut part = crate::tests::block().part;
    let top = face_reference(&part, 1, Token::End);
    let origin = middle_of(&part, 1, &top, 0);
    let (sketch, _) = surface_sketch(&mut part, vec![top.clone()], origin, &circle(0.0, 0.0, 1.0)).expect("flat");
    let name = part.new_feature_name(Token::MoveFace);
    let at = part.insert(Feature::MoveFace(MoveFaceFeature::new(name, vec![top], DEPTH, false)));
    part.regenerate(at).expect("the top moved");
    under_no_region(&part, sketch, at);
}

#[test]
fn a_face_gone_since_the_sketch_leaves_its_regions_no_piece() {
    use crate::tests::face_reference;
    // The mantle deleted after the circle was sketched on it: the reference of the sketch to its Face is lost, which
    // leaves no piece of the Faces as they are under any region. The disc is lost to the Extrude (a new body, since
    // what is left of the cylinder is a sheet), and the circle splits nothing.
    let (mut part, sketch, _) = sketch_on_cylinder();
    let mantle = face_reference(&part, sketch, Token::Side);
    let name = part.new_feature_name(Token::DeleteFace);
    let delete = crate::DeleteFaceFeature::new(name, vec![mantle], crate::DeleteFaceOption::Delete);
    let at = part.insert(Feature::DeleteFace(delete));
    part.regenerate(at).expect("the mantle deleted");
    let region = disc(&part, sketch);
    let new_body = ToolOperation::NewBody;
    let error = extrude_with(&mut part.clone(), region, blind(DEPTH), false, new_body, |f| f).expect_err("lost");
    assert!(
        matches!(error, FeatureError::Reference(0, crate::ReferenceError::Lost)),
        "{error:?}"
    );
    let error = crate::split_line_tests::split_line(&mut part, sketch).expect_err("nothing split");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::NothingSplit { .. })),
        "{error:?}"
    );
}

#[test]
fn a_hole_cut_since_the_sketch_across_a_circle_leaves_the_split_along_the_circle_wherever_it_crosses() {
    use crate::split_line_tests::{faces_of_solid, split_line};
    use crate::surface_sketch_tests::circles_on_faces;
    // A hole across the circle at every eighth of its range, on a plane, a cylinder and a sphere: Split Line splits the
    // Face with the window along the circle on both sides of the window, into the disc and the rest.
    for case in circles_on_faces() {
        let mut part = case.part.clone();
        let (sketch, _) = case.sketch(&mut part);
        for (k, through) in case.around(&part, sketch).into_iter().enumerate() {
            let mut after = part.clone();
            let hole = case.hole(&mut after, through);
            let input = faces_of_solid(&after, hole);
            let split = split_line(&mut after, sketch).unwrap_or_else(|e| panic!("{} {k}: {e:?}", case.surface));
            assert_eq!(faces_of_solid(&after, split), input + 1, "{} {k}", case.surface);
        }
    }
}

#[test]
fn a_hole_cut_since_the_sketch_across_a_circle_leaves_the_disc_and_the_rest_their_pieces_wherever_it_crosses() {
    use crate::surface_sketch_tests::circles_on_faces;
    // A hole across the circle at every eighth of its range, on a cylinder and a sphere: the disc and the rest are
    // raised as new bodies, each without the window, and together they are the Face with the window raised, the one
    // region of a sketch without curves. On the cylinder, which lies flat in closed form, the regions of the same
    // sketch made after the hole raise the same bodies. The plane is left out: there the body an Extrude raises from a
    // region bounded by the circle and the window fails the deep check (loops not chained), also with the hole cut
    // before the sketch.
    let raised = |part: &Part, region: Reference| {
        let mut part = part.clone();
        let at = extrude_with(&mut part, region, blind(DEPTH), false, ToolOperation::NewBody, |f| f);
        volumes(&part, at.expect("raised"))[0]
    };
    for case in circles_on_faces().into_iter().filter(|case| case.surface != "plane") {
        let mut part = case.part.clone();
        let (sketch, _) = case.sketch(&mut part);
        let (empty, _) = case.sketch_of(&mut part, &[]);
        for (k, through) in case.around(&part, sketch).into_iter().enumerate() {
            let mut after = part.clone();
            case.hole(&mut after, through);
            let disc_since = raised(&after, disc(&part, sketch));
            let rest_since = raised(&after, most_bounded(&part, sketch));
            let whole = raised(&after, most_bounded(&part, empty));
            let at = (case.surface, k);
            assert!(
                close(disc_since + rest_since, whole),
                "{at:?}: {disc_since} + {rest_since} against {whole}"
            );
            if !case.exact {
                continue;
            }
            let mut before = case.part.clone();
            case.hole(&mut before, through);
            let (made_after, _) = case.sketch(&mut before);
            let disc_before = raised(&before, disc(&before, made_after));
            let rest_before = raised(&before, most_bounded(&before, made_after));
            assert!(
                close(disc_since, disc_before),
                "{at:?}: {disc_since} against {disc_before}"
            );
            assert!(
                close(rest_since, rest_before),
                "{at:?}: {rest_since} against {rest_before}"
            );
        }
    }
}

#[test]
fn a_face_grown_beyond_the_faces_of_the_sketch_is_split_along_their_boundary_and_its_regions_are_raised() {
    use crate::split_line_tests::{faces_of_solid, split_edges, split_line};
    use crate::surface_regions_tests::pieces_after;
    use crate::surface_sketch_tests::beyond_the_sketch;
    // Lid and side grown across the round deleted between them, the planes of the wall of a slot grown across the
    // round end buried, the top grown across the window closed, a sphere grown across the torus deleted beside it and
    // a cylinder grown across the plane deleted beside it: Split Line splits each Face grown along the images between
    // its regions and along the boundary of the Faces of the sketch, into a Face under each region it holds a piece of
    // and the part beyond; its Edges along a join are named after the Edge of the join. Each region raised as a new
    // body is its pieces thickened: where they all lie on planes, prisms of the depth over their areas; elsewhere more,
    // as a shell on the outer side of a cylinder or a sphere holds more than the prism over its area. Each has a side
    // along a join, named after the Edge of the join.
    for case in beyond_the_sketch() {
        let mut part = case.part.clone();
        let input = faces_of_solid(&part, case.at);
        let split = split_line(&mut part, case.sketch).unwrap_or_else(|e| panic!("{}: {e:?}", case.change));
        assert_eq!(faces_of_solid(&part, split), input + case.split, "{}", case.change);
        let state = case.part.state_after(case.sketch).expect("computed");
        let edges: Vec<&Name> = state
            .world()
            .edges()
            .iter()
            .filter_map(|(_, edge)| edge.name())
            .collect();
        let after_an_edge = |sources: &[Name]| matches!(sources, [name] if edges.contains(&name));
        let along_joins = split_edges(&part, split).iter().filter(|s| after_an_edge(s)).count();
        assert_eq!(along_joins, case.along_joins, "{}", case.change);
        if case.change == "the window closed" {
            // An Extrude of a region of the top fails the deep check after it with the hole cut before the sketch too,
            // with the window of its own regions: that is no matter of the Faces changed since.
            continue;
        }
        let entry = state
            .sketch(case.part.features()[case.sketch].name())
            .expect("the sketch");
        let regions = entry.regions_on_faces().expect("on Faces").regions();
        let before: f64 = volumes(&case.part, case.at).iter().sum();
        let pieces = pieces_after(&case.part, case.sketch, case.at);
        let world = pieces.world();
        let on_planes = |faces: &[pm_topology::FaceId]| {
            faces
                .iter()
                .all(|&face| matches!(world.face(face).surface(), pm_geometry::Surface::Plane(_)))
        };
        for (region, (_, faces)) in regions.iter().zip(pieces.regions()) {
            let area = crate::surface_regions_tests::area_of(world, faces.iter().copied());
            let mut part = case.part.clone();
            let reference = Reference::new(state, region.name.clone()).expect("the region");
            let at = extrude_with(&mut part, reference, blind(DEPTH), false, ToolOperation::NewBody, |f| f)
                .unwrap_or_else(|e| panic!("{}, {}: {e:?}", case.change, region.name.to_text()));
            let world = part.state_after(at).expect("computed").world();
            let sides = world
                .faces()
                .iter()
                .filter(|(_, face)| match face.name().stem().body() {
                    NameBody::Created { creator, role, sources } => {
                        creator == part.features()[at].name() && *role == Token::Side && after_an_edge(sources)
                    }
                    _ => false,
                });
            assert!(sides.count() > 0, "{}, {}", case.change, region.name.to_text());
            let raised = volumes(&part, at).iter().sum::<f64>() - before;
            let prisms = area * DEPTH;
            let right = if on_planes(faces) {
                close(raised, prisms)
            } else {
                raised > prisms
            };
            assert!(
                right,
                "{}, {}: {raised} against {prisms}",
                case.change,
                region.name.to_text()
            );
        }
    }
}

#[test]
fn a_hole_through_the_node_of_a_closed_curve_cut_since_the_sketch_leaves_the_split_along_the_circle() {
    use crate::split_line_tests::{faces_of_solid, split_line};
    use crate::surface_sketch_tests::{AROUND, TOP_HOLE, node_of, sketch_with_a_node, top_hole};
    // A circle with a line ending on it, one edge of the arrangement from that node around to it, and a hole whose rim
    // runs through the node across the circle, on either side of the node along the circle, the line running into the
    // hole or beside it, at every eighth turn: Split Line splits the top with the window along the circle into the
    // disc and the rest, the circle ending on the window at the node.
    let block = crate::tests::block().part;
    for k in 0..AROUND {
        let angle = std::f64::consts::TAU * k as f64 / AROUND as f64;
        for side in [1.0, -1.0] {
            let mut part = block.clone();
            let (sketch, _) = sketch_with_a_node(&mut part, angle, side);
            let (node, runs) = node_of(&part, sketch, angle);
            for hole_side in [1.0, -1.0] {
                let mut after = part.clone();
                let hole = top_hole(&mut after, node + runs * (TOP_HOLE * hole_side));
                let input = faces_of_solid(&after, hole);
                let at = (k, side, hole_side);
                let split = split_line(&mut after, sketch).unwrap_or_else(|e| panic!("{at:?}: {e:?}"));
                assert_eq!(faces_of_solid(&after, split), input + 1, "{at:?}");
            }
        }
    }
}

#[test]
fn a_disc_across_a_join_of_two_faces_on_one_surface_is_raised_where_one_grew_across_it() {
    use crate::surface_sketch_tests::circle_on_an_old_split;
    // The disc centred on the old split between two bands of one mantle, one band deleted and patched since: raised
    // as a new body, a shell of the depth on the outer side of the cylinder over the disc.
    let (part, sketch, at) = circle_on_an_old_split();
    let before: f64 = volumes(&part, at).iter().sum();
    let disc = disc(&part, sketch);
    let mut raised = part.clone();
    let extruded = extrude_with(&mut raised, disc, blind(DEPTH), false, ToolOperation::NewBody, |f| f)
        .expect("the disc keeps its piece");
    let volume = volumes(&raised, extruded).iter().sum::<f64>() - before;
    // A shell of depth d on the outer side of a cylinder of radius R over an area A: A (d + d² / 2R).
    let shell = std::f64::consts::PI * (DEPTH + DEPTH * DEPTH / (2.0 * RADIUS));
    assert!(close(volume, shell), "{volume} against {shell}");
}
