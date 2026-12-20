//! Tests of the ends of an extrusion up to a face, up to the next body and up to a body: where a side ends against a
//! blind side of the same length (the special case against the general one), a slanted cap on a tilted plane, a cut
//! from a face through a wall into a cavity, a boss added up to a body, an end at a sheet as at a solid, two sides of
//! which one ends at a body against one prism, the references of the ends, and the failures. An offset of an end
//! moves its object along the side: against a blind end as long for a plane parallel to the sketch and a vertex, a
//! tilted plane translated (not offset along its normal), a sphere and bodies translated.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, asin, sqrt};
use pm_sketch::{ArcEntity, EntityGeometry, LineEntity, SketchEdit};

use crate::prelude::*;
use crate::surface_tests::polyline;
use crate::tests::{Collect, body_reference, circle, created, extrude_into, heights_of_last, locations_at, near};
use crate::tests::{rectangle, sketch_on, slanted_prism};
use crate::tool_tests::{reference, sketch_on as sketch_with_names};
use crate::{
    BasePlane, EndCondition, EndObject, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, ParameterError, Part,
    PlaneChoice, PlaneDefinition, PlaneFeature, ProfileResult, RevolveExtent, RevolveFeature, ToolOperation,
};

fn new_part() -> Part {
    Part::new(Arc::new(Collect::default()))
}

/// One side ending at `end`.
fn one_side(end: EndCondition) -> ExtrudeExtent {
    ExtrudeExtent::OneSide(end)
}

/// A box from the rectangle (x, y, width, depth) on Top, `height` high, as a new body; the index of the extrusion.
fn block(part: &mut Part, (x, y, width, depth): (f64, f64, f64, f64), height: f64) -> usize {
    let sketch = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &rectangle(x, y, width, depth));
    extrude_into(
        part,
        sketch,
        &[0],
        one_side(EndCondition::Blind(height)),
        false,
        ToolOperation::NewBody,
    )
    .expect("the box extrudes")
}

/// The face the feature at `at` created in the role `role`, as a reference in the state after it.
fn face_of(part: &Part, at: usize, role: Token) -> Reference {
    let state = part.state_after(at).expect("computed");
    let feature = part.features()[at].name();
    let face = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .find(|n| matches!(n.body(), NameBody::Created { creator, role: r, .. } if creator == feature && *r == role))
        .expect("the feature created a face in the role");
    Reference::new(state, face).expect("the face exists")
}

/// The body the feature at `at` created, as a reference in the state after it.
fn body_of(part: &Part, at: usize) -> Reference {
    let state = part.state_after(at).expect("computed");
    let feature = part.features()[at].name();
    let body = state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b).name().clone())
        .find(|n| matches!(n.body(), NameBody::Created { creator, .. } if creator == feature))
        .expect("the feature created a body");
    Reference::new(state, body).expect("the body exists")
}

/// The volumes of the bodies of the state after `at`, ascending.
fn volumes(part: &Part, at: usize) -> Vec<f64> {
    let state = part.state_after(at).expect("computed");
    let mut volumes: Vec<f64> = state
        .bodies()
        .iter()
        .map(|&b| {
            state
                .world()
                .body(b)
                .mass_properties(LINEAR_RESOLUTION)
                .expect("converges")
                .volume
        })
        .collect();
    volumes.sort_by(f64::total_cmp);
    volumes
}

/// The volume of the body the feature at `at` created.
fn volume_of(part: &Part, at: usize) -> f64 {
    let state = part.state_after(at).expect("computed");
    let body = body_of(part, at);
    let Some(crate::Located::Body(b)) = state.locate(body.name()) else {
        panic!("a body");
    };
    state
        .world()
        .body(b)
        .mass_properties(LINEAR_RESOLUTION)
        .expect("converges")
        .volume
}

/// The faces of the body the feature at `at` created, as (role, sources) without the feature, sorted: what tells the
/// faces of two extrusions of the same sketch apart from each other, apart from their creator.
fn faces_of(part: &Part, at: usize) -> Vec<(Token, Vec<Name>)> {
    let state = part.state_after(at).expect("computed");
    let body = body_of(part, at);
    let Some(crate::Located::Body(b)) = state.locate(body.name()) else {
        panic!("a body");
    };
    let mut faces: Vec<(Token, Vec<Name>)> = state
        .world()
        .body(b)
        .faces()
        .map(|f| match f.name().body() {
            NameBody::Created { role, sources, .. } => (*role, sources.clone()),
            other => panic!("a face of an extrusion is created by it, not {other:?}"),
        })
        .collect();
    faces.sort();
    faces
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 * b.abs().max(1.0)
}

/// Replaces the newest feature by an extrusion of the first region of the sketch at `sketch` with `extent` (`flip`
/// against the normal) and `operation`; its index or the error.
fn extrude_again(
    part: &mut Part,
    sketch: usize,
    extent: ExtrudeExtent,
    flip: bool,
    operation: ToolOperation,
) -> Result<usize, FeatureError> {
    part.set_rollback(sketch + 1);
    extrude_into(part, sketch, &[0], extent, flip, operation)
}

#[test]
fn the_state_a_feature_leaves_holds_no_scope_of_its_operations() {
    // The answers an operation keeps while it runs are dropped with the feature: the state of every feature is kept.
    let mut part = new_part();
    let at = block(&mut part, (0.0, 0.0, 10.0, 10.0), 5.0);
    assert!(part.state_after(at).expect("computed").world().scope().is_none());
}

#[test]
fn an_end_up_to_a_plane_parallel_to_the_sketch_is_the_length_to_it() {
    // The block 20 × 10 × 5 on Top, and a square beside it on Top.
    let mut part = new_part();
    let a = block(&mut part, (0.0, 0.0, 20.0, 10.0), 5.0);
    let top_of_a = face_of(&part, a, Token::End);
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(40.0, 0.0, 5.0, 5.0),
    );
    let blind = extrude_into(
        &mut part,
        sketch,
        &[0],
        one_side(EndCondition::Blind(5.0)),
        false,
        ToolOperation::NewBody,
    )
    .expect("extrudes");
    let (blind_faces, blind_volume) = (faces_of(&part, blind), volume_of(&part, blind));

    // Up to the top of the block: the same body as the blind end of 5, its cap named End as well.
    let up = one_side(EndCondition::up_to(EndObject::Face(PlaneChoice::On(top_of_a.clone()))));
    let at = extrude_again(&mut part, sketch, up, false, ToolOperation::NewBody).expect("extrudes");
    let (low, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(low, 0.0) && near(high, 5.0), "{low} {high}");
    assert_eq!(faces_of(&part, at), blind_faces);
    assert!(close(volume_of(&part, at), blind_volume));
    assert!(
        matches!(
            locations_at(&part, at).as_slice(),
            [crate::ParameterLocation {
                geometry: crate::ParameterGeometry::Direction { .. },
                ..
            }]
        ),
        "an end up to a face shows its direction alone"
    );

    // Up to a construction plane 7 above Top.
    part.set_rollback(sketch + 1);
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Top),
        distance: 7.0,
        reverse: false,
    };
    let plane = part.insert(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)));
    part.regenerate(plane).expect("the plane regenerates");
    let plane_reference = Reference::new(part.state_after(plane).expect("computed"), name).expect("the plane");
    let up = one_side(EndCondition::up_to(EndObject::Face(PlaneChoice::On(plane_reference))));
    let at = extrude_into(&mut part, sketch, &[0], up, false, ToolOperation::NewBody).expect("extrudes");
    let (low, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(low, 0.0) && near(high, 7.0), "{low} {high}");

    // From the top of the block down to the base plane Top: the block once more.
    part.set_rollback(sketch);
    let on_top = sketch_on(&mut part, PlaneChoice::On(top_of_a), &rectangle(2.0, 2.0, 3.0, 3.0));
    let down = one_side(EndCondition::up_to(EndObject::Face(PlaneChoice::Base(BasePlane::Top))));
    let at = extrude_into(&mut part, on_top, &[0], down.clone(), true, ToolOperation::NewBody).expect("extrudes");
    assert!(close(volume_of(&part, at), 45.0), "{}", volume_of(&part, at));

    // Up from the top of the block to Top, behind the sketch: the plane is not ahead.
    let behind = extrude_again(&mut part, on_top, down, false, ToolOperation::NewBody).expect_err("Top is behind");
    assert!(
        matches!(behind, FeatureError::Parameter(ParameterError::EndPlaneNotAhead { distance }) if near(distance, -5.0)),
        "{behind:?}"
    );
}

#[test]
fn an_end_up_to_a_point_of_a_sketch_is_the_length_to_its_plane() {
    // A point at (3, 7) of a sketch on Front lies 7 above Top; a square on Top extruded up to it is 7 high.
    let mut part = new_part();
    let marks = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &[SketchEdit::AddPoint {
            position: Vec3::new(3.0, 7.0, 0.0),
        }],
    );
    let state = part.state_after(marks).expect("computed");
    let sketch = &state.sketch(part.features()[marks].name()).expect("the sketch").sketch;
    let point = sketch
        .points()
        .filter(|&(id, _)| id != sketch.origin())
        .map(|(_, p)| p.name.clone())
        .next()
        .expect("the point");
    let point = Reference::new(state, point).expect("the point exists");
    let square = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 2.0, 2.0),
    );
    let up = one_side(EndCondition::up_to(EndObject::Vertex(point.clone())));
    let at = extrude_into(&mut part, square, &[0], up.clone(), false, ToolOperation::NewBody).expect("extrudes");
    let (low, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(low, 0.0) && near(high, 7.0), "{low} {high}");
    let wrong = extrude_again(&mut part, square, up, true, ToolOperation::NewBody).expect_err("behind");
    assert!(
        matches!(&wrong, FeatureError::Parameter(ParameterError::EndOnWrongSide { vertex, distance })
            if vertex == point.name() && near(*distance, -7.0)),
        "{wrong:?}"
    );
}

/// A wedge over the triangle (0, 0), (10, 0), (0, 10) of a sketch on Front, extruded 10 along −Y; returns its face
/// over the slanted side, in the plane x + z = 10 with the normal (1, 0, 1) / √2.
pub(crate) fn wedge(part: &mut Part) -> Reference {
    let corners = [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0)];
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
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
    let sketch = sketch_on(part, PlaneChoice::Base(BasePlane::Front), &edits);
    let prism = extrude_into(
        part,
        sketch,
        &[0],
        one_side(EndCondition::Blind(10.0)),
        false,
        ToolOperation::NewBody,
    )
    .expect("extrudes");
    let slanted = Name::numbered(Some(part.features()[sketch].name().clone()), Token::Line, 2);
    let state = part.state_after(prism).expect("computed");
    let face = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .find(|n| matches!(n.body(), NameBody::Created { role: Token::Side, sources, .. } if sources[0] == slanted))
        .expect("the face over the slanted side");
    Reference::new(state, face).expect("the face exists")
}

#[test]
fn an_end_up_to_a_tilted_plane_is_a_slanted_cap_on_its_extension() {
    let mut part = new_part();
    let slanted = wedge(&mut part);
    let up = || one_side(EndCondition::up_to(EndObject::Face(PlaneChoice::On(slanted.clone()))));
    // The square x ∈ [1, 3], y ∈ [5, 7] on Top lies beside the wedge, under the extension of its slanted face: the
    // height is 10 − x, the volume 2 · ∫ (10 − x) dx over [1, 3] = 32.
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(1.0, 5.0, 2.0, 2.0),
    );
    let at = extrude_into(&mut part, sketch, &[0], up(), false, ToolOperation::NewBody).expect("extrudes");
    assert!(close(volume_of(&part, at), 32.0), "{}", volume_of(&part, at));
    let (low, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(low, 0.0) && near(high, 9.0), "{low} {high}");
    let roles: Vec<Token> = faces_of(&part, at).into_iter().map(|(role, _)| role).collect();
    let mut expected = vec![
        Token::Side,
        Token::Side,
        Token::Side,
        Token::Side,
        Token::Start,
        Token::End,
    ];
    expected.sort();
    assert_eq!(
        roles, expected,
        "four sides, the start and the slanted cap named as the end"
    );

    // Downwards the plane lies behind the sketch: 9 above it at x = 1, 7 at x = 3; the least distance is −9.
    let behind = extrude_again(&mut part, sketch, up(), true, ToolOperation::NewBody).expect_err("behind");
    assert!(
        matches!(behind, FeatureError::Parameter(ParameterError::EndPlaneNotAhead { distance }) if near(distance, -9.0)),
        "{behind:?}"
    );

    // The square x ∈ [8, 12] crosses the line where the plane meets Top: at x = 12 it lies 2 below the sketch.
    part.set_rollback(sketch);
    let across = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(8.0, 5.0, 4.0, 2.0),
    );
    let crossing = extrude_into(&mut part, across, &[0], up(), false, ToolOperation::NewBody).expect_err("crosses");
    assert!(
        matches!(crossing, FeatureError::Parameter(ParameterError::EndPlaneNotAhead { distance }) if near(distance, -2.0)),
        "{crossing:?}"
    );
}

/// The cylinder of radius 5 about z from z = 0 to 10, a new body; the index of its extrusion.
fn cylinder(part: &mut Part) -> usize {
    let disc = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 5.0));
    extrude_into(
        part,
        disc,
        &[0],
        one_side(EndCondition::Blind(10.0)),
        false,
        ToolOperation::NewBody,
    )
    .expect("the cylinder extrudes")
}

#[test]
fn a_cut_up_to_a_cylinder_from_the_plane_of_its_axis_ends_where_it_leaves_it() {
    // The rectangle x ∈ [−2, 2], z ∈ [2, 6] on Front, the plane through the axis, cut along −y up to the mantle: every
    // line leaves the cylinder at y = −√(25 − x²), so the cut is 4 high over ∫ √(25 − x²) dx on [−2, 2].
    let mut part = new_part();
    let c = cylinder(&mut part);
    let mantle = face_of(&part, c, Token::Side);
    let slot = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &rectangle(-2.0, 2.0, 4.0, 4.0),
    );
    let removed = 4.0 * (2.0 * sqrt(21.0) + 25.0 * asin(0.4));
    let up = || one_side(EndCondition::up_to(EndObject::Face(PlaneChoice::On(mantle.clone()))));
    let scope = vec![body_reference(&part, c)];
    let at = extrude_into(&mut part, slot, &[0], up(), false, ToolOperation::Remove(scope)).expect("the slot is cut");
    let whole = PI * 25.0 * 10.0;
    assert!(
        close(volumes(&part, at)[0], whole - removed),
        "{:?}",
        volumes(&part, at)
    );

    // As a new body it is that piece, its end on the mantle named End.
    let at = extrude_again(&mut part, slot, up(), false, ToolOperation::NewBody).expect("extrudes");
    assert!(close(volume_of(&part, at), removed), "{}", volume_of(&part, at));
    let roles: Vec<Token> = faces_of(&part, at).into_iter().map(|(role, _)| role).collect();
    let mut expected = vec![
        Token::Side,
        Token::Side,
        Token::Side,
        Token::Side,
        Token::Start,
        Token::End,
    ];
    expected.sort();
    assert_eq!(roles, expected);

    // A profile wider than the cylinder meets the mantle nowhere beside it.
    part.set_rollback(slot);
    let wide = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &rectangle(-7.0, 2.0, 14.0, 4.0),
    );
    let error = extrude_into(&mut part, wide, &[0], up(), false, ToolOperation::NewBody).expect_err("beside it");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::EndNotReached(_))),
        "{error:?}"
    );
}

#[test]
fn a_pipe_from_a_plane_tangent_to_a_cylinder_ends_on_it_where_it_touches_the_plane() {
    // The cylinder of radius 5 about z and a plane tangent to it in y = −5 (Front moved 5 along its normal −y). A
    // circle of radius 2 at height 5 on it, extruded up to the mantle towards +y and 3 away from it: the end of the first
    // side touches the plane along the line where the cylinder does. Volume: 3 · π · 4 and, over the disc,
    // 5 − √(25 − x²) up to the mantle.
    let mut part = new_part();
    let c = cylinder(&mut part);
    let mantle = face_of(&part, c, Token::Side);
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Front),
        distance: 5.0,
        reverse: false,
    };
    let at = part.insert(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)));
    part.regenerate(at).expect("the plane regenerates");
    let tangent = Reference::new(part.state_after(at).expect("computed"), name).expect("the plane");
    let pipe = sketch_on(&mut part, PlaneChoice::On(tangent), &circle(0.0, 5.0, 2.0));
    let extent = ExtrudeExtent::TwoSides {
        first: EndCondition::up_to(EndObject::Face(PlaneChoice::On(mantle))),
        second: EndCondition::Blind(3.0),
    };
    let at = extrude_into(&mut part, pipe, &[0], extent, true, ToolOperation::NewBody).expect("extrudes");
    let n = 2000;
    let h = 4.0 / f64::from(n);
    let mut gap = 0.0;
    for i in 0..n {
        let x = -2.0 + (f64::from(i) + 0.5) * h;
        let chord = 2.0 * sqrt(4.0 - x * x);
        gap += (5.0 - sqrt(25.0 - x * x)) * chord * h;
    }
    let expected = 3.0 * PI * 4.0 + gap;
    let got = volume_of(&part, at);
    assert!((got - expected).abs() < 1e-5 * expected, "{got} instead of {expected}");
}

#[test]
fn an_end_up_to_a_cone_over_its_apex_is_refused() {
    // The triangle (0, 0), (10, 0), (0, 10) on Top turned about its side on the y axis: a cone with its apex at
    // (0, 10, 0). A square centred on the axis on a plane at y = 20 extruded towards the apex meets the cone around it,
    // a pole that no sheet may cover.
    let mut part = new_part();
    let mut triangle: Vec<SketchEdit> = [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0)]
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for i in 0..3 {
        triangle.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created((i + 1) % 3),
            }),
            construction: false,
        });
    }
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &triangle);
    let axis = Name::numbered(Some(part.features()[profile].name().clone()), Token::Line, 3);
    let axis = Reference::new(part.state_after(profile).expect("computed"), axis).expect("the side on the axis");
    let name = part.new_feature_name(Token::Revolve);
    let cone = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![crate::tests::region_reference(&part, profile, 0)],
        axis,
        RevolveExtent::OneSide(std::f64::consts::TAU),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(cone).expect("the cone regenerates");
    let slanted = Name::numbered(Some(part.features()[profile].name().clone()), Token::Line, 2);
    let state = part.state_after(cone).expect("computed");
    let mantle = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .find(|n| matches!(n.body(), NameBody::Created { role: Token::Side, sources, .. } if sources[0] == slanted))
        .expect("the mantle from the slanted side");
    let mantle = Reference::new(state, mantle).expect("the mantle exists");
    let plane = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Front),
        distance: 20.0,
        reverse: true,
    };
    let at = part.insert(Feature::Plane(PlaneFeature::new(plane.clone(), definition, false)));
    part.regenerate(at).expect("the plane regenerates");
    let above = Reference::new(part.state_after(at).expect("computed"), plane).expect("the plane");
    let square = sketch_on(&mut part, PlaneChoice::On(above), &rectangle(-1.0, -1.0, 2.0, 2.0));
    let end = one_side(EndCondition::up_to(EndObject::Face(PlaneChoice::On(mantle.clone()))));
    let errors: Vec<FeatureError> = [false, true]
        .into_iter()
        .filter_map(|flip| extrude_again(&mut part, square, end.clone(), flip, ToolOperation::NewBody).err())
        .collect();
    assert!(
        errors.iter().any(
            |e| matches!(e, FeatureError::Parameter(ParameterError::EndFaceUnsupported { face }) if face == mantle.name())
        ),
        "{errors:?}"
    );
}

/// A ball of radius 5 about the origin, turned from a half disc on Front about z, so that its poles lie on z; its
/// spherical face.
fn dome(part: &mut Part) -> Reference {
    let points = [(0.0, 0.0), (0.0, -5.0), (5.0, 0.0), (0.0, 5.0)];
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(0),
            start: created(1),
            mid: created(2),
            end: created(3),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(3),
            end: created(1),
        }),
        construction: false,
    });
    let half = sketch_on(part, PlaneChoice::Base(BasePlane::Front), &edits);
    let axis = Name::numbered(Some(part.features()[half].name().clone()), Token::Line, 1);
    let axis = Reference::new(part.state_after(half).expect("computed"), axis).expect("the line on the axis");
    let name = part.new_feature_name(Token::Revolve);
    let ball = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![crate::tests::region_reference(part, half, 0)],
        axis,
        RevolveExtent::OneSide(std::f64::consts::TAU),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(ball).expect("the ball regenerates");
    face_of(part, ball, Token::Side)
}

/// A sketch plane ten units above the origin, above the ball of [`dome`].
fn above_dome(part: &mut Part) -> Reference {
    let plane = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Top),
        distance: 10.0,
        reverse: false,
    };
    let at = part.insert(Feature::Plane(PlaneFeature::new(plane.clone(), definition, false)));
    part.regenerate(at).expect("the plane regenerates");
    Reference::new(part.state_after(at).expect("computed"), plane).expect("the plane")
}

#[test]
fn a_wide_disc_ends_on_the_near_hemisphere_without_wrapping_around_the_silhouette() {
    let mut part = new_part();
    let sphere = dome(&mut part);
    let above = above_dome(&mut part);
    // The projected disc fills 99% of the radius of the ball. Its end approaches the silhouette
    // around the whole rim, including near both poles of the cutting sheet.
    let radius = 4.95;
    let disc = sketch_on(&mut part, PlaneChoice::On(above), &circle(0.0, 0.0, radius));
    let down = one_side(EndCondition::up_to(EndObject::Face(PlaneChoice::On(sphere))));
    let at = extrude_into(&mut part, disc, &[0], down, true, ToolOperation::NewBody).expect("ends on the ball");
    // Integrate 10 − √(25 − r²) against 2πr dr over the disc.
    let z = sqrt(25.0 - radius * radius);
    let expected = 10.0 * PI * radius * radius - 2.0 * PI * (125.0 - z * z * z) / 3.0;
    let got = volume_of(&part, at);
    assert!(near(got, expected), "{got} instead of {expected}");
}

#[test]
fn a_boss_down_to_a_dome_ends_on_the_sphere_also_over_its_pole() {
    // The ball of `dome`. A square of side 2 on a plane 10 above Top, centred over the pole, extruded down up to the
    // ball: over every point (x, y) it is 10 − √(25 − x² − y²) high.
    let mut part = new_part();
    let sphere = dome(&mut part);

    let above = above_dome(&mut part);
    let square = sketch_on(&mut part, PlaneChoice::On(above), &rectangle(-1.0, -1.0, 2.0, 2.0));
    let down = one_side(EndCondition::up_to(EndObject::Face(PlaneChoice::On(sphere))));
    let at = extrude_into(&mut part, square, &[0], down, true, ToolOperation::NewBody).expect("extrudes");
    let n = 400;
    let h = 2.0 / f64::from(n);
    let mut expected = 0.0;
    for i in 0..n {
        for j in 0..n {
            let (x, y) = (-1.0 + (f64::from(i) + 0.5) * h, -1.0 + (f64::from(j) + 0.5) * h);
            expected += (10.0 - sqrt(25.0 - x * x - y * y)) * h * h;
        }
    }
    let got = volume_of(&part, at);
    assert!((got - expected).abs() < 1e-5 * expected, "{got} instead of {expected}");
    let (low, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(high, 10.0) && (low - sqrt(23.0)).abs() < 1e-6, "{low} {high}");
}

#[test]
fn an_end_up_to_a_plane_along_the_direction_fails() {
    let mut part = new_part();
    let upright = slanted_prism(&mut part);
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(20.0, 0.0, 2.0, 2.0),
    );
    let along = one_side(EndCondition::up_to(EndObject::Face(PlaneChoice::On(upright))));
    let error = extrude_into(&mut part, sketch, &[0], along, false, ToolOperation::NewBody).expect_err("along");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::EndPlaneAlongDirection)),
        "{error:?}"
    );
}

#[test]
fn a_cut_up_to_next_from_a_face_goes_through_the_wall_into_the_cavity() {
    // The block 20 × 10 × 10 with a pocket 16 × 6 × 4 from below: its ceiling lies at z = 4. A circle of radius 2 on
    // the top cut down up to next goes through the wall above the pocket and stops at it, as a cut 6 deep does.
    let mut part = new_part();
    let a = block(&mut part, (0.0, 0.0, 20.0, 10.0), 10.0);
    let top = face_of(&part, a, Token::End);
    let pocket = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(2.0, 2.0, 16.0, 6.0),
    );
    let scope = vec![body_reference(&part, a)];
    extrude_into(
        &mut part,
        pocket,
        &[0],
        one_side(EndCondition::Blind(4.0)),
        false,
        ToolOperation::Remove(scope.clone()),
    )
    .expect("the pocket is cut");
    let hole = sketch_on(&mut part, PlaneChoice::On(top), &circle(10.0, 5.0, 2.0));
    let expected = 2000.0 - 16.0 * 6.0 * 4.0 - PI * 4.0 * 6.0;
    let mut faces = Vec::new();
    for end in [EndCondition::up_to(EndObject::Next), EndCondition::Blind(6.0)] {
        let at = extrude_again(
            &mut part,
            hole,
            one_side(end.clone()),
            true,
            ToolOperation::Remove(scope.clone()),
        )
        .expect("the hole is cut");
        let state = part.state_after(at).expect("computed");
        assert_eq!(state.bodies().len(), 1, "{end:?}");
        let body = state.world().body(state.bodies()[0]);
        faces.push(body.faces().count());
        assert!(
            close(volumes(&part, at)[0], expected),
            "{end:?}: {:?}",
            volumes(&part, at)
        );
    }
    assert_eq!(faces[0], faces[1], "up to next and the blind cut leave the same faces");

    // Up to the body itself ends there too, and upwards there is nothing to reach.
    let a_body = body_reference(&part, a);
    let at = extrude_again(
        &mut part,
        hole,
        one_side(EndCondition::up_to(EndObject::Body(a_body))),
        true,
        ToolOperation::Remove(scope.clone()),
    )
    .expect("the hole is cut");
    assert!(close(volumes(&part, at)[0], expected));
    let up = extrude_again(
        &mut part,
        hole,
        one_side(EndCondition::up_to(EndObject::Next)),
        false,
        ToolOperation::Remove(scope),
    )
    .expect_err("nothing above the top");
    assert!(
        matches!(&up, FeatureError::Parameter(ParameterError::EndNotReached(regions)) if regions.len() == 1),
        "{up:?}"
    );
}

#[test]
fn a_cut_up_to_next_reaching_beyond_the_part_cuts_where_the_material_is() {
    // The block 20 × 10 × 10 and a circle of radius 2 on its top at its edge x = 20: half the disc lies beyond the
    // block. Up to next the half on the block goes through to the bottom; the half beside it removes nothing.
    let mut part = new_part();
    let a = block(&mut part, (0.0, 0.0, 20.0, 10.0), 10.0);
    let top = face_of(&part, a, Token::End);
    let edge = sketch_on(&mut part, PlaneChoice::On(top), &circle(20.0, 5.0, 2.0));
    let scope = vec![body_reference(&part, a)];
    let expected = 2000.0 - PI * 4.0 / 2.0 * 10.0;
    for end in [EndCondition::up_to(EndObject::Next), EndCondition::Blind(10.0)] {
        let at = extrude_again(
            &mut part,
            edge,
            one_side(end.clone()),
            true,
            ToolOperation::Remove(scope.clone()),
        )
        .expect("the groove is cut");
        assert!(
            close(volumes(&part, at)[0], expected),
            "{end:?}: {:?}",
            volumes(&part, at)
        );
    }
    // Up to the block itself the half beside it has no end, and neither has a new body up to next.
    let cases = [
        (
            EndCondition::up_to(EndObject::Body(body_reference(&part, a))),
            ToolOperation::Remove(scope),
        ),
        (EndCondition::up_to(EndObject::Next), ToolOperation::NewBody),
    ];
    for (end, operation) in cases {
        let error = extrude_again(&mut part, edge, one_side(end.clone()), true, operation).expect_err("not reached");
        assert!(
            matches!(error, FeatureError::Parameter(ParameterError::EndNotReached(_))),
            "{end:?}: {error:?}"
        );
    }
}

/// A part with the body C over x ∈ [0, 10], y ∈ [5, 15] and the body B over x ∈ [0, 20], y ∈ [20, 30], both
/// z ∈ [0, 5]; the indices of the extrusions of C and B.
fn two_walls(part: &mut Part) -> (usize, usize) {
    let c = block(part, (0.0, 5.0, 10.0, 10.0), 5.0);
    let b = block(part, (0.0, 20.0, 20.0, 10.0), 5.0);
    (c, b)
}

#[test]
fn an_end_up_to_next_stops_at_the_first_body_ahead_and_up_to_a_body_at_that_one() {
    // A rectangle on Front (y = 0), x ∈ [2, 5], z ∈ [1, 3], extruded along +Y (Front's normal is −Y, so flipped).
    let mut part = new_part();
    let (_, b) = two_walls(&mut part);
    let in_front_of_c = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &rectangle(2.0, 1.0, 3.0, 2.0),
    );
    let next = extrude_into(
        &mut part,
        in_front_of_c,
        &[0],
        one_side(EndCondition::up_to(EndObject::Next)),
        true,
        ToolOperation::NewBody,
    )
    .expect("extrudes");
    let (next_faces, next_volume) = (faces_of(&part, next), volume_of(&part, next));
    assert!(close(next_volume, 30.0), "up to C at y = 5: {next_volume}");
    let blind = extrude_again(
        &mut part,
        in_front_of_c,
        one_side(EndCondition::Blind(5.0)),
        true,
        ToolOperation::NewBody,
    )
    .expect("extrudes");
    assert_eq!(
        next_faces,
        faces_of(&part, blind),
        "the faces of a blind extrusion as long, the end named End"
    );
    assert!(close(volume_of(&part, blind), next_volume));

    // Up to B passes C and stops at B, y = 20.
    let to_b = one_side(EndCondition::up_to(EndObject::Body(body_of(&part, b))));
    let at = extrude_again(&mut part, in_front_of_c, to_b, true, ToolOperation::NewBody).expect("extrudes");
    assert!(close(volume_of(&part, at), 120.0), "{}", volume_of(&part, at));

    // Beside C up to next reaches B.
    part.set_rollback(in_front_of_c);
    let beside_c = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &rectangle(12.0, 1.0, 3.0, 2.0),
    );
    let at = extrude_into(
        &mut part,
        beside_c,
        &[0],
        one_side(EndCondition::up_to(EndObject::Next)),
        true,
        ToolOperation::NewBody,
    )
    .expect("extrudes");
    assert!(close(volume_of(&part, at), 120.0), "{}", volume_of(&part, at));
}

#[test]
fn an_end_up_to_next_fails_where_the_profile_or_part_of_it_meets_no_body() {
    let mut part = new_part();
    two_walls(&mut part);
    let marker = part.features().len();
    // x ∈ [18, 22]: beyond x = 20 the profile passes B.
    let cases = [((18.0, 1.0, 4.0, 2.0), true), ((2.0, 1.0, 3.0, 2.0), false)];
    for (rect, flip) in cases {
        part.set_rollback(marker);
        let (x, z, w, h) = rect;
        let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &rectangle(x, z, w, h));
        let error = extrude_into(
            &mut part,
            sketch,
            &[0],
            one_side(EndCondition::up_to(EndObject::Next)),
            flip,
            ToolOperation::NewBody,
        )
        .expect_err("not reached");
        assert!(
            matches!(&error, FeatureError::Parameter(ParameterError::EndNotReached(regions)) if regions.len() == 1),
            "{rect:?} {flip}: {error:?}"
        );
    }

    // A part without a body has nothing next.
    let mut empty = new_part();
    let sketch = sketch_on(
        &mut empty,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 1.0, 1.0),
    );
    let error = extrude_into(
        &mut empty,
        sketch,
        &[0],
        one_side(EndCondition::up_to(EndObject::Next)),
        false,
        ToolOperation::NewBody,
    )
    .expect_err("no body");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::EndNotReached(_))),
        "{error:?}"
    );
}

/// A sheet in the plane y = `y` over x ∈ [`x0`, `x1`] and z ∈ [0, 5]: a line on Top extruded by 5 as a surface; the
/// index of the extrusion.
fn wall_sheet(part: &mut Part, (x0, x1): (f64, f64), y: f64) -> usize {
    let names = sketch_with_names(part, BasePlane::Top, &polyline(&[(x0, y), (x1, y)]));
    let line = vec![reference(part, &names[2][0])];
    let name = part.new_feature_name(Token::Extrude);
    let at = part.insert(Feature::Extrude(ExtrudeFeature::new(
        name,
        line,
        one_side(EndCondition::Blind(5.0)),
        false,
        ProfileResult::Surface,
    )));
    part.regenerate(at).expect("the sheet extrudes");
    at
}

/// A rectangle on Front (y = 0), x ∈ [`x0`, `x0` + 3], z ∈ [1, 3], extruded as a new body along +y (Front's normal is
/// −y, so flipped) up to `end`; the volume of the body, or the error.
fn bar_up_to(part: &mut Part, x0: f64, end: EndCondition) -> Result<f64, FeatureError> {
    let sketch = sketch_on(part, PlaneChoice::Base(BasePlane::Front), &rectangle(x0, 1.0, 3.0, 2.0));
    let at = extrude_into(part, sketch, &[0], one_side(end), true, ToolOperation::NewBody)?;
    Ok(volume_of(part, at))
}

#[test]
fn an_end_up_to_next_and_up_to_a_body_stop_at_a_sheet_as_at_a_solid() {
    // The sheet at y = 10 ends the bar of 3 by 2 from y = 0 as a blind length of 10 does, its end named End.
    let mut part = new_part();
    let sheet = wall_sheet(&mut part, (0.0, 20.0), 10.0);
    let front = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &rectangle(2.0, 1.0, 3.0, 2.0),
    );
    let next = one_side(EndCondition::up_to(EndObject::Next));
    let at = extrude_into(&mut part, front, &[0], next, true, ToolOperation::NewBody).expect("up to the sheet");
    let (faces, volume) = (faces_of(&part, at), volume_of(&part, at));
    assert!(close(volume, 60.0), "{volume}");
    let blind = one_side(EndCondition::Blind(10.0));
    let at = extrude_again(&mut part, front, blind, true, ToolOperation::NewBody).expect("extrudes");
    assert_eq!(faces, faces_of(&part, at), "the faces of a blind extrusion as long");
    let to_sheet = one_side(EndCondition::up_to(EndObject::Body(body_of(&part, sheet))));
    let at = extrude_again(&mut part, front, to_sheet, true, ToolOperation::NewBody).expect("up to the sheet");
    assert!(close(volume_of(&part, at), 60.0));
    assert_eq!(faces, faces_of(&part, at));
}

#[test]
fn of_a_solid_and_a_sheet_the_first_ahead_ends_up_to_next_and_up_to_a_body_passes_the_other() {
    // The body C over y ∈ [5, 15], x ∈ [0, 10], with a sheet before it at y = 3 or behind it at y = 18.
    for (y, next, to_sheet) in [(3.0, 18.0, 18.0), (18.0, 30.0, 108.0)] {
        let mut part = new_part();
        block(&mut part, (0.0, 5.0, 10.0, 10.0), 5.0);
        let sheet = wall_sheet(&mut part, (0.0, 20.0), y);
        let body = body_of(&part, sheet);
        let marker = part.features().len();
        let volume = bar_up_to(&mut part, 2.0, EndCondition::up_to(EndObject::Next)).expect("up to next");
        assert!(close(volume, next), "the sheet at {y}: {volume} up to next");
        part.set_rollback(marker);
        // Up to the sheet the bar runs through C where C lies before it: the user said to stop at the sheet.
        let volume = bar_up_to(&mut part, 2.0, EndCondition::up_to(EndObject::Body(body))).expect("up to the sheet");
        assert!(close(volume, to_sheet), "the sheet at {y}: {volume} up to it");
    }
}

#[test]
fn a_sheet_ends_a_side_only_where_it_reaches_across_the_tool() {
    let not_reached = |result: Result<f64, FeatureError>| matches!(&result, Err(FeatureError::Parameter(ParameterError::EndNotReached(regions))) if regions.len() == 1);
    // The sheet ends at x = 20, inside the bar over x ∈ [18, 21]: beside its rim the bar has no end.
    let mut part = new_part();
    wall_sheet(&mut part, (0.0, 20.0), 10.0);
    assert!(not_reached(bar_up_to(
        &mut part,
        18.0,
        EndCondition::up_to(EndObject::Next)
    )));

    // A narrow sheet behind a wide one does not matter, whichever was built first: the bar ends at the wide one.
    for narrow_first in [true, false] {
        let mut part = new_part();
        let walls = [((3.0, 4.0), 14.0), ((0.0, 20.0), 10.0)];
        let order = if narrow_first { [0, 1] } else { [1, 0] };
        for i in order {
            wall_sheet(&mut part, walls[i].0, walls[i].1);
        }
        let volume = bar_up_to(&mut part, 2.0, EndCondition::up_to(EndObject::Next)).expect("up to the wide sheet");
        assert!(close(volume, 60.0), "the narrow sheet first: {narrow_first}: {volume}");
    }

    // A narrow sheet before the wide one divides nothing: the bar passes it on both sides.
    let mut part = new_part();
    wall_sheet(&mut part, (3.0, 4.0), 6.0);
    wall_sheet(&mut part, (0.0, 20.0), 10.0);
    assert!(not_reached(bar_up_to(
        &mut part,
        2.0,
        EndCondition::up_to(EndObject::Next)
    )));
}

#[test]
fn a_boss_up_to_next_is_added_to_the_body_it_meets() {
    let mut part = new_part();
    let (c, _) = two_walls(&mut part);
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &rectangle(2.0, 1.0, 3.0, 2.0),
    );
    let scope = vec![body_of(&part, c)];
    let at = extrude_into(
        &mut part,
        sketch,
        &[0],
        one_side(EndCondition::up_to(EndObject::Next)),
        true,
        ToolOperation::Add(scope),
    )
    .expect("the boss is added");
    let got = volumes(&part, at);
    assert!(
        got.len() == 2 && close(got[0], 500.0 + 30.0) && close(got[1], 1000.0),
        "C with the boss, and B: {got:?}"
    );
}

#[test]
fn two_sides_of_which_one_ends_at_a_body_are_one_tool_as_two_lengths() {
    // Along +Y up to C at y = 5, and 3 back to y = −3: the faces and the volume of the two blind sides 5 and 3.
    let mut part = new_part();
    two_walls(&mut part);
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &rectangle(2.0, 1.0, 3.0, 2.0),
    );
    let two = |first| ExtrudeExtent::TwoSides {
        first,
        second: EndCondition::Blind(3.0),
    };
    let next = extrude_into(
        &mut part,
        sketch,
        &[0],
        two(EndCondition::up_to(EndObject::Next)),
        true,
        ToolOperation::NewBody,
    )
    .expect("extrudes");
    let (faces, volume) = (faces_of(&part, next), volume_of(&part, next));
    assert_eq!(faces.len(), 6, "{faces:?}");
    assert!(close(volume, 48.0), "{volume}");
    let blind = extrude_again(
        &mut part,
        sketch,
        two(EndCondition::Blind(5.0)),
        true,
        ToolOperation::NewBody,
    )
    .expect("extrudes");
    assert_eq!(faces, faces_of(&part, blind));
    assert!(close(volume_of(&part, blind), volume));
}

#[test]
fn the_references_of_the_ends_follow_the_regions_and_precede_the_scope() {
    let mut part = new_part();
    let (c, b) = two_walls(&mut part);
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &rectangle(2.0, 1.0, 3.0, 2.0),
    );
    let region = crate::tests::region_reference(&part, sketch, 0);
    let face = face_of(&part, c, Token::Start);
    let (body, scope) = (body_of(&part, b), body_of(&part, c));
    let mut feature = ExtrudeFeature::new(
        part.new_feature_name(Token::Extrude),
        vec![region.clone()],
        ExtrudeExtent::TwoSides {
            first: EndCondition::up_to(EndObject::Face(PlaneChoice::On(face.clone()))),
            second: EndCondition::up_to(EndObject::Body(body.clone())),
        },
        false,
        ProfileResult::Solid(ToolOperation::Add(vec![scope.clone()])),
    );
    assert_eq!(feature.references(), vec![&region, &face, &body, &scope]);
    feature.set_reference(2, scope.clone());
    feature.set_reference(1, body.clone());
    assert_eq!(feature.references(), vec![&region, &body, &scope, &scope]);
    let ends = ExtrudeExtent::TwoSides {
        first: EndCondition::up_to(EndObject::Next),
        second: EndCondition::up_to(EndObject::Face(PlaneChoice::Base(BasePlane::Top))),
    };
    let feature = ExtrudeFeature::new(
        part.new_feature_name(Token::Extrude),
        vec![region.clone()],
        ends,
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    assert_eq!(
        feature.references(),
        vec![&region],
        "up to next and up to a base plane hold no reference"
    );
}

/// The end up to `object` moved by `offset` towards the start.
fn offset_end(object: EndObject, offset: f64) -> ExtrudeExtent {
    one_side(EndCondition::UpTo { object, offset })
}

#[test]
fn an_offset_end_at_a_parallel_plane_or_a_vertex_is_a_blind_end_as_long() {
    // The block 20 × 10 × 5 on Top and a square beside it: up to the top of the block 2 before it is the blind end of
    // 3, the same body and names; 1 beyond it the blind end of 6.
    let mut part = new_part();
    let a = block(&mut part, (0.0, 0.0, 20.0, 10.0), 5.0);
    let top = face_of(&part, a, Token::End);
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(40.0, 0.0, 5.0, 5.0),
    );
    for (offset, length) in [(2.0, 3.0), (-1.0, 6.0)] {
        part.set_rollback(sketch + 1);
        let blind = extrude_into(
            &mut part,
            sketch,
            &[0],
            one_side(EndCondition::Blind(length)),
            false,
            ToolOperation::NewBody,
        )
        .expect("extrudes");
        let (faces, volume) = (faces_of(&part, blind), volume_of(&part, blind));
        let up = offset_end(EndObject::Face(PlaneChoice::On(top.clone())), offset);
        let at = extrude_again(&mut part, sketch, up, false, ToolOperation::NewBody).expect("extrudes");
        assert_eq!(faces_of(&part, at), faces);
        assert!(close(volume_of(&part, at), volume), "{} {volume}", volume_of(&part, at));
    }
    // So far before the top that the end lies behind the sketch: as a plane behind it.
    let behind = offset_end(EndObject::Face(PlaneChoice::On(top)), 6.0);
    let error = extrude_again(&mut part, sketch, behind, false, ToolOperation::NewBody).expect_err("behind");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::EndPlaneNotAhead { distance }) if near(distance, -1.0)),
        "{error:?}"
    );
}

#[test]
fn an_offset_end_at_a_vertex_moves_the_plane_of_the_point() {
    // The point 7 above Top, 3 before it: the square is 4 high.
    let mut part = new_part();
    let marks = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &[SketchEdit::AddPoint {
            position: Vec3::new(3.0, 7.0, 0.0),
        }],
    );
    let state = part.state_after(marks).expect("computed");
    let sketch = &state.sketch(part.features()[marks].name()).expect("the sketch").sketch;
    let point = sketch
        .points()
        .filter(|&(id, _)| id != sketch.origin())
        .map(|(_, p)| p.name.clone())
        .next()
        .expect("the point");
    let point = Reference::new(state, point).expect("the point exists");
    let square = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 2.0, 2.0),
    );
    let up = offset_end(EndObject::Vertex(point.clone()), 3.0);
    let at = extrude_into(&mut part, square, &[0], up, false, ToolOperation::NewBody).expect("extrudes");
    let (low, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(low, 0.0) && near(high, 4.0), "{low} {high}");
    let error = extrude_again(
        &mut part,
        square,
        offset_end(EndObject::Vertex(point), 8.0),
        false,
        ToolOperation::NewBody,
    )
    .expect_err("behind");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::EndOnWrongSide { distance, .. }) if near(distance, -1.0)),
        "{error:?}"
    );
}

#[test]
fn an_offset_end_at_a_tilted_plane_translates_it_along_the_side() {
    // The square x ∈ [1, 3] under the plane x + z = 10, 2 before it along Z: the plane x + z = 8, the height 8 − x,
    // the volume 2 · ∫ (8 − x) dx over [1, 3] = 24. An offset along the normal of the plane would leave 32 − 8 √2.
    let mut part = new_part();
    let slanted = wedge(&mut part);
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(1.0, 5.0, 2.0, 2.0),
    );
    let up = offset_end(EndObject::Face(PlaneChoice::On(slanted)), 2.0);
    let at = extrude_into(&mut part, sketch, &[0], up, false, ToolOperation::NewBody).expect("extrudes");
    assert!(close(volume_of(&part, at), 24.0), "{}", volume_of(&part, at));
    let (low, high) = heights_of_last(part.state_after(at).expect("computed"));
    assert!(near(low, 0.0) && near(high, 7.0), "{low} {high}");
}

#[test]
fn an_offset_end_at_a_curved_face_ends_on_the_surface_translated_along_the_side() {
    // The square of side 2 extruded down to the ball of `dome`, and 1 before it: the sphere translated up by 1, every
    // line from the profile 1 shorter, the volume less by the area of the profile.
    let mut part = new_part();
    let ball = dome(&mut part);
    let plane = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Top),
        distance: 10.0,
        reverse: false,
    };
    let at = part.insert(Feature::Plane(PlaneFeature::new(plane.clone(), definition, false)));
    part.regenerate(at).expect("the plane regenerates");
    let above = Reference::new(part.state_after(at).expect("computed"), plane).expect("the plane");
    let square = sketch_on(&mut part, PlaneChoice::On(above), &rectangle(-1.0, -1.0, 2.0, 2.0));
    let down = |offset| offset_end(EndObject::Face(PlaneChoice::On(ball.clone())), offset);
    let at = extrude_into(&mut part, square, &[0], down(0.0), true, ToolOperation::NewBody).expect("extrudes");
    let at_sphere = volume_of(&part, at);
    let at = extrude_again(&mut part, square, down(1.0), true, ToolOperation::NewBody).expect("extrudes");
    assert!(
        close(volume_of(&part, at), at_sphere - 4.0),
        "{} {at_sphere}",
        volume_of(&part, at)
    );
    let (low, _) = heights_of_last(part.state_after(at).expect("computed"));
    assert!((low - sqrt(23.0) - 1.0).abs() < 1e-6, "{low}");
}

#[test]
fn an_offset_end_at_bodies_moves_them_along_the_side() {
    // From Front along +Y up to next stops at C (y = 5), 2 before it at y = 3, 3 beyond it at y = 8 inside C; up to B
    // (y = 20) 2 before it at y = 18. The rectangle has the area 6.
    let mut part = new_part();
    let (_, b) = two_walls(&mut part);
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Front),
        &rectangle(2.0, 1.0, 3.0, 2.0),
    );
    let cases = [
        (EndObject::Next, 2.0, 18.0),
        (EndObject::Next, -3.0, 48.0),
        (EndObject::Body(body_of(&part, b)), 2.0, 108.0),
    ];
    for (object, offset, volume) in cases {
        part.set_rollback(sketch + 1);
        let at = extrude_into(
            &mut part,
            sketch,
            &[0],
            offset_end(object, offset),
            true,
            ToolOperation::NewBody,
        )
        .expect("extrudes");
        assert!(close(volume_of(&part, at), volume), "{} {volume}", volume_of(&part, at));
    }
}

#[test]
fn an_offset_cut_up_to_next_from_a_face_stops_before_the_far_side() {
    // The block 20 × 10 × 10; a circle of radius 2 on its top cut down up to next leaves it at its bottom, 3 before
    // that it is a pocket 7 deep, as a blind cut of 7.
    let mut part = new_part();
    let a = block(&mut part, (0.0, 0.0, 20.0, 10.0), 10.0);
    let top = face_of(&part, a, Token::End);
    let sketch = sketch_on(&mut part, PlaneChoice::On(top), &circle(10.0, 5.0, 2.0));
    let scope = vec![body_of(&part, a)];
    let next = offset_end(EndObject::Next, 3.0);
    let at = extrude_into(
        &mut part,
        sketch,
        &[0],
        next,
        true,
        ToolOperation::Remove(scope.clone()),
    )
    .expect("cuts");
    let pocket = volumes(&part, at);
    let blind = extrude_again(
        &mut part,
        sketch,
        one_side(EndCondition::Blind(7.0)),
        true,
        ToolOperation::Remove(scope),
    )
    .expect("cuts");
    let expected = volumes(&part, blind);
    assert_eq!(pocket.len(), expected.len());
    assert!(close(pocket[0], expected[0]), "{pocket:?} {expected:?}");
    assert!(close(pocket[0], 2000.0 - PI * 4.0 * 7.0), "{pocket:?}");
}
