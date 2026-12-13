//! Tests of the hole feature over the part: the shapes of plain, counterbored and countersunk holes, blind with their
//! drill point and through all, against their volumes in closed form and against the cut of a circle through all;
//! where a hole starts at the part and at the sketch; the names of the faces of the tool; several and coinciding
//! instances; a hole on a curved face; the failures of the parameters and of the start; the marks of the parameters
//! and the faces of the thread.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, sqrt, tan};
use pm_sketch::{CircleEntity, EntityGeometry, Sketch, SketchEdit};

use crate::prelude::*;
use crate::tests::{Collect, body_reference, circle, extrude_into, rectangle, roles_of, sketch_on};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, Feature, FeatureError, FeatureParameter, HoleEnd, HoleFeature, HoleHead,
    HoleMeasure, HoleShape, HoleStart, OperationError, OperationKind, ParameterError, ParameterGeometry, Part,
    PlaneChoice, STANDARD_DRILL_POINT_ANGLE, State, Thread, ThreadEntry, ThreadExtent, ToolOperation,
};

/// The radius of the bores of the tests.
const R: f64 = 1.0;

/// A plain bore of radius [`R`] with the standard drill point.
pub(crate) fn plain() -> HoleShape {
    shape(HoleHead::Plain)
}

/// A bore of radius [`R`] with `head` and the standard drill point.
fn shape(head: HoleHead) -> HoleShape {
    HoleShape {
        diameter: 2.0 * R,
        head,
        tip_angle: STANDARD_DRILL_POINT_ANGLE,
    }
}

/// A part with a block of 20 × 10 on Top from (0, 0), extruded by `extent`; the part and the index of the block.
fn block(extent: ExtrudeExtent) -> (Part, usize) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 20.0, 10.0),
    );
    let at = extrude_into(&mut part, sketch, &[0], extent, false, ToolOperation::NewBody).expect("the block");
    (part, at)
}

/// The block 20 × 10 × 5 from z = 0 up.
fn high_block() -> (Part, usize) {
    block(ExtrudeExtent::OneSide(EndCondition::Blind(5.0)))
}

/// A sketch of points at `points` on `placement`, inserted and regenerated; its index and the names of the points.
pub(crate) fn points_on(part: &mut Part, placement: PlaneChoice, points: &[(f64, f64)]) -> (usize, Vec<Name>) {
    let edits: Vec<SketchEdit> = points
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    let name = part.new_feature_name(Token::Sketch);
    let (sketch, names) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(&edits)
        .expect("the sketch solves");
    let at = part.insert(Feature::Sketch(crate::SketchFeature::new(
        name, placement, false, sketch,
    )));
    part.regenerate(at).expect("the sketch regenerates");
    (at, names.into_iter().map(|n| n[0].clone()).collect())
}

/// The references to the points `names` of the sketch at `at`.
pub(crate) fn located(part: &Part, at: usize, names: &[Name]) -> Vec<Reference> {
    let state = part.state_after(at).expect("computed");
    names
        .iter()
        .map(|n| Reference::new(state, n.clone()).expect("the point exists"))
        .collect()
}

/// The reference to the cap `End` of the extrusion at `at`.
fn end_cap(part: &Part, at: usize) -> Reference {
    let state = part.state_after(at).expect("computed");
    let feature = part.features()[at].name();
    let face = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .find(|n| matches!(n.body(), NameBody::Created { creator, role: Token::End, .. } if creator == feature))
        .expect("the cap at the end");
    Reference::new(state, face).expect("the face exists")
}

/// The parameters of a hole feature but its locations and its scope.
#[derive(Clone)]
struct Holes {
    shape: HoleShape,
    start: HoleStart,
    end: HoleEnd,
    flip: bool,
    thread: Option<Thread>,
}

impl Holes {
    /// Plain holes from the part through all.
    fn through() -> Holes {
        Holes {
            shape: plain(),
            start: HoleStart::Part,
            end: HoleEnd::ThroughAll,
            flip: false,
            thread: None,
        }
    }
}

/// Plain holes through all at `locations` into the bodies `scope`, named `name`.
pub(crate) fn through_at(name: Name, locations: Vec<Reference>, scope: Vec<Reference>) -> HoleFeature {
    let holes = Holes::through();
    HoleFeature::new(
        name,
        locations,
        holes.shape,
        holes.start,
        holes.end,
        holes.flip,
        scope,
        holes.thread,
    )
}

/// Inserts the holes `holes` at `locations` into the bodies `scope` and regenerates them; the index or the error.
fn drill(
    part: &mut Part,
    locations: Vec<Reference>,
    scope: Vec<Reference>,
    holes: &Holes,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Hole);
    let feature = HoleFeature::new(
        name,
        locations,
        holes.shape.clone(),
        holes.start,
        holes.end,
        holes.flip,
        scope,
        holes.thread.clone(),
    );
    let at = part.insert(Feature::Hole(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// Holes at the points `points` of a sketch on the top of the high block, into the block; the part, the index of the
/// holes and the names of the points.
fn drill_top(points: &[(f64, f64)], holes: &Holes) -> (Part, Result<usize, FeatureError>, Vec<Name>) {
    let (mut part, at) = high_block();
    let top = PlaneChoice::On(end_cap(&part, at));
    let (sketch, names) = points_on(&mut part, top, points);
    let locations = located(&part, sketch, &names);
    let scope = vec![body_reference(&part, at)];
    let result = drill(&mut part, locations, scope, holes);
    (part, result, names)
}

/// The volume of the bodies of `state`.
fn volume(state: &State) -> f64 {
    state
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
        .sum()
}

/// Asserts that `actual` is `expected` within a relative 10⁻⁶.
fn assert_volume(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-6 * expected,
        "volume {actual}, expected {expected}"
    );
}

/// The state after the feature at `at`.
fn after(part: &Part, at: usize) -> &State {
    part.state_after(at).expect("computed")
}

/// The volume of a cone of radius `r` and height `h`.
fn cone(r: f64, h: f64) -> f64 {
    PI * r * r * h / 3.0
}

/// The height of the drill point of a bore of radius [`R`].
fn tip_height() -> f64 {
    R / tan(STANDARD_DRILL_POINT_ANGLE / 2.0)
}

/// The sources of every face of `feature` with the role `role`, each set once, sorted.
fn sources_of(state: &State, feature: &Name, role: Token) -> Vec<Vec<Name>> {
    let mut found: Vec<Vec<Name>> = state
        .world()
        .faces()
        .iter()
        .filter_map(|(_, f)| match f.name().stem().body() {
            NameBody::Created {
                creator,
                role: r,
                sources,
            } if creator == feature && *r == role => Some(sources.clone()),
            _ => None,
        })
        .collect();
    found.sort();
    found.dedup();
    found
}

#[test]
fn a_plain_hole_through_all_is_the_cut_of_a_circle_through_all() {
    // The special case against the general one: the cylinder of a hole through all from the top is the cut of a circle
    // of its radius through all, from the part and from the sketch alike.
    let block = 1000.0;
    let (mut part, at) = high_block();
    let top = PlaneChoice::On(end_cap(&part, at));
    let sketch = sketch_on(&mut part, top, &circle(5.0, 5.0, R));
    let scope = vec![body_reference(&part, at)];
    let cut = extrude_into(
        &mut part,
        sketch,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::ThroughAll),
        true,
        ToolOperation::Remove(scope),
    )
    .expect("the cut");
    let reference = volume(after(&part, cut));
    assert_volume(reference, block - PI * R * R * 5.0);
    for start in [HoleStart::Part, HoleStart::Sketch] {
        let holes = Holes {
            start,
            ..Holes::through()
        };
        let (part, result, _) = drill_top(&[(5.0, 5.0)], &holes);
        let at = result.expect("the hole");
        let state = after(&part, at);
        assert_volume(volume(state), reference);
        let body = state.world().body(state.bodies()[0]);
        assert_eq!(body.faces().count(), 7, "{start:?}");
        assert_eq!(
            roles_of(state, part.features()[at].name()),
            vec![Token::Bore],
            "{start:?}"
        );
    }
}

#[test]
fn a_blind_hole_ends_in_a_drill_point_of_118_degrees() {
    let holes = Holes {
        end: HoleEnd::Blind(3.0),
        ..Holes::through()
    };
    let (part, result, _) = drill_top(&[(5.0, 5.0)], &holes);
    let at = result.expect("the hole");
    let state = after(&part, at);
    assert_volume(volume(state), 1000.0 - PI * R * R * 3.0 - cone(R, tip_height()));
    assert_eq!(
        roles_of(state, part.features()[at].name()),
        vec![Token::Bore, Token::Tip]
    );
}

#[test]
fn a_drill_point_of_a_half_turn_is_a_flat_bottom() {
    // The special case against the general one: the flat bottom of a blind hole is the cut of a circle of its radius to
    // its depth, and its disc keeps the role of the drill point.
    let (mut part, at) = high_block();
    let top = PlaneChoice::On(end_cap(&part, at));
    let sketch = sketch_on(&mut part, top, &circle(5.0, 5.0, R));
    let scope = vec![body_reference(&part, at)];
    let cut = extrude_into(
        &mut part,
        sketch,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(3.0)),
        true,
        ToolOperation::Remove(scope),
    )
    .expect("the cut");
    let reference = volume(after(&part, cut));
    assert_volume(reference, 1000.0 - PI * R * R * 3.0);
    let holes = Holes {
        shape: HoleShape {
            tip_angle: PI,
            ..plain()
        },
        end: HoleEnd::Blind(3.0),
        ..Holes::through()
    };
    let (part, result, _) = drill_top(&[(5.0, 5.0)], &holes);
    let at = result.expect("the hole");
    let state = after(&part, at);
    assert_volume(volume(state), reference);
    assert_eq!(state.world().body(state.bodies()[0]).faces().count(), 8);
    assert_eq!(
        roles_of(state, part.features()[at].name()),
        vec![Token::Bore, Token::Tip]
    );
}

#[test]
fn a_blind_hole_whose_point_breaks_through_keeps_a_ring_of_it() {
    // The bore ends 0.1 above the floor; the point beyond it leaves the block in a circle of radius 1 − 0.1 · tan 59°.
    let holes = Holes {
        end: HoleEnd::Blind(4.9),
        ..Holes::through()
    };
    let (part, result, _) = drill_top(&[(5.0, 5.0)], &holes);
    let at = result.expect("the hole");
    let state = after(&part, at);
    let below = R - 0.1 * tan(STANDARD_DRILL_POINT_ANGLE / 2.0);
    let frustum = PI * 0.1 / 3.0 * (R * R + R * below + below * below);
    assert_volume(volume(state), 1000.0 - PI * R * R * 4.9 - frustum);
    assert_eq!(
        roles_of(state, part.features()[at].name()),
        vec![Token::Bore, Token::Tip]
    );
}

#[test]
fn a_counterbore_is_a_wider_cylinder_down_to_its_shoulder() {
    let head = HoleHead::Counterbore {
        diameter: 4.0,
        depth: 1.5,
    };
    let holes = Holes {
        shape: shape(head),
        ..Holes::through()
    };
    let (part, result, _) = drill_top(&[(5.0, 5.0)], &holes);
    let at = result.expect("the hole");
    let state = after(&part, at);
    assert_volume(volume(state), 1000.0 - PI * 4.0 * 1.5 - PI * R * R * 3.5);
    assert_eq!(
        roles_of(state, part.features()[at].name()),
        vec![Token::Bore, Token::Counterbore, Token::Shoulder]
    );
    // The shoulder lies at the depth of the counterbore below the top.
    let feature = part.features()[at].name();
    let shoulder = crate::tests::distance_to_role(state, feature, Token::Shoulder, Vec3::new(6.5, 5.0, 3.5));
    assert!(shoulder < 1e-9, "{shoulder}");
}

#[test]
fn a_countersink_is_a_cone_from_its_diameter_at_the_start_down_to_the_bore() {
    let angle = PI / 2.0;
    let holes = Holes {
        shape: shape(HoleHead::Countersink { diameter: 4.0, angle }),
        end: HoleEnd::Blind(4.0),
        ..Holes::through()
    };
    let (part, result, _) = drill_top(&[(5.0, 5.0)], &holes);
    let at = result.expect("the hole");
    let state = after(&part, at);
    // A 90° countersink from radius 2 to 1 is 1 deep: a frustum, then the bore to 4, then the point.
    let frustum = PI * 1.0 / 3.0 * (4.0 + 2.0 + 1.0);
    assert_volume(
        volume(state),
        1000.0 - frustum - PI * R * R * 3.0 - cone(R, tip_height()),
    );
    assert_eq!(
        roles_of(state, part.features()[at].name()),
        vec![Token::Bore, Token::Countersink, Token::Tip],
        "the cylinder in front of the countersink lies above the flat top"
    );
}

#[test]
fn a_hole_at_a_point_in_the_material_starts_at_the_point_from_the_part_and_from_the_sketch() {
    // The block from z = -2.5 to 2.5, the point on Top in its middle: the counterbore starts at z = 0 either way, as
    // CADFS builds a point in the material; the material above stays and the cap of the tool lies in it.
    let head = HoleHead::Counterbore {
        diameter: 4.0,
        depth: 1.0,
    };
    for start in [HoleStart::Part, HoleStart::Sketch] {
        let (mut part, at) = block(ExtrudeExtent::Symmetric(5.0));
        let (sketch, names) = points_on(&mut part, PlaneChoice::Base(BasePlane::Top), &[(5.0, 5.0)]);
        let locations = located(&part, sketch, &names);
        let holes = Holes {
            shape: shape(head),
            start,
            end: HoleEnd::Blind(1.5),
            ..Holes::through()
        };
        let scope = vec![body_reference(&part, at)];
        let hole = drill(&mut part, locations, scope, &holes).expect("the hole");
        let state = after(&part, hole);
        let feature = part.features()[hole].name();
        let shoulder = crate::tests::distance_to_role(state, feature, Token::Shoulder, Vec3::new(6.5, 5.0, -1.0));
        assert!(shoulder < 1e-9, "{start:?}: {shoulder}");
        assert!(roles_of(state, feature).contains(&Token::Start), "{start:?}");
        let removed = PI * 4.0 * 1.0 + PI * R * R * 0.5 + cone(R, tip_height());
        assert_volume(volume(state), 1000.0 - removed);
    }
}

#[test]
fn a_countersink_at_a_point_in_the_material_has_no_cylinder_in_front_of_it() {
    // The point in the middle of the block from z = -2.5 to 2.5: the tool starts at the point and runs not back, so
    // the countersink ends at its diameter in the plane of the point.
    let (mut part, at) = block(ExtrudeExtent::Symmetric(5.0));
    let (sketch, names) = points_on(&mut part, PlaneChoice::Base(BasePlane::Top), &[(5.0, 5.0)]);
    let locations = located(&part, sketch, &names);
    let holes = Holes {
        shape: shape(HoleHead::Countersink {
            diameter: 4.0,
            angle: PI / 2.0,
        }),
        ..Holes::through()
    };
    let scope = vec![body_reference(&part, at)];
    let hole = drill(&mut part, locations, scope, &holes).expect("the hole");
    let state = after(&part, hole);
    let frustum = PI * 1.0 / 3.0 * (4.0 + 2.0 + 1.0);
    assert_volume(volume(state), 1000.0 - frustum - PI * R * R * 1.5);
    assert_eq!(
        roles_of(state, part.features()[hole].name()),
        vec![Token::Start, Token::Bore, Token::Countersink]
    );
}

#[test]
fn a_hole_from_the_part_whose_point_has_nothing_ahead_starts_where_it_enters_from_behind() {
    // The point on the floor of the block, the hole down and away from it: nothing lies ahead, so the hole starts at
    // the top, where the axis enters coming from behind, and goes through the block.
    let (mut part, at) = high_block();
    let (sketch, names) = points_on(&mut part, PlaneChoice::Base(BasePlane::Top), &[(5.0, 5.0)]);
    let locations = located(&part, sketch, &names);
    let scope = vec![body_reference(&part, at)];
    let hole = drill(&mut part, locations, scope, &Holes::through()).expect("the hole");
    assert_volume(volume(after(&part, hole)), 1000.0 - PI * R * R * 5.0);
}

#[test]
fn a_hole_from_the_part_at_a_point_on_a_face_clears_up_to_the_middle_of_the_gap_behind_it() {
    // A plate from z = 0 to 2 and one from 4 to 6, both in the scope; a counterbore down from the top of the lower
    // plate. Its tool runs back from the start to z = 3, the middle of the gap, and leaves the upper plate whole.
    let (mut part, lower) = block(ExtrudeExtent::OneSide(EndCondition::Blind(2.0)));
    let name = part.new_feature_name(Token::Plane);
    let definition = crate::PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Top),
        distance: 4.0,
        reverse: false,
    };
    let plane = part.insert(Feature::Plane(crate::PlaneFeature::new(name, definition, false)));
    part.regenerate(plane).expect("the plane");
    let on_plane = {
        let state = after(&part, plane);
        PlaneChoice::On(Reference::new(state, part.features()[plane].name().clone()).expect("the plane exists"))
    };
    let sketch = sketch_on(&mut part, on_plane, &rectangle(0.0, 0.0, 20.0, 10.0));
    let upper = extrude_into(
        &mut part,
        sketch,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(2.0)),
        false,
        ToolOperation::NewBody,
    )
    .expect("the upper plate");
    let state = after(&part, upper);
    let scope: Vec<Reference> = state
        .bodies()
        .iter()
        .map(|&body| Reference::new(state, state.world().body(body).name().clone()).expect("a body"))
        .collect();
    let top = PlaneChoice::On(end_cap(&part, lower));
    let (points, names) = points_on(&mut part, top, &[(5.0, 5.0)]);
    let locations = located(&part, points, &names);
    let holes = Holes {
        shape: shape(HoleHead::Counterbore {
            diameter: 4.0,
            depth: 0.5,
        }),
        ..Holes::through()
    };
    let at = drill(&mut part, locations, scope, &holes).expect("the hole");
    let state = after(&part, at);
    assert_volume(volume(state), 400.0 + 400.0 - PI * 4.0 * 0.5 - PI * R * R * 1.5);
    assert!(!roles_of(state, part.features()[at].name()).contains(&Token::Start));
}

#[test]
fn an_instance_whose_axis_misses_the_scope_starts_at_its_point_and_cuts_what_it_reaches() {
    // Beside the block, the axis 0.5 off its side x = 20: the bore of radius 1 still cuts into it, from the point.
    let (part, result, _) = drill_top(&[(20.5, 5.0)], &Holes::through());
    let at = result.expect("the hole");
    // The circular segment of a circle of radius 1 beyond a chord 0.5 from its centre: π/3 − √3/4.
    let segment = PI / 3.0 - sqrt(3.0) / 4.0;
    assert_volume(volume(after(&part, at)), 1000.0 - segment * 5.0);
    // Beside the block by more than the radius it cuts nothing, and beside a hole that cuts it builds.
    let (_, result, _) = drill_top(&[(30.0, 5.0)], &Holes::through());
    assert!(
        matches!(result, Err(FeatureError::Parameter(ParameterError::NothingRemoved))),
        "{result:?}"
    );
    let (part, result, _) = drill_top(&[(30.0, 5.0), (5.0, 5.0)], &Holes::through());
    assert_volume(
        volume(after(&part, result.expect("the hole"))),
        1000.0 - PI * R * R * 5.0,
    );
    // From the sketch, through all along the normal: the block lies behind the plane of the sketch, no tool.
    let holes = Holes {
        start: HoleStart::Sketch,
        flip: true,
        ..Holes::through()
    };
    let (_, result, _) = drill_top(&[(5.0, 5.0)], &holes);
    assert!(
        matches!(result, Err(FeatureError::Parameter(ParameterError::NothingRemoved))),
        "{result:?}"
    );
}

#[test]
fn several_instances_are_one_boolean_named_by_their_points_whatever_their_order() {
    let points = [(3.0, 3.0), (10.0, 5.0), (17.0, 7.0)];
    let holes = Holes {
        end: HoleEnd::Blind(2.0),
        ..Holes::through()
    };
    let (part, result, names) = drill_top(&points, &holes);
    let at = result.expect("the holes");
    let state = after(&part, at);
    let one = PI * R * R * 2.0 + cone(R, tip_height());
    assert_volume(volume(state), 1000.0 - 3.0 * one);
    let feature = part.features()[at].name().clone();
    let bores = sources_of(state, &feature, Token::Bore);
    let mut expected: Vec<Vec<Name>> = names.iter().map(|n| vec![n.clone()]).collect();
    expected.sort();
    assert_eq!(bores, expected);
    // The locations in the other order give the same names.
    let (mut other, block_at) = high_block();
    let top = PlaneChoice::On(end_cap(&other, block_at));
    let (sketch, names) = points_on(&mut other, top, &points);
    let mut locations = located(&other, sketch, &names);
    locations.reverse();
    let scope = vec![body_reference(&other, block_at)];
    let at = drill(&mut other, locations, scope, &holes).expect("the holes");
    let reversed: Vec<Name> = after(&other, at)
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .collect();
    let mut forward: Vec<Name> = state.world().faces().iter().map(|(_, f)| f.name().clone()).collect();
    let mut reversed = reversed;
    forward.sort();
    reversed.sort();
    assert_eq!(forward, reversed);
}

#[test]
fn instances_one_after_the_other_make_the_same_shape_as_one_feature() {
    let points = [(3.0, 3.0), (10.0, 5.0)];
    let holes = Holes {
        shape: shape(HoleHead::Counterbore {
            diameter: 3.0,
            depth: 1.0,
        }),
        ..Holes::through()
    };
    let (part, result, _) = drill_top(&points, &holes);
    let together = volume(after(&part, result.expect("the holes")));
    let (mut part, at) = high_block();
    let top = PlaneChoice::On(end_cap(&part, at));
    let (sketch, names) = points_on(&mut part, top, &points);
    let mut last = 0;
    for name in &names {
        let state = part.state_after(part.features().len() - 1).expect("computed");
        let scope = vec![Reference::new(state, state.world().body(state.bodies()[0]).name().clone()).expect("a body")];
        let locations = located(&part, sketch, std::slice::from_ref(name));
        last = drill(&mut part, locations, scope, &holes).expect("a hole");
    }
    assert_volume(volume(after(&part, last)), together);
}

#[test]
fn points_at_one_place_are_one_instance_with_both_as_sources() {
    let (part, result, names) = drill_top(&[(5.0, 5.0), (5.0, 5.0)], &Holes::through());
    let at = result.expect("the hole");
    let state = after(&part, at);
    assert_volume(volume(state), 1000.0 - PI * R * R * 5.0);
    let mut both = names.clone();
    both.sort();
    assert_eq!(sources_of(state, part.features()[at].name(), Token::Bore), vec![both]);
}

#[test]
fn a_countersink_into_a_cylinder_keeps_the_cylinder_in_front_of_it() {
    // A cylinder of radius 5 about the line x = 0, y = 10 from z = 0 to 10, the point on Front at (3, 5) in front of
    // it: the axis along y enters the mantle ahead at y = 6, where it is slanted. Towards x = 0 the mantle lies in
    // front of the start, so the cylinder in front of the countersink cuts it and stays.
    let mut part = Part::new(Arc::new(Collect::default()));
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 10.0, 5.0));
    let round = extrude_into(
        &mut part,
        sketch,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
        false,
        ToolOperation::NewBody,
    )
    .expect("the cylinder");
    let (points, names) = points_on(&mut part, PlaneChoice::Base(BasePlane::Front), &[(3.0, 5.0)]);
    let locations = located(&part, points, &names);
    let holes = Holes {
        shape: shape(HoleHead::Countersink {
            diameter: 4.0,
            angle: PI / 2.0,
        }),
        end: HoleEnd::Blind(3.0),
        ..Holes::through()
    };
    let scope = vec![body_reference(&part, round)];
    let at = drill(&mut part, locations, scope, &holes).expect("the hole");
    let state = after(&part, at);
    let roles = roles_of(state, part.features()[at].name());
    for role in [Token::Entry, Token::Countersink, Token::Bore, Token::Tip] {
        assert!(roles.contains(&role), "{role:?} in {roles:?}");
    }
}

#[test]
fn a_hole_through_two_bodies_of_its_scope_cuts_both() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let lower = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(0.0, 0.0, 10.0, 10.0),
    );
    let a = extrude_into(
        &mut part,
        lower,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(2.0)),
        false,
        ToolOperation::NewBody,
    )
    .expect("the lower plate");
    let b = extrude_into(
        &mut part,
        lower,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(2.0)),
        true,
        ToolOperation::NewBody,
    )
    .expect("the plate below");
    let state = after(&part, b);
    let scope: Vec<Reference> = state
        .bodies()
        .iter()
        .map(|&body| Reference::new(state, state.world().body(body).name().clone()).expect("a body"))
        .collect();
    assert_eq!(scope.len(), 2);
    let top = PlaneChoice::On(end_cap(&part, a));
    let (points, names) = points_on(&mut part, top, &[(5.0, 5.0)]);
    let locations = located(&part, points, &names);
    let at = drill(&mut part, locations, scope, &Holes::through()).expect("the hole");
    assert_volume(volume(after(&part, at)), 400.0 - 2.0 * PI * R * R * 2.0);
}

#[test]
fn measures_that_do_not_fit_fail_before_anything_is_built() {
    let cases: Vec<(Holes, ParameterError)> = vec![
        (
            Holes {
                shape: HoleShape {
                    diameter: 0.0,
                    ..plain()
                },
                ..Holes::through()
            },
            ParameterError::HoleMeasureNotPositive {
                measure: HoleMeasure::Diameter,
                value: 0.0,
            },
        ),
        (
            Holes {
                shape: HoleShape {
                    tip_angle: 2.0 * PI,
                    ..plain()
                },
                ..Holes::through()
            },
            ParameterError::HoleAngleAboveHalfTurn {
                measure: HoleMeasure::TipAngle,
                angle: 2.0 * PI,
            },
        ),
        (
            Holes {
                shape: shape(HoleHead::Countersink {
                    diameter: 4.0,
                    angle: PI,
                }),
                ..Holes::through()
            },
            ParameterError::HoleAngleNotBelowHalfTurn {
                measure: HoleMeasure::HeadAngle,
                angle: PI,
            },
        ),
        (
            Holes {
                shape: shape(HoleHead::Counterbore {
                    diameter: 2.0,
                    depth: 1.0,
                }),
                ..Holes::through()
            },
            ParameterError::HeadNotWiderThanBore { head: 2.0, bore: 2.0 },
        ),
        (
            Holes {
                shape: shape(HoleHead::Counterbore {
                    diameter: 3.0,
                    depth: 2.0,
                }),
                end: HoleEnd::Blind(2.0),
                ..Holes::through()
            },
            ParameterError::HeadTooDeep { head: 2.0, depth: 2.0 },
        ),
        (
            Holes {
                thread: Some(Thread {
                    major_diameter: 1.5,
                    pitch: 0.35,
                    extent: ThreadExtent::Full,
                    designation: None,
                }),
                ..Holes::through()
            },
            ParameterError::ThreadNotWiderThanBore { major: 1.5, bore: 2.0 },
        ),
        (
            Holes {
                thread: Some(Thread {
                    major_diameter: 2.5,
                    pitch: 0.45,
                    extent: ThreadExtent::Depth(4.0),
                    designation: None,
                }),
                end: HoleEnd::Blind(3.0),
                ..Holes::through()
            },
            ParameterError::ThreadTooDeep {
                thread: 4.0,
                depth: 3.0,
            },
        ),
    ];
    for (holes, expected) in cases {
        let (_, result, _) = drill_top(&[(5.0, 5.0)], &holes);
        assert!(
            matches!(&result, Err(FeatureError::Parameter(error)) if *error == expected),
            "{result:?}, expected {expected:?}"
        );
    }
}

#[test]
fn a_start_at_the_part_that_the_tolerance_leaves_undecided_fails() {
    // The axis along y at x = 5 from a point in front grazes the cylinder of radius 5 about x = 0, y = 10: where the
    // hole would start is not decided.
    let mut part = Part::new(Arc::new(Collect::default()));
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 10.0, 5.0));
    let round = extrude_into(
        &mut part,
        sketch,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
        false,
        ToolOperation::NewBody,
    )
    .expect("the cylinder");
    let (points, names) = points_on(&mut part, PlaneChoice::Base(BasePlane::Front), &[(5.0, 5.0)]);
    let locations = located(&part, points, &names);
    let scope = vec![body_reference(&part, round)];
    let result = drill(&mut part, locations, scope, &Holes::through());
    assert!(
        matches!(&result, Err(FeatureError::Parameter(ParameterError::HoleStartUndecided { point, .. })) if *point == names[0]),
        "{result:?}"
    );
    // From a point in front of a block from x = 2 whose axis runs in the plane of its side face y = 0, the crossings
    // cannot be found.
    let mut part = Part::new(Arc::new(Collect::default()));
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(2.0, 0.0, 20.0, 10.0),
    );
    let at = extrude_into(
        &mut part,
        sketch,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
        false,
        ToolOperation::NewBody,
    )
    .expect("the block");
    let (points, names) = points_on(&mut part, PlaneChoice::Base(BasePlane::Right), &[(0.0, 2.5)]);
    let locations = located(&part, points, &names);
    let holes = Holes {
        flip: true,
        ..Holes::through()
    };
    let scope = vec![body_reference(&part, at)];
    let result = drill(&mut part, locations, scope, &holes);
    assert!(
        matches!(&result, Err(FeatureError::Operation(f)) if f.operation == OperationKind::LineCrossings
            && matches!(f.error, OperationError::LineCrossings(pm_face_algorithms::LineCrossingError::InSurface(_)))),
        "{result:?}"
    );
}

#[test]
fn a_half_hole_on_the_edge_of_a_face_starts_at_its_point() {
    // The point on the edge of the top at y = 0: the axis runs in the side face, the hole cuts half a bore.
    let (part, result, _) = drill_top(&[(5.0, 0.0)], &Holes::through());
    let at = result.expect("the half hole");
    assert_volume(volume(after(&part, at)), 1000.0 - PI * R * R * 5.0 / 2.0);
}

#[test]
fn the_marks_of_the_measures_lie_on_the_axis_and_the_radius_at_the_start() {
    let holes = Holes {
        shape: shape(HoleHead::Counterbore {
            diameter: 4.0,
            depth: 1.0,
        }),
        end: HoleEnd::Blind(3.0),
        ..Holes::through()
    };
    let (part, result, _) = drill_top(&[(5.0, 5.0)], &holes);
    let at = result.expect("the hole");
    let locations = crate::tests::locations_at(&part, at);
    let kinds: Vec<FeatureParameter> = locations.iter().map(|l| l.parameter).collect();
    assert_eq!(
        kinds,
        vec![
            FeatureParameter::HoleDiameter,
            FeatureParameter::HoleDepth,
            FeatureParameter::HeadDiameter,
            FeatureParameter::HeadDepth
        ]
    );
    for location in &locations {
        let ParameterGeometry::Linear { frame, rate } = location.geometry else {
            panic!("a linear mark");
        };
        assert!(frame.origin().dist(Vec3::new(5.0, 5.0, 5.0)) < 1e-9, "{location:?}");
        let (direction, expected_rate) = match location.parameter {
            FeatureParameter::HoleDepth | FeatureParameter::HeadDepth => (-Vec3::Z, 1.0),
            _ => (Vec3::X, 0.5),
        };
        assert!(frame.x().dist(direction) < 1e-12, "{location:?}");
        assert_eq!(rate, expected_rate);
    }
}

/// An M2.5 thread of `extent` on the bores.
fn thread(extent: ThreadExtent) -> Option<Thread> {
    Some(Thread {
        major_diameter: 2.5,
        pitch: 0.45,
        extent,
        designation: None,
    })
}

/// The one thread of `state`.
fn only_thread(state: &State) -> &ThreadEntry {
    let threads: Vec<&ThreadEntry> = state.threads().collect();
    let [thread] = threads.as_slice() else {
        panic!("one thread, got {}", threads.len())
    };
    thread
}

/// Asserts that the holes of `entry` in `state` start at `starts` in their order, down into the block, each with one
/// face, and count their turns from a direction across the axis.
fn assert_holes(entry: &ThreadEntry, state: &State, starts: &[(f64, f64, f64)]) {
    let holes = entry.holes(state);
    assert_eq!(holes.len(), starts.len());
    for ((placement, faces), &(x, y, z)) in holes.iter().zip(starts) {
        assert!(
            placement.axis.origin().dist(Vec3::new(x, y, z)) < 1e-9,
            "{:?}",
            placement.axis
        );
        assert!(placement.axis.direction().dist(-Vec3::Z) < 1e-12, "into the block");
        assert!(placement.radial.dot(placement.axis.direction()).abs() < 1e-12);
        assert!((placement.radial.length() - 1.0).abs() < 1e-12);
        assert_eq!(faces.len(), 1, "the bore of the hole");
        assert!(entry.faces(state).contains(&faces[0]));
    }
}

#[test]
fn a_thread_lies_on_the_bores_of_its_holes_from_top_to_bottom() {
    let holes = Holes {
        thread: thread(ThreadExtent::Full),
        ..Holes::through()
    };
    let (part, result, _) = drill_top(&[(3.0, 3.0), (10.0, 5.0)], &holes);
    let at = result.expect("the holes");
    let state = after(&part, at);
    let entry = only_thread(state);
    assert_eq!(entry.creator.owner(), part.features()[at].name());
    assert_eq!(entry.thread, holes.thread.clone().expect("a thread"));
    let faces = entry.faces(state);
    assert_eq!(faces.len(), 2);
    for &face in &faces {
        assert!(matches!(
            state.world().face(face).name().body(),
            NameBody::Created { role: Token::Bore, .. }
        ));
    }
    assert_holes(entry, state, &[(3.0, 3.0, 5.0), (10.0, 5.0, 5.0)]);
    let (part, result, _) = drill_top(&[(3.0, 3.0)], &Holes::through());
    let at = result.expect("the hole");
    assert_eq!(
        after(&part, at).threads().count(),
        0,
        "a hole without a thread makes none"
    );
}

#[test]
fn a_thread_below_a_counterbore_lies_on_the_bore_of_a_hole_that_starts_at_the_top() {
    let head = HoleHead::Counterbore {
        diameter: 4.0,
        depth: 1.5,
    };
    let holes = Holes {
        shape: shape(head),
        thread: thread(ThreadExtent::Depth(3.0)),
        ..Holes::through()
    };
    let (part, result, _) = drill_top(&[(5.0, 5.0)], &holes);
    let state = after(&part, result.expect("the hole"));
    let entry = only_thread(state);
    assert_holes(entry, state, &[(5.0, 5.0, 5.0)]);
    let [face] = entry.faces(state)[..] else {
        panic!("the bore alone")
    };
    assert!(matches!(
        state.world().face(face).name().body(),
        NameBody::Created { role: Token::Bore, .. }
    ));
}

#[test]
fn a_thread_lies_on_the_bore_of_a_hole_at_a_point_whose_name_carries_a_link() {
    // As in the bug report 2026-11-08-022320: holes at the centres of edges converted into a sketch, whose names hold a
    // region of a sketch with several regions, so a link; the threads of those holes lay on no face.
    let mut part = Part::new(Arc::new(Collect::default()));
    // A block and, apart from it, a circle: the sketch has two regions, named by their bounds.
    let mut edits = rectangle(0.0, 0.0, 20.0, 10.0);
    let centre_edit = edits.len();
    edits.extend([
        SketchEdit::AddPoint {
            position: Vec3::new(30.0, 5.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Circle(CircleEntity {
                center: crate::tests::created(centre_edit),
                radius: 3.0,
            }),
            construction: false,
        },
    ]);
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let bodies = extrude_into(
        &mut part,
        profile,
        &[0, 1],
        ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
        false,
        ToolOperation::NewBody,
    )
    .expect("the block and the cylinder");
    let state = after(&part, bodies);
    let world = state.world();
    // The rim of the cylinder at its end, and the cap it bounds.
    let rim = world
        .edges()
        .iter()
        .map(|(id, _)| world.edge(id))
        .find(|e| {
            matches!(e.curve(), pm_geometry::Curve::Circle(_))
                && e.faces()
                    .any(|f| matches!(f.name().body(), NameBody::Created { role: Token::End, .. }))
        })
        .expect("the rim at the end");
    let cap = rim
        .faces()
        .find(|f| matches!(f.name().body(), NameBody::Created { role: Token::End, .. }))
        .expect("the cap of the cylinder");
    let rim = Reference::new(state, world.edge_name(rim.id()).expect("named")).expect("the rim exists");
    let cap = Reference::new(state, cap.name().clone()).expect("the cap exists");
    let scope: Vec<Reference> = state
        .bodies()
        .iter()
        .map(|&b| Reference::new(state, world.body(b).name().clone()).expect("the body exists"))
        .collect();
    let centres = sketch_on(
        &mut part,
        PlaneChoice::On(cap),
        &[crate::tests::convert(vec![rim], true)],
    );
    let sketch = crate::tests::solved_sketch(&part, centres);
    let centre = sketch
        .points()
        .map(|(_, p)| p.name.clone())
        .find(|n| {
            matches!(
                n.body(),
                NameBody::Created {
                    role: Token::Center,
                    ..
                }
            )
        })
        .expect("the centre of the rim");
    assert_ne!(centre.root(), centre, "the name of the centre carries a link");
    let holes = Holes {
        thread: thread(ThreadExtent::Full),
        ..Holes::through()
    };
    let locations = located(&part, centres, &[centre]);
    let at = drill(&mut part, locations, scope, &holes).expect("the hole");
    let state = after(&part, at);
    let entry = only_thread(state);
    let [(_, faces)] = &entry.holes(state)[..] else {
        panic!("one hole")
    };
    assert_eq!(faces, &entry.faces(state), "the bore of the hole carries the thread");
    assert_eq!(faces.len(), 1);
}

#[test]
fn a_thread_follows_its_bore_through_a_later_cut_and_lies_on_no_face_once_the_bore_is_gone() {
    let holes = Holes {
        thread: thread(ThreadExtent::Full),
        ..Holes::through()
    };
    let (mut part, result, _) = drill_top(&[(3.0, 3.0)], &holes);
    let at = result.expect("the hole");
    let scope = vec![body_reference(&part, at)];
    // A pocket 2 deep over the whole top: the bore now begins at z = 3, the hole still where it was made.
    // The block of `drill_top` is its second feature, after its sketch.
    let block = 1;
    let top = PlaneChoice::On(end_cap(&part, block));
    let pocket = sketch_on(&mut part, top, &rectangle(0.0, 0.0, 20.0, 10.0));
    let pocket = extrude_into(
        &mut part,
        pocket,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(2.0)),
        true,
        ToolOperation::Remove(scope),
    )
    .expect("the pocket");
    let state = after(&part, pocket);
    assert_holes(only_thread(state), state, &[(3.0, 3.0, 5.0)]);
    // A cut through all around the hole takes its bore: the entry stays, but on no face.
    let (mut part, result, _) = drill_top(&[(3.0, 3.0)], &holes);
    let at = result.expect("the hole");
    let top = PlaneChoice::On(end_cap(&part, block));
    let around = sketch_on(&mut part, top, &rectangle(2.0, 2.0, 2.0, 2.0));
    let scope = vec![body_reference(&part, at)];
    let cut = extrude_into(
        &mut part,
        around,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::ThroughAll),
        true,
        ToolOperation::Remove(scope),
    )
    .expect("the cut");
    let state = after(&part, cut);
    assert!(only_thread(state).faces(state).is_empty());
    let holes = only_thread(state).holes(state);
    assert_eq!(holes.len(), 1);
    assert!(holes[0].1.is_empty());
}

#[test]
fn a_pattern_of_a_threaded_hole_drills_every_instance_and_keeps_the_thread_of_the_seed() {
    let holes = Holes {
        thread: thread(ThreadExtent::Full),
        ..Holes::through()
    };
    let (mut part, result, _) = drill_top(&[(3.0, 3.0)], &holes);
    let hole = result.expect("the hole");
    let layout = crate::PatternLayout::Linear {
        first: crate::LinearDirection {
            direction: crate::AxisChoice::Base(crate::BaseAxis::X),
            flip: false,
            spacing: 5.0,
            count: 3,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    };
    let name = part.new_feature_name(layout.kind());
    let seed = crate::Seed::Features(vec![part.features()[hole].name().clone()]);
    let at = part.insert(Feature::Pattern(crate::PatternFeature::new(
        name,
        layout,
        seed,
        Vec::new(),
        false,
    )));
    part.regenerate(at).expect("the holes copy");
    let state = after(&part, at);
    let one = volume(after(&part, hole));
    let before = volume(after(&part, hole - 2));
    assert_volume(volume(state), before - 3.0 * (before - one));
    // The copies of the hole carry no cosmetic thread: only the seed's.
    let entry = only_thread(state);
    assert_holes(entry, state, &[(3.0, 3.0, 5.0)]);
}

#[test]
fn propagated_copies_keep_their_threads_for_a_copied_hole_and_for_a_copied_body() {
    let holes = Holes {
        thread: thread(ThreadExtent::Full),
        ..Holes::through()
    };
    let along_x = |count: u32| crate::PatternLayout::Linear {
        first: crate::LinearDirection {
            direction: crate::AxisChoice::Base(crate::BaseAxis::X),
            flip: false,
            spacing: 5.0,
            count,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    };
    // The hole copied as a feature: a thread per instance, each on the bore of its own hole.
    let (mut part, result, _) = drill_top(&[(3.0, 3.0)], &holes);
    let hole = result.expect("the hole");
    let name = part.new_feature_name(Token::LinearPattern);
    let seed = crate::Seed::Features(vec![part.features()[hole].name().clone()]);
    let at = part.insert(Feature::Pattern(crate::PatternFeature::new(
        name,
        along_x(3),
        seed,
        Vec::new(),
        true,
    )));
    part.regenerate(at).expect("the holes copy");
    let state = after(&part, at);
    let threads: Vec<&ThreadEntry> = state.threads().collect();
    assert_eq!(threads.len(), 3);
    for (entry, x) in threads.iter().zip([3.0, 8.0, 13.0]) {
        assert_holes(entry, state, &[(x, 3.0, 5.0)]);
        assert_eq!(
            entry.creator.owner(),
            if x == 3.0 {
                part.features()[hole].name()
            } else {
                part.features()[at].name()
            }
        );
    }
    // The block with its hole copied as a body 30 along Y: the thread of the copy on the bore of the copy.
    let (mut part, result, _) = drill_top(&[(3.0, 3.0)], &holes);
    let hole = result.expect("the hole");
    let body = crate::tests::body_reference(&part, hole);
    let layout = crate::PatternLayout::Linear {
        first: crate::LinearDirection {
            direction: crate::AxisChoice::Base(crate::BaseAxis::Y),
            flip: false,
            spacing: 30.0,
            count: 2,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
    };
    let name = part.new_feature_name(Token::LinearPattern);
    let seed = crate::Seed::bodies(vec![body]);
    let at = part.insert(Feature::Pattern(crate::PatternFeature::new(
        name,
        layout,
        seed,
        Vec::new(),
        true,
    )));
    part.regenerate(at).expect("the block copies");
    let state = after(&part, at);
    let threads: Vec<&ThreadEntry> = state.threads().collect();
    assert_eq!(threads.len(), 2);
    assert_holes(threads[0], state, &[(3.0, 3.0, 5.0)]);
    assert_holes(threads[1], state, &[(3.0, 33.0, 5.0)]);
}

#[test]
fn a_moved_body_takes_the_threads_of_its_holes_along_and_a_copied_one_copies_them() {
    let holes = Holes {
        thread: thread(ThreadExtent::Full),
        ..Holes::through()
    };
    let up = Vec3::new(0.0, 0.0, 7.0);
    for copy in [false, true] {
        let (mut part, result, _) = drill_top(&[(3.0, 3.0)], &holes);
        let hole = result.expect("the hole");
        let body = body_reference(&part, hole);
        let name = part.new_feature_name(Token::Transform);
        let motion = crate::Motion::Translate(up);
        let at = part.insert(Feature::Transform(crate::TransformFeature::new(
            name,
            vec![body],
            motion,
            copy,
        )));
        part.regenerate(at).expect("the block moves");
        let state = after(&part, at);
        let threads: Vec<&ThreadEntry> = state.threads().collect();
        if copy {
            // The thread of the original stays; the copy has one of its own on the bore of the copy.
            assert_eq!(threads.len(), 2);
            assert_holes(threads[0], state, &[(3.0, 3.0, 5.0)]);
            assert_holes(threads[1], state, &[(3.0, 3.0, 12.0)]);
            assert_eq!(threads[1].creator.owner(), part.features()[at].name());
        } else {
            // The one thread moved with the bore of its hole.
            assert_holes(only_thread(state), state, &[(3.0, 3.0, 12.0)]);
        }
    }
}

#[test]
fn the_thread_of_a_hole_through_two_bodies_moves_only_with_both() {
    let holes = Holes {
        thread: thread(ThreadExtent::Full),
        ..Holes::through()
    };
    // The block and its mirror image in Top below it, one hole through both from the top of the block.
    let (mut part, block) = high_block();
    let body = body_reference(&part, block);
    let name = part.new_feature_name(Token::Mirror);
    let mirror = part.insert(Feature::Mirror(crate::MirrorFeature::new(
        name,
        PlaneChoice::Base(BasePlane::Top),
        crate::Seed::bodies(vec![body.clone()]),
        false,
    )));
    part.regenerate(mirror).expect("the image");
    let image = {
        let state = after(&part, mirror);
        let id = state.bodies()[1];
        Reference::new(state, state.world().body(id).name().clone()).expect("the image exists")
    };
    let top = PlaneChoice::On(end_cap(&part, block));
    let (sketch, names) = points_on(&mut part, top, &[(3.0, 3.0)]);
    let locations = located(&part, sketch, &names);
    drill(&mut part, locations, vec![body.clone(), image.clone()], &holes).expect("the hole through both");
    let down = crate::Motion::Translate(Vec3::new(0.0, 0.0, -7.0));
    for (bodies, z) in [(vec![image.clone()], 5.0), (vec![body, image], -2.0)] {
        let mut part = part.clone();
        let name = part.new_feature_name(Token::Transform);
        let feature = crate::TransformFeature::new(name, bodies, down.clone(), false);
        let at = part.insert(Feature::Transform(feature));
        part.regenerate(at).expect("moves");
        let state = after(&part, at);
        let holes = only_thread(state).holes(state);
        let [(placement, faces)] = holes.as_slice() else {
            panic!("one hole");
        };
        assert_eq!(faces.len(), 2, "a bore in each body");
        assert!(
            placement.axis.origin().dist(Vec3::new(3.0, 3.0, z)) < 1e-9,
            "{:?}",
            placement.axis
        );
    }
}
