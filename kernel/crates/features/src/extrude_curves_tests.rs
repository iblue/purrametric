//! Tests of the Extrude of curves without a plane of a sketch into a surface: Edges of bodies, construction curves and
//! the curves of a spatial sketch; the plane they lie in and the side their sense or a chosen direction gives; curves
//! in no plane read over the plane across the direction; the copies of a pattern and a mirror as images of the seed's
//! sheet; the ends that are lengths; and the failures a user can cause.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_geometry::CurveEval;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Box3, Transform, Vec3};
use pm_operations::SweepError;
use pm_topology::BodyId;

use crate::plane_tests::sketch_of_objects;
use crate::prelude::*;
use crate::seed_tests::{along_x, mirror, pattern};
use crate::surface_tests::{area, polyline, sheets};
use crate::tests::{Collect, circle, extrude_into, failure, rectangle, sketch_on};
use crate::tool_tests::{reference, sketch_on as sketch_in};
use crate::{
    AngularSpacing, AxisChoice, BaseAxis, BasePlane, CircularDirection, Draft, EndCondition, EndObject, ExtrudeExtent,
    ExtrudeFeature, ExtrudeStart, Feature, FeatureError, HelixFeature, HelixSize, OperationError, ParameterError, Part,
    PatternLayout, PlaneChoice, ProfileResult, ReferenceError, Seed, State, ToolOperation,
};

fn new_part() -> Part {
    Part::new(Arc::new(Collect::default()))
}

fn blind(length: f64) -> ExtrudeExtent {
    ExtrudeExtent::OneSide(EndCondition::Blind(length))
}

/// Inserts `feature` at the marker and regenerates it; its index or the error of the feature.
fn inserted(part: &mut Part, feature: ExtrudeFeature) -> Result<usize, FeatureError> {
    let at = part.insert(Feature::Extrude(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The surface Extrude of `profile` by `extent` along `direction`, reversed with `flip`, in `part`.
fn surface(
    part: &mut Part,
    profile: Vec<Reference>,
    extent: ExtrudeExtent,
    direction: Option<AxisChoice>,
    flip: bool,
) -> ExtrudeFeature {
    let name = part.new_feature_name(Token::Extrude);
    ExtrudeFeature::new(name, profile, extent, flip, ProfileResult::Surface).with_direction(direction)
}

/// Inserts the surface Extrude of [`surface`] and regenerates it; its index or the error.
fn sheet(
    part: &mut Part,
    profile: Vec<Reference>,
    extent: ExtrudeExtent,
    direction: Option<AxisChoice>,
    flip: bool,
) -> Result<usize, FeatureError> {
    let feature = surface(part, profile, extent, direction, flip);
    inserted(part, feature)
}

/// A box of `size` (along x, y, z) with its lower corner at `corner` on Top, a body of its own; the index of its
/// extrusion.
fn cuboid(part: &mut Part, corner: (f64, f64), size: (f64, f64, f64)) -> usize {
    let sketch = sketch_on(
        part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(corner.0, corner.1, size.0, size.1),
    );
    let extent = blind(size.2);
    extrude_into(part, sketch, &[0], extent, false, ToolOperation::NewBody).expect("the box extrudes")
}

/// The references to the Edges of the state after the last feature whose ends satisfy `keep`: their vertices, or the
/// start of the curve of a ring Edge, which has none; in the order of the bodies and of their Edges.
fn edges_where(part: &Part, keep: impl Fn(&[Vec3]) -> bool) -> Vec<Reference> {
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let world = state.world();
    let mut found = Vec::new();
    for &body in state.bodies() {
        for edge in world.body(body).edges() {
            let mut points: Vec<Vec3> = edge.vertices().map(|v| v.point()).collect();
            if points.is_empty() {
                let raw = world.edge(edge.id());
                points.push(raw.curve().eval(raw.t0()));
            }
            if keep(&points) {
                let name = edge.name().expect("an Edge of a finished feature is named").clone();
                found.push(Reference::new(state, name).expect("the Edge exists"));
            }
        }
    }
    found
}

/// True if every point lies at the height `z`.
fn at_height(points: &[Vec3], z: f64) -> bool {
    points.iter().all(|p| (p.z - z).abs() < 1e-9)
}

/// True for the two ends of an Edge along z.
fn upright(points: &[Vec3]) -> bool {
    matches!(points, [a, b] if (a.x - b.x).abs() < 1e-9 && (a.y - b.y).abs() < 1e-9 && (a.z - b.z).abs() > 1e-6)
}

/// The box of `body` in `state`.
fn box_of(state: &State, body: BodyId) -> Box3 {
    state.world().body(body).bounding_box(&Transform::IDENTITY)
}

/// The one sheet of the state after `at`.
fn the_sheet(part: &Part, at: usize) -> (&State, BodyId) {
    let state = part.state_after(at).expect("computed");
    let [sheet] = sheets(state)[..] else {
        panic!("one sheet: {:?}", sheets(state));
    };
    (state, sheet)
}

/// The lowest and the highest z of the one sheet of the state after `at`.
fn heights(part: &Part, at: usize) -> (f64, f64) {
    let (state, sheet) = the_sheet(part, at);
    let bounds = box_of(state, sheet);
    (bounds.min.z, bounds.max.z)
}

/// True if `a` and `b` are the same pair of heights.
fn same_heights(a: (f64, f64), b: (f64, f64)) -> bool {
    (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9
}

/// The failure of the parameters `result` holds.
fn parameter_error(result: Result<usize, FeatureError>) -> ParameterError {
    match result {
        Err(FeatureError::Parameter(error)) => error,
        other => panic!("a failure of the parameters, got {other:?}"),
    }
}

/// True if `result` failed in the extrusion of the curves because a contour comes back onto its sheet.
fn crosses_itself(result: &Result<usize, FeatureError>) -> bool {
    let Err(FeatureError::Operation(failure)) = result else {
        return false;
    };
    matches!(failure.error, OperationError::Sweep(SweepError::CrossesItself(..)))
}

/// Asserts that the sheet `copy` of `state` is the image of the sheet `seed` under `motion`: the same area, and every
/// vertex of each the image of a vertex of the other.
fn assert_image(state: &State, seed: BodyId, copy: BodyId, motion: &Transform) {
    let world = state.world();
    assert!((area(state, seed) - area(state, copy)).abs() < 1e-8, "the areas");
    let images: Vec<Vec3> = world
        .body(seed)
        .vertices()
        .map(|v| motion.apply_point(v.point()))
        .collect();
    let points: Vec<Vec3> = world.body(copy).vertices().map(|v| v.point()).collect();
    assert_eq!(images.len(), points.len(), "the vertices");
    for p in &images {
        assert!(
            points.iter().any(|q| q.dist(*p) < 1e-9),
            "{p:?} is no vertex of the copy: {points:?}"
        );
    }
    let (a, b) = (box_of(state, seed), box_of(state, copy));
    let xyz = |v: Vec3| [v.x, v.y, v.z];
    let [p, q] = [a.min, a.max].map(|p| xyz(motion.apply_point(p)));
    let (low, high) = (xyz(b.min), xyz(b.max));
    for axis in 0..3 {
        assert!(
            (p[axis].min(q[axis]) - low[axis]).abs() < 1e-9 && (p[axis].max(q[axis]) - high[axis]).abs() < 1e-9,
            "the box along {axis}"
        );
    }
}

#[test]
fn the_upper_edges_of_a_box_without_a_direction_give_a_band_of_their_sense_and_flip_turns_it() {
    let mut part = new_part();
    cuboid(&mut part, (0.0, 0.0), (20.0, 10.0, 5.0));
    let top = edges_where(&part, |p| at_height(p, 5.0));
    assert_eq!(top.len(), 4);
    let spans = [false, true].map(|flip| {
        let mut part = part.clone();
        let at = sheet(&mut part, top.clone(), blind(3.0), None, flip).expect("a band");
        let (state, band) = the_sheet(&part, at);
        assert!((area(state, band) - 60.0 * 3.0).abs() < 1e-8, "{}", area(state, band));
        heights(&part, at)
    });
    let (up, down) = ((5.0, 8.0), (2.0, 5.0));
    assert!(
        same_heights(spans[0], up) && same_heights(spans[1], down)
            || same_heights(spans[0], down) && same_heights(spans[1], up),
        "{spans:?}"
    );
}

#[test]
fn a_circle_edge_keeps_its_side_at_every_radius() {
    let sides: Vec<bool> = [0.5, 5.0, 50.0]
        .into_iter()
        .map(|radius| {
            let mut part = new_part();
            let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, radius));
            extrude_into(&mut part, sketch, &[0], blind(4.0), false, ToolOperation::NewBody).expect("a cylinder");
            let rim = edges_where(&part, |p| at_height(p, 4.0));
            let at = sheet(&mut part, rim, blind(2.0), None, false).expect("a band");
            let (state, band) = the_sheet(&part, at);
            let expected = TAU * radius * 2.0;
            assert!((area(state, band) - expected).abs() < 1e-8 * expected, "{radius}");
            let (low, high) = heights(&part, at);
            assert!(same_heights((low, high), (4.0, 6.0)) || same_heights((low, high), (2.0, 4.0)));
            same_heights((low, high), (4.0, 6.0))
        })
        .collect();
    assert!(sides.iter().all(|&up| up == sides[0]), "{sides:?}");
}

#[test]
fn the_same_edges_moved_rigidly_give_the_moved_sheet() {
    let sheet_of = |corner: (f64, f64)| {
        let mut part = new_part();
        cuboid(&mut part, corner, (20.0, 10.0, 5.0));
        let top = edges_where(&part, |p| at_height(p, 5.0));
        let at = sheet(&mut part, top, blind(3.0), None, false).expect("a band");
        let (state, band) = the_sheet(&part, at);
        let bounds = box_of(state, band);
        (area(state, band), bounds.min, bounds.max)
    };
    let (area, low, high) = sheet_of((0.0, 0.0));
    let (moved, moved_low, moved_high) = sheet_of((30.0, -7.0));
    let shift = Vec3::new(30.0, -7.0, 0.0);
    assert!((area - moved).abs() < 1e-8);
    assert!(moved_low.dist(low + shift) < 1e-9 && moved_high.dist(high + shift) < 1e-9);
}

/// The profiles of the copy test: the loop of the upper Edges of the box without a direction and with the direction of
/// an upright Edge, and one upper Edge along x with that direction.
#[derive(Clone, Copy, Debug)]
enum Profile {
    LoopWithoutDirection,
    LoopAlongEdge,
    StraightEdgeAlongEdge,
}

/// A part with the box of 4 × 3 × 2 at (5, 2) on Top and a sheet of `profile` extruded by 1, the box and the sheet
/// made by features of the part; the names of the seed features and the index of the sheet.
fn seeded(profile: Profile) -> (Part, Vec<Name>, usize) {
    let mut part = new_part();
    let cube = cuboid(&mut part, (5.0, 2.0), (4.0, 3.0, 2.0));
    let mut seeds = vec![part.features()[cube].name().clone()];
    let top = edges_where(&part, |p| at_height(p, 2.0));
    let along_x = edges_where(
        &part,
        |p| matches!(p, [a, b] if at_height(p, 2.0) && (a.y - b.y).abs() < 1e-9),
    )
    .into_iter()
    .next()
    .expect("an upper Edge along x");
    let up = edges_where(&part, upright).into_iter().next().expect("an upright Edge");
    let direction = Some(AxisChoice::On(up));
    let (profile, direction) = match profile {
        Profile::LoopWithoutDirection => (top, None),
        Profile::LoopAlongEdge => (top, direction),
        Profile::StraightEdgeAlongEdge => (vec![along_x], direction),
    };
    let at = sheet(&mut part, profile, blind(1.0), direction, false).expect("a sheet");
    seeds.push(part.features()[at].name().clone());
    (part, seeds, at)
}

#[test]
fn every_copy_of_a_sheet_of_edges_is_the_image_of_the_seed_sheet() {
    let quarter = PatternLayout::Circular {
        axis: AxisChoice::Base(BaseAxis::Z),
        flip: false,
        first: CircularDirection {
            spacing: AngularSpacing::Instance(PI / 2.0),
            count: 2,
            increment: 0.0,
        },
        second: None,
    };
    for profile in [
        Profile::LoopWithoutDirection,
        Profile::LoopAlongEdge,
        Profile::StraightEdgeAlongEdge,
    ] {
        // A pattern of the layout, or with none a mirror in the Right plane, and the motion of its copy.
        let copies: [(&str, Option<PatternLayout>, Transform); 3] = [
            (
                "linear",
                Some(along_x(30.0, 2)),
                Transform::from_translation(Vec3::new(30.0, 0.0, 0.0)),
            ),
            (
                "circular",
                Some(quarter.clone()),
                Transform::from_rotation_about(Vec3::ZERO, Vec3::Z, PI / 2.0),
            ),
            ("mirror", None, Transform::from_reflection(Vec3::ZERO, Vec3::X)),
        ];
        for (kind, layout, motion) in copies {
            let (mut part, seeds, _) = seeded(profile);
            let seed = Seed::Features(seeds);
            let at = match layout {
                Some(layout) => pattern(&mut part, layout, seed),
                None => mirror(&mut part, seed),
            }
            .unwrap_or_else(|e| panic!("{profile:?} {kind}: {e:?}"));
            let state = part.state_after(at).expect("computed");
            let [seed, copy] = sheets(state)[..] else {
                panic!(
                    "{profile:?} {kind}: the seed's sheet and its copy, got {:?}",
                    sheets(state)
                );
            };
            assert_image(state, seed, copy, &motion);
        }
    }
}

#[test]
fn an_s_of_edges_with_a_direction_keeps_its_side_through_no_area_and_without_one_has_none() {
    // The upper Edges of walls of three S on Top, of positive, no and negative area closed by their chords.
    let shapes = [
        [(0.0, 0.0), (1.0, 2.0), (2.0, -1.0), (3.0, 0.0)],
        [(0.0, 0.0), (1.0, 1.0), (2.0, -1.0), (3.0, 0.0)],
        [(0.0, 0.0), (1.0, 1.0), (2.0, -2.0), (3.0, 0.0)],
    ];
    for (k, shape) in shapes.iter().enumerate() {
        let mut part = new_part();
        let names = sketch_in(&mut part, BasePlane::Top, &polyline(shape));
        let lines = (4..7).map(|i| reference(&part, &names[i][0])).collect();
        sheet(&mut part, lines, blind(2.0), None, false).expect("a wall");
        let upper = edges_where(&part, |p| at_height(p, 2.0));
        assert_eq!(upper.len(), 3);
        let up = Some(AxisChoice::Base(BaseAxis::Z));
        for (flip, expected) in [(false, (2.0, 3.0)), (true, (1.0, 2.0))] {
            let mut part = part.clone();
            let at = sheet(&mut part, upper.clone(), blind(1.0), up.clone(), flip).expect("a sheet");
            let state = part.state_after(at).expect("computed");
            let bands = sheets(state);
            let bounds = box_of(state, bands[1]);
            assert!(same_heights((bounds.min.z, bounds.max.z), expected), "{k} {flip}");
        }
        let without = sheet(&mut part.clone(), upper.clone(), blind(1.0), None, false);
        match k {
            1 => assert_eq!(parameter_error(without), ParameterError::ProfileWithoutSide),
            _ => assert!(without.is_ok(), "{k}: {without:?}"),
        }
    }
}

/// The helix of pitch 2 and 1.5 revolutions about the circle of radius 2 about (20, 0) on Top, its axis along z; the
/// part, the reference to the helix and to the points of the sketch.
fn helix() -> (Part, Reference, Vec<Reference>) {
    let (mut part, points, [_, _, circle]) = sketch_of_objects();
    let name = part.new_feature_name(Token::Helix);
    let size = HelixSize::PitchRevolutions {
        pitch: 2.0,
        revolutions: 1.5,
    };
    let feature = HelixFeature::new(name.clone(), circle, size, 0.0, false, 0.0, false);
    let at = part.insert(Feature::Helix(feature));
    part.regenerate(at).expect("a helix");
    let helix = reference(&part, &name);
    (part, helix, points)
}

#[test]
fn a_helix_extruded_along_its_axis_is_a_band_below_its_pitch_and_crosses_itself_beyond_it() {
    let (part, helix, points) = helix();
    let up = Some(AxisChoice::Base(BaseAxis::Z));
    let mut no_direction = part.clone();
    assert_eq!(
        parameter_error(sheet(&mut no_direction, vec![helix.clone()], blind(1.0), None, false)),
        ParameterError::ProfileInNoPlane
    );
    // Below the pitch: its projection, 1.5 turns of radius 2, times the length.
    let mut band = part.clone();
    let at = sheet(&mut band, vec![helix.clone()], blind(1.0), up.clone(), false).expect("a band");
    let (state, sheet_body) = the_sheet(&band, at);
    let expected = 1.5 * TAU * 2.0 * 1.0;
    assert!(
        (area(state, sheet_body) - expected).abs() < 1e-6,
        "{}",
        area(state, sheet_body)
    );
    let mut covered = part.clone();
    let result = sheet(&mut covered, vec![helix.clone()], blind(3.0), up.clone(), false);
    assert!(crosses_itself(&result), "{result:?}");
    // Read over the plane across its axis, it reaches a vertex only by parts.
    let mut to_vertex = part.clone();
    let end = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Vertex(points[2].clone())));
    assert_eq!(
        parameter_error(sheet(&mut to_vertex, vec![helix], end, up, false)),
        ParameterError::EndTrimsSurface
    );
}

#[test]
fn a_straight_edge_needs_a_direction_that_leaves_its_line() {
    let mut part = new_part();
    cuboid(&mut part, (0.0, 0.0), (20.0, 10.0, 5.0));
    let along_x = edges_where(
        &part,
        |p| matches!(p, [a, b] if at_height(p, 5.0) && (a.y - b.y).abs() < 1e-9),
    );
    let edge = vec![along_x[0].clone()];
    assert_eq!(
        parameter_error(sheet(&mut part.clone(), edge.clone(), blind(3.0), None, false)),
        ParameterError::ProfileInNoPlane
    );
    let across = Some(AxisChoice::Base(BaseAxis::Z));
    let mut with = part.clone();
    let at = sheet(&mut with, edge.clone(), blind(3.0), across, false).expect("a band");
    let (state, band) = the_sheet(&with, at);
    assert!((area(state, band) - 60.0).abs() < 1e-8);
    assert!(same_heights(heights(&with, at), (5.0, 8.0)));
    let along = Some(AxisChoice::Base(BaseAxis::X));
    assert_eq!(
        parameter_error(sheet(&mut part, edge, blind(3.0), along, false)),
        ParameterError::ProfileAlongPath
    );
}

#[test]
fn a_profile_of_a_sketch_and_edges_or_of_branching_edges_fails() {
    let mut part = new_part();
    cuboid(&mut part, (0.0, 0.0), (20.0, 10.0, 5.0));
    let names = sketch_in(&mut part, BasePlane::Top, &polyline(&[(30.0, 0.0), (40.0, 0.0)]));
    let line = reference(&part, &names[2][0]);
    let top = edges_where(&part, |p| at_height(p, 5.0));
    let mixed = vec![line, top[0].clone()];
    assert_eq!(
        parameter_error(sheet(&mut part.clone(), mixed, blind(1.0), None, false)),
        ParameterError::ProfileOfSketchAndEdges
    );
    // The upper Edges and an upright one: three meet at a corner.
    let corner = Vec3::new(20.0, 10.0, 5.0);
    let at_corner = |p: &[Vec3]| p.iter().any(|q| q.dist(corner) < 1e-9);
    let branching = edges_where(&part, |p| at_corner(p) && (at_height(p, 5.0) || upright(p)));
    assert_eq!(branching.len(), 3);
    assert!(matches!(
        parameter_error(sheet(&mut part, branching, blind(1.0), None, false)),
        ParameterError::ProfileBranches(edges) if edges.len() == 3
    ));
}

#[test]
fn the_ends_of_a_planar_profile_of_edges_are_lengths() {
    let mut part = new_part();
    cuboid(&mut part, (0.0, 0.0), (20.0, 10.0, 5.0));
    cuboid(&mut part, (30.0, 0.0), (2.0, 2.0, 9.0));
    let top = edges_where(&part, |p| at_height(p, 5.0));
    let high = edges_where(&part, |p| at_height(p, 9.0));
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let vertex = {
        let corner = Vec3::new(30.0, 0.0, 9.0);
        let world = state.world();
        let v = state
            .bodies()
            .iter()
            .flat_map(|&b| world.body(b).vertices())
            .find(|v| v.point().dist(corner) < 1e-9);
        let name = v.expect("the corner").name().expect("named").clone();
        Reference::new(state, name).expect("the vertex")
    };
    assert_eq!(high.len(), 4);
    let up = Some(AxisChoice::Base(BaseAxis::Z));
    // Up to the vertex: the length to the plane through it parallel to the profile.
    let mut to_vertex = part.clone();
    let end = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Vertex(vertex)));
    let at = sheet(&mut to_vertex, top.clone(), end, up.clone(), false).expect("up to the vertex");
    assert!(same_heights(heights_of_last(&to_vertex, at), (5.0, 9.0)));
    // Through all reaches beyond every body.
    let mut through = part.clone();
    let end = ExtrudeExtent::OneSide(EndCondition::ThroughAll);
    let at = sheet(&mut through, top.clone(), end, up.clone(), false).expect("through all");
    assert!(heights_of_last(&through, at).1 > 9.0);
    // A start offset moves the profile along the direction.
    let mut offset = part.clone();
    let feature =
        surface(&mut offset, top.clone(), blind(3.0), up.clone(), false).with_start(ExtrudeStart::Offset(2.0));
    let at = inserted(&mut offset, feature).expect("offset");
    assert!(same_heights(heights_of_last(&offset, at), (7.0, 10.0)));
    // A surface has no draft.
    let draft = Draft {
        angle: 0.1,
        outward: true,
    };
    let feature = surface(&mut part, top, blind(3.0), up, false).with_drafts(Some(draft), None);
    assert_eq!(
        parameter_error(inserted(&mut part, feature)),
        ParameterError::DraftOnSurface
    );
}

/// The lowest and the highest z of the last sheet of the state after `at`.
fn heights_of_last(part: &Part, at: usize) -> (f64, f64) {
    let state = part.state_after(at).expect("computed");
    let last = *sheets(state).last().expect("a sheet");
    let bounds = box_of(state, last);
    (bounds.min.z, bounds.max.z)
}

#[test]
fn a_direction_in_the_plane_of_the_edges_carries_them_within_it_by_a_length_and_ends_at_no_vertex() {
    let mut part = new_part();
    cuboid(&mut part, (0.0, 0.0), (20.0, 10.0, 5.0));
    // The L of the upper Edges at the corner (20, 10, 5), and a diagonal on Top as the direction.
    let corner = Vec3::new(20.0, 10.0, 5.0);
    let l = edges_where(&part, |p| at_height(p, 5.0) && p.iter().any(|q| q.dist(corner) < 1e-9));
    assert_eq!(l.len(), 2);
    let names = sketch_in(&mut part, BasePlane::Top, &polyline(&[(0.0, 0.0), (1.0, 1.0)]));
    let diagonal = Some(AxisChoice::On(reference(&part, &names[2][0])));
    let mut within = part.clone();
    let at = sheet(&mut within, l.clone(), blind(2.0), diagonal.clone(), false).expect("a sheet in the plane");
    let (state, band) = the_sheet(&within, at);
    // Two parallelograms of sides 10 and 20 at 45° to a length of 2.
    let expected = (10.0 + 20.0) * 2.0 * pm_numerics::sin(PI / 4.0);
    assert!((area(state, band) - expected).abs() < 1e-8, "{}", area(state, band));
    assert!(same_heights(heights(&within, at), (5.0, 5.0)));
    let vertex = {
        let world = state.world();
        let v = state
            .bodies()
            .iter()
            .flat_map(|&b| world.body(b).vertices())
            .find(|v| v.point().dist(Vec3::ZERO) < 1e-9);
        Reference::new(state, v.expect("the corner").name().expect("named").clone()).expect("the vertex")
    };
    let end = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Vertex(vertex)));
    assert_eq!(
        parameter_error(sheet(&mut part, l, end, diagonal, false)),
        ParameterError::DirectionInSketchPlane
    );
}

#[test]
fn a_chain_of_a_planar_sketch_that_crosses_itself_fails() {
    let mut part = new_part();
    let names = sketch_in(
        &mut part,
        BasePlane::Top,
        &polyline(&[(0.0, 0.0), (10.0, 0.0), (10.0, 5.0), (5.0, -5.0)]),
    );
    let lines = (4..7).map(|i| reference(&part, &names[i][0])).collect();
    let result = sheet(&mut part, lines, blind(2.0), None, false);
    assert!(crosses_itself(&result), "{result:?}");
}

#[test]
fn an_edge_that_is_gone_is_lost() {
    let mut part = new_part();
    let cube = cuboid(&mut part, (0.0, 0.0), (20.0, 10.0, 5.0));
    let top = edges_where(&part, |p| at_height(p, 5.0));
    let at = sheet(&mut part, top, blind(3.0), None, false).expect("a band");
    part.remove(cube);
    let (failed, error) = failure(&mut part, 0);
    assert_eq!(failed, at - 1);
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::Lost)),
        "{error:?}"
    );
}

#[test]
fn a_curve_feature_is_no_seed_and_a_sheet_of_it_has_nothing_that_moves() {
    let mut part = new_part();
    cuboid(&mut part, (5.0, 2.0), (4.0, 3.0, 2.0));
    let edge = edges_where(
        &part,
        |p| matches!(p, [a, b] if at_height(p, 2.0) && (a.y - b.y).abs() < 1e-9),
    );
    let rebuild = pm_geometric_algorithms::Rebuild {
        degree: 3,
        method: pm_geometric_algorithms::RebuildMethod::Count(4),
        hold_ends: true,
        hold_tangents: false,
        keep_corners: false,
    };
    let name = part.new_feature_name(Token::EditCurve);
    let feature = crate::EditCurveFeature::new(name.clone(), edge[..1].to_vec(), rebuild, Vec::new(), None);
    let at = part.insert(Feature::EditCurve(feature));
    part.regenerate(at).expect("the curve regenerates");
    let curve = reference(&part, &name);
    let sheet_at = sheet(
        &mut part,
        vec![curve],
        blind(1.0),
        Some(AxisChoice::Base(BaseAxis::Z)),
        false,
    )
    .expect("a sheet of the curve");
    let sheet_name = part.features()[sheet_at].name().clone();
    assert!(part.features()[at].is_construction() && !part.features()[sheet_at].is_construction());
    // A construction curve changes no body, as a sketch does not; the sheet of a curve of the model, which a copy
    // resolves again, would lie on the seed's.
    for (seed, why) in [
        (name, "a curve feature"),
        (sheet_name, "a sheet of a curve that does not move"),
    ] {
        let error = pattern(&mut part.clone(), along_x(30.0, 2), Seed::Features(vec![seed.clone()]));
        let Err(FeatureError::Parameter(ParameterError::NotPatternable { feature })) = &error else {
            panic!("{why}: {error:?}");
        };
        assert_eq!(*feature, seed, "{why}");
    }
}
