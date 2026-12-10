//! Tests of the thin feature of Extrude, Revolve and Sweep: the wall of a U extruded into a channel with its faces
//! named after the moved curves and the points at its ends, its mirrored copy, every option of Extrude on the wall
//! against the same option on a region drawn as the outline of the wall, a cup revolved from two lines, a wall swept
//! along a line, the thickness as a number of the feature, and the failures a user can cause.

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_expression::Number;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
use pm_operations::SweepError;
use pm_sketch::{EntityGeometry, LineEntity, SketchEdit};
use pm_topology::{BodyKind, Closedness};

use crate::prelude::*;
use crate::seed_tests::mirror;
use crate::surface_sketch_tests::{cylinder, line_edits, middle_of, surface_sketch};
use crate::surface_tests::polyline;
use crate::tests::{Collect, created, face_reference, rectangle};
use crate::tool_tests::{reference, region, sketch_on};
use crate::{
    AxisChoice, BasePlane, Draft, EndCondition, EndObject, ExtrudeExtent, ExtrudeFeature, ExtrudeStart, Feature,
    FeatureError, FeatureParameter, LoftFeature, LoftPoints, OperationError, ParameterError, Part, PlaneChoice,
    ProfileResult, ReferenceError, RevolveExtent, RevolveFeature, Seed, State, SweepFeature, ThinWall, ToolOperation,
};

/// The thickness of the walls of these tests, in mm.
const THICKNESS: f64 = 2.0;

/// The corners of the U of these tests: down the left side, along the bottom, up the right side. Its front, right of
/// it seen from +z, lies outside.
const U: [(f64, f64); 4] = [(0.0, 10.0), (0.0, 0.0), (20.0, 0.0), (20.0, 10.0)];

/// The corners of the outline of the wall of [`U`] with [`THICKNESS`] in front, counterclockwise.
const U_WALL: [(f64, f64); 8] = [
    (-2.0, -2.0),
    (22.0, -2.0),
    (22.0, 10.0),
    (20.0, 10.0),
    (20.0, 0.0),
    (0.0, 0.0),
    (0.0, 10.0),
    (-2.0, 10.0),
];

/// The area of [`U_WALL`]: the box of 24 × 12 less the inside of the U, 20 × 10.
const U_WALL_AREA: f64 = 24.0 * 12.0 - 20.0 * 10.0;

/// How closely the volume of a wall matches that of the region drawn as its outline, and of a closed form, in mm³:
/// the target of the mass properties ([`LINEAR_RESOLUTION`]) on volumes of a few thousand mm³.
pub(crate) const VOLUME_TOLERANCE: f64 = 1e-6;

pub(crate) fn new_part() -> Part {
    Part::new(Arc::new(Collect::default()))
}

/// The edits of the closed polygon through `corners`: its points (edits 0 to n − 1) and its lines (edits n to 2 n − 1).
pub(crate) fn polygon(corners: &[(f64, f64)]) -> Vec<SketchEdit> {
    let n = corners.len();
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for i in 0..n {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created((i + 1) % n),
            }),
            construction: false,
        });
    }
    edits
}

/// The sketch of [`U`] on Top in `part`: the references to its three lines, and the names of its edits.
fn u_on_top(part: &mut Part) -> (Vec<Reference>, Vec<Vec<Name>>) {
    let names = sketch_on(part, BasePlane::Top, &polyline(&U));
    let lines = (4..7).map(|i| reference(part, &names[i][0])).collect();
    (lines, names)
}

/// The volume of all solids of `state`.
pub(crate) fn solid_volume(state: &State) -> f64 {
    let world = state.world();
    state
        .bodies()
        .iter()
        .filter(|&&b| world.body(b).kind() == BodyKind::Solid)
        .map(|&b| {
            world
                .body(b)
                .mass_properties(LINEAR_RESOLUTION)
                .expect("converges")
                .volume
        })
        .sum()
}

/// Inserts `feature` into `part` and regenerates it: its index, or the error of the feature.
pub(crate) fn inserted(part: &mut Part, feature: Feature) -> Result<usize, FeatureError> {
    let at = part.insert(feature);
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The extrusion of `profile` by `extent` building `result`, named as the next extrusion of `part`.
fn extrusion(part: &mut Part, profile: Vec<Reference>, extent: ExtrudeExtent, result: ProfileResult) -> ExtrudeFeature {
    ExtrudeFeature::new(part.new_feature_name(Token::Extrude), profile, extent, false, result)
}

fn blind(length: f64) -> ExtrudeExtent {
    ExtrudeExtent::OneSide(EndCondition::Blind(length))
}

fn thin(wall: ThinWall) -> ProfileResult {
    ProfileResult::Thin {
        operation: ToolOperation::NewBody,
        wall,
    }
}

#[test]
fn a_wall_gives_its_distances_and_refuses_a_thickness_not_above_zero() {
    assert_eq!(ThinWall::Front(3.0).distances(), (3.0, 0.0));
    assert_eq!(ThinWall::Back(3.0).distances(), (0.0, 3.0));
    assert_eq!(ThinWall::Symmetric(3.0).distances(), (1.5, 1.5));
    assert_eq!(ThinWall::TwoSides { front: 1.0, back: 2.0 }.distances(), (1.0, 2.0));
    for wall in [ThinWall::Front(1.0), ThinWall::Back(1.0), ThinWall::Symmetric(1.0)] {
        assert_eq!(wall.check(), Ok(()));
    }
    for (wall, length) in [
        (ThinWall::Front(0.0), 0.0),
        (ThinWall::Back(-1.0), -1.0),
        (ThinWall::TwoSides { front: 1.0, back: 0.0 }, 0.0),
        (ThinWall::TwoSides { front: -2.0, back: 0.0 }, -2.0),
    ] {
        assert_eq!(wall.check(), Err(ParameterError::LengthNotPositive { length }));
    }
}

#[test]
fn a_u_extrudes_into_a_channel_with_sharp_corners_and_faces_named_after_the_moved_curves() {
    let mut part = new_part();
    let (lines, names) = u_on_top(&mut part);
    let feature = extrusion(&mut part, lines, blind(5.0), thin(ThinWall::Front(THICKNESS)));
    let at = inserted(&mut part, Feature::Extrude(feature)).expect("a channel");
    let state = part.state_after(at).expect("computed");
    assert!((solid_volume(state) - U_WALL_AREA * 5.0).abs() < VOLUME_TOLERANCE);
    let [body] = state.bodies()[..] else {
        panic!("one solid, got {:?}", state.bodies());
    };
    let shell = state.world().body(body).outer_shell().expect("a shell");
    assert_eq!(shell.closedness(), Closedness::Closed);

    let sketch = part.features()[0].name().clone();
    let extrude = part.features()[at].name().clone();
    let entities: Vec<Name> = (4..7).map(|i| names[i][0].clone()).collect();
    let moved = |role: Token, entity: &Name| Name::created(sketch.clone(), role, vec![entity.clone()]);
    let side = |source: Name| Name::created(extrude.clone(), Token::Side, vec![source]);
    let mut expected: Vec<Name> = entities
        .iter()
        .flat_map(|e| [side(moved(Token::Front, e)), side(moved(Token::Back, e))])
        .chain([names[0][0].clone(), names[3][0].clone()].map(side))
        .chain([Token::Start, Token::End].map(|role| Name::created(extrude.clone(), role, entities.clone())))
        .collect();
    expected.sort();
    let mut faces: Vec<Name> = state.world().body(body).faces().map(|f| f.name().clone()).collect();
    faces.sort();
    assert_eq!(faces, expected, "the back at distance 0 is the U itself, named Back");
}

#[test]
fn a_mirrored_copy_of_a_thin_extrusion_is_the_image_of_its_wall() {
    // Mirrored in Right (x = 0), the copy of the channel has the same volume, its centroid mirrored.
    let mut part = new_part();
    let (lines, _) = u_on_top(&mut part);
    let feature = extrusion(&mut part, lines, blind(5.0), thin(ThinWall::Front(THICKNESS)));
    let at = inserted(&mut part, Feature::Extrude(feature)).expect("a channel");
    let name = part.features()[at].name().clone();
    mirror(&mut part, Seed::Features(vec![name])).expect("mirrors");
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let [first, second] = state.bodies()[..] else {
        panic!("the channel and its image, got {:?}", state.bodies());
    };
    let mass = |body| {
        state
            .world()
            .body(body)
            .mass_properties(LINEAR_RESOLUTION)
            .expect("converges")
    };
    let (one, other) = (mass(first), mass(second));
    assert!((one.volume - U_WALL_AREA * 5.0).abs() < VOLUME_TOLERANCE);
    assert!((other.volume - one.volume).abs() < VOLUME_TOLERANCE);
    let image = Vec3::new(-one.centroid.x, one.centroid.y, one.centroid.z);
    assert!(
        other.centroid.dist(image) < LINEAR_RESOLUTION,
        "{:?} against {image:?}",
        other.centroid
    );
}

#[test]
fn a_change_of_the_thickness_keeps_every_name_of_a_face() {
    let faces = |wall: ThinWall| {
        let mut part = new_part();
        let (lines, _) = u_on_top(&mut part);
        let feature = extrusion(&mut part, lines, blind(5.0), thin(wall));
        let at = inserted(&mut part, Feature::Extrude(feature)).expect("a channel");
        let state = part.state_after(at).expect("computed");
        let mut names: Vec<Name> = state.world().faces().iter().map(|(_, f)| f.name().clone()).collect();
        names.sort();
        names
    };
    let thin_wall = faces(ThinWall::Symmetric(1.0));
    assert_eq!(faces(ThinWall::Symmetric(3.0)), thin_wall);
    assert_eq!(faces(ThinWall::TwoSides { front: 0.5, back: 2.5 }), thin_wall);
}

/// A part with a block [−10, 30] × [−10, 20] × [0, 4] on Top; the reference to the block.
fn block() -> (Part, Reference) {
    let mut part = new_part();
    sketch_on(&mut part, BasePlane::Top, &rectangle(-10.0, -10.0, 40.0, 30.0));
    let profile = region(&part, 0);
    let feature = extrusion(
        &mut part,
        vec![profile],
        blind(4.0),
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    let at = inserted(&mut part, Feature::Extrude(feature)).expect("a block");
    let state = part.state_after(at).expect("computed");
    let body = state.world().body(state.bodies()[0]).name().clone();
    let block = Reference::new(state, body).expect("the block");
    (part, block)
}

/// What an option of Extrude is set up with: the part before the sketch of the profile, and the reference to the
/// object the option takes (the body of a scope, the line of a direction), if any.
type Setup = fn() -> (Part, Option<Reference>);

/// What the operation is, from the object of the setup.
type Operation = fn(Option<Reference>) -> ToolOperation;

/// What the extrusion is made of, from its profile, its result and the object of the setup: the extent and every
/// other option.
type Options = fn(&mut Part, Vec<Reference>, ProfileResult, Option<Reference>) -> ExtrudeFeature;

/// The volume of the solids after the extrusion of the wall of [`U`] with [`THICKNESS`] in front, and after the same
/// extrusion of the region of [`U_WALL`], each set up by `setup` and made by `options` with the operation `operation`
/// makes of the object of the setup.
fn wall_against_region(setup: Setup, operation: Operation, options: Options) -> (f64, f64) {
    let (mut part, object) = setup();
    let (lines, _) = u_on_top(&mut part);
    let wall = ProfileResult::Thin {
        operation: operation(object.clone()),
        wall: ThinWall::Front(THICKNESS),
    };
    let feature = options(&mut part, lines, wall, object);
    let at = inserted(&mut part, Feature::Extrude(feature)).expect("the wall extrudes");
    let of_wall = solid_volume(part.state_after(at).expect("computed"));

    let (mut part, object) = setup();
    sketch_on(&mut part, BasePlane::Top, &polygon(&U_WALL));
    let profile = vec![region(&part, 0)];
    let feature = options(
        &mut part,
        profile,
        ProfileResult::Solid(operation(object.clone())),
        object,
    );
    let at = inserted(&mut part, Feature::Extrude(feature)).expect("the region extrudes");
    (of_wall, solid_volume(part.state_after(at).expect("computed")))
}

fn nothing() -> (Part, Option<Reference>) {
    (new_part(), None)
}

fn with_block() -> (Part, Option<Reference>) {
    let (part, body) = block();
    (part, Some(body))
}

/// A part with a sketch on Front holding the line from (0, 0) to (1, 1) in its coordinates, the direction
/// (1, 0, 1) / √2 oblique to Top; the reference to the line.
fn with_slant() -> (Part, Option<Reference>) {
    let mut part = new_part();
    let names = sketch_on(&mut part, BasePlane::Front, &polyline(&[(0.0, 0.0), (1.0, 1.0)]));
    let line = reference(&part, &names[2][0]);
    (part, Some(line))
}

fn new_body(_: Option<Reference>) -> ToolOperation {
    ToolOperation::NewBody
}

/// A draft of 5°, outward or inward.
fn draft(outward: bool) -> Draft {
    Draft {
        angle: 5f64.to_radians(),
        outward,
    }
}

#[test]
fn every_option_of_extrude_acts_on_a_wall_as_on_the_region_of_its_outline() {
    let cases: [(&str, Setup, Operation, Options); 12] = [
        ("blind", nothing, new_body, |p, r, w, _| extrusion(p, r, blind(5.0), w)),
        ("two sides", nothing, new_body, |p, r, w, _| {
            let extent = ExtrudeExtent::TwoSides {
                first: EndCondition::Blind(3.0),
                second: EndCondition::Blind(4.0),
            };
            extrusion(p, r, extent, w)
        }),
        ("symmetric", nothing, new_body, |p, r, w, _| {
            extrusion(p, r, ExtrudeExtent::Symmetric(6.0), w)
        }),
        ("start offset", nothing, new_body, |p, r, w, _| {
            extrusion(p, r, blind(5.0), w).with_start(ExtrudeStart::Offset(2.0))
        }),
        ("draft outward", nothing, new_body, |p, r, w, _| {
            extrusion(p, r, blind(5.0), w).with_drafts(Some(draft(true)), None)
        }),
        ("draft inward", nothing, new_body, |p, r, w, _| {
            extrusion(p, r, blind(5.0), w).with_drafts(Some(draft(false)), None)
        }),
        ("oblique direction", with_slant, new_body, |p, r, w, line| {
            extrusion(p, r, blind(5.0), w).with_direction(line.map(AxisChoice::On))
        }),
        (
            "add",
            with_block,
            |b| ToolOperation::Add(b.into_iter().collect()),
            |p, r, w, _| extrusion(p, r, blind(8.0), w),
        ),
        (
            "remove through all",
            with_block,
            |b| ToolOperation::Remove(b.into_iter().collect()),
            |p, r, w, _| extrusion(p, r, ExtrudeExtent::OneSide(EndCondition::ThroughAll), w),
        ),
        (
            "intersect",
            with_block,
            |b| ToolOperation::Intersect(b.into_iter().collect()),
            |p, r, w, _| extrusion(p, r, blind(8.0), w),
        ),
        ("up to next", with_block, new_body, |p, r, w, _| {
            let end = EndCondition::UpTo {
                object: EndObject::Next,
                offset: 0.0,
            };
            extrusion(p, r, ExtrudeExtent::OneSide(end), w)
        }),
        ("up to face", with_block, new_body, |p, r, w, _| {
            let end = EndCondition::UpTo {
                object: EndObject::Face(PlaneChoice::On(face_reference(p, 1, Token::End))),
                offset: 1.0,
            };
            extrusion(p, r, ExtrudeExtent::OneSide(end), w)
        }),
    ];
    for (case, setup, operation, options) in cases {
        let (wall, region) = wall_against_region(setup, operation, options);
        assert!(wall > 1.0, "{case}: the wall has a volume, got {wall}");
        assert!(
            (wall - region).abs() < VOLUME_TOLERANCE,
            "{case}: {wall} against {region}"
        );
    }
}

#[test]
fn a_cup_revolves_from_two_lines_off_the_axis_with_no_face_at_the_cap_on_the_axis() {
    // The bottom from (x, 0) to (10, 0) and the side up to (10, 20), revolved about the y axis.
    let revolve = |x: f64, wall: ThinWall| {
        let mut edits = polyline(&[(x, 0.0), (10.0, 0.0), (10.0, 20.0)]);
        edits.extend(axis_edits(5));
        let mut part = new_part();
        let names = sketch_on(&mut part, BasePlane::Top, &edits);
        let profile = (3..5).map(|i| reference(&part, &names[i][0])).collect();
        let axis = reference(&part, &names[7][0]);
        let name = part.new_feature_name(Token::Revolve);
        let feature = RevolveFeature::new(name, profile, axis, RevolveExtent::OneSide(TAU), false, thin(wall));
        let result = inserted(&mut part, Feature::Revolve(feature));
        (part, names, result)
    };
    // From the axis, the wall 1.5 outside: its cap at the start lies on the axis.
    let (part, names, at) = revolve(0.0, ThinWall::Front(1.5));
    let at = at.expect("a cup");
    let state = part.state_after(at).expect("computed");
    // A disc of radius 11.5 and height 1.5 below, a tube between the radii 10 and 11.5 of height 20 above.
    let cup = std::f64::consts::PI * (11.5 * 11.5 * 1.5 + (11.5 * 11.5 - 10.0 * 10.0) * 20.0);
    assert!(
        (solid_volume(state) - cup).abs() < VOLUME_TOLERANCE,
        "{} against {cup}",
        solid_volume(state)
    );
    let on_axis = Name::created(
        part.features()[at].name().clone(),
        Token::Side,
        vec![names[0][0].clone()],
    );
    assert!(
        state.world().faces().iter().all(|(_, f)| *f.name() != on_axis),
        "the cap on the axis gives no face"
    );

    // The cap on the axis is the same with the wall on both sides of the bottom.
    let (_, _, at) = revolve(0.0, ThinWall::Symmetric(1.5));
    at.expect("a cup with a bottom on both sides of the sketch");
    // From behind the axis the bottom crosses it.
    let (_, _, error) = revolve(-3.0, ThinWall::Front(1.5));
    match error.expect_err("the wall crosses the axis") {
        FeatureError::Operation(f) => assert!(matches!(f.error, OperationError::Sweep(SweepError::CrossesAxis(_)))),
        other => panic!("{other:?}"),
    }
}

/// The edits of a construction line along the y axis of the sketch from (0, 0) to (0, 1), after `first` edits: its
/// points at `first` and `first` + 1, the line at `first` + 2.
fn axis_edits(first: usize) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint { position: Vec3::ZERO },
        SketchEdit::AddPoint {
            position: Vec3::new(0.0, 1.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(first),
                end: created(first + 1),
            }),
            construction: true,
        },
    ]
}

#[test]
fn a_wall_swept_along_a_line_is_the_wall_extruded() {
    let mut part = new_part();
    let names = sketch_on(&mut part, BasePlane::Front, &polyline(&U));
    let profile = (4..7).map(|i| reference(&part, &names[i][0])).collect();
    let path = sketch_on(&mut part, BasePlane::Top, &polyline(&[(5.0, 0.0), (5.0, 12.0)]));
    let line = reference(&part, &path[2][0]);
    let name = part.new_feature_name(Token::Sweep);
    let feature = SweepFeature::new(name, profile, vec![line], 0.0, thin(ThinWall::Front(THICKNESS)));
    let at = inserted(&mut part, Feature::Sweep(feature)).expect("a swept wall");
    let swept = solid_volume(part.state_after(at).expect("computed"));
    assert!((swept - U_WALL_AREA * 12.0).abs() < VOLUME_TOLERANCE, "{swept}");
}

#[test]
fn a_thin_loft_fails_before_it_resolves_anything() {
    let mut part = new_part();
    let (lines, _) = u_on_top(&mut part);
    let name = part.new_feature_name(Token::Loft);
    let feature = LoftFeature::new(
        name,
        lines,
        None,
        Vec::new(),
        Vec::new(),
        LoftPoints::default(),
        thin(ThinWall::Front(1.0)),
    );
    assert!(matches!(
        inserted(&mut part, Feature::Loft(feature)),
        Err(FeatureError::Parameter(ParameterError::ThinLoft))
    ));
}

#[test]
fn a_thickness_not_above_zero_and_a_surface_sketch_fail() {
    for (wall, length) in [(ThinWall::Front(0.0), 0.0), (ThinWall::Symmetric(-1.0), -1.0)] {
        let mut part = new_part();
        let (lines, _) = u_on_top(&mut part);
        let feature = extrusion(&mut part, lines, blind(5.0), thin(wall));
        let error = inserted(&mut part, Feature::Extrude(feature)).expect_err("no wall");
        assert!(
            matches!(error, FeatureError::Parameter(ParameterError::LengthNotPositive { length: l }) if l == length),
            "{error:?}"
        );
    }
    // A line of a Surface Sketch lies on its Faces: it is no curve of a plane to thicken, as for a surface.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let edits = line_edits(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0));
    let (_, names) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("the mantle lies flat");
    let line = reference(&part, &names[2][0]);
    let feature = extrusion(&mut part, vec![line], blind(1.0), thin(ThinWall::Front(1.0)));
    assert!(matches!(
        inserted(&mut part, Feature::Extrude(feature)),
        Err(FeatureError::Reference(0, ReferenceError::WrongKind))
    ));
}

#[test]
fn the_thickness_is_a_number_of_the_feature() {
    let mut part = new_part();
    let (lines, _) = u_on_top(&mut part);
    let wall = ThinWall::TwoSides { front: 1.0, back: 2.0 };
    let feature = Feature::Extrude(extrusion(&mut part, lines, blind(5.0), thin(wall)));
    assert_eq!(feature.number(FeatureParameter::Thickness), Some(Number::Real(1.0)));
    assert_eq!(
        feature.number(FeatureParameter::SecondThickness),
        Some(Number::Real(2.0))
    );
    let thicker = feature.with_number(FeatureParameter::SecondThickness, Number::Real(3.0));
    let Feature::Extrude(thicker) = thicker else {
        panic!("an extrusion");
    };
    assert_eq!(
        *thicker.result(),
        ProfileResult::Thin {
            operation: ToolOperation::NewBody,
            wall: ThinWall::TwoSides { front: 1.0, back: 3.0 }
        }
    );
}
