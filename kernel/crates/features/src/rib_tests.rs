//! Tests of the rib: the gusset of an L-bracket whether its line ends on, short of or inside the legs, the end of the
//! line on a face, an edge or a vertex, a line through the wall of a shelled box, the other side of a line, a line
//! inside the body or beside it, two chambers, a partition, a closed chain, crossing lines, two bodies, a line along a
//! face of the body, the side of the thickness, the names of the faces, and the failures a user can cause.
//!
//! The bodies lie on Front, whose sketch coordinates (x, y) are the world coordinates (x, z), its normal −y; the ribs
//! are sketched on Front as well, the middle plane of the bodies. A line runs from its start to its end, so its front
//! lies right of that direction seen from +z of the sketch.

use pm_analysis::prelude::*;
use pm_expression::Number;
use pm_geometry::Frame;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Transform, Vec2, Vec3};
use pm_sketch::{Sketch, SketchEdit, SplitPlace};
use pm_topology::BodyKind;

use crate::surface_sketch_tests::{cylinder, line_edits, line_edits_after, middle_of, surface_sketch};
use crate::surface_tests::polyline;
use crate::tests::{circle, created, face_reference};
use crate::thin_tests::{VOLUME_TOLERANCE, inserted, new_part, polygon, solid_volume};
use crate::tool_tests::{reference, region, sketch_on};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, FeatureParameter, FeatureWarning,
    ParameterError, Part, PlaneChoice, ProfileResult, ReferenceError, RibFeature, SketchFeature, ThinWall,
    ToolOperation,
};

/// The corners of the L-bracket of these tests, counterclockwise: a horizontal leg 60 long and a vertical one 50 high,
/// both 8 thick, extruded 40 symmetric about Front.
const L: [(f64, f64); 6] = [
    (0.0, 0.0),
    (60.0, 0.0),
    (60.0, 8.0),
    (8.0, 8.0),
    (8.0, 50.0),
    (0.0, 50.0),
];

/// The volume of the L-bracket: (60 · 8 + 8 · 42) · 40.
const L_VOLUME: f64 = (60.0 * 8.0 + 8.0 * 42.0) * 40.0;

/// The gusset line of the L-bracket, from the vertical leg to the horizontal one, and its thickness: its front lies
/// towards the corner between the legs.
const GUSSET: [(f64, f64); 2] = [(8.0, 40.0), (50.0, 8.0)];

/// The thickness of the gusset, in mm.
const GUSSET_THICKNESS: f64 = 6.0;

/// The volume of the gusset: the triangle between its line and the legs, 42 · 32 / 2, times its thickness.
const GUSSET_VOLUME: f64 = 42.0 * 32.0 / 2.0 * GUSSET_THICKNESS;

/// The thickness of the walls of the shelled bodies and of the ribs in them, in mm.
const WALL: f64 = 2.0;

/// The depth of every body along the normal of Front, symmetric about it, in mm.
const DEPTH: f64 = 40.0;

/// The outline of a box 60 wide and 40 high, counterclockwise: as a closed contour with its wall behind it (inside), a
/// frame whose cavity spans x ∈ [−28, 28], y ∈ [2, 38].
const BOX: [(f64, f64); 4] = [(-30.0, 0.0), (30.0, 0.0), (30.0, 40.0), (-30.0, 40.0)];

/// The box without its top, down its left side, along its floor and up its right side: with its wall behind it, a
/// shelled box open at the top, its cavity x ∈ [−28, 28] above y = 2.
const OPEN_BOX: [(f64, f64); 4] = [(-30.0, 40.0), (-30.0, 0.0), (30.0, 0.0), (30.0, 40.0)];

/// The point of the line from `a` to `b` at the fraction `s` of the way: before `a` below 0, beyond `b` above 1.
fn along([a, b]: [(f64, f64); 2], s: f64) -> Vec2 {
    Vec2::new(a.0 + (b.0 - a.0) * s, a.1 + (b.1 - a.1) * s)
}

/// The L-bracket on Front, extruded [`DEPTH`] symmetric about it.
fn bracket() -> Part {
    let mut part = new_part();
    sketch_on(&mut part, BasePlane::Front, &polygon(&L));
    extrude_region(&mut part, ExtrudeExtent::Symmetric(DEPTH));
    part
}

/// Extrudes the region of the last sketch into a new body by `extent`.
fn extrude_region(part: &mut Part, extent: ExtrudeExtent) {
    let profile = vec![region(part, 0)];
    let name = part.new_feature_name(Token::Extrude);
    let feature = ExtrudeFeature::new(
        name,
        profile,
        extent,
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    inserted(part, Feature::Extrude(feature)).expect("the body is extruded");
}

/// A new body on Front from the wall of the curves of `edits` (the lines at the edits `lines`), extruded by `extent`:
/// the shelled bodies of these tests.
fn walled(part: &mut Part, edits: &[SketchEdit], lines: std::ops::Range<usize>, wall: ThinWall, extent: ExtrudeExtent) {
    let names = sketch_on(part, BasePlane::Front, edits);
    let profile = lines.map(|i| reference(part, &names[i][0])).collect();
    let name = part.new_feature_name(Token::Extrude);
    let result = ProfileResult::Thin {
        operation: ToolOperation::NewBody,
        wall,
    };
    let feature = ExtrudeFeature::new(name, profile, extent, false, result);
    inserted(part, Feature::Extrude(feature)).expect("the wall is extruded");
}

/// The frame of [`BOX`]: closed all around in the plane of Front.
fn frame(extent: ExtrudeExtent) -> Part {
    let mut part = new_part();
    walled(&mut part, &polygon(&BOX), 4..8, ThinWall::Back(WALL), extent);
    part
}

/// The shelled box of [`OPEN_BOX`], open at the top.
fn open_box() -> Part {
    let mut part = new_part();
    walled(
        &mut part,
        &polyline(&OPEN_BOX),
        4..7,
        ThinWall::Back(WALL),
        ExtrudeExtent::Symmetric(DEPTH),
    );
    part
}

/// The box of [`BOX`] with a partition along x = 0, every wall centred on its line: two chambers x ∈ [−29, −1] and
/// x ∈ [1, 29], y ∈ [1, 39]. With `open`, the floor of the right chamber has a gap from x = 10 to x = 20.
fn chambers(open: bool) -> Part {
    let mut part = new_part();
    let (mut edits, lines) = if open {
        let outline = [
            (20.0, 0.0),
            (30.0, 0.0),
            (30.0, 40.0),
            (-30.0, 40.0),
            (-30.0, 0.0),
            (10.0, 0.0),
        ];
        (polyline(&outline), 6..11)
    } else {
        (polygon(&BOX), 4..8)
    };
    let first = edits.len();
    edits.extend(line_edits_after(first, Vec2::new(0.0, 0.0), Vec2::new(0.0, 40.0)));
    let partition = first + 2;
    let names = sketch_on(&mut part, BasePlane::Front, &edits);
    let profile = lines
        .chain([partition])
        .map(|i| reference(&part, &names[i][0]))
        .collect();
    let name = part.new_feature_name(Token::Extrude);
    let result = ProfileResult::Thin {
        operation: ToolOperation::NewBody,
        wall: ThinWall::Symmetric(WALL),
    };
    let feature = ExtrudeFeature::new(name, profile, ExtrudeExtent::Symmetric(DEPTH), false, result);
    inserted(&mut part, Feature::Extrude(feature)).expect("the chambers are extruded");
    part
}

/// The references to every solid of the part after its last feature.
fn solids(part: &Part) -> Vec<Reference> {
    let state = part.current();
    let world = state.world();
    state
        .bodies()
        .iter()
        .filter(|&&b| world.body(b).kind() == BodyKind::Solid)
        .map(|&b| reference(part, world.body(b).name()))
        .collect()
}

/// Sketches the lines from `a` to `b` of `lines` on Front: the references to the lines and their names.
fn lines_on_front(part: &mut Part, lines: &[[(f64, f64); 2]]) -> (Vec<Reference>, Vec<Name>) {
    let mut edits = Vec::new();
    for &[a, b] in lines {
        let first = edits.len();
        edits.extend(line_edits_after(first, Vec2::new(a.0, a.1), Vec2::new(b.0, b.1)));
    }
    let names = sketch_on(part, BasePlane::Front, &edits);
    let entities: Vec<Name> = (0..lines.len()).map(|k| names[3 * k + 2][0].clone()).collect();
    let references = entities.iter().map(|n| reference(part, n)).collect();
    (references, entities)
}

/// Inserts a rib of `curves` with `wall` and `flip` on every solid of the part and regenerates it: its index, or the
/// error of the feature.
fn rib(part: &mut Part, curves: Vec<Reference>, wall: ThinWall, flip: bool) -> Result<usize, FeatureError> {
    let scope = solids(part);
    let name = part.new_feature_name(Token::Rib);
    inserted(part, Feature::Rib(RibFeature::new(name, curves, wall, flip, scope)))
}

/// Sketches `lines` on Front and adds their rib with `wall` and `flip`: the volume it adds, its index and the names of
/// the lines.
fn ribbed(part: &mut Part, lines: &[[(f64, f64); 2]], wall: ThinWall, flip: bool) -> (f64, usize, Vec<Name>) {
    let before = solid_volume(part.current());
    let (curves, names) = lines_on_front(part, lines);
    let at = rib(part, curves, wall, flip).expect("the rib is built");
    (solid_volume(part.current()) - before, at, names)
}

/// The names of the faces of every body after the feature at `at`.
fn face_names(part: &Part, at: usize) -> Vec<Name> {
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    state
        .bodies()
        .iter()
        .flat_map(|&b| world.body(b).faces().map(|f| f.name().clone()))
        .collect()
}

/// The name the rib `rib` gives the face in `role` from `sources`.
fn named(rib: &Name, role: Token, sources: Vec<Name>) -> Name {
    Name::created(rib.clone(), role, sources)
}

/// The error of the parameters `result` fails with; fails for a success or another error.
fn parameter_error(result: Result<usize, FeatureError>) -> ParameterError {
    match result {
        Err(FeatureError::Parameter(error)) => error,
        other => panic!("an error of the parameters, not {other:?}"),
    }
}

/// Fails unless `added` is `expected` within the tolerance of the volumes.
fn assert_volume(added: f64, expected: f64, case: &str) {
    assert!(
        (added - expected).abs() < VOLUME_TOLERANCE,
        "{case}: {added} against {expected}"
    );
}

#[test]
fn an_l_bracket_gets_its_gusset_whether_the_line_ends_on_short_of_or_inside_the_legs() {
    for (case, s0, s1) in [
        ("on the legs", 0.0, 1.0),
        ("short of them", 0.1, 0.9),
        ("inside them", -0.1, 1.1),
    ] {
        let mut part = bracket();
        assert_volume(solid_volume(part.current()), L_VOLUME, "the bracket");
        let (a, b) = (along(GUSSET, s0), along(GUSSET, s1));
        let line = [[(a.x, a.y), (b.x, b.y)]];
        let (added, at, names) = ribbed(&mut part, &line, ThinWall::Symmetric(GUSSET_THICKNESS), false);
        assert_volume(added, GUSSET_VOLUME, case);
        assert!(part.warnings(at).is_empty(), "{case}");
        let rib_name = part.features()[at].header().name().clone();
        let faces = face_names(&part, at);
        let entity = names[0].clone();
        for role in [Token::Start, Token::End] {
            assert!(
                faces.contains(&named(&rib_name, role, vec![entity.clone()])),
                "{case}: {role:?}"
            );
        }
        let side = named(&rib_name, Token::Side, vec![entity.clone()]);
        let along_line: Vec<&Name> = faces.iter().filter(|f| f.parts().contains(&side)).collect();
        assert_eq!(along_line.len(), 1, "{case}: one face along the line");
        // Short of the legs the extensions bound the rib too, on the plane of the line: one face with all names.
        let parts = if s0 > 0.0 { 3 } else { 1 };
        assert_eq!(along_line[0].parts().len(), parts, "{case}: {:?}", along_line[0]);
    }
}

#[test]
fn the_end_of_the_line_on_a_face_an_edge_or_a_vertex_gives_the_rib_of_an_end_inside_the_body() {
    // On faces: the gusset of the L-bracket against its line extended into the legs.
    let gusset = |s0: f64, s1: f64| {
        let mut part = bracket();
        let (a, b) = (along(GUSSET, s0), along(GUSSET, s1));
        ribbed(
            &mut part,
            &[[(a.x, a.y), (b.x, b.y)]],
            ThinWall::Symmetric(GUSSET_THICKNESS),
            false,
        )
        .0
    };
    assert_volume(gusset(0.0, 1.0), gusset(-0.05, 1.05), "on faces");
    // On edges: the diagonal of the cavity of the frame from corner to corner, the edges of the frame across the
    // plane of the sketch; extended, into the corners of the wall. The triangle below it, 56 · 36 / 2.
    let diagonal = [(-28.0, 2.0), (28.0, 38.0)];
    let triangle = 56.0 * 36.0 / 2.0 * WALL;
    let cut = |extent: ExtrudeExtent, wall: ThinWall, s0: f64, s1: f64| {
        let mut part = frame(extent);
        let (a, b) = (along(diagonal, s0), along(diagonal, s1));
        ribbed(&mut part, &[[(a.x, a.y), (b.x, b.y)]], wall, false).0
    };
    let symmetric = ExtrudeExtent::Symmetric(DEPTH);
    assert_volume(
        cut(symmetric.clone(), ThinWall::Symmetric(WALL), 0.0, 1.0),
        triangle,
        "on edges",
    );
    assert_volume(
        cut(symmetric, ThinWall::Symmetric(WALL), -0.02, 1.02),
        triangle,
        "inside",
    );
    // At vertices: the frame extruded from Front to one side, the rib on that side; the ends of the diagonal are
    // vertices of the frame in the plane of the sketch.
    let one_side = || ExtrudeExtent::OneSide(EndCondition::Blind(DEPTH));
    assert_volume(
        cut(one_side(), ThinWall::Front(WALL), 0.0, 1.0),
        triangle,
        "at vertices",
    );
    assert_volume(
        cut(one_side(), ThinWall::Front(WALL), -0.02, 1.02),
        triangle,
        "inside, to one side",
    );
}

#[test]
fn a_line_through_a_wall_of_a_shelled_box_gives_the_rib_inside_and_warns() {
    // The cavity of the open box below y = 15: 56 · 13, whether the line ends on the inner faces of the walls, in them
    // or beyond them.
    let inside = 56.0 * 13.0 * WALL;
    for (case, reach, warns) in [
        ("on the inner faces", 28.0, false),
        ("in the walls", 29.0, false),
        ("beyond", 35.0, true),
    ] {
        let mut part = open_box();
        let (added, at, names) = ribbed(
            &mut part,
            &[[(-reach, 15.0), (reach, 15.0)]],
            ThinWall::Symmetric(WALL),
            false,
        );
        assert_volume(added, inside, case);
        let expected = if warns {
            vec![FeatureWarning::RibPartlyOpen { entities: names }]
        } else {
            Vec::new()
        };
        assert_eq!(part.warnings(at), &expected[..], "{case}");
    }
}

#[test]
fn the_other_side_of_a_line_is_another_rib_or_fails_open() {
    // Above the line the open box is open: the rib does not change sides on its own.
    let mut part = open_box();
    let (curves, names) = lines_on_front(&mut part, &[[(-28.0, 15.0), (28.0, 15.0)]]);
    assert_eq!(
        parameter_error(rib(&mut part, curves, ThinWall::Symmetric(WALL), true)),
        ParameterError::RibOpen(names)
    );
    // The frame is closed on both sides: below 56 · 13, above 56 · 23.
    for (flip, area) in [(false, 56.0 * 13.0), (true, 56.0 * 23.0)] {
        let mut part = frame(ExtrudeExtent::Symmetric(DEPTH));
        let (added, ..) = ribbed(
            &mut part,
            &[[(-28.0, 15.0), (28.0, 15.0)]],
            ThinWall::Symmetric(WALL),
            flip,
        );
        assert_volume(added, area * WALL, if flip { "above" } else { "below" });
    }
}

#[test]
fn a_line_inside_the_body_fails_within_and_one_away_from_it_fails_open() {
    // In the floor of the open box: nothing outside the box borders the line.
    let mut part = open_box();
    let (curves, names) = lines_on_front(&mut part, &[[(-20.0, 1.0), (20.0, 1.0)]]);
    assert_eq!(
        parameter_error(rib(&mut part, curves, ThinWall::Symmetric(WALL), false)),
        ParameterError::RibWithin(names)
    );
    // Above the box, growing up and away from it.
    let mut part = open_box();
    let (curves, names) = lines_on_front(&mut part, &[[(-20.0, 50.0), (20.0, 50.0)]]);
    assert_eq!(
        parameter_error(rib(&mut part, curves, ThinWall::Symmetric(WALL), true)),
        ParameterError::RibOpen(names)
    );
}

#[test]
fn a_line_across_two_chambers_gives_a_rib_in_each_and_leaves_an_open_one_out() {
    // Each chamber below y = 20: 28 · 19.
    let chamber = 28.0 * 19.0 * WALL;
    let line = [[(-29.0, 20.0), (29.0, 20.0)]];
    let mut part = chambers(false);
    let (added, at, _) = ribbed(&mut part, &line, ThinWall::Symmetric(WALL), false);
    assert_volume(added, 2.0 * chamber, "both closed");
    assert!(part.warnings(at).is_empty());
    let mut part = chambers(true);
    let (added, at, names) = ribbed(&mut part, &line, ThinWall::Symmetric(WALL), false);
    assert_volume(added, chamber, "the right one open");
    assert_eq!(
        part.warnings(at),
        &[FeatureWarning::RibPartlyOpen { entities: names }][..]
    );
}

#[test]
fn a_line_short_of_a_partition_ends_its_rib_at_the_partition() {
    // The extension reaches the partition; behind it only the extension borders the space up to the far wall.
    let mut part = chambers(false);
    let (added, at, _) = ribbed(
        &mut part,
        &[[(-29.0, 20.0), (-5.0, 20.0)]],
        ThinWall::Symmetric(WALL),
        false,
    );
    assert_volume(added, 28.0 * 19.0 * WALL, "the left chamber");
    assert!(part.warnings(at).is_empty());
}

#[test]
fn a_circle_in_a_tube_gives_a_ring_and_its_inside_touches_nothing() {
    // A tube of radius 25 with a wall of 2 inside, along the normal of Front; a circle of radius 10 in its middle
    // plane. In front of the circle (outside it) the ring out to the wall; behind it the disc, which touches no body.
    let tube = || {
        let mut part = new_part();
        walled(
            &mut part,
            &circle(0.0, 0.0, 25.0),
            1..2,
            ThinWall::Back(WALL),
            ExtrudeExtent::Symmetric(DEPTH),
        );
        part
    };
    let mut part = tube();
    let before = solid_volume(part.current());
    let names = sketch_on(&mut part, BasePlane::Front, &circle(0.0, 0.0, 10.0));
    let ring = reference(&part, &names[1][0]);
    rib(&mut part, vec![ring], ThinWall::Symmetric(WALL), false).expect("the ring is built");
    let expected = std::f64::consts::PI * (23.0 * 23.0 - 10.0 * 10.0) * WALL;
    assert_volume(solid_volume(part.current()) - before, expected, "the ring");
    let mut part = tube();
    let names = sketch_on(&mut part, BasePlane::Front, &circle(0.0, 0.0, 10.0));
    let disc = reference(&part, &names[1][0]);
    assert_eq!(
        parameter_error(rib(&mut part, vec![disc], ThinWall::Symmetric(WALL), true)),
        ParameterError::NoContact(vec![names[1][0].clone()])
    );
}

#[test]
fn two_crossing_lines_give_two_ribs_that_cross() {
    // In the frame, a line across at y = 20 grows down (56 · 18) and one up the middle grows to the right (28 · 36);
    // they share 28 · 18.
    let mut part = frame(ExtrudeExtent::Symmetric(DEPTH));
    let lines = [[(-28.0, 20.0), (28.0, 20.0)], [(0.0, 2.0), (0.0, 38.0)]];
    let (added, at, _) = ribbed(&mut part, &lines, ThinWall::Symmetric(WALL), false);
    assert_volume(added, (56.0 * 18.0 + 28.0 * 36.0 - 28.0 * 18.0) * WALL, "the union");
    assert_eq!(part.state_after(at).expect("computed").bodies().len(), 1);
}

#[test]
fn a_rib_between_two_bodies_unites_both() {
    // The L-bracket as two bodies, its legs, which touch along the top of the horizontal one.
    let mut part = new_part();
    sketch_on(
        &mut part,
        BasePlane::Front,
        &polygon(&[(0.0, 0.0), (60.0, 0.0), (60.0, 8.0), (0.0, 8.0)]),
    );
    extrude_region(&mut part, ExtrudeExtent::Symmetric(DEPTH));
    sketch_on(
        &mut part,
        BasePlane::Front,
        &polygon(&[(0.0, 8.0), (8.0, 8.0), (8.0, 50.0), (0.0, 50.0)]),
    );
    extrude_region(&mut part, ExtrudeExtent::Symmetric(DEPTH));
    assert_eq!(solids(&part).len(), 2);
    let (added, at, _) = ribbed(&mut part, &[GUSSET], ThinWall::Symmetric(GUSSET_THICKNESS), false);
    assert_volume(added, GUSSET_VOLUME, "the gusset");
    assert_eq!(part.state_after(at).expect("computed").bodies().len(), 1, "one body");
}

#[test]
fn the_thickness_lies_on_the_side_the_wall_says_and_a_mirror_image_exchanges_it() {
    // The normal of Front is −y: a thickness in front lies at y < 0, one behind at y > 0. The cap `Start` lies at −b
    // along the normal, `End` at f.
    for (wall, start, end) in [
        (ThinWall::Front(6.0), 0.0, -6.0),
        (ThinWall::Back(6.0), 6.0, 0.0),
        (ThinWall::TwoSides { front: 2.0, back: 4.0 }, 4.0, -2.0),
    ] {
        let mut part = bracket();
        let (added, at, names) = ribbed(&mut part, &[GUSSET], wall, false);
        assert_volume(added, 42.0 * 32.0 / 2.0 * 6.0, &format!("{wall:?}"));
        let state = part.state_after(at).expect("computed");
        let rib_name = part.features()[at].header().name().clone();
        for (role, y) in [(Token::Start, start), (Token::End, end)] {
            let cap = named(&rib_name, role, names.clone());
            let face = state
                .world()
                .faces()
                .iter()
                .find(|(_, f)| *f.name() == cap)
                .map(|(id, _)| id)
                .expect("the cap");
            let bounds = state.world().face(face).bounding_box(&Transform::IDENTITY);
            assert!(
                (bounds.min.y - y).abs() < 1e-9 && (bounds.max.y - y).abs() < 1e-9,
                "{wall:?} {role:?}"
            );
        }
    }
    let name = Name::numbered(None, Token::Rib, 1);
    let line = Reference::restore(
        pm_naming::EntityKind::SketchEntity,
        Name::numbered(None, Token::Line, 1),
    );
    for (wall, image) in [
        (ThinWall::Front(1.0), ThinWall::Back(1.0)),
        (ThinWall::Back(1.0), ThinWall::Front(1.0)),
        (ThinWall::Symmetric(1.0), ThinWall::Symmetric(1.0)),
        (
            ThinWall::TwoSides { front: 1.0, back: 2.0 },
            ThinWall::TwoSides { front: 2.0, back: 1.0 },
        ),
    ] {
        let mut feature = RibFeature::new(name.clone(), vec![line.clone()], wall, true, Vec::new());
        feature.reflect();
        assert_eq!(
            (feature.wall(), feature.flip()),
            (image, true),
            "the side in the plane stays"
        );
    }
}

#[test]
fn the_thickness_is_a_number_of_the_feature() {
    let name = Name::numbered(None, Token::Rib, 1);
    let line = Reference::restore(
        pm_naming::EntityKind::SketchEntity,
        Name::numbered(None, Token::Line, 1),
    );
    let wall = ThinWall::TwoSides { front: 1.0, back: 2.0 };
    let feature = Feature::Rib(RibFeature::new(name, vec![line], wall, false, Vec::new()));
    assert_eq!(feature.number(FeatureParameter::Thickness), Some(Number::Real(1.0)));
    assert_eq!(
        feature.number(FeatureParameter::SecondThickness),
        Some(Number::Real(2.0))
    );
    let thicker = feature.with_number(FeatureParameter::SecondThickness, Number::Real(3.0));
    let Feature::Rib(thicker) = thicker else {
        panic!("a rib")
    };
    assert_eq!(thicker.wall(), ThinWall::TwoSides { front: 1.0, back: 3.0 });
}

#[test]
fn a_rib_fails_for_a_thickness_not_above_zero_an_empty_scope_and_a_curve_on_faces_or_in_space() {
    for (wall, length) in [(ThinWall::Symmetric(0.0), 0.0), (ThinWall::Front(-1.0), -1.0)] {
        let mut part = bracket();
        let (curves, _) = lines_on_front(&mut part, &[GUSSET]);
        assert_eq!(
            parameter_error(rib(&mut part, curves, wall, false)),
            ParameterError::LengthNotPositive { length }
        );
    }
    let mut part = bracket();
    let (curves, _) = lines_on_front(&mut part, &[GUSSET]);
    let name = part.new_feature_name(Token::Rib);
    let feature = RibFeature::new(name, curves, ThinWall::Symmetric(1.0), false, Vec::new());
    assert_eq!(
        parameter_error(inserted(&mut part, Feature::Rib(feature))),
        ParameterError::EmptyScope
    );
    // A line of a Surface Sketch lies on its Faces: it is no curve of a plane to grow from.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let edits = line_edits(Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0));
    let (_, names) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("the mantle lies flat");
    let line = reference(&part, &names[2][0]);
    assert!(matches!(
        rib(&mut part, vec![line], ThinWall::Symmetric(1.0), false),
        Err(FeatureError::Reference(0, ReferenceError::WrongKind))
    ));
    // A line of a 3D Sketch spans no plane to grow in.
    let mut part = bracket();
    let name = part.new_feature_name(Token::SpatialSketch);
    let world = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world");
    let (sketch, names) = Sketch::new_spatial(name.clone(), world)
        .edit(&line_edits(Vec2::new(8.0, 40.0), Vec2::new(50.0, 8.0)))
        .expect("the sketch solves");
    let at = part.insert(Feature::Sketch(SketchFeature::spatial(name.clone(), sketch)));
    part.regenerate(at).expect("the spatial sketch regenerates");
    let line = reference(&part, &names[2][0]);
    assert_eq!(
        parameter_error(rib(&mut part, vec![line], ThinWall::Symmetric(1.0), false)),
        ParameterError::ProfileInSpace(name)
    );
}

#[test]
fn moving_the_line_keeps_the_names_of_the_faces_of_the_rib() {
    let mut part = bracket();
    let (curves, _) = lines_on_front(&mut part, &[GUSSET]);
    let sketch_at = part.features().len() - 1;
    let at = rib(&mut part, curves, ThinWall::Symmetric(GUSSET_THICKNESS), false).expect("the rib is built");
    let rib_name = part.features()[at].header().name().clone();
    let of_rib = |part: &Part| {
        let mut names: Vec<Name> = face_names(part, at)
            .into_iter()
            .filter(|n| n.features().contains(&rib_name))
            .collect();
        names.sort();
        names
    };
    let before = of_rib(&part);
    assert_eq!(before.len(), 3, "the faces along the line and the two caps: {before:?}");
    // The same edits with the line moved: its ends on the same faces of the legs.
    let sketch_name = part.features()[sketch_at].header().name().clone();
    let edits = line_edits(Vec2::new(8.0, 35.0), Vec2::new(45.0, 8.0));
    let (sketch, _) = Sketch::new(sketch_name.clone(), BasePlane::Front.frame(false))
        .edit(&edits)
        .expect("the sketch solves");
    part.replace(
        sketch_at,
        Feature::Sketch(SketchFeature::new(
            sketch_name,
            PlaneChoice::Base(BasePlane::Front),
            false,
            sketch,
        )),
    );
    part.regenerate(sketch_at).expect("the part regenerates");
    assert_eq!(of_rib(&part), before);
}

#[test]
fn a_line_along_a_face_of_the_body_fills_the_space_on_its_side_or_fails_within() {
    // Along the inner face of the floor of the frame: up, the whole cavity, 56 · 36; down, into the floor, where no
    // piece of the slab borders the line.
    let mut part = frame(ExtrudeExtent::Symmetric(DEPTH));
    let (added, at, _) = ribbed(
        &mut part,
        &[[(-28.0, 2.0), (28.0, 2.0)]],
        ThinWall::Symmetric(WALL),
        true,
    );
    assert_volume(added, 56.0 * 36.0 * WALL, "into the cavity");
    assert!(part.warnings(at).is_empty());
    let mut part = frame(ExtrudeExtent::Symmetric(DEPTH));
    let (curves, names) = lines_on_front(&mut part, &[[(-28.0, 2.0), (28.0, 2.0)]]);
    assert_eq!(
        parameter_error(rib(&mut part, curves, ThinWall::Symmetric(WALL), false)),
        ParameterError::RibWithin(names)
    );
}

/// A hook on the line y = 20 in the cavity of [`BOX`]: from x = 5 back to −5, up to y = 25, across to x = 10, down to
/// y = 20 and back to x = 7. The extension at each end runs back along the segment at the other end, so the stretches
/// x ∈ [−5, 5] and x ∈ [7, 10] of the line lie on a segment of the chain and on an extension at once.
const HOOK: [(f64, f64); 6] = [
    (5.0, 20.0),
    (-5.0, 20.0),
    (-5.0, 25.0),
    (10.0, 25.0),
    (10.0, 20.0),
    (7.0, 20.0),
];

/// The area of the pocket the hook closes with the line y = 20, x ∈ [−5, 10] and y ∈ [20, 25], in mm².
const HOOK_POCKET: f64 = 15.0 * 5.0;

#[test]
fn a_hook_whose_extensions_run_back_along_its_own_segments_gives_the_same_rib_drawn_either_way() {
    // Behind the hook as drawn, in front of it drawn the other way, lies the cavity but the pocket. Its part above the
    // line borders the outside of the hook; its part below borders the chain only along the stretches the extensions
    // share with the end segments, and is part of the rib all the same.
    let mut reversed = HOOK;
    reversed.reverse();
    for (case, points, flip, last_first) in [
        ("as drawn", HOOK, true, false),
        ("as drawn, the curves chosen last first", HOOK, true, true),
        ("drawn the other way", reversed, false, false),
    ] {
        let mut part = frame(ExtrudeExtent::Symmetric(DEPTH));
        let before = solid_volume(part.current());
        let names = sketch_on(&mut part, BasePlane::Front, &polyline(&points));
        let mut curves: Vec<Reference> = (points.len()..2 * points.len() - 1)
            .map(|k| reference(&part, &names[k][0]))
            .collect();
        if last_first {
            curves.reverse();
        }
        let at = rib(&mut part, curves, ThinWall::Symmetric(WALL), flip).expect(case);
        let added = solid_volume(part.current()) - before;
        assert_volume(added, (56.0 * 36.0 - HOOK_POCKET) * WALL, case);
        assert!(part.warnings(at).is_empty(), "{case}");
    }
}

#[test]
fn a_hook_whose_extensions_sort_before_the_segments_they_run_along_gives_the_same_rib() {
    // The hook of the test above with its end segments split: the names of the pieces sort after those of the end
    // points, which name the extensions. The stretches an extension shares with the chain are faces of the slab named
    // after both, and the part below the line borders the chain all the same, whichever name sorts first.
    let mut part = frame(ExtrudeExtent::Symmetric(DEPTH));
    let before = solid_volume(part.current());
    let (first, last) = (HOOK.len(), 2 * HOOK.len() - 2);
    let mut edits = polyline(&HOOK);
    edits.extend([(first, 0.0), (last, 8.5)].map(|(segment, x)| SketchEdit::Split {
        entity: created(segment),
        at: SplitPlace::Nearest(Vec3::new(x, 20.0, 0.0)),
    }));
    let names = sketch_on(&mut part, BasePlane::Front, &edits);
    let pieces: Vec<Name> = names[edits.len() - 2..]
        .iter()
        .flat_map(|created| created[..2].iter().cloned())
        .collect();
    let ends = [&names[0][0], &names[HOOK.len() - 1][0]];
    assert!(
        pieces.iter().all(|piece| ends.iter().all(|&end| end < piece)),
        "the end points, which name the extensions, sort before the pieces they run along"
    );
    let between = names[first + 1..last].iter().map(|created| created[0].clone());
    let curves: Vec<Reference> = between.chain(pieces).map(|n| reference(&part, &n)).collect();
    let at = rib(&mut part, curves, ThinWall::Symmetric(WALL), true).expect("the rib is built");
    let added = solid_volume(part.current()) - before;
    assert_volume(added, (56.0 * 36.0 - HOOK_POCKET) * WALL, "split");
    assert!(part.warnings(at).is_empty());
}
