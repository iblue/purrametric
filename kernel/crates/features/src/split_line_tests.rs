//! Tests of the Split Line feature: the Faces of a Surface Sketch split along its curves, as its regions split them,
//! and the Faces in the plane of a planar sketch, with the new Edges named after their entities; the curves that split
//! nothing, the sketches it refuses, and Faces changed between the sketch and the feature.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_expression::{Expression, Number, NumberKind, Variable, VariableTable};
use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::Turns;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, Frame, ParameterAxis, Plane};
use pm_naming::{EntityKind, Name, NameBody, Reference, Token};
use pm_numerics::{Vec2, Vec3};
use pm_sketch::{CircleEntity, DerivationKind, Derived, EntityGeometry, SketchEdit, SurfacePlace};
use pm_topology::BodyKind;

use crate::piece_tests::lines;
use crate::prelude::*;
use crate::surface_sketch_tests::{
    CARRIED, HEIGHT, RADIUS, cylinder, line_edits, line_edits_after, middle_of, sketch_on_cylinder, slot,
    surface_sketch,
};
use crate::tests::{Block, block, circle, created, ellipse, face_reference, sketch_on, solved_sketch};
use crate::tool_tests::spatial_sketch;
use crate::{
    BasePlane, Feature, FeatureError, FeatureParameter, ParameterError, Part, PlaneChoice, PlaneDefinition,
    PlaneFeature, ReferenceError, SplitAlong, SplitLineFeature, SurfaceLine, SurfacePlacement, resolve_faces,
};

/// The height of a ring around the mantle of [`cylinder`] above the origin of a sketch in the middle of the mantle.
const RING: f64 = 0.5;

/// Inserts a Split Line of the sketch at `sketch` at the marker and regenerates it: its index, or the error.
pub(crate) fn split_line(part: &mut Part, sketch: usize) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::SplitLine);
    let reference = Reference::restore(EntityKind::Sketch, part.features()[sketch].name().clone());
    let at = part.insert(Feature::SplitLine(SplitLineFeature::new(
        name,
        SplitAlong::Sketch(reference),
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The number of Faces of the only Body of the state after `at`, a solid.
pub(crate) fn faces_of_solid(part: &Part, at: usize) -> usize {
    let world = part.state_after(at).expect("computed").world();
    let bodies: Vec<_> = world.bodies().iter().collect();
    let [(_, body)] = bodies[..] else { panic!("one body") };
    assert_eq!(body.kind(), BodyKind::Solid);
    world.faces().iter().count()
}

/// The entities after which the Edges the Split Line at `at` created are named, one per Edge, sorted.
pub(crate) fn split_edges(part: &Part, at: usize) -> Vec<Vec<Name>> {
    let split = part.features()[at].name();
    let mut entities: Vec<Vec<Name>> = part
        .state_after(at)
        .expect("computed")
        .world()
        .edges()
        .iter()
        .filter_map(|(_, edge)| match edge.name()?.stem().body() {
            NameBody::Created { creator, role, sources } if creator == split => {
                assert_eq!(*role, Token::SplitLine);
                Some(sources.clone())
            }
            _ => None,
        })
        .collect();
    entities.sort();
    entities
}

/// The edits of a ring around the mantle of the cylinder of the part, from the place `origin` on `mantle` in the state
/// after `at`: the line from a point [`RING`] above the origin to its copy one turn on.
pub(crate) fn ring_edits(
    part: &Part,
    at: usize,
    mantle: &Reference,
    origin: &SurfacePlace,
) -> Vec<pm_sketch::SketchEdit> {
    ring_edits_at(part, at, mantle, origin, RING)
}

/// [`ring_edits`] with the ring `height` above the origin.
pub(crate) fn ring_edits_at(
    part: &Part,
    at: usize,
    mantle: &Reference,
    origin: &SurfacePlace,
    height: f64,
) -> Vec<pm_sketch::SketchEdit> {
    let input = part.state_after(at).expect("computed");
    let faces = resolve_faces(std::slice::from_ref(mantle), input).expect("resolved");
    let placement = SurfacePlacement::new(input, &faces, origin).expect("lies flat");
    let Turns::Beside(r) = placement.flattening().turns() else {
        panic!("a cylinder turns by a translation")
    };
    let p = Vec2::new(-1.0, height);
    line_edits(p, r.apply(p))
}

#[test]
fn a_circle_on_the_mantle_splits_a_disc_from_it() {
    let (mut part, sketch, names) = sketch_on_cylinder();
    let before = faces_of_solid(&part, sketch);
    let at = split_line(&mut part, sketch).expect("splits");
    assert_eq!(
        faces_of_solid(&part, at),
        before + 1,
        "the disc beside the rest of the mantle"
    );
    let circle = names[1][0].clone();
    assert_eq!(split_edges(&part, at), vec![vec![circle]]);
    // The disc is the Face bounded by the new Edge alone.
    let world = part.state_after(at).expect("computed").world();
    let split = part.features()[at].name();
    let discs = world
        .faces()
        .iter()
        .map(|(id, _)| world.face(id))
        .filter(|face| {
            face.lanes()
                .all(|lane| lane.edge().name().and_then(|n| n.owning_feature()).as_ref() == Some(split))
        })
        .count();
    assert_eq!(discs, 1);
    // The Split Line consumes its sketch, as a feature that takes its regions does.
    assert_eq!(
        part.features()[at].consumes(),
        vec![part.features()[sketch].name().clone()]
    );
}

#[test]
fn a_chord_splits_the_cap_only_when_both_ends_reach_the_rim() {
    // A visible gap in the flat, small compared with the radius and well above the Face tolerance.
    const GAP: f64 = 0.142;
    for (end, cuts) in [(RADIUS - GAP, false), (RADIUS, true)] {
        let (mut part, at) = cylinder();
        let lid = face_reference(&part, at, Token::End);
        let origin = middle_of(&part, at, &lid, 0);
        let edits = line_edits(Vec2::new(0.0, -RADIUS), Vec2::new(0.0, end));
        let (sketch, _) = surface_sketch(&mut part, vec![lid], origin, &edits).expect("flat");
        let before = faces_of_solid(&part, sketch);
        let result = split_line(&mut part, sketch);
        if cuts {
            assert_eq!(faces_of_solid(&part, result.expect("a diameter")), before + 1);
        } else {
            assert!(matches!(
                result,
                Err(FeatureError::Parameter(ParameterError::NothingSplit { .. }))
            ));
        }
    }
}

#[test]
fn a_ring_around_the_band_splits_the_mantle_into_two_bands() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let edits = ring_edits(&part, at, &mantle, &origin);
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("flat");
    let before = faces_of_solid(&part, sketch);
    let split = split_line(&mut part, sketch).expect("splits");
    assert_eq!(faces_of_solid(&part, split), before + 1);
    assert_eq!(split_edges(&part, split), vec![vec![names[2][0].clone()]]);
    // The ring closes on itself: one Vertex, where the line meets its own start one turn on.
    let world = part.state_after(split).expect("computed").world();
    let (_, ring) = world
        .edges()
        .iter()
        .find(|(_, e)| {
            e.name()
                .is_some_and(|n| n.owning_feature().as_ref() == Some(part.features()[split].name()))
        })
        .expect("the ring");
    assert!(ring.start().is_some() && ring.start() == ring.end(), "{ring:?}");
}

#[test]
fn curves_that_bound_no_region_split_nothing() {
    // A line from the lower rim into the mantle and a line inside it: slits, which split no Face.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let mut edits = line_edits(Vec2::new(0.0, -RING), Vec2::new(0.0, -10.0));
    edits.extend(line_edits_after(3, Vec2::new(2.0, 1.0), Vec2::new(3.0, 1.5)));
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("flat");
    let error = split_line(&mut part, sketch).expect_err("nothing to split");
    let FeatureError::Parameter(ParameterError::NothingSplit { sketch: named }) = error else {
        panic!("nothing split: {error:?}")
    };
    assert_eq!(&named, part.features()[sketch].name());
}

/// A cylinder with a Surface Sketch on its mantle holding a circle of radius 1 about the origin and a line along x
/// from x = −2 to `end`, split along it: the part, the index of the Split Line, the number of Faces before it, and the
/// names of the circle and the line.
fn circle_and_line(end: f64) -> (Part, usize, usize, Name, Name) {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let mut edits = circle(0.0, 0.0, 1.0);
    let first = edits.len();
    edits.extend(line_edits_after(first, Vec2::new(-2.0, 0.0), Vec2::new(end, 0.0)));
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("flat");
    let before = faces_of_solid(&part, sketch);
    let split = split_line(&mut part, sketch).expect("splits");
    (part, split, before, names[1][0].clone(), names[first + 2][0].clone())
}

#[test]
fn only_the_curves_between_two_regions_split() {
    // A line from outside the circle to its centre has an end inside the mantle on either side of the circle: it
    // bounds no region, so only the circle splits, one Edge from the point where the line crosses it back to it.
    let (part, split, before, circle_name, _) = circle_and_line(0.0);
    assert_eq!(faces_of_solid(&part, split), before + 1);
    assert_eq!(
        split_edges(&part, split),
        vec![vec![circle_name]],
        "nothing of the line"
    );
    // A line through the circle: the chord inside it parts the disc, its pieces outside split nothing.
    let (part, split, before, circle_name, line) = circle_and_line(2.0);
    assert_eq!(faces_of_solid(&part, split), before + 2, "the disc in two halves");
    assert_eq!(
        split_edges(&part, split),
        vec![vec![line], vec![circle_name.clone()], vec![circle_name]],
        "the two arcs of the circle and the chord"
    );
}

#[test]
fn curves_across_a_join_split_both_faces_and_the_edge_between_them() {
    // A rectangle across an Edge of the wall of a slot: a region on two Faces, cut from both.
    let (mut part, at, wall) = slot();
    let origin = middle_of(&part, at, &wall[0], 0);
    let corners = [(-1.0, -1.0), (5.0, -1.0), (5.0, 1.0), (-1.0, 1.0)];
    let mut edits: Vec<pm_sketch::SketchEdit> = corners
        .iter()
        .map(|&(x, y)| pm_sketch::SketchEdit::AddPoint {
            position: Vec2::new(x, y).with_z(0.0),
        })
        .collect();
    edits.extend((0..4).map(|i| pm_sketch::SketchEdit::AddEntity {
        geometry: pm_sketch::EntityGeometry::Line(pm_sketch::LineEntity {
            start: created(i),
            end: created((i + 1) % 4),
        }),
        construction: false,
    }));
    let (sketch, names) = surface_sketch(&mut part, wall, origin, &edits).expect("flat");
    let before = faces_of_solid(&part, sketch);
    let split = split_line(&mut part, sketch).expect("splits");
    assert_eq!(
        faces_of_solid(&part, split),
        before + 2,
        "a piece of each of the two Faces"
    );
    let edges = split_edges(&part, split);
    for line in &names[4..8] {
        assert!(edges.contains(&vec![line[0].clone()]), "{line:?} in {edges:?}");
    }
    assert_eq!(
        edges.len(),
        6,
        "the two lines across the join in a piece on each Face: {edges:?}"
    );
}

/// The width of the block of [`block`] along x, its depth along y and its height along z, from the origin.
const BLOCK: [f64; 3] = [20.0, 10.0, 5.0];

/// The areas of the Faces of the Bodies of the state after `at` that lie at the height `z`, ascending.
fn areas_at(part: &Part, at: usize, z: f64) -> Vec<f64> {
    let world = part.state_after(at).expect("computed").world();
    let level = Plane::new(Frame::new(Vec3::Z * z, Vec3::Z, Vec3::X).expect("not parallel"));
    let mut areas: Vec<f64> = world
        .faces()
        .iter()
        .map(|(id, _)| world.face(id))
        .filter(|face| face.lies_in_plane(&level).is_some())
        .map(|face| face.area().expect("an area"))
        .collect();
    areas.sort_by(f64::total_cmp);
    areas
}

/// Whether `areas` are `expected`, one by one.
fn are(areas: &[f64], expected: &[f64]) -> bool {
    areas.len() == expected.len() && areas.iter().zip(expected).all(|(a, e)| (a - e).abs() < 1e-9)
}

/// The block with a sketch on its top with the edits `edits`, in the coordinates of the block, and a Split Line of it:
/// the part and the index of the Split Line, or its error, and the sketch.
fn split_top(edits: &[SketchEdit]) -> (Part, usize, Result<usize, FeatureError>) {
    let Block { mut part, .. } = block();
    let top = face_reference(&part, 1, Token::End);
    let sketch = sketch_on(&mut part, PlaneChoice::On(top), edits);
    let split = split_line(&mut part, sketch);
    (part, sketch, split)
}

/// The name of the entity number `n` of the sketch at `at`, in the order of its entities.
fn entity(part: &Part, at: usize, n: usize) -> Name {
    let sketch = solved_sketch(part, at);
    let (_, entity) = sketch.entities().nth(n).expect("the entity");
    entity.name.clone()
}

#[test]
fn a_line_from_edge_to_edge_splits_the_face_its_sketch_lies_on() {
    // Across the top at x = 6; from the corner at the origin to the opposite Edge at x = 6; and beyond the Face on both
    // sides. Each is one new Edge named after the line, and only the top is split.
    let [width, depth, height] = BLOCK;
    let cases = [
        ([6.0, 0.0, 6.0, depth], [6.0 * depth, 14.0 * depth]),
        ([0.0, 0.0, 6.0, depth], [3.0 * depth, 17.0 * depth]),
        ([6.0, -4.0, 6.0, depth + 7.0], [6.0 * depth, 14.0 * depth]),
    ];
    for (line, expected) in cases {
        let (part, sketch, split) = split_top(&lines(&[line]));
        let split = split.expect("splits");
        assert!(are(&areas_at(&part, split, height), &expected), "{line:?}");
        assert!(are(&areas_at(&part, split, 0.0), &[width * depth]), "the bottom stays");
        assert_eq!(faces_of_solid(&part, split), 7);
        assert_eq!(split_edges(&part, split), vec![vec![entity(&part, sketch, 0)]]);
        // The Split Line consumes its sketch, as a feature that takes its regions does.
        assert_eq!(
            part.features()[split].consumes(),
            vec![part.features()[sketch].name().clone()]
        );
    }
}

#[test]
fn a_face_that_faces_against_the_sketch_is_split_along_curves_of_every_kind() {
    // The bottom of the block lies in Top and faces down, against a sketch there: a circle beside an ellipse.
    let Block { mut part, .. } = block();
    let mut edits = ellipse(13.0, 5.0, 3.0, 2.0);
    let first = edits.len();
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(4.0, 5.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Circle(CircleEntity {
            center: created(first),
            radius: 2.0,
        }),
        construction: false,
    });
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let split = split_line(&mut part, sketch).expect("splits");
    let (disc, oval) = (4.0 * PI, 6.0 * PI);
    assert!(are(
        &areas_at(&part, split, 0.0),
        &[disc, oval, BLOCK[0] * BLOCK[1] - disc - oval]
    ));
    assert_eq!(split_edges(&part, split).len(), 2);
}

#[test]
fn curves_that_separate_nothing_in_the_plane_split_nothing() {
    let [width, depth, _] = BLOCK;
    let mut unused = lines(&[[6.0, 0.0, 6.0, depth]]);
    for edit in &mut unused {
        if let SketchEdit::AddEntity { construction, .. } = edit {
            *construction = true;
        }
    }
    for (what, edits) in [
        ("an end inside the Face", lines(&[[6.0, 0.0, 6.0, 7.0]])),
        ("both ends inside the Face", lines(&[[6.0, 2.0, 6.0, 7.0]])),
        ("along an Edge", lines(&[[0.0, 0.0, width, 0.0]])),
        ("beyond the Face", lines(&[[-6.0, 0.0, -6.0, depth]])),
        ("construction geometry", unused),
        ("no curve", Vec::new()),
    ] {
        let (part, sketch, split) = split_top(&edits);
        let expected = ParameterError::NothingSplit {
            sketch: part.features()[sketch].name().clone(),
        };
        let error = split.expect_err(what);
        assert!(
            matches!(&error, FeatureError::Parameter(found) if *found == expected),
            "{what}: {error:?}"
        );
    }
    // A sketch in a plane no Face lies in.
    let (mut part, _) = cylinder();
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &circle(0.0, 0.0, 1.0));
    let error = split_line(&mut part, sketch).expect_err("no Face");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::NothingSplit { .. })),
        "{error:?}"
    );
}

#[test]
fn only_the_curves_with_two_pieces_of_the_face_beside_them_split_it() {
    // A line across the top, and one from it that ends inside: the second splits nothing and leaves no slit.
    let [_, depth, height] = BLOCK;
    let (part, sketch, split) = split_top(&lines(&[[6.0, 0.0, 6.0, depth], [6.0, 4.0, 12.0, 4.0]]));
    let split = split.expect("splits");
    assert!(are(&areas_at(&part, split, height), &[6.0 * depth, 14.0 * depth]));
    let across = entity(&part, sketch, 0);
    assert!(split_edges(&part, split).iter().all(|names| *names == [across.clone()]));
    // Carried on to the next Edge it parts the larger piece.
    let (part, _, split) = split_top(&lines(&[[6.0, 0.0, 6.0, depth], [6.0, 4.0, 20.0, 4.0]]));
    let areas = areas_at(&part, split.expect("splits"), height);
    assert!(are(&areas, &[14.0 * 4.0, 6.0 * depth, 14.0 * 6.0]), "{areas:?}");
}

#[test]
fn a_line_across_two_faces_in_its_plane_splits_both_and_their_common_edge() {
    let [_, depth, height] = BLOCK;
    let (mut part, _, split) = split_top(&lines(&[[6.0, 0.0, 6.0, depth]]));
    split.expect("splits");
    // The top lies in two Faces now; a sketch on one of them goes on across the other.
    let level = Reference::restore(EntityKind::Plane, part.new_feature_name(Token::Plane));
    let plane = part.insert(Feature::Plane(PlaneFeature::new(
        level.name().clone(),
        PlaneDefinition::Offset {
            base: PlaneChoice::Base(BasePlane::Top),
            distance: height,
            reverse: false,
        },
        false,
    )));
    part.regenerate(plane).expect("a plane at the top");
    let sketch = sketch_on(&mut part, PlaneChoice::On(level), &lines(&[[0.0, 4.0, 20.0, 4.0]]));
    let at = split_line(&mut part, sketch).expect("splits both");
    let areas = areas_at(&part, at, height);
    assert!(
        are(&areas, &[6.0 * 4.0, 6.0 * 6.0, 14.0 * 4.0, 14.0 * 6.0]),
        "{areas:?}"
    );
    assert_eq!(split_edges(&part, at).len(), 2, "an Edge on each Face");
}

#[test]
fn a_spatial_sketch_is_refused() {
    let Block { mut part, .. } = block();
    spatial_sketch(&mut part, &lines(&[[6.0, 0.0, 6.0, 10.0]]));
    let sketch = part.features().len() - 1;
    let error = split_line(&mut part, sketch).expect_err("a sketch in space");
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)),
        "{error:?}"
    );
}

#[test]
fn a_sketch_on_faces_split_since_splits_their_pieces() {
    // Two sketches on the whole mantle, a ring and a circle across it. The Split Line of the ring splits the mantle;
    // that of the circle finds the mantle in two pieces and cuts the disc from both, along the circle the sketch drew.
    // Splitting along the ring once more splits nothing: the ring lies on an Edge now.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let edits = ring_edits(&part, at, &mantle, &origin);
    let (ring, _) = surface_sketch(&mut part, vec![mantle.clone()], origin, &edits).expect("flat");
    let (disc, names) = surface_sketch(&mut part, vec![mantle], origin, &circle(0.0, 0.0, 1.0)).expect("flat");
    let before = faces_of_solid(&part, disc);
    let first = split_line(&mut part, ring).expect("splits");
    assert_eq!(faces_of_solid(&part, first), before + 1);
    let second = split_line(&mut part, disc).expect("splits the pieces");
    assert_eq!(
        faces_of_solid(&part, second),
        before + 3,
        "the circle cuts a piece from each band"
    );
    let circle_name = names[1][0].clone();
    assert_eq!(
        split_edges(&part, second),
        vec![vec![circle_name.clone()], vec![circle_name]],
        "the circle in a piece on each band"
    );
    let error = split_line(&mut part, ring).expect_err("the ring lies on an Edge");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::NothingSplit { .. })),
        "{error:?}"
    );
}

#[test]
fn a_hole_cut_since_the_sketch_leaves_the_circle_its_split() {
    use crate::surface_sketch_tests::{hole_beside, origin_of};
    // A hole through the cylinder between the sketch and the Split Line, a quarter turn from the circle: the circle
    // splits the disc from the mantle as before, and the windows of the hole, which bound no region of the sketch,
    // split nothing.
    let (mut part, sketch, names) = sketch_on_cylinder();
    let toward = origin_of(&part, sketch);
    let hole = hole_beside(&mut part, toward);
    let before = faces_of_solid(&part, hole);
    let at = split_line(&mut part, sketch).expect("splits");
    assert_eq!(faces_of_solid(&part, at), before + 1);
    assert_eq!(split_edges(&part, at), vec![vec![names[1][0].clone()]]);
}

/// How near a point lies to a curve it lies on exactly, the same Curve evaluated at the same place: the rounding of a
/// projection onto it.
const ROUNDING: f64 = 1e-9;

/// The image of the entity `entity` of the sketch at `sketch` in the state after `at`, in space: with the Curve on the
/// Faces it was converted from where `kept`, and as the image of its curve in the flat otherwise.
fn image_of(part: &Part, at: usize, sketch: usize, entity: &Name, kept: bool) -> Vec<(Curve, f64, f64)> {
    let state = part.state_after(at).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let curve = entry.sketch.named_curve(entity).expect("solved").expect("a curve");
    let on_faces = match kept {
        true => entry.sketch.curve_on_faces(entity),
        false => None,
    };
    entry
        .place()
        .curve_in_space(&curve.curve, on_faces, curve.t0, curve.t1)
        .expect("an image")
}

/// The points of `pieces` at nine places along each.
fn samples(pieces: &[(Curve, f64, f64)]) -> Vec<Vec3> {
    pieces
        .iter()
        .flat_map(|(c, a, b)| (0..=8).map(move |k| c.eval(a + (b - a) * f64::from(k) / 8.0)))
        .collect()
}

/// How far the point `p` lies from the nearest of the curves `pieces`.
fn off(p: Vec3, pieces: &[(Curve, f64, f64)]) -> f64 {
    pieces
        .iter()
        .map(|(c, a, b)| c.project(p, *a, *b).1)
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn a_curve_converted_from_another_surface_sketch_splits_the_faces_exactly_along_its_image() {
    // A circle on the dome, which lies flat strained, and a second sketch on the dome that converts it: the Split Line
    // of the second splits the dome along the image of the circle in the first, where the curve of the second in its
    // flat lies on that image only within the fits.
    let (mut part, at, dome) = crate::surface_sketch_tests::dome();
    let origin = middle_of(&part, at, &dome, 0);
    let (first, names) = surface_sketch(&mut part, vec![dome.clone()], origin, &circle(0.0, 0.0, 3.0)).expect("flat");
    let circle_name = names[1][0].clone();
    let source = Reference::new(part.state_after(first).expect("computed"), circle_name.clone()).expect("the circle");
    let convert = SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![source],
        construction: false,
        derived: Derived::default(),
    };
    let (second, _) = surface_sketch(&mut part, vec![dome], origin, &[convert]).expect("converts");
    let solved = crate::tests::solved_sketch(&part, second);
    let (derivation, _) = solved
        .derivations()
        .find(|(_, d)| d.kind == DerivationKind::Convert)
        .expect("the conversion");
    let converted = solved
        .entities()
        .find(|(_, e)| e.derivations.contains(&derivation))
        .map(|(_, e)| e.name.clone())
        .expect("the converted circle, in one piece on the dome");
    let circle_image = image_of(&part, second, first, &circle_name, true);
    // The converted curve is the image of the circle; its curve in the flat, the general case, lies on it within the
    // accuracy of the fits.
    for p in samples(&image_of(&part, second, second, &converted, true)) {
        assert!(
            off(p, &circle_image) < ROUNDING,
            "{p:?} off by {}",
            off(p, &circle_image)
        );
    }
    for p in samples(&image_of(&part, second, second, &converted, false)) {
        assert!(
            off(p, &circle_image) < CARRIED,
            "{p:?} off by {}",
            off(p, &circle_image)
        );
    }
    let split = split_line(&mut part, second).expect("splits");
    let world = part.state_after(split).expect("computed").world();
    let split_name = part.features()[split].name();
    let edges: Vec<(Curve, f64, f64)> = world
        .edges()
        .iter()
        .filter(|(_, edge)| {
            edge.name().is_some_and(
                |name| matches!(name.stem().body(), NameBody::Created { creator, .. } if creator == split_name),
            )
        })
        .map(|(_, edge)| (edge.curve().clone(), edge.t0(), edge.t1()))
        .collect();
    assert!(!edges.is_empty(), "the converted circle splits the dome");
    for p in samples(&edges) {
        assert!(
            off(p, &circle_image) < ROUNDING,
            "{p:?} off by {}",
            off(p, &circle_image)
        );
    }
}

/// Inserts a Split Line along the line of the Surface of `face` at `share` of `held` at the marker and regenerates it:
/// its index, or the error.
fn split_across(part: &mut Part, face: Reference, held: ParameterAxis, share: f64) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::SplitLine);
    let along = SplitAlong::SurfaceLine(SurfaceLine { face, held, share });
    let at = part.insert(Feature::SplitLine(SplitLineFeature::new(name, along)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

#[test]
fn a_line_of_the_surface_splits_its_face_and_the_edge_is_named_after_it() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let before = faces_of_solid(&part, at);
    let split = split_across(&mut part, mantle.clone(), ParameterAxis::V, 0.25).expect("a ring");
    assert_eq!(faces_of_solid(&part, split), before + 1);
    assert_eq!(split_edges(&part, split), vec![vec![mantle.name().clone()]]);
    // Nothing is consumed: the Face stays in the Body, in two pieces a later feature refers to.
    assert_eq!(part.features()[split].consumes(), Vec::new());
    let world = part.state_after(split).expect("computed").world();
    let names: Vec<&Name> = world
        .faces()
        .iter()
        .map(|(_, face)| face.name())
        .filter(|name| name.stem() == mantle.name().stem())
        .collect();
    assert!(names.len() == 2 && names[0] != names[1], "{names:?}");
}

#[test]
fn the_place_of_a_line_is_a_share_that_a_variable_can_drive() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let split = split_across(&mut part, mantle, ParameterAxis::V, 0.25).expect("a ring");
    assert_eq!(
        part.features()[split].parameters(),
        [(FeatureParameter::Share, NumberKind::Percent, Number::Real(0.25))]
    );
    // The rings before and after lie as far from the two ends of the cylinder.
    let height = |part: &Part| {
        let split_name = part.features()[split].name();
        let edges = part.state_after(split).expect("computed").world().edges();
        let mut rings = edges
            .iter()
            .filter(|(_, e)| e.name().and_then(|n| n.owning_feature()).as_ref() == Some(split_name));
        let (_, ring) = rings.next().expect("the ring");
        ring.curve().eval(ring.t0()).z
    };
    let before = height(&part);
    let table = VariableTable::new(vec![Variable {
        name: "place".into(),
        expression: "3 / 4 * 100".into(),
    }]);
    part.set_variables(table, &[]).expect("a valid table");
    let mut driven = part.features()[split].with_number(FeatureParameter::Share, Number::Real(0.75));
    driven.set_drivers(vec![(
        FeatureParameter::Share,
        Expression::parse("place").expect("an expression"),
    )]);
    part.replace(split, driven);
    part.regenerate(0).expect("the ring moves");
    let after = height(&part);
    assert!(
        ((before - after).abs() - HEIGHT / 2.0).abs() < 1e-9,
        "from {before} to {after}"
    );
}

#[test]
fn a_line_that_cuts_nothing_and_a_share_beyond_the_face_are_refused() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let error = split_across(&mut part, mantle.clone(), ParameterAxis::V, 1.0).expect_err("the rim");
    let face = mantle.name().clone();
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::LineCutsNothing { face: named }) if *named == face),
        "{error:?}"
    );
    part.remove(part.features().len() - 1);
    let error = split_across(&mut part, mantle, ParameterAxis::V, 1.5).expect_err("beyond the rim");
    assert!(
        matches!(
            error,
            FeatureError::Parameter(ParameterError::ShareOutOfRange { share: 1.5 })
        ),
        "{error:?}"
    );
    part.remove(part.features().len() - 1);
    // A sketch is no Face.
    let sketch = Reference::restore(EntityKind::Sketch, part.features()[0].name().clone());
    let error = split_across(&mut part, sketch, ParameterAxis::V, 0.5).expect_err("no Face");
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)),
        "{error:?}"
    );
}
