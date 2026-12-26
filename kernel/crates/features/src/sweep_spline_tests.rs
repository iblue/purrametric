//! Tests of what is built on a sweep along a spline that turns far: fillets and chamfers of its Edges, walls of its
//! solid, its Faces moved and offset, a sketch on its cap, a Boolean with a block it passes through and its way through
//! STEP, each along three long splines in space; the names of its Faces while the spline is dragged; and the paths that
//! bring the profile back to itself, as a user is told of them.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_exchange::{ExchangeBody, StepHeader, write_step};
use pm_face_algorithms::prelude::*;
use pm_geometry::{CubicEnds, CurveEval, Frame, Surface, SurfaceEval, centripetal_nodes};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Vec3, cos, sin};
use pm_operations::SweepError;
use pm_sketch::{EntityGeometry, InterpolatingSplineEntity, LineEntity, Sketch, SketchEdit, SketchRef};
use pm_topology::BodyKind;

use crate::tests::{Collect, boolean_of, circle, created, extrude_into, failure, rectangle, sketch_on, solved_sketch};
use crate::tool_tests::{reference, region};
use crate::{
    BasePlane, BooleanSpec, ChamferFeature, ChamferMeasure, ChamferSet, EndCondition, ExtrudeExtent, Feature,
    FeatureError, FeatureWarning, FilletFeature, FilletSet, HollowFeature, HollowSide, ImportFeature, MoveFaceFeature,
    OffsetSurfaceFeature, OperationError, Part, PlaneChoice, ProfileResult, SketchFeature, State, SweepFeature,
    ToolOperation,
};

/// The area of the square of the tests, 2 wide about the origin.
const AREA: f64 = 4.0;

/// The relative difference up to which two measures are the same.
const SAME: f64 = 1e-6;

/// Three splines from the origin along y whose tangents turn by more than half a turn: a spiral that rises over one
/// turn and a half, loops that pass over each other, and a zigzag that leaves every plane.
fn long_splines() -> [(&'static str, Vec<Vec3>); 3] {
    let spiral = (0..13)
        .map(|k| {
            let turn = 0.8 * f64::from(k);
            Vec3::new(
                12.0 * cos(turn) - 12.0,
                12.0 * sin(turn),
                1.2 * turn + 0.4 * sin(2.0 * turn),
            )
        })
        .collect();
    let loops = vec![
        Vec3::ZERO,
        Vec3::new(1.0, 20.0, 1.0),
        Vec3::new(13.0, 30.0, 5.0),
        Vec3::new(24.0, 18.0, 10.0),
        Vec3::new(10.0, 8.0, 12.0),
        Vec3::new(-10.0, 10.0, 9.0),
        Vec3::new(-16.0, 23.0, 15.0),
    ];
    let zigzag = vec![
        Vec3::ZERO,
        Vec3::new(2.0, 14.0, 0.0),
        Vec3::new(14.0, 17.0, 6.0),
        Vec3::new(17.0, 6.0, 17.0),
        Vec3::new(28.0, -6.0, 20.0),
        Vec3::new(40.0, 0.0, 9.0),
        Vec3::new(37.0, 12.0, -5.0),
    ];
    [("spiral", spiral), ("loops", loops), ("zigzag", zigzag)]
}

/// The edits of a spline through `points`, whose handle at the start holds its tangent along `start`, after the edits
/// before it, `before` of them; the spline is the last one.
fn spline(points: &[Vec3], start: Vec3, before: usize) -> Vec<SketchEdit> {
    let nodes = centripetal_nodes(points);
    // As fast as the spline leaves its first point for the second one: the derivative is three times the handle.
    let reach = points[0].dist(points[1]) / (nodes[1] - nodes[0]) / 3.0;
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .copied()
        .chain([points[0] + start * reach])
        .map(|position| SketchEdit::AddPoint { position })
        .collect();
    let at = |k: usize| created(before + k);
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..points.len()).map(at).collect::<Vec<SketchRef>>(),
            ends: CubicEnds::Open([Some(at(points.len())), None]),
            nodes: None,
        }),
        construction: false,
    });
    edits
}

/// A sweep of the square along the curves of a 3D sketch.
struct Swept {
    part: Part,
    /// The curves of the 3D sketch, in the order of the edits.
    path: Vec<Name>,
    /// The points of the 3D sketch.
    points: Vec<Name>,
    /// The indices of the 3D sketch and of the sweep.
    sketch: usize,
    sweep: usize,
    /// The length of the path.
    length: f64,
}

/// The square of the tests as the edits of a sketch.
fn square() -> Vec<SketchEdit> {
    rectangle(-1.0, -1.0, 2.0, 2.0)
}

/// The region of `profile`, a sketch on Front, swept along the curves of a 3D sketch of `edits` into the kind of result
/// `solid` says; the part before the sweep is regenerated.
fn insert_sweep(profile: &[SketchEdit], edits: &[SketchEdit], solid: bool) -> Swept {
    let mut part = Part::new(Arc::new(Collect::default()));
    sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), profile);
    let profile = region(&part, 0);
    let name = part.new_feature_name(Token::SpatialSketch);
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world");
    let (drawn, created) = Sketch::new_spatial(name.clone(), frame)
        .edit(edits)
        .expect("the sketch solves");
    let names = |points: bool| -> Vec<Name> {
        let chosen = edits.iter().zip(&created);
        chosen
            .filter(|(edit, _)| matches!(edit, SketchEdit::AddPoint { .. }) == points)
            .map(|(_, names)| names[0].clone())
            .collect()
    };
    let (points, path) = (names(true), names(false));
    let length = drawn
        .entities()
        .filter(|(_, e)| path.contains(&e.name))
        .map(|(id, _)| {
            let c = drawn.entity_curve(id).expect("solved").expect("a curve");
            c.curve.length(c.t0, c.t1).expect("converges")
        })
        .sum();
    let sketch = part.insert(Feature::Sketch(SketchFeature::spatial(name, drawn)));
    part.regenerate(sketch).expect("the 3D sketch regenerates");
    let result = match solid {
        true => ProfileResult::Solid(ToolOperation::NewBody),
        false => ProfileResult::Surface,
    };
    let feature = SweepFeature::new(
        part.new_feature_name(Token::Sweep),
        vec![profile],
        path.iter().map(|n| reference(&part, n)).collect(),
        0.0,
        result,
    );
    let sweep = part.insert(Feature::Sweep(feature));
    Swept {
        part,
        path,
        points,
        sketch,
        sweep,
        length,
    }
}

/// The region of `profile` swept along the spline through `points`, regenerated.
fn swept(profile: &[SketchEdit], points: &[Vec3]) -> Swept {
    let mut swept = insert_sweep(profile, &spline(points, Vec3::Y, 0), true);
    swept
        .part
        .regenerate(swept.sweep)
        .expect("the path stays clear of itself");
    swept
}

/// Runs `test` for a sweep of the square along each of the long splines.
fn along_each(test: impl Fn(&str, Swept)) {
    for (name, points) in long_splines() {
        test(name, swept(&square(), &points));
    }
}

/// The volumes of the solids of the state, in its order.
fn volumes(state: &State) -> Vec<f64> {
    let world = state.world();
    state
        .bodies_of(BodyKind::Solid)
        .map(|b| {
            let mass = world.body(b).mass_properties(0.1 * SAME);
            mass.expect("converges").volume
        })
        .collect()
}

/// Asserts that `found` is `expected` within [`SAME`] of it.
fn assert_same(found: f64, expected: f64, what: &str) {
    assert!(
        (found - expected).abs() < SAME * expected,
        "{what}: {found} against {expected}"
    );
}

/// Inserts `feature` at the marker and regenerates it; its index.
fn insert(part: &mut Part, what: &str, feature: Feature) -> usize {
    let at = part.insert(feature);
    if let Err(failure) = part.regenerate(at) {
        panic!("{what}: {:?}", failure.error);
    }
    at
}

/// The names of the side Faces of the sweep, or with `sides` false of its two caps, the start before the end.
fn faces(part: &Part, sides: bool) -> Vec<Name> {
    let state = part.current();
    let world = state.world();
    let of_kind = |s: &Surface| matches!(s, Surface::Sweep(_)) == sides;
    let mut faces: Vec<_> = world
        .body(state.bodies()[0])
        .faces()
        .filter(|f| of_kind(f.surface()))
        .collect();
    // The start lies in the plane y = 0 about the origin.
    faces.sort_by(|a, b| {
        let from_start = |f: &pm_topology::FaceRef<'_>| {
            let inside = f.inner_point();
            f.surface().eval(inside.x, inside.y).length()
        };
        from_start(a).total_cmp(&from_start(b))
    });
    faces.iter().map(|f| f.name().clone()).collect()
}

/// References to the four Edges between two side Faces, which run along the whole path.
fn side_edges(part: &Part) -> Vec<Reference> {
    let state = part.current();
    let world = state.world();
    let along = |e: &pm_topology::EdgeRef<'_>| e.faces().all(|f| matches!(f.surface(), Surface::Sweep(_)));
    let edges = world.body(state.bodies()[0]).edges().filter(along);
    let found: Vec<Reference> = edges.map(|e| reference(part, e.name().expect("named"))).collect();
    assert_eq!(found.len(), 4, "one Edge per corner of the square");
    found
}

/// A Fillet of the radius `size` on the edges and faces `targets`.
fn fillet(part: &mut Part, targets: Vec<Reference>, size: f64) -> Feature {
    let set = FilletSet {
        targets,
        size,
        controls: Vec::new(),
    };
    Feature::Fillet(FilletFeature::new(
        part.new_feature_name(Token::Fillet),
        vec![set],
        true,
    ))
}

#[test]
fn a_long_sweep_has_one_side_face_per_line_of_the_square() {
    along_each(|spline, swept| {
        assert_same(volumes(swept.part.current())[0], AREA * swept.length, spline);
        assert_eq!(faces(&swept.part, true).len(), 4, "{spline}");
        assert_eq!(faces(&swept.part, false).len(), 2, "{spline}");
    });
}

#[test]
fn the_side_edges_of_a_long_sweep_are_rounded_and_cut() {
    // The frame does not turn about the path, so the ball of a Fillet touches both sides in one section, and the solid
    // is the sweep of the square with its corners rounded or cut.
    along_each(|spline, mut swept| {
        let edges = side_edges(&swept.part);
        let radius = 0.4;
        let feature = fillet(&mut swept.part, edges.clone(), radius);
        let at = insert(&mut swept.part, spline, feature);
        let rounded = AREA - (4.0 - PI) * radius * radius;
        assert_same(volumes(swept.part.current())[0], rounded * swept.length, spline);
        swept.part.remove(at);
        swept.part.regenerate(at).expect("nothing after the sweep");
        let set = ChamferSet {
            targets: edges,
            measure: ChamferMeasure::Equal { width: radius },
        };
        let name = swept.part.new_feature_name(Token::Chamfer);
        let feature = Feature::Chamfer(ChamferFeature::new(name, vec![set], true));
        insert(&mut swept.part, spline, feature);
        let cut = AREA - 2.0 * radius * radius;
        assert_same(volumes(swept.part.current())[0], cut * swept.length, spline);
    });
}

#[test]
fn the_rims_of_a_long_tube_are_rounded() {
    for (spline, points) in long_splines() {
        let mut swept = swept(&circle(0.0, 0.0, 1.0), &points);
        let radius = 0.3;
        let caps = faces(&swept.part, false);
        let targets = caps.iter().map(|n| reference(&swept.part, n)).collect();
        let feature = fillet(&mut swept.part, targets, radius);
        insert(&mut swept.part, spline, feature);
        // Along a straight path a square of the radius less a quarter of a disc, turned about the axis of the tube, at
        // each end; a bend takes from one side of the tube there what it gives to the other.
        let square = radius * radius * (1.0 - radius / 2.0);
        let quarter = PI / 4.0 * radius * radius * (1.0 - radius) + radius * radius * radius / 3.0;
        let lost = 2.0 * 2.0 * PI * (square - quarter);
        let found = PI * swept.length - volumes(swept.part.current())[0];
        assert!((found - lost).abs() < 0.01 * lost, "{spline}: {found} against {lost}");
    }
}

#[test]
fn a_long_sweep_is_hollowed_into_a_pipe() {
    along_each(|spline, mut swept| {
        let caps = faces(&swept.part, false);
        let open = caps.iter().map(|n| reference(&swept.part, n)).collect();
        let name = swept.part.new_feature_name(Token::Hollow);
        let feature = Feature::Hollow(HollowFeature::new(name, open, Vec::new(), 0.25, HollowSide::Inside));
        insert(&mut swept.part, spline, feature);
        assert_same(
            volumes(swept.part.current())[0],
            (AREA - 1.5 * 1.5) * swept.length,
            spline,
        );
    });
}

#[test]
fn the_sides_of_a_long_sweep_are_moved_and_offset() {
    along_each(|spline, mut swept| {
        let sides = faces(&swept.part, true);
        let distance = 0.25;
        let references = |part: &Part| -> Vec<Reference> { sides.iter().map(|n| reference(part, n)).collect() };
        let offset = references(&swept.part);
        let name = swept.part.new_feature_name(Token::OffsetSurface);
        let feature = Feature::OffsetSurface(OffsetSurfaceFeature::new(name, offset, distance, false));
        insert(&mut swept.part, spline, feature);
        let state = swept.part.current();
        let sheet = state.bodies_of(BodyKind::Sheet).next().expect("the offset");
        // Around the path, as far on one side of it as on the other.
        let area = state.world().body(sheet).area(1e-9).expect("converges");
        assert_same(area, 4.0 * (2.0 + 2.0 * distance) * swept.length, spline);
        let moved = references(&swept.part);
        let name = swept.part.new_feature_name(Token::MoveFace);
        let feature = Feature::MoveFace(MoveFaceFeature::new(name, moved, distance, false));
        insert(&mut swept.part, spline, feature);
        let wide = 2.0 + 2.0 * distance;
        assert_same(volumes(swept.part.current())[0], wide * wide * swept.length, spline);
    });
}

#[test]
fn a_sketch_on_the_cap_of_a_long_sweep_carries_an_extrusion() {
    along_each(|spline, mut swept| {
        let [_, end] = &faces(&swept.part, false)[..] else {
            panic!("a start and an end");
        };
        let place = PlaneChoice::On(reference(&swept.part, end));
        let body = {
            let state = swept.part.current();
            state.world().body(state.bodies()[0]).name().clone()
        };
        let scope = vec![reference(&swept.part, &body)];
        // The middle of the cap in the sketch, whose origin the cap does not hold.
        let empty = sketch_on(&mut swept.part, place.clone(), &[]);
        let middle = {
            let state = swept.part.current();
            let body = state.world().body(state.bodies()[0]);
            let cap = body.faces().find(|f| f.name() == end).expect("the end");
            let corners: Vec<Vec3> = body
                .vertices()
                .filter(|v| v.edges().any(|e| e.faces().any(|f| f.id() == cap.id())))
                .map(|v| v.point())
                .collect();
            let sum = corners.iter().fold(Vec3::ZERO, |sum, &p| sum + p);
            solved_sketch(&swept.part, empty)
                .frame()
                .local(sum * (1.0 / corners.len() as f64))
        };
        swept.part.remove(empty);
        let square = rectangle(middle.x - 0.5, middle.y - 0.5, 1.0, 1.0);
        let sketch = sketch_on(&mut swept.part, place, &square);
        let before = volumes(swept.part.current())[0];
        let extent = ExtrudeExtent::OneSide(EndCondition::Blind(3.0));
        extrude_into(&mut swept.part, sketch, &[0], extent, false, ToolOperation::Add(scope))
            .unwrap_or_else(|e| panic!("{spline}: {e:?}"));
        assert_same(volumes(swept.part.current())[0], before + 3.0, spline);
        assert_eq!(swept.part.current().bodies().len(), 1, "{spline}");
    });
}

#[test]
fn a_block_that_a_long_sweep_passes_through_is_cut_and_cuts() {
    for (spline, points) in long_splines() {
        let with_block = || {
            let mut swept = swept(&square(), &points);
            // A column of 6 × 6 about the third place of the spline.
            let (x, y) = (points[3].x, points[3].y);
            let sketch = sketch_on(
                &mut swept.part,
                PlaneChoice::Base(BasePlane::Top),
                &rectangle(x - 3.0, y - 3.0, 6.0, 6.0),
            );
            let extent = ExtrudeExtent::OneSide(EndCondition::Blind(40.0));
            extrude_into(&mut swept.part, sketch, &[0], extent, false, ToolOperation::NewBody).expect("a column");
            let state = swept.part.current();
            let names: Vec<Name> = state
                .bodies()
                .iter()
                .map(|&b| state.world().body(b).name().clone())
                .collect();
            (swept, names)
        };
        let (mut cut, names) = with_block();
        let left: f64 = boolean_of(&mut cut.part, |r| BooleanSpec::Subtract {
            targets: vec![r(&names[0])],
            tools: vec![r(&names[1])],
            keep_tools: false,
        })
        .unwrap_or_else(|e| panic!("{spline}: {e:?}"))
        .iter()
        .sum();
        let (mut common, names) = with_block();
        let shared: f64 = boolean_of(&mut common.part, |r| {
            BooleanSpec::Intersect(vec![r(&names[0]), r(&names[1])])
        })
        .unwrap_or_else(|e| panic!("{spline}: {e:?}"))
        .iter()
        .sum();
        assert!(shared > 4.0 * AREA, "{spline}: {shared} of the sweep in the column");
        assert_same(left + shared, AREA * cut.length, spline);
        let (mut united, names) = with_block();
        let whole = boolean_of(&mut united.part, |r| {
            BooleanSpec::Unite(vec![r(&names[0]), r(&names[1])])
        })
        .unwrap_or_else(|e| panic!("{spline}: {e:?}"));
        assert_eq!(whole.len(), 1, "{spline}");
        assert_same(whole[0], left + 36.0 * 40.0, spline);
    }
}

#[test]
fn a_long_sweep_goes_out_to_step_and_comes_back() {
    along_each(|spline, swept| {
        let state = swept.part.current();
        let body = ExchangeBody {
            body: state.bodies()[0],
            name: spline,
        };
        let header = StepHeader {
            file_name: "sweep.step",
            time_stamp: "2026-12-24T12:00:00",
            product: spline,
        };
        let text = write_step(state.world(), &[body], &header)
            .expect("a sweep is written")
            .text;
        let mut back = Part::new(Arc::new(Collect::default()));
        let name = back.new_feature_name(Token::Import);
        let feature = ImportFeature::new(name, "sweep.step".to_string(), Arc::from(text));
        insert(&mut back, spline, Feature::Import(feature));
        let count = |part: &Part| {
            let state = part.current();
            let body = state.world().body(state.bodies()[0]);
            (body.faces().count(), body.edges().count(), body.vertices().count())
        };
        assert_eq!(count(&back), count(&swept.part), "{spline}");
        assert_same(volumes(back.current())[0], AREA * swept.length, spline);
    });
}

#[test]
fn a_dragged_spline_keeps_the_names_a_fillet_refers_to() {
    // The first bend of the zigzag opened and closed further: the tangents turn by less and by more, and the Edge the
    // Fillet names stays the same one.
    let [.., (_, points)] = long_splines();
    let mut swept = swept(&square(), &points);
    let edges = side_edges(&swept.part);
    let feature = fillet(&mut swept.part, edges, 0.4);
    insert(&mut swept.part, "the zigzag", feature);
    let names = |part: &Part| -> Vec<Name> {
        let state = part.current();
        let mut names: Vec<Name> = state
            .world()
            .body(state.bodies()[0])
            .faces()
            .map(|f| f.name().clone())
            .collect();
        names.sort();
        names
    };
    let before = names(&swept.part);
    for to in [
        Vec3::new(15.0, 19.0, 5.0),
        Vec3::new(12.0, 20.0, 2.0),
        Vec3::new(16.0, 15.0, 9.0),
    ] {
        let state = swept.part.state_after(swept.sketch).expect("computed");
        let drawn = &state.sketches().last().expect("the 3D sketch").sketch;
        let drawn = drawn.drag(&swept.points[2], to).expect("the point moves");
        let name = swept.part.features()[swept.sketch].name().clone();
        swept
            .part
            .replace(swept.sketch, Feature::Sketch(SketchFeature::spatial(name, drawn)));
        swept
            .part
            .regenerate(swept.sketch)
            .unwrap_or_else(|f| panic!("dragged to {to:?}: {:?}", f.error));
        assert_eq!(names(&swept.part), before, "dragged to {to:?}");
    }
}

/// A spline from the origin along y whose second leg crosses its first one `over` above it.
fn looped(over: f64) -> Vec<Vec3> {
    vec![
        Vec3::ZERO,
        Vec3::new(0.0, 20.0, 0.0),
        Vec3::new(9.0, 32.0, 0.4 * over),
        Vec3::new(18.0, 22.0, 0.6 * over),
        Vec3::new(9.0, 12.0, 0.9 * over),
        Vec3::new(-14.0, 11.0, over),
    ]
}

#[test]
fn a_spline_that_brings_the_profile_back_to_itself_is_refused_by_its_name() {
    for over in [0.0, 1.5] {
        let mut swept = insert_sweep(&square(), &spline(&looped(over), Vec3::Y, 0), true);
        swept.part.regenerate(swept.sweep).expect_err("it crosses itself");
        let (at, error) = failure(&mut swept.part, swept.sweep);
        assert_eq!(at, swept.sweep);
        let FeatureError::Operation(failure) = error else {
            panic!("a failure of the sweep, got {error:?}");
        };
        assert_eq!(failure.error, OperationError::Sweep(SweepError::MeetsItself(0, 0)));
        assert_eq!(failure.objects, swept.path);
    }
    let mut clear = insert_sweep(&square(), &spline(&looped(4.0), Vec3::Y, 0), true);
    clear.part.regenerate(clear.sweep).expect("it passes over itself");
}

/// The edits of a line along y and the spline that goes on from it and crosses it.
fn line_and_loop() -> Vec<SketchEdit> {
    let points: Vec<Vec3> = looped(0.0)[1..].to_vec();
    let mut edits = spline(&points, Vec3::Y, 0);
    let start = edits.len();
    edits.push(SketchEdit::AddPoint { position: Vec3::ZERO });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(start),
            end: created(0),
        }),
        construction: false,
    });
    edits
}

#[test]
fn a_spline_that_crosses_the_line_before_it_is_united_with_it_and_a_sheet_is_refused_by_both() {
    let mut swept = insert_sweep(&square(), &line_and_loop(), true);
    swept.part.regenerate(swept.sweep).expect("the union of the two pieces");
    let warnings = swept.part.warnings(swept.sweep);
    assert!(
        matches!(warnings, [FeatureWarning::SweepSelfIntersecting { regions }] if regions.len() == 1),
        "{warnings:?}"
    );
    // The two pieces share about the cube where they cross.
    let found = AREA * swept.length - volumes(swept.part.current())[0];
    assert!((found - 8.0).abs() < 1.0, "{found} counted once");

    let mut sheet = insert_sweep(&square(), &line_and_loop(), false);
    sheet.part.regenerate(sheet.sweep).expect_err("sheets cannot be united");
    let (_, error) = failure(&mut sheet.part, sheet.sweep);
    let FeatureError::Operation(failure) = error else {
        panic!("a failure of the sweep, got {error:?}");
    };
    assert_eq!(failure.error, OperationError::Sweep(SweepError::MeetsItself(0, 1)));
    let mut named = failure.objects.clone();
    named.sort();
    let mut both = sheet.path.clone();
    both.sort();
    assert_eq!(named, both);
}
