//! Tests of the translation of old part files: small old parts written here, translated and measured.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_expression::{Number, Variable, VariableTable};
use pm_features::{
    Coordinate, EndCondition, ExtrudeExtent, FaceScope, Feature, FeatureParameter, FreeformFeatureReport,
    PlaneDefinition, ProjectionSense,
};
use pm_geometric_algorithms::NetSpace;
use pm_geometry::Continuity;
use pm_numerics::{Box3, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_sketch::EntityGeometry;
use serde_json::{Value, json};

use super::*;

mod fields;
mod keys;

/// A sink for old parts that cause no bug.
pub(crate) struct NoBugs;

impl BugSink for NoBugs {
    fn write(&self, _file: pm_features::BugFile) -> pm_errors::BugId {
        panic!("no bug in these parts")
    }
}

/// A translation as these tests judge it: the part, and how the feature of the kernel that ended it failed.
pub(crate) struct Translated {
    pub(crate) part: Part,
    pub(crate) result: Result<(), FeatureFailure>,
    pub(crate) notes: Vec<String>,
}

/// The volumes of the bodies of the last state of a translation, sorted.
pub(crate) fn volumes(translation: &Translated) -> Vec<f64> {
    let state = translation.part.current();
    let mut volumes: Vec<f64> = state
        .bodies()
        .iter()
        .map(|&b| {
            let measured = state.world().body(b).measure().expect("measurable");
            measured.mass.map_or(0.0, |mass| mass.volume)
        })
        .collect();
    volumes.sort_by(f64::total_cmp);
    volumes
}

/// Asserts the volumes of the bodies of the last state of a translation, sorted, to a millionth.
pub(crate) fn assert_volumes(translation: &Translated, expected: &[f64]) {
    let got = volumes(translation);
    assert_eq!(got.len(), expected.len(), "{got:?}");
    for (g, e) in got.iter().zip(expected) {
        assert!((g - e).abs() < 1e-6 * e, "{got:?} instead of {expected:?}");
    }
}

/// The old sketch `id` on the standard plane `plane`: the rectangle from (0, 0) to (20, 10), its lines `e1` to `e4`.
fn rectangle(id: &str, plane: Value, located: Value) -> Value {
    rectangle_between(id, plane, [0.0, 0.0], [20.0, 10.0], located)
}

/// The old sketch `id` on the standard plane `plane`: the rectangle from `low` to `high`, its corners `p1` to `p4`
/// counterclockwise from `low` and its lines `e1` to `e4` from `p1` on.
pub(crate) fn rectangle_between(id: &str, plane: Value, low: [f64; 2], high: [f64; 2], located: Value) -> Value {
    json!({
        "id": id, "type": "sketch", "plane": plane,
        "points": [
            {"id": "p1", "x": low[0], "y": low[1]}, {"id": "p2", "x": high[0], "y": low[1]},
            {"id": "p3", "x": high[0], "y": high[1]}, {"id": "p4", "x": low[0], "y": high[1]}
        ],
        "entities": [
            {"id": "e1", "type": "line", "p1": "p1", "p2": "p2"}, {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"},
            {"id": "e3", "type": "line", "p1": "p3", "p2": "p4"}, {"id": "e4", "type": "line", "p1": "p4", "p2": "p1"}
        ],
        "constraints": [],
        "located": located
    })
}

/// The old box: the rectangle on the old front plane (the x-y plane) extruded by 5 along +Z, the features `F1`, `F2`.
pub(crate) fn block() -> Vec<Value> {
    vec![
        rectangle("F1", json!({"kind": "std", "id": "front"}), Value::Null),
        json!({"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": 5, "sketch": "F1"}),
    ]
}

/// The located block of a feature that names the top of the box, `F2.C1`, by its middle.
pub(crate) fn top_located() -> Value {
    json!({"faces": {"F2.C1": [{"name": "F2.C1", "at": [10, 5, 5], "normal": [0, 0, 1]}]}})
}

/// Translates the old part of `features`, as [`translate_with`].
pub(crate) fn translate(features: Vec<Value>) -> Result<Translated, TranslationError> {
    translate_with(json!([]), features)
}

/// The located old part of `variables` and `features`, as the earlier code base writes it.
fn located_part(variables: Value, features: Vec<Value>) -> Value {
    json!({
        "format": document::FORMAT, "version": 1, "kind": "part",
        "located": {"version": document::LOCATED_VERSION},
        "variables": variables, "features": features
    })
}

/// Translates the old part of `variables` and `features` to its end: the reason where a feature is not translated,
/// else the part with the failure of the feature of the kernel that ended it.
pub(crate) fn translate_with(variables: Value, features: Vec<Value>) -> Result<Translated, TranslationError> {
    let translation = translate_part(&located_part(variables, features).to_string(), Arc::new(NoBugs))?;
    let result = match translation.end {
        End::Complete => Ok(()),
        End::Stopped(Stop {
            cause: Cause::Failed(failure),
            ..
        }) => Err(failure),
        End::Stopped(Stop {
            cause: Cause::NotTranslated(error),
            ..
        }) => return Err(error),
    };
    Ok(Translated {
        part: translation.part,
        result,
        notes: translation.notes,
    })
}

/// The drivers of the feature at `at` of a translation, by the texts of their expressions.
pub(crate) fn drivers(translation: &Translated, at: usize) -> Vec<(FeatureParameter, String)> {
    translation.part.features()[at]
        .drivers()
        .iter()
        .map(|(number, expression)| (*number, expression.text().to_string()))
        .collect()
}

/// The rows of the table of a translation, as (name, expression).
fn rows(translation: &Translated) -> Vec<(String, String)> {
    translation
        .part
        .variables()
        .rows()
        .iter()
        .map(|v| (v.name.clone(), v.expression.clone()))
        .collect()
}

/// The box of the bodies of the last state of a translation.
pub(crate) fn bounds(translation: &Translated) -> Box3 {
    let state = translation.part.current();
    let mut all = Box3::from_points([]);
    for &b in state.bodies() {
        for face in state.world().body(b).faces() {
            all = all.union(&face.space_box());
        }
    }
    all
}

/// The kinds of the features of a translation, by the token of their names.
pub(crate) fn kinds(translation: &Translated) -> Vec<String> {
    translation
        .part
        .features()
        .iter()
        .map(|f| f.name().to_text().split(' ').next().unwrap_or_default().to_string())
        .collect()
}

#[test]
fn an_old_rectangle_extruded_is_a_box_along_the_normal_of_its_old_sketch() {
    let front = translate(block()).expect("translated");
    assert!(front.result.is_ok());
    assert_volumes(&front, &[1000.0]);
    let b = bounds(&front);
    assert!(b.min.z.abs() < 1e-9 && (b.max.z - 5.0).abs() < 1e-9, "{b:?}");
    // The old top plane has the normal +Y, the base plane of the kernel in it (Front) −Y: the extrude still goes
    // along +Y, and the old y of the sketch, −Z, stays −Z.
    let mut features = block();
    features[0] = rectangle("F1", json!({"kind": "std", "id": "top"}), Value::Null);
    let top = translate(features).expect("translated");
    assert_volumes(&top, &[1000.0]);
    let b = bounds(&top);
    assert!(b.min.y.abs() < 1e-9 && (b.max.y - 5.0).abs() < 1e-9, "{b:?}");
    assert!((b.min.z + 10.0).abs() < 1e-9 && b.max.z.abs() < 1e-9, "{b:?}");
}

#[test]
fn a_cut_from_a_sketch_on_a_face_goes_into_the_material() {
    let mut features = block();
    let frame = json!({"origin": [0, 0, 5], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]});
    let mut located = top_located();
    located["frame"] = frame;
    features.push(rectangle("F3", json!({"kind": "face", "id": "F2.C1"}), located));
    features.push(json!({"id": "F4", "type": "extrude", "op": "cut", "end": "blind", "depth": 2, "sketch": "F3"}));
    let cut = translate(features).expect("translated");
    assert!(cut.result.is_ok());
    // The whole top is the profile: a cut of 2 leaves the block 3 high.
    assert_volumes(&cut, &[600.0]);
    let b = bounds(&cut);
    assert!((b.max.z - 3.0).abs() < 1e-9, "{b:?}");
}

#[test]
fn a_sketch_on_a_name_with_pieces_in_several_planes_lies_on_the_piece_in_the_plane_of_its_frame() {
    // The old name has two pieces, one where the top of the box is and one where its bottom is.
    let pieces = json!([
        {"name": "F2.C1~2", "at": [10, 5, 5], "normal": [0, 0, 1]},
        {"name": "F2.C1~1", "at": [10, 5, 0], "normal": [0, 0, -1]}
    ]);
    let on = |frame: Value| {
        let mut features = block();
        let located = json!({"faces": {"F2.C1": pieces.clone()}, "frame": frame});
        features.push(rectangle("F3", json!({"kind": "face", "id": "F2.C1"}), located));
        features.push(json!({"id": "F4", "type": "extrude", "op": "add", "end": "blind", "depth": 2, "sketch": "F3"}));
        translate(features)
    };
    // On the upper piece the boss stands on the top, on the lower one it hangs below the bottom.
    let top = on(json!({"origin": [0, 0, 5], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]})).expect("translated");
    assert!(top.result.is_ok(), "{:?}", top.result);
    assert!((bounds(&top).max.z - 7.0).abs() < 1e-9, "{:?}", bounds(&top));
    let bottom =
        on(json!({"origin": [0, 0, 0], "x": [-1, 0, 0], "y": [0, 1, 0], "z": [0, 0, -1]})).expect("translated");
    assert!(bottom.result.is_ok(), "{:?}", bottom.result);
    assert!((bounds(&bottom).min.z + 2.0).abs() < 1e-9, "{:?}", bounds(&bottom));
    // A frame in no plane of a piece finds no face, and a sketch on a face needs its frame.
    let beside = on(json!({"origin": [0, 0, 3], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}));
    assert!(
        matches!(beside.map(|_| ()), Err(TranslationError::Unresolved(what)) if what.contains("in the plane")),
        "no piece at that height"
    );
    let mut features = block();
    features.push(rectangle("F3", json!({"kind": "face", "id": "F2.C1"}), top_located()));
    assert!(matches!(
        translate(features).map(|_| ()),
        Err(TranslationError::Unresolved(what)) if what.contains("no frame")
    ));
}

#[test]
fn an_edge_is_the_nearest_with_as_many_faces_as_its_reference_names() {
    let translation = translate(block()).expect("translated");
    let state = translation.part.current();
    // The middle of the edge between the top and the side of e1.
    let at = Vec3::new(10.0, 0.0, 5.0);
    let edge = locate::edge_at(state, at, &[None, None]).expect("an edge");
    let (_, d) = pm_face_algorithms::FaceAlgorithmsEdgeRef::project(state.world().edge(edge), at);
    assert!(d < 1e-9);
    // A block has no edge of one face, and no edge reaches a point far off.
    assert!(matches!(
        locate::edge_at(state, at, &[None]),
        Err(TranslationError::Unresolved(_))
    ));
    let far = Vec3::new(10.0, 0.0, 6.0);
    assert!(matches!(
        locate::edge_at(state, far, &[None, None]),
        Err(TranslationError::Unresolved(_))
    ));
    // A face by a point inside it.
    let face = locate::face_at(state, Vec3::new(10.0, 5.0, 5.0), &[]).expect("the top");
    assert!(state.world().face(face).edges().all(|e| e.middle().z > 5.0 - 1e-9));
}

#[test]
fn a_fillet_rounds_the_edge_at_its_point() {
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "fillet", "radius": 1,
        "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok());
    let Feature::Fillet(fillet) = &translation.part.features()[2] else {
        panic!("a fillet");
    };
    assert_eq!(fillet.sets()[0].targets.len(), 1);
    // The block less the corner of 1 × 1 less a quarter of the disc of radius 1, along the edge of 20.
    let removed = (1.0 - std::f64::consts::FRAC_PI_4) * 20.0;
    assert_volumes(&translation, &[1000.0 - removed]);
}

#[test]
fn a_chamfer_of_three_edges_at_a_corner_keeps_the_mitre_of_the_old_one() {
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "chamfer", "distance": 1,
        "edges": [
            {"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]},
            {"faces": ["F2.C1", "F2.S.e2"], "at": [20, 5, 5]},
            {"faces": ["F2.S.e1", "F2.S.e2"], "at": [20, 0, 2.5]}
        ]
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok());
    let Feature::Chamfer(chamfer) = &translation.part.features()[2] else {
        panic!("a chamfer");
    };
    assert_eq!(chamfer.corner(), pm_features::ChamferCorner::Mitre);
    // The earlier kernel builds 983.25: each edge loses the triangle of 1 × 1 over its length less the corner box of
    // side 1, 19 + 9 + 4 halves, and of the box the mitre leaves the solid a + b ≥ 1, b + c ≥ 1, a + c ≥ 1, a quarter.
    assert_volumes(&translation, &[1000.0 - (19.0 + 9.0 + 4.0) / 2.0 - 0.75]);
}

#[test]
fn an_equal_chamfer_at_a_slanted_edge_cuts_its_distance_along_both_faces() {
    // The trapezoid (0, 0), (20, 0), (15, 10), (0, 10) extruded by 5; its side edge at (20, 0) opens by the angle a of
    // the sketch there, cos a = 1/√5, sin a = 2/√5. Lengths of 2 along both faces cut the triangle 2 · 2 · sin a / 2
    // over the height 5: the 866.0557 of the earlier kernel. Equal offsets of 2 would put the contacts 2 · cot(a/2)
    // from the edge, 3.24, and cut 2.6 times as much.
    let features = vec![
        json!({
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
            "points": [
                {"id": "p1", "x": 0, "y": 0}, {"id": "p2", "x": 20, "y": 0},
                {"id": "p3", "x": 15, "y": 10}, {"id": "p4", "x": 0, "y": 10}
            ],
            "entities": [
                {"id": "e1", "type": "line", "p1": "p1", "p2": "p2"}, {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"},
                {"id": "e3", "type": "line", "p1": "p3", "p2": "p4"}, {"id": "e4", "type": "line", "p1": "p4", "p2": "p1"}
            ],
            "constraints": []
        }),
        json!({"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": 5, "sketch": "F1"}),
        json!({
            "id": "F3", "type": "chamfer", "distance": 2,
            "edges": [{"faces": ["F2.S.e1", "F2.S.e2"], "at": [20, 0, 2.5]}]
        }),
    ];
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok());
    let Feature::Chamfer(chamfer) = &translation.part.features()[2] else {
        panic!("a chamfer");
    };
    assert_eq!(
        chamfer.sets()[0].measure,
        pm_features::ChamferMeasure::TwoOffsets {
            first: 2.0,
            second: 2.0,
            flip: false
        }
    );
    let sin_a = 2.0 / pm_numerics::sqrt(5.0);
    assert_volumes(&translation, &[175.0 * 5.0 - 2.0 * 2.0 * sin_a / 2.0 * 5.0]);
}

/// The control values of the one set of the fillet of `translation`, the third feature, with the points of their
/// vertices in the state before it.
fn variable_controls(translation: &Translated) -> Vec<(Vec3, Option<f64>, Option<f64>)> {
    let Feature::Fillet(fillet) = &translation.part.features()[2] else {
        panic!("a fillet");
    };
    let state = translation.part.state_before(2).expect("the state before the fillet");
    let world = state.world();
    fillet.sets()[0]
        .controls
        .iter()
        .map(|c| {
            let pm_features::ControlPlace::Vertex(v) = &c.place else {
                panic!("a control at a vertex");
            };
            let vertex = world
                .vertices()
                .iter()
                .find(|(_, x)| x.name() == Some(v.name()))
                .map(|(id, _)| world.vertex(id).point());
            (vertex.expect("the vertex of the control"), c.size, c.rho)
        })
        .collect()
}

#[test]
fn a_variable_fillet_puts_its_first_radius_at_the_vertex_nearer_the_pick() {
    // The edge between the top and the side of e1 runs from (0, 0, 5) to (20, 0, 5); picked near its end at x = 20.
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "fillet", "filletType": "variable", "radii": [1, 2], "radius": 7,
        "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [18, 0, 5]}]
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let controls = variable_controls(&translation);
    assert_eq!(controls.len(), 2);
    assert!(controls[0].0.coincides(Vec3::new(20.0, 0.0, 5.0), 1e-9), "{controls:?}");
    assert_eq!((controls[0].1, controls[1].1), (Some(1.0), Some(2.0)));
    assert!(controls[1].0.coincides(Vec3::new(0.0, 0.0, 5.0), 1e-9), "{controls:?}");
    // The sections across the straight edge between two planes: (1 − π/4)·r², integrated over the linear course.
    let removed = (1.0 - std::f64::consts::FRAC_PI_4) * 20.0 * (1.0 + 2.0 + 4.0) / 3.0;
    assert_volumes(&translation, &[1000.0 - removed]);
    // The set's radius is the first value; the old constant radius is not read.
    let Feature::Fillet(fillet) = &translation.part.features()[2] else {
        panic!("a fillet");
    };
    assert_eq!(fillet.sets()[0].size, 1.0);
    assert!(fillet.propagate());
}

#[test]
fn a_chord_fillet_rounds_with_the_chord_width_the_file_gives_as_its_radius() {
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "fillet", "radius": 2, "profile": "chord",
        "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let Feature::Fillet(fillet) = &translation.part.features()[2] else {
        panic!("a fillet");
    };
    assert_eq!(
        (fillet.size_kind(), fillet.sets()[0].size),
        (pm_features::SizeKind::ChordWidth, 2.0)
    );
    // At the right angle the chord width 2 is the circle of radius √2: (1 − π/4) · 2 across, along 20.
    assert_volumes(
        &translation,
        &[1000.0 - (1.0 - std::f64::consts::FRAC_PI_4) * 2.0 * 20.0],
    );
}

/// The area of the cross section that a curvature-continuous round with springs at `spring` from the corner of a right
/// angle between planes cuts off, of the section with the shape `shape` and the layout of the geometry, by the shoelace
/// formula over the corner, the springs and points of the section between them.
fn curvature_cut_area(spring: f64, shape: f64) -> f64 {
    const SAMPLES: usize = 2000;
    let arc = pm_geometry::CurvatureArc::layout(
        Vec3::new(spring, spring, 0.0),
        [Vec3::new(spring, 0.0, 0.0), Vec3::new(0.0, spring, 0.0)],
        [pm_geometry::SpringJet {
            curvature: 0.0,
            rate: 0.0,
        }; 2],
        shape,
        false,
    )
    .expect("a layout between two planes at a right angle");
    let (a, b) = arc.contact_places();
    let mut outline = vec![Vec3::ZERO];
    outline.extend((0..=SAMPLES).map(|i| arc.point(a + (b - a) * i as f64 / SAMPLES as f64)));
    let twice: f64 = outline
        .iter()
        .zip(outline.iter().cycle().skip(1))
        .map(|(p, q)| p.x * q.y - q.x * p.y)
        .sum();
    twice.abs() / 2.0
}

#[test]
fn a_curvature_fillet_rounds_with_the_spring_ball_of_its_radius_and_reads_its_shape_and_g3() {
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "fillet", "radius": 1, "profile": "curvature",
        "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let Feature::Fillet(fillet) = &translation.part.features()[2] else {
        panic!("a fillet");
    };
    // Without a shape and g3 the old defaults: half of the turn in the transitions, G2.
    assert_eq!(
        fillet.cross_section(),
        pm_features::FilletCrossSection::Curvature { shape: 0.5, g3: false }
    );
    // The springs lie q(0.5) = 1.416 from the edge on both planes at the right angle; the section between them is cut
    // off along the 20 of the edge.
    let spring = pm_geometry::curvature_spring_ratio(0.5);
    assert_volumes(&translation, &[1000.0 - curvature_cut_area(spring, 0.5) * 20.0]);

    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "fillet", "radius": 1, "profile": "curvature", "shape": 0.3, "g3": true,
        "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let Feature::Fillet(fillet) = &translation.part.features()[2] else {
        panic!("a fillet");
    };
    assert_eq!(
        fillet.cross_section(),
        pm_features::FilletCrossSection::Curvature { shape: 0.3, g3: true }
    );
}

#[test]
fn a_variable_fillet_takes_the_ends_of_the_old_law_where_the_file_locates_them() {
    // Picked near x = 20, but the located law starts at x = 0: the law decides.
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "fillet", "filletType": "variable", "radii": [1, 2], "profile": "conic", "rho": 0.4,
        "rhos": [0.3, 0.6],
        "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [18, 0, 5]}],
        "located": {"law": {"start": [0, 0, 5], "end": [20, 0, 5]}}
    }));
    let translation = translate(features).expect("translated");
    let controls = variable_controls(&translation);
    assert!(controls[0].0.coincides(Vec3::new(0.0, 0.0, 5.0), 1e-9), "{controls:?}");
    assert_eq!(
        controls.iter().map(|c| (c.1, c.2)).collect::<Vec<_>>(),
        [(Some(1.0), Some(0.3)), (Some(2.0), Some(0.6))]
    );
}

#[test]
fn a_variable_fillet_refuses_what_it_cannot_read() {
    let fillet = |extra: Value| {
        let mut f = json!({
            "id": "F3", "type": "fillet", "filletType": "variable", "radii": [1, 2],
            "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [18, 0, 5]}]
        });
        for (k, v) in extra.as_object().expect("an object") {
            f[k] = v.clone();
        }
        let mut features = block();
        features.push(f);
        translate(features).map(|t| t.result.is_ok())
    };
    // The radii are two numbers.
    assert!(matches!(
        fillet(json!({"radii": [1]})),
        Err(TranslationError::Malformed(_))
    ));
    assert!(matches!(
        fillet(json!({"radii": [1, 2, 3]})),
        Err(TranslationError::Malformed(_))
    ));
    // One edge.
    let two = json!({"edges": [
        {"faces": ["F2.C1", "F2.S.e1"], "at": [18, 0, 5]},
        {"faces": ["F2.C1", "F2.S.e2"], "at": [20, 5, 5]}
    ]});
    assert!(matches!(fillet(two), Err(TranslationError::Unsupported(_))));
    // A pick in the middle is as near to both ends.
    let middle = json!({"edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]});
    assert!(matches!(fillet(middle), Err(TranslationError::Unresolved(_))));
    // An end of the old law at no vertex of the edge.
    let lost = json!({"located": {"law": {"start": [5, 0, 5], "end": [20, 0, 5]}}});
    assert!(matches!(fillet(lost), Err(TranslationError::Unresolved(_))));
}

#[test]
fn a_fillet_propagates_unless_the_file_says_it_does_not() {
    let fillet = |propagate: Value| {
        let mut features = block();
        let mut f = json!({
            "id": "F3", "type": "fillet", "radius": 1,
            "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]
        });
        if !propagate.is_null() {
            f["propagate"] = propagate;
        }
        features.push(f);
        let translation = translate(features).expect("translated");
        let Feature::Fillet(fillet) = &translation.part.features()[2] else {
            panic!("a fillet");
        };
        fillet.propagate()
    };
    assert!(fillet(Value::Null));
    assert!(fillet(json!(true)));
    assert!(!fillet(json!(false)));
}

#[test]
fn a_delete_face_with_fill_fills_the_hole_and_knits_the_solid_again() {
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "deleteFace", "faces": ["F2.C1"], "mode": "fill", "continuity": "G0", "edges": [],
        "fairing": "meowNURBS",
        "located": top_located()
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(
        kinds(&translation),
        ["Sketch", "Extrude", "DeleteFace", "MeowNurbs", "Knit"]
    );
    assert_volumes(&translation, &[1000.0]);
}

#[test]
fn a_fill_merged_with_the_sheet_of_its_edges_closes_it_to_a_solid() {
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "deleteFace", "faces": ["F2.C1"], "mode": "delete", "located": top_located()
    }));
    let rim = [[10, 0, 5], [20, 5, 5], [10, 10, 5], [0, 5, 5]];
    let edges: Vec<Value> = rim.iter().map(|at| json!({"faces": ["F2.S.e1"], "at": at})).collect();
    features.push(json!({
        "id": "F4", "type": "fill", "edges": edges, "merge": true, "continuity": "G0", "fairing": "meowNURBS"
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(
        kinds(&translation),
        ["Sketch", "Extrude", "DeleteFace", "MeowNurbs", "Knit"]
    );
    let Feature::Knit(knit) = &translation.part.features()[4] else {
        panic!("a knit");
    };
    assert_eq!(knit.result(), pm_features::KnitResult::Solid);
    assert_volumes(&translation, &[1000.0]);
}

#[test]
fn an_old_drafted_extrude_through_all_ends_where_the_old_one_did() {
    // A cut through all of the box 20 × 10 × 5 from a sketch on its bottom, the old front plane, up into it (`flip`),
    // drafted by 10°: the old extrusion ended a drafted side 1 mm beyond the far side of the solid, a blind end of 6
    // here. Without a draft through all stays through all.
    let cut = |draft: f64| {
        let mut features = block();
        features.push(rectangle_between(
            "F3",
            json!({"kind": "std", "id": "front"}),
            [5.0, 2.0],
            [15.0, 8.0],
            Value::Null,
        ));
        features.push(json!({
            "id": "F4", "type": "extrude", "op": "cut", "end": "through", "sketch": "F3", "draft": draft, "flip": true
        }));
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{draft}: {:?}", translation.result);
        let Feature::Extrude(extrude) = &translation.part.features()[3] else {
            panic!("an extrude");
        };
        extrude.extent().clone()
    };
    assert_eq!(cut(10.0), ExtrudeExtent::OneSide(EndCondition::Blind(6.0)));
    assert_eq!(cut(0.0), ExtrudeExtent::OneSide(EndCondition::ThroughAll));
}

#[test]
fn the_old_continuity_auto_is_that_of_the_context() {
    // A fill whose continuity is auto, written by files from before the continuity was chosen: G0 for the feature, and
    // for an edge that names auto the feature's own; the old regeneration read it so.
    let rim = [[10, 0, 5], [20, 5, 5], [10, 10, 5], [0, 5, 5]];
    for (feature, edge, expected) in [
        ("auto", None, Continuity::G0),
        ("G1", Some("auto"), Continuity::G1),
        ("auto", Some("auto"), Continuity::G0),
    ] {
        let mut features = block();
        features.push(json!({
            "id": "F3", "type": "deleteFace", "faces": ["F2.C1"], "mode": "delete", "located": top_located()
        }));
        let edges: Vec<Value> = rim
            .iter()
            .map(|at| match edge {
                Some(c) => json!({"faces": ["F2.S.e1"], "at": at, "continuity": c}),
                None => json!({"faces": ["F2.S.e1"], "at": at}),
            })
            .collect();
        features.push(json!({
            "id": "F4", "type": "fill", "edges": edges, "merge": false, "continuity": feature, "fairing": "meowNURBS"
        }));
        let translation = translate(features).expect("translated");
        let Feature::MeowNurbs(fill) = &translation.part.features()[3] else {
            panic!("a fill");
        };
        assert!(
            fill.boundary().iter().all(|b| b.continuity == expected),
            "{feature} {edge:?}"
        );
    }
    // Any other name the kernel does not know stays unsupported.
    let mut features = block();
    features.push(json!({"id": "F3", "type": "fill", "edges": [], "continuity": "smooth", "fairing": "meowNURBS"}));
    assert!(matches!(
        translate(features).err(),
        Some(TranslationError::Unsupported(_))
    ));
}

#[test]
fn a_moved_face_takes_the_magnitude_of_the_old_distance_and_the_side_of_its_sign_and_flip() {
    // The top of the box 20 × 10 × 5 moved by 2: out of the material for a positive distance without flip and for a
    // negative one with flip (1400), into it otherwise (600).
    for (distance, flip, into, volume) in [
        (2.0, false, false, 1400.0),
        (-2.0, false, true, 600.0),
        (2.0, true, true, 600.0),
        (-2.0, true, false, 1400.0),
    ] {
        let mut features = block();
        features.push(json!({
            "id": "F3", "type": "moveFace", "faces": ["F2.C1"], "distance": distance, "flip": flip,
            "located": top_located()
        }));
        let translation = translate(features).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{distance} {flip}: {:?}",
            translation.result
        );
        let Feature::MoveFace(moved) = &translation.part.features()[2] else {
            panic!("a move face");
        };
        assert_eq!((moved.distance(), moved.flip()), (2.0, into), "{distance} {flip}");
        assert_volumes(&translation, &[volume]);
    }
}

#[test]
fn a_moved_face_of_no_distance_moves_nothing_and_one_without_faces_is_not_translated() {
    // The old application failed a distance of 0 and left the solid as it was; here the feature moves nothing.
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "moveFace", "faces": ["F2.C1"], "distance": 0, "located": top_located()
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let Feature::MoveFace(moved) = &translation.part.features()[2] else {
        panic!("a move face");
    };
    assert_eq!((moved.distance(), moved.flip()), (0.0, false));
    assert_volumes(&translation, &[1000.0]);
    let mut features = block();
    features.push(json!({"id": "F3", "type": "moveFace", "faces": [], "distance": 2}));
    assert!(matches!(translate(features), Err(TranslationError::Unresolved(_))));
}

/// The located block of a feature that names the sides of the box, `F2.S.e1` to `F2.S.e4`, by their middles, each
/// `inset` into the material, its bottom `F2.C0` and its top `F2.C1`.
fn sides_located(inset: f64) -> Value {
    let side = |at: [f64; 3], normal: [f64; 3]| json!([{"at": at, "normal": normal}]);
    json!({"faces": {
        "F2.S.e1": side([10.0, inset, 2.5], [0.0, -1.0, 0.0]),
        "F2.S.e2": side([20.0 - inset, 5.0, 2.5], [1.0, 0.0, 0.0]),
        "F2.S.e3": side([10.0, 10.0 - inset, 2.5], [0.0, 1.0, 0.0]),
        "F2.S.e4": side([inset, 5.0, 2.5], [-1.0, 0.0, 0.0]),
        "F2.C0": side([10.0, 5.0, 0.0], [0.0, 0.0, -1.0]),
        "F2.C1": side([10.0, 5.0, 5.0], [0.0, 0.0, 1.0]),
    }})
}

/// The old draft `id` of `faces` by `angle` degrees about the old plane `neutral`.
fn old_draft(id: &str, neutral: Value, faces: &[&str], angle: Value, flip: bool, located: Value) -> Value {
    json!({
        "id": id, "type": "draft", "neutral": neutral, "faces": faces, "angle": angle, "flip": flip,
        "located": located
    })
}

/// The four sides of the box.
const SIDES: [&str; 4] = ["F2.S.e1", "F2.S.e2", "F2.S.e3", "F2.S.e4"];

/// The volume of the box 20 × 10 × 5 whose four sides lean by `angle` (rad) towards +Z from its bottom: narrowing
/// upward for a positive angle, widening for a negative one.
fn leaning_box(angle: f64) -> f64 {
    let (a, b, h, t) = (20.0, 10.0, 5.0, pm_numerics::tan(angle));
    a * b * h - (a + b) * h * h * t + 4.0 / 3.0 * h * h * h * t * t
}

/// The Drafts of a translation, in their order.
fn drafts(translation: &Translated) -> Vec<&pm_features::DraftFeature> {
    translation
        .part
        .features()
        .iter()
        .filter_map(|f| match f {
            Feature::Draft(draft) => Some(draft),
            _ => None,
        })
        .collect()
}

#[test]
fn an_old_draft_of_upright_sides_is_one_draft_by_its_angle_about_the_same_pull() {
    let five = 5f64.to_radians();
    // About the bottom face or the old front plane the pull is +Z: the box narrows upward. About the top face it is
    // −Z, so the box narrows downward and has the same volume, and the other way with `flip`.
    for (neutral, flip, volume) in [
        (json!({"kind": "face", "id": "F2.C0"}), false, leaning_box(five)),
        (json!({"kind": "std", "id": "front"}), false, leaning_box(five)),
        (json!({"kind": "face", "id": "F2.C1"}), false, leaning_box(five)),
        (json!({"kind": "face", "id": "F2.C1"}), true, leaning_box(-five)),
    ] {
        let mut features = block();
        features.push(old_draft(
            "F3",
            neutral.clone(),
            &SIDES,
            json!(5),
            flip,
            sides_located(0.0),
        ));
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{neutral} {flip}: {:?}", translation.result);
        let drafts = drafts(&translation);
        assert_eq!(drafts.len(), 1);
        assert_eq!(
            (
                drafts[0].angle(),
                drafts[0].flip(),
                drafts[0].propagate(),
                drafts[0].faces().len()
            ),
            (five, flip, false, 4)
        );
        assert_volumes(&translation, &[volume]);
    }
}

#[test]
fn an_old_draft_about_the_old_top_plane_keeps_its_pull_with_the_flip_reversed() {
    // The old top plane has the normal +Y, the kernel's Front −Y: the pull stays +Y, and the sides across X narrow
    // away from the plane y = 0.
    let mut features = block();
    let top = json!({"kind": "std", "id": "top"});
    features.push(old_draft(
        "F3",
        top,
        &["F2.S.e2", "F2.S.e4"],
        json!(5),
        false,
        sides_located(0.0),
    ));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert!(drafts(&translation)[0].flip());
    assert_volumes(
        &translation,
        &[5.0 * (200.0 - 100.0 * pm_numerics::tan(5f64.to_radians()))],
    );
}

#[test]
fn an_old_angle_relative_to_a_leaning_face_becomes_the_absolute_angle_with_the_side_of_its_sign() {
    // The sides of an extrude drafted 10° inward lean 10° towards the pull: a draft of 5° leaves them at 15°, one of
    // −20° at −10°, which the kernel writes as 10° with the pull reversed.
    let inset = 2.5 * pm_numerics::tan(10f64.to_radians());
    for (old, angle, flip, volume) in [(5, 15.0, false, 15.0), (-20, 10.0, true, -10.0)] {
        let mut features = block();
        features[1]["draft"] = json!(10);
        let bottom = json!({"kind": "face", "id": "F2.C0"});
        features.push(old_draft("F3", bottom, &SIDES, json!(old), false, sides_located(inset)));
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{old}: {:?}", translation.result);
        let drafts = drafts(&translation);
        assert_eq!(drafts.len(), 1);
        let draft = drafts[0];
        assert!(
            (draft.angle() - f64::to_radians(angle)).abs() < 1e-12,
            "{}",
            draft.angle()
        );
        assert_eq!((draft.flip(), draft.propagate(), draft.faces().len()), (flip, false, 4));
        assert_volumes(&translation, &[leaning_box(f64::to_radians(volume))]);
    }
}

#[test]
fn faces_an_old_draft_leaves_at_different_angles_are_one_draft_per_angle_in_their_order() {
    // The side e1 drafted 10°, then e1 and e2 by 5° more: e1 at 15°, e2 at 5°.
    let mut features = block();
    let bottom = json!({"kind": "face", "id": "F2.C0"});
    features.push(old_draft(
        "F3",
        bottom.clone(),
        &["F2.S.e1"],
        json!(10),
        false,
        sides_located(0.0),
    ));
    let inset = 2.5 * pm_numerics::tan(10f64.to_radians());
    let mut located = sides_located(0.0);
    located["faces"]["F2.S.e1"] = sides_located(inset)["faces"]["F2.S.e1"].clone();
    features.push(old_draft(
        "F4",
        bottom,
        &["F2.S.e1", "F2.S.e2"],
        json!(5),
        false,
        located,
    ));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(kinds(&translation), ["Sketch", "Extrude", "Draft", "Draft", "Draft"]);
    let drafts = drafts(&translation);
    let angles: Vec<f64> = drafts[1..].iter().map(|d| d.angle().to_degrees()).collect();
    assert!(
        (angles[0] - 15.0).abs() < 1e-9 && (angles[1] - 5.0).abs() < 1e-9,
        "{angles:?}"
    );
    let (t5, t15) = (
        pm_numerics::tan(5f64.to_radians()),
        pm_numerics::tan(15f64.to_radians()),
    );
    // The width 20 − z tan 5° times the depth 10 − z tan 15°, from z = 0 to 5.
    let volume = 1000.0 - 125.0 * t5 - 250.0 * t15 + 125.0 / 3.0 * t5 * t15;
    assert_volumes(&translation, &[volume]);
}

#[test]
fn an_old_draft_of_upright_faces_keeps_its_propagation_and_builds_what_the_faces_listed_build() {
    // The vertical edge between e1 and e2 rounded by 1; e1 drafted 3° along tangent reaches the round and e2, all
    // upright.
    let round = json!([{"at": [19.0 + std::f64::consts::FRAC_1_SQRT_2, 1.0 - std::f64::consts::FRAC_1_SQRT_2, 2.5]}]);
    let drafted = |faces: &[&str], propagate: bool| {
        let mut features = block();
        features.push(json!({
            "id": "F3", "type": "fillet", "radius": 1,
            "edges": [{"faces": ["F2.S.e1", "F2.S.e2"], "at": [20, 0, 2.5]}]
        }));
        let mut located = sides_located(0.0);
        located["faces"]["F3.R"] = round.clone();
        let bottom = json!({"kind": "face", "id": "F2.C0"});
        let mut draft = old_draft("F4", bottom, faces, json!(3), false, located);
        draft["propagate"] = json!(propagate);
        features.push(draft);
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{faces:?}: {:?}", translation.result);
        translation
    };
    let along = drafted(&["F2.S.e1"], true);
    let draft = drafts(&along)[0];
    assert_eq!((draft.propagate(), draft.faces().len()), (true, 1));
    let listed = drafted(&["F2.S.e1", "F3.R", "F2.S.e2"], false);
    assert_eq!(drafts(&listed)[0].faces().len(), 3);
    assert_volumes(&along, &volumes(&listed));
}

#[test]
fn an_old_draft_the_kernel_cannot_write_is_not_translated_and_a_refused_angle_fails_as_it_failed_there() {
    let bottom = json!({"kind": "face", "id": "F2.C0"});
    let with = |neutral: Option<&Value>, faces: &[&str], angle: Value| {
        let mut features = block();
        features[1]["draft"] = json!(10);
        let inset = 2.5 * pm_numerics::tan(10f64.to_radians());
        let mut draft = old_draft("F3", bottom.clone(), faces, angle, false, sides_located(inset));
        match neutral {
            Some(neutral) => draft["neutral"] = neutral.clone(),
            None => draft["neutral"] = Value::Null,
        }
        features.push(draft);
        translate(features)
    };
    assert!(matches!(
        with(None, &SIDES, json!(5)),
        Err(TranslationError::Unresolved(_))
    ));
    assert!(matches!(
        with(Some(&bottom), &[], json!(5)),
        Err(TranslationError::Unresolved(_))
    ));
    assert!(matches!(
        with(Some(&bottom), &SIDES, json!("a + 2")),
        Err(TranslationError::Unsupported(_))
    ));
    // −10° on sides that lean 10° makes them upright, which no Draft gives.
    assert!(matches!(
        with(Some(&bottom), &SIDES, json!(-10)),
        Err(TranslationError::Unsupported(_))
    ));
    let refused = with(Some(&bottom), &SIDES, json!(0)).expect("translated");
    assert!(
        matches!(
            &refused.result,
            Err(failure) if matches!(
                failure.error,
                pm_features::FeatureError::Parameter(pm_features::ParameterError::DraftAngleOutOfRange { .. })
            )
        ),
        "{:?}",
        refused.result
    );
}

#[test]
fn the_angle_of_an_old_draft_follows_its_expression_where_the_faces_stand_upright_and_is_unsupported_where_they_lean() {
    let five = 5f64.to_radians();
    let drafted = |lean: i32, angle: &str| {
        let mut features = block();
        features[1]["draft"] = json!(lean);
        let inset = 2.5 * pm_numerics::tan(f64::from(lean).to_radians());
        let bottom = json!({"kind": "face", "id": "F2.C0"});
        features.push(old_draft(
            "F3",
            bottom,
            &SIDES,
            json!(angle),
            false,
            sides_located(inset),
        ));
        translate_with(json!([{"name": "a", "expr": "5"}]), features)
    };
    // Upright sides: the Draft takes the old angle, negated with the pull reversed where it is negative.
    for (angle, flip, driver, volume) in [
        ("=a", false, "a", leaning_box(five)),
        ("=-a", true, "-(-a)", leaning_box(-five)),
    ] {
        let translation = drafted(0, angle).expect("translated");
        assert!(translation.result.is_ok(), "{angle}: {:?}", translation.result);
        let drafts = drafts(&translation);
        assert_eq!(drafts.len(), 1);
        assert!((drafts[0].angle() - five).abs() < 1e-12, "{}", drafts[0].angle());
        assert_eq!(drafts[0].flip(), flip);
        assert_eq!(
            drivers(&translation, 2),
            [(FeatureParameter::Draft, driver.to_string())]
        );
        assert_volumes(&translation, &[volume]);
    }
    // Sides that lean 10° are drafted to 15°: the old angle plus a measured lean, which no expression of it gives.
    assert!(matches!(drafted(10, "=a"), Err(TranslationError::Unsupported(_))));
    // An expression that names no variable leaves its value only, which is translated as a number is.
    let translation = drafted(10, "=5").expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert!(drivers(&translation, 2).is_empty());
    assert!((drafts(&translation)[0].angle() - 15f64.to_radians()).abs() < 1e-12);
}

#[test]
fn a_drafted_angle_is_written_reduced_by_half_turns_with_the_pull_reversed_for_a_negative_one() {
    let degrees = |angle: f64| angle.to_radians();
    let written = |gamma: f64| solids::drafted_angle(degrees(gamma), 10.0).map(|(a, r)| (a.to_degrees(), r));
    let near = |got: Option<(f64, bool)>, angle: f64, reversed: bool| {
        got.is_some_and(|(a, r)| (a - angle).abs() < 1e-9 && r == reversed)
    };
    assert!(near(written(30.0), 30.0, false));
    assert!(near(written(-30.0), 30.0, true));
    // Beyond a right angle the line of the face is that of the angle less a half turn.
    assert!(near(written(100.0), 80.0, true));
    assert!(near(written(-100.0), 80.0, false));
    for gamma in [0.0, 90.0, -90.0, 1e-9, 90.0 - 1e-9] {
        assert_eq!(written(gamma), None, "{gamma}");
    }
}

#[test]
fn a_face_without_a_located_point_fails_the_translation() {
    let mut features = block();
    features.push(json!({"id": "F3", "type": "deleteFace", "faces": ["F2.C1"], "mode": "delete"}));
    assert!(matches!(translate(features), Err(TranslationError::Unresolved(_))));
}

/// The old box cut through from x = 5 to 8 into two pieces, x from 0 to 5 (250 mm³) and from 8 to 20 (600 mm³), whose
/// tops are the pieces `F2.C1~1` and `F2.C1~2`, then a Delete Body of `bodies` whose block locates the top of the box
/// at `tops`, as the earlier code base wrote it.
fn cut_block_deleted(bodies: Value, tops: Value) -> Vec<Value> {
    let mut features = block();
    let mut located = top_located();
    located["frame"] = json!({"origin": [0, 0, 5], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]});
    let face = json!({"kind": "face", "id": "F2.C1"});
    features.push(rectangle_between("F3", face, [5.0, -1.0], [8.0, 11.0], located));
    features.push(json!({"id": "F4", "type": "extrude", "op": "cut", "end": "through", "sketch": "F3"}));
    features.push(json!({
        "id": "F5", "type": "deleteBody", "mode": "delete", "bodies": bodies, "located": {"faces": {"F2.C1": tops}}
    }));
    features
}

#[test]
fn a_body_named_by_a_face_alone_is_that_of_the_first_face_of_the_name() {
    let left = json!({"name": "F2.C1~1", "at": [2.5, 5, 5], "normal": [0, 0, 1]});
    let right = json!({"name": "F2.C1~2", "at": [14, 5, 5], "normal": [0, 0, 1]});
    let by_name = json!([{"face": "F2.C1"}]);
    let first_left = translate(cut_block_deleted(by_name.clone(), json!([left, right]))).expect("translated");
    assert!(first_left.result.is_ok(), "{:?}", first_left.result);
    assert_volumes(&first_left, &[600.0]);
    let first_right = translate(cut_block_deleted(by_name.clone(), json!([right, left]))).expect("translated");
    assert_volumes(&first_right, &[250.0]);
    // A point names the body of the face at it, whatever the order of the block.
    let at_right = json!([{"face": "F2.C1", "at": [14, 5, 5]}]);
    assert_volumes(
        &translate(cut_block_deleted(at_right, json!([left, right]))).expect("translated"),
        &[250.0],
    );
    // A name no face of the old part has names no body, and a reference names a face or a key.
    assert!(matches!(
        translate(cut_block_deleted(by_name, json!([]))),
        Err(TranslationError::Unresolved(_))
    ));
    assert!(matches!(
        translate(cut_block_deleted(json!([{}]), json!([left]))),
        Err(TranslationError::Malformed(_))
    ));
}

/// An old 3D sketch `F1`: a line from the origin up z to p2, the minor arc about p2 from p2 + 5 x to p2 + 5 y, and a
/// cubic by five control points from p2 + 5 y on, its legs lines marked `leg`, and a point entity.
fn sketch3d() -> Value {
    json!({
        "id": "F1", "type": "sketch3d",
        "points": [
            {"id": "O", "x": 0, "y": 0, "z": 0, "fixed": true}, {"id": "p1", "x": 0, "y": 0, "z": 0},
            {"id": "p2", "x": 0, "y": 0, "z": 10}, {"id": "p3", "x": 5, "y": 0, "z": 10},
            {"id": "p4", "x": 0, "y": 5, "z": 10}, {"id": "p5", "x": 0, "y": 10, "z": 12},
            {"id": "p6", "x": 4, "y": 14, "z": 15}, {"id": "p7", "x": 8, "y": 14, "z": 12},
            {"id": "p8", "x": 12, "y": 10, "z": 10}, {"id": "p9", "x": 3, "y": 3, "z": 3}
        ],
        "entities": [
            {"id": "e1", "type": "line", "p1": "p1", "p2": "p2"},
            {"id": "e2", "type": "arc", "c": "p2", "p1": "p3", "p2": "p4"},
            {"id": "e3", "type": "cvspline", "pts": ["p4", "p5", "p6", "p7", "p8"], "degree": 3,
             "knots": [0, 0, 0, 0, 2, 4, 4, 4, 4]},
            {"id": "e4", "type": "line", "p1": "p4", "p2": "p5", "construction": true, "leg": "e3"},
            {"id": "e5", "type": "line", "p1": "p5", "p2": "p6", "construction": true, "leg": "e3"},
            {"id": "e6", "type": "line", "p1": "p6", "p2": "p7", "construction": true, "leg": "e3"},
            {"id": "e7", "type": "line", "p1": "p7", "p2": "p8", "construction": true, "leg": "e3"},
            {"id": "e8", "type": "point", "p": "p9", "construction": true}
        ],
        "constraints": []
    })
}

/// The old block with a 3D sketch `F3` on it: the reference `e1` to the front edge of its top, from (0, 0, 5) to
/// (20, 0, 5), as the old Convert Entities kept it (construction), with the points `pts` and the block `located` of the
/// faces it names, and the line `e2` from its end p2 up to (20, 0, 15).
fn sketch_on_an_edge(pts: [&str; 2], kind: &str) -> Vec<Value> {
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "sketch3d",
        "points": [
            {"id": "O", "x": 0, "y": 0, "z": 0, "fixed": true}, {"id": "p1", "x": 0, "y": 0, "z": 5, "fixed": true},
            {"id": "p2", "x": 20, "y": 0, "z": 5, "fixed": true}, {"id": "p3", "x": 20, "y": 0, "z": 15},
            {"id": "p4", "x": 10, "y": 0, "z": 7}
        ],
        "entities": [
            {"id": "e1", "type": "ref", "construction": true, "pts": pts,
             "ref": {"kind": kind, "faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5], "edge": [10, 0, 5]},
             "curve": {"P": [[0, 0, 5], [20, 0, 5]], "p": 1, "knots": [0, 0, 20, 20]}},
            {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"}
        ],
        "constraints": [],
        "located": {"faces": {
            "F2.C1": [{"name": "F2.C1", "at": [10, 5, 5], "normal": [0, 0, 1]}],
            "F2.S.e1": [{"name": "F2.S.e1", "at": [10, 0, 2.5], "normal": [0, -1, 0]}]
        }}
    }));
    features
}

#[test]
fn an_old_reference_to_an_edge_in_a_sketch_is_the_convert_of_the_edge_and_its_points_are_the_converted_ones() {
    let translation = translate(sketch_on_an_edge(["p1", "p2"], "edge")).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let state = translation.part.current();
    let sketch = &state.sketches().last().expect("a sketch").sketch;
    let derivations: Vec<_> = sketch.derivations().collect();
    let [(id, derivation)] = derivations.as_slice() else {
        panic!("one derivation, got {}", derivations.len());
    };
    assert_eq!(derivation.kind, pm_sketch::DerivationKind::Convert);
    // The line of the user starts at the end of the converted edge: one point of the derivation, not one of its own.
    let line = sketch
        .entities()
        .find_map(|(_, e)| match (&e.geometry, e.is_taken()) {
            (EntityGeometry::Line(line), false) => Some(line.clone()),
            _ => None,
        })
        .expect("the line of the user");
    let start = sketch.point(line.start);
    assert_eq!(start.derivations, [*id], "{start:?}");
    assert!(start.position.dist(Vec3::new(20.0, 0.0, 5.0)) < 1e-9);
    // A point of the entity off its edge, and a reference to anything but an edge, have no counterpart.
    for features in [
        sketch_on_an_edge(["p1", "p4"], "edge"),
        sketch_on_an_edge(["p1", "p2"], "face"),
    ] {
        assert!(matches!(
            translate(features).err(),
            Some(TranslationError::Unsupported(_))
        ));
    }
}

#[test]
fn the_points_of_an_old_3d_sketch_are_where_the_old_regeneration_solved_them() {
    // A point attached to the model is stored where the user put it and moved onto the model by the old
    // regeneration, which the block `located` gives: p2 lies at z 10 in the file and at z 10.004 there.
    let mut sketch = sketch3d();
    sketch["located"] = json!({"points": {"p2": [0, 0, 10.004]}});
    let translation = translate(vec![sketch]).expect("translated");
    let state = translation.part.current();
    let sketch = &state.sketches().last().expect("a sketch").sketch;
    let line = sketch
        .entities()
        .find_map(|(_, e)| match &e.geometry {
            EntityGeometry::Line(line) => Some(line.clone()),
            _ => None,
        })
        .expect("the line");
    let end = sketch.point(line.end).position;
    assert!(end.dist(Vec3::new(0.0, 0.0, 10.004)) < 1e-9, "{end:?}");
}

#[test]
fn an_old_3d_sketch_is_a_spatial_sketch_of_its_curves_where_it_has_them() {
    let translation = translate(vec![sketch3d()]).expect("translated");
    let state = translation.part.current();
    let entry = state.sketches().last().expect("a sketch");
    let sketch = &entry.sketch;
    assert_eq!(sketch.space(), pm_sketch::SketchSpace::Spatial);
    let at = |p| sketch.point(p).position;
    let mut kinds = Vec::new();
    for (_, entity) in sketch.entities() {
        match &entity.geometry {
            EntityGeometry::Arc(arc) => {
                kinds.push("arc");
                let mid = at(arc.mid);
                let half = std::f64::consts::FRAC_1_SQRT_2 * 5.0;
                assert!(mid.dist(Vec3::new(half, half, 10.0)) < 1e-9, "the minor arc: {mid:?}");
            }
            EntityGeometry::ControlPointSpline(spline) => {
                kinds.push("spline");
                assert_eq!(spline.degree, 3);
                assert_eq!(
                    spline.knots.as_deref(),
                    Some(&[0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0][..])
                );
                let corner = at(spline.points[2]);
                assert!(
                    corner.dist(Vec3::new(4.0, 14.0, 15.0)) < 1e-9,
                    "a control point in space: {corner:?}"
                );
            }
            EntityGeometry::Line(_) if entity.construction => kinds.push("leg"),
            EntityGeometry::Line(_) => kinds.push("line"),
            EntityGeometry::Point(_) => kinds.push("point"),
            EntityGeometry::FixedPlane(_) => kinds.push("plane"),
            other => panic!("no entity of the old sketch: {other:?}"),
        }
    }
    kinds.sort_unstable();
    // Besides the planes of its frame, which every spatial sketch has.
    assert_eq!(
        kinds,
        [
            "arc", "leg", "leg", "leg", "leg", "line", "plane", "plane", "plane", "point", "spline"
        ]
    );
    // The line starts at the origin of the sketch, where the old origin lies, and ends at the centre of the arc, the
    // arc at the start of the spline, whose legs run between its control points: besides the origin nine points (the
    // centre, the ends and the middle of the arc, the three inner control points and the end of the spline, the
    // point entity).
    assert_eq!(sketch.points().count(), 1 + 9);
}

/// The areas of the sheets of the last state of a translation, sorted.
pub(crate) fn sheet_areas(translation: &Translated) -> Vec<f64> {
    let state = translation.part.current();
    let mut areas: Vec<f64> = state
        .bodies()
        .iter()
        .map(|&b| state.world().body(b))
        .filter(|b| b.kind() == BodyKind::Sheet)
        .map(|b| b.measure().expect("measurable").area)
        .collect();
    areas.sort_by(f64::total_cmp);
    areas
}

/// An old 3D sketch `F1` of an L in the plane y = 0: a line from the origin to (10, 0, 0) and on up to (10, 0, 5).
fn ell_in_space() -> Value {
    json!({
        "id": "F1", "type": "sketch3d",
        "points": [
            {"id": "O", "x": 0, "y": 0, "z": 0, "fixed": true}, {"id": "p1", "x": 0, "y": 0, "z": 0},
            {"id": "p2", "x": 10, "y": 0, "z": 0}, {"id": "p3", "x": 10, "y": 0, "z": 5}
        ],
        "entities": [
            {"id": "e1", "type": "line", "p1": "p1", "p2": "p2"}, {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"}
        ],
        "constraints": []
    })
}

#[test]
fn a_surface_extrude_of_an_old_3d_sketch_extrudes_its_curves_where_the_old_one_went() {
    // Without a direction the old extrusion went along the normal of the plane of the curves the old kernel chose,
    // which the block `located` gives; with one along it, reversed with `flip`. Both are 60 in area, as there.
    let located = json!({"id": "F2", "type": "surfaceExtrude", "sketch": "F1", "end": "blind", "depth": 4,
                         "flip": false, "located": {"direction": [0, -1, 0]}});
    let picked = json!({"id": "F2", "type": "surfaceExtrude", "sketch": "F1", "end": "blind", "depth": 4,
                        "flip": true, "direction": {"kind": "axis", "axis": "y"}});
    for extrude in [located, picked] {
        let translation = translate(vec![ell_in_space(), extrude.clone()]).expect("translated");
        assert!(translation.result.is_ok(), "{extrude}: {:?}", translation.result);
        let areas = sheet_areas(&translation);
        assert_eq!(areas.len(), 1, "{extrude}");
        assert!((areas[0] - 60.0).abs() < 1e-9, "{extrude}: {areas:?}");
        let b = bounds(&translation);
        assert!((b.min.y + 4.0).abs() < 1e-9 && b.max.y.abs() < 1e-9, "{extrude}: {b:?}");
    }
    // A solid has no profile in space.
    let solid = json!({"id": "F2", "type": "extrude", "op": "add", "sketch": "F1", "end": "blind", "depth": 4});
    let error = translate(vec![ell_in_space(), solid])
        .map(|_| ())
        .expect_err("no region in space");
    assert!(
        matches!(&error, TranslationError::Unsupported(what) if what.contains("3D sketch")),
        "{error:?}"
    );
}

#[test]
fn a_surface_extrude_of_a_sketch_along_a_direction_goes_along_it_reversed_with_flip() {
    let sketch = json!({
        "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
        "points": [{"id": "p1", "x": 0, "y": 0}, {"id": "p2", "x": 10, "y": 0}, {"id": "p3", "x": 10, "y": 5}],
        "entities": [
            {"id": "e1", "type": "line", "p1": "p1", "p2": "p2"}, {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"}
        ],
        "constraints": []
    });
    let extrude = json!({"id": "F2", "type": "surfaceExtrude", "sketch": "F1", "end": "blind", "depth": 3,
                         "flip": true, "direction": {"kind": "axis", "axis": "z"}});
    let translation = translate(vec![sketch, extrude]).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let areas = sheet_areas(&translation);
    assert!(areas.len() == 1 && (areas[0] - 45.0).abs() < 1e-9, "{areas:?}");
    let b = bounds(&translation);
    assert!((b.min.z + 3.0).abs() < 1e-9 && b.max.z.abs() < 1e-9, "{b:?}");
    // A solid extrude along a direction has no counterpart in the old files.
    let mut features = block();
    features[1]["direction"] = json!({"kind": "axis", "axis": "z"});
    assert!(matches!(
        translate(features).err(),
        Some(TranslationError::Unsupported(_))
    ));
}

/// The block, the plane 10 above the old front plane, the circle of radius 1 about (5, 5) on it, and its boss down to
/// the top of the block by the end `end`, which the earlier kernel builds as `volume`.
fn boss_down_to_the_top(end: Value) -> Vec<Value> {
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "plane", "mode": "offset", "base": {"kind": "std", "id": "front"}, "offset": 10,
        "located": {"after": {"plane": {"origin": [0, 0, 10], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}}}
    }));
    features.push(json!({
        "id": "F4", "type": "sketch", "plane": {"kind": "feature", "id": "F3"},
        "points": [{"id": "c", "x": 5, "y": 5}], "entities": [{"id": "k", "type": "circle", "c": "c", "r": 1}],
        "constraints": [],
        "located": {"frame": {"origin": [0, 0, 10], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}}
    }));
    let mut boss = json!({"id": "F5", "type": "extrude", "op": "add", "sketch": "F4", "flip": true,
                          "face": {"kind": "face", "id": "F2.C1"}, "located": top_located()});
    for (key, value) in end.as_object().expect("the fields of an end") {
        boss[key] = value.clone();
    }
    features.push(boss);
    features
}

#[test]
fn translation_hides_sketches_and_construction_planes_only_when_consumed() {
    let mut features = boss_down_to_the_top(json!({"end": "upToFace"}));
    let whole = translate_whole(features.clone(), Value::Null);
    assert!(matches!(whole.end, End::Complete));
    let [base, _, plane, circle, _] = whole.part.features() else {
        panic!("the block, the plane, the circle and its extrusion");
    };
    assert_eq!(whole.part.hidden(), [base.name(), plane.name(), circle.name()]);

    // Without the boss the circle is visible and still consumes the plane.
    features.pop();
    let without_boss = translate_whole(features.clone(), Value::Null);
    assert!(matches!(without_boss.end, End::Complete));
    assert_eq!(without_boss.part.hidden(), [base.name(), plane.name()]);

    // Without the circle the plane is visible.
    features.pop();
    let without_circle = translate_whole(features, Value::Null);
    assert!(matches!(without_circle.end, End::Complete));
    assert_eq!(without_circle.part.hidden(), [base.name()]);
}

#[test]
fn an_extrude_up_to_a_face_ends_at_the_face_moved_by_its_offset() {
    let up_to = translate(boss_down_to_the_top(json!({"end": "upToFace"}))).expect("translated");
    assert!(up_to.result.is_ok(), "{:?}", up_to.result);
    assert_volumes(&up_to, &[1015.7079632679495]);
    // The depth and the point of a blind end and an end up to a point the user chose before pass.
    let passed =
        json!({"end": "offsetFromFace", "offset": 1, "depth": 7, "point": {"kind": "vertex", "at": [0, 0, 0]}});
    let offset = translate(boss_down_to_the_top(passed)).expect("translated");
    assert!(offset.result.is_ok(), "{:?}", offset.result);
    // The boss ends 1 above the block: a lump of its own, as the old solid held it, the two together 1012.5663706143597
    // as there.
    assert_volumes(&offset, &[1012.5663706143597 - 1000.0, 1000.0]);
    // The face of a blind and of a symmetric end is judged and does nothing, as in the old regeneration.
    for end in ["blind", "mid"] {
        let mut features = block();
        features[1]["end"] = json!(end);
        features[1]["face"] = json!({"kind": "face", "id": "F9.C1"});
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{end}: {:?}", translation.result);
        assert_volumes(&translation, &[1000.0]);
    }
}

#[test]
fn a_type_or_an_option_the_kernel_lacks_is_unsupported() {
    let mut features = block();
    features.push(json!({"id": "F3", "type": "dome", "faces": ["F2.C1"], "height": 1}));
    assert!(matches!(translate(features), Err(TranslationError::Unsupported(_))));
    let mut features = block();
    // A mutual trim of several surfaces, which the old regeneration refused as well.
    let mutual =
        json!({"id": "F3", "type": "trimSurface", "surfaces": ["F1", "F2"], "toolSurface": "F1", "mutual": true});
    features.push(mutual);
    assert!(matches!(translate(features), Err(TranslationError::Unsupported(_))));
}

#[test]
fn a_file_of_another_format_is_no_part() {
    let other = json!({"format": "purrametric-part", "features": []}).to_string();
    assert!(matches!(
        translate_part(&other, Arc::new(NoBugs)),
        Err(TranslationError::Malformed(_))
    ));
    assert!(matches!(
        translate_part("{", Arc::new(NoBugs)),
        Err(TranslationError::Malformed(_))
    ));
}

#[test]
fn a_feature_the_old_regeneration_failed_does_nothing_where_features_follow_it() {
    let fillet = |id: &str, after: Value| {
        json!({
            "id": id, "type": "fillet", "radius": 1,
            "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}],
            "located": {"faces": {}, "after": after}
        })
    };
    let failed = json!({"error": "blendTooLargeMax"});
    let removed = (1.0 - std::f64::consts::FRAC_PI_4) * 20.0;
    // Followed by a fillet of the same edge: the failed one is suppressed, the edge is still there for the next.
    let mut features = block();
    features.push(fillet("F3", failed.clone()));
    features.push(fillet("F4", Value::Null));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert!(translation.part.features()[2].header().is_suppressed());
    assert!(!translation.part.features()[3].header().is_suppressed());
    assert_volumes(&translation, &[1000.0 - removed]);
    // One that cannot be translated (a face the file does not locate) is left out.
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "deleteFace", "faces": ["F2.C1"], "mode": "delete", "located": {"after": failed}
    }));
    features.push(fillet("F4", Value::Null));
    let translation = translate(features).expect("translated");
    assert_eq!(kinds(&translation), ["Sketch", "Extrude", "Fillet"]);
    // As the last feature it stays, so that the kernel is asked as the old part was.
    let mut features = block();
    features.push(fillet("F3", failed));
    let translation = translate(features).expect("translated");
    assert!(!translation.part.features()[2].header().is_suppressed());
    assert_volumes(&translation, &[1000.0 - removed]);
}

#[test]
fn the_variables_of_an_old_part_are_its_table_and_the_depth_of_an_extrude_follows_them() {
    let variables = json!([{"name": "h", "expr": "5"}, {"name": "w", "expr": "h*2"}, {"name": "n", "expr": 3}]);
    let mut features = block();
    features[1]["depth"] = json!("=h");
    let mut translation = translate_with(variables, features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(
        rows(&translation),
        [("h", "5"), ("w", "h*2"), ("n", "3")].map(|(n, e)| (n.to_string(), e.to_string()))
    );
    assert!(translation.notes.is_empty());
    assert_eq!(drivers(&translation, 1), [(FeatureParameter::Extent, "h".to_string())]);
    assert_volumes(&translation, &[1000.0]);
    // The depth follows the variable: the part with h = 8 is 8 high.
    let row = |name: &str, expression: &str| Variable {
        name: name.to_string(),
        expression: expression.to_string(),
    };
    let table = VariableTable::new(vec![row("h", "8"), row("w", "h*2"), row("n", "3")]);
    translation.part.set_variables(table, &[]).expect("a valid table");
    translation.result = translation.part.regenerate(0);
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_volumes(&translation, &[1600.0]);
}

#[test]
fn the_depths_of_two_sides_follow_first_and_second_and_a_constant_expression_leaves_its_value() {
    let variables = json!([{"name": "a", "expr": "2"}]);
    let mut features = block();
    features[1]["depth"] = json!("=a");
    features[1]["dir2"] = json!({"end": "blind", "depth": "=2*a"});
    let translation = translate_with(variables.clone(), features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(
        drivers(&translation, 1),
        [
            (FeatureParameter::First, "a".to_string()),
            (FeatureParameter::Second, "2*a".to_string())
        ]
    );
    assert_volumes(&translation, &[1200.0]);
    // A constant expression is its value: no driver, the same part as the number.
    let mut features = block();
    features[1]["depth"] = json!("=10/2");
    let translation = translate_with(variables, features).expect("translated");
    assert!(drivers(&translation, 1).is_empty());
    assert_eq!(
        translation.part.features()[1].number(FeatureParameter::Extent),
        Some(Number::Real(5.0))
    );
    assert_volumes(&translation, &[1000.0]);
}

#[test]
fn the_offset_of_a_plane_follows_its_expression_composed_where_the_kernel_measures_it_the_other_way() {
    let plane = |offset: &str, flip: bool| {
        let mut features = block();
        features.push(json!({
            "id": "F3", "type": "plane", "mode": "offset", "base": {"kind": "std", "id": "front"},
            "offset": offset, "flip": flip
        }));
        let translation = translate_with(json!([{"name": "d", "expr": "3"}]), features).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result);
        let Feature::Plane(feature) = &translation.part.features()[2] else {
            panic!("a plane")
        };
        let PlaneDefinition::Offset { distance, reverse, .. } = feature.definition() else {
            panic!("an offset plane")
        };
        (*distance, *reverse, drivers(&translation, 2))
    };
    let distance = |text: &str| vec![(FeatureParameter::Distance, text.to_string())];
    // Along the normal of the base: the distance is the offset.
    assert_eq!(plane("=d", false), (3.0, false, distance("d")));
    // A negative offset lies on the other side: the distance measures the other way.
    assert_eq!(plane("=-d", false), (3.0, true, distance("-(-d)")));
    // Turned with the plane: the offset runs against the normal of the base, as the distance of the kernel does.
    assert_eq!(plane("=d", true), (3.0, true, distance("d")));
}

#[test]
fn the_distance_of_a_moved_face_follows_its_expression_composed_where_the_kernel_measures_it_the_other_way() {
    let moved = |distance: &str, flip: bool| {
        let mut features = block();
        features.push(json!({
            "id": "F3", "type": "moveFace", "faces": ["F2.C1"], "distance": distance, "flip": flip,
            "located": top_located()
        }));
        let translation = translate_with(json!([{"name": "d", "expr": "2"}]), features).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result);
        let Feature::MoveFace(feature) = &translation.part.features()[2] else {
            panic!("a move face")
        };
        (feature.distance(), feature.flip(), drivers(&translation, 2))
    };
    let distance = |text: &str| vec![(FeatureParameter::Distance, text.to_string())];
    // Out of the material: the distance is the old one.
    assert_eq!(moved("=d", false), (2.0, false, distance("d")));
    // Into the material by a negative distance: the kernel's distance is the old one negated.
    assert_eq!(moved("=-d", false), (2.0, true, distance("-(-d)")));
    // Into the material by flip: the old distance is the kernel's, flip and all.
    assert_eq!(moved("=d", true), (2.0, true, distance("d")));
    // Out of it by a negative distance and flip: negated again.
    assert_eq!(moved("=-d", true), (2.0, false, distance("-(-d)")));
}

#[test]
fn a_variable_the_old_part_could_not_evaluate_is_left_out_with_a_note() {
    let variables = json!([
        {"name": "a", "expr": "1"},
        {"name": "2x", "expr": "1"},
        {"name": "b", "expr": "c+1"},
        {"name": "c", "expr": "d"},
        {"name": "d", "expr": "c"},
        {"name": "e", "expr": "a+1"},
        {"name": "a", "expr": "4"},
        {"name": "f", "expr": "1/0"}
    ]);
    let translation = translate_with(variables, block()).expect("translated");
    assert_eq!(
        rows(&translation),
        [("a", "1"), ("e", "a+1")].map(|(n, e)| (n.to_string(), e.to_string()))
    );
    // A bad name, a row behind a cycle, the two rows of the cycle, a duplicate and an expression without a value.
    assert_eq!(translation.notes.len(), 6, "{:?}", translation.notes);
    // One that mixes quantities, which the old code base took, has no counterpart.
    let mixed = json!([{"name": "x", "expr": "10 mm + 30 deg"}]);
    assert!(matches!(
        translate_with(mixed, block()),
        Err(TranslationError::Unsupported(_))
    ));
}

#[test]
fn a_feature_with_an_expression_without_a_value_failed_in_the_old_part() {
    let fillet = json!({
        "id": "F4", "type": "fillet", "radius": 1,
        "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]
    });
    let plane = json!({
        "id": "F3", "type": "plane", "mode": "offset", "base": {"kind": "std", "id": "front"}, "offset": "=missing"
    });
    // Followed by a feature: it did nothing in the old part, and the part holds no number without a value, so it is
    // left out.
    let mut features = block();
    features.push(plane.clone());
    features.push(fillet);
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(kinds(&translation), ["Sketch", "Extrude", "Fillet"]);
    // As the last feature the kernel has no number to ask with.
    let mut features = block();
    features.push(plane);
    assert!(matches!(translate(features), Err(TranslationError::Unsupported(_))));
}

#[test]
fn the_expressions_of_an_old_feature_are_those_the_old_regeneration_evaluated() {
    let extrude = json!({
        "id": "F2", "type": "extrude", "depth": "=h", "dir2": {"depth": "=2*h"}, "name": "=not a number",
        "located": {"after": {"error": "=x"}}
    });
    let f = document::OldFeature::new(&extrude).expect("a feature");
    let mut texts = f.expressions();
    texts.sort_unstable();
    assert_eq!(texts, ["=2*h", "=h", "=not a number"]);
    // Of a sketch, the expressions of its dimensions, which have no leading `=`.
    let sketch = json!({
        "id": "F1", "type": "sketch", "name": "=s",
        "constraints": [{"id": "k1", "type": "distance", "value": 5, "expr": "w/2"}, {"id": "k2", "type": "horizontal"}]
    });
    let f = document::OldFeature::new(&sketch).expect("a feature");
    assert_eq!(f.expressions(), ["w/2"]);
}

/// The old sketch `id` on `plane` with one line from `from` to `to` (in its own coordinates), its points `p1`, `p2` and
/// its line `e1`.
pub(crate) fn line_sketch(id: &str, plane: Value, from: [f64; 2], to: [f64; 2]) -> Value {
    json!({
        "id": id, "type": "sketch", "plane": plane,
        "points": [{"id": "p1", "x": from[0], "y": from[1]}, {"id": "p2", "x": to[0], "y": to[1]}],
        "entities": [{"id": "e1", "type": "line", "p1": "p1", "p2": "p2"}],
        "constraints": []
    })
}

/// The box with a line `F3` on the old front plane (its bottom) across the middle from x = 2 to 18, projected onto the
/// top as `F4`.
fn projected_onto_the_top() -> Vec<Value> {
    let mut features = block();
    features.push(line_sketch(
        "F3",
        json!({"kind": "std", "id": "front"}),
        [2.0, 5.0],
        [18.0, 5.0],
    ));
    features.push(json!({
        "id": "F4", "type": "projectCurve", "sketch": "F3", "faces": ["F2.C1"], "located": top_located()
    }));
    features
}

/// The construction curve of the feature at `at` of a translation, in its last state.
fn curve_of(translation: &Translated, at: usize) -> &pm_features::CurveEntry {
    let name = translation.part.features()[at].name();
    translation
        .part
        .current()
        .curves()
        .find(|c| c.name() == name)
        .expect("the feature made its curve")
}

/// The two ends of an open curve, in its direction.
fn ends(curve: &pm_features::CurveEntry) -> [Vec3; 2] {
    [curve.point(0), curve.point(curve.point_names().len() - 1)]
}

#[test]
fn an_old_projection_of_the_curves_of_a_sketch_lies_on_the_faces_it_names() {
    let translation = translate(projected_onto_the_top()).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let Feature::ProjectCurve(feature) = &translation.part.features()[3] else {
        panic!("a projection of curves");
    };
    assert!(matches!(feature.faces(), FaceScope::Chosen(faces) if faces.len() == 1));
    assert_eq!(
        (feature.along(), feature.sense(), feature.header().is_hidden()),
        (None, ProjectionSense::Both, false)
    );
    // The line moved up onto the top: one piece of 16 between its ends.
    let curve = curve_of(&translation, 3);
    assert_eq!(curve.chain().pieces().len(), 1);
    let length = curve.chain().length().expect("a length");
    assert!((length - 16.0).abs() < 1e-9, "{length}");
    let [a, b] = ends(curve);
    let (left, right) = (Vec3::new(2.0, 5.0, 5.0), Vec3::new(18.0, 5.0, 5.0));
    assert!(
        (a.dist(left) < 1e-9 && b.dist(right) < 1e-9) || (a.dist(right) < 1e-9 && b.dist(left) < 1e-9),
        "{a:?} {b:?}"
    );
    // Without faces it takes every face, and one the old part did not show is hidden. Along the old normal, up from
    // the bottom the line lies on, it meets the bottom and the top: two curves, which the kernel refuses.
    let mut features = projected_onto_the_top();
    features[3] = json!({"id": "F4", "type": "projectCurve", "sketch": "F3", "direction": "forward", "visible": false});
    let translation = translate(features).expect("translated");
    assert!(
        matches!(
            &translation.result,
            Err(pm_features::FeatureFailure {
                error: pm_features::FeatureError::Curve(pm_features::CurveFailure::ProjectionSeveral { count: 2, .. }),
                ..
            })
        ),
        "{:?}",
        translation.result
    );
    let Feature::ProjectCurve(feature) = &translation.part.features()[3] else {
        panic!("a projection of curves");
    };
    assert!(matches!(feature.faces(), FaceScope::Every) && feature.header().is_hidden());
    assert_eq!(feature.sense(), ProjectionSense::Along);
}

#[test]
fn the_side_of_an_old_projection_follows_the_old_normal_where_the_kernel_turns_it() {
    // A line on the old top plane (normal +Y), whose plane in the kernel has the normal −Y: the old y of the sketch is
    // −Z, so the line runs at the height 2.5 along the side y = 0 of the box. Its back side lies at y = 10.
    let back = json!({"faces": {"F2.S.e3": [{"name": "F2.S.e3", "at": [10, 10, 2.5], "normal": [0, 1, 0]}]}});
    let projected = |direction: &str| {
        let mut features = block();
        features.push(line_sketch(
            "F3",
            json!({"kind": "std", "id": "top"}),
            [2.0, -2.5],
            [18.0, -2.5],
        ));
        features.push(json!({
            "id": "F4", "type": "projectCurve", "sketch": "F3", "faces": ["F2.S.e3"], "direction": direction,
            "located": back
        }));
        translate(features).expect("translated")
    };
    // Along the old normal, +Y: against the normal of the kernel, onto the back side.
    let forward = projected("forward");
    assert!(forward.result.is_ok(), "{:?}", forward.result);
    let Feature::ProjectCurve(feature) = &forward.part.features()[3] else {
        panic!("a projection of curves");
    };
    assert_eq!(feature.sense(), ProjectionSense::Against);
    assert!(ends(curve_of(&forward, 3)).iter().all(|p| (p.y - 10.0).abs() < 1e-9));
    // Against it, away from the box: it meets nothing there, as it met nothing in the old part.
    let reverse = projected("reverse");
    let Feature::ProjectCurve(feature) = &reverse.part.features()[3] else {
        panic!("a projection of curves");
    };
    assert_eq!(feature.sense(), ProjectionSense::Along);
    assert!(reverse.result.is_err());
}

#[test]
fn a_plane_normal_to_an_old_curve_lies_at_the_end_where_the_old_plane_lay_and_a_sweep_follows_the_curve() {
    // The old plane at the left end of the projected line, its normal +X; a circle of radius 1 on it, swept along the
    // curve as a cut: the tube's lower half leaves the box over the length of the curve.
    let plane_at = |origin: [f64; 3]| {
        json!({
            "id": "F5", "type": "plane", "mode": "normal", "path": "F4", "atEnd": true,
            "located": {"after": {"plane": {"origin": origin, "x": [0, 1, 0], "y": [0, 0, 1], "z": [1, 0, 0]}}}
        })
    };
    let mut features = projected_onto_the_top();
    features.push(plane_at([2.0, 5.0, 5.0]));
    let frame = json!({"origin": [2, 5, 5], "x": [0, 1, 0], "y": [0, 0, 1], "z": [1, 0, 0]});
    features.push(json!({
        "id": "F6", "type": "sketch", "plane": {"kind": "feature", "id": "F5"},
        "points": [{"id": "c", "x": 0, "y": 0}], "entities": [{"id": "e1", "type": "circle", "c": "c", "r": 1}],
        "constraints": [], "located": {"frame": frame}
    }));
    features.push(json!({
        "id": "F7", "type": "sweep", "op": "cut", "sketch": "F6", "path": {"kind": "curve", "id": "F4"}
    }));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let Feature::Plane(plane) = &translation.part.features()[4] else {
        panic!("a plane");
    };
    let PlaneDefinition::NormalToCurve { point, .. } = plane.definition() else {
        panic!("a plane normal to the curve");
    };
    let curve = curve_of(&translation, 3);
    let index = curve
        .point_names()
        .iter()
        .position(|n| Some(n) == point.reference().map(Reference::name))
        .expect("a point of the curve");
    assert!(curve.point(index).dist(Vec3::new(2.0, 5.0, 5.0)) < 1e-9);
    let state = translation.part.current();
    let entry = state
        .planes()
        .find(|p| p.name == *translation.part.features()[4].name())
        .expect("the plane");
    assert!(entry.frame.z().dist(Vec3::X) < 1e-9, "{:?}", entry.frame.z());
    assert!((Vec3::new(2.0, 5.0, 5.0) - entry.frame.origin()).dot(Vec3::X).abs() < 1e-9);
    assert_volumes(&translation, &[1000.0 - 8.0 * std::f64::consts::PI]);
    // An old plane at neither end is not the plane of the kernel.
    let mut features = projected_onto_the_top();
    features.push(plane_at([10.0, 5.0, 5.0]));
    assert!(matches!(translate(features), Err(TranslationError::Unresolved(_))));
}

#[test]
fn what_the_translation_of_curves_lacks_is_unsupported() {
    // One side of the plane of a curve feature, whose old normal the file does not give.
    let mut features = projected_onto_the_top();
    features.push(json!({"id": "F5", "type": "projectCurve", "curve": "F4", "direction": "forward"}));
    assert!(matches!(translate(features), Err(TranslationError::Unsupported(_))));
    // A side the old format does not have.
    let mut features = projected_onto_the_top();
    features[3]["direction"] = json!("sideways");
    assert!(matches!(translate(features), Err(TranslationError::Unsupported(_))));
}

#[test]
fn an_old_projection_is_rebuilt_of_its_degree_within_its_tolerance_an_expression_driving_them() {
    let translation = translate(projected_onto_the_top()).expect("translated");
    let Feature::ProjectCurve(feature) = &translation.part.features()[3] else {
        panic!("a projection of curves");
    };
    assert_eq!(
        feature.rebuild_degree_and_tolerance(),
        Some((3, 0.001)),
        "the old defaults"
    );
    // A line rebuilt stays the line: nothing is fitted.
    let fit = curve_of(&translation, 3).fit().expect("rebuilt");
    assert_eq!((fit.count, fit.deviation), (0, 0.0));
    let mut features = projected_onto_the_top();
    features[3]["degree"] = json!("=d");
    features[3]["tolerance"] = json!(0.02);
    let variables = json!([{"name": "d", "expr": "4"}]);
    let translation = translate_with(variables, features).expect("translated");
    let Feature::ProjectCurve(feature) = &translation.part.features()[3] else {
        panic!("a projection of curves");
    };
    assert_eq!(feature.rebuild_degree_and_tolerance(), Some((4, 0.02)));
    assert_eq!(
        drivers(&translation, 3),
        vec![(FeatureParameter::Degree, "d".to_string())]
    );
}

/// The old sketch `F1` on the old front plane with a spline through five points, and an old `editCurve` `F2` of it
/// with `entries`, of degree 3 and 6 control points.
fn edited_spline(entries: Value) -> Vec<Value> {
    vec![
        json!({
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
            "points": [
                {"id": "p0", "x": 0, "y": 0}, {"id": "p1", "x": 10, "y": 6}, {"id": "p2", "x": 20, "y": -2},
                {"id": "p3", "x": 30, "y": 5}, {"id": "p4", "x": 40, "y": 0}
            ],
            "entities": [{"id": "sp", "type": "spline", "pts": ["p0", "p1", "p2", "p3", "p4"]}],
            "constraints": []
        }),
        json!({
            "id": "F2", "type": "editCurve", "curves": [{"kind": "sketchCurve", "sketch": "F1", "entity": "sp"}],
            "method": "count", "degree": 3, "count": 6, "keepEnds": true, "entries": entries, "visible": false
        }),
    ]
}

#[test]
fn an_old_edit_of_a_curve_moves_the_control_points_of_its_entries_at_their_shares() {
    let entries = json!([
        {"cv": 2, "of": 6, "frame": "world", "dx": 0, "dy": "=h", "dz": 0},
        {"cv": 4, "frame": "world", "dz": 3, "weight": 2, "disabled": true},
        {"cv": 7, "of": 6, "frame": "world", "dx": 1}
    ]);
    let variables = json!([{"name": "h", "expr": "8"}]);
    let translation = translate_with(variables, edited_spline(entries)).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let Feature::EditCurve(feature) = &translation.part.features()[1] else {
        panic!("an Edit Curve");
    };
    assert!(feature.header().is_hidden());
    assert_eq!(feature.inputs().len(), 1);
    let rebuild = feature.rebuild();
    assert_eq!(
        (
            rebuild.degree,
            rebuild.method,
            rebuild.hold_ends,
            rebuild.hold_tangents,
            rebuild.keep_corners
        ),
        (3, pm_geometric_algorithms::RebuildMethod::Count(6), true, false, false)
    );
    // The entry beyond the control points is left out; the others keep their points and their shares of the base.
    let moves = feature.moves();
    assert_eq!(moves.len(), 2);
    let state = translation.part.state_after(1).expect("computed");
    let Some(pm_features::Located::Curve(c)) = state.locate(translation.part.features()[1].name()) else {
        panic!("the curve is in the state");
    };
    let report = state.curve_at(c).edit().expect("an Edit Curve hands out its report");
    assert_eq!(
        (moves[0].index(), moves[0].of(), moves[0].share()),
        (2, 6, report.shares[2])
    );
    assert_eq!(moves[0].offset(), Vec3::new(0.0, 8.0, 0.0));
    assert_eq!(
        (moves[1].index(), moves[1].weight(), moves[1].is_active()),
        (4, Some(2.0), false)
    );
    assert_eq!(report.points[2], report.base[2] + Vec3::new(0.0, 8.0, 0.0));
    assert_eq!(report.points[4], report.base[4], "an inactive entry does nothing");
    assert_eq!(
        drivers(&translation, 1),
        vec![(
            FeatureParameter::MoveOffset(0, pm_features::Coordinate::Y),
            "h".to_string()
        )]
    );
}

#[test]
fn an_old_entry_made_on_another_count_takes_the_old_share_and_one_in_the_curve_frame_is_unsupported() {
    // Made on control point 2 of 5 over uniform clamped cubic knots: its Greville abscissa (0 + 1/2 + 1) / 3 = 1/2.
    let entries = json!([{"cv": 2, "of": 5, "frame": "world", "dz": 1}]);
    let translation = translate(edited_spline(entries)).expect("translated");
    let Feature::EditCurve(feature) = &translation.part.features()[1] else {
        panic!("an Edit Curve");
    };
    assert_eq!((feature.moves()[0].of(), feature.moves()[0].share()), (5, 0.5));
    assert!(
        translation
            .part
            .warnings(1)
            .iter()
            .any(|w| matches!(w, pm_features::FeatureWarning::MovesMatchedByPlace { count: 6, .. }))
    );
    let curve = json!([{"cv": 2, "frame": "curve", "dz": 1}]);
    assert!(matches!(
        translate(edited_spline(curve)),
        Err(TranslationError::Unsupported(_))
    ));
}

/// The old sketch `F1` on the old front plane: the U of the lines `e1` from (0, 10) down to (0, 0), `e2` along the
/// bottom to (20, 0) and `e3` up to (20, 10), and apart from it the line `e4` from (30, 0) up to (30, 10).
fn u_and_line() -> Value {
    json!({
        "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
        "points": [
            {"id": "p1", "x": 0, "y": 10}, {"id": "p2", "x": 0, "y": 0}, {"id": "p3", "x": 20, "y": 0},
            {"id": "p4", "x": 20, "y": 10}, {"id": "p5", "x": 30, "y": 0}, {"id": "p6", "x": 30, "y": 10}
        ],
        "entities": [
            {"id": "e1", "type": "line", "p1": "p1", "p2": "p2"}, {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"},
            {"id": "e3", "type": "line", "p1": "p3", "p2": "p4"}, {"id": "e4", "type": "line", "p1": "p5", "p2": "p6"}
        ],
        "constraints": []
    })
}

/// The old extrude `F2` of [`u_and_line`] by 5 with the walls `thin` and the block `located`.
fn thin_extrude(thin: Value, located: Value) -> Value {
    json!({"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": 5, "sketch": "F1", "thin": thin,
        "located": located})
}

/// The located chains of [`u_and_line`]: the U at the middle of `e1`, its old front outside (−x), and the line at the
/// middle of `e4` with its old front towards `line_front`.
fn chains(line_front: [f64; 3]) -> Value {
    json!({"chains": [{"at": [0, 5, 0], "front": [-1, 0, 0]}, {"at": [30, 5, 0], "front": line_front}]})
}

#[test]
fn an_old_thin_extrude_of_both_sides_is_one_symmetric_wall_of_every_curve() {
    let both = translate(vec![
        u_and_line(),
        thin_extrude(json!({"thickness": 2, "side": "both"}), Value::Null),
    ])
    .expect("translated");
    assert!(both.result.is_ok());
    // The U 2 · 40 with its mitres, the line 2 · 10, each 5 high.
    assert_volumes(&both, &[100.0, 400.0]);
    assert_eq!(kinds(&both), ["Sketch", "Extrude"]);
    let b = bounds(&both);
    assert!((b.min.x + 1.0).abs() < 1e-9 && (b.max.x - 31.0).abs() < 1e-9, "{b:?}");
}

#[test]
fn an_old_thin_extrude_of_one_side_keeps_every_wall_on_its_old_front_by_the_located_chains() {
    // The line with its old front at +x and at −x: the U agrees with its new direction in both or in neither, the
    // line in one of them, which becomes a second feature with the opposite side.
    let mut counts = Vec::new();
    for (line_front, far) in [([1.0, 0.0, 0.0], 32.0), ([-1.0, 0.0, 0.0], 30.0)] {
        let thin = json!({"thickness": 2, "side": "front"});
        let walls = translate(vec![u_and_line(), thin_extrude(thin, chains(line_front))]).expect("translated");
        assert!(walls.result.is_ok());
        // The U outside, 24 · 12 less 20 · 10, and the line, each 5 high.
        assert_volumes(&walls, &[100.0, 440.0]);
        let b = bounds(&walls);
        assert!((b.min.x + 2.0).abs() < 1e-9 && (b.max.x - far).abs() < 1e-9, "{b:?}");
        counts.push(kinds(&walls).len());
    }
    counts.sort();
    assert_eq!(
        counts,
        [2, 3],
        "one extrude where the chains agree, two where they do not"
    );

    // The old back is the other side of every chain.
    let thin = json!({"thickness": 2, "side": "back"});
    let back = translate(vec![u_and_line(), thin_extrude(thin, chains([1.0, 0.0, 0.0]))]).expect("translated");
    assert_volumes(&back, &[100.0, 360.0]);
    let b = bounds(&back);
    assert!(b.min.x.abs() < 1e-9 && (b.max.x - 30.0).abs() < 1e-9, "{b:?}");
}

#[test]
fn an_old_thin_extrude_of_one_side_without_located_chains_is_not_translated() {
    let thin = json!({"thickness": 2, "side": "front"});
    let unlocated = translate(vec![u_and_line(), thin_extrude(thin.clone(), Value::Null)]);
    assert!(matches!(unlocated, Err(TranslationError::Unresolved(_))));
    // A chain the block does not locate, and a point far from every chain.
    let one = json!({"chains": [{"at": [0, 5, 0], "front": [-1, 0, 0]}]});
    let partly = translate(vec![u_and_line(), thin_extrude(thin.clone(), one)]);
    assert!(matches!(partly, Err(TranslationError::Unresolved(_))));
    let far = json!({"chains": [{"at": [0, 5, 0], "front": [-1, 0, 0]}, {"at": [60, 5, 0], "front": [1, 0, 0]}]});
    let beside = translate(vec![u_and_line(), thin_extrude(thin, far)]);
    assert!(matches!(beside, Err(TranslationError::Unresolved(_))));
}

#[test]
fn an_old_thin_revolve_turns_the_walls_of_its_curves_but_the_axis() {
    // The bottom from the axis to (10, 0) and the side up to (10, 20), the axis the line e3 along y.
    let sketch = json!({
        "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
        "points": [
            {"id": "p1", "x": 0, "y": 0}, {"id": "p2", "x": 10, "y": 0}, {"id": "p3", "x": 10, "y": 20},
            {"id": "p4", "x": 0, "y": 30}
        ],
        "entities": [
            {"id": "e1", "type": "line", "p1": "p1", "p2": "p2"}, {"id": "e2", "type": "line", "p1": "p2", "p2": "p3"},
            {"id": "e3", "type": "line", "p1": "p1", "p2": "p4"}
        ],
        "constraints": []
    });
    let revolve = json!({"id": "F2", "type": "revolve", "op": "add", "sketch": "F1", "axis": "e3", "angle": 360,
        "thin": {"thickness": 1.5, "side": "both"}});
    let cup = translate(vec![sketch, revolve]).expect("translated");
    assert!(cup.result.is_ok());
    // Symmetric about the two lines: a disc of radius 10.75 from −0.75 to 0.75 and a tube between the radii 9.25 and
    // 10.75 from 0.75 to 20.
    let expected = std::f64::consts::PI * (10.75 * 10.75 * 1.5 + (10.75 * 10.75 - 9.25 * 9.25) * 19.25);
    assert_volumes(&cup, &[expected]);
}

/// The old sketch `id` on the old front plane (the x-y plane) of the lines `lines`, each from its first point to its
/// second, the line k the entity `ek` from `p(2k)` to `p(2k + 1)`, and the circles `circles` (centre and radius), the
/// circle k the entity `ck` about the point `ck`.
fn lines_sketch(id: &str, lines: &[[[f64; 2]; 2]], circles: &[([f64; 2], f64)]) -> Value {
    let mut points = Vec::new();
    let mut entities = Vec::new();
    for (k, [a, b]) in lines.iter().enumerate() {
        points.push(json!({"id": format!("p{}", 2 * k), "x": a[0], "y": a[1]}));
        points.push(json!({"id": format!("p{}", 2 * k + 1), "x": b[0], "y": b[1]}));
        entities.push(
            json!({"id": format!("e{k}"), "type": "line", "p1": format!("p{}", 2 * k),
            "p2": format!("p{}", 2 * k + 1)}),
        );
    }
    for (k, (centre, radius)) in circles.iter().enumerate() {
        points.push(json!({"id": format!("c{k}"), "x": centre[0], "y": centre[1]}));
        entities.push(json!({"id": format!("c{k}"), "type": "circle", "c": format!("c{k}"), "r": radius}));
    }
    json!({
        "id": id, "type": "sketch", "plane": {"kind": "std", "id": "front"},
        "points": points, "entities": entities, "constraints": []
    })
}

/// The old solid of the closed polygon `corners` on the old front plane, extruded by 40 symmetric about it: the
/// features `F1` and `F2`.
fn mid_block(corners: &[[f64; 2]]) -> Vec<Value> {
    let n = corners.len();
    let points: Vec<Value> = corners
        .iter()
        .enumerate()
        .map(|(k, c)| json!({"id": format!("p{k}"), "x": c[0], "y": c[1]}))
        .collect();
    let entities: Vec<Value> = (0..n)
        .map(|k| json!({"id": format!("e{k}"), "type": "line", "p1": format!("p{k}"), "p2": format!("p{}", (k + 1) % n)}))
        .collect();
    vec![
        json!({
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
            "points": points, "entities": entities, "constraints": []
        }),
        json!({"id": "F2", "type": "extrude", "op": "add", "end": "mid", "depth": 40, "sketch": "F1"}),
    ]
}

/// The corners of the old L-bracket of the rib tests: legs 60 and 50 long, 8 thick.
const BRACKET: [[f64; 2]; 6] = [
    [0.0, 0.0],
    [60.0, 0.0],
    [60.0, 8.0],
    [8.0, 8.0],
    [8.0, 50.0],
    [0.0, 50.0],
];

/// The volume of [`BRACKET`] extruded by 40: (60 · 8 + 8 · 42) · 40.
const BRACKET_VOLUME: f64 = (60.0 * 8.0 + 8.0 * 42.0) * 40.0;

/// The old rib `F4` of the sketch `F3` with `thickness` and the located ribs `ribs` (per chain `at` and `inside`).
fn old_rib(thickness: f64, ribs: Value) -> Value {
    json!({"id": "F4", "type": "rib", "sketch": "F3", "thickness": thickness, "located": {"ribs": ribs}})
}

/// The Ribs of a translation.
fn ribs(translation: &Translated) -> Vec<&pm_features::RibFeature> {
    translation
        .part
        .features()
        .iter()
        .filter_map(|f| match f {
            Feature::Rib(r) => Some(r),
            _ => None,
        })
        .collect()
}

#[test]
fn an_old_rib_grows_to_the_side_its_located_inside_point_lies_on() {
    // The gusset line of the bracket from (8, 40) to (50, 8), and apart from it a circle, a closed chain the old rib
    // left out. Its new front, right of its direction, lies towards the corner, where the old rib kept its piece.
    let mut features = mid_block(&BRACKET);
    features.push(lines_sketch(
        "F3",
        &[[[8.0, 40.0], [50.0, 8.0]]],
        &[([30.0, 30.0], 2.0)],
    ));
    let corner = json!([{"at": [29, 24, 0], "inside": [25, 20, 0]}]);
    features.push(old_rib(6.0, corner));
    let gusset = translate(features).expect("translated");
    assert!(gusset.result.is_ok(), "{:?}", gusset.result);
    assert_volumes(&gusset, &[BRACKET_VOLUME + 42.0 * 32.0 / 2.0 * 6.0]);
    let [rib] = ribs(&gusset)[..] else { panic!("one rib") };
    assert_eq!(
        (rib.profile().len(), rib.wall(), rib.flip()),
        (1, pm_features::ThinWall::Symmetric(6.0), false)
    );
    // Where the old rib kept the other side, the new one grows there, and that side is open.
    let mut features = mid_block(&BRACKET);
    features.push(lines_sketch("F3", &[[[8.0, 40.0], [50.0, 8.0]]], &[]));
    features.push(old_rib(6.0, json!([{"at": [29, 24, 0], "inside": [33, 28, 0]}])));
    let open = translate(features).expect("translated");
    assert!(ribs(&open)[0].flip());
    assert!(matches!(
        open.result,
        Err(FeatureFailure {
            error: pm_features::FeatureError::Parameter(pm_features::ParameterError::RibOpen(_)),
            ..
        })
    ));
}

#[test]
fn old_chains_that_grow_to_different_sides_are_two_ribs() {
    // A frame 60 by 40 with a wall of 2: a line across at y = 15 grows down to the floor, one at y = 30 up to the
    // ceiling; both run along +x, so their new front lies below them.
    let outer = [[-30.0, 0.0], [30.0, 0.0], [30.0, 40.0], [-30.0, 40.0]];
    let inner = [[-28.0, 2.0], [28.0, 2.0], [28.0, 38.0], [-28.0, 38.0]];
    let mut features = mid_block(&outer);
    // The inner rectangle cuts the frame out of the box.
    features.push(json!({
        "id": "F5", "type": "sketch", "plane": {"kind": "std", "id": "front"},
        "points": inner.iter().enumerate().map(|(k, c)| json!({"id": format!("q{k}"), "x": c[0], "y": c[1]}))
            .collect::<Vec<_>>(),
        "entities": (0..4).map(|k| json!({"id": format!("f{k}"), "type": "line", "p1": format!("q{k}"),
            "p2": format!("q{}", (k + 1) % 4)})).collect::<Vec<_>>(),
        "constraints": []
    }));
    features.push(json!({"id": "F6", "type": "extrude", "op": "cut", "end": "mid", "depth": 40, "sketch": "F5"}));
    features.push(lines_sketch(
        "F3",
        &[[[-28.0, 15.0], [28.0, 15.0]], [[-28.0, 30.0], [28.0, 30.0]]],
        &[],
    ));
    let located = json!([{"at": [0, 15, 0], "inside": [0, 10, 0]}, {"at": [0, 30, 0], "inside": [0, 34, 0]}]);
    features.push(old_rib(2.0, located));
    let frame = translate(features).expect("translated");
    assert!(frame.result.is_ok(), "{:?}", frame.result);
    let flips: Vec<bool> = ribs(&frame).iter().map(|r| r.flip()).collect();
    assert_eq!(flips, [false, true], "the rib that grows to its front first");
    let walls = 60.0 * 40.0 - 56.0 * 36.0;
    assert_volumes(
        &frame,
        &[(walls + 56.0 * 13.0 * 2.0 / 40.0 + 56.0 * 8.0 * 2.0 / 40.0) * 40.0],
    );
}

#[test]
fn an_old_rib_the_file_does_not_locate_is_not_translated() {
    let rib_of = |located: Value| {
        let mut features = mid_block(&BRACKET);
        features.push(lines_sketch("F3", &[[[8.0, 40.0], [50.0, 8.0]]], &[]));
        features.push(json!({"id": "F4", "type": "rib", "sketch": "F3", "thickness": 6, "located": located}));
        translate(features)
    };
    // No block, a block without the chain, and a point inside on the chain.
    for located in [
        Value::Null,
        json!({"ribs": []}),
        json!({"ribs": [{"at": [29, 24, 0], "inside": [29, 24, 0]}]}),
    ] {
        assert!(
            matches!(rib_of(located.clone()), Err(TranslationError::Unresolved(_))),
            "{located}"
        );
    }
    // A sketch of closed chains only.
    let mut features = mid_block(&BRACKET);
    features.push(lines_sketch("F3", &[], &[([30.0, 30.0], 2.0)]));
    features.push(old_rib(6.0, json!([])));
    assert!(matches!(translate(features), Err(TranslationError::Unresolved(_))));
}

/// The old freeform `F3` of the top of the box, of degree `degree` and one span in both directions, with the entries
/// `edits`, the old edge conditions `edges` and the corners `corners` of its old net (none: not located).
fn old_freeform(degree: u32, edits: Value, edges: Value, corners: Option<Value>) -> Value {
    let mut located = sides_located(0.0);
    if let Some(corners) = corners {
        located["freeform"] = json!({"F2.C1": {"corners": corners}});
    }
    json!({
        "id": "F3", "type": "freeform", "faces": ["F2.C1"], "degreeU": degree, "degreeV": degree, "spansU": 1,
        "spansV": 1, "useTolerance": false, "tolerance": 0.01, "extend": 0, "shrink": true, "direction": null,
        "edges": edges, "edits": edits, "num": 1, "located": located
    })
}

/// The Freeform at `at` of a translation and the report it put into the state after it.
fn freeform_at(translation: &Translated, at: usize) -> (&pm_features::FreeformFeature, &FreeformFeatureReport) {
    let part = &translation.part;
    let Feature::Freeform(freeform) = &part.features()[at] else {
        panic!("a freeform");
    };
    let report = part
        .state_after(at)
        .and_then(pm_features::State::freeform)
        .expect("a regenerated freeform");
    (freeform, report)
}

/// The middles of the edges of the translated Freeform at `at` whose condition is `condition`, in the state before it.
fn edges_held(translation: &Translated, at: usize, condition: Option<Continuity>) -> Vec<Vec3> {
    let Feature::Freeform(freeform) = &translation.part.features()[at] else {
        panic!("a freeform");
    };
    let state = translation.part.state_before(at).expect("computed");
    freeform
        .parameters()
        .edges
        .iter()
        .filter(|e| e.condition == condition)
        .map(|e| match state.locate(e.edge.name()) {
            Some(pm_features::Located::Edge(edge)) => state.world().edge(edge).middle(),
            other => panic!("an edge, not {other:?}"),
        })
        .collect()
}

#[test]
fn an_old_rebuild_face_holds_every_edge_by_the_old_default_and_keeps_the_box() {
    let mut features = block();
    features.push(old_freeform(5, json!([]), json!([]), None));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let (freeform, _) = freeform_at(&translation, 2);
    // Four edges at right angles: every one G0, written out.
    assert_eq!(freeform.parameters().edges.len(), 4);
    assert_eq!(edges_held(&translation, 2, Some(Continuity::G0)).len(), 4);
    assert!(freeform.parameters().direction.is_none());
    assert_volumes(&translation, &[1000.0]);
}

#[test]
fn the_old_default_holds_a_tangent_edge_g1_and_leaves_an_open_one_free() {
    // A sheet of a line and an arc tangent to it, the arc rebuilt.
    let sketch = json!({
        "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
        "points": [{"id": "p1", "x": 0, "y": 0}, {"id": "p2", "x": 10, "y": 0}, {"id": "c", "x": 10, "y": 5},
                   {"id": "p3", "x": 15, "y": 5}],
        "entities": [{"id": "e1", "type": "line", "p1": "p1", "p2": "p2"},
                     {"id": "e2", "type": "arc", "c": "c", "p1": "p2", "p2": "p3"}],
        "constraints": [], "located": null
    });
    let sheet = json!({"id": "F2", "type": "surfaceExtrude", "sketch": "F1", "end": "blind", "depth": 10});
    let half = std::f64::consts::FRAC_1_SQRT_2;
    let freeform = json!({
        "id": "F3", "type": "freeform", "faces": ["F2.S.e2"], "edits": [],
        "located": {"faces": {"F2.S.e2": [{"at": [10.0 + 5.0 * half, 5.0 - 5.0 * half, 5.0],
                                           "normal": [half, -half, 0.0]}]}}
    });
    let translation = translate(vec![sketch, sheet, freeform]).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    // The line the arc leaves tangentially, at (10, 0) from z 0 to 10, G1; the rest of the rim free.
    let tangent = edges_held(&translation, 2, Some(Continuity::G1));
    assert_eq!(tangent.len(), 1, "{tangent:?}");
    assert!(tangent[0].coincides(Vec3::new(10.0, 0.0, 5.0), 1e-9), "{tangent:?}");
    assert_eq!(edges_held(&translation, 2, None).len(), 3);
}

#[test]
fn an_old_edge_condition_replaces_the_old_default_of_its_edge() {
    let mut features = block();
    let edge = json!([{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5], "continuity": "G1"}]);
    features.push(old_freeform(5, json!([]), edge, None));
    let translation = translate(features).expect("translated");
    let g1 = edges_held(&translation, 2, Some(Continuity::G1));
    assert_eq!(g1.len(), 1);
    assert!(g1[0].coincides(Vec3::new(10.0, 0.0, 5.0), 1e-9), "{g1:?}");
    assert_eq!(edges_held(&translation, 2, Some(Continuity::G0)).len(), 3);
}

/// The corners of the top of the box, (0, 0) to (20, 10) at z 5, as `[x, y]`.
const TOP: [[f64; 2]; 4] = [[0.0, 0.0], [20.0, 0.0], [20.0, 10.0], [0.0, 10.0]];

/// The old nets of the top of the box: per net its corners (0, 0), (n, 0), (0, m), (n, m), as indices into [`TOP`].
/// Along the loop of the top; against it along u; across, against the normal; across, with it.
const OLD_NETS: [[usize; 4]; 4] = [[0, 1, 3, 2], [1, 0, 2, 3], [0, 3, 1, 2], [1, 2, 0, 3]];

/// A corner of [`TOP`] in space.
fn top(k: usize) -> Vec3 {
    Vec3::new(TOP[k][0], TOP[k][1], 5.0)
}

/// The corners of the old net `net` of [`OLD_NETS`] as the block `located` gives them.
fn net_corners(net: [usize; 4]) -> Value {
    json!(net.map(|k| [TOP[k][0], TOP[k][1], 5.0]))
}

#[test]
fn an_old_entry_moves_the_control_point_it_named_on_the_old_net_along_the_old_axes() {
    for net in OLD_NETS {
        let [o00, on0, o0m, _] = net.map(top);
        let mut features = block();
        let edits = json!([{"points": [[1, 2]], "of": [4, 4], "frame": "surface", "dx": 1, "dy": 2, "dz": 3}]);
        features.push(old_freeform(3, edits, json!([]), Some(net_corners(net))));
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{net:?}: {:?}", translation.result);
        let (freeform, report) = freeform_at(&translation, 2);
        let entry = &freeform.parameters().edits[0];
        let [i, j] = entry.points[0];
        let node = i * 4 + j;
        let base = &report.report.faces[0].base;
        // The control point of the old net: a third along its u and two thirds along its v, as the plane lays it.
        let old_place = o00 + (on0 - o00) * (1.0 / 3.0) + (o0m - o00) * (2.0 / 3.0);
        assert!(
            base.points()[node].coincides(old_place, 1e-9),
            "{net:?}: {:?}",
            base.points()[node]
        );
        // The offset along the old u, v and the normal of the top.
        let [x, y, n] = report.frames[0][node];
        let moved = x * entry.offset.x + y * entry.offset.y + n * entry.offset.z;
        let (u, v) = (
            (on0 - o00).normalized().expect("u"),
            (o0m - o00).normalized().expect("v"),
        );
        let expected = u + v * 2.0 + Vec3::Z * 3.0;
        assert!(
            moved.coincides(expected, 1e-9),
            "{net:?}: {moved:?} instead of {expected:?}"
        );
    }
}

#[test]
fn an_old_entry_in_the_world_moves_the_old_control_point_by_its_offset() {
    // The middle control point of the 3 × 3 net raised by 2: the top bulges by 2 · 200 · (1/3)², whichever way the
    // old net ran.
    for net in OLD_NETS {
        let mut features = block();
        let edits = json!([{"points": [[1, 1]], "of": [3, 3], "frame": "world", "dx": 0, "dy": 0, "dz": 2}]);
        features.push(old_freeform(2, edits, json!([]), Some(net_corners(net))));
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{net:?}: {:?}", translation.result);
        assert_volumes(&translation, &[1000.0 + 2.0 * 200.0 / 9.0]);
    }
}

#[test]
fn an_old_entry_in_the_frame_of_a_standard_plane_moves_along_the_old_axes_of_that_plane() {
    // The old standard frames: front x-y, top x and −z about the normal +y, right −z and y about the normal +x.
    for (id, old) in [
        ("front", [Vec3::X, Vec3::Y, Vec3::Z]),
        ("top", [Vec3::X, -Vec3::Z, Vec3::Y]),
        ("right", [-Vec3::Z, Vec3::Y, Vec3::X]),
    ] {
        let mut features = block();
        let edits = json!([{"points": [[1, 1]], "of": [3, 3], "frame": "plane", "plane": {"kind": "std", "id": id},
                            "dx": 1, "dy": 2, "dz": 3}]);
        features.push(old_freeform(2, edits, json!([]), Some(net_corners(OLD_NETS[0]))));
        let translation = translate(features).expect("translated");
        let (freeform, report) = freeform_at(&translation, 2);
        let offset = freeform.parameters().edits[0].offset;
        let [x, y, n] = report.axes[0].expect("the axes of a plane");
        let moved = x * offset.x + y * offset.y + n * offset.z;
        let expected = old[0] + old[1] * 2.0 + old[2] * 3.0;
        assert!(
            moved.coincides(expected, 1e-12),
            "{id}: {moved:?} instead of {expected:?}"
        );
    }
}

#[test]
fn the_expressions_of_an_old_entry_follow_its_axes_with_the_sign_they_take() {
    // The old net against the loop along u: dx becomes −dx; dz and the falloff keep their expressions.
    let mut features = block();
    let edits = json!([{"points": [[1, 1]], "of": [3, 3], "frame": "surface", "dx": "=a", "dy": 0, "dz": "=back",
                        "proportional": "=r"}]);
    features.push(old_freeform(2, edits, json!([]), Some(net_corners(OLD_NETS[1]))));
    let variables = json!([{"name": "a", "expr": "1"}, {"name": "back", "expr": "2"}, {"name": "r", "expr": "1.5"}]);
    let translation = translate_with(variables, features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let (freeform, _) = freeform_at(&translation, 2);
    assert_eq!(freeform.parameters().edits[0].offset, Vec3::new(-1.0, 0.0, 2.0));
    assert_eq!(freeform.parameters().edits[0].radius, 1.5);
    assert_eq!(
        drivers(&translation, 2),
        [
            (FeatureParameter::MoveOffset(0, Coordinate::X), "-(a)".to_string()),
            (FeatureParameter::MoveOffset(0, Coordinate::Z), "back".to_string()),
            (FeatureParameter::MoveRadius(0), "r".to_string()),
        ]
    );
}

#[test]
fn an_old_freeform_the_kernel_lacks_or_the_file_does_not_locate_is_not_translated() {
    let entry = json!([{"points": [[1, 1]], "of": [3, 3], "frame": "world", "dz": 1}]);
    let with = |change: &dyn Fn(&mut Value)| {
        let mut freeform = old_freeform(2, entry.clone(), json!([]), Some(net_corners(OLD_NETS[0])));
        change(&mut freeform);
        let mut features = block();
        features.push(freeform);
        translate_with(json!([{"name": "d", "expr": "2"}]), features).map(|_| ())
    };
    let unsupported = |result: Result<(), TranslationError>, what: &str| {
        assert!(
            matches!(&result, Err(TranslationError::Unsupported(_))),
            "{what}: {result:?}"
        );
    };
    assert!(with(&|_| ()).is_ok());
    unsupported(with(&|f| f["useTolerance"] = json!(true)), "spans by a tolerance");
    unsupported(with(&|f| f["extend"] = json!(10)), "an extension");
    unsupported(with(&|f| f["shrink"] = json!(false)), "the domain of the surface");
    unsupported(with(&|f| f["degreeU"] = json!("=d")), "an expression at a degree");
    let face_plane = |f: &mut Value| {
        f["edits"][0]["frame"] = json!("plane");
        f["edits"][0]["plane"] = json!({"kind": "face", "id": "F2.C1"});
    };
    unsupported(with(&face_plane), "the frame of a face");
    unsupported(
        with(&|f| f["faces"] = json!(["F2.C1", "F2.S.e1"])),
        "entries on two faces",
    );
    // Corners a millimetre off those of the face: an old net laid by a box.
    let off = json!(OLD_NETS[0].map(|k| [TOP[k][0] + 1.0, TOP[k][1], 5.0]));
    unsupported(
        with(&|f| f["located"]["freeform"]["F2.C1"]["corners"] = off.clone()),
        "a net off the corners",
    );
    // No corners: not located.
    let result = with(&|f| f["located"]["freeform"] = Value::Null);
    assert!(matches!(&result, Err(TranslationError::Unresolved(_))), "{result:?}");
    // A point outside the net, a frame plane without a plane.
    for change in [
        &(|f: &mut Value| f["edits"][0]["points"] = json!([[3, 0]])) as &dyn Fn(&mut Value),
        &|f: &mut Value| f["edits"][0]["frame"] = json!("plane"),
    ] {
        let result = with(change);
        assert!(matches!(&result, Err(TranslationError::Malformed(_))), "{result:?}");
    }
}

#[test]
fn the_space_of_an_old_entry_is_its_net_at_the_degree_of_the_feature_or_below() {
    let space = |degree, spans| NetSpace { degree, spans };
    assert_eq!(freeform::old_space([5, 5], [7, 8]), space([5, 5], [2, 3]));
    assert_eq!(freeform::old_space([5, 5], [6, 6]), space([5, 5], [1, 1]));
    // At most as many control points as the degree: one span of the degree they give.
    assert_eq!(freeform::old_space([5, 2], [3, 3]), space([2, 2], [1, 1]));
}

/// The old box hollowed open at its top with walls of 1 (`F3`): a tray whose rim is the ring of 20 × 10 outside and
/// 18 × 8 inside at z = 5, of volume 1000 − 18 · 8 · 4 = 424.
fn tray() -> Vec<Value> {
    let mut features = block();
    features.push(json!({
        "id": "F3", "type": "shell", "faces": ["F2.C1"], "thickness": 1, "located": top_located()
    }));
    features
}

/// The old references to the four inner edges of the rim of [`tray`], between the rim `F3.rim` and its inner walls.
fn inner_edges() -> Value {
    json!([
        {"faces": ["F3.rim", "F3.w1"], "at": [10, 1, 5]}, {"faces": ["F3.rim", "F3.w2"], "at": [19, 5, 5]},
        {"faces": ["F3.rim", "F3.w3"], "at": [10, 9, 5]}, {"faces": ["F3.rim", "F3.w4"], "at": [1, 5, 5]}
    ])
}

/// The located block of an old lip that names the rim of [`tray`], `F3.rim`, by a point of it.
fn rim_located() -> Value {
    json!({"faces": {"F3.rim": [{"name": "F3.rim", "at": [10, 0.5, 5], "normal": [0, 0, 1]}]}})
}

#[test]
fn an_old_lip_or_groove_on_the_inner_edges_of_a_rim_raises_or_sinks_its_band() {
    // Width 0.5, height 1 on the four inner edges: the band between 18 × 8 and 19 × 9, (171 − 144) · 1 = 27. Without a
    // kind a lip; the width driven by its expression.
    for (kind, volume) in [(Value::Null, 424.0 + 27.0), (json!("groove"), 424.0 - 27.0)] {
        let mut features = tray();
        features.push(json!({
            "id": "F4", "type": "lip", "kind": kind, "faces": ["F3.rim"], "edges": inner_edges(),
            "width": "=w", "height": 1, "located": rim_located()
        }));
        let variables = json!([{"name": "w", "expr": "0.5"}]);
        let translation = translate_with(variables, features).expect("translated");
        assert!(translation.result.is_ok(), "{kind}: {:?}", translation.result);
        let Feature::Lip(lip) = &translation.part.features()[3] else {
            panic!("a lip");
        };
        assert_eq!((lip.rim().len(), lip.edges().len(), lip.propagate()), (1, 4, true));
        assert_eq!(drivers(&translation, 3), [(FeatureParameter::Width, "w".to_string())]);
        assert_volumes(&translation, &[volume]);
    }
}

#[test]
fn an_old_lip_without_rim_faces_takes_the_one_planar_face_beside_each_edge() {
    // The disc of radius 5, 5 high: the edge of its top lies between the plane and the cylinder, so the top is the rim.
    // A lip of width 1 and height 2 along it: the ring between the radii 4 and 5, π · (25 − 16) · 2.
    let features = vec![
        json!({
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": "front"},
            "points": [{"id": "c", "x": 0, "y": 0}], "entities": [{"id": "e1", "type": "circle", "c": "c", "r": 5}],
            "constraints": []
        }),
        json!({"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": 5, "sketch": "F1"}),
        json!({
            "id": "F3", "type": "lip", "faces": [], "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [5, 0, 5]}],
            "width": 1, "height": 2
        }),
    ];
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let Feature::Lip(lip) = &translation.part.features()[2] else {
        panic!("a lip");
    };
    assert_eq!(lip.rim().len(), 1, "the top");
    let disc = std::f64::consts::PI * 25.0 * 5.0;
    assert_volumes(&translation, &[disc + std::f64::consts::PI * 9.0 * 2.0]);
}

#[test]
fn an_old_lip_without_a_width_or_an_edge_fails_as_it_failed() {
    // No width: 0, which the kernel refuses as a length that is not positive; no edge: no edge of a chain.
    for (edges, width, refused) in [
        (inner_edges(), Value::Null, "LengthNotPositive"),
        (json!([]), json!(1), "NoEdges"),
    ] {
        let mut features = tray();
        features.push(json!({
            "id": "F4", "type": "lip", "faces": ["F3.rim"], "edges": edges, "width": width, "height": 1,
            "located": rim_located()
        }));
        let translation = translate(features).expect("translated");
        let error = translation.result.as_ref().map_err(|failure| &failure.error);
        let parameter = match error {
            Err(pm_features::FeatureError::Parameter(parameter)) => format!("{parameter:?}"),
            other => panic!("{refused}: {other:?}"),
        };
        assert!(parameter.starts_with(refused), "{parameter}");
    }
}

/// The old surface extrude `F3` of `curves`, blind by 3, with the fields of `extra` beside.
fn curves_extrude(curves: Value, extra: Value) -> Value {
    let mut feature = json!({"id": "F3", "type": "surfaceExtrude", "curves": curves, "end": "blind", "depth": 3});
    for (key, value) in extra.as_object().expect("fields").iter() {
        feature[key] = value.clone();
    }
    feature
}

/// The upper edge of the old box at the side of the sketch line `line`, by its middle `at`.
fn upper_edge(line: &str, at: [f64; 3]) -> Value {
    json!({"kind": "edge", "faces": ["F2.C1", format!("F2.S.{line}")], "at": at})
}

/// The four upper edges of the old box.
fn upper_edges() -> Value {
    json!([
        upper_edge("e1", [10.0, 0.0, 5.0]),
        upper_edge("e2", [20.0, 5.0, 5.0]),
        upper_edge("e3", [10.0, 10.0, 5.0]),
        upper_edge("e4", [0.0, 5.0, 5.0])
    ])
}

/// The lowest and the highest z of the vertices of the last body of a translation, a sheet.
fn sheet_heights(translation: &Translated) -> (f64, f64) {
    let state = translation.part.current();
    let last = *state.bodies().last().expect("a body");
    let heights: Vec<f64> = state.world().body(last).vertices().map(|v| v.point().z).collect();
    let lowest = heights.iter().copied().fold(f64::INFINITY, f64::min);
    let highest = heights.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    (lowest, highest)
}

/// True if `a` and `b` are the same pair of heights.
fn same_heights(a: (f64, f64), b: (f64, f64)) -> bool {
    (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9
}

#[test]
fn an_old_extrude_of_an_edge_along_an_axis_goes_its_way_and_flip_turns_it() {
    for (flip, expected) in [(false, (5.0, 8.0)), (true, (2.0, 5.0))] {
        let mut features = block();
        let up = json!({"direction": {"kind": "axis", "axis": "z"}, "flip": flip});
        features.push(curves_extrude(json!([upper_edge("e1", [10.0, 0.0, 5.0])]), up));
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result);
        let Feature::Extrude(extrude) = &translation.part.features()[2] else {
            panic!("an Extrude");
        };
        // The trial that tells the kernel's direction draws no number of its own.
        assert_eq!(translation.part.features()[2].name().to_text(), "Extrude 2");
        assert_eq!(
            extrude.direction(),
            Some(&pm_features::AxisChoice::Base(pm_features::BaseAxis::Z))
        );
        assert!(same_heights(sheet_heights(&translation), expected), "{flip}");
    }
}

#[test]
fn an_old_extrude_of_edges_without_a_direction_goes_along_its_located_direction() {
    for (located, expected) in [([0.0, 0.0, 1.0], (5.0, 8.0)), ([0.0, 0.0, -1.0], (2.0, 5.0))] {
        let mut features = block();
        let along = json!({"located": {"direction": located}});
        features.push(curves_extrude(upper_edges(), along));
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result);
        assert!(same_heights(sheet_heights(&translation), expected), "{located:?}");
    }
    // Without its located direction the side of the old extrusion is not known.
    let mut features = block();
    features.push(curves_extrude(upper_edges(), json!({})));
    assert!(matches!(translate(features), Err(TranslationError::Unresolved(_))));
}

#[test]
fn an_old_extrude_of_edges_up_to_a_point_ends_at_the_plane_through_it() {
    let mut features = block();
    let down = json!({
        "located": {"direction": [0.0, 0.0, -1.0]},
        "end": "upToPoint", "point": {"kind": "sketchPoint", "sketch": "F1", "point": "p1"}
    });
    features.push(curves_extrude(upper_edges(), down));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert!(same_heights(sheet_heights(&translation), (0.0, 5.0)));
}

#[test]
fn an_old_vertex_is_the_vertex_at_its_located_point_where_the_point_of_its_reference_is_stale() {
    // The point of the reference lies far off the part; the old regeneration resolved it to the corner at the origin.
    let to = |point: Value| {
        let mut features = block();
        let down = json!({"located": {"direction": [0.0, 0.0, -1.0]}, "end": "upToPoint", "point": point});
        features.push(curves_extrude(upper_edges(), down));
        translate(features)
    };
    let located = to(json!({"kind": "vertex", "at": [50, 50, 50], "vertex": [0, 0, 0]})).expect("translated");
    assert!(located.result.is_ok(), "{:?}", located.result);
    assert!(same_heights(sheet_heights(&located), (0.0, 5.0)));
    // Without the located point the stale one finds no vertex.
    assert!(matches!(
        to(json!({"kind": "vertex", "at": [50, 50, 50]})).map(|_| ()),
        Err(TranslationError::Unresolved(what)) if what.contains("no vertex")
    ));
}

#[test]
fn an_old_extrude_of_a_curve_feature_goes_along_its_located_direction() {
    let mut features = edited_spline(json!([]));
    let up = json!({"located": {"direction": [0.0, 0.0, 1.0]}});
    features.push(curves_extrude(json!([{"kind": "curve", "id": "F2"}]), up));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert!(same_heights(sheet_heights(&translation), (0.0, 3.0)));
}

#[test]
fn an_old_extrude_of_mixed_curves_or_with_a_draft_is_unsupported() {
    let line = json!({"kind": "sketchCurve", "sketch": "F1", "entity": "e1"});
    let mut mixed = block();
    let located = json!({"located": {"direction": [0.0, 0.0, 1.0]}});
    mixed.push(curves_extrude(
        json!([line, upper_edge("e3", [10.0, 10.0, 5.0])]),
        located.clone(),
    ));
    assert!(matches!(translate(mixed), Err(TranslationError::Unsupported(_))));
    let mut drafted = block();
    let draft = json!({"located": {"direction": [0.0, 0.0, 1.0]}, "draft": 5});
    drafted.push(curves_extrude(upper_edges(), draft));
    assert!(matches!(translate(drafted), Err(TranslationError::Unsupported(_))));
}

#[test]
fn an_old_extrude_of_edges_along_a_sketch_line_goes_from_its_first_point_to_its_second() {
    // A line of a sketch on the old right plane, whose x runs along -z in the world, from (0, 0) to (-1, 0): along +z;
    // reversed, from (-1, 0) to (0, 0).
    for (from, to, expected) in [("q1", "q2", (5.0, 8.0)), ("q2", "q1", (2.0, 5.0))] {
        let mut features = block();
        features.insert(
            2,
            json!({
                "id": "F4", "type": "sketch", "plane": {"kind": "std", "id": "right"},
                "points": [{"id": "q1", "x": 0, "y": 0}, {"id": "q2", "x": -1, "y": 0}],
                "entities": [{"id": "l", "type": "line", "p1": from, "p2": to}],
                "constraints": []
            }),
        );
        let along = json!({"direction": {"kind": "sketchLine", "sketch": "F4", "entity": "l"}});
        features.push(curves_extrude(upper_edges(), along));
        let translation = translate(features).expect("translated");
        assert!(translation.result.is_ok(), "{:?}", translation.result);
        assert!(same_heights(sheet_heights(&translation), expected), "{from} {to}");
    }
}

#[test]
fn an_old_extrude_of_edges_along_a_picked_direction_up_to_an_object_is_unsupported() {
    let mut features = block();
    let up_to = json!({
        "direction": {"kind": "axis", "axis": "z"},
        "end": "upToPoint", "point": {"kind": "sketchPoint", "sketch": "F1", "point": "p1"}
    });
    features.push(curves_extrude(upper_edges(), up_to));
    assert!(matches!(translate(features), Err(TranslationError::Unsupported(_))));
}

#[test]
fn an_old_offset_start_of_an_extrude_of_edges_moves_them_along_the_old_normal_without_its_flip() {
    // The old normal of the upper edges is +z; the extrusion went down (`flip`), from 2 above the edges by 3.
    let mut features = block();
    let down = json!({
        "located": {"direction": [0.0, 0.0, -1.0]}, "flip": true,
        "from": {"kind": "offset", "offset": 2}
    });
    features.push(curves_extrude(upper_edges(), down));
    let translation = translate(features).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert!(same_heights(sheet_heights(&translation), (4.0, 7.0)));
}

/// The old fillet `id` of the edge between the top of the box and the side of `e1`, of `radius`.
fn top_fillet(id: &str, radius: f64) -> Value {
    json!({
        "id": id, "type": "fillet", "radius": radius,
        "edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]
    })
}

/// The volume the round of radius 1 of [`top_fillet`] takes off the box: the corner of 1 × 1 less a quarter of the
/// disc of radius 1, along the edge of 20.
const ROUND_REMOVED: f64 = (1.0 - std::f64::consts::FRAC_PI_4) * 20.0;

/// Translates the old part of `features` with `rollback` features before its rollback, as the file has it.
fn translate_whole(features: Vec<Value>, rollback: Value) -> Translation {
    let mut document = located_part(json!([]), features);
    document["rollback"] = rollback;
    translate_part(&document.to_string(), Arc::new(NoBugs)).expect("a located part")
}

/// The volumes of the bodies of the last state of `part`, sorted.
fn part_volumes(part: &Part) -> Vec<f64> {
    let translated = Translated {
        part: part.clone(),
        result: Ok(()),
        notes: Vec::new(),
    };
    volumes(&translated)
}

#[test]
fn a_translation_stops_before_the_first_feature_that_is_not_translated() {
    let mut features = block();
    features.push(json!({"id": "F3", "type": "dome", "name": "Cap", "faces": ["F2.C1"], "height": 1}));
    features.push(top_fillet("F4", 1.0));
    let translation = translate_whole(features, Value::Null);
    let End::Stopped(stop) = &translation.end else {
        panic!("stopped at the dome");
    };
    assert_eq!((stop.position, stop.id.as_str(), stop.left), (2, "F3", 1));
    assert_eq!(stop.label.as_deref(), Some("Cap"));
    assert!(matches!(
        stop.cause,
        Cause::NotTranslated(TranslationError::Unsupported(_))
    ));
    // The part is the box of the two features before it, computed; the fillet behind it is not translated.
    assert_eq!(translation.part.features().len(), 2);
    assert_eq!(translation.part.first_uncomputed(), None);
    assert_eq!(translation.part.hidden(), [translation.part.features()[0].name()]);
    let volumes = part_volumes(&translation.part);
    assert!((volumes[0] - 1000.0).abs() < 1e-6, "{volumes:?}");
    // A feature the file gives no type stops the translation as one that is malformed, at its place.
    let mut features = block();
    features.push(json!({"id": "F3"}));
    let End::Stopped(stop) = translate_whole(features, Value::Null).end else {
        panic!("stopped at the feature without a type");
    };
    assert_eq!((stop.position, stop.left), (2, 0));
    assert!(matches!(
        stop.cause,
        Cause::NotTranslated(TranslationError::Malformed(_))
    ));
}

#[test]
fn a_feature_of_the_kernel_that_fails_stays_in_the_part_and_ends_the_translation() {
    // A round of 100 on the box of 20 × 10 × 5: the kernel refuses it.
    let mut features = block();
    features.push(top_fillet("F3", 100.0));
    features.push(top_fillet("F4", 1.0));
    let translation = translate_whole(features, Value::Null);
    let End::Stopped(stop) = &translation.end else {
        panic!("stopped at the round that fails");
    };
    assert_eq!((stop.position, stop.id.as_str(), stop.left), (2, "F3", 1));
    let Cause::Failed(failure) = &stop.cause else {
        panic!("a failure of the kernel, got {:?}", stop.cause);
    };
    assert_eq!(failure.feature, 2);
    // The round is the last feature of the part, not computed; the box before it is.
    assert_eq!(kinds_of(&translation.part), ["Sketch", "Extrude", "Fillet"]);
    assert_eq!(translation.part.first_uncomputed(), Some(2));
}

/// The kinds of the features of `part`, by the token of their names.
fn kinds_of(part: &Part) -> Vec<String> {
    part.features()
        .iter()
        .map(|f| f.name().to_text().split(' ').next().unwrap_or_default().to_string())
        .collect()
}

#[test]
fn a_suppressed_feature_is_translated_suppressed_or_left_out_where_it_is_not_translated() {
    // The suppressed round is in the part, suppressed: the round after it rounds the same edge.
    let mut suppressed = top_fillet("F3", 2.0);
    suppressed["suppressed"] = json!(true);
    let mut features = block();
    features.push(suppressed.clone());
    features.push(top_fillet("F4", 1.0));
    let translation = translate_whole(features, Value::Null);
    assert!(matches!(translation.end, End::Complete));
    let part = &translation.part;
    assert_eq!(kinds_of(part), ["Sketch", "Extrude", "Fillet", "Fillet"]);
    assert!(part.features()[2].header().is_suppressed() && !part.features()[3].header().is_suppressed());
    let volumes = part_volumes(part);
    assert!((volumes[0] - (1000.0 - ROUND_REMOVED)).abs() < 1e-6, "{volumes:?}");
    // As the last feature it is suppressed too: it did nothing in the old part.
    let mut features = block();
    features.push(suppressed);
    let translation = translate_whole(features, Value::Null);
    assert!(matches!(translation.end, End::Complete));
    assert!(translation.part.features()[2].header().is_suppressed());
    // One that is not translated is left out with a note, and the translation goes on.
    let mut features = block();
    features.push(json!({"id": "F3", "type": "dome", "suppressed": true, "faces": ["F2.C1"], "height": 1}));
    features.push(top_fillet("F4", 1.0));
    let translation = translate_whole(features, Value::Null);
    assert!(matches!(translation.end, End::Complete));
    assert_eq!(kinds_of(&translation.part), ["Sketch", "Extrude", "Fillet"]);
    assert!(
        translation.notes.iter().any(|note| note.contains("F3")),
        "{:?}",
        translation.notes
    );
}

#[test]
fn the_features_behind_the_rollback_are_translated_and_the_part_keeps_the_rollback() {
    let mut features = block();
    features.push(top_fillet("F3", 1.0));
    let translation = translate_whole(features, json!(2));
    assert!(matches!(translation.end, End::Complete));
    let mut part = translation.part;
    assert_eq!(kinds_of(&part), ["Sketch", "Extrude", "Fillet"]);
    assert_eq!(part.rollback(), 2);
    // Before the rollback the box, rolled forward the round the file holds behind it.
    let volumes = part_volumes(&part);
    assert!((volumes[0] - 1000.0).abs() < 1e-6, "{volumes:?}");
    part.set_rollback(3);
    part.update().expect("the round builds");
    let volumes = part_volumes(&part);
    assert!((volumes[0] - (1000.0 - ROUND_REMOVED)).abs() < 1e-6, "{volumes:?}");
    // A rollback at the end, or none, leaves the marker behind every feature.
    for rollback in [json!(3), Value::Null] {
        let mut features = block();
        features.push(top_fillet("F3", 1.0));
        assert_eq!(translate_whole(features, rollback).part.rollback(), 3);
    }
}

#[test]
fn a_file_that_is_not_located_or_no_part_is_refused_as_a_whole() {
    let translate = |document: &Value| translate_part(&document.to_string(), Arc::new(NoBugs)).map(|_| ());
    // As the earlier application saved it: without the marker.
    let mut saved = located_part(json!([]), block());
    saved.as_object_mut().expect("an object").remove("located");
    assert_eq!(translate(&saved), Err(TranslationError::NotLocated));
    // A feature's block of the same key is no marker of the file.
    saved["located"] = Value::Null;
    assert_eq!(translate(&saved), Err(TranslationError::NotLocated));
    // Located as another version.
    let mut later = located_part(json!([]), block());
    later["located"]["version"] = json!(document::LOCATED_VERSION + 1);
    assert!(matches!(translate(&later), Err(TranslationError::Unsupported(_))));
    // An assembly, and a located file without its kind.
    let mut assembly = located_part(json!([]), Vec::new());
    assembly["kind"] = json!("assembly");
    assert!(matches!(translate(&assembly), Err(TranslationError::Malformed(_))));
    assembly.as_object_mut().expect("an object").remove("kind");
    assert!(matches!(translate(&assembly), Err(TranslationError::Malformed(_))));
    // The kind as the reader of the file gives it.
    assert_eq!(document_kind(&located_part(json!([]), block())), Ok(DocumentKind::Part));
}

/// The old sketch `id` on the old front plane of the rectangles `corners`, each from its lower left to its upper
/// right corner.
fn rectangles(id: &str, corners: &[[f64; 4]]) -> Value {
    let mut points = Vec::new();
    let mut entities = Vec::new();
    for (k, [x0, y0, x1, y1]) in corners.iter().enumerate() {
        let ids: Vec<String> = (0..4).map(|i| format!("p{k}_{i}")).collect();
        for (pid, (x, y)) in ids.iter().zip([(x0, y0), (x1, y0), (x1, y1), (x0, y1)]) {
            points.push(json!({"id": pid, "x": x, "y": y}));
        }
        for i in 0..4 {
            entities.push(json!({"id": format!("e{k}_{i}"), "type": "line", "p1": ids[i], "p2": ids[(i + 1) % 4]}));
        }
    }
    json!({
        "id": id, "type": "sketch", "plane": {"kind": "std", "id": "front"},
        "points": points, "entities": entities, "constraints": []
    })
}

/// The old extrude `id` of the profile of the sketch `sketch` by 8, as the operation `op` on the solid.
fn tool_extrude(id: &str, op: &str, sketch: &str) -> Value {
    json!({"id": id, "type": "extrude", "op": op, "end": "blind", "depth": 8, "sketch": sketch})
}

#[test]
fn an_added_tool_that_touches_nothing_is_a_body_of_its_own_and_a_cut_that_removes_nothing_is_suppressed() {
    // Every tool apart from the box: the feature makes a new body, as the old solid held a second lump.
    let mut features = block();
    features.push(rectangles("F3", &[[100.0, 0.0, 120.0, 10.0]]));
    features.push(tool_extrude("F4", "add", "F3"));
    let apart = translate(features).expect("translated");
    assert!(apart.result.is_ok(), "{:?}", apart.result);
    assert_eq!(kinds(&apart), ["Sketch", "Extrude", "Sketch", "Extrude"]);
    assert_volumes(&apart, &[1000.0, 1600.0]);
    // One tool over the box and one apart: the feature adds the first, a second feature makes the body of the other.
    let mut features = block();
    features.push(rectangles("F3", &[[0.0, 0.0, 20.0, 10.0], [100.0, 0.0, 120.0, 10.0]]));
    features.push(tool_extrude("F4", "add", "F3"));
    let both = translate(features).expect("translated");
    assert!(both.result.is_ok(), "{:?}", both.result);
    assert_eq!(kinds(&both), ["Sketch", "Extrude", "Sketch", "Extrude", "Extrude"]);
    assert_volumes(&both, &[1600.0, 1600.0]);
    // A cut apart from the box removes nothing: the feature is suppressed and the box stays.
    let mut features = block();
    features.push(rectangles("F3", &[[100.0, 0.0, 120.0, 10.0]]));
    features.push(tool_extrude("F4", "cut", "F3"));
    let nothing = translate(features).expect("translated");
    assert!(nothing.result.is_ok(), "{:?}", nothing.result);
    assert!(nothing.part.features()[3].header().is_suppressed());
    assert_volumes(&nothing, &[1000.0]);
    // A tool that joins the box is settled as it is: one body.
    let mut features = block();
    features.push(rectangles("F3", &[[0.0, 0.0, 20.0, 10.0]]));
    features.push(tool_extrude("F4", "add", "F3"));
    let joined = translate(features).expect("translated");
    assert_eq!(kinds(&joined), ["Sketch", "Extrude", "Sketch", "Extrude"]);
    assert_volumes(&joined, &[1600.0]);
}

#[test]
fn a_face_named_as_a_plane_is_the_piece_in_the_plane_the_old_part_took_and_a_vertex_the_located_one() {
    // The neutral plane of an old draft names a face with two pieces; `planes` says which the old kernel took.
    let pieces = json!([
        {"name": "F2.C1~2", "at": [10, 5, 5], "normal": [0, 0, 1]},
        {"name": "F2.C1~1", "at": [10, 5, 0], "normal": [0, 0, -1]}
    ]);
    let top = json!({"origin": [0, 0, 5], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]});
    let drafted = |planes: Value| {
        let mut features = block();
        let mut located = sides_located(0.0);
        located["faces"]["F2.C1"] = pieces.clone();
        located["planes"] = planes;
        features.push(old_draft(
            "F3",
            json!({"kind": "face", "id": "F2.C1"}),
            &SIDES,
            json!(5),
            false,
            located,
        ));
        translate(features)
    };
    let translation = drafted(json!({"F2.C1": top})).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert_eq!(drafts(&translation).len(), 1);
    // Without the plane the name is two faces, as before.
    assert!(matches!(
        drafted(Value::Null).map(|_| ()),
        Err(TranslationError::Unresolved(what)) if what.contains("2 faces")
    ));
}

/// The old sketch `F1` on the standard plane `plane` with a circle of radius 5 about (3, 2), and the old helix `F2` on
/// it with `fields` beside its pitch of 4 and its 2.5 revolutions.
fn old_helix_on(plane: &str, fields: Value) -> Vec<Value> {
    let mut helix = json!({"id": "F2", "type": "helix", "sketch": "F1", "pitch": 4, "revolutions": 2.5, "height": 99});
    for (key, value) in fields.as_object().expect("the fields of a helix") {
        helix[key] = value.clone();
    }
    vec![
        json!({
            "id": "F1", "type": "sketch", "plane": {"kind": "std", "id": plane},
            "points": [{"id": "c", "x": 3, "y": 2}], "entities": [{"id": "e1", "type": "circle", "c": "c", "r": 5}],
            "constraints": []
        }),
        helix,
    ]
}

/// How an old helix turns: its start angle in radians, its hand and whether it rises against the normal.
#[derive(Clone, Copy, Debug)]
struct OldTurning {
    start: f64,
    left: bool,
    reverse: bool,
}

/// The point of the old helix about (3, 2) of the old sketch frame `frame` with the radius 5, the pitch `pitch` and
/// `revolutions` turns, at the share `u` of its turns, by the rule of the earlier code base: from the old x axis turned
/// by the start angle towards the old y axis, right-handed about the way it rises unless `left`.
fn old_helix_point(frame: &pm_geometry::Frame, pitch: f64, revolutions: f64, turning: OldTurning, u: f64) -> Vec3 {
    let origin = frame.origin() + frame.x() * 3.0 + frame.y() * 2.0;
    let rise = if turning.reverse { -frame.z() } else { frame.z() };
    let (sine, cosine) = pm_numerics::sin_cos(turning.start);
    let x = frame.x() * cosine + frame.y() * sine;
    let y = rise.cross(x) * if turning.left { -1.0 } else { 1.0 };
    let turn = std::f64::consts::TAU * revolutions * u;
    let (sine, cosine) = pm_numerics::sin_cos(turn);
    origin + (x * cosine + y * sine) * 5.0 + rise * (pitch * revolutions * u)
}

/// The curve of the Helix at `at` of a translation, over [0, 1].
fn helix_curve(translation: &Translated, at: usize) -> &pm_geometry::Curve {
    curve_of(translation, at)
        .chain()
        .affine_curve()
        .expect("a helix is one curve")
}

/// The shares of the turns of a helix its tests compare at.
const HELIX_SHARES: [f64; 5] = [0.0, 0.1, 0.37, 0.8, 1.0];

#[test]
fn an_old_helix_is_the_helix_of_the_kernel_through_the_points_of_the_old_one_on_every_standard_plane() {
    use pm_geometry::CurveEval;
    for plane in ["front", "top", "right"] {
        let frame = sketch::standard_frame(plane).expect("a standard plane");
        for (degrees, left, reverse) in [
            (0.0_f64, false, false),
            (30.0, false, false),
            (0.0, true, false),
            (0.0, false, true),
            (30.0, true, true),
            (-8.0, false, true),
        ] {
            let fields = json!({"startAngle": degrees, "leftHand": left, "reverse": reverse, "definedBy": "pitchRevs"});
            let translation = translate(old_helix_on(plane, fields)).expect("translated");
            assert!(
                translation.result.is_ok(),
                "{plane} {degrees} {left} {reverse}: {:?}",
                translation.result
            );
            let turning = OldTurning {
                start: degrees.to_radians(),
                left,
                reverse,
            };
            let curve = helix_curve(&translation, 1);
            for u in HELIX_SHARES {
                let old = old_helix_point(&frame, 4.0, 2.5, turning, u);
                assert!(
                    curve.eval(u).dist(old) < 1e-9,
                    "{plane} {degrees} {left} {reverse} at {u}: {:?} instead of {old:?}",
                    curve.eval(u)
                );
            }
        }
    }
}

#[test]
fn an_old_helix_on_a_sketch_the_kernel_turns_starts_where_the_old_one_started() {
    use pm_geometry::CurveEval;
    // A sketch on the top of the box whose old x axis lies 30° from the kernel's, which is +X there.
    let (sine, cosine) = pm_numerics::sin_cos(30.0_f64.to_radians());
    let old = pm_geometry::Frame::from_axes(
        Vec3::new(10.0, 5.0, 5.0),
        Vec3::new(cosine, sine, 0.0),
        Vec3::new(-sine, cosine, 0.0),
        Vec3::Z,
    );
    let on_top = |start: Value| {
        let mut features = block();
        let mut located = top_located();
        located["frame"] = json!({
            "origin": [10, 5, 5], "x": [cosine, sine, 0], "y": [-sine, cosine, 0], "z": [0, 0, 1]
        });
        features.push(json!({
            "id": "F3", "type": "sketch", "plane": {"kind": "face", "id": "F2.C1"},
            "points": [{"id": "c", "x": 3, "y": 2}], "entities": [{"id": "e1", "type": "circle", "c": "c", "r": 5}],
            "constraints": [], "located": located
        }));
        features.push(json!({
            "id": "F4", "type": "helix", "sketch": "F3", "pitch": 4, "revolutions": 2.5, "startAngle": start
        }));
        translate_with(json!([{"name": "a", "expr": "20 deg"}]), features)
    };
    let translation = on_top(json!(20)).expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    let turning = OldTurning {
        start: 20.0_f64.to_radians(),
        left: false,
        reverse: false,
    };
    for u in HELIX_SHARES {
        let expected = old_helix_point(&old, 4.0, 2.5, turning, u);
        assert!(helix_curve(&translation, 3).eval(u).dist(expected) < 1e-9, "at {u}");
    }
    let Feature::Helix(helix) = &translation.part.features()[3] else {
        panic!("a helix");
    };
    assert!((helix.start_angle() - 50.0_f64.to_radians()).abs() < 1e-12);
    // The kernel's angle is the old one plus the turn of the sketch: no expression of the old angle.
    assert!(matches!(on_top(json!("=a")), Err(TranslationError::Unsupported(_))));
}

#[test]
fn an_old_helix_takes_its_size_by_the_two_values_that_define_it_and_their_expressions() {
    use pm_geometry::CurveEval;
    let variables = json!([{"name": "p", "expr": "4"}, {"name": "n", "expr": "2.5"}, {"name": "a", "expr": "30 deg"}]);
    let frame = sketch::standard_frame("front").expect("a standard plane");
    // The pitch 4 over 2.5 turns rises by 10; each definition names two of the three, the third is stale.
    for (fields, parameters) in [
        (
            json!({"definedBy": "pitchRevs", "pitch": "=p", "revolutions": "=n", "height": 99}),
            vec![(FeatureParameter::Pitch, "p"), (FeatureParameter::Revolutions, "n")],
        ),
        (
            json!({"definedBy": "heightRevs", "pitch": 99, "revolutions": "=n", "height": "=p*n"}),
            vec![(FeatureParameter::Height, "p*n"), (FeatureParameter::Revolutions, "n")],
        ),
        (
            json!({"definedBy": "heightPitch", "pitch": "=p", "revolutions": 99, "height": "=p*n"}),
            vec![(FeatureParameter::Pitch, "p"), (FeatureParameter::Height, "p*n")],
        ),
        (json!({"pitch": 4, "revolutions": 2.5}), vec![]),
    ] {
        let translation = translate_with(variables.clone(), old_helix_on("front", fields.clone())).expect("translated");
        assert!(translation.result.is_ok(), "{fields}: {:?}", translation.result);
        let turning = OldTurning {
            start: 0.0,
            left: false,
            reverse: false,
        };
        let end = old_helix_point(&frame, 4.0, 2.5, turning, 1.0);
        assert!(helix_curve(&translation, 1).eval(1.0).dist(end) < 1e-9, "{fields}");
        let expected: Vec<(FeatureParameter, String)> =
            parameters.into_iter().map(|(p, text)| (p, text.to_string())).collect();
        assert_eq!(drivers(&translation, 1), expected, "{fields}");
    }
    // The start angle follows its expression where the kernel counts it as the old one, and its opposite where the
    // old helix rose against the old normal.
    let angle = |reverse: bool| {
        let fields = json!({"startAngle": "=a", "reverse": reverse});
        let translation = translate_with(variables.clone(), old_helix_on("front", fields)).expect("translated");
        let Feature::Helix(helix) = &translation.part.features()[1] else {
            panic!("a helix");
        };
        (
            helix.start_angle().to_degrees().round(),
            helix.is_reversed(),
            drivers(&translation, 1),
        )
    };
    let start = |text: &str| vec![(FeatureParameter::StartAngle, text.to_string())];
    assert_eq!(angle(false), (30.0, false, start("a")));
    assert_eq!(angle(true), (-30.0, true, start("-(a)")));
    // On the old right plane the kernel's x axis is another: the angle is no expression of the old one.
    let turned = old_helix_on("right", json!({"startAngle": "=a"}));
    assert!(matches!(
        translate_with(variables, turned),
        Err(TranslationError::Unsupported(_))
    ));
}

#[test]
fn an_old_helix_takes_the_first_circle_that_is_no_construction_geometry_and_is_hidden_as_the_old_one() {
    let helix_of = |entities: Value, fields: Value| {
        let mut features = old_helix_on("front", fields);
        features[0]["points"] = json!([
            {"id": "c", "x": 3, "y": 2}, {"id": "d", "x": 30, "y": 0}, {"id": "e", "x": -30, "y": 0}
        ]);
        features[0]["entities"] = entities;
        translate(features)
    };
    let circle = |id: &str, centre: &str, radius: f64, construction: bool| {
        let mut circle = json!({"id": id, "type": "circle", "c": centre, "r": radius});
        circle["construction"] = json!(construction);
        circle
    };
    let line = json!({"id": "l", "type": "line", "p1": "d", "p2": "e"});
    let start = |translation: &Translated| ends(curve_of(translation, 1))[0];
    // The first circle that is no construction geometry, whatever stands before it.
    let translation = helix_of(
        json!([
            circle("k", "d", 7.0, true),
            line,
            circle("a", "c", 5.0, false),
            circle("b", "e", 2.0, false)
        ]),
        json!({}),
    )
    .expect("translated");
    assert!(translation.result.is_ok(), "{:?}", translation.result);
    assert!(
        start(&translation).dist(Vec3::new(8.0, 2.0, 0.0)) < 1e-9,
        "{:?}",
        start(&translation)
    );
    assert!(!translation.part.features()[1].is_hidden());
    // Else the first circle, and hidden where the old helix was.
    let translation = helix_of(
        json!([circle("k", "d", 7.0, true), circle("m", "e", 2.0, true)]),
        json!({"visible": false}),
    )
    .expect("translated");
    assert!(
        start(&translation).dist(Vec3::new(37.0, 0.0, 0.0)) < 1e-9,
        "{:?}",
        start(&translation)
    );
    assert!(translation.part.features()[1].is_hidden());
    // A sketch without a circle gives no helix, as in the old part.
    assert!(matches!(
        helix_of(json!([json!({"id": "l", "type": "line", "p1": "d", "p2": "e"})]), json!({})).map(|_| ()),
        Err(TranslationError::Unresolved(what)) if what.contains("no circle")
    ));
}
