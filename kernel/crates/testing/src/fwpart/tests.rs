//! Tests of the translation of old part files: small old parts written here, translated and measured.

use std::sync::Arc;

use pm_features::Feature;
use pm_numerics::{Box3, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_sketch::EntityGeometry;
use serde_json::{Value, json};

use super::*;
use crate::translator::tests::{NoBugs, assert_volumes};

/// The old sketch `id` on the standard plane `plane`: the rectangle from (0, 0) to (20, 10), its lines `e1` to `e4`.
fn rectangle(id: &str, plane: Value, located: Value) -> Value {
    json!({
        "id": id, "type": "sketch", "plane": plane,
        "points": [
            {"id": "p1", "x": 0, "y": 0}, {"id": "p2", "x": 20, "y": 0},
            {"id": "p3", "x": 20, "y": 10}, {"id": "p4", "x": 0, "y": 10}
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
fn block() -> Vec<Value> {
    vec![
        rectangle("F1", json!({"kind": "std", "id": "front"}), Value::Null),
        json!({"id": "F2", "type": "extrude", "op": "add", "end": "blind", "depth": 5, "sketch": "F1"}),
    ]
}

/// The located block of a feature that names the top of the box, `F2.C1`, by its middle.
fn top_located() -> Value {
    json!({"faces": {"F2.C1": [{"name": "F2.C1", "at": [10, 5, 5], "normal": [0, 0, 1]}]}})
}

/// Translates the old part of `features`.
fn translate(features: Vec<Value>) -> Result<Translation, TranslationError> {
    let document = json!({"format": document::FORMAT, "version": 1, "features": features});
    translate_fwpart(&document.to_string(), Arc::new(NoBugs))
}

/// The box of the bodies of the last state of a translation.
fn bounds(translation: &Translation) -> Box3 {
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
fn kinds(translation: &Translation) -> Vec<String> {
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
fn an_edge_is_the_nearest_with_as_many_faces_as_its_reference_names() {
    let translation = translate(block()).expect("translated");
    let state = translation.part.current();
    // The middle of the edge between the top and the side of e1.
    let at = Vec3::new(10.0, 0.0, 5.0);
    let edge = locate::edge_at(state, at, 2, &[]).expect("an edge");
    let (_, d) = pm_face_algorithms::FaceAlgorithmsEdgeRef::project(state.world().edge(edge), at);
    assert!(d < 1e-9);
    // A block has no edge of one face, and no edge reaches a point far off.
    assert!(matches!(
        locate::edge_at(state, at, 1, &[]),
        Err(TranslationError::Query(_))
    ));
    let far = Vec3::new(10.0, 0.0, 6.0);
    assert!(matches!(
        locate::edge_at(state, far, 2, &[]),
        Err(TranslationError::Query(_))
    ));
    // A face by a point inside it.
    let face = locate::face_at(state, Vec3::new(10.0, 5.0, 5.0)).expect("the top");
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

/// The control values of the one set of the fillet of `translation`, the third feature, with the points of their
/// vertices in the state before it.
fn variable_controls(translation: &Translation) -> Vec<(Vec3, Option<f64>, Option<f64>)> {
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
    assert_eq!(fillet.sets()[0].radius, 1.0);
    assert!(fillet.propagate());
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
        Err(TranslationError::Syntax(_))
    ));
    assert!(matches!(
        fillet(json!({"radii": [1, 2, 3]})),
        Err(TranslationError::Syntax(_))
    ));
    // One edge.
    let two = json!({"edges": [
        {"faces": ["F2.C1", "F2.S.e1"], "at": [18, 0, 5]},
        {"faces": ["F2.C1", "F2.S.e2"], "at": [20, 5, 5]}
    ]});
    assert!(matches!(fillet(two), Err(TranslationError::Unsupported(_))));
    // A pick in the middle is as near to both ends.
    let middle = json!({"edges": [{"faces": ["F2.C1", "F2.S.e1"], "at": [10, 0, 5]}]});
    assert!(matches!(fillet(middle), Err(TranslationError::Query(_))));
    // An end of the old law at no vertex of the edge.
    let lost = json!({"located": {"law": {"start": [5, 0, 5], "end": [20, 0, 5]}}});
    assert!(matches!(fillet(lost), Err(TranslationError::Query(_))));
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
    features.push(json!({"id": "F4", "type": "fill", "edges": edges, "merge": true, "continuity": "G0"}));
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
fn a_face_without_a_located_point_fails_the_translation() {
    let mut features = block();
    features.push(json!({"id": "F3", "type": "deleteFace", "faces": ["F2.C1"], "mode": "delete"}));
    assert!(matches!(translate(features), Err(TranslationError::Query(_))));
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
        "constraints": [{"id": "k1", "type": "g2", "refs": ["e3", "e2"], "at": "p4"}]
    })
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
    // The line ends at the centre of the arc, the arc at the start of the spline, whose legs run between its control
    // points: besides the origin of the sketch ten points (the ends of the line, the centre, the ends and the middle of
    // the arc, the three inner control points and the end of the spline, the point entity).
    assert_eq!(sketch.points().count(), 1 + 10);
}

#[test]
fn a_profile_of_an_old_3d_sketch_is_unsupported() {
    let extrude = json!({"id": "F2", "type": "surfaceExtrude", "sketch": "F1", "end": "blind", "depth": 10});
    let error = translate(vec![sketch3d(), extrude])
        .map(|_| ())
        .expect_err("no profile in space");
    assert!(
        matches!(&error, TranslationError::Unsupported(what) if what.contains("3D sketch")),
        "{error:?}"
    );
}

#[test]
fn a_type_or_an_option_the_kernel_lacks_is_unsupported() {
    let mut features = block();
    features.push(json!({"id": "F3", "type": "rib", "sketch": "F1", "thickness": 1}));
    assert!(matches!(translate(features), Err(TranslationError::Unsupported(_))));
    let mut features = block();
    features.push(json!({"id": "F3", "type": "trimSurface", "surface": "F2", "toolSurface": "F1", "mutual": true}));
    assert!(matches!(translate(features), Err(TranslationError::Unsupported(_))));
}

#[test]
fn a_file_of_another_format_is_no_part() {
    let other = json!({"format": "purrametric-part", "features": []}).to_string();
    assert!(matches!(
        translate_fwpart(&other, Arc::new(NoBugs)),
        Err(TranslationError::Syntax(_))
    ));
    assert!(matches!(
        translate_fwpart("{", Arc::new(NoBugs)),
        Err(TranslationError::Syntax(_))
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
