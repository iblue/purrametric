//! Tests of the requests of the Evaluate tab over the session: measure, direction, continuity of a fillet, combs,
//! maps of curvature and normals and the curvature at a point, on the main and the preview view; and the appearance of the part through
//! edits, undo, the file and a regeneration.

use pm_protocol::appearance::{AppearanceTarget, LookView};
use pm_protocol::feature::{BasePlane, FeatureSpec};
use pm_protocol::measure::{
    ContinuityLevel, ContinuityScope, ContinuityStatus, ContinuityTolerancesView, ContinuityView, CurvatureAtView,
    CurvatureQuantityView, CurvatureScaleView, DirectionTarget, DirectionView, EdgeContinuityKind, EdgeContinuityView,
    IsolineDirections, MeasureItemView, MeasureView, SurfaceKind,
};
use pm_protocol::model::{ModelView, ViewKind};

use super::*;

/// The usual tolerances: 0.01 mm, 0.1°, 5 %, 10 %.
fn tolerances() -> ContinuityTolerancesView {
    ContinuityTolerancesView {
        gap: 0.01,
        angle: 0.1_f64.to_radians(),
        curvature: 0.05,
        rate: 0.1,
    }
}

fn measure(ui: &mut Ui, view: ViewKind, objects: Vec<NameId>) -> MeasureView {
    match ui.send(RequestBody::Measure { view, objects }) {
        ReplyBody::Measure { measure } => measure,
        other => panic!("not a measurement: {other:?}"),
    }
}

#[test]
fn opposite_faces_of_a_block_measure_their_areas_and_lie_their_height_apart() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    let bottom = face_named(&ui, &views[0], "Start(");
    // The view carries the box of the block, e.g. for the default place of a section plane.
    let bounds = views[0].bounds.expect("a body");
    for (got, want) in bounds
        .min
        .iter()
        .chain(&bounds.max)
        .zip([0.0, 0.0, 0.0, 20.0, 10.0, 10.0])
    {
        assert!((got - want).abs() < 1e-9, "{bounds:?}");
    }
    let measured = measure(&mut ui, ViewKind::Main, vec![lid, bottom]);
    let MeasureItemView::Face {
        surface, area, normal, ..
    } = &measured.items[0]
    else {
        panic!("a face")
    };
    assert_eq!(*surface, SurfaceKind::Plane);
    assert!((area - 200.0).abs() < 1e-6, "{area}");
    assert_eq!(*normal, Some([0.0, 0.0, 1.0]));
    let pair = measured.pair.expect("two objects");
    assert!((pair.distance - 10.0).abs() < 1e-9 && pair.certified, "{pair:?}");
    assert_eq!(pair.angle, Some(0.0));
    assert!((pair.normal_distance.expect("parallel planes") - 10.0).abs() < 1e-9);
    assert!((pair.delta[2] - 10.0).abs() < 1e-9 && pair.delta[0].abs() < 1e-9);
    // One object measures alone; three are refused, as is the preview view without a preview.
    let edge = views[0].faces[0].edges[0].edge;
    let single = measure(&mut ui, ViewKind::Main, vec![edge]);
    assert!(matches!(single.items[0], MeasureItemView::Edge { .. }) && single.pair.is_none());
    assert!(matches!(
        ui.refused(RequestBody::Measure {
            view: ViewKind::Main,
            objects: vec![lid, bottom, edge],
        }),
        RequestError::BadRequest { .. }
    ));
    assert_eq!(
        ui.refused(RequestBody::Measure {
            view: ViewKind::Preview,
            objects: vec![lid],
        }),
        RequestError::WrongState {
            code: "Previewing".to_string()
        }
    );
}

#[test]
fn the_preview_view_is_measured_in_the_previewed_part() {
    let mut ui = Ui::new();
    let (region, extrusion, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    let bottom = face_named(&ui, &views[0], "Start(");
    ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: extrusion,
            spec: blind(vec![region], 25.0),
            expressions: Vec::new(),
        },
        quality: None,
    });
    let previewed = measure(&mut ui, ViewKind::Preview, vec![lid, bottom]);
    assert!((previewed.pair.expect("two").distance - 25.0).abs() < 1e-9);
    let applied = measure(&mut ui, ViewKind::Main, vec![lid, bottom]);
    assert!((applied.pair.expect("two").distance - 10.0).abs() < 1e-9);
    ui.send(RequestBody::EndPreview);
    assert!(matches!(
        ui.refused(RequestBody::Measure {
            view: ViewKind::Preview,
            objects: vec![lid],
        }),
        RequestError::WrongState { .. }
    ));
}

#[test]
fn a_direction_comes_from_a_planar_face_or_a_base_plane_and_not_from_a_vertex() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    let direction = |ui: &mut Ui, target| match ui.send(RequestBody::Direction {
        view: ViewKind::Main,
        target,
    }) {
        ReplyBody::Direction { direction } => direction,
        other => panic!("not a direction: {other:?}"),
    };
    let up: DirectionView = direction(&mut ui, DirectionTarget::Object { object: lid });
    assert_eq!(up.direction, [0.0, 0.0, 1.0]);
    assert!((up.origin[2] - 10.0).abs() < 1e-12);
    let front = direction(
        &mut ui,
        DirectionTarget::BasePlane {
            plane: BasePlane::Front,
        },
    );
    assert_eq!(front.direction, [0.0, -1.0, 0.0]);
    let vertex = views[0].faces[0].vertices[0].vertex;
    assert_eq!(
        ui.refused(RequestBody::Direction {
            view: ViewKind::Main,
            target: DirectionTarget::Object { object: vertex },
        }),
        RequestError::Unsupported {
            code: "Direction.Object".to_string()
        }
    );
}

#[test]
fn a_fillet_joins_its_faces_tangentially_but_not_with_equal_curvature() {
    let mut ui = Ui::new();
    let (_, views) = rounded_block(&mut ui);
    let check = |ui: &mut Ui, scope: ContinuityScope, required| match ui.send(RequestBody::Continuity {
        view: ViewKind::Main,
        scope,
        required,
        tolerances: tolerances(),
        segments: 16,
    }) {
        ReplyBody::Continuity { continuity } => continuity,
        other => panic!("not a continuity: {other:?}"),
    };
    let whole: ContinuityView = check(&mut ui, ContinuityScope::Whole, ContinuityLevel::G2);
    assert!(!whole.edges.is_empty());
    // Every smooth edge of the whole part is one of a blend; the sharp edges of the block are left out.
    for edge in &whole.edges {
        assert!(
            edge.faces.iter().any(|&f| ui.text(f).contains("Blend(")),
            "{}",
            ui.text(edge.edge)
        );
    }
    let blend_to_plane: Vec<_> = whole
        .edges
        .iter()
        .filter(|e| e.faces.iter().filter(|&&f| ui.text(f).contains("Blend(")).count() == 1)
        .collect();
    assert!(!blend_to_plane.is_empty());
    for edge in blend_to_plane {
        assert_eq!(edge.kind, EdgeContinuityKind::Judged);
        assert_eq!(edge.status, Some(ContinuityStatus::Fail), "{}", ui.text(edge.edge));
        let worst = edge.worst.expect("judged");
        assert_eq!(worst.level, ContinuityLevel::G2);
        assert!(edge.max[0].expect("a gap") < 0.01 && edge.max[1].expect("an angle") < 0.1_f64.to_radians());
        // A plane against a cylinder of radius 2: the curvatures 0 and 1/2 differ by all of the larger.
        assert!((worst.value - 1.0).abs() < 1e-6, "{worst:?}");
    }
    // Required only up to G1, the contact edges of a blend hold. The mitre between two blends at a corner of the block
    // is tangent at its top only, and fails: there the sharp vertical edge begins.
    let blend = face_named(&ui, &views[0], "Blend(");
    let tangent = check(
        &mut ui,
        ContinuityScope::Objects { objects: vec![blend] },
        ContinuityLevel::G1,
    );
    let blends = |e: &EdgeContinuityView| e.faces.iter().filter(|&&f| ui.text(f).contains("Blend(")).count();
    for e in &tangent.edges {
        match (e.kind, blends(e)) {
            (EdgeContinuityKind::Judged, 1) => assert_eq!(e.status, Some(ContinuityStatus::Ok), "{:?}", e.worst),
            (EdgeContinuityKind::Judged, _) => {
                let worst = e.worst.expect("judged");
                assert_eq!(
                    (e.status, worst.level),
                    (Some(ContinuityStatus::Fail), ContinuityLevel::G1)
                );
                assert!((worst.value - std::f64::consts::FRAC_PI_2).abs() < 1e-6, "{worst:?}");
            }
            (EdgeContinuityKind::Corner | EdgeContinuityKind::Open, _) => assert_eq!(e.status, None),
        }
    }
    assert!(matches!(
        ui.refused(RequestBody::Continuity {
            view: ViewKind::Main,
            scope: ContinuityScope::Whole,
            required: ContinuityLevel::G0,
            tolerances: ContinuityTolerancesView {
                gap: 0.0,
                ..tolerances()
            },
            segments: 16,
        }),
        RequestError::BadRequest { .. }
    ));
}

#[test]
fn a_fillet_combs_and_maps_its_curvature_of_its_radius() {
    let mut ui = Ui::new();
    let (_, views) = rounded_block(&mut ui);
    let blend = face_named(&ui, &views[0], "Blend(");
    let (reply, header, envelope) = ui.send_raw(RequestBody::Comb {
        view: ViewKind::Main,
        objects: vec![blend],
        density: 20,
        lines: 3,
        directions: IsolineDirections::Both,
    });
    let ReplyResult::Ok {
        body: ReplyBody::Comb { combs },
    } = reply.result
    else {
        panic!("a comb")
    };
    assert_eq!(combs.len(), 1);
    assert!(!combs[0].runs.is_empty());
    // The sharpest tooth is that of the radius: the lines across the fillet run on its circles.
    let peak = combs[0].peak.expect("curved");
    assert!((peak.curvature - 0.5).abs() < 1e-6, "{peak:?}");
    let run = &header["result"]["body"]["combs"][0]["runs"][0];
    let teeth = run["points"]["len"].as_u64().expect("a buffer");
    assert_eq!(run["curvatures"]["len"].as_u64(), Some(teeth));
    assert!(!envelope.is_empty());
    // Under the pointer on the blend.
    let at = match ui.send(RequestBody::CurvatureAt {
        view: ViewKind::Main,
        face: blend,
        point: [10.0, 0.0, 10.0],
    }) {
        ReplyBody::CurvatureAt { curvature } => curvature,
        other => panic!("not a curvature: {other:?}"),
    };
    let CurvatureAtView { k1, k2, .. } = at;
    assert!((k1 - 0.5).abs() < 1e-6 && k2.abs() < 1e-6, "{at:?}");
}

/// The request for the curvature map of the main view.
fn curvature_map(faces: Vec<NameId>, scale: Option<CurvatureScaleView>) -> RequestBody {
    RequestBody::CurvatureMap {
        view: ViewKind::Main,
        faces,
        scale,
    }
}

/// The number of triangles of each face of `view` whose mesh it brings.
fn triangles(view: &ModelView) -> std::collections::BTreeMap<NameId, u64> {
    view.faces
        .iter()
        .map(|f| {
            (
                f.face,
                header_len(&serde_json::to_value(f.triangles).expect("json")) / 3,
            )
        })
        .collect()
}

#[test]
fn a_curvature_map_covers_the_triangles_of_the_meshes_held() {
    let mut ui = Ui::new();
    let (_, views) = rounded_block(&mut ui);
    let held = triangles(&views[0]);
    assert!(!held.is_empty());
    let (reply, header, _) = ui.send_raw(curvature_map(Vec::new(), None));
    let ReplyResult::Ok {
        body: ReplyBody::CurvatureMap { map },
    } = reply.result
    else {
        panic!("a map")
    };
    assert_eq!(map.faces.len(), views[0].bodies[0].faces.len());
    for (i, face) in map.faces.iter().enumerate() {
        let buffers = &header["result"]["body"]["map"]["faces"][i];
        // Planes and cylinders have one pair of curvatures per triangle.
        let levels = header_len(&buffers["levels"]);
        assert_eq!(header_len(&buffers["values"]), 2 * levels);
        if let Some(&triangles) = held.get(&face.face) {
            assert_eq!(levels, triangles);
        }
    }
    // The blends are curved by 1/2 and bulge out.
    assert!((map.ranges.max[1] - 0.5).abs() < 1e-6, "{:?}", map.ranges);
    assert!((map.ranges.radius[0] - 1.0).abs() < 1e-6 && (map.ranges.radius[1] - 3.0).abs() < 1e-6);
}

#[test]
fn a_curvature_map_is_asked_for_single_faces_and_scales() {
    let mut ui = Ui::new();
    let (_, views) = rounded_block(&mut ui);
    let blend = face_named(&ui, &views[0], "Blend(");
    let scale = |range| {
        Some(CurvatureScaleView {
            quantity: CurvatureQuantityView::Mean,
            range,
        })
    };
    let ReplyBody::CurvatureMap { map } = ui.send(curvature_map(vec![blend], scale([-0.1, 0.1]))) else {
        panic!("a map")
    };
    assert_eq!(map.faces.iter().map(|f| f.face).collect::<Vec<_>>(), [blend]);
    // A range that does not rise has no colours.
    assert!(matches!(
        ui.refused(curvature_map(vec![blend], scale([0.1, 0.1]))),
        RequestError::BadRequest { .. }
    ));
    // A body is no face.
    let body = views[0].bodies[0].name;
    assert!(matches!(
        ui.refused(curvature_map(vec![body], None)),
        RequestError::BadRequest { .. }
    ));
}

#[test]
fn a_normal_map_has_the_normals_of_the_triangles_of_the_meshes_held() {
    let mut ui = Ui::new();
    let (_, views) = rounded_block(&mut ui);
    let held = triangles(&views[0]);
    let ask = |faces| RequestBody::NormalMap {
        view: ViewKind::Main,
        faces,
    };
    let (reply, header, _) = ui.send_raw(ask(Vec::new()));
    let ReplyResult::Ok {
        body: ReplyBody::NormalMap { map },
    } = reply.result
    else {
        panic!("a map")
    };
    assert_eq!(map.faces.len(), views[0].bodies[0].faces.len());
    for (i, face) in map.faces.iter().enumerate() {
        let buffers = &header["result"]["body"]["map"]["faces"][i];
        let levels = header_len(&buffers["levels"]);
        if let Some(&triangles) = held.get(&face.face) {
            assert_eq!(levels, triangles);
        }
        // One normal per triangle of a plane, those of six points on a blend.
        let values = header_len(&buffers["values"]);
        assert!(values == 3 * levels || values == 3 * 6 * levels, "{values} of {levels}");
    }
    let body = views[0].bodies[0].name;
    assert!(matches!(ui.refused(ask(vec![body])), RequestError::BadRequest { .. }));
}

/// The length of a buffer as the header gives it.
fn header_len(buffer: &serde_json::Value) -> u64 {
    buffer["len"].as_u64().expect("a buffer")
}

fn look(material: &str) -> LookView {
    LookView {
        material: material.to_string(),
        color: None,
        roughness: None,
        layer: None,
        build_direction: None,
        axis: None,
        tool_diameter: None,
        scale: None,
    }
}

/// The material each face of `view` shows, by face.
fn materials(view: &ModelView) -> Vec<(NameId, String)> {
    view.face_looks
        .iter()
        .map(|f| (f.face, view.looks[f.look as usize].material.clone()))
        .collect()
}

#[test]
fn looks_are_set_undone_saved_and_kept_through_a_regeneration() {
    let mut ui = Ui::new();
    let (region, extrusion, views) = block(&mut ui, 10.0);
    assert!(views[0].looks.is_empty() && views[0].face_looks.is_empty());
    let lid = face_named(&ui, &views[0], "· End(");
    let set = |ui: &mut Ui, target, look| {
        part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::SetAppearance { target, look },
            quality: None,
        }))
    };
    let (_, views) = set(&mut ui, AppearanceTarget::Part, Some(look("paint")));
    assert_eq!(views[0].looks.len(), 1);
    assert_eq!(views[0].face_looks.len(), 6);
    assert!(views[0].faces.is_empty(), "a look sends no mesh again");
    let (part_view, views) = set(
        &mut ui,
        AppearanceTarget::Faces { faces: vec![lid] },
        Some(look("chrome")),
    );
    assert_eq!(part_view.appearance.faces[0].faces, vec![lid]);
    let shown = materials(&views[0]);
    assert_eq!(shown.iter().filter(|(_, m)| m == "chrome").count(), 1);
    assert!(shown.contains(&(lid, "chrome".to_string())));
    // A new length regenerates the block; the lid keeps its look.
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: extrusion,
            spec: blind(vec![region], 15.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert!(materials(&views[0]).contains(&(lid, "chrome".to_string())));
    // Saved and opened, the looks come back.
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains("\"appearance\""));
    let mut fresh = Ui::new();
    let (opened, views) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(
        opened.appearance.part.as_ref().map(|l| l.material.as_str()),
        Some("paint")
    );
    assert_eq!(materials(&views[0]).iter().filter(|(_, m)| m == "chrome").count(), 1);
    // Undone, the lid shows the part's look again; reset, nothing.
    let (_, views) = part(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(materials(&views[0]).iter().filter(|(_, m)| m == "chrome").count(), 1);
    let (_, views) = part(ui.send(RequestBody::Undo { quality: None }));
    assert!(materials(&views[0]).iter().all(|(_, m)| m == "paint"));
    let (cleared, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::ResetAppearance,
        quality: None,
    }));
    assert!(cleared.appearance.part.is_none() && views[0].face_looks.is_empty());
    // An invalid look is refused with its code.
    let error = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::SetAppearance {
            target: AppearanceTarget::Part,
            look: Some(LookView {
                roughness: Some(2.0),
                ..look("abs")
            }),
        },
        quality: None,
    });
    let RequestError::Refused { error } = error else {
        panic!("refused")
    };
    assert_eq!(
        (error.code.as_str(), error.numbers.as_slice()),
        ("Look.Roughness", [2.0].as_slice())
    );
}

#[test]
fn a_feature_look_reaches_the_faces_it_created() {
    let mut ui = Ui::new();
    let (_, extrusion, _) = block(&mut ui, 10.0);
    let (part_view, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::SetAppearance {
            target: AppearanceTarget::Features {
                features: vec![extrusion],
            },
            look: Some(look("abs")),
        },
        quality: None,
    }));
    assert_eq!(part_view.appearance.features[0].feature, extrusion);
    assert_eq!(views[0].face_looks.len(), 6);
    assert!(materials(&views[0]).iter().all(|(_, m)| m == "abs"));
}

#[test]
fn a_spline_of_the_open_sketch_is_combed_as_it_is_now() {
    // A spline drawn in a sketch that is still open, which the state does not hold yet: its comb from the open sketch,
    // bending into its arch.
    use pm_protocol::sketch::SplineEndsSpec;

    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let (part_view, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    sketch(ui.send(RequestBody::OpenSketch {
        feature: part_view.features[0].name,
        quality: None,
    }));
    let mut ops: Vec<SketchOp> = [[0.0, 0.0], [5.0, 4.0], [10.0, 0.0]]
        .iter()
        .map(|&[x, y]| SketchOp::AddPoint { position: [x, y, 0.0] })
        .collect();
    ops.push(SketchOp::AddEntity {
        geometry: EntitySpec::InterpolatingSpline {
            points: vec![created(0), created(1), created(2)],
            ends: SplineEndsSpec::Open { start: None, end: None },
            nodes: None,
        },
        construction: false,
    });
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    let spline = drawn
        .entities
        .iter()
        .find(|e| matches!(e.geometry, EntitySpec::InterpolatingSpline { .. }))
        .expect("the spline")
        .name;
    let (reply, _, _) = ui.send_raw(RequestBody::Comb {
        view: ViewKind::Main,
        objects: vec![spline],
        density: 20,
        lines: 1,
        directions: IsolineDirections::Both,
    });
    let ReplyResult::Ok {
        body: ReplyBody::Comb { combs },
    } = reply.result
    else {
        panic!("a comb of the open sketch")
    };
    assert_eq!(combs.len(), 1);
    assert!(!combs[0].runs.is_empty());
    let peak = combs[0].peak.expect("the arch bends");
    assert!(peak.curvature > 0.01, "{peak:?}");
}

#[test]
fn the_tangent_chain_of_a_slot_runs_round_its_outline_in_the_sketch_and_on_the_extruded_body() {
    let mut ui = Ui::new();
    let (_, sketch_view) = rectangle_on_top(&mut ui);
    sketch(ui.send(RequestBody::OpenSketch {
        feature: sketch_view.feature,
        quality: None,
    }));
    // A slot beside the rectangle: two lines and two half circles, all tangent where they meet.
    let p = |x: f64, y: f64| SketchOp::AddPoint { position: [x, y, 0.0] };
    let mut ops = vec![
        p(30.0, 0.0),
        p(40.0, 0.0),
        p(40.0, 4.0),
        p(30.0, 4.0),
        p(40.0, 2.0),
        p(42.0, 2.0),
        p(30.0, 2.0),
        p(28.0, 2.0),
    ];
    let line = |a: u32, b: u32| SketchOp::AddEntity {
        geometry: EntitySpec::Line {
            start: created(a),
            end: created(b),
        },
        construction: false,
    };
    let arc = |c: u32, a: u32, m: u32, b: u32| SketchOp::AddEntity {
        geometry: EntitySpec::Arc {
            center: created(c),
            start: created(a),
            mid: created(m),
            end: created(b),
        },
        construction: false,
    };
    ops.extend([line(0, 1), arc(4, 1, 5, 2), line(2, 3), arc(6, 3, 7, 0)]);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    let curves: Vec<NameId> = (8..12).map(|k| drawn.created[k][0]).collect();
    let chain = |ui: &mut Ui, object: NameId| match ui.send(RequestBody::TangentChain {
        view: ViewKind::Main,
        object,
    }) {
        ReplyBody::TangentChain { objects } => objects,
        other => panic!("not a tangent chain: {other:?}"),
    };
    // In the open sketch: closed, from the curve asked on.
    assert_eq!(chain(&mut ui, curves[2]), [&curves[2..], &curves[..2]].concat());
    // A line of the rectangle meets its neighbours at corners: a chain of its own.
    let side = sketch_view.entities[0].name;
    assert_eq!(chain(&mut ui, side), vec![side]);
    // Extruded, the four edges of the outline of the slot on its lid form a closed chain of their own.
    let (_, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let slot = drawn
        .regions
        .iter()
        .find(|r| !sketch_view.regions.iter().any(|old| old.name == r.name))
        .expect("the region of the slot")
        .name;
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![slot], 3.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let lid = face_named(&ui, &views[0], "· End(");
    let rim: Vec<NameId> = views[0]
        .faces
        .iter()
        .find(|f| f.face == lid)
        .expect("the lid")
        .edges
        .iter()
        .map(|e| e.edge)
        .collect();
    assert_eq!(rim.len(), 4);
    let mut got = chain(&mut ui, rim[0]);
    assert_eq!(got[0], rim[0], "closed, from the edge asked on");
    got.sort_unstable();
    let mut want = rim.clone();
    want.sort_unstable();
    assert_eq!(got, want);
    // A face is no curve.
    assert!(matches!(
        ui.refused(RequestBody::TangentChain {
            view: ViewKind::Main,
            object: lid,
        }),
        RequestError::BadRequest { .. }
    ));
}

#[test]
fn a_construction_curve_is_combed_along_its_pieces() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let (with_sketch, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: with_sketch.features[0].name,
        quality: None,
    }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddShape {
            shape: ShapeSpec::Circle {
                center: SketchRef::Name { name: opened.origin },
                on: [4.0, 0.0, 0.0],
            },
            construction: true,
        }],
    }));
    let circle = drawn
        .entities
        .iter()
        .find(|e| matches!(e.geometry, EntitySpec::Circle { .. }))
        .expect("the circle")
        .name;
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let pitch = 2.0;
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Helix {
                circle: Some(circle),
                size: HelixSize::PitchRevolutions {
                    pitch,
                    revolutions: 2.5,
                },
                taper: 0.0,
                left_handed: false,
                start_angle: 0.0,
                reverse: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let helix = inserted.features[1].name;
    let (reply, _, _) = ui.send_raw(RequestBody::Comb {
        view: ViewKind::Main,
        objects: vec![helix],
        density: 20,
        lines: 1,
        directions: IsolineDirections::Both,
    });
    let ReplyResult::Ok {
        body: ReplyBody::Comb { combs },
    } = reply.result
    else {
        panic!("a comb of the helix")
    };
    assert_eq!(combs.len(), 1);
    assert!(!combs[0].runs.is_empty());
    // A helix of radius r and rise c per radian is curved by r / (r² + c²) everywhere.
    let (r, c) = (4.0, pitch / std::f64::consts::TAU);
    let peak = combs[0].peak.expect("the helix bends");
    assert!((peak.curvature - r / (r * r + c * c)).abs() < 1e-6, "{peak:?}");
}

#[test]
fn subdivision_is_picked_measured_and_mapped_as_one_face() {
    use super::subd_session::{Cage3, box_op, finish};

    let mut cage = Cage3::open();
    cage.edit(vec![box_op([3; 3])]);
    let (_, views) = finish(&mut cage.ui);
    let view = &views[0];
    assert_eq!(view.faces.len(), 1);
    let mesh = &view.faces[0];
    assert_eq!(view.bodies[0].faces, [mesh.face]);
    assert!(mesh.edges.is_empty() && mesh.vertices.is_empty());
    let measured = measure(&mut cage.ui, ViewKind::Main, vec![mesh.face]);
    let MeasureItemView::Face { surface, area, .. } = &measured.items[0] else {
        panic!("a Face")
    };
    assert_eq!(*surface, SurfaceKind::Subd);
    assert!(*area > 60.0 && *area < 96.0, "{area}");
    let (reply, header, _) = cage.ui.send_raw(RequestBody::NormalMap {
        view: ViewKind::Main,
        faces: vec![mesh.face],
    });
    let ReplyResult::Ok {
        body: ReplyBody::NormalMap { map },
    } = reply.result
    else {
        panic!("a map")
    };
    assert_eq!(map.faces.len(), 1);
    assert_eq!(map.faces[0].face, mesh.face);
    let levels = &header["result"]["body"]["map"]["faces"][0]["levels"];
    assert_eq!(header_len(levels), triangles(view)[&mesh.face]);
    let (shown, views) = part(cage.ui.send(RequestBody::Edit {
        edit: FeatureEdit::SetAppearance {
            target: AppearanceTarget::Faces { faces: vec![mesh.face] },
            look: Some(look("chrome")),
        },
        quality: None,
    }));
    assert_eq!(shown.appearance.faces[0].faces, vec![mesh.face]);
    assert_eq!(materials(&views[0]), [(mesh.face, "chrome".to_string())]);
    assert!(views[0].faces.is_empty());
}
