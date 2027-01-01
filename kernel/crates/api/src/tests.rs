//! Tests over the session, request by request as the UI sends them: a sketch on Top with a rectangle, an extrusion,
//! a revolution and a sweep of its region, a new length with a preview, undo and redo, saving and opening, refused
//! requests and a caught bug.

use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use pm_protocol::debug::{DebugGeometry, DebugInspection, DebugObjectKind};
use pm_protocol::error::RequestError;
use pm_protocol::feature::{
    AngleFrom, AngularSpacing, AxisChoice, BaseAxis, BasePlane, BooleanOperation, ChamferCorner, ChamferMeasure,
    ChamferSet, CircularDirection, CircularSecond, ControlMove, ControlPlace, Coordinate, CurveFitView, CurveRebuild,
    DeleteFaceOption, Draft, EndCondition, ExtendEnd, ExtendShape, ExtrudeExtent, ExtrudeStart, FaceMotion, Fairing,
    FeatureParameter, FeatureSpec, FilletControl, FilletCrossSection, FilletSet, FilletSizeKind, FilletTransition,
    FreeformEdgeChoiceView, FreeformEdgeSpec, FreeformEntrySpec, FreeformFaceView, FreeformFrame, FreeformLayerSpec,
    FreeformMotion, FreeformSpans, FreeformStrokeSpec, FreeformTargetPart, FreeformTargetSpec, GuideInfluence,
    HelixSize, HoleEnd, HoleHead, HoleShape, HoleStart, HollowSide, InstanceIndex, KnitResult, LinearDirection,
    LipKind, LoftConnectionSpec, MeowPieceSpec, ModifiedInstance, Motion, MotionSpace, MoveFrame, MoveTargetView,
    NetSpace, OutlinePointView, Overflow, ParameterGeometryView, ParameterValue, ParameterView, PiecePick, PlaneChoice,
    PlaneDefinition, PlaneMiddle, PlanePick, PointChoice, PointDefinition, ProfilePointSpec, ProfileResult,
    ProjectionRebuild, ProjectionSense, PropagatesOver, RebuildMethod, RevolveExtent, Seed, SeedParameterView,
    SurfaceLine, SurfaceOrigin, SurfaceParameter, SweepOrientation, ThickenSide, ThinWallSpec, Thread, ThreadExtent,
    ToolOperation, TrimKeep, TrimPieceView, TrimTool, UpTo, UpToGiven, Variation, VariedNumber, Vary,
};
use pm_protocol::interference::{BodyInterferenceView, ContactView, MeetingView};
use pm_protocol::measure::{
    ContinuityLevel, ContinuityScope, ContinuityStatus, ContinuityTolerancesView, MassPropertiesView,
};
use pm_protocol::model::{MeshQualityView, ModelView, ThreadHoleView, ThreadView, ViewKind};
use pm_protocol::name::NameBody;
use pm_protocol::part::{
    FeatureEdit, FeatureStatus, NamedBody, PartView, Reply, ReplyBody, ReplyResult, Request, RequestBody,
    StlAccuracyView, StlDeviationView, StlFormatView,
};
use pm_protocol::sketch::{
    ConstraintSpec, CurveImageKind, CurveImageView, CurvePoint, DerivationKindSpec, DimensionPick, EntitySpec,
    PierceNear, SegmentEndView, ShapeSpec, SketchChamferSpec, SketchOp, SketchPointView, SketchRef, SketchView,
    SnapKindView, SnapPointView, SplitPlaceSpec, TurnCopyView, TurnedRef,
};
use pm_protocol::variables::{DriverView, NumberKindView};
use pm_protocol::{Bytes, NameId, NameNode, PROTOCOL_VERSION};
use pm_sketch::{CHAMFER_CREATES, FILLET_CREATES, SPLIT_PIECES};
use pm_trace::{Counter, Span, Trace, TraceItem};

mod assembly;
mod evaluate;
mod extrude_curves;
mod held_references;
mod import_codes;
mod in_context_sketch;
mod optimization;
mod shared_stretches;
mod sketch_conic;
mod sketch_history;
mod sketch_offset;
mod sketch_pattern;
mod sketch_perpendicular;
mod sketch_tools;
mod spatial_regions;
mod subd;
mod subd_codes;
mod subd_frames;
mod subd_intersection_path;
mod subd_session;
mod subd_tools;
mod subd_tools_cases;
mod subd_tools_curved;
mod subd_tools_matches;
mod subd_tools_wire;
mod subd_user_faces;
mod transform_sketch;
mod translation;
mod variable_mapping;
mod variables;
mod xray;

use crate::{BugFile, BugId, BugSink, Session, SessionConfig, StopToken, TraceLevel, monotonic_clock};

/// Counts the reproduction files.
#[derive(Default)]
struct Count(AtomicU64);

impl BugSink for Count {
    fn write(&self, _file: BugFile) -> BugId {
        BugId {
            number: self.0.fetch_add(1, Ordering::Relaxed) + 1,
        }
    }
}

/// A session and the number of its next request.
struct Ui {
    session: Session,
    next: u32,
    /// Every name node the session sent, as the UI's table of names keeps them.
    nodes: Vec<NameNode>,
}

impl Ui {
    fn new() -> Ui {
        let session = Session::new(SessionConfig {
            sink: Arc::new(Count::default()),
            build: "test".to_string(),
        });
        Ui {
            session,
            next: 1,
            nodes: Vec::new(),
        }
    }

    /// Sends a request and returns the reply and the header as JSON (for the buffers).
    fn send_raw(&mut self, body: RequestBody) -> (Reply, serde_json::Value, Vec<u8>) {
        self.send_until_stopped(body, &StopToken::new())
    }

    fn send_until_stopped(&mut self, body: RequestBody, stop: &StopToken) -> (Reply, serde_json::Value, Vec<u8>) {
        let id = self.next;
        self.next += 1;
        let request = serde_json::to_vec(&Request { id, body }).expect("serializes");
        let envelope = self.session.handle(&request, stop);
        let (reply, header) = decode(&envelope);
        assert_eq!(reply.id, id);
        self.nodes.extend(reply.names.iter().cloned());
        (reply, header, envelope)
    }

    /// The structure of the name `id` as text, from the nodes the session sent: equal for the same name in any
    /// session.
    fn text(&self, id: NameId) -> String {
        let node = self
            .nodes
            .iter()
            .find(|n| n.id == id)
            .expect("the session sent the node");
        let list = |ids: &[NameId]| ids.iter().map(|&i| self.text(i)).collect::<Vec<_>>().join(", ");
        match &node.body {
            NameBody::Numbered { owner, kind, number } => {
                format!(
                    "{}{kind} {number}",
                    owner.map_or(String::new(), |o| format!("{} / ", self.text(o)))
                )
            }
            NameBody::Created { creator, role, sources } => {
                format!("{} · {role}({})", self.text(*creator), list(sources))
            }
            NameBody::Edge { faces } => format!("Edge({})", list(faces)),
            NameBody::Vertex { around } => format!("Vertex({})", list(around)),
            NameBody::Merged { parts } => format!("Merged({})", list(parts)),
            NameBody::Linked { base, link } => format!(
                "{} <{} {} {}({} / {}) {:?} {:?}>",
                self.text(*base),
                self.text(link.feature),
                link.kind,
                link.evidence.kind,
                list(&link.evidence.names),
                link.evidence
                    .numbers
                    .iter()
                    .map(f64::to_string)
                    .collect::<Vec<_>>()
                    .join(", "),
                link.rank,
                link.ambiguous,
            ),
        }
    }

    fn send(&mut self, body: RequestBody) -> ReplyBody {
        match self.send_raw(body).0.result {
            ReplyResult::Ok { body } => body,
            ReplyResult::Failed { error } => panic!("refused: {error:?}"),
        }
    }

    fn refused(&mut self, body: RequestBody) -> RequestError {
        match self.send_raw(body).0.result {
            ReplyResult::Ok { body } => panic!("carried out: {body:?}"),
            ReplyResult::Failed { error } => error,
        }
    }
}

/// The reply and the header of an envelope.
fn decode(envelope: &[u8]) -> (Reply, serde_json::Value) {
    let header = pm_protocol::split_envelope(envelope).expect("an envelope").header;
    (
        serde_json::from_slice(header).expect("a reply"),
        serde_json::from_slice(header).expect("JSON"),
    )
}

fn part(body: ReplyBody) -> (PartView, Vec<ModelView>) {
    match body {
        ReplyBody::Part { part, views, .. } => (part, views),
        ReplyBody::SketchClosed {
            part: Some(part),
            views,
            ..
        } => (part, views),
        other => panic!("not a part: {other:?}"),
    }
}

/// The part, the changes of the views and the locations of the parameters of the answer to a preview.
fn previewed(body: ReplyBody) -> (PartView, Vec<ModelView>, Vec<ParameterView>) {
    match body {
        ReplyBody::Previewed {
            part,
            views,
            parameters,
            ..
        } => (part, views, parameters),
        other => panic!("not a preview: {other:?}"),
    }
}

fn sketch(body: ReplyBody) -> (SketchView, Vec<ModelView>) {
    match body {
        ReplyBody::Sketch { sketch, views } => (*sketch, views),
        other => panic!("not a sketch: {other:?}"),
    }
}

fn created(op: u32) -> SketchRef {
    SketchRef::Created { op, index: 0 }
}

/// A rectangle of `width` × `height` from the origin as one batch: four points (0–3), four lines (4–7), horizontal
/// and vertical (8–11), as the rectangle tool builds it.
fn rectangle(width: f64, height: f64) -> Vec<SketchOp> {
    let corners = [
        [0.0, 0.0, 0.0],
        [width, 0.0, 0.0],
        [width, height, 0.0],
        [0.0, height, 0.0],
    ];
    let mut ops: Vec<SketchOp> = corners
        .iter()
        .map(|&position| SketchOp::AddPoint { position })
        .collect();
    for i in 0..4 {
        ops.push(SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: created(i),
                end: created((i + 1) % 4),
            },
            construction: false,
        });
    }
    for (line, horizontal) in [(4, true), (5, false), (6, true), (7, false)] {
        let line = created(line);
        ops.push(SketchOp::AddConstraint {
            constraint: if horizontal {
                ConstraintSpec::HorizontalLine { line }
            } else {
                ConstraintSpec::VerticalLine { line }
            },
        });
    }
    ops
}

fn blind(regions: Vec<NameId>, length: f64) -> FeatureSpec {
    FeatureSpec::Extrude {
        profile: regions,
        extent: ExtrudeExtent::OneSide {
            end: EndCondition::Blind { length },
        },
        flip: false,
        second_draft: None,
        direction: None,
        draft: None,
        start: ExtrudeStart::Sketch,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
    }
}

/// Bodies as the seed of a pattern or a mirror: each copy a body of its own, or with `merge` added to the bodies
/// themselves (merge solids).
fn bodies_seed(bodies: Vec<NameId>, merge: bool) -> Seed {
    let operation = if merge {
        ToolOperation::Add { scope: bodies.clone() }
    } else {
        ToolOperation::NewBody
    };
    Seed::Bodies { bodies, operation }
}

/// A session with the 20 × 10 rectangle of `rectangle_on_top` extruded blind by `length`; returns the region and the
/// extrusion.
fn block(ui: &mut Ui, length: f64) -> (NameId, NameId, Vec<ModelView>) {
    let (region, _) = rectangle_on_top(ui);
    let (extruded, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], length),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(extruded.features.len(), 2);
    assert_eq!(extruded.features[1].status, FeatureStatus::Ok);
    (region, extruded.features[1].name, views)
}

/// The first face of `view` whose name contains `part`.
fn face_named(ui: &Ui, view: &ModelView, part: &str) -> NameId {
    view.bodies[0]
        .faces
        .iter()
        .copied()
        .find(|&f| ui.text(f).contains(part))
        .unwrap_or_else(|| panic!("a face {part}"))
}

/// The block 20 × 10 × 10 with its lid rounded by a fillet of radius 2; returns the fillet and the views of the rounded
/// block.
fn rounded_block(ui: &mut Ui) -> (NameId, Vec<ModelView>) {
    let (_, _, views) = block(ui, 10.0);
    let lid = face_named(ui, &views[0], "· End(");
    let (part, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Fillet {
                sets: vec![FilletSet {
                    targets: vec![lid],
                    size: 2.0,
                    controls: Vec::new(),
                }],
                size_kind: FilletSizeKind::Radius,
                propagate: true,
                propagates_over: PropagatesOver::BodyAsRounded,
                overflow: Overflow::ByConvexity,
                cross_section: FilletCrossSection::Circular,
                transition: FilletTransition::Straight,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(part.features[2].status, FeatureStatus::Ok);
    (part.features[2].name, views)
}

/// Shows the sketch or construction plane `feature` again after a feature consumed and hid it, as the user does to go
/// on working with it; returns the part and the views.
fn show(ui: &mut Ui, feature: NameId) -> (PartView, Vec<ModelView>) {
    part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Hide { feature, hidden: false },
        quality: None,
    }))
}

/// A session with a 20 × 10 rectangle on Top from the origin, not extruded; returns its region and the sketch.
fn rectangle_on_top(ui: &mut Ui) -> (NameId, SketchView) {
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
    let sketch_feature = part_view.features[0].name;
    let (opened, views) = sketch(ui.send(RequestBody::OpenSketch {
        feature: sketch_feature,
        quality: None,
    }));
    assert_eq!(opened.feature, sketch_feature);
    assert_eq!(views.len(), 1);
    assert_eq!(views[0].kind, ViewKind::Base);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: rectangle(20.0, 10.0),
    }));
    // The corners and the origin.
    assert_eq!(drawn.points.len(), 5);
    assert!(
        drawn
            .points
            .iter()
            .any(|p| p.name == drawn.origin && p.position == [0.0; 3] && p.defined)
    );
    assert_eq!(drawn.entities.len(), 4);
    assert_eq!(drawn.constraints.len(), 4);
    assert_eq!(drawn.regions.len(), 1);
    assert_eq!(drawn.created.len(), 12);
    assert!(drawn.can_undo);
    let (closed, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert_eq!(closed.features[0].status, FeatureStatus::Ok);
    let region = views[0].sketches[0].regions[0].name;
    assert_eq!(region, drawn.regions[0].name);
    (region, drawn)
}

#[test]
fn the_handshake_tells_the_version_and_the_base_planes() {
    let mut ui = Ui::new();
    let ReplyBody::Hello {
        version,
        build,
        base_planes,
    } = ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    })
    else {
        panic!("a handshake")
    };
    assert_eq!(version, PROTOCOL_VERSION);
    assert_eq!(build, "test");
    assert_eq!(base_planes.len(), 3);
    assert_eq!(base_planes[0].plane, BasePlane::Top);
    assert_eq!(base_planes[0].frame.z, [0.0, 0.0, 1.0]);
}

#[test]
fn the_handshake_of_another_protocol_version_is_refused() {
    let mut ui = Ui::new();
    for version in [PROTOCOL_VERSION - 1, PROTOCOL_VERSION + 1] {
        assert_eq!(
            ui.refused(RequestBody::Hello { version }),
            RequestError::ProtocolVersion {
                kernel: PROTOCOL_VERSION
            }
        );
    }
}

#[test]
fn a_rectangle_extrudes_into_a_block_of_six_faces() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let main = &views[0];
    assert_eq!(main.kind, ViewKind::Main);
    assert_eq!(main.bodies.len(), 1);
    assert!(main.bodies[0].solid);
    assert_eq!(main.bodies[0].faces.len(), 6);
    assert_eq!(main.faces.len(), 6);
    assert!(main.removed_faces.is_empty());
    for face in &main.faces {
        assert_eq!(face.body, main.bodies[0].name);
        assert_eq!(face.edges.len(), 4);
        assert_eq!(face.vertices.len(), 4);
    }
    assert!(
        main.sketches.is_empty(),
        "the extrusion consumes its sketch, which the views leave out"
    );
}

#[test]
fn faces_tell_whether_they_are_planar() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    assert!(views[0].faces.iter().all(|face| face.planar));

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
    ui.send(RequestBody::OpenSketch {
        feature: part_view.features[0].name,
        quality: None,
    });
    ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [0.0, 0.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Circle {
                    center: created(0),
                    radius: 5.0,
                },
                construction: false,
            },
        ],
    });
    let (_, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let region = views[0].sketches[0].regions[0].name;
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let planar = views[0].faces.iter().filter(|face| face.planar).count();
    assert_eq!(
        (views[0].faces.len(), planar),
        (3, 2),
        "a cylinder: two planar caps and a mantle"
    );
}

#[test]
fn every_name_a_reply_refers_to_is_sent_once() {
    let mut ui = Ui::new();
    let mut known = std::collections::BTreeSet::new();
    ui.send(RequestBody::NewPart { quality: None });
    let (reply, _, _) = ui.send_raw(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    });
    for node in &reply.names {
        assert!(known.insert(node.id), "{:?} is sent twice", node.id);
    }
    let ReplyResult::Ok { body } = reply.result else {
        panic!("carried out")
    };
    let (view, _) = part(body);
    assert!(known.contains(&view.features[0].name));
    let (again, _, _) = ui.send_raw(RequestBody::EndPreview);
    assert!(again.names.is_empty());
}

#[test]
fn previews_report_changed_objects_independently_of_quality_and_leave_other_bodies_out() {
    let mut ui = Ui::new();
    let (region, _, first) = block(&mut ui, 10.0);
    let unchanged = first[0].bodies[0].faces.clone();
    let (part, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 20.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let target = part.features[2].name;
    let expected = views[0].bodies[1].faces.clone();
    for quality in [None, Some(MeshQualityView { chord: 0.5, angle: 0.5 })] {
        let reply = ui.send(RequestBody::Preview {
            edit: FeatureEdit::Replace {
                feature: target,
                spec: blind(vec![region], 30.0),
                expressions: Vec::new(),
            },
            quality,
        });
        let ReplyBody::Previewed { changed_objects, .. } = reply else {
            panic!("a preview reply")
        };
        assert!(unchanged.iter().all(|face| !changed_objects.contains(face)));
        assert!(expected.iter().all(|face| changed_objects.contains(face)));
        assert_eq!(changed_objects.len(), expected.len());
    }
}

#[test]
fn a_fillet_preview_keeps_the_original_sharp_input_and_leaves_its_bottom_unchanged() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (part, _) = part(ui.send(RequestBody::OpenPart {
        content: include_str!("../../../parts/fillet/lid-of-a-block.part.json").to_string(),
        quality: None,
    }));
    let feature = part.features[2].clone();
    let before = ui.send(RequestBody::SavePart);
    let ReplyBody::Views { views } = ui.send(RequestBody::FeatureInput {
        feature: feature.name,
        quality: None,
    }) else {
        panic!("input views")
    };
    assert_eq!(views[0].kind, ViewKind::Base);
    assert_eq!(
        views[0].bodies[0].faces.len(),
        6,
        "the original sharp block, not the applied fillet"
    );
    let bottom = views[0].bodies[0]
        .faces
        .iter()
        .copied()
        .find(|&face| ui.text(face).contains("Start("))
        .expect("the bottom cap");
    assert_eq!(
        ui.send(RequestBody::SavePart),
        before,
        "reading the input changes no model or history"
    );
    let ReplyBody::Previewed {
        changed_objects, views, ..
    } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: feature.name,
            spec: feature.spec,
            expressions: Vec::new(),
        },
        quality: None,
    })
    else {
        panic!("preview")
    };
    assert!(
        !changed_objects.contains(&bottom),
        "the untouched bottom must not be a ghost"
    );
    let mut blends: Vec<_> = views[0].bodies[0]
        .faces
        .iter()
        .copied()
        .filter(|&face| !views[1].bodies[0].faces.contains(&face))
        .collect();
    assert!(!blends.is_empty());
    blends.sort();
    assert_eq!(
        changed_objects, blends,
        "only the blends are new geometry, not the side and top faces they trim"
    );
}

#[test]
fn a_preview_without_a_new_surface_reports_the_faces_whose_boundary_changes() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (part, _) = part(ui.send(RequestBody::OpenPart {
        content: include_str!("../../../parts/boolean-feature/intersect-three-cylinders.part.json").to_string(),
        quality: None,
    }));
    let feature = part.features.last().expect("the boolean").clone();
    let ReplyBody::Previewed { changed_objects, .. } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: feature.name,
            spec: feature.spec,
            expressions: Vec::new(),
        },
        quality: None,
    }) else {
        panic!("a preview reply")
    };
    assert!(!changed_objects.is_empty(), "the trimmed faces are all there is to see");
}

#[test]
fn previewing_an_earlier_feature_does_not_build_or_show_later_features() {
    let mut ui = Ui::new();
    let (region, first, _) = block(&mut ui, 10.0);
    ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 20.0),
            expressions: Vec::new(),
        },
        quality: None,
    });
    let (preview, views, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: first,
            spec: blind(vec![region], 15.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(preview.rollback, 2);
    assert_eq!(views[0].bodies.len(), 1);
    assert_eq!(preview.features[2].status, FeatureStatus::NotComputed);
    let (actual, views) = part(ui.send(RequestBody::EndPreview));
    assert_eq!(actual.rollback, 3);
    assert_eq!(actual.features[2].status, FeatureStatus::Ok);
    assert!(views.is_empty());
}

#[test]
fn a_new_length_is_previewed_then_applied_and_keeps_the_names() {
    let mut ui = Ui::new();
    let (region, extrude, views) = block(&mut ui, 10.0);
    let faces: Vec<NameId> = views[0].bodies[0].faces.clone();
    let edit = FeatureEdit::Replace {
        feature: extrude,
        spec: blind(vec![region], 20.0),
        expressions: Vec::new(),
    };
    let (previewed, views, parameters) = previewed(ui.send(RequestBody::Preview {
        edit: edit.clone(),
        quality: None,
    }));
    assert_eq!(previewed.features[1].spec, blind(vec![region], 20.0));
    assert_eq!(views[0].kind, ViewKind::Preview);
    assert!(views[0].reset);
    assert_eq!(views[0].bodies[0].faces, faces);
    assert_eq!(views[1].kind, ViewKind::Base);
    let [
        ParameterView {
            parameter: FeatureParameter::Extent,
            geometry: ParameterGeometryView::Linear { frame, rate: 1.0 },
        },
    ] = parameters[..]
    else {
        panic!("the one length of the extrusion: {parameters:?}");
    };
    assert_eq!(
        (frame.origin, frame.x),
        ([10.0, 5.0, 0.0], [0.0, 0.0, 1.0]),
        "the length from the middle of the rectangle up along the normal of Top"
    );
    let (ended, views) = part(ui.send(RequestBody::EndPreview));
    assert_eq!(ended.features[1].spec, blind(vec![region], 10.0));
    assert!(views.is_empty());
    let (applied, views) = part(ui.send(RequestBody::Edit { edit, quality: None }));
    assert_eq!(applied.features[1].spec, blind(vec![region], 20.0));
    assert!(applied.can_undo);
    assert!(!views[0].reset);
    assert_eq!(views[0].bodies[0].faces, faces);
    assert_eq!(views[0].faces.len(), 6, "every face moved or grew");
    assert!(views[0].removed_faces.is_empty());
    let (undone, views) = part(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(undone.features[1].spec, blind(vec![region], 10.0));
    assert!(undone.can_redo);
    assert_eq!(views[0].faces.len(), 6);
    let (redone, _) = part(ui.send(RequestBody::Redo { quality: None }));
    assert_eq!(redone.features[1].spec, blind(vec![region], 20.0));
}

#[test]
fn a_stopped_edit_leaves_the_session_as_before() {
    let mut ui = Ui::new();
    let (region, extrude, _) = block(&mut ui, 10.0);
    let edit = FeatureEdit::Replace {
        feature: extrude,
        spec: blind(vec![region], 20.0),
        expressions: Vec::new(),
    };
    let stop = StopToken::new();
    stop.stop();
    let (reply, _, _) = ui.send_until_stopped(
        RequestBody::Edit {
            edit: edit.clone(),
            quality: None,
        },
        &stop,
    );
    assert_eq!(
        reply.result,
        ReplyResult::Failed {
            error: RequestError::Stopped
        }
    );
    // The stopped edit left no step in the history: undo takes back the extrusion itself.
    let (undone, _) = part(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(undone.features.len(), 1, "only the sketch is left");
    let (redone, _) = part(ui.send(RequestBody::Redo { quality: None }));
    assert_eq!(redone.features[1].spec, blind(vec![region], 10.0));
    let (applied, _) = part(ui.send(RequestBody::Edit { edit, quality: None }));
    assert_eq!(
        applied.features[1].spec,
        blind(vec![region], 20.0),
        "the session goes on"
    );
}

#[test]
fn a_feature_cannot_move_before_one_it_depends_on_and_the_refusal_names_it() {
    let mut ui = Ui::new();
    let (_, extrude, _) = block(&mut ui, 10.0);
    let (before, _) = part(ui.send(RequestBody::EndPreview));
    let sketch = before.features[0].name;
    // The extrusion before the sketch it extrudes, the sketch behind the extrusion: either names the other feature.
    for (feature, to, other) in [(extrude, 0, sketch), (sketch, 1, extrude)] {
        let error = ui.refused(RequestBody::Edit {
            edit: FeatureEdit::Move { feature, to },
            quality: None,
        });
        let RequestError::Refused { error } = &error else {
            panic!("a refused move, got {error:?}")
        };
        assert_eq!(error.code, "Reorder.DependsOn");
        assert_eq!(error.objects, [other]);
    }
    let (after, _) = part(ui.send(RequestBody::EndPreview));
    assert_eq!(after, before, "the part is unchanged");
}

#[test]
fn a_removed_feature_leaves_the_part_and_its_body_the_view_and_undo_brings_both_back() {
    let mut ui = Ui::new();
    let (_, extrude, views) = block(&mut ui, 10.0);
    let faces = views[0].bodies[0].faces.clone();
    let (removed, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Remove { feature: extrude },
        quality: None,
    }));
    assert_eq!(removed.features.len(), 1);
    assert_ne!(removed.features[0].name, extrude);
    assert!(views[0].bodies.is_empty());
    assert_eq!(views[0].removed_faces.len(), faces.len());
    let (undone, views) = part(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(undone.features.len(), 2);
    assert_eq!(undone.features[1].name, extrude);
    assert_eq!(views[0].bodies[0].faces, faces);
}

#[test]
fn several_changes_are_one_step_and_refused_as_a_whole() {
    let mut ui = Ui::new();
    let (_, extrude, _) = block(&mut ui, 10.0);
    let (before, _) = part(ui.send(RequestBody::EndPreview));
    let sketch = before.features[0].name;
    let several = |edits: Vec<FeatureEdit>| RequestBody::Edit {
        edit: FeatureEdit::Several { edits },
        quality: None,
    };
    let suppress = |feature: NameId| FeatureEdit::Suppress {
        feature,
        suppressed: true,
    };
    // The sketch cannot move behind the extrusion: the extrusion is not suppressed either.
    let refused = ui.refused(several(vec![
        suppress(extrude),
        FeatureEdit::Move { feature: sketch, to: 1 },
    ]));
    assert!(
        matches!(refused, RequestError::Refused { ref error } if error.code == "Reorder.DependsOn"),
        "{refused:?}"
    );
    assert!(matches!(
        ui.refused(several(Vec::new())),
        RequestError::BadRequest { .. }
    ));
    let (same, _) = part(ui.send(RequestBody::EndPreview));
    assert_eq!(same, before);
    // The sketch goes before the extrusion that needs it: the part is only regenerated without both.
    let (left, views) = part(ui.send(several(vec![
        FeatureEdit::Remove { feature: sketch },
        FeatureEdit::Remove { feature: extrude },
    ])));
    assert!(left.features.is_empty() && views[0].bodies.is_empty());
    let (back, views) = part(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(back.features, before.features);
    assert_eq!(views[0].bodies.len(), 1);
}

#[test]
fn an_unchanged_view_sends_no_mesh_again() {
    let mut ui = Ui::new();
    let (_, extrude, _) = block(&mut ui, 10.0);
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::SetRollback { position: 2 },
        quality: None,
    }));
    assert!(views[0].faces.is_empty());
    let (rolled, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::SetRollback { position: 1 },
        quality: None,
    }));
    assert_eq!(rolled.features[1].status, FeatureStatus::NotComputed);
    assert!(views[0].bodies.is_empty());
    assert_eq!(views[0].removed_faces.len(), 6);
    let (suppressed, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Suppress {
            feature: extrude,
            suppressed: true,
        },
        quality: None,
    }));
    assert!(suppressed.features[1].suppressed);
}

#[test]
fn a_hidden_sketch_leaves_the_views_stays_extruded_and_is_saved() {
    let mut ui = Ui::new();
    let (region, extrude, _) = block(&mut ui, 10.0);
    let (blocked, _) = part(ui.send(RequestBody::EndPreview));
    let sketch_feature = blocked.features[0].name;
    assert!(blocked.features[0].hidden, "the extrusion consumed its sketch");
    let (shown, views) = show(&mut ui, sketch_feature);
    assert!(!shown.features[0].hidden && !shown.features[1].hidden);
    assert_eq!(views[0].sketches.len(), 1);
    let hide = |hidden| RequestBody::Edit {
        edit: FeatureEdit::Hide {
            feature: sketch_feature,
            hidden,
        },
        quality: None,
    };

    let (hidden, views) = part(ui.send(hide(true)));
    assert!(hidden.features[0].hidden);
    assert!(hidden.can_undo, "hiding is a step of the history");
    assert!(views[0].sketches.is_empty());
    assert_eq!(views[0].bodies.len(), 1);
    assert!(
        views[0].faces.is_empty(),
        "hiding regenerates nothing, so no mesh is sent again"
    );

    let (previewed, views, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: extrude,
            spec: blind(vec![region], 20.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(
        previewed.features[1].status,
        FeatureStatus::Ok,
        "the hidden region still extrudes"
    );
    assert_eq!(views.len(), 3);
    assert_eq!(
        views[0].sketches.len(),
        1,
        "the preview shows the hidden sketch the edited extrusion consumes"
    );
    assert_eq!(views[1].sketches.len(), 1, "so does the original input");
    assert_eq!(views[2].kind, ViewKind::Reference);
    assert_eq!(
        views[2].sketches.len(),
        1,
        "the reference overlay has every sketch of the input"
    );
    assert!(
        views[2].faces.is_empty(),
        "reference overlays reuse visible input topology"
    );
    ui.send(RequestBody::EndPreview);

    sketch(ui.send(RequestBody::OpenSketch {
        feature: sketch_feature,
        quality: None,
    }));
    ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [30.0, 0.0, 0.0],
        }],
    });
    let (finished, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert!(finished.features[0].hidden, "an edited sketch stays hidden");
    assert!(views[0].sketches.is_empty());

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (opened, views) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
    assert!(opened.features[0].hidden);
    assert!(views[0].sketches.is_empty());

    let (undone, _) = part(ui.send(RequestBody::Undo { quality: None }));
    assert!(
        undone.features[0].hidden,
        "undo goes back over the edit of the sketch first"
    );
    let (undone, views) = part(ui.send(RequestBody::Undo { quality: None }));
    assert!(!undone.features[0].hidden);
    assert_eq!(views[0].sketches.len(), 1);
    let (_, views) = part(ui.send(hide(false)));
    assert_eq!(views[0].sketches.len(), 1, "showing a shown sketch changes nothing");

    let error = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Hide {
            feature: extrude,
            hidden: true,
        },
        quality: None,
    });
    assert!(matches!(error, RequestError::BadRequest { .. }), "{error:?}");
}

/// Inserts a sketch on Top in the open part with a `width` × `height` rectangle from the origin; returns the sketch
/// feature and its region.
fn rectangle_sketch(ui: &mut Ui, width: f64, height: f64) -> (NameId, NameId) {
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = inserted.features.last().expect("the new sketch").name;
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: rectangle(width, height),
    }));
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    (feature, drawn.regions[0].name)
}

/// The sketch features a view shows.
fn shown_sketches(view: &ModelView) -> Vec<NameId> {
    view.sketches.iter().map(|s| s.feature).collect()
}

#[test]
fn an_extrusion_consumes_its_sketch_in_one_step_of_the_history() {
    let mut ui = Ui::new();
    let (_, extrude, views) = block(&mut ui, 10.0);
    let (blocked, _) = part(ui.send(RequestBody::EndPreview));
    let sketch_feature = blocked.features[0].name;
    assert_eq!(blocked.features[0].consumed_by, Some(extrude));
    assert!(blocked.features[0].hidden, "the consumed sketch is hidden");
    assert_eq!(blocked.features[1].consumed_by, None, "nothing consumes an extrusion");
    assert!(views[0].sketches.is_empty());

    let (undone, views) = part(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(
        undone.features.len(),
        1,
        "one undo takes the extrusion and the hiding back"
    );
    assert_eq!(undone.features[0].name, sketch_feature);
    assert!(!undone.features[0].hidden && undone.features[0].consumed_by.is_none());
    assert_eq!(shown_sketches(&views[0]), [sketch_feature]);
}

#[test]
fn a_consumed_sketch_keeps_what_the_user_set_and_returns_when_nothing_consumes_it() {
    let mut ui = Ui::new();
    let (region, extrude, _) = block(&mut ui, 10.0);
    let (blocked, _) = part(ui.send(RequestBody::EndPreview));
    let sketch_feature = blocked.features[0].name;
    show(&mut ui, sketch_feature);
    let (replaced, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: extrude,
            spec: blind(vec![region], 20.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert!(
        !replaced.features[0].hidden,
        "a sketch the extrusion consumed before keeps being shown"
    );
    assert_eq!(shown_sketches(&views[0]), [sketch_feature]);

    part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Hide {
            feature: sketch_feature,
            hidden: true,
        },
        quality: None,
    }));
    let (removed, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Remove { feature: extrude },
        quality: None,
    }));
    assert!(
        !removed.features[0].hidden && removed.features[0].consumed_by.is_none(),
        "a sketch nothing consumes any more is shown again"
    );
    assert_eq!(shown_sketches(&views[0]), [sketch_feature]);
    let (undone, _) = part(ui.send(RequestBody::Undo { quality: None }));
    assert!(undone.features[0].hidden && undone.features[0].consumed_by == Some(extrude));
}

#[test]
fn the_views_of_an_edit_show_the_hidden_sketches_the_feature_consumes_and_no_other() {
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let (other, other_region) = rectangle_sketch(&mut ui, 4.0, 3.0);
    let (blocked, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let (consumed, extrude) = (blocked.features[0].name, blocked.features[2].name);
    let (hidden, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Hide {
            feature: other,
            hidden: true,
        },
        quality: None,
    }));
    assert!(hidden.features[0].hidden && hidden.features[1].hidden);
    assert_eq!(
        hidden.features[1].consumed_by, None,
        "the other sketch is hidden by the user"
    );
    assert!(views[0].sketches.is_empty());

    // Opening the extrusion: its input shows the sketch it consumes, not the other hidden one.
    let ReplyBody::Views { views } = ui.send(RequestBody::FeatureInput {
        feature: extrude,
        quality: None,
    }) else {
        panic!("views")
    };
    assert_eq!(views[0].kind, ViewKind::Base);
    assert_eq!(shown_sketches(&views[0]), [consumed]);

    let (edited, views, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: extrude,
            spec: blind(vec![region], 20.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert!(edited.features[0].hidden, "the part keeps the sketch hidden");
    assert_eq!(views[0].kind, ViewKind::Preview);
    assert_eq!(shown_sketches(&views[0]), [consumed]);
    assert_eq!(views[1].kind, ViewKind::Base);
    assert_eq!(shown_sketches(&views[1]), [consumed]);

    // Taking the region of the other sketch instead, the views show both while the extrusion is edited.
    let (_, views, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: extrude,
            spec: blind(vec![other_region], 20.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(shown_sketches(&views[0]), [consumed, other]);
    assert_eq!(shown_sketches(&views[1]), [consumed, other]);
    let (ended, views) = part(ui.send(RequestBody::EndPreview));
    assert!(ended.features[0].hidden && ended.features[1].hidden);
    assert!(views.is_empty(), "ending the preview leaves the main view as it was");

    // A new feature consumes in its preview, and the preview shows what it consumes.
    let (inserted, views, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: blind(vec![other_region], 2.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(inserted.features[1].consumed_by, Some(inserted.features[3].name));
    assert_eq!(shown_sketches(&views[0]), [other]);
}

#[test]
fn a_saved_part_opens_with_the_same_features_and_names() {
    let mut ui = Ui::new();
    let (region, _, views) = block(&mut ui, 10.0);
    // Shown again, the consumed sketch shows its region after the part is opened.
    let (blocked, _) = part(ui.send(RequestBody::EndPreview));
    show(&mut ui, blocked.features[0].name);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (before, _) = part(ui.send(RequestBody::EndPreview));
    let (opened, opened_views) = part(ui.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert_eq!(opened.features, before.features);
    assert!(!opened.can_undo);
    assert_eq!(opened_views[0].bodies, views[0].bodies);
    assert_eq!(opened_views[0].sketches[0].regions[0].name, region);
    let ReplyBody::PartFile { content: again } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(again, content);
    let mut fresh = Ui::new();
    let (other, _) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(other.features.len(), 2);
    assert_eq!(other.features[1].status, FeatureStatus::Ok);
    let (reply, _, _) = fresh.send_raw(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base {
                    plane: BasePlane::Front,
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    });
    let ReplyResult::Ok { body } = reply.result else {
        panic!("carried out")
    };
    let (next, _) = part(body);
    let node = reply
        .names
        .iter()
        .find(|n| n.id == next.features[2].name)
        .expect("the new feature's name is sent with the reply");
    assert_eq!(
        node.body,
        NameBody::Numbered {
            owner: None,
            kind: "Sketch".to_string(),
            number: 2
        }
    );
}

/// An extrusion blind by `length` as a surface: the contours of the regions and the chains of the curves of `profile`.
fn surface(profile: Vec<NameId>, length: f64) -> FeatureSpec {
    FeatureSpec::Extrude {
        profile,
        extent: ExtrudeExtent::OneSide {
            end: EndCondition::Blind { length },
        },
        flip: false,
        second_draft: None,
        direction: None,
        draft: None,
        start: ExtrudeStart::Sketch,
        result: ProfileResult::Surface,
    }
}

#[test]
fn an_extrusion_as_a_surface_builds_sheets_of_regions_and_curves_and_survives_the_file() {
    let mut ui = Ui::new();
    let (region, drawn) = rectangle_on_top(&mut ui);
    // The contour of the region: its four sides without caps, one sheet.
    let (extruded, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: surface(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(extruded.features[1].status, FeatureStatus::Ok);
    assert_eq!(extruded.features[1].spec, surface(vec![region], 10.0));
    assert_eq!(
        extruded.features[0].consumed_by,
        Some(extruded.features[1].name),
        "a surface consumes the sketch of its profile"
    );
    let main = &views[0];
    assert_eq!(main.bodies.len(), 1);
    assert!(!main.bodies[0].solid, "a sheet");
    assert_eq!(main.bodies[0].faces.len(), 4);
    // Two lines of the rectangle that share a corner, as curves alone: an open chain, a second sheet of two faces.
    let curves = vec![drawn.entities[0].name, drawn.entities[1].name];
    let (both, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: surface(curves.clone(), 4.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(both.features[2].status, FeatureStatus::Ok);
    assert_eq!(both.features[2].spec, surface(curves.clone(), 4.0));
    let bodies = &views[0].bodies;
    assert_eq!(bodies.len(), 2);
    assert!(bodies.iter().all(|body| !body.solid));
    let mut faces: Vec<usize> = bodies.iter().map(|body| body.faces.len()).collect();
    faces.sort_unstable();
    assert_eq!(faces, vec![2, 4]);
    // A profile without a region and a curve is no feature.
    let empty = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: surface(Vec::new(), 4.0),
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(empty, RequestError::BadRequest { .. }), "{empty:?}");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""result":{"type":"surface"}"#), "{content}");
    let (before, _) = part(ui.send(RequestBody::EndPreview));
    let (opened, opened_views) = part(ui.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert_eq!(opened.features, before.features, "the same names in the same session");
    assert_eq!(opened_views[0].bodies, views[0].bodies);
    // A curve bounds no area: as the profile of a solid it is a reference of the wrong kind, and the feature fails.
    let (solid, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: opened.features[2].name,
            spec: FeatureSpec::Extrude {
                profile: curves,
                extent: ExtrudeExtent::OneSide {
                    end: EndCondition::Blind { length: 4.0 },
                },
                flip: false,
                second_draft: None,
                direction: None,
                draft: None,
                start: ExtrudeStart::Sketch,
                result: ProfileResult::Solid {
                    operation: ToolOperation::NewBody,
                },
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &solid.features[2].status else {
        panic!("a solid of curves fails, got {:?}", solid.features[2].status);
    };
    assert_eq!(error.code, "Reference.WrongKind");
}

#[test]
fn a_broken_file_is_a_bad_request_and_changes_nothing() {
    let mut ui = Ui::new();
    block(&mut ui, 10.0);
    for content in ["{}", "not json", r#"{"format":"other","version":1}"#] {
        let error = ui.refused(RequestBody::OpenPart {
            content: content.to_string(),
            quality: None,
        });
        assert!(matches!(error, RequestError::BadRequest { .. }), "{error:?}");
    }
    let (still, _) = part(ui.send(RequestBody::EndPreview));
    assert_eq!(still.features.len(), 2);
}

#[test]
fn unsupported_and_wrong_requests_are_refused() {
    let mut ui = Ui::new();
    let (region, extrude, _) = block(&mut ui, 10.0);
    assert!(matches!(
        ui.refused(RequestBody::OpenSketch { feature: extrude, quality: None }),
        RequestError::BadRequest { detail } if detail.ends_with("edits no sketch")
    ));
    assert!(matches!(
        ui.refused(RequestBody::Edit {
            edit: FeatureEdit::Hide {
                feature: extrude,
                hidden: true,
            },
            quality: None,
        }),
        RequestError::BadRequest { detail } if detail.ends_with("shows nothing of its own to hide")
    ));
    let _ = region;
    let fillet = FeatureSpec::Fillet {
        sets: Vec::new(),
        size_kind: FilletSizeKind::Radius,
        propagate: false,
        propagates_over: PropagatesOver::BodyAsRounded,
        overflow: Overflow::ByConvexity,
        cross_section: FilletCrossSection::Circular,
        transition: FilletTransition::Straight,
    };
    assert!(matches!(
        ui.refused(RequestBody::Edit {
            edit: FeatureEdit::Insert { spec: fillet, expressions: Vec::new() },
            quality: None,
        }),
        RequestError::BadRequest { detail } if detail == "a fillet has at least one set"
    ));
    assert_eq!(
        ui.refused(RequestBody::EditSketch { ops: Vec::new() }),
        RequestError::WrongState {
            code: "SketchOpen".to_string()
        }
    );
    assert!(matches!(
        ui.refused(RequestBody::OpenSketch {
            feature: NameId(9999),
            quality: None
        }),
        RequestError::BadRequest { .. }
    ));
    let (reply, _, _) = {
        let envelope = ui
            .session
            .handle(b"{\"id\": 77, \"body\": {\"type\": \"nonsense\"}}", &StopToken::new());
        let (reply, header) = decode(&envelope);
        (reply, header, envelope)
    };
    assert_eq!(reply.id, 77);
    assert!(matches!(
        reply.result,
        ReplyResult::Failed {
            error: RequestError::BadRequest { .. }
        }
    ));
    let (view, _) = part(ui.send(RequestBody::EndPreview));
    assert_eq!(view.features.len(), 2);
}

#[test]
fn a_fillet_rounds_the_lid_fails_visibly_and_is_saved() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = views[0]
        .faces
        .iter()
        .map(|f| f.face)
        .find(|&f| ui.text(f).contains("· End("))
        .expect("the lid");
    let fillet = |radius: f64| FeatureSpec::Fillet {
        sets: vec![FilletSet {
            targets: vec![lid],
            size: radius,
            controls: Vec::new(),
        }],
        size_kind: FilletSizeKind::Radius,
        propagate: true,
        propagates_over: PropagatesOver::BodyAsRounded,
        overflow: Overflow::ByConvexity,
        cross_section: FilletCrossSection::Circular,
        transition: FilletTransition::Straight,
    };
    let (rounded, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: fillet(2.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(rounded.features[2].status, FeatureStatus::Ok);
    assert_eq!(
        views[0].bodies[0].faces.len(),
        10,
        "the lid, the bottom, four sides and four blends"
    );
    let blends = views[0]
        .faces
        .iter()
        .filter(|f| ui.text(f.face).contains("· Blend("))
        .count();
    assert_eq!(blends, 4);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (opened, _) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features.len(), 3);
    assert_eq!(opened.features[2].status, FeatureStatus::Ok);
    let (failed, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: rounded.features[2].name,
            spec: fillet(-1.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[2].status else {
        panic!("a radius below zero fails")
    };
    assert_eq!(error.code, "Parameter.LengthNotPositive");
    assert_eq!(error.numbers, vec![-1.0]);
    let (too_large, _, parameters) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: rounded.features[2].name,
            spec: fillet(20.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert!(matches!(too_large.features[2].status, FeatureStatus::Failed { .. }));
    assert_eq!(parameters.len(), 1, "a failed fillet still tells where its radius lies");
    assert_eq!(parameters[0].parameter, FeatureParameter::Size { set: 0 });
    let (_, _, none) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Suppress {
            feature: rounded.features[2].name,
            suppressed: true,
        },
        quality: None,
    }));
    assert!(none.is_empty(), "an edit that changes no parameters has no locations");
}

#[test]
fn a_chamfer_refuses_empty_sets_and_tells_where_its_numbers_lie_and_every_measure_survives_the_file() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = views[0]
        .faces
        .iter()
        .map(|f| f.face)
        .find(|&f| ui.text(f).contains("· End("))
        .expect("the lid");
    assert!(matches!(
        ui.refused(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec: FeatureSpec::Chamfer {
                    sets: Vec::new(),
                    propagate: true,
                    propagates_over: PropagatesOver::BodyAsRounded,
                    corner: ChamferCorner::Face,
                }, expressions: Vec::new()
            },
            quality: None,
        }),
        RequestError::BadRequest { detail } if detail == "a chamfer has at least one set"
    ));
    let chamfer = |measure: ChamferMeasure| FeatureSpec::Chamfer {
        sets: vec![ChamferSet {
            targets: vec![lid],
            measure,
        }],
        propagate: true,
        propagates_over: PropagatesOver::BodyAsRounded,
        corner: ChamferCorner::Face,
    };
    let bad = ChamferMeasure::OffsetAngle {
        width: 1.0,
        angle: 0.0,
        flip: false,
    };
    let (failed, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: chamfer(bad),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[2].status else {
        panic!("an angle of 0 fails")
    };
    assert_eq!(error.code, "Parameter.ChamferAngleOutOfRange");
    assert_eq!(error.numbers, vec![0.0]);
    let name = failed.features[2].name;
    let (_, _, parameters) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: name,
            spec: chamfer(ChamferMeasure::TwoOffsets {
                first: 1.0,
                second: 2.0,
                flip: true,
            }),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(
        parameters.iter().map(|p| p.parameter).collect::<Vec<_>>(),
        [
            FeatureParameter::ChamferFirst { set: 0 },
            FeatureParameter::ChamferSecond { set: 0 }
        ]
    );
    part(ui.send(RequestBody::EndPreview));
    for measure in [
        ChamferMeasure::Equal { width: 1.5 },
        ChamferMeasure::TwoOffsets {
            first: 1.0,
            second: 2.0,
            flip: true,
        },
        ChamferMeasure::OffsetAngle {
            width: 1.0,
            angle: 0.5,
            flip: true,
        },
    ] {
        let (edited, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Replace {
                feature: name,
                spec: chamfer(measure),
                expressions: Vec::new(),
            },
            quality: None,
        }));
        assert_eq!(edited.features[2].spec, chamfer(measure));
        let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
            panic!("a file")
        };
        let mut fresh = Ui::new();
        let (opened, _) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
        let FeatureSpec::Chamfer { sets, propagate, .. } = &opened.features[2].spec else {
            panic!("a chamfer: {:?}", opened.features[2].spec)
        };
        assert!(*propagate);
        assert_eq!(sets[0].measure, measure);
        assert_eq!(sets[0].targets.len(), 1);
    }
}

#[test]
fn the_overflow_of_a_fillet_survives_an_edit_and_the_file_which_writes_all_but_the_default() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = views[0]
        .faces
        .iter()
        .map(|f| f.face)
        .find(|&f| ui.text(f).contains("· End("))
        .expect("the lid");
    let fillet = |overflow: Overflow| FeatureSpec::Fillet {
        sets: vec![FilletSet {
            targets: vec![lid],
            size: 2.0,
            controls: Vec::new(),
        }],
        size_kind: FilletSizeKind::Radius,
        propagate: true,
        propagates_over: PropagatesOver::BodyAsRounded,
        overflow,
        cross_section: FilletCrossSection::Circular,
        transition: FilletTransition::Straight,
    };
    let (by_convexity, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: fillet(Overflow::ByConvexity),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(by_convexity.features[2].spec, fillet(Overflow::ByConvexity));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""overflow":"byConvexity""#), "{content}");
    let (opened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    let FeatureSpec::Fillet { overflow, .. } = opened.features[2].spec else {
        panic!("a fillet: {:?}", opened.features[2].spec)
    };
    assert_eq!(
        overflow,
        Overflow::ByConvexity,
        "a file without the field overflows by convexity"
    );
    // The round of 2 overflows no edge of the block of 10: every choice builds the same lid.
    for (choice, text) in [
        (Overflow::KeepEdge, "keepEdge"),
        (Overflow::KeepEdgeOrFallback, "keepEdgeOrFallback"),
        (Overflow::KeepSurface, "keepSurface"),
    ] {
        let (kept, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Replace {
                feature: by_convexity.features[2].name,
                spec: fillet(choice),
                expressions: Vec::new(),
            },
            quality: None,
        }));
        assert_eq!(kept.features[2].status, FeatureStatus::Ok);
        assert_eq!(kept.features[2].spec, fillet(choice));
        let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
            panic!("a file")
        };
        assert!(content.contains(&format!(r#""overflow":"{text}""#)), "{content}");
        let mut fresh = Ui::new();
        let (opened, _) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
        let FeatureSpec::Fillet { overflow, .. } = opened.features[2].spec else {
            panic!("a fillet: {:?}", opened.features[2].spec)
        };
        assert_eq!(overflow, choice);
    }
}

#[test]
fn the_body_whose_tangents_a_blend_follows_survives_an_edit_and_the_file_which_writes_all_but_the_default() {
    let fillet = |lid: NameId, propagates_over: PropagatesOver| FeatureSpec::Fillet {
        sets: vec![FilletSet {
            targets: vec![lid],
            size: 2.0,
            controls: Vec::new(),
        }],
        size_kind: FilletSizeKind::Radius,
        propagate: true,
        propagates_over,
        overflow: Overflow::ByConvexity,
        cross_section: FilletCrossSection::Circular,
        transition: FilletTransition::Straight,
    };
    let chamfer = |lid: NameId, propagates_over: PropagatesOver| FeatureSpec::Chamfer {
        sets: vec![ChamferSet {
            targets: vec![lid],
            measure: ChamferMeasure::Equal { width: 2.0 },
        }],
        propagate: true,
        propagates_over,
        corner: ChamferCorner::Face,
    };
    let over = |spec: &FeatureSpec| match spec {
        FeatureSpec::Fillet { propagates_over, .. } | FeatureSpec::Chamfer { propagates_over, .. } => *propagates_over,
        other => panic!("a fillet or a chamfer: {other:?}"),
    };
    let specs: [&dyn Fn(NameId, PropagatesOver) -> FeatureSpec; 2] = [&fillet, &chamfer];
    for spec in specs {
        let mut ui = Ui::new();
        let (_, _, views) = block(&mut ui, 10.0);
        let lid = views[0]
            .faces
            .iter()
            .map(|f| f.face)
            .find(|&f| ui.text(f).contains("· End("))
            .expect("the lid");
        let (rounded, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec: spec(lid, PropagatesOver::BodyAsRounded),
                expressions: Vec::new(),
            },
            quality: None,
        }));
        assert_eq!(rounded.features[2].status, FeatureStatus::Ok);
        let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
            panic!("a file")
        };
        assert!(content.contains(r#""propagatesOver":"bodyAsRounded""#), "{content}");
        let (opened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
        assert_eq!(
            over(&opened.features[2].spec),
            PropagatesOver::BodyAsRounded,
            "the file keeps the body as the rounds leave it"
        );
        // The lid of a block has no edge that is tangential only since a round: both choices build the same body.
        let (given, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Replace {
                feature: rounded.features[2].name,
                spec: spec(lid, PropagatesOver::BodyAsGiven),
                expressions: Vec::new(),
            },
            quality: None,
        }));
        assert_eq!(given.features[2].status, FeatureStatus::Ok);
        assert_eq!(given.features[2].spec, spec(lid, PropagatesOver::BodyAsGiven));
        let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
            panic!("a file")
        };
        assert!(content.contains(r#""propagatesOver":"bodyAsGiven""#), "{content}");
        let (opened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
        assert_eq!(over(&opened.features[2].spec), PropagatesOver::BodyAsGiven);
    }
}

#[test]
fn the_corner_of_a_chamfer_survives_an_edit_and_the_file_which_writes_only_the_mitre() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = views[0]
        .faces
        .iter()
        .map(|f| f.face)
        .find(|&f| ui.text(f).contains("· End("))
        .expect("the lid");
    let chamfer = |corner: ChamferCorner| FeatureSpec::Chamfer {
        sets: vec![ChamferSet {
            targets: vec![lid],
            measure: ChamferMeasure::Equal { width: 2.0 },
        }],
        propagate: true,
        propagates_over: PropagatesOver::BodyAsRounded,
        corner,
    };
    let corner_of = |spec: &FeatureSpec| match spec {
        FeatureSpec::Chamfer { corner, .. } => *corner,
        other => panic!("a chamfer: {other:?}"),
    };
    let (flat, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: chamfer(ChamferCorner::Face),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(flat.features[2].status, FeatureStatus::Ok);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""corner":"face""#), "{content}");
    let (opened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(
        corner_of(&opened.features[2].spec),
        ChamferCorner::Face,
        "a file without the field has the flat corner"
    );
    // The lid of a block has no corner of three chamfers: both choices build the same body.
    let (mitred, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: flat.features[2].name,
            spec: chamfer(ChamferCorner::Mitre),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(mitred.features[2].status, FeatureStatus::Ok);
    assert_eq!(mitred.features[2].spec, chamfer(ChamferCorner::Mitre));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""corner":"mitre""#), "{content}");
    let (opened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(corner_of(&opened.features[2].spec), ChamferCorner::Mitre);
}

#[test]
fn a_conic_fillet_goes_to_the_kernel_and_into_the_file_and_a_circle_is_not_written() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = views[0]
        .faces
        .iter()
        .map(|f| f.face)
        .find(|&f| ui.text(f).contains("· End("))
        .expect("the lid");
    let fillet = |cross_section: FilletCrossSection| FeatureSpec::Fillet {
        sets: vec![FilletSet {
            targets: vec![lid],
            size: 2.0,
            controls: Vec::new(),
        }],
        size_kind: FilletSizeKind::Radius,
        propagate: true,
        propagates_over: PropagatesOver::BodyAsRounded,
        overflow: Overflow::ByConvexity,
        cross_section,
        transition: FilletTransition::Straight,
    };
    let (circle, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: fillet(FilletCrossSection::Circular),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""crossSection":{"type":"circular"}"#), "{content}");
    let conic = FilletCrossSection::Conic { rho: 0.5 };
    let (parabola, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: circle.features[2].name,
            spec: fillet(conic),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(parabola.features[2].status, FeatureStatus::Ok);
    assert_eq!(parabola.features[2].spec, fillet(conic));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(
        content.contains(r#""crossSection":{"type":"conic","rho":0.5}"#),
        "{content}"
    );
    let (opened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    let FeatureSpec::Fillet { cross_section, .. } = opened.features[2].spec else {
        panic!("a fillet: {:?}", opened.features[2].spec)
    };
    assert_eq!(cross_section, conic);
    // The wire and the kernel convert into each other.
    for section in [FilletCrossSection::Circular, conic] {
        assert_eq!(
            crate::form::wire_cross_section(crate::form::kernel_cross_section(section)),
            section
        );
    }
}

#[test]
fn a_curvature_fillet_and_a_chord_width_go_to_the_kernel_and_into_the_file_and_the_preview_shows_the_springs() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let (edge, _) = lid_edge_and_its_ends(&ui, &views[0]);
    let fillet = |size_kind: FilletSizeKind, cross_section: FilletCrossSection| FeatureSpec::Fillet {
        sets: vec![FilletSet {
            targets: vec![edge],
            size: 2.0,
            controls: Vec::new(),
        }],
        size_kind,
        propagate: false,
        propagates_over: PropagatesOver::BodyAsRounded,
        overflow: Overflow::ByConvexity,
        cross_section,
        transition: FilletTransition::Straight,
    };
    let curvature = FilletCrossSection::Curvature { shape: 0.5, g3: true };
    // The preview tells where the springs of the set lie: the spring ball r · q(0.5) from the edge at the right angle.
    let ReplyBody::Previewed {
        fillet: Some(preview), ..
    } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: fillet(FilletSizeKind::Radius, curvature),
            expressions: Vec::new(),
        },
        quality: None,
    })
    else {
        panic!("a preview with the springs of a fillet")
    };
    assert!(preview.controls.is_empty());
    assert_eq!(preview.springs.len(), 1, "{:?}", preview.springs);
    let springs = preview.springs[0];
    assert_eq!(springs.set, 0);
    assert!(
        (springs.distance - 2.0 * pm_geometry::curvature_spring_ratio(0.5)).abs() < 1e-9,
        "{springs:?}"
    );
    assert!(
        (springs.angle - std::f64::consts::FRAC_PI_2).abs() < 1e-9,
        "{springs:?}"
    );
    // The section and the size kind go into the file and come back.
    for (size_kind, cross_section, written) in [
        (
            FilletSizeKind::Radius,
            curvature,
            r#""crossSection":{"type":"curvature","shape":0.5,"g3":true}"#,
        ),
        (
            FilletSizeKind::ChordWidth,
            FilletCrossSection::Circular,
            r#""sizeKind":"chordWidth""#,
        ),
    ] {
        let mut ui = Ui::new();
        let _ = block(&mut ui, 10.0);
        let (rounded, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec: fillet(size_kind, cross_section),
                expressions: Vec::new(),
            },
            quality: None,
        }));
        assert_eq!(rounded.features[2].status, FeatureStatus::Ok, "{cross_section:?}");
        let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
            panic!("a file")
        };
        assert!(content.contains(written), "{content}");
        let (opened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
        let FeatureSpec::Fillet {
            size_kind: opened_kind,
            cross_section: opened_section,
            ..
        } = opened.features[2].spec
        else {
            panic!("a fillet: {:?}", opened.features[2].spec)
        };
        assert_eq!((opened_kind, opened_section), (size_kind, cross_section));
    }
    // The wire and the kernel convert into each other.
    assert_eq!(
        crate::form::wire_cross_section(crate::form::kernel_cross_section(curvature)),
        curvature
    );
    for kind in [FilletSizeKind::Radius, FilletSizeKind::ChordWidth] {
        assert_eq!(crate::form::wire_size_kind(crate::form::kernel_size_kind(kind)), kind);
    }
}

/// An edge of the lid of the block in `view` (the face `· End(`) and its two ends: the vertices of the lid around both
/// faces of the edge.
fn lid_edge_and_its_ends(ui: &Ui, view: &ModelView) -> (NameId, [NameId; 2]) {
    let lid = view
        .faces
        .iter()
        .find(|f| ui.text(f.face).contains("· End("))
        .expect("the lid");
    let edge = lid.edges[0].edge;
    let body = |id: NameId| &ui.nodes.iter().find(|n| n.id == id).expect("sent").body;
    let NameBody::Edge { faces } = body(edge) else {
        panic!("an edge of two faces")
    };
    let ends: Vec<NameId> = lid
        .vertices
        .iter()
        .map(|v| v.vertex)
        .filter(|&v| matches!(body(v), NameBody::Vertex { around } if faces.iter().all(|f| around.contains(f))))
        .collect();
    (edge, ends.try_into().expect("an edge of the lid has two ends on it"))
}

#[test]
fn a_variable_fillet_fills_in_where_its_place_is_measured_from_reports_its_places_and_survives_the_file() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let (edge, ends) = lid_edge_and_its_ends(&ui, &views[0]);
    let at_vertex = |vertex: NameId, size: f64| FilletControl {
        place: ControlPlace::Vertex { vertex },
        size: Some(size),
        rho: None,
    };
    let inside = |from: Option<NameId>| FilletControl {
        place: ControlPlace::Along {
            edge,
            from,
            fraction: 0.5,
        },
        size: Some(2.0),
        rho: None,
    };
    let fillet = |from: Option<NameId>| FeatureSpec::Fillet {
        sets: vec![FilletSet {
            targets: vec![edge],
            size: 1.0,
            controls: vec![at_vertex(ends[0], 1.0), inside(from), at_vertex(ends[1], 1.0)],
        }],
        size_kind: FilletSizeKind::Radius,
        propagate: true,
        propagates_over: PropagatesOver::BodyAsRounded,
        overflow: Overflow::ByConvexity,
        cross_section: FilletCrossSection::Circular,
        transition: FilletTransition::Smooth,
    };
    let (rounded, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: fillet(None),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(rounded.features[2].status, FeatureStatus::Ok);
    // The place inside the edge is measured from one of its ends, which the kernel chose.
    let FeatureSpec::Fillet { sets, .. } = &rounded.features[2].spec else {
        panic!("a fillet")
    };
    let ControlPlace::Along { from: Some(from), .. } = sets[0].controls[1].place else {
        panic!(
            "a place inside the edge measured from a vertex: {:?}",
            sets[0].controls[1]
        )
    };
    assert!(ends.contains(&from));
    let spec = fillet(Some(from));
    assert_eq!(rounded.features[2].spec, spec);
    // The preview reports the three places with the radius at each.
    let ReplyBody::Previewed {
        fillet: Some(preview), ..
    } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: rounded.features[2].name,
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    })
    else {
        panic!("a preview with the places of a fillet")
    };
    let mut places: Vec<(Option<u32>, Option<NameId>, f64)> = preview
        .controls
        .iter()
        .map(|m| (m.control, m.vertex, m.value))
        .collect();
    places.sort_by_key(|p| p.0);
    assert_eq!(places.len(), 3, "{places:?}");
    for ((control, vertex, value), want) in places.iter().zip([
        (Some(0), Some(ends[0]), 1.0),
        (Some(1), None, 2.0),
        (Some(2), Some(ends[1]), 1.0),
    ]) {
        assert_eq!((*control, *vertex), (want.0, want.1));
        assert!((value - want.2).abs() < 1e-12, "{places:?}");
    }
    ui.send(RequestBody::EndPreview);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""transition":"smooth""#), "{content}");
    let (opened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[2].status, FeatureStatus::Ok);
    let FeatureSpec::Fillet { sets, transition, .. } = &opened.features[2].spec else {
        panic!("a fillet")
    };
    assert_eq!(*transition, FilletTransition::Smooth);
    assert_eq!(sets[0].controls.len(), 3);
    assert_eq!(sets[0].controls[1].size, Some(2.0));
    assert!(matches!(
        sets[0].controls[1].place,
        ControlPlace::Along {
            from: Some(_),
            fraction: 0.5,
            ..
        }
    ));
}

/// A session with a circle of radius 10 about the origin of the top plane extruded by 10: a cylinder whose rims are
/// ring edges. Returns the views of the part.
fn circle_extruded(ui: &mut Ui) -> Vec<ModelView> {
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
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: part_view.features[0].name,
        quality: None,
    }));
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddEntity {
            geometry: EntitySpec::Circle {
                center: SketchRef::Name { name: opened.origin },
                radius: 10.0,
            },
            construction: false,
        }],
    }));
    let (_, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let region = views[0].sketches[0].regions[0].name;
    let (extruded, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(extruded.features[1].status, FeatureStatus::Ok);
    views
}

#[test]
fn a_place_at_0_percent_without_a_vertex_is_the_start_of_a_ring_and_refused_on_an_edge_with_a_vertex() {
    // The page sends a place inside an edge without the vertex it is measured from. On the rim of a cylinder, a ring
    // edge, 0 % is the start of its range, a place inside it: the fillet from 1 there to 3 at 50 % is built, and the
    // place stays without a vertex. On an edge of the lid of a block the kernel measures from its start, where 0 % is
    // that vertex, and refuses the place as one inside the edge.
    let along = |edge: NameId, fraction: f64, size: f64| FilletControl {
        place: ControlPlace::Along {
            edge,
            from: None,
            fraction,
        },
        size: Some(size),
        rho: None,
    };
    let fillet = |edge: NameId, controls: Vec<FilletControl>| FeatureSpec::Fillet {
        sets: vec![FilletSet {
            targets: vec![edge],
            size: 1.0,
            controls,
        }],
        size_kind: FilletSizeKind::Radius,
        propagate: true,
        propagates_over: PropagatesOver::BodyAsRounded,
        overflow: Overflow::ByConvexity,
        cross_section: FilletCrossSection::Circular,
        transition: FilletTransition::Straight,
    };
    let insert = |ui: &mut Ui, spec: FeatureSpec| {
        let (rounded, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        rounded.features[2].clone()
    };

    let mut ring = Ui::new();
    let views = circle_extruded(&mut ring);
    let lid = views[0]
        .faces
        .iter()
        .find(|f| ring.text(f.face).contains("· End("))
        .expect("the lid");
    assert!(lid.vertices.is_empty(), "the rim of the lid is a ring");
    let rim = lid.edges[0].edge;
    let spec = fillet(rim, vec![along(rim, 0.0, 1.0), along(rim, 0.5, 3.0)]);
    let rounded = insert(&mut ring, spec.clone());
    assert_eq!(rounded.status, FeatureStatus::Ok);
    assert_eq!(rounded.spec, spec);

    let mut block_ui = Ui::new();
    let (_, _, views) = block(&mut block_ui, 10.0);
    let (edge, _) = lid_edge_and_its_ends(&block_ui, &views[0]);
    let refused = insert(&mut block_ui, fillet(edge, vec![along(edge, 0.0, 1.0)]));
    let FeatureStatus::Failed { error } = &refused.status else {
        panic!("0 % on an edge with a vertex is that vertex: {:?}", refused.status)
    };
    assert_eq!(error.code, "Parameter.ControlFractionOutOfRange");
}

#[test]
fn a_sketch_error_leaves_the_sketch_as_it_was() {
    let mut ui = Ui::new();
    block(&mut ui, 10.0);
    let (view, _) = part(ui.send(RequestBody::EndPreview));
    sketch(ui.send(RequestBody::OpenSketch {
        feature: view.features[0].name,
        quality: None,
    }));
    assert_eq!(
        ui.refused(RequestBody::Edit {
            edit: FeatureEdit::SetRollback { position: 0 },
            quality: None,
        }),
        RequestError::WrongState {
            code: "SketchClosed".to_string()
        }
    );
    assert_eq!(
        ui.refused(RequestBody::UndoSketch),
        RequestError::WrongState {
            code: "SketchCanUndo".to_string()
        }
    );
    let (opened, _) = sketch(ui.send(RequestBody::EndDrag { ops: Vec::new() }));
    // The corners and the origin, which comes first.
    assert_eq!(opened.points.len(), 5);
    assert_eq!(opened.points[0].name, opened.origin);
    let point = opened.points[1].name;
    let corner = opened.points[2].name;
    let (dragged, _) = sketch(ui.send(RequestBody::DragSketch {
        point,
        target: [-1.0, -1.0, 0.0],
        sight: None,
    }));
    assert!(dragged.regions.is_empty());
    assert!(
        (dragged.points[1].position[0] + 1.0).abs() < 1e-3,
        "the dragged point follows the pointer"
    );
    let (ended, _) = sketch(ui.send(RequestBody::EndDrag { ops: Vec::new() }));
    assert_eq!(ended.regions.len(), 1);
    let error = ui.refused(RequestBody::EditSketch {
        ops: [5.0, 7.0]
            .map(|value| SketchOp::AddConstraint {
                constraint: ConstraintSpec::PointPointDistance {
                    a: SketchRef::Name { name: point },
                    b: SketchRef::Name { name: corner },
                    value,
                },
            })
            .to_vec(),
    });
    let RequestError::Sketch { error } = error else {
        panic!("a sketch error")
    };
    assert_eq!(error.code, "Sketch.Overconstrained");
    let (back, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert_eq!(back.points[1].position, [0.0, 0.0, 0.0]);
    assert!(matches!(
        ui.send(RequestBody::CancelSketch),
        ReplyBody::SketchClosed { part: None, .. }
    ));
}

#[test]
fn a_value_outside_the_range_of_its_dimension_is_a_sketch_error_and_changes_nothing() {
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
    // Two lines from a common corner at 120°, the angle of the hexagon of the bug report 2026-11-15-230345.
    let line = |start: u32, end: u32| SketchOp::AddEntity {
        geometry: EntitySpec::Line {
            start: created(start),
            end: created(end),
        },
        construction: false,
    };
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [0.0, 0.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [10.0, 0.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [-5.0, 8.0, 0.0],
            },
            line(0, 1),
            line(0, 2),
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::Angle {
                    line_a: created(3),
                    line_b: created(4),
                    value: 120.0_f64.to_radians(),
                    supplementary: false,
                },
            },
        ],
    }));
    let angle = drawn.constraints[0].name;
    let wrong = |ui: &mut Ui, op: SketchOp| {
        let RequestError::Sketch { error } = ui.refused(RequestBody::EditSketch { ops: vec![op] }) else {
            panic!("a sketch error")
        };
        error.code
    };
    // 1200° as the user typed it: no angle between two lines, which lies in [0°, 180°].
    let set = |value: f64| SketchOp::SetValue {
        constraint: SketchRef::Name { name: angle },
        value,
    };
    assert_eq!(
        wrong(&mut ui, set(1200.0_f64.to_radians())),
        "Sketch.OutOfRange.HalfTurn"
    );
    assert_eq!(wrong(&mut ui, set(-0.1)), "Sketch.OutOfRange.HalfTurn");
    let radius = SketchOp::AddConstraint {
        constraint: ConstraintSpec::PointPointDistance {
            a: SketchRef::Name {
                name: drawn.points[1].name,
            },
            b: SketchRef::Name {
                name: drawn.points[2].name,
            },
            value: -3.0,
        },
    };
    assert_eq!(wrong(&mut ui, radius), "Sketch.OutOfRange.NonNegative");
    let (still, _) = sketch(ui.send(RequestBody::EndDrag { ops: Vec::new() }));
    assert_eq!(still.constraints, drawn.constraints);
    // The bound itself is a valid angle.
    let (straight, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![set(std::f64::consts::PI)],
    }));
    assert_eq!(straight.constraints.len(), 1);
}

#[test]
fn a_point_of_its_own_is_removed_and_the_origin_stays() {
    let mut ui = Ui::new();
    let (_, drawn) = rectangle_on_top(&mut ui);
    let (view, _) = part(ui.send(RequestBody::EndPreview));
    sketch(ui.send(RequestBody::OpenSketch {
        feature: view.features[0].name,
        quality: None,
    }));
    let (added, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [30.0, 30.0, 0.0],
        }],
    }));
    let alone = added.created[0][0];
    let (removed, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::RemovePoint {
            point: SketchRef::Name { name: alone },
        }],
    }));
    assert!(removed.points.iter().all(|p| p.name != alone));
    assert_eq!(removed.points.len(), drawn.points.len());
    let RequestError::Sketch { error } = ui.refused(RequestBody::EditSketch {
        ops: vec![SketchOp::RemovePoint {
            point: SketchRef::Name { name: drawn.origin },
        }],
    }) else {
        panic!("a sketch error")
    };
    assert_eq!(error.code, "Sketch.Origin");
}

#[test]
fn a_bug_in_a_request_is_internal_and_changes_nothing() {
    let mut ui = Ui::new();
    block(&mut ui, 10.0);
    let (view, _) = part(ui.send(RequestBody::EndPreview));
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: view.features[0].name,
        quality: None,
    }));
    let line = opened.entities[0].name;
    let error = ui.refused(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [10.0, 0.0, 0.0],
            },
            SketchOp::Split {
                entity: SketchRef::Name { name: line },
                at: SplitPlaceSpec::At { point: created(0) },
            },
            SketchOp::RemoveEntity {
                entity: SketchRef::Created { op: 1, index: 99 },
            },
        ],
    });
    let RequestError::Internal { error } = error else {
        panic!("an internal error, got {error:?}")
    };
    assert!(error.code.starts_with("Internal."), "{}", error.code);
    let (still, _) = sketch(ui.send(RequestBody::EndDrag { ops: Vec::new() }));
    assert_eq!(still.entities.len(), 4);
}

#[test]
fn a_transport_without_the_session_answers_session_lost() {
    let hello = serde_json::to_vec(&Request {
        id: 3,
        body: RequestBody::Hello { version: 1 },
    })
    .expect("serializes");
    let other = serde_json::to_vec(&Request {
        id: 4,
        body: RequestBody::NewPart { quality: None },
    })
    .expect("serializes");
    assert!(Session::opens_session(&hello));
    assert!(!Session::opens_session(&other));
    let (reply, _) = decode(&Session::lost(&other));
    assert_eq!(reply.id, 4);
    assert_eq!(
        reply.result,
        ReplyResult::Failed {
            error: RequestError::SessionLost
        }
    );
}

#[test]
fn a_configuration_reports_the_build_of_the_kernel() {
    let config = SessionConfig::new(Arc::new(Count::default()));
    assert_eq!(config.build, crate::KERNEL_VERSION);
}

/// The inspection of an object.
fn inspected(ui: &mut Ui, object: NameId) -> DebugInspection {
    match ui.send(RequestBody::Inspect { object }) {
        ReplyBody::Inspection { inspection } => inspection,
        other => panic!("not an inspection: {other:?}"),
    }
}

/// The value of the field `label` of an inspection.
fn field(inspection: &DebugInspection, label: &str) -> String {
    inspection
        .fields
        .iter()
        .find(|f| f.label == label)
        .unwrap_or_else(|| panic!("a field {label}"))
        .value
        .clone()
}

#[test]
fn an_object_of_the_main_view_is_inspected_with_its_fields_and_its_tessellation() {
    let mut ui = Ui::new();
    let (region, _, views) = block(&mut ui, 10.0);
    let face = &views[0].faces[0];
    let of_face = inspected(&mut ui, face.face);
    assert_eq!(of_face.object.kind, DebugObjectKind::Face);
    assert_eq!(field(&of_face, "surface"), "plane");
    assert!(field(&of_face, "body").contains("Solid"));
    // The triangles of the tessellation, as the main view meshes the face, their sides and their points; a planar
    // rectangle needs no point inside, so its triangles fan between its corners.
    let geometries: Vec<&DebugGeometry> = of_face.drawing.shapes.iter().map(|s| &s.geometry).collect();
    assert!(matches!(
        geometries[..],
        [
            DebugGeometry::Triangles { .. },
            DebugGeometry::Segments { .. },
            DebugGeometry::Points { .. }
        ]
    ));
    let count =
        |inspection: &DebugInspection, label: &str| -> usize { field(inspection, label).parse().expect("a count") };
    assert_eq!(count(&of_face, "mesh points"), 4);
    assert_eq!(count(&of_face, "mesh points on the boundary"), 4);
    assert_eq!(count(&of_face, "mesh triangles"), 2);
    assert_eq!(field(&of_face, "mesh complete"), "true");
    assert_eq!(field(&of_face, "mesh quality"), "chord 0.01 mm, angle 0.2 rad");
    let of_edge = inspected(&mut ui, face.edges[0].edge);
    assert_eq!(of_edge.object.kind, DebugObjectKind::Edge);
    assert!(field(&of_edge, "curve").starts_with("line"));
    // A line is sampled at its ends.
    assert_eq!(count(&of_edge, "mesh samples"), 2);
    let geometries: Vec<&DebugGeometry> = of_edge.drawing.shapes.iter().map(|s| &s.geometry).collect();
    assert!(matches!(
        geometries[..],
        [DebugGeometry::Polyline { .. }, DebugGeometry::Points { .. }]
    ));
    let of_vertex = inspected(&mut ui, face.vertices[0].vertex);
    assert_eq!(of_vertex.object.kind, DebugObjectKind::Vertex);
    assert!(field(&of_vertex, "point").starts_with('('));
    // A corner of the block: three edges and three faces.
    assert_eq!(field(&of_vertex, "faces").split(", ").count(), 3);
    // A region is no object of the world, and a number the session never gave names nothing.
    assert_eq!(
        ui.refused(RequestBody::Inspect { object: region }),
        RequestError::Unsupported {
            code: "Inspect.Kind".to_string()
        }
    );
    assert!(matches!(
        ui.refused(RequestBody::Inspect { object: NameId(9999) }),
        RequestError::BadRequest { .. }
    ));
}

#[test]
fn a_dimension_candidate_is_added_with_its_label_and_kept_in_the_file() {
    let mut ui = Ui::new();
    let (_, _, _) = block(&mut ui, 10.0);
    let (view, _) = part(ui.send(RequestBody::EndPreview));
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: view.features[0].name,
        quality: None,
    }));
    // The bottom side of the rectangle, 20 long, horizontal.
    let line = opened.entities[0].name;
    let ReplyBody::DimensionCandidates { candidates } = ui.send(RequestBody::DimensionCandidates {
        picks: vec![DimensionPick { name: line, turn: 0 }],
    }) else {
        panic!("candidates")
    };
    assert_eq!(candidates.len(), 2, "aligned and horizontal, no vertical extent");
    let aligned = &candidates[0];
    assert_eq!(aligned.dimension.value, 20.0);
    assert_eq!(aligned.dimension.anchor, [10.0, 0.0, 0.0]);
    let ConstraintSpec::PointPointDistance { a, b, value } = aligned.constraint else {
        panic!("the aligned distance first")
    };
    assert!(
        matches!((a, b), (SketchRef::Name { .. }, SketchRef::Name { .. })),
        "on the names of the points of the sketch"
    );
    let constraint = ConstraintSpec::PointPointDistance { a, b, value };
    let (dimensioned, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddConstraint { constraint },
            SketchOp::SetLabel {
                constraint: created(0),
                label: [0.0, -5.0, 0.0],
            },
        ],
    }));
    let added = dimensioned.constraints.last().expect("the dimension");
    let dimension = added.dimension.as_ref().expect("a dimension");
    assert_eq!((dimension.value, dimension.label), (20.0, Some([0.0, -5.0, 0.0])));
    // A label off the plane of a planar sketch is no label of it.
    let off_plane = ui.refused(RequestBody::EditSketch {
        ops: vec![SketchOp::SetLabel {
            constraint: SketchRef::Name { name: added.name },
            label: [0.0, -5.0, 1.0],
        }],
    });
    assert!(matches!(off_plane, RequestError::BadRequest { .. }), "{off_plane:?}");
    assert!(
        dimensioned.constraints[0].dimension.is_none(),
        "a horizontal constraint is no dimension"
    );
    let ReplyBody::DimensionCandidates { candidates } = ui.send(RequestBody::DimensionCandidates {
        picks: [dimensioned.points[1].name, dimensioned.points[3].name]
            .map(|name| DimensionPick { name, turn: 0 })
            .to_vec(),
    }) else {
        panic!("candidates")
    };
    assert_eq!(candidates.len(), 3, "two corners apart in x and y");
    // The label is part of the sketch, and of the file.
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    fresh.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (reopened, _) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
    let (again, _) = sketch(fresh.send(RequestBody::OpenSketch {
        feature: reopened.features[0].name,
        quality: None,
    }));
    let label = again
        .constraints
        .iter()
        .find_map(|c| c.dimension.as_ref())
        .and_then(|d| d.label);
    assert_eq!(label, Some([0.0, -5.0, 0.0]));
}

#[test]
fn an_entity_is_dragged_from_where_it_was_grabbed_and_the_end_is_one_step() {
    let mut ui = Ui::new();
    block(&mut ui, 10.0);
    let (view, _) = part(ui.send(RequestBody::EndPreview));
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: view.features[0].name,
        quality: None,
    }));
    // The bottom side from (0, 0) to (20, 0), pulled down by 3 in two steps of one drag.
    let line = opened.entities[0].name;
    for target in [[10.0, -1.0, 0.0], [10.0, -3.0, 0.0]] {
        sketch(ui.send(RequestBody::DragSketchEntity {
            entity: line,
            grab: [10.0, 0.0, 0.0],
            target,
            sight: None,
        }));
    }
    let (ended, _) = sketch(ui.send(RequestBody::EndDrag { ops: Vec::new() }));
    for corner in &ended.points[1..3] {
        assert!((corner.position[1] + 3.0).abs() < 1e-6, "{:?}", corner.position);
    }
    assert!(ended.can_undo);
}

/// The handle of a spline that is tangent to a line at its start is held on that line, and is told so before and while
/// it is dragged: the line turns with it, so it is nothing to put the handle on.
#[test]
fn a_dragged_handle_is_told_to_be_held_on_the_line_that_turns_with_it() {
    use pm_protocol::sketch::SplineEndsSpec;

    let mut ui = Ui::new();
    let (opened, _) = opened_rectangle(&mut ui);
    let place = |x: f64, y: f64| SketchOp::AddPoint { position: [x, y, 0.0] };
    let entity = |geometry| SketchOp::AddEntity {
        geometry,
        construction: false,
    };
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            place(-40.0, -30.0),
            place(-30.0, -40.0),
            place(-10.0, -20.0),
            place(0.0, -45.0),
            entity(EntitySpec::Line {
                start: created(0),
                end: created(1),
            }),
            entity(EntitySpec::InterpolatingSpline {
                points: vec![created(1), created(2), created(3)],
                ends: SplineEndsSpec::Open { start: None, end: None },
                nodes: None,
            }),
        ],
    }));
    let named = |name: NameId| SketchRef::Name { name };
    let [line, spline] = [drawn.created[4][0], drawn.created[5][0]];
    let (related, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddConstraint {
            constraint: ConstraintSpec::Tangent {
                curve_a: named(spline),
                curve_b: named(line),
            },
        }],
    }));
    let geometry = related.entities.iter().find(|e| e.name == spline).map(|e| &e.geometry);
    let Some(EntitySpec::InterpolatingSpline {
        ends: SplineEndsSpec::Open {
            start: Some(handle), ..
        },
        ..
    }) = geometry
    else {
        panic!("a spline with a handle at its start, got {geometry:?}")
    };
    let handle = *handle;
    let held_on = |view: &SketchView| -> Vec<NameId> {
        let point = view.points.iter().find(|p| p.name == handle).expect("the handle");
        point.held_on.clone()
    };
    assert_eq!(held_on(&related), [line]);
    assert!(opened.points.iter().all(|p| p.held_on.is_empty()));
    let (dragged, _) = sketch(ui.send(RequestBody::DragSketch {
        point: handle,
        target: [-10.0, -50.0, 0.0],
        sight: None,
    }));
    assert_eq!(held_on(&dragged), [line]);
}

/// The corners of a rectangle are told to be level with those along their sides, before and while one is dragged.
#[test]
fn the_corners_of_a_rectangle_are_told_to_be_level() {
    use pm_numerics::LINEAR_RESOLUTION;

    let mut ui = Ui::new();
    let (opened, corner) = opened_rectangle(&mut ui);
    let level_with = |view: &SketchView, name: NameId| -> [Vec<NameId>; 2] {
        let point = view.points.iter().find(|p| p.name == name).expect("the point");
        let of = |same: fn(&SketchPointView) -> Option<NameId>| {
            let others = view.points.iter().filter(|p| p.name != name && same(p).is_some());
            others.filter(|p| same(p) == same(point)).map(|p| p.name).collect()
        };
        [of(|p| p.same_x), of(|p| p.same_y)]
    };
    let place = |view: &SketchView, name: NameId| view.points.iter().find(|p| p.name == name).expect("it").position;
    let far = opened
        .points
        .iter()
        .find(|p| {
            level_with(&opened, p.name)
                .iter()
                .all(|on| !on.is_empty() && !on.contains(&corner))
        })
        .expect("the corner across")
        .name;
    let before = level_with(&opened, far);
    let [x, y, z] = place(&opened, far);
    let (dragged, _) = sketch(ui.send(RequestBody::DragSketch {
        point: far,
        target: [x + 3.0, y + 4.0, z],
        sight: None,
    }));
    assert_eq!(level_with(&dragged, far), before);
    for (axis, others) in before.iter().enumerate() {
        for &other in others {
            let apart = place(&dragged, far)[axis] - place(&dragged, other)[axis];
            assert!(apart.abs() <= LINEAR_RESOLUTION, "{other:?} goes along: {apart}");
        }
    }
}

/// Opens the rectangle of [`rectangle_on_top`]: the sketch and its corner at the origin.
fn opened_rectangle(ui: &mut Ui) -> (SketchView, NameId) {
    let (_, drawn) = rectangle_on_top(ui);
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: drawn.feature,
        quality: None,
    }));
    (opened, drawn.created[0][0])
}

/// Opens the rectangle of [`rectangle_on_top`] with a free point at (30, 5) beside it and drags its first corner from
/// (0, 0) towards (29, 4), without ending the drag: the corner, the free point and the sketch as dragged.
fn corner_dragged_to_a_free_point(ui: &mut Ui) -> (NameId, NameId, SketchView) {
    let (_, corner) = opened_rectangle(ui);
    let (added, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [30.0, 5.0, 0.0],
        }],
    }));
    let free = added.created[0][0];
    let (dragged, _) = sketch(ui.send(RequestBody::DragSketch {
        point: corner,
        target: [29.0, 4.0, 0.0],
        sight: None,
    }));
    (corner, free, dragged)
}

/// Where a point of a sketch lies; none if the sketch does not have it.
fn place_of(view: &SketchView, name: NameId) -> Option<[f64; 3]> {
    view.points.iter().find(|p| p.name == name).map(|p| p.position)
}

#[test]
fn the_operations_of_letting_a_point_go_are_one_step_with_its_drag() {
    let mut ui = Ui::new();
    let (corner, free, _) = corner_dragged_to_a_free_point(&mut ui);
    let (joined, _) = sketch(ui.send(RequestBody::EndDrag {
        ops: vec![SketchOp::MergePoints {
            keep: SketchRef::Name { name: free },
            remove: SketchRef::Name { name: corner },
        }],
    }));
    assert_eq!(joined.created.len(), 1, "one list per operation");
    assert_eq!(place_of(&joined, corner), None, "the corner became the free point");
    assert_eq!(joined.regions.len(), 1, "the step is analysed as any other");
    // One undo takes back what the user did in one gesture.
    let (back, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert_eq!(place_of(&back, corner), Some([0.0, 0.0, 0.0]));
    assert_eq!(place_of(&back, free), Some([30.0, 5.0, 0.0]));
}

#[test]
fn refused_operations_leave_the_drag_in_progress_for_its_end_without_them() {
    use pm_numerics::{LINEAR_RESOLUTION, Vec3};

    let mut ui = Ui::new();
    let (corner, free, dragged) = corner_dragged_to_a_free_point(&mut ui);
    let distance = |value| SketchOp::AddConstraint {
        constraint: ConstraintSpec::PointPointDistance {
            a: SketchRef::Name { name: corner },
            b: SketchRef::Name { name: free },
            value,
        },
    };
    let error = ui.refused(RequestBody::EndDrag {
        ops: vec![distance(5.0), distance(7.0)],
    });
    let RequestError::Sketch { error } = error else {
        panic!("a sketch error")
    };
    assert_eq!(error.code, "Sketch.Overconstrained");
    let (ended, _) = sketch(ui.send(RequestBody::EndDrag { ops: Vec::new() }));
    let [shown, kept] = [&dragged, &ended].map(|view| Vec3::from(place_of(view, corner).expect("the corner")));
    assert!(shown.x > 28.0, "the drag moved it: {shown:?}");
    assert!(
        kept.dist(shown) < LINEAR_RESOLUTION,
        "it stays where the drag showed it: {kept:?}, {shown:?}"
    );
    let (back, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert_eq!(place_of(&back, corner), Some([0.0, 0.0, 0.0]));
}

#[test]
fn the_end_of_a_drag_the_solver_followed_nowhere_applies_its_operations_to_the_sketch_as_it_is() {
    let mut ui = Ui::new();
    let (opened, corner) = opened_rectangle(&mut ui);
    let (fixed, _) = sketch(ui.send(RequestBody::EndDrag {
        ops: vec![SketchOp::AddConstraint {
            constraint: ConstraintSpec::Fix {
                point: SketchRef::Name { name: corner },
            },
        }],
    }));
    assert_eq!(fixed.constraints.len(), opened.constraints.len() + 1);
    let (back, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert_eq!(back.constraints.len(), opened.constraints.len());
}

#[test]
fn meshes_carry_tangents_and_curvatures_per_edge_point() {
    let mut ui = Ui::new();
    block(&mut ui, 10.0);
    ui.send(RequestBody::Undo { quality: None });
    let (_, header, _) = ui.send_raw(RequestBody::Redo { quality: None });
    let edge = &header["result"]["body"]["views"][0]["faces"][0]["edges"][0];
    let points = edge["indices"]["len"].as_u64().expect("a buffer");
    assert!(points >= 2);
    assert_eq!(edge["tangents"]["len"].as_u64(), Some(points * 3));
    assert_eq!(edge["curvatures"]["len"].as_u64(), Some(points * 3));
    assert_eq!(edge["tangents"]["$buffer"], "f32");
}

/// Asserts that `middles` are the middles of the sides of a box (or of a rectangle, whose box is flat along one
/// axis): along every axis on which they spread, each lies at one end or in the centre of their spread, and on exactly
/// one of these axes in the centre.
fn assert_middles_of_sides(middles: &[[f64; 3]]) {
    let spread: Vec<(f64, f64)> = (0..3)
        .map(|axis| {
            let along = middles.iter().map(|m| m[axis]);
            (
                along.clone().fold(f64::INFINITY, f64::min),
                along.fold(f64::NEG_INFINITY, f64::max),
            )
        })
        .collect();
    let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
    for m in middles {
        let mut centres = 0;
        for (axis, &(low, high)) in spread.iter().enumerate() {
            if near(low, high) {
                continue;
            }
            let centre = (low + high) / 2.0;
            assert!(
                near(m[axis], low) || near(m[axis], high) || near(m[axis], centre),
                "{m:?} lies at an end or in the centre along axis {axis}"
            );
            centres += usize::from(near(m[axis], centre));
        }
        assert_eq!(centres, 1, "{m:?} is the middle of one side");
    }
}

#[test]
fn edges_and_curves_of_sketches_carry_their_middle() {
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    // Undone and redone, for the views of the finished sketch.
    part(ui.send(RequestBody::Undo { quality: None }));
    let (_, views) = part(ui.send(RequestBody::Redo { quality: None }));
    let curves = &views[0].sketches[0].curves;
    assert_eq!(curves.len(), 4);
    let middles: Vec<[f64; 3]> = curves.iter().map(|c| c.middle.expect("a line has a curve")).collect();
    assert_middles_of_sides(&middles);

    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let edges = || views[0].faces.iter().flat_map(|face| face.edges.iter());
    let mut middles: Vec<[f64; 3]> = Vec::new();
    for edge in edges() {
        assert!(
            edges().filter(|e| e.edge == edge.edge).all(|e| e.middle == edge.middle),
            "the same middle on every face at the edge"
        );
        if !middles.contains(&edge.middle) {
            middles.push(edge.middle);
        }
    }
    assert_eq!(middles.len(), 12, "a block has twelve edges");
    assert_middles_of_sides(&middles);
}

#[test]
fn a_bug_file_carries_a_part_file_up_to_the_feature() {
    let mut ui = Ui::new();
    block(&mut ui, 10.0);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let opened = crate::file::read_part(&content, &pm_font::NoFonts).expect("reads");
    let file = BugFile {
        version: crate::KERNEL_VERSION.to_string(),
        features: opened.features,
        variables: opened.variables,
        feature: 0,
        input: pm_features::State::empty(),
        payload: pm_errors::BugPayload {
            kind: pm_errors::BugKind::Unspecified,
            module: None,
            objects: Vec::new(),
            detail: "index out of bounds".to_string(),
        },
    };
    let json: serde_json::Value = serde_json::from_str(&crate::file::write_bug(&file)).expect("JSON");
    assert_eq!(json["format"], crate::file::BUG_FORMAT);
    assert_eq!(json["detail"], "index out of bounds");
    assert_eq!(
        json["kind"], "Unspecified",
        "the identifier of the kind, as the format has always written it"
    );
    assert_eq!(json["part"]["rollback"], 1);
    let part =
        crate::file::read_part(&json["part"].to_string(), &pm_font::NoFonts).expect("the part of a bug file opens");
    assert_eq!(part.features.len(), 2);
    assert_eq!(part.rollback, 1);
}

/// The features of a part file, by the text of their names.
fn feature_names(content: &str) -> Vec<String> {
    crate::file::read_part(content, &pm_font::NoFonts)
        .expect("reads")
        .features
        .iter()
        .map(|f| f.name().to_text())
        .collect()
}

#[test]
fn a_bug_capture_holds_the_part_and_the_attempt_and_changes_nothing() {
    let mut ui = Ui::new();
    let (region, _, _) = block(&mut ui, 10.0);
    let ReplyBody::PartFile { content: saved } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let capture = |ui: &mut Ui, edit: Option<FeatureEdit>| match ui.send(RequestBody::CaptureBug {
        edit,
        objects: Vec::new(),
    }) {
        ReplyBody::BugCapture { part, attempted, .. } => (part, attempted),
        other => panic!("not a capture: {other:?}"),
    };
    let (file, attempted) = capture(&mut ui, None);
    assert_eq!(file, saved);
    assert_eq!(attempted, None, "nothing is tried");
    // A drafted extrusion of length 0, which would fail: the attempt has it, the session not.
    let edit = FeatureEdit::Insert {
        spec: blind(vec![region], 0.0),
        expressions: Vec::new(),
    };
    let (file, attempted) = capture(&mut ui, Some(edit));
    assert_eq!(file, saved);
    let attempted = attempted.expect("the draft is tried");
    assert_eq!(feature_names(&attempted), ["Sketch 1", "Extrude 1", "Extrude 2"]);
    let ReplyBody::PartFile { content: after } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(after, saved, "the capture changed nothing");
    // An open sketch with a circle added: the attempt is the sketch as it is now; a drafted edit is ignored.
    let (view, _) = part(ui.send(RequestBody::EndPreview));
    ui.send(RequestBody::OpenSketch {
        feature: view.features[0].name,
        quality: None,
    });
    ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [5.0, 5.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Circle {
                    center: created(0),
                    radius: 2.0,
                },
                construction: false,
            },
        ],
    });
    let (file, attempted) = capture(&mut ui, None);
    assert_eq!(file, saved);
    let attempted = attempted.expect("the open sketch is tried");
    assert_eq!(feature_names(&attempted), ["Sketch 1", "Extrude 1"]);
    assert_ne!(attempted, saved, "the circle is in the attempt");
}

#[test]
fn a_region_picked_before_the_sketch_gained_regions_extrudes() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let (view, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = view.features[0].name;
    ui.send(RequestBody::OpenSketch { feature, quality: None });
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: rectangle(20.0, 10.0),
    }));
    // The name of the rectangle's region while it is the only one: the session numbers it now.
    let region = drawn.regions[0].name;
    ui.send(RequestBody::FinishSketch { quality: None });
    ui.send(RequestBody::OpenSketch { feature, quality: None });
    let mut square = rectangle(10.0, 10.0);
    for op in &mut square {
        if let SketchOp::AddPoint { position } = op {
            position[0] += 40.0;
        }
    }
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: square }));
    assert_eq!(drawn.regions.len(), 2);
    assert!(
        drawn.regions.iter().any(|r| r.name == region),
        "the rectangle keeps the number of its name"
    );
    ui.send(RequestBody::FinishSketch { quality: None });
    let (extruded, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 5.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(extruded.features[1].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies.len(), 1);
}

/// An extrusion of `region` blind by 10 on one side and up to `vertex` on the other.
fn two_sides(region: NameId, vertex: NameId) -> FeatureSpec {
    FeatureSpec::Extrude {
        profile: vec![region],
        extent: ExtrudeExtent::TwoSides {
            first: EndCondition::Blind { length: 10.0 },
            second: EndCondition::UpToVertex { vertex, offset: 0.0 },
        },
        flip: false,
        second_draft: None,
        direction: None,
        draft: None,
        start: ExtrudeStart::Sketch,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
    }
}

#[test]
fn a_vertex_the_feature_creates_itself_is_refused_with_its_own_code_and_still_captured() {
    let mut ui = Ui::new();
    let (region, extrude, views) = block(&mut ui, 10.0);
    // A corner of the block, which the extrusion itself creates: not in the model it builds on.
    let vertex = views[0].faces[0].vertices[0].vertex;
    let edit = FeatureEdit::Replace {
        feature: extrude,
        spec: two_sides(region, vertex),
        expressions: Vec::new(),
    };
    let error = ui.refused(RequestBody::Preview {
        edit: edit.clone(),
        quality: None,
    });
    let RequestError::Refused { error: view } = &error else {
        panic!("a refused choice, got {error:?}")
    };
    assert_eq!(view.code, "Reference.NotInInput");
    assert_eq!(view.objects, [vertex], "the chosen object");
    let ReplyBody::BugCapture {
        part,
        attempted,
        refused,
        names,
        ..
    } = ui.send(RequestBody::CaptureBug {
        edit: Some(edit),
        objects: Vec::new(),
    })
    else {
        panic!("a capture")
    };
    assert!(
        crate::file::read_part(&part, &pm_font::NoFonts).is_ok(),
        "the part is captured although the edit is refused"
    );
    assert_eq!(attempted, None);
    assert_eq!(refused, Some(error));
    let ids: Vec<NameId> = names.iter().map(|n| n.id).collect();
    assert_eq!(ids, [extrude, region, vertex]);
    let text = |i: usize| names[i].text.as_deref().expect("a name of the session");
    assert!(text(0).starts_with("Extrude 1"));
    assert!(text(2).starts_with("Vertex("), "{}", text(2));
}

#[test]
fn an_object_deleted_from_a_sketch_before_the_feature_is_lost_not_later() {
    // As in the bug report 2026-11-18-181508: a loft kept a connection on a line deleted from its sketch afterwards,
    // and editing the loft named the line as created by the feature itself or a later one.
    let mut ui = Ui::new();
    let (region, extrude, _) = block(&mut ui, 10.0);
    let (view, _) = part(ui.send(RequestBody::EndPreview));
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: view.features[0].name,
        quality: None,
    }));
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::RemoveEntity {
            entity: SketchRef::Name {
                name: opened.entities[0].name,
            },
        }],
    }));
    ui.send(RequestBody::FinishSketch { quality: None });
    let error = ui.refused(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: extrude,
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    });
    let RequestError::Refused { error: view } = &error else {
        panic!("a refused choice, got {error:?}")
    };
    assert_eq!(view.code, "Reference.Lost");
    assert_eq!(view.objects, [region], "the chosen object");
}

#[test]
fn a_bug_capture_tells_what_the_kernel_knows_about_the_marked_objects() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let face = views[0].faces[0].face;
    let edge = views[0].faces[0].edges[0].edge;
    let vertex = views[0].faces[0].vertices[0].vertex;
    let unknown = NameId(999_999);
    let ReplyBody::BugCapture { objects, .. } = ui.send(RequestBody::CaptureBug {
        edit: None,
        objects: vec![edge, face, vertex, unknown],
    }) else {
        panic!("a capture")
    };
    let ids: Vec<NameId> = objects.iter().map(|o| o.name.id).collect();
    assert_eq!(ids, [edge, face, vertex, unknown], "in the order asked for");
    let field = |i: usize, label: &str| {
        objects[i]
            .fields
            .iter()
            .find(|f| f.label == label)
            .map(|f| f.value.clone())
    };
    assert!(
        field(0, "curve").is_some_and(|c| c.starts_with("line")),
        "{:?}",
        objects[0].fields
    );
    assert!(field(1, "surface").is_some_and(|s| s.starts_with("plane")));
    assert!(field(2, "point").is_some());
    assert!(objects[0].name.text.as_deref().is_some_and(|t| t.starts_with("Edge(")));
    assert!(
        objects[3].fields.is_empty() && objects[3].name.text.is_none(),
        "nothing is known about a name the session never gave"
    );
}

#[test]
fn names_held_across_a_new_session_get_the_numbers_it_shows_them_by() {
    let mut ui = Ui::new();
    let (region, extrude, views) = block(&mut ui, 10.0);
    let face = views[0].faces[0].face;
    let vertex = views[0].faces[0].vertices[0].vertex;
    let held = vec![region, extrude, face, vertex];
    // Shown again, the consumed sketch shows its region in the new session.
    let (blocked, _) = part(ui.send(RequestBody::EndPreview));
    show(&mut ui, blocked.features[0].name);
    // Every node the UI received in the first session, as its table of names keeps them.
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let nodes: Vec<NameNode> = ui.nodes.clone();
    // A new session, as after a reload or a restart of the kernel: it numbers the names in its own order.
    let mut fresh = Ui::new();
    fresh.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (opened, views) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
    let ReplyBody::Resynced { names } = fresh.send(RequestBody::Resync {
        nodes,
        names: held.clone(),
    }) else {
        panic!("resynced")
    };
    let shown_face = views[0]
        .faces
        .iter()
        .find(|f| fresh.text(f.face) == ui.text(face))
        .expect("the face is shown")
        .face;
    assert_eq!(names[0], views[0].sketches[0].regions[0].name);
    assert_eq!(names[1], opened.features[1].name);
    assert_eq!(names[2], shown_face);
    assert!(
        views[0]
            .faces
            .iter()
            .any(|f| f.vertices.iter().any(|v| v.vertex == names[3]))
    );
}

#[test]
fn a_part_file_keeps_the_derivations_of_its_sketches() {
    use pm_features::prelude::*;
    use pm_features::{BasePlane as Plane, Feature, Part, PlaneChoice as Placement, SketchFeature};
    use pm_naming::{Reference, Token};
    use pm_numerics::Vec3;
    use pm_sketch::{DerivationKind, Derived, EntityGeometry, LineEntity, Sketch, SketchEdit, SketchRef as Ref};

    // Sketch 1 with a line, Sketch 2 with the line converted.
    let mut kernel = Part::new(Arc::new(Count::default()));
    let first = kernel.new_feature_name(Token::Sketch);
    let created = |edit| Ref::Created { edit, index: 0 };
    let (line, names) = Sketch::new(first.clone(), Plane::Top.frame(false))
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(1.0, 2.0, 0.0),
            },
            SketchEdit::AddPoint {
                position: Vec3::new(6.0, 2.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(0),
                    end: created(1),
                }),
                construction: false,
            },
        ])
        .expect("solves");
    kernel.insert(Feature::Sketch(SketchFeature::new(
        first,
        Placement::Base(Plane::Top),
        false,
        line,
    )));
    kernel.regenerate(0).expect("regenerates");
    let source = Reference::new(kernel.current(), names[2][0].clone()).expect("the line exists");
    let second = kernel.new_feature_name(Token::Sketch);
    let (converted, _) = Sketch::new(second.clone(), Plane::Front.frame(false))
        .edit(&[SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: vec![source],
            construction: true,
            derived: Derived::default(),
        }])
        .expect("solves");
    kernel.insert(Feature::Sketch(SketchFeature::new(
        second,
        Placement::Base(Plane::Front),
        false,
        converted,
    )));
    kernel.regenerate(1).expect("regenerates");
    let regenerated = kernel.current().sketches().last().expect("Sketch 2").sketch.clone();
    let Feature::Sketch(stored) = &kernel.features()[1] else {
        panic!("a sketch");
    };
    let content = crate::file::write_part(&kernel);
    let opened = crate::file::read_part(&content, &pm_font::NoFonts).expect("reads");
    let Feature::Sketch(read) = &opened.features[1] else {
        panic!("a sketch");
    };
    assert_eq!(read.sketch().content(), stored.sketch().content());
    assert_eq!(regenerated.derivations().count(), 1);
    // Seen on Front the line along x keeps its length, at the height 0 of Top.
    assert_eq!(regenerated.entities().count(), 1);
}

#[test]
fn the_text_of_a_feature_is_the_same_whatever_part_it_is_of() {
    use pm_expression::VariableTable;
    use pm_features::{DeleteBodyFeature, Feature, Part};
    use pm_naming::{EntityKind, Name, NameCounters, Reference, Token};

    use crate::file::{read_part, write_feature, write_part};

    let delete = |number: u32, body: u32| {
        let body = Name::numbered(None, Token::Extrude, body);
        let name = Name::numbered(None, Token::DeleteBody, number);
        Feature::DeleteBody(DeleteBodyFeature::new(
            name,
            vec![Reference::restore(EntityKind::Body, body)],
        ))
    };
    let text = write_feature(&delete(2, 7));
    assert_eq!(write_feature(&delete(2, 7)), text);
    assert_ne!(write_feature(&delete(3, 7)), text, "another name");
    assert_ne!(write_feature(&delete(2, 8)), text, "another body");
    // Read from the file of a part in which other names come before those it refers to, it is the same feature.
    let mut counters = NameCounters::new();
    counters.raise(Token::DeleteBody, 3);
    let features = vec![delete(1, 5), delete(2, 7)];
    let part = Part::restore(
        Arc::new(Count::default()),
        features,
        2,
        counters,
        VariableTable::default(),
    )
    .expect("no variables");
    let read = read_part(&write_part(&part), &pm_font::NoFonts).expect("the file reads");
    assert_eq!(write_feature(&read.features[1]), text);
    assert_ne!(write_feature(&read.features[0]), text);
}

#[test]
fn a_sketch_on_a_merged_face_survives_the_part_file() {
    use pm_features::prelude::*;
    use pm_features::{
        BasePlane as Plane, BooleanFeature, BooleanSpec, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, Part,
        PlaneChoice as Placement, ProfileResult, SketchFeature, ToolOperation,
    };
    use pm_naming::{Name, NameBody, Reference, Token};
    use pm_numerics::Vec3;
    use pm_sketch::{EntityGeometry, LineEntity, Sketch, SketchEdit, SketchRef as Ref};

    // Two boxes 10 × 10 × 5 overlapping by half in x, united: their tops merge into one face named after both, on
    // which Sketch 3 lies. Written and read again, the part regenerates with Sketch 3 on that face.
    let mut kernel = Part::new(Arc::new(Count::default()));
    let created = |edit| Ref::Created { edit, index: 0 };
    let square = |x: f64| -> Vec<SketchEdit> {
        let corners = [(x, 0.0), (x + 10.0, 0.0), (x + 10.0, 10.0), (x, 10.0)];
        let mut edits: Vec<SketchEdit> = corners
            .iter()
            .map(|&(x, y)| SketchEdit::AddPoint {
                position: Vec3::new(x, y, 0.0),
            })
            .collect();
        for i in 0..4 {
            edits.push(SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(i),
                    end: created((i + 1) % 4),
                }),
                construction: false,
            });
        }
        edits
    };
    let mut bodies = Vec::new();
    for x in [0.0, 5.0] {
        let name = kernel.new_feature_name(Token::Sketch);
        let (sketch, _) = Sketch::new(name.clone(), Plane::Top.frame(false))
            .edit(&square(x))
            .expect("solves");
        let at = kernel.insert(Feature::Sketch(SketchFeature::new(
            name,
            Placement::Base(Plane::Top),
            false,
            sketch,
        )));
        kernel.regenerate(at).expect("regenerates");
        let state = kernel.current();
        let region = state.sketches().last().expect("the sketch").regions[0].name.clone();
        let region = Reference::new(state, region).expect("the region exists");
        let name = kernel.new_feature_name(Token::Extrude);
        let at = kernel.insert(Feature::Extrude(ExtrudeFeature::new(
            name,
            vec![region],
            ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
            false,
            ProfileResult::Solid(ToolOperation::NewBody),
        )));
        kernel.regenerate(at).expect("regenerates");
        let state = kernel.current();
        let body = *state.bodies().last().expect("a new body");
        bodies.push(Reference::new(state, state.world().body(body).name().clone()).expect("the body exists"));
    }
    let name = kernel.new_feature_name(Token::Boolean);
    let at = kernel.insert(Feature::Boolean(BooleanFeature::new(name, BooleanSpec::Unite(bodies))));
    kernel.regenerate(at).expect("unites");
    let state = kernel.current();
    let top: Name = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .find(|n| {
            matches!(n.body(), NameBody::Merged { parts } if parts.iter().all(|p| matches!(
                p.body(),
                NameBody::Created { role: Token::End, .. }
            )))
        })
        .expect("the tops merged into one face");
    let face = Reference::new(state, top).expect("the merged top exists");
    let name = kernel.new_feature_name(Token::Sketch);
    let sketch = Sketch::new(name.clone(), Plane::Top.frame(false));
    let at = kernel.insert(Feature::Sketch(SketchFeature::new(
        name,
        Placement::On(face),
        false,
        sketch,
    )));
    kernel.regenerate(at).expect("the sketch lies on the merged top");
    let frame = *kernel.current().sketches().last().expect("Sketch 3").sketch.frame();
    let content = crate::file::write_part(&kernel);
    let opened = crate::file::read_part(&content, &pm_font::NoFonts).expect("reads");
    let mut read = Part::restore(
        Arc::new(Count::default()),
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables apply");
    read.regenerate(0).expect("the part read regenerates");
    let again = *read.current().sketches().last().expect("Sketch 3").sketch.frame();
    assert_eq!(again, frame);
    assert_eq!(frame.origin().z, 5.0, "on the top");
}

/// A block of length 10 and a new sketch on Top opened on it; returns the open sketch and the face of the block at
/// z = 10 (its end) as the base view shows it, with its edges and vertices.
fn sketch_beside_a_block(ui: &mut Ui) -> (SketchView, pm_protocol::model::FaceMesh) {
    block(ui, 10.0);
    ui.send(RequestBody::EndPreview);
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let (opened, views) = sketch(ui.send(RequestBody::OpenSketch {
        feature: inserted.features[2].name,
        quality: None,
    }));
    let end = views[0]
        .faces
        .iter()
        .find(|f| ui.text(f.face).contains("· End("))
        .expect("the end face of the block")
        .clone();
    (opened, end)
}

#[test]
fn a_dimension_to_an_edge_of_the_model_takes_its_reference_geometry_once() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let edge = end.edges[0].edge;
    let dimension = |point: SketchRef, value: f64| SketchOp::AddConstraint {
        constraint: ConstraintSpec::PointLineDistance {
            point,
            line: SketchRef::Name { name: edge },
            value,
        },
    };
    let (first, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [7.0, 3.0, 0.0],
            },
            dimension(created(0), 2.0),
        ],
    }));
    assert_eq!(first.derivations.len(), 1);
    assert!(first.derivations[0].construction);
    assert_eq!(first.derivations[0].sources, vec![edge]);
    // The request reports what its own operations created, not the implicit derivation.
    assert_eq!(first.created.len(), 2);
    let projected = first
        .entities
        .iter()
        .find(|e| e.derivation.is_some())
        .expect("the edge in the sketch");
    assert!(projected.construction);
    let (second, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [9.0, 4.0, 0.0],
            },
            dimension(created(0), 3.0),
        ],
    }));
    assert_eq!(
        second.derivations.len(),
        1,
        "the reference geometry of the edge is reused"
    );
    assert_eq!(second.constraints.len(), 2);
}

#[test]
fn a_line_drawn_from_a_vertex_of_the_model_starts_at_its_projection() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let vertex = end.vertices[0].vertex;
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [30.0, 30.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: SketchRef::Name { name: vertex },
                    end: created(0),
                },
                construction: false,
            },
        ],
    }));
    let line = drawn
        .entities
        .iter()
        .find(|e| e.derivation.is_none())
        .expect("the line");
    let EntitySpec::Line { start, .. } = line.geometry else {
        panic!("a line");
    };
    let start = drawn.points.iter().find(|p| p.name == start).expect("its start");
    assert!(
        start.derivation.is_some(),
        "the line starts at the point projected from the vertex"
    );
    assert_eq!(start.position[2], 0.0);
}

#[test]
fn a_spline_from_a_vertex_of_the_model_is_made_tangent_and_perpendicular_to_the_edges_through_it() {
    use pm_numerics::Vec3;
    use pm_protocol::sketch::SplineEndsSpec;
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let vertex = end.vertices[0].vertex;
    // A spline that leaves the vertex through two points beside the block.
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [40.0, 25.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [55.0, 20.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::InterpolatingSpline {
                    points: vec![SketchRef::Name { name: vertex }, created(0), created(1)],
                    ends: SplineEndsSpec::Open { start: None, end: None },
                    nodes: None,
                },
                construction: false,
            },
        ],
    }));
    let spline = drawn.created[2][0];
    let relation = |tangent: bool, edge: NameId| {
        let (spline, edge) = (SketchRef::Name { name: spline }, SketchRef::Name { name: edge });
        vec![SketchOp::AddConstraint {
            constraint: if tangent {
                ConstraintSpec::Tangent {
                    curve_a: spline,
                    curve_b: edge,
                }
            } else {
                ConstraintSpec::Perpendicular {
                    curve_a: edge,
                    curve_b: spline,
                }
            },
        }]
    };
    // Of the four edges of the face, the two through the vertex take the relation; the start of the spline lies on
    // neither of the others.
    let mut through = Vec::new();
    for edge in end.edges.iter().map(|e| e.edge) {
        match ui
            .send_raw(RequestBody::PreviewSketch {
                ops: relation(true, edge),
            })
            .0
            .result
        {
            ReplyResult::Ok { .. } => through.push(edge),
            ReplyResult::Failed { error } => {
                let RequestError::Sketch { error } = error else {
                    panic!("a sketch error, got {error:?}")
                };
                assert_eq!(error.code, "Sketch.NotOnEntity");
            }
        }
    }
    sketch(ui.send(RequestBody::EndSketchPreview));
    let [along, across] = through[..] else {
        panic!("two edges through the vertex, got {through:?}")
    };
    let (related, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: relation(true, along),
    }));
    // The relation, the handle of the start and its leg: the start is the end of the edge in the sketch, which has one
    // point for the vertex, so nothing has to hold it on the edge.
    let [relation_name, handle, leg] = related.created[0][..] else {
        panic!("three objects, got {:?}", related.created[0])
    };
    assert_eq!(related.derivations.len(), 2);
    assert!(related.derivations.iter().all(|d| d.construction));
    let entity = |view: &SketchView, name: NameId| {
        view.entities
            .iter()
            .find(|e| e.name == name)
            .expect("the entity")
            .geometry
            .clone()
    };
    let position = |view: &SketchView, name: NameId| {
        let p = view.points.iter().find(|p| p.name == name).expect("the point").position;
        Vec3::from(p)
    };
    let constraint = |view: &SketchView, name: NameId| {
        view.constraints
            .iter()
            .find(|c| c.name == name)
            .expect("the constraint")
            .constraint
            .clone()
    };
    let derivation_of = |view: &SketchView, source: NameId| {
        view.derivations
            .iter()
            .find(|d| d.sources == vec![source])
            .expect("the reference geometry")
            .name
    };
    let taken = |view: &SketchView, source: NameId| {
        let derivation = derivation_of(view, source);
        view.entities
            .iter()
            .find(|e| e.derivation == Some(derivation))
            .expect("the edge in the sketch")
            .name
    };
    let EntitySpec::InterpolatingSpline { points, ends, .. } = entity(&related, spline) else {
        panic!("a spline through points")
    };
    assert_eq!(
        ends,
        SplineEndsSpec::Open {
            start: Some(handle),
            end: None
        }
    );
    let start = points[0];
    let edge_line = taken(&related, along);
    let EntitySpec::Line { start: a, end: b } = entity(&related, edge_line) else {
        panic!("a straight edge")
    };
    assert!([a, b].contains(&start), "the spline starts where the edge ends");
    assert_eq!(
        constraint(&related, relation_name),
        ConstraintSpec::Tangent {
            curve_a: leg,
            curve_b: edge_line
        }
    );
    assert_eq!(entity(&related, leg), EntitySpec::Line { start, end: handle });
    let direction = |view: &SketchView, line: NameId| {
        let EntitySpec::Line { start, end } = entity(view, line) else {
            panic!("a line")
        };
        let d = position(view, end) - position(view, start);
        d * (1.0 / d.length())
    };
    let (leaving, edge_direction) = (direction(&related, leg), direction(&related, edge_line));
    assert!(
        leaving.cross(edge_direction).length() < 1e-7,
        "{leaving:?} along {edge_direction:?}"
    );
    // Perpendicular to the other edge through the vertex, the leg lies as it does: the edges of the block meet at a
    // right angle. The relation alone is new, as the end has its handle and the other edge ends at the vertex too.
    let (both, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: relation(false, across),
    }));
    assert_eq!(both.created[0].len(), 1, "a relation");
    assert_eq!(both.derivations.len(), 3);
    let other_line = taken(&both, across);
    assert_eq!(
        constraint(&both, both.created[0][0]),
        ConstraintSpec::Perpendicular {
            curve_a: other_line,
            curve_b: leg
        }
    );
    let (leaving, other_direction) = (direction(&both, leg), direction(&both, other_line));
    assert!(
        leaving.dot(other_direction).abs() < 1e-7,
        "{leaving:?} across {other_direction:?}"
    );
}

#[test]
fn a_linked_sketch_comes_back_by_undo_and_redo_after_a_change_that_renames_what_it_took() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let (edge, vertex) = (end.edges[0].edge, end.vertices[0].vertex);
    let point = |x: f64, y: f64| SketchOp::AddPoint { position: [x, y, 0.0] };
    // A line from a vertex of the block and a point 3 from one of its edges.
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            point(33.0, -7.0),
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: SketchRef::Name { name: vertex },
                    end: created(0),
                },
                construction: false,
            },
            point(7.0, 4.0),
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::PointLineDistance {
                    point: created(2),
                    line: SketchRef::Name { name: edge },
                    value: 3.0,
                },
            },
        ],
    }));
    let (linked, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let (base, links) = (linked.features[0].name, linked.features[2].name);
    // The places and the names of the linked sketch as it is solved now.
    let state = |ui: &mut Ui| -> Vec<([f64; 3], String)> {
        let open = RequestBody::OpenSketch {
            feature: links,
            quality: None,
        };
        let (view, _) = sketch(ui.send(open));
        ui.send(RequestBody::CancelSketch);
        view.points.iter().map(|p| (p.position, ui.text(p.name))).collect()
    };
    let places = |state: &[([f64; 3], String)]| -> Vec<[f64; 3]> { state.iter().map(|(at, _)| *at).collect() };
    let first = state(&mut ui);
    // A line across the sketch of the block divides its region: the block is the same, its faces have other names.
    sketch(ui.send(RequestBody::OpenSketch {
        feature: base,
        quality: None,
    }));
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            point(5.0, -3.0),
            point(5.0, 30.0),
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: created(0),
                    end: created(1),
                },
                construction: false,
            },
        ],
    }));
    let (divided, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert!(divided.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let renamed = state(&mut ui);
    assert_eq!(places(&renamed), places(&first), "every link holds where it did");
    assert_ne!(renamed, first, "what it took has other names");
    // Each step brings its own names back.
    for _ in 0..2 {
        let (undone, _) = part(ui.send(RequestBody::Undo { quality: None }));
        assert!(undone.features.iter().all(|f| f.status == FeatureStatus::Ok));
        assert_eq!(state(&mut ui), first);
        let (redone, _) = part(ui.send(RequestBody::Redo { quality: None }));
        assert!(redone.features.iter().all(|f| f.status == FeatureStatus::Ok));
        assert_eq!(state(&mut ui), renamed);
    }
    // And the file brings them back as they are.
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert_eq!(state(&mut ui), renamed);
}

#[test]
fn a_point_that_two_derivations_share_survives_the_file_and_a_file_that_shares_it_wrongly_is_refused() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let vertex = end.vertices[0].vertex;
    let take = |source: NameId| SketchOp::Derive {
        kind: DerivationKindSpec::Convert,
        sources: vec![source],
        construction: true,
    };
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![take(vertex)],
    }));
    // Two of the four edges of the face end at the vertex: with one of them the sketch has two points, not three.
    let taken = |view: &SketchView| view.points.iter().filter(|p| p.derivation.is_some()).count();
    let through = end.edges.iter().map(|e| e.edge).find(|&edge| {
        let ops = vec![take(edge)];
        taken(&sketch(ui.send(RequestBody::PreviewSketch { ops })).0) == 2
    });
    let ops = vec![take(through.expect("an edge through the vertex"))];
    let (shared, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    assert_eq!((shared.derivations.len(), taken(&shared)), (2, 2));
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (reopened, _) = part(ui.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    let feature = reopened.features[2].name;
    let (again, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    assert_eq!(again.points, shared.points);
    ui.send(RequestBody::CancelSketch);
    // The point stays when one of the two goes, whichever, also after the file.
    for derivation in again.derivations.iter().map(|d| d.name) {
        sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
        let remove = SketchOp::RemoveDerivation {
            derivation: SketchRef::Name { name: derivation },
        };
        let (left, _) = sketch(ui.send(RequestBody::EditSketch { ops: vec![remove] }));
        assert!(taken(&left) >= 1);
        ui.send(RequestBody::CancelSketch);
    }
    // A point shared by a derivation twice, or shared although no derivation took it.
    let shared_with = content.find("\"sharedWith\":[").expect("the file says who shares it");
    let list = shared_with + "\"sharedWith\":[".len();
    let other: String = content[list..].chars().take_while(char::is_ascii_digit).collect();
    let twice = content.replacen(
        &format!("\"sharedWith\":[{other}]"),
        &format!("\"sharedWith\":[{other},{other}]"),
        1,
    );
    let first = content[..shared_with]
        .rfind("\"derivation\":")
        .expect("who took it first");
    let comma = first + content[first..].find(',').expect("the next field") + 1;
    let by_none = format!("{}{}", &content[..first], &content[comma..]);
    for wrong in [twice, by_none] {
        assert_ne!(wrong, content);
        let refused = ui.refused(RequestBody::OpenPart {
            content: wrong,
            quality: None,
        });
        assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    }
}

#[test]
fn the_dimensions_of_picks_outside_the_sketch_name_the_picks() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let (v0, v1) = (end.vertices[0].vertex, end.vertices[1].vertex);
    let ReplyBody::DimensionCandidates { candidates } = ui.send(RequestBody::DimensionCandidates {
        picks: [v0, v1].map(|name| DimensionPick { name, turn: 0 }).to_vec(),
    }) else {
        panic!("candidates")
    };
    let ConstraintSpec::PointPointDistance { a, b, value } = candidates[0].constraint else {
        panic!("a distance between the vertices, got {:?}", candidates[0].constraint);
    };
    let named = |n| SketchRef::Name { name: n };
    assert_eq!((a, b), (named(v0), named(v1)));
    let (dimensioned, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [3.0, 3.0, 0.0],
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::PointPointDistance {
                    a,
                    b: created(0),
                    value,
                },
            },
        ],
    }));
    assert_eq!(dimensioned.derivations.len(), 1);
    assert_eq!(dimensioned.constraints.len(), 1);
}

/// Inserts a sketch on `placement` behind the features there are, and opens it.
fn opened_on(ui: &mut Ui, placement: PlaneChoice) -> SketchView {
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch { placement, flip: false },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = inserted.features.last().expect("the sketch").name;
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None })).0
}

/// The point that `role` of `curve`, an object outside the open sketch, gives the start of a new line.
fn start_of_a_line_from(ui: &mut Ui, curve: NameId, role: CurvePoint) -> [f64; 3] {
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [3.0, 50.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: SketchRef::PointOf { curve, role },
                    end: created(0),
                },
                construction: false,
            },
        ],
    }));
    let line = drawn.entities.iter().find(|e| e.name == drawn.created[1][0]);
    let EntitySpec::Line { start, .. } = line.expect("the line").geometry else {
        panic!("a line")
    };
    position(&drawn, start)
}

/// The place of a point of the open sketch.
fn position(view: &SketchView, point: NameId) -> [f64; 3] {
    view.points.iter().find(|p| p.name == point).expect("a point").position
}

fn close(a: [f64; 3], b: [f64; 3]) -> bool {
    (0..3).all(|k| (a[k] - b[k]).abs() < 1e-6)
}

#[test]
fn the_centre_and_the_middle_of_a_curve_of_an_earlier_sketch_are_accepted_as_they_are_offered() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let top = PlaneChoice::Base { plane: BasePlane::Top };
    opened_on(&mut ui, top);
    let point = |x: f64, y: f64| SketchOp::AddPoint { position: [x, y, 0.0] };
    // A circle about (−20, 0), and an arc from (20, 0) over (30, 9) to (40, 0): (30 − 20)² + y² = (9 − y)² about
    // (30, y).
    let y = -19.0 / 18.0;
    let entity = |geometry| SketchOp::AddEntity {
        geometry,
        construction: false,
    };
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            point(-20.0, 0.0),
            entity(EntitySpec::Circle {
                center: created(0),
                radius: 8.0,
            }),
            point(30.0, y),
            point(20.0, 0.0),
            point(30.0, 9.0),
            point(40.0, 0.0),
            entity(EntitySpec::Arc {
                center: created(2),
                start: created(3),
                mid: created(4),
                end: created(5),
            }),
        ],
    }));
    let (circle, arc) = (drawn.created[1][0], drawn.created[6][0]);
    ui.send(RequestBody::FinishSketch { quality: None });
    opened_on(&mut ui, top);
    let offered: Vec<_> = snap_points_of(&mut ui, None)
        .into_iter()
        .filter_map(|p| match p.kind {
            SnapKindView::Center { curve } => Some((curve, CurvePoint::Center, p.position)),
            SnapKindView::ArcMiddle { curve } => Some((curve, CurvePoint::Mid, p.position)),
            _ => None,
        })
        .collect();
    let expected = [
        (circle, CurvePoint::Center, [-20.0, 0.0, 0.0]),
        (arc, CurvePoint::Center, [30.0, y, 0.0]),
        (arc, CurvePoint::Mid, [30.0, 9.0, 0.0]),
    ];
    assert_eq!(offered.len(), expected.len(), "{offered:?}");
    for (curve, role, at) in expected {
        let place = offered.iter().find(|(c, r, _)| (*c, *r) == (curve, role));
        assert!(close(place.expect("offered").2, at));
        assert!(close(start_of_a_line_from(&mut ui, curve, role), at), "{role:?}");
    }
}

#[test]
fn a_dimension_to_the_centre_of_a_circular_edge_is_accepted_as_it_is_offered() {
    let mut ui = Ui::new();
    let views = circle_extruded(&mut ui);
    let end = views[0]
        .faces
        .iter()
        .find(|f| ui.text(f.face).contains("· End("))
        .expect("the end face");
    let (face, rim) = (end.face, end.edges[0].edge);
    opened_on(&mut ui, PlaneChoice::On { reference: face });
    let point = |x: f64, y: f64| SketchOp::AddPoint { position: [x, y, 0.0] };
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            point(-20.0, -10.0),
            point(0.0, -6.0),
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: created(0),
                    end: created(1),
                },
                construction: false,
            },
        ],
    }));
    let (start, line) = (drawn.created[0][0], drawn.created[2][0]);
    // From the line one distance, from its start the direct one and those along the axes.
    for (pick, count) in [(line, 1), (start, 3)] {
        let ReplyBody::DimensionCandidates { candidates } = ui.send(RequestBody::DimensionCandidates {
            picks: [pick, rim].map(|name| DimensionPick { name, turn: 0 }).to_vec(),
        }) else {
            panic!("candidates")
        };
        assert_eq!(candidates.len(), count);
        for candidate in candidates {
            let constraint = candidate.constraint;
            let ops = vec![SketchOp::AddConstraint {
                constraint: constraint.clone(),
            }];
            let (dimensioned, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
            for (point, at) in [(start, [-20.0, -10.0, 0.0]), (drawn.created[1][0], [0.0, -6.0, 0.0])] {
                assert!(
                    close(position(&dimensioned, point), at),
                    "{constraint:?} has the value it measured"
                );
            }
            ui.send(RequestBody::UndoSketch);
        }
    }
}

#[test]
fn the_centre_of_a_circular_edge_is_offered_and_accepted_in_a_sketch_at_an_angle_to_it() {
    let mut ui = Ui::new();
    let views = circle_extruded(&mut ui);
    let rims: Vec<NameId> = views[0].faces.iter().flat_map(|f| &f.edges).map(|e| e.edge).collect();
    let slope = pm_numerics::sqrt(0.5);
    let (planed, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Plane {
                definition: PlaneDefinition::Fixed {
                    point: [0.0, 0.0, 40.0],
                    normal: [slope, 0.0, slope],
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let reference = planed.features[2].name;
    let opened = opened_on(&mut ui, PlaneChoice::On { reference });
    let frame = opened.frame;
    let in_space =
        |p: [f64; 3]| [0, 1, 2].map(|k| frame.origin[k] + p[0] * frame.x[k] + p[1] * frame.y[k] + p[2] * frame.z[k]);
    let mut found = Vec::new();
    for offer in snap_points_of(&mut ui, None) {
        let SnapKindView::Center { curve } = offer.kind else {
            continue;
        };
        assert!(rims.contains(&curve));
        assert_eq!(offer.position[2], 0.0, "in the plane of the sketch");
        let centre = in_space(offer.seen);
        assert!(
            close([centre[0], centre[1], 0.0], [0.0; 3]),
            "seen on the axis: {centre:?}"
        );
        found.push(centre[2]);
        assert!(close(
            start_of_a_line_from(&mut ui, curve, CurvePoint::Center),
            offer.position
        ));
    }
    found.sort_by(f64::total_cmp);
    assert!(
        found.len() == 2 && found[0].abs() < 1e-6 && (found[1] - 10.0).abs() < 1e-6,
        "{found:?}"
    );
}

/// What the kernel says the curves outside the open sketch become in it.
fn images_of(ui: &mut Ui) -> Vec<CurveImageView> {
    let ReplyBody::SnapPoints { images, .. } = ui.send(RequestBody::SnapPoints {
        anchor: None,
        around: Vec::new(),
    }) else {
        panic!("snap points")
    };
    images
}

#[test]
fn a_line_stands_across_a_circle_seen_edge_on_from_its_outermost_point() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    opened_on(
        &mut ui,
        PlaneChoice::Base {
            plane: BasePlane::Right,
        },
    );
    let point = |x: f64, y: f64| SketchOp::AddPoint { position: [x, y, 0.0] };
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            point(4.0, 3.0),
            SketchOp::AddEntity {
                geometry: EntitySpec::Circle {
                    center: created(0),
                    radius: 8.0,
                },
                construction: false,
            },
        ],
    }));
    let circle = drawn.created[1][0];
    ui.send(RequestBody::FinishSketch { quality: None });

    // Along x the circle is a circle, about the axis its plane contains a line, and at an angle to both an ellipse.
    opened_on(
        &mut ui,
        PlaneChoice::Base {
            plane: BasePlane::Right,
        },
    );
    let [round] = images_of(&mut ui)[..] else {
        panic!("one curve")
    };
    let CurveImageKind::Round { center } = round.image else {
        panic!("a circle: {round:?}")
    };
    assert!(round.curve == circle && close(center, [4.0, 3.0, 0.0]));
    ui.send(RequestBody::CancelSketch);
    opened_on(
        &mut ui,
        PlaneChoice::Base {
            plane: BasePlane::Front,
        },
    );
    let [line] = images_of(&mut ui)[..] else {
        panic!("one curve")
    };
    let CurveImageKind::Line { direction: [x, y, _] } = line.image else {
        panic!("a line: {line:?}")
    };
    assert!(line.curve == circle && x.abs() < 1e-9 && (y.abs() - 1.0).abs() < 1e-9);

    // The line of the report: from the top of the circle away from it, across it.
    let offered = snap_points_of(&mut ui, None);
    let tops = offered.iter().filter_map(|p| match p.kind {
        SnapKindView::Outermost { curve, end } => Some((curve, end, p.position)),
        _ => None,
    });
    let (curve, end, at) = tops.max_by(|a, b| a.2[1].total_cmp(&b.2[1])).expect("the top");
    assert!(close(at, [0.0, 11.0, 0.0]), "{at:?}");
    let role = match end {
        SegmentEndView::Start => CurvePoint::Start,
        SegmentEndView::End => CurvePoint::End,
    };
    let (view, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            point(-20.0, 11.5),
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: SketchRef::PointOf { curve, role },
                    end: created(0),
                },
                construction: false,
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::Perpendicular {
                    curve_a: created(1),
                    curve_b: SketchRef::Name { name: circle },
                },
            },
        ],
    }));
    let drawn = view.entities.iter().find(|e| e.name == view.created[1][0]);
    let EntitySpec::Line { start, end } = drawn.expect("the line").geometry else {
        panic!("a line")
    };
    assert!(close(position(&view, start), at), "it starts at the top");
    let [x, y, _] = position(&view, end);
    assert!(
        (y - at[1]).abs() < 1e-6 && x < -10.0,
        "it runs away from the circle: {x}, {y}"
    );
    assert_eq!(view.derivations.len(), 1, "the point and the line are of one image");
}

#[test]
fn converting_a_face_bounds_a_region_until_the_derivation_is_removed() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let (converted, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::Derive {
            kind: pm_protocol::sketch::DerivationKindSpec::Convert,
            sources: vec![end.face],
            construction: false,
        }],
    }));
    assert_eq!(converted.entities.len(), 4);
    assert!(
        converted
            .entities
            .iter()
            .all(|e| e.derivation == Some(converted.derivations[0].name))
    );
    assert_eq!(converted.regions.len(), 1);
    // The derivation and its four sides and four corners.
    assert_eq!(converted.created[0].len(), 9);
    let refused = ui.refused(RequestBody::EditSketch {
        ops: vec![SketchOp::RemoveEntity {
            entity: SketchRef::Name {
                name: converted.entities[0].name,
            },
        }],
    });
    assert!(
        matches!(refused, RequestError::Sketch { ref error } if error.code == "Sketch.Derived"),
        "{refused:?}"
    );
    let (removed, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::RemoveDerivation {
            derivation: SketchRef::Name {
                name: converted.derivations[0].name,
            },
        }],
    }));
    assert!(removed.derivations.is_empty() && removed.entities.is_empty());
    let (finished, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert_eq!(finished.features[2].status, FeatureStatus::Ok);
}

#[test]
fn an_offset_of_a_face_closes_its_corners_and_refuses_no_distance() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let derive = |distance| RequestBody::EditSketch {
        ops: vec![SketchOp::Derive {
            kind: DerivationKindSpec::Offset { distance },
            sources: vec![end.face],
            construction: false,
        }],
    };
    assert!(matches!(ui.refused(derive(0.0)), RequestError::BadRequest { .. }));
    let (offset, _) = sketch(ui.send(derive(1.5)));
    assert_eq!(offset.derivations[0].kind, DerivationKindSpec::Offset { distance: 1.5 });
    // Four sides and four arcs around the corners, one region.
    assert_eq!(offset.entities.len(), 8);
    assert_eq!(offset.regions.len(), 1);
    let (finished, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert_eq!(finished.features[2].status, FeatureStatus::Ok);
}

#[test]
fn a_new_distance_of_an_offset_keeps_its_names_and_yields_what_a_new_offset_yields() {
    // The positions of the points of the sketch an offset of the end face by `distance` yields, in their order.
    let offset_by = |ui: &mut Ui, distance| {
        let (_, end) = sketch_beside_a_block(ui);
        sketch(ui.send(RequestBody::EditSketch {
            ops: vec![SketchOp::Derive {
                kind: DerivationKindSpec::Offset { distance },
                sources: vec![end.face],
                construction: false,
            }],
        }))
        .0
    };
    let mut ui = Ui::new();
    let before = offset_by(&mut ui, 1.5);
    let derivation = SketchRef::Name {
        name: before.derivations[0].name,
    };
    let (changed, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::SetDerivationKind {
            derivation,
            kind: DerivationKindSpec::Offset { distance: 3.0 },
        }],
    }));
    assert_eq!(changed.derivations[0].name, before.derivations[0].name);
    assert_eq!(
        changed.derivations[0].kind,
        DerivationKindSpec::Offset { distance: 3.0 }
    );
    let names = |view: &SketchView| view.entities.iter().map(|e| e.name).collect::<Vec<_>>();
    assert_eq!(names(&changed), names(&before));
    let fresh = offset_by(&mut Ui::new(), 3.0);
    assert_eq!(changed.points.len(), fresh.points.len());
    for (a, b) in changed.points.iter().zip(&fresh.points) {
        assert!(
            a.position
                .iter()
                .zip(b.position)
                .all(|(x, y)| (x - y).abs() <= pm_numerics::CONSTRAINT_TARGET),
            "{a:?} {b:?}"
        );
    }
}

#[test]
fn a_derivation_keeps_its_kind_and_only_a_derivation_of_the_sketch_changes() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    let (offset, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::Derive {
            kind: DerivationKindSpec::Offset { distance: 1.5 },
            sources: vec![end.face],
            construction: false,
        }],
    }));
    let set = |name, kind| RequestBody::EditSketch {
        ops: vec![SketchOp::SetDerivationKind {
            derivation: SketchRef::Name { name },
            kind,
        }],
    };
    let derivation = offset.derivations[0].name;
    for refused in [
        set(derivation, DerivationKindSpec::Convert),
        set(derivation, DerivationKindSpec::Offset { distance: 0.0 }),
        set(offset.entities[0].name, DerivationKindSpec::Offset { distance: 2.0 }),
    ] {
        assert!(matches!(ui.refused(refused), RequestError::BadRequest { .. }));
    }
}

#[test]
fn a_preview_of_the_sketch_is_shown_until_it_ends_and_takes_no_step() {
    let mut ui = Ui::new();
    let (before, end) = sketch_beside_a_block(&mut ui);
    let ops = |distance| {
        vec![SketchOp::Derive {
            kind: DerivationKindSpec::Offset { distance },
            sources: vec![end.face],
            construction: false,
        }]
    };
    let (previewed, _) = sketch(ui.send(RequestBody::PreviewSketch { ops: ops(1.5) }));
    assert_eq!(previewed.derivations.len(), 1);
    assert_eq!(previewed.can_undo, before.can_undo);
    // A preview follows the pointer as a drag does: without regions, which the edit that commits it brings.
    assert!(previewed.regions.is_empty());
    // A newer preview replaces the one shown.
    let (replaced, _) = sketch(ui.send(RequestBody::PreviewSketch { ops: ops(3.0) }));
    assert_eq!(replaced.derivations.len(), 1);
    assert_eq!(
        replaced.derivations[0].kind,
        DerivationKindSpec::Offset { distance: 3.0 }
    );
    let (ended, _) = sketch(ui.send(RequestBody::EndSketchPreview));
    assert!(ended.derivations.is_empty());
    // The edit after a preview applies its own batch to the history, once.
    let _ = ui.send(RequestBody::PreviewSketch { ops: ops(1.5) });
    let (edited, _) = sketch(ui.send(RequestBody::EditSketch { ops: ops(2.0) }));
    assert_eq!(edited.derivations.len(), 1);
    assert_eq!(
        edited.regions.len(),
        1,
        "the offset of the end of the block closes a region"
    );
    assert_eq!(edited.derivations[0].kind, DerivationKindSpec::Offset { distance: 2.0 });
    assert!(edited.can_undo);
    let (undone, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert!(undone.derivations.is_empty());
    // A refused preview leaves the sketch as it was.
    assert!(matches!(
        ui.refused(RequestBody::PreviewSketch { ops: ops(0.0) }),
        RequestError::BadRequest { .. }
    ));
}

#[test]
fn a_preview_names_everything_it_adds_also_the_reference_geometry_of_what_its_operations_name() {
    use pm_protocol::sketch::SplineEndsSpec;
    let mut ui = Ui::new();
    let (before, end) = sketch_beside_a_block(&mut ui);
    assert!(before.previewed.is_empty());
    let vertex = end.vertices[0].vertex;
    // A spline that would start on a vertex of the model, as its tool previews it under the pointer.
    let ops = |from: SketchRef| {
        vec![
            SketchOp::AddPoint {
                position: [40.0, 25.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::InterpolatingSpline {
                    points: vec![from, created(0)],
                    ends: SplineEndsSpec::Open { start: None, end: None },
                    nodes: None,
                },
                construction: false,
            },
        ]
    };
    let (preview, _) = sketch(ui.send(RequestBody::PreviewSketch {
        ops: ops(SketchRef::Name { name: vertex }),
    }));
    // The request reports what its operations created: the point and the spline.
    let created: Vec<NameId> = preview.created.iter().flatten().copied().collect();
    assert_eq!(created.len(), 2);
    // The preview also holds the reference geometry of the vertex, which the history of the sketch does not: the
    // derivation and its point. All of them are named as what the preview adds.
    let [derivation] = &preview.derivations[..] else {
        panic!("the reference geometry of the vertex, got {:?}", preview.derivations)
    };
    let taken = preview
        .points
        .iter()
        .find(|p| p.derivation == Some(derivation.name))
        .expect("the point of the vertex")
        .name;
    assert!(!created.contains(&taken) && !created.contains(&derivation.name));
    let mut expected = created.clone();
    expected.extend([taken, derivation.name]);
    let sorted = |names: &[NameId]| {
        let mut names = names.to_vec();
        names.sort();
        names
    };
    assert_eq!(sorted(&preview.previewed), sorted(&expected));
    // Nothing of the sketch before is among them.
    assert!(before.points.iter().all(|p| !preview.previewed.contains(&p.name)));
    // The point of the preview is no object of the sketch: an operation that names it is refused.
    let refused = ui.refused(RequestBody::PreviewSketch {
        ops: ops(SketchRef::Name { name: taken }),
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    // Without the preview, and after the edit that applies it, the view holds nothing its history lacks.
    let (ended, _) = sketch(ui.send(RequestBody::EndSketchPreview));
    assert!(ended.previewed.is_empty() && ended.derivations.is_empty());
    let _ = ui.send(RequestBody::PreviewSketch {
        ops: ops(SketchRef::Name { name: vertex }),
    });
    let (edited, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: ops(SketchRef::Name { name: vertex }),
    }));
    assert!(edited.previewed.is_empty());
    assert_eq!(edited.derivations.len(), 1);
    // Applied, the point of the vertex is a point of the sketch, which an operation names.
    let applied = edited
        .points
        .iter()
        .find(|p| p.derivation.is_some())
        .expect("the point of the vertex")
        .name;
    let (again, _) = sketch(ui.send(RequestBody::PreviewSketch {
        ops: ops(SketchRef::Name { name: applied }),
    }));
    assert_eq!(again.previewed.len(), 2, "the new point and the new spline");
}

/// A batch of two new points and the arc between them through a position.
fn arc_through(through: [f64; 3]) -> Vec<SketchOp> {
    vec![
        SketchOp::AddPoint {
            position: [20.0, 0.0, 0.0],
        },
        SketchOp::AddPoint {
            position: [40.0, 0.0, 0.0],
        },
        SketchOp::AddShape {
            shape: ShapeSpec::ArcThrough {
                start: created(0),
                end: created(1),
                through,
            },
            construction: false,
        },
    ]
}

#[test]
fn a_shape_is_previewed_as_it_is_applied_and_reports_what_it_created() {
    let mut ui = Ui::new();
    let (before, _) = sketch_beside_a_block(&mut ui);
    let ops = arc_through([30.0, 10.0, 0.0]);
    let (preview, _) = sketch(ui.send(RequestBody::PreviewSketch { ops: ops.clone() }));
    assert_eq!(preview.created[2].len(), 3, "the arc, its centre and its middle");
    // What the preview adds is what its operations created: it takes nothing from outside the sketch.
    let mut added = preview.previewed.clone();
    let mut created: Vec<NameId> = preview.created.iter().flatten().copied().collect();
    added.sort();
    created.sort();
    assert_eq!(added, created);
    let (ended, _) = sketch(ui.send(RequestBody::EndSketchPreview));
    assert!(ended.previewed.is_empty());
    assert_eq!(ended.entities.len(), before.entities.len());
    let (edited, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    assert!(edited.previewed.is_empty());
    assert_eq!(edited.created, preview.created);
    assert_eq!(edited.entities.len(), before.entities.len() + 1);
}

#[test]
fn a_shape_of_no_determining_clicks_is_refused_with_its_code() {
    let mut ui = Ui::new();
    sketch_beside_a_block(&mut ui);
    let refused = ui.refused(RequestBody::EditSketch {
        ops: arc_through([30.0, 0.0, 0.0]),
    });
    let RequestError::Sketch { error } = refused else {
        panic!("not an error of the sketch: {refused:?}");
    };
    assert_eq!(error.code, "Sketch.NoShape");
}

#[test]
fn a_reference_beyond_the_objects_of_a_shape_is_a_bad_request() {
    let mut ui = Ui::new();
    sketch_beside_a_block(&mut ui);
    let mut ops = arc_through([30.0, 10.0, 0.0]);
    ops.push(SketchOp::AddConstraint {
        constraint: ConstraintSpec::Fix {
            point: SketchRef::Created { op: 2, index: 3 },
        },
    });
    assert!(matches!(
        ui.refused(RequestBody::EditSketch { ops }),
        RequestError::BadRequest { .. }
    ));
}

#[test]
fn a_shape_on_a_vertex_of_the_model_takes_its_reference_geometry() {
    let mut ui = Ui::new();
    let (before, end) = sketch_beside_a_block(&mut ui);
    let vertex = end.vertices[0].vertex;
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddShape {
            shape: ShapeSpec::Circle {
                center: SketchRef::Name { name: vertex },
                on: [90.0, 90.0, 0.0],
            },
            construction: false,
        }],
    }));
    assert_eq!(drawn.derivations.len(), before.derivations.len() + 1);
}

fn polygon_ops(center: [f64; 3], corner: [f64; 3], sides: u32) -> Vec<SketchOp> {
    vec![
        SketchOp::AddPoint { position: center },
        SketchOp::AddPoint { position: corner },
        SketchOp::AddShape {
            shape: ShapeSpec::Polygon {
                center: created(0),
                corner: created(1),
                sides,
            },
            construction: false,
        },
    ]
}

#[test]
fn a_polygon_on_a_strained_sphere_stops_when_its_measured_sides_agree() {
    // At this radius the quadrature intervals of adjacent sides change as
    // the solver moves the free polygon toward the requested placement.
    const RADIUS: f64 = 50.0;
    const SIDES: u32 = 6;
    // Allow twice the steps of the initial solve and its corrections together.
    const STEP_BUDGET: u64 = 24;
    let mut ui = Ui::new();
    let content = include_str!("../../../parts/bugs/lay-out-a-polygon-near-the-pole-of-a-trimmed-sphere.part.json");
    let (view, _) = part(ui.send(RequestBody::OpenPart {
        content: content.to_string(),
        quality: None,
    }));
    let feature = view.features.last().expect("the Surface Sketch").name;
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let ops = polygon_ops([0.0; 3], [RADIUS, 0.0, 0.0], SIDES);
    let (reply, record) = Trace::record(TraceLevel::Spans, "preview".to_string(), monotonic_clock, || {
        ui.send(RequestBody::PreviewSketch { ops })
    });
    let (drawn, _) = sketch(reply);
    let lines = drawn
        .entities
        .iter()
        .filter(|e| matches!(e.geometry, EntitySpec::Line { .. }))
        .count();
    assert_eq!(lines, SIDES as usize);
    let steps: u64 = record
        .expect("spans")
        .entries
        .iter()
        .filter_map(|entry| match &entry.item {
            TraceItem::End(Span::SketchSolve, counters) => Some(counters.get(Counter::GaussNewtonSteps)),
            _ => None,
        })
        .sum();
    assert!((1..=STEP_BUDGET).contains(&steps), "steps to equal sides: {steps}");
}

#[test]
fn a_polygon_is_drawn_with_the_names_it_announces_and_refused_with_too_many_sides() {
    let mut ui = Ui::new();
    rectangle_on_top(&mut ui);
    let (view, _) = part(ui.send(RequestBody::EndPreview));
    sketch(ui.send(RequestBody::OpenSketch {
        feature: view.features[0].name,
        quality: None,
    }));
    let polygon = |sides| polygon_ops([50.0, 50.0, 0.0], [56.0, 50.0, 0.0], sides);
    let RequestError::Sketch { error } = ui.refused(RequestBody::EditSketch { ops: polygon(u32::MAX) }) else {
        panic!("a sketch error")
    };
    assert_eq!(error.code, "Sketch.PolygonSides");
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: polygon(6) }));
    // Six sides and the circle, five new corners, six corners on the circle, five equal lengths.
    assert_eq!(drawn.created[2].len(), 7 + 5 + 6 + 5);
    let kinds = drawn.created[2][..7].iter().map(|name| {
        let entity = drawn.entities.iter().find(|e| e.name == *name).expect("an entity");
        (matches!(entity.geometry, EntitySpec::Line { .. }), entity.construction)
    });
    let expected = [(true, false); 6].into_iter().chain([(false, true)]);
    assert!(kinds.eq(expected));
}

#[test]
fn an_ellipse_is_drawn_from_its_centre_the_end_of_a_semi_axis_and_its_width() {
    let mut ui = Ui::new();
    let (before, _) = sketch_beside_a_block(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [40.0, 40.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [50.0, 40.0, 0.0],
            },
            SketchOp::AddShape {
                shape: ShapeSpec::Ellipse {
                    center: created(0),
                    major: created(1),
                    width: [47.0, 44.0, 0.0],
                },
                construction: false,
            },
        ],
    }));
    assert_eq!(drawn.entities.len(), before.entities.len() + 1);
    let [ellipse, minor] = drawn.created[2][..] else {
        panic!(
            "the ellipse and the end of its second semi-axis, got {:?}",
            drawn.created[2]
        );
    };
    let entity = drawn.entities.iter().find(|e| e.name == ellipse).expect("the ellipse");
    let expected = EntitySpec::Ellipse {
        center: drawn.created[0][0],
        major: drawn.created[1][0],
        minor,
    };
    assert_eq!(entity.geometry, expected);
    let end = drawn.points.iter().find(|p| p.name == minor).expect("the end");
    assert_eq!(end.position, [40.0, 44.0, 0.0]);
}

#[test]
fn a_line_is_split_where_the_user_clicked_beside_it() {
    let mut ui = Ui::new();
    block(&mut ui, 10.0);
    let (view, _) = part(ui.send(RequestBody::EndPreview));
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: view.features[0].name,
        quality: None,
    }));
    let line = opened.entities[0].name;
    let (split, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::Split {
            entity: SketchRef::Name { name: line },
            at: SplitPlaceSpec::Nearest {
                position: [8.0, 0.25, 0.0],
            },
        }],
    }));
    assert_eq!(split.entities.len(), opened.entities.len() + 1);
    let between = split.created[0][SPLIT_PIECES];
    let between = split.points.iter().find(|p| p.name == between).expect("the new point");
    assert_eq!(between.position, [8.0, 0.0, 0.0]);
}

#[test]
fn a_line_is_extended_to_an_edge_of_the_model() {
    let mut ui = Ui::new();
    let (before, end) = sketch_beside_a_block(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [60.0, 5.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [50.0, 5.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: created(0),
                    end: created(1),
                },
                construction: false,
            },
        ],
    }));
    let (from, line) = (drawn.created[1][0], drawn.created[2][0]);
    // Every edge of the face in the plane of the sketch is tried: the line meets those across it.
    let reached: Vec<f64> = end
        .edges
        .iter()
        .filter_map(|edge| {
            let reply = ui.send_raw(RequestBody::PreviewSketch {
                ops: vec![SketchOp::Extend {
                    entity: SketchRef::Name { name: line },
                    end: SketchRef::Name { name: from },
                    target: SketchRef::Name { name: edge.edge },
                }],
            });
            let ReplyResult::Ok { body } = reply.0.result else {
                return None;
            };
            let (sketch, _) = sketch(body);
            assert_eq!(sketch.derivations.len(), before.derivations.len() + 1);
            sketch.points.iter().find(|p| p.name == from).map(|p| p.position[0])
        })
        .collect();
    assert_eq!(reached.len(), 2, "the two edges across the line, {reached:?}");
    assert!(reached.iter().all(|&x| x < 50.0));
}

#[test]
fn a_spatial_sketch_keeps_its_points_in_space_through_the_file() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let (part_view, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::SpatialSketch,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = part_view.features[0].name;
    assert_eq!(part_view.features[0].spec, FeatureSpec::SpatialSketch);
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    assert_eq!(opened.space, pm_protocol::sketch::SketchSpaceView::Spatial);
    // The points of a plane (crossings, quadrants, feet) are offered in no space.
    assert!(snap_points_of(&mut ui, Some([1.0, 2.0, 3.0])).is_empty());
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [10.0, 0.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [10.0, 0.0, 8.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: created(0),
                    end: created(1),
                },
                construction: false,
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::DepthLine { line: created(2) },
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::DepthDistance {
                    a: created(0),
                    b: created(1),
                    value: 12.0,
                },
            },
        ],
    }));
    assert!(drawn.regions.is_empty(), "a spatial sketch bounds no regions");
    // The distance in z lies along z, its label anywhere in space.
    let depth = drawn.created[4][0];
    let (labelled, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::SetLabel {
            constraint: SketchRef::Name { name: depth },
            label: [3.0, -2.0, 1.0],
        }],
    }));
    let dimension_of = |view: &SketchView| {
        view.constraints
            .iter()
            .find(|c| c.name == depth)
            .and_then(|c| c.dimension.clone())
            .expect("the distance in z is a dimension")
    };
    let measured = dimension_of(&labelled);
    let pm_protocol::sketch::DimensionGeometryView::Linear { a, b, axis } = measured.geometry else {
        panic!("a distance")
    };
    assert_eq!((axis, measured.label), (Some([0.0, 0.0, 1.0]), Some([3.0, -2.0, 1.0])));
    assert!((b[2] - a[2] - 12.0).abs() < 1e-6 && (measured.anchor[2] - (a[2] + b[2]) / 2.0).abs() < 1e-12);
    let (bottom, top) = (drawn.created[0][0], drawn.created[1][0]);
    let at = |view: &SketchView, point: NameId| view.points.iter().find(|p| p.name == point).expect("a point").position;
    let (b, t) = (at(&drawn, bottom), at(&drawn, top));
    assert!((t[2] - b[2] - 12.0).abs() < 1e-6, "{b:?} below {t:?}");
    assert_eq!((t[0], t[1]), (b[0], b[1]), "along z");
    let (finished, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert!(matches!(finished.features[0].status, FeatureStatus::Ok));

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    fresh.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (opened, _) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[0].spec, FeatureSpec::SpatialSketch);
    let (reopened, _) = sketch(fresh.send(RequestBody::OpenSketch {
        feature: opened.features[0].name,
        quality: None,
    }));
    let mut heights: Vec<f64> = reopened.points.iter().map(|p| p.position[2]).collect();
    heights.sort_by(f64::total_cmp);
    assert_eq!(
        heights,
        vec![b[2], 0.0, t[2]],
        "the origin and both points, at their heights"
    );
    assert_eq!(
        dimension_of(&reopened).label,
        Some([3.0, -2.0, 1.0]),
        "the label in space"
    );
}

/// A session with a cylinder of radius 5 around the origin of Top, 10 high, its sketch and its extrusion; returns the
/// views of the extrusion.
fn extruded_cylinder(ui: &mut Ui) -> Vec<ModelView> {
    let (inserted, _) = part(ui.send(RequestBody::Edit {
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
        feature: inserted.features[0].name,
        quality: None,
    }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddShape {
            shape: ShapeSpec::Circle {
                center: SketchRef::Name { name: opened.origin },
                on: [5.0, 0.0, 0.0],
            },
            construction: false,
        }],
    }));
    let region = drawn.regions[0].name;
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    ui.send(RequestBody::EndPreview);
    views
}

#[test]
fn a_surface_sketch_lies_on_the_mantle_refuses_a_sharp_face_and_survives_the_file() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let views = extruded_cylinder(&mut ui);
    let mantle = views[0].faces.iter().find(|f| !f.planar).expect("the mantle").face;
    let top = views[0]
        .faces
        .iter()
        .find(|face| face.planar && face.edges.iter().all(|e| (e.middle[2] - 10.0).abs() < 1e-9))
        .expect("the flat face at the top")
        .face;
    let near = SurfaceOrigin::Near {
        face: 0,
        point: [5.5, 0.0, 4.0],
    };
    // The lid meets the mantle at a sharp Edge: refused as a whole, naming it.
    let error = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::SurfaceSketch {
                faces: vec![mantle, top],
                origin: near,
            },
            expressions: Vec::new(),
        },
        quality: None,
    });
    let RequestError::Refused { error: view } = &error else {
        panic!("a refused set of Faces, got {error:?}")
    };
    assert_eq!(
        (view.code.as_str(), view.objects.as_slice()),
        ("Parameter.NotTangent", [top].as_slice())
    );
    // A face that is no Face, and an origin on no Face of the set, are bad requests.
    let error = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::SurfaceSketch {
                faces: vec![mantle],
                origin: SurfaceOrigin::Near {
                    face: 1,
                    point: [5.0, 0.0, 4.0],
                },
            },
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(error, RequestError::BadRequest { .. }), "{error:?}");
    // The mantle alone: the origin is the place of the mantle nearest to the point.
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::SurfaceSketch {
                faces: vec![mantle],
                origin: near,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = &inserted.features[2];
    assert_eq!(feature.status, FeatureStatus::Ok);
    let FeatureSpec::SurfaceSketch {
        faces,
        origin: SurfaceOrigin::Place { face: 0, uv, ranges },
    } = &feature.spec
    else {
        panic!("a Surface Sketch with its place, got {:?}", feature.spec)
    };
    assert_eq!(faces, &[mantle]);
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: feature.name,
        quality: None,
    }));
    let [x, y, z] = opened.frame.origin;
    assert!(
        (x - 5.0).abs() < 1e-9 && y.abs() < 1e-9 && (z - 4.0).abs() < 1e-9,
        "the origin on the mantle"
    );
    let boundaries: Vec<_> = opened
        .derivations
        .iter()
        .filter(|d| d.kind == DerivationKindSpec::Boundary)
        .collect();
    assert_eq!(boundaries.len(), 1);
    assert!(boundaries[0].sources.is_empty());
    assert_eq!(opened.entities.len(), 2, "the two rings unrolled");
    // The lid stands for its ring, an Edge of the mantle: converted into the flat, a line one turn long at the height
    // of the ring, 6 above the origin.
    let (converted, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::Derive {
            kind: DerivationKindSpec::Convert,
            sources: vec![top],
            construction: false,
        }],
    }));
    let ring = converted.created[0][1];
    let ring = converted
        .entities
        .iter()
        .find(|e| e.name == ring)
        .expect("the converted ring");
    let EntitySpec::Line { start, end } = ring.geometry else {
        panic!("a ring of a cylinder is a line in the flat, got {:?}", ring.geometry)
    };
    let position = |name| {
        converted
            .points
            .iter()
            .find(|p| p.name == name)
            .expect("a point")
            .position
    };
    let (start, end) = (position(start), position(end));
    assert!(
        (start[1] - 6.0).abs() < 1e-9 && (end[1] - 6.0).abs() < 1e-9,
        "{start:?} {end:?}"
    );
    assert!(
        ((end[0] - start[0]).abs() - std::f64::consts::TAU * 5.0).abs() < 1e-9,
        "one turn long"
    );
    sketch(ui.send(RequestBody::UndoSketch));
    // Pierce needs a plane in space, which a Surface Sketch has not.
    let error = ui.refused(RequestBody::EditSketch {
        ops: vec![SketchOp::Derive {
            kind: DerivationKindSpec::Intersection,
            sources: vec![top],
            construction: false,
        }],
    });
    let RequestError::Sketch { error: view } = &error else {
        panic!("a refused derivation, got {error:?}")
    };
    assert_eq!(view.code, "Sketch.PlanarOnly");
    // Points drawn in the flat lie on the mantle in the model, one of them a turn on.
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [1.0, 2.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [1.0 + std::f64::consts::TAU * 5.0, -2.0, 0.0],
            },
        ],
    }));
    let (finished, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert_eq!(finished.features[2].status, FeatureStatus::Ok);
    let display = views[0]
        .sketches
        .iter()
        .find(|s| s.feature == feature.name)
        .expect("the Surface Sketch is shown");
    for point in &display.points {
        let [x, y, _] = point.position;
        assert!(
            (pm_numerics::Vec2::new(x, y).length() - 5.0).abs() < 1e-6,
            "{point:?} on the mantle"
        );
    }
    // Each curve and each piece carries a point on the mantle for its label.
    let middles = display
        .curves
        .iter()
        .filter(|c| c.curve.is_some())
        .map(|c| c.middle.expect("a point of the curve"))
        .chain(display.pieces.iter().map(|p| p.middle))
        .collect::<Vec<_>>();
    assert!(!middles.is_empty());
    for [x, y, z] in middles {
        assert!(
            (pm_numerics::Vec2::new(x, y).length() - 5.0).abs() < 1e-6,
            "{x} {y} {z} on the mantle"
        );
    }
    // The file keeps the Faces, the place of the origin, the boundary, how the flat goes around and the place of every
    // point of the user with its turn, and writes them again as it read them.
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    for kept in ["\"turns\":{\"beside\":", "\"place\"", "\"turn\":1"] {
        assert!(content.contains(kept), "{kept} in the file");
    }
    let mut fresh = Ui::new();
    fresh.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (reopened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    let again = &reopened.features[2];
    assert_eq!(again.status, FeatureStatus::Ok);
    let FeatureSpec::SurfaceSketch {
        origin:
            SurfaceOrigin::Place {
                face: 0,
                uv: read,
                ranges: read_ranges,
            },
        ..
    } = &again.spec
    else {
        panic!("a Surface Sketch, got {:?}", again.spec)
    };
    assert_eq!((read, read_ranges), (uv, ranges));
    let (sketch_again, _) = sketch(fresh.send(RequestBody::OpenSketch {
        feature: again.name,
        quality: None,
    }));
    assert_eq!(sketch_again.points.len(), opened.points.len() + 2);
    let ReplyBody::PartFile { content: written } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(written, content);
    // A place in a range that is no range, and a place of a point in a sketch in a plane, are bad files.
    let narrow = content.replacen("\"place\":{", "\"place\":{\"ranges\":[[1.0,1.0],null],", 1);
    let planar = content.replacen(
        "\"position\":",
        "\"place\":{\"face\":0,\"uv\":[0.0,0.0]},\"position\":",
        1,
    );
    for bad in [narrow, planar] {
        assert_ne!(bad, content);
        let mut probe = Ui::new();
        probe.send(RequestBody::Hello {
            version: PROTOCOL_VERSION,
        });
        let error = probe.refused(RequestBody::OpenPart {
            content: bad,
            quality: None,
        });
        let RequestError::BadRequest { detail } = &error else {
            panic!("a bad file, got {error:?}")
        };
        assert!(detail.contains("place"), "{detail}");
    }
    // A flat that goes around by a rotation that does not rotate, one that goes around by two motions, and a sketch in
    // a plane that goes around, are bad files.
    let straight = content.replacen("\"turns\":{\"beside\":", "\"turns\":{\"about\":", 1);
    let twice = content.replacen(
        "\"turns\":",
        "\"turnMotion\":{\"angle\":0.0,\"shift\":[1.0,0.0]},\"turns\":",
        1,
    );
    let around = content.replacen(
        "\"points\":",
        "\"turns\":{\"beside\":{\"angle\":0.0,\"shift\":[1.0,0.0]}},\"points\":",
        1,
    );
    for bad in [straight, twice, around] {
        assert_ne!(bad, content);
        let mut probe = Ui::new();
        probe.send(RequestBody::Hello {
            version: PROTOCOL_VERSION,
        });
        let error = probe.refused(RequestBody::OpenPart {
            content: bad,
            quality: None,
        });
        let RequestError::BadRequest { detail } = &error else {
            panic!("a bad file, got {error:?}")
        };
        assert!(detail.contains("goes around"), "{detail}");
    }
    assert_eq!(
        sketch_again
            .derivations
            .iter()
            .filter(|d| d.kind == DerivationKindSpec::Boundary)
            .count(),
        1
    );
}

#[test]
fn a_ring_around_the_mantle_ends_on_its_point_one_turn_on_and_survives_the_file() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let views = extruded_cylinder(&mut ui);
    let mantle = views[0].faces.iter().find(|f| !f.planar).expect("the mantle").face;
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::SurfaceSketch {
                faces: vec![mantle],
                origin: SurfaceOrigin::Near {
                    face: 0,
                    point: [5.5, 0.0, 4.0],
                },
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = inserted.features[2].name;
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [1.0, 2.0, 0.0],
        }],
    }));
    let point = drawn.points.last().expect("the point").name;
    let (ring, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: SketchRef::Name { name: point },
                end: SketchRef::OnTurn {
                    of: TurnedRef::Name { name: point },
                    turn: 1,
                },
            },
            construction: false,
        }],
    }));
    let copy = ring
        .points
        .iter()
        .find(|p| p.copy.is_some())
        .expect("the point one turn on");
    assert_eq!(copy.copy, Some(TurnCopyView { of: point, turn: 1 }));
    let width = std::f64::consts::TAU * 5.0;
    assert!((copy.position[0] - (1.0 + width)).abs() < 1e-6 && (copy.position[1] - 2.0).abs() < 1e-6);
    assert!(
        ring.entities.iter().all(|e| e.copy.is_none()),
        "the ring is the user's line"
    );
    // The copy one turn back is the point itself.
    let (fixed, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddConstraint {
            constraint: ConstraintSpec::Fix {
                point: SketchRef::OnTurn {
                    of: TurnedRef::Name { name: copy.name },
                    turn: -1,
                },
            },
        }],
    }));
    assert_eq!(fixed.points.len(), ring.points.len());
    // The copy of a point the same batch creates.
    let (created, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [3.0, 4.0, 0.0],
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::Fix {
                    point: SketchRef::OnTurn {
                        of: TurnedRef::Created { op: 0, index: 0 },
                        turn: 1,
                    },
                },
            },
        ],
    }));
    let new = created.created[0][0];
    let copy_of_new = created
        .points
        .iter()
        .find(|p| p.copy == Some(TurnCopyView { of: new, turn: 1 }))
        .expect("the copy of the new point one turn on");
    assert!((copy_of_new.position[0] - (3.0 + width)).abs() < 1e-6 && (copy_of_new.position[1] - 4.0).abs() < 1e-6);
    // The copy of the centre of a circle, named by the circle.
    let (circled, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [6.0, 3.0, 0.0],
            },
            SketchOp::AddShape {
                shape: ShapeSpec::Circle {
                    center: SketchRef::Created { op: 0, index: 0 },
                    on: [7.0, 3.0, 0.0],
                },
                construction: false,
            },
        ],
    }));
    let (center, circle) = (circled.created[0][0], circled.created[1][0]);
    let (centred, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddConstraint {
            constraint: ConstraintSpec::Fix {
                point: SketchRef::OnTurn {
                    of: TurnedRef::PointOf {
                        curve: circle,
                        role: CurvePoint::Center,
                    },
                    turn: -1,
                },
            },
        }],
    }));
    let copy_of_center = centred
        .points
        .iter()
        .find(|p| p.copy == Some(TurnCopyView { of: center, turn: -1 }))
        .expect("the copy of the centre one turn back");
    assert!(
        (copy_of_center.position[0] - (6.0 - width)).abs() < 1e-6,
        "{copy_of_center:?}"
    );
    // An operation refers to what an earlier one creates, also on another turn, never to itself.
    let error = ui.refused(RequestBody::EditSketch {
        ops: vec![SketchOp::AddConstraint {
            constraint: ConstraintSpec::Fix {
                point: SketchRef::OnTurn {
                    of: TurnedRef::Created { op: 0, index: 0 },
                    turn: 1,
                },
            },
        }],
    });
    assert!(matches!(error, RequestError::BadRequest { .. }), "{error:?}");
    let (finished, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert_eq!(finished.features[2].status, FeatureStatus::Ok);
    // The file keeps the copy with its original and its turn and writes it again as it read it.
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains("\"copy\":{"), "the copy in the file");
    let mut fresh = Ui::new();
    fresh.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (reopened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert_eq!(reopened.features[2].status, FeatureStatus::Ok);
    let ReplyBody::PartFile { content: written } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(written, content);
    // A sketch in a plane has no other turn.
    let mut planar = Ui::new();
    block(&mut planar, 10.0);
    let (view, _) = part(planar.send(RequestBody::EndPreview));
    let (opened, _) = sketch(planar.send(RequestBody::OpenSketch {
        feature: view.features[0].name,
        quality: None,
    }));
    let corner = opened.points[1].name;
    let RequestError::Sketch { error } = planar.refused(RequestBody::EditSketch {
        ops: vec![SketchOp::AddConstraint {
            constraint: ConstraintSpec::Fix {
                point: SketchRef::OnTurn {
                    of: TurnedRef::Name { name: corner },
                    turn: 1,
                },
            },
        }],
    }) else {
        panic!("a sketch error")
    };
    assert_eq!(
        (error.code.as_str(), error.objects.as_slice()),
        ("Sketch.NoOtherTurn", [corner].as_slice())
    );
}

/// A session with a cylinder of radius 5 around the origin of Top, 10 high ([`extruded_cylinder`]), and an open 3D
/// sketch after it; returns the edges of the cylinder with their middles, its flat face at the top, and the sketch.
fn spatial_sketch_after_a_cylinder(ui: &mut Ui) -> (Vec<(NameId, [f64; 3])>, NameId, SketchView) {
    let views = extruded_cylinder(ui);
    let mut edges: Vec<(NameId, [f64; 3])> = Vec::new();
    for edge in views[0].faces.iter().flat_map(|face| face.edges.iter()) {
        if edges.iter().all(|(name, _)| *name != edge.edge) {
            edges.push((edge.edge, edge.middle));
        }
    }
    let top = views[0]
        .faces
        .iter()
        .find(|face| face.planar && face.edges.iter().all(|e| (e.middle[2] - 10.0).abs() < 1e-9))
        .expect("the flat face at the top")
        .face;
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::SpatialSketch,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: inserted.features[2].name,
        quality: None,
    }));
    (edges, top, opened)
}

#[test]
fn a_3d_sketch_takes_the_edges_of_the_model_as_they_are_and_keeps_them_through_the_file() {
    let mut ui = Ui::new();
    let (edges, _, _) = spatial_sketch_after_a_cylinder(&mut ui);
    // The circle at the top, closed: a fixed curve, as a 3D sketch has no circle.
    let top = edges
        .iter()
        .find(|(_, m)| (m[2] - 10.0).abs() < 1e-9)
        .expect("the top circle")
        .0;
    let (converted, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::Derive {
                kind: pm_protocol::sketch::DerivationKindSpec::Convert,
                sources: vec![top],
                construction: false,
            },
            SketchOp::AddPoint {
                position: [7.0, 1.0, 13.0],
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::PointOnCurve {
                    point: created(1),
                    curve: SketchRef::Created { op: 0, index: 1 },
                },
            },
        ],
    }));
    let curves: Vec<&EntitySpec<NameId>> = converted
        .entities
        .iter()
        .map(|e| &e.geometry)
        .filter(|g| !matches!(g, EntitySpec::FixedPlane { .. }))
        .collect();
    assert!(
        matches!(curves[..], [EntitySpec::FixedCurve { ends: None }]),
        "{curves:?}"
    );
    let on = converted.created[1][0];
    let at = |view: &SketchView| view.points.iter().find(|p| p.name == on).expect("the point").position;
    let p = at(&converted);
    assert!(
        (pm_numerics::sqrt(p[0] * p[0] + p[1] * p[1]) - 5.0).abs() < 1e-7 && (p[2] - 10.0).abs() < 1e-7,
        "on the circle at the top: {p:?}"
    );
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let (again, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: reopened.features[2].name,
        quality: None,
    }));
    assert!(
        again
            .entities
            .iter()
            .any(|e| matches!(e.geometry, EntitySpec::FixedCurve { ends: None }))
    );
    assert_eq!(at(&again), p, "the point where it was");
}

#[test]
fn a_spline_of_a_3d_sketch_that_ends_on_an_edge_of_the_model_is_made_tangent_to_it_there() {
    use pm_numerics::Vec3;
    use pm_protocol::sketch::SplineEndsSpec;
    let mut ui = Ui::new();
    let (edges, _, _) = spatial_sketch_after_a_cylinder(&mut ui);
    // The circle at the top, which a 3D sketch takes as it is, a fixed curve.
    let top = edges
        .iter()
        .find(|(_, m)| (m[2] - 10.0).abs() < 1e-9)
        .expect("the top circle")
        .0;
    let edge = SketchRef::Name { name: top };
    // A spline whose first point is put on the edge, as a click on the edge leaves it.
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [4.0, 3.2, 10.3],
            },
            SketchOp::AddPoint {
                position: [9.0, 6.0, 13.0],
            },
            SketchOp::AddPoint {
                position: [12.0, 3.0, 16.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::InterpolatingSpline {
                    points: vec![created(0), created(1), created(2)],
                    ends: SplineEndsSpec::Open { start: None, end: None },
                    nodes: None,
                },
                construction: false,
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::PointOnCurve {
                    point: created(0),
                    curve: edge,
                },
            },
        ],
    }));
    let (start, spline) = (drawn.created[0][0], drawn.created[3][0]);
    assert_eq!(drawn.derivations.len(), 1);
    // Tangent to the edge, named as the edge again: the relation of the leg of the start with the fixed curve the
    // sketch has of it, at the point held on it.
    let (related, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddConstraint {
            constraint: ConstraintSpec::Tangent {
                curve_a: SketchRef::Name { name: spline },
                curve_b: edge,
            },
        }],
    }));
    let [relation, handle, leg] = related.created[0][..] else {
        panic!("a relation, a handle and a leg, got {:?}", related.created[0])
    };
    assert_eq!(
        related.derivations.len(),
        1,
        "the reference geometry of the edge is reused"
    );
    let fixed = related
        .entities
        .iter()
        .find(|e| matches!(e.geometry, EntitySpec::FixedCurve { .. }))
        .expect("the edge in the sketch")
        .name;
    let tangency = related
        .constraints
        .iter()
        .find(|c| c.name == relation)
        .expect("the relation");
    assert_eq!(
        tangency.constraint,
        ConstraintSpec::Tangent {
            curve_a: leg,
            curve_b: fixed
        }
    );
    let position = |view: &SketchView, name: NameId| {
        Vec3::from(view.points.iter().find(|p| p.name == name).expect("the point").position)
    };
    // The start lies on the circle of radius 5 at the height 10, and the leg leaves it along the circle: across the
    // radius there, in the plane of the circle. So it does where the start is dragged along the edge.
    let along_the_circle = |view: &SketchView| {
        let (p, h) = (position(view, start), position(view, handle));
        let radial = Vec3::new(p.x, p.y, 0.0);
        assert!(
            (radial.length() - 5.0).abs() < 1e-7 && (p.z - 10.0).abs() < 1e-7,
            "{p:?}"
        );
        let d = (h - p) * (1.0 / (h - p).length());
        assert!(
            d.dot(radial).abs() < 1e-6 && d.z.abs() < 1e-7,
            "{d:?} along the circle at {p:?}"
        );
        p
    };
    let before = along_the_circle(&related);
    ui.send(RequestBody::DragSketch {
        point: start,
        target: [-4.0, 3.0, 10.0],
        sight: None,
    });
    let (dragged, _) = sketch(ui.send(RequestBody::EndDrag { ops: Vec::new() }));
    let after = along_the_circle(&dragged);
    assert!(before.dist(after) > 5.0, "the start went along the edge to {after:?}");
}

/// The first polyline of the entity `name` of the sketch that the reply of `envelope` with the header `header`
/// carries, in the coordinates of the sketch.
fn sketch_polyline(envelope: &[u8], header: &serde_json::Value, name: NameId) -> Vec<pm_numerics::Vec3> {
    let wanted = serde_json::to_value(name).expect("a name");
    let entity = header["result"]["body"]["sketch"]["entities"]
        .as_array()
        .expect("the entities of a sketch")
        .iter()
        .find(|entity| entity["name"] == wanted)
        .expect("the entity");
    f32s(envelope, &entity["polylines"][0])
        .as_chunks::<3>()
        .0
        .iter()
        .map(|&[x, y, z]| pm_numerics::Vec3::new(f64::from(x), f64::from(y), f64::from(z)))
        .collect()
}

/// Where `at` lies along the polyline `line`: its distance from the nearest segment, the length of the polyline up to
/// its foot there, the whole length, and the unit direction of that segment.
fn along_polyline(line: &[pm_numerics::Vec3], at: pm_numerics::Vec3) -> (f64, f64, f64, pm_numerics::Vec3) {
    let mut nearest = (f64::INFINITY, 0.0, pm_numerics::Vec3::X);
    let mut run = 0.0;
    for pair in line.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let length = a.dist(b);
        if length > 0.0 {
            let direction = (b - a) * (1.0 / length);
            let along = (at - a).dot(direction).clamp(0.0, length);
            let gap = at.dist(a + direction * along);
            if gap < nearest.0 {
                nearest = (gap, run + along, direction);
            }
        }
        run += length;
    }
    (nearest.0, nearest.1, run, nearest.2)
}

/// How far a point may lie off the polyline a sketch shows of a curve it lies on, in mm: the polyline is drawn in
/// single precision with the sag of its chords.
const ON_POLYLINE: f64 = 0.05;

#[test]
fn a_spline_of_a_3d_sketch_is_tangent_to_the_nurbs_edges_it_ends_on_as_long_as_it_is_held_on_them() {
    use pm_numerics::Vec3;
    // 3D Sketch 1 of the part: a spline whose ends are held on two edges that are NURBS curves, tangent to each.
    let content =
        include_str!("../../../parts/bugs/a-spline-of-a-3d-sketch-tangent-to-the-nurbs-edges-it-ends-on.part.json");
    let mut ui = Ui::new();
    let (opened, _) = part(ui.send(RequestBody::OpenPart {
        content: content.to_string(),
        quality: None,
    }));
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let feature = opened.features.last().expect("the 3D sketch").name;
    let (reply, header, envelope) = ui.send_raw(RequestBody::OpenSketch { feature, quality: None });
    let ReplyResult::Ok { body } = reply.result else {
        panic!("the sketch opens")
    };
    let (view, _) = sketch(body);
    let position = |name: NameId| Vec3::from(view.points.iter().find(|p| p.name == name).expect("a point").position);
    let geometry = |name: NameId| {
        &view
            .entities
            .iter()
            .find(|e| e.name == name)
            .expect("an entity")
            .geometry
    };
    let fit = view
        .entities
        .iter()
        .find_map(|e| match &e.geometry {
            EntitySpec::InterpolatingSpline { points, .. } => Some(points.clone()),
            _ => None,
        })
        .expect("the spline");
    // Each tangency relates the leg of an end of the spline, a line from the end to its handle, to the fixed curve
    // of an edge. The leg runs along the edge where the end lies on it.
    let mut tangencies = Vec::new();
    for c in &view.constraints {
        let ConstraintSpec::Tangent { curve_a, curve_b } = c.constraint else {
            continue;
        };
        let (leg, edge) = match geometry(curve_a) {
            EntitySpec::Line { .. } => (curve_a, curve_b),
            _ => (curve_b, curve_a),
        };
        let EntitySpec::Line { start, end } = *geometry(leg) else {
            panic!("a leg is a line")
        };
        assert!(matches!(geometry(edge), EntitySpec::FixedCurve { ends: Some(_) }));
        let (on, handle) = if fit.contains(&start) {
            (start, end)
        } else {
            (end, start)
        };
        assert!(fit.contains(&on), "the leg starts at an end of the spline");
        let leaving = position(handle) - position(on);
        let leaving = leaving * (1.0 / leaving.length());
        let (gap, _, _, direction) = along_polyline(&sketch_polyline(&envelope, &header, edge), position(on));
        assert!(gap < ON_POLYLINE, "the end lies {gap} off the edge");
        // The chord of the polyline there turns from the tangent by half the angle it spans, a few hundredths.
        assert!(
            leaving.cross(direction).length() < 0.05,
            "{leaving:?} along {direction:?}"
        );
        tangencies.push((c.name, on, edge));
    }
    assert_eq!(tangencies.len(), 2, "one tangency per end");
    // Without the constraint that holds an end on its edge, the tangency there has no point left and goes with it;
    // the other one stays.
    let (gone, on, edge) = tangencies[0];
    let hold = view
        .constraints
        .iter()
        .find(|c| c.constraint == ConstraintSpec::PointOnCurve { point: on, curve: edge })
        .expect("the end is held on the edge")
        .name;
    let (released, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::RemoveConstraint {
            constraint: SketchRef::Name { name: hold },
        }],
    }));
    let left = |name: NameId| released.constraints.iter().any(|c| c.name == name);
    assert!(!left(hold) && !left(gone) && left(tangencies[1].0));
    assert_eq!(released.constraints.len(), view.constraints.len() - 2);
}

#[test]
fn a_point_of_a_3d_sketch_sits_in_the_middle_of_a_nurbs_edge_where_the_edge_halves_its_length() {
    use pm_numerics::Vec3;
    // 3D Sketch 2 of the part: a line whose start is in the middle of an edge that is a NURBS curve.
    let content = include_str!("../../../parts/bugs/a-line-of-a-3d-sketch-from-the-middle-of-a-nurbs-edge.part.json");
    let mut ui = Ui::new();
    let (opened, _) = part(ui.send(RequestBody::OpenPart {
        content: content.to_string(),
        quality: None,
    }));
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let feature = opened.features.last().expect("the 3D sketch").name;
    let (reply, header, envelope) = ui.send_raw(RequestBody::OpenSketch { feature, quality: None });
    let ReplyResult::Ok { body } = reply.result else {
        panic!("the sketch opens")
    };
    let (view, _) = sketch(body);
    let position = |view: &SketchView, name: NameId| {
        Vec3::from(view.points.iter().find(|p| p.name == name).expect("a point").position)
    };
    let (middle, point, curve) = view
        .constraints
        .iter()
        .find_map(|c| match c.constraint {
            ConstraintSpec::Midpoint { point, curve } => Some((c.name, point, curve)),
            _ => None,
        })
        .expect("the midpoint");
    let edge = sketch_polyline(&envelope, &header, curve);
    let halves = |at: Vec3| {
        let (gap, before, whole, _) = along_polyline(&edge, at);
        assert!(gap < ON_POLYLINE, "the point lies {gap} off the edge");
        (before, whole - before)
    };
    let (before, after) = halves(position(&view, point));
    assert!(before > 40.0, "an edge of some length: {before}");
    assert!(
        (before - after).abs() < ON_POLYLINE,
        "{before} before and {after} after the middle"
    );
    // Without the constraint the point follows the pointer along the edge, where it is still held on it; put in the
    // middle of the edge again, named as the edge of the model, it comes back to where it was.
    let source = view
        .entities
        .iter()
        .find(|e| e.name == curve)
        .and_then(|e| e.derivation)
        .and_then(|d| view.derivations.iter().find(|derivation| derivation.name == d))
        .expect("the derivation of the edge")
        .sources[0];
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::RemoveConstraint {
            constraint: SketchRef::Name { name: middle },
        }],
    }));
    let quarter = edge[edge.len() / 4];
    ui.send(RequestBody::DragSketch {
        point,
        target: quarter.into(),
        sight: None,
    });
    let (moved, _) = sketch(ui.send(RequestBody::EndDrag { ops: Vec::new() }));
    let (before_moved, after_moved) = halves(position(&moved, point));
    assert!(after_moved - before_moved > 20.0, "the point went along the edge");
    let (again, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddConstraint {
            constraint: ConstraintSpec::Midpoint {
                point: SketchRef::Name { name: point },
                curve: SketchRef::Name { name: source },
            },
        }],
    }));
    assert_eq!(
        again.derivations.len(),
        view.derivations.len(),
        "the edge is in the sketch already"
    );
    assert!(position(&again, point).dist(position(&view, point)) < 1e-6);
}

#[test]
fn a_3d_sketch_offers_the_centres_of_circles_and_the_middles_of_edges_and_takes_them_where_it_offered_them() {
    use pm_numerics::Vec3;
    let mut ui = Ui::new();
    let (edges, ..) = spatial_sketch_after_a_cylinder(&mut ui);
    let top = edges
        .iter()
        .find(|(_, m)| (m[2] - 10.0).abs() < 1e-9)
        .expect("the top circle")
        .0;
    // A closed circle of the model has a centre and no middle, and none of the points of a plane, as quadrants.
    let of_top = |points: &[SnapPointView]| -> Vec<SnapPointView> {
        let on_top = |p: &&SnapPointView| match p.kind {
            SnapKindView::Center { curve } | SnapKindView::Midpoint { curve } | SnapKindView::ArcMiddle { curve } => {
                curve == top
            }
            ref other => panic!("a point of a plane: {other:?}"),
        };
        points.iter().filter(on_top).copied().collect()
    };
    let offered = of_top(&snap_points_of(&mut ui, Some([1.0, 2.0, 3.0])));
    let [center] = offered[..] else {
        panic!("one centre: {offered:?}")
    };
    assert_eq!(center.kind, SnapKindView::Center { curve: top });
    assert!(Vec3::from(center.position).dist(Vec3::Z * 10.0) < 1e-9, "{center:?}");
    assert_eq!(center.seen, center.position);
    // A line from the centre as an operation names it begins where it was offered.
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [3.0, 4.0, 20.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: SketchRef::PointOf {
                        curve: top,
                        role: CurvePoint::Center,
                    },
                    end: created(0),
                },
                construction: false,
            },
        ],
    }));
    let start = drawn
        .entities
        .iter()
        .find_map(|e| match e.geometry {
            EntitySpec::Line { start, .. } => Some(start),
            _ => None,
        })
        .expect("the line");
    let start = drawn.points.iter().find(|p| p.name == start).expect("its start");
    assert!(Vec3::from(start.position).dist(Vec3::Z * 10.0) < 1e-9, "{start:?}");
    assert!(
        start.derivation.is_some(),
        "the centre of the edge, not a point beside it"
    );

    // An edge on a NURBS curve has the middle the constraint puts a point on.
    let content = include_str!("../../../parts/bugs/a-line-of-a-3d-sketch-from-the-middle-of-a-nurbs-edge.part.json");
    let (opened, _) = part(ui.send(RequestBody::OpenPart {
        content: content.to_string(),
        quality: None,
    }));
    let feature = opened.features.last().expect("the 3D sketch").name;
    let (view, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let middle = view
        .constraints
        .iter()
        .find_map(|c| match c.constraint {
            ConstraintSpec::Midpoint { point, .. } => view.points.iter().find(|p| p.name == point),
            _ => None,
        })
        .expect("the point in the middle");
    let points = snap_points_of(&mut ui, None);
    assert!(
        points.iter().any(|p| matches!(p.kind, SnapKindView::Midpoint { .. })
            && Vec3::from(p.position).dist(Vec3::from(middle.position)) < 1e-6),
        "{points:?}"
    );
}

#[test]
fn a_part_file_that_names_the_curve_of_a_midpoint_as_its_line_opens_with_the_midpoint() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = inserted.features[0].name;
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [2.0, 1.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [8.0, 5.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: created(0),
                    end: created(1),
                },
                construction: false,
            },
            SketchOp::AddPoint {
                position: [4.0, 4.0, 0.0],
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::Midpoint {
                    point: created(3),
                    curve: created(2),
                },
            },
        ],
    }));
    assert_eq!(drawn.constraints.len(), 1);
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    // As a kernel wrote the constraint while the middle was that of a line only.
    let mut file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    let stored = file["features"][0]["content"]["sketch"]["constraints"][0]["condition"]
        .as_object_mut()
        .expect("the constraint of the sketch");
    assert_eq!(stored["type"], "midpoint");
    let curve = stored.remove("curve").expect("the curve of the midpoint");
    stored.insert("line".to_string(), curve);
    let (reopened, _) = part(ui.send(RequestBody::OpenPart {
        content: file.to_string(),
        quality: None,
    }));
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let (again, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: reopened.features[0].name,
        quality: None,
    }));
    let [held] = &again.constraints[..] else {
        panic!("one constraint, got {:?}", again.constraints)
    };
    let ConstraintSpec::Midpoint { point, curve } = held.constraint else {
        panic!("a midpoint, got {:?}", held.constraint)
    };
    let line = again.entities.iter().find(|e| e.name == curve).expect("the curve");
    let EntitySpec::Line { start, end } = line.geometry else {
        panic!("a line, got {:?}", line.geometry)
    };
    let position = |name: NameId| again.points.iter().find(|p| p.name == name).expect("a point").position;
    let (at, a, b) = (position(point), position(start), position(end));
    for k in 0..2 {
        assert!(
            (at[k] - (a[k] + b[k]) / 2.0).abs() < 1e-9,
            "{at:?} between {a:?} and {b:?}"
        );
    }
}

#[test]
fn a_3d_sketch_refuses_the_derivations_that_project_into_a_plane() {
    let mut ui = Ui::new();
    let (edges, _, _) = spatial_sketch_after_a_cylinder(&mut ui);
    let refused = ui.refused(RequestBody::EditSketch {
        ops: vec![SketchOp::Derive {
            kind: pm_protocol::sketch::DerivationKindSpec::Intersection,
            sources: vec![edges[0].0],
            construction: false,
        }],
    });
    assert!(
        matches!(refused, RequestError::Sketch { ref error } if error.code == "Sketch.PlanarOnly"),
        "{refused:?}"
    );
}

#[test]
fn a_3d_sketch_puts_points_and_lines_on_the_planes_of_its_frame_and_of_the_model() {
    let mut ui = Ui::new();
    let (_, top_face, opened) = spatial_sketch_after_a_cylinder(&mut ui);
    // The planes of its frame are the base planes, named in the view.
    let base_of = |base: BasePlane| {
        opened
            .entities
            .iter()
            .find(|e| matches!(e.geometry, EntitySpec::FixedPlane { base: Some(b), .. } if b == base))
            .expect("a plane of the frame")
            .name
    };
    let top = base_of(BasePlane::Top);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [3.0, 4.0, 5.0],
            },
            SketchOp::AddPoint {
                position: [1.0, 1.0, 1.0],
            },
            SketchOp::AddPoint {
                position: [2.0, 5.0, 7.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: created(1),
                    end: created(2),
                },
                construction: false,
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::PointOnPlane {
                    point: created(0),
                    plane: SketchRef::Name { name: top },
                },
            },
            // The flat face at the top of the cylinder, z = 10, taken in as a plane by an implicit derivation.
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::LineOnPlane {
                    line: created(3),
                    plane: SketchRef::Name { name: top_face },
                },
            },
        ],
    }));
    assert!(
        matches!(drawn.derivations[..], [ref d] if d.kind == pm_protocol::sketch::DerivationKindSpec::Plane),
        "{:?}",
        drawn.derivations
    );
    let height =
        |view: &SketchView, point: NameId| view.points.iter().find(|p| p.name == point).expect("a point").position[2];
    let (on_top, ends) = (drawn.created[0][0], [drawn.created[1][0], drawn.created[2][0]]);
    assert!(height(&drawn, on_top).abs() < 1e-9, "on z = 0");
    assert!(
        ends.iter().all(|&e| (height(&drawn, e) - 10.0).abs() < 1e-9),
        "on the face at z = 10"
    );
    // Both relations, the plane taken in and the planes of the frame go through the file.
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let (again, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: reopened.features[2].name,
        quality: None,
    }));
    let planes = again
        .entities
        .iter()
        .filter(|e| matches!(e.geometry, EntitySpec::FixedPlane { .. }))
        .count();
    assert_eq!(planes, 4, "three of the frame and the face");
    let mut heights: Vec<f64> = again.points.iter().map(|p| p.position[2]).collect();
    heights.sort_by(f64::total_cmp);
    assert!(
        (heights[0]).abs() < 1e-9 && heights.iter().filter(|&&z| (z - 10.0).abs() < 1e-9).count() == 2,
        "{heights:?}"
    );
}

#[test]
fn a_point_on_a_plane_is_refused_in_a_planar_sketch() {
    let mut ui = Ui::new();
    let (_, top_face, _) = spatial_sketch_after_a_cylinder(&mut ui);
    ui.send(RequestBody::FinishSketch { quality: None });
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base {
                    plane: BasePlane::Front,
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    sketch(ui.send(RequestBody::OpenSketch {
        feature: inserted.features[3].name,
        quality: None,
    }));
    let refused = ui.refused(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [1.0, 1.0, 0.0],
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::PointOnPlane {
                    point: created(0),
                    plane: SketchRef::Name { name: top_face },
                },
            },
        ],
    });
    assert!(
        matches!(refused, RequestError::Sketch { ref error } if error.code == "Sketch.SpatialOnly"),
        "{refused:?}"
    );
}

#[test]
fn a_point_on_a_construction_plane_follows_the_plane_when_it_moves() {
    let mut ui = Ui::new();
    let offset = |distance: f64| FeatureSpec::Plane {
        definition: PlaneDefinition::Offset {
            base: PlaneChoice::Base {
                plane: BasePlane::Right,
            },
            distance,
            reverse: false,
        },
        flip: false,
    };
    let (with_plane, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: offset(5.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let plane = with_plane.features[0].name;
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::SpatialSketch,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let spatial = inserted.features[1].name;
    sketch(ui.send(RequestBody::OpenSketch {
        feature: spatial,
        quality: None,
    }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [1.0, 2.0, 3.0],
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::PointOnPlane {
                    point: created(0),
                    plane: SketchRef::Name { name: plane },
                },
            },
        ],
    }));
    let point = drawn.created[0][0];
    let x = |view: &SketchView| {
        view.points
            .iter()
            .find(|p| p.name == point)
            .expect("the point")
            .position[0]
    };
    assert!((x(&drawn) - 5.0).abs() < 1e-9, "on x = 5: {}", x(&drawn));
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let (moved, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: plane,
            spec: offset(8.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert!(moved.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let (again, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: spatial,
        quality: None,
    }));
    assert!(
        (x(&again) - 8.0).abs() < 1e-9,
        "on the moved plane, x = 8: {}",
        x(&again)
    );
}

#[test]
fn a_constraint_along_z_is_refused_in_a_planar_sketch() {
    let mut ui = Ui::new();
    let (_, drawn) = rectangle_on_top(&mut ui);
    sketch(ui.send(RequestBody::OpenSketch {
        feature: drawn.feature,
        quality: None,
    }));
    let refused = ui.refused(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [1.0, 1.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [2.0, 3.0, 0.0],
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::DepthPoints {
                    a: created(0),
                    b: created(1),
                },
            },
        ],
    });
    let RequestError::Sketch { error } = refused else {
        panic!("a sketch error, not {refused:?}");
    };
    assert_eq!(error.code, "Sketch.SpatialOnly", "{error:?}");
}

#[test]
fn round_all_four_line_arc_corners_with_constrained_midpoints_in_either_order() {
    use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    const RADIUS: f64 = 2.0;
    let content = include_str!("../../../parts/bugs/round-four-corners-of-a-profile-between-two-arcs.part.json");
    for reverse in [false, true] {
        let mut ui = Ui::new();
        let (part_view, _) = part(ui.send(RequestBody::OpenPart {
            content: content.to_string(),
            quality: None,
        }));
        let feature = part_view.features[0].name;
        let (opened, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
        let mut corners: Vec<_> = opened
            .entities
            .iter()
            .filter_map(|entity| match entity.geometry {
                EntitySpec::Line { start, end } => Some([start, end]),
                _ => None,
            })
            .flatten()
            .collect();
        assert_eq!(corners.len(), 4);
        assert_eq!(opened.points.iter().filter(|p| p.corner_partner.is_some()).count(), 2);
        assert_eq!(opened.regions.len(), 1);
        if reverse {
            corners.reverse();
        }
        for (i, &name) in corners.iter().enumerate() {
            let ops = || {
                vec![SketchOp::Fillet {
                    corner: SketchRef::Name { name },
                    radius: RADIUS,
                }]
            };
            let (preview, _) = sketch(ui.send(RequestBody::PreviewSketch { ops: ops() }));
            let (result, _) = sketch(ui.send(RequestBody::EditSketch { ops: ops() }));
            assert_eq!(result.entities.len(), opened.entities.len() + i + 1);
            assert_eq!(preview.entities.len(), result.entities.len());
            assert_eq!(result.regions.len(), 1);
            for before in &opened.points {
                let Some(after) = result.points.iter().find(|p| p.name == before.name) else {
                    assert!(before.corner_partner.is_some_and(|id| corners[..=i].contains(&id)));
                    continue;
                };
                assert!(Vec3::from(before.position).coincides(Vec3::from(after.position), LINEAR_RESOLUTION));
            }
        }
        part(ui.send(RequestBody::FinishSketch { quality: None }));
        let (reopened, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
        assert_eq!(reopened.entities.len(), opened.entities.len() + corners.len());
        assert_eq!(reopened.regions.len(), 1);
    }
}

#[test]
fn a_corner_of_a_profile_is_rounded_and_stays_one_region() {
    let mut ui = Ui::new();
    block(&mut ui, 10.0);
    let (view, _) = part(ui.send(RequestBody::EndPreview));
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: view.features[0].name,
        quality: None,
    }));
    // A corner of the rectangle, not the origin.
    let corner = opened.points[2].name;
    let (rounded, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::Fillet {
            corner: SketchRef::Name { name: corner },
            radius: 2.0,
        }],
    }));
    assert_eq!(rounded.created[0].len(), FILLET_CREATES);
    assert_eq!(rounded.entities.len(), opened.entities.len() + 1);
    assert_eq!(rounded.regions.len(), opened.regions.len());
    assert!(
        rounded.points.iter().any(|p| p.name == corner),
        "the corner stays as the virtual sharp"
    );
}

#[test]
fn an_extrusion_removes_material_from_the_bodies_of_its_scope() {
    let mut ui = Ui::new();
    let (region, _, views) = block(&mut ui, 10.0);
    let body = views[0].bodies[0].name;
    let remove = |scope: Vec<NameId>| FeatureSpec::Extrude {
        profile: vec![region],
        extent: ExtrudeExtent::Symmetric { length: 4.0 },
        flip: false,
        second_draft: None,
        direction: None,
        draft: None,
        start: ExtrudeStart::Sketch,
        result: ProfileResult::Solid {
            operation: ToolOperation::Remove { scope },
        },
    };
    let (empty, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: remove(Vec::new()),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &empty.features[2].status else {
        panic!("an empty scope fails: {:?}", empty.features[2].status);
    };
    assert_eq!(error.code, "Parameter.EmptyScope");
    let (cut, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: remove(vec![body]),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(cut.features[2].status, FeatureStatus::Ok);
    let bodies = &views[0].bodies;
    assert_eq!(bodies.len(), 1, "the block, cut at z = 2");
    assert_eq!(bodies[0].name, body, "it keeps its name");
    assert_eq!(bodies[0].faces.len(), 6);
}

#[test]
fn an_extrusion_through_all_fails_with_its_codes_builds_through_the_block_and_survives_the_file() {
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let through = |flip: bool| FeatureSpec::Extrude {
        profile: vec![region],
        extent: ExtrudeExtent::OneSide {
            end: EndCondition::ThroughAll,
        },
        flip,
        second_draft: None,
        direction: None,
        draft: None,
        start: ExtrudeStart::Sketch,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
    };
    let failed = |ui: &mut Ui, spec: FeatureSpec, at: usize| {
        let (preview, _, parameters) = previewed(ui.send(RequestBody::Preview {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let [
            ParameterView {
                parameter: FeatureParameter::Extent,
                geometry: ParameterGeometryView::Direction { frame },
            },
        ] = parameters.as_slice()
        else {
            panic!("an end through all shows the direction without a draggable length: {parameters:?}");
        };
        let FeatureSpec::Extrude { flip, .. } = preview.features[at].spec else {
            panic!("an Extrude")
        };
        assert_eq!(frame.x, [0.0, 0.0, if flip { -1.0 } else { 1.0 }]);
        match &preview.features[at].status {
            FeatureStatus::Failed { error } => error.clone(),
            other => panic!("the extrusion fails: {other:?}"),
        }
    };
    assert_eq!(failed(&mut ui, through(false), 1).code, "Parameter.NoBodyToGoThrough");

    let (extruded, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(extruded.features[1].status, FeatureStatus::Ok);
    let behind = failed(&mut ui, through(true), 2);
    assert_eq!(behind.code, "Parameter.BodiesBehindSketch");
    assert_eq!(behind.numbers.len(), 1, "the distance of the far side of the block");

    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: through(false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[2].status, FeatureStatus::Ok);
    assert_eq!(
        built.features[2].spec,
        through(false),
        "the end is through all, no length"
    );
    assert_eq!(views[0].bodies.len(), 2);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (opened, views) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[2].status, FeatureStatus::Ok);
    assert!(matches!(
        opened.features[2].spec,
        FeatureSpec::Extrude {
            extent: ExtrudeExtent::OneSide {
                end: EndCondition::ThroughAll
            },
            ..
        }
    ));
    assert_eq!(views[0].bodies.len(), 2);
}

#[test]
fn extrusions_up_to_next_a_face_and_a_body_fail_with_their_codes_build_and_survive_the_file() {
    // The 20 × 10 rectangle on Top. Up to next it reaches no body before the block exists.
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let up_to = |end: EndCondition| FeatureSpec::Extrude {
        profile: vec![region],
        extent: ExtrudeExtent::OneSide { end },
        flip: false,
        second_draft: None,
        direction: None,
        draft: None,
        start: ExtrudeStart::Sketch,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
    };
    let failed = |ui: &mut Ui, spec: FeatureSpec, at: usize| {
        let (preview, _, parameters) = previewed(ui.send(RequestBody::Preview {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let [
            ParameterView {
                parameter: FeatureParameter::Extent,
                geometry: ParameterGeometryView::Direction { frame },
            },
        ] = parameters.as_slice()
        else {
            panic!("an end up to an object shows the direction without a draggable length: {parameters:?}");
        };
        let FeatureSpec::Extrude { flip, .. } = preview.features[at].spec else {
            panic!("an Extrude")
        };
        assert_eq!(frame.x, [0.0, 0.0, if flip { -1.0 } else { 1.0 }]);
        match &preview.features[at].status {
            FeatureStatus::Failed { error } => error.clone(),
            other => panic!("the extrusion fails: {other:?}"),
        }
    };
    let lone = failed(&mut ui, up_to(EndCondition::UpToNext { offset: 0.0 }), 1);
    assert_eq!(lone.code, "Parameter.EndNotReached");
    assert_eq!(lone.objects, vec![region], "the regions of the profile");

    // The block 10 high over the rectangle. From the sketch, which lies on its bottom, up to next goes through it to
    // its top, up to the block too; Top as the end lies in the plane of the sketch, Front along the direction.
    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[1].status, FeatureStatus::Ok);
    let block = views[0].bodies[0].name;
    let base = |plane| EndCondition::UpToFace {
        face: PlaneChoice::Base { plane },
        offset: 0.0,
    };
    let not_ahead = failed(&mut ui, up_to(base(BasePlane::Top)), 2);
    assert_eq!(not_ahead.code, "Parameter.EndPlaneNotAhead");
    assert_eq!(not_ahead.numbers.len(), 1, "the least distance to the plane");
    let along = failed(&mut ui, up_to(base(BasePlane::Front)), 2);
    assert_eq!(along.code, "Parameter.EndPlaneAlongDirection");

    let ends = [
        EndCondition::UpToNext { offset: 0.0 },
        EndCondition::UpToBody {
            body: block,
            offset: 0.0,
        },
    ];
    for end in ends {
        let (built, views) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec: up_to(end),
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let at = built.features.len() - 1;
        assert_eq!(built.features[at].status, FeatureStatus::Ok, "{end:?}");
        assert_eq!(built.features[at].spec, up_to(end), "the end as it was given");
        assert_eq!(views[0].bodies.len(), at, "{end:?}: one body more");
    }

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (opened, views) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert!(matches!(
        opened.features[2].spec,
        FeatureSpec::Extrude {
            extent: ExtrudeExtent::OneSide {
                end: EndCondition::UpToNext { .. }
            },
            ..
        }
    ));
    assert!(matches!(
        opened.features[3].spec,
        FeatureSpec::Extrude {
            extent: ExtrudeExtent::OneSide {
                end: EndCondition::UpToBody { .. }
            },
            ..
        }
    ));
    assert_eq!(views[0].bodies.len(), 3);
}

#[test]
fn the_offset_of_an_end_and_the_direction_of_an_extrusion_survive_the_file() {
    // The block 10 high; the rectangle extruded up to its top 3 before it, along the z axis: a body 7 high. The file
    // holds the offset and the direction, and a file without them (an end at its object, along the normal) reads as
    // one with an offset of 0 and no direction.
    let mut ui = Ui::new();
    let (region, _, views) = block(&mut ui, 10.0);
    let top = views[0]
        .faces
        .iter()
        .map(|f| f.face)
        .find(|&f| ui.text(f).starts_with("Extrude 1 · End("))
        .expect("the top of the block");
    let spec = |offset: f64, direction: Option<AxisChoice>| FeatureSpec::Extrude {
        profile: vec![region],
        extent: ExtrudeExtent::OneSide {
            end: EndCondition::UpToFace {
                face: PlaneChoice::On { reference: top },
                offset,
            },
        },
        flip: false,
        second_draft: None,
        direction,
        draft: None,
        start: ExtrudeStart::Sketch,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
    };
    let moved = spec(3.0, Some(AxisChoice::Base { axis: BaseAxis::Z }));
    let (built, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: moved.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[2].status, FeatureStatus::Ok);
    assert_eq!(built.features[2].spec, moved);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    let feature = &file["features"][2]["spec"];
    assert_eq!(feature["extent"]["end"]["offset"], serde_json::json!(3.0));
    assert_eq!(feature["direction"], serde_json::json!({ "type": "base", "axis": "Z" }));
    // A new session numbers the names anew: the offset and the direction are compared.
    let read = |spec: &FeatureSpec| match spec {
        FeatureSpec::Extrude {
            extent: ExtrudeExtent::OneSide {
                end: EndCondition::UpToFace { offset, .. },
            },
            direction,
            ..
        } => (*offset, *direction),
        other => panic!("an extrusion up to a face, not {other:?}"),
    };
    let (opened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[2].status, FeatureStatus::Ok);
    assert_eq!(read(&opened.features[2].spec), read(&moved));
}

#[test]
fn an_extrusion_up_to_a_face_survives_the_file() {
    // The block 10 high; a sketch on Top extruded up to the top face of the block: a second body of the same height.
    let mut ui = Ui::new();
    let (region, extrusion, views) = block(&mut ui, 10.0);
    let top = views[0]
        .faces
        .iter()
        .map(|f| f.face)
        .find(|&f| ui.text(f).starts_with("Extrude 1 · End("))
        .expect("the top of the block");
    let spec = FeatureSpec::Extrude {
        profile: vec![region],
        extent: ExtrudeExtent::OneSide {
            end: EndCondition::UpToFace {
                face: PlaneChoice::On { reference: top },
                offset: 0.0,
            },
        },
        flip: false,
        second_draft: None,
        direction: None,
        draft: None,
        start: ExtrudeStart::Sketch,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
    };
    let (built, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_ne!(built.features[2].name, extrusion);
    assert_eq!(built.features[2].status, FeatureStatus::Ok);
    assert_eq!(built.features[2].spec, spec);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (opened, views) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[2].status, FeatureStatus::Ok);
    assert!(matches!(
        opened.features[2].spec,
        FeatureSpec::Extrude {
            extent: ExtrudeExtent::OneSide {
                end: EndCondition::UpToFace {
                    face: PlaneChoice::On { .. },
                    ..
                }
            },
            ..
        }
    ));
    assert_eq!(views[0].bodies.len(), 2);
}

#[test]
fn drafts_of_two_sides_survive_the_file_and_a_second_draft_without_two_sides_is_refused() {
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let draft = Draft {
        angle: 0.1,
        outward: true,
    };
    let inward = Draft {
        angle: 0.05,
        outward: false,
    };
    let spec = |extent: ExtrudeExtent, second_draft: Option<Draft>| FeatureSpec::Extrude {
        profile: vec![region],
        extent,
        flip: false,
        start: ExtrudeStart::Sketch,
        draft: Some(draft),
        second_draft,
        direction: None,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
    };
    let two = ExtrudeExtent::TwoSides {
        first: EndCondition::Blind { length: 3.0 },
        second: EndCondition::Blind { length: 2.0 },
    };
    let drafted = spec(two, Some(inward));
    let (built, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: drafted.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[1].status, FeatureStatus::Ok);
    assert_eq!(built.features[1].spec, drafted);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    assert_eq!(
        file["features"][1]["spec"]["draft"],
        serde_json::json!({ "angle": 0.1, "outward": true })
    );
    assert_eq!(
        file["features"][1]["spec"]["secondDraft"],
        serde_json::json!({ "angle": 0.05, "outward": false })
    );
    let (opened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[1].status, FeatureStatus::Ok);
    assert!(matches!(
        opened.features[1].spec,
        FeatureSpec::Extrude {
            draft: Some(d),
            second_draft: Some(s),
            direction: None,
            ..
        } if d == draft && s == inward
    ));

    let one = ExtrudeExtent::OneSide {
        end: EndCondition::Blind { length: 3.0 },
    };
    let refused = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec(one, Some(inward)),
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
}

#[test]
fn a_thin_extrusion_survives_the_file_and_a_solid_writes_no_wall() {
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let with = |result: ProfileResult| FeatureSpec::Extrude {
        profile: vec![region],
        extent: ExtrudeExtent::OneSide {
            end: EndCondition::Blind { length: 3.0 },
        },
        flip: false,
        start: ExtrudeStart::Sketch,
        draft: None,
        second_draft: None,
        direction: None,
        result,
    };
    let wall = ThinWallSpec::TwoSides { front: 1.0, back: 0.5 };
    let thin = with(ProfileResult::Thin {
        operation: ToolOperation::NewBody,
        wall,
    });
    let (built, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: thin.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[1].status, FeatureStatus::Ok);
    assert_eq!(built.features[1].spec, thin);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    assert_eq!(
        file["features"][1]["spec"]["result"]["wall"],
        serde_json::json!({ "type": "twoSides", "front": 1.0, "back": 0.5 })
    );
    let (opened, _) = part(Ui::new().send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert_eq!(opened.features[1].status, FeatureStatus::Ok);
    assert!(matches!(
        opened.features[1].spec,
        FeatureSpec::Extrude {
            result: ProfileResult::Thin {
                operation: ToolOperation::NewBody,
                wall: w,
            },
            ..
        } if w == wall
    ));

    // A wall with a surface as its operation is no feature.
    let mut malformed = file.clone();
    malformed["features"][1]["spec"]["result"]["operation"] = serde_json::json!({ "type": "surface" });
    let refused = Ui::new().refused(RequestBody::OpenPart {
        content: malformed.to_string(),
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");

    // A wall thicker than half the rectangle on its inside fails and names the curve.
    let (failed, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: built.features[1].name,
            spec: with(ProfileResult::Thin {
                operation: ToolOperation::NewBody,
                wall: ThinWallSpec::Back { thickness: 6.0 },
            }),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[1].status else {
        panic!("the wall is too thick")
    };
    assert_eq!(error.code, "Sketch.WallTooThick");
    assert_eq!(error.objects.len(), 1);

    // A solid writes no wall, as files written before features could build walls.
    let (replaced, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: built.features[1].name,
            spec: with(ProfileResult::Solid {
                operation: ToolOperation::NewBody,
            }),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(replaced.features[1].status, FeatureStatus::Ok);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    assert_eq!(file["features"][1]["spec"]["result"]["type"], "solid", "{content}");
}

#[test]
fn an_extrusion_from_a_start_offset_survives_the_file_with_the_start_at_the_sketch_as_well() {
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let from = |start: ExtrudeStart| FeatureSpec::Extrude {
        profile: vec![region],
        extent: ExtrudeExtent::OneSide {
            end: EndCondition::Blind { length: 3.0 },
        },
        flip: false,
        second_draft: None,
        direction: None,
        draft: None,
        start,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
    };
    let offset = from(ExtrudeStart::Offset { distance: -2.0 });
    let (built, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: offset.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[1].status, FeatureStatus::Ok);
    assert_eq!(built.features[1].spec, offset);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    assert_eq!(
        file["features"][1]["spec"]["start"],
        serde_json::json!({ "type": "offset", "distance": -2.0 })
    );
    let (opened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[1].status, FeatureStatus::Ok);
    assert!(matches!(
        opened.features[1].spec,
        FeatureSpec::Extrude {
            start: ExtrudeStart::Offset { distance },
            ..
        } if distance == -2.0
    ));

    // From the sketch the file says so.
    let (replaced, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: built.features[1].name,
            spec: from(ExtrudeStart::Sketch),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(replaced.features[1].status, FeatureStatus::Ok);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    assert_eq!(
        file["features"][1]["spec"]["start"],
        serde_json::json!({ "type": "sketch" })
    );
}

#[test]
fn a_boolean_feature_unites_bodies_and_survives_the_file() {
    // The block of length 10, and the same region extruded by 5 as a second body inside it: the union of both is the
    // block again, one body.
    let mut ui = Ui::new();
    let (region, _, _) = block(&mut ui, 10.0);
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 5.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let bodies: Vec<NameId> = views[0].bodies.iter().map(|b| b.name).collect();
    assert_eq!(bodies.len(), 2);
    let (united, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Boolean {
                operation: BooleanOperation::Unite { bodies },
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(united.features.len(), 4);
    assert_eq!(united.features[3].status, FeatureStatus::Ok);
    assert!(matches!(
        united.features[3].spec,
        FeatureSpec::Boolean {
            operation: BooleanOperation::Unite { ref bodies }
        } if bodies.len() == 2
    ));
    assert_eq!(views[0].bodies.len(), 1);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (opened, views) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features.len(), 4);
    assert_eq!(opened.features[3].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies.len(), 1);
}

#[test]
fn a_mirror_feature_mirrors_a_body_unites_it_and_survives_the_file() {
    // The block 20 × 10 × 10 in the corner of the axes, mirrored in Right (x = 0): a second body, then, united, one
    // block twice as long.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let body = views[0].bodies[0].name;
    let mirror = |merge: bool| FeatureSpec::Mirror {
        plane: PlaneChoice::Base {
            plane: BasePlane::Right,
        },
        seed: bodies_seed(vec![body], merge),
        propagate: false,
    };
    let (mirrored, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: mirror(false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(mirrored.features.len(), 3);
    assert_eq!(mirrored.features[2].status, FeatureStatus::Ok);
    assert_eq!(
        mirrored.features[2].spec,
        mirror(false),
        "the parameters come back as they were set"
    );
    assert_eq!(views[0].bodies.len(), 2);
    assert_eq!(views[0].bodies[0].name, body, "the body stays the first");
    assert_eq!(views[0].bodies[1].faces.len(), 6);
    assert_eq!(views[0].faces.len(), 6, "only the faces of the image are new");

    let feature = mirrored.features[2].name;
    let (united, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature,
            spec: mirror(true),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(united.features[2].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies.len(), 1);
    assert_eq!(views[0].bodies[0].name, body, "the body keeps its name");
    assert_eq!(views[0].bodies[0].faces.len(), 6, "one block");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (opened, views) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features.len(), 3);
    assert_eq!(opened.features[2].status, FeatureStatus::Ok);
    assert!(matches!(
        opened.features[2].spec,
        FeatureSpec::Mirror {
            plane: PlaneChoice::Base {
                plane: BasePlane::Right
            },
            seed: Seed::Bodies { ref bodies, operation: ToolOperation::Add { ref scope } },
            ..
        } if bodies.len() == 1 && scope == bodies
    ));
    assert_eq!(views[0].bodies.len(), 1);
    assert_eq!(views[0].bodies[0].faces.len(), 6);
}

#[test]
fn linear_and_circular_patterns_copy_a_body_skip_instances_and_survive_the_file() {
    // The block 20 × 10 × 10: a grid of 3 × 2 along X and Y without the instance (2, 2), then four copies about Z.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let body = views[0].bodies[0].name;
    let along = |axis: BaseAxis, spacing: f64, count: u32| LinearDirection {
        direction: AxisChoice::Base { axis },
        flip: false,
        spacing,
        count,
        up_to: None,
        increment: 0.0,
        vary_sketch: false,
    };
    let linear = FeatureSpec::LinearPattern {
        seed: bodies_seed(vec![body], false),
        first: along(BaseAxis::X, 30.0, 3),
        second: Some(along(BaseAxis::Y, 20.0, 2)),
        seed_only: false,
        skip: vec![InstanceIndex { first: 2, second: 2 }],
        propagate: false,
        vary: Vary::default(),
    };
    // The preview marks every instance but the seed, the skipped one included, for the user to pick.
    let ReplyBody::Previewed { instances, .. } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: linear.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }) else {
        panic!("a preview")
    };
    let indices: Vec<(u32, u32)> = instances.iter().map(|m| (m.index.first, m.index.second)).collect();
    assert_eq!(indices, vec![(1, 2), (2, 1), (2, 2), (3, 1), (3, 2)]);
    let [x, y, z] = instances[2].position;
    let [x0, y0, z0] = instances[0].position;
    assert!(
        (x - x0 - 30.0).abs() < 1e-9 && y == y0 && z == z0,
        "(2, 2) lies 30 along X from (1, 2)"
    );
    let (patterned, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: linear.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(patterned.features[2].status, FeatureStatus::Ok);
    assert_eq!(
        patterned.features[2].spec, linear,
        "the parameters come back as they were set"
    );
    assert_eq!(ui.text(patterned.features[2].name), "LinearPattern 1");
    assert_eq!(views[0].bodies.len(), 5, "six instances less the one skipped");
    assert_eq!(views[0].bodies[0].name, body, "the body stays the first");

    let circular = FeatureSpec::CircularPattern {
        seed: bodies_seed(vec![body], false),
        axis: AxisChoice::Base { axis: BaseAxis::Z },
        flip: false,
        first: CircularDirection {
            spacing: AngularSpacing::Equal {
                total: std::f64::consts::TAU,
            },
            count: 4,
            increment: 0.0,
        },
        second: None,
        skip: Vec::new(),
        propagate: false,
        vary: Vary::default(),
    };
    let (patterned, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: circular.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(patterned.features[3].status, FeatureStatus::Ok);
    assert_eq!(ui.text(patterned.features[3].name), "CircularPattern 1");
    assert_eq!(views[0].bodies.len(), 8);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut opened_ui = Ui::new();
    let (opened, views) = part(opened_ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features.len(), 4);
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let FeatureSpec::LinearPattern {
        ref skip, ref second, ..
    } = opened.features[2].spec
    else {
        panic!("a linear pattern, got {:?}", opened.features[2].spec);
    };
    assert_eq!(skip, &vec![InstanceIndex { first: 2, second: 2 }]);
    assert_eq!(*second, Some(along(BaseAxis::Y, 20.0, 2)));
    assert!(matches!(
        opened.features[3].spec,
        FeatureSpec::CircularPattern {
            axis: AxisChoice::Base { axis: BaseAxis::Z },
            second: None,
            ..
        }
    ));
    assert_eq!(views[0].bodies.len(), 8);
}

#[test]
fn a_geometry_pattern_of_features_copies_the_tools_and_survives_the_file() {
    // The block 20 × 10 × 10 from the extrusion, its tool copied 30 along X by Geometry pattern.
    let mut ui = Ui::new();
    let (_, extrusion, _) = block(&mut ui, 10.0);
    let linear = FeatureSpec::LinearPattern {
        seed: Seed::Features {
            features: vec![extrusion],
            geometry: true,
        },
        first: LinearDirection {
            direction: AxisChoice::Base { axis: BaseAxis::X },
            flip: false,
            spacing: 30.0,
            count: 2,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
        skip: Vec::new(),
        propagate: false,
        vary: Vary::default(),
    };
    let (patterned, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: linear.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(patterned.features[2].status, FeatureStatus::Ok);
    assert_eq!(
        patterned.features[2].spec, linear,
        "the seed comes back with Geometry pattern"
    );
    assert_eq!(
        views[0].bodies.len(),
        2,
        "the copy of the tool, a body of its own as the extrusion"
    );
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    // A Geometry pattern whose features are not chosen yet fails and is still the user's: the file opens with it.
    let mut file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    let entries = file["features"].as_array_mut().expect("the features of the file");
    let pattern = entries
        .iter_mut()
        .find(|entry| entry["spec"]["seed"]["geometry"] == serde_json::Value::Bool(true))
        .expect("the pattern writes its Geometry pattern");
    pattern["spec"]["seed"]["features"] = serde_json::Value::Array(Vec::new());
    let (unchosen, _) = part(Ui::new().send(RequestBody::OpenPart {
        content: file.to_string(),
        quality: None,
    }));
    assert!(matches!(
        &unchosen.features[2].spec,
        FeatureSpec::LinearPattern { seed: Seed::Features { features, geometry: true }, .. } if features.is_empty()
    ));
    assert_ne!(unchosen.features[2].status, FeatureStatus::Ok);
    let mut opened_ui = Ui::new();
    let (opened, views) = part(opened_ui.send(RequestBody::OpenPart { content, quality: None }));
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert!(matches!(
        &opened.features[2].spec,
        FeatureSpec::LinearPattern { seed: Seed::Features { features, geometry: true }, .. }
            if features == &vec![opened.features[1].name]
    ));
    assert_eq!(views[0].bodies.len(), 2);
}

#[test]
fn a_mirror_and_a_pattern_of_features_regenerate_the_extrusion_again_and_survive_the_file() {
    // The block 20 × 10 × 10 from the extrusion, mirrored in Right and then copied 30 along X, as features.
    let mut ui = Ui::new();
    let (_, extrusion, _) = block(&mut ui, 10.0);
    let features = Seed::Features {
        features: vec![extrusion],
        geometry: false,
    };
    let mirror = FeatureSpec::Mirror {
        plane: PlaneChoice::Base {
            plane: BasePlane::Right,
        },
        seed: features.clone(),
        propagate: false,
    };
    let (mirrored, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: mirror.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(mirrored.features[2].status, FeatureStatus::Ok);
    assert_eq!(
        mirrored.features[2].spec, mirror,
        "the parameters come back as they were set"
    );
    assert_eq!(
        views[0].bodies.len(),
        2,
        "the extrusion again in the mirror image, a body of its own"
    );
    // Every face names its feature: the new faces of the view, those of the image, the mirror.
    assert!(!views[0].faces.is_empty());
    assert!(
        views[0]
            .faces
            .iter()
            .all(|f| f.feature == Some(mirrored.features[2].name))
    );
    let linear = FeatureSpec::LinearPattern {
        seed: features,
        first: LinearDirection {
            direction: AxisChoice::Base { axis: BaseAxis::X },
            flip: false,
            spacing: 30.0,
            count: 2,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
        skip: Vec::new(),
        propagate: true,
        vary: Vary {
            variations: vec![Variation {
                feature: extrusion,
                number: VariedNumber::Parameter {
                    parameter: FeatureParameter::Extent,
                },
                first: 2.0,
                second: 0.0,
            }],
            modified: vec![ModifiedInstance {
                index: InstanceIndex { first: 2, second: 1 },
                first: Some(25.0),
                second: None,
                values: vec![ParameterValue {
                    feature: extrusion,
                    number: VariedNumber::Parameter {
                        parameter: FeatureParameter::Extent,
                    },
                    value: 7.0,
                }],
            }],
        },
    };
    // The preview names the numbers of the seed feature to vary: the length of the extrusion.
    let ReplyBody::Previewed { seed_parameters, .. } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: linear.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }) else {
        panic!("a preview")
    };
    assert_eq!(
        seed_parameters[..1],
        [SeedParameterView {
            feature: extrusion,
            number: VariedNumber::Parameter {
                parameter: FeatureParameter::Extent,
            },
            value: 10.0,
            kind: NumberKindView::Length,
        }]
    );
    let (patterned, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: linear,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(patterned.features[3].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies.len(), 3);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut opened_ui = Ui::new();
    let (opened, views) = part(opened_ui.send(RequestBody::OpenPart { content, quality: None }));
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert!(matches!(
        &opened.features[3].spec,
        FeatureSpec::LinearPattern { seed: Seed::Features { features, geometry: false }, propagate: true, vary, .. }
            if features == &vec![opened.features[1].name]
                && vary.variations.len() == 1
                && vary.modified[0].values[0].value == 7.0
                && vary.modified[0].first == Some(25.0)
    ));
    assert_eq!(views[0].bodies.len(), 3);
}

#[test]
fn a_pattern_of_a_construction_plane_makes_planes_that_survive_the_file() {
    let mut ui = Ui::new();
    block(&mut ui, 10.0);
    let (with_plane, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Plane {
                definition: PlaneDefinition::Offset {
                    base: PlaneChoice::Base {
                        plane: BasePlane::Right,
                    },
                    distance: 5.0,
                    reverse: false,
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let plane = with_plane.features[2].name;
    let linear = FeatureSpec::LinearPattern {
        seed: Seed::Planes { planes: vec![plane] },
        first: LinearDirection {
            direction: AxisChoice::Base { axis: BaseAxis::X },
            flip: false,
            spacing: 10.0,
            count: 3,
            up_to: None,
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
        skip: Vec::new(),
        propagate: false,
        vary: Vary::default(),
    };
    let (patterned, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: linear.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(patterned.features[3].status, FeatureStatus::Ok);
    assert_eq!(patterned.features[3].spec, linear);
    assert_eq!(views[0].planes.len(), 3, "the plane and its two copies");
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut opened_ui = Ui::new();
    let (opened, views) = part(opened_ui.send(RequestBody::OpenPart { content, quality: None }));
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert!(
        matches!(&opened.features[3].spec, FeatureSpec::LinearPattern { seed: Seed::Planes { planes }, .. } if planes.len() == 1)
    );
    assert_eq!(views[0].planes.len(), 3);
}

#[test]
fn a_linear_pattern_up_to_a_plane_spreads_its_count_and_survives_the_file() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let body = views[0].bodies[0].name;
    let (with_plane, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Plane {
                definition: PlaneDefinition::Offset {
                    base: PlaneChoice::Base {
                        plane: BasePlane::Right,
                    },
                    distance: 100.0,
                    reverse: false,
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let plane = with_plane.features[2].name;
    let linear = FeatureSpec::LinearPattern {
        seed: bodies_seed(vec![body], false),
        first: LinearDirection {
            direction: AxisChoice::Base { axis: BaseAxis::X },
            flip: false,
            spacing: 1.0,
            count: 4,
            up_to: Some(UpTo {
                reference: plane,
                offset: 5.0,
                reverse_offset: false,
                given: UpToGiven::Count,
                from: None,
            }),
            increment: 0.0,
            vary_sketch: false,
        },
        second: None,
        seed_only: false,
        skip: Vec::new(),
        propagate: false,
        vary: Vary::default(),
    };
    let (patterned, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: linear.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(patterned.features[3].status, FeatureStatus::Ok);
    assert_eq!(patterned.features[3].spec, linear);
    assert_eq!(views[0].bodies.len(), 4);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut opened_ui = Ui::new();
    let (opened, views) = part(opened_ui.send(RequestBody::OpenPart { content, quality: None }));
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert!(matches!(
        &opened.features[3].spec,
        FeatureSpec::LinearPattern { first: LinearDirection { up_to: Some(UpTo { given: UpToGiven::Count, offset, .. }), .. }, .. }
            if *offset == 5.0
    ));
    assert_eq!(views[0].bodies.len(), 4);
}

#[test]
fn a_pattern_along_a_dimension_with_vary_sketch_survives_the_file() {
    // The rectangle with its width as a dimension, extruded.
    let mut ui = Ui::new();
    let (region, drawn) = rectangle_on_top(&mut ui);
    let corner = |x: f64| {
        drawn
            .points
            .iter()
            .find(|p| p.position == [x, 0.0, 0.0] && p.name != drawn.origin)
            .expect("a corner")
            .name
    };
    sketch(ui.send(RequestBody::OpenSketch {
        feature: drawn.feature,
        quality: None,
    }));
    sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddConstraint {
            constraint: ConstraintSpec::HorizontalDistance {
                a: SketchRef::Name { name: corner(0.0) },
                b: SketchRef::Name { name: corner(20.0) },
                value: 20.0,
            },
        }],
    }));
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let (extruded, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let extrusion = extruded.features[1].name;
    let direction = |direction: AxisChoice, vary_sketch: bool| LinearDirection {
        direction,
        flip: false,
        spacing: 30.0,
        count: 2,
        up_to: None,
        increment: 0.0,
        vary_sketch,
    };
    let linear = |first: LinearDirection| FeatureSpec::LinearPattern {
        seed: Seed::Features {
            features: vec![extrusion],
            geometry: false,
        },
        first,
        second: None,
        seed_only: false,
        skip: Vec::new(),
        propagate: false,
        vary: Vary::default(),
    };
    // The preview of a pattern of the extrusion names the dimensions of its sketch.
    let ReplyBody::Previewed { seed_parameters, .. } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: linear(direction(AxisChoice::Base { axis: BaseAxis::X }, false)),
            expressions: Vec::new(),
        },
        quality: None,
    }) else {
        panic!("a preview")
    };
    let dimension = seed_parameters
        .iter()
        .find_map(|p| match p.number {
            VariedNumber::Dimension { dimension } => Some(dimension),
            VariedNumber::Parameter { .. } => None,
        })
        .expect("a dimension of the rectangle");
    let spec = linear(direction(AxisChoice::Dimension { dimension }, true));
    let (patterned, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(patterned.features[2].status, FeatureStatus::Ok);
    assert_eq!(patterned.features[2].spec, spec);
    assert_eq!(views[0].bodies.len(), 2);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut opened_ui = Ui::new();
    let (opened, _) = part(opened_ui.send(RequestBody::OpenPart { content, quality: None }));
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert!(matches!(
        &opened.features[2].spec,
        FeatureSpec::LinearPattern {
            first: LinearDirection {
                direction: AxisChoice::Dimension { .. },
                vary_sketch: true,
                ..
            },
            ..
        }
    ));
}

#[test]
fn a_pattern_unites_coinciding_instances_and_reports_a_plane_without_a_line_as_a_code() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let body = views[0].bodies[0].name;
    let face = views[0].bodies[0].faces[0];
    let circular = |axis: AxisChoice, count: u32, second: Option<CircularSecond>| FeatureSpec::CircularPattern {
        seed: bodies_seed(vec![body], false),
        axis,
        flip: false,
        first: CircularDirection {
            spacing: AngularSpacing::Instance {
                angle: std::f64::consts::FRAC_PI_2,
            },
            count,
            increment: 0.0,
        },
        second,
        skip: Vec::new(),
        propagate: false,
        vary: Vary::default(),
    };
    let failure = |ui: &mut Ui, spec: FeatureSpec| {
        let (preview, _, _) = previewed(ui.send(RequestBody::Preview {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let FeatureStatus::Failed { error } = &preview.features[2].status else {
            panic!("fails: {:?}", preview.features[2].status);
        };
        error.clone()
    };
    // A fifth quarter turn lies on the seed: united with it, the pattern makes four bodies and fails not.
    let (preview, views, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: circular(AxisChoice::Base { axis: BaseAxis::Z }, 5, None),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(preview.features[2].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies.len(), 4);
    let error = failure(&mut ui, circular(AxisChoice::On { reference: face }, 2, None));
    assert_eq!(error.code, "Parameter.NoAxisLine");
    assert_eq!(error.objects, vec![face]);
}

#[test]
fn faces_and_bodies_are_deleted_by_features_that_survive_the_file() {
    // The block 20 × 10 × 10 without one of its faces is a sheet of five; deleted as a body, nothing remains.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let (body, face) = (views[0].bodies[0].name, views[0].bodies[0].faces[0]);
    assert!(views[0].bodies[0].solid);
    let delete_face = FeatureSpec::DeleteFace {
        faces: vec![face],
        option: DeleteFaceOption::Delete,
    };
    let (opened, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: delete_face.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(opened.features[2].status, FeatureStatus::Ok);
    assert_eq!(opened.features[2].spec, delete_face);
    assert_eq!(ui.text(opened.features[2].name), "DeleteFace 1");
    assert_eq!(views[0].bodies.len(), 1);
    assert_eq!(views[0].bodies[0].name, body, "the body stays the body it was");
    assert!(!views[0].bodies[0].solid, "a sheet");
    assert_eq!(views[0].bodies[0].faces.len(), 5);

    let delete_body = FeatureSpec::DeleteBody { bodies: vec![body] };
    let (deleted, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: delete_body.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(deleted.features[3].status, FeatureStatus::Ok);
    assert_eq!(deleted.features[3].spec, delete_body);
    assert_eq!(ui.text(deleted.features[3].name), "DeleteBody 1");
    assert!(views[0].bodies.is_empty());

    // Neither is a feature without what it deletes.
    for spec in [
        FeatureSpec::DeleteFace {
            faces: vec![],
            option: DeleteFaceOption::Patch,
        },
        FeatureSpec::DeleteBody { bodies: vec![] },
    ] {
        let refused = ui.refused(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        });
        assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    }

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (reopened, views) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features.len(), 4);
    assert_eq!(
        reopened.features[2].spec, delete_face,
        "the same names in the same session"
    );
    assert_eq!(reopened.features[3].spec, delete_body);
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert!(views[0].bodies.is_empty());
}

#[test]
fn a_patch_that_does_not_close_names_its_face_and_the_option_survives_the_file() {
    // The block 20 × 10 × 10: its sides are parallel in pairs, so without a face nothing closes the hole. The feature
    // fails with the face, and saved and opened again it is the same feature; a file that deletes names no option.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let face = views[0].bodies[0].faces[0];
    let patch = FeatureSpec::DeleteFace {
        faces: vec![face],
        option: DeleteFaceOption::Patch,
    };
    let (patched, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: patch.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &patched.features[2].status else {
        panic!("nothing closes: {:?}", patched.features[2].status);
    };
    assert_eq!(error.code, "Operation.Patch.DoesNotClose");
    assert_eq!(error.objects, vec![face]);
    assert!(views[0].bodies[0].solid, "the solid before the feature stays");
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"deleteFace""#) && content.contains(r#""option":"patch""#));
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features[2].spec, patch);

    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let delete = FeatureSpec::DeleteFace {
        faces: vec![views[0].bodies[0].faces[0]],
        option: DeleteFaceOption::Delete,
    };
    part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: delete,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"deleteFace""#) && content.contains(r#""option":"delete""#));
}

#[test]
fn a_sheet_is_trimmed_at_a_plane_by_a_feature_that_survives_the_file() {
    // The block 20 × 10 × 10 without a face is a sheet; a plane 5 beyond Right cuts it across.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let (body, face) = (views[0].bodies[0].name, views[0].bodies[0].faces[0]);
    part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::DeleteFace {
                faces: vec![face],
                option: DeleteFaceOption::Delete,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let (with_plane, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Plane {
                definition: PlaneDefinition::Offset {
                    base: PlaneChoice::Base {
                        plane: BasePlane::Right,
                    },
                    distance: 5.0,
                    reverse: false,
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let plane = with_plane.features[3].name;
    let trim = |targets: Vec<NameId>, keep: TrimKeep| FeatureSpec::TrimSurface {
        targets,
        tool: TrimTool::Plane {
            plane: PlaneChoice::On { reference: plane },
        },
        keep,
    };
    let spec = trim(vec![body], TrimKeep::Front);
    let (trimmed, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(trimmed.features[4].status, FeatureStatus::Ok);
    assert_eq!(trimmed.features[4].spec, spec);
    assert_eq!(ui.text(trimmed.features[4].name), "TrimSurface 1");
    assert_eq!(
        views[0].bodies.len(),
        1,
        "the sheet in the plane is no body of the part"
    );
    assert_eq!(views[0].bodies[0].name, body, "the body stays the body it was");
    assert!(!views[0].bodies[0].solid);

    // A sheet is not its own tool, and the feature names it.
    let (beside, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::TrimSurface {
                targets: vec![body],
                tool: TrimTool::Bodies { bodies: vec![body] },
                keep: TrimKeep::Behind,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &beside.features[5].status else {
        panic!("a sheet is not its own tool: {:?}", beside.features[5].status);
    };
    assert_eq!(error.code, "Parameter.BodyInBothRoles");
    assert_eq!(error.objects, vec![body]);

    // Without a sheet or without a tool it is no feature.
    for spec in [
        trim(Vec::new(), TrimKeep::Front),
        FeatureSpec::TrimSurface {
            targets: vec![body],
            tool: TrimTool::Bodies { bodies: Vec::new() },
            keep: TrimKeep::Front,
        },
    ] {
        let refused = ui.refused(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        });
        assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    }

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"trimSurface""#) && content.contains(r#""keep":"front""#));
    let (reopened, views) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features.len(), 5);
    assert_eq!(reopened.features[4].spec, spec, "the same names in the same session");
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert!(!views[0].bodies[0].solid);
}

#[test]
fn the_regions_of_an_enclose_come_with_the_preview_and_the_picked_ones_survive_the_file() {
    // Six sheets around a box and one across it, every region a solid.
    let mut ui = Ui::new();
    let content = include_str!("../../../parts/enclose/a-sheet-divides-the-box-in-two.part.json").to_owned();
    let (opened, views) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(views[0].bodies.len(), 2);
    let enclose = opened.features.last().expect("the enclose").clone();
    let FeatureSpec::Enclose { sheets, solids, .. } = enclose.spec else {
        panic!("an enclose: {:?}", enclose.spec);
    };
    assert_eq!((sheets.len(), solids.len()), (7, 0));
    let replaced = |picks: Vec<NameId>| FeatureEdit::Replace {
        feature: enclose.name,
        spec: FeatureSpec::Enclose {
            sheets: sheets.clone(),
            solids: Vec::new(),
            picks,
            meaning: PiecePick::Keep,
        },
        expressions: Vec::new(),
    };
    let regions = |ui: &mut Ui, picks: Vec<NameId>| {
        let reply = ui.send(RequestBody::Preview {
            edit: replaced(picks),
            quality: None,
        });
        let ReplyBody::Previewed { pieces, .. } = reply else {
            panic!("a preview: {reply:?}");
        };
        pieces
    };
    // With none kept the feature fails, and the regions are there to pick from.
    let found = regions(&mut ui, Vec::new());
    assert_eq!(found.len(), 2);
    assert!(found.iter().all(|region| region.sheet.is_none() && !region.picked));
    let kept = found
        .iter()
        .find(|region| region.position[0] > 1.0)
        .expect("a region beyond the divider");
    let picked: Vec<TrimPieceView> = regions(&mut ui, vec![kept.piece]);
    let of_picked: Vec<NameId> = picked
        .iter()
        .filter(|region| region.picked)
        .map(|region| region.piece)
        .collect();
    assert_eq!(of_picked, [kept.piece]);
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: replaced(vec![kept.piece]),
        quality: None,
    }));
    assert_eq!(views[0].bodies.len(), 1);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (again, views) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(again.features.last().expect("the enclose").status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies.len(), 1);
}

#[test]
fn the_pieces_of_a_mutual_trim_come_with_the_preview_and_the_picked_ones_survive_the_file() {
    // Two walls 10 high that cross in the z axis, along x from −15 to 10 and along y from −10 to 20, not joined and with
    // nothing picked.
    let mut ui = Ui::new();
    let content = include_str!("../../../parts/mutual-trim/two-walls-that-stay-apart.part.json").to_owned();
    let (opened, views) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(views[0].bodies.len(), 2);
    let trim = opened.features.last().expect("the mutual trim").clone();
    let FeatureSpec::MutualTrim { sheets, .. } = trim.spec else {
        panic!("a mutual trim: {:?}", trim.spec);
    };
    let spec = |picks: Vec<NameId>, meaning: PiecePick| FeatureSpec::MutualTrim {
        sheets: sheets.clone(),
        solid: None,
        picks,
        meaning,
        join: true,
    };
    let replaced = |spec: FeatureSpec| FeatureEdit::Replace {
        feature: trim.name,
        spec,
        expressions: Vec::new(),
    };
    let previewed_pieces = |ui: &mut Ui, spec: FeatureSpec| {
        let reply = ui.send(RequestBody::Preview {
            edit: replaced(spec),
            quality: None,
        });
        let ReplyBody::Previewed { pieces, part, .. } = reply else {
            panic!("a preview: {reply:?}");
        };
        let status = part.features.last().expect("the mutual trim").status.clone();
        (pieces, status)
    };
    // All four pieces cannot be joined; the preview shows them all the same.
    let (pieces, status) = previewed_pieces(&mut ui, spec(Vec::new(), PiecePick::Drop));
    assert_eq!(pieces.len(), 4);
    assert!(
        pieces
            .iter()
            .all(|piece| !piece.picked && piece.sheet.is_some_and(|sheet| sheets.contains(&sheet)))
    );
    let FeatureStatus::Failed { error } = status else {
        panic!("four pieces meet in one edge: {status:?}");
    };
    assert_eq!(
        (error.code.as_str(), error.objects.len()),
        ("Parameter.PiecesCrowded", 2)
    );
    // The short arms, along x > 0 and y < 0, go.
    let short = |piece: &TrimPieceView| piece.position[0] > 1e-6 || piece.position[1] < -1e-6;
    let picks: Vec<NameId> = pieces.iter().filter(|p| short(p)).map(|p| p.piece).collect();
    let dropped = spec(picks.clone(), PiecePick::Drop);
    let (again, status) = previewed_pieces(&mut ui, dropped.clone());
    assert_eq!(status, FeatureStatus::Ok);
    assert!(again.iter().all(|piece| piece.picked == picks.contains(&piece.piece)));
    let (trimmed, views) = part(ui.send(RequestBody::Edit {
        edit: replaced(dropped.clone()),
        quality: None,
    }));
    let last = trimmed.features.last().expect("the mutual trim");
    assert_eq!((&last.status, &last.spec), (&FeatureStatus::Ok, &dropped));
    assert_eq!(ui.text(last.name), "MutualTrim 1");
    assert_eq!((views[0].bodies.len(), views[0].bodies[0].faces.len()), (1, 2));
    // The other pieces kept are the same.
    let others = pieces.iter().filter(|p| !short(p)).map(|p| p.piece).collect();
    let (_, status) = previewed_pieces(&mut ui, spec(others, PiecePick::Keep));
    assert_eq!(status, FeatureStatus::Ok);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"mutualTrim""#) && content.contains(r#""meaning":"drop""#));
    let (reopened, views) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    let last = reopened.features.last().expect("the mutual trim");
    assert_eq!(
        (&last.status, &last.spec),
        (&FeatureStatus::Ok, &dropped),
        "the same names"
    );
    assert_eq!(views[0].bodies.len(), 1);
    // A piece of no sheet is refused only as an unknown name.
    let refused = ui.refused(RequestBody::Edit {
        edit: replaced(spec(vec![NameId(u32::MAX)], PiecePick::Drop)),
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
}

#[test]
fn a_solid_is_cut_at_a_plane_by_a_feature_that_survives_the_file() {
    // The block 20 × 10 × 10 over x from 0 to 20; a plane 5 beyond Right cuts it across.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let body = views[0].bodies[0].name;
    let (with_plane, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Plane {
                definition: PlaneDefinition::Offset {
                    base: PlaneChoice::Base {
                        plane: BasePlane::Right,
                    },
                    distance: 5.0,
                    reverse: false,
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let plane = with_plane.features[2].name;
    let cut = |targets: Vec<NameId>, keep: TrimKeep| FeatureSpec::CutWithSurface {
        targets,
        tool: TrimTool::Plane {
            plane: PlaneChoice::On { reference: plane },
        },
        keep,
    };
    let spec = cut(vec![body], TrimKeep::Front);
    let (done, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(done.features[3].status, FeatureStatus::Ok);
    assert_eq!(done.features[3].spec, spec);
    assert_eq!(ui.text(done.features[3].name), "CutWithSurface 1");
    assert_eq!(
        views[0].bodies.len(),
        1,
        "the sheet in the plane is no body of the part"
    );
    assert_eq!(views[0].bodies[0].name, body, "the body stays the body it was");
    assert!(views[0].bodies[0].solid);
    assert_eq!(
        views[0].bodies[0].faces.len(),
        6,
        "five pieces of the faces of the block and the one in the plane"
    );

    // A solid is not its own tool, and the feature names it.
    let (both, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::CutWithSurface {
                targets: vec![body],
                tool: TrimTool::Bodies { bodies: vec![body] },
                keep: TrimKeep::Behind,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &both.features[4].status else {
        panic!("a solid is not its own tool: {:?}", both.features[4].status);
    };
    assert_eq!(error.code, "Parameter.BodyInBothRoles");
    assert_eq!(error.objects, vec![body]);

    // Without a solid or without a tool it is no feature.
    for spec in [
        cut(Vec::new(), TrimKeep::Front),
        FeatureSpec::CutWithSurface {
            targets: vec![body],
            tool: TrimTool::Bodies { bodies: Vec::new() },
            keep: TrimKeep::Front,
        },
    ] {
        let refused = ui.refused(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        });
        assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    }

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"cutWithSurface""#) && content.contains(r#""keep":"front""#));
    let (reopened, views) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features.len(), 4);
    assert_eq!(reopened.features[3].spec, spec, "the same names in the same session");
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert!(views[0].bodies[0].solid);
}

/// The edges of the faces of a view, each with how many faces have it: one for a boundary edge of a sheet.
fn edges_of(view: &ModelView) -> Vec<(NameId, usize)> {
    let mut edges: Vec<(NameId, usize)> = Vec::new();
    for edge in view.faces.iter().flat_map(|face| face.edges.iter().map(|e| e.edge)) {
        match edges.iter_mut().find(|(name, _)| *name == edge) {
            Some((_, faces)) => *faces += 1,
            None => edges.push((edge, 1)),
        }
    }
    edges
}

#[test]
fn a_boundary_edge_is_moved_by_a_feature_that_survives_the_file() {
    // The contour of the 20 × 10 rectangle as a sheet of four sides, 10 high.
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: surface(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let edges = edges_of(&views[0]);
    let top = edges
        .iter()
        .find(|(edge, faces)| *faces == 1 && ui.text(*edge).contains("EndEdge("))
        .expect("an edge of the upper rim")
        .0;
    let between = edges
        .iter()
        .find(|(_, faces)| *faces == 2)
        .expect("an edge between two sides")
        .0;
    let extend = |edges: Vec<NameId>, distance: f64| FeatureSpec::ExtendSurface {
        edges,
        shape: ExtendShape::SameSurface,
        end: ExtendEnd::Distance { distance },
    };
    let spec = extend(vec![top], 5.0);
    let (extended, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(extended.features[2].status, FeatureStatus::Ok);
    assert_eq!(extended.features[2].spec, spec);
    assert_eq!(ui.text(extended.features[2].name), "ExtendSurface 1");
    assert_eq!(views[0].bodies.len(), 1);
    assert_eq!(views[0].bodies[0].faces.len(), 4, "the side grows, no face is new");
    assert!(
        edges_of(&views[0]).iter().any(|(edge, _)| *edge == top),
        "the moved edge is the edge it was"
    );

    // What it cannot do, it says: no distance, and an edge between two faces.
    for (spec, code, objects) in [
        (extend(vec![top], 0.0), "Parameter.LengthNotPositive", Vec::new()),
        (
            extend(vec![between], 5.0),
            "Operation.Extend.NotBoundary",
            vec![between],
        ),
    ] {
        let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let FeatureStatus::Failed { error } = &failed.features[3].status else {
            panic!("{code}: {:?}", failed.features[3].status);
        };
        assert_eq!(error.code, code);
        assert_eq!(error.objects, objects);
    }
    let refused = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: extend(Vec::new(), 5.0),
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"extendSurface""#) && content.contains(r#""distance":5.0"#));
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features.len(), 3);
    assert_eq!(reopened.features[2].spec, spec, "the same names in the same session");
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));

    // The moved edge gets a linear face beside it, which survives the file with its shape.
    let linear = FeatureSpec::ExtendSurface {
        edges: vec![top],
        shape: ExtendShape::Linear,
        end: ExtendEnd::Distance { distance: 3.0 },
    };
    let (beside, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: linear.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(beside.features[3].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies[0].faces.len(), 5, "a face beside the edge");
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""shape":"linear""#));
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features[3].spec, linear);
}

#[test]
fn a_planar_surface_is_bounded_by_edges_or_a_region_and_survives_the_file() {
    // The contour of the 20 × 10 rectangle as a sheet of four sides, 10 high: an open box.
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: surface(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let rim: Vec<NameId> = edges_of(&views[0])
        .iter()
        .filter(|(edge, faces)| *faces == 1 && ui.text(*edge).contains("EndEdge("))
        .map(|(edge, _)| *edge)
        .collect();
    assert_eq!(rim.len(), 4);
    let planar = |boundary: Vec<NameId>| FeatureSpec::PlanarSurface { boundary };

    // The four edges of the upper rim bound a lid: a body of its own with one face.
    let spec = planar(rim.clone());
    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[2].status, FeatureStatus::Ok);
    assert_eq!(built.features[2].spec, spec);
    assert_eq!(ui.text(built.features[2].name), "PlanarSurface 1");
    assert_eq!(views[0].bodies.len(), 2, "the walls stay as they are");
    let lid = &views[0].bodies[1];
    assert!(!lid.solid);
    assert_eq!(lid.faces.len(), 1);

    // The region of the sketch bounds a face as well; three edges of the rim do not, and the failure names one.
    let (previewed_part, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: planar(vec![region]),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(previewed_part.features[3].status, FeatureStatus::Ok);
    let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: planar(rim[..3].to_vec()),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[3].status else {
        panic!("{:?}", failed.features[3].status);
    };
    // The two edges with a loose end, how far these lie apart (the missing side is as long) and where the first is.
    assert_eq!(error.code, "Operation.Planar.NotClosed.Apart");
    assert_eq!(error.objects.len(), 2);
    assert!(error.objects.iter().all(|edge| rim[..3].contains(edge)));
    assert_eq!(error.numbers.len(), 1);
    assert!(error.position.is_some());
    let refused = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: planar(Vec::new()),
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"planarSurface""#));
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features.len(), 3);
    assert_eq!(reopened.features[2].spec, spec, "the same names in the same session");
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
}

#[test]
fn a_sketch_reports_the_pieces_of_its_curves_and_a_fill_takes_them_through_the_file() {
    // The sides of the square from (0, 0) to (20, 10) on Top, each running on by 5 beyond the corners.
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
    ui.send(RequestBody::OpenSketch {
        feature: part_view.features[0].name,
        quality: None,
    });
    let sides = [
        ([-5.0, 0.0, 0.0], [25.0, 0.0, 0.0]),
        ([20.0, -5.0, 0.0], [20.0, 15.0, 0.0]),
        ([25.0, 10.0, 0.0], [-5.0, 10.0, 0.0]),
        ([0.0, 15.0, 0.0], [0.0, -5.0, 0.0]),
    ];
    let mut ops = Vec::new();
    for (i, (start, end)) in sides.into_iter().enumerate() {
        let first = 3 * i as u32;
        ops.push(SketchOp::AddPoint { position: start });
        ops.push(SketchOp::AddPoint { position: end });
        ops.push(SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: created(first),
                end: created(first + 1),
            },
            construction: false,
        });
    }
    ui.send(RequestBody::EditSketch { ops });
    let (_, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let shown = &views[0].sketches[0];
    // Every side is cut at two corners into three pieces, by entity and along it.
    assert_eq!(shown.pieces.len(), 12);
    for (side, curve) in shown.curves.iter().enumerate() {
        assert!(
            shown.pieces[3 * side..3 * side + 3]
                .iter()
                .all(|p| p.entity == curve.entity)
        );
    }
    assert!(
        shown.pieces.iter().all(|p| ui.text(p.name).contains("Piece Around")),
        "{}",
        ui.text(shown.pieces[0].name)
    );
    // The middle pieces run between the corners; their middles are the middles of the sides of the square.
    let middles: Vec<NameId> = (0..4).map(|side| shown.pieces[3 * side + 1].name).collect();
    let centres: Vec<[f64; 3]> = (0..4).map(|side| shown.pieces[3 * side + 1].middle).collect();
    assert_middles_of_sides(&centres);

    let spec = FeatureSpec::MeowNurbs {
        boundary: middles
            .iter()
            .map(|&piece| MeowPieceSpec {
                piece,
                continuity: ContinuityLevel::G0,
            })
            .collect(),
        guides: Vec::new(),
        strength: 0.5,
        fairing: Fairing::MeowNurbs,
        // A net of the user's own, which the file keeps as well.
        net: Some(NetSpace {
            degree: [3, 5],
            spans: [1, 2],
        }),
    };
    let (built, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(
        built.features[1].status,
        FeatureStatus::Ok,
        "{:?}",
        built.features[1].status
    );
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(
        content.contains(r#""kind":"SketchPiece""#),
        "the boundary refers to pieces"
    );
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features[1].spec, spec, "the same names in the same session");
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
}

#[test]
fn a_point_held_on_a_converted_edge_cuts_it_into_pieces_a_fill_takes_through_the_file() {
    // The 20 × 10 block, 10 high, and a sketch on Top beside it: one edge of its bottom face converted, a point held on
    // it. The model view reports the edge in two pieces; the two pieces and the other three edges of the bottom bound a
    // fill, which the file keeps.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let bottom = views[0]
        .faces
        .iter()
        .find(|f| ui.text(f.face).contains("· Start("))
        .expect("the bottom face of the block")
        .clone();
    assert!(views[0].edge_pieces.is_empty(), "no sketch cuts an edge yet");
    let cut = &bottom.edges[0];
    ui.send(RequestBody::EndPreview);
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    ui.send(RequestBody::OpenSketch {
        feature: inserted.features[2].name,
        quality: None,
    });
    ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::Derive {
                kind: pm_protocol::sketch::DerivationKindSpec::Convert,
                sources: vec![cut.edge],
                construction: true,
            },
            SketchOp::AddPoint { position: cut.middle },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::PointOnCurve {
                    point: created(1),
                    curve: SketchRef::Created { op: 0, index: 1 },
                },
            },
        ],
    });
    let (_, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let pieces = &views[0].edge_pieces;
    assert_eq!(pieces.len(), 2, "{pieces:?}");
    assert!(pieces.iter().all(|p| p.edge == cut.edge));
    assert!(
        pieces.iter().all(|p| ui.text(p.name).contains("Piece Around")),
        "{}",
        ui.text(pieces[0].name)
    );
    let boundary: Vec<NameId> = pieces
        .iter()
        .map(|p| p.name)
        .chain(bottom.edges[1..].iter().map(|e| e.edge))
        .collect();
    let spec = FeatureSpec::MeowNurbs {
        boundary: boundary
            .iter()
            .map(|&piece| MeowPieceSpec {
                piece,
                continuity: ContinuityLevel::G0,
            })
            .collect(),
        guides: Vec::new(),
        strength: 0.5,
        fairing: Fairing::MeowNurbs,
        net: None,
    };
    let (built, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let fill = built.features.len() - 1;
    assert_eq!(
        built.features[fill].status,
        FeatureStatus::Ok,
        "{:?}",
        built.features[fill].status
    );
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(
        content.contains(r#""kind":"EdgePiece""#),
        "the boundary refers to pieces of an edge"
    );
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features[fill].spec, spec, "the same names in the same session");
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
}

#[test]
fn the_hole_of_a_periodic_face_and_its_converted_edges_share_the_flat_of_the_outer_loop() {
    use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    const PART: &str = include_str!("../../../parts/bugs/flatten-a-torus-with-a-hole-across-the-seam.part.json");
    let mut ui = Ui::new();
    let (built, views) = part(ui.send(RequestBody::OpenPart {
        content: PART.to_string(),
        quality: None,
    }));
    let feature = built.features.last().expect("the Surface Sketch");
    let FeatureSpec::SurfaceSketch { faces, .. } = &feature.spec else {
        panic!("a Surface Sketch")
    };
    let face = views[0]
        .faces
        .iter()
        .find(|f| f.face == faces[0])
        .expect("the trimmed torus");
    let (boundary, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: feature.name,
        quality: None,
    }));
    assert_eq!(boundary.regions.len(), 1, "one region around the hole");
    assert_eq!(boundary.entities.len(), face.edges.len());
    let (converted, _) = sketch(ui.send(RequestBody::PreviewSketch {
        ops: vec![SketchOp::Derive {
            kind: DerivationKindSpec::Convert,
            sources: face.edges.iter().map(|edge| edge.edge).collect(),
            construction: true,
        }],
    }));
    // The conversion lays every Edge on the copy of the flat on which the boundary has it, so it takes the very objects
    // of the boundary: each Edge and each Vertex is in the sketch once.
    let [_, taken @ ..] = &converted.created[0][..] else {
        panic!("a derivation and what it takes")
    };
    let mut of_boundary: Vec<_> = boundary.entities.iter().map(|e| e.name).collect();
    of_boundary.extend(
        boundary
            .points
            .iter()
            .filter(|p| p.derivation.is_some())
            .map(|p| p.name),
    );
    let sorted = |names: &[NameId]| {
        let mut names = names.to_vec();
        names.sort_unstable();
        names
    };
    assert_eq!(sorted(taken), sorted(&of_boundary));
    assert_eq!(converted.entities.len(), boundary.entities.len());
    for (before, now) in boundary.points.iter().zip(&converted.points) {
        assert_eq!(before.name, now.name);
        assert!(Vec3::from(before.position).coincides(Vec3::from(now.position), LINEAR_RESOLUTION));
    }
}

/// A Surface Sketch with nine converted boundary Curves followed by a fill on the same sheet.
const FILL_AFTER_SURFACE_SKETCH: &str =
    include_str!("../../../parts/meownurbs/a-fill-with-a-small-corner-between-two-pieces-does-not-fold.part.json");

#[test]
fn an_interpolating_spline_is_tangent_to_a_converted_surface_sketch_boundary() {
    use pm_numerics::Vec3;
    use pm_protocol::sketch::SplineEndsSpec;
    let mut ui = Ui::new();
    let (built, _) = part(ui.send(RequestBody::OpenPart {
        content: FILL_AFTER_SURFACE_SKETCH.to_string(),
        quality: None,
    }));
    let feature = built
        .features
        .iter()
        .rev()
        .find(|f| matches!(f.spec, FeatureSpec::SurfaceSketch { .. }))
        .expect("the last Surface Sketch")
        .name;
    let (opened, header, envelope) = ui.send_raw(RequestBody::OpenSketch { feature, quality: None });
    let ReplyResult::Ok { body } = opened.result else {
        panic!("the Surface Sketch opens");
    };
    let (boundary, _) = sketch(body);
    let position = |view: &SketchView, name| {
        Vec3::from(
            view.points
                .iter()
                .find(|p| p.name == name)
                .expect("a sketch Point")
                .position,
        )
    };
    // The boundary Curve that starts nearest to this place of the flat, which follows the Surface of the fill.
    let place = Vec3::new(2.24, -1.64, 0.0);
    let (curve, start) = boundary
        .entities
        .iter()
        .filter_map(|e| match e.geometry {
            EntitySpec::FixedCurve { ends: Some([a, _]) } => Some((e.name, a)),
            _ => None,
        })
        .min_by(|a, b| {
            let away = |start| (position(&boundary, start) - place).length();
            away(a.1).total_cmp(&away(b.1))
        })
        .expect("a boundary Curve");
    // Its tangent there: that of the parabola through its first three points, which lie on it.
    let line = sketch_polyline(&envelope, &header, curve);
    assert!(line[0].coincides(position(&boundary, start), pm_numerics::MAX_LOCAL_TOL));
    let (first, second) = (line[1] - line[0], line[2] - line[1]);
    let (h, k) = (first.length(), second.length());
    let (toward, onward) = (first * (1.0 / h), second * (1.0 / k));
    let tangent = toward - (onward - toward) * (h / (h + k));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [5.0, 4.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [11.0, 16.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::InterpolatingSpline {
                    points: vec![SketchRef::Name { name: start }, created(0), created(1)],
                    ends: SplineEndsSpec::Open { start: None, end: None },
                    nodes: None,
                },
                construction: false,
            },
        ],
    }));
    let (related, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddConstraint {
            constraint: ConstraintSpec::Tangent {
                curve_a: SketchRef::Name {
                    name: drawn.created[2][0],
                },
                curve_b: SketchRef::Name { name: curve },
            },
        }],
    }));
    let [relation, handle, leg] = related.created[0][..] else {
        panic!("one tangent relation with its handle and leg")
    };
    assert!(related.constraints.iter().any(|c| c.name == relation
        && c.constraint
            == ConstraintSpec::Tangent {
                curve_a: leg,
                curve_b: curve
            }));
    let direction = (position(&related, handle) - position(&related, start))
        .normalized()
        .expect("a nonzero handle");
    let off = direction.cross(tangent).length() * (h + k);
    assert!(
        off <= pm_numerics::MAX_LOCAL_TOL,
        "the handle misses the tangent by {off}"
    );
}

#[test]
fn editing_a_fill_reports_a_continuity_marker_position_on_every_edge_and_surface_sketch_curve() {
    let mut ui = Ui::new();
    let (built, _) = part(ui.send(RequestBody::OpenPart {
        content: FILL_AFTER_SURFACE_SKETCH.to_string(),
        quality: None,
    }));
    let fill = built.features.last().expect("the fill after the Surface Sketch");
    assert_eq!(fill.status, FeatureStatus::Ok);
    let FeatureSpec::MeowNurbs { boundary, .. } = &fill.spec else {
        panic!("the last feature must be a fill");
    };
    let ReplyBody::Views { views } = ui.send(RequestBody::FeatureInput {
        feature: fill.name,
        quality: None,
    }) else {
        panic!("the input to the fill");
    };
    let base = views.iter().find(|v| v.kind == ViewKind::Base).expect("input view");
    let mut on_sketch = 0;
    for piece in boundary {
        assert_eq!(piece.continuity, ContinuityLevel::G0);
        let middle = base
            .sketches
            .iter()
            .flat_map(|s| &s.curves)
            .find(|c| c.entity == piece.piece)
            .map(|curve| {
                on_sketch += 1;
                curve.middle.expect("a marker on the Surface Sketch")
            })
            .or_else(|| {
                base.faces
                    .iter()
                    .flat_map(|f| &f.edges)
                    .find(|e| e.edge == piece.piece)
                    .map(|e| e.middle)
            })
            .expect("each selected piece has a marker in the input");
        assert!(middle.into_iter().all(f64::is_finite));
    }
    assert_eq!(on_sketch, 2, "the two Curves of the Surface Sketch");
    assert_eq!(boundary.len() - on_sketch, 4, "the four Edges of the sheet");
}

#[test]
fn a_meownurbs_fill_keeps_the_continuity_of_each_piece_and_survives_the_file() {
    // The contour of the 20 × 10 rectangle as a sheet of four sides, 10 high: an open box.
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: surface(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let edges = edges_of(&views[0]);
    let rim: Vec<NameId> = edges
        .iter()
        .filter(|(edge, faces)| *faces == 1 && ui.text(*edge).contains("EndEdge("))
        .map(|(edge, _)| *edge)
        .collect();
    assert_eq!(rim.len(), 4);
    let upright = edges
        .iter()
        .find(|(_, faces)| *faces == 2)
        .expect("an edge between two walls")
        .0;
    let levels = [
        ContinuityLevel::G1,
        ContinuityLevel::G2,
        ContinuityLevel::G0,
        ContinuityLevel::G3,
    ];
    let meow = |rim: &[NameId], strength: f64| FeatureSpec::MeowNurbs {
        boundary: rim
            .iter()
            .zip(levels.into_iter().cycle())
            .map(|(&piece, continuity)| MeowPieceSpec { piece, continuity })
            .collect(),
        guides: vec![upright],
        strength,
        fairing: Fairing::MeowNurbs,
        net: None,
    };

    // The rim and an edge between two walls branch at its top, and the operation says so; a strength above 1 fails
    // before it.
    let branching: Vec<NameId> = rim.iter().copied().chain([upright]).collect();
    let (open, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: meow(&branching, 0.5),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &open.features[2].status else {
        panic!("{:?}", open.features[2].status);
    };
    assert!(error.code.starts_with("Operation.Meow."), "{}", error.code);
    let (strong, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: meow(&rim, 1.5),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &strong.features[2].status else {
        panic!("{:?}", strong.features[2].status);
    };
    assert_eq!(error.code, "Parameter.StrengthOutOfRange");
    assert_eq!(error.numbers, vec![1.5]);
    // The fill keeps its pieces with their continuities, its guide and its strength.
    let spec = meow(&rim, 0.25);
    let (built, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[2].spec, spec);
    assert_eq!(ui.text(built.features[2].name), "MeowNurbs 1");

    let refused = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: meow(&[], 0.5),
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"meowNurbs""#) && content.contains(r#""continuity":"G3""#));
    assert!(content.contains(r#""fairing":"meowNurbs""#), "{content}");
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features.len(), 3);
    assert_eq!(reopened.features[2].spec, spec, "the same names in the same session");
}

#[test]
fn a_fill_by_the_thin_plate_keeps_its_fairing_through_the_file_and_takes_no_guides() {
    // The open box of four walls, 10 high: its rim filled by the thin plate in tangency, a dome over the walls.
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: surface(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let edges = edges_of(&views[0]);
    let rim: Vec<NameId> = edges
        .iter()
        .filter(|(edge, faces)| *faces == 1 && ui.text(*edge).contains("EndEdge("))
        .map(|(edge, _)| *edge)
        .collect();
    assert_eq!(rim.len(), 4);
    let fill = |guides: Vec<NameId>| FeatureSpec::MeowNurbs {
        boundary: rim
            .iter()
            .map(|&piece| MeowPieceSpec {
                piece,
                continuity: ContinuityLevel::G1,
            })
            .collect(),
        guides,
        strength: 0.5,
        fairing: Fairing::ThinPlate,
        net: None,
    };
    let (guided, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: fill(vec![rim[0]]),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &guided.features[2].status else {
        panic!("{:?}", guided.features[2].status);
    };
    assert_eq!(error.code, "Parameter.GuidesWithThinPlate");
    ui.send(RequestBody::EndPreview);
    let spec = fill(Vec::new());
    let (built, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(
        built.features[2].status,
        FeatureStatus::Ok,
        "{:?}",
        built.features[2].status
    );
    assert_eq!(built.features[2].spec, spec);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""fairing":"thinPlate""#), "{content}");
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features[2].spec, spec, "the same names in the same session");
}

/// The part of four walls over the 20 × 10 rectangle, 10 high, with a planar surface on the edges of their rim at the
/// ground and one at the top: the names of the three bodies in this order.
fn box_of_sheets(ui: &mut Ui) -> Vec<NameId> {
    let (region, _) = rectangle_on_top(ui);
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: surface(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    // The edges of both rims of the walls, read once: a later view sends only what changed.
    let edges = edges_of(&views[0]);
    let mut bodies = Vec::new();
    for rim in ["StartEdge(", "EndEdge("] {
        let boundary: Vec<NameId> = edges
            .iter()
            .filter(|(edge, faces)| *faces == 1 && ui.text(*edge).contains(rim))
            .map(|(edge, _)| *edge)
            .collect();
        assert_eq!(boundary.len(), 4);
        let (_, views) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec: FeatureSpec::PlanarSurface { boundary },
                expressions: Vec::new(),
            },
            quality: None,
        }));
        bodies = views[0].bodies.iter().map(|body| body.name).collect();
    }
    bodies
}

#[test]
fn sheets_are_knit_into_a_solid_by_a_feature_that_survives_the_file() {
    let mut ui = Ui::new();
    let sheets = box_of_sheets(&mut ui);
    assert_eq!(sheets.len(), 3);
    let knit = |bodies: Vec<NameId>, result: KnitResult| FeatureSpec::Knit {
        bodies,
        result,
        tolerance: None,
    };

    // Without the lid the shell stays open: no solid, and the failure names the four edges of the rim.
    let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: knit(sheets[..2].to_vec(), KnitResult::Solid),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[4].status else {
        panic!("{:?}", failed.features[4].status);
    };
    assert_eq!(error.code, "Operation.Knit.NotClosed");
    assert_eq!(error.objects.len(), 4);
    // As a sheet the same two are one body of five faces.
    let (_, views, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: knit(sheets[..2].to_vec(), KnitResult::Sheet),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(views[0].bodies.len(), 2, "the knitted sheet and the lid");
    assert!(views[0].bodies.iter().any(|body| !body.solid && body.faces.len() == 5));

    // All three close: one solid of six faces under the name of the first, also with a tolerance of its own.
    let spec = FeatureSpec::Knit {
        bodies: sheets.clone(),
        result: KnitResult::Solid,
        tolerance: Some(5e-4),
    };
    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[4].status, FeatureStatus::Ok);
    assert_eq!(built.features[4].spec, spec);
    assert_eq!(ui.text(built.features[4].name), "Knit 1");
    assert_eq!(views[0].bodies.len(), 1);
    assert!(views[0].bodies[0].solid);
    assert_eq!(views[0].bodies[0].name, sheets[0]);
    assert_eq!(views[0].bodies[0].faces.len(), 6);

    let refused = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: knit(Vec::new(), KnitResult::Solid),
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"knit""#) && content.contains(r#""result":"solid""#));
    assert!(content.contains(r#""tolerance":0.0005"#));
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features.len(), 5);
    assert_eq!(reopened.features[4].spec, spec, "the same names in the same session");
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
}

#[test]
fn the_faces_of_a_block_are_offset_as_a_surface_body_by_a_feature_that_survives_the_file() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let faces = views[0].bodies[0].faces.clone();
    assert_eq!(faces.len(), 6);
    let offset = |faces: Vec<NameId>, distance: f64, flip: bool| FeatureSpec::OffsetSurface { faces, distance, flip };

    // Into the block by 6 its faces would pass each other over its height of 10: the feature fails and names an edge.
    let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: offset(faces.clone(), 6.0, true),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[2].status else {
        panic!("{:?}", failed.features[2].status);
    };
    assert_eq!(error.code, "Operation.Offset.Collapses");
    assert_eq!(error.objects.len(), 1);
    // A negative distance has no side: the direction chooses it.
    let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: offset(faces.clone(), -2.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[2].status else {
        panic!("{:?}", failed.features[2].status);
    };
    assert_eq!(error.code, "Parameter.DistanceNegative");

    // Outwards by 2: a surface body of six faces beside the block.
    let spec = offset(faces.clone(), 2.0, false);
    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[2].status, FeatureStatus::Ok);
    assert_eq!(built.features[2].spec, spec);
    assert_eq!(ui.text(built.features[2].name), "OffsetSurface 1");
    assert_eq!(views[0].bodies.len(), 2);
    assert!(views[0].bodies[0].solid, "the block stays");
    let sheet = &views[0].bodies[1];
    assert!(!sheet.solid);
    assert_eq!(sheet.faces.len(), 6);
    assert!(
        ui.text(sheet.name).starts_with("OffsetSurface 1"),
        "{}",
        ui.text(sheet.name)
    );

    let refused = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: offset(Vec::new(), 2.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"offsetSurface""#) && content.contains(r#""flip":false"#));
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features.len(), 3);
    assert_eq!(reopened.features[2].spec, spec, "the same names in the same session");
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
}

#[test]
fn walls_are_thickened_into_a_solid_by_a_feature_that_survives_the_file() {
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: surface(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let walls = views[0].bodies[0].name;
    assert!(!views[0].bodies[0].solid);
    let thicken = |bodies: Vec<NameId>, thickness: f64, side: ThickenSide| FeatureSpec::Thicken {
        bodies,
        thickness,
        side,
    };

    // No thickness is no solid.
    let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: thicken(vec![walls], 0.0, ThickenSide::Front),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[2].status else {
        panic!("{:?}", failed.features[2].status);
    };
    assert_eq!(error.code, "Parameter.LengthNotPositive");
    // Behind the walls by 6 the ones 10 apart would pass each other.
    let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: thicken(vec![walls], 6.0, ThickenSide::Behind),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[2].status else {
        panic!("{:?}", failed.features[2].status);
    };
    assert_eq!(error.code, "Operation.Thicken.Collapses");
    assert_eq!(error.objects.len(), 1);

    // By 2 on both sides: one solid of ten faces under the name of the walls.
    let spec = thicken(vec![walls], 2.0, ThickenSide::Both);
    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[2].status, FeatureStatus::Ok);
    assert_eq!(built.features[2].spec, spec);
    assert_eq!(ui.text(built.features[2].name), "Thicken 1");
    assert_eq!(views[0].bodies.len(), 1);
    assert!(views[0].bodies[0].solid);
    assert_eq!(views[0].bodies[0].name, walls);
    assert_eq!(views[0].bodies[0].faces.len(), 10);

    let refused = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: thicken(Vec::new(), 2.0, ThickenSide::Front),
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"thicken""#) && content.contains(r#""side":"both""#));
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features.len(), 3);
    assert_eq!(reopened.features[2].spec, spec, "the same names in the same session");
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
}

#[test]
fn a_block_is_hollowed_by_a_feature_that_survives_the_file() {
    // The block 20 × 10 × 10 open at one face, walls of 1 inside: one solid of eleven faces under its name.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let (body, face) = (views[0].bodies[0].name, views[0].bodies[0].faces[0]);
    let hollow = |faces: Vec<NameId>, bodies: Vec<NameId>, thickness: f64| FeatureSpec::Hollow {
        faces,
        bodies,
        thickness,
        side: HollowSide::Inside,
    };

    let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: hollow(vec![face], Vec::new(), 0.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[2].status else {
        panic!("{:?}", failed.features[2].status);
    };
    assert_eq!(error.code, "Parameter.LengthNotPositive");

    let spec = hollow(vec![face], Vec::new(), 1.0);
    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[2].status, FeatureStatus::Ok);
    assert_eq!(built.features[2].spec, spec);
    assert_eq!(ui.text(built.features[2].name), "Hollow 1");
    assert_eq!(views[0].bodies.len(), 1);
    assert!(views[0].bodies[0].solid);
    assert_eq!(views[0].bodies[0].name, body);
    assert_eq!(views[0].bodies[0].faces.len(), 11);

    let refused = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: hollow(Vec::new(), Vec::new(), 1.0),
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"hollow""#) && content.contains(r#""side":"inside""#));
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features.len(), 3);
    assert_eq!(reopened.features[2].spec, spec, "the same names in the same session");
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
}

#[test]
fn faces_come_off_their_body_and_survive_the_file_and_a_sheet_of_one_face_is_refused_by_name() {
    // The block 20 × 10 × 10 without its lid: an open box of five faces under the name of the block, and the lid under
    // its own name as a sheet of the feature.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let (body, lid) = (views[0].bodies[0].name, face_named(&ui, &views[0], "· End("));
    let unknit = |faces: Vec<NameId>, bodies: Vec<NameId>| FeatureSpec::Unknit {
        faces,
        bodies,
        together: true,
        keep: false,
    };
    let insert = |spec: FeatureSpec| RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec,
            expressions: Vec::new(),
        },
        quality: None,
    };

    let refused = ui.refused(insert(unknit(Vec::new(), Vec::new())));
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");

    let spec = unknit(vec![lid], Vec::new());
    let (built, views) = part(ui.send(insert(spec.clone())));
    assert_eq!(built.features[2].status, FeatureStatus::Ok);
    assert_eq!(built.features[2].spec, spec);
    assert_eq!(ui.text(built.features[2].name), "Unknit 1");
    let bodies = &views[0].bodies;
    assert!(bodies.iter().all(|b| !b.solid));
    let faces_of = |name: NameId| bodies.iter().find(|b| b.name == name).map(|b| b.faces.len());
    assert_eq!((bodies.len(), faces_of(body)), (2, Some(5)));
    let sheet = bodies.iter().find(|b| b.name != body).expect("the lid as a sheet");
    assert_eq!(sheet.faces, [lid]);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"unknit""#), "{content}");
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features[2].spec, spec, "the same names in the same session");
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));

    // The lid is a sheet of its own now: a second feature has nothing to take off and names it.
    let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[3].status else {
        panic!("{:?}", failed.features[3].status);
    };
    assert_eq!(error.code, "Parameter.NothingToUnknit");
    assert_eq!(error.objects, [lid]);
}

#[test]
fn faces_are_moved_by_a_feature_that_keeps_their_names_and_survives_the_file() {
    // The block 20 × 10 × 10 with its lid moved 2 out of the material, then into it: the solid keeps its name and its
    // six faces with theirs. The side is written only where the faces move into the material.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let (body, faces) = (views[0].bodies[0].name, views[0].bodies[0].faces.clone());
    let lid = face_named(&ui, &views[0], "· End(");
    let moved = |faces: Vec<NameId>, distance: f64, flip: bool| FeatureSpec::MoveFace {
        faces,
        distance,
        flip,
        motion: FaceMotion::NEUTRAL,
    };

    let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: moved(vec![lid], -1.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[2].status else {
        panic!("{:?}", failed.features[2].status);
    };
    assert_eq!(error.code, "Parameter.DistanceNegative");
    // A distance of 0 without a motion moves nothing and fails nothing.
    let (still, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: moved(vec![lid], 0.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(still.features[2].status, FeatureStatus::Ok);

    let refused = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: moved(Vec::new(), 2.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");

    let mut feature: Option<NameId> = None;
    for flip in [false, true] {
        let spec = moved(vec![lid], 2.0, flip);
        let edit = match feature {
            None => FeatureEdit::Insert {
                spec: spec.clone(),
                expressions: Vec::new(),
            },
            Some(feature) => FeatureEdit::Replace {
                feature,
                spec: spec.clone(),
                expressions: Vec::new(),
            },
        };
        let (built, views) = part(ui.send(RequestBody::Edit { edit, quality: None }));
        assert_eq!(built.features[2].status, FeatureStatus::Ok);
        assert_eq!(built.features[2].spec, spec);
        assert_eq!(ui.text(built.features[2].name), "MoveFace 1");
        feature = Some(built.features[2].name);
        assert_eq!(views[0].bodies.len(), 1);
        assert_eq!(views[0].bodies[0].name, body);
        let mut kept = views[0].bodies[0].faces.clone();
        kept.sort();
        let mut before = faces.clone();
        before.sort();
        assert_eq!(kept, before, "every face keeps its name");

        let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
            panic!("a file")
        };
        assert!(content.contains(r#""type":"moveFace""#));
        assert_eq!(content.contains(r#""flip":true"#), flip, "{content}");
        let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
        assert_eq!(reopened.features.len(), 3);
        assert_eq!(reopened.features[2].spec, spec, "the same names in the same session");
        assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    }
}

#[test]
fn the_motion_of_moved_faces_survives_the_file_and_its_manipulator_comes_with_the_preview() {
    // The block 20 × 10 × 10, whose lid has its middle at (10, 5, 10). Shifted by (1, 2, 3) along the axes of the
    // world, turned by 0.1 about x and scaled by 1.5, the lid rises by 3 and tilts along y; the scaling of a plane
    // about a point of it moves nothing. The preview tells where the manipulator stands, at the middle moved by the
    // shift, with the axes of the world; a feature of another kind has none. The motion is written to the file and
    // read back.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    let spec = FeatureSpec::MoveFace {
        faces: vec![lid],
        distance: 0.0,
        flip: false,
        motion: FaceMotion {
            space: MotionSpace::World,
            shift: [1.0, 2.0, 3.0],
            axis: Coordinate::X,
            angle: 0.1,
            factor: 1.5,
        },
    };
    let ReplyBody::Previewed {
        part: shown,
        manipulator,
        ..
    } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    })
    else {
        panic!("a preview")
    };
    assert_eq!(shown.features[2].status, FeatureStatus::Ok);
    let frame = *manipulator.expect("a move of faces has a manipulator");
    for (got, expected) in frame.origin.iter().zip([11.0, 7.0, 13.0]) {
        assert!((got - expected).abs() < 1e-9, "{:?}", frame.origin);
    }
    assert_eq!(
        (frame.x, frame.y, frame.z),
        ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0])
    );

    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[2].status, FeatureStatus::Ok);
    assert_eq!(built.features[2].spec, spec);
    // The lid lies in the plane through (·, 7, 13), the middle moved by the shift, tilted by 0.1 about x: at y = 10,
    // its highest edge, 13 + 3 · tan 0.1.
    let top = views[0]
        .faces
        .iter()
        .flat_map(|face| face.edges.iter().map(|e| e.middle[2]))
        .fold(f64::NEG_INFINITY, f64::max);
    assert!((top - (13.0 + 3.0 * pm_numerics::tan(0.1))).abs() < 1e-9, "{top}");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(
        content.contains(r#""motion":{"space":"world","shift":[1.0,2.0,3.0],"axis":"x","angle":0.1,"factor":1.5}"#),
        "{content}"
    );
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features[2].spec, spec);
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));

    // The extrusion has no manipulator.
    let extrude = reopened.features[1].clone();
    let ReplyBody::Previewed { manipulator, .. } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: extrude.name,
            spec: extrude.spec,
            expressions: Vec::new(),
        },
        quality: None,
    }) else {
        panic!("a preview")
    };
    assert_eq!(manipulator, None);
}

#[test]
fn a_rim_gets_a_lip_or_a_groove_by_a_feature_that_survives_the_file() {
    // The block 20 × 10 × 10 hollowed open at its lid with walls of 1: its rim is the ring of 20 × 10 outside and
    // 18 × 8 inside at z = 10. A lip of width 0.5 and height 1 on the four inner edges of the rim, then a groove.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let (body, lid) = (views[0].bodies[0].name, face_named(&ui, &views[0], "· End("));
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Hollow {
                faces: vec![lid],
                bodies: Vec::new(),
                thickness: 1.0,
                side: HollowSide::Inside,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let rim = views[0]
        .faces
        .iter()
        .find(|face| face.planar && face.edges.iter().all(|e| (e.middle[2] - 10.0).abs() < 1e-9))
        .expect("the rim");
    let inner: Vec<NameId> = rim
        .edges
        .iter()
        .filter(|e| (0.5..19.5).contains(&e.middle[0]) && (0.5..9.5).contains(&e.middle[1]))
        .map(|e| e.edge)
        .collect();
    assert_eq!(inner.len(), 4);
    let lip = |kind: LipKind, rim: Vec<NameId>, edges: Vec<NameId>, width: f64| FeatureSpec::Lip {
        kind,
        rim,
        edges,
        width,
        height: 1.0,
        propagate: true,
    };

    // What it cannot do, it says: no edge, no rim, no width, and a band wider than the rim, with the chain edge.
    for (spec, code) in [
        (lip(LipKind::Lip, vec![rim.face], Vec::new(), 0.5), "Parameter.NoEdges"),
        (
            lip(LipKind::Lip, Vec::new(), inner.clone(), 0.5),
            "Parameter.NoRimFaces",
        ),
        (
            lip(LipKind::Lip, vec![rim.face], inner.clone(), 0.0),
            "Parameter.LengthNotPositive",
        ),
        (
            lip(LipKind::Lip, vec![rim.face], inner.clone(), 1.5),
            "Operation.Band.TooWide",
        ),
    ] {
        let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let FeatureStatus::Failed { error } = &failed.features[3].status else {
            panic!("{code}: {:?}", failed.features[3].status);
        };
        assert_eq!(error.code, code);
        if code == "Operation.Band.TooWide" {
            assert!(
                error.objects.iter().any(|edge| inner.contains(edge)),
                "{:?}",
                error.objects
            );
        }
    }

    let mut feature: Option<NameId> = None;
    for kind in [LipKind::Lip, LipKind::Groove] {
        let spec = lip(kind, vec![rim.face], inner.clone(), 0.5);
        let edit = match feature {
            None => FeatureEdit::Insert {
                spec: spec.clone(),
                expressions: Vec::new(),
            },
            Some(feature) => FeatureEdit::Replace {
                feature,
                spec: spec.clone(),
                expressions: Vec::new(),
            },
        };
        let (built, views) = part(ui.send(RequestBody::Edit { edit, quality: None }));
        assert_eq!(built.features[3].status, FeatureStatus::Ok, "{kind:?}");
        assert_eq!(built.features[3].spec, spec);
        assert_eq!(ui.text(built.features[3].name), "Lip 1", "one token for both kinds");
        feature = Some(built.features[3].name);
        assert_eq!(views[0].bodies.len(), 1);
        assert_eq!(views[0].bodies[0].name, body);

        let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
            panic!("a file")
        };
        assert!(content.contains(r#""type":"lip""#));
        let written = match kind {
            LipKind::Lip => r#""kind":"lip""#,
            LipKind::Groove => r#""kind":"groove""#,
        };
        assert!(content.contains(written), "{content}");
        let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
        assert_eq!(reopened.features.len(), 4);
        assert_eq!(reopened.features[3].spec, spec, "the same names in the same session");
        assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    }
}

#[test]
fn a_pipe_cut_along_the_lid_leaves_sheets_of_the_block_by_a_feature_that_survives_the_file() {
    // The block 20 × 10 × 10, every Edge of its lid cut along with the radius 1: the block becomes sheets, its
    // pieces.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let (body, lid) = (views[0].bodies[0].name, face_named(&ui, &views[0], "· End("));
    let cut = |faces: Vec<NameId>, radius: f64| FeatureSpec::PipeCut {
        edges: Vec::new(),
        faces,
        radius,
    };

    // What it cannot do, it says: nothing chosen, no radius, and a radius that leaves nothing.
    for (spec, code) in [
        (cut(Vec::new(), 1.0), "Parameter.NoEdges"),
        (cut(vec![lid], 0.0), "Parameter.LengthNotPositive"),
        (cut(vec![lid], 20.0), "Parameter.NothingLeft"),
    ] {
        let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let FeatureStatus::Failed { error } = &failed.features[2].status else {
            panic!("{code}: {:?}", failed.features[2].status);
        };
        assert_eq!(error.code, code);
    }

    let spec = cut(vec![lid], 1.0);
    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(built.features[2].status, FeatureStatus::Ok);
    assert_eq!(built.features[2].spec, spec);
    assert_eq!(ui.text(built.features[2].name), "PipeCut 1");
    // The strip of 1 round the lid parts the rest of the lid from the walls: two sheets, each a piece of the block
    // (the namer links every piece, also the one that keeps the block's ID).
    assert_eq!(views[0].bodies.len(), 2);
    let block_name = ui.text(body);
    for sheet in &views[0].bodies {
        let name = ui.text(sheet.name);
        assert!(
            name.starts_with(&block_name) && name.contains("PipeCut 1 Piece"),
            "{name}"
        );
    }
    assert!(views[0].bodies.iter().all(|b| !b.solid));

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(content.contains(r#""type":"pipeCut""#), "{content}");
    let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(reopened.features.len(), 3);
    assert_eq!(reopened.features[2].spec, spec, "the same names in the same session");
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
}

#[test]
fn faces_are_drafted_by_a_feature_that_keeps_their_names_and_survives_the_file() {
    // The block 20 × 10 × 10 with its sides drafted by 3° about the top plane: the solid keeps its name and its faces
    // with theirs. The reversed pull and the propagation are written only where they are on.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let (body, faces) = (views[0].bodies[0].name, views[0].bodies[0].faces.clone());
    let lid = face_named(&ui, &views[0], "· End(");
    let sides: Vec<NameId> = faces
        .iter()
        .copied()
        .filter(|&f| ui.text(f).contains("· Side("))
        .collect();
    assert_eq!(sides.len(), 4);
    let top = PlaneChoice::Base { plane: BasePlane::Top };
    let drafted = |faces: Vec<NameId>, angle: f64, flip: bool, propagate: bool| FeatureSpec::Draft {
        neutral: top,
        faces,
        angle,
        flip,
        propagate,
    };
    let angle = 3f64.to_radians();

    for (spec, code) in [
        (
            drafted(sides.clone(), 0.0, false, false),
            "Parameter.DraftAngleOutOfRange",
        ),
        (drafted(vec![lid], angle, false, false), "Parameter.NoNeutralCurve"),
    ] {
        let (failed, _, _) = previewed(ui.send(RequestBody::Preview {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let FeatureStatus::Failed { error } = &failed.features[2].status else {
            panic!("{:?}", failed.features[2].status);
        };
        assert_eq!(error.code, code);
    }

    let refused = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: drafted(Vec::new(), angle, false, false),
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");

    let mut feature: Option<NameId> = None;
    for (flip, propagate) in [(false, false), (true, true)] {
        let spec = drafted(sides.clone(), angle, flip, propagate);
        let edit = match feature {
            None => FeatureEdit::Insert {
                spec: spec.clone(),
                expressions: Vec::new(),
            },
            Some(feature) => FeatureEdit::Replace {
                feature,
                spec: spec.clone(),
                expressions: Vec::new(),
            },
        };
        let (built, views) = part(ui.send(RequestBody::Edit { edit, quality: None }));
        assert_eq!(built.features[2].status, FeatureStatus::Ok);
        assert_eq!(built.features[2].spec, spec);
        assert_eq!(ui.text(built.features[2].name), "Draft 1");
        feature = Some(built.features[2].name);
        assert_eq!(views[0].bodies.len(), 1);
        assert_eq!(views[0].bodies[0].name, body);
        let mut kept = views[0].bodies[0].faces.clone();
        kept.sort();
        let mut before = faces.clone();
        before.sort();
        assert_eq!(kept, before, "every face keeps its name");

        let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
            panic!("a file")
        };
        assert!(content.contains(r#""type":"draft""#));
        assert_eq!(content.contains(r#""flip":true"#), flip, "{content}");
        assert_eq!(content.contains(r#""propagate":true"#), propagate, "{content}");
        let (reopened, _) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
        assert_eq!(reopened.features.len(), 3);
        assert_eq!(reopened.features[2].spec, spec, "the same names in the same session");
        assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    }
}

#[test]
fn a_mirror_in_a_construction_plane_keeps_it_in_the_file_and_fails_united_apart_from_its_image() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let body = views[0].bodies[0].name;
    // A construction plane 30 beyond Right leaves a gap between the block and its image: united, the feature fails
    // and names the body.
    let (with_plane, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Plane {
                definition: PlaneDefinition::Offset {
                    base: PlaneChoice::Base {
                        plane: BasePlane::Right,
                    },
                    distance: 30.0,
                    reverse: false,
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let plane = with_plane.features[2].name;
    let mirror = |merge: bool| FeatureSpec::Mirror {
        plane: PlaneChoice::On { reference: plane },
        seed: bodies_seed(vec![body], merge),
        propagate: false,
    };
    let (apart, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: mirror(true),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &apart.features[3].status else {
        panic!(
            "a body apart from its image is not united: {:?}",
            apart.features[3].status
        );
    };
    // The error names the image that touches nothing, not the body.
    assert_eq!(error.code, "Parameter.NoContact");
    assert_eq!(error.objects.len(), 1);
    assert_ne!(error.objects, vec![body]);
    // Without a body the mirror has nothing to do.
    let (empty, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Mirror {
                plane: PlaneChoice::On { reference: plane },
                seed: bodies_seed(Vec::new(), false),
                propagate: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &empty.features[3].status else {
        panic!("a mirror without a body fails: {:?}", empty.features[3].status);
    };
    assert_eq!(error.code, "Parameter.TooFewBodies");

    let (mirrored, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: mirror(false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(mirrored.features[3].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies.len(), 2);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (opened, views) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[3].status, FeatureStatus::Ok);
    let FeatureSpec::Mirror {
        plane: PlaneChoice::On { reference },
        seed: Seed::Bodies {
            operation: ToolOperation::NewBody,
            ..
        },
        ..
    } = opened.features[3].spec
    else {
        panic!("a mirror in a construction plane, got {:?}", opened.features[3].spec);
    };
    assert_eq!(reference, opened.features[2].name, "the plane feature");
    assert_eq!(views[0].bodies.len(), 2);
}

/// The line of `drawn` whose ends both lie at `x` in the sketch's coordinates.
fn line_at_x(drawn: &SketchView, x: f64) -> NameId {
    let at_x = |point: NameId| drawn.points.iter().any(|p| p.name == point && p.position[0] == x);
    drawn
        .entities
        .iter()
        .find(|e| matches!(e.geometry, EntitySpec::Line { start, end } if at_x(start) && at_x(end)))
        .expect("the rectangle has a side at x")
        .name
}

/// A full turn of `region` about `axis` into a new body.
fn full_turn(region: NameId, axis: Option<NameId>) -> FeatureSpec {
    FeatureSpec::Revolve {
        profile: vec![region],
        axis,
        extent: RevolveExtent::OneSide {
            angle: 2.0 * std::f64::consts::PI,
        },
        flip: false,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
    }
}

/// A session with the 20 × 10 rectangle of `rectangle_on_top` turned about its side at x = 0 at the default quality:
/// a cylinder of radius 20 and height 10, whose mantle is its only curved face. Returns the region.
fn cylinder(ui: &mut Ui) -> NameId {
    let (region, drawn) = rectangle_on_top(ui);
    let (revolved, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: full_turn(region, Some(line_at_x(&drawn, 0.0))),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(revolved.features[1].status, FeatureStatus::Ok);
    region
}

/// A quality much coarser than the default ([`crate::DISPLAY_CHORD`]), at the same angle.
const COARSE: MeshQualityView = MeshQualityView {
    chord: 1.0,
    angle: crate::DISPLAY_ANGLE,
};

/// The number of triangles of every face a reply sends, in the order of the faces of its first view.
fn triangle_counts(header: &serde_json::Value) -> Vec<u64> {
    header["result"]["body"]["views"][0]["faces"]
        .as_array()
        .expect("the faces of a view")
        .iter()
        .map(|f| f["triangles"]["len"].as_u64().expect("a buffer") / 3)
        .collect()
}

#[test]
fn a_quality_that_is_not_positive_is_a_bad_request_and_changes_nothing() {
    let mut ui = Ui::new();
    let (_, extrude, _) = block(&mut ui, 10.0);
    for (chord, angle) in [(0.0, 0.2), (-0.01, 0.2), (0.01, 0.0), (0.01, -0.2)] {
        let quality = MeshQualityView { chord, angle };
        let error = ui.refused(RequestBody::Edit {
            edit: FeatureEdit::Remove { feature: extrude },
            quality: Some(quality),
        });
        assert!(
            matches!(&error, RequestError::BadRequest { detail } if detail.contains("mesh quality")),
            "{error:?}"
        );
        assert!(matches!(
            ui.refused(RequestBody::Refresh { quality }),
            RequestError::BadRequest { .. }
        ));
    }
    let (undone, _) = part(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(
        undone.features.len(),
        1,
        "the extrusion was the last step: no refused request took a step"
    );
}

#[test]
fn a_refresh_sends_the_views_at_another_quality_and_a_curved_face_takes_fewer_triangles_when_coarser() {
    let mut ui = Ui::new();
    cylinder(&mut ui);
    let (_, fine, _) = ui.send_raw(RequestBody::Refresh {
        quality: MeshQualityView {
            chord: crate::DISPLAY_CHORD,
            angle: crate::DISPLAY_ANGLE,
        },
    });
    assert!(
        triangle_counts(&fine).is_empty(),
        "the default quality again: the UI holds every mesh"
    );
    let (reply, coarse, _) = ui.send_raw(RequestBody::Refresh { quality: COARSE });
    let ReplyResult::Ok {
        body: ReplyBody::Views { views },
    } = reply.result
    else {
        panic!("views")
    };
    assert_eq!(views.len(), 1, "the main view; no sketch is open");
    assert_eq!(views[0].kind, ViewKind::Main);
    assert!(views[0].removed_faces.is_empty());
    let (_, header, _) = ui.send_raw(RequestBody::Undo { quality: None });
    let (_, back, _) = ui.send_raw(RequestBody::Redo { quality: None });
    assert!(triangle_counts(&header).is_empty(), "no face before the revolution");
    let coarse = triangle_counts(&coarse);
    let fine = triangle_counts(&back);
    assert_eq!(coarse.len(), 3, "every face again, at the new quality");
    assert_eq!(fine.len(), 3);
    assert!(
        coarse.iter().zip(&fine).all(|(c, f)| c < f),
        "the mantle and the caps, bounded by circles, have fewer triangles: {coarse:?} against {fine:?}"
    );
}

/// A face sent in a view: its name, the number of points of its mesh, and per edge the number of its points on it.
type SentMesh = (NameId, u64, Vec<(NameId, u64)>);

#[test]
fn an_inspection_shows_the_mesh_the_main_view_holds_and_follows_its_refresh() {
    let mut ui = Ui::new();
    cylinder(&mut ui);
    // Per face the number of points of the mesh sent, and per edge of a face the number of its points on the edge.
    let sent = |header: &serde_json::Value| -> Vec<SentMesh> {
        let faces = header["result"]["body"]["views"][0]["faces"].as_array().expect("faces");
        let id = |v: &serde_json::Value| NameId(v.as_u64().and_then(|n| u32::try_from(n).ok()).expect("an id"));
        let len = |v: &serde_json::Value| v["len"].as_u64().expect("a buffer");
        faces
            .iter()
            .map(|f| {
                let edges = f["edges"].as_array().expect("edges");
                let edges = edges.iter().map(|e| (id(&e["edge"]), len(&e["indices"]))).collect();
                (id(&f["face"]), len(&f["positions"]) / 3, edges)
            })
            .collect()
    };
    let count =
        |inspection: &DebugInspection, label: &str| -> u64 { field(inspection, label).parse().expect("a count") };
    let mut points_at = Vec::new();
    for (quality, text) in [(COARSE, "chord 1 mm"), (DEFAULT, "chord 0.01 mm")] {
        let (_, header, _) = ui.send_raw(RequestBody::Refresh { quality });
        let faces = sent(&header);
        assert_eq!(faces.len(), 3, "every face again, at the new quality");
        for (face, points, edges) in &faces {
            let of_face = inspected(&mut ui, *face);
            assert_eq!(count(&of_face, "mesh points"), *points, "the mesh sent");
            assert!(field(&of_face, "mesh quality").starts_with(text));
            for (edge, on_edge) in edges {
                let of_edge = inspected(&mut ui, *edge);
                assert_eq!(
                    count(&of_edge, "mesh samples"),
                    *on_edge,
                    "the samples the face is meshed with"
                );
                assert!(field(&of_edge, "mesh quality").starts_with(text));
            }
        }
        points_at.push(faces.iter().map(|(_, points, _)| *points).sum::<u64>());
    }
    assert!(
        points_at[0] < points_at[1],
        "the finer refresh has more points: {points_at:?}"
    );
}

/// The default quality of the kernel, as a request names it.
const DEFAULT: MeshQualityView = MeshQualityView {
    chord: crate::DISPLAY_CHORD,
    angle: crate::DISPLAY_ANGLE,
};

/// A quality between [`DEFAULT`] and [`COARSE`].
const MIDDLE: MeshQualityView = MeshQualityView {
    chord: 0.1,
    angle: crate::DISPLAY_ANGLE,
};

/// Sends a request in a recording of its spans: the header of the reply, and for every tessellation the request made,
/// in order, the evaluations of surfaces it took. A tessellation that takes none tessellated no face anew.
fn tessellations(ui: &mut Ui, body: RequestBody) -> (serde_json::Value, Vec<u64>) {
    let ((_, header, _), record) = Trace::record(TraceLevel::Spans, "request".to_string(), monotonic_clock, || {
        ui.send_raw(body)
    });
    let record = record.expect("a recording at the level of spans");
    let evaluations = record
        .entries
        .iter()
        .filter_map(|e| match &e.item {
            TraceItem::End(Span::Tessellation, counters) => Some(counters.get(Counter::SurfaceEvaluations)),
            _ => None,
        })
        .collect();
    (header, evaluations)
}

/// The spec of the fillet of [`rounded_block`] with the radius `size`.
fn with_radius(part: &PartView, size: f64) -> FeatureSpec {
    let mut spec = part.features[2].spec.clone();
    let FeatureSpec::Fillet { sets, .. } = &mut spec else {
        panic!("the fillet of the block");
    };
    sets[0].size = size;
    spec
}

#[test]
fn a_confirmed_preview_gives_the_part_the_edit_alone_gives_and_tessellates_nothing_again() {
    let saved = |ui: &mut Ui| match ui.send(RequestBody::SavePart) {
        ReplyBody::PartFile { content } => content,
        other => panic!("not a file: {other:?}"),
    };
    let edited = |ui: &mut Ui, size| {
        let (fillet, _) = rounded_block(ui);
        let (view, _) = part(ui.send(RequestBody::EndPreview));
        FeatureEdit::Replace {
            feature: fillet,
            spec: with_radius(&view, size),
            expressions: Vec::new(),
        }
    };
    let mut alone = Ui::new();
    let edit = edited(&mut alone, 3.0);
    let (_, made) = tessellations(&mut alone, RequestBody::Edit { edit, quality: None });
    assert!(
        made.iter().sum::<u64>() > 0,
        "the edit alone tessellates the changed faces"
    );

    let mut ui = Ui::new();
    let edit = edited(&mut ui, 3.0);
    let (_, views, _) = previewed(ui.send(RequestBody::Preview {
        edit: edit.clone(),
        quality: None,
    }));
    let shown = views[0].bodies.clone();
    ui.send(RequestBody::EndPreview);
    let (header, made) = tessellations(&mut ui, RequestBody::Edit { edit, quality: None });
    assert_eq!(made, [0], "the meshes of the preview are taken over");
    let main = &header["result"]["body"]["views"][0];
    assert_eq!(main["kind"], "Main");
    assert_eq!(
        main["bodies"],
        serde_json::to_value(&shown).expect("serializes"),
        "the bodies and faces the preview showed"
    );
    assert_eq!(saved(&mut ui), saved(&mut alone), "the same part, with the same names");
}

#[test]
fn a_confirmed_preview_that_failed_fails_with_the_same_error() {
    // Half the width of the block is 5: no round of 50 fits.
    const TOO_LARGE: f64 = 50.0;
    let mut ui = Ui::new();
    let (fillet, _) = rounded_block(&mut ui);
    let (view, _) = part(ui.send(RequestBody::EndPreview));
    let edit = FeatureEdit::Replace {
        feature: fillet,
        spec: with_radius(&view, TOO_LARGE),
        expressions: Vec::new(),
    };
    let (shown, ..) = previewed(ui.send(RequestBody::Preview {
        edit: edit.clone(),
        quality: None,
    }));
    assert!(matches!(shown.features[2].status, FeatureStatus::Failed { .. }));
    ui.send(RequestBody::EndPreview);
    let (applied, _) = part(ui.send(RequestBody::Edit { edit, quality: None }));
    assert_eq!(applied.features[2].status, shown.features[2].status);
}

#[test]
fn opening_a_sketch_borrows_the_main_meshes_but_sends_every_face_of_the_new_base() {
    let mut ui = Ui::new();
    cylinder(&mut ui);
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base {
                    plane: BasePlane::Right,
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = inserted.features.last().expect("the new sketch").name;
    let (opened, made) = tessellations(&mut ui, RequestBody::OpenSketch { feature, quality: None });
    assert_eq!(made, [0], "the cylinder has already been tessellated");
    assert_eq!(
        triangle_counts(&opened).len(),
        3,
        "the base view still needs its own meshes"
    );
    let (_, made) = tessellations(&mut ui, RequestBody::Refresh { quality: COARSE });
    assert!(made[0] > 0, "the main view has no coarse level");
    assert_eq!(made[1], 0, "the base view reuses the coarse meshes just computed");
}

#[test]
fn two_qualities_of_one_state_are_two_tessellations_and_switching_back_tessellates_nothing() {
    let mut ui = Ui::new();
    cylinder(&mut ui);
    let (coarse, made) = tessellations(&mut ui, RequestBody::Refresh { quality: COARSE });
    assert_eq!(made.len(), 1);
    assert!(made[0] > 0, "the first coarse view is a tessellation of its own");
    assert_eq!(triangle_counts(&coarse).len(), 3);
    for quality in [DEFAULT, COARSE] {
        let (back, made) = tessellations(&mut ui, RequestBody::Refresh { quality });
        assert_eq!(made, [0], "the view keeps both qualities: {quality:?}");
        assert_eq!(
            triangle_counts(&back).len(),
            3,
            "every face, since the UI holds the meshes of the other quality"
        );
    }
    let (same, made) = tessellations(&mut ui, RequestBody::Refresh { quality: COARSE });
    assert_eq!(made, [0]);
    assert!(
        triangle_counts(&same).is_empty(),
        "the UI holds every mesh of this quality"
    );
}

#[test]
fn a_third_quality_pushes_out_the_one_used_longest_ago() {
    let mut ui = Ui::new();
    cylinder(&mut ui);
    // Used last first: the default.
    let made = |ui: &mut Ui, quality| tessellations(ui, RequestBody::Refresh { quality }).1[0];
    assert!(made(&mut ui, COARSE) > 0, "coarse, default");
    assert!(made(&mut ui, MIDDLE) > 0, "middle, coarse; the default is pushed out");
    assert_eq!(
        made(&mut ui, COARSE),
        0,
        "coarse, middle: switching between the two used last"
    );
    assert_eq!(made(&mut ui, MIDDLE), 0, "middle, coarse");
    assert!(
        made(&mut ui, DEFAULT) > 0,
        "default, middle: the default was pushed out"
    );
    assert!(
        made(&mut ui, COARSE) > 0,
        "coarse, default: the coarse quality was pushed out"
    );
}

#[test]
fn the_next_state_at_a_kept_quality_is_tessellated_from_the_last_state_at_it() {
    let mut ui = Ui::new();
    let region = cylinder(&mut ui);
    tessellations(&mut ui, RequestBody::Refresh { quality: COARSE });
    // A block beside the cylinder, as a body of its own: only its faces are new.
    let (added, made) = tessellations(
        &mut ui,
        RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec: blind(vec![region], 5.0),
                expressions: Vec::new(),
            },
            quality: Some(COARSE),
        },
    );
    assert_eq!(made.len(), 1);
    assert_eq!(
        triangle_counts(&added).len(),
        6,
        "the faces of the block, not those of the cylinder"
    );
    // The default quality was used before the coarse one: the block is new to it, the cylinder is not.
    let (fine, made) = tessellations(&mut ui, RequestBody::Undo { quality: None });
    assert_eq!(made, [0], "the cylinder at the default quality, as kept");
    assert_eq!(triangle_counts(&fine).len(), 3, "the UI held the coarse meshes");
}

#[test]
fn a_refresh_while_a_sketch_is_open_sends_its_base_view_as_well() {
    let mut ui = Ui::new();
    let (_, drawn) = rectangle_on_top(&mut ui);
    ui.send(RequestBody::OpenSketch {
        feature: drawn.feature,
        quality: None,
    });
    let ReplyBody::Views { views } = ui.send(RequestBody::Refresh { quality: COARSE }) else {
        panic!("views")
    };
    let kinds: Vec<ViewKind> = views.iter().map(|v| v.kind).collect();
    assert_eq!(kinds, [ViewKind::Main, ViewKind::Base]);
}

#[test]
fn a_rectangle_revolves_about_its_side_into_a_cylinder_and_survives_the_file() {
    let mut ui = Ui::new();
    let (region, drawn) = rectangle_on_top(&mut ui);
    let revolve = |axis: Option<NameId>| full_turn(region, axis);
    assert!(matches!(
        ui.refused(RequestBody::Edit {
            edit: FeatureEdit::Insert { spec: revolve(None), expressions: Vec::new() },
            quality: None,
        }),
        RequestError::BadRequest { detail } if detail == "a revolution turns about an axis"
    ));
    let axis = line_at_x(&drawn, 0.0);
    let (revolved, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: revolve(Some(axis)),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(revolved.features[1].status, FeatureStatus::Ok);
    assert_eq!(revolved.features[1].spec, revolve(Some(axis)));
    let bodies = &views[0].bodies;
    assert_eq!(bodies.len(), 1);
    // A full turn of the rectangle about its side: the cylinder's mantle and its two caps.
    assert_eq!(bodies[0].faces.len(), 3);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (opened, views) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[1].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies[0].faces.len(), 3);
}

#[test]
fn a_rectangle_swept_along_a_line_of_another_sketch_is_a_block_and_survives_the_file() {
    swept_through_the_file(0.0, None, SweepOrientation::FollowsPath);
}

#[test]
fn a_twisted_sweep_survives_the_file_with_its_twist() {
    swept_through_the_file(0.7, None, SweepOrientation::FollowsPath);
}

#[test]
fn a_sweep_with_a_direction_chosen_survives_the_file_with_it() {
    // The line has a direction of its own and keeps it; the one chosen is kept for curves in space.
    swept_through_the_file(
        0.0,
        Some(AxisChoice::Base { axis: BaseAxis::Z }),
        SweepOrientation::FollowsPath,
    );
}

/// A rectangle swept along a line of another sketch with the twist `twist` and the direction `direction`, moved as
/// `orientation` says: a block of six faces, saved and opened again with the same spec. Returns the file.
fn swept_through_the_file(twist: f64, direction: Option<AxisChoice>, orientation: SweepOrientation) -> String {
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let (with_path, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base {
                    plane: BasePlane::Front,
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    ui.send(RequestBody::OpenSketch {
        feature: with_path.features[1].name,
        quality: None,
    });
    // A line from the origin, which lies in the plane of the profile, perpendicular to it.
    let (path, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [0.0, 0.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [0.0, 15.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: created(0),
                    end: created(1),
                },
                construction: false,
            },
        ],
    }));
    ui.send(RequestBody::FinishSketch { quality: None });
    let sweep = FeatureSpec::Sweep {
        profile: vec![region],
        path: vec![path.entities[0].name],
        twist,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
        direction,
        orientation,
    };
    let (swept, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: sweep.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(swept.features[2].status, FeatureStatus::Ok);
    assert_eq!(swept.features[2].spec, sweep);
    assert_eq!(views[0].bodies.len(), 1);
    assert_eq!(views[0].bodies[0].faces.len(), 6);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    assert_eq!(file["features"][2]["spec"]["twist"], serde_json::json!(twist));
    assert_eq!(!file["features"][2]["spec"]["direction"].is_null(), direction.is_some());
    let (opened, views) = part(Ui::new().send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert_eq!(opened.features[2].status, FeatureStatus::Ok);
    let FeatureSpec::Sweep {
        twist: reopened,
        direction: chosen,
        orientation: moved,
        ..
    } = &opened.features[2].spec
    else {
        panic!("a sweep")
    };
    assert_eq!((*reopened, *moved), (twist, orientation));
    assert_eq!(
        *chosen, direction,
        "a base axis names nothing, so the sessions agree on it"
    );
    assert_eq!(views[0].bodies[0].faces.len(), 6);
    content
}

#[test]
fn a_sweep_that_keeps_the_direction_of_its_profile_survives_the_file_and_a_file_without_the_choice_turns_it() {
    let content = swept_through_the_file(0.0, None, SweepOrientation::Kept);
    let mut file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    let spec = file["features"][2]["spec"].as_object_mut().expect("the sweep");
    assert_eq!(spec.remove("orientation"), Some(serde_json::json!("kept")));
    let content = file.to_string();
    let (opened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[2].status, FeatureStatus::Ok);
    assert!(matches!(
        opened.features[2].spec,
        FeatureSpec::Sweep {
            orientation: SweepOrientation::FollowsPath,
            ..
        }
    ));
}

#[test]
fn the_names_of_an_edit_include_every_field_that_refers_to_an_object() {
    use crate::features::names_in_edit;
    let n = NameId;
    let extrude = FeatureEdit::Replace {
        feature: n(1),
        spec: FeatureSpec::Extrude {
            profile: vec![n(2), n(3)],
            extent: ExtrudeExtent::TwoSides {
                first: EndCondition::UpToVertex {
                    vertex: n(4),
                    offset: 0.0,
                },
                second: EndCondition::Blind { length: 5.0 },
            },
            flip: false,
            second_draft: None,
            direction: None,
            draft: None,
            start: ExtrudeStart::Sketch,
            result: ProfileResult::Solid {
                operation: ToolOperation::Remove {
                    scope: vec![n(5), n(2)],
                },
            },
        },
        expressions: Vec::new(),
    };
    assert_eq!(
        names_in_edit(&extrude),
        [1, 2, 3, 4, 5].map(n),
        "each once, in the order of the fields"
    );
    let up_to = FeatureEdit::Insert {
        spec: FeatureSpec::Extrude {
            profile: vec![n(2)],
            extent: ExtrudeExtent::TwoSides {
                first: EndCondition::UpToFace {
                    face: PlaneChoice::On { reference: n(10) },
                    offset: 0.0,
                },
                second: EndCondition::UpToBody {
                    body: n(11),
                    offset: 0.0,
                },
            },
            flip: false,
            second_draft: None,
            direction: None,
            draft: None,
            start: ExtrudeStart::Sketch,
            result: ProfileResult::Solid {
                operation: ToolOperation::NewBody,
            },
        },
        expressions: Vec::new(),
    };
    assert_eq!(
        names_in_edit(&up_to),
        [2, 10, 11].map(n),
        "the face and the body of the ends"
    );
    let new_body = FeatureEdit::Insert {
        spec: blind(vec![n(6)], 1.0),
        expressions: Vec::new(),
    };
    assert_eq!(names_in_edit(&new_body), vec![n(6)]);
    let subtract = FeatureEdit::Insert {
        spec: FeatureSpec::Boolean {
            operation: BooleanOperation::Subtract {
                targets: vec![n(7)],
                tools: vec![n(8), n(9)],
                keep_tools: true,
            },
        },
        expressions: Vec::new(),
    };
    assert_eq!(names_in_edit(&subtract), [7, 8, 9].map(n));
    let mirror = |plane: PlaneChoice| FeatureEdit::Insert {
        spec: FeatureSpec::Mirror {
            plane,
            seed: bodies_seed(vec![n(7), n(8)], true),
            propagate: false,
        },
        expressions: Vec::new(),
    };
    assert_eq!(
        names_in_edit(&mirror(PlaneChoice::On { reference: n(5) })),
        [5, 7, 8].map(n),
        "the plane, then the bodies"
    );
    let pattern = FeatureEdit::Insert {
        spec: FeatureSpec::LinearPattern {
            seed: bodies_seed(vec![n(7)], false),
            first: LinearDirection {
                direction: AxisChoice::On { reference: n(5) },
                flip: false,
                spacing: 1.0,
                count: 2,
                up_to: None,
                increment: 0.0,
                vary_sketch: false,
            },
            second: Some(LinearDirection {
                direction: AxisChoice::Base { axis: BaseAxis::X },
                flip: false,
                spacing: 1.0,
                count: 2,
                up_to: None,
                increment: 0.0,
                vary_sketch: false,
            }),
            seed_only: false,
            skip: Vec::new(),
            propagate: false,
            vary: Vary::default(),
        },
        expressions: Vec::new(),
    };
    assert_eq!(
        names_in_edit(&pattern),
        [5, 7].map(n),
        "the directions, then the bodies"
    );
    let on_base = mirror(PlaneChoice::Base {
        plane: BasePlane::Front,
    });
    assert_eq!(names_in_edit(&on_base), [7, 8].map(n), "a base plane is no name");
    assert!(names_in_edit(&FeatureEdit::SetRollback { position: 0 }).is_empty());
}

/// A sketch on Top as a user drew it: a horizontal line, a line at 70° to it and a vertical line, joined by an arc of
/// radius about 21.12 tangent to both slanted sides. The arc ends on the vertical line at the height of its center.
const ARC_ENDING_AT_THE_HEIGHT_OF_ITS_CENTER: &str = "{\"format\":\"purrametric-part\",\"version\":1,\"names\":[{\"type\":\"numbered\",\"owner\":null,\"kind\":1,\"number\":\
     1},{\"type\":\"numbered\",\"owner\":0,\"kind\":51,\"number\":1},{\"type\":\"numbered\",\"owner\":0,\"kind\":51,\"number\
     \":2},{\"type\":\"numbered\",\"owner\":0,\"kind\":51,\"number\":3},{\"type\":\"numbered\",\"owner\":0,\"kind\":51,\"numb\
     er\":4},{\"type\":\"numbered\",\"owner\":0,\"kind\":51,\"number\":5},{\"type\":\"numbered\",\"owner\":0,\"kind\":25,\"nu\
     mber\":1},{\"type\":\"numbered\",\"owner\":0,\"kind\":25,\"number\":2},{\"type\":\"numbered\",\"owner\":0,\"kind\":53,\"\
     number\":1},{\"type\":\"numbered\",\"owner\":0,\"kind\":25,\"number\":3},{\"type\":\"numbered\",\"owner\":0,\"kind\":27\
     ,\"number\":1},{\"type\":\"numbered\",\"owner\":0,\"kind\":52,\"number\":1},{\"type\":\"numbered\",\"owner\":0,\"kind\":\
     52,\"number\":2},{\"type\":\"numbered\",\"owner\":0,\"kind\":52,\"number\":3},{\"type\":\"numbered\",\"owner\":0,\"kind\
     \":52,\"number\":4},{\"type\":\"numbered\",\"owner\":0,\"kind\":52,\"number\":5},{\"type\":\"numbered\",\"owner\":0,\"ki\
     nd\":52,\"number\":6},{\"type\":\"numbered\",\"owner\":0,\"kind\":52,\"number\":7}],\"groups\":[],\"counters\":[{\"kin\
     d\":1,\"next\":2}],\"features\":[{\"type\":\"sketch\",\"name\":0,\"suppressed\":false,\"hidden\":false,\"placement\":\
     {\"type\":\"base\",\"plane\":\"Top\"},\"flip\":false,\"sketch\":{\"counters\":[{\"kind\":25,\"next\":4},{\"kind\":27,\"ne\
     xt\":2},{\"kind\":51,\"next\":6},{\"kind\":52,\"next\":8}],\"nextPiece\":1,\"points\":[{\"name\":1,\"position\":[-40.\
     973395302478,107.22471511854047]},{\"name\":2,\"position\":[-79.99999999366175,1.7086861902942798e-8]},{\
     \"name\":3,\"position\":[5.814003433661929e-9,100.00000002088652]},{\"name\":4,\"position\":[-21.12365374837\
     5983,100.00000002125913]},{\"name\":5,\"position\":[-17.455569762188095,120.80273801104511]}],\"entities\"\
     :[{\"name\":6,\"geometry\":{\"type\":\"line\",\"start\":1,\"end\":2},\"construction\":false},{\"name\":7,\"geometry\":\
     {\"type\":\"line\",\"start\":2,\"end\":8},\"construction\":false},{\"name\":9,\"geometry\":{\"type\":\"line\",\"start\":\
     8,\"end\":3},\"construction\":false},{\"name\":10,\"geometry\":{\"type\":\"arc\",\"center\":4,\"start\":1,\"mid\":5,\"e\
     nd\":3},\"construction\":false}],\"constraints\":[{\"name\":11,\"condition\":{\"type\":\"horizontalLine\",\"line\":\
     7}},{\"name\":12,\"condition\":{\"type\":\"verticalLine\",\"line\":9}},{\"name\":13,\"condition\":{\"type\":\"tangent\
     \",\"curveA\":6,\"curveB\":10}},{\"name\":14,\"condition\":{\"type\":\"tangent\",\"curveA\":9,\"curveB\":10}},{\"name\"\
     :15,\"condition\":{\"type\":\"pointLineDistance\",\"point\":4,\"line\":7,\"value\":100.0},\"label\":[80.8146298909\
     2195,7.432176915802046]},{\"name\":16,\"condition\":{\"type\":\"angle\",\"lineA\":6,\"lineB\":7,\"value\":1.221730\
     4763960306,\"supplementary\":true},\"label\":[44.09980111571291,26.240081370466815]},{\"name\":17,\"conditi\
     on\":{\"type\":\"horizontalDistance\",\"a\":2,\"b\":8,\"value\":80.0},\"label\":[8.070027336894064,-36.8000515051\
     55885]}]}}],\"rollback\":1}";

/// Opens [`ARC_ENDING_AT_THE_HEIGHT_OF_ITS_CENTER`] and its sketch; returns the session and the center of the arc.
fn arc_ending_at_the_height_of_its_center() -> (Ui, SketchPointView) {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (view, _) = part(ui.send(RequestBody::OpenPart {
        content: ARC_ENDING_AT_THE_HEIGHT_OF_ITS_CENTER.to_string(),
        quality: None,
    }));
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: view.features[0].name,
        quality: None,
    }));
    assert_eq!(opened.regions.len(), 1, "the profile");
    let center = opened
        .points
        .iter()
        .find(|p| (p.position[0] + 21.12).abs() < 0.01 && (p.position[1] - 100.0).abs() < 0.01)
        .expect("the center of the arc")
        .clone();
    (ui, center)
}

/// Adds a circle of `radius` around `center` and returns the sketch and the circle.
fn concentric_circle(ui: &mut Ui, center: &SketchPointView, radius: f64) -> (SketchView, NameId) {
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddEntity {
            geometry: EntitySpec::Circle {
                center: SketchRef::Name { name: center.name },
                radius,
            },
            construction: false,
        }],
    }));
    let circle = drawn.created[0][0];
    (drawn, circle)
}

#[test]
fn a_circle_concentric_to_an_arc_ending_at_the_height_of_its_center_is_a_hole_of_the_profile() {
    // Bug report 2026-10-27-165910: the middle of the circle lies at the height of the arc's end, so the ray of the
    // containment test met a node, and the circle had no other edge to try.
    let (mut ui, center) = arc_ending_at_the_height_of_its_center();
    let (drawn, _) = concentric_circle(&mut ui, &center, 10.0);
    assert_eq!(drawn.regions.len(), 2, "the profile with a hole and the disc");
}

#[test]
fn a_concentric_circle_dragged_smaller_than_the_arc_becomes_a_hole_of_the_profile() {
    // Bug report 2026-10-27-165958: the circle, drawn larger than the arc, dragged through the arc's radius.
    let (mut ui, center) = arc_ending_at_the_height_of_its_center();
    let start = 50.580525256814134;
    let (_, circle) = concentric_circle(&mut ui, &center, start);
    let [x, y, _] = center.position;
    for radius in [40.0, 30.0, 21.2, 21.12, 21.0, 15.0, 5.0] {
        sketch(ui.send(RequestBody::DragSketchEntity {
            entity: circle,
            grab: [x + start, y, 0.0],
            target: [x + radius, y, 0.0],
            sight: None,
        }));
    }
    let (ended, _) = sketch(ui.send(RequestBody::EndDrag { ops: Vec::new() }));
    assert_eq!(ended.regions.len(), 2, "the profile with a hole and the disc");
}

/// A block of height 10 (Sketch 1, Extrude 1) and a second one of height 5 below it from the same region (Extrude 2),
/// then a sketch on the end face of Extrude `on` (Sketch 2); returns the sketch, the second extrusion and the end
/// faces of both extrusions.
fn sketch_on_a_stack(ui: &mut Ui, on: usize) -> (NameId, NameId, [NameId; 2]) {
    let (region, _, first) = block(ui, 10.0);
    let (_, second) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Extrude {
                profile: vec![region],
                extent: ExtrudeExtent::OneSide {
                    end: EndCondition::Blind { length: 5.0 },
                },
                flip: true,
                second_draft: None,
                direction: None,
                draft: None,
                start: ExtrudeStart::Sketch,
                result: ProfileResult::Solid {
                    operation: ToolOperation::NewBody,
                },
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let end = |ui: &Ui, views: &[ModelView], extrude: u32| {
        views[0]
            .faces
            .iter()
            .map(|f| f.face)
            .find(|&f| ui.text(f).starts_with(&format!("Extrude {extrude} · End(")))
            .expect("the end face of the extrusion")
    };
    let ends = [end(ui, &first, 1), end(ui, &second, 2)];
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::On {
                    reference: ends[on - 1],
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(inserted.features[3].status, FeatureStatus::Ok);
    (inserted.features[3].name, inserted.features[2].name, ends)
}

/// The code and the numbers of the error of a failed feature.
fn failure(status: &FeatureStatus) -> (&str, &[f64]) {
    let FeatureStatus::Failed { error } = status else {
        panic!("the feature fails: {status:?}");
    };
    (&error.code, &error.numbers)
}

#[test]
fn a_sketch_whose_derivation_lost_its_source_opens_on_its_face_to_be_repaired() {
    let mut ui = Ui::new();
    let (sketch_feature, second, ends) = sketch_on_a_stack(&mut ui, 1);
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: sketch_feature,
        quality: None,
    }));
    assert_eq!(opened.frame.origin, [0.0, 0.0, 10.0]);
    let (converted, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::Derive {
            kind: pm_protocol::sketch::DerivationKindSpec::Convert,
            sources: vec![ends[1]],
            construction: false,
        }],
    }));
    assert_eq!(converted.entities.len(), 4);
    let (finished, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert_eq!(finished.features[3].status, FeatureStatus::Ok);
    // Without the second block the face of the sketch is still there, the source of its derivation is not.
    let (removed, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Remove { feature: second },
        quality: None,
    }));
    assert_eq!(failure(&removed.features[2].status), ("Reference.Lost", &[1.0][..]));
    // It opens as it was stored, in the frame of its face, and the user removes the derivation.
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: sketch_feature,
        quality: None,
    }));
    assert_eq!(opened.frame.origin, [0.0, 0.0, 10.0]);
    assert_eq!(opened.frame.x, [1.0, 0.0, 0.0]);
    assert_eq!(opened.entities.len(), 4);
    assert_eq!(opened.derivations.len(), 1);
    let (repaired, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::RemoveDerivation {
            derivation: SketchRef::Name {
                name: opened.derivations[0].name,
            },
        }],
    }));
    assert!(repaired.entities.is_empty());
    let (finished, _) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert_eq!(finished.features[2].status, FeatureStatus::Ok);
}

#[test]
fn a_sketch_whose_face_is_lost_is_refused_until_it_is_placed_again() {
    let mut ui = Ui::new();
    let (sketch_feature, second, ends) = sketch_on_a_stack(&mut ui, 2);
    let (removed, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Remove { feature: second },
        quality: None,
    }));
    assert_eq!(failure(&removed.features[2].status), ("Reference.Lost", &[0.0][..]));
    assert_eq!(
        ui.refused(RequestBody::OpenSketch {
            feature: sketch_feature,
            quality: None,
        }),
        RequestError::WrongState {
            code: "SketchPlaced".to_string(),
        }
    );
    // On the page of the feature the user places it on a face that is there.
    let (placed, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: sketch_feature,
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::On { reference: ends[0] },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(placed.features[2].status, FeatureStatus::Ok);
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: sketch_feature,
        quality: None,
    }));
    assert_eq!(opened.frame.origin, [0.0, 0.0, 10.0]);
}

/// The spec of a construction plane offset by `distance` from `base`, along its normal.
fn offset_plane(base: PlaneChoice, distance: f64, flip: bool) -> FeatureSpec {
    FeatureSpec::Plane {
        definition: PlaneDefinition::Offset {
            base,
            distance,
            reverse: false,
        },
        flip,
    }
}

#[test]
fn the_preview_of_a_hidden_plane_shows_the_plane_while_it_is_edited() {
    // A plane 10 before the front plane with a sketch on it: the sketch consumes the plane, and the model hides it.
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let front = PlaneChoice::Base {
        plane: BasePlane::Front,
    };
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: offset_plane(front, 10.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let plane = inserted.features[0].name;
    let (with_sketch, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::On { reference: plane },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert!(with_sketch.features[0].hidden);
    assert!(views[0].planes.is_empty(), "the model hides the consumed plane");

    // Edited, the plane is what the user changes: its preview shows it where the edit puts it, and the part keeps
    // it hidden.
    let (edited, views, parameters) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: plane,
            spec: offset_plane(front, 12.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert!(edited.features[0].hidden, "the part keeps the plane hidden");
    assert_eq!(views[0].kind, ViewKind::Preview);
    assert_eq!(views[0].planes.len(), 1);
    assert_eq!(views[0].planes[0].name, plane);
    assert_eq!(views[0].planes[0].frame.origin, [0.0, -12.0, 0.0]);
    assert_eq!(parameters[0].parameter, FeatureParameter::Distance);

    // Another feature edited, which does not lie on the plane: the plane stays hidden in its views, and the new one
    // is shown.
    let (other, views, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: offset_plane(front, 3.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let new = other.features[2].name;
    assert_eq!(views[0].planes.iter().map(|p| p.name).collect::<Vec<_>>(), [new]);

    let (ended, views) = part(ui.send(RequestBody::EndPreview));
    assert!(ended.features[0].hidden);
    assert!(views.is_empty(), "ending the preview leaves the main view as it was");
}

/// The ways to make a plane of `picks` in the input of `feature`, at the distance 7 and the angle 0.5 where they have
/// one.
fn plane_ways(ui: &mut Ui, feature: Option<NameId>, picks: Vec<PlanePick>) -> Vec<PlaneDefinition> {
    let request = RequestBody::PlaneWays {
        feature,
        picks,
        distance: 7.0,
        angle: 0.5,
    };
    match ui.send(request) {
        ReplyBody::PlaneWays { ways } => ways,
        other => panic!("not the ways: {other:?}"),
    }
}

#[test]
fn the_ways_to_make_a_plane_of_picked_objects_can_be_inserted_as_they_are() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    let on = |reference: NameId| PlanePick::On { reference };
    let ways = plane_ways(&mut ui, None, vec![on(lid)]);
    assert_eq!(
        ways,
        [PlaneDefinition::Offset {
            base: PlaneChoice::On { reference: lid },
            distance: 7.0,
            reverse: false
        }]
    );
    let edge = &views[0].faces[0].edges[0];
    let ways = plane_ways(&mut ui, None, vec![on(edge.edge), PlanePick::Origin]);
    assert!(!ways.is_empty());
    for definition in ways {
        let (inserted, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec: FeatureSpec::Plane {
                    definition: definition.clone(),
                    flip: false,
                },
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let made = inserted.features.last().expect("the plane");
        assert_eq!(made.status, FeatureStatus::Ok);
        assert!(matches!(&made.spec, FeatureSpec::Plane { definition: held, .. } if *held == definition));
    }
    assert_eq!(plane_ways(&mut ui, None, vec![PlanePick::Origin]), []);
    assert_eq!(plane_ways(&mut ui, None, Vec::new()), []);
}

#[test]
fn the_objects_picked_for_a_plane_are_those_of_its_input_each_once() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    let top = PlanePick::Base { plane: BasePlane::Top };
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: offset_plane(PlaneChoice::On { reference: lid }, 3.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let plane = inserted.features[2].name;
    let on = |reference: NameId| PlanePick::On { reference };
    // A plane is not in its own input, but in that of the next one.
    assert_eq!(plane_ways(&mut ui, None, vec![on(plane), top]).len(), 1);
    assert_eq!(plane_ways(&mut ui, Some(plane), vec![on(lid), top]).len(), 1);
    let ask = |feature: Option<NameId>, picks: Vec<PlanePick>| RequestBody::PlaneWays {
        feature,
        picks,
        distance: 7.0,
        angle: 0.5,
    };
    let RequestError::Refused { error } = ui.refused(ask(Some(plane), vec![on(plane)])) else {
        panic!("the plane is not in its own input");
    };
    assert_eq!(error.code, "Reference.NotInInput");
    assert!(matches!(
        ui.refused(ask(None, vec![top, top])),
        RequestError::BadRequest { .. }
    ));
    assert!(matches!(
        ui.refused(ask(Some(lid), vec![top])),
        RequestError::BadRequest { .. }
    ));
}

#[test]
fn a_plane_offset_from_a_face_is_drawn_about_the_face_and_its_distance_with_it() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    let (_, views, parameters) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: offset_plane(PlaneChoice::On { reference: lid }, 3.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let shown = views[0].planes[0];
    assert_eq!(
        shown.frame.origin,
        [0.0, 0.0, 13.0],
        "the frame stays at the foot of the origin"
    );
    let place = shown.place.expect("a face has a place");
    let ParameterGeometryView::Linear { frame, .. } = parameters[0].geometry else {
        panic!("a distance is a length: {parameters:?}");
    };
    let middle = |x: f64, y: f64| pm_numerics::Vec3::new(10.0, 5.0, 0.0).dist(pm_numerics::Vec3::new(x, y, 0.0));
    assert!(middle(place.centre[0], place.centre[1]) < 1e-9, "{place:?}");
    assert!((place.centre[2] - 13.0).abs() < 1e-9 && (place.reach - pm_numerics::sqrt(125.0)).abs() < 1e-9);
    assert!(middle(frame.origin[0], frame.origin[1]) < 1e-9, "{frame:?}");
    // A plane offset from a base plane is drawn as the base plane is.
    let (_, views, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: offset_plane(PlaneChoice::Base { plane: BasePlane::Top }, 3.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(views[0].planes[0].place, None);
}

#[test]
fn a_plane_offset_from_front_carries_a_sketch_that_extrudes_hides_and_is_saved() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let front = PlaneChoice::Base {
        plane: BasePlane::Front,
    };
    let (inserted, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: offset_plane(front, 10.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let plane = inserted.features[0].name;
    assert_eq!(inserted.features[0].spec, offset_plane(front, 10.0, false));
    assert_eq!(inserted.features[0].status, FeatureStatus::Ok);
    assert_eq!(ui.text(plane), "Plane 1");
    assert_eq!(views[0].planes.len(), 1);
    assert_eq!(views[0].planes[0].name, plane);
    assert_eq!(views[0].planes[0].frame.origin, [0.0, -10.0, 0.0]);
    assert_eq!(views[0].planes[0].frame.z, [0.0, -1.0, 0.0]);

    let (previewed, _, parameters) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: plane,
            spec: offset_plane(front, 12.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(previewed.features[0].status, FeatureStatus::Ok);
    assert_eq!(parameters.len(), 1);
    assert_eq!(parameters[0].parameter, FeatureParameter::Distance);
    ui.send(RequestBody::EndPreview);

    let on_plane = PlaneChoice::On { reference: plane };
    let (with_sketch, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: on_plane,
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let sketch_feature = with_sketch.features[1].name;
    assert_eq!(with_sketch.features[1].status, FeatureStatus::Ok);
    assert!(
        with_sketch.features[0].hidden,
        "the sketch consumes the plane it lies on"
    );
    assert_eq!(with_sketch.features[0].consumed_by, Some(sketch_feature));
    sketch(ui.send(RequestBody::OpenSketch {
        feature: sketch_feature,
        quality: None,
    }));
    ui.send(RequestBody::EditSketch {
        ops: rectangle(4.0, 2.0),
    });
    let (_, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert_eq!(views[0].sketches[0].frame.origin, [0.0, -10.0, 0.0]);
    let region = views[0].sketches[0].regions[0].name;
    let (extruded, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 5.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(extruded.features[2].status, FeatureStatus::Ok);
    assert_eq!(extruded.features[1].consumed_by, Some(extruded.features[2].name));
    assert!(extruded.features[1].hidden, "the extrusion consumes the sketch");
    assert_eq!(views[0].bodies.len(), 1);

    let hide = |hidden| RequestBody::Edit {
        edit: FeatureEdit::Hide { feature: plane, hidden },
        quality: None,
    };
    show(&mut ui, sketch_feature);
    let (_, views) = part(ui.send(hide(false)));
    assert_eq!(views[0].planes.len(), 1, "a consumed plane can be shown again");
    let (hidden, views) = part(ui.send(hide(true)));
    assert!(hidden.features[0].hidden && !hidden.features[1].hidden);
    assert!(views[0].planes.is_empty(), "a hidden plane leaves the view");
    assert_eq!(views[0].sketches.len(), 1, "the sketch on it stays");
    assert!(views[0].faces.is_empty(), "hiding regenerates nothing");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (opened, views) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert!(opened.features[0].hidden);
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert!(views[0].planes.is_empty());
    assert_eq!(views[0].bodies.len(), 1);
    let ReplyBody::PartFile { content: again } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(again, content, "the file reads back as it was written");

    let (shown, views) = part(ui.send(hide(false)));
    assert!(!shown.features[0].hidden);
    assert_eq!(views[0].planes.len(), 1);
}

#[test]
fn a_plane_of_every_kind_is_built_on_a_sketch_and_survives_the_file() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let top = PlaneChoice::Base { plane: BasePlane::Top };
    let front = PlaneChoice::Base {
        plane: BasePlane::Front,
    };
    let (with_sketch, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: top,
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    sketch(ui.send(RequestBody::OpenSketch {
        feature: with_sketch.features[0].name,
        quality: None,
    }));
    ui.send(RequestBody::EditSketch {
        ops: rectangle(4.0, 2.0),
    });
    let (_, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let shown = &views[0].sketches[0];
    assert!(shown.points.len() >= 3, "the view names the points of the sketch");
    let line = Some(shown.curves[0].entity);
    let on_line = line.map(|reference| AxisChoice::On { reference });
    let other_line = Some(shown.curves[1].entity);
    // The first point of a sketch is its origin; the corners follow.
    let [a, b, c] = [1, 2, 3].map(|i| PointChoice::On {
        reference: shown.points[i].point,
    });

    let definitions = [
        PlaneDefinition::ThroughPoint { base: front, point: a },
        PlaneDefinition::ThreePoints { points: [a, b, c] },
        PlaneDefinition::NormalToLine {
            line,
            point: PointChoice::Origin,
        },
        PlaneDefinition::NormalToCurve { curve: line, point: a },
        PlaneDefinition::Middle {
            of: PlaneMiddle::Planes {
                first: top,
                second: front,
                other_bisector: true,
            },
        },
        PlaneDefinition::Middle {
            of: PlaneMiddle::Line { line },
        },
        PlaneDefinition::Middle {
            of: PlaneMiddle::Points { first: a, second: b },
        },
        PlaneDefinition::AtAngle {
            line: on_line,
            from: None,
            angle: 0.5,
            reverse: false,
        },
        PlaneDefinition::AtAngle {
            line: on_line,
            from: Some(AngleFrom::Plane { plane: front }),
            angle: 0.5,
            reverse: true,
        },
        PlaneDefinition::AtAngle {
            line: on_line,
            from: Some(AngleFrom::Point { point: c }),
            angle: 0.5,
            reverse: false,
        },
        PlaneDefinition::AtAngle {
            line: on_line,
            from: other_line.map(|line| AngleFrom::Line { line }),
            angle: 0.5,
            reverse: false,
        },
        PlaneDefinition::AtAngle {
            line: Some(AxisChoice::Base { axis: BaseAxis::X }),
            from: Some(AngleFrom::Plane { plane: front }),
            angle: 0.5,
            reverse: false,
        },
    ];
    for (at, definition) in definitions.into_iter().enumerate() {
        let spec = FeatureSpec::Plane {
            definition: definition.clone(),
            flip: false,
        };
        let (inserted, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec: spec.clone(),
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let feature = &inserted.features[at + 1];
        assert_eq!(feature.spec, spec);
        assert_eq!(feature.status, FeatureStatus::Ok, "the plane {definition:?} is built");
    }

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (opened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let ReplyBody::PartFile { content: again } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(again, content, "the file reads back as it was written");
}

#[test]
fn a_construction_point_on_a_line_is_shown_carries_a_plane_hides_and_survives_the_file() {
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
    sketch(ui.send(RequestBody::OpenSketch {
        feature: with_sketch.features[0].name,
        quality: None,
    }));
    ui.send(RequestBody::EditSketch {
        ops: rectangle(4.0, 2.0),
    });
    let (_, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    let shown = &views[0].sketches[0];
    let line = shown.curves[0].entity;
    let [a, b] = [2, 3].map(|i| PointChoice::On {
        reference: shown.points[i].point,
    });
    let spec = FeatureSpec::Point {
        definition: PointDefinition::OnCurve {
            curve: Some(line),
            share: 0.5,
        },
    };
    let (inserted, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let point = inserted.features[1].name;
    assert_eq!(inserted.features[1].spec, spec);
    assert_eq!(inserted.features[1].status, FeatureStatus::Ok);
    assert_eq!(ui.text(point), "ConstructionPoint 1");
    assert_eq!(views[0].points.len(), 1);
    assert_eq!(views[0].points[0].name, point);
    let position = views[0].points[0].position;
    assert!(
        position[2].abs() < 1e-12 && (position[0].abs() + position[1].abs()) > 0.0,
        "{position:?}"
    );

    let through = FeatureSpec::Plane {
        definition: PlaneDefinition::ThreePoints {
            points: [a, b, PointChoice::On { reference: point }],
        },
        flip: false,
    };
    let (with_plane, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: through,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert!(with_plane.features.iter().all(|f| f.status == FeatureStatus::Ok));

    let (hidden, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Hide {
            feature: point,
            hidden: true,
        },
        quality: None,
    }));
    assert!(hidden.features[1].hidden);
    assert!(views[0].points.is_empty(), "a hidden point leaves the view");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (opened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert!(opened.features[1].hidden);
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let ReplyBody::PartFile { content: again } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(again, content, "the file reads back as it was written");

    let refusal = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Point {
                definition: PointDefinition::OnCurve {
                    curve: None,
                    share: 0.5,
                },
            },
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refusal, RequestError::BadRequest { .. }), "got {refusal:?}");
}

#[test]
fn a_helix_about_a_circle_is_shown_fails_on_its_size_hides_and_survives_the_file() {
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
    let helix = |circle: NameId, pitch: f64| FeatureSpec::Helix {
        circle: Some(circle),
        size: HelixSize::PitchRevolutions {
            pitch,
            revolutions: 2.5,
        },
        taper: 0.0,
        left_handed: false,
        start_angle: 0.0,
        reverse: false,
    };
    let edit = FeatureEdit::Insert {
        spec: helix(circle, 2.0),
        expressions: Vec::new(),
    };
    let ReplyBody::Previewed {
        changed_objects, views, ..
    } = ui.send(RequestBody::Preview {
        edit: edit.clone(),
        quality: None,
    })
    else {
        panic!("a preview of the Helix")
    };
    assert_eq!(changed_objects, [views[0].curves[0].name]);
    let (inserted, views) = part(ui.send(RequestBody::Edit { edit, quality: None }));
    let name = inserted.features[1].name;
    assert_eq!(inserted.features[1].spec, helix(circle, 2.0));
    assert_eq!(inserted.features[1].status, FeatureStatus::Ok);
    assert_eq!(ui.text(name), "Helix 1");
    assert_eq!(views[0].curves.len(), 1);
    assert_eq!(views[0].curves[0].name, name);
    // Half way, after one turn and a quarter: on the circle of radius 4 at a quarter turn, at half the height 5.
    let middle = views[0].curves[0].middle;
    assert!(
        (middle[0].abs() + (middle[1] - 4.0).abs() + (middle[2] - 2.5).abs()) < 1e-9,
        "{middle:?}"
    );

    let (failed, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: name,
            spec: helix(circle, 0.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[1].status else {
        panic!("a helix without a pitch fails, got {:?}", failed.features[1].status);
    };
    assert_eq!(error.code, "Parameter.HelixSize");
    part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: name,
            spec: helix(circle, 2.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));

    let (hidden, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Hide {
            feature: name,
            hidden: true,
        },
        quality: None,
    }));
    assert!(hidden.features[1].hidden);
    assert!(views[0].curves.is_empty(), "a hidden helix leaves the view");

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (reopened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert!(reopened.features[1].hidden);
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    // The same helix, its circle under the number the new session gave its name.
    let FeatureSpec::Helix {
        circle: Some(reread), ..
    } = reopened.features[1].spec
    else {
        panic!("a helix, got {:?}", reopened.features[1].spec);
    };
    assert_eq!(fresh.text(reread), ui.text(circle));
    assert_eq!(reopened.features[1].spec, helix(reread, 2.0));
    let ReplyBody::PartFile { content: again } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(again, content, "the file reads back as it was written");

    let refusal = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Helix {
                circle: None,
                size: HelixSize::HeightPitch {
                    height: 5.0,
                    pitch: 1.0,
                },
                taper: 0.0,
                left_handed: false,
                start_angle: 0.0,
                reverse: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refusal, RequestError::BadRequest { .. }), "got {refusal:?}");
}

#[test]
fn a_helix_is_taken_into_a_3d_sketch_as_it_is_and_pierces_a_planar_one() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let insert = |ui: &mut Ui, spec: FeatureSpec| {
        part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }))
        .0
    };
    let with_sketch = insert(
        &mut ui,
        FeatureSpec::Sketch {
            placement: PlaneChoice::Base { plane: BasePlane::Top },
            flip: false,
        },
    );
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
    // Two and a half turns about z, 5 high: from (4, 0, 0) to (−4, 0, 5).
    let with_helix = insert(
        &mut ui,
        FeatureSpec::Helix {
            circle: Some(circle),
            size: HelixSize::PitchRevolutions {
                pitch: 2.0,
                revolutions: 2.5,
            },
            taper: 0.0,
            left_handed: false,
            start_angle: 0.0,
            reverse: false,
        },
    );
    let helix = with_helix.features[1].name;
    let with_space = insert(&mut ui, FeatureSpec::SpatialSketch);
    sketch(ui.send(RequestBody::OpenSketch {
        feature: with_space.features[2].name,
        quality: None,
    }));
    let (converted, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::Derive {
            kind: pm_protocol::sketch::DerivationKindSpec::Convert,
            sources: vec![helix],
            construction: false,
        }],
    }));
    let Some(EntitySpec::FixedCurve {
        ends: Some([start, end]),
    }) = converted
        .entities
        .iter()
        .map(|e| &e.geometry)
        .find(|g| matches!(g, EntitySpec::FixedCurve { .. }))
    else {
        panic!("the helix as a fixed curve with its ends: {:?}", converted.entities);
    };
    let at = |point: &NameId| {
        converted
            .points
            .iter()
            .find(|p| p.name == *point)
            .expect("a point")
            .position
    };
    for (point, expected) in [(start, [4.0, 0.0, 0.0]), (end, [-4.0, 0.0, 5.0])] {
        let found = at(point);
        assert!(
            (0..3).all(|axis| (found[axis] - expected[axis]).abs() < 1e-9),
            "{found:?} instead of {expected:?}"
        );
    }
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    // On Front, y = 0, the helix crosses at every half turn: at (4, 0) of the sketch after two turns, 4 high.
    let with_front = insert(
        &mut ui,
        FeatureSpec::Sketch {
            placement: PlaneChoice::Base {
                plane: BasePlane::Front,
            },
            flip: false,
        },
    );
    sketch(ui.send(RequestBody::OpenSketch {
        feature: with_front.features[3].name,
        quality: None,
    }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [3.8, 4.1, 0.0],
        }],
    }));
    let free = drawn.created[0][0];
    let (pierced, _) = sketch(ui.send(pierce(helix, free)));
    // The free point became the derived one at the crossing nearest to it; the derivation yields every crossing.
    assert!(pierced.points.iter().all(|p| p.name != free));
    let crossings: Vec<[f64; 3]> = pierced
        .points
        .iter()
        .filter(|p| p.derivation.is_some())
        .map(|p| p.position)
        .collect();
    assert_eq!(crossings.len(), 6, "{crossings:?}");
    assert!(
        crossings
            .iter()
            .any(|p| (p[0] - 4.0).abs() < 1e-6 && (p[1] - 4.0).abs() < 1e-6),
        "{crossings:?}"
    );
}

#[test]
fn a_wire_swept_along_a_helix_is_a_spring_and_one_thicker_than_the_pitch_fails() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let insert = |ui: &mut Ui, spec: FeatureSpec| {
        part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }))
        .0
    };
    // A circle of radius `r` about `center` in a new sketch on `plane`: the sketch, the circle and its region.
    let circle_on = |ui: &mut Ui, plane: BasePlane, center: [f64; 3], r: f64| {
        let with_sketch = insert(
            ui,
            FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane },
                flip: false,
            },
        );
        let feature = with_sketch.features[with_sketch.features.len() - 1].name;
        sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
        let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
            ops: vec![
                SketchOp::AddPoint { position: center },
                SketchOp::AddShape {
                    shape: ShapeSpec::Circle {
                        center: created(0),
                        on: [center[0] + r, center[1], 0.0],
                    },
                    construction: false,
                },
            ],
        }));
        part(ui.send(RequestBody::FinishSketch { quality: None }));
        let circle = drawn
            .entities
            .iter()
            .find(|e| matches!(e.geometry, EntitySpec::Circle { .. }))
            .expect("the circle")
            .name;
        (circle, drawn.regions[0].name)
    };
    // One turn and a half of pitch 2 about z, of radius 4, from (4, 0, 0).
    let (base, _) = circle_on(&mut ui, BasePlane::Top, [0.0, 0.0, 0.0], 4.0);
    let (turns, pitch, radius) = (1.5, 2.0, 4.0);
    let with_helix = insert(
        &mut ui,
        FeatureSpec::Helix {
            circle: Some(base),
            size: HelixSize::PitchRevolutions {
                pitch,
                revolutions: turns,
            },
            taper: 0.0,
            left_handed: false,
            start_angle: 0.0,
            reverse: false,
        },
    );
    let helix = with_helix.features[1].name;
    // A wire of radius 0.4 on Front, through the axis, at the start of the helix: (4, 0) in the sketch is (4, 0, 0).
    let wire = 0.4;
    let (_, region) = circle_on(&mut ui, BasePlane::Front, [radius, 0.0, 0.0], wire);
    let sweep = |region| FeatureSpec::Sweep {
        profile: vec![region],
        path: vec![helix],
        twist: 0.0,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
        direction: None,
        orientation: SweepOrientation::FollowsPath,
    };
    let swept = insert(&mut ui, sweep(region));
    assert!(
        swept.features.iter().all(|f| f.status == FeatureStatus::Ok),
        "{:?}",
        swept.features
    );
    // The screw moves the profile in its plane through the axis at the speed of its distance from the axis per radian:
    // the volume is the area times its distance from the axis times the angle, the rise along the plane adding nothing.
    let measured = mass_properties(&mut ui, Vec::new(), 0.001);
    let solids = measured.solids.expect("a solid");
    assert_numbers(
        &[solids.volume],
        &[std::f64::consts::PI * wire * wire * radius * std::f64::consts::TAU * turns],
    );
    // A wire thicker than the pitch meets the next turn.
    let (_, thick) = circle_on(&mut ui, BasePlane::Front, [radius, 0.0, 0.0], 0.55 * pitch);
    let failed = insert(&mut ui, sweep(thick));
    let FeatureStatus::Failed { error } = &failed.features[failed.features.len() - 1].status else {
        panic!("overlapping turns fail, got {:?}", failed.features.last());
    };
    assert_eq!(error.code, "Operation.Sweep.TurnsOverlap");
}

#[test]
fn a_sweep_along_a_spline_that_crosses_itself_names_the_spline() {
    use pm_protocol::sketch::SplineEndsSpec;
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let insert = |ui: &mut Ui, spec: FeatureSpec| {
        part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }))
        .0
    };
    let draw = |ui: &mut Ui, plane: BasePlane, ops: Vec<SketchOp>| {
        let placement = PlaneChoice::Base { plane };
        let with_sketch = insert(ui, FeatureSpec::Sketch { placement, flip: false });
        let feature = with_sketch.features[with_sketch.features.len() - 1].name;
        sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
        let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
        part(ui.send(RequestBody::FinishSketch { quality: None }));
        drawn
    };
    // On Front, up from the origin and around a loop that crosses its own stem at about half its height.
    let loop_points = [
        [0.0, 0.0],
        [0.0, 20.0],
        [9.0, 32.0],
        [18.0, 22.0],
        [9.0, 12.0],
        [-14.0, 11.0],
    ];
    let mut ops: Vec<SketchOp> = loop_points
        .iter()
        .map(|&[x, y]| SketchOp::AddPoint { position: [x, y, 0.0] })
        .collect();
    ops.push(SketchOp::AddEntity {
        geometry: EntitySpec::InterpolatingSpline {
            points: (0..6).map(created).collect(),
            ends: SplineEndsSpec::Open { start: None, end: None },
            nodes: None,
        },
        construction: false,
    });
    let spline = draw(&mut ui, BasePlane::Front, ops).entities[0].name;
    let circle = vec![
        SketchOp::AddPoint {
            position: [0.0, 0.0, 0.0],
        },
        SketchOp::AddShape {
            shape: ShapeSpec::Circle {
                center: created(0),
                on: [1.0, 0.0, 0.0],
            },
            construction: false,
        },
    ];
    let region = draw(&mut ui, BasePlane::Top, circle).regions[0].name;
    let failed = insert(
        &mut ui,
        FeatureSpec::Sweep {
            profile: vec![region],
            path: vec![spline],
            twist: 0.0,
            result: ProfileResult::Solid {
                operation: ToolOperation::NewBody,
            },
            direction: None,
            orientation: SweepOrientation::FollowsPath,
        },
    );
    let FeatureStatus::Failed { error } = &failed.features[failed.features.len() - 1].status else {
        panic!("a path through itself fails, got {:?}", failed.features.last());
    };
    assert_eq!(error.code, "Operation.Sweep.MeetsItself");
    assert_eq!(error.objects, [spline]);
    assert_eq!(error.numbers, [0.0, 0.0]);
}

#[test]
fn a_plane_awaiting_its_line_is_refused_with_no_name() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let refusal = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Plane {
                definition: PlaneDefinition::NormalToLine {
                    line: None,
                    point: PointChoice::Origin,
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refusal, RequestError::BadRequest { .. }), "got {refusal:?}");
}

/// A sketch on a base plane as version 1 wrote it, from the current form.
fn old_sketch(feature: &serde_json::Value) -> serde_json::Value {
    serde_json::json!({
        "type": "sketch", "name": feature["name"], "suppressed": false, "hidden": feature["hidden"],
        "placement": feature["spec"]["placement"], "flip": feature["spec"]["flip"], "sketch": feature["content"]["sketch"],
    })
}

/// An extrusion of regions to a new body as version 1 wrote it, from the current form.
fn old_extrusion(feature: &serde_json::Value) -> serde_json::Value {
    serde_json::json!({
        "type": "extrude", "name": feature["name"], "suppressed": false, "regions": feature["spec"]["profile"],
        "extent": feature["spec"]["extent"], "flip": feature["spec"]["flip"], "operation": "newBody",
    })
}

#[test]
fn a_file_with_a_sketch_on_a_face_as_written_before_planes_opens_on_the_face() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    ui.send(RequestBody::EndPreview);
    let end = views[0]
        .faces
        .iter()
        .map(|f| f.face)
        .find(|&f| ui.text(f).starts_with("Extrude 1 · End("))
        .expect("the end face");
    let on_face = FeatureSpec::Sketch {
        placement: PlaneChoice::On { reference: end },
        flip: false,
    };
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: on_face.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(inserted.features[2].status, FeatureStatus::Ok);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    // As the features of version 1 wrote it, before a sketch could lie on a construction plane.
    let sketch = &mut file["features"][2];
    assert_eq!(sketch["spec"]["placement"]["type"], "on");
    let reference = sketch["spec"]["placement"]["reference"].clone();
    let old = serde_json::json!({
        "type": "sketch", "name": sketch["name"], "suppressed": false,
        "placement": { "type": "onFace", "face": reference }, "flip": sketch["spec"]["flip"],
        "sketch": sketch["content"]["sketch"],
    });
    file["features"] = serde_json::json!([
        old_sketch(&file["features"][0]),
        old_extrusion(&file["features"][1]),
        old
    ]);
    file["version"] = serde_json::json!(1);

    let mut fresh = Ui::new();
    let (opened, views) = part(fresh.send(RequestBody::OpenPart {
        content: file.to_string(),
        quality: None,
    }));
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let FeatureSpec::Sketch {
        placement: PlaneChoice::On { reference: face },
        ..
    } = opened.features[2].spec
    else {
        panic!("the sketch lies on a reference: {:?}", opened.features[2].spec);
    };
    assert!(fresh.text(face).starts_with("Extrude 1 · End("));
    assert_eq!(
        views[0].sketches.len(),
        1,
        "the first sketch is consumed by the extrusion and hidden"
    );
    assert_eq!(views[0].sketches[0].frame.origin, [0.0, 0.0, 10.0]);
    let ReplyBody::PartFile { content: again } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(again, content, "written again in the new form");
}

#[test]
fn the_mesh_of_a_thread_that_runs_out_across_the_rim_of_its_cylinder_encloses_the_solid() {
    // The part test of a thread whose groove runs out across the top rim of the cylinder face it is cut into: the loop
    // of that face that winds around it takes both sides of the groove, so that every line across the face crosses it
    // 9 or 11 times, and the seam of its mesh cuts it at every crossing. The meshes of the faces, each from the samples
    // its edges share with the other faces there, meet the quality and together enclose the volume of the solid within
    // the chord times the area: a face turned the wrong way would subtract its share twice.
    use pm_analysis::prelude::*;
    use pm_analysis::{MeshQuality, Tessellation};

    let content = include_str!(
        "../../../parts/bugs/a-thread-that-runs-out-across-the-rim-of-the-cylinder-it-is-cut-into.part.json"
    );
    let opened = crate::file::read_part(content, &pm_font::NoFonts).expect("reads");
    let mut part = pm_features::Part::restore(
        Arc::new(Count::default()),
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables apply");
    part.regenerate(0).expect("the part builds");
    let state = part.current();
    let world = state.world();
    let chord = 0.01;
    let tessellation = Tessellation::new(world, MeshQuality::new(chord, 0.1));
    let [body] = state.bodies()[..] else {
        panic!("one solid")
    };
    let (mut enclosed, mut area) = (0.0, 0.0);
    for face in world.body(body).faces() {
        let mesh = tessellation.face(face.id()).expect("a mesh per face");
        assert!(mesh.complete, "{:?} meets the quality", face.name());
        for t in mesh.triangles.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
            let twice = (b - a).cross(c - a);
            enclosed += a.dot(b.cross(c)) / 6.0;
            area += twice.length() / 2.0;
        }
    }
    // The volume to a millimetre cubed, far within the chord times the area of some 2·10⁵ mm².
    let volume = world.body(body).mass_properties(1.0).expect("converges").volume;
    assert!(
        (enclosed - volume).abs() < area * chord,
        "the mesh encloses {enclosed}, the solid {volume}"
    );
}

#[test]
fn a_fill_between_two_circles_names_the_gap_beside_one_and_takes_their_halves_where_the_splines_end_on_both() {
    // The part test of two circles extruded as sheets, two splines between them extruded as well, and a fill over the
    // edges of the splines and the whole rims. The upper circle leans and is shifted off the plane of the splines,
    // which end at its projection: 0.0171 beside it (its distance at the place where it crosses the plane, computed
    // from the numbers of the part).
    let content = include_str!(
        "../../../parts/bugs/a-fill-between-two-circles-one-of-which-lies-beside-the-spline-that-should-end-on-it.part.json"
    );
    const GAP: f64 = 0.0171;
    let mut ui = Ui::new();
    let (opened, views) = part(ui.send(RequestBody::OpenPart {
        content: content.to_string(),
        quality: None,
    }));
    let fill = opened.features.last().expect("the part has features").clone();
    let FeatureStatus::Failed { error, .. } = &fill.status else {
        panic!("the boundary does not close, got {:?}", fill.status)
    };
    assert_eq!(error.code, "Operation.Meow.NotClosed.Apart");
    assert_eq!(error.objects.len(), 2, "the side that ends and the rim beside it");
    assert!((error.numbers[0] - GAP).abs() < 1e-4, "{:?}", error.numbers);
    let [x, y, z] = error.position.expect("a place");
    // The upper end of the left spline, in the plane y = 0.
    assert!(
        (x + 7.9624).abs() < 1e-3 && y.abs() < 1e-9 && (z - 32.1388).abs() < 1e-3,
        "{:?}",
        error.position
    );
    // Only the rim both splines end on is cut, in halves.
    let halves = |views: &[ModelView]| -> Vec<(NameId, NameId, [f64; 3])> {
        views[0]
            .edge_pieces
            .iter()
            .map(|p| (p.edge, p.name, p.middle))
            .collect()
    };
    let cut = halves(&views);
    assert_eq!(cut.len(), 2, "{cut:?}");
    assert!(
        cut.iter()
            .all(|(edge, ..)| *edge == cut[0].0 && *edge != error.objects[1])
    );

    // The upper circle centred on the plane of the splines: both end on both circles.
    let copy = opened
        .features
        .iter()
        .find(|f| matches!(f.spec, FeatureSpec::TransformSketch { .. }))
        .expect("the leaning circle")
        .clone();
    let mut spec = copy.spec.clone();
    if let FeatureSpec::TransformSketch { motion, .. } = &mut spec {
        motion.shift[0] = 0.0;
    }
    let (moved, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: copy.name,
            spec,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error, .. } = &moved.features.last().expect("the fill").status else {
        panic!("the whole rims close by themselves")
    };
    assert_eq!(error.code, "Operation.Meow.NotClosed.OnClosed");
    let cut = halves(&views);
    assert_eq!(cut.len(), 4, "{cut:?}");
    // In place of each whole rim its half on the side y > 0.
    let mut spec = fill.spec.clone();
    if let FeatureSpec::MeowNurbs { boundary, .. } = &mut spec {
        for piece in boundary {
            if let Some((_, half, _)) = cut
                .iter()
                .find(|(edge, _, middle)| *edge == piece.piece && middle[1] > 0.0)
            {
                piece.piece = *half;
            }
        }
    }
    let (built, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: fill.name,
            spec,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let built = built.features.last().expect("the fill");
    assert_eq!(built.status, FeatureStatus::Ok, "{:?}", built.status);
    assert_eq!(views.len(), 1);
    let created = views[0]
        .faces
        .iter()
        .filter(|f| ui.text(f.face).starts_with("MeowNurbs 1"))
        .count();
    assert_eq!(created, 1, "one face of the fill");
}

#[test]
fn the_radius_of_a_fillet_on_a_blade_lies_out_of_the_blade() {
    // The part test of a ring whose top is a blade: the wall of a hole meets the round of the foot of the boss the
    // hole took, tangentially with opposite normals, on the circle of radius 40.39 at z = 54. The last feature rounds
    // that blade; the material lies below it, between the wall and the round.
    let content =
        include_str!("../../../parts/bugs/blade-where-a-hole-meets-the-round-of-its-boss-rounded-r10.part.json");
    let mut ui = Ui::new();
    let (opened, _) = part(ui.send(RequestBody::OpenPart {
        content: content.to_string(),
        quality: None,
    }));
    let fillet = opened.features.last().expect("the part has features");
    let (_, _, parameters) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: fillet.name,
            spec: fillet.spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(
        parameters.len(),
        1,
        "the radius of the blade has a handle: {parameters:?}"
    );
    assert_eq!(parameters[0].parameter, FeatureParameter::Size { set: 0 });
    let ParameterGeometryView::Linear { frame, rate } = parameters[0].geometry else {
        panic!("a radius lies on a line")
    };
    assert_eq!(rate, 1.0);
    let [x, y, z] = frame.origin;
    assert!(
        (pm_numerics::Vec2::new(x, y).length() - 40.393454990532064).abs() < 1e-9,
        "on the blade: {frame:?}"
    );
    assert!((z - 54.0).abs() < 1e-9, "on the blade: {frame:?}");
    assert!((frame.x[2] - 1.0).abs() < 1e-9, "up, out of the blade: {frame:?}");
}

/// A session with a cylinder of radius 5 around the origin of Top, 10 high, and a new sketch on Top; returns the sketch.
fn sketch_beside_a_cylinder(ui: &mut Ui) -> SketchView {
    let (inserted, _) = part(ui.send(RequestBody::Edit {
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
        feature: inserted.features[0].name,
        quality: None,
    }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddShape {
            shape: ShapeSpec::Circle {
                center: SketchRef::Name { name: opened.origin },
                on: [5.0, 0.0, 0.0],
            },
            construction: false,
        }],
    }));
    let region = drawn.regions[0].name;
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    ui.send(RequestBody::EndPreview);
    let (inserted, _) = part(ui.send(RequestBody::Edit {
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
        feature: inserted.features[2].name,
        quality: None,
    }));
    opened
}

/// The points the kernel offers the pointer of the open sketch.
fn snap_points_of(ui: &mut Ui, anchor: Option<[f64; 3]>) -> Vec<SnapPointView> {
    let ReplyBody::SnapPoints { points, .. } = ui.send(RequestBody::SnapPoints {
        anchor,
        around: Vec::new(),
    }) else {
        panic!("snap points")
    };
    points
}

#[test]
fn the_edges_of_the_model_offer_their_middles_to_a_sketch() {
    let mut ui = Ui::new();
    sketch_beside_a_block(&mut ui);
    let points = snap_points_of(&mut ui, None);
    let middle = points
        .iter()
        .find(|p| matches!(p.kind, SnapKindView::Midpoint { .. }))
        .expect("the middle of a straight edge");
    let SnapKindView::Midpoint { curve } = middle.kind else {
        panic!("a midpoint")
    };
    // A point on the middle of the edge stays where the kernel offered it.
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: middle.position,
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::Midpoint {
                    point: created(0),
                    curve: SketchRef::Name { name: curve },
                },
            },
        ],
    }));
    let point = drawn.points.last().expect("the point");
    assert!(
        drawn.points.iter().any(|p| p.derivation.is_none()
            && (p.position[0] - middle.position[0]).abs() < 1e-9
            && (p.position[1] - middle.position[1]).abs() < 1e-9),
        "the new point at {:?} stays at the middle {:?}",
        point.position,
        middle.position
    );
}

/// A session with the 20 × 10 rectangle on Top, not extruded, and a sketch on Front open; returns the rectangle.
fn sketch_beside_a_rectangle(ui: &mut Ui) -> SketchView {
    let (_, rectangle) = rectangle_on_top(ui);
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base {
                    plane: BasePlane::Front,
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    sketch(ui.send(RequestBody::OpenSketch {
        feature: inserted.features[1].name,
        quality: None,
    }));
    rectangle
}

#[test]
fn an_arc_end_can_lie_on_a_line_seen_end_on_or_on_its_middle() {
    for midpoint in [false, true] {
        let mut ui = Ui::new();
        let rectangle = sketch_beside_a_rectangle(&mut ui);
        let x = |name| {
            rectangle
                .points
                .iter()
                .find(|p| p.name == name)
                .expect("a corner")
                .position[0]
        };
        let side = rectangle
            .entities
            .iter()
            .find(|e| {
                matches!(e.geometry,
            EntitySpec::Line {start,end} if x(start)==20.0 && x(end)==20.0)
            })
            .expect("the side along y");
        let mut ops = arc_through([30.0, 10.0, 0.0]);
        ops[0] = SketchOp::AddPoint {
            position: [18.0, 1.0, 0.0],
        };
        let (arc, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
        let start = arc.created[0][0];
        let point = SketchRef::Name { name: start };
        let curve = SketchRef::Name { name: side.name };
        let constraint = if midpoint {
            ConstraintSpec::Midpoint { point, curve }
        } else {
            ConstraintSpec::PointOnCurve { point, curve }
        };
        let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
            ops: vec![SketchOp::AddConstraint { constraint }],
        }));
        assert_eq!(drawn.derivations.len(), 1);
        assert_eq!(drawn.created[0].len(), 1, "a constraint that can be removed");
        let p = drawn.points.iter().find(|p| p.name == start).expect("the arc start");
        assert!(
            (p.position[0] - 20.0).abs() < pm_numerics::LINEAR_RESOLUTION
                && p.position[1].abs() < pm_numerics::LINEAR_RESOLUTION,
            "{:?}",
            p.position
        );
    }
}

#[test]
fn the_lines_of_an_earlier_sketch_offer_their_middles_to_a_sketch_in_another_plane() {
    let mut ui = Ui::new();
    let rectangle = sketch_beside_a_rectangle(&mut ui);
    let points = snap_points_of(&mut ui, None);
    let middles: Vec<NameId> = points
        .iter()
        .filter_map(|p| match p.kind {
            SnapKindView::Midpoint { curve } => Some(curve),
            _ => None,
        })
        .collect();
    // Seen from the front, the bottom and the top line of the rectangle lie on one another; its sides stand along
    // the normal and offer nothing.
    let along_x: Vec<NameId> = rectangle
        .entities
        .iter()
        .filter(|e| {
            let EntitySpec::Line { start, end } = e.geometry else {
                return false;
            };
            let y = |name: NameId| {
                rectangle
                    .points
                    .iter()
                    .find(|p| p.name == name)
                    .expect("the point")
                    .position[1]
            };
            y(start) == y(end)
        })
        .map(|e| e.name)
        .collect();
    assert_eq!(middles, along_x);
    let middle = points
        .iter()
        .find(|p| matches!(p.kind, SnapKindView::Midpoint { .. }))
        .expect("a middle");
    assert!((middle.position[0] - 10.0).abs() < 1e-9, "{:?}", middle.position);
    // The bottom line lies in the plane of the sketch, the top line 10 before or behind it: the pointer finds each
    // middle where the line has it, and the point snapped to is its image in the plane.
    let mut heights: Vec<f64> = points
        .iter()
        .filter(|p| matches!(p.kind, SnapKindView::Midpoint { .. }))
        .map(|p| {
            assert_eq!(p.position[2], 0.0);
            assert_eq!(&p.seen[..2], &p.position[..2]);
            p.seen[2].abs()
        })
        .collect();
    heights.sort_by(f64::total_cmp);
    assert!(
        heights[0].abs() < 1e-9 && (heights[1] - 10.0).abs() < 1e-9,
        "{heights:?}"
    );
    // A point on the middle of the line takes it into the sketch and stays where the kernel offered it.
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: middle.position,
            },
            SketchOp::AddConstraint {
                constraint: ConstraintSpec::Midpoint {
                    point: created(0),
                    curve: SketchRef::Name { name: middles[0] },
                },
            },
        ],
    }));
    assert_eq!(drawn.derivations.len(), 1);
    assert!(drawn.points.iter().any(|p| p.derivation.is_none()
        && (p.position[0] - middle.position[0]).abs() < 1e-9
        && (p.position[1] - middle.position[1]).abs() < 1e-9));
}

#[test]
fn a_line_starts_on_a_point_of_an_earlier_sketch_in_another_plane() {
    let mut ui = Ui::new();
    let rectangle = sketch_beside_a_rectangle(&mut ui);
    let corner = rectangle
        .points
        .iter()
        .find(|p| p.name != rectangle.origin && p.position[0] > 1.0)
        .expect("a corner off the origin");
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [5.0, 5.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: SketchRef::Name { name: corner.name },
                    end: created(0),
                },
                construction: false,
            },
        ],
    }));
    assert_eq!(drawn.derivations.len(), 1);
    assert_eq!(drawn.derivations[0].sources, vec![corner.name]);
    let EntitySpec::Line { start, .. } = drawn.entities.last().expect("the line").geometry else {
        panic!("a line")
    };
    let start = drawn.points.iter().find(|p| p.name == start).expect("the start");
    assert!(start.derivation.is_some(), "the line starts at the projected corner");
    assert!((start.position[0] - corner.position[0]).abs() < 1e-9);
}

/// A session with a spline from (−30, 0) over (0, 30) to (30, 0) on Top and a sketch on the plane normal to it at its
/// start open. Returns the spline, its three fit points and the open sketch.
fn sketch_across_the_start_of_a_spline(ui: &mut Ui) -> (NameId, [NameId; 3], SketchView) {
    use pm_protocol::sketch::SplineEndsSpec;

    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let insert = |ui: &mut Ui, spec: FeatureSpec| {
        let (view, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let feature = view.features.last().expect("the inserted feature");
        assert_eq!(feature.status, FeatureStatus::Ok);
        feature.name
    };
    let path = insert(
        ui,
        FeatureSpec::Sketch {
            placement: PlaneChoice::Base { plane: BasePlane::Top },
            flip: false,
        },
    );
    let open = |ui: &mut Ui, feature: NameId| sketch(ui.send(RequestBody::OpenSketch { feature, quality: None })).0;
    open(ui, path);
    let mut ops: Vec<SketchOp> = [[-30.0, 0.0], [0.0, 30.0], [30.0, 0.0]]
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
    let fit = [0, 1, 2].map(|i| drawn.created[i][0]);
    let spline = drawn.created[3][0];
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let plane = insert(
        ui,
        FeatureSpec::Plane {
            definition: PlaneDefinition::NormalToCurve {
                curve: Some(spline),
                point: PointChoice::On { reference: fit[0] },
            },
            flip: false,
        },
    );
    let across = insert(
        ui,
        FeatureSpec::Sketch {
            placement: PlaneChoice::On { reference: plane },
            flip: false,
        },
    );
    let opened = open(ui, across);
    (spline, fit, opened)
}

#[test]
fn a_point_becomes_the_end_of_a_spline_of_an_earlier_sketch_where_the_spline_pierces_the_plane() {
    let mut ui = Ui::new();
    let (spline, [start, ..], opened) = sketch_across_the_start_of_a_spline(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [5.0, 3.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [8.0, 7.0, 0.0],
            },
            SketchOp::AddShape {
                shape: ShapeSpec::Polygon {
                    center: created(0),
                    corner: created(1),
                    sides: 6,
                },
                construction: false,
            },
        ],
    }));
    let center = drawn.created[0][0];
    let (merged, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::MergePoints {
            keep: SketchRef::Name { name: start },
            remove: SketchRef::Name { name: center },
        }],
    }));
    assert!(merged.points.iter().all(|p| p.name != center), "the points are one");
    assert_eq!(merged.derivations.len(), 1);
    assert_eq!(merged.derivations[0].sources, vec![start]);
    let circle = merged
        .entities
        .iter()
        .find_map(|e| match e.geometry {
            EntitySpec::Circle { center, .. } => Some(center),
            _ => None,
        })
        .expect("the circle of the polygon");
    let position_of = |view: &SketchView, name: NameId| {
        let point = view.points.iter().find(|p| p.name == name).expect("the point");
        assert!(point.derivation.is_some(), "a point of the reference geometry");
        point.position
    };
    let at = position_of(&merged, circle);
    for (axis, expected) in [-30.0, 0.0, 0.0].into_iter().enumerate() {
        let world = opened.frame.origin[axis] + at[0] * opened.frame.x[axis] + at[1] * opened.frame.y[axis];
        assert!((world - expected).abs() < 1e-6, "{world} along axis {axis}");
    }
    // The end lies in the plane: it is the point where the curve pierces it.
    let (pierced, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::Derive {
            kind: DerivationKindSpec::Intersection,
            sources: vec![spline],
            construction: true,
        }],
    }));
    let [_, pierce] = pierced.created[0][..] else {
        panic!("a derivation and its one point, got {:?}", pierced.created)
    };
    let pierce = position_of(&pierced, pierce);
    assert!((pierce[0] - at[0]).abs() < 1e-6 && (pierce[1] - at[1]).abs() < 1e-6);
}

#[test]
fn a_point_pierced_by_a_spline_at_its_end_is_where_merging_it_with_the_end_puts_it() {
    let mut ui = Ui::new();
    let (spline, [start, ..], _) = sketch_across_the_start_of_a_spline(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddEntity {
                geometry: EntitySpec::Point {
                    point: SketchRef::Name { name: start },
                },
                construction: true,
            },
            SketchOp::AddPoint {
                position: [5.0, 3.0, 0.0],
            },
        ],
    }));
    let end = drawn.points.iter().find(|p| p.derivation.is_some()).expect("the end");
    let free = drawn.created[1][0];
    let (pierced, _) = sketch(ui.send(pierce(spline, free)));
    let pierced = pierced
        .points
        .iter()
        .find(|p| p.derivation.is_some() && p.name != end.name);
    let pierced = pierced.expect("the point where the spline pierces the plane");
    assert!(
        (0..3).all(|axis| (pierced.position[axis] - end.position[axis]).abs() < 1e-6),
        "{pierced:?} at {end:?}"
    );
}

/// The batch that puts the point `point` of the open sketch where `curve` pierces its plane.
fn pierce(curve: NameId, point: NameId) -> RequestBody {
    RequestBody::EditSketch {
        ops: vec![SketchOp::MergePoints {
            keep: SketchRef::Pierce {
                curve,
                near: PierceNear::Point { name: point },
            },
            remove: SketchRef::Name { name: point },
        }],
    }
}

/// Draws a circle of radius `radius` on Right about (`beside`, 3), which Front sees edge-on, `beside` off its centre, and
/// closes the sketch: the circle.
fn circle_beside_front(ui: &mut Ui, beside: f64, radius: f64) -> NameId {
    let right = PlaneChoice::Base {
        plane: BasePlane::Right,
    };
    opened_on(ui, right);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [beside, 3.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Circle {
                    center: created(0),
                    radius,
                },
                construction: false,
            },
        ],
    }));
    ui.send(RequestBody::FinishSketch { quality: None });
    drawn.created[1][0]
}

#[test]
fn a_line_starts_where_a_circle_beside_the_plane_pierces_it_and_stays_on_the_circle() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    // The centre 1 mm beside Front: what it sees as the top lies 0.017 mm above the place where the circle pierces it.
    let (beside, radius) = (1.0, 29.21);
    let circle = circle_beside_front(&mut ui, beside, radius);
    let front = PlaneChoice::Base {
        plane: BasePlane::Front,
    };
    opened_on(&mut ui, front);
    let half = pm_numerics::sqrt(radius * radius - beside * beside);
    let mut pierced: Vec<[f64; 3]> = snap_points_of(&mut ui, None)
        .iter()
        .filter(|p| p.kind == SnapKindView::Pierce { curve: circle })
        .map(|p| p.position)
        .collect();
    pierced.sort_by(|a, b| a[1].total_cmp(&b[1]));
    assert_eq!(pierced.len(), 2);
    assert!(
        close(pierced[0], [0.0, 3.0 - half, 0.0]) && close(pierced[1], [0.0, 3.0 + half, 0.0]),
        "{pierced:?}"
    );
    let line = |at: [f64; 3]| RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [-20.0, 35.0, 0.0],
            },
            SketchOp::AddEntity {
                geometry: EntitySpec::Line {
                    start: SketchRef::Pierce {
                        curve: circle,
                        near: PierceNear::Place { at },
                    },
                    end: created(0),
                },
                construction: false,
            },
        ],
    };
    let (view, _) = sketch(ui.send(line(pierced[1])));
    let drawn = view.created[1][0];
    let drawn = view.entities.iter().find(|e| e.name == drawn).expect("the line");
    let EntitySpec::Line { start, .. } = drawn.geometry else {
        panic!("a line")
    };
    let start = view.points.iter().find(|p| p.name == start).expect("its start");
    assert!(
        close(start.position, pierced[1]) && start.derivation.is_some(),
        "{start:?}"
    );
    // The same place again takes the point the sketch has.
    let points = view.points.len();
    let (view, _) = sketch(ui.send(line(pierced[1])));
    assert_eq!(view.points.len(), points + 1, "only the free end is new");
    // Halfway between the two neither is meant.
    let tied = ui.refused(line([0.0, 3.0, 0.0]));
    assert!(matches!(tied, RequestError::Refused { .. }), "{tied:?}");
}

#[test]
fn a_point_is_put_on_the_nearest_place_a_curve_pierces_the_plane() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let open = |ui: &mut Ui, plane: BasePlane| {
        let (view, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec: FeatureSpec::Sketch {
                    placement: PlaneChoice::Base { plane },
                    flip: false,
                },
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let feature = view.features.last().expect("the sketch").name;
        sketch(ui.send(RequestBody::OpenSketch { feature, quality: None })).0
    };
    open(&mut ui, BasePlane::Top);
    // A circle about the origin, which crosses Front at x = −5 and x = 5; a line parallel to Front; a line in Front.
    let points = [[0.0, 0.0], [-9.0, 3.0], [9.0, 3.0], [-9.0, 0.0], [9.0, 0.0]];
    let mut ops: Vec<SketchOp> = points
        .iter()
        .map(|&[x, y]| SketchOp::AddPoint { position: [x, y, 0.0] })
        .collect();
    ops.push(SketchOp::AddEntity {
        geometry: EntitySpec::Circle {
            center: created(0),
            radius: 5.0,
        },
        construction: false,
    });
    for (start, end) in [(1, 2), (3, 4)] {
        ops.push(SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: created(start),
                end: created(end),
            },
            construction: false,
        });
    }
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    let [circle, parallel, within] = [5, 6, 7].map(|op| drawn.created[op][0]);
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    open(&mut ui, BasePlane::Front);
    let positions = [[3.0, 4.0], [-3.0, 1.0], [0.0, 2.0], [6.0, 1.0]];
    let (drawn, _) = sketch(
        ui.send(RequestBody::EditSketch {
            ops: positions
                .iter()
                .map(|&[x, y]| SketchOp::AddPoint { position: [x, y, 0.0] })
                .collect(),
        }),
    );
    let [right, left, between, also_right] = [0, 1, 2, 3].map(|op| drawn.created[op][0]);
    let gone = |view: &SketchView, point: NameId| view.points.iter().all(|p| p.name != point);
    let (first, _) = sketch(ui.send(pierce(circle, right)));
    assert!(gone(&first, right));
    assert_eq!(first.derivations.len(), 1);
    // One intersection of the circle for every point put on it, also for one that takes another of its places.
    let (second, _) = sketch(ui.send(pierce(circle, left)));
    assert!(gone(&second, left));
    let (third, _) = sketch(ui.send(pierce(circle, also_right)));
    assert!(gone(&third, also_right));
    assert_eq!(third.derivations.len(), 1);
    let refused = |ui: &mut Ui, curve: NameId, point: NameId| match ui.refused(pierce(curve, point)) {
        RequestError::Refused { error } => error.code,
        other => panic!("an error of the kernel, got {other:?}"),
    };
    assert_eq!(refused(&mut ui, circle, between), "Parameter.PierceTied");
    assert_eq!(refused(&mut ui, parallel, between), "Parameter.NotPierced");
    assert_eq!(refused(&mut ui, within, between), "Parameter.NotPierced");
    // A point that is none of the sketch, and a curve that lies in it.
    for body in [pierce(circle, circle), pierce(between, between)] {
        let refused = ui.refused(body);
        assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    }
}

#[test]
fn two_points_put_where_a_curve_pierces_the_plane_in_one_batch_share_one_intersection() {
    let mut ui = Ui::new();
    let (spline, _, _) = sketch_across_the_start_of_a_spline(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [5.0, 3.0, 0.0],
            },
            SketchOp::AddPoint {
                position: [8.0, 7.0, 0.0],
            },
        ],
    }));
    let [a, b] = [0, 1].map(|op| drawn.created[op][0]);
    let (merged, _) = sketch(
        ui.send(RequestBody::EditSketch {
            ops: [a, b]
                .into_iter()
                .map(|point| SketchOp::MergePoints {
                    keep: SketchRef::Pierce {
                        curve: spline,
                        near: PierceNear::Point { name: point },
                    },
                    remove: SketchRef::Name { name: point },
                })
                .collect(),
        }),
    );
    assert_eq!(merged.derivations.len(), 1);
    assert!(merged.points.iter().all(|p| p.name != a && p.name != b));
}

#[test]
fn a_point_of_an_earlier_sketch_off_the_plane_is_its_projection_and_no_pierce_point() {
    let mut ui = Ui::new();
    let (_, [start, middle, _], _) = sketch_across_the_start_of_a_spline(&mut ui);
    let (drawn, _) = sketch(
        ui.send(RequestBody::EditSketch {
            ops: [start, middle]
                .into_iter()
                .map(|name| SketchOp::AddEntity {
                    geometry: EntitySpec::Point {
                        point: SketchRef::Name { name },
                    },
                    construction: true,
                })
                .collect(),
        }),
    );
    // One reference geometry each, none shared: the middle of the spline lies off the plane.
    assert_eq!(drawn.derivations.len(), 2);
    let derived: Vec<[f64; 3]> = drawn
        .points
        .iter()
        .filter(|p| p.derivation.is_some())
        .map(|p| p.position)
        .collect();
    let [a, b] = derived[..] else {
        panic!("two points, got {derived:?}")
    };
    assert!((a[0] - b[0]).abs() + (a[1] - b[1]).abs() > 1.0);
}

#[test]
fn a_line_starts_on_the_centre_of_a_circular_edge_of_the_model() {
    let mut ui = Ui::new();
    sketch_beside_a_cylinder(&mut ui);
    let points = snap_points_of(&mut ui, None);
    let centre = points
        .iter()
        .find(|p| matches!(p.kind, SnapKindView::Center { .. }))
        .expect("the centre of the circular edge");
    assert_eq!(centre.position, [0.0, 0.0, 0.0]);
    let SnapKindView::Center { curve } = centre.kind else {
        panic!("a centre")
    };
    let line = |ui: &mut Ui, end: [f64; 3]| {
        ui.send(RequestBody::EditSketch {
            ops: vec![
                SketchOp::AddPoint { position: end },
                SketchOp::AddEntity {
                    geometry: EntitySpec::Line {
                        start: SketchRef::PointOf {
                            curve,
                            role: CurvePoint::Center,
                        },
                        end: created(0),
                    },
                    construction: false,
                },
            ],
        })
    };
    let (first, _) = sketch(line(&mut ui, [8.0, 3.0, 0.0]));
    let start_of = |view: &SketchView| {
        let EntitySpec::Line { start, .. } = view
            .entities
            .iter()
            .rev()
            .find(|e| matches!(e.geometry, EntitySpec::Line { .. }))
            .expect("the line")
            .geometry
        else {
            panic!("a line")
        };
        start
    };
    let start = start_of(&first);
    assert!(
        first.points.iter().any(|p| p.name == start && p.derivation.is_some()),
        "the line starts at the projected centre"
    );
    // The reference geometry is there now: a second line starts at the same point.
    let (second, _) = sketch(line(&mut ui, [-8.0, 3.0, 0.0]));
    assert_eq!(start_of(&second), start);
    assert_eq!(second.derivations.len(), first.derivations.len());
}

#[test]
fn a_reference_to_a_point_a_curve_lacks_is_a_bad_request() {
    let mut ui = Ui::new();
    let (_, end) = sketch_beside_a_block(&mut ui);
    // A straight edge has no centre.
    let edge = end.edges[0].edge;
    let refused = ui.refused(RequestBody::EditSketch {
        ops: vec![SketchOp::AddEntity {
            geometry: EntitySpec::Point {
                point: SketchRef::PointOf {
                    curve: edge,
                    role: CurvePoint::Center,
                },
            },
            construction: false,
        }],
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
}

#[test]
fn snap_points_answer_for_the_state_of_the_history_not_for_a_preview() {
    let mut ui = Ui::new();
    let opened = sketch_beside_a_cylinder(&mut ui);
    let before = snap_points_of(&mut ui, None);
    let (previewed, _) = sketch(ui.send(RequestBody::PreviewSketch {
        ops: vec![SketchOp::AddShape {
            shape: ShapeSpec::Circle {
                center: SketchRef::Name { name: opened.origin },
                on: [2.0, 0.0, 0.0],
            },
            construction: false,
        }],
    }));
    assert!(!previewed.previewed.is_empty());
    assert_eq!(snap_points_of(&mut ui, None), before);
}

#[test]
fn the_tangent_points_and_feet_come_with_an_anchor() {
    let mut ui = Ui::new();
    sketch_beside_a_cylinder(&mut ui);
    let tangent = |points: &[SnapPointView]| {
        points
            .iter()
            .filter(|p| matches!(p.kind, SnapKindView::Tangent { .. }))
            .count()
    };
    assert_eq!(tangent(&snap_points_of(&mut ui, None)), 0);
    // A line of the top and the bottom edge lie on one another: each offers two.
    assert!(tangent(&snap_points_of(&mut ui, Some([20.0, 0.0, 0.0]))) >= 2);
}

#[test]
fn the_revision_of_a_sketch_changes_with_its_history_and_not_with_a_preview() {
    let mut ui = Ui::new();
    let opened = sketch_beside_a_cylinder(&mut ui);
    let circle = |on: [f64; 3]| {
        vec![SketchOp::AddShape {
            shape: ShapeSpec::Circle {
                center: SketchRef::Name { name: opened.origin },
                on,
            },
            construction: false,
        }]
    };
    let (previewed, _) = sketch(ui.send(RequestBody::PreviewSketch {
        ops: circle([2.0, 0.0, 0.0]),
    }));
    assert_eq!(previewed.revision, opened.revision);
    let (edited, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: circle([2.0, 0.0, 0.0]),
    }));
    assert_ne!(edited.revision, opened.revision);
    let (undone, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert_ne!(undone.revision, edited.revision);
}

/// A rectangle on Top and the same 10 above it, in a sketch of its own on a construction plane; the regions of both and
/// the sketch above.
fn two_rectangles(ui: &mut Ui) -> (NameId, NameId, SketchView) {
    let (bottom, _, drawn) = two_rectangle_sketches(ui);
    (bottom, drawn.regions[0].name, drawn)
}

/// As [`two_rectangles`], with the sketch of the first rectangle too: its region, its sketch as drawn and that of
/// the second.
fn two_rectangle_sketches(ui: &mut Ui) -> (NameId, SketchView, SketchView) {
    two_sketches(ui, rectangle(10.0, 5.0))
}

/// As [`two_rectangle_sketches`], with the second sketch drawn by `above`, the operations of a batch on the sketch
/// 10 above Top.
fn two_sketches(ui: &mut Ui, above: Vec<SketchOp>) -> (NameId, SketchView, SketchView) {
    let (bottom, below) = rectangle_on_top(ui);
    let top = PlaneChoice::Base { plane: BasePlane::Top };
    let (planed, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: offset_plane(top, 10.0, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let plane = planed.features[1].name;
    let (sketched, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::On { reference: plane },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    ui.send(RequestBody::OpenSketch {
        feature: sketched.features[2].name,
        quality: None,
    });
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops: above }));
    ui.send(RequestBody::FinishSketch { quality: None });
    (bottom, below, drawn)
}

#[test]
fn a_loft_between_two_sketches_survives_the_file_with_its_start_and_influence() {
    let mut ui = Ui::new();
    let (bottom, top, drawn) = two_rectangles(&mut ui);
    let corner = drawn
        .points
        .iter()
        .find(|p| p.position == [10.0, 0.0, 0.0])
        .expect("a corner of the rectangle")
        .name;
    let loft = FeatureSpec::Loft {
        profile: vec![bottom, top],
        start: Some(corner),
        connections: vec![],
        guides: vec![],
        radial: true,
        influence: GuideInfluence::ToNextGuide,
        first_point: None,
        last_point: None,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
    };
    let (lofted, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: loft.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(lofted.features[3].status, FeatureStatus::Ok);
    assert_eq!(lofted.features[3].spec, loft);
    assert_eq!(ui.text(lofted.features[3].name), "Loft 1");
    assert_eq!(views[0].bodies.len(), 1);
    assert_eq!(
        views[0].bodies[0].faces.len(),
        6,
        "a prism: two caps and four planar sides"
    );

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (opened, views) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[3].status, FeatureStatus::Ok);
    let FeatureSpec::Loft {
        profile,
        start,
        radial,
        influence,
        ..
    } = &opened.features[3].spec
    else {
        panic!("a loft")
    };
    assert_eq!(profile.len(), 2);
    assert!(start.is_some(), "the start is saved");
    assert!(*radial, "the circular alignment is saved even with a chosen start");
    assert_eq!(
        *influence,
        GuideInfluence::ToNextGuide,
        "the influence of the guides is saved"
    );
    assert_eq!(views[0].bodies[0].faces.len(), 6);
}

#[test]
fn a_loft_as_a_surface_builds_a_sheet_without_caps_and_survives_the_file() {
    let mut ui = Ui::new();
    let (bottom, top, _) = two_rectangles(&mut ui);
    let loft = FeatureSpec::Loft {
        profile: vec![bottom, top],
        start: None,
        connections: vec![],
        guides: vec![],
        radial: true,
        influence: GuideInfluence::ToNextSharp,
        first_point: None,
        last_point: None,
        result: ProfileResult::Surface,
    };
    let (lofted, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: loft.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(lofted.features[3].status, FeatureStatus::Ok);
    assert_eq!(lofted.features[3].spec, loft);
    assert_eq!(views[0].bodies.len(), 1);
    assert_eq!(
        views[0].bodies[0].faces.len(),
        4,
        "the four sides of the prism, no caps"
    );

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (opened, views) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[3].status, FeatureStatus::Ok);
    assert_eq!(opened.features[3].spec, loft, "the same names in the same session");
    assert_eq!(views[0].bodies[0].faces.len(), 4);
}

#[test]
fn a_loft_through_open_chains_builds_a_sheet_and_previews_fixed_connectors_at_their_ends() {
    let mut ui = Ui::new();
    let (_, below, above) = two_rectangle_sketches(&mut ui);
    // Two lines of each rectangle that share a corner: an open chain per sketch.
    let chain = |sketch: &SketchView| [sketch.entities[0].name, sketch.entities[1].name];
    let loft = FeatureSpec::Loft {
        profile: chain(&below).into_iter().chain(chain(&above)).collect(),
        start: None,
        connections: vec![],
        guides: vec![],
        radial: true,
        influence: GuideInfluence::ToNextSharp,
        first_point: None,
        last_point: None,
        result: ProfileResult::Surface,
    };
    let ReplyBody::Previewed { connectors, .. } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: loft.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }) else {
        panic!("a preview")
    };
    let connectors = connectors.expect("a loft has connectors");
    let fixed: Vec<bool> = connectors.connectors.iter().map(|c| c.fixed).collect();
    assert_eq!(
        fixed,
        vec![true, false, true],
        "the ends of the chains, and the corner between"
    );
    assert!(!connectors.closed);
    for outline in &connectors.outlines {
        assert_eq!(outline.len(), 4, "two lines from end to end");
        assert_ne!(outline[0].position, outline[3].position, "an open outline");
    }
    ui.send(RequestBody::EndPreview);
    let (lofted, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: loft.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(lofted.features[3].status, FeatureStatus::Ok);
    assert_eq!(lofted.features[3].spec, loft);
    assert_eq!(views[0].bodies.len(), 1);
    assert!(!views[0].bodies[0].solid, "a sheet");
    assert_eq!(views[0].bodies[0].faces.len(), 2);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (opened, views) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[3].status, FeatureStatus::Ok);
    assert_eq!(opened.features[3].spec, loft, "the same names in the same session");
    assert_eq!(views[0].bodies[0].faces.len(), 2);
}

#[test]
fn a_loft_preview_shows_its_connectors_and_a_connection_from_them_survives_the_file() {
    let mut ui = Ui::new();
    let (bottom, top, _) = two_rectangles(&mut ui);
    let mut loft = FeatureSpec::Loft {
        profile: vec![bottom, top],
        start: None,
        connections: vec![],
        guides: vec![],
        radial: true,
        influence: GuideInfluence::ToNextSharp,
        first_point: None,
        last_point: None,
        result: ProfileResult::Solid {
            operation: ToolOperation::NewBody,
        },
    };
    let ReplyBody::Previewed { connectors, .. } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: loft.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }) else {
        panic!("a preview")
    };
    let connectors = connectors.expect("a loft has connectors");
    assert_eq!(connectors.connectors.len(), 4, "one per corner");
    assert!(connectors.closed && connectors.connectors.iter().all(|c| !c.fixed));
    assert_eq!(connectors.outlines.len(), 2);
    for outline in &connectors.outlines {
        assert_eq!(outline.len(), 8, "four lines from end to end");
    }
    // The rectangle of 20 by 10 below and that of 10 by 5 above, both from the origin: corner to corner.
    for connector in &connectors.connectors {
        assert_eq!(connector.connection, None);
        let [lower, upper] = &connector.points[..] else {
            panic!("a point per section")
        };
        assert_eq!(
            [lower.position[0], lower.position[1], lower.position[2] + 10.0],
            [2.0 * upper.position[0], 2.0 * upper.position[1], upper.position[2]],
            "corner to corner"
        );
    }

    // Each corner below to the next one above: a connection from the points of two connectors.
    let point = |p: &OutlinePointView| ProfilePointSpec {
        entity: p.entity,
        at: p.at,
    };
    let twist = LoftConnectionSpec {
        points: vec![
            point(&connectors.connectors[0].points[0]),
            point(&connectors.connectors[1].points[1]),
        ],
    };
    let FeatureSpec::Loft { connections, .. } = &mut loft else {
        unreachable!("a loft")
    };
    connections.push(twist);
    let ReplyBody::Previewed {
        part: shown,
        connectors,
        ..
    } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: loft.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    })
    else {
        panic!("a preview")
    };
    assert_eq!(shown.features[3].status, FeatureStatus::Ok);
    let connectors = connectors.expect("a loft has connectors");
    assert_eq!(
        connectors.connectors.iter().filter(|c| c.connection == Some(0)).count(),
        1,
        "the connector of the connection"
    );
    let (lofted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: loft.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(lofted.features[3].status, FeatureStatus::Ok);
    assert_eq!(lofted.features[3].spec, loft);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut other = Ui::new();
    let (opened, _) = part(other.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[3].status, FeatureStatus::Ok);
    let FeatureSpec::Loft { connections, .. } = &opened.features[3].spec else {
        panic!("a loft")
    };
    assert_eq!(connections.len(), 1, "the connection is saved");
    assert_eq!(connections[0].points.len(), 2);
    assert_eq!(connections[0].points[0].at, 0.0);
}

/// A point at `position` on a new sketch on Top, as the last feature of the session's part; returns the point.
fn point_on_top(ui: &mut Ui, position: [f64; 3]) -> NameId {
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
    let feature = part_view.features.last().expect("the sketch").name;
    sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint { position }],
    }));
    let point = drawn
        .points
        .iter()
        .find(|p| p.name != drawn.origin)
        .expect("the point")
        .name;
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    point
}

/// A hole through all at `point` from where it enters `scope`, of 5 mm with an M6 thread if `threaded`.
fn hole(point: NameId, scope: NameId, threaded: bool) -> FeatureSpec {
    FeatureSpec::Hole {
        locations: vec![point],
        shape: HoleShape {
            diameter: 5.0,
            head: HoleHead::Plain,
            tip_angle: 2.0,
        },
        start: HoleStart::Part,
        end: HoleEnd::ThroughAll,
        flip: false,
        scope: vec![scope],
        thread: threaded.then_some(Thread {
            major_diameter: 6.0,
            pitch: 1.0,
            extent: ThreadExtent::Full,
            designation: None,
        }),
    }
}

/// The only view of `kind` among `views`.
fn view_of(views: &[ModelView], kind: ViewKind) -> &ModelView {
    let mut of_kind = views.iter().filter(|v| v.kind == kind);
    let view = of_kind.next().expect("a view of the kind");
    assert!(of_kind.next().is_none(), "one view of {kind:?}");
    view
}

#[test]
fn the_views_tell_the_threads_of_the_state_they_show_on_the_faces_of_its_bores() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 8.0);
    assert!(views[0].threads.is_empty(), "a block has no thread");
    let body = views[0].bodies[0].name;
    let point = point_on_top(&mut ui, [10.0, 5.0, 0.0]);
    let (holed, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: hole(point, body, true),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = holed.features.last().expect("the hole");
    assert_eq!(feature.status, FeatureStatus::Ok);
    let main = view_of(&views, ViewKind::Main);
    let [thread] = main.threads.as_slice() else {
        panic!("one thread: {:?}", main.threads)
    };
    assert_eq!(thread.feature, feature.name);
    let FeatureSpec::Hole { thread: spec, .. } = &feature.spec else {
        panic!("a hole")
    };
    assert_eq!(Some(&thread.thread), spec.as_ref());
    assert!(!thread.faces.is_empty());
    let shown: Vec<NameId> = main.bodies.iter().flat_map(|b| b.faces.iter().copied()).collect();
    for &face in &thread.faces {
        assert!(shown.contains(&face), "a face of the view");
        assert!(ui.text(face).starts_with("Hole 1 · Bore("), "{}", ui.text(face));
    }
    let hole_name = feature.name;

    // Its hole: the axis from the top of the block down into it, at the point, with the bore as its face.
    let [bored] = thread.holes.as_slice() else {
        panic!("one hole: {:?}", thread.holes)
    };
    assert_eq!(bored.direction, [0.0, 0.0, -1.0]);
    assert!(
        (0..3).all(|i| (bored.start[i] - [10.0, 5.0, 8.0][i]).abs() < 1e-9),
        "{:?}",
        bored.start
    );
    assert_eq!(bored.faces, thread.faces);

    // The preview of the hole without its thread shows none, and its input, the base view, none either.
    let (_, views, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: hole_name,
            spec: hole(point, body, false),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert!(view_of(&views, ViewKind::Preview).threads.is_empty());
    assert!(view_of(&views, ViewKind::Base).threads.is_empty());
    assert!(view_of(&views, ViewKind::Reference).threads.is_empty());
    let (_, views, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Replace {
            feature: hole_name,
            spec: hole(point, body, true),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let threads = |view: &ModelView| -> Vec<(NameId, Thread, Vec<NameId>, Vec<ThreadHoleView>)> {
        let of = |t: &ThreadView| (t.feature, t.thread.clone(), t.faces.clone(), t.holes.clone());
        view.threads.iter().map(of).collect()
    };
    assert_eq!(threads(view_of(&views, ViewKind::Preview)), threads(main));
    part(ui.send(RequestBody::EndPreview));

    // Behind the rollback marker or suppressed, the hole puts no thread on the part; back, it does again.
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::SetRollback { position: 3 },
        quality: None,
    }));
    assert!(views[0].threads.is_empty());
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::SetRollback { position: 4 },
        quality: None,
    }));
    assert_eq!(threads(&views[0]), threads(main));
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Suppress {
            feature: hole_name,
            suppressed: true,
        },
        quality: None,
    }));
    assert!(views[0].threads.is_empty());
}

/// The mass properties the session answers for `bodies` at the density `density`.
fn mass_properties(ui: &mut Ui, bodies: Vec<NameId>, density: f64) -> MassPropertiesView {
    match ui.send(RequestBody::MassProperties { bodies, density }) {
        ReplyBody::MassProperties { properties } => properties,
        other => panic!("not mass properties: {other:?}"),
    }
}

/// Asserts that the numbers of `got` are those of `want` within a millionth of their size.
fn assert_numbers(got: &[f64], want: &[f64]) {
    let scale = want.iter().fold(1.0_f64, |m, x| m.max(x.abs()));
    assert_eq!(got.len(), want.len());
    for (g, w) in got.iter().zip(want) {
        assert!((g - w).abs() <= 1e-6 * scale, "{got:?} instead of {want:?}");
    }
}

#[test]
fn the_mass_properties_of_a_block_are_those_of_its_closed_form() {
    // The block 20 × 10 × 10 in the corner of the axes at 0.001 g/mm³: 2000 mm³ weigh 2 g. About an axis through
    // its centre a block has m · (b² + c²) / 12, about an edge through a corner m · (b² + c²) / 3, and the product of
    // two coordinates at a corner is m · a b / 4.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let body = views[0].bodies[0].name;
    let measured = mass_properties(&mut ui, Vec::new(), 0.001);
    assert_eq!(measured.bodies, vec![body]);
    assert_eq!(measured.density, 0.001);
    assert_numbers(&[measured.area], &[1000.0]);
    let solids = measured.solids.expect("a solid");
    assert_numbers(&[solids.volume, solids.mass], &[2000.0, 2.0]);
    assert_numbers(&solids.center, &[10.0, 5.0, 5.0]);
    let (about_x, about_y) = (2.0 * 200.0 / 12.0, 2.0 * 500.0 / 12.0);
    assert_numbers(&solids.principal_moments, &[about_x, about_y, about_y]);
    assert_numbers(&solids.principal_axes[0], &[1.0, 0.0, 0.0]);
    assert_numbers(&solids.center_moments, &[about_x, about_y, about_y]);
    assert_numbers(&solids.center_products, &[0.0, 0.0, 0.0]);
    assert_numbers(
        &solids.origin_moments,
        &[2.0 * 200.0 / 3.0, 2.0 * 500.0 / 3.0, 2.0 * 500.0 / 3.0],
    );
    assert_numbers(&solids.origin_products, &[100.0, 50.0, 100.0]);
    // Named, the body measures the same; twice as dense, it weighs twice as much and its volume stays.
    let named = mass_properties(&mut ui, vec![body, body], 0.002);
    assert_eq!(named.bodies, vec![body]);
    let heavier = named.solids.expect("a solid");
    assert_numbers(&[heavier.volume, heavier.mass], &[2000.0, 4.0]);
    assert_numbers(&heavier.origin_products, &[200.0, 100.0, 200.0]);
}

#[test]
fn the_mass_properties_of_several_bodies_are_those_of_all_together_or_of_the_ones_asked_for() {
    // The block and its mirror image in Right, two bodies: together they are a block 40 long about the plane x = 0.
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let body = views[0].bodies[0].name;
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Mirror {
                plane: PlaneChoice::Base {
                    plane: BasePlane::Right,
                },
                seed: bodies_seed(vec![body], false),
                propagate: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let image = views[0].bodies[1].name;
    let both = mass_properties(&mut ui, Vec::new(), 0.001);
    assert_eq!(both.bodies, vec![body, image]);
    assert_numbers(&[both.area], &[2000.0]);
    let solids = both.solids.expect("two solids");
    assert_numbers(&[solids.volume, solids.mass], &[4000.0, 4.0]);
    assert_numbers(&solids.center, &[0.0, 5.0, 5.0]);
    // A block 40 × 10 × 10 of 4 g about its centre.
    assert_numbers(
        &solids.center_moments,
        &[4.0 * 200.0 / 12.0, 4.0 * 1700.0 / 12.0, 4.0 * 1700.0 / 12.0],
    );
    let one = mass_properties(&mut ui, vec![image], 0.001);
    assert_eq!(one.bodies, vec![image]);
    assert_numbers(&one.solids.expect("a solid").center, &[-10.0, 5.0, 5.0]);
}

#[test]
fn a_measurement_refuses_what_is_no_body_and_a_density_that_is_none() {
    let mut ui = Ui::new();
    let (region, _, views) = block(&mut ui, 10.0);
    let face = views[0].faces[0].face;
    for (bodies, density) in [(vec![face], 1.0), (vec![region], 1.0), (vec![NameId(9999)], 1.0)] {
        assert!(matches!(
            ui.refused(RequestBody::MassProperties { bodies, density }),
            RequestError::BadRequest { .. }
        ));
    }
    for density in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::MAX] {
        assert!(matches!(
            ui.refused(RequestBody::MassProperties {
                bodies: Vec::new(),
                density
            }),
            RequestError::BadRequest { .. }
        ));
    }
    // A part without a body has nothing to weigh.
    let mut empty = Ui::new();
    empty.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    empty.send(RequestBody::NewPart { quality: None });
    let nothing = mass_properties(&mut empty, Vec::new(), 1.0);
    assert!(nothing.bodies.is_empty() && nothing.solids.is_none());
    assert_eq!(nothing.area, 0.0);
}

/// The pairs the session answers for `bodies`, with `contacts` or without.
fn interference(ui: &mut Ui, bodies: Vec<NameId>, contacts: bool) -> BodyInterferenceView {
    match ui.send(RequestBody::Interference { bodies, contacts }) {
        ReplyBody::Interference { interference } => interference,
        other => panic!("not interference: {other:?}"),
    }
}

/// The block 20 × 10 × 10, its mirror image in Right, which lies on its side x = 0, and its copy 15 along X, which
/// shares 5 × 10 × 10 with it: the names of the three bodies.
fn block_mirrored_and_shifted(ui: &mut Ui) -> [NameId; 3] {
    let (_, _, views) = block(ui, 10.0);
    let body = views[0].bodies[0].name;
    part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Mirror {
                plane: PlaneChoice::Base {
                    plane: BasePlane::Right,
                },
                seed: bodies_seed(vec![body], false),
                propagate: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let along_x = LinearDirection {
        direction: AxisChoice::Base { axis: BaseAxis::X },
        flip: false,
        spacing: 15.0,
        count: 2,
        up_to: None,
        increment: 0.0,
        vary_sketch: false,
    };
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::LinearPattern {
                seed: bodies_seed(vec![body], false),
                first: along_x,
                second: None,
                seed_only: false,
                skip: Vec::new(),
                propagate: false,
                vary: Vary::default(),
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let bodies: Vec<NameId> = views[0].bodies.iter().map(|b| b.name).collect();
    assert_eq!(bodies.len(), 3);
    [bodies[0], bodies[1], bodies[2]]
}

#[test]
fn interference_lists_the_bodies_that_share_volume_and_on_request_those_that_touch() {
    let mut ui = Ui::new();
    let [block, image, copy] = block_mirrored_and_shifted(&mut ui);
    let found = interference(&mut ui, Vec::new(), false);
    assert_eq!(found.solids, vec![block, image, copy]);
    let [pair] = found.pairs.as_slice() else {
        panic!("one pair shares volume, got {:?}", found.pairs)
    };
    assert_eq!((pair.a, pair.b), (block, copy));
    let MeetingView::Interference {
        volume,
        centroid,
        min,
        max,
    } = pair.meeting
    else {
        panic!("interference, got {:?}", pair.meeting)
    };
    assert_numbers(&[volume], &[500.0]);
    assert_numbers(&centroid, &[17.5, 5.0, 5.0]);
    assert!(min[0] <= 15.0 + 1e-6 && max[0] >= 20.0 - 1e-6);
    // With contacts, the mirror image lies on the side of the block over 10 × 10.
    let with = interference(&mut ui, Vec::new(), true);
    let kinds: Vec<(NameId, NameId)> = with.pairs.iter().map(|p| (p.a, p.b)).collect();
    assert_eq!(kinds, vec![(block, image), (block, copy)]);
    let MeetingView::Contact {
        contact: ContactView::Area { area },
    } = with.pairs[0].meeting
    else {
        panic!("an area, got {:?}", with.pairs[0].meeting)
    };
    assert_numbers(&[area], &[100.0]);
    // The scope of two bodies apart has no pair.
    let apart = interference(&mut ui, vec![copy, image], true);
    assert_eq!(apart.solids, vec![image, copy]);
    assert!(apart.pairs.is_empty());
}

#[test]
fn the_region_of_a_pair_comes_as_meshes_where_both_share_volume() {
    let mut ui = Ui::new();
    let [block, image, copy] = block_mirrored_and_shifted(&mut ui);
    let (reply, header, envelope) = ui.send_raw(RequestBody::InterferenceRegion {
        a: block,
        b: copy,
        quality: None,
    });
    let ReplyResult::Ok {
        body: ReplyBody::InterferenceRegion { region },
    } = reply.result
    else {
        panic!("a region")
    };
    assert_eq!(region.shared.len(), 6, "the six faces of the box both share");
    assert!(region.areas.is_empty() && region.curves.is_empty());
    let shared = &header["result"]["body"]["region"]["shared"];
    for k in 0..6 {
        let positions = f32s(&envelope, &shared[k]["positions"]);
        assert!(!positions.is_empty());
        for p in positions.as_chunks::<3>().0 {
            let inside = (15.0 - 1e-4..=20.0 + 1e-4).contains(&p[0])
                && (-1e-4..=10.0 + 1e-4).contains(&p[1])
                && (-1e-4..=10.0 + 1e-4).contains(&p[2]);
            assert!(inside, "{p:?}");
        }
    }
    // A pair that only touches has an area and no region.
    let ReplyBody::InterferenceRegion { region } = ui.send(RequestBody::InterferenceRegion {
        a: block,
        b: image,
        quality: None,
    }) else {
        panic!("a region")
    };
    assert!(region.shared.is_empty());
    assert_eq!(region.areas.len(), 1);
    // A body with itself is no pair.
    assert!(matches!(
        ui.refused(RequestBody::InterferenceRegion {
            a: block,
            b: block,
            quality: None
        }),
        RequestError::BadRequest { .. }
    ));
}

#[test]
fn interference_passes_over_sheets_and_refuses_one_asked_for() {
    let mut ui = Ui::new();
    let sheets = box_of_sheets(&mut ui);
    let all = interference(&mut ui, Vec::new(), true);
    assert!(all.solids.is_empty() && all.pairs.is_empty());
    let RequestError::Refused { error } = ui.refused(RequestBody::Interference {
        bodies: vec![sheets[0]],
        contacts: false,
    }) else {
        panic!("refused for a reason of the model")
    };
    assert_eq!(error.code, "Interference.NotSolid");
    assert_eq!(error.objects, vec![sheets[0]]);
    // A name the session never gave is a bad request, as for every request about bodies.
    assert!(matches!(
        ui.refused(RequestBody::Interference {
            bodies: vec![NameId(9999), sheets[0]],
            contacts: false
        }),
        RequestError::BadRequest { .. }
    ));
}

/// The request of a STEP file of `bodies`.
fn export_step(bodies: Vec<NamedBody>) -> RequestBody {
    RequestBody::ExportStep {
        file_name: "block.step".to_string(),
        time_stamp: "2026-11-14T12:00:00".to_string(),
        product: "Block".to_string(),
        bodies,
    }
}

/// The request that inserts an import of the file `text`.
fn insert_import(text: Option<&str>) -> RequestBody {
    RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Import {
                file: "block.step".to_string(),
                text: text.map(str::to_string),
            },
            expressions: Vec::new(),
        },
        quality: None,
    }
}

#[test]
fn an_import_reads_the_solids_of_a_step_file_keeps_its_text_and_survives_the_file() {
    let mut exporter = Ui::new();
    let (_, _, views) = block(&mut exporter, 10.0);
    let body = NamedBody {
        body: views[0].bodies[0].name,
        name: "Block".to_string(),
    };
    let ReplyBody::StepFile { content } = exporter.send(export_step(vec![body])) else {
        panic!("a STEP file");
    };
    let mut ui = Ui::new();
    // A new import without its text is a bad request: there is nothing to keep.
    assert!(matches!(
        ui.refused(insert_import(None)),
        RequestError::BadRequest { .. }
    ));
    let (inserted, views) = part(ui.send(insert_import(Some(&content))));
    assert_eq!(inserted.features[0].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies.len(), 1);
    assert_eq!(views[0].bodies[0].faces.len(), 6);
    // The view names the file but does not carry its text.
    let spec = FeatureSpec::Import {
        file: "block.step".to_string(),
        text: None,
    };
    assert_eq!(inserted.features[0].spec, spec);
    // Applied without text, the spec keeps the text of the import; the name of the file is the one given.
    let import = inserted.features[0].name;
    let renamed = FeatureSpec::Import {
        file: "renamed.step".to_string(),
        text: None,
    };
    let (replaced, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Replace {
            feature: import,
            spec: renamed.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(replaced.features[0].status, FeatureStatus::Ok);
    assert_eq!(replaced.features[0].spec, renamed);
    assert_eq!(views[0].bodies[0].faces.len(), 6);
    // Saved and opened again, the part holds the text of the file.
    let ReplyBody::PartFile { content: saved } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert!(saved.contains("MANIFOLD_SOLID_BREP"));
    let (opened, opened_views) = part(Ui::new().send(RequestBody::OpenPart {
        content: saved,
        quality: None,
    }));
    assert_eq!(opened.features[0].spec, renamed);
    assert_eq!(opened.features[0].status, FeatureStatus::Ok);
    assert_eq!(opened_views[0].bodies[0].faces.len(), 6);
}

#[test]
fn an_import_of_a_file_the_reader_refuses_fails_with_the_code_of_the_reader() {
    let failure = |text: &str| {
        let mut ui = Ui::new();
        let (inserted, _) = part(ui.send(insert_import(Some(text))));
        let FeatureStatus::Failed { error } = &inserted.features[0].status else {
            panic!("the import fails: {:?}", inserted.features[0].status);
        };
        (error.code.clone(), error.numbers.clone())
    };
    assert_eq!(
        failure("solid cube\nendsolid cube\n"),
        ("Import.Step.Syntax".to_string(), vec![0.0])
    );
    let empty = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n";
    assert_eq!(failure(empty).0, "Import.Step.NoBody");
    let undefined =
        "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#7=MANIFOLD_SOLID_BREP('',#8);\nENDSEC;\nEND-ISO-10303-21;\n";
    let (code, numbers) = failure(undefined);
    assert!(code.starts_with("Import.Step."), "{code}");
    assert!(!numbers.is_empty(), "the instance the reader names: {code}");
}

#[test]
fn the_solids_of_the_part_are_exported_as_a_step_file_that_reads_back() {
    let mut ui = Ui::new();
    let (region, _, views) = block(&mut ui, 10.0);
    let body = views[0].bodies[0].name;
    let named = |body: NameId| NamedBody {
        body,
        name: "Körper 1".to_string(),
    };
    let ReplyBody::StepFile { content } = ui.send(export_step(vec![named(body)])) else {
        panic!("a STEP file");
    };
    assert!(content.contains("FILE_NAME('block.step','2026-11-14T12:00:00',"));
    assert!(content.contains("PRODUCT('Block','Block',"));
    assert!(content.contains("MANIFOLD_SOLID_BREP('K\\X2\\00F6\\X0\\rper 1',"));
    let mut world = pm_topology::World::new();
    let name = |cell| {
        let index = match cell {
            pm_exchange::ImportCell::Body(i)
            | pm_exchange::ImportCell::Face(i)
            | pm_exchange::ImportCell::Edge(i)
            | pm_exchange::ImportCell::Vertex(i) => i,
        };
        let number = u32::try_from(index).expect("few objects") + 1;
        Some(pm_naming::Name::numbered(None, pm_naming::Token::Import, number))
    };
    let read = pm_exchange::read_step(content.as_bytes(), &mut world, name).expect("the file reads back");
    assert_eq!(read.len(), 1);
    assert_eq!(world.body(read[0]).faces().count(), 6);
    // What is no body is a bad request; no body at all is refused by the writer.
    assert!(matches!(
        ui.refused(export_step(vec![named(region)])),
        RequestError::BadRequest { .. }
    ));
    let RequestError::Refused { error } = ui.refused(export_step(Vec::new())) else {
        panic!("refused for a reason of the model");
    };
    assert_eq!(error.code, "Export.NoSolid");
}

/// The request of an STL file of `bodies` with `deviation`, `angle` and `format`.
fn export_stl(bodies: Vec<NamedBody>, deviation: StlDeviationView, angle: f64, format: StlFormatView) -> RequestBody {
    RequestBody::ExportStl {
        bodies,
        accuracy: StlAccuracyView { deviation, angle },
        format,
    }
}

/// The bytes of the buffer whose entry in the header of `envelope` is `buffer`.
fn u8s<'e>(envelope: &'e [u8], buffer: &serde_json::Value) -> &'e [u8] {
    assert_eq!(buffer["$buffer"], "u8");
    let buffers = pm_protocol::split_envelope(envelope).expect("an envelope").buffers;
    let at = |key: &str| usize::try_from(buffer[key].as_u64().expect("a buffer")).expect("an offset");
    let (offset, len) = (at("offset"), at("len"));
    &buffers[offset..offset + len]
}

#[test]
fn the_solids_of_the_part_are_exported_as_an_stl_file_in_the_envelope() {
    // The block of 20 × 10 × 10 mm: twelve triangles, the deviation 1/2500 of its diagonal of √600 mm.
    let mut ui = Ui::new();
    let (region, _, views) = block(&mut ui, 10.0);
    let body = views[0].bodies[0].name;
    let named = |body: NameId| NamedBody {
        body,
        name: "Körper 1".to_string(),
    };
    let standard = StlDeviationView::Relative { fraction: 1.0 / 2500.0 };
    let (reply, header, envelope) = ui.send_raw(export_stl(vec![named(body)], standard, 0.3, StlFormatView::Binary));
    let ReplyResult::Ok {
        body: ReplyBody::StlFile {
            triangles, deviation, ..
        },
    } = reply.result
    else {
        panic!("an STL file");
    };
    assert_eq!(triangles, 12);
    assert!(
        (deviation - pm_numerics::sqrt(600.0) / 2500.0).abs() < 1e-12,
        "{deviation}"
    );
    let bytes = u8s(&envelope, &header["result"]["body"]["content"]);
    assert_eq!(bytes.len(), 84 + 50 * 12);
    let read = pm_exchange::read_stl(bytes).expect("the file reads back");
    assert!(read[0].mesh.unpaired_sides().is_empty());
    assert!((read[0].mesh.volume() - 2000.0).abs() < 1e-9);
    // ASCII names the solid as the request does, outside printable ASCII replaced.
    let (_, header, envelope) = ui.send_raw(export_stl(vec![named(body)], standard, 0.3, StlFormatView::Ascii));
    let text = u8s(&envelope, &header["result"]["body"]["content"]);
    assert!(text.starts_with(b"solid K_rper 1\n"));
    // An absolute deviation is taken as it is.
    let absolute = StlDeviationView::Absolute { mm: 0.05 };
    let ReplyBody::StlFile { deviation, .. } =
        ui.send(export_stl(vec![named(body)], absolute, 0.3, StlFormatView::Binary))
    else {
        panic!("an STL file");
    };
    assert_eq!(deviation, 0.05);
    // Numbers that are not positive and finite and what is no body are bad requests.
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        for (deviation, angle) in [
            (StlDeviationView::Relative { fraction: bad }, 0.3),
            (StlDeviationView::Absolute { mm: bad }, 0.3),
            (standard, bad),
        ] {
            assert!(matches!(
                ui.refused(export_stl(vec![named(body)], deviation, angle, StlFormatView::Binary)),
                RequestError::BadRequest { .. }
            ));
        }
    }
    for bodies in [vec![named(region)], vec![named(NameId(9999))]] {
        assert!(matches!(
            ui.refused(export_stl(bodies, standard, 0.3, StlFormatView::Binary)),
            RequestError::BadRequest { .. }
        ));
    }
    // The writer refuses no body, and a deviation that leaves no chord with the finest one.
    let RequestError::Refused { error } = ui.refused(export_stl(Vec::new(), standard, 0.3, StlFormatView::Binary))
    else {
        panic!("refused for a reason of the model");
    };
    assert_eq!(error.code, "ExportStl.NoSolid");
    let fine = StlDeviationView::Absolute { mm: 1e-9 };
    let RequestError::Refused { error } = ui.refused(export_stl(vec![named(body)], fine, 0.3, StlFormatView::Binary))
    else {
        panic!("refused for a reason of the model");
    };
    assert_eq!(error.code, "ExportStl.TooFine");
    assert_eq!(error.numbers.len(), 1);
    assert!(error.numbers[0] > 1e-9);
}

#[test]
fn a_solid_is_exported_closed_where_the_coarse_meshes_of_two_faces_cut_across_the_same_corner() {
    // The rounds of the lid meet over the corners of the block in arcs of ellipses, which the coarse accuracy samples
    // at three points: the mesh of the round on either side has the triangle between them.
    let mut ui = Ui::new();
    let (_, views) = rounded_block(&mut ui);
    let solid = NamedBody {
        body: views[0].bodies[0].name,
        name: "Rounded".to_string(),
    };
    let deviation = 1.0;
    let coarse = StlDeviationView::Absolute { mm: deviation };
    for angle in [0.3, 1.0, 3.0] {
        let (reply, header, envelope) =
            ui.send_raw(export_stl(vec![solid.clone()], coarse, angle, StlFormatView::Binary));
        assert!(matches!(reply.result, ReplyResult::Ok { .. }), "{:?}", reply.result);
        let bytes = u8s(&envelope, &header["result"]["body"]["content"]);
        let read = pm_exchange::read_stl(bytes).expect("the file reads back");
        assert!(read[0].mesh.unpaired_sides().is_empty(), "at the angle {angle}");
        // Within the deviation all over the block of 20 × 10 × 10, whose box has an area of 1000.
        assert!((read[0].mesh.volume() - 2000.0).abs() < 1000.0 * deviation);
    }
}

#[test]
fn a_transform_moves_or_copies_bodies_reports_its_failures_as_codes_and_survives_the_file() {
    // The block 20 × 10 × 10 with its centre at (10, 5, 5).
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let (body, face) = (views[0].bodies[0].name, views[0].bodies[0].faces[0]);
    let up = FeatureSpec::Transform {
        bodies: vec![body],
        motion: Motion::Along {
            direction: AxisChoice::Base { axis: BaseAxis::Z },
            distance: 7.0,
            flip: false,
        },
        copy: false,
    };
    let (moved, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: up.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(moved.features[2].status, FeatureStatus::Ok);
    assert_eq!(moved.features[2].spec, up);
    assert_eq!(ui.text(moved.features[2].name), "Transform 1");
    assert_eq!(views[0].bodies.len(), 1);
    assert_eq!(views[0].bodies[0].name, body, "a moved body keeps its name");
    let solids = mass_properties(&mut ui, vec![body], 1.0).solids.expect("a solid");
    assert_numbers(&solids.center, &[10.0, 5.0, 12.0]);

    let turned = FeatureSpec::Transform {
        bodies: vec![body],
        motion: Motion::Rotate {
            axis: AxisChoice::Base { axis: BaseAxis::Z },
            angle: std::f64::consts::FRAC_PI_2,
            flip: false,
        },
        copy: true,
    };
    let (copied, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: turned.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(copied.features[3].status, FeatureStatus::Ok);
    assert_eq!(views[0].bodies.len(), 2, "the original and its copy");

    // A planar face gives no axis to turn about, and a distance has no sign.
    let failure = |ui: &mut Ui, motion: Motion| {
        let spec = FeatureSpec::Transform {
            bodies: vec![body],
            motion,
            copy: false,
        };
        let (preview, _, _) = previewed(ui.send(RequestBody::Preview {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let FeatureStatus::Failed { error } = &preview.features[4].status else {
            panic!("fails: {:?}", preview.features[4].status);
        };
        error.clone()
    };
    let about_face = Motion::Rotate {
        axis: AxisChoice::On { reference: face },
        angle: 1.0,
        flip: false,
    };
    assert_eq!(failure(&mut ui, about_face).code, "Parameter.NoAxisLine");
    let backwards = Motion::Along {
        direction: AxisChoice::Base { axis: BaseAxis::X },
        distance: -1.0,
        flip: false,
    };
    assert_eq!(failure(&mut ui, backwards).code, "Parameter.DistanceNegative");
    let flat = Motion::Scale {
        centre: PointChoice::Origin,
        factor: 0.0,
    };
    assert_eq!(failure(&mut ui, flat).code, "Parameter.ScaleNotPositive");
    let refused = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Transform {
                bodies: Vec::new(),
                motion: Motion::Translate {
                    vector: [1.0, 0.0, 0.0],
                },
                copy: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");

    // Back down by a vector, and by nothing from the origin to the origin: every motion goes into the file.
    let back = FeatureSpec::Transform {
        bodies: vec![body],
        motion: Motion::Translate {
            vector: [0.0, 0.0, -7.0],
        },
        copy: false,
    };
    let still = FeatureSpec::Transform {
        bodies: vec![body],
        motion: Motion::Between {
            from: PointChoice::Origin,
            to: PointChoice::Origin,
        },
        copy: false,
    };
    // Half as large about the origin and twice as large again: the block where it was.
    let scaled = |factor| FeatureSpec::Transform {
        bodies: vec![body],
        motion: Motion::Scale {
            centre: PointChoice::Origin,
            factor,
        },
        copy: false,
    };
    let (shrink, grow) = (scaled(0.5), scaled(2.0));
    for spec in [back.clone(), still.clone(), shrink.clone(), grow.clone()] {
        let (done, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        assert!(done.features.iter().all(|f| f.status == FeatureStatus::Ok));
    }
    let solids = mass_properties(&mut ui, vec![body], 1.0).solids.expect("a solid");
    assert_numbers(&solids.center, &[10.0, 5.0, 5.0]);

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (reopened, views) = part(ui.send(RequestBody::OpenPart { content, quality: None }));
    let specs: Vec<&FeatureSpec> = reopened.features[2..].iter().map(|f| &f.spec).collect();
    assert_eq!(
        specs,
        [&up, &turned, &back, &still, &shrink, &grow],
        "the same names in the same session"
    );
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert_eq!(views[0].bodies.len(), 2);
}

#[test]
fn a_spline_arrives_over_the_wire_bounds_regions_and_survives_the_part_file() {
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
    // An arch with a handle at its start (the derivative (0, 12) there), closed by a line, and a closed spline beside it.
    let open = SplineEndsSpec::Open {
        start: Some(created(6)),
        end: None,
    };
    let corners = [
        [0.0, 0.0],
        [5.0, 4.0],
        [10.0, 0.0],
        [20.0, 0.0],
        [26.0, 1.0],
        [23.0, 6.0],
    ];
    let mut ops: Vec<SketchOp> = corners
        .iter()
        .map(|&[x, y]| SketchOp::AddPoint { position: [x, y, 0.0] })
        .collect();
    ops.push(SketchOp::AddPoint {
        position: [0.0, 4.0, 0.0],
    });
    ops.push(SketchOp::AddEntity {
        geometry: EntitySpec::InterpolatingSpline {
            points: vec![created(0), created(1), created(2)],
            ends: open,
            nodes: None,
        },
        construction: false,
    });
    ops.push(SketchOp::AddEntity {
        geometry: EntitySpec::Line {
            start: created(2),
            end: created(0),
        },
        construction: false,
    });
    ops.push(SketchOp::AddEntity {
        geometry: EntitySpec::InterpolatingSpline {
            points: vec![created(3), created(4), created(5)],
            ends: SplineEndsSpec::Closed,
            nodes: None,
        },
        construction: false,
    });
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    // Per spline its fit points, which ends have a handle (none for a closed one) and its nodes; a new session numbers
    // the names anew.
    type Spline = (usize, Option<[bool; 2]>, Option<Vec<f64>>);
    let splines = |view: &SketchView| -> Vec<Spline> {
        view.entities
            .iter()
            .filter_map(|e| match &e.geometry {
                EntitySpec::InterpolatingSpline { points, ends, nodes } => {
                    let handles = match ends {
                        SplineEndsSpec::Open { start, end } => Some([start.is_some(), end.is_some()]),
                        SplineEndsSpec::Closed => None,
                    };
                    Some((points.len(), handles, nodes.clone()))
                }
                _ => None,
            })
            .collect()
    };
    assert_eq!(splines(&drawn), vec![(3, Some([true, false]), None), (3, None, None)]);
    assert_eq!(drawn.regions.len(), 2);
    // Split at its fit point: the pieces have the parameters of the original, which the file keeps.
    let (entity, at) = drawn
        .entities
        .iter()
        .find_map(|e| match &e.geometry {
            EntitySpec::InterpolatingSpline {
                points,
                ends: SplineEndsSpec::Open { .. },
                ..
            } => Some((e.name, points[1])),
            _ => None,
        })
        .expect("the open spline");
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::Split {
            entity: SketchRef::Name { name: entity },
            at: SplitPlaceSpec::At {
                point: SketchRef::Name { name: at },
            },
        }],
    }));
    let pieces: Vec<Spline> = splines(&drawn)
        .into_iter()
        .filter(|(_, ends, _)| ends.is_some())
        .collect();
    // The first piece keeps the handle of the start, and both have one at the cut.
    assert_eq!(
        pieces,
        vec![
            (2, Some([true, true]), Some(vec![0.0, 1.0])),
            (2, Some([true, false]), Some(vec![0.0, 1.0]))
        ]
    );
    assert_eq!(drawn.regions.len(), 2);
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    fresh.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (opened, _) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
    let (again, _) = sketch(fresh.send(RequestBody::OpenSketch {
        feature: opened.features[0].name,
        quality: None,
    }));
    assert_eq!(splines(&again), splines(&drawn));
    assert_eq!(again.regions.len(), 2);
}

#[test]
fn a_spline_by_control_points_arrives_with_its_polygon_and_its_pieces_survive_the_part_file() {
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
    let corners = [
        [0.0, 0.0],
        [2.0, 4.0],
        [5.0, 5.0],
        [8.0, -1.0],
        [11.0, 0.0],
        [13.0, 3.0],
    ];
    let mut ops: Vec<SketchOp> = corners
        .iter()
        .map(|&[x, y]| SketchOp::AddPoint { position: [x, y, 0.0] })
        .collect();
    ops.push(SketchOp::AddEntity {
        geometry: EntitySpec::ControlPointSpline {
            points: (0..6).map(created).collect(),
            degree: 3,
            closed: false,
            knots: None,
        },
        construction: false,
    });
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    // Per spline its number of points, its degree and its knots; the construction lines of the polygons.
    type Spline = (usize, u32, Option<Vec<f64>>);
    let splines = |view: &SketchView| -> Vec<Spline> {
        view.entities
            .iter()
            .filter_map(|e| match &e.geometry {
                EntitySpec::ControlPointSpline {
                    points, degree, knots, ..
                } => Some((points.len(), *degree, knots.clone())),
                _ => None,
            })
            .collect()
    };
    let legs = |view: &SketchView| view.entities.iter().filter(|e| e.construction).count();
    assert_eq!(splines(&drawn), vec![(6, 3, None)]);
    assert_eq!(legs(&drawn), 5);
    let entity = drawn
        .entities
        .iter()
        .find(|e| matches!(e.geometry, EntitySpec::ControlPointSpline { .. }))
        .expect("the spline")
        .name;
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::Split {
            entity: SketchRef::Name { name: entity },
            at: SplitPlaceSpec::Nearest {
                position: [6.0, 2.5, 0.0],
            },
        }],
    }));
    let pieces = splines(&drawn);
    assert_eq!(pieces.len(), 2);
    assert!(pieces.iter().all(|(_, degree, knots)| *degree == 3 && knots.is_some()));
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    fresh.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (opened, _) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
    let (again, _) = sketch(fresh.send(RequestBody::OpenSketch {
        feature: opened.features[0].name,
        quality: None,
    }));
    assert_eq!(splines(&again), splines(&drawn));
    assert_eq!(legs(&again), legs(&drawn));
    // A point inserted, the degree raised: the points and legs come with the spline; a quartic does not convert.
    let piece = again
        .entities
        .iter()
        .find(|e| matches!(e.geometry, EntitySpec::ControlPointSpline { .. }))
        .expect("a piece")
        .name;
    let (inserted, _) = sketch(fresh.send(RequestBody::EditSketch {
        ops: vec![SketchOp::InsertSplinePoint {
            entity: SketchRef::Name { name: piece },
            position: [2.0, 2.5, 0.0],
        }],
    }));
    let (raised, _) = sketch(fresh.send(RequestBody::EditSketch {
        ops: vec![SketchOp::RaiseSplineDegree {
            entity: SketchRef::Name { name: piece },
        }],
    }));
    let of = |view: &SketchView| {
        splines(view)
            .into_iter()
            .map(|(points, degree, _)| (points, degree))
            .max()
            .expect("splines")
    };
    let (points, degree) = of(&again);
    assert_eq!(of(&inserted), (points + 1, degree));
    assert_eq!(of(&raised).1, degree + 1);
    assert_eq!(legs(&raised), legs(&again) + raised.points.len() - again.points.len());
    let refused = fresh.refused(RequestBody::EditSketch {
        ops: vec![SketchOp::ConvertSpline {
            entity: SketchRef::Name { name: piece },
        }],
    });
    let RequestError::Sketch { error } = refused else {
        panic!("not an error of the sketch: {refused:?}");
    };
    assert_eq!(error.code, "Sketch.NotCubic");
}

#[test]
fn a_bridge_arrives_over_the_wire_and_its_constraints_survive_the_part_file() {
    use pm_protocol::measure::ContinuityLevel;
    use pm_protocol::sketch::{BridgeContactSpec, BridgeEndSpec};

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
    let mut ops: Vec<SketchOp> = [[-8.0, 1.0], [0.0, 0.0], [10.0, 3.0], [16.0, 6.0]]
        .iter()
        .map(|&[x, y]| SketchOp::AddPoint { position: [x, y, 0.0] })
        .collect();
    for (start, end) in [(0, 1), (2, 3)] {
        ops.push(SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: created(start),
                end: created(end),
            },
            construction: false,
        });
    }
    let end = |curve, end, continuity| BridgeEndSpec {
        curve: created(curve),
        contact: BridgeContactSpec::End { point: created(end) },
        continuity,
        tension: 1.0,
    };
    ops.push(SketchOp::Bridge {
        ends: [end(4, 1, ContinuityLevel::G1), end(5, 2, ContinuityLevel::G2)],
    });
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    // A spline of degree 1 + 2 + 1 = 4, tangent at one end and curvature continuous at the other, each with its tension.
    let degree = drawn.entities.iter().find_map(|e| match &e.geometry {
        EntitySpec::ControlPointSpline { degree, .. } => Some(*degree),
        _ => None,
    });
    assert_eq!(degree, Some(4));
    let kinds = |view: &SketchView| {
        let mut kinds: Vec<String> = view
            .constraints
            .iter()
            .map(|c| {
                format!("{:?}", c.constraint)
                    .split_whitespace()
                    .next()
                    .unwrap_or_default()
                    .to_string()
            })
            .collect();
        kinds.sort();
        kinds
    };
    assert_eq!(
        kinds(&drawn),
        ["CurvatureContinuous", "DistanceRatio", "DistanceRatio", "Tangent"].map(String::from)
    );
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    fresh.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (opened, _) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
    let (again, _) = sketch(fresh.send(RequestBody::OpenSketch {
        feature: opened.features[0].name,
        quality: None,
    }));
    assert_eq!(kinds(&again), kinds(&drawn));
}

#[test]
fn a_file_with_a_derivative_at_the_end_of_a_spline_opens_with_a_handle_there() {
    // A file written before a spline had handles keeps the derivative at its end: read, it is a handle a third of it
    // before the end, with its leg, and the spline keeps its shape.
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
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    let entities = file["features"][0]["content"]["sketch"]["entities"]
        .as_array_mut()
        .expect("the entities of the sketch");
    let spline = entities
        .iter_mut()
        .find(|e| e["geometry"]["type"] == "interpolatingSpline")
        .expect("the spline");
    spline["geometry"]["ends"]["end"] = serde_json::json!([3.0, -6.0]);
    let mut fresh = Ui::new();
    fresh.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (opened, _) = part(fresh.send(RequestBody::OpenPart {
        content: file.to_string(),
        quality: None,
    }));
    let (again, _) = sketch(fresh.send(RequestBody::OpenSketch {
        feature: opened.features[0].name,
        quality: None,
    }));
    assert_eq!(again.points.len(), drawn.points.len() + 1, "the handle");
    assert_eq!(again.entities.len(), drawn.entities.len() + 1, "its leg");
    let handle = again
        .entities
        .iter()
        .find_map(|e| match &e.geometry {
            EntitySpec::InterpolatingSpline {
                ends: SplineEndsSpec::Open { start: None, end },
                ..
            } => *end,
            _ => None,
        })
        .expect("a handle at the end");
    let at = again
        .points
        .iter()
        .find(|p| p.name == handle)
        .expect("the handle is a point")
        .position;
    // The end (10, 0) less a third of the derivative (3, −6).
    assert!((at[0] - 9.0).abs() < 1e-9 && (at[1] - 2.0).abs() < 1e-9, "{at:?}");
}

/// The request that gives the session the sample font under a name.
fn add_font(name: &str) -> RequestBody {
    RequestBody::AddFont {
        name: name.to_string(),
        data: Bytes(pm_font::test_support::FontBuilder::sample().build()),
    }
}

#[test]
fn a_text_arrives_over_the_wire_bounds_regions_changes_and_survives_the_part_file() {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(add_font("Sample.ttf"));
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
    // "AO" in the sample font of the session: the square of A and the round outline of O, each one contour.
    let ops = vec![
        SketchOp::AddPoint {
            position: [0.0, 0.0, 0.0],
        },
        SketchOp::AddPoint {
            position: [0.0, 7.2, 0.0],
        },
        SketchOp::AddEntity {
            geometry: EntitySpec::Text {
                origin: created(0),
                top: created(1),
                text: "AO".to_string(),
                font: "Sample.ttf".to_string(),
            },
            construction: false,
        },
    ];
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch { ops }));
    let texts = |view: &SketchView| -> Vec<(String, String, usize)> {
        view.entities
            .iter()
            .filter_map(|e| match &e.geometry {
                EntitySpec::Text { text, font, .. } => Some((text.clone(), font.clone(), e.polylines.len())),
                _ => None,
            })
            .collect()
    };
    // One polyline per contour.
    assert_eq!(texts(&drawn), vec![("AO".to_string(), "Sample.ttf".to_string(), 2)]);
    assert_eq!(drawn.regions.len(), 2);
    let text = drawn
        .entities
        .iter()
        .find(|e| matches!(e.geometry, EntitySpec::Text { .. }))
        .expect("the text")
        .name;
    let (changed, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::SetText {
            entity: SketchRef::Name { name: text },
            text: "A\nA".to_string(),
            font: "Sample.ttf".to_string(),
        }],
    }));
    assert_eq!(texts(&changed), vec![("A\nA".to_string(), "Sample.ttf".to_string(), 2)]);
    // The view tells the characters the font lacks, as it draws a box for each.
    let missing = |view: &SketchView| view.entities.iter().find_map(|e| e.missing_characters.clone());
    assert_eq!(missing(&changed), None);
    let (typed, _) = sketch(ui.send(RequestBody::PreviewSketch {
        ops: vec![SketchOp::SetText {
            entity: SketchRef::Name { name: text },
            text: "本A本".to_string(),
            font: "Sample.ttf".to_string(),
        }],
    }));
    assert_eq!(missing(&typed), Some("本".to_string()));
    assert_eq!(texts(&typed)[0].2, 3);
    ui.send(RequestBody::EndSketchPreview);
    part(ui.send(RequestBody::FinishSketch { quality: None }));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    fresh.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    // Without the font the file is refused; the session goes on, and opens it once it has the font.
    let open = RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    };
    let RequestError::Refused { error } = fresh.refused(open) else {
        panic!("a refusal")
    };
    assert_eq!(error.code, "Font.Missing");
    fresh.send(add_font("Sample.ttf"));
    let (opened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    let (again, _) = sketch(fresh.send(RequestBody::OpenSketch {
        feature: opened.features[0].name,
        quality: None,
    }));
    assert_eq!(texts(&again), texts(&changed));
    assert_eq!(again.regions.len(), 2);
}

#[test]
fn a_text_is_placed_by_its_origin_and_height_in_a_font_the_session_was_given() {
    let mut ui = Ui::new();
    sketch_beside_a_block(&mut ui);
    let place = |font: &str| RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [40.0, 40.0, 0.0],
            },
            SketchOp::AddShape {
                shape: ShapeSpec::Text {
                    origin: created(0),
                    height: 7.2,
                    text: "AO".to_string(),
                    font: font.to_string(),
                },
                construction: false,
            },
        ],
    };
    let refused = |ui: &mut Ui, body: RequestBody| {
        let RequestError::Refused { error } = ui.refused(body) else {
            panic!("a refusal")
        };
        error.code
    };
    assert_eq!(refused(&mut ui, place("Sample.ttf")), "Font.Missing");
    assert_eq!(ui.send(add_font("Sample.ttf")), ReplyBody::FontAdded);
    // The same font again changes nothing; another one of its name and a file that is no font are refused.
    assert_eq!(ui.send(add_font("Sample.ttf")), ReplyBody::FontAdded);
    let add = |name: &str, data: Vec<u8>| RequestBody::AddFont {
        name: name.to_string(),
        data: Bytes(data),
    };
    assert_eq!(refused(&mut ui, add("Sample.ttf", vec![1, 2, 3])), "Font.Taken");
    assert_eq!(refused(&mut ui, add("Other.ttf", vec![1, 2, 3])), "Font.Malformed");
    let huge = vec![0; pm_font::MAX_FONT_BYTES + 1];
    assert_eq!(refused(&mut ui, add("Other.ttf", huge)), "Font.TooLarge");
    let (drawn, _) = sketch(ui.send(place("Sample.ttf")));
    let [text, top] = drawn.created[1][..] else {
        panic!("the text and its top, got {:?}", drawn.created[1]);
    };
    let entity = drawn.entities.iter().find(|e| e.name == text).expect("the text");
    let expected = EntitySpec::Text {
        origin: drawn.created[0][0],
        top,
        text: "AO".to_string(),
        font: "Sample.ttf".to_string(),
    };
    assert_eq!(entity.geometry, expected);
    let above = drawn.points.iter().find(|p| p.name == top).expect("the top");
    assert_eq!(above.position, [40.0, 47.2, 0.0]);
}

/// The values of the `f32` buffer whose entry in the header of `envelope` is `buffer`.
fn f32s(envelope: &[u8], buffer: &serde_json::Value) -> Vec<f32> {
    let buffers = pm_protocol::split_envelope(envelope).expect("an envelope").buffers;
    let at = |key: &str| usize::try_from(buffer[key].as_u64().expect("a buffer")).expect("an offset");
    let (offset, len) = (at("offset"), at("len"));
    buffers[offset..offset + 4 * len]
        .as_chunks::<4>()
        .0
        .iter()
        .map(|&b| f32::from_le_bytes(b))
        .collect()
}

/// A part with a cylinder of radius 5 and height 10 extruded from a sketch, and a Surface Sketch on its mantle with
/// its origin at the seam, 4 above the bottom: the sketch the cylinder is extruded from, the Surface Sketch and the
/// mantle.
fn surface_sketch_on_a_mantle(ui: &mut Ui) -> (NameId, NameId, NameId) {
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let views = extruded_cylinder(ui);
    let mantle = views[0].faces.iter().find(|f| !f.planar).expect("the mantle").face;
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::SurfaceSketch {
                faces: vec![mantle],
                origin: SurfaceOrigin::Near {
                    face: 0,
                    point: [5.5, 0.0, 4.0],
                },
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    (inserted.features[0].name, inserted.features[2].name, mantle)
}

#[test]
fn the_faces_a_surface_sketch_can_take_next_are_joined_along_smooth_edges_in_the_input_of_the_sketch() {
    let mut ui = Ui::new();
    let (fillet, views) = rounded_block(&mut ui);
    // The lid itself, not a round named after it.
    let faces = &views[0].bodies[0].faces;
    let lid = *faces
        .iter()
        .find(|&&f| ui.text(f).starts_with("Extrude 1 · End("))
        .expect("the lid");
    let bottom = face_named(&ui, &views[0], "Start(");
    let neighbours = |ui: &mut Ui, feature: Option<NameId>, faces: Vec<NameId>| match ui
        .send(RequestBody::SmoothNeighbours { feature, faces })
    {
        ReplyBody::SmoothNeighbours { adjacent, reachable } => (adjacent, reachable),
        other => panic!("not the neighbours: {other:?}"),
    };
    // The rounds of the lid are adjacent; the sides beyond them are reachable through the rounds; the bottom lies
    // behind sharp Edges. Nearest first.
    let (adjacent, reachable) = neighbours(&mut ui, None, vec![lid]);
    assert!(!adjacent.is_empty());
    assert_eq!(reachable[..adjacent.len()], adjacent[..]);
    let mut others: Vec<NameId> = views[0].bodies[0]
        .faces
        .iter()
        .copied()
        .filter(|&f| f != lid && f != bottom)
        .collect();
    others.sort();
    let mut reached = reachable.clone();
    reached.sort();
    assert_eq!(reached, others, "every Face but the lid and the bottom");
    // In the input of the fillet the lid meets its sides at sharp Edges: nothing is offered.
    assert_eq!(neighbours(&mut ui, Some(fillet), vec![lid]), (vec![], vec![]));
    // A name that is no Face is refused.
    let edge = views[0].faces[0].edges[0].edge;
    assert!(matches!(
        ui.refused(RequestBody::SmoothNeighbours {
            feature: None,
            faces: vec![edge],
        }),
        RequestError::BadRequest { .. }
    ));
}

#[test]
fn a_surface_sketch_sends_its_faces_in_the_flat_and_the_turns_as_far_as_it_reaches() {
    let mut ui = Ui::new();
    let (planar, surface_sketch, mantle) = surface_sketch_on_a_mantle(&mut ui);
    // A sketch in a plane adds nothing.
    let (planar, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: planar,
        quality: None,
    }));
    assert_eq!(planar.surface, None);
    let (reply, header, envelope) = ui.send_raw(RequestBody::OpenSketch {
        feature: surface_sketch,
        quality: None,
    });
    let ReplyResult::Ok { body } = reply.result else {
        panic!("opened")
    };
    let (opened, _) = sketch(body);
    let surface = opened.surface.as_ref().expect("a Surface Sketch adds its Faces");
    assert_eq!((surface.face_count, surface.goes_around), (1, true));
    assert_eq!(surface.largest_strain, None, "a cylinder unrolls");
    assert_eq!(surface.largest_angle_change, None, "and keeps every angle");
    let laid = surface
        .laid
        .as_ref()
        .expect("the reply that opens the sketch lays its Faces");
    assert_eq!(laid.faces.len(), 1);
    assert_eq!(laid.faces[0].face, mantle);
    // Every corner has a point in the flat and one on the mantle; the triangles of the flat hold the area of the
    // mantle once.
    let face = &header["result"]["body"]["sketch"]["surface"]["laid"]["faces"][0];
    let flat = f32s(&envelope, &face["flat"]);
    let positions = f32s(&envelope, &face["positions"]);
    assert_eq!(flat.len() / 2, positions.len() / 3);
    assert_eq!(f32s(&envelope, &face["normals"]).len(), positions.len());
    // An unrolled Face changes no length and no angle anywhere: what the strain tint shows is zero at every corner.
    let changes = f32s(&envelope, &face["changes"]);
    assert_eq!(changes.len(), flat.len());
    assert!(changes.iter().all(|c| c.abs() < 1e-6), "{:?}", &changes[..4]);
    for p in positions.as_chunks::<3>().0 {
        let radius = pm_numerics::Vec2::new(f64::from(p[0]), f64::from(p[1])).length();
        assert!(
            (radius - 5.0).abs() < 0.05 && p[2] > -1e-4 && p[2] < 10.0 + 1e-4,
            "{p:?}"
        );
    }
    let triangles = face["triangles"]["len"].as_u64().expect("a buffer");
    assert!(triangles > 0 && triangles % 3 == 0);
    // The main turn ends twice, along the height of the mantle; no Edge joins it to itself inside.
    assert_eq!((laid.ends.len(), laid.joins.len()), (2, 0));
    // The turns: the main one as it is, and beside it as far as the sketch reaches and one more on each side, each
    // labelled at its middle; a cylinder has no cut.
    let numbers: Vec<i32> = surface.turns.iter().map(|t| t.turn).collect();
    assert!(numbers.windows(2).all(|w| w[1] == w[0] + 1), "{numbers:?}");
    assert!(numbers.contains(&-1) && numbers.contains(&1), "{numbers:?}");
    let circumference = std::f64::consts::TAU * 5.0;
    for turn in &surface.turns {
        let [c, s, x, y] = turn.motion;
        assert!(
            (c - 1.0).abs() < 1e-12 && s.abs() < 1e-12 && y.abs() < 1e-9,
            "{:?}",
            turn.motion
        );
        assert!(
            (x - f64::from(turn.turn) * circumference).abs() < 1e-9,
            "{:?}",
            turn.motion
        );
        assert_eq!(turn.label.is_some(), turn.turn != 0);
        assert_eq!(turn.clip, None);
    }
    assert_eq!(surface.cut, None);
    // The rings of the boundary lie on the main turn from end to end and touch the turns beside it, and one more is
    // shown on each side; the main turn's label lies at its middle, and the others a turn apart.
    assert_eq!(numbers, [-2, -1, 0, 1, 2]);
    let label = surface.turns[3].label.expect("turn 1 is labelled");
    assert!((label[0] - circumference).abs() < 1e-6, "{label:?}");
    // A point three and a quarter turns on takes the turns shown that far, and one more.
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [3.25 * circumference, 0.0, 0.0],
        }],
    }));
    let surface = drawn.surface.as_ref().expect("still a Surface Sketch");
    let farther: Vec<i32> = surface.turns.iter().map(|t| t.turn).collect();
    assert_eq!(farther, [-2, -1, 0, 1, 2, 3, 4]);
    // The laid Faces came with the opening; the edit does not send them again.
    assert_eq!(surface.laid, None);
}

/// The values of the `u32` buffer whose entry in the header of `envelope` is `buffer`.
fn u32s(envelope: &[u8], buffer: &serde_json::Value) -> Vec<u32> {
    let buffers = pm_protocol::split_envelope(envelope).expect("an envelope").buffers;
    let at = |key: &str| usize::try_from(buffer[key].as_u64().expect("a buffer")).expect("an offset");
    let (offset, len) = (at("offset"), at("len"));
    buffers[offset..offset + 4 * len]
        .as_chunks::<4>()
        .0
        .iter()
        .map(|&b| u32::from_le_bytes(b))
        .collect()
}

/// The signed area of the triangles `triangles` over the points `points`, `stride` values per point of which the
/// first two are x and y.
fn area_in_plane(points: &[f32], stride: usize, triangles: &[u32]) -> f64 {
    let at = |i: u32| {
        let k = stride * i as usize;
        (f64::from(points[k]), f64::from(points[k + 1]))
    };
    triangles
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(at);
            ((b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)) / 2.0
        })
        .sum()
}

#[test]
fn the_regions_of_a_surface_sketch_lie_on_its_laid_faces_while_open_and_on_its_faces_in_the_model() {
    let mut ui = Ui::new();
    let (_, surface_sketch, _) = surface_sketch_on_a_mantle(&mut ui);
    let (reply, header, envelope) = ui.send_raw(RequestBody::OpenSketch {
        feature: surface_sketch,
        quality: None,
    });
    let ReplyResult::Ok { body } = reply.result else {
        panic!("opened")
    };
    let (opened, _) = sketch(body);
    // Without a curve the mantle is one region, bounded by its rims.
    assert_eq!(opened.regions.len(), 1);
    assert!(opened.regions[0].laid.is_some() && !opened.regions[0].in_sketch_profile);
    let laid = &header["result"]["body"]["sketch"]["surface"]["laid"]["faces"][0];
    let (laid_flat, laid_triangles) = (f32s(&envelope, &laid["flat"]), u32s(&envelope, &laid["triangles"]));
    let whole = area_in_plane(&laid_flat, 2, &laid_triangles);
    // A ring around the mantle, 2 above its middle, cuts it into two bands.
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [1.0, 2.0, 0.0],
        }],
    }));
    let point = drawn.created[0][0];
    let (reply, header, envelope) = ui.send_raw(RequestBody::EditSketch {
        ops: vec![SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: SketchRef::Name { name: point },
                end: SketchRef::OnTurn {
                    of: TurnedRef::Name { name: point },
                    turn: 1,
                },
            },
            construction: false,
        }],
    });
    let ReplyResult::Ok { body } = reply.result else {
        panic!("drawn")
    };
    let (ringed, _) = sketch(body);
    assert_eq!(ringed.regions.len(), 2);
    let mut areas = Vec::new();
    let mut heights = Vec::new();
    for region in header["result"]["body"]["sketch"]["regions"]
        .as_array()
        .expect("regions")
    {
        let positions = f32s(&envelope, &region["positions"]);
        let on = u32s(&envelope, &region["laid"]["triangles"]);
        let weights = f32s(&envelope, &region["laid"]["weights"]);
        let corners = positions.len() / 3;
        assert!(corners > 0 && on.len() == 2 * corners && weights.len() == 3 * corners);
        // Every corner lies in a triangle of the laid mantle, at the point its weights give there, in the plane of the
        // sketch.
        for c in 0..corners {
            let (face, t) = (on[2 * c], on[2 * c + 1] as usize);
            assert_eq!(face, 0);
            assert!(3 * t < laid_triangles.len());
            let (mut x, mut y) = (0.0, 0.0);
            for k in 0..3 {
                let corner = laid_triangles[3 * t + k] as usize;
                x += weights[3 * c + k] * laid_flat[2 * corner];
                y += weights[3 * c + k] * laid_flat[2 * corner + 1];
            }
            assert!(
                (x - positions[3 * c]).abs() < 1e-3 && (y - positions[3 * c + 1]).abs() < 1e-3,
                "corner {c}"
            );
            assert_eq!(positions[3 * c + 2], 0.0);
        }
        let triangles = u32s(&envelope, &region["triangles"]);
        areas.push(area_in_plane(&positions, 3, &triangles));
        let ys: Vec<f32> = positions.iter().skip(1).step_by(3).copied().collect();
        heights.push((
            ys.iter().copied().fold(f32::INFINITY, f32::min),
            ys.iter().copied().fold(f32::NEG_INFINITY, f32::max),
        ));
    }
    // The bands cover the mantle in the flat once, one below the ring and one above; the origin lies 4 above the
    // bottom of the mantle and 6 below its top.
    assert!(
        (areas.iter().sum::<f64>() - whole).abs() < 1e-4 * whole,
        "{areas:?} of {whole}"
    );
    heights.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert!(
        (heights[0].0 + 4.0).abs() < 1e-3 && (heights[0].1 - 2.0).abs() < 1e-3,
        "{heights:?}"
    );
    assert!(
        (heights[1].0 - 2.0).abs() < 1e-3 && (heights[1].1 - 6.0).abs() < 1e-3,
        "{heights:?}"
    );
    // Closed, the model view draws the bands on the mantle, in world coordinates.
    let (reply, header, envelope) = ui.send_raw(RequestBody::FinishSketch { quality: None });
    assert!(matches!(reply.result, ReplyResult::Ok { .. }));
    let sketches = header["result"]["body"]["views"][0]["sketches"]
        .as_array()
        .expect("sketches");
    let display = sketches
        .iter()
        .find(|s| s["feature"].as_u64() == Some(u64::from(surface_sketch.0)))
        .expect("the Surface Sketch is shown");
    let regions = display["regions"].as_array().expect("regions");
    assert_eq!(regions.len(), 2);
    for region in regions {
        assert!(region["laid"].is_null());
        let positions = f32s(&envelope, &region["positions"]);
        assert!(!positions.is_empty());
        for p in positions.as_chunks::<3>().0 {
            let radius = pm_numerics::Vec2::new(f64::from(p[0]), f64::from(p[1])).length();
            assert!(
                radius < 5.0 + 1e-4 && radius > 4.9 && p[2] > -1e-4 && p[2] < 10.0 + 1e-4,
                "{p:?}"
            );
        }
    }
}

#[test]
fn unwrap_stages_move_the_faces_of_a_surface_sketch_from_the_mantle_into_its_plane_and_its_turns() {
    let mut ui = Ui::new();
    let (planar, surface_sketch, _) = surface_sketch_on_a_mantle(&mut ui);
    let stage_of = |ui: &mut Ui, stage: f64| {
        let (reply, header, envelope) = ui.send_raw(RequestBody::UnwrapStage { stage });
        let ReplyResult::Ok {
            body: ReplyBody::UnwrapStage { stage: view },
        } = reply.result
        else {
            panic!("not a stage: {:?}", reply.result)
        };
        (view, header["result"]["body"]["stage"]["faces"][0].clone(), envelope)
    };
    // Nothing to unwrap without a sketch, and in a sketch in a plane.
    assert!(matches!(
        ui.refused(RequestBody::UnwrapStage { stage: 0.5 }),
        RequestError::WrongState { code } if code == "SketchOpen"
    ));
    sketch(ui.send(RequestBody::OpenSketch {
        feature: planar,
        quality: None,
    }));
    assert!(matches!(
        ui.refused(RequestBody::UnwrapStage { stage: 0.5 }),
        RequestError::WrongState { code } if code == "SurfaceSketchOpen"
    ));
    ui.send(RequestBody::CancelSketch);
    let (reply, header, envelope) = ui.send_raw(RequestBody::OpenSketch {
        feature: surface_sketch,
        quality: None,
    });
    let ReplyResult::Ok { body } = reply.result else {
        panic!("opened")
    };
    let (opened, _) = sketch(body);
    let laid = &header["result"]["body"]["sketch"]["surface"]["laid"]["faces"][0];
    let (flat, positions) = (f32s(&envelope, &laid["flat"]), f32s(&envelope, &laid["positions"]));
    let frame = opened.frame;
    // On the mantle at the start, on every turn the view shows as on the main one; in the plane of the sketch at the
    // end, on every turn where the flat has it.
    let (start, face, at_start) = stage_of(&mut ui, 0.0);
    assert_eq!((start.stage, start.turns.as_slice()), (0.0, [-2, -1, 1, 2].as_slice()));
    assert_eq!(start.faces.len(), 1);
    let on_mantle = f32s(&at_start, &face["positions"]);
    assert_eq!(on_mantle.len(), positions.len());
    for (p, q) in on_mantle.iter().zip(&positions) {
        assert!((p - q).abs() < 0.05, "{p} against {q}");
    }
    for k in 0..start.turns.len() {
        let on_turn = f32s(&at_start, &face["onTurns"][k]);
        assert_eq!(on_turn.len(), on_mantle.len());
        assert!(on_turn.iter().zip(&on_mantle).all(|(p, q)| (p - q).abs() < 1e-5));
    }
    let (_, face, at_end) = stage_of(&mut ui, 1.0);
    let in_plane = f32s(&at_end, &face["positions"]);
    let circumference = std::f64::consts::TAU * 5.0;
    for (turn, points) in [(0, in_plane.clone()), (-2, f32s(&at_end, &face["onTurns"][0]))] {
        for (p, q) in points.as_chunks::<3>().0.iter().zip(flat.as_chunks::<2>().0) {
            let x = f64::from(q[0]) + f64::from(turn) * circumference;
            let y = f64::from(q[1]);
            for axis in 0..3 {
                let expected = frame.origin[axis] + frame.x[axis] * x + frame.y[axis] * y;
                assert!((f64::from(p[axis]) - expected).abs() < 1e-3, "turn {turn}: {p:?}");
            }
        }
    }
    let normals = f32s(&at_end, &face["normals"]);
    for n in normals.as_chunks::<3>().0 {
        assert!(
            (0..3).all(|axis| (f64::from(n[axis]) - frame.z[axis]).abs() < 1e-6),
            "{n:?}"
        );
    }
    // Halfway it lies between: off the mantle and off the plane.
    let (_, face, halfway) = stage_of(&mut ui, 0.5);
    let between = f32s(&halfway, &face["positions"]);
    assert!(between.iter().zip(&on_mantle).any(|(p, q)| (p - q).abs() > 0.1));
    assert!(between.iter().zip(&in_plane).any(|(p, q)| (p - q).abs() > 0.1));
    assert_eq!(
        f32s(&halfway, &face["sideNormals"]).len(),
        f32s(&envelope, &laid["sideNormals"]).len()
    );
    // A stage outside [0, 1] is no stage.
    for stage in [-0.1, 1.5, f64::NAN] {
        assert!(matches!(
            ui.refused(RequestBody::UnwrapStage { stage }),
            RequestError::BadRequest { .. }
        ));
    }
}

#[test]
fn a_surface_sketch_offers_the_points_to_snap_to_on_every_turn_its_view_shows() {
    let mut ui = Ui::new();
    let (_, surface_sketch, _) = surface_sketch_on_a_mantle(&mut ui);
    sketch(ui.send(RequestBody::OpenSketch {
        feature: surface_sketch,
        quality: None,
    }));
    let circumference = std::f64::consts::TAU * 5.0;
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![
            SketchOp::AddPoint {
                position: [3.0, 1.0, 0.0],
            },
            SketchOp::AddShape {
                shape: ShapeSpec::Circle {
                    center: SketchRef::Created { op: 0, index: 0 },
                    on: [4.0, 1.0, 0.0],
                },
                construction: false,
            },
        ],
    }));
    let shown: Vec<i32> = drawn
        .surface
        .as_ref()
        .expect("a Surface Sketch")
        .turns
        .iter()
        .map(|t| t.turn)
        .collect();
    assert_eq!(shown, [-2, -1, 0, 1, 2]);
    let points = snap_points_of(&mut ui, None);
    let quadrants: Vec<&SnapPointView> = points
        .iter()
        .filter(|p| matches!(p.kind, SnapKindView::Quadrant { .. }))
        .collect();
    // The four quadrants of the circle on every turn shown, a turn apart, and on no other.
    for turn in &shown {
        let on: Vec<&&SnapPointView> = quadrants.iter().filter(|p| p.turn == *turn).collect();
        assert_eq!(on.len(), 4, "turn {turn}");
        let right = [4.0 + f64::from(*turn) * circumference, 1.0];
        assert!(
            on.iter()
                .any(|p| (p.position[0] - right[0]).abs() < 1e-9 && (p.position[1] - right[1]).abs() < 1e-9),
            "turn {turn}: {on:?}"
        );
    }
    assert_eq!(quadrants.len(), 4 * shown.len());
}

#[test]
fn a_dimension_between_a_point_and_its_copy_on_another_turn_measures_across_the_turn() {
    let mut ui = Ui::new();
    let (planar, surface_sketch, _) = surface_sketch_on_a_mantle(&mut ui);
    sketch(ui.send(RequestBody::OpenSketch {
        feature: surface_sketch,
        quality: None,
    }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [1.0, 2.0, 0.0],
        }],
    }));
    let point = drawn.created[0][0];
    let pick = |name, turn| DimensionPick { name, turn };
    let ReplyBody::DimensionCandidates { candidates } = ui.send(RequestBody::DimensionCandidates {
        picks: vec![pick(point, 0), pick(point, 1)],
    }) else {
        panic!("candidates")
    };
    // The circumference of the mantle of radius 5 is one turn.
    let width = std::f64::consts::TAU * 5.0;
    let ConstraintSpec::PointPointDistance { a, b, value } = candidates[0].constraint else {
        panic!("a distance first, got {:?}", candidates[0].constraint)
    };
    assert_eq!(a, SketchRef::Name { name: point });
    assert_eq!(
        b,
        SketchRef::OnTurn {
            of: TurnedRef::Name { name: point },
            turn: 1
        }
    );
    assert!((value - width).abs() < 1e-6, "{value}");
    // Adding it makes the copy, and the dimension measures what was measured.
    let (dimensioned, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddConstraint {
            constraint: candidates[0].constraint.clone(),
        }],
    }));
    let copy = dimensioned
        .points
        .iter()
        .find(|p| p.copy == Some(TurnCopyView { of: point, turn: 1 }))
        .expect("the copy one turn on")
        .name;
    let dimension = dimensioned
        .constraints
        .iter()
        .find_map(|c| c.dimension.as_ref())
        .expect("the dimension");
    assert!((dimension.value - width).abs() < 1e-6);
    // The copy picked as itself is named by its original, and a turn on from it is one more.
    let ReplyBody::DimensionCandidates { candidates } = ui.send(RequestBody::DimensionCandidates {
        picks: vec![pick(copy, 1), pick(point, 0)],
    }) else {
        panic!("candidates")
    };
    let ConstraintSpec::PointPointDistance { a, value, .. } = candidates[0].constraint else {
        panic!("a distance first")
    };
    assert_eq!(
        a,
        SketchRef::OnTurn {
            of: TurnedRef::Name { name: point },
            turn: 2
        }
    );
    assert!((value - 2.0 * width).abs() < 1e-6, "{value}");
    // A sketch in a plane has no other turn.
    ui.send(RequestBody::CancelSketch);
    let (opened, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: planar,
        quality: None,
    }));
    let origin = opened.points[0].name;
    let RequestError::Sketch { error } = ui.refused(RequestBody::DimensionCandidates {
        picks: vec![pick(origin, 1)],
    }) else {
        panic!("a sketch error")
    };
    assert_eq!(
        (error.code.as_str(), error.objects.as_slice()),
        ("Sketch.NoOtherTurn", [origin].as_slice())
    );
}

#[test]
fn a_split_line_splits_the_faces_of_a_surface_sketch_along_its_curves_and_survives_the_file() {
    let mut ui = Ui::new();
    let (planar, surface_sketch, _) = surface_sketch_on_a_mantle(&mut ui);
    let split = FeatureSpec::SplitLine {
        sketch: Some(surface_sketch),
        line: None,
    };
    // A draft awaiting its sketch is no feature yet.
    assert!(matches!(
        ui.refused(RequestBody::Preview {
            edit: FeatureEdit::Insert {
                spec: FeatureSpec::SplitLine {
                    sketch: None,
                    line: None
                },
                expressions: Vec::new()
            },
            quality: None,
        }),
        RequestError::BadRequest { .. }
    ));
    // Without a curve the sketch splits nothing.
    let (empty, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: split.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &empty.features[3].status else {
        panic!("nothing split: {:?}", empty.features[3].status);
    };
    assert_eq!(
        (error.code.as_str(), error.objects.as_slice()),
        ("Parameter.NothingSplit", [surface_sketch].as_slice())
    );
    ui.send(RequestBody::EndPreview);
    // A ring around the mantle splits it into two bands.
    sketch(ui.send(RequestBody::OpenSketch {
        feature: surface_sketch,
        quality: None,
    }));
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [1.0, 2.0, 0.0],
        }],
    }));
    let point = drawn.created[0][0];
    let (ringed, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: SketchRef::Name { name: point },
                end: SketchRef::OnTurn {
                    of: TurnedRef::Name { name: point },
                    turn: 1,
                },
            },
            construction: false,
        }],
    }));
    let line = ringed.created[0][0];
    let (finished, views) = part(ui.send(RequestBody::FinishSketch { quality: None }));
    assert_eq!(finished.features[2].status, FeatureStatus::Ok);
    let faces_before = views[0].bodies[0].faces.len();
    let (inserted, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: split.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert_eq!(inserted.features[3].status, FeatureStatus::Ok);
    assert_eq!(inserted.features[3].spec, split);
    assert_eq!(inserted.features[2].consumed_by, Some(inserted.features[3].name));
    assert_eq!(views[0].bodies[0].faces.len(), faces_before + 1, "two bands");
    // The ring is an Edge named after its line.
    let line_text = ui.text(line);
    let rings: Vec<String> = views[0]
        .faces
        .iter()
        .flat_map(|f| &f.edges)
        .map(|e| ui.text(e.edge))
        .filter(|text| text.contains(&line_text))
        .collect();
    assert!(!rings.is_empty(), "an Edge named after {line_text}");
    // Saved and opened again, the part has the same features and Faces.
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    // The file does not tell that there is no line of a Surface: a kernel without such lines refuses an unknown field.
    let file: serde_json::Value = serde_json::from_str(&content).expect("JSON");
    let written = &file["features"][3]["spec"];
    assert_eq!(written["type"], "splitLine");
    assert!(written.get("line").is_none(), "{written}");
    let (opened, opened_views) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features.len(), 4);
    assert!(matches!(opened.features[3].spec, FeatureSpec::SplitLine { .. }));
    assert_eq!(opened.features[3].status, FeatureStatus::Ok);
    assert_eq!(opened_views[0].bodies[0].faces.len(), faces_before + 1);
    // The circle in the plane of the base runs along its rim: nothing is split.
    let (refused, _, _) = previewed(ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::SplitLine {
                sketch: Some(planar),
                line: None,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &refused.features[4].status else {
        panic!("a circle along the rim is refused: {:?}", refused.features[4].status);
    };
    assert_eq!(
        (error.code.as_str(), error.objects.as_slice()),
        ("Parameter.NothingSplit", [planar].as_slice())
    );
}

#[test]
fn a_split_line_along_a_line_of_a_surface_follows_a_variable_and_survives_the_file() {
    let mut ui = Ui::new();
    let (opened, views) = part(ui.send(RequestBody::OpenPart {
        content: include_str!("../../../parts/split-line/a-ring-around-a-column.part.json").to_string(),
        quality: None,
    }));
    let split = opened.features.last().expect("the split line");
    assert_eq!(split.status, FeatureStatus::Ok);
    let FeatureSpec::SplitLine {
        sketch: None,
        line: Some(line),
    } = &split.spec
    else {
        panic!("along a line of the surface: {:?}", split.spec)
    };
    // The share follows the variable of the file, not the number stored beside it.
    assert_eq!((line.held, line.share), (SurfaceParameter::V, 0.25));
    assert_eq!(split.drivers.len(), 1, "{:?}", split.drivers);
    assert_eq!(views[0].bodies[0].faces.len(), 4, "the mantle in two bands");
    // Both at once are refused, and so is a line without its face.
    for (sketch, face) in [(Some(opened.features[0].name), line.face), (None, None)] {
        let spec = FeatureSpec::SplitLine {
            sketch,
            line: Some(SurfaceLine { face, ..line.clone() }),
        };
        let edit = FeatureEdit::Insert {
            spec,
            expressions: Vec::new(),
        };
        let refused = ui.refused(RequestBody::Preview { edit, quality: None });
        assert!(matches!(refused, RequestError::BadRequest { .. }), "{refused:?}");
    }
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (again, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    assert!(matches!(
        &again.features.last().expect("the split line").spec,
        FeatureSpec::SplitLine { sketch: None, line: Some(line) } if line.share == 0.25
    ));
}

#[test]
fn a_spline_end_held_on_a_converted_edge_seen_edge_on_follows_the_pointer_along_the_line() {
    // Sketch 11 of the part converts two edges of the cut of a sweep by a wall whose plane contains the normal of the
    // sketch: each runs out and back along one line in the image, and is that line.
    let content =
        include_str!("../../../parts/bugs/a-spline-end-held-on-converted-edges-that-are-seen-edge-on.part.json");
    let mut ui = Ui::new();
    let (opened, _) = part(ui.send(RequestBody::OpenPart {
        content: content.to_string(),
        quality: None,
    }));
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let (view, _) = sketch(ui.send(RequestBody::OpenSketch {
        feature: opened.features[9].name,
        quality: None,
    }));
    let position =
        |view: &SketchView, name: NameId| view.points.iter().find(|p| p.name == name).expect("a point").position;
    let converted: Vec<(NameId, [[f64; 3]; 2])> = view
        .entities
        .iter()
        .filter(|e| e.derivation.is_some())
        .filter_map(|e| match &e.geometry {
            EntitySpec::Line { start, end } => Some((e.name, [position(&view, *start), position(&view, *end)])),
            _ => None,
        })
        .collect();
    assert_eq!(converted.len(), 2, "both edges are lines: {:?}", view.entities);
    // The start of the spline lies by an end of one of the lines: that line, from the end by the point to the other.
    let start = view
        .points
        .iter()
        .find(|p| (p.position[0] + 20.878948).abs() < 1e-3 && (p.position[1] - 49.341365).abs() < 1e-3)
        .expect("the start of the spline")
        .name;
    let apart = |p: [f64; 3], q: [f64; 3]| pm_numerics::Vec3::from(p).dist(pm_numerics::Vec3::from(q));
    let at = position(&view, start);
    let (line, near, far) = converted
        .iter()
        .flat_map(|&(name, [a, b])| [(name, a, b), (name, b, a)])
        .min_by(|(_, p, _), (_, q, _)| apart(at, *p).total_cmp(&apart(at, *q)))
        .expect("a line");
    let length = apart(near, far);
    let (ux, uy) = ((far[0] - near[0]) / length, (far[1] - near[1]) / length);
    let across = |view: &SketchView| {
        let [x, y, _] = position(view, start);
        ((x - near[0]) * uy - (y - near[1]) * ux).abs()
    };
    let (held, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddConstraint {
            constraint: ConstraintSpec::PointOnCurve {
                point: SketchRef::Name { name: start },
                curve: SketchRef::Name { name: line },
            },
        }],
    }));
    assert!(across(&held) < 1e-6, "held on the line: {}", across(&held));
    // Dragged along the line through its far end and out beyond it by as much again, the point stays on it.
    for k in 0..=20 {
        let reach = 2.0 * length * f64::from(k) / 20.0;
        let target = [near[0] + ux * reach, near[1] + uy * reach, 0.0];
        let (dragged, _) = sketch(ui.send(RequestBody::DragSketch {
            point: start,
            target,
            sight: None,
        }));
        assert!(across(&dragged) < 1e-6, "on the line at {reach}: {}", across(&dragged));
    }
    sketch(ui.send(RequestBody::EndDrag { ops: Vec::new() }));
}

#[test]
fn a_face_whose_edges_run_out_and_back_converts_into_the_arcs_they_cover_and_its_cut() {
    // Sketch 14 of the part converts the Face of a tube whose edges seen along z run out and back: two of them along a
    // line, the one between two tubes that meet at a shallow angle along an arc; and the plane of the sketch cuts the
    // tube in the circles of its middle, the outside and the inside of the ring, which the Face gives besides its
    // edges.
    let content = include_str!(
        "../../../parts/bugs/a-face-whose-edges-run-out-and-back-converts-into-the-arcs-they-cover.part.json"
    );
    let mut ui = Ui::new();
    let (opened, _) = part(ui.send(RequestBody::OpenPart {
        content: content.to_string(),
        quality: None,
    }));
    assert!(opened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let feature = opened.features.last().expect("Sketch 14").name;
    let (view, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    let position = |name: NameId| view.points.iter().find(|p| p.name == name).expect("a point").position;
    let mut lines = 0;
    let mut arcs = Vec::new();
    let mut cut = Vec::new();
    for e in view.entities.iter().filter(|e| e.derivation.is_some()) {
        match &e.geometry {
            EntitySpec::Line { .. } => lines += 1,
            EntitySpec::FixedCurve {
                ends: Some([start, end]),
            } => arcs.push((position(*start), position(*end))),
            EntitySpec::Arc { center, start, .. } => {
                assert!(ui.text(e.name).contains("Section("), "{}", ui.text(e.name));
                let (c, s) = (position(*center), position(*start));
                cut.push((pm_numerics::Vec3::from(c).dist(pm_numerics::Vec3::from(s)), c));
            }
            other => panic!("not an entity of this image: {other:?}"),
        }
    }
    assert_eq!(lines, 2, "the edge along a line and the circle at the end of the tube");
    // The edge between the tubes: once, from the vertex where the tubes part to the fold, where it turns back.
    let [(vertex, fold)] = arcs[..] else {
        panic!("the edge between the tubes is one arc: {arcs:?}")
    };
    assert!(
        (vertex[0] + 16.238_146).abs() < 1e-4 && (vertex[1] - 45.270_941).abs() < 1e-4,
        "{vertex:?}"
    );
    assert!(
        (fold[0] + 33.903_693).abs() < 1e-3 && (fold[1] - 37.692_939).abs() < 1e-3,
        "{fold:?}"
    );
    // The cut: the circles of the torus (major radius 31.6117, minor 3.8697) in its middle plane, about its centre.
    let (major, minor) = (31.611_677_202_086_884, 3.869_676_971_673_516);
    cut.sort_by(|a, b| a.0.total_cmp(&b.0));
    let [(inner, center), (outer, _)] = cut[..] else {
        panic!("two circles: {cut:?}")
    };
    assert!(
        (inner - (major - minor)).abs() < 1e-4 && (outer - (major + minor)).abs() < 1e-4,
        "{inner} {outer}"
    );
    assert!(
        (center[0] + 19.550_081).abs() < 1e-4 && (center[1] - 13.952_838).abs() < 1e-4,
        "{center:?}"
    );
}

#[test]
fn a_projected_curve_reports_its_curve_takes_a_plane_at_its_point_hides_and_survives_the_file() {
    let mut ui = Ui::new();
    // A line of the sketch a block stands on, projected up onto its end only.
    let (region, drawn) = rectangle_on_top(&mut ui);
    let line = drawn.entities[0].name;
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let end = face_named(&ui, &views[0], "End");
    let projection = |sense: ProjectionSense| FeatureSpec::ProjectCurve {
        source: vec![line],
        along: None,
        faces: Some(vec![end]),
        sense,
        rebuild: None,
    };
    let ReplyBody::Previewed { curve, .. } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: projection(ProjectionSense::Both),
            expressions: Vec::new(),
        },
        quality: None,
    }) else {
        panic!("a preview reply")
    };
    let report = curve.expect("the report of the curve");
    assert_eq!((report.pieces, report.corners, report.closed), (1, 0, false));
    let length = report.length.expect("a length");
    assert!((length - 20.0).abs() < 1e-9 || (length - 10.0).abs() < 1e-9, "{length}");
    assert!(report.direction.is_some(), "the direction of the projection");

    let (inserted, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: projection(ProjectionSense::Both),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let name = inserted.features[2].name;
    assert_eq!(inserted.features[2].status, FeatureStatus::Ok);
    assert_eq!(ui.text(name), "ProjectCurve 1");
    let shown = views[0]
        .curves
        .iter()
        .find(|c| c.name == name)
        .expect("the curve in the view");
    // Its start and its end, both on the end of the block, 10 above the sketch.
    assert_eq!(shown.points.len(), 2);
    assert!(
        shown
            .points
            .iter()
            .all(|p| (p.position[1] - 10.0).abs() < 1e-9 || (p.position[2] - 10.0).abs() < 1e-9)
    );
    let start = shown.points[0].name;

    // A plane normal to the curve at its start.
    let (with_plane, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Plane {
                definition: PlaneDefinition::NormalToCurve {
                    curve: Some(name),
                    point: PointChoice::On { reference: start },
                },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert!(with_plane.features.iter().all(|f| f.status == FeatureStatus::Ok));

    let (hidden, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Hide {
            feature: name,
            hidden: true,
        },
        quality: None,
    }));
    assert!(hidden.features[2].hidden);
    assert!(
        views[0].curves.iter().all(|c| c.name != name),
        "a hidden curve leaves the view"
    );

    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (reopened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert!(reopened.features[2].hidden);
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let ReplyBody::PartFile { content: again } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(again, content, "the file reads back as it was written");
}

#[test]
fn a_line_just_above_a_leaning_tube_projects_onto_the_side_it_lies_over() {
    // The part test of a line 0.017 mm above the top of an open tube of radius 29.21 that leans by 4°. Its projection
    // along the vertical meets the one Face of the tube on its near and on its far side, 58 mm below the line, and the
    // two do not join: the near side is meant.
    use pm_numerics::Vec3;

    let content =
        include_str!("../../../parts/bugs/project-a-line-just-above-a-leaning-tube-onto-its-near-side.part.json");
    let opened = crate::file::read_part(content, &pm_font::NoFonts).expect("reads");
    let mut part = pm_features::Part::restore(
        Arc::new(Count::default()),
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables apply");
    part.regenerate(0).expect("the part builds");
    let name = part.features().last().expect("the projection").name();
    let curve = part
        .current()
        .curves()
        .find(|curve| curve.name() == name)
        .expect("the feature made its curve");
    assert_eq!((curve.chain().pieces().len(), curve.chain().is_closed()), (1, false));
    // From the rim of the tube, under the start of the line, to the place under its end.
    let (start, end) = (curve.point(0), curve.point(1));
    assert!(start.dist(Vec3::new(-7.9636, 0.0, 32.1218)) < 1e-4, "{start:?}");
    assert!(end.dist(Vec3::new(-13.338, 0.0, 32.498)) < 1e-2, "{end:?}");
}

#[test]
fn an_edit_curve_reports_its_control_points_refuses_a_bad_move_and_survives_the_file_with_its_drivers() {
    let mut ui = Ui::new();
    // The first line of the sketch a block stands on, rebuilt with five control points, the middle one lifted.
    let (region, drawn) = rectangle_on_top(&mut ui);
    let line = drawn.entities[0].name;
    part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let rebuild = CurveRebuild {
        degree: 3,
        method: RebuildMethod::Count { count: 5 },
        hold_ends: true,
        hold_tangents: false,
        keep_corners: false,
    };
    let lift = ControlMove {
        index: 2,
        of: 5,
        share: 0.5,
        frame: MoveFrame::World,
        offset: [0.0, 0.0, 4.0],
        to: None,
        weight: Some(2.0),
        active: true,
    };
    let spec = |moves: Vec<ControlMove>| FeatureSpec::EditCurve {
        inputs: vec![line],
        rebuild,
        moves,
        flatten_onto: None,
    };
    // The session runs its features without a trace, so a recording around the preview counts the rebuilds beside
    // the regeneration of the feature: none, as the report comes with the curve the regeneration made.
    let (reply, record) = Trace::record(TraceLevel::Spans, "Preview".to_string(), monotonic_clock, || {
        ui.send(RequestBody::Preview {
            edit: FeatureEdit::Insert {
                spec: spec(vec![lift]),
                expressions: Vec::new(),
            },
            quality: None,
        })
    });
    assert_eq!(record.expect("recorded").counters.get(Counter::Rebuilds), 0);
    let ReplyBody::Previewed { curve, .. } = reply else {
        panic!("a preview reply")
    };
    let report = curve.expect("the report of the curve");
    assert_eq!((report.pieces, report.corners, report.closed), (1, 0, false));
    assert_eq!(report.fit.map(|f| f.count), Some(5));
    let edit = report.edit.expect("the control points of an Edit Curve");
    assert_eq!((edit.degree, edit.points.len(), edit.frames.len()), (3, 5, 5));
    assert_eq!(edit.points[2][2] - edit.base[2][2], 4.0);
    assert_eq!(edit.weights[2], 2.0);
    assert_eq!(
        edit.moves,
        vec![MoveTargetView {
            point: 2,
            by_place: false
        }]
    );
    assert!(edit.base_deviation < 1e-9, "a line rebuilt: {}", edit.base_deviation);

    // A move beyond the control points it counts is refused at the request.
    let beyond = ControlMove { index: 5, ..lift };
    let error = ui.refused(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec(vec![beyond]),
            expressions: Vec::new(),
        },
        quality: None,
    });
    assert!(matches!(error, RequestError::BadRequest { .. }), "{error:?}");

    // Inserted with its lift driven by an expression: the driver and the move are in the file and read back.
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec(vec![lift]),
            expressions: vec![DriverView {
                number: FeatureParameter::MoveOffset {
                    entry: 0,
                    axis: Coordinate::Z,
                },
                expression: "=2 * 3".to_string(),
            }],
        },
        quality: None,
    }));
    assert!(inserted.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert_eq!(ui.text(inserted.features[2].name), "EditCurve 1");
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (reopened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let FeatureSpec::EditCurve { moves, .. } = &reopened.features[2].spec else {
        panic!("an Edit Curve: {:?}", reopened.features[2].spec)
    };
    assert_eq!(moves[0].offset, [0.0, 0.0, 6.0], "the driven offset");
    let ReplyBody::PartFile { content: again } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(again, content, "the file reads back as it was written");
}

#[test]
fn a_freeform_reports_its_net_fails_on_a_point_outside_it_and_survives_the_file_with_its_drivers() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    // A bicubic net of three spans: its middle 4 × 4 of 6 × 6 control points are free, the lid's sharp edges hold the
    // rest; the entry lifts the middle ones by 1.
    let middle: Vec<[u32; 2]> = (1..5).flat_map(|i| (1..5).map(move |j| [i, j])).collect();
    let lift = FreeformEntrySpec {
        face: 0,
        degree: [3, 3],
        spans: [3, 3],
        points: middle.clone(),
        frame: FreeformFrame::World,
        offset: [0.0, 0.0, 1.0],
        radius: 0.0,
        symmetric: None,
        enabled: true,
    };
    let spec = |edits: Vec<FreeformEntrySpec>| FeatureSpec::Freeform {
        faces: vec![lid],
        degree: [3, 3],
        spans: FreeformSpans::Fixed([3, 3]),
        direction: None,
        corners: Vec::new(),
        softness: 0.0,
        edges: Vec::new(),
        edits,
        layers: Vec::new(),
        symmetric: None,
        strokes: Vec::new(),
        split: false,
    };
    let ReplyBody::Previewed {
        freeform,
        freeform_edges,
        ..
    } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: spec(vec![lift.clone()]),
            expressions: Vec::new(),
        },
        quality: None,
    })
    else {
        panic!("a preview reply")
    };
    let view = freeform.expect("the nets of a Freeform");
    assert_eq!(view.faces.len(), 1);
    let face = &view.faces[0];
    assert_eq!(face.face, lid);
    assert_eq!(face.counts, [6, 6]);
    assert_eq!(
        (face.nodes.len(), face.base.len(), face.bound.len(), face.frames.len()),
        (36, 36, 36, 36)
    );
    assert_eq!(
        face.bound.iter().filter(|&&b| b).count(),
        20,
        "the border of the net is held"
    );
    assert_eq!(face.edges.len(), 4);
    assert!(
        face.edges
            .iter()
            .all(|e| e.default == Some(ContinuityLevel::G0) && e.used == Some(ContinuityLevel::G0))
    );
    assert!(face.edges.iter().any(|e| e.edge == face.direction));
    // The edges without the nets are the same ones, in the same order.
    let reported = face.edges.iter().map(|e| FreeformEdgeChoiceView {
        edge: e.edge,
        default: e.default,
        used: e.used,
        side: e.side,
    });
    assert_eq!(freeform_edges, reported.collect::<Vec<_>>());
    let middle_node = 2 * 6 + 2;
    assert!((face.nodes[middle_node][2] - face.base[middle_node][2] - 1.0).abs() < 1e-12);
    assert!(
        (face.base[middle_node][2] - 10.0).abs() < 1e-12,
        "the base net lies in the lid"
    );
    assert!(face.frames.iter().all(|[_, _, normal]| (normal[2] - 1.0).abs() < 1e-12));
    let entry = face.entries[0].as_ref().expect("an enabled entry");
    assert_eq!(entry.moved.len(), 16);
    assert!(
        entry.kept.is_some_and(|kept| (kept - 1.0).abs() < 1e-12),
        "{:?}",
        entry.kept
    );
    assert!(!entry.replaced);
    assert_eq!(
        entry.axes,
        Some([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
        "the axes of the world"
    );

    // A point beyond the net of its entry fails the feature with the entry and the point, numbered from 1 and 0.
    let outside = FreeformEntrySpec {
        points: vec![[6, 0]],
        ..lift.clone()
    };
    // The preview of a Freeform that fails has no nets, and still the edges with their conditions.
    let ReplyBody::Previewed {
        freeform: None,
        freeform_edges: edges_without_nets,
        ..
    } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: spec(vec![outside.clone()]),
            expressions: Vec::new(),
        },
        quality: None,
    })
    else {
        panic!("a preview without nets")
    };
    assert_eq!(edges_without_nets, freeform_edges);
    let (failed, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec(vec![outside]),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let FeatureStatus::Failed { error } = &failed.features[2].status else {
        panic!("a failed Freeform: {:?}", failed.features[2].status)
    };
    assert_eq!(error.code, "Parameter.EntryPointOutside");
    assert_eq!(error.numbers, vec![1.0, 6.0, 0.0]);
    part(ui.send(RequestBody::Undo { quality: None }));

    // Inserted with its lift and its falloff driven by expressions: the drivers and the entry are in the file and read
    // back.
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec(vec![lift]),
            expressions: vec![
                DriverView {
                    number: FeatureParameter::MoveOffset {
                        entry: 0,
                        axis: Coordinate::Z,
                    },
                    expression: "=1 / 2".to_string(),
                },
                DriverView {
                    number: FeatureParameter::MoveRadius { entry: 0 },
                    expression: "=1 / 4".to_string(),
                },
            ],
        },
        quality: None,
    }));
    assert!(inserted.features.iter().all(|f| f.status == FeatureStatus::Ok));
    assert_eq!(inserted.features.len(), 3);
    assert_eq!(ui.text(inserted.features[2].name), "Freeform 1");
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (reopened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let FeatureSpec::Freeform { edits, .. } = &reopened.features[2].spec else {
        panic!("a Freeform: {:?}", reopened.features[2].spec)
    };
    assert_eq!(edits[0].offset, [0.0, 0.0, 0.5], "the driven offset");
    assert_eq!(edits[0].radius, 0.25, "the driven falloff");
    assert_eq!(edits[0].points, middle);
    let ReplyBody::PartFile { content: again } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(again, content, "the file reads back as it was written");
}

/// Four walls over the 20 × 10 rectangle, 10 high, and a planar surface on their upper rim, each a sheet of its own:
/// returns the face of the lid, one of its edges along the walls, and the edge of the walls beside that one.
fn lid_beside_walls(ui: &mut Ui) -> (NameId, NameId, NameId) {
    let (region, _) = rectangle_on_top(ui);
    let mut insert = |spec: FeatureSpec| {
        let (built, views) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        assert!(built.features.iter().all(|f| f.status == FeatureStatus::Ok));
        views
    };
    let walls = insert(surface(vec![region], 10.0));
    let open = |view: &ModelView| -> Vec<NameId> {
        let edges = edges_of(view).into_iter().filter(|(_, faces)| *faces == 1);
        edges.map(|(edge, _)| edge).collect()
    };
    let middle = |view: &ModelView, edge: NameId| -> [f64; 3] {
        let found = view.faces.iter().flat_map(|face| &face.edges).find(|e| e.edge == edge);
        found.expect("an edge of the view").middle
    };
    let rim: Vec<NameId> = open(&walls[0])
        .into_iter()
        .filter(|&edge| (middle(&walls[0], edge)[2] - 10.0).abs() < 1e-6)
        .collect();
    assert_eq!(rim.len(), 4);
    let lid = insert(FeatureSpec::PlanarSurface { boundary: rim.clone() });
    let face = lid[0]
        .faces
        .iter()
        .find(|face| face.edges.iter().all(|e| !rim.contains(&e.edge)) && face.edges.len() == 4)
        .expect("the lid");
    let edge = face.edges[0].edge;
    let here = middle(&lid[0], edge);
    let beside = rim
        .iter()
        .copied()
        .find(|&wall| {
            let there = middle(&walls[0], wall);
            here.iter().zip(there).all(|(a, b)| (a - b).abs() < 1e-6)
        })
        .expect("the edge of the wall beside it");
    (face.face, edge, beside)
}

#[test]
fn a_freeform_brings_an_edge_to_another_sheet_sums_its_strokes_and_survives_the_file() {
    let mut ui = Ui::new();
    let (lid, edge, wall) = lid_beside_walls(&mut ui);
    let conditions = vec![FreeformEdgeSpec {
        edge,
        condition: Some(ContinuityLevel::G1),
        target: Some(FreeformTargetSpec {
            edge: wall,
            part: FreeformTargetPart::Whole,
        }),
        tension: 1.25,
        fullness: 0.0,
        blend: 1,
    }];
    let spec = |layers: Vec<FreeformLayerSpec>, strokes: Vec<FreeformStrokeSpec>| FeatureSpec::Freeform {
        faces: vec![lid],
        degree: [5, 5],
        spans: FreeformSpans::Fixed([1, 1]),
        direction: Some(edge),
        corners: Vec::new(),
        softness: 0.0,
        edges: conditions.clone(),
        edits: Vec::new(),
        layers,
        symmetric: None,
        strokes,
        split: false,
    };
    let lift = FreeformStrokeSpec::Move {
        entry: FreeformEntrySpec {
            face: 0,
            degree: [5, 5],
            spans: [1, 1],
            points: vec![[3, 3]],
            frame: FreeformFrame::Surface,
            offset: [0.0, 0.0, 2.0],
            radius: 0.0,
            symmetric: None,
            enabled: true,
        },
    };
    let mut preview = |spec: FeatureSpec| -> FreeformFaceView {
        let ReplyBody::Previewed { freeform, .. } = ui.send(RequestBody::Preview {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }) else {
            panic!("a preview reply")
        };
        freeform.expect("the net of a Freeform").faces.remove(0)
    };

    // The lid lay at right angles to the wall; now it leaves it in its tangent plane, and the kernel says how well.
    let stroked = preview(spec(Vec::new(), vec![lift]));
    let brought = stroked.edges.iter().find(|e| e.edge == edge).expect("the edge");
    assert_eq!((brought.target, brought.used), (Some(wall), Some(ContinuityLevel::G1)));
    let joint = brought.joint.expect("measured");
    assert!(joint.gap < 1e-9 && joint.angle < 1e-9, "{joint:?}");
    assert_eq!(brought.missed, Vec::new());
    let side = brought.side.expect("on a side") as usize;
    // The two rows from that side are held: 6 of the first and 6 of the second.
    let [nu, nv] = stroked.counts.map(|n| n as usize);
    for along in 0..6 {
        for row in 0..2 {
            let (i, j) = [(along, row), (nu - 1 - row, along), (along, nv - 1 - row), (row, along)][side];
            assert!(stroked.bound[i * nv + j], "side {side}, row {row}, place {along}");
        }
    }

    // The stroke is reported as the layer it sums into; the layer in its place builds the same net.
    let layer = stroked.layer.clone().expect("a stroke makes a layer");
    assert_eq!((layer.face, layer.degree, layer.spans), (0, [5, 5], [1, 1]));
    let moved = layer.displacements[3 * 6 + 3];
    assert!(
        moved.iter().zip([0.0, 0.0, 2.0]).all(|(p, q)| (p - q).abs() < 1e-12),
        "{moved:?}"
    );
    let layered = preview(spec(vec![layer.clone()], Vec::new()));
    assert_eq!(layered.layer, Some(layer.clone()));
    for (a, b) in layered.nodes.iter().zip(&stroked.nodes) {
        assert!(a.iter().zip(b).all(|(p, q)| (p - q).abs() < 1e-12), "{a:?} {b:?}");
    }
    assert!(stroked.deviation > 1.0, "the lift and the turn move it off the lid");

    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec(vec![layer.clone()], Vec::new()),
            expressions: vec![DriverView {
                number: FeatureParameter::Tension { condition: 0 },
                expression: "=3 / 2".to_string(),
            }],
        },
        quality: None,
    }));
    assert_eq!(inserted.features[3].status, FeatureStatus::Ok);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (reopened, _) = part(fresh.send(RequestBody::OpenPart {
        content: content.clone(),
        quality: None,
    }));
    assert!(reopened.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let FeatureSpec::Freeform { edges, layers, .. } = &reopened.features[3].spec else {
        panic!("a Freeform: {:?}", reopened.features[3].spec)
    };
    assert_eq!((edges[0].tension, edges[0].blend), (1.5, 1), "the driven tension");
    assert_eq!(
        edges[0].target.map(|target| target.part),
        Some(FreeformTargetPart::Whole)
    );
    assert_eq!(layers, &vec![layer]);
    let ReplyBody::PartFile { content: again } = fresh.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    assert_eq!(again, content, "the file reads back as it was written");

    // The sheets share no edge: the check of the whole part finds the edge beside the wall's and judges it as one.
    let ReplyBody::Continuity { continuity } = fresh.send(RequestBody::Continuity {
        view: ViewKind::Main,
        scope: ContinuityScope::Whole,
        required: ContinuityLevel::G1,
        tolerances: ContinuityTolerancesView {
            gap: 0.01,
            angle: 0.1_f64.to_radians(),
            curvature: 0.05,
            rate: 0.1,
        },
        segments: 16,
    }) else {
        panic!("a continuity")
    };
    let beside: Vec<_> = continuity.edges.iter().filter(|e| e.beside.is_some()).collect();
    assert_eq!(beside.len(), 1, "{:?}", continuity.edges);
    let joint = beside[0];
    assert_eq!(joint.faces.len(), 2);
    assert_eq!(
        joint.status,
        Some(ContinuityStatus::Ok),
        "{:?} {:?}",
        joint.max,
        joint.worst
    );
}

#[test]
fn a_freeform_leaves_out_of_the_file_what_it_does_not_use() {
    // A file written before a Freeform had corners, softness, layers, strokes, targets and the choice to cut reads as
    // one without them.
    let spec: FeatureSpec = serde_json::from_str(
        r#"{"type":"freeform","faces":[7],"degree":[3,3],"spans":[1,1],"direction":null,
            "edges":[{"edge":8,"condition":"G1"}],
            "edits":[{"degree":[3,3],"spans":[1,1],"points":[[1,1]],"frame":{"type":"world"},"offset":[0,0,1],
                      "radius":0,"symmetric":null,"enabled":true}]}"#,
    )
    .expect("a Freeform without the later fields");
    let FeatureSpec::Freeform {
        corners,
        softness,
        edges,
        edits,
        layers,
        symmetric,
        strokes,
        split,
        ..
    } = &spec
    else {
        panic!("a Freeform: {spec:?}")
    };
    assert!(corners.is_empty() && layers.is_empty() && strokes.is_empty() && symmetric.is_none() && !split);
    assert_eq!(*softness, 0.0);
    assert_eq!(
        (edges[0].target, edges[0].tension, edges[0].fullness, edges[0].blend),
        (None, 1.0, 0.0, 0)
    );
    assert_eq!(edits[0].face, 0);
    let written = serde_json::to_value(&spec).expect("written");
    let keys: Vec<&String> = written.as_object().expect("an object").keys().collect();
    for later in ["corners", "softness", "layers", "symmetric", "strokes", "split"] {
        assert!(!keys.iter().any(|key| *key == later), "{later} is written: {written}");
    }
}

#[test]
fn the_lightest_net_of_a_face_is_sought_within_a_tolerance_and_changes_nothing() {
    let mut ui = Ui::new();
    let (_, _, views) = block(&mut ui, 10.0);
    let lid = face_named(&ui, &views[0], "· End(");
    let edit = |faces: Vec<NameId>| FeatureEdit::Insert {
        spec: FeatureSpec::Freeform {
            faces,
            degree: [5, 5],
            spans: FreeformSpans::Fixed([2, 2]),
            direction: None,
            corners: Vec::new(),
            softness: 0.0,
            edges: Vec::new(),
            edits: Vec::new(),
            layers: Vec::new(),
            symmetric: Some(PlaneChoice::Base {
                plane: BasePlane::Right,
            }),
            strokes: Vec::new(),
            split: false,
        },
        expressions: Vec::new(),
    };
    let sought = ui.send(RequestBody::LightestFreeform {
        edit: edit(vec![lid]),
        face: 0,
        tolerance: 0.01,
    });
    let ReplyBody::LightestFreeform { net: Some(net) } = sought else {
        panic!("a net: {sought:?}")
    };
    // The lid is planar with straight edges: the lightest net there is follows it.
    assert_eq!((net.space.degree, net.space.spans), ([1, 1], [1, 1]));
    assert!(net.deviation < 1e-9, "{net:?}");
    // The part has the features it had.
    let (after, _) = part(ui.send(RequestBody::Undo { quality: None }));
    assert_eq!(after.features.len(), 1);
}

#[test]
fn a_freeform_within_a_tolerance_reports_the_spans_it_found_and_survives_the_file() {
    let mut ui = Ui::new();
    let (region, _) = rectangle_on_top(&mut ui);
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let lid = face_named(&ui, &views[0], "End");
    let spec = FeatureSpec::Freeform {
        faces: vec![lid],
        degree: [5, 4],
        spans: FreeformSpans::Tolerance { tolerance: 0.01 },
        direction: None,
        corners: Vec::new(),
        softness: 0.0,
        edges: Vec::new(),
        edits: Vec::new(),
        layers: Vec::new(),
        symmetric: None,
        strokes: Vec::new(),
        split: true,
    };
    let ReplyBody::Previewed { freeform, .. } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }) else {
        panic!("a preview reply")
    };
    let view = freeform.expect("the nets of a Freeform");
    let face = &view.faces[0];
    // A flat face held in position: one span each way, on the face, and nothing to cut.
    assert!(view.cuts.is_empty());
    assert_eq!((face.degree, face.spans, face.counts), ([5, 4], [1, 1], [6, 5]));
    assert!(face.base_deviation < 1e-9, "{}", face.base_deviation);
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: vec![DriverView {
                number: FeatureParameter::Tolerance,
                expression: "=0.04 / 2".to_string(),
            }],
        },
        quality: None,
    }));
    assert!(inserted.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let (reopened, _) = part(Ui::new().send(RequestBody::OpenPart { content, quality: None }));
    let FeatureSpec::Freeform { spans, split, .. } = &reopened.features[2].spec else {
        panic!("a Freeform: {:?}", reopened.features[2].spec)
    };
    let driven = FreeformSpans::Tolerance { tolerance: 0.02 };
    assert_eq!(
        (*spans, *split),
        (driven, true),
        "the driven tolerance and the choice to cut"
    );
}

#[test]
fn a_rebuilt_projection_reports_its_fit_and_survives_the_file() {
    let mut ui = Ui::new();
    let (region, drawn) = rectangle_on_top(&mut ui);
    let line = drawn.entities[0].name;
    let (_, views) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: blind(vec![region], 10.0),
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let end = face_named(&ui, &views[0], "End");
    let spec = FeatureSpec::ProjectCurve {
        source: vec![line],
        along: None,
        faces: Some(vec![end]),
        sense: ProjectionSense::Both,
        rebuild: Some(ProjectionRebuild {
            degree: 3,
            tolerance: 0.01,
        }),
    };
    let ReplyBody::Previewed { curve, .. } = ui.send(RequestBody::Preview {
        edit: FeatureEdit::Insert {
            spec: spec.clone(),
            expressions: Vec::new(),
        },
        quality: None,
    }) else {
        panic!("a preview reply")
    };
    // A line stays a line: nothing is rebuilt.
    let report = curve.expect("the report of the curve");
    assert_eq!(
        report.fit,
        Some(CurveFitView {
            count: 0,
            deviation: 0.0
        })
    );
    assert!(report.edit.is_none());
    let (inserted, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec,
            expressions: Vec::new(),
        },
        quality: None,
    }));
    assert!(inserted.features.iter().all(|f| f.status == FeatureStatus::Ok));
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (reopened, _) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
    let FeatureSpec::ProjectCurve { rebuild, .. } = &reopened.features[2].spec else {
        panic!("a Project Curve")
    };
    assert_eq!(
        *rebuild,
        Some(ProjectionRebuild {
            degree: 3,
            tolerance: 0.01
        })
    );
}

#[test]
fn a_turn_of_a_freeform_keeps_its_axes_in_the_file_and_axes_without_a_plane_are_refused() {
    let mut ui = Ui::new();
    let (lid, _, _) = lid_beside_walls(&mut ui);
    let spec = |frame: FreeformFrame| FeatureSpec::Freeform {
        faces: vec![lid],
        degree: [5, 5],
        spans: FreeformSpans::Fixed([1, 1]),
        direction: None,
        corners: Vec::new(),
        softness: 0.0,
        edges: Vec::new(),
        edits: Vec::new(),
        layers: Vec::new(),
        symmetric: None,
        strokes: vec![
            FreeformStrokeSpec::Transform {
                face: 0,
                degree: [5, 5],
                spans: [1, 1],
                points: vec![[2, 2], [2, 3]],
                frame,
                at: [2, 2],
                centre: Some([2, 3]),
                radius: 1.0,
                motion: FreeformMotion::Turn {
                    axis: Coordinate::Z,
                    angle: 0.25,
                },
            },
            FreeformStrokeSpec::Transform {
                face: 0,
                degree: [5, 5],
                spans: [1, 1],
                points: vec![[2, 2], [2, 3]],
                frame: FreeformFrame::Rows,
                at: [2, 3],
                centre: None,
                radius: 0.0,
                motion: FreeformMotion::Scale {
                    axis: Some(Coordinate::Y),
                    factor: 0.5,
                },
            },
        ],
        split: false,
    };
    let insert = |spec: FeatureSpec| RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec,
            expressions: Vec::new(),
        },
        quality: None,
    };
    let along_one_line = FreeformFrame::Axes {
        x: [1.0, 0.0, 0.0],
        y: [-2.0, 0.0, 0.0],
    };
    assert!(matches!(
        ui.refused(insert(spec(along_one_line))),
        RequestError::BadRequest { .. }
    ));
    let view = spec(FreeformFrame::Axes {
        x: [1.0, 0.0, 0.0],
        y: [0.0, 1.0, 0.5],
    });
    let (inserted, _) = part(ui.send(insert(view.clone())));
    let made = inserted.features.last().expect("the Freeform");
    assert_eq!(made.status, FeatureStatus::Ok);
    let (FeatureSpec::Freeform { strokes, .. }, FeatureSpec::Freeform { strokes: asked, .. }) = (&made.spec, &view)
    else {
        panic!("a Freeform: {:?}", made.spec)
    };
    assert_eq!(strokes, asked);
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("a file")
    };
    let mut fresh = Ui::new();
    let (reopened, _) = part(fresh.send(RequestBody::OpenPart { content, quality: None }));
    let FeatureSpec::Freeform { strokes, .. } = &reopened.features.last().expect("the Freeform").spec else {
        panic!("a Freeform")
    };
    assert_eq!(strokes, asked);
}
