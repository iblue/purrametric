//! An offset of a spline of the same sketch over the session: previewed, made, dragged with its spline, given another
//! distance, saved and opened, taken over, and what it is refused for; and the files that say the sides of an offset
//! the other way round.

use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_protocol::sketch::{SketchEntityView, SplineEndsSpec};

use super::*;

/// The points of the spline.
const WAVE: [[f64; 3]; 4] = [[0.0, 0.0, 0.0], [10.0, 6.0, 0.0], [20.0, 1.0, 0.0], [30.0, 5.0, 0.0]];

/// A part with an open sketch on Top that has a spline through [`WAVE`]; the feature and the view.
fn open_wave(ui: &mut Ui) -> (NameId, SketchView) {
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    ui.send(RequestBody::NewPart { quality: None });
    let (sketched, _) = part(ui.send(RequestBody::Edit {
        edit: FeatureEdit::Insert {
            spec: FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
            expressions: Vec::new(),
        },
        quality: None,
    }));
    let feature = sketched.features[0].name;
    ui.send(RequestBody::OpenSketch { feature, quality: None });
    let mut ops: Vec<SketchOp> = WAVE.map(|position| SketchOp::AddPoint { position }).to_vec();
    ops.push(SketchOp::AddEntity {
        geometry: EntitySpec::InterpolatingSpline {
            points: (0..WAVE.len() as u32).map(created).collect(),
            ends: SplineEndsSpec::Open { start: None, end: None },
            nodes: None,
        },
        construction: false,
    });
    (feature, sketch(ui.send(RequestBody::EditSketch { ops })).0)
}

/// The operation that offsets the curves `entities` by `distance`.
fn offset(entities: &[NameId], distance: f64) -> SketchOp {
    SketchOp::OffsetEntities {
        entities: entities.iter().map(|&name| SketchRef::Name { name }).collect(),
        distance,
        construction: false,
    }
}

/// A reply with a sketch, whose curves lie in its envelope.
struct Shown {
    view: SketchView,
    header: serde_json::Value,
    envelope: Vec<u8>,
}

impl Shown {
    /// The reply to `body`.
    fn to(ui: &mut Ui, body: RequestBody) -> Shown {
        let (reply, header, envelope) = ui.send_raw(body);
        let ReplyResult::Ok { body } = reply.result else {
            panic!("a sketch, got {:?}", reply.result);
        };
        Shown {
            view: sketch(body).0,
            header,
            envelope,
        }
    }

    /// The reply to an edit of one operation.
    fn edited(ui: &mut Ui, op: SketchOp) -> Shown {
        Shown::to(ui, RequestBody::EditSketch { ops: vec![op] })
    }

    /// The places the curve `name` is drawn through.
    fn drawn(&self, name: NameId) -> Vec<Vec3> {
        sketch_polyline(&self.envelope, &self.header, name)
    }

    /// How far the middle of what is drawn of `of` lies from what is drawn of `from`.
    fn apart(&self, of: NameId, from: NameId) -> f64 {
        let of = self.drawn(of);
        self.gap(of[of.len() / 2], from)
    }

    /// How far `place` lies from what is drawn of `from`.
    fn gap(&self, place: Vec3, from: NameId) -> f64 {
        let from = self.drawn(from);
        let gaps = from.windows(2).map(|leg| {
            let (start, way) = (leg[0], leg[1] - leg[0]);
            let share = ((place - start).dot(way) / way.dot(way)).clamp(0.0, 1.0);
            place.dist(start + way * share)
        });
        gaps.fold(f64::INFINITY, f64::min)
    }
}

/// How far what is drawn may lie from the curve: the tolerance of the polylines and the resolution of their numbers.
const DRAWN: f64 = 0.02;

/// By how much another distance of an offset is larger than the one it had: small enough that every curve of the
/// earlier files still has its parallel.
const FARTHER: f64 = 1.1;

/// By how much more than its distance an offset moves at a corner: √2 at a right angle, and a little for sharper ones.
const CORNER_STEP: f64 = 1.5;

#[test]
fn a_spline_of_the_sketch_is_offset_and_its_offset_follows_it() {
    let mut ui = Ui::new();
    let (feature, view) = open_wave(&mut ui);
    let spline = view.entities[0].name;
    // The preview shows the offset, and nothing is made by it.
    let ops = vec![offset(&[spline], 2.0)];
    let (preview, _) = sketch(ui.send(RequestBody::PreviewSketch { ops }));
    assert_eq!(preview.entities.len(), 2);
    let (ended, _) = sketch(ui.send(RequestBody::EndSketchPreview));
    assert_eq!(ended.entities.len(), 1);

    // One given twice counts once.
    let first = Shown::edited(&mut ui, offset(&[spline, spline], 2.0));
    let made = &first.view;
    let [derivation] = &made.derivations[..] else {
        panic!("one offset, got {:?}", made.derivations);
    };
    assert_eq!(
        (&derivation.sources[..], &derivation.own_sources[..]),
        (&[][..], &[spline][..])
    );
    assert_eq!(derivation.kind, DerivationKindSpec::Offset { distance: 2.0 });
    let parallel = made.entities[1].name;
    assert_eq!(made.entities[1].derivation, Some(derivation.name));
    assert_eq!(made.created[0][..2], [derivation.name, parallel]);
    assert!((first.apart(parallel, spline) - 2.0).abs() < DRAWN);

    // It goes along while a point of the spline is dragged.
    let EntitySpec::InterpolatingSpline { points, .. } = &made.entities[0].geometry else {
        panic!("the spline");
    };
    ui.send(RequestBody::DragSketch {
        point: points[1],
        target: [10.0, 9.0, 0.0],
        sight: None,
    });
    let dragged = Shown::to(&mut ui, RequestBody::EndDrag { ops: Vec::new() });
    assert_ne!(dragged.drawn(parallel), first.drawn(parallel));
    assert!((dragged.apart(parallel, spline) - 2.0).abs() < DRAWN);

    // Its distance changes, also to the other side, and it stays what it is.
    let other = Shown::edited(
        &mut ui,
        SketchOp::SetDerivationKind {
            derivation: SketchRef::Name { name: derivation.name },
            kind: DerivationKindSpec::Offset { distance: -1.0 },
        },
    );
    assert_eq!(other.view.entities[1].name, parallel);
    assert!((other.apart(parallel, spline) - 1.0).abs() < DRAWN);

    // Saved and opened, it is as it was and follows on.
    ui.send(RequestBody::FinishSketch { quality: None });
    let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
        panic!("the file of the part");
    };
    let mut again = Ui::new();
    again.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (opened, _) = part(again.send(RequestBody::OpenPart { content, quality: None }));
    assert_eq!(opened.features[0].status, FeatureStatus::Ok);
    let feature_again = opened.features[0].name;
    let reopen = |ui: &mut Ui, feature| Shown::to(ui, RequestBody::OpenSketch { feature, quality: None });
    let (reopened, kept) = (reopen(&mut again, feature_again), reopen(&mut ui, feature));
    for k in 0..2 {
        let [there, here] = [&reopened, &kept].map(|shown| shown.drawn(shown.view.entities[k].name));
        assert_eq!(there, here);
    }
    let read = &reopened.view;
    assert_eq!(read.derivations[0].own_sources, [read.entities[0].name]);
    let point = read.points[2].name;
    again.send(RequestBody::DragSketch {
        point,
        target: [12.0, 8.0, 0.0],
        sight: None,
    });
    let dragged = Shown::to(&mut again, RequestBody::EndDrag { ops: Vec::new() });
    let [spline, parallel] = [0, 1].map(|k| read.entities[k].name);
    assert!((dragged.apart(parallel, spline) - 1.0).abs() < DRAWN);
}

#[test]
fn an_offset_of_the_sketch_becomes_the_users_when_its_link_is_broken() {
    let mut ui = Ui::new();
    let (_, view) = open_wave(&mut ui);
    let spline = view.entities[0].name;
    let made = Shown::edited(&mut ui, offset(&[spline], 2.0)).view;
    let parallel = made.entities[1].name;
    let taken = Shown::edited(
        &mut ui,
        SketchOp::HoldDerivation {
            derivation: SketchRef::Name {
                name: made.derivations[0].name,
            },
        },
    );
    let own = &taken.view;
    assert!(own.derivations.is_empty());
    let curves = own.entities.iter().filter(|e| !e.construction);
    let curves: Vec<_> = curves.collect();
    assert_eq!(curves.len(), 2);
    assert!(curves.iter().all(|e| e.derivation.is_none()));
    let EntitySpec::ControlPointSpline { .. } = &curves[1].geometry else {
        panic!("a spline of the user, got {:?}", curves[1].geometry);
    };
    assert!((taken.apart(curves[1].name, spline) - 2.0).abs() < DRAWN);
    let (undone, _) = sketch(ui.send(RequestBody::UndoSketch));
    assert_eq!(undone.derivations.len(), 1);
    assert_eq!(undone.entities[1].name, parallel);
}

#[test]
fn an_offset_of_the_sketch_is_refused_without_a_parallel_a_curve_or_a_distance() {
    let mut ui = Ui::new();
    let (_, view) = open_wave(&mut ui);
    let spline = view.entities[0].name;
    let code = |refused: RequestError| match refused {
        RequestError::Sketch { error } => (error.code, error.objects),
        other => panic!("an error of the sketch, got {other:?}"),
    };
    let request = |op: SketchOp| RequestBody::EditSketch { ops: vec![op] };
    assert_eq!(
        code(ui.refused(request(offset(&[spline], 60.0)))),
        ("Sketch.NotOffsettable".to_string(), vec![spline])
    );
    let point = view.points[1].name;
    assert_eq!(
        code(ui.refused(request(offset(&[point], 2.0)))).0,
        "Sketch.WrongEntityKind"
    );
    for op in [offset(&[spline], 0.0), offset(&[], 2.0)] {
        assert!(matches!(ui.refused(request(op)), RequestError::BadRequest { .. }));
    }
    // A point of the spline on one of its offset: the offset would follow from itself.
    let made = Shown::edited(&mut ui, offset(&[spline], 2.0)).view;
    let end = |view: &SketchView, entity: usize| match &view.entities[entity].geometry {
        EntitySpec::InterpolatingSpline { points, .. } => points[0],
        EntitySpec::FixedCurve { ends } => ends.expect("two ends")[0],
        other => panic!("a curve, got {other:?}"),
    };
    let merge = SketchOp::MergePoints {
        keep: SketchRef::Name { name: end(&made, 1) },
        remove: SketchRef::Name { name: end(&made, 0) },
    };
    assert_eq!(
        code(ui.refused(request(merge))),
        ("Sketch.OffsetOfItself".to_string(), vec![made.derivations[0].name])
    );
    assert!(
        made.points
            .iter()
            .all(|p| Vec3::from(p.position).z.abs() < LINEAR_RESOLUTION)
    );
}

/// A part with offsets within a sketch, as a file says their sides with `isLeft`.
struct Earlier {
    case: &'static str,
    file: &'static str,
    /// How many offsets have a parallel of a freeform curve that something takes by its points: they are held where
    /// they are.
    held: usize,
}

const EARLIER: [Earlier; 9] = [
    Earlier {
        case: "a spline on both sides, dragged",
        file: include_str!("earlier_offsets/a-spline-on-both-sides.part.json"),
        held: 0,
    },
    Earlier {
        case: "a rectangle on both sides",
        file: include_str!("earlier_offsets/a-rectangle-on-both-sides.part.json"),
        held: 0,
    },
    Earlier {
        case: "two lines that run against each other",
        file: include_str!("earlier_offsets/two-lines-that-run-against-each-other.part.json"),
        held: 0,
    },
    Earlier {
        case: "an offset of an offset",
        file: include_str!("earlier_offsets/an-offset-of-an-offset.part.json"),
        held: 0,
    },
    Earlier {
        case: "a line taken over",
        file: include_str!("earlier_offsets/a-line-taken-over.part.json"),
        held: 0,
    },
    Earlier {
        case: "a parallel taken over",
        file: include_str!("earlier_offsets/a-parallel-taken-over.part.json"),
        held: 0,
    },
    Earlier {
        case: "a line tangent to a parallel",
        file: include_str!("earlier_offsets/a-line-tangent-to-a-parallel.part.json"),
        held: 1,
    },
    Earlier {
        case: "a point in the middle of a parallel",
        file: include_str!("earlier_offsets/the-middle-of-a-parallel.part.json"),
        held: 1,
    },
    Earlier {
        case: "a pattern along a parallel",
        file: include_str!("earlier_offsets/a-pattern-along-a-parallel.part.json"),
        held: 1,
    },
];

/// The sketch of the only feature of the file `content`, opened in a session of its own, once the part is regenerated.
fn opened_sketch(content: &str, case: &str) -> (Ui, Shown) {
    let mut ui = Ui::new();
    ui.send(RequestBody::Hello {
        version: PROTOCOL_VERSION,
    });
    let (opened, _) = part(ui.send(RequestBody::OpenPart {
        content: content.to_string(),
        quality: None,
    }));
    assert_eq!(opened.features[0].status, FeatureStatus::Ok, "{case}");
    let feature = opened.features[0].name;
    let shown = Shown::to(&mut ui, RequestBody::OpenSketch { feature, quality: None });
    (ui, shown)
}

/// How many curves of the sketch are fixed: here the parallels of freeform curves that follow them.
fn parallels(view: &SketchView) -> usize {
    let is_parallel = |e: &&SketchEntityView| matches!(e.geometry, EntitySpec::FixedCurve { .. });
    view.entities.iter().filter(is_parallel).count()
}

#[test]
fn a_file_that_says_the_sides_of_an_offset_the_other_way_round_opens_as_it_was() {
    for Earlier { case, file, held } in EARLIER {
        assert!(file.contains("\"isLeft\""), "{case}: the file has the other form");
        let stored: serde_json::Value = serde_json::from_str(file).expect("the file is JSON");
        let stored = &stored["features"][0]["content"]["sketch"];
        let (mut ui, shown) = opened_sketch(file, case);
        // Every point is where it was, and what is on it.
        for point in stored["points"].as_array().expect("points") {
            let [x, y] = [0, 1].map(|k| point["position"][k].as_f64().expect("a coordinate"));
            let place = Vec3::new(x, y, 0.0);
            let is_there = |p: &SketchPointView| Vec3::from(p.position).coincides(place, LINEAR_RESOLUTION);
            assert!(shown.view.points.iter().any(is_there), "{case}: a point at {place:?}");
        }
        let entities = stored["entities"].as_array().expect("entities");
        let were = entities.iter().filter(|e| e["geometry"]["type"] == "fixedCurve");
        assert_eq!(parallels(&shown.view), were.count(), "{case}");
        let count = |list: &str| stored[list].as_array().map_or(0, Vec::len);
        assert_eq!(shown.view.constraints.len(), count("constraints"), "{case}");
        assert_eq!(shown.view.patterns.len(), count("patterns"), "{case}");
        let (stay, follow): (Vec<_>, Vec<_>) = shown
            .view
            .derivations
            .iter()
            .cloned()
            .partition(|offset| offset.own_sources.is_empty());
        assert_eq!(stay.len(), held, "{case}");

        // Another distance moves each offset that follows on, to the side it lies on.
        for offset in follow {
            let DerivationKindSpec::Offset { distance } = offset.kind else {
                panic!("{case}: an offset, got {:?}", offset.kind);
            };
            let before = Shown::to(&mut ui, RequestBody::EndSketchPreview);
            let wider = SketchOp::SetDerivationKind {
                derivation: SketchRef::Name { name: offset.name },
                kind: DerivationKindSpec::Offset {
                    distance: distance * FARTHER,
                },
            };
            let after = Shown::edited(&mut ui, wider);
            let of_offset = |e: &&SketchEntityView| e.derivation == Some(offset.name);
            for curve in after.view.entities.iter().filter(of_offset) {
                let drawn = after.drawn(curve.name);
                let gap = |shown: &Shown, names: &[NameId]| {
                    let gaps = names.iter().map(|&name| shown.gap(drawn[drawn.len() / 2], name));
                    gaps.fold(f64::INFINITY, f64::min)
                };
                let from_source = gap(&after, &offset.own_sources);
                assert!(
                    (from_source - (distance * FARTHER).abs()).abs() < DRAWN,
                    "{case}: {from_source}"
                );
                let step = distance.abs() * (FARTHER - 1.0);
                assert!(
                    gap(&before, &[curve.name]) < step * CORNER_STEP + DRAWN,
                    "{case}: it changed sides"
                );
            }
        }

        // The file it is saved to has the form of today, and opens the same.
        ui.send(RequestBody::FinishSketch { quality: None });
        let ReplyBody::PartFile { content } = ui.send(RequestBody::SavePart) else {
            panic!("{case}: a file");
        };
        assert!(!content.contains("isLeft"), "{case}");
        let (mut again, _) = opened_sketch(&content, case);
        let ReplyBody::PartFile { content: same } = again.send(RequestBody::SavePart) else {
            panic!("{case}: a file");
        };
        assert_eq!(same, content, "{case}");
    }
}
