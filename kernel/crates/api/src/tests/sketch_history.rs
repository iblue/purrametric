//! The history of an open sketch: whatever is drawn, taken from the model, cut, mirrored, repeated, driven by a
//! variable, previewed, dragged and refused in between, undo and redo show every state as it was shown when it was
//! made, and a finished sketch opens as it was left.

use pm_numerics::{LINEAR_RESOLUTION, SplitMix64, Vec3};
use pm_protocol::sketch::{DerivationKindSpec, SketchChamferSpec, SketchEntityView};
use pm_protocol::sketch_pattern::{
    SketchAngularStepSpec, SketchDirectionSpec, SketchLinearStepSpec, SketchPatternSpec, SketchPatternView,
    SketchSpacing, SketchTurnSpec,
};
use pm_protocol::variables::VariableView;

use super::*;

/// The sequences played, and the acts of each: enough that every tool is undone and redone several times, and below
/// two seconds.
const SEQUENCES: u64 = 24;
const ACTS: u32 = 30;

/// How far from the origin is drawn, in mm: over the block, which is 20 by 10, and past its sides.
const PAPER: f64 = 40.0;

/// The requests of a drag before the pointer lets go.
const DRAG_STEPS: u32 = 3;

/// The open sketch with everything the session has shown of its history.
struct Walk {
    ui: Ui,
    random: SplitMix64,
    /// The Face and the Edges of the block before the sketch.
    face: NameId,
    edges: Vec<NameId>,
    /// The states of the history in order, as the session showed each when it was made.
    states: Vec<SketchView>,
    /// The state the sketch is in.
    at: usize,
    /// The steps made, those that were taken back and followed by another one included.
    made: usize,
}

/// What a view shows of the state itself: without what the last request created and where in the history it is.
fn state(view: &SketchView) -> SketchView {
    SketchView {
        created: Vec::new(),
        can_undo: false,
        can_redo: false,
        revision: 0,
        ..view.clone()
    }
}

impl Walk {
    /// A sketch on Top beside a block, in a part with the variable `v` of 1.
    fn new(sequence: u64) -> Walk {
        let mut ui = Ui::new();
        let (opened, end) = sketch_beside_a_block(&mut ui);
        let feature = opened.feature;
        ui.send(RequestBody::CancelSketch);
        ui.send(RequestBody::Edit {
            edit: FeatureEdit::SetVariables {
                variables: vec![VariableView {
                    name: "v".to_string(),
                    expression: "1".to_string(),
                }],
                renames: Vec::new(),
            },
            quality: None,
        });
        let (opened, _) = sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
        Walk {
            ui,
            random: SplitMix64::new(sequence),
            face: end.face,
            edges: end.edges.iter().map(|edge| edge.edge).collect(),
            states: vec![opened],
            at: 0,
            made: 0,
        }
    }

    fn now(&self) -> &SketchView {
        &self.states[self.at]
    }

    fn below(&mut self, n: usize) -> usize {
        self.random.below(n as u64) as usize
    }

    fn of<T: Copy>(&mut self, list: &[T]) -> Option<T> {
        (!list.is_empty()).then(|| list[self.below(list.len())])
    }

    fn place(&mut self) -> [f64; 3] {
        [
            self.random.between(-PAPER, PAPER),
            self.random.between(-PAPER, PAPER),
            0.0,
        ]
    }

    /// An entity of the sketch, a line if `straight`.
    fn entity(&mut self, straight: bool) -> Option<SketchRef> {
        let is_wanted = |g: &EntitySpec<NameId>| !straight || matches!(g, EntitySpec::Line { .. });
        let all: Vec<NameId> = self
            .now()
            .entities
            .iter()
            .filter(|e| is_wanted(&e.geometry))
            .map(|e| e.name)
            .collect();
        self.of(&all).map(|name| SketchRef::Name { name })
    }

    fn point(&mut self) -> Option<NameId> {
        let all: Vec<NameId> = self.now().points.iter().map(|p| p.name).collect();
        self.of(&all)
    }

    /// A dimension of the sketch with its value.
    fn dimension(&mut self) -> Option<(SketchRef, f64)> {
        let all: Vec<(NameId, f64)> = self
            .now()
            .constraints
            .iter()
            .filter_map(|c| Some((c.name, c.dimension.as_ref()?.value)))
            .collect();
        let (name, value) = self.of(&all)?;
        Some((SketchRef::Name { name }, value))
    }

    /// A corner of two lines with one of them; none if there is none.
    fn corner(&mut self) -> Option<(SketchRef, SketchRef)> {
        let now = self.now();
        let lines_at = |point: NameId| -> Vec<NameId> {
            let ends = |g: &EntitySpec<NameId>| match g {
                EntitySpec::Line { start, end } => *start == point || *end == point,
                _ => false,
            };
            now.entities
                .iter()
                .filter(|e| ends(&e.geometry))
                .map(|e| e.name)
                .collect()
        };
        let corners: Vec<(NameId, NameId)> = now
            .points
            .iter()
            .map(|p| (p.name, lines_at(p.name)))
            .filter(|(_, lines)| lines.len() == 2)
            .map(|(corner, lines)| (corner, lines[0]))
            .collect();
        let (corner, first) = self.of(&corners)?;
        Some((SketchRef::Name { name: corner }, SketchRef::Name { name: first }))
    }

    /// Two lines from a point to another and on to a third, or a conic from the first to the third with the second as
    /// its apex.
    fn drawn(&mut self) -> Vec<SketchOp> {
        let line = |start: u32, end: u32| SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: created(start),
                end: created(end),
            },
            construction: false,
        };
        let points = [(); 3].map(|()| self.place());
        let mut ops: Vec<SketchOp> = points.map(|position| SketchOp::AddPoint { position }).to_vec();
        if self.below(3) > 0 {
            ops.extend([line(0, 1), line(1, 2)]);
            return ops;
        }
        let [start, apex, end] = points.map(Vec3::from);
        let middle = (start + end) * 0.5;
        let shoulder = middle + (apex - middle) * self.random.between(0.1, 0.9);
        ops.push(SketchOp::AddShape {
            shape: ShapeSpec::Conic {
                start: created(0),
                end: created(2),
                apex: created(1),
                shoulder: [shoulder.x, shoulder.y, 0.0],
            },
            construction: false,
        });
        ops
    }

    fn pattern(&mut self) -> Option<SketchOp> {
        let seeds = vec![self.entity(false)?];
        let count = 2 + self.below(3) as u32;
        let layout = match self.point() {
            Some(center) if self.below(2) == 0 => SketchPatternSpec::Circular {
                center: SketchRef::Name { name: center },
                count,
                turn: Some(SketchTurnSpec {
                    step: SketchAngularStepSpec::New {
                        reverse: false,
                        angle: self.random.between(0.2, 1.4),
                    },
                    spacing: SketchSpacing::Step,
                }),
            },
            _ => SketchPatternSpec::Linear {
                first: SketchDirectionSpec {
                    step: SketchLinearStepSpec::New {
                        along: None,
                        reverse: false,
                        distance: self.random.between(3.0, 30.0),
                    },
                    spacing: SketchSpacing::Step,
                    count,
                },
                second: None,
            },
        };
        Some(SketchOp::AddPattern {
            seeds,
            layout,
            expressions: Default::default(),
            skipped: Vec::new(),
        })
    }

    /// The operations of an edit; none if the sketch has not what it needs.
    fn ops(&mut self) -> Option<Vec<SketchOp>> {
        let op = match self.below(15) {
            0..3 => return Some(self.drawn()),
            3 => {
                let (corner, _) = self.corner()?;
                let radius = self.random.between(0.5, 12.0);
                SketchOp::Fillet { corner, radius }
            }
            4 => {
                let (corner, first) = self.corner()?;
                let distance = self.random.between(0.5, 60.0);
                SketchOp::Chamfer {
                    corner,
                    first,
                    size: SketchChamferSpec::Equal { distance },
                }
            }
            5 => SketchOp::Mirror {
                entities: vec![self.entity(false)?],
                line: match self.below(2) {
                    0 => self.entity(true)?,
                    _ => SketchRef::Name {
                        name: self.of(&self.edges.clone())?,
                    },
                },
            },
            6 => self.pattern()?,
            7 | 8 => {
                let (kind, source) = match self.below(4) {
                    0 => (DerivationKindSpec::Convert, self.of(&self.edges.clone())?),
                    1 => (DerivationKindSpec::Convert, self.face),
                    2 => {
                        let SketchRef::Name { name } = self.entity(false)? else {
                            unreachable!("an entity of the sketch goes by its name")
                        };
                        let distance = self.random.between(-3.0, 3.0);
                        (DerivationKindSpec::Offset { distance }, name)
                    }
                    _ => {
                        let distance = self.random.between(-3.0, 6.0);
                        (DerivationKindSpec::Offset { distance }, self.face)
                    }
                };
                SketchOp::Derive {
                    kind,
                    sources: vec![source],
                    construction: false,
                }
            }
            9 => {
                let (constraint, value) = self.dimension()?;
                let value = value * self.random.between(0.6, 1.5);
                SketchOp::SetValue { constraint, value }
            }
            10 => SketchOp::SetExpression {
                constraint: self.dimension()?.0,
                expression: format!("v * {}", self.random.between(2.0, 40.0)),
            },
            11 => SketchOp::RemoveEntity {
                entity: self.entity(false)?,
            },
            12 => SketchOp::AddConstraint {
                constraint: ConstraintSpec::HorizontalLine {
                    line: self.entity(true)?,
                },
            },
            13 => SketchOp::MergePoints {
                keep: SketchRef::Name { name: self.point()? },
                remove: SketchRef::Name { name: self.point()? },
            },
            _ => {
                let (a, b) = (self.point()?, self.point()?);
                let place = |name| {
                    self.now()
                        .points
                        .iter()
                        .find(|p| p.name == name)
                        .expect("a point")
                        .position
                };
                let apart = Vec3::from(place(a)).dist(Vec3::from(place(b)));
                SketchOp::AddConstraint {
                    constraint: ConstraintSpec::PointPointDistance {
                        a: SketchRef::Name { name: a },
                        b: SketchRef::Name { name: b },
                        value: apart,
                    },
                }
            }
        };
        Some(vec![op])
    }

    /// The view the session replies a request with; none if it refuses it.
    fn asked(&mut self, body: RequestBody) -> Option<SketchView> {
        match self.ui.send_raw(body).0.result {
            ReplyResult::Ok { body } => Some(sketch(body).0),
            ReplyResult::Failed {
                error: RequestError::Internal { error },
            } => panic!("a bug of the kernel: {error:?}"),
            ReplyResult::Failed { .. } => None,
        }
    }

    /// The history goes on from the state it is in with `view`.
    fn made(&mut self, view: SketchView) {
        self.states.truncate(self.at + 1);
        self.states.push(view);
        self.at += 1;
        self.made += 1;
    }

    /// Checks that the session shows the state the sketch is in, and tells which way the history goes on from it.
    fn assert_shown(&self, view: &SketchView, case: &str) {
        assert_eq!(state(view), state(self.now()), "{case}: not the state it was");
        assert_eq!(
            (view.can_undo, view.can_redo),
            (self.at > 0, self.at + 1 < self.states.len()),
            "{case}: where the history goes on"
        );
    }

    /// One step back or forward; refused where the history ends, and then nothing changes.
    fn stepped(&mut self, back: bool, case: &str) {
        let (body, at) = match back {
            true => (RequestBody::UndoSketch, self.at.checked_sub(1)),
            false => (
                RequestBody::RedoSketch,
                Some(self.at + 1).filter(|at| *at < self.states.len()),
            ),
        };
        let view = self.asked(body);
        assert_eq!(view.is_some(), at.is_some(), "{case}: where the history ends");
        if let (Some(view), Some(at)) = (view, at) {
            self.at = at;
            self.assert_shown(&view, case);
        }
    }

    /// Drags a point; the drag ends as a step, or an undo or an edit comes in between.
    fn dragged(&mut self, case: &str) {
        let Some(point) = self.point() else { return };
        let mut is_dragged = false;
        for _ in 0..DRAG_STEPS {
            let target = self.place();
            is_dragged |= self
                .asked(RequestBody::DragSketch {
                    point,
                    target,
                    sight: None,
                })
                .is_some();
        }
        if self.below(3) == 0 {
            return self.stepped(true, case);
        }
        let ended = self.asked(RequestBody::EndDrag { ops: Vec::new() });
        match (ended, is_dragged) {
            (Some(view), true) => self.made(view),
            (Some(view), false) => self.assert_shown(&view, case),
            (None, _) => panic!("{case}: the end of a drag is refused"),
        }
    }

    /// Previews an edit, and carries it out or not.
    fn edited(&mut self, case: &str) {
        let Some(ops) = self.ops() else { return };
        let case = format!("{case}, {ops:?}");
        let previewed = match self.below(2) {
            0 => Some(self.asked(RequestBody::PreviewSketch { ops: ops.clone() })),
            _ => None,
        };
        if self.below(4) == 0 {
            let ended = self.asked(RequestBody::EndSketchPreview).expect("a sketch is open");
            return self.assert_shown(&ended, &case);
        }
        let made = self.asked(RequestBody::EditSketch { ops });
        if let Some(previewed) = &previewed {
            let shown = |view: &Option<SketchView>| view.as_ref().map(|v| (v.points.clone(), v.constraints.clone()));
            assert_eq!(shown(previewed), shown(&made), "{case}: not as it was previewed");
        }
        match made {
            Some(view) => self.made(view),
            None => {
                let ended = self.asked(RequestBody::EndSketchPreview).expect("a sketch is open");
                self.assert_shown(&ended, &case);
            }
        }
    }
}

/// Checks that a sketch that was finished opens as it was left: the same objects under the same names, and everything
/// where it was. The part regenerated in between, which places what is taken from the model anew.
fn assert_opened_as_left(opened: &SketchView, left: &SketchView, case: &str) {
    // What each view names, and the places it gives, both in its order.
    let named = |view: &SketchView| {
        let points: Vec<NameId> = view.points.iter().map(|p| p.name).collect();
        let constraints: Vec<NameId> = view.constraints.iter().map(|c| c.name).collect();
        let kind = |geometry: &EntitySpec<NameId>| std::mem::discriminant(geometry);
        let entities: Vec<_> = view.entities.iter().map(|e| (e.name, kind(&e.geometry))).collect();
        let pattern = |p: &SketchPatternView| (p.name, p.seeds.clone(), p.layout, p.skipped.clone());
        let patterns: Vec<_> = view.patterns.iter().map(pattern).collect();
        (points, constraints, entities, patterns)
    };
    let places = |view: &SketchView| -> Vec<Vec3> {
        let radius = |e: &SketchEntityView| match e.geometry {
            EntitySpec::Circle { radius, .. } => Some(Vec3::X * radius),
            _ => None,
        };
        let points = view.points.iter().map(|p| Vec3::from(p.position));
        let markers = view.patterns.iter().flat_map(|p| &p.instances);
        points
            .chain(view.entities.iter().filter_map(radius))
            .chain(markers.map(|m| Vec3::from(m.position)))
            .collect()
    };
    assert_eq!(named(opened), named(left), "{case}: opened with other objects");
    for (is, was) in places(opened).into_iter().zip(places(left)) {
        assert!(
            is.dist(was) <= LINEAR_RESOLUTION,
            "{case}: at {is:?} and left at {was:?}"
        );
    }
}

/// Plays a sequence of acts on a new sketch, takes all of them back and does them again, and finishes and opens the
/// sketch. Returns how many of the acts made a step of the history.
fn play(sequence: u64) -> usize {
    let mut walk = Walk::new(sequence);
    for act in 0..ACTS {
        let case = format!("sequence {sequence}, act {act}");
        match walk.below(10) {
            0..6 => walk.edited(&case),
            6 => walk.dragged(&case),
            7 | 8 => walk.stepped(true, &case),
            _ => walk.stepped(false, &case),
        }
    }
    // All the way back and forward again, where every state is as it was made.
    let case = format!("sequence {sequence}, at the end");
    while walk.at > 0 {
        walk.stepped(true, &case);
    }
    while walk.at + 1 < walk.states.len() {
        walk.stepped(false, &case);
    }
    let left = walk.now().clone();
    walk.ui.send(RequestBody::FinishSketch { quality: None });
    let feature = left.feature;
    let opened = walk.asked(RequestBody::OpenSketch { feature, quality: None });
    let opened = opened.expect("the sketch of the part");
    assert_opened_as_left(&opened, &left, &case);
    walk.made
}

/// Closes the open sketch by finishing it, and returns the part if it changed.
fn finished(ui: &mut Ui) -> Option<PartView> {
    match ui.send(RequestBody::FinishSketch { quality: None }) {
        ReplyBody::SketchClosed { part, .. } => part,
        other => panic!("the sketch closes: {other:?}"),
    }
}

#[test]
fn a_sketch_finished_as_it_was_opened_leaves_the_history_of_the_part() {
    let mut ui = Ui::new();
    let (opened, _) = sketch_beside_a_block(&mut ui);
    let feature = opened.feature;
    let open = |ui: &mut Ui| sketch(ui.send(RequestBody::OpenSketch { feature, quality: None }));
    assert_eq!(finished(&mut ui), None);
    // What was drawn and taken back is no change either.
    open(&mut ui);
    let point = SketchOp::AddPoint {
        position: [0.0, 0.0, 0.0],
    };
    ui.send(RequestBody::EditSketch {
        ops: vec![point.clone()],
    });
    ui.send(RequestBody::UndoSketch);
    assert_eq!(finished(&mut ui), None);
    // The step undone is the insertion of the sketch, the last one made, and it can be redone.
    let (before, _) = part(ui.send(RequestBody::Undo { quality: None }));
    assert!(before.features.iter().all(|f| f.name != feature));
    part(ui.send(RequestBody::Redo { quality: None }));
    // An edit is one step.
    open(&mut ui);
    ui.send(RequestBody::EditSketch { ops: vec![point] });
    assert!(finished(&mut ui).is_some());
    let (before, _) = part(ui.send(RequestBody::Undo { quality: None }));
    assert!(before.features.iter().any(|f| f.name == feature));
}

#[test]
fn a_part_saved_while_its_sketch_is_open_holds_the_sketch_as_it_is() {
    let saved = |ui: &mut Ui| match ui.send(RequestBody::SavePart) {
        ReplyBody::PartFile { content } => content,
        other => panic!("not a part file: {other:?}"),
    };
    let mut ui = Ui::new();
    let (opened, _) = sketch_beside_a_block(&mut ui);
    let before = saved(&mut ui);
    let (drawn, _) = sketch(ui.send(RequestBody::EditSketch {
        ops: vec![SketchOp::AddPoint {
            position: [3.0, 4.0, 0.0],
        }],
    }));
    assert_eq!(drawn.points.len(), opened.points.len() + 1);
    let content = saved(&mut ui);
    let mut again = Ui::new();
    let (read, _) = part(again.send(RequestBody::OpenPart { content, quality: None }));
    let feature = read.features.last().expect("the sketch").name;
    let (reopened, _) = sketch(again.send(RequestBody::OpenSketch { feature, quality: None }));
    assert_eq!(reopened.points.len(), drawn.points.len());
    assert!(!reopened.can_undo, "the history of the sketch is not saved");
    // The applied part is as it was: what was drawn goes with the sketch.
    ui.send(RequestBody::CancelSketch);
    assert_eq!(saved(&mut ui), before);
}

#[test]
fn undo_and_redo_show_every_state_as_it_was_and_a_finished_sketch_opens_as_it_was_left() {
    let made: usize = (0..SEQUENCES).map(play).sum();
    // Many acts make a step, so that there is a history to go back in.
    assert!(made > (SEQUENCES * u64::from(ACTS) / 4) as usize, "{made} steps");
}

/// Plays the sequences from `SEQUENCES_FROM` up to `SEQUENCES_TO` and names every one that fails with its message.
#[test]
#[ignore = "a long run after a change of the session or of a tool, not one of every build"]
fn many_histories_are_told() {
    let number = |name: &str| std::env::var(name).ok()?.parse::<u64>().ok();
    let (from, to) = (
        number("SEQUENCES_FROM").unwrap_or(0),
        number("SEQUENCES_TO").unwrap_or(1000),
    );
    let failed = (from..to).filter(|&sequence| std::panic::catch_unwind(|| play(sequence)).is_err());
    let failed: Vec<u64> = failed.collect();
    assert!(failed.is_empty(), "{failed:?}");
}
