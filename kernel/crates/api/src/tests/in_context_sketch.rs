//! The tests of a sketch that takes edges and points of the other components while its part is edited in the context
//! of an assembly: every operation that names an object outside the sketch, the points to snap to, the links in the
//! view, the update, undo, redo, the file and what is refused.

use pm_numerics::Vec3;
use pm_protocol::assembly::{AssemblyRequest, AssemblyView, ComponentMotion, ComponentSource, OccurrenceReferenceView};
use pm_protocol::sketch::{DimensionPick, PierceNear, SketchDerivationView, SurroundingObjectView};

use super::*;

/// How far a place may lie from the one computed by hand.
const NEAR: f64 = 1e-6;

/// A session with an assembly of two components of one part, a block 20 × 10 × 10 from its origin: the first at
/// (0, 0, 0), the second at (0, 40, 0), which is edited in context with a sketch on Top open.
struct Context {
    ui: Ui,
    /// The path of the component beside the edited one.
    other: Vec<NameId>,
    /// The path of the edited component.
    edited: Vec<NameId>,
    definition: u32,
    feature: NameId,
    objects: Vec<SurroundingObjectView>,
}

fn request(ui: &mut Ui, request: AssemblyRequest) -> ReplyBody {
    ui.send(RequestBody::Assembly { request })
}

fn assembly_of(body: ReplyBody) -> AssemblyView {
    match body {
        ReplyBody::Assembly { assembly, .. } => *assembly,
        ReplyBody::Part { around, .. } | ReplyBody::SketchClosed { around, .. } => around.expect("in context").assembly,
        other => panic!("no assembly: {other:?}"),
    }
}

fn part_file(length: f64) -> String {
    let mut ui = Ui::new();
    block(&mut ui, length);
    match ui.send(RequestBody::SavePart) {
        ReplyBody::PartFile { content } => content,
        other => panic!("no part file: {other:?}"),
    }
}

impl Context {
    fn new(spatial: bool) -> Context {
        let content = part_file(10.0);
        let mut ui = Ui::new();
        ui.send(RequestBody::Hello {
            version: PROTOCOL_VERSION,
        });
        let label = "Top".to_string();
        request(&mut ui, AssemblyRequest::NewAssembly { label, quality: None });
        let mut insert = |at: [f64; 3]| {
            let source = ComponentSource::File {
                content: content.clone(),
                label: "Block".to_string(),
                library: None,
            };
            let insert = AssemblyRequest::InsertComponent {
                source,
                at,
                quality: None,
            };
            assembly_of(request(&mut ui, insert))
        };
        insert([0.0; 3]);
        let view = insert([0.0, 40.0, 0.0]);
        let [other, edited] = [0, 1].map(|at: usize| view.occurrences[at].path.clone());
        let path = edited.clone();
        request(&mut ui, AssemblyRequest::EditInContext { path, quality: None });
        let spec = match spatial {
            true => FeatureSpec::SpatialSketch,
            false => FeatureSpec::Sketch {
                placement: PlaneChoice::Base { plane: BasePlane::Top },
                flip: false,
            },
        };
        let (inserted, _) = part(ui.send(RequestBody::Edit {
            edit: FeatureEdit::Insert {
                spec,
                expressions: Vec::new(),
            },
            quality: None,
        }));
        let mut context = Context {
            definition: view.occurrences[1].definition,
            feature: inserted.features[2].name,
            objects: Vec::new(),
            ui,
            other,
            edited,
        };
        context.open();
        context.objects = context.surroundings();
        context
    }

    fn open(&mut self) -> SketchView {
        let open = RequestBody::OpenSketch {
            feature: self.feature,
            quality: None,
        };
        sketch(self.ui.send(open)).0
    }

    fn surroundings(&mut self) -> Vec<SurroundingObjectView> {
        let path = self.other.clone();
        match self.ui.send(RequestBody::SketchSurroundings { path }) {
            ReplyBody::SketchSurroundings { objects } => objects,
            other => panic!("no surroundings: {other:?}"),
        }
    }

    /// The name the sketch knows the object of the other component by whose own name is `text`.
    fn known(&self, text: &str) -> NameId {
        let of = |o: &&SurroundingObjectView| self.ui.text(o.object) == text;
        let found = self.objects.iter().find(of);
        found.unwrap_or_else(|| panic!("an object {text}")).known
    }

    /// The edge of the block between two of its faces: the sides 1 (y = 0), 2 (x = 20), 3 (y = 10), 4 (x = 0) of the
    /// rectangle, the upper one (5) or the lower one (6).
    fn edge(&self, a: usize, b: usize) -> NameId {
        let known = self.objects.iter().filter(|o| self.faces_of(o.object).len() == 2);
        let mut known = known.filter(|o| self.faces_of(o.object).iter().all(|f| [a, b].contains(f)));
        known.next().expect("an edge").known
    }

    /// The vertex of the block between three of its faces, counted as for [`Context::edge`].
    fn corner(&self, faces: [usize; 3]) -> NameId {
        let known = self.objects.iter().filter(|o| self.faces_of(o.object).len() == 3);
        let mut known = known.filter(|o| self.faces_of(o.object).iter().all(|f| faces.contains(f)));
        known.next().expect("a vertex").known
    }

    /// The faces an edge or a vertex of the block lies between; none for a face.
    fn faces_of(&self, object: NameId) -> Vec<usize> {
        let node = self.ui.nodes.iter().find(|n| n.id == object).expect("sent");
        let faces = match &node.body {
            NameBody::Edge { faces } => faces,
            NameBody::Vertex { around } => around,
            _ => return Vec::new(),
        };
        let number = |face: &NameId| {
            let text = self.ui.text(*face);
            match (1..=4).find(|n| text.contains(&format!("· Side(Sketch 1 / Line {n}"))) {
                Some(side) => side,
                None if text.contains("· End(") => 5,
                None => 6,
            }
        };
        faces.iter().map(number).collect()
    }

    fn edit(&mut self, ops: Vec<SketchOp>) -> SketchView {
        sketch(self.ui.send(RequestBody::EditSketch { ops })).0
    }

    fn finish(&mut self) -> AssemblyView {
        assembly_of(self.ui.send(RequestBody::FinishSketch { quality: None }))
    }

    fn exit(&mut self) -> AssemblyView {
        assembly_of(request(&mut self.ui, AssemblyRequest::ExitInContext { quality: None }))
    }

    /// Edits the part again from the component at `path` and opens its sketch.
    fn reopen(&mut self, path: Vec<NameId>) -> SketchView {
        request(&mut self.ui, AssemblyRequest::EditInContext { path, quality: None });
        self.open()
    }

    /// Moves the other component by `motion`.
    fn move_other(&mut self, motion: ComponentMotion) {
        let component = self.other[0];
        let quality = None;
        request(
            &mut self.ui,
            AssemblyRequest::MoveComponent {
                component,
                motion,
                quality,
            },
        );
    }

    /// Turns the other component by a quarter about the z axis of the root, then shifts it by `shift`.
    fn turn_other(&mut self, shift: [f64; 3]) {
        self.move_other(ComponentMotion::Rotate {
            origin: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            angle: std::f64::consts::FRAC_PI_2,
        });
        self.move_other(ComponentMotion::Translate { shift });
    }

    fn update(&mut self) -> AssemblyView {
        let definition = self.definition;
        assembly_of(request(
            &mut self.ui,
            AssemblyRequest::UpdateInContext {
                definition,
                quality: None,
            },
        ))
    }
}

/// The derivation of `view` whose only source is `source`.
fn from(view: &SketchView, source: NameId) -> &SketchDerivationView {
    let mut found = view.derivations.iter().filter(|d| d.sources == [source]);
    found.next().expect("a derivation from it")
}

/// The places of the points of `view` some derivation has, all whole numbers here, in order.
fn taken_places(view: &SketchView) -> Vec<[i64; 3]> {
    let taken = view.points.iter().filter(|p| p.derivation.is_some());
    let mut places: Vec<_> = taken
        .map(|p| {
            assert!(
                p.position.iter().all(|c| (c - c.round()).abs() < NEAR),
                "{:?}",
                p.position
            );
            p.position.map(|c| c.round() as i64)
        })
        .collect();
    places.sort_unstable();
    places
}

/// The code of a refusal.
fn code(error: RequestError) -> String {
    match error {
        RequestError::Refused { error } | RequestError::Sketch { error } => error.code,
        other => panic!("{other:?}"),
    }
}

fn name(name: NameId) -> SketchRef {
    SketchRef::Name { name }
}

#[test]
fn a_converted_edge_says_how_far_it_lies_beside_the_plane_of_the_sketch() {
    // The other block stands on the plane of the sketch, 10 high.
    let mut context = Context::new(false);
    let [upper, lower, upright] = [context.edge(3, 5), context.edge(3, 6), context.edge(2, 3)];
    let derive = |kind: DerivationKindSpec, source: NameId| SketchOp::Derive {
        kind,
        sources: vec![source],
        construction: true,
    };
    let view = context.edit(vec![
        derive(DerivationKindSpec::Convert, upper),
        derive(DerivationKindSpec::Convert, lower),
        derive(DerivationKindSpec::Convert, upright),
    ]);
    let check = |view: &SketchView| {
        let beside = |source: NameId| from(view, source).beside;
        let near = |found: Option<[f64; 2]>, expected: [f64; 2]| {
            let found = found.expect("beside the plane");
            assert!(
                found.iter().zip(expected).all(|(a, b)| (a - b).abs() < NEAR),
                "{found:?}"
            );
        };
        near(beside(upper), [10.0, 10.0]);
        near(beside(upright), [0.0, 10.0]);
        assert_eq!(beside(lower), None, "in the plane");
    };
    check(&view);
    // A derivation of another kind from the same edge has no distance: its point lies in the plane.
    let view = context.edit(vec![derive(DerivationKindSpec::Intersection, upright)]);
    let pierced = view.derivations.last().expect("one");
    assert_eq!((pierced.kind, pierced.beside), (DerivationKindSpec::Intersection, None));
    check(&view);
    // The sketch opened again measures anew: nothing of it is in the part.
    context.finish();
    check(&context.open());
}

#[test]
fn an_edge_and_a_corner_of_another_component_are_taken_by_every_operation_as_those_of_the_part() {
    let mut context = Context::new(false);
    // In the frame of the part the other block lies from (0, -40) to (20, -30).
    let (edge, corner) = (context.edge(3, 5), context.corner([3, 2, 5]));
    // A line of the user from the corner, and a relation of it to the edge, in one batch.
    let view = context.edit(vec![
        SketchOp::AddPoint {
            position: [25.0, -5.0, 0.0],
        },
        SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: name(corner),
                end: created(0),
            },
            construction: false,
        },
        SketchOp::AddConstraint {
            constraint: ConstraintSpec::Perpendicular {
                curve_a: created(1),
                curve_b: name(edge),
            },
        },
    ]);
    assert_eq!(taken_places(&view), [[0, -30, 0], [20, -30, 0]], "each end once");
    let link = from(&view, edge).link.clone().expect("a link");
    assert_eq!((link.component, link.from), (context.other.clone(), None));
    let free = view
        .points
        .iter()
        .find(|p| p.derivation.is_none() && p.position[1] > -29.0 && p.position[1] < -0.5);
    assert!(
        (free.expect("the end").position[0] - 20.0).abs() < NEAR,
        "perpendicular to the edge"
    );
    // A dimension offered on the edge names it, and is taken as offered; the sketch has the edge already.
    let picks = vec![
        DimensionPick { name: edge, turn: 0 },
        DimensionPick {
            name: view
                .points
                .iter()
                .find(|p| p.position == [0.0; 3])
                .expect("the origin")
                .name,
            turn: 0,
        },
    ];
    let ReplyBody::DimensionCandidates { candidates } = context.ui.send(RequestBody::DimensionCandidates { picks })
    else {
        panic!("candidates")
    };
    assert!((candidates[0].dimension.value - 30.0).abs() < NEAR);
    let derivations = view.derivations.len();
    // An edge the sketch has not yet, by its dimension: the edge comes along.
    let far = context.edge(1, 5);
    let picks = vec![DimensionPick { name: far, turn: 0 }];
    let ReplyBody::DimensionCandidates { candidates } = context.ui.send(RequestBody::DimensionCandidates { picks })
    else {
        panic!("candidates")
    };
    assert!((candidates[0].dimension.value - 20.0).abs() < NEAR, "its length");
    // Convert takes several edges of the component in one derivation.
    let sources = vec![context.edge(1, 5), context.edge(2, 5)];
    let view = context.edit(vec![SketchOp::Derive {
        kind: DerivationKindSpec::Convert,
        sources: sources.clone(),
        construction: false,
    }]);
    assert_eq!(view.derivations.len(), derivations + 1);
    let converted = view.derivations.last().expect("one");
    assert_eq!(converted.sources, sources);
    assert_eq!(
        taken_places(&view),
        [[0, -40, 0], [0, -30, 0], [20, -40, 0], [20, -30, 0]]
    );
    // A point pierced by an upright edge.
    let origin = view
        .points
        .iter()
        .find(|p| p.position == [0.0; 3])
        .expect("the origin")
        .name;
    let upright = context.edge(1, 4);
    let view = context.edit(vec![
        SketchOp::AddPoint {
            position: [1.0, -39.0, 0.0],
        },
        SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: name(origin),
                end: SketchRef::Pierce {
                    curve: upright,
                    near: PierceNear::Point { name: origin },
                },
            },
            construction: false,
        },
    ]);
    assert!(
        view.derivations
            .iter()
            .any(|d| d.kind == DerivationKindSpec::Intersection && d.link.is_some())
    );
}

fn snap_points_around(context: &mut Context, around: Vec<Vec<NameId>>) -> Vec<SnapPointView> {
    match context.ui.send(RequestBody::SnapPoints { anchor: None, around }) {
        ReplyBody::SnapPoints { points, .. } => points,
        other => panic!("no points: {other:?}"),
    }
}

#[test]
fn the_pointer_snaps_to_the_edges_of_the_components_it_asks_for() {
    let mut context = Context::new(false);
    let edge = context.edge(3, 5);
    let around = vec![context.other.clone()];
    let is_middle = |p: &SnapPointView| matches!(p.kind, SnapKindView::Midpoint { curve } if curve == edge);
    assert!(!snap_points_around(&mut context, Vec::new()).iter().any(is_middle));
    let with = snap_points_around(&mut context, around);
    let middle = with.iter().find(|p| is_middle(p)).expect("the middle of the edge");
    assert_eq!(middle.position, [10.0, -30.0, 0.0]);
    assert_eq!(middle.seen, [10.0, -30.0, 10.0], "where the edge is drawn");
    // The edited component itself is none around it.
    let edited = context.edited.clone();
    let refused = context.ui.refused(RequestBody::SketchSurroundings { path: edited });
    assert_eq!(code(refused), "InContext.Itself");
}

#[test]
fn a_link_follows_when_it_is_told_and_goes_through_undo_redo_and_the_file() {
    let mut context = Context::new(false);
    let edge = context.edge(3, 5);
    context.edit(vec![SketchOp::Derive {
        kind: DerivationKindSpec::Convert,
        sources: vec![edge],
        construction: true,
    }]);
    // Undo and redo in the sketch.
    let (undone, _) = sketch(context.ui.send(RequestBody::UndoSketch));
    assert!(undone.derivations.is_empty());
    let (redone, _) = sketch(context.ui.send(RequestBody::RedoSketch));
    assert!(redone.derivations[0].link.is_some());
    context.finish();
    // Undo and redo of the edit of the part take the link along.
    let undone = assembly_of(context.ui.send(RequestBody::Undo { quality: None }));
    assert!(undone.problems.is_empty());
    assert!(context.open().derivations.is_empty());
    context.ui.send(RequestBody::CancelSketch);
    context.ui.send(RequestBody::Redo { quality: None });
    let view = context.open();
    assert_eq!(taken_places(&view), [[0, -30, 0], [20, -30, 0]]);
    assert!(from(&view, edge).link.is_some());
    context.ui.send(RequestBody::CancelSketch);
    context.exit();
    // Moved, the sketch keeps what it has until it is told; an operation takes the edge where it lies now.
    context.turn_other([50.0, 0.0, 0.0]);
    let edited = context.edited.clone();
    let stale = context.reopen(edited.clone());
    assert_eq!(taken_places(&stale), [[0, -30, 0], [20, -30, 0]]);
    assert!(from(&stale, edge).link.is_some() && !from(&stale, edge).held);
    let origin = stale
        .points
        .iter()
        .find(|p| p.position == [0.0; 3])
        .expect("the origin")
        .name;
    let moved = context.edit(vec![SketchOp::AddConstraint {
        constraint: ConstraintSpec::PointLineDistance {
            point: name(origin),
            line: name(edge),
            value: 40.0,
        },
    }]);
    // The block turned by a quarter: its side y = 10 lies at x = 50 − 10 = 40, from y = −40 to −20.
    assert_eq!(
        taken_places(&moved),
        [[0, -30, 0], [20, -30, 0], [40, -40, 0], [40, -20, 0]]
    );
    context.ui.send(RequestBody::CancelSketch);
    context.exit();
    let updated = context.update();
    assert!(updated.problems.is_empty(), "{:?}", updated.problems);
    let view = context.reopen(edited.clone());
    assert_eq!(taken_places(&view), [[40, -40, 0], [40, -20, 0]]);
    context.ui.send(RequestBody::CancelSketch);
    context.exit();

    // Saved and opened again, the link is there and follows.
    let ReplyBody::AssemblyFile { content, .. } = request(&mut context.ui, AssemblyRequest::SaveAssembly) else {
        panic!("a file")
    };
    let open = AssemblyRequest::OpenAssembly { content, quality: None };
    let opened = assembly_of(request(&mut context.ui, open));
    assert!(opened.problems.is_empty());
    let view = context.reopen(edited.clone());
    assert_eq!(taken_places(&view), [[40, -40, 0], [40, -20, 0]]);
    assert!(from(&view, edge).link.is_some());
    context.ui.send(RequestBody::CancelSketch);
    context.exit();
    context.move_other(ComponentMotion::Translate {
        shift: [10.0, 0.0, 0.0],
    });
    context.update();
    let view = context.reopen(edited);
    assert_eq!(taken_places(&view), [[50, -40, 0], [50, -20, 0]]);
}

#[test]
fn a_link_is_broken_for_good_and_one_from_another_occurrence_only_from_there() {
    let mut context = Context::new(false);
    let edge = context.edge(3, 5);
    let view = context.edit(vec![SketchOp::Derive {
        kind: DerivationKindSpec::Convert,
        sources: vec![edge],
        construction: true,
    }]);
    let derivation = name(view.derivations[0].name);
    context.finish();
    context.exit();
    // A third component of the same part: from there the link is seen, and told where it is from.
    let insert = AssemblyRequest::InsertComponent {
        source: ComponentSource::Existing {
            definition: context.definition,
        },
        at: [90.0, 0.0, 0.0],
        quality: None,
    };
    let view = assembly_of(request(&mut context.ui, insert));
    let third = view.occurrences[2].path.clone();
    let view = context.reopen(third);
    let link = view.derivations[0].link.clone().expect("seen");
    assert!(view.derivations[0].held);
    assert_eq!(
        (link.component, link.from),
        (context.other.clone(), Some(context.edited.clone()))
    );
    let hold = RequestBody::EditSketch {
        ops: vec![SketchOp::HoldDerivation { derivation }],
    };
    let refused = context.ui.refused(hold.clone());
    assert_eq!(code(refused), "InContext.Elsewhere");
    // Closed from there untouched, the part stays as it is, with the link; no step of the history is made.
    let closed = context.ui.send(RequestBody::FinishSketch { quality: None });
    assert!(
        matches!(closed, ReplyBody::SketchClosed { part: None, .. }),
        "{closed:?}"
    );
    // Changed and finished from there, the link stays as well.
    context.open();
    context.edit(vec![SketchOp::AddPoint {
        position: [50.0, 50.0, 0.0],
    }]);
    context.finish();
    context.exit();
    let edited = context.edited.clone();
    assert!(context.reopen(edited.clone()).derivations[0].link.is_some());
    let (broken, _) = sketch(context.ui.send(hold.clone()));
    assert!(broken.derivations[0].held && broken.derivations[0].link.is_none());
    assert_eq!(
        taken_places(&broken),
        [[0, -30, 0], [20, -30, 0]],
        "it stays where it is"
    );
    let refused = context.ui.refused(hold);
    assert_eq!(code(refused), "Sketch.Held");
    context.finish();
    context.exit();
    context.turn_other([50.0, 0.0, 0.0]);
    let updated = context.update();
    assert!(updated.problems.is_empty());
    assert_eq!(taken_places(&context.reopen(edited)), [[0, -30, 0], [20, -30, 0]]);
}

#[test]
fn what_is_lost_is_told_by_name_until_it_is_found_again() {
    let mut context = Context::new(false);
    let edge = context.edge(3, 5);
    let view = context.edit(vec![SketchOp::Derive {
        kind: DerivationKindSpec::Convert,
        sources: vec![edge],
        construction: true,
    }]);
    let derivation = view.derivations[0].name;
    context.finish();
    context.exit();
    let suppress = |suppressed: bool, component: NameId| AssemblyRequest::SetComponent {
        component,
        fixed: None,
        suppressed: Some(suppressed),
        hidden: None,
        look: None,
        quality: None,
    };
    let other = context.other[0];
    let view = assembly_of(request(&mut context.ui, suppress(true, other)));
    let lost = |view: &AssemblyView| {
        let told = view.problems.iter().map(|p| (p.code.clone(), p.objects[0]));
        told.collect::<Vec<_>>()
    };
    let expected = ("InContext.Lost.Reference.Suppressed".to_string(), derivation);
    assert_eq!(lost(&view), std::slice::from_ref(&expected));
    let updated = context.update();
    assert_eq!(lost(&updated), std::slice::from_ref(&expected), "told once");
    let edited = context.edited.clone();
    let view = context.reopen(edited);
    assert_eq!(taken_places(&view), [[0, -30, 0], [20, -30, 0]], "and it stays");
    context.ui.send(RequestBody::CancelSketch);
    context.exit();
    let view = assembly_of(request(&mut context.ui, suppress(false, other)));
    assert!(view.problems.is_empty());
}

#[test]
fn a_sketch_in_space_takes_the_middle_of_an_edge_of_another_component_where_it_is_offered() {
    let mut context = Context::new(true);
    let edge = context.edge(3, 5);
    let around = vec![context.other.clone()];
    let is_middle = |p: &SnapPointView| matches!(p.kind, SnapKindView::Midpoint { curve } if curve == edge);
    assert!(!snap_points_around(&mut context, Vec::new()).iter().any(is_middle));
    let with = snap_points_around(&mut context, around);
    let middle = with.into_iter().find(is_middle).expect("the middle of the edge");
    assert_eq!(middle.position, [10.0, -30.0, 10.0]);
    assert_eq!(middle.seen, middle.position);
    // The point put there with the relation that names the edge stays there, and goes along with the component.
    let view = context.edit(vec![
        SketchOp::AddPoint {
            position: middle.position,
        },
        SketchOp::AddConstraint {
            constraint: ConstraintSpec::Midpoint {
                point: created(0),
                curve: name(edge),
            },
        },
    ]);
    let put = |view: &SketchView| {
        let mut related = view.constraints.iter().filter_map(|c| match c.constraint {
            ConstraintSpec::Midpoint { point, .. } => Some(point),
            _ => None,
        });
        let point = related.next().expect("the relation");
        let point = view.points.iter().find(|p| p.name == point).expect("its point");
        point.position.map(|c| c.round() as i64)
    };
    assert_eq!(put(&view), [10, -30, 10]);
    context.finish();
    context.exit();
    context.turn_other([50.0, 0.0, 5.0]);
    assert!(context.update().problems.is_empty());
    let edited = context.edited.clone();
    // A quarter turn: (x, y, z) goes to (50 − y, x − 40, z + 5).
    assert_eq!(put(&context.reopen(edited)), [40, -30, 15]);
}

#[test]
fn an_arc_in_space_starts_at_a_corner_of_another_component_and_goes_along_with_it() {
    let mut context = Context::new(true);
    let corner = context.corner([1, 2, 6]);
    let view = context.edit(vec![
        SketchOp::AddPoint {
            position: [30.0, -30.0, 25.0],
        },
        SketchOp::AddShape {
            shape: ShapeSpec::ArcThrough {
                start: name(corner),
                end: created(0),
                through: [40.0, -40.0, 10.0],
            },
            construction: false,
        },
    ]);
    // The start and the end of the arc, whose points all lie at one distance from its centre.
    let ends = |view: &SketchView| {
        let at = |point: NameId| {
            view.points
                .iter()
                .find(|p| p.name == point)
                .expect("its point")
                .position
        };
        let arc = view.entities.iter().find_map(|e| match e.geometry {
            EntitySpec::Arc {
                center,
                start,
                mid,
                end,
            } => Some([center, start, mid, end].map(at).map(Vec3::from)),
            _ => None,
        });
        let [center, start, mid, end] = arc.expect("the arc");
        let radius = start.dist(center);
        assert!((mid.dist(center) - radius).abs() < 1e-6 && (end.dist(center) - radius).abs() < 1e-6);
        assert!(radius > 1.0, "{radius}");
        [start, end]
    };
    let [start, end] = ends(&view);
    assert!(start.dist(Vec3::new(20.0, -40.0, 0.0)) < 1e-6, "{start:?}");
    assert!(end.dist(Vec3::new(30.0, -30.0, 25.0)) < 1e-6, "{end:?}");
    context.finish();
    context.exit();
    context.turn_other([50.0, 0.0, 5.0]);
    assert!(context.update().problems.is_empty());
    let edited = context.edited.clone();
    // A quarter turn: (x, y, z) goes to (50 − y, x − 40, z + 5). The end is free.
    let [start, _] = ends(&context.reopen(edited));
    assert!(start.dist(Vec3::new(50.0, -20.0, 5.0)) < 1e-6, "{start:?}");
}

#[test]
fn a_sketch_in_space_takes_the_objects_of_another_component_as_they_lie() {
    let mut context = Context::new(true);
    let (edge, corner) = (context.edge(3, 5), context.corner([1, 2, 6]));
    let view = context.edit(vec![
        SketchOp::AddPoint {
            position: [30.0, -30.0, 25.0],
        },
        SketchOp::AddEntity {
            geometry: EntitySpec::Line {
                start: name(corner),
                end: created(0),
            },
            construction: false,
        },
        SketchOp::AddConstraint {
            constraint: ConstraintSpec::Parallel {
                line_a: created(1),
                line_b: name(edge),
            },
        },
        SketchOp::AddConstraint {
            constraint: ConstraintSpec::PointOnPlane {
                point: created(0),
                plane: name(context.known("Extrude 1 · Side(Sketch 1 / Line 1)")),
            },
        },
    ]);
    assert_eq!(taken_places(&view), [[0, -30, 10], [20, -40, 0], [20, -30, 10]]);
    context.finish();
    context.exit();
    context.turn_other([50.0, 0.0, 5.0]);
    let updated = context.update();
    assert!(updated.problems.is_empty(), "{:?}", updated.problems);
    let edited = context.edited.clone();
    let view = context.reopen(edited);
    // A quarter turn: (x, y, z) goes to (50 − y, x − 40, z + 5).
    assert_eq!(taken_places(&view), [[40, -40, 15], [40, -20, 15], [50, -20, 5]]);
}

#[test]
fn what_cannot_be_taken_is_refused_with_a_reason_and_changes_nothing() {
    let mut context = Context::new(false);
    let edge = context.edge(3, 5);
    let before = context.edit(vec![SketchOp::AddPoint {
        position: [1.0, 2.0, 0.0],
    }]);
    let own = {
        let mut step = context.ui.nodes.iter().map(|n| n.id);
        let is_own = |id: &NameId| {
            let text = context.ui.text(*id);
            text.starts_with("Edge(") && text.contains("End(") && text.contains("Line 1)")
        };
        step.find(is_own).expect("an edge of the part")
    };
    let derive = |kind, sources| RequestBody::EditSketch {
        ops: vec![SketchOp::Derive {
            kind,
            sources,
            construction: false,
        }],
    };
    let refused = context.ui.refused(derive(DerivationKindSpec::Convert, vec![edge, own]));
    assert_eq!(code(refused), "InContext.Mixed");
    let refused = context.ui.refused(derive(DerivationKindSpec::Silhouette, vec![edge]));
    assert_eq!(code(refused), "Reference.WrongKind");
    let view = context.edit(Vec::new());
    assert_eq!((view.points.len(), view.derivations.len()), (before.points.len(), 0));
    // In a part on its own there are no components around.
    let mut ui = Ui::new();
    sketch_beside_a_block(&mut ui);
    let refused = ui.refused(RequestBody::SketchSurroundings { path: vec![NameId(1)] });
    assert!(matches!(
        refused,
        RequestError::WrongState { .. } | RequestError::BadRequest { .. }
    ));
    // The plane of another component's face and a sketch on it, as before.
    context.ui.send(RequestBody::CancelSketch);
    let source = OccurrenceReferenceView {
        path: context.other.clone(),
        reference: Some(context.objects[0].object),
    };
    request(
        &mut context.ui,
        AssemblyRequest::AddInContextPlane { source, quality: None },
    );
}
