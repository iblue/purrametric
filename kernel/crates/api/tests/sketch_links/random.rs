//! Sequences of edits and changes of the model drawn at random: a sketch is drawn, linked to the model, cut, mirrored
//! and repeated while the block before it changes its sizes, is cut, joined and rounded, and its features are
//! suppressed, deleted and moved. Dimensions follow a variable of the part, which changes as the block does. After
//! every act the sketch is measured ([`sound`]).
//!
//! The sketch lies in one of the planes of the block, on Faces that are not planar: the mantle of a column or of a cone,
//! or the walls around a corner, or it is a 3D sketch around the block ([`Field`]).
//!
//! An act is a number: the seed of the hand that chooses what is done from what the part has at that moment. So every
//! part of a sequence is a sequence as well, and one that fails is shortened to the acts it needs.

use std::collections::{BTreeMap, BTreeSet};
use std::panic::{AssertUnwindSafe, catch_unwind};

use pm_api::errors::Refusal;
use pm_api::file::write_part;
use pm_expression::{NumberKind, Variable, VariableTable};
use pm_features::prelude::*;
use pm_features::{
    EndCondition, Feature, FeatureError, FeatureFailure, FilletFeature, FilletSet, Located, ReferenceError,
    SketchEntry, State, ToolOperation, VariableRefusal,
};
use pm_geometry::{CurveEval, Surface};
use pm_naming::{EntityKind, Name, NameBody, Reference, Token};
use pm_numerics::{SplitMix64, Vec2, Vec3};
use pm_protocol::NameId;
use pm_protocol::sketch::{
    ConstraintSpec as C, DerivationKindSpec, EntitySpec, ShapeSpec, SketchChamferSpec, SketchOp, SketchRef as R,
    SplineEndsSpec, SplitPlaceSpec,
};
use pm_protocol::sketch_pattern::{
    SketchAngularStepSpec, SketchCurveSpacing, SketchDirectionSpec, SketchLinearStepSpec, SketchPatternExpressions,
    SketchPatternSpec, SketchSpacing, SketchTurnSpec,
};
use pm_sketch::{
    Constraint, DerivationKind, Entity, EntityGeometry, EntityId, GeometricConstraint, PatternAxis, PatternId,
    PatternLayout, Sketch, SketchContent, SketchError, SketchPoint, SketchPointId, Spacing,
};
use pm_topology::FaceId;

use crate::bench::{Bench, FOUND, TOP, bugs_written, circle, created, derive, line, rectangle, said};
use crate::is_same_within;
use crate::on_faces::{cone, slotted_column, three_walls};
use crate::relations::{has_collapsed, off, osculate};
use crate::scene::{Model, SPACE, Scene, block};
use crate::shape::{Image, Shape};
use crate::space::pt;

/// How far a point may move when its sketch is solved again from where it lies, in mm. Where relations just meet, as a
/// circle and a line it touches, the residual grows with the square of the distance from the solution: the linear
/// resolution times a lever of the sketches, 1e-6 · 50, is reached at the root of it, 7e-3.
const RESTS: f64 = 1e-2;

/// How much the fullness of a conic that nothing asks for another one may differ after an act: the linear resolution
/// on a triangle a hundredth of a millimetre high.
const FULLNESS_KEPT: f64 = 1e-3;

/// How far the sketches are drawn from the origin, in mm: over the block and past its sides.
const PAPER: f64 = 50.0;

/// How far the sketches on Faces are drawn from the origin, in mm: over the walls and the mantles and past their edges.
const PAPER_ON_FACES: f64 = 20.0;

/// How many steps of the grid the paper has.
const GRID: f64 = 10.0;

/// How many instances of a pattern the variable `n` gives where `v` is 1: from 2 to 6 for the values `v` takes.
const INSTANCES_PER_FACTOR: f64 = 4.0;

/// The number of the numbers of a block that are its sizes: its width, its depth and its height. The last one turns a
/// plane.
const SIZES: usize = 3;

/// In how many steps a change of the sizes is done again to see where it leads slowly.
const SLOWLY: u32 = 16;

/// What an act did.
struct Done {
    /// What it was, for the report.
    what: String,
    /// The part after it regenerated or not; none where the act was refused and nothing changed.
    regenerated: Option<Result<(), FeatureFailure>>,
    /// How it is taken back in the part as it is then.
    back: Back,
    /// Whether the sketch was edited, which regenerated before.
    is_edit: bool,
}

/// How a change of the model is taken back.
enum Back {
    /// It is not: an edit of the sketch.
    None,
    /// The sizes of the part before it.
    Sizes(Vec<f64>),
    /// The value of the variable before it.
    Factor(f64),
    /// The features inserted at a position are deleted.
    Remove(usize, usize),
    /// The feature is suppressed or not.
    Suppress(usize, bool),
    /// The feature is moved from a position to another.
    Move(usize, usize),
}

/// What the sketches of the sequences lie in.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Field {
    /// The planes of the block.
    Planes,
    /// Faces laid flat.
    Faces,
    /// Space: a 3D sketch, in which everything is drawn at any height, with what only such a sketch has.
    Space,
}

impl Field {
    /// The parts the sequences start from, each with its places.
    fn scenes(self) -> Vec<Scene> {
        match self {
            Field::Planes => vec![block()],
            Field::Faces => vec![three_walls(), slotted_column::<0>(), slotted_column::<1>(), cone()],
            Field::Space => vec![Scene {
                places: vec![SPACE],
                ..block()
            }],
        }
    }

    /// How far a sketch is drawn from its origin, in mm.
    fn paper(self) -> f64 {
        match self {
            Field::Planes | Field::Space => PAPER,
            Field::Faces => PAPER_ON_FACES,
        }
    }

    /// The field the variable `SKETCH_FIELD` names, `planes`, `faces` or `space`; the planes without it.
    fn wanted() -> Field {
        match std::env::var("SKETCH_FIELD").as_deref() {
            Ok("faces") => Field::Faces,
            Ok("space") => Field::Space,
            Ok("planes") | Err(_) => Field::Planes,
            Ok(other) => panic!("SKETCH_FIELD is planes, faces or space, not {other}"),
        }
    }
}

/// The part of a sequence.
#[derive(Clone)]
struct Play {
    model: Model,
    /// The sketch the acts are done in.
    sketch: Name,
    /// The numbers of the scene that are sizes of the part.
    sizes: Vec<f64>,
    /// The value of the variable `v` of the part, which dimensions follow by expressions. The numbers of instances of
    /// patterns follow `n`, which follows from it ([`table`]).
    factor: f64,
}

/// The table of the variable `v` and of `n`, a whole number that grows with it.
fn table(factor: f64) -> VariableTable {
    let row = |name: &str, expression: String| Variable {
        name: name.to_string(),
        expression,
    };
    VariableTable::new(vec![
        row("v", factor.to_string()),
        row("n", (factor * INSTANCES_PER_FACTOR).floor().to_string()),
    ])
}

impl Play {
    /// A part of the field with an empty sketch in one of the places of its scene.
    fn new(field: Field, start: u64) -> Play {
        let scenes = field.scenes();
        let mut places = scenes.iter().flat_map(|s| s.places.iter().map(move |place| (s, place)));
        let count = places.clone().count() as u64;
        let (scene, place) = places.nth((start % count) as usize).expect("one of them");
        let mut model = (scene.build)(scene.start);
        let ground = (place.lay)(&mut model, scene.start);
        let sketch = model.bench.sketch_at(ground);
        // Only the sizes change, not the plane that turns with the last number of the scene.
        model.turning = None;
        let sizes = match field {
            Field::Planes | Field::Space => &scene.start[..SIZES],
            Field::Faces => scene.start,
        };
        let factor = 1.0;
        let named = model.bench.part.set_variables(table(factor), &[]);
        named.expect("a table of two numbers");
        Play {
            model,
            sketch,
            sizes: sizes.to_vec(),
            factor,
        }
    }

    fn bench(&mut self) -> &mut Bench {
        &mut self.model.bench
    }

    /// The sketch as the part has it, if it regenerates.
    fn solved(&self) -> Option<&Sketch> {
        Some(&self.entry()?.sketch)
    }

    /// The sketch with where it lies, if it regenerates.
    fn entry(&self) -> Option<&SketchEntry> {
        let bench = &self.model.bench;
        let state = bench.part.state_after(bench.at(&self.sketch))?;
        state.sketch(&self.sketch)
    }

    /// Whether something of the sketch has no size as its feature keeps it, which a file does not open with.
    fn has_collapsed_stored(&self) -> bool {
        let bench = &self.model.bench;
        let feature = &bench.part.features()[bench.at(&self.sketch)];
        feature.edited_sketch().is_some_and(has_collapsed)
    }

    /// Whether the sketch as its feature keeps it has no regions because two of its conics touch to second order.
    fn has_osculating(&self, error: &FeatureError) -> bool {
        let FeatureError::Sketch(SketchError::IntersectionFailed { a, b }) = error else {
            return false;
        };
        let bench = &self.model.bench;
        let Some(s) = bench.part.features()[bench.at(&self.sketch)].edited_sketch() else {
            return false;
        };
        let conic = |name: &Name| match s.object(name) {
            Ok(pm_sketch::SketchObject::Entity(id)) => Some(id),
            _ => None,
        };
        conic(a).zip(conic(b)).is_some_and(|(a, b)| osculate(s, a, b))
    }

    /// The state before the sketch, if the features before it regenerate.
    fn input(&self) -> Option<&State> {
        let bench = &self.model.bench;
        bench.part.state_before(bench.at(&self.sketch))
    }

    /// Gives the part other sizes.
    fn resize(&mut self, sizes: Vec<f64>) -> Result<(), FeatureFailure> {
        self.sizes = sizes;
        self.model.set(&self.sizes)
    }

    /// The Faces the sketch lies on; none in a plane and in space.
    fn faces(&self) -> Vec<FaceId> {
        let (Some(entry), Some(input)) = (self.entry(), self.input()) else {
            return Vec::new();
        };
        let named = entry.faces().into_iter().flat_map(|placement| placement.faces());
        let hits = named.flat_map(|face| input.candidates(&face.name, EntityKind::Face));
        hits.filter_map(|hit| match hit {
            Located::Face(face) => Some(face),
            _ => None,
        })
        .collect()
    }

    /// Gives the variable another value; none where a dimension that follows it does not take what it comes to, e.g. an
    /// angle beyond half a turn.
    fn vary(&mut self, factor: f64) -> Option<Result<(), FeatureFailure>> {
        match self.bench().part.set_variables(table(factor), &[]) {
            Ok(()) => {}
            Err(VariableRefusal::Feature { .. }) => return None,
            Err(e) => panic!("a table of two numbers is refused: {e:?}"),
        }
        self.factor = factor;
        Some(self.bench().update())
    }

    /// Takes a change of the model back.
    fn take_back(&mut self, back: &Back) -> Option<Result<(), FeatureFailure>> {
        match *back {
            Back::None => return None,
            Back::Sizes(ref sizes) => return Some(self.resize(sizes.clone())),
            Back::Factor(factor) => {
                let varied = self.vary(factor);
                return Some(varied.expect("the value it had is taken"));
            }
            Back::Remove(at, count) => (0..count).for_each(|_| self.bench().part.remove(at)),
            Back::Suppress(at, suppressed) => self.bench().part.suppress(at, suppressed),
            Back::Move(from, to) => {
                let moved = self.bench().part.move_feature(from, to);
                moved.expect("the order it had");
            }
        }
        Some(self.bench().update())
    }

    /// Inserts features behind the first `at` on the only body there; none where there is none or they do not
    /// regenerate.
    fn inserted(
        &mut self,
        at: usize,
        build: impl FnOnce(&mut Bench) -> Result<(), FeatureFailure>,
    ) -> Option<(Result<(), FeatureFailure>, Back)> {
        let before = self.model.bench.clone();
        let count = before.part.features().len();
        self.bench().part.set_rollback(at);
        let is_built = self.bench().update().is_ok()
            && self.bench().part.current().bodies().len() == 1
            && build(self.bench()).is_ok();
        if !is_built {
            self.model.bench = before;
            return None;
        }
        let now = self.model.bench.part.features().len();
        self.bench().part.set_rollback(now);
        Some((self.bench().update(), Back::Remove(at, now - count)))
    }
}

/// Chooses what an act does.
struct Hand {
    random: SplitMix64,
    /// What the sketch lies in.
    field: Field,
    /// The Faces the sketch lies on; none in a plane and in space.
    faces: Vec<FaceId>,
}

impl Hand {
    /// A number in 0..n.
    fn below(&mut self, n: usize) -> usize {
        self.random.below(n as u64) as usize
    }

    /// Yes once in `n`.
    fn once_in(&mut self, n: usize) -> bool {
        self.below(n) == 0
    }

    /// One of the list; none of an empty one.
    fn of<T: Clone>(&mut self, list: &[T]) -> Option<T> {
        (!list.is_empty()).then(|| list[self.below(list.len())].clone())
    }

    /// A place on the paper, two times of three on a grid, so that things lie on each other.
    fn place(&mut self) -> Vec2 {
        let paper = self.field.paper();
        let mut at = || self.random.between(-0.3 * paper, paper);
        let p = Vec2::new(at(), at());
        let step = paper / GRID;
        let snapped = |v: f64| (v / step).round() * step;
        if self.once_in(3) {
            p
        } else {
            Vec2::new(snapped(p.x), snapped(p.y))
        }
    }

    /// A place of the sketch: on the paper, in space at any height over it.
    fn position(&mut self) -> Vec3 {
        let p = self.place();
        match self.field {
            Field::Planes | Field::Faces => p.with_z(0.0),
            Field::Space => p.with_z(self.place().x),
        }
    }

    /// One of the entities of the sketch that are `kind`.
    fn entity(&mut self, s: &Sketch, kind: fn(&EntityGeometry<SketchPointId>) -> bool) -> Option<Name> {
        let all: Vec<Name> = s
            .own_entities()
            .filter(|(_, e)| kind(&e.geometry))
            .map(|(_, e)| e.name.clone())
            .collect();
        self.of(&all)
    }

    /// One of the points of the sketch.
    fn point(&mut self, s: &Sketch) -> Option<Name> {
        let all: Vec<Name> = s.points().map(|(_, p)| p.name.clone()).collect();
        self.of(&all)
    }

    /// One of the vertices, the edges or the planar faces of the model; for a sketch on Faces mostly one of these Faces
    /// or of their edges and vertices, as it takes no other.
    fn object(&mut self, input: &State, kind: EntityKind) -> Option<Name> {
        let world = input.world();
        if !self.faces.is_empty() && !self.once_in(12) {
            let (edges, vertices) = world.edges_and_vertices(&self.faces);
            let all: Vec<Name> = match kind {
                EntityKind::Vertex => vertices
                    .iter()
                    .filter_map(|&v| world.vertex(v).name().cloned())
                    .collect(),
                EntityKind::Edge => edges
                    .iter()
                    .filter_map(|&e| world.edges().get(e).name().cloned())
                    .collect(),
                _ => self.faces.iter().map(|&f| world.face(f).name().clone()).collect(),
            };
            return self.of(&all);
        }
        let all: Vec<Name> = match kind {
            EntityKind::Vertex => world.vertices().iter().filter_map(|(_, v)| v.name().cloned()).collect(),
            EntityKind::Edge => world.edges().iter().filter_map(|(_, e)| e.name().cloned()).collect(),
            _ => {
                let planar = |s: &Surface| matches!(s, Surface::Plane(_));
                let faces = world.faces().iter().filter(|(_, f)| planar(f.surface()));
                faces.map(|(_, f)| f.name().clone()).collect()
            }
        };
        self.of(&all)
    }

    /// A line of the sketch, or an edge of the model.
    fn straight(&mut self, s: &Sketch, input: &State) -> Option<Name> {
        let own = self.entity(s, |g| matches!(g, EntityGeometry::Line(_)));
        if self.once_in(3) {
            self.object(input, EntityKind::Edge)
        } else {
            own
        }
    }

    /// A point of the sketch, or a vertex of the model.
    fn spot(&mut self, s: &Sketch, input: &State) -> Option<Name> {
        if self.once_in(3) {
            self.object(input, EntityKind::Vertex)
        } else {
            self.point(s)
        }
    }

    /// A point to draw from: a new one, one of the sketch or a vertex of the model.
    fn end(&mut self, play: &mut Play, s: &Sketch, input: &State, ops: &mut Vec<SketchOp>) -> R {
        if self.once_in(2)
            && let Some(name) = self.spot(s, input)
        {
            return play.bench().n(&name);
        }
        ops.push(pt(self.position()));
        created(ops.len() as u32 - 1)
    }

    /// Lines one after the other, an arc or a spline of either kind, in space.
    fn draw_in_space(&mut self, play: &mut Play, s: &Sketch, input: &State) -> Vec<SketchOp> {
        let mut ops = Vec::new();
        let kind = self.below(5);
        let count = match kind {
            0 => 2,
            1 | 2 => 3 + self.below(3),
            _ => 2 + self.below(3),
        };
        let mut points: Vec<R> = (0..count).map(|_| self.end(play, s, input, &mut ops)).collect();
        points.dedup();
        let entity = |geometry| SketchOp::AddEntity {
            geometry,
            construction: false,
        };
        match (kind, &points[..]) {
            (0, &[start, end]) => ops.push(SketchOp::AddShape {
                shape: ShapeSpec::ArcThrough {
                    start,
                    end,
                    through: self.position().into(),
                },
                construction: false,
            }),
            (1, _) => ops.push(entity(EntitySpec::InterpolatingSpline {
                points,
                ends: SplineEndsSpec::Open { start: None, end: None },
                nodes: None,
            })),
            (2, _) => ops.push(entity(EntitySpec::ControlPointSpline {
                degree: points.len().saturating_sub(1).clamp(1, 3) as u32,
                points,
                closed: false,
                knots: None,
            })),
            _ => ops.extend(points.windows(2).map(|ends| line(ends[0], ends[1]))),
        }
        ops
    }

    /// Lines one after the other, a rectangle, an arc, a circle or a conic, at times as full as a dimension says; in
    /// space [`Hand::draw_in_space`].
    fn draw(&mut self, play: &mut Play, s: &Sketch, input: &State) -> Vec<SketchOp> {
        if self.field == Field::Space {
            return self.draw_in_space(play, s, input);
        }
        let mut ops = Vec::new();
        let first = self.end(play, s, input, &mut ops);
        match self.below(5) {
            0 => ops.push(circle(first, self.place())),
            1 => {
                let opposite = self.end(play, s, input, &mut ops);
                ops.push(SketchOp::AddShape {
                    shape: ShapeSpec::Rectangle { first, opposite },
                    construction: false,
                });
            }
            2 => {
                let end = self.end(play, s, input, &mut ops);
                let through = self.place();
                ops.push(SketchOp::AddShape {
                    shape: ShapeSpec::ArcThrough {
                        start: first,
                        end,
                        through: [through.x, through.y, 0.0],
                    },
                    construction: false,
                });
            }
            3 => {
                let end = self.end(play, s, input, &mut ops);
                let apex = self.end(play, s, input, &mut ops);
                let shoulder = self.place();
                let conic = created(ops.len() as u32);
                ops.push(SketchOp::AddShape {
                    shape: ShapeSpec::Conic {
                        start: first,
                        end,
                        apex,
                        shoulder: [shoulder.x, shoulder.y, 0.0],
                    },
                    construction: false,
                });
                if self.once_in(2) {
                    let value = self.random.between(0.2, 0.8);
                    ops.push(SketchOp::AddConstraint {
                        constraint: C::Rho { conic, value },
                    });
                }
            }
            _ => {
                let mut start = first;
                for _ in 0..1 + self.below(3) {
                    let end = self.end(play, s, input, &mut ops);
                    ops.push(line(start, end));
                    start = end;
                }
            }
        }
        ops
    }

    /// A conic that runs on smoothly into a line, an arc, a circle or another conic that has one of its ends as its own
    /// or on it: tangent, or, where the other one bends, in its curvature or in the change of that.
    fn touch(&mut self, play: &mut Play, s: &Sketch) -> Option<C<R>> {
        let name = self.entity(s, |g| matches!(g, EntityGeometry::Conic(_)))?;
        let (_, conic) = s.own_entities().find(|(_, e)| e.name == name)?;
        let (start, end) = conic.geometry.ends()?;
        let is_on = |id: EntityId| {
            s.constraints().any(|(_, c)| match c.constraint {
                Constraint::Geometric(GeometricConstraint::PointOnCurve { point, curve }) => {
                    curve == id && (point == start || point == end)
                }
                _ => false,
            })
        };
        let others: Vec<(Name, bool)> = s
            .entities()
            .filter(|(id, e)| match &e.geometry {
                EntityGeometry::Line(_)
                | EntityGeometry::Arc(_)
                | EntityGeometry::Circle(_)
                | EntityGeometry::Conic(_) => {
                    let ends = e.geometry.ends();
                    let shares = ends.is_some_and(|(a, b)| [a, b].iter().any(|p| *p == start || *p == end));
                    e.name != name && (shares || is_on(*id))
                }
                _ => false,
            })
            .map(|(_, e)| (e.name.clone(), is_line(&e.geometry)))
            .collect();
        let (other, is_straight) = self.of(&others)?;
        let (curve_a, curve_b) = (play.bench().n(&name), play.bench().n(&other));
        if is_straight || self.once_in(2) {
            return Some(C::Tangent { curve_a, curve_b });
        }
        Some(if self.once_in(2) {
            C::CurvatureContinuous { curve_a, curve_b }
        } else {
            C::G3 { curve_a, curve_b }
        })
    }

    /// Two curves of the sketch that share an end, held to run on in one another: tangent, in their curvature or in the
    /// change of that.
    fn run_on(&mut self, play: &mut Play, s: &Sketch) -> Option<C<R>> {
        let ends: Vec<(&Name, [SketchPointId; 2])> = s
            .own_entities()
            .filter_map(|(_, e)| e.geometry.ends().map(|(a, b)| (&e.name, [a, b])))
            .collect();
        let pairs: Vec<[&Name; 2]> = ends
            .iter()
            .enumerate()
            .flat_map(|(k, a)| ends[k + 1..].iter().map(move |b| (a, b)))
            .filter(|((_, a), (_, b))| a.iter().any(|p| b.contains(p)))
            .map(|((a, _), (b, _))| [*a, *b])
            .collect();
        let [curve_a, curve_b] = self.of(&pairs)?.map(|name| play.bench().n(name));
        Some(match self.below(4) {
            0 => C::CurvatureContinuous { curve_a, curve_b },
            1 => C::G3 { curve_a, curve_b },
            _ => C::Tangent { curve_a, curve_b },
        })
    }

    /// A relation that a sketch in space alone has, or one of two curves that share an end; none for a relation that
    /// every sketch has ([`Hand::relate`]).
    fn relate_in_space(&mut self, play: &mut Play, s: &Sketch, input: &State) -> Option<Option<C<R>>> {
        let which = self.below(10);
        let mut n = |name: Name| play.bench().n(&name);
        Some(match which {
            0 => self.straight(s, input).map(|line| C::DepthLine { line: n(line) }),
            1 => self
                .spot(s, input)
                .zip(self.point(s))
                .map(|(a, b)| C::DepthPoints { a: n(a), b: n(b) }),
            2 => {
                let on = self.point(s).zip(self.object(input, EntityKind::Face));
                on.map(|(point, plane)| C::PointOnPlane {
                    point: n(point),
                    plane: n(plane),
                })
            }
            3 => {
                let line = self.entity(s, |g| matches!(g, EntityGeometry::Line(_)));
                let on = line.zip(self.object(input, EntityKind::Face));
                on.map(|(line, plane)| C::LineOnPlane {
                    line: n(line),
                    plane: n(plane),
                })
            }
            4 | 5 => self.run_on(play, s),
            _ => return None,
        })
    }

    /// A relation of the sketch, at times to the model.
    fn relate(&mut self, play: &mut Play, s: &Sketch, input: &State) -> Option<SketchOp> {
        if self.field == Field::Space
            && let Some(constraint) = self.relate_in_space(play, s, input)
        {
            let constraint = constraint?;
            return Some(SketchOp::AddConstraint { constraint });
        }
        let round = |g: &EntityGeometry<SketchPointId>| matches!(g, EntityGeometry::Circle(_) | EntityGeometry::Arc(_));
        let any = |_: &EntityGeometry<SketchPointId>| true;
        let which = self.below(16);
        if which >= 14 {
            let constraint = self.touch(play, s)?;
            return Some(SketchOp::AddConstraint { constraint });
        }
        let mut n = |name: Name| play.bench().n(&name);
        let constraint = match which {
            0 => C::HorizontalLine {
                line: n(self.straight(s, input)?),
            },
            1 => C::VerticalLine {
                line: n(self.straight(s, input)?),
            },
            2 => {
                let across = match self.below(2) {
                    0 => self.straight(s, input)?,
                    _ => self.entity(s, round)?,
                };
                C::Perpendicular {
                    curve_a: n(self.straight(s, input)?),
                    curve_b: n(across),
                }
            }
            3 => C::Parallel {
                line_a: n(self.straight(s, input)?),
                line_b: n(self.straight(s, input)?),
            },
            4 => C::Collinear {
                line_a: n(self.straight(s, input)?),
                line_b: n(self.straight(s, input)?),
            },
            5 => C::EqualLength {
                line_a: n(self.straight(s, input)?),
                line_b: n(self.straight(s, input)?),
            },
            6 => C::EqualRadius {
                a: n(self.entity(s, round)?),
                b: n(self.entity(s, round)?),
            },
            7 | 8 => C::Tangent {
                curve_a: n(self.entity(s, round)?),
                curve_b: n(self.straight(s, input)?),
            },
            9 => C::Midpoint {
                point: n(self.spot(s, input)?),
                curve: n(self.straight(s, input)?),
            },
            10 => C::Symmetric {
                a: n(self.spot(s, input)?),
                b: n(self.point(s)?),
                line: n(self.straight(s, input)?),
            },
            11 => C::PointOnCurve {
                point: n(self.spot(s, input)?),
                curve: n(self.entity(s, any)?),
            },
            _ => C::PointOnCurve {
                point: n(self.point(s)?),
                curve: n(self.straight(s, input)?),
            },
        };
        Some(SketchOp::AddConstraint { constraint })
    }

    /// A dimension the kernel offers for two picks, at times of the model.
    fn dimension(&mut self, play: &mut Play, s: &Sketch, input: &State) -> Option<SketchOp> {
        let turns = play.model.bench.turns(&play.sketch);
        let mut pick = |play: &mut Play| -> Option<(NameId, i32)> {
            let name = match self.below(3) {
                0 => self.entity(s, |_| true)?,
                1 => self.straight(s, input)?,
                _ => self.spot(s, input)?,
            };
            // At times on another turn, where the Faces go around. A sketch without turns takes no number for it from
            // the hand.
            let turn = match turns.end() {
                0 => 0,
                _ if self.once_in(2) => 0,
                _ => self.of(&turns.clone().collect::<Vec<i32>>())?,
            };
            Some((play.bench().id(&name), turn))
        };
        let mut picks = vec![pick(play)?, pick(play)?];
        picks.dedup();
        let sketch = play.sketch.clone();
        let offered = match play.bench().candidates(&sketch, &picks) {
            Ok(offered) => offered,
            // An object of the model that lies beside the Faces of the sketch.
            Err(e) if matches!(*e, Refusal::Sketch(SketchError::NotOnFaces(_))) => return None,
            Err(e) => panic!("no candidates: {e:?}"),
        };
        let constraint = self.of(&offered)?;
        Some(SketchOp::AddConstraint { constraint })
    }

    /// Another value for one of the dimensions, or an expression it follows.
    fn value(&mut self, play: &mut Play, s: &Sketch) -> Option<SketchOp> {
        let all: Vec<(Name, f64)> = s
            .constraints()
            .filter_map(|(_, c)| Some((c.name.clone(), c.constraint.value()?)))
            .collect();
        let (name, value) = self.of(&all)?;
        let value = value * self.random.between(0.7, 1.4);
        let constraint = play.bench().n(&name);
        if self.once_in(3) {
            // An expression gives an angle in degrees, and a dimension holds it in radians.
            let is_angle = s
                .constraints()
                .any(|(_, c)| c.name == name && c.constraint.number_kind() == Some(NumberKind::Angle));
            let entered = if is_angle { value.to_degrees() } else { value };
            let expression = format!("v * {}", entered / play.factor);
            return Some(SketchOp::SetExpression { constraint, expression });
        }
        Some(SketchOp::SetValue { constraint, value })
    }

    /// The model taken into the sketch; into one in space as it is, as nothing else is taken there.
    fn take(&mut self, play: &mut Play, input: &State) -> Option<SketchOp> {
        let distance = self.random.between(-6.0, 6.0);
        let kinds = match self.field {
            Field::Planes | Field::Faces => 5,
            Field::Space => 3,
        };
        let (kind, of) = match self.below(kinds) {
            0 | 1 => (DerivationKindSpec::Convert, EntityKind::Edge),
            2 => (DerivationKindSpec::Convert, EntityKind::Face),
            3 => (DerivationKindSpec::Offset { distance }, EntityKind::Face),
            _ => (DerivationKindSpec::Intersection, EntityKind::Face),
        };
        let mut sources = Vec::new();
        for _ in 0..1 + self.below(2) {
            let name = self.object(input, of)?;
            sources.push(play.bench().id(&name));
        }
        sources.sort();
        sources.dedup();
        Some(derive(kind, &sources, self.once_in(3)))
    }

    /// A corner rounded, or one of two lines cut, at times by more than one of them has.
    fn corner(&mut self, play: &mut Play, s: &Sketch) -> Option<SketchOp> {
        let legs: Vec<[SketchPointId; 2]> = s.entities().flat_map(|(_, e)| e.geometry.leg_pairs()).collect();
        let is_leg = |e: &Entity| {
            let ends = e.geometry.ends().filter(|_| e.construction && is_line(&e.geometry));
            ends.is_some_and(|(a, b)| legs.contains(&[a, b]) || legs.contains(&[b, a]))
        };
        let at = |p: SketchPointId| -> Vec<EntityId> {
            let is_cut = |g: &EntityGeometry<SketchPointId>| {
                is_line(g) || matches!(g, EntityGeometry::Arc(_) | EntityGeometry::Conic(_))
            };
            let ends_here = |e: &Entity| e.geometry.ends().is_some_and(|(a, b)| a == p || b == p);
            s.entities()
                .filter(|(_, e)| is_cut(&e.geometry) && ends_here(e) && !is_leg(e))
                .map(|(id, _)| id)
                .collect()
        };
        let corners: Vec<(Name, Vec<EntityId>)> = s
            .points()
            .map(|(id, p)| (p.name.clone(), at(id)))
            .filter(|(_, curves)| curves.len() == 2)
            .collect();
        let (corner, curves) = self.of(&corners)?;
        let first = s.entity(curves[self.below(2)]);
        let (a, b) = first.geometry.ends().expect("a curve of a corner has two ends");
        let distance = self.random.between(0.05, 1.1) * s.point(a).position.dist(s.point(b).position);
        let corner = play.bench().n(&corner);
        let is_straight = curves.iter().all(|&id| is_line(&s.entity(id).geometry));
        let first = play.bench().n(&first.name);
        if !is_straight || self.once_in(2) {
            return Some(SketchOp::Fillet {
                corner,
                radius: distance / 2.0,
            });
        }
        let size = match self.below(3) {
            0 => SketchChamferSpec::Equal { distance },
            1 => SketchChamferSpec::Distances {
                first: distance,
                second: self.random.between(0.5, 1.5) * distance,
            },
            _ => SketchChamferSpec::DistanceAngle {
                distance,
                angle: self.random.between(0.1, 1.5),
            },
        };
        Some(SketchOp::Chamfer { corner, first, size })
    }

    /// Up to three entities, each once.
    fn entities(&mut self, play: &mut Play, s: &Sketch) -> Vec<R> {
        let mut all: Vec<Name> = (0..1 + self.below(3))
            .filter_map(|_| self.entity(s, |_| true))
            .collect();
        all.sort();
        all.dedup();
        all.iter().map(|name| play.bench().n(name)).collect()
    }

    /// A pattern, linear, about a point, in space about a line, or along a curve.
    fn pattern(&mut self, play: &mut Play, s: &Sketch, input: &State) -> Option<SketchOp> {
        let entities = self.entities(play, s);
        let spacing = if self.once_in(2) {
            SketchSpacing::Step
        } else {
            SketchSpacing::Whole
        };
        let count = 2 + self.below(3) as u32;
        let layout = if self.once_in(3) {
            let path = self.path(s, input)?;
            let path = play.bench().n(&path);
            self.along(path, count)
        } else if self.once_in(2) {
            let along = self.straight(s, input).filter(|_| self.once_in(2));
            let along = along.map(|name| play.bench().n(&name));
            let step = SketchLinearStepSpec::New {
                along,
                reverse: self.once_in(3),
                distance: self.random.between(0.06 * self.field.paper(), self.field.paper()),
            };
            SketchPatternSpec::Linear {
                first: SketchDirectionSpec { step, spacing, count },
                second: None,
            }
        } else {
            let step = SketchAngularStepSpec::New {
                reverse: self.once_in(3),
                angle: self.random.between(0.1, 3.0),
            };
            let turn = self.once_in(2).then_some(SketchTurnSpec { step, spacing });
            if self.field == Field::Space {
                let axis = self.straight(s, input)?;
                let axis = play.bench().n(&axis);
                SketchPatternSpec::CircularAboutLine { axis, count, turn }
            } else {
                let center = self.spot(s, input)?;
                let center = play.bench().n(&center);
                SketchPatternSpec::Circular { center, count, turn }
            }
        };
        Some(SketchOp::AddPattern {
            seeds: entities,
            layout,
            expressions: self.expressions(&layout),
            skipped: Vec::new(),
        })
    }

    /// A curve of the sketch or an edge of the model for a pattern to go along.
    fn path(&mut self, s: &Sketch, input: &State) -> Option<Name> {
        match self.once_in(3) {
            true => self.object(input, EntityKind::Edge),
            false => self.entity(s, |_| true),
        }
    }

    /// `count` instances along the curve `path`.
    fn along(&mut self, path: R, count: u32) -> SketchPatternSpec {
        let paper = self.field.paper();
        let distance = self.random.between(0.06 * paper, 0.5 * paper);
        SketchPatternSpec::AlongCurve {
            path,
            count,
            spacing: match self.once_in(2) {
                true => SketchCurveSpacing::Even,
                false => SketchCurveSpacing::Distance { distance },
            },
            reverse: self.once_in(3),
            turned: self.once_in(2),
        }
    }

    /// What the numbers of a pattern of the layout `layout` follow: the number of instances the variable `n` or
    /// nothing, a distance along a curve the variable `v` or nothing.
    fn expressions(&mut self, layout: &SketchPatternSpec) -> SketchPatternExpressions {
        let first = self.once_in(2).then(|| "=n".to_string());
        let distance = match layout {
            SketchPatternSpec::AlongCurve {
                spacing: SketchCurveSpacing::Distance { distance },
                ..
            } => self.once_in(2).then(|| format!("=v * {distance}")),
            _ => None,
        };
        SketchPatternExpressions {
            first,
            second: None,
            distance,
        }
    }

    /// Another number of instances for one of the patterns, or the variable it follows; for one along a curve also
    /// another way of spacing and turning the instances.
    fn recount(&mut self, play: &mut Play, s: &Sketch) -> Option<SketchOp> {
        let all: Vec<PatternId> = s.patterns().map(|(id, _)| id).collect();
        let pattern = s.pattern(self.of(&all)?);
        let spacing_of = |spacing| match spacing {
            Spacing::Step => SketchSpacing::Step,
            Spacing::Whole => SketchSpacing::Whole,
        };
        let count = 1 + self.below(5) as u32;
        let along = match pattern.layout {
            PatternLayout::Along(along) => {
                let path = play.bench().n(&s.entity(along.path).name);
                Some(self.along(path, count))
            }
            _ => None,
        };
        let mut n = |name: &Name| play.bench().n(name);
        let layout = match pattern.layout {
            PatternLayout::Along(_) => along.expect("made above"),
            PatternLayout::Linear { first, second: None } => SketchPatternSpec::Linear {
                first: SketchDirectionSpec {
                    step: SketchLinearStepSpec::Kept,
                    spacing: spacing_of(first.spacing),
                    count,
                },
                second: None,
            },
            PatternLayout::Circular { axis, turn, .. } => {
                let turn = turn.map(|turn| SketchTurnSpec {
                    step: SketchAngularStepSpec::Kept,
                    spacing: spacing_of(turn.spacing),
                });
                match axis {
                    PatternAxis::Center(center) => {
                        let center = n(&s.point(center).name);
                        SketchPatternSpec::Circular { center, count, turn }
                    }
                    PatternAxis::Line(line) => {
                        let axis = n(&s.entity(line).name);
                        SketchPatternSpec::CircularAboutLine { axis, count, turn }
                    }
                }
            }
            other => panic!("no pattern of a sequence has the layout {other:?}"),
        };
        Some(SketchOp::SetPattern {
            pattern: n(&pattern.name),
            seeds: pattern.seeds.iter().map(|&seed| n(&s.entity(seed).name)).collect(),
            layout,
            expressions: self.expressions(&layout),
            skipped: Vec::new(),
        })
    }

    /// Deletes something of the sketch.
    fn remove(&mut self, play: &mut Play, s: &Sketch) -> Option<SketchOp> {
        let content = s.content();
        let mut n = |name: Name| play.bench().n(&name);
        Some(match self.below(5) {
            0 | 1 => {
                let all: Vec<Name> = content.constraints.iter().map(|c| c.name.clone()).collect();
                SketchOp::RemoveConstraint {
                    constraint: n(self.of(&all)?),
                }
            }
            2 => SketchOp::RemoveEntity {
                entity: n(self.entity(s, |_| true)?),
            },
            3 => {
                let all: Vec<Name> = content.derivations.iter().map(|d| d.name.clone()).collect();
                SketchOp::RemoveDerivation {
                    derivation: n(self.of(&all)?),
                }
            }
            _ => {
                let all: Vec<Name> = content.patterns.iter().map(|p| p.name.clone()).collect();
                let pattern = n(self.of(&all)?);
                match self.once_in(2) {
                    true => SketchOp::RemovePattern { pattern },
                    false => SketchOp::DissolvePattern { pattern },
                }
            }
        })
    }

    /// Cuts an entity at a random place of it, or cuts something off it.
    fn cut(&mut self, play: &mut Play, s: &Sketch) -> Option<SketchOp> {
        let name = self.entity(s, |_| true)?;
        let Ok(pm_sketch::SketchObject::Entity(id)) = s.object(&name) else {
            return None;
        };
        let curve = s.entity_curve(id).ok()??;
        let pick = curve.curve.eval(self.random.between(curve.t0, curve.t1)).into();
        let entity = play.bench().n(&name);
        let geometry = &s.entity(id).geometry;
        let is_freeform = geometry.is_spline() || matches!(geometry, EntityGeometry::FixedCurve(_));
        if is_freeform && self.once_in(2) {
            return Some(match self.once_in(2) {
                true => SketchOp::ConvertSpline { entity },
                false => SketchOp::InsertSplinePoint { entity, position: pick },
            });
        }
        Some(match self.once_in(2) {
            true => SketchOp::Trim { entity, pick },
            false => SketchOp::Split {
                entity,
                at: SplitPlaceSpec::Nearest { position: pick },
            },
        })
    }

    /// The end of an entity extended to another one, or to an edge of the model.
    fn extend(&mut self, play: &mut Play, s: &Sketch, input: &State) -> Option<SketchOp> {
        let name = self.entity(s, |g| g.ends().is_some())?;
        let (_, entity) = s.own_entities().find(|(_, e)| e.name == name)?;
        let (start, end) = entity.geometry.ends()?;
        let end = s.point(if self.once_in(2) { start } else { end }).name.clone();
        let target = match self.once_in(2) {
            true => self.object(input, EntityKind::Edge)?,
            false => self.entity(s, |_| true)?,
        };
        Some(SketchOp::Extend {
            entity: play.bench().n(&name),
            end: play.bench().n(&end),
            target: play.bench().n(&target),
        })
    }

    /// An edit of the sketch; none if it has not what the edit needs.
    fn edit(&mut self, play: &mut Play, s: &Sketch, input: &State) -> Option<Vec<SketchOp>> {
        let op = match self.below(24) {
            0..4 => return Some(self.draw(play, s, input)),
            4..10 => self.relate(play, s, input)?,
            10..13 => self.dimension(play, s, input)?,
            13 | 14 => self.value(play, s)?,
            15..18 => self.take(play, input)?,
            18 => self.corner(play, s)?,
            // A 3D sketch has no mirror.
            19 if self.field == Field::Space => self.extend(play, s, input)?,
            19 => {
                let entities = self.entities(play, s);
                let line = match self.once_in(3) {
                    true => self.object(input, EntityKind::Edge)?,
                    false => self.entity(s, is_line)?,
                };
                let line = play.bench().n(&line);
                SketchOp::Mirror { entities, line }
            }
            20 if self.once_in(3) => self.recount(play, s)?,
            20 => self.pattern(play, s, input)?,
            21 => self.cut(play, s)?,
            _ => self.remove(play, s)?,
        };
        Some(vec![op])
    }

    /// Inserts features between the block and the sketch.
    fn insert(&mut self, play: &mut Play) -> Option<Done> {
        let sketch = play.model.bench.at(&play.sketch);
        let at = 1 + self.below(sketch);
        let (from, size) = (self.place(), self.place() * 0.4);
        let size = Vec2::new(size.x.abs() + 1.0, size.y.abs() + 1.0);
        let (kind, k) = (self.below(3), self.below(1000));
        let radius = self.random.between(0.5, 4.0);
        let (regenerated, back) = play.inserted(at, |bench| match kind {
            0 => block_on_top(bench, from, size, EndCondition::ThroughAll, ToolOperation::Remove),
            1 => block_on_top(bench, from, size, EndCondition::Blind(2.0 * radius), ToolOperation::Add),
            _ => {
                let state = bench.part.current();
                let edges: Vec<Name> = state
                    .world()
                    .edges()
                    .iter()
                    .filter_map(|(_, e)| e.name().cloned())
                    .collect();
                let edge = Reference::new(state, edges[k % edges.len()].clone()).expect("an edge");
                rounded(bench, edge, radius)
            }
        })?;
        let what = ["a cut", "a boss", "a rounding"][kind];
        Some(Done {
            what: format!("{what} at {at}: {from:?} {size:?} {radius} {k}"),
            regenerated: Some(regenerated),
            back,
            is_edit: false,
        })
    }

    /// Changes the model before the sketch; none where nothing can be done.
    fn change(&mut self, play: &mut Play) -> Option<Done> {
        let sketch = play.model.bench.at(&play.sketch);
        let is_driven = |s: &Sketch| {
            s.constraints().any(|(_, c)| c.expression.is_some())
                || s.patterns().any(|(_, p)| p.expressions.iter().next().is_some())
        };
        if play.solved().is_some_and(is_driven) && self.once_in(3) {
            let (factor, now) = (play.factor, self.random.between(0.6, 1.6));
            return Some(Done {
                what: format!("the variable has the value {now}"),
                regenerated: play.vary(now),
                back: Back::Factor(factor),
                is_edit: false,
            });
        }
        // Any feature but the two sketches.
        let count = play.model.bench.part.features().len();
        let others: Vec<usize> = (1..count).filter(|at| *at != sketch).collect();
        let at = self.of(&others)?;
        match self.below(9) {
            0..4 => {
                let (sizes, k) = (play.sizes.clone(), self.below(play.sizes.len()));
                let mut now = sizes.clone();
                now[k] *= match self.once_in(2) {
                    true => self.random.between(0.9, 1.1),
                    false => self.random.between(0.3, 2.5),
                };
                Some(Done {
                    what: format!("the part has the sizes {now:?}"),
                    regenerated: Some(play.resize(now)),
                    back: Back::Sizes(sizes),
                    is_edit: false,
                })
            }
            4 | 5 => self.insert(play),
            6 => {
                let is_suppressed = play.model.bench.part.features()[at].is_suppressed();
                play.bench().part.suppress(at, !is_suppressed);
                Some(Done {
                    what: format!("the feature {at} is suppressed: {}", !is_suppressed),
                    regenerated: Some(play.bench().update()),
                    back: Back::Suppress(at, is_suppressed),
                    is_edit: false,
                })
            }
            7 if at != play.model.bench.at(play.model.extrude.as_ref()?) => {
                play.bench().part.remove(at);
                Some(Done {
                    what: format!("the feature {at} is deleted"),
                    regenerated: Some(play.bench().update()),
                    back: Back::None,
                    is_edit: false,
                })
            }
            _ => {
                let to = 1 + self.below(count - 1);
                if play.bench().part.move_feature(at, to).is_err() {
                    return None;
                }
                Some(Done {
                    what: format!("the feature {at} is moved to {to}"),
                    regenerated: Some(play.bench().update()),
                    back: Back::Move(to, at),
                    is_edit: false,
                })
            }
        }
    }

    /// Any act; none where the part has not what it needs.
    fn act(&mut self, play: &mut Play) -> Option<Done> {
        let (Some(s), Some(input)) = (play.solved().cloned(), play.input().cloned()) else {
            return self.change(play);
        };
        if self.once_in(3) {
            return self.change(play);
        }
        let ops = self.edit(play, &s, &input)?;
        let named = named(play, &ops);
        let sketch = play.sketch.clone();
        let edited = play.bench().edit(&sketch, &ops);
        Some(match edited {
            Ok(_) => Done {
                what: named,
                regenerated: Some(play.bench().update()),
                back: Back::None,
                is_edit: true,
            },
            Err(refusal) => Done {
                what: format!("{named} is refused: {refusal:?}"),
                regenerated: None,
                back: Back::None,
                is_edit: true,
            },
        })
    }
}

fn is_line(geometry: &EntityGeometry<SketchPointId>) -> bool {
    matches!(geometry, EntityGeometry::Line(_))
}

/// The operations of an edit with the names they refer to, for the report.
fn named(play: &mut Play, ops: &[SketchOp]) -> String {
    let mut text = format!("{ops:?}");
    let mut names: Vec<Name> = Vec::new();
    if let (Some(s), Some(input)) = (play.solved(), play.input()) {
        names.extend(s.points().map(|(_, p)| p.name.clone()));
        names.extend(s.entities().map(|(_, e)| e.name.clone()));
        names.extend(s.constraints().map(|(_, c)| c.name.clone()));
        let world = input.world();
        names.extend(world.vertices().iter().filter_map(|(_, v)| v.name().cloned()));
        names.extend(world.edges().iter().filter_map(|(_, e)| e.name().cloned()));
        names.extend(world.faces().iter().map(|(_, f)| f.name().clone()));
    }
    for name in names {
        let id = play.bench().id(&name);
        text = text.replace(&format!("{id:?}"), &name.to_text());
    }
    text
}

/// A rectangle on the Top plane made into a solid that joins the body or is cut out of it.
fn block_on_top(
    bench: &mut Bench,
    corner: Vec2,
    size: Vec2,
    end: EndCondition,
    operation: fn(Vec<Reference>) -> ToolOperation,
) -> Result<(), FeatureFailure> {
    let sketch = bench.sketch_on(TOP);
    bench.edited(&sketch, &rectangle(corner, size));
    let body = bench.body();
    bench.extrude(&sketch, end, operation(vec![body]));
    bench.update()
}

/// Rounds an edge.
fn rounded(bench: &mut Bench, edge: Reference, radius: f64) -> Result<(), FeatureFailure> {
    let name = bench.part.new_feature_name(Token::Fillet);
    let set = FilletSet {
        targets: vec![edge],
        size: radius,
        controls: Vec::new(),
    };
    bench.insert(Feature::Fillet(FilletFeature::new(name, vec![set], false)));
    bench.update()
}

/// The curves, points and planes a source of a derivation is in space now.
fn shapes(input: &State, source: &Reference) -> Vec<Shape> {
    let hits = input.candidates(source.name(), source.kind());
    let mut shapes = Vec::new();
    for hit in hits {
        if let Ok(Some((curve, a, b))) = input.curve_of(hit) {
            shapes.push(Shape::Curve(curve, a, b));
        } else if let Ok(Some(p)) = input.point_of(hit) {
            shapes.push(Shape::Point(p));
        } else if let Located::Face(face) = hit {
            // A face seen from the side is a line in its plane, any other its outline.
            let world = input.world();
            if let Surface::Plane(plane) = world.faces().get(face).surface() {
                shapes.push(Shape::Plane(*plane.frame()));
            }
            let (edges, _) = world.edges_and_vertices(&[face]);
            let edges = edges.into_iter().map(|id| world.edges().get(id));
            shapes.extend(edges.map(|e| Shape::Curve(e.curve().clone(), e.t0(), e.t1())));
        }
    }
    shapes
}

/// How far what the sketch took from the model is from it, with the name of what is farthest: seen along the normal of
/// a plane, in space for a 3D sketch and on Faces.
fn from_model(entry: &SketchEntry, input: &State) -> Option<(f64, Name)> {
    let s = &entry.sketch;
    let is_planar = entry.plane().is_some();
    // Nowhere in space is as far from everything as can be.
    let in_space = |p: Vec3| entry.place().point_in_space(p).unwrap_or(Vec3::X * f64::INFINITY);
    let mut worst: Option<(f64, Name)> = None;
    for (id, derivation) in s.derivations() {
        if derivation.held || derivation.kind != DerivationKind::Convert {
            continue;
        }
        let images: Vec<Image> = derivation
            .sources
            .iter()
            .flat_map(|source| shapes(input, source))
            .map(|shape| Image {
                shape,
                frame: *s.frame(),
            })
            .collect();
        let to = |p: Vec3, image: &Image| match (&image.shape, is_planar) {
            (Shape::Point(_), true) => (image.point() - p.xy()).length(),
            (Shape::Point(q), false) => q.dist(in_space(p)),
            (Shape::Plane(_), _) => image.height(s.frame().global(p)).abs(),
            (_, true) => image.nearest(p.xy()).1,
            (_, false) => image.nearest_in_space(in_space(p)).1,
        };
        let apart = |p: Vec3| images.iter().map(|image| to(p, image)).fold(f64::INFINITY, f64::min);
        for (entity, e) in s.entities().filter(|(_, e)| e.derivations.contains(&id)) {
            let Ok(Some(curve)) = s.entity_curve(entity) else {
                continue;
            };
            let at = |share: f64| curve.curve.eval(curve.t0 + (curve.t1 - curve.t0) * share);
            // The whole of an edge in pieces starts on one of them and ends on another, and runs across the gaps.
            let is_whole = !images.iter().any(|image| match (&image.shape, is_planar) {
                // The pieces of one circle are all the way around it at no distance: only its own ends tell a piece.
                (Shape::Curve(..), false) => {
                    let ([a, b], [p, q]) = (image.ends(), [0.0, 1.0].map(|end| in_space(at(end))));
                    (a.dist(p) < FOUND && b.dist(q) < FOUND) || (a.dist(q) < FOUND && b.dist(p) < FOUND)
                }
                _ => [0.0, 1.0].iter().all(|&end| to(at(end), image) < FOUND),
            });
            let shares: &[f64] = if is_whole { &[0.0, 1.0] } else { &[0.0, 0.3, 0.5, 1.0] };
            for &share in shares {
                let away = apart(at(share));
                if worst.as_ref().is_none_or(|(most, _)| away > *most) {
                    worst = Some((away, e.name.clone()));
                }
            }
        }
    }
    worst
}

/// What does not hold in a solved sketch: the first relation that is off by its own measure.
fn holds(s: &Sketch) -> Result<(), String> {
    if has_collapsed(s) {
        return Ok(());
    }
    for (_, c) in s.constraints() {
        if let Some(off) = off(s, &c.constraint).filter(|off| *off > FOUND) {
            let relation = format!("{:?}", c.constraint);
            let kind: String = relation.chars().take_while(|c| *c != '{').skip(10).collect();
            return Err(format!("a relation is off: {kind}: {} by {off}", c.name.to_text()));
        }
    }
    match taken_twice(s) {
        Some(name) => Err(format!("taken twice: {}", name.to_text())),
        None => Ok(()),
    }
}

/// A curve that bounds regions and is another one once more: from the same object of the model, in the same role,
/// between the same points.
fn taken_twice(s: &Sketch) -> Option<Name> {
    let mut found = BTreeSet::new();
    let taken = s.entities().filter(|(_, e)| e.is_taken() && !e.construction);
    taken
        .filter_map(|(_, e)| match e.name.stem().body() {
            NameBody::Created { role, sources, .. } => {
                let mut ends: Vec<Name> = e
                    .geometry
                    .points()
                    .into_iter()
                    .map(|p| s.point(p).name.clone())
                    .collect();
                ends.sort();
                Some((e, (*role, sources.clone(), ends)))
            }
            _ => None,
        })
        .find_map(|(e, what)| (!found.insert(what)).then(|| e.name.clone()))
}

/// What is wrong with the part as it stands: a relation that does not hold, something that does not lie on what it was
/// taken from, or a file that gives another sketch.
fn sound(play: &Play, regenerated: &Result<(), FeatureFailure>) -> Result<(), String> {
    if let Err(e) = regenerated
        && matches!(e.error, FeatureError::Internal(_))
    {
        return Err(format!("a bug of the kernel: {:?}", e.error));
    }
    if let (Some(entry), Some(input)) = (play.entry(), play.input()) {
        holds(&entry.sketch)?;
        if let Some((away, name)) = from_model(entry, input).filter(|(away, _)| *away > FOUND) {
            return Err(format!("lies off the model: {} by {away}", name.to_text()));
        }
    }
    if play.solved().is_some_and(has_collapsed) || play.has_collapsed_stored() {
        return Ok(());
    }
    if regenerated.is_ok() {
        let mut opened = play.model.bench.clone();
        let edited = opened.edit(&play.sketch, &[]);
        edited.map_err(|e| format!("opened and closed it is refused: {e:?}"))?;
        let closed = opened.update();
        closed.map_err(|e| format!("opened and closed it fails: {}", said(&e.error)))?;
        let (is, was) = (
            opened.solved(&play.sketch),
            play.solved().expect("the part regenerates"),
        );
        if !is_same_within(&was.content(), &is.content(), RESTS) {
            return Err("opened and closed it lies elsewhere".to_string());
        }
    }
    let mut again = play.model.bench.reopened();
    match (again.update(), regenerated) {
        (Ok(()), Ok(())) => {
            let (is, was) = (again.solved(&play.sketch), play.solved().expect("the part regenerates"));
            // What is free to move is solved for from places that the file gives but for their last digit, and may
            // come to lie a little elsewhere where the relations hardly tell. What is taken from the model is not free.
            let is_free = was.analysis().degrees_of_freedom > 0;
            if !is_free && !is_same_within(&was.content(), &is.content(), FOUND) {
                return Err("reopened: it lies elsewhere".to_string());
            }
            if !is_same_within(&taken(was), &taken(is), FOUND) {
                return Err("reopened: what is taken from the model lies elsewhere".to_string());
            }
            holds(is).map_err(|e| format!("reopened: {e}"))
        }
        // What does not hold where a line has no length depends on where it is sought from.
        (Err(a), Err(b)) if a.feature == b.feature => Ok(()),
        (a, b) => {
            let told = |r: &Result<(), FeatureFailure>| r.as_ref().err().map(|e| said(&e.error));
            Err(format!("reopened: {:?} and not {:?}", told(&a), told(b)))
        }
    }
}

/// The content of a sketch with the points alone that it takes from the model.
fn taken(sketch: &Sketch) -> SketchContent {
    let names: BTreeSet<&Name> = sketch
        .points()
        .filter(|(_, p)| p.is_taken())
        .map(|(_, p)| &p.name)
        .collect();
    let mut content = sketch.content();
    content.points.retain(|p| names.contains(&p.name));
    content
}

/// Whether every point of the sketch `before` that both of what became of it still have, `is` and `other`, lies at the
/// same place in them. One may have two points where the other has one, where two vertices became one or a vertex took
/// the place of another.
fn lies_as(before: Option<&Sketch>, is: Option<&Sketch>, other: &Sketch) -> bool {
    let (Some(before), Some(is)) = (before, is) else {
        return false;
    };
    let places = |sketch: &Sketch| -> BTreeMap<SketchPointId, Vec3> {
        sketch.points().map(|(id, p)| (id, p.position)).collect()
    };
    let (is, other) = (places(is), places(other));
    before.points().all(|(id, _)| match (is.get(&id), other.get(&id)) {
        (Some(p), Some(q)) => p.dist(*q) < FOUND,
        _ => true,
    })
}

/// How full the conics are whose fullness nothing asks for, as the share of the way from the middle of the chord to the
/// apex: neither the shoulder nor an image of it is held, has a relation or belongs to anything else, e.g. as the
/// centre of a pattern, which goes where a relation of an instance asks for it, and no relation but a tangency, which
/// is one of a leg, names the conic or an image of it. An image of a conic is as full as its
/// original and is left to it. Under the conic and its shoulder: a conic that is cut back has another one, and is as
/// full as its part of the curve.
fn free_fullnesses(s: &Sketch) -> BTreeMap<(EntityId, SketchPointId), f64> {
    let first_point = |mut id: SketchPointId| {
        let image_of = |p: &SketchPoint| p.copy.map(|copy| copy.of).or(p.instance.map(|instance| instance.of));
        while let Some(of) = image_of(s.point(id)) {
            id = of;
        }
        id
    };
    let first_entity = |mut id: EntityId| {
        let image_of = |e: &Entity| e.copy.map(|copy| copy.of).or(e.instance.map(|instance| instance.of));
        while let Some(of) = image_of(s.entity(id)) {
            id = of;
        }
        id
    };
    let is_asked = |id: EntityId, shoulder: SketchPointId| {
        let is_shoulder = |&p: &SketchPointId| first_point(p) == shoulder;
        let is_centre = |layout: &PatternLayout<SketchPointId, EntityId>| match layout {
            PatternLayout::Circular {
                axis: PatternAxis::Center(center),
                ..
            } => is_shoulder(center),
            // The ends of an axis and of a curve are asked for with the entities.
            PatternLayout::Circular {
                axis: PatternAxis::Line(_),
                ..
            }
            | PatternLayout::Linear { .. }
            | PatternLayout::Along(_) => false,
        };
        s.is_held(shoulder)
            || s.patterns().any(|(_, pattern)| is_centre(&pattern.layout))
            || s.entities()
                .any(|(other, e)| first_entity(other) != id && e.geometry.points().iter().any(is_shoulder))
            || s.constraints().any(|(_, c)| {
                let is_tangency = matches!(c.constraint, Constraint::Geometric(GeometricConstraint::Tangent { .. }));
                let names_conic = c.constraint.entities().iter().any(|&e| first_entity(e) == id);
                c.constraint.points().iter().any(is_shoulder) || (names_conic && !is_tangency)
            })
    };
    let mut free = BTreeMap::new();
    for (id, entity) in s.entities() {
        if let EntityGeometry::Conic(c) = &entity.geometry
            && first_entity(id) == id
            && !is_asked(id, first_point(c.shoulder))
        {
            let [start, end, apex, shoulder] = [c.start, c.end, c.apex, c.shoulder].map(|p| s.point(p).position);
            let middle = (start + end) * 0.5;
            free.insert(
                (id, c.shoulder),
                (shoulder - middle).length() / (apex - middle).length(),
            );
        }
    }
    free
}

/// The first conic that nothing asks for another fullness before and after an act ([`free_fullnesses`]) and that has
/// another one after it all the same, by more than [`FULLNESS_KEPT`], in words; none without a sketch on either side.
fn fuller(before: Option<&Sketch>, is: Option<&Sketch>) -> Option<String> {
    let (before, is) = (before?, is?);
    let (was, now) = (free_fullnesses(before), free_fullnesses(is));
    was.iter().find_map(|(conic, was)| {
        let now = now.get(conic).filter(|now| (*now - was).abs() > FULLNESS_KEPT)?;
        Some(format!(
            "another fullness: {} from {was} to {now}",
            is.entity(conic.0).name.to_text()
        ))
    })
}

/// What is wrong with where a change of the model led from `before`: taken back, the part is not as it was, or done in
/// small steps, it leads elsewhere.
fn led(before: &Play, play: &Play, done: &Done, regenerated: &Result<(), FeatureFailure>) -> Result<(), String> {
    let content = |play: &Play| play.solved().map(Sketch::content);
    let is_as = |a: &Option<SketchContent>, b: &Option<SketchContent>| match (a, b) {
        (Some(a), Some(b)) => is_same_within(a, b, FOUND),
        (a, b) => a.is_none() == b.is_none(),
    };
    let mut again = play.clone();
    let taken_back = again.take_back(&done.back);
    if let Some(back) = &taken_back
        && content(before).is_some()
    {
        let freedom = |play: &Play| play.solved().map(|s| s.analysis().degrees_of_freedom);
        // What is free to move may stay where the change took it.
        let is_free = regenerated.is_ok() && freedom(before) != Some(0);
        if let Err(e) = back {
            if content(&again).is_none() {
                return Err(format!("taken back it fails: {}", said(&e.error)));
            }
        } else if !is_free && !is_as(&content(&again), &content(before)) {
            let of = if regenerated.is_ok() { "a change" } else { "a failure" };
            return Err(format!("taken back after {of}, it lies elsewhere"));
        }
    }
    if let Back::Sizes(from) = &done.back
        && content(before).is_some()
    {
        let mut slowly = before.clone();
        for step in 1..=SLOWLY {
            let share = f64::from(step) / f64::from(SLOWLY);
            let sizes = from.iter().zip(&play.sizes).map(|(a, b)| a + (b - a) * share).collect();
            if slowly.resize(sizes).is_err() {
                return Ok(());
            }
        }
        let Some(s) = slowly.solved() else { return Ok(()) };
        return match regenerated {
            // A change that is too large to tell which of several alike is left says so.
            Err(e)
                if matches!(
                    &e.error,
                    FeatureError::Reference(_, ReferenceError::Unclear(_) | ReferenceError::Lost)
                ) =>
            {
                Ok(())
            }
            Err(e) => Err(format!("fails at once and not in steps: {}", said(&e.error))),
            Ok(()) if s.analysis().degrees_of_freedom == 0 && !lies_as(before.solved(), play.solved(), s) => {
                Err("in steps it leads elsewhere".to_string())
            }
            Ok(()) => Ok(()),
        };
    }
    Ok(())
}

/// What a sequence came to.
struct Story {
    /// What was done, act by act.
    told: Vec<String>,
    /// The number of acts done and refused.
    done: usize,
    refused: usize,
    /// What went wrong at the last act.
    wrong: Option<String>,
    /// The part the last act left.
    left: Play,
}

/// Does the acts of a sequence one after the other until something is wrong.
fn played(field: Field, start: u64, acts: &[u64]) -> Story {
    let mut play = Play::new(field, start);
    let mut story = Story {
        told: Vec::new(),
        done: 0,
        refused: 0,
        wrong: None,
        left: play.clone(),
    };
    // What a user can undo to, with what the sketch was.
    let mut past: Vec<(Play, Option<SketchContent>)> = Vec::new();
    // Whether every feature regenerates.
    let mut is_whole = true;
    for &act in acts {
        let mut hand = Hand {
            random: SplitMix64::new(act),
            field,
            faces: play.faces(),
        };
        let before = play.clone();
        let was_whole = is_whole;
        let told = story.told.len();
        let bugs = bugs_written();
        let acted = catch_unwind(AssertUnwindSafe(|| -> Option<String> {
            let done = hand.act(&mut play)?;
            story.told.push(done.what.clone());
            let Some(regenerated) = &done.regenerated else {
                story.refused += 1;
                return None;
            };
            story.done += 1;
            is_whole = regenerated.is_ok();
            if let Err(e) = regenerated {
                story
                    .told
                    .push(format!("  {} fails: {:?}", e.feature_name.to_text(), e.error));
                // An edit that leaves nothing of a line is accepted, and its sketch says so; so is one after which two
                // conics touch so closely that the regions are not told.
                let is_told = matches!(e.error, FeatureError::Sketch(SketchError::Degenerate(_)))
                    || play.has_collapsed_stored()
                    || play.has_osculating(&e.error);
                if done.is_edit && was_whole && !is_told {
                    return Some(format!("an edit is accepted and fails: {}", said(&e.error)));
                }
            }
            sound(&play, regenerated)
                .and_then(|()| led(&before, &play, &done, regenerated))
                .and_then(|()| fuller(before.solved(), play.solved()).map_or(Ok(()), Err))
                .err()
        }));
        let wrong = match acted {
            Ok(wrong) => wrong,
            Err(payload) => {
                let text = payload.downcast_ref::<String>().cloned();
                let text = text.or(payload.downcast_ref::<&str>().map(|s| s.to_string()));
                Some(format!("panics: {}", text.unwrap_or_default()))
            }
        };
        let is_buggy = bugs_written() > bugs;
        let wrong = wrong.or_else(|| is_buggy.then(|| "refused for a bug of the kernel".to_string()));
        if wrong.is_some() {
            story.wrong = wrong;
            story.left = play;
            return story;
        }
        if story.told.len() > told {
            past.push((before.clone(), before.solved().map(Sketch::content)));
        }
        // A user goes on with a part that fails, or takes back what made it fail.
        if !is_whole && hand.once_in(2) {
            (play, is_whole) = (before, was_whole);
        }
    }
    story.left = play;
    for (mut then, content) in past.into_iter().rev() {
        let undone = then.model.bench.update();
        let is = then.solved().map(Sketch::content);
        let is_as_it_was = match (&is, &content) {
            (Some(a), Some(b)) => is_same_within(a, b, FOUND),
            (a, b) => a.is_none() == b.is_none(),
        };
        if !is_as_it_was {
            story.wrong = Some(format!("undone, it lies elsewhere: {:?}", undone.err()));
            return story;
        }
    }
    story
}

/// Plays the acts the variable `SKETCH_PLAY` names, as `start:act,act,…`, on the field `SKETCH_FIELD` names, and tells
/// them. If the variable `SKETCH_FILE` names a file, the part as the last act left it is written there.
#[test]
#[ignore = "one sequence, run by hand"]
fn one_sequence_is_told() {
    let wanted = std::env::var("SKETCH_PLAY").expect("SKETCH_PLAY=start:act,act,…");
    let (start, acts) = wanted.split_once(':').expect("start:act,act,…");
    let number = |text: &str| text.trim().parse::<u64>().expect("a number");
    let acts: Vec<u64> = acts.split(',').map(number).collect();
    let story = played(Field::wanted(), number(start), &acts);
    story.told.iter().for_each(|told| eprintln!("    {told}"));
    if let Ok(file) = std::env::var("SKETCH_FILE") {
        std::fs::write(file, write_part(&story.left.model.bench.part)).expect("the file is written");
    }
    assert!(story.wrong.is_none(), "{}", story.wrong.unwrap_or_default());
}

/// The first words of what went wrong, by which sequences are told apart.
fn kind(wrong: &str) -> String {
    wrong
        .split(": ")
        .take(2)
        .collect::<Vec<_>>()
        .join(": ")
        .chars()
        .take(90)
        .collect()
}

/// The shortest sequence found that goes wrong as `acts` does, leaving out acts as long as it does.
fn shortened(field: Field, start: u64, acts: &[u64], wrong: &str) -> Vec<u64> {
    let is_wrong = |acts: &[u64]| {
        played(field, start, acts)
            .wrong
            .is_some_and(|w| kind(&w) == kind(wrong))
    };
    let mut acts = acts.to_vec();
    let mut size = acts.len().div_ceil(2);
    loop {
        let mut at = 0;
        let count = acts.len();
        while at < acts.len() {
            let mut fewer = acts.clone();
            fewer.drain(at..(at + size).min(acts.len()));
            if is_wrong(&fewer) {
                acts = fewer;
            } else {
                at += size;
            }
        }
        if size > 1 {
            size = size.div_ceil(2);
        } else if acts.len() == count {
            return acts;
        }
    }
}

/// The acts of a sequence.
fn acts(sequence: u64, count: usize) -> Vec<u64> {
    let mut random = SplitMix64::new(sequence);
    (0..count).map(|_| random.next_u64()).collect()
}

/// What goes wrong in sequences, by its kind: the number of each and its acts.
type Wrong = BTreeMap<String, Vec<(u64, Vec<u64>)>>;

/// Plays sequences of `count` acts on a field.
fn play_all(field: Field, sequences: std::ops::Range<u64>, count: usize) -> Wrong {
    let mut wrong = Wrong::new();
    let (mut done, mut refused) = (0, 0);
    for sequence in sequences {
        let acts = acts(sequence, count);
        let story = played(field, sequence, &acts);
        done += story.done;
        refused += story.refused;
        if let Some(found) = story.wrong {
            wrong.entry(kind(&found)).or_default().push((sequence, acts));
        }
    }
    eprintln!("{done} acts done and {refused} refused");
    // Most of what is drawn at random can be done, so that the sequences test edits and not refusals.
    assert!(done > refused, "{done} acts done and {refused} refused");
    wrong
}

/// Fails with what went wrong on a field, shortened.
fn tell(field: Field, wrong: &Wrong) {
    for (kind, found) in wrong {
        eprintln!("=== {kind}: {} sequences", found.len());
        for (sequence, acts) in found.iter().take(SHOWN) {
            let story = played(field, *sequence, acts);
            let acts = shortened(field, *sequence, acts, &story.wrong.unwrap_or_default());
            let story = played(field, *sequence, &acts);
            eprintln!("  sequence {sequence}, acts {acts:?}");
            story.told.iter().for_each(|told| eprintln!("    {told}"));
            eprintln!("    -> {}", story.wrong.unwrap_or_default());
        }
    }
    assert!(wrong.is_empty(), "{} kinds of failure", wrong.len());
}

/// How many sequences of each kind of failure are shown, shortened.
const SHOWN: usize = 2;

/// The sequences that are always played on each field, and the acts of each.
const SEQUENCES: u64 = 30;
const ACTS: usize = 20;

#[test]
fn whatever_is_done_to_a_linked_sketch_and_its_model_it_stays_sound() {
    tell(Field::Planes, &play_all(Field::Planes, 0..SEQUENCES, ACTS));
}

#[test]
fn whatever_is_done_to_a_linked_sketch_on_faces_and_its_model_it_stays_sound() {
    tell(Field::Faces, &play_all(Field::Faces, 0..SEQUENCES, ACTS));
}

#[test]
fn whatever_is_done_to_a_linked_sketch_in_space_and_its_model_it_stays_sound() {
    tell(Field::Space, &play_all(Field::Space, 0..SEQUENCES, ACTS));
}

/// Plays the sequences the variable `SKETCH_SEQUENCES` names, as `from..to`, of `SKETCH_ACTS` acts, on the field
/// `SKETCH_FIELD` names.
#[test]
#[ignore = "a search with many sequences, run by hand"]
fn many_sequences_stay_sound() {
    let range = std::env::var("SKETCH_SEQUENCES").expect("SKETCH_SEQUENCES=from..to");
    let (from, to) = range.split_once("..").expect("from..to");
    let count = std::env::var("SKETCH_ACTS").map_or(ACTS, |n| n.parse().expect("a number"));
    let number = |text: &str| text.parse::<u64>().expect("a number");
    let field = Field::wanted();
    tell(field, &play_all(field, number(from)..number(to), count));
}
