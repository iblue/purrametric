//! Random sequences of what a user does to a 3D sketch: drawing lines, arcs and splines, relating them to each other,
//! to the axes and the planes of the frame and to edges of the model, dimensioning, splitting, trimming, extending,
//! repeating in patterns, dragging points and whole curves along any line of sight, and changing the model under the
//! sketch. After every act the sketch is measured from the places of its points alone, without the equations the solver
//! uses. A sequence depends on its number only, so that one that fails is found again. Every build runs the first ones,
//! and [`many_spatial_sequences_are_told`] any others.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_geometric_algorithms::GeometricAlgorithmsCurve;
use pm_geometry::{Circle, CubicEnds, Curve, CurveEval, Frame, NurbsCurve};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{CONSTRAINT_TARGET, DRAG_WEIGHT, LINEAR_RESOLUTION, SplitMix64, Transform, Vec3, cos, sin, sqrt};

use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::count_tests::{other_counts, recounted};
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::dissolve_tests::assert_stays;
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{
    ArcEntity, ControlPointSplineEntity, Entity, EntityGeometry, FixedCurveEntity, InterpolatingSplineEntity,
    LineEntity,
};
use crate::error::SketchError;
use crate::id::{EntityId, PatternId, SketchPointId};
use crate::pattern::{
    AngularStep, CurveDirection, CurveSpacing, LinearDirection, LinearStep, PatternAngle, PatternAxis,
    PatternDirection, PatternLayout, PatternSpec, Spacing, StepSpec, Steps,
};
use crate::sequence_tests::{Doing, chosen};
use crate::shape::Shape;
use crate::sight::{DEPTH_WEIGHT, Pointer};
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{
    Nowhere, assert_no_cut_of_itself, created, goes_with_a_path, ground, motion_along, motion_further_along, named,
    sketch_name, takes_others_with_a_path,
};

/// How many sequences run: enough for every act with every other, and few enough for a test of every build.
const SEQUENCES: u64 = 60;

/// The acts of a sequence.
const ACTS: u32 = 25;

/// The first acts of a sequence draw, so that there is something to edit.
const DRAWN_FIRST: u32 = 3;

/// The side of the cube the sketches are drawn in, in mm.
const ROOM: f64 = 100.0;

/// How far a place may be off, in mm: five linear resolutions, because a solve ends within one per equation and a place
/// measured here depends on a few.
const OFF: f64 = 5.0 * LINEAR_RESOLUTION;

/// How far a point on two curves that touch may slide along them, in mm: √(2 · resolution · radius) for the largest
/// radius a sequence comes to, about ten times the room.
const TOUCH: f64 = 0.05;

/// How many patterns a sequence makes at most: patterns of patterns multiply what there is, and with two one can repeat
/// an instance of the other.
const MOST_PATTERNS: usize = 2;

/// The steps of a drag, each solved from the one before it as while the pointer moves.
const DRAG_STEPS: u32 = 5;

/// How the model lies: turned about the z axis by the angle, then moved by the vector.
#[derive(Clone, Copy, Debug)]
struct Lie {
    /// The angle, in radians.
    turn: f64,
    /// The way, in mm.
    shift: Vec3,
}

impl Lie {
    /// The model as the sketch takes it first.
    const FIRST: Lie = Lie {
        turn: 0.0,
        shift: Vec3::ZERO,
    };

    /// A direction of the model.
    fn vector(&self, v: Vec3) -> Vec3 {
        let (s, c) = (sin(self.turn), cos(self.turn));
        Vec3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z)
    }

    /// A point of the model.
    fn point(&self, p: Vec3) -> Vec3 {
        self.vector(p) + self.shift
    }
}

/// The edges of the model a sketch takes: a straight one, one on an arc, one on a circle all around and one on a
/// B-spline.
const EDGES: u32 = 4;

/// The edge `edge` of the model.
fn model(edge: u32) -> Name {
    Name::numbered(None, Token::SideEdge, edge)
}

/// What `Convert` yields for the edge `edge` of the model as it lies.
fn taken(edge: u32, lie: &Lie) -> Derived {
    let mut derived = Derived::in_space(SketchSpace::Spatial);
    let key = |role| DerivedKey::new(role, vec![model(edge)]);
    let geometry = match edge {
        1 => {
            let start = derived.point(key(Token::Start), lie.point(Vec3::new(-30.0, 20.0, 10.0)));
            let end = derived.point(key(Token::End), lie.point(Vec3::new(20.0, 30.0, 40.0)));
            EntityGeometry::Line(LineEntity { start, end })
        }
        2 | 3 => {
            let (normal, x) = (Vec3::new(0.3, -0.5, 1.0), Vec3::X);
            let center = lie.point(Vec3::new(10.0, -20.0, 5.0 * f64::from(edge)));
            let frame = Frame::new(center, lie.vector(normal), lie.vector(x)).expect("a frame");
            let circle = Circle::new(frame, 15.0);
            let at = |t: f64| circle.eval(t);
            if edge == 2 {
                let center = derived.point(key(Token::Center), center);
                let start = derived.point(key(Token::Start), at(0.3));
                let mid = derived.point(key(Token::Mid), at(1.4));
                let end = derived.point(key(Token::End), at(2.5));
                EntityGeometry::Arc(ArcEntity {
                    center,
                    start,
                    mid,
                    end,
                })
            } else {
                derived.point(key(Token::Center), center);
                EntityGeometry::FixedCurve(FixedCurveEntity {
                    curve: Arc::new(Curve::Circle(circle)),
                    t0: 0.0,
                    t1: TAU,
                    ends: None,
                    on_faces: None,
                })
            }
        }
        _ => {
            let through = [
                Vec3::new(-40.0, -10.0, 0.0),
                Vec3::new(-20.0, 5.0, 15.0),
                Vec3::new(0.0, -5.0, 25.0),
                Vec3::new(30.0, 10.0, 20.0),
            ];
            let through = through.map(|p| lie.point(p));
            let nodes = [0.0, 0.3, 0.6, 1.0];
            let curve = NurbsCurve::interpolating(&nodes, &through, CubicEnds::Open([None, None])).expect("regular");
            let start = derived.point(key(Token::Start), through[0]);
            let end = derived.point(key(Token::End), through[3]);
            EntityGeometry::FixedCurve(FixedCurveEntity {
                curve: Arc::new(Curve::Nurbs(Arc::new(curve))),
                t0: 0.0,
                t1: 1.0,
                ends: Some([start, end]),
                on_faces: None,
            })
        }
    };
    derived.entity(key(Token::Projected), geometry);
    derived
}

/// What a drag takes hold of.
#[derive(Clone, Debug)]
enum Held {
    /// A point.
    Point(Name),
    /// A whole curve, at a place on it.
    Curve(Name, Vec3),
}

impl Held {
    /// Where the pointer takes hold of it in `s`.
    fn at(&self, s: &Sketch) -> Vec3 {
        match self {
            Held::Point(name) => s.point(s.point_id(name).expect("a point of the sketch")).position,
            Held::Curve(_, grab) => *grab,
        }
    }
}

/// What a user does to a 3D sketch.
#[derive(Clone, Debug)]
enum Act {
    /// A batch of edits.
    Edit(Vec<SketchEdit>),
    /// Something is pulled by `by`, seen along `sight`, and let go.
    Drag { held: Held, by: Vec3, sight: Vec3 },
    /// The variables that the numbers of instances of the pattern follow give it other numbers.
    Recount(Name, (u32, u32)),
    /// The model comes to lie another way.
    Lie(Lie),
}

impl Act {
    /// The sketch after it.
    fn apply(&self, s: &Sketch) -> Result<Sketch, SketchError> {
        match self {
            Act::Edit(edits) => s.edit(edits).map(|(after, _)| after),
            Act::Drag { held, by, sight } => {
                let mut now = s.clone();
                for step in 1..=DRAG_STEPS {
                    let share = f64::from(step) / f64::from(DRAG_STEPS);
                    let to = Pointer::seen_along(held.at(s) + *by * share, *sight).expect("a direction");
                    let dragged = match held {
                        // A whole curve is pulled from where it was when the drag began.
                        Held::Curve(name, grab) => now.drag_pulls(&s.entity_pulls(name, *grab, to)?),
                        Held::Point(name) => now.drag(name, to),
                    };
                    let dragged = match dragged {
                        // The sketch stays before a curve is lost, and where it could only go away from the pointer.
                        Err(SketchError::Degenerate(_) | SketchError::NotConverged(None)) => continue,
                        dragged => dragged?,
                    };
                    if let Held::Point(name) = held {
                        assert_follows(&now, &dragged, name, held.at(s) + *by * share, *sight);
                    }
                    now = dragged;
                }
                now.edit(&[]).map(|(after, _)| after)
            }
            Act::Recount(pattern, counts) => recounted(s, pattern, *counts),
            Act::Lie(lie) => {
                let edges = s.live_derivations().map(|(_, d)| {
                    let source = d.sources[0].name();
                    (1..=EDGES)
                        .find(|&e| model(e) == *source)
                        .expect("an edge of the model")
                });
                let derived: Vec<Derived> = edges.map(|edge| taken(edge, lie)).collect();
                s.with_derived(&derived, &Nowhere)?
                    .solve()?
                    .edit(&[])
                    .map(|(after, _)| after)
            }
        }
    }
}

/// Draws the acts of one sequence.
struct Hand {
    random: SplitMix64,
}

/// An entity as the sketch has it.
type Geometry = EntityGeometry<SketchPointId>;

/// Whether an entity is a line.
fn is_line(g: &Geometry) -> bool {
    matches!(g, EntityGeometry::Line(_))
}

/// Whether an entity is a line, an arc or a curve of the model, which have a middle and hold a point.
fn holds_points(g: &Geometry) -> bool {
    matches!(
        g,
        EntityGeometry::Line(_) | EntityGeometry::Arc(_) | EntityGeometry::FixedCurve(_)
    )
}

/// Whether an entity is one of the planes of the frame.
fn is_plane(g: &Geometry) -> bool {
    matches!(g, EntityGeometry::FixedPlane(_))
}

/// Whether an entity is a curve.
fn is_curve(g: &Geometry) -> bool {
    !matches!(g, EntityGeometry::FixedPlane(_) | EntityGeometry::Point(_))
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

    /// A vector whose coordinates are at most `most`.
    fn vector(&mut self, most: f64) -> Vec3 {
        let mut one = || self.random.between(-most, most);
        Vec3::new(one(), one(), one())
    }

    /// A direction: one time of three along an axis of the frame.
    fn direction(&mut self) -> Vec3 {
        if self.once_in(3) {
            return [Vec3::X, Vec3::Y, Vec3::Z][self.below(3)];
        }
        loop {
            // Off the zero vector, whose direction is none.
            if let Some(direction) = self.vector(1.0).normalized() {
                return direction;
            }
        }
    }

    /// A place in the room, two times of three on a grid of ten in every direction, so that things lie on each other.
    fn place(&mut self) -> Vec3 {
        let at = self.vector(ROOM / 2.0);
        let snapped = |v: f64| (v / 10.0).round() * 10.0;
        if self.once_in(3) {
            at
        } else {
            Vec3::new(snapped(at.x), snapped(at.y), snapped(at.z))
        }
    }

    /// The name of one of the entities that are `kind`.
    fn entity(&mut self, s: &Sketch, kind: fn(&Geometry) -> bool) -> Option<Name> {
        let all = s.entities().filter(|(_, e)| kind(&e.geometry));
        let all: Vec<Name> = all.map(|(_, e)| e.name.clone()).collect();
        self.of(&all)
    }

    /// The name of one of the points.
    fn point(&mut self, s: &Sketch) -> Name {
        let all: Vec<Name> = s.points().map(|(_, p)| p.name.clone()).collect();
        self.of(&all).expect("the origin")
    }

    /// A point to draw from: one of the sketch, or a new one.
    fn end(&mut self, s: &Sketch, edits: &mut Vec<SketchEdit>) -> SketchRef {
        if self.once_in(3) {
            return named(&self.point(s));
        }
        edits.push(SketchEdit::AddPoint { position: self.place() });
        created(edits.len() - 1, 0)
    }

    /// Lines one after the other, an arc, a spline of either kind, or an edge of the model the sketch has not yet.
    fn draw(&mut self, s: &Sketch) -> Vec<SketchEdit> {
        let mut edits = Vec::new();
        let construction = self.once_in(6);
        let geometry = match self.below(5) {
            0 | 1 => {
                let mut start = self.end(s, &mut edits);
                for _ in 0..1 + self.below(3) {
                    let end = self.end(s, &mut edits);
                    let geometry = EntityGeometry::Line(LineEntity {
                        start,
                        end: end.clone(),
                    });
                    edits.push(SketchEdit::AddEntity { geometry, construction });
                    start = end;
                }
                return edits;
            }
            2 => {
                let (normal, x) = (self.direction(), self.direction());
                let Some(frame) = Frame::new(self.place(), normal, x) else {
                    return edits;
                };
                let circle = Circle::new(frame, self.random.between(0.05, 0.3) * ROOM);
                let (from, over) = (self.random.between(0.0, TAU), self.random.between(0.3, 0.9 * TAU));
                let places = [
                    frame.origin(),
                    circle.eval(from),
                    circle.eval(from + over / 2.0),
                    circle.eval(from + over),
                ];
                edits.extend(places.map(|position| SketchEdit::AddPoint { position }));
                EntityGeometry::Arc(ArcEntity {
                    center: created(0, 0),
                    start: created(1, 0),
                    mid: created(2, 0),
                    end: created(3, 0),
                })
            }
            3 => {
                let count = 3 + self.below(3);
                let points: Vec<SketchRef> = (0..count).map(|_| self.end(s, &mut edits)).collect();
                if self.once_in(2) {
                    let closed = self.once_in(4);
                    let ends = if closed {
                        CubicEnds::Closed
                    } else {
                        CubicEnds::Open([None, None])
                    };
                    EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                        points,
                        ends,
                        nodes: None,
                    })
                } else {
                    EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                        points,
                        degree: 2,
                        closed: false,
                        knots: None,
                    })
                }
            }
            _ => {
                let has = |edge: u32| s.live_derivations().any(|(_, d)| *d.sources[0].name() == model(edge));
                let left: Vec<u32> = (1..=EDGES).filter(|&edge| !has(edge)).collect();
                let Some(edge) = self.of(&left) else { return edits };
                return vec![SketchEdit::AddDerivation {
                    kind: DerivationKind::Convert,
                    sources: vec![Reference::restore(EntityKind::Edge, model(edge))],
                    construction,
                    derived: taken(edge, &Lie::FIRST),
                }];
            }
        };
        edits.push(SketchEdit::AddEntity { geometry, construction });
        edits
    }

    /// An arc by one of the tools: through three places, around a centre, or on from the end of a line or an arc.
    fn draw_arc(&mut self, s: &Sketch) -> Option<Vec<SketchEdit>> {
        let mut edits = Vec::new();
        let shape = match self.below(3) {
            0 => Shape::ArcThrough {
                start: self.end(s, &mut edits),
                end: self.end(s, &mut edits),
                through: self.place(),
            },
            1 => Shape::CenterArc {
                center: self.end(s, &mut edits),
                start: self.end(s, &mut edits),
                towards: self.place(),
                end: None,
                counterclockwise: self.once_in(2),
                normal: self.direction(),
            },
            _ => {
                let (curve, end) = self.end_of_curve(s)?;
                let on = Shape::TangentArc {
                    start: named(&s.point(end).name),
                    end: self.end(s, &mut edits),
                    tangent: -leaving(s, curve, end)?,
                };
                edits.push(SketchEdit::AddShape {
                    shape: on,
                    construction: false,
                });
                let (curve_a, curve_b) = (created(edits.len() - 1, 0), named(&s.entity(curve).name));
                edits.push(SketchEdit::AddConstraint {
                    constraint: Constraint::Geometric(G::Tangent { curve_a, curve_b }),
                });
                return Some(edits);
            }
        };
        edits.push(SketchEdit::AddShape {
            shape,
            construction: false,
        });
        Some(edits)
    }

    /// A line or an arc of the sketch and one of its ends.
    fn end_of_curve(&mut self, s: &Sketch) -> Option<(EntityId, SketchPointId)> {
        let is_extended = |g: &Geometry| matches!(g, EntityGeometry::Line(_) | EntityGeometry::Arc(_));
        let curve = s
            .entity_id(&self.entity(s, is_extended)?)
            .expect("an entity of the sketch");
        let (start, end) = s.entity(curve).geometry.ends().expect("a line or an arc has ends");
        Some((curve, if self.once_in(2) { start } else { end }))
    }

    /// A line through `place`, which lies inside it.
    fn line_through(&mut self, place: Vec3) -> Vec<SketchEdit> {
        let along = self.direction();
        let ends = [-0.1, 0.15].map(|share| SketchEdit::AddPoint {
            position: place + along * (share * ROOM),
        });
        let line = EntityGeometry::Line(LineEntity {
            start: created(0, 0),
            end: created(1, 0),
        });
        ends.into_iter().chain([drawn(line)]).collect()
    }

    /// A line across the way on which a line or an arc goes on beyond one of its ends, and that extended to it.
    fn extend(&mut self, s: &Sketch) -> Option<Vec<SketchEdit>> {
        let (entity, end) = self.end_of_curve(s)?;
        let curve = s.entity_curve(entity).ok()??;
        let beyond = self.random.between(0.05, 0.5) * (curve.t1 - curve.t0);
        let t = if curve.end == Some(end) {
            curve.t1 + beyond
        } else {
            curve.t0 - beyond
        };
        let mut edits = self.line_through(curve.curve.eval(t));
        edits.push(SketchEdit::Extend {
            entity: named(&s.entity(entity).name),
            end: named(&s.point(end).name),
            target: created(2, 0),
        });
        Some(edits)
    }

    /// A relation between lines, points, curves and planes, or a dimension of what is picked.
    fn relate(&mut self, s: &Sketch) -> Option<SketchEdit> {
        let a_line = |hand: &mut Hand| hand.entity(s, is_line).map(|name| named(&name));
        let a_point = |hand: &mut Hand| named(&hand.point(s));
        let relation = match self.below(16) {
            0 => G::HorizontalLine { line: a_line(self)? },
            1 => G::VerticalLine { line: a_line(self)? },
            2 => G::DepthLine { line: a_line(self)? },
            3 => {
                let (a, b) = (a_point(self), a_point(self));
                match self.below(3) {
                    0 => G::HorizontalPoints { a, b },
                    1 => G::VerticalPoints { a, b },
                    _ => G::DepthPoints { a, b },
                }
            }
            4 => G::PointOnPlane {
                point: a_point(self),
                plane: named(&self.entity(s, is_plane)?),
            },
            5 => G::LineOnPlane {
                line: a_line(self)?,
                plane: named(&self.entity(s, is_plane)?),
            },
            6 => G::Perpendicular {
                line_a: a_line(self)?,
                line_b: a_line(self)?,
            },
            7 => G::Parallel {
                line_a: a_line(self)?,
                line_b: a_line(self)?,
            },
            8 => G::EqualLength {
                line_a: a_line(self)?,
                line_b: a_line(self)?,
            },
            9 | 10 => G::PointOnCurve {
                point: a_point(self),
                curve: named(&self.entity(s, holds_points)?),
            },
            11 => G::Midpoint {
                point: a_point(self),
                curve: named(&self.entity(s, holds_points)?),
            },
            12 => self.tangent(s)?,
            _ => {
                let mut picks: Vec<Name> = s.points().map(|(_, p)| p.name.clone()).collect();
                picks.extend(
                    s.entities()
                        .filter(|(_, e)| !is_plane(&e.geometry))
                        .map(|(_, e)| e.name.clone()),
                );
                let picks = [self.of(&picks)?, self.of(&picks)?];
                let candidates = s.dimension_candidates(&picks).ok()?;
                let constraint = self.of(&candidates)?.constraint.map(named, named);
                return Some(SketchEdit::AddConstraint { constraint });
            }
        };
        let constraint = Constraint::Geometric(relation);
        Some(SketchEdit::AddConstraint { constraint })
    }

    /// Two curves that end at one point held tangent there.
    fn tangent(&mut self, s: &Sketch) -> Option<G<SketchRef, SketchRef>> {
        let open: Vec<(Name, [SketchPointId; 2])> = s
            .entities()
            .filter_map(|(_, e)| e.geometry.ends().map(|(a, b)| (e.name.clone(), [a, b])))
            .collect();
        let pairs: Vec<(Name, Name)> = open
            .iter()
            .enumerate()
            .flat_map(|(i, (a, ends))| {
                let meet = open[i + 1..]
                    .iter()
                    .filter(|(_, other)| other.iter().any(|p| ends.contains(p)));
                meet.map(|(b, _)| (a.clone(), b.clone()))
            })
            .collect();
        let (a, b) = self.of(&pairs)?;
        Some(G::Tangent {
            curve_a: named(&a),
            curve_b: named(&b),
        })
    }

    /// Another value for one of the dimensions.
    fn value(&mut self, s: &Sketch) -> Option<SketchEdit> {
        let valued = s
            .constraints()
            .filter_map(|(_, c)| Some((c.name.clone(), c.constraint.value()?)));
        let (name, value) = self.of(&valued.collect::<Vec<_>>())?;
        Some(SketchEdit::SetValue {
            constraint: named(&name),
            value: value * self.random.between(0.7, 1.4),
        })
    }

    /// A fillet of a point at which two lines meet and nothing else.
    fn round_corner(&mut self, s: &Sketch) -> Option<SketchEdit> {
        let meets = |p: SketchPointId| {
            let there = s.entities().filter(move |(_, e)| e.geometry.points().contains(&p));
            there.map(|(_, e)| is_line(&e.geometry)).collect::<Vec<_>>() == [true, true]
        };
        let corners = s.points().filter(|&(id, _)| meets(id)).map(|(_, p)| p.name.clone());
        Some(SketchEdit::Fillet {
            corner: named(&self.of(&corners.collect::<Vec<_>>())?),
            radius: self.random.between(0.01, 0.15) * ROOM,
        })
    }

    /// A new direction of a pattern with two or three instances.
    fn pattern_direction(&mut self, along: Option<Name>) -> PatternDirection<SketchRef> {
        PatternDirection {
            step: StepSpec::New(LinearStep {
                along: along.as_ref().map(named),
                reverse: self.once_in(2),
                distance: self.random.between(0.1, 0.5) * ROOM,
            }),
            spacing: Spacing::Step,
            count: if self.once_in(2) { 2 } else { 3 },
        }
    }

    /// A circular pattern about a line of the sketch: a full turn, or by an angle to the next or the last instance,
    /// which is up to more than a half turn; `is_kept` keeps the step of the one that is changed.
    fn turn(&mut self, axis: &Name, is_kept: bool) -> PatternSpec<SketchRef, SketchRef> {
        let step = match is_kept {
            true => StepSpec::Kept,
            false => StepSpec::New(AngularStep {
                reverse: self.once_in(2),
                angle: self.random.between(0.1, 0.7) * TAU,
            }),
        };
        let spacing = if self.once_in(2) { Spacing::Step } else { Spacing::Whole };
        PatternSpec::Circular {
            axis: PatternAxis::Line(named(axis)),
            count: 2 + self.below(4) as u32,
            turn: (is_kept || !self.once_in(3)).then_some(PatternAngle { step, spacing }),
        }
    }

    /// A layout along a curve of the sketch, evenly over it or by a distance, which can lead beyond its end.
    fn along(&mut self, path: &Name) -> PatternSpec<SketchRef, SketchRef> {
        PatternSpec::Along(CurveDirection {
            path: named(path),
            count: 2 + self.below(4) as u32,
            spacing: match self.once_in(2) {
                true => CurveSpacing::Even,
                false => CurveSpacing::Distance(self.random.between(0.05, 0.4) * ROOM),
            },
            reverse: self.once_in(2),
            turned: self.once_in(2),
        })
    }

    /// Another layout of a pattern of its kind, with its step where it has one or with a new one, about the same line
    /// or another, and one instance skipped or none.
    fn lay_out_again(&mut self, s: &Sketch) -> Option<SketchEdit> {
        let all: Vec<PatternId> = s.patterns().map(|(id, _)| id).collect();
        let pattern = s.pattern(self.of(&all)?);
        let layout = match &pattern.layout {
            PatternLayout::Linear { .. } => {
                let along = if self.once_in(2) { self.entity(s, is_line) } else { None };
                let mut first = self.pattern_direction(along);
                if self.once_in(2) {
                    first.step = StepSpec::Kept;
                }
                PatternSpec::Linear { first, second: None }
            }
            PatternLayout::Circular { axis, turn, .. } => {
                let PatternAxis::Line(line) = axis else {
                    panic!("a pattern in space lies about a line")
                };
                let is_kept = turn.is_some() && self.once_in(2);
                let line = s.entity(*line).name.clone();
                let axis = match is_kept || self.once_in(2) {
                    true => line,
                    false => self.entity(s, is_line)?,
                };
                self.turn(&axis, is_kept)
            }
            PatternLayout::Along(along) => {
                let path = match self.once_in(2) {
                    true => s.entity(along.path).name.clone(),
                    false => self.entity(s, is_curve)?,
                };
                self.along(&path)
            }
        };
        let skipped = if self.once_in(2) { vec![(2, 1)] } else { Vec::new() };
        Some(SketchEdit::SetPattern {
            pattern: named(&pattern.name),
            seeds: pattern.seeds.iter().map(|&seed| named(&s.entity(seed).name)).collect(),
            layout,
            expressions: Default::default(),
            skipped,
        })
    }

    /// A pattern of up to two entities the user drew, about a line of the sketch, along one of its curves, in a row
    /// along a line or along x, or in a grid; none where there are patterns enough.
    fn repeat(&mut self, s: &Sketch) -> Option<SketchEdit> {
        if s.patterns().count() == MOST_PATTERNS {
            return None;
        }
        let drawn = s
            .entities()
            .filter(|(_, e)| is_curve(&e.geometry) && !e.is_taken() && !e.construction);
        let drawn: Vec<Name> = drawn.map(|(_, e)| e.name.clone()).collect();
        let seeds: BTreeSet<Name> = [self.of(&drawn)?, self.of(&drawn)?].into();
        let layout = if self.once_in(3) {
            let path = self.entity(s, is_curve)?;
            self.along(&path)
        } else if self.once_in(2) {
            let axis = self.entity(s, is_line)?;
            self.turn(&axis, false)
        } else {
            let along = if self.once_in(2) { self.entity(s, is_line) } else { None };
            let first = self.pattern_direction(along);
            let second = if self.once_in(3) {
                Some(self.pattern_direction(None))
            } else {
                None
            };
            PatternSpec::Linear { first, second }
        };
        Some(SketchEdit::AddPattern {
            seeds: seeds.iter().map(named).collect(),
            layout,
            expressions: Default::default(),
            skipped: Vec::new(),
        })
    }

    /// A curve with a place on it, off its ends.
    fn on_curve(&mut self, s: &Sketch) -> Option<(Name, Vec3)> {
        let name = self.entity(s, is_curve)?;
        let curve = s
            .entity_curve(s.entity_id(&name).expect("an entity of the sketch"))
            .ok()??;
        let share = self.random.between(0.05, 0.95);
        Some((name, curve.curve.eval(curve.t0 + share * (curve.t1 - curve.t0))))
    }

    /// Any of these; none if the sketch has not what it needs.
    fn any(&mut self, s: &Sketch) -> Option<Act> {
        let edit = match self.below(26) {
            22 | 23 => self.repeat(s)?,
            24 if self.once_in(3) => {
                let all: Vec<Name> = s.patterns().map(|(_, p)| p.name.clone()).collect();
                let pattern = self.of(&all)?;
                let counts = other_counts(s, &pattern, [self.below(6), self.below(3)].map(|n| n as u32));
                return Some(Act::Recount(pattern, counts));
            }
            24 => self.lay_out_again(s)?,
            25 => {
                let all: Vec<Name> = s.patterns().map(|(_, p)| p.name.clone()).collect();
                let pattern = named(&self.of(&all)?);
                match self.below(6) {
                    0 | 1 => SketchEdit::RemovePattern { pattern },
                    2 | 3 => SketchEdit::DissolvePattern { pattern },
                    _ => return None,
                }
            }
            0 => return Some(Act::Edit(self.draw(s))),
            18 => return self.draw_arc(s).map(Act::Edit),
            19 => return self.extend(s).map(Act::Edit),
            // So that there is something to trim at.
            20 | 21 => {
                let (_, at) = self.on_curve(s)?;
                return Some(Act::Edit(self.line_through(at)));
            }
            1..6 => self.relate(s)?,
            6 => self.value(s)?,
            7 => self.round_corner(s)?,
            8 => {
                let (entity, at) = self.on_curve(s)?;
                SketchEdit::Split {
                    entity: named(&entity),
                    at: SplitPlace::Nearest(at),
                }
            }
            9 => {
                let (entity, pick) = self.on_curve(s)?;
                SketchEdit::Trim {
                    entity: named(&entity),
                    pick,
                }
            }
            10 => {
                let is_spline = |g: &Geometry| matches!(g, EntityGeometry::InterpolatingSpline(_));
                let entity = named(&self.entity(s, is_spline)?);
                SketchEdit::InsertSplinePoint {
                    entity,
                    near: self.place(),
                }
            }
            11 => SketchEdit::RemoveEntity {
                entity: named(&self.entity(s, is_curve)?),
            },
            12 => SketchEdit::MergePoints {
                keep: named(&self.point(s)),
                remove: named(&self.point(s)),
            },
            13 => {
                let lie = Lie {
                    turn: self.random.between(-0.3, 0.3),
                    shift: self.vector(0.1 * ROOM),
                };
                return s.live_derivations().next().map(|_| Act::Lie(lie));
            }
            _ => {
                let held = if self.once_in(2) {
                    let free = s.points().filter(|&(id, _)| id != s.origin());
                    Held::Point(self.of(&free.map(|(_, p)| p.name.clone()).collect::<Vec<_>>())?)
                } else {
                    let (curve, at) = self.on_curve(s)?;
                    Held::Curve(curve, at)
                };
                return Some(Act::Drag {
                    held,
                    by: self.vector(0.2 * ROOM),
                    sight: self.direction(),
                });
            }
        };
        Some(Act::Edit(vec![edit]))
    }
}

/// Where a point lies.
fn place(s: &Sketch, p: SketchPointId) -> Vec3 {
    s.point(p).position
}

/// The ends of a line; none of another entity.
fn line(s: &Sketch, e: EntityId) -> Option<[Vec3; 2]> {
    match &s.entity(e).geometry {
        EntityGeometry::Line(l) => Some([place(s, l.start), place(s, l.end)]),
        _ => None,
    }
}

/// How far `p` lies from the line through two points.
fn from_line(p: Vec3, [a, b]: [Vec3; 2]) -> f64 {
    (p - a).cross(b - a).length() / (b - a).length()
}

/// How far `p` lies from the circle of an arc by its centre, start, middle and end. Its plane is that of the last
/// three: the centre may lie on the line through two of them. They tell it as exactly as they lie over the height of the
/// arc, so what lies above the plane counts by that height against the way from the arc to `p`.
fn from_arc(p: Vec3, [center, start, mid, end]: [Vec3; 4]) -> f64 {
    let normal = (mid - start)
        .cross(end - start)
        .normalized()
        .expect("an arc has a plane");
    let above = (p - center).dot(normal);
    let beside = (p - center - normal * above).length() - start.dist(center);
    let lever = p.dist(mid) / from_line(mid, [start, end]);
    Vec3::new(above / lever.max(1.0), beside, 0.0).length()
}

/// The centre, the start, the middle and the end of an arc; none of another entity.
fn arc(s: &Sketch, e: EntityId) -> Option<[Vec3; 4]> {
    match &s.entity(e).geometry {
        EntityGeometry::Arc(a) => Some([a.center, a.start, a.mid, a.end].map(|p| place(s, p))),
        _ => None,
    }
}

/// The direction in which a curve leaves the end `at`, a unit vector; none of one that does not end there.
fn leaving(s: &Sketch, e: EntityId, at: SketchPointId) -> Option<Vec3> {
    let curve = s.entity_curve(e).ok()??;
    let along = match (curve.start == Some(at), curve.end == Some(at)) {
        (true, _) => curve.curve.derivative(curve.t0),
        (false, true) => -curve.curve.derivative(curve.t1),
        (false, false) => return None,
    };
    along.normalized()
}

/// How far a constraint of the kinds the acts here make is off, in mm; none for another kind.
fn off(s: &Sketch, constraint: &Constraint<SketchPointId, EntityId>) -> Option<f64> {
    let p = |p: SketchPointId| place(s, p);
    let along = |e: EntityId| line(s, e).map(|[a, b]| b - a);
    let across = |v: Vec3, axis: Vec3| v.cross(axis).length();
    let above = |p: Vec3, plane: EntityId| match &s.entity(plane).geometry {
        EntityGeometry::FixedPlane(plane) => (p - plane.origin).dot(plane.normal).abs(),
        other => panic!("a plane: {other:?}"),
    };
    Some(match *constraint {
        Constraint::Geometric(G::HorizontalLine { line }) => across(along(line)?, Vec3::X),
        Constraint::Geometric(G::VerticalLine { line }) => across(along(line)?, Vec3::Y),
        Constraint::Geometric(G::DepthLine { line }) => across(along(line)?, Vec3::Z),
        Constraint::Geometric(G::HorizontalPoints { a, b }) => across(p(b) - p(a), Vec3::X),
        Constraint::Geometric(G::VerticalPoints { a, b }) => across(p(b) - p(a), Vec3::Y),
        Constraint::Geometric(G::DepthPoints { a, b }) => across(p(b) - p(a), Vec3::Z),
        Constraint::Geometric(G::PointOnPlane { point, plane }) => above(p(point), plane),
        Constraint::Geometric(G::LineOnPlane { line: on, plane }) => {
            let [a, b] = line(s, on)?;
            above(a, plane).max(above(b, plane))
        }
        Constraint::Geometric(G::Perpendicular { line_a, line_b }) => {
            let (a, b) = (along(line_a)?, along(line_b)?);
            a.dot(b).abs() / a.length().max(b.length())
        }
        Constraint::Geometric(G::Parallel { line_a, line_b }) => {
            let (a, b) = (along(line_a)?, along(line_b)?);
            a.cross(b).length() / a.length().max(b.length())
        }
        Constraint::Geometric(G::EqualLength { line_a, line_b }) => {
            (along(line_a)?.length() - along(line_b)?.length()).abs()
        }
        Constraint::Geometric(G::Midpoint { point, curve }) => match (line(s, curve), arc(s, curve)) {
            (Some([a, b]), _) => p(point).dist((a + b) * 0.5),
            (None, Some(on)) => from_arc(p(point), on),
            (None, None) => from_curve(s, p(point), curve)?,
        },
        Constraint::Geometric(G::PointOnCurve { point, curve }) => match (line(s, curve), arc(s, curve)) {
            (Some(on), _) => from_line(p(point), on),
            (None, Some(on)) => from_arc(p(point), on),
            (None, None) => from_curve(s, p(point), curve)?,
        },
        Constraint::Geometric(G::Tangent { curve_a, curve_b }) => {
            let at = s.common_point(curve_a, curve_b)?;
            leaving(s, curve_a, at)?.cross(leaving(s, curve_b, at)?).length()
        }
        Constraint::Value(V::PointPointDistance { a, b, value }) => (p(a).dist(p(b)) - value).abs(),
        Constraint::Value(V::PointLineDistance { point, line: on, value }) => {
            (from_line(p(point), line(s, on)?) - value).abs()
        }
        Constraint::Value(V::Radius { circle, value }) => {
            let [center, start, ..] = arc(s, circle)?;
            (start.dist(center) - value).abs()
        }
        Constraint::Value(V::Angle {
            line_a,
            line_b,
            value,
            supplementary,
        }) => {
            let (a, b) = (along(line_a)?, along(line_b)?);
            // Between the lines as they run or the one turned around, by which way of them the dimension is.
            let between = a.angle(b);
            let nearest = (between - value).abs().min((PI - between - value).abs());
            let _ = supplementary;
            nearest * a.length().min(b.length()).min(1.0)
        }
        _ => return None,
    })
}

/// How far `p` lies from a curve of the model: from the curve, or from the tangents that continue it beyond its ends.
fn from_curve(s: &Sketch, p: Vec3, e: EntityId) -> Option<f64> {
    let EntityGeometry::FixedCurve(f) = &s.entity(e).geometry else {
        return None;
    };
    let (_, on) = f.curve.project(p, f.t0, f.t1);
    let beyond = |t: f64| {
        let at = f.curve.eval(t);
        from_line(p, [at, at + f.curve.derivative(t)])
    };
    Some(if f.ends.is_some() {
        on.min(beyond(f.t0)).min(beyond(f.t1))
    } else {
        on
    })
}

/// Whether all of `points` lie on one straight line.
fn is_straight(s: &Sketch, points: &[SketchPointId]) -> bool {
    let from = place(s, points[0]);
    let ways = || points.iter().map(|&p| place(s, p) - from);
    let longest = ways().fold(
        Vec3::ZERO,
        |long, way| if way.length() > long.length() { way } else { long },
    );
    ways().all(|way| way.cross(longest).length() <= 100.0 * LINEAR_RESOLUTION * longest.length())
}

/// Whether a curve through `points` goes back from one of them through the places it came by: the ones before it and
/// after it lie on each other in pairs, of a closed curve all the way around.
fn goes_there_and_back(s: &Sketch, points: &[SketchPointId], is_closed: bool) -> bool {
    let count = points.len();
    let before = |k: usize, by: usize| match k.checked_sub(by) {
        Some(at) => Some(points[at]),
        None => is_closed.then(|| points[k + count - by]),
    };
    let after = |k: usize, by: usize| match points.get(k + by) {
        Some(&at) => Some(at),
        None => is_closed.then(|| points[k + by - count]),
    };
    (0..count).any(|k| {
        (1..count).all(|by| match (before(k, by), after(k, by)) {
            (Some(a), Some(b)) => place(s, a).coincides(place(s, b), LINEAR_RESOLUTION),
            (None, None) => true,
            (Some(_), None) | (None, Some(_)) => false,
        })
    })
}

/// Whether an entity has lost its size, which a solve can do to a line whose ends come to lie on each other. Nothing is
/// measured on such a sketch.
fn is_collapsed(s: &Sketch) -> bool {
    // A hundred resolutions: shorter, the direction of a line is not known well enough to measure from it.
    let small = |a: SketchPointId, b: SketchPointId| place(s, a).dist(place(s, b)) < 100.0 * LINEAR_RESOLUTION;
    s.entities().any(|(id, e)| match &e.geometry {
        EntityGeometry::Line(l) => small(l.start, l.end),
        EntityGeometry::Arc(a) => small(a.start, a.center) || is_straight(s, &[a.start, a.mid, a.end]),
        // Two points in a row in one place, or all of them on one straight line, along which the curve turns back, or
        // the same places there and back.
        EntityGeometry::InterpolatingSpline(spline) => {
            let is_closed = matches!(spline.ends, CubicEnds::Closed);
            let back = is_closed
                .then(|| spline.points.first().zip(spline.points.last()))
                .flatten();
            let in_a_row = spline.points.windows(2).map(|p| (&p[0], &p[1])).chain(back);
            in_a_row.into_iter().any(|(&a, &b)| small(a, b))
                || (s.entity_curve(id).is_err()
                    && (is_straight(s, &spline.points) || goes_there_and_back(s, &spline.points, is_closed)))
        }
        // Folded onto itself, as where its first point comes to lie on its last of three.
        EntityGeometry::ControlPointSpline(_) => s.entity_curve(id).is_err(),
        _ => false,
    })
}

/// The motion of the instance `steps` away, by the steps of the pattern as they lie. The arc of a step about a line
/// lies across that, its centre on it and its middle halfway.
fn motion_of(s: &Sketch, layout: &PatternLayout<SketchPointId, EntityId>, steps: Steps) -> Transform {
    let share = |k: u32, spacing: Spacing, count: u32| match spacing {
        Spacing::Step => f64::from(k),
        Spacing::Whole => f64::from(k) / f64::from(count - 1),
    };
    match layout {
        PatternLayout::Linear { first, second } => {
            let way = |d: &LinearDirection<EntityId>, k: u32| {
                let [from, to] = line(s, d.step).expect("a step is a line");
                (to - from) * share(k, d.spacing, d.count)
            };
            let second = second.as_ref().map_or(Vec3::ZERO, |d| way(d, steps.second));
            Transform::from_translation(way(first, steps.first) + second)
        }
        PatternLayout::Circular { axis, count, turn } => {
            let PatternAxis::Line(axis) = axis else {
                panic!("a pattern in space lies about a line")
            };
            let [from, to] = line(s, *axis).expect("a pattern in space lies about a line");
            let along = (to - from).normalized().expect("a line has a length");
            let angle = match turn {
                None => TAU * f64::from(steps.first) / f64::from(*count),
                Some(turn) => {
                    let [center, start, mid, end] = arc(s, turn.step).expect("the step about a line is an arc");
                    let foot = start.nearest_on_line(from, along);
                    assert!(
                        center.dist(foot) <= OFF,
                        "the centre of a step is across from its start"
                    );
                    // From the start to the middle and as far again, which is less than a full turn.
                    let half = (start - foot).angle_about(mid - foot, along);
                    let turned = Transform::from_rotation_about(from, along, 2.0 * half).apply_point(start);
                    assert!(turned.dist(end) <= OFF, "the middle of a step halves it");
                    2.0 * half * share(steps.first, turn.spacing, *count)
                }
            };
            Transform::from_rotation_about(from, along, angle)
        }
        PatternLayout::Along(along) => motion_along(s, along, steps.first),
    }
}

/// The points of a path that share in how far an instance on it lies beside its place: those of the piece of a cubic it
/// is on.
const PATH_POINTS: f64 = 4.0;

/// Checks a sketch as it stands: every relation holds, every arc is one, every curve is a curve, a name is that of one
/// object, and a file with its content gives the same sketch.
fn assert_sound(s: &Sketch, case: &str) {
    for (_, c) in s.constraints() {
        if let Some(off) = off(s, &c.constraint) {
            assert!(off <= OFF, "{case}: {:?} {:?} is {off} off", c.name, c.constraint);
        }
    }
    for (id, e) in s.entities() {
        // An arc of an instance is the one it repeats, moved, which its points say below. Its plane would be known from
        // them only with the lever of a flat arc, its radius over its height.
        if let EntityGeometry::Arc(a) = &e.geometry
            && e.instance.is_none()
        {
            let of = arc(s, id).expect("an arc");
            let beside = from_arc(place(s, a.end), of);
            assert!(beside <= OFF, "{case}: the end of {:?} is {beside} off", e.name);
            let radius = of[1].dist(of[0]);
            assert!(
                (of[2].dist(of[0]) - radius).abs() <= OFF,
                "{case}: the middle of {:?}",
                e.name
            );
        }
        if is_curve(&e.geometry) {
            let curve = s.entity_curve(id);
            assert!(
                matches!(curve, Ok(Some(_))),
                "{case}: {:?} is no curve: {curve:?}",
                e.name
            );
        }
    }
    let mut motions: BTreeMap<_, Transform> = BTreeMap::new();
    for (id, p) in s.points() {
        let Some(instance) = p.instance else { continue };
        let motion = motions
            .entry((instance.pattern, instance.steps))
            .or_insert_with(|| motion_of(s, &s.pattern(instance.pattern).layout, instance.steps));
        let expected = motion.apply_point(place(s, instance.of));
        let beside = place(s, id).dist(expected);
        // In a sharp bend of a path an instance turns far with the points of the path, which are known to the target
        // of a solve alone where the path is an instance itself: as far as it does so much further along.
        let turned = match &s.pattern(instance.pattern).layout {
            PatternLayout::Along(along) if beside > OFF => {
                let further = motion_further_along(s, along, instance.steps.first, CONSTRAINT_TARGET);
                further.apply_point(place(s, instance.of)).dist(expected)
            }
            _ => 0.0,
        };
        assert!(
            beside <= OFF + PATH_POINTS * turned,
            "{case}: {:?} is {beside} beside its place in the instance",
            p.name
        );
    }
    let content = s.content();
    let points = s.points().map(|(_, p)| &p.name);
    let names: Vec<&Name> = points.chain(s.entities().map(|(_, e)| &e.name)).collect();
    assert_eq!(
        names.iter().collect::<BTreeSet<_>>().len(),
        names.len(),
        "{case}: a name twice"
    );
    let read = Sketch::from_content(s.name().clone(), *s.frame(), content.clone());
    let read = read.unwrap_or_else(|e| panic!("{case}: the file does not open: {e:?}"));
    assert_eq!(read.content(), content, "{case}: the file");
}

/// Checks a step of a drag from `before` to `after`: the point it holds is no farther from the pointer, which is at
/// `to` and looks along `sight`, than it was, as the user sees it and, by its lower weight, in depth.
fn assert_follows(before: &Sketch, after: &Sketch, held: &Name, to: Vec3, sight: Vec3) {
    let beside = |s: &Sketch| {
        let off = place(s, s.point_id(held).expect("a point of the sketch")) - to;
        let (across, depth) = (off.cross(sight).length(), off.dot(sight));
        sqrt(across * across + DEPTH_WEIGHT / DRAG_WEIGHT * depth * depth)
    };
    let (was, is) = (beside(before), beside(after));
    assert!(is <= was + OFF, "{held:?} is {is} from the pointer, {was} before");
}

/// At how many places along a curve a cut is checked.
const PLACES: u32 = 12;

/// Checks a cut from `before` to `after`: no point the sketch keeps moves but those of instances along the curve, and
/// what is left of the curve lies where it did, all of it after a split. After an extension that is what was there, on
/// what is there now, unless something else is on the end.
fn assert_cut(before: &Sketch, after: &Sketch, edit: &SketchEdit, case: &str) {
    let (SketchEdit::Split { entity, .. } | SketchEdit::Trim { entity, .. } | SketchEdit::Extend { entity, .. }) = edit
    else {
        return;
    };
    let SketchRef::Name(name) = entity else {
        panic!("{case}: what is cut was there")
    };
    let extended = match edit {
        SketchEdit::Extend {
            end: SketchRef::Name(end),
            ..
        } => Some(end),
        _ => None,
    };
    let was = before.entity_id(name).expect("what is cut was there");
    // The curve and its instances, those of instances among them.
    let mut shown = vec![was];
    let mut next = 0;
    while let Some(&one) = shown.get(next) {
        next += 1;
        shown.extend(
            before
                .instances_of_entity(one)
                .into_iter()
                .map(|(instance, _)| instance),
        );
    }
    // What the curve or a point of it is held by, there or in an instance, e.g. its length, does not let it go on
    // alone. An instance that was cut is an entity of the user, and its ends still repeat those of the curve.
    let ends: Vec<SketchPointId> = before.entity(was).geometry.points();
    let ends: Vec<SketchPointId> = ends.into_iter().map(|p| before.root_of(p)).collect();
    let is_held = extended.is_some()
        && (shown.iter().any(|&one| !before.constraints_on_entity(one).is_empty())
            || before.points().any(|(p, _)| {
                let on_it = before.entities_on_point(p);
                let is_bound = |&e: &EntityId| !before.constraints_on_entity(e).is_empty();
                ends.contains(&before.root_of(p))
                    && (!before.constraints_on_point(p).is_empty() || on_it.len() > 1 || on_it.iter().any(is_bound))
            }));
    if is_held || takes_others_with_a_path(before, after) {
        return;
    }
    // The derivative by the parameter of a piece is less than that of the whole, so a handle goes along its leg towards
    // the end it is the handle of, and in an instance likewise.
    let legs_of = |&one: &EntityId| -> Vec<(Name, [Vec3; 2])> {
        let EntityGeometry::InterpolatingSpline(spline) = &before.entity(one).geometry else {
            return Vec::new();
        };
        let ends = [spline.points.first(), spline.points.last()].into_iter();
        let legs = ends
            .zip(spline.handles())
            .filter_map(|(end, handle)| Some((*end?, *handle?)));
        legs.map(|(end, handle)| {
            (
                before.point(handle).name.clone(),
                [end, handle].map(|p| place(before, p)),
            )
        })
        .collect()
    };
    let handles: Vec<(Name, [Vec3; 2])> = shown.iter().flat_map(legs_of).collect();
    let is_shortened = |name: &Name, at: Vec3| {
        handles.iter().any(|(handle, [end, was])| {
            let share = at.dist(*end) / was.dist(*end);
            handle == name && share < 1.0 && at.dist(*end + (*was - *end) * share) <= OFF
        })
    };
    // The images of an end that is extended go with it.
    let goes = |p: SketchPointId| extended.is_some_and(|end| before.point(before.root_of(p)).name == *end);
    for (_, p) in before
        .points()
        .filter(|&(id, _)| !goes(id) && !goes_with_a_path(before, after, id))
    {
        let Ok(id) = after.point_id(&p.name) else { continue };
        let moved = place(after, id).dist(p.position);
        // The middle of an arc goes to the middle of what it is after.
        let is_middle = extended.is_some()
            && after
                .entities()
                .any(|(_, e)| matches!(&e.geometry, EntityGeometry::Arc(a) if a.mid == id));
        // Where a line touches an arc, a point on both slides along them by the root of the resolution.
        let is_on_two = before
            .constraints_on_point(before.point_id(&p.name).expect("it was there"))
            .len()
            > 1;
        let most = if is_on_two { TOUCH } else { OFF };
        let at = place(after, id);
        assert!(
            moved <= most || is_middle || is_shortened(&p.name, at),
            "{case}: {:?} moved by {moved}",
            p.name
        );
    }
    let places = |s: &Sketch, id: EntityId| -> Vec<Vec3> {
        let curve = s.entity_curve(id).expect("a curve").expect("a curve");
        let share = |k: u32| f64::from(k) / f64::from(PLACES);
        (0..=PLACES)
            .map(|k| curve.curve.eval(curve.t0 + (curve.t1 - curve.t0) * share(k)))
            .collect()
    };
    let distance = |s: &Sketch, ids: &[EntityId], p: Vec3| {
        let one = |&id: &EntityId| {
            let curve = s.entity_curve(id).expect("a curve").expect("a curve");
            curve.curve.project(p, curve.t0, curve.t1).1
        };
        ids.iter().map(one).fold(f64::INFINITY, f64::min)
    };
    // An instance that is extended becomes an entity of the user under a new name.
    let stayed = extended.and_then(|_| after.entity_id(name).ok());
    let now: Vec<EntityId> = match stayed {
        Some(id) => vec![id],
        None => {
            // What a cut of a seed makes in the instances lies there.
            let is_piece = |e: &Entity| before.entity_id(&e.name).is_err() && e.instance.is_none();
            // The legs a piece of a spline gets are no pieces.
            let same = |g: &Geometry| std::mem::discriminant(g) == std::mem::discriminant(&before.entity(was).geometry);
            let pieces = after.entities().filter(|(_, e)| is_piece(e) && same(&e.geometry));
            pieces.map(|(id, _)| id).collect()
        }
    };
    let beside = |from: &Sketch, ids: &[EntityId], onto: &Sketch, on: &[EntityId]| {
        let all = ids.iter().flat_map(|&id| places(from, id));
        all.map(|p| distance(onto, on, p)).fold(0.0, f64::max)
    };
    if extended.is_none() {
        let off = beside(after, &now, before, &[was]);
        assert!(off <= OFF, "{case}: a piece lies {off} beside the curve");
    }
    if !matches!(edit, SketchEdit::Trim { .. }) {
        let off = beside(before, &[was], after, &now);
        assert!(off <= OFF, "{case}: the curve lies {off} beside what is left");
    }
}

/// The pattern an act dissolves.
fn dissolved_by(s: &Sketch, act: &Act) -> Option<PatternId> {
    let Act::Edit(edits) = act else { return None };
    match edits.as_slice() {
        [
            SketchEdit::DissolvePattern {
                pattern: SketchRef::Name(name),
            },
        ] => s.patterns().find(|(_, p)| p.name == *name).map(|(id, _)| id),
        _ => None,
    }
}

/// Plays the sequence `sequence` and checks every sketch it comes to. Returns how many of its acts were done and how
/// many refused.
fn play(sequence: u64) -> (u32, u32) {
    let (mut done, mut refused) = (0, 0);
    let mut hand = Hand {
        random: SplitMix64::new(sequence),
    };
    let mut s = Sketch::new_spatial(sketch_name(), ground());
    for step in 0..ACTS {
        let act = if step < DRAWN_FIRST {
            Some(Act::Edit(hand.draw(&s)))
        } else {
            hand.any(&s)
        };
        let Some(act) = act else { continue };
        let case = format!("sequence {sequence}, act {step}, {act:?}");
        let doing = Doing(&case);
        let after = act.apply(&s);
        match (&after, act.apply(&s)) {
            (Ok(a), Ok(b)) => assert_eq!(a.content(), b.content(), "{case}: the same act twice"),
            (Err(a), Err(b)) => assert_eq!(*a, b, "{case}: the same refusal twice"),
            (a, b) => panic!("{case}: {:?} once and {:?} again", a.is_ok(), b.is_ok()),
        }
        drop(doing);
        let after = match after {
            Ok(after) => after,
            Err(refusal) => {
                assert!(
                    !matches!(act, Act::Drag { .. }) && dissolved_by(&s, &act).is_none(),
                    "{case}: is refused: {refusal:?}"
                );
                if let Act::Edit(edits) = &act {
                    assert_no_cut_of_itself(edits, &refusal, &case);
                }
                refused += 1;
                continue;
            }
        };
        done += 1;
        if is_collapsed(&after) {
            break;
        }
        assert_sound(&after, &case);
        if let Act::Edit(edits) = &act
            && let Some(edit) = edits.last()
        {
            assert_cut(&s, &after, edit, &case);
        }
        if let Some(pattern) = dissolved_by(&s, &act) {
            assert_stays(&s, &after, pattern, OFF, &case);
        }
        s = after;
    }
    (done, refused)
}

#[test]
fn whatever_is_drawn_related_and_dragged_in_space_the_sketch_stays_sound() {
    let played = (0..SEQUENCES).map(play);
    let (done, refused) = played.fold((0, 0), |(done, refused), (d, r)| (done + d, refused + r));
    // Most of what is drawn at random can be done, so that the sequences test acts and not refusals.
    assert!(done > refused, "{done} acts done and {refused} refused");
}

/// The edit that draws an entity.
fn drawn(geometry: EntityGeometry<SketchRef>) -> SketchEdit {
    SketchEdit::AddEntity {
        geometry,
        construction: false,
    }
}

/// A 3D sketch with the edge on an arc taken from the model, and an arc of its own about the end of that, 240° of a
/// circle of the radius 8 across x. With the names of the end and of the arc.
fn arc_about_the_end_of_an_edge() -> (Sketch, Name, Name) {
    let convert = SketchEdit::AddDerivation {
        kind: DerivationKind::Convert,
        sources: vec![Reference::restore(EntityKind::Edge, model(2))],
        construction: false,
        derived: taken(2, &Lie::FIRST),
    };
    let s = Sketch::new_spatial(sketch_name(), ground());
    let (s, _) = s.edit(&[convert]).expect("an edge can be taken");
    let taken = s.entities().find_map(|(_, e)| match &e.geometry {
        EntityGeometry::Arc(arc) => Some(arc.end),
        _ => None,
    });
    let end = s.point(taken.expect("the edge is an arc")).clone();
    let around = |degrees: f64| {
        let angle = degrees.to_radians();
        SketchEdit::AddPoint {
            position: end.position + (Vec3::Y * cos(angle) + Vec3::Z * sin(angle)) * 8.0,
        }
    };
    let arc = drawn(EntityGeometry::Arc(ArcEntity {
        center: named(&end.name),
        start: created(0, 0),
        mid: created(1, 0),
        end: created(2, 0),
    }));
    let (s, made) = s
        .edit(&[around(-120.0), around(0.0), around(120.0), arc])
        .expect("an arc");
    let arc = made[3][0].clone();
    (s, end.name, arc)
}

#[test]
fn an_arc_stays_one_wherever_the_model_takes_its_centre() {
    // The centre leaves the circle and its plane by up to several radii, and the model turns as well.
    let (s, _, arc) = arc_about_the_end_of_an_edge();
    let chords = |s: &Sketch| {
        let arc = s.entity(s.entity_id(&arc).expect("the arc")).geometry.arc().clone();
        let [a, b, c] = [arc.start, arc.mid, arc.end].map(|p| place(s, p));
        [a.dist(b), b.dist(c), c.dist(a)]
    };
    let was = chords(&s);
    let away = Vec3::new(-0.35, -0.46, 0.81);
    for (turn, way) in [
        (0.0, 5.0),
        (0.0, 30.0),
        (-0.14, 5.0),
        (-0.14, 15.0),
        (0.5, 0.0),
        (0.5, 40.0),
    ] {
        for direction in [Vec3::X, away, Vec3::new(0.0, -0.6, 0.8), -Vec3::Y] {
            let lie = Lie {
                turn,
                shift: direction * way,
            };
            let moved = Act::Lie(lie).apply(&s).expect("nothing holds the arc but its centre");
            for (was, is) in was.into_iter().zip(chords(&moved)) {
                assert!(is > 0.3 * was, "{lie:?}: {is} is left of a chord of {was}");
            }
        }
    }
}

#[test]
fn a_drag_moves_no_point_of_the_model() {
    // A line from the end of an edge to a rounded corner, pulled as a whole far beyond the corner, which turns the
    // corner over: wherever the solve starts again, the end of the edge stays.
    let (s, end, _) = arc_about_the_end_of_an_edge();
    let position = |s: &Sketch| s.point(s.point_id(&end).expect("the end of the edge")).position;
    let was = position(&s);
    let at = |x: f64, y: f64, z: f64| SketchEdit::AddPoint {
        position: was + Vec3::new(x, y, z),
    };
    let line = |start, end| drawn(EntityGeometry::Line(LineEntity { start, end }));
    let edits = [
        at(30.0, 0.0, 6.0),
        at(30.0, 25.0, 0.0),
        line(named(&end), created(0, 0)),
        line(created(0, 0), created(1, 0)),
        SketchEdit::Fillet {
            corner: created(0, 0),
            radius: 6.0,
        },
    ];
    let (s, made) = s.edit(&edits).expect("a rounded corner");
    let grab = was + Vec3::new(10.0, 0.0, 2.0);
    for k in 0..12 {
        let angle = TAU * f64::from(k) / 12.0;
        let to = grab + (Vec3::X * cos(angle) + Vec3::Y * sin(angle)) * 60.0;
        let pulls = s.entity_pulls(&made[2][0], grab, to).expect("a line can be pulled");
        let dragged = s.drag_pulls(&pulls).expect("the corner is free");
        let is = position(&dragged);
        assert!(
            is.dist(was) < OFF,
            "direction {k}: the end of the edge went from {was:?} to {is:?}"
        );
    }
}

#[test]
fn an_arc_that_could_only_come_to_nothing_is_refused_in_space() {
    // A line that touches the arc at its start, and the end of the arc in the middle of that line: on no circle.
    let s = Sketch::new_spatial(sketch_name(), ground());
    let at = |x: f64, y: f64, z: f64| SketchEdit::AddPoint {
        position: Vec3::new(x, y, z),
    };
    let relation = |relation| SketchEdit::AddConstraint {
        constraint: Constraint::Geometric(relation),
    };
    let edits = [
        at(40.0, 15.0, 5.0),
        at(0.0, 15.0, 5.0),
        at(28.0, -23.0, 5.0),
        at(75.0, -4.0, 5.0),
        at(0.0, 3.0, 5.0),
        drawn(EntityGeometry::Arc(ArcEntity {
            center: created(0, 0),
            start: created(1, 0),
            mid: created(2, 0),
            end: created(3, 0),
        })),
        drawn(EntityGeometry::Line(LineEntity {
            start: created(4, 0),
            end: created(1, 0),
        })),
        relation(G::Tangent {
            curve_a: created(5, 0),
            curve_b: created(6, 0),
        }),
    ];
    let (s, made) = s.edit(&edits).expect("a line that touches an arc");
    let refused = s.edit(&[relation(G::Midpoint {
        point: named(&made[3][0]),
        curve: named(&made[6][0]),
    })]);
    assert!(
        matches!(
            refused,
            Err(SketchError::Degenerate(_) | SketchError::Overconstrained(_))
        ),
        "{:?}",
        refused.map(|(s, _)| s.content())
    );
}

/// Plays the sequences the variable `PM_SEQUENCES` names, e.g. `PM_SEQUENCES=60..5000`, and names every one that fails
/// with its message.
#[test]
#[ignore = "a long run after a change of the solver or of a tool, not one of every build"]
fn many_spatial_sequences_are_told() {
    let mut failed = Vec::new();
    let (mut done, mut refused) = (0, 0);
    for sequence in chosen() {
        match std::panic::catch_unwind(|| play(sequence)) {
            Ok((d, r)) => (done, refused) = (done + d, refused + r),
            Err(_) => failed.push(sequence),
        }
    }
    assert!(failed.is_empty(), "{done} done, {refused} refused, failed: {failed:?}");
    println!("{done} done, {refused} refused");
}
