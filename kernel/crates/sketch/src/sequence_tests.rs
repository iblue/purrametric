//! Random sequences of edits with the tools that cut corners, mirror and repeat entities, in between what a user does
//! to a sketch anyway: drawing, relating, dimensioning, driving dimensions by a variable, dragging, trimming, removing.
//! After every edit the sketch is measured from the places of its points alone, without the equations the solver uses.
//! A sequence depends on its number only, so that one that fails is found again. Every build runs the first ones, and
//! [`many_sequences_are_told`] any others.

use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;
use std::fmt::{Display, Formatter};
use std::ops::Range;

use pm_expression::{Expression, Quantity, Value};
use pm_geometry::{CubicEnds, CurveEval};
use pm_naming::Name;
use pm_numerics::{
    CONSTRAINT_RESOLUTION, LINEAR_RESOLUTION, Motion2, SplitMix64, Vec2, Vec3, atan2, second_order_reach, sin_cos, sqrt,
};

use crate::chamfer::ChamferSize;
use crate::conic_tests::{Implicit, apart_in_curvature, placed};
use crate::conics_put_back::PutBack;
use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::count_tests::{other_counts, recounted};
use crate::dissolve_tests::assert_stays;
use crate::edit::{SketchEdit, SketchRef, SplitPlace};
use crate::entity::{CircleEntity, EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::own_offset_tests::assert_follows;
use crate::pattern::{
    AngularStep, CurveDirection, CurveSpacing, LinearStep, PatternAngle, PatternAxis, PatternDirection, PatternLayout,
    PatternSpec, Spacing, StepSpec,
};
use crate::runs_on::Among;
use crate::shape::Shape;
use crate::sketch::Sketch;
use crate::solve::{Diagnosis, solve};
use crate::test_support::{
    assert_no_cut_of_itself, created, empty, goes_with_a_path, motion_along, named, spline_edits,
    takes_others_with_a_path,
};

/// How many sequences run: enough for every edit with every other, and few enough for a test of every build.
const SEQUENCES: u64 = 80;

/// How many sequences with offsets of entities of the sketch run: half as many, as each of their solves computes the
/// parallels and takes twice as long.
const WITH_OFFSETS: u64 = SEQUENCES / 2;

/// The variable of the environment that names the sequences to tell, as `first..end`.
const CHOSEN: &str = "PM_SEQUENCES";

/// The sequences [`CHOSEN`] names.
pub(crate) fn chosen() -> Range<u64> {
    let chosen = std::env::var(CHOSEN).unwrap_or_else(|_| panic!("{CHOSEN}=first..end"));
    let ends = chosen
        .split_once("..")
        .and_then(|(first, end)| Some(first.parse().ok()?..end.parse().ok()?));
    ends.unwrap_or_else(|| panic!("{CHOSEN} is `first..end`, got {chosen}"))
}

/// The edits of a sequence: with fewer the images and instances of what is an image or an instance itself are rare,
/// with more a sketch is so constrained that most edits are refused.
const EDITS: u32 = 25;

/// The first edits of a sequence draw, so that there is something to edit.
const DRAWN_FIRST: u32 = 3;

/// The side of the square the sketches are drawn in, in mm.
const PAPER: f64 = 100.0;

/// How far a place may be off, in mm: five linear resolutions, because a solve ends within one per equation and a
/// place measured here depends on a few. That is as well how far a point may move that a cut corner or a pattern leaves
/// alone: what the edit adds holds where it is put, but the solve takes back what the one before it has left.
const OFF: f64 = 5.0 * LINEAR_RESOLUTION;

/// How far a mirror may move a point, in mm. It holds a point on its line that lies there within the linear resolution.
/// Where a curve touches the line at that point, the place along the line is open by the root of what is missing:
/// √(2 · 1e-5 · 45) for a radius as large as the sketches, 3e-2.
pub(crate) const STAYS_AT_A_TOUCH: f64 = 3e-2;

/// The steps of a drag, each solved from the one before it as while the pointer moves.
const DRAG_STEPS: u32 = 5;

/// What a user does to a sketch.
#[derive(Clone, Debug)]
pub(crate) enum Act {
    /// A batch of edits.
    Edit(SketchEdits),
    /// The point is pulled by the vector and let go.
    Drag(Name, Vec3),
    /// The variable that expressions of dimensions name becomes so many times what it was.
    Vary(f64),
    /// The variables that the numbers of instances of the pattern follow give it other numbers.
    Recount(Name, (u32, u32)),
}

/// A batch of edits.
pub(crate) type SketchEdits = Vec<SketchEdit>;

impl Act {
    /// The sketch after it.
    pub(crate) fn apply(&self, s: &Sketch) -> Result<Sketch, SketchError> {
        match self {
            Act::Edit(edits) => s.edit(edits).map(|(after, _)| after),
            Act::Drag(point, by) => {
                let from = s.point(s.point_id(point).expect("a point of the sketch")).position;
                let mut now = s.clone();
                for step in 1..=DRAG_STEPS {
                    now = now.drag(point, from + *by * (f64::from(step) / f64::from(DRAG_STEPS)))?;
                }
                now.edit(&[]).map(|(after, _)| after)
            }
            Act::Vary(factor) => {
                let driven = s.constraints().filter(|(_, c)| c.expression.is_some());
                let values: Vec<(Name, f64)> = driven
                    .filter_map(|(_, c)| Some((c.name.clone(), c.constraint.value()? * factor)))
                    .collect();
                let solved = s.with_values(&values)?.solve()?;
                solved.edit(&[]).map(|(after, _)| after)
            }
            Act::Recount(pattern, counts) => recounted(s, pattern, *counts),
        }
    }
}

/// Draws the acts of one sequence.
struct Hand {
    random: SplitMix64,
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

    /// A place on the paper, two times of three on a grid of ten by ten, so that things lie on each other.
    fn place(&mut self) -> Vec3 {
        let half = PAPER / 2.0;
        let (x, y) = (self.random.between(-half, half), self.random.between(-half, half));
        let snapped = |v: f64| (v / 10.0).round() * 10.0;
        if self.once_in(3) {
            Vec3::new(x, y, 0.0)
        } else {
            Vec3::new(snapped(x), snapped(y), 0.0)
        }
    }

    /// One of the entities that are `kind`, by name.
    fn entity(&mut self, s: &Sketch, kind: fn(&EntityGeometry<SketchPointId>) -> bool) -> Option<SketchRef> {
        let all: Vec<Name> = s
            .entities()
            .filter(|(_, e)| kind(&e.geometry))
            .map(|(_, e)| e.name.clone())
            .collect();
        self.of(&all).map(|name| named(&name))
    }

    /// Up to `most` entities, one possibly named twice; none of a sketch without any.
    fn entities(&mut self, s: &Sketch, most: usize) -> Option<Vec<SketchRef>> {
        let count = 1 + self.below(most);
        (0..count).map(|_| self.entity(s, |_| true)).collect()
    }

    /// One of the points, by name.
    fn point(&mut self, s: &Sketch) -> SketchRef {
        let all: Vec<Name> = s.points().map(|(_, p)| p.name.clone()).collect();
        named(&self.of(&all).expect("the origin"))
    }

    /// A point to draw from: one of the sketch, or a new one.
    fn end(&mut self, s: &Sketch, edits: &mut SketchEdits) -> SketchRef {
        if self.once_in(3) {
            return self.point(s);
        }
        edits.push(SketchEdit::AddPoint { position: self.place() });
        created(edits.len() - 1, 0)
    }

    /// Lines one after the other, a rectangle, an arc, a conic or a circle.
    fn draw(&mut self, s: &Sketch) -> SketchEdits {
        let mut edits = Vec::new();
        let construction = self.once_in(6);
        let drawn = match self.below(5) {
            0 => {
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
            1 => Shape::Rectangle {
                first: self.end(s, &mut edits),
                opposite: self.end(s, &mut edits),
            },
            2 => Shape::ArcThrough {
                start: self.end(s, &mut edits),
                end: self.end(s, &mut edits),
                through: self.place(),
            },
            3 => {
                let (start, end, apex) = (
                    self.end(s, &mut edits),
                    self.end(s, &mut edits),
                    self.end(s, &mut edits),
                );
                let at = |r: &SketchRef| match r {
                    SketchRef::Created { edit, .. } => match edits[*edit] {
                        SketchEdit::AddPoint { position } => position,
                        _ => panic!("only points are made before a shape"),
                    },
                    SketchRef::Name(name) => s.point(s.point_id(name).expect("a point of the sketch")).position,
                    SketchRef::OnTurn { .. } => panic!("a flat sketch has one turn"),
                };
                let middle = (at(&start) + at(&end)) * 0.5;
                let shoulder = middle + (at(&apex) - middle) * self.random.between(0.05, 0.95);
                Shape::Conic {
                    start,
                    end,
                    apex,
                    shoulder,
                }
            }
            _ => {
                let circle = CircleEntity {
                    center: self.end(s, &mut edits),
                    radius: self.random.between(0.02, 0.3) * PAPER,
                };
                let geometry = EntityGeometry::Circle(circle);
                edits.push(SketchEdit::AddEntity { geometry, construction });
                return edits;
            }
        };
        edits.push(SketchEdit::AddShape {
            shape: drawn,
            construction,
        });
        edits
    }

    /// A relation between lines, points and curves, or a dimension of what is picked.
    fn relate(&mut self, s: &Sketch) -> Option<SketchEdit> {
        let is_line = |g: &EntityGeometry<SketchPointId>| matches!(g, EntityGeometry::Line(_));
        let is_line_or_conic =
            |g: &EntityGeometry<SketchPointId>| matches!(g, EntityGeometry::Line(_) | EntityGeometry::Conic(_));
        let is_line_or_round = |g: &EntityGeometry<SketchPointId>| {
            matches!(
                g,
                EntityGeometry::Line(_) | EntityGeometry::Circle(_) | EntityGeometry::Arc(_)
            )
        };
        let relation = match self.below(12) {
            0 => G::HorizontalLine {
                line: self.entity(s, is_line)?,
            },
            1 => G::VerticalLine {
                line: self.entity(s, is_line)?,
            },
            2 => G::Perpendicular {
                curve_a: self.entity(s, is_line)?,
                curve_b: self.entity(s, is_line_or_round)?,
            },
            3 => G::EqualLength {
                line_a: self.entity(s, is_line)?,
                line_b: self.entity(s, is_line)?,
            },
            4 => G::PointOnCurve {
                point: self.point(s),
                curve: self.entity(s, is_line_or_conic)?,
            },
            5 => G::Midpoint {
                point: self.point(s),
                curve: self.entity(s, is_line)?,
            },
            6 => G::Symmetric {
                a: self.point(s),
                b: self.point(s),
                line: self.entity(s, is_line)?,
            },
            7 | 8 => self.smooth(s)?,
            _ => {
                let picks: Vec<Name> = s
                    .entities()
                    .map(|(_, e)| e.name.clone())
                    .chain(s.points().map(|(_, p)| p.name.clone()))
                    .collect();
                let picks = [self.of(&picks)?, self.of(&picks)?];
                let candidates = s.dimension_candidates(&picks).ok()?;
                let constraint = self.of(&candidates)?.constraint.map(named, named);
                return Some(SketchEdit::AddConstraint { constraint });
            }
        };
        let constraint = Constraint::Geometric(relation);
        Some(SketchEdit::AddConstraint { constraint })
    }

    /// A conic that runs on smoothly into what ends where it ends: tangent, in its curvature or in the change of that.
    fn smooth(&mut self, s: &Sketch) -> Option<G<SketchRef, SketchRef>> {
        let ends = |e: EntityId| s.entity(e).geometry.ends().map(|(a, b)| [a, b]);
        let conics = s
            .entities()
            .filter(|(_, e)| matches!(e.geometry, EntityGeometry::Conic(_)));
        let pairs: Vec<(EntityId, EntityId)> = conics
            .flat_map(|(conic, _)| {
                let own = ends(conic).expect("a conic is open");
                let meets = move |e: EntityId| ends(e).is_some_and(|other| other.iter().any(|p| own.contains(p)));
                let others = s.entities().map(|(e, _)| e).filter(move |&e| e != conic && meets(e));
                others.map(move |other| (conic, other))
            })
            .collect();
        let (conic, other) = self.of(&pairs)?;
        let (curve_a, curve_b) = (named(&s.entity(conic).name), named(&s.entity(other).name));
        Some(match self.below(4) {
            0 => G::CurvatureContinuous { curve_a, curve_b },
            1 => G::G3 { curve_a, curve_b },
            _ => G::Tangent { curve_a, curve_b },
        })
    }

    /// Another value for one of the dimensions.
    fn value(&mut self, s: &Sketch) -> Option<SketchEdit> {
        let all: Vec<(Name, f64)> = s
            .constraints()
            .filter_map(|(_, c)| Some((c.name.clone(), c.constraint.value()?)))
            .collect();
        let (name, value) = self.of(&all)?;
        Some(SketchEdit::SetValue {
            constraint: named(&name),
            value: value * self.random.between(0.7, 1.4),
        })
    }

    /// A chamfer or a fillet of a corner of two lines, at times larger than one of them.
    fn cut_corner(&mut self, s: &Sketch) -> Option<SketchEdit> {
        // Only of corners at which nothing but two lines ends: an arc that loses its middle there gains freedom.
        let at = |p: SketchPointId| -> Vec<EntityId> {
            let there = s.entities().filter(|(_, e)| e.geometry.points().contains(&p));
            let lines = there.map(|(id, e)| (id, matches!(e.geometry, EntityGeometry::Line(_))));
            lines
                .map(|(id, is_line)| is_line.then_some(id))
                .collect::<Option<_>>()
                .unwrap_or_default()
        };
        let corners: Vec<(Name, Vec<EntityId>)> = s
            .points()
            .map(|(id, p)| (p.name.clone(), at(id)))
            .filter(|(_, lines)| lines.len() == 2)
            .collect();
        let (corner, lines) = self.of(&corners)?;
        let first = lines[self.below(2)];
        let (a, b) = s.entity(first).geometry.ends().expect("a line has two ends");
        let distance = self.random.between(0.05, 1.2) * apart(place(s, a), place(s, b));
        let size = match self.below(4) {
            0 => {
                return Some(SketchEdit::Fillet {
                    corner: named(&corner),
                    radius: distance / 2.0,
                });
            }
            1 => ChamferSize::Equal { distance },
            2 => ChamferSize::Distances {
                first: distance,
                second: self.random.between(0.5, 1.5) * distance,
            },
            _ => ChamferSize::DistanceAngle {
                distance,
                angle: self.random.between(0.05, 2.5),
            },
        };
        Some(SketchEdit::Chamfer {
            corner: named(&corner),
            first: named(&s.entity(first).name),
            size,
        })
    }

    /// What a step spans.
    fn spacing(&mut self) -> Spacing {
        if self.once_in(2) { Spacing::Step } else { Spacing::Whole }
    }

    /// A direction of a linear pattern, with the step it has if `kept`.
    fn direction(&mut self, kept: bool) -> PatternDirection<SketchRef> {
        let new = LinearStep {
            along: None,
            reverse: self.once_in(3),
            distance: self.random.between(0.05, 0.8) * PAPER,
        };
        PatternDirection {
            step: if kept { StepSpec::Kept } else { StepSpec::New(new) },
            spacing: self.spacing(),
            count: 1 + self.below(4) as u32,
        }
    }

    /// A pattern, linear or about a point.
    fn pattern(&mut self, s: &Sketch) -> Option<SketchEdit> {
        let seeds = self.entities(s, 4)?;
        let layout = if self.once_in(3) {
            self.along(s)?
        } else if self.once_in(2) {
            PatternSpec::Linear {
                first: self.direction(false),
                second: self.once_in(3).then(|| self.direction(false)),
            }
        } else {
            let step = AngularStep {
                reverse: self.once_in(3),
                angle: self.random.between(0.05, 4.0),
            };
            let turn = PatternAngle {
                step: StepSpec::New(step),
                spacing: self.spacing(),
            };
            PatternSpec::Circular {
                axis: PatternAxis::Center(self.point(s)),
                count: 1 + self.below(6) as u32,
                turn: self.once_in(2).then_some(turn),
            }
        };
        Some(SketchEdit::AddPattern {
            seeds,
            layout,
            expressions: Default::default(),
            skipped: if self.once_in(3) { vec![(2, 1)] } else { Vec::new() },
        })
    }

    /// A layout along one of the entities.
    fn along(&mut self, s: &Sketch) -> Option<PatternSpec<SketchRef, SketchRef>> {
        Some(PatternSpec::Along(CurveDirection {
            path: self.entity(s, |_| true)?,
            count: 1 + self.below(6) as u32,
            spacing: match self.once_in(2) {
                true => CurveSpacing::Even,
                false => CurveSpacing::Distance(self.random.between(0.05, 0.6) * PAPER),
            },
            reverse: self.once_in(2),
            turned: self.once_in(2),
        }))
    }

    /// Another number of instances for one of the linear patterns, or another way along a curve for one of those along
    /// one, and what it skips.
    fn change_pattern(&mut self, s: &Sketch) -> Option<SketchEdit> {
        let all: Vec<_> = s
            .patterns()
            .filter(|(_, p)| !matches!(p.layout, PatternLayout::Circular { .. }))
            .map(|(id, _)| id)
            .collect();
        let pattern = s.pattern(self.of(&all)?);
        let two = pattern.layout.steps().count() > 1;
        let layout = if let PatternLayout::Along(_) = pattern.layout {
            self.along(s)?
        } else {
            PatternSpec::Linear {
                first: self.direction(true),
                second: two.then(|| self.direction(true)),
            }
        };
        Some(SketchEdit::SetPattern {
            pattern: named(&pattern.name),
            seeds: pattern.seeds.iter().map(|&e| named(&s.entity(e).name)).collect(),
            layout,
            expressions: Default::default(),
            skipped: if self.once_in(3) { vec![(3, 1)] } else { Vec::new() },
        })
    }

    /// Cuts something off an entity at a random place of it, or splits it there.
    fn cut(&mut self, s: &Sketch) -> Option<SketchEdit> {
        let all: Vec<EntityId> = s.entities().map(|(id, _)| id).collect();
        let id = self.of(&all)?;
        let curve = s.entity_curve(id).ok()??;
        let pick = curve.curve.eval(self.random.between(curve.t0, curve.t1));
        let entity = named(&s.entity(id).name);
        Some(if self.once_in(2) {
            SketchEdit::Trim { entity, pick }
        } else {
            let at = SplitPlace::Nearest(pick);
            SketchEdit::Split { entity, at }
        })
    }

    /// An expression for a dimension, or another value of its variable.
    fn drive(&mut self, s: &Sketch) -> Option<Act> {
        if s.constraints().any(|(_, c)| c.expression.is_some()) && self.once_in(2) {
            return Some(Act::Vary(self.random.between(0.6, 1.6)));
        }
        let quantity = |c: &Constraint<SketchPointId, EntityId>| match c {
            Constraint::Value(V::ArcAngle { .. } | V::Angle { .. }) => Some(Quantity::Angle),
            Constraint::Value(
                V::PointPointDistance { .. }
                | V::PointLineDistance { .. }
                | V::LineLineDistance { .. }
                | V::Radius { .. }
                | V::Diameter { .. },
            ) => Some(Quantity::Length),
            _ => None,
        };
        let all: Vec<(Name, f64, Quantity)> = s
            .constraints()
            .filter_map(|(_, c)| Some((c.name.clone(), c.constraint.value()?, quantity(&c.constraint)?)))
            .collect();
        let (name, value, quantity) = self.of(&all)?;
        // An expression gives an angle in degrees, and a dimension holds it in radians.
        let value = match quantity {
            Quantity::Angle => value.to_degrees(),
            _ => value,
        };
        Some(Act::Edit(vec![SketchEdit::SetExpression {
            constraint: named(&name),
            expression: Some(Expression::parse("=v").expect("the name of a variable")),
            value: Value { value, quantity },
        }]))
    }

    /// A chamfer larger than a side of its corner that has a dimension; the dimension where no side has one yet.
    fn cut_too_much(&mut self, s: &Sketch) -> Option<Act> {
        let sides: Vec<(EntityId, SketchPointId, SketchPointId)> = s
            .entities()
            .filter_map(|(id, e)| match &e.geometry {
                EntityGeometry::Line(l) => Some((id, l.start, l.end)),
                _ => None,
            })
            .collect();
        let is_dimensioned = |&(_, start, end): &(EntityId, SketchPointId, SketchPointId)| {
            s.constraints().any(|(_, c)| match c.constraint {
                Constraint::Value(V::PointPointDistance { a, b, .. }) => {
                    (a, b) == (start, end) || (b, a) == (start, end)
                }
                _ => false,
            })
        };
        let dimensioned: Vec<_> = sides.iter().copied().filter(is_dimensioned).collect();
        let point = |p: SketchPointId| named(&s.point(p).name);
        Some(Act::Edit(vec![match self.of(&dimensioned) {
            Some((side, start, end)) => SketchEdit::Chamfer {
                corner: point(if self.once_in(2) { start } else { end }),
                first: named(&s.entity(side).name),
                size: ChamferSize::Equal {
                    distance: self.random.between(0.9, 1.5) * apart(place(s, start), place(s, end)),
                },
            },
            None => {
                let (_, start, end) = self.of(&sides)?;
                SketchEdit::AddConstraint {
                    constraint: Constraint::Value(V::PointPointDistance {
                        a: point(start),
                        b: point(end),
                        value: apart(place(s, start), place(s, end)),
                    }),
                }
            }
        }]))
    }

    /// An offset of entities of the sketch, once in three of a spline drawn for it, another distance for one, its link
    /// broken or the offset removed; none if the sketch has not what it needs.
    fn offset(&mut self, s: &Sketch) -> Option<Act> {
        let offsets = s.derivations().filter(|(_, d)| !d.own.is_empty());
        let offsets: Vec<Name> = offsets.map(|(_, d)| d.name.clone()).collect();
        let distance = self.random.between(0.01, 0.08) * PAPER * if self.once_in(2) { 1.0 } else { -1.0 };
        let edits = match self.below(8) {
            0..3 if self.once_in(3) => {
                let points: Vec<(f64, f64)> = (0..4).map(|_| self.place()).map(|p| (p.x, p.y)).collect();
                let mut edits = spline_edits(0, &points, CubicEnds::Open([None, None]));
                edits.push(SketchEdit::OffsetEntities {
                    sources: vec![created(points.len(), 0)],
                    distance,
                    construction: false,
                });
                edits
            }
            0..4 => {
                let mut sources: Vec<SketchRef> = Vec::new();
                for source in self.entities(s, 4)? {
                    if !sources.contains(&source) {
                        sources.push(source);
                    }
                }
                vec![SketchEdit::OffsetEntities {
                    sources,
                    distance,
                    construction: false,
                }]
            }
            4 | 5 => vec![SketchEdit::SetOffsetDistance {
                offset: named(&self.of(&offsets)?),
                distance,
            }],
            6 => vec![SketchEdit::HoldDerivation {
                derivation: named(&self.of(&offsets)?),
            }],
            _ => vec![SketchEdit::RemoveDerivation {
                derivation: named(&self.of(&offsets)?),
            }],
        };
        Some(Act::Edit(edits))
    }

    /// Any of these; none if the sketch has not what it needs.
    fn any(&mut self, s: &Sketch) -> Option<Act> {
        if self.once_in(8) {
            return if self.once_in(3) {
                self.cut_too_much(s)
            } else {
                self.drive(s)
            };
        }
        let is_line = |g: &EntityGeometry<SketchPointId>| matches!(g, EntityGeometry::Line(_));
        let edit = match self.below(17) {
            0 => return Some(Act::Edit(self.draw(s))),
            1..4 => self.relate(s)?,
            4 => self.value(s)?,
            5..8 => SketchEdit::Mirror {
                entities: self.entities(s, 4)?,
                line: self.entity(s, is_line)?,
            },
            8 | 9 => self.cut_corner(s)?,
            10 | 11 => self.pattern(s)?,
            12 if self.once_in(3) => {
                let all: Vec<Name> = s.patterns().map(|(_, p)| p.name.clone()).collect();
                SketchEdit::DissolvePattern {
                    pattern: named(&self.of(&all)?),
                }
            }
            12 if self.once_in(3) => {
                let all: Vec<Name> = s.patterns().map(|(_, p)| p.name.clone()).collect();
                let pattern = self.of(&all)?;
                let counts = other_counts(s, &pattern, [self.below(6), self.below(3)].map(|n| n as u32));
                return Some(Act::Recount(pattern, counts));
            }
            12 => self.change_pattern(s)?,
            13 => self.cut(s)?,
            14 => SketchEdit::RemoveEntity {
                entity: self.entity(s, |_| true)?,
            },
            15 => SketchEdit::MergePoints {
                keep: self.point(s),
                remove: self.point(s),
            },
            _ => {
                let free: Vec<Name> = s
                    .points()
                    .filter(|&(id, _)| id != s.origin())
                    .map(|(_, p)| p.name.clone())
                    .collect();
                let mut by = || self.random.between(-0.2, 0.2) * PAPER;
                let by = Vec3::new(by(), by(), 0.0);
                return Some(Act::Drag(self.of(&free)?, by));
            }
        };
        Some(Act::Edit(vec![edit]))
    }
}

/// Where a point lies in the plane of the sketch.
fn place(s: &Sketch, p: SketchPointId) -> Vec2 {
    s.point(p).position.xy()
}

/// The distance of two places.
fn apart(a: Vec2, b: Vec2) -> f64 {
    (a - b).length()
}

/// The ends of a line; none of another entity.
fn line(s: &Sketch, e: EntityId) -> Option<[Vec2; 2]> {
    match &s.entity(e).geometry {
        EntityGeometry::Line(l) => Some([place(s, l.start), place(s, l.end)]),
        _ => None,
    }
}

/// The centre and the radius of a circle or an arc; none of another entity.
fn round(s: &Sketch, e: EntityId) -> Option<(Vec2, f64)> {
    match &s.entity(e).geometry {
        EntityGeometry::Circle(c) => Some((place(s, c.center), c.radius)),
        EntityGeometry::Arc(a) => Some((place(s, a.center), apart(place(s, a.start), place(s, a.center)))),
        _ => None,
    }
}

/// The direction in which a curve leaves the end `at`, a unit vector; none of one that does not end there.
fn leaving(s: &Sketch, e: EntityId, at: SketchPointId) -> Option<Vec2> {
    let curve = s.entity_curve(e).ok()??;
    let along = match (curve.start == Some(at), curve.end == Some(at)) {
        (true, _) => curve.curve.derivative(curve.t0),
        (false, true) => -curve.curve.derivative(curve.t1),
        (false, false) => return None,
    };
    along.xy().normalized()
}

/// How far `p` lies from the line through two points.
fn from_line(p: Vec2, [a, b]: [Vec2; 2]) -> f64 {
    (p - a).cross(b - a).abs() / (b - a).length()
}

/// How far a constraint of the kinds the edits here make is off, in mm; none for another kind.
fn off(s: &Sketch, constraint: &Constraint<SketchPointId, EntityId>) -> Option<f64> {
    let p = |p: SketchPointId| place(s, p);
    let along = |e: EntityId| line(s, e).map(|[a, b]| b - a);
    Some(match *constraint {
        Constraint::Geometric(G::HorizontalLine { line }) => along(line)?.y.abs(),
        Constraint::Geometric(G::VerticalLine { line }) => along(line)?.x.abs(),
        Constraint::Geometric(G::Perpendicular { curve_a, curve_b }) => match round(s, curve_b) {
            // The straight line runs through the centre.
            Some((center, _)) => from_line(center, line(s, curve_a)?),
            None => {
                let (a, b) = (along(curve_a)?, along(curve_b)?);
                a.dot(b).abs() / a.length().max(b.length())
            }
        },
        Constraint::Geometric(G::EqualLength { line_a, line_b }) => {
            (along(line_a)?.length() - along(line_b)?.length()).abs()
        }
        Constraint::Geometric(G::EqualDistance { a, b, c, d }) => (apart(p(a), p(b)) - apart(p(c), p(d))).abs(),
        Constraint::Geometric(G::EqualRadius { a, b }) => (round(s, a)?.1 - round(s, b)?.1).abs(),
        Constraint::Geometric(G::Symmetric { a, b, line: axis }) => {
            let axis = line(s, axis)?;
            let along = axis[1] - axis[0];
            let foot = axis[0] + along * ((p(a) - axis[0]).dot(along) / along.dot(along));
            apart(foot + (foot - p(a)), p(b))
        }
        Constraint::Geometric(G::Midpoint { point, curve }) => {
            let [a, b] = line(s, curve)?;
            apart(p(point), (a + b) * 0.5)
        }
        Constraint::Geometric(G::PointOnCurve { point, curve }) => match (round(s, curve), &s.entity(curve).geometry) {
            (Some((center, radius)), _) => (apart(p(point), center) - radius).abs(),
            // On the whole conic, beyond its ends as well: to first order.
            (None, EntityGeometry::Conic(_)) => Implicit::of(s, curve).distance(p(point)),
            (None, _) => from_line(p(point), line(s, curve)?),
        },
        Constraint::Geometric(G::Tangent { curve_a, curve_b }) => {
            // Over the length of the shorter leg of a conic, along which its end is tangent.
            let legs = |e: EntityId| match &s.entity(e).geometry {
                EntityGeometry::Conic(c) => apart(p(c.start), p(c.apex)).min(apart(p(c.end), p(c.apex))),
                _ => f64::INFINITY,
            };
            let at = s.common_point(curve_a, curve_b)?;
            let (a, b) = (leaving(s, curve_a, at)?, leaving(s, curve_b, at)?);
            a.cross(b).abs() * legs(curve_a).min(legs(curve_b)).min(1.0)
        }
        Constraint::Geometric(G::CurvatureContinuous { curve_a, curve_b }) => {
            apart_in_curvature(s, [curve_a, curve_b], false)?
        }
        Constraint::Geometric(G::G3 { curve_a, curve_b }) => apart_in_curvature(s, [curve_a, curve_b], true)?,
        Constraint::Value(V::PointPointDistance { a, b, value }) => (apart(p(a), p(b)) - value).abs(),
        Constraint::Value(V::PointLineDistance { point, line: l, value }) => {
            (from_line(p(point), line(s, l)?) - value).abs()
        }
        Constraint::Value(V::Radius { circle, value }) => (round(s, circle)?.1 - value).abs(),
        Constraint::Value(V::ArcAngle { arc, value }) => {
            let EntityGeometry::Arc(ends) = &s.entity(arc).geometry else {
                return None;
            };
            // From the start to the middle and on to the end, each the shorter way.
            let [start, middle, end] = [ends.start, ends.mid, ends.end].map(|q| p(q) - p(ends.center));
            ((start.angle(middle) + middle.angle(end)).abs() - value).abs() * start.length()
        }
        Constraint::Value(V::Rho { conic, value }) => {
            let c = placed(s, conic);
            (c.fullness() - value).abs() * c.apex.dist((c.start + c.end) * 0.5)
        }
        Constraint::Value(V::Diameter { circle, value }) => (2.0 * round(s, circle)?.1 - value).abs(),
        _ => return None,
    })
}

/// The share of what a step spans that the instance `steps` steps from the seed lies at.
fn share(steps: u32, spacing: Spacing, count: u32) -> f64 {
    match spacing {
        Spacing::Step => f64::from(steps),
        // Of one instance alone the seed: 0 of anything.
        Spacing::Whole => f64::from(steps) / f64::from(count.max(2) - 1),
    }
}

/// How the instance `(i, j)` lies to the seed, the seed being (1, 1).
fn motion(s: &Sketch, layout: &PatternLayout<SketchPointId, EntityId>, (i, j): (u32, u32)) -> Motion2 {
    match layout {
        PatternLayout::Linear { first, second } => {
            let way = |d: &crate::pattern::LinearDirection<EntityId>, k: u32| {
                let [a, b] = line(s, d.step).expect("a step is a line");
                (b - a) * share(k - 1, d.spacing, d.count)
            };
            let second = second.as_ref().map_or(Vec2::ZERO, |d| way(d, j));
            Motion2::translation(way(first, i) + second)
        }
        PatternLayout::Circular {
            axis: PatternAxis::Line(_),
            ..
        } => panic!("a pattern of the plane lies about a point"),
        PatternLayout::Circular {
            axis: PatternAxis::Center(center),
            count,
            turn,
        } => {
            let angle = match turn {
                None => TAU * f64::from(i - 1) / f64::from(*count),
                Some(turn) => {
                    let EntityGeometry::Arc(a) = &s.entity(turn.step).geometry else {
                        panic!("the step about a point is an arc");
                    };
                    let [start, mid, end] = [a.start, a.mid, a.end].map(|q| place(s, q) - place(s, a.center));
                    // From the start to the middle and as far again, which is less than a full turn.
                    let half = atan2(start.cross(mid), start.dot(mid));
                    let (sin, cos) = sin_cos(2.0 * half);
                    let turned = Vec2::new(cos * start.x - sin * start.y, sin * start.x + cos * start.y);
                    assert!(apart(turned, end) < OFF, "the middle of a step halves it");
                    2.0 * half * share(i - 1, turn.spacing, *count)
                }
            };
            Motion2::rotation_about(place(s, *center), angle)
        }
        PatternLayout::Along(along) => {
            let motion = motion_along(s, along, i - 1);
            let x = motion.apply_vector(Vec3::X);
            Motion2::rotation_about(Vec2::ZERO, atan2(x.y, x.x))
                .then(&Motion2::translation(motion.apply_point(Vec3::ZERO).xy()))
        }
    }
}

/// Whether an entity has lost its size, which a solve can do to a line whose ends come to lie on each other. Nothing is
/// measured on such a sketch.
fn is_collapsed(s: &Sketch) -> bool {
    // A hundred resolutions: shorter, the direction of a line is not known well enough to measure from it.
    let small = |a: SketchPointId, b: SketchPointId| apart(place(s, a), place(s, b)) < 100.0 * LINEAR_RESOLUTION;
    s.entities().any(|(_, e)| match &e.geometry {
        EntityGeometry::Line(l) => small(l.start, l.end),
        // One whose ends lie on each other goes back the way it came, and has no curve for a pattern to go along.
        EntityGeometry::Arc(a) => {
            small(a.start, a.mid) || small(a.mid, a.end) || small(a.start, a.center) || small(a.start, a.end)
        }
        EntityGeometry::Circle(c) => c.radius < 100.0 * LINEAR_RESOLUTION,
        EntityGeometry::Conic(c) => {
            let chord = [place(s, c.start), place(s, c.end)];
            small(c.start, c.end)
                || small(c.start, c.apex)
                || small(c.end, c.apex)
                || from_line(place(s, c.apex), chord) < 100.0 * LINEAR_RESOLUTION
        }
        _ => false,
    })
}

/// Checks a sketch as it stands: every instance lies where its pattern puts it, every pattern has its instances once,
/// every relation holds, every conic is one, a name is that of one object, and a file with its content gives the same
/// sketch.
fn assert_sound(s: &Sketch, case: &str) {
    // A place of an instance is off by what its step is off, as many times as it is steps away.
    let allowed = |(i, j): (u32, u32)| OFF * f64::from(i.max(j));
    let mut motions: BTreeMap<_, Motion2> = BTreeMap::new();
    for (_, p) in s.points() {
        let Some(instance) = p.instance else { continue };
        let index = instance.steps.index();
        let moved = motions
            .entry((instance.pattern, index))
            .or_insert_with(|| motion(s, &s.pattern(instance.pattern).layout, index))
            .apply(place(s, instance.of));
        let away = apart(moved, p.position.xy());
        assert!(
            away <= allowed(index),
            "{case}: {:?} is {away} away from {moved:?}",
            p.name
        );
    }
    for (id, pattern) in s.patterns() {
        let mut made: Vec<_> = s
            .entities()
            .filter_map(|(_, e)| e.instance.filter(|i| i.pattern == id).map(|i| (i.of, i.steps)))
            .collect();
        made.sort();
        let mut meant: Vec<_> = pattern
            .places()
            .filter(|steps| !pattern.skipped.contains(steps))
            .flat_map(|steps| pattern.seeds.iter().map(move |&seed| (seed, steps)))
            .filter(|place| !pattern.taken.contains(place))
            .collect();
        meant.sort();
        assert_eq!(made, meant, "{case}: the instances of {:?}", pattern.name);
    }
    for (_, c) in s.constraints() {
        if let Some(off) = off(s, &c.constraint) {
            assert!(off <= OFF, "{case}: {:?} {:?} is {off} off", c.name, c.constraint);
        }
    }
    for (id, e) in s.entities() {
        if matches!(e.geometry, EntityGeometry::Conic(_)) {
            let c = placed(s, id);
            let middle = (c.start + c.end) * 0.5;
            let beside = from_line(c.shoulder.xy(), [middle.xy(), c.apex.xy()]);
            assert!(beside <= OFF, "{case}: the shoulder of {:?} is {beside} beside", e.name);
            let rho = c.fullness();
            assert!(0.0 < rho && rho < 1.0, "{case}: {:?} is as full as {rho}", e.name);
        }
    }
    let content = s.content();
    let names: Vec<&Name> = s
        .points()
        .map(|(_, p)| &p.name)
        .chain(s.entities().map(|(_, e)| &e.name))
        .chain(s.constraints().map(|(_, c)| &c.name))
        .chain(s.patterns().map(|(_, p)| &p.name))
        .collect();
    assert_eq!(
        names.iter().collect::<BTreeSet<_>>().len(),
        names.len(),
        "{case}: a name twice"
    );
    let read = Sketch::from_content(s.name().clone(), *s.frame(), content.clone());
    let read = read.unwrap_or_else(|e| panic!("{case}: the file does not open: {e:?}"));
    assert_eq!(read.content(), content, "{case}: the file");
}

/// How far the ends of the conics may slide along their legs between two solves, in mm: a point that lies on a conic
/// where this touches its leg, at an end, and on the leg by another relation, leaves the end free along the leg as far
/// as the conic stays within the resolution of the leg. Each solve ends anywhere within that reach.
fn slide_along_legs(s: &Sketch) -> f64 {
    let at = |p: SketchPointId| place(s, p);
    let slides = s.constraints().filter_map(|(_, c)| {
        let Constraint::Geometric(G::PointOnCurve { point, curve }) = c.constraint else {
            return None;
        };
        let EntityGeometry::Conic(conic) = &s.entity(curve).geometry else {
            return None;
        };
        let run = s.entity_curve(curve).expect("a conic of the sketch")?;
        [(conic.start, run.t0), (conic.end, run.t1)]
            .into_iter()
            .find_map(|(end, t)| {
                let bend = run.curve.derivatives(t, 2).curvature()?.length();
                let reach = second_order_reach(bend, CONSTRAINT_RESOLUTION);
                (apart(at(point), at(end)) <= 2.0 * reach).then_some(2.0 * reach)
            })
    });
    slides.sum()
}

/// Checks what an edit leaves alone. Every pattern stays, unless what it repeats is removed. A corner that is cut, an
/// image and a pattern are added to what is solved already, so that every point stays where it is and every relation
/// there; a corner that is cut and a pattern, held by their dimensions, leave the sketch the freedom it has. The
/// instances along a curve that is cut go with it, and what is held by them.
fn assert_added(before: &Sketch, act: &Act, after: &Sketch, case: &str) {
    let Act::Edit(edits) = act else { return };
    if let SketchEdit::DissolvePattern {
        pattern: SketchRef::Name(name),
    } = &edits[0]
    {
        let (id, _) = before.patterns().find(|(_, p)| p.name == *name).expect("it was there");
        assert_stays(before, after, id, OFF, case);
        return;
    }
    if !matches!(
        edits[0],
        SketchEdit::RemoveEntity { .. } | SketchEdit::RemoveDerivation { .. } | SketchEdit::SetPattern { .. }
    ) {
        let kept: BTreeSet<&Name> = after.patterns().map(|(_, p)| &p.name).collect();
        for (_, pattern) in before
            .patterns()
            .filter(|_| !cuts_the_leg_of_a_pattern(before, &edits[0]))
        {
            assert!(kept.contains(&pattern.name), "{case}: {:?} is gone", pattern.name);
        }
    }
    let keeps_freedom = match &edits[0] {
        // The sides of the corner of an offset become the user's.
        SketchEdit::Chamfer {
            corner: SketchRef::Name(corner),
            ..
        }
        | SketchEdit::Fillet {
            corner: SketchRef::Name(corner),
            ..
        } => {
            !before
                .point(before.point_id(corner).expect("a point of the sketch"))
                .follows
        }
        SketchEdit::AddPattern { .. } => true,
        // A point of a source on the line is held there, which takes a degree of freedom.
        SketchEdit::Mirror { .. } => false,
        _ => return,
    };
    // The middle of an arc that a cut shortens goes along to the middle of what is left; an arc of an instance is one
    // of the user then, with another name.
    let has_moved_along = |middle: SketchPointId| {
        before.entities().any(|(_, e)| match &e.geometry {
            EntityGeometry::Arc(was) if was.mid == middle => after.entity_id(&e.name).map_or(true, |now| {
                after.entity(now).geometry.ends() != Some((was.start, was.end))
            }),
            _ => false,
        })
    };
    let mut has_joined = false;
    let slides = slide_along_legs(before);
    let takes_others = takes_others_with_a_path(before, after);
    for (id, p) in before.points() {
        if has_moved_along(id) || goes_with_a_path(before, after, id) {
            continue;
        }
        let Ok(now) = after.point_id(&p.name) else {
            // The corner of an instance goes where no curve ends any more, and of two ends that lie on each other at a
            // corner that is cut one stays.
            let there = after.points().any(|(_, q)| q.position.coincides(p.position, OFF));
            // The corner of an offset goes with that of its sources.
            assert!(
                p.instance.is_some() || p.follows || there,
                "{case}: {:?} is gone",
                p.name
            );
            has_joined |= p.instance.is_none() && !p.follows;
            continue;
        };
        let moved = apart(place(after, now), place(before, id));
        let stays = match edits[0] {
            SketchEdit::Mirror { .. } => STAYS_AT_A_TOUCH,
            _ => OFF,
        } + slides;
        assert!(moved <= stays || takes_others, "{case}: {:?} moves by {moved}", p.name);
    }
    let kept: BTreeSet<&Name> = after.constraints().map(|(_, c)| &c.name).collect();
    for (_, c) in before.constraints() {
        assert!(
            kept.contains(&c.name),
            "{case}: {:?} {:?} is gone",
            c.name,
            c.constraint
        );
    }
    // Two ends that became one could go apart before. Where a path is cut the instances lie elsewhere on it, and what
    // held by itself, e.g. that the last one runs through its end, is held by its relation then.
    if keeps_freedom && !has_joined && !takes_others {
        let [was, is] = [before, after].map(|s| s.analysis().degrees_of_freedom);
        assert_eq!(is, was, "{case}: the degrees of freedom");
    }
}

/// Checks that a refusal names only what the user sees: objects of the sketch before the act, or what the act was to
/// add as such. Not the constraint that a solve without a solution came least close to: it accuses no constraint, and
/// may be one the act made.
fn assert_told(before: &Sketch, act: &Act, refusal: &SketchError, case: &str) {
    if matches!(refusal, SketchError::NotConverged(_)) {
        return;
    }
    if let Act::Edit(edits) = act
        && edits.iter().any(|edit| {
            matches!(
                edit,
                SketchEdit::AddConstraint { .. } | SketchEdit::AddEntity { .. } | SketchEdit::AddShape { .. }
            )
        })
    {
        return;
    }
    let named = RefCell::new(Vec::new());
    let _ = refusal.clone().map_names(|name| {
        named.borrow_mut().push(name.clone());
        name
    });
    for name in named.into_inner() {
        assert!(
            before.object(&name).is_ok(),
            "{case}: {refusal:?} names what is not there"
        );
    }
}

/// Checks that an edit takes no line and no circle to nothing that had a size before, and that a dimension keeps its
/// expression unless the edit sets the dimension.
fn assert_kept(before: &Sketch, act: &Act, after: &Sketch, case: &str) {
    let Act::Edit(edits) = act else { return };
    let size = |s: &Sketch, e: EntityId| match line(s, e) {
        Some([a, b]) => Some(apart(a, b)),
        None => round(s, e).map(|(_, radius)| radius),
    };
    for (id, e) in after.entities() {
        let Ok(was) = before.entity_id(&e.name) else { continue };
        let is_nothing = |size: Option<f64>| size.is_some_and(|size| size <= LINEAR_RESOLUTION);
        assert!(
            is_nothing(size(before, was)) || !is_nothing(size(after, id)),
            "{case}: nothing is left of {:?}",
            e.name
        );
    }
    let is_set = edits
        .iter()
        .any(|edit| matches!(edit, SketchEdit::SetValue { .. } | SketchEdit::SetExpression { .. }));
    for (_, was) in before.constraints().filter(|(_, c)| c.expression.is_some() && !is_set) {
        let now = after.constraints().find(|(_, c)| c.name == was.name);
        assert!(
            now.is_none_or(|(_, now)| now.expression == was.expression),
            "{case}: {:?} loses its expression",
            was.name
        );
    }
}

/// Whether the edit cuts a conic one of whose legs a pattern repeats or goes along: the legs go with the conic, and
/// with the last seed or its curve the pattern does, and what repeats that.
fn cuts_the_leg_of_a_pattern(s: &Sketch, edit: &SketchEdit) -> bool {
    let (SketchEdit::Trim { entity, .. } | SketchEdit::Split { entity, .. }) = edit else {
        return false;
    };
    let SketchRef::Name(name) = entity else {
        return false;
    };
    let EntityGeometry::Conic(c) = &s.entity(s.entity_id(name).expect("an entity of the sketch")).geometry else {
        return false;
    };
    let is_leg = |e: EntityId| match &s.entity(e).geometry {
        EntityGeometry::Line(l) => [c.start, c.end]
            .iter()
            .any(|&end| [(end, c.apex), (c.apex, end)].contains(&(l.start, l.end))),
        _ => false,
    };
    s.patterns()
        .any(|(_, p)| p.seeds.iter().chain(p.layout.guide()).any(|&line| is_leg(line)))
}

/// How far the places [`needlessly_turned_over`] solves from lie aside of a sketch, in mm: from nothing to half the
/// paper and more.
const ASIDE: [f64; 5] = [0.0, 1.0, 5.0, 20.0, 60.0];

/// How often each distance of [`ASIDE`] is tried around the sketch before and around the one after an edit.
const TRIED: u32 = 4;

/// The part of the edits of a sketch with a conic that turn one over that need not: what the starts of the solver leave,
/// counted over 14,000 edits. The conics lie in a drawing in which up to five hang on one another.
const NEEDLESS: f64 = 0.0022;

/// How many times its spread a count of rare cases may lie above what is expected of it. The spread is the root of the
/// expected number, so that the few edits of every build are held to what so few can tell, and a long run to the part
/// itself.
const SPREADS: f64 = 3.0;

/// How many curves leave another one to another side in `after` than in `before`, and how many cut corners lie on their
/// other side.
fn flips(before: &Sketch, after: &Sketch) -> usize {
    let hinges = after.hinges(before.into(), Among::Moved);
    hinges.iter().filter(|hinge| hinge.has_flipped).count() + after.overturned_corners(before).len()
}

/// Whether the edit from `before` to `after` turned conics over though its constraints hold as well with fewer of them,
/// and no more of the rest turned over: solved from places at random around those of both sketches, with every conic
/// in the shape it had over its chord.
fn needlessly_turned_over(before: &Sketch, after: &Sketch, random: &mut SplitMix64) -> bool {
    let turned = after.overturned_conics(before).len();
    let mut starts = (0..TRIED)
        .flat_map(|_| ASIDE)
        .flat_map(|aside| [(after, aside), (before, aside)]);
    turned > 0
        && starts.any(|(around, aside)| {
            let mut start = after.clone();
            for (id, point) in after.points().filter(|&(id, _)| id != after.origin()) {
                let at = around.try_point(id).map_or(point.position, |p| p.position);
                let by = Vec3::new(random.between(-aside, aside), random.between(-aside, aside), 0.0);
                start.set_position(id, at + by);
            }
            let conics: Vec<EntityId> = start.conics_since(before).map(|(id, ..)| id).collect();
            for id in conics {
                start = start
                    .conics_put_back(before.into(), &[id], PutBack::Apex)
                    .unwrap_or(start);
            }
            let solved = solve(&start, before.into(), &[], Diagnosis::Worst).map(|solved| solved.sketch);
            solved.is_ok_and(|other| {
                other.overturned_conics(before).len() < turned
                    && flips(before, &other) <= flips(before, after)
                    && !is_collapsed(&other)
            })
        })
}

/// Names what is being done where the sketch itself panics, which does not know it.
pub(crate) struct Doing<'a>(pub(crate) &'a str);

impl Drop for Doing<'_> {
    fn drop(&mut self) {
        if std::thread::panicking() {
            eprintln!("in {}", self.0);
        }
    }
}

/// Checks that every offset of entities of the sketch lies beside them ([`assert_follows`]), and that the sketch with
/// them is the same from its content.
fn assert_offsets_follow(s: &Sketch, case: &str) {
    if s.own_offsets().is_empty() {
        return;
    }
    let _doing = Doing(case);
    assert_follows(s);
    let restored = Sketch::from_content(s.name().clone(), *s.frame(), s.content()).expect("a stored sketch");
    assert_eq!(
        restored.content(),
        s.content(),
        "{case}: another sketch from its content"
    );
}

/// What became of the edits of sequences.
#[derive(Default)]
struct Played {
    /// How many were done.
    done: u32,
    /// How many were refused.
    refused: u32,
    /// How many of those done, without the drags, met a sketch with a conic.
    with_a_conic: usize,
    /// Those of them that turned conics over that need not ([`needlessly_turned_over`]).
    needless: Vec<String>,
}

impl Played {
    /// These sequences and those of `other`.
    fn and(mut self, other: Played) -> Played {
        self.done += other.done;
        self.refused += other.refused;
        self.with_a_conic += other.with_a_conic;
        self.needless.extend(other.needless);
        self
    }

    /// Fails if clearly more than the part [`NEEDLESS`] of the edits turned a conic over that need not ([`SPREADS`]).
    fn assert_few_needless(&self) {
        let expected = self.with_a_conic as f64 * NEEDLESS;
        assert!(
            self.needless.len() as f64 <= expected + SPREADS * sqrt(expected),
            "{self}"
        );
    }
}

impl Display for Played {
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        let needless = self.needless.len();
        writeln!(f, "{} edits done, {} refused", self.done, self.refused)?;
        write!(
            f,
            "{needless} of {} with a conic turned one over that need not",
            self.with_a_conic
        )?;
        self.needless.iter().try_for_each(|case| write!(f, "\n  {case}"))
    }
}

/// Once in how many edits a sequence with offsets takes or changes one: often enough that most sketches have some, with
/// time for what else is done to them.
const OFFSET_ONCE_IN: usize = 4;

/// Plays the sequence `sequence`, `with_offsets` of entities of the sketch in between, and checks every sketch it comes
/// to.
fn play(sequence: u64, with_offsets: bool) -> Played {
    let mut played = Played::default();
    let mut hand = Hand {
        random: SplitMix64::new(sequence),
    };
    let mut s = empty();
    for edit in 0..EDITS {
        let act = if edit < DRAWN_FIRST {
            Some(Act::Edit(hand.draw(&s)))
        } else if with_offsets && hand.once_in(OFFSET_ONCE_IN) {
            hand.offset(&s)
        } else {
            hand.any(&s)
        };
        let Some(act) = act else { continue };
        let case = format!("sequence {sequence}, edit {edit}, {act:?}");
        let doing = Doing(&case);
        let after = act.apply(&s);
        match (&after, act.apply(&s)) {
            (Ok(a), Ok(b)) => assert_eq!(a.content(), b.content(), "{case}: the same edit twice"),
            (Err(a), Err(b)) => assert_eq!(*a, b, "{case}: the same refusal twice"),
            (a, b) => panic!("{case}: {:?} once and {:?} again", a.is_ok(), b.is_ok()),
        }
        drop(doing);
        let after = match after {
            Ok(after) => after,
            Err(refusal) => {
                assert_told(&s, &act, &refusal, &case);
                if let Act::Edit(edits) = &act {
                    assert_no_cut_of_itself(edits, &refusal, &case);
                }
                played.refused += 1;
                continue;
            }
        };
        played.done += 1;
        assert_kept(&s, &act, &after, &case);
        if is_collapsed(&after) {
            break;
        }
        assert_sound(&after, &case);
        assert_offsets_follow(&after, &case);
        assert_added(&s, &act, &after, &case);
        // A drag goes as far as the pointer, and through the chord with it.
        if !matches!(act, Act::Drag(..)) && after.conics_since(&s).next().is_some() {
            played.with_a_conic += 1;
            if needlessly_turned_over(&s, &after, &mut SplitMix64::new(sequence)) {
                played.needless.push(case);
            }
        }
        s = after;
    }
    played
}

#[test]
fn whatever_is_cut_mirrored_and_repeated_the_sketch_stays_sound() {
    let played = (0..SEQUENCES)
        .map(|sequence| play(sequence, false))
        .fold(Played::default(), Played::and);
    // Most of what is drawn at random can be done, so that the sequences test edits and not refusals.
    assert!(played.done > played.refused, "{played}");
    played.assert_few_needless();
}

/// Plays the sequences the variable [`CHOSEN`] names, e.g. `PM_SEQUENCES=80..5000`, and names every one that fails with
/// its message.
///
/// One in some thousands fails without a failure of the edit:
///
/// - A condition is met by a touch, e.g. a place on a line at a distance from a point that is its distance from the
///   line. That is a double root: its place is open by up to [`STAYS_AT_A_TOUCH`], and where it is met to the last
///   digits, the condition does not count as one of its own in the degrees of freedom.
/// - An arc is nearly straight, e.g. of a radius of 30 mm over a chord of 1 mm, or a short line holds a long one at an
///   angle, e.g. one of 2 mm one of 130 mm: the centre or the far end moves by more than [`OFF`] where the points it
///   follows move by less than the linear resolution.
#[test]
#[ignore = "a long run after a change of the solver or of a tool, not one of every build"]
fn many_sequences_are_told() {
    let mut failed = Vec::new();
    let mut played = Played::default();
    for sequence in chosen() {
        match std::panic::catch_unwind(|| play(sequence, false)) {
            Ok(this) => played = played.and(this),
            Err(_) => failed.push(sequence),
        }
    }
    println!("{played}");
    assert!(failed.is_empty(), "failed: {failed:?}");
    played.assert_few_needless();
}

#[test]
fn whatever_is_done_to_a_sketch_its_offsets_lie_beside_their_sources() {
    let played = (0..WITH_OFFSETS)
        .map(|sequence| play(sequence, true))
        .fold(Played::default(), Played::and);
    assert!(played.done > played.refused, "{played}");
}

/// As [`many_sequences_are_told`], with offsets of entities of the sketch.
#[test]
#[ignore = "a long run after a change of the solver or of the offsets, not one of every build"]
fn many_sequences_with_offsets_are_told() {
    let failed: Vec<u64> = chosen()
        .filter(|&sequence| std::panic::catch_unwind(|| play(sequence, true)).is_err())
        .collect();
    assert!(failed.is_empty(), "failed: {failed:?}");
}
