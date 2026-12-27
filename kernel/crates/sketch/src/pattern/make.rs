//! Making, changing and removing a pattern: what an edit gives it ([`PatternSpec`]), and the step it draws.
//!
//! A step is made from the anchor of the seeds ([`Sketch::anchor`]) to where it lies one step, or the whole row, on: a
//! construction line, horizontal in the first direction and vertical in the second or parallel to a line that is given,
//! with the dimension of its length; a construction arc about the axis with the dimension of its opening. Afterwards it
//! is geometry like any other, and a change of the pattern keeps the steps it has. A pattern along a curve has none.

use std::collections::BTreeSet;
use std::f64::consts::TAU;

use pm_naming::{Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint, ValueRange};
use crate::curve::{Degenerate, beyond_resolution};
use crate::entity::{ArcEntity, EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, PatternId, SketchPointId};
use crate::sketch::{Sketch, SketchSpace};

use super::{
    AngularDirection, CurveDirection, CurveSpacing, LinearDirection, PatternAxis, PatternExpressions, PatternLayout,
    PlacedPath, SketchPattern, Spacing, Steps,
};

/// The step of one direction of a pattern, as an edit gives it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StepSpec<S> {
    /// The step the pattern has already, with what drives it.
    Kept,
    /// A new one, drawn with its dimension.
    New(S),
}

/// A new step along a line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinearStep<E> {
    /// The line it is parallel to, in the direction from its start to its end; none for along x in the first direction
    /// (in the plane to the right) and along y in the second (upwards).
    pub along: Option<E>,
    /// The other way.
    pub reverse: bool,
    /// Its length, in mm: above the linear resolution.
    pub distance: f64,
}

/// A new step about the axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AngularStep {
    /// Clockwise instead of counterclockwise; about a line left-handed about its direction instead of right-handed.
    pub reverse: bool,
    /// Its opening, in rad: in (0, 2π).
    pub angle: f64,
}

/// One direction of a linear pattern, as an edit gives it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PatternDirection<E> {
    /// The step.
    pub step: StepSpec<LinearStep<E>>,
    /// What it spans.
    pub spacing: Spacing,
    /// The number of instances along it, the seed included.
    pub count: u32,
}

/// The step of a circular pattern that is no full turn, as an edit gives it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PatternAngle {
    /// The step.
    pub step: StepSpec<AngularStep>,
    /// What it spans.
    pub spacing: Spacing,
}

/// Where the instances of a pattern are to lie, as an edit gives it: a [`PatternLayout`] whose steps are kept or new.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PatternSpec<P, E> {
    /// Along one direction or two.
    Linear {
        /// The first direction.
        first: PatternDirection<E>,
        /// The second direction, if there is one.
        second: Option<PatternDirection<E>>,
    },
    /// About an axis.
    Circular {
        /// The axis.
        axis: PatternAxis<P, E>,
        /// The number of instances, the seed included.
        count: u32,
        /// The step; none divides the full turn.
        turn: Option<PatternAngle>,
    },
    /// Along a curve.
    Along(CurveDirection<E>),
}

impl<P, E> PatternSpec<P, E> {
    /// The same layout with every point translated by `point` and every entity by `entity`, or the first error.
    ///
    /// # Errors
    /// Those of `point` and `entity`.
    pub fn try_map<Q, F, X>(
        &self,
        mut point: impl FnMut(&P) -> Result<Q, X>,
        mut entity: impl FnMut(&E) -> Result<F, X>,
    ) -> Result<PatternSpec<Q, F>, X> {
        let direction = |d: &PatternDirection<E>, entity: &mut dyn FnMut(&E) -> Result<F, X>| {
            Ok(PatternDirection {
                step: match &d.step {
                    StepSpec::Kept => StepSpec::Kept,
                    StepSpec::New(step) => StepSpec::New(LinearStep {
                        along: step.along.as_ref().map(entity).transpose()?,
                        reverse: step.reverse,
                        distance: step.distance,
                    }),
                },
                spacing: d.spacing,
                count: d.count,
            })
        };
        Ok(match self {
            PatternSpec::Linear { first, second } => PatternSpec::Linear {
                first: direction(first, &mut entity)?,
                second: second.as_ref().map(|d| direction(d, &mut entity)).transpose()?,
            },
            PatternSpec::Circular { axis, count, turn } => PatternSpec::Circular {
                axis: axis.try_map(&mut point, &mut entity)?,
                count: *count,
                turn: *turn,
            },
            PatternSpec::Along(along) => PatternSpec::Along(along.try_map(entity)?),
        })
    }

    /// The numbers along both directions, 1 along one that does not exist.
    fn counts(&self) -> (u32, u32) {
        match self {
            PatternSpec::Linear { first, second } => (first.count, second.as_ref().map_or(1, |s| s.count)),
            PatternSpec::Circular { count, .. } | PatternSpec::Along(CurveDirection { count, .. }) => (*count, 1),
        }
    }
}

/// Whether instances can lie this far apart: above 0 by more than the linear resolution.
pub(super) fn is_distance(distance: f64) -> bool {
    ValueRange::Positive.contains(distance) && beyond_resolution(distance)
}

/// Asserts that only a number `layout` has follows an expression.
fn assert_follows<P, E>(layout: &PatternLayout<P, E>, expressions: &PatternExpressions) {
    assert!(
        layout.has_numbers_for(expressions),
        "a pattern has the numbers that follow an expression, got {expressions:?}"
    );
}

impl Sketch {
    /// Makes a pattern of `seeds` with new steps and the instances it has (see [`crate::pattern`]).
    ///
    /// # Returns
    /// The names created: the pattern, then per direction the step, its new points (the end; of an arc about a line the
    /// centre, and of every arc the middle and the end), its direction and its dimension.
    ///
    /// # Preconditions
    /// There is at least one seed; every step is new; the indices of `skipped` count from 1; only a number of `spec`
    /// follows an expression.
    ///
    /// # Errors
    /// Those of [`Sketch::checked_seeds`], [`Sketch::checked_numbers`], [`Sketch::check_axis`],
    /// [`Sketch::refuse_linked_parallel`], [`Sketch::check_along`], [`Sketch::make_linear_step`] and
    /// [`Sketch::make_angular_step`].
    ///
    /// # Cost
    /// That of [`Sketch::settle_patterns`].
    pub(crate) fn add_pattern(
        &mut self,
        seeds: &[EntityId],
        spec: &PatternSpec<SketchPointId, EntityId>,
        expressions: &PatternExpressions,
        skipped: &[(u32, u32)],
    ) -> Result<Vec<Name>, SketchError> {
        let seeds = self.checked_seeds(seeds, None)?;
        let skipped = Sketch::checked_numbers(spec, skipped)?;
        let token = match spec {
            PatternSpec::Linear { .. } => Token::LinearPattern,
            PatternSpec::Circular { .. } => Token::CircularPattern,
            PatternSpec::Along(_) => Token::CurvePattern,
        };
        let name = self.new_entity_name(token);
        let mut created = vec![name.clone()];
        let layout = self.laid_out(&seeds, spec, None, &mut created)?;
        assert_follows(&layout, expressions);
        self.insert_pattern(SketchPattern {
            name,
            seeds,
            layout,
            expressions: expressions.clone(),
            skipped,
            taken: Default::default(),
        });
        self.settle_patterns()?;
        Ok(created)
    }

    /// Changes a pattern: its seeds, its numbers and what they follow, what its steps span and what is skipped. Its
    /// kept steps keep what drives them, a new one is drawn with its dimension, and one the pattern no longer has goes.
    /// An instance brought back is whole again: what was taken over in it before it was skipped is made again.
    ///
    /// # Returns
    /// The names of what new steps create, as [`Sketch::add_pattern`] gives them, without the pattern.
    ///
    /// # Preconditions
    /// The pattern exists; there is at least one seed; the indices of `skipped` count from 1; only a number of `spec`
    /// follows an expression.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] with the pattern for the other kind of layout, or for a kept step it does not
    /// have; those of [`Sketch::add_pattern`].
    ///
    /// # Cost
    /// That of [`Sketch::settle_patterns`].
    pub(crate) fn set_pattern(
        &mut self,
        id: PatternId,
        seeds: &[EntityId],
        spec: &PatternSpec<SketchPointId, EntityId>,
        expressions: &PatternExpressions,
        skipped: &[(u32, u32)],
    ) -> Result<Vec<Name>, SketchError> {
        let seeds = self.checked_seeds(seeds, Some(id))?;
        let skipped = Sketch::checked_numbers(spec, skipped)?;
        let old = self.pattern(id).clone();
        let mut created = Vec::new();
        let layout = self.laid_out(&seeds, spec, Some(&old), &mut created)?;
        assert_follows(&layout, expressions);
        let pattern = self.patterns_arena_mut().get_mut(id);
        pattern.seeds = seeds;
        pattern.layout = layout;
        pattern.expressions = expressions.clone();
        pattern.taken.retain(|(_, steps)| !skipped.contains(steps));
        pattern.skipped = skipped;
        for &step in old.layout.steps() {
            if !layout.steps().any(|&kept| kept == step) {
                self.delete_step(step);
            }
        }
        self.settle_patterns()?;
        Ok(created)
    }

    /// Removes a pattern with its instances and its steps; the seeds stay. A point of an instance on which an entity of
    /// the user ends becomes a point of the user where it is.
    ///
    /// # Preconditions
    /// The pattern exists.
    ///
    /// # Cost
    /// That of [`Sketch::settle_patterns`].
    pub(crate) fn remove_pattern(&mut self, id: PatternId) {
        let steps: Vec<EntityId> = self.pattern(id).layout.steps().copied().collect();
        self.remove_pattern_only(id);
        for step in steps {
            // One that is gone took its pattern with it.
            if self.has_entity(step) {
                self.delete_step(step);
            }
        }
    }

    /// Deletes a step with what drives it: the relations on its points beyond the first, which the seed has, that name
    /// nothing outside the step. A point of it that something else uses stays; its end, where instances stand on it,
    /// until they are settled.
    ///
    /// # Cost
    /// O(entities + constraints).
    pub(super) fn delete_step(&mut self, step: EntityId) {
        let points = self.entity(step).geometry.points();
        let (start, _) = self.entity(step).geometry.ends().expect("a step has two ends");
        let own = |c: &Constraint<SketchPointId, EntityId>| {
            let named = c.points();
            named.iter().all(|p| points.contains(p))
                && named.iter().any(|&p| p != start)
                && c.entities().iter().all(|&e| e == step)
        };
        let driving: Vec<_> = self
            .constraints()
            .filter(|(_, c)| own(&c.constraint))
            .map(|(id, _)| id)
            .collect();
        for c in driving {
            self.delete_constraint(c);
        }
        self.delete_entity(step);
    }

    /// The seeds of a pattern, each once: a copy on another turn of a Surface Sketch stands for its original, and a
    /// conic that `own`, the pattern whose seeds they are to be, does not repeat yet brings its legs. One it repeats
    /// already comes with those of them that are given.
    ///
    /// # Errors
    /// [`SketchError::NotRepeatable`] with a fixed curve or plane, which its points do not define;
    /// [`SketchError::PatternOfItself`] with an entity of an instance of `own` or of a later one, and with a step of
    /// `own`.
    ///
    /// # Cost
    /// O(points of all entities) per conic that brings its legs, else O(seeds²).
    fn checked_seeds(&self, seeds: &[EntityId], own: Option<PatternId>) -> Result<Vec<EntityId>, SketchError> {
        assert!(!seeds.is_empty(), "something is repeated");
        let is_of_itself = |seed: EntityId| {
            own.is_some_and(|own| {
                self.entity(seed).instance.is_some_and(|i| i.pattern >= own)
                    || self.pattern(own).layout.steps().any(|&step| step == seed)
            })
        };
        let mut checked = Vec::with_capacity(seeds.len());
        for &seed in seeds {
            let seed = self.entity(seed).copy.map_or(seed, |copy| copy.of);
            self.refuse_unrepeatable(seed)?;
            if is_of_itself(seed) {
                return Err(SketchError::PatternOfItself(self.entity(seed).name.clone()));
            }
            if checked.contains(&seed) {
                continue;
            }
            checked.push(seed);
            let is_new = own.is_none_or(|own| !self.pattern(own).seeds.contains(&seed));
            if let (EntityGeometry::Conic(_), true) = (&self.entity(seed).geometry, is_new) {
                for leg in self.legs_of(seed) {
                    if !checked.contains(&leg) && !is_of_itself(leg) {
                        checked.push(leg);
                    }
                }
            }
        }
        Ok(checked)
    }

    /// Refuses an entity that no pattern repeats: a fixed curve or plane, which its points do not define.
    ///
    /// # Errors
    /// [`SketchError::NotRepeatable`] with the entity; those of [`Sketch::refuse_linked_parallel`].
    pub(super) fn refuse_unrepeatable(&self, seed: EntityId) -> Result<(), SketchError> {
        self.refuse_linked_parallel(seed)?;
        let entity = self.entity(seed);
        match &entity.geometry {
            EntityGeometry::FixedCurve(_) | EntityGeometry::FixedPlane(_) => {
                Err(SketchError::NotRepeatable(entity.name.clone()))
            }
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_) => Ok(()),
        }
    }

    /// The skipped instances of a layout whose numbers are in their limits.
    ///
    /// # Errors
    /// Those of [`Steps::check`].
    fn checked_numbers(
        spec: &PatternSpec<SketchPointId, EntityId>,
        skipped: &[(u32, u32)],
    ) -> Result<BTreeSet<Steps>, SketchError> {
        let skipped: BTreeSet<Steps> = skipped.iter().map(|&index| Steps::to(index)).collect();
        Steps::check(spec.counts(), &skipped)?;
        Ok(skipped)
    }

    /// Checks what a circular pattern is to lie about.
    ///
    /// # Errors
    /// [`SketchError::PlanarOnly`] for a point in a spatial sketch, where it gives no axis;
    /// [`SketchError::SpatialOnly`] with a line in a planar one, whose turn leads out of the plane;
    /// [`SketchError::WrongEntityKind`] with an entity that is no line, [`SketchError::Degenerate`] with a line without
    /// a direction.
    fn check_axis(&self, axis: &PatternAxis<SketchPointId, EntityId>) -> Result<(), SketchError> {
        match (*axis, self.space()) {
            (PatternAxis::Center(_), SketchSpace::Planar) => Ok(()),
            (PatternAxis::Center(_), SketchSpace::Spatial) => Err(SketchError::PlanarOnly(None)),
            (PatternAxis::Line(line), SketchSpace::Planar) => {
                Err(SketchError::SpatialOnly(self.entity(line).name.clone()))
            }
            (PatternAxis::Line(line), SketchSpace::Spatial) => self.direction_of(line).map(|_| ()),
        }
    }

    /// Checks what the instances of a pattern follow ([`PatternLayout::guide`]) where the entity may have become
    /// another one, as its source did.
    ///
    /// # Errors
    /// Those of [`Sketch::line`] for the axis of a pattern, and of [`Sketch::refuse_linked_parallel`] and
    /// [`Sketch::check_path`] for its curve.
    ///
    /// # Cost
    /// O(patterns), and for each along the entity that of [`Sketch::check_path`].
    pub(crate) fn check_guide(&self, entity: EntityId) -> Result<(), SketchError> {
        let of_entity = self.patterns().filter(|(_, p)| p.layout.guide() == Some(&entity));
        for (_, pattern) in of_entity {
            match &pattern.layout {
                PatternLayout::Along(along) => {
                    self.refuse_linked_parallel(entity)?;
                    self.check_path(entity, along.turned)?;
                }
                PatternLayout::Circular { .. } | PatternLayout::Linear { .. } => {
                    self.line(entity)?;
                }
            }
        }
        Ok(())
    }

    /// Checks how a pattern is to go along a curve.
    ///
    /// # Errors
    /// Those of [`Sketch::check_path`]; [`SketchError::OutOfRange`] with a distance that is not above the linear
    /// resolution.
    ///
    /// # Cost
    /// That of [`Sketch::check_path`].
    pub(super) fn check_along(&self, along: &CurveDirection<EntityId>) -> Result<(), SketchError> {
        self.check_path(along.path, along.turned)?;
        match along.spacing {
            CurveSpacing::Distance(distance) if !is_distance(distance) => {
                Err(SketchError::OutOfRange(ValueRange::Positive))
            }
            CurveSpacing::Distance(_) | CurveSpacing::Even => Ok(()),
        }
    }

    /// Checks that a pattern can go along the entity, with its instances `turned` or shifted.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] with an entity that is no line, arc, spline or curve of the model;
    /// [`SketchError::Degenerate`] with one that has no curve, or one whose length cannot be measured.
    ///
    /// # Cost
    /// That of [`PlacedPath::new`].
    pub(super) fn check_path(&self, path: EntityId, turned: bool) -> Result<(), SketchError> {
        let entity = self.entity(path);
        match &entity.geometry {
            EntityGeometry::Line(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::FixedCurve(_) => {}
            EntityGeometry::Point(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedPlane(_) => return Err(SketchError::WrongEntityKind(entity.name.clone())),
        }
        let placed = entity.geometry.map(|&p| self.point(p).position);
        match PlacedPath::new(&placed, false, turned) {
            Ok(_) => Ok(()),
            Err(Degenerate) => Err(SketchError::Degenerate(entity.name.clone())),
        }
    }

    /// The direction of a line from its start to its end, a unit vector.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] with an entity that is no line, [`SketchError::Degenerate`] with one without a
    /// direction.
    fn direction_of(&self, id: EntityId) -> Result<Vec3, SketchError> {
        let line = self.line(id)?;
        let (start, end) = (self.point(line.start).position, self.point(line.end).position);
        if start.coincides(end, LINEAR_RESOLUTION) {
            return Err(SketchError::Degenerate(self.entity(id).name.clone()));
        }
        Ok((end - start) * (1.0 / end.dist(start)))
    }

    /// The layout `spec` gives, with its new steps drawn and those kept that `old` has; the names of what is drawn go
    /// to `created`.
    fn laid_out(
        &mut self,
        seeds: &[EntityId],
        spec: &PatternSpec<SketchPointId, EntityId>,
        old: Option<&SketchPattern>,
        created: &mut Vec<Name>,
    ) -> Result<PatternLayout<SketchPointId, EntityId>, SketchError> {
        let not_that = || old.map(|old| SketchError::WrongEntityKind(old.name.clone()));
        let kept: Vec<EntityId> = old.map_or_else(Vec::new, |old| old.layout.steps().copied().collect());
        let kept = |k: usize| {
            kept.get(k)
                .copied()
                .ok_or_else(|| not_that().expect("only a change of a pattern keeps its steps"))
        };
        match (spec, old.map(|old| &old.layout)) {
            (PatternSpec::Linear { first, second }, None | Some(PatternLayout::Linear { .. })) => {
                let anchor = self
                    .anchor(seeds, None)
                    .expect("every entity a pattern repeats has a point");
                let mut directions = Vec::with_capacity(2);
                for (k, direction) in [Some(first), second.as_ref()].into_iter().flatten().enumerate() {
                    let step = match &direction.step {
                        StepSpec::Kept => kept(k)?,
                        StepSpec::New(step) => self.make_linear_step(anchor, step, k, created)?,
                    };
                    directions.push(LinearDirection {
                        step,
                        spacing: direction.spacing,
                        count: direction.count,
                    });
                }
                Ok(PatternLayout::Linear {
                    first: directions[0],
                    second: directions.get(1).copied(),
                })
            }
            (PatternSpec::Circular { axis, count, turn }, old @ (None | Some(PatternLayout::Circular { .. }))) => {
                self.check_axis(axis)?;
                let turn = match turn {
                    None => None,
                    Some(turn) => {
                        let step = match &turn.step {
                            StepSpec::Kept => {
                                let step = kept(0)?;
                                if old.and_then(|old| old.axis()) != Some(axis) {
                                    return Err(SketchError::WrongEntityKind(self.entity(step).name.clone()));
                                }
                                step
                            }
                            StepSpec::New(step) => {
                                let anchor = self.anchor(seeds, Some(axis)).ok_or_else(|| {
                                    SketchError::Degenerate(match *axis {
                                        PatternAxis::Center(center) => self.point(center).name.clone(),
                                        PatternAxis::Line(line) => self.entity(line).name.clone(),
                                    })
                                })?;
                                self.make_angular_step(axis, anchor, step, created)?
                            }
                        };
                        Some(AngularDirection {
                            step,
                            spacing: turn.spacing,
                        })
                    }
                };
                Ok(PatternLayout::Circular {
                    axis: *axis,
                    count: *count,
                    turn,
                })
            }
            (&PatternSpec::Along(along), None | Some(PatternLayout::Along(_))) => {
                self.refuse_linked_parallel(along.path)?;
                self.check_along(&along)?;
                Ok(PatternLayout::Along(along))
            }
            (PatternSpec::Linear { .. } | PatternSpec::Circular { .. } | PatternSpec::Along(_), _) => {
                Err(not_that().expect("a new pattern has the layout it is given"))
            }
        }
    }

    /// Draws the step of direction `k` (0 the first, 1 the second) from `from`: the line, its direction and its length.
    ///
    /// # Errors
    /// [`SketchError::OutOfRange`] for a length not above the linear resolution; those of [`Sketch::direction_of`] with
    /// the entity to run along.
    fn make_linear_step(
        &mut self,
        from: SketchPointId,
        step: &LinearStep<EntityId>,
        k: usize,
        created: &mut Vec<Name>,
    ) -> Result<EntityId, SketchError> {
        if !is_distance(step.distance) {
            return Err(SketchError::OutOfRange(ValueRange::Positive));
        }
        let direction = match step.along {
            None => [Vec3::X, Vec3::Y][k],
            Some(along) => self.direction_of(along)?,
        };
        let way = if step.reverse { -step.distance } else { step.distance };
        let to = self.point(from).position + direction * way;
        let (end, end_name) = self.insert_point(to);
        let line = EntityGeometry::Line(LineEntity { start: from, end });
        let id = self.insert_step(line, vec![end_name], created)?;
        let held = match (step.along, k) {
            (Some(along), _) => GeometricConstraint::Parallel {
                line_a: along,
                line_b: id,
            },
            (None, 0) => GeometricConstraint::HorizontalLine { line: id },
            (None, _) => GeometricConstraint::VerticalLine { line: id },
        };
        let length = ValueConstraint::PointPointDistance {
            a: from,
            b: end,
            value: step.distance,
        };
        self.hold_step([Constraint::Geometric(held), Constraint::Value(length)], created)?;
        Ok(id)
    }

    /// Draws the step of a circular pattern from `from` about `axis`: the arc and its opening. About a line it lies
    /// across that, with a centre of its own on it.
    ///
    /// # Errors
    /// [`SketchError::OutOfRange`] for an angle outside (0, 2π), or so near an end of it that the arc has no size.
    ///
    /// # Preconditions
    /// `from` does not lie on `axis`, which [`Sketch::check_axis`] passed.
    fn make_angular_step(
        &mut self,
        axis: &PatternAxis<SketchPointId, EntityId>,
        from: SketchPointId,
        step: &AngularStep,
        created: &mut Vec<Name>,
    ) -> Result<EntityId, SketchError> {
        let out_of_range = SketchError::OutOfRange(ValueRange::BelowFullTurn);
        if !ValueRange::BelowFullTurn.contains(step.angle) {
            return Err(out_of_range);
        }
        let about = self.placed_axis(axis);
        let start = self.point(from).position;
        let radius = about.lever(start).length();
        if !(beyond_resolution(radius * step.angle) && beyond_resolution(radius * (TAU - step.angle))) {
            return Err(out_of_range);
        }
        let turned = |share: f64| {
            let angle = if step.reverse { -step.angle } else { step.angle };
            about.turn(angle * share).apply_point(start)
        };
        let (center, center_name) = match *axis {
            PatternAxis::Center(center) => (center, None),
            PatternAxis::Line(_) => {
                let (center, name) = self.insert_point(about.foot(start));
                (center, Some(name))
            }
        };
        let (mid, mid_name) = self.insert_point(turned(0.5));
        let (end, end_name) = self.insert_point(turned(1.0));
        let arc = EntityGeometry::Arc(ArcEntity {
            center,
            start: from,
            mid,
            end,
        });
        let points = center_name.into_iter().chain([mid_name, end_name]).collect();
        let id = self.insert_step(arc, points, created)?;
        let opening = Constraint::Value(ValueConstraint::ArcAngle {
            arc: id,
            value: step.angle,
        });
        self.hold_step([opening], created)?;
        Ok(id)
    }

    /// Inserts a step on new `points`, whose names follow its own in `created`.
    fn insert_step(
        &mut self,
        geometry: EntityGeometry<SketchPointId>,
        points: Vec<Name>,
        created: &mut Vec<Name>,
    ) -> Result<EntityId, SketchError> {
        let name = self.new_entity_name(geometry.token());
        let id = self.insert_checked_entity(name.clone(), geometry, true)?;
        created.push(name);
        created.extend(points);
        Ok(id)
    }

    /// Adds the relations that drive a step.
    fn hold_step(
        &mut self,
        relations: impl IntoIterator<Item = Constraint<SketchPointId, EntityId>>,
        created: &mut Vec<Name>,
    ) -> Result<(), SketchError> {
        for relation in relations {
            self.check_constraint(&relation)?;
            created.push(self.insert_constraint(relation).1);
        }
        Ok(())
    }
}
