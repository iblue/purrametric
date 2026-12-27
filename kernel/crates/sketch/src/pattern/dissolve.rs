//! Dissolving a pattern: its instances become geometry of the user where they are.
//!
//! The entities and the points of the instances keep their IDs, their names and their places, and with them the
//! relations and dimensions on them and the entities that end on them. The pattern goes, and its steps with what drives
//! them, as where it is removed ([`Sketch::remove_pattern`]); a step that another pattern repeats or turns about stays,
//! as construction geometry of the user. A skipped instance leaves nothing, and an entity the user took over is one of
//! the user already.
//!
//! What held an instance in its form was its seed. In its place every instance gets the relations of the seeds among
//! each other, between what repeats them there, one with every side in the instance (a point that only the step ran to
//! is none, as it goes with the step):
//!
//! | Between seeds | In an instance |
//! |---|---|
//! | a relation that names no axis of the sketch | the same |
//! | lines or points along an axis of the sketch, where the instance has that axis along one of the sketch | the same along that one: a quarter turn makes horizontal vertical |
//! | lines along an axis, where the instance has it along none | parallel to the first of them, and the first ones of two axes perpendicular to each other: a rectangle stays one |
//! | two points along an axis, where the instance has it along none | nothing: no line says the direction |
//! | a dimension without a unit, the fraction or the ratio that holds a point or a leg in its place | the same, with its expression |
//! | the distance of two lines, which makes them parallel | parallel |
//! | any other length, a radius, an angle, a fixed point | nothing: it is said of the seed, and every instance has a size and a place of its own from here on |

use std::collections::{BTreeMap, BTreeSet};

use pm_expression::{Expression, NumberKind};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, Transform, largest_exact};

use crate::constraint::{Constraint, GeometricConstraint, OnAxis, SketchConstraint, ValueConstraint};
use crate::error::SketchError;
use crate::id::{EntityId, PatternId, SketchPointId};
use crate::quantity::Axis;
use crate::sketch::Sketch;

use super::settle::{EntityImages, Images};
use super::{PlacedPaths, SketchPattern, Steps};

/// A relation of an instance: the condition, with its expression where it has one.
type Relation = (Constraint<SketchPointId, EntityId>, Option<Expression>);

/// The instances of a pattern by what they repeat.
struct Instances {
    points: Images,
    entities: EntityImages,
}

impl Instances {
    /// The constraint between what repeats its points and entities some `steps` on; none if one of them has no image
    /// there, e.g. as the user took it over.
    ///
    /// # Cost
    /// O(log (points + entities)).
    fn constraint(
        &self,
        sketch: &Sketch,
        constraint: &Constraint<SketchPointId, EntityId>,
        steps: Steps,
    ) -> Option<Constraint<SketchPointId, EntityId>> {
        let mapped = constraint.try_map(
            |&p| self.points.existing(sketch, p, steps).map_err(|_| ()),
            |&e| self.entities.get(&(e, steps)).copied().ok_or(()),
        );
        mapped.ok()
    }
}

/// The lines of an instance that are along an axis of the sketch in the seeds: the first along each axis, to which the
/// others are held.
#[derive(Default)]
struct Frame {
    firsts: [Option<EntityId>; Axis::ALL.len()],
}

impl Frame {
    /// Takes `line`, which repeats one along `axis` and is held along an axis of the sketch itself.
    fn hold(&mut self, axis: Axis, line: EntityId) {
        self.firsts[axis.index()].get_or_insert(line);
    }

    /// The relations that hold `line`, which repeats one along `axis`, to the lines taken before it.
    fn relate(&mut self, axis: Axis, line: EntityId) -> Vec<GeometricConstraint<SketchPointId, EntityId>> {
        if let Some(first) = self.firsts[axis.index()] {
            return vec![GeometricConstraint::Parallel {
                line_a: first,
                line_b: line,
            }];
        }
        let across = self.firsts.iter().flatten();
        let relations = across.map(|&other| GeometricConstraint::Perpendicular {
            curve_a: other,
            curve_b: line,
        });
        let relations = relations.collect();
        self.firsts[axis.index()] = Some(line);
        relations
    }
}

impl Sketch {
    /// Makes the instances of a pattern geometry of the user where they are, with the relations its seeds have among
    /// each other (module doc), and removes the pattern with its steps but for one another pattern needs. Where an
    /// earlier edit of the batch took the last seed away, nothing is left to dissolve.
    ///
    /// # Returns
    /// The names of the relations made: instance by instance, in each in the order of those of the seeds, the ones that
    /// hold lines to each other in the place of an axis last.
    ///
    /// # Preconditions
    /// The pattern exists.
    ///
    /// # Errors
    /// Those of [`Sketch::settle_patterns`], for what earlier edits of the batch changed.
    ///
    /// # Cost
    /// That of [`Sketch::settle_patterns`], and O(log) per instance and relation of the seeds.
    pub(crate) fn dissolve_pattern(&mut self, id: PatternId) -> Result<Vec<Name>, SketchError> {
        self.settle_patterns()?;
        if self.patterns_arena().try_get(id).is_none() {
            return Ok(Vec::new());
        }
        let relations = self.relations_in_instances(id);
        self.clear_instances(id);
        let steps: Vec<EntityId> = self.pattern(id).layout.steps().copied().collect();
        self.remove_pattern_only(id);
        for step in steps {
            if !self.is_needed_by_a_pattern(step) {
                self.delete_step(step);
            }
        }
        // The end of a step repeats the point the step starts at.
        let is_there = |(constraint, _): &Relation| constraint.points().iter().all(|&p| self.has_point(p));
        let relations: Vec<Relation> = relations.into_iter().filter(is_there).collect();
        let insert = |(constraint, expression): Relation| {
            let (relation, name) = self.insert_constraint(constraint);
            self.set_expression(relation, expression);
            name
        };
        Ok(relations.into_iter().map(insert).collect())
    }

    /// The relations every instance of a pattern gets when it is dissolved (module doc), without those it has already.
    ///
    /// # Preconditions
    /// The pattern is settled.
    ///
    /// # Cost
    /// O(points + entities + constraints), and O(log) per instance and relation of the seeds.
    fn relations_in_instances(&self, id: PatternId) -> Vec<Relation> {
        let pattern = self.pattern(id);
        let instances = Instances {
            points: Images::of(self, id),
            entities: self.entities_of_instances(id),
        };
        let of_seeds = self.relations_among_seeds(pattern, &instances.points);
        let along_axes = of_seeds.iter().filter_map(|(relation, _)| relation.on_axis());
        // One extent for all: whether an axis lies along another is said of the instance, not of each line.
        let extents = along_axes.map(|on_axis| self.extent_of(&on_axis));
        let extent = largest_exact(extents, 0.0, "an extent for a tolerance, of which any would do");
        let mut relations: Vec<Relation> = Vec::new();
        let mut paths = PlacedPaths::default();
        for steps in pattern.made() {
            let motion = self.motion_to(id, steps, self, &mut paths);
            let mut frame = Frame::default();
            // Lines the frame holds, once those along an axis of the sketch are in it.
            let mut turned: Vec<(Axis, EntityId)> = Vec::new();
            for (relation, expression) in &of_seeds {
                let Some(there) = instances.constraint(self, relation, steps) else {
                    continue;
                };
                let Some(on_axis) = there.on_axis() else {
                    relations.push((there, expression.clone()));
                    continue;
                };
                let axis = on_axis.axis();
                let along = self.axis_after(axis, &motion, extent);
                match (on_axis, along) {
                    (OnAxis::Line(_, line), Some(along)) => {
                        frame.hold(axis, line);
                        relations.push((Constraint::Geometric(OnAxis::Line(along, line).into()), None));
                    }
                    (OnAxis::Points(_, ends), Some(along)) => {
                        relations.push((Constraint::Geometric(OnAxis::Points(along, ends).into()), None));
                    }
                    (OnAxis::Line(_, line), None) => turned.push((axis, line)),
                    (OnAxis::Points(..), None) => {}
                }
            }
            for (axis, line) in turned {
                let held = frame.relate(axis, line).into_iter();
                relations.extend(held.map(|relation| (Constraint::Geometric(relation), None)));
            }
        }
        // One the user gave an instance as well as the seeds is there already.
        let first =
            |c: &Constraint<SketchPointId, EntityId>| (c.points().first().copied(), c.entities().first().copied());
        let mut there: BTreeMap<_, Vec<&Constraint<SketchPointId, EntityId>>> = BTreeMap::new();
        for (_, c) in self.constraints() {
            there.entry(first(&c.constraint)).or_default().push(&c.constraint);
        }
        relations.retain(|(relation, _)| there.get(&first(relation)).is_none_or(|had| !had.contains(&relation)));
        relations
    }

    /// The relations of the seeds of a pattern among each other that its instances keep (module doc), ascending by ID:
    /// those whose points are points of the seeds and whose entities are seeds.
    ///
    /// # Cost
    /// O(points of the seeds + constraints · log).
    fn relations_among_seeds(&self, pattern: &SketchPattern, images: &Images) -> Vec<Relation> {
        let ends = pattern
            .seeds
            .iter()
            .flat_map(|&seed| self.entity(seed).geometry.points());
        let points: BTreeSet<SketchPointId> = ends.chain(images.originals()).collect();
        let seeds: BTreeSet<EntityId> = pattern.seeds.iter().copied().collect();
        let kept = |relation: &SketchConstraint| match &relation.constraint {
            Constraint::Geometric(GeometricConstraint::Fix { .. }) => None,
            Constraint::Value(ValueConstraint::LineLineDistance { line_a, line_b, .. }) => {
                let [line_a, line_b] = [*line_a, *line_b];
                let parallel = GeometricConstraint::Parallel { line_a, line_b };
                Some((Constraint::Geometric(parallel), None))
            }
            Constraint::Value(_) if relation.constraint.number_kind() != Some(NumberKind::Plain) => None,
            constraint => Some((constraint.clone(), relation.expression.clone())),
        };
        self.constraints()
            .filter(|(_, c)| c.constraint.entities().iter().all(|e| seeds.contains(e)))
            .filter(|(_, c)| c.constraint.points().iter().all(|p| points.contains(p)))
            .filter_map(|(_, c)| kept(c))
            .collect()
    }

    /// The axis of the sketch along which `motion` lays the axis `axis`, in the same or the opposite direction, for
    /// something of the extent `size`: within the linear resolution over it. None if it lies along none.
    fn axis_after(&self, axis: Axis, motion: &Transform, size: f64) -> Option<Axis> {
        let turned = motion.apply_direction(axis.unit());
        let axes = &Axis::ALL[..self.dimension()];
        let along = |there: &&Axis| turned.is_parallel_within(there.unit(), size, LINEAR_RESOLUTION);
        axes.iter().find(along).copied()
    }

    /// The length of the line or the distance of the points that are along an axis.
    fn extent_of(&self, on_axis: &OnAxis<SketchPointId, EntityId>) -> f64 {
        let [a, b] = match on_axis {
            OnAxis::Line(_, line) => {
                let line = self.entity(*line).geometry.line();
                [line.start, line.end]
            }
            OnAxis::Points(_, ends) => *ends,
        };
        self.point(a).position.dist(self.point(b).position)
    }
}
