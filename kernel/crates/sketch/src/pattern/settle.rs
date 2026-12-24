//! Bringing the instances of the patterns up to date with their seeds, after every batch of edits and every update of
//! the derivations.
//!
//! The patterns are settled in the order they were made, each on what the ones before it leave, so that a pattern of
//! instances finds its seeds as they are now. For each:
//!
//! 1. A seed that is gone is no seed any more. A pattern without seeds, or without one of its steps or its centre,
//!    goes.
//! 2. Every instance that is not skipped gets one entity per seed: the kind of the seed on the images of its points,
//!    made where they do not exist yet. One that exists keeps its ID, its name and the relations on it. An entity the
//!    user took over is not made; the points it stands on are kept where something uses them.
//! 3. A point that a cut took off a seed and that lies on its curve since (`PointOnCurve`, the sharp corner of a fillet
//!    or a chamfer) keeps its image in an instance as long as something hangs on it there, as it stays itself.
//! 4. What is left over goes with the relations on it. A point on which an entity of the user ends, or which something
//!    else than a relation uses, becomes a point of the user where it is, with a new name.
//!
//! A pattern whose step, centre or seed would follow from its own instances is refused: it would be placed by itself.

use std::collections::{BTreeMap, BTreeSet};

use crate::constraint::Constraint;
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::id::{ConstraintId, EntityId, PatternId, SketchPointId};
use crate::sketch::Sketch;

use super::{InstanceOf, PatternLayout, Spacing, Steps};

/// The points of the instances of one pattern, by what they repeat.
pub(super) struct Images {
    pattern: PatternId,
    points: BTreeMap<(SketchPointId, Steps), SketchPointId>,
    /// The ends of the steps that span one instance, each the image of the start of its step.
    ends: Vec<(SketchPointId, (SketchPointId, Steps))>,
}

impl Images {
    /// The points the instances of `pattern` have in `sketch`.
    ///
    /// # Cost
    /// O(points).
    pub fn of(sketch: &Sketch, pattern: PatternId) -> Images {
        let points = sketch
            .points()
            .filter_map(|(id, p)| {
                let instance = p.instance.filter(|i| i.pattern == pattern)?;
                Some(((instance.of, instance.steps), id))
            })
            .collect();
        let ends_of = |step: EntityId| sketch.entity(step).geometry.ends().expect("a step has two ends");
        let mut ends = Vec::new();
        match &sketch.pattern(pattern).layout {
            PatternLayout::Linear { first, second } => {
                let ways = [(1, 0), (0, 1)].map(|(first, second)| Steps { first, second });
                for (direction, way) in [Some(first), second.as_ref()].into_iter().zip(ways) {
                    if let Some(d) = direction
                        && d.spacing == Spacing::Step
                    {
                        let (from, to) = ends_of(d.step);
                        ends.push((to, (from, way)));
                    }
                }
            }
            PatternLayout::Circular { turn, .. } => {
                if let Some(turn) = turn
                    && turn.spacing == Spacing::Step
                {
                    let (from, to) = ends_of(turn.step);
                    ends.push((to, (from, Steps { first: 1, second: 0 })));
                }
            }
        }
        Images { pattern, points, ends }
    }

    /// What the point repeats, with the steps from it: a point of an instance its original, the end of a step that
    /// spans one instance its start, every other point itself.
    fn original(&self, sketch: &Sketch, point: SketchPointId) -> (SketchPointId, Steps) {
        match sketch.point(point).instance {
            Some(instance) if instance.pattern == self.pattern => (instance.of, instance.steps),
            _ => self
                .ends
                .iter()
                .find(|(end, _)| *end == point)
                .map_or((point, Steps::SEED), |&(_, original)| original),
        }
    }

    /// The image of `point` some `steps` on, if it exists already: the original itself where they lead back to it in a
    /// full turn.
    fn existing(
        &self,
        sketch: &Sketch,
        point: SketchPointId,
        steps: Steps,
    ) -> Result<SketchPointId, InstanceOf<SketchPointId>> {
        let (of, from) = self.original(sketch, point);
        let steps = sketch.pattern(self.pattern).within_turn(from.and(steps));
        if steps.is_seed() {
            return Ok(of);
        }
        if let Some((end, _)) = self.ends.iter().find(|(_, original)| *original == (of, steps)) {
            return Ok(*end);
        }
        self.points.get(&(of, steps)).copied().ok_or(InstanceOf {
            pattern: self.pattern,
            of,
            steps,
        })
    }

    /// The image of `point` some `steps` on, made where it does not exist yet, at the place the seed and the step give
    /// it as they stand.
    ///
    /// # Cost
    /// O(log points).
    pub fn image(&mut self, sketch: &mut Sketch, point: SketchPointId, steps: Steps) -> SketchPointId {
        match self.existing(sketch, point, steps) {
            Ok(image) => image,
            Err(instance) => {
                let pattern = &sketch.pattern(self.pattern).name;
                let name = Sketch::instance_name(pattern, &sketch.point(instance.of).name, instance.steps.index());
                let at = sketch.point(instance.of).position.xy();
                let position = sketch.place_in(self.pattern, at, instance.steps);
                let id = sketch.insert_named_point(name, position);
                sketch.set_point_instance(id, instance);
                self.points.insert((instance.of, instance.steps), id);
                id
            }
        }
    }
}

/// What uses the points and entities of a sketch, gathered once.
struct Uses {
    /// The points something else than a relation needs.
    ends: BTreeSet<SketchPointId>,
    on_points: BTreeMap<SketchPointId, Vec<ConstraintId>>,
    on_entities: BTreeMap<EntityId, Vec<ConstraintId>>,
    /// The copies of entities on other turns of a Surface Sketch, by their originals.
    copies: BTreeMap<EntityId, Vec<EntityId>>,
}

impl Uses {
    /// # Cost
    /// O(points + entities + constraints).
    fn of(sketch: &Sketch) -> Uses {
        let mut uses = Uses {
            ends: BTreeSet::new(),
            on_points: BTreeMap::new(),
            on_entities: BTreeMap::new(),
            copies: BTreeMap::new(),
        };
        for (id, e) in sketch.entities() {
            uses.ends.extend(e.geometry.points());
            if let Some(copy) = e.copy {
                uses.copies.entry(copy.of).or_default().push(id);
            }
        }
        // A copy on another turn, a centre of a pattern and an original of another one end nothing, but need the point.
        uses.ends
            .extend(sketch.points().filter_map(|(_, p)| p.copy.map(|copy| copy.of)));
        for (_, pattern) in sketch.patterns() {
            if let PatternLayout::Circular { center, .. } = &pattern.layout {
                uses.ends.insert(*center);
            }
        }
        for (id, c) in sketch.constraints() {
            let constraint: &Constraint<SketchPointId, EntityId> = &c.constraint;
            for p in constraint.points() {
                uses.on_points.entry(p).or_default().push(id);
            }
            for e in constraint.entities() {
                uses.on_entities.entry(e).or_default().push(id);
            }
        }
        uses
    }
}

impl Sketch {
    /// Brings the instances of every pattern up to date (module doc).
    ///
    /// # Returns
    /// True if a point, an entity or a pattern was made, went or changed what it stands on.
    ///
    /// # Errors
    /// [`SketchError::PatternOfItself`] with a pattern whose step, centre or seed follows from its own instances;
    /// [`SketchError::WrongEntityKind`] if a seed changed its kind and a relation on an instance of it needs the old
    /// one; [`SketchError::NotRepeatable`] with a seed that became a curve its points do not define.
    ///
    /// # Cost
    /// O(points + entities) per pattern and O(log) per point of an instance; O(constraints) per seed more where
    /// something goes.
    /// Nothing in a sketch without patterns.
    pub(crate) fn settle_patterns(&mut self) -> Result<bool, SketchError> {
        let mut changed =
            self.remove_instances(|sketch, pattern| sketch.patterns_arena().try_get(pattern).is_none())?;
        let ids: Vec<PatternId> = self.patterns().map(|(id, _)| id).collect();
        for id in ids {
            changed |= self.settle_pattern(id)?;
        }
        Ok(changed)
    }

    /// Settles one pattern, the ones before it settled already.
    ///
    /// # Errors
    /// Those of [`Sketch::settle_patterns`].
    fn settle_pattern(&mut self, id: PatternId) -> Result<bool, SketchError> {
        let mut pattern = self.pattern(id).clone();
        pattern.seeds.retain(|&seed| self.has_entity(seed));
        pattern.taken.retain(|(seed, _)| pattern.seeds.contains(seed));
        let center = match &pattern.layout {
            PatternLayout::Circular { center, .. } => self.has_point(*center),
            PatternLayout::Linear { .. } => true,
        };
        if pattern.seeds.is_empty() || !center || !pattern.layout.steps().all(|&step| self.has_entity(step)) {
            self.remove_pattern(id);
            self.remove_instances(|_, pattern| pattern == id)?;
            return Ok(true);
        }
        let lost = pattern != *self.pattern(id);
        if lost {
            *self.patterns_arena_mut().get_mut(id) = pattern.clone();
        }
        self.refuse_circle(id)?;
        for &seed in &pattern.seeds {
            self.refuse_unrepeatable(seed)?;
        }
        let mut images = Images::of(self, id);
        let mut entities: BTreeMap<(EntityId, Steps), EntityId> = self
            .entities()
            .filter_map(|(e, entity)| {
                let instance = entity.instance.filter(|i| i.pattern == id)?;
                Some(((instance.of, instance.steps), e))
            })
            .collect();
        let had = (images.points.len(), entities.len());
        let mut changed = lost;
        let mut wanted: BTreeSet<SketchPointId> = BTreeSet::new();
        for steps in pattern.made() {
            for &seed in &pattern.seeds {
                let geometry = self.entity(seed).geometry.clone();
                if pattern.taken.contains(&(seed, steps)) {
                    wanted.extend(
                        geometry
                            .points()
                            .into_iter()
                            .filter_map(|p| images.existing(self, p, steps).ok()),
                    );
                    continue;
                }
                let geometry = geometry.map(|&p| images.image(self, p, steps));
                wanted.extend(geometry.points());
                changed |= self.settle_entity(id, seed, steps, geometry, entities.remove(&(seed, steps)))?;
            }
        }
        changed |= images.points.len() != had.0;
        // What was not asked for is left over.
        let left: BTreeSet<EntityId> = entities.into_values().collect();
        let taken = !pattern.taken.is_empty();
        let mut points = images.points;
        points.retain(|_, image| !wanted.contains(image));
        // On the points of an entity taken over, and on those cut off the seeds, nothing may be left.
        let mut kept = if taken { wanted } else { BTreeSet::new() };
        if !points.is_empty() {
            let cut_off: BTreeSet<SketchPointId> =
                pattern.seeds.iter().flat_map(|&seed| self.points_on(seed)).collect();
            let made: BTreeSet<Steps> = pattern.made().collect();
            points.retain(|(of, steps), image| {
                let stays = cut_off.contains(of) && made.contains(steps);
                if stays {
                    kept.insert(*image);
                }
                !stays
            });
        }
        if !left.is_empty() || !points.is_empty() || !kept.is_empty() {
            changed |= self.remove_left_over(&left, points.into_values().collect(), kept);
        }
        Ok(changed)
    }

    /// Makes the entity that repeats `seed` in the instance `steps` away, on the images of its points.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for a seed that is degenerate.
    pub(super) fn make_instance_entity(
        &mut self,
        pattern: PatternId,
        seed: EntityId,
        steps: Steps,
        geometry: EntityGeometry<SketchPointId>,
    ) -> Result<EntityId, SketchError> {
        let name = Sketch::instance_name(&self.pattern(pattern).name, &self.entity(seed).name, steps.index());
        let id = self.insert_checked_entity(name, geometry, self.entity(seed).construction)?;
        let instance = InstanceOf {
            pattern,
            of: seed,
            steps,
        };
        self.set_entity_instance(id, instance);
        Ok(id)
    }

    /// Makes or updates one entity of an instance: `geometry` in place of what `existing` stands on.
    fn settle_entity(
        &mut self,
        pattern: PatternId,
        seed: EntityId,
        steps: Steps,
        geometry: EntityGeometry<SketchPointId>,
        existing: Option<EntityId>,
    ) -> Result<bool, SketchError> {
        let Some(existing) = existing else {
            self.make_instance_entity(pattern, seed, steps, geometry)?;
            return Ok(true);
        };
        let construction = self.entity(seed).construction;
        if self.entity(existing).construction != construction {
            self.set_construction(existing, construction);
        }
        if self.entity(existing).geometry == geometry {
            return Ok(false);
        }
        let stood_on = self.entity(existing).geometry.points();
        let moved = stood_on != geometry.points();
        self.set_geometry(existing, geometry);
        for c in self.constraints_on_entity(existing) {
            self.check_constraint(&self.constraint(c).constraint)?;
        }
        if moved {
            self.leave(stood_on);
        }
        Ok(moved)
    }

    /// Removes those of `points`, on which an entity of an instance stood, that nothing uses any more and that are none
    /// of an instance themselves: the end of a step that is gone.
    fn leave(&mut self, points: impl IntoIterator<Item = SketchPointId>) {
        let mut own: Vec<SketchPointId> = points
            .into_iter()
            .filter(|&p| self.has_point(p) && self.point(p).instance.is_none())
            .collect();
        own.sort_unstable();
        own.dedup();
        self.remove_unused(&own);
    }

    /// Removes every instance of the patterns `gone` picks.
    fn remove_instances(&mut self, gone: impl Fn(&Sketch, PatternId) -> bool) -> Result<bool, SketchError> {
        let of_gone = |pattern: Option<PatternId>| pattern.is_some_and(|p| gone(self, p));
        let entities: BTreeSet<EntityId> = self
            .entities()
            .filter(|(_, e)| of_gone(e.instance.map(|i| i.pattern)))
            .map(|(id, _)| id)
            .collect();
        let points: Vec<SketchPointId> = self
            .points()
            .filter(|(_, p)| of_gone(p.instance.map(|i| i.pattern)))
            .map(|(id, _)| id)
            .collect();
        if entities.is_empty() && points.is_empty() {
            return Ok(false);
        }
        self.remove_left_over(&entities, points, BTreeSet::new());
        Ok(true)
    }

    /// Removes the entities `left` of instances with the relations on them, and their copies on other turns; then each
    /// of `points` with the relations on it, or makes it a point of the user where something else than a relation uses
    /// it; then each of `kept` that nothing uses at all, and what the entities stood on beside the points of instances.
    /// True if something went.
    ///
    /// # Cost
    /// O(points + entities + constraints), and O(log) per object that goes.
    fn remove_left_over(
        &mut self,
        left: &BTreeSet<EntityId>,
        points: Vec<SketchPointId>,
        kept: BTreeSet<SketchPointId>,
    ) -> bool {
        let uses = Uses::of(self);
        let mut gone: BTreeSet<ConstraintId> = BTreeSet::new();
        let mut stood_on: BTreeSet<SketchPointId> = BTreeSet::new();
        for &entity in left {
            stood_on.extend(self.entity(entity).geometry.points());
            for &copy in uses.copies.get(&entity).into_iter().flatten() {
                self.delete_entity(copy);
            }
            gone.extend(uses.on_entities.get(&entity).into_iter().flatten());
            self.remove_entity_only(entity);
        }
        let mut changed = !left.is_empty();
        // The entities that are left say what the points still end.
        let uses = if left.is_empty() { uses } else { Uses::of(self) };
        let mut freed = Vec::new();
        for point in points {
            changed = true;
            if uses.ends.contains(&point) {
                freed.push(point);
            } else {
                gone.extend(uses.on_points.get(&point).into_iter().flatten());
                self.remove_point(point);
            }
        }
        for c in gone {
            if self.has_constraint(c) {
                self.delete_constraint(c);
            }
        }
        self.leave(stood_on);
        for point in freed {
            let (free, _) = self.insert_point(self.point(point).position);
            self.replace_point(free, point);
        }
        for point in kept {
            let related = |c: &ConstraintId| self.has_constraint(*c);
            let used =
                uses.ends.contains(&point) || uses.on_points.get(&point).is_some_and(|on| on.iter().any(related));
            if !used && self.has_point(point) && self.point(point).instance.is_some() {
                changed = true;
                self.remove_point(point);
            }
        }
        changed
    }

    /// Refuses a pattern whose step, centre or seed follows from one of its own instances.
    ///
    /// # Errors
    /// [`SketchError::PatternOfItself`] with the pattern.
    ///
    /// # Cost
    /// O(points of the seeds · patterns they come through).
    fn refuse_circle(&self, id: PatternId) -> Result<(), SketchError> {
        let pattern = self.pattern(id);
        let own = |instance: Option<PatternId>| instance.is_some_and(|p| p >= id);
        let circle = || Err(SketchError::PatternOfItself(pattern.name.clone()));
        if pattern
            .seeds
            .iter()
            .any(|&seed| own(self.entity(seed).instance.map(|i| i.pattern)))
        {
            return circle();
        }
        let mut open: Vec<SketchPointId> = self.points_of_steps(id);
        for &seed in &pattern.seeds {
            open.extend(
                self.entity(seed)
                    .geometry
                    .points()
                    .into_iter()
                    .map(|p| match self.point(p).instance {
                        Some(instance) if instance.pattern == id => instance.of,
                        _ => p,
                    }),
            );
        }
        let mut seen: BTreeSet<SketchPointId> = BTreeSet::new();
        while let Some(point) = open.pop() {
            if !seen.insert(point) {
                continue;
            }
            let p = self.point(point);
            if let Some(copy) = p.copy {
                open.push(copy.of);
            }
            if let Some(instance) = p.instance {
                if instance.pattern == id {
                    return circle();
                }
                open.push(instance.of);
                if self.patterns_arena().try_get(instance.pattern).is_some() {
                    open.extend(self.points_of_steps(instance.pattern));
                }
            }
        }
        Ok(())
    }

    /// The points the motions of a pattern follow from: the ends of its steps and its centre.
    fn points_of_steps(&self, id: PatternId) -> Vec<SketchPointId> {
        let layout = &self.pattern(id).layout;
        let mut points: Vec<SketchPointId> = layout
            .steps()
            .filter(|&&step| self.has_entity(step))
            .flat_map(|&step| self.entity(step).geometry.points())
            .collect();
        if let PatternLayout::Circular { center, .. } = layout {
            points.push(*center);
        }
        points
    }
}
