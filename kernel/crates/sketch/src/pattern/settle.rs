//! Bringing the instances of the patterns up to date with their seeds, after every batch of edits and every update of
//! the derivations.
//!
//! The patterns are settled in the order they were made, each on what the ones before it leave, so that a pattern of
//! instances finds its seeds as they are now. For each:
//!
//! 1. A seed that is gone is no seed any more. A pattern without seeds, or without one of its steps, its axis or its
//!    curve, goes.
//! 2. Every instance that is not skipped gets one entity per seed: the kind of the seed on the images of its points,
//!    made where they do not exist yet. One that exists keeps its ID, its name and the relations on it. An entity the
//!    user took over is not made; the points it stands on are kept where something uses them.
//! 3. A point that a cut took off a seed and that lies on its curve since (`PointOnCurve`, the sharp corner of a fillet
//!    or a chamfer) keeps its image in an instance as long as something hangs on it there or on an image of that in a
//!    later pattern, as it stays itself. A point of an instance on the curve of a seed does so only where it stays
//!    itself: one that goes, or becomes a point of the user, is followed by nothing. Where the user takes over the
//!    entity in that instance, the corner is held on the curve of that one ([`Sketch::own_entity`]).
//! 4. A point of an instance at which a seed ends, where a chain runs on from one instance to the next, stays as long
//!    as what it repeats is there, also where its instance is skipped or lies beyond the number: the images of the seed
//!    run on over it. So does one that is the sharp corner of a fillet or a chamfer at the end of a seed
//!    ([`Sketch::sharp_corners`]). Where what it repeats is gone, it becomes a point of the user before the instances
//!    are made.
//! 5. What is left over goes with the relations on it. A point on which an entity of the user ends, which is the sharp
//!    corner of a fillet or a chamfer, or which something else than a relation uses, becomes a point of the user where
//!    it is, with a new name.
//! 6. A point of the user on which nothing but entities of instances stood, e.g. the end of a step that is gone, goes
//!    with them, unless a point of an instance that stays repeats it: a seed can end on the image of an end of one of
//!    its own instances, and where that corner is cut, the seed and the instance leave both.
//!
//! A pattern whose step, axis, curve or seed would follow from its own instances is refused: it would be placed by
//! itself. So is one along a curve whose seed ends on one of its instances: the image of an image is none there
//! ([`PatternLayout::adds_up`]).

use std::collections::{BTreeMap, BTreeSet};

use crate::constraint::Constraint;
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::id::{ConstraintId, EntityId, PatternId, SketchPointId};
use crate::sketch::Sketch;

use super::{InstanceOf, PatternAxis, PatternLayout, PlacedPaths, Spacing, Steps};

/// The entities of the instances of one pattern, by what they repeat.
pub(super) type EntityImages = BTreeMap<(EntityId, Steps), EntityId>;

/// The points of the instances of one pattern, by what they repeat.
pub(super) struct Images {
    pattern: PatternId,
    points: BTreeMap<(SketchPointId, Steps), SketchPointId>,
    /// The ends of the steps that span one instance, each the image of the start of its step.
    ends: Vec<(SketchPointId, (SketchPointId, Steps))>,
    /// The curve the pattern goes along, kept from one image to the next.
    paths: PlacedPaths,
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
            PatternLayout::Along(_) => {}
        }
        Images {
            pattern,
            points,
            ends,
            paths: PlacedPaths::default(),
        }
    }

    /// What the point repeats, with the steps from it: a point of an instance its original, the end of a step that
    /// spans one instance its start, every other point itself; along a curve every point itself, as no point is the
    /// image of an image there.
    fn original(&self, sketch: &Sketch, point: SketchPointId) -> (SketchPointId, Steps) {
        let adds_up = sketch.pattern(self.pattern).layout.adds_up();
        match sketch.point(point).instance {
            Some(instance) if instance.pattern == self.pattern && adds_up => (instance.of, instance.steps),
            _ => self
                .ends
                .iter()
                .find(|(end, _)| *end == point)
                .map_or((point, Steps::SEED), |&(_, original)| original),
        }
    }

    /// The points of the seeds that an instance has an image of, once per image.
    pub fn originals(&self) -> impl Iterator<Item = SketchPointId> + '_ {
        self.points.keys().map(|&(of, _)| of)
    }

    /// The image of `point` some `steps` on, if it exists already: the original itself where they lead back to it in a
    /// full turn. Else what the image would repeat.
    pub fn existing(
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
                let at = sketch.point(instance.of).position;
                let motion = sketch.motion_to(self.pattern, instance.steps, sketch, &mut self.paths);
                let position = motion.apply_point(at);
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
    /// The points something else than a relation needs, and the sharp corners of fillets and chamfers.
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
        // A sharp corner that was cut ends nothing any more, but what cut it is held by the relations on it.
        uses.ends.extend(sketch.sharp_corners().into_keys());
        // A copy on another turn, a centre of a pattern and an original of another one end nothing, but need the point.
        uses.ends
            .extend(sketch.points().filter_map(|(_, p)| p.copy.map(|copy| copy.of)));
        for (_, pattern) in sketch.patterns() {
            if let Some(PatternAxis::Center(center)) = pattern.layout.axis() {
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
    /// [`SketchError::PatternOfItself`] with a pattern whose step, axis or seed follows from its own instances;
    /// [`SketchError::WrongEntityKind`] if a seed changed its kind and a relation on an instance of it needs the old
    /// one; [`SketchError::NotRepeatable`] with a seed that became a curve its points do not define.
    ///
    /// # Cost
    /// O(points + entities) per pattern and O(log) per point of an instance; O(constraints) per seed more where
    /// something goes. Once more after every pass that changed something. Nothing in a sketch without patterns.
    pub(crate) fn settle_patterns(&mut self) -> Result<bool, SketchError> {
        // What goes in one pass can have kept what goes in the next: with the curve of an instance goes the relation
        // that made a point a sharp corner of a seed. The first pass makes what is missing, every other one that
        // changes something only takes away, so they come to an end.
        let mut changed = false;
        while self.settle_patterns_once()? {
            changed = true;
        }
        Ok(changed)
    }

    /// One pass of [`Sketch::settle_patterns`] over all patterns, with what that returns and refuses.
    fn settle_patterns_once(&mut self) -> Result<bool, SketchError> {
        // One that lost what it follows from goes before any other is settled: what is freed there takes its images in
        // every pattern that is left along.
        let fallen: Vec<PatternId> = self
            .patterns()
            .map(|(id, _)| id)
            .filter(|&id| !self.stands(id))
            .collect();
        for &id in &fallen {
            self.remove_pattern(id);
        }
        let mut left = BTreeSet::new();
        let mut changed = self.remove_instances(
            |sketch, pattern| sketch.patterns_arena().try_get(pattern).is_none(),
            &mut left,
        );
        changed |= !fallen.is_empty();
        let ids: Vec<PatternId> = self.patterns().map(|(id, _)| id).collect();
        let mut kept = Vec::new();
        for id in ids {
            changed |= self.settle_pattern(id, &mut kept, &mut left)?;
        }
        changed |= self.remove_unused_images(kept, &mut left);
        self.remove_left_points(left);
        Ok(changed)
    }

    /// Whether one of `patterns` is gone or will go when the patterns are settled, as it lost what it repeats or what
    /// it follows from.
    ///
    /// # Cost
    /// O(seeds of the patterns).
    pub(crate) fn has_lost_one_of(&self, patterns: &[PatternId]) -> bool {
        let is_there = |&id: &PatternId| self.patterns_arena().try_get(id).is_some() && self.stands(id);
        !patterns.iter().all(is_there)
    }

    /// Whether the pattern has what it repeats and what it follows from: a seed, its steps and its axis or its curve.
    /// One that has not goes at the next settling, and until then nothing says where its instances lie.
    ///
    /// # Preconditions
    /// The pattern exists.
    ///
    /// # Cost
    /// O(seeds).
    pub(crate) fn stands(&self, id: PatternId) -> bool {
        let pattern = self.pattern(id);
        let has_center = match pattern.layout.axis() {
            Some(PatternAxis::Center(center)) => self.has_point(*center),
            Some(PatternAxis::Line(_)) | None => true,
        };
        has_center
            && pattern.layout.guide().is_none_or(|&guide| self.has_entity(guide))
            && pattern.seeds.iter().any(|&seed| self.has_entity(seed))
            && pattern.layout.steps().all(|&step| self.has_entity(step))
    }

    /// Settles one pattern, the ones before it settled already. Appends the points of its instances to `kept` that stay
    /// only as long as something uses them: those of an entity taken over and those cut off the seeds. Adds the points
    /// its instances need no more to `left`.
    ///
    /// # Errors
    /// Those of [`Sketch::settle_patterns`].
    fn settle_pattern(
        &mut self,
        id: PatternId,
        kept: &mut Vec<SketchPointId>,
        left: &mut BTreeSet<SketchPointId>,
    ) -> Result<bool, SketchError> {
        if !self.stands(id) {
            self.remove_pattern(id);
            self.remove_instances(|_, pattern| pattern == id, left);
            return Ok(true);
        }
        let mut pattern = self.pattern(id).clone();
        pattern.seeds.retain(|&seed| self.has_entity(seed));
        pattern.taken.retain(|(seed, _)| pattern.seeds.contains(seed));
        let lost = pattern != *self.pattern(id);
        if lost {
            *self.patterns_arena_mut().get_mut(id) = pattern.clone();
        }
        let mut changed = lost;
        // A point the seeds end on that repeats what is gone is freed first, as what it repeats is followed next.
        let run_on = self.ends_on_instances(&pattern.seeds, id);
        let mut wanted: BTreeSet<SketchPointId> = BTreeSet::new();
        for point in run_on {
            let of = self.point(point).instance.expect("a point of an instance").of;
            if self.has_point(of) {
                wanted.insert(point);
            } else {
                self.free_point(point);
                changed = true;
            }
        }
        self.refuse_circle(id)?;
        for &seed in &pattern.seeds {
            self.refuse_unrepeatable(seed)?;
        }
        let mut images = Images::of(self, id);
        let mut entities = self.entities_of_instances(id);
        let had = images.points.len();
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
                let existing = entities.remove(&(seed, steps));
                changed |= self.settle_entity(id, (seed, steps), geometry, existing, left)?;
            }
        }
        changed |= images.points.len() != had;
        // What was not asked for is left over.
        let left_over: BTreeSet<EntityId> = entities.into_values().collect();
        let taken = !pattern.taken.is_empty();
        let mut points = images.points;
        points.retain(|_, image| !wanted.contains(image));
        if taken {
            kept.extend(wanted);
        }
        if !points.is_empty() {
            let cut_off: BTreeSet<SketchPointId> = pattern
                .seeds
                .iter()
                .flat_map(|&seed| self.points_on_seed(seed))
                .collect();
            // A point on the curve of a seed that is itself one of an instance keeps its images only if it stays.
            let unwanted: BTreeSet<SketchPointId> = points.values().copied().collect();
            let mut of_those_that_stay: Vec<SketchPointId> = cut_off.difference(&unwanted).copied().collect();
            let images = Images::of(self, id);
            let mut of_cut_off: BTreeSet<SketchPointId> = BTreeSet::new();
            while let Some(point) = of_those_that_stay.pop() {
                for image in pattern
                    .made()
                    .filter_map(|steps| images.existing(self, point, steps).ok())
                {
                    if of_cut_off.insert(image) && unwanted.contains(&image) && cut_off.contains(&image) {
                        of_those_that_stay.push(image);
                    }
                }
            }
            points.retain(|_, image| {
                let stays = of_cut_off.contains(image);
                if stays {
                    kept.push(*image);
                }
                !stays
            });
        }
        if !left_over.is_empty() || !points.is_empty() {
            self.remove_left_over(&left_over, points.into_values().collect(), left);
            changed = true;
        }
        Ok(changed)
    }

    /// The entities the instances of a pattern have.
    ///
    /// # Cost
    /// O(entities).
    pub(super) fn entities_of_instances(&self, id: PatternId) -> EntityImages {
        self.entities()
            .filter_map(|(e, entity)| {
                let instance = entity.instance.filter(|i| i.pattern == id)?;
                Some(((instance.of, instance.steps), e))
            })
            .collect()
    }

    /// The points that lie on the curve of a seed by the structure of the sketch ([`Sketch::points_on`]): of an entity
    /// of an instance also the images of those on the curve of its original, whatever point stands for one
    /// ([`Images::existing`]).
    ///
    /// # Cost
    /// O(points + constraints) per pattern the seed comes through.
    pub(super) fn points_on_seed(&self, seed: EntityId) -> BTreeSet<SketchPointId> {
        let mut points: BTreeSet<SketchPointId> = self.points_on(seed).collect();
        if let Some(instance) = self.entity(seed).instance {
            let images = Images::of(self, instance.pattern);
            let of_original = self.points_on_seed(instance.of).into_iter();
            points.extend(of_original.filter_map(|p| images.existing(self, p, instance.steps).ok()));
        }
        points
    }

    /// Removes those of `candidates`, points of instances in the order of their patterns, that nothing uses: no entity,
    /// no relation and no image of them in a later pattern that stays itself. Adds what they repeat to `left`. True if
    /// one went.
    ///
    /// # Cost
    /// O(points + entities + constraints), nothing without candidates.
    fn remove_unused_images(&mut self, candidates: Vec<SketchPointId>, left: &mut BTreeSet<SketchPointId>) -> bool {
        if candidates.is_empty() {
            return false;
        }
        let uses = Uses::of(self);
        let mut images: BTreeMap<SketchPointId, usize> = BTreeMap::new();
        for (_, p) in self.points() {
            if let Some(instance) = p.instance {
                *images.entry(instance.of).or_default() += 1;
            }
        }
        let mut changed = false;
        // An image comes after its original, so the last ones go first.
        for point in candidates.into_iter().rev() {
            let Some(instance) = self.try_point(point).and_then(|p| p.instance) else {
                continue;
            };
            let used = uses.ends.contains(&point)
                || uses.on_points.contains_key(&point)
                || images.get(&point).is_some_and(|&count| count > 0);
            if !used {
                changed = true;
                self.remove_point(point);
                left.insert(instance.of);
                *images.get_mut(&instance.of).expect("the image was counted") -= 1;
            }
        }
        changed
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

    /// Makes or updates the entity that repeats a seed some steps on: `geometry` in place of what `existing` stands on.
    /// Adds the points it stood on to `left`.
    fn settle_entity(
        &mut self,
        pattern: PatternId,
        (seed, steps): (EntityId, Steps),
        geometry: EntityGeometry<SketchPointId>,
        existing: Option<EntityId>,
        left: &mut BTreeSet<SketchPointId>,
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
            left.extend(stood_on);
        }
        Ok(moved)
    }

    /// Removes those of `points`, which instances needed, that nothing uses any more, that no point of an instance
    /// repeats and that are none of an instance themselves. Called once every pattern is settled: until then a point of
    /// an instance that repeats one of them may still go.
    ///
    /// # Cost
    /// O(points of `points` · (entities + constraints + points)).
    fn remove_left_points(&mut self, points: BTreeSet<SketchPointId>) {
        let own: Vec<SketchPointId> = points
            .into_iter()
            .filter(|&p| self.has_point(p) && self.point(p).instance.is_none() && !self.is_repeated_point(p))
            .collect();
        self.remove_unused(&own);
    }

    /// Removes every instance of the patterns `gone` picks. Adds what they needed to `left`. True if there was one.
    fn remove_instances(
        &mut self,
        gone: impl Fn(&Sketch, PatternId) -> bool,
        left: &mut BTreeSet<SketchPointId>,
    ) -> bool {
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
            return false;
        }
        self.remove_left_over(&entities, points, left);
        true
    }

    /// Removes `entities` of instances with the relations on them, and their copies on other turns; then each of
    /// `points` with the relations on it, or makes it a point of the user where something else than a relation uses it.
    /// Adds what the entities stood on and what the points repeated to `left`.
    ///
    /// # Cost
    /// O(points + entities + constraints), and O(log) per object that goes.
    fn remove_left_over(
        &mut self,
        entities: &BTreeSet<EntityId>,
        points: Vec<SketchPointId>,
        left: &mut BTreeSet<SketchPointId>,
    ) {
        let uses = Uses::of(self);
        for &entity in entities {
            left.extend(self.entity(entity).geometry.points());
            for &copy in uses.copies.get(&entity).into_iter().flatten() {
                self.delete_entity(copy);
            }
            for &relation in uses.on_entities.get(&entity).into_iter().flatten() {
                // One on two of these entities went with the first.
                if self.has_constraint(relation) {
                    self.delete_constraint(relation);
                }
            }
            self.remove_entity_only(entity);
        }
        // The entities that are left say what the points still end.
        let uses = if entities.is_empty() { uses } else { Uses::of(self) };
        let mut gone: BTreeSet<ConstraintId> = BTreeSet::new();
        let mut freed = Vec::new();
        for point in points {
            left.extend(self.point(point).instance.map(|i| i.of));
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
        for point in freed {
            self.free_point(point);
        }
    }

    /// Makes a point of an instance one of the user where it is, with a new name and all that uses it.
    fn free_point(&mut self, point: SketchPointId) {
        let (free, _) = self.insert_point(self.point(point).position);
        self.replace_point(free, point);
    }

    /// The points of instances of `pattern` that `seeds` stand on, or that are the sharp corner of a fillet or a
    /// chamfer at the end of one, ascending. Along a curve no such corner, as nothing repeats an instance there.
    ///
    /// # Cost
    /// O(points of the seeds + constraints).
    fn ends_on_instances(&self, seeds: &[EntityId], pattern: PatternId) -> BTreeSet<SketchPointId> {
        let points = seeds.iter().flat_map(|&seed| self.entity(seed).geometry.points());
        let corners = match self.pattern(pattern).layout.adds_up() {
            true => self.sharp_corners(),
            false => BTreeMap::new(),
        };
        let of_seeds = corners
            .into_iter()
            .filter(|(_, segments)| segments.iter().any(|segment| seeds.contains(segment)));
        points
            .chain(of_seeds.map(|(corner, _)| corner))
            .filter(|&p| self.point(p).instance.is_some_and(|i| i.pattern == pattern))
            .collect()
    }

    /// Refuses a pattern whose step, axis, curve or seed follows from one of its own instances, and one along a curve
    /// whose seed ends on one. A seed may end on an instance of a pattern that is settled later and whose original is
    /// gone: that point follows from nothing and is freed when its pattern is settled.
    ///
    /// # Errors
    /// [`SketchError::PatternOfItself`] with the pattern.
    ///
    /// # Cost
    /// That of [`Sketch::patterns_behind`] for the points of the seeds.
    fn refuse_circle(&self, id: PatternId) -> Result<(), SketchError> {
        let pattern = self.pattern(id);
        let own = |instance: Option<PatternId>| instance.is_some_and(|p| p >= id);
        let circle = || Err(SketchError::PatternOfItself(pattern.name.clone()));
        if pattern
            .seeds
            .iter()
            .chain(pattern.layout.guide())
            .any(|&entity| own(self.entity(entity).instance.map(|i| i.pattern)))
        {
            return circle();
        }
        if !pattern.layout.adds_up() && !self.ends_on_instances(&pattern.seeds, id).is_empty() {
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
        match self.patterns_behind(open).contains(&id) {
            true => circle(),
            false => Ok(()),
        }
    }

    /// The patterns the places of `points` follow from: those the points are instances of, and those that their
    /// originals and what moves these patterns follow from in turn. A point and a pattern that are gone follow from
    /// nothing.
    ///
    /// # Cost
    /// O(points · patterns they come through).
    fn patterns_behind(&self, points: Vec<SketchPointId>) -> BTreeSet<PatternId> {
        let mut open = points;
        let mut seen: BTreeSet<SketchPointId> = BTreeSet::new();
        let mut behind = BTreeSet::new();
        while let Some(point) = open.pop() {
            if !self.has_point(point) || !seen.insert(point) {
                continue;
            }
            let p = self.point(point);
            open.extend(p.copy.map(|copy| copy.of));
            if let Some(instance) = p.instance {
                open.push(instance.of);
                if self.patterns_arena().try_get(instance.pattern).is_some() && behind.insert(instance.pattern) {
                    open.extend(self.points_of_steps(instance.pattern));
                }
            }
        }
        behind
    }

    /// Whether `entity` can end on `point` without a pattern that would then follow from itself: one that repeats the
    /// entity or follows it ([`PatternLayout::guide`]), or an image of it, and that the place of the point follows from.
    /// A pattern whose steps add up may repeat what ends on its own instances: such an image is one of the original. That
    /// does not go for one that also repeats an image of the entity: the end of that image is one of another pattern, of
    /// what the pattern itself repeats.
    ///
    /// # Preconditions
    /// The entity and the point exist.
    ///
    /// # Cost
    /// O(seeds of the patterns) with the origins of each, and that of the patterns the point comes through.
    pub(crate) fn can_end_on(&self, entity: EntityId, point: SketchPointId) -> bool {
        let of_itself = self.point(point).instance.and_then(|instance| {
            let pattern = self.patterns_arena().try_get(instance.pattern)?;
            let is_of_entity = |seed: EntityId| self.origins_of_entity(seed).any(|origin| origin == entity);
            let mut images = pattern.seeds.iter().filter(|&&e| self.has_entity(e) && is_of_entity(e));
            let is_alone = images.next() == Some(&entity) && images.next().is_none();
            (pattern.layout.adds_up() && is_alone).then_some(instance)
        });
        let follows_from = match of_itself {
            Some(instance) => {
                let mut points = self.points_of_steps(instance.pattern);
                points.push(instance.of);
                points
            }
            None => vec![point],
        };
        !self.patterns_behind(follows_from).into_iter().any(|id| {
            let pattern = self.pattern(id);
            let mut taken = pattern.seeds.iter().chain(pattern.layout.guide());
            taken.any(|&e| self.has_entity(e) && self.origins_of_entity(e).any(|origin| origin == entity))
        })
    }

    /// Whether the place of `point` follows from how far `entity` reaches: through a pattern that goes along it or an
    /// image of it, or lies about one ([`PatternLayout::guide`]).
    ///
    /// # Preconditions
    /// The entity and the point exist.
    ///
    /// # Cost
    /// O(patterns), and that of the patterns the point comes through, with the origins of what each follows.
    pub(crate) fn follows_from_extent(&self, point: SketchPointId, entity: EntityId) -> bool {
        self.patterns_behind(vec![point]).into_iter().any(|id| {
            let guide = self.pattern(id).layout.guide().filter(|&&guide| self.has_entity(guide));
            guide.is_some_and(|&guide| self.origins_of_entity(guide).any(|origin| origin == entity))
        })
    }

    /// The points the motions of a pattern follow from: those of its steps and of its axis or its curve.
    fn points_of_steps(&self, id: PatternId) -> Vec<SketchPointId> {
        let layout = &self.pattern(id).layout;
        let mut points: Vec<SketchPointId> = layout
            .steps()
            .filter(|&&step| self.has_entity(step))
            .flat_map(|&step| self.entity(step).geometry.points())
            .collect();
        if layout.guide().is_none_or(|&guide| self.has_entity(guide)) {
            points.extend(self.points_of_guide(layout));
        }
        points
    }
}
