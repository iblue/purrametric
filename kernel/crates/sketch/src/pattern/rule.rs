//! What an edit does to a pattern.
//!
//! | The edit | On a seed | On an entity of an instance |
//! |---|---|---|
//! | trim, split, extend, fillet, chamfer | the seed changes, and with it every instance: its pieces are seeds in its place, and what joins two seeds is one | an entity of the user takes its place ([`Sketch::own_entity`]) and is changed; every other instance stays |
//! | delete it, or a point it needs | its instances go; with the last seed the pattern | the instance is skipped |
//! | another form of a spline, another text | every instance follows | refused: [`SketchError::FollowsSeed`] |
//! | a relation, a dimension, a merge with a free point, a drag | moves the seed | moves the seed and the step |
//!
//! **An entity taken over** stands on the points of the instance and is named as a piece of the entity it replaces, so
//! that references find it. It follows the pattern through these points, and where a cut takes one off, by the relation
//! that keeps the point on it ([`crate::cut_off`]). The pattern notes that it makes no entity there
//! ([`crate::SketchPattern::taken`]) until the instance is skipped and brought back. The legs of a spline or a conic in
//! that instance are taken over with it.
//!
//! **The legs of a seed** are seeds of their own, where they are repeated. The pieces of one whose legs are have theirs
//! repeated as well ([`Sketch::replace_seed_legs`]).
//!
//! **A step** is neither cut nor split: every instance would move. Deleting it deletes the pattern. At a corner it is
//! no segment, so that the corner it starts at can be rounded.
//!
//! An entity of an offset is taken over by the same edits ([`crate::released`]).

use std::collections::{BTreeMap, BTreeSet};

use crate::constraint::{Constraint, GeometricConstraint};
use crate::entity::{EntityGeometry, TurnCopy};
use crate::error::SketchError;
use crate::id::{EntityId, PatternId, SketchObject, SketchPointId};
use crate::sketch::Sketch;

use super::settle::Images;
use super::{InstanceOf, PatternAxis, PatternLayout, Steps};

impl Sketch {
    /// The entity an edit of its extent changes: the entity itself, one of an offset made one of the user first
    /// ([`Sketch::own_offset_entity`]), or in the place of one of an instance a new one of
    /// the user on the same points (module doc), with its relations; a circle keeps the radius of its seed by an
    /// `EqualRadius`. The legs of a spline or a conic in that instance come with it, as they go with it. What repeats
    /// the replaced one in a later pattern repeats the new one, with the relations on it, and a pattern about the
    /// replaced one lies about the new one; a point that lay on it as the image of one a cut took off, e.g. of a sharp
    /// corner, and that such a pattern repeats as well, is held on it.
    ///
    /// # Errors
    /// [`SketchError::StepOfPattern`] with a step; those of [`Sketch::own_offset_entity`].
    ///
    /// # Cost
    /// O(1) for an entity of no instance and no offset, that of [`Sketch::own_offset_entity`] for one of an offset,
    /// else O(entities + constraints).
    pub(crate) fn own_entity(&mut self, id: EntityId) -> Result<EntityId, SketchError> {
        if self.is_step(id) {
            return Err(SketchError::StepOfPattern(self.entity(id).name.clone()));
        }
        let entity = self.entity(id).clone();
        let Some(instance) = entity.instance else {
            self.own_offset_entity(id)?;
            return Ok(id);
        };
        for leg in self.legs_of(id) {
            let there = self.entity(leg).instance;
            if there.is_some_and(|leg| (leg.pattern, leg.steps) == (instance.pattern, instance.steps)) {
                self.own_entity(leg)?;
            }
        }
        let name = self.piece_name(&entity.name);
        let own = self.insert_entity(name, entity.geometry.clone(), entity.construction);
        for c in self.constraints_on_entity(id) {
            let moved = self
                .constraint(c)
                .constraint
                .map(|p| *p, |e| if *e == id { own } else { *e });
            self.set_constraint(c, moved);
        }
        for point in self.repeated_points_on(id) {
            if !self.is_on_curve(point, own) {
                self.hold_on(point, own);
            }
        }
        for copy in self.copies_of_entity(id) {
            let turn = self.entity(copy).copy.expect("a copy of the instance is a copy").turn;
            self.set_entity_copy(copy, TurnCopy { of: own, turn });
        }
        if let EntityGeometry::Circle(_) = entity.geometry {
            let equal = GeometricConstraint::EqualRadius { a: instance.of, b: own };
            self.insert_constraint(Constraint::Geometric(equal));
        }
        self.replace_in_patterns(id, &[own]);
        self.replace_in_offsets(id, &[own]);
        self.repeat_instead(id, own);
        self.remove_entity_only(id);
        let pattern = self.patterns_arena_mut().get_mut(instance.pattern);
        pattern.taken.insert((instance.of, instance.steps));
        Ok(own)
    }

    /// The points on the curve of `entity`, one of an instance, that a later pattern repeats.
    ///
    /// # Cost
    /// O(points + constraints) per pattern the entity comes through.
    fn repeated_points_on(&self, entity: EntityId) -> Vec<SketchPointId> {
        let repeated: BTreeSet<SketchPointId> = self.points().filter_map(|(_, p)| p.instance.map(|i| i.of)).collect();
        self.points_on_seed(entity).intersection(&repeated).copied().collect()
    }

    /// Makes the entities that repeat `old` repeat `new` and names them, and what repeats them in turn, after it. They
    /// keep their IDs and the relations on them.
    ///
    /// # Preconditions
    /// The patterns that repeated `old` have `new` as a seed in its place, and `new` is not repeated yet.
    ///
    /// # Cost
    /// O(points + entities) per pattern that repeats an instance of another one.
    fn repeat_instead(&mut self, old: EntityId, new: EntityId) {
        let name = self.entity(new).name.clone();
        let mut names = Vec::new();
        for (copy, instance) in self.instances_of_entity(old) {
            let pattern = &self.pattern(instance.pattern).name;
            let named = Sketch::instance_name(pattern, &name, instance.steps.index());
            names.push((SketchObject::Entity(copy), named));
            self.set_entity_instance(copy, InstanceOf { of: new, ..instance });
        }
        self.rename(names);
    }

    /// Lets the end `end` of `entity`, a point of an instance, be moved for this entity alone: a new point in its
    /// place, and the old one kept on the carrier of the entity, as an end that is cut off. Returns the new end.
    ///
    /// # Preconditions
    /// The entity is one of the user and ends at the point.
    pub(crate) fn detach_end(&mut self, entity: EntityId, end: SketchPointId) -> SketchPointId {
        let (new, _) = self.insert_point(self.point(end).position);
        self.replace_in(entity, end, new);
        self.hold_on(end, entity);
        new
    }

    /// Skips the instance an entity or a point belongs to: the settling after the batch removes it.
    pub(crate) fn skip_instance<T>(&mut self, instance: InstanceOf<T>) {
        // An instance whose pattern an earlier edit of the batch removed goes anyway.
        if self.patterns_arena().try_get(instance.pattern).is_some() {
            let pattern = self.patterns_arena_mut().get_mut(instance.pattern);
            pattern.skipped.insert(instance.steps);
        }
    }

    /// Puts `pieces` in the place of the entity `old` in every pattern that repeats it, also among what the user took
    /// over: each piece has the instances `old` had. A pattern about `old` lies about the first of them, which goes the
    /// same way, and one along it goes along the piece it began on.
    ///
    /// # Preconditions
    /// There is a piece; every one runs along `old` in its direction.
    ///
    /// # Cost
    /// O(patterns · seeds).
    pub(crate) fn replace_in_patterns(&mut self, old: EntityId, pieces: &[EntityId]) {
        let of_old = self.patterns().filter(|(_, p)| p.layout.guide() == Some(&old));
        let followed: Vec<PatternId> = of_old.map(|(id, _)| id).collect();
        for id in followed {
            match &mut self.patterns_arena_mut().get_mut(id).layout {
                PatternLayout::Circular { axis, .. } => *axis = PatternAxis::Line(pieces[0]),
                PatternLayout::Along(along) => {
                    along.path = pieces[if along.reverse { pieces.len() - 1 } else { 0 }];
                }
                PatternLayout::Linear { .. } => unreachable!("a linear pattern follows its steps alone"),
            }
        }
        for id in self.patterns_with(&[old]) {
            let pattern = self.patterns_arena_mut().get_mut(id);
            let at = pattern.seeds.iter().position(|&seed| seed == old);
            let at = at.expect("the pattern has the seed");
            pattern.seeds.splice(at..=at, pieces.iter().copied());
            let taken: Vec<Steps> = pattern
                .taken
                .iter()
                .filter(|(seed, _)| *seed == old)
                .map(|&(_, steps)| steps)
                .collect();
            pattern.taken.retain(|(seed, _)| *seed != old);
            pattern.taken.extend(
                taken
                    .iter()
                    .flat_map(|&steps| pieces.iter().map(move |&piece| (piece, steps))),
            );
        }
    }

    /// Makes the legs of `pieces` seeds of every pattern that repeats these and a leg of `old`, the form of the entity
    /// they took the place of, and takes them over in the instances in which the user took over the piece. A piece in
    /// an instance gets the legs that the pattern repeats with its seed.
    ///
    /// # Preconditions
    /// `pieces` are seeds in the place of the entity ([`Sketch::replace_in_patterns`]); they have their legs, or repeat
    /// pieces that do, and the legs of `old` are still there.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for a leg that is degenerate.
    ///
    /// # Cost
    /// Nothing for a form without legs, else O(patterns · seeds); where one repeats a leg of `old`, O(legs · (points +
    /// entities)) more.
    pub(crate) fn replace_seed_legs(
        &mut self,
        old: &EntityGeometry<SketchPointId>,
        pieces: &[EntityId],
    ) -> Result<(), SketchError> {
        let pairs = old.leg_pairs();
        if pairs.is_empty() {
            return Ok(());
        }
        for id in self.patterns_with(pieces) {
            let is_repeated = |leg: EntityId| self.pattern(id).seeds.contains(&leg);
            if !pairs.iter().any(|&pair| self.leg(pair).is_some_and(is_repeated)) {
                continue;
            }
            for &piece in pieces {
                let legs = self.legs_in_instance(piece)?;
                let pattern = self.patterns_arena_mut().get_mut(id);
                let taken = pattern.taken.iter().filter(|(seed, _)| *seed == piece);
                let taken: Vec<Steps> = taken.map(|&(_, steps)| steps).collect();
                for leg in legs {
                    if !pattern.seeds.contains(&leg) {
                        pattern.seeds.push(leg);
                    }
                    pattern.taken.extend(taken.iter().map(|&steps| (leg, steps)));
                }
            }
        }
        Ok(())
    }

    /// The legs of `entity`, in an instance those that repeat the legs of its seed, made where they do not exist yet.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for a leg that is degenerate.
    ///
    /// # Cost
    /// O(legs · (points + entities)) per pattern the entity comes through.
    fn legs_in_instance(&mut self, entity: EntityId) -> Result<Vec<EntityId>, SketchError> {
        let Some(InstanceOf { pattern, of, steps }) = self.entity(entity).instance else {
            return Ok(self.legs_of(entity));
        };
        let mut legs = Vec::new();
        for leg in self.legs_in_instance(of)? {
            if self.pattern(pattern).seeds.contains(&leg) {
                legs.extend(self.entity_in_instance(pattern, leg, steps)?);
            }
        }
        Ok(legs)
    }

    /// Makes `joint`, which an edit put between the entities `between`, a seed of every pattern that repeats both of
    /// them, and what repeats it in an instance a seed of every later pattern that repeats both of them there. Where
    /// the user took over one of the two in an instance, the joint is taken over as well: it would join nothing there.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for a joint that is degenerate.
    ///
    /// # Cost
    /// O(patterns · seeds); O(points + entities) more per instance that later patterns repeat.
    pub(crate) fn join_seeds(&mut self, between: [EntityId; 2], joint: EntityId) -> Result<(), SketchError> {
        for id in self.patterns_with(&between) {
            let pattern = self.patterns_arena_mut().get_mut(id);
            pattern.seeds.push(joint);
            let taken: Vec<Steps> = pattern
                .taken
                .iter()
                .filter(|(seed, _)| between.contains(seed))
                .map(|&(_, steps)| steps)
                .collect();
            pattern.taken.extend(taken.into_iter().map(|steps| (joint, steps)));
            let [firsts, seconds]: [BTreeMap<Steps, EntityId>; 2] = between.map(|e| {
                let instances = self.instances_of_entity(e).into_iter();
                instances
                    .filter(|(_, i)| i.pattern == id)
                    .map(|(copy, i)| (i.steps, copy))
                    .collect()
            });
            for (steps, first) in firsts {
                let there = seconds.get(&steps).map(|&second| [first, second]);
                let Some(there) = there.filter(|there| !self.patterns_with(there).is_empty()) else {
                    continue;
                };
                if let Some(joint) = self.entity_in_instance(id, joint, steps)? {
                    self.join_seeds(there, joint)?;
                }
            }
        }
        Ok(())
    }

    /// The patterns that repeat every one of `seeds`, in their order.
    fn patterns_with(&self, seeds: &[EntityId]) -> Vec<PatternId> {
        self.patterns()
            .filter(|(_, p)| seeds.iter().all(|seed| p.seeds.contains(seed)))
            .map(|(id, _)| id)
            .collect()
    }

    /// The entities that repeat `seed` in the instances of the patterns, ascending by ID, each with its instance.
    ///
    /// # Cost
    /// O(entities).
    pub(crate) fn instances_of_entity(&self, seed: EntityId) -> Vec<(EntityId, InstanceOf<EntityId>)> {
        self.entities()
            .filter_map(|(id, e)| Some((id, e.instance.filter(|i| i.of == seed)?)))
            .collect()
    }

    /// The entity that repeats `seed` in the instance `steps` away, made where it does not exist yet; none where the
    /// pattern makes none (a skipped instance, an entity taken over).
    ///
    /// # Preconditions
    /// `seed` is a seed of the pattern.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for a seed that is degenerate.
    ///
    /// # Cost
    /// O(points + entities).
    pub(crate) fn entity_in_instance(
        &mut self,
        pattern: PatternId,
        seed: EntityId,
        steps: Steps,
    ) -> Result<Option<EntityId>, SketchError> {
        let instance = InstanceOf {
            pattern,
            of: seed,
            steps,
        };
        if let Some((id, _)) = self.entities().find(|(_, e)| e.instance == Some(instance)) {
            return Ok(Some(id));
        }
        let of = self.pattern(pattern);
        if of.skipped.contains(&steps) || of.taken.contains(&(seed, steps)) {
            return Ok(None);
        }
        let mut images = Images::of(self, pattern);
        let geometry = self.entity(seed).geometry.clone();
        let geometry = geometry.map(|&p| images.image(self, p, steps));
        self.make_instance_entity(pattern, seed, steps, geometry).map(Some)
    }

    /// The image of `point` in the instance `steps` away, made where it does not exist yet.
    ///
    /// # Cost
    /// O(points).
    pub(crate) fn point_in_instance(
        &mut self,
        pattern: PatternId,
        point: SketchPointId,
        steps: Steps,
    ) -> SketchPointId {
        Images::of(self, pattern).image(self, point, steps)
    }

    /// Refuses an entity of an instance for an edit that only its seed takes.
    ///
    /// # Errors
    /// [`SketchError::FollowsSeed`] with the entity.
    pub(crate) fn refuse_instance(&self, id: EntityId) -> Result<(), SketchError> {
        match self.entity(id).instance {
            Some(_) => Err(SketchError::FollowsSeed(self.entity(id).name.clone())),
            None => Ok(()),
        }
    }

    /// What a point comes from through instances and copies on other turns: the point that is neither.
    pub(crate) fn root_of(&self, point: SketchPointId) -> SketchPointId {
        self.origins_of(point).last().expect("the point itself is the first")
    }

    /// The point, what it repeats in an instance or on another turn, what that repeats, and so on up to the point that
    /// repeats none ([`Sketch::root_of`]).
    pub(crate) fn origins_of(&self, point: SketchPointId) -> impl Iterator<Item = SketchPointId> + '_ {
        std::iter::successors(Some(point), |&p| {
            let p = self.point(p);
            p.copy.map(|copy| copy.of).or(p.instance.map(|instance| instance.of))
        })
    }

    /// The entity, what it repeats in an instance or on another turn, what that repeats, and so on up to the entity that
    /// repeats none.
    pub(super) fn origins_of_entity(&self, entity: EntityId) -> impl Iterator<Item = EntityId> + '_ {
        std::iter::successors(Some(entity), |&e| {
            let e = self.entity(e);
            e.copy.map(|copy| copy.of).or(e.instance.map(|instance| instance.of))
        })
    }
}
