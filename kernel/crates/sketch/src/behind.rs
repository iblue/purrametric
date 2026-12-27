//! What the places of points follow from: the patterns and the offsets of entities of the sketch that place them.
//!
//! An instance of a pattern lies where what it repeats and the steps, the axis or the curve of the pattern put it, a
//! point of an offset where the entities it is taken from do. These may follow from patterns and offsets in turn. No
//! such thing may follow from itself, as it would be placed by itself: an edit that would make it so is refused
//! ([`Sketch::settle_followers`]), and a cut that would end a curve on a point that follows from it gives the curve an
//! end of its own there ([`Sketch::can_end_on`]).

use std::collections::BTreeSet;

use crate::error::SketchError;
use crate::id::{DerivationId, EntityId, PatternId, SketchPointId};
use crate::sketch::Sketch;

/// The patterns and the offsets of entities of the sketch that the places of some points follow from.
#[derive(Default)]
pub(crate) struct Behind {
    /// The patterns they are images of, directly or through others.
    pub patterns: BTreeSet<PatternId>,
    /// The offsets they are points of, directly or through others.
    pub offsets: BTreeSet<DerivationId>,
}

impl Sketch {
    /// What the places of `points` follow from: the patterns they are instances of, the offsets of entities of the
    /// sketch they are points of, and what their originals, the sources of these offsets and what moves these patterns
    /// follow from in turn. A point, a pattern and a source that are gone follow from nothing.
    ///
    /// # Cost
    /// O(points · patterns and offsets they come through).
    pub(crate) fn behind(&self, points: Vec<SketchPointId>) -> Behind {
        let mut open = points;
        let mut seen: BTreeSet<SketchPointId> = BTreeSet::new();
        let mut behind = Behind::default();
        while let Some(point) = open.pop() {
            if !self.has_point(point) || !seen.insert(point) {
                continue;
            }
            let p = self.point(point);
            open.extend(p.copy.map(|copy| copy.of));
            if let Some(instance) = p.instance {
                open.push(instance.of);
                if self.patterns_arena().try_get(instance.pattern).is_some() && behind.patterns.insert(instance.pattern)
                {
                    open.extend(self.points_of_steps(instance.pattern));
                }
            }
            if p.follows {
                for &offset in &p.derivations {
                    if behind.offsets.insert(offset) {
                        open.extend(self.points_of_sources(offset));
                    }
                }
            }
        }
        behind
    }

    /// The points of the entities of the sketch that the offset is taken from, those that are there.
    fn points_of_sources(&self, offset: DerivationId) -> Vec<SketchPointId> {
        let sources = self.derivation(offset).own.iter();
        let there = sources.filter_map(|source| self.try_entity(source.entity));
        there.flat_map(|entity| entity.geometry.points()).collect()
    }

    /// Refuses an offset of entities of the sketch one of which ends on a point that follows from the offset.
    ///
    /// # Errors
    /// [`SketchError::OffsetOfItself`] with the offset.
    ///
    /// # Cost
    /// That of [`Sketch::behind`] for the points of the sources.
    pub(crate) fn refuse_offset_of_itself(&self, offset: DerivationId) -> Result<(), SketchError> {
        match self.behind(self.points_of_sources(offset)).offsets.contains(&offset) {
            true => Err(SketchError::OffsetOfItself(self.derivation(offset).name.clone())),
            false => Ok(()),
        }
    }

    /// Whether `image` is `entity` or comes from it, directly or through others: as what repeats it in an instance or on
    /// another turn, or as a curve of an offset that is taken from it. Of an offset every source counts, as each reaches
    /// to its neighbours. An entity that is gone comes from none.
    ///
    /// # Cost
    /// O(entities it comes from).
    fn comes_from(&self, image: EntityId, entity: EntityId) -> bool {
        let mut open = vec![image];
        let mut seen: BTreeSet<EntityId> = BTreeSet::new();
        while let Some(id) = open.pop() {
            let Some(e) = self.try_entity(id).filter(|_| seen.insert(id)) else {
                continue;
            };
            if id == entity {
                return true;
            }
            open.extend(e.copy.map(|copy| copy.of));
            open.extend(e.instance.map(|instance| instance.of));
            if e.follows {
                let own = e.derivations.iter().flat_map(|&offset| &self.derivation(offset).own);
                open.extend(own.map(|source| source.entity));
            }
        }
        false
    }

    /// Whether `entity` can end on `point` without a pattern or an offset that would then follow from itself: one that
    /// repeats the entity, follows it ([`crate::PatternLayout::guide`]) or is taken from it, or from an image of it, and
    /// that the place of the point follows from. A pattern whose steps add up may repeat what ends on its own
    /// instances: such an image is one of the original. That does not go for one that also repeats an image of the
    /// entity: the end of that image is one of another pattern, of what the pattern itself repeats.
    ///
    /// # Preconditions
    /// The entity and the point exist.
    ///
    /// # Cost
    /// O(seeds of the patterns and sources of the offsets) with the origins of each, and that of what the point comes
    /// through.
    pub(crate) fn can_end_on(&self, entity: EntityId, point: SketchPointId) -> bool {
        let is_of_entity = |e: EntityId| self.comes_from(e, entity);
        let of_itself = self.point(point).instance.and_then(|instance| {
            let pattern = self.patterns_arena().try_get(instance.pattern)?;
            let mut images = pattern.seeds.iter().filter(|&&e| is_of_entity(e));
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
        let behind = self.behind(follows_from);
        let is_repeated = behind.patterns.into_iter().any(|id| {
            let pattern = self.pattern(id);
            let mut taken = pattern.seeds.iter().chain(pattern.layout.guide());
            taken.any(|&e| is_of_entity(e))
        });
        let mut offsets = behind.offsets.into_iter().map(|id| self.derivation(id));
        !is_repeated && !offsets.any(|offset| offset.own.iter().any(|source| is_of_entity(source.entity)))
    }

    /// Whether the place of `point` follows from how far `entity` reaches: through a pattern that goes along it or an
    /// image of it, or lies about one ([`crate::PatternLayout::guide`]), or an offset taken from one.
    ///
    /// # Preconditions
    /// The entity and the point exist.
    ///
    /// # Cost
    /// O(patterns and offsets), and that of what the point comes through, with the origins of what each follows.
    pub(crate) fn follows_from_extent(&self, point: SketchPointId, entity: EntityId) -> bool {
        let is_of_entity = |e: EntityId| self.comes_from(e, entity);
        let behind = self.behind(vec![point]);
        let mut guides = behind
            .patterns
            .into_iter()
            .filter_map(|id| self.pattern(id).layout.guide());
        let mut offsets = behind.offsets.into_iter().map(|id| self.derivation(id));
        guides.any(|&guide| is_of_entity(guide))
            || offsets.any(|offset| offset.own.iter().any(|source| is_of_entity(source.entity)))
    }
}
