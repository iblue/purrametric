//! The patterns of a sketch that is built from its content.
//!
//! The instances are part of the content, not made again from the seeds: objects of the user made later lie between
//! them in the order the solver works in, and a sketch opened from a file solves as the original. What the content says
//! of them is checked by the settling that follows, which leaves the instances of the content as they are where they
//! are those of their patterns.

use std::collections::BTreeSet;

use pm_naming::Name;

use crate::content::{ContentInstance, ContentPattern};
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::{Sketch, SketchSpace};

use super::{InstanceOf, PatternAxis, PatternLayout, SketchPattern, Steps};

/// The most steps along a direction that an object of a content may lie from its original. An image of an image adds
/// the steps of the two, so an original may lie beyond the number of its pattern, but only by a few times that number.
/// Half of what a `u32` holds is far beyond that, and leaves room for the steps of every instance on top.
const MOST_STEPS: u32 = u32::MAX / 2;

impl Sketch {
    /// Inserts the patterns of a content, whose points and entities are in the sketch already, and marks those that
    /// repeat others in an instance.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name the content lacks; [`SketchError::WrongEntityKind`] with a pattern without
    /// seeds, one whose step is no line or, about an axis, no arc about it, one about an entity that is no line, one
    /// without a second direction whose number along it follows an expression, and with an object that repeats another
    /// in its own place or more than [`MOST_STEPS`] away; [`SketchError::PlanarOnly`] with a pattern about a point in a
    /// spatial sketch, [`SketchError::SpatialOnly`] with one about a line in a planar one; those of
    /// [`Sketch::check_along`]; [`SketchError::NotRepeatable`] with a fixed curve among the seeds; those of
    /// [`Steps::check`].
    pub(crate) fn restore_patterns(
        &mut self,
        patterns: Vec<ContentPattern>,
        points: Vec<(SketchPointId, ContentInstance)>,
        entities: Vec<(EntityId, ContentInstance)>,
    ) -> Result<(), SketchError> {
        for pattern in patterns {
            let layout = pattern.layout.try_map(|p| self.point_id(p), |e| self.entity_id(e))?;
            let wrong = || Err(SketchError::WrongEntityKind(pattern.name.clone()));
            let is_step = |&step: &EntityId| match (&layout, &self.entity(step).geometry) {
                (PatternLayout::Linear { .. }, EntityGeometry::Line(_)) => true,
                (PatternLayout::Circular { axis, .. }, EntityGeometry::Arc(arc)) => match axis {
                    PatternAxis::Center(center) => arc.center == *center,
                    PatternAxis::Line(_) => true,
                },
                _ => false,
            };
            if pattern.seeds.is_empty() || !layout.steps().all(is_step) {
                return wrong();
            }
            match (layout.axis(), self.space()) {
                (Some(PatternAxis::Center(_)), SketchSpace::Spatial) => {
                    return Err(SketchError::PlanarOnly(Some(pattern.name.clone())));
                }
                (Some(PatternAxis::Line(_)), SketchSpace::Planar) => {
                    return Err(SketchError::SpatialOnly(pattern.name.clone()));
                }
                (Some(PatternAxis::Line(line)), SketchSpace::Spatial) => {
                    self.line(*line)?;
                }
                (Some(PatternAxis::Center(_)), SketchSpace::Planar) | (None, _) => {}
            }
            if let PatternLayout::Along(along) = &layout {
                self.check_along(along)?;
            }
            if !layout.has_numbers_for(&pattern.expressions) {
                return wrong();
            }
            let skipped: BTreeSet<Steps> = pattern.skipped.iter().copied().collect();
            Steps::check(layout.counts(), &skipped)?;
            let mut seeds = Vec::with_capacity(pattern.seeds.len());
            for seed in &pattern.seeds {
                let seed = self.entity_id(seed)?;
                self.refuse_unrepeatable(seed)?;
                seeds.push(seed);
            }
            let mut taken = BTreeSet::new();
            for (seed, steps) in &pattern.taken {
                taken.insert((self.entity_id(seed)?, *steps));
            }
            self.insert_pattern(SketchPattern {
                name: pattern.name,
                seeds,
                layout,
                expressions: pattern.expressions,
                skipped,
                taken,
            });
        }
        for (id, instance) in points {
            let of = self.point_id(&instance.of)?;
            let name = self.point(id).name.clone();
            let instance = self.restored(&name, &instance, of, of == id)?;
            self.set_point_instance(id, instance);
        }
        for (id, instance) in entities {
            let of = self.entity_id(&instance.of)?;
            let name = self.entity(id).name.clone();
            let instance = self.restored(&name, &instance, of, of == id)?;
            self.set_entity_instance(id, instance);
        }
        Ok(())
    }

    /// What the object named `name` repeats, by the original `of` it was found to name.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a pattern the content lacks; [`SketchError::WrongEntityKind`] with the object where
    /// it repeats itself, or another in its own place or more than [`MOST_STEPS`] away.
    fn restored<T>(
        &self,
        name: &Name,
        instance: &ContentInstance,
        of: T,
        itself: bool,
    ) -> Result<InstanceOf<T>, SketchError> {
        let steps = instance.steps;
        if itself || steps.is_seed() || steps.first.max(steps.second) > MOST_STEPS {
            return Err(SketchError::WrongEntityKind(name.clone()));
        }
        Ok(InstanceOf {
            pattern: self.pattern_id(&instance.pattern)?,
            of,
            steps,
        })
    }
}
