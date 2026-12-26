//! The images in a sketch: the points and entities that lie where a rigid motion takes their originals, the copies on
//! other turns of a Surface Sketch ([`crate::TurnCopy`]) and the instances of patterns ([`crate::InstanceOf`]). What
//! the solver and what lays out its start need of both alike: the motion, what it follows from, and the place.

use std::collections::{BTreeMap, BTreeSet};

use pm_numerics::{
    CONSTRAINT_RESOLUTION, Comparison, LINEAR_RESOLUTION, Transform, Vec3, compare_with_tolerance, equal_exact,
};

use crate::curve::arc_normal;
use crate::entity::{ArcEntity, EntityGeometry, SketchPoint, TurnCopy};
use crate::id::{EntityId, PatternId, SketchPointId};
use crate::pattern::{Axis, InstanceMotion, InstanceOf, PlacedPaths};
use crate::sketch::Sketch;

impl Sketch {
    /// The original of an image, with the motion that takes it to the image where the points of the motion lie now;
    /// none for what is no image, and for a copy on another turn where the sketch does not go around any more. The
    /// sense of a step is taken from `signs` and the curves patterns go along from `paths` ([`Sketch::motion_to`]).
    fn original_and_motion<T>(
        &self,
        copy: Option<TurnCopy<T>>,
        instance: Option<InstanceOf<T>>,
        signs: &Sketch,
        paths: &mut PlacedPaths,
    ) -> Option<(T, Transform)> {
        if let Some(copy) = copy {
            return Some((copy.of, self.turn_motion()?.power(copy.turn).in_space()));
        }
        let instance = instance?;
        Some((
            instance.of,
            self.motion_to(instance.pattern, instance.steps, signs, paths),
        ))
    }

    /// The entity whose image `entity` is, with the motion that takes it there; none for an entity that is no image.
    ///
    /// # Parameters
    /// - `signs`: where the sense of a step is taken from ([`Sketch::instance_motion`]).
    ///
    /// # Preconditions
    /// The entity exists in this sketch.
    pub(crate) fn motion_of_image(&self, entity: EntityId, signs: &Sketch) -> Option<(EntityId, Transform)> {
        let entity = self.entity(entity);
        self.original_and_motion(entity.copy, entity.instance, signs, &mut PlacedPaths::default())
    }

    /// The point whose image `point` is; none for a point that is no image.
    ///
    /// # Preconditions
    /// The point exists in this sketch.
    pub(crate) fn original_of_image(&self, point: SketchPointId) -> Option<SketchPointId> {
        let point = self.point(point);
        let of_copy = point.copy.map(|copy| copy.of);
        of_copy.or(point.instance.map(|instance| instance.of))
    }

    /// The points the place of an image follows from: its original and, of an instance, the points of the step, the
    /// axis or the curve of its pattern; none for a point that is no image.
    ///
    /// # Preconditions
    /// The point exists in this sketch.
    pub(crate) fn followed_by_image(&self, image: SketchPointId) -> Vec<SketchPointId> {
        let of_motion = self.motion_of_instance(image, self);
        let of_motion = of_motion.iter().flat_map(InstanceMotion::points);
        self.original_of_image(image).into_iter().chain(of_motion).collect()
    }

    /// The points of instances that repeat `point`, directly or as a point of another instance, each after the one it
    /// repeats.
    ///
    /// # Cost
    /// O(i · points) for i instances found.
    pub(crate) fn instances_behind(&self, point: SketchPointId) -> Vec<SketchPointId> {
        let mut found = vec![point];
        let mut next = 0;
        while let Some(&of) = found.get(next) {
            let repeats = |p: &SketchPoint| p.instance.is_some_and(|instance| instance.of == of);
            found.extend(self.points().filter(|(_, p)| repeats(p)).map(|(id, _)| id));
            next += 1;
        }
        found.split_off(1)
    }

    /// Puts every one of `images` where its original lies under its motion, one after the other: the originals and the
    /// points of the motions are taken as they stand then, so what one follows from comes before it. A point that is no
    /// image stays.
    ///
    /// # Parameters
    /// - `signs`: where the sense of a step is taken from ([`Sketch::instance_motion`]).
    ///
    /// # Cost
    /// O(points), with a motion for each.
    pub(crate) fn place_images(&mut self, images: impl IntoIterator<Item = SketchPointId>, signs: &Sketch) {
        let mut paths = PlacedPaths::default();
        for id in images {
            let point = self.point(id);
            let Some((of, motion)) = self.original_and_motion(point.copy, point.instance, signs, &mut paths) else {
                continue;
            };
            let place = motion.apply_point(self.point(of).position);
            if !equal_exact(
                &self.point(id).position,
                &place,
                "a position against the place just computed for it: only a changed one is written",
            ) {
                self.set_position(id, place);
            }
        }
    }

    /// Lays out what follows from other things of the sketch where these are after a change, for the solve to start
    /// from: the steps of the patterns ([`Sketch::lay_out_steps`]) and the images ([`Sketch::take_images_along`]). A
    /// step may start at an instance of another pattern or turn about one, and the instances go with their step, so
    /// both are laid out in turn until nothing moves any more.
    ///
    /// # Parameters
    /// - `moved`: the points the change moved.
    /// - `before`: the sketch before the change.
    ///
    /// # Preconditions
    /// Those of [`Sketch::take_images_along`].
    ///
    /// # Cost
    /// That of the two, once where nothing moves and else once more per pattern of the longest chain of patterns that
    /// follow from one another, at most once per pattern and once more.
    pub(crate) fn lay_out_followers(&mut self, moved: &BTreeSet<SketchPointId>, before: &Sketch) {
        // Every round brings one more pattern of such a chain to where it stays.
        for _ in 0..=self.patterns().count() {
            let have_steps_moved = self.lay_out_steps(before);
            let have_images_moved = self.take_images_along(moved, before);
            if !have_steps_moved && !have_images_moved {
                break;
            }
        }
    }

    /// Puts the images that a change left behind where they go, and the middles of the arcs that end there halfway
    /// ([`Sketch::halve_arcs_at`]): those of the points `moved`, and those whose motion takes them elsewhere now, as
    /// their pattern has another number of instances or its curve was cut. An image that takes part in a solve with
    /// unknowns of its own would hold back what it repeats and what its motion follows from if it began where that was.
    ///
    /// # Parameters
    /// - `before`: the sketch before the change, from which the sense of a step is taken ([`Sketch::signs_since`]).
    ///
    /// # Returns
    /// True if an image moved.
    ///
    /// # Preconditions
    /// The patterns and the copies are settled ([`Sketch::settle_patterns`], [`Sketch::settle_copies`]): what an image
    /// repeats exists.
    ///
    /// # Cost
    /// O(points + entities), with a motion for each image.
    fn take_images_along(&mut self, moved: &BTreeSet<SketchPointId>, before: &Sketch) -> bool {
        let images = self.images_in_order();
        if moved.is_empty() && images.is_empty() {
            return false;
        }
        let signs = self.signs_since(before);
        let mut paths = PlacedPaths::default();
        let mut gone = moved.clone();
        let mut has_moved = false;
        for image in images {
            let point = self.point(image);
            let was = point.position;
            let Some((of, motion)) = self.original_and_motion(point.copy, point.instance, &signs, &mut paths) else {
                continue;
            };
            let place = motion.apply_point(self.point(of).position);
            let is_behind = match compare_with_tolerance(was.dist(place), 0.0, CONSTRAINT_RESOLUTION) {
                Comparison::Greater => true,
                // Where a solve leaves an image that has unknowns.
                Comparison::Within | Comparison::Less => false,
            };
            if !is_behind && !gone.contains(&of) {
                continue;
            }
            gone.insert(image);
            if !equal_exact(
                &was,
                &place,
                "a position against the place just computed for it: only a changed one is written",
            ) {
                self.set_position(image, place);
                has_moved = true;
            }
        }
        if !gone.is_empty() {
            self.halve_arcs_at(&gone, before);
        }
        has_moved
    }

    /// The images of the sketch, each after what its place follows from ([`Sketch::followed_by_image`]): its original,
    /// and the points of the step, the axis or the curve of its pattern, which may be images themselves.
    ///
    /// # Cost
    /// O(points), and per image O(images its pattern follows from).
    fn images_in_order(&self) -> Vec<SketchPointId> {
        let is_image = |&point: &SketchPointId| self.original_of_image(point).is_some();
        let guides: BTreeMap<PatternId, Vec<SketchPointId>> = self
            .patterns()
            .map(|(id, pattern)| {
                let of_steps = pattern
                    .layout
                    .steps()
                    .flat_map(|&step| self.entity(step).geometry.points());
                let points = self.points_of_guide(&pattern.layout).into_iter().chain(of_steps);
                (id, points.filter(is_image).collect())
            })
            .collect();
        let mut order = Vec::new();
        let mut done = BTreeSet::new();
        for (point, _) in self.points().filter(|(point, _)| is_image(point)) {
            let mut open = vec![point];
            while let Some(&image) = open.last() {
                let of = self.original_of_image(image).expect("only images are opened");
                let guide = self.point(image).instance.map(|instance| &guides[&instance.pattern]);
                let first = guide.into_iter().flatten().chain([&of]);
                let missing = first.copied().find(|p| is_image(p) && !done.contains(p));
                match missing {
                    Some(missing) if !done.contains(&image) => open.push(missing),
                    _ => {
                        open.pop();
                        if done.insert(image) {
                            order.push(image);
                        }
                    }
                }
            }
        }
        order
    }

    /// Puts the middle of every arc that begins or ends at one of the points `gone` halfway again, where these went
    /// along its circle: the solve would share the way of the middle among all that hangs on the arc, e.g. the seed
    /// whose instance it ends at. An arc that is no longer one of the same circle is left to the solve, and so is a
    /// middle that is held or used by anything else ([`Sketch::is_middle_alone`]).
    ///
    /// # Parameters
    /// - `before`: the sketch before the change, whose points say which way an arc runs around its centre.
    ///
    /// # Cost
    /// O(entities), and that of [`Sketch::is_middle_alone`] per arc at one of the points.
    fn halve_arcs_at(&mut self, gone: &BTreeSet<SketchPointId>, before: &Sketch) {
        let halfway = |arc: &ArcEntity<SketchPointId>| {
            let was = |p: SketchPointId| before.try_point(p).unwrap_or_else(|| self.point(p)).position;
            let normal = arc_normal(was(arc.start), was(arc.mid), was(arc.end))?;
            let [center, start, mid, end] = [arc.center, arc.start, arc.mid, arc.end].map(|p| self.point(p).position);
            let axis = Axis::through(center, normal);
            let radius = axis.lever(mid).length();
            let is_on_circle = |p: Vec3| {
                p.coincides(center + axis.lever(p), LINEAR_RESOLUTION)
                    && compare_with_tolerance(axis.lever(p).length(), radius, LINEAR_RESOLUTION) == Comparison::Within
            };
            if ![start, mid, end].into_iter().all(is_on_circle) {
                return None;
            }
            let halfway = axis.turn(axis.opening(start, end, 1.0) / 2.0).apply_point(start);
            (!halfway.coincides(mid, LINEAR_RESOLUTION)).then_some(halfway)
        };
        let middles: Vec<(SketchPointId, Vec3)> = self
            .entities()
            .filter_map(|(_, entity)| match &entity.geometry {
                EntityGeometry::Arc(arc) if gone.contains(&arc.start) || gone.contains(&arc.end) => Some(arc),
                _ => None,
            })
            .filter(|arc| !self.is_held(arc.mid) && self.is_middle_alone(arc.mid))
            .filter_map(|arc| Some((arc.mid, halfway(arc)?)))
            .collect();
        for (middle, position) in middles {
            self.set_position(middle, position);
        }
    }

    /// The points that lie elsewhere than in `before`; none that `before` does not have.
    ///
    /// # Cost
    /// O(points).
    pub(crate) fn moved_since(&self, before: &Sketch) -> BTreeSet<SketchPointId> {
        let is_moved = |id: SketchPointId, at: Vec3| {
            before.try_point(id).is_some_and(|was| {
                !equal_exact(
                    &was.position,
                    &at,
                    "the stored position of a point before and after a change: any write that changed it counts",
                )
            })
        };
        self.points()
            .filter(|&(id, p)| is_moved(id, p.position))
            .map(|(id, _)| id)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::Frame;
    use pm_naming::Name;
    use pm_numerics::Vec2;

    use super::*;
    use crate::derivation::Derived;
    use crate::edit::{SketchEdit, SketchRef};
    use crate::entity::{EntityGeometry, LineEntity};
    use crate::pattern::{LinearStep, PatternDirection, PatternSpec, Spacing, StepSpec};
    use crate::sketch::SketchSpace;
    use crate::test_support::{Mantle, SOLVED, created, empty, line, named, point, sketch_name};

    fn at(s: &Sketch, p: SketchPointId) -> Vec2 {
        s.point(p).position.xy()
    }

    /// Checks that `image` lies where `motion` takes `original`, and that it is put there from anywhere.
    fn assert_placed(s: &Sketch, [original, image]: [SketchPointId; 2], motion: &Transform) {
        assert_eq!(s.original_of_image(image), Some(original));
        let original_at = s.point(original).position;
        assert!(
            motion
                .apply_point(original_at)
                .coincides(s.point(image).position, SOLVED)
        );
        let mut away = s.clone();
        away.set_position(image, Vec3::new(-7.0, 9.0, 0.0));
        away.place_images([original, image], s);
        assert!(at(&away, image).coincides(at(s, image), SOLVED));
        assert_eq!(at(&away, original), at(s, original), "no image stays");
    }

    #[test]
    fn an_instance_is_an_image_by_the_step_of_its_pattern() {
        let mut s = empty();
        let (a, b) = (point(&mut s, 1.0, 2.0), point(&mut s, 4.0, 3.0));
        let seed = line(&mut s, a, b);
        let step = LinearStep {
            along: None,
            reverse: false,
            distance: 10.0,
        };
        let first = PatternDirection {
            step: StepSpec::New(step),
            spacing: Spacing::Step,
            count: 3,
        };
        let edit = SketchEdit::AddPattern {
            seeds: vec![named(&s.entity(seed).name)],
            layout: PatternSpec::Linear { first, second: None },
            expressions: Default::default(),
            skipped: Vec::new(),
        };
        let (s, made) = s.edit(&[edit]).expect("repeated");
        let third: Name = Sketch::instance_name(&made[0][0], &s.entity(seed).name, (3, 1));
        let third = s.entity_id(&third).expect("the third");
        let (of, motion) = s.motion_of_image(third, &s).expect("an image");
        assert_eq!(of, seed);
        let image = s.entity(third).geometry.line().end;
        assert_placed(&s, [b, image], &motion);
        let (_, pattern) = s.patterns().next().expect("one");
        let step = *pattern.layout.steps().next().expect("the step");
        let ends = s.entity(step).geometry.line();
        assert_eq!(s.followed_by_image(image), [b, ends.start, ends.end]);
        // Neither the seed nor the step is an image.
        assert_eq!(s.motion_of_image(seed, &s), None);
        assert_eq!(s.original_of_image(b), None);
        assert!(s.followed_by_image(b).is_empty());
    }

    #[test]
    fn a_copy_on_another_turn_is_an_image_by_the_motion_of_the_turn() {
        let boundary = Derived::in_space(SketchSpace::Planar);
        let on = Sketch::new_on_faces(sketch_name(), Frame::WORLD, Mantle::of(1.0), &boundary).expect("no boundary");
        // A line from a point to its copy two turns on, construction geometry as it lies over itself.
        let far = SketchRef::OnTurn {
            of: Box::new(created(0, 0)),
            turn: 2,
        };
        let edits = [
            SketchEdit::AddPoint {
                position: Vec3::new(1.0, 2.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(0, 0),
                    end: far,
                }),
                construction: true,
            },
        ];
        let (s, made) = on.edit(&edits).expect("solves");
        let ends = s.entity(s.entity_id(&made[1][0]).expect("the line")).geometry.line();
        assert_placed(
            &s,
            [ends.start, ends.end],
            &Transform::from_translation(Vec3::X * (2.0 * TAU)),
        );
        assert_eq!(s.followed_by_image(ends.end), [ends.start]);
    }
}
