//! The start of a solve with what hangs on moved curves carried along.
//!
//! What hangs on a curve at a hinge goes with the point there and turns about it as the curve turned. From what is
//! carried that way it goes on:
//!
//! - to what hangs together with it by its entities ([`Hanging`]). A spline whose other end stays where it is, as that
//!   is held or ends the step of a pattern, bends: its far half stays with that end, and goes along where that goes;
//! - to its images, which are never moved by themselves: a copy on another turn of a Surface Sketch and an instance of
//!   a pattern lie where the original puts them, a point that is held mirrored to a carried one lies mirrored to it;
//! - to the curves that hang on these at a hinge, at a point inside them as well as at their ends.
//!
//! Where an image hangs on a curve, its original is carried instead, by the motion that puts the image where it goes.

use std::collections::{BTreeMap, BTreeSet};

use pm_geometry::CurveEval;
use pm_numerics::{Transform, Vec3};

use crate::before::Before;
use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::hanging::Hanging;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::{Sketch, SketchSpace};

use super::{Hinge, Leaving};

/// What a start turns along ([`Sketch::turned`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Turning {
    /// What hangs at a hinge on what moved before the solve: on the model, or on an instance of a pattern whose step
    /// was laid out anew ([`Sketch::lay_out_steps`]).
    OnTheModel,
    /// What hangs together with a curve that flipped or a conic that turned over and is on a point of the model that
    /// moved: it goes along with the point and is not turned.
    Along,
    /// At every hinge that flipped the curve that turned less, which gave way where the other one was made to turn; the
    /// other one where nothing hangs on that.
    GaveWay,
    /// At every hinge that flipped the curve that turned more; the other one where nothing hangs on that.
    TurnedMore,
}

impl Turning {
    /// Every one, in the order they are tried.
    pub(crate) const ALL: [Turning; 4] = [
        Turning::OnTheModel,
        Turning::Along,
        Turning::GaveWay,
        Turning::TurnedMore,
    ];
}

/// A start as far as it is laid out.
#[derive(Clone)]
pub(super) struct Start<'a> {
    /// The sketch as the solve would start from it, and as it was before the change.
    pub(super) sketch: &'a Sketch,
    before: Before<'a>,
    hinges: &'a [Hinge],
    hanging: Hanging<'a>,
    /// Per point those that are held mirrored to it, each with the line they are mirrored at.
    mirrored: BTreeMap<SketchPointId, Vec<(SketchPointId, EntityId)>>,
    /// The points a constraint fixes.
    fixed: BTreeSet<SketchPointId>,
    /// Whether what the model moved counts as carried.
    from_the_model: bool,
    /// The ends of the steps of the patterns, and those among them the sketch has elsewhere than before the change
    /// already, along with their starts ([`Sketch::lay_out_steps`]).
    ends_of_steps: BTreeSet<SketchPointId>,
    laid_out: BTreeSet<SketchPointId>,
    /// The sketch with what was carried so far.
    pub(super) laid: Sketch,
    /// Where the sense of a step is taken from ([`Sketch::signs_since`]).
    signs: Sketch,
    /// The points that are where they go.
    pub(super) carried: BTreeSet<SketchPointId>,
}

impl<'a> Start<'a> {
    fn new(sketch: &'a Sketch, before: Before<'a>, hinges: &'a [Hinge], from_the_model: bool) -> Start<'a> {
        let mut mirrored: BTreeMap<SketchPointId, Vec<(SketchPointId, EntityId)>> = BTreeMap::new();
        for (_, held) in sketch.constraints() {
            if let Constraint::Geometric(G::Symmetric { a, b, line }) = held.constraint {
                mirrored.entry(a).or_default().push((b, line));
                mirrored.entry(b).or_default().push((a, line));
            }
        }
        let steps = sketch.patterns().flat_map(|(_, pattern)| pattern.layout.steps());
        let ends_of_steps = steps.filter_map(|&step| sketch.entity(step).geometry.ends());
        let laid_out = sketch.steps_laid_out(before.solved).into_iter().map(|(point, _)| point);
        // One that is new to the sketch has not moved.
        let has_moved = |point: SketchPointId| {
            let is_known = sketch.point(point).is_taken() && before.laid.has_point(point);
            is_known && !sketch.point_is_where_it_was(point, before.laid)
        };
        let points = sketch.points().map(|(id, _)| id);
        let mut start = Start {
            sketch,
            before,
            hinges,
            hanging: Hanging::of(sketch),
            mirrored,
            fixed: sketch.points_fixed_by_constraints(),
            from_the_model,
            ends_of_steps: ends_of_steps.map(|(_, end)| end).collect(),
            laid_out: laid_out.collect(),
            laid: sketch.clone(),
            signs: sketch.signs_since(before.solved),
            carried: points.filter(|&point| from_the_model && has_moved(point)).collect(),
        };
        start.follow();
        start
    }

    /// The start that lies as the solution `solution` of `sketch`, with nothing carried: what is carried next goes, in
    /// the shape it had, to where that solution has what it hangs on.
    pub(super) fn from_solution(sketch: &'a Sketch, solution: &Sketch, before: Before<'a>) -> Start<'a> {
        Start {
            laid: solution.clone(),
            ..Start::new(sketch, before, &[], false)
        }
    }

    /// Whether nothing carries the point: it is held ([`Sketch::is_held`]), or a constraint fixes it.
    pub(super) fn stands(&self, point: SketchPointId) -> bool {
        self.sketch.is_held(point) || self.fixed.contains(&point)
    }

    /// Whether the point is where it goes: a carried one, one no solve moves, or one a constraint fixes.
    fn is_settled(&self, point: SketchPointId) -> bool {
        self.carried.contains(&point) || self.sketch.is_fixed(point) || self.fixed.contains(&point)
    }

    /// Whether these points are settled and one of them at least was carried.
    fn are_carried(&self, points: &[SketchPointId]) -> bool {
        points.iter().any(|point| self.carried.contains(point)) && points.iter().all(|&point| self.is_settled(point))
    }

    /// Whether curve `k` of the hinge is where it goes there: a curve of the model that moved, if that counts, else one
    /// whose points are carried, of a spline that ends there those next to that end.
    fn is_carried(&self, hinge: &Hinge, k: usize) -> bool {
        let curve = hinge.joint.curves[k];
        let entity = self.sketch.entity(curve);
        if entity.is_taken() {
            return self.from_the_model && !self.sketch.is_where_it_was(curve, self.before.laid);
        }
        let ends_there = |half: &Vec<SketchPointId>| half[0] == hinge.joint.point;
        let half = entity
            .geometry
            .halves()
            .and_then(|halves| halves.into_iter().find(ends_there));
        self.are_carried(&half.unwrap_or_else(|| entity.geometry.points()))
    }

    /// How curve `k` of the hinge, which is carried, leaves its point: where the point is on it, and at the same
    /// fraction of the curve as before where the point was none of its ends and is not where it goes itself. In the
    /// sense of before.
    fn leaving(&self, hinge: &Hinge, k: usize) -> Option<Leaving> {
        let (curve, point) = (hinge.joint.curves[k], hinge.joint.point);
        let was = &hinge.was[k];
        if was.end.is_some() || self.is_settled(point) {
            return Some(self.laid.leaving(curve, point)?.in_the_sense_of(was));
        }
        let on = self.laid.entity_curve(curve).ok().flatten()?;
        let t = on.parameter_at(was.fraction);
        Leaving::of(&on, t, on.curve.eval(t), None)
    }

    /// Carries what hangs on curve `k` of the hinge along with the other curve, as that one lies now, or in the
    /// solution where it is not carried.
    ///
    /// # Returns
    /// False if nothing can be moved.
    pub(super) fn carry(&mut self, hinge: &Hinge, k: usize) -> bool {
        let (other, was) = (1 - k, hinge.was[k]);
        let by = match self.is_carried(hinge, other) {
            true => self.leaving(hinge, other),
            false => hinge.now.map(|now| now[other]),
        };
        let Some(by) = by else {
            return false;
        };
        let to = hinge.joint.direction_of(k, by.along, hinge.side);
        let motion = Transform::from_translation(-was.at)
            .then(&self.turn(was.along, to))
            .then(&Transform::from_translation(by.at));
        let (curve, pivot, motion) = self.original(hinge.joint.curves[k], Some(hinge.joint.point), motion);
        self.carry_from(&[curve], pivot, &motion)
    }

    /// The turn about the origin that takes the unit vector `from` to `to`: of a planar sketch in its plane, also for a
    /// half turn.
    pub(super) fn turn(&self, from: Vec3, to: Vec3) -> Transform {
        let about = match self.sketch.space() {
            SketchSpace::Planar => Some(Vec3::Z),
            SketchSpace::Spatial => None,
        };
        Transform::from_turn_between(Vec3::ZERO, from, to, about)
    }

    /// The points that go along with `pivot` on `curves`: those that hang together with these, not through `pivot` or
    /// one that is held or carried, nor from a point to the one mirrored to it.
    fn group(&self, curves: &[EntityId], pivot: Option<SketchPointId>) -> BTreeSet<SketchPointId> {
        let takes_part =
            |point: SketchPointId| Some(point) != pivot && !self.stands(point) && !self.carried.contains(&point);
        let stays = |end: SketchPointId| !takes_part(end) || self.ends_of_steps.contains(&end);
        let is_mirrored_to = |point: SketchPointId, reached: &BTreeSet<SketchPointId>| {
            let partners = self.mirrored.get(&point).into_iter().flatten();
            partners
                .into_iter()
                .any(|(p, _)| Some(*p) == pivot || reached.contains(p))
        };
        let next_to_pivot = curves.iter().flat_map(|&curve| match pivot {
            Some(pivot) => self.hanging.along_with(curve, pivot, stays),
            None => self.sketch.entity(curve).geometry.points(),
        });
        let takes_part = |point, reached: &_| takes_part(point) && !is_mirrored_to(point, reached);
        self.hanging.with(next_to_pivot, takes_part, stays)
    }

    /// Moves what goes along with `pivot` on `curves` ([`Start::group`]) by `motion`, and `pivot` unless it is held;
    /// then what follows.
    ///
    /// # Parameters
    /// - `motion`: where what was at a place before the change goes.
    ///
    /// # Returns
    /// False if nothing can be moved.
    fn carry_from(&mut self, curves: &[EntityId], pivot: Option<SketchPointId>, motion: &Transform) -> bool {
        let group = self.group(curves, pivot);
        if group.is_empty() {
            return false;
        }
        let pivot = pivot.filter(|pivot| !self.carried.contains(pivot));
        for point in group.into_iter().chain(pivot) {
            if !self.stands(point) {
                let from = match self.laid_out.contains(&point) {
                    true => self.before.laid,
                    false => self.sketch,
                };
                let place = motion.apply_point(from.point(point).position);
                self.laid.set_position(point, place);
            }
            self.carried.insert(point);
        }
        self.follow();
        true
    }

    /// The curve whose image `curve` is, over any number of images, with the point of it that `pivot` repeats and the
    /// motion of it that moves the image by `motion`; what is given for a curve that is no image.
    fn original(
        &self,
        mut curve: EntityId,
        mut pivot: Option<SketchPointId>,
        mut motion: Transform,
    ) -> (EntityId, Option<SketchPointId>, Transform) {
        while let (Some((of, was)), Some((_, now))) = (
            self.before.laid.motion_of_image(curve, self.before.solved),
            self.laid.motion_of_image(curve, &self.signs),
        ) {
            let [image, original] = [curve, of].map(|e| self.sketch.entity(e).geometry.points());
            let place = pivot.and_then(|pivot| image.iter().position(|&p| p == pivot));
            pivot = place.and_then(|i| original.get(i).copied());
            motion = was.then(&motion).then(&now.inverse());
            curve = of;
        }
        (curve, pivot, motion)
    }

    /// Puts what follows from carried points where it goes: the end of a step whose start was carried, the images, and
    /// the points held mirrored to carried ones. An image is carried where its original is settled.
    pub(super) fn follow(&mut self) {
        loop {
            let settled = self.carried.len();
            for (point, place) in self.laid.steps_laid_out(self.sketch) {
                if !self.stands(point) && self.carried.insert(point) {
                    self.laid.set_position(point, place);
                }
            }
            for (point, _) in self.sketch.points() {
                if self.follows_carried(point) {
                    self.laid.place_images([point], &self.signs);
                    if self
                        .sketch
                        .original_of_image(point)
                        .is_some_and(|of| self.is_settled(of))
                    {
                        self.carried.insert(point);
                    }
                }
            }
            for (&point, images) in &self.mirrored {
                for &(image, line) in images {
                    if self.carried.contains(&point)
                        && !self.carried.contains(&image)
                        && !self.stands(image)
                        && let Some(symmetry) = self.laid.symmetry_at(line)
                    {
                        let place = symmetry.apply_point(self.laid.point(point).position);
                        self.laid.set_position(image, place);
                        self.carried.insert(image);
                    }
                }
            }
            if self.carried.len() == settled {
                return;
            }
        }
    }

    /// The sketch as it is laid here, with the shoulder of every conic in its triangle, however much of that was
    /// carried ([`Sketch::put_shoulders_in_their_triangles`]).
    pub(super) fn into_sketch(self) -> Sketch {
        let mut sketch = self.laid;
        sketch.put_shoulders_in_their_triangles(self.before.solved, &self.signs);
        sketch
    }

    /// Whether the point is an image that follows from a carried point.
    fn follows_carried(&self, point: SketchPointId) -> bool {
        let follows = self.sketch.followed_by_image(point);
        follows.iter().any(|p| self.carried.contains(p))
    }

    /// Carries what hangs together with a curve that flipped or a conic of `overturned`, or with the original of one
    /// that is an image, along with the points of the model it is on, where these moved. Where nothing did, as there is
    /// no solution, that is any curve of a hinge.
    ///
    /// # Returns
    /// False if nothing can be moved.
    fn carry_along(&mut self, overturned: &[EntityId]) -> bool {
        let any_flipped = !overturned.is_empty() || self.hinges.iter().any(|hinge| hinge.has_flipped);
        let flipped = self.hinges.iter().filter(|hinge| hinge.has_flipped || !any_flipped);
        let points: BTreeSet<SketchPointId> = flipped
            .flat_map(|hinge| hinge.joint.curves)
            .chain(overturned.iter().copied())
            .map(|curve| self.original(curve, None, Transform::IDENTITY).0)
            .flat_map(|curve| self.sketch.entity(curve).geometry.points())
            .collect();
        let of_the_model = |&point: &SketchPointId| self.sketch.point(point).is_taken();
        let moved: Vec<SketchPointId> = self.carried.iter().copied().filter(of_the_model).collect();
        let mut has_moved = false;
        for point in moved {
            let curves = self.hanging.on(point).to_vec();
            if !self.group(&curves, Some(point)).is_disjoint(&points) {
                has_moved |= self.carry_from(&curves, Some(point), &self.way(point));
            }
        }
        has_moved
    }

    /// The way of a point from where it was before the change.
    fn way(&self, point: SketchPointId) -> Transform {
        Transform::from_translation(self.laid.point(point).position - self.before.laid.point(point).position)
    }

    /// Goes on from what is carried until nothing hangs on it any more: at every hinge where one curve is carried and
    /// the other is not; then the far half of a spline with its end, where only the half next to its other end was
    /// carried. What moved before the solve and hangs on nothing carried comes last, where it lies: the ends of the
    /// steps that were laid out, then the images whose step or original was carried in part alone.
    ///
    /// # Returns
    /// False if nothing was moved.
    fn go_on(&mut self) -> bool {
        let mut has_moved = false;
        loop {
            if self.go_on_at_a_hinge() || self.go_on_over_a_spline() {
                has_moved = true;
            } else if !self.settle_steps() && !self.settle_images() {
                return has_moved;
            }
        }
    }

    fn go_on_at_a_hinge(&mut self) -> bool {
        self.hinges.iter().any(|hinge| {
            let [a, b] = [0, 1].map(|k| self.is_carried(hinge, k));
            a != b && self.carry(hinge, usize::from(a))
        })
    }

    fn go_on_over_a_spline(&mut self) -> bool {
        self.sketch.entities().any(|(id, entity)| {
            let Some([a, b]) = entity.geometry.halves() else {
                return false;
            };
            let far = match [&a, &b].map(|half| self.are_carried(half)) {
                [true, false] => b[0],
                [false, true] => a[0],
                _ => return false,
            };
            self.before.laid.has_point(far) && self.carry_from(&[id], Some(far), &self.way(far))
        })
    }

    fn settle_steps(&mut self) -> bool {
        let settled = self.carried.len();
        self.carried.extend(&self.laid_out);
        let has_settled = self.carried.len() > settled;
        self.follow();
        has_settled
    }

    fn settle_images(&mut self) -> bool {
        let points = self.sketch.points().map(|(id, _)| id);
        let left = points.filter(|&p| !self.carried.contains(&p) && self.follows_carried(p));
        let left: Vec<SketchPointId> = left.collect();
        self.carried.extend(&left);
        !left.is_empty()
    }
}

impl Sketch {
    /// This sketch with what hangs on curves of `hinges` turned along, by the rules of the module: first where
    /// `turning` says, then on from there until nothing is left that hangs on what was carried. A point is carried
    /// once; the shoulder of a conic comes to lie in its triangle, however much of that was carried.
    ///
    /// # Parameters
    /// - `before`: the sketch before the change.
    /// - `hinges`: all those of the solution of this sketch, or of this sketch itself if it has none.
    /// - `overturned`: the conics that turned over there ([`Sketch::overturned_conics`]).
    /// - `turning`: where it begins.
    ///
    /// # Returns
    /// None if no point can be moved.
    ///
    /// # Cost
    /// O(hinges · (points · log points + constraints)) for every hinge at which something is carried.
    pub(crate) fn turned(
        &self,
        before: Before<'_>,
        hinges: &[Hinge],
        overturned: &[EntityId],
        turning: Turning,
    ) -> Option<Sketch> {
        let from_the_model = matches!(turning, Turning::OnTheModel | Turning::Along);
        let mut start = Start::new(self, before, hinges, from_the_model);
        let turned_first = |hinge: &Hinge| match turning {
            Turning::OnTheModel | Turning::Along => None,
            Turning::GaveWay => Some(hinge.turned_less),
            Turning::TurnedMore => Some(1 - hinge.turned_less),
        };
        let mut has_moved = turning == Turning::Along && start.carry_along(overturned);
        for hinge in hinges.iter().filter(|hinge| hinge.has_flipped) {
            if let Some(first) = turned_first(hinge)
                && ![0, 1].iter().any(|&k| start.is_carried(hinge, k))
            {
                has_moved |= start.carry(hinge, first) || start.carry(hinge, 1 - first);
            }
        }
        has_moved |= start.go_on();
        has_moved.then(|| start.into_sketch())
    }
}
