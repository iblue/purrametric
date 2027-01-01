//! Relations of direction at the ends of a spline through points.
//!
//! The tangent of a spline through points at an open end lies along the leg from the end to its handle
//! ([`crate::InterpolatingSplineEntity`]): the derivative there is three times the leg. A relation of direction of the
//! spline at that end, `Tangent` or `Perpendicular` with another curve, is therefore the same relation of the leg, a
//! line, and the sketch keeps it as that: the solver has no row for a spline.
//!
//! [`Sketch::relate_spline_ends`] is the edit that adds such a relation. For each open end of the spline that lies on
//! the other curve it keeps the end on that curve, shows the handle of the end and adds the relation with the leg in
//! place of the spline. What a line takes, the end of the spline takes; everything else is refused as for a line.

use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::prelude::*;
use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_with_tolerance};

use crate::constraint::{Constraint, GeometricConstraint};
use crate::curve::{beyond_resolution, placed_curve};
use crate::cut::same_place;
use crate::entity::{EntityGeometry, InterpolatingSplineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::{Sketch, SketchSpace};

/// The two ends of an open curve, in the order along it: the index of its start and of its end.
const ENDS: [usize; 2] = [0, 1];

/// An end of a spline through points that lies on another curve.
#[derive(Clone, Copy, Debug)]
struct Contact {
    /// Which end of the spline, by [`ENDS`].
    end: usize,
    /// The point of the spline there.
    point: SketchPointId,
    /// The parameter of the other curve at its point nearest to the end.
    at: f64,
}

/// An open end of a spline through points that has a handle; the spline is no copy on another turn.
#[derive(Clone, Copy, Debug)]
struct SplineEnd {
    /// The spline.
    spline: EntityId,
    /// Which end of it, by [`ENDS`].
    end: usize,
    /// Its point there.
    joint: SketchPointId,
}

/// A line that is the leg of an end of a spline, or a copy of that leg on another turn of a Surface Sketch.
#[derive(Clone, Copy, Debug)]
struct Leg {
    /// The end of the spline.
    of: SplineEnd,
    /// On which turn from the spline the line lies; 0 for the leg itself.
    turn: i32,
    /// The point of the line at the end of the spline.
    joint: SketchPointId,
    /// The point of the line that is the handle.
    handle: SketchPointId,
}

/// A leg that a relation of direction starts anew.
#[derive(Clone, Copy, Debug)]
struct LegTurn {
    /// The leg.
    leg: Leg,
    /// The way from the end to the handle before the turn, longer than the linear resolution.
    along: Vec3,
    /// Whether the leg becomes tangent to the other curve, rather than perpendicular.
    tangent: bool,
}

/// Where the ends of a spline through points lie against another curve.
struct Reach {
    /// The ends that lie on the curve, the start first.
    contacts: Vec<Contact>,
    /// The end nearest to the curve, which names the failure where none lies on it.
    nearest: SketchPointId,
}

impl Sketch {
    /// Where a solve starts the handles whose leg a relation of direction turns: the leg in the direction the relation
    /// asks for, as long as it is. The closest solution from the leg as it lies would be its foot on that direction: a
    /// leg that is to turn by nearly a right angle would shrink to nearly nothing, and the spline with it.
    ///
    /// A leg starts anew where
    /// - the relation is new, the other curve does not meet the leg at its handle, from which the curve goes on without
    ///   turning the leg, and no older constraint names the handle or a line on it, which could hold its direction; or
    /// - it collapsed, from which no solve finds a direction: its length is then that of the natural end of the spline.
    ///
    /// The direction, with the other curve as it lies in the sketch:
    ///
    /// | relation | the end on the other curve | direction of the leg |
    /// |---|---|---|
    /// | `Tangent` | at an end of it | on from the end, so that the spline continues the curve |
    /// | `Tangent` | inside it | along its tangent there, to the side on which the leg lies |
    /// | `Perpendicular` | anywhere | the part of the leg across the tangent |
    ///
    /// A leg along the line it becomes perpendicular to has no part across it: the first chord of the spline gives the
    /// side, and where that lies along the line too, any direction across it.
    ///
    /// Of two legs that both start anew against each other, the one whose handle has the earlier name stays; of several
    /// relations of one leg, the one with the curve of the earliest name gives the direction. The solver applies every
    /// constraint from there, also those of the handle. On a Surface Sketch the right angle is that of its flat, which
    /// the solve corrects to that on the Faces. The copies of a handle on other turns and its instances start with it.
    ///
    /// # Cost
    /// One scan of the entities and, with handles, one of the constraints, O(log h) per lookup and O(h) space for h
    /// handles; per leg that starts anew the curve it is related to and one projection onto it, and one scan of the
    /// points for each of its instances.
    pub(crate) fn handle_starts(&self, before: &Sketch) -> BTreeMap<SketchPointId, Vec3> {
        let mut ends = BTreeMap::new();
        for (id, entity) in self.own_entities().filter(|(_, e)| e.instance.is_none()) {
            if let EntityGeometry::InterpolatingSpline(spline) = &entity.geometry
                && let Some((first, last)) = entity.geometry.ends()
            {
                for ((end, joint), handle) in ENDS.into_iter().zip([first, last]).zip(spline.handles()) {
                    if let Some(&handle) = handle {
                        ends.insert(handle, SplineEnd { spline: id, end, joint });
                    }
                }
            }
        }
        if ends.is_empty() {
            return BTreeMap::new();
        }
        let mut turned = Vec::new();
        for (id, constraint) in self.constraints() {
            let (a, b, tangent) = match constraint.constraint {
                Constraint::Geometric(GeometricConstraint::Tangent { curve_a, curve_b }) => (curve_a, curve_b, true),
                Constraint::Geometric(GeometricConstraint::Perpendicular { curve_a, curve_b }) => {
                    (curve_a, curve_b, false)
                }
                Constraint::Geometric(_) | Constraint::Value(_) => continue,
            };
            let is_new = before.try_constraint(id).is_none();
            for (leg, other) in [(a, b), (b, a)] {
                if let Some(leg) = self.leg_of(leg, &ends)
                    && let Some(along) = self.leg_to_turn(before, &leg, is_new && !self.is_on_curve(leg.handle, other))
                {
                    turned.push((other, LegTurn { leg, along, tangent }));
                }
            }
        }
        let anew: BTreeSet<SketchPointId> = turned.iter().map(|(_, turn)| turn.leg.handle).collect();
        let mut starts: BTreeMap<SketchPointId, (&Name, Vec3)> = BTreeMap::new();
        for (other, turn) in &turned {
            let (other_name, handle) = (&self.entity(*other).name, turn.leg.handle);
            let stays = self.leg_of(*other, &ends).is_some_and(|against| {
                anew.contains(&against.handle) && self.point(handle).name < self.point(against.handle).name
            });
            if stays || starts.get(&handle).is_some_and(|(name, _)| **name <= *other_name) {
                continue;
            }
            if let Some(direction) = self.direction_against(turn, *other) {
                let place = self.point(turn.leg.joint).position + direction * turn.along.length();
                starts.insert(handle, (other_name, place));
            }
        }
        let on_turns = |(handle, (_, place)): (_, (_, Vec3))| self.place_on_every_turn(handle, place);
        let mut starts: BTreeMap<SketchPointId, Vec3> = starts.into_iter().flat_map(on_turns).collect();
        let instances: Vec<SketchPointId> = starts.keys().flat_map(|&p| self.instances_behind(p)).collect();
        if !instances.is_empty() {
            let mut turned = self.clone();
            for (&point, &place) in &starts {
                turned.set_position(point, place);
            }
            turned.place_images(instances.iter().copied(), self);
            starts.extend(instances.into_iter().map(|p| (p, turned.point(p).position)));
        }
        starts
    }

    /// The entity as a leg of a spline whose handles `ends` holds: a line from the end of the spline to the handle, in
    /// either direction, or a copy of that line on another turn; none for any other entity.
    fn leg_of(&self, entity: EntityId, ends: &BTreeMap<SketchPointId, SplineEnd>) -> Option<Leg> {
        let ends_of = |e: EntityId| match &self.entity(e).geometry {
            EntityGeometry::Line(line) => Some([line.start, line.end]),
            _ => None,
        };
        let (original, turn) = self
            .entity(entity)
            .copy
            .map_or((entity, 0), |copy| (copy.of, copy.turn));
        let (own, on_turn) = (ends_of(original)?, ends_of(entity)?);
        ENDS.into_iter().find_map(|at_handle| {
            let of = *ends.get(&own[at_handle])?;
            (of.joint == own[1 - at_handle]).then_some(Leg {
                of,
                turn,
                joint: on_turn[1 - at_handle],
                handle: on_turn[at_handle],
            })
        })
    }

    /// The way from the end of a spline to its handle where a relation starts the leg anew ([`Sketch::handle_starts`]):
    /// as it lies, or as at the natural end of the spline where it collapsed. None for a leg that stays, and for a
    /// collapsed one whose spline has no natural end either.
    ///
    /// # Parameters
    /// - `before`: the sketch before the change.
    /// - `leg`: the leg, or its copy on the turn of the relation.
    /// - `is_new`: whether the change added the relation, and did so away from the handle.
    fn leg_to_turn(&self, before: &Sketch, leg: &Leg, is_new: bool) -> Option<Vec3> {
        let along = self.point(leg.handle).position - self.point(leg.joint).position;
        let handle = self.point(leg.handle).copy.map_or(leg.handle, |copy| copy.of);
        if beyond_resolution(along.length()) {
            let is_held = || {
                let older = self
                    .constraints()
                    .filter(|&(id, _)| before.try_constraint(id).is_some());
                older
                    .into_iter()
                    .any(|(_, c)| self.names_on_a_turn(&c.constraint, handle))
            };
            return (is_new && !is_held()).then_some(along);
        }
        let natural = self
            .entity(leg.of.spline)
            .geometry
            .without_point(&handle)
            .expect("removing a handle leaves its spline")
            .map(|&point| self.point(point).position);
        let curve = placed_curve(&natural).ok()??;
        let derivative = curve.curve.derivative([curve.t0, curve.t1][leg.of.end]);
        let along = self.on_turn_of(
            leg,
            InterpolatingSplineEntity::handle_place(leg.of.end, Vec3::ZERO, derivative),
        )?;
        beyond_resolution(along.length()).then_some(along)
    }

    /// Whether the constraint names `point`, which is no copy, or an entity built on it, on whatever turn.
    fn names_on_a_turn(&self, constraint: &Constraint<SketchPointId, EntityId>, point: SketchPointId) -> bool {
        let is_it = |p: SketchPointId| p == point || self.point(p).copy.is_some_and(|copy| copy.of == point);
        let is_on_it = |e: EntityId| self.entity(e).geometry.points().into_iter().any(is_it);
        constraint.points().into_iter().any(is_it) || constraint.entities().into_iter().any(is_on_it)
    }

    /// The way `way` along the spline of a leg as it lies on the turn of the leg. None where the Faces of the sketch no
    /// longer go around: it is refused with its copies.
    fn on_turn_of(&self, leg: &Leg, way: Vec3) -> Option<Vec3> {
        if leg.turn == 0 {
            return Some(way);
        }
        let motion = self.motion_of_turn(leg.turn, &self.point(leg.handle).name).ok()?;
        Some(motion.apply_vector(way.xy()).with_z(0.0))
    }

    /// The direction in which a leg starts anew against the curve of `other`, by the table of
    /// [`Sketch::handle_starts`]; none where the other curve is not valid as the sketch lies.
    fn direction_against(&self, turn: &LegTurn, other: EntityId) -> Option<Vec3> {
        let joint = self.point(turn.leg.joint).position;
        let geometry = &self.entity(other).geometry;
        let curve = placed_curve(&geometry.map(|&point| self.point(point).position)).ok()??;
        // The other curve leaves its start along its derivative and its end against it.
        let from_end = geometry.ends().and_then(|(first, last)| {
            let into = [(first, curve.t0, 1.0), (last, curve.t1, -1.0)];
            into.into_iter().find(|&(point, ..)| point == turn.leg.joint)
        });
        let (at, sense) = match from_end {
            Some((_, at, into)) => (at, -into),
            None => (curve.curve.project(joint, curve.t0, curve.t1).0, 1.0),
        };
        let tangent = curve.curve.derivative(at).normalized()? * sense;
        if turn.tangent {
            if from_end.is_some() {
                return Some(tangent);
            }
            let (along, length) = (turn.along.normalized()?, turn.along.length());
            return Some(match along.side_within(tangent, length, LINEAR_RESOLUTION) {
                // Across the curve neither side is nearer: the one along the curve.
                Comparison::Greater | Comparison::Within => tangent,
                Comparison::Less => -tangent,
            });
        }
        let across = |way: Vec3| {
            let part = way.perpendicular_to(tangent);
            part.normalized().filter(|_| beyond_resolution(part.length()))
        };
        let any = || match self.space() {
            SketchSpace::Planar => tangent.xy().perpendicular().with_z(0.0),
            SketchSpace::Spatial => tangent.any_perpendicular(),
        };
        Some(
            across(turn.along)
                .or_else(|| across(self.first_chord(&turn.leg)?))
                .unwrap_or_else(any),
        )
    }

    /// The way from the end of the spline to the fit point next to it, on the turn of the leg.
    fn first_chord(&self, leg: &Leg) -> Option<Vec3> {
        let EntityGeometry::InterpolatingSpline(spline) = &self.entity(leg.of.spline).geometry else {
            unreachable!("the end was taken from a spline through points")
        };
        let next = [spline.points.get(1), spline.points.iter().rev().nth(1)][leg.of.end];
        let next = next.expect("a spline goes through two points at least");
        self.on_turn_of(leg, self.point(*next).position - self.point(leg.of.joint).position)
    }

    /// The place `at` of the point `id` with those of the same point on every other turn of a Surface Sketch that has
    /// one ([`Sketch::on_every_turn`]).
    fn place_on_every_turn(&self, id: SketchPointId, at: Vec3) -> Vec<(SketchPointId, Vec3)> {
        let (original, turn) = self.point(id).copy.map_or((id, 0), |copy| (copy.of, copy.turn));
        let family = self.on_every_turn(original);
        let place = |(p, on): (SketchPointId, i32)| {
            let turns = on - turn;
            if turns == 0 {
                return Some((p, at));
            }
            // A sketch whose Faces no longer go around has no turns to move by; it is refused with its copies.
            let motion = self.motion_of_turn(turns, &self.point(p).name).ok()?;
            Some((p, motion.apply(at.xy()).with_z(0.0)))
        };
        family.into_iter().filter_map(place).collect()
    }

    /// Adds a `Tangent` or a `Perpendicular` that names a spline through points: the relation of the leg of each open
    /// end of the spline that lies on the other curve (module doc). Per such end, the start first,
    ///
    /// 1. the end is kept on the other curve: where it is no point on it by the structure of the sketch
    ///    ([`Sketch::is_on_curve`]), it gets `PointOnCurve` on it, if that curve takes one ([`Sketch::hold_on`]);
    /// 2. the handle of the end is shown where it has none, and its leg is made where it lacks one
    ///    ([`Sketch::end_leg`]); the spline keeps its shape;
    /// 3. the relation is added with the leg in place of the spline, checked and started as every constraint of an edit
    ///    ([`Sketch::check_constraint`], [`Sketch::start_continuity`]).
    ///
    /// Where the other curve is a spline through points too, it takes part by the leg of its own end at the contact.
    ///
    /// # Parameters
    /// - `constraint`: the constraint as the edit names it, on the points and entities of the sketch.
    ///
    /// # Returns
    /// None for a constraint that is no `Tangent` or `Perpendicular`, or names no spline through points: the sketch is
    /// unchanged, and the caller adds the constraint as it is. Otherwise the names the edit made: of the relations, one
    /// per end, then per end of the `PointOnCurve`, of the handles and of the legs, then of what the start of a
    /// continuity raised.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] with the spline if it is closed or named for both curves, and with the other
    /// curve if it has no curve (a point, a text, a plane), is a leg of that end of the spline, is a spline through
    /// points the end lies inside of, or is of a kind the relation does not take with a line (as
    /// [`Sketch::check_constraint`] refuses it; with the spline itself where only the other spline's end lies on it);
    /// [`SketchError::NotOnEntity`] with the end of the spline nearest to the other curve and that curve if no end
    /// lies on it; [`SketchError::Degenerate`] for a curve without a valid curve where it was solved, or a spline whose
    /// derivative at the end does not reach beyond the linear resolution in a third; [`SketchError::NoSharedEnd`] with
    /// both curves for the tangency with an arc in a spatial sketch at an end of the spline that is none of the arc;
    /// [`SketchError::NoOtherTurn`] for a copy on another turn of a sketch that no longer goes around.
    ///
    /// # Cost
    /// Per end one projection onto the other curve and O(entities + constraints) lookups.
    pub(crate) fn relate_spline_ends(
        &mut self,
        constraint: &Constraint<SketchPointId, EntityId>,
    ) -> Result<Option<Vec<Name>>, SketchError> {
        use GeometricConstraint as G;
        let (a, b) = match *constraint {
            Constraint::Geometric(G::Tangent { curve_a, curve_b } | G::Perpendicular { curve_a, curve_b }) => {
                (curve_a, curve_b)
            }
            Constraint::Geometric(_) | Constraint::Value(_) => return Ok(None),
        };
        let (spline, other) = match (self.is_through_points(a), self.is_through_points(b)) {
            (true, _) => (a, b),
            (false, true) => (b, a),
            (false, false) => return Ok(None),
        };
        let wrong = |s: &Sketch, e: EntityId| SketchError::WrongEntityKind(s.entity(e).name.clone());
        if spline == other {
            return Err(wrong(self, spline));
        }
        let reach = self.reach(spline, other)?;
        if reach.contacts.is_empty() {
            // Two splines through points meet for a relation end to end: an end of the other one that lies on this
            // one lies inside it, where this one has no leg.
            if self.is_through_points(other) && !self.reach(other, spline)?.contacts.is_empty() {
                return Err(wrong(self, spline));
            }
            return Err(SketchError::NotOnEntity {
                point: self.point(reach.nearest).name.clone(),
                entity: self.entity(other).name.clone(),
            });
        }
        let mut relations = Vec::new();
        let mut made = Vec::new();
        for contact in reach.contacts {
            let partner = if self.is_through_points(other) {
                let Some(end) = self.end_at(other, contact.at)? else {
                    return Err(wrong(self, other));
                };
                let (leg, names) = self.end_leg(other, end)?;
                made.extend(names);
                leg
            } else {
                other
            };
            if !self.is_on_curve(contact.point, other) {
                made.extend(self.hold_on(contact.point, other));
            }
            let (leg, names) = self.end_leg(spline, contact.end)?;
            made.extend(names);
            if leg == partner {
                return Err(wrong(self, other));
            }
            let relation = constraint.map(|&p| p, |&e| if e == spline { leg } else { partner });
            self.check_constraint(&relation).map_err(|refused| match refused {
                // Named by the curves of the relation: the leg goes with the edit that is refused.
                SketchError::NoSharedEnd { .. } => {
                    let [a, b] = [a, b].map(|curve| self.entity(curve).name.clone());
                    SketchError::NoSharedEnd { a, b }
                }
                refused => refused,
            })?;
            let raised = self.start_continuity(&relation);
            relations.push(self.insert_constraint(relation).1);
            made.extend(raised);
        }
        relations.extend(made);
        Ok(Some(relations))
    }

    /// True for a spline through points.
    fn is_through_points(&self, entity: EntityId) -> bool {
        matches!(self.entity(entity).geometry, EntityGeometry::InterpolatingSpline(_))
    }

    /// Where the ends of the spline through points `spline` lie against the curve of `other`: those within the linear
    /// resolution of it over its range lie on it, as the point of a split lies on its entity.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] with the spline if it is closed, and with `other` if it has no curve;
    /// [`SketchError::Degenerate`] for an entity without a valid curve where it was solved.
    fn reach(&self, spline: EntityId, other: EntityId) -> Result<Reach, SketchError> {
        let wrong = |e: EntityId| SketchError::WrongEntityKind(self.entity(e).name.clone());
        let (first, last) = self.entity(spline).geometry.ends().ok_or_else(|| wrong(spline))?;
        let curve = self.entity_curve(other)?.ok_or_else(|| wrong(other))?;
        let feet = [first, last].map(|point| curve.curve.project(self.point(point).position, curve.t0, curve.t1));
        let contacts = ENDS
            .into_iter()
            .zip([first, last])
            .zip(feet)
            .filter(|&(_, (_, distance))| !beyond_resolution(distance))
            .map(|((end, point), (at, _))| Contact { end, point, at })
            .collect();
        // Two measured distances, each known to the linear resolution: the sum of both tolerances.
        let nearest = match compare_with_tolerance(feet[0].1, feet[1].1, LINEAR_RESOLUTION + LINEAR_RESOLUTION) {
            // Equally near, either end names the failure: the start.
            Comparison::Less | Comparison::Within => first,
            Comparison::Greater => last,
        };
        Ok(Reach { contacts, nearest })
    }

    /// The end of the open curve of `entity` at its parameter `at`, by [`ENDS`]: the one whose place on the curve `at`
    /// is ([`same_place`]); none inside the curve, and for a closed curve.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for an entity without a valid curve where it was solved.
    fn end_at(&self, entity: EntityId, at: f64) -> Result<Option<usize>, SketchError> {
        let Some(curve) = self.entity_curve(entity)?.filter(|curve| !curve.closed) else {
            return Ok(None);
        };
        Ok(ENDS
            .into_iter()
            .zip([curve.t0, curve.t1])
            .find(|&(_, t)| same_place(&curve, at, t))
            .map(|(end, _)| end))
    }

    /// What stands for `curve` in a relation of direction at its end point `point`: of an open spline through points
    /// its leg there ([`Sketch::end_leg`]), any other curve itself.
    ///
    /// # Returns
    /// The entity, and the names of the handle and the leg where the edit made them.
    ///
    /// # Preconditions
    /// `point` is an end of `curve` if that is a spline through points.
    ///
    /// # Errors
    /// Those of [`Sketch::end_leg`].
    pub(crate) fn leg_at(
        &mut self,
        curve: EntityId,
        point: SketchPointId,
    ) -> Result<(EntityId, Vec<Name>), SketchError> {
        if !self.is_through_points(curve) {
            return Ok((curve, Vec::new()));
        }
        let (first, last) = self.entity(curve).geometry.ends().expect("an open spline has ends");
        let end = ENDS
            .into_iter()
            .zip([first, last])
            .find_map(|(end, at)| (at == point).then_some(end))
            .expect("the point is an end of the spline");
        self.end_leg(curve, end)
    }

    /// The leg of the open spline through points `spline` at its end `end` (by [`ENDS`]): the construction line from
    /// the end to its handle. The handle is shown where the end has none ([`Sketch::show_handle`]), and the leg is made
    /// where the handle has none. Of the copy of a spline on another turn of a Surface Sketch it is the copy of the leg
    /// of its original on that turn; handle and leg are shown on the original, which the copy follows.
    ///
    /// # Returns
    /// The leg, and the names of the handle and the leg where the edit made them.
    ///
    /// # Preconditions
    /// `spline` is an open spline through points.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for a spline whose derivative at the end does not reach beyond the linear
    /// resolution in a third; [`SketchError::NoOtherTurn`] for a copy in a sketch that no longer goes around.
    fn end_leg(&mut self, spline: EntityId, end: usize) -> Result<(EntityId, Vec<Name>), SketchError> {
        let (original, turn) = match self.entity(spline).copy {
            Some(copy) => (copy.of, copy.turn),
            None => (spline, 0),
        };
        let (first, last) = self
            .entity(original)
            .geometry
            .ends()
            .expect("an open spline has ends, as the caller checked");
        let point = [first, last][end];
        let mut made = self.show_handle(original, point)?;
        let EntityGeometry::InterpolatingSpline(shown) = &self.entity(original).geometry else {
            unreachable!("a spline through points stays one when its handle is shown")
        };
        let handle = *shown.handles()[end].expect("the handle of the end was shown");
        let leg = match self.leg([point, handle]) {
            Some(leg) => leg,
            None => {
                let (leg, name) = self.insert_leg([point, handle]);
                made.push(name);
                leg
            }
        };
        let leg = if turn == 0 {
            leg
        } else {
            self.entity_on_turn(leg, turn)?
        };
        Ok((leg, made))
    }
}
