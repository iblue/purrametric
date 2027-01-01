//! What holds the leg at an end of a spline, when the spline is cut, gets another form or becomes one of the other
//! kind.
//!
//! The leg at an open end of a spline, the construction line from the end to its handle or to the control point next to
//! it, is the tangent there. An edit that keeps the curve of the spline keeps that tangent, but seldom the length of
//! the leg: the handle of a piece lies nearer to its end by the share of the parameter the piece takes, and with a knot
//! or a degree more the control point next to the end is another one, nearer to it. So
//!
//! - **the leg goes on as the leg of that end**, the same line with its other point moved or replaced, and with it what
//!   holds its direction: a tangency with the curve the spline ends on, horizontal, parallel, an angle;
//! - **what measured its length goes**, as what was said of the length of a line goes when the line is cut: it would
//!   bend the curve back to the length the leg had;
//! - **a tangency with a curve it met at its other point goes** where that point is replaced: the leg does not reach
//!   the curve any more.
//!
//! A relation of the spline itself at its end, a tangency, a continuity or a right angle of a spline by control points,
//! is one of the leg where the spline becomes one through points, which the solver takes by its legs alone
//! ([`crate::end_relation`]). Of a continuity the tangent is left: a spline through points has no curvature at its ends
//! to hold.

use pm_naming::Name;

use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::entity::EntityGeometry;
use crate::id::{ConstraintId, EntityId, SketchPointId};
use crate::sketch::Sketch;

/// What becomes of a constraint when a leg gets another length.
#[derive(Clone, Debug, PartialEq)]
enum Fate {
    /// It says nothing about the leg, or something that holds with any length of it.
    Stays,
    /// It holds the direction of the leg by its two points: it names the new one.
    Renamed(Constraint<SketchPointId, EntityId>),
    /// It measured the length.
    Goes,
}

impl Sketch {
    /// Whether nothing holds the handle `far` of the spline `spline` but its leg from `end`: it is not held, nothing
    /// but the spline and the leg is built on it, no pattern turns about it, and no constraint names it but with `end`,
    /// which tells the direction or the length of the leg; nor does anything but its pattern hold what repeats it. Such
    /// a handle can move along the leg, and takes its instances along ([`Sketch::instances_behind`]).
    ///
    /// # Cost
    /// O(i · (points + entities + constraints)) for the i points of instances that follow it.
    pub(crate) fn is_of_leg_alone(&self, spline: EntityId, [end, far]: [SketchPointId; 2]) -> bool {
        let names_end = |c: ConstraintId| self.constraint(c).constraint.points().contains(&end);
        let repeats = |e: EntityId| self.entity(e).instance.is_some() && self.constraints_on_entity(e).is_empty();
        let is_of_pattern_alone = |instance: SketchPointId| {
            !self.is_center_of_pattern(instance)
                && self.constraints_on_point(instance).is_empty()
                && self.entities_on_point(instance).into_iter().all(repeats)
        };
        !self.is_built_beside(spline, far)
            && !self.is_center_of_pattern(far)
            && self.constraints_on_point(far).into_iter().all(names_end)
            && self.instances_behind(far).into_iter().all(is_of_pattern_alone)
    }

    /// Whether the point `point` of the spline `spline` stays without it: it is held, or an entity other than the
    /// spline and its legs is built on it.
    fn is_built_beside(&self, spline: EntityId, point: SketchPointId) -> bool {
        let legs = self.legs_of(spline);
        let mut on = self.entities_on_point(point).into_iter();
        self.is_held(point) || on.any(|e| e != spline && !legs.contains(&e))
    }

    /// Lets the leg of the spline `spline` from its end to its handle or control point go on as the one to `to`: the
    /// line stays, with what holds its direction, on its new point, and what measured its length goes (module doc).
    /// `to` is another point, or the old one after it moved along the leg. A constraint that names the two points of
    /// the leg is one of the leg, unless the old point stays where it is for another entity: it is still true of them
    /// then. Where the leg is gone, nothing happens. Another spline or conic that has a leg on the two points gets one of
    /// its own there if none is left.
    ///
    /// # Returns
    /// The name of that new leg, if there is one.
    ///
    /// # Parameters
    /// - `spline`: the spline, in its old form.
    /// - `end`, `from`: the end and the other point of the leg.
    /// - `to`: the other point it is to have.
    ///
    /// # Preconditions
    /// `to` lies on the ray from the end through where `from` lay before the edit.
    ///
    /// # Cost
    /// O(entities + constraints).
    pub(crate) fn carry_leg(
        &mut self,
        spline: EntityId,
        [end, from]: [SketchPointId; 2],
        to: SketchPointId,
    ) -> Option<Name> {
        let leg = self.leg([end, from])?;
        let is_replaced = from != to;
        let mut on = self.constraints_on_entity(leg);
        if !(is_replaced && self.is_built_beside(spline, from)) {
            on.extend(self.constraints_on_point(from));
        }
        on.sort_unstable();
        on.dedup();
        for id in on {
            if is_replaced && self.meets_at(id, leg, from) {
                self.delete_constraint(id);
                continue;
            }
            match fate(&self.constraint(id).constraint, leg, end, [from, to]) {
                Fate::Stays => {}
                Fate::Renamed(constraint) => self.set_constraint(id, constraint),
                Fate::Goes => self.delete_constraint(id),
            }
        }
        let geometry = self.entity(leg).geometry.map(|&p| if p == from { to } else { p });
        self.set_geometry(leg, geometry);
        let is_missing = self.leg([end, from]).is_none() && self.curve_with_leg([end, from], spline).is_some();
        is_missing.then(|| self.insert_leg([end, from]).1)
    }

    /// Lets the legs at the ends of the spline `spline` go on as those of its form `new`, or of the piece `new` of it,
    /// where their other point is another one ([`Sketch::carry_leg`]). An end one of the two has no leg at, a natural
    /// one or one of a closed spline, is left alone. Returns the names of the legs other curves got for them.
    ///
    /// # Preconditions
    /// `spline` has its old form, and `new` is one of the same curve, or of a part of it.
    ///
    /// # Cost
    /// O(entities + constraints) per end.
    pub(crate) fn carry_end_legs(&mut self, spline: EntityId, new: &EntityGeometry<SketchPointId>) -> Vec<Name> {
        let mut names = Vec::new();
        for (end, from) in end_legs(&self.entity(spline).geometry) {
            match end_legs(new).into_iter().find(|&(there, _)| there == end) {
                Some((_, to)) if to != from => names.extend(self.carry_leg(spline, [end, from], to)),
                Some(_) | None => {}
            }
        }
        names
    }

    /// Whether the constraint `id` is a tangency or a continuity of the leg `leg` with a curve it meets at its point
    /// `far`.
    fn meets_at(&self, id: ConstraintId, leg: EntityId, far: SketchPointId) -> bool {
        self.constraint(id)
            .constraint
            .smooth_joint()
            .is_some_and(|([a, b], _)| (a == leg || b == leg) && self.common_point(a, b) == Some(far))
    }

    /// The relations of direction of the spline `spline` with another curve, tangencies, continuities and right angles,
    /// each with the point at which it is formulated ([`Sketch::common_point`]).
    ///
    /// # Cost
    /// O(constraints) and that of [`Sketch::common_point`] per relation.
    pub(crate) fn joints_of(&self, spline: EntityId) -> Vec<(ConstraintId, SketchPointId)> {
        let on = self.constraints_on_entity(spline).into_iter();
        on.filter_map(|id| {
            let [a, b] = self.constraint(id).constraint.meeting_curves()?;
            Some((id, self.common_point(a, b)?))
        })
        .collect()
    }

    /// Gives the relations `joints` of the spline `spline`, which became one through points, to its legs (module doc):
    /// a tangency, a curvature continuity or a G3 with another curve becomes the tangency of the leg at the end where
    /// the two meet, a right angle that of the leg. A constraint on the spline that has no such form and none on a
    /// spline through points goes, e.g. one at a point inside it; so does a relation that would be told at another
    /// point, where the leg and the other curve have two points in common.
    ///
    /// # Parameters
    /// - `joints`: the relations of the spline as one by control points ([`Sketch::joints_of`]).
    ///
    /// # Preconditions
    /// `spline` is a spline through points with its legs, and its constraints are those it had as one by control points
    /// of the same curve.
    ///
    /// # Cost
    /// O(constraints + entities) per relation.
    pub(crate) fn relate_by_legs(&mut self, spline: EntityId, joints: &[(ConstraintId, SketchPointId)]) {
        let legs = end_legs(&self.entity(spline).geometry);
        for &(id, joint) in joints {
            let there = legs.iter().find(|&&(end, _)| end == joint);
            let leg = there.and_then(|&(end, far)| self.leg([end, far]));
            let constraint = &self.constraint(id).constraint;
            let (Some(leg), Some(curves)) = (leg, constraint.meeting_curves()) else {
                continue;
            };
            let [curve_a, curve_b] = curves.map(|e| if e == spline { leg } else { e });
            let relation = match constraint.smooth_joint() {
                Some(_) => G::Tangent { curve_a, curve_b },
                None => G::Perpendicular { curve_a, curve_b },
            };
            if self.common_point(curve_a, curve_b) == Some(joint) {
                self.set_constraint(id, Constraint::Geometric(relation));
            }
        }
        self.drop_refused_relations(spline);
    }

    /// Deletes the constraints of the spline `spline` that it does not take any more in its new form
    /// ([`Sketch::check_constraint`]), e.g. the tangency at an end it does not have any more.
    ///
    /// # Cost
    /// O(constraints), and that of the check per constraint of the spline.
    pub(crate) fn drop_refused_relations(&mut self, spline: EntityId) {
        for id in self.constraints_on_entity(spline) {
            if self.check_constraint(&self.constraint(id).constraint).is_err() {
                self.delete_constraint(id);
            }
        }
    }
}

/// The ends of an open spline that have a leg, each with the other point of the leg; none for any other entity.
fn end_legs(geometry: &EntityGeometry<SketchPointId>) -> Vec<(SketchPointId, SketchPointId)> {
    let Some((first, last)) = geometry.ends().filter(|_| geometry.is_spline()) else {
        return Vec::new();
    };
    let pairs = geometry.leg_pairs();
    let at = |end: SketchPointId, mut pairs: Vec<[SketchPointId; 2]>| {
        pairs.retain(|pair| pair.contains(&end));
        pairs.first().map(|&[a, b]| (end, if a == end { b } else { a }))
    };
    let from_start = at(first, pairs.clone());
    let from_end = at(last, pairs.into_iter().rev().collect());
    from_start.into_iter().chain(from_end).collect()
}

/// What becomes of `constraint` when the leg `leg` from `end`, which ran to the first of `far`, runs to the second one
/// at another distance in the same direction.
fn fate(
    constraint: &Constraint<SketchPointId, EntityId>,
    leg: EntityId,
    end: SketchPointId,
    [from, to]: [SketchPointId; 2],
) -> Fate {
    // The line of the leg goes on beyond its new point, as that of a line does beyond a cut.
    if constraint.needs_whole(&leg, true) {
        return Fate::Goes;
    }
    let points = constraint.points();
    if !(points.contains(&end) && points.contains(&from)) {
        return Fate::Stays;
    }
    match constraint {
        Constraint::Geometric(G::HorizontalPoints { .. } | G::VerticalPoints { .. } | G::DepthPoints { .. }) => {
            Fate::Renamed(constraint.map(|&p| if p == from { to } else { p }, |&e| e))
        }
        _ => Fate::Goes,
    }
}
