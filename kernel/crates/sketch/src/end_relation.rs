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

use std::collections::BTreeMap;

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
use crate::sketch::Sketch;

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

/// Where the ends of a spline through points lie against another curve.
struct Reach {
    /// The ends that lie on the curve, the start first.
    contacts: Vec<Contact>,
    /// The end nearest to the curve, which names the failure where none lies on it.
    nearest: SketchPointId,
}

impl Sketch {
    /// Initial positions for new or collapsed spline handles tangent to a line at a shared end.
    /// The handle leaves the joint away from the other end of the line. Its length stays that of
    /// the exposed leg, or comes from the natural end derivative where the leg has collapsed.
    /// The solver still applies all constraints including those on the handle itself.
    ///
    /// # Cost
    /// One scan of the entities and, with candidate handles, one of the constraints. O(log h) per
    /// lookup and O(h) space for h handles. One interpolation per collapsed end.
    pub(crate) fn tangent_starts(&self, before: &Sketch) -> impl Iterator<Item = (SketchPointId, Vec3)> {
        let mut legs = BTreeMap::new();
        for (_, entity) in self.entities() {
            let EntityGeometry::InterpolatingSpline(spline) = &entity.geometry else {
                continue;
            };
            let Some((first, last)) = entity.geometry.ends() else {
                continue;
            };
            for (end, handle) in spline.handles().into_iter().enumerate() {
                let Some(&handle) = handle else { continue };
                let joint = [first, last][end];
                let origin = self.point(joint).position;
                let mut length = origin.dist(self.point(handle).position);
                if beyond_resolution(length) {
                    if before.try_point(handle).is_some() {
                        continue;
                    }
                } else {
                    let geometry = entity
                        .geometry
                        .without_point(&handle)
                        .expect("removing a handle leaves its spline")
                        .map(|&point| self.point(point).position);
                    let Ok(Some(natural)) = placed_curve(&geometry) else {
                        continue;
                    };
                    let derivative = natural.curve.derivative([natural.t0, natural.t1][end]);
                    length = origin.dist(InterpolatingSplineEntity::handle_place(end, origin, derivative));
                    if !beyond_resolution(length) {
                        continue;
                    }
                }
                legs.insert((joint, handle), length);
            }
        }
        let mut starts: BTreeMap<SketchPointId, (&Name, Vec3)> = BTreeMap::new();
        if !legs.is_empty() {
            for (_, constraint) in self.constraints() {
                let Constraint::Geometric(GeometricConstraint::Tangent { curve_a, curve_b }) = constraint.constraint
                else {
                    continue;
                };
                let (a, b) = (&self.entity(curve_a).geometry, &self.entity(curve_b).geometry);
                let Some(joint) = a.shared_end(b) else { continue };
                let (EntityGeometry::Line(a), EntityGeometry::Line(b)) = (a, b) else {
                    continue;
                };
                let [left, right] = [a, b].map(|line| if line.start == joint { line.end } else { line.start });
                for (handle, far) in [(left, right), (right, left)] {
                    let Some(&length) = legs.get(&(joint, handle)) else {
                        continue;
                    };
                    let partner = self.point(far);
                    // Two new legs must not swap directions. Keep the one with the earlier name.
                    if legs.contains_key(&(joint, far)) && self.point(handle).name < partner.name {
                        continue;
                    }
                    // Several lines can constrain the same handle. Start on the first by name.
                    if starts.get(&handle).is_some_and(|(name, _)| **name <= partner.name) {
                        continue;
                    }
                    let origin = self.point(joint).position;
                    let away = origin - partner.position;
                    let distance = away.length();
                    if beyond_resolution(distance) {
                        starts.insert(handle, (&partner.name, origin + away * (length / distance)));
                    }
                }
            }
        }
        starts.into_iter().map(|(handle, (_, position))| (handle, position))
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
    /// derivative at the end does not reach beyond the linear resolution in a third; [`SketchError::PlanarOnly`] as
    /// for a line; [`SketchError::NoOtherTurn`] for a copy on another turn of a sketch that no longer goes around.
    ///
    /// # Cost
    /// Per end one projection onto the other curve and O(entities + constraints) lookups.
    pub(crate) fn relate_spline_ends(
        &mut self,
        constraint: &Constraint<SketchPointId, EntityId>,
    ) -> Result<Option<Vec<Name>>, SketchError> {
        use GeometricConstraint as G;
        let (a, b) = match *constraint {
            Constraint::Geometric(G::Tangent { curve_a, curve_b }) => (curve_a, curve_b),
            Constraint::Geometric(G::Perpendicular { line_a, line_b }) => (line_a, line_b),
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
            self.check_constraint(&relation)?;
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
