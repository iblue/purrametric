//! What becomes of a point that a cut takes off its entity: an end that is trimmed away, the middle of an arc whose
//! pieces have middles of their own, a point of a spline that no piece has.
//!
//! Such a point may still carry relations. On the straight line or the circle of the piece that is left, its carrier,
//! the point has one freedom, its place along it. **One equation that decides this place says nothing of the carrier**
//! and goes with the point, as a relation goes with the entity it was on. What says more holds the carrier, and the
//! piece must not lose it:
//!
//! - An equation that is met wherever the point lies on the carrier says nothing of the place and all of the carrier
//!   (the height of a horizontal line). It is as true at the end where the piece was cut, and **passes to that end**.
//! - More equations than the one freedom, or a point that is held where it is, hold the carrier through the point:
//!   **the point stays on it** (`PointOnCurve`) with its relations, as the sharp corner of a round does.
//!
//! | What is on the point | Equations | Met along the carrier | The point |
//! |---|---|---|---|
//! | nothing | 0 | | goes |
//! | it is the origin, a point of the model, or a copy on another turn | | | stays on the carrier |
//! | on a line, a circle or an edge of the model that crosses the carrier | 1 | no | goes |
//! | a dimension: the length of the entity, a distance from another point | 1 | no | goes |
//! | horizontal with another point, on a line that is not | 1 | no | goes |
//! | horizontal with another point or a height, on a horizontal line | 1 | yes | goes, the relation to the new end |
//! | on a line along which the entity lies | 1 | yes | goes, the relation to the new end |
//! | on two curves, two dimensions, a dimension and a relation | 2 | no | stays on the carrier |
//! | fixed, mirrored, the middle of another entity | 2 | no | stays on the carrier |
//! | an end of another entity, with at most one equation that is not met along the carrier | | | stays for that entity, off the carrier |
//! | an end of another entity, with more | | | stays for that entity, on the carrier |
//!
//! An end that only another entity ends on is let go: there the user cuts the corner open. A relation of a point
//! another entity ends on stays with it. A spline takes no point on it, so nothing holds it through a point that was
//! cut off, and only a point that something else uses stays.
//!
//! The relations of the copies of a point on other turns of a Surface Sketch count as its own.

use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::{CONSTRAINT_RESOLUTION, Comparison, Vec3, classify};

use crate::error::SketchError;
use crate::id::{ConstraintId, EntityId, SketchPointId};
use crate::sketch::Sketch;
use crate::system::System;

/// At how many places inside a piece an equation has to be met to be met along its carrier. The point meets a relation
/// on a straight line, a circle or an ellipse, and two of these that differ have at most four places in common; five
/// tell them apart.
const PLACES_ALONG: u32 = 5;

/// The freedom of a point on a carrier: its place along it.
const FREEDOM_ON_CARRIER: usize = 1;

/// A relation on a point that was cut off.
struct Hold {
    relation: ConstraintId,
    /// How many equations it is.
    equations: usize,
    /// Whether they are met wherever the point lies on the carrier.
    along: bool,
}

impl Sketch {
    /// Decides what becomes of `points`, which a cut took off their entity, by the table of the module: the carrier is
    /// that of `piece`, and `end` the end where it was cut, none if it has no end of its own there. A point that goes
    /// has no relation and no copy afterwards; removing it is left to the caller. Returns the names of the new
    /// constraints.
    ///
    /// # Preconditions
    /// The entity the points were cut off is gone from the sketch with its legs, and what is left of it is there.
    ///
    /// # Errors
    /// [`SketchError::Lost`] with the copies on other turns in a sketch that does not go around any more; those of
    /// [`Sketch::settle_patterns`].
    ///
    /// # Cost
    /// O(entities + constraints) per point, and for a point with relations [`PLACES_ALONG`] evaluations of the system.
    pub(crate) fn settle_cut_off(
        &mut self,
        points: &[SketchPointId],
        piece: EntityId,
        end: Option<SketchPointId>,
    ) -> Result<Vec<Name>, SketchError> {
        let mut created = Vec::new();
        for &point in points {
            created.extend(self.settle_cut_off_point(point, piece, end)?);
        }
        Ok(created)
    }

    /// [`Sketch::settle_cut_off`] for one point.
    fn settle_cut_off_point(
        &mut self,
        point: SketchPointId,
        piece: EntityId,
        end: Option<SketchPointId>,
    ) -> Result<Option<Name>, SketchError> {
        if self.is_held(point) {
            return Ok(self.hold_on(point, piece));
        }
        let mut turns = vec![(point, 0)];
        turns.extend(self.points().filter_map(|(id, p)| {
            let copy = p.copy.filter(|c| c.of == point)?;
            Some((id, copy.turn))
        }));
        let ends_another = turns.iter().any(|&(p, _)| !self.entities_on_point(p).is_empty());
        let mut holds = self.holds_on(&turns, piece)?;
        if let (Some(end), false) = (end, ends_another) {
            let mut left = Vec::with_capacity(holds.len());
            for hold in holds {
                if !(hold.along && self.pass_to_end(hold.relation, &turns, end)?) {
                    left.push(hold);
                }
            }
            holds = left;
        }
        let equations: usize = holds.iter().map(|h| h.equations).sum();
        let holds_carrier = equations > FREEDOM_ON_CARRIER || holds.iter().any(|h| h.along);
        let on = holds_carrier.then(|| self.hold_on(point, piece)).flatten();
        if on.is_none() && !ends_another {
            for hold in holds {
                self.delete_constraint(hold.relation);
            }
            // A copy would keep its original.
            let copies: Vec<SketchPointId> = turns[1..].iter().map(|&(p, _)| p).collect();
            self.remove_unused(&copies);
        }
        Ok(on)
    }

    /// The relations on the point `turns` lists on every turn it has a copy on, ascending by ID, each with its
    /// equations and whether they are met along the carrier of `piece`: at [`PLACES_ALONG`] places inside it,
    /// everything else where it is. Asked of the sketch with its patterns up to date, as they are after the edit: what
    /// went with the entity may have been a seed. A relation that goes with the instances of one holds nothing.
    ///
    /// # Errors
    /// As for [`Sketch::settle_cut_off`].
    fn holds_on(&self, turns: &[(SketchPointId, i32)], piece: EntityId) -> Result<Vec<Hold>, SketchError> {
        let mut relations: Vec<ConstraintId> = turns.iter().flat_map(|&(p, _)| self.constraints_on_point(p)).collect();
        relations.sort_unstable();
        relations.dedup();
        if relations.is_empty() {
            return Ok(Vec::new());
        }
        self.refuse_lost_copies()?;
        let mut settled = self.clone();
        settled.settle_patterns()?;
        let system = System::new(&settled, &settled);
        let mut holds: Vec<Hold> = relations
            .into_iter()
            .map(|relation| Hold {
                relation,
                equations: (0..system.rows())
                    .filter(|&row| system.owner(row) == Some(relation))
                    .count(),
                along: settled.has_constraint(relation),
            })
            .collect();
        let curve = self.entity_curve(piece)?.expect("a piece of a curve is a curve");
        for k in 1..=PLACES_ALONG {
            let t = curve.t0 + (curve.t1 - curve.t0) * f64::from(k) / f64::from(PLACES_ALONG + 1);
            let place = curve.curve.eval(t);
            let mut x = system.start();
            for &(p, turn) in turns {
                let at: Vec3 = match turn {
                    0 => place,
                    turn => self
                        .motion_of_turn(turn, &self.point(p).name)?
                        .apply(place.xy())
                        .with_z(0.0),
                };
                let column = system.point_column(p);
                for axis in 0..system.dimension() {
                    x[column + axis] = at[axis];
                }
            }
            let (residuals, _) = system.evaluate(&x);
            for hold in &mut holds {
                hold.along &= (0..system.rows())
                    .filter(|&row| system.owner(row) == Some(hold.relation))
                    .all(|row| match classify(residuals[row], CONSTRAINT_RESOLUTION) {
                        Comparison::Within => true,
                        Comparison::Less | Comparison::Greater => false,
                    });
            }
        }
        Ok(holds)
    }

    /// Puts `end` in the place of the point `turns` lists in `relation`, on every turn it names, and returns true;
    /// false if the relation names `end` already and so says something of the two.
    ///
    /// # Errors
    /// As for [`Sketch::settle_cut_off`].
    fn pass_to_end(
        &mut self,
        relation: ConstraintId,
        turns: &[(SketchPointId, i32)],
        end: SketchPointId,
    ) -> Result<bool, SketchError> {
        let constraint = self.constraint(relation).constraint.clone();
        let named = constraint.points();
        let mut targets = Vec::new();
        for &(p, turn) in turns.iter().filter(|(p, _)| named.contains(p)) {
            targets.push((p, self.point_on_turn(end, turn)?));
        }
        if targets.iter().any(|(_, to)| named.contains(to)) {
            return Ok(false);
        }
        let passed = constraint.map(
            |p| targets.iter().find(|(from, _)| from == p).map_or(*p, |&(_, to)| to),
            |e| *e,
        );
        self.set_constraint(relation, passed);
        Ok(true)
    }
}
