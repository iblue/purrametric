//! The side a curve leaves another one to: the start of a solve that keeps what runs on from folding back, and what
//! stands on a curve from changing over to its other side.
//!
//! A tangency, a continuity and parallel or collinear lines ask for one direction and not for its sense, perpendicular
//! lines for a right angle and not for which: their rows hold as well where one curve is turned half around at the
//! point they share. Where one of the two turns by more than a right angle, e.g. with the edge of the model it is, the
//! closest solution turns the other one against it by what is left to half a turn: what ran on smoothly lies folded
//! back over the edge, what stood on it stands on its other side. So a solution is asked whether every curve still
//! leaves the other to the side it did before the change ([`Sketch::hinges`]), and where one does not, the solve starts
//! once more with what hangs there turned along ([`Sketch::turned`]).

mod back;
mod start;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_with_tolerance, equal_exact,
};

use crate::before::Before;
use crate::constraint::{Constraint, GeometricConstraint as G, SketchConstraint};
use crate::curve::EntityCurve;
use crate::id::{ConstraintId, EntityId, SketchPointId};
use crate::sketch::{Sketch, SketchSpace};

pub(crate) use start::Turning;

/// Two curves with a point on both at which one of them ends, and a constraint on their directions there.
#[derive(Clone, Copy, Debug)]
struct Joint {
    point: SketchPointId,
    curves: [EntityId; 2],
    /// Whether the constraint holds them at a right angle, else in one direction.
    across: bool,
}

/// How a curve leaves a point on it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Leaving {
    /// The place of the point.
    at: Vec3,
    /// The direction there, a unit vector: into the curve where it ends at the point, else along it.
    pub(crate) along: Vec3,
    /// The end the curve has there: 1 if it starts there, −1 if it ends there; none for a place inside or beyond.
    end: Option<f64>,
    /// The fraction of the range of the curve at which the point lies ([`EntityCurve::fraction_at`]).
    fraction: f64,
}

/// A joint one of whose curves left the other to a side before a change, with how they leave it before and after.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Hinge {
    joint: Joint,
    /// The side before, as the sketch was solved; never `Within`.
    side: Comparison,
    /// How they left it where the sketch lay before; as it was solved where one has no direction there.
    was: [Leaving; 2],
    /// In the sense of `was` ([`Leaving::in_the_sense_of`]). None where a curve has no direction there any more, as one
    /// that vanished.
    now: Option<[Leaving; 2]>,
    /// The one of the curves that turned less, the first where neither did.
    turned_less: usize,
    /// Whether one curve leaves the other to another side than it did, or has no direction there any more.
    pub(crate) has_flipped: bool,
}

/// Which hinges of a sketch are asked for ([`Sketch::hinges`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Among {
    /// Those one of whose curves moved.
    Moved,
    /// All.
    All,
}

impl Joint {
    /// The side to which the second curve leaves the first: the sign of the cosine or of the sine of the angle from the
    /// first to the second, whichever the constraint does not take to 0; `Within` where it leaves it to neither.
    fn side(&self, [a, b]: [Vec3; 2]) -> Comparison {
        let measure = if self.across { a.cross(b).z } else { a.dot(b) };
        classify(measure, ANGULAR_RESOLUTION)
    }

    /// The direction of curve `k` in which the second curve leaves the first to `side` where the other curve has the
    /// direction `other`.
    ///
    /// # Preconditions
    /// `side` is not `Within`.
    fn direction_of(&self, k: usize, other: Vec3, side: Comparison) -> Vec3 {
        let to_the_greater = match (self.across, k) {
            (false, _) => other,
            (true, 0) => other.cross(Vec3::Z),
            (true, _) => Vec3::Z.cross(other),
        };
        match side {
            Comparison::Greater => to_the_greater,
            Comparison::Less => -to_the_greater,
            Comparison::Within => panic!("a curve that leaves another one to neither side has no direction of a side"),
        }
    }
}

impl Leaving {
    /// How `curve` leaves the point at the parameter `t`, which lies `at`; none where it has no direction there.
    ///
    /// # Parameters
    /// - `end`: as the field.
    fn of(curve: &EntityCurve, t: f64, at: Vec3, end: Option<f64>) -> Option<Leaving> {
        Some(Leaving {
            at,
            along: (curve.curve.derivative(t) * end.unwrap_or(1.0)).normalized()?,
            end,
            fraction: curve.fraction_at(t),
        })
    }

    /// The same with its direction told in the sense in which `was` tells it, how the curve left the point before a
    /// change. The change may have cut the curve back from the point, or have let it end there: then it runs through
    /// the point as before, but one of the two is told into the curve and the other along it.
    fn in_the_sense_of(self, was: &Leaving) -> Leaving {
        let along_the_curve = |leaving: &Leaving| leaving.end.unwrap_or(1.0);
        Leaving {
            along: self.along * (along_the_curve(&self) * along_the_curve(was)),
            ..self
        }
    }
}

impl Sketch {
    /// The first constraint of this solution that is to continue a curve in its curvature or in the change of that,
    /// that `before` does not have, and whose curves turn back into each other in a cusp where they end: the equations
    /// of the curvature hold there as well, but no curve goes on. A curve related to itself turns back nowhere. One that
    /// a dissolved pattern leaves between the curves of an instance is none: they lay there as those of the seeds do.
    ///
    /// # Cost
    /// O(constraints), and the curves of the two per such constraint that `before` does not have.
    pub(crate) fn new_cusp(&self, before: &Sketch) -> Option<&Name> {
        let turns_back = |&(id, held): &(ConstraintId, &SketchConstraint)| {
            let curved = held
                .constraint
                .smooth_joint()
                .filter(|&([a, b], order)| order > 1 && a != b);
            let is_new = |(curves, order)| before.try_constraint(id).is_none() && !before.repeats_joint(curves, order);
            let leavings = curved.filter(|&joint| is_new(joint)).and_then(|([a, b], _)| {
                let point = self.common_point(a, b)?;
                Some([self.leaving(a, point)?, self.leaving(b, point)?])
            });
            leavings.is_some_and(|[a, b]| {
                a.end.and(b.end).is_some()
                    && a.along.side_within(b.along, 1.0, LINEAR_RESOLUTION) == Comparison::Greater
            })
        };
        self.constraints().find(turns_back).map(|(_, held)| &held.name)
    }

    /// Whether the two curves lie in one instance of a pattern, and a constraint of the order `order` continues the
    /// curves they repeat into each other, those of the seeds or of an instance these are repeated from.
    ///
    /// # Cost
    /// O(constraints) per pattern the curves come through.
    fn repeats_joint(&self, curves: [EntityId; 2], order: usize) -> bool {
        let mut of = curves;
        loop {
            let instances = of.map(|curve| self.try_entity(curve).and_then(|entity| entity.instance));
            let [Some(a), Some(b)] = instances else { return false };
            if (a.pattern, a.steps) != (b.pattern, b.steps) {
                return false;
            }
            of = [a.of, b.of];
            let continues = |id: ConstraintId| {
                let joint = self.constraint(id).constraint.smooth_joint();
                joint.is_some_and(|([a, b], has)| has == order && ([a, b] == of || [b, a] == of))
            };
            if self.constraints_on_entity(of[0]).into_iter().any(continues) {
                return true;
            }
        }
    }

    /// The joint of a constraint, if it holds the directions of two curves at a point on both. Perpendicular curves
    /// have sides in a plane alone.
    fn joint(&self, constraint: &Constraint<SketchPointId, EntityId>) -> Option<Joint> {
        let (curves, across) = self.held_in_direction(constraint)?;
        let point = self.common_point(curves[0], curves[1])?;
        Some(Joint { point, curves, across })
    }

    /// The two curves whose directions the constraint holds where they meet, with whether at a right angle; none for a
    /// constraint of another kind.
    fn held_in_direction(&self, constraint: &Constraint<SketchPointId, EntityId>) -> Option<([EntityId; 2], bool)> {
        match *constraint {
            Constraint::Geometric(
                G::Tangent { curve_a, curve_b }
                | G::CurvatureContinuous { curve_a, curve_b }
                | G::G3 { curve_a, curve_b }
                | G::Parallel {
                    line_a: curve_a,
                    line_b: curve_b,
                }
                | G::Collinear {
                    line_a: curve_a,
                    line_b: curve_b,
                },
            ) => Some(([curve_a, curve_b], false)),
            Constraint::Geometric(G::Perpendicular { curve_a, curve_b }) if self.space() == SketchSpace::Planar => {
                Some(([curve_a, curve_b], true))
            }
            _ => None,
        }
    }

    /// How the curve of `entity` leaves the point, which lies on it: at the fraction a dimension holds it at, else at
    /// its foot on the curve, of a line or an arc also beyond its ends; none for an entity without a curve or a
    /// direction there.
    pub(crate) fn leaving(&self, entity: EntityId, point: SketchPointId) -> Option<Leaving> {
        let curve = self.entity_curve(entity).ok().flatten()?;
        let at = self.point(point).position;
        if curve.start == Some(point) {
            return Leaving::of(&curve, curve.t0, at, Some(1.0));
        }
        if curve.end == Some(point) {
            return Leaving::of(&curve, curve.t1, at, Some(-1.0));
        }
        let t = match self.fraction_of(point, entity) {
            Some(fraction) => curve.parameter_at(fraction),
            None => match curve.foot_on_carrier(at) {
                Some(foot) => foot,
                None => curve.curve.project(at, curve.t0, curve.t1).0,
            },
        };
        Leaving::of(&curve, t, at, None)
    }

    /// How the curves of `joint` leave its point in this sketch; none where one of them has no curve or no direction
    /// there.
    fn leavings(&self, joint: Joint) -> Option<[Leaving; 2]> {
        let [a, b] = joint.curves;
        Some([self.leaving(a, joint.point)?, self.leaving(b, joint.point)?])
    }

    /// The joint as `before`, which has its curves, has it: at the same point; where that was made since, at the point
    /// it stands in the place of, which is the same end of the same curves there. None if they had no such point, or if
    /// it was not on both.
    fn joint_before(&self, joint: Joint, before: &Sketch) -> Option<Joint> {
        if before.try_point(joint.point).is_some() {
            return before.is_on_both(joint.point, joint.curves).then_some(joint);
        }
        let [a, b] = joint.curves;
        let point = before.common_point(a, b)?;
        let ends_on = |sketch: &Sketch, point: SketchPointId| {
            joint.curves.map(|curve| {
                let points = sketch.entity(curve).geometry.points();
                points.into_iter().position(|p| p == point)
            })
        };
        (ends_on(before, point) == ends_on(self, joint.point)).then_some(Joint { point, ..joint })
    }

    /// Whether the entity is in `before` as it is here, with its points at the same places.
    pub(crate) fn is_where_it_was(&self, entity: EntityId, before: &Sketch) -> bool {
        let geometry = &self.entity(entity).geometry;
        before.try_entity(entity).is_some_and(|was| was.geometry == *geometry)
            && geometry
                .points()
                .iter()
                .all(|&point| self.point_is_where_it_was(point, before))
    }

    /// Whether the joint, which this sketch and `before` have, lies in `before` as it does here.
    fn has_joint_where(&self, joint: Joint, before: &Sketch) -> bool {
        joint.curves.iter().all(|&curve| self.is_where_it_was(curve, before))
            && self.point_is_where_it_was(joint.point, before)
    }

    /// Whether the point is in `before` at the same place as here.
    fn point_is_where_it_was(&self, point: SketchPointId, before: &Sketch) -> bool {
        before.try_point(point).is_some_and(|was| {
            equal_exact(
                &was.position,
                &self.point(point).position,
                "a place against its copy from before the solve: moved or not",
            )
        })
    }

    /// The joints of this sketch where a curve left the other to a side in `before`, held there by the same constraint
    /// at the same point ([`Sketch::joint_before`]), at which one of the two ended, in the order of the constraints. A
    /// curve cut back from the point since, as by a fillet or a chamfer, still leaves it. Two curves that end there and
    /// are held in one direction have a side only where they run on in one another, not folded back.
    ///
    /// # Parameters
    /// - `among`: all of them, or those where one of the two curves moved.
    ///
    /// # Cost
    /// O(constraints), and per relation of the kinds of the module on curves `among` asks for their point
    /// ([`Sketch::common_point`]) and their directions there, here and in `before` as it was solved, and as it is laid
    /// where that differs.
    pub(crate) fn hinges(&self, before: Before<'_>, among: Among) -> Vec<Hinge> {
        let hinge = |constraint: &Constraint<SketchPointId, EntityId>| {
            let (curves, _) = self.held_in_direction(constraint)?;
            if among == Among::Moved && curves.iter().all(|&curve| self.is_where_it_was(curve, before.laid)) {
                return None;
            }
            let joint = self.joint(constraint)?;
            let joint_before = self.joint_before(joint, before.solved)?;
            let solved = before.solved.leavings(joint_before)?;
            if solved.iter().all(|leaving| leaving.end.is_none()) {
                return None;
            }
            // On the same Faces and in a plane the joint is laid as it was solved.
            let was = match before.laid.has_joint_where(joint_before, before.solved) {
                true => solved,
                false => before.laid.leavings(joint_before).unwrap_or(solved),
            };
            let now = self.leavings(joint);
            let now = now.map(|now| [0, 1].map(|k| now[k].in_the_sense_of(&was[k])));
            let side_of = |leavings: [Leaving; 2]| joint.side(leavings.map(|leaving| leaving.along));
            let was_side = side_of(solved);
            let had_side = match was_side {
                Comparison::Less => true,
                Comparison::Within => false,
                Comparison::Greater => joint.across || !solved.iter().all(|leaving| leaving.end.is_some()),
            };
            had_side.then_some(Hinge {
                joint,
                side: was_side,
                was,
                now,
                turned_less: now.map_or(0, |now| {
                    let [kept_a, kept_b] = [0, 1].map(|k| was[k].along.dot(now[k].along));
                    match compare_with_tolerance(kept_a, kept_b, ANGULAR_RESOLUTION) {
                        Comparison::Greater | Comparison::Within => 0,
                        Comparison::Less => 1,
                    }
                }),
                has_flipped: now
                    .map(side_of)
                    .is_none_or(|side| side != Comparison::Within && side != was_side),
            })
        };
        let held_before = self.constraints().filter(|(id, held)| {
            let was = before.solved.try_constraint(*id);
            was.is_some_and(|was| was.constraint == held.constraint)
        });
        held_before.filter_map(|(_, held)| hinge(&held.constraint)).collect()
    }
}
