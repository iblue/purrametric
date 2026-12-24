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

use std::collections::BTreeSet;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::CurveEval;
use pm_numerics::{ANGULAR_RESOLUTION, Comparison, Transform, Vec3, classify, compare_with_tolerance, equal_exact};

use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::followed::hanging_together;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::{Sketch, SketchSpace};

/// Two curves with a point on both at which one of them ends, and a constraint on their directions there.
#[derive(Clone, Copy, Debug)]
struct Joint {
    point: SketchPointId,
    curves: [EntityId; 2],
    /// Whether the constraint holds them at a right angle, else in one direction.
    across: bool,
}

/// The directions of the two curves of a joint, unit vectors: of a curve that ends there the one into it, of one that
/// runs through the point the one along it.
#[derive(Clone, Copy, Debug)]
struct Directions {
    of: [Vec3; 2],
    /// Whether both curves end there.
    are_ends: bool,
}

/// A joint whose curves moved, with the turns that would have kept them to their sides.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Hinge {
    /// The joint, where it is, and where it was.
    point: SketchPointId,
    at: Vec3,
    was_at: Vec3,
    /// The two curves, the one that turned less first.
    turns: [Turn; 2],
    /// Whether one curve leaves the other to another side than it did.
    pub(crate) has_flipped: bool,
}

/// The turn that takes a curve along with the other one of its joint.
#[derive(Clone, Copy, Debug)]
struct Turn {
    curve: EntityId,
    /// Its direction before the change.
    from: Vec3,
    /// The direction in which it leaves the other curve, as that one is now, to the side it did.
    to: Vec3,
}

/// What a start turns along ([`Sketch::turned`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Turning {
    /// What hangs on the model: at every hinge the curve that no derivation yields, where one yields the other.
    OnTheModel,
    /// At every hinge that flipped the curve that turned less, which gave way where the other one was made to turn; the
    /// other one where nothing hangs on that.
    GaveWay,
    /// At every hinge that flipped the curve that turned more; the other one where nothing hangs on that.
    TurnedMore,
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

impl Sketch {
    /// The joint of a constraint, if it holds the directions of two curves at a point on both. Perpendicular curves
    /// have sides in a plane alone.
    fn joint(&self, constraint: &Constraint<SketchPointId, EntityId>) -> Option<Joint> {
        let (curves, across) = match *constraint {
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
            ) => ([curve_a, curve_b], false),
            Constraint::Geometric(G::Perpendicular { line_a, line_b }) if self.space() == SketchSpace::Planar => {
                ([line_a, line_b], true)
            }
            _ => return None,
        };
        let point = self.common_point(curves[0], curves[1])?;
        Some(Joint { point, curves, across })
    }

    /// The directions of the curves of `joint` in this sketch; none where neither ends there, or where one of them has
    /// no curve or no direction there.
    fn directions(&self, joint: Joint) -> Option<Directions> {
        let direction = |entity: EntityId| -> Option<(Vec3, bool)> {
            let curve = self.entity_curve(entity).ok().flatten()?;
            let (along, is_end) = if curve.start == Some(joint.point) {
                (curve.curve.derivative(curve.t0), true)
            } else if curve.end == Some(joint.point) {
                (-curve.curve.derivative(curve.t1), true)
            } else {
                let at = match self.fraction_of(joint.point, entity) {
                    Some(fraction) => curve.parameter_at(fraction),
                    None => {
                        curve
                            .curve
                            .project(self.point(joint.point).position, curve.t0, curve.t1)
                            .0
                    }
                };
                (curve.curve.derivative(at), false)
            };
            Some((along.normalized()?, is_end))
        };
        let [(a, a_ends), (b, b_ends)] = [direction(joint.curves[0])?, direction(joint.curves[1])?];
        (a_ends || b_ends).then_some(Directions {
            of: [a, b],
            are_ends: a_ends && b_ends,
        })
    }

    /// Whether the entity is in `before` as it is here, with its points at the same places.
    fn is_where_it_was(&self, entity: EntityId, before: &Sketch) -> bool {
        let geometry = &self.entity(entity).geometry;
        let is_there = |&point: &SketchPointId| {
            before.try_point(point).is_some_and(|was| {
                equal_exact(
                    &was.position,
                    &self.point(point).position,
                    "a place against its copy from before the solve: moved or not",
                )
            })
        };
        before.try_entity(entity).is_some_and(|was| was.geometry == *geometry) && geometry.points().iter().all(is_there)
    }

    /// The joints of this sketch where a curve left the other to a side in `before`, held there by the same constraint,
    /// and one of the two moved, in the order of the constraints. Two curves that end there and are held in one
    /// direction have a side only where they run on in one another, not folded back.
    ///
    /// # Cost
    /// O(constraints), and per relation of the kinds of the module at a point on both curves the point
    /// ([`Sketch::common_point`]) and, where one of the curves moved, both here and in `before`.
    pub(crate) fn hinges(&self, before: &Sketch) -> Vec<Hinge> {
        let mut hinges = Vec::new();
        for (id, held) in self.constraints() {
            let Some(joint) = self.joint(&held.constraint) else {
                continue;
            };
            if before
                .try_constraint(id)
                .is_none_or(|was| was.constraint != held.constraint)
                || joint.curves.iter().all(|&curve| self.is_where_it_was(curve, before))
            {
                continue;
            }
            let (Some(now), Some(was)) = (self.directions(joint), before.directions(joint)) else {
                continue;
            };
            let (side, was_side) = (joint.side(now.of), joint.side(was.of));
            let had_side = match was_side {
                Comparison::Less => true,
                Comparison::Within => false,
                Comparison::Greater => joint.across || !now.are_ends,
            };
            if !had_side {
                continue;
            }
            let [a, b] = [0, 1].map(|k| Turn {
                curve: joint.curves[k],
                from: was.of[k],
                to: joint.direction_of(k, now.of[1 - k], was_side),
            });
            let [kept_a, kept_b] = [0, 1].map(|k| was.of[k].dot(now.of[k]));
            hinges.push(Hinge {
                point: joint.point,
                at: self.point(joint.point).position,
                was_at: before.point(joint.point).position,
                turns: match compare_with_tolerance(kept_a, kept_b, ANGULAR_RESOLUTION) {
                    Comparison::Greater | Comparison::Within => [a, b],
                    Comparison::Less => [b, a],
                },
                has_flipped: side != Comparison::Within && side != was_side,
            });
        }
        hinges
    }

    /// This sketch with what hangs on curves of `hinges` turned along: per hinge that `turning` takes the points that
    /// hang together with the curve it takes there, without passing through the joint or a point that is held, moved
    /// with the joint and turned about it as the other curve turned, and the joint itself unless it is held. A point
    /// moves with the first hinge that takes it.
    ///
    /// # Parameters
    /// - `hinges`: those of the solution of this sketch, or of this sketch itself if it has none.
    /// - `turning`: which hinges, and which of their curves.
    ///
    /// # Returns
    /// None if no point can be moved.
    ///
    /// # Cost
    /// Per hinge the groups of the points that hang together (O(entities · log points)).
    pub(crate) fn turned(&self, hinges: &[Hinge], turning: Turning) -> Option<Sketch> {
        let about = match self.space() {
            SketchSpace::Planar => Some(Vec3::Z),
            SketchSpace::Spatial => None,
        };
        let mut turned = self.clone();
        let mut moved: BTreeSet<SketchPointId> = BTreeSet::new();
        for hinge in hinges {
            let [less, more] = hinge.turns;
            let is_taken = |turn: Turn| self.entity(turn.curve).is_taken();
            let candidates = match turning {
                Turning::OnTheModel if is_taken(less) != is_taken(more) => {
                    let hanging = if is_taken(less) { more } else { less };
                    [Some(hanging), None]
                }
                Turning::GaveWay if hinge.has_flipped => [Some(less), Some(more)],
                Turning::TurnedMore if hinge.has_flipped => [Some(more), Some(less)],
                _ => continue,
            };
            let groups = hanging_together(self, |point| point != hinge.point && !self.is_held(point));
            let hanging = |turn: Turn| {
                let points = self.entity(turn.curve).geometry.points();
                let group = groups.iter().find(|group| points.iter().any(|p| group.contains(p)))?;
                Some((turn, group))
            };
            let Some((turn, group)) = candidates.into_iter().flatten().find_map(hanging) else {
                continue;
            };
            let along = Transform::from_turn_between(Vec3::ZERO, turn.from, turn.to, about);
            let joint = Some(&hinge.point).filter(|&&point| !self.is_held(point));
            for &point in group.iter().chain(joint) {
                if moved.insert(point) {
                    let seen = self.point(point).position - hinge.was_at;
                    turned.set_position(point, hinge.at + along.apply_vector(seen));
                }
            }
        }
        (!moved.is_empty()).then_some(turned)
    }
}
