//! The start of a solve from a solution in which a curve flipped, with that curve turned back there.
//!
//! A change of a length moves the joint of two curves. The closest solution leaves the points next to the joint about
//! where they were, so a joint that goes farther than the first leg of a spline is long, or a short line, runs past
//! its other point: this then lies on the side the curve is not to leave to, and as a direction has no sense for the
//! rows, there it stays. To carry the curve along from the stored state does not help, as the joint goes the same way
//! again. In the solution the lengths hold already, though, so what flipped is turned back there:
//!
//! - of a spline that ends at the joint the end alone, its points as the relation asks for them and its legs as long
//!   against the chord between its ends as they were, the way an edit that adds the relation starts it: a spline by
//!   control points in as many points as the relation sets ([`Sketch::run_on`]), one through points in its handle,
//!   whose leg is the curve at the joint;
//! - of any other curve what goes along with it at the joint ([`Start::carry`]), in the shape it had.
//!
//! Of the two curves of a joint the one is turned whose turn moves the points less, as the closest solution would.

use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_with_tolerance, sqrt};

use crate::before::Before;
use crate::curve::beyond_resolution;
use crate::entity::EntityGeometry;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

use super::start::Start;
use super::{Among, Hinge};

impl Start<'_> {
    /// This start with curve `k` of the hinge turned back to the side of the other one: its end alone if it is a spline
    /// or the leg of one that ends there, else with what goes along with it.
    ///
    /// # Returns
    /// None if nothing that is not carried yet can be moved.
    fn with_turned_back(&self, hinge: &Hinge, k: usize) -> Option<Self> {
        let mut turned = self.clone();
        (turned.turn_the_end(hinge, k) || turned.carry(hinge, k)).then_some(turned)
    }

    /// Turns the end of the spline alone which curve `k` of the hinge is, or whose leg it is.
    ///
    /// # Returns
    /// False if the curve is none that ends at the joint, or if its points there do not move or were carried already.
    fn turn_the_end(&mut self, hinge: &Hinge, k: usize) -> bool {
        let (joint, curve, other) = (hinge.joint.point, hinge.joint.curves[k], hinge.joint.curves[1 - k]);
        // The curve itself may have none there, as one folded onto itself.
        let Some(now) = self.laid.leaving(other, joint) else {
            return false;
        };
        let now = now.in_the_sense_of(&hinge.was[1 - k]);
        let geometry = &self.sketch.entity(curve).geometry;
        if !geometry.ends_at(&joint) {
            return false;
        }
        let to = hinge.joint.direction_of(k, now.along, hinge.side);
        let moves = |start: &Self, point: SketchPointId| !start.stands(point) && !start.carried.contains(&point);
        let turned = match geometry {
            EntityGeometry::ControlPointSpline(_) => {
                let order = self.order_between([curve, other]);
                let first = self.sketch.control_points_from(curve, joint)[1];
                if !moves(self, first) {
                    return false;
                }
                // The polygon as it lay, turned and grown with the spline.
                let (turn, growth) = (self.turn(hinge.was[k].along, to), self.growth(curve));
                let legs = self.sketch.legs_from(curve, joint).into_iter();
                let legs: Vec<Vec3> = legs.map(|leg| turn.apply_vector(leg) * growth).collect();
                self.laid.run_on([curve, other], joint, order, to, &legs)
            }
            EntityGeometry::Line(line) => {
                let far = if line.start == joint { line.end } else { line.start };
                let Some(spline) = self.sketch.spline_with_leg([joint, far]) else {
                    return false;
                };
                if !moves(self, far) {
                    return false;
                }
                let place = |point: SketchPointId| self.sketch.point(point).position;
                let length = place(joint).dist(place(far)) * self.growth(spline);
                let place = self.laid.point(joint).position + to * length;
                self.laid.set_position(far, place);
                vec![far]
            }
            _ => return false,
        };
        let has_turned = !turned.is_empty();
        self.carried.extend(turned);
        self.follow();
        has_turned
    }

    /// How many times as long as in the stored sketch the chord between the ends of the open curve is here; 1 where
    /// they lie on each other there.
    fn growth(&self, curve: EntityId) -> f64 {
        let chord = |sketch: &Sketch| {
            let (start, end) = sketch.entity(curve).geometry.ends()?;
            Some(sketch.point(start).position.dist(sketch.point(end).position))
        };
        match (chord(self.sketch), chord(&self.laid)) {
            (Some(was), Some(now)) if beyond_resolution(was) => now / was,
            _ => 1.0,
        }
    }

    /// The highest order in which a constraint of the sketch joins the two curves smoothly, at least 1.
    fn order_between(&self, curves: [EntityId; 2]) -> usize {
        let on = self.sketch.constraints_on_entity(curves[0]).into_iter();
        let joints = on.filter_map(|id| self.sketch.constraint(id).constraint.smooth_joint());
        let orders = joints.filter(|(joined, _)| joined.contains(&curves[1]));
        orders.map(|(_, order)| order).max().unwrap_or(1)
    }

    /// How far the points of this start lie from those of `other`: the root of the sum of the squares of their ways,
    /// which the closest solution makes the least.
    fn way_from(&self, other: &Start<'_>) -> f64 {
        let ways = self.laid.points().map(|(id, point)| {
            let way = point.position - other.laid.point(id).position;
            way.dot(way)
        });
        sqrt(ways.sum())
    }
}

impl Sketch {
    /// The open spline whose leg at the end `end` runs to `far`; none if the two are not such points.
    fn spline_with_leg(&self, [end, far]: [SketchPointId; 2]) -> Option<EntityId> {
        self.entities_on_point(far).into_iter().find(|&id| {
            let geometry = &self.entity(id).geometry;
            let pairs = geometry.leg_pairs();
            geometry.ends_at(&end) && pairs.into_iter().any(|pair| pair == [end, far] || pair == [far, end])
        })
    }

    /// This solution of `sketch` with every curve that flipped against `before` turned back, one after the other until
    /// none is left that can be, by the rules of the module. The shoulder of a conic comes to lie in its triangle,
    /// however much of that was turned.
    ///
    /// # Parameters
    /// - `sketch`: the sketch as it was stored before the solve.
    /// - `before`: the sketch before the change.
    ///
    /// # Returns
    /// None if nothing flipped, or nothing that did can be moved.
    ///
    /// # Cost
    /// That of [`Sketch::hinges`], and twice that of [`Sketch::turned`] for one hinge, for every curve that is turned.
    pub(crate) fn turned_back(&self, sketch: &Sketch, before: Before<'_>) -> Option<Sketch> {
        let mut start = Start::from_solution(sketch, self, before);
        let mut has_turned = false;
        loop {
            let hinges = start.laid.hinges(before, Among::All);
            let turned = hinges.iter().filter(|hinge| hinge.has_flipped).find_map(|hinge| {
                let [a, b] = [0, 1].map(|k| start.with_turned_back(hinge, k));
                let (Some(a), Some(b)) = (&a, &b) else {
                    return a.or(b);
                };
                let [way_a, way_b] = [a, b].map(|turned| turned.way_from(&start));
                Some(match compare_with_tolerance(way_a, way_b, LINEAR_RESOLUTION) {
                    Comparison::Less | Comparison::Within => a.clone(),
                    Comparison::Greater => b.clone(),
                })
            });
            let Some(turned) = turned else {
                break;
            };
            (start, has_turned) = (turned, true);
        }
        has_turned.then(|| start.into_sketch())
    }
}
