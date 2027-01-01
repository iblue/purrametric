//! A curve as an equation takes it that follows from points of the sketch: where it runs while a solve moves these, and
//! how far a point lies off it, with how that changes with the point and with every point of the curve.
//!
//! With the foot C of a point P on the curve, the way w = P − C and the unit tangent t there, P lies on the curve where
//! w × t is zero: across the tangent in the plane as in space, without a side. Between the ends of the curve the foot
//! moves with P and with the points of the curve; beyond an end it stays there, and the condition is that of the
//! straight line along the tangent of the end, as for a fixed curve.

use std::sync::Arc;

use pm_geometric_algorithms::CurveFoot;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{PointChange, representative_from};
use pm_numerics::Vec3;

use crate::curve::{PlacedCurve, placed_curve};
use crate::curve_change::CurveChange;
use crate::entity::EntityGeometry;
use crate::own_nodes::lying_with_nodes;

/// A curve whose points are the `P`, e.g. their columns in a system.
#[derive(Clone, Debug)]
pub(crate) struct MovingCurve<P> {
    /// The curve by its points.
    pub geometry: EntityGeometry<P>,
    /// The places of the fit points the nodes of a spline with nodes of its own belong to ([`lying_with_nodes`]); none
    /// for every other curve.
    pub laid: Option<Arc<Vec<Vec3>>>,
}

/// How far a point lies off a curve, with what its derivatives follow from.
pub(crate) struct OffCurve {
    /// w × t, the way from the foot to the point across the unit tangent there, in mm.
    pub off: Vec3,
    /// The unit tangent t at the foot.
    pub tangent: Vec3,
    /// The way w from the foot to the point.
    way: Vec3,
    /// The foot, with how it moves with the point.
    foot: CurveFoot,
    /// How the curve changes at the foot with its points, in their order.
    changes: Vec<PointChange>,
}

/// The unit tangent t = C′ / |C′| of a curve at a foot, and its change per parameter of the curve,
/// dt/ds = (C″ − (C″ · t) t) / |C′|.
pub(crate) fn unit_tangent(foot: &CurveFoot) -> (Vec3, Vec3) {
    let speed = foot.tangent.length();
    let t = foot.tangent * (1.0 / speed);
    (t, (foot.acceleration - t * foot.acceleration.dot(t)) * (1.0 / speed))
}

impl<P: Clone> MovingCurve<P> {
    /// The curve with its points `to` says for them.
    pub(crate) fn map<Q>(self, to: impl Fn(&P) -> Q) -> MovingCurve<Q> {
        MovingCurve {
            geometry: self.geometry.map(to),
            laid: self.laid,
        }
    }

    /// The curve as it lies where `at` puts its points, with how it changes; none where these give no curve.
    ///
    /// # Cost
    /// That of the curve and its change ([`CurveChange::of`]).
    pub(crate) fn placed(&self, at: impl Fn(&P) -> Vec3) -> Option<(PlacedCurve, CurveChange)> {
        let geometry = lying_with_nodes(&self.geometry, self.laid.as_ref().map(|laid| laid.as_slice()), at);
        let placed = placed_curve(&geometry).ok()??;
        let change = CurveChange::of(&geometry, &placed)?;
        Some((placed, change))
    }

    /// The parameter of the point of the curve nearest to `point`, the points of the curve where `at` puts them; none
    /// where these give no curve.
    ///
    /// # Cost
    /// That of the curve and a general projection onto it.
    pub(crate) fn nearest(&self, point: Vec3, at: impl Fn(&P) -> Vec3) -> Option<f64> {
        let (placed, _) = self.placed(at)?;
        Some(placed.curve.project(point, placed.t0, placed.t1).0)
    }

    /// How far `point` lies off the curve, the points of the curve where `at` puts them.
    ///
    /// # Parameters
    /// - `start`: the parameter near which its foot is sought, e.g. that of the point before the solve
    ///   ([`MovingCurve::nearest`]). A closed curve is searched over the period around it.
    ///
    /// # Returns
    /// None where the points give no curve.
    ///
    /// # Preconditions
    /// The curve is a spline, whose range stays the same wherever its points lie; `start` lies in it.
    ///
    /// # Cost
    /// That of the curve and its change ([`CurveChange::of`]), and a search of the foot from `start`
    /// ([`GeometricAlgorithmsCurve::foot_near`]).
    pub(crate) fn off(&self, point: Vec3, start: f64, at: impl Fn(&P) -> Vec3) -> Option<OffCurve> {
        let (placed, change) = self.placed(at)?;
        let period = placed.t1 - placed.t0;
        let (t0, t1) = if placed.closed {
            (start - period / 2.0, start + period / 2.0)
        } else {
            (placed.t0, placed.t1)
        };
        let foot = placed.curve.foot_near(point, t0, t1, start);
        let in_range = if placed.closed {
            representative_from(foot.t, placed.t0, period)
        } else {
            foot.t
        };
        let (tangent, _) = unit_tangent(&foot);
        let way = point - foot.at;
        Some(OffCurve {
            off: way.cross(tangent),
            tangent,
            way,
            changes: change.at(in_range),
            foot,
        })
    }
}

impl OffCurve {
    /// The derivatives of a residual r of the point off the curve, by the point and by every point of the curve in
    /// their order.
    ///
    /// With s the parameter of the foot, C′ the derivative of the curve there and Cₖ and C′ₖ the changes of the two
    /// with a point Pₖ of the curve:
    ///
    /// - d(w × t) = dw × t + w × dt with dw = dP − Cₖ dPₖ, as C′ × t = 0;
    /// - dt = (I − t tᵀ) C′ₖ dPₖ / |C′| + (dt/ds) ds;
    /// - ds = ∇s · (dP − Cₖ dPₖ) + (w · C′ₖ dPₖ) |∇s| / |C′|, from w · C′ = 0; zero where the foot stays at an end.
    ///
    /// # Parameters
    /// - `by_off`, `by_tangent`: the derivatives of r by w × t and by t.
    ///
    /// # Cost
    /// O(points of the curve), and one allocation of that size.
    pub(crate) fn derivatives(&self, by_off: Vec3, by_tangent: Vec3) -> (Vec3, Vec<Vec3>) {
        let (t, turn) = unit_tangent(&self.foot);
        let speed = self.foot.tangent.length();
        // By the way w at a fixed tangent, by the tangent at a fixed way, and by the parameter of the foot.
        let by_way = t.cross(by_off);
        let by_turn = by_off.cross(self.way) + by_tangent;
        let by_foot = turn.dot(by_turn);
        let by_rate =
            (by_turn - t * t.dot(by_turn)) * (1.0 / speed) + self.way * (by_foot * self.foot.rate.length() / speed);
        let by_place = by_way + self.foot.rate * by_foot;
        let by_points = self
            .changes
            .iter()
            .map(|by| by.rate.transposed() * by_rate - by.place.transposed() * by_place)
            .collect();
        (by_place, by_points)
    }
}

#[cfg(test)]
mod tests {
    use pm_geometric_algorithms::PROJECTION_TARGET;
    use pm_geometry::{CubicEnds, CurveEval};

    use super::*;
    use crate::entity::{ControlPointSplineEntity, InterpolatingSplineEntity};

    /// The step by which a point is moved for a difference, in mm.
    const STEP: f64 = 1e-4;

    /// How far a derivative may lie from the difference.
    const DIFFERENCE: f64 = 1e-6;

    /// How far a place of a curve may lie from its foot: how exactly a projection finds it, along the curve.
    const ON_CURVE: f64 = 2.0 * PROJECTION_TARGET;

    /// Splines through points and by control points, open and closed, one with nodes of its own, in space, with the
    /// places of their points.
    fn splines() -> Vec<(MovingCurve<usize>, Vec<Vec3>)> {
        let places = vec![
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(8.0, 5.0, -2.0),
            Vec3::new(17.0, 2.0, 3.0),
            Vec3::new(25.0, 6.0, 0.0),
        ];
        let points: Vec<usize> = (0..places.len()).collect();
        let through = |ends, nodes| {
            EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: points.clone(),
                ends,
                nodes,
            })
        };
        let by_controls = |closed| {
            EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                points: points.clone(),
                degree: 3,
                closed,
                knots: None,
            })
        };
        let of = |geometry, laid| MovingCurve { geometry, laid };
        let natural = CubicEnds::Open([None, None]);
        vec![
            (of(through(natural, None), None), places.clone()),
            (
                of(
                    through(natural, Some(vec![0.0, 0.2, 0.7, 1.0])),
                    Some(Arc::new(places.clone())),
                ),
                places.clone(),
            ),
            (of(through(CubicEnds::Closed, None), None), places.clone()),
            (of(by_controls(false), None), places.clone()),
            (of(by_controls(true), None), places),
        ]
    }

    /// The places with the point `k` moved by `by`.
    fn moved(places: &[Vec3], k: usize, by: Vec3) -> Vec<Vec3> {
        let mut moved = places.to_vec();
        moved[k] = moved[k] + by;
        moved
    }

    #[test]
    fn how_far_a_point_lies_off_changes_as_differences_say() {
        // Beside the curve; beyond its start, where an open one is run on straight; and beside a closed one on both
        // sides of where it closes, sought from the start and from shortly before the end.
        for (point, start) in [
            (Vec3::new(12.0, 6.0, 1.5), 0.4),
            (Vec3::new(-3.0, -1.0, 0.5), 0.0),
            (Vec3::new(1.0, 4.0, 0.5), 0.0),
            (Vec3::new(1.0, 4.0, 0.5), 0.95),
            (Vec3::new(3.0, -3.0, 0.5), 0.0),
        ] {
            for (spline, places) in splines() {
                let off = |point, places: &[Vec3]| spline.off(point, start, |&p| places[p]).expect("a curve");
                let here = off(point, &places);
                for (by_off, by_tangent) in [
                    (Vec3::X, Vec3::ZERO),
                    (Vec3::Z, Vec3::ZERO),
                    (Vec3::new(0.3, -0.5, 0.8), Vec3::new(1.0, 2.0, -0.5)),
                ] {
                    let residual = |o: &OffCurve| o.off.dot(by_off) + o.tangent.dot(by_tangent);
                    let (by_point, by_points) = here.derivatives(by_off, by_tangent);
                    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                        let at = |step: f64| residual(&off(point + axis * step, &places));
                        let error = by_point.dot(axis) - (at(STEP) - at(-STEP)) * (0.5 / STEP);
                        assert!(error.abs() < DIFFERENCE, "{spline:?} by the point: {error}");
                        for (k, by) in by_points.iter().enumerate() {
                            let at = |step: f64| residual(&off(point, &moved(&places, k, axis * step)));
                            let error = by.dot(axis) - (at(STEP) - at(-STEP)) * (0.5 / STEP);
                            assert!(error.abs() < DIFFERENCE, "{spline:?} by {k}: {error}");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_place_of_a_curve_is_its_own_foot_and_lies_on_it() {
        for (spline, places) in splines() {
            let (placed, _) = spline.placed(|&p| places[p]).expect("a curve");
            for t in [0.0, 0.3, 0.8] {
                let place = placed.curve.eval(t);
                let nearest = spline.nearest(place, |&p| places[p]).expect("a curve");
                let off = spline.off(place, nearest, |&p| places[p]).expect("a curve");
                assert!(
                    off.off.length() < ON_CURVE && off.way.length() < ON_CURVE,
                    "{spline:?} at {t}"
                );
            }
        }
    }

    #[test]
    fn a_curve_whose_points_lie_on_each_other_is_none() {
        for (spline, _) in splines() {
            assert!(spline.off(Vec3::X, 0.5, |_| Vec3::ZERO).is_none());
            assert!(spline.nearest(Vec3::X, |_| Vec3::ZERO).is_none());
        }
    }
}
