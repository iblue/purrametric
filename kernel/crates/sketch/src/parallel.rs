//! The parallel of a curve as an equation takes it: the place a point of an offset has beside its source, with how it
//! changes with the points of that.
//!
//! The parallel lies at a distance to the left of the direction of the source, to the right for one below 0. With the
//! unit tangent T of the source and n = z × T:
//!
//! | The point | Its condition | By a point Pₖ of the source |
//! |---|---|---|
//! | lies on the parallel, or on that of the curve run on beyond its ends | (P − C) · n = d at its foot C | −∂C/∂Pₖᵀ n: the foot moves along T, and n turns towards T, which leaves the distance |
//! | is the end of the parallel | P = C + d n at the end | ∂C/∂Pₖ + d ∂n/∂T ∂C′/∂Pₖ |
//!
//! Only a line and an arc run on beyond their ends; on any other curve the foot is sought between them.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, representative_from};
use pm_numerics::{Mat3, Vec3};

use crate::curve::{PlacedCurve, placed_curve};
use crate::curve_change::CurveChange;
use crate::entity::EntityGeometry;
use crate::own_nodes::lying_with_nodes;

/// An end of a curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CurveEnd {
    Start,
    End,
}

/// The parallel of a curve whose points are the `P`, e.g. their columns in a system.
#[derive(Clone, Debug)]
pub(crate) struct Parallel<P> {
    /// The curve it is beside.
    pub source: EntityGeometry<P>,
    /// The places of the fit points the nodes of a spline with nodes of its own belong to ([`lying_with_nodes`]); none
    /// for every other curve.
    pub laid: Option<Arc<Vec<Vec3>>>,
    /// How far it lies to the left of that; below 0 to the right.
    pub distance: f64,
}

/// How far a point lies from a parallel.
pub(crate) struct Apart {
    /// How much farther to the left of the source than the parallel, in mm.
    pub distance: f64,
    /// Its derivative by the point.
    pub by_point: Vec3,
    /// Its derivatives by the points of the source, in their order.
    pub by_source: Vec<Vec3>,
}

/// The end of a parallel.
pub(crate) struct ParallelEnd {
    pub place: Vec3,
    /// Its derivatives by the points of the source, in their order.
    pub by_source: Vec<Mat3>,
}

/// The turn by a quarter counterclockwise about the normal of the plane, which takes the tangent of a curve to its left.
fn to_the_left() -> Mat3 {
    Mat3::cross_product(Vec3::Z)
}

/// The parameter of the foot of `point` on `placed`, a line and an arc run on beyond their ends; of an arc the one within
/// half a turn of its middle. With `near` only the half of the curve at that end is taken.
fn foot_on(placed: &PlacedCurve, point: Vec3, near: Option<CurveEnd>) -> f64 {
    let (t0, t1) = (placed.t0, placed.t1);
    let middle = (t0 + t1) / 2.0;
    match &placed.curve {
        Curve::Line(line) => (point - line.origin()).dot(line.direction()),
        Curve::Circle(circle) => representative_from(circle.frame().local(point).azimuth(), middle - PI, TAU),
        Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => {
            let (lo, hi) = match near {
                None => (t0, t1),
                Some(CurveEnd::Start) => (t0, middle),
                Some(CurveEnd::End) => (middle, t1),
            };
            placed.curve.project(point, lo, hi).0
        }
    }
}

impl<P: Clone> Parallel<P> {
    /// The source as it lies where `at` puts its points, with how it changes; none where these give no curve.
    fn placed(&self, at: impl Fn(&P) -> Vec3) -> Option<(PlacedCurve, CurveChange)> {
        let geometry = lying_with_nodes(&self.source, self.laid.as_ref().map(|laid| laid.as_slice()), at);
        let placed = placed_curve(&geometry).ok()??;
        let change = CurveChange::of(&geometry, &placed)?;
        Some((placed, change))
    }

    /// How far `point` lies from the parallel, the points of the source where `at` puts them.
    ///
    /// # Parameters
    /// - `near`: the end near which its foot lies, for a source both ends of which meet in one corner.
    ///
    /// # Returns
    /// The distance with its derivatives; none where the source is no curve or has no direction at the foot.
    ///
    /// # Preconditions
    /// The source is a line, an arc, an ellipse or an arc of one, a conic, a spline or a fixed curve.
    ///
    /// # Cost
    /// That of the curve and its change ([`CurveChange::of`]), and a projection onto it.
    pub(crate) fn apart(&self, point: Vec3, near: Option<CurveEnd>, at: impl Fn(&P) -> Vec3) -> Option<Apart> {
        let (placed, change) = self.placed(at)?;
        let t = foot_on(&placed, point, near);
        let normal = Vec3::Z.cross(placed.curve.derivative(t).normalized()?);
        let changes = change.at(t);
        Some(Apart {
            distance: (point - placed.curve.eval(t)).dot(normal) - self.distance,
            by_point: normal,
            by_source: changes.iter().map(|by| by.place.transposed() * -normal).collect(),
        })
    }

    /// The `end` of the parallel, the points of the source where `at` puts them.
    ///
    /// # Returns
    /// The end with its derivatives; none where the source is no curve or has no direction there.
    ///
    /// # Preconditions
    /// Those of [`Parallel::apart`]; the source has two ends.
    ///
    /// # Cost
    /// That of the curve and its change ([`CurveChange::of`]).
    pub(crate) fn end(&self, end: CurveEnd, at: impl Fn(&P) -> Vec3) -> Option<ParallelEnd> {
        let (placed, change) = self.placed(at)?;
        let t = match end {
            CurveEnd::Start => placed.t0,
            CurveEnd::End => placed.t1,
        };
        let rate = placed.curve.derivative(t);
        let tangent = rate.normalized()?;
        // The unit tangent turns by the part of the change of the rate across it.
        let across = (Mat3::IDENTITY - Mat3::outer_product(tangent, tangent)) * (1.0 / rate.length());
        let by_rate = to_the_left() * across * self.distance;
        Some(ParallelEnd {
            place: placed.curve.eval(t) + Vec3::Z.cross(tangent) * self.distance,
            by_source: change.at(t).iter().map(|by| by.place + by_rate * by.rate).collect(),
        })
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::CubicEnds;
    use pm_numerics::cos;

    use super::*;
    use crate::entity::{ArcEntity, ConicEntity, ControlPointSplineEntity, InterpolatingSplineEntity, LineEntity};

    /// The step by which a point is moved for a difference, in mm.
    const STEP: f64 = 1e-4;

    /// How far a derivative may lie from the difference.
    const DIFFERENCE: f64 = 1e-6;

    /// How far the end of a parallel may lie from it.
    const ROUNDING: f64 = 1e-9;

    /// A curve of every kind that has ends, with the places of its points; those of an arc and a conic lie on it.
    fn sources() -> Vec<(EntityGeometry<usize>, Vec<Vec3>)> {
        let at = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let through = vec![at(0.0, 0.0), at(8.0, 5.0), at(17.0, 2.0), at(25.0, 6.0)];
        vec![
            (
                EntityGeometry::Line(LineEntity { start: 0, end: 1 }),
                vec![at(1.0, 2.0), at(9.0, 5.0)],
            ),
            (
                EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                    points: (0..through.len()).collect(),
                    ends: CubicEnds::Open([None, None]),
                    nodes: None,
                }),
                through.clone(),
            ),
            (
                EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                    points: (0..through.len()).collect(),
                    degree: 3,
                    closed: false,
                    knots: None,
                }),
                through,
            ),
            (
                EntityGeometry::Conic(ConicEntity {
                    start: 0,
                    end: 1,
                    apex: 2,
                    shoulder: 3,
                }),
                vec![at(0.0, 0.0), at(12.0, 0.0), at(6.0, 8.0), at(6.0, 4.0)],
            ),
        ]
    }

    /// The places with the point `k` moved by `by`.
    fn moved(places: &[Vec3], k: usize, by: Vec3) -> Vec<Vec3> {
        let mut moved = places.to_vec();
        moved[k] = moved[k] + by;
        moved
    }

    #[test]
    fn the_ends_and_the_places_of_a_parallel_change_as_differences_say() {
        for (source, places) in sources() {
            for distance in [1.5, -1.5] {
                let parallel = Parallel {
                    source: source.clone(),
                    laid: None,
                    distance,
                };
                let end_at = |end, places: &[Vec3]| parallel.end(end, |&p| places[p]).expect("a parallel").place;
                let point = Vec3::new(6.0, 3.0, 0.0);
                let apart_at = |point, places: &[Vec3]| parallel.apart(point, None, |&p| places[p]).expect("a foot");
                let apart = apart_at(point, &places);
                for (k, axis) in (0..places.len()).flat_map(|k| [(k, Vec3::X), (k, Vec3::Y)]) {
                    let (after, before) = (moved(&places, k, axis * STEP), moved(&places, k, axis * -STEP));
                    for end in [CurveEnd::Start, CurveEnd::End] {
                        let there = parallel.end(end, |&p| places[p]).expect("a parallel");
                        let difference = (end_at(end, &after) - end_at(end, &before)) * (0.5 / STEP);
                        assert!(
                            (there.by_source[k] * axis).dist(difference) < DIFFERENCE,
                            "{source:?} by {k}"
                        );
                    }
                    let difference = apart_at(point, &after).distance - apart_at(point, &before).distance;
                    let error = apart.by_source[k].dot(axis) - difference * (0.5 / STEP);
                    assert!(error.abs() < DIFFERENCE, "{source:?} by {k}: {error}");
                }
                for axis in [Vec3::X, Vec3::Y] {
                    let by = |step: f64| apart_at(point + axis * step, &places).distance;
                    let error = apart.by_point.dot(axis) - (by(STEP) - by(-STEP)) * (0.5 / STEP);
                    assert!(error.abs() < DIFFERENCE, "{source:?}: {error}");
                }
            }
        }
    }

    #[test]
    fn the_end_of_a_parallel_lies_on_it_to_the_left_of_its_source() {
        for (source, places) in sources() {
            let parallel = Parallel {
                source,
                laid: None,
                distance: 2.0,
            };
            for end in [CurveEnd::Start, CurveEnd::End] {
                let place = parallel.end(end, |&p| places[p]).expect("a parallel").place;
                let apart = parallel
                    .apart(place, Some(end), |&p| places[p])
                    .expect("a foot")
                    .distance;
                assert!(apart.abs() < ROUNDING, "{apart}");
            }
        }
        let line = Parallel {
            source: EntityGeometry::Line(LineEntity {
                start: Vec3::ZERO,
                end: Vec3::X,
            }),
            laid: None,
            distance: 2.0,
        };
        let end = line.end(CurveEnd::End, |&p| p).expect("a parallel").place;
        assert!(end.dist(Vec3::new(1.0, 2.0, 0.0)) < ROUNDING);
    }

    #[test]
    fn a_line_and_an_arc_run_on_beyond_their_ends() {
        let line = Parallel {
            source: EntityGeometry::Line(LineEntity {
                start: Vec3::ZERO,
                end: Vec3::X,
            }),
            laid: None,
            distance: 2.0,
        };
        let beyond = line.apart(Vec3::new(7.0, 2.0, 0.0), None, |&p| p).expect("a foot");
        assert!(beyond.distance.abs() < ROUNDING);
        // A quarter of the circle of the radius 5, counterclockwise, whose left is its inside.
        let on = |angle: f64| Vec3::new(cos(angle), cos(angle - PI / 2.0), 0.0) * 5.0;
        let arc = Parallel {
            source: EntityGeometry::Arc(ArcEntity {
                center: Vec3::ZERO,
                start: on(0.0),
                mid: on(PI / 4.0),
                end: on(PI / 2.0),
            }),
            laid: None,
            distance: 1.0,
        };
        let beyond = arc.apart(Vec3::new(-4.0, 0.0, 0.0), None, |&p| p).expect("a foot");
        assert!(beyond.distance.abs() < ROUNDING);
    }
}
