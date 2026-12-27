//! How orderly the control points of a surface lie: whether the rows of its net follow the surface or run to and fro
//! beside it, a net nobody can work with and the mark of a surface that ripples.

use std::cmp::Ordering;
use std::f64::consts::PI;

use pm_numerics::{LINEAR_RESOLUTION, Vec3, compare_exact, larger_exact, part_bound, polyline_turning, turning};

use crate::domain::ParameterAxis;
use crate::eval::SurfaceEval;
use crate::nurbs_surface::NurbsSurface;
use crate::spline_data::greville_abscissae;

/// The places per knot interval at which the direction of a parameter line is taken for its turning. Between two of
/// them the line may turn to and fro unseen; within one span of a spline of the degrees in use it bends the other way
/// a few times at most, so that eight parts see it.
const PLACES_PER_SPAN: usize = 8;

/// How much more the rows of an ordered net may turn than the lines of its surface beside them, in rad: 15°. With an
/// excess of 11° to 12° the rows still follow the surface to the eye, at 19° one of them shows a kink, and from 35° on
/// the points swing beside it; the bound lies between the first two. Judged on the nets of fills of degree 5,
/// independent of their size.
pub const ORDERED_EXCESS: f64 = PI / 12.0;

/// How the rows of control points along one direction of a net lie, the worst of all rows ([`NurbsSurface::net_order`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NetOrder {
    /// How much more a row turns ([`turning`]) than the parameter line of the surface beside it, in rad: about 0 where
    /// the rows follow the surface, a right angle and more where control points lie out of their row.
    pub excess: f64,
    /// The largest angle between two neighbouring legs of a row, in rad. It says nothing alone: a net of few points
    /// round a bend has large angles as well.
    pub bend: f64,
    /// The largest ratio between two neighbouring legs of a row, each over the distance of the parameters its points
    /// stand for ([`greville_abscissae`]); 1 for even rows.
    pub ratio: f64,
}

impl NetOrder {
    /// Whether the rows follow the surface: they turn by at most [`ORDERED_EXCESS`] more than it does.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{NetOrder, ORDERED_EXCESS};
    ///
    /// let rows = NetOrder { excess: 0.02, bend: 0.3, ratio: 1.4 };
    /// assert!(rows.is_ordered());
    /// assert!(!NetOrder { excess: 2.0 * ORDERED_EXCESS, ..rows }.is_ordered());
    /// ```
    pub fn is_ordered(&self) -> bool {
        compare_exact(
            self.excess,
            ORDERED_EXCESS,
            "how much the rows turn against the bound of ordered ones; a tie counts as ordered",
        ) != Ordering::Greater
    }
}

impl NurbsSurface {
    /// How orderly the rows of control points along `axis` lie: how much they turn beyond the parameter lines of the
    /// surface, how sharp their corners are and how uneven their legs.
    ///
    /// A control polygon turns at least as much as its curve, and one that follows its curve no more: the excess is
    /// free of the shape and of the number of points, and tells a net to work with from one whose points swing to and
    /// fro. Each row is measured against the line at the parameter across at which its points act most.
    ///
    /// # Parameters
    /// - `axis`: the direction along which the rows run.
    ///
    /// # Returns
    /// The largest of each measure over all rows. A leg within the linear resolution has no direction and no length
    /// that counts, so a row that is one point (at a pole) has none of them: excess and bend 0, ratio 1.
    ///
    /// # Cost
    /// One evaluation per place, eight per knot interval along `axis` and row across it.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{KnotVector, NurbsSurface, ParameterAxis};
    /// use pm_numerics::Vec3;
    ///
    /// // A strip whose rows of five points along v bend by 90° in even steps.
    /// let line = Arc::new(KnotVector::clamped_uniform(1, 1).expect("knots"));
    /// let quartic = Arc::new(KnotVector::clamped_uniform(4, 1).expect("knots"));
    /// let row = [(0.0, 0.0), (0.0, 1.0), (0.5, 1.9), (1.4, 2.4), (2.4, 2.4)];
    /// let points = [0.0, 1.0].iter().flat_map(|&x| row.map(|(y, z)| Vec3::new(x, y, z))).collect();
    /// let strip = NurbsSurface::new(line, quartic, points, Vec::new()).expect("a strip");
    /// let order = strip.net_order(ParameterAxis::V);
    /// assert!(order.excess < 0.05 && order.ratio < 1.1, "{order:?}");
    /// ```
    pub fn net_order(&self, axis: ParameterAxis) -> NetOrder {
        let [along, across] = match axis {
            ParameterAxis::U => [self.u_knots(), self.v_knots()],
            ParameterAxis::V => [self.v_knots(), self.u_knots()],
        };
        let stands_for = greville_abscissae(along.degree(), along.knots(), along.is_periodic());
        // The parameters of a closed row rise but for one place, where they start the period anew.
        let steps: Vec<f64> = stands_for
            .windows(2)
            .map(|t| t[1] - t[0])
            .map(|step| {
                match compare_exact(
                    step,
                    0.0,
                    "a step between means of the knots of one vector; it falls where the period starts anew",
                ) {
                    Ordering::Greater => step,
                    Ordering::Less | Ordering::Equal => step + along.period().unwrap_or(0.0),
                }
            })
            .collect();
        let lines = greville_abscissae(across.degree(), across.knots(), across.is_periodic());
        let columns = self.v_knots().count();
        let places: Vec<f64> = along
            .intervals()
            .flat_map(|(_, a, b)| (0..PLACES_PER_SPAN).map(move |k| part_bound(a, b, PLACES_PER_SPAN, k)))
            .chain([along.range().1])
            .collect();
        let largest =
            |a: f64, b: f64| larger_exact(a, b, "measures of the rows of one net, the largest of which counts");
        let mut order = NetOrder {
            excess: 0.0,
            bend: 0.0,
            ratio: 1.0,
        };
        for (k, &at) in lines.iter().enumerate() {
            let row: Vec<Vec3> = (0..stands_for.len())
                .map(|i| match axis {
                    ParameterAxis::U => self.points()[i * columns + k],
                    ParameterAxis::V => self.points()[k * columns + i],
                })
                .collect();
            let tangents = places.iter().map(|&t| match axis {
                ParameterAxis::U => self.derivatives(t, at, 1).at(1, 0),
                ParameterAxis::V => self.derivatives(at, t, 1).at(0, 1),
            });
            // The legs as vectors per parameter: their directions are those of the row, their lengths its evenness.
            let legs: Vec<Vec3> = row
                .windows(2)
                .zip(&steps)
                .filter(|(leg, _)| {
                    compare_exact(
                        leg[0].dist(leg[1]),
                        LINEAR_RESOLUTION,
                        "the length of a leg against the least one that counts; a tie counts for nothing",
                    ) == Ordering::Greater
                })
                .map(|(leg, step)| (leg[1] - leg[0]) * (1.0 / step))
                .collect();
            order.excess = largest(
                order.excess,
                polyline_turning(&row, LINEAR_RESOLUTION) - turning(tangents),
            );
            for pair in legs.windows(2) {
                let ratio = pair[0].length() / pair[1].length();
                order.bend = largest(order.bend, turning(pair.iter().copied()));
                order.ratio = largest(order.ratio, largest(ratio, 1.0 / ratio));
            }
        }
        order
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;
    use std::sync::Arc;

    use pm_numerics::{cos, sin};

    use super::*;
    use crate::knots::KnotVector;

    /// A strip of degree 5 along u and 1 along v whose rows are `row` at v = 0 and the same moved by 1 along z.
    fn strip(spans: usize, row: &[Vec3]) -> NurbsSurface {
        let along = Arc::new(KnotVector::clamped_uniform(5, spans).expect("knots"));
        let across = Arc::new(KnotVector::clamped_uniform(1, 1).expect("knots"));
        let points = row.iter().flat_map(|&p| [p, p + Vec3::Z]).collect();
        NurbsSurface::new(along, across, points, Vec::new()).expect("a strip")
    }

    /// The control points of a quarter circle of radius 10 over uniform knots, each at the angle it stands for.
    fn quarter(spans: usize) -> Vec<Vec3> {
        let knots = KnotVector::clamped_uniform(5, spans).expect("knots");
        greville_abscissae(5, knots.knots(), false)
            .into_iter()
            .map(|t| Vec3::new(10.0 * cos(t * FRAC_PI_2), 10.0 * sin(t * FRAC_PI_2), 0.0))
            .collect()
    }

    #[test]
    fn rows_that_follow_a_bend_have_no_excess_however_many_points_they_have() {
        for spans in [1, 4, 12] {
            let order = strip(spans, &quarter(spans)).net_order(ParameterAxis::U);
            assert!(order.excess < 0.05, "{spans} spans: {order:?}");
            assert!(order.ratio < 1.05, "{spans} spans: {order:?}");
            assert!(order.bend < FRAC_PI_2 / 4.0, "{spans} spans: {order:?}");
        }
    }

    #[test]
    fn a_point_out_of_its_row_shows_in_every_measure() {
        let mut row = quarter(4);
        row[4] = row[4] * 1.3;
        let order = strip(4, &row).net_order(ParameterAxis::U);
        assert!(order.excess > 1.0 && !order.is_ordered(), "{order:?}");
        assert!(order.bend > 0.7 && order.ratio > 1.2, "{order:?}");
    }

    #[test]
    fn each_direction_is_measured_on_its_own() {
        let mut row = quarter(4);
        row[4] = row[4] * 1.3;
        let order = strip(4, &row).net_order(ParameterAxis::V);
        assert_eq!((order.excess, order.bend, order.ratio), (0.0, 0.0, 1.0));
    }

    #[test]
    fn a_row_that_is_one_point_counts_for_nothing() {
        // A fan: its rows along u shrink to the origin at v = 1.
        let along = Arc::new(KnotVector::clamped_uniform(5, 4).expect("knots"));
        let across = Arc::new(KnotVector::clamped_uniform(1, 1).expect("knots"));
        let points = quarter(4).into_iter().flat_map(|p| [p, Vec3::ZERO]).collect();
        let fan = NurbsSurface::new(along, across, points, Vec::new()).expect("a fan");
        let order = fan.net_order(ParameterAxis::U);
        assert!(order.excess < 0.05 && order.ratio < 1.05, "{order:?}");
    }

    #[test]
    fn a_closed_row_is_measured_from_its_first_point_to_its_last() {
        let around = Arc::new(KnotVector::new(3, (0..=12).map(f64::from).collect(), true).expect("knots"));
        let across = Arc::new(KnotVector::clamped_uniform(1, 1).expect("knots"));
        let points = (0..around.count())
            .map(|k| 4.0 * FRAC_PI_2 * k as f64 / around.count() as f64)
            .map(|a| Vec3::new(10.0 * cos(a), 10.0 * sin(a), 0.0))
            .flat_map(|p| [p, p + Vec3::Z])
            .collect();
        let ring = NurbsSurface::new(around, across, points, Vec::new()).expect("a ring");
        let order = ring.net_order(ParameterAxis::U);
        assert!(order.excess < 0.05 && order.ratio < 1.05, "{order:?}");
    }
}
