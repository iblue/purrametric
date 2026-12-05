//! The lengths a sketch holds and shows, in the metric of the sketch: the one place every equation of the solver that
//! holds a length takes it from, and the one place a dimension that holds one is measured.
//!
//! **The metric of the sketch** is that of the Faces of a Surface Sketch ([`crate::FacesLaidFlat::metric`]), on them
//! their own, so that a length is that of the image on the Faces. Where there is none (a planar sketch, a spatial one,
//! a Surface Sketch on Faces that unroll without strain) it is the flat's own, and the planar formulas give the
//! lengths: they are the special case of the integrals in the flat's own metric, the same up to rounding.
//!
//! **What holds a length**, each a quantity of stage 1 ([`crate::quantity`]) with its derivatives by the unknowns:
//! - the length of a segment ([`Lengths::segment`]): between two points, of a line;
//! - the signed length of a segment along a direction ([`Lengths::signed_segment`]), for a length that keeps a side:
//!   of the segment across a straight line from it to a point ([`Lengths::across_line`]), and of the segment along an
//!   axis from a point to the line through another across the axis ([`Lengths::along_axis`]). Its sign is that of the
//!   segment in the flat, and it passes through 0 smoothly where the ends meet, where a length has no derivative;
//! - the radius of a circle or an arc ([`Lengths::circle_radius`], [`Lengths::arc_radius`]): its length divided by
//!   the angle it turns by in the flat.
//!
//! In a metric, a length is integrated to [`SKETCH_LENGTH_ACCURACY`] and its derivatives by the ends of the segment, or
//! by the centre, the start and the angle of the arc, are chained onto their derivatives by the unknowns. Every other
//! relation of the sketch (incidence, directions, angles) is a condition in the flat and takes nothing from here.

use std::f64::consts::TAU;

use pm_geometry::{CurveJet, MeasuredLength, MetricLength, PlaneMetric};
use pm_numerics::{SKETCH_LENGTH_ACCURACY, Vec3};

use crate::quantity::{Axis, Grad, Scalar, Spatial, angle_between, guarded_inverse, opening};

/// Why the integration of a length in the metric of the sketch converges, for the `expect` of every such integration.
const CONVERGES: &str = "a length in the metric of the sketch converges: the metric is finite, bounded and continuous \
                         but for jumps across finitely many curves, as a plane metric is";

/// The lengths in the metric of a sketch (module doc): a view of the metric, none for the flat's own.
#[derive(Clone, Copy)]
pub(crate) struct Lengths<'a> {
    metric: Option<&'a dyn PlaneMetric>,
}

impl<'a> Lengths<'a> {
    /// The lengths in `metric`; in the flat's own without one.
    pub(crate) fn new(metric: Option<&'a dyn PlaneMetric>) -> Lengths<'a> {
        Lengths { metric }
    }

    /// The length of the segment from `a` to `b`: |b − a| in the flat, the integral of
    /// [`MetricLength::length_of_segment`] in a metric.
    ///
    /// # Preconditions
    /// With a metric, `a` and `b` lie in the plane (their z is 0 and no unknown), as the metric of a sketch exists in a
    /// planar one only; `a` and `b` depend on at most six unknowns together.
    ///
    /// # Cost
    /// O(1) in the flat; in a metric one adaptive integration of the segment
    /// ([`MetricLength::length_of_segment`]).
    pub(crate) fn segment(&self, a: &Spatial, b: &Spatial) -> Scalar {
        match self.metric {
            None => b.minus(a).length(),
            Some(metric) => {
                let measured = metric
                    .length_of_segment(a.value.xy(), b.value.xy(), SKETCH_LENGTH_ACCURACY)
                    .expect(CONVERGES);
                chained(&measured, [&a.x, &a.y, &b.x, &b.y])
            }
        }
    }

    /// The signed length of the segment from `a` to `b`, which runs along the unit direction `along`: positive where
    /// b − a points along it, negative against it, and smooth through 0 where the ends meet. (b − a) · `along` in the
    /// flat, the integral of [`MetricLength::signed_length_of_segment`] in a metric, whose derivatives are those of the
    /// signed length also where `along` turns with the ends, so that `along` is taken without derivatives.
    ///
    /// # Preconditions
    /// `along` is a unit vector, up to the guard of a division by a length, or of no length where the segment has no
    /// direction; b − a is parallel to it. With a metric, `a`, `b` and `along` lie in the plane (z 0, and no unknown),
    /// and `a` and `b` depend on at most six unknowns together.
    ///
    /// # Cost
    /// O(1) in the flat; in a metric one adaptive integration of the segment
    /// ([`MetricLength::signed_length_of_segment`]).
    pub(crate) fn signed_segment(&self, a: &Spatial, b: &Spatial, along: Vec3) -> Scalar {
        match self.metric {
            None => b.minus(a).dot(along),
            Some(metric) => {
                let measured = metric
                    .signed_length_of_segment(a.value.xy(), b.value.xy(), along.xy(), SKETCH_LENGTH_ACCURACY)
                    .expect(CONVERGES);
                chained(&measured, [&a.x, &a.y, &b.x, &b.y])
            }
        }
    }

    /// The signed distance of `point` from the straight line through `start` along `direction`, in the plane: the
    /// signed length of the segment across the line from the foot of the point ([`Spatial::foot_on`]) to the point,
    /// along the unit normal (d_y, −d_x) / |d| of the direction d, positive where the point lies to its right.
    ///
    /// # Preconditions
    /// The three lie in the plane (their z is 0 and no unknown), and depend on at most six unknowns together.
    ///
    /// # Cost
    /// As for [`Lengths::signed_segment`].
    pub(crate) fn across_line(&self, point: &Spatial, start: &Spatial, direction: &Spatial) -> Scalar {
        let foot = point.foot_on(start, direction);
        let d = direction.value;
        let normal = Vec3::new(d.y, -d.x, 0.0) * guarded_inverse(d.length());
        self.signed_segment(&foot, point, normal)
    }

    /// The signed distance of `b` from `a` along `axis`: the signed length of the segment along the axis from `a` to
    /// the line (in space the plane) through `b` across it, positive where `b` lies ahead of `a` along the axis.
    ///
    /// # Preconditions
    /// With a metric, `a` and `b` lie in the plane (their z is 0 and no unknown) and `axis` is x or y.
    ///
    /// # Cost
    /// As for [`Lengths::signed_segment`].
    pub(crate) fn along_axis(&self, a: &Spatial, b: &Spatial, axis: Axis) -> Scalar {
        self.signed_segment(a, &a.with_component(axis, b), axis.unit())
    }

    /// The radius of the circle about `center` of the radius `radius` in the flat: its length divided by a full turn.
    /// In the flat `radius` itself; in a metric as [`Lengths::arc_radius`] for the arc from `center` + (`radius`, 0)
    /// once around.
    ///
    /// # Preconditions
    /// With a metric, `center` lies in the plane (its z is 0 and no unknown), and the circle depends on at most six
    /// unknowns.
    ///
    /// # Cost
    /// O(1) in the flat; in a metric one adaptive integration of the circle.
    pub(crate) fn circle_radius(&self, center: &Spatial, radius: &Scalar) -> Scalar {
        let Some(metric) = self.metric else {
            return *radius;
        };
        let start = Spatial {
            value: Vec3::new(radius.value, 0.0, 0.0),
            x: radius.grad,
            y: Grad::zero(),
            z: Grad::zero(),
        };
        let turn = Scalar::constant(TAU);
        swept_radius(metric, center, &start, &turn, &turn, radius)
    }

    /// The radius of the arc about `center` from `start` to `end`, counterclockwise for `sense` 1 and clockwise for −1:
    /// its length divided by its opening angle in the flat. In the flat |start − center|; in a metric its length there
    /// ([`MetricLength::length_of_curve`] of [`CurveJet::arc`] from the start by its opening in its sense) times its
    /// flat radius over its flat length, which is the same quotient with the division by a length, guarded as every
    /// such division of the solver. The opening is that of the angle from the start to the end in the sense of the
    /// arc, in [0, 2π), and changes with that angle.
    ///
    /// # Preconditions
    /// With a metric, the three points lie in the plane (their z is 0 and no unknown), and depend on at most six
    /// unknowns together; `sense` is 1 or −1.
    ///
    /// # Cost
    /// O(1) in the flat; in a metric one adaptive integration of the arc.
    pub(crate) fn arc_radius(&self, center: &Spatial, start: &Spatial, end: &Spatial, sense: f64) -> Scalar {
        let u = start.minus(center);
        let flat = u.length();
        let Some(metric) = self.metric else {
            return flat;
        };
        let w = end.minus(center);
        let (beta, gu, gw) = angle_between(u.value.xy(), w.value.xy());
        let opened = opening(sense * beta);
        // The turn sense · opening(sense · β) changes as β does, the opening as sense · β.
        let mut by_beta = Grad::zero();
        by_beta.add_scaled(gu.x, &u.x);
        by_beta.add_scaled(gu.y, &u.y);
        by_beta.add_scaled(gw.x, &w.x);
        by_beta.add_scaled(gw.y, &w.y);
        let mut by_opening = Grad::zero();
        by_opening.add_scaled(sense, &by_beta);
        let turn = Scalar {
            value: sense * opened,
            grad: by_beta,
        };
        let angle = Scalar {
            value: opened,
            grad: by_opening,
        };
        swept_radius(metric, center, &u, &turn, &angle, &flat)
    }
}

/// The radius in `metric` of the arc about `center` that starts at `center` + `start` and turns by `turn`
/// (counterclockwise where positive, [`CurveJet::arc`]), whose radius in the flat is `flat` and opening `angle`
/// (|`turn`|): its length L there over its opening, taken as the flat radius times L over the flat length |`start`| ·
/// `angle`. That is L / `angle` with the sign of the flat radius (that of a circle is an unknown, which a solve may
/// take below 0), and the division is by a length, guarded as every such division of the solver.
///
/// # Preconditions
/// The quantities lie in the plane and depend on at most six unknowns together; `angle` is |`turn`|, |`flat`| is
/// |`start`|.
fn swept_radius(
    metric: &dyn PlaneMetric,
    center: &Spatial,
    start: &Spatial,
    turn: &Scalar,
    angle: &Scalar,
    flat: &Scalar,
) -> Scalar {
    let measured = metric
        .length_of_curve(
            |t| CurveJet::arc(center.value.xy(), start.value.xy(), turn.value, t),
            0.0,
            1.0,
            SKETCH_LENGTH_ACCURACY,
        )
        .expect(CONVERGES);
    let length = chained(&measured, [&center.x, &center.y, &start.x, &start.y, &turn.grad]);
    let extent = start.length();
    let mut by_flat_length = Grad::zero();
    by_flat_length.add_scaled(angle.value, &extent.grad);
    by_flat_length.add_scaled(extent.value, &angle.grad);
    // ρ·L·k with k = 1 / (Lf + guard) for the flat length Lf: its derivative is L·k·dρ + ρ·k·dL − ρ·L·k²·dLf.
    let k = guarded_inverse(extent.value * angle.value);
    let mut grad = Grad::zero();
    grad.add_scaled(length.value * k, &flat.grad);
    grad.add_scaled(flat.value * k, &length.grad);
    grad.add_scaled(-flat.value * length.value * k * k, &by_flat_length);
    Scalar {
        value: flat.value * length.value * k,
        grad,
    }
}

/// A length measured in a metric as a quantity of stage 1: its derivatives by the unknowns of what it measures, `by`,
/// chained onto their derivatives by the unknowns of the sketch.
///
/// # Preconditions
/// The quantities `by` depend on at most six unknowns together.
fn chained<const N: usize>(measured: &MeasuredLength<N>, by: [&Grad; N]) -> Scalar {
    let mut grad = Grad::zero();
    for (&g, d) in measured.gradient.iter().zip(by) {
        grad.add_scaled(g, d);
    }
    Scalar {
        value: measured.length,
        grad,
    }
}
