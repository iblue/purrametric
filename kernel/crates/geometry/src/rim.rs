//! The side of a surface its derivatives are taken from at a place on or beside a line across which they jump.
//!
//! A Face often ends on such a line: on the end of the knots of its NURBS, beyond which the extension continues the
//! surface with C2 only, or on a knot inside it. The curve of the Edge lies within the tolerance of the Edge from that
//! line and from its curve in the parameter plane, so the latter wanders to both sides of the line by up to the sum of
//! the two. The derivatives of the surface at the places of that
//! curve are then in turn those of the Face and those of what lies beyond it: a third derivative that jumps to and fro
//! along an Edge on which that of the Face is smooth. Whoever asks for the derivatives of a Face along its Edge asks
//! for them at the place this module gives.

use std::cmp::Ordering;

use pm_numerics::{
    ANGULAR_RESOLUTION, Box2, Comparison, Vec2, Vec3, classify, compare_exact, larger_exact, smaller_exact,
};

use crate::derivatives::SurfaceDerivatives;
use crate::eval::{PCurveEval, SurfaceEval};
use crate::pcurve::PCurve;
use crate::surface::Surface;

impl Surface {
    /// The place whose derivatives up to `order` are those of the side to which `way` leads from `uv`, where a line
    /// across which they jump ([`Surface::joints_in`]) runs through `uv` or lies at most `reach` ahead of it.
    ///
    /// | The line, seen from `uv` along `way` | The parameter across it |
    /// |---|---|
    /// | none within `reach` | that of `uv` |
    /// | through `uv`, or ahead within `reach` | on its far side ([`crate::Singularity::sides`]), of several the last |
    /// | behind `uv` | that of `uv`, which lies on the side asked for |
    /// | `way` runs along it | that of `uv`: `way` borders on both sides |
    /// | `way` is zero or square to the surface ([`ANGULAR_RESOLUTION`]) | that of `uv`: no side is asked for |
    ///
    /// So the derivatives at the place are the limits from the side asked for, up to their change over two parameter
    /// resolutions. On a pole within `reach` the parameter that says nothing about the point ([`Surface::pole_axis`])
    /// stays as it is.
    ///
    /// # Parameters
    /// - `uv`: the place on the surface.
    /// - `way`: the direction in space; only its part in the tangent plane counts, not its length, and none asks for no
    ///   side.
    /// - `reach`: how far ahead along `way` a line counts as running through `uv`, in mm: the tolerance within which
    ///   `uv` is known, or 0 for a place that is exact.
    /// - `order`: the highest order of the derivatives that will be asked for.
    ///
    /// # Returns
    /// The place, no farther than `reach` from `uv` to first order; `uv` itself where the surface is singular there and
    /// a direction in space names no change of the parameters. A line on which the surface ends is none that is passed.
    ///
    /// # Preconditions
    /// `uv` lies on the surface; `reach` ≥ 0; `order` ≥ 1.
    ///
    /// # Cost
    /// Nothing for an analytic surface ([`Surface::is_analytic`]), which has no such line. Otherwise the first
    /// derivatives at `uv`, one call of [`Surface::joints_in`] and the test for a pole.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{C2_JOINT_ORDER, KnotVector, NurbsSurface, Surface, SurfaceEval};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // The sheet (u, v, v³) over [0, 1]²: its third derivative along v is 6, beyond the end v = 0 that of the
    /// // extension.
    /// let line = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
    /// let cubic = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
    /// let row = |u: f64| (0..4).map(move |k| Vec3::new(u, k as f64 / 3.0, if k == 3 { 1.0 } else { 0.0 }));
    /// let sheet = NurbsSurface::new(line, cubic, row(0.0).chain(row(1.0)).collect(), Vec::new()).expect("a sheet");
    /// let sheet = Surface::Nurbs(Arc::new(sheet));
    ///
    /// // A place that should lie on the end v = 0 and lies a hair beyond it.
    /// let uv = Vec2::new(0.5, -1e-6);
    /// assert!((sheet.derivatives(uv.x, uv.y, 3).at(0, 3).z - 6.0).abs() > 1.0);
    /// let on = sheet.side_towards(uv, Vec3::Y, 1e-5, C2_JOINT_ORDER);
    /// assert!((sheet.derivatives(on.x, on.y, 3).at(0, 3).z - 6.0).abs() < 1e-9);
    /// // What lies farther beyond the end than the reach is meant to lie there.
    /// assert_eq!(sheet.side_towards(uv, Vec3::Y, 1e-7, C2_JOINT_ORDER), uv);
    /// ```
    pub fn side_towards(&self, uv: Vec2, way: Vec3, reach: f64, order: usize) -> Vec2 {
        if self.is_analytic() {
            return uv;
        }
        self.side_ahead(uv, &self.derivatives(uv.x, uv.y, 1), way, reach, order)
    }

    /// The place at `t` of the curve `pcurve` of this surface whose derivatives up to `order` are those of the side
    /// on the left of the curve in the parameter plane (`left`) or on its right: for a Face the place at which to ask
    /// for its derivatives along its Edge, `pcurve` the curve of the Edge and `reach` the tolerance of the Edge.
    ///
    /// The rule is that of [`Surface::side_towards`] with the way across the curve into that side: where the Edge runs
    /// along a line across which the derivatives jump, on the end of the knots or inside them, every place of the
    /// curve gives those of the side the Face lies on, however the curve wanders across the line within `reach`. Where
    /// the Edge crosses such a line the Face lies on both sides of it, and the derivatives jump along the Edge as they
    /// do on the Face.
    ///
    /// # Parameters
    /// - `pcurve`: the curve in the parameter plane of this surface.
    /// - `t`: its parameter.
    /// - `left`: whether the side asked for lies to the left of the curve, u to the right and v up.
    /// - `tol`: the tolerance of the edge, in mm: how far its curve may lie from `pcurve`, and as far from the line of
    ///   the surface it runs along. A line within the sum of both counts.
    /// - `order`: the highest order of the derivatives that will be asked for.
    ///
    /// # Returns
    /// The place; that of the curve itself where the surface is singular or the curve stands still.
    ///
    /// # Preconditions
    /// The curve lies on the surface at `t`; `tol` ≥ 0; `order` ≥ 1.
    ///
    /// # Cost
    /// The curve at `t`; for a surface that is not analytic its first derivatives, and that of
    /// [`Surface::side_towards`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{C2_JOINT_ORDER, Frame, Line2, PCurve, Plane, Surface};
    /// use pm_numerics::{Vec2, Vec3};
    ///
    /// // A plane has no line across which a derivative jumps: the place is that of the curve.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let edge = PCurve::Line2(Line2::new(Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0)));
    /// assert_eq!(plane.beside_curve(&edge, 2.0, true, 1e-5, C2_JOINT_ORDER), Vec2::new(2.0, 1.0));
    /// ```
    pub fn beside_curve(&self, pcurve: &PCurve, t: f64, left: bool, tol: f64, order: usize) -> Vec2 {
        if self.is_analytic() {
            return pcurve.eval(t);
        }
        let on = pcurve.derivatives(t, 1);
        let uv = on.at(0);
        let at = self.derivatives(uv.x, uv.y, 1);
        // Left of the curve in the parameter plane is left of its image, seen from the side of S_u × S_v.
        let way = at.at(1, 0).cross(at.at(0, 1)).cross(at.image(on.at(1)));
        self.side_ahead(uv, &at, if left { way } else { -way }, 2.0 * tol, order)
    }

    /// [`Surface::side_towards`] with the first derivatives `at` at `uv`, on a surface that is not analytic.
    fn side_ahead(&self, uv: Vec2, at: &SurfaceDerivatives, way: Vec3, reach: f64, order: usize) -> Vec2 {
        assert!(
            order >= 1,
            "a derivative that jumps across a line has an order of at least 1"
        );
        let Some(rate) = way.normalized().and_then(|way| at.parameters_of(way)) else {
            return uv;
        };
        // The part of the unit way in the tangent plane: the sine of its angle with the normal.
        let part = at.image(rate).length();
        let step = match classify(part, ANGULAR_RESOLUTION) {
            Comparison::Greater => reach / part,
            Comparison::Within | Comparison::Less => return uv,
        };
        let ahead = uv + rate * step;
        let ahead = match self.pole_axis(uv, reach) {
            Some(free) => ahead.with_component(free.index(), uv.component(free.index())),
            None => ahead,
        };
        let mut place = uv;
        for line in self.joints_in(Box2::from_point(uv).union(&Box2::from_point(ahead)), order) {
            let axis = line.across();
            let [below, above] = line.sides();
            let on = place.component(axis);
            let beyond = match compare_exact(
                rate.component(axis),
                0.0,
                "the way across a line, whose sign tells the side it leads to; along the line it borders on both",
            ) {
                Ordering::Greater => larger_exact(on, above, "a place and the far side of a line, the farther ahead"),
                Ordering::Less => smaller_exact(on, below, "a place and the far side of a line, the farther ahead"),
                Ordering::Equal => on,
            };
            place = place.with_component(axis, beyond);
        }
        place
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_numerics::sin;

    use super::*;
    use crate::cylinder::Cylinder;
    use crate::frame::Frame;
    use crate::knots::KnotVector;
    use crate::line2::Line2;
    use crate::nurbs::Nurbs;
    use crate::nurbs_surface::NurbsSurface;
    use crate::offset_surface::OffsetSurface;
    use crate::singularity::{C1_JOINT_ORDER, C2_JOINT_ORDER};

    /// How far the curves of these tests wander to both sides of the line they stand for, in the parameter across it.
    const WANDER: f64 = 1e-4;

    /// How near the derivatives at a place come to the limit from its side.
    const LIMIT: f64 = 1e-6;

    /// The sheet (u, v, f(v)) over [0, 2] × [0, 2], f the cubic spline of the control heights `heights` over the knots
    /// `inner` between the ends, so that f‴ is constant between two knots.
    fn sheet(inner: &[f64], heights: &[f64]) -> Surface {
        let line = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 2.0, 2.0], false).expect("knots"));
        let knots: Vec<f64> = [&[0.0; 4], inner, &[2.0; 4]].concat();
        let greville = |k: usize| knots[k + 1..k + 4].iter().sum::<f64>() / 3.0;
        let row = |u: f64| (0..heights.len()).map(move |k| (u, k)).collect::<Vec<_>>();
        let points = [row(0.0), row(2.0)]
            .concat()
            .into_iter()
            .map(|(u, k)| Vec3::new(u, greville(k), heights[k]))
            .collect();
        let across = Arc::new(KnotVector::new(3, knots.clone(), false).expect("knots"));
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(line, across, points, Vec::new()).expect("a sheet"),
        ))
    }

    /// A curve along u at `v`, that wanders [`WANDER`] to both sides of it several times over the range [0, 2].
    fn wandering(v: f64) -> PCurve {
        let knots = KnotVector::new(
            3,
            [vec![0.0; 4], (1..20).map(|k| k as f64 / 10.0).collect(), vec![2.0; 4]].concat(),
            false,
        );
        let points = (0..23)
            .map(|k| Vec2::new(k as f64 / 11.0, v + 2.0 * WANDER * sin(2.0 * k as f64)))
            .collect();
        PCurve::Nurbs2(Arc::new(
            Nurbs::new(Arc::new(knots.expect("knots")), points, Vec::new()).expect("a curve"),
        ))
    }

    /// The least and the largest third derivative of `surface` along v at places along `curve`, asked for as the
    /// surface has them there (`None`) or on a side of the curve.
    fn thirds(surface: &Surface, curve: &PCurve, left: Option<bool>) -> (f64, f64) {
        (1..200)
            .map(|k| {
                let t = k as f64 / 100.0;
                let on = match left {
                    Some(left) => {
                        let on = curve.eval(t);
                        // The curve wanders farther than one tolerance and less far than the sum of two.
                        let tol = 0.75 * WANDER * surface.derivatives(on.x, on.y, 1).at(0, 1).length();
                        surface.beside_curve(curve, t, left, tol, C2_JOINT_ORDER)
                    }
                    None => curve.eval(t),
                };
                surface.derivatives(on.x, on.y, 3).at(0, 3).z
            })
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), d| (lo.min(d), hi.max(d)))
    }

    #[test]
    fn a_curve_that_wanders_across_the_end_of_the_knots_has_the_derivatives_of_the_surface_inside() {
        let surface = sheet(&[], &[0.0, 0.0, 0.0, 8.0]);
        for (v, left) in [(0.0, true), (2.0, false)] {
            let curve = wandering(v);
            let (lo, hi) = thirds(&surface, &curve, None);
            assert!(hi - lo > 1.0, "the third derivative jumps at the end, got {lo} to {hi}");
            let (lo, hi) = thirds(&surface, &curve, Some(left));
            assert!(
                (lo - 6.0).abs() < LIMIT && (hi - 6.0).abs() < LIMIT,
                "inside it is 6, got {lo} to {hi}"
            );
        }
    }

    #[test]
    fn a_curve_along_a_knot_has_on_either_side_the_derivatives_of_that_side() {
        // f‴ is one constant below the knot v = 1 and another above it.
        let surface = sheet(&[1.0], &[0.0, 0.0, 0.0, 1.0, 5.0]);
        let third = |v: f64| surface.derivatives(1.0, v, 3).at(0, 3).z;
        assert!((third(0.5) - third(1.5)).abs() > 1.0);
        let curve = wandering(1.0);
        for (left, inside) in [(true, third(1.5)), (false, third(0.5))] {
            let (lo, hi) = thirds(&surface, &curve, Some(left));
            assert!(
                (lo - inside).abs() < LIMIT && (hi - inside).abs() < LIMIT,
                "{left}: {inside}, got {lo} to {hi}"
            );
        }
    }

    #[test]
    fn a_line_counts_only_for_the_orders_that_jump_across_it() {
        // A simple knot of a cubic: the third derivative jumps, on a surface a distance beside it the second.
        let surface = sheet(&[1.0], &[0.0, 0.0, 0.0, 1.0, 5.0]);
        let beside = Vec2::new(1.0, 1.0 - WANDER);
        let offset = OffsetSurface::on(surface.clone(), 0.1).expect("an offset");
        let offset = Surface::Offset(Arc::new(offset));
        for (surface, jumps) in [(surface, C2_JOINT_ORDER), (offset, C1_JOINT_ORDER)] {
            let speed = surface.derivatives(beside.x, beside.y, 1).at(0, 1).length();
            let towards = |order: usize| surface.side_towards(beside, Vec3::Y, 2.0 * WANDER * speed, order);
            assert_eq!(towards(jumps - 1), beside);
            assert!(towards(jumps).y > 1.0);
        }
    }

    #[test]
    fn a_line_counts_only_ahead_and_within_the_reach() {
        let surface = sheet(&[1.0], &[0.0, 0.0, 0.0, 1.0, 5.0]);
        let below = Vec2::new(1.0, 1.0 - WANDER);
        let towards = |way: Vec3, reach: f64| surface.side_towards(below, way, reach, C2_JOINT_ORDER);
        assert_eq!(towards(-Vec3::Y, 2.0 * WANDER), below, "it lies on the side asked for");
        assert_eq!(
            towards(Vec3::Y, 0.5 * WANDER),
            below,
            "the line lies farther than the reach"
        );
        assert_eq!(towards(Vec3::X, 2.0 * WANDER), below, "the way runs along the line");
        // On the line itself no reach is needed.
        let on = Vec2::new(1.0, 1.0);
        let [up, down] = [Vec3::Y, -Vec3::Y].map(|way| surface.side_towards(on, way, 0.0, C2_JOINT_ORDER));
        assert!(down.y < 1.0 && 1.0 < up.y && up.y - down.y < LIMIT);
    }

    #[test]
    fn a_way_without_a_part_in_the_surface_asks_for_no_side() {
        // On the line and beside it, for a way of no length and for the normal, with a reach and without one.
        let surface = sheet(&[1.0], &[0.0, 0.0, 0.0, 1.0, 5.0]);
        for uv in [Vec2::new(1.0, 1.0), Vec2::new(1.0, 1.0 - WANDER)] {
            let normal = surface.derivatives(uv.x, uv.y, 1).normal().expect("regular");
            for (way, reach) in [Vec3::ZERO, normal, -normal]
                .into_iter()
                .flat_map(|way| [(way, 0.0), (way, 2.0 * WANDER)])
            {
                assert_eq!(surface.side_towards(uv, way, reach, C2_JOINT_ORDER), uv);
            }
        }
    }

    #[test]
    fn an_analytic_surface_has_the_same_derivatives_on_every_side() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let mantle = Surface::Cylinder(Cylinder::new(frame, 2.0));
        let uv = Vec2::new(0.5, 1.0);
        assert_eq!(mantle.side_towards(uv, Vec3::Z, 1.0, C1_JOINT_ORDER), uv);
        let ring = PCurve::Line2(Line2::new(Vec2::new(0.0, 1.0), Vec2::X));
        assert_eq!(mantle.beside_curve(&ring, 0.5, true, 1.0, C1_JOINT_ORDER), uv);
    }

    #[test]
    fn a_curve_across_a_line_stays_where_it_is() {
        let surface = sheet(&[1.0], &[0.0, 0.0, 0.0, 1.0, 5.0]);
        let across = PCurve::Line2(Line2::new(Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)));
        for t in [0.5, 1.0 - 0.5 * WANDER, 1.0, 1.0 + 0.5 * WANDER, 1.5] {
            for left in [true, false] {
                let on = surface.beside_curve(&across, t, left, WANDER, C2_JOINT_ORDER);
                assert_eq!(on, Vec2::new(1.0, t));
            }
        }
    }

    #[test]
    fn the_place_at_a_pole_keeps_the_parameter_that_says_nothing_there() {
        // A fan about the origin: its side v = 0 is one point, and u = 1 a knot across which its third derivative
        // jumps.
        let around =
            Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false).expect("knots"));
        let out = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("knots"));
        let rim = [(4.0, 0.0), (4.0, 1.0), (3.0, 3.0), (1.0, 4.0), (0.0, 4.0)];
        let points = rim
            .iter()
            .flat_map(|&(x, y)| [Vec3::ZERO, Vec3::new(x, y, 0.0)])
            .collect();
        let fan = Surface::Nurbs(Arc::new(
            NurbsSurface::new(around, out, points, Vec::new()).expect("a fan"),
        ));
        assert_eq!(fan.poles().len(), 1);
        // Nearer to the pole than the reach, the whole range of u lies within it.
        let near = Vec2::new(0.2, 0.1 * WANDER);
        let way = fan.derivatives(near.x, near.y, 1).at(1, 0);
        assert_eq!(fan.side_towards(near, way, WANDER, C2_JOINT_ORDER), near);
        // On the pole a direction in space names no change of the parameters.
        let pole = Vec2::new(0.2, 0.0);
        assert_eq!(fan.side_towards(pole, Vec3::X, WANDER, C2_JOINT_ORDER), pole);
        let along = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
        assert_eq!(
            fan.beside_curve(&along, 0.2, true, WANDER, C2_JOINT_ORDER),
            Vec2::new(0.2, 0.0)
        );
    }
}
