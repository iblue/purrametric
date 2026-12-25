//! The surface a B-spline curve sweeps turning about an axis, as a NURBS surface ([`NurbsSurface::revolution`]).
//!
//! The turn of a point about the z axis of a frame is linear in the point and in (cos u, sin u): with the coordinates
//! (x, y, z) of a control point Q of the curve, R(u) Q = z · Z + (x cos u − y sin u) · X + (x sin u + y cos u) · Y. The
//! surface is the tensor product of the curve along v, exact with its own knots and control points, and the circle of
//! the turn along u: (cos u, sin u) as the cubic spline through its points at equal angles ([`Nurbs::interpolating`]),
//! periodic for a full turn and clamped with the tangents of the circle otherwise. The control point (i, j) is the turn
//! of Q_j by the control point (a_i, b_i) of that spline in place of (cos u, sin u), so the surface at (u, v) is the
//! curve at v turned by u up to the error of the spline of the circle, times the distance of the curve from the axis.
//! A rational curve is the quotient of two such sums over its weights w_j. As the turn is linear and the basis along u
//! sums to 1, the surface with the weight w_j at every (i, j) is the turn of the quotient.
//!
//! The error of a cubic spline through a function with its derivatives at the ends (complete or periodic) is at most
//! 5/384 · h⁴ · max |f⁗| per coordinate for the spacing h of its nodes; for the unit circle |f⁗| ≤ 1 in each
//! coordinate, so the point of the circle misses by at most √2 · 5/384 · h⁴. The spacing is chosen so that this, times
//! the largest distance of a control point from the axis, stays within the accuracy asked: no point of the curve lies
//! farther from the axis than its control points, and the curve at u = 0 is the curve itself (the spline of the circle
//! passes through (1, 0) there). The parameter u is the angle of the turn within that error.
//!
//! A control point on the axis does not move in the turn: a row of the surface of one point, a pole, where an end of
//! the curve lies on the axis. Where the curve leaves the axis along it, the next control point lies on the axis too.
//! Both are put on it exactly ([`put_on_axis`]): a row beside the pole of no more than the tolerance across would turn
//! the surface over there.

use std::cmp::Ordering;
use std::f64::consts::{SQRT_2, TAU};
use std::sync::Arc;

use pm_numerics::{FIT_ACCURACY, Range, Vec2, Vec3, compare_exact, largest_exact, part_bounds, sin_cos, sqrt};

use crate::ellipse::Ellipse;
use crate::eval::CurveEval;

use crate::frame::Frame;
use crate::interpolation::{CubicEnds, INTERPOLATION_DEGREE};
use crate::knots::{KnotVector, NurbsError};
use crate::nurbs::{Nurbs, NurbsCurve};
use crate::nurbs_surface::NurbsSurface;

/// The constant of the bound of the error of a cubic spline through a function with its derivatives at the ends:
/// 5/384 · h⁴ · max |f⁗| per coordinate for the spacing h of the nodes (Hall and Meyer), from the mathematics of the
/// spline.
pub const CUBIC_SPLINE_ERROR: f64 = 5.0 / 384.0;

/// The fewest knot intervals of the circle of a full turn: a periodic cubic has a control point per interval and needs
/// degree + 1 of them.
const FULL_TURN_INTERVALS: usize = INTERPOLATION_DEGREE + 1;

impl NurbsSurface {
    /// The surface `profile` sweeps turning about the z axis of `frame` by `angle`, counterclockwise looking against z:
    /// u the angle of the turn from 0 at the profile, v the parameter of the profile; periodic in u for a full turn.
    /// See the module for the construction; the surface lies within `accuracy` of the exact surface of revolution, and
    /// at u = 0 it is the profile, up to `tol` at an end on the axis.
    ///
    /// # Parameters
    /// - `profile`: the curve that turns, rational or not.
    /// - `frame`: the axis of the turn, its z axis through its origin.
    /// - `angle`: the angle of the turn, in (0, 2π]; 2π is a full turn.
    /// - `accuracy`: the largest distance of the surface from the exact surface of revolution, in mm.
    /// - `tol`: the distance from the axis within which an end of the profile lies on it, in mm.
    ///
    /// # Returns
    /// The surface, with a pole where an end of the profile lies on the axis.
    ///
    /// # Preconditions
    /// The profile does not lie on the axis within `tol`; 0 < `angle` ≤ 2π; `accuracy` > 0; `tol` > 0.
    ///
    /// # Errors
    /// [`NurbsError::Singular`] where the surface cannot be proven regular, e.g. where the profile meets the axis
    /// between its ends or runs along a circle of the turn.
    ///
    /// # Cost
    /// The spline of the circle with n = ⌈angle / h⌉ intervals, h = (accuracy / (√2 · 5/384 · r))^¼ for the largest
    /// distance r of a control point from the axis (a full turn at r = 100 mm and 10⁻⁶ mm: about 210), and n times as
    /// many control points as the profile has, checked for regularity per pair of knot intervals.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_geometry::{CubicEnds, Frame, NurbsCurve, NurbsSurface, SurfaceEval};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    ///
    /// // A spline from the axis out to radius 3 and back up, turned once about z: a dome with a pole at the origin.
    /// let points = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 1.0), Vec3::new(3.0, 0.0, 4.0)];
    /// let natural = CubicEnds::Open([None, None]);
    /// let profile = NurbsCurve::interpolating(&[0.0, 0.4, 1.0], &points, natural).expect("regular");
    /// let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let dome = NurbsSurface::revolution(&profile, &axis, TAU, 1e-6, LINEAR_RESOLUTION).expect("regular");
    /// // A quarter turn carries the fit point at radius 2 to the y axis.
    /// assert!(dome.eval(TAU / 4.0, 0.4).dist(Vec3::new(0.0, 2.0, 1.0)) < 1e-6);
    /// ```
    pub fn revolution(
        profile: &NurbsCurve,
        frame: &Frame,
        angle: f64,
        accuracy: f64,
        tol: f64,
    ) -> Result<NurbsSurface, NurbsError> {
        assert!(
            compare_exact(angle, 0.0, "an angle as given, checked against its range") == Ordering::Greater
                && compare_exact(angle, TAU, "an angle as given, checked against its range") != Ordering::Greater,
            "a turn by an angle in (0, 2π], got {angle}"
        );
        assert!(
            compare_exact(accuracy, 0.0, "an accuracy as given, checked as the precondition") == Ordering::Greater,
            "an accuracy is positive, got {accuracy}"
        );
        assert!(
            compare_exact(tol, 0.0, "a tolerance as given, checked as the precondition") == Ordering::Greater,
            "a tolerance is positive, got {tol}"
        );
        let mut local: Vec<Vec3> = profile.points().iter().map(|&q| frame.local(q)).collect();
        if !profile.knots().is_periodic() {
            put_on_axis(&mut local, tol);
        }
        Self::turn_local(profile.knots(), &local, profile.weights(), frame, angle, accuracy)
    }

    /// Tensor the meridian in local coordinates with the unit circle of the turn, with the weights of the meridian
    /// (empty: not rational) at every place around it. At least one control point lies off the axis.
    fn turn_local(
        knots: &Arc<KnotVector>,
        local: &[Vec3],
        weights: &[f64],
        frame: &Frame,
        angle: f64,
        accuracy: f64,
    ) -> Result<NurbsSurface, NurbsError> {
        let reach = largest_exact(
            local.iter().map(|q| sqrt(q.x * q.x + q.y * q.y)),
            0.0,
            "distances of control points from the axis, the largest of which bounds the error",
        );
        assert!(
            compare_exact(reach, 0.0, "distances from the axis as computed: zero only on the axis")
                == Ordering::Greater,
            "the profile of a revolution does not lie on its axis"
        );
        let full = compare_exact(angle, TAU, "a full turn is given as 2π exactly") == Ordering::Equal;
        let circle = circle_of_turn(angle, full, accuracy / reach)?;
        let rows = circle.points().len();
        let mut points = Vec::with_capacity(rows * local.len());
        for c in circle.points() {
            for q in local {
                let turned = Vec3::new(q.x * c.x - q.y * c.y, q.x * c.y + q.y * c.x, q.z);
                points.push(frame.to_world().apply_point(turned));
            }
        }
        let weights = weights.repeat(rows);
        NurbsSurface::new(Arc::clone(circle.knots()), Arc::clone(knots), points, weights)
    }
}

impl Ellipse {
    /// Turn an elliptical arc ending on the z axis of `frame` by `angle`. The Surface parameters
    /// are the angle of the turn and the original angle on the ellipse. The two cubic interpolants
    /// share [`FIT_ACCURACY`] equally. Endpoint controls within `tol` of the axis move by at most
    /// `tol` to close the pole, including the tangent control for axial contact.
    ///
    /// # Preconditions
    /// The arc has finite increasing parameters and lies in a meridian half plane.
    /// The turn is in (0, 2π] and `tol` is positive.
    ///
    /// # Errors
    /// Returns none for more than a period, without an end on the axis, if the arc collapses onto it or if the
    /// meridian or its Surface cannot be proven regular.
    ///
    /// # Cost
    /// Linear in the number of meridian intervals for the interpolation, then one control net
    /// and regularity test as in [`NurbsSurface::revolution`].
    pub fn revolution_at_axis(&self, arc: Range, frame: &Frame, angle: f64, tol: f64) -> Option<NurbsSurface> {
        let (start, end) = arc.ends();
        assert!(
            start.is_finite()
                && end.is_finite()
                && compare_exact(start, end, "ordered input angles of an arc") == Ordering::Less,
            "a finite elliptical arc with increasing parameters"
        );
        assert!(
            compare_exact(angle, 0.0, "angle of the turn as given") == Ordering::Greater
                && compare_exact(angle, TAU, "angle of the turn as given") != Ordering::Greater,
            "a positive turn up to one period"
        );
        assert!(
            compare_exact(tol, 0.0, "the given endpoint tolerance") == Ordering::Greater,
            "a positive endpoint tolerance"
        );
        let poles = [start, end].map(|t| is_on_axis(frame.local(self.eval(t)), tol));
        if !poles.contains(&true)
            || matches!(
                pm_numerics::compare_parameters(end - start, TAU),
                pm_numerics::Comparison::Greater
            )
        {
            return None;
        }
        let accuracy = FIT_ACCURACY / 2.0;
        let intervals = angle_intervals(end - start, false, accuracy / self.major());
        let nodes: Vec<_> = part_bounds(start, end, intervals).collect();
        let points: Vec<_> = nodes.iter().map(|&t| frame.local(self.eval(t))).collect();
        let ends = [start, end].map(|t| Some(frame.local_vector(self.derivative(t))));
        let profile = NurbsCurve::interpolating(&nodes, &points, CubicEnds::Open(ends)).ok()?;
        let mut local = profile.points().to_vec();
        if local.iter().all(|&q| is_on_axis(q, tol)) {
            return None;
        }
        put_on_axis(&mut local, tol);
        NurbsSurface::turn_local(profile.knots(), &local, profile.weights(), frame, angle, accuracy).ok()
    }
}

/// Whether a point, in the coordinates of a frame about its z axis, lies within `tol` of the axis.
fn is_on_axis(q: Vec3, tol: f64) -> bool {
    q.xy().coincides(Vec2::ZERO, tol)
}

/// Puts an end of an open meridian that lies within `tol` of the axis on it, and with it the control point beside it
/// where that does as well: the meridian leaves the axis along it. `points` are its control points in the coordinates
/// of a frame about its z axis, two or more.
fn put_on_axis(points: &mut [Vec3], tol: f64) {
    let last = points.len() - 1;
    for (tip, next) in [(0, 1), (last, last - 1)] {
        for k in [tip, next] {
            if !is_on_axis(points[k], tol) {
                break;
            }
            points[k] = Vec3::Z * points[k].z;
        }
    }
}

/// Equal angles with the spacing from the cubic interpolation bound. The two coordinates in
/// the plane of the conic have fourth derivatives bounded by its largest semi-axis, already
/// divided out of `relative`.
fn angle_intervals(angle: f64, full: bool, relative: f64) -> usize {
    let spacing = sqrt(sqrt(relative / (SQRT_2 * CUBIC_SPLINE_ERROR)));
    let fewest = if full { FULL_TURN_INTERVALS } else { 1 };
    ((angle / spacing).ceil() as usize).max(fewest)
}

/// The unit circle from the angle 0 to `angle` as the cubic spline through its points at equal angles, periodic if
/// `full`, otherwise clamped with the tangents of the circle at the ends: its error at most `relative` (see the module).
///
/// # Errors
/// That of the interpolation, which equal angles never give.
fn circle_of_turn(angle: f64, full: bool, relative: f64) -> Result<Nurbs<Vec2>, NurbsError> {
    let intervals = angle_intervals(angle, full, relative);
    let nodes: Vec<f64> = (0..=intervals).map(|k| angle * k as f64 / intervals as f64).collect();
    let unit = |t: f64| {
        let (s, c) = sin_cos(t);
        Vec2::new(c, s)
    };
    let tangent = |t: f64| {
        let (s, c) = sin_cos(t);
        Vec2::new(-s, c)
    };
    let (values, ends): (Vec<Vec2>, CubicEnds<Vec2>) = if full {
        (nodes[..intervals].iter().map(|&t| unit(t)).collect(), CubicEnds::Closed)
    } else {
        (
            nodes.iter().map(|&t| unit(t)).collect(),
            CubicEnds::Open([Some(tangent(0.0)), Some(tangent(angle))]),
        )
    };
    Nurbs::interpolating(&nodes, &values, ends)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use pm_numerics::LINEAR_RESOLUTION;

    use super::*;
    use crate::ConicArc;
    use crate::eval::SurfaceEval;
    use crate::interpolation::centripetal_nodes;

    /// The exact turn of `p` about the z axis of the frame at the origin by `u`.
    fn turned(p: Vec3, u: f64) -> Vec3 {
        let (s, c) = sin_cos(u);
        Vec3::new(c * p.x - s * p.y, s * p.x + c * p.y, p.z)
    }

    /// A spline in the plane y = 0 from `start` over two points to `end`, x the distance from the z axis.
    fn profile(start: Vec3, end: Vec3) -> NurbsCurve {
        let points = [start, Vec3::new(30.0, 0.0, 10.0), Vec3::new(60.0, 0.0, 35.0), end];
        NurbsCurve::interpolating(&centripetal_nodes(&points), &points, CubicEnds::Open([None, None])).expect("regular")
    }

    fn axis() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")
    }

    #[test]
    fn a_tangent_ellipse_turns_from_either_end_with_its_own_parameter() {
        let frame = Frame::new(Vec3::X, Vec3::Y, Vec3::Z).expect("a meridian");
        let ellipse = Ellipse::new(frame, 2.0, 1.0);
        let tol = LINEAR_RESOLUTION;
        for (start, end) in [(-PI, -FRAC_PI_2), (-FRAC_PI_2, 0.0)] {
            let surface = ellipse
                .revolution_at_axis(Range::new(start, end), &axis(), TAU, tol)
                .expect("an arc tangent to the rotation axis");
            assert_eq!(surface.poles().len(), 1);
            for u in part_bounds(0.0, TAU, 9) {
                for v in part_bounds(start, end, 17) {
                    assert!(surface.eval(u, v).coincides(turned(ellipse.eval(v), u), FIT_ACCURACY));
                }
            }
        }
        assert!(
            ellipse
                .revolution_at_axis(Range::new(-FRAC_PI_2, TAU), &axis(), PI, tol)
                .is_none()
        );
        assert!(
            ellipse
                .revolution_at_axis(Range::new(0.0, FRAC_PI_2), &axis(), PI, tol)
                .is_none()
        );
    }

    #[test]
    fn the_surface_is_the_turned_curve_within_its_accuracy() {
        let curve = profile(Vec3::new(10.0, 0.0, 0.0), Vec3::new(40.0, 0.0, 60.0));
        for (angle, accuracy) in [(TAU, 1e-6), (FRAC_PI_2, 1e-6), (2.5, 1e-4)] {
            let surface =
                NurbsSurface::revolution(&curve, &axis(), angle, accuracy, LINEAR_RESOLUTION).expect("regular");
            let mut worst: f64 = 0.0;
            for i in 0..=37 {
                for j in 0..=23 {
                    let (u, v) = (angle * f64::from(i) / 37.0, f64::from(j) / 23.0);
                    worst = worst.max(surface.eval(u, v).dist(turned(curve.eval(v), u)));
                }
            }
            assert!(worst <= accuracy, "{worst} beyond {accuracy} at {angle}");
            // At u = 0 the surface is the curve itself.
            for j in 0..=10 {
                let v = f64::from(j) / 10.0;
                assert!(surface.eval(0.0, v).dist(curve.eval(v)) < 1e-12);
            }
        }
    }

    #[test]
    fn a_full_turn_is_periodic_and_an_end_on_the_axis_is_a_pole() {
        let curve = profile(Vec3::new(0.0, 0.0, -5.0), Vec3::new(40.0, 0.0, 60.0));
        let surface = NurbsSurface::revolution(&curve, &axis(), TAU, 1e-6, LINEAR_RESOLUTION).expect("regular");
        assert!(surface.u_knots().is_periodic());
        assert!(!surface.v_knots().is_periodic());
        // Every point of the row at v = 0 is the end of the curve on the axis.
        for i in 0..8 {
            let u = PI * f64::from(i) / 4.0;
            assert!(surface.eval(u, 0.0).dist(Vec3::new(0.0, 0.0, -5.0)) < 1e-12);
        }
    }

    #[test]
    fn a_rational_curve_turns_as_exactly_and_has_its_poles() {
        // Off the axis, from the axis on across it and along it, each flatter and fuller than a parabola.
        let (low, high) = (Vec3::new(0.0, 0.0, -5.0), Vec3::new(40.0, 0.0, 60.0));
        let off = [Vec3::new(12.0, 0.0, -5.0), Vec3::new(45.0, 0.0, 0.0), high];
        let across = [low, Vec3::new(30.0, 0.0, -5.0), high];
        let along = [low, Vec3::new(LINEAR_RESOLUTION / 2.0, 0.0, 30.0), high];
        for rho in [0.2, 0.5, 0.9] {
            for ([start, apex, end], poles) in [(off, 0), (across, 1), (along, 1)] {
                let curve = NurbsCurve::conic(start, apex, end, ConicArc::weight_of(rho)).expect("regular");
                for angle in [TAU, 2.5] {
                    let surface = NurbsSurface::revolution(&curve, &axis(), angle, FIT_ACCURACY, LINEAR_RESOLUTION)
                        .expect("regular");
                    assert_eq!(surface.poles().len(), poles, "{rho}");
                    for u in part_bounds(0.0, angle, 23) {
                        for v in part_bounds(0.0, 1.0, 19) {
                            let miss = surface.eval(u, v).dist(turned(curve.eval(v), u));
                            assert!(
                                miss <= FIT_ACCURACY + LINEAR_RESOLUTION,
                                "{rho}, {angle}: {miss} at ({u}, {v})"
                            );
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn a_curve_that_meets_the_axis_between_its_ends_gives_no_surface() {
        let points = [
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 10.0),
            Vec3::new(10.0, 0.0, 20.0),
        ];
        let curve =
            NurbsCurve::interpolating(&[0.0, 0.5, 1.0], &points, CubicEnds::Open([None, None])).expect("a curve");
        assert!(matches!(
            NurbsSurface::revolution(&curve, &axis(), TAU, 1e-6, LINEAR_RESOLUTION),
            Err(NurbsError::Singular(_))
        ));
    }
}
