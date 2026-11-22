//! The surface a B-spline curve sweeps turning about an axis, as a NURBS surface ([`NurbsSurface::revolution`]).
//!
//! The turn of a point about the z axis of a frame is linear in the point and in (cos u, sin u): with the coordinates
//! (x, y, z) of a control point Q of the curve, R(u) Q = z · Z + (x cos u − y sin u) · X + (x sin u + y cos u) · Y. The
//! surface is the tensor product of the curve along v, exact with its own knots and control points, and the circle of
//! the turn along u: (cos u, sin u) as the cubic spline through its points at equal angles ([`Nurbs::interpolating`]),
//! periodic for a full turn and clamped with the tangents of the circle otherwise. The control point (i, j) is the turn
//! of Q_j by the control point (a_i, b_i) of that spline in place of (cos u, sin u), so the surface at (u, v) is the
//! curve at v turned by u up to the error of the spline of the circle, times the distance of the curve from the axis.
//!
//! The error of a cubic spline through a function with its derivatives at the ends (complete or periodic) is at most
//! 5/384 · h⁴ · max |f⁗| per coordinate for the spacing h of its nodes; for the unit circle |f⁗| ≤ 1 in each
//! coordinate, so the point of the circle misses by at most √2 · 5/384 · h⁴. The spacing is chosen so that this, times
//! the largest distance of a control point from the axis, stays within the accuracy asked: no point of the curve lies
//! farther from the axis than its control points, and the curve at u = 0 is the curve itself (the spline of the circle
//! passes through (1, 0) there). The parameter u is the angle of the turn within that error.
//!
//! A control point on the axis does not move in the turn: a row of the surface of one point, a pole, where an end of
//! the curve lies on the axis.

use std::cmp::Ordering;
use std::f64::consts::{SQRT_2, TAU};
use std::sync::Arc;

use pm_numerics::{Vec2, Vec3, compare_exact, largest_exact, sin_cos, sqrt};

use crate::frame::Frame;
use crate::interpolation::{CubicEnds, INTERPOLATION_DEGREE};
use crate::knots::NurbsError;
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
    /// at u = 0 it is the profile.
    ///
    /// # Parameters
    /// - `profile`: the curve that turns, without weights.
    /// - `frame`: the axis of the turn, its z axis through its origin.
    /// - `angle`: the angle of the turn, in (0, 2π]; 2π is a full turn.
    /// - `accuracy`: the largest distance of the surface from the exact surface of revolution, in mm.
    ///
    /// # Returns
    /// The surface, with a pole where an end control point of the profile lies on the axis exactly.
    ///
    /// # Preconditions
    /// The profile has no weights and does not lie on the axis; 0 < `angle` ≤ 2π; `accuracy` > 0.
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
    /// use pm_numerics::Vec3;
    ///
    /// // A spline from the axis out to radius 3 and back up, turned once about z: a dome with a pole at the origin.
    /// let points = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 1.0), Vec3::new(3.0, 0.0, 4.0)];
    /// let natural = CubicEnds::Open([None, None]);
    /// let profile = NurbsCurve::interpolating(&[0.0, 0.4, 1.0], &points, natural).expect("regular");
    /// let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let dome = NurbsSurface::revolution(&profile, &axis, TAU, 1e-6).expect("regular");
    /// // A quarter turn carries the fit point at radius 2 to the y axis.
    /// assert!(dome.eval(TAU / 4.0, 0.4).dist(Vec3::new(0.0, 2.0, 1.0)) < 1e-6);
    /// ```
    pub fn revolution(
        profile: &NurbsCurve,
        frame: &Frame,
        angle: f64,
        accuracy: f64,
    ) -> Result<NurbsSurface, NurbsError> {
        assert!(!profile.is_rational(), "the profile of a revolution has no weights");
        assert!(
            compare_exact(angle, 0.0, "an angle as given, checked against its range") == Ordering::Greater
                && compare_exact(angle, TAU, "an angle as given, checked against its range") != Ordering::Greater,
            "a turn by an angle in (0, 2π], got {angle}"
        );
        assert!(
            compare_exact(accuracy, 0.0, "an accuracy as given, checked as the precondition") == Ordering::Greater,
            "an accuracy is positive, got {accuracy}"
        );
        let local: Vec<Vec3> = profile.points().iter().map(|&q| frame.local(q)).collect();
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
            for q in &local {
                let turned = Vec3::new(q.x * c.x - q.y * c.y, q.x * c.y + q.y * c.x, q.z);
                points.push(frame.to_world().apply_point(turned));
            }
        }
        NurbsSurface::new(
            Arc::clone(circle.knots()),
            Arc::clone(profile.knots()),
            points,
            Vec::new(),
        )
    }
}

/// The unit circle from the angle 0 to `angle` as the cubic spline through its points at equal angles, periodic if
/// `full`, otherwise clamped with the tangents of the circle at the ends: its error at most `relative` (see the module).
///
/// # Errors
/// That of the interpolation, which equal angles never give.
fn circle_of_turn(angle: f64, full: bool, relative: f64) -> Result<Nurbs<Vec2>, NurbsError> {
    let spacing = sqrt(sqrt(relative / (SQRT_2 * CUBIC_SPLINE_ERROR)));
    let fewest = if full { FULL_TURN_INTERVALS } else { 1 };
    // A count of intervals as a float rounded up, far below any limit of a count.
    let intervals = ((angle / spacing).ceil() as usize).max(fewest);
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

    use super::*;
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
    fn the_surface_is_the_turned_curve_within_its_accuracy() {
        let curve = profile(Vec3::new(10.0, 0.0, 0.0), Vec3::new(40.0, 0.0, 60.0));
        for (angle, accuracy) in [(TAU, 1e-6), (FRAC_PI_2, 1e-6), (2.5, 1e-4)] {
            let surface = NurbsSurface::revolution(&curve, &axis(), angle, accuracy).expect("regular");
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
        let surface = NurbsSurface::revolution(&curve, &axis(), TAU, 1e-6).expect("regular");
        assert!(surface.u_knots().is_periodic());
        assert!(!surface.v_knots().is_periodic());
        // Every point of the row at v = 0 is the end of the curve on the axis.
        for i in 0..8 {
            let u = PI * f64::from(i) / 4.0;
            assert!(surface.eval(u, 0.0).dist(Vec3::new(0.0, 0.0, -5.0)) < 1e-12);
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
            NurbsSurface::revolution(&curve, &axis(), TAU, 1e-6),
            Err(NurbsError::Singular(_))
        ));
    }
}
