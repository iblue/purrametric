//! Sampling a curve into a polyline: the parameters of points so dense that every chord deviates from the curve by at
//! most a given distance, and optionally the tangents of neighbouring points by at most a given angle.
//!
//! One algorithm for curves in space, in the parameter plane and in the parameter plane mapped onto a surface:
//! tessellations sample the edges of faces, sketches the polylines of their entities, the display the boundaries of
//! regions, the trace the curves of lanes.

use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_numerics::{Vec3, atan2, same_parameter};

/// Where inside a piece of the curve its deviation from the chord is measured, as fractions of the piece: the middle
/// and the quarters. The middle alone misses a piece that crosses its chord there (an S), the quarters catch it; more
/// places cost evaluations for deviations that the spans of the curve already exclude (a span has at most one
/// extremum of each kind).
const PROBES: [f64; 3] = [0.25, 0.5, 0.75];

/// What sampling needs of a curve: points, first derivatives and spans, in space.
trait Sampled {
    fn point(&self, t: f64) -> Vec3;
    fn derivative(&self, t: f64) -> Vec3;
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64>;
}

impl Sampled for Curve {
    fn point(&self, t: f64) -> Vec3 {
        self.eval(t)
    }

    fn derivative(&self, t: f64) -> Vec3 {
        self.derivatives(t, 1).at(1)
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        CurveEval::spans(self, t0, t1)
    }
}

/// A curve in the parameter plane, measured in that plane (lifted to z = 0).
impl Sampled for PCurve {
    fn point(&self, t: f64) -> Vec3 {
        let p = self.eval(t);
        Vec3::new(p.x, p.y, 0.0)
    }

    fn derivative(&self, t: f64) -> Vec3 {
        let d = self.derivatives(t, 1).at(1);
        Vec3::new(d.x, d.y, 0.0)
    }

    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        PCurveEval::spans(self, t0, t1)
    }
}

/// A curve in the parameter plane mapped onto its surface, measured in space: surface(pcurve(t)).
struct OnSurface<'a> {
    surface: &'a Surface,
    pcurve: &'a PCurve,
}

impl Sampled for OnSurface<'_> {
    fn point(&self, t: f64) -> Vec3 {
        let uv = self.pcurve.eval(t);
        self.surface.eval(uv.x, uv.y)
    }

    /// By the chain rule: S_u · u′ + S_v · v′.
    fn derivative(&self, t: f64) -> Vec3 {
        let uv = self.pcurve.eval(t);
        let d = self.pcurve.derivatives(t, 1).at(1);
        let s = self.surface.derivatives(uv.x, uv.y, 1);
        s.at(1, 0) * d.x + s.at(0, 1) * d.y
    }

    /// The spans of the curve in the plane. The surface bends within them too; the probes of every piece measure that
    /// bending, so the spans only need to split the curve where it has extrema.
    fn spans(&self, t0: f64, t1: f64) -> Vec<f64> {
        PCurveEval::spans(self.pcurve, t0, t1)
    }
}

/// The distance of `p` from the segment from `a` to `b`.
fn distance_to_segment(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let d = b - a;
    let len2 = d.dot(d);
    if len2 == 0.0 {
        return p.dist(a);
    }
    let s = ((p - a).dot(d) / len2).clamp(0.0, 1.0);
    p.dist(a + d * s)
}

/// The angle between two directions, in [0, π]; 0 if one of them vanishes.
fn angle_between(a: Vec3, b: Vec3) -> f64 {
    atan2(a.cross(b).length(), a.dot(b))
}

/// True if the piece over [x, y] needs no further point: every probe lies within `chord` of the chord, and the
/// tangents at the ends lie within `angle`.
fn is_fine<C: Sampled>(c: &C, x: f64, y: f64, chord: f64, angle: Option<f64>) -> bool {
    let (px, py) = (c.point(x), c.point(y));
    if PROBES
        .iter()
        .any(|&s| distance_to_segment(c.point(x + (y - x) * s), px, py) > chord)
    {
        return false;
    }
    angle.is_none_or(|limit| angle_between(c.derivative(x), c.derivative(y)) <= limit)
}

/// See [`crate::GeometricAlgorithmsCurve::sample`]. Each span of the curve is halved until every piece is fine or
/// can no longer be halved within the parameter resolution; the pieces are visited from left to right, so the
/// parameters come out ascending without sorting.
///
/// # Cost
/// O(points · (probes + 2)) evaluations; one allocation for the result and one for the stack of pieces, whose depth
/// is the number of halvings.
fn sample<C: Sampled>(c: &C, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64> {
    assert!(
        t0 <= t1 && t0.is_finite() && t1.is_finite(),
        "a curve is sampled over a finite range t0 <= t1, got [{t0}, {t1}]"
    );
    assert!(chord > 0.0, "the deviation of a chord is positive, got {chord}");
    assert!(
        angle.is_none_or(|a| a > 0.0),
        "the angle between tangents is positive, got {angle:?}"
    );
    let spans = c.spans(t0, t1);
    let mut out = vec![t0];
    let mut stack: Vec<(f64, f64)> = Vec::new();
    for w in spans.windows(2) {
        stack.push((w[0], w[1]));
        while let Some((x, y)) = stack.pop() {
            let m = x + (y - x) * 0.5;
            if same_parameter(x, m) || same_parameter(m, y) || is_fine(c, x, y, chord, angle) {
                out.push(y);
            } else {
                stack.push((m, y));
                stack.push((x, m));
            }
        }
    }
    out
}

/// See [`crate::GeometricAlgorithmsCurve::sample`].
pub(crate) fn sample_curve(c: &Curve, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64> {
    sample(c, t0, t1, chord, angle)
}

/// See [`crate::GeometricAlgorithmsPCurve::sample`].
pub(crate) fn sample_pcurve(c: &PCurve, t0: f64, t1: f64, chord: f64, angle: Option<f64>) -> Vec<f64> {
    sample(c, t0, t1, chord, angle)
}

/// See [`crate::GeometricAlgorithmsPCurve::sample_on`].
pub(crate) fn sample_on_surface(
    c: &PCurve,
    surface: &Surface,
    t0: f64,
    t1: f64,
    chord: f64,
    angle: Option<f64>,
) -> Vec<f64> {
    sample(&OnSurface { surface, pcurve: c }, t0, t1, chord, angle)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, Circle2, Ellipse, Frame, Frame2, Line};
    use pm_numerics::Vec2;

    use super::*;

    fn frame() -> Frame {
        Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.3, -0.2, 1.0), Vec3::X).expect("not parallel")
    }

    /// The largest deviation of the polyline from the curve, measured densely between the points.
    fn worst(c: &Curve, ts: &[f64]) -> f64 {
        let mut d: f64 = 0.0;
        for w in ts.windows(2) {
            for k in 1..16 {
                let t = w[0] + (w[1] - w[0]) * k as f64 / 16.0;
                d = d.max(distance_to_segment(c.eval(t), c.eval(w[0]), c.eval(w[1])));
            }
        }
        d
    }

    #[test]
    fn a_line_is_one_segment() {
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert_eq!(sample_curve(&line, 0.0, 5.0, 1e-3, Some(0.1)), vec![0.0, 5.0]);
        assert_eq!(sample_curve(&line, 2.0, 2.0, 1e-3, None), vec![2.0]);
    }

    #[test]
    fn a_circle_meets_the_chord_and_the_angle() {
        let r = 10.0;
        let circle = Curve::Circle(Circle::new(frame(), r));
        let chord = 1e-3;
        let ts = sample_curve(&circle, 0.0, TAU, chord, None);
        assert!(worst(&circle, &ts) <= chord);
        assert!(ts.windows(2).all(|w| w[0] < w[1]));
        // The exact number for a circle: the largest step whose sagitta r (1 − cos(h / 2)) stays within the chord,
        // halved from quarters. Not more than twice the minimum.
        let step = 2.0 * pm_numerics::acos(1.0 - chord / r);
        assert!((ts.len() as f64) < 2.0 * TAU / step + 2.0);
        let coarse = sample_curve(&circle, 0.0, TAU, 1.0, Some(0.1));
        assert!(coarse.windows(2).all(|w| w[1] - w[0] <= 0.1 + 1e-12));
    }

    #[test]
    fn an_ellipse_and_a_curve_in_the_plane() {
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 5.0, 1.0));
        let ts = sample_curve(&ellipse, 0.5, 4.0, 1e-4, None);
        assert_eq!(ts[0], 0.5);
        assert_eq!(*ts.last().expect("an end"), 4.0);
        assert!(worst(&ellipse, &ts) <= 1e-4);
        let p = PCurve::Circle2(Circle2::new(
            Frame2::new(Vec2::new(1.0, 1.0), Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)),
            2.0,
        ));
        let ts = sample_pcurve(&p, 0.0, TAU, 1e-3, None);
        for w in ts.windows(2) {
            let mid = p.eval((w[0] + w[1]) / 2.0);
            let chord = (p.eval(w[0]) + p.eval(w[1])) * 0.5;
            assert!((mid - chord).length() <= 1e-3);
        }
    }

    #[test]
    fn a_curve_on_a_plane_samples_as_in_the_parameter_plane() {
        // The map of a plane is an isometry, so measuring in space gives the same points as measuring in the plane.
        let plane = Surface::Plane(pm_geometry::Plane::new(frame()));
        let p = PCurve::Ellipse2(pm_geometry::Ellipse2::new(
            Frame2::new(Vec2::new(1.0, -2.0), Vec2::new(0.6, 0.8), Vec2::new(-0.8, 0.6)),
            4.0,
            1.0,
        ));
        let in_space = sample_on_surface(&p, &plane, 0.0, TAU, 1e-3, Some(0.2));
        let in_plane = sample_pcurve(&p, 0.0, TAU, 1e-3, Some(0.2));
        assert_eq!(in_space, in_plane);
    }

    #[test]
    fn a_line_around_a_cylinder_meets_the_chord_in_space() {
        let r = 10.0;
        let cylinder = Surface::Cylinder(pm_geometry::Cylinder::new(frame(), r));
        let around = PCurve::Line2(pm_geometry::Line2::new(Vec2::new(0.0, 2.0), Vec2::new(1.0, 0.0)));
        let chord = 1e-3;
        let ts = sample_on_surface(&around, &cylinder, 0.0, TAU, chord, None);
        // The same circle in space as a curve: the same parameter, so the same bound must hold for its polyline.
        let circle = Curve::Circle(Circle::new(
            Frame::new(frame().global(Vec3::new(0.0, 0.0, 2.0)), frame().z(), frame().x()).expect("not parallel"),
            r,
        ));
        assert!(ts.iter().all(|&t| {
            let uv = around.eval(t);
            cylinder.eval(uv.x, uv.y).dist(circle.eval(t)) < 1e-12
        }));
        assert!(worst(&circle, &ts) <= chord);
        assert!(ts.len() > 2);
    }

    #[test]
    #[should_panic(expected = "deviation of a chord is positive")]
    fn a_zero_chord_is_a_bug() {
        let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        sample_curve(&line, 0.0, 1.0, 0.0, None);
    }
}
