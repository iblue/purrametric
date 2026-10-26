//! The values of trace events that are curves: a curve over a range, and a curve of the parameter plane on its surface.
//! A debugger draws them the same way, e.g. a curve held in a variable.
//!
//! Deviation: they live here, not in the geometry. Drawing a curve samples it with the one sampling algorithm of the
//! kernel, which lies in this layer; the geometry cannot reach it, and a second sampling there would be a second
//! implementation of the same algorithm.

use pm_geometry::{Curve, CurveEval, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_trace::{TraceCanvas, TraceValue};

use crate::{GeometricAlgorithmsCurve, GeometricAlgorithmsPCurve};

/// Asserts a finite range t0 ≤ t1, the precondition of drawing a curve.
fn assert_range(t0: f64, t1: f64) {
    assert!(
        t0 <= t1 && t0.is_finite() && t1.is_finite(),
        "a curve is drawn over a finite range t0 <= t1, got [{t0}, {t1}]"
    );
}

/// A curve over [t0, t1], drawn as a polyline through points of the curve, on request also with those points.
///
/// Invariant: t0 ≤ t1, both finite. Established by [`TracedCurve::new`].
///
/// # Cost
/// The curve (cheap to clone, see [`Curve`]), two numbers and a flag.
#[derive(Clone, Debug)]
pub struct TracedCurve {
    curve: Curve,
    t0: f64,
    t1: f64,
    points: bool,
}

impl TracedCurve {
    /// The value for `curve` over [t0, t1].
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    pub fn new(curve: Curve, t0: f64, t1: f64) -> TracedCurve {
        assert_range(t0, t1);
        TracedCurve {
            curve,
            t0,
            t1,
            points: false,
        }
    }

    /// The same value, also drawing the points of the polyline, e.g. so that an inspector shows how an edge is
    /// sampled.
    pub fn with_points(self) -> TracedCurve {
        TracedCurve { points: true, ..self }
    }
}

impl TraceValue for TracedCurve {
    fn describe(&self) -> String {
        format!("{} over [{}, {}]", self.curve, self.t0, self.t1)
    }

    /// The polyline of [`GeometricAlgorithmsCurve::sample`] with the chord and the angle of the canvas, and its points
    /// if asked for.
    fn render(&self, canvas: &mut TraceCanvas) {
        let ts = self
            .curve
            .sample(self.t0, self.t1, canvas.chord(), Some(canvas.angle()));
        let xyz: Vec<f64> = ts
            .iter()
            .flat_map(|&t| {
                let p = self.curve.eval(t);
                [p.x, p.y, p.z]
            })
            .collect();
        canvas.polyline(&xyz);
        if self.points {
            canvas.points(&xyz);
        }
    }
}

/// A curve of the parameter plane over [t0, t1] on its surface, e.g. the curve of a lane, drawn as a polyline through
/// points of surface(pcurve(t)).
///
/// Invariant: t0 ≤ t1, both finite. Established by [`TracedPCurve::new`].
///
/// # Cost
/// The surface and the curve (both cheap to clone) and two numbers.
#[derive(Clone, Debug)]
pub struct TracedPCurve {
    surface: Surface,
    pcurve: PCurve,
    t0: f64,
    t1: f64,
}

impl TracedPCurve {
    /// The value for `pcurve` over [t0, t1] on `surface`.
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite; the curve lies in the domain of the surface over the range.
    pub fn new(surface: Surface, pcurve: PCurve, t0: f64, t1: f64) -> TracedPCurve {
        assert_range(t0, t1);
        TracedPCurve {
            surface,
            pcurve,
            t0,
            t1,
        }
    }
}

impl TraceValue for TracedPCurve {
    fn describe(&self) -> String {
        format!("{} on {} over [{}, {}]", self.pcurve, self.surface, self.t0, self.t1)
    }

    /// The polyline of [`GeometricAlgorithmsPCurve::sample_on`] with the chord and the angle of the canvas.
    fn render(&self, canvas: &mut TraceCanvas) {
        let ts = self
            .pcurve
            .sample_on(&self.surface, self.t0, self.t1, canvas.chord(), Some(canvas.angle()));
        let xyz: Vec<f64> = ts
            .iter()
            .flat_map(|&t| {
                let uv = self.pcurve.eval(t);
                let p = self.surface.eval(uv.x, uv.y);
                [p.x, p.y, p.z]
            })
            .collect();
        canvas.polyline(&xyz);
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, Cylinder, Frame, Line2, Plane};
    use pm_numerics::{Vec2, Vec3};
    use pm_trace::{RenderedValue, TraceShape};

    use super::*;

    /// The chord and the angle the tests draw with.
    const CHORD: f64 = 1e-3;
    const ANGLE: f64 = 0.2;

    fn frame() -> Frame {
        Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel")
    }

    fn polyline(value: &dyn TraceValue) -> Vec<f64> {
        let rendered = RenderedValue::of(value, CHORD, ANGLE);
        assert_eq!(rendered.shapes.len(), 1);
        assert_eq!(rendered.shapes[0].object, None);
        match &rendered.shapes[0].shape {
            TraceShape::Polyline(xyz) => xyz.clone(),
            other => panic!("expected a polyline, got {other:?}"),
        }
    }

    #[test]
    fn a_curve_draws_the_points_of_its_sampling() {
        let circle = Curve::Circle(Circle::new(frame(), 5.0));
        let value = TracedCurve::new(circle.clone(), 0.0, TAU / 4.0);
        assert_eq!(value.describe(), format!("circle r=5 over [0, {}]", TAU / 4.0));
        let xyz = polyline(&value);
        let ts = circle.sample(0.0, TAU / 4.0, CHORD, Some(ANGLE));
        assert_eq!(xyz.len(), ts.len() * 3);
        let last = circle.eval(TAU / 4.0);
        assert_eq!(&xyz[xyz.len() - 3..], &[last.x, last.y, last.z]);
    }

    #[test]
    fn a_curve_with_points_draws_the_points_of_its_polyline_too() {
        let circle = Curve::Circle(Circle::new(frame(), 5.0));
        let plain = TracedCurve::new(circle.clone(), 0.0, TAU / 4.0);
        let xyz = polyline(&plain);
        let rendered = RenderedValue::of(&plain.with_points(), CHORD, ANGLE);
        assert_eq!(rendered.shapes.len(), 2);
        assert!(rendered.shapes[0].shape.same_as(&TraceShape::Polyline(xyz.clone())));
        assert!(rendered.shapes[1].shape.same_as(&TraceShape::Points(xyz)));
    }

    #[test]
    fn a_curve_on_a_plane_draws_like_the_same_curve_in_space() {
        // The general case (a curve on a surface) against the special one (the curve in space it describes).
        let plane = Plane::new(frame());
        let line = PCurve::Line2(Line2::new(Vec2::new(1.0, 1.0), Vec2::new(0.6, 0.8)));
        let on_plane = polyline(&TracedPCurve::new(Surface::Plane(plane), line.clone(), 0.0, 4.0));
        let in_space = polyline(&TracedCurve::new(line.on(&plane), 0.0, 4.0));
        assert_eq!(on_plane.len(), in_space.len());
        assert!(on_plane.iter().zip(&in_space).all(|(a, b)| (a - b).abs() < 1e-12));
    }

    #[test]
    fn a_line_around_a_cylinder_draws_a_circle() {
        let r = 2.0;
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), r));
        let around = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0)));
        let value = TracedPCurve::new(cylinder, around, 0.0, TAU);
        assert_eq!(value.describe(), format!("line2 on cylinder r=2 over [0, {TAU}]"));
        let xyz = polyline(&value);
        assert!(xyz.len() / 3 > 2);
        for p in xyz.chunks(3) {
            let d = Vec3::new(p[0], p[1], p[2]) - frame().origin();
            assert!((d.length() - r).abs() < 1e-12);
        }
    }

    #[test]
    #[should_panic(expected = "finite range")]
    fn a_reversed_range_is_a_bug() {
        TracedCurve::new(Curve::Circle(Circle::new(frame(), 1.0)), 1.0, 0.0);
    }
}
