//! Creating geometry where deciding the analytic type needs a tolerance: the extrusion of a curve, and the curve of a
//! plane curve in the parameter plane of its plane and back.
//!
//! Whoever builds a surface knows its parametrization and therefore the curves of its rims exactly; projecting later
//! would be slower and only approximate.

use std::sync::Arc;

use pm_geometry::{
    AnalyticSurface, Circle, Circle2, Curve, CurveEval, Ellipse, Ellipse2, ExtrusionSurface, Frame, Frame2, Line,
    Line2, PCurve, PCurveEval, Plane, Surface, SurfaceCurve, SurfaceEval,
};
use pm_numerics::{ANGULAR_RESOLUTION, LINEAR_RESOLUTION, Vec2, Vec3};

/// The surface a curve sweeps along a vector, with everything an extrude needs for a side face.
///
/// Invariant: `surface(start(t))` is curve(t), `surface(end(t))` is curve(t) + vector, and `surface(side(t)(s))` is
/// curve(t) + s · vector / |vector|, each within the tolerance of the extrusion (exactly for an extrusion surface and a
/// plane). Established by the extrusion.
///
/// # Cost
/// The surface plus two curves in the plane, about 300 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct Extruded {
    /// The swept surface.
    pub surface: Surface,
    /// The curve itself in the parameter plane of `surface`, with its parameter.
    pub start: PCurve,
    /// The curve moved by the vector in the parameter plane of `surface`, with its parameter.
    pub end: PCurve,
    /// The normal of `surface` is −(curve′ × vector) instead of curve′ × vector.
    pub normal_reversed: bool,
    /// The derivative of the side lines in the parameter plane: (u, v) per unit of arc length along the vector.
    side_direction: Vec2,
}

impl Extruded {
    /// The line in the parameter plane from the point curve(t) in the direction of the vector, with the parameter from
    /// 0 to |vector| (arc length).
    pub fn side(&self, t: f64) -> PCurve {
        PCurve::Line2(Line2::new(self.start.eval(t), self.side_direction))
    }
}

/// See [`crate::GeometricAlgorithmsCurve::extrude`]. A line gives a plane through it. A circle gives a cylinder on its
/// own frame (u is its parameter) if the vector deviates from its axis by at most `tol` over the height (|vector ×
/// z| ≤ `tol`, the lateral offset of the top rim); an ellipse likewise, with the radius (a + b) / 2, if in addition
/// its deviation from that circle, (a − b) / 2, keeps the sum within `tol`. Everything else is an extrusion surface
/// along the unit vector. Whether the normal is reversed is read at t = 0 from the surface built.
pub(crate) fn extrude(curve: &Curve, vector: Vec3, tol: f64) -> Extruded {
    assert!(tol > 0.0, "a tolerance is positive, got {tol}");
    let Some(direction) = vector.normalized() else {
        panic!("a curve is extruded along a vector that is not zero");
    };
    let height = vector.length();
    let extruded = match curve {
        Curve::Line(line) => extrude_line(line, vector, direction),
        Curve::Circle(circle) => {
            let frame = circle.frame();
            assert_outside_plane(frame, vector);
            let lateral = vector.cross(frame.z()).length();
            if lateral <= tol {
                along_axis(frame, circle.radius(), vector, direction)
            } else {
                swept(curve, direction, height)
            }
        }
        Curve::Ellipse(ellipse) => {
            let frame = ellipse.frame();
            assert_outside_plane(frame, vector);
            let lateral = vector.cross(frame.z()).length();
            let roundness = (ellipse.major() - ellipse.minor()) / 2.0;
            if lateral + roundness <= tol {
                along_axis(frame, (ellipse.major() + ellipse.minor()) / 2.0, vector, direction)
            } else {
                swept(curve, direction, height)
            }
        }
        Curve::Intersection(_) | Curve::Surface(_) => swept(curve, direction, height),
    };
    let (surface, start, end, side_direction) = extruded;
    let uv = start.eval(0.0);
    let swept_normal = curve.derivative(0.0).cross(vector);
    let normal_reversed = surface.normal(uv.x, uv.y).dot(swept_normal) < 0.0;
    Extruded {
        surface,
        start,
        end,
        normal_reversed,
        side_direction,
    }
}

/// Asserts that `vector` leaves the plane of a plane curve with the frame `frame`; otherwise the swept surface would
/// be singular.
fn assert_outside_plane(frame: &Frame, vector: Vec3) {
    assert!(
        vector.dot(frame.z()) != 0.0,
        "a plane curve is extruded along a vector outside its plane, got {vector:?}"
    );
}

/// The parts of an [`Extruded`] before the orientation is read.
type Parts = (Surface, PCurve, PCurve, Vec2);

/// A line sweeps the plane through it with x along the line (u is its parameter) and the normal along line′ ×
/// vector.
fn extrude_line(line: &Line, vector: Vec3, direction: Vec3) -> Parts {
    let normal = line.direction().cross(vector);
    let Some(frame) = Frame::new(line.origin(), normal, line.direction()) else {
        panic!("a line is extruded along a vector that is not parallel to it");
    };
    let plane = Plane::new(frame);
    let curve = Curve::Line(*line);
    let moved = Curve::Line(Line::new(line.origin() + vector, line.direction()));
    let local = frame.local_vector(direction);
    let side = local.xy();
    (
        Surface::Plane(plane),
        on_plane(&curve, &plane),
        on_plane(&moved, &plane),
        side,
    )
}

/// A circle (or a nearly round ellipse) along its axis sweeps the cylinder on its frame: u is its parameter, v runs
/// along z up to vector · z at the top rim.
fn along_axis(frame: &Frame, radius: f64, vector: Vec3, direction: Vec3) -> Parts {
    let cylinder = pm_geometry::Cylinder::new(*frame, radius);
    let rim = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)));
    let side = Vec2::new(0.0, direction.dot(frame.z()));
    (Surface::Cylinder(cylinder), rim(0.0), rim(vector.dot(frame.z())), side)
}

/// The extrusion surface along the unit direction: u the parameter of the curve, v the arc length along it.
fn swept(curve: &Curve, direction: Vec3, height: f64) -> Parts {
    let surface = Surface::Extrusion(Arc::new(ExtrusionSurface::new(curve.clone(), direction)));
    let rim = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)));
    (surface, rim(0.0), rim(height), Vec2::new(0.0, 1.0))
}

/// The components of a direction along the parameter axes of `plane`.
pub(crate) fn along(plane: &Plane, d: Vec3) -> Vec2 {
    Vec2::new(d.dot(plane.frame().x()), d.dot(plane.frame().y()))
}

/// The frame in the plane of the axes `x` and `y` of a plane curve: x projected and normalized, y the projected x
/// turned by ±90° towards the projected y, so that the invariant of [`Frame2`] holds exactly.
fn frame_in(plane: &Plane, frame: &Frame) -> Frame2 {
    let x = along(plane, frame.x())
        .normalized()
        .expect("the axes of a curve in a plane lie in the plane");
    let turned = x.perpendicular();
    let y = if along(plane, frame.y()).dot(turned) >= 0.0 {
        turned
    } else {
        -turned
    };
    Frame2::new(plane.uv_of(frame.origin(), Vec2::ZERO), x, y)
}

/// True if the curve lies in `plane` within the resolutions the exact conversion into its parameter plane needs: a
/// line with its origin on the plane within the linear resolution and its direction in the plane within the angular
/// resolution, a conic with its centre on the plane and its axis parallel to the normal likewise. Never an
/// intersection curve or a curve on a surface: their images in the parameter plane are no exact line or conic.
pub(crate) fn lies_in_plane(curve: &Curve, plane: &Plane) -> bool {
    let f = plane.frame();
    let (height, tilt) = match curve {
        Curve::Intersection(_) | Curve::Surface(_) => return false,
        Curve::Line(line) => (f.local(line.origin()).z, line.direction().dot(f.z()).abs()),
        Curve::Circle(circle) => (
            f.local(circle.frame().origin()).z,
            circle.frame().z().cross(f.z()).length(),
        ),
        Curve::Ellipse(ellipse) => (
            f.local(ellipse.frame().origin()).z,
            ellipse.frame().z().cross(f.z()).length(),
        ),
    };
    height.abs() <= LINEAR_RESOLUTION && tilt <= ANGULAR_RESOLUTION
}

/// See [`crate::GeometricAlgorithmsCurve::on_plane`]: the line, circle or ellipse in the coordinates of the plane.
pub(crate) fn on_plane(curve: &Curve, plane: &Plane) -> PCurve {
    assert!(
        lies_in_plane(curve, plane),
        "the curve does not lie in the plane within the resolutions: {curve:?}"
    );
    match curve {
        Curve::Line(line) => PCurve::Line2(Line2::new(
            plane.uv_of(line.origin(), Vec2::ZERO),
            along(plane, line.direction()),
        )),
        Curve::Circle(circle) => PCurve::Circle2(Circle2::new(frame_in(plane, circle.frame()), circle.radius())),
        Curve::Ellipse(ellipse) => PCurve::Ellipse2(Ellipse2::new(
            frame_in(plane, ellipse.frame()),
            ellipse.major(),
            ellipse.minor(),
        )),
        Curve::Intersection(_) | Curve::Surface(_) => {
            unreachable!("no intersection curve and no curve on a surface lies in a plane by lies_in_plane")
        }
    }
}

/// The frame in space of a frame in the plane of `plane`: the axes mapped by the plane, z = x × y (right-handed, so
/// a clockwise curve in the plane gets the axis against the normal of the plane).
fn frame_of(plane: &Plane, frame: &Frame2) -> Frame {
    let f = plane.frame();
    let (x, y) = (f.in_plane(frame.x()), f.in_plane(frame.y()));
    Frame::from_axes(plane.eval(frame.origin().x, frame.origin().y), x, y, x.cross(y))
}

/// See [`crate::GeometricAlgorithmsPCurve::on`]. A side of an intersection curve has no analytic image: it becomes a
/// curve on the plane.
///
/// Deviation: a curve on a surface is never on a plane where the image folds to an analytic curve, as the curves of
/// the types that fold do; a side of an intersection curve does not fold, so its curve on the plane is exact where no
/// analytic one is.
pub(crate) fn on(pcurve: &PCurve, plane: &Plane) -> Curve {
    match pcurve {
        PCurve::Line2(line) => {
            let origin = line.origin();
            Curve::Line(Line::new(
                plane.eval(origin.x, origin.y),
                plane.frame().in_plane(line.direction()),
            ))
        }
        PCurve::Circle2(circle) => Curve::Circle(Circle::new(frame_of(plane, circle.frame()), circle.radius())),
        PCurve::Ellipse2(ellipse) => Curve::Ellipse(Ellipse::new(
            frame_of(plane, ellipse.frame()),
            ellipse.major(),
            ellipse.minor(),
        )),
        PCurve::Intersection(_) => Curve::Surface(Arc::new(SurfaceCurve::new(Surface::Plane(*plane), pcurve.clone()))),
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::Cylinder;

    use super::*;

    fn frame() -> Frame {
        Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel")
    }

    fn close(a: Vec3, b: Vec3, tol: f64) -> bool {
        a.dist(b) <= tol
    }

    /// Checks the invariant of [`Extruded`] at sample parameters within `tol`.
    fn check(curve: &Curve, vector: Vec3, e: &Extruded, tol: f64) {
        let direction = vector.normalized().expect("not zero");
        for i in 0..=8 {
            let t = -1.0 + 0.4 * i as f64;
            let at = |c: &PCurve, x: f64| {
                let uv = c.eval(x);
                e.surface.eval(uv.x, uv.y)
            };
            assert!(close(at(&e.start, t), curve.eval(t), tol), "the start at {t}");
            assert!(close(at(&e.end, t), curve.eval(t) + vector, tol), "the end at {t}");
            for s in [0.0, 0.3 * vector.length(), vector.length()] {
                assert!(
                    close(at(&e.side(t), s), curve.eval(t) + direction * s, tol),
                    "the side at {t}, {s}"
                );
            }
            let uv = e.start.eval(t);
            let swept = curve.derivative(t).cross(vector);
            let n = e.surface.normal(uv.x, uv.y);
            assert_eq!(n.dot(swept) < 0.0, e.normal_reversed, "the orientation at {t}");
        }
    }

    #[test]
    fn a_line_sweeps_a_plane() {
        let line = Curve::Line(Line::new(Vec3::new(1.0, 2.0, 0.0), Vec3::new(0.6, 0.8, 0.0)));
        let vector = Vec3::new(0.5, -1.0, 3.0);
        let e = extrude(&line, vector, LINEAR_RESOLUTION);
        assert!(matches!(e.surface, Surface::Plane(_)));
        assert!(!e.normal_reversed);
        check(&line, vector, &e, 1e-12);
    }

    #[test]
    fn a_circle_along_its_axis_sweeps_a_cylinder_also_downwards() {
        let circle = Curve::Circle(Circle::new(frame(), 2.0));
        for sign in [1.0, -1.0] {
            let vector = frame().z() * (3.0 * sign);
            let e = extrude(&circle, vector, LINEAR_RESOLUTION);
            assert!(matches!(e.surface, Surface::Cylinder(_)));
            assert_eq!(e.normal_reversed, sign < 0.0);
            check(&circle, vector, &e, 1e-12);
        }
    }

    #[test]
    fn a_circle_within_the_tolerance_of_its_axis_still_sweeps_a_cylinder() {
        let circle = Curve::Circle(Circle::new(frame(), 2.0));
        let vector = frame().z() * 3.0 + frame().x() * 5e-6;
        let e = extrude(&circle, vector, 1e-5);
        assert!(matches!(e.surface, Surface::Cylinder(_)));
        check(&circle, vector, &e, 1e-5);
        let oblique = frame().z() * 3.0 + frame().x() * 0.5;
        let e = extrude(&circle, oblique, 1e-5);
        assert!(matches!(e.surface, Surface::Extrusion(_)));
        assert!(!e.normal_reversed);
        check(&circle, oblique, &e, 1e-12);
    }

    #[test]
    fn an_ellipse_sweeps_an_extrusion_unless_it_is_round() {
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.0));
        let vector = frame().z() * 2.0;
        let e = extrude(&ellipse, vector, LINEAR_RESOLUTION);
        assert!(matches!(e.surface, Surface::Extrusion(_)));
        check(&ellipse, vector, &e, 1e-12);
        let round = Curve::Ellipse(Ellipse::new(frame(), 2.0 + 4e-6, 2.0));
        let e = extrude(&round, vector, 1e-5);
        let Surface::Cylinder(c) = e.surface else {
            panic!("a round ellipse sweeps a cylinder");
        };
        assert!((c.radius() - (2.0 + 2e-6)).abs() < 1e-12);
        check(&round, vector, &e, 1e-5);
    }

    #[test]
    fn on_plane_and_on_are_inverse() {
        let plane = Plane::new(frame());
        let f = plane.frame();
        let mirrored = Frame::from_axes(f.origin() + f.x(), f.y(), f.x(), -f.z());
        let curves = [
            Curve::Line(Line::new(f.origin() + f.y() * 2.0, (f.x() * 3.0 + f.y() * 4.0) * 0.2)),
            Curve::Circle(Circle::new(Frame::from_axes(f.origin(), f.x(), f.y(), f.z()), 1.5)),
            Curve::Circle(Circle::new(mirrored, 1.5)),
            Curve::Ellipse(Ellipse::new(mirrored, 2.0, 0.5)),
        ];
        for curve in curves {
            let p = on_plane(&curve, &plane);
            let back = on(&p, &plane);
            for i in 0..=10 {
                let t = TAU * i as f64 / 10.0;
                let uv = p.eval(t);
                assert!(close(plane.eval(uv.x, uv.y), curve.eval(t), 1e-12), "on_plane at {t}");
                assert!(close(back.eval(t), curve.eval(t), 1e-12), "on at {t}");
            }
        }
    }

    #[test]
    #[should_panic(expected = "does not lie in the plane")]
    fn a_curve_outside_the_plane_is_a_bug() {
        let plane = Plane::new(frame());
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel"),
            1.0,
        ));
        on_plane(&circle, &plane);
    }

    #[test]
    fn the_cylinder_of_a_mirrored_circle_keeps_its_parametrization() {
        let f = frame();
        let mirrored = Frame::from_axes(f.origin(), f.y(), f.x(), f.z());
        let circle = Curve::Circle(Circle::new(mirrored, 1.0));
        let vector = f.z();
        let e = extrude(&circle, vector, LINEAR_RESOLUTION);
        let Surface::Cylinder(c) = &e.surface else {
            panic!("a circle along its axis sweeps a cylinder");
        };
        assert_eq!(*c, Cylinder::new(mirrored, 1.0));
        check(&circle, vector, &e, 1e-12);
    }
}
