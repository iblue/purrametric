//! Creating geometry where deciding the analytic type needs a tolerance: the extrusion and the revolution of a curve,
//! the loft through the pieces of sections, and the curve of a plane curve in the parameter plane of its plane and
//! back; and the curve in the parameter plane of a curve on a surface with an inverse (analytic, NURBS, sweep or loft)
//! where it has no closed form, fitted (e.g. an ellipse on a cylinder, a wave in (u, v)).
//!
//! Whoever builds a surface knows its parametrization and therefore the curves of its rims exactly; projecting later
//! would be slower and only approximate.

use std::cell::OnceCell;
use std::cmp::Ordering;
use std::sync::Arc;

use std::f64::consts::{PI, TAU};

use pm_geometry::{
    AnalyticSurface, Circle, Circle2, Cone, Curve, CurveEval, CurvePlane, Cylinder, Ellipse2, ExtrusionSurface, Frame,
    Frame2, GuidedLoftSurface, Line, Line2, LoftBlend, LoftGuidance, LoftGuide, LoftSection, LoftSurface, NurbsCurve,
    NurbsCurve2, NurbsSurface, PCurve, PCurveEval, ParameterAxis, Plane, PlaneHeight, SectionMap, SidesMap, Sinusoid2,
    Sphere, Surface, SurfaceCurve, SurfaceEval, SweepMotion, SweepSurface, Torus, fit_breaks, greville_abscissae,
    periods_between, representative_from,
};
use pm_numerics::{
    Box2, Comparison, FIT_ACCURACY, LINEAR_RESOLUTION, Minimum, Placement, Range, SolveError, Transform, Vec2, Vec3,
    atan2, classify, compare_exact, compare_parameters, compare_with_tolerance, equal_exact, floored_tolerance,
    larger_exact, part_bound, part_bounds, same_parameter, sin_cos, smaller_exact,
};
use pm_trace::{Module, Span, Trace};

use crate::surface_axial::meridian_lift;
use crate::surface_distance::OntoSurface;
use crate::{DistanceCheck, IntersectionError, PROJECTION_TARGET};
use crate::{check, surface_distance};

/// The largest change of a coordinate between two neighbouring samples of the table that unrolls a curve into the
/// parameter plane of a surface: an eighth of the period of an angle, well below half of it, so that the
/// representative of a periodic coordinate nearest to the sample before is the right one. Where a curve passes close to
/// a pole its longitude turns fast, and the table is refined there until the steps are this small.
const UNROLL_MAX_STEP: f64 = std::f64::consts::FRAC_PI_4;

/// Samples per span of the curve in the first round of the table that unrolls it; then refined by halving where a
/// step changes a coordinate by more than [`UNROLL_MAX_STEP`]. As many as the fits sample per span.
const UNROLL_SAMPLES_PER_SPAN: usize = pm_geometry::FIT_SAMPLES_PER_SPAN;

/// How often a step of the table that unrolls a curve is halved at most: 2⁻³⁰ of a span is far below the parameter
/// resolution of any span the kernel builds, so a curve that still turns faster passes through a pole, which is a
/// precondition violated.
const UNROLL_MAX_DEPTH: usize = 30;

/// The part of the range of a curve at an end at a pole of a NURBS surface over which it takes its free parameter from
/// the far end of that stretch: a millionth, so little that the parameter hardly changes over it and a kink at its far
/// end stays far below the accuracy of a fit in space, and more than the length near the pole over which a foot does
/// not determine that parameter, the accuracy of a foot over the speed of the surface across the pole.
const POLE_PROBE: f64 = 1e-6;

/// The relative slack of the precondition that the range of a closed curve to fit is one period: |t1 − t0 − p| at most
/// this times p. The slack of a precondition, checked as a bug of the caller, not the tolerance of a decision: the fit
/// takes the range as one period either way.
///
/// It depends on the digits with which the ranges reach the kernel: writers of STEP files write the parameters of a
/// closed edge (e.g. 0 and 2π) with 9 to 12 significant digits, so the range of an imported closed edge is a period
/// only to about 10⁻⁹ relative. The parameter resolution ([`pm_numerics::PARAMETER_RESOLUTION`], 10⁻¹² relative) is the
/// spacing of parameters the kernel computes itself, and too fine for a range written with fewer digits; this slack is
/// still far finer than any range that is not meant to be a period.
const CLOSED_RANGE_SLACK: f64 = 1e-9;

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
    /// The unit direction of the vector.
    direction: Vec3,
}

impl Extruded {
    /// The line in the parameter plane from the point curve(t) in the direction of the vector, with the parameter from
    /// 0 to |vector| (arc length).
    pub fn side(&self, t: f64) -> PCurve {
        PCurve::Line2(Line2::new(self.start.eval(t), self.side_direction))
    }

    /// The curve where `plane` cuts this extrusion of `curve`, in the parameter plane of the surface: the point of the
    /// curve at t moved along the unit direction d of the extrusion by s(t) = (q − curve(t)) · m / (d · m) onto the
    /// plane (q a point and m the normal of the plane), start(t) + s(t) · side direction, which is the image of the
    /// curve in [`Curve::projected_along`] lying on the surface. The side lines run on beyond both rims, so the plane
    /// may cut the surface before its start or beyond its end. In the parameter t′ = scale · t + shift of that image,
    /// exact: a line on the plane of a line (s is affine in t), a sinusoid on the cylinder or the extrusion of a conic
    /// (s is a + b · cos t + c · sin t, and u runs along t), the graph of s over t on the extrusion of an open NURBS
    /// curve that is not rational (s has the control values of its control points, and t the Greville abscissae of
    /// its knots).
    ///
    /// # Parameters
    /// - `curve`: the curve the extrusion was built from.
    /// - `plane`: the plane that cuts it.
    /// - `scale`: the factor of the map t′ = scale · t + shift of [`Curve::projected_along`] for `curve`.
    /// - `shift`: the offset of that map.
    ///
    /// # Returns
    /// The curve in the parameter plane; None for a rational or periodic NURBS curve and a curve on a surface, for
    /// which (t, s(t)) has no exact form in the parameter plane.
    ///
    /// # Preconditions
    /// `curve` is the curve this extrusion was built from; d leaves the plane; scale > 0, and (scale, shift) is (1, 0)
    /// for a NURBS curve.
    ///
    /// # Cost
    /// O(1) for a line and a conic, O(control points) and two allocations for a NURBS curve.
    pub fn section(&self, curve: &Curve, plane: &Plane, scale: f64, shift: f64) -> Option<PCurve> {
        let m = plane.frame().z();
        let across = self.direction.dot(m);
        assert!(
            compare_exact(
                across,
                0.0,
                "the precondition that the extrusion leaves the plane, as given"
            ) != Ordering::Equal,
            "a plane cuts an extrusion it is not parallel to, got the direction {:?} for the normal {m:?}",
            self.direction
        );
        let reach = |p: Vec3| plane.distance_along(p, self.direction);
        let PCurve::Line2(start) = &self.start else {
            panic!("the rim of an extrusion at its start is a line in the parameter plane");
        };
        let side = self.side_direction;
        match curve {
            Curve::Line(line) => {
                let rate = -line.direction().dot(m) / across;
                let section = Line2::new(
                    start.origin() + side * reach(line.origin()),
                    start.direction() + side * rate,
                );
                Some(PCurve::Line2(section.reparametrized(1.0 / scale, -shift / scale)))
            }
            Curve::Circle(_) | Curve::Ellipse(_) => {
                let (frame, a, b) = match curve {
                    Curve::Circle(c) => (*c.frame(), c.radius(), c.radius()),
                    Curve::Ellipse(e) => (*e.frame(), e.major(), e.minor()),
                    _ => unreachable!("a conic"),
                };
                // u runs along t and the side lines along v on the cylinder and the extrusion of a conic.
                let (rate, sv) = (start.direction().x, side.y);
                let (sc, ss) = (-a * frame.x().dot(m) / across, -b * frame.y().dot(m) / across);
                // The wave in t′ = t + shift: cos(t′ − shift) and sin(t′ − shift) expanded.
                let (sn, cs) = sin_cos(shift);
                let (wc, ws) = (sc * cs - ss * sn, sc * sn + ss * cs);
                let origin = Vec2::new(
                    start.origin().x - rate * shift,
                    start.origin().y + sv * reach(frame.origin()),
                );
                Some(PCurve::Sinusoid2(Sinusoid2::new(origin, rate, sv * wc, sv * ws)))
            }
            Curve::Nurbs(nurbs) => {
                assert!(
                    equal_exact(
                        &scale,
                        &1.0,
                        "the map of the image of a NURBS curve, given as 1 by its construction"
                    ) && equal_exact(
                        &shift,
                        &0.0,
                        "the map of the image of a NURBS curve, given as 0 by its construction"
                    ),
                    "the image of a NURBS curve keeps its parameter, got the scale {scale} and the shift {shift}"
                );
                if nurbs.is_rational() || nurbs.knots().is_periodic() {
                    return None;
                }
                let (rate, sv) = (start.direction().x, side.y);
                let knots = nurbs.knots();
                let points = nurbs
                    .points()
                    .iter()
                    .zip(greville_abscissae(knots.degree(), knots.knots(), false))
                    .map(|(&point, greville)| {
                        Vec2::new(start.origin().x + rate * greville, start.origin().y + sv * reach(point))
                    })
                    .collect();
                let graph = NurbsCurve2::new(Arc::clone(knots), points, Vec::new())
                    .expect("the graph of a function over its parameter is regular: u grows with t");
                Some(PCurve::Nurbs2(Arc::new(graph)))
            }
            Curve::Surface(_) => None,
        }
    }
}

/// The surface a plane curve sweeps turning about an axis in its plane, with everything a revolve needs for a side
/// face. The surface is parametrized with u the angle of the turn: u = 0 is the half plane of the curve, and u grows
/// with the turn (counterclockwise looking against the direction of the axis).
///
/// Invariant: `surface(start(t))` is curve(t), `surface(end(t))` is curve(t) turned by the angle, and
/// `surface(side(t)(s))` is curve(t) turned by s, each within the tolerance of the revolution. Established by the
/// revolution.
///
/// # Cost
/// The surface plus two curves in the plane, about 300 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct Revolved {
    /// The swept surface: a plane, cylinder, cone, sphere or torus, or the NURBS surface of revolution of a NURBS curve.
    pub surface: Surface,
    /// The curve itself in the parameter plane of `surface`, with its parameter.
    pub start: PCurve,
    /// The curve turned by the angle in the parameter plane of `surface`, with its parameter.
    pub end: PCurve,
    /// The normal of `surface` is −(curve′ × w) instead of curve′ × w, with w = axis × (curve − axis origin) the
    /// velocity of the point of the curve in the turn.
    pub normal_reversed: bool,
}

impl Revolved {
    /// The circle the point curve(t) describes in the parameter plane, with the angle of the turn as its parameter
    /// from 0: a line along u on the surfaces whose u is that angle, a circle about the axis on a plane.
    ///
    /// # Preconditions
    /// curve(t) does not lie on the axis.
    pub fn side(&self, t: f64) -> PCurve {
        let at = self.start.eval(t);
        match &self.surface {
            Surface::Plane(_) => {
                let radius = at.length();
                let Some(x) = at.normalized() else {
                    panic!("a point on the axis of a revolution describes no circle");
                };
                PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, x, x.perpendicular()), radius))
            }
            _ => PCurve::Line2(Line2::new(at, Vec2::X)),
        }
    }
}

/// The surface a curve sweeps moved along a piece of a plane spine curve and twisted about it, with everything a sweep
/// needs for a side face: the profile carried by the motion of a [`SweepSurface`] from the parameter `at` of the spine
/// to `to`.
///
/// Invariant: `surface(start(t))` is curve(t), `surface(end(t))` is curve(t) carried to v = `to`, and
/// `surface(side(t)(v))` is curve(t) carried to v, for v the parameter of the spine, each within the tolerance of the
/// sweep (exactly for a sweep surface). Established by [`sweep`].
///
/// # Cost
/// The surface plus two curves in the plane and the description of a side line, about 300 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct SweptAlong {
    /// The swept surface: a plane, a cylinder, a cone or a torus, by a motion that does not turn the curve also an
    /// extrusion or a NURBS surface, otherwise a sweep surface.
    pub surface: Surface,
    /// The curve itself in the parameter plane of `surface`, with its parameter.
    pub start: PCurve,
    /// The curve carried to v = `to` in the parameter plane of `surface`, with its parameter.
    pub end: PCurve,
    /// The normal of `surface` is −(curve′ × w) instead of curve′ × w, with w the velocity of the point of the curve as
    /// it travels from `at` towards `to`.
    pub normal_reversed: bool,
    /// Where the side lines run.
    sides: Sides,
}

/// How the side line of a [`SweptAlong`] at the parameter t of the curve runs in the parameter v of the spine.
#[derive(Clone, Debug, PartialEq)]
enum Sides {
    /// Along a line: the place at v = 0 and the change per unit of v.
    Lines(SideOrigin, Vec2),
    /// On the plane that a line moved along a curve in it sweeps: the curve in the parameter plane, moved by t along x.
    OnPlane(PCurve),
}

/// Where the side line of a [`SweptAlong`] at the parameter t of the curve lies at v = 0: (a · t + b, c · t + d) with
/// (a, b, c, d) the four numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
struct SideOrigin(f64, f64, f64, f64);

impl SweptAlong {
    /// The path of the point curve(t) in the parameter plane, with the parameter of the spine: a line along v on a
    /// sweep surface and a NURBS surface, an oblique line on a cylinder or a torus, where the twist runs along u, a
    /// line along u on the cone or the cylinder of a line turned about the axis of a circle and on the extrusion of the
    /// spine along a line; on a plane a line along a straight motion, the image of the spine along a curved one.
    pub fn side(&self, t: f64) -> PCurve {
        match &self.sides {
            Sides::Lines(_, direction) => PCurve::Line2(Line2::new(self.place(t, 0.0), *direction)),
            Sides::OnPlane(path) => path.shifted(Vec2::X * t),
        }
    }

    /// The place in the parameter plane of the point curve(t) carried to the parameter `v` of the spine: on its side
    /// line ([`SweptAlong::side`]) at v. The map of the parameters of the curve and the spine to those of the surface,
    /// e.g. for whoever takes points to the surface by them; affine in (t, v) but on the plane that a line sweeps along
    /// a curve in it, which only a motion that does not turn the line gives.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::prelude::*;
    /// use pm_geometry::{Curve, Line, SurfaceEval, SweepMotion, Twist};
    /// use pm_numerics::Vec3;
    ///
    /// // A line along x carried along y sweeps the plane z = 0: line(t) carried to v is (t, v, 0).
    /// let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let swept = line.sweep_along(0.0, 2.0, &SweepMotion::new(spine, Vec3::Z, 0.0, Twist::Rate(0.0)), 3.0, 1e-6);
    /// let uv = swept.place(1.5, 2.0);
    /// assert!(swept.surface.eval(uv.x, uv.y).dist(Vec3::new(1.5, 2.0, 0.0)) < 1e-12);
    /// ```
    pub fn place(&self, t: f64, v: f64) -> Vec2 {
        match &self.sides {
            Sides::Lines(SideOrigin(a, b, c, d), direction) => Vec2::new(a * t + b, c * t + d) + *direction * v,
            Sides::OnPlane(path) => path.eval(v) + Vec2::X * t,
        }
    }
}

/// See [`crate::GeometricAlgorithmsCurve::sweep_along`]. A circle in the normal plane of the spine at the start of the
/// motion with its centre on the spine sweeps a cylinder about a straight spine and a torus about a circular one,
/// whatever the twist,
/// which is a symmetry of both: its angle within the tolerance against the tangent (|z × T| · r) and its centre within
/// the tolerance of the spine. On the torus the twist is a line in its parameter plane where the frame turns at a
/// constant rate about the tangent, along a circle that lies across the direction of the motion
/// ([`pm_geometry::SweepMotion::lies_across`]); along a line the frame does not turn by itself whatever the direction.
/// A line without twist sweeps a plane along a straight spine ([`line_along_line`]), along a circle that lies
/// across the direction what its turn about the axis of the circle gives where its side lines run along u, a cylinder
/// or a cone ([`line_about_axis`]), and along a helix on a cylinder, carried by the screw about its axis, the cylinder
/// about that axis where it runs along the axis ([`line_along_screw`]). By a motion that does not turn the curve,
/// a line along any spine and any curve along a line sweep what an extrusion of the other gives, two NURBS curves a
/// NURBS surface ([`translated_along`]). Every other curve sweeps a [`SweepSurface`]. Whether the normal is reversed is
/// read in the middle of the range of the curve, from the derivatives of the sweep surface.
pub(crate) fn sweep(curve: &Curve, t0: f64, t1: f64, motion: &SweepMotion, to: f64, tol: f64) -> SweptAlong {
    assert!(
        compare_exact(tol, 0.0, "a tolerance, whose sign is a precondition checked as given") == Ordering::Greater,
        "a tolerance is positive, got {tol}"
    );
    let (spine, at) = (motion.spine(), motion.at());
    let general = SweepSurface::along(curve.clone(), motion.clone());
    let rate = general.motion().rate();
    let folded = match (curve, spine) {
        _ if !general.motion().follows() => translated_along(curve, (t0, t1), general.motion(), (at, to), tol),
        (Curve::Circle(c), Curve::Line(line)) if is_normal_ring(c, spine, at, tol) => {
            let d = line.direction();
            let f = c.frame();
            let eps = signum_of_unit(f.z().dot(d));
            let frame = Frame::from_axes(f.origin(), f.x(), f.y(), f.z());
            // u = t + ε·rate·(v − at), v = ε·(v − at) on the cylinder of the frame of the circle.
            Some((
                Surface::Cylinder(Cylinder::new(frame, c.radius())),
                PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
                PCurve::Line2(Line2::new(Vec2::new(eps * rate * (to - at), eps * (to - at)), Vec2::X)),
                Sides::Lines(
                    SideOrigin(1.0, -eps * rate * at, 0.0, -eps * at),
                    Vec2::new(eps * rate, eps),
                ),
            ))
        }
        (Curve::Circle(c), Curve::Circle(s)) if general.motion().lies_across() && is_normal_ring(c, spine, at, tol) => {
            // The torus about the axis of the spine with x towards the centre of the ring: u = v − at along the spine,
            // and the angle of the tube β + σ·t − rate·R·(v − at), the twist turning the tube about the tangent.
            let axis = s.frame().z();
            let centre = s.frame().origin();
            let out = (c.frame().origin() - centre)
                .perpendicular_to(axis)
                .normalized()
                .expect("a ring on a circle lies off its axis");
            let frame = Frame::from_axes(centre, out, axis.cross(out), axis);
            let tube = |p: Vec3| atan2((p).dot(axis), (p).dot(out));
            let beta = tube(c.frame().x());
            let sigma = signum_of_unit(c.frame().x().cross(c.frame().y()).dot(out.cross(axis)));
            let slope = rate * s.radius();
            Some((
                Surface::Torus(Torus::new(frame, s.radius(), c.radius())),
                PCurve::Line2(Line2::new(Vec2::new(0.0, beta), Vec2::new(0.0, sigma))),
                PCurve::Line2(Line2::new(
                    Vec2::new(to - at, beta - slope * (to - at)),
                    Vec2::new(0.0, sigma),
                )),
                Sides::Lines(SideOrigin(0.0, -at, sigma, beta + slope * at), Vec2::new(1.0, -slope)),
            ))
        }
        (Curve::Line(line), Curve::Line(path)) if general.motion().untwisted() => {
            line_along_line(line, path, (t0, t1), (at, to), tol)
        }
        (Curve::Line(_), Curve::Circle(s)) if general.motion().untwisted() && general.motion().lies_across() => {
            line_about_axis(curve, (t0, t1), s, (at, to), tol)
        }
        (Curve::Line(line), Curve::Surface(_)) => line_along_screw(line, (t0, t1), general.motion(), (at, to), tol),
        _ => None,
    };
    let middle = (t0 + t1) / 2.0;
    let d = general.derivatives(middle, at, 1);
    let forward = signum_of_unit(to - at);
    let swept = d.at(1, 0).cross(d.at(0, 1) * forward);
    let (surface, start, end, sides) = match folded {
        Some(parts) => parts,
        None => (
            Surface::Sweep(Arc::new(general)),
            PCurve::Line2(Line2::new(Vec2::new(0.0, at), Vec2::X)),
            PCurve::Line2(Line2::new(Vec2::new(0.0, to), Vec2::X)),
            Sides::Lines(SideOrigin(1.0, 0.0, 0.0, 0.0), Vec2::Y),
        ),
    };
    let uv = start.eval(middle);
    let normal_reversed = is_reversed(surface.normal(uv.x, uv.y), swept);
    SweptAlong {
        surface,
        start,
        end,
        normal_reversed,
        sides,
    }
}

/// The parts of a [`SweptAlong`] where an analytic surface takes the sweep: the surface, its start and end curves, and
/// the side lines.
type SweptParts = (Surface, PCurve, PCurve, Sides);

/// What a curve sweeps by a motion that moves it along the spine P without turning it
/// ([`SweepMotion::translating`]), S(t, v) = C(t) + P(v) − P(at), where that is a simpler surface than a
/// [`SweepSurface`]:
///
/// - A curve along a straight spine: its extrusion along the line ([`extrude`]).
/// - A line along a spine in a plane that holds the line within `tol`: that plane, with x along the line.
/// - A line along any other spine: the extrusion of the spine along the line, moved to the line, for the two curves of
///   a
///   translational surface may change places: the plane or the cylinder it gives, or an extrusion surface with the
///   parameter of the spine along u and that of the line along v.
/// - Two NURBS curves: their translational NURBS surface ([`NurbsSurface::translational`]), over the range of the curve
///   and the piece of the spine.
///
/// None for every other pair (a conic with a curve that is no line, which in its own parameter, the angle, is no
/// NURBS curve) and for a NURBS surface not proven regular.
fn translated_along(
    curve: &Curve,
    (t0, t1): (f64, f64),
    motion: &SweepMotion,
    (at, to): (f64, f64),
    tol: f64,
) -> Option<SweptParts> {
    let line_of = |rim: &PCurve| match rim {
        PCurve::Line2(line) => (line.origin(), line.direction()),
        _ => panic!("the rim of an extrusion at its start is a line in the parameter plane"),
    };
    match (curve, motion.spine()) {
        (_, Curve::Line(path)) => {
            let extruded = extrude(curve, path.direction() * (to - at), tol);
            let (o, d) = line_of(&extruded.start);
            // Per unit of the parameter of the spine, which the vector runs along or against.
            let side = extruded.side_direction * signum_of_unit(to - at);
            Some((
                extruded.surface,
                extruded.start,
                extruded.end,
                Sides::Lines(SideOrigin(d.x, o.x - at * side.x, d.y, o.y - at * side.y), side),
            ))
        }
        (Curve::Line(line), spine) => {
            let path = spine.transformed(&Transform::from_translation(line.origin() - spine.eval(at)));
            if let Some(parts) = line_in_plane_of_path(line, (t0, t1), &path, (at, to), tol) {
                return Some(parts);
            }
            let extruded = extrude(&path, line.direction() * (t1 - t0), tol);
            let ((o, d), side) = (line_of(&extruded.start), extruded.side_direction);
            let rim = |v: f64| PCurve::Line2(Line2::new(o + d * v, side));
            Some((
                extruded.surface,
                rim(at),
                rim(to),
                Sides::Lines(SideOrigin(side.x, o.x, side.y, o.y), d),
            ))
        }
        (Curve::Nurbs(profile), Curve::Nurbs(path)) => {
            let along = Range::spanning(at, to);
            let (v0, v1) = along.ends();
            let region = Box2::new(Vec2::new(t0, v0), Vec2::new(t1, v1));
            let surface = NurbsSurface::translational(profile, path, at, region)?;
            let rim = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::X));
            Some((
                Surface::Nurbs(Arc::new(surface)),
                rim(at),
                rim(to),
                Sides::Lines(SideOrigin(1.0, 0.0, 0.0, 0.0), Vec2::Y),
            ))
        }
        _ => None,
    }
}

/// The plane a line sweeps moved along the curve `path`, which starts at line(0) at the parameter `at`, where the curve
/// lies in a plane that holds the line, within `tol` over the range [t0, t1] of the line; none where it lies in none
/// or the line leaves it.
fn line_in_plane_of_path(
    line: &Line,
    (t0, t1): (f64, f64),
    path: &Curve,
    (at, to): (f64, f64),
    tol: f64,
) -> Option<SweptParts> {
    let CurvePlane::In(held) = path.plane(tol) else {
        return None;
    };
    let normal = held.frame().z();
    if !line.direction().is_perpendicular_within(normal, t1 - t0, tol) {
        return None;
    }
    let plane = Plane::new(Frame::new(line.origin(), normal, line.direction())?);
    let (v0, v1) = Range::spanning(at, to).ends();
    let (side, _) = in_plane(path, &plane, v0, v1)?;
    let rim = |v: f64| PCurve::Line2(Line2::new(side.eval(v), Vec2::X));
    Some((Surface::Plane(plane), rim(at), rim(to), Sides::OnPlane(side)))
}

/// A line carried without twist along a straight spine sweeps the plane through it and the direction T of the spine:
/// its frame has its origin at line(0), x along the line and y along T made perpendicular to it, so the point line(t)
/// carried to v lies at (t + (v − at) · T · x, (v − at) · T · y). None where the line runs along the spine within `tol`
/// over the range [t0, t1] (|line′ × T| · (t1 − t0)): it slides along itself and sweeps no surface.
fn line_along_line(
    line: &Line,
    path: &Line,
    (t0, t1): (f64, f64),
    (at, to): (f64, f64),
    tol: f64,
) -> Option<SweptParts> {
    let travel = path.direction();
    if line.direction().is_parallel_within(travel, t1 - t0, tol) {
        return None;
    }
    let normal = line.direction().cross(travel);
    let frame = Frame::new(line.origin(), normal, line.direction())?;
    let (along, across) = (travel.dot(frame.x()), travel.dot(frame.y()));
    let rim = |v: f64| PCurve::Line2(Line2::new(Vec2::new((v - at) * along, (v - at) * across), Vec2::X));
    Some((
        Surface::Plane(Plane::new(frame)),
        rim(at),
        rim(to),
        Sides::Lines(
            SideOrigin(1.0, -at * along, 0.0, -at * across),
            Vec2::new(along, across),
        ),
    ))
}

/// A line carried without twist along a circular spine whose frame lies across its direction turns about the axis of
/// the circle by the angle v − at, the parameter of the spine running counterclockwise about x × y of its frame: what
/// [`revolve`] gives for the line about that axis, where it takes the line (a meridian line on one side of the axis,
/// [`GeometricAlgorithmsCurve::is_meridian`](crate::GeometricAlgorithmsCurve::is_meridian)) and its side lines run along
/// u: a cylinder or a cone, on which the point line(t) carried to v lies at start(t) + (v − at, 0). None for a line
/// across the axis, whose turn sweeps a plane on which the side lines are circles, for a line that passes the axis
/// over [t0, t1], and for every other line.
fn line_about_axis(
    curve: &Curve,
    (t0, t1): (f64, f64),
    spine: &Circle,
    (at, to): (f64, f64),
    tol: f64,
) -> Option<SweptParts> {
    let f = spine.frame();
    let axis = Line::new(f.origin(), f.x().cross(f.y()));
    let ordered =
        compare_exact(t0, t1, "the ends of a range as given, whose order is a precondition") == Ordering::Less;
    if !ordered || !is_meridian(curve, t0, t1, &axis, tol) || passes_axis(curve, (t0, t1), &axis, tol) {
        return None;
    }
    let revolved = revolve(curve, t0, t1, &axis, TAU, tol)?;
    let PCurve::Line2(start) = &revolved.start else {
        return None;
    };
    let (o, d) = (start.origin(), start.direction());
    match revolved.surface {
        Surface::Cylinder(_) | Surface::Cone(_) => Some((
            revolved.surface.clone(),
            revolved.start.clone(),
            revolved.start.shifted(Vec2::new(to - at, 0.0)),
            Sides::Lines(SideOrigin(d.x, o.x - at, d.y, o.y), Vec2::X),
        )),
        Surface::Plane(_)
        | Surface::Sphere(_)
        | Surface::Torus(_)
        | Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Extrusion(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Offset(_)
        | Surface::Blend(_) => None,
    }
}

/// A line carried by the screw of a helix on a cylinder ([`SweepMotion::screw`]: without twist, by the frame about the
/// axis of the helix) sweeps the cylinder about that axis through it, where it runs along the axis: the screw turns
/// every point about the axis by the rate of the helix and moves it along the axis by its rise, both per unit of the
/// parameter of the spine, and that keeps the line on its cylinder. The frame of the cylinder has the axis of the helix
/// as its z axis and x towards the line, so the point line(t) carried to v lies at u = rate · (v − at) and at the
/// height of line(t) along the axis plus rise · (v − at); its side lines are helices, lines in the parameter plane,
/// over as many turns as the helix makes. None where the motion is no screw, where the line does not run along the
/// axis within `tol` over [t0, t1] (it sweeps a helicoid, no analytic surface) and where it lies on the axis within
/// `tol` (it sweeps no surface).
fn line_along_screw(
    line: &Line,
    (t0, t1): (f64, f64),
    motion: &SweepMotion,
    (at, to): (f64, f64),
    tol: f64,
) -> Option<SweptParts> {
    let winding = motion.screw()?;
    let axis = winding.axis;
    if !line.direction().is_parallel_within(axis, t1 - t0, tol) {
        return None;
    }
    let offset = (line.origin() - winding.origin).perpendicular_to(axis);
    // Within the tolerance of the axis the line lies on it; a distance is not negative.
    if classify(offset.length(), tol) != Comparison::Greater {
        return None;
    }
    let x = offset.normalized()?;
    let frame = Frame::from_axes(winding.origin, x, axis.cross(x), axis);
    let height = (line.origin() - winding.origin).dot(axis);
    let along = line.direction().dot(axis);
    let (rate, rise) = (winding.rate, winding.rise);
    let rim = |v: f64| {
        PCurve::Line2(Line2::new(
            Vec2::new(rate * (v - at), height + rise * (v - at)),
            Vec2::new(0.0, along),
        ))
    };
    Some((
        Surface::Cylinder(Cylinder::new(frame, offset.length())),
        rim(at),
        rim(to),
        Sides::Lines(
            SideOrigin(0.0, -rate * at, along, height - rise * at),
            Vec2::new(rate, rise),
        ),
    ))
}

/// True if the curve over [t0, t1] passes from one side of `axis` to the other: the offsets of its ends from the axis
/// point against each other, the nearer one beyond `tol` on the far side of the line through the axis and the farther
/// one. An end within `tol` of the axis lies on it, not beyond it; a curve with both ends on the axis passes it.
fn passes_axis(curve: &Curve, (t0, t1): (f64, f64), axis: &Line, tol: f64) -> bool {
    let offset = |t: f64| (curve.eval(t) - axis.origin()).perpendicular_to(axis.direction());
    let (a, b) = (offset(t0), offset(t1));
    let (far, near) = match compare_exact(
        a.length(),
        b.length(),
        "distances of the ends from the axis, the farther of which names the side; a tie takes either",
    ) {
        Ordering::Less => (b, a),
        Ordering::Greater | Ordering::Equal => (a, b),
    };
    // A distance is not negative: within the tolerance both ends lie on the axis.
    match classify(far.length(), tol) {
        Comparison::Less | Comparison::Within => return true,
        Comparison::Greater => {}
    }
    let side = far.normalized().expect("an offset beyond the tolerance is not zero");
    classify(near.dot(side), tol) == Comparison::Less
}

/// True if the circle lies in the normal plane of the spine at `at` with its centre on the spine there: its tilt
/// against the tangent times its radius (the most a point of it leaves the normal plane) and the distance of its centre
/// from the spine together within `tol`.
pub(crate) fn is_normal_ring(circle: &Circle, spine: &Curve, at: f64, tol: f64) -> bool {
    let tangent = spine
        .derivative(at)
        .normalized()
        .expect("the spine of a sweep has a tangent everywhere");
    let tilt = circle.frame().z().cross(tangent).length() * circle.radius();
    let offset = circle.frame().origin().dist(spine.eval(at));
    match classify(tilt + offset, tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// The sign of a number that is not zero by construction (e.g. ±1 from unit vectors, or the change of a parameter
/// over a segment), as ±1.
pub(crate) fn signum_of_unit(x: f64) -> f64 {
    match compare_exact(
        x,
        0.0,
        "a number not zero by construction, whose sign is far from the rounding",
    ) {
        Ordering::Greater => 1.0,
        Ordering::Less | Ordering::Equal => -1.0,
    }
}

/// How far a difference of a slope moves a cubic map of a loft at most, per unit of the difference: the largest value
/// of |h₁₀| = u(1 − u)² and of |h₁₁| = u²(1 − u) of the Hermite basis over [0, 1], at u = 1/3 and u = 2/3. Follows from
/// the mathematics of the cubic.
const HERMITE_SLOPE_REACH: f64 = 4.0 / 27.0;

/// The surface through the pieces of the sections of a loft, analytic where it is one, with everything a side face
/// needs: the pieces of the sections and the side edges with their curves in its parameter plane.
///
/// Invariant: `surface(sections[j](t))` is the curve of section j at t, over the piece of the section, where section j
/// is a piece of a curve whose node lies in the range the surface is made for (every node for [`loft`], those of the
/// part for [`guided_loft`]), and `surface(rails[k].3(s))` is `rails[k].0` at s over [`rails[k].1`, `rails[k].2`], from
/// the point of the first section at u = k to that of the last (the point itself where a section is one), each within
/// the tolerance of the loft (exactly where the surface is a loft surface and the map of the section affine; within the
/// accuracy of a fit for a cubic map). Established by [`loft`] and [`guided_loft`].
///
/// # Cost
/// The surface, a curve in the plane per section and two side edges, about 200 bytes per section.
#[derive(Clone, Debug, PartialEq)]
pub struct Lofted {
    /// The surface: a plane, a cylinder, a cone, an extrusion or a loft surface.
    pub surface: Surface,
    /// Per section, in their order, its piece in the parameter plane of `surface`, with the parameter of its curve;
    /// empty for a section that is a point, which is a pole of the surface and no edge, and for one beyond the part
    /// of a guided loft between two joints of its guides ([`guided_loft`]), which the surface of the part misses.
    pub sections: Vec<Option<PCurve>>,
    /// The side edges at u = 0 and u = 1: per edge its curve, the parameters of the curve at the first and at the last
    /// section, and its curve in the parameter plane of `surface` with the same parameter. Between two sections a line
    /// with the arc length as its parameter; through three and more the v line of the loft surface with v.
    pub rails: [(Curve, f64, f64, PCurve); 2],
    /// The normal of `surface` points against C_r′ × S_v at the reference section r, the first section that is no
    /// point ([`reference_section`]), with C_r′ the derivative of its curve and S_v that of the loft surface of the
    /// pieces: e.g. where that piece runs against its curve. For a part of a guided loft beyond r, the normal of the
    /// surface of the whole guides ([`LoftGuidance::whole`]) there, which the part follows over its range.
    pub normal_reversed: bool,
}

/// A side edge of a [`Lofted`]: its curve, its range and its curve in the parameter plane.
type Rail3 = (Curve, f64, f64, PCurve);

/// The parts of a [`Lofted`] before its orientation is read.
type LoftParts = (Surface, Vec<Option<PCurve>>, [Rail3; 2]);

/// The index of the reference section of a loft: the first section that is no point, where its orientation is read
/// ([`Lofted::normal_reversed`]).
///
/// # Preconditions
/// At least one section is a piece of a curve ([`LoftSurface::new`]).
pub fn reference_section(sections: &[LoftSection]) -> usize {
    sections
        .iter()
        .position(|s| s.as_point().is_none())
        .expect("a loft has a section that is a piece of a curve")
}

/// The surface through `sections` at the nodes `nodes` in v ([`LoftSurface`]), analytic where the loft of two sections
/// is one within `tol`, with the curves of the sections and of the side edges in its parameter plane. Folded only for
/// two sections, where the general surface is ruled, and then:
///
/// - **two lines** whose four ends lie in a plane (the distance of the fourth from the plane of the three others at
///   most `tol`, the third off the line of the first two by more): the plane. The surface is the plane quadrilateral
///   as a set of points, whatever monotone maps run along the lines. **A line and a point** off it by more than `tol`
///   likewise: the plane triangle.
/// - **two circles about one axis** turning the same way and at the same angle at the same u (start angles and the
///   shapes of the maps alike after aligning them): the revolution of the line between their starts about the axis,
///   a cylinder or a cone ([`revolve`]), with the deviation of the second circle from that (the offset of its centre
///   from the axis, its tilt times its radius and the difference of the angles times the larger radius) at most `tol`.
///   **A circle and a point** within `tol` of its axis, off its plane: the cone of the line from the start of the
///   circle to the point turned about the axis, whatever monotone map runs along the circle.
/// - **a curve and its translate** by w (a circle, an ellipse or a NURBS curve that is not rational, its translate
///   within `tol` of the curve moved by w), with the same maps within the parameter resolution: the extrusion of the
///   curve along w ([`extrude`]), a plane, a cylinder or an extrusion surface.
/// - everything else: the loft surface. Through three and more sections the interpolation in v is no analytic surface
///   even where all sections lie on one, so nothing is folded.
///
/// # Parameters
/// - `sections`: the pieces of the sections, in their order, at least two; the first or the last may be a point
///   ([`LoftSection::of_point`]).
/// - `nodes`: the parameter v of each section, ascending.
/// - `tol`: the distance within which a fold counts as the same surface, in model units: the larger tolerance of the
///   pieces.
///
/// # Returns
/// The surface with the curves of the sections and of the side edges, and its orientation.
///
/// # Preconditions
/// Those of [`LoftBlend::new`] and [`LoftSurface::new`]; `tol` > 0; the surface is regular at the reference section
/// at u = ½ (where the orientation is read, [`reference_section`]); between two sections the points at u = 0 and at
/// u = 1 of the first and of the last section lie apart.
///
/// # Errors
/// [`SolveError::NotConverged`] if the fit of the piece of a section under a cubic map does not converge.
///
/// # Cost
/// The weights of the blend ([`LoftBlend::new`]), O(1) per fold tried, the first derivatives of the loft surface once
/// and a fit per section under a cubic map.
///
/// # Examples
/// ```
/// use pm_geometric_algorithms::loft;
/// use pm_geometry::{Curve, Line, LoftSection, SectionMap, Surface};
/// use pm_numerics::Vec3;
///
/// // Two parallel segments one above the other: the loft is the plane strip between them.
/// let piece = |z: f64| {
///     let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X));
///     LoftSection::new(line, SectionMap::Affine { t_start: 0.0, t_end: 2.0 })
/// };
/// let lofted = loft(&[piece(0.0), piece(1.0)], &[0.0, 1.0], 1e-6).expect("no fit");
/// assert!(matches!(lofted.surface, Surface::Plane(_)));
/// ```
pub fn loft(sections: &[LoftSection], nodes: &[f64], tol: f64) -> Result<Lofted, SolveError> {
    assert!(
        compare_exact(tol, 0.0, "a tolerance, whose sign is a precondition checked as given") == Ordering::Greater,
        "a tolerance is positive, got {tol}"
    );
    let general = Arc::new(LoftSurface::new(sections.to_vec(), LoftBlend::new(nodes)));
    let folded = match sections {
        [a, b] => fold(a, b, tol),
        _ => None,
    };
    let (surface, pcurves, rails) = match folded {
        Some(parts) => parts,
        None => loft_parts(&general)?,
    };
    let r = reference_section(sections);
    let normal_reversed = reversed_at(
        &sections[r],
        general.derivatives(0.5, nodes[r], 1).at(0, 1),
        &surface,
        pcurves[r]
            .as_ref()
            .expect("the reference section is a piece of a curve"),
    );
    Ok(Lofted {
        surface,
        sections: pcurves,
        rails,
        normal_reversed,
    })
}

/// The loft surface through `sections` at the nodes `nodes` moved onto the guides of `guidance`
/// ([`GuidedLoftSurface`]), with the curves of the sections and of the side edges in its parameter plane: the sections
/// as for the loft ([`loft`]); a side edge along a guide of one curve between two sections that curve itself, whose
/// parameter runs in proportion to v, with the line u = 0 or 1 as its curve in the plane; a side edge at a kept vertex
/// that of the loft, on which the surface stays; every other side edge, along a guide of several pieces,
/// through three and more sections or at an end the guides move, the v line of
/// the surface, which no single curve of the geometry is.
///
/// Folded only into a plane ([`guided_plane`]), and only where no guide runs alone on a piece of its chain
/// ([`pm_geometry::LoftGuide::alone`], a part of a loft between two joints of its guides, whose parts share one
/// parameter plane): two segments in one plane within `tol`, each end along a guide of one curve in that plane or
/// kept, are the strip of the plane between them, bounded by the guides. The map that moves the
/// loft onto its guides keeps the normal of their plane and maps the plane to itself, so the guided surface is that
/// plane strip, which a boolean meets as a plane (two such lofts side by side share their plane, which as two
/// procedural surfaces no intersection separates). No other analytic surface: a guide moves a cylinder or a cone off
/// itself.
///
/// The surface of a part between two joints holds only the sections whose nodes lie in its range: beyond it the piece
/// alone runs on along its own curve, away from the chain, and moves the loft off the sections there. Their curves in
/// the parameter plane are empty, and the orientation is read on the surface of the whole guides
/// ([`LoftGuidance::whole`]), which the part follows over its range, where the part does not hold the first section.
///
/// # Parameters
/// - `sections`: the pieces of the sections, in their order, at least two.
/// - `nodes`: the parameter v of each section, ascending.
/// - `guidance`: what the piece follows; every guide with one parameter per section.
/// - `ends`: what the ends at u = 0 and u = 1 run along ([`GuidedEnd`]).
/// - `range`: the range of v the surface is made for: from the first node to the last, or the part between two
///   joints of the guides ([`LoftGuidance::joints`]), over which every guide runs on the piece it follows alone.
/// - `tol`: the distance within which the four ends of two segments count as lying in one plane, in model units: the
///   larger tolerance of the pieces, as for [`loft`].
///
/// # Returns
/// The surface with the curves of the sections and of the side edges, and its orientation.
///
/// # Preconditions
/// Those of [`loft`] and of [`GuidedLoftSurface::new`]; the parameters of a guide differ at the first and the last
/// section; an end along a guide meets it at every section; `range` lies within the first and the last node, and it
/// reaches both where no guide runs alone on a piece of its chain.
///
/// # Errors
/// [`SolveError::NotConverged`] if the fit of the piece of a section in `range` under a cubic map does not converge,
/// or, for a part beyond the first section, that of the first section on the surface of the whole guides.
///
/// # Cost
/// The weights of the blend, the runs of the guides, the first derivatives of the surface once and a fit per section
/// in `range` under a cubic map; for a part beyond the first section the surface of the whole guides and one more fit.
///
/// # Examples
/// ```
/// use pm_geometric_algorithms::{GuidedEnd, guided_loft};
/// use pm_geometry::{
///     Circle, Curve, CurveChain, Frame, Line, LoftAnchor, LoftGuidance, LoftGuide, LoftSection, SectionMap, StretchMap,
///     Surface,
/// };
/// use pm_numerics::{Range, Vec3};
/// use std::f64::consts::PI;
///
/// // Two segments one above the other, the start guided along a half circle that bulges out of their plane, the end
/// // kept: the side edges are the guide and the line of the loft.
/// let piece = |z: f64| {
///     let line = Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X));
///     LoftSection::new(line, SectionMap::Affine { t_start: 0.0, t_end: 2.0 })
/// };
/// let frame = Frame::new(Vec3::new(0.0, 0.0, 0.5), Vec3::X, Vec3::Z).expect("a frame");
/// let bulge = Curve::Circle(Circle::new(frame, 0.5));
/// let chain = CurveChain::single(bulge.clone(), PI, 2.0 * PI);
/// let guide = LoftGuide { chain, parameters: vec![PI, 2.0 * PI], alone: None };
/// let kept = LoftAnchor::Kept(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 1.0)]);
/// let guidance = LoftGuidance::Span {
///     anchors: vec![LoftAnchor::Guide(guide), kept],
///     normals: vec![Vec3::Z, Vec3::Z],
///     between: [0, 1],
///     fractions: [0.0, 1.0],
///     map: StretchMap::Affine,
/// };
/// let ends = [GuidedEnd::Guide(0), GuidedEnd::Kept];
/// let whole = Range::new(0.0, 1.0);
/// let lofted = guided_loft(&[piece(0.0), piece(1.0)], &[0.0, 1.0], guidance, ends, whole, 1e-6).expect("no fit");
/// assert!(matches!(lofted.surface, Surface::GuidedLoft(_)));
/// assert_eq!(lofted.rails[0].0, bulge);
/// assert!(matches!(lofted.rails[1].0, Curve::Line(_)));
/// ```
pub fn guided_loft(
    sections: &[LoftSection],
    nodes: &[f64],
    guidance: LoftGuidance,
    ends: [GuidedEnd; 2],
    range: Range,
    tol: f64,
) -> Result<Lofted, SolveError> {
    assert!(
        compare_exact(tol, 0.0, "a tolerance, whose sign is a precondition checked as given") == Ordering::Greater,
        "a tolerance is positive, got {tol}"
    );
    let loft = Arc::new(LoftSurface::new(sections.to_vec(), LoftBlend::new(nodes)));
    let guided = Arc::new(GuidedLoftSurface::new((*loft).clone(), guidance));
    let guides = guided.guidance().guides();
    let ends = ends.map(|end| match end {
        GuidedEnd::Guide(k) => Rail::Guide(guides[k]),
        GuidedEnd::Kept => Rail::Kept,
        GuidedEnd::Moved => Rail::Moved,
    });
    // A part of a loft between two joints of its guides stays on its guided surface: the parts beside it share its
    // parameter plane along their common edges.
    let part = guides.iter().any(|g| g.alone.is_some());
    let every = Range::new(nodes[0], nodes[nodes.len() - 1]);
    let within = |v: f64| every.holds(v) == Placement::Within;
    assert!(
        within(range.lo())
            && within(range.hi())
            && (part || (same_parameter(range.lo(), every.lo()) && same_parameter(range.hi(), every.hi()))),
        "the range {range:?} of a guided loft lies within its nodes {nodes:?} and spans them but for a part alone"
    );
    let (surface, pcurves, rails) = match (!part).then(|| guided_plane(sections, ends, tol)).flatten() {
        Some(parts) => parts,
        None => guided_parts(&guided, &loft, ends, range)?,
    };
    // A guided loft has no section that is a point: the first section is empty only beyond the range of a part.
    let normal_reversed = match &pcurves[0] {
        Some(first) => reversed_at(
            &sections[0],
            guided.derivatives(0.5, nodes[0], 1).at(0, 1),
            &surface,
            first,
        ),
        None => {
            let whole = Arc::new(GuidedLoftSurface::new((*loft).clone(), guided.guidance().whole()));
            let on_whole = Surface::GuidedLoft(Arc::clone(&whole));
            let at = Range::new(nodes[0], nodes[0]);
            let first = section_pcurves(&on_whole, &sections[..1], &nodes[..1], at)?;
            reversed_at(
                &sections[0],
                whole.derivatives(0.5, nodes[0], 1).at(0, 1),
                &on_whole,
                first[0].as_ref().expect("the first section lies at its own node"),
            )
        }
    };
    Ok(Lofted {
        surface,
        sections: pcurves,
        rails,
        normal_reversed,
    })
}

/// What an end of a piece of a guided loft runs along ([`guided_loft`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GuidedEnd {
    /// The guide of this index among those of the guidance ([`LoftGuidance::guides`]).
    Guide(usize),
    /// A kept vertex: the side edge of the loft without guides.
    Kept,
    /// Nothing: the guides move the end.
    Moved,
}

/// What an end runs along, with its guide.
#[derive(Clone, Copy)]
enum Rail<'a> {
    /// A guide.
    Guide(&'a LoftGuide),
    /// The side edge of the loft without guides.
    Kept,
    /// The v line of the guided surface.
    Moved,
}

/// The plane strip of a guided loft of two segments in one plane within `tol` whose ends run along guides of one curve
/// in that plane or are kept (`ends`), see [`guided_loft`]: the sections as in the plane of the loft
/// ([`plane_of_lines`]), a side edge along a guide the guide with its curve in the plane, a kept one the segment
/// between the ends of the sections. Empty where the sections are no two segments in one plane, an end moves (the
/// guides move it on a curve of no type of the geometry), or a guide is no single curve or does not lie in the plane
/// within the linear resolution, which its exact curve in the plane needs ([`in_plane`]); a ring has closed
/// sections and is
/// never a strip.
fn guided_plane(sections: &[LoftSection], ends: [Rail<'_>; 2], tol: f64) -> Option<LoftParts> {
    let [a, b] = sections else {
        return None;
    };
    let (Some(Curve::Line(_)), Some(Curve::Line(_))) = (a.curve(), b.curve()) else {
        return None;
    };
    let plane = plane_through(a, b, tol)?;
    let (surface, pcurves, mut rails) = plane_of_lines(a, b, tol)?;
    for (rail, end) in rails.iter_mut().zip(ends) {
        match end {
            Rail::Guide(g) => {
                let (curve, t0, t1) = g.curve()?;
                // Its points move onto the plane by at most the linear resolution, the least tolerance of the edge
                // the rail becomes, which therefore holds the move.
                let (pcurve, _shift) = in_plane(&curve, &plane, t0, t1)?;
                *rail = (curve, t0, t1, pcurve);
            }
            Rail::Kept => {}
            Rail::Moved => return None,
        }
    }
    Some((surface, pcurves, rails))
}

/// The parts of a guided loft surface that is no plane strip, see [`guided_loft`]: the sections in `range` as for the
/// loft ([`section_pcurves`]), a side edge along a guide of one curve between two sections that curve, at a kept vertex
/// that of the loft `loft` under it, every other one the v line of the surface.
///
/// # Errors
/// [`SolveError::NotConverged`] if the fit of the piece of a section in `range` under a cubic map does not converge.
fn guided_parts(
    guided: &Arc<GuidedLoftSurface>,
    loft: &Arc<LoftSurface>,
    ends: [Rail<'_>; 2],
    range: Range,
) -> Result<LoftParts, SolveError> {
    let surface = Surface::GuidedLoft(Arc::clone(guided));
    let sections = loft.sections();
    let nodes = loft.blend().nodes();
    let pcurves = section_pcurves(&surface, sections, nodes, range)?;
    let (v0, vn) = (nodes[0], nodes[nodes.len() - 1]);
    let rails = [0, 1].map(|k| {
        let u = if k == 0 { 0.0 } else { 1.0 };
        let one_curve = match ends[k] {
            Rail::Guide(g) if sections.len() == 2 => Some(g.curve()),
            Rail::Kept => None,
            Rail::Guide(_) | Rail::Moved => Some(None),
        };
        match one_curve {
            None => loft_rail(loft, u),
            Some(Some((curve, t0, t1))) => {
                let rate = (vn - v0) / (t1 - t0);
                let pcurve = PCurve::Line2(Line2::new(Vec2::new(u, v0 - t0 * rate), Vec2::new(0.0, rate)));
                (curve, t0, t1, pcurve)
            }
            Some(None) => {
                let curve = surface
                    .parameter_line(ParameterAxis::V, u)
                    .expect("a guided loft surface has every v line, without a pole");
                (curve, v0, vn, PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::Y)))
            }
        }
    });
    Ok((surface, pcurves, rails))
}

/// Whether the normal of `surface` points against C_r′ × S_v at the reference section r at u = ½, C_r′ the derivative
/// of its curve and `along_v` the derivative S_v of the general surface there ([`Lofted`]).
///
/// # Parameters
/// - `reference`: the piece of the reference section, a piece of a curve.
/// - `along_v`: S_v of the surface the loft defines, at u = ½ on the reference section.
/// - `surface`: the surface the loft is built on, possibly folded.
/// - `pcurve`: the piece of the reference section in the parameter plane of `surface`, with the parameter of its curve.
fn reversed_at(reference: &LoftSection, along_v: Vec3, surface: &Surface, pcurve: &PCurve) -> bool {
    let (Some(curve), Some(map)) = (reference.curve(), reference.map()) else {
        panic!("the reference section of a loft is a piece of a curve");
    };
    let t = map.eval(0.5);
    let swept = curve.derivative(t).cross(along_v);
    let uv = pcurve.eval(t);
    is_reversed(surface.normal(uv.x, uv.y), swept)
}

/// Per section the line v = vⱼ on `surface` with the parameter of its curve: exact under an affine map and fitted
/// under a cubic one, whose inverse has no closed form; empty for a point, a pole of the surface, and for a section
/// whose node lies outside `range` ([`Range::holds`]), which the surface does not hold.
///
/// # Parameters
/// - `surface`: a loft surface, guided or not, through the sections whose nodes lie in `range`.
/// - `sections`: the pieces of the sections.
/// - `nodes`: their nodes.
/// - `range`: the range of v the surface is made for.
///
/// # Errors
/// [`SolveError::NotConverged`] if a fit does not converge.
fn section_pcurves(
    surface: &Surface,
    sections: &[LoftSection],
    nodes: &[f64],
    range: Range,
) -> Result<Vec<Option<PCurve>>, SolveError> {
    let mut pcurves = Vec::with_capacity(nodes.len());
    for (section, &v) in sections.iter().zip(nodes) {
        let held = match range.holds(v) {
            Placement::Within => true,
            Placement::Before | Placement::Beyond => false,
        };
        let (true, Some(curve), Some(&map)) = (held, section.curve(), section.map()) else {
            pcurves.push(None);
            continue;
        };
        let pcurve = if map.is_affine() {
            let secant = map.t_end() - map.t_start();
            PCurve::Line2(Line2::new(
                Vec2::new(-map.t_start() / secant, v),
                Vec2::new(1.0 / secant, 0.0),
            ))
        } else {
            let image = map.image(0.0, 1.0);
            let breaks = curve.spans(image.lo(), image.hi());
            surface
                .fit_pcurve(breaks, None, |t| Ok(Vec2::new(map.inverse(t), v)))?
                .0
        };
        pcurves.push(Some(pcurve));
    }
    Ok(pcurves)
}

/// The parts of the loft surface itself: per section the line v = vⱼ with the parameter of its curve
/// ([`section_pcurves`]); the side edges as lines between two sections, as the v lines of the surface through more.
fn loft_parts(general: &Arc<LoftSurface>) -> Result<LoftParts, SolveError> {
    let surface = Surface::Loft(Arc::clone(general));
    let nodes = general.blend().nodes();
    let every = Range::new(nodes[0], nodes[nodes.len() - 1]);
    let pcurves = section_pcurves(&surface, general.sections(), nodes, every)?;
    Ok((surface, pcurves, [loft_rail(general, 0.0), loft_rail(general, 1.0)]))
}

/// The side edge of the loft surface `general` at the end `u` of its pieces: between two sections the segment between
/// their points there, its line in the parameter plane run by length; through more the v line of the surface. Its
/// line in the parameter plane holds on a guided surface over the same loft too, which keeps a kept vertex where the
/// loft has it ([`guided_loft`]).
fn loft_rail(general: &LoftSurface, u: f64) -> Rail3 {
    let nodes = general.blend().nodes();
    let (v0, vn) = (nodes[0], nodes[nodes.len() - 1]);
    match general.sections() {
        [a, b] => {
            let (line, length) = side_line(a, b, u);
            let pcurve = PCurve::Line2(Line2::new(Vec2::new(u, v0), Vec2::new(0.0, (vn - v0) / length)));
            (Curve::Line(line), 0.0, length, pcurve)
        }
        _ => {
            let curve = general
                .parameter_line(ParameterAxis::V, u)
                .expect("a loft surface has every v line, without a pole");
            (curve, v0, vn, PCurve::Line2(Line2::new(Vec2::new(u, 0.0), Vec2::Y)))
        }
    }
}

/// The line from the point of the section `a` at the end `u` of its piece to that of `b`, and its length.
///
/// # Preconditions
/// The two points lie apart.
fn side_line(a: &LoftSection, b: &LoftSection, u: f64) -> (Line, f64) {
    Line::from_to(a.point(u), b.point(u))
        .expect("the points of the sections at an end of u lie apart, the precondition")
}

/// The analytic surface of the loft of two sections, see [`loft`]; empty where it is none.
fn fold(a: &LoftSection, b: &LoftSection, tol: f64) -> Option<LoftParts> {
    match (a.curve(), b.curve()) {
        (Some(Curve::Line(_)), Some(Curve::Line(_)) | None) | (None, Some(Curve::Line(_))) => plane_of_lines(a, b, tol),
        (Some(Curve::Circle(x)), Some(Curve::Circle(y))) => coaxial(a, x, b, y, tol).or_else(|| translated(a, b, tol)),
        (Some(Curve::Circle(_)), None) | (None, Some(Curve::Circle(_))) => cone_to_point(a, b, tol),
        (Some(_), Some(_)) => translated(a, b, tol),
        (Some(_), None) | (None, Some(_)) | (None, None) => None,
    }
}

/// True if `value` is at most `tol`: a deviation within the tolerance of a fold.
fn within(value: f64, tol: f64) -> bool {
    match classify(value, tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// The plane of two sections, each a line or a point and not both points, whose ends lie in it within `tol`, see
/// [`loft`]: the frame at the start of the first line with x along it ([`plane_through`]), every edge the projection
/// of its line onto the plane with its parameter; a point has no edge.
fn plane_of_lines(a: &LoftSection, b: &LoftSection, tol: f64) -> Option<LoftParts> {
    let plane = plane_through(a, b, tol)?;
    let on_plane = |s: &LoftSection| match s.curve() {
        Some(Curve::Line(line)) => Some(plane.line_on_plane(line)),
        _ => None,
    };
    let side = |u: f64| {
        let (line, length) = side_line(a, b, u);
        (Curve::Line(line), 0.0, length, plane.line_on_plane(&line))
    };
    Some((
        Surface::Plane(plane),
        vec![on_plane(a), on_plane(b)],
        [side(0.0), side(1.0)],
    ))
}

/// The plane in which the four ends of two sections lie within `tol`, the ends of a section that is a point both that
/// point: the frame at the start of the first piece of a curve with x along it and z along the normal of its ends and
/// the start of the other section; empty where that start lies on the line of the first two ends within `tol` (the
/// three span no plane) or the end of the other section off their plane by more.
fn plane_through(a: &LoftSection, b: &LoftSection, tol: f64) -> Option<Plane> {
    let (a, b) = if a.as_point().is_none() { (a, b) } else { (b, a) };
    let (p00, p01, p10, p11) = (a.point(0.0), a.point(1.0), b.point(0.0), b.point(1.0));
    let along = p01 - p00;
    let normal = along.cross(p10 - p00);
    // The distance of the third end from the line of the first two: within the tolerance the three span no plane.
    if within(normal.length() / along.length(), tol) {
        return None;
    }
    let frame = Frame::new(p00, normal, along).expect("the normal is perpendicular to the first piece");
    within((p11 - p00).dot(frame.z()).abs(), tol).then(|| Plane::new(frame))
}

/// The translation w with which `b` is `a` moved within `tol` (see [`loft`]): the same type, and the deviation of the
/// curve of `b` from that of `a` moved by w bounded over every parameter: for conics by their axes times their radii,
/// for NURBS curves with the same knots and weights by their control points, whose hull holds the curve.
fn translation(a: &Curve, b: &Curve, tol: f64) -> Option<Vec3> {
    let (w, deviation) = match (a, b) {
        (Curve::Circle(x), Curve::Circle(y)) => {
            let (f, g) = (x.frame(), y.frame());
            let d =
                (g.x() * y.radius() - f.x() * x.radius()).length() + (g.y() * y.radius() - f.y() * x.radius()).length();
            (g.origin() - f.origin(), d)
        }
        (Curve::Ellipse(x), Curve::Ellipse(y)) => {
            let (f, g) = (x.frame(), y.frame());
            let d = (g.x() * y.major() - f.x() * x.major()).length() + (g.y() * y.minor() - f.y() * x.minor()).length();
            (g.origin() - f.origin(), d)
        }
        (Curve::Nurbs(x), Curve::Nurbs(y)) => {
            let same = equal_exact(
                &**x.knots(),
                &**y.knots(),
                "the knots of two curves as given: a translate shares them",
            ) && x.weights().is_empty()
                && y.weights().is_empty()
                && equal_exact(&x.winding(), &y.winding(), "the windings of two curves as given");
            if !same {
                return None;
            }
            let w = y.points()[0] - x.points()[0];
            let d = x
                .points()
                .iter()
                .zip(y.points())
                .map(|(&p, &q)| (q - w - p).length())
                .fold(0.0, |m: f64, d| {
                    larger_exact(m, d, "deviations of control points, the largest of which bounds them")
                });
            (w, d)
        }
        _ => return None,
    };
    within(deviation, tol).then_some(w)
}

/// The extrusion of the first piece along the translation that gives the second (see [`loft`]), with the same maps.
fn translated(a: &LoftSection, b: &LoftSection, tol: f64) -> Option<LoftParts> {
    let (Some(curve), Some(map), Some(other), Some(other_map)) = (a.curve(), a.map(), b.curve(), b.map()) else {
        return None;
    };
    if !map.same_as(other_map) {
        return None;
    }
    let w = translation(curve, other, tol)?;
    // A conic moved within its own plane sweeps no surface: the sections would lie in one plane.
    let plane_normal = match curve {
        Curve::Circle(c) => Some(c.frame().z()),
        Curve::Ellipse(e) => Some(e.frame().z()),
        _ => None,
    };
    if plane_normal.is_some_and(|z| within(w.dot(z).abs(), tol)) {
        return None;
    }
    let extruded = extrude(curve, w, tol);
    let direction = w.normalized().expect("a translation out of the plane is not zero");
    let side = |t: f64| {
        let line = Line::new(curve.eval(t), direction);
        (Curve::Line(line), 0.0, w.length(), extruded.side(t))
    };
    let (t0, t1) = (map.t_start(), map.t_end());
    Some((
        extruded.surface.clone(),
        vec![Some(extruded.start.clone()), Some(extruded.end.clone())],
        [side(t0), side(t1)],
    ))
}

/// The sense in which a piece of a circle under `map` turns about the z axis of its frame as u grows: 1 or −1.
fn turn_sense(map: &SectionMap) -> f64 {
    if map.is_increasing() { 1.0 } else { -1.0 }
}

/// The line between the points of two sections at u = 0 turned about the axis of `circle`, a section of the two or the
/// circle of one, by the angle and in the sense of its piece under `map` ([`revolve`]), with the side edges at u = 0
/// and u = 1. Empty where [`revolve`] is.
fn revolved_between(
    a: &LoftSection,
    b: &LoftSection,
    circle: &Circle,
    map: &SectionMap,
    tol: f64,
) -> Option<(Revolved, [Rail3; 2])> {
    let sense = turn_sense(map);
    let axis = Line::new(circle.frame().origin(), circle.frame().z() * sense);
    let (line, length) = side_line(a, b, 0.0);
    let generator = Curve::Line(line);
    // A whole turn a rounding beyond is a whole turn.
    let turn = smaller_exact(
        (map.t_end() - map.t_start()) * sense,
        TAU,
        "an angle of a piece and the whole turn; a tie changes nothing",
    );
    let revolved = revolve(&generator, 0.0, length, &axis, turn, tol)?;
    let (far, far_length) = side_line(a, b, 1.0);
    let rails = [
        (generator, 0.0, length, revolved.start.clone()),
        (Curve::Line(far), 0.0, far_length, revolved.end.clone()),
    ];
    Some((revolved, rails))
}

/// The circle through the point at `at` of the line that sweeps `revolved` ([`revolved_between`]), as the edge of the
/// piece under `map`: a line of constant v, its angle u from the start of the piece in the sense of the turn.
fn circle_on(revolved: &Revolved, map: &SectionMap, at: f64) -> PCurve {
    let sense = turn_sense(map);
    let v = revolved.start.eval(at).y;
    PCurve::Line2(Line2::new(Vec2::new(-sense * map.t_start(), v), Vec2::new(sense, 0.0)))
}

/// The revolution of the line between the starts of two circular pieces about the axis of the first (see [`loft`]):
/// each circle a line of constant v on the cylinder or cone, its angle u from the start of its piece in the sense of
/// the turn.
fn coaxial(a: &LoftSection, x: &Circle, b: &LoftSection, y: &Circle, tol: f64) -> Option<LoftParts> {
    let (Some(map_a), Some(map_b)) = (a.map(), b.map()) else {
        return None;
    };
    let (sa, sb) = (turn_sense(map_a), turn_sense(map_b));
    // The axes about which the pieces turn as u grows.
    let (ea, eb) = (x.frame().z() * sa, y.frame().z() * sb);
    if compare_exact(
        ea.dot(eb),
        0.0,
        "unit axes of two circles, whose sense the test of their tilt bounds below",
    ) != Ordering::Greater
    {
        return None;
    }
    let (oa, ob) = (x.frame().origin(), y.frame().origin());
    let offset = (ob - oa).perpendicular_to(ea).length();
    let tilt = ea.cross(eb).length() * y.radius();
    let (pa, pb) = (a.point(0.0), b.point(0.0));
    let (qa, qb) = ((pa - oa).perpendicular_to(ea), (pb - ob).perpendicular_to(ea));
    let start = atan2(qa.cross(qb).dot(ea), qa.dot(qb)).abs();
    // The shapes of the turns along u: the angle a cubic map reaches over [0, 1] and its slopes at the ends, each in
    // the sense of the turn.
    let shape = |map: &SectionMap, sense: f64| {
        let (m0, m1) = map.slopes();
        ((map.t_end() - map.t_start()) * sense, m0 * sense, m1 * sense)
    };
    let ((da, ma0, ma1), (db, mb0, mb1)) = (shape(map_a, sa), shape(map_b, sb));
    let angle = start + (da - db).abs() + HERMITE_SLOPE_REACH * ((ma0 - mb0).abs() + (ma1 - mb1).abs());
    let radius = larger_exact(
        x.radius(),
        y.radius(),
        "the radii of two circles, the larger of which is the lever",
    );
    if !within(offset + tilt + angle * radius, tol) {
        return None;
    }
    let (revolved, rails) = revolved_between(a, b, x, map_a, tol)?;
    if matches!(revolved.surface, Surface::Plane(_)) {
        // The sections lie in one plane: no cylinder or cone between them.
        return None;
    }
    let length = rails[0].2;
    let circles = [(map_a, 0.0), (map_b, length)].map(|(map, at)| Some(circle_on(&revolved, map, at)));
    Some((revolved.surface, circles.to_vec(), rails))
}

/// The cone of a circular piece and a point within `tol` of the axis of its circle (see [`loft`]): the line from the
/// point of the first section at u = 0 to that of the last, one end the start of the piece and the other the point,
/// turned about the axis in the sense of the piece by its angle ([`revolve`]). The circle is a line of constant v on
/// the cone, its angle u from the start of its piece in the sense of the turn, and the point its apex. Empty where the
/// sections are no circle and a point, the point lies off the axis by more than `tol`, or in the plane of the circle,
/// where the turn sweeps a plane.
fn cone_to_point(a: &LoftSection, b: &LoftSection, tol: f64) -> Option<LoftParts> {
    let (piece, apex, first) = match (a.as_point(), b.as_point()) {
        (None, Some(apex)) => (a, apex, true),
        (Some(apex), None) => (b, apex, false),
        (None, None) | (Some(_), Some(_)) => return None,
    };
    let (Some(Curve::Circle(circle)), Some(map)) = (piece.curve(), piece.map()) else {
        return None;
    };
    let axis = circle.frame().z() * turn_sense(map);
    let centre = circle.frame().origin();
    if !within((apex - centre).perpendicular_to(axis).length(), tol) {
        return None;
    }
    let (revolved, rails) = revolved_between(a, b, circle, map, tol)?;
    if !matches!(revolved.surface, Surface::Cone(_)) {
        // The point lies in the plane of the circle: no cone between them.
        return None;
    }
    let sections = if first {
        vec![Some(circle_on(&revolved, map, 0.0)), None]
    } else {
        vec![None, Some(circle_on(&revolved, map, rails[0].2))]
    };
    Some((revolved.surface, sections, rails))
}

/// See [`crate::GeometricAlgorithmsCurve::extrude`]. A line gives a plane through it. A circle gives a cylinder on its
/// own frame (u is its parameter) if the vector deviates from its axis by at most `tol` over the height (|vector ×
/// z| ≤ `tol`, the lateral offset of the top rim); an ellipse likewise, with the radius (a + b) / 2, if in addition
/// its deviation from that circle, (a − b) / 2, keeps the sum within `tol`. Everything else is an extrusion surface
/// along the unit vector. Whether the normal is reversed is read at t = 0 from the surface built.
pub(crate) fn extrude(curve: &Curve, vector: Vec3, tol: f64) -> Extruded {
    assert!(
        compare_exact(tol, 0.0, "a tolerance, whose sign is a precondition checked as given") == Ordering::Greater,
        "a tolerance is positive, got {tol}"
    );
    let Some(direction) = vector.normalized() else {
        panic!("a curve is extruded along a vector that is not zero");
    };
    let height = vector.length();
    let extruded = match curve {
        Curve::Line(line) => extrude_line(line, vector, direction),
        Curve::Circle(circle) => {
            let frame = circle.frame();
            // The lateral offset of the top rim against the tolerance: within it the circle sweeps the cylinder.
            match classify(vector.cross(frame.z()).length(), tol) {
                Comparison::Less | Comparison::Within => along_axis(frame, circle.radius(), vector, direction),
                Comparison::Greater => swept(curve, direction, height),
            }
        }
        Curve::Ellipse(ellipse) => {
            let frame = ellipse.frame();
            let lateral = vector.cross(frame.z()).length();
            let roundness = (ellipse.major() - ellipse.minor()) / 2.0;
            // The lateral offset and the deviation from the round circle together against the tolerance: within it
            // the ellipse sweeps the cylinder.
            match classify(lateral + roundness, tol) {
                Comparison::Less | Comparison::Within => {
                    along_axis(frame, (ellipse.major() + ellipse.minor()) / 2.0, vector, direction)
                }
                Comparison::Greater => swept(curve, direction, height),
            }
        }
        Curve::Nurbs(_) | Curve::Surface(_) => swept(curve, direction, height),
    };
    let (surface, start, end, side_direction) = extruded;
    // The normal of an extrusion surface is curve′ × direction by its construction; that of a plane or a cylinder is
    // read at the start of the curve, where it is regular.
    let normal_reversed = match &surface {
        Surface::Extrusion(_) => false,
        _ => {
            let uv = start.eval(0.0);
            is_reversed(surface.normal(uv.x, uv.y), curve.derivative(0.0).cross(vector))
        }
    };
    Extruded {
        surface,
        start,
        end,
        normal_reversed,
        side_direction,
        direction,
    }
}

/// True if the normal `normal` of a swept surface points against `swept`, the normal the sweep gives it at the same
/// point (the tangent of the curve times the velocity of the sweep). The surface is built on the curve and along the
/// sweep, so the two are parallel or opposite and their dot product is ±|swept|, not zero: its sign is exact.
fn is_reversed(normal: Vec3, swept: Vec3) -> bool {
    compare_exact(
        normal.dot(swept),
        0.0,
        "the normal of a swept surface against the normal of the sweep, parallel or opposite by construction",
    ) == Ordering::Less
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
    let moved = Line::new(line.origin() + vector, line.direction());
    let local = frame.local_vector(direction);
    let side = local.xy();
    // Both lines lie in the plane by its construction (its origin on the line, its x along it, the vector in it):
    // their conversion moves no point.
    (
        Surface::Plane(plane),
        plane.line_on_plane(line),
        plane.line_on_plane(&moved),
        side,
    )
}

/// A circle (or a nearly round ellipse) along its axis sweeps the cylinder on its frame: u is its parameter, v runs
/// along z up to vector · z at the top rim.
fn along_axis(frame: &Frame, radius: f64, vector: Vec3, direction: Vec3) -> Parts {
    let cylinder = pm_geometry::Cylinder::new(*frame, radius);
    let rim = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::X));
    let side = Vec2::new(0.0, direction.dot(frame.z()));
    (Surface::Cylinder(cylinder), rim(0.0), rim(vector.dot(frame.z())), side)
}

/// The extrusion surface along the unit direction: u the parameter of the curve, v the arc length along it.
fn swept(curve: &Curve, direction: Vec3, height: f64) -> Parts {
    let surface = Surface::Extrusion(Arc::new(ExtrusionSurface::new(curve.clone(), direction)));
    let rim = |v: f64| PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::X));
    (surface, rim(0.0), rim(height), Vec2::Y)
}

/// The frame of `axis` with z along it and x towards the half plane of the curve over [t0, t1]: the direction from the
/// axis to the point of the curve farthest from it among its ends and its middle, the first of equally far ones. Empty
/// where all three lie on the axis.
fn meridian_frame(curve: &Curve, (t0, t1): (f64, f64), axis: &Line) -> Option<Frame> {
    let (a, o) = (axis.direction(), axis.origin());
    let farthest = [t0, (t0 + t1) / 2.0, t1]
        .into_iter()
        .map(|t| (curve.eval(t) - o).perpendicular_to(a))
        .fold(Vec3::ZERO, |best, d| {
            let farther = compare_exact(
                d.length(),
                best.length(),
                "distances of candidates from the axis, the farthest of which wins; a tie keeps the first",
            ) == Ordering::Greater;
            if farther { d } else { best }
        });
    Frame::new(o, a, farthest)
}

/// See [`crate::GeometricAlgorithmsCurve::is_meridian`]: the deviation of the curve from the plane through the axis
/// and its point farthest from it among its ends and its middle, against `tol`: of both ends for a line, which may
/// instead run across the axis (its height changes by at most `tol`); of the centre and of the normal times the radius
/// for a circle; of the control points of the piece for a NURBS curve. Every other curve lies in no such plane here.
pub(crate) fn is_meridian(curve: &Curve, t0: f64, t1: f64, axis: &Line, tol: f64) -> bool {
    let Some(frame) = meridian_frame(curve, (t0, t1), axis) else {
        return false;
    };
    // The distance from the plane through the axis and the farthest point against the tolerance: within it a point lies
    // in that plane.
    let on = |p: Vec3| match classify(frame.local(p).y, tol) {
        Comparison::Within => true,
        Comparison::Less | Comparison::Greater => false,
    };
    match curve {
        Curve::Line(line) => {
            // The change of the height along the line against the tolerance: within it the line runs across the axis.
            let across = classify(line.direction().dot(axis.direction()) * (t1 - t0), tol) == Comparison::Within;
            across || (on(line.eval(t0)) && on(line.eval(t1)))
        }
        Curve::Circle(circle) => {
            // The angle of the normal of the circle against the normal of the plane, times its radius, against the
            // tolerance: within it, and with its centre on the plane, the circle lies in it.
            let tilted = circle.frame().z().cross(frame.y()).length() * circle.radius();
            classify(tilted, tol) == Comparison::Within && on(circle.frame().origin())
        }
        Curve::Nurbs(nurbs) => nurbs
            .piece(t0, t1)
            .is_ok_and(|piece| piece.points().iter().all(|&p| on(p))),
        Curve::Ellipse(_) | Curve::Surface(_) => false,
    }
}

/// See [`crate::GeometricAlgorithmsCurve::revolve`]. In the frame of the axis with x towards the half plane of the
/// curve ([`meridian_frame`]), a point has the distance ρ from the axis and the height h along it:
///
/// - A line along which ρ changes by at most `tol` sweeps a cylinder, one along which h changes by at most `tol` a
///   plane perpendicular to the axis (with its origin on the axis, so that the circles of the turn are centred at
///   (0, 0)), also where it does not lie in a plane through the axis, any other a cone about its far end, whose apex
///   lies on the axis.
/// - A circle whose centre lies within `tol` of the axis sweeps a sphere, any other a torus with the signed distance
///   of the centre as its major radius: a ring, or a lemon or apple where the circle crosses the axis.
/// - A NURBS curve, rational or not, sweeps its NURBS surface of revolution ([`NurbsSurface::revolution`]) within
///   [`FIT_ACCURACY`], of its piece over the range, an end within `tol` of the axis moved onto it, so that the surface
///   has its pole there ([`revolve_nurbs`]).
/// - An ellipse ending on the axis has a fitted meridian with the axis as a pole. Its parameter
///   along the meridian and its turn are the two angles of the original motion.
/// - Everything else (an ellipse off the axis, a curve on a surface) has no analytic turn
///   and no NURBS surface of revolution of its own: empty. Its turn is the sweep surface along a circle about the axis
///   ([`pm_geometry::SweepSurface::along`]), which its caller builds.
///
/// On the cylinder, cone, sphere, torus and the NURBS surface the curve is a line in the parameter plane at u = 0
/// (along v), and its image after the turn the same line moved by the angle in u. On the plane it is the line in the
/// coordinates of the plane, and its image the line turned about (0, 0). Whether the normal is reversed is read in the
/// middle of the range, which lies off the axis.
pub(crate) fn revolve(curve: &Curve, t0: f64, t1: f64, axis: &Line, angle: f64, tol: f64) -> Option<Revolved> {
    assert!(
        compare_exact(tol, 0.0, "a tolerance, whose sign is a precondition checked as given") == Ordering::Greater,
        "a tolerance is positive, got {tol}"
    );
    assert!(
        compare_exact(
            t0,
            t1,
            "the ends of a range, whose order is a precondition checked as given"
        ) == Ordering::Less,
        "a curve is revolved over a range t0 < t1, got [{t0}, {t1}]"
    );
    assert!(
        compare_exact(
            angle,
            0.0,
            "an angle of a turn, whose range is a precondition checked as given"
        ) == Ordering::Greater
            && compare_exact(
                angle,
                TAU,
                "an angle of a turn, whose range is a precondition checked as given"
            ) != Ordering::Greater,
        "a curve is revolved by an angle in (0, 2π], got {angle}"
    );
    let a = axis.direction();
    let o = axis.origin();
    let middle = (t0 + t1) / 2.0;
    let Some(frame) = meridian_frame(curve, (t0, t1), axis) else {
        panic!("a curve revolved about an axis does not lie on the axis");
    };
    let meridian = |p: Vec3| {
        let local = frame.local(p);
        Vec2::new(local.x, local.z)
    };
    let (surface, start, end) = match curve {
        Curve::Line(line) => revolve_line(line, t0, t1, &frame, angle, tol),
        Curve::Circle(circle) => {
            let centre = meridian(circle.frame().origin());
            let x = meridian(circle.frame().origin() + circle.frame().x()) - centre;
            let y = meridian(circle.frame().origin() + circle.frame().y()) - centre;
            // The images of the unit axes of a circle in its own meridian plane: their cross product is ±1.
            let turn = match compare_exact(
                x.cross(y),
                0.0,
                "the cross product of the images of the axes of a circle in its meridian plane, which is ±1",
            ) {
                Ordering::Greater => 1.0,
                Ordering::Less | Ordering::Equal => -1.0,
            };
            let at_middle = atan2(x.y, x.x) + turn * middle;
            let v0 = representative_from(at_middle, -PI, TAU) - turn * middle;
            let start = PCurve::Line2(Line2::new(Vec2::new(0.0, v0), Vec2::new(0.0, turn)));
            let placed =
                Frame::new(frame.origin() + a * centre.y, a, frame.x()).expect("x is perpendicular to the axis");
            // The distance of the centre from the axis against the tolerance: within it the circle sweeps a sphere.
            let surface = match classify(centre.x, tol) {
                Comparison::Within => Surface::Sphere(Sphere::new(placed, circle.radius())),
                Comparison::Less | Comparison::Greater => Surface::Torus(Torus::new(placed, centre.x, circle.radius())),
            };
            let end = start.shifted(Vec2::new(angle, 0.0));
            (surface, start, end)
        }
        Curve::Nurbs(nurbs) => revolve_nurbs(nurbs, t0, t1, &frame, angle, tol)?,
        Curve::Ellipse(ellipse) => {
            let surface = ellipse.revolution_at_axis(Range::new(t0, t1), &frame, angle, tol)?;
            revolution_rims(surface, angle)
        }
        Curve::Surface(_) => return None,
    };
    let p = curve.eval(middle);
    let swept = curve.derivative(middle).cross(a.cross(p - o));
    let uv = start.eval(middle);
    let normal_reversed = is_reversed(surface.normal(uv.x, uv.y), swept);
    Some(Revolved {
        surface,
        start,
        end,
        normal_reversed,
    })
}

/// The NURBS surface the NURBS curve `curve` sweeps over [t0, t1] turning about the z axis of `frame`
/// by `angle` ([`NurbsSurface::revolution`], within [`FIT_ACCURACY`]), with the rims of its turn; u is the angle and v
/// the parameter of the curve, so the curve is the line u = 0 with its own parameter. Over a whole period of a
/// periodic curve (a ring edge), the curve itself: the surface is periodic in v as the curve is, and closes without a
/// rim along v. Over any other range the piece of the curve over the range ([`NurbsCurve::piece`]), with a pole at an
/// end within `tol` of the axis. Empty where the piece or the surface is not regular.
///
/// # Cost
/// The piece of the curve and the surface of revolution with its check of regularity.
fn revolve_nurbs(
    curve: &NurbsCurve,
    t0: f64,
    t1: f64,
    frame: &Frame,
    angle: f64,
    tol: f64,
) -> Option<(Surface, PCurve, PCurve)> {
    let whole_period = curve.period().is_some_and(|period| same_parameter(t1 - t0, period));
    let profile = if whole_period {
        curve.clone()
    } else {
        curve.piece(t0, t1).ok()?
    };
    let surface = NurbsSurface::revolution(&profile, frame, angle, FIT_ACCURACY, tol).ok()?;
    Some(revolution_rims(surface, angle))
}

/// A tensor product turn has u equal to the angle and v equal to the parameter of the meridian.
fn revolution_rims(surface: NurbsSurface, angle: f64) -> (Surface, PCurve, PCurve) {
    let start = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y));
    let end = start.shifted(Vec2::new(angle, 0.0));
    (Surface::Nurbs(Arc::new(surface)), start, end)
}

/// The surface, the start and the end of a line revolved in `frame` (origin and z on the axis, x towards the half
/// plane of the line), see [`revolve`].
fn revolve_line(line: &Line, t0: f64, t1: f64, frame: &Frame, angle: f64, tol: f64) -> (Surface, PCurve, PCurve) {
    let a = frame.z();
    let d = frame.local_vector(line.direction());
    let (d_rho, d_h) = (d.x, d.z);
    let length = t1 - t0;
    let local = |t: f64| frame.local(line.eval(t));
    let shifted = |start: &PCurve| start.shifted(Vec2::new(angle, 0.0));
    // How far the distance from the axis and the height change over the line, against the tolerance: within it the
    // line sweeps a cylinder or a plane.
    if classify(d_rho * length, tol) == Comparison::Within {
        let radius = local((t0 + t1) / 2.0).x;
        let cylinder = Cylinder::new(*frame, radius);
        let start = PCurve::Line2(Line2::new(Vec2::new(0.0, local(0.0).z), Vec2::new(0.0, d_h)));
        let end = shifted(&start);
        return (Surface::Cylinder(cylinder), start, end);
    }
    if classify(d_h * length, tol) == Comparison::Within {
        let height = local((t0 + t1) / 2.0).z;
        let plane =
            Plane::new(Frame::new(frame.origin() + a * height, a, frame.x()).expect("x is perpendicular to the axis"));
        let (s, c) = sin_cos(angle);
        let turned = |p: Vec2| Vec2::new(c * p.x - s * p.y, s * p.x + c * p.y);
        // The line in the coordinates of the plane, also off the plane through the axis.
        let PCurve::Line2(on) = plane.line_on_plane(line) else {
            unreachable!("a line on a plane is a line in its coordinates")
        };
        let (origin, direction) = (on.origin(), on.direction());
        let start = PCurve::Line2(Line2::new(origin, direction));
        let end = PCurve::Line2(Line2::new(turned(origin), turned(direction)));
        return (Surface::Plane(plane), start, end);
    }
    // The cone about the end farther from the axis, so that its radius there is positive.
    // Neither the distance from the axis nor the height is constant along the line beyond the tolerance (decided
    // above): the ends lie at different distances, and d_rho and d_h are not zero, so their signs are exact.
    let far = match compare_exact(
        local(t0).x,
        local(t1).x,
        "distances of the ends from the axis, which differ by more than the tolerance (no cylinder)",
    ) {
        Ordering::Greater | Ordering::Equal => t0,
        Ordering::Less => t1,
    };
    let rho_sign = match compare_exact(
        d_rho,
        0.0,
        "a change of the distance from the axis, not zero (no cylinder)",
    ) {
        Ordering::Greater => 1.0,
        Ordering::Less | Ordering::Equal => -1.0,
    };
    let z = match compare_exact(
        d_rho * d_h,
        0.0,
        "changes of distance and height, neither zero (no cylinder or plane)",
    ) {
        Ordering::Greater => a,
        Ordering::Less | Ordering::Equal => -a,
    };
    let apex_side = Frame::from_axes(frame.origin() + a * local(far).z, frame.x(), frame.y(), z);
    let half_angle = atan2(d_rho.abs(), d_h.abs());
    let cone = Cone::new(apex_side, local(far).x, half_angle);
    let start = PCurve::Line2(Line2::new(Vec2::new(0.0, -far * rho_sign), Vec2::new(0.0, rho_sign)));
    let end = shifted(&start);
    (Surface::Cone(cone), start, end)
}

/// See [`crate::GeometricAlgorithmsCurve::on_plane`]: the curve as [`in_plane`] converts it, which its precondition
/// says it does.
pub(crate) fn on_plane(curve: &Curve, plane: &Plane, t0: f64, t1: f64) -> (PCurve, f64) {
    let Some(on) = in_plane(curve, plane, t0, t1) else {
        panic!(
            "the curve does not lie provably in the plane within the linear resolution over [{t0}, {t1}]: {curve:?}"
        );
    };
    on
}

/// The curve in the coordinates of the plane, see [`on_plane`], without the check of its precondition.
fn converted(curve: &Curve, plane: &Plane) -> PCurve {
    match curve {
        Curve::Line(line) => plane.line_on_plane(line),
        Curve::Circle(circle) => {
            PCurve::Circle2(Circle2::new(circle.frame().frame2_in(plane.frame()), circle.radius()))
        }
        Curve::Ellipse(ellipse) => PCurve::Ellipse2(Ellipse2::new(
            ellipse.frame().frame2_in(plane.frame()),
            ellipse.major(),
            ellipse.minor(),
        )),
        Curve::Nurbs(n) => {
            let points = n.points().iter().map(|&p| plane.uv_of(p, Vec2::ZERO)).collect();
            let image = NurbsCurve2::wound(
                Arc::clone(n.knots()),
                points,
                n.weights().to_vec(),
                plane.frame().local_vector(n.winding()).xy(),
            )
            .expect("the image of a regular curve in its own plane is regular");
            PCurve::Nurbs2(Arc::new(image))
        }
        Curve::Surface(_) => {
            unreachable!("a curve on a surface is not converted into the parameters of a plane")
        }
    }
}

/// See [`crate::GeometricAlgorithmsCurve::in_plane`]: the line, circle or ellipse in the coordinates of the plane; a
/// NURBS curve with its control points in those coordinates, the same knots and weights, exact because the map into
/// the plane is affine; if the curve lies in `plane` within the linear resolution by the decision of the plane
/// ([`Curve::height_against`]), whose bound of the distance is the move: for a line and a NURBS curve over [t0, t1],
/// whose points the conversion moves along the normal; for a circle and an ellipse over their whole turn, which the
/// conversion keeps a conic of the same radii in the plane. Empty where that decision does not hold the curve
/// (undecided at the linear resolution, or off the plane) and for a curve on a surface, whose image in the parameter
/// plane is no exact curve of a type with control points or a closed form: the caller takes its general way.
///
/// # Preconditions
/// t0 ≤ t1, both finite; the range of a closed curve may be a whole period.
pub(crate) fn in_plane(curve: &Curve, plane: &Plane, t0: f64, t1: f64) -> Option<(PCurve, f64)> {
    let range = match curve {
        Curve::Surface(_) => return None,
        Curve::Circle(_) | Curve::Ellipse(_) => (0.0, TAU),
        Curve::Line(_) | Curve::Nurbs(_) => (t0, t1),
    };
    match curve.height_against(plane, range, LINEAR_RESOLUTION) {
        PlaneHeight::In(shift) => Some((converted(curve, plane), shift)),
        // Not proven to lie within the linear resolution: the conversion would not be the same curve.
        PlaneHeight::AtTolerance | PlaneHeight::Off => None,
    }
}

/// The longitude of a point at a pole of `surface` as the limit along a curve leaving the pole in `direction`: the
/// azimuth of the direction about the axis of the surface. Empty where the point lies off the axis by more than the
/// linear resolution, or on a surface without poles: there the inverse decides.
fn pole_azimuth(surface: &Surface, p: Vec3, direction: Vec3) -> Option<f64> {
    let frame = match surface {
        Surface::Sphere(s) => s.frame(),
        Surface::Cone(c) => c.frame(),
        Surface::Torus(t) if t.is_spindle() => t.frame(),
        Surface::Plane(_)
        | Surface::Cylinder(_)
        | Surface::Torus(_)
        | Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Extrusion(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Blend(_)
        | Surface::Offset(_) => {
            return None;
        }
    };
    // The distance of the point from the axis against the linear resolution: within it the point lies at the pole.
    match classify(frame.local(p).radial_distance(), LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => {}
        Comparison::Greater => return None,
    }
    let d = frame.local_vector(direction).xy();
    let leaves = compare_exact(d.length(), 0.0, "a length, of which only zero has no azimuth") == Ordering::Greater;
    leaves.then(|| d.azimuth())
}

/// (u, v) on the NURBS surface of `inverse` of the point `p` of `curve` at t where the curve ends at a pole of the
/// surface and t lies within [`POLE_PROBE`] of the range [t0, t1] of that end: the foot of `p` with the parameter along the pole, which
/// no foot there determines, that of the foot at the far end of that stretch. Empty elsewhere.
fn nurbs_pole_limit(inverse: &Inverse<'_>, curve: &Curve, (p, t): (Vec3, f64), (t0, t1): (f64, f64)) -> Option<Vec2> {
    let surface = inverse.surface;
    let stretch = POLE_PROBE * (t1 - t0);
    let in_stretch = |t: f64, end: f64| {
        compare_exact(
            (t - end).abs(),
            stretch,
            "the distance of a parameter from an end against the stretch of the limit, the bound of a choice that \
             joins continuously",
        ) != Ordering::Greater
    };
    let far = [(t0, t0 + stretch), (t1, t1 - stretch)]
        .into_iter()
        .find(|&(end, _)| in_stretch(t, end))
        .map(|(end, far)| (curve.eval(end), far))?;
    let foot = inverse.foot_in_defined(far.0);
    let pole = surface.poles().into_iter().find(|s| {
        let corner = foot.with_component(s.across(), s.at);
        surface.eval(corner.x, corner.y).coincides(far.0, LINEAR_RESOLUTION)
    })?;
    let free = pole.axis.index();
    // The feet as beyond the stretch: over the domain, a curve beside the patch has them on its continuation.
    let foot = |x: Vec3| foot_on_continuation(surface, x, inverse.foot_in_defined(x));
    Some(foot(p).with_component(free, foot(curve.eval(far.1)).component(free)))
}

/// (u, v) of the nearest point of `surface` to `p` over its whole domain, sought by Newton ([`Surface::foot_within`] to
/// [`PROJECTION_TARGET`]) from `start`, the nearest point of a range of the surface: the foot, or where it lies beyond
/// a side the surface does not continue, the place on that side where Newton ends held; `start` where Newton does not
/// converge.
///
/// # Preconditions
/// `start` lies in the domain of the surface.
///
/// # Cost
/// The domain of the surface and a Newton iteration.
fn foot_on_continuation(surface: &Surface, p: Vec3, start: Vec2) -> Vec2 {
    let domain = surface.domain(Box2::unbounded()).bounds();
    surface
        .foot_within(p, start, domain, PROJECTION_TARGET)
        .map_or(start, Minimum::point)
}

/// The inverse of points of curves on one surface ([`Inverse::at`]) for a run of calls: the surface with the general
/// projection onto it over the two regions the inverse searches, which the calls of the run share instead of
/// preparing it for every point (the boxes of all its span areas, a search over them).
///
/// Invariant: `defined` holds the projection over the region the surface is defined on; `held_region` the region wider
/// than that, to which a point is held where Newton from the place before does not converge, and `held` the projection
/// over it; each found on first use, and the projections only for the types of surface whose projection is the
/// general way ([`surface_distance::project_repeatedly`]), for which they give what [`surface_distance::project`]
/// gives.
///
/// # Cost
/// A projection prepared once costs the boxes of the span areas of its region: O(areas) in time and memory; a surface
/// of another type prepares none.
pub(crate) struct Inverse<'s> {
    surface: &'s Surface,
    defined: OnceCell<OntoSurface<'s>>,
    held_region: OnceCell<Box2>,
    held: OnceCell<OntoSurface<'s>>,
}

impl<'s> Inverse<'s> {
    /// The inverse of curves on `surface`, nothing prepared yet.
    pub(crate) fn new(surface: &'s Surface) -> Inverse<'s> {
        Inverse {
            surface,
            defined: OnceCell::new(),
            held_region: OnceCell::new(),
            held: OnceCell::new(),
        }
    }

    /// (u, v) of the nearest point of the surface to `p` over the region it is defined on ([`region_to_invert`]), as
    /// [`surface_distance::project`] gives it.
    ///
    /// # Preconditions
    /// The surface is defined over a region ([`SurfaceEval::defined_region`]) and finite over it for a NURBS surface.
    fn foot_in_defined(&self, p: Vec3) -> Vec2 {
        let region = region_to_invert(self.surface);
        surface_distance::project_repeatedly(self.surface, p, region, &self.defined).0
    }

    /// The foot near the preceding or interpolated parameters. Newton on squared
    /// distance can stop at a stationary point that is no foot: farther from the
    /// point than its start, or where the parameters of the surface collapse
    /// beside the start. The tangent plane at the start tells the two apart. With
    /// h the distance of the point from it and l the way along it to the point's
    /// projection, the foot lies no farther than h + l/2 from the point as long
    /// as the start is within the least radius of curvature of the projection
    /// (the surface leaves its tangent plane by at most κ l²/2). Only where
    /// Newton stops beyond that try the prediction on the tangent plane, and take
    /// the nearer of the two. In a tie keep the original turn.
    ///
    /// # Cost
    /// At most two local solves and one projection over the held region; one evaluation of the first derivatives for a
    /// point off the surface.
    fn foot_from(&self, p: Vec3, near: Vec2) -> Vec2 {
        let surface = self.surface;
        let domain = surface.domain(Box2::unbounded()).bounds();
        let local = |start| {
            surface
                .foot_within(p, start, domain, PROJECTION_TARGET)
                .ok()
                .map(Minimum::point)
        };
        let foot = local(near).unwrap_or_else(|| surface.unrolled(self.foot_in_held(p), near));
        let gap = surface.eval(foot.x, foot.y).dist(p);
        match classify(gap, PROJECTION_TARGET) {
            Comparison::Less | Comparison::Within => return foot,
            Comparison::Greater => {}
        }
        let start = domain.held(near);
        let at = surface.derivatives(start.x, start.y, 1);
        let way = p - at.at(0, 0);
        let bound = match at.normal() {
            Some(normal) => smaller_exact(
                way.length(),
                way.dot(normal).abs() + way.perpendicular_to(normal).length() / 2.0,
                "two bounds of one distance, of which the sharper is asked; a tie changes nothing",
            ),
            None => way.length(),
        };
        match compare_with_tolerance(gap, bound, PROJECTION_TARGET) {
            Comparison::Less | Comparison::Within => return foot,
            Comparison::Greater => {}
        }
        let Some(other) = at.tangent_step_to(p).and_then(|step| local(domain.held(start + step))) else {
            return foot;
        };
        match compare_with_tolerance(surface.eval(other.x, other.y).dist(p), gap, PROJECTION_TARGET) {
            Comparison::Less => surface.unrolled(other, near),
            Comparison::Within | Comparison::Greater => foot,
        }
    }

    /// (u, v) of the nearest point of the surface to `p` over the region wider than the one it is defined on, in
    /// which the other direction of a surface that continues there is held ([`Surface::domain`]), as
    /// [`surface_distance::project`] gives it.
    ///
    /// Beyond the defined range where the other direction continues: a point beside the ruled side of a surface and
    /// near its end in the other direction would otherwise jump to the defined range, and the fit never close that
    /// jump.
    fn foot_in_held(&self, p: Vec3) -> Vec2 {
        let region = *self.held_region.get_or_init(|| {
            let defined = region_to_invert(self.surface);
            let (reach_u, reach_v) = (defined.max.x - defined.min.x, defined.max.y - defined.min.y);
            let wider = Box2::new(
                Vec2::new(defined.min.x - reach_u, defined.min.y - reach_v),
                Vec2::new(defined.max.x + reach_u, defined.max.y + reach_v),
            );
            self.surface.domain(wider).range
        });
        surface_distance::project_repeatedly(self.surface, p, region, &self.held).0
    }

    /// (u, v) on `surface` of the point of `curve` at t, unrolled nearest to `near`; at a pole the limit along the curve
    /// into the range [t0, t1]. An analytic surface inverts in closed form. A NURBS surface has none: the nearest point
    /// within its domain is sought by Newton from `near` ([`Surface::foot_within`] to [`PROJECTION_TARGET`]), so that it
    /// follows the curve as the table of [`unrolled`] steps along it: the foot, or where the foot lies beyond a side the
    /// surface does not continue (a point of a curve along that side, a rounding beside it), the place on that side where
    /// Newton ends held. Without `near` (the start of the table) Newton starts from the nearest point over the range of
    /// the knots, and may end on the continuation of the surface ([`foot_on_continuation`]), or that nearest point is
    /// taken itself at a pole. Where Newton from `near` does not converge, the nearest point of the domain. A loft, a
    /// blend, an extrusion, a sweep and an offset surface alike over the region their definitions give
    /// ([`SurfaceEval::defined_region`]); a sweep is searched there from its cross sections
    /// ([`surface_distance::project_sweep`]).
    ///
    /// Newton is bounded by the ends of the whole domain ([`pm_geometry::Domain::bounds`] over the whole plane), not by
    /// those of a search window about `near`: a foot beside a side the surface does not continue stops at that end.
    ///
    /// # Preconditions
    /// None beyond the finite parameters of the curve: every type of surface inverts.
    pub(crate) fn at(&self, curve: &Curve, t: f64, (t0, t1): (f64, f64), near: Option<Vec2>) -> Vec2 {
        let surface = self.surface;
        let p = curve.eval(t);
        let reference = near.unwrap_or(Vec2::ZERO);
        let uv = match (surface, near) {
            // Newton has no direction along a pole to go by: no search for a foot starts there.
            (Surface::Nurbs(_) | Surface::Subd(_), Some(near)) if surface.is_pole(near, LINEAR_RESOLUTION) => {
                self.foot_in_defined(p)
            }
            (
                Surface::Nurbs(_)
                | Surface::Subd(_)
                | Surface::Loft(_)
                | Surface::GuidedLoft(_)
                | Surface::Blend(_)
                | Surface::Extrusion(_)
                | Surface::Sweep(_)
                | Surface::Offset(_),
                None,
            ) => {
                let start = self.foot_in_defined(p);
                if surface.is_pole(start, LINEAR_RESOLUTION) {
                    start
                } else {
                    foot_on_continuation(surface, p, start)
                }
            }
            (
                Surface::Nurbs(_)
                | Surface::Subd(_)
                | Surface::Loft(_)
                | Surface::GuidedLoft(_)
                | Surface::Blend(_)
                | Surface::Extrusion(_)
                | Surface::Sweep(_)
                | Surface::Offset(_),
                Some(near),
            ) => self.foot_from(p, near),
            (
                Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_),
                _,
            ) => surface
                .uv_of(p, reference)
                .expect("the curve in the parameter plane is fitted on a surface with an inverse"),
        };
        // The parameters of the table and of the fit reach the end of the range exactly (`part_bound`, the breaks of the
        // spans), so the end is recognized exactly.
        let at_end = compare_exact(
            t,
            t1,
            "a parameter of the table or of the fit, which reaches the end exactly",
        ) != Ordering::Less
            && compare_exact(
                t,
                t0,
                "a parameter of the table or of the fit, which reaches the end exactly",
            ) == Ordering::Greater;
        let inward = if at_end {
            -curve.derivative(t)
        } else {
            curve.derivative(t)
        };
        if matches!(surface, Surface::Nurbs(_) | Surface::Subd(_)) {
            return nurbs_pole_limit(self, curve, (p, t), (t0, t1)).unwrap_or(uv);
        }
        match pole_azimuth(surface, p, inward) {
            Some(azimuth) => Vec2::new(pm_geometry::unroll(azimuth, reference.x, std::f64::consts::TAU), uv.y),
            None => uv,
        }
    }
}

/// True if [`Inverse::at`] seeks the place of a point on `surface` by Newton from the place of the point before it: a
/// surface without an inverse in closed form, on which Newton can run to another stationary point of the distance.
/// The analytic surfaces invert in closed form.
fn follows_feet(surface: &Surface) -> bool {
    matches!(
        surface,
        Surface::Nurbs(_)
            | Surface::Subd(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Blend(_)
            | Surface::Extrusion(_)
            | Surface::Sweep(_)
    )
}

/// The curve unrolled into the parameter plane of `surface` at ascending parameters from `start`, the place of the
/// point at t0, refined until no step changes a coordinate by more than [`UNROLL_MAX_STEP`] and every sample can be
/// the nearest point of the surface ([`step_to`]): the reference for unrolling every point the fit asks for.
fn unrolled(
    curve: &Curve,
    inverse: &Inverse<'_>,
    t0: f64,
    t1: f64,
    start: Vec2,
) -> Result<Vec<(f64, Vec2)>, IntersectionError> {
    let spans = curve.spans(t0, t1);
    let mut table = vec![(t0, start)];
    for w in spans.windows(2) {
        for k in 1..=UNROLL_SAMPLES_PER_SPAN {
            let t = part_bound(w[0], w[1], UNROLL_SAMPLES_PER_SPAN, k);
            step_to(curve, inverse, t0, t1, &mut table, t, 0)?;
        }
    }
    Ok(table)
}

/// Appends the sample at t to the table, halving the step from the last sample while it turns too fast, or while the
/// foot found at t cannot be the nearest point of the surface.
///
/// The nearest point of the surface to the curve at t lies no farther from it than the foot of the last sample lay
/// from its point, plus the way the curve went between the two: a foot farther away than that is another stationary
/// point of the distance. Newton runs to one where it starts too far from the foot it is to follow, e.g. where the
/// step leaves the Hessian of the squared distance negative. The bound needs no tolerance and holds for every curve,
/// also one beside the surface.
///
/// Asked only on a surface whose feet are sought by Newton ([`follows_feet`]): there the foot costs far more than the
/// three evaluations of the bound.
fn step_to(
    curve: &Curve,
    inverse: &Inverse<'_>,
    t0: f64,
    t1: f64,
    table: &mut Vec<(f64, Vec2)>,
    t: f64,
    depth: usize,
) -> Result<(), IntersectionError> {
    let surface = inverse.surface;
    let (last_t, last) = *table.last().expect("the table starts with the start");
    let uv = inverse.at(curve, t, (t0, t1), Some(last));
    let step = uv - last;
    // Asked only where the foot is sought from the last one: an inverse in closed form is the nearest point.
    let nearest = !follows_feet(surface) || {
        let (from, to) = (curve.eval(last_t), curve.eval(t));
        let allowed = surface.eval(last.x, last.y).dist(from) + to.dist(from);
        // Feet are found within the target of a projection: a distance within it of the bound is at the bound.
        match compare_with_tolerance(surface.eval(uv.x, uv.y).dist(to), allowed, PROJECTION_TARGET) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }
    };
    let fine = nearest
        && compare_exact(
            larger_exact(
                step.x.abs(),
                step.y.abs(),
                "changes of the coordinates of one step; a tie changes nothing",
            ),
            UNROLL_MAX_STEP,
            "a step of the table against its bound, which is the decision of the refinement",
        ) != Ordering::Greater;
    if fine {
        table.push((t, uv));
        return Ok(());
    }
    if depth == UNROLL_MAX_DEPTH {
        return Err(IntersectionError::NotConverged(curve.eval(t)));
    }
    let middle = (last_t + t) / 2.0;
    step_to(curve, inverse, t0, t1, table, middle, depth + 1)?;
    step_to(curve, inverse, t0, t1, table, t, depth + 1)
}

/// The reference of the table at t: linear between the samples around it.
fn reference(table: &[(f64, Vec2)], t: f64) -> Vec2 {
    let i = table.partition_point(|&(x, _)| {
        compare_exact(x, t, "parameters of the table, ascending; a sample at t lies before it") != Ordering::Greater
    });
    if i == 0 {
        return table[0].1;
    }
    if i == table.len() {
        return table[i - 1].1;
    }
    let ((a, pa), (b, pb)) = (table[i - 1], table[i]);
    pa + (pb - pa) * ((t - a) / (b - a))
}

/// [`SurfaceEval::defined_region`] of a surface that is inverted from a foot, which has one.
fn region_to_invert(surface: &Surface) -> Box2 {
    surface
        .defined_region()
        .expect("only surfaces without an inverse in closed form are inverted over a region")
}

/// The largest distance of the curve at the parameters `ts` (ascending, within [t0, t1]) from the whole `surface`,
/// unbounded by any range of a face: each point against its foot as [`pcurve_on`] finds it, sought from the foot of
/// the point before ([`Inverse::at`]), the first from `start`. Stops at the first point farther than `limit`.
///
/// # Preconditions
/// `ts` is not empty; `start` lies near the foot of the first point (e.g. its foot over the range of a face).
///
/// # Cost
/// One inverse per parameter up to the first beyond `limit` (on a NURBS, a sweep or a loft surface a Newton solve); no
/// allocation.
pub(crate) fn distance_along(
    curve: &Curve,
    surface: &Surface,
    ts: &[f64],
    (t0, t1): (f64, f64),
    limit: f64,
    start: Vec2,
) -> DistanceCheck {
    assert!(
        !ts.is_empty(),
        "the distance along a curve is measured at some parameter"
    );
    let inverse = Inverse::new(surface);
    let mut near = start;
    let mut largest: f64 = 0.0;
    for &t in ts {
        let uv = inverse.at(curve, t, (t0, t1), Some(near));
        let p = curve.eval(t);
        let d = p.dist(surface.eval(uv.x, uv.y));
        // A distance against the limit, the tolerance of the check: within it the point lies on the surface.
        match classify(d, limit) {
            Comparison::Less | Comparison::Within => {}
            Comparison::Greater => return DistanceCheck::Exceeds(p, d),
        }
        largest = larger_exact(
            largest,
            d,
            "distances at the samples, of which the largest is the deviation",
        );
        near = uv;
    }
    DistanceCheck::Within(largest)
}

/// See [`crate::GeometricAlgorithmsCurve::uv_box_on`].
pub(crate) fn uv_box_on(
    curve: &Curve,
    surface: &Surface,
    t0: f64,
    t1: f64,
    reach: f64,
) -> Result<Box2, IntersectionError> {
    assert!(
        compare_exact(
            t0,
            t1,
            "the ends of a range, whose order is a precondition checked as given"
        ) == Ordering::Less
            && t0.is_finite()
            && t1.is_finite(),
        "a curve is followed into the parameter plane over a finite range, got [{t0}, {t1}]"
    );
    assert!(
        compare_exact(reach, 0.0, "a reach, whose sign is a precondition checked as given") != Ordering::Less,
        "a reach is not negative, got {reach}"
    );
    let inverse = Inverse::new(surface);
    let table = unrolled(curve, &inverse, t0, t1, inverse.at(curve, t0, (t0, t1), None))?;
    let grow = surface.parameter_reach(table.iter().map(|&(_, uv)| uv), reach);
    let uv = Box2::from_points(table.iter().map(|&(_, uv)| uv).chain(tops_between_samples(&table)));
    let grown = Box2::new(uv.min - grow, uv.max + grow);
    // The points of the surface near the curve: where its definition gives a range, it has none of its own beyond.
    Ok(match surface.defined_region() {
        Some(defined) => grown.intersection(&defined).union(&uv),
        None => grown,
    })
}

/// The extrema of each coordinate of the unrolled curve between the samples of `table`: of the parabola through each
/// three neighbouring samples, where its vertex lies among them, the sample in the middle in the other coordinate. A
/// coordinate that runs monotonically over the three has none.
///
/// # Cost
/// O(samples), no allocation.
fn tops_between_samples(table: &[(f64, Vec2)]) -> impl Iterator<Item = Vec2> + '_ {
    table.windows(3).flat_map(|w| {
        let [(ta, a), (tb, b), (tc, c)] = [w[0], w[1], w[2]];
        let vertex = |a: f64, b: f64, c: f64| {
            let first = (b - a) / (tb - ta);
            let second = ((c - b) / (tc - tb) - first) / (tc - ta);
            let slope = |t: f64| first + second * (2.0 * t - ta - tb);
            let inside = compare_exact(
                slope(ta) * slope(tc),
                0.0,
                "the slopes of a parabola at its ends: a vertex within rounding of an end is the sample there",
            ) == Ordering::Less;
            inside.then(|| {
                let t = (ta + tb) / 2.0 - first / (2.0 * second);
                a + first * (t - ta) + second * (t - ta) * (t - tb)
            })
        };
        let u = vertex(a.x, b.x, c.x).map(|x| Vec2::new(x, b.y));
        let v = vertex(a.y, b.y, c.y).map(|y| Vec2::new(b.x, y));
        u.into_iter().chain(v)
    })
}

/// See [`crate::GeometricAlgorithmsCurve::pcurve_on`].
pub(crate) fn pcurve_on(
    curve: &Curve,
    surface: &Surface,
    t0: f64,
    t1: f64,
    closed: bool,
) -> Result<(PCurve, f64), IntersectionError> {
    let inverse = Inverse::new(surface);
    let start = inverse.at(curve, t0, (t0, t1), None);
    pcurve_on_with(curve, &inverse, (t0, t1), closed, start)
}

/// See [`crate::GeometricAlgorithmsCurve::pcurve_on_from`].
pub(crate) fn pcurve_on_from(
    curve: &Curve,
    surface: &Surface,
    range: (f64, f64),
    near: Vec2,
) -> Result<(PCurve, f64), IntersectionError> {
    let inverse = Inverse::new(surface);
    let start = inverse.at(curve, range.0, range, Some(near));
    pcurve_on_with(curve, &inverse, range, false, start)
}

/// [`pcurve_on`] with the curve in the parameter plane starting at `start`, the place of the point at t0 that the
/// caller chose where the surface reaches that point from several places that are no period apart (a blend along a
/// half circle, whose continuation reaches the end of its own range through the other half): every later point is
/// unrolled from it, as from the inverse there in [`pcurve_on`]. The inverse of the surface is given, which the call
/// shares with the one that found `start`.
///
/// # Preconditions
/// Those of [`pcurve_on`]; `start` is a place of the point of the curve at t0 on the surface, within the linear
/// resolution.
///
/// # Errors
/// As for [`pcurve_on`].
///
/// # Cost
/// As for [`pcurve_on`], without the inverse at t0.
pub(crate) fn pcurve_on_with(
    curve: &Curve,
    inverse: &Inverse<'_>,
    (t0, t1): (f64, f64),
    closed: bool,
    start: Vec2,
) -> Result<(PCurve, f64), IntersectionError> {
    let surface = inverse.surface;
    Trace::span(Span::PCurveOnSurface, Module::GeometricAlgorithms, || {
        assert!(
            compare_exact(
                t0,
                t1,
                "the ends of a range, whose order is a precondition checked as given"
            ) == Ordering::Less
                && t0.is_finite()
                && t1.is_finite(),
            "a curve in the parameter plane is fitted over a finite range, got [{t0}, {t1}]"
        );
        if closed {
            assert!(
                curve
                    .period()
                    .is_some_and(|p| compare_with_tolerance(t1 - t0, p, CLOSED_RANGE_SLACK * p) == Comparison::Within),
                "a closed curve is fitted over one period, got [{t0}, {t1}] for {curve} of the period {:?}",
                curve.period()
            );
        }
        let table = unrolled(curve, inverse, t0, t1, start)?;
        let exact =
            |t: f64| -> Result<Vec2, SolveError> { Ok(inverse.at(curve, t, (t0, t1), Some(reference(&table, t)))) };
        // The fit holds its control points in the domain of the surface (a pole of a NURBS surface, the end of the data
        // of a blend surface), which a curve that ends on or runs along such an end would overshoot by the accuracy of
        // the fit; what it measures is the held curve.
        let breaks = curve.spans(t0, t1);
        let winding = closed.then(|| {
            let (_, first) = table[0];
            let (_, last) = table[table.len() - 1];
            periods_to(surface, first, last)
        });
        surface
            .fit_pcurve(breaks, winding, exact)
            .map_err(|_| IntersectionError::NotConverged(curve.eval((t0 + t1) / 2.0)))
    })
}

/// The move by whole periods of `surface` that brings `from` nearest to `to` in its parameter plane
/// ([`periods_between`]); 0 in a direction that is not periodic.
fn periods_to(surface: &Surface, from: Vec2, to: Vec2) -> Vec2 {
    let (pu, pv) = surface.periods();
    let along = |from: f64, to: f64, period: Option<f64>| period.map_or(0.0, |p| periods_between(from, to, p) * p);
    Vec2::new(along(from.x, to.x, pu), along(from.y, to.y, pv))
}

/// How a fit of a curve over a range lays its ends ([`fitted_curve`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FitEnds {
    /// Clamped, every control point free: the ends lie within the accuracy of the fit ([`NurbsCurve::fit`]).
    Free,
    /// Clamped, with the point and the first derivative of the curve at both ends ([`NurbsCurve::fit_with_ends`]).
    Held,
    /// Periodic over the range, which is one period of the curve ([`NurbsCurve::fit_closed`]).
    Closed,
}

/// The curve over [t0, t1] as a cubic NURBS curve with the same parameter, fitted until it lies within
/// [`FIT_ACCURACY`] of the curve in space, its ends laid by `ends`: [`crate::GeometricAlgorithmsCurve::fitted`] with
/// free or periodic ends, [`crate::GeometricAlgorithmsCurve::spine`] with held or periodic ones. The fit starts at
/// the spans of the curve.
///
/// # Parameters
/// - `curve`: the curve.
/// - `t0`: the start of the range fitted.
/// - `t1`: its end.
/// - `ends`: how the ends are laid; [`FitEnds::Closed`] where the range is one period of the curve.
///
/// # Returns
/// The NURBS curve, its knots over [t0, t1], and the largest deviation measured.
///
/// # Preconditions
/// t0 < t1, both finite; the curve is defined over the range; with [`FitEnds::Closed`] it repeats after t1 − t0.
///
/// # Errors
/// [`IntersectionError::NotConverged`] at the middle of the range if the fit does not reach its accuracy.
///
/// # Cost
/// The spans of the curve and a few rounds of least squares with the curve at 2 · [`pm_geometry::FIT_SAMPLES_PER_SPAN`]
/// places per span; with held ends the first derivative of the curve at both ends.
pub(crate) fn fitted_curve(
    curve: &Curve,
    t0: f64,
    t1: f64,
    ends: FitEnds,
) -> Result<(NurbsCurve, f64), IntersectionError> {
    assert!(
        compare_exact(
            t0,
            t1,
            "the ends of a range, whose order is a precondition checked as given"
        ) == Ordering::Less
            && t0.is_finite()
            && t1.is_finite(),
        "a curve is fitted over a finite range, got [{t0}, {t1}]"
    );
    let exact = |t: f64| -> Result<Vec3, SolveError> { Ok(curve.eval(t)) };
    let deviation = |_: f64, fitted: Vec3, exact: Vec3| fitted.dist(exact);
    let breaks = curve.spans(t0, t1);
    let fit = match ends {
        FitEnds::Free => NurbsCurve::fit(breaks, exact, deviation),
        FitEnds::Held => {
            let end = |t: f64| {
                let d = curve.derivatives(t, 1);
                [d.at(0), d.at(1)]
            };
            NurbsCurve::fit_with_ends(breaks, [end(t0), end(t1)], exact, deviation)
        }
        FitEnds::Closed => NurbsCurve::fit_closed(breaks, Vec3::ZERO, exact, deviation),
    };
    fit.map_err(|_| IntersectionError::NotConverged(curve.eval((t0 + t1) / 2.0)))
}

/// See [`crate::GeometricAlgorithmsSurface::fitted`].
pub(crate) fn fitted_surface(
    surface: &Surface,
    region: Box2,
    accuracy: f64,
) -> Result<(NurbsSurface, f64), IntersectionError> {
    assert!(
        region.is_finite()
            && compare_parameters(region.min.x, region.max.x) == Comparison::Less
            && compare_parameters(region.min.y, region.max.y) == Comparison::Less,
        "a surface is fitted over a bounded region with a width in both directions, got {region:?}"
    );
    let (u_spans, v_spans) = surface.spans(region);
    let (pu, pv) = surface.periods();
    let one_period = |lo: f64, hi: f64, period: Option<f64>| period.is_some_and(|p| same_parameter(hi - lo, p));
    let closed = [
        one_period(region.min.x, region.max.x, pu),
        one_period(region.min.y, region.max.y, pv),
    ];
    let exact = |u: f64, v: f64| -> Result<Vec3, SolveError> { Ok(surface.eval(u, v)) };
    NurbsSurface::fit_over_spans(
        surface_fit_breaks(&u_spans, region.min.x, region.max.x),
        surface_fit_breaks(&v_spans, region.min.y, region.max.y),
        closed,
        accuracy,
        exact,
    )
    .map_err(|_| IntersectionError::NotConverged(surface.eval(region.center().x, region.center().y)))
}

/// The places per direction of the unit square at which [`fitted_between`] asks whether a map folds or leaves the
/// domain of its surface before it fits: 17, sixteen steps. A question asked early, no proof: a map that folds between
/// them gives a surface that is not regular, which the fit refuses. A choice.
const MAP_PLACES: usize = 17;

/// See [`crate::GeometricAlgorithmsSurface::fitted_between`].
pub(crate) fn fitted_between(
    surface: &Surface,
    map: &SidesMap,
    accuracy: f64,
) -> Result<(NurbsSurface, f64), IntersectionError> {
    let place = |s: f64, t: f64| {
        let uv = map.point(s, t);
        surface.eval(uv.x, uv.y)
    };
    let failed = || IntersectionError::NotConverged(place(0.5, 0.5));
    let places: Vec<f64> = part_bounds(0.0, 1.0, MAP_PLACES - 1).collect();
    map.grid(surface, &places, &places).map_err(|_| failed())?;
    let breaks = |direction: usize| {
        let mut bends = map.bends(direction);
        bends.sort_by(|a, b| compare_exact(*a, *b, "places of the unit square, sorted"));
        surface_fit_breaks(&bends, 0.0, 1.0)
    };
    NurbsSurface::fit_over_spans(breaks(0), breaks(1), [false; 2], accuracy, |s, t| Ok(place(s, t)))
        .map_err(|_| failed())
}

/// The breaks of the fit of [`fitted_surface`] along one direction over [lo, hi]: the boundaries of the spans of the
/// surface, without one within the parameter resolution of the break before it or of the end, as the fit requires.
///
/// # Preconditions
/// lo < hi by more than the parameter resolution.
///
/// # Cost
/// Linear in the boundaries; three allocations.
fn surface_fit_breaks(spans: &[f64], lo: f64, hi: f64) -> Vec<f64> {
    let inside =
        |&b: &f64| compare_parameters(b, lo) == Comparison::Greater && compare_parameters(b, hi) == Comparison::Less;
    let within: Vec<f64> = std::iter::once(lo)
        .chain(spans.iter().copied().filter(inside))
        .chain(std::iter::once(hi))
        .collect();
    let longer = |i: usize, j: usize| compare_parameters(within[i], within[j]) == Comparison::Less;
    fit_breaks(&within, longer).into_iter().map(|i| within[i]).collect()
}

/// See [`crate::GeometricAlgorithmsCurve::continued_pcurve`].
pub(crate) fn continued_pcurve(
    curve: &Curve,
    surface: &Surface,
    pcurve: &PCurve,
    (t0, t1): (f64, f64),
    at: f64,
    tol: f64,
) -> Result<(PCurve, f64), IntersectionError> {
    assert!(
        compare_exact(t0, at, "a parameter in a range, a precondition checked as given") != Ordering::Greater
            && compare_exact(at, t1, "a parameter in a range, a precondition checked as given") != Ordering::Greater,
        "the curve holds at {at} inside the range [{t0}, {t1}]"
    );
    assert!(
        compare_exact(tol, 0.0, "a tolerance, whose sign is a precondition checked as given") != Ordering::Less,
        "a tolerance is not negative, got {tol}"
    );
    // How far a curve of the parameter plane may run beyond an end of the surface: a pole is a point within the linear
    // resolution.
    let reach = floored_tolerance(tol);
    // A curve in the parameter plane whose data end before the range (that of an intersection edge, whose curve in
    // space was continued beyond them) holds nothing there, and one that runs on past a pole names points outside the
    // domain of the surface: both are made anew over the range.
    let domain = pcurve.domain(t0, t1);
    let defined = domain.range.is_some()
        && domain.start.is_none()
        && domain.end.is_none()
        && surface.holds_pcurve(pcurve, (t0, t1), reach);
    if defined {
        let deviation = check::deviation_on_surface(curve, surface, pcurve, t0, t1);
        // The deviation of the curve held against the tolerance: within it the curve stays.
        match classify(deviation, tol) {
            Comparison::Less | Comparison::Within => return Ok((pcurve.clone(), deviation)),
            Comparison::Greater => {}
        }
    }
    // A great circle through the poles of a sphere is a meridian from pole to pole, exactly.
    let meridian = match (curve, surface) {
        (Curve::Circle(circle), Surface::Sphere(sphere)) => {
            meridian_lift(sphere, circle).and_then(|(lift, _)| lift.exact(t0, t1))
        }
        _ => None,
    };
    let made = match meridian {
        Some(meridian) => meridian,
        None => pcurve_on(curve, surface, t0, t1, false)?.0,
    };
    let moved = made.shifted(periods_to(surface, made.eval(at), pcurve.eval(at)));
    if !surface.holds_pcurve(&moved, (t0, t1), reach) {
        // The range runs past a pole: no one curve of the parameter plane passes it.
        return Err(IntersectionError::NotConverged(curve.eval((t0 + t1) / 2.0)));
    }
    let deviation = check::deviation_on_surface(curve, surface, &moved, t0, t1);
    Ok((moved, deviation))
}

/// See [`crate::GeometricAlgorithmsCurve::poles_passed`].
pub(crate) fn poles_passed(curve: &Curve, surface: &Surface, (t0, t1): (f64, f64), tol: f64) -> Vec<f64> {
    let poles = surface.poles();
    if poles.is_empty() {
        return Vec::new();
    }
    let ends = [curve.eval(t0), curve.eval(t1)];
    // Every place of the line of a pole is the pole: one where the surface is defined.
    let defined = surface.defined_region().map_or(Vec2::ZERO, |region| region.min);
    let mut passed: Vec<f64> = poles
        .into_iter()
        .filter_map(|pole| {
            let uv = defined.with_component(pole.across(), pole.at);
            let point = surface.eval(uv.x, uv.y);
            if ends.iter().any(|end| end.coincides(point, tol)) {
                return None;
            }
            let (t, _) = crate::GeometricAlgorithmsCurve::project(curve, point, t0, t1);
            curve.eval(t).coincides(point, tol).then_some(t)
        })
        .collect();
    passed.sort_by(|a, b| compare_exact(*a, *b, "places on one curve, in its order"));
    passed
}

/// The curve of `curve` in the parameter plane of `cylinder`, exactly, where it is an oblique plane section of the
/// cylinder: an ellipse c + cos t · A + sin t · B whose projection along the axis is the circle of the cylinder, run
/// once at the angular speed one. With A′, B′ the projections of A and B onto the cross section (A′ = r · (cos φ,
/// sin φ), B′ = σ · r · (−sin φ, cos φ) with σ = ±1 the sense of the turn), the point lies at the angle u = φ + σ·t and
/// the height v = (c − o) · z + cos t · (A · z) + sin t · (B · z): a [`Sinusoid2`]. Empty for every other curve, and
/// where the centre lies off the axis or the projection off the circle by more than the linear resolution (then the
/// curve is fitted).
pub(crate) fn on_cylinder(curve: &Curve, cylinder: &Cylinder) -> Option<PCurve> {
    let Curve::Ellipse(ellipse) = curve else {
        return None;
    };
    let (f, e) = (cylinder.frame(), ellipse.frame());
    let r = cylinder.radius();
    let (a, b) = (e.x() * ellipse.major(), e.y() * ellipse.minor());
    let across = |v: Vec3| f.local_vector(v).xy();
    let (centre, a2, b2) = (f.local(e.origin()).xy(), across(a), across(b));
    // The sense of the turn: the sign of the area spanned by the projected semi-axes, ±r² for a section of the
    // cylinder. A projection that spans no area is no section; a sign taken from a near zero yields an expected B′ of
    // length r opposite to a B′ near zero, which the offset below refuses.
    let sense = match compare_exact(
        a2.cross(b2),
        0.0,
        "the area spanned by the projected semi-axes, ±r² for a section; a wrong sign near zero is refused by the \
         offset",
    ) {
        Ordering::Greater => 1.0,
        Ordering::Less => -1.0,
        Ordering::Equal => return None,
    };
    let phi = a2.azimuth();
    let (sin, cos) = sin_cos(phi);
    let expected_b = Vec2::new(-sin, cos) * (sense * r);
    let off = centre.length() + (a2.length() - r).abs() + (b2 - expected_b).length();
    // The offset of the ellipse from a section, a sum of distances, against the linear resolution.
    match classify(off, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => {}
        Comparison::Greater => return None,
    }
    let height = (e.origin() - f.origin()).dot(f.z());
    Some(PCurve::Sinusoid2(Sinusoid2::new(
        Vec2::new(phi, height),
        sense,
        a.dot(f.z()),
        b.dot(f.z()),
    )))
}

/// See [`crate::GeometricAlgorithmsPCurve::on`]: the analytic curve on the plane ([`PCurve::analytic_on`]) where it
/// keeps the parameter of the curve in the plane. A line runs at unit speed in space, so a line in the plane that takes
/// over the parameter of its edge at another speed stays a curve on the plane, as do a sinusoid and a side of an
/// intersection curve, which have no analytic image.
pub(crate) fn on(pcurve: &PCurve, plane: &Plane) -> Curve {
    match (pcurve, pcurve.analytic_on(&Surface::Plane(*plane))) {
        (PCurve::Line2(line), Some((curve, _, _))) if line.direction().is_unit() => curve,
        (PCurve::Line2(_), _) | (_, None) => {
            Curve::Surface(Arc::new(SurfaceCurve::new(Surface::Plane(*plane), pcurve.clone())))
        }
        (_, Some((curve, _, _))) => curve,
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use pm_geometry::{ConicArc, CubicEnds, KnotVector, Twist};
    use pm_trace::{Counter, TraceLevel, monotonic_clock};

    use super::*;
    use crate::GeometricAlgorithmsCurve;
    use pm_geometry::Ellipse;

    use pm_geometry::{ChainPiece, CurveChain, LoftAnchor, NurbsCurve};

    /// Asserts that the section of the extrusion of `curve` over [t0, t1] along `vector` by `plane` lies on the surface
    /// where the curve moved onto the plane lies ([`Curve::projected_along`]).
    fn assert_section(curve: &Curve, (t0, t1): (f64, f64), vector: Vec3, plane: &Plane) {
        let extruded = curve.extrude(vector, LINEAR_RESOLUTION);
        let direction = vector.normalized().expect("not zero");
        let (image, scale, shift) = curve.projected_along(direction, plane).expect("an exact image");
        let section = extruded.section(curve, plane, scale, shift).expect("an exact section");
        for k in 0..=12 {
            let t = t0 + (t1 - t0) * f64::from(k) / 12.0;
            let s = scale * t + shift;
            let uv = section.eval(s);
            let on = extruded.surface.eval(uv.x, uv.y);
            assert!(
                on.dist(image.eval(s)) < 1e-11,
                "{} at {t}: {on:?}",
                curve.variant_name()
            );
        }
    }

    #[test]
    fn the_section_of_an_extrusion_by_a_plane_is_exact_in_its_parameter_plane() {
        // Before the start of the extrusion and beyond its end: the side lines run on.
        let plane = Plane::new(Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 1.0), Vec3::Y).expect("frame"));
        let ground = Frame::new(Vec3::new(0.5, -0.5, 0.0), Vec3::Z, Vec3::new(1.0, 2.0, 0.0)).expect("frame");
        let line = Curve::Line(Line::new(Vec3::new(-1.0, 0.0, 0.0), Vec3::new(0.6, 0.8, 0.0)));
        let circle = Curve::Circle(Circle::new(ground, 0.75));
        let ellipse = Curve::Ellipse(Ellipse::new(ground, 1.0, 0.25));
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid");
        let points = vec![
            Vec3::ZERO,
            Vec3::new(1.0, 1.0, 0.0),
            Vec3::new(2.0, -1.0, 0.0),
            Vec3::new(3.0, 0.0, 0.0),
            Vec3::new(4.0, 1.0, 0.0),
        ];
        let nurbs = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ));
        // Along the normal of the curves (a plane, a cylinder) and obliquely (extrusion surfaces).
        for vector in [Vec3::new(0.0, 0.0, 0.5), Vec3::new(0.3, 0.0, 2.0)] {
            assert_section(&line, (0.0, 2.0), vector, &plane);
            assert_section(&circle, (0.0, TAU), vector, &plane);
            assert_section(&ellipse, (0.5, 3.0), vector, &plane);
            assert_section(&nurbs, (0.0, 1.0), vector, &plane);
        }
        // A rational curve has no exact section in its parameter.
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid");
        let points = vec![Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y];
        let weights = vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0];
        let arc = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, weights).expect("regular"),
        ));
        let extruded = arc.extrude(Vec3::Z, LINEAR_RESOLUTION);
        assert!(extruded.section(&arc, &plane, 1.0, 0.0).is_none());
    }

    #[test]
    fn a_closed_curve_is_fitted_periodic_and_runs_on_across_its_end() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 1.0, 1.0), Vec3::X).expect("not parallel");
        let ellipse = Curve::Ellipse(Ellipse::new(frame, 4.0, 1.5));
        let (fitted, error) = fitted_curve(&ellipse, 0.0, TAU, FitEnds::Closed).expect("a smooth curve");
        assert!(error <= FIT_ACCURACY, "{error}");
        assert_eq!(fitted.knots().period(), Some(TAU));
        for t in [-1.0, 0.0, 2.5, TAU, 7.0] {
            assert!(fitted.eval(t).dist(ellipse.eval(t)) < 2.0 * FIT_ACCURACY, "at {t}");
        }
        // Open over a part: clamped, over the range.
        let (open, error) = fitted_curve(&ellipse, 0.5, 2.0, FitEnds::Free).expect("a smooth curve");
        assert!(error <= FIT_ACCURACY && !open.knots().is_periodic());
        assert_eq!(open.knots().range(), (0.5, 2.0));
    }

    #[test]
    fn a_fit_with_held_ends_has_the_points_and_derivatives_of_the_curve_there_and_lies_as_close_as_a_free_one() {
        // The special case (held ends) against the general one (free ends): both within the accuracy over the range,
        // the held one exact at the ends in its point and first derivative, the free one only within the accuracy.
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 1.0, 1.0), Vec3::X).expect("not parallel");
        let ellipse = Curve::Ellipse(Ellipse::new(frame, 4.0, 1.5));
        let (t0, t1) = (0.5, 2.0);
        let (held, held_error) = fitted_curve(&ellipse, t0, t1, FitEnds::Held).expect("a smooth curve");
        let (free, free_error) = fitted_curve(&ellipse, t0, t1, FitEnds::Free).expect("a smooth curve");
        assert!(held_error <= FIT_ACCURACY && free_error <= FIT_ACCURACY);
        assert_eq!(held.knots().range(), (t0, t1));
        for t in [t0, t1] {
            assert!(held.eval(t).dist(ellipse.eval(t)) < 1e-12, "at {t}");
            assert!(held.derivative(t).dist(ellipse.derivative(t)) < 1e-12, "at {t}");
            assert!(free.eval(t).dist(ellipse.eval(t)) < 2.0 * FIT_ACCURACY, "at {t}");
        }
        for k in 0..=20 {
            let t = t0 + (t1 - t0) * f64::from(k) / 20.0;
            assert!(held.eval(t).dist(ellipse.eval(t)) < 2.0 * FIT_ACCURACY, "at {t}");
        }
    }

    #[test]
    fn the_breaks_of_a_surface_fit_drop_a_boundary_a_rounding_beside_another() {
        // A span boundary a rounding inside the start, one inside, one beyond the end: only the one inside stays.
        let breaks = surface_fit_breaks(&[1e-14, 0.5, 1.0 + 1e-13, 2.0], 0.0, 1.0);
        assert_eq!(breaks, vec![0.0, 0.5, 1.0]);
        assert_eq!(surface_fit_breaks(&[0.0, 1.0], 0.0, 1.0), vec![0.0, 1.0]);
    }

    #[test]
    #[should_panic(expected = "a surface is fitted over a bounded region")]
    fn a_surface_fit_over_an_unbounded_region_is_a_violated_precondition() {
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let _ = fitted_surface(&plane, Box2::unbounded(), FIT_ACCURACY);
    }

    /// The guide along the whole `curve` with its parameters at the sections, a chain of one piece over their hull.
    fn guide(curve: Curve, parameters: Vec<f64>) -> LoftGuide {
        let (lo, hi) = parameters
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &t| {
                (lo.min(t), hi.max(t))
            });
        LoftGuide {
            chain: CurveChain::single(curve, lo, hi),
            parameters,
            alone: None,
        }
    }

    /// A strip of a chamfer as a file writes it, ruled across in u and cubic along v between two double knots, with the
    /// parameters of the file: the surface continues beyond its rims in u, and the foot of a point just beyond its end
    /// in v lies outside its domain.
    fn ruled_strip() -> Surface {
        let points = vec![
            Vec3::new(-25.4, 0.0, 3.5859394200598),
            Vec3::new(-25.3990800231732, -1.6764629018185302, 3.5864136668062003),
            Vec3::new(-25.234548787824302, -3.3554161520446, 3.6733072929964),
            Vec3::new(-24.89920538925, -5.018921296847018, 3.843732520748655),
            Vec3::new(-22.4147368421053, 0.0, 1.845463476619245),
            Vec3::new(-22.413924990197497, -1.54445794782304, 1.84591775508126),
            Vec3::new(-22.2687311178525, -3.09121015885728, 1.92915270259779),
            Vec3::new(-21.972800644786147, -4.623730643551968, 2.0924021309633103),
        ];
        let u = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid"));
        let (a, b) = STRIP_ENDS;
        let v = Arc::new(KnotVector::new(3, vec![a, a, a, a, b, b, b, b], false).expect("valid"));
        Surface::Nurbs(Arc::new(NurbsSurface::new(u, v, points, Vec::new()).expect("regular")))
    }

    /// The range along v of [`ruled_strip`], as the file gives it.
    const STRIP_ENDS: (f64, f64) = (0.00289527333600462, 0.00753639646564897);

    #[test]
    fn a_curve_beside_a_ruled_side_and_beyond_an_end_that_does_not_continue_is_fitted() {
        // The rim u = 0 moved by 10⁻⁴ away from the strip, run a little beyond the end v = 1. Its parameters there
        // are the nearest point of the domain with the continued u, not the corner of the range of the knots, which
        // would jump by the distance from the rim and leave the fit no way to close the jump.
        let surface = ruled_strip();
        let domain = surface.domain(Box2::unbounded()).bounds();
        assert!(
            domain.min.x < 0.0 && domain.max.y < 1.0 + 1e-9,
            "u continues, v does not: {domain:?}"
        );
        let Surface::Nurbs(strip) = &surface else {
            unreachable!("a NURBS")
        };
        let away = |i: usize| {
            strip.points()[i] + (strip.points()[i] - strip.points()[i + 4]).normalized().expect("apart") * 1e-4
        };
        let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid"));
        let beside = Curve::Nurbs(Arc::new(
            NurbsCurve::new(knots, (0..4).map(away).collect(), Vec::new()).expect("regular"),
        ));
        let end = 1.0 + 1e-4;
        let (pcurve, error) = pcurve_on(&beside, &surface, 0.0, end, false).expect("fitted");
        assert!(error < 1e-6, "{error}");
        assert!(pcurve.eval(0.5).x < 0.0, "beside the rim: {:?}", pcurve.eval(0.5));
    }

    #[test]
    fn a_curve_just_beyond_an_end_the_surface_continues_over_is_laid_on_the_continuation_without_a_search() {
        // The extension of the strip along v reaches 9.3 widths beyond its knots: the rim at the end in v of the strip,
        // moved 10⁻⁷ beyond it, has its feet on the continuation, 10⁻⁷ beyond the end in space. Their places are those
        // of the same rim moved 10⁻⁷ inside, the general case, mirrored at the end: no Newton fails, and no search
        // over the domain is asked beyond those of the general case.
        let surface = ruled_strip();
        let Surface::Nurbs(strip) = &surface else {
            unreachable!("a NURBS")
        };
        let moved = |by: f64| {
            let end = |i: usize| {
                let rim = strip.points()[i];
                rim + (rim - strip.points()[i - 1]).normalized().expect("apart") * by
            };
            let knots = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid"));
            Curve::Nurbs(Arc::new(
                NurbsCurve::new(knots, vec![end(3), end(7)], Vec::new()).expect("regular"),
            ))
        };
        let laid = |curve: &Curve| {
            let (laid, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, || {
                pcurve_on(curve, &surface, 0.0, 1.0, false)
            });
            let counters = record.expect("recorded").counters;
            let (pcurve, error) = laid.expect("fitted");
            assert!(error < 1e-6, "{error}");
            (
                pcurve,
                counters.get(Counter::Projections),
                counters.get(Counter::NotConverged),
            )
        };
        let (beyond, projections, failures) = laid(&moved(1e-7));
        let (inside, general, _) = laid(&moved(-1e-7));
        assert_eq!((projections, failures), (general, 0));
        let (_, end) = STRIP_ENDS;
        for t in [0.0, 0.25, 0.5, 0.75, 1.0] {
            let (on, within) = (beyond.eval(t), inside.eval(t));
            assert!(
                on.y > end
                    && within.y < end
                    && ((on.y - end) - (end - within.y)).abs() < 1e-12
                    && (on.x - within.x).abs() < 1e-9,
                "at {t}: {on:?} against {within:?}, the end {end}"
            );
        }
    }

    #[test]
    fn a_line_in_a_plane_at_another_speed_keeps_its_parameter_on_the_plane() {
        // The speed of a line in the parameter plane is that of its edge: 0.359 per unit of t. A line in space runs at
        // unit speed, so the image is the curve on the plane, the same points at the same parameters.
        let plane = Plane::new(frame());
        let slow = PCurve::Line2(Line2::new(Vec2::new(1.0, 2.0), Vec2::new(0.0, 0.359)));
        let image = on(&slow, &plane);
        assert!(matches!(image, Curve::Surface(_)));
        for t in [0.0, 0.5, 3.0] {
            let expected = plane.eval(1.0, 2.0 + 0.359 * t);
            assert!(image.eval(t).coincides(expected, 1e-12), "at {t}");
        }
        // At unit speed it is the line itself.
        let unit = PCurve::Line2(Line2::new(Vec2::new(1.0, 2.0), Vec2::Y));
        assert!(matches!(on(&unit, &plane), Curve::Line(_)));
    }

    fn frame() -> Frame {
        Frame::new(Vec3::new(0.5, 1.0, -1.0), Vec3::new(-0.2, 0.4, 1.0), Vec3::Y).expect("not parallel")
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
            assert!(at(&e.start, t).coincides(curve.eval(t), tol), "the start at {t}");
            assert!(at(&e.end, t).coincides(curve.eval(t) + vector, tol), "the end at {t}");
            for s in [0.0, 0.3 * vector.length(), vector.length()] {
                assert!(
                    at(&e.side(t), s).coincides(curve.eval(t) + direction * s, tol),
                    "the side at {t}, {s}"
                );
            }
            let uv = e.start.eval(t);
            let swept = curve.derivative(t).cross(vector);
            let n = e.surface.normal(uv.x, uv.y);
            assert_eq!(n.dot(swept) < 0.0, e.normal_reversed, "the orientation at {t}");
        }
    }

    /// Checks the invariant of [`SweptAlong`] against the general sweep surface of the same motion: rims and side lines
    /// on the surface where the general one has its points, and the orientation of the normal.
    fn check_swept(curve: &Curve, spine: &Curve, (at, to): (f64, f64), twist: Twist, s: &SweptAlong) {
        let general = SweepSurface::new(curve.clone(), spine.clone(), Vec3::Z, at, twist);
        let on = |c: &PCurve, x: f64| {
            let uv = c.eval(x);
            s.surface.eval(uv.x, uv.y)
        };
        let forward = if to > at { 1.0 } else { -1.0 };
        for i in 0..=8 {
            let t = 0.7 * i as f64;
            assert!(on(&s.start, t).dist(curve.eval(t)) < 1e-9, "the start at {t}");
            assert!(on(&s.end, t).dist(general.eval(t, to)) < 1e-9, "the end at {t}");
            for v in [at, (at + to) / 2.0, to] {
                assert!(
                    on(&s.side(t), v).dist(general.eval(t, v)) < 1e-9,
                    "the side at {t}, {v}"
                );
            }
            let d = general.derivatives(t, at, 1);
            let swept = d.at(1, 0).cross(d.at(0, 1) * forward);
            let uv = s.start.eval(t);
            assert_eq!(
                s.surface.normal(uv.x, uv.y).dot(swept) < 0.0,
                s.normal_reversed,
                "the orientation at {t}"
            );
        }
    }

    fn ring(spine: &Curve, at: f64, flip: bool) -> Curve {
        let tangent = spine.derivative(at).normalized().expect("a tangent");
        let z = if flip { -tangent } else { tangent };
        Curve::Circle(Circle::new(
            Frame::new(spine.eval(at), z, Vec3::Z).expect("not parallel"),
            0.5,
        ))
    }

    #[test]
    fn a_ring_about_a_line_sweeps_a_cylinder_and_about_a_circle_a_torus() {
        let line = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.6, 0.8, 0.0)));
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            3.0,
        ));
        for flip in [false, true] {
            for (at, to) in [(0.5, 4.0), (2.0, -1.0)] {
                for twist in [Twist::Rate(0.0), Twist::Rate(0.7), Twist::Rate(-1.1)] {
                    let profile = ring(&line, at, flip);
                    let s =
                        profile.sweep_along(0.0, TAU, &SweepMotion::new(line.clone(), Vec3::Z, at, twist), to, 1e-6);
                    assert!(matches!(s.surface, Surface::Cylinder(_)), "{}", s.surface);
                    check_swept(&profile, &line, (at, to), twist, &s);
                    let profile = ring(&circle, at, flip);
                    let s = profile.sweep_along(
                        0.0,
                        TAU,
                        &SweepMotion::new(circle.clone(), Vec3::Z, at, twist),
                        to,
                        1e-6,
                    );
                    assert!(matches!(s.surface, Surface::Torus(_)), "{}", s.surface);
                    check_swept(&profile, &circle, (at, to), twist, &s);
                }
            }
        }
    }

    #[test]
    fn every_other_curve_sweeps_a_sweep_surface() {
        let ellipse = Curve::Ellipse(Ellipse::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            4.0,
            2.5,
        ));
        let line = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.6, 0.8, 0.0)));
        // A ring off the spine, and one about an ellipse.
        let off = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(1.0, 0.0, 1.0), Vec3::X, Vec3::Z).expect("a frame"),
            0.5,
        ));
        for (profile, spine, span) in [
            (off, line, (0.0, 3.0)),
            (ring(&ellipse, 0.4, false), ellipse.clone(), (0.4, 1.5)),
            (ring(&ellipse, 1.5, true), ellipse, (1.5, 0.4)),
        ] {
            for twist in [Twist::Rate(0.0), Twist::Rate(0.9)] {
                let s = profile.sweep_along(
                    0.0,
                    TAU,
                    &SweepMotion::new(spine.clone(), Vec3::Z, span.0, twist),
                    span.1,
                    1e-6,
                );
                assert!(matches!(s.surface, Surface::Sweep(_)), "{}", s.surface);
                check_swept(&profile, &spine, span, twist, &s);
            }
        }
    }

    #[test]
    fn a_line_without_twist_sweeps_a_plane_along_a_line_and_a_cone_or_a_cylinder_about_a_circle() {
        let check = |profile: &Curve, spine: &Curve, (at, to): (f64, f64), twist: Twist| {
            let s = profile.sweep_along(0.0, 5.6, &SweepMotion::new(spine.clone(), Vec3::Z, at, twist), to, 1e-6);
            check_swept(profile, spine, (at, to), twist, &s);
            s.surface
        };
        // Along a straight spine a line across it and an oblique one sweep planes, a twisted one a sweep surface.
        let path = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.6, 0.8, 0.0)));
        for direction in [Vec3::Z, Vec3::new(0.0, 0.6, 0.8)] {
            let line = Curve::Line(Line::new(Vec3::new(1.5, 0.5, 0.0), direction));
            for span in [(0.5, 4.0), (2.0, -1.0)] {
                assert!(matches!(check(&line, &path, span, Twist::Rate(0.0)), Surface::Plane(_)));
                assert!(matches!(check(&line, &path, span, Twist::Rate(0.4)), Surface::Sweep(_)));
            }
        }
        // About a circle of radius 3 in z = 0 a ruling leaning towards the axis sweeps a cone, one along the axis a
        // cylinder; one that leans across the axis, or passes it within the range, a sweep surface.
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            3.0,
        ));
        let at = 0.5;
        let foot = circle.eval(at);
        let radial = Vec3::new(foot.x, foot.y, 0.0).normalized().expect("off the axis");
        let (s, c) = sin_cos(0.2);
        let ruling = |direction: Vec3| Curve::Line(Line::new(foot, direction));
        for span in [(at, 4.0), (at, -1.0)] {
            let cone = check(&ruling(Vec3::Z * c - radial * s), &circle, span, Twist::Rate(0.0));
            assert!(matches!(cone, Surface::Cone(_)), "{cone}");
            let cylinder = check(&ruling(Vec3::Z), &circle, span, Twist::Rate(0.0));
            assert!(matches!(cylinder, Surface::Cylinder(_)), "{cylinder}");
            let across = check(&ruling(radial), &circle, span, Twist::Rate(0.0));
            assert!(matches!(across, Surface::Sweep(_)), "{across}");
            let passing = check(&ruling(-radial), &circle, span, Twist::Rate(0.0));
            assert!(matches!(passing, Surface::Sweep(_)), "{passing}");
            let twisted = check(&ruling(Vec3::Z * c - radial * s), &circle, span, Twist::Rate(0.3));
            assert!(matches!(twisted, Surface::Sweep(_)), "{twisted}");
        }
    }

    #[test]
    fn a_line_along_the_axis_of_a_helix_sweeps_a_cylinder_and_every_other_line_a_sweep_surface() {
        let check = |profile: &Curve, spine: &Curve, (at, to): (f64, f64), twist: Twist| {
            let s = profile.sweep_along(0.0, 5.6, &SweepMotion::new(spine.clone(), Vec3::Z, at, twist), to, 1e-6);
            check_swept(profile, spine, (at, to), twist, &s);
            s.surface
        };
        // Helices of radius 3 about z from (3, 0, 0), rising 4 per turn over two turns, either way round, and one on a
        // cone; the lines start half a unit beside the helix, out from the axis.
        let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
        let helix =
            |left: bool, taper: f64| Curve::Surface(Arc::new(SurfaceCurve::helix(&axis, 3.0, 8.0, 2.0, left, taper)));
        let at = 0.25;
        for left in [false, true] {
            let spine = helix(left, 0.0);
            let foot = spine.eval(at);
            let radial = Vec3::new(foot.x, foot.y, 0.0).normalized().expect("off the axis");
            let beside = foot + radial * 0.5;
            // Along the axis, up or down it, over more than a turn forwards and backwards: the cylinder of radius 3.5.
            for direction in [Vec3::Z, -Vec3::Z] {
                for span in [(at, 0.9), (at, 0.0)] {
                    let along = check(
                        &Curve::Line(Line::new(beside, direction)),
                        &spine,
                        span,
                        Twist::Rate(0.0),
                    );
                    let Surface::Cylinder(cylinder) = &along else {
                        panic!("a cylinder, got {along}")
                    };
                    assert!((cylinder.radius() - 3.5).abs() < 1e-12, "{along}");
                }
            }
            let across = check(
                &Curve::Line(Line::new(beside, radial)),
                &spine,
                (at, 0.9),
                Twist::Rate(0.0),
            );
            assert!(matches!(across, Surface::Sweep(_)), "{across}");
            let twisted = check(
                &Curve::Line(Line::new(beside, Vec3::Z)),
                &spine,
                (at, 0.9),
                Twist::Rate(0.3),
            );
            assert!(matches!(twisted, Surface::Sweep(_)), "{twisted}");
        }
        // On a cone the motion is no screw: a line along the axis does not keep its distance from it.
        let tapered = helix(false, 0.1);
        let foot = tapered.eval(at);
        let radial = Vec3::new(foot.x, foot.y, 0.0).normalized().expect("off the axis");
        let on_cone = check(
            &Curve::Line(Line::new(foot + radial * 0.5, Vec3::Z)),
            &tapered,
            (at, 0.9),
            Twist::Rate(0.0),
        );
        assert!(matches!(on_cone, Surface::Sweep(_)), "{on_cone}");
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
            let (p, shift) = on_plane(&curve, &plane, 0.0, TAU);
            assert!(shift < 1e-12, "{curve:?} moves by {shift}");
            let back = on(&p, &plane);
            for i in 0..=10 {
                let t = TAU * i as f64 / 10.0;
                let uv = p.eval(t);
                assert!(
                    plane.eval(uv.x, uv.y).coincides(curve.eval(t), 1e-12),
                    "on_plane at {t}"
                );
                assert!(back.eval(t).coincides(curve.eval(t), 1e-12), "on at {t}");
            }
        }
    }

    #[test]
    #[should_panic(expected = "does not lie provably in the plane within the linear resolution over [0, 1000]")]
    fn a_line_leaving_the_plane_over_its_range_is_a_bug_though_its_origin_lies_on_it() {
        // Tilted by 10⁻⁷ from its origin on the plane: 10⁻⁴ off at the end of the range.
        let plane = Plane::new(frame());
        let f = plane.frame();
        let rising = Curve::Line(Line::new(
            f.origin(),
            (f.x() + f.z() * 1e-7).normalized().expect("not zero"),
        ));
        on_plane(&rising, &plane, 0.0, 1000.0);
    }

    #[test]
    fn on_plane_returns_how_far_it_moves_the_points() {
        // A circle of radius 16 tilted by 4·10⁻¹¹ and lifted by 10⁻¹⁰: its points move by up to 7.4·10⁻¹⁰.
        let plane = Plane::new(frame());
        let f = plane.frame();
        let tilted = Frame::new(f.origin() + f.z() * 1e-10, f.z() + f.x() * 4e-11, f.x()).expect("not parallel");
        let circle = Curve::Circle(Circle::new(tilted, 16.0));
        let (p, shift) = on_plane(&circle, &plane, 0.0, TAU);
        let moved = (0..=64)
            .map(|k| {
                let t = TAU * k as f64 / 64.0;
                let uv = p.eval(t);
                plane.eval(uv.x, uv.y).dist(circle.eval(t))
            })
            .fold(0.0, f64::max);
        // The bound in exact arithmetic is the largest move itself; the evaluations of both curves round by some ulps
        // of their coordinates (about 16), far below the move.
        let rounding = 1e-13;
        assert!(
            moved <= shift + rounding && shift < 1e-9,
            "moved {moved}, bound {shift}"
        );
    }

    #[test]
    #[should_panic(expected = "does not lie provably in the plane")]
    fn a_curve_outside_the_plane_is_a_bug() {
        let plane = Plane::new(frame());
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel"),
            1.0,
        ));
        on_plane(&circle, &plane, 0.0, TAU);
    }

    #[test]
    fn in_plane_is_on_plane_where_the_curve_lies_in_the_plane() {
        let plane = Plane::new(frame());
        let f = plane.frame();
        let circle = Curve::Circle(Circle::new(Frame::from_axes(f.origin(), f.x(), f.y(), f.z()), 1.5));
        assert_eq!(
            circle.in_plane(&plane, 0.0, TAU),
            Some(on_plane(&circle, &plane, 0.0, TAU))
        );
    }

    #[test]
    fn in_plane_is_empty_for_a_curve_whose_points_leave_the_plane_beyond_the_resolution() {
        let plane = Plane::new(frame());
        let f = plane.frame();
        // Tilted so that its rim rises 1.5 times the resolution, or lifted by 100 times it.
        let tilted = Frame::new(f.origin(), f.z() + f.x() * LINEAR_RESOLUTION, f.x()).expect("not parallel");
        let lifted = Frame::from_axes(f.origin() + f.z() * 1e-3, f.x(), f.y(), f.z());
        for frame in [tilted, lifted] {
            assert_eq!(Curve::Circle(Circle::new(frame, 1.5)).in_plane(&plane, 0.0, TAU), None);
        }
        let side = Curve::Line(Line::new(f.origin(), f.z()));
        assert_eq!(side.in_plane(&plane, 0.0, 1.0), None);
    }

    #[test]
    fn a_tilt_counts_by_its_lever() {
        let plane = Plane::new(frame());
        let f = plane.frame();
        // A circle tilted by 4·10⁻¹¹, as a plane of a sweep from the residues of a sketch: 6.4·10⁻¹⁰ off with a radius
        // of 16, in the plane.
        let slight = Frame::new(f.origin(), f.z() + f.x() * 4e-11, f.x()).expect("not parallel");
        let circle = Curve::Circle(Circle::new(slight, 16.0));
        assert_eq!(
            circle.in_plane(&plane, 0.0, TAU),
            Some(on_plane(&circle, &plane, 0.0, TAU))
        );
        // A line tilted by 10⁻⁷ lies in the plane over a range of 1 (10⁻⁷ off) but not over one of 1000 (10⁻⁴).
        let rising = Curve::Line(Line::new(
            f.origin(),
            (f.x() + f.z() * 1e-7).normalized().expect("not zero"),
        ));
        assert!(rising.in_plane(&plane, 0.0, 1.0).is_some());
        assert_eq!(rising.in_plane(&plane, 0.0, 1000.0), None);
    }

    /// The largest distance from `plane` of the points of `curve` at 4096 places of [t0, t1].
    fn sampled_height(curve: &Curve, plane: &Plane, t0: f64, t1: f64) -> f64 {
        let f = plane.frame();
        (0..=4096)
            .map(|k| f.local(curve.eval(t0 + (t1 - t0) * k as f64 / 4096.0)).z.abs())
            .fold(0.0, f64::max)
    }

    #[test]
    fn the_move_of_an_ellipse_onto_the_plane_is_its_largest_height_tilted_about_either_axis() {
        // An ellipse of radii 3 and 1, lifted by 10⁻⁷ and tilted by 10⁻⁶ about its minor axis (its major end rises)
        // or about its major axis (its minor end rises): the bound is the largest height in both, a closed form.
        let plane = Plane::new(frame());
        let f = plane.frame();
        let lift = 1e-7;
        let tilt = 1e-6;
        for (axis, factor) in [(f.x(), 1.0), (f.y(), 1.0 / 3.0)] {
            let normal = (f.z() + axis * tilt).normalized().expect("not zero");
            let frame = Frame::new(f.origin() + f.z() * lift, normal, f.x()).expect("not parallel");
            let ellipse = Curve::Ellipse(Ellipse::new(frame, 3.0, 1.0));
            let (_, bound) = ellipse
                .in_plane(&plane, 0.0, TAU)
                .expect("the ellipse lies in the plane");
            let sampled = sampled_height(&ellipse, &plane, 0.0, TAU);
            assert!(sampled <= bound * (1.0 + 1e-9), "{sampled} above {bound}");
            let rise = tilt * 3.0 * factor + lift;
            assert!(
                (sampled - rise).abs() < 1e-3 * rise && (bound - rise).abs() < 1e-3 * rise,
                "sampled {sampled}, bound {bound}, expected {rise}"
            );
        }
    }

    #[test]
    fn the_move_of_a_rational_arc_onto_the_plane_is_bounded_by_its_control_points() {
        // A quarter of a unit circle as a rational quadratic, tilted by 10⁻⁶ about x: its middle control point lies
        // off the arc, at the corner of the square, and bounds the height above the arc's own largest one.
        let plane = Plane::new(frame());
        let f = plane.frame();
        let tilted = |p: Vec3| f.origin() + f.x() * p.x + f.y() * p.y + f.z() * (1e-6 * p.y);
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let points = vec![
            tilted(Vec3::new(1.0, 0.0, 0.0)),
            tilted(Vec3::new(1.0, 1.0, 0.0)),
            tilted(Vec3::new(0.0, 1.0, 0.0)),
        ];
        let weights = vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0];
        let arc = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, weights).expect("regular"),
        ));
        let (_, bound) = arc.in_plane(&plane, 0.0, 1.0).expect("the arc lies in the plane");
        let sampled = sampled_height(&arc, &plane, 0.0, 1.0);
        assert!(sampled <= bound, "{sampled} above {bound}");
        assert!(
            (bound - 1e-6).abs() < 1e-15 && (sampled - 1e-6).abs() < 1e-12,
            "{sampled} and {bound}"
        );
    }

    /// A segment as a NURBS curve over the knots [0, 1] with both control points in the plane of `frame()`.
    fn segment_in_the_plane() -> (Curve, Plane) {
        let plane = Plane::new(frame());
        let f = plane.frame();
        let knots = KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots");
        let points = vec![f.origin(), f.origin() + f.x()];
        let segment = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ));
        (segment, plane)
    }

    #[test]
    fn a_nurbs_curve_beyond_the_range_of_its_knots_lies_in_the_plane_where_its_extension_does() {
        // Its control points lie in the plane, and so does its extension beyond its knots, a ray along its end
        // tangent; the same segment lifted at one end leaves it along its extension.
        let (segment, plane) = segment_in_the_plane();
        let (image, shift) = segment
            .in_plane(&plane, 0.0, 2.0)
            .expect("the extension lies in the plane");
        assert!(shift < 1e-12, "{shift}");
        // The image continues as the curve does: beyond the knots it is the image of the extension.
        let uv = image.eval(2.0);
        assert!(plane.eval(uv.x, uv.y).coincides(segment.eval(2.0), 1e-12));
        assert!(segment.in_plane(&plane, -1.0, 1.0).is_some());
        assert!(segment.in_plane(&plane, 0.0, 1.0).is_some());
        let f = plane.frame();
        let knots = KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots");
        let points = vec![f.origin(), f.origin() + f.x() + f.z() * (LINEAR_RESOLUTION / 2.0)];
        let rising = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ));
        assert!(rising.in_plane(&plane, 0.0, 1.0).is_some());
        assert_eq!(rising.in_plane(&plane, 0.0, 4.0), None);
    }

    #[test]
    fn a_tilted_circle_leaves_the_plane_once_its_rim_rises_beyond_the_resolution() {
        // Tilts of a circle of radius 2 from half to twice the one at which its rim rises by the resolution: in the
        // plane up to it, out of it beyond, with exactly one change.
        let plane = Plane::new(frame());
        let f = plane.frame();
        let radius = 2.0;
        let limit = LINEAR_RESOLUTION / radius;
        let steps = 16;
        let inside: Vec<bool> = (0..=steps)
            .map(|k| {
                let tilt = limit * (0.5 + 1.5 * k as f64 / steps as f64);
                let axis = (f.z() + f.x() * tilt).normalized().expect("not zero");
                let frame = Frame::new(f.origin(), axis, f.x()).expect("not parallel");
                Curve::Circle(Circle::new(frame, radius))
                    .in_plane(&plane, 0.0, TAU)
                    .is_some()
            })
            .collect();
        let changes = inside.windows(2).filter(|w| w[0] != w[1]).count();
        assert!(inside[0] && !inside[steps] && changes == 1, "{inside:?}");
        // The change lies at the limit within the precision of the decision, a tenth of it: the step before it below
        // the limit, the first one not proven in the plane within a tenth of it.
        let first_out = inside.iter().position(|x| !x).expect("a step out of the plane");
        let at = |k: usize| 0.5 + 1.5 * k as f64 / steps as f64;
        assert!(
            at(first_out - 1) <= 1.0 && (at(first_out) - 1.0).abs() <= 1.0 / pm_numerics::TENTH,
            "the change at {}",
            at(first_out)
        );
    }

    #[test]
    fn the_cylinder_of_a_circle_given_in_a_mirrored_frame_keeps_its_parametrization() {
        // A circle holds its frame right-handed: given in a mirrored one, it runs the same way about the axis turned
        // around. Its cylinder stands on that frame, so that u is the parameter of the circle and the normal points
        // away from the axis; v then runs against the vector.
        let f = frame();
        let mirrored = Frame::from_axes(f.origin(), f.y(), f.x(), f.z());
        let circle = Circle::new(mirrored, 1.0);
        assert_eq!(*circle.frame(), Frame::from_axes(f.origin(), f.y(), f.x(), -f.z()));
        let curve = Curve::Circle(circle);
        let vector = f.z();
        let e = extrude(&curve, vector, LINEAR_RESOLUTION);
        let Surface::Cylinder(c) = &e.surface else {
            panic!("a circle along its axis sweeps a cylinder");
        };
        assert_eq!(*c, Cylinder::new(*circle.frame(), 1.0));
        assert!(!c.frame().is_mirrored());
        check(&curve, vector, &e, 1e-12);
    }

    /// The curve on the surface by its curve in the parameter plane lies on `curve` within the fit over [t0, t1].
    fn follows(curve: &Curve, surface: &Surface, pcurve: &PCurve, t0: f64, t1: f64) {
        for i in 0..=40 {
            let t = t0 + (t1 - t0) * i as f64 / 40.0;
            let uv = pcurve.eval(t);
            assert!(
                surface.eval(uv.x, uv.y).dist(curve.eval(t)) < 2.0 * FIT_ACCURACY,
                "at {t}: {:?} against {:?}",
                surface.eval(uv.x, uv.y),
                curve.eval(t)
            );
        }
    }

    #[test]
    fn a_curve_on_a_sweep_along_a_continued_spline_is_found_over_the_range_of_its_definition() {
        // A ring of radius 0.5 swept along a spline that continues beyond its knots, without end in its domain: the
        // ring at the start of the spine lies on the surface, and its curve there is sought without a start value.
        let points = [Vec3::ZERO, Vec3::new(4.0, 1.0, 0.0), Vec3::new(8.0, -1.0, 0.0)];
        let nodes = pm_geometry::centripetal_nodes(&points);
        let spine = Curve::Nurbs(Arc::new(
            NurbsCurve::interpolating(&nodes, &points, pm_geometry::CubicEnds::Open([None, None])).expect("regular"),
        ));
        assert!(
            spine
                .domain(f64::NEG_INFINITY, f64::INFINITY)
                .range
                .is_none_or(|d| !d.hi().is_finite())
        );
        let profile = ring(&spine, 0.0, false);
        let sweep = Surface::Sweep(Arc::new(SweepSurface::new(
            profile.clone(),
            spine,
            Vec3::Z,
            0.0,
            Twist::Rate(0.0),
        )));
        let (pcurve, error) = profile.pcurve_on(&sweep, 0.0, TAU, true).expect("a smooth curve");
        assert!(error <= FIT_ACCURACY);
        follows(&profile, &sweep, &pcurve, 0.0, TAU);
    }

    #[test]
    fn an_ellipse_on_a_cylinder_is_fitted_periodic_with_its_winding() {
        // The plane y + z = 0 cuts the cylinder of radius 2 about z in an ellipse with the semi-axes 2√2 and 2.
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            2.0,
        ));
        let major = Vec3::new(0.0, 1.0, -1.0).normalized().expect("not zero");
        let frame = Frame::from_axes(Vec3::ZERO, major, Vec3::X, major.cross(Vec3::X));
        let ellipse = Curve::Ellipse(Ellipse::new(frame, 2.0 * std::f64::consts::SQRT_2, 2.0));
        let (closed, error) = ellipse.pcurve_on(&cylinder, 0.0, TAU, true).expect("a smooth curve");
        assert!(error <= FIT_ACCURACY);
        assert_eq!(closed.period(), None, "it winds once around the cylinder");
        let PCurve::Nurbs2(n) = &closed else {
            panic!("a fitted curve");
        };
        assert!((n.winding().x.abs() - TAU).abs() < 1e-12 && n.winding().y == 0.0);
        follows(&ellipse, &cylinder, &closed, -1.0, 9.0);
        let (open, _) = ellipse.pcurve_on(&cylinder, 0.5, 2.0, false).expect("a smooth curve");
        follows(&ellipse, &cylinder, &open, 0.5, 2.0);
    }

    #[test]
    fn an_exact_curve_on_a_surface_continues_itself_beyond_its_edge() {
        // A line on the plane z = 0 with its exact curve there, continued from [0, 1] to [−1, 1]: the same curve, which
        // the fit over the range (the general case) follows within the linear resolution.
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let line = Curve::Line(Line::new(Vec3::new(1.0, 2.0, 0.0), Vec3::X));
        let exact = PCurve::Line2(Line2::new(Vec2::new(1.0, 2.0), Vec2::new(1.0, 0.0)));
        let (kept, deviation) = line
            .continued_pcurve(&plane, &exact, (-1.0, 1.0), 1.0, LINEAR_RESOLUTION)
            .expect("an exact curve");
        assert!(matches!(kept, PCurve::Line2(_)) && deviation < 1e-14);
        let (general, _) = line.pcurve_on(&plane, -1.0, 1.0, false).expect("a smooth curve");
        for i in 0..=8 {
            let t = -1.0 + 0.25 * f64::from(i);
            assert!((kept.eval(t) - general.eval(t)).length() <= LINEAR_RESOLUTION, "at {t}");
        }
    }

    #[test]
    fn a_fitted_curve_on_a_surface_is_fitted_again_beyond_its_edge_in_its_period() {
        // The ellipse of the plane y + z = 0 on the cylinder of radius 2 about z, fitted over [0.5, 2] and moved by a
        // turn, continued to [0.5, 3]: beyond 2 the fit leaves the ellipse, so the curve is fitted again over the whole
        // range, in the turn where the given curve lies at 0.5.
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            2.0,
        ));
        let major = Vec3::new(0.0, 1.0, -1.0).normalized().expect("not zero");
        let frame = Frame::from_axes(Vec3::ZERO, major, Vec3::X, major.cross(Vec3::X));
        let ellipse = Curve::Ellipse(Ellipse::new(frame, 2.0 * std::f64::consts::SQRT_2, 2.0));
        let (edge, _) = ellipse.pcurve_on(&cylinder, 0.5, 2.0, false).expect("a smooth curve");
        let turned = edge.shifted(Vec2::new(TAU, 0.0));
        assert!(ellipse.deviation_on_surface(&cylinder, &turned, 0.5, 3.0) > LINEAR_RESOLUTION);
        let (continued, deviation) = ellipse
            .continued_pcurve(&cylinder, &turned, (0.5, 3.0), 0.5, LINEAR_RESOLUTION)
            .expect("a smooth curve");
        assert!(deviation <= pm_geometry::FIT_TRUE_ACCURACY);
        follows(&ellipse, &cylinder, &continued, 0.5, 3.0);
        assert!(
            (continued.eval(0.5) - turned.eval(0.5)).length() <= LINEAR_RESOLUTION,
            "in the turn of the given curve"
        );
    }

    /// The sphere of radius 10 about the origin with its poles on the z axis.
    fn polar_sphere() -> Surface {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        Surface::Sphere(Sphere::new(frame, 10.0))
    }

    /// The great circle of [`polar_sphere`] from +x over the north pole, with its curve on the sphere up to there: the
    /// meridian u = 0 with v = t.
    fn over_the_pole() -> (Curve, PCurve) {
        let frame = Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).expect("not parallel");
        let meridian = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y));
        (Curve::Circle(Circle::new(frame, 10.0)), meridian)
    }

    #[test]
    fn a_meridian_continued_from_a_pole_leaves_it_half_a_turn_on() {
        let sphere = polar_sphere();
        let (circle, meridian) = over_the_pole();
        let range = (FRAC_PI_2, FRAC_PI_2 + 0.5);
        // The curve as given lies on the circle there too, but beyond the domain of the sphere.
        assert!(circle.deviation_on_surface(&sphere, &meridian, range.0, range.1) < 1e-12);
        assert!(!sphere.holds_pcurve(&meridian, range, LINEAR_RESOLUTION));
        let (continued, deviation) = circle
            .continued_pcurve(&sphere, &meridian, range, FRAC_PI_2, LINEAR_RESOLUTION)
            .expect("the meridian on the other side");
        assert!(matches!(continued, PCurve::Line2(_)) && deviation < 1e-12);
        assert!(sphere.holds_pcurve(&continued, range, LINEAR_RESOLUTION));
        follows(&circle, &sphere, &continued, range.0, range.1);
        // The fit, the general case, gives the same curve up to whole turns.
        let (fitted, _) = circle
            .pcurve_on(&sphere, range.0, range.1, false)
            .expect("a smooth curve");
        for k in 1..=4 {
            let t = part_bound(range.0, range.1, 4, k);
            let apart = continued.eval(t) - fitted.eval(t);
            let turns = (apart.x / TAU).round() * TAU;
            assert!((apart - Vec2::new(turns, 0.0)).length() <= LINEAR_RESOLUTION, "at {t}");
        }
    }

    #[test]
    fn a_circle_beside_the_centre_is_fitted_again_beyond_a_pole() {
        // The circle in which a plane through the north pole that leans against the axis cuts the sphere: no meridian.
        let sphere = polar_sphere();
        let normal = Vec3::new(0.0, -0.8, 0.6);
        let pole = Vec3::Z * 10.0;
        let centre = normal * pole.dot(normal);
        let circle = Curve::Circle(Circle::new(
            Frame::new(centre, normal, pole - centre).expect("not parallel"),
            pole.dist(centre),
        ));
        let (up_to, _) = circle.pcurve_on(&sphere, -0.5, 0.0, false).expect("a smooth curve");
        let (continued, deviation) = circle
            .continued_pcurve(&sphere, &up_to, (0.0, 0.5), 0.0, LINEAR_RESOLUTION)
            .expect("a smooth curve from the pole");
        assert!(deviation <= LINEAR_RESOLUTION);
        assert!(sphere.holds_pcurve(&continued, (0.0, 0.5), LINEAR_RESOLUTION));
        follows(&circle, &sphere, &continued, 0.0, 0.5);
    }

    #[test]
    fn no_curve_of_the_parameter_plane_continues_past_a_pole_or_an_apex() {
        let (circle, meridian) = over_the_pole();
        let past = circle.continued_pcurve(&polar_sphere(), &meridian, (1.0, 2.0), 1.0, LINEAR_RESOLUTION);
        assert!(matches!(past, Err(IntersectionError::NotConverged(_))), "{past:?}");
        // A ruling of a cone that runs on beyond its apex, onto the other half of the cone, which is not this surface.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cone = Surface::Cone(pm_geometry::Cone::new(frame, 1.0, 0.5));
        let apex = cone.poles()[0].at;
        let ruling = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y));
        let direction = cone.derivatives(0.0, 0.0, 1).at(0, 1);
        let line = Curve::Line(Line::new(cone.eval(0.0, 0.0), direction));
        for range in [(apex - 1.0, apex + 1.0), (apex - 1.0, apex)] {
            let past = line.continued_pcurve(&cone, &ruling, range, range.1, LINEAR_RESOLUTION);
            assert!(
                matches!(past, Err(IntersectionError::NotConverged(_))),
                "{range:?}: {past:?}"
            );
        }
        assert_eq!(
            line.poles_passed(&cone, apex - 1.0, apex + 1.0, LINEAR_RESOLUTION)
                .len(),
            1
        );
    }

    #[test]
    fn a_curve_passes_the_poles_inside_its_range_in_its_order() {
        let sphere = polar_sphere();
        let (circle, _) = over_the_pole();
        let passed = circle.poles_passed(&sphere, 0.0, 6.0, LINEAR_RESOLUTION);
        assert_eq!(passed.len(), 2, "{passed:?}");
        assert!((passed[0] - FRAC_PI_2).abs() < 1e-9 && (passed[1] - 3.0 * FRAC_PI_2).abs() < 1e-9);
        // An end at a pole is no passage; a circle beside the poles and a surface without poles have none.
        assert!(
            circle
                .poles_passed(&sphere, FRAC_PI_2, 2.0, LINEAR_RESOLUTION)
                .is_empty()
        );
        let equator = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
            10.0,
        ));
        assert!(equator.poles_passed(&sphere, 0.0, 6.0, LINEAR_RESOLUTION).is_empty());
        let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("frame")));
        assert!(circle.poles_passed(&plane, 0.0, 6.0, LINEAR_RESOLUTION).is_empty());
    }

    /// The quarter of the cylinder of radius 2 about z between the x and the y axis, z from −3 to 0, as a rational
    /// quadratic NURBS surface; the cylinder itself; and the ellipse of the plane y + z = 0 on both, whose arc over
    /// [0.2, 1.3] lies on the quarter.
    fn quarter_cylinder() -> (Surface, Surface, Curve) {
        let clamped = |degree: usize| {
            let mut knots = vec![0.0; degree + 1];
            knots.extend(std::iter::repeat_n(1.0, degree + 1));
            Arc::new(pm_geometry::KnotVector::new(degree, knots, false).expect("valid knots"))
        };
        let arc = [
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ];
        let (mut points, mut weights) = (Vec::new(), Vec::new());
        for (i, p) in arc.iter().enumerate() {
            for z in [-3.0, 0.0] {
                points.push(*p + Vec3::new(0.0, 0.0, z));
                weights.push(if i == 1 { std::f64::consts::FRAC_1_SQRT_2 } else { 1.0 });
            }
        }
        let nurbs = pm_geometry::NurbsSurface::new(clamped(2), clamped(1), points, weights).expect("a regular surface");
        let cylinder = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            2.0,
        ));
        let major = Vec3::new(0.0, 1.0, -1.0).normalized().expect("not zero");
        let frame = Frame::from_axes(Vec3::ZERO, major, Vec3::X, major.cross(Vec3::X));
        let ellipse = Curve::Ellipse(Ellipse::new(frame, 2.0 * std::f64::consts::SQRT_2, 2.0));
        (Surface::Nurbs(Arc::new(nurbs)), cylinder, ellipse)
    }

    /// A plane with nonuniform section parameters and a point near the start of its first section.
    fn nonuniform_section() -> (Surface, Vec3) {
        // The section has x(u) = u + 7u². Its stationary continuation at u = −1/14
        // attracts the distance solve from u = 0 for x = 1/8.
        const LENGTH: f64 = 8.0;
        const END_SPEED: f64 = 15.0;
        let section = |z| {
            let line = Curve::Line(Line::new(Vec3::Z * z, Vec3::X));
            cubic_piece(line, 0.0, LENGTH, (1.0 / LENGTH, END_SPEED / LENGTH))
        };
        let loft = LoftSurface::new(vec![section(0.0), section(1.0)], LoftBlend::new(&[0.0, 1.0]));
        (Surface::Loft(Arc::new(loft)), Vec3::X * LENGTH.recip())
    }

    #[test]
    fn the_foot_on_a_shifted_section_accounts_for_the_normal_displacement() {
        let (surface, point) = nonuniform_section();
        let plane = |normal| Surface::Plane(Plane::new(Frame::new(point, normal, Vec3::Y).expect("a frame")));
        let (wall, floor) = (plane(Vec3::X), plane(Vec3::Z));
        let side = |surface, distance| crate::AtDistance {
            surface,
            distance,
            near: Vec2::ZERO,
        };
        let found = crate::MeetingPoint::beside_feet([side(&surface, 1.0), side(&wall, 0.0), side(&floor, 0.0)])
            .expect("the three shifted tangent planes are perpendicular");
        assert!(found.position.coincides(point - Vec3::Y, PROJECTION_TARGET));
        let uv = found.feet[0];
        assert!(surface.eval(uv.x, uv.y).coincides(point, PROJECTION_TARGET));
    }

    #[test]
    fn a_foot_on_a_loft_section_follows_the_line_through_a_change_of_speed() {
        let (surface, point) = nonuniform_section();
        let inverse = Inverse::new(&surface);
        let uv = inverse.foot_from(point, Vec2::ZERO);
        assert!(surface.eval(uv.x, uv.y).coincides(point, PROJECTION_TARGET), "{uv:?}");
        let continued = Vec2::new(1.0, 2.0);
        let outside = surface.eval(continued.x, continued.y);
        let uv = inverse.foot_from(outside, continued);
        assert!((uv - continued).length() <= PROJECTION_TARGET);
    }

    #[test]
    fn a_stationary_place_a_little_nearer_than_the_start_is_no_foot() {
        // Along the section the distance solve from u = 0 runs to its stationary continuation, 0.16 from the point; the
        // way it goes across the sections meanwhile brings it nearer than its start, which lies 0.17 off.
        let (surface, on_section) = nonuniform_section();
        let across = Vec3::Z * 0.12;
        let point = on_section + across;
        let start = Vec2::ZERO;
        let stationary = Vec2::new(-1.0 / 14.0, across.z);
        let off = |uv: Vec2| surface.eval(uv.x, uv.y).dist(point);
        assert!(
            off(stationary) < off(start),
            "the stationary place is the nearer of the two"
        );
        let uv = Inverse::new(&surface).foot_from(point, start);
        assert!(off(uv) <= PROJECTION_TARGET, "{uv:?} lies {} off", off(uv));
    }

    #[test]
    fn the_inverse_prepares_the_general_projection_only_for_the_surfaces_projected_by_it() {
        // A point held to the wider region of a sweep surface (a wire swept along a circle of radius 4 and twisted by a
        // turn per run) is projected from the cross sections, as a new projection does, and nothing is prepared; on
        // the quarter of a cylinder as a NURBS surface the general projection is prepared once and kept.
        let spine = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
            4.0,
        ));
        let wire = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(4.0, 0.0, 0.0), Vec3::Y, Vec3::X).expect("a frame"),
            1.0,
        ));
        let sweep = Surface::Sweep(Arc::new(SweepSurface::new(
            wire,
            spine,
            Vec3::Z,
            0.0,
            Twist::Turns { turns: 1, runs: 1 },
        )));
        let (nurbs, _, _) = quarter_cylinder();
        let p = Vec3::new(1.0, 4.5, 0.7);
        for (surface, prepared) in [(&sweep, false), (&nurbs, true)] {
            let inverse = Inverse::new(surface);
            let held = inverse.foot_in_held(p);
            assert_eq!(inverse.held.get().is_some(), prepared, "{surface}");
            let region = *inverse
                .held_region
                .get()
                .expect("the region is found on the first call");
            assert_eq!(held, surface_distance::project(surface, p, region).0, "{surface}");
        }
    }

    #[test]
    fn the_inverse_kept_for_a_run_of_points_is_the_inverse_prepared_for_each() {
        // The places of the points of a curve beside the quarter of a cylinder as a NURBS surface, without a place
        // before and from places near and far beside the foot (also beyond the defined range, where the foot is held):
        // the one inverse of the run answers each point as a new inverse does.
        let (nurbs, _, ellipse) = quarter_cylinder();
        let kept = Inverse::new(&nurbs);
        let moved = ellipse.transformed(&Transform::from_translation(Vec3::new(0.3, -0.2, 0.1)));
        for curve in [&ellipse, &moved] {
            for k in 0..=12 {
                let t = 0.1 + 1.3 * f64::from(k) / 12.0;
                for near in [
                    None,
                    Some(Vec2::new(0.3, 0.4)),
                    Some(Vec2::new(-0.5, 1.5)),
                    Some(Vec2::new(3.0, -2.0)),
                ] {
                    let fresh = Inverse::new(&nurbs).at(curve, t, (0.1, 1.4), near);
                    assert_eq!(kept.at(curve, t, (0.1, 1.4), near), fresh, "t = {t}, near {near:?}");
                }
            }
        }
    }

    #[test]
    fn a_curve_on_an_extrusion_or_a_blend_surface_is_fitted_on_it_along_its_own_curve_there() {
        // An oblique line in the parameter plane of an extruded ellipse and of the round of the edge of a box, as a
        // curve on each surface, fitted on that surface again: the general way of the curve in the parameter plane
        // against the special case the curve carries, its own line. The fit lies on the curve within its accuracy and
        // runs along the line at the same parameter.
        let (_, _, ellipse) = quarter_cylinder();
        let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(ellipse, Vec3::Z)));
        let cases = [
            (extrusion, Line2::new(Vec2::new(0.3, -2.0), Vec2::new(0.4, 1.0)), 4.0),
            (
                crate::surface_test_support::box_blend(),
                Line2::new(Vec2::new(1.0, -0.5), Vec2::new(0.8, 0.1)),
                10.0,
            ),
        ];
        for (surface, line, length) in cases {
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), PCurve::Line2(line))));
            let (fitted, error) = curve.pcurve_on(&surface, 0.0, length, false).expect("a smooth curve");
            assert!(error <= FIT_ACCURACY, "{surface}: {error}");
            for k in 0..=16 {
                let t = length * f64::from(k) / 16.0;
                let (a, b) = (fitted.eval(t), line.eval(t));
                assert!(
                    surface.eval(a.x, a.y).dist(curve.eval(t)) <= FIT_ACCURACY,
                    "{surface} at {t}"
                );
                assert!((a - b).length() < 1e-6, "{surface} at {t}: {a:?} against {b:?}");
            }
        }
    }

    /// A side of a square twisted along the y axis by 0.1 per unit: the line x = 1, z from −1 to 1 at y = 0.
    fn twisted_side() -> Surface {
        let profile = Curve::Line(Line::new(Vec3::new(1.0, 0.0, -1.0), Vec3::Z));
        let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
        Surface::Sweep(Arc::new(SweepSurface::new(
            profile,
            spine,
            Vec3::Z,
            0.0,
            Twist::Rate(0.1),
        )))
    }

    #[test]
    fn a_parameter_line_of_a_sweep_surface_lies_on_its_line_in_the_parameter_plane() {
        let s = twisted_side();
        let Surface::Sweep(sweep) = &s else {
            unreachable!("a sweep")
        };
        // The profile moved to v = 3 (a u line) and the path of the point at u = 0.5 (a rail, a v line).
        let lines = [
            (
                sweep.parameter_line(ParameterAxis::U, 3.0).expect("a u line"),
                (0.0, 2.0),
                0,
            ),
            (
                sweep.parameter_line(ParameterAxis::V, 0.5).expect("a v line"),
                (1.0, 8.0),
                1,
            ),
        ];
        for (curve, (t0, t1), varying) in lines {
            let (pcurve, error) = curve.pcurve_on(&s, t0, t1, false).expect("fitted on the sweep surface");
            assert!(error <= FIT_ACCURACY, "{error}");
            for k in 0..=8 {
                let t = t0 + (t1 - t0) * f64::from(k) / 8.0;
                let uv = pcurve.eval(t);
                let fixed = if varying == 0 { uv.y - 3.0 } else { uv.x - 0.5 };
                assert!(fixed.abs() < 1e-6, "{curve} at {t}: {uv:?}");
                assert!(s.eval(uv.x, uv.y).dist(curve.eval(t)) < 1e-6);
            }
        }
    }

    #[test]
    fn the_distance_along_a_curve_is_measured_on_the_whole_surface() {
        // The arc of the ellipse lies on the cylinder and on its quarter as a NURBS surface, from a start beside the
        // first foot; moved off by 0.1 across the axis, it lies beyond at its first point already.
        let (nurbs, cylinder, ellipse) = quarter_cylinder();
        let ts: Vec<f64> = (0..=10).map(|k| 0.2 + 1.1 * k as f64 / 10.0).collect();
        let first = ellipse.eval(ts[0]);
        for surface in [&cylinder, &nurbs] {
            let foot = match surface {
                Surface::Nurbs(n) => surface_distance::project(surface, first, n.knot_range()).0,
                _ => surface.uv_of(first, Vec2::ZERO).expect("analytic"),
            };
            let check = distance_along(&ellipse, surface, &ts, (0.2, 1.3), 1e-9, foot + Vec2::new(0.01, 0.01));
            assert!(matches!(check, DistanceCheck::Within(d) if d < 1e-9), "{check:?}");
            let moved = ellipse.transformed(&Transform::from_translation(Vec3::new(0.1, 0.0, 0.0)));
            let check = distance_along(&moved, surface, &ts, (0.2, 1.3), 1e-3, foot);
            assert!(
                matches!(check, DistanceCheck::Exceeds(p, d) if p == moved.eval(ts[0]) && d > 1e-3),
                "{check:?}"
            );
        }
    }

    #[test]
    fn an_ellipse_on_a_nurbs_cylinder_is_fitted_as_on_the_analytic_one() {
        // The general case (the feet on a NURBS surface) against the special one (the inverse of the cylinder).
        let (nurbs, cylinder, ellipse) = quarter_cylinder();
        let (t0, t1) = (0.2, 1.3);
        let (general, error) = ellipse.pcurve_on(&nurbs, t0, t1, false).expect("a smooth curve");
        assert!(error <= FIT_ACCURACY, "{error}");
        follows(&ellipse, &nurbs, &general, t0, t1);
        let (special, _) = ellipse.pcurve_on(&cylinder, t0, t1, false).expect("a smooth curve");
        follows(&ellipse, &cylinder, &special, t0, t1);
        // The box of the table holds every fitted point within the fit, and is not wider than the curve.
        let uv = ellipse.uv_box_on(&nurbs, t0, t1, 0.0).expect("a smooth curve");
        let fitted = general.bounding_box(t0, t1);
        let grown = uv.expanded(1e-6);
        assert!(
            grown.contains(fitted.min) && grown.contains(fitted.max),
            "{uv:?} against {fitted:?}"
        );
        assert!(fitted.expanded(1e-6).contains(uv.min) && fitted.expanded(1e-6).contains(uv.max));
    }

    #[test]
    fn a_curve_begun_at_a_known_place_is_the_one_found_over_the_whole_surface() {
        // The arc of the ellipse on the quarter of a cylinder as a NURBS surface, whose first point is known only as a
        // place beside it, against the general case, which seeks it over the whole surface.
        let (nurbs, cylinder, ellipse) = quarter_cylinder();
        let (t0, t1) = (0.2, 1.3);
        let (general, _) = ellipse.pcurve_on(&nurbs, t0, t1, false).expect("a smooth curve");
        let near = general.eval(t0) + Vec2::new(0.05, -0.05);
        let (begun, error) = ellipse.pcurve_on_from(&nurbs, t0, t1, near).expect("a smooth curve");
        assert!(error <= FIT_ACCURACY, "{error}");
        follows(&ellipse, &nurbs, &begun, t0, t1);
        for k in 0..=8 {
            let t = t0 + (t1 - t0) * f64::from(k) / 8.0;
            assert!(
                (begun.eval(t) - general.eval(t)).length() < 2.0 * FIT_ACCURACY,
                "at {t}"
            );
        }
        // Around the cylinder the curve begins in the turn of the place that is known.
        let (first, _) = ellipse.pcurve_on(&cylinder, t0, t1, false).expect("a smooth curve");
        let turn = Vec2::new(2.0 * TAU, 0.0);
        let near = first.eval(t0) + turn + Vec2::new(0.3, 0.0);
        let (turned, _) = ellipse.pcurve_on_from(&cylinder, t0, t1, near).expect("a smooth curve");
        follows(&ellipse, &cylinder, &turned, t0, t1);
        assert!((turned.eval(t0) - first.eval(t0) - turn).length() < 1e-9);
    }

    #[test]
    fn the_box_of_a_curve_from_a_pole_grows_without_bound_around_it_and_not_at_all_without_a_reach() {
        let half_angle = FRAC_PI_2 / 3.0;
        let (sin, cos) = sin_cos(half_angle);
        let cone = Surface::Cone(Cone::new(frame(), 0.0, half_angle));
        let f = frame();
        let generator = Curve::Line(Line::new(f.origin(), f.x() * sin + f.z() * cos));
        let plain = generator
            .uv_box_on(&cone, 0.0, 2.0, 0.0)
            .expect("a line along the cone");
        assert!(plain.is_finite(), "{plain:?}");
        assert!(
            plain.min.y.abs() < 1e-12 && (plain.max.y - 2.0).abs() < 1e-12,
            "{plain:?}"
        );
        let near = generator
            .uv_box_on(&cone, 0.0, 2.0, 0.5)
            .expect("a line along the cone");
        assert!(near.min.x.is_infinite() && near.max.x.is_infinite(), "{near:?}");
        assert!((near.max.y - 2.5).abs() < 1e-12, "{near:?}");
    }

    #[test]
    fn the_box_of_a_curve_from_a_pole_without_a_period_stays_finite() {
        // A wedge of a bilinear patch with its pole at the origin: the line along its side v = 0 leaves the pole, where
        // a unit step of v has length zero, and the direction of v has no period that bounds the growth instead.
        let linear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
        let (a, b) = (Vec3::new(1.0, -1.0, 0.0), Vec3::new(1.0, 1.0, 0.0));
        let points = vec![Vec3::ZERO, Vec3::ZERO, a, b];
        let patch = NurbsSurface::new(linear.clone(), linear, points, Vec::new()).expect("regular");
        let patch = Surface::Nurbs(Arc::new(patch));
        let side = Curve::Line(Line::new(Vec3::ZERO, a * (1.0 / a.length())));
        let near = side
            .uv_box_on(&patch, 0.0, a.length(), 0.5)
            .expect("a line along the patch");
        assert!(near.is_finite(), "{near:?}");
        // The range of a search over that box reaches the far side of the patch, and ends there: about the pole the
        // box grows by the width of the patch, but only within its knots, beyond which the patch has no points. The
        // line itself is in the box as its inverse gives it, to the accuracy of a foot.
        const FOOT: f64 = 1e-9;
        assert!(near.min.y.abs() < FOOT && (near.max.y - 1.0).abs() < FOOT, "{near:?}");
        assert!(near.min.x.abs() < FOOT && (near.max.x - 1.0).abs() < FOOT, "{near:?}");
        // Without a reach the box is that of the line, which runs along the side v = 0.
        let plain = side
            .uv_box_on(&patch, 0.0, a.length(), 0.0)
            .expect("a line along the patch");
        assert!(plain.min.y.abs() < FOOT && plain.max.y.abs() < FOOT, "{plain:?}");
    }

    #[test]
    fn the_box_of_a_curve_on_an_analytic_surface_grows_wherever_the_surface_goes() {
        // A plane has no range of its own: the box of a line on it grows by the reach to every side.
        let plane = Surface::Plane(Plane::new(frame()));
        let f = frame();
        let line = Curve::Line(Line::new(f.origin(), f.x()));
        let near = line.uv_box_on(&plane, 0.0, 2.0, 0.5).expect("a line on the plane");
        assert!(
            (near.min.x + 0.5).abs() < 1e-12 && (near.max.x - 2.5).abs() < 1e-12,
            "{near:?}"
        );
        assert!(
            (near.min.y + 0.5).abs() < 1e-12 && (near.max.y - 0.5).abs() < 1e-12,
            "{near:?}"
        );
    }

    #[test]
    fn the_box_of_a_closed_curve_on_a_cylinder_spans_its_winding_and_grows_by_the_reach() {
        // A circle about the axis of the cylinder at the height 1.5, once round: u over a whole period, v constant.
        let f = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let cylinder = Surface::Cylinder(Cylinder::new(f, 2.0));
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 1.5), Vec3::Z, Vec3::X).expect("not parallel"),
            2.0,
        ));
        let uv = circle.uv_box_on(&cylinder, 0.0, TAU, 0.0).expect("a smooth curve");
        assert!((uv.max.x - uv.min.x - TAU).abs() < 1e-12, "{uv:?}");
        assert!(
            (uv.min.y - 1.5).abs() < 1e-12 && (uv.max.y - 1.5).abs() < 1e-12,
            "{uv:?}"
        );
        // A reach of 0.1 is 0.1 along the axis (a unit step in v is 1 long) and 0.05 in the angle (one is 2 long).
        let near = circle.uv_box_on(&cylinder, 0.0, TAU, 0.1).expect("a smooth curve");
        assert!(
            (near.min.y - 1.4).abs() < 1e-12 && (near.max.y - 1.6).abs() < 1e-12,
            "{near:?}"
        );
        assert!((near.max.x - near.min.x - TAU - 0.1).abs() < 1e-12, "{near:?}");
    }

    #[test]
    fn the_box_on_a_surface_holds_the_top_of_a_curve_between_its_samples() {
        // A circle whose samples miss the extremes of its coordinates by 0.19: the frame is turned against the axes of
        // the plane. The parabolas reach them within their error, of the fourth order in the step, about 0.01.
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let (sin, cos) = sin_cos(0.3);
        let radius = 10.0;
        let circle = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::new(sin, cos, 0.0)).expect("not parallel"),
            radius,
        ));
        let uv = circle.uv_box_on(&plane, 0.0, TAU, 0.02).expect("a smooth curve");
        assert!(uv.max.x >= radius && uv.min.x <= -radius, "{uv:?}");
        assert!(uv.max.y >= radius && uv.min.y <= -radius, "{uv:?}");
        assert!(uv.max.x < radius + 0.05 && uv.max.y < radius + 0.05, "{uv:?}");
    }

    #[test]
    fn an_oblique_section_of_a_cylinder_is_a_sinusoid_on_it_as_the_fit() {
        // Oblique planes through a tilted cylinder of radius 2, in both senses of the ellipse: the exact curve in the
        // parameter plane gives the points of the ellipse and the (u, v) of the fit up to whole turns in u.
        let f = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.2, 0.1, 1.0), Vec3::X).expect("not parallel");
        let cylinder = Cylinder::new(f, 2.0);
        let surface = Surface::Cylinder(cylinder);
        for (tilt, flip) in [(0.4, false), (-1.1, true), (0.9, true)] {
            let (s, c) = pm_numerics::sin_cos(tilt);
            let normal = f.z() * c + f.x() * s;
            let plane = Plane::new(Frame::new(f.origin() + f.z() * 0.7, normal, f.y()).expect("not parallel"));
            let minor = f.z().cross(normal).normalized().expect("oblique");
            let major = normal.cross(minor);
            let centre = f.origin() + f.z() * ((plane.frame().origin() - f.origin()).dot(normal) / c);
            let y = if flip { -minor } else { minor };
            let frame = Frame::from_axes(centre, major, y, major.cross(y));
            let ellipse = Curve::Ellipse(Ellipse::new(frame, 2.0 / c.abs(), 2.0));
            let exact = on_cylinder(&ellipse, &cylinder).expect("an oblique section");
            assert!(matches!(exact, PCurve::Sinusoid2(_)));
            let (fitted, _) = ellipse.pcurve_on(&surface, 0.0, TAU, true).expect("a smooth curve");
            for i in 0..=50 {
                let t = TAU * i as f64 / 50.0;
                let uv = exact.eval(t);
                assert!(surface.eval(uv.x, uv.y).dist(ellipse.eval(t)) < 1e-12, "at {t}");
                let d = uv - fitted.eval(t);
                let turns = (d.x / TAU).round();
                assert!((d.x - turns * TAU).abs() < 1e-5 && d.y.abs() < 1e-5, "at {t}: {d:?}");
            }
        }
        // Off the axis, and no ellipse: no exact curve.
        let off = Frame::from_axes(f.origin() + f.x() * 0.01, f.x(), f.y(), f.z());
        assert!(on_cylinder(&Curve::Ellipse(Ellipse::new(off, 2.5, 2.0)), &cylinder).is_none());
        let circle = Curve::Circle(Circle::new(f, 2.0));
        assert!(on_cylinder(&circle, &cylinder).is_none());
    }

    #[test]
    fn a_circle_through_a_pole_takes_the_longitude_along_it_there() {
        // A small circle on the unit sphere through its north pole: the arc from the pole round to it again.
        let sphere = Surface::Sphere(Sphere::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
            1.0,
        ));
        let (s, c) = pm_numerics::sin_cos(0.6);
        // The plane through the pole with the normal tilted by 0.6 from z: the circle's centre at its foot.
        let normal = Vec3::new(s, 0.0, c);
        let centre = normal * normal.dot(Vec3::Z);
        let radius = (Vec3::Z - centre).length();
        let x = (Vec3::Z - centre).normalized().expect("not zero");
        let frame = Frame::from_axes(centre, x, normal.cross(x), normal);
        let circle = Curve::Circle(Circle::new(frame, radius));
        assert!(circle.eval(0.0).dist(Vec3::Z) < 1e-12, "the circle starts at the pole");
        let (pcurve, _) = circle
            .pcurve_on(&sphere, 0.0, TAU, false)
            .expect("smooth between the poles");
        follows(&circle, &sphere, &pcurve, 0.0, TAU);
        let (start, end) = (pcurve.eval(0.0), pcurve.eval(TAU));
        // At the pole the latitude is π/2 up to the fit, which the surface there does not feel in the longitude.
        assert!(
            (start.y - FRAC_PI_2).abs() < 1e-6 && (end.y - FRAC_PI_2).abs() < 1e-6,
            "{start:?} {end:?}"
        );
        // Leaving the pole along −y (u = −π/2) and coming back along +y (u = π/2): the longitudes of the tangents.
        assert!((start.x + FRAC_PI_2).abs() < 1e-6, "{start:?}");
        assert!(
            (pm_geometry::representative_from(end.x, -std::f64::consts::PI, TAU) - FRAC_PI_2).abs() < 1e-6,
            "{end:?}"
        );
    }

    /// The axis of the revolutions in the tests: through (1, 2, 3), tilted.
    fn axis() -> Line {
        Line::new(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(0.2, -0.3, 1.0).normalized().expect("not zero"),
        )
    }

    /// The point (ρ, h) of the half plane of x about [`axis`]: ρ from the axis along x, h along it.
    fn meridian(x: Vec3, rho: f64, h: f64) -> Vec3 {
        let a = axis();
        a.origin() + x * rho + a.direction() * h
    }

    /// A direction perpendicular to [`axis`], the x of the half plane of the curves.
    fn half_plane() -> Vec3 {
        Vec3::new(1.0, 0.5, 0.0)
            .perpendicular_to(axis().direction())
            .normalized()
            .expect("not zero")
    }

    /// `p` turned about [`axis`] by `angle`.
    fn turned(p: Vec3, angle: f64) -> Vec3 {
        let a = axis();
        Transform::from_rotation_about(a.origin(), a.direction(), angle).apply_point(p)
    }

    /// Revolves `curve` over [t0, t1] by `angle` and checks the invariant of [`Revolved`] and its orientation within
    /// `tol`, at the samples off the axis.
    fn check_revolved(curve: &Curve, t0: f64, t1: f64, angle: f64, tol: f64) -> Revolved {
        let r = revolve(curve, t0, t1, &axis(), angle, LINEAR_RESOLUTION).expect("an analytic type");
        let at = |c: &PCurve, x: f64| {
            let uv = c.eval(x);
            r.surface.eval(uv.x, uv.y)
        };
        let a = axis();
        for i in 0..=8 {
            let t = t0 + (t1 - t0) * i as f64 / 8.0;
            let p = curve.eval(t);
            assert!(at(&r.start, t).coincides(p, tol), "the start at {t}");
            assert!(at(&r.end, t).coincides(turned(p, angle), tol), "the end at {t}");
            if (p - a.origin()).perpendicular_to(a.direction()).length() > tol {
                for s in [0.0, 0.3 * angle, angle] {
                    assert!(at(&r.side(t), s).coincides(turned(p, s), tol), "the side at {t}, {s}");
                }
                let uv = r.start.eval(t);
                let swept = curve.derivative(t).cross(a.direction().cross(p - a.origin()));
                let n = r.surface.normal(uv.x, uv.y);
                assert_eq!(n.dot(swept) < 0.0, r.normal_reversed, "the orientation at {t}");
            }
        }
        r
    }

    #[test]
    fn a_line_along_the_axis_sweeps_a_cylinder_in_either_direction() {
        let x = half_plane();
        let a = axis().direction();
        for sign in [1.0, -1.0] {
            let line = Curve::Line(Line::new(meridian(x, 2.0, 1.0), a * sign));
            let r = check_revolved(&line, 0.0, 3.0, 1.0, 1e-12);
            assert!(matches!(r.surface, Surface::Cylinder(_)));
        }
    }

    #[test]
    fn a_line_across_the_axis_sweeps_a_plane_about_it_up_to_a_full_turn() {
        let x = half_plane();
        for (rho, sign) in [(0.0, 1.0), (1.0, 1.0), (4.0, -1.0)] {
            let line = Curve::Line(Line::new(meridian(x, rho, -1.0), x * sign));
            let (t0, t1) = if sign > 0.0 { (0.0, 2.0) } else { (0.0, 3.0) };
            for angle in [0.5, 4.0, TAU] {
                let r = check_revolved(&line, t0, t1, angle, 1e-12);
                assert!(matches!(r.surface, Surface::Plane(_)));
            }
        }
    }

    #[test]
    fn an_oblique_line_sweeps_a_cone_that_widens_either_way_also_from_the_axis() {
        let x = half_plane();
        let a = axis().direction();
        for (rho, d) in [(1.0, x + a), (1.0, x - a), (3.0, -x + a), (0.0, x * 2.0 - a)] {
            let line = Curve::Line(Line::new(meridian(x, rho, 0.5), d.normalized().expect("not zero")));
            let r = check_revolved(&line, 0.0, 1.0, 2.0, 1e-12);
            assert!(matches!(r.surface, Surface::Cone(_)), "{d:?}");
        }
    }

    #[test]
    fn an_arc_about_a_centre_on_the_axis_sweeps_a_sphere_also_from_pole_to_pole() {
        let x = half_plane();
        let a = axis().direction();
        let centre = meridian(x, 0.0, 2.0);
        for (z, t0, t1) in [(x.cross(a), -FRAC_PI_2, FRAC_PI_2), (a.cross(x), 0.2, 1.0)] {
            let frame = Frame::new(centre, z, x).expect("not parallel");
            let arc = Curve::Circle(Circle::new(frame, 1.5));
            let r = check_revolved(&arc, t0, t1, 3.0, 1e-12);
            assert!(matches!(r.surface, Surface::Sphere(_)));
        }
    }

    #[test]
    fn an_arc_off_the_axis_sweeps_a_ring_a_lemon_or_an_apple() {
        let x = half_plane();
        let a = axis().direction();
        // A ring: the whole circle at distance 3; a lemon: the arc of a circle with its centre beyond the axis that
        // reaches over it; an apple: the larger arc of a circle crossing the axis.
        let cases = [
            (3.0, 1.0, 0.0, TAU),
            (-1.0, 2.0, -FRAC_PI_2 + 0.6, FRAC_PI_2 - 0.6),
            (1.0, 2.0, -2.0, 2.0),
        ];
        for (rho, radius, t0, t1) in cases {
            let frame = Frame::new(meridian(x, rho, 1.0), x.cross(a), a).expect("not parallel");
            let frame = Frame::from_axes(frame.origin(), x, a, frame.z());
            let arc = Curve::Circle(Circle::new(frame, radius));
            let r = check_revolved(&arc, t0, t1, 2.5, 1e-12);
            assert!(matches!(r.surface, Surface::Torus(_)), "{rho}");
        }
    }

    #[test]
    fn both_rims_of_a_revolved_ellipse_keep_their_angles_at_a_pole() {
        let x = half_plane();
        let a = axis().direction();
        for offset in [0.0, 2.0] {
            let frame = Frame::new(meridian(x, offset, 1.0), x.cross(a), x).expect("a meridian");
            let ellipse = Curve::Ellipse(Ellipse::new(frame, 2.0, 1.0));
            let (lo, hi) = if offset == 0.0 {
                (-FRAC_PI_2, FRAC_PI_2)
            } else {
                (FRAC_PI_2, PI)
            };
            let r = check_revolved(&ellipse, lo, hi, 1.0, FIT_ACCURACY);
            assert!(matches!(r.surface, Surface::Nurbs(_)));
        }
    }

    #[test]
    fn a_conic_sweeps_a_nurbs_surface_with_its_own_parameter_and_its_poles_on_the_axis() {
        // Over the triangle of its ends and its apex in the half plane: off the axis, from the axis on across it and
        // along it, and from the axis to the axis; each flatter and fuller than a parabola.
        let x = half_plane();
        let cases = [
            ([(3.0, 0.0), (5.0, 1.0), (4.0, 4.0)], 0),
            ([(0.0, 0.0), (4.0, 0.0), (5.0, 3.0)], 1),
            ([(0.0, 0.0), (0.0, 3.0), (4.0, 5.0)], 1),
            ([(0.0, 0.0), (5.0, 1.0), (0.0, 4.0)], 2),
        ];
        for (corners, poles) in cases {
            for rho in [0.25, 0.5, 0.85] {
                let [start, apex, end] = corners.map(|(rho, h)| meridian(x, rho, h));
                let conic = NurbsCurve::conic(start, apex, end, ConicArc::weight_of(rho)).expect("regular");
                let conic = Curve::Nurbs(Arc::new(conic));
                for (t0, t1) in [(0.0, 1.0), (0.25, 1.0)] {
                    for angle in [2.0, TAU] {
                        let r = check_revolved(&conic, t0, t1, angle, FIT_ACCURACY);
                        let Surface::Nurbs(surface) = &r.surface else {
                            panic!("a NURBS surface")
                        };
                        assert!(surface.is_rational());
                        let left = if t0 > 0.0 { poles.max(1) - 1 } else { poles };
                        assert_eq!(surface.poles().len(), left, "{corners:?}, {rho}, from {t0}");
                    }
                }
            }
        }
    }

    #[test]
    fn an_ellipse_off_the_axis_leaves_the_turn_to_the_sweep() {
        let x = half_plane();
        let a = axis().direction();
        let frame = Frame::new(meridian(x, 3.0, 0.0), x.cross(a), x).expect("not parallel");
        let ellipse = Curve::Ellipse(Ellipse::new(frame, 2.0, 1.0));
        assert!(revolve(&ellipse, 0.0, 1.0, &axis(), 1.0, LINEAR_RESOLUTION).is_none());
    }

    #[test]
    fn a_closed_spline_turned_over_its_period_sweeps_a_surface_periodic_along_it_and_a_piece_one_that_is_not() {
        // A closed spline through four points of the meridian half plane, off the axis: a ring edge. Its whole turn is
        // a surface without a rim, closed in both directions; a piece of it has rims at the ends of the piece.
        let x = half_plane();
        let points = [(3.0, 0.0), (4.0, 1.0), (3.5, 2.0), (2.5, 1.0)].map(|(rho, h)| meridian(x, rho, h));
        let spline =
            NurbsCurve::interpolating(&[0.0, 0.25, 0.5, 0.75, 1.0], &points, CubicEnds::Closed).expect("regular");
        let curve = Curve::Nurbs(Arc::new(spline));
        let whole = check_revolved(&curve, 0.0, 1.0, TAU, 1e-5);
        let Surface::Nurbs(surface) = &whole.surface else {
            panic!("a NURBS surface")
        };
        assert_eq!(surface.periods(), (Some(TAU), Some(1.0)));
        let region = whole.surface.principal_region(Box2::unbounded());
        assert!(
            region.is_finite() && whole.surface.bounding_box(region).is_finite(),
            "{region:?}"
        );
        let half = check_revolved(&curve, 0.0, 0.5, TAU, 1e-5);
        assert_eq!(half.surface.periods(), (Some(TAU), None));
    }

    /// The tolerance of the lofts of the tests.
    const LOFT_TOL: f64 = 1e-6;

    fn piece(curve: Curve, t_start: f64, t_end: f64) -> LoftSection {
        LoftSection::new(curve, pm_geometry::SectionMap::Affine { t_start, t_end })
    }

    fn cubic_piece(curve: Curve, t_start: f64, t_end: f64, (alpha, beta): (f64, f64)) -> LoftSection {
        let secant = t_end - t_start;
        let map = pm_geometry::SectionMap::Hermite {
            t_start,
            t_end,
            slope_start: alpha * secant,
            slope_end: beta * secant,
        };
        LoftSection::new(curve, map)
    }

    fn circle_at(origin: Vec3, z: Vec3, x: Vec3, radius: f64) -> Curve {
        Curve::Circle(Circle::new(Frame::new(origin, z, x).expect("not parallel"), radius))
    }

    /// Checks a [`Lofted`] against the loft surface of the same pieces: the curves of the sections and of the side
    /// edges lie on the surface where their curves are, a point has no curve, the points of the loft surface lie on a
    /// folded one, and the orientation is that of the loft surface at the reference section.
    fn check_lofted(sections: &[LoftSection], nodes: &[f64], lofted: &Lofted, tol: f64) {
        let general = LoftSurface::new(sections.to_vec(), LoftBlend::new(nodes));
        let on = |c: &PCurve, t: f64| {
            let uv = c.eval(t);
            lofted.surface.eval(uv.x, uv.y)
        };
        let mut uvs = Vec::new();
        for (section, pcurve) in sections.iter().zip(&lofted.sections) {
            let (Some(map), Some(curve), Some(pcurve)) = (section.map(), section.curve(), pcurve) else {
                assert!(section.as_point().is_some() && pcurve.is_none(), "a point has no curve");
                continue;
            };
            for k in 0..=10 {
                let t = map.eval(f64::from(k) / 10.0);
                assert!(
                    on(pcurve, t).dist(curve.eval(t)) < tol,
                    "{}: a section at {t}",
                    lofted.surface
                );
                uvs.push(pcurve.eval(t));
            }
        }
        let (v0, vn) = (nodes[0], nodes[nodes.len() - 1]);
        for (k, (curve, s0, s1, pcurve)) in lofted.rails.iter().enumerate() {
            let u = k as f64;
            let last = &sections[sections.len() - 1];
            assert!(
                curve.eval(*s0).dist(sections[0].point(u)) < tol,
                "the start of rail {k}"
            );
            assert!(curve.eval(*s1).dist(last.point(u)) < tol, "the end of rail {k}");
            for i in 0..=10 {
                let f = f64::from(i) / 10.0;
                let s = s0 + (s1 - s0) * f;
                assert!(on(pcurve, s).dist(curve.eval(s)) < tol, "rail {k} at {s}");
                assert!(
                    curve.eval(s).dist(general.eval(u, v0 + (vn - v0) * f)) < tol,
                    "rail {k} at {s} on the loft"
                );
                uvs.push(pcurve.eval(s));
            }
        }
        if !matches!(lofted.surface, Surface::Loft(_)) {
            let region = Box2::from_points(uvs).expanded(0.5);
            for i in 0..=6 {
                for j in 0..=6 {
                    let (u, v) = (f64::from(i) / 6.0, v0 + (vn - v0) * f64::from(j) / 6.0);
                    let p = general.eval(u, v);
                    let (_, d) = surface_distance::project(&lofted.surface, p, region);
                    assert!(d < tol, "{}: the loft at ({u}, {v}) lies {d} off", lofted.surface);
                }
            }
        }
        let r = reference_section(sections);
        let (map, curve) = (
            sections[r].map().expect("a piece"),
            sections[r].curve().expect("a piece"),
        );
        let t = map.eval(0.5);
        let swept = curve
            .derivative(t)
            .cross(general.derivatives(0.5, nodes[r], 1).at(0, 1));
        let uv = lofted.sections[r].as_ref().expect("a piece").eval(t);
        assert_eq!(
            lofted.surface.normal(uv.x, uv.y).dot(swept) < 0.0,
            lofted.normal_reversed,
            "the orientation of {}",
            lofted.surface
        );
    }

    /// The guided loft of `sections` at `nodes` under `guidance` ([`guided_loft`]), checked against the guided surface
    /// of the same pieces: the curves of the sections lie on the surface where their curves are, each side edge runs
    /// from the point of the first section to that of the last and lies on the surface where its curve is, the points
    /// of the guided surface lie on a folded one, and the orientation is that of the guided surface at the first
    /// section.
    fn guided(sections: &[LoftSection], nodes: &[f64], guidance: LoftGuidance, ends: [GuidedEnd; 2]) -> Lofted {
        let every = Range::new(nodes[0], nodes[nodes.len() - 1]);
        let lofted = guided_loft(sections, nodes, guidance.clone(), ends, every, LOFT_TOL).expect("affine maps");
        let general = GuidedLoftSurface::new(LoftSurface::new(sections.to_vec(), LoftBlend::new(nodes)), guidance);
        let on = |c: &PCurve, t: f64| {
            let uv = c.eval(t);
            lofted.surface.eval(uv.x, uv.y)
        };
        let mut uvs = Vec::new();
        for (section, pcurve) in sections.iter().zip(&lofted.sections) {
            let (map, curve) = (section.map().expect("a piece"), section.curve().expect("a piece"));
            let pcurve = pcurve.as_ref().expect("a piece");
            for k in 0..=10 {
                let t = map.eval(f64::from(k) / 10.0);
                assert!(on(pcurve, t).dist(curve.eval(t)) < 1e-12, "a section at {t}");
                uvs.push(pcurve.eval(t));
            }
        }
        for (k, (curve, s0, s1, pcurve)) in lofted.rails.iter().enumerate() {
            let u = k as f64;
            assert!(
                curve.eval(*s0).dist(sections[0].point(u)) < 1e-12,
                "the start of rail {k}"
            );
            assert!(
                curve.eval(*s1).dist(sections[sections.len() - 1].point(u)) < 1e-12,
                "the end of rail {k}"
            );
            for i in 0..=10 {
                let s = s0 + (s1 - s0) * f64::from(i) / 10.0;
                assert!(on(pcurve, s).dist(curve.eval(s)) < 1e-12, "rail {k} at {s}");
                uvs.push(pcurve.eval(s));
            }
        }
        let (v0, vn) = (nodes[0], nodes[nodes.len() - 1]);
        if !matches!(lofted.surface, Surface::GuidedLoft(_)) {
            let region = Box2::from_points(uvs).expanded(0.5);
            for i in 0..=6 {
                for j in 0..=6 {
                    let (u, v) = (f64::from(i) / 6.0, v0 + (vn - v0) * f64::from(j) / 6.0);
                    let p = general.eval(u, v);
                    let (_, d) = surface_distance::project(&lofted.surface, p, region);
                    assert!(
                        d < 1e-12,
                        "{}: the guided loft at ({u}, {v}) lies {d} off",
                        lofted.surface
                    );
                }
            }
        }
        let (map, curve) = (
            sections[0].map().expect("a piece"),
            sections[0].curve().expect("a piece"),
        );
        let t = map.eval(0.5);
        let uv = lofted.sections[0].as_ref().expect("a piece").eval(t);
        let swept = curve.derivative(t).cross(general.derivatives(0.5, v0, 1).at(0, 1));
        assert_eq!(
            lofted.surface.normal(uv.x, uv.y).dot(swept) < 0.0,
            lofted.normal_reversed,
            "the orientation of {}",
            lofted.surface
        );
        lofted
    }

    /// The guidance of a piece between the first and the last of `anchors` over the whole way, the sections
    /// horizontal.
    fn horizontal(anchors: Vec<LoftAnchor>, sections: usize) -> LoftGuidance {
        let last = anchors.len() - 1;
        LoftGuidance::Span {
            anchors,
            normals: vec![Vec3::Z; sections],
            between: [0, last],
            fractions: [0.0, 1.0],
            map: pm_geometry::StretchMap::Affine,
        }
    }

    /// The half circle about (0, 0, 1) of radius 1 in the plane with the normal `normal`, from (0, 0, 0) at π to
    /// (0, 0, 2) at 2π, as a guide of two sections.
    fn bulge(normal: Vec3) -> LoftGuide {
        guide(circle_at(Vec3::new(0.0, 0.0, 1.0), normal, Vec3::Z, 1.0), vec![PI, TAU])
    }

    /// Two segments along x from 0 to 2 at z = 0 and z = 2 in the plane y = 0.
    fn segments() -> [LoftSection; 2] {
        let line = |z: f64| piece(Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X)), 0.0, 2.0);
        [line(0.0), line(2.0)]
    }

    /// The segments of [`segments`], the start guided along [`bulge`] in the plane with the normal `normal`, the end
    /// along the straight line from (2, 0, 0) to (2, 0, 2).
    fn bulged_strip(normal: Vec3) -> ([LoftSection; 2], LoftGuidance) {
        let straight = guide(
            Curve::Line(Line::new(Vec3::new(2.0, 0.0, 0.0), Vec3::Z)),
            vec![0.0, 2.0],
        );
        let anchors = vec![LoftAnchor::Guide(bulge(normal)), LoftAnchor::Guide(straight)];
        (segments(), horizontal(anchors, 2))
    }

    /// Both ends of a piece along the guides of a stretch of two.
    const BOTH_GUIDED: [GuidedEnd; 2] = [GuidedEnd::Guide(0), GuidedEnd::Guide(1)];

    #[test]
    fn a_guide_of_two_pieces_is_the_guide_of_one_and_runs_its_side_edge_along_the_surface() {
        // The bulge as two quarter circles: the parameter of the chain is the angle again (radius 1, from π), so the
        // surface is the same, and the side edge is the v line of the surface, which no single curve is. In the plane
        // of the segments the chain bounds no strip of the plane.
        for normal in [Vec3::X, Vec3::Y] {
            let (sections, single) = bulged_strip(normal);
            let circle = bulge(normal).chain.pieces()[0].curve.clone();
            let halves = CurveChain::new(
                vec![
                    ChainPiece::new(circle.clone(), PI, 1.5 * PI, false),
                    ChainPiece::new(circle, 1.5 * PI, TAU, false),
                ],
                false,
            );
            let chained_guide = LoftGuide {
                chain: halves,
                parameters: vec![PI, TAU],
                alone: None,
            };
            let straight = single.guides()[1].clone();
            let chained = horizontal(vec![LoftAnchor::Guide(chained_guide), LoftAnchor::Guide(straight)], 2);
            let one = GuidedLoftSurface::new(LoftSurface::new(sections.to_vec(), LoftBlend::new(&[0.0, 2.0])), single);
            let l = guided(&sections, &[0.0, 2.0], chained, BOTH_GUIDED);
            assert!(matches!(l.surface, Surface::GuidedLoft(_)), "no strip of the plane");
            assert!(matches!(l.rails[0].0, Curve::Surface(_)), "the v line of the surface");
            for (u, v) in [(0.0, 0.5), (0.3, 1.0), (1.0, 1.7), (0.6, 1.5)] {
                assert!(
                    l.surface.eval(u, v).dist(one.eval(u, v)) < 1e-12,
                    "the same surface at ({u}, {v})"
                );
            }
        }
    }

    #[test]
    fn the_ends_between_two_sections_run_along_their_guides() {
        // The start bulging out of the plane of the segments, the end along a straight guide: the side edges are the
        // guides with their own parameters.
        let (sections, guidance) = bulged_strip(Vec3::X);
        let bulge = guidance.guides()[0].chain.affine_curve().expect("one curve").clone();
        let l = guided(&sections, &[0.0, 2.0], guidance, BOTH_GUIDED);
        assert!(matches!(l.surface, Surface::GuidedLoft(_)));
        assert_eq!(l.rails[0].0, bulge);
        assert!(matches!(l.rails[1].0, Curve::Line(_)));
        // The side edge is the guide: its middle bulges out to y = 1.
        let uv = l.rails[0].3.eval(1.5 * PI);
        assert!(l.surface.eval(uv.x, uv.y).dist(Vec3::new(0.0, 1.0, 1.0)) < 1e-12);
    }

    #[test]
    fn a_kept_end_is_the_side_edge_of_the_loft() {
        let kept = LoftAnchor::Kept(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 2.0)]);
        let guidance = horizontal(vec![LoftAnchor::Guide(bulge(Vec3::X)), kept], 2);
        let l = guided(
            &segments(),
            &[0.0, 2.0],
            guidance,
            [GuidedEnd::Guide(0), GuidedEnd::Kept],
        );
        assert!(matches!(l.rails[1].0, Curve::Line(_)), "{}", l.rails[1].0);
        let middle = l.rails[1].0.eval(1.0);
        assert!(middle.dist(Vec3::new(2.0, 0.0, 1.0)) < 1e-12, "kept: {middle:?}");
    }

    #[test]
    fn an_end_the_guides_move_runs_along_the_v_line_of_the_surface() {
        // The piece ends halfway to a kept vertex at x = 4: the map stretches the chord from the guide to the vertex,
        // and the end of the piece moves halfway with the guide, out to y = 1/2 at the middle.
        let kept = LoftAnchor::Kept(vec![Vec3::new(4.0, 0.0, 0.0), Vec3::new(4.0, 0.0, 2.0)]);
        let guidance = LoftGuidance::Span {
            anchors: vec![LoftAnchor::Guide(bulge(Vec3::X)), kept],
            normals: vec![Vec3::Z; 2],
            between: [0, 1],
            fractions: [0.0, 0.5],
            map: pm_geometry::StretchMap::Affine,
        };
        let l = guided(
            &segments(),
            &[0.0, 2.0],
            guidance,
            [GuidedEnd::Guide(0), GuidedEnd::Moved],
        );
        assert!(matches!(l.rails[1].0, Curve::Surface(_)), "{}", l.rails[1].0);
        let middle = l.rails[1].0.eval(1.0);
        assert!(
            middle.dist(Vec3::new(2.0, 0.5, 1.0)) < 1e-12,
            "moved halfway with the guide: {middle:?}"
        );
    }

    #[test]
    fn two_segments_guided_in_their_plane_are_the_strip_of_the_plane() {
        // The half circle bulges out to x = −1 in the plane y = 0 of the segments: the guided surface stays in that
        // plane, the face is the plane bounded by the guides, against the guided surface itself.
        let (sections, guidance) = bulged_strip(Vec3::Y);
        let bulge_curve = guidance.guides()[0].chain.affine_curve().expect("one curve").clone();
        let l = guided(&sections, &[0.0, 2.0], guidance, BOTH_GUIDED);
        let Surface::Plane(plane) = &l.surface else {
            panic!("a plane, got {}", l.surface);
        };
        assert!(plane.frame().z().cross(Vec3::Y).length() < 1e-12);
        assert_eq!(l.rails[0].0, bulge_curve);
        assert!(matches!(l.rails[1].0, Curve::Line(_)));
        let uv = l.rails[0].3.eval(1.5 * PI);
        assert!(l.surface.eval(uv.x, uv.y).dist(Vec3::new(-1.0, 0.0, 1.0)) < 1e-12);
        // A kept end bounds the strip as well.
        let kept = LoftAnchor::Kept(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 2.0)]);
        let with_kept = horizontal(vec![LoftAnchor::Guide(bulge(Vec3::Y)), kept.clone()], 2);
        let ends = [GuidedEnd::Guide(0), GuidedEnd::Kept];
        assert!(matches!(
            guided(&sections, &[0.0, 2.0], with_kept, ends).surface,
            Surface::Plane(_)
        ));
        // An end the guides move runs on a curve of no type: no strip.
        let moved = LoftGuidance::Span {
            anchors: vec![LoftAnchor::Guide(bulge(Vec3::Y)), kept],
            normals: vec![Vec3::Z; 2],
            between: [0, 1],
            fractions: [0.0, 0.5],
            map: pm_geometry::StretchMap::Affine,
        };
        let ends = [GuidedEnd::Guide(0), GuidedEnd::Moved];
        assert!(matches!(
            guided(&sections, &[0.0, 2.0], moved, ends).surface,
            Surface::GuidedLoft(_)
        ));
        // Bulging out of the plane by more than the resolution, the guided surface stays.
        let (sections, guidance) = bulged_strip(Vec3::new(1e-3, 1.0, 0.0));
        assert!(matches!(
            guided(&sections, &[0.0, 2.0], guidance, BOTH_GUIDED).surface,
            Surface::GuidedLoft(_)
        ));
    }

    #[test]
    fn a_guided_end_through_three_sections_runs_along_the_v_line() {
        let line = |x: f64, z: f64| piece(Curve::Line(Line::new(Vec3::new(x, 0.0, z), Vec3::X)), 0.0, 2.0);
        let sections = [line(0.0, 0.0), line(-0.4, 1.0), line(0.0, 2.0)];
        // The circle through (2, 0, 0), (1.6, 0, 1) and (2, 0, 2): its centre on z = 1 at x = 2 + (0.16 − 1) / 0.8.
        let cx = (2.0 * 2.0 - 1.6 * 1.6 - 1.0) / (2.0 * (2.0 - 1.6));
        let r = 2.0 - cx;
        let circle = circle_at(
            Vec3::new(cx, 0.0, 1.0),
            Vec3::Y,
            Vec3::X,
            pm_numerics::sqrt(r * r + 1.0),
        );
        let angle = |x: f64, z: f64| pm_numerics::atan2(-(z - 1.0), x - cx);
        let end = guide(circle, vec![angle(2.0, 0.0), angle(1.6, 1.0), angle(2.0, 2.0)]);
        let start = LoftAnchor::Kept(vec![Vec3::ZERO, Vec3::new(-0.4, 0.0, 1.0), Vec3::new(0.0, 0.0, 2.0)]);
        let guidance = horizontal(vec![start, LoftAnchor::Guide(end)], 3);
        let l = guided(
            &sections,
            &[0.0, 1.0, 2.0],
            guidance,
            [GuidedEnd::Kept, GuidedEnd::Guide(0)],
        );
        assert!(matches!(l.rails[1].0, Curve::Surface(_)), "{}", l.rails[1].0);
    }

    #[test]
    fn a_part_between_joints_of_its_guide_holds_only_the_sections_in_its_range() {
        // Two segments along x with cubic maps, the start guided up the z axis to height 1 and on along the circle of
        // radius 3 about (−3, 0, 1) in the plane y = 0 over 60°, the end kept: the curvature of the guide jumps at the
        // joint, which cuts the loft into two parts. The surface of each part follows its piece alone, continued
        // beyond the joint along its own curve, and misses the section beyond: the fit of the last section on the
        // surface of the first part does not converge.
        let up = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), 0.0, 1.0, false);
        let circle = circle_at(Vec3::new(-3.0, 0.0, 1.0), -Vec3::Y, Vec3::X, 3.0);
        let arc = ChainPiece::new(circle, 0.0, PI / 3.0, false);
        let top = arc.end();
        let chain = CurveChain::new(vec![up, arc], false);
        let (start, end) = chain.range();
        let segment =
            |from: Vec3, length: f64| cubic_piece(Curve::Line(Line::new(from, Vec3::X)), 0.0, length, (0.5, 1.5));
        let sections = [segment(Vec3::ZERO, 2.0), segment(top, 2.0 - top.x)];
        let nodes = [0.0, top.z];
        let guided = LoftGuide {
            chain,
            parameters: vec![start, end],
            alone: None,
        };
        let kept = LoftAnchor::Kept(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, top.z)]);
        let guidance = horizontal(vec![LoftAnchor::Guide(guided), kept], 2);
        let ends = [GuidedEnd::Guide(0), GuidedEnd::Kept];
        let blend = LoftBlend::new(&nodes);
        let joints = guidance.joints(&blend, &[LOFT_TOL]);
        assert_eq!(joints.len(), 1, "one joint between the line and the arc");
        let whole = guided_loft(
            &sections,
            &nodes,
            guidance.clone(),
            ends,
            Range::new(0.0, top.z),
            LOFT_TOL,
        )
        .expect("the whole guides hold both sections");
        let on = |l: &Lofted, k: usize| {
            let (map, curve) = (
                sections[k].map().expect("a piece"),
                sections[k].curve().expect("a piece"),
            );
            let pcurve = l.sections[k].as_ref().expect("a section in the range of the part");
            (0..=10).all(|i| {
                let t = map.eval(f64::from(i) / 10.0);
                let uv = pcurve.eval(t);
                l.surface.eval(uv.x, uv.y).dist(curve.eval(t)) < 10.0 * LOFT_TOL
            })
        };
        assert!(on(&whole, 0) && on(&whole, 1), "the whole loft holds both sections");
        for (k, (lo, hi)) in [(0.0, joints[0]), (joints[0], top.z)].into_iter().enumerate() {
            let alone = guidance.alone_at(&blend, (lo + hi) / 2.0);
            let part = guided_loft(&sections, &nodes, alone, ends, Range::new(lo, hi), LOFT_TOL)
                .expect("a part fits only the section in its range");
            assert!(on(&part, k), "part {k} holds the section at its end");
            assert!(part.sections[1 - k].is_none(), "part {k} misses the other section");
            assert_eq!(
                part.normal_reversed, whole.normal_reversed,
                "part {k} faces as the whole loft"
            );
            let middle = (lo + hi) / 2.0;
            assert!(
                part.surface.eval(0.3, middle).dist(whole.surface.eval(0.3, middle)) < 1e-12,
                "part {k} is the whole loft over its range"
            );
        }
    }

    #[test]
    fn a_ring_guided_once_keeps_the_sections_and_its_orientation() {
        let ring = |z: f64| piece(circle_at(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X, 3.0), 0.0, TAU);
        let sections = [ring(0.0), ring(2.0)];
        let meridian = guide(
            circle_at(Vec3::new(3.0, 0.0, 1.0), Vec3::Y, Vec3::X, 1.0),
            vec![PI / 2.0, -PI / 2.0],
        );
        let guidance = LoftGuidance::Ring {
            guide: meridian,
            centres: vec![Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)],
            normals: vec![Vec3::Z; 2],
        };
        guided(
            &sections,
            &[0.0, 2.0],
            guidance,
            [GuidedEnd::Guide(0), GuidedEnd::Guide(0)],
        );
    }

    fn lofted(sections: &[LoftSection], nodes: &[f64]) -> Lofted {
        let l = loft(sections, nodes, LOFT_TOL).expect("the fits converge");
        check_lofted(sections, nodes, &l, 10.0 * LOFT_TOL);
        l
    }

    #[test]
    fn a_line_and_a_point_off_it_loft_the_plane_triangle_either_way() {
        let line = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Y));
        let apex = LoftSection::of_point(Vec3::new(0.3, 0.5, 1.4));
        for pieces in [
            vec![piece(line.clone(), 0.0, 2.0), apex.clone()],
            vec![apex.clone(), piece(line.clone(), 2.0, 0.0)],
            vec![cubic_piece(line.clone(), 0.0, 2.0, (0.7, 1.4)), apex.clone()],
        ] {
            let l = lofted(&pieces, &[0.0, 1.7]);
            assert!(matches!(l.surface, Surface::Plane(_)), "{}", l.surface);
            assert_eq!(
                l.sections.iter().filter(|s| s.is_none()).count(),
                1,
                "the point has no curve"
            );
        }
    }

    #[test]
    fn a_circle_and_a_point_on_its_axis_loft_the_cone_with_its_apex_there() {
        let axis = Vec3::new(0.2, -0.1, 1.0).normalized().expect("not zero");
        let o = Vec3::new(1.0, 2.0, -0.5);
        let circle = circle_at(o, axis, axis.any_perpendicular(), 1.2);
        let apex = LoftSection::of_point(o + axis * 2.0);
        let below = LoftSection::of_point(o - axis * 1.5);
        for pieces in [
            vec![piece(circle.clone(), 0.0, TAU), apex.clone()],
            vec![below.clone(), piece(circle.clone(), 0.5, 2.0)],
            vec![piece(circle.clone(), 2.0, 0.5), apex.clone()],
            vec![cubic_piece(circle.clone(), 0.3, 1.8, (0.6, 1.5)), apex.clone()],
        ] {
            let l = lofted(&pieces, &[0.0, 2.3]);
            assert!(matches!(l.surface, Surface::Cone(_)), "{}", l.surface);
        }
        // Off the axis the cone is oblique: no surface of revolution, the loft surface with its pole.
        let off = LoftSection::of_point(o + axis * 2.0 + axis.any_perpendicular() * 0.3);
        let l = lofted(&[piece(circle, 0.0, TAU), off], &[0.0, 2.3]);
        assert!(matches!(l.surface, Surface::Loft(_)), "{}", l.surface);
    }

    #[test]
    fn a_point_before_two_sections_lofts_the_smooth_tip_of_the_loft_surface() {
        let circle = |z: f64, r: f64| circle_at(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X, r);
        let sections = [
            LoftSection::of_point(Vec3::new(0.0, 0.0, -1.0)),
            piece(circle(0.0, 1.0), 0.0, 1.5),
            piece(circle(1.5, 0.7), 0.0, 1.5),
        ];
        let l = lofted(&sections, &[0.0, 1.4, 2.9]);
        assert!(matches!(l.surface, Surface::Loft(_)), "{}", l.surface);
        assert!(l.sections[0].is_none() && l.sections[1].is_some());
        assert_eq!(reference_section(&sections), 1);
    }

    #[test]
    fn two_lines_in_a_plane_loft_the_plane_under_any_maps() {
        let bottom = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        // In the plane y = z / 2 with the bottom, once along x and once against it.
        let along = Curve::Line(Line::new(Vec3::new(0.5, 0.5, 1.0), Vec3::X));
        let against = Curve::Line(Line::new(Vec3::new(2.0, 0.5, 1.0), -Vec3::X));
        for top in [
            piece(along.clone(), 0.0, 1.5),
            cubic_piece(along, 0.0, 1.5, (1.2, 0.8)),
            piece(against, 1.5, 0.0),
        ] {
            for first in [piece(bottom.clone(), 0.0, 2.0), piece(bottom.clone(), 2.0, 0.0)] {
                let (first, top) = if first.map().expect("a piece").is_increasing() {
                    (first, top.clone())
                } else {
                    // Both run the other way.
                    let m = *top.map().expect("a piece");
                    let reversed = pm_geometry::SectionMap::Affine {
                        t_start: m.t_end(),
                        t_end: m.t_start(),
                    };
                    (first, LoftSection::new(top.curve().expect("a piece").clone(), reversed))
                };
                let l = lofted(&[first, top], &[0.0, 1.2]);
                assert!(matches!(l.surface, Surface::Plane(_)), "{}", l.surface);
            }
        }
        // Skew lines: a hyperbolic paraboloid, the loft surface.
        let skew = Curve::Line(Line::new(Vec3::new(0.5, 0.5, 1.0), Vec3::new(0.8, 0.6, 0.0)));
        let l = lofted(&[piece(bottom, 0.0, 2.0), piece(skew, 0.0, 1.5)], &[0.0, 1.2]);
        assert!(matches!(l.surface, Surface::Loft(_)), "{}", l.surface);
    }

    #[test]
    fn a_curve_and_its_translate_loft_its_extrusion() {
        let w = Vec3::new(0.3, -0.2, 2.0);
        let moved = |c: &Curve| c.transformed(&Transform::from_translation(w));
        let circle = circle_at(Vec3::ZERO, Vec3::Z, Vec3::X, 1.0);
        let ellipse = Curve::Ellipse(Ellipse::new(frame(), 1.5, 0.8));
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let points = [(0.0, 0.0), (1.0, 0.5), (2.0, -0.3), (3.0, 0.4), (4.0, 0.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
        let nurbs = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points.to_vec(), Vec::new()).expect("regular"),
        ));
        let cases = [
            (circle.clone(), (0.2, 0.2 + TAU), None),
            (ellipse.clone(), (2.0, 0.5), Some((0.7, 1.4))),
            (nurbs.clone(), (0.1, 0.9), None),
        ];
        for (curve, (t0, t1), slopes) in cases {
            let make = |c: Curve| match slopes {
                Some(s) => cubic_piece(c, t0, t1, s),
                None => piece(c, t0, t1),
            };
            let l = lofted(&[make(curve.clone()), make(moved(&curve))], &[0.0, 2.1]);
            assert!(matches!(l.surface, Surface::Extrusion(_)), "{}", l.surface);
        }
        // Along the axis of a circle: the cylinder, as the extrusion or as the revolution makes it.
        let up = circle.transformed(&Transform::from_translation(Vec3::new(0.0, 0.0, 1.5)));
        let l = lofted(&[piece(circle.clone(), 0.0, 1.0), piece(up, 0.0, 1.0)], &[0.0, 1.5]);
        assert!(matches!(l.surface, Surface::Cylinder(_)), "{}", l.surface);
        // Other maps: not the extrusion.
        let l = lofted(
            &[piece(nurbs.clone(), 0.1, 0.9), piece(moved(&nurbs), 0.2, 0.9)],
            &[0.0, 2.1],
        );
        assert!(matches!(l.surface, Surface::Loft(_)), "{}", l.surface);
        // A translate beyond the tolerance: not the extrusion.
        let bent = circle_at(w, Vec3::new(0.0, 0.01, 1.0), Vec3::X, 1.0);
        let l = lofted(&[piece(circle, 0.0, 2.0), piece(bent, 0.0, 2.0)], &[0.0, 2.1]);
        assert!(matches!(l.surface, Surface::Loft(_)), "{}", l.surface);
    }

    #[test]
    fn coaxial_arcs_at_the_same_angles_loft_a_cone_or_a_cylinder() {
        let axis = Vec3::new(0.2, -0.1, 1.0).normalized().expect("not zero");
        let x = axis.any_perpendicular();
        let o = Vec3::new(1.0, 2.0, -0.5);
        let bottom = circle_at(o, axis, x, 1.0);
        let turned = Transform::from_rotation(axis, 0.4);
        // The top frame turned by 0.4 about the axis: the same angles at parameters 0.4 smaller.
        let top = |radius: f64| circle_at(o + axis * 1.5, axis, turned.apply_vector(x), radius);
        // The top frame upside down: its parameter runs the other way about the axis.
        let flipped = circle_at(o + axis * 1.5, -axis, x, 0.6);
        let cases = [
            (piece(bottom.clone(), 0.3, 1.8), piece(top(0.6), -0.1, 1.4), true),
            (piece(bottom.clone(), 0.3, 1.8), piece(top(1.0), -0.1, 1.4), false),
            (
                piece(bottom.clone(), 0.3, 1.8),
                piece(flipped.clone(), -0.3, -1.8),
                true,
            ),
            (piece(bottom.clone(), 1.8, 0.3), piece(top(0.6), 1.4, -0.1), true),
            (
                cubic_piece(bottom.clone(), 0.3, 1.8, (0.6, 1.5)),
                cubic_piece(top(0.6), -0.1, 1.4, (0.6, 1.5)),
                true,
            ),
            (piece(bottom.clone(), 0.0, TAU), piece(top(0.6), -0.4, TAU - 0.4), true),
        ];
        for (a, b, cone) in cases {
            let l = lofted(&[a, b], &[0.0, 1.6]);
            if cone {
                assert!(matches!(l.surface, Surface::Cone(_)), "{}", l.surface);
            } else {
                assert!(matches!(l.surface, Surface::Cylinder(_)), "{}", l.surface);
            }
        }
        // Turned against each other: a hyperboloid, the loft surface; and other shapes of the maps likewise.
        for (a, b) in [
            (piece(bottom.clone(), 0.0, TAU), piece(top(0.6), 0.1, TAU + 0.1)),
            (
                piece(bottom.clone(), 0.3, 1.8),
                cubic_piece(top(0.6), -0.1, 1.4, (0.6, 1.5)),
            ),
        ] {
            let l = lofted(&[a, b], &[0.0, 1.6]);
            assert!(matches!(l.surface, Surface::Loft(_)), "{}", l.surface);
        }
    }

    #[test]
    fn three_sections_loft_the_loft_surface_with_its_v_lines_as_side_edges() {
        let circle = |z: f64, r: f64| circle_at(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X, r);
        let sections = [
            piece(circle(0.0, 1.0), 0.0, 1.5),
            cubic_piece(circle(1.0, 1.4), 0.0, 1.5, (0.8, 1.1)),
            piece(circle(2.5, 0.9), 0.0, 1.5),
        ];
        let l = lofted(&sections, &[0.0, 1.0, 2.6]);
        assert!(matches!(l.surface, Surface::Loft(_)), "{}", l.surface);
        assert!(matches!(l.rails[0].0, Curve::Nurbs(_)));
        assert!(
            matches!(l.sections[1], Some(PCurve::Nurbs2(_))),
            "the cubic map is fitted"
        );
        assert!(
            matches!(l.sections[0], Some(PCurve::Line2(_))),
            "the affine map is exact"
        );
    }

    #[test]
    fn a_range_beyond_the_knots_by_a_rounding_is_no_span_of_the_fit() {
        // The side edge of a loft between two segments, a line of degree 1 over 409.48, whose range reaches 3.8·10⁻¹⁰
        // before its first knot and 1.2·10⁻⁹ beyond its last (the rounding of its vertices), lying on the side face of
        // another loft along its rail u = 1, 10⁻⁷ off it. The pieces beyond the knots are spans by the parameter
        // resolution but shorter in space than the scatter of the feet on the loft surface; as breaks of the fit they
        // left it no regular spline. Without them it fits as over the knots alone, the line u = 1 in the plane.
        let sections = [
            piece(
                Curve::Line(Line::new(Vec3::new(202.0, 160.0, -331.61973119623684), Vec3::X)),
                0.0,
                1.0,
            ),
            piece(
                Curve::Line(Line::new(
                    Vec3::new(354.64531252066155, 31.027444418166198, 48.38026880376316),
                    Vec3::new(-0.9961946980917455, -0.08715574274765936, 0.0),
                )),
                1.0000000000000675,
                0.0,
            ),
        ];
        let l = lofted(&sections, &[0.0, 387.55261836234394]);
        assert!(matches!(l.surface, Surface::Loft(_)), "{}", l.surface);
        let end = 409.4768073754836;
        let knots = KnotVector::new(1, vec![0.0, 0.0, end, end], false).expect("valid knots");
        let points = vec![
            Vec3::new(203.0, 160.00000013100006, -331.61973119623684),
            Vec3::new(354.64531251844465, 31.027444443505395, 48.38026880376316),
        ];
        let rail = Curve::Nurbs(Arc::new(
            NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
        ));
        let (t0, t1) = (-3.766968187604558e-10, 409.4768073766381);
        assert_eq!(rail.spans(t0, t1).len(), 4, "the overhangs are spans of their own");
        let (pcurve, error) = pcurve_on(&rail, &l.surface, t0, t1, false).expect("the fit converges");
        assert!(error < FIT_ACCURACY, "{error}");
        for k in 0..=8 {
            let t = t0 + (t1 - t0) * f64::from(k) / 8.0;
            assert!((pcurve.eval(t).x - 1.0).abs() < 1e-6, "at {t}: {:?}", pcurve.eval(t));
        }
    }

    #[test]
    fn a_curve_along_the_line_of_an_end_section_beyond_its_piece_is_fitted_on_the_continuation_of_the_loft() {
        // A twisted ruled loft between a line along x and a line along z, each used over [0, 1] of its parameter. A
        // segment of the second line from -2 to 1 lies on the loft along its end v = 1, but from u = -2 on: the
        // continuation of the loft beyond the piece, as the rim of a neighbouring face that holds the whole line.
        let bottom = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        let top = Curve::Line(Line::new(Vec3::new(0.0, 1.0, 0.0), Vec3::Z));
        let l = lofted(&[piece(bottom, 0.0, 1.0), piece(top.clone(), 0.0, 1.0)], &[0.0, 1.0]);
        let (fitted, _) = pcurve_on(&top, &l.surface, -2.0, 1.0, false).expect("the fit converges");
        for k in 0..=12 {
            let t = -2.0 + 3.0 * f64::from(k) / 12.0;
            let uv = fitted.eval(t);
            assert!((uv - Vec2::new(t, 1.0)).length() < 1e-6, "at {t}: {uv:?}");
        }
    }

    #[test]
    fn the_curves_a_loft_knows_are_those_its_inverse_fits() {
        // The curves of the sections and of the rails that the loft knows when it is built, exact or fitted from the
        // map, against the general way: the curves fitted from the inverse of the loft surface, as the boolean fits
        // an edge of another body that runs along a section or a rail.
        let circle = |z: f64, r: f64| circle_at(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X, r);
        let sections = [
            piece(circle(0.0, 1.0), 0.0, 1.5),
            cubic_piece(circle(1.0, 1.4), 0.0, 1.5, (0.8, 1.1)),
            piece(circle(2.5, 0.9), 0.0, 1.5),
        ];
        let l = lofted(&sections, &[0.0, 1.0, 2.6]);
        let agree = |curve: &Curve, known: &PCurve, (t0, t1): (f64, f64)| {
            let (fitted, _) = pcurve_on(curve, &l.surface, t0, t1, false).expect("the fit converges");
            for k in 0..=16 {
                let t = t0 + (t1 - t0) * f64::from(k) / 16.0;
                let (a, b) = (fitted.eval(t), known.eval(t));
                assert!((a - b).length() < 1e-6, "{curve} at {t}: {a:?} against {b:?}");
            }
        };
        for (section, known) in sections.iter().zip(&l.sections) {
            let image = section.map().expect("a piece").image(0.0, 1.0);
            let curve = section.curve().expect("a piece");
            agree(curve, known.as_ref().expect("a piece"), (image.lo(), image.hi()));
        }
        for (curve, s0, s1, known) in &l.rails {
            agree(curve, known, (*s0, *s1));
        }
    }

    /// A triangle as a bilinear NURBS surface: (0, 0, 0) and (1, 0, 0) at v = 0, the apex (0, 1, 0) for both at
    /// v = 1, a pole the surface does not continue. v is y.
    fn triangle_with_a_pole() -> Surface {
        let knots = || Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid"));
        let apex = Vec3::new(0.0, 1.0, 0.0);
        let points = vec![Vec3::ZERO, apex, Vec3::X, apex];
        Surface::Nurbs(Arc::new(
            pm_geometry::NurbsSurface::new(knots(), knots(), points, Vec::new()).expect("regular"),
        ))
    }

    #[test]
    fn a_curve_fitted_from_a_pole_is_the_fit_of_the_surface_held_in_its_domain() {
        // A circle of radius 0.5 tangent to the side u = 0 at the apex runs from the pole into the triangle; v = y is
        // no polynomial in its parameter, and the cubic through its inverse reaches beyond v = 1 by its error. The
        // curve on the surface is the fit of the surface over the inverse ([`Surface::fit_pcurve`]): its control points
        // held at the pole and its error measured on the curve it returns.
        let triangle = triangle_with_a_pole();
        let radius = 0.5;
        let frame = Frame::new(Vec3::new(radius, 1.0, 0.0), Vec3::Z, -Vec3::X).expect("not parallel");
        let arc = Curve::Circle(pm_geometry::Circle::new(frame, radius));
        let (t0, t1) = (0.0, 1.0);
        let fitted = pcurve_on(&arc, &triangle, t0, t1, false).expect("a smooth curve");
        let inverse = Inverse::new(&triangle);
        let start = inverse.at(&arc, t0, (t0, t1), None);
        let table = unrolled(&arc, &inverse, t0, t1, start).expect("the inverse along the curve");
        let exact = |t: f64| Ok(inverse.at(&arc, t, (t0, t1), Some(reference(&table, t))));
        let general = triangle
            .fit_pcurve(arc.spans(t0, t1), None, exact)
            .expect("a smooth curve");
        assert_eq!(fitted, general);
        let PCurve::Nurbs2(curve) = &fitted.0 else {
            panic!("a fit, got {:?}", fitted.0);
        };
        assert!(curve.points().iter().all(|p| p.y <= 1.0), "{:?}", curve.points());
    }

    /// Checks the surface `curve` sweeps over [0.1, 1.4] by the motion along `spine` that does not turn it, from 0.2 to
    /// 1.3 and back, against the sum of the two curves: the rims, the side lines and the side of the normal.
    fn translational(curve: &Curve, spine: &Curve) -> SweptAlong {
        let (t0, t1) = (0.1, 1.4);
        let mut last = None;
        for (at, to) in [(1.3, 0.2), (0.2, 1.3)] {
            let motion = SweepMotion::translating(spine.clone(), at);
            let swept = sweep(curve, t0, t1, &motion, to, 1e-6);
            let sum = |t: f64, v: f64| curve.eval(t) + spine.eval(v) - spine.eval(at);
            let on = |uv: Vec2| swept.surface.eval(uv.x, uv.y);
            for t in [t0, 0.8, t1] {
                assert!(on(swept.start.eval(t)).dist(sum(t, at)) < 1e-12);
                assert!(on(swept.end.eval(t)).dist(sum(t, to)) < 1e-12);
                for v in [0.2, 0.6, 1.3] {
                    assert!(on(swept.side(t).eval(v)).dist(sum(t, v)) < 1e-12);
                    assert!(on(swept.place(t, v)).dist(sum(t, v)) < 1e-12);
                    let ahead = spine.derivative(v) * signum_of_unit(to - at);
                    let normal = curve.derivative(t).cross(ahead).normalized().expect("regular");
                    let uv = swept.place(t, v);
                    let facing = if swept.normal_reversed { -1.0 } else { 1.0 };
                    assert!((swept.surface.normal(uv.x, uv.y) * facing).dist(normal) < 1e-11);
                }
            }
            last = Some(swept);
        }
        last.expect("two ways")
    }

    #[test]
    fn a_curve_that_is_not_turned_sweeps_the_simplest_surface_of_the_sum_of_two_curves() {
        let line = |d: Vec3| Curve::Line(Line::new(Vec3::new(1.0, 2.0, 3.0), d.normalized().expect("not zero")));
        let frame = Frame::new(Vec3::new(0.5, 0.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
        let arc = Curve::Circle(Circle::new(frame, 3.0));
        let oval = Curve::Ellipse(pm_geometry::Ellipse::new(frame, 3.0, 2.0));
        let bezier = |points: &[Vec3]| Curve::Nurbs(Arc::new(NurbsCurve::bezier(points.to_vec()).expect("regular")));
        // Splines continue beyond their knots, over which the check runs: C2.
        let flat = bezier(&[Vec3::ZERO, Vec3::new(1.0, 0.0, 1.0), Vec3::new(1.5, 0.0, 3.0)]);
        let ground = Curve::Circle(Circle::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::Y).expect("not parallel"),
            2.0,
        ));

        // A line along a line, along an arc and a spline across their plane, and in their plane.
        assert!(matches!(
            translational(&line(Vec3::Y), &line(Vec3::Z)).surface,
            Surface::Plane(_)
        ));
        assert!(matches!(
            translational(&line(Vec3::Y), &arc).surface,
            Surface::Cylinder(_)
        ));
        assert!(matches!(
            translational(&line(-Vec3::Y), &arc).surface,
            Surface::Cylinder(_)
        ));
        assert!(matches!(
            translational(&line(Vec3::new(1.0, 2.0, 0.5)), &arc).surface,
            Surface::Extrusion(_)
        ));
        assert!(matches!(
            translational(&line(Vec3::Y), &oval).surface,
            Surface::Extrusion(_)
        ));
        assert!(matches!(
            translational(&line(Vec3::Y), &flat).surface,
            Surface::Extrusion(_)
        ));
        let in_plane = Vec3::new(5.0, 0.0, 1.0);
        assert!(matches!(
            translational(&line(in_plane), &flat).surface,
            Surface::Plane(_)
        ));
        // A curve along a line is its extrusion, a cylinder where the line runs along the axis of the circle.
        assert!(matches!(
            translational(&ground, &line(Vec3::Z)).surface,
            Surface::Cylinder(_)
        ));
        assert!(matches!(
            translational(&ground, &line(Vec3::new(0.0, 0.3, 1.0))).surface,
            Surface::Extrusion(_)
        ));
        // Two conics have no form but the sum itself.
        assert!(matches!(translational(&ground, &arc).surface, Surface::Sweep(_)));
        assert!(matches!(translational(&ground, &oval).surface, Surface::Sweep(_)));
    }

    #[test]
    fn a_spline_that_is_not_turned_sweeps_a_nurbs_surface_along_a_spline() {
        let bezier = |points: &[Vec3]| Curve::Nurbs(Arc::new(NurbsCurve::bezier(points.to_vec()).expect("regular")));
        let profile = bezier(&[Vec3::ZERO, Vec3::X, Vec3::new(2.0, 1.0, 0.0)]);
        let spine = bezier(&[Vec3::ZERO, Vec3::Z, Vec3::new(0.0, 1.0, 2.0)]);
        for (at, to) in [(0.0, 1.0), (1.0, 0.0)] {
            let motion = SweepMotion::translating(spine.clone(), at);
            let swept = sweep(&profile, 0.0, 1.0, &motion, to, 1e-6);
            let Surface::Nurbs(surface) = &swept.surface else {
                panic!("a NURBS surface, got {}", swept.surface);
            };
            assert_eq!(surface.points().len(), 9);
            for (t, v) in [(0.0, 0.0), (0.3, 0.6), (1.0, 1.0)] {
                let uv = swept.place(t, v);
                let sum = profile.eval(t) + spine.eval(v) - spine.eval(at);
                assert!(surface.eval(uv.x, uv.y).dist(sum) < 1e-14);
            }
        }
    }
}
