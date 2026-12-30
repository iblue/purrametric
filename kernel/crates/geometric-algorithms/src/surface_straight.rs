//! The family of the parallel direction among the intersections of two surfaces in closed form, and the special case
//! of a plane perpendicular to the direction of an extrusion.
//!
//! Straight surfaces are the plane (with every direction in it), the cylinder (with its axis) and the extrusion (with
//! its direction). Two of them with the same direction are cut by a plane perpendicular to it into two curves (plane:
//! a line, cylinder: a circle, extrusion: its profile moved into the plane), and those are intersected as curves:
//! every crossing is a line along the direction, every touch a line with `Tangential`, every common piece a region
//! where the surfaces lie on each other. A plane perpendicular to the direction of an extrusion cuts its profile
//! moved into the plane, a line of constant v on the extrusion. A plane across a cylinder is a circle about a common
//! axis (see the family of the common axis).

use std::f64::consts::TAU;

use pm_geometry::{
    Circle, Curve, CurveEval, ExtrusionSurface, Frame, Line, Line2, PCurve, PCurveEval, Plane, Surface, SurfaceEval,
    covers_period,
};
use pm_numerics::{Box2, Comparison, Range, Transform, Vec2, Vec3, classify, larger_exact, larger_tolerance};

use crate::create::in_plane;
use crate::surface_surface::{Geometry, Raw, Unclosed, orientation};
use crate::{CoincidentRegion, Contact, GeometricAlgorithmsCurve, SearchRegion};

/// The least lever over which two directions are compared here, in tolerances: over a thousand of them an angle counts
/// as none up to a thousandth. In a region no wider than the tolerance every direction would be parallel and
/// perpendicular to every other.
const LEAST_LEVER: f64 = 1e3;

/// The direction of a cylinder or an extrusion; empty for every other surface.
fn direction_of(surface: &Surface) -> Option<Vec3> {
    match surface {
        Surface::Cylinder(c) => Some(c.frame().z()),
        Surface::Extrusion(e) => Some(e.direction()),
        Surface::Plane(_)
        | Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Torus(_)
        | Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Blend(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Offset(_) => None,
    }
}

/// True for the straight surfaces: the plane, the cylinder and the extrusion.
fn is_straight(s: &Surface) -> bool {
    matches!(s, Surface::Plane(_) | Surface::Cylinder(_) | Surface::Extrusion(_))
}

/// The family of the parallel direction for a pair of straight surfaces, and the special case of a plane perpendicular
/// to the direction of an extrusion; empty for every other pair or position. Every unordered pair once: a plane or a
/// cylinder against a cylinder or an extrusion, an extrusion against an extrusion, the reverse order swapped.
///
/// # Errors
/// [`Unclosed::Traced`] where a section or a moved profile has no exact form; [`Unclosed::Failed`] if the
/// intersection of the sections fails.
pub(crate) fn parallel(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    tol: f64,
) -> Result<Option<Geometry>, Unclosed> {
    if !is_straight(a) || !is_straight(b) || matches!((a, b), (Surface::Plane(_), Surface::Plane(_))) {
        return Ok(None);
    }
    if direction_of(b).is_none() || (matches!(a, Surface::Extrusion(_)) && matches!(b, Surface::Cylinder(_))) {
        return Ok(parallel(b, a, &region.swapped(), tol)?.map(Geometry::swapped));
    }
    let d = direction_of(b).expect("b is a cylinder or an extrusion");
    let size = larger_exact(
        region.space.diagonal(),
        LEAST_LEVER * tol,
        "the size of a region against the least lever a direction is measured over; a tie changes nothing",
    );
    let along_d = |u: Vec3| u.is_parallel_within(d, size, tol);
    match a {
        Surface::Plane(p) => {
            let n = p.frame().z();
            if n.is_perpendicular_within(d, size, tol) {
                along_direction(a, b, d, region, tol).map(Some)
            } else if along_d(n) && matches!(b, Surface::Extrusion(_)) {
                across_plane(p, b, region, tol).map(Some)
            } else {
                Ok(None)
            }
        }
        Surface::Cylinder(_) | Surface::Extrusion(_) => {
            let own = direction_of(a).expect("a is a cylinder or an extrusion");
            if along_d(own) {
                along_direction(a, b, d, region, tol).map(Some)
            } else {
                Ok(None)
            }
        }
        Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Torus(_)
        | Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Blend(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Offset(_) => {
            unreachable!("only straight surfaces run along a direction")
        }
    }
}

/// The range of u of `uv` on a profile with the period `period`, and whether it is a whole period: one period from its
/// start, or from 0 where it has none, where it covers one ([`covers_period`]), otherwise the range itself.
///
/// # Preconditions
/// The range is bounded where the profile is not periodic.
pub(crate) fn u_range(uv: Box2, period: Option<f64>) -> (f64, f64, bool) {
    match period {
        Some(p) if covers_period(uv.min.x, uv.max.x, p) => {
            let start = if uv.min.x.is_finite() { uv.min.x } else { 0.0 };
            (start, start + p, true)
        }
        _ => {
            assert!(
                uv.min.x.is_finite() && uv.max.x.is_finite(),
                "the search region is bounded in u on a surface that is not periodic, got {uv:?}"
            );
            (uv.min.x, uv.max.x, false)
        }
    }
}

/// The curve a straight surface cuts out of the plane perpendicular to d through `origin`, with the range of its
/// parameter within the search region.
struct Section {
    curve: Curve,
    s0: f64,
    s1: f64,
}

/// The section of a plane, a cylinder or an extrusion running along d, at the plane through `origin` perpendicular
/// to d, within `uv` and `space` projected along d: a plane gives a line (its parameter the arc length) over the
/// range through which lines along d can meet the region, a cylinder the circle about its axis with its frame
/// (parameter u), an extrusion its profile moved into the plane (parameter u). Empty if the section misses the
/// region.
///
/// # Errors
/// [`Unclosed::Traced`] for an extrusion whose profile does not lie in a plane perpendicular to its direction: its
/// section would be the profile projected, a curve of another shape.
fn section(
    surface: &Surface,
    uv: Box2,
    d: Vec3,
    origin: Vec3,
    region: &SearchRegion,
    tol: f64,
) -> Result<Option<Section>, Unclosed> {
    let bounded = |period: Option<f64>| match period {
        Some(p) if !(uv.min.x.is_finite() && uv.max.x.is_finite()) => (0.0, p),
        _ => {
            assert!(
                uv.min.x.is_finite() && uv.max.x.is_finite(),
                "the search region is bounded in u on a straight surface that is not periodic, got {uv:?}"
            );
            (uv.min.x, uv.max.x)
        }
    };
    match surface {
        Surface::Plane(p) => {
            let n = p.frame().z();
            let w = d
                .cross(n)
                .normalized()
                .expect("the direction lies in the plane, across its normal");
            // The foot of `origin` on the plane, in the plane through `origin` up to the angle between d and the plane
            // over their distance. The origin of the plane moved along d would leave the plane by that angle over a
            // way as long as the plane's origin is far, not over the region the angle was compared for.
            let q = origin - n * (origin - p.frame().origin()).dot(n);
            // Every line along d in the plane meets the section once, at s = (x − q) · w for each of its points x:
            // the lines through the region are those of the region projected along d onto the section, not those of
            // the slice of the region in the plane of the section. A face of the plane across d (a strip running
            // obliquely to d) can miss that slice while lines along d cross it elsewhere.
            let across = |points: &mut dyn Iterator<Item = Vec3>| Range::hull(points.map(|x| (x - q).dot(w)));
            let in_space = across(&mut region.space.corners().into_iter());
            let in_uv = if uv.is_finite() {
                let corners = [
                    uv.min,
                    Vec2::new(uv.max.x, uv.min.y),
                    uv.max,
                    Vec2::new(uv.min.x, uv.max.y),
                ];
                across(&mut corners.into_iter().map(|c| surface.eval(c.x, c.y)))
            } else {
                Some(Range::ALL)
            };
            let Some((s0, s1)) = clip(in_space, in_uv).map(Range::ends) else {
                return Ok(None);
            };
            Ok(Some(Section {
                curve: Curve::Line(Line::new(q, w)),
                s0,
                s1,
            }))
        }
        Surface::Cylinder(c) => {
            let f = c.frame();
            let centre = f.origin() + f.z() * (origin - f.origin()).dot(f.z());
            let (s0, s1) = bounded(Some(TAU));
            Ok(Some(Section {
                curve: Curve::Circle(Circle::new(Frame::from_axes(centre, f.x(), f.y(), f.z()), c.radius())),
                s0,
                s1,
            }))
        }
        Surface::Extrusion(e) => {
            let (s0, s1) = bounded(e.profile().period());
            let moved = moved_profile(e, origin, region, tol)?;
            Ok(Some(Section { curve: moved, s0, s1 }))
        }
        Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Torus(_)
        | Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Blend(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Offset(_) => {
            unreachable!("only straight surfaces have a section along their direction")
        }
    }
}

/// The profile of the extrusion moved along its direction into the plane through `origin` perpendicular to it: exact,
/// because moving is affine (a NURBS curve moves with its control points).
///
/// # Errors
/// [`Unclosed::Traced`] if the profile does not lie in a plane perpendicular to the direction (rule for directions
/// over the search region; a NURBS curve by its control points, whose hull holds it).
fn moved_profile(e: &ExtrusionSurface, origin: Vec3, region: &SearchRegion, tol: f64) -> Result<Curve, Unclosed> {
    let d = e.direction();
    let size = region.space.diagonal();
    let flat = match e.profile() {
        Curve::Line(l) => l.direction().is_perpendicular_within(d, size, tol),
        Curve::Circle(c) => c.frame().z().is_parallel_within(d, size, tol),
        Curve::Ellipse(el) => el.frame().z().is_parallel_within(d, size, tol),
        Curve::Nurbs(n) => {
            // The offset of each control point along d from the first against the tolerance: within it the hull, and
            // so the profile, lies in the plane through the first; beyond it the profile is traced.
            let base = n.points()[0];
            n.points()
                .iter()
                .all(|&p| classify((p - base).dot(d), tol) == Comparison::Within)
        }
        Curve::Surface(_) => false,
    };
    if !flat {
        return Err(Unclosed::Traced);
    }
    let base = e.profile().eval(0.0);
    Ok(e.profile()
        .transformed(&Transform::from_translation(d * (origin - base).dot(d))))
}

/// The meet of two optional ranges of the parameter of a line; empty where they do not overlap by more than the
/// parameter resolution (a sliver, where the line only grazes the region, is no range).
fn clip(a: Option<Range>, b: Option<Range>) -> Option<Range> {
    a?.overlap(b?)
}

/// The curve in the parameter plane of a straight surface of the line x + t · d, where x is the point of its section
/// at the parameter s: on a plane its image, on a cylinder or an extrusion the line of constant u = s.
fn lift(surface: &Surface, s: f64, x: Vec3, d: Vec3) -> PCurve {
    match surface {
        Surface::Plane(p) => p.line_on_plane(&Line::new(x, d)),
        Surface::Cylinder(c) => {
            let f = c.frame();
            PCurve::Line2(Line2::new(Vec2::new(s, f.local(x).z), Vec2::new(0.0, d.dot(f.z()))))
        }
        Surface::Extrusion(e) => {
            let v = (x - e.profile().eval(s)).dot(e.direction());
            PCurve::Line2(Line2::new(Vec2::new(s, v), Vec2::new(0.0, d.dot(e.direction()))))
        }
        Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Torus(_)
        | Surface::Nurbs(_)
        | Surface::Subd(_)
        | Surface::Blend(_)
        | Surface::Sweep(_)
        | Surface::Loft(_)
        | Surface::GuidedLoft(_)
        | Surface::Offset(_) => {
            unreachable!("only straight surfaces have lines along their direction")
        }
    }
}

/// The range of t in which the line x + t · d lies in the search region: in its space and, by the curves in the
/// parameter planes, in both parameter ranges.
pub(crate) fn line_range(x: Vec3, d: Vec3, pa: &PCurve, pb: &PCurve, region: &SearchRegion) -> Option<(f64, f64)> {
    let in_plane = |p: &PCurve, uv: Box2| match p {
        PCurve::Line2(l) => uv.clip_line(l.origin(), l.direction()),
        PCurve::Circle2(_) | PCurve::Ellipse2(_) | PCurve::Sinusoid2(_) | PCurve::Nurbs2(_) => {
            unreachable!("a line along a straight surface is a line in (u, v)")
        }
    };
    let range = clip(region.space.clip_line(x, d), in_plane(pa, region.uv_a));
    clip(range, in_plane(pb, region.uv_b)).map(Range::ends)
}

/// Two straight surfaces along the direction d: their sections at the plane through the middle of the search space
/// intersected as curves; every point a line along d over the range in which it lies in the region, every common
/// piece a region with the orientation of the normals at its middle. A line deviates by its largest distance from the
/// images of its curves in the parameter planes: rounding where both surfaces run along d, and up to the tolerance
/// where one runs along it within the tolerance only, or where the sections touch without meeting.
fn along_direction(a: &Surface, b: &Surface, d: Vec3, region: &SearchRegion, tol: f64) -> Result<Geometry, Unclosed> {
    let origin = region.space.center();
    let (Some(sa), Some(sb)) = (
        section(a, region.uv_a, d, origin, region, tol)?,
        section(b, region.uv_b, d, origin, region, tol)?,
    ) else {
        return Ok(Geometry::default());
    };
    let x = sa.curve.intersect_curve(&sb.curve, sa.s0, sa.s1, sb.s0, sb.s1, tol)?;
    let mut geometry = Geometry::default();
    for p in &x.points {
        let (pa, pb) = (lift(a, p.t, p.position, d), lift(b, p.s, p.position, d));
        if let Some((t0, t1)) = line_range(p.position, d, &pa, &pb, region) {
            let line = Line::new(p.position, d);
            // The line and both images are affine in the parameter, so their distance is largest at an end.
            let deviation = [(a, &pa), (b, &pb)]
                .into_iter()
                .flat_map(|(surface, pcurve)| {
                    [t0, t1].map(|t| {
                        let uv = pcurve.eval(t);
                        surface.eval(uv.x, uv.y).dist(line.eval(t))
                    })
                })
                .fold(0.0, larger_tolerance);
            geometry.branches.push(Raw {
                deviation,
                ..Raw::exact(Curve::Line(line), pa, pb, (t0, t1), false, p.contact)
            });
        }
    }
    for o in &x.overlaps {
        let middle = sa.curve.eval((o.t0 + o.t1) / 2.0);
        geometry.regions.push(CoincidentRegion {
            orientation: orientation(a, b, middle, region),
        });
    }
    Ok(geometry)
}

/// A plane perpendicular to the direction of an extrusion: the profile moved into the plane, a line of constant v on
/// the extrusion over the range of u of the region (closed if that range is a whole period of a closed profile).
/// Nothing if the curve misses the space of the region.
///
/// # Errors
/// [`Unclosed::Traced`] if the curve over the range of the region does not lie in the plane within the linear
/// resolution, which its exact curve in the parameter plane needs (the plane tilted within the tolerance but so far
/// that the rim of the profile leaves it by more, [`crate::create::in_plane`]), or if the profile does not lie
/// perpendicular to the direction.
fn across_plane(plane: &Plane, b: &Surface, region: &SearchRegion, tol: f64) -> Result<Geometry, Unclosed> {
    let n = plane.frame().z();
    let p0 = plane.frame().origin();
    let uv = region.uv_b;
    let Surface::Extrusion(e) = b else {
        unreachable!("across_plane takes an extrusion")
    };
    let d = e.direction();
    let curve = moved_profile(e, p0, region, tol)?;
    let v = (p0 - e.profile().eval(0.0)).dot(n) / d.dot(n);
    let (t0, t1, closed) = u_range(uv, e.profile().period());
    let Some((pcurve_a, shift)) = in_plane(&curve, plane, t0, t1) else {
        return Err(Unclosed::Traced);
    };
    if !curve.bounding_box(t0, t1).intersects(&region.space) {
        return Ok(Geometry::default());
    }
    let pcurve_b = PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::X));
    // The curve on the plane lies as far from the curve as its points moved onto the plane.
    let branch = Raw {
        deviation: shift,
        ..Raw::exact(curve, pcurve_a, pcurve_b, (t0, t1), closed, Contact::Transversal)
    };
    Ok(Geometry {
        branches: vec![branch],
        ..Geometry::default()
    })
}
