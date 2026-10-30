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
    AnalyticSurface, Circle, Curve, CurveEval, ExtrusionSurface, Frame, Line, Line2, PCurve, Plane, Surface,
    SurfaceEval, covers_period,
};
use pm_numerics::{Box2, Comparison, Transform, Vec2, Vec3, classify, compare_parameters, larger_exact, smaller_exact};

use crate::create::{along, lies_in_plane, on_plane};
use crate::surface_surface::{Geometry, Raw, Unclosed, orientation};
use crate::{CoincidentRegion, Contact, GeometricAlgorithmsCurve, SearchRegion};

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
        | Surface::Blend(_) => None,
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
    let size = region.space.diagonal();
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
        Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) | Surface::Nurbs(_) | Surface::Blend(_) => {
            unreachable!("only straight surfaces run along a direction")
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
    let u_range = |period: Option<f64>| match period {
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
            let q = p.frame().origin() - d * (p.frame().origin() - origin).dot(d);
            // Every line along d in the plane meets the section once, at s = (x − q) · w for each of its points x:
            // the lines through the region are those of the region projected along d onto the section, not those of
            // the slice of the region in the plane of the section. A face of the plane across d (a strip running
            // obliquely to d) can miss that slice while lines along d cross it elsewhere.
            let across = |points: &mut dyn Iterator<Item = Vec3>| {
                points.fold(None, |range: Option<(f64, f64)>, x| {
                    let s = (x - q).dot(w);
                    Some(range.map_or((s, s), |(lo, hi)| {
                        (
                            smaller_exact(
                                lo,
                                s,
                                "places of points on the section, the outermost of which bound them",
                            ),
                            larger_exact(
                                hi,
                                s,
                                "places of points on the section, the outermost of which bound them",
                            ),
                        )
                    }))
                })
            };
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
                Some((f64::NEG_INFINITY, f64::INFINITY))
            };
            let Some((s0, s1)) = clip(in_space, in_uv) else {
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
            let (s0, s1) = u_range(Some(TAU));
            Ok(Some(Section {
                curve: Curve::Circle(Circle::new(Frame::from_axes(centre, f.x(), f.y(), f.z()), c.radius())),
                s0,
                s1,
            }))
        }
        Surface::Extrusion(e) => {
            let (s0, s1) = u_range(e.profile().period());
            let moved = moved_profile(e, origin, region, tol)?;
            Ok(Some(Section { curve: moved, s0, s1 }))
        }
        Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) | Surface::Nurbs(_) | Surface::Blend(_) => {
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
        Curve::Intersection(_) | Curve::Surface(_) => false,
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
fn clip(a: Option<(f64, f64)>, b: Option<(f64, f64)>) -> Option<(f64, f64)> {
    let ((a0, a1), (b0, b1)) = (a?, b?);
    let (lo, hi) = (
        larger_exact(
            a0,
            b0,
            "starts of ranges, the later of which starts their meet; a tie changes nothing",
        ),
        smaller_exact(
            a1,
            b1,
            "ends of ranges, the earlier of which ends their meet; a tie changes nothing",
        ),
    );
    match compare_parameters(lo, hi) {
        Comparison::Less => Some((lo, hi)),
        Comparison::Within | Comparison::Greater => None,
    }
}

/// The curve in the parameter plane of a straight surface of the line x + t · d, where x is the point of its section
/// at the parameter s: on a plane its image, on a cylinder or an extrusion the line of constant u = s.
fn lift(surface: &Surface, s: f64, x: Vec3, d: Vec3) -> PCurve {
    match surface {
        Surface::Plane(p) => PCurve::Line2(Line2::new(p.uv_of(x, Vec2::ZERO), along(p, d))),
        Surface::Cylinder(c) => {
            let f = c.frame();
            PCurve::Line2(Line2::new(Vec2::new(s, f.local(x).z), Vec2::new(0.0, d.dot(f.z()))))
        }
        Surface::Extrusion(e) => {
            let v = (x - e.profile().eval(s)).dot(e.direction());
            PCurve::Line2(Line2::new(Vec2::new(s, v), Vec2::new(0.0, d.dot(e.direction()))))
        }
        Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) | Surface::Nurbs(_) | Surface::Blend(_) => {
            unreachable!("only straight surfaces have lines along their direction")
        }
    }
}

/// The range of t in which the line x + t · d lies in the search region: in its space and, by the curves in the
/// parameter planes, in both parameter ranges.
pub(crate) fn line_range(x: Vec3, d: Vec3, pa: &PCurve, pb: &PCurve, region: &SearchRegion) -> Option<(f64, f64)> {
    let in_plane = |p: &PCurve, uv: Box2| match p {
        PCurve::Line2(l) => uv.clip_line(l.origin(), l.direction()),
        PCurve::Circle2(_)
        | PCurve::Ellipse2(_)
        | PCurve::Sinusoid2(_)
        | PCurve::Nurbs2(_)
        | PCurve::Intersection(_) => {
            unreachable!("a line along a straight surface is a line in (u, v)")
        }
    };
    let range = clip(region.space.clip_line(x, d), in_plane(pa, region.uv_a));
    clip(range, in_plane(pb, region.uv_b))
}

/// Two straight surfaces along the direction d: their sections at the plane through the middle of the search space
/// intersected as curves; every point a line along d over the range in which it lies in the region, every common
/// piece a region with the orientation of the normals at its middle.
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
            let line = Curve::Line(Line::new(p.position, d));
            geometry
                .branches
                .push(Raw::exact(line, pa, pb, (t0, t1), false, p.contact));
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
/// [`Unclosed::Traced`] if the curve does not lie in the plane within the resolutions its exact curve in the parameter
/// plane of the plane needs (the plane is tilted within the tolerance but beyond the angular resolution), or if the
/// profile does not lie perpendicular to the direction.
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
    let period = e.profile().period();
    if !lies_in_plane(&curve, plane) {
        return Err(Unclosed::Traced);
    }
    let (t0, t1, closed) = match period {
        Some(p) if covers_period(uv.min.x, uv.max.x, p) => {
            let start = if uv.min.x.is_finite() { uv.min.x } else { 0.0 };
            (start, start + p, true)
        }
        _ => {
            assert!(
                uv.min.x.is_finite() && uv.max.x.is_finite(),
                "the search region is bounded in u on a straight surface that is not periodic, got {uv:?}"
            );
            (uv.min.x, uv.max.x, false)
        }
    };
    if !curve.bounding_box(t0, t1).intersects(&region.space) {
        return Ok(Geometry::default());
    }
    let pcurve_a = on_plane(&curve, plane);
    let pcurve_b = PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::X));
    Ok(Geometry {
        branches: vec![Raw::exact(
            curve,
            pcurve_a,
            pcurve_b,
            (t0, t1),
            closed,
            Contact::Transversal,
        )],
        ..Geometry::default()
    })
}
