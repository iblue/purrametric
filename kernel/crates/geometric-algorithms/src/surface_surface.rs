//! The intersection of two surfaces within a search region: points, branches and the regions where they lie on each
//! other, decided with a tolerance.
//!
//! Closed forms of two families and one special case, each deciding positions by the rule for directions of the
//! tolerance model (an angle times the diagonal of the space of the region at most the tolerance):
//!
//! - **Parallel direction.** Straight surfaces are the plane (with every direction in it), the cylinder (with its
//!   axis) and the extrusion (with its direction). Two of them with the same direction are cut by a plane
//!   perpendicular to it into two curves (plane: a line, cylinder: a circle, extrusion: its profile moved into the
//!   plane), and those are intersected as curves: every crossing is a line along the direction, every touch a line
//!   with `Tangential`, every common piece a region where the surfaces lie on each other.
//! - **Common axis.** A plane perpendicular to the axis of a cylinder cuts it in a circle about the axis, a plane
//!   perpendicular to the direction of an extrusion in its profile moved into the plane; a circle (or the profile) is
//!   a line of constant v on the surface.
//! - **Two planes** meet in a line along n_a × n_b, or lie on each other where they are parallel and their distance is
//!   within the tolerance.
//!
//! Every other position of these surfaces, and every pair with a cone, a sphere or a torus, is traced (see the
//! intersection without a closed form): its branches are intersection curves. A plane that cuts a cylinder obliquely
//! is among them; its ellipse would be a closed form only with a curve fitted in the parameter plane of the cylinder,
//! a wave in (u, v), and tracing gives that curve with the same accuracy.
//!
//! The branches of the closed forms or of tracing are then assembled with the hints: a branch that runs along a known branch is
//! replaced by it over that piece; every branch is split at every point of `through` it passes within the tolerance,
//! and ends at a hint point near its end or else at a point `Boundary` where it leaves the search region. Pieces not
//! longer than the tolerance fall away. Every hint point is in the result: `Junction` where branches meet, `Touching`
//! where none runs.

use std::f64::consts::TAU;

use pm_geometry::{
    AnalyticSurface, Circle, Curve, CurveEval, DomainLimit, ExtrusionSurface, Frame, Line, Line2, PCurve, PCurveEval,
    Plane, Surface, SurfaceEval, representative_from,
};
use pm_numerics::{Box2, LINEAR_RESOLUTION, Transform, Vec2, Vec3};

use crate::create::{along, lies_in_plane, on_plane};
use crate::curve_distance::{is_longer_than, project};
use crate::surface_distance;
use crate::surface_traced::traced;
use crate::{
    BranchEnds, CoincidentRegion, Contact, GeometricAlgorithmsCurve, Hints, IntersectionBranch, IntersectionError,
    IntersectionPoint, Orientation, PointKind, SearchRegion, SurfaceIntersection,
};

/// See [`crate::GeometricAlgorithmsSurface::intersect`]. Every unordered pair once, the earlier variant first.
pub(crate) fn intersect(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
) -> Result<SurfaceIntersection, IntersectionError> {
    assert!(tol > 0.0, "a tolerance is positive, got {tol}");
    assert!(
        !region.uv_a.is_empty() && !region.uv_b.is_empty() && region.space.is_finite() && !region.space.is_empty(),
        "a search region has parameter ranges and a finite range in space, got {region:?}"
    );
    let geometry = match closed_form(a, b, region, tol) {
        Ok(geometry) => geometry,
        Err(Unclosed::Traced) => traced(a, b, region, hints, tol)?,
        Err(Unclosed::Failed(e)) => return Err(e),
    };
    Ok(assemble(a, b, region, hints, tol, geometry))
}

/// Why a closed form gives no result.
enum Unclosed {
    /// No closed form applies to the position of the surfaces: the pair is traced.
    Traced,
    /// The closed form failed.
    Failed(IntersectionError),
}

impl From<IntersectionError> for Unclosed {
    fn from(e: IntersectionError) -> Unclosed {
        Unclosed::Failed(e)
    }
}

/// A branch before the hints: the curve with both curves in the parameter planes over its range, `closed` if it runs
/// over a whole period without ends; at each end the reason of a surface whose range ends there, and the largest
/// deviation of the curves from each other.
#[derive(Clone, Debug)]
pub(crate) struct Raw {
    pub(crate) curve: Curve,
    pub(crate) pcurve_a: PCurve,
    pub(crate) pcurve_b: PCurve,
    pub(crate) t0: f64,
    pub(crate) t1: f64,
    pub(crate) closed: bool,
    pub(crate) contact: Contact,
    pub(crate) limits: [Option<DomainLimit>; 2],
    pub(crate) deviation: f64,
}

impl Raw {
    /// A branch of a closed form: exact, so its deviation is the linear resolution, and its ends lie where the region
    /// ends.
    fn exact(
        curve: Curve,
        pcurve_a: PCurve,
        pcurve_b: PCurve,
        (t0, t1): (f64, f64),
        closed: bool,
        contact: Contact,
    ) -> Raw {
        Raw {
            curve,
            pcurve_a,
            pcurve_b,
            t0,
            t1,
            closed,
            contact,
            limits: [None, None],
            deviation: LINEAR_RESOLUTION,
        }
    }
}

/// The result of a closed form or of tracing: its branches, the regions where the surfaces lie on each other, and
/// the isolated points where they touch.
#[derive(Clone, Debug, Default)]
pub(crate) struct Geometry {
    pub(crate) branches: Vec<Raw>,
    pub(crate) regions: Vec<CoincidentRegion>,
    pub(crate) points: Vec<IntersectionPoint>,
}

impl Geometry {
    /// The same with the roles of a and b swapped.
    fn swapped(self) -> Geometry {
        Geometry {
            branches: self
                .branches
                .into_iter()
                .map(|r| Raw {
                    pcurve_a: r.pcurve_b,
                    pcurve_b: r.pcurve_a,
                    ..r
                })
                .collect(),
            regions: self.regions,
            points: self
                .points
                .into_iter()
                .map(|p| IntersectionPoint {
                    uv_a: p.uv_b,
                    uv_b: p.uv_a,
                    ..p
                })
                .collect(),
        }
    }
}

/// The closed form of the pair, see the module.
fn closed_form(a: &Surface, b: &Surface, region: &SearchRegion, tol: f64) -> Result<Geometry, Unclosed> {
    match (a, b) {
        (Surface::Plane(x), Surface::Plane(y)) => Ok(plane_plane(x, y, region, tol)),
        (Surface::Plane(_), Surface::Cylinder(_) | Surface::Extrusion(_))
        | (Surface::Cylinder(_), Surface::Cylinder(_) | Surface::Extrusion(_))
        | (Surface::Extrusion(_), Surface::Extrusion(_)) => straight(a, b, region, tol),
        (Surface::Cylinder(_) | Surface::Extrusion(_), Surface::Plane(_))
        | (Surface::Extrusion(_), Surface::Cylinder(_)) => Ok(straight(b, a, &region.swapped(), tol)?.swapped()),
        (
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_)
            | Surface::Extrusion(_),
            Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_),
        )
        | (
            Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_),
            Surface::Plane(_) | Surface::Cylinder(_) | Surface::Extrusion(_),
        ) => Err(Unclosed::Traced),
    }
}

/// The direction of a cylinder or an extrusion; empty for every other surface.
fn direction_of(surface: &Surface) -> Option<Vec3> {
    match surface {
        Surface::Cylinder(c) => Some(c.frame().z()),
        Surface::Extrusion(e) => Some(e.direction()),
        Surface::Plane(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => None,
    }
}

/// A plane, a cylinder or an extrusion (a) against a cylinder or an extrusion (b) with the direction d: the family of
/// the parallel direction if a runs along d, the common axis if a is a plane perpendicular to d, otherwise traced.
fn straight(a: &Surface, b: &Surface, region: &SearchRegion, tol: f64) -> Result<Geometry, Unclosed> {
    let d = direction_of(b).expect("b is a cylinder or an extrusion");
    let size = region.space.diagonal();
    let parallel = |u: Vec3| u.cross(d).length() * size <= tol;
    match a {
        Surface::Plane(p) => {
            let n = p.frame().z();
            if n.dot(d).abs() * size <= tol {
                along_direction(a, b, d, region, tol)
            } else if parallel(n) {
                across_plane(p, b, region, tol)
            } else {
                Err(Unclosed::Traced)
            }
        }
        Surface::Cylinder(_) | Surface::Extrusion(_) => {
            let own = direction_of(a).expect("a is a cylinder or an extrusion");
            if parallel(own) {
                along_direction(a, b, d, region, tol)
            } else {
                Err(Unclosed::Traced)
            }
        }
        Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => {
            unreachable!("straight takes a plane, a cylinder or an extrusion as a")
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
/// to d, within `uv` and `space`: a plane gives a line (its parameter the arc length), a cylinder the circle about its
/// axis with its frame (parameter u), an extrusion its profile moved into the plane (parameter u). Empty if the
/// section misses the region.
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
            let Some((s0, s1)) = clip(
                region.space.clip_line(q, w),
                uv.clip_line(p.uv_of(q, Vec2::ZERO), along(p, w)),
            ) else {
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
        Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => {
            unreachable!("only straight surfaces have a section along their direction")
        }
    }
}

/// The profile of the extrusion moved along its direction into the plane through `origin` perpendicular to it.
///
/// # Errors
/// [`Unclosed::Traced`] if the profile does not lie in a plane perpendicular to the direction (rule for directions
/// over the search region).
fn moved_profile(e: &ExtrusionSurface, origin: Vec3, region: &SearchRegion, tol: f64) -> Result<Curve, Unclosed> {
    let d = e.direction();
    let size = region.space.diagonal();
    let flat = match e.profile() {
        Curve::Line(l) => l.direction().dot(d).abs() * size <= tol,
        Curve::Circle(c) => c.frame().z().cross(d).length() * size <= tol,
        Curve::Ellipse(el) => el.frame().z().cross(d).length() * size <= tol,
        Curve::Intersection(_) | Curve::Surface(_) => false,
    };
    if !flat {
        return Err(Unclosed::Traced);
    }
    let base = e.profile().eval(0.0);
    Ok(e.profile()
        .transformed(&Transform::from_translation(d * (origin - base).dot(d))))
}

/// The meet of two optional ranges.
fn clip(a: Option<(f64, f64)>, b: Option<(f64, f64)>) -> Option<(f64, f64)> {
    let ((a0, a1), (b0, b1)) = (a?, b?);
    let (lo, hi) = (a0.max(b0), a1.min(b1));
    (lo < hi).then_some((lo, hi))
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
        Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => {
            unreachable!("only straight surfaces have lines along their direction")
        }
    }
}

/// The range of t in which the line x + t · d lies in the search region: in its space and, by the curves in the
/// parameter planes, in both parameter ranges.
fn line_range(x: Vec3, d: Vec3, pa: &PCurve, pb: &PCurve, region: &SearchRegion) -> Option<(f64, f64)> {
    let in_plane = |p: &PCurve, uv: Box2| match p {
        PCurve::Line2(l) => uv.clip_line(l.origin(), l.direction()),
        PCurve::Circle2(_) | PCurve::Ellipse2(_) | PCurve::Intersection(_) => {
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

/// How the normals of a and b lie at the point x of both: the normals at its feet within the search region.
fn orientation(a: &Surface, b: &Surface, x: Vec3, region: &SearchRegion) -> Orientation {
    let (ua, _) = surface_distance::project(a, x, region.uv_a);
    let (ub, _) = surface_distance::project(b, x, region.uv_b);
    if a.normal(ua.x, ua.y).dot(b.normal(ub.x, ub.y)) > 0.0 {
        Orientation::Same
    } else {
        Orientation::Opposite
    }
}

/// A plane perpendicular to the direction of a cylinder or an extrusion: the circle about the axis, or the profile,
/// moved into the plane, a line of constant v on the surface over the range of u of the region (closed if that range
/// is a whole period). Nothing if the curve misses the space of the region.
///
/// # Errors
/// [`Unclosed::Traced`] if the curve does not lie in the plane within the resolutions its exact curve in the parameter
/// plane of the plane needs (the plane is tilted within the tolerance but beyond the angular resolution), or for an
/// extrusion whose profile does not lie perpendicular to its direction.
fn across_plane(plane: &Plane, b: &Surface, region: &SearchRegion, tol: f64) -> Result<Geometry, Unclosed> {
    let n = plane.frame().z();
    let p0 = plane.frame().origin();
    let uv = region.uv_b;
    let (curve, v, period) = match b {
        Surface::Cylinder(c) => {
            let f = c.frame();
            let v = (p0 - f.origin()).dot(n) / f.z().dot(n);
            let centre = f.origin() + f.z() * v;
            let circle = Circle::new(Frame::from_axes(centre, f.x(), f.y(), f.z()), c.radius());
            (Curve::Circle(circle), v, Some(TAU))
        }
        Surface::Extrusion(e) => {
            let d = e.direction();
            let moved = moved_profile(e, p0, region, tol)?;
            let v = (p0 - e.profile().eval(0.0)).dot(n) / d.dot(n);
            (moved, v, e.profile().period())
        }
        Surface::Plane(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => {
            unreachable!("across_plane takes a cylinder or an extrusion")
        }
    };
    if !lies_in_plane(&curve, plane) {
        return Err(Unclosed::Traced);
    }
    let (t0, t1, closed) = match period {
        Some(p) if !(uv.min.x.is_finite() && uv.max.x.is_finite()) || uv.max.x - uv.min.x >= p => {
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
    let pcurve_b = PCurve::Line2(Line2::new(Vec2::new(0.0, v), Vec2::new(1.0, 0.0)));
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

/// Two planes: a line along n_a × n_b through the point of both nearest to the middle of the search space, over the
/// range in which it lies in the region; parallel by the rule for directions, then a region if their distance is
/// within the tolerance, otherwise nothing.
fn plane_plane(a: &Plane, b: &Plane, region: &SearchRegion, tol: f64) -> Geometry {
    let (na, nb) = (a.frame().z(), b.frame().z());
    let c = na.cross(nb);
    if c.length() * region.space.diagonal() <= tol {
        if (b.frame().origin() - a.frame().origin()).dot(na).abs() > tol {
            return Geometry::default();
        }
        let orientation = if na.dot(nb) > 0.0 {
            Orientation::Same
        } else {
            Orientation::Opposite
        };
        return Geometry {
            regions: vec![CoincidentRegion { orientation }],
            ..Geometry::default()
        };
    }
    let d = c.normalized().expect("the planes are not parallel");
    let (ha, hb) = (na.dot(a.frame().origin()), nb.dot(b.frame().origin()));
    let on_both = (nb.cross(c) * ha + c.cross(na) * hb) * (1.0 / c.dot(c));
    let x = on_both + d * (region.space.center() - on_both).dot(d);
    let pa = PCurve::Line2(Line2::new(a.uv_of(x, Vec2::ZERO), along(a, d)));
    let pb = PCurve::Line2(Line2::new(b.uv_of(x, Vec2::ZERO), along(b, d)));
    let Some((t0, t1)) = line_range(x, d, &pa, &pb, region) else {
        return Geometry::default();
    };
    let line = Curve::Line(Line::new(x, d));
    Geometry {
        branches: vec![Raw::exact(line, pa, pb, (t0, t1), false, Contact::Transversal)],
        ..Geometry::default()
    }
}

/// The branches and points of the result from the closed form or from tracing and the hints, see the module.
fn assemble(
    a: &Surface,
    b: &Surface,
    region: &SearchRegion,
    hints: &Hints,
    tol: f64,
    geometry: Geometry,
) -> SurfaceIntersection {
    let mut points: Vec<IntersectionPoint> = hints
        .through
        .iter()
        .enumerate()
        .map(|(i, &position)| IntersectionPoint {
            position,
            uv_a: surface_distance::project(a, position, region.uv_a).0,
            uv_b: surface_distance::project(b, position, region.uv_b).0,
            kind: PointKind::Touching,
            hint: Some(i),
        })
        .collect();
    let mut branches: Vec<IntersectionBranch> = Vec::new();
    for known in &hints.known {
        if let BranchEnds::Open(start, end) = known.ends {
            points[start].kind = PointKind::Junction;
            points[end].kind = PointKind::Junction;
        }
        branches.push(known.clone());
    }
    points.extend(geometry.points);
    for raw in geometry.branches {
        let period = raw.curve.period().filter(|_| raw.closed);
        for (t0, t1, closed) in uncovered(&raw, &hints.known, period, tol) {
            // The reasons at the ends hold only where the piece ends where the branch does.
            let limits = [
                raw.limits[0].filter(|_| t0 == raw.t0),
                raw.limits[1].filter(|_| t1 == raw.t1),
            ];
            let piece = Raw {
                t0,
                t1,
                closed,
                limits,
                ..raw.clone()
            };
            split(&piece, &hints.through, &mut points, &mut branches, tol);
        }
    }
    SurfaceIntersection {
        points,
        branches,
        regions: geometry.regions,
    }
}

/// The pieces of a branch not covered by a known branch: a known branch covers the range between the feet of its
/// ends on the branch if its ends and its middle lie within the tolerance of the branch (and its deviation). A closed
/// branch stays closed if nothing covers it; otherwise its uncovered arcs are open.
fn uncovered(raw: &Raw, known: &[IntersectionBranch], period: Option<f64>, tol: f64) -> Vec<(f64, f64, bool)> {
    let mut covered: Vec<(f64, f64)> = Vec::new();
    for k in known {
        let limit = tol + k.deviation;
        let middle = (k.t0 + k.t1) / 2.0;
        let feet = [k.t0, middle, k.t1].map(|t| project(&raw.curve, k.curve.eval(t), raw.t0, raw.t1));
        if feet.iter().any(|&(_, distance)| distance > limit) {
            continue;
        }
        if let BranchEnds::Closed = k.ends {
            return Vec::new();
        }
        let (s, e) = (feet[0].0, feet[2].0);
        covered.push((s.min(e), s.max(e)));
    }
    if covered.is_empty() {
        return vec![(raw.t0, raw.t1, period.is_some())];
    }
    covered.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut pieces = Vec::new();
    match period {
        Some(p) => {
            // On a closed branch the uncovered arcs run from the end of one covered piece to the start of the next,
            // the last one across the seam.
            for (i, &(_, end)) in covered.iter().enumerate() {
                let next = covered.get(i + 1).map_or(covered[0].0 + p, |c| c.0);
                if next > end {
                    pieces.push((end, next, false));
                }
            }
        }
        None => {
            let mut at = raw.t0;
            for &(s, e) in &covered {
                if s > at {
                    pieces.push((at, s, false));
                }
                at = at.max(e);
            }
            if raw.t1 > at {
                pieces.push((at, raw.t1, false));
            }
        }
    }
    pieces.retain(|&(t0, t1, _)| is_longer_than(&raw.curve, t0, t1, tol));
    pieces
}

/// Splits a piece of a branch at the hint points on it and adds its branches: a hint point within the tolerance of
/// an end becomes that end, one inside splits it; open ends without a hint point become points `Boundary`. A closed
/// piece without hint points stays one closed branch. Pieces not longer than the tolerance fall away.
fn split(
    piece: &Raw,
    through: &[Vec3],
    points: &mut Vec<IntersectionPoint>,
    branches: &mut Vec<IntersectionBranch>,
    tol: f64,
) {
    let curve = &piece.curve;
    let period = curve.period().filter(|_| piece.closed);
    let near = |p: Vec3, t: f64| curve.eval(t).dist(p) <= tol;
    let mut start_hint = None;
    let mut end_hint = None;
    let mut inner: Vec<(f64, usize)> = Vec::new();
    for (i, &p) in through.iter().enumerate() {
        let (t, distance) = project(curve, p, piece.t0, piece.t1);
        if distance > tol {
            continue;
        }
        if period.is_none() && near(p, piece.t0) {
            start_hint = start_hint.or(Some(i));
        } else if period.is_none() && near(p, piece.t1) {
            end_hint = end_hint.or(Some(i));
        } else {
            let t = period.map_or(t, |p| representative_from(t, piece.t0, p));
            inner.push((t, i));
        }
    }
    inner.sort_by(|x, y| x.0.total_cmp(&y.0));
    let mut stops: Vec<(f64, usize)> = Vec::new();
    match period {
        Some(p) => {
            if inner.is_empty() {
                branches.push(branch(piece, piece.t0, piece.t1, BranchEnds::Closed));
                return;
            }
            stops.extend(inner.iter().copied());
            stops.push((inner[0].0 + p, inner[0].1));
        }
        None => {
            let start = start_hint.unwrap_or_else(|| boundary(piece, piece.t0, points));
            let end = end_hint.unwrap_or_else(|| boundary(piece, piece.t1, points));
            stops.push((piece.t0, start));
            stops.extend(inner.iter().copied());
            stops.push((piece.t1, end));
        }
    }
    for w in stops.windows(2) {
        let ((t0, s), (t1, e)) = (w[0], w[1]);
        if t1 <= t0 || !is_longer_than(curve, t0, t1, tol) {
            continue;
        }
        for &i in &[s, e] {
            if points[i].hint.is_some() {
                points[i].kind = PointKind::Junction;
            }
        }
        branches.push(branch(piece, t0, t1, BranchEnds::Open(s, e)));
    }
}

/// A new point `Boundary` at t of the piece, with the reason of a surface where its range ends there; its index.
fn boundary(piece: &Raw, t: f64, points: &mut Vec<IntersectionPoint>) -> usize {
    let limit = if t == piece.t0 {
        piece.limits[0]
    } else if t == piece.t1 {
        piece.limits[1]
    } else {
        None
    };
    points.push(IntersectionPoint {
        position: piece.curve.eval(t),
        uv_a: piece.pcurve_a.eval(t),
        uv_b: piece.pcurve_b.eval(t),
        kind: PointKind::Boundary(limit),
        hint: None,
    });
    points.len() - 1
}

/// The branch of the piece over [t0, t1] with `ends`, with the deviation of the piece.
fn branch(piece: &Raw, t0: f64, t1: f64, ends: BranchEnds) -> IntersectionBranch {
    IntersectionBranch {
        curve: piece.curve.clone(),
        pcurve_a: piece.pcurve_a.clone(),
        pcurve_b: piece.pcurve_b.clone(),
        t0,
        t1,
        ends,
        contact: piece.contact,
        deviation: piece.deviation,
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;
    use std::sync::Arc;

    use pm_geometry::{Cylinder, Ellipse, FIT_ACCURACY, Sphere};
    use pm_numerics::Box3;

    use super::*;
    use crate::{DistanceCheck, GeometricAlgorithmsSurface};

    const TOL: f64 = LINEAR_RESOLUTION;

    fn frame(origin: Vec3, z: Vec3) -> Frame {
        Frame::new(origin, z, Vec3::X)
            .or_else(|| Frame::new(origin, z, Vec3::Y))
            .expect("not parallel")
    }

    fn plane(origin: Vec3, normal: Vec3) -> Surface {
        Surface::Plane(Plane::new(frame(origin, normal)))
    }

    fn cylinder(origin: Vec3, radius: f64) -> Surface {
        Surface::Cylinder(Cylinder::new(frame(origin, Vec3::Z), radius))
    }

    /// A region of ±`r` in space around the origin with parameter ranges of ±`r`, for planes.
    fn region(r: f64) -> SearchRegion {
        SearchRegion {
            uv_a: Box2::new(Vec2::new(-r, -r), Vec2::new(r, r)),
            uv_b: Box2::new(Vec2::new(-r, -r), Vec2::new(r, r)),
            space: Box3::new(Vec3::new(-r, -r, -r), Vec3::new(r, r, r)),
        }
    }

    /// The region with the parameter range of a periodic surface: one period in u.
    fn around(mut region: SearchRegion, a: bool, b: bool) -> SearchRegion {
        let r = region.space.max.x;
        let turn = Box2::new(Vec2::new(0.0, -r), Vec2::new(TAU, r));
        if a {
            region.uv_a = turn;
        }
        if b {
            region.uv_b = turn;
        }
        region
    }

    fn intersect(a: &Surface, b: &Surface, region: &SearchRegion, hints: &Hints) -> SurfaceIntersection {
        a.intersect(b, region, hints, TOL).expect("a closed form")
    }

    /// Every branch: its curves in the parameter planes describe its curve on both surfaces; its ends are its points.
    fn consistent(a: &Surface, b: &Surface, x: &SurfaceIntersection) {
        for br in &x.branches {
            // A closed form is exact up to rounding, a traced curve up to its fit.
            let limit = if matches!(br.curve, Curve::Intersection(_)) {
                2.0 * FIT_ACCURACY
            } else {
                1e-9
            };
            for k in 0..=4 {
                let t = br.t0 + (br.t1 - br.t0) * (k as f64 / 4.0);
                let p = br.curve.eval(t);
                let (ua, ub) = (br.pcurve_a.eval(t), br.pcurve_b.eval(t));
                assert!(a.eval(ua.x, ua.y).dist(p) <= limit, "on a at {t}: {br:?}");
                assert!(b.eval(ub.x, ub.y).dist(p) <= limit, "on b at {t}: {br:?}");
            }
            if let BranchEnds::Open(s, e) = br.ends {
                assert!(x.points[s].position.dist(br.curve.eval(br.t0)) <= TOL);
                assert!(x.points[e].position.dist(br.curve.eval(br.t1)) <= TOL);
            }
        }
    }

    #[test]
    fn two_planes_meet_in_a_line_split_at_the_hints() {
        let (a, b) = (plane(Vec3::ZERO, Vec3::Z), plane(Vec3::new(1.0, 0.0, 0.0), Vec3::X));
        let x = intersect(&a, &b, &region(5.0), &Hints::default());
        consistent(&a, &b, &x);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.points.len(), 2);
        assert!(x.points.iter().all(|p| p.kind == PointKind::Boundary(None)));
        let hints = Hints {
            through: vec![
                Vec3::new(1.0, 2.0, 0.0),
                Vec3::new(1.0, 5.0, 0.0),
                Vec3::new(3.0, 0.0, 0.0),
            ],
            known: Vec::new(),
        };
        let x = intersect(&a, &b, &region(5.0), &hints);
        consistent(&a, &b, &x);
        assert_eq!(
            x.branches.len(),
            2,
            "split at the inner hint; the hint at the end is the end"
        );
        assert_eq!(x.points[0].kind, PointKind::Junction);
        assert_eq!(x.points[1].kind, PointKind::Junction);
        assert_eq!(x.points[2].kind, PointKind::Touching, "a hint on no branch");
        assert_eq!(x.points.len(), 4, "one point Boundary at the other end");
    }

    #[test]
    fn parallel_planes_lie_on_each_other_or_miss() {
        let a = plane(Vec3::ZERO, Vec3::Z);
        let same = intersect(
            &a,
            &plane(Vec3::new(1.0, 1.0, 0.5 * TOL), Vec3::Z),
            &region(5.0),
            &Hints::default(),
        );
        assert!(same.branches.is_empty());
        assert_eq!(
            same.regions,
            vec![CoincidentRegion {
                orientation: Orientation::Same
            }]
        );
        let opposite = intersect(&a, &plane(Vec3::ZERO, -Vec3::Z), &region(5.0), &Hints::default());
        assert_eq!(
            opposite.regions,
            vec![CoincidentRegion {
                orientation: Orientation::Opposite
            }]
        );
        let apart = intersect(&a, &plane(Vec3::Z, Vec3::Z), &region(5.0), &Hints::default());
        assert_eq!(apart, SurfaceIntersection::default());
    }

    #[test]
    fn a_plane_along_a_cylinder_cuts_two_lines_or_touches_it() {
        let c = cylinder(Vec3::ZERO, 2.0);
        let r = around(region(5.0), false, true);
        let cut = plane(Vec3::new(0.0, 1.0, 0.0), Vec3::Y);
        let x = intersect(&cut, &c, &r, &Hints::default());
        consistent(&cut, &c, &x);
        assert_eq!(x.branches.len(), 2);
        assert!(x.branches.iter().all(|br| br.contact == Contact::Transversal));
        let touch = plane(Vec3::new(0.0, 2.0 + 0.5 * TOL, 0.0), Vec3::Y);
        let x = intersect(&touch, &c, &r, &Hints::default());
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].contact, Contact::Tangential);
        let swapped = intersect(&c, &cut, &r.swapped(), &Hints::default());
        assert_eq!(swapped, intersect(&cut, &c, &r, &Hints::default()).swapped());
    }

    #[test]
    fn a_plane_across_a_cylinder_cuts_a_circle_split_at_a_hint() {
        let c = cylinder(Vec3::ZERO, 2.0);
        let r = around(region(5.0), false, true);
        let cap = plane(Vec3::new(0.0, 0.0, 1.0), -Vec3::Z);
        let x = intersect(&cap, &c, &r, &Hints::default());
        consistent(&cap, &c, &x);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].ends, BranchEnds::Closed);
        let hints = Hints {
            through: vec![Vec3::new(0.0, 2.0, 1.0)],
            known: Vec::new(),
        };
        let x = intersect(&cap, &c, &r, &hints);
        consistent(&cap, &c, &x);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].ends, BranchEnds::Open(0, 0));
        assert!((x.branches[0].t1 - x.branches[0].t0 - TAU).abs() < 1e-12);
    }

    #[test]
    fn a_plane_oblique_to_a_cylinder_is_traced_as_a_closed_branch() {
        // The ellipse with the half axes 2 and 2√2: no closed form for its curve on the cylinder, so traced.
        let c = cylinder(Vec3::ZERO, 2.0);
        let r = around(region(5.0), false, true);
        let oblique = plane(Vec3::ZERO, Vec3::new(0.0, 1.0, 1.0));
        let x = intersect(&oblique, &c, &r, &Hints::default());
        consistent(&oblique, &c, &x);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].ends, BranchEnds::Closed);
        assert!(matches!(x.branches[0].curve, Curve::Intersection(_)));
        let br = &x.branches[0];
        for k in 0..8 {
            let p = br.curve.eval(br.t0 + (br.t1 - br.t0) * k as f64 / 8.0);
            assert!((p.y + p.z).abs() < 2.0 * FIT_ACCURACY && (p.x * p.x + p.y * p.y - 4.0).abs() < 1e-5);
        }
        // The same intersection the other way round.
        let y = intersect(&c, &oblique, &r.swapped(), &Hints::default());
        consistent(&c, &oblique, &y);
        assert_eq!(y.branches.len(), 1);
    }

    #[test]
    fn parallel_cylinders_cross_in_lines_or_lie_on_each_other() {
        let r = around(region(5.0), true, true);
        let (a, b) = (cylinder(Vec3::ZERO, 2.0), cylinder(Vec3::new(3.0, 0.0, 0.0), 2.0));
        let x = intersect(&a, &b, &r, &Hints::default());
        consistent(&a, &b, &x);
        assert_eq!(x.branches.len(), 2);
        let same = intersect(&a, &cylinder(Vec3::new(0.0, 0.0, 1.0), 2.0), &r, &Hints::default());
        assert!(same.branches.is_empty());
        assert_eq!(same.regions.len(), 1);
    }

    #[test]
    fn an_extrusion_against_planes_and_a_cylinder() {
        let profile = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z), 3.0, 1.5));
        let e = Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::Z)));
        let r = around(region(5.0), false, true);
        let cap = plane(Vec3::new(0.0, 0.0, 2.0), Vec3::Z);
        let x = intersect(&cap, &e, &r, &Hints::default());
        consistent(&cap, &e, &x);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].ends, BranchEnds::Closed);
        let side = plane(Vec3::new(1.0, 0.0, 0.0), Vec3::X);
        let x = intersect(&side, &e, &r, &Hints::default());
        consistent(&side, &e, &x);
        assert_eq!(x.branches.len(), 2);
        let c = cylinder(Vec3::new(3.0, 0.0, 0.0), 1.0);
        let both = around(region(5.0), true, true);
        let x = intersect(&e, &c, &both, &Hints::default());
        consistent(&e, &c, &x);
        assert_eq!(x.branches.len(), 2);
        assert_eq!(c.intersect(&e, &both, &Hints::default(), TOL), Ok(x.swapped()));
    }

    #[test]
    fn a_known_branch_replaces_the_piece_it_covers() {
        let (a, b) = (plane(Vec3::ZERO, Vec3::Z), plane(Vec3::new(1.0, 0.0, 0.0), Vec3::X));
        let line = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Y));
        let known = IntersectionBranch {
            pcurve_a: PCurve::Line2(Line2::new(Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0))),
            pcurve_b: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(0.0, 1.0))),
            curve: line,
            t0: 0.0,
            t1: 2.0,
            ends: BranchEnds::Open(0, 1),
            contact: Contact::Tangential,
            deviation: LINEAR_RESOLUTION,
        };
        let hints = Hints {
            through: vec![Vec3::new(1.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 0.0)],
            known: vec![known.clone()],
        };
        let x = intersect(&a, &b, &region(5.0), &hints);
        assert_eq!(x.branches[0], known);
        assert_eq!(
            x.branches.len(),
            3,
            "the known one and the two uncovered pieces beyond its ends"
        );
        assert!(x.branches[1..].iter().all(|br| br.contact == Contact::Transversal));
    }

    #[test]
    fn pairs_without_a_closed_form_are_traced() {
        // A plane through the centre of a sphere: a great circle.
        let sphere = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let mut r = region(5.0);
        r.uv_b = Box2::new(Vec2::new(0.0, -FRAC_PI_2), Vec2::new(TAU, FRAC_PI_2));
        let flat = plane(Vec3::ZERO, Vec3::new(0.3, 0.0, 1.0));
        let x = intersect(&flat, &sphere, &r, &Hints::default());
        consistent(&flat, &sphere, &x);
        assert_eq!(x.branches.len(), 1);
        assert_eq!(x.branches[0].ends, BranchEnds::Closed);
        assert!((x.branches[0].curve.eval(1.0).length() - 2.0).abs() < 2.0 * FIT_ACCURACY);
    }

    #[test]
    fn crossed_cylinders_meet_in_branches_cut_at_the_parameter_ranges() {
        // The cup and the tool of a part that did not build: radius 50 about z, radius 36 about x, 24.61 off in y;
        // the tool reaches over x in [0, 10], so the loop of their intersection is cut at both ends of that range.
        let cup = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 50.0));
        let tool = Surface::Cylinder(Cylinder::new(
            Frame::new(Vec3::new(0.0, -24.61, 0.0), Vec3::X, Vec3::Y).expect("not parallel"),
            36.0,
        ));
        let r = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -50.0), Vec2::new(TAU, 50.0)),
            uv_b: Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU, 10.0)),
            space: Box3::new(Vec3::new(-60.0, -61.0, -40.0), Vec3::new(60.0, 60.0, 40.0)),
        };
        let x = intersect(&cup, &tool, &r, &Hints::default());
        consistent(&cup, &tool, &x);
        assert_eq!(
            x.branches.len(),
            2,
            "one piece of the loop above and one below the axis of the tool"
        );
        for br in &x.branches {
            let BranchEnds::Open(s, e) = br.ends else {
                panic!("the branches end where the tool ends");
            };
            for i in [s, e] {
                assert_eq!(x.points[i].kind, PointKind::Boundary(None));
                let v = x.points[i].uv_b.y;
                assert!(
                    v.abs() < FIT_ACCURACY || (v - 10.0).abs() < FIT_ACCURACY,
                    "at an end of the tool, got {v}"
                );
            }
            assert!(br.deviation <= LINEAR_RESOLUTION);
        }
        // The same the other way round, with the roles swapped.
        let y = intersect(&tool, &cup, &r.swapped(), &Hints::default());
        consistent(&tool, &cup, &y);
        assert_eq!(y.branches.len(), 2);
    }

    #[test]
    fn crossing_branches_are_unsupported() {
        // Two cylinders of the same radius whose axes cross: two ellipses that cross where the cylinders touch.
        let crossing = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::X), 1.0));
        let r = around(region(5.0), true, true);
        assert!(matches!(
            cylinder(Vec3::ZERO, 1.0).intersect(&crossing, &r, &Hints::default(), TOL),
            Err(IntersectionError::Unsupported(_))
        ));
    }

    #[test]
    fn the_largest_distance_of_parallel_planes_is_their_gap() {
        let a = plane(Vec3::ZERO, Vec3::Z);
        let uv = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0));
        let near = plane(Vec3::new(0.0, 0.0, 0.5 * TOL), Vec3::Z);
        let DistanceCheck::Within(gap) = a.max_distance(&near, uv, uv, |_| true, TOL) else {
            panic!("within the tolerance");
        };
        assert!((gap - 0.5 * TOL).abs() < 1e-15);
        let tilted = plane(Vec3::ZERO, Vec3::new(0.0, 0.1, 1.0));
        assert!(matches!(
            a.max_distance(&tilted, uv, uv, |_| true, TOL),
            DistanceCheck::Exceeds(..)
        ));
        let only_middle = |p: Vec2| p.length() <= 1e-3;
        assert!(matches!(
            a.max_distance(&tilted, uv, uv, only_middle, TOL),
            DistanceCheck::Within(_)
        ));
    }
}
